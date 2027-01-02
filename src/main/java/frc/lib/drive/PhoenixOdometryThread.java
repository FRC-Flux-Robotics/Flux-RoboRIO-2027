package frc.lib.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.util.PhoenixUtil;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Queue;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.DoubleSupplier;

/**
 * Configurable high-frequency swerve odometry thread (100 Hz on 1 Mbps CAN 2.0 buses such as {@code
 * "rio"} / {@code can_s*}; 250 Hz on CTRE CANivore FD buses) using latency-compensated {@code
 * refreshAll} + {@code getLatencyCompensatedValue}, lazy start after first signal registration,
 * resilient {@link Throwable} error isolation, and deterministic {@link #sampleOnce(double)}
 * stepping for tests.
 */
public final class PhoenixOdometryThread {
  public static final double ODOMETRY_FREQUENCY_HZ = 250.0;
  public static final double CAN_20_ODOMETRY_FREQUENCY_HZ = 100.0;
  public static final double CAN_FD_ODOMETRY_FREQUENCY_HZ = 250.0;
  public static final double MIN_ODOMETRY_FREQUENCY_HZ = 20.0;
  public static final Lock ODOMETRY_LOCK = new ReentrantLock();

  private static final AtomicReference<PhoenixOdometryThread> INSTANCE = new AtomicReference<>();

  /**
   * Serializes blocking CAN {@code refreshAll} calls without holding {@link #ODOMETRY_LOCK}, so the
   * 50 Hz robot loop never blocks on CAN bus I/O while draining odometry queues.
   */
  private final Lock canRefreshLock = new ReentrantLock();

  private final List<BaseStatusSignal> allSignals = new ArrayList<>();
  private final List<DoubleSupplier> signalSuppliers = new ArrayList<>();
  private final List<Queue<Double>> signalQueues = new ArrayList<>();
  private final List<Queue<Double>> timestampQueues = new ArrayList<>();
  private volatile BaseStatusSignal[] cachedSignals = new BaseStatusSignal[0];
  private volatile DoubleSupplier[] cachedSuppliers = new DoubleSupplier[0];
  private double[] sampleScratch = new double[0];
  private volatile double odometryFrequencyHz = ODOMETRY_FREQUENCY_HZ;
  private final AtomicBoolean threadStarted = new AtomicBoolean(false);
  private final Thread thread;

  private PhoenixOdometryThread() {
    thread =
        new Thread(
            () -> {
              while (!Thread.currentThread().isInterrupted()) {
                try {
                  long sleepMs = Math.max(2L, Math.round(1000.0 / odometryFrequencyHz));
                  Thread.sleep(sleepMs);
                  if (hasRegisteredSignals()) {
                    sampleNow();
                  }
                } catch (InterruptedException e) {
                  Thread.currentThread().interrupt();
                  break;
                } catch (Throwable t) {
                  DriverStation.reportError(
                      "PhoenixOdometryThread caught unexpected error: " + t.getMessage(),
                      t.getStackTrace());
                }
              }
            },
            "PhoenixOdometryThread");
    thread.setDaemon(true);
  }

  private void ensureThreadStarted() {
    if (threadStarted.compareAndSet(false, true)) {
      thread.start();
    }
  }

  /** Returns true when {@code canBus} is a 1 Mbps CAN 2.0 bus ({@code "rio"} or {@code can_s*}). */
  public static boolean isCan20Bus(String canBus) {
    if (canBus == null || canBus.isBlank()) {
      return true;
    }
    String lower = canBus.trim().toLowerCase(Locale.ROOT);
    return "rio".equals(lower) || lower.startsWith("can_s");
  }

  /**
   * Resolves odometry polling frequency: honors an explicit positive {@code configuredHz} override
   * (clamped to {@code [20, 250] Hz}), otherwise defaults to {@code 100 Hz} on 1 Mbps CAN 2.0
   * ({@code "rio"} / {@code can_s*}) to avoid {@code TxTimeout} bus saturation and {@code 250 Hz}
   * on CTRE CANivore FD buses.
   */
  public static double resolveFrequencyHz(String canBus, double configuredHz) {
    if (Double.isFinite(configuredHz) && configuredHz > 0.0) {
      return Math.max(
          MIN_ODOMETRY_FREQUENCY_HZ, Math.min(CAN_FD_ODOMETRY_FREQUENCY_HZ, configuredHz));
    }
    return isCan20Bus(canBus) ? CAN_20_ODOMETRY_FREQUENCY_HZ : CAN_FD_ODOMETRY_FREQUENCY_HZ;
  }

  public void setOdometryFrequencyHz(double frequencyHz) {
    if (!Double.isFinite(frequencyHz) || frequencyHz <= 0.0) {
      return;
    }
    this.odometryFrequencyHz =
        Math.max(MIN_ODOMETRY_FREQUENCY_HZ, Math.min(CAN_FD_ODOMETRY_FREQUENCY_HZ, frequencyHz));
  }

  public double getOdometryFrequencyHz() {
    return odometryFrequencyHz;
  }

  public static synchronized PhoenixOdometryThread getInstance() {
    PhoenixOdometryThread existing = INSTANCE.get();
    if (existing == null) {
      existing = new PhoenixOdometryThread();
      INSTANCE.set(existing);
    }
    return existing;
  }

  /** Result of registering a latency-compensated signal pair with checked update-rate status. */
  public record SignalRegistration(Queue<Double> queue, String failureReason) {
    public boolean isOk() {
      return failureReason == null || failureReason.isEmpty();
    }
  }

  /**
   * Registers a CTRE position + velocity signal pair and returns a high-rate queue of
   * latency-compensated position values (in rotations), starting the thread on first registration.
   */
  public Queue<Double> registerLatencyCompensatedSignal(
      StatusSignal<Angle> position, StatusSignal<AngularVelocity> velocity) {
    return registerLatencyCompensatedSignalChecked("Odometry", position, velocity).queue();
  }

  /**
   * Registers a named CTRE position + velocity signal pair and returns both its queue and the first
   * update-rate configuration failure (empty when both succeeded).
   */
  public SignalRegistration registerLatencyCompensatedSignalChecked(
      String labelPrefix, StatusSignal<Angle> position, StatusSignal<AngularVelocity> velocity) {
    String prefix = (labelPrefix == null || labelPrefix.isBlank()) ? "Odometry" : labelPrefix;
    Queue<Double> queue = new ArrayBlockingQueue<>(32);
    double targetFreqHz = this.odometryFrequencyHz;
    String failureReason = "";
    ODOMETRY_LOCK.lock();
    try {
      String posLabel = prefix + "-PosFreq";
      var posStatus =
          PhoenixUtil.tryUntilOk(
              posLabel,
              () ->
                  position.setUpdateFrequency(
                      targetFreqHz, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
              5);
      String velLabel = prefix + "-VelFreq";
      var velStatus =
          PhoenixUtil.tryUntilOk(
              velLabel,
              () ->
                  velocity.setUpdateFrequency(
                      targetFreqHz, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
              5);
      if (!posStatus.isOK()) {
        failureReason = PhoenixUtil.formatFailure(posLabel, posStatus);
      } else if (!velStatus.isOK()) {
        failureReason = PhoenixUtil.formatFailure(velLabel, velStatus);
      }
      allSignals.add(position);
      allSignals.add(velocity);
      cachedSignals = allSignals.toArray(new BaseStatusSignal[0]);
      double rotationsPerUnit = resolveRotationsPerNativeUnit(position);
      signalSuppliers.add(() -> {
        // Preserve this tick's slot in every queue and in replay, even if the CAN signal
        // recovers before the main loop drains the batch.
        if (!position.getStatus().isOK()
            || !velocity.getStatus().isOK()
            || !Double.isFinite(position.getValueAsDouble())
            || !Double.isFinite(velocity.getValueAsDouble())) {
          return Double.NaN;
        }
        return Double.isFinite(rotationsPerUnit) && rotationsPerUnit > 0.0
            ? BaseStatusSignal.getLatencyCompensatedValueAsDouble(position, velocity)
                * rotationsPerUnit
            : BaseStatusSignal.getLatencyCompensatedValue(position, velocity).in(Units.Rotations);
      });
      cachedSuppliers = signalSuppliers.toArray(new DoubleSupplier[0]);
      signalQueues.add(queue);
    } finally {
      ODOMETRY_LOCK.unlock();
    }
    ensureThreadStarted();
    return new SignalRegistration(queue, failureReason);
  }

  /**
   * Resolves the native-to-rotations multiplier once at registration time so the 250 Hz sampler can
   * call allocation-free {@link BaseStatusSignal#getLatencyCompensatedValueAsDouble}.
   */
  public static double resolveRotationsPerNativeUnit(StatusSignal<Angle> position) {
    if (position == null) {
      return Double.NaN;
    }
    try {
      String unit = position.getUnits();
      if (unit != null) {
        String norm = unit.trim().toLowerCase(Locale.ROOT);
        if ("rotations".equals(norm) || "rotation".equals(norm) || "rot".equals(norm)) {
          return 1.0;
        }
        if ("deg".equals(norm) || "degree".equals(norm) || "degrees".equals(norm)) {
          return 1.0 / 360.0;
        }
        if ("rad".equals(norm) || "radian".equals(norm) || "radians".equals(norm)) {
          return 1.0 / (2.0 * Math.PI);
        }
      }
      Angle sample = position.getValue();
      if (sample != null && sample.unit() != null) {
        double scale = sample.unit().of(1.0).in(Units.Rotations);
        if (Double.isFinite(scale) && scale > 0.0) {
          return scale;
        }
      }
    } catch (RuntimeException ignored) {
    }
    return Double.NaN;
  }

  /** Registers an arbitrary double supplier (for simulation or fallback IMU) at 250 Hz. */
  public Queue<Double> registerGenericSignal(DoubleSupplier supplier) {
    Queue<Double> queue = new ArrayBlockingQueue<>(32);
    ODOMETRY_LOCK.lock();
    try {
      signalSuppliers.add(supplier);
      cachedSuppliers = signalSuppliers.toArray(new DoubleSupplier[0]);
      signalQueues.add(queue);
    } finally {
      ODOMETRY_LOCK.unlock();
    }
    ensureThreadStarted();
    return queue;
  }

  /**
   * Creates a dedicated 250 Hz timestamp queue synchronized with every {@link #sampleOnce(double)}
   * tick so each {@link ModuleIOTalonFX} and {@link GyroIOPigeon2} logs replayable timestamps.
   */
  public Queue<Double> makeTimestampQueue() {
    Queue<Double> queue = new ArrayBlockingQueue<>(32);
    ODOMETRY_LOCK.lock();
    try {
      timestampQueues.add(queue);
    } finally {
      ODOMETRY_LOCK.unlock();
    }
    return queue;
  }

  public void sampleOnce(double timestampSeconds) {
    canRefreshLock.lock();
    try {
      BaseStatusSignal[] signals;
      DoubleSupplier[] suppliers;
      ODOMETRY_LOCK.lock();
      try {
        signals = cachedSignals;
        suppliers = cachedSuppliers;
      } finally {
        ODOMETRY_LOCK.unlock();
      }

      if (signals.length > 0) {
        BaseStatusSignal.refreshAll(signals);
      }

      if (sampleScratch.length < suppliers.length) {
        sampleScratch = new double[suppliers.length];
      }
      for (int i = 0; i < suppliers.length; i++) {
        sampleScratch[i] = suppliers[i].getAsDouble();
      }

      ODOMETRY_LOCK.lock();
      try {
        int activeCount = Math.min(suppliers.length, signalQueues.size());
        for (int i = 0; i < timestampQueues.size(); i++) {
          Queue<Double> tq = timestampQueues.get(i);
          if (!tq.offer(timestampSeconds)) {
            tq.poll();
            tq.offer(timestampSeconds);
          }
        }
        for (int i = 0; i < activeCount; i++) {
          Queue<Double> q = signalQueues.get(i);
          double val = sampleScratch[i];
          if (!q.offer(val)) {
            q.poll();
            q.offer(val);
          }
        }
      } finally {
        ODOMETRY_LOCK.unlock();
      }
    } finally {
      canRefreshLock.unlock();
    }
  }

  public void sampleNow() {
    sampleOnce(RobotController.getFPGATime() / 1.0e6);
  }

  public boolean hasRegisteredSignals() {
    ODOMETRY_LOCK.lock();
    try {
      return !signalSuppliers.isEmpty();
    } finally {
      ODOMETRY_LOCK.unlock();
    }
  }

  /** Returns a snapshot of all CTRE StatusSignals refreshed on the 250 Hz odometry thread. */
  public List<BaseStatusSignal> getRegisteredSignals() {
    ODOMETRY_LOCK.lock();
    try {
      return List.copyOf(allSignals);
    } finally {
      ODOMETRY_LOCK.unlock();
    }
  }

  /**
   * Unregisters only the specified consumer's signals and queues so closing one module or gyro
   * never resets or corrupts sibling consumers sharing the singleton thread.
   */
  public void unregisterConsumer(
      List<BaseStatusSignal> consumerSignals,
      List<Queue<Double>> consumerSignalQueues,
      Queue<Double> consumerTimestampQueue) {
    canRefreshLock.lock();
    try {
      ODOMETRY_LOCK.lock();
      try {
        if (consumerTimestampQueue != null) {
          timestampQueues.removeIf(q -> q == consumerTimestampQueue);
        }
        if (consumerSignalQueues != null) {
          for (Queue<Double> targetQueue : consumerSignalQueues) {
            for (int i = signalQueues.size() - 1; i >= 0; i--) {
              if (signalQueues.get(i) == targetQueue) {
                signalQueues.remove(i);
                if (i < signalSuppliers.size()) {
                  signalSuppliers.remove(i);
                }
              }
            }
          }
          cachedSuppliers = signalSuppliers.toArray(new DoubleSupplier[0]);
        }
        if (consumerSignals != null) {
          for (BaseStatusSignal sig : consumerSignals) {
            allSignals.removeIf(existing -> existing == sig);
          }
          cachedSignals = allSignals.toArray(new BaseStatusSignal[0]);
        }
      } finally {
        ODOMETRY_LOCK.unlock();
      }
    } finally {
      canRefreshLock.unlock();
    }
  }

  public synchronized void reset() {
    canRefreshLock.lock();
    try {
      ODOMETRY_LOCK.lock();
      try {
        allSignals.clear();
        signalSuppliers.clear();
        signalQueues.clear();
        timestampQueues.clear();
        cachedSignals = new BaseStatusSignal[0];
        cachedSuppliers = new DoubleSupplier[0];
        odometryFrequencyHz = ODOMETRY_FREQUENCY_HZ;
      } finally {
        ODOMETRY_LOCK.unlock();
      }
    } finally {
      canRefreshLock.unlock();
    }
  }
}
