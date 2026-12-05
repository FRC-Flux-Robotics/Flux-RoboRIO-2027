package frc.lib.safety;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.fluxfig.FluxFig;
import java.util.Arrays;

/**
 * Real-time fault detection and graceful degradation supervisor for the 2027 robot fleet.
 *
 * <p>Protects the robot during competition matches against 5 hardware failure modes:
 *
 * <ol>
 *   <li><b>Weak / High-Resistance Battery ({@code R_int > 20 mOhm}):</b> Dynamically throttles
 *       per-module drive stator current limit from {@code 60.0 A} down to {@code 38.0 A} using a
 *       filtered voltage floor honoring {@code parameters.csv} {@code brownoutShedThresholdVolts}
 *       (default {@code 7.5 V}) before {@code V_bat} can dip below the roboRIO / SystemCore
 *       brownout threshold.
 *   <li><b>Bent Camera Mount ({@code > 8.0 cm} single-camera pose divergence):</b> Quarantines the
 *       diverging camera after 5 consecutive outlier frames so a bent mount after bumper impact
 *       cannot corrupt {@code MegaTag2} odometry.
 *   <li><b>Mechanism Stall / Game-Piece Jam ({@code I_stator > 38 A} and {@code |rps| < 0.5} for
 *       {@code 260 ms}):</b> Automatically triggers a {@code 300 ms} {@code -4.0 V} reverse
 *       unjamming pulse (scaled cleanly to the active control loop period).
 *   <li><b>Total AprilTag Blackout ({@code >= 0.5 s} zero tags):</b> Flags vision blackout so
 *       {@code Vision} relies on 250 Hz Pigeon 2 + Kraken X60 wheel odometry and bounds vision
 *       re-entry covariance to prevent pose whiplash.
 *   <li><b>Dead Swerve Steer CANcoder:</b> Flags the faulted absolute encoder and caps chassis
 *       translation speed at {@code 75%}.
 * </ol>
 */
public final class FaultSupervisor {

  public static final double NOMINAL_DRIVE_STATOR_LIMIT_AMPS = 60.0;
  public static final double MIN_BROWNOUT_GUARD_STATOR_AMPS = 38.0;
  public static final double VOLTAGE_SOFT_THROTTLE_START_V = 9.6;
  public static final double VOLTAGE_THROTTLE_RELEASE_V = 10.2;
  public static final double VOLTAGE_EMERGENCY_SAG_V = 8.0;
  public static final double VOLTAGE_HARD_FLOOR_V = 7.5;
  public static final double VOLTAGE_LPF_TIME_CONSTANT_SEC = 0.12;
  public static final double VOLTAGE_SCALE_MIN_DWELL_SEC = 1.0;
  public static final double DEFAULT_LOOP_DT_SEC = 0.020;
  public static final double CAMERA_OUTLIER_THRESHOLD_METERS = 0.08;
  public static final int CAMERA_OUTLIER_CONSECUTIVE_FRAMES = 5;
  public static final int CAMERA_RECOVERY_CONSECUTIVE_FRAMES = 10;
  public static final double JAM_CURRENT_THRESHOLD_AMPS = 38.0;
  public static final double JAM_VELOCITY_THRESHOLD_RPS = 0.5;
  public static final double JAM_DETECT_DURATION_SEC = 0.260;
  public static final double JAM_REVERSE_PULSE_DURATION_SEC = 0.300;
  public static final double TAG_BLACKOUT_DURATION_SEC = 0.500;
  public static final int JAM_DETECT_LOOPS = 13;
  public static final int JAM_REVERSE_PULSE_LOOPS = 15;
  public static final double JAM_REVERSE_VOLTAGE = -4.0;
  public static final int JAM_CHANNEL_DEFAULT = 0;
  public static final int JAM_CHANNEL_INTAKE = 1;
  public static final int JAM_CHANNEL_INDEXER = 2;
  public static final int JAM_CHANNEL_FEEDER = 3;
  public static final int MAX_JAM_CHANNELS = 4;
  public static final double STEER_FAULT_SPEED_SCALE = 0.75;

  private final int[] cameraOutlierStreak;
  private final int[] cameraRecoveryStreak;
  private final boolean[] cameraQuarantined;
  private final boolean[] steerEncoderFaulted = new boolean[4];
  private final int[] jamStallCounters = new int[MAX_JAM_CHANNELS];
  private final int[] jamReverseCountdowns = new int[MAX_JAM_CHANNELS];
  private final double[] jamReverseVoltages = new double[MAX_JAM_CHANNELS];
  private final int[] channelDejamEvents = new int[MAX_JAM_CHANNELS];

  private final double brownoutShedThresholdVolts;
  private double loopPeriodSec;
  private int dejamEventsTriggered = 0;
  private int tagBlackoutLoops = 0;
  private boolean voltageFilterInitialized = false;
  private double filteredBatteryVoltageV = 12.6;
  private boolean voltageThrottleActive = false;
  private double appliedVoltageScale = 1.0;
  private double timeSinceVoltageScaleChangeSec = VOLTAGE_SCALE_MIN_DWELL_SEC;
  private double activeDriveStatorLimitAmps = NOMINAL_DRIVE_STATOR_LIMIT_AMPS;

  public FaultSupervisor(int cameraCount) {
    this(cameraCount, VOLTAGE_HARD_FLOOR_V, DEFAULT_LOOP_DT_SEC);
  }

  public FaultSupervisor(int cameraCount, double brownoutShedThresholdVolts, double loopPeriodSec) {
    int safeCamCount = Math.max(0, cameraCount);
    this.cameraOutlierStreak = new int[safeCamCount];
    this.cameraRecoveryStreak = new int[safeCamCount];
    this.cameraQuarantined = new boolean[safeCamCount];
    this.brownoutShedThresholdVolts =
        (Double.isFinite(brownoutShedThresholdVolts))
            ? MathUtil.clamp(brownoutShedThresholdVolts, 6.0, VOLTAGE_SOFT_THROTTLE_START_V - 0.2)
            : VOLTAGE_HARD_FLOOR_V;
    this.loopPeriodSec =
        (Double.isFinite(loopPeriodSec) && loopPeriodSec > 0.0)
            ? MathUtil.clamp(loopPeriodSec, 0.002, 0.100)
            : DEFAULT_LOOP_DT_SEC;
  }

  /**
   * Builds a {@link FaultSupervisor} honoring {@code brownoutShedThresholdVolts} and {@code
   * loopPeriodMs} from {@link FluxFig} {@code parameters.csv}.
   */
  public static FaultSupervisor fromFluxFig(FluxFig fig, int cameraCount) {
    double shedVolts = VOLTAGE_HARD_FLOOR_V;
    double loopDtSec = DEFAULT_LOOP_DT_SEC;
    if (fig != null) {
      if (fig.hasParameter("brownoutShedThresholdVolts")) {
        try {
          double parsed = fig.getDouble("brownoutShedThresholdVolts");
          if (Double.isFinite(parsed) && parsed >= 6.0 && parsed < VOLTAGE_SOFT_THROTTLE_START_V) {
            shedVolts = parsed;
          } else {
            DriverStation.reportWarning(
                "FaultSupervisor: invalid brownoutShedThresholdVolts="
                    + parsed
                    + "; falling back to "
                    + VOLTAGE_HARD_FLOOR_V
                    + " V",
                false);
          }
        } catch (RuntimeException e) {
          DriverStation.reportWarning(
              "FaultSupervisor: failed to parse brownoutShedThresholdVolts: " + e.getMessage(),
              false);
        }
      }
      if (fig.hasParameter("loopPeriodMs")) {
        try {
          double parsedMs = fig.getDouble("loopPeriodMs");
          if (Double.isFinite(parsedMs) && parsedMs >= 2.0 && parsedMs <= 100.0) {
            loopDtSec = parsedMs / 1000.0;
          }
        } catch (RuntimeException ignored) {
          loopDtSec = DEFAULT_LOOP_DT_SEC;
        }
      }
    }
    return new FaultSupervisor(cameraCount, shedVolts, loopDtSec);
  }

  public void setLoopPeriodSeconds(double loopPeriodSec) {
    if (!Double.isFinite(loopPeriodSec) || loopPeriodSec <= 0.0) {
      throw new IllegalArgumentException(
          "FaultSupervisor loopPeriodSec must be finite and > 0 (got " + loopPeriodSec + ")");
    }
    this.loopPeriodSec = MathUtil.clamp(loopPeriodSec, 0.002, 0.100);
  }

  public double getLoopPeriodSeconds() {
    return loopPeriodSec;
  }

  public double getBrownoutShedThresholdVolts() {
    return brownoutShedThresholdVolts;
  }

  public int getEffectiveJamDetectLoops() {
    return Math.max(1, (int) Math.round(JAM_DETECT_DURATION_SEC / loopPeriodSec));
  }

  public int getEffectiveJamReversePulseLoops() {
    return Math.max(1, (int) Math.round(JAM_REVERSE_PULSE_DURATION_SEC / loopPeriodSec));
  }

  public int getEffectiveTagBlackoutLoops() {
    return Math.max(1, (int) Math.round(TAG_BLACKOUT_DURATION_SEC / loopPeriodSec));
  }

  /**
   * Computes the dynamic per-module drive stator current limit (Amps) at the configured loop period
   * to prevent battery brownouts on weak or high-internal-resistance batteries.
   */
  public double updateBatteryProtection(double batteryVoltageV, double estimatedRintMilliOhms) {
    return updateBatteryProtection(batteryVoltageV, estimatedRintMilliOhms, loopPeriodSec);
  }

  /**
   * Computes the dynamic per-module drive stator current limit (Amps) with a battery-voltage
   * low-pass filter, hysteresis ({@code 9.6 V} engage / {@code 10.2 V} release), and a {@code 1.0
   * s} dwell guard so brief voltage sags never cause the robot to surge.
   */
  public double updateBatteryProtection(
      double batteryVoltageV, double estimatedRintMilliOhms, double dtSec) {
    double safeDt = (Double.isFinite(dtSec) && dtSec > 0.0) ? dtSec : loopPeriodSec;
    double rIntScale = 1.0;
    if (Double.isFinite(estimatedRintMilliOhms) && estimatedRintMilliOhms > 20.0) {
      rIntScale = Math.max(0.70, 1.0 - (estimatedRintMilliOhms - 20.0) * 0.02);
    }

    double emergencyThresholdV =
        Math.max(VOLTAGE_EMERGENCY_SAG_V, brownoutShedThresholdVolts + 0.5);
    if (Double.isFinite(batteryVoltageV)) {
      if (!voltageFilterInitialized) {
        filteredBatteryVoltageV = batteryVoltageV;
        voltageFilterInitialized = true;
      } else {
        double alpha =
            (batteryVoltageV < emergencyThresholdV)
                ? 0.50
                : (safeDt / (VOLTAGE_LPF_TIME_CONSTANT_SEC + safeDt));
        filteredBatteryVoltageV += alpha * (batteryVoltageV - filteredBatteryVoltageV);
      }
    }

    if (!voltageThrottleActive && filteredBatteryVoltageV < VOLTAGE_SOFT_THROTTLE_START_V) {
      voltageThrottleActive = true;
    } else if (voltageThrottleActive && filteredBatteryVoltageV >= VOLTAGE_THROTTLE_RELEASE_V) {
      voltageThrottleActive = false;
    }

    double targetVoltageScale = 1.0;
    if (voltageThrottleActive) {
      double span = Math.max(0.2, VOLTAGE_SOFT_THROTTLE_START_V - brownoutShedThresholdVolts);
      double ratio = (filteredBatteryVoltageV - brownoutShedThresholdVolts) / span;
      targetVoltageScale = Math.max(0.60, Math.min(0.95, ratio));
    }

    boolean emergencyDeepSag =
        filteredBatteryVoltageV < emergencyThresholdV
            && targetVoltageScale < appliedVoltageScale - 1e-6;
    if (Math.abs(targetVoltageScale - appliedVoltageScale) > 1e-6
        && (timeSinceVoltageScaleChangeSec >= VOLTAGE_SCALE_MIN_DWELL_SEC - 1e-9
            || emergencyDeepSag)) {
      appliedVoltageScale = targetVoltageScale;
      timeSinceVoltageScaleChangeSec = 0.0;
    } else {
      timeSinceVoltageScaleChangeSec += safeDt;
    }

    activeDriveStatorLimitAmps =
        Math.max(
            MIN_BROWNOUT_GUARD_STATOR_AMPS,
            NOMINAL_DRIVE_STATOR_LIMIT_AMPS * Math.min(rIntScale, appliedVoltageScale));
    return activeDriveStatorLimitAmps;
  }

  public double getFilteredBatteryVoltageV() {
    return filteredBatteryVoltageV;
  }

  /**
   * Audits per-camera pose estimates against consensus pose, quarantining any camera whose mount
   * diverges by more than {@code 8.0 cm} for {@code >= 5} consecutive frames and un-quarantining
   * once it agrees with consensus for {@link #CAMERA_RECOVERY_CONSECUTIVE_FRAMES} consecutive good
   * frames.
   */
  public void auditCameraDiscrepancy(int camIndex, double discrepancyMeters) {
    if (camIndex < 0 || camIndex >= cameraQuarantined.length) {
      return;
    }
    if (!Double.isFinite(discrepancyMeters)
        || discrepancyMeters > CAMERA_OUTLIER_THRESHOLD_METERS) {
      cameraRecoveryStreak[camIndex] = 0;
      cameraOutlierStreak[camIndex]++;
      if (cameraOutlierStreak[camIndex] >= CAMERA_OUTLIER_CONSECUTIVE_FRAMES) {
        cameraQuarantined[camIndex] = true;
      }
    } else {
      cameraOutlierStreak[camIndex] = 0;
      if (cameraQuarantined[camIndex]) {
        cameraRecoveryStreak[camIndex]++;
        if (cameraRecoveryStreak[camIndex] >= CAMERA_RECOVERY_CONSECUTIVE_FRAMES) {
          cameraQuarantined[camIndex] = false;
          cameraRecoveryStreak[camIndex] = 0;
        }
      }
    }
  }

  public boolean isCameraQuarantined(int camIndex) {
    return camIndex >= 0 && camIndex < cameraQuarantined.length && cameraQuarantined[camIndex];
  }

  /**
   * Monitors an indexer/feeder mechanism on the default jam channel for game-piece stall jams and
   * returns the commanded voltage (automatically substituting a reverse unjam pulse when stalled).
   */
  public double filterMechanismCommandVoltage(
      double requestedVoltage, double statorCurrentAmps, double mechanismVelocityRps) {
    return filterMechanismCommandVoltage(
        JAM_CHANNEL_DEFAULT, requestedVoltage, statorCurrentAmps, mechanismVelocityRps);
  }

  /**
   * Monitors an independent mechanism jam channel ({@link #JAM_CHANNEL_INTAKE}, {@link
   * #JAM_CHANNEL_INDEXER}, {@link #JAM_CHANNEL_FEEDER}) with isolated stall/reverse timers,
   * automatically applying a signed opposite-direction {@code 4.0 V} reverse pulse for exactly
   * {@link #getEffectiveJamReversePulseLoops()} cycles when stalled.
   */
  public double filterMechanismCommandVoltage(
      int channel, double requestedVoltage, double statorCurrentAmps, double mechanismVelocityRps) {
    int ch = (channel >= 0 && channel < MAX_JAM_CHANNELS) ? channel : JAM_CHANNEL_DEFAULT;
    if (!Double.isFinite(requestedVoltage) || Math.abs(requestedVoltage) < 1e-6) {
      jamStallCounters[ch] = 0;
      jamReverseCountdowns[ch] = 0;
      jamReverseVoltages[ch] = 0.0;
      return 0.0;
    }
    if (jamReverseCountdowns[ch] > 0) {
      jamReverseCountdowns[ch]--;
      return jamReverseVoltages[ch];
    }
    int detectLoops = getEffectiveJamDetectLoops();
    int reversePulseLoops = getEffectiveJamReversePulseLoops();
    if (Math.abs(requestedVoltage) > 1.0
        && Double.isFinite(statorCurrentAmps)
        && statorCurrentAmps > JAM_CURRENT_THRESHOLD_AMPS
        && Double.isFinite(mechanismVelocityRps)
        && Math.abs(mechanismVelocityRps) < JAM_VELOCITY_THRESHOLD_RPS) {
      jamStallCounters[ch]++;
      if (jamStallCounters[ch] >= detectLoops) {
        jamStallCounters[ch] = 0;
        // Current call emits loop #1 of the reverse pulse; schedule remaining (N - 1) loops.
        jamReverseCountdowns[ch] = Math.max(0, reversePulseLoops - 1);
        jamReverseVoltages[ch] =
            (requestedVoltage >= 0.0) ? JAM_REVERSE_VOLTAGE : -JAM_REVERSE_VOLTAGE;
        channelDejamEvents[ch]++;
        dejamEventsTriggered++;
        return jamReverseVoltages[ch];
      }
    } else {
      jamStallCounters[ch] = 0;
    }
    return requestedVoltage;
  }

  public boolean isChannelUnjamming(int channel) {
    int ch = (channel >= 0 && channel < MAX_JAM_CHANNELS) ? channel : JAM_CHANNEL_DEFAULT;
    return jamReverseCountdowns[ch] > 0;
  }

  public int getChannelReverseCountdown(int channel) {
    int ch = (channel >= 0 && channel < MAX_JAM_CHANNELS) ? channel : JAM_CHANNEL_DEFAULT;
    return jamReverseCountdowns[ch];
  }

  public int dejamEventsTriggered(int channel) {
    int ch = (channel >= 0 && channel < MAX_JAM_CHANNELS) ? channel : JAM_CHANNEL_DEFAULT;
    return channelDejamEvents[ch];
  }

  /** Tracks AprilTag visibility blackouts and returns whether vision is currently in blackout. */
  public boolean updateTagVisibility(int visibleTagCount) {
    if (visibleTagCount <= 0) {
      tagBlackoutLoops++;
    } else {
      tagBlackoutLoops = 0;
    }
    return isTagBlackoutActive();
  }

  public boolean isTagBlackoutActive() {
    return tagBlackoutLoops >= getEffectiveTagBlackoutLoops();
  }

  /** Records a steer absolute encoder fault on the given module (0..3) and returns speed scale. */
  public double reportSteerEncoderFault(int moduleIndex, boolean faulted) {
    if (moduleIndex >= 0 && moduleIndex < 4) {
      steerEncoderFaulted[moduleIndex] = faulted;
    }
    return getSteerFaultSpeedScale();
  }

  /** Returns {@link #STEER_FAULT_SPEED_SCALE} if any swerve steer encoder is faulted, else 1.0. */
  public double getSteerFaultSpeedScale() {
    for (boolean f : steerEncoderFaulted) {
      if (f) {
        return STEER_FAULT_SPEED_SCALE;
      }
    }
    return 1.0;
  }

  public double activeDriveStatorLimitAmps() {
    return activeDriveStatorLimitAmps;
  }

  public int dejamEventsTriggered() {
    return dejamEventsTriggered;
  }

  public int tagBlackoutLoops() {
    return tagBlackoutLoops;
  }

  public void reset() {
    Arrays.fill(cameraOutlierStreak, 0);
    Arrays.fill(cameraRecoveryStreak, 0);
    Arrays.fill(cameraQuarantined, false);
    Arrays.fill(steerEncoderFaulted, false);
    Arrays.fill(jamStallCounters, 0);
    Arrays.fill(jamReverseCountdowns, 0);
    Arrays.fill(jamReverseVoltages, 0.0);
    Arrays.fill(channelDejamEvents, 0);
    dejamEventsTriggered = 0;
    tagBlackoutLoops = 0;
    voltageFilterInitialized = false;
    filteredBatteryVoltageV = 12.6;
    voltageThrottleActive = false;
    appliedVoltageScale = 1.0;
    timeSinceVoltageScaleChangeSec = VOLTAGE_SCALE_MIN_DWELL_SEC;
    activeDriveStatorLimitAmps = NOMINAL_DRIVE_STATOR_LIMIT_AMPS;
  }
}
