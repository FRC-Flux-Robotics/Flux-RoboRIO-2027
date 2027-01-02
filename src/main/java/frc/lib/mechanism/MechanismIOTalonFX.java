package frc.lib.mechanism;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.util.PhoenixSignals;
import frc.lib.util.PhoenixUtil;
import java.util.Locale;

/**
 * Real CTRE TalonFX implementation of {@link MechanismIO} (supports single motor or leader +
 * follower) configured directly from a {@link MechanismSpec}. Enforces &lt;= 60A Stator and &lt;=
 * 40A Supply limits, omits leader soft limits on opposed follower motors, supports {@link
 * NeutralModeValue#Coast} on flywheel mechanisms ({@code Shooter}), clears residual targets on
 * open-loop transitions, and unregisters {@link PhoenixSignals} on {@link #close()}.
 */
public class MechanismIOTalonFX implements MechanismIO, AutoCloseable {
  public static final double PEAK_FORWARD_VOLTAGE = 11.0;
  public static final double PEAK_REVERSE_VOLTAGE = -11.0;

  private final String mechanismName;
  private final boolean configurationValid;
  private final String configurationFailureReason;
  private final boolean busOptimized;
  private boolean inhibited;
  private final TalonFX motor;
  private final TalonFX follower;
  private final GravityTypeValue gravityType;
  private final NeutralModeValue neutralMode;

  private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0);
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final VoltageOut homingVoltageRequest = new VoltageOut(0).withIgnoreSoftwareLimits(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final Slot0Configs slot0Configs = new Slot0Configs();

  private final StatusSignal<Angle> position;
  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Voltage> voltage;
  private final StatusSignal<Temperature> temp;
  private final StatusSignal<Current> followerStatorCurrent;
  private final StatusSignal<Current> followerSupplyCurrent;
  private final int signalGroup;

  public MechanismIOTalonFX(MechanismSpec spec) {
    this(spec, spec.followerMotorId(), spec.invertFollower(), defaultNeutralModeFor(spec));
  }

  public MechanismIOTalonFX(MechanismSpec spec, int followerMotorId, boolean opposeLeader) {
    this(spec, followerMotorId, opposeLeader, defaultNeutralModeFor(spec));
  }

  public MechanismIOTalonFX(
      MechanismSpec spec, int followerMotorId, boolean opposeLeader, NeutralModeValue neutralMode) {
    validateSpec(spec);

    this.mechanismName = spec.mechanism();
    CANBus bus = new CANBus(spec.canBus());
    motor = new TalonFX(spec.motorId(), bus);
    follower = followerMotorId >= 0 ? new TalonFX(followerMotorId, bus) : null;
    this.neutralMode = (neutralMode != null) ? neutralMode : NeutralModeValue.Brake;

    TalonFXConfiguration cfg = buildBaseConfig(spec, this.neutralMode);
    if ("ARM_COSINE".equalsIgnoreCase(spec.gravityType())) {
      gravityType = GravityTypeValue.Arm_Cosine;
    } else {
      gravityType = GravityTypeValue.Elevator_Static;
    }
    cfg.Slot0.GravityType = gravityType;
    slot0Configs.kP = cfg.Slot0.kP;
    slot0Configs.kI = cfg.Slot0.kI;
    slot0Configs.kD = cfg.Slot0.kD;
    slot0Configs.kS = cfg.Slot0.kS;
    slot0Configs.kV = cfg.Slot0.kV;
    slot0Configs.kA = cfg.Slot0.kA;
    slot0Configs.kG = cfg.Slot0.kG;
    slot0Configs.GravityType = gravityType;

    boolean hasSoftLimits = spec.minPosRot() > -9999.0 || spec.maxPosRot() < 9999.0;
    if (hasSoftLimits) {
      cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
      cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = spec.minPosRot();
      cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
      cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = spec.maxPosRot();
    }

    String firstFailure = "";
    String leaderLabel = "Mech-" + spec.mechanism() + "-Leader";
    StatusCode leaderStatus =
        PhoenixUtil.tryUntilOk(
            leaderLabel,
            () -> motor.getConfigurator().apply(cfg, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            5);
    if (!leaderStatus.isOK()) {
      firstFailure = PhoenixUtil.formatFailure(leaderLabel, leaderStatus);
    }
    if (follower != null) {
      TalonFXConfiguration followerCfg = buildBaseConfig(spec, this.neutralMode);
      followerCfg.Slot0.GravityType = gravityType;
      // Never copy leader software limits verbatim onto an opposed follower rotating backwards.
      if (hasSoftLimits && !opposeLeader) {
        followerCfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        followerCfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = spec.minPosRot();
        followerCfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        followerCfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = spec.maxPosRot();
      }
      String followerLabel = "Mech-" + spec.mechanism() + "-Follower";
      StatusCode followerStatus =
          PhoenixUtil.tryUntilOk(
              followerLabel,
              () ->
                  follower
                      .getConfigurator()
                      .apply(followerCfg, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
              5);
      if (firstFailure.isEmpty() && !followerStatus.isOK()) {
        firstFailure = PhoenixUtil.formatFailure(followerLabel, followerStatus);
      }
      Follower followerReq =
          new Follower(
              spec.motorId(),
              opposeLeader ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned);
      String followModeLabel = "Mech-" + spec.mechanism() + "-FollowerMode";
      StatusCode followStatus =
          PhoenixUtil.tryUntilOk(followModeLabel, () -> follower.setControl(followerReq), 3);
      if (firstFailure.isEmpty() && !followStatus.isOK()) {
        firstFailure = PhoenixUtil.formatFailure(followModeLabel, followStatus);
      }
    }

    position = motor.getPosition();
    velocity = motor.getVelocity();
    statorCurrent = motor.getStatorCurrent();
    supplyCurrent = motor.getSupplyCurrent();
    voltage = motor.getMotorVoltage();
    temp = motor.getDeviceTemp();

    String signalFreqLabel = "Mech-" + spec.mechanism() + "-SignalFreq";
    StatusCode signalFreqStatus =
        PhoenixUtil.tryUntilOk(
            signalFreqLabel,
            () ->
                BaseStatusSignal.setUpdateFrequencyForAll(
                    50.0, position, velocity, statorCurrent, supplyCurrent, voltage, temp),
            3);
    if (firstFailure.isEmpty() && !signalFreqStatus.isOK()) {
      firstFailure = PhoenixUtil.formatFailure(signalFreqLabel, signalFreqStatus);
    }

    boolean requiredFrequenciesOk = signalFreqStatus.isOK();
    if (follower != null) {
      followerStatorCurrent = follower.getStatorCurrent();
      followerSupplyCurrent = follower.getSupplyCurrent();
      String followerSigLabel = "Mech-" + spec.mechanism() + "-FollowerSignalFreq";
      StatusCode followerSigStatus =
          PhoenixUtil.tryUntilOk(
              followerSigLabel,
              () ->
                  BaseStatusSignal.setUpdateFrequencyForAll(
                      50.0, followerStatorCurrent, followerSupplyCurrent),
              3);
      if (firstFailure.isEmpty() && !followerSigStatus.isOK()) {
        firstFailure = PhoenixUtil.formatFailure(followerSigLabel, followerSigStatus);
      }
      String followFreqLabel = "Mech-" + spec.mechanism() + "-FollowerLeaderFreq";
      StatusCode followFrequency =
          PhoenixUtil.tryUntilOk(
              followFreqLabel,
              () ->
                  BaseStatusSignal.setUpdateFrequencyForAll(
                      200.0, motor.getDutyCycle(), voltage, motor.getTorqueCurrent()),
              3);
      if (firstFailure.isEmpty() && !followFrequency.isOK()) {
        firstFailure = PhoenixUtil.formatFailure(followFreqLabel, followFrequency);
      }
      requiredFrequenciesOk &= followerSigStatus.isOK() && followFrequency.isOK();
      signalGroup =
          PhoenixSignals.register(
              spec.canBus(),
              position,
              velocity,
              statorCurrent,
              supplyCurrent,
              voltage,
              temp,
              followerStatorCurrent,
              followerSupplyCurrent);
    } else {
      followerStatorCurrent = null;
      followerSupplyCurrent = null;
      signalGroup =
          PhoenixSignals.register(
              spec.canBus(), position, velocity, statorCurrent, supplyCurrent, voltage, temp);
    }

    this.configurationFailureReason = firstFailure;
    this.configurationValid = firstFailure.isEmpty();
    if (requiredFrequenciesOk) {
      this.busOptimized =
          PhoenixUtil.tryUntilOk(
                  "Mech-" + spec.mechanism() + "-OptimizeBus",
                  () ->
                      follower != null
                          ? ParentDevice.optimizeBusUtilizationForAll(motor, follower)
                          : ParentDevice.optimizeBusUtilizationForAll(motor),
                  3)
              .isOK();
    } else {
      this.busOptimized = false;
      DriverStation.reportWarning(
          "Skipped OptimizeBus for mechanism "
              + spec.mechanism()
              + " because a required signal update-rate call failed ("
              + firstFailure
              + ").",
          false);
    }
    if (!configurationValid) {
      inhibitOutputs();
    }
  }

  @Override
  public boolean isConfigurationValid() {
    return configurationValid;
  }

  @Override
  public String getConfigurationFailureReason() {
    return configurationFailureReason;
  }

  public boolean isBusOptimized() {
    return busOptimized;
  }

  public boolean isInhibited() {
    return inhibited;
  }

  /** A failed boot write needs a fresh initialization, not just the next enable edge. */
  public void inhibitOutputs() {
    inhibited = true;
    stop();
    if (follower != null) {
      follower.setControl(neutralRequest);
    }
  }

  private static void validateSpec(MechanismSpec spec) {
    if (spec == null) {
      throw new IllegalArgumentException("MechanismSpec must not be null");
    }
    if (spec.canBus() == null || spec.canBus().isBlank()) {
      throw new IllegalArgumentException(
          "Mechanism " + spec.mechanism() + " canBus must not be blank");
    }
    if (!Double.isFinite(spec.statorLimitAmps())
        || spec.statorLimitAmps() <= 0.0
        || !Double.isFinite(spec.slipCurrentAmps())
        || spec.slipCurrentAmps() <= 0.0
        || spec.statorLimitAmps() > 60.0
        || spec.slipCurrentAmps() > 60.0) {
      throw new IllegalArgumentException(
          "Refusing stator/slip current outside (0, 60]A on "
              + spec.mechanism()
              + " (stator="
              + spec.statorLimitAmps()
              + "A, slip="
              + spec.slipCurrentAmps()
              + "A) to prevent brownouts.");
    }
    if (!Double.isFinite(spec.supplyLimitAmps())
        || spec.supplyLimitAmps() <= 0.0
        || spec.supplyLimitAmps() > 40.0) {
      throw new IllegalArgumentException(
          "Refusing supply current outside (0, 40]A on "
              + spec.mechanism()
              + " (supply="
              + spec.supplyLimitAmps()
              + "A) to prevent breaker trips and brownouts.");
    }
    if (!Double.isFinite(spec.gearRatio()) || spec.gearRatio() <= 0.0) {
      throw new IllegalArgumentException(
          "Mechanism " + spec.mechanism() + " gearRatio must be finite and > 0");
    }
    if (!Double.isFinite(spec.minPosRot())
        || !Double.isFinite(spec.maxPosRot())
        || spec.minPosRot() > spec.maxPosRot()) {
      throw new IllegalArgumentException(
          "Mechanism " + spec.mechanism() + " soft limits must be finite with min <= max");
    }
    if (!areValidGains(spec.kP(), spec.kI(), spec.kD(), spec.kS(), spec.kV(), spec.kG())
        || !Double.isFinite(spec.kA())
        || spec.kA() < 0.0) {
      throw new IllegalArgumentException(
          "Mechanism " + spec.mechanism() + " PID/FF gains must be finite and >= 0");
    }
  }

  private static TalonFXConfiguration buildBaseConfig(
      MechanismSpec spec, NeutralModeValue neutralMode) {
    TalonFXConfiguration cfg = new TalonFXConfiguration();
    cfg.MotorOutput.NeutralMode = neutralMode;
    cfg.MotorOutput.Inverted =
        spec.motorInverted()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    cfg.Voltage.PeakForwardVoltage = PEAK_FORWARD_VOLTAGE;
    cfg.Voltage.PeakReverseVoltage = PEAK_REVERSE_VOLTAGE;
    cfg.CurrentLimits.StatorCurrentLimitEnable = true;
    cfg.CurrentLimits.StatorCurrentLimit = Math.min(spec.statorLimitAmps(), spec.slipCurrentAmps());
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.CurrentLimits.SupplyCurrentLimit = spec.supplyLimitAmps();
    cfg.Feedback.SensorToMechanismRatio = spec.gearRatio();
    cfg.Slot0.kP = spec.kP();
    cfg.Slot0.kI = spec.kI();
    cfg.Slot0.kD = spec.kD();
    cfg.Slot0.kS = spec.kS();
    cfg.Slot0.kV = spec.kV();
    cfg.Slot0.kA = spec.kA();
    cfg.Slot0.kG = spec.kG();
    return cfg;
  }

  /** Resolves {@code mechCanBus} from {@link FluxFig} {@code parameters.csv} with safe fallback. */
  public static String resolveMechanismCanBus(FluxFig fig, String fallback) {
    String safeFallback = (fallback != null && !fallback.isBlank()) ? fallback.trim() : "rio";
    if (fig != null && fig.hasParameter("mechCanBus")) {
      String configured = fig.getString("mechCanBus");
      if (configured != null && !configured.isBlank()) {
        return configured.trim();
      }
    }
    return safeFallback;
  }

  /** Returns Coast for flywheel/shooter mechanisms so high-inertia wheels spin down safely. */
  public static NeutralModeValue defaultNeutralModeFor(MechanismSpec spec) {
    if (spec != null && spec.mechanism() != null) {
      String lower = spec.mechanism().toLowerCase(Locale.ROOT);
      if (lower.contains("shooter") || lower.contains("flywheel")) {
        return NeutralModeValue.Coast;
      }
    }
    return NeutralModeValue.Brake;
  }

  public NeutralModeValue getNeutralMode() {
    return neutralMode;
  }

  /** Reads back the active TalonFXConfiguration registers from hardware/sim. */
  public TalonFXConfiguration readAppliedConfig() {
    TalonFXConfiguration readback = new TalonFXConfiguration();
    StatusCode status =
        PhoenixUtil.tryUntilOk(
            "Mech-ReadCfg",
            () ->
                motor
                    .getConfigurator()
                    .refresh(readback, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            5);
    if (!status.isOK()) {
      throw new IllegalStateException("Failed to read back TalonFX config: " + status);
    }
    return readback;
  }

  /** Reads back the active follower TalonFXConfiguration registers from hardware/sim. */
  public TalonFXConfiguration readAppliedFollowerConfig() {
    if (follower == null) {
      throw new IllegalStateException("Mechanism " + mechanismName + " has no follower motor");
    }
    TalonFXConfiguration readback = new TalonFXConfiguration();
    StatusCode status =
        PhoenixUtil.tryUntilOk(
            "Mech-ReadFollowerCfg",
            () ->
                follower
                    .getConfigurator()
                    .refresh(readback, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            5);
    if (!status.isOK()) {
      throw new IllegalStateException("Failed to read back follower TalonFX config: " + status);
    }
    return readback;
  }

  public TalonFX getMotor() {
    return motor;
  }

  @Override
  public void setPosition(double positionRotations) {
    if (inhibited || !Double.isFinite(positionRotations)) {
      stop();
      return;
    }
    motor.setControl(positionRequest.withPosition(positionRotations));
  }

  @Override
  public void setVelocity(double velocityRPS) {
    if (inhibited || !Double.isFinite(velocityRPS)) {
      stop();
      return;
    }
    motor.setControl(velocityRequest.withVelocity(velocityRPS));
  }

  @Override
  public void setVoltage(double volts) {
    positionRequest.withPosition(0.0);
    velocityRequest.withVelocity(0.0);
    if (inhibited || !Double.isFinite(volts)) {
      stop();
      return;
    }
    motor.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void setHomingVoltage(double volts) {
    positionRequest.withPosition(0.0);
    velocityRequest.withVelocity(0.0);
    if (inhibited || !Double.isFinite(volts)) {
      stop();
      return;
    }
    motor.setControl(homingVoltageRequest.withOutput(volts));
  }

  @Override
  public void setPID(double kP, double kI, double kD, double kS, double kV, double kG) {
    if (!areValidGains(kP, kI, kD, kS, kV, kG)) {
      DriverStation.reportWarning(
          "MechanismIOTalonFX[" + mechanismName + "]: ignoring negative or non-finite PID gains.",
          false);
      return;
    }
    slot0Configs.kP = kP;
    slot0Configs.kI = kI;
    slot0Configs.kD = kD;
    slot0Configs.kS = kS;
    slot0Configs.kV = kV;
    slot0Configs.kG = kG;
    slot0Configs.GravityType = gravityType;
    motor.getConfigurator().apply(slot0Configs, 0.0);
    if (follower != null) {
      follower.getConfigurator().apply(slot0Configs, 0.0);
    }
  }

  private static boolean areValidGains(
      double kP, double kI, double kD, double kS, double kV, double kG) {
    return Double.isFinite(kP)
        && kP >= 0.0
        && Double.isFinite(kI)
        && kI >= 0.0
        && Double.isFinite(kD)
        && kD >= 0.0
        && Double.isFinite(kS)
        && kS >= 0.0
        && Double.isFinite(kV)
        && kV >= 0.0
        && Double.isFinite(kG)
        && kG >= 0.0;
  }

  @Override
  public void stop() {
    positionRequest.withPosition(0.0);
    velocityRequest.withVelocity(0.0);
    motor.setControl(neutralRequest);
  }

  @Override
  public boolean resetPosition() {
    StatusCode status =
        PhoenixUtil.tryUntilOk(
            "Mech-" + mechanismName + "-ResetPos",
            () -> motor.setPosition(0.0, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            3);
    return status.isOK();
  }

  @Override
  public void updateInputs(MechanismIOInputs inputs) {
    boolean leaderReadOk =
        position.getStatus().isOK()
            && velocity.getStatus().isOK()
            && statorCurrent.getStatus().isOK()
            && supplyCurrent.getStatus().isOK()
            && voltage.getStatus().isOK();
    boolean followerReadOk =
        follower == null
            || (followerStatorCurrent.getStatus().isOK()
                && followerSupplyCurrent.getStatus().isOK());
    inputs.positionRotations = position.getValueAsDouble();
    inputs.velocityRPS = velocity.getValueAsDouble();
    double leaderStator = statorCurrent.getValueAsDouble();
    double followerStator =
        followerStatorCurrent != null ? followerStatorCurrent.getValueAsDouble() : 0.0;
    inputs.leaderStatorCurrentA = leaderStator;
    inputs.followerStatorCurrentA = followerStator;
    inputs.statorCurrentA = leaderStator + followerStator;
    inputs.supplyCurrentA =
        supplyCurrent.getValueAsDouble()
            + (followerSupplyCurrent != null ? followerSupplyCurrent.getValueAsDouble() : 0.0);
    inputs.appliedVoltage = voltage.getValueAsDouble();
    inputs.tempCelsius = temp.getValueAsDouble();
    inputs.motorConnected =
        !inhibited && PhoenixSignals.isOK(signalGroup) && leaderReadOk && followerReadOk;
  }

  @Override
  public void close() {
    PhoenixSignals.unregister(signalGroup);
    // TalonFX.close() leaves Phoenix 6's native 20 Hz periodic TX slot active; send a one-shot
    // 0 Hz NeutralOut so closed mechanisms do not override later sim devices on the same ID.
    NeutralOut oneShotNeutral = new NeutralOut().withUpdateFreqHz(0.0);
    motor.setControl(oneShotNeutral);
    motor.close();
    if (follower != null) {
      follower.setControl(oneShotNeutral);
      follower.close();
    }
  }
}
