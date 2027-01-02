package frc.lib.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.sim.ChassisReference;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.drive.SwerveConfig.CornerConfig;
import frc.lib.util.PhoenixSignals;
import frc.lib.util.PhoenixUtil;
import java.util.List;
import java.util.Locale;
import java.util.Queue;

/**
 * Real CTRE Kraken X60 + CANcoder adapter for {@link ModuleIO}. Enforces &lt;= 60A Stator / &lt;=
 * 40A Supply / &lt;= 60A Slip current limits, routes all azimuth-coupling subtractions through
 * {@link #compensateDriveRotationsForAzimuth(double, double, double, double)}, reuses pre-allocated
 * CTRE control requests, registers 250 Hz odometry signals with {@link PhoenixOdometryThread}, and
 * unregisters {@link PhoenixSignals} on {@link #close()}.
 */
public class ModuleIOTalonFX implements ModuleIO, AutoCloseable {
  /**
   * Keep RemoteCANcoder matching proven 2026 New_Robot until steer motor vs. CANcoder polarity is
   * verified in Tuner X (avoids unverified automatic FusedCANcoder polarity inversion on Pro
   * buses).
   */
  public static final boolean ENABLE_FUSED_CANCODER = false;

  private final TalonFX driveTalon;
  private final TalonFX turnTalon;
  private final CANcoder cancoder;
  private final SwerveConfig swerveConfig;

  private final VelocityVoltage driveVelocityReq = new VelocityVoltage(0).withSlot(0);
  private final MotionMagicExpoVoltage turnPositionReq = new MotionMagicExpoVoltage(0).withSlot(0);
  private final VoltageOut driveVoltsReq = new VoltageOut(0);
  private final VoltageOut turnVoltsReq = new VoltageOut(0);
  private final NeutralOut neutralReq = new NeutralOut();
  private final Slot0Configs driveSlot0Configs = new Slot0Configs();
  private double lastAppliedDriveKp;

  private final StatusSignal<Angle> drivePosition;
  private final StatusSignal<AngularVelocity> driveVelocity;
  private final StatusSignal<Voltage> driveAppliedVolts;
  private final StatusSignal<Current> driveStatorCurrent;
  private final StatusSignal<Current> driveSupplyCurrent;

  private final StatusSignal<Angle> turnAbsolutePosition;
  private final StatusSignal<MagnetHealthValue> turnMagnetHealth;
  private final StatusSignal<Angle> turnPosition;
  private final StatusSignal<AngularVelocity> turnVelocity;
  private final StatusSignal<Voltage> turnAppliedVolts;
  private final StatusSignal<Current> turnStatorCurrent;
  private final StatusSignal<Current> turnSupplyCurrent;

  private final int driveSignalGroup;
  private final int turnSignalGroup;
  private final boolean usingFusedCancoder;
  private final boolean configurationValid;
  private final String configurationFailureReason;
  private final boolean busOptimized;
  private final Queue<Double> timestampQueue;
  private final Queue<Double> drivePositionQueue;
  private final Queue<Double> turnPositionQueue;

  public ModuleIOTalonFX(SwerveConfig swerveConfig, CornerConfig corner) {
    this(swerveConfig, corner, null);
  }

  ModuleIOTalonFX(SwerveConfig swerveConfig, CornerConfig corner, Boolean proCanFdOverride) {
    if (swerveConfig == null) {
      throw new IllegalArgumentException("ModuleIOTalonFX swerveConfig must not be null");
    }
    if (corner == null) {
      throw new IllegalArgumentException("ModuleIOTalonFX corner must not be null");
    }
    if (swerveConfig.driveStatorLimitAmps() > 60.0 || swerveConfig.driveSlipCurrentAmps() > 60.0) {
      throw new IllegalArgumentException(
          "Refusing swerve drive stator/slip current > 60.0A on corner "
              + corner.name()
              + " (stator="
              + swerveConfig.driveStatorLimitAmps()
              + "A, slip="
              + swerveConfig.driveSlipCurrentAmps()
              + "A) to prevent battery brownouts.");
    }
    if (swerveConfig.driveSupplyLimitAmps() > 40.0) {
      throw new IllegalArgumentException(
          "Refusing swerve drive supply current > 40.0A on corner " + corner.name());
    }

    this.swerveConfig = swerveConfig;
    double bootStatorLimitAmps =
        Math.min(swerveConfig.driveStatorLimitAmps(), swerveConfig.driveSlipCurrentAmps());

    CANBus bus = new CANBus(swerveConfig.canBus());
    this.driveTalon = new TalonFX(corner.driveMotorId(), bus);
    this.turnTalon = new TalonFX(corner.turnMotorId(), bus);
    this.cancoder = new CANcoder(corner.cancoderId(), bus);

    CANcoderConfiguration cancoderCfg = new CANcoderConfiguration();
    cancoderCfg.MagnetSensor.MagnetOffset = corner.encoderOffsetRot();
    StatusCode encoderStatus =
        PhoenixUtil.tryUntilOk(
            "Module-" + corner.name() + "-CANcoder",
            () ->
                cancoder
                    .getConfigurator()
                    .apply(cancoderCfg, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            5);

    TalonFXConfiguration driveCfg = new TalonFXConfiguration();
    driveCfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    boolean invertDrive = corner.invertDrive();
    driveCfg.MotorOutput.Inverted =
        invertDrive ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    driveCfg.Feedback.SensorToMechanismRatio = swerveConfig.driveGearRatio();
    driveCfg.CurrentLimits.StatorCurrentLimitEnable = true;
    driveCfg.CurrentLimits.StatorCurrentLimit = bootStatorLimitAmps;
    driveCfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveCfg.CurrentLimits.SupplyCurrentLimit = swerveConfig.driveSupplyLimitAmps();
    driveCfg.Slot0.kP = swerveConfig.driveKp();
    driveCfg.Slot0.kI = swerveConfig.driveKi();
    driveCfg.Slot0.kD = swerveConfig.driveKd();
    driveCfg.Slot0.kS = swerveConfig.driveKs();
    driveCfg.Slot0.kV = swerveConfig.driveKv();
    driveCfg.Slot0.kA = swerveConfig.driveKa();
    driveSlot0Configs.kP = driveCfg.Slot0.kP;
    driveSlot0Configs.kI = driveCfg.Slot0.kI;
    driveSlot0Configs.kD = driveCfg.Slot0.kD;
    driveSlot0Configs.kS = driveCfg.Slot0.kS;
    driveSlot0Configs.kV = driveCfg.Slot0.kV;
    driveSlot0Configs.kA = driveCfg.Slot0.kA;
    lastAppliedDriveKp = driveCfg.Slot0.kP;
    StatusCode driveStatus =
        PhoenixUtil.tryUntilOk(
            "Module-" + corner.name() + "-Drive",
            () ->
                driveTalon
                    .getConfigurator()
                    .apply(driveCfg, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            5);
    driveTalon.getSimState().Orientation =
        invertDrive
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
    StatusCode zeroStatus =
        PhoenixUtil.tryUntilOk(
            "Module-" + corner.name() + "-DriveResetPos",
            () -> driveTalon.setPosition(0.0, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            3);

    String busLower = swerveConfig.canBus().toLowerCase(Locale.ROOT);
    boolean can20Bus = "rio".equals(busLower) || busLower.startsWith("can_s");
    boolean proCanFdReady =
        (proCanFdOverride != null)
            ? proCanFdOverride.booleanValue()
            : (ENABLE_FUSED_CANCODER
                && !can20Bus
                && bus.isNetworkFD()
                && Boolean.TRUE.equals(turnTalon.getIsProLicensed().refresh().getValue()));
    TalonFXConfiguration turnCfg = new TalonFXConfiguration();
    turnCfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    turnCfg.MotorOutput.Inverted =
        corner.invertTurn()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    turnCfg.Feedback.FeedbackRemoteSensorID = corner.cancoderId();
    turnCfg.Feedback.FeedbackSensorSource =
        proCanFdReady
            ? FeedbackSensorSourceValue.FusedCANcoder
            : FeedbackSensorSourceValue.RemoteCANcoder;
    turnCfg.Feedback.RotorToSensorRatio = swerveConfig.turnGearRatio();
    turnCfg.ClosedLoopGeneral.ContinuousWrap = true;
    turnCfg.CurrentLimits.StatorCurrentLimitEnable = true;
    turnCfg.CurrentLimits.StatorCurrentLimit = swerveConfig.turnStatorLimitAmps();
    turnCfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    turnCfg.CurrentLimits.SupplyCurrentLimit = swerveConfig.turnSupplyLimitAmps();
    turnCfg.Slot0.kP = swerveConfig.turnKp();
    turnCfg.Slot0.kD = swerveConfig.turnKd();
    turnCfg.Slot0.kS = 0.1;
    turnCfg.Slot0.kV = 1.5;
    turnCfg.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;
    turnCfg.MotionMagic.MotionMagicExpo_kV = 1.5;
    turnCfg.MotionMagic.MotionMagicExpo_kA = 0.1;
    String turnLabel = "Module-" + corner.name() + "-Turn";
    StatusCode turnApplyStatus =
        proCanFdReady
            ? PhoenixUtil.tryOptionalUntilOk(
                turnLabel,
                () ->
                    turnTalon
                        .getConfigurator()
                        .apply(turnCfg, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
                5)
            : PhoenixUtil.tryUntilOk(
                turnLabel,
                () ->
                    turnTalon
                        .getConfigurator()
                        .apply(turnCfg, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
                5);
    boolean fusedApplied = proCanFdReady && turnApplyStatus.isOK();
    if (proCanFdReady && !turnApplyStatus.isOK()) {
      turnCfg.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
      turnLabel = "Module-" + corner.name() + "-TurnFallback";
      turnApplyStatus =
          PhoenixUtil.tryUntilOk(
              turnLabel,
              () ->
                  turnTalon
                      .getConfigurator()
                      .apply(turnCfg, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
              3);
    }
    this.usingFusedCancoder = fusedApplied;
    turnTalon.getSimState().Orientation =
        corner.invertTurn()
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;

    drivePosition = driveTalon.getPosition();
    driveVelocity = driveTalon.getVelocity();
    driveAppliedVolts = driveTalon.getMotorVoltage();
    driveStatorCurrent = driveTalon.getStatorCurrent();
    driveSupplyCurrent = driveTalon.getSupplyCurrent();

    turnAbsolutePosition = cancoder.getAbsolutePosition();
    turnMagnetHealth = cancoder.getMagnetHealth();
    turnPosition = turnTalon.getPosition();
    turnVelocity = turnTalon.getVelocity();
    turnAppliedVolts = turnTalon.getMotorVoltage();
    turnStatorCurrent = turnTalon.getStatorCurrent();
    turnSupplyCurrent = turnTalon.getSupplyCurrent();

    String signalFreqLabel = "Module-" + corner.name() + "-SignalFreq";
    StatusCode signalFreqStatus =
        PhoenixUtil.tryUntilOk(
            signalFreqLabel,
            () ->
                BaseStatusSignal.setUpdateFrequencyForAll(
                    50.0,
                    driveAppliedVolts,
                    driveStatorCurrent,
                    driveSupplyCurrent,
                    turnAbsolutePosition,
                    turnMagnetHealth,
                    turnAppliedVolts,
                    turnStatorCurrent,
                    turnSupplyCurrent),
            3);

    // Odometry position/velocity signals are owned exclusively by 250 Hz PhoenixOdometryThread
    // under ODOMETRY_LOCK to eliminate dual-thread CTRE StatusSignal refresh races.
    driveSignalGroup =
        PhoenixSignals.register(
            swerveConfig.canBus(), driveAppliedVolts, driveStatorCurrent, driveSupplyCurrent);
    turnSignalGroup =
        PhoenixSignals.register(
            swerveConfig.canBus(),
            turnAbsolutePosition,
            turnMagnetHealth,
            turnAppliedVolts,
            turnStatorCurrent,
            turnSupplyCurrent);

    PhoenixOdometryThread odomThread = PhoenixOdometryThread.getInstance();
    double odomFreqHz = swerveConfig.odometryFrequencyHz();
    odomThread.setOdometryFrequencyHz(odomFreqHz);
    timestampQueue = odomThread.makeTimestampQueue();
    var driveOdomReg =
        odomThread.registerLatencyCompensatedSignalChecked(
            "Module-" + corner.name() + "-DriveOdom", drivePosition, driveVelocity);
    var turnOdomReg =
        odomThread.registerLatencyCompensatedSignalChecked(
            "Module-" + corner.name() + "-TurnOdom", turnPosition, turnVelocity);
    drivePositionQueue = driveOdomReg.queue();
    turnPositionQueue = turnOdomReg.queue();

    String feedbackLabel = "Module-" + corner.name() + "-CANcoderFeedbackFreq";
    StatusCode feedbackStatus =
        PhoenixUtil.tryUntilOk(
            feedbackLabel,
            () ->
                BaseStatusSignal.setUpdateFrequencyForAll(
                    odomFreqHz, cancoder.getPosition(), cancoder.getVelocity()),
            3);

    // A successful remote fallback is safe even if the optional fused request failed.
    String firstFailure = "";
    if (!encoderStatus.isOK()) {
      firstFailure =
          PhoenixUtil.formatFailure("Module-" + corner.name() + "-CANcoder", encoderStatus);
    } else if (!driveStatus.isOK()) {
      firstFailure = PhoenixUtil.formatFailure("Module-" + corner.name() + "-Drive", driveStatus);
    } else if (!zeroStatus.isOK()) {
      firstFailure =
          PhoenixUtil.formatFailure("Module-" + corner.name() + "-DriveResetPos", zeroStatus);
    } else if (!turnApplyStatus.isOK()) {
      firstFailure = PhoenixUtil.formatFailure(turnLabel, turnApplyStatus);
    } else if (!signalFreqStatus.isOK()) {
      firstFailure = PhoenixUtil.formatFailure(signalFreqLabel, signalFreqStatus);
    } else if (!driveOdomReg.isOk()) {
      firstFailure = driveOdomReg.failureReason();
    } else if (!turnOdomReg.isOk()) {
      firstFailure = turnOdomReg.failureReason();
    } else if (!feedbackStatus.isOK()) {
      firstFailure = PhoenixUtil.formatFailure(feedbackLabel, feedbackStatus);
    }
    this.configurationFailureReason = firstFailure;
    this.configurationValid = firstFailure.isEmpty();

    boolean requiredFrequenciesOk =
        signalFreqStatus.isOK()
            && driveOdomReg.isOk()
            && turnOdomReg.isOk()
            && feedbackStatus.isOK();
    if (requiredFrequenciesOk) {
      this.busOptimized =
          PhoenixUtil.tryUntilOk(
                  "Module-" + corner.name() + "-OptimizeBus",
                  () -> ParentDevice.optimizeBusUtilizationForAll(driveTalon, turnTalon, cancoder),
                  3)
              .isOK();
    } else {
      this.busOptimized = false;
      DriverStation.reportWarning(
          "Skipped OptimizeBus for module "
              + corner.name()
              + " because a required signal update-rate call failed ("
              + firstFailure
              + ").",
          false);
    }
    if (!configurationValid) {
      stop();
    }
  }

  /** Reads back the applied drive motor TalonFXConfiguration registers for Tier 3 verification. */
  public TalonFXConfiguration readAppliedDriveConfig() {
    TalonFXConfiguration readback = new TalonFXConfiguration();
    StatusCode status =
        PhoenixUtil.tryUntilOk(
            "Module-ReadDriveCfg",
            () ->
                driveTalon
                    .getConfigurator()
                    .refresh(readback, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            5);
    if (!status.isOK()) {
      throw new IllegalStateException("Failed to read back drive TalonFX config: " + status);
    }
    return readback;
  }

  /** Reads back the applied steer motor TalonFXConfiguration registers for Tier 3 verification. */
  public TalonFXConfiguration readAppliedTurnConfig() {
    TalonFXConfiguration readback = new TalonFXConfiguration();
    StatusCode status =
        PhoenixUtil.tryUntilOk(
            "Module-ReadTurnCfg",
            () ->
                turnTalon
                    .getConfigurator()
                    .refresh(readback, PhoenixUtil.DEFAULT_CAN_CALL_TIMEOUT_SECONDS),
            5);
    if (!status.isOK()) {
      throw new IllegalStateException("Failed to read back turn TalonFX config: " + status);
    }
    return readback;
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

  public boolean isUsingFusedCANcoder() {
    return usingFusedCancoder;
  }

  public TalonFX getDriveTalon() {
    return driveTalon;
  }

  public TalonFX getTurnTalon() {
    return turnTalon;
  }

  public CANcoder getCancoder() {
    return cancoder;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    if (!configurationValid || !Double.isFinite(velocityRadPerSec)) {
      stop();
      return;
    }
    double velocityRotPerSec = Units.radiansToRotations(velocityRadPerSec);
    driveTalon.setControl(driveVelocityReq.withVelocity(velocityRotPerSec));
  }

  @Override
  public void setTurnPosition(Rotation2d angle) {
    if (!configurationValid) {
      stop();
      return;
    }
    if (angle == null || !Double.isFinite(angle.getRadians())) {
      return;
    }
    turnTalon.setControl(turnPositionReq.withPosition(angle.getRotations()));
  }

  @Override
  public void setDriveOpenLoop(double volts) {
    if (!configurationValid || !Double.isFinite(volts)) {
      stop();
      return;
    }
    driveTalon.setControl(driveVoltsReq.withOutput(volts));
  }

  @Override
  public void setTurnOpenLoop(double volts) {
    if (!configurationValid || !Double.isFinite(volts)) {
      stop();
      return;
    }
    turnTalon.setControl(turnVoltsReq.withOutput(volts));
  }

  @Override
  public void setDriveKp(double kP) {
    if (!Double.isFinite(kP) || kP < 0.0 || Double.compare(kP, lastAppliedDriveKp) == 0) {
      return;
    }
    driveSlot0Configs.kP = kP;
    lastAppliedDriveKp = kP;
    driveTalon.getConfigurator().apply(driveSlot0Configs, 0.0);
  }

  @Override
  public void stop() {
    driveTalon.setControl(neutralReq);
    turnTalon.setControl(neutralReq);
  }

  /**
   * Removes coaxial swerve azimuth-to-drive bevel gear coupling from wheel rotations: rotating the
   * steer shaft by {@code turnRot} introduces {@code couplingRatio / driveGearRatio} phantom wheel
   * rotations on the drive encoder.
   */
  public static double compensateDriveRotationsForAzimuth(
      double rawDriveWheelRot, double turnRot, double couplingRatio, double driveGearRatio) {
    if (!Double.isFinite(rawDriveWheelRot) || !Double.isFinite(turnRot) || driveGearRatio <= 1e-6) {
      return Double.isFinite(rawDriveWheelRot) ? rawDriveWheelRot : 0.0;
    }
    return rawDriveWheelRot - (turnRot * couplingRatio / driveGearRatio);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    inputs.driveAppliedVolts = driveAppliedVolts.getValueAsDouble();
    inputs.driveStatorCurrentAmps = driveStatorCurrent.getValueAsDouble();
    inputs.driveSupplyCurrentAmps = driveSupplyCurrent.getValueAsDouble();

    inputs.usingFusedCancoder = usingFusedCancoder;
    inputs.turnAbsolutePosition = Rotation2d.fromRotations(turnAbsolutePosition.getValueAsDouble());
    MagnetHealthValue magnetHealth = turnMagnetHealth.getValue();
    inputs.turnEncoderMagnetHealthy =
        turnMagnetHealth.getStatus().isOK()
            && (magnetHealth == MagnetHealthValue.Magnet_Green
                || magnetHealth == MagnetHealthValue.Magnet_Orange);
    inputs.turnAppliedVolts = turnAppliedVolts.getValueAsDouble();
    inputs.turnStatorCurrentAmps = turnStatorCurrent.getValueAsDouble();
    inputs.turnSupplyCurrentAmps = turnSupplyCurrent.getValueAsDouble();

    double rawDrivePosRot = drivePosition.getValueAsDouble();
    double rawDriveVelRps = driveVelocity.getValueAsDouble();
    double rawTurnPosRot = turnPosition.getValueAsDouble();
    double rawTurnVelRps = turnVelocity.getValueAsDouble();
    boolean driveSigOk = drivePosition.getStatus().isOK() && driveVelocity.getStatus().isOK();
    boolean turnSigOk = turnPosition.getStatus().isOK() && turnVelocity.getStatus().isOK();

    double couplingRatio = swerveConfig.couplingRatio();
    double driveGearRatio = swerveConfig.driveGearRatio();

    inputs.driveConnected = PhoenixSignals.isOK(driveSignalGroup) && driveSigOk;
    inputs.drivePositionRad =
        Units.rotationsToRadians(
            compensateDriveRotationsForAzimuth(
                rawDrivePosRot, rawTurnPosRot, couplingRatio, driveGearRatio));
    inputs.driveVelocityRadPerSec =
        Units.rotationsToRadians(
            compensateDriveRotationsForAzimuth(
                rawDriveVelRps, rawTurnVelRps, couplingRatio, driveGearRatio));

    inputs.turnConnected = PhoenixSignals.isOK(turnSignalGroup) && turnSigOk;
    inputs.turnPosition = Rotation2d.fromRotations(rawTurnPosRot);
    inputs.turnVelocityRadPerSec = Units.rotationsToRadians(rawTurnVelRps);

    double[] drainedTimestamps;
    double[] drainedDriveRot;
    double[] drainedTurnRot;
    PhoenixOdometryThread.ODOMETRY_LOCK.lock();
    try {
      int n =
          Math.min(
              timestampQueue.size(), Math.min(drivePositionQueue.size(), turnPositionQueue.size()));
      // Registration can span sampler ticks. Only the newest n entries share a timestamp.
      while (timestampQueue.size() > n) {
        timestampQueue.poll();
      }
      while (drivePositionQueue.size() > n) {
        drivePositionQueue.poll();
      }
      while (turnPositionQueue.size() > n) {
        turnPositionQueue.poll();
      }
      drainedTimestamps = new double[n];
      drainedDriveRot = new double[n];
      drainedTurnRot = new double[n];
      for (int i = 0; i < n; i++) {
        drainedTimestamps[i] = timestampQueue.remove();
        drainedDriveRot[i] = drivePositionQueue.remove();
        drainedTurnRot[i] = turnPositionQueue.remove();
      }
    } finally {
      PhoenixOdometryThread.ODOMETRY_LOCK.unlock();
    }

    inputs.odometryTimestamps = drainedTimestamps;
    inputs.odometryDrivePositionsRad = new double[drainedDriveRot.length];
    inputs.odometryTurnPositions = new Rotation2d[drainedTurnRot.length];
    for (int i = 0; i < drainedDriveRot.length; i++) {
      // The live telemetry helper substitutes zero for a bad drive reading. That would look
      // like an encoder reset to odometry, so retain the sampler's invalid marker instead.
      double compensatedDriveRot =
          Double.isFinite(drainedDriveRot[i]) && Double.isFinite(drainedTurnRot[i])
              ? compensateDriveRotationsForAzimuth(
                  drainedDriveRot[i], drainedTurnRot[i], couplingRatio, driveGearRatio)
              : Double.NaN;
      inputs.odometryDrivePositionsRad[i] = Units.rotationsToRadians(compensatedDriveRot);
      inputs.odometryTurnPositions[i] = Rotation2d.fromRotations(drainedTurnRot[i]);
    }
  }

  @Override
  public void close() {
    PhoenixSignals.unregister(driveSignalGroup);
    PhoenixSignals.unregister(turnSignalGroup);
    PhoenixOdometryThread.getInstance()
        .unregisterConsumer(
            List.of(drivePosition, driveVelocity, turnPosition, turnVelocity),
            List.of(drivePositionQueue, turnPositionQueue),
            timestampQueue);
    // TalonFX.close() leaves Phoenix 6's native 20 Hz NeutralOut TX slot active; send a one-shot
    // 0 Hz NeutralOut so closed modules do not override later sim devices on the same ID.
    NeutralOut oneShotNeutral = new NeutralOut().withUpdateFreqHz(0.0);
    driveTalon.setControl(oneShotNeutral);
    turnTalon.setControl(oneShotNeutral);
    driveTalon.close();
    turnTalon.close();
    cancoder.close();
  }
}
