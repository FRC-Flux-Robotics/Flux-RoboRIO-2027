package frc.lib.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.drive.GyroIO.GyroIOInputs;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import frc.lib.util.FieldPositions.FieldProfile;
import frc.lib.util.SafeAutoBuilder;
import frc.lib.vision.Vision;
import java.util.Optional;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.locks.Condition;
import java.util.concurrent.locks.Lock;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Pure AdvantageKit 250 Hz Swerve Drive subsystem ({@code Drive} + {@code GyroIO} + 4x {@code
 * ModuleIO}) with an injected atomic odometry snapshot {@link Lock} port, immutable {@link
 * FieldFrame} injection, {@link VirtualGeofence} enforcement on bounded profiles, real acceleration
 * slew-rate limiting, optional {@link CarpetSlipSim} in simulation, PathPlanner {@link AutoBuilder}
 * configuration from {@link SwerveConfig}, radial X-lock headings, and {@link FaultSupervisor}
 * brownout &amp; steer-encoder fault throttling.
 */
public class Drive extends SubsystemBase {
  public static final double MIN_LINEAR_SPEED_MPS = 0.25;
  public static final double MAX_LINEAR_SPEED_MPS = 6.0;
  public static final double MIN_ANGULAR_SPEED_RAD_PER_SEC = 0.5;
  public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 12.0;
  public static final double NOMINAL_MAX_LINEAR_ACCEL_MPS2 = 9.0;
  public static final double NOMINAL_MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ = 20.0;
  public static final double MIN_ACCEL_SCALE = 0.25;

  /**
   * Wait-free no-op {@link Lock} used in deterministic {@code Mode.REPLAY} and {@code Mode.SIM}.
   */
  public static final Lock NO_OP_LOCK =
      new Lock() {
        @Override
        public void lock() {}

        @Override
        public void lockInterruptibly() {}

        @Override
        public boolean tryLock() {
          return true;
        }

        @Override
        public boolean tryLock(long time, TimeUnit unit) {
          return true;
        }

        @Override
        public void unlock() {}

        @Override
        public Condition newCondition() {
          throw new UnsupportedOperationException("NO_OP_LOCK does not support Conditions");
        }
      };

  private final SwerveConfig config;
  private final GyroIO gyroIo;
  private final GyroIOInputs gyroInputs = new GyroIOInputs();
  private final Lock odometryLock;
  private final Supplier<FieldFrame> fieldFrameSupplier;
  private final Module[] modules = new Module[4];
  private final SwerveDriveKinematics kinematics;
  private final SwerveDrivePoseEstimator poseEstimator;
  private final RobotConfig pathPlannerRobotConfig;
  private final Rotation2d[] xLockHeadings = new Rotation2d[4];
  private final SwerveModuleState[] xLockStates = new SwerveModuleState[4];

  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private double unwrappedGyroYawRad = 0.0;
  private final SwerveModulePosition[] lastModulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private final double[] wheelOffsetsMeters = new double[4];
  private boolean rebaseWheels;
  private boolean rebaseGyro;
  private boolean usingOnboardFallback;
  private Rotation2d gyroOffset;
  private final SwerveModulePosition[] scratchModuleDeltas =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private final SwerveModuleState[] scratchMeasuredStates = new SwerveModuleState[4];
  private final ChassisSpeeds lastCommandedSpeeds = new ChassisSpeeds();
  private final ChassisSpeeds scratchTargetSpeeds = new ChassisSpeeds();
  private final ChassisSpeeds scratchZeroSpeeds = new ChassisSpeeds();

  private boolean outputsInhibited;
  private String configurationFailureReason = "";
  private double loopPeriodSec = 0.020;
  private double maxAccelScale = 1.0;
  private double brownoutDemandScale = 1.0;
  private double steerFaultSpeedScale = 1.0;
  private double runtimeMaxLinearSpeedMps;
  private double runtimeMaxAngularSpeedRadPerSec;
  private double runtimeDriveKp;
  private int totalOdometrySamplesIntegrated = 0;
  private double lastVisionTimestampSec = -1.0;
  private BooleanSupplier geofenceDeadManSupplier = () -> false;
  private boolean geofenceBlockedLastCommand = false;
  private String lastGeofenceBlockReason = "";
  private CarpetSlipSim carpetSlipSim = null;

  public Drive(SwerveConfig config, GyroIO gyroIo, ModuleIO... moduleIos) {
    this(config, gyroIo, NO_OP_LOCK, FieldPositions::getActiveFrame, moduleIos);
  }

  public Drive(
      SwerveConfig config,
      GyroIO gyroIo,
      Lock odometryLock,
      FieldFrame fieldFrame,
      ModuleIO... moduleIos) {
    this(
        config,
        gyroIo,
        odometryLock,
        (fieldFrame != null) ? () -> fieldFrame : FieldPositions::getActiveFrame,
        moduleIos);
  }

  public Drive(
      SwerveConfig config,
      GyroIO gyroIo,
      Lock odometryLock,
      Supplier<FieldFrame> fieldFrameSupplier,
      ModuleIO... moduleIos) {
    if (config == null) {
      CommandScheduler.getInstance().unregisterSubsystem(this);
      throw new IllegalArgumentException("Drive SwerveConfig must not be null");
    }
    if (gyroIo == null) {
      CommandScheduler.getInstance().unregisterSubsystem(this);
      throw new IllegalArgumentException("Drive GyroIO must not be null");
    }
    if (moduleIos == null || moduleIos.length != 4) {
      CommandScheduler.getInstance().unregisterSubsystem(this);
      throw new IllegalArgumentException("Drive requires exactly 4 ModuleIO instances");
    }
    this.config = config;
    this.gyroIo = gyroIo;
    // Drive.periodic() indexes all odometry samples by Module0 timestamps; skip duplicate gyro
    // copy.
    this.gyroInputs.logOdometryTimestamps = false;
    this.odometryLock = (odometryLock != null) ? odometryLock : NO_OP_LOCK;
    this.fieldFrameSupplier =
        (fieldFrameSupplier != null) ? fieldFrameSupplier : FieldPositions::getActiveFrame;
    this.runtimeMaxLinearSpeedMps =
        clampBootSpeed(
            "maxLinearSpeedMps",
            config.maxLinearSpeedMps(),
            MIN_LINEAR_SPEED_MPS,
            MAX_LINEAR_SPEED_MPS,
            "m/s");
    this.runtimeMaxAngularSpeedRadPerSec =
        clampBootSpeed(
            "maxAngularSpeedRadPerSec",
            config.maxAngularSpeedRadPerSec(),
            MIN_ANGULAR_SPEED_RAD_PER_SEC,
            MAX_ANGULAR_SPEED_RAD_PER_SEC,
            "rad/s");
    this.runtimeDriveKp = config.driveKp();

    boolean configured = gyroIo.isConfigurationValid();
    String firstFailure = "";
    if (!gyroIo.isConfigurationValid()) {
      String reason = gyroIo.getConfigurationFailureReason();
      firstFailure = (reason != null && !reason.isBlank()) ? reason : "Gyro configuration failed";
    }
    Translation2d[] moduleTranslations = new Translation2d[4];
    for (int i = 0; i < 4; i++) {
      boolean modOk = moduleIos[i].isConfigurationValid();
      configured &= modOk;
      if (!modOk && firstFailure.isEmpty()) {
        String reason = moduleIos[i].getConfigurationFailureReason();
        firstFailure =
            (reason != null && !reason.isBlank())
                ? reason
                : ("Module-" + config.corners()[i].name() + " configuration failed");
      }
      modules[i] = new Module(moduleIos[i], i, config.wheelRadiusMeters());
      moduleTranslations[i] = config.corners()[i].moduleTranslation();
      xLockHeadings[i] = moduleTranslations[i].getAngle();
      xLockStates[i] = new SwerveModuleState(0.0, xLockHeadings[i]);
      scratchMeasuredStates[i] = new SwerveModuleState();
    }
    this.configurationFailureReason = firstFailure;
    Logger.recordOutput("Drive/ConfigurationValid", configured);
    Logger.recordOutput("Drive/ConfigurationFailureReason", firstFailure);
    if (!configured) {
      inhibitOutputs(firstFailure);
    }
    kinematics = new SwerveDriveKinematics(moduleTranslations);
    poseEstimator =
        new SwerveDrivePoseEstimator(
            kinematics, rawGyroRotation, lastModulePositions, Pose2d.kZero);
    this.pathPlannerRobotConfig = buildPathPlannerRobotConfig(config, moduleTranslations);
    configurePathPlanner();
  }

  private RobotConfig buildPathPlannerRobotConfig(
      SwerveConfig swerveConfig, Translation2d[] moduleTranslations) {
    double effectiveStatorAmps =
        Math.min(swerveConfig.driveStatorLimitAmps(), swerveConfig.driveSlipCurrentAmps());
    ModuleConfig ppModuleConfig =
        new ModuleConfig(
            swerveConfig.wheelRadiusMeters(),
            runtimeMaxLinearSpeedMps,
            swerveConfig.wheelCof(),
            DCMotor.getKrakenX60Foc(1),
            swerveConfig.driveGearRatio(),
            effectiveStatorAmps,
            1);
    return new RobotConfig(
        swerveConfig.robotMassKg(),
        swerveConfig.robotMoiKgM2(),
        ppModuleConfig,
        moduleTranslations[0],
        moduleTranslations[1],
        moduleTranslations[2],
        moduleTranslations[3]);
  }

  private void configurePathPlanner() {
    if (AutoBuilder.isConfigured() && !RobotBase.isReal()) {
      AutoBuilder.resetForTesting();
    }
    if (!AutoBuilder.isConfigured()) {
      AutoBuilder.configure(
          this::getPose,
          this::setPose,
          this::getChassisSpeeds,
          (speeds, feedforwards) -> this.runVelocity(speeds),
          new PPHolonomicDriveController(
              new PIDConstants(8.0, 0.0, 0.0), new PIDConstants(6.0, 0.0, 0.0)),
          pathPlannerRobotConfig,
          () -> fieldFrameSupplier.get().isRedAlliance(),
          this);
    }
  }

  public RobotConfig getPathPlannerRobotConfig() {
    return pathPlannerRobotConfig;
  }

  public FieldFrame getFieldFrame() {
    return fieldFrameSupplier.get();
  }

  /**
   * Configures the Dead-Man supplier used when {@link #runVelocity(ChassisSpeeds)} enforces {@link
   * VirtualGeofence}.
   */
  public void setVirtualGeofenceDeadMan(BooleanSupplier deadManHeldSupplier) {
    this.geofenceDeadManSupplier =
        (deadManHeldSupplier != null) ? deadManHeldSupplier : () -> false;
  }

  /**
   * Attaches an optional 2D carpet-slip physics adapter for {@code Mode.SIM} (null on REAL/REPLAY).
   */
  public void setCarpetSlipSim(CarpetSlipSim carpetSlipSim) {
    this.carpetSlipSim = carpetSlipSim;
  }

  public CarpetSlipSim getCarpetSlipSim() {
    return carpetSlipSim;
  }

  public boolean wasGeofenceBlockedLastCommand() {
    return geofenceBlockedLastCommand;
  }

  public String getLastGeofenceBlockReason() {
    return lastGeofenceBlockReason;
  }

  /**
   * Builds a PathPlanner path-following command wrapped in {@link SafeAutoBuilder} pre-flight and
   * runtime collision/overshoot guards.
   */
  public SafeAutoBuilder.GuardedPath followPathCommand(String pathName) {
    return SafeAutoBuilder.followPathCommand(
        pathName,
        this,
        this::getLoopPeriodSeconds,
        this::getPose,
        this::getChassisSpeeds,
        this::runVelocity,
        this::stopOutputs,
        runtimeMaxAngularSpeedRadPerSec,
        fieldFrameSupplier,
        this::wasGeofenceBlockedLastCommand,
        this::getLastGeofenceBlockReason);
  }

  public Optional<Pose2d> getPathStartingPose(String pathName) {
    return SafeAutoBuilder.getPathStartingPose(pathName, fieldFrameSupplier.get());
  }

  public void setLoopPeriodSeconds(double loopPeriodSec) {
    if (!Double.isFinite(loopPeriodSec) || loopPeriodSec <= 0.0) {
      throw new IllegalArgumentException(
          "Drive loopPeriodSec must be finite and > 0 (got " + loopPeriodSec + ")");
    }
    this.loopPeriodSec = Math.max(0.002, loopPeriodSec);
    for (Module module : modules) {
      module.setLoopPeriodSeconds(this.loopPeriodSec);
    }
  }

  public double getLoopPeriodSeconds() {
    return loopPeriodSec;
  }

  /**
   * Sets the anti-tipping / brownout acceleration slew-rate scale in {@code [MIN_ACCEL_SCALE, 1.0]}
   * (limiting speed increases and sharp direction reversals in {@link #runVelocity(ChassisSpeeds)}
   * while allowing immediate deceleration and stopping toward zero).
   */
  public void setMaxAccelerationScale(double scale) {
    if (!Double.isFinite(scale)) {
      return;
    }
    maxAccelScale = MathUtil.clamp(scale, MIN_ACCEL_SCALE, 1.0);
  }

  public double getMaxAccelerationScale() {
    return maxAccelScale;
  }

  public double getActiveMaxLinearAccelMps2() {
    return NOMINAL_MAX_LINEAR_ACCEL_MPS2 * maxAccelScale;
  }

  @Override
  public void periodic() {
    // Snapshot-lock all 5 odometry queue drains atomically before AdvantageKit logging so 250 Hz
    // module and gyro queues never experience inter-device phase slip.
    odometryLock.lock();
    try {
      for (int m = 0; m < 4; m++) {
        modules[m].updateInputs();
      }
      gyroIo.updateInputs(gyroInputs);
    } finally {
      odometryLock.unlock();
    }

    for (int m = 0; m < 4; m++) {
      modules[m].processLoggedInputs();
    }
    Logger.processInputs("Drive/Gyro", gyroInputs);

    updateOdometry();

    for (int i = 0; i < 4; i++) {
      scratchMeasuredStates[i].speedMetersPerSecond = modules[i].getVelocityMetersPerSec();
      scratchMeasuredStates[i].angle = modules[i].getAngle();
    }

    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/ChassisSpeeds", kinematics.toChassisSpeeds(scratchMeasuredStates));
    Logger.recordOutput("Drive/MeasuredStates", scratchMeasuredStates);
    Logger.recordOutput("Drive/TotalSupplyCurrentAmps", getTotalSupplyCurrentAmps());
    Logger.recordOutput("Drive/OdometrySamplesIntegrated", totalOdometrySamplesIntegrated);
  }

  private void updateOdometry() {
    double[] timestamps = modules[0].getOdometryTimestamps();
    int count = timestamps.length;
    boolean wheelsHealthy = true;
    for (Module module : modules) {
      wheelsHealthy &= module.isConnected() && module.isTurnEncoderMagnetHealthy();
      count = Math.min(count, module.getOdometryPositions().length);
    }
    // A disconnect can be shorter than one poll period, with no queued sample at all.
    rebaseWheels |= !wheelsHealthy || count < timestamps.length;
    rebaseGyro |= !gyroInputs.connected || usingOnboardFallback != gyroInputs.usingOnboardFallback;
    usingOnboardFallback = gyroInputs.usingOnboardFallback;

    // During startup, queues registered earlier can contain extra samples at the front.
    for (int remaining = count; remaining > 0; remaining--) {
      double timestamp = timestamps[timestamps.length - remaining];
      if (!Double.isFinite(timestamp)) {
        rebaseWheels = true;
        rebaseGyro = true;
        continue;
      }
      boolean wheelsValid = wheelsHealthy && updateWheels(remaining);
      rebaseWheels = !wheelsValid;
      int yawIndex = gyroInputs.odometryYawPositions.length - remaining;
      Rotation2d yaw =
          gyroInputs.connected && yawIndex >= 0 ? gyroInputs.odometryYawPositions[yawIndex] : null;
      // A slower gyro can legitimately publish one sample for several wheel ticks. Missing
      // slots before that sample aren't dropouts; the next yaw still has the same origin.
      if (yawIndex >= 0 || !gyroInputs.connected || gyroInputs.odometryYawPositions.length == 0) {
        updateHeading(yaw, wheelsValid);
      }
      if (wheelsValid || !rebaseGyro) {
        poseEstimator.updateWithTime(timestamp, rawGyroRotation, lastModulePositions);
      }
      if (wheelsValid) {
        totalOdometrySamplesIntegrated++;
      }
    }
  }

  private boolean updateWheels(int remaining) {
    // Validate all four corners before changing any baseline or computing a wheel-only turn.
    for (Module module : modules) {
      SwerveModulePosition[] samples = module.getOdometryPositions();
      SwerveModulePosition sample = samples[samples.length - remaining];
      if (!Double.isFinite(sample.distanceMeters)
          || sample.angle == null
          || !Double.isFinite(sample.angle.getRadians())) {
        return false;
      }
    }
    for (int m = 0; m < modules.length; m++) {
      SwerveModulePosition[] samples = modules[m].getOdometryPositions();
      SwerveModulePosition sample = samples[samples.length - remaining];
      SwerveModulePosition last = lastModulePositions[m];
      // A restarted encoder may have an unrelated origin. Keep the estimator's cumulative
      // distance continuous without resetting vision history or inventing travel in the gap.
      if (rebaseWheels) {
        wheelOffsetsMeters[m] = sample.distanceMeters - last.distanceMeters;
      }
      double distance = sample.distanceMeters - wheelOffsetsMeters[m];
      scratchModuleDeltas[m].distanceMeters = distance - last.distanceMeters;
      scratchModuleDeltas[m].angle = sample.angle;
      last.distanceMeters = distance;
      last.angle = sample.angle;
    }
    return true;
  }

  private void updateHeading(Rotation2d yaw, boolean wheelsValid) {
    boolean gyroValid = yaw != null && Double.isFinite(yaw.getRadians());
    if (gyroValid && !rebaseGyro) {
      Rotation2d prevGyro = rawGyroRotation;
      rawGyroRotation = gyroOffset == null ? yaw : yaw.plus(gyroOffset);
      unwrappedGyroYawRad += MathUtil.angleModulus(rawGyroRotation.minus(prevGyro).getRadians());
    } else {
      // Bridge the first recovered interval with the wheels too: the new gyro origin may
      // have reset, so only subsequent differences from this sample are trustworthy.
      if (wheelsValid) {
        Twist2d twist = kinematics.toTwist2d(scratchModuleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
        unwrappedGyroYawRad += twist.dtheta;
      }
      if (gyroValid) {
        gyroOffset = rawGyroRotation.minus(yaw);
      }
    }
    rebaseGyro = !gyroValid;
  }

  /**
   * Commands robot-relative chassis velocities, applying {@link VirtualGeofence} automatically when
   * the active {@link FieldFrame} is bounded ({@code FieldProfile != FULL_FIELD}), real
   * acceleration slew-rate limiting ({@link #setMaxAccelerationScale(double)}), optional {@link
   * CarpetSlipSim}, and brownout / steer-fault scaling.
   */
  public void runVelocity(ChassisSpeeds speeds) {
    runVelocityInternal(speeds, true, false, false, 0.0);
  }

  private void runVelocityInternal(
      ChassisSpeeds speeds,
      boolean applyProfileGeofence,
      boolean useExplicitGeofenceArgs,
      boolean explicitDeadManHeld,
      double explicitTagAgeSec) {
    if (outputsInhibited) {
      stopOutputs();
      return;
    }
    if (speeds == null
        || !Double.isFinite(speeds.vxMetersPerSecond)
        || !Double.isFinite(speeds.vyMetersPerSecond)
        || !Double.isFinite(speeds.omegaRadiansPerSecond)) {
      zeroLastCommandedSpeeds();
      if (carpetSlipSim != null) {
        carpetSlipSim.reset();
      }
      SwerveModuleState[] zeroStates = kinematics.toSwerveModuleStates(scratchZeroSpeeds);
      for (int i = 0; i < 4; i++) {
        modules[i].runSetpoint(zeroStates[i]);
      }
      Logger.recordOutput("Drive/Setpoints", zeroStates);
      return;
    }

    ChassisSpeeds workingSpeeds = speeds;
    FieldFrame geofenceFrame = applyProfileGeofence ? fieldFrameSupplier.get() : null;
    boolean geofenceActive =
        geofenceFrame != null && geofenceFrame.effectiveFieldProfile() != FieldProfile.FULL_FIELD;
    Pose2d geofencePose = null;
    boolean deadManHeld = false;
    double tagAgeSec = 0.0;
    if (geofenceActive) {
      geofencePose = getPose();
      ChassisSpeeds fieldSpeeds =
          ChassisSpeeds.fromRobotRelativeSpeeds(workingSpeeds, geofencePose.getRotation());
      deadManHeld =
          useExplicitGeofenceArgs ? explicitDeadManHeld : geofenceDeadManSupplier.getAsBoolean();
      tagAgeSec = useExplicitGeofenceArgs ? explicitTagAgeSec : getLastVisionSightAgeSec();
      ChassisSpeeds clampedField =
          VirtualGeofence.clampProfileSpeeds(
              geofencePose.getX(),
              geofencePose.getY(),
              fieldSpeeds,
              deadManHeld,
              tagAgeSec,
              geofenceFrame);
      updateGeofenceBlockState(fieldSpeeds, clampedField, deadManHeld, tagAgeSec, geofenceFrame);
      workingSpeeds =
          ChassisSpeeds.fromFieldRelativeSpeeds(clampedField, geofencePose.getRotation());
    } else if (applyProfileGeofence) {
      clearGeofenceBlockState();
    }

    double demandScale = brownoutDemandScale * steerFaultSpeedScale;
    double effectiveDemandScale =
        Double.isFinite(demandScale) ? MathUtil.clamp(demandScale, 0.0, 1.0) : 0.0;
    double maxAngular = runtimeMaxAngularSpeedRadPerSec * effectiveDemandScale;
    double targetVx = workingSpeeds.vxMetersPerSecond * effectiveDemandScale;
    double targetVy = workingSpeeds.vyMetersPerSecond * effectiveDemandScale;
    double targetOmega =
        MathUtil.clamp(
            workingSpeeds.omegaRadiansPerSecond * effectiveDemandScale, -maxAngular, maxAngular);

    double cmdVx = targetVx;
    double cmdVy = targetVy;
    double cmdOmega = targetOmega;
    if (maxAccelScale < 1.0 - 1e-9) {
      double lastVx = lastCommandedSpeeds.vxMetersPerSecond;
      double lastVy = lastCommandedSpeeds.vyMetersPerSecond;
      double lastLinearSpeed = Math.hypot(lastVx, lastVy);
      double targetLinearSpeed = Math.hypot(targetVx, targetVy);
      double linearDot = targetVx * lastVx + targetVy * lastVy;
      // Never delay stopping or same-direction braking under brownout sag; slew-limit only speed
      // increases and sharp lateral/reverse snaps.
      boolean linearDecelerating =
          targetLinearSpeed <= 1e-6
              || (targetLinearSpeed <= lastLinearSpeed + 1e-9
                  && linearDot >= 0.9 * targetLinearSpeed * lastLinearSpeed);
      if (!linearDecelerating) {
        double maxLinearDv = NOMINAL_MAX_LINEAR_ACCEL_MPS2 * maxAccelScale * loopPeriodSec;
        double dvx = targetVx - lastVx;
        double dvy = targetVy - lastVy;
        double dvMag = Math.hypot(dvx, dvy);
        if (dvMag > maxLinearDv) {
          double ratio = (dvMag > 1e-9) ? (maxLinearDv / dvMag) : 0.0;
          cmdVx = lastVx + dvx * ratio;
          cmdVy = lastVy + dvy * ratio;
        }
      }
      double lastOmega = lastCommandedSpeeds.omegaRadiansPerSecond;
      boolean angularDecelerating =
          Math.abs(targetOmega) <= 1e-6
              || (Math.abs(targetOmega) <= Math.abs(lastOmega) + 1e-9
                  && targetOmega * lastOmega >= 0.0);
      if (!angularDecelerating) {
        double maxAngularDv =
            NOMINAL_MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ * maxAccelScale * loopPeriodSec;
        double dOmega = MathUtil.clamp(targetOmega - lastOmega, -maxAngularDv, maxAngularDv);
        cmdOmega = lastOmega + dOmega;
      }
    }

    // Re-clamp after brownout accel slew so diagonal wall stops cannot leak outward velocity.
    if (geofenceActive && maxAccelScale < 1.0 - 1e-9) {
      scratchTargetSpeeds.vxMetersPerSecond = cmdVx;
      scratchTargetSpeeds.vyMetersPerSecond = cmdVy;
      scratchTargetSpeeds.omegaRadiansPerSecond = cmdOmega;
      ChassisSpeeds slewedField =
          ChassisSpeeds.fromRobotRelativeSpeeds(scratchTargetSpeeds, geofencePose.getRotation());
      ChassisSpeeds safeSlewedField =
          VirtualGeofence.clampProfileSpeeds(
              geofencePose.getX(),
              geofencePose.getY(),
              slewedField,
              deadManHeld,
              tagAgeSec,
              geofenceFrame);
      ChassisSpeeds safeSlewedRobot =
          ChassisSpeeds.fromFieldRelativeSpeeds(safeSlewedField, geofencePose.getRotation());
      cmdVx = safeSlewedRobot.vxMetersPerSecond;
      cmdVy = safeSlewedRobot.vyMetersPerSecond;
      cmdOmega = safeSlewedRobot.omegaRadiansPerSecond;
    }

    scratchTargetSpeeds.vxMetersPerSecond = cmdVx;
    scratchTargetSpeeds.vyMetersPerSecond = cmdVy;
    scratchTargetSpeeds.omegaRadiansPerSecond = cmdOmega;

    ChassisSpeeds finalSpeeds = scratchTargetSpeeds;
    if (carpetSlipSim != null) {
      finalSpeeds = carpetSlipSim.applyTraction(scratchTargetSpeeds, loopPeriodSec);
      Logger.recordOutput("Drive/SimSlipRatio", carpetSlipSim.getLastSlipRatio());
    }

    lastCommandedSpeeds.vxMetersPerSecond = finalSpeeds.vxMetersPerSecond;
    lastCommandedSpeeds.vyMetersPerSecond = finalSpeeds.vyMetersPerSecond;
    lastCommandedSpeeds.omegaRadiansPerSecond = finalSpeeds.omegaRadiansPerSecond;

    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(finalSpeeds, loopPeriodSec);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    double effectiveMaxLinearMps = Math.max(0.0, runtimeMaxLinearSpeedMps * effectiveDemandScale);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, effectiveMaxLinearMps);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }
    Logger.recordOutput("Drive/Setpoints", setpointStates);
  }

  private void zeroLastCommandedSpeeds() {
    lastCommandedSpeeds.vxMetersPerSecond = 0.0;
    lastCommandedSpeeds.vyMetersPerSecond = 0.0;
    lastCommandedSpeeds.omegaRadiansPerSecond = 0.0;
  }

  public ChassisSpeeds getLastCommandedSpeeds() {
    return new ChassisSpeeds(
        lastCommandedSpeeds.vxMetersPerSecond,
        lastCommandedSpeeds.vyMetersPerSecond,
        lastCommandedSpeeds.omegaRadiansPerSecond);
  }

  /**
   * Commands field-relative velocities, automatically clamping with {@link VirtualGeofence} when
   * {@link FieldProfile#SHOP_5X3}, {@link FieldProfile#HALF_FIELD_BLUE}, or {@link
   * FieldProfile#HALF_FIELD_RED} is active.
   */
  public void runFieldRelative(
      ChassisSpeeds desiredFieldSpeeds, boolean deadManHeld, double lastTagSightAgeSec) {
    if (desiredFieldSpeeds == null
        || !Double.isFinite(desiredFieldSpeeds.vxMetersPerSecond)
        || !Double.isFinite(desiredFieldSpeeds.vyMetersPerSecond)
        || !Double.isFinite(desiredFieldSpeeds.omegaRadiansPerSecond)) {
      stopOutputs();
      return;
    }
    ChassisSpeeds robotRel =
        ChassisSpeeds.fromFieldRelativeSpeeds(desiredFieldSpeeds, getPose().getRotation());
    runVelocityInternal(robotRel, true, true, deadManHeld, lastTagSightAgeSec);
  }

  private void updateGeofenceBlockState(
      ChassisSpeeds desiredField,
      ChassisSpeeds clampedField,
      boolean deadManHeld,
      double tagAgeSec,
      FieldFrame frame) {
    double desiredLinear =
        Math.hypot(desiredField.vxMetersPerSecond, desiredField.vyMetersPerSecond);
    double clampedLinear =
        Math.hypot(clampedField.vxMetersPerSecond, clampedField.vyMetersPerSecond);
    boolean stopped =
        (desiredLinear > 1e-4 || Math.abs(desiredField.omegaRadiansPerSecond) > 1e-4)
            && clampedLinear <= 1e-6
            && Math.abs(clampedField.omegaRadiansPerSecond) <= 1e-6;
    if (!stopped) {
      clearGeofenceBlockState();
      return;
    }
    geofenceBlockedLastCommand = true;
    if (frame.effectiveFieldProfile() == FieldProfile.SHOP_5X3) {
      if (!deadManHeld) {
        lastGeofenceBlockReason = "VirtualGeofence blocked: Dead-Man trigger not held";
      } else if (!Double.isFinite(tagAgeSec)
          || tagAgeSec < 0.0
          || tagAgeSec > VirtualGeofence.MAX_TAG_AGE_SEC) {
        lastGeofenceBlockReason =
            String.format(
                java.util.Locale.ROOT,
                "VirtualGeofence blocked: stale/missing AprilTag sight (age=%.3fs > %.3fs)",
                tagAgeSec,
                VirtualGeofence.MAX_TAG_AGE_SEC);
      } else {
        lastGeofenceBlockReason = "VirtualGeofence blocked: outside SHOP_5X3 bounds";
      }
    } else {
      lastGeofenceBlockReason =
          "VirtualGeofence blocked: outside " + frame.effectiveFieldProfile().name();
    }
  }

  private void clearGeofenceBlockState() {
    geofenceBlockedLastCommand = false;
    lastGeofenceBlockReason = "";
  }

  public void stop() {
    zeroLastCommandedSpeeds();
    clearGeofenceBlockState();
    if (carpetSlipSim != null) {
      carpetSlipSim.reset();
    }
    runVelocityInternal(scratchZeroSpeeds, false, false, false, 0.0);
  }

  /** Cuts drive and steer motor outputs cleanly via {@link Module#stop()} without steer snap. */
  public void stopOutputs() {
    zeroLastCommandedSpeeds();
    clearGeofenceBlockState();
    if (carpetSlipSim != null) {
      carpetSlipSim.reset();
    }
    for (int i = 0; i < 4; i++) {
      modules[i].stop();
    }
  }

  /**
   * Locks all 4 swerve wheels radially toward chassis center (derived from {@code
   * moduleTranslation.getAngle()}, yielding {@code +/-45 deg} on square frames and {@code +/-54.94
   * deg} on rectangular {@code CHASSIS_3}) and zeroes {@code lastCommandedSpeeds}.
   */
  public void stopWithX() {
    if (outputsInhibited) {
      stopOutputs();
      return;
    }
    zeroLastCommandedSpeeds();
    if (carpetSlipSim != null) {
      carpetSlipSim.reset();
    }
    for (int i = 0; i < 4; i++) {
      xLockStates[i].speedMetersPerSecond = 0.0;
      xLockStates[i].angle = xLockHeadings[i];
      modules[i].runSetpoint(xLockStates[i]);
    }
  }

  /**
   * Applies dynamic brownout load-shedding and steer-encoder fault speed caps from {@link
   * FaultSupervisor} with zero blocking CAN configurator / EEPROM writes.
   */
  public void applyBatteryProtection(FaultSupervisor supervisor) {
    if (supervisor == null) {
      return;
    }
    double limitAmps = supervisor.activeDriveStatorLimitAmps();
    double nominalStatorAmps = Math.max(20.0, config.driveStatorLimitAmps());
    brownoutDemandScale = Math.max(0.58, Math.min(1.0, limitAmps / nominalStatorAmps));
    double steerScale = 1.0;
    for (int i = 0; i < modules.length; i++) {
      steerScale = supervisor.reportSteerEncoderFault(i, !modules[i].isTurnEncoderMagnetHealthy());
    }
    steerFaultSpeedScale = MathUtil.clamp(steerScale, 0.5, 1.0);
    Logger.recordOutput("Drive/ActiveStatorLimitAmps", limitAmps);
    Logger.recordOutput("Drive/BrownoutDemandScale", brownoutDemandScale);
    Logger.recordOutput("Drive/SteerFaultSpeedScale", steerFaultSpeedScale);
  }

  public double getBrownoutDemandScale() {
    return brownoutDemandScale;
  }

  public double getSteerFaultSpeedScale() {
    return steerFaultSpeedScale;
  }

  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs, true);
  }

  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs,
      boolean trustedForFreshness) {
    if (visionRobotPoseMeters == null
        || visionMeasurementStdDevs == null
        || !Double.isFinite(timestampSeconds)
        || !Double.isFinite(visionRobotPoseMeters.getX())
        || !Double.isFinite(visionRobotPoseMeters.getY())
        || !Double.isFinite(visionRobotPoseMeters.getRotation().getRadians())) {
      return;
    }
    if (trustedForFreshness) {
      lastVisionTimestampSec = Math.max(lastVisionTimestampSec, timestampSeconds);
    }
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  public double getLastVisionSightAgeSec() {
    if (lastVisionTimestampSec < 0.0) {
      return 999.0;
    }
    return Math.max(0.0, Vision.currentTimestampSec() - lastVisionTimestampSec);
  }

  public double getLastVisionSightTimestampSec() {
    return lastVisionTimestampSec;
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  public void setPose(Pose2d pose) {
    if (pose == null
        || !Double.isFinite(pose.getX())
        || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getRotation().getRadians())) {
      throw new IllegalArgumentException("Drive.setPose requires a finite non-null Pose2d");
    }
    odometryLock.lock();
    try {
      // Only accepted high-rate positions share the estimator's encoder origins. A live reading
      // may be invalid or reset, and queued yaw samples still use the pre-reset gyro frame.
      poseEstimator.resetPosition(rawGyroRotation, lastModulePositions, pose);
    } finally {
      odometryLock.unlock();
    }
  }

  public ChassisSpeeds getChassisSpeeds() {
    for (int i = 0; i < 4; i++) {
      scratchMeasuredStates[i].speedMetersPerSecond = modules[i].getVelocityMetersPerSec();
      scratchMeasuredStates[i].angle = modules[i].getAngle();
    }
    return kinematics.toChassisSpeeds(scratchMeasuredStates);
  }

  public double getTotalSupplyCurrentAmps() {
    double total = 0.0;
    for (int i = 0; i < 4; i++) {
      total += modules[i].getTotalSupplyCurrentAmps();
    }
    return total;
  }

  public int getOdometrySampleCount() {
    return totalOdometrySamplesIntegrated;
  }

  public double getMaxLinearSpeedMps() {
    return runtimeMaxLinearSpeedMps;
  }

  public double getMaxAngularSpeedRadPerSec() {
    return runtimeMaxAngularSpeedRadPerSec;
  }

  public double getRuntimeDriveKp() {
    return runtimeDriveKp;
  }

  private static double clampBootSpeed(
      String key, double rawValue, double minValue, double maxValue, String units) {
    if (!Double.isFinite(rawValue)) {
      DriverStation.reportWarning(
          "FluxFig "
              + key
              + "='"
              + rawValue
              + "' is non-finite; clamping to "
              + minValue
              + " "
              + units,
          false);
      return minValue;
    }
    double clamped = MathUtil.clamp(rawValue, minValue, maxValue);
    if (Double.compare(clamped, rawValue) != 0) {
      DriverStation.reportWarning(
          String.format(
              "FluxFig %s=%.3f %s outside safety bounds [%.2f, %.2f]; clamping to %.2f %s",
              key, rawValue, units, minValue, maxValue, clamped, units),
          false);
    }
    return clamped;
  }

  /** Applies live practice speed limits in memory without touching deploy/configs CSVs. */
  public void setRuntimeSpeedLimits(double maxLinearSpeedMps, double maxAngularSpeedRadPerSec) {
    if (Double.isFinite(maxLinearSpeedMps) && maxLinearSpeedMps > 0.0) {
      this.runtimeMaxLinearSpeedMps =
          MathUtil.clamp(maxLinearSpeedMps, MIN_LINEAR_SPEED_MPS, MAX_LINEAR_SPEED_MPS);
    }
    if (Double.isFinite(maxAngularSpeedRadPerSec) && maxAngularSpeedRadPerSec > 0.0) {
      this.runtimeMaxAngularSpeedRadPerSec =
          MathUtil.clamp(
              maxAngularSpeedRadPerSec,
              MIN_ANGULAR_SPEED_RAD_PER_SEC,
              MAX_ANGULAR_SPEED_RAD_PER_SEC);
    }
  }

  /** Applies live practice drive velocity {@code kP} across all 4 swerve corners in memory. */
  public void setDriveKp(double kP) {
    if (!Double.isFinite(kP) || kP < 0.0 || Double.compare(kP, runtimeDriveKp) == 0) {
      return;
    }
    this.runtimeDriveKp = kP;
    for (int i = 0; i < 4; i++) {
      modules[i].setDriveKp(kP);
    }
  }

  public double getRollRad() {
    return gyroInputs.rollRad;
  }

  public double getPitchRad() {
    return gyroInputs.pitchRad;
  }

  public double getMaxTiltRad() {
    return Math.max(Math.abs(gyroInputs.rollRad), Math.abs(gyroInputs.pitchRad));
  }

  public SwerveConfig getConfig() {
    return config;
  }

  public int getModuleCount() {
    return modules.length;
  }

  /**
   * Drives a single swerve corner for sequential pit verification while stopping the other three.
   */
  public void runModuleTest(int moduleIndex, SwerveModuleState state) {
    if (outputsInhibited) {
      stopOutputs();
      return;
    }
    if (moduleIndex < 0 || moduleIndex >= modules.length) {
      throw new IllegalArgumentException("Invalid module index: " + moduleIndex);
    }
    for (int i = 0; i < modules.length; i++) {
      if (i == moduleIndex) {
        modules[i].runSetpoint(state);
      } else {
        modules[i].stop();
      }
    }
  }

  /** A critical setup failure anywhere on the robot blocks all motion until restart. */
  public void inhibitOutputs() {
    inhibitOutputs("");
  }

  /** Blocks all drive outputs until restart and latches the first failure reason if unset. */
  public void inhibitOutputs(String reason) {
    outputsInhibited = true;
    if (configurationFailureReason.isEmpty() && reason != null && !reason.isBlank()) {
      configurationFailureReason = reason;
    }
    stopOutputs();
  }

  public boolean isInhibited() {
    return outputsInhibited;
  }

  public String getConfigurationFailureReason() {
    return configurationFailureReason;
  }

  public boolean isModuleConnected(int moduleIndex) {
    return moduleIndex >= 0 && moduleIndex < modules.length && modules[moduleIndex].isConnected();
  }

  public Rotation2d getModuleAngle(int moduleIndex) {
    return (moduleIndex >= 0 && moduleIndex < modules.length)
        ? modules[moduleIndex].getAngle()
        : Rotation2d.kZero;
  }

  public boolean isModuleTurnMagnetHealthy(int moduleIndex) {
    return moduleIndex >= 0
        && moduleIndex < modules.length
        && modules[moduleIndex].isTurnEncoderMagnetHealthy();
  }

  public double getModuleVelocityMps(int moduleIndex) {
    return (moduleIndex >= 0 && moduleIndex < modules.length)
        ? modules[moduleIndex].getVelocityMetersPerSec()
        : 0.0;
  }

  public double getModuleTurnVelocityRadPerSec(int moduleIndex) {
    return (moduleIndex >= 0 && moduleIndex < modules.length)
        ? modules[moduleIndex].getTurnVelocityRadPerSec()
        : 0.0;
  }

  public double getModuleDriveStatorCurrentAmps(int moduleIndex) {
    return (moduleIndex >= 0 && moduleIndex < modules.length)
        ? modules[moduleIndex].getDriveStatorCurrentAmps()
        : 0.0;
  }

  public double getModuleTurnStatorCurrentAmps(int moduleIndex) {
    return (moduleIndex >= 0 && moduleIndex < modules.length)
        ? modules[moduleIndex].getTurnStatorCurrentAmps()
        : 0.0;
  }

  /** Applies open-loop drive characterization voltage with all 4 steer wheels pointed forward. */
  public void runDriveCharacterization(double volts) {
    if (outputsInhibited) {
      stopOutputs();
      return;
    }
    for (int i = 0; i < 4; i++) {
      modules[i].runDriveCharacterization(volts);
    }
    Logger.recordOutput("Drive/SysIdDriveVolts", volts);
  }

  /** Applies open-loop steer characterization voltage with drive motors held at 0 V. */
  public void runSteerCharacterization(double volts) {
    if (outputsInhibited) {
      stopOutputs();
      return;
    }
    for (int i = 0; i < 4; i++) {
      modules[i].runSteerCharacterization(volts);
    }
    Logger.recordOutput("Drive/SysIdSteerVolts", volts);
  }

  /**
   * Applies open-loop drive voltage tangent to the chassis circle for rotation characterization.
   */
  public void runRotationCharacterization(double volts) {
    if (outputsInhibited) {
      stopOutputs();
      return;
    }
    for (int i = 0; i < modules.length; i++) {
      Rotation2d tangent =
          config.corners()[i].moduleTranslation().getAngle().plus(Rotation2d.fromDegrees(90.0));
      modules[i].runRotationCharacterization(tangent, volts);
    }
    Logger.recordOutput("Drive/SysIdRotationVolts", volts);
  }

  /** Returns all 4 drive wheel angular positions in radians for wheel-radius characterization. */
  public double[] getWheelRadiusCharacterizationPositionsRad() {
    double[] positions = new double[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getWheelPositionRad();
    }
    return positions;
  }

  /** Returns continuous unwrapped gyro yaw in radians (never wraps across +/-pi). */
  public double getUnwrappedGyroYawRad() {
    return unwrappedGyroYawRad;
  }

  public double getGyroYawVelocityRadPerSec() {
    return gyroInputs.connected
        ? gyroInputs.yawVelocityRadPerSec
        : getChassisSpeeds().omegaRadiansPerSecond;
  }

  public boolean isGyroConnected() {
    return gyroInputs.connected;
  }

  public double getAverageDrivePositionRad() {
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      sum += modules[i].getWheelPositionRad();
    }
    return sum / modules.length;
  }

  public double getAverageDriveVelocityRadPerSec() {
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      sum += modules[i].getWheelVelocityRadPerSec();
    }
    return sum / modules.length;
  }

  public double getAverageDriveAppliedVolts() {
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      sum += modules[i].getDriveAppliedVolts();
    }
    return sum / modules.length;
  }

  public double getAverageTurnAppliedVolts() {
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      sum += modules[i].getTurnAppliedVolts();
    }
    return sum / modules.length;
  }

  public double getAverageTurnVelocityRadPerSec() {
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      sum += modules[i].getTurnVelocityRadPerSec();
    }
    return sum / modules.length;
  }

  /**
   * Warms up lazy kinematics, pose-estimator, module simulation, and AdvantageKit struct buffers
   * during {@code robotInit()} so tick-1 {@link #periodic()} avoids cold-JIT stalls.
   */
  public void warmup() {
    for (int i = 0; i < 4; i++) {
      modules[i].warmup();
    }
    ChassisSpeeds discrete = ChassisSpeeds.discretize(scratchZeroSpeeds, loopPeriodSec);
    SwerveModuleState[] states = kinematics.toSwerveModuleStates(discrete);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, runtimeMaxLinearSpeedMps);
    kinematics.toTwist2d(lastModulePositions);
    SwerveDrivePoseEstimator warmupEstimator =
        new SwerveDrivePoseEstimator(
            kinematics, Rotation2d.kZero, lastModulePositions, Pose2d.kZero);
    warmupEstimator.updateWithTime(loopPeriodSec, Rotation2d.kZero, lastModulePositions);
    warmupEstimator.addVisionMeasurement(
        Pose2d.kZero, loopPeriodSec, VecBuilder.fill(0.1, 0.1, 0.1));
    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/ChassisSpeeds", getChassisSpeeds());
    Logger.recordOutput("Drive/Setpoints", states);
    Logger.recordOutput("Drive/MeasuredStates", states);
  }
}
