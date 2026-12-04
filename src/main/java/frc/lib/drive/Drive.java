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
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.drive.GyroIO.GyroIOInputs;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.FieldPositions;
import frc.lib.util.FieldPositions.FieldProfile;
import frc.lib.util.SafeAutoBuilder;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

/**
 * Pure AdvantageKit 250 Hz Swerve Drive subsystem (`Drive` + `GyroIO` + 4x `ModuleIO`) with
 * built-in {@link VirtualGeofence} enforcement in `SHOP_5X3` mode, dynamic CG anti-tipping
 * acceleration scaling, and {@link FaultSupervisor} stator current throttling.
 */
public class Drive extends SubsystemBase {
  public static final double MIN_LINEAR_SPEED_MPS = 0.25;
  public static final double MAX_LINEAR_SPEED_MPS = 6.0;
  public static final double MIN_ANGULAR_SPEED_RAD_PER_SEC = 0.5;
  public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 12.0;

  private final SwerveConfig config;
  private final GyroIO gyroIo;
  private final GyroIOInputs gyroInputs = new GyroIOInputs();
  private final Module[] modules = new Module[4];
  private final SwerveDriveKinematics kinematics;
  private final SwerveDrivePoseEstimator poseEstimator;

  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private double unwrappedGyroYawRad = 0.0;
  private final SwerveModulePosition[] lastModulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private final SwerveModulePosition[] scratchModulePositions = new SwerveModulePosition[4];
  private final SwerveModulePosition[] scratchModuleDeltas = new SwerveModulePosition[4];
  private final SwerveModuleState[] scratchMeasuredStates = new SwerveModuleState[4];

  private double loopPeriodSec = 0.020;
  private double maxAccelScale = 1.0;
  private double brownoutDemandScale = 1.0;
  private double runtimeMaxLinearSpeedMps;
  private double runtimeMaxAngularSpeedRadPerSec;
  private double runtimeDriveKp;
  private int totalOdometrySamplesIntegrated = 0;
  private double lastVisionTimestampSec = -1.0;
  private ChassisSpeeds lastCommandedSpeeds = new ChassisSpeeds();

  public Drive(SwerveConfig config, GyroIO gyroIo, ModuleIO... moduleIos) {
    if (moduleIos.length != 4) {
      throw new IllegalArgumentException("Drive requires exactly 4 ModuleIO instances");
    }
    this.config = config;
    this.gyroIo = gyroIo;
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

    Translation2d[] moduleTranslations = new Translation2d[4];
    for (int i = 0; i < 4; i++) {
      modules[i] = new Module(moduleIos[i], i, config.wheelRadiusMeters());
      moduleTranslations[i] = config.corners()[i].moduleTranslation();
    }
    kinematics = new SwerveDriveKinematics(moduleTranslations);
    poseEstimator =
        new SwerveDrivePoseEstimator(
            kinematics, rawGyroRotation, lastModulePositions, Pose2d.kZero);
    configurePathPlanner(moduleTranslations);
  }

  private void configurePathPlanner(Translation2d[] moduleTranslations) {
    ModuleConfig ppModuleConfig =
        new ModuleConfig(
            config.wheelRadiusMeters(),
            runtimeMaxLinearSpeedMps,
            1.2,
            DCMotor.getKrakenX60(1),
            config.driveGearRatio(),
            config.driveStatorLimitAmps(),
            1);
    RobotConfig ppRobotConfig =
        new RobotConfig(
            58.0,
            5.8,
            ppModuleConfig,
            moduleTranslations[0],
            moduleTranslations[1],
            moduleTranslations[2],
            moduleTranslations[3]);
    if (!AutoBuilder.isConfigured()) {
      AutoBuilder.configure(
          this::getPose,
          this::setPose,
          this::getChassisSpeeds,
          (speeds, feedforwards) -> this.runVelocity(speeds),
          new PPHolonomicDriveController(
              new PIDConstants(8.0, 0.0, 0.0), new PIDConstants(6.0, 0.0, 0.0)),
          ppRobotConfig,
          FieldPositions::isRedAlliance,
          this);
    }
  }

  /**
   * Builds a PathPlanner path-following command wrapped in {@link SafeAutoBuilder} pre-flight and
   * runtime collision/overshoot guards.
   */
  public Command followPathCommand(String pathName) {
    return SafeAutoBuilder.followPathCommand(
        pathName,
        this,
        this::getLoopPeriodSeconds,
        this::getPose,
        this::getChassisSpeeds,
        this::runVelocity,
        this::stopOutputs,
        runtimeMaxAngularSpeedRadPerSec);
  }

  public Optional<Pose2d> getPathStartingPose(String pathName) {
    return SafeAutoBuilder.getPathStartingPose(pathName);
  }

  public void setLoopPeriodSeconds(double loopPeriodSec) {
    this.loopPeriodSec = Math.max(0.002, loopPeriodSec);
    for (Module module : modules) {
      module.setLoopPeriodSeconds(this.loopPeriodSec);
    }
  }

  public double getLoopPeriodSeconds() {
    return loopPeriodSec;
  }

  public void setMaxAccelerationScale(double scale) {
    maxAccelScale = Math.max(0.0, Math.min(1.0, scale));
  }

  @Override
  public void periodic() {
    // Adapters drain their own odometry queues inside updateInputs(); Drive depends only on logged
    // AdvantageKit inputs so Mode.REPLAY stays 100% deterministic with zero hardware thread locks.
    for (Module module : modules) {
      module.periodic();
    }
    gyroIo.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);

    double[] sampleTimestamps = modules[0].getOdometryTimestamps();
    int sampleCount = sampleTimestamps.length;
    for (int m = 0; m < 4; m++) {
      sampleCount = Math.min(sampleCount, modules[m].getOdometryPositions().length);
    }

    for (int i = 0; i < sampleCount; i++) {
      for (int m = 0; m < 4; m++) {
        scratchModulePositions[m] = modules[m].getOdometryPositions()[i];
        scratchModuleDeltas[m] =
            new SwerveModulePosition(
                scratchModulePositions[m].distanceMeters - lastModulePositions[m].distanceMeters,
                scratchModulePositions[m].angle);
        lastModulePositions[m] = scratchModulePositions[m];
      }

      Rotation2d prevGyro = rawGyroRotation;
      if (gyroInputs.connected && i < gyroInputs.odometryYawPositions.length) {
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
        unwrappedGyroYawRad +=
            MathUtil.angleModulus(rawGyroRotation.minus(prevGyro).getRadians());
      } else {
        Twist2d twist = kinematics.toTwist2d(scratchModuleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
        unwrappedGyroYawRad += twist.dtheta;
      }

      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, scratchModulePositions);
      totalOdometrySamplesIntegrated++;
    }

    for (int i = 0; i < 4; i++) {
      scratchMeasuredStates[i] = modules[i].getState();
    }

    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/ChassisSpeeds", getChassisSpeeds());
    Logger.recordOutput("Drive/MeasuredStates", scratchMeasuredStates);
    Logger.recordOutput("Drive/TotalSupplyCurrentAmps", getTotalSupplyCurrentAmps());
    Logger.recordOutput("Drive/OdometrySamplesIntegrated", totalOdometrySamplesIntegrated);
  }

  public void runVelocity(ChassisSpeeds speeds) {
    if (speeds == null
        || !Double.isFinite(speeds.vxMetersPerSecond)
        || !Double.isFinite(speeds.vyMetersPerSecond)
        || !Double.isFinite(speeds.omegaRadiansPerSecond)) {
      speeds = new ChassisSpeeds();
    }
    double maxAngular = runtimeMaxAngularSpeedRadPerSec;
    double clampedOmega = MathUtil.clamp(speeds.omegaRadiansPerSecond, -maxAngular, maxAngular);
    double rawScale = maxAccelScale * brownoutDemandScale;
    double effectiveScale = Double.isFinite(rawScale) ? MathUtil.clamp(rawScale, 0.0, 1.0) : 0.0;
    ChassisSpeeds scaled =
        new ChassisSpeeds(
            speeds.vxMetersPerSecond * effectiveScale,
            speeds.vyMetersPerSecond * effectiveScale,
            clampedOmega * effectiveScale);
    lastCommandedSpeeds = scaled;
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(scaled, loopPeriodSec);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    double effectiveMaxLinearMps = Math.max(0.0, runtimeMaxLinearSpeedMps * effectiveScale);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, effectiveMaxLinearMps);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }
    Logger.recordOutput("Drive/Setpoints", setpointStates);
  }

  public ChassisSpeeds getLastCommandedSpeeds() {
    return lastCommandedSpeeds;
  }

  /**
   * Commands field-relative velocities, automatically clamping with {@link VirtualGeofence} when
   * {@link FieldProfile#SHOP_5X3}, {@link FieldProfile#HALF_FIELD_BLUE}, or {@link
   * FieldProfile#HALF_FIELD_RED} is active.
   */
  public void runFieldRelative(
      ChassisSpeeds desiredFieldSpeeds, boolean deadManHeld, double lastTagSightAgeSec) {
    ChassisSpeeds safeFieldSpeeds = desiredFieldSpeeds;
    FieldProfile profile = FieldPositions.getFieldProfile();
    if (profile != FieldProfile.FULL_FIELD) {
      Pose2d pose = getPose();
      safeFieldSpeeds =
          VirtualGeofence.clampProfileSpeeds(
              pose.getX(),
              pose.getY(),
              desiredFieldSpeeds,
              deadManHeld,
              lastTagSightAgeSec,
              FieldPositions.getCoordinateSystem(),
              profile);
    }
    ChassisSpeeds robotRel =
        ChassisSpeeds.fromFieldRelativeSpeeds(safeFieldSpeeds, getPose().getRotation());
    runVelocity(robotRel);
  }

  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  /** Cuts drive and steer motor outputs cleanly via {@link Module#stop()} without steer snap. */
  public void stopOutputs() {
    lastCommandedSpeeds = new ChassisSpeeds();
    for (Module m : modules) {
      m.stop();
    }
  }

  public void stopWithX() {
    Rotation2d[] headings =
        new Rotation2d[] {
          Rotation2d.fromDegrees(45.0),
          Rotation2d.fromDegrees(-45.0),
          Rotation2d.fromDegrees(-45.0),
          Rotation2d.fromDegrees(45.0)
        };
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(new SwerveModuleState(0.0, headings[i]));
    }
  }

  /**
   * Applies dynamic brownout load-shedding from {@link FaultSupervisor} by scaling commanded drive
   * demand in {@link #runVelocity(ChassisSpeeds)} with zero blocking CAN configurator / EEPROM
   * writes.
   */
  public void applyBatteryProtection(FaultSupervisor supervisor) {
    double limitAmps = supervisor.activeDriveStatorLimitAmps();
    double nominalStatorAmps = Math.max(20.0, config.driveStatorLimitAmps());
    brownoutDemandScale = Math.max(0.58, Math.min(1.0, limitAmps / nominalStatorAmps));
    Logger.recordOutput("Drive/ActiveStatorLimitAmps", limitAmps);
    Logger.recordOutput("Drive/BrownoutDemandScale", brownoutDemandScale);
  }

  public double getBrownoutDemandScale() {
    return brownoutDemandScale;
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
    double nowSec =
        Logger.hasReplaySource() ? (Logger.getTimestamp() / 1_000_000.0) : Timer.getFPGATimestamp();
    return Math.max(0.0, nowSec - lastVisionTimestampSec);
  }

  public double getLastVisionSightTimestampSec() {
    return lastVisionTimestampSec;
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public void setPose(Pose2d pose) {
    SwerveModulePosition[] currentPositions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      currentPositions[i] = modules[i].getPosition();
      lastModulePositions[i] = currentPositions[i];
    }
    // Keep rawGyroRotation continuous and let SwerveDrivePoseEstimator hold the gyro offset so
    // already-queued 250 Hz Pigeon 2 yaw samples never snap heading back after a reset.
    poseEstimator.resetPosition(rawGyroRotation, currentPositions, pose);
  }

  public ChassisSpeeds getChassisSpeeds() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return kinematics.toChassisSpeeds(states);
  }

  public double getTotalSupplyCurrentAmps() {
    double total = 0.0;
    for (Module m : modules) {
      total += m.getTotalSupplyCurrentAmps();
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
          "FluxFig " + key + "='" + rawValue + "' is non-finite; clamping to " + minValue + " " + units,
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
    for (Module m : modules) {
      m.setDriveKp(kP);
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

  /** Drives a single swerve corner for sequential pit verification while stopping the other three. */
  public void runModuleTest(int moduleIndex, SwerveModuleState state) {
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
    for (Module m : modules) {
      m.runDriveCharacterization(volts);
    }
    Logger.recordOutput("Drive/SysIdDriveVolts", volts);
  }

  /** Applies open-loop steer characterization voltage with drive motors held at 0 V. */
  public void runSteerCharacterization(double volts) {
    for (Module m : modules) {
      m.runSteerCharacterization(volts);
    }
    Logger.recordOutput("Drive/SysIdSteerVolts", volts);
  }

  /** Applies open-loop drive voltage tangent to the chassis circle for rotation characterization. */
  public void runRotationCharacterization(double volts) {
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
    for (Module m : modules) {
      sum += m.getWheelPositionRad();
    }
    return sum / modules.length;
  }

  public double getAverageDriveVelocityRadPerSec() {
    double sum = 0.0;
    for (Module m : modules) {
      sum += m.getWheelVelocityRadPerSec();
    }
    return sum / modules.length;
  }

  public double getAverageDriveAppliedVolts() {
    double sum = 0.0;
    for (Module m : modules) {
      sum += m.getDriveAppliedVolts();
    }
    return sum / modules.length;
  }

  public double getAverageTurnAppliedVolts() {
    double sum = 0.0;
    for (Module m : modules) {
      sum += m.getTurnAppliedVolts();
    }
    return sum / modules.length;
  }

  public double getAverageTurnVelocityRadPerSec() {
    double sum = 0.0;
    for (Module m : modules) {
      sum += m.getTurnVelocityRadPerSec();
    }
    return sum / modules.length;
  }

  /**
   * Warms up lazy kinematics, pose-estimator, module simulation, and AdvantageKit struct buffers
   * during {@code robotInit()} so tick-1 {@link #periodic()} avoids cold-JIT stalls.
   */
  public void warmup() {
    for (Module m : modules) {
      m.warmup();
    }
    ChassisSpeeds zero = new ChassisSpeeds();
    ChassisSpeeds discrete = ChassisSpeeds.discretize(zero, loopPeriodSec);
    SwerveModuleState[] states = kinematics.toSwerveModuleStates(discrete);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, runtimeMaxLinearSpeedMps);
    kinematics.toTwist2d(lastModulePositions);
    SwerveDrivePoseEstimator warmupEstimator =
        new SwerveDrivePoseEstimator(
            kinematics, Rotation2d.kZero, lastModulePositions, Pose2d.kZero);
    warmupEstimator.updateWithTime(loopPeriodSec, Rotation2d.kZero, lastModulePositions);
    warmupEstimator.addVisionMeasurement(Pose2d.kZero, loopPeriodSec, VecBuilder.fill(0.1, 0.1, 0.1));
    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/ChassisSpeeds", getChassisSpeeds());
    Logger.recordOutput("Drive/Setpoints", states);
    Logger.recordOutput("Drive/MeasuredStates", states);
  }
}
