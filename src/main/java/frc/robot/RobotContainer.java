package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.lib.commands.PitSystemCheckCmd;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.drive.Drive;
import frc.lib.fluxfig.FluxFig;
import frc.lib.mechanism.PositionMechanism;
import frc.lib.mechanism.VelocityMechanism;
import frc.lib.safety.BatteryIO;
import frc.lib.safety.BatteryMonitor;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.FieldPositions;
import frc.lib.util.PiecewiseSensitivity;
import frc.lib.util.VirtualBatterySim;
import frc.lib.vision.Vision;
import frc.robot.RobotIoFactory.WiredHardware;
import frc.robot.Superstructure.State;
import frc.robot.commands.ShotCalibrationCmd;
import frc.robot.util.ShotCalculator;
import frc.robot.util.ShotCalculator.ShotSolution;
import java.nio.file.Path;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Unified 2026 roboRIO robot container coordinating {@link RobotIoFactory}, {@link
 * ConfigChangeWatchdog}, {@link LiveTuningController}, {@link CanBusMonitor}, {@link
 * PowerProtectionLoop}, {@link AutoChooserCoordinator}, and {@link OperatorBindings}.
 */
public class RobotContainer {
  public enum OperatingMode {
    COMPETITION,
    TRAINING
  }

  public static final Translation2d HUB_TARGET_METERS = new Translation2d(4.626, 4.035);
  public static final Pose2d BLUE_HUB_ALIGN_POSE = new Pose2d(2.5, 4.1, Rotation2d.kZero);
  public static final String SAFE_DEFAULT_AUTO_NAME = "Do Nothing (Safe Default)";
  public static final double MANUAL_JOG_VOLTS = 1.8;

  private final RobotIdentity identity;
  private final Robot.Mode robotMode;
  private final FluxFig fluxFig;
  private final ConfigChangeWatchdog configWatchdog;
  private final WiredHardware hardware;
  private final PowerProtectionLoop powerProtectionLoop = new PowerProtectionLoop();
  private final LiveTuningController liveTuningController;
  private final AutoChooserCoordinator autoCoordinator;
  private final CommandXboxController driverController = new CommandXboxController(0);
  private final CommandXboxController operatorController = new CommandXboxController(1);
  private Rotation2d lastSeededOperatorForward = Rotation2d.kZero;

  public RobotContainer(RobotIdentity identity, Path configDir, boolean forceSimIo) {
    this(identity, configDir, null, forceSimIo ? Robot.Mode.SIM : Robot.Mode.REAL, null, null);
  }

  public RobotContainer(
      RobotIdentity identity, Path configDir, FluxFig preloadedFluxFig, Robot.Mode robotMode) {
    this(identity, configDir, preloadedFluxFig, robotMode, null, null);
  }

  public RobotContainer(
      RobotIdentity identity,
      Path configDir,
      FluxFig preloadedFluxFig,
      boolean forceSimIo,
      FluxFig.TuningBackend tuningBackend,
      Path tmpTunedSnapshotPath) {
    this(
        identity,
        configDir,
        preloadedFluxFig,
        forceSimIo ? Robot.Mode.SIM : Robot.Mode.REAL,
        tuningBackend,
        tmpTunedSnapshotPath);
  }

  public RobotContainer(
      RobotIdentity identity,
      Path configDir,
      FluxFig preloadedFluxFig,
      Robot.Mode robotMode,
      FluxFig.TuningBackend tuningBackend,
      Path tmpTunedSnapshotPath) {
    this.identity = (identity != null) ? identity : RobotIdentity.DEFAULT_FALLBACK;
    this.robotMode = (robotMode != null) ? robotMode : Robot.Mode.SIM;
    this.fluxFig =
        (preloadedFluxFig != null)
            ? preloadedFluxFig
            : ConfigChangeWatchdog.loadBootConfig(configDir, this.identity);
    this.configWatchdog = new ConfigChangeWatchdog(configDir, this.fluxFig);
    this.hardware = RobotIoFactory.create(this.identity, this.fluxFig, this.robotMode);
    this.liveTuningController =
        new LiveTuningController(
            this.identity,
            this.robotMode,
            this.fluxFig,
            hardware.drive(),
            hardware.joystickSensitivity(),
            hardware.rotationSensitivity(),
            tuningBackend,
            tmpTunedSnapshotPath);

    this.lastSeededOperatorForward = FieldPositions.operatorForward();
    if (this.robotMode != Robot.Mode.REPLAY) {
      hardware
          .drive()
          .setPose(
              new Pose2d(
                  hardware.drive().getPose().getTranslation(), this.lastSeededOperatorForward));
    }

    this.autoCoordinator =
        new AutoChooserCoordinator(
            hardware,
            () -> updateShootOnTheMove(true),
            this::createSafeHoodHomingCommand,
            this::createPitSystemCheckCommand);
    Logger.recordOutput("Robot/MotionAllowedAtBoot", !hardware.drive().isInhibited());
    Logger.recordOutput("Robot/MotionLockoutReason", hardware.motionLockoutReason());
    if (!hardware.drive().isInhibited()) {
      OperatorBindings.configure(this, driverController, operatorController, hardware);
    }

    configWatchdog.recordBootTelemetry();
    Logger.recordOutput("FluxFig/Modified", false);
    Logger.recordOutput("Drive/OdometryFrequencyHz", hardware.swerveConfig().odometryFrequencyHz());
    Logger.recordOutput("Vision/CameraCount", hardware.cameraCount());
  }

  public static boolean isPitTestAllowed() {
    return !DriverStation.isFMSAttached() && DriverStation.isTest();
  }

  public static Pose2d getHubAlignTargetPose(boolean isRedAlliance) {
    Pose2d activeBlue = FieldPositions.fromWallBlue(BLUE_HUB_ALIGN_POSE);
    return isRedAlliance ? FieldPositions.mirrorRotational(activeBlue) : activeBlue;
  }

  public void resetFieldHeading() {
    Rotation2d opForward = FieldPositions.operatorForward();
    hardware.drive().setPose(new Pose2d(hardware.drive().getPose().getTranslation(), opForward));
    lastSeededOperatorForward = opForward;
    hardware.preMatchCalibrator().onManualHeadingReset();
  }

  public void stopDrive() {
    hardware.drive().stopOutputs();
  }

  public void resetSuperstructureToIdle() {
    hardware.superstructure().requestState(State.IDLE);
  }

  public void resetMechanismEncoders() {
    hardware.tilter().stop();
    hardware.hood().stop();
    Logger.recordOutput(
        "Superstructure/EncodersZeroed",
        hardware.tilter().resetPosition() && hardware.hood().resetPosition());
  }

  public boolean resetMechanismEncodersIfIdleAndStowed() {
    return OperatorBindings.resetMechanismEncodersIfIdleAndStowed(
        hardware, this::resetMechanismEncoders);
  }

  public Command createSafeHoodHomingCommand() {
    return OperatorBindings.createSafeHoodHomingCommand(hardware, this::resetSuperstructureToIdle);
  }

  public Command createManualJogCommand(PositionMechanism mechanism, double volts) {
    return OperatorBindings.createManualJogCommand(
        hardware, mechanism, volts, this::resetSuperstructureToIdle);
  }

  public Command createManualShortShotCommand() {
    return OperatorBindings.createManualShortShotCommand(hardware);
  }

  public PitSystemCheckCmd createPitSystemCheckCommand() {
    return OperatorBindings.createPitSystemCheckCommand(
        hardware, hardware.ghostSuperstructureActive(), this::resetSuperstructureToIdle);
  }

  public ShotCalibrationCmd createShotCalibrationCommand() {
    return OperatorBindings.createShotCalibrationCommand(hardware);
  }

  public void updateVisionOrientation() {
    Drive drive = hardware.drive();
    hardware
        .vision()
        .setRobotOrientation(
            drive.getRotation(),
            drive.getGyroYawVelocityRadPerSec(),
            hardware.preMatchCalibrator().isGyroSeeded(),
            drive.getMaxTiltRad());
  }

  public void onDisabledInit() {
    runDisabledUpdates(false);
  }

  public void disabledPeriodic() {
    runDisabledUpdates(true);
  }

  private void runDisabledUpdates(boolean allowDiskPoll) {
    boolean fms = DriverStation.isFMSAttached();
    fluxFig.lockProductionOnFms(fms);
    configWatchdog.pollDisabled(fms, allowDiskPoll);
    PreMatchCalibrator cal = hardware.preMatchCalibrator();
    if (robotMode != Robot.Mode.REPLAY
        && DriverStation.isDisabled()
        && (!cal.isGyroSeeded() || cal.isManualHeadingOverrideActive())) {
      Rotation2d opForward = FieldPositions.operatorForward();
      if (!opForward.equals(lastSeededOperatorForward)) {
        hardware
            .drive()
            .setPose(new Pose2d(hardware.drive().getPose().getTranslation(), opForward));
        lastSeededOperatorForward = opForward;
      }
    }
    cal.updateDisabled();
  }

  public void periodicUpdate() {
    liveTuningController.periodicUpdate();
    Logger.recordOutput("FluxFig/ConfigChannel", configWatchdog.getBootConfigChannel());
    Logger.recordOutput("FluxFig/ConfigPreset", configWatchdog.getBootConfigPreset());
    powerProtectionLoop.update(
        hardware.drive(),
        hardware.superstructure(),
        hardware.batteryMonitor(),
        hardware.virtualBatterySim(),
        hardware.faultSupervisor(),
        robotMode,
        hardware.ghostSuperstructureActive());
    hardware.canBusMonitor().periodic();
    Logger.recordOutput("Superstructure/GhostModeActive", hardware.ghostSuperstructureActive());
  }

  public ShotSolution updateShootOnTheMove(boolean fireWhenReady) {
    return OperatorBindings.updateShootOnTheMove(hardware, fireWhenReady);
  }

  public void warmupBeforeCompetitionLoop() {
    OperatorBindings.warmupHardware(hardware);
  }

  public void close() {
    liveTuningController.close();
    CommandScheduler scheduler = CommandScheduler.getInstance();
    for (Subsystem subsystem :
        new Subsystem[] {
          hardware.drive(),
          hardware.vision(),
          hardware.intake(),
          hardware.tilter(),
          hardware.indexer(),
          hardware.feeder(),
          hardware.shooter(),
          hardware.hood(),
          hardware.superstructure()
        }) {
      if (subsystem != null) {
        scheduler.unregisterSubsystem(subsystem);
      }
    }
    for (AutoCloseable closeable : hardware.closeables()) {
      try {
        closeable.close();
      } catch (Exception ex) {
        DriverStation.reportWarning("RobotContainer close error: " + ex.getMessage(), false);
      }
    }
  }

  public static int parseLoopPeriodMs(FluxFig config) {
    return ConfigChangeWatchdog.parseLoopPeriodMs(config);
  }

  public static double selectEffectiveBatteryVoltage(
      boolean forceSimIo, boolean isRealRobot, double realV, double simV) {
    return PowerProtectionLoop.selectEffectiveBatteryVoltage(forceSimIo, isRealRobot, realV, simV);
  }

  public static double selectEffectiveRintMilliOhms(boolean conn, double gauge, double nominal) {
    return PowerProtectionLoop.selectEffectiveRintMilliOhms(conn, gauge, nominal);
  }

  public Command getAutonomousCommand() {
    return !hardware.drive().isInhibited() ? autoCoordinator.getAutonomousCommand() : null;
  }

  public Command getSelectedPitTestCommand() {
    return !hardware.drive().isInhibited() ? autoCoordinator.getSelectedPitTestCommand() : null;
  }

  public Command resolveAutonomousCommand(String s) {
    return !hardware.drive().isInhibited() ? autoCoordinator.resolveAutonomousCommand(s) : null;
  }

  public Command createExampleAutonomousCommand() {
    return autoCoordinator.createExampleAutonomousCommand();
  }

  public LoggedDashboardChooser<Command> getAutoChooser() {
    return autoCoordinator.getAutoChooser();
  }

  public OperatingMode getOperatingMode() {
    return liveTuningController.getOperatingMode();
  }

  public boolean isLiveTuningBackendEnabled() {
    return liveTuningController.isTuningBackendEnabled();
  }

  public boolean checkConfigDiskChangeNow() {
    return configWatchdog.checkConfigDiskChangeNow();
  }

  public boolean isConfigRestartRequired() {
    return configWatchdog.isRestartRequired();
  }

  public String getBootConfigSha256() {
    return configWatchdog.getBootConfigSha256();
  }

  public String getBootConfigChannel() {
    return configWatchdog.getBootConfigChannel();
  }

  public String getBootConfigPreset() {
    return configWatchdog.getBootConfigPreset();
  }

  public RobotIdentity getIdentity() {
    return identity;
  }

  public FluxFig getFluxFig() {
    return fluxFig;
  }

  public FaultSupervisor getFaultSupervisor() {
    return hardware.faultSupervisor();
  }

  public BatteryIO getBatteryIo() {
    return hardware.batteryIo();
  }

  public BatteryMonitor getBatteryMonitor() {
    return hardware.batteryMonitor();
  }

  public CanBusMonitor getCanBusMonitor() {
    return hardware.canBusMonitor();
  }

  public Robot.Mode getRobotMode() {
    return robotMode;
  }

  public VirtualBatterySim getVirtualBatterySim() {
    return hardware.virtualBatterySim();
  }

  public ShotCalculator getShotCalculator() {
    return hardware.shotCalculator();
  }

  public PiecewiseSensitivity getJoystickSensitivity() {
    return hardware.joystickSensitivity();
  }

  public PiecewiseSensitivity getRotationSensitivity() {
    return hardware.rotationSensitivity();
  }

  public Drive getDrive() {
    return hardware.drive();
  }

  public Vision getVision() {
    return hardware.vision();
  }

  public PreMatchCalibrator getPreMatchCalibrator() {
    return hardware.preMatchCalibrator();
  }

  public VelocityMechanism getIntake() {
    return hardware.intake();
  }

  public PositionMechanism getTilter() {
    return hardware.tilter();
  }

  public VelocityMechanism getIndexer() {
    return hardware.indexer();
  }

  public VelocityMechanism getFeeder() {
    return hardware.feeder();
  }

  public VelocityMechanism getShooter() {
    return hardware.shooter();
  }

  public PositionMechanism getHood() {
    return hardware.hood();
  }

  public Superstructure getSuperstructure() {
    return hardware.superstructure();
  }

  public boolean isGhostSuperstructureActive() {
    return hardware.ghostSuperstructureActive();
  }

  public String getMotionLockoutReason() {
    String reason = hardware.drive().getConfigurationFailureReason();
    return (!reason.isEmpty() || !hardware.drive().isInhibited()) ? reason : "Motion inhibited";
  }

  public int getCameraCount() {
    return hardware.cameraCount();
  }
}
