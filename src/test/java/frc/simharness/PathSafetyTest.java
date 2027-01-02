package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.drive.Drive;
import frc.lib.drive.VirtualGeofence;
import frc.lib.util.SafeAutoBuilder;
import frc.lib.vision.Vision;
import frc.lib.vision.VisionIOSim;
import frc.robot.RobotContainer;
import frc.robot.RobotIdentity;
import frc.robot.Superstructure.State;
import frc.robot.autos.StudentAutoRoutines;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;

/** Exercise the actual FUEL chooser, including placement before the first shot and failed legs. */
class PathSafetyTest {
  private RobotContainer robot;
  private Drive drive;
  private Pose2d start;

  @BeforeEach
  void setup() {
    HAL.initialize(500, 0);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.setTest(false);
    DriverStationSim.setAutonomous(true);
    enable(false);
    SafeAutoBuilder.clearLastDiagnostic();
    SafeAutoBuilder.setDeterministicPathFollowerForTest(true);
    robot = new RobotContainer(RobotIdentity.FUEL, Path.of("src/main/deploy/configs"), true);
    robot.resetMechanismEncoders();
    drive = robot.getDrive();
    start = drive.getPathStartingPose("Hub to Depot").orElseThrow();
  }

  @AfterEach
  void cleanup() {
    CommandScheduler.getInstance().cancelAll();
    choose(RobotContainer.SAFE_DEFAULT_AUTO_NAME);
    robot.close();
    SafeAutoBuilder.setDeterministicPathFollowerForTest(null);
    SafeAutoBuilder.clearLastDiagnostic();
    SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();
  }

  private static void enable(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  private Command choose(String name) {
    var nt = NetworkTableInstance.getDefault();
    try (var selection = nt.getStringTopic("/SmartDashboard/Auto/Chooser/selected").publish()) {
      SmartDashboard.updateValues();
      selection.set(name);
      nt.flushLocal();
      SmartDashboard.updateValues();
      robot.getAutoChooser().periodic();
      Command selected = robot.getAutonomousCommand();
      assertEquals(name, selected.getName());
      return selected;
    }
  }

  private void calibrate(Pose2d measured) {
    enable(false);
    var vision = robot.getVision();
    for (int i = 0; i < vision.getCameraCount(); i++) {
      ((VisionIOSim) vision.getCameraIo(i)).setVisibleTagSimulation(2, 2.0, 0.0);
    }
    for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES; i++) {
      drive.setPose(measured);
      vision.periodic();
      robot.getPreMatchCalibrator().updateDisabled();
    }
    assertTrue(
        robot.getPreMatchCalibrator().getFreshStartPose(Vision.currentTimestampSec()).isPresent());
    enable(true);
  }

  private void assertStopped() {
    var speeds = drive.getLastCommandedSpeeds();
    assertEquals(0.0, Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));
    assertEquals(0.0, speeds.omegaRadiansPerSecond);
    assertEquals(State.IDLE, robot.getSuperstructure().getState());
    assertEquals(0.0, robot.getFeeder().getTargetVelocity());
    assertEquals(0.0, robot.getShooter().getTargetVelocity());
    assertEquals(0.0, robot.getIntake().getTargetVelocity());
    assertEquals(0.0, robot.getIndexer().getTargetVelocity());
  }

  private void assertBlocked(Command route, Pose2d measured) {
    SafeAutoBuilder.clearLastDiagnostic();
    drive.setPose(measured);
    robot.getSuperstructure().requestState(State.OUTTAKING);
    assertTrue(robot.getFeeder().getTargetVelocity() > 0.0);
    CommandScheduler.getInstance().schedule(route);
    assertEquals(measured, drive.getPose(), "Never replace the actual pose with the path start");
    assertStopped();
    CommandScheduler.getInstance().run();
    assertFalse(route.isScheduled());
    assertTrue(SafeAutoBuilder.getLastStatus().startsWith("BLOCKED:"));
    assertStopped();
  }

  static Stream<Arguments> depotRoutes() {
    return Stream.of(
        Arguments.of(StudentAutoRoutines.HUB_TO_DEPOT_AUTO_NAME, "Hub to Depot"),
        Arguments.of(StudentAutoRoutines.HUB_TO_DEPOT_SHOWCASE_AUTO_NAME, "Hub to Depot"),
        Arguments.of(StudentAutoRoutines.FULL_CYCLE_PATHPLANNER_AUTO_NAME, "Hub to Depot"),
        Arguments.of(StudentAutoRoutines.LEFT_TO_DEPOT_AUTO_NAME, "Left to Depot"),
        Arguments.of(StudentAutoRoutines.RIGHT_TO_DEPOT_AUTO_NAME, "Right to Depot"));
  }

  @ParameterizedTest
  @MethodSource("depotRoutes")
  void chooserRejectsMissingCalibrationBeforeAnyShot(String name, String path) {
    Command route = choose(name);
    Pose2d mark = drive.getPathStartingPose(path).orElseThrow();
    enable(true);
    assertBlocked(route, new Pose2d(mark.getX() + 0.60, mark.getY(), mark.getRotation()));
    assertBlocked(route, mark);
  }

  @Test
  void bothTheFreshFixAndTheFusedPoseMustBeOnTheMark() {
    Command route = choose(StudentAutoRoutines.HUB_TO_DEPOT_AUTO_NAME);
    Pose2d misplaced = new Pose2d(start.getX() + 0.60, start.getY(), start.getRotation());
    calibrate(misplaced);
    assertBlocked(route, start);
    calibrate(start);
    assertBlocked(route, misplaced);
    robot.getPreMatchCalibrator().onManualHeadingReset();
    assertBlocked(route, start);
  }

  private Command enterPath() {
    Command route = choose(StudentAutoRoutines.HUB_TO_DEPOT_AUTO_NAME);
    startPath(route);
    return route;
  }

  private void startPath(Command route) {
    calibrate(start);
    CommandScheduler.getInstance().schedule(route);
    for (int i = 0; i < 150 && !SafeAutoBuilder.getLastStatus().equals("Running"); i++) {
      CommandScheduler.getInstance().run();
    }
    assertEquals("Running", SafeAutoBuilder.getLastStatus());
    assertTrue(route.isScheduled());
  }

  @ParameterizedTest
  @ValueSource(booleans = {true, false})
  void cancelledPathCannotRotateOrFeedForTheNext120Cycles(boolean aligned) {
    Command route = enterPath();
    Translation2d offPath = new Translation2d(start.getX(), start.getY() - 1.80);
    Rotation2d aim = RobotContainer.HUB_TARGET_METERS.minus(offPath).getAngle();
    drive.setPose(new Pose2d(offPath, aligned ? aim : Rotation2d.kZero));
    CommandScheduler.getInstance().run();
    assertTrue(SafeAutoBuilder.getLastStatus().startsWith("CANCELLED: Position error"));
    boolean stoppedImmediately = !route.isScheduled();
    for (int i = 0; i < 120; i++) {
      CommandScheduler.getInstance().run();
      assertStopped();
    }
    assertTrue(stoppedImmediately);
  }

  @Test
  void successfulPathDoesAllowTheSecondVolley() {
    Command route = enterPath();
    drive.setPose(new Pose2d(start.getX(), start.getY() - 1.80, Rotation2d.kZero));
    CommandScheduler.getInstance().run();
    assertFalse(route.isScheduled());
    assertStopped();
    // Let the wheels stop before collecting the next stationary calibration window.
    enable(false);
    for (int i = 0; i < 50; i++) {
      CommandScheduler.getInstance().run();
    }
    // A new enable reuses this exact chooser command, not a newly built path.
    startPath(route);
    boolean fed = false;
    double minX = start.getX();
    for (int i = 0; i < 500 && route.isScheduled(); i++) {
      CommandScheduler.getInstance().run();
      minX = Math.min(minX, drive.getPose().getX());
      fed |= robot.getFeeder().getTargetVelocity() < 0.0;
    }
    assertFalse(route.isScheduled());
    assertEquals("Done", SafeAutoBuilder.getLastStatus());
    assertTrue(minX < 1.3, "Must actually drive to the Depot");
    assertTrue(fed, "The second volley must still feed");
    assertStopped();
  }

  @ParameterizedTest
  @ValueSource(
      strings = {StudentAutoRoutines.HUB_TO_DEPOT_AUTO_NAME, "Hub to Depot PathPlanner Path"})
  void interruptedIntakeMarkerStopsMechanismsImmediately(String name) {
    Command route = choose(name);
    startPath(route);
    for (int i = 0; i < 200 && robot.getSuperstructure().getState() != State.INTAKING; i++) {
      CommandScheduler.getInstance().run();
    }
    assertEquals(State.INTAKING, robot.getSuperstructure().getState());
    CommandScheduler.getInstance().cancel(route);
    assertStopped();
  }

  @Test
  void pathBlockedAfterFirstShotDoesNotStartSecondShot() {
    Command route = choose(StudentAutoRoutines.HUB_TO_DEPOT_AUTO_NAME);
    calibrate(start);
    CommandScheduler.getInstance().schedule(route);
    for (int i = 0; i < 10; i++) {
      CommandScheduler.getInstance().run();
    }
    assertEquals(State.SHOOTING, robot.getSuperstructure().getState());
    drive.setPose(new Pose2d(start.getX() + 0.60, start.getY(), start.getRotation()));
    for (int i = 0; i < 130 && route.isScheduled(); i++) {
      CommandScheduler.getInstance().run();
    }
    assertTrue(SafeAutoBuilder.getLastStatus().startsWith("BLOCKED:"));
    assertFalse(route.isScheduled());
    assertStopped();
  }

  @Test
  void timeoutIsNotArrivalEvenWhenRobotStaysCloseToThePath() {
    Command route = enterPath();
    // Hold the robot near the start but outside the end tolerance of this out-and-back path.
    Pose2d stuck = new Pose2d(start.getX() + 0.4, start.getY(), start.getRotation());
    for (int i = 0; i < 310 && route.isScheduled(); i++) {
      drive.setPose(stuck);
      CommandScheduler.getInstance().run();
    }
    assertFalse(route.isScheduled());
    assertTrue(SafeAutoBuilder.getLastCancelReason().contains("timed out"));
    assertStopped();
  }

  @Test
  void stayingAtTheHubIsNotADepotTrip() {
    Command route = enterPath();
    for (int i = 0; i < 310 && route.isScheduled(); i++) {
      drive.setPose(start);
      CommandScheduler.getInstance().run();
      assertFalse(robot.getSuperstructure().getState() == State.SHOOTING);
    }
    assertFalse(route.isScheduled());
    assertTrue(SafeAutoBuilder.getLastCancelReason().contains("waypoints"));
    assertStopped();
  }

  @Test
  void followerFinishingShortDoesNotReleaseNextCommand() {
    enable(true);
    drive.setPose(start);
    // Mimic the native follower's elapsed timer, not the deterministic follower's position test.
    Pose2d end = new Pose2d(start.getX() + 1.0, start.getY(), start.getRotation());
    var leg =
        SafeAutoBuilder.wrap(
                Commands.runOnce(() -> {}, drive),
                () -> List.of(start, end),
                1.0,
                drive::getPose,
                drive::getChassisSpeeds,
                drive::stopOutputs,
                SafeAutoBuilder.Limits.DEFAULT,
                drive::getLoopPeriodSeconds,
                drive::getFieldFrame,
                drive::wasGeofenceBlockedLastCommand,
                drive::getLastGeofenceBlockReason)
            .requireArrivalWithin(1.0);
    var route =
        leg.andThenOnSuccess(
            Commands.runOnce(() -> robot.getSuperstructure().requestState(State.OUTTAKING)));
    CommandScheduler.getInstance().schedule(route);
    CommandScheduler.getInstance().run();
    assertFalse(route.isScheduled());
    assertTrue(SafeAutoBuilder.getLastCancelReason().contains("short of goal"));
    assertStopped();
  }

  @Test
  void showcaseWingTimeoutCannotStartOrbitShot() {
    Command route = choose(StudentAutoRoutines.HUB_TO_DEPOT_SHOWCASE_AUTO_NAME);
    calibrate(start);
    CommandScheduler.getInstance().schedule(route);
    for (int i = 0; i < 450 && !SafeAutoBuilder.getLastStatus().equals("Done"); i++) {
      CommandScheduler.getInstance().run();
    }
    assertEquals("Done", SafeAutoBuilder.getLastStatus());
    for (int i = 0; i < 150 && !SafeAutoBuilder.getLastStatus().equals("Running"); i++) {
      CommandScheduler.getInstance().run();
    }
    assertEquals("Running", SafeAutoBuilder.getLastStatus());
    assertEquals(State.INTAKING, robot.getSuperstructure().getState());
    for (int i = 0; i < 120 && route.isScheduled(); i++) {
      drive.setPose(start);
      CommandScheduler.getInstance().run();
    }
    assertFalse(route.isScheduled());
    assertTrue(SafeAutoBuilder.getLastCancelReason().contains("timed out"));
    assertStopped();
  }

  @Test
  void deterministicFollowerDeadlineReportsFailureOnItsOwn() {
    enable(true);
    drive.setPose(new Pose2d(start.getX() + 0.4, start.getY(), start.getRotation()));
    Command path = drive.followPathCommand("Hub to Depot");
    path.initialize();
    for (int i = 0; i < 750 && !path.isFinished(); i++) {
      path.execute();
    }
    assertTrue(path.isFinished());
    path.end(false);
    assertTrue(SafeAutoBuilder.getLastCancelReason().contains("timed out"));
    assertStopped();
  }

  @Test
  void missingPathIsBlockedRatherThanSuccessfulNoOp() {
    enable(true);
    Command path = drive.followPathCommand("Missing safety test path");
    CommandScheduler.getInstance().schedule(path);
    CommandScheduler.getInstance().run();
    assertFalse(path.isScheduled());
    assertTrue(SafeAutoBuilder.getLastStatus().startsWith("BLOCKED:"));
    assertStopped();
  }

  @Test
  void defaultAutoIsDoNothingAndCamerasCsvHasNoFabricatedChassis3Rows() throws Exception {
    assertEquals(RobotContainer.SAFE_DEFAULT_AUTO_NAME, robot.getAutonomousCommand().getName());
    String camerasCsv =
        Files.readString(Path.of("src/main/deploy/configs/cameras.csv"), StandardCharsets.UTF_8);
    assertFalse(
        camerasCsv.lines().anyMatch(line -> line.trim().startsWith("CHASSIS_3,")),
        "cameras.csv must not ship fabricated CHASSIS_3 camera geometry");
  }

  @Test
  void manualHeadingResetAndDisabledOnlyRearmProtectCustomAndDepotRoutes() {
    var driver = new XboxControllerSim(0);
    driver.setYButton(false);
    driver.setBackButton(false);
    driver.notifyNewData();
    try {
      var cal = robot.getPreMatchCalibrator();
      cal.setExpectedStartPose(start);
      calibrate(start);
      assertTrue(cal.isGyroSeeded());
      assertTrue(cal.isReadyToPlay());

      // Pressing Y while Disabled resets heading and invalidates stale vision readiness.
      enable(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.notifyNewData();
      drive.setPose(new Pose2d(start.getX(), start.getY(), Rotation2d.fromDegrees(90.0)));
      CommandScheduler.getInstance().run();
      driver.setYButton(true);
      driver.notifyNewData();
      CommandScheduler.getInstance().run();
      driver.setYButton(false);
      driver.notifyNewData();
      CommandScheduler.getInstance().run();

      assertEquals(0.0, drive.getPose().getRotation().getDegrees(), 1e-4);
      assertTrue(cal.isManualHeadingOverrideActive());
      assertFalse(cal.isGyroSeeded(), "Manual Y reset must clear stale gyroSeeded");
      assertFalse(cal.isReadyToPlay(), "Manual Y reset must clear stale readyToPlay");

      // Extra vision samples while override is active must neither overwrite heading nor re-seed.
      var vision = robot.getVision();
      for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES + 5; i++) {
        vision.periodic();
        cal.updateDisabled();
      }
      assertEquals(0.0, drive.getPose().getRotation().getDegrees(), 1e-4);
      assertFalse(cal.isGyroSeeded());
      assertTrue(cal.getFreshStartPose(Vision.currentTimestampSec()).isEmpty());

      // Custom route and all 5 depot routes must report manual heading reset + re-arm guidance.
      DriverStationSim.setAutonomous(true);
      enable(true);
      Command customRoute = choose(StudentAutoRoutines.CUSTOM_FIELD_MULTI_WAYPOINT_AUTO_NAME);
      Pose2d customStart = new Pose2d(3.10, 4.05, Rotation2d.kZero);
      assertBlocked(customRoute, customStart);
      assertManualResetReason(SafeAutoBuilder.getLastCancelReason());
      for (var args : depotRoutes().toList()) {
        String name = (String) args.get()[0];
        String pathName = (String) args.get()[1];
        Command depotRoute = choose(name);
        Pose2d mark = drive.getPathStartingPose(pathName).orElseThrow();
        assertBlocked(depotRoute, mark);
        assertManualResetReason(SafeAutoBuilder.getLastCancelReason());
      }

      // Re-arming while Enabled (via controller Back or direct call) must be refused.
      DriverStationSim.setAutonomous(false);
      enable(true);
      CommandScheduler.getInstance().run();
      driver.setBackButton(true);
      driver.notifyNewData();
      CommandScheduler.getInstance().run();
      driver.setBackButton(false);
      driver.notifyNewData();
      CommandScheduler.getInstance().run();
      assertTrue(cal.isManualHeadingOverrideActive(), "Back while Enabled must not re-arm");
      assertFalse(
          cal.rearmVisionCalibration(false), "Direct re-arm while Enabled must return false");

      // Re-arming while Disabled clears override and keeps stale cached frames out of the window.
      enable(false);
      drive.setPose(start);
      CommandScheduler.getInstance().run();
      driver.setBackButton(true);
      driver.notifyNewData();
      CommandScheduler.getInstance().run();
      assertFalse(cal.isManualHeadingOverrideActive(), "Back while Disabled re-arms vision");
      cal.updateDisabled();
      assertFalse(cal.isGyroSeeded(), "Stale cached frame must not re-seed after re-arm");
      assertTrue(
          cal.describeStartBlockReason(Vision.currentTimestampSec()).contains("0/50"),
          cal.describeStartBlockReason(Vision.currentTimestampSec()));
      assertTrue(cal.getFreshStartPose(Vision.currentTimestampSec()).isEmpty());

      // Releasing Back ticks CommandScheduler once (1 new vision.periodic() frame); 48 more -> 49.
      driver.setBackButton(false);
      driver.notifyNewData();
      CommandScheduler.getInstance().run();
      cal.updateDisabled();
      assertTrue(
          cal.describeStartBlockReason(Vision.currentTimestampSec()).contains("1/50"),
          cal.describeStartBlockReason(Vision.currentTimestampSec()));
      for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES - 2; i++) {
        drive.setPose(start);
        vision.periodic();
        cal.updateDisabled();
      }
      assertFalse(cal.isGyroSeeded());
      assertTrue(cal.getFreshStartPose(Vision.currentTimestampSec()).isEmpty());
      assertTrue(cal.describeStartBlockReason(Vision.currentTimestampSec()).contains("49/50"));
      drive.setPose(start);
      vision.periodic();
      cal.updateDisabled();
      assertTrue(cal.isGyroSeeded());
      assertTrue(cal.isReadyToPlay());
      assertTrue(cal.getFreshStartPose(Vision.currentTimestampSec()).isPresent());

      // Camera loss (vision toggled off, then tag blackout while enabled) needs 50 fresh samples.
      vision.setVisionEnabled(false);
      vision.periodic();
      cal.updateDisabled();
      assertFalse(cal.isGyroSeeded());
      assertFalse(cal.isReadyToPlay());
      assertTrue(cal.describeStartBlockReason(Vision.currentTimestampSec()).contains("turned off"));
      vision.setVisionEnabled(true);
      SimHooks.pauseTiming();
      try {
        for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES; i++) {
          SimHooks.stepTiming(0.02);
          drive.setPose(start);
          vision.periodic();
          cal.updateDisabled();
        }
        assertTrue(cal.isGyroSeeded());
        assertTrue(cal.isReadyToPlay());

        for (int i = 0; i < vision.getCameraCount(); i++) {
          ((VisionIOSim) vision.getCameraIo(i)).setVisibleTagSimulation(0, 2.0, 0.0);
        }
        SimHooks.stepTiming(VirtualGeofence.MAX_TAG_AGE_SEC + 0.5);
        vision.periodic();
        cal.updateDisabled();
        assertFalse(cal.isGyroSeeded(), "Tag blackout past MAX_TAG_AGE_SEC clears gyroSeeded");
        assertFalse(cal.isReadyToPlay(), "Tag blackout past MAX_TAG_AGE_SEC clears readyToPlay");
        assertTrue(cal.getFreshStartPose(Vision.currentTimestampSec()).isEmpty());
        assertTrue(cal.describeStartBlockReason(Vision.currentTimestampSec()).contains("0/50"));

        for (int i = 0; i < vision.getCameraCount(); i++) {
          ((VisionIOSim) vision.getCameraIo(i)).setVisibleTagSimulation(2, 2.0, 0.0);
        }
        for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES - 1; i++) {
          SimHooks.stepTiming(0.02);
          drive.setPose(start);
          vision.periodic();
          cal.updateDisabled();
        }
        assertFalse(cal.isGyroSeeded(), "49 frames after camera recovery must stay unseeded");
        assertTrue(cal.describeStartBlockReason(Vision.currentTimestampSec()).contains("49/50"));
        SimHooks.stepTiming(0.02);
        drive.setPose(start);
        vision.periodic();
        cal.updateDisabled();
        assertTrue(cal.isGyroSeeded(), "50 frames after camera recovery re-seed");
        assertTrue(cal.isReadyToPlay());
      } finally {
        SimHooks.resumeTiming();
      }
    } finally {
      driver.setYButton(false);
      driver.setBackButton(false);
      driver.notifyNewData();
    }
  }

  @Test
  void bareChassisPreservesManualHeadingResetInDisabledAndTeleop() {
    choose(RobotContainer.SAFE_DEFAULT_AUTO_NAME);
    robot.close();
    SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();
    var driver = new XboxControllerSim(0);
    driver.setYButton(false);
    driver.notifyNewData();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setAutonomous(false);
    enable(false);
    robot = new RobotContainer(RobotIdentity.CHASSIS_3, Path.of("src/main/deploy/configs"), true);
    drive = robot.getDrive();
    try {
      assertEquals(0, robot.getCameraCount());
      assertEquals(RobotContainer.SAFE_DEFAULT_AUTO_NAME, robot.getAutonomousCommand().getName());
      drive.setPose(new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(90.0)));
      CommandScheduler.getInstance().run();
      driver.setYButton(true);
      driver.notifyNewData();
      CommandScheduler.getInstance().run();
      driver.setYButton(false);
      driver.notifyNewData();
      assertEquals(0.0, drive.getPose().getRotation().getDegrees(), 1e-4);

      DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
      enable(true);
      drive.setPose(new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(45.0)));
      CommandScheduler.getInstance().run();
      driver.setYButton(true);
      driver.notifyNewData();
      CommandScheduler.getInstance().run();
      driver.setYButton(false);
      driver.notifyNewData();
      assertEquals(180.0, Math.abs(drive.getPose().getRotation().getDegrees()), 1e-4);
    } finally {
      driver.setYButton(false);
      driver.notifyNewData();
    }
  }

  private static void assertManualResetReason(String reason) {
    assertTrue(
        reason.contains("manual heading reset (Y)")
            && reason.contains(PreMatchCalibrator.REARM_VISION_CONTROL_LABEL)
            && reason.contains("Disabled")
            && reason.contains("calibration"),
        "Expected manual heading reset guidance, got: " + reason);
  }
}
