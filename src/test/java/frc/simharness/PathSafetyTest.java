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
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.drive.Drive;
import frc.lib.util.SafeAutoBuilder;
import frc.lib.vision.Vision;
import frc.lib.vision.VisionIOSim;
import frc.robot.RobotContainer;
import frc.robot.RobotIdentity;
import frc.robot.Superstructure.State;
import frc.robot.autos.StudentAutoRoutines;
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
}
