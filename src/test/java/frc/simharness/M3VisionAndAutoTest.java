package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.commands.DriveToPose;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.drive.CarpetSlipSim;
import frc.lib.drive.Drive;
import frc.lib.drive.GyroIO;
import frc.lib.drive.ModuleIOSim;
import frc.lib.drive.SwerveConfig;
import frc.lib.drive.VirtualGeofence;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import frc.lib.util.FieldPositions.CoordinateSystem;
import frc.lib.util.FieldPositions.FieldProfile;
import frc.lib.util.SafeAutoBuilder;
import frc.lib.vision.Vision;
import frc.lib.vision.VisionIO;
import frc.lib.vision.VisionIO.RawTagObservation;
import frc.lib.vision.VisionIO.VisionIOInputs;
import frc.lib.vision.VisionIOSim;
import frc.robot.RobotContainer;
import frc.robot.RobotIdentity;
import frc.robot.Superstructure;
import frc.robot.autos.StudentAutoRoutines;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.nio.file.StandardCopyOption;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogTable;

/**
 * Focused M3.1 / M3.4 / LC-14 verification suite covering 6-DOF AprilTag telemetry, custom {@code
 * apriltags.csv} layouts, PhotonVision {@link VisionIOSim} optical pipeline with motion-blur
 * dropout &amp; pitch perturbations, {@link CarpetSlipSim} weight transfer &amp; slip clamping,
 * native PathPlanner {@code AutoBuilder} wall inset &amp; Blue/Red rotational mirroring, custom
 * multi-waypoint autonomous execution, and radial {@code stopWithX()} headings.
 */
public class M3VisionAndAutoTest {

  @BeforeAll
  public static void initHal() {
    HAL.initialize(500, 0);
  }

  @AfterEach
  public void cleanupSchedulerAfterEach() {
    SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();
  }

  @Test
  public void testRaw6DofTagTransformsLoggedAndReplayable() {
    Transform3d expectedC2t =
        new Transform3d(
            new Translation3d(2.35, -0.42, 0.68),
            new Rotation3d(Math.toRadians(1.5), Math.toRadians(-6.0), Math.toRadians(178.0)));
    VisionIOInputs txInputs = new VisionIOInputs();
    txInputs.connected = true;
    txInputs.tagObservations =
        new RawTagObservation[] {
          new RawTagObservation(12, 0.12, -0.05, 2.48, 0.04, 15.25, expectedC2t)
        };
    txInputs.tagIds = new int[] {12};

    LogTable table = new LogTable(15_250_000L);
    txInputs.toLog(table);

    VisionIOInputs rxInputs = new VisionIOInputs();
    rxInputs.fromLog(table);
    assertEquals(1, rxInputs.tagObservations.length);
    RawTagObservation replayed = rxInputs.tagObservations[0];
    assertEquals(12, replayed.tagId());
    assertEquals(15.25, replayed.timestampSec(), 1e-6);
    assertEquals(expectedC2t.getX(), replayed.cameraToTarget().getX(), 1e-6);
    assertEquals(expectedC2t.getY(), replayed.cameraToTarget().getY(), 1e-6);
    assertEquals(expectedC2t.getZ(), replayed.cameraToTarget().getZ(), 1e-6);
    assertEquals(
        expectedC2t.getRotation().getZ(), replayed.cameraToTarget().getRotation().getZ(), 1e-6);

    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    CameraSpec camSpec = fig.getCamerasForRobot("FUEL").get(0);
    VisionIO rawOnlyIo =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.tagObservations = txInputs.tagObservations;
            inputs.tagIds = new int[] {12};
          }
        };
    Vision vision =
        new Vision(
            (pose, ts, std, trusted) -> {},
            new FaultSupervisor(1),
            new CameraSpec[] {camSpec},
            rawOnlyIo);
    vision.periodic();
    RawTagObservation[] exposed = vision.getLatestRawTagObservations(0);
    assertEquals(1, exposed.length);
    assertEquals(expectedC2t.getX(), exposed[0].cameraToTarget().getX(), 1e-6);
  }

  @Test
  public void testCustomAprilTagsCsvLoadedIntoFieldLayoutAndGeofenceBrakesInCustomFrame(
      @TempDir Path tempDir) throws Exception {
    try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
      for (Path src : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(src, tempDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }
    Files.writeString(
        tempDir.resolve("apriltags.csv"),
        "id,xMeters,yMeters,zMeters,rollDeg,pitchDeg,yawDeg\n"
            + "101,4.00,2.00,0.85,0.0,0.0,180.0\n"
            + "102,0.00,2.00,0.85,0.0,0.0,0.0\n",
        StandardCharsets.UTF_8);

    FluxFig fig = new FluxFig(tempDir);
    FieldFrame customFrame =
        new FieldFrame(
            CoordinateSystem.WALL_BLUE_2026, FieldProfile.SHOP_5X3, 8.0, 5.0, -4.0, 4.0, -2.5, 2.5);
    AprilTagFieldLayout layout = FieldPositions.loadAprilTagLayout(fig, customFrame);
    assertEquals(2, layout.getTags().size(), "Custom apriltags.csv must load exactly 2 tags");
    Pose3d tag101 = layout.getTagPose(101).orElseThrow();
    assertEquals(4.00, tag101.getX(), 1e-4);
    assertEquals(2.00, tag101.getY(), 1e-4);
    assertEquals(0.85, tag101.getZ(), 1e-4);

    // VirtualGeofence must brake outward motion near custom +X wall (4.0m) cleanly
    ChassisSpeeds outward = new ChassisSpeeds(3.5, 0.0, 0.0);
    ChassisSpeeds nearWallClamped =
        VirtualGeofence.clampFieldSpeeds(3.60, 0.0, outward, true, 0.02, customFrame);
    assertEquals(
        0.0,
        nearWallClamped.vxMetersPerSecond,
        1e-6,
        "Outward +X velocity inside clearance envelope of custom 4.0m wall must brake to 0");
    ChassisSpeeds inward = new ChassisSpeeds(-2.0, 0.0, 0.0);
    ChassisSpeeds inwardAllowed =
        VirtualGeofence.clampFieldSpeeds(3.60, 0.0, inward, true, 0.02, customFrame);
    assertTrue(
        inwardAllowed.vxMetersPerSecond < -0.5,
        "Inward escape velocity away from custom wall must remain permitted");
  }

  @Test
  public void testVisionIoSimOpticalPhotonPipelineMotionBlurAndPitchPerturbation() {
    AprilTagFieldLayout customLayout =
        new AprilTagFieldLayout(
            List.of(
                new AprilTag(1, new Pose3d(3.2, 2.0, 0.70, new Rotation3d(0.0, 0.0, Math.PI))),
                new AprilTag(2, new Pose3d(3.2, 2.55, 0.70, new Rotation3d(0.0, 0.0, Math.PI)))),
            8.0,
            5.0);
    CameraSpec frontCam =
        new CameraSpec("FUEL", "cam_optical_test", 0, 0.30, 0.0, 0.45, 0.0, -5.0, 0.0, 1.0);
    Pose2d[] robotPose = {new Pose2d(1.1, 2.25, Rotation2d.kZero)};
    ChassisSpeeds[] speeds = {new ChassisSpeeds(0.0, 0.0, 0.0)};

    try (VisionIOSim optical =
        new VisionIOSim(frontCam, () -> robotPose[0], () -> speeds[0], customLayout)) {
      assertTrue(optical.isUsingPhotonVisionSim());
      VisionIOInputs inputs = new VisionIOInputs();
      boolean sawOpticalPose = false;
      boolean sawRaw6Dof = false;
      for (int i = 0; i < 6; i++) {
        optical.setRobotOrientation(robotPose[0].getRotation(), 0.0, true);
        optical.updateInputs(inputs);
        if (inputs.poseObservations.length > 0) {
          sawOpticalPose = true;
          Pose2d est = inputs.poseObservations[0].robotPose().toPose2d();
          assertTrue(
              est.getTranslation().getDistance(robotPose[0].getTranslation()) < 0.25,
              "Optical VisionSystemSim solved pose must match ground truth within 25 cm (est="
                  + est
                  + ")");
        }
        if (inputs.tagObservations.length > 0) {
          sawRaw6Dof = true;
          assertTrue(
              inputs.tagObservations[0].cameraToTarget().getTranslation().getNorm() > 1.0,
              "Optical VisionSystemSim must populate non-zero raw 6-DOF Camera->Tag Transform3d");
        }
      }
      assertTrue(sawOpticalPose, "Optical PhotonVision sim must produce valid PoseObservations");
      assertTrue(sawRaw6Dof, "Optical PhotonVision sim must produce raw 6-DOF tag transforms");

      // Motion-blur dropout: 100% dropout when speed exceeds 2.0 m/s threshold
      optical.setMotionBlurConfig(1.0, 2.0, 1.5);
      speeds[0] = new ChassisSpeeds(3.2, 0.0, 0.0);
      optical.updateInputs(inputs);
      assertEquals(0, inputs.framesDrainedThisCycle, "Motion blur at 3.2 m/s must drop frame");
      assertEquals(0, inputs.poseObservations.length);

      // Slow speed below threshold + +/-1 deg pitch perturbation must resume finite observations
      speeds[0] = new ChassisSpeeds(0.4, 0.0, 0.0);
      optical.setPitchPerturbationDeg(1.0);
      optical.setPitchBiasDeg(0.5);
      optical.updateInputs(inputs);
      assertTrue(inputs.connected);
      for (var obs : inputs.poseObservations) {
        assertTrue(Double.isFinite(obs.robotPose().getX()));
        assertTrue(Double.isFinite(obs.robotPose().getY()));
      }
    }
  }

  @Test
  public void testCarpetSlipSimWeightTransferAndTractionClamping() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    CarpetSlipSim slipSim = CarpetSlipSim.fromSwerveConfig(cfg, 0.98);
    assertEquals(0.98, slipSim.getTireCof(), 1e-6);

    // Aggressive 4.5 m/s instantaneous step from rest must trigger tire slip & rearward load shift
    ChassisSpeeds achieved = slipSim.applyTraction(new ChassisSpeeds(4.5, 0.0, 0.0), 0.020);
    assertTrue(
        slipSim.getLastSlipRatio() > 0.1,
        "Sudden 4.5 m/s step over 20 ms must saturate carpet friction and report slipRatio > 0.1");
    assertTrue(
        achieved.vxMetersPerSecond > 0.0 && achieved.vxMetersPerSecond < 1.0,
        "Traction-clamped 20 ms launch velocity must stay physically bounded (got "
            + achieved.vxMetersPerSecond
            + " m/s)");
    assertTrue(
        slipSim.getCornerNormalForceN(2) > slipSim.getCornerNormalForceN(0),
        "Forward acceleration must transfer normal load from front (FL) to rear (BL) wheels");
    assertTrue(
        slipSim.getCornerNormalForceN(3) > slipSim.getCornerNormalForceN(1),
        "Forward acceleration must transfer normal load from front (FR) to rear (BR) wheels");
    for (int i = 0; i < 4; i++) {
      assertTrue(slipSim.getCornerNormalForceN(i) >= 0.0);
    }
  }

  @Test
  public void testNativePathPlannerAutoBuilderMirrorAndWallInset() {
    FieldFrame blueFrame = FieldFrame.DEFAULT;
    // Wall inset (-0.20 m): point 0.10 m inside wall must fail preflight; 0.35 m inside must pass
    SafeAutoBuilder.PreflightReport tooCloseToWall =
        SafeAutoBuilder.auditPath(
            List.of(
                new Pose2d(0.10, 4.0, Rotation2d.kZero), new Pose2d(1.5, 4.0, Rotation2d.kZero)),
            new Pose2d(0.10, 4.0, Rotation2d.kZero),
            2.0,
            SafeAutoBuilder.Limits.DEFAULT,
            blueFrame);
    assertFalse(
        tooCloseToWall.passed(), "Waypoint 0.10 m from wall must violate -0.20 m wall inset");

    SafeAutoBuilder.PreflightReport safeInset =
        SafeAutoBuilder.auditPath(
            List.of(
                new Pose2d(0.35, 4.0, Rotation2d.kZero), new Pose2d(1.5, 4.0, Rotation2d.kZero)),
            new Pose2d(0.35, 4.0, Rotation2d.kZero),
            2.0,
            SafeAutoBuilder.Limits.DEFAULT,
            blueFrame);
    assertTrue(safeInset.passed(), "Waypoint 0.35 m inside wall must pass -0.20 m wall inset");

    // Verify Blue and Red rotational mirroring + native PathPlanner AutoBuilder followPathCommand
    AllianceStationID savedStation = DriverStationSim.getAllianceStationId();
    try {
      FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
      SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");

      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.notifyNewData();
      Pose2d blueStart =
          SafeAutoBuilder.getPathStartingPose("Hub to Depot", blueFrame).orElseThrow();

      DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
      DriverStationSim.notifyNewData();
      Pose2d redStart =
          SafeAutoBuilder.getPathStartingPose("Hub to Depot", blueFrame).orElseThrow();
      Pose2d expectedRedStart = blueFrame.mirrorRotational(blueStart);
      assertEquals(expectedRedStart.getX(), redStart.getX(), 0.005);
      assertEquals(expectedRedStart.getY(), redStart.getY(), 0.005);
      assertEquals(
          0.0,
          Math.abs(
              MathUtil.angleModulus(
                  expectedRedStart.getRotation().minus(redStart.getRotation()).getRadians())),
          1e-3);

      Drive redDrive =
          new Drive(
              cfg,
              new GyroIO() {},
              new ModuleIOSim(cfg),
              new ModuleIOSim(cfg),
              new ModuleIOSim(cfg),
              new ModuleIOSim(cfg));
      // Construct commands while on Blue1 (simulating boot-time AutoChooser registration), then
      // switch to Red1 before initialize() to verify dynamic alliance resolution.
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.notifyNewData();
      SafeAutoBuilder.setDeterministicPathFollowerForTest(true);
      try {
        Command redPathCmd = redDrive.followPathCommand("Hub to Depot");

        DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
        DriverStationSim.notifyNewData();
        redDrive.setPose(redStart);
        redPathCmd.initialize();
        for (int i = 0; i < 40 && !redPathCmd.isFinished(); i++) {
          redPathCmd.execute();
          redDrive.periodic();
        }
        redPathCmd.end(true);
      } finally {
        SafeAutoBuilder.setDeterministicPathFollowerForTest(null);
      }
      assertTrue(
          redDrive.getPose().getTranslation().getDistance(redStart.getTranslation()) > 0.10,
          "Native PathPlanner AutoBuilder followPathCommand must drive on Red alliance");
      assertTrue(
          redDrive.getPose().getX() > FieldPositions.HALF_FIELD_LENGTH_METERS,
          "Boot-constructed path command switched to Red before initialize() must stay on Red"
              + " half (x="
              + redDrive.getPose().getX()
              + ")");

      // Boot-constructed Custom-Field Multi-Waypoint Auto must also defer alliance resolution
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.notifyNewData();
      RobotContainer redContainer =
          new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
      try {
        redContainer.resetMechanismEncoders();
        Command deferredCustomAuto =
            StudentAutoRoutines.createCustomFieldMultiWaypointAuto(
                redContainer.getDrive(),
                redContainer.getSuperstructure(),
                redContainer.getShotCalculator());
        DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
        DriverStationSim.notifyNewData();
        deferredCustomAuto.initialize();
        deferredCustomAuto.execute();
        deferredCustomAuto.end(true);
        assertTrue(
            redContainer.getDrive().getPose().getX() > FieldPositions.HALF_FIELD_LENGTH_METERS,
            "Deferred Custom-Field auto initialized on Red1 must seed Red waypoints (x="
                + redContainer.getDrive().getPose().getX()
                + ")");
      } finally {
        redContainer.close();
      }
    } finally {
      DriverStationSim.setAllianceStationId(
          savedStation != null ? savedStation : AllianceStationID.Blue1);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  public void testCustomRouteChooserChecksPlacementAtEnable() {
    AllianceStationID saved = DriverStationSim.getAllianceStationId();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();
    RobotContainer c =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    var nt = NetworkTableInstance.getDefault();
    try (var selected = nt.getStringTopic("/SmartDashboard/Auto/Chooser/selected").publish()) {
      SmartDashboard.updateValues();
      selected.set(StudentAutoRoutines.CUSTOM_FIELD_MULTI_WAYPOINT_AUTO_NAME);
      nt.flushLocal();
      SmartDashboard.updateValues();
      c.getAutoChooser().periodic();
      Command route = c.getAutonomousCommand();
      assertEquals(StudentAutoRoutines.CUSTOM_FIELD_MULTI_WAYPOINT_AUTO_NAME, route.getName());
      Drive drive = c.getDrive();
      Vision vision = c.getVision();
      for (int i = 0; i < vision.getCameraCount(); i++) {
        ((VisionIOSim) vision.getCameraIo(i)).setVisibleTagSimulation(2, 2.0, 0.0);
      }
      drive.setPose(new Pose2d(3.10, 4.05, Rotation2d.kZero));
      assertCustomStartBlocked(c, route, "calibration");
      for (var station : List.of(AllianceStationID.Blue1, AllianceStationID.Red1)) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
        Pose2d expected =
            drive.getFieldFrame().forAlliance(new Pose2d(3.10, 4.05, Rotation2d.kZero));
        for (double offset : new double[] {0.49, 0.50, 0.51, 0.60}) {
          Pose2d measured =
              new Pose2d(expected.getX() + offset, expected.getY(), expected.getRotation());
          drive.setPose(measured);
          for (int n = 0; n < PreMatchCalibrator.REQUIRED_SAMPLES; n++) {
            // Keep the simulated camera at the fixture location throughout the median window.
            drive.setPose(measured);
            vision.periodic();
            c.getPreMatchCalibrator().updateDisabled();
          }
          assertTrue(
              c.getPreMatchCalibrator()
                  .getFreshStartPose(Vision.currentTimestampSec())
                  .isPresent());
          assertTrue(
              c.getPreMatchCalibrator()
                  .getFreshStartPose(vision.getLatestYawTrustedTimestampSec() + 0.51)
                  .isEmpty());
          assertEquals(measured, drive.getPose());
          DriverStationSim.setEnabled(true);
          DriverStationSim.notifyNewData();
          if (offset > 0.50) {
            assertCustomStartBlocked(c, route, "Start pose error");
            // A stale median at the mark must not override a fresh, displaced measurement.
            drive.setPose(expected);
            assertCustomStartBlocked(c, route, "Start pose error");
          } else {
            route.initialize();
            assertEquals("Running", SafeAutoBuilder.getLastStatus());
            assertEquals(measured, drive.getPose());
            assertEquals(Superstructure.State.PREPPING_SHOT, c.getSuperstructure().getState());
            route.end(true);
            assertEquals(Superstructure.State.IDLE, c.getSuperstructure().getState());
            drive.setPose(
                new Pose2d(expected.getX() + 0.60, expected.getY(), expected.getRotation()));
            assertCustomStartBlocked(c, route, "Start pose error");
          }
          DriverStationSim.setEnabled(false);
          DriverStationSim.notifyNewData();
        }
      }
      c.getPreMatchCalibrator().onManualHeadingReset();
      assertCustomStartBlocked(c, route, "calibration");
    } finally {
      c.close();
      DriverStationSim.setAllianceStationId(saved == null ? AllianceStationID.Blue1 : saved);
      DriverStationSim.notifyNewData();
    }
  }

  private static void assertCustomStartBlocked(RobotContainer c, Command route, String reason) {
    Drive drive = c.getDrive();
    Pose2d before = drive.getPose();
    SafeAutoBuilder.clearLastDiagnostic();
    route.initialize();
    assertEquals(before, drive.getPose());
    assertEquals(Superstructure.State.IDLE, c.getSuperstructure().getState());
    assertTrue(route.isFinished());
    route.end(false);
    assertTrue(SafeAutoBuilder.getLastStatus().startsWith("BLOCKED:"));
    assertTrue(
        SafeAutoBuilder.getLastCancelReason().contains(reason),
        SafeAutoBuilder.getLastCancelReason());
    assertCustomStopped(c);
  }

  private static void assertCustomStopped(RobotContainer c) {
    var speeds = c.getDrive().getLastCommandedSpeeds();
    assertEquals(0.0, Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));
    assertEquals(0.0, speeds.omegaRadiansPerSecond);
    assertEquals(Superstructure.State.IDLE, c.getSuperstructure().getState());
    assertEquals(0.0, c.getFeeder().getTargetVelocity());
    assertEquals(0.0, c.getShooter().getTargetVelocity());
  }

  @Test
  public void testCustomRouteBlackoutRequiresFreshCalibrationWindow() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    var c = new RobotContainer(RobotIdentity.CHASSIS_3, Paths.get("src/main/deploy/configs"), true);
    try {
      class Camera implements VisionIO {
        double timestamp = 10;
        double x = 3.1;
        int tags = 2;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
          inputs.connected = true;
          inputs.poseObservations =
              new PoseObservation[] {
                new PoseObservation(
                    timestamp,
                    new Pose3d(x, 4.05, 0, new Rotation3d()),
                    0.01,
                    tags,
                    1.0,
                    ObservationType.PHOTONVISION)
              };
        }
      }
      var cam = new Camera();
      var spec = c.getFluxFig().getCamerasForRobot("FUEL").get(0);
      Vision vision =
          new Vision(
              (p, t, s, trusted) -> {}, new FaultSupervisor(1), new CameraSpec[] {spec}, cam);
      var cal = new PreMatchCalibrator(c.getDrive(), vision);
      for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES; i++) {
        cam.timestamp += 0.02;
        vision.periodicAtTimestamp(cam.timestamp);
        cal.updateDisabled();
      }
      assertTrue(cal.getFreshStartPose(cam.timestamp).isPresent());
      cam.tags = 1;
      cam.timestamp += 0.6;
      vision.periodicAtTimestamp(cam.timestamp);
      cal.updateDisabled();
      assertTrue(
          cal.getFreshStartPose(cam.timestamp).isEmpty(), "Single tag cannot refresh a stale seed");
      cam.tags = 2;
      cam.x = 3.70;
      for (int i = 1; i <= PreMatchCalibrator.REQUIRED_SAMPLES; i++) {
        cam.timestamp += 0.02;
        vision.periodicAtTimestamp(cam.timestamp);
        cal.updateDisabled();
        assertEquals(
            i == PreMatchCalibrator.REQUIRED_SAMPLES,
            cal.getFreshStartPose(cam.timestamp).isPresent());
      }
      assertEquals(3.70, c.getDrive().getPose().getX(), 1e-6);
      double enableTime = cam.timestamp + 0.02;
      cam.timestamp -= 0.80;
      cam.x = 3.10;
      vision.periodicAtTimestamp(enableTime);
      assertEquals(cam.timestamp, vision.getLatestYawTrustedTimestampSec(), 1e-6);
      assertTrue(
          cal.getFreshStartPose(enableTime).isEmpty(), "Late frame after the last disabled update");
    } finally {
      c.close();
    }
  }

  @Test
  public void testCustomRouteStallCannotStartFinalShot() {
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    DriverStationSim.notifyNewData();
    RobotContainer c =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    try {
      var route =
          StudentAutoRoutines.createCustomFieldMultiWaypointAuto(
              c.getDrive(), c.getSuperstructure(), c.getShotCalculator());
      route.initialize();
      assertEquals("Running", SafeAutoBuilder.getLastStatus());
      assertTrue(c.getDrive().getPose().getX() > FieldPositions.HALF_FIELD_LENGTH_METERS);
      boolean intake = false;
      for (int n = 0; n < 500 && !route.isFinished(); n++) {
        route.execute(); // The chassis never advances to the second waypoint.
        var state = c.getSuperstructure().getState();
        intake |= state == Superstructure.State.INTAKING;
        assertFalse(intake && state == Superstructure.State.SHOOTING);
      }
      assertTrue(intake && route.isFinished());
      route.end(false);
      assertTrue(SafeAutoBuilder.getLastCancelReason().contains("timed out"));
      assertCustomStopped(c);
    } finally {
      c.close();
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  public void testCustomRouteRejectsBoundsAndStopsOnGeofence() {
    RobotContainer c =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    try {
      Drive drive = c.getDrive();
      Pose2d start = new Pose2d(3.1, 4.05, Rotation2d.kZero);
      drive.setPose(start);
      var bad =
          StudentAutoRoutines.createCustomFieldMultiWaypointAuto(
              drive,
              c.getSuperstructure(),
              c.getShotCalculator(),
              List.of(start, Pose2d.kZero),
              2.0);
      assertCustomStartBlocked(c, bad, "bounds");
      FieldPositions.setFieldProfile(FieldProfile.SHOP_5X3);
      drive.setPose(Pose2d.kZero);
      var route =
          StudentAutoRoutines.createCustomFieldMultiWaypointAuto(
              drive, c.getSuperstructure(), c.getShotCalculator());
      route.initialize();
      assertEquals("Running", SafeAutoBuilder.getLastStatus());
      int loops = 0;
      while (!route.isFinished() && loops++ < 500) route.execute();
      assertTrue(route.isFinished());
      route.end(false);
      assertTrue(
          SafeAutoBuilder.getLastStatus().startsWith("CANCELLED:"),
          SafeAutoBuilder.getLastStatus());
      assertTrue(loops < 100, "Geofence refusal must not advance to a later aim");
      assertCustomStopped(c);
    } finally {
      c.close();
    }
  }

  @Test
  public void testCustomFieldMultiWaypointAutoInPerturbedSim() {
    AllianceStationID savedStation = DriverStationSim.getAllianceStationId();
    try {
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();

      RobotContainer container =
          new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
      try {
        container.resetMechanismEncoders();
        assertTrue(
            container.getDrive().getCarpetSlipSim() != null,
            "Mode.SIM must wire CarpetSlipSim onto Drive");
        // Enable realistic optical pitch vibration & motion-blur dropout perturbation
        for (int c = 0; c < container.getVision().getCameraCount(); c++) {
          if (container.getVision().getCameraIo(c) instanceof VisionIOSim simCam) {
            simCam.setPitchPerturbationDeg(1.0);
            simCam.setMotionBlurConfig(0.25, 2.2, 1.8);
          }
        }

        Command customAuto =
            StudentAutoRoutines.createCustomFieldMultiWaypointAuto(
                container.getDrive(), container.getSuperstructure(), container.getShotCalculator());
        SafeAutoBuilder.clearLastDiagnostic();
        customAuto.initialize();
        double maxSpeedMps = 0.0;
        double startX = container.getDrive().getPose().getX();
        double maxDistFromStart = 0.0;
        for (int i = 0; i < 750 && !customAuto.isFinished(); i++) {
          container.updateVisionOrientation();
          container.getVision().periodic();
          customAuto.execute();
          container.getDrive().periodic();
          container.getTilter().periodic();
          container.getHood().periodic();
          container.getIntake().periodic();
          container.getIndexer().periodic();
          container.getFeeder().periodic();
          container.getShooter().periodic();
          container.getSuperstructure().periodic();
          container.periodicUpdate();

          ChassisSpeeds cs = container.getDrive().getChassisSpeeds();
          maxSpeedMps =
              Math.max(maxSpeedMps, Math.hypot(cs.vxMetersPerSecond, cs.vyMetersPerSecond));
          maxDistFromStart =
              Math.max(maxDistFromStart, Math.abs(container.getDrive().getPose().getX() - startX));
          assertTrue(Double.isFinite(container.getDrive().getPose().getX()));
          assertTrue(Double.isFinite(container.getDrive().getPose().getY()));
        }
        boolean autoFinished = customAuto.isFinished();
        customAuto.end(!autoFinished);
        assertTrue(
            autoFinished,
            "Custom-Field Multi-Waypoint Auto must complete within 15s (status="
                + SafeAutoBuilder.getLastStatus()
                + ", reason="
                + SafeAutoBuilder.getLastCancelReason()
                + ", pose="
                + container.getDrive().getPose()
                + ", state="
                + container.getSuperstructure().getState()
                + ", maxSpeed="
                + maxSpeedMps
                + ")");
        assertTrue(
            maxSpeedMps >= 1.2 && maxSpeedMps <= 2.75,
            "Multi-waypoint cruise speed must reach 1.5-2.5 m/s band (peak=" + maxSpeedMps + ")");
        assertTrue(
            maxDistFromStart > 0.8,
            "Robot must traverse multi-waypoint circuit (max deltaX=" + maxDistFromStart + " m)");
        assertEquals(
            Superstructure.State.IDLE,
            container.getSuperstructure().getState(),
            "Multi-waypoint auto must finish in Superstructure State.IDLE");
      } finally {
        container.close();
      }
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setAllianceStationId(
          savedStation != null ? savedStation : AllianceStationID.Blue1);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  public void testRadialStopWithXHeadingsForChassis3AndFuel() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    for (String profile : List.of("CHASSIS_3", "FUEL")) {
      SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, profile);
      Rotation2d[] commandedAngles = new Rotation2d[4];
      ModuleIOSim[] mods = new ModuleIOSim[4];
      for (int i = 0; i < 4; i++) {
        final int idx = i;
        mods[i] =
            new ModuleIOSim(cfg) {
              @Override
              public void setTurnPosition(Rotation2d angle) {
                commandedAngles[idx] = angle;
                super.setTurnPosition(angle);
              }
            };
      }
      Drive drive = new Drive(cfg, new GyroIO() {}, mods);
      drive.stopWithX();

      for (int i = 0; i < 4; i++) {
        Rotation2d expectedRadial = cfg.corners()[i].moduleTranslation().getAngle();
        double errDeg =
            Math.abs(
                Math.toDegrees(
                    MathUtil.angleModulus(commandedAngles[i].minus(expectedRadial).getRadians())));
        // SwerveModuleState.optimize() may flip by 180 deg at zero speed; verify axis alignment
        double axisErrDeg = Math.min(errDeg, Math.abs(180.0 - errDeg));
        assertTrue(
            axisErrDeg < 0.25,
            profile
                + " corner "
                + i
                + " stopWithX must align radially to "
                + expectedRadial.getDegrees()
                + " deg (got "
                + commandedAngles[i].getDegrees()
                + " deg)");
      }
      if ("CHASSIS_3".equals(profile)) {
        double flDeg = Math.abs(cfg.corners()[0].moduleTranslation().getAngle().getDegrees());
        assertEquals(
            54.94, flDeg, 0.25, "Rectangular CHASSIS_3 radial FL heading must be ~54.94 deg");
      } else {
        double flDeg = Math.abs(cfg.corners()[0].moduleTranslation().getAngle().getDegrees());
        assertEquals(45.0, flDeg, 0.25, "Square FUEL radial FL heading must be ~45.0 deg");
      }
    }
  }

  @Test
  public void testEveryChooserAutoStaysOnOwnHalfOnRed() {
    FieldProfile savedProfile = FieldPositions.getFieldProfile();
    CoordinateSystem savedCoord = FieldPositions.getCoordinateSystem();
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    SafeAutoBuilder.setDeterministicPathFollowerForTest(true);
    try {
      FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);
      FieldPositions.setCoordinateSystem(CoordinateSystem.WALL_BLUE_2026);
      // Construct chooser/named autos while Blue1 is active (simulating boot registration).
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();

      RobotContainer container =
          new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
      try {
        Drive drive = container.getDrive();
        Superstructure ss = container.getSuperstructure();

        Map<String, Command> autosToVerify =
            new java.util.LinkedHashMap<>(
                StudentAutoRoutines.createNamedAutos(drive, ss, container.getShotCalculator()));
        autosToVerify.put(
            "Hub DriveToPose (2.5m, 4.1m)",
            Commands.defer(
                () ->
                    new DriveToPose(
                        drive,
                        () -> drive.getFieldFrame().forAlliance(RobotContainer.BLUE_HUB_ALIGN_POSE),
                        () -> true),
                Set.of(drive)));
        autosToVerify.put("Hub to Depot PathPlanner Path", drive.followPathCommand("Hub to Depot"));

        // Switch DS to Red1 AFTER construction to verify lazy alliance resolution on every routine.
        DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
        DriverStationSim.notifyNewData();

        for (var entry : autosToVerify.entrySet()) {
          String name = entry.getKey();
          Command cmd = entry.getValue();
          container.resetMechanismEncoders();
          ss.requestState(Superstructure.State.IDLE);
          SafeAutoBuilder.clearLastDiagnostic();

          if (name.startsWith("Hub DriveToPose") || name.equals("Hub to Depot PathPlanner Path")) {
            drive.setPose(
                SafeAutoBuilder.getPathStartingPose("Hub to Depot", drive.getFieldFrame())
                    .orElseThrow());
          } else {
            // Seed at Blue origin before initialize() so any unflipped setPose fails immediately.
            drive.setPose(Pose2d.kZero);
          }

          cmd.initialize();
          double minX = Double.POSITIVE_INFINITY;
          double maxX = Double.NEGATIVE_INFINITY;
          for (int loop = 0; loop < 750 && !cmd.isFinished(); loop++) {
            cmd.execute();
            drive.periodic();
            container.getIntake().periodic();
            container.getTilter().periodic();
            container.getIndexer().periodic();
            container.getFeeder().periodic();
            container.getShooter().periodic();
            container.getHood().periodic();
            ss.periodic();
            Pose2d p = drive.getPose();
            if (loop >= 1) {
              minX = Math.min(minX, p.getX());
              maxX = Math.max(maxX, p.getX());
            }
          }
          cmd.end(!cmd.isFinished());

          String status = SafeAutoBuilder.getLastStatus();
          assertFalse(
              status.startsWith("BLOCKED") || status.startsWith("CANCELLED"),
              "Red auto '"
                  + name
                  + "' failed SafeAuto check ("
                  + status
                  + "): "
                  + SafeAutoBuilder.getLastCancelReason());
          assertTrue(
              minX > FieldPositions.HALF_FIELD_LENGTH_METERS - 0.05
                  && maxX <= FieldPositions.FIELD_LENGTH_METERS + 0.05,
              "Red auto '"
                  + name
                  + "' crossed into Blue half (minX="
                  + minX
                  + ", maxX="
                  + maxX
                  + ", half="
                  + FieldPositions.HALF_FIELD_LENGTH_METERS
                  + ")");
        }
      } finally {
        container.close();
      }
    } finally {
      SafeAutoBuilder.setDeterministicPathFollowerForTest(null);
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      FieldPositions.setFieldProfile(savedProfile);
      FieldPositions.setCoordinateSystem(savedCoord);
    }
  }

  @Test
  public void testShopProfileAutoMovesOrFailsLoudly(@TempDir Path tempDir) throws Exception {
    FieldProfile savedProfile = FieldPositions.getFieldProfile();
    CoordinateSystem savedCoord = FieldPositions.getCoordinateSystem();
    Path cfgDir = tempDir.resolve("configs");
    Files.createDirectories(cfgDir);
    try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
      for (Path src : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(src, cfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }
    Path paramsPath = cfgDir.resolve("parameters.csv");
    String updatedParams =
        Files.readString(paramsPath, StandardCharsets.UTF_8)
            .replace(
                "fieldProfile,FULL_FIELD,FULL_FIELD,FULL_FIELD,FULL_FIELD,FULL_FIELD,",
                "fieldProfile,FULL_FIELD,FULL_FIELD,FULL_FIELD,FULL_FIELD,SHOP_5X3,");
    assertTrue(
        updatedParams.contains(
            "fieldProfile,FULL_FIELD,FULL_FIELD,FULL_FIELD,FULL_FIELD,SHOP_5X3,"),
        "Expected FUEL fieldProfile row in parameters.csv");
    Files.writeString(paramsPath, updatedParams, StandardCharsets.UTF_8);

    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    SafeAutoBuilder.setDeterministicPathFollowerForTest(true);
    try {
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();

      RobotContainer container = new RobotContainer(RobotIdentity.FUEL, cfgDir, true);
      try {
        Drive drive = container.getDrive();
        assertEquals(FieldProfile.SHOP_5X3, drive.getFieldFrame().effectiveFieldProfile());

        // Phase 1: Stale/missing AprilTag vision in SHOP_5X3 must cancel loudly, never claim Done.
        SafeAutoBuilder.clearLastDiagnostic();
        drive.setPose(Pose2d.kZero);
        Command staleShopCmd = drive.followPathCommand("Shop_Center_Shuttle");
        staleShopCmd.initialize();
        for (int i = 0; i < 60 && !staleShopCmd.isFinished(); i++) {
          staleShopCmd.execute();
          drive.periodic();
        }
        staleShopCmd.end(!staleShopCmd.isFinished());
        assertTrue(
            SafeAutoBuilder.getLastStatus().startsWith("CANCELLED:"),
            "SHOP_5X3 auto with stale vision must cancel loudly (status="
                + SafeAutoBuilder.getLastStatus()
                + ")");
        assertFalse(
            SafeAutoBuilder.getLastCancelReason().isBlank(),
            "SHOP_5X3 cancellation must populate getLastCancelReason()");
        assertEquals(
            0.0,
            drive.getPose().getTranslation().getNorm(),
            1e-3,
            "Blocked SHOP_5X3 auto must not drive");

        // Phase 2: Fresh AprilTag vision + Autonomous dead-man wiring must move physically.
        SafeAutoBuilder.clearLastDiagnostic();
        drive.setPose(Pose2d.kZero);
        Command liveShopCmd = drive.followPathCommand("Shop_Center_Shuttle");
        liveShopCmd.initialize();
        double maxDist = 0.0;
        for (int i = 0; i < 200 && !liveShopCmd.isFinished(); i++) {
          drive.addVisionMeasurement(
              drive.getPose(), Timer.getFPGATimestamp(), VecBuilder.fill(0.05, 0.05, 0.05));
          liveShopCmd.execute();
          drive.periodic();
          maxDist = Math.max(maxDist, drive.getPose().getTranslation().getNorm());
        }
        liveShopCmd.end(!liveShopCmd.isFinished());
        assertTrue(
            maxDist > 0.25,
            "SHOP_5X3 auto with fresh AprilTag vision and dead-man must move > 0.25m (got "
                + maxDist
                + "m)");
        assertEquals(
            "Done",
            SafeAutoBuilder.getLastStatus(),
            "Healthy SHOP_5X3 auto must complete cleanly (reason="
                + SafeAutoBuilder.getLastCancelReason()
                + ")");
        assertTrue(SafeAutoBuilder.getLastCancelReason().isBlank());
      } finally {
        container.close();
      }
    } finally {
      SafeAutoBuilder.setDeterministicPathFollowerForTest(null);
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      FieldPositions.setFieldProfile(savedProfile);
      FieldPositions.setCoordinateSystem(savedCoord);
    }
  }

  @Test
  public void testDiagonalGeofenceClampHoldsUnderBrownoutAccelSlew() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    FieldFrame shop =
        new FieldFrame(
            CoordinateSystem.WALL_BLUE_2026,
            FieldProfile.SHOP_5X3,
            FieldPositions.FIELD_LENGTH_METERS,
            FieldPositions.FIELD_WIDTH_METERS,
            0.0,
            5.0,
            0.0,
            3.0);
    Drive drive =
        new Drive(
            cfg,
            new GyroIO() {},
            new java.util.concurrent.locks.ReentrantLock(),
            shop,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    try {
      drive.setVirtualGeofenceDeadMan(() -> true);
      drive.addVisionMeasurement(
          new Pose2d(2.0, 1.5, Rotation2d.kZero),
          Vision.currentTimestampSec(),
          VecBuilder.fill(0.5, 0.5, 0.5));

      // Zero yaw, runVelocity at 0.58 and 0.25 brownout acceleration scales
      drive.setPose(new Pose2d(2.0, 1.5, Rotation2d.kZero));
      drive.setMaxAccelerationScale(1.0);
      drive.runVelocity(new ChassisSpeeds(1.16, 1.16, 0.0));
      drive.setPose(new Pose2d(4.20, 1.5, Rotation2d.kZero));
      drive.setMaxAccelerationScale(0.58);
      drive.runVelocity(new ChassisSpeeds(1.16, 1.16, 0.0));
      ChassisSpeeds cmd58 = drive.getLastCommandedSpeeds();
      assertTrue(
          cmd58.vxMetersPerSecond <= 1e-6,
          "Brownout slew must not leak outward +X velocity past SHOP_5X3 bound (got vx="
              + cmd58.vxMetersPerSecond
              + ")");
      assertTrue(
          cmd58.vyMetersPerSecond > 0.5,
          "Lateral wall-sliding vy must remain active (got vy=" + cmd58.vyMetersPerSecond + ")");

      // Rotated yaw (37 deg) via runFieldRelative at MIN_ACCEL_SCALE = 0.25
      Rotation2d yaw = Rotation2d.fromDegrees(37.0);
      drive.setPose(new Pose2d(2.0, 1.5, yaw));
      drive.setMaxAccelerationScale(1.0);
      drive.runFieldRelative(new ChassisSpeeds(2.0, 2.0, 0.0), true, 0.05);
      drive.setPose(new Pose2d(4.20, 1.5, yaw));
      drive.setMaxAccelerationScale(0.25);
      for (int i = 0; i < 10; i++) {
        drive.runFieldRelative(new ChassisSpeeds(2.0, 2.0, 0.0), true, 0.05);
        ChassisSpeeds fieldCmd =
            ChassisSpeeds.fromRobotRelativeSpeeds(drive.getLastCommandedSpeeds(), yaw);
        assertTrue(
            fieldCmd.vxMetersPerSecond <= 1e-6,
            "Rotated runFieldRelative must not leak outward +X velocity under slew (tick="
                + i
                + ", vx="
                + fieldCmd.vxMetersPerSecond
                + ")");
      }
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(drive);
    }

    // HALF_FIELD_BLUE boundary under brownout slew
    FieldFrame halfBlue =
        new FieldFrame(
            CoordinateSystem.WALL_BLUE_2026,
            FieldProfile.HALF_FIELD_BLUE,
            FieldPositions.FIELD_LENGTH_METERS,
            FieldPositions.FIELD_WIDTH_METERS,
            -2.5,
            2.5,
            -1.5,
            1.5);
    Drive halfDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            new java.util.concurrent.locks.ReentrantLock(),
            halfBlue,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    try {
      double safeMaxX = halfBlue.halfFieldLengthMeters() - VirtualGeofence.TOTAL_CLEARANCE_METERS;
      halfDrive.setPose(new Pose2d(safeMaxX - 1.0, 4.0, Rotation2d.kZero));
      halfDrive.setMaxAccelerationScale(1.0);
      halfDrive.runVelocity(new ChassisSpeeds(2.0, 2.0, 0.0));
      halfDrive.setPose(new Pose2d(safeMaxX + 0.05, 4.0, Rotation2d.kZero));
      halfDrive.setMaxAccelerationScale(0.25);
      halfDrive.runVelocity(new ChassisSpeeds(2.0, 2.0, 0.0));
      assertTrue(
          halfDrive.getLastCommandedSpeeds().vxMetersPerSecond <= 1e-6,
          "HALF_FIELD_BLUE must clamp outward +X velocity after brownout slew (got vx="
              + halfDrive.getLastCommandedSpeeds().vxMetersPerSecond
              + ")");
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(halfDrive);
    }
  }

  @Test
  public void testChassis3BringupAutosRunRelativeReturnToOriginRespectCapsAndBlockOnFms() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    try {
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();

      RobotContainer chassis3 =
          new RobotContainer(RobotIdentity.CHASSIS_3, Paths.get("src/main/deploy/configs"), true);
      try {
        Drive drive = chassis3.getDrive();
        assertEquals(0, chassis3.getCameraCount());
        assertEquals(
            1.5,
            StudentAutoRoutines.BRINGUP_MAX_LINEAR_SPEED_MPS,
            1e-9,
            "Bring-up linear speed cap constant must stay pinned at 1.5 m/s");
        assertEquals(
            2.5,
            StudentAutoRoutines.BRINGUP_MAX_ANGULAR_SPEED_RAD_PER_SEC,
            1e-9,
            "Bring-up angular speed cap constant must stay pinned at 2.5 rad/s");
        assertEquals(
            "Do Nothing (Safe Default)",
            chassis3.getAutonomousCommand().getName(),
            "Safe default auto must remain the default selection on CHASSIS_3");

        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues();
        edu.wpi.first.networktables.NetworkTableInstance.getDefault().flushLocal();
        var nt = edu.wpi.first.networktables.NetworkTableInstance.getDefault();
        try (var optionsSub =
                nt.getStringArrayTopic("/SmartDashboard/Auto/Chooser/options")
                    .subscribe(new String[0]);
            var defaultSub =
                nt.getStringTopic("/SmartDashboard/Auto/Chooser/default").subscribe("");
            var activeSub =
                nt.getStringTopic("/SmartDashboard/Auto/Chooser/active").subscribe("")) {
          assertEquals(
              "Do Nothing (Safe Default)",
              defaultSub.get(),
              "Published Auto/Chooser default must stay Do Nothing (Safe Default)");
          assertEquals(
              "Do Nothing (Safe Default)",
              activeSub.get(),
              "Published Auto/Chooser active selection must default to Do Nothing (Safe Default)");
          List<String> options = List.of(optionsSub.get());
          assertTrue(
              options.contains(StudentAutoRoutines.BRINGUP_FORWARD_RETURN_AUTO_NAME),
              "Missing forward/return bring-up auto on CHASSIS_3: " + options);
          assertTrue(
              options.contains(StudentAutoRoutines.BRINGUP_BOX_AUTO_NAME),
              "Missing 1.5m box bring-up auto on CHASSIS_3: " + options);
          assertTrue(
              options.contains(StudentAutoRoutines.BRINGUP_STRAFE_SPIN_AUTO_NAME),
              "Missing strafe/spin bring-up auto on CHASSIS_3: " + options);
        }

        // Start from a non-zero rotated pose on STABLE (4.5 m/s) to prove relative motion & cap.
        Pose2d startPose = new Pose2d(3.2, 2.4, Rotation2d.fromDegrees(37.0));
        Map<String, Command> bringupAutos = StudentAutoRoutines.createChassisBringupAutos(drive);
        assertEquals(3, bringupAutos.size());

        for (var entry : bringupAutos.entrySet()) {
          String name = entry.getKey();
          Command cmd = entry.getValue();
          drive.setPose(startPose);
          cmd.initialize();

          double maxExcursionM = 0.0;
          double maxCmdLinearMps = 0.0;
          double maxCmdOmegaRadPerSec = 0.0;
          double cumulativeYawRad = 0.0;
          Rotation2d prevYaw = startPose.getRotation();
          int loops = 0;

          for (; loops < 750 && !cmd.isFinished(); loops++) {
            cmd.execute();
            ChassisSpeeds commanded = drive.getLastCommandedSpeeds();
            maxCmdLinearMps =
                Math.max(
                    maxCmdLinearMps,
                    Math.hypot(commanded.vxMetersPerSecond, commanded.vyMetersPerSecond));
            maxCmdOmegaRadPerSec =
                Math.max(maxCmdOmegaRadPerSec, Math.abs(commanded.omegaRadiansPerSecond));
            drive.periodic();

            Pose2d pose = drive.getPose();
            maxExcursionM =
                Math.max(
                    maxExcursionM, pose.getTranslation().getDistance(startPose.getTranslation()));
            cumulativeYawRad += pose.getRotation().minus(prevYaw).getRadians();
            prevYaw = pose.getRotation();
          }
          boolean finished = cmd.isFinished();
          cmd.end(!finished);

          assertTrue(
              finished,
              name + " must finish within 15s Autonomous window (ran " + loops + " loops)");
          assertTrue(
              maxExcursionM >= 1.40,
              name + " must physically move >= 1.40 m (got " + maxExcursionM + " m)");
          assertTrue(
              maxCmdLinearMps <= 1.5 + 1e-3,
              name + " exceeded literal 1.5 m/s bring-up linear cap (got " + maxCmdLinearMps + ")");
          assertTrue(
              maxCmdOmegaRadPerSec <= 2.5 + 1e-3,
              name
                  + " exceeded literal 2.5 rad/s bring-up angular cap (got "
                  + maxCmdOmegaRadPerSec
                  + ")");

          Pose2d endPose = drive.getPose();
          double returnErrM = endPose.getTranslation().getDistance(startPose.getTranslation());
          double returnHeadingDeg =
              Math.abs(endPose.getRotation().minus(startPose.getRotation()).getDegrees());
          assertTrue(
              returnErrM <= 0.05,
              name + " must return within 5 cm of start pose (got " + returnErrM + " m)");
          assertTrue(
              returnHeadingDeg <= 3.0,
              name + " must return within 3 deg of start heading (got " + returnHeadingDeg + ")");

          if (StudentAutoRoutines.BRINGUP_STRAFE_SPIN_AUTO_NAME.equals(name)
              || StudentAutoRoutines.BRINGUP_BOX_AUTO_NAME.equals(name)) {
            assertEquals(
                360.0,
                Math.toDegrees(cumulativeYawRad),
                12.0,
                name + " must complete a full +360 deg CCW rotation");
          }
          ChassisSpeeds stopped = drive.getLastCommandedSpeeds();
          assertEquals(0.0, Math.hypot(stopped.vxMetersPerSecond, stopped.vyMetersPerSecond), 1e-6);
          assertEquals(0.0, stopped.omegaRadiansPerSecond, 1e-6);
        }

        // FMS safety lockout: ALL THREE bring-up autos must refuse to move when FMS is attached.
        DriverStationSim.setFmsAttached(true);
        DriverStationSim.notifyNewData();
        for (var fmsEntry : StudentAutoRoutines.createChassisBringupAutos(drive).entrySet()) {
          String name = fmsEntry.getKey();
          Command fmsBlocked = fmsEntry.getValue();
          drive.setPose(startPose);
          fmsBlocked.initialize();
          double fmsMaxLin = 0.0;
          double fmsMaxOmega = 0.0;
          for (int i = 0; i < 40 && !fmsBlocked.isFinished(); i++) {
            fmsBlocked.execute();
            ChassisSpeeds cmdSpeeds = drive.getLastCommandedSpeeds();
            fmsMaxLin =
                Math.max(
                    fmsMaxLin,
                    Math.hypot(cmdSpeeds.vxMetersPerSecond, cmdSpeeds.vyMetersPerSecond));
            fmsMaxOmega = Math.max(fmsMaxOmega, Math.abs(cmdSpeeds.omegaRadiansPerSecond));
            drive.periodic();
          }
          fmsBlocked.end(!fmsBlocked.isFinished());
          assertEquals(0.0, fmsMaxLin, 1e-6, name + " must command 0 m/s when FMS is attached");
          assertEquals(0.0, fmsMaxOmega, 1e-6, name + " must command 0 rad/s when FMS is attached");
          assertEquals(
              0.0,
              drive.getPose().getTranslation().getDistance(startPose.getTranslation()),
              1e-4,
              name + " must not translate when FMS is attached");
          assertEquals(
              0.0,
              Math.abs(drive.getPose().getRotation().minus(startPose.getRotation()).getRadians()),
              1e-4,
              name + " must not rotate when FMS is attached");
        }
      } finally {
        chassis3.close();
      }

      // Frozen-yaw (on-blocks) case: large un-closing heading error exercises DriveToPose's
      // explicit 2.5 rad/s angular output clamp and confirms Box times out and stops cleanly.
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();
      FluxFig c3Fig = new FluxFig(Paths.get("src/main/deploy/configs"));
      SwerveConfig c3Cfg = SwerveConfig.fromFluxFig(c3Fig, "CHASSIS_3");
      FieldFrame fullField =
          new FieldFrame(
              CoordinateSystem.WALL_BLUE_2026,
              FieldProfile.FULL_FIELD,
              FieldPositions.FIELD_LENGTH_METERS,
              FieldPositions.FIELD_WIDTH_METERS,
              0.0,
              9.144,
              0.0,
              9.144);
      GyroIO frozenGyro =
          new GyroIO() {
            @Override
            public void updateInputs(GyroIOInputs inputs) {
              inputs.connected = true;
              inputs.yawPosition = Rotation2d.kZero;
              inputs.yawVelocityRadPerSec = 0.0;
              inputs.odometryYawTimestamps =
                  new double[] {edu.wpi.first.wpilibj.Timer.getFPGATimestamp()};
              inputs.odometryYawPositions = new Rotation2d[] {Rotation2d.kZero};
            }
          };
      Drive frozenDrive =
          new Drive(
              c3Cfg,
              frozenGyro,
              new java.util.concurrent.locks.ReentrantLock(),
              fullField,
              new ModuleIOSim(c3Cfg),
              new ModuleIOSim(c3Cfg),
              new ModuleIOSim(c3Cfg),
              new ModuleIOSim(c3Cfg));
      try {
        frozenDrive.setPose(new Pose2d(3.0, 3.0, Rotation2d.kZero));
        Command fwd = StudentAutoRoutines.createBringupForwardReturnAuto(frozenDrive);
        fwd.initialize();
        int fwdLoops = 0;
        for (; fwdLoops < 750 && !fwd.isFinished(); fwdLoops++) {
          fwd.execute();
          frozenDrive.periodic();
        }
        assertTrue(fwd.isFinished(), "Forward & Return must finish cleanly with frozen yaw");
        fwd.end(false);

        frozenDrive.setPose(new Pose2d(3.0, 3.0, Rotation2d.kZero));
        Command box = StudentAutoRoutines.createBringupBoxAuto(frozenDrive);
        box.initialize();
        double frozenMaxOmega = 0.0;
        double frozenMaxLin = 0.0;
        int boxLoops = 0;
        for (; boxLoops < 1_300 && !box.isFinished(); boxLoops++) {
          box.execute();
          ChassisSpeeds cs = frozenDrive.getLastCommandedSpeeds();
          frozenMaxLin =
              Math.max(frozenMaxLin, Math.hypot(cs.vxMetersPerSecond, cs.vyMetersPerSecond));
          frozenMaxOmega = Math.max(frozenMaxOmega, Math.abs(cs.omegaRadiansPerSecond));
          frozenDrive.periodic();
        }
        boolean boxFinished = box.isFinished();
        box.end(!boxFinished);
        assertTrue(
            boxFinished && boxLoops > 750,
            "Box auto with frozen yaw must end via per-leg timeouts past 15 s (loops="
                + boxLoops
                + ")");
        assertTrue(
            frozenMaxOmega >= 2.4 && frozenMaxOmega <= 2.5 + 1e-3,
            "Frozen-yaw Box auto must saturate and clamp omega at 2.5 rad/s (got "
                + frozenMaxOmega
                + ")");
        assertTrue(
            frozenMaxLin <= 1.5 + 1e-3,
            "Frozen-yaw Box auto must clamp linear speed at 1.5 m/s (got " + frozenMaxLin + ")");
        assertEquals(0.0, frozenDrive.getLastCommandedSpeeds().omegaRadiansPerSecond, 1e-6);
      } finally {
        CommandScheduler.getInstance().unregisterSubsystem(frozenDrive);
      }
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  public void testBringupAutosStopOnMidRunFmsAttachAndNeverResume() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    java.util.function.Supplier<FieldFrame> fullField =
        () ->
            FieldFrame.fromFluxFig(FluxFig.load(Paths.get("src/main/deploy/configs"), "CHASSIS_3"));
    Drive drive =
        new Drive(
            cfg,
            new GyroIO() {
              @Override
              public void updateInputs(GyroIOInputs inputs) {
                inputs.connected = true;
                inputs.yawPosition = Rotation2d.kZero;
                inputs.yawVelocityRadPerSec = 0.0;
                inputs.odometryYawTimestamps =
                    new double[] {edu.wpi.first.wpilibj.Timer.getFPGATimestamp()};
                inputs.odometryYawPositions = new Rotation2d[] {Rotation2d.kZero};
              }
            },
            new java.util.concurrent.locks.ReentrantLock(),
            fullField,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    try {
      List<java.util.function.Supplier<Command>> factories =
          List.of(
              () -> StudentAutoRoutines.createBringupForwardReturnAuto(drive),
              () -> StudentAutoRoutines.createBringupBoxAuto(drive),
              () -> StudentAutoRoutines.createBringupStrafeSpinAuto(drive));
      for (java.util.function.Supplier<Command> factory : factories) {
        CommandScheduler.getInstance().cancelAll();
        drive.setPose(new Pose2d(3.0, 3.0, Rotation2d.kZero));
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        Command cmd = factory.get();
        CommandScheduler.getInstance().schedule(cmd);
        int nonzeroBefore = 0;
        for (int i = 0; i < 20; i++) {
          CommandScheduler.getInstance().run();
          ChassisSpeeds cs = drive.getLastCommandedSpeeds();
          if (Math.hypot(cs.vxMetersPerSecond, cs.vyMetersPerSecond) > 1e-6
              || Math.abs(cs.omegaRadiansPerSecond) > 1e-6) {
            nonzeroBefore++;
          }
        }
        assertTrue(nonzeroBefore > 0, cmd.getName() + " must move before FMS attaches");

        DriverStationSim.setFmsAttached(true);
        DriverStationSim.notifyNewData();
        int nonzeroDuringFms = 0;
        for (int i = 0; i < 30; i++) {
          CommandScheduler.getInstance().run();
          ChassisSpeeds cs = drive.getLastCommandedSpeeds();
          if (Math.hypot(cs.vxMetersPerSecond, cs.vyMetersPerSecond) > 1e-6
              || Math.abs(cs.omegaRadiansPerSecond) > 1e-6) {
            nonzeroDuringFms++;
          }
        }
        assertEquals(0, nonzeroDuringFms, cmd.getName() + " must emit 0 motion once FMS attaches");
        assertFalse(
            CommandScheduler.getInstance().isScheduled(cmd),
            cmd.getName() + " must deschedule on FMS attach");

        DriverStationSim.setFmsAttached(false);
        DriverStationSim.notifyNewData();
        int nonzeroAfterDisconnect = 0;
        for (int i = 0; i < 10; i++) {
          CommandScheduler.getInstance().run();
          ChassisSpeeds cs = drive.getLastCommandedSpeeds();
          if (Math.hypot(cs.vxMetersPerSecond, cs.vyMetersPerSecond) > 1e-6
              || Math.abs(cs.omegaRadiansPerSecond) > 1e-6) {
            nonzeroAfterDisconnect++;
          }
        }
        assertEquals(
            0, nonzeroAfterDisconnect, cmd.getName() + " must never resume after FMS disconnect");
      }
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().unregisterSubsystem(drive);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  public void testAutoCancelsBeyondMaxPositionError() throws Exception {
    SafeAutoBuilder.clearLastDiagnostic();
    List<Pose2d> path =
        List.of(new Pose2d(2.0, 2.0, Rotation2d.kZero), new Pose2d(6.0, 2.0, Rotation2d.kZero));
    SafeAutoBuilder.Limits tightLimits =
        new SafeAutoBuilder.Limits(4.8, 0.01, 0.50, 0.25, 0.25, 10.0, 0.5, 5);
    Pose2d[] livePose = {new Pose2d(2.0, 2.0, Rotation2d.kZero)};
    int[] innerCalls = {0};
    int[] stopCalls = {0};
    FieldFrame fullField =
        FieldFrame.fromFluxFig(FluxFig.load(Paths.get("src/main/deploy/configs"), "CHASSIS_3"));

    Command wrapped =
        SafeAutoBuilder.wrap(
            Commands.run(() -> innerCalls[0]++),
            () -> path,
            1.5,
            () -> livePose[0],
            () -> new ChassisSpeeds(0.0, 0.0, 0.0),
            () -> stopCalls[0]++,
            tightLimits,
            () -> 0.020,
            () -> fullField,
            () -> false,
            () -> "");

    wrapped.initialize();
    assertFalse(wrapped.isFinished(), "Valid start must not cancel during initialize");

    // Midpoint between sparse waypoints lies on the polyline segment and must not false-cancel.
    livePose[0] = new Pose2d(4.0, 2.005, Rotation2d.kZero);
    wrapped.execute();
    assertFalse(wrapped.isFinished(), "Pose 5 mm off segment midpoint must stay running");
    assertEquals(1, innerCalls[0], "Inner command runs while within maxPositionErrorM");
    assertEquals(0, stopCalls[0], "No stop call while within maxPositionErrorM");

    // Pushing 5.5 m off path must cancel before emitting another inner execute cycle.
    livePose[0] = new Pose2d(4.0, 7.5, Rotation2d.kZero);
    wrapped.execute();
    assertTrue(wrapped.isFinished(), "LC-26: pose 5.5 m off path must cancel wrapped auto");
    assertEquals(1, innerCalls[0], "LC-26: inner command must not execute on cancelled tick");
    assertTrue(stopCalls[0] >= 1, "LC-26: stopAction must run on position-error cancel");
    assertTrue(
        SafeAutoBuilder.getLastStatus().startsWith("CANCELLED: Position error"),
        "Unexpected Auto/Status: " + SafeAutoBuilder.getLastStatus());
    assertTrue(
        SafeAutoBuilder.getLastCancelReason().contains("Position error"),
        "Unexpected Auto/CancelReason: " + SafeAutoBuilder.getLastCancelReason());
    wrapped.end(false);
  }
}
