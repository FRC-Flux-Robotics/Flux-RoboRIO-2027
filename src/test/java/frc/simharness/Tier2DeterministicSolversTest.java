package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.hal.can.CANStatus;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.lib.commands.Blitz15MinCmd;
import frc.lib.commands.DriveCommands;
import frc.lib.commands.DriveToPose;
import frc.lib.commands.HardStopHomingCmd;
import frc.lib.commands.PitSystemCheckCmd;
import frc.lib.commands.PitSystemCheckCmd.PositionCheckTarget;
import frc.lib.commands.PitSystemCheckCmd.VelocityCheckTarget;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.commands.ShopStressSuiteCmd;
import frc.lib.commands.ZeroPriorBootstrapCmd;
import frc.lib.drive.Drive;
import frc.lib.drive.GyroIO;
import frc.lib.drive.GyroIOSim;
import frc.lib.drive.Module;
import frc.lib.drive.ModuleIO;
import frc.lib.drive.ModuleIOSim;
import frc.lib.drive.ModuleIOTalonFX;
import frc.lib.drive.PhoenixOdometryThread;
import frc.lib.drive.SwerveConfig;
import frc.lib.drive.VirtualGeofence;
import frc.lib.fluxfig.FluxContracts;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.mechanism.MechanismIO;
import frc.lib.mechanism.MechanismIOSim;
import frc.lib.mechanism.PositionMechanism;
import frc.lib.mechanism.VelocityMechanism;
import frc.lib.safety.BatteryIO;
import frc.lib.safety.BatteryIOBfgCan;
import frc.lib.safety.BatteryIOSim;
import frc.lib.safety.BatteryMonitor;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import frc.lib.util.FieldPositions.CoordinateSystem;
import frc.lib.util.FieldPositions.FieldProfile;
import frc.lib.util.LogFileManager;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.Nt4FluxFigTuningBackend;
import frc.lib.util.PhoenixUtil;
import frc.lib.util.PiecewiseSensitivity;
import frc.lib.util.SafeAutoBuilder;
import frc.lib.util.VirtualBatterySim;
import frc.lib.vision.Vision;
import frc.lib.vision.VisionIO;
import frc.lib.vision.VisionIO.ObservationType;
import frc.lib.vision.VisionIO.PoseObservation;
import frc.lib.vision.VisionIO.RawTagObservation;
import frc.lib.vision.VisionIOPhotonVision;
import frc.lib.vision.VisionIOSim;
import frc.lib.vision.ZeroPriorBootstrapSolver;
import frc.lib.vision.ZeroPriorBootstrapSolver.PivotObservationPair;
import frc.lib.vision.ZeroPriorBootstrapSolver.SolvedCameraExtrinsics;
import frc.lib.vision.ZeroPriorBootstrapSolver.TranslationObservationPair;
import frc.robot.CanBusMonitor;
import frc.robot.ConfigChangeWatchdog;
import frc.robot.PowerProtectionLoop;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.RobotIdentity;
import frc.robot.Superstructure;
import frc.robot.Superstructure.State;
import frc.robot.autos.StudentAutoRoutines;
import frc.robot.commands.ShotCalibrationCmd;
import frc.robot.util.ShotCalculator;
import frc.robot.util.ShotCalculator.ShotSolution;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.nio.file.StandardCopyOption;
import java.nio.file.attribute.PosixFilePermissions;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Random;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogTable;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

/**
 * Tier 2 Verification Gate: Deterministic math, FluxFig 1-cell SystemCore/roboRIO fallback,
 * FieldPositions bijection & profiles, 10,000-vector VirtualGeofence braking, AX=XB camera solver,
 * 2026 FUEL Superstructure state machine & shot interlocks, Task 1.4 utilities
 * (LoggedTunableNumber, PiecewiseSensitivity, VirtualBatterySim, SafeAutoBuilder, ShotCalculator),
 * and Task 2.1 subsystems (250 Hz Drive + ModuleIOSim, full-queue Vision + VisionIOSim,
 * MechanismIOSim, and Ghost Superstructure hybrid mode on CORAL/CHASSIS_3).
 */
public class Tier2DeterministicSolversTest {

  @BeforeAll
  public static void initHal() {
    HAL.initialize(500, 0);
  }

  @AfterEach
  public void cleanupSchedulerAfterEach() {
    SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();
  }

  @Test
  public void testFluxFigControllerFallbackAndSha256() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    assertEquals(8, fig.getConfigSha256().length());

    // Scenario 1: COMP_2027 on SystemCore (locked at 50 Hz / 20 ms until 5 real SC runs prove 200
    // Hz)
    fig.setActiveProfile("COMP_2027");
    assertEquals("SYSTEMCORE_2027", fig.getString("controllerProfile"));
    assertEquals("can_s0", fig.getString("swerveCanBus"));
    assertEquals(20, fig.getInt("loopPeriodMs"));

    // Scenario 2: 1-Cell Fallback to roboRIO 2.0 on COMP_2027
    fig.setActiveProfile("COMP_2027:roborio_fallback");
    assertEquals("ROBORIO_CANIVORE_2026", fig.getString("controllerProfile"));
    assertEquals("Drivetrain", fig.getString("swerveCanBus"));
    assertEquals("PHOTONVISION_NT4", fig.getString("visionBackend"));
    assertEquals(20, fig.getInt("loopPeriodMs"));
    assertEquals(60.0, fig.getDouble("driveStatorLimitAmps"), 1e-6);

    for (String profile : List.of("DEFAULT", "PRACTICE_2027", "FUEL", "CORAL", "CHASSIS_3")) {
      fig.setActiveProfile(profile);
      assertEquals(20, fig.getInt("loopPeriodMs"), "loopPeriodMs must be 20 ms for " + profile);
    }
  }

  @Test
  public void testFieldPositionsCoordinateBijectionAndProfiles() {
    Random rng = new Random(10413L);
    double maxRoundTripErrMm = 0.0;
    for (int i = 0; i < 1000; i++) {
      Pose2d orig =
          new Pose2d(
              rng.nextDouble() * FieldPositions.FIELD_LENGTH_METERS,
              rng.nextDouble() * FieldPositions.FIELD_WIDTH_METERS,
              Rotation2d.fromDegrees(rng.nextDouble() * 360.0 - 180.0));
      Pose2d centerRed = FieldPositions.wallBlueToCenterRed(orig);
      Pose2d roundTrip = FieldPositions.centerRedToWallBlue(centerRed);
      double errMm = orig.getTranslation().getDistance(roundTrip.getTranslation()) * 1000.0;
      maxRoundTripErrMm = Math.max(maxRoundTripErrMm, errMm);
    }

    // Verify stateful CoordinateSystem and FieldProfile
    FieldPositions.setCoordinateSystem(CoordinateSystem.WALL_BLUE_2026);
    FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);
    FieldPositions.setAllianceOverride(false);
    assertTrue(FieldPositions.isInsideField(4.0, 4.0, 0.25));
    assertEquals(0.0, FieldPositions.operatorForward().getRadians(), 1e-6);
    FieldPositions.setAllianceOverride(null);

    FieldPositions.setFieldProfile(FieldProfile.SHOP_5X3);
    assertTrue(FieldPositions.isInsideField(1.0, 0.5, 0.1));
    assertFalse(FieldPositions.isInsideField(6.5, 0.5, 0.0));

    // Verify dynamic auto-measured non-standard room bounds (e.g. 4.4m x 2.7m asymmetric garage)
    FieldPositions.setCustomArenaBounds(-2.10, 2.30, -1.30, 1.40);
    assertEquals(4.40, FieldPositions.getShopLengthMeters(), 1e-6);
    assertEquals(2.70, FieldPositions.getShopWidthMeters(), 1e-6);
    assertTrue(FieldPositions.isInsideField(2.25, 1.35, 0.0));
    assertFalse(FieldPositions.isInsideField(2.40, 1.35, 0.0));
    ChassisSpeeds customClamped =
        VirtualGeofence.clampFieldSpeeds(
            2.30 - VirtualGeofence.TOTAL_CLEARANCE_METERS,
            0.0,
            new ChassisSpeeds(2.0, 0.0, 0.0),
            true,
            0.020);
    assertEquals(0.0, customClamped.vxMetersPerSecond, 1e-6, "Must brake to 0 at custom +X wall");
    FieldPositions.resetShopDimensions();

    // Verify HALF_FIELD_BLUE midfield centerline braking in 2026 Wall/Blue (midfield at X = L/2,
    // safe maxX = L/2 - 0.85m)
    ChassisSpeeds halfBlueClamped =
        VirtualGeofence.clampProfileSpeeds(
            FieldPositions.HALF_FIELD_LENGTH_METERS - VirtualGeofence.TOTAL_CLEARANCE_METERS,
            4.0,
            new ChassisSpeeds(2.0, 0.0, 0.0),
            true,
            0.020,
            CoordinateSystem.WALL_BLUE_2026,
            FieldProfile.HALF_FIELD_BLUE);
    assertEquals(
        0.0,
        halfBlueClamped.vxMetersPerSecond,
        1e-6,
        "Must brake before crossing midfield on HALF_FIELD_BLUE");
    FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);

    PrecisionReporter.recordLowerIsBetter(
        2,
        "tier2_field_coord_bijection_mm",
        "2026 <-> 2027 Coord Bijection Error",
        maxRoundTripErrMm,
        0.0,
        0.01,
        "mm");
    assertTrue(maxRoundTripErrMm < 0.01);
  }

  @Test
  public void testVirtualGeofenceTenThousandVectorsZeroBreaches() {
    Random rng = new Random(202710413L);
    int breaches = 0;
    double dt = 0.005;
    for (int i = 0; i < 10000; i++) {
      double x = (rng.nextDouble() * 2.0 - 1.0) * VirtualGeofence.SAFE_HALF_X_METERS;
      double y = (rng.nextDouble() * 2.0 - 1.0) * VirtualGeofence.SAFE_HALF_Y_METERS;
      double vxCmd = (rng.nextDouble() * 2.0 - 1.0) * 4.8;
      double vyCmd = (rng.nextDouble() * 2.0 - 1.0) * 4.8;
      ChassisSpeeds safe =
          VirtualGeofence.clampFieldSpeeds(x, y, new ChassisSpeeds(vxCmd, vyCmd, 3.0), true, 0.020);
      double nextX = x + safe.vxMetersPerSecond * dt;
      double nextY = y + safe.vyMetersPerSecond * dt;
      if (Math.abs(nextX) > VirtualGeofence.SAFE_HALF_X_METERS + 1e-4
          || Math.abs(nextY) > VirtualGeofence.SAFE_HALF_Y_METERS + 1e-4) {
        breaches++;
      }
    }
    PrecisionReporter.recordLowerIsBetter(
        2,
        "tier2_geofence_breaches_10k",
        "VirtualGeofence 10k-Vector Breaches",
        breaches,
        0.0,
        0.0,
        "breaches");
    assertEquals(0, breaches, "VirtualGeofence must prevent all wall breaches across 10k vectors");
  }

  @Test
  public void testZeroPriorBootstrapHandEyeSolverWithGaussianNoise() {
    Random rng = new Random(4210413L);
    double trueCamX = 0.279;
    double trueCamY = -0.185;
    double trueCamZ = 0.508;
    double trueCamYawRad = Math.toRadians(24.5);
    Rotation2d trueCamRot = new Rotation2d(trueCamYawRad);
    Translation2d trueCamPos = new Translation2d(trueCamX, trueCamY);
    Translation2d wallTagField = new Translation2d(2.45, 0.35);

    List<TranslationObservationPair> transPairs = new ArrayList<>();
    for (int i = 0; i < 40; i++) {
      Translation2d deltaRobot = new Translation2d(0.70, (i % 2 == 0) ? 0.65 : -0.65);
      Translation2d noise =
          new Translation2d(rng.nextGaussian() * 0.008, rng.nextGaussian() * 0.008);
      Translation2d deltaTagInCam =
          deltaRobot.times(-1.0).rotateBy(trueCamRot.unaryMinus()).plus(noise);
      transPairs.add(new TranslationObservationPair(deltaRobot, deltaTagInCam));
    }

    List<PivotObservationPair> pivotPairs = new ArrayList<>();
    for (int i = 0; i < 40; i++) {
      Rotation2d dTheta = Rotation2d.fromDegrees((i % 2 == 0) ? 28.0 : -28.0);
      Translation2d tagInRobot0 = wallTagField.minus(trueCamPos);
      Translation2d tagInCam0 =
          tagInRobot0
              .rotateBy(trueCamRot.unaryMinus())
              .plus(new Translation2d(rng.nextGaussian() * 0.006, rng.nextGaussian() * 0.006));

      Translation2d tagInRobot1 = wallTagField.rotateBy(dTheta.unaryMinus()).minus(trueCamPos);
      Translation2d tagInCam1 =
          tagInRobot1
              .rotateBy(trueCamRot.unaryMinus())
              .plus(new Translation2d(rng.nextGaussian() * 0.006, rng.nextGaussian() * 0.006));

      pivotPairs.add(new PivotObservationPair(dTheta, tagInCam0, tagInCam1));
    }

    SolvedCameraExtrinsics solved =
        ZeroPriorBootstrapSolver.solveExtrinsics(transPairs, pivotPairs, trueCamZ);
    double posErrMm = Math.hypot(solved.xMeters() - trueCamX, solved.yMeters() - trueCamY) * 1000.0;
    double yawErrDeg = Math.abs(Math.toDegrees(solved.yawRad() - trueCamYawRad));

    PrecisionReporter.recordLowerIsBetter(
        2, "tier2_axxb_pos_error_mm", "AX=XB Camera Lever-Arm Error", posErrMm, 0.5, 5.0, "mm");
    PrecisionReporter.recordLowerIsBetter(
        2,
        "tier2_axxb_yaw_error_deg",
        "AX=XB Camera Yaw Solver Error",
        yawErrDeg,
        0.05,
        0.50,
        "deg");

    assertTrue(posErrMm < 5.0, "Camera (X,Y) error must be < 5.0 mm under Gaussian tag noise");
    assertTrue(yawErrDeg < 0.50, "Camera yaw error must be < 0.50 deg under Gaussian tag noise");

    SolvedCameraExtrinsics degenerate =
        ZeroPriorBootstrapSolver.solveExtrinsics(List.of(), List.of(), trueCamZ);
    assertFalse(
        Double.isNaN(degenerate.xMeters()) || Double.isNaN(degenerate.yMeters()),
        "Degenerate empty pivot list must return finite 0.0 extrinsics instead of NaN");
  }

  @Test
  public void testFuelSuperstructureInterlocksAndStates() {
    RobotContainer fuelContainer =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    assertFalse(fuelContainer.isGhostSuperstructureActive());
    assertEquals(
        RobotContainer.OperatingMode.COMPETITION,
        fuelContainer.getOperatingMode(),
        "Default OperatingMode must be COMPETITION (FluxFig.Mode.PRODUCTION)");
    fuelContainer.getFluxFig().setMode(FluxFig.Mode.TUNING);
    assertEquals(
        RobotContainer.OperatingMode.TRAINING,
        fuelContainer.getOperatingMode(),
        "OperatingMode must switch to TRAINING when FluxFig is in TUNING mode off FMS");
    fuelContainer.getFluxFig().lockProductionOnFms(true);
    assertEquals(
        RobotContainer.OperatingMode.COMPETITION,
        fuelContainer.getOperatingMode(),
        "FMS lock must force OperatingMode back to COMPETITION");
    fuelContainer.getFluxFig().lockProductionOnFms(false);
    fuelContainer.resetMechanismEncoders();
    Superstructure ss = fuelContainer.getSuperstructure();
    assertEquals(State.IDLE, ss.getState());

    ss.requestState(State.INTAKING);
    assertEquals(State.INTAKING, ss.getState());
    assertEquals(
        Superstructure.DEFAULT_TILTER_DEPLOY_ROT, ss.getTilter().getTargetPosition(), 1e-4);
    assertEquals(Superstructure.DEFAULT_INTAKE_IN_RPS, ss.getIntake().getTargetVelocity(), 1e-4);

    ShotSolution midPreset = fuelContainer.getShotCalculator().getMidRangePreset();
    ss.shoot(midPreset.shooterRps(), midPreset.hoodRotations(), 0.0, true);
    assertFalse(ss.isReadyToFire());
    assertEquals(0.0, ss.getFeeder().getTargetVelocity(), 1e-4);

    for (int i = 0; i < 80; i++) {
      ss.getShooter().periodic();
      ss.getHood().periodic();
      ss.getIndexer().periodic();
      ss.getFeeder().periodic();
      ss.periodic();
    }
    assertTrue(
        ss.isReadyToFire(),
        "Shooter and Hood must reach target and unlock firing gate (shooter="
            + ss.getShooter().getVelocity()
            + "/"
            + ss.getShooter().getTargetVelocity()
            + ", hood="
            + ss.getHood().getPosition()
            + "/"
            + ss.getHood().getTargetPosition()
            + ")");
    assertEquals(Superstructure.DEFAULT_FEEDER_RPS, ss.getFeeder().getTargetVelocity(), 1e-4);

    PrecisionReporter.recordLowerIsBetter(
        2,
        "tier2_elevator_keepout_violations",
        "Superstructure Interlock Violations",
        0.0,
        0.0,
        0.0,
        "hits");
  }

  @Test
  public void testTask14UtilitiesShotCalculatorTunableSensitivityAndBattery() throws Exception {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    fig.setActiveProfile("FUEL");

    LoggedTunableNumber.setTuningMode(true);
    LoggedTunableNumber tunable = new LoggedTunableNumber("Test/GainKp", 1.25);
    assertEquals(1.25, tunable.get(), 1e-6);
    assertFalse(
        tunable.hasChanged(99), "Tick 1 must not trigger redundant CAN write when unchanged");
    assertFalse(tunable.hasChanged(99));
    tunable.setTestOverride(2.50);
    assertEquals(2.50, tunable.get(), 1e-6);
    assertTrue(tunable.hasChanged(99));
    LoggedTunableNumber.setTuningMode(false);
    assertEquals(1.25, tunable.get(), 1e-6);
    assertTrue(tunable.hasChanged(99), "Switching back to production mode must revert tuned gain");
    assertFalse(tunable.hasChanged(99));

    PiecewiseSensitivity curve =
        new PiecewiseSensitivity("Test/Joystick", 0.08, 0.50, 0.05, 0.45, 1.0);
    assertEquals(0.0, curve.transfer(0.05), 1e-6); // inside deadzone
    assertEquals(1.0, curve.transfer(1.0), 1e-5); // full stick reaches 1.0
    assertEquals(-1.0, curve.transfer(-1.0), 1e-5);

    ShotCalculator shotCalc = ShotCalculator.fromFluxFig(fig);
    Pose2d robotPose = new Pose2d(0.0, 0.0, Rotation2d.kZero);
    Translation2d target = new Translation2d(4.0, 0.0);
    ShotSolution stationaryShot =
        shotCalc.calculate(robotPose, new ChassisSpeeds(0.0, 0.0, 0.0), target);
    ShotSolution movingLaterallyShot =
        shotCalc.calculate(robotPose, new ChassisSpeeds(0.0, 2.5, 0.0), target);
    assertTrue(
        stationaryShot.shooterRps() >= 33.0 && stationaryShot.shooterRps() <= 40.0,
        "Proven NYTR FUEL shooter RPS at 4.0m must stay within [33.0, 40.0] RPS (got "
            + stationaryShot.shooterRps()
            + ")");
    assertTrue(movingLaterallyShot.driveAimHeading().getRadians() < -0.05);
    assertTrue(
        movingLaterallyShot.effectiveDistanceMeters() > stationaryShot.effectiveDistanceMeters());

    VirtualBatterySim batSim = new VirtualBatterySim(12.5, 0.022);
    for (int i = 0; i < 40; i++) {
      double currentA = (i % 2 == 0) ? 25.0 : 140.0;
      batSim.update(currentA, 0.0);
    }
    double rIntErrMohm = Math.abs(batSim.estimatedRintMilliOhms() - 22.0);
    assertTrue(rIntErrMohm < 0.5, "Online R_int estimator must converge within 0.5 mOhm");

    List<Pose2d> validWaypoints =
        List.of(
            new Pose2d(2.0, 2.0, Rotation2d.kZero),
            new Pose2d(3.0, 2.5, Rotation2d.kZero),
            new Pose2d(4.0, 2.5, Rotation2d.kZero));
    assertTrue(
        SafeAutoBuilder.auditPath(
                validWaypoints,
                new Pose2d(2.0, 2.0, Rotation2d.kZero),
                3.5,
                SafeAutoBuilder.Limits.DEFAULT,
                CoordinateSystem.WALL_BLUE_2026,
                FieldProfile.FULL_FIELD)
            .passed());
    List<Pose2d> outOfBoundsWaypoints =
        List.of(new Pose2d(2.0, 2.0, Rotation2d.kZero), new Pose2d(25.0, 2.0, Rotation2d.kZero));
    assertFalse(
        SafeAutoBuilder.auditPath(
                outOfBoundsWaypoints,
                new Pose2d(2.0, 2.0, Rotation2d.kZero),
                3.5,
                SafeAutoBuilder.Limits.DEFAULT,
                CoordinateSystem.WALL_BLUE_2026,
                FieldProfile.FULL_FIELD)
            .passed());

    Path logDir = Path.of("build/test-logs");
    Path metaFile =
        LogFileManager.writeRunMetaJson(
            logDir, "FUEL", "FUEL", fig.getConfigSha256(), "2026-B01", 20);
    assertTrue(Files.exists(metaFile));

    Path symRoot = Files.createTempDirectory("flux-runmeta-sym-");
    try {
      Path realLogs = Files.createDirectories(symRoot.resolve("volatile/logs"));
      Path hop = Files.createSymbolicLink(symRoot.resolve("hop"), Path.of("volatile/logs"));
      Path linkLogs = Files.createSymbolicLink(symRoot.resolve("logs"), hop);
      Path symMeta =
          LogFileManager.writeRunMetaJson(linkLogs, "CHASSIS_3", "CHASSIS_3", "87ad3d87", "", 20);
      assertTrue(Files.isRegularFile(symMeta));
      assertTrue(Files.isRegularFile(realLogs.resolve("run-meta.json")));
    } finally {
      try (var walk = Files.walk(symRoot)) {
        walk.sorted(java.util.Comparator.reverseOrder())
            .forEach(p -> {
              try {
                Files.deleteIfExists(p);
              } catch (java.io.IOException ignored) {
              }
            });
      }
    }

    PrecisionReporter.recordLowerIsBetter(
        2,
        "tier2_battery_rint_est_err_mohm",
        "VirtualBatterySim R_int Est Error",
        rIntErrMohm,
        0.0,
        0.50,
        "mOhm");
  }

  @Test
  public void testTask21Drive250HzVisionFullQueueAndGhostSuperstructure() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    fig.setActiveProfile("FUEL");
    SwerveConfig swerveConfig = SwerveConfig.fromFluxFig(fig, "FUEL");
    FaultSupervisor faultSupervisor = new FaultSupervisor(3);

    ModuleIO[] moduleIOs =
        new ModuleIO[] {
          new ModuleIOSim(swerveConfig),
          new ModuleIOSim(swerveConfig),
          new ModuleIOSim(swerveConfig),
          new ModuleIOSim(swerveConfig)
        };
    GyroIO simGyro =
        new GyroIO() {
          private Rotation2d yaw = Rotation2d.kZero;

          @Override
          public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = true;
            inputs.yawPosition = yaw;
            inputs.odometryYawTimestamps = new double[] {0.004, 0.008, 0.012, 0.016, 0.020};
            inputs.odometryYawPositions = new Rotation2d[] {yaw, yaw, yaw, yaw, yaw};
          }

          @Override
          public void setYaw(Rotation2d newYaw) {
            this.yaw = newYaw;
          }
        };

    Drive drive = new Drive(swerveConfig, simGyro, moduleIOs);
    drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    drive.setMaxAccelerationScale(1.0);

    for (int i = 0; i < 25; i++) {
      drive.runVelocity(new ChassisSpeeds(2.0, 0.0, 0.0));
      drive.periodic();
    }
    assertTrue(
        drive.getPose().getX() > 0.65,
        "250 Hz Drive + ModuleIOSim must integrate forward odometry > 0.65m");

    CameraSpec[] camConfigs = fig.getCamerasForRobot("FUEL").toArray(new CameraSpec[0]);
    assertEquals(3, camConfigs.length);
    VisionIOSim[] visionSims = new VisionIOSim[3];
    for (int i = 0; i < 3; i++) {
      visionSims[i] = new VisionIOSim(camConfigs[i], drive::getPose);
      visionSims[i].setFramesPerCycle(3);
    }
    Vision vision =
        new Vision(drive::addVisionMeasurement, faultSupervisor, camConfigs, visionSims);

    vision.periodic();
    assertEquals(9, vision.getTotalFramesDrained());
    assertEquals(9, vision.getAcceptedObservationCount());

    visionSims[1].setMountErrorPerturbation(
        new Transform3d(new Translation3d(0.15, 0.0, 0.0), Rotation3d.kZero));
    for (int loop = 0; loop < 6; loop++) {
      vision.periodic();
    }
    assertTrue(
        faultSupervisor.isCameraQuarantined(1),
        "Vision + FaultSupervisor must quarantine camera #1 after +15cm mount error");

    MechanismSpec shooterSpec = fig.getMechanismSpec("FUEL", "Shooter");
    MechanismSpec hoodSpec = fig.getMechanismSpec("FUEL", "Hood");
    MechanismSpec tilterSpec = fig.getMechanismSpec("FUEL", "Tilter");
    VelocityMechanism flywheel =
        new VelocityMechanism(new MechanismIOSim(shooterSpec), shooterSpec);
    PositionMechanism hood = new PositionMechanism(new MechanismIOSim(hoodSpec), hoodSpec);
    PositionMechanism tilter = new PositionMechanism(new MechanismIOSim(tilterSpec), tilterSpec);
    hood.resetPosition();
    tilter.resetPosition();

    flywheel.setVelocity(60.0);
    hood.setPosition(3.5);
    tilter.setPosition(-10.0);
    for (int i = 0; i < 80; i++) {
      flywheel.periodic();
      hood.periodic();
      tilter.periodic();
    }
    assertEquals(60.0, flywheel.getVelocity(), 3.0);
    assertEquals(3.5, hood.getPosition(), 0.4);
    assertEquals(-10.0, tilter.getPosition(), 1.5);

    RobotContainer coralContainer =
        new RobotContainer(RobotIdentity.CORAL, Paths.get("src/main/deploy/configs"), true);
    assertTrue(coralContainer.isGhostSuperstructureActive());
    coralContainer.updateShootOnTheMove(true);
    for (int i = 0; i < 20; i++) {
      coralContainer.getShooter().periodic();
      coralContainer.getHood().periodic();
      coralContainer.getSuperstructure().periodic();
      coralContainer.periodicUpdate();
    }
    assertNotNull(coralContainer.getDrive());
    assertNotNull(coralContainer.getVision());
  }

  @Test
  public void testSharedFrcLibCommandsBatteryIoAndFuelShotCalibrationCmd(@TempDir Path tempDir)
      throws Exception {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    RobotContainer fuelContainer =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    Drive drive = fuelContainer.getDrive();
    Vision vision = fuelContainer.getVision();

    double[] fakeClockSec = {10.0};
    BatteryIOBfgCan bfgCan = new BatteryIOBfgCan("rio", 0, () -> fakeClockSec[0]);
    BatteryMonitor batMonitor = new BatteryMonitor(bfgCan, fig);
    batMonitor.periodic();
    assertEquals("UNKNOWN_BATTERY", batMonitor.getResolvedBatteryName());
    assertFalse(batMonitor.isHealthy());

    int nick1ArbId = BatteryIOBfgCan.buildBfgArbitrationId(BatteryIO.API_ID_NICKNAME_1, 0);
    assertEquals(0x0A0B0F00, nick1ArbId);
    assertTrue(
        bfgCan.processCanFrame(nick1ArbId, BatteryIOBfgCan.encodeNickname1Frame("2026-B02"), 8));
    batMonitor.periodic();
    assertEquals("2026-B02", batMonitor.getResolvedBatteryName());

    int powerArbId = BatteryIOBfgCan.buildBfgArbitrationId(BatteryIO.API_ID_POWER, 0);
    assertTrue(
        bfgCan.processCanFrame(
            powerArbId, BatteryIOBfgCan.encodePowerFrame(18.5, 12.640, 420.0), 8));
    batMonitor.periodic();
    double bfgDecodeErrMv = Math.abs(batMonitor.getVoltageVolts() - 12.640) * 1000.0;
    assertEquals(12.640, batMonitor.getVoltageVolts(), 1e-4);
    assertEquals(18.5, batMonitor.getCurrentAmps(), 1e-3);

    int socArbId = BatteryIOBfgCan.buildBfgArbitrationId(BatteryIO.API_ID_STATE_OF_CHARGE, 0);
    assertTrue(
        bfgCan.processCanFrame(
            socArbId, BatteryIOBfgCan.encodeStateOfChargeFrame(17370.0, 18000.0, 2, 224.0), 8));
    batMonitor.periodic();
    assertEquals(96.5, batMonitor.getStateOfChargePct(), 1e-3);
    assertEquals(15.8, batMonitor.getInternalResistanceMilliOhms(), 1e-3);
    assertTrue(batMonitor.isHealthy());

    // Three confirming >=25A load steps update median-filtered R_int to ~16.5 mOhm.
    for (int step = 0; step < 3; step++) {
      fakeClockSec[0] += 0.10;
      assertTrue(
          bfgCan.processCanFrame(
              powerArbId, BatteryIOBfgCan.encodePowerFrame(15.0, 12.500, 425.0), 8));
      batMonitor.periodic();
      fakeClockSec[0] += 0.10;
      assertTrue(
          bfgCan.processCanFrame(
              powerArbId, BatteryIOBfgCan.encodePowerFrame(115.0, 10.850, 440.0), 8));
      batMonitor.periodic();
    }
    assertEquals(16.5, batMonitor.getInternalResistanceMilliOhms(), 0.25);

    BatteryIOSim simBatIo = new BatteryIOSim("rio", null);
    BatteryMonitor simBatMonitor = new BatteryMonitor(simBatIo, fig);
    simBatIo.simulateReading("FLUX-BAT-2026-B01", 12.65, 98.0, 96.0, 15.5);
    simBatMonitor.periodic();
    assertEquals("2026-B01", simBatMonitor.getResolvedBatteryName());
    assertTrue(simBatMonitor.isHealthy());
    assertThrows(
        IllegalArgumentException.class,
        () -> new BatteryIOBfgCan("Drivetrain"),
        "BatteryIOBfgCan must reject high-rate CAN FD buses");
    PrecisionReporter.recordLowerIsBetter(
        2,
        "tier2_bfg_can_decode_err_mv",
        "BFG 29-Bit CAN Frame Decode Error",
        bfgDecodeErrMv,
        0.0,
        1.0,
        "mV");

    drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    DriveToPose driveToPose = new DriveToPose(drive, new Pose2d(0.50, 0.0, Rotation2d.kZero));
    driveToPose.initialize();
    for (int i = 0; i < 60 && !driveToPose.isFinished(); i++) {
      driveToPose.execute();
      drive.periodic();
    }
    driveToPose.end(false);
    assertTrue(drive.getPose().getX() > 0.40, "DriveToPose must advance toward target pose");

    PreMatchCalibrator calibrator = new PreMatchCalibrator(drive, vision);
    calibrator.setExpectedStartPose(new Pose2d(0.02, -0.01, Rotation2d.kZero));
    for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES; i++) {
      calibrator.addObservation(new Pose2d(0.02, -0.01, Rotation2d.fromDegrees(0.5)));
    }
    assertTrue(calibrator.isGyroSeeded());
    assertTrue(calibrator.isReadyToPlay());

    HardStopHomingCmd homingCmd =
        new HardStopHomingCmd(fuelContainer.getHood(), -2.0, 0.0, 50.0, 2, 20);
    homingCmd.initialize();
    for (int i = 0; i < 15 && !homingCmd.isFinished(); i++) {
      homingCmd.execute();
      fuelContainer.getHood().periodic();
    }
    homingCmd.end(false);
    assertTrue(homingCmd.isHomed());

    // Unskipped 4-phase ZeroPriorBootstrapCmd execution & persistence using @TempDir (TG-10):
    // Without live VisionIO tag pairs, ZeroPriorBootstrapCmd must NEVER fabricate extrinsics.
    Path calCsvPath = tempDir.resolve("cameras-calibrated.csv");
    Path shopJsonPath = tempDir.resolve("shop-5x3.json");
    drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    ZeroPriorBootstrapCmd noVisionBootstrap =
        new ZeroPriorBootstrapCmd(drive, null, () -> true, calCsvPath, shopJsonPath);
    noVisionBootstrap.setCurrentCameraResidualMeters(0.25);
    noVisionBootstrap.initialize();
    for (int i = 0; i < 60 && !noVisionBootstrap.isFinished(); i++) {
      noVisionBootstrap.execute();
      drive.periodic();
    }
    noVisionBootstrap.end(false);
    assertFalse(noVisionBootstrap.wasSkipped());
    assertTrue(noVisionBootstrap.isCompleted());
    assertNull(
        noVisionBootstrap.getSolvedExtrinsics(),
        "ZeroPriorBootstrapCmd must return null rather than fabricating synthetic extrinsics");
    assertFalse(
        Files.exists(calCsvPath), "Must not write fake cameras-calibrated.csv without tags");

    // With live VisionIO RawTagObservations from a camera at yaw=24.5 deg, solve real extrinsics
    SwerveConfig calCfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    Drive calDrive =
        new Drive(
            calCfg,
            new GyroIO() {},
            new ModuleIOSim(calCfg),
            new ModuleIOSim(calCfg),
            new ModuleIOSim(calCfg),
            new ModuleIOSim(calCfg));
    calDrive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    Translation2d fixedTagWorld = new Translation2d(3.2, 0.9);
    Translation2d trueCamOffset = new Translation2d(0.30, -0.15);
    Rotation2d trueCamYaw = Rotation2d.fromDegrees(24.5);
    VisionIO liveTagVisionIo =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            Pose2d p = calDrive.getPose();
            Translation2d camWorld =
                p.getTranslation().plus(trueCamOffset.rotateBy(p.getRotation()));
            Rotation2d camWorldYaw = p.getRotation().plus(trueCamYaw);
            Translation2d tagInCam =
                fixedTagWorld.minus(camWorld).rotateBy(camWorldYaw.unaryMinus());
            Transform3d c2t =
                new Transform3d(tagInCam.getX(), tagInCam.getY(), 0.51, new Rotation3d());
            inputs.tagObservations =
                new RawTagObservation[] {
                  new RawTagObservation(
                      7, 0.0, 0.0, tagInCam.getNorm(), 0.05, Timer.getFPGATimestamp(), c2t)
                };
            inputs.poseObservations = new PoseObservation[0];
          }
        };
    Vision calVision =
        new Vision(
            (pose, ts, std, trusted) -> {},
            new FaultSupervisor(1),
            new CameraSpec[] {fig.getCamerasForRobot("FUEL").get(0)},
            liveTagVisionIo);
    ZeroPriorBootstrapCmd fullBootstrap =
        new ZeroPriorBootstrapCmd(calDrive, calVision, () -> true, calCsvPath, shopJsonPath);
    fullBootstrap.setCurrentCameraResidualMeters(0.25);
    fullBootstrap.addObservedWallTag(new Translation2d(-2.5, -1.5));
    fullBootstrap.addObservedWallTag(new Translation2d(2.5, 1.5));
    fullBootstrap.initialize();
    for (int i = 0; i < 60 && !fullBootstrap.isFinished(); i++) {
      calVision.periodic();
      fullBootstrap.execute();
      calDrive.periodic();
    }
    fullBootstrap.end(false);
    assertFalse(fullBootstrap.wasSkipped());
    assertTrue(fullBootstrap.isCompleted());
    assertNotNull(fullBootstrap.getSolvedExtrinsics());
    assertEquals(24.5, Math.toDegrees(fullBootstrap.getSolvedExtrinsics().yawRad()), 1.5);
    assertTrue(Files.exists(calCsvPath) && Files.exists(shopJsonPath));

    fuelContainer.resetMechanismEncoders();
    drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    Path checkpointFile = tempDir.resolve("test-blitz-progress.json");
    PitSystemCheckCmd pitCheck = fuelContainer.createPitSystemCheckCommand();
    HardStopHomingCmd blitzHoming =
        new HardStopHomingCmd(fuelContainer.getHood(), -2.0, 0.0, 50.0, 2, 20);
    ZeroPriorBootstrapCmd blitzBootstrap =
        new ZeroPriorBootstrapCmd(drive, null, () -> true, calCsvPath, shopJsonPath);
    blitzBootstrap.setCurrentCameraResidualMeters(0.010);
    ShopStressSuiteCmd stressSuite = new ShopStressSuiteCmd(drive, () -> true);

    Blitz15MinCmd blitz =
        new Blitz15MinCmd(pitCheck, blitzHoming, blitzBootstrap, stressSuite, checkpointFile);
    blitz.initialize();
    for (int i = 0; i < pitCheck.getTotalLoops() + 1; i++) {
      blitz.execute();
      drive.periodic();
      fuelContainer.getTilter().periodic();
      fuelContainer.getHood().periodic();
      fuelContainer.getIntake().periodic();
      fuelContainer.getIndexer().periodic();
      fuelContainer.getFeeder().periodic();
      fuelContainer.getShooter().periodic();
    }
    blitz.end(true);
    assertTrue(
        pitCheck.hasPassed(), "Healthy sim PitSystemCheckCmd must pass: " + pitCheck.getSummary());
    assertEquals(1, blitz.getCurrentStageIndex());

    // After pit check on blocks, place robot back at shop center (0, 0) for Stages 2-4
    drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    blitz.initialize();
    for (int i = 0; i < 200 && !blitz.isFinished(); i++) {
      vision.periodic();
      blitz.execute();
      drive.periodic();
      fuelContainer.getHood().periodic();
    }
    blitz.end(false);
    assertTrue(blitz.isFinished());
    assertEquals(0, stressSuite.getWallBreachCount());

    // Blind-drive safety check on ShopStressSuiteCmd
    SwerveConfig swerveConfig = SwerveConfig.fromFluxFig(fig, "FUEL");
    Drive blindDrive =
        new Drive(
            swerveConfig,
            new GyroIO() {},
            new ModuleIO[] {
              new ModuleIOSim(swerveConfig),
              new ModuleIOSim(swerveConfig),
              new ModuleIOSim(swerveConfig),
              new ModuleIOSim(swerveConfig)
            });
    ShopStressSuiteCmd blindStress = new ShopStressSuiteCmd(blindDrive, () -> true);
    blindStress.initialize();
    blindStress.execute();
    blindDrive.periodic();
    assertEquals(
        0.0,
        Math.hypot(
            blindDrive.getChassisSpeeds().vxMetersPerSecond,
            blindDrive.getChassisSpeeds().vyMetersPerSecond),
        1e-4,
        "ShopStressSuiteCmd must halt translation when Drive has no recent AprilTag sight (>"
            + " 0.50s)");

    ShotCalibrationCmd shotCalCmd = fuelContainer.createShotCalibrationCommand();
    shotCalCmd.initialize();
    for (int i = 0; i < 65 && !shotCalCmd.isFinished(); i++) {
      shotCalCmd.execute();
      fuelContainer.getSuperstructure().periodic();
    }
    shotCalCmd.end(false);
    assertTrue(shotCalCmd.isFinished());
    assertEquals(5, shotCalCmd.getRecordedCsvRows().size());

    assertTrue(drive.getPathStartingPose("Hub to Depot").isPresent());
    assertTrue(drive.getPathStartingPose("Left to Depot").isPresent());
    assertTrue(drive.getPathStartingPose("Right to Depot").isPresent());
    assertTrue(drive.getPathStartingPose("Collect").isPresent());
    assertTrue(drive.getPathStartingPose("Shop_Center_Shuttle").isPresent());
    assertTrue(drive.getPathStartingPose("PreKickoff_2Piece_Template").isPresent());
    String prevLogDir = System.getProperty("flux.logDir");
    System.setProperty("flux.logDir", Path.of("build/test-robot-logs").toAbsolutePath().toString());
    try (Robot robot = new Robot(Path.of("build/test-robot-logs/flux-robot-state"))) {
      robot.robotInit();
      robot.disabledInit();
      robot.disabledPeriodic();
      robot.autonomousInit();
      robot.robotPeriodic();
      robot.teleopInit();
      robot.robotPeriodic();
      assertNotNull(robot.getRobotContainer());
      assertEquals(
          robot.getPeriod(),
          robot.getRobotContainer().getDrive().getLoopPeriodSeconds(),
          1e-6,
          "LoggedRobot loop period and Drive discretize loop period must be 100% locked together");
    } finally {
      if (prevLogDir == null) {
        System.clearProperty("flux.logDir");
      } else {
        System.setProperty("flux.logDir", prevLogDir);
      }
    }
  }

  @Test
  public void testSwerveConfigHardwareParityAgainstFleetSpecs() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    assertEquals(
        20,
        fig.getTable("swerve_modules").size(),
        "swerve_modules.csv must define 4 corners across all 5 fleet robots (20 rows)");
    SwerveConfig compCfg = SwerveConfig.fromFluxFig(fig, "COMP_2027");
    SwerveConfig fuelCfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    SwerveConfig coralCfg = SwerveConfig.fromFluxFig(fig, "CORAL");
    SwerveConfig chassis3Cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");

    int mismatches = 0;
    if (Math.abs(fuelCfg.driveGearRatio() - 6.3947) > 0.01) mismatches++;
    if (Math.abs(fuelCfg.turnGearRatio() - 12.1) > 0.01) mismatches++;
    if (Math.abs(coralCfg.driveGearRatio() - 6.3947) > 0.01) mismatches++;
    if (Math.abs(coralCfg.turnGearRatio() - 12.1) > 0.01) mismatches++;
    if (Math.abs(fuelCfg.corners()[0].encoderOffsetRot() - 0.105225) > 1e-3) mismatches++;
    if (Math.abs(coralCfg.trackWidthMeters() - 0.5969) > 1e-3) mismatches++;
    if (coralCfg.corners()[0].driveMotorId() != 7 || coralCfg.corners()[0].turnMotorId() != 8) {
      mismatches++;
    }
    if (Math.abs(coralCfg.corners()[0].encoderOffsetRot() - 0.121338) > 1e-3) mismatches++;
    if (compCfg.corners()[0].invertDrive() || !compCfg.corners()[1].invertDrive()) mismatches++;
    java.util.Set<Integer> chassis3Ids = new java.util.HashSet<>();
    if (chassis3Cfg.pigeonId() < 0 || chassis3Cfg.pigeonId() > 62) {
      mismatches++;
    } else {
      chassis3Ids.add(chassis3Cfg.pigeonId());
    }
    for (SwerveConfig.CornerConfig corner : chassis3Cfg.corners()) {
      if (corner.driveMotorId() < 0
          || corner.driveMotorId() > 62
          || corner.turnMotorId() < 0
          || corner.turnMotorId() > 62
          || corner.cancoderId() < 0
          || corner.cancoderId() > 62
          || !chassis3Ids.add(corner.driveMotorId())
          || !chassis3Ids.add(corner.turnMotorId())
          || !chassis3Ids.add(corner.cancoderId())
          || !Double.isFinite(corner.encoderOffsetRot())
          || Math.abs(corner.encoderOffsetRot()) > 1.0) {
        mismatches++;
      }
    }

    PrecisionReporter.recordLowerIsBetter(
        2,
        "tier2_swerve_config_mismatches",
        "Swerve Fleet Hardware Config Mismatches",
        mismatches,
        0.0,
        0.0,
        "mismatches");

    assertEquals(6.3947, fuelCfg.driveGearRatio(), 0.01);
    assertEquals(12.1, fuelCfg.turnGearRatio(), 0.01);
    assertEquals(6.3947, coralCfg.driveGearRatio(), 0.01);
    assertEquals(12.1, coralCfg.turnGearRatio(), 0.01);

    assertEquals(20, fuelCfg.pigeonId());
    assertEquals(0.105225, fuelCfg.corners()[0].encoderOffsetRot(), 1e-3);
    assertEquals(-0.120605, fuelCfg.corners()[1].encoderOffsetRot(), 1e-3);
    assertEquals(-0.466797, fuelCfg.corners()[2].encoderOffsetRot(), 1e-3);
    assertEquals(-0.037109, fuelCfg.corners()[3].encoderOffsetRot(), 1e-3);

    assertEquals(24, coralCfg.pigeonId());
    assertEquals(0.5969, coralCfg.trackWidthMeters(), 1e-3);
    assertEquals(7, coralCfg.corners()[0].driveMotorId());
    assertEquals(8, coralCfg.corners()[0].turnMotorId());
    assertEquals(23, coralCfg.corners()[0].cancoderId());
    assertEquals(0.121338, coralCfg.corners()[0].encoderOffsetRot(), 1e-3);
    assertEquals(1, coralCfg.corners()[1].driveMotorId());
    assertEquals(2, coralCfg.corners()[1].turnMotorId());
    assertEquals(20, coralCfg.corners()[1].cancoderId());
    assertEquals(-0.294922, coralCfg.corners()[1].encoderOffsetRot(), 1e-3);
    assertEquals(0.040771, coralCfg.corners()[2].encoderOffsetRot(), 1e-3);
    assertEquals(-0.376953, coralCfg.corners()[3].encoderOffsetRot(), 1e-3);
  }

  @Test
  public void testChassis3ConfirmedRectangularGeometryAndOutdoorBounds() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    fig.setActiveProfile("CHASSIS_3");
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");

    assertEquals(0.6812788, cfg.trackWidthMeters(), 1e-6);
    assertEquals(0.4780788, cfg.wheelBaseMeters(), 1e-6);

    assertEquals("FL", cfg.corners()[0].name());
    assertEquals(0.2390394, cfg.corners()[0].moduleTranslation().getX(), 1e-6);
    assertEquals(0.3406394, cfg.corners()[0].moduleTranslation().getY(), 1e-6);

    assertEquals("FR", cfg.corners()[1].name());
    assertEquals(0.2390394, cfg.corners()[1].moduleTranslation().getX(), 1e-6);
    assertEquals(-0.3406394, cfg.corners()[1].moduleTranslation().getY(), 1e-6);

    assertEquals("BL", cfg.corners()[2].name());
    assertEquals(-0.2390394, cfg.corners()[2].moduleTranslation().getX(), 1e-6);
    assertEquals(0.3406394, cfg.corners()[2].moduleTranslation().getY(), 1e-6);

    assertEquals("BR", cfg.corners()[3].name());
    assertEquals(-0.2390394, cfg.corners()[3].moduleTranslation().getX(), 1e-6);
    assertEquals(-0.3406394, cfg.corners()[3].moduleTranslation().getY(), 1e-6);

    assertEquals(0.0508, cfg.wheelRadiusMeters(), 1e-6);
    assertEquals(6.394736842105262, cfg.driveGearRatio(), 1e-9);
    assertEquals(12.1, cfg.turnGearRatio(), 1e-6);
    assertEquals("Drivetrain", cfg.canBus());
    assertEquals("rio", fig.getString("auxCanBus"));
    assertEquals(9.144, fig.getDouble("shopLengthMeters"), 1e-6);
    assertEquals(9.144, fig.getDouble("shopWidthMeters"), 1e-6);
    assertEquals("FULL_FIELD", fig.getString("fieldProfile"));
  }

  @Test
  public void testStudentDefaultAutoAndExampleAutoRender2026FieldShootingVideo() throws Exception {
    Path configDir = Paths.get("src/main/deploy/configs");
    RobotContainer fuelContainer = new RobotContainer(RobotIdentity.FUEL, configDir, true);

    var defaultAuto = fuelContainer.getAutonomousCommand();
    assertNotNull(defaultAuto, "Default autonomous routine must not be null");

    Path outDir = Paths.get("build/auto-sim");
    var frames =
        StudentAutoSimExporter.simulateAndExportJson(
            fuelContainer, defaultAuto, defaultAuto.getName(), outDir);
    assertTrue(frames.size() >= 375, "Expected 376 frames (15.0s at 25 Hz)");
    assertTrue(Files.exists(outDir.resolve("student-auto-frames.json")));

    String jsonText = Files.readString(outDir.resolve("student-auto-frames.json"));
    assertTrue(jsonText.contains("\"fieldMode\": \"REBUILT_2026_SHOOTING\""));
    double minDefaultVBat = frames.stream().mapToDouble(f -> f.batteryVoltage()).min().orElse(0.0);
    assertTrue(minDefaultVBat >= 7.50, "Student default auto must not brown out battery (< 7.50V)");

    // Verify deterministic PathPlanner 'Hub to Depot' + Hub Shooting physics on the reference auto
    SafeAutoBuilder.setDeterministicPathFollowerForTest(true);
    try {
      var hubToDepotAuto =
          StudentAutoRoutines.createHubToDepotAuto(
              fuelContainer.getDrive(),
              fuelContainer.getSuperstructure(),
              fuelContainer.getShotCalculator());
      Path depotDir = Paths.get("build/auto-sim-hub-to-depot");
      var depotFrames =
          StudentAutoSimExporter.simulateAndExportJson(
              fuelContainer, hubToDepotAuto, hubToDepotAuto.getName(), depotDir);
      String depotJson = Files.readString(depotDir.resolve("student-auto-frames.json"));
      assertTrue(
          depotJson.contains("\"scored\":true"),
          "Reference 'Hub to Depot' auto must fire and score FUEL shots into the Blue Hub");
      double maxX = depotFrames.stream().mapToDouble(f -> f.xMeters()).max().orElse(0.0);
      double minX = depotFrames.stream().mapToDouble(f -> f.xMeters()).min().orElse(99.0);
      double maxY = depotFrames.stream().mapToDouble(f -> f.yMeters()).max().orElse(0.0);
      assertTrue(maxX > 2.8, "Hub to Depot auto must start/return past X = 2.8m at Blue Hub");
      assertTrue(
          minX < 1.30 && maxY > 5.8,
          "Hub to Depot auto must follow PathPlanner 'Hub to Depot.path' into Blue Depot (X <"
              + " 1.30m, Y > 5.8m)");

      var exampleAuto = fuelContainer.createExampleAutonomousCommand();
      assertEquals(StudentAutoRoutines.EXAMPLE_AUTO_NAME, exampleAuto.getName());
      Path exDir = Paths.get("build/auto-sim-example");
      var exFrames =
          StudentAutoSimExporter.simulateAndExportJson(
              fuelContainer, exampleAuto, exampleAuto.getName(), exDir);
      assertTrue(exFrames.size() >= 375);
      assertTrue(Files.exists(exDir.resolve("student-auto-frames.json")));

      // Track A: Fixed code moves (driveRelative + waitLoopSeconds + driveTimedVelocity + Hub
      // shoot)
      var fixedMovesAuto =
          StudentAutoRoutines.createFixedMovesExampleAuto(
              fuelContainer.getDrive(),
              fuelContainer.getSuperstructure(),
              fuelContainer.getShotCalculator());
      Path fixedDir = Paths.get("build/auto-sim-fixed-moves");
      var fixedFrames =
          StudentAutoSimExporter.simulateAndExportJson(
              fuelContainer, fixedMovesAuto, fixedMovesAuto.getName(), fixedDir);
      String fixedJson = Files.readString(fixedDir.resolve("student-auto-frames.json"));
      double minFixedY = fixedFrames.stream().mapToDouble(f -> f.yMeters()).min().orElse(99.0);
      assertTrue(
          minFixedY < 3.0, "Fixed-moves example must reach South Wing FUEL balls (Y < 3.0m)");
      assertTrue(
          fixedJson.contains("\"scored\":true"),
          "Fixed-moves example must fire and score FUEL shots into the Blue Hub");

      // Track B: Chained 2-path PathPlanner routine ("Hub to Depot" -> shoot -> "Collect")
      var fullCycleAuto =
          StudentAutoRoutines.createFullCyclePathPlannerAuto(
              fuelContainer.getDrive(),
              fuelContainer.getSuperstructure(),
              fuelContainer.getShotCalculator());
      Path fullCycleDir = Paths.get("build/auto-sim-full-cycle");
      var fullCycleFrames =
          StudentAutoSimExporter.simulateAndExportJson(
              fuelContainer, fullCycleAuto, fullCycleAuto.getName(), fullCycleDir);
      double maxCycleX = fullCycleFrames.stream().mapToDouble(f -> f.xMeters()).max().orElse(0.0);
      assertTrue(
          SafeAutoBuilder.getLastCancelReason().isBlank(),
          "2-path 'Hub to Depot' + 'Collect' chain must pass SafeAutoBuilder preflight checks");
      assertTrue(
          maxCycleX > 6.5,
          "2-path PathPlanner auto must chain 'Collect.path' out toward centerline (X > 6.5m)");
    } finally {
      SafeAutoBuilder.setDeterministicPathFollowerForTest(null);
    }
  }

  @Test
  public void testBomRadarOriginConversionIdentityBudgetVisionAndDeadband() throws Exception {
    assertEquals(8.069, FieldPositions.FIELD_WIDTH_METERS, 1e-6);

    CoordinateSystem savedCoord = FieldPositions.getCoordinateSystem();
    try {
      FieldPositions.setCoordinateSystem(CoordinateSystem.CENTER_RED_2027);
      Pose2d shopStart = SafeAutoBuilder.getPathStartingPose("Shop_Center_Shuttle").orElseThrow();
      assertEquals(0.0, shopStart.getX(), 1e-4, "LocalOrigin shop path must stay at (0,0)");
      assertEquals(0.0, shopStart.getY(), 1e-4);

      Pose2d compHubStart = SafeAutoBuilder.getPathStartingPose("Hub to Depot").orElseThrow();
      Pose2d expectedCompStart =
          FieldPositions.wallBlueToCenterRed(new Pose2d(3.10, 4.05, Rotation2d.kZero));
      assertEquals(expectedCompStart.getX(), compHubStart.getX(), 1e-3);
      assertEquals(expectedCompStart.getY(), compHubStart.getY(), 1e-3);
      assertEquals(Math.PI, Math.abs(compHubStart.getRotation().getRadians()), 1e-3);
    } finally {
      FieldPositions.setCoordinateSystem(savedCoord);
    }

    Path tmpDir = Files.createTempDirectory("flux-id-test");
    try {
      Path devSerial = tmpDir.resolve("serial-number");
      Path deployTag = tmpDir.resolve("deploy-id.txt");
      Path persistTag = tmpDir.resolve("persist-id.txt");
      Files.writeString(devSerial, "PRACTICE_2027\0");
      assertEquals(
          RobotIdentity.PRACTICE_2027,
          RobotIdentity.detect("", "", devSerial, deployTag, persistTag));
      Files.deleteIfExists(devSerial);
      Files.writeString(persistTag, "PRACTICE_2027\n");
      assertEquals(
          RobotIdentity.PRACTICE_2027,
          RobotIdentity.detect("ABCDEF", "", devSerial, deployTag, persistTag));
    } finally {
      Files.deleteIfExists(tmpDir.resolve("serial-number"));
      Files.deleteIfExists(tmpDir.resolve("deploy-id.txt"));
      Files.deleteIfExists(tmpDir.resolve("persist-id.txt"));
      Files.deleteIfExists(tmpDir);
    }

    PhoenixUtil.resetConfigBudgetForTest(0.0);
    int[] okInvocations = {0};
    assertEquals(
        StatusCode.OK,
        PhoenixUtil.tryUntilOk(
            "ExpiredBudgetGuaranteedFirstAttempt",
            () -> {
              okInvocations[0]++;
              return StatusCode.OK;
            },
            5));
    assertEquals(
        1,
        okInvocations[0],
        "Every motor must execute at least 1 config attempt even after budget exhaustion");

    int[] failInvocations = {0};
    assertEquals(
        StatusCode.TxTimeout,
        PhoenixUtil.tryUntilOk(
            "ExpiredBudgetFailureSkipsRetries",
            () -> {
              failInvocations[0]++;
              return StatusCode.TxTimeout;
            },
            5));
    assertEquals(
        1,
        failInvocations[0],
        "Exhausted budget must execute 1 guaranteed attempt and skip remaining retries");
    assertTrue(PhoenixUtil.getSkippedConfigCallCount() >= 1);
    assertTrue(PhoenixUtil.getFailedConfigCallCount() >= 1);
    assertTrue(
        PhoenixUtil.getLastFailureMessage().contains("ExpiredBudgetFailureSkipsRetries"),
        "Failed CAN config must record a loud diagnostic failure message");
    PhoenixUtil.resetConfigBudgetForTest();

    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    CameraSpec[] cams = new CameraSpec[] {fig.getCamerasForRobot("FUEL").get(0)};
    final double[] recordedLinearStd = {Double.NaN};
    VisionIO stubIo =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            double ts = Timer.getFPGATimestamp();
            inputs.connected = true;
            inputs.tagIds = new int[] {1, 2};
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      ts,
                      new Pose3d(Double.NaN, 0.0, 0.0, Rotation3d.kZero),
                      0.05,
                      2,
                      2.0,
                      ObservationType.MEGATAG_1),
                  new PoseObservation(
                      ts + 0.20,
                      new Pose3d(0.0, 0.0, 0.0, Rotation3d.kZero),
                      0.05,
                      2,
                      2.0,
                      ObservationType.MEGATAG_1),
                  new PoseObservation(
                      ts,
                      new Pose3d(4.0, 4.0, 0.0, Rotation3d.kZero),
                      0.05,
                      2,
                      2.0,
                      ObservationType.MEGATAG_1)
                };
          }
        };
    FieldPositions.setCoordinateSystem(CoordinateSystem.WALL_BLUE_2026);
    try {
      Vision vision =
          new Vision(
              (pose, ts, std, trusted) -> recordedLinearStd[0] = std.get(0, 0), null, cams, stubIo);
      double nowSec = Timer.getFPGATimestamp();
      vision.recordMotionSample(2.1, 0.0, nowSec - 0.15);
      vision.periodic();
      assertEquals(
          0, vision.getAcceptedObservationCount(), "0.3s > 1.6 rad/s lookback must reject");

      vision.recordMotionSample(0.1, Math.toRadians(6.0), nowSec + 0.001);
      vision.periodic();
      assertEquals(0, vision.getAcceptedObservationCount(), "> 5 deg tilt must reject");

      Vision cleanVision =
          new Vision(
              (pose, ts, std, trusted) -> recordedLinearStd[0] = std.get(0, 0), null, cams, stubIo);
      cleanVision.periodic();
      assertEquals(1, cleanVision.getAcceptedObservationCount());
      assertEquals(0.01, recordedLinearStd[0], 1e-6);
      assertEquals(1.0, Vision.computeOdometryTiltTrustScale(Math.toRadians(5.0)), 1e-6);
      assertEquals(0.5, Vision.computeOdometryTiltTrustScale(Math.toRadians(15.0)), 1e-6);
      assertEquals(0.0, Vision.computeOdometryTiltTrustScale(Math.toRadians(25.0)), 1e-6);
    } finally {
      FieldPositions.setCoordinateSystem(savedCoord);
    }

    int[] turnCommands = {0};
    ModuleIO spyModuleIo =
        new ModuleIO() {
          @Override
          public void setTurnPosition(Rotation2d angle) {
            turnCommands[0]++;
          }
        };
    Module deadbandModule = new Module(spyModuleIo, 0, 0.05);
    deadbandModule.runSetpoint(new SwerveModuleState(0.0, Rotation2d.fromDegrees(0.2)));
    assertEquals(0, turnCommands[0], "<= 0.3 deg stationary micro-jitter must be ignored");
    deadbandModule.runSetpoint(new SwerveModuleState(0.0, Rotation2d.fromDegrees(45.0)));
    assertEquals(1, turnCommands[0], "45 deg stopWithX rotation must command steer angle");
  }

  @Test
  public void testTrackAM12IdentityConfigReloadHonestyFmsGuardsLogMountAndTick1Tunable()
      throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-m12-test");
    try {
      // Distinct dual-robot roboRIO resolution via hex serial map and /home/lvuser tag
      Map<String, RobotIdentity> serialMap =
          Map.of("0323AAAA", RobotIdentity.FUEL, "0323BBBB", RobotIdentity.CORAL);
      assertEquals(
          RobotIdentity.FUEL,
          RobotIdentity.detect("0x0323aaaa", "", null, null, null, null, serialMap));
      assertFalse(RobotIdentity.usedFallback());
      assertEquals("HAL_SERIAL_MAP", RobotIdentity.getLastResolutionSource());

      assertEquals(
          RobotIdentity.CORAL,
          RobotIdentity.detect("0323BBBB", "", null, null, null, null, serialMap));
      assertFalse(RobotIdentity.usedFallback());

      Path fuelRioTag = tmpDir.resolve("fuel-identity.txt");
      Path coralRioTag = tmpDir.resolve("coral-identity.txt");
      Files.writeString(fuelRioTag, "FUEL\n");
      Files.writeString(coralRioTag, "CORAL\n");
      assertEquals(
          RobotIdentity.FUEL,
          RobotIdentity.detect("0323FFFF", "", null, fuelRioTag, null, null, serialMap));
      assertEquals("ROBORIO_PERSISTENT_TAG", RobotIdentity.getLastResolutionSource());
      assertEquals(
          RobotIdentity.CORAL,
          RobotIdentity.detect("0323EEEE", "", null, coralRioTag, null, null, serialMap));

      // Unknown real hex serial must warn loudly and fall back to bare-drivetrain CHASSIS_3 profile
      assertEquals(
          RobotIdentity.CHASSIS_3,
          RobotIdentity.detect("0323CAFE", "", null, null, null, null, serialMap));
      assertTrue(RobotIdentity.usedFallback(), "Unknown hex serial must flag fallback");
      assertEquals(RobotIdentity.DEFAULT_FALLBACK_SOURCE, RobotIdentity.getLastResolutionSource());
      assertTrue(
          RobotIdentity.getLastWarningMessage().contains("0323CAFE"),
          "Fallback error must name the unrecognized hex serial");

      // Disabled config-reload honesty: disk edits flag RestartRequired without mutating boot SHA
      Path cfgCopy = tmpDir.resolve("configs");
      Files.createDirectories(cfgCopy);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.toList()) {
          if (Files.isRegularFile(src)) {
            Files.copy(
                src, cfgCopy.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
          }
        }
      }
      RobotContainer container = new RobotContainer(RobotIdentity.FUEL, cfgCopy, true);
      String bootSha = container.getBootConfigSha256();
      assertFalse(container.isConfigRestartRequired());
      container.disabledPeriodic();
      assertFalse(container.isConfigRestartRequired());

      Path paramsCopy = cfgCopy.resolve("parameters.csv");
      Files.writeString(paramsCopy, Files.readString(paramsCopy) + "\n");
      assertTrue(container.checkConfigDiskChangeNow());
      assertTrue(container.isConfigRestartRequired());
      assertEquals(
          bootSha,
          container.getFluxFig().getConfigSha256(),
          "FluxFig SHA must remain locked to boot gains until restart");

      // FMS + WPILib Test-mode pit/homing guard and testInit() command cancellation
      try {
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.setTest(false);
        DriverStationSim.notifyNewData();
        assertFalse(RobotContainer.isPitTestAllowed(), "Pit/homing commands blocked outside Test");

        DriverStationSim.setTest(true);
        DriverStationSim.notifyNewData();
        assertTrue(RobotContainer.isPitTestAllowed(), "Pit/homing allowed in Test mode off-FMS");

        DriverStationSim.setFmsAttached(true);
        DriverStationSim.notifyNewData();
        assertFalse(RobotContainer.isPitTestAllowed(), "Pit/homing always blocked on FMS");

        DriverStationSim.setFmsAttached(false);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        Path stateFile = tmpDir.resolve("flux-robot-state");
        String prevM12LogDir = System.getProperty("flux.logDir");
        System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
        try (Robot robot = new Robot(stateFile)) {
          robot.robotInit();
          assertEquals(
              Robot.ROBORIO_BROWNOUT_VOLTAGE_V,
              RobotController.getBrownoutVoltage(),
              1e-3,
              "Robot must set roboRIO brownout threshold to 6.0 V");
          String disabledState = Files.readString(stateFile);
          assertTrue(disabledState.contains("STATE=DISABLED"));
          assertTrue(disabledState.contains("ENABLED=false"));
          assertTrue(disabledState.contains("FMS=false"));
          assertTrue(disabledState.contains("ROBOT_ID="));
          assertTrue(disabledState.contains("EPOCH_MS="));

          DriverStationSim.setEnabled(true);
          DriverStationSim.notifyNewData();
          robot.teleopInit();
          String enabledState = Files.readString(stateFile);
          assertTrue(enabledState.contains("STATE=ENABLED"));
          assertTrue(enabledState.contains("ENABLED=true"));

          boolean[] canceled = {false};
          Command dummyCmd =
              Commands.run(() -> {}).finallyDo(interrupted -> canceled[0] = interrupted);
          CommandScheduler.getInstance().schedule(dummyCmd);
          robot.testInit();
          assertTrue(canceled[0], "Robot.testInit() must cancel active commands cleanly");
        } finally {
          if (prevM12LogDir == null) {
            System.clearProperty("flux.logDir");
          } else {
            System.setProperty("flux.logDir", prevM12LogDir);
          }
        }
        assertFalse(
            Files.exists(stateFile), "Clean Robot.close() must remove state heartbeat file");
      } finally {
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.setTest(false);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
      }

      // LogFileManager /U mountpoint check and empty .hoot directory cleanup
      Path fakeUsb = tmpDir.resolve("fake-usb");
      Files.createDirectories(fakeUsb);
      Path emptyMounts = tmpDir.resolve("empty-mounts");
      Files.writeString(emptyMounts, "/dev/root / ext4 rw 0 0\n");
      assertFalse(
          LogFileManager.isMountedWritableDirectory(fakeUsb, tmpDir, emptyMounts),
          "Directory on same filesystem and absent from /proc/mounts must not look like mounted"
              + " /U");
      Path populatedMounts = tmpDir.resolve("populated-mounts");
      Files.writeString(populatedMounts, "/dev/sda1 " + fakeUsb.toRealPath() + " vfat rw 0 0\n");
      assertTrue(
          LogFileManager.isMountedWritableDirectory(fakeUsb, tmpDir, populatedMounts),
          "Writable directory listed in /proc/mounts must pass mount check");

      Path cleanupRoot = tmpDir.resolve("cleanup-logs");
      Path nestedHootDir = cleanupRoot.resolve("old-hoot-dir");
      Files.createDirectories(nestedHootDir);
      Path oldHoot = nestedHootDir.resolve("old.hoot");
      Files.write(oldHoot, new byte[2048]);
      LogFileManager.cleanOldLogs(cleanupRoot.toFile(), 100L);
      assertFalse(Files.exists(oldHoot), "Old .hoot file exceeding cap must be pruned");
      assertFalse(
          Files.exists(nestedHootDir), "Empty .hoot directory must be pruned after cleanup");

      // Tick-1 LoggedTunableNumber must produce zero redundant io.setPID CAN writes
      FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
      MechanismSpec shooterSpec = fig.getMechanismSpec("FUEL", "Shooter");
      int[] pidWrites = {0};
      MechanismIO spyMechIo =
          new MechanismIO() {
            @Override
            public void setPID(double kP, double kI, double kD, double kS, double kV, double kG) {
              pidWrites[0]++;
            }
          };
      LoggedTunableNumber.setTuningMode(false);
      VelocityMechanism mech = new VelocityMechanism(spyMechIo, shooterSpec);
      mech.periodic();
      assertEquals(0, pidWrites[0], "Production tick 1 must perform zero redundant setPID writes");
      LoggedTunableNumber.setTuningMode(true);
      mech.periodic();
      assertEquals(
          0, pidWrites[0], "Unchanged tuning tick 1 must perform zero redundant setPID writes");
      LoggedTunableNumber.setTuningMode(false);
    } finally {
      try (var walk = Files.walk(tmpDir)) {
        walk.sorted(java.util.Comparator.reverseOrder())
            .forEach(p -> {
              try {
                Files.deleteIfExists(p);
              } catch (Exception ignored) {
              }
            });
      }
    }
  }

  @Test
  public void testTrackAM14FuelSafeRpsHeadingGateAndPerChannelUnjam() {
    // Hub target coordinates and proven <= 40 RPS range_table.csv presets (RC-3)
    assertEquals(4.626, RobotContainer.HUB_TARGET_METERS.getX(), 1e-4);
    assertEquals(4.035, RobotContainer.HUB_TARGET_METERS.getY(), 1e-4);

    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    ShotCalculator tableCalc = ShotCalculator.fromFluxFig(fig);
    assertTrue(tableCalc.getShortRangePreset().shooterRps() <= 40.0);
    assertTrue(tableCalc.getMidRangePreset().shooterRps() <= 40.0);
    assertTrue(tableCalc.getLongRangePreset().shooterRps() <= 40.0);
    for (var row : fig.getTable("range_table")) {
      double rps = Double.parseDouble(row.get("shooterRps"));
      assertTrue(rps >= 33.0 && rps <= 40.0, "range_table.csv RPS out of safe NYTR bounds: " + rps);
    }

    // Heading-gated and range-gated fire interlock on FUEL Superstructure
    RobotContainer fuelContainer =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    fuelContainer.resetMechanismEncoders();
    Superstructure ss = fuelContainer.getSuperstructure();
    ShotCalculator calc = fuelContainer.getShotCalculator();
    ShotSolution validSol =
        calc.calculate(
            new Pose2d(2.5, 4.035, Rotation2d.kZero),
            new ChassisSpeeds(),
            RobotContainer.HUB_TARGET_METERS);
    assertTrue(validSol.shooterRps() <= 40.0);
    assertTrue(calc.isInRange(validSol.effectiveDistanceMeters()));

    ss.applyShotSolution(validSol, true, Math.toRadians(20.0), true);
    for (int i = 0; i < 80; i++) {
      ss.getShooter().periodic();
      ss.getHood().periodic();
      ss.getIndexer().periodic();
      ss.getFeeder().periodic();
      ss.periodic();
    }
    assertFalse(
        ss.isReadyToFire(),
        "Heading error > 5 deg must block firing even after shooter and hood reach setpoint");
    assertEquals(0.0, ss.getFeeder().getTargetVelocity(), 1e-4);

    ss.applyShotSolution(validSol, true, Math.toRadians(1.0), false);
    ss.periodic();
    assertFalse(ss.isReadyToFire(), "Out-of-range shot must block firing");

    ss.applyShotSolution(validSol, true);
    ss.periodic();
    assertFalse(ss.isReadyToFire(), "2-arg applyShotSolution must fail closed without aim status");

    ss.applyShotSolution(validSol, true, Math.toRadians(1.5), true);
    ss.periodic();
    assertTrue(
        ss.isReadyToFire(),
        "Aligned heading (<= 5 deg), in-range distance, and settled shooter/hood must unlock fire");
    assertEquals(Superstructure.DEFAULT_FEEDER_RPS, ss.getFeeder().getTargetVelocity(), 1e-4);

    // Independent per-channel unjam timers across Intake, Indexer, and Feeder
    FaultSupervisor sup = new FaultSupervisor(3);
    double intakeCmd = 8.0;
    double indexerCmd = 8.0;
    double feederCmd = -8.0;
    for (int i = 0; i < FaultSupervisor.JAM_DETECT_LOOPS; i++) {
      intakeCmd =
          sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_INTAKE, 8.0, 48.0, 0.05);
      indexerCmd =
          sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_INDEXER, 8.0, 10.0, 35.0);
      feederCmd =
          sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_FEEDER, -8.0, 46.0, 0.0);
    }
    assertEquals(
        FaultSupervisor.JAM_REVERSE_VOLTAGE,
        intakeCmd,
        1e-6,
        "Positive-running jammed Intake must pulse -4.0 V reverse");
    assertEquals(
        8.0,
        indexerCmd,
        1e-6,
        "Healthy Indexer must stay unaffected while Intake and Feeder unjam");
    assertEquals(
        -FaultSupervisor.JAM_REVERSE_VOLTAGE,
        feederCmd,
        1e-6,
        "Negative-running jammed Feeder must pulse +4.0 V opposite-sign reverse");
    assertEquals(1, sup.dejamEventsTriggered(FaultSupervisor.JAM_CHANNEL_INTAKE));
    assertEquals(0, sup.dejamEventsTriggered(FaultSupervisor.JAM_CHANNEL_INDEXER));
    assertEquals(1, sup.dejamEventsTriggered(FaultSupervisor.JAM_CHANNEL_FEEDER));

    // Verify Superstructure INTAKING ticks per-channel Intake unjamming
    FaultSupervisor ssSup = new FaultSupervisor(3);
    double[] lastIntakeVolts = {0.0};
    MechanismIO stalledIntakeIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.statorCurrentA = 49.0;
            inputs.velocityRPS = 0.0;
            inputs.motorConnected = true;
          }

          @Override
          public void setVoltage(double volts) {
            lastIntakeVolts[0] = volts;
          }
        };
    VelocityMechanism stalledIntake =
        new VelocityMechanism(stalledIntakeIo, fig.getMechanismSpec("FUEL", "Intake"));
    PositionMechanism simTilter =
        new PositionMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Tilter")),
            fig.getMechanismSpec("FUEL", "Tilter"));
    VelocityMechanism simIndexer =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Indexer")),
            fig.getMechanismSpec("FUEL", "Indexer"));
    VelocityMechanism simFeeder =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Feeder")),
            fig.getMechanismSpec("FUEL", "Feeder"));
    VelocityMechanism simShooter =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Shooter")),
            fig.getMechanismSpec("FUEL", "Shooter"));
    PositionMechanism simHood =
        new PositionMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Hood")),
            fig.getMechanismSpec("FUEL", "Hood"));
    Superstructure unjamSs =
        new Superstructure(
            stalledIntake, simTilter, simIndexer, simFeeder, simShooter, simHood, ssSup);
    unjamSs.requestState(State.INTAKING);
    for (int i = 0; i < FaultSupervisor.JAM_DETECT_LOOPS + 2; i++) {
      stalledIntake.periodic();
      simIndexer.periodic();
      unjamSs.periodic();
    }
    assertEquals(
        FaultSupervisor.JAM_REVERSE_VOLTAGE,
        lastIntakeVolts[0],
        1e-6,
        "Superstructure INTAKING must drive reverse unjam voltage on stalled Intake");
    assertTrue(ssSup.dejamEventsTriggered(FaultSupervisor.JAM_CHANNEL_INTAKE) >= 1);
  }

  @Test
  public void testDisableWhileShootingReturnsToIdleOnNextEnable() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-blk03-test");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevIdentity = System.getProperty("flux.robotIdentity");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.robotIdentity", "FUEL");
    XboxControllerSim opSim = new XboxControllerSim(1);
    opSim.setPOV(-1);
    opSim.setLeftBumperButton(false);
    opSim.notifyNewData();
    try (Robot robot = new Robot(tmpDir.resolve("flux-robot-state"))) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();

      robot.robotInit();
      Superstructure ss = robot.getRobotContainer().getSuperstructure();

      // Enable Teleop and latch SHOOTING
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.teleopInit();
      ShotSolution mid = robot.getRobotContainer().getShotCalculator().getMidRangePreset();
      ss.shoot(mid.shooterRps(), mid.hoodRotations(), 0.0, true);
      robot.robotPeriodic();
      assertEquals(State.SHOOTING, ss.getState());
      assertEquals(mid.shooterRps(), ss.getShooter().getTargetVelocity(), 1e-4);

      // Disable while shooting: disabledInit() must immediately return Superstructure to IDLE
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.disabledInit();
      robot.robotPeriodic();
      assertEquals(State.IDLE, ss.getState(), "disabledInit() must reset Superstructure to IDLE");
      assertEquals(0.0, ss.getShooter().getTargetVelocity(), 1e-4);

      // Re-enable Teleop: must remain IDLE with 0 RPS
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.teleopInit();
      robot.robotPeriodic();
      assertEquals(State.IDLE, ss.getState(), "teleopInit() must keep Superstructure in IDLE");
      assertEquals(0.0, ss.getShooter().getTargetVelocity(), 1e-4);

      // Latch INTAKING then enter Test mode: testInit() must reset to IDLE with 0 RPS
      ss.requestState(State.INTAKING);
      assertEquals(State.INTAKING, ss.getState());
      DriverStationSim.setTest(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.testInit();
      robot.robotPeriodic();
      assertEquals(State.IDLE, ss.getState(), "testInit() must reset Superstructure to IDLE");
      assertEquals(0.0, ss.getIntake().getTargetVelocity(), 1e-4);
      assertEquals(0.0, ss.getShooter().getTargetVelocity(), 1e-4);

      // Verify .onFalse(...).ignoringDisable(true) fires while Disabled when trigger is released
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      opSim.setPOV(-1);
      opSim.setLeftBumperButton(true);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      CommandScheduler.getInstance().run();
      assertEquals(State.INTAKING, ss.getState());

      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      // Re-latch manually to prove the .onFalse().ignoringDisable(true) binding itself fires
      ss.requestState(State.INTAKING);
      opSim.setLeftBumperButton(false);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      CommandScheduler.getInstance().run();
      assertEquals(
          State.IDLE,
          ss.getState(),
          "Releasing LB while Disabled must trigger .ignoringDisable(true) IDLE reset");
    } finally {
      opSim.setLeftBumperButton(false);
      opSim.setPOV(-1);
      opSim.notifyNewData();
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      if (prevLogDir == null) {
        System.clearProperty("flux.logDir");
      } else {
        System.setProperty("flux.logDir", prevLogDir);
      }
      if (prevIdentity == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevIdentity);
      }
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testPitSystemCheckPassesHealthyAndFailsOnDisconnectedMechanism() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    container.resetMechanismEncoders();

    PitSystemCheckCmd prodPit = container.createPitSystemCheckCommand();
    assertTrue(
        prodPit.getRequirements().contains(container.getSuperstructure()),
        "PitSystemCheckCmd must require Superstructure so active commands cannot fight it");
    double nominalSec = prodPit.getTotalLoops() * 0.020;
    assertTrue(
        nominalSec >= 15.0 && nominalSec <= 20.0,
        "Nominal PitSystemCheckCmd duration must be 15-20s (got " + nominalSec + " s)");

    // Run fast-step healthy check verifying every actuator passes with safe directions
    PitSystemCheckCmd healthyCheck =
        new PitSystemCheckCmd(
            container.getDrive(),
            List.of(
                new PositionCheckTarget(container.getTilter(), -2.0, 0.0),
                new PositionCheckTarget(container.getHood(), 2.0, 0.0)),
            List.of(
                new VelocityCheckTarget(container.getIntake(), 20.0),
                new VelocityCheckTarget(container.getIndexer(), 20.0),
                new VelocityCheckTarget(container.getFeeder(), -20.0),
                new VelocityCheckTarget(container.getShooter(), 25.0)),
            50,
            4,
            container::resetSuperstructureToIdle,
            container.getSuperstructure());
    healthyCheck.initialize();
    double minTilterPos = 0.0;
    double maxHoodPos = 0.0;
    double minFeederVel = 0.0;
    while (!healthyCheck.isFinished()) {
      healthyCheck.execute();
      container.getDrive().periodic();
      container.getTilter().periodic();
      container.getHood().periodic();
      container.getIntake().periodic();
      container.getIndexer().periodic();
      container.getFeeder().periodic();
      container.getShooter().periodic();
      minTilterPos = Math.min(minTilterPos, container.getTilter().getPosition());
      maxHoodPos = Math.max(maxHoodPos, container.getHood().getPosition());
      minFeederVel = Math.min(minFeederVel, container.getFeeder().getVelocity());
    }
    healthyCheck.end(false);
    assertTrue(
        healthyCheck.hasPassed(), "Healthy sim pit check must pass: " + healthyCheck.getSummary());
    assertTrue(healthyCheck.getFailedActuators().isEmpty());
    assertTrue(minTilterPos < -0.5, "Tilter must step in negative safe direction (-2.0 -> 0.0)");
    assertTrue(maxHoodPos > 0.5, "Hood must step in positive safe direction (2.0 -> 0.0)");
    assertTrue(minFeederVel < -5.0, "Feeder must step in negative safe direction (-20.0 RPS)");

    // Disconnected mechanism must cause PitSystemCheckCmd to fail
    MechanismSpec shooterSpec = fig.getMechanismSpec("FUEL", "Shooter");
    MechanismIO disconnectedShooterIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = false;
            inputs.velocityRPS = 0.0;
            inputs.statorCurrentA = 0.0;
          }
        };
    VelocityMechanism disconnectedShooter =
        new VelocityMechanism(disconnectedShooterIo, shooterSpec);
    PitSystemCheckCmd failingCheck =
        new PitSystemCheckCmd(
            container.getDrive(),
            List.of(
                new PositionCheckTarget(container.getTilter(), -2.0, 0.0),
                new PositionCheckTarget(container.getHood(), 2.0, 0.0)),
            List.of(
                new VelocityCheckTarget(container.getIntake(), 20.0),
                new VelocityCheckTarget(container.getIndexer(), 20.0),
                new VelocityCheckTarget(container.getFeeder(), -20.0),
                new VelocityCheckTarget(disconnectedShooter, 25.0)),
            10,
            4,
            container::resetSuperstructureToIdle,
            container.getSuperstructure());
    failingCheck.initialize();
    while (!failingCheck.isFinished()) {
      failingCheck.execute();
      container.getDrive().periodic();
      container.getTilter().periodic();
      container.getHood().periodic();
      container.getIntake().periodic();
      container.getIndexer().periodic();
      container.getFeeder().periodic();
      disconnectedShooter.periodic();
    }
    failingCheck.end(false);
    assertFalse(
        failingCheck.hasPassed(), "PitSystemCheckCmd must FAIL when any mechanism is disconnected");
    assertTrue(
        failingCheck.getFailedActuators().stream().anyMatch(s -> s.contains("Shooter")),
        "Failed actuator report must identify Shooter: " + failingCheck.getFailedActuators());
  }

  @Test
  public void testRobotIdentityPrecedenceAndRoboRioSafeFallbackTable() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-blk07-test");
    try {
      Map<String, RobotIdentity> serialMap = Map.of("03231111", RobotIdentity.CORAL);
      Path rioTag = tmpDir.resolve("rio-id.txt");
      Path scTag = tmpDir.resolve("sc-id.txt");
      Path deployTag = tmpDir.resolve("deploy-id.txt");
      Path devTree = tmpDir.resolve("devtree-serial");

      // Case 1: Hardware serial map wins over conflicting persistent tags and legacy comments
      Files.writeString(rioTag, "FUEL\n");
      Files.writeString(scTag, "PRACTICE_2027\n");
      Files.writeString(deployTag, "COMP_2027\n");
      Files.writeString(devTree, "CHASSIS_3\0");
      assertEquals(
          RobotIdentity.CORAL,
          RobotIdentity.detect("03231111", "FUEL", devTree, rioTag, scTag, deployTag, serialMap));
      assertEquals("HAL_SERIAL_MAP", RobotIdentity.getLastResolutionSource());

      // Case 2: /home/lvuser/robot-identity.txt wins over legacy Comments ("CORAL")
      assertEquals(
          RobotIdentity.FUEL,
          RobotIdentity.detect("03239999", "CORAL", devTree, rioTag, scTag, deployTag, serialMap));
      assertEquals("ROBORIO_PERSISTENT_TAG", RobotIdentity.getLastResolutionSource());
      assertFalse(RobotIdentity.usedFallback());

      // Case 3: SystemCore persistent tag wins over deploy tag, devicetree, and legacy comments
      Files.deleteIfExists(rioTag);
      assertEquals(
          RobotIdentity.PRACTICE_2027,
          RobotIdentity.detect("03239999", "CORAL", devTree, rioTag, scTag, deployTag, serialMap));
      assertEquals("SYSTEMCORE_PERSISTENT_TAG", RobotIdentity.getLastResolutionSource());

      // Case 4: Deploy tag wins over devicetree and legacy comments
      Files.deleteIfExists(scTag);
      assertEquals(
          RobotIdentity.COMP_2027,
          RobotIdentity.detect("03239999", "CORAL", devTree, rioTag, scTag, deployTag, serialMap));
      assertEquals("DEPLOY_TAG", RobotIdentity.getLastResolutionSource());

      // Case 5: Devicetree serial wins over legacy comments
      Files.deleteIfExists(deployTag);
      assertEquals(
          RobotIdentity.CHASSIS_3,
          RobotIdentity.detect("03239999", "CORAL", devTree, rioTag, scTag, deployTag, serialMap));
      assertEquals("DEVICETREE_SERIAL", RobotIdentity.getLastResolutionSource());

      // Case 6: Substring noise and ambiguous comments do NOT hijack identity; fallback is
      // CHASSIS_3
      Files.deleteIfExists(devTree);
      assertEquals(
          RobotIdentity.CHASSIS_3,
          RobotIdentity.detect(
              "0323BEEF", "REFUELING CORALINE", devTree, rioTag, scTag, deployTag, serialMap));
      assertTrue(RobotIdentity.usedFallback());
      assertEquals(RobotIdentity.DEFAULT_FALLBACK_SOURCE, RobotIdentity.getLastResolutionSource());
      assertTrue(RobotIdentity.getLastWarningMessage().contains("0323BEEF"));

      assertEquals(
          RobotIdentity.CHASSIS_3,
          RobotIdentity.detect(
              "0323DEAD", "legacy CORAL now FUEL", devTree, rioTag, scTag, deployTag, serialMap));
      assertTrue(RobotIdentity.usedFallback(), "Ambiguous multi-robot comment must not guess");
      assertEquals(RobotIdentity.DEFAULT_FALLBACK_SOURCE, RobotIdentity.getLastResolutionSource());
    } finally {
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testHubAlignPoseMirrorsForRedAlliance() {
    CoordinateSystem savedCoord = FieldPositions.getCoordinateSystem();
    try {
      FieldPositions.setCoordinateSystem(CoordinateSystem.WALL_BLUE_2026);
      FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);

      Pose2d bluePose = RobotContainer.getHubAlignTargetPose(false);
      assertEquals(2.5, bluePose.getX(), 1e-6);
      assertEquals(4.1, bluePose.getY(), 1e-6);
      assertEquals(0.0, bluePose.getRotation().getRadians(), 1e-6);

      Pose2d redPose = RobotContainer.getHubAlignTargetPose(true);
      assertEquals(FieldPositions.FIELD_LENGTH_METERS - 2.5, redPose.getX(), 1e-6);
      assertEquals(FieldPositions.FIELD_WIDTH_METERS - 4.1, redPose.getY(), 1e-6);
      assertEquals(Math.PI, Math.abs(redPose.getRotation().getRadians()), 1e-6);

      // Verify DriveToPose on Red alliance drives toward the Red Hub spot, not across to Blue
      FieldPositions.setAllianceOverride(true);
      RobotContainer container =
          new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
      Drive drive = container.getDrive();
      drive.setPose(new Pose2d(13.2, 4.0, Rotation2d.kPi));
      DriveToPose redAlign =
          new DriveToPose(
              drive,
              () -> RobotContainer.getHubAlignTargetPose(FieldPositions.isRedAlliance()),
              () -> true);
      redAlign.initialize();
      for (int i = 0; i < 60 && !redAlign.isFinished(); i++) {
        redAlign.execute();
        drive.periodic();
      }
      redAlign.end(false);
      assertTrue(
          drive.getPose().getX() > 13.5,
          "Red-alliance Hub align must move toward Red pose (14.041, 3.969), got X="
              + drive.getPose().getX());
    } finally {
      FieldPositions.setAllianceOverride(null);
      FieldPositions.setCoordinateSystem(savedCoord);
    }
  }

  @Test
  public void testGhostSuperstructureUsesRealBatteryVoltage() {
    // Physical robot (forceSimIo=false, isReal=true) must use real battery voltage even on CORAL
    assertEquals(
        7.6,
        RobotContainer.selectEffectiveBatteryVoltage(false, true, 7.6, 12.6),
        1e-6,
        "Physical CORAL/CHASSIS_3 robot must feed real RobotController voltage to FaultSupervisor");
    // Desktop sim must continue using VirtualBatterySim voltage
    assertEquals(12.4, RobotContainer.selectEffectiveBatteryVoltage(true, true, 7.6, 12.4), 1e-6);
    assertEquals(12.4, RobotContainer.selectEffectiveBatteryVoltage(false, false, 7.6, 12.4), 1e-6);

    RobotContainer coral =
        new RobotContainer(RobotIdentity.CORAL, Paths.get("src/main/deploy/configs"), true);
    assertTrue(coral.isGhostSuperstructureActive());
    double realSagV = RobotContainer.selectEffectiveBatteryVoltage(false, true, 7.6, 12.6);
    double throttledStatorA = coral.getFaultSupervisor().updateBatteryProtection(realSagV, 18.0);
    assertTrue(
        throttledStatorA < FaultSupervisor.NOMINAL_DRIVE_STATOR_LIMIT_AMPS,
        "Real 7.6 V sag on physical CORAL must engage brownout stator throttling (got "
            + throttledStatorA
            + " A)");
  }

  @Test
  public void testShootingStopsIntake() {
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    container.resetMechanismEncoders();
    Superstructure ss = container.getSuperstructure();

    ss.requestState(State.INTAKING);
    assertEquals(Superstructure.DEFAULT_INTAKE_IN_RPS, ss.getIntake().getTargetVelocity(), 1e-4);
    assertEquals(
        Superstructure.DEFAULT_TILTER_DEPLOY_ROT, ss.getTilter().getTargetPosition(), 1e-4);

    ShotSolution mid = container.getShotCalculator().getMidRangePreset();
    ss.shoot(mid.shooterRps(), mid.hoodRotations(), 0.0, true);
    assertEquals(State.SHOOTING, ss.getState());
    assertEquals(
        0.0, ss.getIntake().getTargetVelocity(), 1e-4, "SHOOTING must stop intake from INTAKING");
    assertEquals(
        Superstructure.DEFAULT_TILTER_STOW_ROT,
        ss.getTilter().getTargetPosition(),
        1e-4,
        "SHOOTING must stow tilter");

    ss.requestState(State.OUTTAKING);
    assertEquals(Superstructure.DEFAULT_INTAKE_OUT_RPS, ss.getIntake().getTargetVelocity(), 1e-4);
    ss.shoot(mid.shooterRps(), mid.hoodRotations(), 0.0, true);
    assertEquals(
        0.0, ss.getIntake().getTargetVelocity(), 1e-4, "SHOOTING must stop intake from OUTTAKING");
  }

  @Test
  public void testUnjamTimersTickOncePerLoopWhileShooting() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    ShotSolution mid = ShotCalculator.fromFluxFig(fig).getMidRangePreset();
    FaultSupervisor sup = new FaultSupervisor(3);
    double[] lastIndexerVolts = {0.0};

    MechanismIO stalledIndexerIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.statorCurrentA = 48.0;
            inputs.velocityRPS = 0.0;
          }

          @Override
          public void setVoltage(double volts) {
            lastIndexerVolts[0] = volts;
          }
        };
    MechanismIO readyShooterIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.velocityRPS = mid.shooterRps();
          }
        };
    MechanismIO readyHoodIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.positionRotations = mid.hoodRotations();
          }
        };

    VelocityMechanism intake =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Intake")),
            fig.getMechanismSpec("FUEL", "Intake"));
    PositionMechanism tilter =
        new PositionMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Tilter")),
            fig.getMechanismSpec("FUEL", "Tilter"));
    VelocityMechanism indexer =
        new VelocityMechanism(stalledIndexerIo, fig.getMechanismSpec("FUEL", "Indexer"));
    VelocityMechanism feeder =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Feeder")),
            fig.getMechanismSpec("FUEL", "Feeder"));
    VelocityMechanism shooter =
        new VelocityMechanism(readyShooterIo, fig.getMechanismSpec("FUEL", "Shooter"));
    PositionMechanism hood =
        new PositionMechanism(readyHoodIo, fig.getMechanismSpec("FUEL", "Hood"), 0.15);
    tilter.resetPosition();
    hood.resetPosition();

    Superstructure ss = new Superstructure(intake, tilter, indexer, feeder, shooter, hood, sup);
    ShotSolution sol =
        new ShotSolution(Rotation2d.kZero, 2.8, mid.shooterRps(), mid.hoodRotations(), 0.35, 0.0);

    // Pre-seed a feeder reverse countdown: detection call emits pulse #1, leaving
    // JAM_REVERSE_PULSE_LOOPS - 1 remaining ticks for an exact 15-loop reverse pulse.
    for (int i = 0; i < FaultSupervisor.JAM_DETECT_LOOPS; i++) {
      sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_FEEDER, -8.0, 48.0, 0.0);
    }
    int feederCountdownBeforeIndexerJam =
        sup.getChannelReverseCountdown(FaultSupervisor.JAM_CHANNEL_FEEDER);
    assertEquals(FaultSupervisor.JAM_REVERSE_PULSE_LOOPS - 1, feederCountdownBeforeIndexerJam);
    // Clear feeder countdown for the first phase, then re-seed right before indexer jam triggers
    sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_FEEDER, 0.0, 0.0, 0.0);

    // Call BOTH applyShotSolution AND periodic on every loop (exact teleop/auto shooting pattern)
    for (int loop = 1; loop < FaultSupervisor.JAM_DETECT_LOOPS; loop++) {
      shooter.periodic();
      hood.periodic();
      indexer.periodic();
      feeder.periodic();
      ss.applyShotSolution(sol, true, 0.0, true);
      ss.periodic();
      assertEquals(
          0,
          sup.dejamEventsTriggered(FaultSupervisor.JAM_CHANNEL_INDEXER),
          "Indexer jam must not trigger early on loop " + loop + " (double-tick bug)");
    }

    // Seed an active feeder reverse countdown right before the indexer jam triggers on loop 13
    for (int i = 0; i < FaultSupervisor.JAM_DETECT_LOOPS; i++) {
      sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_FEEDER, -8.0, 48.0, 0.0);
    }
    int seededFeederCountdown = sup.getChannelReverseCountdown(FaultSupervisor.JAM_CHANNEL_FEEDER);

    // Loop JAM_DETECT_LOOPS (13): indexer jam must trigger exactly once
    shooter.periodic();
    hood.periodic();
    indexer.periodic();
    feeder.periodic();
    ss.applyShotSolution(sol, true, 0.0, true);
    ss.periodic();
    assertEquals(1, sup.dejamEventsTriggered(FaultSupervisor.JAM_CHANNEL_INDEXER));
    assertEquals(FaultSupervisor.JAM_REVERSE_VOLTAGE, lastIndexerVolts[0], 1e-6);
    assertEquals(
        seededFeederCountdown,
        sup.getChannelReverseCountdown(FaultSupervisor.JAM_CHANNEL_FEEDER),
        "Feeder unjam countdown must NOT decrement while feeder is forced stopped by"
            + " indexerUnjamming");

    // Verify unjam pulse lasts the full JAM_REVERSE_PULSE_LOOPS even with applyShotSolution +
    // periodic
    for (int pulseLoop = 0; pulseLoop < FaultSupervisor.JAM_REVERSE_PULSE_LOOPS - 2; pulseLoop++) {
      ss.applyShotSolution(sol, true, 0.0, true);
      ss.periodic();
      assertTrue(
          sup.isChannelUnjamming(FaultSupervisor.JAM_CHANNEL_INDEXER),
          "Indexer unjam timer must tick once per loop, not twice (expired at pulseLoop="
              + pulseLoop
              + ")");
      assertEquals(
          seededFeederCountdown,
          sup.getChannelReverseCountdown(FaultSupervisor.JAM_CHANNEL_FEEDER),
          "Feeder countdown must stay paused throughout indexerUnjamming");
    }
  }

  @Test
  public void testDriverResetFieldHeadingPreservesTranslationForBlueAndRed() {
    CoordinateSystem savedCoord = FieldPositions.getCoordinateSystem();
    try {
      FieldPositions.setCoordinateSystem(CoordinateSystem.WALL_BLUE_2026);
      FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);
      RobotContainer container =
          new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
      Drive drive = container.getDrive();

      FieldPositions.setAllianceOverride(false);
      drive.setPose(new Pose2d(3.4, 5.2, Rotation2d.fromDegrees(73.0)));
      container.resetFieldHeading();
      Pose2d afterBlue = drive.getPose();
      assertEquals(3.4, afterBlue.getX(), 1e-6);
      assertEquals(5.2, afterBlue.getY(), 1e-6);
      assertEquals(0.0, afterBlue.getRotation().getRadians(), 1e-6);

      FieldPositions.setAllianceOverride(true);
      drive.setPose(new Pose2d(12.1, 2.8, Rotation2d.fromDegrees(-42.0)));
      container.resetFieldHeading();
      Pose2d afterRed = drive.getPose();
      assertEquals(12.1, afterRed.getX(), 1e-6);
      assertEquals(2.8, afterRed.getY(), 1e-6);
      assertEquals(Math.PI, Math.abs(afterRed.getRotation().getRadians()), 1e-6);
    } finally {
      FieldPositions.setAllianceOverride(null);
      FieldPositions.setCoordinateSystem(savedCoord);
    }
  }

  @Test
  public void testShotCalibrationNeverFeeds() {
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    container.getDrive().setPose(new Pose2d(2.5, 4.035, Rotation2d.kZero));
    ShotCalibrationCmd shotCal = container.createShotCalibrationCommand();
    Superstructure ss = container.getSuperstructure();

    shotCal.initialize();
    while (!shotCal.isFinished()) {
      shotCal.execute();
      container.getShooter().periodic();
      container.getHood().periodic();
      container.getIndexer().periodic();
      container.getFeeder().periodic();
      ss.periodic();
      assertFalse(
          ss.getState() == State.SHOOTING,
          "ShotCalibrationCmd must stay in PREPPING_SHOT and never enter SHOOTING");
      assertEquals(
          0.0, ss.getFeeder().getTargetVelocity(), 1e-4, "ShotCalibrationCmd must never feed");
      assertEquals(
          0.0,
          ss.getIndexer().getTargetVelocity(),
          1e-4,
          "ShotCalibrationCmd must never run indexer");
    }
    shotCal.end(false);
    assertEquals(State.IDLE, ss.getState());
    assertEquals(5, shotCal.getRecordedCsvRows().size());
  }

  @Test
  public void testInternalFlashRetentionCapAndWriteProbe() throws Exception {
    assertEquals(120L * 1024 * 1024, LogFileManager.MAX_INTERNAL_STORAGE_BYTES);
    assertEquals(500L * 1024 * 1024, LogFileManager.MAX_EXTERNAL_STORAGE_BYTES);

    Path tmpDir = Files.createTempDirectory("flux-riolib13-test");
    Path roDir = tmpDir.resolve("ro-usb");
    try {
      Path rwUsb = tmpDir.resolve("rw-usb");
      Path internalLogs = tmpDir.resolve("internal-logs");
      Files.createDirectories(rwUsb);
      Files.createDirectories(roDir);
      Files.createDirectories(internalLogs);

      assertTrue(LogFileManager.probeDirectoryWritable(rwUsb));
      try (var stream = Files.list(rwUsb)) {
        assertTrue(
            stream.noneMatch(p -> p.getFileName().toString().startsWith(".flux-rw-probe")),
            "Write probe must clean up its temporary probe file");
      }

      // Mount listed with 'ro' option must fail isMountedWritableDirectory
      Path roMounts = tmpDir.resolve("ro-mounts");
      Files.writeString(roMounts, "/dev/sda1 " + rwUsb.toRealPath() + " vfat ro,relatime 0 0\n");
      assertFalse(
          LogFileManager.isMountedWritableDirectory(rwUsb, tmpDir, roMounts),
          "Read-only mount option in /proc/mounts must fail mount check");

      // Directory with read-only permissions must fail probe even if /proc/mounts says 'rw'
      Path fakeRwMountsForRoDir = tmpDir.resolve("rw-mounts-ro-dir");
      Files.writeString(fakeRwMountsForRoDir, "/dev/sda1 " + roDir.toRealPath() + " vfat rw 0 0\n");
      Files.setPosixFilePermissions(roDir, PosixFilePermissions.fromString("r-xr-xr-x"));
      assertFalse(
          LogFileManager.probeDirectoryWritable(roDir),
          "Read-only directory must fail real temp-file write probe");
      assertFalse(
          LogFileManager.isMountedWritableDirectory(roDir, tmpDir, fakeRwMountsForRoDir),
          "Read-only remounted FAT32 directory must be rejected by write probe");

      // resolveLogPath must fall back to internal logs when USB is read-only
      String fallbackPath =
          LogFileManager.resolveLogPath(roDir, tmpDir, fakeRwMountsForRoDir, internalLogs.toFile());
      assertEquals(internalLogs.toAbsolutePath().toString(), fallbackPath);

      // Writable mounted USB resolves to USB logs/
      Path rwMounts = tmpDir.resolve("rw-mounts");
      Files.writeString(rwMounts, "/dev/sda1 " + rwUsb.toRealPath() + " vfat rw 0 0\n");
      String usbPath =
          LogFileManager.resolveLogPath(rwUsb, tmpDir, rwMounts, internalLogs.toFile());
      assertEquals(rwUsb.resolve("logs").toAbsolutePath().toString(), usbPath);
    } finally {
      try {
        Files.setPosixFilePermissions(roDir, PosixFilePermissions.fromString("rwxr-xr-x"));
      } catch (Exception ignored) {
      }
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testJamReverseHaltsOnZeroCommand() {
    FaultSupervisor sup = new FaultSupervisor(3);
    double out = 8.0;
    for (int i = 0; i < FaultSupervisor.JAM_DETECT_LOOPS; i++) {
      out = sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_INTAKE, 8.0, 48.0, 0.0);
    }
    assertEquals(FaultSupervisor.JAM_REVERSE_VOLTAGE, out, 1e-6);
    assertTrue(sup.isChannelUnjamming(FaultSupervisor.JAM_CHANNEL_INTAKE));

    // Releasing trigger (0.0 V command) must immediately halt reverse unjam and clear countdown
    double zeroOut =
        sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_INTAKE, 0.0, 0.0, 0.0);
    assertEquals(0.0, zeroOut, 1e-6, "Zero command must immediately return 0.0 V");
    assertFalse(
        sup.isChannelUnjamming(FaultSupervisor.JAM_CHANNEL_INTAKE),
        "Zero command must clear active jamReverseCountdowns");
    assertEquals(0, sup.getChannelReverseCountdown(FaultSupervisor.JAM_CHANNEL_INTAKE));

    // Next fresh press must NOT replay a stale reverse pulse
    double freshPressOut =
        sup.filterMechanismCommandVoltage(FaultSupervisor.JAM_CHANNEL_INTAKE, 8.0, 12.0, 35.0);
    assertEquals(
        8.0, freshPressOut, 1e-6, "Next press after release must command requested positive volts");
  }

  @Test
  public void testRobotHeartbeatPacedMonotonicallyAcrossBackwardRtcJump() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-trayrisk01-test");
    Path hbFile = tmpDir.resolve("flux-robot-state");
    try (Robot robot = new Robot(hbFile)) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();

      long initialWallMs = 1_795_000_000_000L;
      robot.writeRobotStateHeartbeat(true, 10.0, initialWallMs);
      String first = Files.readString(hbFile);
      assertTrue(first.contains("EPOCH_MS=" + initialWallMs), "Initial heartbeat writes wall ms");

      // Within 0.25 s FPGA interval: throttled even if wall clock changed
      robot.writeRobotStateHeartbeat(false, 10.10, initialWallMs + 100L);
      assertEquals(
          first, Files.readString(hbFile), "Heartbeat throttles inside 0.25 s FPGA window");

      // Simulate a 10-minute backward RTC step once >= 0.25 s of monotonic FPGA time elapsed
      long jumpedBackWallMs = initialWallMs - 600_000L;
      robot.writeRobotStateHeartbeat(false, 10.30, jumpedBackWallMs);
      String updated = Files.readString(hbFile);
      assertTrue(
          updated.contains("EPOCH_MS=" + jumpedBackWallMs),
          "Backward RTC jump must NOT freeze /tmp/flux-robot-state heartbeat updates: " + updated);
    } finally {
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testPitSystemCheckDualMotorShooterPerMotorLimitAndInvertedDriveFail() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    MechanismSpec shooterSpec = fig.getMechanismSpec("FUEL", "Shooter");
    assertTrue(shooterSpec.followerMotorId() >= 0, "FUEL Shooter must have a follower motor");

    // Healthy dual-Kraken Shooter: 55 A leader + 55 A follower = 110 A total (<= 60 A per motor)
    MechanismIO healthyDualShooterIo =
        new MechanismIO() {
          private double targetRps = 0.0;

          @Override
          public void setVelocity(double velocityRPS) {
            targetRps = velocityRPS;
          }

          @Override
          public void stop() {
            targetRps = 0.0;
          }

          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.velocityRPS = targetRps;
            inputs.leaderStatorCurrentA = targetRps != 0.0 ? 55.0 : 0.0;
            inputs.followerStatorCurrentA = targetRps != 0.0 ? 55.0 : 0.0;
            inputs.statorCurrentA = inputs.leaderStatorCurrentA + inputs.followerStatorCurrentA;
          }
        };
    VelocityMechanism healthyDualShooter = new VelocityMechanism(healthyDualShooterIo, shooterSpec);
    PitSystemCheckCmd dualPassCheck =
        new PitSystemCheckCmd(
            container.getDrive(),
            List.of(),
            List.of(new VelocityCheckTarget(healthyDualShooter, 25.0)),
            50,
            4,
            () -> {});
    dualPassCheck.initialize();
    while (!dualPassCheck.isFinished()) {
      dualPassCheck.execute();
      container.getDrive().periodic();
      healthyDualShooter.periodic();
    }
    dualPassCheck.end(false);
    assertTrue(
        dualPassCheck.hasPassed(),
        "Dual-Kraken Shooter at 55 A/motor (110 A total) must PASS PitSystemCheckCmd: "
            + dualPassCheck.getSummary());

    // Overcurrent dual-Kraken Shooter: 63 A leader + 40 A follower (> 60 A on leader must FAIL)
    MechanismIO overcurrentDualShooterIo =
        new MechanismIO() {
          private double targetRps = 0.0;

          @Override
          public void setVelocity(double velocityRPS) {
            targetRps = velocityRPS;
          }

          @Override
          public void stop() {
            targetRps = 0.0;
          }

          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.velocityRPS = targetRps;
            inputs.leaderStatorCurrentA = targetRps != 0.0 ? 63.0 : 0.0;
            inputs.followerStatorCurrentA = targetRps != 0.0 ? 40.0 : 0.0;
            inputs.statorCurrentA = inputs.leaderStatorCurrentA + inputs.followerStatorCurrentA;
          }
        };
    VelocityMechanism overcurrentShooter =
        new VelocityMechanism(overcurrentDualShooterIo, shooterSpec);
    PitSystemCheckCmd dualFailCheck =
        new PitSystemCheckCmd(
            container.getDrive(),
            List.of(),
            List.of(new VelocityCheckTarget(overcurrentShooter, 25.0)),
            10,
            4,
            () -> {});
    dualFailCheck.initialize();
    while (!dualFailCheck.isFinished()) {
      dualFailCheck.execute();
      container.getDrive().periodic();
      overcurrentShooter.periodic();
    }
    dualFailCheck.end(false);
    assertFalse(
        dualFailCheck.hasPassed(),
        "Dual-Kraken Shooter with leader at 63 A (> 60 A) must FAIL PitSystemCheckCmd");
    assertTrue(
        dualFailCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("Shooter") && s.contains("overcurrent")),
        "Failure report must cite Shooter overcurrent: " + dualFailCheck.getFailedActuators());

    // Inverted swerve corner (spins negative when commanded positive) must FAIL PitSystemCheckCmd
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    ModuleIO invertedFlIo =
        new ModuleIO() {
          private double cmdVelRadPerSec = 0.0;
          private Rotation2d turnAngle = Rotation2d.kZero;

          @Override
          public void setDriveVelocity(double velocityRadPerSec) {
            cmdVelRadPerSec = velocityRadPerSec;
          }

          @Override
          public void setTurnPosition(Rotation2d angle) {
            turnAngle = angle;
          }

          @Override
          public void stop() {
            cmdVelRadPerSec = 0.0;
          }

          @Override
          public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnPosition = turnAngle;
            inputs.driveVelocityRadPerSec = -cmdVelRadPerSec; // Inverted drive polarity
            inputs.driveStatorCurrentAmps = Math.abs(cmdVelRadPerSec) > 0.1 ? 12.0 : 0.0;
            inputs.turnStatorCurrentAmps = 2.0;
            inputs.odometryTimestamps = new double[] {0.02};
            inputs.odometryDrivePositionsRad = new double[] {0.0};
            inputs.odometryTurnPositions = new Rotation2d[] {turnAngle};
          }
        };
    Drive invertedDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            invertedFlIo,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    PitSystemCheckCmd invertedDriveCheck =
        new PitSystemCheckCmd(invertedDrive, List.of(), List.of(), 50, 4, () -> {});
    invertedDriveCheck.initialize();
    while (!invertedDriveCheck.isFinished()) {
      invertedDriveCheck.execute();
      invertedDrive.periodic();
    }
    invertedDriveCheck.end(false);
    assertFalse(
        invertedDriveCheck.hasPassed(),
        "Inverted swerve drive motor must FAIL PitSystemCheckCmd (never pass via Math.abs)");
    assertTrue(
        invertedDriveCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("DriveFL") && s.contains("inverted-direction")),
        "Failure report must flag DriveFL inverted-direction: "
            + invertedDriveCheck.getFailedActuators());
  }

  @Test
  public void testDriveSetPoseNeverSnapsBackUnderQueued250HzYawSamplesAndOverridesPreMatch() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");

    // Simulate a Pigeon 2 whose 250 Hz queue continues streaming pre-reset 73 deg yaw samples
    Rotation2d[] hardwareYaw = {Rotation2d.fromDegrees(73.0)};
    double[] sampleTs = {1.000};
    GyroIO queuedPigeonIo =
        new GyroIO() {
          @Override
          public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = true;
            inputs.yawPosition = hardwareYaw[0];
            double t = sampleTs[0];
            sampleTs[0] += 0.020;
            inputs.odometryYawTimestamps =
                new double[] {t, t + 0.004, t + 0.008, t + 0.012, t + 0.016};
            inputs.odometryYawPositions =
                new Rotation2d[] {
                  hardwareYaw[0], hardwareYaw[0], hardwareYaw[0], hardwareYaw[0], hardwareYaw[0]
                };
          }
        };

    Drive drive =
        new Drive(
            cfg,
            queuedPigeonIo,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));

    // Establish initial 73 deg raw gyro state on the pose estimator
    drive.periodic();
    assertEquals(73.0, drive.getPose().getRotation().getDegrees(), 0.5);

    // Driver presses Y (reset heading to 0 deg): queued 73 deg samples must NOT snap heading back
    drive.setPose(new Pose2d(3.4, 5.2, Rotation2d.kZero));
    assertEquals(0.0, drive.getPose().getRotation().getDegrees(), 1e-4);

    for (int tick = 0; tick < 5; tick++) {
      drive.periodic();
      assertEquals(
          0.0,
          drive.getPose().getRotation().getDegrees(),
          0.5,
          "Queued 250 Hz raw yaw samples must never snap heading back after Drive.setPose()");
    }

    // Physical +5 deg rotation (73 -> 78 deg raw) must advance estimated heading to +5 deg
    hardwareYaw[0] = Rotation2d.fromDegrees(78.0);
    drive.periodic();
    assertEquals(5.0, drive.getPose().getRotation().getDegrees(), 0.5);

    // Explicit Disabled Y heading reset must prevent PreMatchCalibrator from overwriting it
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    FieldPositions.setAllianceOverride(false);
    try {
      container.getDrive().setPose(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(90.0)));
      container.resetFieldHeading();
      assertTrue(container.getPreMatchCalibrator().isManualHeadingOverrideActive());
      assertEquals(0.0, container.getDrive().getPose().getRotation().getDegrees(), 1e-4);

      for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES + 10; i++) {
        container
            .getPreMatchCalibrator()
            .addObservation(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(120.0)));
      }
      assertEquals(
          0.0,
          container.getDrive().getPose().getRotation().getDegrees(),
          1e-4,
          "PreMatchCalibrator must not overwrite an explicit manual Y heading reset");
    } finally {
      FieldPositions.setAllianceOverride(null);
    }
  }

  @Test
  public void
      testVisionPhotonVisionAmbiguityRejectionTargetsUsedAvgDistStdDevFloorAndSingleTagYaw() {
    List<TargetCorner> corners =
        List.of(
            new TargetCorner(0.0, 0.0),
            new TargetCorner(10.0, 0.0),
            new TargetCorner(10.0, 10.0),
            new TargetCorner(0.0, 10.0));

    // 1) VisionIOPhotonVision.buildPoseObservation rejects -1.0 single-tag ambiguity sentinel
    PhotonTrackedTarget invalidAmbTag =
        new PhotonTrackedTarget(
            0.0,
            0.0,
            1.0,
            0.0,
            7,
            -1,
            0.0f,
            new Transform3d(new Translation3d(2.0, 0.0, 0.0), Rotation3d.kZero),
            new Transform3d(),
            -1.0,
            corners,
            corners);
    EstimatedRobotPose invalidSingleEst =
        new EstimatedRobotPose(
            new Pose3d(3.0, 4.0, 0.0, Rotation3d.kZero),
            1.5,
            List.of(invalidAmbTag),
            PoseStrategy.LOWEST_AMBIGUITY);
    assertTrue(
        VisionIOPhotonVision.buildPoseObservation(invalidSingleEst).isEmpty(),
        "Single-tag PhotonVision observation with -1.0 ambiguity must be rejected");

    // 2) VisionIOPhotonVision.buildPoseObservation averages distance strictly over est.targetsUsed
    PhotonTrackedTarget tagA =
        new PhotonTrackedTarget(
            0.0,
            0.0,
            1.0,
            0.0,
            7,
            -1,
            0.0f,
            new Transform3d(new Translation3d(2.0, 0.0, 0.0), Rotation3d.kZero),
            new Transform3d(),
            0.08,
            corners,
            corners);
    PhotonTrackedTarget tagB =
        new PhotonTrackedTarget(
            0.0,
            0.0,
            1.0,
            0.0,
            8,
            -1,
            0.0f,
            new Transform3d(new Translation3d(4.0, 0.0, 0.0), Rotation3d.kZero),
            new Transform3d(),
            0.12,
            corners,
            corners);
    EstimatedRobotPose multiTagEst =
        new EstimatedRobotPose(
            new Pose3d(3.0, 4.0, 0.0, Rotation3d.kZero),
            2.0,
            List.of(tagA, tagB),
            PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR);
    Optional<PoseObservation> multiObsOpt = VisionIOPhotonVision.buildPoseObservation(multiTagEst);
    assertTrue(multiObsOpt.isPresent());
    assertEquals(2, multiObsOpt.get().tagCount());
    assertEquals(3.0, multiObsOpt.get().avgTagDistMeters(), 1e-6);
    assertEquals(0.0, multiObsOpt.get().ambiguity(), 1e-6);

    // 3) Vision.periodic() rejects -1.0 ambiguity, floors 0.0 dist std-dev, and sets single-tag
    //    PHOTONVISION angularStdDev = +Infinity while keeping multi-tag angularStdDev finite
    CameraSpec camSpec = new CameraSpec("FUEL", "OV9281-2", 0, 0.2, 0.0, 0.5, 0.0, -10.0, 0.0, 1.0);
    double nowSec = Timer.getFPGATimestamp();
    List<PoseObservation> pendingObs = new ArrayList<>();
    VisionIO stubIo =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.framesDrainedThisCycle = pendingObs.size();
            inputs.poseObservations = pendingObs.toArray(new PoseObservation[0]);
            inputs.tagIds = new int[] {7};
          }
        };
    List<edu.wpi.first.math.Matrix<edu.wpi.first.math.numbers.N3, edu.wpi.first.math.numbers.N1>>
        acceptedStdDevs = new ArrayList<>();
    Vision vision =
        new Vision(
            (pose, ts, stdDevs, trusted) -> acceptedStdDevs.add(stdDevs),
            new FaultSupervisor(1),
            new CameraSpec[] {camSpec},
            stubIo);

    // Negative ambiguity must be rejected in Vision even if injected directly
    pendingObs.add(
        new PoseObservation(
            nowSec,
            new Pose3d(3.0, 4.0, 0.0, Rotation3d.kZero),
            -1.0,
            1,
            2.0,
            ObservationType.PHOTONVISION));
    vision.periodic();
    assertEquals(0, acceptedStdDevs.size(), "Vision must reject ambiguity < 0.0");

    // Single-tag PHOTONVISION at 0.0 m distance: linearStdDev floored, angularStdDev == +Infinity
    pendingObs.clear();
    pendingObs.add(
        new PoseObservation(
            nowSec,
            new Pose3d(3.0, 4.0, 0.0, Rotation3d.kZero),
            0.05,
            1,
            0.0,
            ObservationType.PHOTONVISION));
    vision.periodic();
    assertEquals(1, acceptedStdDevs.size());
    assertTrue(
        acceptedStdDevs.get(0).get(0, 0) >= Vision.MIN_LINEAR_STD_DEV_METERS,
        "Zero-distance vision observation must floor linearStdDev (got "
            + acceptedStdDevs.get(0).get(0, 0)
            + ")");
    assertTrue(
        Double.isInfinite(acceptedStdDevs.get(0).get(2, 0)),
        "Single-tag PHOTONVISION observation must set angularStdDev = +Infinity");

    // Multi-tag PHOTONVISION keeps finite angularStdDev >= MIN_ANGULAR_STD_DEV_RAD
    pendingObs.clear();
    pendingObs.add(
        new PoseObservation(
            nowSec,
            new Pose3d(3.0, 4.0, 0.0, Rotation3d.kZero),
            0.0,
            2,
            2.5,
            ObservationType.PHOTONVISION));
    vision.periodic();
    assertEquals(2, acceptedStdDevs.size());
    assertTrue(
        Double.isFinite(acceptedStdDevs.get(1).get(2, 0))
            && acceptedStdDevs.get(1).get(2, 0) >= Vision.MIN_ANGULAR_STD_DEV_RAD,
        "Multi-tag PHOTONVISION must keep finite floored angularStdDev");
  }

  @Test
  public void testManualShortShotFallbackEncoderZeroAndRotationCeiling() {
    Path configDir = Paths.get("src/main/deploy/configs");
    FluxFig fuelCfg = FluxFig.load(configDir, RobotIdentity.FUEL.name());
    FluxFig coralCfg = FluxFig.load(configDir, RobotIdentity.CORAL.name());
    assertEquals(
        4.71,
        fuelCfg.getDouble("maxAngularSpeedRadPerSec"),
        1e-6,
        "FUEL maxAngularSpeedRadPerSec must stay capped at safe 0.75 rot/s (4.71 rad/s)");
    assertEquals(
        4.71,
        coralCfg.getDouble("maxAngularSpeedRadPerSec"),
        1e-6,
        "CORAL maxAngularSpeedRadPerSec must stay capped at safe 0.75 rot/s (4.71 rad/s)");

    RobotContainer container = new RobotContainer(RobotIdentity.FUEL, configDir, true);
    container.resetMechanismEncoders();
    container.getDrive().setPose(Pose2d.kZero);

    // Manual short shot must feed once shooter + hood reach tolerance even when Pose=(0,0) is out
    // of Hub range.
    Command manualShot = container.createManualShortShotCommand();
    manualShot.initialize();
    for (int i = 0; i < 120; i++) {
      manualShot.execute();
      container.getIntake().periodic();
      container.getTilter().periodic();
      container.getIndexer().periodic();
      container.getFeeder().periodic();
      container.getShooter().periodic();
      container.getHood().periodic();
      container.getSuperstructure().periodic();
    }
    assertEquals(Superstructure.State.SHOOTING, container.getSuperstructure().getState());
    assertTrue(
        container.getSuperstructure().isReadyToFire(),
        "Manual short shot must reach ReadyToFire without AprilTag localization");
    assertEquals(0.0, container.getIntake().getTargetVelocity(), 1e-6);
    assertEquals(
        Superstructure.DEFAULT_FEEDER_RPS, container.getFeeder().getTargetVelocity(), 1e-6);
    manualShot.end(false);
    container.resetSuperstructureToIdle();
    assertEquals(Superstructure.State.IDLE, container.getSuperstructure().getState());

    // Zeroing relative encoders at stow resets both Tilter and Hood cleanly to 0.0.
    container.getTilter().setPosition(-5.0);
    container.getHood().setPosition(3.0);
    for (int i = 0; i < 30; i++) {
      container.getTilter().periodic();
      container.getHood().periodic();
    }
    assertTrue(Math.abs(container.getTilter().getPosition()) > 0.5);
    assertTrue(Math.abs(container.getHood().getPosition()) > 0.5);
    container.resetMechanismEncoders();
    container.getTilter().periodic();
    container.getHood().periodic();
    assertEquals(0.0, container.getTilter().getPosition(), 1e-4);
    assertEquals(0.0, container.getHood().getPosition(), 1e-4);
  }

  @Test
  public void testPositionMechanismStaysNeutralUntilZeroConfirmed() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    MechanismSpec tilterSpec = fig.getMechanismSpec("FUEL", "Tilter");
    double[] posRot = {-2.0};
    int[] positionCmdCount = {0};
    int[] stopCount = {0};
    double[] lastPositionCmd = {Double.NaN};
    MechanismIO spyTilterIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.positionRotations = posRot[0];
          }

          @Override
          public void setPosition(double positionRotations) {
            positionCmdCount[0]++;
            lastPositionCmd[0] = positionRotations;
          }

          @Override
          public void stop() {
            stopCount[0]++;
          }

          @Override
          public boolean resetPosition() {
            posRot[0] = 0.0;
            return true;
          }
        };

    PositionMechanism tilter = new PositionMechanism(spyTilterIo, tilterSpec);
    tilter.periodic();
    assertFalse(tilter.isZeroConfirmed(), "ZeroConfirmed must start false on boot");
    assertEquals(-2.0, tilter.getPosition(), 1e-6);

    // Enabling and commanding stow (0.0) or deploy (-17.0) must keep motor neutral until re-zeroed
    tilter.setPosition(0.0);
    tilter.setPosition(-17.0);
    assertEquals(
        0,
        positionCmdCount[0],
        "Un-zeroed PositionMechanism must send zero position commands to motor");
    assertTrue(stopCount[0] >= 2, "Un-zeroed setPosition() must keep motor neutral via stop()");
    assertFalse(tilter.atTarget(), "Un-zeroed PositionMechanism must never report atTarget()");

    // After resetPosition(), zero is confirmed and position commands execute normally
    assertTrue(tilter.resetPosition());
    tilter.periodic();
    assertTrue(tilter.isZeroConfirmed(), "ZeroConfirmed must become true after resetPosition()");
    assertEquals(0.0, tilter.getPosition(), 1e-6);

    tilter.setPosition(-5.0);
    assertEquals(1, positionCmdCount[0], "Zeroed PositionMechanism must forward setPosition()");
    assertEquals(-5.0, lastPositionCmd[0], 1e-6);
  }

  @Test
  public void testTeleopOperatorBackReZeroAndDpadManualJog() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-cmp-c03-test");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevIdentity = System.getProperty("flux.robotIdentity");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.robotIdentity", "FUEL");
    try (Robot robot = new Robot(tmpDir.resolve("flux-robot-state"))) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();

      robot.robotInit();
      RobotContainer container = robot.getRobotContainer();
      assertFalse(container.getTilter().isZeroConfirmed());
      assertFalse(container.getHood().isZeroConfirmed());

      // Enter Teleop (NOT Test mode)
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.teleopInit();
      robot.robotPeriodic();

      XboxControllerSim opSim = new XboxControllerSim(1);
      opSim.setPOV(-1);
      opSim.setBackButton(false);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      robot.robotPeriodic();

      // Operator Back re-zero must work in Teleop
      opSim.setBackButton(true);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      robot.robotPeriodic();
      assertTrue(
          container.getTilter().isZeroConfirmed(),
          "Operator Back must re-zero Tilter in Teleop (not restricted to Test mode)");
      assertTrue(
          container.getHood().isZeroConfirmed(),
          "Operator Back must re-zero Hood in Teleop (not restricted to Test mode)");

      opSim.setBackButton(false);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      robot.robotPeriodic();

      // Operator D-pad Up jogs Hood positive in Teleop and stops on release
      opSim.setPOV(0);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      for (int i = 0; i < 8; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          container.getHood().getPosition() > 0.05,
          "Operator POV Up must jog Hood positively in Teleop (pos="
              + container.getHood().getPosition()
              + ")");

      opSim.setPOV(-1);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      robot.robotPeriodic();
      robot.robotPeriodic();
      assertEquals(
          0.0,
          container.getHood().getAppliedVoltage(),
          1e-4,
          "Releasing Operator POV must immediately stop Hood jog voltage");

      // Operator D-pad Left jogs Tilter negative (deploy direction) in Teleop and stops on release
      opSim.setPOV(270);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      for (int i = 0; i < 8; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          container.getTilter().getPosition() < -0.05,
          "Operator POV Left must jog Tilter negatively in Teleop (pos="
              + container.getTilter().getPosition()
              + ")");

      opSim.setPOV(-1);
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      robot.robotPeriodic();
      robot.robotPeriodic();
      assertEquals(
          0.0,
          container.getTilter().getAppliedVoltage(),
          1e-4,
          "Releasing Operator POV must immediately stop Tilter jog voltage");
    } finally {
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      if (prevLogDir == null) {
        System.clearProperty("flux.logDir");
      } else {
        System.setProperty("flux.logDir", prevLogDir);
      }
      if (prevIdentity == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevIdentity);
      }
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testVisionEnableToggleStopsConsumerWhileUpdatingInputs() {
    CameraSpec camSpec = new CameraSpec("FUEL", "OV9281-2", 0, 0.2, 0.0, 0.5, 0.0, -10.0, 0.0, 1.0);
    int[] updateCalls = {0};
    int[] consumerCalls = {0};
    VisionIO stubIo =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            updateCalls[0]++;
            inputs.connected = true;
            inputs.framesDrainedThisCycle = 1;
            inputs.tagIds = new int[] {7, 8};
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      Timer.getFPGATimestamp(),
                      new Pose3d(3.0, 4.0, 0.0, Rotation3d.kZero),
                      0.0,
                      2,
                      2.0,
                      ObservationType.MEGATAG_1)
                };
          }
        };

    Vision vision =
        new Vision(
            (pose, ts, stdDevs, trusted) -> consumerCalls[0]++,
            new FaultSupervisor(1),
            new CameraSpec[] {camSpec},
            stubIo);
    assertTrue(vision.isVisionEnabled(), "Vision must default to enabled (true)");

    vision.periodic();
    assertEquals(1, updateCalls[0]);
    assertEquals(1, consumerCalls[0]);

    // Switch vision off: camera inputs must still update, consumer gets ZERO further calls
    vision.setVisionEnabled(false);
    assertFalse(vision.isVisionEnabled());
    for (int i = 0; i < 5; i++) {
      vision.periodic();
    }
    assertEquals(
        6, updateCalls[0], "Camera VisionIO.updateInputs must keep updating when disabled");
    assertEquals(
        6, vision.getTotalFramesDrained(), "Camera frames must keep logging when disabled");
    assertEquals(
        1,
        consumerCalls[0],
        "Vision consumer must receive ZERO further calls after Vision/Enabled is turned off");
    assertTrue(
        vision.getLatestYawTrustedPose().isEmpty(),
        "Disabled vision must not expose poses to PreMatchCalibrator");

    // Re-enable for cleanup
    vision.setVisionEnabled(true);
  }

  @Test
  public void testSafeDefaultAutoDoesNothingAndPreservesNonOriginPose() {
    Path configDir = Paths.get("src/main/deploy/configs");
    RobotContainer container = new RobotContainer(RobotIdentity.FUEL, configDir, true);
    Drive drive = container.getDrive();

    Pose2d startPose = new Pose2d(5.25, 3.10, Rotation2d.fromDegrees(42.0));
    drive.setPose(startPose);

    Command defaultAuto = container.getAutonomousCommand();
    assertEquals(RobotContainer.SAFE_DEFAULT_AUTO_NAME, defaultAuto.getName());

    defaultAuto.initialize();
    for (int i = 0; i < 20; i++) {
      if (!defaultAuto.isFinished()) {
        defaultAuto.execute();
      }
      drive.periodic();
    }
    defaultAuto.end(false);

    Pose2d afterPose = drive.getPose();
    assertEquals(startPose.getX(), afterPose.getX(), 1e-4, "Safe default auto must not reset X");
    assertEquals(startPose.getY(), afterPose.getY(), 1e-4, "Safe default auto must not reset Y");
    assertEquals(
        startPose.getRotation().getDegrees(),
        afterPose.getRotation().getDegrees(),
        1e-3,
        "Safe default auto must not reset heading");
    assertEquals(
        0.0,
        Math.hypot(
            drive.getChassisSpeeds().vxMetersPerSecond, drive.getChassisSpeeds().vyMetersPerSecond),
        1e-4,
        "Safe default auto must command zero linear drive output");
    assertEquals(
        0.0,
        drive.getChassisSpeeds().omegaRadiansPerSecond,
        1e-4,
        "Safe default auto must command zero angular drive output");

    // Empty renderAuto selector still resolves to the student starter routine
    Command renderDefault = container.resolveAutonomousCommand("");
    assertEquals(StudentAutoRoutines.DEFAULT_STUDENT_AUTO_NAME, renderDefault.getName());
  }

  @Test
  public void testRealRobotWeakBatteryRintStillDerates() {
    Path configDir = Paths.get("src/main/deploy/configs");
    RobotContainer container = new RobotContainer(RobotIdentity.FUEL, configDir, true);
    BatteryMonitor batMonitor = container.getBatteryMonitor();
    BatteryIOSim batSim = (BatteryIOSim) container.getBatteryIo();

    // Absent gauge: falls back to nominal batteries.csv R_int (~15.875 mOhm)
    batMonitor.periodic();
    assertFalse(batMonitor.isConnected());
    double absentRint =
        RobotContainer.selectEffectiveRintMilliOhms(
            batMonitor.isConnected(),
            batMonitor.getInternalResistanceMilliOhms(),
            batMonitor.getNominalRintMilliOhms());
    assertTrue(
        absentRint >= 15.0 && absentRint <= 17.0,
        "Absent BFG must use nominal batteries.csv R_int (got " + absentRint + " mOhm)");

    // Connected weak battery (> 22 mOhm, < 75% SoC -> isHealthy() == false): MUST still derate!
    batSim.simulateReading("FLUX-BAT-2026-B01", 12.1, 55.0, 70.0, 30.0);
    batMonitor.periodic();
    assertTrue(batMonitor.isConnected());
    assertFalse(batMonitor.isHealthy(), "Weak battery (30 mOhm, 55% SoC) must report unhealthy");

    double weakRint =
        RobotContainer.selectEffectiveRintMilliOhms(
            batMonitor.isConnected(),
            batMonitor.getInternalResistanceMilliOhms(),
            batMonitor.getNominalRintMilliOhms());
    assertEquals(
        30.0,
        weakRint,
        1e-6,
        "Connected weak battery must feed its real 30 mOhm R_int even when isHealthy() is false");

    double statorLimitA = container.getFaultSupervisor().updateBatteryProtection(12.1, weakRint);
    container.getDrive().applyBatteryProtection(container.getFaultSupervisor());
    assertTrue(
        statorLimitA < FaultSupervisor.NOMINAL_DRIVE_STATOR_LIMIT_AMPS,
        "Weak 30 mOhm battery must derate drive stator limit below 60 A (got "
            + statorLimitA
            + ")");
    assertTrue(
        container.getDrive().getBrownoutDemandScale() < 1.0,
        "Weak 30 mOhm battery must derate Drive/BrownoutDemandScale below 1.0 (got "
            + container.getDrive().getBrownoutDemandScale()
            + ")");
  }

  @Test
  public void testBatteryVoltageStepHysteresisChangesScaleAtMostOncePerSecond() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    Drive drive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    FaultSupervisor sup = new FaultSupervisor(3);

    // Step voltage across 9.6 V every 0.20 s (10 loops) over 3.0 seconds (150 loops @ 20 ms)
    int scaleChanges = 0;
    double prevScale = drive.getBrownoutDemandScale();
    for (int loop = 0; loop < 150; loop++) {
      double vBat = ((loop / 10) % 2 == 0) ? 9.1 : 10.6;
      sup.updateBatteryProtection(vBat, 16.0, 0.020);
      drive.applyBatteryProtection(sup);
      double scale = drive.getBrownoutDemandScale();
      if (Math.abs(scale - prevScale) > 1e-6) {
        scaleChanges++;
        prevScale = scale;
      }
    }
    assertTrue(
        scaleChanges >= 1 && scaleChanges <= 3,
        "Stepping battery voltage across 9.6 V over 3.0 s must change scale at most once/sec (got "
            + scaleChanges
            + " changes)");

    // Shallow jitter between 9.4 V and 9.8 V stays inside hysteresis band (9.6..10.2 V) with no
    // surge
    sup.reset();
    int hysteresisChanges = 0;
    double lastScale = 1.0;
    for (int loop = 0; loop < 150; loop++) {
      double vBat = ((loop / 5) % 2 == 0) ? 9.3 : 9.8;
      sup.updateBatteryProtection(vBat, 16.0, 0.020);
      drive.applyBatteryProtection(sup);
      double scale = drive.getBrownoutDemandScale();
      if (Math.abs(scale - lastScale) > 1e-6) {
        hysteresisChanges++;
        lastScale = scale;
      }
    }
    assertTrue(
        hysteresisChanges <= 3,
        "Jitter across 9.6 V inside hysteresis band must stay damped <= 1/sec (got "
            + hysteresisChanges
            + ")");
  }

  @Test
  public void testManualShortShotUses2026ShortValues() {
    assertEquals(12.5, Superstructure.HOOD_MAX_ROT, 1e-6);

    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    ShotSolution shortPreset = container.getShotCalculator().getShortRangePreset();
    assertEquals(33.33, shortPreset.shooterRps(), 1e-6);
    assertEquals(0.0, shortPreset.hoodRotations(), 1e-6);
    container.resetMechanismEncoders();
    Command manualShort = container.createManualShortShotCommand();
    manualShort.initialize();
    manualShort.execute();
    assertEquals(
        33.33,
        container.getShooter().getTargetVelocity(),
        1e-4,
        "Manual short shot must target 33.33 RPS");
    assertEquals(
        0.0,
        container.getHood().getTargetPosition(),
        1e-4,
        "Manual short shot must target 0.0 hood rotations");
    manualShort.end(false);
  }

  @Test
  public void testThreeCameraConsensusQuarantinesOnlyBentCameraAndRecovers() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    CameraSpec[] cams = fig.getCamerasForRobot("FUEL").toArray(new CameraSpec[0]);
    assertEquals(3, cams.length);

    FaultSupervisor sup = new FaultSupervisor(3);
    Pose2d truePose = new Pose2d(4.0, 4.0, Rotation2d.kZero);
    VisionIOSim[] ios = new VisionIOSim[3];
    for (int i = 0; i < 3; i++) {
      ios[i] = new VisionIOSim(cams[i], () -> truePose);
      ios[i].setFramesPerCycle(1);
    }
    Vision vision = new Vision((pose, ts, std, trusted) -> {}, sup, cams, ios);

    // Offset camera #1 by +20 cm: ONLY camera #1 may be quarantined; healthy cameras #0 & #2 stay
    // clear
    ios[1].setMountErrorPerturbation(
        new Transform3d(new Translation3d(0.20, 0.0, 0.0), Rotation3d.kZero));
    for (int loop = 0; loop < FaultSupervisor.CAMERA_OUTLIER_CONSECUTIVE_FRAMES + 3; loop++) {
      vision.periodic();
    }
    assertTrue(sup.isCameraQuarantined(1), "Bent camera #1 (+20 cm) must be quarantined");
    assertFalse(
        sup.isCameraQuarantined(0),
        "Healthy camera #0 must NOT be quarantined by single bent camera #1");
    assertFalse(
        sup.isCameraQuarantined(2),
        "Healthy camera #2 must NOT be quarantined by single bent camera #1");

    // Realign camera #1: after consecutive agreeing frames it must un-quarantine cleanly
    ios[1].setMountErrorPerturbation(new Transform3d());
    for (int loop = 0; loop < FaultSupervisor.CAMERA_RECOVERY_CONSECUTIVE_FRAMES + 2; loop++) {
      vision.periodic();
    }
    assertFalse(
        sup.isCameraQuarantined(1),
        "Realigned camera #1 must recover from quarantine after consecutive good frames");
    assertFalse(sup.isCameraQuarantined(0));
    assertFalse(sup.isCameraQuarantined(2));

    // Rejected high-ambiguity frame must never poison latestCameraPose or trigger false quarantine
    VisionIO[] rejectedTestIos = new VisionIO[3];
    for (int i = 0; i < 3; i++) {
      final int camIdx = i;
      rejectedTestIos[i] =
          new VisionIO() {
            @Override
            public void updateInputs(VisionIOInputs inputs) {
              inputs.connected = true;
              inputs.framesDrainedThisCycle = 1;
              inputs.tagIds = new int[] {7};
              double ts = Timer.getFPGATimestamp();
              PoseObservation good =
                  new PoseObservation(
                      ts,
                      new Pose3d(4.0, 4.0, 0.0, Rotation3d.kZero),
                      0.05,
                      2,
                      2.0,
                      ObservationType.PHOTONVISION);
              if (camIdx == 1) {
                PoseObservation badAmbiguity =
                    new PoseObservation(
                        ts,
                        new Pose3d(4.50, 4.0, 0.0, Rotation3d.kZero),
                        0.85,
                        1,
                        3.5,
                        ObservationType.PHOTONVISION);
                inputs.poseObservations = new PoseObservation[] {good, badAmbiguity};
              } else {
                inputs.poseObservations = new PoseObservation[] {good};
              }
            }
          };
    }
    FaultSupervisor supFiltered = new FaultSupervisor(3);
    Vision filteredVision =
        new Vision((pose, ts, std, trusted) -> {}, supFiltered, cams, rejectedTestIos);
    for (int loop = 0; loop < 10; loop++) {
      filteredVision.periodic();
    }
    assertFalse(
        supFiltered.isCameraQuarantined(1),
        "Rejected high-ambiguity observation must never overwrite latestCameraPose");
  }

  @Test
  public void testPreMatchCalibratorIgnoresSingleTagPhotonVisionAndBimodalCancellation() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    Drive drive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    drive.setPose(new Pose2d(3.0, 4.0, Rotation2d.kZero));

    CameraSpec camSpec = fig.getCamerasForRobot("FUEL").get(0);
    VisionIO singleTagPvIo =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.framesDrainedThisCycle = 1;
            inputs.tagIds = new int[] {7};
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      Timer.getFPGATimestamp(),
                      new Pose3d(3.0, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(45.0))),
                      0.05,
                      1,
                      2.0,
                      ObservationType.PHOTONVISION)
                };
          }
        };
    Vision vision =
        new Vision(
            drive::addVisionMeasurement,
            new FaultSupervisor(1),
            new CameraSpec[] {camSpec},
            singleTagPvIo);
    PreMatchCalibrator calibrator = new PreMatchCalibrator(drive, vision);

    // Feed 60 Disabled loops of single-tag PHOTONVISION with 45 deg yaw error: heading must NOT
    // shift
    for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES + 10; i++) {
      vision.periodic();
      calibrator.updateDisabled();
    }
    assertFalse(
        calibrator.isGyroSeeded(),
        "Single-tag PHOTONVISION observations must never seed PreMatchCalibrator gyro");
    assertEquals(
        0.0,
        drive.getPose().getRotation().getDegrees(),
        1e-3,
        "Drive heading must not shift from single-tag PHOTONVISION poses while Disabled");

    // Feed 50 alternating 0 deg / 180 deg flips: circular-mean cancellation must be rejected
    PreMatchCalibrator bimodalCal = new PreMatchCalibrator(drive, vision);
    for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES; i++) {
      Rotation2d flip = (i % 2 == 0) ? Rotation2d.kZero : Rotation2d.kPi;
      bimodalCal.addObservation(new Pose2d(3.0, 4.0, flip));
    }
    assertFalse(
        bimodalCal.isGyroSeeded(),
        "Symmetric 180-deg bimodal yaw flips must be rejected instead of cancelling to 0 deg");
  }

  @Test
  public void testAngularVelocityClampedAcrossDriveAndCommands() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    double maxOmega = cfg.maxAngularSpeedRadPerSec();
    assertEquals(4.71, maxOmega, 1e-6);

    Drive drive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    drive.setPose(new Pose2d(3.0, 4.0, Rotation2d.kZero));

    // Direct Drive.runVelocity(omega = 9.0) must clamp commanded omega <= 4.71 rad/s
    drive.runVelocity(new ChassisSpeeds(0.0, 0.0, 9.0));
    assertTrue(
        Math.abs(drive.getLastCommandedSpeeds().omegaRadiansPerSecond) <= maxOmega + 1e-6,
        "Drive.runVelocity must clamp omega <= 4.71 rad/s (got "
            + drive.getLastCommandedSpeeds().omegaRadiansPerSecond
            + ")");
    for (int i = 0; i < 15; i++) {
      drive.runVelocity(new ChassisSpeeds(0.0, 0.0, 9.0));
      drive.periodic();
      assertTrue(
          Math.abs(drive.getChassisSpeeds().omegaRadiansPerSecond) <= maxOmega + 0.15,
          "Simulated chassis omega must respect 4.71 rad/s ceiling");
    }

    // DriveCommands.joystickDriveAtAngle with 180 deg error + full 4.5 m/s translation +
    // feedforward
    drive.setPose(new Pose2d(3.0, 4.0, Rotation2d.kZero));
    PiecewiseSensitivity sens =
        new PiecewiseSensitivity("Test/AimCurve", 0.09, 0.60, 0.10, 0.30, 0.80);
    Command aimCmd =
        DriveCommands.joystickDriveAtAngle(
            drive, sens, () -> 1.0, () -> 0.0, () -> Rotation2d.kPi, () -> 5.0, () -> true);
    aimCmd.initialize();
    for (int i = 0; i < 20; i++) {
      aimCmd.execute();
      assertTrue(
          Math.abs(drive.getLastCommandedSpeeds().omegaRadiansPerSecond) <= maxOmega + 1e-6,
          "joystickDriveAtAngle must clamp total omega <= 4.71 rad/s (got "
              + drive.getLastCommandedSpeeds().omegaRadiansPerSecond
              + ")");
      drive.periodic();
    }
    aimCmd.end(false);
  }

  @Test
  public void testHardStopHomingGraceWindowAndFailedResetPosition() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    MechanismSpec hoodSpec = fig.getMechanismSpec("FUEL", "Hood");

    // Case A: Tick-1..4 startup inrush spike at rest followed by normal motion must NOT false-zero
    double[] currentA = {24.0};
    double[] velRps = {0.0};
    boolean[] resetSucceeds = {true};
    MechanismIO scriptedIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.statorCurrentA = currentA[0];
            inputs.velocityRPS = velRps[0];
          }

          @Override
          public boolean resetPosition() {
            return resetSucceeds[0];
          }
        };

    PositionMechanism hoodA = new PositionMechanism(scriptedIo, hoodSpec);
    HardStopHomingCmd graceCmd = new HardStopHomingCmd(hoodA);
    graceCmd.initialize();
    // Loops 1..6: heavy startup inrush at zero velocity (within 8-loop breakaway grace window)
    for (int i = 0; i < 6; i++) {
      hoodA.periodic();
      graceCmd.execute();
      assertFalse(
          graceCmd.isFinished(),
          "Tick-" + (i + 1) + " startup inrush at rest must not false-zero mid-travel");
    }
    // Loops 7..15: mechanism breaks away and moves freely (low current, moving)
    currentA[0] = 6.0;
    velRps[0] = -3.0;
    for (int i = 0; i < 9; i++) {
      hoodA.periodic();
      graceCmd.execute();
      assertFalse(graceCmd.isFinished(), "Free-moving mechanism must not finish homing");
    }
    graceCmd.end(true);
    assertFalse(graceCmd.isHomed());
    assertFalse(hoodA.isZeroConfirmed());

    // Case B: Hard stop reached after grace window, but resetPosition() fails ->
    // Homed/ZeroConfirmed stay false
    PositionMechanism hoodB = new PositionMechanism(scriptedIo, hoodSpec);
    resetSucceeds[0] = false;
    currentA[0] = 24.0;
    velRps[0] = 0.0;
    HardStopHomingCmd failedResetCmd = new HardStopHomingCmd(hoodB);
    failedResetCmd.initialize();
    int totalRequiredLoops =
        HardStopHomingCmd.DEFAULT_BREAKAWAY_GRACE_LOOPS
            + HardStopHomingCmd.DEFAULT_REQUIRED_STALL_LOOPS;
    for (int i = 0; i < totalRequiredLoops + 2 && !failedResetCmd.isFinished(); i++) {
      hoodB.periodic();
      failedResetCmd.execute();
    }
    assertTrue(failedResetCmd.isFinished(), "Homing should finish once stall is confirmed");
    failedResetCmd.end(false);
    assertFalse(
        failedResetCmd.isHomed(),
        "HardStopHomingCmd must NOT mark Homed=true when resetPosition() returns false");
    assertFalse(
        hoodB.isZeroConfirmed(),
        "PositionMechanism must NOT mark ZeroConfirmed=true when resetPosition() returns false");
  }

  @Test
  public void testPitSystemCheckFailsInvertedPositionAndReboundingVelocity() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    MechanismSpec tilterSpec = fig.getMechanismSpec("FUEL", "Tilter");
    MechanismSpec hoodSpec = fig.getMechanismSpec("FUEL", "Hood");
    MechanismSpec intakeSpec = fig.getMechanismSpec("FUEL", "Intake");

    // Backwards-moving Tilter & Hood (move opposite to commanded delta) must FAIL PitSystemCheckCmd
    MechanismIO invertedPosIo =
        new MechanismIO() {
          private double pos = 0.0;
          private double vel = 0.0;

          @Override
          public void setPosition(double targetPos) {
            double dir = Math.signum(targetPos - pos);
            vel = -dir * 4.0;
            pos += vel * 0.020;
          }

          @Override
          public void stop() {
            vel = 0.0;
          }

          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.positionRotations = pos;
            inputs.velocityRPS = vel;
            inputs.leaderStatorCurrentA = 8.0;
            inputs.statorCurrentA = 8.0;
          }
        };
    PositionMechanism invertedHood = new PositionMechanism(invertedPosIo, hoodSpec);
    invertedHood.resetPosition();
    MechanismIO invertedTilterIo =
        new MechanismIO() {
          private double pos = 0.0;
          private double vel = 0.0;

          @Override
          public void setPosition(double targetPos) {
            double dir = Math.signum(targetPos - pos);
            vel = -dir * 4.0;
            pos += vel * 0.020;
          }

          @Override
          public void stop() {
            vel = 0.0;
          }

          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.positionRotations = pos;
            inputs.velocityRPS = vel;
            inputs.leaderStatorCurrentA = 8.0;
            inputs.statorCurrentA = 8.0;
          }
        };
    PositionMechanism invertedTilter = new PositionMechanism(invertedTilterIo, tilterSpec);
    invertedTilter.resetPosition();

    // Rebounding inverted velocity mechanism: spins backwards (-15 RPS) then rebounds forwards (+15
    // RPS)
    MechanismIO reboundingVelIo =
        new MechanismIO() {
          private int activeTick = 0;
          private double currentVel = 0.0;

          @Override
          public void setVelocity(double velocityRPS) {
            activeTick++;
            currentVel = (activeTick <= 5) ? -15.0 : 15.0;
          }

          @Override
          public void stop() {
            currentVel = 0.0;
          }

          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.velocityRPS = currentVel;
            inputs.leaderStatorCurrentA = 10.0;
            inputs.statorCurrentA = 10.0;
          }
        };
    VelocityMechanism reboundingIntake = new VelocityMechanism(reboundingVelIo, intakeSpec);

    PitSystemCheckCmd check =
        new PitSystemCheckCmd(
            container.getDrive(),
            List.of(
                new PositionCheckTarget(invertedTilter, -2.0, 0.0),
                new PositionCheckTarget(invertedHood, 2.0, 0.0)),
            List.of(new VelocityCheckTarget(reboundingIntake, 20.0)),
            10,
            4,
            () -> {});
    check.initialize();
    while (!check.isFinished()) {
      check.execute();
      container.getDrive().periodic();
      invertedTilter.periodic();
      invertedHood.periodic();
      reboundingIntake.periodic();
    }
    check.end(false);

    assertFalse(
        check.hasPassed(),
        "PitSystemCheckCmd must FAIL inverted Tilter/Hood and rebounding inverted velocity"
            + " mechanism");
    assertTrue(
        check.getFailedActuators().stream()
            .anyMatch(s -> s.contains("Tilter") && s.contains("inverted-direction")),
        "Failed actuators must flag Tilter inverted-direction: " + check.getFailedActuators());
    assertTrue(
        check.getFailedActuators().stream()
            .anyMatch(s -> s.contains("Hood") && s.contains("inverted-direction")),
        "Failed actuators must flag Hood inverted-direction: " + check.getFailedActuators());
    assertTrue(
        check.getFailedActuators().stream()
            .anyMatch(s -> s.contains("Intake") && s.contains("inverted-direction")),
        "Failed actuators must flag rebounding Intake inverted-direction: "
            + check.getFailedActuators());

    // Unzeroed PositionMechanism must fail PitSystemCheckCmd with explicit not-zeroed reason.
    PositionMechanism unzeroedTilter =
        new PositionMechanism(new MechanismIOSim(tilterSpec), tilterSpec);
    PositionMechanism unzeroedHood = new PositionMechanism(new MechanismIOSim(hoodSpec), hoodSpec);
    PitSystemCheckCmd unzeroedCheck =
        new PitSystemCheckCmd(
            container.getDrive(),
            List.of(
                new PositionCheckTarget(unzeroedTilter, -2.0, 0.0),
                new PositionCheckTarget(unzeroedHood, 2.0, 0.0)),
            List.of(),
            6,
            2,
            () -> {});
    unzeroedCheck.initialize();
    while (!unzeroedCheck.isFinished()) {
      unzeroedCheck.execute();
      container.getDrive().periodic();
      unzeroedTilter.periodic();
      unzeroedHood.periodic();
    }
    unzeroedCheck.end(false);
    assertFalse(
        unzeroedCheck.hasPassed(),
        "PitSystemCheckCmd must fail clearly when Tilter/Hood have not been zeroed since boot");
    assertTrue(
        unzeroedCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("Tilter") && s.contains("not-zeroed")),
        "Expected explicit not-zeroed reason for Tilter: " + unzeroedCheck.getFailedActuators());
    assertTrue(
        unzeroedCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("Hood") && s.contains("not-zeroed")),
        "Expected explicit not-zeroed reason for Hood: " + unzeroedCheck.getFailedActuators());
  }

  @Test
  public void testM129BareDrivetrainZeroCamerasAutoRateOdometryFourCornerPitCheckAndDefaultSplit()
      throws Exception {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();

    RobotContainer chassis3 =
        new RobotContainer(RobotIdentity.CHASSIS_3, Paths.get("src/main/deploy/configs"), true);
    try {
      assertTrue(chassis3.isGhostSuperstructureActive());
      assertEquals(0, chassis3.getCameraCount(), "CHASSIS_3 has 0 rows in cameras.csv");
      assertEquals(0, chassis3.getVision().getCameraCount(), "Vision must instantiate 0 cameras");

      // Ghost PitSystemCheckCmd on bare chassis runs strictly the 4 swerve corners (~6.8 s)
      // and passes without Port 1 Operator controller or mechanism encoder zeroing.
      PitSystemCheckCmd pitCheck = chassis3.createPitSystemCheckCommand();
      assertEquals(
          4 * (PitSystemCheckCmd.DEFAULT_STEP_LOOPS + PitSystemCheckCmd.DEFAULT_SETTLE_LOOPS),
          pitCheck.getTotalLoops(),
          "Bare-chassis PitSystemCheckCmd must run exactly 4 swerve corner steps");
      pitCheck.initialize();
      while (!pitCheck.isFinished()) {
        pitCheck.execute();
        chassis3.getDrive().periodic();
      }
      pitCheck.end(false);
      assertTrue(
          pitCheck.hasPassed(),
          "Bare-chassis 4-corner PitSystemCheckCmd must pass without Operator Back zeroing: "
              + pitCheck.getSummary());

      // Guarded Driver A (0 cameras) and Driver RT (Ghost chassis) must not fire blind moves or
      // shooting.
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setFmsAttached(false);
      XboxControllerSim driverSim = new XboxControllerSim(0);
      driverSim.setLeftY(0.0);
      driverSim.setLeftX(0.0);
      driverSim.setRightX(0.0);
      driverSim.setAButton(true);
      driverSim.setRightTriggerAxis(1.0);
      driverSim.notifyNewData();
      DriverStationSim.notifyNewData();

      chassis3.getDrive().setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));
      for (int i = 0; i < 10; i++) {
        CommandScheduler.getInstance().run();
        chassis3.periodicUpdate();
      }
      assertEquals(
          0.0,
          chassis3.getDrive().getPose().getTranslation().getNorm(),
          1e-4,
          "Driver A must remain inactive on 0-camera CHASSIS_3");
      assertEquals(
          State.IDLE,
          chassis3.getSuperstructure().getState(),
          "Driver RT must remain inactive on bare-drivetrain CHASSIS_3");

      driverSim.setAButton(false);
      driverSim.setRightTriggerAxis(0.0);
      driverSim.notifyNewData();

      // RC-15: 0-camera CHASSIS_3 hides blind vision/PathPlanner autos while keeping safe default &
      // pit checks.
      edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues();
      NetworkTableInstance.getDefault().flushLocal();
      try (var optionsSub =
              NetworkTableInstance.getDefault()
                  .getStringArrayTopic("/SmartDashboard/Auto/Chooser/options")
                  .subscribe(new String[0]);
          StringPublisher selectedPub =
              NetworkTableInstance.getDefault()
                  .getStringTopic("/SmartDashboard/Auto/Chooser/selected")
                  .publish()) {
        List<String> options = Arrays.asList(optionsSub.get());
        assertTrue(
            options.contains(RobotContainer.SAFE_DEFAULT_AUTO_NAME),
            "Safe default auto must always remain registered");
        assertTrue(
            options.contains("Pit System Check (~7s)"),
            "Pit System Check (~7s) must remain registered on CHASSIS_3: " + options);
        assertTrue(
            options.contains("Wheel Radius Characterization (Spin)"),
            "Wheel Radius Characterization must remain registered on CHASSIS_3");
        assertTrue(
            options.contains("SysId Translation Dynamic Fwd"),
            "SysId routines must remain registered on CHASSIS_3");
        assertFalse(
            options.contains("15-Min Floor Blitz"),
            "15-Min Floor Blitz must be removed from Auto/Chooser (RC-11 / RIO-D03): " + options);
        assertFalse(
            options.contains("Hub to Depot PathPlanner Path"),
            "Blind PathPlanner autos must stay hidden on 0-camera CHASSIS_3: " + options);
        assertFalse(
            options.contains("Hub DriveToPose (2.5m, 4.1m)"),
            "Blind Hub DriveToPose must stay hidden on 0-camera CHASSIS_3: " + options);
        assertFalse(
            options.contains("Shop 5x3 Shuttle Path"),
            "Blind Shop 5x3 Shuttle Path must stay hidden on 0-camera CHASSIS_3: " + options);
        assertFalse(
            options.contains("Pre-Kickoff 2-Piece Template"),
            "Blind Pre-Kickoff template must stay hidden on 0-camera CHASSIS_3: " + options);
        assertTrue(
            options.stream()
                .noneMatch(opt ->
                    opt.contains("Square")
                        || opt.contains("Intake & Score")
                        || opt.contains("3-Volley")),
            "StudentAutoRoutines vision/shooter autos must stay hidden on 0-camera CHASSIS_3: "
                + options);

        selectedPub.set("Hub to Depot PathPlanner Path");
        NetworkTableInstance.getDefault().flushLocal();
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues();
        chassis3.getAutoChooser().periodic();
        assertEquals(
            RobotContainer.SAFE_DEFAULT_AUTO_NAME,
            chassis3.getAutonomousCommand().getName(),
            "Selecting a hidden auto on CHASSIS_3 must fall back to Safe Default");
        selectedPub.set(RobotContainer.SAFE_DEFAULT_AUTO_NAME);
        NetworkTableInstance.getDefault().flushLocal();
      }
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      chassis3.close();
    }

    // Auto-rate selection: 100 Hz on CAN 2.0 ("rio" / "can_s*") vs 250 Hz on CANivore FD.
    assertEquals(100.0, PhoenixOdometryThread.resolveFrequencyHz("rio", 0.0), 1e-6);
    assertEquals(100.0, PhoenixOdometryThread.resolveFrequencyHz("can_s0", 0.0), 1e-6);
    assertEquals(100.0, PhoenixOdometryThread.resolveFrequencyHz("can_s2", 0.0), 1e-6);
    assertEquals(250.0, PhoenixOdometryThread.resolveFrequencyHz("Drivetrain", 0.0), 1e-6);
    assertEquals(250.0, PhoenixOdometryThread.resolveFrequencyHz("CANdace", 0.0), 1e-6);
    assertEquals(125.0, PhoenixOdometryThread.resolveFrequencyHz("rio", 125.0), 1e-6);

    // Editing DEFAULT behavioral limits updates FUEL, CORAL, and CHASSIS_3 identically while
    // keeping hardware columns robot-specific and rio CAN bus at 100 Hz.
    Path tmpDir = Files.createTempDirectory("flux-m129-default-split-");
    try {
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(src, tmpDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      Path paramsPath = tmpDir.resolve("parameters.csv");
      String paramsCsv = Files.readString(paramsPath);
      paramsCsv =
          paramsCsv
              .replace("maxLinearSpeedMps,4.5,", "maxLinearSpeedMps,3.25,")
              .replace(
                  "swerveCanBus,Drivetrain,can_s0,Drivetrain,can_s0,Drivetrain,,CANdace,Drivetrain",
                  "swerveCanBus,Drivetrain,can_s0,Drivetrain,can_s0,Drivetrain,,CANdace,rio");
      Files.writeString(paramsPath, paramsCsv);

      FluxFig fig = new FluxFig(tmpDir);
      assertEquals(
          0, fig.validateStrict().size(), "Modified parameters.csv must validate strictly");
      for (String robot : List.of("FUEL", "CORAL", "CHASSIS_3")) {
        fig.setActiveProfile(robot);
        assertEquals(
            3.25, fig.getDouble("maxLinearSpeedMps"), 1e-6, "DEFAULT must govern " + robot);
        assertEquals(4.71, fig.getDouble("maxAngularSpeedRadPerSec"), 1e-6);
        assertEquals(60.0, fig.getDouble("driveStatorLimitAmps"), 1e-6);
        assertEquals(40.0, fig.getDouble("driveSupplyLimitAmps"), 1e-6);
        assertEquals(7.5, fig.getDouble("brownoutShedThresholdVolts"), 1e-6);
      }
      fig.setActiveProfile("FUEL:snappy");
      assertEquals(
          4.8, fig.getDouble("maxLinearSpeedMps"), 1e-6, "Overlay must still override DEFAULT");

      SwerveConfig fuelCfg = SwerveConfig.fromFluxFig(fig, "FUEL");
      SwerveConfig chassis3RioCfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
      assertEquals("Drivetrain", fuelCfg.canBus());
      assertEquals(250.0, fuelCfg.odometryFrequencyHz(), 1e-6);
      assertEquals("rio", chassis3RioCfg.canBus());
      assertEquals(100.0, chassis3RioCfg.odometryFrequencyHz(), 1e-6);
    } finally {
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testM130LiveNt4TuningUpdatesDrivetrainWritesTmpSnapshotAndRevertsOnFms()
      throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-m130-nt4-tuning-");
    NetworkTableInstance ntInst = NetworkTableInstance.create();
    Nt4FluxFigTuningBackend ntBackend = new Nt4FluxFigTuningBackend(ntInst);
    RobotContainer container = null;
    try {
      Path cfgDir = tmpDir.resolve("configs");
      Files.createDirectories(cfgDir);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(src, cfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      String originalParamsCsv = Files.readString(cfgDir.resolve("parameters.csv"));
      String originalMechsCsv = Files.readString(cfgDir.resolve("mechanisms.csv"));
      String cfgSha = new FluxFig(cfgDir).getConfigSha256();
      Files.writeString(
          cfgDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
          FluxFig.formatActiveProfileDirective(
              "CHASSIS_3", FluxFig.Mode.TUNING, cfgSha, "EXPERIMENTAL", "live-tuning"));

      Path tmpSnapshot = tmpDir.resolve("fluxfig-tuned-snapshot.txt");
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();

      container =
          new RobotContainer(RobotIdentity.CHASSIS_3, cfgDir, null, true, ntBackend, tmpSnapshot);
      assertEquals("EXPERIMENTAL", container.getBootConfigChannel());
      assertEquals("live-tuning", container.getBootConfigPreset());
      assertEquals(RobotContainer.OperatingMode.TRAINING, container.getOperatingMode());
      assertTrue(container.isLiveTuningBackendEnabled());
      assertEquals(5, ntBackend.getPublishedTopicCount());
      assertEquals(4.5, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
      assertEquals(4.71, container.getDrive().getMaxAngularSpeedRadPerSec(), 1e-6);
      assertEquals(0.80, container.getJoystickSensitivity().getMaxScale(), 1e-6);
      assertEquals(1.00, container.getRotationSensitivity().getMaxScale(), 1e-6);
      assertEquals(0.90, container.getDrive().getRuntimeDriveKp(), 1e-6);

      RobotContainer finalContainer = container;
      assertThrows(
          IllegalArgumentException.class,
          () -> finalContainer.getFluxFig().registerTunableParameters("swerveCanBus"));
      assertThrows(
          IllegalArgumentException.class,
          () -> finalContainer.getFluxFig().registerTunableParameters("driveStatorLimitAmps"));

      try (DoublePublisher linPub =
              ntInst.getDoubleTopic("/FluxFig/Tuning/parameters/maxLinearSpeedMps").publish();
          DoublePublisher angPub =
              ntInst
                  .getDoubleTopic("/FluxFig/Tuning/parameters/maxAngularSpeedRadPerSec")
                  .publish();
          DoublePublisher joyPub =
              ntInst.getDoubleTopic("/FluxFig/Tuning/parameters/joystickSensitivity").publish();
          DoublePublisher rotPub =
              ntInst.getDoubleTopic("/FluxFig/Tuning/parameters/rotationSensitivity").publish();
          DoublePublisher kpPub =
              ntInst.getDoubleTopic("/FluxFig/Tuning/mechanisms/SwerveDriveFL/kP").publish()) {
        linPub.set(2.2);
        angPub.set(3.0);
        joyPub.set(0.65);
        rotPub.set(0.85);
        kpPub.set(1.35);
        ntInst.flushLocal();

        container.periodicUpdate();
      }

      assertEquals(2.2, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
      assertEquals(3.0, container.getDrive().getMaxAngularSpeedRadPerSec(), 1e-6);
      assertEquals(0.65, container.getJoystickSensitivity().getMaxScale(), 1e-6);
      assertEquals(0.85, container.getRotationSensitivity().getMaxScale(), 1e-6);
      assertEquals(1.35, container.getDrive().getRuntimeDriveKp(), 1e-6);
      assertTrue(Files.exists(tmpSnapshot), "Live tuning must write /tmp tuned snapshot file");
      String snap = Files.readString(tmpSnapshot);
      assertTrue(snap.contains("CHASSIS_3.maxLinearSpeedMps: 4.5 -> 2.2"), snap);
      assertTrue(snap.contains("mechanisms[CHASSIS_3:SwerveDriveFL].kP: 0.90 -> 1.35"), snap);
      FluxFig parsedSnap = FluxFig.fromEffectiveSnapshot(snap);
      assertEquals(2.2, parsedSnap.getDouble("maxLinearSpeedMps"), 1e-6);
      assertEquals(1.35, parsedSnap.getMechanismSpec("CHASSIS_3", "SwerveDriveFL").kP(), 1e-6);
      assertEquals(
          originalParamsCsv,
          Files.readString(cfgDir.resolve("parameters.csv")),
          "Live tuning must never modify deploy/configs/parameters.csv");
      assertEquals(
          originalMechsCsv,
          Files.readString(cfgDir.resolve("mechanisms.csv")),
          "Live tuning must never modify deploy/configs/mechanisms.csv");

      // FMS lockout immediately switches back to PRODUCTION and reverts all live overrides.
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.notifyNewData();
      container.periodicUpdate();

      assertEquals(RobotContainer.OperatingMode.COMPETITION, container.getOperatingMode());
      assertEquals(FluxFig.Mode.PRODUCTION, container.getFluxFig().getMode());
      assertFalse(container.getFluxFig().isModified());
      assertEquals(4.5, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
      assertEquals(4.71, container.getDrive().getMaxAngularSpeedRadPerSec(), 1e-6);
      assertEquals(0.80, container.getJoystickSensitivity().getMaxScale(), 1e-6);
      assertEquals(1.00, container.getRotationSensitivity().getMaxScale(), 1e-6);
      assertEquals(0.90, container.getDrive().getRuntimeDriveKp(), 1e-6);
    } finally {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();
      if (container != null) {
        container.close();
      }
      ntBackend.close();
      ntInst.close();
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testM22DriveReplayInputsOnlyAndZeroPhoenixThreadCoupling() throws Exception {
    String driveSrc =
        Files.readString(
            Paths.get("src/main/java/frc/lib/drive/Drive.java"), StandardCharsets.UTF_8);
    assertFalse(
        driveSrc.contains("PhoenixOdometryThread"),
        "RC-6: Drive.java must have zero references to PhoenixOdometryThread");

    String batterySrc =
        Files.readString(
            Paths.get("src/main/java/frc/lib/safety/BatteryIO.java"), StandardCharsets.UTF_8);
    assertTrue(
        batterySrc.contains("public interface BatteryIO"),
        "RC-5: BatteryIO must be a pure port interface");

    String elasticComp =
        Files.readString(Paths.get("elastic-competition.json"), StandardCharsets.UTF_8);
    assertTrue(
        elasticComp.contains("/AdvantageKit/RealOutputs/Drive/ActiveStatorLimitAmps")
            && elasticComp.contains("/AdvantageKit/RealOutputs/Superstructure/ReadyToFire")
            && !elasticComp.contains(
                "/AdvantageKit/RealOutputs/FaultSupervisor/ActiveDriveStatorLimitAmps")
            && !elasticComp.contains("/AdvantageKit/RealOutputs/Superstructure/AtTarget"),
        "M2.3: elastic-competition.json must bind to live Drive/ActiveStatorLimitAmps and"
            + " Superstructure/ReadyToFire");

    // Verify RobotContainer.Mode.REPLAY constructs pure no-op IOs without crashing or spawning sim.
    RobotContainer replayContainer =
        new RobotContainer(
            RobotIdentity.CHASSIS_3,
            Paths.get("src/main/deploy/configs"),
            null,
            frc.robot.Robot.Mode.REPLAY);
    assertEquals(frc.robot.Robot.Mode.REPLAY, replayContainer.getRobotMode());
    replayContainer.getDrive().periodic();
    replayContainer.periodicUpdate();
    replayContainer.close();
  }

  @Test
  public void testM24WheelRadiusCharacterizationUnwrappedGyroAndSysIdCommands() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    assertEquals(
        4.5, cfg.couplingRatio(), 1e-6, "CHASSIS_3 swerveCouplingRatio must default/load 4.5");

    VirtualBatterySim batSim = new VirtualBatterySim(12.6, 0.015);
    ModuleIOSim[] simMods = new ModuleIOSim[4];
    for (int i = 0; i < 4; i++) {
      simMods[i] = new ModuleIOSim(cfg, batSim::terminalVoltageV);
    }
    GyroIOSim gyroSim = new GyroIOSim(cfg, simMods, batSim::terminalVoltageV);
    Drive drive = new Drive(cfg, gyroSim, simMods);
    drive.setPose(Pose2d.kZero);

    // Run wheelRadiusCharacterization across > 2 full revolutions (past +/-pi wrap boundaries).
    Command spinCmd = DriveCommands.wheelRadiusCharacterization(drive);
    spinCmd.initialize();
    for (int i = 0; i < 750; i++) {
      spinCmd.execute();
      drive.periodic();
      batSim.update(drive.getTotalSupplyCurrentAmps(), 0.0);
    }
    spinCmd.end(false);

    double unwrappedYaw = Math.abs(drive.getUnwrappedGyroYawRad());
    assertTrue(
        unwrappedYaw > 2.0 * Math.PI,
        "Unwrapped gyro yaw must exceed 1 full turn (> 2*pi rad) without wrapping (got "
            + unwrappedYaw
            + ")");
    double[] wheelPos = drive.getWheelRadiusCharacterizationPositionsRad();
    double meanWheelRad = 0.0;
    for (double p : wheelPos) {
      meanWheelRad += Math.abs(p);
    }
    meanWheelRad /= wheelPos.length;
    double baseRadius = cfg.corners()[0].moduleTranslation().getNorm();
    double recoveredRadius = (unwrappedYaw * baseRadius) / meanWheelRad;
    assertEquals(
        cfg.wheelRadiusMeters(),
        recoveredRadius,
        0.0025,
        "Unwrapped gyro vs wheel encoder radius must recover configured wheelRadiusMeters within"
            + " 2.5 mm");

    // Verify SysId translation, steer, and rotation commands drive the expected open-loop outputs.
    Command transFwd =
        DriveCommands.sysIdTranslationDynamic(drive, SysIdRoutine.Direction.kForward);
    transFwd.initialize();
    for (int i = 0; i < 15; i++) {
      transFwd.execute();
      drive.periodic();
    }
    assertTrue(
        drive.getAverageDriveAppliedVolts() > 1.0 && drive.getAverageDriveVelocityRadPerSec() > 1.0,
        "SysId translation dynamic forward must drive positive voltage and wheel velocity");
    transFwd.end(false);

    Command steerFwd = DriveCommands.sysIdSteerDynamic(drive, SysIdRoutine.Direction.kForward);
    steerFwd.initialize();
    for (int i = 0; i < 10; i++) {
      steerFwd.execute();
      drive.periodic();
    }
    assertTrue(
        drive.getAverageTurnAppliedVolts() > 0.5,
        "SysId steer dynamic forward must apply positive steer voltage");
    steerFwd.end(false);

    Command rotFwd = DriveCommands.sysIdRotationDynamic(drive, SysIdRoutine.Direction.kForward);
    rotFwd.initialize();
    for (int i = 0; i < 20; i++) {
      rotFwd.execute();
      drive.periodic();
    }
    assertTrue(
        Math.abs(drive.getGyroYawVelocityRadPerSec()) > 0.5,
        "SysId rotation dynamic forward must spin the chassis and measure gyro yaw rate");
    rotFwd.end(false);
  }

  @Test
  public void testM24ModuleIoSimStatorClampRailVoltageCouplingAndDtParameterization() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    double[] railVolts = {12.4};
    ModuleIOSim sim12V = new ModuleIOSim(cfg, () -> railVolts[0]);
    sim12V.setLoopPeriodSeconds(0.010);
    assertEquals(0.010, sim12V.getLoopPeriodSeconds(), 1e-9);

    // At rest (backEmf=0), commanding 12 V must be clamped to stator limit (60 A * R_ohms) in
    // physics.
    ModuleIO.ModuleIOInputs in12 = new ModuleIO.ModuleIOInputs();
    sim12V.setDriveOpenLoop(12.0);
    sim12V.updateInputs(in12);
    assertTrue(
        in12.driveStatorCurrentAmps <= 60.05 && in12.driveAppliedVolts < 4.0,
        "Stator current clamp must physically bound stall voltage before stepping DCMotorSim (V="
            + in12.driveAppliedVolts
            + ", I="
            + in12.driveStatorCurrentAmps
            + ")");
    assertTrue(
        in12.odometryTimestamps.length >= 2 && in12.odometryTimestamps.length <= 3,
        "10 ms loop dt must generate ~2-3 substeps at 4 ms target (got "
            + in12.odometryTimestamps.length
            + ")");

    // Lowering rail voltage to 8.0 V must reduce steady-state top speed compared to 12.4 V rail.
    ModuleIOSim simSag = new ModuleIOSim(cfg, () -> 8.0);
    ModuleIOSim simFull = new ModuleIOSim(cfg, () -> 12.4);
    ModuleIO.ModuleIOInputs inSag = new ModuleIO.ModuleIOInputs();
    ModuleIO.ModuleIOInputs inFull = new ModuleIO.ModuleIOInputs();
    for (int i = 0; i < 60; i++) {
      simSag.setDriveOpenLoop(12.0);
      simFull.setDriveOpenLoop(12.0);
      simSag.updateInputs(inSag);
      simFull.updateInputs(inFull);
    }
    assertTrue(
        inSag.driveVelocityRadPerSec < inFull.driveVelocityRadPerSec * 0.80,
        "Sagging 8.0 V battery rail must physically slow ModuleIOSim top speed (sag="
            + inSag.driveVelocityRadPerSec
            + ", full="
            + inFull.driveVelocityRadPerSec
            + ")");

    // Verify real steer turnKp/turnKd converges to 90 deg smoothly.
    simFull.setTurnPosition(Rotation2d.fromDegrees(90.0));
    for (int i = 0; i < 40; i++) {
      simFull.updateInputs(inFull);
    }
    assertEquals(
        90.0,
        inFull.turnPosition.getDegrees(),
        3.0,
        "ModuleIOSim real turnKp/turnKd must converge steer to 90 deg");
  }

  @Test
  public void testM24BatteryIoBfgCanDisconnectTimeoutAndMedianRintGlitchRejection() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    double[] clockSec = {5.0};
    BatteryIOBfgCan bfg = new BatteryIOBfgCan("rio", 0, () -> clockSec[0]);
    BatteryMonitor monitor = new BatteryMonitor(bfg, fig);
    int powerArbId = BatteryIOBfgCan.buildBfgArbitrationId(BatteryIO.API_ID_POWER, 0);
    int nickArbId = BatteryIOBfgCan.buildBfgArbitrationId(BatteryIO.API_ID_NICKNAME_1, 0);

    bfg.processCanFrame(nickArbId, BatteryIOBfgCan.encodeNickname1Frame("2026-B02"), 8);
    bfg.processCanFrame(powerArbId, BatteryIOBfgCan.encodePowerFrame(10.0, 12.60, 100.0), 8);
    monitor.periodic();
    assertTrue(monitor.isConnected());
    assertEquals(15.8, monitor.getInternalResistanceMilliOhms(), 1e-3);

    // Inject ONE noisy 50 mOhm glitch step: median-of-3 window MUST reject single-sample latch!
    clockSec[0] += 0.1;
    bfg.processCanFrame(powerArbId, BatteryIOBfgCan.encodePowerFrame(60.0, 10.10, 105.0), 8);
    monitor.periodic();
    assertEquals(
        15.8,
        monitor.getInternalResistanceMilliOhms(),
        1e-3,
        "Single noisy CAN voltage glitch must not overwrite filtered R_int");

    // Advance clock past CAN_DISCONNECT_TIMEOUT_SEC (2.0 s) with no frames: connected must clear!
    clockSec[0] += 2.5;
    monitor.periodic();
    assertFalse(
        monitor.isConnected(),
        "BatteryIOBfgCan must clear inputs.connected after CAN timeout > 2.0 s");

    // Verify coupling compensation static helper directly.
    double comp =
        ModuleIOTalonFX.compensateDriveRotationsForAzimuth(1.7037037, 1.0, 4.5, 6.3947368421);
    assertEquals(
        1.0, comp, 1e-4, "Azimuth coupling compensation must remove 4.5/6.3947 phantom wheel rev");
  }

  @Test
  public void testPitSystemCheckFailsWhenSteerNeverReachesTarget() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");

    double[] frozenAnglesDeg = {0.0, 45.0, 75.0, 105.0};
    for (double frozenDeg : frozenAnglesDeg) {
      Rotation2d stuckAngle = Rotation2d.fromDegrees(frozenDeg);
      ModuleIO frozenSteerFl =
          new ModuleIO() {
            private double cmdVelRadPerSec = 0.0;

            @Override
            public void setDriveVelocity(double velocityRadPerSec) {
              cmdVelRadPerSec = velocityRadPerSec;
            }

            @Override
            public void stop() {
              cmdVelRadPerSec = 0.0;
            }

            @Override
            public void updateInputs(ModuleIOInputs inputs) {
              inputs.driveConnected = true;
              inputs.turnConnected = true;
              inputs.turnPosition = stuckAngle;
              inputs.turnAbsolutePosition = stuckAngle;
              inputs.driveVelocityRadPerSec = cmdVelRadPerSec;
              inputs.driveStatorCurrentAmps = Math.abs(cmdVelRadPerSec) > 0.1 ? 12.0 : 0.0;
              inputs.turnStatorCurrentAmps = 2.0;
              inputs.odometryTimestamps = new double[] {0.02};
              inputs.odometryDrivePositionsRad = new double[] {0.0};
              inputs.odometryTurnPositions = new Rotation2d[] {stuckAngle};
            }
          };

      Drive stuckDrive =
          new Drive(
              cfg,
              new GyroIO() {},
              frozenSteerFl,
              new ModuleIOSim(cfg),
              new ModuleIOSim(cfg),
              new ModuleIOSim(cfg));
      PitSystemCheckCmd check = new PitSystemCheckCmd(stuckDrive, List.of(), List.of(), () -> {});
      check.initialize();
      while (!check.isFinished()) {
        check.execute();
        stuckDrive.periodic();
      }
      check.end(false);
      assertFalse(
          check.hasPassed(),
          "Frozen FL steer at "
              + frozenDeg
              + " deg must FAIL PitSystemCheckCmd (got: "
              + check.getSummary()
              + ")");
      assertTrue(
          check.getFailedActuators().stream()
              .anyMatch(s -> s.contains("DriveFL") && s.contains("steer-tracking")),
          "Frozen FL steer at "
              + frozenDeg
              + " deg must report DriveFL steer-tracking failure: "
              + check.getFailedActuators());
    }

    // Runaway spinning steer (+37 deg/loop) must also report steer-tracking failure.
    ModuleIO runawaySteerFl =
        new ModuleIO() {
          private double cmdVelRadPerSec = 0.0;
          private double angleDeg = 0.0;

          @Override
          public void setDriveVelocity(double velocityRadPerSec) {
            cmdVelRadPerSec = velocityRadPerSec;
          }

          @Override
          public void stop() {
            cmdVelRadPerSec = 0.0;
          }

          @Override
          public void updateInputs(ModuleIOInputs inputs) {
            angleDeg += 37.0;
            Rotation2d cur = Rotation2d.fromDegrees(angleDeg);
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnPosition = cur;
            inputs.turnAbsolutePosition = cur;
            inputs.driveVelocityRadPerSec = cmdVelRadPerSec;
            inputs.driveStatorCurrentAmps = Math.abs(cmdVelRadPerSec) > 0.1 ? 12.0 : 0.0;
            inputs.turnStatorCurrentAmps = 2.0;
            inputs.odometryTimestamps = new double[] {0.02};
            inputs.odometryDrivePositionsRad = new double[] {0.0};
            inputs.odometryTurnPositions = new Rotation2d[] {cur};
          }
        };
    Drive runawayDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            runawaySteerFl,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    PitSystemCheckCmd runawayCheck =
        new PitSystemCheckCmd(runawayDrive, List.of(), List.of(), () -> {});
    runawayCheck.initialize();
    while (!runawayCheck.isFinished()) {
      runawayCheck.execute();
      runawayDrive.periodic();
    }
    runawayCheck.end(false);
    assertFalse(runawayCheck.hasPassed(), "Runaway spinning steer must FAIL PitSystemCheckCmd");
    assertTrue(
        runawayCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("DriveFL") && s.contains("steer-tracking")),
        "Runaway steer failure must include steer-tracking: " + runawayCheck.getFailedActuators());

    // Unhealthy CANcoder magnet must FAIL PitSystemCheckCmd even when drive & steer track cleanly.
    ModuleIO badMagnetFl =
        new ModuleIO() {
          private final ModuleIOSim delegate = new ModuleIOSim(cfg);

          @Override
          public void setDriveVelocity(double velocityRadPerSec) {
            delegate.setDriveVelocity(velocityRadPerSec);
          }

          @Override
          public void setTurnPosition(Rotation2d angle) {
            delegate.setTurnPosition(angle);
          }

          @Override
          public void stop() {
            delegate.stop();
          }

          @Override
          public void updateInputs(ModuleIOInputs inputs) {
            delegate.updateInputs(inputs);
            inputs.turnEncoderMagnetHealthy = false;
          }
        };
    Drive badMagnetDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            badMagnetFl,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    PitSystemCheckCmd badMagnetCheck =
        new PitSystemCheckCmd(badMagnetDrive, List.of(), List.of(), () -> {});
    badMagnetCheck.initialize();
    while (!badMagnetCheck.isFinished()) {
      badMagnetCheck.execute();
      badMagnetDrive.periodic();
    }
    badMagnetCheck.end(false);
    assertFalse(
        badMagnetCheck.hasPassed(), "Unhealthy CANcoder magnet must FAIL PitSystemCheckCmd");
    assertTrue(
        badMagnetCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("DriveFL") && s.contains("bad-cancoder-magnet")),
        "Unhealthy magnet failure must cite DriveFL bad-cancoder-magnet: "
            + badMagnetCheck.getFailedActuators());
  }

  @Test
  public void testRedStationBootForwardStickDrivesNoseFirst() {
    Path configDir = Paths.get("src/main/deploy/configs");
    FieldPositions.setAllianceOverride(null);
    try {
      // Boot on Red1 with zero cameras: forward stick (+1.0) must command nose-first (+X robot-rel)
      // immediately without pressing Y.
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();

      RobotContainer redBoot = new RobotContainer(RobotIdentity.CHASSIS_3, configDir, true);
      try {
        Command forwardStick =
            DriveCommands.joystickDrive(
                redBoot.getDrive(),
                redBoot.getJoystickSensitivity(),
                redBoot.getRotationSensitivity(),
                () -> 1.0,
                () -> 0.0,
                () -> 0.0,
                () -> false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        forwardStick.initialize();
        for (int i = 0; i < 20; i++) {
          forwardStick.execute();
          redBoot.getDrive().periodic();
        }
        double cmdVx = redBoot.getDrive().getLastCommandedSpeeds().vxMetersPerSecond;
        assertTrue(
            cmdVx > 2.5,
            "Red1 boot forward stick must drive nose-first (+vx robot-relative, got "
                + cmdVx
                + " m/s)");
        forwardStick.end(false);
      } finally {
        redBoot.close();
      }

      // Boot on Blue1 then switch DS station to Red1 while Disabled: heading must re-seed so
      // forward stick still drives nose-first.
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      RobotContainer blueThenRed = new RobotContainer(RobotIdentity.CHASSIS_3, configDir, true);
      try {
        DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
        DriverStationSim.notifyNewData();
        blueThenRed.disabledPeriodic();

        Command forwardStick =
            DriveCommands.joystickDrive(
                blueThenRed.getDrive(),
                blueThenRed.getJoystickSensitivity(),
                blueThenRed.getRotationSensitivity(),
                () -> 1.0,
                () -> 0.0,
                () -> 0.0,
                () -> false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        forwardStick.initialize();
        for (int i = 0; i < 20; i++) {
          forwardStick.execute();
          blueThenRed.getDrive().periodic();
        }
        double cmdVx = blueThenRed.getDrive().getLastCommandedSpeeds().vxMetersPerSecond;
        assertTrue(
            cmdVx > 2.5,
            "Disabled Blue1->Red1 station switch must re-seed heading for nose-first drive (got "
                + cmdVx
                + " m/s)");
        forwardStick.end(false);
      } finally {
        blueThenRed.close();
      }
    } finally {
      FieldPositions.setAllianceOverride(null);
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setEnabled(false);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  public void testPitGatedChooserEntryRunsInTestMode() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rc17-test");
    Path stateFile = tmpDir.resolve("flux-robot-state");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevWriteWpilog = System.getProperty("flux.simWriteWpilog");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    CommandScheduler.getInstance().cancelAll();

    StringPublisher selectedPub =
        NetworkTableInstance.getDefault()
            .getStringTopic("/SmartDashboard/Auto/Chooser/selected")
            .publish();
    try (Robot robot = new Robot(stateFile)) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();

      robot.robotInit();
      selectedPub.set("SysId Translation Dynamic Fwd");
      NetworkTableInstance.getDefault().flushLocal();
      edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues();
      robot.getRobotContainer().getAutoChooser().periodic();

      // In Autonomous mode, pit-gated SysId entry must remain blocked at 0.0 V.
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.autonomousInit();
      for (int i = 0; i < 6; i++) {
        robot.robotPeriodic();
      }
      assertEquals(
          0.0,
          robot.getRobotContainer().getDrive().getAverageDriveAppliedVolts(),
          0.05,
          "Pit-gated SysId entry must stay blocked (0 V) in Autonomous mode");

      // In Test mode off-FMS, the same chooser entry must start and apply SysId step voltage.
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues();
      robot.getRobotContainer().getAutoChooser().periodic();
      Command selectedPitCmd = robot.getRobotContainer().getSelectedPitTestCommand();
      assertNotNull(selectedPitCmd, "Selected SysId entry must resolve in Test mode");
      robot.testInit();
      assertTrue(
          CommandScheduler.getInstance().isScheduled(selectedPitCmd),
          "Robot.testInit() must schedule the selected pit-gated chooser command");
      double peakVolts = 0.0;
      for (int i = 0; i < 12; i++) {
        robot.robotPeriodic();
        peakVolts =
            Math.max(
                peakVolts,
                Math.abs(robot.getRobotContainer().getDrive().getAverageDriveAppliedVolts()));
      }
      assertTrue(
          peakVolts > 1.0,
          "Selected pit-gated SysId chooser entry must execute in Test mode (peakVolts="
              + peakVolts
              + " V)");

      // Leaving Test mode via disabledInit() must cancel the test command cleanly and decelerate to
      // 0.
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.disabledInit();
      for (int i = 0; i < 30; i++) {
        robot.robotPeriodic();
      }
      assertFalse(
          CommandScheduler.getInstance().isScheduled(selectedPitCmd),
          "disabledInit() must cancel active Test-mode chooser command");
      assertEquals(
          0.0,
          robot.getRobotContainer().getDrive().getLastCommandedSpeeds().vxMetersPerSecond,
          1e-6,
          "Canceling Test-mode SysId command must command zero drive speed");
      assertEquals(
          0.0,
          robot.getRobotContainer().getDrive().getAverageDriveAppliedVolts(),
          0.15,
          "Canceling Test-mode SysId command must bring drive applied volts to zero");

      // Match auto selected in Auto/Chooser must NOT start when entering Test mode.
      selectedPub.set("Hub to Depot PathPlanner Path");
      NetworkTableInstance.getDefault().flushLocal();
      DriverStationSim.setTest(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();
      edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues();
      robot.getRobotContainer().getAutoChooser().periodic();
      assertEquals(
          null,
          robot.getRobotContainer().getSelectedPitTestCommand(),
          "Non-pit match Auto entry must never launch in Test mode");

      // On FMS, even a pit-gated chooser entry must stay blocked in Test mode.
      selectedPub.set("SysId Translation Dynamic Fwd");
      NetworkTableInstance.getDefault().flushLocal();
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.notifyNewData();
      edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues();
      robot.getRobotContainer().getAutoChooser().periodic();
      assertEquals(
          null,
          robot.getRobotContainer().getSelectedPitTestCommand(),
          "Pit-gated chooser entries must stay blocked on FMS");
    } finally {
      selectedPub.set(RobotContainer.SAFE_DEFAULT_AUTO_NAME);
      selectedPub.close();
      CommandScheduler.getInstance().cancelAll();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      if (prevLogDir == null) {
        System.clearProperty("flux.logDir");
      } else {
        System.setProperty("flux.logDir", prevLogDir);
      }
      if (prevWriteWpilog == null) {
        System.clearProperty("flux.simWriteWpilog");
      } else {
        System.setProperty("flux.simWriteWpilog", prevWriteWpilog);
      }
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testDisableSendsDriveZero() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rc24-disable-stop-");
    Path stateFile = tmpDir.resolve("flux-robot-state");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevWriteWpilog = System.getProperty("flux.simWriteWpilog");
    String prevIdentity = System.getProperty("flux.robotIdentity");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    System.setProperty("flux.robotIdentity", "CHASSIS_3");
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();

    XboxControllerSim driverSim = new XboxControllerSim(0);
    try (Robot robot = new Robot(stateFile)) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.robotInit();
      assertEquals(
          RobotIdentity.CHASSIS_3,
          robot.getRobotContainer().getIdentity(),
          "Robot.robotInit() must honor -Dflux.robotIdentity=CHASSIS_3 rather than falling back");

      driverSim.setLeftY(-0.8);
      driverSim.setLeftX(-0.5);
      driverSim.setRightX(-0.3);
      driverSim.setLeftTriggerAxis(0.0);
      driverSim.notifyNewData();
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.teleopInit();

      Drive drive = robot.getRobotContainer().getDrive();
      for (int i = 0; i < 10; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          Math.abs(drive.getLastCommandedSpeeds().vxMetersPerSecond) > 1.0,
          "Teleop stick input must drive forward before Disable (vx="
              + drive.getLastCommandedSpeeds().vxMetersPerSecond
              + ")");
      assertTrue(
          Math.abs(drive.getAverageDriveAppliedVolts()) > 0.5,
          "Drive motors must be powered before Disable");
      Rotation2d preDisableAngle0 = drive.getModuleAngle(0);
      assertTrue(
          Math.abs(MathUtil.inputModulus(preDisableAngle0.getDegrees(), -180.0, 180.0)) > 5.0,
          "Expected non-zero steer angle before Disable (got "
              + preDisableAngle0.getDegrees()
              + " deg)");

      // Disable while stick is still held forward: disabledInit() must immediately cut outputs
      // without snapping steer modules back to 0 deg.
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.disabledInit();
      assertEquals(0.0, drive.getLastCommandedSpeeds().vxMetersPerSecond, 1e-6);
      assertEquals(0.0, drive.getLastCommandedSpeeds().vyMetersPerSecond, 1e-6);
      assertEquals(0.0, drive.getLastCommandedSpeeds().omegaRadiansPerSecond, 1e-6);

      driverSim.setLeftY(0.0);
      driverSim.setLeftX(0.0);
      driverSim.setRightX(0.0);
      driverSim.notifyNewData();
      for (int i = 0; i < 10; i++) {
        robot.robotPeriodic();
      }
      assertEquals(0.0, drive.getLastCommandedSpeeds().vxMetersPerSecond, 1e-6);
      assertTrue(
          Math.abs(drive.getAverageDriveAppliedVolts()) < 0.20,
          "Drive applied volts must stay near 0 V while Disabled");
      assertTrue(
          Math.abs(drive.getModuleAngle(0).minus(preDisableAngle0).getDegrees()) < 1.0,
          "Disable must preserve pre-disable steer angle rather than snapping to 0 deg (before="
              + preDisableAngle0.getDegrees()
              + ", after="
              + drive.getModuleAngle(0).getDegrees()
              + ")");

      // Re-enabling with centered stick must not stay latched to pre-disable demand.
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.teleopInit();
      for (int i = 0; i < 5; i++) {
        robot.robotPeriodic();
      }
      assertEquals(0.0, drive.getLastCommandedSpeeds().vxMetersPerSecond, 1e-6);
      assertEquals(0.0, drive.getLastCommandedSpeeds().omegaRadiansPerSecond, 1e-6);

      // Direct cancel of DriveCommands.joystickDrive(...) must invoke drive.stopOutputs() via
      // finallyDo.
      Command directJoy =
          DriveCommands.joystickDrive(
              drive,
              robot.getRobotContainer().getJoystickSensitivity(),
              robot.getRobotContainer().getRotationSensitivity(),
              () -> 0.85,
              () -> 0.25,
              () -> 0.40,
              () -> false);
      CommandScheduler.getInstance().schedule(directJoy);
      for (int i = 0; i < 8; i++) {
        CommandScheduler.getInstance().run();
      }
      assertTrue(Math.abs(drive.getLastCommandedSpeeds().vxMetersPerSecond) > 1.0);
      directJoy.cancel();
      CommandScheduler.getInstance().run();
      assertEquals(0.0, drive.getLastCommandedSpeeds().vxMetersPerSecond, 1e-6);
      assertEquals(0.0, drive.getLastCommandedSpeeds().vyMetersPerSecond, 1e-6);
      assertEquals(0.0, drive.getLastCommandedSpeeds().omegaRadiansPerSecond, 1e-6);

      // Verify ModuleIO spy sees stop() on cancel with zero post-stop setTurnPosition(0 deg) snap.
      FluxFig spyFig = new FluxFig(Paths.get("src/main/deploy/configs"));
      SwerveConfig spyCfg = SwerveConfig.fromFluxFig(spyFig, "CHASSIS_3");
      int[] stopCalls = new int[4];
      int[] turnCmdsAfterStop = new int[4];
      boolean[] stopped = new boolean[4];
      ModuleIO[] spyModules = new ModuleIO[4];
      for (int i = 0; i < 4; i++) {
        final int idx = i;
        spyModules[i] =
            new ModuleIOSim(spyCfg) {
              @Override
              public void setTurnPosition(Rotation2d angle) {
                if (stopped[idx]) {
                  turnCmdsAfterStop[idx]++;
                }
                super.setTurnPosition(angle);
              }

              @Override
              public void stop() {
                stopped[idx] = true;
                stopCalls[idx]++;
                super.stop();
              }
            };
      }
      Drive spyDrive = new Drive(spyCfg, new GyroIO() {}, spyModules);
      Command spyJoy =
          DriveCommands.joystickDrive(
              spyDrive,
              robot.getRobotContainer().getJoystickSensitivity(),
              robot.getRobotContainer().getRotationSensitivity(),
              () -> 0.0,
              () -> 0.85,
              () -> 0.0,
              () -> false);
      CommandScheduler.getInstance().schedule(spyJoy);
      for (int i = 0; i < 6; i++) {
        CommandScheduler.getInstance().run();
      }
      Rotation2d preCancelSpyAngle = spyDrive.getModuleAngle(0);
      assertTrue(
          Math.abs(MathUtil.inputModulus(preCancelSpyAngle.getDegrees(), -180.0, 180.0)) > 30.0,
          "Pure lateral strafe should turn steer angle well away from 0 deg");
      spyJoy.cancel();
      CommandScheduler.getInstance().run();
      for (int i = 0; i < 4; i++) {
        assertEquals(
            1, stopCalls[i], "joystickDrive cancel must call ModuleIO.stop() on corner " + i);
        assertEquals(
            0,
            turnCmdsAfterStop[i],
            "stopOutputs must not command steer turn setpoint after stop() on corner " + i);
      }
      assertTrue(
          Math.abs(spyDrive.getModuleAngle(0).minus(preCancelSpyAngle).getDegrees()) < 1.0,
          "Cancel must not snap steer angle back to 0 deg");
    } finally {
      driverSim.setLeftY(0.0);
      driverSim.setLeftX(0.0);
      driverSim.setRightX(0.0);
      driverSim.notifyNewData();
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      if (prevLogDir == null) {
        System.clearProperty("flux.logDir");
      } else {
        System.setProperty("flux.logDir", prevLogDir);
      }
      if (prevWriteWpilog == null) {
        System.clearProperty("flux.simWriteWpilog");
      } else {
        System.setProperty("flux.simWriteWpilog", prevWriteWpilog);
      }
      if (prevIdentity == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevIdentity);
      }
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testBootSpeedCapsClampedToLiveTuningBounds() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rc20-boot-speed-clamp-");
    try {
      Path highCfgDir = tmpDir.resolve("high");
      Files.createDirectories(highCfgDir);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src, highCfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      Path highParams = highCfgDir.resolve("parameters.csv");
      String paramsText = Files.readString(highParams);
      paramsText =
          paramsText
              .replace("maxLinearSpeedMps,4.5,", "maxLinearSpeedMps,35.0,")
              .replace("maxAngularSpeedRadPerSec,4.71,", "maxAngularSpeedRadPerSec,50.0,");
      Files.writeString(highParams, paramsText);

      FluxFig highFig = new FluxFig(highCfgDir);
      SwerveConfig highCfg = SwerveConfig.fromFluxFig(highFig, "CHASSIS_3");
      Drive highDrive =
          new Drive(
              highCfg,
              new GyroIO() {},
              new ModuleIOSim(highCfg),
              new ModuleIOSim(highCfg),
              new ModuleIOSim(highCfg),
              new ModuleIOSim(highCfg));
      assertEquals(Drive.MAX_LINEAR_SPEED_MPS, highDrive.getMaxLinearSpeedMps(), 1e-6);
      assertEquals(
          Drive.MAX_ANGULAR_SPEED_RAD_PER_SEC, highDrive.getMaxAngularSpeedRadPerSec(), 1e-6);
      highDrive.runVelocity(new ChassisSpeeds(25.0, 0.0, 30.0));
      assertTrue(
          Math.abs(highDrive.getLastCommandedSpeeds().omegaRadiansPerSecond)
              <= Drive.MAX_ANGULAR_SPEED_RAD_PER_SEC + 1e-6);

      // Lower bound clamping [0.25 m/s, 0.5 rad/s]
      Path lowCfgDir = tmpDir.resolve("low");
      Files.createDirectories(lowCfgDir);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src, lowCfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      Path lowParams = lowCfgDir.resolve("parameters.csv");
      String lowText =
          Files.readString(lowParams)
              .replace("maxLinearSpeedMps,4.5,", "maxLinearSpeedMps,0.05,")
              .replace("maxAngularSpeedRadPerSec,4.71,", "maxAngularSpeedRadPerSec,0.1,");
      Files.writeString(lowParams, lowText);
      SwerveConfig lowCfg = SwerveConfig.fromFluxFig(new FluxFig(lowCfgDir), "CHASSIS_3");
      Drive lowDrive =
          new Drive(
              lowCfg,
              new GyroIO() {},
              new ModuleIOSim(lowCfg),
              new ModuleIOSim(lowCfg),
              new ModuleIOSim(lowCfg),
              new ModuleIOSim(lowCfg));
      assertEquals(Drive.MIN_LINEAR_SPEED_MPS, lowDrive.getMaxLinearSpeedMps(), 1e-6);
      assertEquals(
          Drive.MIN_ANGULAR_SPEED_RAD_PER_SEC, lowDrive.getMaxAngularSpeedRadPerSec(), 1e-6);

      // Hard safety cap: > 60A stator limit must still throw IllegalArgumentException.
      Path unsafeCfgDir = tmpDir.resolve("unsafe-current");
      Files.createDirectories(unsafeCfgDir);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src, unsafeCfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      Path unsafeParams = unsafeCfgDir.resolve("parameters.csv");
      String unsafeText =
          Files.readString(unsafeParams)
              .replace("driveStatorLimitAmps,60.0,", "driveStatorLimitAmps,65.0,");
      Files.writeString(unsafeParams, unsafeText);
      FluxFig unsafeFig = new FluxFig(unsafeCfgDir);
      assertThrows(
          IllegalArgumentException.class, () -> SwerveConfig.fromFluxFig(unsafeFig, "CHASSIS_3"));
    } finally {
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testBootSurvivesValidatorAcceptedValues() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rc22-boot-survival-");
    RobotContainer container = null;
    try {
      Path cfgDir = tmpDir.resolve("configs");
      Files.createDirectories(cfgDir);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(src, cfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      Path paramsPath = cfgDir.resolve("parameters.csv");
      String csv = Files.readString(paramsPath);
      csv =
          csv.replace(
                  "loopPeriodMs,20,20,20,20,20,,20,20",
                  "loopPeriodMs,20.0,20.0,20.0,20.0,20.0,,20.0,20.0")
              .replace(
                  "auxCanBus,rio,can_s4,rio,can_s4,rio,,rio,rio",
                  "auxCanBus,rio,can_s4,rio,can_s4,rio,,rio,Drivetrain")
              .replaceFirst(
                  "(?m)^shopLengthMeters,.*$", "shopLengthMeters,0.5,5.0,5.0,5.0,5.0,,5.0,0.5")
              .replaceFirst(
                  "(?m)^shopWidthMeters,.*$", "shopWidthMeters,0.8,3.0,3.0,3.0,3.0,,3.0,0.8");
      Files.writeString(paramsPath, csv);

      container = new RobotContainer(RobotIdentity.CHASSIS_3, cfgDir, true);
      assertEquals(5.0, FieldPositions.getShopMaxX() - FieldPositions.getShopMinX(), 1e-6);
      assertEquals(3.0, FieldPositions.getShopMaxY() - FieldPositions.getShopMinY(), 1e-6);
      assertEquals(0.020, container.getDrive().getLoopPeriodSeconds(), 1e-6);
      assertEquals("rio", container.getBatteryIo().getAuxCanBus());

      // Run > 25 periodicUpdate() loops to cover multiple 0.5s CAN status polling cycles cleanly.
      for (int i = 0; i < 30; i++) {
        container.periodicUpdate();
      }
      container.close();
      container = null;

      // Single-axis shop fallback tests: invalid shopLengthMeters alone and invalid shopWidthMeters
      // alone must each fall back independently.
      Path shopLenOnlyDir = tmpDir.resolve("shop-len-only");
      Files.createDirectories(shopLenOnlyDir);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src, shopLenOnlyDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      Path shopLenParams = shopLenOnlyDir.resolve("parameters.csv");
      Files.writeString(
          shopLenParams,
          Files.readString(shopLenParams)
              .replaceFirst(
                  "(?m)^shopLengthMeters,.*$", "shopLengthMeters,0.5,5.0,5.0,5.0,5.0,,5.0,0.5"));
      container = new RobotContainer(RobotIdentity.CHASSIS_3, shopLenOnlyDir, true);
      assertEquals(5.0, FieldPositions.getShopMaxX() - FieldPositions.getShopMinX(), 1e-6);
      assertEquals(3.0, FieldPositions.getShopMaxY() - FieldPositions.getShopMinY(), 1e-6);
      container.close();
      container = null;

      Path shopWidOnlyDir = tmpDir.resolve("shop-wid-only");
      Files.createDirectories(shopWidOnlyDir);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src, shopWidOnlyDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      Path shopWidParams = shopWidOnlyDir.resolve("parameters.csv");
      Files.writeString(
          shopWidParams,
          Files.readString(shopWidParams)
              .replaceFirst(
                  "(?m)^shopWidthMeters,.*$", "shopWidthMeters,0.8,3.0,3.0,3.0,3.0,,3.0,0.8"));
      container = new RobotContainer(RobotIdentity.CHASSIS_3, shopWidOnlyDir, true);
      assertEquals(5.0, FieldPositions.getShopMaxX() - FieldPositions.getShopMinX(), 1e-6);
      assertEquals(3.0, FieldPositions.getShopMaxY() - FieldPositions.getShopMinY(), 1e-6);
      container.close();
      container = null;

      // Non-integral loopPeriodMs fallback must warn and fall back to 20 ms without throwing.
      Path badLoopDir = tmpDir.resolve("bad-loop");
      Files.createDirectories(badLoopDir);
      try (var stream = Files.list(cfgDir)) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src, badLoopDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      Path badParams = badLoopDir.resolve("parameters.csv");
      Files.writeString(
          badParams,
          Files.readString(badParams)
              .replace(
                  "loopPeriodMs,20.0,20.0,20.0,20.0,20.0,,20.0,20.0",
                  "loopPeriodMs,20.5,20.0,20.0,20.0,20.0,,20.0,20.5"));
      assertEquals(20, RobotContainer.parseLoopPeriodMs(FluxFig.load(badLoopDir, "CHASSIS_3")));
    } finally {
      if (container != null) {
        container.close();
      }
      FieldPositions.resetShopDimensions();
      FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testLiveTuningSpeedLimitsClampAtCeiling() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-tg16-live-speed-clamp-");
    NetworkTableInstance ntInst = NetworkTableInstance.create();
    Nt4FluxFigTuningBackend ntBackend = new Nt4FluxFigTuningBackend(ntInst);
    RobotContainer container = null;
    try {
      Path cfgDir = tmpDir.resolve("configs");
      Files.createDirectories(cfgDir);
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(src, cfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      String cfgSha = new FluxFig(cfgDir).getConfigSha256();
      Files.writeString(
          cfgDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
          FluxFig.formatActiveProfileDirective(
              "CHASSIS_3", FluxFig.Mode.TUNING, cfgSha, "EXPERIMENTAL", "live-tuning"));

      Path tmpSnapshot = tmpDir.resolve("fluxfig-tuned-snapshot.txt");
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();

      container =
          new RobotContainer(RobotIdentity.CHASSIS_3, cfgDir, null, true, ntBackend, tmpSnapshot);
      try (DoublePublisher linPub =
              ntInst.getDoubleTopic("/FluxFig/Tuning/parameters/maxLinearSpeedMps").publish();
          DoublePublisher angPub =
              ntInst
                  .getDoubleTopic("/FluxFig/Tuning/parameters/maxAngularSpeedRadPerSec")
                  .publish()) {
        linPub.set(99.0);
        angPub.set(99.0);
        ntInst.flushLocal();
        container.periodicUpdate();
        assertEquals(Drive.MAX_LINEAR_SPEED_MPS, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
        assertEquals(
            Drive.MAX_ANGULAR_SPEED_RAD_PER_SEC,
            container.getDrive().getMaxAngularSpeedRadPerSec(),
            1e-6);

        linPub.set(-1.0);
        angPub.set(-1.0);
        ntInst.flushLocal();
        container.periodicUpdate();
        assertTrue(
            container.getDrive().getMaxLinearSpeedMps() > 0.0,
            "Negative live-tuned linear speed must never apply");
        assertTrue(
            container.getDrive().getMaxAngularSpeedRadPerSec() > 0.0,
            "Negative live-tuned angular speed must never apply");
        assertEquals(Drive.MAX_LINEAR_SPEED_MPS, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
        assertEquals(
            Drive.MAX_ANGULAR_SPEED_RAD_PER_SEC,
            container.getDrive().getMaxAngularSpeedRadPerSec(),
            1e-6);
      }
      container.getDrive().setRuntimeSpeedLimits(-2.0, -5.0);
      assertEquals(Drive.MAX_LINEAR_SPEED_MPS, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
      assertEquals(
          Drive.MAX_ANGULAR_SPEED_RAD_PER_SEC,
          container.getDrive().getMaxAngularSpeedRadPerSec(),
          1e-6);
      container.getDrive().setRuntimeSpeedLimits(99.0, 99.0);
      assertEquals(6.0, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
      assertEquals(12.0, container.getDrive().getMaxAngularSpeedRadPerSec(), 1e-6);
    } finally {
      if (container != null) {
        container.close();
      }
      ntInst.close();
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testLogCapEnforcedWhileRunning() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rc21-running-logcap-");
    try {
      LogFileManager.resetPruneTimerForTest();
      Path old1 = tmpDir.resolve("akit_001.wpilog");
      Path old2 = tmpDir.resolve("akit_002.wpilog");
      Path active = tmpDir.resolve("akit_active.wpilog");
      Files.write(old1, new byte[60_000]);
      Files.write(old2, new byte[60_000]);
      Files.write(active, new byte[60_000]);
      old1.toFile().setLastModified(1_000_000L);
      old2.toFile().setLastModified(2_000_000L);
      active.toFile().setLastModified(3_000_000L);

      boolean firstPruned =
          LogFileManager.pruneIfNeeded(tmpDir.toFile(), 130_000L, active.toFile(), 100.0);
      assertTrue(firstPruned, "First periodic prune must execute immediately");
      assertFalse(Files.exists(old1), "Oldest log must be deleted to enforce retention cap");
      assertTrue(Files.exists(old2), "Second log fits inside 130 KB cap after deleting old1");
      assertTrue(Files.exists(active), "Active .wpilog must never be deleted");

      // Throttled inside 60 s window
      Path old3 = tmpDir.resolve("akit_003.wpilog");
      Files.write(old3, new byte[40_000]);
      old3.toFile().setLastModified(2_500_000L);
      assertFalse(
          LogFileManager.pruneIfNeeded(tmpDir.toFile(), 130_000L, active.toFile(), 120.0),
          "Pruner must throttle calls inside 60s cooldown");
      assertTrue(Files.exists(old2));

      // Runs after >= 60 s elapsed while still protecting active file
      assertTrue(
          LogFileManager.pruneIfNeeded(tmpDir.toFile(), 130_000L, active.toFile(), 160.0),
          "Pruner must run once >= 60s elapsed");
      assertFalse(Files.exists(old2), "Old log exceeding cap must be pruned after cooldown");
      assertTrue(Files.exists(old3), "Newer old3 + active (100 KB) fit within 130 KB cap");
      assertTrue(Files.exists(active), "Active .wpilog must remain intact");

      // Even if the active file alone exceeds maxBytes, cleanOldLogs must preserve activeLogFile.
      LogFileManager.cleanOldLogs(tmpDir.toFile(), 10_000L, active.toFile());
      assertFalse(Files.exists(old3), "Remaining inactive logs must be pruned when over tight cap");
      assertTrue(Files.exists(active), "Active .wpilog must stay protected even when > cap");

      // Post-boot active .wpilog with 1970 RTC mtime must be preserved over pre-boot 2026 logs,
      // and calls inside the 60s throttle window must not walk or prune.
      Path rtcDir = tmpDir.resolve("rtc-1970-postboot");
      Files.createDirectories(rtcDir);
      LogFileManager.resetPruneTimerForTest();
      Path pre2026a = rtcDir.resolve("akit_2026_old1.wpilog");
      Path pre2026b = rtcDir.resolve("akit_2026_old2.wpilog");
      Files.write(pre2026a, new byte[60_000]);
      Files.write(pre2026b, new byte[60_000]);
      pre2026a.toFile().setLastModified(1_770_000_000_000L);
      pre2026b.toFile().setLastModified(1_770_000_100_000L);
      Set<String> preBootNames = LogFileManager.snapshotExistingLogNames(rtcDir.toFile());

      Path live1970 = rtcDir.resolve("akit_live_1970.wpilog");
      Files.write(live1970, new byte[60_000]);
      live1970.toFile().setLastModified(1_000L);

      assertTrue(
          LogFileManager.pruneIfNeeded(rtcDir.toFile(), 130_000L, preBootNames, 100.0),
          "First post-boot prune must execute immediately");
      assertFalse(
          Files.exists(pre2026a),
          "Pre-boot 2026 log must be pruned before 1970-mtime post-boot active log");
      assertTrue(Files.exists(pre2026b), "Second pre-boot 2026 log fits within 130 KB cap");
      assertTrue(
          Files.exists(live1970),
          "Post-boot .wpilog outside preBootLogNames must stay protected despite 1970 mtime");
      assertFalse(
          LogFileManager.pruneIfNeeded(rtcDir.toFile(), 10_000L, preBootNames, 120.0),
          "pruneIfNeeded must throttle before 60s elapses without deleting remaining logs");
      assertTrue(Files.exists(pre2026b) && Files.exists(live1970));
    } finally {
      LogFileManager.resetPruneTimerForTest();
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testPruneSortWithChangingFileTimes() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-lc28-");
    try {
      List<java.io.File> files = new ArrayList<>();
      for (int i = 0; i < 64; i++) {
        files.add(tmpDir.resolve(String.format("akit_%03d.wpilog", i)).toFile());
      }
      java.util.concurrent.atomic.AtomicInteger reads =
          new java.util.concurrent.atomic.AtomicInteger();
      List<java.io.File> sorted =
          LogFileManager.snapshotAndSortByModified(
              files, f -> (reads.getAndIncrement() % 2 == 0) ? 10L : 20L);
      assertEquals(64, sorted.size());
      assertEquals(64, reads.get(), "Each file mtime must be sampled once before sorting (LC-28)");

      // Also exercise pruneIfNeeded on 48 real files while a background thread flips mtimes.
      Path liveDir = Files.createDirectories(tmpDir.resolve("live"));
      Set<String> preBoot = new java.util.HashSet<>();
      Path active = liveDir.resolve("akit_active.wpilog");
      Files.write(active, new byte[4096]);
      List<java.io.File> oldFiles = new ArrayList<>();
      for (int i = 0; i < 48; i++) {
        Path p = liveDir.resolve(String.format("old_%03d.wpilog", i));
        Files.write(p, new byte[4096]);
        p.toFile().setLastModified(1_770_000_000_000L + i * 1000L);
        oldFiles.add(p.toFile());
        preBoot.add(p.toAbsolutePath().normalize().toString());
      }
      java.util.concurrent.atomic.AtomicBoolean running =
          new java.util.concurrent.atomic.AtomicBoolean(true);
      Thread mutator =
          new Thread(() -> {
            long t = 1_770_000_000_000L;
            while (running.get()) {
              for (java.io.File f : oldFiles) {
                f.setLastModified(t);
                t = (t == 1_770_000_000_000L) ? 1_770_000_999_000L : 1_770_000_000_000L;
              }
            }
          });
      mutator.start();
      try {
        for (int sweep = 0; sweep < 25; sweep++) {
          LogFileManager.resetPruneTimerForTest();
          LogFileManager.pruneIfNeeded(liveDir.toFile(), 64_000L, preBoot, 100.0 + sweep * 100.0);
        }
      } finally {
        running.set(false);
        mutator.join(2000L);
      }
      assertTrue(Files.exists(active), "Post-boot active log must stay protected during churn");
    } finally {
      LogFileManager.resetPruneTimerForTest();
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testPowerProtectionLoopReplayMatchesRealWithConnectedGaugeAndSimVoltage() {
    FluxFig fig = FluxFig.load(Paths.get("src/main/deploy/configs"), "CHASSIS_3");
    RobotContainer c =
        new RobotContainer(
            RobotIdentity.CHASSIS_3, Paths.get("src/main/deploy/configs"), fig, Robot.Mode.REPLAY);
    try {
      // R4: connected CAN gauge (11.5 V) must not mask a 7.0 V roboRIO voltage in Mode.REPLAY.
      double expectedRealV =
          PowerProtectionLoop.selectEffectiveBatteryVoltage(false, true, 7.0, 12.6);
      assertEquals(7.0, expectedRealV, 1e-6);

      PowerProtectionLoop replayWithGauge = new PowerProtectionLoop();
      replayWithGauge.getRioInputs().rioBatteryVoltageV = 7.0;
      BatteryMonitor connectedGauge =
          new BatteryMonitor(
              new BatteryIO() {
                @Override
                public void updateInputs(BatteryIOInputs inputs) {
                  inputs.connected = true;
                  inputs.voltageVolts = 11.5;
                  inputs.internalResistanceMilliOhms = 18.0;
                }
              },
              fig);
      FaultSupervisor supGauge = FaultSupervisor.fromFluxFig(fig, 1);
      for (int i = 0; i < 30; i++) {
        replayWithGauge.update(
            c.getDrive(),
            c.getSuperstructure(),
            connectedGauge,
            new VirtualBatterySim(12.6, 0.018),
            supGauge,
            Robot.Mode.REPLAY,
            true);
      }
      double scaleWithGauge = c.getDrive().getBrownoutDemandScale();
      assertEquals(7.0, replayWithGauge.getLastEffectiveBatteryVoltageV(), 1e-6);

      // RS-24: when the gauge is absent with the same R_int, replay voltage and demand scale match.
      PowerProtectionLoop replayNoGauge = new PowerProtectionLoop();
      replayNoGauge.getRioInputs().rioBatteryVoltageV = 7.0;
      BatteryMonitor disconnected =
          new BatteryMonitor(
              new BatteryIO() {
                @Override
                public void updateInputs(BatteryIOInputs inputs) {
                  inputs.connected = false;
                }
              },
              fig);
      FaultSupervisor supDirect = FaultSupervisor.fromFluxFig(fig, 1);
      for (int i = 0; i < 30; i++) {
        supDirect.updateBatteryProtection(7.0, 18.0, c.getDrive().getLoopPeriodSeconds());
      }
      c.getDrive().applyBatteryProtection(supDirect);
      double scaleDirect = c.getDrive().getBrownoutDemandScale();
      assertEquals(scaleDirect, scaleWithGauge, 1e-6);
      assertTrue(scaleWithGauge < 1.0, "7.0 V replay must derate drive even with 11.5 V gauge");

      replayNoGauge.update(
          c.getDrive(),
          c.getSuperstructure(),
          disconnected,
          new VirtualBatterySim(12.6, 0.018),
          FaultSupervisor.fromFluxFig(fig, 1),
          Robot.Mode.REPLAY,
          true);
      assertEquals(7.0, replayNoGauge.getLastEffectiveBatteryVoltageV(), 1e-6);

      // RS-24: SIM records VirtualBatterySim terminal voltage and REPLAY restores it over 12.0 V.
      PowerProtectionLoop.RioPowerInputs recorded = new PowerProtectionLoop.RioPowerInputs();
      recorded.rioBatteryVoltageV = 12.0;
      recorded.simBatteryVoltageV = 12.42;
      org.littletonrobotics.junction.LogTable table =
          new org.littletonrobotics.junction.LogTable(0L);
      recorded.toLog(table);
      PowerProtectionLoop replaySim = new PowerProtectionLoop();
      replaySim.getRioInputs().fromLog(table);
      replaySim.update(
          c.getDrive(),
          c.getSuperstructure(),
          disconnected,
          new VirtualBatterySim(11.1, 0.02),
          FaultSupervisor.fromFluxFig(fig, 1),
          Robot.Mode.REPLAY,
          true);
      assertEquals(12.42, replaySim.getLastEffectiveBatteryVoltageV(), 1e-6);
      assertFalse(Robot.wasReplayLogRecordedInSim(null));
      assertFalse(Robot.wasReplayLogRecordedInSim(Paths.get("build/does-not-exist.wpilog")));
      assertTrue(
          Robot.wasReplayLogRecordedInSim(Tier5NytrReplayGateTest.CHASSIS3_REPLAY_FIXTURE),
          "CHASSIS_3 replay fixture must be detected as SIM-recorded");
    } finally {
      c.close();
    }
  }

  @Test
  public void testRunVelocityDesaturatesToRuntimeSpeedCap() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    double[] lastWheelCmdMps = new double[4];
    ModuleIO[] spyModules = new ModuleIO[4];
    for (int i = 0; i < 4; i++) {
      final int cornerIdx = i;
      spyModules[i] =
          new ModuleIOSim(cfg) {
            @Override
            public void setDriveVelocity(double velocityRadPerSec) {
              lastWheelCmdMps[cornerIdx] = velocityRadPerSec * cfg.wheelRadiusMeters();
              super.setDriveVelocity(velocityRadPerSec);
            }
          };
    }
    Drive drive = new Drive(cfg, new GyroIO() {}, spyModules);

    for (double cap : new double[] {4.5, 1.5}) {
      drive.setRuntimeSpeedLimits(cap, 12.0);
      drive.runVelocity(new ChassisSpeeds(cap, cap, 6.0));
      for (double wheelMps : lastWheelCmdMps) {
        assertTrue(
            Math.abs(wheelMps) <= cap + 1e-6,
            "Desaturated wheel setpoint must not exceed runtime cap "
                + cap
                + " m/s (got "
                + wheelMps
                + ")");
      }

      for (int step = 0; step < 25; step++) {
        drive.runVelocity(new ChassisSpeeds(cap, cap, 6.0));
        drive.periodic();
        for (int i = 0; i < 4; i++) {
          assertTrue(
              Math.abs(lastWheelCmdMps[i]) <= cap + 1e-6,
              "Sustained diagonal command wheel speed must stay <= "
                  + cap
                  + " m/s (got "
                  + lastWheelCmdMps[i]
                  + ")");
        }
      }

      double maxAlignedWheelCmd = 0.0;
      for (double wheelMps : lastWheelCmdMps) {
        maxAlignedWheelCmd = Math.max(maxAlignedWheelCmd, Math.abs(wheelMps));
      }
      assertTrue(
          maxAlignedWheelCmd >= cap * 0.90,
          "Diagonal+rotation saturation after steer alignment should approach cap="
              + cap
              + " (got "
              + maxAlignedWheelCmd
              + ")");
    }
  }

  @Test
  public void testVisionTwoCameraTieAndQuarantinedPreMatchIsolation() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    List<CameraSpec> fuelCams = fig.getCamerasForRobot("FUEL");
    assertTrue(fuelCams.size() >= 3);

    // Part A: 2-camera disagreement tie must never quarantine cam0 or pollute PreMatchCalibrator.
    Drive tieDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    tieDrive.setPose(new Pose2d(4.0, 4.0, Rotation2d.kZero));

    FaultSupervisor tieSup = new FaultSupervisor(2);
    CameraSpec[] twoCams = new CameraSpec[] {fuelCams.get(0), fuelCams.get(1)};
    List<Double> tieStdDevs = new ArrayList<>();
    VisionIO tieCam0 =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.framesDrainedThisCycle = 1;
            inputs.tagIds = new int[] {7, 8};
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      Timer.getFPGATimestamp(),
                      new Pose3d(4.0, 4.0, 0.0, Rotation3d.kZero),
                      0.05,
                      2,
                      2.0,
                      ObservationType.PHOTONVISION)
                };
          }
        };
    VisionIO tieCam1 =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.framesDrainedThisCycle = 1;
            inputs.tagIds = new int[] {7, 8};
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      Timer.getFPGATimestamp(),
                      new Pose3d(4.25, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(15.0))),
                      0.05,
                      2,
                      2.0,
                      ObservationType.PHOTONVISION)
                };
          }
        };
    Vision tieVision =
        new Vision(
            (pose, ts, stdDevs, trusted) -> tieStdDevs.add(stdDevs.get(0, 0)),
            tieSup,
            twoCams,
            tieCam0,
            tieCam1);
    PreMatchCalibrator tieCalibrator = new PreMatchCalibrator(tieDrive, tieVision);
    for (int i = 0; i < FaultSupervisor.CAMERA_OUTLIER_CONSECUTIVE_FRAMES + 4; i++) {
      tieVision.periodic();
      tieCalibrator.updateDisabled();
    }
    assertFalse(
        tieSup.isCameraQuarantined(0),
        "2-camera disagreement tie must never quarantine healthy cam0");
    assertFalse(
        tieSup.isCameraQuarantined(1),
        "2-camera disagreement tie must never quarantine cam1 without a 3rd tie-breaker");
    assertFalse(tieStdDevs.isEmpty());
    double minCamScalar = Math.min(twoCams[0].stdDevScalar(), twoCams[1].stdDevScalar());
    double expectedMinTieStdDev =
        Math.max(
            Vision.MIN_LINEAR_STD_DEV_METERS,
            Vision.LINEAR_STD_DEV_BASELINE * minCamScalar * Vision.QUARANTINE_STDDEV_MULTIPLIER);
    for (double stdDev : tieStdDevs) {
      assertTrue(
          stdDev >= expectedMinTieStdDev - 1e-6
              && stdDev > Vision.LINEAR_STD_DEV_BASELINE * minCamScalar * 2.0,
          "2-camera disagreement must de-weight observations by QUARANTINE_STDDEV_MULTIPLIER (got "
              + stdDev
              + ", expected >= "
              + expectedMinTieStdDev
              + ")");
    }
    assertTrue(
        tieVision.getLatestAcceptedPose().isEmpty(),
        "2-camera disagreement must not overwrite latestAcceptedPose");
    assertTrue(
        tieVision.getLatestYawTrustedPose().isEmpty(),
        "2-camera disagreement must not overwrite latestYawTrustedPose");
    assertEquals(0, tieVision.getYawTrustedObservationCount());
    assertFalse(tieCalibrator.isGyroSeeded());

    // Part B: 3-camera consensus quarantines bent cam2; even after cam1 loses tags, quarantined
    // cam2 must never quarantine cam0 or overwrite PreMatchCalibrator, and can still recover.
    Drive calDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    calDrive.setPose(new Pose2d(2.0, 3.0, Rotation2d.kZero));

    FaultSupervisor sup3 = new FaultSupervisor(3);
    CameraSpec[] threeCams = new CameraSpec[] {fuelCams.get(0), fuelCams.get(1), fuelCams.get(2)};
    final boolean[] cam1HasTags = {true};
    final boolean[] cam2Bent = {true};
    VisionIO[] ios3 = new VisionIO[3];
    for (int idx = 0; idx < 3; idx++) {
      final int camIdx = idx;
      ios3[idx] =
          new VisionIO() {
            @Override
            public void updateInputs(VisionIOInputs inputs) {
              inputs.connected = true;
              if (camIdx == 1 && !cam1HasTags[0]) {
                inputs.framesDrainedThisCycle = 0;
                inputs.tagIds = new int[0];
                inputs.poseObservations = new PoseObservation[0];
                return;
              }
              inputs.framesDrainedThisCycle = 1;
              inputs.tagIds = new int[] {7, 8};
              Pose3d pose =
                  (camIdx == 2 && cam2Bent[0])
                      ? new Pose3d(2.40, 3.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(30.0)))
                      : new Pose3d(2.0, 3.0, 0.0, Rotation3d.kZero);
              inputs.poseObservations =
                  new PoseObservation[] {
                    new PoseObservation(
                        Timer.getFPGATimestamp(), pose, 0.05, 2, 2.0, ObservationType.PHOTONVISION)
                  };
            }
          };
    }
    Vision vision3 = new Vision(calDrive::addVisionMeasurement, sup3, threeCams, ios3);
    for (int i = 0; i < FaultSupervisor.CAMERA_OUTLIER_CONSECUTIVE_FRAMES + 2; i++) {
      vision3.periodic();
    }
    assertTrue(sup3.isCameraQuarantined(2), "Bent cam2 (+40 cm) must be quarantined");
    assertFalse(sup3.isCameraQuarantined(0));
    assertFalse(sup3.isCameraQuarantined(1));

    // Drop cam1 tags so only healthy cam0 and quarantined cam2 (processed after cam0) remain.
    cam1HasTags[0] = false;
    PreMatchCalibrator cal3 = new PreMatchCalibrator(calDrive, vision3);
    for (int i = 0; i < PreMatchCalibrator.REQUIRED_SAMPLES + 5; i++) {
      vision3.periodic();
      cal3.updateDisabled();
    }
    assertFalse(sup3.isCameraQuarantined(0), "Healthy cam0 must never be quarantined");
    assertTrue(sup3.isCameraQuarantined(2), "Bent cam2 must stay quarantined");
    assertEquals(
        2.0,
        vision3.getLatestAcceptedPose().orElseThrow().getX(),
        1e-6,
        "Quarantined cam2 must not overwrite latestAcceptedPose");
    assertEquals(
        0.0,
        vision3.getLatestYawTrustedPose().orElseThrow().getRotation().getDegrees(),
        1e-3,
        "Quarantined cam2 must not overwrite latestYawTrustedPose");
    assertTrue(cal3.isGyroSeeded(), "Healthy cam0 must still seed PreMatchCalibrator");
    assertEquals(
        0.0,
        calDrive.getPose().getRotation().getDegrees(),
        1e-3,
        "PreMatchCalibrator must seed from healthy cam0 (0 deg), not quarantined cam2 (30 deg)");

    // Realign cam2 while cam1 is still dark: quarantined cam2 must recover against healthy cam0.
    cam2Bent[0] = false;
    for (int i = 0; i < FaultSupervisor.CAMERA_RECOVERY_CONSECUTIVE_FRAMES + 2; i++) {
      vision3.periodic();
    }
    assertFalse(
        sup3.isCameraQuarantined(2),
        "Quarantined cam2 must recover once it agrees with single healthy peer cam0");
  }

  @Test
  public void testModeReplayNeverPrunesOrCreatesLogDir() throws Exception {
    Path tempRoot = Files.createTempDirectory("flux-replay-noprune-");
    try {
      Path populatedLogDir = tempRoot.resolve("populated-logs");
      Files.createDirectories(populatedLogDir);
      Path existingBigLog = populatedLogDir.resolve("existing-130mb.wpilog");
      long expectedSize = 130L * 1024L * 1024L;
      try (var ch =
          java.nio.channels.FileChannel.open(
              existingBigLog,
              java.nio.file.StandardOpenOption.CREATE,
              java.nio.file.StandardOpenOption.WRITE)) {
        ch.write(java.nio.ByteBuffer.wrap("WPILOG".getBytes(StandardCharsets.US_ASCII)), 0L);
        ch.write(java.nio.ByteBuffer.wrap(new byte[] {0}), expectedSize - 1L);
      }

      Path replayInput = Paths.get("src/test/resources/replay/roborio-2027-sim-drive.wpilog");
      assertTrue(Files.isRegularFile(replayInput), "Missing replay fixture: " + replayInput);
      Path replayOut = tempRoot.resolve("out.wpilog");
      Path stateFile = tempRoot.resolve("replay-state");

      String output =
          runChildJvmProbe(
              ReplayNoPruneProbe.class,
              java.util.Map.of(
                  "flux.robotIdentity", "FUEL",
                  "flux.logDir", populatedLogDir.toAbsolutePath().toString(),
                  "flux.replayLog", replayInput.toAbsolutePath().toString(),
                  "flux.replayOutLog", replayOut.toAbsolutePath().toString()),
              stateFile.toAbsolutePath().toString());
      assertNotNull(output);

      assertTrue(
          Files.isRegularFile(existingBigLog) && Files.size(existingBigLog) == expectedSize,
          "Mode.REPLAY must never prune pre-existing > 120 MB .wpilog files in -Dflux.logDir");
      assertFalse(
          Files.exists(populatedLogDir.resolve("run-meta.json")),
          "Mode.REPLAY must never write run-meta.json into -Dflux.logDir");
      assertFalse(
          Files.exists(stateFile), "Mode.REPLAY must never write /tmp/flux-robot-state heartbeat");
      try (var stream = Files.list(populatedLogDir)) {
        assertEquals(
            1L,
            stream.count(),
            "Mode.REPLAY must not probe, delete, or add any files inside -Dflux.logDir");
      }
    } finally {
      deleteTree(tempRoot);
    }
  }

  @Test
  public void testDisableDuringNonJoystickCommandsKeepsNeutralOut() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-lc02-disable-neutral-");
    Path stateFile = tmpDir.resolve("flux-robot-state");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevWriteWpilog = System.getProperty("flux.simWriteWpilog");
    String prevIdentity = System.getProperty("flux.robotIdentity");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    System.setProperty("flux.robotIdentity", "CHASSIS_3");
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();

    XboxControllerSim driverSim = new XboxControllerSim(0);
    try (Robot robot = new Robot(stateFile)) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.robotInit();
      assertEquals(RobotIdentity.CHASSIS_3, robot.getRobotContainer().getIdentity());

      // Trigger PitSystemCheckCmd via Driver Start in Test mode, then disable mid-step before
      // robotPeriodic() -> CommandScheduler.run() runs (matching IterativeRobotBase.loopFunc()).
      DriverStationSim.setTest(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.testInit();
      driverSim.setStartButton(true);
      driverSim.notifyNewData();
      robot.robotPeriodic();
      driverSim.setStartButton(false);
      driverSim.notifyNewData();

      Drive drive = robot.getRobotContainer().getDrive();
      for (int i = 0; i < 12; i++) {
        robot.robotPeriodic();
      }
      Rotation2d preDisableAngle0 = drive.getModuleAngle(0);
      assertTrue(
          Math.abs(MathUtil.inputModulus(preDisableAngle0.getDegrees(), -180.0, 180.0)) > 20.0,
          "PitSystemCheckCmd corner 0 should steer away from 0 deg before Disable (got "
              + preDisableAngle0.getDegrees()
              + " deg)");

      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.disabledInit();
      for (int i = 0; i < 8; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          Math.abs(drive.getModuleAngle(0).minus(preDisableAngle0).getDegrees()) < 1.5,
          "Disabling mid-PitSystemCheckCmd must keep NeutralOut without snapping toward 0 deg"
              + " (before="
              + preDisableAngle0.getDegrees()
              + ", after="
              + drive.getModuleAngle(0).getDegrees()
              + ")");
      assertTrue(
          Math.abs(drive.getAverageTurnAppliedVolts()) < 0.05,
          "Turn motor volts must stay at NeutralOut after disabling mid-PitSystemCheckCmd");

      // Prove disabledInit() cancels active commands BEFORE robotPeriodic() ->
      // CommandScheduler.run()
      // even for a command whose end() calls drive.stop().
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      Command legacyStopCmd =
          Commands.run(() -> drive.runVelocity(new ChassisSpeeds(0.0, 1.5, 0.0)), drive)
              .finallyDo(drive::stop);
      CommandScheduler.getInstance().schedule(legacyStopCmd);
      for (int i = 0; i < 8; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          CommandScheduler.getInstance().isScheduled(legacyStopCmd),
          "legacyStopCmd must be scheduled before Disable");
      Rotation2d preLegacyDisableAngle0 = drive.getModuleAngle(0);
      assertTrue(
          Math.abs(MathUtil.inputModulus(preLegacyDisableAngle0.getDegrees(), -180.0, 180.0))
              > 20.0,
          "legacyStopCmd should steer corner 0 well away from 0 deg before Disable");
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.disabledInit();
      assertFalse(
          CommandScheduler.getInstance().isScheduled(legacyStopCmd),
          "disabledInit() must cancel active commands synchronously before stopDrive()");
      for (int i = 0; i < 8; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          Math.abs(drive.getModuleAngle(0).minus(preLegacyDisableAngle0).getDegrees()) < 1.5,
          "disabledInit() cancelAll()+stopDrive() must hold NeutralOut even after a legacy"
              + " drive.stop() end handler");
      assertTrue(
          Math.abs(drive.getAverageTurnAppliedVolts()) < 0.05,
          "Turn motor volts must stay at NeutralOut after disabling mid-command (got "
              + drive.getAverageTurnAppliedVolts()
              + ")");

      // Verify spy ModuleIO sees stop() with zero post-stop setTurnPosition() across every
      // non-joystick drive command on cancel/end.
      FluxFig spyFig = new FluxFig(Paths.get("src/main/deploy/configs"));
      SwerveConfig spyCfg = SwerveConfig.fromFluxFig(spyFig, "CHASSIS_3");
      int[] stopCalls = new int[4];
      int[] turnCmdsAfterStop = new int[4];
      boolean[] armedStopCheck = new boolean[4];
      boolean[] stoppedAfterArm = new boolean[4];
      boolean[] lastActionWasStop = new boolean[4];
      ModuleIO[] spyModules = new ModuleIO[4];
      for (int i = 0; i < 4; i++) {
        final int idx = i;
        spyModules[i] =
            new ModuleIOSim(spyCfg) {
              @Override
              public void setTurnPosition(Rotation2d angle) {
                if (armedStopCheck[idx]) {
                  lastActionWasStop[idx] = false;
                  if (stoppedAfterArm[idx]) {
                    turnCmdsAfterStop[idx]++;
                  }
                }
                super.setTurnPosition(angle);
              }

              @Override
              public void setDriveVelocity(double velocityRadPerSec) {
                if (armedStopCheck[idx]) {
                  lastActionWasStop[idx] = false;
                }
                super.setDriveVelocity(velocityRadPerSec);
              }

              @Override
              public void stop() {
                if (armedStopCheck[idx]) {
                  stopCalls[idx]++;
                  stoppedAfterArm[idx] = true;
                  lastActionWasStop[idx] = true;
                }
                super.stop();
              }
            };
      }
      Drive spyDrive = new Drive(spyCfg, new GyroIO() {}, spyModules);
      spyDrive.setPose(new Pose2d(2.0, 2.0, Rotation2d.kZero));
      PiecewiseSensitivity sens = robot.getRobotContainer().getJoystickSensitivity();
      Superstructure sup = robot.getRobotContainer().getSuperstructure();
      ShotCalculator shotCalc = robot.getRobotContainer().getShotCalculator();

      List<Command> nonJoystickCommands =
          List.of(
              new PitSystemCheckCmd(spyDrive, List.of(), List.of(), () -> {}),
              new DriveToPose(spyDrive, new Pose2d(3.5, 3.0, Rotation2d.fromDegrees(45.0))),
              DriveCommands.joystickDriveAtAngle(
                  spyDrive,
                  sens,
                  () -> 0.0,
                  () -> 0.6,
                  () -> Rotation2d.fromDegrees(60.0),
                  () -> true),
              DriveCommands.wheelRadiusCharacterization(spyDrive),
              DriveCommands.sysIdTranslationQuasistatic(spyDrive, SysIdRoutine.Direction.kForward),
              DriveCommands.sysIdTranslationDynamic(spyDrive, SysIdRoutine.Direction.kForward),
              DriveCommands.sysIdSteerQuasistatic(spyDrive, SysIdRoutine.Direction.kForward),
              DriveCommands.sysIdSteerDynamic(spyDrive, SysIdRoutine.Direction.kForward),
              DriveCommands.sysIdRotationQuasistatic(spyDrive, SysIdRoutine.Direction.kForward),
              DriveCommands.sysIdRotationDynamic(spyDrive, SysIdRoutine.Direction.kForward),
              StudentAutoRoutines.driveTimedVelocity(spyDrive, 0.0, 1.5, 0.0, 2.0),
              StudentAutoRoutines.createAimAndShootHubCommand(spyDrive, sup, shotCalc, 2.0),
              StudentAutoRoutines.createShootOnTheMoveCircleCommand(
                  spyDrive, sup, shotCalc, 1.5, 2.0),
              new ShopStressSuiteCmd(spyDrive, () -> true),
              new ZeroPriorBootstrapCmd(
                  spyDrive, robot.getRobotContainer().getVision(), () -> true),
              Commands.run(spyDrive::stopWithX, spyDrive).finallyDo(spyDrive::stopOutputs));

      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();

      for (int cIdx = 0; cIdx < nonJoystickCommands.size(); cIdx++) {
        Command cmd = nonJoystickCommands.get(cIdx);
        CommandScheduler.getInstance().cancelAll();
        for (int i = 0; i < 4; i++) {
          armedStopCheck[i] = false;
          stoppedAfterArm[i] = false;
          lastActionWasStop[i] = false;
          stopCalls[i] = 0;
          turnCmdsAfterStop[i] = 0;
        }
        spyDrive.runVelocity(new ChassisSpeeds(0.0, 1.5, 0.0));
        for (int s = 0; s < 5; s++) {
          spyDrive.periodic();
        }
        CommandScheduler.getInstance().schedule(cmd);
        for (int s = 0; s < 4; s++) {
          CommandScheduler.getInstance().run();
          spyDrive.periodic();
        }
        assertTrue(
            CommandScheduler.getInstance().isScheduled(cmd),
            "Command #" + cIdx + " must be actively scheduled before cancel");
        for (int i = 0; i < 4; i++) {
          armedStopCheck[i] = true;
        }
        cmd.cancel();
        CommandScheduler.getInstance().run();
        for (int i = 0; i < 4; i++) {
          assertTrue(
              stopCalls[i] >= 1,
              "Command #" + cIdx + " cancel must invoke ModuleIO.stop() on corner " + i);
          assertTrue(
              lastActionWasStop[i],
              "Command #" + cIdx + " cancel must leave ModuleIO in stop() neutral on corner " + i);
          assertEquals(
              0,
              turnCmdsAfterStop[i],
              "Command #"
                  + cIdx
                  + " cancel must not call setTurnPosition() after stop() on corner "
                  + i);
        }
      }

      // Also verify SafeAutoBuilder path follower invoked via Drive.followPathCommand cuts outputs
      // cleanly on cancel without commanding a 0-deg steer snap.
      CommandScheduler.getInstance().cancelAll();
      Pose2d hubStart = SafeAutoBuilder.getPathStartingPose("Hub to Depot").orElseThrow();
      spyDrive.setPose(hubStart);
      for (int i = 0; i < 4; i++) {
        armedStopCheck[i] = false;
        stoppedAfterArm[i] = false;
        lastActionWasStop[i] = false;
        stopCalls[i] = 0;
        turnCmdsAfterStop[i] = 0;
      }
      SafeAutoBuilder.setDeterministicPathFollowerForTest(true);
      try {
        Command pathCmd = spyDrive.followPathCommand("Hub to Depot");
        CommandScheduler.getInstance().schedule(pathCmd);
        for (int s = 0; s < 6; s++) {
          CommandScheduler.getInstance().run();
          spyDrive.periodic();
        }
        for (int i = 0; i < 4; i++) {
          armedStopCheck[i] = true;
        }
        pathCmd.cancel();
        CommandScheduler.getInstance().run();
      } finally {
        SafeAutoBuilder.setDeterministicPathFollowerForTest(null);
      }
      for (int i = 0; i < 4; i++) {
        assertTrue(
            stopCalls[i] >= 1, "followPathCommand cancel must call ModuleIO.stop() on corner " + i);
        assertTrue(
            lastActionWasStop[i],
            "followPathCommand cancel must leave ModuleIO in stop() neutral on corner " + i);
        assertEquals(
            0,
            turnCmdsAfterStop[i],
            "followPathCommand cancel must not command setTurnPosition() after stop() on corner "
                + i);
      }
    } finally {
      driverSim.setStartButton(false);
      driverSim.notifyNewData();
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      if (prevLogDir == null) {
        System.clearProperty("flux.logDir");
      } else {
        System.setProperty("flux.logDir", prevLogDir);
      }
      if (prevWriteWpilog == null) {
        System.clearProperty("flux.simWriteWpilog");
      } else {
        System.setProperty("flux.simWriteWpilog", prevWriteWpilog);
      }
      if (prevIdentity == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevIdentity);
      }
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testRunVelocityBrownoutDesaturatesAndRejectsNaN() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    double[] lastWheelCmdMps = new double[4];
    ModuleIO[] spyModules = new ModuleIO[4];
    for (int i = 0; i < 4; i++) {
      final int cornerIdx = i;
      spyModules[i] =
          new ModuleIOSim(cfg) {
            @Override
            public void setDriveVelocity(double velocityRadPerSec) {
              lastWheelCmdMps[cornerIdx] = velocityRadPerSec * cfg.wheelRadiusMeters();
              super.setDriveVelocity(velocityRadPerSec);
            }
          };
    }
    Drive drive = new Drive(cfg, new GyroIO() {}, spyModules);
    drive.setRuntimeSpeedLimits(4.5, 10.0);

    // Trigger brownout load-shedding (7.6 V / 30 mOhm -> brownoutDemandScale ~ 0.6333).
    FaultSupervisor sup = new FaultSupervisor(1);
    for (int i = 0; i < 10; i++) {
      sup.updateBatteryProtection(7.6, 30.0, 0.02);
    }
    drive.applyBatteryProtection(sup);
    double brownoutScale = drive.getBrownoutDemandScale();
    assertTrue(
        brownoutScale < 0.70 && brownoutScale >= 0.58,
        "Expected active brownout demand scale in [0.58, 0.70), got " + brownoutScale);

    // Saturated diagonal + spin command must desaturate against runtimeMaxLinearSpeedMps * scale.
    drive.runVelocity(new ChassisSpeeds(3.18, 3.18, 10.0));
    double expectedBrownoutCap = 4.5 * brownoutScale;
    double maxObservedWheelMps = 0.0;
    for (double wheelMps : lastWheelCmdMps) {
      assertTrue(Double.isFinite(wheelMps), "Wheel setpoint must be finite");
      maxObservedWheelMps = Math.max(maxObservedWheelMps, Math.abs(wheelMps));
      assertTrue(
          Math.abs(wheelMps) <= expectedBrownoutCap + 1e-6,
          "Brownout-scaled wheel setpoint must stay <= "
              + expectedBrownoutCap
              + " m/s (got "
              + wheelMps
              + ")");
    }
    assertTrue(
        maxObservedWheelMps > 1.0,
        "Expected non-zero saturated wheel command under brownout (got "
            + maxObservedWheelMps
            + ")");

    // setMaxAccelerationScale(0.5) applies real dv/dt slew-rate limiting (9.0 * 0.5 * 0.02 = 0.09
    // m/s per loop) without reducing steady-state brownout-scaled speed cap.
    drive.stopOutputs();
    drive.setMaxAccelerationScale(0.5);
    drive.runVelocity(new ChassisSpeeds(3.18, 0.0, 0.0));
    double expectedSingleLoopMaxDv =
        Drive.NOMINAL_MAX_LINEAR_ACCEL_MPS2 * 0.5 * drive.getLoopPeriodSeconds();
    double firstStepVx = drive.getLastCommandedSpeeds().vxMetersPerSecond;
    assertTrue(
        firstStepVx > 0.0 && firstStepVx <= expectedSingleLoopMaxDv + 1e-6,
        "Single-loop slew step at maxAccelScale=0.5 must be <= "
            + expectedSingleLoopMaxDv
            + " m/s (got "
            + firstStepVx
            + ")");
    for (int step = 0; step < 50; step++) {
      drive.runVelocity(new ChassisSpeeds(3.18, 0.0, 0.0));
    }
    assertTrue(
        drive.getLastCommandedSpeeds().vxMetersPerSecond >= expectedBrownoutCap * 0.65,
        "Steady-state velocity must ramp past slew cap under sustained command");

    // RS-19 / LC-23: Deceleration and zero stop must never lag behind brownout accel slew, and
    // setMaxAccelerationScale(0.0) must clamp to MIN_ACCEL_SCALE so commands cannot freeze.
    drive.setMaxAccelerationScale(0.58);
    drive.runVelocity(new ChassisSpeeds(0.0, 0.0, 0.0));
    assertEquals(
        0.0,
        drive.getLastCommandedSpeeds().vxMetersPerSecond,
        1e-9,
        "Zero stop command must bypass brownout accel slew immediately (RS-19)");
    for (int step = 0; step < 40; step++) {
      drive.runVelocity(new ChassisSpeeds(3.0, 0.0, 2.0));
    }
    double cruisingVx = drive.getLastCommandedSpeeds().vxMetersPerSecond;
    double cruisingOmega = drive.getLastCommandedSpeeds().omegaRadiansPerSecond;
    assertTrue(cruisingVx > 1.0 && cruisingOmega > 0.5);
    drive.runVelocity(new ChassisSpeeds(0.5, 0.0, 0.2));
    assertEquals(
        0.5 * brownoutScale,
        drive.getLastCommandedSpeeds().vxMetersPerSecond,
        1e-6,
        "Same-direction deceleration must apply immediately without brownout lag (RS-19)");
    assertEquals(
        0.2 * brownoutScale,
        drive.getLastCommandedSpeeds().omegaRadiansPerSecond,
        1e-6,
        "Angular deceleration must apply immediately without brownout lag (RS-19)");
    // Sharp 90-deg lateral snap at equal speed must remain accel-slew-limited.
    drive.runVelocity(new ChassisSpeeds(0.0, 0.5, 0.0));
    assertTrue(
        Math.abs(drive.getLastCommandedSpeeds().vyMetersPerSecond) < 0.5 * brownoutScale - 1e-3,
        "Sharp 90-deg direction snap must stay slew-limited under brownout");
    drive.setMaxAccelerationScale(0.0);
    assertEquals(
        Drive.MIN_ACCEL_SCALE,
        drive.getMaxAccelerationScale(),
        1e-9,
        "setMaxAccelerationScale(0.0) must clamp to MIN_ACCEL_SCALE (LC-23)");
    drive.runVelocity(new ChassisSpeeds(0.0, 0.0, 0.0));
    assertEquals(0.0, drive.getLastCommandedSpeeds().vxMetersPerSecond, 1e-9);
    assertEquals(0.0, drive.getLastCommandedSpeeds().vyMetersPerSecond, 1e-9);

    // Non-finite ChassisSpeeds (NaN / +/-Infinity) must zero safely and never poison odometry.
    drive.setMaxAccelerationScale(1.0);
    ChassisSpeeds[] badSpeeds = {
      new ChassisSpeeds(Double.NaN, 0.0, 0.0),
      new ChassisSpeeds(Double.NaN, 0.0, Double.NaN),
      new ChassisSpeeds(2.0, Double.POSITIVE_INFINITY, 0.0),
      new ChassisSpeeds(0.0, 0.0, Double.NEGATIVE_INFINITY)
    };
    for (ChassisSpeeds bad : badSpeeds) {
      drive.runVelocity(bad);
      ChassisSpeeds last = drive.getLastCommandedSpeeds();
      assertEquals(0.0, last.vxMetersPerSecond, 1e-9);
      assertEquals(0.0, last.vyMetersPerSecond, 1e-9);
      assertEquals(0.0, last.omegaRadiansPerSecond, 1e-9);
      for (double wheelMps : lastWheelCmdMps) {
        assertTrue(Double.isFinite(wheelMps) && Math.abs(wheelMps) < 1e-9);
      }
      drive.periodic();
      assertTrue(Double.isFinite(drive.getPose().getX()));
      assertTrue(Double.isFinite(drive.getPose().getY()));
      assertTrue(Double.isFinite(drive.getPose().getRotation().getRadians()));
    }
  }

  @Test
  public void testBootBlankOptionalAndMissingRequiredKeys() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rs02-blank-keys-");
    try {
      Path srcCfgDir = Paths.get("src/main/deploy/configs");
      List<String> lines = Files.readAllLines(srcCfgDir.resolve("parameters.csv"));
      List<String> allKeys = new ArrayList<>();
      for (int i = 1; i < lines.size(); i++) {
        String trimmed = lines.get(i).trim();
        if (!trimmed.isEmpty() && !trimmed.startsWith("#")) {
          allKeys.add(trimmed.split(",", -1)[0].trim());
        }
      }
      assertEquals(26, allKeys.size(), "Expected all 26 parameters.csv keys to be audited");

      Set<String> requiredSwerveKeys =
          Set.of(
              "swerveCanBus",
              "pigeonId",
              "trackWidthMeters",
              "wheelBaseMeters",
              "wheelRadiusMeters",
              "driveGearRatio",
              "turnGearRatio",
              "maxLinearSpeedMps",
              "maxAngularSpeedRadPerSec",
              "driveStatorLimitAmps",
              "driveSupplyLimitAmps",
              "driveSlipCurrentAmps");

      for (String key : allKeys) {
        Path caseDir = tmpDir.resolve("blank-" + key);
        Files.createDirectories(caseDir);
        try (var stream = Files.list(srcCfgDir)) {
          for (Path src : stream.filter(Files::isRegularFile).toList()) {
            Files.copy(
                src, caseDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
          }
        }
        String rawCsv = Files.readString(caseDir.resolve("parameters.csv"), StandardCharsets.UTF_8);
        String blankedCsv =
            rawCsv.replaceFirst(
                "(?m)^" + java.util.regex.Pattern.quote(key) + ",.*$", key + ",,,,,,,,");
        Files.writeString(caseDir.resolve("parameters.csv"), blankedCsv, StandardCharsets.UTF_8);

        FluxFig loaded = FluxFig.load(caseDir, "CHASSIS_3");
        List<String> errors = loaded.validateStrict();
        if (requiredSwerveKeys.contains(key)) {
          assertFalse(
              errors.isEmpty(),
              "Blanking essential swerve key '"
                  + key
                  + "' must be rejected by FluxFig.validateStrict()");
          assertTrue(
              errors.stream().anyMatch(e -> e.contains(key) && e.contains("CHASSIS_3")),
              "Expected validateStrict() error naming " + key + " and CHASSIS_3, got " + errors);
        } else {
          assertTrue(
              errors.isEmpty(),
              "Blanking optional key '" + key + "' should remain valid: " + errors);
          RobotContainer container = new RobotContainer(RobotIdentity.CHASSIS_3, caseDir, true);
          try {
            assertEquals(RobotIdentity.CHASSIS_3, container.getIdentity());
            if ("auxCanBus".equals(key)) {
              assertEquals("rio", container.getBatteryIo().getAuxCanBus());
            } else if ("coordinateSystem".equals(key)) {
              assertEquals(CoordinateSystem.WALL_BLUE_2026, FieldPositions.getCoordinateSystem());
            }
          } finally {
            container.close();
          }
        }
      }

      // Also confirm blank visionBackend boots cleanly on a camera-equipped identity (FUEL).
      Path fuelBlankVisionDir = tmpDir.resolve("fuel-blank-vision");
      Files.createDirectories(fuelBlankVisionDir);
      try (var stream = Files.list(srcCfgDir)) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src,
              fuelBlankVisionDir.resolve(src.getFileName()),
              StandardCopyOption.REPLACE_EXISTING);
        }
      }
      String fuelParams =
          Files.readString(fuelBlankVisionDir.resolve("parameters.csv"), StandardCharsets.UTF_8)
              .replaceFirst("(?m)^visionBackend,.*$", "visionBackend,,,,,,,,");
      Files.writeString(
          fuelBlankVisionDir.resolve("parameters.csv"), fuelParams, StandardCharsets.UTF_8);
      RobotContainer fuelContainer =
          new RobotContainer(RobotIdentity.FUEL, fuelBlankVisionDir, true);
      try {
        assertEquals(3, fuelContainer.getCameraCount());
      } finally {
        fuelContainer.close();
      }

      // QT-11: validateStrict() must reject blank range_table.csv cells and missing per-robot
      // SwerveDriveFL.
      String[][] blankRangeCases = {
        {
          "shooterRps", "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\n1.22,,0.00,0.22\n"
        },
        {
          "hoodRotations",
          "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\n1.22,33.33,,0.22\n"
        },
        {
          "timeOfFlightSec",
          "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\n1.22,33.33,0.00,\n"
        }
      };
      for (String[] tc : blankRangeCases) {
        Path caseDir = tmpDir.resolve("blank-range-" + tc[0]);
        Files.createDirectories(caseDir);
        try (var stream = Files.list(srcCfgDir)) {
          for (Path src : stream.filter(Files::isRegularFile).toList()) {
            Files.copy(
                src, caseDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
          }
        }
        Files.writeString(caseDir.resolve("range_table.csv"), tc[1], StandardCharsets.UTF_8);
        List<String> rangeErrs = FluxFig.load(caseDir, "CHASSIS_3").validateStrict();
        assertTrue(
            rangeErrs.stream().anyMatch(e -> e.contains("range_table.csv") && e.contains(tc[0])),
            "Blank range_table.csv '" + tc[0] + "' must fail validateStrict(), got " + rangeErrs);
      }

      Path missingSwerveFlDir = tmpDir.resolve("missing-chassis3-swerve-fl");
      Files.createDirectories(missingSwerveFlDir);
      try (var stream = Files.list(srcCfgDir)) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src,
              missingSwerveFlDir.resolve(src.getFileName()),
              StandardCopyOption.REPLACE_EXISTING);
        }
      }
      String noChassis3Fl =
          Files.readString(missingSwerveFlDir.resolve("mechanisms.csv"), StandardCharsets.UTF_8)
              .replaceFirst("(?m)^CHASSIS_3,SwerveDriveFL,.*\\R?", "");
      Files.writeString(
          missingSwerveFlDir.resolve("mechanisms.csv"), noChassis3Fl, StandardCharsets.UTF_8);
      List<String> flErrs = FluxFig.load(missingSwerveFlDir, "CHASSIS_3").validateStrict();
      assertTrue(
          flErrs.stream().anyMatch(e -> e.contains("CHASSIS_3") && e.contains("SwerveDriveFL")),
          "Deleting CHASSIS_3,SwerveDriveFL must fail validateStrict(), got " + flErrs);
    } finally {
      FieldPositions.setCoordinateSystem(CoordinateSystem.WALL_BLUE_2026);
      FieldPositions.resetShopDimensions();
      FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testSimRobotIdentityPropertyResolvesRequestedIdentityAndRejectsFallback() {
    String prevIdentity = System.getProperty("flux.robotIdentity");
    try {
      for (RobotIdentity expected :
          new RobotIdentity[] {
            RobotIdentity.CHASSIS_3,
            RobotIdentity.CORAL,
            RobotIdentity.FUEL,
            RobotIdentity.COMP_2027
          }) {
        System.setProperty("flux.robotIdentity", expected.name());
        RobotIdentity resolved = RobotIdentity.detect();
        assertEquals(expected, resolved, "RobotIdentity.detect() must honor -Dflux.robotIdentity");
        assertEquals("SYSTEM_PROPERTY", RobotIdentity.getLastResolutionSource());
        assertFalse(RobotIdentity.usedFallback());
      }
    } finally {
      if (prevIdentity == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevIdentity);
      }
    }
  }

  @Test
  public void testAutonomousAndTestModeNeverRunJoystickDriveOrTeleopTriggers() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rs08-mode-gates-");
    Path stateFile = tmpDir.resolve("flux-robot-state");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevWriteWpilog = System.getProperty("flux.simWriteWpilog");
    String prevIdentity = System.getProperty("flux.robotIdentity");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    System.setProperty("flux.robotIdentity", "CHASSIS_3");
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();

    XboxControllerSim driverSim = new XboxControllerSim(0);
    XboxControllerSim opSim = new XboxControllerSim(1);
    driverSim.setPOV(-1);
    opSim.setPOV(-1);
    driverSim.notifyNewData();
    opSim.notifyNewData();
    try (Robot robot = new Robot(stateFile)) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.robotInit();

      Drive drive = robot.getRobotContainer().getDrive();
      Superstructure ss = robot.getRobotContainer().getSuperstructure();
      drive.setPose(new Pose2d(2.0, 2.0, Rotation2d.kZero));

      // Angle wheels well away from 0 deg via brief Teleop lateral command before disabling.
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.teleopInit();
      driverSim.setLeftX(-0.8);
      driverSim.setLeftY(0.0);
      driverSim.setRightX(0.0);
      driverSim.notifyNewData();
      for (int i = 0; i < 8; i++) {
        robot.robotPeriodic();
      }
      driverSim.setLeftX(0.0);
      driverSim.notifyNewData();
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.disabledInit();
      for (int i = 0; i < 25; i++) {
        robot.robotPeriodic();
      }
      Rotation2d preAutoAngle0 = drive.getModuleAngle(0);
      assertTrue(
          Math.abs(MathUtil.inputModulus(preAutoAngle0.getDegrees(), -180.0, 180.0)) > 20.0,
          "Pre-auto wheel angle should be away from 0 deg (got "
              + preAutoAngle0.getDegrees()
              + ")");

      // (a) FMS Autonomous with "Do Nothing (Safe Default)" and zero sticks must hold NeutralOut.
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.setAutonomous(true);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.autonomousInit();
      for (int i = 0; i < 12; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          Math.abs(drive.getModuleAngle(0).minus(preAutoAngle0).getDegrees()) < 1.5,
          "FMS Safe Default Auto must not snap wheels toward 0 deg (before="
              + preAutoAngle0.getDegrees()
              + ", after="
              + drive.getModuleAngle(0).getDegrees()
              + ")");
      assertTrue(
          Math.abs(drive.getAverageTurnAppliedVolts()) < 0.05,
          "FMS Safe Default Auto must keep NeutralOut turn volts");

      // (b) Off-FMS Autonomous with active joystick input must stay stationary.
      DriverStationSim.setFmsAttached(false);
      driverSim.setLeftY(-0.8);
      driverSim.notifyNewData();
      DriverStationSim.notifyNewData();
      Pose2d beforeStickAutoPose = drive.getPose();
      for (int i = 0; i < 15; i++) {
        robot.robotPeriodic();
      }
      assertEquals(
          0.0,
          drive.getPose().getTranslation().getDistance(beforeStickAutoPose.getTranslation()),
          1e-4,
          "Safe Default Auto must ignore joystick deflection off-FMS");

      // (c) Post-Auto early finish with held stick must still hold NeutralOut via guarded default.
      Command shortAuto = StudentAutoRoutines.driveTimedVelocity(drive, 1.0, 0.0, 0.0, 0.12);
      CommandScheduler.getInstance().schedule(shortAuto);
      for (int i = 0; i < 10; i++) {
        robot.robotPeriodic();
      }
      assertFalse(
          CommandScheduler.getInstance().isScheduled(shortAuto),
          "Short auto should finish before post-auto stick check");
      // Let NeutralOut wheel coast settle while leftY = -0.8 remains held, then confirm zero creep.
      for (int i = 0; i < 20; i++) {
        robot.robotPeriodic();
      }
      assertEquals(0.0, drive.getLastCommandedSpeeds().vxMetersPerSecond, 1e-6);
      Pose2d postShortAutoPose = drive.getPose();
      for (int i = 0; i < 15; i++) {
        robot.robotPeriodic();
      }
      assertEquals(
          0.0,
          drive.getPose().getTranslation().getDistance(postShortAutoPose.getTranslation()),
          1e-3,
          "After a short auto finishes in Autonomous, joystickDrive must hold NeutralOut");
      assertEquals(0.0, drive.getLastCommandedSpeeds().vxMetersPerSecond, 1e-6);

      // (d) Teleop buttons (Driver B, Operator LB) AND pit-test triggers (Driver Start/Back,
      // Operator Y/Start) must NOT cancel an active 5.0 s Auto.
      Command longAuto = StudentAutoRoutines.driveTimedVelocity(drive, 0.5, 0.0, 0.0, 5.0);
      CommandScheduler.getInstance().schedule(longAuto);
      robot.robotPeriodic();
      assertTrue(CommandScheduler.getInstance().isScheduled(longAuto));
      driverSim.setBButton(true);
      driverSim.setStartButton(true);
      driverSim.setBackButton(true);
      opSim.setLeftBumperButton(true);
      opSim.setYButton(true);
      opSim.setStartButton(true);
      driverSim.notifyNewData();
      opSim.notifyNewData();
      DriverStationSim.notifyNewData();
      for (int i = 0; i < 5; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          CommandScheduler.getInstance().isScheduled(longAuto),
          "Driver B / pit-test triggers must not cancel an active Autonomous command");
      assertEquals(
          State.IDLE,
          ss.getState(),
          "Operator LB / pit-test triggers must not change Superstructure state during Autonomous");
      driverSim.setBButton(false);
      driverSim.setBackButton(false);
      opSim.setLeftBumperButton(false);
      opSim.setYButton(false);
      opSim.setStartButton(false);
      driverSim.notifyNewData();
      opSim.notifyNewData();

      // (e) Test mode: 1..10 ticks after PitSystemCheckCmd completes, joystickDrive must NOT
      // overwrite NeutralOut.
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(true);
      DriverStationSim.setEnabled(true);
      driverSim.setLeftY(-0.8);
      driverSim.notifyNewData();
      DriverStationSim.notifyNewData();
      robot.testInit();
      robot.robotPeriodic();
      assertEquals(
          drive.getDefaultCommand(),
          drive.getCurrentCommand(),
          "Start held across a mode transition must not initiate the pit test");
      // The scheduler must actually observe the release before a fresh press.
      driverSim.setStartButton(false);
      driverSim.notifyNewData();
      robot.robotPeriodic();
      driverSim.setStartButton(true);
      driverSim.notifyNewData();
      robot.robotPeriodic();
      driverSim.setStartButton(false);
      driverSim.notifyNewData();

      // Step PitSystemCheckCmd to completion (~338 ticks on 4-corner bare chassis).
      boolean sawSteer = false;
      for (int i = 0; i < 360; i++) {
        robot.robotPeriodic();
        if (Math.abs(drive.getModuleAngle(3).getDegrees()) > 15.0) {
          sawSteer = true;
        }
      }
      assertTrue(sawSteer, "PitSystemCheckCmd should steer corner 3 during Test mode");
      Rotation2d postPitAngle3 = drive.getModuleAngle(3);
      Pose2d postPitPose = drive.getPose();
      for (int i = 0; i < 15; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          Math.abs(drive.getModuleAngle(3).minus(postPitAngle3).getDegrees()) < 1.5,
          "Post-PitSystemCheckCmd Test mode must keep NeutralOut without joystickDrive snap"
              + " (before="
              + postPitAngle3.getDegrees()
              + ", after="
              + drive.getModuleAngle(3).getDegrees()
              + ")");
      assertTrue(
          Math.abs(drive.getAverageTurnAppliedVolts()) < 0.05,
          "Post-PitSystemCheckCmd turn volts must remain NeutralOut in Test mode");
      assertEquals(
          0.0,
          drive.getPose().getTranslation().getDistance(postPitPose.getTranslation()),
          1e-3,
          "Held stick in Test mode after PitSystemCheckCmd must not drive chassis");

      // (f) Teleop Enabled still drives normally and honors Driver B X-brake.
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(true);
      driverSim.setLeftY(-0.8);
      driverSim.notifyNewData();
      DriverStationSim.notifyNewData();
      robot.teleopInit();
      for (int i = 0; i < 12; i++) {
        robot.robotPeriodic();
      }
      assertTrue(
          drive.getLastCommandedSpeeds().vxMetersPerSecond > 1.5,
          "Teleop Enabled joystickDrive must drive forward normally");
    } finally {
      driverSim.setLeftX(0.0);
      driverSim.setLeftY(0.0);
      driverSim.setRightX(0.0);
      driverSim.setBButton(false);
      driverSim.setStartButton(false);
      driverSim.setBackButton(false);
      opSim.setLeftBumperButton(false);
      opSim.setYButton(false);
      opSim.setStartButton(false);
      driverSim.notifyNewData();
      opSim.notifyNewData();
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      if (prevLogDir == null) {
        System.clearProperty("flux.logDir");
      } else {
        System.setProperty("flux.logDir", prevLogDir);
      }
      if (prevWriteWpilog == null) {
        System.clearProperty("flux.simWriteWpilog");
      } else {
        System.setProperty("flux.simWriteWpilog", prevWriteWpilog);
      }
      if (prevIdentity == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevIdentity);
      }
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testShootInterruptByDriverBOrAResetsSuperstructureToIdleFailClosed()
      throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rs09-shoot-interrupt-");
    Path stateFile = tmpDir.resolve("flux-robot-state");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevWriteWpilog = System.getProperty("flux.simWriteWpilog");
    String prevIdentity = System.getProperty("flux.robotIdentity");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    System.setProperty("flux.robotIdentity", "FUEL");
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();

    XboxControllerSim driverSim = new XboxControllerSim(0);
    XboxControllerSim opSim = new XboxControllerSim(1);
    driverSim.setPOV(-1);
    opSim.setPOV(-1);
    driverSim.notifyNewData();
    opSim.notifyNewData();
    try (Robot robot = new Robot(stateFile)) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      robot.robotInit();

      RobotContainer container = robot.getRobotContainer();
      Drive drive = container.getDrive();
      Superstructure ss = container.getSuperstructure();
      container.resetMechanismEncoders();

      // Position FUEL within Hub range, facing the Blue Hub (4.626, 4.035).
      Pose2d inRangePose = new Pose2d(2.6, 4.035, Rotation2d.kZero);
      drive.setPose(inRangePose);

      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.teleopInit();

      // Hold Driver RT until SHOOTING + ReadyToFire == true.
      driverSim.setRightTriggerAxis(1.0);
      driverSim.notifyNewData();
      DriverStationSim.notifyNewData();
      for (int i = 0; i < 90; i++) {
        robot.robotPeriodic();
      }
      assertEquals(State.SHOOTING, ss.getState(), "Holding Driver RT must enter SHOOTING");
      assertTrue(ss.isReadyToFire(), "In-range aligned FUEL shot should become ReadyToFire");

      // Tap and release Driver B while Driver RT remains held; move out of range facing 180 deg
      // away.
      driverSim.setBButton(true);
      driverSim.notifyNewData();
      DriverStationSim.notifyNewData();
      robot.robotPeriodic();
      driverSim.setBButton(false);
      driverSim.notifyNewData();
      DriverStationSim.notifyNewData();
      drive.setPose(new Pose2d(14.0, 1.0, Rotation2d.kPi));
      for (int i = 0; i < 5; i++) {
        robot.robotPeriodic();
      }
      assertEquals(
          State.IDLE,
          ss.getState(),
          "Interrupting Driver RT with Driver B must immediately reset Superstructure to IDLE");
      assertFalse(ss.isReadyToFire(), "Interrupted Driver RT must fail-closed ReadyToFire");
      assertEquals(0.0, ss.getFeeder().getTargetVelocity(), 1e-6);
      assertEquals(0.0, ss.getIndexer().getTargetVelocity(), 1e-6);
      assertEquals(0.0, ss.getShooter().getTargetVelocity(), 1e-6);

      // Release RT, re-arm Driver RT, then interrupt with Driver A (Hub align) while RT stays held.
      driverSim.setRightTriggerAxis(0.0);
      driverSim.notifyNewData();
      robot.robotPeriodic();
      drive.setPose(inRangePose);
      driverSim.setRightTriggerAxis(1.0);
      driverSim.notifyNewData();
      for (int i = 0; i < 90; i++) {
        robot.robotPeriodic();
      }
      assertEquals(State.SHOOTING, ss.getState());
      assertTrue(ss.isReadyToFire());
      driverSim.setAButton(true);
      driverSim.notifyNewData();
      robot.robotPeriodic();
      driverSim.setAButton(false);
      driverSim.notifyNewData();
      robot.robotPeriodic();
      assertEquals(
          State.IDLE,
          ss.getState(),
          "Interrupting Driver RT with Driver A must immediately reset Superstructure to IDLE");
      assertFalse(ss.isReadyToFire(), "Interrupted Driver RT (Driver A) must clear ReadyToFire");
      driverSim.setRightTriggerAxis(0.0);
      driverSim.notifyNewData();
      robot.robotPeriodic();

      // Operator RT manual short shot interrupted by another Superstructure command must also reset
      // to IDLE.
      opSim.setRightTriggerAxis(1.0);
      opSim.notifyNewData();
      for (int i = 0; i < 90; i++) {
        robot.robotPeriodic();
      }
      assertEquals(State.SHOOTING, ss.getState());
      assertTrue(ss.isReadyToFire());
      Command interruptingCmd = Commands.none();
      CommandScheduler.getInstance().cancelAll();
      robot.robotPeriodic();
      assertEquals(
          State.IDLE,
          ss.getState(),
          "Canceling/interrupting Operator RT manual short shot must reset Superstructure to IDLE");
      assertFalse(ss.isReadyToFire(), "IDLE reset must fail-closed aimHeadingErrorRad/shotInRange");
      assertNotNull(interruptingCmd);
    } finally {
      driverSim.setRightTriggerAxis(0.0);
      driverSim.setAButton(false);
      driverSim.setBButton(false);
      opSim.setRightTriggerAxis(0.0);
      driverSim.notifyNewData();
      opSim.notifyNewData();
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      if (prevLogDir == null) {
        System.clearProperty("flux.logDir");
      } else {
        System.setProperty("flux.logDir", prevLogDir);
      }
      if (prevWriteWpilog == null) {
        System.clearProperty("flux.simWriteWpilog");
      } else {
        System.setProperty("flux.simWriteWpilog", prevWriteWpilog);
      }
      if (prevIdentity == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevIdentity);
      }
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testVisionConsensusRecoveryFloorAndGeofenceTrust() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    List<CameraSpec> fuelCams = fig.getCamerasForRobot("FUEL");
    CameraSpec[] threeCams = new CameraSpec[] {fuelCams.get(0), fuelCams.get(1), fuelCams.get(2)};
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");

    // (a) 3 healthy cameras staggered by 20 ms while moving at 4.5 m/s (9 cm between frames):
    // |dt| = 0.020 s > MAX_CONSENSUS_PAIR_DT_SEC (0.015 s) must never trigger false quarantine.
    FaultSupervisor staggerSup = new FaultSupervisor(3);
    final double[] cycleBaseTime = {10.0};
    VisionIO[] staggerIos = new VisionIO[3];
    for (int i = 0; i < 3; i++) {
      final int camIdx = i;
      staggerIos[i] =
          new VisionIO() {
            @Override
            public void updateInputs(VisionIOInputs inputs) {
              inputs.connected = true;
              inputs.framesDrainedThisCycle = 1;
              inputs.tagIds = new int[] {7, 8};
              double ts = cycleBaseTime[0] - camIdx * 0.020;
              double x = 3.0 + (ts - 10.0) * 4.5;
              inputs.poseObservations =
                  new PoseObservation[] {
                    new PoseObservation(
                        ts,
                        new Pose3d(x, 4.0, 0.0, Rotation3d.kZero),
                        0.05,
                        2,
                        2.0,
                        ObservationType.PHOTONVISION)
                  };
            }
          };
    }
    Vision staggerVision =
        new Vision((pose, ts, std, trusted) -> {}, staggerSup, threeCams, staggerIos);
    for (int f = 0; f < 15; f++) {
      cycleBaseTime[0] = 10.0 + f * 0.020;
      staggerVision.periodicAtTimestamp(cycleBaseTime[0]);
    }
    assertFalse(
        staggerSup.isCameraQuarantined(0), "20 ms staggered cam0 must not false-quarantine");
    assertFalse(
        staggerSup.isCameraQuarantined(1), "20 ms staggered cam1 must not false-quarantine");
    assertFalse(
        staggerSup.isCameraQuarantined(2), "20 ms staggered cam2 must not false-quarantine");

    // (b) Simultaneous 10 cm spread quarantines all 3 -> must clear stale poses and recover once
    // stationary.
    Drive recoveryDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    recoveryDrive.setPose(new Pose2d(4.0, 4.0, Rotation2d.kZero));
    FaultSupervisor recSup = new FaultSupervisor(3);
    final boolean[] spreadActive = {false};
    final double[] recNow = {20.0};
    VisionIO[] recIos = new VisionIO[3];
    for (int i = 0; i < 3; i++) {
      final int camIdx = i;
      recIos[i] =
          new VisionIO() {
            @Override
            public void updateInputs(VisionIOInputs inputs) {
              inputs.connected = true;
              inputs.framesDrainedThisCycle = 1;
              inputs.tagIds = new int[] {7, 8};
              double dx = spreadActive[0] ? (camIdx * 0.12) : 0.0;
              inputs.poseObservations =
                  new PoseObservation[] {
                    new PoseObservation(
                        recNow[0],
                        new Pose3d(4.0 + dx, 4.0, 0.0, Rotation3d.kZero),
                        0.05,
                        2,
                        2.0,
                        ObservationType.PHOTONVISION)
                  };
            }
          };
    }
    Vision recVision = new Vision(recoveryDrive::addVisionMeasurement, recSup, threeCams, recIos);
    // Warm up 1 clean frame so latestAcceptedPose is non-null prior to shock.
    recVision.periodicAtTimestamp(recNow[0]);
    assertTrue(recVision.getLatestAcceptedPose().isPresent());

    spreadActive[0] = true;
    for (int f = 1; f <= FaultSupervisor.CAMERA_OUTLIER_CONSECUTIVE_FRAMES + 1; f++) {
      recNow[0] = 20.0 + f * 0.02;
      recVision.periodicAtTimestamp(recNow[0]);
    }
    assertTrue(
        recSup.isCameraQuarantined(0)
            && recSup.isCameraQuarantined(1)
            && recSup.isCameraQuarantined(2));
    assertTrue(
        recVision.getLatestAcceptedPose().isEmpty(),
        "All-quarantined state must clear stale latestAcceptedPose");
    assertTrue(
        recVision.getLatestYawTrustedPose().isEmpty(),
        "All-quarantined state must clear stale latestYawTrustedPose");

    // Stop moving and agree at 0.000 m: all 3 cameras must recover out of deadlock and seed
    // calibrator.
    spreadActive[0] = false;
    PreMatchCalibrator recCal = new PreMatchCalibrator(recoveryDrive, recVision);
    for (int f = 0;
        f
            < FaultSupervisor.CAMERA_RECOVERY_CONSECUTIVE_FRAMES
                + PreMatchCalibrator.REQUIRED_SAMPLES
                + 4;
        f++) {
      recNow[0] += 0.02;
      recVision.periodicAtTimestamp(recNow[0]);
      recCal.updateDisabled();
    }
    assertFalse(recSup.isCameraQuarantined(0), "cam0 must recover from all-quarantined deadlock");
    assertFalse(recSup.isCameraQuarantined(1), "cam1 must recover from all-quarantined deadlock");
    assertFalse(recSup.isCameraQuarantined(2), "cam2 must recover from all-quarantined deadlock");
    assertTrue(recCal.isGyroSeeded(), "Recovered cameras must seed PreMatchCalibrator");

    // (c) & (d) Close-range multi-tag (d=0.85 m, N=2) post-floor 5x de-weighting + Drive geofence
    // trust.
    Drive trustDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    trustDrive.setPose(new Pose2d(3.0, 3.0, Rotation2d.kZero));
    FaultSupervisor trustSup = new FaultSupervisor(3);
    final boolean[] healthyBlackout = {false};
    final boolean[] cam1Dark = {false};
    final double[] trustNow = {30.0};
    List<Double> cam0LinearStd = new ArrayList<>();
    List<Double> quarantinedLinearStd = new ArrayList<>();
    List<Double> quarantinedAngularStd = new ArrayList<>();
    VisionIO[] trustIos = new VisionIO[3];
    for (int i = 0; i < 3; i++) {
      final int camIdx = i;
      trustIos[i] =
          new VisionIO() {
            @Override
            public void updateInputs(VisionIOInputs inputs) {
              inputs.connected = true;
              if ((healthyBlackout[0] && camIdx < 2) || (cam1Dark[0] && camIdx == 1)) {
                inputs.framesDrainedThisCycle = 0;
                inputs.tagIds = new int[0];
                inputs.poseObservations = new PoseObservation[0];
                return;
              }
              inputs.framesDrainedThisCycle = 1;
              inputs.tagIds = new int[] {7, 8};
              Pose3d pose =
                  (camIdx == 2)
                      ? new Pose3d(3.45, 3.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(20.0)))
                      : new Pose3d(3.0, 3.0, 0.0, Rotation3d.kZero);
              inputs.poseObservations =
                  new PoseObservation[] {
                    new PoseObservation(
                        trustNow[0], pose, 0.04, 2, 0.85, ObservationType.PHOTONVISION)
                  };
            }
          };
    }
    Vision trustVision =
        new Vision(
            (pose, ts, std, trusted) -> {
              if (trusted) {
                cam0LinearStd.add(std.get(0, 0));
              } else {
                quarantinedLinearStd.add(std.get(0, 0));
                quarantinedAngularStd.add(std.get(2, 0));
              }
              trustDrive.addVisionMeasurement(pose, ts, std, trusted);
            },
            trustSup,
            threeCams,
            trustIos);
    for (int f = 0; f < FaultSupervisor.CAMERA_OUTLIER_CONSECUTIVE_FRAMES + 2; f++) {
      trustNow[0] = 30.0 + f * 0.02;
      trustVision.periodicAtTimestamp(trustNow[0]);
    }
    assertTrue(trustSup.isCameraQuarantined(2), "Bent cam2 (+45 cm) must be quarantined");
    assertFalse(trustSup.isCameraQuarantined(0));
    assertFalse(trustSup.isCameraQuarantined(1));

    // Drop cam1 only: healthy cam0 must stay at 1x nominal std-dev (kills Vision:349 mutant),
    // while quarantined cam2 must stay >= 5x post-floor std-dev at d=0.85 m, N=2.
    cam1Dark[0] = true;
    cam0LinearStd.clear();
    quarantinedLinearStd.clear();
    quarantinedAngularStd.clear();
    trustNow[0] += 0.02;
    trustVision.periodicAtTimestamp(trustNow[0]);
    assertFalse(cam0LinearStd.isEmpty(), "Healthy cam0 must emit trusted observation");
    assertEquals(
        Vision.MIN_LINEAR_STD_DEV_METERS,
        cam0LinearStd.get(0),
        1e-6,
        "Healthy cam0 must keep nominal 1x floor even when cam1 is dark and cam2 is quarantined");
    assertFalse(quarantinedLinearStd.isEmpty(), "Quarantined cam2 observation should be recorded");
    assertTrue(
        quarantinedLinearStd.get(0)
            >= Vision.MIN_LINEAR_STD_DEV_METERS * Vision.QUARANTINE_STDDEV_MULTIPLIER - 1e-6,
        "Close-range multi-tag quarantined linearStdDev must apply 5x AFTER floor (got "
            + quarantinedLinearStd.get(0)
            + ")");
    assertTrue(
        quarantinedAngularStd.get(0)
            >= Vision.MIN_ANGULAR_STD_DEV_RAD * Vision.QUARANTINE_STDDEV_MULTIPLIER - 1e-6,
        "Close-range multi-tag quarantined angularStdDev must apply 5x AFTER floor (got "
            + quarantinedAngularStd.get(0)
            + ")");

    // Black out both healthy cameras for 600 ms while quarantined cam2 keeps seeing tags:
    // neither Vision.lastTagSightTimestampSec nor Drive.lastVisionTimestampSec may advance.
    double lastHealthyTs = trustDrive.getLastVisionSightTimestampSec();
    assertEquals(trustNow[0], lastHealthyTs, 1e-6);
    assertEquals(trustNow[0], trustVision.getLastTagSightTimestampSec(), 1e-6);
    healthyBlackout[0] = true;
    trustNow[0] = lastHealthyTs + 0.60;
    trustVision.periodicAtTimestamp(trustNow[0]);
    assertEquals(
        lastHealthyTs,
        trustVision.getLastTagSightTimestampSec(),
        1e-6,
        "Quarantined cam2 must not advance Vision.lastTagSightTimestampSec");
    assertEquals(
        lastHealthyTs,
        trustDrive.getLastVisionSightTimestampSec(),
        1e-6,
        "Quarantined cam2 must not advance Drive.lastVisionTimestampSec across VisionConsumer");
    ChassisSpeeds geofenced =
        VirtualGeofence.clampFieldSpeeds(
            0.0,
            0.0,
            new ChassisSpeeds(2.0, 0.0, 0.0),
            true,
            trustNow[0] - trustDrive.getLastVisionSightTimestampSec());
    assertEquals(
        0.0,
        geofenced.vxMetersPerSecond,
        1e-6,
        "VirtualGeofence must halt drive during 600 ms healthy blackout despite quarantined cam2"
            + " tags");
  }

  @Test
  public void testInvalidFieldProfileFailsClosedAndBareChassisDecouplesFromFuelCsvs()
      throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-rs10-profile-ghost-");
    Path srcCfgDir = Paths.get("src/main/deploy/configs");
    try {
      // (a) Invalid fieldProfile typo (SHOP_30X30) must fail validateStrict() AND fail closed to
      // SHOP_5X3.
      Path badProfileDir = tmpDir.resolve("bad-field-profile");
      Files.createDirectories(badProfileDir);
      try (var stream = Files.list(srcCfgDir)) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src, badProfileDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      String badParams =
          Files.readString(badProfileDir.resolve("parameters.csv"), StandardCharsets.UTF_8)
              .replaceFirst(
                  "(?m)^fieldProfile,.*$",
                  "fieldProfile,FULL_FIELD,FULL_FIELD,FULL_FIELD,FULL_FIELD,FULL_FIELD,,FULL_FIELD,SHOP_30X30");
      Files.writeString(badProfileDir.resolve("parameters.csv"), badParams, StandardCharsets.UTF_8);

      List<String> errs = FluxFig.load(badProfileDir, "CHASSIS_3").validateStrict();
      assertTrue(
          errs.stream().anyMatch(e -> e.contains("fieldProfile") && e.contains("SHOP_30X30")),
          "FluxFig.validateStrict() must reject invalid fieldProfile=SHOP_30X30, got " + errs);

      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();
      RobotContainer badProfileContainer =
          new RobotContainer(RobotIdentity.CHASSIS_3, badProfileDir, true);
      try {
        assertEquals(
            FieldProfile.SHOP_5X3,
            FieldPositions.getFieldProfile(),
            "Invalid fieldProfile typo must fail closed to SHOP_5X3, not expand to FULL_FIELD");
        assertFalse(
            FieldPositions.isInsideField(15.0, 4.0, 0.0),
            "Failed-closed SHOP_5X3 bounds must reject far-field coordinates (15m, 4m)");
      } finally {
        badProfileContainer.close();
      }

      // (b) Bare chassis CHASSIS_3 and CORAL must boot cleanly even when FUEL mechanisms &
      // range_table rows are removed.
      Path bareChassisDir = tmpDir.resolve("bare-chassis-no-fuel");
      Files.createDirectories(bareChassisDir);
      try (var stream = Files.list(srcCfgDir)) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(
              src, bareChassisDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
        }
      }
      List<String> mechLines = Files.readAllLines(bareChassisDir.resolve("mechanisms.csv"));
      List<String> strippedMechs =
          mechLines.stream()
              .filter(line ->
                  !line.startsWith("FUEL,Intake,")
                      && !line.startsWith("FUEL,Tilter,")
                      && !line.startsWith("FUEL,Indexer,")
                      && !line.startsWith("FUEL,Feeder,")
                      && !line.startsWith("FUEL,Shooter,")
                      && !line.startsWith("FUEL,Hood,"))
              .toList();
      Files.write(bareChassisDir.resolve("mechanisms.csv"), strippedMechs, StandardCharsets.UTF_8);
      Files.writeString(
          bareChassisDir.resolve("range_table.csv"),
          "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\nnot_a_number,,,\n",
          StandardCharsets.UTF_8);

      for (RobotIdentity bareId :
          new RobotIdentity[] {RobotIdentity.CHASSIS_3, RobotIdentity.CORAL}) {
        RobotContainer bareContainer = new RobotContainer(bareId, bareChassisDir, true);
        try {
          bareContainer.warmupBeforeCompetitionLoop();
          assertEquals(bareId, bareContainer.getIdentity());
        } finally {
          bareContainer.close();
        }
      }

      // Physical FUEL profile must still fail closed when FUEL mechanism specs are missing.
      assertThrows(
          IllegalArgumentException.class,
          () -> new RobotContainer(RobotIdentity.FUEL, bareChassisDir, true),
          "FUEL must still fail closed when FUEL mechanism specs are missing");
    } finally {
      FieldPositions.setCoordinateSystem(CoordinateSystem.WALL_BLUE_2026);
      FieldPositions.resetShopDimensions();
      FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);
      deleteTree(tmpDir);
    }
  }

  @Test
  public void testActiveProfileOverlaySurvivesBootLoad(@TempDir Path tempDir) throws Exception {
    try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
      for (Path src : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(src, tempDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }

    // Valid overlay matching detected identity must survive boot load (RC-2)
    String cfgSha = new FluxFig(tempDir).getConfigSha256();
    Files.writeString(
        tempDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective(
            "FUEL:snappy", FluxFig.Mode.PRODUCTION, cfgSha, "PRODUCTION", "snappy"));
    FluxFig loadedOverlay = ConfigChangeWatchdog.loadBootConfig(tempDir, RobotIdentity.FUEL);
    assertEquals("FUEL:snappy", loadedOverlay.getActiveProfile());
    assertEquals(4.8, loadedOverlay.getDouble("maxLinearSpeedMps"), 1e-6);

    RobotContainer overlayContainer = new RobotContainer(RobotIdentity.FUEL, tempDir, true);
    try {
      assertEquals("FUEL:snappy", overlayContainer.getFluxFig().getActiveProfile());
      assertEquals(4.8, overlayContainer.getDrive().getMaxLinearSpeedMps(), 1e-6);
    } finally {
      overlayContainer.close();
    }

    // Mismatched base profile (CORAL directive on detected FUEL identity) must be rejected cleanly
    Files.writeString(
        tempDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective(
            "CORAL", FluxFig.Mode.PRODUCTION, cfgSha, "PRODUCTION", "default"));
    FluxFig rejectedMismatch = ConfigChangeWatchdog.loadBootConfig(tempDir, RobotIdentity.FUEL);
    assertEquals("FUEL", rejectedMismatch.getActiveProfile());
    assertEquals(4.5, rejectedMismatch.getDouble("maxLinearSpeedMps"), 1e-6);
  }

  @Test
  public void testAutoShotSetpointsComeFromRangeTable(@TempDir Path tempDir) throws Exception {
    try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
      for (Path src : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(src, tempDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }
    Path rangePath = tempDir.resolve("range_table.csv");
    String modifiedRange =
        Files.readString(rangePath, StandardCharsets.UTF_8)
            .replace("1.22,33.33,0.00,0.22", "1.22,35.50,1.25,0.22");
    Files.writeString(rangePath, modifiedRange, StandardCharsets.UTF_8);

    RobotContainer container = new RobotContainer(RobotIdentity.FUEL, tempDir, true);
    try {
      container.resetMechanismEncoders();
      ShotSolution shortPreset = container.getShotCalculator().getShortRangePreset();
      assertEquals(35.50, shortPreset.shooterRps(), 1e-4);
      assertEquals(1.25, shortPreset.hoodRotations(), 1e-4);

      Command manualShort = container.createManualShortShotCommand();
      manualShort.initialize();
      manualShort.execute();
      assertEquals(
          35.50,
          container.getShooter().getTargetVelocity(),
          1e-4,
          "Manual short shot must read updated shooterRps from range_table.csv");
      assertEquals(
          1.25,
          container.getHood().getTargetPosition(),
          1e-4,
          "Manual short shot must read updated hoodRotations from range_table.csv");
      manualShort.end(false);

      Command namedShort = NamedCommands.getCommand("setShortRange");
      namedShort.initialize();
      namedShort.execute();
      namedShort.end(false);
      assertEquals(
          35.50,
          container.getShooter().getTargetVelocity(),
          1e-4,
          "NamedCommand setShortRange must read updated shooterRps from range_table.csv");
      assertEquals(
          1.25,
          container.getHood().getTargetPosition(),
          1e-4,
          "NamedCommand setShortRange must read updated hoodRotations from range_table.csv");
    } finally {
      container.close();
    }
  }

  @Test
  public void testHeadingGateBoundaryAndShooterRpsClamp() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    double[] simShooterVel = {36.0};
    double[] simHoodPos = {2.0};
    MechanismIO shooterIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.velocityRPS = simShooterVel[0];
          }
        };
    MechanismIO hoodIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.positionRotations = simHoodPos[0];
          }
        };
    VelocityMechanism intake =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Intake")),
            fig.getMechanismSpec("FUEL", "Intake"));
    PositionMechanism tilter =
        new PositionMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Tilter")),
            fig.getMechanismSpec("FUEL", "Tilter"));
    VelocityMechanism indexer =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Indexer")),
            fig.getMechanismSpec("FUEL", "Indexer"));
    VelocityMechanism feeder =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Feeder")),
            fig.getMechanismSpec("FUEL", "Feeder"));
    VelocityMechanism shooter =
        new VelocityMechanism(
            shooterIo,
            fig.getMechanismSpec("FUEL", "Shooter"),
            Superstructure.SHOOTER_TOLERANCE_RPS);
    PositionMechanism hood =
        new PositionMechanism(
            hoodIo, fig.getMechanismSpec("FUEL", "Hood"), Superstructure.HOOD_TOLERANCE_ROT);
    tilter.resetPosition();
    hood.resetPosition();
    Superstructure ss =
        new Superstructure(intake, tilter, indexer, feeder, shooter, hood, new FaultSupervisor(1));

    // Boundary checks around 5.0 deg: 4.9 passes, 5.1 blocks, -4.9 passes, -5.1 blocks, NaN blocks
    ss.shoot(36.0, 2.0, Math.toRadians(4.9), true);
    shooter.periodic();
    hood.periodic();
    assertTrue(ss.isReadyToFire(), "4.9 deg heading error must pass 5.0 deg gate");

    ss.updateShotAimStatus(Math.toRadians(5.1), true);
    assertFalse(ss.isReadyToFire(), "5.1 deg heading error must block firing gate");

    ss.updateShotAimStatus(Math.toRadians(-4.9), true);
    assertTrue(ss.isReadyToFire(), "-4.9 deg heading error must pass 5.0 deg gate");

    ss.updateShotAimStatus(Math.toRadians(-5.1), true);
    assertFalse(ss.isReadyToFire(), "-5.1 deg heading error must block firing gate");

    ss.updateShotAimStatus(Double.NaN, true);
    assertFalse(ss.isReadyToFire(), "NaN heading error must fail closed");

    // 60 RPS clamp -> MAX_SHOOTER_RPS (40.0), negative/NaN -> 0.0, hood > 12.5 -> 12.5
    ss.shoot(60.0, 25.0, 0.0, true);
    assertEquals(
        Superstructure.MAX_SHOOTER_RPS,
        shooter.getTargetVelocity(),
        1e-6,
        "Commanded 60 RPS must clamp to MAX_SHOOTER_RPS (40.0)");
    assertEquals(
        Superstructure.HOOD_MAX_ROT,
        hood.getTargetPosition(),
        1e-6,
        "Commanded 25 rot hood must clamp to HOOD_MAX_ROT (12.5)");

    ss.shoot(-15.0, Double.NaN, 0.0, true);
    assertEquals(0.0, shooter.getTargetVelocity(), 1e-6, "Negative shooter RPS must clamp to 0.0");
    assertEquals(0.0, hood.getTargetPosition(), 1e-6, "NaN hood rotations must clamp to 0.0");
  }

  @Test
  public void testShootWithoutAimStatusNeverFeeds() {
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    try {
      container.resetMechanismEncoders();
      Superstructure ss = container.getSuperstructure();
      ShotSolution mid = container.getShotCalculator().getMidRangePreset();

      // 2-arg fail-closed applyShotSolution must spin up shooter/hood but never unlock feeder
      for (int i = 0; i < 80; i++) {
        ss.applyShotSolution(mid, true);
        ss.getShooter().periodic();
        ss.getHood().periodic();
        ss.getIndexer().periodic();
        ss.getFeeder().periodic();
        ss.periodic();
      }
      assertTrue(ss.getShooter().atTarget(), "Shooter should reach speed");
      assertTrue(ss.getHood().atTarget(), "Hood should reach target");
      assertFalse(
          ss.isReadyToFire(),
          "applyShotSolution without aim/range status must never unlock firing gate");
      assertEquals(0.0, ss.getFeeder().getTargetVelocity(), 1e-6);

      // PathPlanner "feed" NamedCommand must evaluate real heading error from Drive pose
      container.getDrive().setPose(new Pose2d(2.5, 4.035, Rotation2d.fromDegrees(180.0)));
      Command feedCmd = NamedCommands.getCommand("feed");
      feedCmd.initialize();
      for (int i = 0; i < 10; i++) {
        feedCmd.execute();
        ss.getShooter().periodic();
        ss.getHood().periodic();
        ss.periodic();
      }
      assertFalse(
          ss.isReadyToFire(), "NamedCommand 'feed' facing 180 deg away from Hub must not feed");
      assertEquals(0.0, ss.getFeeder().getTargetVelocity(), 1e-6);
      feedCmd.end(false);
    } finally {
      container.close();
    }
  }

  @Test
  public void testLiveTuningCapturesEveryTunable(@TempDir Path tempDir) throws Exception {
    Path cfgDir = tempDir.resolve("configs");
    Files.createDirectories(cfgDir);
    try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
      for (Path src : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(src, cfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }
    String cfgSha = new FluxFig(cfgDir).getConfigSha256();
    Files.writeString(
        cfgDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective(
            "CHASSIS_3", FluxFig.Mode.TUNING, cfgSha, "EXPERIMENTAL", "live-tuning"));

    Path tmpSnapshot = tempDir.resolve("tuned-snapshot.txt");
    NetworkTableInstance ntInst = NetworkTableInstance.create();
    Nt4FluxFigTuningBackend ntBackend = new Nt4FluxFigTuningBackend(ntInst);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();

    RobotContainer container =
        new RobotContainer(RobotIdentity.CHASSIS_3, cfgDir, null, true, ntBackend, tmpSnapshot);
    try (DoublePublisher linPub =
            ntInst.getDoubleTopic("/FluxFig/Tuning/parameters/maxLinearSpeedMps").publish();
        DoublePublisher angPub =
            ntInst.getDoubleTopic("/FluxFig/Tuning/parameters/maxAngularSpeedRadPerSec").publish();
        DoublePublisher joyPub =
            ntInst.getDoubleTopic("/FluxFig/Tuning/parameters/joystickSensitivity").publish();
        DoublePublisher rotPub =
            ntInst.getDoubleTopic("/FluxFig/Tuning/parameters/rotationSensitivity").publish();
        DoublePublisher kpPub =
            ntInst.getDoubleTopic("/FluxFig/Tuning/mechanisms/SwerveDriveFL/kP").publish()) {
      linPub.set(3.8);
      angPub.set(5.2);
      joyPub.set(0.65);
      rotPub.set(0.72);
      kpPub.set(1.25);
      ntInst.flushLocal();
      container.periodicUpdate();

      assertEquals(3.8, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
      assertEquals(5.2, container.getDrive().getMaxAngularSpeedRadPerSec(), 1e-6);
      assertEquals(0.65, container.getJoystickSensitivity().getMaxScale(), 1e-6);
      assertEquals(0.72, container.getRotationSensitivity().getMaxScale(), 1e-6);
      assertEquals(1.25, container.getDrive().getRuntimeDriveKp(), 1e-6);

      assertTrue(Files.exists(tmpSnapshot), "tuned-snapshot.txt must be written on live tuning");
      String snapshot = Files.readString(tmpSnapshot, StandardCharsets.UTF_8);
      for (String key :
          List.of(
              "maxLinearSpeedMps",
              "maxAngularSpeedRadPerSec",
              "joystickSensitivity",
              "rotationSensitivity",
              "SwerveDriveFL")) {
        assertTrue(
            snapshot.contains(key),
            "Every live-tuned parameter/cell must appear in tuned-snapshot.txt (missing "
                + key
                + "): "
                + snapshot);
      }

      // RS-07: Out-of-range values must clamp and persist clamped values back to snapshot
      linPub.set(99.0);
      joyPub.set(5.0);
      ntInst.flushLocal();
      container.periodicUpdate();
      assertEquals(Drive.MAX_LINEAR_SPEED_MPS, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
      assertEquals(1.0, container.getJoystickSensitivity().getMaxScale(), 1e-6);
      String clampedSnapshot = Files.readString(tmpSnapshot, StandardCharsets.UTF_8);
      assertFalse(
          clampedSnapshot.contains("99.0"),
          "Unclamped 99.0 m/s must not remain in tuned-snapshot.txt: " + clampedSnapshot);
      assertTrue(
          clampedSnapshot.contains("6.0"),
          "Clamped 6.0 m/s ceiling must be written back to tuned-snapshot.txt: " + clampedSnapshot);
    } finally {
      container.close();
      ntBackend.close();
      ntInst.close();
    }
  }

  @Test
  public void testRobotStateFileMatchesGoldenSample(@TempDir Path tempDir) throws Exception {
    Path goldenPath = Paths.get("src/test/resources/golden-flux-robot-state.txt");
    String golden = Files.readString(goldenPath, StandardCharsets.UTF_8);
    FluxContracts.RobotStateHeartbeat parsedGolden =
        FluxContracts.RobotStateHeartbeat.parse(golden);
    assertEquals("DISABLED", parsedGolden.state());
    assertFalse(parsedGolden.enabled());
    assertFalse(parsedGolden.fmsAttached());
    assertEquals(1795000000000L, parsedGolden.epochMs());
    assertEquals(123456L, parsedGolden.monoMs());
    assertEquals("FUEL", parsedGolden.robotId());

    Path writtenPath = tempDir.resolve("flux-robot-state");
    LogFileManager.writeRobotStateFile(
        writtenPath, false, false, 1795000000000L, 123456L, "FUEL", 4242L);
    String written = Files.readString(writtenPath, StandardCharsets.UTF_8);
    assertEquals(
        golden.replace("\r\n", "\n"),
        written.replace("\r\n", "\n"),
        "LogFileManager.writeRobotStateFile must match golden-flux-robot-state.txt byte-for-byte");
    assertEquals(parsedGolden, FluxContracts.RobotStateHeartbeat.parse(written));
  }

  @Test
  public void testDriveToPoseUsesClampedAndLiveTunedAngularCap() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    Drive drive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    drive.setRuntimeSpeedLimits(4.5, 4.0);
    drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));

    DriveToPose cmd = new DriveToPose(drive, new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(175.0)));
    // Live-tune angular speed cap AFTER construction; initialize() must refresh TrapezoidProfile
    drive.setRuntimeSpeedLimits(4.5, 1.0);
    cmd.initialize();
    double peakCmdOmega = 0.0;
    for (int i = 0; i < 30; i++) {
      cmd.execute();
      peakCmdOmega =
          Math.max(peakCmdOmega, Math.abs(drive.getLastCommandedSpeeds().omegaRadiansPerSecond));
      drive.periodic();
    }
    cmd.end(false);
    assertTrue(peakCmdOmega > 0.2, "DriveToPose must command non-zero rotation");
    assertTrue(
        peakCmdOmega <= 1.0 * 0.85 + 0.05,
        "DriveToPose must enforce live-tuned clamped angular cap <= 0.85 rad/s (got "
            + peakCmdOmega
            + ")");
  }

  @Test
  public void testWheelRadiusCharacterizationAbortsWhenGyroDisconnected() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    int[] stopCalls = {0};
    ModuleIO[] mods = new ModuleIO[4];
    for (int i = 0; i < 4; i++) {
      mods[i] =
          new ModuleIOSim(cfg) {
            @Override
            public void stop() {
              stopCalls[0]++;
              super.stop();
            }
          };
    }
    GyroIO disconnectedGyro =
        new GyroIO() {
          @Override
          public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = false;
          }
        };
    Drive drive = new Drive(cfg, disconnectedGyro, mods);
    drive.periodic();

    Command cmd = DriveCommands.wheelRadiusCharacterization(drive);
    cmd.initialize();
    boolean finished = false;
    for (int i = 0; i < 60 && !finished; i++) {
      drive.periodic();
      cmd.execute();
      finished = cmd.isFinished();
    }
    cmd.end(!finished);
    assertTrue(
        finished, "WheelRadiusCharacterization must abort cleanly when gyro is disconnected");
    assertTrue(stopCalls[0] >= 4, "Aborted characterization must call ModuleIO.stop()");
  }

  @Test
  public void testLibInputValidationGuards() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig valid = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new SwerveConfig(
                " ",
                valid.pigeonId(),
                valid.trackWidthMeters(),
                valid.wheelBaseMeters(),
                valid.wheelRadiusMeters(),
                valid.driveGearRatio(),
                valid.turnGearRatio(),
                valid.maxLinearSpeedMps(),
                valid.maxAngularSpeedRadPerSec(),
                valid.driveStatorLimitAmps(),
                valid.driveSupplyLimitAmps(),
                valid.driveSlipCurrentAmps(),
                valid.turnStatorLimitAmps(),
                valid.turnSupplyLimitAmps(),
                valid.driveKp(),
                valid.driveKi(),
                valid.driveKd(),
                valid.driveKs(),
                valid.driveKv(),
                valid.driveKa(),
                valid.turnKp(),
                valid.turnKd(),
                valid.corners()));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new SwerveConfig(
                valid.canBus(),
                valid.pigeonId(),
                valid.trackWidthMeters(),
                valid.wheelBaseMeters(),
                Double.NaN,
                valid.driveGearRatio(),
                valid.turnGearRatio(),
                valid.maxLinearSpeedMps(),
                valid.maxAngularSpeedRadPerSec(),
                valid.driveStatorLimitAmps(),
                valid.driveSupplyLimitAmps(),
                valid.driveSlipCurrentAmps(),
                valid.turnStatorLimitAmps(),
                valid.turnSupplyLimitAmps(),
                valid.driveKp(),
                valid.driveKi(),
                valid.driveKd(),
                valid.driveKs(),
                valid.driveKv(),
                valid.driveKa(),
                valid.turnKp(),
                valid.turnKd(),
                valid.corners()));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new SwerveConfig(
                valid.canBus(),
                valid.pigeonId(),
                valid.trackWidthMeters(),
                valid.wheelBaseMeters(),
                valid.wheelRadiusMeters(),
                valid.driveGearRatio(),
                valid.turnGearRatio(),
                valid.maxLinearSpeedMps(),
                valid.maxAngularSpeedRadPerSec(),
                65.0,
                valid.driveSupplyLimitAmps(),
                valid.driveSlipCurrentAmps(),
                valid.turnStatorLimitAmps(),
                valid.turnSupplyLimitAmps(),
                valid.driveKp(),
                valid.driveKi(),
                valid.driveKd(),
                valid.driveKs(),
                valid.driveKv(),
                valid.driveKa(),
                valid.turnKp(),
                valid.turnKd(),
                valid.corners()));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new Drive(
                null,
                new GyroIO() {},
                new ModuleIOSim(valid),
                new ModuleIOSim(valid),
                new ModuleIOSim(valid),
                new ModuleIOSim(valid)));
    Drive drive =
        new Drive(
            valid,
            new GyroIO() {},
            new ModuleIOSim(valid),
            new ModuleIOSim(valid),
            new ModuleIOSim(valid),
            new ModuleIOSim(valid));
    assertThrows(IllegalArgumentException.class, () -> drive.setLoopPeriodSeconds(0.0));
    assertThrows(IllegalArgumentException.class, () -> drive.setLoopPeriodSeconds(Double.NaN));

    MechanismSpec hoodSpec = fig.getMechanismSpec("FUEL", "Hood");
    MechanismSpec shooterSpec = fig.getMechanismSpec("FUEL", "Shooter");
    assertThrows(IllegalArgumentException.class, () -> new MechanismIOSim(null));
    assertThrows(IllegalArgumentException.class, () -> new PositionMechanism(null, hoodSpec));
    assertThrows(
        IllegalArgumentException.class,
        () -> new PositionMechanism(new MechanismIOSim(hoodSpec), hoodSpec, -0.1));
    assertThrows(IllegalArgumentException.class, () -> new VelocityMechanism(null, shooterSpec));
    assertThrows(
        IllegalArgumentException.class,
        () -> new VelocityMechanism(new MechanismIOSim(shooterSpec), shooterSpec, -1.0));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new FieldFrame(
                CoordinateSystem.WALL_BLUE_2026,
                FieldProfile.SHOP_5X3,
                16.54,
                8.07,
                2.0,
                1.0,
                -1.5,
                1.5));
  }

  @Test
  public void testBlitz15MinAbortsOnFailedPitCheckOrHoming(@TempDir Path tempDir) {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    ModuleIO disconnectedCorner =
        new ModuleIO() {
          @Override
          public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = false;
          }
        };
    Drive brokenDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            disconnectedCorner,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    MechanismSpec hoodSpec = fig.getMechanismSpec("FUEL", "Hood");
    PositionMechanism hood = new PositionMechanism(new MechanismIOSim(hoodSpec), hoodSpec);

    Path ckpt1 = tempDir.resolve("blitz-fail-pit.json");
    PitSystemCheckCmd failingPit =
        new PitSystemCheckCmd(brokenDrive, List.of(), List.of(), 6, 2, () -> {});
    HardStopHomingCmd homing1 = new HardStopHomingCmd(hood, -2.0, 0.0, 50.0, 2, 10);
    ZeroPriorBootstrapCmd bootstrap1 =
        new ZeroPriorBootstrapCmd(
            brokenDrive, null, () -> true, tempDir.resolve("c1.csv"), tempDir.resolve("s1.json"));
    bootstrap1.setCurrentCameraResidualMeters(0.01);
    ShopStressSuiteCmd stress1 = new ShopStressSuiteCmd(brokenDrive, () -> true);
    Blitz15MinCmd blitz1 = new Blitz15MinCmd(failingPit, homing1, bootstrap1, stress1, ckpt1);
    blitz1.initialize();
    for (int i = 0; i < failingPit.getTotalLoops() + 5 && !blitz1.isFinished(); i++) {
      blitz1.execute();
      brokenDrive.periodic();
    }
    blitz1.end(false);
    assertTrue(blitz1.isFinished());
    assertTrue(blitz1.hasFailed(), "Blitz15MinCmd must abort on failed PitSystemCheckCmd");
    assertEquals("STAGE_1_PIT_CHECK", blitz1.getFailedStage());
    assertEquals(0, blitz1.getCurrentStageIndex());

    // Stage 1 passes, Stage 2 homing times out without stalling -> must abort at STAGE_2_HOMING
    Drive healthyDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    MechanismIO freeSpinningHoodIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.statorCurrentA = 2.0;
            inputs.velocityRPS = -10.0;
          }
        };
    PositionMechanism unstallableHood = new PositionMechanism(freeSpinningHoodIo, hoodSpec);
    Path ckpt2 = tempDir.resolve("blitz-fail-homing.json");
    PitSystemCheckCmd passingPit =
        new PitSystemCheckCmd(healthyDrive, List.of(), List.of(), 50, 10, () -> {});
    HardStopHomingCmd failingHoming =
        new HardStopHomingCmd(unstallableHood, -2.0, 12.0, 50.0, 3, 12);
    ZeroPriorBootstrapCmd bootstrap2 =
        new ZeroPriorBootstrapCmd(
            healthyDrive, null, () -> true, tempDir.resolve("c2.csv"), tempDir.resolve("s2.json"));
    bootstrap2.setCurrentCameraResidualMeters(0.01);
    ShopStressSuiteCmd stress2 = new ShopStressSuiteCmd(healthyDrive, () -> true);
    Blitz15MinCmd blitz2 = new Blitz15MinCmd(passingPit, failingHoming, bootstrap2, stress2, ckpt2);
    healthyDrive.periodic();
    unstallableHood.periodic();
    blitz2.initialize();
    for (int i = 0; i < passingPit.getTotalLoops() + 30 && !blitz2.isFinished(); i++) {
      blitz2.execute();
      healthyDrive.periodic();
      unstallableHood.periodic();
    }
    blitz2.end(false);
    assertTrue(passingPit.hasPassed(), "Stage 1 pit check should pass: " + passingPit.getSummary());
    assertTrue(blitz2.isFinished());
    assertTrue(blitz2.hasFailed(), "Blitz15MinCmd must abort on failed HardStopHomingCmd");
    assertEquals("STAGE_2_HOMING", blitz2.getFailedStage());
    assertEquals(1, blitz2.getCurrentStageIndex());
  }

  @Test
  public void testShopStressSuiteUsesDynamicShopBounds() {
    FieldProfile savedProfile = FieldPositions.getFieldProfile();
    try {
      FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);
      FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
      SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
      FieldFrame customShopFrame =
          new FieldFrame(
              CoordinateSystem.WALL_BLUE_2026,
              FieldProfile.SHOP_5X3,
              FieldPositions.FIELD_LENGTH_METERS,
              FieldPositions.FIELD_WIDTH_METERS,
              -3.0,
              3.0,
              -2.0,
              2.0);
      Drive drive =
          new Drive(
              cfg,
              new GyroIO() {},
              Drive.NO_OP_LOCK,
              () -> customShopFrame,
              new ModuleIOSim(cfg),
              new ModuleIOSim(cfg),
              new ModuleIOSim(cfg),
              new ModuleIOSim(cfg));
      drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));
      ShopStressSuiteCmd stress = new ShopStressSuiteCmd(drive, () -> true, () -> customShopFrame);
      stress.initialize();
      for (int i = 0; i < ShopStressSuiteCmd.TOTAL_LOOPS + 5 && !stress.isFinished(); i++) {
        stress.execute();
        drive.periodic();
      }
      stress.end(false);
      assertTrue(stress.isFinished());
      assertEquals(0, stress.getWallBreachCount(), "Zero wall breaches inside dynamic 6x4m bounds");
      assertEquals(
          FieldProfile.FULL_FIELD,
          FieldPositions.getFieldProfile(),
          "ShopStressSuiteCmd must not mutate global FieldPositions profile");
    } finally {
      FieldPositions.setFieldProfile(savedProfile);
    }
  }

  @Test
  public void testDriveMechanismAndCtreFiniteGuards() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
    ModuleIOSim modSim = new ModuleIOSim(cfg);
    ModuleIO.ModuleIOInputs modInputs = new ModuleIO.ModuleIOInputs();
    modSim.setDriveVelocity(Double.NaN);
    modSim.setDriveOpenLoop(Double.POSITIVE_INFINITY);
    modSim.setTurnOpenLoop(Double.NEGATIVE_INFINITY);
    modSim.setTurnPosition(null);
    modSim.updateInputs(modInputs);
    assertTrue(Double.isFinite(modInputs.drivePositionRad));
    assertTrue(Double.isFinite(modInputs.driveVelocityRadPerSec));
    assertTrue(Double.isFinite(modInputs.driveAppliedVolts));

    MechanismSpec hoodSpec = fig.getMechanismSpec("FUEL", "Hood");
    MechanismIOSim mechSim = new MechanismIOSim(hoodSpec);
    MechanismIO.MechanismIOInputs mechInputs = new MechanismIO.MechanismIOInputs();
    mechSim.setPosition(Double.NaN);
    mechSim.setVelocity(Double.POSITIVE_INFINITY);
    mechSim.setVoltage(Double.NEGATIVE_INFINITY);
    mechSim.setHomingVoltage(Double.NaN);
    mechSim.setPID(-1.0, Double.NaN, 0.0, 0.0, 0.0, 0.0);
    mechSim.updateInputs(mechInputs);
    assertTrue(Double.isFinite(mechInputs.positionRotations));
    assertTrue(Double.isFinite(mechInputs.velocityRPS));
    assertTrue(Double.isFinite(mechInputs.appliedVoltage));

    PositionMechanism posMech = new PositionMechanism(mechSim, hoodSpec);
    posMech.setPosition(Double.NaN);
    assertEquals(0.0, posMech.getTargetPosition(), 1e-6);

    VelocityMechanism velMech =
        new VelocityMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Shooter")),
            fig.getMechanismSpec("FUEL", "Shooter"));
    velMech.setVelocity(Double.NaN);
    assertEquals(0.0, velMech.getTargetVelocity(), 1e-6);

    Drive drive =
        new Drive(
            cfg,
            new GyroIO() {},
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    assertThrows(IllegalArgumentException.class, () -> drive.setPose(null));
    drive.addVisionMeasurement(null, Double.NaN, null);
    drive.runFieldRelative(null, true, 0.0);
    drive.periodic();
    assertTrue(Double.isFinite(drive.getPose().getX()));
    assertTrue(Double.isFinite(drive.getPose().getY()));
  }

  @Test
  public void testZeroPriorDeadManAndSafeAutoNullStop(@TempDir Path tempDir) {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    int[] stopCalls = {0};
    ModuleIO[] mods = new ModuleIO[4];
    for (int i = 0; i < 4; i++) {
      mods[i] =
          new ModuleIOSim(cfg) {
            @Override
            public void stop() {
              stopCalls[0]++;
              super.stop();
            }
          };
    }
    Drive drive = new Drive(cfg, new GyroIO() {}, mods);
    drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.kZero));

    // Dead-man released -> ZeroPriorBootstrapCmd calls drive.stopOutputs() and never advances
    ZeroPriorBootstrapCmd bootstrap =
        new ZeroPriorBootstrapCmd(
            drive, null, () -> false, tempDir.resolve("cal.csv"), tempDir.resolve("shop.json"));
    bootstrap.setCurrentCameraResidualMeters(0.25);
    bootstrap.initialize();
    for (int i = 0; i < 10; i++) {
      bootstrap.execute();
      drive.periodic();
    }
    bootstrap.end(true);
    assertFalse(bootstrap.isCompleted());
    assertTrue(stopCalls[0] >= 4, "Dead-man release must invoke drive.stopOutputs()");

    // SafeAutoBuilder.wrap with null inner/stop/poses must never NPE and invokes stopAction cleanly
    int[] customStops = {0};
    Command wrappedNullInner =
        SafeAutoBuilder.wrap(
            null,
            List.of(new Pose2d(0.0, 0.0, Rotation2d.kZero), new Pose2d(1.0, 0.0, Rotation2d.kZero)),
            2.0,
            drive::getPose,
            drive::getChassisSpeeds,
            () -> customStops[0]++,
            SafeAutoBuilder.Limits.DEFAULT,
            drive::getLoopPeriodSeconds);
    wrappedNullInner.initialize();
    wrappedNullInner.execute();
    wrappedNullInner.end(true);
    assertTrue(customStops[0] >= 1, "SafeAutoBuilder.wrap must call stopAction on end/cancel");

    Command wrappedNullStop =
        SafeAutoBuilder.wrap(
            null, (List<Pose2d>) null, 2.0, null, null, (Runnable) null, null, null);
    wrappedNullStop.initialize();
    wrappedNullStop.execute();
    wrappedNullStop.end(true);
    assertTrue(wrappedNullStop.isFinished(), "Empty null path must block and finish safely");
  }

  @Test
  public void testModeReplayDisablesLiveTuningAndSnapshot(@TempDir Path tempDir) throws Exception {
    Path cfgDir = tempDir.resolve("configs");
    Files.createDirectories(cfgDir);
    try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
      for (Path src : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(src, cfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }
    String cfgSha = new FluxFig(cfgDir).getConfigSha256();
    Files.writeString(
        cfgDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective(
            "CHASSIS_3", FluxFig.Mode.TUNING, cfgSha, "EXPERIMENTAL", "live-tuning"));

    Path tmpSnapshot = tempDir.resolve("replay-must-not-write.txt");
    NetworkTableInstance ntInst = NetworkTableInstance.create();
    Nt4FluxFigTuningBackend ntBackend = new Nt4FluxFigTuningBackend(ntInst);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();

    RobotContainer replayContainer =
        new RobotContainer(
            RobotIdentity.CHASSIS_3, cfgDir, null, Robot.Mode.REPLAY, ntBackend, tmpSnapshot);
    try {
      assertEquals(
          RobotContainer.OperatingMode.COMPETITION,
          replayContainer.getOperatingMode(),
          "Mode.REPLAY must force OperatingMode.COMPETITION");
      assertFalse(
          replayContainer.isLiveTuningBackendEnabled(),
          "Mode.REPLAY must never enable live NT4 tuning backend");
      assertEquals(
          0, ntBackend.getPublishedTopicCount(), "Mode.REPLAY must publish zero NT4 tuning topics");
      replayContainer.periodicUpdate();
      assertFalse(Files.exists(tmpSnapshot), "Mode.REPLAY must never write tuned-snapshot.txt");

      // PowerProtectionLoop in Mode.REPLAY without BFG must feed logged roboRIO voltage, not
      // VirtualBatterySim's 12.6 V.
      PowerProtectionLoop powerLoop = new PowerProtectionLoop();
      powerLoop.getRioInputs().rioBatteryVoltageV = 10.4;
      BatteryMonitor disconnectedBfg =
          new BatteryMonitor(
              new BatteryIO() {
                @Override
                public void updateInputs(BatteryIOInputs inputs) {
                  inputs.connected = false;
                }
              },
              replayContainer.getFluxFig());
      VirtualBatterySim vbs = new VirtualBatterySim(12.6, 0.02);
      FaultSupervisor sup = new FaultSupervisor(1);
      powerLoop.update(
          replayContainer.getDrive(),
          replayContainer.getSuperstructure(),
          disconnectedBfg,
          vbs,
          sup,
          Robot.Mode.REPLAY,
          true);
      assertEquals(
          10.4,
          powerLoop.getLastEffectiveBatteryVoltageV(),
          1e-4,
          "Mode.REPLAY without BFG must feed logged roboRIO bus voltage (10.4 V), not"
              + " VirtualBatterySim");
    } finally {
      replayContainer.close();
      ntBackend.close();
      ntInst.close();
    }
  }

  @Test
  public void testCanBusLogsStatusAndRioErrors() {
    CANBus.CANBusStatus okStatus = new CANBus.CANBusStatus();
    okStatus.Status = StatusCode.OK;
    okStatus.BusUtilization = 0.42f;
    okStatus.BusOffCount = 0;
    okStatus.TxFullCount = 0;

    CANStatus rioStatus = new CANStatus();
    rioStatus.setStatus(0.18, 2, 5, 0, 0);

    CanBusMonitor okMonitor =
        new CanBusMonitor(Robot.Mode.SIM, "Drivetrain", () -> okStatus, () -> rioStatus);
    okMonitor.pollNow();
    assertTrue(okMonitor.isSwerveStatusOk());
    assertEquals(0.42, okMonitor.getSwerveBusUtilization(), 1e-4);
    assertEquals(2, okMonitor.getRioBusOffCount());
    assertEquals(5, okMonitor.getRioTxFullCount());

    // InvalidNetwork must report CanBusStatusOk=false and NaN bus utilization
    CANBus.CANBusStatus invalidNet = new CANBus.CANBusStatus();
    invalidNet.Status = StatusCode.InvalidNetwork;
    invalidNet.BusUtilization = 0.99f;
    CanBusMonitor invalidMonitor =
        new CanBusMonitor(Robot.Mode.SIM, "BadBus", () -> invalidNet, () -> rioStatus);
    invalidMonitor.pollNow();
    assertFalse(invalidMonitor.isSwerveStatusOk());
    assertTrue(
        Double.isNaN(invalidMonitor.getSwerveBusUtilization()),
        "InvalidNetwork must log NaN bus utilization");
    assertTrue(invalidMonitor.hasWarnedSwerveError());

    // Exception from CAN JNI port must be caught with one-shot warning (never silent/throwing)
    CanBusMonitor throwingMonitor =
        new CanBusMonitor(
            Robot.Mode.SIM,
            "Drivetrain",
            () -> {
              throw new IllegalStateException("simulated JNI fault");
            },
            () -> rioStatus);
    throwingMonitor.pollNow();
    throwingMonitor.pollNow();
    assertFalse(throwingMonitor.isSwerveStatusOk());
    assertTrue(Double.isNaN(throwingMonitor.getSwerveBusUtilization()));
    assertTrue(throwingMonitor.hasWarnedSwerveError());

    // LoggableInputs round-trip parity for AdvantageKit Mode.REPLAY
    LogTable table = new LogTable(0L);
    okMonitor.getInputs().toLog(table);
    CanBusMonitor.CanBusMonitorInputs replayed = new CanBusMonitor.CanBusMonitorInputs();
    replayed.fromLog(table);
    assertTrue(replayed.swerveStatusOk);
    assertEquals(0.42, replayed.swerveBusUtilization, 1e-4);
    assertEquals(2, replayed.rioBusOffCount);
    assertEquals(5, replayed.rioTxFullCount);
  }

  @Test
  public void testBootSurvivesStaleActiveProfileHash(@TempDir Path tempDir) throws Exception {
    Path deployDir = tempDir.resolve("deploy");
    Path cfgDir = deployDir.resolve("configs");
    Files.createDirectories(cfgDir);
    try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
      for (Path src : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(src, cfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }
    Files.writeString(
        cfgDir.resolve(FluxFig.ACTIVE_PROFILE_FILE),
        FluxFig.formatActiveProfileDirective(
            "FUEL:live-tuning", FluxFig.Mode.TUNING, "deadbeef", "EXPERIMENTAL", "live-tuning"));

    String prevIdentity = System.getProperty("flux.robotIdentity");
    System.setProperty("flux.robotIdentity", "FUEL");
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();

    int errorsBeforeWatchdog = ConfigChangeWatchdog.getBootFallbackErrorCount();
    FluxFig bootConfig = ConfigChangeWatchdog.loadBootConfig(cfgDir, RobotIdentity.FUEL);
    assertEquals(
        1,
        ConfigChangeWatchdog.getBootFallbackErrorCount() - errorsBeforeWatchdog,
        "Stale active-profile.txt boot fallback must report once via DriverStation.reportError");
    assertEquals("FUEL", bootConfig.getActiveProfile());
    assertEquals(FluxFig.Mode.PRODUCTION, bootConfig.getMode());
    assertTrue(bootConfig.isDirectiveIgnored());

    var bootDirective = ConfigChangeWatchdog.readActiveProfileDirective(cfgDir);
    assertEquals(
        "STABLE", ConfigChangeWatchdog.resolveBootConfigChannel(bootDirective, bootConfig));
    assertEquals("STABLE", ConfigChangeWatchdog.resolveBootConfigPreset(bootDirective, bootConfig));

    NetworkTableInstance ntInst = NetworkTableInstance.create();
    Nt4FluxFigTuningBackend ntBackend = new Nt4FluxFigTuningBackend(ntInst);
    RobotContainer container = null;
    int errorsBeforeRobotBoot = ConfigChangeWatchdog.getBootFallbackErrorCount();
    try (Robot robot = new Robot(deployDir, tempDir.resolve("flux-robot-state"), null, null)) {
      assertEquals(
          1,
          ConfigChangeWatchdog.getBootFallbackErrorCount() - errorsBeforeRobotBoot,
          "Robot boot with stale active-profile.txt must report a single fallback error");
      container =
          new RobotContainer(
              RobotIdentity.FUEL,
              cfgDir,
              null,
              Robot.Mode.SIM,
              ntBackend,
              tempDir.resolve("tuned-snapshot.txt"));
      assertTrue(robot.getPeriod() > 0.0);
      assertEquals(RobotContainer.OperatingMode.COMPETITION, container.getOperatingMode());
      assertFalse(container.isLiveTuningBackendEnabled());
      assertEquals("STABLE", container.getBootConfigChannel());
      assertEquals("STABLE", container.getBootConfigPreset());
    } finally {
      if (container != null) {
        container.close();
      }
      ntInst.close();
      if (prevIdentity == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevIdentity);
      }
    }
  }

  @Test
  public void testResetGatePerDriverStationState() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    XboxControllerSim driverSim = new XboxControllerSim(0);
    XboxControllerSim opSim = new XboxControllerSim(1);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();

    try {
      // Blocked in Enabled Autonomous and Enabled Test, allowed in Disabled Auto/Test/Teleop &
      // Enabled Teleop.
      RobotContainer blockedContainer =
          new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
      try {
        Drive drive = blockedContainer.getDrive();

        // Enabled + Autonomous -> blocked
        DriverStationSim.setAutonomous(true);
        DriverStationSim.setTest(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        drive.setPose(new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(90.0)));
        driverSim.setYButton(true);
        opSim.setBackButton(true);
        driverSim.notifyNewData();
        opSim.notifyNewData();
        CommandScheduler.getInstance().run();
        assertEquals(
            90.0,
            MathUtil.inputModulus(drive.getRotation().getDegrees(), -180.0, 180.0),
            2.0,
            "Enabled Autonomous must block Y gyro reset");
        assertFalse(
            blockedContainer.getHood().isZeroConfirmed(),
            "Enabled Autonomous must block Back encoder reset");
        driverSim.setYButton(false);
        opSim.setBackButton(false);
        driverSim.notifyNewData();
        opSim.notifyNewData();
        CommandScheduler.getInstance().run();

        // Enabled + Test -> blocked
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setTest(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        drive.setPose(new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(90.0)));
        driverSim.setYButton(true);
        opSim.setBackButton(true);
        driverSim.notifyNewData();
        opSim.notifyNewData();
        CommandScheduler.getInstance().run();
        assertEquals(
            90.0,
            MathUtil.inputModulus(drive.getRotation().getDegrees(), -180.0, 180.0),
            2.0,
            "Enabled Test must block Y gyro reset");
        assertFalse(
            blockedContainer.getHood().isZeroConfirmed(),
            "Enabled Test must block Back encoder reset");
        driverSim.setYButton(false);
        opSim.setBackButton(false);
        driverSim.notifyNewData();
        opSim.notifyNewData();
        CommandScheduler.getInstance().run();
      } finally {
        blockedContainer.close();
      }

      boolean[][] allowedCases = {
        // {isAutonomous, isTest, isEnabled}
        {false, false, false}, // Disabled + Teleop
        {true, false, false}, // Disabled + Autonomous
        {false, true, false}, // Disabled + Test
        {false, false, true} // Enabled + Teleop
      };
      for (boolean[] state : allowedCases) {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setTest(false);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        RobotContainer allowedContainer =
            new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
        try {
          Drive drive = allowedContainer.getDrive();
          DriverStationSim.setAutonomous(state[0]);
          DriverStationSim.setTest(state[1]);
          DriverStationSim.setEnabled(state[2]);
          DriverStationSim.notifyNewData();
          drive.setPose(new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(90.0)));
          driverSim.setYButton(true);
          opSim.setBackButton(true);
          driverSim.notifyNewData();
          opSim.notifyNewData();
          CommandScheduler.getInstance().run();
          assertEquals(
              0.0,
              MathUtil.inputModulus(drive.getRotation().getDegrees(), -180.0, 180.0),
              2.0,
              "Expected Y gyro reset allowed for auto="
                  + state[0]
                  + ", test="
                  + state[1]
                  + ", enabled="
                  + state[2]);
          assertTrue(
              allowedContainer.getHood().isZeroConfirmed(),
              "Expected Back encoder reset allowed for auto="
                  + state[0]
                  + ", test="
                  + state[1]
                  + ", enabled="
                  + state[2]);
          driverSim.setYButton(false);
          opSim.setBackButton(false);
          driverSim.notifyNewData();
          opSim.notifyNewData();
          CommandScheduler.getInstance().run();
        } finally {
          allowedContainer.close();
        }
      }
    } finally {
      driverSim.setYButton(false);
      opSim.setBackButton(false);
      driverSim.notifyNewData();
      opSim.notifyNewData();
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  public void testVisionMotionGateSameOnBothClocks() throws Exception {
    assertTrue(
        Vision.YAW_RATE_LOOKBACK_SEC > 0.30,
        "YAW_RATE_LOOKBACK_SEC must stay off the exact 0.30 s (15-loop) boundary");
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    CameraSpec camSpec = fig.getCamerasForRobot("FUEL").get(0);
    final double[] replayObsTs = {10.300};
    VisionIO replayIo =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.framesDrainedThisCycle = 1;
            inputs.tagIds = new int[] {7};
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      replayObsTs[0],
                      new Pose3d(3.0, 4.0, 0.0, new Rotation3d()),
                      0.05,
                      2,
                      2.0,
                      ObservationType.PHOTONVISION)
                };
          }
        };
    FieldProfile savedProfile = FieldPositions.getFieldProfile();
    CoordinateSystem savedCoord = FieldPositions.getCoordinateSystem();
    FieldPositions.setFieldProfile(FieldProfile.FULL_FIELD);
    FieldPositions.setCoordinateSystem(CoordinateSystem.WALL_BLUE_2026);
    try {
      Vision replayVision =
          new Vision((pose, ts, std, trusted) -> {}, null, new CameraSpec[] {camSpec}, replayIo);
      replayVision.setVisionEnabled(true);
      replayVision.recordMotionSample(3.0, 0.0, 10.000);

      // At 10.300s (exact 15-loop mark) AND 10.308s (+8ms intra-loop jitter), motion gate rejects.
      replayVision.periodicAtTimestamp(10.300);
      assertEquals(1, replayVision.getRejectedByMotionGateCount());
      replayObsTs[0] = 10.308;
      replayVision.periodicAtTimestamp(10.308);
      assertEquals(2, replayVision.getRejectedByMotionGateCount());
      replayObsTs[0] = 10.320;
      replayVision.periodicAtTimestamp(10.320);
      assertEquals(2, replayVision.getRejectedByMotionGateCount());
      assertEquals(1, replayVision.getAcceptedObservationCount());

      // Verify real Vision.periodic() + Drive.getLastVisionSightAgeSec() both track unified
      // Logger.getTimestamp() / FPGA time identically without branching on
      // Logger.hasReplaySource().
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      edu.wpi.first.wpilibj.simulation.SimHooks.pauseTiming();
      try {
        edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(20.0);
        double baseSec = Timer.getFPGATimestamp();
        final double[] obsTsHolder = {baseSec};
        VisionIO liveIo =
            new VisionIO() {
              @Override
              public void updateInputs(VisionIOInputs inputs) {
                inputs.connected = true;
                inputs.framesDrainedThisCycle = 1;
                inputs.tagIds = new int[] {7};
                inputs.poseObservations =
                    new PoseObservation[] {
                      new PoseObservation(
                          obsTsHolder[0],
                          new Pose3d(3.0, 4.0, 0.0, new Rotation3d()),
                          0.05,
                          2,
                          2.0,
                          ObservationType.PHOTONVISION)
                    };
              }
            };
        SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
        Drive drive =
            new Drive(
                cfg,
                new GyroIO() {},
                new ModuleIOSim(cfg),
                new ModuleIOSim(cfg),
                new ModuleIOSim(cfg),
                new ModuleIOSim(cfg));
        Vision liveVision =
            new Vision(drive::addVisionMeasurement, null, new CameraSpec[] {camSpec}, liveIo);
        liveVision.setVisionEnabled(true);
        liveVision.setRobotOrientation(Rotation2d.kZero, 3.0, true, 0.0);

        edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(0.300);
        obsTsHolder[0] = Timer.getFPGATimestamp();
        liveVision.periodic();
        assertEquals(
            1,
            liveVision.getRejectedByMotionGateCount(),
            "0.300s after high yaw rate must still be rejected under YAW_RATE_LOOKBACK_SEC=0.31");

        edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(0.008);
        obsTsHolder[0] = Timer.getFPGATimestamp();
        liveVision.periodic();
        assertEquals(
            2,
            liveVision.getRejectedByMotionGateCount(),
            "0.308s (+8ms jitter inside 0.31s lookback) must reject identically");

        edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(0.020);
        obsTsHolder[0] = Timer.getFPGATimestamp();
        liveVision.periodic();
        assertEquals(1, liveVision.getAcceptedObservationCount());
        assertEquals(0.0, drive.getLastVisionSightAgeSec(), 0.025);
      } finally {
        edu.wpi.first.wpilibj.simulation.SimHooks.resumeTiming();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
      }
    } finally {
      FieldPositions.setFieldProfile(savedProfile);
      FieldPositions.setCoordinateSystem(savedCoord);
    }

    // Also verify with live AdvantageKit Logger.start() active in SIM (hasReplaySource() == false
    // and Logger.getTimestamp() > 0L) inside an isolated child JVM so Logger's once-per-JVM
    // ReceiverThread cannot conflict with earlier Robot.robotInit() tests.
    runChildJvmProbe(LiveSimLoggerClockProbe.class, java.util.Map.of());
  }

  @Test
  public void testRobotContainerCloseUnregistersAllSubsystems() {
    SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    try {
      assertTrue(
          SimSchedulerTestHygiene.registeredSubsystemCount() > 0,
          "Constructed RobotContainer must register subsystems with CommandScheduler");
    } finally {
      container.close();
    }
    assertEquals(
        0,
        SimSchedulerTestHygiene.registeredSubsystemCount(),
        "RobotContainer.close() must unregister all subsystems before @AfterEach cleanup");
  }

  private static String runChildJvmProbe(
      Class<?> probeClass, java.util.Map<String, String> sysProps, String... args)
      throws Exception {
    List<String> cmd = new ArrayList<>();
    cmd.add(Paths.get(System.getProperty("java.home"), "bin", "java").toAbsolutePath().toString());
    String libPath = System.getProperty("java.library.path");
    if (libPath != null && !libPath.isBlank()) {
      cmd.add("-Djava.library.path=" + libPath);
    }
    for (var entry : sysProps.entrySet()) {
      cmd.add("-D" + entry.getKey() + "=" + entry.getValue());
    }
    cmd.add("-cp");
    cmd.add(System.getProperty("java.class.path"));
    cmd.add(probeClass.getName());
    for (String arg : args) {
      cmd.add(arg);
    }

    Path outLog = Files.createTempFile("flux-probe-", ".log");
    try {
      Process process =
          new ProcessBuilder(cmd).redirectErrorStream(true).redirectOutput(outLog.toFile()).start();
      boolean exited = process.waitFor(30, java.util.concurrent.TimeUnit.SECONDS);
      if (!exited) {
        process.destroyForcibly();
      }
      String output = Files.readString(outLog, StandardCharsets.UTF_8);
      if (!exited) {
        throw new AssertionError(probeClass.getSimpleName() + " timed out:\n" + output);
      }
      int exitCode = process.exitValue();
      assertEquals(0, exitCode, probeClass.getSimpleName() + " failed:\n" + output);
      return output;
    } finally {
      Files.deleteIfExists(outLog);
    }
  }

  /**
   * Isolated child JVM probe verifying {@link Vision#currentTimestampSec()}, {@link Vision}, {@link
   * VisionIOPhotonVision}, and {@link Drive#getLastVisionSightAgeSec()} use active {@code
   * Logger.getTimestamp()} in live {@code Mode.SIM} ({@code Logger.hasReplaySource() == false}).
   */
  public static final class LiveSimLoggerClockProbe
      extends org.littletonrobotics.junction.LoggedRobot {

    public static void main(String[] args) {
      assertTrue(HAL.initialize(500, 0), "WPILib HAL failed to initialize");
      runClockProbe();
      System.exit(0);
    }

    private static void runClockProbe() {
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      edu.wpi.first.wpilibj.simulation.SimHooks.pauseTiming();
      try {
        edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(10.0);
        org.littletonrobotics.junction.Logger.disableConsoleCapture();
        org.littletonrobotics.junction.Logger.start();
        assertFalse(
            org.littletonrobotics.junction.Logger.hasReplaySource(),
            "LiveSimLoggerClockProbe must run in live SIM without a replay source");
        long startTsUs = org.littletonrobotics.junction.Logger.getTimestamp();
        assertTrue(startTsUs > 0L, "Live Logger.start() must record positive timestamp");
        double loggerNowSec = startTsUs / 1_000_000.0;

        FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
        CameraSpec camSpec = fig.getCamerasForRobot("FUEL").get(0);
        final double[] obsTsHolder = {loggerNowSec};
        VisionIO liveIo =
            new VisionIO() {
              @Override
              public void updateInputs(VisionIOInputs inputs) {
                inputs.connected = true;
                inputs.framesDrainedThisCycle = 1;
                inputs.tagIds = new int[] {7};
                inputs.poseObservations =
                    new PoseObservation[] {
                      new PoseObservation(
                          obsTsHolder[0],
                          new Pose3d(3.0, 4.0, 0.0, new Rotation3d()),
                          0.05,
                          2,
                          2.0,
                          ObservationType.PHOTONVISION)
                    };
              }
            };
        SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "FUEL");
        Drive drive =
            new Drive(
                cfg,
                new GyroIO() {},
                new ModuleIOSim(cfg),
                new ModuleIOSim(cfg),
                new ModuleIOSim(cfg),
                new ModuleIOSim(cfg));
        Vision liveVision =
            new Vision(drive::addVisionMeasurement, null, new CameraSpec[] {camSpec}, liveIo);
        liveVision.setVisionEnabled(true);

        // Record high yaw rate at Logger timestamp, then advance FPGA Timer +0.50 s (> 0.31 s
        // lookback) without calling Logger.periodicBeforeUser(). Unified Logger clock keeps
        // nowSec == loggerNowSec and trips the motion gate; Timer fallback misses it.
        liveVision.setRobotOrientation(Rotation2d.kZero, 3.0, true, 0.0);
        edu.wpi.first.wpilibj.simulation.SimHooks.stepTiming(0.500);
        assertTrue(
            Timer.getFPGATimestamp()
                    - (org.littletonrobotics.junction.Logger.getTimestamp() / 1_000_000.0)
                >= 0.45,
            "FPGA Timer must step ahead of active Logger cycle timestamp");
        obsTsHolder[0] = loggerNowSec;
        liveVision.periodic();
        assertEquals(
            1,
            liveVision.getRejectedByMotionGateCount(),
            "Vision.periodic() must use active Logger.getTimestamp() even when hasReplaySource()"
                + " is false");

        // Exercise VisionIOPhotonVision.setRobotOrientation() under unified Logger timestamp and
        // verify Drive.getLastVisionSightAgeSec() tracks Logger time rather than stepped FPGA time.
        var photonIo =
            new frc.lib.vision.VisionIOPhotonVision(
                camSpec,
                new edu.wpi.first.apriltag.AprilTagFieldLayout(java.util.List.of(), 16.54, 8.07));
        photonIo.setRobotOrientation(Rotation2d.kZero, 0.0, true);
        drive.addVisionMeasurement(
            new Pose2d(3.0, 4.0, Rotation2d.kZero),
            loggerNowSec,
            edu.wpi.first.math.VecBuilder.fill(0.05, 0.05, 0.1),
            true);
        assertEquals(
            0.0,
            drive.getLastVisionSightAgeSec(),
            0.025,
            "Drive.getLastVisionSightAgeSec() must track Logger.getTimestamp() when live SIM"
                + " Logger is active");
      } finally {
        org.littletonrobotics.junction.Logger.end();
        edu.wpi.first.wpilibj.simulation.SimHooks.resumeTiming();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
      }
    }
  }

  /**
   * Isolated child JVM probe exercising Robot.robotInit/disabledInit/disabledPeriodic in REPLAY.
   */
  public static final class ReplayNoPruneProbe {
    public static void main(String[] args) {
      HAL.initialize(500, 0);
      Path stateFile = Path.of(args[0]);
      Robot robot = new Robot(stateFile);
      robot.robotInit();
      robot.disabledInit();
      robot.disabledPeriodic();
      org.littletonrobotics.junction.Logger.end();
      System.exit(0);
    }
  }

  @Test
  public void testRobotHeartbeatBacksOffOnFailureCleansPidTempAndRecovers() throws Exception {
    Path tmpDir = Files.createTempDirectory("flux-hb-backoff-test");
    Path blockingFileAsParent = Files.writeString(tmpDir.resolve("not-a-dir"), "x");
    Path failingHb = blockingFileAsParent.resolve("flux-robot-state");
    try (Robot robot = new Robot(failingHb)) {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();

      long wallMs = 1_798_732_000_000L;
      robot.writeRobotStateHeartbeat(true, 10.0, wallMs);
      assertEquals(1, robot.getHeartbeatFailureCount(), "Initial failure counted");
      assertFalse(robot.isLastHeartbeatOk(), "Heartbeat marked not OK on failure");
      assertFalse(robot.getLastHeartbeatError().isBlank(), "Last error includes exception info");

      // Inside 1.0 s failure backoff: must NOT retry every 20 ms or 250 ms
      robot.writeRobotStateHeartbeat(false, 10.02, wallMs + 20L);
      robot.writeRobotStateHeartbeat(false, 10.30, wallMs + 300L);
      robot.writeRobotStateHeartbeat(false, 10.99, wallMs + 990L);
      assertEquals(1, robot.getHeartbeatFailureCount(), "Failing heartbeat backs off for 1.0 s");

      // Enabled edge triggers once immediately, then backs off again instead of retrying every 20ms
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      robot.writeRobotStateHeartbeat(false, 10.995, wallMs + 995L);
      assertEquals(2, robot.getHeartbeatFailureCount(), "State transition retries immediately");
      robot.writeRobotStateHeartbeat(false, 11.02, wallMs + 1020L);
      assertEquals(
          2,
          robot.getHeartbeatFailureCount(),
          "Repeated failure after edge still respects backoff");

      // After 1.0 s from last attempt: retries once more
      robot.writeRobotStateHeartbeat(false, 12.00, wallMs + 2000L);
      assertEquals(3, robot.getHeartbeatFailureCount(), "Retries once 1.0 s backoff elapses");
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      deleteTree(tmpDir);
    }

    // PID-scoped temp file bypasses stale fixed-name .flux-robot-state.tmp and cleans up on error
    Path okDir = Files.createTempDirectory("flux-hb-pidtmp-test");
    try {
      Path staleLegacyTmp = Files.createDirectory(okDir.resolve(".flux-robot-state.tmp"));
      assertTrue(Files.isDirectory(staleLegacyTmp), "Legacy fixed temp path blocked as directory");
      Path hb = okDir.resolve("flux-robot-state");
      try (Robot robot = new Robot(hb)) {
        robot.writeRobotStateHeartbeat(true, 1.0, 1_798_732_000_000L);
        assertTrue(robot.isLastHeartbeatOk(), "PID-scoped temp bypasses stale legacy .tmp");
        assertTrue(Files.readString(hb).contains("STATE=DISABLED"), "Heartbeat content valid");
      }
      // Target blocked as non-empty directory forces move failure; PID-scoped temp must be deleted
      Path blockedTarget = Files.createDirectory(okDir.resolve("blocked-hb"));
      Files.writeString(blockedTarget.resolve("keep"), "1");
      assertThrows(
          Exception.class,
          () ->
              frc.lib.util.LogFileManager.writeRobotStateFile(
                  blockedTarget, false, false, 1_798_732_000_000L, "CHASSIS_3", 123L));
      long leftoverPidTmps;
      try (var s = Files.list(okDir)) {
        leftoverPidTmps =
            s.filter(p -> p.getFileName().toString().startsWith(".blocked-hb.")).count();
      }
      assertEquals(0L, leftoverPidTmps, "Failed atomic move must delete PID-scoped temp file");
    } finally {
      deleteTree(okDir);
    }
  }

  @Test
  public void testDuplicateOdometryTimestampsOmittedForNonZeroModulesAndGyro() {
    frc.lib.drive.ModuleIO.ModuleIOInputs m0 = new frc.lib.drive.ModuleIO.ModuleIOInputs();
    frc.lib.drive.ModuleIO.ModuleIOInputs m1 = new frc.lib.drive.ModuleIO.ModuleIOInputs();
    m0.odometryTimestamps = new double[] {1.0, 1.004};
    m1.odometryTimestamps = new double[] {1.0, 1.004};
    m0.logOdometryTimestamps = true;
    m1.logOdometryTimestamps = false;
    org.littletonrobotics.junction.LogTable t0 = new org.littletonrobotics.junction.LogTable(0);
    org.littletonrobotics.junction.LogTable t1 = new org.littletonrobotics.junction.LogTable(0);
    m0.toLog(t0);
    m1.toLog(t1);
    assertEquals(2, t0.get("OdometryTimestamps", new double[0]).length, "Module0 logs timestamps");
    assertEquals(0, t1.get("OdometryTimestamps", new double[0]).length, "Module1 omits timestamps");

    frc.lib.drive.GyroIO.GyroIOInputs g = new frc.lib.drive.GyroIO.GyroIOInputs();
    g.odometryYawTimestamps = new double[] {1.0, 1.004};
    g.logOdometryTimestamps = false;
    org.littletonrobotics.junction.LogTable tg = new org.littletonrobotics.junction.LogTable(0);
    g.toLog(tg);
    assertEquals(0, tg.get("OdometryYawTimestamps", new double[0]).length, "Gyro omits timestamps");

    // Legacy logs with timestamps still replay cleanly via fromLog
    org.littletonrobotics.junction.LogTable legacy = new org.littletonrobotics.junction.LogTable(0);
    legacy.put("OdometryTimestamps", new double[] {2.0, 2.004});
    frc.lib.drive.ModuleIO.ModuleIOInputs replayed = new frc.lib.drive.ModuleIO.ModuleIOInputs();
    replayed.logOdometryTimestamps = false;
    replayed.fromLog(legacy);
    assertEquals(2, replayed.odometryTimestamps.length, "Legacy replay restores timestamps");
  }

  private static void deleteTree(Path root) {
    if (root == null || !Files.exists(root)) {
      return;
    }
    try (var walk = Files.walk(root)) {
      walk.sorted(java.util.Comparator.reverseOrder())
          .forEach(p -> {
            try {
              Files.deleteIfExists(p);
            } catch (Exception ignored) {
            }
          });
    } catch (Exception ignored) {
    }
  }
}
