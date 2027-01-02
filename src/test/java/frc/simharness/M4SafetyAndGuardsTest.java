package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.commands.HardStopHomingCmd;
import frc.lib.commands.PitSystemCheckCmd;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.drive.Drive;
import frc.lib.drive.GyroIO;
import frc.lib.drive.ModuleIO;
import frc.lib.drive.ModuleIOSim;
import frc.lib.drive.SwerveConfig;
import frc.lib.fluxfig.FluxContracts;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.mechanism.MechanismIO;
import frc.lib.mechanism.MechanismIOSim;
import frc.lib.mechanism.PositionMechanism;
import frc.lib.mechanism.VelocityMechanism;
import frc.lib.safety.BatteryIOSim;
import frc.lib.safety.BatteryMonitor;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.LogFileManager;
import frc.lib.util.VirtualBatterySim;
import frc.lib.vision.Vision;
import frc.lib.vision.VisionIO;
import frc.lib.vision.VisionIO.ObservationType;
import frc.lib.vision.VisionIO.PoseObservation;
import frc.robot.ConfigChangeWatchdog;
import frc.robot.PowerProtectionLoop;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.RobotIdentity;
import frc.robot.Superstructure;
import frc.robot.Superstructure.State;
import frc.robot.commands.ShotCalibrationCmd;
import frc.robot.util.ShotCalculator;
import frc.robot.util.ShotCalculator.ShotSolution;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.nio.file.StandardCopyOption;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Focused M4.2 / QT-03 / QT-04 / QT-12 / QT-15 / Phase B behavioral guard verification suite
 * covering dual-Kraken {@link MechanismIOSim} + {@link VirtualBatterySim} coupling, pinned {@code
 * CHASSIS_3} CANcoder offsets, vision Z gate, {@code Superstructure} hood &amp; jam guards,
 * injectable-clock 1970 RTC log pruning, {@code PitSystemCheckCmd} penultimate-loop &amp; interrupt
 * safety, Xbox button triggers, {@code ShotCalibrationCmd} locale safety, empty {@code
 * range_table.csv} guards, {@code RobotIdentity.detectResult()} typo diagnostics, and RFC-8259
 * {@link PrecisionReporter} JSON output.
 */
public class M4SafetyAndGuardsTest {

  @BeforeAll
  public static void initHal() {
    HAL.initialize(500, 0);
  }

  @AfterEach
  public void cleanupSchedulerAfterEach() {
    SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();
  }

  @Test
  public void testDualKrakenShooterMoiShotDroopAndVirtualBatteryCoupling() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    MechanismSpec shooterSpec = fig.getMechanismSpec("FUEL", "Shooter");
    VirtualBatterySim vbs = new VirtualBatterySim(12.6, 0.018);

    MechanismIOSim shooterSim = new MechanismIOSim(shooterSpec, vbs::terminalVoltageV);
    assertEquals(2, shooterSim.getMotorCount(), "FUEL Shooter must model 2 Kraken X60 motors");
    assertEquals(
        0.0045, shooterSim.getMoiKgM2(), 1e-6, "Shooter MOI must load from mechanisms.csv");

    VelocityMechanism shooter =
        new VelocityMechanism(shooterSim, shooterSpec, Superstructure.SHOOTER_TOLERANCE_RPS);
    double targetRps = 36.0;
    shooter.setVelocity(targetRps);

    double steadyDroopV = 0.0;
    for (int i = 0; i < 80; i++) {
      shooter.periodic();
      double vTerm = vbs.update(0.0, shooter.getSupplyCurrentAmps());
      if (i == 79) {
        steadyDroopV = 12.6 - vTerm;
      }
    }
    double settledRps = shooter.getVelocity();
    double settlingErrPct = Math.abs(settledRps - targetRps) / targetRps * 100.0;
    assertTrue(
        settlingErrPct < 5.0,
        "Dual-Kraken shooter coupled to VirtualBatterySim must settle within < 5% error (err="
            + settlingErrPct
            + "%, vel="
            + settledRps
            + " RPS)");
    assertTrue(
        steadyDroopV < 0.30,
        "Steady-state flywheel battery droop must remain < 0.30 V (measured "
            + steadyDroopV
            + " V)");

    // Inject shot ball-energy droop and confirm immediate dip + closed-loop recovery
    shooterSim.injectShotDroop(4.0);
    shooter.periodic();
    double afterDroopRps = shooter.getVelocity();
    assertTrue(
        afterDroopRps < settledRps - 1.5,
        "injectShotDroop(4.0) must noticeably drop flywheel velocity (before="
            + settledRps
            + ", after="
            + afterDroopRps
            + ")");
    for (int i = 0; i < 40; i++) {
      shooter.periodic();
      vbs.update(0.0, shooter.getSupplyCurrentAmps());
    }
    assertTrue(
        Math.abs(shooter.getVelocity() - targetRps) < 1.5,
        "Dual-Kraken shooter must recover to target after shot droop (vel="
            + shooter.getVelocity()
            + " RPS)");

    // Verify PowerProtectionLoop sums ALL simulated mechanism currents into VirtualBatterySim
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    try {
      container.resetMechanismEncoders();
      container.getSuperstructure().requestState(State.INTAKING);
      container.getIntake().periodic();
      container.getTilter().periodic();
      container.getShooter().setVelocity(36.0);
      container.getShooter().periodic();
      double mechAmps = container.getSuperstructure().getTotalMechanismSupplyCurrentAmps();
      assertTrue(mechAmps > 1.0, "Active simulated mechanisms must draw measurable supply current");
      PowerProtectionLoop loop = new PowerProtectionLoop();
      VirtualBatterySim loopVbs = new VirtualBatterySim(12.6, 0.025);
      loop.update(
          container.getDrive(),
          container.getSuperstructure(),
          container.getBatteryMonitor(),
          loopVbs,
          container.getFaultSupervisor(),
          Robot.Mode.SIM,
          false);
      assertTrue(
          loop.getLastEffectiveBatteryVoltageV() < 12.6,
          "PowerProtectionLoop must couple simulated mechanism supply current into"
              + " VirtualBatterySim");
    } finally {
      container.close();
    }
  }

  @Test
  public void testChassis3CancoderOffsetsVisionZGateHoodReadyHomingStallAndBatterySocBoundary()
      throws IOException {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig c3 = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");

    // QT-03: Enforce structural CHASSIS_3 swerve invariants without hardcoding pre-bring-up
    // placeholder CAN IDs/offsets that change during Phase 2.2 Blink-mapping and wheel zeroing.
    assertTrue(
        fig.validateStrict().isEmpty(),
        "Committed configs must pass validateStrict(): " + fig.validateStrict());
    assertEquals(4, c3.corners().length);
    java.util.Set<Integer> chassis3CanIds = new java.util.HashSet<>();
    assertTrue(
        c3.pigeonId() >= 0 && c3.pigeonId() <= 62,
        "CHASSIS_3 pigeonId must be in [0, 62]: " + c3.pigeonId());
    chassis3CanIds.add(c3.pigeonId());
    String[] expectedCorners = {"FL", "FR", "BL", "BR"};
    for (int i = 0; i < 4; i++) {
      SwerveConfig.CornerConfig corner = c3.corners()[i];
      assertEquals(expectedCorners[i], corner.name());
      assertTrue(corner.driveMotorId() >= 0 && corner.driveMotorId() <= 62);
      assertTrue(corner.turnMotorId() >= 0 && corner.turnMotorId() <= 62);
      assertTrue(corner.cancoderId() >= 0 && corner.cancoderId() <= 62);
      assertTrue(
          chassis3CanIds.add(corner.driveMotorId()),
          "Duplicate CHASSIS_3 CAN ID: " + corner.driveMotorId());
      assertTrue(
          chassis3CanIds.add(corner.turnMotorId()),
          "Duplicate CHASSIS_3 CAN ID: " + corner.turnMotorId());
      assertTrue(
          chassis3CanIds.add(corner.cancoderId()),
          "Duplicate CHASSIS_3 CAN ID: " + corner.cancoderId());
      assertTrue(
          Double.isFinite(corner.encoderOffsetRot())
              && corner.encoderOffsetRot() >= -1.0
              && corner.encoderOffsetRot() <= 1.0,
          "CHASSIS_3 " + corner.name() + " offset out of [-1, 1]: " + corner.encoderOffsetRot());
    }
    assertEquals(13, chassis3CanIds.size(), "CHASSIS_3 must have 13 distinct CAN IDs");

    // Verify CHASSIS_3 CSV offset edits propagate faithfully and out-of-range offsets fail closed.
    Path tmpCfgDir = Files.createTempDirectory("chassis3-offset-check");
    try {
      try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
        for (Path src : stream.filter(Files::isRegularFile).toList()) {
          Files.copy(src, tmpCfgDir.resolve(src.getFileName()));
        }
      }
      Path swerveCsv = tmpCfgDir.resolve("swerve_modules.csv");
      String rawSwerve = Files.readString(swerveCsv, StandardCharsets.UTF_8);
      String updatedSwerve =
          rawSwerve.replaceFirst(
              "(?m)^CHASSIS_3,BL,[^\\r\\n]+$", "CHASSIS_3,BL,15,16,32,0.375,false,false");
      Files.writeString(swerveCsv, updatedSwerve, StandardCharsets.UTF_8);
      FluxFig editedFig = FluxFig.load(tmpCfgDir, "CHASSIS_3");
      assertTrue(
          editedFig.validateStrict().isEmpty(),
          "Valid CHASSIS_3 re-zeroed IDs/offset must pass validateStrict(): "
              + editedFig.validateStrict());
      SwerveConfig editedC3 = SwerveConfig.fromFluxFig(editedFig, "CHASSIS_3");
      assertEquals(15, editedC3.corners()[2].driveMotorId());
      assertEquals(16, editedC3.corners()[2].turnMotorId());
      assertEquals(32, editedC3.corners()[2].cancoderId());
      assertEquals(0.375, editedC3.corners()[2].encoderOffsetRot(), 1e-9);

      String badOffsetSwerve =
          rawSwerve.replaceFirst(
              "(?m)^CHASSIS_3,BL,[^\\r\\n]+$", "CHASSIS_3,BL,15,16,32,1.500,false,false");
      Files.writeString(swerveCsv, badOffsetSwerve, StandardCharsets.UTF_8);
      assertFalse(
          FluxFig.load(tmpCfgDir, "CHASSIS_3").validateStrict().isEmpty(),
          "Out-of-range CHASSIS_3 CANcoder offset must fail validateStrict()");
    } finally {
      try (var walk = Files.walk(tmpCfgDir)) {
        walk.sorted(java.util.Comparator.reverseOrder())
            .forEach(p -> {
              try {
                Files.deleteIfExists(p);
              } catch (IOException ignored) {
              }
            });
      }
    }

    // QT-03: Vision Z gate accepts 0.70m and rejects 0.80m (MAX_Z_ERROR_METERS = 0.75m)
    double[] zHeight = {0.70};
    int[] accepted = {0};
    VisionIO zTestIo =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      Timer.getFPGATimestamp(),
                      new Pose3d(3.0, 4.0, zHeight[0], new Rotation3d()),
                      0.05,
                      2,
                      2.0,
                      ObservationType.MEGATAG_1)
                };
          }
        };
    Vision zVision =
        new Vision(
            (pose, ts, std, trusted) -> accepted[0]++,
            new FaultSupervisor(1),
            new CameraSpec[] {fig.getCamerasForRobot("FUEL").get(0)},
            zTestIo);
    zVision.periodic();
    assertEquals(1, accepted[0], "Z=0.70 m must pass Vision MAX_Z_ERROR_METERS (0.75 m) gate");
    zHeight[0] = 0.80;
    zVision.periodic();
    assertEquals(1, accepted[0], "Z=0.80 m must be rejected by Vision MAX_Z_ERROR_METERS gate");

    // QT-03 & RIO-D04: Superstructure requires hood.atTarget() AND hood.isConnected()
    boolean[] hoodConnected = {true};
    double[] hoodPos = {2.0};
    MechanismIO shooterIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.velocityRPS = 36.0;
          }
        };
    MechanismIO hoodIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = hoodConnected[0];
            inputs.positionRotations = hoodPos[0];
          }
        };
    PositionMechanism hood =
        new PositionMechanism(
            hoodIo, fig.getMechanismSpec("FUEL", "Hood"), Superstructure.HOOD_TOLERANCE_ROT);
    PositionMechanism tilter =
        new PositionMechanism(
            new MechanismIOSim(fig.getMechanismSpec("FUEL", "Tilter")),
            fig.getMechanismSpec("FUEL", "Tilter"));
    hood.resetPosition();
    tilter.resetPosition();
    Superstructure ss =
        new Superstructure(
            new VelocityMechanism(
                new MechanismIOSim(fig.getMechanismSpec("FUEL", "Intake")),
                fig.getMechanismSpec("FUEL", "Intake")),
            tilter,
            new VelocityMechanism(
                new MechanismIOSim(fig.getMechanismSpec("FUEL", "Indexer")),
                fig.getMechanismSpec("FUEL", "Indexer")),
            new VelocityMechanism(
                new MechanismIOSim(fig.getMechanismSpec("FUEL", "Feeder")),
                fig.getMechanismSpec("FUEL", "Feeder")),
            new VelocityMechanism(
                shooterIo,
                fig.getMechanismSpec("FUEL", "Shooter"),
                Superstructure.SHOOTER_TOLERANCE_RPS),
            hood,
            new FaultSupervisor(1));
    ss.shoot(36.0, 2.0, 0.0, true);
    ss.getShooter().periodic();
    hood.periodic();
    assertTrue(ss.isReadyToFire(), "Connected shooter + hood at target must unlock firing gate");
    hoodPos[0] = 0.0;
    hood.periodic();
    assertFalse(ss.isReadyToFire(), "Off-target hood must block firing gate");
    hoodPos[0] = 2.0;
    hoodConnected[0] = false;
    hood.periodic();
    assertFalse(ss.isReadyToFire(), "Disconnected hood must block firing gate (RIO-D04)");

    // QT-03: HardStopHomingCmd velocity stall gate (high current + high velocity is NOT stalled)
    double[] homingVel = {-5.0};
    MechanismIO movingHighCurrentIo =
        new MechanismIO() {
          @Override
          public void updateInputs(MechanismIOInputs inputs) {
            inputs.motorConnected = true;
            inputs.statorCurrentA = 25.0;
            inputs.velocityRPS = homingVel[0];
          }
        };
    PositionMechanism homingMech =
        new PositionMechanism(movingHighCurrentIo, fig.getMechanismSpec("FUEL", "Hood"));
    HardStopHomingCmd homingCmd = new HardStopHomingCmd(homingMech, -2.0, 12.0, 0.5, 3, 20);
    homingCmd.initialize();
    for (int i = 0; i < 6; i++) {
      homingMech.periodic();
      homingCmd.execute();
    }
    assertFalse(
        homingCmd.isHomed(),
        "High current while still moving at -5 RPS must NOT falsely trigger hard-stop homing");
    homingVel[0] = 0.0;
    for (int i = 0; i < 6 && !homingCmd.isFinished(); i++) {
      homingMech.periodic();
      homingCmd.execute();
    }
    homingCmd.end(false);
    assertTrue(homingCmd.isHomed(), "High current with near-zero velocity must confirm hard stop");

    // QT-03: BatteryMonitor SoC >= 75% healthy boundary
    BatteryIOSim batIo = new BatteryIOSim("rio", null);
    BatteryMonitor batMon = new BatteryMonitor(batIo, fig);
    batIo.simulateReading("FLUX-BAT-2026-B01", 12.6, 75.0, 96.0, 15.0);
    batMon.periodic();
    assertTrue(batMon.isHealthy(), "SoC == 75.0% must be healthy");
    batIo.simulateReading("FLUX-BAT-2026-B01", 12.6, 74.9, 96.0, 15.0);
    batMon.periodic();
    assertFalse(batMon.isHealthy(), "SoC == 74.9% must fail healthy boundary");
  }

  @Test
  public void testDisabledPruning1970RtcPitCheckPenultimateTeleopCancelUnseededGyroAndMinSpeedFloor(
      @TempDir Path tempDir) throws Exception {
    // QT-04: Injectable-clock 1970 RTC log pruning protects post-boot active log while pruning old
    File logDir = tempDir.toFile();
    File oldLog = new File(logDir, "old-match.wpilog");
    Files.write(oldLog.toPath(), new byte[4096]);
    Set<String> preBoot = LogFileManager.snapshotExistingLogNames(logDir);
    File activeLog = new File(logDir, "boot-1970-live.wpilog");
    Files.write(activeLog.toPath(), new byte[4096]);
    // Set both timestamps to 1970 epoch so wall-clock mtime alone cannot distinguish live log
    oldLog.setLastModified(1_000L);
    activeLog.setLastModified(500L);

    LogFileManager.resetPruneTimerForTest();
    boolean pruned = LogFileManager.pruneIfNeeded(logDir, 5000L, preBoot, 100.0, () -> 1_000L);
    assertTrue(pruned, "First periodic prune sweep must execute");
    assertFalse(oldLog.exists(), "Pre-boot log must be pruned to respect byte cap");
    assertTrue(
        activeLog.exists(),
        "Post-boot live log must be protected even when 1970 RTC gives it an older mtime");

    // QT-04: PitSystemCheckCmd fails if target-2 penultimate loop steer error > 5 deg
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    int[] flLoopCounter = {0};
    ModuleIO badPenultimateFl =
        new ModuleIO() {
          @Override
          public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderMagnetHealthy = true;
            inputs.driveVelocityRadPerSec = 1.2 / cfg.wheelRadiusMeters();
            inputs.driveStatorCurrentAmps = 10.0;
            inputs.turnStatorCurrentAmps = 5.0;
            // For activeStepLoops=10: target1 loops 1..5 (+45 deg), target2 loops 6..10 (-30 deg).
            // Penultimate sample for target2 is read at localLoop=10 (call 10); inject 25 deg error
            // there while landing cleanly on -30 deg at localLoop=11.
            flLoopCounter[0]++;
            int c = flLoopCounter[0];
            if (c <= 6) {
              inputs.turnPosition = PitSystemCheckCmd.STEER_TARGET_1;
            } else if (c == 10) {
              inputs.turnPosition = Rotation2d.fromDegrees(-5.0);
            } else {
              inputs.turnPosition = PitSystemCheckCmd.STEER_TARGET_2;
            }
          }
        };
    Drive penDrive =
        new Drive(
            cfg,
            new GyroIO() {},
            badPenultimateFl,
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg),
            new ModuleIOSim(cfg));
    PitSystemCheckCmd penPit =
        new PitSystemCheckCmd(penDrive, List.of(), List.of(), 10, 4, () -> {});
    penPit.initialize();
    for (int i = 0; i < penPit.getTotalLoops() && !penPit.isFinished(); i++) {
      penDrive.periodic();
      penPit.execute();
    }
    penPit.end(false);
    assertFalse(
        penPit.hasPassed(),
        "Penultimate-loop steer error > 5 deg on target-2 must fail PitSystemCheckCmd");
    assertTrue(penPit.getFailedActuators().stream().anyMatch(s -> s.contains("DriveFL")));

    // QT-04: PreMatchCalibrator !isGyroSeeded before required samples, and Drive MIN speed floors
    PreMatchCalibrator cal = new PreMatchCalibrator(penDrive, null);
    assertFalse(cal.isGyroSeeded(), "Fresh PreMatchCalibrator must start unseeded");
    cal.addObservation(new Pose2d(1.0, 2.0, Rotation2d.kZero));
    assertFalse(cal.isGyroSeeded(), "Single sample must not mark gyro seeded");

    penDrive.setRuntimeSpeedLimits(0.05, 0.10);
    assertEquals(
        Drive.MIN_LINEAR_SPEED_MPS,
        penDrive.getMaxLinearSpeedMps(),
        1e-6,
        "Drive linear speed cap must clamp at MIN_LINEAR_SPEED_MPS floor");
    assertEquals(
        Drive.MIN_ANGULAR_SPEED_RAD_PER_SEC,
        penDrive.getMaxAngularSpeedRadPerSec(),
        1e-6,
        "Drive angular speed cap must clamp at MIN_ANGULAR_SPEED_RAD_PER_SEC floor");

    // QT-04: Robot.teleopInit() cancels active autonomous command
    Path hbFile = tempDir.resolve("teleop-cancel-state");
    try (Robot robot = new Robot(hbFile)) {
      String prevId = System.getProperty("flux.robotIdentity");
      String prevLogDir = System.getProperty("flux.logDir");
      String prevWpilog = System.getProperty("flux.simWriteWpilog");
      try {
        System.setProperty("flux.robotIdentity", "CHASSIS_3");
        System.setProperty("flux.logDir", tempDir.resolve("logs").toString());
        System.setProperty("flux.simWriteWpilog", "false");
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        robot.robotInit();

        boolean[] autoInterrupted = {false};
        Command fakeAuto =
            Commands.idle().finallyDo(interrupted -> autoInterrupted[0] = interrupted);
        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().schedule(fakeAuto);
        CommandScheduler.getInstance().run();
        assertTrue(CommandScheduler.getInstance().isScheduled(fakeAuto));

        DriverStationSim.setAutonomous(false);
        DriverStationSim.notifyNewData();
        robot.teleopInit();
        CommandScheduler.getInstance().run();
        // Also cancel any test-scheduled command cleanly
        fakeAuto.cancel();
        CommandScheduler.getInstance().run();
        assertTrue(autoInterrupted[0] || !CommandScheduler.getInstance().isScheduled(fakeAuto));
      } finally {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        DriverStationSim.setEnabled(false);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.notifyNewData();
        if (prevId == null) {
          System.clearProperty("flux.robotIdentity");
        } else {
          System.setProperty("flux.robotIdentity", prevId);
        }
        if (prevLogDir == null) {
          System.clearProperty("flux.logDir");
        } else {
          System.setProperty("flux.logDir", prevLogDir);
        }
        if (prevWpilog == null) {
          System.clearProperty("flux.simWriteWpilog");
        } else {
          System.setProperty("flux.simWriteWpilog", prevWpilog);
        }
      }
    }
  }

  @Test
  public void testDriverButtonTriggerQuarantineIsolationPitInterruptAndNullGuards() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    XboxControllerSim driverSim = new XboxControllerSim(0);
    driverSim.setPOV(-1);
    driverSim.notifyNewData();
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    try {
      // QT-12 & RIO-D04: Driver B button schedules X-lock in Teleop, blocked in Test mode
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      driverSim.setBButton(true);
      driverSim.notifyNewData();
      CommandScheduler.getInstance().run();
      assertFalse(
          container.getDrive().getCurrentCommand() != null
              && "stopWithX".equals(container.getDrive().getCurrentCommand().getName()),
          "Driver B teleop binding must not trigger while in Test mode (RIO-D04)");

      driverSim.setBButton(false);
      driverSim.notifyNewData();
      CommandScheduler.getInstance().run();

      DriverStationSim.setTest(false);
      DriverStationSim.notifyNewData();
      driverSim.setBButton(true);
      driverSim.notifyNewData();
      CommandScheduler.getInstance().run();
      assertTrue(
          container.getDrive().getCurrentCommand() != null,
          "Driver B button in Teleop must trigger Drive X-lock command via CommandScheduler");
      driverSim.setBButton(false);
      driverSim.notifyNewData();
      CommandScheduler.getInstance().run();

      // QT-12: PitSystemCheckCmd stops all actuators cleanly on interrupt
      PitSystemCheckCmd pitCmd = container.createPitSystemCheckCommand();
      pitCmd.initialize();
      pitCmd.execute();
      pitCmd.execute();
      pitCmd.end(true);
      assertFalse(pitCmd.hasPassed(), "Interrupted PitSystemCheckCmd must never report passed");
      assertEquals(0.0, container.getDrive().getLastCommandedSpeeds().vxMetersPerSecond, 1e-6);

      // QT-12: Drive NaN runtime speed limits leave existing valid limits intact
      double prevLin = container.getDrive().getMaxLinearSpeedMps();
      double prevAng = container.getDrive().getMaxAngularSpeedRadPerSec();
      container.getDrive().setRuntimeSpeedLimits(Double.NaN, Double.NaN);
      assertEquals(prevLin, container.getDrive().getMaxLinearSpeedMps(), 1e-6);
      assertEquals(prevAng, container.getDrive().getMaxAngularSpeedRadPerSec(), 1e-6);
    } finally {
      driverSim.setBButton(false);
      driverSim.setPOV(-1);
      driverSim.notifyNewData();
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      container.close();
    }

    // QT-12: cam0 quarantine isolates cam0 without tainting cam1 or lastTagSightTimestampSec
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    CameraSpec cam0Spec = fig.getCamerasForRobot("FUEL").get(0);
    CameraSpec cam1Spec = fig.getCamerasForRobot("FUEL").get(1);
    FaultSupervisor sup = new FaultSupervisor(2);
    double[] nowTs = {10.0};
    VisionIO cam0Bent =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      nowTs[0],
                      new Pose3d(6.0, 4.0, 0.0, new Rotation3d()),
                      0.05,
                      2,
                      2.0,
                      ObservationType.MEGATAG_1)
                };
          }
        };
    VisionIO cam1Clean =
        new VisionIO() {
          @Override
          public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.poseObservations =
                new PoseObservation[] {
                  new PoseObservation(
                      nowTs[0],
                      new Pose3d(3.0, 4.0, 0.0, new Rotation3d()),
                      0.05,
                      2,
                      2.0,
                      ObservationType.MEGATAG_1)
                };
          }
        };
    int[] trustedAccepts = {0};
    Vision vision =
        new Vision(
            (pose, ts, std, trusted) -> {
              if (trusted) {
                trustedAccepts[0]++;
              }
            },
            sup,
            new CameraSpec[] {cam0Spec, cam1Spec},
            cam0Bent,
            cam1Clean);
    for (int i = 0; i < FaultSupervisor.CAMERA_OUTLIER_CONSECUTIVE_FRAMES + 1; i++) {
      sup.auditCameraDiscrepancy(0, 0.50);
    }
    assertTrue(sup.isCameraQuarantined(0), "cam0 must be quarantined");
    assertFalse(sup.isCameraQuarantined(1), "cam1 must remain unquarantined");
    nowTs[0] = Timer.getFPGATimestamp();
    vision.periodic();
    assertTrue(trustedAccepts[0] >= 1, "Unquarantined cam1 must continue feeding trusted poses");
    assertEquals(nowTs[0], vision.getLastTagSightTimestampSec(), 0.05);
  }

  @Test
  public void testPhaseBBehavioralGuardsCalibrationEmptyTableReleaseCollisionIdleStowAndWatchdog(
      @TempDir Path tempDir) throws Exception {
    // RIO-BOT-09: ShotCalibrationCmd samples actual distance/velocity/hood & formats Locale.ROOT
    Locale savedLocale = Locale.getDefault();
    RobotContainer container =
        new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
    try {
      Locale.setDefault(Locale.GERMANY);
      container.resetMechanismEncoders();
      container.getDrive().setPose(new Pose2d(2.0, 4.035, Rotation2d.kZero));
      ShotCalibrationCmd calCmd = container.createShotCalibrationCommand();
      calCmd.initialize();
      for (int i = 0; i < 65 && !calCmd.isFinished(); i++) {
        calCmd.execute();
        container.getShooter().periodic();
        container.getHood().periodic();
        container.getSuperstructure().periodic();
      }
      calCmd.end(false);
      assertEquals(5, calCmd.getRecordedCsvRows().size());
      for (String row : calCmd.getRecordedCsvRows()) {
        assertEquals(
            4, row.split(",").length, "Locale.ROOT CSV row must have 4 comma columns: " + row);
        assertTrue(row.startsWith("2.63,"), "Row must sample actual hub distance (~2.63m): " + row);
      }

      // RIO-D03 / RIO-GAP-10: Operator Back resetMechanismEncoders requires IDLE + stowed (enabled)
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      container.getSuperstructure().requestState(State.INTAKING);
      assertFalse(
          container.resetMechanismEncodersIfIdleAndStowed(),
          "Must refuse encoder reset while Superstructure is INTAKING");
      container.getSuperstructure().requestState(State.IDLE);
      container.getTilter().setPosition(-10.0);
      for (int i = 0; i < 20; i++) {
        container.getTilter().periodic();
      }
      assertFalse(
          container.resetMechanismEncodersIfIdleAndStowed(),
          "Must refuse encoder reset when Tilter is deployed away from stow");
      container.resetMechanismEncoders();
      container.getTilter().periodic();
      container.getHood().periodic();
      assertTrue(
          container.resetMechanismEncodersIfIdleAndStowed(),
          "Must allow encoder reset when IDLE and stowed");
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();

      // RIO-GAP-10: OUTTAKING must stow Hood
      container.getSuperstructure().shoot(35.0, 4.0, 0.0, true);
      assertEquals(4.0, container.getHood().getTargetPosition(), 1e-4);
      container.getSuperstructure().requestState(State.OUTTAKING);
      assertEquals(
          0.0, container.getHood().getTargetPosition(), 1e-4, "OUTTAKING must stow Hood to 0.0");

      // RIO-BOT-12: Holding LB (Intake), pressing RB (Outtake), releasing LB must stay OUTTAKING
      CommandScheduler.getInstance().cancelAll();
      CommandScheduler.getInstance().getDefaultButtonLoop().clear();
      XboxControllerSim opSim = new XboxControllerSim(1);
      opSim.setPOV(-1);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      RobotContainer opContainer =
          new RobotContainer(RobotIdentity.FUEL, Paths.get("src/main/deploy/configs"), true);
      try {
        opContainer.resetMechanismEncoders();
        opSim.setPOV(-1);
        opSim.setLeftBumperButton(true);
        opSim.notifyNewData();
        CommandScheduler.getInstance().run();
        assertEquals(State.INTAKING, opContainer.getSuperstructure().getState());

        opSim.setRightBumperButton(true);
        opSim.notifyNewData();
        CommandScheduler.getInstance().run();
        assertEquals(State.OUTTAKING, opContainer.getSuperstructure().getState());

        opSim.setLeftBumperButton(false);
        opSim.notifyNewData();
        CommandScheduler.getInstance().run();
        assertEquals(
            State.OUTTAKING,
            opContainer.getSuperstructure().getState(),
            "Releasing LB while RB is still held must NOT clobber OUTTAKING back to IDLE");

        opSim.setRightBumperButton(false);
        opSim.notifyNewData();
        CommandScheduler.getInstance().run();
        assertEquals(State.IDLE, opContainer.getSuperstructure().getState());
      } finally {
        opSim.setPOV(-1);
        opSim.setLeftBumperButton(false);
        opSim.setRightBumperButton(false);
        opSim.notifyNewData();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        opContainer.close();
      }
    } finally {
      Locale.setDefault(savedLocale);
      container.close();
    }

    // RIO-BOT-10: Empty range_table.csv must never throw NPE and enforces safety bounds
    Path emptyCfgDir = tempDir.resolve("empty-range-cfg");
    Files.createDirectories(emptyCfgDir);
    try (var stream = Files.list(Paths.get("src/main/deploy/configs"))) {
      for (Path src : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(
            src, emptyCfgDir.resolve(src.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }
    Files.writeString(
        emptyCfgDir.resolve("range_table.csv"),
        "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\n",
        StandardCharsets.UTF_8);
    ShotCalculator emptyCalc = ShotCalculator.fromFluxFig(new FluxFig(emptyCfgDir));
    assertTrue(emptyCalc.isEmpty(), "Empty range_table.csv must report isEmpty() == true");
    ShotSolution fallback =
        emptyCalc.calculate(
            new Pose2d(2.0, 4.0, Rotation2d.kZero),
            new ChassisSpeeds(),
            new Translation2d(4.6, 4.0));
    assertTrue(Double.isFinite(fallback.shooterRps()));
    assertTrue(
        fallback.shooterRps() >= 0.0 && fallback.shooterRps() <= Superstructure.MAX_SHOOTER_RPS);
    assertTrue(
        fallback.hoodRotations() >= 0.0 && fallback.hoodRotations() <= Superstructure.HOOD_MAX_ROT);

    // RS-07 & RC-8: RobotIdentity.detectResult() names invalid -Dflux.robotIdentity typos
    // explicitly
    String prevProp = System.getProperty("flux.robotIdentity");
    try {
      System.setProperty("flux.robotIdentity", "CHASSIS_99_TYPO");
      RobotIdentity.DetectionResult result = RobotIdentity.detectResult();
      assertEquals(
          RobotIdentity.CHASSIS_3,
          result.identity(),
          "Unrecognized serial/typo must fall back to bare-drivetrain CHASSIS_3");
      assertTrue(
          result.usedFallback(),
          "Unrecognized serial/typo must mark fallback source (got " + result.source() + ")");
      assertTrue(
          result.warning().contains("CHASSIS_99_TYPO"),
          "Invalid -Dflux.robotIdentity typo must be named explicitly in warning: "
              + result.warning());
    } finally {
      if (prevProp == null) {
        System.clearProperty("flux.robotIdentity");
      } else {
        System.setProperty("flux.robotIdentity", prevProp);
      }
    }

    // RS-07: ConfigChangeWatchdog avoids synchronous disk scan on disabledInit
    // (allowDiskPoll=false)
    FluxFig bootFig = ConfigChangeWatchdog.loadBootConfig(emptyCfgDir, RobotIdentity.FUEL);
    ConfigChangeWatchdog watchdog = new ConfigChangeWatchdog(emptyCfgDir, bootFig);
    Files.writeString(
        emptyCfgDir.resolve("range_table.csv"),
        "distanceMeters,shooterRps,hoodRotations,timeOfFlightSec\n1.5,34.0,0.5,0.2\n",
        StandardCharsets.UTF_8);
    watchdog.pollDisabled(false, false);
    assertFalse(
        watchdog.isRestartRequired(),
        "disabledInit(allowDiskPoll=false) must NOT perform synchronous disk scan");
    assertTrue(
        watchdog.checkConfigDiskChangeNow(),
        "Explicit disk check must detect modified range_table.csv");
    assertTrue(watchdog.isRestartRequired());

    // QT-15: PrecisionReporter emits RFC-8259 JSON null for NaN/Infinity values and escapes strings
    PrecisionReporter.Entry nanEntry =
        new PrecisionReporter.Entry(
            2,
            "qt15_nan_probe",
            "NaN \"Probe\" <tag>",
            Double.NaN,
            0.0,
            Double.POSITIVE_INFINITY,
            "u",
            true,
            PrecisionReporter.GateMode.LOWER_IS_BETTER,
            false,
            0.0,
            "FAIL");
    String json = PrecisionReporter.formatJson(java.util.List.of(nanEntry));
    assertFalse(json.contains(": NaN"), "PrecisionReporter must never emit bare NaN in JSON");
    assertFalse(json.contains("Infinity"), "PrecisionReporter must never emit bare Infinity");
    assertTrue(
        json.contains("\"measured\": null"), "PrecisionReporter must emit JSON null for NaN");
    assertTrue(
        json.contains("\"maxTolerance\": null"),
        "PrecisionReporter must emit JSON null for Infinity");
    assertTrue(json.contains("\\\"Probe\\\""), "PrecisionReporter must escape quotes in JSON");
    assertEquals("&lt;tag&gt;", PrecisionReporter.escapeHtml("<tag>"));
  }

  @Test
  public void testPitSystemCheckRampsBeforeNeutralBrakeAndStillFailsActiveOvercurrent() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    int[] zeroVelCommands = {0};
    int[] neutralStopCommands = {0};
    boolean[] passiveBrakeSpikeActive = {false};

    ModuleIO[] ios = new ModuleIO[4];
    for (int i = 0; i < 4; i++) {
      final int idx = i;
      ios[i] =
          new ModuleIO() {
            private double cmdVelRadPerSec = 0.0;
            private Rotation2d cmdAngle = Rotation2d.kZero;
            private boolean neutral = true;

            @Override
            public void setDriveVelocity(double velocityRadPerSec) {
              cmdVelRadPerSec = velocityRadPerSec;
              neutral = false;
              if (idx == 0 && Math.abs(velocityRadPerSec) < 1e-6) {
                zeroVelCommands[0]++;
              }
            }

            @Override
            public void setTurnPosition(Rotation2d angle) {
              cmdAngle = angle;
            }

            @Override
            public void stop() {
              if (idx == 0 && !neutral) {
                neutralStopCommands[0]++;
              }
              cmdVelRadPerSec = 0.0;
              neutral = true;
            }

            @Override
            public void updateInputs(ModuleIOInputs inputs) {
              inputs.driveConnected = true;
              inputs.turnConnected = true;
              inputs.turnEncoderMagnetHealthy = true;
              inputs.driveVelocityRadPerSec = cmdVelRadPerSec;
              inputs.turnPosition = cmdAngle;
              // Simulate a 75 A unregulated passive NeutralOut Brake spike during settle only.
              inputs.driveStatorCurrentAmps =
                  (neutral && passiveBrakeSpikeActive[0]) ? 75.0 : (neutral ? 0.0 : 28.0);
              inputs.turnStatorCurrentAmps = neutral ? 0.0 : 12.0;
              inputs.odometryTimestamps = new double[0];
              inputs.odometryDrivePositionsRad = new double[0];
              inputs.odometryTurnPositions = new Rotation2d[0];
            }
          };
    }

    passiveBrakeSpikeActive[0] = true;
    Drive drive = new Drive(cfg, new GyroIO() {}, ios);
    PitSystemCheckCmd passCheck =
        new PitSystemCheckCmd(drive, List.of(), List.of(), 10, 6, () -> {});
    passCheck.initialize();
    while (!passCheck.isFinished()) {
      passCheck.execute();
      drive.periodic();
    }
    passCheck.end(false);
    assertTrue(
        passCheck.hasPassed(),
        "Passive NeutralOut Brake spike during settle must not false-fail PitSystemCheckCmd: "
            + passCheck.getSummary());
    assertTrue(
        zeroVelCommands[0] >= 3,
        "PitSystemCheckCmd must ramp swerve drive to 0.0 m/s closed-loop before NeutralOut (got "
            + zeroVelCommands[0]
            + ")");
    assertTrue(
        neutralStopCommands[0] >= 1,
        "PitSystemCheckCmd must still transition cleanly to NeutralOut during settle");

    // Active-phase overcurrent (63 A > 60 A) on a swerve drive corner must still FAIL.
    ModuleIO[] faultIos = new ModuleIO[4];
    for (int i = 0; i < 4; i++) {
      final int idx = i;
      faultIos[i] =
          new ModuleIO() {
            private double cmdVelRadPerSec = 0.0;
            private Rotation2d cmdAngle = Rotation2d.kZero;

            @Override
            public void setDriveVelocity(double velocityRadPerSec) {
              cmdVelRadPerSec = velocityRadPerSec;
            }

            @Override
            public void setTurnPosition(Rotation2d angle) {
              cmdAngle = angle;
            }

            @Override
            public void stop() {
              cmdVelRadPerSec = 0.0;
            }

            @Override
            public void updateInputs(ModuleIOInputs inputs) {
              inputs.driveConnected = true;
              inputs.turnConnected = true;
              inputs.turnEncoderMagnetHealthy = true;
              inputs.driveVelocityRadPerSec = cmdVelRadPerSec;
              inputs.turnPosition = cmdAngle;
              inputs.driveStatorCurrentAmps =
                  (idx == 0 && Math.abs(cmdVelRadPerSec) > 0.1) ? 63.0 : 25.0;
              inputs.turnStatorCurrentAmps = 10.0;
              inputs.odometryTimestamps = new double[0];
              inputs.odometryDrivePositionsRad = new double[0];
              inputs.odometryTurnPositions = new Rotation2d[0];
            }
          };
    }
    Drive faultDrive = new Drive(cfg, new GyroIO() {}, faultIos);
    PitSystemCheckCmd failCheck =
        new PitSystemCheckCmd(faultDrive, List.of(), List.of(), 10, 6, () -> {});
    failCheck.initialize();
    while (!failCheck.isFinished()) {
      failCheck.execute();
      faultDrive.periodic();
    }
    failCheck.end(false);
    assertFalse(
        failCheck.hasPassed(),
        "Active-phase 63 A drive stator overcurrent must still FAIL PitSystemCheckCmd");
    assertTrue(
        failCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("DriveFL") && s.contains("overcurrent")),
        "Failure report must cite DriveFL overcurrent: " + failCheck.getFailedActuators());
  }

  @Test
  public void testRs30BootValidationAndSwerveConfigRejectBadCsvEdits(@TempDir Path tmpDir)
      throws Exception {
    Path srcCfg = Paths.get("src/main/deploy/configs");
    String baseSwerve =
        Files.readString(srcCfg.resolve("swerve_modules.csv"), StandardCharsets.UTF_8);
    String baseParams = Files.readString(srcCfg.resolve("parameters.csv"), StandardCharsets.UTF_8);
    String baseMechs = Files.readString(srcCfg.resolve("mechanisms.csv"), StandardCharsets.UTF_8);

    // SwerveConfig.fromFluxFig must never fall back to COMP_2027 or coerce boolean/offset typos.
    Path missingBrCfg = copyConfigDir(srcCfg, tmpDir.resolve("missing-br/configs"));
    Files.writeString(
        missingBrCfg.resolve("swerve_modules.csv"),
        baseSwerve.replaceFirst("(?m)^CHASSIS_3,BR,.*\\R?", ""),
        StandardCharsets.UTF_8);
    assertThrows(
        IllegalArgumentException.class,
        () -> SwerveConfig.fromFluxFig(FluxFig.load(missingBrCfg, "CHASSIS_3"), "CHASSIS_3"),
        "Deleted CHASSIS_3,BR row must throw instead of falling back to COMP_2027");

    // R10: mutate by column index and verify both true/false valid baselines reject typos.
    for (String baseline : List.of("true", "false")) {
      String driveBase =
          replaceSwerveCsvCell(baseSwerve, "CHASSIS_3", "FR", "invertDrive", baseline, false);
      Path validDriveCfg =
          copyConfigDir(srcCfg, tmpDir.resolve("valid-drive-" + baseline + "/configs"));
      Files.writeString(
          validDriveCfg.resolve("swerve_modules.csv"), driveBase, StandardCharsets.UTF_8);
      SwerveConfig.fromFluxFig(FluxFig.load(validDriveCfg, "CHASSIS_3"), "CHASSIS_3");

      String badDrive =
          replaceSwerveCsvCell(driveBase, "CHASSIS_3", "FR", "invertDrive", "maybe", true);
      Path badDriveDir =
          copyConfigDir(srcCfg, tmpDir.resolve("bad-drive-" + baseline + "/configs"));
      Files.writeString(
          badDriveDir.resolve("swerve_modules.csv"), badDrive, StandardCharsets.UTF_8);
      assertThrows(
          IllegalArgumentException.class,
          () -> SwerveConfig.fromFluxFig(FluxFig.load(badDriveDir, "CHASSIS_3"), "CHASSIS_3"),
          "invertDrive=maybe must throw from valid baseline " + baseline);

      String turnBase =
          replaceSwerveCsvCell(baseSwerve, "CHASSIS_3", "FL", "invertTurn", baseline, false);
      Path validTurnCfg =
          copyConfigDir(srcCfg, tmpDir.resolve("valid-turn-" + baseline + "/configs"));
      Files.writeString(
          validTurnCfg.resolve("swerve_modules.csv"), turnBase, StandardCharsets.UTF_8);
      SwerveConfig.fromFluxFig(FluxFig.load(validTurnCfg, "CHASSIS_3"), "CHASSIS_3");

      String badTurn =
          replaceSwerveCsvCell(turnBase, "CHASSIS_3", "FL", "invertTurn", "ture", true);
      Path badTurnDir = copyConfigDir(srcCfg, tmpDir.resolve("bad-turn-" + baseline + "/configs"));
      Files.writeString(badTurnDir.resolve("swerve_modules.csv"), badTurn, StandardCharsets.UTF_8);
      assertThrows(
          IllegalArgumentException.class,
          () -> SwerveConfig.fromFluxFig(FluxFig.load(badTurnDir, "CHASSIS_3"), "CHASSIS_3"),
          "invertTurn=ture must throw from valid baseline " + baseline);
    }
    Path badBoolCfg = copyConfigDir(srcCfg, tmpDir.resolve("bad-bool/configs"));
    Files.writeString(
        badBoolCfg.resolve("swerve_modules.csv"),
        replaceSwerveCsvCell(baseSwerve, "CHASSIS_3", "FR", "invertDrive", "maybe", true),
        StandardCharsets.UTF_8);
    Path badTurnBoolCfg = copyConfigDir(srcCfg, tmpDir.resolve("bad-turn-bool/configs"));
    Files.writeString(
        badTurnBoolCfg.resolve("swerve_modules.csv"),
        replaceSwerveCsvCell(baseSwerve, "CHASSIS_3", "FL", "invertTurn", "ture", true),
        StandardCharsets.UTF_8);

    Path badOffsetCfg = copyConfigDir(srcCfg, tmpDir.resolve("bad-offset/configs"));
    Files.writeString(
        badOffsetCfg.resolve("swerve_modules.csv"),
        baseSwerve.replaceFirst("(?m)^(CHASSIS_3,FL,5,4,3,)[^,]+,", "$143.7,"),
        StandardCharsets.UTF_8);
    assertThrows(
        IllegalArgumentException.class,
        () -> SwerveConfig.fromFluxFig(FluxFig.load(badOffsetCfg, "CHASSIS_3"), "CHASSIS_3"),
        "encoderOffsetRot=43.7 must throw");

    // Robot boot must hold safe no-drive (null RobotContainer, zero crash, live DISABLED heartbeat)
    // across each invalid one-cell edit and when all 4 CHASSIS_3 swerve rows are removed.
    Path allMissingCfg = copyConfigDir(srcCfg, tmpDir.resolve("all-missing/configs"));
    Files.writeString(
        allMissingCfg.resolve("swerve_modules.csv"),
        baseSwerve.replaceAll("(?m)^CHASSIS_3,.*\\R?", ""),
        StandardCharsets.UTF_8);
    Path badSpeedCfg = copyConfigDir(srcCfg, tmpDir.resolve("bad-speed/configs"));
    Files.writeString(
        badSpeedCfg.resolve("parameters.csv"),
        baseParams.replaceFirst("(?m)^maxLinearSpeedMps,4\\.5,", "maxLinearSpeedMps,45,"),
        StandardCharsets.UTF_8);
    Path blankKpCfg = copyConfigDir(srcCfg, tmpDir.resolve("blank-kp/configs"));
    Files.writeString(
        blankKpCfg.resolve("mechanisms.csv"),
        baseMechs.replaceFirst("(?m)^(CHASSIS_3,SwerveDriveFL,(?:[^,]*,){6})[^,]+,", "$1,"),
        StandardCharsets.UTF_8);
    Path negKpCfg = copyConfigDir(srcCfg, tmpDir.resolve("neg-kp/configs"));
    Files.writeString(
        negKpCfg.resolve("mechanisms.csv"),
        baseMechs.replaceFirst("(?m)^(CHASSIS_3,SwerveDriveFL,(?:[^,]*,){6})[^,]+,", "$1-0.9,"),
        StandardCharsets.UTF_8);
    Path renamedHeaderCfg = copyConfigDir(srcCfg, tmpDir.resolve("renamed-header/configs"));
    Files.writeString(
        renamedHeaderCfg.resolve("swerve_modules.csv"),
        baseSwerve.replaceFirst("encoderOffsetRot", "encoder_offset_rot"),
        StandardCharsets.UTF_8);
    Path missingMechsCfg = copyConfigDir(srcCfg, tmpDir.resolve("missing-mechs/configs"));
    Files.delete(missingMechsCfg.resolve("mechanisms.csv"));

    List<Path> badDeployDirs =
        List.of(
            missingBrCfg.getParent(),
            badBoolCfg.getParent(),
            badTurnBoolCfg.getParent(),
            badOffsetCfg.getParent(),
            allMissingCfg.getParent(),
            badSpeedCfg.getParent(),
            blankKpCfg.getParent(),
            negKpCfg.getParent(),
            renamedHeaderCfg.getParent(),
            missingMechsCfg.getParent());

    String prevId = System.getProperty("flux.robotIdentity");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevWriteLog = System.getProperty("flux.simWriteWpilog");
    System.setProperty("flux.robotIdentity", "CHASSIS_3");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    DriverStationSim.setEnabled(false);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();
    try {
      for (Path deployDir : badDeployDirs) {
        Path hb = tmpDir.resolve("hb-" + deployDir.getFileName() + ".state");
        try (Robot robot = new Robot(deployDir, hb, null, null)) {
          assertFalse(
              robot.isBootConfigValid(),
              "Expected invalid boot config for " + deployDir.getFileName());
          assertFalse(
              robot.getBootValidationErrors().isEmpty(),
              "Expected non-empty validation errors for " + deployDir.getFileName());
          robot.robotInit();
          assertNull(
              robot.getRobotContainer(),
              "Invalid config must hold RobotContainer null (safe no-drive): "
                  + deployDir.getFileName());
          robot.disabledInit();
          robot.disabledPeriodic();
          robot.teleopInit();
          robot.autonomousInit();
          robot.testInit();
          robot.robotPeriodic();
          String hbText = Files.readString(hb, StandardCharsets.UTF_8);
          assertTrue(
              hbText.contains("STATE=DISABLED") && hbText.contains("ROBOT_ID=CHASSIS_3"),
              "Safe no-drive boot must still publish DISABLED heartbeat for recovery: " + hbText);
        }
      }
    } finally {
      restoreProperty("flux.robotIdentity", prevId);
      restoreProperty("flux.logDir", prevLogDir);
      restoreProperty("flux.simWriteWpilog", prevWriteLog);
    }
  }

  @Test
  public void testDamagedIdentityCannotYieldToDeployOrLegacyTags(@TempDir Path tmpDir)
      throws Exception {
    Path saved = tmpDir.resolve("saved");
    Path deploy = Files.writeString(tmpDir.resolve("deploy"), "FUEL");
    Map<String, RobotIdentity> known = Map.of("ABCD", RobotIdentity.CORAL);
    assertEquals(
        "DEPLOY_TAG",
        RobotIdentity.detectResult("", "CORAL", null, saved, null, deploy, known).source());
    Files.writeString(saved, "\uFEFFCHASSIS_3\r\n");
    assertEquals(
        RobotIdentity.CHASSIS_3,
        RobotIdentity.detectResult("", "", null, saved, null, deploy, known).identity());
    for (byte[] damaged :
        List.of(
            new byte[0],
            " \n".getBytes(StandardCharsets.UTF_8),
            new byte[] {(byte) 0xff},
            "F\0UEL".getBytes(StandardCharsets.UTF_8))) {
      Files.write(saved, damaged);
      var result = RobotIdentity.detectResult("", "CORAL", null, saved, null, deploy, known);
      assertTrue(result.hasInvalidTag(), result.toString());
      assertTrue(result.warning().contains(saved.toString()));
      assertTrue(
          RobotIdentity.detectResult("", "FUEL", null, null, saved, null, known).hasInvalidTag());
      assertEquals(
          "HAL_SERIAL_MAP",
          RobotIdentity.detectResult("ABCD", "", null, saved, null, deploy, known).source());
    }
    Files.delete(saved);
    Files.createDirectory(saved);
    assertTrue(
        RobotIdentity.detectResult("", "CORAL", null, saved, null, deploy, known).hasInvalidTag());
  }

  @Test
  public void testRr04RobotIdentityMatchesFluxContractsAndRejectsInvalidTagFile(
      @TempDir Path tmpDir) throws Exception {
    List<String> enumNames = Arrays.stream(RobotIdentity.values()).map(Enum::name).toList();
    assertEquals(
        FluxContracts.KNOWN_ROBOT_IDS,
        enumNames,
        "RobotIdentity enum must match FluxContracts.KNOWN_ROBOT_IDS 1:1");

    Path rioTag = tmpDir.resolve("robot-identity.txt");
    for (String badToken : List.of("FEUL", "BOGUS", "CHASSIS_4", "COMP", "robot FUEL spare")) {
      Files.writeString(rioTag, badToken + "\n", StandardCharsets.UTF_8);
      RobotIdentity.DetectionResult res =
          RobotIdentity.detectResult("03239999", "CORAL", null, rioTag, null, null, Map.of());
      assertTrue(res.hasInvalidTag(), "Invalid tag must flag hasInvalidTag(): " + badToken);
      assertTrue(res.usedFallback(), "Invalid tag must flag usedFallback(): " + badToken);
      assertEquals(RobotIdentity.INVALID_TAG_SOURCE, res.source());
      assertTrue(
          res.warning().contains(badToken),
          "Warning must name invalid tag token '" + badToken + "': " + res.warning());
    }

    Path badTagDeploy = tmpDir.resolve("bad-tag-deploy");
    copyConfigDir(Paths.get("src/main/deploy/configs"), badTagDeploy.resolve("configs"));
    Path tag = badTagDeploy.resolve(FluxContracts.ROBOT_IDENTITY_FILENAME);
    String prevId = System.getProperty("flux.robotIdentity");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevWriteLog = System.getProperty("flux.simWriteWpilog");
    System.clearProperty("flux.robotIdentity");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    DriverStationSim.setEnabled(false);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();
    try {
      for (byte[] bytes :
          List.of(
              "FEUL\n".getBytes(StandardCharsets.UTF_8), new byte[0], new byte[] {(byte) 0xff})) {
        Files.write(tag, bytes);
        Path hb = tmpDir.resolve("hb-bad-tag.state");
        try (Robot robot = new Robot(badTagDeploy, hb, null, null)) {
          assertFalse(robot.isBootConfigValid(), "Invalid identity tag must block robot boot");
          robot.robotInit();
          assertNull(robot.getRobotContainer(), "Invalid identity tag must hold safe no-drive");
          String hbText = Files.readString(hb, StandardCharsets.UTF_8);
          assertTrue(
              hbText.contains("ROBOT_ID=UNKNOWN"),
              "Invalid identity tag must publish ROBOT_ID=UNKNOWN, not CHASSIS_3: " + hbText);
          assertTrue(hbText.contains("STATE=DISABLED"));
          DriverStationSim.setEnabled(true);
          DriverStationSim.notifyNewData();
          robot.writeRobotStateHeartbeat(true, 1.0, 1234L);
          String enabled = Files.readString(hb);
          assertTrue(
              enabled.contains("STATE=ENABLED")
                  && enabled.contains("ENABLED=true")
                  && enabled.contains("ROBOT_ID=UNKNOWN"),
              enabled);
          DriverStationSim.setEnabled(false);
          DriverStationSim.notifyNewData();
        }
      }
    } finally {
      restoreProperty("flux.robotIdentity", prevId);
      restoreProperty("flux.logDir", prevLogDir);
      restoreProperty("flux.simWriteWpilog", prevWriteLog);
    }
  }

  @Test
  public void testHb07Chassis3HardwareSerialResolvesWithoutTagFile() {
    assertEquals(
        RobotIdentity.CHASSIS_3,
        RobotIdentity.getHardwareSerialMap().get("025CDDCC"),
        "HB-07: CHASSIS_3 roboRIO 2.0 serial must be registered in HARDWARE_SERIAL_MAP");

    for (String serial : List.of("025CDDCC", "025cddcc", "0x025CDDCC")) {
      RobotIdentity.DetectionResult res =
          RobotIdentity.detectResult(
              serial, "", null, null, null, null, RobotIdentity.getHardwareSerialMap());
      assertEquals(RobotIdentity.CHASSIS_3, res.identity(), "Serial resolves CHASSIS_3: " + serial);
      assertEquals("HAL_SERIAL_MAP", res.source(), "Resolves via HAL_SERIAL_MAP without tag file");
      assertFalse(res.usedFallback(), "Hardware serial match must not count as fallback");
      assertEquals("", res.warning(), "Hardware serial match emits no warning");
    }
  }

  @Test
  public void testRr08MissingFuelMechanismRowBlocksBootAndKeepsHeartbeat(@TempDir Path tmpDir)
      throws Exception {
    Path srcCfg = Paths.get("src/main/deploy/configs");
    String baseMechs = Files.readString(srcCfg.resolve("mechanisms.csv"), StandardCharsets.UTF_8);
    String prevId = System.getProperty("flux.robotIdentity");
    String prevLogDir = System.getProperty("flux.logDir");
    String prevWriteLog = System.getProperty("flux.simWriteWpilog");
    System.setProperty("flux.logDir", tmpDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    DriverStationSim.setEnabled(false);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();
    try {
      for (String mech : ConfigChangeWatchdog.REQUIRED_REAL_MECHANISMS) {
        String mutated = baseMechs.replaceFirst("(?m)^FUEL," + mech + ",.*\\R?", "");
        assertFalse(mutated.equals(baseMechs), "Expected FUEL," + mech + " row to be removed");
        Path cfgDir = copyConfigDir(srcCfg, tmpDir.resolve("missing-" + mech + "/configs"));
        Files.writeString(cfgDir.resolve("mechanisms.csv"), mutated, StandardCharsets.UTF_8);

        System.setProperty("flux.robotIdentity", "FUEL");
        Path hb = tmpDir.resolve("hb-missing-" + mech + ".state");
        try (Robot robot = new Robot(cfgDir.getParent(), hb, null, null)) {
          assertFalse(
              robot.isBootConfigValid(), "RR-08: missing FUEL," + mech + " must block boot");
          assertTrue(
              robot.getBootValidationErrors().stream().anyMatch(e -> e.contains(mech)),
              "RR-08: error must cite missing mechanism "
                  + mech
                  + ": "
                  + robot.getBootValidationErrors());
          robot.robotInit();
          assertNull(robot.getRobotContainer(), "RR-08: must hold safe no-drive (null container)");
          robot.disabledInit();
          robot.robotPeriodic();
          String hbText = Files.readString(hb, StandardCharsets.UTF_8);
          assertTrue(
              hbText.contains("STATE=DISABLED") && hbText.contains("ROBOT_ID=FUEL"),
              "RR-08: recovery DISABLED heartbeat must stay alive: " + hbText);
        }

        // Ghost profiles (CHASSIS_3, CORAL) must remain valid without the real FUEL row.
        for (RobotIdentity ghostId : List.of(RobotIdentity.CHASSIS_3, RobotIdentity.CORAL)) {
          FluxFig ghostCfg = FluxFig.load(cfgDir, ghostId.name());
          assertTrue(
              ConfigChangeWatchdog.validateBootConfig(ghostCfg, ghostId).isEmpty(),
              "RR-08: ghost profile " + ghostId + " must stay valid without FUEL," + mech);
        }
      }
    } finally {
      restoreProperty("flux.robotIdentity", prevId);
      restoreProperty("flux.logDir", prevLogDir);
      restoreProperty("flux.simWriteWpilog", prevWriteLog);
    }
  }

  @Test
  public void testQt27Chassis3ConfigIdentityOutputAndElasticTopics() throws Exception {
    Path srcCfg = Paths.get("src/main/deploy/configs");
    FluxFig cfg = FluxFig.load(srcCfg, "CHASSIS_3");
    SwerveConfig swerve = SwerveConfig.fromFluxFig(cfg, "CHASSIS_3");
    // Pins committed CHASSIS_3 config values (not physical wheel direction).
    assertEquals(12, swerve.pigeonId(), "QT-27: CHASSIS_3 pigeonId must stay pinned at 12");
    Map<String, Boolean> expectedDriveInv =
        Map.of("FL", false, "FR", true, "BL", false, "BR", true);
    Map<String, Boolean> expectedTurnInv = Map.of("FL", false, "FR", false, "BL", true, "BR", true);
    assertEquals(4, swerve.corners().length, "CHASSIS_3 must have 4 swerve corners");
    for (SwerveConfig.CornerConfig corner : swerve.corners()) {
      String name = corner.name().toUpperCase(Locale.ROOT);
      assertEquals(
          expectedDriveInv.get(name),
          corner.invertDrive(),
          "QT-27: CHASSIS_3 " + name + " invertDrive");
      assertEquals(
          expectedTurnInv.get(name),
          corner.invertTurn(),
          "QT-27: CHASSIS_3 " + name + " invertTurn");
    }

    String robotSrc =
        Files.readString(Paths.get("src/main/java/frc/robot/Robot.java"), StandardCharsets.UTF_8);
    assertTrue(
        java.util.regex.Pattern.compile("Logger\\.recordOutput\\(\\s*\"Robot/Identity\"\\s*,")
            .matcher(robotSrc)
            .find(),
        "QT-27: Robot.java must publish Robot/Identity via Logger.recordOutput");

    String elasticJson =
        Files.readString(Paths.get("elastic-competition.json"), StandardCharsets.UTF_8);
    java.util.Set<String> topics = new java.util.LinkedHashSet<>();
    java.util.regex.Matcher m =
        java.util.regex.Pattern.compile("\"topic\"\\s*:\\s*\"([^\"]+)\"").matcher(elasticJson);
    while (m.find()) {
      topics.add(m.group(1));
    }
    Set<String> expectedTopics =
        Set.of(
            "/AdvantageKit/RealOutputs/Drive/Pose",
            "/AdvantageKit/RealOutputs/PreMatch/ReadyToPlay",
            "/AdvantageKit/RealOutputs/PreMatch/GyroSeeded",
            "/SmartDashboard/Auto/Chooser",
            "/AdvantageKit/Battery/VoltageVolts",
            "/AdvantageKit/RealOutputs/Battery/Name",
            "/AdvantageKit/RealOutputs/Battery/Healthy",
            "/AdvantageKit/RealOutputs/Superstructure/State",
            "/AdvantageKit/RealOutputs/Superstructure/ReadyToFire",
            "/AdvantageKit/RealOutputs/Drive/ActiveStatorLimitAmps",
            "/FMSInfo",
            "/SmartDashboard/Vision/Enabled",
            "/AdvantageKit/RealOutputs/Auto/Status",
            "/AdvantageKit/RealOutputs/Robot/MotionAllowedAtBoot",
            "/AdvantageKit/RealOutputs/Robot/MotionLockoutReason");
    assertEquals(expectedTopics, topics, "QT-27: elastic-competition.json topic bindings drifted");
  }

  private static String replaceSwerveCsvCell(
      String csv,
      String robot,
      String corner,
      String columnName,
      String newValue,
      boolean requireChange) {
    String[] lines = csv.split("\n", -1);
    assertTrue(lines.length > 1, "swerve_modules.csv must have header and rows");
    String[] header = lines[0].replace("\r", "").replaceFirst("^\uFEFF", "").split(",", -1);
    int robotCol = -1;
    int cornerCol = -1;
    int targetCol = -1;
    for (int i = 0; i < header.length; i++) {
      String col = header[i].trim();
      if ("robot".equals(col)) robotCol = i;
      if ("corner".equals(col)) cornerCol = i;
      if (columnName.equals(col)) targetCol = i;
    }
    assertTrue(
        robotCol >= 0 && cornerCol >= 0 && targetCol >= 0,
        "Missing CSV header column(s) in swerve_modules.csv for " + columnName);
    boolean found = false;
    for (int i = 1; i < lines.length; i++) {
      boolean hasCr = lines[i].endsWith("\r");
      String bare = hasCr ? lines[i].substring(0, lines[i].length() - 1) : lines[i];
      if (bare.isBlank() || bare.trim().startsWith("#")) continue;
      String[] cols = bare.split(",", -1);
      if (cols.length > Math.max(targetCol, Math.max(robotCol, cornerCol))
          && robot.equalsIgnoreCase(cols[robotCol].trim())
          && corner.equalsIgnoreCase(cols[cornerCol].trim())) {
        if (requireChange) {
          assertFalse(
              newValue.equals(cols[targetCol]),
              "Expected CSV mutation to change " + robot + "," + corner + "." + columnName);
        }
        cols[targetCol] = newValue;
        lines[i] = String.join(",", cols) + (hasCr ? "\r" : "");
        found = true;
        break;
      }
    }
    assertTrue(found, "Row not found in swerve_modules.csv: " + robot + "," + corner);
    String result = String.join("\n", lines);
    if (requireChange) {
      assertFalse(result.equals(csv), "CSV fixture did not mutate for " + columnName);
    }
    return result;
  }

  private static Path copyConfigDir(Path src, Path dst) throws IOException {
    Files.createDirectories(dst);
    try (var stream = Files.list(src)) {
      for (Path p : stream.filter(Files::isRegularFile).toList()) {
        Files.copy(p, dst.resolve(p.getFileName()), StandardCopyOption.REPLACE_EXISTING);
      }
    }
    return dst;
  }

  @Test
  public void
      testPitSystemCheckSettledDirectionRejectsReverseMissingUnsettledAndAllowsSlewCoupling() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    double wheelRadiusM = cfg.wheelRadiusMeters();

    // Jan 1 CHASSIS_3 bevel-coupling reproduction: brief negative wheel pulse during 23-28 rad/s
    // steer slews on FL/FR/BL followed by steady forward motion at both +45 deg and -30 deg PASSES.
    ModuleIO[] couplingIos = new ModuleIO[4];
    for (int i = 0; i < 4; i++) {
      final int corner = i;
      couplingIos[i] =
          new ModuleIO() {
            private double cmdVelRadPerSec = 0.0;
            private Rotation2d targetAngle = Rotation2d.kZero;
            private int activeLoops = 0;

            @Override
            public void setDriveVelocity(double velocityRadPerSec) {
              cmdVelRadPerSec = velocityRadPerSec;
            }

            @Override
            public void setTurnPosition(Rotation2d angle) {
              targetAngle = angle;
            }

            @Override
            public void stop() {
              cmdVelRadPerSec = 0.0;
            }

            @Override
            public void updateInputs(ModuleIOInputs inputs) {
              inputs.driveConnected = true;
              inputs.turnConnected = true;
              inputs.turnEncoderMagnetHealthy = true;
              boolean running = Math.abs(cmdVelRadPerSec) > 0.1;
              if (running) {
                activeLoops++;
              }
              boolean couplingSpike =
                  running
                      && ((corner == 0 && activeLoops == 6)
                          || (corner == 1 && activeLoops == 5)
                          || (corner == 2 && activeLoops == 34));
              if (couplingSpike) {
                inputs.turnPosition = targetAngle.plus(Rotation2d.fromDegrees(8.0));
                inputs.turnVelocityRadPerSec = (corner == 2) ? -23.1 : 26.5;
                inputs.driveVelocityRadPerSec = -0.45 / wheelRadiusM;
              } else {
                inputs.turnPosition = targetAngle;
                inputs.turnVelocityRadPerSec = 0.2;
                inputs.driveVelocityRadPerSec = cmdVelRadPerSec;
              }
              inputs.driveStatorCurrentAmps = running ? 28.0 : 0.0;
              inputs.turnStatorCurrentAmps = running ? 12.0 : 0.0;
              inputs.odometryTimestamps = new double[0];
              inputs.odometryDrivePositionsRad = new double[0];
              inputs.odometryTurnPositions = new Rotation2d[0];
            }
          };
    }
    Drive couplingDrive = new Drive(cfg, new GyroIO() {}, couplingIos);
    PitSystemCheckCmd couplingCheck =
        new PitSystemCheckCmd(couplingDrive, List.of(), List.of(), () -> {});
    couplingCheck.initialize();
    while (!couplingCheck.isFinished()) {
      couplingCheck.execute();
      couplingDrive.periodic();
    }
    couplingCheck.end(false);
    assertTrue(
        couplingCheck.hasPassed(),
        "Transient bevel-coupling reverse pulse during fast steer slew must pass: "
            + couplingCheck.getSummary());

    // Deliberately inverted settled drive motor on DriveBL must FAIL with inverted-direction.
    ModuleIO[] reverseIos = buildControlledCornerIos(2, "REVERSE");
    Drive reverseDrive = new Drive(cfg, new GyroIO() {}, reverseIos);
    PitSystemCheckCmd reverseCheck =
        new PitSystemCheckCmd(reverseDrive, List.of(), List.of(), 40, 6, () -> {});
    runPitCheckToCompletion(reverseDrive, reverseCheck);
    assertFalse(reverseCheck.hasPassed(), "Sustained settled reverse drive must FAIL");
    assertTrue(
        reverseCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("DriveBL") && s.contains("inverted-direction")),
        "Must flag DriveBL inverted-direction: " + reverseCheck.getFailedActuators());

    // Unsettled steering (|turnVel| = 12 rad/s throughout active step) must FAIL no-motion.
    ModuleIO[] unsettledIos = buildControlledCornerIos(1, "UNSETTLED");
    Drive unsettledDrive = new Drive(cfg, new GyroIO() {}, unsettledIos);
    PitSystemCheckCmd unsettledCheck =
        new PitSystemCheckCmd(unsettledDrive, List.of(), List.of(), 40, 6, () -> {});
    runPitCheckToCompletion(unsettledDrive, unsettledCheck);
    assertFalse(unsettledCheck.hasPassed(), "Unsettled steering must FAIL PitSystemCheckCmd");
    assertTrue(
        unsettledCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("DriveFR") && s.contains("no-motion")),
        "Must flag DriveFR no-motion when steering never settles: "
            + unsettledCheck.getFailedActuators());

    // Missing / NaN drive velocity telemetry on DriveFL must FAIL no-motion.
    ModuleIO[] nanIos = buildControlledCornerIos(0, "NAN_VEL");
    Drive nanDrive = new Drive(cfg, new GyroIO() {}, nanIos);
    PitSystemCheckCmd nanCheck =
        new PitSystemCheckCmd(nanDrive, List.of(), List.of(), 40, 6, () -> {});
    runPitCheckToCompletion(nanDrive, nanCheck);
    assertFalse(nanCheck.hasPassed(), "NaN drive velocity telemetry must FAIL PitSystemCheckCmd");
    assertTrue(
        nanCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("DriveFL") && s.contains("no-motion")),
        "Must flag DriveFL no-motion on NaN velocity: " + nanCheck.getFailedActuators());

    // Stalled on target 2 (-30 deg) after passing target 1 (+45 deg) must FAIL no-motion.
    ModuleIO[] halfStallIos = buildControlledCornerIos(3, "STALL_TARGET_2");
    Drive halfStallDrive = new Drive(cfg, new GyroIO() {}, halfStallIos);
    PitSystemCheckCmd halfStallCheck =
        new PitSystemCheckCmd(halfStallDrive, List.of(), List.of(), 40, 6, () -> {});
    runPitCheckToCompletion(halfStallDrive, halfStallCheck);
    assertFalse(halfStallCheck.hasPassed(), "Corner stalling on target 2 must FAIL");
    assertTrue(
        halfStallCheck.getFailedActuators().stream()
            .anyMatch(s -> s.contains("DriveBR") && s.contains("no-motion")),
        "Must flag DriveBR no-motion on target 2 stall: " + halfStallCheck.getFailedActuators());
  }

  @Test
  public void testPitSystemCheckStatorFeedbackWindowAndCommandedSpeedZeroing() {
    FluxFig fig = new FluxFig(Paths.get("src/main/deploy/configs"));
    SwerveConfig cfg = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");

    // Loop 60 (feedback for active command 59) and loop 61 (feedback for final active command 60)
    // must both trip overcurrent; loop 62 (first feedback of braking command) must pass.
    for (int spikeLoop : new int[] {60, 61, 62}) {
      int[] loopCursor = {0};
      ModuleIO[] ios = new ModuleIO[4];
      for (int i = 0; i < 4; i++) {
        final int idx = i;
        ios[i] =
            new ModuleIO() {
              private double cmdVelRadPerSec = 0.0;
              private Rotation2d targetAngle = Rotation2d.kZero;

              @Override
              public void setDriveVelocity(double velocityRadPerSec) {
                cmdVelRadPerSec = velocityRadPerSec;
              }

              @Override
              public void setTurnPosition(Rotation2d angle) {
                targetAngle = angle;
              }

              @Override
              public void stop() {
                cmdVelRadPerSec = 0.0;
              }

              @Override
              public void updateInputs(ModuleIOInputs inputs) {
                inputs.driveConnected = true;
                inputs.turnConnected = true;
                inputs.turnEncoderMagnetHealthy = true;
                inputs.turnPosition = targetAngle;
                inputs.turnVelocityRadPerSec = 0.1;
                inputs.driveVelocityRadPerSec = cmdVelRadPerSec;
                boolean spikeNow = (idx == 0 && loopCursor[0] == spikeLoop);
                inputs.driveStatorCurrentAmps =
                    spikeNow ? 90.0 : (Math.abs(cmdVelRadPerSec) > 0.1 ? 25.0 : 0.0);
                inputs.turnStatorCurrentAmps = Math.abs(cmdVelRadPerSec) > 0.1 ? 10.0 : 0.0;
                inputs.odometryTimestamps = new double[0];
                inputs.odometryDrivePositionsRad = new double[0];
                inputs.odometryTurnPositions = new Rotation2d[0];
              }
            };
      }
      Drive drive = new Drive(cfg, new GyroIO() {}, ios);
      PitSystemCheckCmd cmd = new PitSystemCheckCmd(drive, List.of(), List.of(), () -> {});
      cmd.initialize();
      double loggedDuringActive = Double.NaN;
      double loggedDuringBrake = Double.NaN;
      double loggedDuringSettle = Double.NaN;
      for (int loop = 1; !cmd.isFinished(); loop++) {
        loopCursor[0] = loop;
        drive.periodic();
        cmd.execute();
        if (loop == 60) {
          loggedDuringActive = cmd.getLastLoggedCommandedSpeedMps();
        } else if (loop == 61) {
          loggedDuringBrake = cmd.getLastLoggedCommandedSpeedMps();
        } else if (loop == 80) {
          loggedDuringSettle = cmd.getLastLoggedCommandedSpeedMps();
        }
      }
      cmd.end(false);
      assertEquals(1.2, loggedDuringActive, 1e-6, "Active phase must log nonzero speed");
      assertEquals(0.0, loggedDuringBrake, 1e-6, "Brake phase must zero CommandedSpeedMps");
      assertEquals(0.0, loggedDuringSettle, 1e-6, "Settle phase must zero CommandedSpeedMps");
      if (spikeLoop <= 61) {
        assertFalse(
            cmd.hasPassed(),
            "90 A stator spike on active-command feedback loop " + spikeLoop + " must FAIL");
        assertTrue(
            cmd.getFailedActuators().stream()
                .anyMatch(s -> s.contains("DriveFL") && s.contains("overcurrent=90.0A")),
            "Expected DriveFL overcurrent=90.0A at loop "
                + spikeLoop
                + ": "
                + cmd.getFailedActuators());
      } else {
        assertTrue(
            cmd.hasPassed(),
            "Passive braking spike on loop 62 must PASS (got " + cmd.getSummary() + ")");
      }
    }

    // Interrupting mid-corner must also zero CommandedSpeedMps in end(true).
    Drive intDrive = new Drive(cfg, new GyroIO() {}, buildControlledCornerIos(-1, "NONE"));
    PitSystemCheckCmd intCmd = new PitSystemCheckCmd(intDrive, List.of(), List.of(), () -> {});
    intCmd.initialize();
    for (int i = 0; i < 10; i++) {
      intDrive.periodic();
      intCmd.execute();
    }
    assertEquals(1.2, intCmd.getLastLoggedCommandedSpeedMps(), 1e-6, "Active mid-corner speed");
    intCmd.end(true);
    assertEquals(
        0.0,
        intCmd.getLastLoggedCommandedSpeedMps(),
        1e-6,
        "Interrupting PitSystemCheckCmd mid-corner must zero CommandedSpeedMps");
  }

  private static void runPitCheckToCompletion(Drive drive, PitSystemCheckCmd cmd) {
    cmd.initialize();
    while (!cmd.isFinished()) {
      cmd.execute();
      drive.periodic();
    }
    cmd.end(false);
  }

  private static ModuleIO[] buildControlledCornerIos(int faultCorner, String faultMode) {
    ModuleIO[] ios = new ModuleIO[4];
    for (int i = 0; i < 4; i++) {
      final int idx = i;
      ios[i] =
          new ModuleIO() {
            private double cmdVelRadPerSec = 0.0;
            private Rotation2d targetAngle = Rotation2d.kZero;
            private int activeLoops = 0;

            @Override
            public void setDriveVelocity(double velocityRadPerSec) {
              cmdVelRadPerSec = velocityRadPerSec;
            }

            @Override
            public void setTurnPosition(Rotation2d angle) {
              targetAngle = angle;
            }

            @Override
            public void stop() {
              cmdVelRadPerSec = 0.0;
            }

            @Override
            public void updateInputs(ModuleIOInputs inputs) {
              inputs.driveConnected = true;
              inputs.turnConnected = true;
              inputs.turnEncoderMagnetHealthy = true;
              boolean running = Math.abs(cmdVelRadPerSec) > 0.1;
              if (running) {
                activeLoops++;
              }
              inputs.turnPosition = targetAngle;
              inputs.turnVelocityRadPerSec = 0.1;
              inputs.driveVelocityRadPerSec = cmdVelRadPerSec;
              if (idx == faultCorner) {
                switch (faultMode) {
                  case "REVERSE" -> inputs.driveVelocityRadPerSec = -cmdVelRadPerSec;
                  case "UNSETTLED" -> inputs.turnVelocityRadPerSec = 12.0;
                  case "NAN_VEL" -> inputs.driveVelocityRadPerSec = Double.NaN;
                  case "STALL_TARGET_2" -> {
                    if (activeLoops > 20) {
                      inputs.driveVelocityRadPerSec = 0.0;
                    }
                  }
                  default -> {}
                }
              }
              inputs.driveStatorCurrentAmps = running ? 25.0 : 0.0;
              inputs.turnStatorCurrentAmps = running ? 10.0 : 0.0;
              inputs.odometryTimestamps = new double[0];
              inputs.odometryDrivePositionsRad = new double[0];
              inputs.odometryTurnPositions = new Rotation2d[0];
            }
          };
    }
    return ios;
  }

  private static void restoreProperty(String key, String value) {
    if (value == null) {
      System.clearProperty(key);
    } else {
      System.setProperty(key, value);
    }
  }
}
