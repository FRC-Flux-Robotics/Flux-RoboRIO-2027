package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.StatusCode;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.drive.Drive;
import frc.lib.drive.GyroIO;
import frc.lib.drive.ModuleIO;
import frc.lib.drive.PhoenixOdometryThread;
import frc.lib.drive.SwerveConfig;
import frc.lib.fluxfig.FluxFig;
import frc.lib.util.PhoenixSignals;
import frc.lib.util.PhoenixUtil;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.RobotIdentity;
import frc.robot.Superstructure;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class MotorSafetyTest {
  private static final Path CONFIG = Path.of("src/main/deploy/configs");

  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize(500, 0));
  }

  @AfterEach
  void cleanup() {
    PhoenixUtil.resetConfigBudgetForTest();
    PhoenixOdometryThread.getInstance().reset();
    PhoenixSignals.reset();
    SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();
  }

  private static class Wheel implements ModuleIO {
    boolean valid = true;
    int requests;
    int stops;

    @Override
    public boolean isConfigurationValid() {
      return valid;
    }

    @Override
    public void setDriveVelocity(double radPerSec) {
      requests++;
    }

    @Override
    public void setTurnPosition(Rotation2d angle) {
      requests++;
    }

    @Override
    public void setDriveOpenLoop(double volts) {
      requests++;
    }

    @Override
    public void setTurnOpenLoop(double volts) {
      requests++;
    }

    @Override
    public void stop() {
      stops++;
    }
  }

  @Test
  void failedCornerInhibitsEveryOutputButRecoveredRetryAllowsDrive() {
    var cfg = SwerveConfig.fromFluxFig(FluxFig.load(CONFIG, "CHASSIS_3"), "CHASSIS_3");
    List<Consumer<Drive>> commands =
        List.of(
            d -> d.runVelocity(new ChassisSpeeds(1, 0, 0)),
            d -> d.runFieldRelative(new ChassisSpeeds(1, 0, 0), true, 0),
            Drive::stopWithX,
            d -> d.runModuleTest(0, new SwerveModuleState(1, Rotation2d.kZero)),
            d -> d.runDriveCharacterization(4),
            d -> d.runSteerCharacterization(4),
            d -> d.runRotationCharacterization(4));
    PhoenixUtil.beginCanInitBudget();
    for (boolean recover : new boolean[] {false, true}) {
      Wheel[] wheels = {new Wheel(), new Wheel(), new Wheel(), new Wheel()};
      int[] attempts = {0};
      wheels[3].valid =
          PhoenixUtil.tryUntilOk(
                  "BR encoder",
                  () ->
                      ++attempts[0] == 2 && recover
                          ? StatusCode.OK
                          : StatusCode.FirmwareVersNotCompatible,
                  2)
              .isOK();
      assertEquals(recover, wheels[3].valid);
      var drive = new Drive(cfg, new GyroIO() {}, wheels);
      assertEquals(!recover, drive.isInhibited());
      for (var command : commands) {
        for (var wheel : wheels) {
          wheel.requests = wheel.stops = 0;
        }
        command.accept(drive);
        if (recover) {
          assertTrue(wheels[0].requests > 0);
        } else {
          for (var wheel : wheels) {
            assertEquals(0, wheel.requests);
            assertTrue(wheel.stops > 0);
          }
          assertEquals(0, drive.getLastCommandedSpeeds().vxMetersPerSecond);
        }
      }
    }
  }

  @Test
  void anotherSubsystemCanInhibitEvenAHealthyDrivetrainUntilRestart() {
    var rc = new RobotContainer(RobotIdentity.CHASSIS_3, CONFIG, true);
    try {
      var drive = rc.getDrive();
      assertFalse(drive.isInhibited());
      drive.runVelocity(new ChassisSpeeds(1, 0, 0));
      assertTrue(drive.getLastCommandedSpeeds().vxMetersPerSecond > 0);
      drive.inhibitOutputs();
      drive.runVelocity(new ChassisSpeeds(1, 0, 0));
      assertEquals(0, drive.getLastCommandedSpeeds().vxMetersPerSecond);
      assertNull(rc.getAutonomousCommand());
    } finally {
      rc.close();
    }
  }

  private static void setMode(boolean test, boolean field) {
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setTest(test);
    DriverStationSim.setFmsAttached(field);
    DriverStationSim.notifyNewData();
  }

  private static void run(int cycles) {
    for (int i = 0; i < cycles; i++) CommandScheduler.getInstance().run();
  }

  @Test
  void pitChooserStopsOnFieldAttachAndStaysStopped() {
    setMode(true, false);
    var rc = new RobotContainer(RobotIdentity.CHASSIS_3, CONFIG, true);
    var nt = NetworkTableInstance.getDefault();
    try (var selected = nt.getStringTopic("/SmartDashboard/Auto/Chooser/selected").publish()) {
      selected.set("SysId Translation Dynamic Fwd");
      nt.flushLocal();
      SmartDashboard.updateValues();
      rc.getAutoChooser().periodic();
      Command cmd = rc.getSelectedPitTestCommand();
      assertNotNull(cmd);
      CommandScheduler.getInstance().schedule(cmd);
      run(12);
      assertTrue(rc.getDrive().getAverageDriveAppliedVolts() > 1.0);
      setMode(true, true);
      run(1);
      assertFalse(cmd.isScheduled());
      setMode(true, false);
      run(30);
      assertEquals(0, rc.getDrive().getAverageDriveAppliedVolts(), 0.05);
      selected.set(RobotContainer.SAFE_DEFAULT_AUTO_NAME);
      nt.flushLocal();
      SmartDashboard.updateValues();
    } finally {
      rc.close();
    }
  }

  @Test
  void pitButtonMustBeReleasedAfterFieldControlTakesOver() {
    var driver = new XboxControllerSim(0);
    driver.setStartButton(false);
    driver.notifyNewData();
    setMode(true, false);
    var rc = new RobotContainer(RobotIdentity.CHASSIS_3, CONFIG, true);
    try {
      driver.setStartButton(true);
      driver.notifyNewData();
      run(10);
      var drive = rc.getDrive();
      var pit = drive.getCurrentCommand();
      assertTrue(drive.getModuleVelocityMps(0) > 0.5);
      setMode(true, true);
      run(1);
      assertFalse(pit.isScheduled());
      setMode(true, false);
      run(20);
      assertFalse(pit.isScheduled(), "held Start is not a fresh request");
      assertEquals(0, drive.getAverageDriveAppliedVolts(), 0.05);
      driver.setStartButton(false);
      driver.notifyNewData();
      run(1);
      driver.setStartButton(true);
      driver.notifyNewData();
      run(10);
      assertTrue(drive.getModuleVelocityMps(0) > 0.5);
      setMode(false, false);
      run(1);
      assertFalse(pit.isScheduled());
    } finally {
      driver.setStartButton(false);
      driver.notifyNewData();
      rc.close();
    }
  }

  @Test
  void operatorCalibrationStopsOnLeavingTest() {
    var operator = new XboxControllerSim(1);
    operator.setYButton(false);
    operator.notifyNewData();
    setMode(true, false);
    var rc = new RobotContainer(RobotIdentity.FUEL, CONFIG, true);
    try {
      operator.setYButton(true);
      operator.notifyNewData();
      run(5);
      assertEquals(Superstructure.State.PREPPING_SHOT, rc.getSuperstructure().getState());
      setMode(false, false);
      run(1);
      assertEquals(Superstructure.State.IDLE, rc.getSuperstructure().getState());
      assertEquals(0, rc.getShooter().getTargetVelocity());
    } finally {
      operator.setYButton(false);
      operator.notifyNewData();
      rc.close();
    }
  }

  @Test
  void realAdapterFailureBlocksAllMotionAutoPitAndReportsAtEveryEnable(@TempDir Path tempDir)
      throws Exception {
    Path deployDir = Files.createDirectories(tempDir.resolve("deploy"));
    Path cfgCopy = Files.createDirectories(deployDir.resolve("configs"));
    try (var stream = Files.list(CONFIG)) {
      for (Path p : stream.toList()) {
        if (Files.isRegularFile(p)) {
          Files.copy(p, cfgCopy.resolve(p.getFileName()));
        }
      }
    }
    String prevId = System.getProperty("flux.robotIdentity");
    String prevLog = System.getProperty("flux.logDir");
    String prevSimLog = System.getProperty("flux.simWriteWpilog");
    System.setProperty("flux.robotIdentity", "CHASSIS_3");
    System.setProperty("flux.logDir", tempDir.resolve("logs").toString());
    System.setProperty("flux.simWriteWpilog", "false");
    var driver = new XboxControllerSim(0);
    try {
      // Healthy control allows motion and sets Do Nothing as default auto.
      List<String> healthyCalls = new ArrayList<>();
      PhoenixUtil.setCallInterceptorForTest((label, call) -> {
        healthyCalls.add(label);
        return StatusCode.OK;
      });
      try (Robot healthy =
          Robot.createForModeTest(deployDir, tempDir.resolve("hb-ok"), Robot.Mode.REAL)) {
        healthy.robotInit();
        assertTrue(healthy.isMotionAllowedAtBoot());
        assertEquals("", healthy.getMotionLockoutReason());
        assertTrue(healthyCalls.contains("Module-BR-OptimizeBus"));
        assertEquals(
            RobotContainer.SAFE_DEFAULT_AUTO_NAME,
            healthy.getRobotContainer().getAutonomousCommand().getName());
        setMode(false, false);
        healthy.teleopInit();
        assertEquals("", healthy.getLastEnableLockoutError());
      }
      PhoenixOdometryThread.getInstance().reset();
      PhoenixSignals.reset();
      SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();

      // Injected update-rate failure locks out drive, auto, and pit commands and skips OptimizeBus.
      List<String> failCalls = new ArrayList<>();
      PhoenixUtil.setCallInterceptorForTest((label, call) -> {
        failCalls.add(label);
        if ("Module-BR-TurnOdom-VelFreq".equals(label)) {
          return StatusCode.RxTimeout;
        }
        return StatusCode.OK;
      });
      try (Robot blocked =
          Robot.createForModeTest(deployDir, tempDir.resolve("hb-fail"), Robot.Mode.REAL)) {
        blocked.robotInit();
        assertFalse(blocked.isMotionAllowedAtBoot());
        assertTrue(
            blocked.getMotionLockoutReason().contains("Module-BR-TurnOdom-VelFreq"),
            blocked.getMotionLockoutReason());
        assertFalse(failCalls.contains("Module-BR-OptimizeBus"));
        var rc = blocked.getRobotContainer();
        assertTrue(rc.getDrive().isInhibited());
        assertNull(rc.getAutonomousCommand());
        assertNull(rc.getSelectedPitTestCommand());
        assertNull(rc.resolveAutonomousCommand(RobotContainer.SAFE_DEFAULT_AUTO_NAME));

        setMode(false, false);
        driver.setLeftY(-1.0);
        driver.notifyNewData();
        blocked.teleopInit();
        assertTrue(blocked.getLastEnableLockoutError().contains("Module-BR-TurnOdom-VelFreq"));
        run(5);
        assertNull(rc.getDrive().getCurrentCommand());
        assertEquals(0.0, rc.getDrive().getLastCommandedSpeeds().vxMetersPerSecond);

        DriverStationSim.setAutonomous(true);
        DriverStationSim.notifyNewData();
        blocked.autonomousInit();
        assertTrue(blocked.getLastEnableLockoutError().contains("Module-BR-TurnOdom-VelFreq"));

        setMode(true, false);
        driver.setStartButton(true);
        driver.notifyNewData();
        blocked.testInit();
        assertTrue(blocked.getLastEnableLockoutError().contains("Module-BR-TurnOdom-VelFreq"));
        run(5);
        assertNull(rc.getDrive().getCurrentCommand());
      }
      PhoenixOdometryThread.getInstance().reset();
      PhoenixSignals.reset();
      SimSchedulerTestHygiene.cleanupAndAssertZeroSubsystems();

      // Invalid boot identity tag keeps container null and reports lockout on every enable attempt.
      System.clearProperty("flux.robotIdentity");
      Files.writeString(deployDir.resolve("robot-identity.txt"), "UNKNOWN_BAD_TAG\n");
      try (Robot badBoot =
          Robot.createForModeTest(deployDir, tempDir.resolve("hb-bad"), Robot.Mode.REAL)) {
        badBoot.robotInit();
        assertFalse(badBoot.isMotionAllowedAtBoot());
        assertNull(badBoot.getRobotContainer());
        assertFalse(badBoot.getMotionLockoutReason().isBlank());
        badBoot.teleopInit();
        assertTrue(badBoot.getLastEnableLockoutError().contains("BOOT VALIDATION FAILED"));
        badBoot.autonomousInit();
        assertTrue(badBoot.getLastEnableLockoutError().contains("BOOT VALIDATION FAILED"));
        badBoot.testInit();
        assertTrue(badBoot.getLastEnableLockoutError().contains("BOOT VALIDATION FAILED"));
      }
    } finally {
      driver.setLeftY(0.0);
      driver.setStartButton(false);
      driver.notifyNewData();
      restoreProp("flux.robotIdentity", prevId);
      restoreProp("flux.logDir", prevLog);
      restoreProp("flux.simWriteWpilog", prevSimLog);
    }
  }

  private static void restoreProp(String key, String value) {
    if (value == null) {
      System.clearProperty(key);
    } else {
      System.setProperty(key, value);
    }
  }
}
