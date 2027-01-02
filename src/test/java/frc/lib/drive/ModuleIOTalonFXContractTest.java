package frc.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.StatusCode;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.mechanism.MechanismIOTalonFX;
import frc.lib.util.PhoenixSignals;
import frc.lib.util.PhoenixUtil;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/** Verifies update-rate gating before bus optimization, fallbacks, and healthy controls. */
class ModuleIOTalonFXContractTest {
  private static final Path CONFIG = Path.of("src/main/deploy/configs");

  @BeforeAll
  static void initHal() {
    assertTrue(HAL.initialize(500, 0));
  }

  @AfterEach
  void reset() {
    PhoenixUtil.resetConfigBudgetForTest();
    PhoenixOdometryThread.getInstance().reset();
    PhoenixSignals.reset();
  }

  @Test
  void healthyModuleAndGyroAndMechanismOptimizeBus() {
    List<String> calls = new ArrayList<>();
    PhoenixUtil.setCallInterceptorForTest((label, call) -> {
      calls.add(label);
      return StatusCode.OK;
    });
    FluxFig fig = FluxFig.load(CONFIG, "CHASSIS_3");
    SwerveConfig swerve = SwerveConfig.fromFluxFig(fig, "CHASSIS_3");
    try (ModuleIOTalonFX mod = new ModuleIOTalonFX(swerve, swerve.corners()[0], false);
        GyroIOPigeon2 gyro = new GyroIOPigeon2(swerve.pigeonId(), swerve.canBus());
        MechanismIOTalonFX mech =
            new MechanismIOTalonFX(
                FluxFig.load(CONFIG, "FUEL").getMechanismSpec("FUEL", "Shooter"))) {
      assertTrue(mod.isConfigurationValid());
      assertEquals("", mod.getConfigurationFailureReason());
      assertTrue(mod.isBusOptimized());
      assertFalse(mod.isUsingFusedCANcoder());
      assertTrue(gyro.isConfigurationValid());
      assertEquals("", gyro.getConfigurationFailureReason());
      assertTrue(gyro.isBusOptimized());
      assertTrue(mech.isConfigurationValid());
      assertFalse(mech.isInhibited());
      assertTrue(mech.isBusOptimized());
      assertEquals(0, PhoenixUtil.getFailedConfigCallCount());
    }
    assertTrue(calls.contains("Module-FL-OptimizeBus"));
    assertTrue(calls.contains("Gyro-Pigeon2-" + swerve.pigeonId() + "-OptimizeBus"));
    assertTrue(calls.contains("Mech-Shooter-OptimizeBus"));
  }

  @ParameterizedTest
  @ValueSource(
      strings = {
        "Module-BR-SignalFreq",
        "Module-BR-DriveOdom-PosFreq",
        "Module-BR-DriveOdom-VelFreq",
        "Module-BR-TurnOdom-PosFreq",
        "Module-BR-TurnOdom-VelFreq",
        "Module-BR-CANcoderFeedbackFreq"
      })
  void failedModuleUpdateRateSkipsBusOptimizationAndInhibits(String failingLabel) {
    List<String> calls = new ArrayList<>();
    PhoenixUtil.setCallInterceptorForTest((label, call) -> {
      calls.add(label);
      return failingLabel.equals(label) ? StatusCode.TxFailed : StatusCode.OK;
    });
    SwerveConfig swerve = SwerveConfig.fromFluxFig(FluxFig.load(CONFIG, "CHASSIS_3"), "CHASSIS_3");
    try (ModuleIOTalonFX mod = new ModuleIOTalonFX(swerve, swerve.corners()[3], false)) {
      assertFalse(mod.isConfigurationValid());
      assertFalse(mod.isBusOptimized());
      assertFalse(calls.contains("Module-BR-OptimizeBus"), "Must skip OptimizeBus on failed rate");
      assertTrue(
          mod.getConfigurationFailureReason().contains(failingLabel)
              && mod.getConfigurationFailureReason().contains("TxFailed"),
          mod.getConfigurationFailureReason());
      assertTrue(PhoenixUtil.getFirstFailureMessage().contains(failingLabel));
      mod.setDriveOpenLoop(6.0);
      mod.setDriveVelocity(2.0);
      mod.setTurnOpenLoop(4.0);
      mod.setTurnPosition(Rotation2d.fromDegrees(45.0));
    }
  }

  @Test
  void fusedCancoderFallbackPreservesValidityWhileDoubleFailureLocksOut() {
    List<String> calls = new ArrayList<>();
    PhoenixUtil.setCallInterceptorForTest((label, call) -> {
      calls.add(label);
      return "Module-FL-Turn".equals(label)
          ? StatusCode.UsingProFeatureOnUnlicensedDevice
          : StatusCode.OK;
    });
    SwerveConfig swerve = SwerveConfig.fromFluxFig(FluxFig.load(CONFIG, "CHASSIS_3"), "CHASSIS_3");
    try (ModuleIOTalonFX fallbackOk = new ModuleIOTalonFX(swerve, swerve.corners()[0], true)) {
      assertTrue(fallbackOk.isConfigurationValid(), "RemoteCANcoder fallback keeps module valid");
      assertFalse(fallbackOk.isUsingFusedCANcoder());
      assertEquals("", fallbackOk.getConfigurationFailureReason());
      assertEquals(0, PhoenixUtil.getFailedConfigCallCount());
      assertTrue(fallbackOk.isBusOptimized());
      assertTrue(calls.contains("Module-FL-TurnFallback"));
    }

    PhoenixUtil.resetBootFailures();
    PhoenixUtil.setCallInterceptorForTest((label, call) ->
        Set.of("Module-FL-Turn", "Module-FL-TurnFallback").contains(label)
            ? StatusCode.RxTimeout
            : StatusCode.OK);
    try (ModuleIOTalonFX bothFailed = new ModuleIOTalonFX(swerve, swerve.corners()[0], true)) {
      assertFalse(bothFailed.isConfigurationValid());
      assertTrue(
          bothFailed.getConfigurationFailureReason().contains("Module-FL-TurnFallback"),
          bothFailed.getConfigurationFailureReason());
    }
  }

  @ParameterizedTest
  @ValueSource(
      strings = {
        "Gyro-Pigeon2-15-SignalFreq",
        "Gyro-Pigeon2-15-YawOdom-PosFreq",
        "Gyro-Pigeon2-15-YawOdom-VelFreq"
      })
  void failedGyroUpdateRateSkipsBusOptimizationAndPreservesImuFallbackHook(String failingLabel) {
    List<String> calls = new ArrayList<>();
    PhoenixUtil.setCallInterceptorForTest((label, call) -> {
      calls.add(label);
      return failingLabel.equals(label) ? StatusCode.RxTimeout : StatusCode.OK;
    });
    try (GyroIOPigeon2 gyro = new GyroIOPigeon2(15, "rio")) {
      assertFalse(gyro.isConfigurationValid());
      assertFalse(gyro.isBusOptimized());
      assertFalse(calls.contains("Gyro-Pigeon2-15-OptimizeBus"));
      assertTrue(gyro.getConfigurationFailureReason().contains(failingLabel));
      gyro.setOnboardImuFallback(Math.toRadians(30.0), 0.1);
    }
  }

  @ParameterizedTest
  @ValueSource(
      strings = {
        "Mech-Shooter-SignalFreq",
        "Mech-Shooter-FollowerSignalFreq",
        "Mech-Shooter-FollowerLeaderFreq"
      })
  void failedMechanismUpdateRateSkipsBusOptimizationAndInhibits(String failingLabel) {
    List<String> calls = new ArrayList<>();
    PhoenixUtil.setCallInterceptorForTest((label, call) -> {
      calls.add(label);
      return failingLabel.equals(label) ? StatusCode.TxFailed : StatusCode.OK;
    });
    MechanismSpec shooter = FluxFig.load(CONFIG, "FUEL").getMechanismSpec("FUEL", "Shooter");
    MechanismSpec withFollower =
        new MechanismSpec(
            shooter.robot(),
            shooter.mechanism(),
            shooter.motorId(),
            "rio",
            shooter.statorLimitAmps(),
            shooter.supplyLimitAmps(),
            shooter.slipCurrentAmps(),
            shooter.gravityType(),
            shooter.kP(),
            shooter.kI(),
            shooter.kD(),
            shooter.kS(),
            shooter.kV(),
            shooter.kA(),
            shooter.kG(),
            shooter.minPosRot(),
            shooter.maxPosRot(),
            shooter.followerMotorId() >= 0 ? shooter.followerMotorId() : 42,
            shooter.invertFollower(),
            shooter.motorInverted(),
            shooter.gearRatio(),
            shooter.moiKgM2());
    try (MechanismIOTalonFX mech = new MechanismIOTalonFX(withFollower)) {
      assertFalse(mech.isConfigurationValid());
      assertTrue(mech.isInhibited());
      assertFalse(mech.isBusOptimized());
      assertFalse(calls.contains("Mech-Shooter-OptimizeBus"));
      assertTrue(mech.getConfigurationFailureReason().contains(failingLabel));
    }
  }
}
