package frc.robot;

import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.commands.PreMatchCalibrator;
import frc.lib.drive.CarpetSlipSim;
import frc.lib.drive.Drive;
import frc.lib.drive.GyroIO;
import frc.lib.drive.GyroIOPigeon2;
import frc.lib.drive.GyroIOSim;
import frc.lib.drive.ModuleIO;
import frc.lib.drive.ModuleIOSim;
import frc.lib.drive.ModuleIOTalonFX;
import frc.lib.drive.PhoenixOdometryThread;
import frc.lib.drive.SwerveConfig;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.CameraSpec;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.mechanism.MechanismIO;
import frc.lib.mechanism.MechanismIOSim;
import frc.lib.mechanism.MechanismIOTalonFX;
import frc.lib.mechanism.PositionMechanism;
import frc.lib.mechanism.VelocityMechanism;
import frc.lib.safety.BatteryIO;
import frc.lib.safety.BatteryIOBfgCan;
import frc.lib.safety.BatteryIOSim;
import frc.lib.safety.BatteryMonitor;
import frc.lib.safety.FaultSupervisor;
import frc.lib.util.FieldFrame;
import frc.lib.util.FieldPositions;
import frc.lib.util.PhoenixUtil;
import frc.lib.util.PiecewiseSensitivity;
import frc.lib.util.VirtualBatterySim;
import frc.lib.vision.Vision;
import frc.lib.vision.VisionIO;
import frc.lib.vision.VisionIOLimelightSystemCore;
import frc.lib.vision.VisionIOPhotonVision;
import frc.lib.vision.VisionIOSim;
import frc.robot.util.ShotCalculator;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.locks.Lock;
import org.photonvision.simulation.VisionSystemSim;

/**
 * Hardware/Simulation/Replay IO wiring factory for {@link RobotContainer}: instantiates {@code
 * REAL}, {@code SIM}, {@code REPLAY}, and Ghost IO adapters with {@link
 * FieldPositions#loadAprilTagLayout}, {@link VisionSystemSim}, {@link CarpetSlipSim}, and {@link
 * VirtualBatterySim}-coupled {@link MechanismIOSim}.
 */
public final class RobotIoFactory {

  public static final double DEFAULT_SIM_CARPET_COF = 0.98;

  /** Immutable bundle of initialized subsystems, IO helpers, and closeable sim resources. */
  public record WiredHardware(
      boolean ghostSuperstructureActive,
      FaultSupervisor faultSupervisor,
      VirtualBatterySim virtualBatterySim,
      SwerveConfig swerveConfig,
      Drive drive,
      Vision vision,
      int cameraCount,
      BatteryIO batteryIo,
      BatteryMonitor batteryMonitor,
      CanBusMonitor canBusMonitor,
      PreMatchCalibrator preMatchCalibrator,
      ShotCalculator shotCalculator,
      PiecewiseSensitivity joystickSensitivity,
      PiecewiseSensitivity rotationSensitivity,
      VelocityMechanism intake,
      PositionMechanism tilter,
      VelocityMechanism indexer,
      VelocityMechanism feeder,
      VelocityMechanism shooter,
      PositionMechanism hood,
      Superstructure superstructure,
      String motionLockoutReason,
      List<AutoCloseable> closeables) {}

  private RobotIoFactory() {}

  public static WiredHardware create(
      RobotIdentity identity, FluxFig fluxFig, Robot.Mode robotMode) {
    FieldFrame fieldFrame = FieldFrame.fromFluxFig(fluxFig);
    FieldPositions.setActiveFrame(fieldFrame);
    boolean simMissingMechs =
        fluxFig.hasParameter("simulateMissingMechanisms")
            && fluxFig.getBoolean("simulateMissingMechanisms");
    boolean ghostSuperstructureActive =
        simMissingMechs || identity == RobotIdentity.CORAL || identity == RobotIdentity.CHASSIS_3;
    double loopPeriodSec =
        Math.max(0.002, ConfigChangeWatchdog.parseLoopPeriodMs(fluxFig) / 1000.0);
    CameraSpec[] camConfigs =
        fluxFig.getCamerasForRobot(identity.name()).toArray(new CameraSpec[0]);
    FaultSupervisor faultSupervisor =
        FaultSupervisor.fromFluxFig(fluxFig, Math.max(1, camConfigs.length));
    VirtualBatterySim virtualBatterySim = new VirtualBatterySim(12.6, 0.015);
    List<AutoCloseable> closeables = new ArrayList<>();

    String auxCanBus = fluxFig.hasParameter("auxCanBus") ? fluxFig.getString("auxCanBus") : "rio";
    if (!fluxFig.hasParameter("auxCanBus")) {
      DriverStation.reportWarning(
          "Missing FluxFig auxCanBus for " + identity.name() + "; falling back to 'rio'.", false);
    }
    BatteryIO batteryIo = createSafeBatteryIo(robotMode, auxCanBus, virtualBatterySim);
    BatteryMonitor batteryMonitor = new BatteryMonitor(batteryIo, fluxFig);
    ShotCalculator shotCalculator = createShotCalculator(fluxFig, ghostSuperstructureActive);

    if (robotMode == Robot.Mode.REAL) {
      PhoenixUtil.resetBootFailures();
    }
    SwerveConfig swerveConfig = SwerveConfig.fromFluxFig(fluxFig, fluxFig.getActiveProfile());
    Drive drive =
        createDrive(swerveConfig, robotMode, loopPeriodSec, virtualBatterySim, closeables);
    CanBusMonitor canBusMonitor = new CanBusMonitor(robotMode, swerveConfig.canBus());

    Vision vision =
        createVision(
            identity,
            fluxFig,
            robotMode,
            fieldFrame,
            camConfigs,
            drive,
            faultSupervisor,
            closeables);
    PreMatchCalibrator preMatchCalibrator = new PreMatchCalibrator(drive, vision);

    boolean useRealMechanisms = robotMode == Robot.Mode.REAL && !ghostSuperstructureActive;
    List<MechanismIOTalonFX> realMotors = new ArrayList<>();
    if (useRealMechanisms) {
      PhoenixUtil.beginCanInitBudget();
    }
    String mechProfile = (identity == RobotIdentity.FUEL) ? fluxFig.getActiveProfile() : "FUEL";
    String resolvedMechBus =
        MechanismIOTalonFX.resolveMechanismCanBus(fluxFig, useRealMechanisms ? "Mech" : "rio");

    MechanismSpec intakeSpec =
        resolveMechanismSpec(
            fluxFig,
            mechProfile,
            "Intake",
            ghostSuperstructureActive,
            ghostFallback(
                identity,
                "Intake",
                1,
                resolvedMechBus,
                60.0,
                40.0,
                0.11,
                0.0,
                0.01,
                0.12,
                0.010,
                -10000.0,
                10000.0,
                -1,
                false,
                false,
                0.0012));
    VelocityMechanism intake =
        new VelocityMechanism(
            createMechanismIo(
                intakeSpec,
                robotMode,
                useRealMechanisms,
                false,
                loopPeriodSec,
                virtualBatterySim,
                realMotors),
            intakeSpec);

    MechanismSpec tilterSpec =
        resolveMechanismSpec(
            fluxFig,
            mechProfile,
            "Tilter",
            ghostSuperstructureActive,
            ghostFallback(
                identity,
                "Tilter",
                20,
                resolvedMechBus,
                50.0,
                40.0,
                2.40,
                0.10,
                0.12,
                0.15,
                0.010,
                -17.0,
                0.0,
                -1,
                false,
                false,
                0.0015));
    PositionMechanism tilter =
        new PositionMechanism(
            createMechanismIo(
                tilterSpec,
                robotMode,
                useRealMechanisms,
                false,
                loopPeriodSec,
                virtualBatterySim,
                realMotors),
            tilterSpec);

    MechanismSpec indexerSpec =
        resolveMechanismSpec(
            fluxFig,
            mechProfile,
            "Indexer",
            ghostSuperstructureActive,
            ghostFallback(
                identity,
                "Indexer",
                4,
                resolvedMechBus,
                60.0,
                40.0,
                0.11,
                0.0,
                0.01,
                0.12,
                0.010,
                -10000.0,
                10000.0,
                -1,
                false,
                false,
                0.0010));
    VelocityMechanism indexer =
        new VelocityMechanism(
            createMechanismIo(
                indexerSpec,
                robotMode,
                useRealMechanisms,
                false,
                loopPeriodSec,
                virtualBatterySim,
                realMotors),
            indexerSpec);

    MechanismSpec feederSpec =
        resolveMechanismSpec(
            fluxFig,
            mechProfile,
            "Feeder",
            ghostSuperstructureActive,
            ghostFallback(
                identity,
                "Feeder",
                3,
                resolvedMechBus,
                60.0,
                40.0,
                0.11,
                0.0,
                0.01,
                0.12,
                0.010,
                -10000.0,
                10000.0,
                -1,
                false,
                false,
                0.0010));
    VelocityMechanism feeder =
        new VelocityMechanism(
            createMechanismIo(
                feederSpec,
                robotMode,
                useRealMechanisms,
                false,
                loopPeriodSec,
                virtualBatterySim,
                realMotors),
            feederSpec);

    MechanismSpec shooterSpec =
        resolveMechanismSpec(
            fluxFig,
            mechProfile,
            "Shooter",
            ghostSuperstructureActive,
            ghostFallback(
                identity,
                "Shooter",
                11,
                resolvedMechBus,
                60.0,
                40.0,
                0.35,
                0.0,
                0.20,
                0.118,
                0.018,
                -10000.0,
                10000.0,
                10,
                true,
                true,
                0.0045));
    VelocityMechanism shooter =
        new VelocityMechanism(
            createMechanismIo(
                shooterSpec,
                robotMode,
                useRealMechanisms,
                true,
                loopPeriodSec,
                virtualBatterySim,
                realMotors),
            shooterSpec,
            Superstructure.SHOOTER_TOLERANCE_RPS);

    MechanismSpec hoodSpec =
        resolveMechanismSpec(
            fluxFig,
            mechProfile,
            "Hood",
            ghostSuperstructureActive,
            ghostFallback(
                identity,
                "Hood",
                12,
                resolvedMechBus,
                40.0,
                25.0,
                2.80,
                0.05,
                0.16,
                0.150,
                0.010,
                0.0,
                12.5,
                -1,
                false,
                false,
                0.0012));
    PositionMechanism hood =
        new PositionMechanism(
            createMechanismIo(
                hoodSpec,
                robotMode,
                useRealMechanisms,
                false,
                loopPeriodSec,
                virtualBatterySim,
                realMotors),
            hoodSpec,
            Superstructure.HOOD_TOLERANCE_ROT);

    Superstructure superstructure =
        new Superstructure(intake, tilter, indexer, feeder, shooter, hood, faultSupervisor);
    double joyScale =
        fluxFig.hasParameter("joystickSensitivity")
            ? MathUtil.clamp(fluxFig.getDouble("joystickSensitivity"), 0.05, 1.0)
            : 0.80;
    double rotScale =
        fluxFig.hasParameter("rotationSensitivity")
            ? MathUtil.clamp(fluxFig.getDouble("rotationSensitivity"), 0.05, 1.0)
            : 1.00;
    PiecewiseSensitivity joystickSensitivity =
        new PiecewiseSensitivity(0.09, 0.60, 0.10, 0.30, joyScale);
    PiecewiseSensitivity rotationSensitivity =
        new PiecewiseSensitivity(0.09, 0.60, 0.10, 0.50, rotScale);

    closeables.addAll(realMotors);
    String motionLockoutReason = "";
    if (drive.isInhibited()
        || realMotors.stream().anyMatch(m -> !m.isConfigurationValid() || m.isInhibited())) {
      motionLockoutReason = resolveFirstLockoutReason(drive, realMotors);
      drive.inhibitOutputs(motionLockoutReason);
      realMotors.forEach(MechanismIOTalonFX::inhibitOutputs);
      DriverStation.reportError(
          "Motion blocked: " + motionLockoutReason + ". Repair and restart while disabled.", false);
    }
    return new WiredHardware(
        ghostSuperstructureActive,
        faultSupervisor,
        virtualBatterySim,
        swerveConfig,
        drive,
        vision,
        camConfigs.length,
        batteryIo,
        batteryMonitor,
        canBusMonitor,
        preMatchCalibrator,
        shotCalculator,
        joystickSensitivity,
        rotationSensitivity,
        intake,
        tilter,
        indexer,
        feeder,
        shooter,
        hood,
        superstructure,
        motionLockoutReason,
        List.copyOf(closeables));
  }

  private static String resolveFirstLockoutReason(
      Drive drive, List<MechanismIOTalonFX> realMotors) {
    String driveReason = drive.getConfigurationFailureReason();
    if (driveReason != null && !driveReason.isBlank()) {
      return driveReason;
    }
    for (MechanismIOTalonFX motor : realMotors) {
      String mechReason = motor.getConfigurationFailureReason();
      if (mechReason != null && !mechReason.isBlank()) {
        return mechReason;
      }
    }
    String phoenixFirst = PhoenixUtil.getFirstFailureMessage();
    if (phoenixFirst != null && !phoenixFirst.isBlank()) {
      return phoenixFirst;
    }
    return "critical motor or sensor configuration failed";
  }

  private static Drive createDrive(
      SwerveConfig swerveConfig,
      Robot.Mode robotMode,
      double loopPeriodSec,
      VirtualBatterySim virtualBatterySim,
      List<AutoCloseable> closeables) {
    GyroIO gyroIo;
    ModuleIO[] moduleIos = new ModuleIO[4];
    switch (robotMode) {
      case REPLAY -> {
        gyroIo = new GyroIO() {};
        for (int i = 0; i < 4; i++) {
          moduleIos[i] = new ModuleIO() {};
        }
      }
      case SIM -> {
        ModuleIOSim[] simModules = new ModuleIOSim[4];
        for (int i = 0; i < 4; i++) {
          simModules[i] = new ModuleIOSim(swerveConfig, virtualBatterySim::terminalVoltageV);
          simModules[i].setLoopPeriodSeconds(loopPeriodSec);
          moduleIos[i] = simModules[i];
        }
        gyroIo = new GyroIOSim(swerveConfig, simModules, virtualBatterySim::terminalVoltageV);
      }
      case REAL -> {
        PhoenixOdometryThread.getInstance()
            .setOdometryFrequencyHz(swerveConfig.odometryFrequencyHz());
        PhoenixUtil.beginCanInitBudget();
        GyroIOPigeon2 realGyro = new GyroIOPigeon2(swerveConfig.pigeonId(), swerveConfig.canBus());
        gyroIo = realGyro;
        closeables.add(realGyro);
        for (int i = 0; i < 4; i++) {
          ModuleIOTalonFX realModule = new ModuleIOTalonFX(swerveConfig, swerveConfig.corners()[i]);
          moduleIos[i] = realModule;
          closeables.add(realModule);
        }
      }
      default -> throw new IllegalStateException("Unsupported Robot.Mode: " + robotMode);
    }
    Lock odometryLock =
        (robotMode == Robot.Mode.REAL) ? PhoenixOdometryThread.ODOMETRY_LOCK : Drive.NO_OP_LOCK;
    Drive drive =
        new Drive(swerveConfig, gyroIo, odometryLock, FieldPositions::getActiveFrame, moduleIos);
    drive.setLoopPeriodSeconds(loopPeriodSec);
    if (robotMode == Robot.Mode.SIM) {
      drive.setCarpetSlipSim(CarpetSlipSim.fromSwerveConfig(swerveConfig, DEFAULT_SIM_CARPET_COF));
    }
    return drive;
  }

  private static Vision createVision(
      RobotIdentity identity,
      FluxFig fluxFig,
      Robot.Mode robotMode,
      FieldFrame fieldFrame,
      CameraSpec[] camConfigs,
      Drive drive,
      FaultSupervisor faultSupervisor,
      List<AutoCloseable> closeables) {
    VisionIO[] visionIos = new VisionIO[camConfigs.length];
    if (camConfigs.length > 0) {
      String visionBackend =
          fluxFig.hasParameter("visionBackend")
              ? fluxFig.getString("visionBackend")
              : "PHOTONVISION_NT4";
      if (robotMode == Robot.Mode.REPLAY) {
        for (int i = 0; i < camConfigs.length; i++) {
          visionIos[i] = new VisionIO() {};
        }
      } else if (robotMode == Robot.Mode.SIM) {
        AprilTagFieldLayout fieldLayout = FieldPositions.loadAprilTagLayout(fluxFig, fieldFrame);
        VisionSystemSim sharedVisionSim = new VisionSystemSim("FluxSim-" + identity.name());
        sharedVisionSim.addAprilTags(fieldLayout);
        for (int i = 0; i < camConfigs.length; i++) {
          VisionIOSim simCam =
              new VisionIOSim(
                  camConfigs[i],
                  drive::getPose,
                  drive::getChassisSpeeds,
                  fieldLayout,
                  sharedVisionSim,
                  10413L + i);
          visionIos[i] = simCam;
          closeables.add(simCam);
        }
      } else if ("LIMELIGHT_SYSTEMCORE_USB".equalsIgnoreCase(visionBackend)) {
        for (int i = 0; i < camConfigs.length; i++) {
          visionIos[i] = new VisionIOLimelightSystemCore(camConfigs[i]);
        }
      } else {
        AprilTagFieldLayout fieldLayout = FieldPositions.loadAprilTagLayout(fluxFig, fieldFrame);
        for (int i = 0; i < camConfigs.length; i++) {
          visionIos[i] = new VisionIOPhotonVision(camConfigs[i], fieldLayout);
        }
      }
    }
    return new Vision(drive::addVisionMeasurement, faultSupervisor, camConfigs, visionIos);
  }

  private static MechanismIO createMechanismIo(
      MechanismSpec spec,
      Robot.Mode robotMode,
      boolean useRealHardware,
      boolean coastNeutral,
      double loopPeriodSec,
      VirtualBatterySim virtualBatterySim,
      List<MechanismIOTalonFX> realMotors) {
    if (robotMode == Robot.Mode.REPLAY) {
      return new MechanismIO() {};
    }
    if (!useRealHardware) {
      MechanismIOSim sim = new MechanismIOSim(spec, virtualBatterySim::terminalVoltageV);
      sim.setLoopPeriodSeconds(loopPeriodSec);
      return sim;
    }
    MechanismIOTalonFX motor =
        coastNeutral
            ? new MechanismIOTalonFX(
                spec, spec.followerMotorId(), spec.invertFollower(), NeutralModeValue.Coast)
            : new MechanismIOTalonFX(spec);
    realMotors.add(motor);
    return motor;
  }

  private static ShotCalculator createShotCalculator(FluxFig fig, boolean ghostMode) {
    if (ghostMode) {
      var rows = (fig != null) ? fig.getTable("range_table") : List.of();
      return (rows == null || rows.isEmpty())
          ? new ShotCalculator()
          : ShotCalculator.fromFluxFig(fig);
    }
    return ShotCalculator.fromFluxFig(fig);
  }

  private static MechanismSpec resolveMechanismSpec(
      FluxFig fluxFig,
      String mechProfile,
      String mechanismName,
      boolean allowGhostFallback,
      MechanismSpec ghostFallback) {
    if (fluxFig.hasMechanismSpec(mechProfile, mechanismName)) {
      return fluxFig.getMechanismSpec(mechProfile, mechanismName);
    }
    if (allowGhostFallback) {
      return ghostFallback;
    }
    return fluxFig.getMechanismSpec(mechProfile, mechanismName);
  }

  private static MechanismSpec ghostFallback(
      RobotIdentity identity,
      String mechanismName,
      int motorId,
      String canBus,
      double statorLimitAmps,
      double supplyLimitAmps,
      double kP,
      double kD,
      double kS,
      double kV,
      double kA,
      double minPosRot,
      double maxPosRot,
      int followerMotorId,
      boolean invertFollower,
      boolean motorInverted,
      double moiKgM2) {
    return new MechanismSpec(
        identity.name(),
        mechanismName,
        motorId,
        canBus,
        statorLimitAmps,
        supplyLimitAmps,
        statorLimitAmps,
        "NONE",
        kP,
        0.0,
        kD,
        kS,
        kV,
        kA,
        0.0,
        minPosRot,
        maxPosRot,
        followerMotorId,
        invertFollower,
        motorInverted,
        1.0,
        moiKgM2);
  }

  private static BatteryIO createSafeBatteryIo(
      Robot.Mode mode, String auxCanBus, VirtualBatterySim batterySim) {
    return switch (mode) {
      case REAL -> {
        try {
          yield new BatteryIOBfgCan(auxCanBus);
        } catch (RuntimeException ex) {
          DriverStation.reportError(
              "Invalid auxCanBus='"
                  + auxCanBus
                  + "' ("
                  + ex.getMessage()
                  + "); falling back to disconnected voltage-only BatteryIO.",
              false);
          yield createDisconnectedBatteryIo("rio");
        }
      }
      case SIM -> {
        try {
          yield new BatteryIOSim(auxCanBus, batterySim);
        } catch (RuntimeException ex) {
          DriverStation.reportError(
              "Invalid auxCanBus='"
                  + auxCanBus
                  + "' in SIM ("
                  + ex.getMessage()
                  + "); falling back to disconnected voltage-only BatteryIO.",
              false);
          yield createDisconnectedBatteryIo("rio");
        }
      }
      default -> createDisconnectedBatteryIo(auxCanBus);
    };
  }

  private static BatteryIO createDisconnectedBatteryIo(String auxCanBus) {
    String safeBus = (auxCanBus == null || auxCanBus.isBlank()) ? "rio" : auxCanBus.trim();
    return new BatteryIO() {
      @Override
      public String getAuxCanBus() {
        return safeBus;
      }
    };
  }
}
