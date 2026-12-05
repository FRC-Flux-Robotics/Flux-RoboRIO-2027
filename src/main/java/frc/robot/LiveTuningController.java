package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.drive.Drive;
import frc.lib.fluxfig.FluxFig;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.Nt4FluxFigTuningBackend;
import frc.lib.util.PiecewiseSensitivity;
import java.io.IOException;
import java.nio.file.Path;
import org.littletonrobotics.junction.Logger;

/**
 * Manages live {@link FluxFig} practice tuning with strict {@link Robot.Mode#REPLAY} and FMS
 * lockout, clamped safety write-back to {@code tuned-snapshot.txt}, and single-source stick-curve
 * max-scale routing.
 */
public class LiveTuningController implements AutoCloseable {

  private final RobotIdentity identity;
  private final Robot.Mode robotMode;
  private final FluxFig fluxFig;
  private final Drive drive;
  private final PiecewiseSensitivity joystickSensitivity;
  private final PiecewiseSensitivity rotationSensitivity;
  private final FluxFig.TuningBackend externalTuningBackend;
  private final Path tmpTunedSnapshotPath;

  private Nt4FluxFigTuningBackend ownedNt4TuningBackend;
  private boolean tuningBackendEnabled = false;
  private boolean wasTrainingMode = false;

  public LiveTuningController(
      RobotIdentity identity,
      Robot.Mode robotMode,
      FluxFig fluxFig,
      Drive drive,
      PiecewiseSensitivity joystickSensitivity,
      PiecewiseSensitivity rotationSensitivity,
      FluxFig.TuningBackend externalTuningBackend,
      Path tmpTunedSnapshotPath) {
    this.identity = identity;
    this.robotMode = robotMode;
    this.fluxFig = fluxFig;
    this.drive = drive;
    this.joystickSensitivity = joystickSensitivity;
    this.rotationSensitivity = rotationSensitivity;
    this.externalTuningBackend = externalTuningBackend;
    this.tmpTunedSnapshotPath =
        (tmpTunedSnapshotPath != null)
            ? tmpTunedSnapshotPath
            : FluxFig.DEFAULT_TMP_TUNED_SNAPSHOT_PATH;
    this.fluxFig.setTmpTunedSnapshotPath(this.tmpTunedSnapshotPath);

    registerLiveDrivetrainTunables();
    if (this.robotMode != Robot.Mode.REPLAY
        && this.fluxFig.getMode() == FluxFig.Mode.TUNING
        && !this.fluxFig.isDirectiveIgnored()
        && !DriverStation.isFMSAttached()) {
      enableLiveTuningBackend();
      this.wasTrainingMode = true;
    }
  }

  public RobotContainer.OperatingMode getOperatingMode() {
    if (robotMode == Robot.Mode.REPLAY
        || DriverStation.isFMSAttached()
        || fluxFig.isDirectiveIgnored()
        || fluxFig.getMode() != FluxFig.Mode.TUNING) {
      return RobotContainer.OperatingMode.COMPETITION;
    }
    return RobotContainer.OperatingMode.TRAINING;
  }

  public boolean isTuningBackendEnabled() {
    return tuningBackendEnabled;
  }

  public void periodicUpdate() {
    boolean fms = DriverStation.isFMSAttached();
    fluxFig.lockProductionOnFms(fms);
    RobotContainer.OperatingMode mode = getOperatingMode();
    boolean training =
        (robotMode != Robot.Mode.REPLAY) && (mode == RobotContainer.OperatingMode.TRAINING);
    LoggedTunableNumber.setTuningMode(training);
    if (training) {
      if (!tuningBackendEnabled) {
        enableLiveTuningBackend();
      }
      if (fluxFig.pollTuning() > 0) {
        applyLiveTunedDrivetrainParameters(true);
      }
    } else if (wasTrainingMode) {
      applyLiveTunedDrivetrainParameters(false);
    }
    wasTrainingMode = training;
    Logger.recordOutput("Robot/OperatingMode", mode.name());
    Logger.recordOutput("FluxFig/Modified", fluxFig.isModified());
    Logger.recordOutput("FluxFig/EffectiveVersion", fluxFig.getEffectiveVersion());
  }

  private void registerLiveDrivetrainTunables() {
    fluxFig.registerTunableParameters(
        "maxLinearSpeedMps",
        "maxAngularSpeedRadPerSec",
        "joystickSensitivity",
        "rotationSensitivity");
    fluxFig.registerTunableTableCell("mechanisms", "SwerveDriveFL", "kP");
  }

  private void enableLiveTuningBackend() {
    if (robotMode == Robot.Mode.REPLAY || DriverStation.isFMSAttached()) {
      return;
    }
    FluxFig.TuningBackend backend = externalTuningBackend;
    if (backend == null) {
      if (ownedNt4TuningBackend == null) {
        ownedNt4TuningBackend = new Nt4FluxFigTuningBackend();
      }
      backend = ownedNt4TuningBackend;
    }
    fluxFig.enableTuning(backend);
    tuningBackendEnabled = true;
  }

  private void applyLiveTunedDrivetrainParameters(boolean writeBackClamped) {
    boolean anyClamped = false;

    double rawLinear = safeReadDouble("maxLinearSpeedMps", drive.getMaxLinearSpeedMps());
    double linearMps;
    if (rawLinear > 0.0) {
      linearMps = MathUtil.clamp(rawLinear, Drive.MIN_LINEAR_SPEED_MPS, Drive.MAX_LINEAR_SPEED_MPS);
    } else {
      linearMps = drive.getMaxLinearSpeedMps();
      DriverStation.reportWarning(
          "Ignoring non-positive live-tuned maxLinearSpeedMps=" + rawLinear, false);
    }
    if (writeBackClamped && Double.compare(rawLinear, linearMps) != 0) {
      fluxFig.setOverride("maxLinearSpeedMps", Double.toString(linearMps));
      anyClamped = true;
    }

    double rawAngular =
        safeReadDouble("maxAngularSpeedRadPerSec", drive.getMaxAngularSpeedRadPerSec());
    double angularRadPerSec;
    if (rawAngular > 0.0) {
      angularRadPerSec =
          MathUtil.clamp(
              rawAngular, Drive.MIN_ANGULAR_SPEED_RAD_PER_SEC, Drive.MAX_ANGULAR_SPEED_RAD_PER_SEC);
    } else {
      angularRadPerSec = drive.getMaxAngularSpeedRadPerSec();
      DriverStation.reportWarning(
          "Ignoring non-positive live-tuned maxAngularSpeedRadPerSec=" + rawAngular, false);
    }
    if (writeBackClamped && Double.compare(rawAngular, angularRadPerSec) != 0) {
      fluxFig.setOverride("maxAngularSpeedRadPerSec", Double.toString(angularRadPerSec));
      anyClamped = true;
    }
    drive.setRuntimeSpeedLimits(linearMps, angularRadPerSec);

    if (fluxFig.hasParameter("joystickSensitivity")) {
      double rawJoy = safeReadDouble("joystickSensitivity", joystickSensitivity.getMaxScale());
      double clampedJoy = MathUtil.clamp(rawJoy, 0.05, 1.0);
      joystickSensitivity.setMaxScale(clampedJoy);
      if (writeBackClamped && Double.compare(rawJoy, clampedJoy) != 0) {
        fluxFig.setOverride("joystickSensitivity", Double.toString(clampedJoy));
        anyClamped = true;
      }
    }
    if (fluxFig.hasParameter("rotationSensitivity")) {
      double rawRot = safeReadDouble("rotationSensitivity", rotationSensitivity.getMaxScale());
      double clampedRot = MathUtil.clamp(rawRot, 0.05, 1.0);
      rotationSensitivity.setMaxScale(clampedRot);
      if (writeBackClamped && Double.compare(rawRot, clampedRot) != 0) {
        fluxFig.setOverride("rotationSensitivity", Double.toString(clampedRot));
        anyClamped = true;
      }
    }

    double rawKp = resolveLiveDriveKp();
    if (Double.isFinite(rawKp) && rawKp >= 0.0) {
      double clampedKp = MathUtil.clamp(rawKp, 0.0, 20.0);
      drive.setDriveKp(clampedKp);
      if (writeBackClamped && Double.compare(rawKp, clampedKp) != 0) {
        fluxFig.setTableCellOverride(
            "mechanisms", "SwerveDriveFL", "kP", Double.toString(clampedKp));
        anyClamped = true;
      }
    }
    if (anyClamped && tmpTunedSnapshotPath != null) {
      try {
        fluxFig.writeTunedSnapshot(tmpTunedSnapshotPath);
      } catch (IOException ex) {
        DriverStation.reportWarning(
            "LiveTuningController: failed to persist clamped tuned snapshot: " + ex.getMessage(),
            false);
      }
    }
    Logger.recordOutput("Drive/RuntimeMaxLinearSpeedMps", drive.getMaxLinearSpeedMps());
    Logger.recordOutput(
        "Drive/RuntimeMaxAngularSpeedRadPerSec", drive.getMaxAngularSpeedRadPerSec());
    Logger.recordOutput("Drive/RuntimeDriveKp", drive.getRuntimeDriveKp());
  }

  private double safeReadDouble(String key, double fallback) {
    try {
      double value = fluxFig.getDouble(key);
      return Double.isFinite(value) ? value : fallback;
    } catch (Exception ignored) {
      return fallback;
    }
  }

  private double resolveLiveDriveKp() {
    try {
      return fluxFig.getMechanismSpec(fluxFig.getActiveProfile(), "SwerveDriveFL").kP();
    } catch (Exception ignored) {
      try {
        return fluxFig.getMechanismSpec(identity.name(), "SwerveDriveFL").kP();
      } catch (Exception fallbackIgnored) {
        return drive.getRuntimeDriveKp();
      }
    }
  }

  @Override
  public void close() {
    if (ownedNt4TuningBackend != null) {
      ownedNt4TuningBackend.close();
      ownedNt4TuningBackend = null;
    }
  }
}
