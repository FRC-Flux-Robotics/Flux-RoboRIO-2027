package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.util.datalog.DataLogReader;
import edu.wpi.first.util.datalog.DataLogRecord;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.livewindow.LiveWindow;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.drive.CarpetSlipSim;
import frc.lib.drive.SwerveConfig;
import frc.lib.fluxfig.FluxContracts;
import frc.lib.fluxfig.FluxFig;
import frc.lib.util.LogFileManager;
import frc.lib.util.LoggedTracer;
import frc.lib.util.PhoenixSignals;
import frc.lib.util.PhoenixUtil;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.littletonrobotics.junction.LoggedPowerDistribution;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * LoggedRobot lifecycle for {@code Flux-RoboRIO-2027} ({@code FUEL} / {@code CORAL} / {@code
 * CHASSIS_3}): single-boot {@link RobotIdentity} &amp; {@link FluxFig} resolution, AdvantageKit
 * {@link Mode#REAL} / {@link Mode#SIM} / {@link Mode#REPLAY}, {@code ConfigSHA256} and sanitized
 * {@code LogDirectory} metadata recorded before {@link Logger#start()}, {@code 6.0 V} roboRIO
 * brownout floor, orientation push before {@link CommandScheduler#run()}, and isolated {@link
 * #testInit()}.
 */
public class Robot extends LoggedRobot {

  /** AdvantageKit robot execution mode. */
  public enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  private record BootContext(
      Path deployDir,
      Path configDir,
      RobotIdentity identity,
      String identitySource,
      boolean invalidIdentityTag,
      FluxFig bootConfig,
      List<String> bootErrors,
      double loopPeriodSec) {
    boolean isValid() {
      return bootConfig != null && bootErrors.isEmpty();
    }
  }

  /** Safe SCHED_FIFO priority (1 rather than 99) preventing Linux RT worker starvation (-1003). */
  public static final int MAIN_THREAD_RT_PRIORITY = 1;

  /**
   * Lowered roboRIO 2.0 brownout threshold (6.0 V vs. 6.8 V default) for CTRE swerve sag margin.
   */
  public static final double ROBORIO_BROWNOUT_VOLTAGE_V = 6.0;

  /** Atomic robot-side lockout state file checked by {@code FluxTray} SSH pre-flight guards. */
  public static final Path DEFAULT_ROBOT_STATE_FILE =
      Path.of(FluxContracts.ROBOT_STATE_HEARTBEAT_REMOTE_PATH);

  /** Monotonic 250 ms pacing interval for {@code /tmp/flux-robot-state} heartbeat writes. */
  public static final double ROBOT_STATE_HEARTBEAT_INTERVAL_SEC = 0.25;

  /** Backoff interval after a failed heartbeat write so I/O errors do not retry every 20 ms. */
  public static final double ROBOT_STATE_HEARTBEAT_FAILURE_BACKOFF_SEC = 1.0;

  private static boolean loggerStarted = false;

  private final BootContext bootContext;
  private final Path robotStateFile;
  private final Mode mode;
  private final Path replayLogPath;
  private final Path replayOutputPath;
  private final RobotIdentity identity;
  private RobotContainer robotContainer;
  private Command autonomousCommand;
  private Command testCommand;
  private String logDir;
  private File activeLogDir;
  private Set<String> preBootLogNames = Set.of();
  private long logRetentionCapBytes = LogFileManager.MAX_INTERNAL_STORAGE_BYTES;
  private String deployedGitSha = "unknown";
  private String bootTimestampIso = "";
  private boolean lastHeartbeatEnabled = false;
  private boolean lastHeartbeatFms = false;
  private double lastHeartbeatAttemptFpgaSec = Double.NEGATIVE_INFINITY;
  private Boolean lastJoystickWarningSilenced = null;
  private boolean heartbeatWarned = false;
  private boolean lastHeartbeatOk = false;
  private int heartbeatFailureCount = 0;
  private String lastHeartbeatError = "";
  private boolean motionAllowedAtBoot = false;
  private String motionLockoutReason = "";
  private String lastEnableLockoutError = "";

  public Robot() {
    this(DEFAULT_ROBOT_STATE_FILE);
  }

  /** Deterministic constructor allowing an isolated state-file path in unit/sim tests. */
  public Robot(Path robotStateFile) {
    this(
        robotStateFile, resolveReplayLogPathFromProperties(), resolveReplayOutPathFromProperties());
  }

  /** Deterministic constructor supporting explicit AdvantageKit {@link Mode#REPLAY} log paths. */
  public Robot(Path robotStateFile, Path replayLogPath, Path replayOutputPath) {
    this((Path) null, robotStateFile, replayLogPath, replayOutputPath);
  }

  /** Deterministic constructor supporting explicit deploy directory + replay paths in tests. */
  public Robot(
      Path deployDirOverride, Path robotStateFile, Path replayLogPath, Path replayOutputPath) {
    this(
        loadBootContextOnce(deployDirOverride),
        robotStateFile,
        replayLogPath,
        replayOutputPath,
        null);
  }

  /** Test-only factory exercising {@link Mode#REAL} adapter wiring on desktop simulation. */
  public static Robot createForModeTest(
      Path deployDirOverride, Path robotStateFile, Mode modeOverride) {
    if (RobotBase.isReal()) {
      throw new IllegalStateException("createForModeTest is only permitted in desktop simulation");
    }
    return new Robot(
        loadBootContextOnce(deployDirOverride), robotStateFile, null, null, modeOverride);
  }

  private Robot(
      BootContext bootContext,
      Path robotStateFile,
      Path replayLogPath,
      Path replayOutputPath,
      Mode modeOverride) {
    super(bootContext.loopPeriodSec());
    this.bootContext = bootContext;
    this.identity = bootContext.identity();
    this.robotStateFile = (robotStateFile != null) ? robotStateFile : DEFAULT_ROBOT_STATE_FILE;
    this.replayLogPath = RobotBase.isReal() ? null : replayLogPath;
    this.replayOutputPath = RobotBase.isReal() ? null : replayOutputPath;
    this.mode =
        (modeOverride != null && !RobotBase.isReal())
            ? modeOverride
            : resolveMode(RobotBase.isReal(), this.replayLogPath);
  }

  private static BootContext loadBootContextOnce(Path deployDirOverride) {
    Path deployDir =
        (deployDirOverride != null) ? deployDirOverride : Filesystem.getDeployDirectory().toPath();
    Path configDir = deployDir.resolve("configs");
    RobotIdentity detected = RobotIdentity.detect();
    RobotIdentity.DetectionResult idResult = RobotIdentity.getLastDetectionResult();
    if (deployDirOverride != null && !idResult.hasInvalidTag() && idResult.usedFallback()) {
      Path overrideTag = deployDirOverride.resolve(FluxContracts.ROBOT_IDENTITY_FILENAME);
      if (!Files.notExists(overrideTag, java.nio.file.LinkOption.NOFOLLOW_LINKS)) {
        idResult = RobotIdentity.detectResult("", "", null, null, null, overrideTag, Map.of());
        detected = idResult.identity();
      }
    }
    String source = idResult.source();
    boolean invalidIdentityTag = idResult.hasInvalidTag();
    List<String> bootErrors = new ArrayList<>();
    if (invalidIdentityTag) {
      bootErrors.add(idResult.warning());
    }
    FluxFig bootConfig = null;
    double periodSec = 0.020;
    try {
      bootConfig = ConfigChangeWatchdog.loadBootConfig(configDir, detected);
    } catch (Exception ex) {
      bootErrors.add("Failed to load FluxFig boot config: " + ex.getMessage());
    }
    if (bootConfig != null) {
      try {
        bootErrors.addAll(ConfigChangeWatchdog.validateBootConfig(bootConfig, detected));
      } catch (RuntimeException ex) {
        bootErrors.add("FluxFig validateStrict() threw: " + ex.getMessage());
      }
      periodSec = Math.max(0.002, RobotContainer.parseLoopPeriodMs(bootConfig) / 1000.0);
    }
    return new BootContext(
        deployDir,
        configDir,
        detected,
        source,
        invalidIdentityTag,
        bootConfig,
        List.copyOf(bootErrors),
        periodSec);
  }

  public static Mode resolveMode(boolean isRealRobot, Path replayLogPath) {
    if (isRealRobot) {
      return Mode.REAL;
    }
    return (replayLogPath != null) ? Mode.REPLAY : Mode.SIM;
  }

  private static Path resolveReplayLogPathFromProperties() {
    String prop = System.getProperty("flux.replayLog");
    if (prop == null || prop.isBlank()) {
      prop = System.getenv("FLUX_REPLAY_LOG");
    }
    return (prop != null && !prop.isBlank()) ? Path.of(prop.trim()) : null;
  }

  private static Path resolveReplayOutPathFromProperties() {
    String prop = System.getProperty("flux.replayOutLog");
    if (prop == null || prop.isBlank()) {
      prop = System.getenv("FLUX_REPLAY_OUT_LOG");
    }
    return (prop != null && !prop.isBlank()) ? Path.of(prop.trim()) : null;
  }

  private static boolean shouldWriteSimWpilog() {
    String prop = System.getProperty("flux.simWriteWpilog", "true");
    return !"false".equalsIgnoreCase(prop.trim());
  }

  /**
   * Reads header metadata from a {@code .wpilog} file to determine whether it was recorded in
   * {@link Mode#SIM} (so replay attaches {@link CarpetSlipSim} only for simulated recordings, never
   * for real-robot logs).
   */
  public static boolean wasReplayLogRecordedInSim(Path replayPath) {
    if (replayPath == null || !Files.isRegularFile(replayPath)) {
      return false;
    }
    try {
      DataLogReader reader = new DataLogReader(replayPath.toString());
      if (!reader.isValid()) {
        return false;
      }
      int realMetaId = -1;
      int metaId = -1;
      String metaVal = null;
      int scanned = 0;
      for (DataLogRecord rec : reader) {
        if (++scanned > 2048) {
          break;
        }
        if (rec.isStart()) {
          String name = rec.getStartData().name;
          if ("/RealMetadata/RobotMode".equals(name)) {
            realMetaId = rec.getStartData().entry;
          } else if ("/Metadata/RobotMode".equals(name)) {
            metaId = rec.getStartData().entry;
          }
        } else if (!rec.isControl()) {
          int entry = rec.getEntry();
          if (entry == realMetaId) {
            return "SIM".equalsIgnoreCase(rec.getString().trim());
          }
          if (entry == metaId) {
            metaVal = rec.getString().trim();
          }
        }
      }
      return "SIM".equalsIgnoreCase(metaVal);
    } catch (IOException | RuntimeException ex) {
      return false;
    }
  }

  private static Path deriveDefaultReplayOutputPath(Path replayInput) {
    String name = replayInput.getFileName().toString();
    int dot = name.lastIndexOf('.');
    String stem = (dot > 0) ? name.substring(0, dot) : name;
    String ext = (dot > 0) ? name.substring(dot) : ".wpilog";
    Path parent = replayInput.getParent();
    return (parent != null) ? parent.resolve(stem + "_sim" + ext) : Path.of(stem + "_sim" + ext);
  }

  @Override
  public void robotInit() {
    // Keep CTRE .hoot auto-logging OFF (WPILOG-only to avoid flash/USB bloat).
    SignalLogger.enableAutoLogging(false);
    if (mode != Mode.REPLAY) {
      RobotController.setBrownoutVoltage(ROBORIO_BROWNOUT_VOLTAGE_V);
      LiveWindow.disableAllTelemetry();
      updateJoystickWarningSilence();
    }

    if (mode != Mode.REPLAY) {
      logDir = LogFileManager.getLogPath();
      activeLogDir = new File(logDir);
      logRetentionCapBytes = LogFileManager.resolveRetentionCapBytes(activeLogDir);
      preBootLogNames = LogFileManager.snapshotExistingLogNames(activeLogDir);
    } else {
      logDir = "REPLAY";
      activeLogDir = null;
      logRetentionCapBytes = 0L;
      preBootLogNames = Set.of();
    }
    bootTimestampIso = Instant.now().toString();
    Path deployDir = bootContext.deployDir();
    Path configDir = bootContext.configDir();
    deployedGitSha = LogFileManager.readDeployedGitSha(deployDir);
    FluxFig bootConfig = bootContext.bootConfig();
    boolean bootValid = bootContext.isValid();
    FluxFig.ActiveProfileDirective bootDirective =
        ConfigChangeWatchdog.readActiveProfileDirective(configDir);
    String reportedIdentity = bootContext.invalidIdentityTag() ? "UNKNOWN" : identity.name();
    String bootConfigChannel =
        bootConfig != null
            ? ConfigChangeWatchdog.resolveBootConfigChannel(bootDirective, bootConfig)
            : "INVALID";
    String bootConfigPreset =
        bootConfig != null
            ? ConfigChangeWatchdog.resolveBootConfigPreset(bootDirective, bootConfig)
            : "INVALID";
    String bootConfigSha = bootConfig != null ? bootConfig.getConfigSha256() : "INVALID";
    String bootProfile =
        bootContext.invalidIdentityTag()
            ? "UNKNOWN"
            : (bootConfig != null ? bootConfig.getActiveProfile() : identity.name());
    String bootVersion = bootConfig != null ? bootConfig.getEffectiveVersion() : "INVALID";

    // Record all immutable boot metadata BEFORE Logger.start() so WPILOG headers capture it.
    Logger.recordMetadata("RobotMode", mode.name());
    Logger.recordMetadata(
        "LogDirectory", LogFileManager.sanitizeLogDirectoryForMetadata(logDir, mode == Mode.REAL));
    Logger.recordMetadata("GitSHA", deployedGitSha);
    Logger.recordMetadata("RobotIdentity", reportedIdentity);
    Logger.recordMetadata("RobotIdentitySource", bootContext.identitySource());
    Logger.recordMetadata("ConfigSHA256", bootConfigSha);
    Logger.recordMetadata("ConfigValid", Boolean.toString(bootValid));
    Logger.recordMetadata("FluxFigProfile", bootProfile);
    Logger.recordMetadata("FluxFigVersion", bootVersion);
    Logger.recordMetadata("ConfigChannel", bootConfigChannel);
    Logger.recordMetadata("ConfigPreset", bootConfigPreset);

    if (!loggerStarted) {
      switch (mode) {
        case REAL -> {
          Logger.addDataReceiver(new WPILOGWriter(logDir));
          Logger.addDataReceiver(new NT4Publisher());
        }
        case SIM -> {
          Logger.addDataReceiver(new NT4Publisher());
          if (shouldWriteSimWpilog()) {
            Logger.addDataReceiver(new WPILOGWriter(logDir));
          }
        }
        case REPLAY -> {
          setUseTiming(false);
          Logger.setReplaySource(new WPILOGReader(replayLogPath.toString()));
          if (!"false".equalsIgnoreCase(System.getProperty("flux.replayWriteOutput", "true"))) {
            Path outLog =
                (replayOutputPath != null)
                    ? replayOutputPath
                    : deriveDefaultReplayOutputPath(replayLogPath);
            Logger.addDataReceiver(new WPILOGWriter(outLog.toString()));
          }
        }
      }
      Logger.start();
      loggerStarted = true;
    }

    if (mode != Mode.REPLAY) {
      LoggedPowerDistribution.getInstance();
    }

    String bootErrorSummary = bootValid ? "" : formatBootErrorSummary();
    if (bootValid) {
      robotContainer = new RobotContainer(identity, configDir, bootConfig, mode);
      robotContainer.getDrive().setLoopPeriodSeconds(getPeriod());
      if (mode == Mode.REPLAY && wasReplayLogRecordedInSim(replayLogPath)) {
        // Attach CarpetSlipSim only when replaying a SIM recording so Drive/Setpoints match SIM
        // without altering replay of real-robot logs (RS-24).
        SwerveConfig swerveConfig =
            SwerveConfig.fromFluxFig(bootConfig, bootConfig.getActiveProfile());
        robotContainer
            .getDrive()
            .setCarpetSlipSim(
                CarpetSlipSim.fromSwerveConfig(
                    swerveConfig, RobotIoFactory.DEFAULT_SIM_CARPET_COF));
      }
    } else {
      robotContainer = null;
      DriverStation.reportError(bootErrorSummary, false);
    }

    motionAllowedAtBoot =
        bootValid && robotContainer != null && !robotContainer.getDrive().isInhibited();
    motionLockoutReason =
        !bootValid
            ? bootErrorSummary
            : (robotContainer != null
                ? robotContainer.getMotionLockoutReason()
                : "Robot container failed to initialize");
    lastEnableLockoutError = "";

    Logger.recordOutput("Robot/Identity", reportedIdentity);
    Logger.recordOutput("Robot/IdentitySource", bootContext.identitySource());
    Logger.recordOutput("Robot/MotionAllowedAtBoot", motionAllowedAtBoot);
    Logger.recordOutput("Robot/MotionLockoutReason", motionLockoutReason);
    Logger.recordOutput("FluxFig/ConfigValid", bootValid);
    Logger.recordOutput("FluxFig/ConfigValidationError", bootErrorSummary);
    Logger.recordOutput("Phoenix/CanConfigFailures", PhoenixUtil.getFailedConfigCallCount());
    Logger.recordOutput("Phoenix/CanConfigSkipped", PhoenixUtil.getSkippedConfigCallCount());
    Logger.recordOutput("Phoenix/CanConfigFirstFailure", PhoenixUtil.getFirstFailureMessage());

    if (mode == Mode.REAL && RobotBase.isReal()) {
      Threads.setCurrentThreadPriority(true, MAIN_THREAD_RT_PRIORITY);
      Logger.recordOutput("Robot/MainThreadPriority", Threads.getCurrentThreadPriority());
    }

    if (mode != Mode.REPLAY && !Logger.hasReplaySource()) {
      if (robotContainer != null) {
        robotContainer.warmupBeforeCompetitionLoop();
        refreshRunMetaJson();
      }
      writeRobotStateHeartbeat(true);
    }
  }

  private void updateJoystickWarningSilence() {
    boolean silence = !DriverStation.isFMSAttached();
    if (lastJoystickWarningSilenced == null
        || lastJoystickWarningSilenced.booleanValue() != silence) {
      DriverStation.silenceJoystickConnectionWarning(silence);
      lastJoystickWarningSilenced = silence;
    }
  }

  private void writeRobotStateHeartbeat(boolean force) {
    writeRobotStateHeartbeat(force, Timer.getFPGATimestamp(), System.currentTimeMillis());
  }

  /**
   * Writes atomic {@code /tmp/flux-robot-state} paced by monotonic FPGA time so backward RTC steps
   * never freeze the heartbeat, while still stamping wall-clock {@code EPOCH_MS}.
   */
  public void writeRobotStateHeartbeat(boolean force, double fpgaTimestampSec, long wallEpochMs) {
    boolean enabled = DriverStation.isEnabled();
    boolean fms = DriverStation.isFMSAttached();
    double elapsedFpgaSec = fpgaTimestampSec - lastHeartbeatAttemptFpgaSec;
    double intervalSec =
        (heartbeatFailureCount > 0 && !lastHeartbeatOk)
            ? ROBOT_STATE_HEARTBEAT_FAILURE_BACKOFF_SEC
            : ROBOT_STATE_HEARTBEAT_INTERVAL_SEC;
    if (!force
        && enabled == lastHeartbeatEnabled
        && fms == lastHeartbeatFms
        && elapsedFpgaSec >= 0.0
        && elapsedFpgaSec < intervalSec) {
      return;
    }
    lastHeartbeatAttemptFpgaSec = fpgaTimestampSec;
    lastHeartbeatEnabled = enabled;
    lastHeartbeatFms = fms;
    try {
      LogFileManager.writeRobotStateFile(
          robotStateFile,
          enabled,
          fms,
          wallEpochMs,
          (identity != null && !bootContext.invalidIdentityTag()) ? identity.name() : "UNKNOWN",
          ProcessHandle.current().pid());
      lastHeartbeatOk = true;
      lastHeartbeatError = "";
    } catch (IOException ex) {
      heartbeatFailureCount++;
      lastHeartbeatOk = false;
      String errSummary =
          ex.getClass().getSimpleName()
              + ": "
              + (ex.getMessage() != null ? ex.getMessage() : "(no message)");
      if (!heartbeatWarned || !errSummary.equals(lastHeartbeatError)) {
        heartbeatWarned = true;
        lastHeartbeatError = errSummary;
        Path parent = robotStateFile.getParent();
        String parentInfo =
            (parent != null)
                ? " (parent="
                    + parent
                    + " dir="
                    + Files.isDirectory(parent)
                    + " link="
                    + Files.isSymbolicLink(parent)
                    + " writable="
                    + Files.isWritable(parent)
                    + ")"
                : "";
        DriverStation.reportWarning(
            "Robot: failed to write heartbeat " + robotStateFile + parentInfo + ": " + errSummary,
            false);
      }
    }
    if (loggerStarted) {
      Logger.recordOutput("Robot/HeartbeatOk", lastHeartbeatOk);
      Logger.recordOutput("Robot/HeartbeatFailureCount", heartbeatFailureCount);
      Logger.recordOutput("Robot/HeartbeatLastError", lastHeartbeatError);
    }
  }

  private void refreshRunMetaJson() {
    if (mode == Mode.REPLAY || logDir == null || identity == null || robotContainer == null) {
      return;
    }
    try {
      LogFileManager.writeRunMetaJson(
          Path.of(logDir),
          identity.name(),
          robotContainer.getFluxFig().getActiveProfile(),
          robotContainer.getBootConfigSha256(),
          robotContainer.getBatteryMonitor().getResolvedBatteryName(),
          RobotContainer.parseLoopPeriodMs(robotContainer.getFluxFig()),
          deployedGitSha,
          bootTimestampIso,
          robotContainer.getBootConfigChannel(),
          robotContainer.getBootConfigPreset());
    } catch (IOException ex) {
      DriverStation.reportWarning(
          "Robot: failed to write run-meta.json: " + ex.getMessage(), false);
    }
  }

  @Override
  public void robotPeriodic() {
    double loopStartSec = Timer.getFPGATimestamp();
    LoggedTracer.reset();
    if (mode != Mode.REPLAY) {
      updateJoystickWarningSilence();
      writeRobotStateHeartbeat(false);
    }
    if (mode != Mode.REPLAY && !Logger.hasReplaySource()) {
      PhoenixSignals.refreshAll();
    }
    LoggedTracer.trace("PhoenixSignals");
    if (robotContainer != null) {
      robotContainer.updateVisionOrientation();
    }
    CommandScheduler.getInstance().run();
    LoggedTracer.trace("CommandScheduler");
    if (robotContainer != null) {
      robotContainer.periodicUpdate();
      LoggedTracer.trace("RobotContainer");
    }
    Logger.recordOutput(
        "Performance/TotalLoopMs", (Timer.getFPGATimestamp() - loopStartSec) * 1000.0);
  }

  @Override
  public void disabledInit() {
    // Cancel every active command BEFORE cutting drive outputs because IterativeRobotBase runs
    // disabledInit() ahead of robotPeriodic() -> CommandScheduler.run().
    CommandScheduler.getInstance().cancelAll();
    testCommand = null;
    autonomousCommand = null;
    if (mode != Mode.REPLAY) {
      writeRobotStateHeartbeat(true);
    }
    if (robotContainer != null) {
      robotContainer.stopDrive();
      robotContainer.resetSuperstructureToIdle();
      robotContainer.onDisabledInit();
      refreshRunMetaJson();
    }
  }

  @Override
  public void disabledPeriodic() {
    if (robotContainer != null) {
      robotContainer.disabledPeriodic();
    }
    if (mode != Mode.REPLAY && activeLogDir != null) {
      try {
        LogFileManager.pruneIfNeeded(
            activeLogDir, logRetentionCapBytes, preBootLogNames, Timer.getFPGATimestamp());
      } catch (RuntimeException ex) {
        DriverStation.reportWarning("Robot: periodic log prune failed: " + ex.getMessage(), false);
      }
    }
  }

  @Override
  public void autonomousInit() {
    if (mode != Mode.REPLAY) {
      writeRobotStateHeartbeat(true);
    }
    if (testCommand != null) {
      testCommand.cancel();
      testCommand = null;
    }
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
    if (robotContainer != null) {
      robotContainer.resetSuperstructureToIdle();
      if (!reportMotionLockoutIfBlocked("Autonomous")) {
        autonomousCommand = robotContainer.getAutonomousCommand();
        if (autonomousCommand != null) {
          CommandScheduler.getInstance().schedule(autonomousCommand);
        }
      }
    } else if (!bootContext.isValid()) {
      reportMotionLockoutIfBlocked("Autonomous");
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    if (mode != Mode.REPLAY) {
      writeRobotStateHeartbeat(true);
    }
    if (testCommand != null) {
      testCommand.cancel();
      testCommand = null;
    }
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
      autonomousCommand = null;
    }
    if (robotContainer != null) {
      robotContainer.resetSuperstructureToIdle();
      reportMotionLockoutIfBlocked("Teleop");
    } else if (!bootContext.isValid()) {
      reportMotionLockoutIfBlocked("Teleop");
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
      autonomousCommand = null;
    }
    if (testCommand != null) {
      testCommand.cancel();
      testCommand = null;
    }
    if (robotContainer != null) {
      robotContainer.resetSuperstructureToIdle();
      if (!reportMotionLockoutIfBlocked("Test")) {
        testCommand = robotContainer.getSelectedPitTestCommand();
        if (testCommand != null) {
          CommandScheduler.getInstance().schedule(testCommand);
        }
      }
    } else if (!bootContext.isValid()) {
      reportMotionLockoutIfBlocked("Test");
    }
    if (mode != Mode.REPLAY) {
      writeRobotStateHeartbeat(true);
    }
  }

  private boolean reportMotionLockoutIfBlocked(String phase) {
    boolean inhibited = robotContainer != null && robotContainer.getDrive().isInhibited();
    if (!bootContext.isValid() || robotContainer == null || inhibited) {
      String detail =
          !bootContext.isValid()
              ? formatBootErrorSummary()
              : (robotContainer != null
                  ? robotContainer.getMotionLockoutReason()
                  : motionLockoutReason);
      if (detail == null || detail.isBlank()) {
        detail = "critical motor or sensor configuration failed";
      }
      String msg =
          !bootContext.isValid()
              ? detail
              : (phase + " blocked: " + detail + ". Repair and restart while disabled.");
      lastEnableLockoutError = msg;
      DriverStation.reportError(msg, false);
      return true;
    }
    lastEnableLockoutError = "";
    return false;
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void simulationPeriodic() {}

  @Override
  public void close() {
    if (robotContainer != null) {
      robotContainer.close();
    }
    Logger.end();
    if (mode != Mode.REPLAY) {
      try {
        Files.deleteIfExists(robotStateFile);
      } catch (IOException ex) {
        DriverStation.reportWarning(
            "Robot: failed to remove heartbeat " + robotStateFile + ": " + ex.getMessage(), false);
      }
    }
    super.close();
  }

  public Mode getMode() {
    return mode;
  }

  public RobotContainer getRobotContainer() {
    return robotContainer;
  }

  public Path getRobotStateFile() {
    return robotStateFile;
  }

  public boolean isLastHeartbeatOk() {
    return lastHeartbeatOk;
  }

  public int getHeartbeatFailureCount() {
    return heartbeatFailureCount;
  }

  public String getLastHeartbeatError() {
    return lastHeartbeatError;
  }

  private String formatBootErrorSummary() {
    return "BOOT VALIDATION FAILED — robot held in safe no-drive state (0 motors configured): "
        + String.join("; ", bootContext.bootErrors());
  }

  public boolean isMotionAllowedAtBoot() {
    return motionAllowedAtBoot;
  }

  public String getMotionLockoutReason() {
    return motionLockoutReason;
  }

  public String getLastEnableLockoutError() {
    return lastEnableLockoutError;
  }

  public boolean isBootConfigValid() {
    return bootContext.isValid();
  }

  public List<String> getBootValidationErrors() {
    return bootContext.bootErrors();
  }

  public String getLogDir() {
    return logDir;
  }
}
