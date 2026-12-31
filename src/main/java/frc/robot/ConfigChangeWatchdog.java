package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.drive.SwerveConfig;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.ActiveProfileDirective;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;

/**
 * Boot configuration loader and disk-change watchdog for {@link FluxFig}: preserves valid {@code
 * active-profile.txt} overlays whose base profile matches {@link RobotIdentity}, rejects mismatched
 * directives loudly, tracks immutable boot config metadata/fingerprints, and avoids heavy
 * synchronous disk scans on {@code disabledInit()}.
 */
public class ConfigChangeWatchdog {

  public static final int CONFIG_DISK_POLL_INTERVAL_LOOPS = 100;

  /** Required real-superstructure mechanism rows when ghost mode is disabled ({@code RR-08}). */
  public static final List<String> REQUIRED_REAL_MECHANISMS =
      List.of("Intake", "Tilter", "Indexer", "Feeder", "Shooter", "Hood");

  private static final java.util.concurrent.atomic.AtomicInteger bootFallbackErrorCount =
      new java.util.concurrent.atomic.AtomicInteger();

  private final Path configDir;
  private final String bootConfigSha256;
  private final String bootEffectiveVersion;
  private final String bootEffectiveSnapshot;
  private final String bootConfigChannel;
  private final String bootConfigPreset;
  private final long bootDiskFingerprint;

  private boolean restartRequired = false;
  // Start at 1 so disabledInit() / tick 0 never performs a synchronous directory scan on the loop.
  private int disabledPollCounter = 1;

  public ConfigChangeWatchdog(Path configDir, FluxFig bootConfig) {
    this.configDir = configDir;
    ActiveProfileDirective bootDirective = readActiveProfileDirective(configDir);
    this.bootConfigChannel = resolveBootConfigChannel(bootDirective, bootConfig);
    this.bootConfigPreset = resolveBootConfigPreset(bootDirective, bootConfig);
    this.bootConfigSha256 = bootConfig.getConfigSha256();
    this.bootEffectiveVersion = bootConfig.getEffectiveVersion();
    this.bootEffectiveSnapshot = bootConfig.getEffectiveSnapshot();
    this.bootDiskFingerprint = computeConfigDiskFingerprint(configDir);
  }

  /**
   * Loads boot {@link FluxFig} while preserving valid {@code active-profile.txt} overlays (e.g.,
   * {@code FUEL:snappy} or {@code mode=TUNING}) when the directive's base profile matches {@code
   * identity}, and rejecting mismatched base-profile directives cleanly.
   */
  public static FluxFig loadBootConfig(Path configDir, RobotIdentity identity) {
    RobotIdentity safeId = (identity != null) ? identity : RobotIdentity.DEFAULT_FALLBACK;
    ActiveProfileDirective directive = readActiveProfileDirective(configDir);
    if (directive != null && directive.profile() != null && !directive.profile().isBlank()) {
      String rawProfile = directive.profile().trim();
      String baseProfile = extractBaseProfile(rawProfile);
      if (baseProfile.equalsIgnoreCase(safeId.name())) {
        try {
          return FluxFig.load(configDir);
        } catch (RuntimeException ex) {
          bootFallbackErrorCount.incrementAndGet();
          DriverStation.reportError(
              "ConfigChangeWatchdog: failed to apply active-profile.txt directive '"
                  + rawProfile
                  + "' ("
                  + ex.getMessage()
                  + "); falling back to base identity '"
                  + safeId.name()
                  + "'.",
              false);
          return FluxFig.loadBaseProfileIgnoringDirective(configDir, safeId.name());
        }
      } else {
        bootFallbackErrorCount.incrementAndGet();
        DriverStation.reportError(
            "ConfigChangeWatchdog: rejecting active-profile.txt directive '"
                + rawProfile
                + "' because base profile '"
                + baseProfile
                + "' does not match detected RobotIdentity '"
                + safeId.name()
                + "'; falling back to base identity.",
            false);
        return FluxFig.loadBaseProfileIgnoringDirective(configDir, safeId.name());
      }
    }
    try {
      return FluxFig.load(configDir, safeId.name());
    } catch (RuntimeException ex) {
      bootFallbackErrorCount.incrementAndGet();
      DriverStation.reportError(
          "ConfigChangeWatchdog: failed to load config with active-profile.txt ("
              + ex.getMessage()
              + "); falling back to base identity '"
              + safeId.name()
              + "'.",
          false);
      return FluxFig.loadBaseProfileIgnoringDirective(configDir, safeId.name());
    }
  }

  /**
   * Runs {@link FluxFig#validateStrict()} and verifies the booting robot's own four {@code
   * swerve_modules.csv} corner rows and {@code SwerveDriveFL} template exist so deleted robot
   * blocks cannot slip past per-present-robot checks.
   */
  public static List<String> validateBootConfig(FluxFig config, RobotIdentity identity) {
    if (config == null) {
      return List.of("FluxFig boot config failed to load (null)");
    }
    RobotIdentity safeId = (identity != null) ? identity : RobotIdentity.DEFAULT_FALLBACK;
    List<String> errors = new ArrayList<>(config.validateStrict());
    Set<String> foundCorners = new LinkedHashSet<>();
    for (Map<String, String> row : config.getTable("swerve_modules")) {
      if (safeId.name().equalsIgnoreCase(row.getOrDefault("robot", "").trim())) {
        foundCorners.add(row.getOrDefault("corner", "").trim().toUpperCase(Locale.ROOT));
      }
    }
    if (foundCorners.isEmpty()) {
      errors.add(
          "swerve_modules.csv [robot "
              + safeId.name()
              + "]: missing all 4 required swerve corner rows (FL, FR, BL, BR)");
    }
    if (!config.hasMechanismSpec(safeId.name(), "SwerveDriveFL")) {
      String msg =
          "mechanisms.csv [robot "
              + safeId.name()
              + "]: missing required swerve drive template 'SwerveDriveFL'";
      if (!errors.contains(msg)) {
        errors.add(msg);
      }
    }
    boolean simMissingMechs = false;
    if (config.hasParameter("simulateMissingMechanisms")) {
      try {
        simMissingMechs =
            "true".equalsIgnoreCase(config.getString("simulateMissingMechanisms").trim());
      } catch (RuntimeException ignored) {
        simMissingMechs = false;
      }
    }
    boolean ghostSuperstructure =
        simMissingMechs || safeId == RobotIdentity.CORAL || safeId == RobotIdentity.CHASSIS_3;
    if (!ghostSuperstructure) {
      String activeProfile =
          (config.getActiveProfile() != null && !config.getActiveProfile().isBlank())
              ? config.getActiveProfile()
              : safeId.name();
      String mechProfile = (safeId == RobotIdentity.FUEL) ? activeProfile : "FUEL";
      for (String mech : REQUIRED_REAL_MECHANISMS) {
        if (!config.hasMechanismSpec(mechProfile, mech)) {
          String msg =
              "mechanisms.csv [robot "
                  + mechProfile
                  + "]: missing required real mechanism row '"
                  + mech
                  + "'";
          if (!errors.contains(msg)) {
            errors.add(msg);
          }
        }
      }
    }
    if (errors.isEmpty()) {
      String profile =
          (config.getActiveProfile() != null && !config.getActiveProfile().isBlank())
              ? config.getActiveProfile()
              : safeId.name();
      try {
        SwerveConfig.fromFluxFig(config, profile);
      } catch (RuntimeException ex) {
        errors.add("SwerveConfig: " + ex.getMessage());
      }
    }
    return List.copyOf(errors);
  }

  /** Returns the cumulative count of boot-time directive fallback errors reported since launch. */
  public static int getBootFallbackErrorCount() {
    return bootFallbackErrorCount.get();
  }

  public static String extractBaseProfile(String profile) {
    if (profile == null) {
      return "";
    }
    int colonIdx = profile.indexOf(':');
    return (colonIdx >= 0) ? profile.substring(0, colonIdx).trim() : profile.trim();
  }

  /**
   * Throttled disabled-mode poll: avoids synchronous disk scans when {@code allowDiskPoll} is false
   * (such as {@code disabledInit()}), checking the config directory every 100 loops off-FMS.
   */
  public void pollDisabled(boolean fmsAttached, boolean allowDiskPoll) {
    if (!fmsAttached && allowDiskPoll) {
      if (disabledPollCounter == 0) {
        checkConfigDiskChangeNow();
      }
      disabledPollCounter = (disabledPollCounter + 1) % CONFIG_DISK_POLL_INTERVAL_LOOPS;
    }
    recordBootTelemetry();
  }

  /** Checks disk configs against boot fingerprint without mutating active boot motor gains/SHA. */
  public boolean checkConfigDiskChangeNow() {
    long currentFingerprint = computeConfigDiskFingerprint(configDir);
    if (currentFingerprint != bootDiskFingerprint) {
      if (!restartRequired) {
        restartRequired = true;
        DriverStation.reportWarning(
            "FluxFig configs changed on disk; restart robot code (frcKillRobot.sh -t -r) to apply"
                + " updated motor gains/limits (still running boot ConfigSHA256="
                + bootConfigSha256
                + ").",
            false);
      }
      return true;
    }
    return false;
  }

  public void recordBootTelemetry() {
    Logger.recordOutput("FluxFig/BootConfigSHA256", bootConfigSha256);
    Logger.recordOutput("FluxFig/EffectiveVersion", bootEffectiveVersion);
    Logger.recordOutput("FluxFig/EffectiveSnapshot", bootEffectiveSnapshot);
    Logger.recordOutput("FluxFig/ConfigChannel", bootConfigChannel);
    Logger.recordOutput("FluxFig/ConfigPreset", bootConfigPreset);
    Logger.recordOutput("FluxFig/RestartRequired", restartRequired);
  }

  public boolean isRestartRequired() {
    return restartRequired;
  }

  public String getBootConfigSha256() {
    return bootConfigSha256;
  }

  public String getBootEffectiveVersion() {
    return bootEffectiveVersion;
  }

  public String getBootEffectiveSnapshot() {
    return bootEffectiveSnapshot;
  }

  public String getBootConfigChannel() {
    return bootConfigChannel;
  }

  public String getBootConfigPreset() {
    return bootConfigPreset;
  }

  public static ActiveProfileDirective readActiveProfileDirective(Path configDir) {
    if (configDir == null) {
      return null;
    }
    Path file = configDir.resolve(FluxFig.ACTIVE_PROFILE_FILE);
    if (!Files.isRegularFile(file)) {
      return null;
    }
    try {
      return FluxFig.parseActiveProfileDirective(Files.readString(file, StandardCharsets.UTF_8));
    } catch (IOException | RuntimeException ex) {
      DriverStation.reportWarning(
          "ConfigChangeWatchdog: failed to read "
              + FluxFig.ACTIVE_PROFILE_FILE
              + ": "
              + ex.getMessage(),
          false);
      return null;
    }
  }

  public static String resolveBootConfigChannel(ActiveProfileDirective directive, FluxFig config) {
    if (config != null && config.isDirectiveIgnored()) {
      return "STABLE";
    }
    if (directive != null && directive.channel() != null && !directive.channel().isBlank()) {
      return directive.channel().trim();
    }
    return (config != null && config.getMode() == FluxFig.Mode.TUNING) ? "EXPERIMENTAL" : "STABLE";
  }

  public static String resolveBootConfigPreset(ActiveProfileDirective directive, FluxFig config) {
    if (config != null && config.isDirectiveIgnored()) {
      return "STABLE";
    }
    if (directive != null && directive.preset() != null && !directive.preset().isBlank()) {
      return directive.preset().trim();
    }
    return (config != null && config.getMode() == FluxFig.Mode.TUNING) ? "live-tuning" : "STABLE";
  }

  /**
   * Parses {@code loopPeriodMs} safely, accepting integral doubles like {@code "20.0"} and falling
   * back to {@code 20 ms} with a warning on non-integral or invalid inputs.
   */
  public static int parseLoopPeriodMs(FluxFig config) {
    if (config == null || !config.hasParameter("loopPeriodMs")) {
      return 20;
    }
    String raw = "";
    try {
      raw = config.getString("loopPeriodMs").trim();
      int parsed = Integer.parseInt(raw);
      if (parsed >= 2 && parsed <= 1000) {
        return parsed;
      }
    } catch (NumberFormatException ignored) {
      try {
        double asDouble = Double.parseDouble(raw);
        if (Double.isFinite(asDouble)
            && asDouble >= 2.0
            && asDouble <= 1000.0
            && Math.abs(asDouble - Math.rint(asDouble)) < 1e-9) {
          return (int) Math.round(asDouble);
        }
      } catch (NumberFormatException doubleIgnored) {
      }
    } catch (Exception ignored) {
    }
    DriverStation.reportWarning(
        "Invalid FluxFig loopPeriodMs='" + raw + "'; falling back to 20 ms.", false);
    return 20;
  }

  static long computeConfigDiskFingerprint(Path dir) {
    if (dir == null || !Files.isDirectory(dir)) {
      return 0L;
    }
    long hash = 1125899906842597L;
    try (Stream<Path> s = Files.list(dir)) {
      for (Path p :
          s.filter(Files::isRegularFile)
              .filter(f -> {
                String n = f.getFileName().toString().toLowerCase(Locale.ROOT);
                return n.endsWith(".csv") || n.equals(FluxFig.ACTIVE_PROFILE_FILE);
              })
              .sorted(Comparator.comparing(f -> f.getFileName().toString()))
              .toList()) {
        hash = 31L * hash + p.getFileName().toString().hashCode();
        hash = 31L * hash + Files.getLastModifiedTime(p).toMillis();
        hash = 31L * hash + Files.size(p);
      }
    } catch (IOException ex) {
      DriverStation.reportWarning(
          "ConfigChangeWatchdog: failed to fingerprint config dir " + dir + ": " + ex.getMessage(),
          false);
    }
    return hash;
  }
}
