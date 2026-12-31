package frc.lib.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import frc.lib.fluxfig.FluxContracts;
import frc.lib.fluxfig.FluxJson;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.AtomicMoveNotSupportedException;
import java.nio.file.FileStore;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.time.Instant;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.LongSupplier;
import java.util.function.ToLongFunction;

/**
 * OS-agnostic AdvantageKit &amp; CTRE log storage manager ({@code /U/logs} -&gt; operating
 * directory {@code logs}), verifying that {@code /U} is a real mounted writable filesystem before
 * writing, recursively cleaning old {@code .wpilog} / {@code .hoot} files and empty directories,
 * and atomically writing {@link FluxContracts#RUN_META_FILENAME} and {@link
 * FluxContracts#ROBOT_STATE_HEARTBEAT_REMOTE_PATH}.
 */
public final class LogFileManager {
  public static final long MAX_EXTERNAL_STORAGE_BYTES = 500L * 1024 * 1024;
  public static final long MAX_INTERNAL_STORAGE_BYTES = 120L * 1024 * 1024;
  public static final double PERIODIC_PRUNE_INTERVAL_SEC = 60.0;
  public static final long MIN_VALID_RTC_EPOCH_MS = 1_735_689_600_000L;
  private static final String WRITE_PROBE_PREFIX = ".flux-rw-probe";
  private static final Path DEFAULT_USB_MOUNT = Path.of("/U");
  private static final Path DEFAULT_ROOT_PATH = Path.of("/");
  private static final Path PROC_MOUNTS = Path.of("/proc/mounts");
  private static final AtomicLong LAST_PERIODIC_PRUNE_BITS =
      new AtomicLong(Double.doubleToRawLongBits(Double.NEGATIVE_INFINITY));

  private LogFileManager() {}

  /**
   * Resolves {@code /U/logs} only if {@code /U} is an actually mounted, writable filesystem (never
   * writing to an unmounted root-flash {@code /U} stub or read-only remounted FAT32 stick), else
   * falls back to {@code <operatingDir>/logs} with the internal-flash {@code 120 MB} retention cap.
   */
  public static String getLogPath() {
    String overrideDir = System.getProperty("flux.logDir");
    if (overrideDir != null && !overrideDir.isBlank()) {
      return getLogPath(new File(overrideDir.trim()), MAX_INTERNAL_STORAGE_BYTES);
    }
    return resolveLogPath(
        DEFAULT_USB_MOUNT,
        DEFAULT_ROOT_PATH,
        PROC_MOUNTS,
        new File(Filesystem.getOperatingDirectory(), "logs"));
  }

  /**
   * Sanitizes a log directory string before recording it into AdvantageKit WPILOG metadata so
   * desktop simulations never leak absolute developer workstation paths or usernames.
   */
  public static String sanitizeLogDirectoryForMetadata(String logDir, boolean isRealRobot) {
    if (logDir == null || logDir.isBlank()) {
      return isRealRobot ? "/home/lvuser/logs" : "SIM/logs";
    }
    String trimmed = logDir.trim();
    if ("REPLAY".equalsIgnoreCase(trimmed)) {
      return "REPLAY";
    }
    if (isRealRobot) {
      return trimmed;
    }
    Path p = Path.of(trimmed);
    Path fileName = p.getFileName();
    String leaf =
        (fileName != null && !fileName.toString().isBlank()) ? fileName.toString() : "logs";
    return "SIM/" + leaf;
  }

  /**
   * Deterministic log-path resolver applying {@link #MAX_EXTERNAL_STORAGE_BYTES} on mounted
   * writable USB storage and {@link #MAX_INTERNAL_STORAGE_BYTES} on internal roboRIO flash.
   */
  public static String resolveLogPath(
      Path usbMount, Path rootPath, Path procMountsPath, File internalLogsDir) {
    if (isMountedWritableDirectory(usbMount, rootPath, procMountsPath)) {
      File usbLogsDir = usbMount.resolve("logs").toFile();
      if (ensureWritableDirectory(usbLogsDir)) {
        return getLogPath(usbLogsDir, MAX_EXTERNAL_STORAGE_BYTES);
      }
    }
    return getLogPath(internalLogsDir, MAX_INTERNAL_STORAGE_BYTES);
  }

  /**
   * Returns true only when {@code mountPoint} is an existing writable directory backed by a
   * separate mounted filesystem (either a distinct {@link FileStore} from {@code rootPath} or an
   * active read-write entry in {@code /proc/mounts}) and passes a real temp-file write/delete
   * probe.
   */
  public static boolean isMountedWritableDirectory(Path mountPoint, Path rootPath) {
    return isMountedWritableDirectory(mountPoint, rootPath, PROC_MOUNTS);
  }

  /** Deterministic overload allowing explicit mount table paths in unit tests. */
  public static boolean isMountedWritableDirectory(
      Path mountPoint, Path rootPath, Path procMountsPath) {
    if (mountPoint == null || !Files.isDirectory(mountPoint) || !Files.isWritable(mountPoint)) {
      return false;
    }
    try {
      Path realMount = mountPoint.toRealPath();
      if (!Files.isDirectory(realMount) || !Files.isWritable(realMount)) {
        return false;
      }
      boolean isSeparateMount =
          isListedInProcMounts(realMount, procMountsPath)
              || isListedInProcMounts(mountPoint.toAbsolutePath().normalize(), procMountsPath);
      if (!isSeparateMount && rootPath != null && Files.exists(rootPath)) {
        FileStore mountStore = Files.getFileStore(realMount);
        FileStore rootStore = Files.getFileStore(rootPath.toRealPath());
        isSeparateMount = !mountStore.equals(rootStore);
      }
      return isSeparateMount && probeDirectoryWritable(realMount);
    } catch (IOException e) {
      DriverStation.reportWarning(
          "LogFileManager: mount probe failed for " + mountPoint + ": " + e.getMessage(), false);
      return false;
    }
  }

  static boolean isListedInProcMounts(Path targetPath, Path procMountsPath) {
    if (targetPath == null || procMountsPath == null || !Files.isRegularFile(procMountsPath)) {
      return false;
    }
    String expected = targetPath.toString();
    try {
      for (String line : Files.readAllLines(procMountsPath, StandardCharsets.UTF_8)) {
        String trimmed = line.trim();
        if (trimmed.isEmpty()) {
          continue;
        }
        String[] parts = trimmed.split("\\s+");
        if (parts.length >= 2 && expected.equals(parts[1])) {
          if (parts.length >= 4 && hasReadOnlyMountOption(parts[3])) {
            return false;
          }
          return true;
        }
      }
    } catch (IOException e) {
      DriverStation.reportWarning(
          "LogFileManager: unable to read mount table " + procMountsPath + ": " + e.getMessage(),
          false);
    }
    return false;
  }

  private static boolean hasReadOnlyMountOption(String optionsField) {
    for (String opt : optionsField.split(",")) {
      if ("ro".equals(opt.trim())) {
        return true;
      }
    }
    return false;
  }

  /** Verifies real filesystem writability via a temp-file create/write/delete probe. */
  public static boolean probeDirectoryWritable(Path dir) {
    if (dir == null || !Files.isDirectory(dir)) {
      return false;
    }
    Path probe =
        dir.resolve(
            WRITE_PROBE_PREFIX + "." + ProcessHandle.current().pid() + "." + System.nanoTime());
    try {
      Files.write(probe, new byte[] {0x46});
      return true;
    } catch (IOException | SecurityException e) {
      return false;
    } finally {
      try {
        Files.deleteIfExists(probe);
      } catch (IOException | SecurityException e) {
        DriverStation.reportWarning(
            "LogFileManager: failed to delete write probe "
                + probe.getFileName()
                + ": "
                + e.getMessage(),
            false);
      }
    }
  }

  private static boolean ensureWritableDirectory(File dir) {
    if (dir == null) {
      return false;
    }
    if (!dir.exists() && !dir.mkdirs()) {
      return false;
    }
    return dir.isDirectory() && probeDirectoryWritable(dir.toPath());
  }

  public static String getLogPath(File logDir, long maxBytes) {
    if (!logDir.exists()) {
      logDir.mkdirs();
    }
    cleanOldLogs(logDir, maxBytes);
    return logDir.getAbsolutePath();
  }

  /**
   * Writes per-run {@link FluxContracts#RUN_META_FILENAME} inside the active log directory for
   * FluxTray/FluxProcessor.
   */
  public static Path writeRunMetaJson(
      Path logDir,
      String robotId,
      String profile,
      String configSha256,
      String batteryName,
      int loopPeriodMs)
      throws IOException {
    return writeRunMetaJson(
        logDir,
        robotId,
        profile,
        configSha256,
        batteryName,
        loopPeriodMs,
        readDeployedGitSha(Filesystem.getDeployDirectory().toPath()),
        Instant.now().toString());
  }

  /**
   * Atomically writes per-run {@code run-meta.json} summary including deployed {@code gitSha} and
   * stable {@code bootTimestampIso}.
   */
  public static Path writeRunMetaJson(
      Path logDir,
      String robotId,
      String profile,
      String configSha256,
      String batteryName,
      int loopPeriodMs,
      String gitSha,
      String bootTimestampIso)
      throws IOException {
    return writeRunMetaJson(
        logDir,
        robotId,
        profile,
        configSha256,
        batteryName,
        loopPeriodMs,
        gitSha,
        bootTimestampIso,
        "STABLE",
        "STABLE");
  }

  /**
   * Atomically writes per-run {@code run-meta.json} summary serialized via {@link
   * FluxContracts.RunMeta} so schema and escaping stay 100% contract-locked with FluxTray and
   * FluxProcessor.
   */
  public static Path writeRunMetaJson(
      Path logDir,
      String robotId,
      String profile,
      String configSha256,
      String batteryName,
      int loopPeriodMs,
      String gitSha,
      String bootTimestampIso,
      String configChannel,
      String configPreset)
      throws IOException {
    if (logDir != null && !Files.isDirectory(logDir)) {
      Files.createDirectories(logDir);
    }
    Path metaFile = logDir.resolve(FluxContracts.RUN_META_FILENAME);
    String safeRobotId = (robotId != null && !robotId.isBlank()) ? robotId.trim() : "UNKNOWN";
    String safeProfile = (profile != null && !profile.isBlank()) ? profile.trim() : safeRobotId;
    String safeConfigSha =
        (configSha256 != null && !configSha256.isBlank()) ? configSha256.trim() : "00000000";
    String effectiveGitSha = (gitSha != null && !gitSha.isBlank()) ? gitSha.trim() : "unknown";
    String effectiveChannel =
        (configChannel != null && !configChannel.isBlank()) ? configChannel.trim() : "STABLE";
    String effectivePreset =
        (configPreset != null && !configPreset.isBlank()) ? configPreset.trim() : "STABLE";
    String safeBattery = (batteryName != null && !batteryName.isBlank()) ? batteryName.trim() : "";
    int safeLoopPeriodMs = Math.max(2, loopPeriodMs);

    FluxContracts.RunMeta runMeta =
        new FluxContracts.RunMeta(
            safeRobotId,
            safeProfile,
            safeConfigSha,
            effectiveGitSha,
            effectiveChannel,
            effectivePreset,
            safeLoopPeriodMs,
            safeBattery,
            safeBattery,
            "",
            FluxContracts.SOURCE_ROBOT,
            FluxContracts.SOURCE_ROBOT);
    writeStringAtomically(metaFile, runMeta.toJson());
    return metaFile;
  }

  /**
   * Atomically writes the robot-side lockout heartbeat file ({@link
   * FluxContracts#ROBOT_STATE_HEARTBEAT_REMOTE_PATH}) formatted via {@link
   * FluxContracts.RobotStateHeartbeat#formatWithPid(long)}.
   */
  public static Path writeRobotStateFile(
      Path stateFile, boolean enabled, boolean fmsAttached, long epochMs, String robotId, long pid)
      throws IOException {
    return writeRobotStateFile(
        stateFile,
        enabled,
        fmsAttached,
        epochMs,
        Math.max(0L, System.nanoTime() / 1_000_000L),
        robotId,
        pid);
  }

  /** Deterministic overload allowing explicit monotonic milliseconds in tests. */
  public static Path writeRobotStateFile(
      Path stateFile,
      boolean enabled,
      boolean fmsAttached,
      long epochMs,
      long monoMs,
      String robotId,
      long pid)
      throws IOException {
    Path parent = stateFile.getParent();
    if (parent != null && !Files.isDirectory(parent)) {
      Files.createDirectories(parent);
    }
    String state = fmsAttached ? "FMS" : (enabled ? "ENABLED" : "DISABLED");
    String safeRobotId = (robotId != null && !robotId.isBlank()) ? robotId.trim() : "UNKNOWN";
    FluxContracts.RobotStateHeartbeat heartbeat =
        new FluxContracts.RobotStateHeartbeat(
            state, enabled, fmsAttached, epochMs, Math.max(0L, monoMs), safeRobotId);
    writeStringAtomically(stateFile, heartbeat.formatWithPid(pid));
    return stateFile;
  }

  private static void writeStringAtomically(Path target, String content) throws IOException {
    Path parent = target.getParent();
    String tmpName = "." + target.getFileName() + "." + ProcessHandle.current().pid() + ".tmp";
    Path tmpFile = (parent != null) ? parent.resolve(tmpName) : Path.of(tmpName);
    boolean moved = false;
    try {
      Files.writeString(tmpFile, content, StandardCharsets.UTF_8);
      try {
        Files.move(
            tmpFile, target, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
      } catch (AtomicMoveNotSupportedException e) {
        Files.move(tmpFile, target, StandardCopyOption.REPLACE_EXISTING);
      }
      moved = true;
    } finally {
      if (!moved) {
        try {
          Files.deleteIfExists(tmpFile);
        } catch (IOException ignored) {
        }
      }
    }
  }

  /**
   * Reads {@code gitSha} from {@code <deployDir>/deploy-stamp.json} via {@link FluxJson} if
   * present, else returns {@code "unknown"}.
   */
  public static String readDeployedGitSha(Path deployDir) {
    if (deployDir == null) {
      return "unknown";
    }
    Path stampFile = deployDir.resolve(FluxContracts.DEPLOY_STAMP_FILENAME);
    if (!Files.isRegularFile(stampFile)) {
      return "unknown";
    }
    try {
      String raw = Files.readString(stampFile, StandardCharsets.UTF_8);
      Map<String, String> parsed = FluxJson.parseFlatObject(raw);
      String val = FluxJson.optionalString(parsed, "gitSha", "unknown").trim();
      return val.isEmpty() ? "unknown" : val;
    } catch (IOException | IllegalArgumentException e) {
      DriverStation.reportWarning(
          "LogFileManager: failed to read "
              + FluxContracts.DEPLOY_STAMP_FILENAME
              + ": "
              + e.getMessage(),
          false);
    }
    return "unknown";
  }

  /**
   * Recursively deletes oldest {@code .wpilog} and {@code .hoot} files until total size &lt;=
   * maxBytes, then prunes empty subdirectories left behind.
   */
  public static void cleanOldLogs(File logDir, long maxBytes) {
    cleanOldLogs(logDir, maxBytes, null);
  }

  /**
   * Snapshots normalized path keys of pre-existing {@code .wpilog} / {@code .hoot} files in {@code
   * logDir} before {@code WPILOGWriter} opens the current boot's log so live session logs stay
   * identifiable even when the roboRIO RTC is stuck at 1970.
   */
  public static Set<String> snapshotExistingLogNames(File logDir) {
    if (logDir == null || !logDir.isDirectory()) {
      return Set.of();
    }
    List<File> existing = new ArrayList<>();
    collectLogFiles(logDir, existing);
    if (existing.isEmpty()) {
      return Set.of();
    }
    Set<String> keys = new HashSet<>(existing.size());
    for (File f : existing) {
      keys.add(pathKey(f));
    }
    return Set.copyOf(keys);
  }

  /**
   * Recursively deletes oldest {@code .wpilog} and {@code .hoot} files until total size &lt;=
   * maxBytes while never deleting {@code activeLogFile}, then prunes empty subdirectories.
   */
  public static void cleanOldLogs(File logDir, long maxBytes, File activeLogFile) {
    if (logDir == null || !logDir.exists()) {
      return;
    }
    List<File> logFiles = new ArrayList<>();
    collectLogFiles(logDir, logFiles);
    pruneCollectedLogs(logDir, logFiles, maxBytes, normalizePath(activeLogFile), Set.of());
  }

  /**
   * Throttled periodic retention sweep (max once per {@link #PERIODIC_PRUNE_INTERVAL_SEC}) for long
   * disabled sessions while protecting {@code activeLogFile}.
   */
  public static boolean pruneIfNeeded(
      File logDir, long maxBytes, File activeLogFile, double nowSec) {
    if (logDir == null || !Double.isFinite(nowSec)) {
      return false;
    }
    if (!tryAdvancePruneTimer(nowSec)) {
      return false;
    }
    try {
      cleanOldLogs(logDir, maxBytes, activeLogFile);
      return true;
    } catch (RuntimeException ex) {
      DriverStation.reportWarning("LogFileManager: prune failed: " + ex.getMessage(), false);
      return false;
    }
  }

  /**
   * Throttled periodic retention sweep that checks the 60 s cooldown BEFORE scanning {@code
   * logDir}, then scans once and protects any post-boot {@code .wpilog} outside {@code
   * preBootLogNames} regardless of 1970 RTC timestamps.
   */
  public static boolean pruneIfNeeded(
      File logDir, long maxBytes, Set<String> preBootLogNames, double nowSec) {
    return pruneIfNeeded(logDir, maxBytes, preBootLogNames, nowSec, System::currentTimeMillis);
  }

  /**
   * Deterministic overload accepting an injectable wall-clock epoch-ms supplier so tests can verify
   * the 1970 RTC guard without altering the host OS clock.
   */
  public static boolean pruneIfNeeded(
      File logDir,
      long maxBytes,
      Set<String> preBootLogNames,
      double nowSec,
      LongSupplier wallClockEpochMsSupplier) {
    if (logDir == null || !Double.isFinite(nowSec)) {
      return false;
    }
    if (!tryAdvancePruneTimer(nowSec)) {
      return false;
    }
    try {
      if (!logDir.exists()) {
        return false;
      }
      List<File> logFiles = new ArrayList<>();
      collectLogFiles(logDir, logFiles);
      if (logFiles.isEmpty()) {
        return true;
      }

      Set<String> preBoot = (preBootLogNames != null) ? preBootLogNames : Set.of();
      Set<String> protectedKeys = new HashSet<>();
      for (File f : logFiles) {
        if (f.getName().endsWith(".wpilog")) {
          String key = pathKey(f);
          if (!preBoot.contains(key)) {
            protectedKeys.add(key);
          }
        }
      }
      if (protectedKeys.isEmpty()) {
        LongSupplier clock =
            (wallClockEpochMsSupplier != null)
                ? wallClockEpochMsSupplier
                : System::currentTimeMillis;
        if (clock.getAsLong() < MIN_VALID_RTC_EPOCH_MS) {
          return false;
        }
        File newest = findNewestWpilogInList(logFiles);
        if (newest != null) {
          protectedKeys.add(pathKey(newest));
        }
      }
      pruneCollectedLogs(logDir, logFiles, maxBytes, null, protectedKeys);
      return true;
    } catch (RuntimeException ex) {
      DriverStation.reportWarning("LogFileManager: prune failed: " + ex.getMessage(), false);
      return false;
    }
  }

  private static boolean tryAdvancePruneTimer(double nowSec) {
    double lastSec = Double.longBitsToDouble(LAST_PERIODIC_PRUNE_BITS.get());
    if (Double.isFinite(lastSec)
        && nowSec >= lastSec
        && (nowSec - lastSec) < PERIODIC_PRUNE_INTERVAL_SEC) {
      return false;
    }
    LAST_PERIODIC_PRUNE_BITS.set(Double.doubleToRawLongBits(nowSec));
    return true;
  }

  private record LogFileSnapshot(File file, long lastModifiedMs, long lengthBytes, String key) {}

  /**
   * Reads each file's modified timestamp once before sorting so live mtime updates or RTC jumps
   * mid-sweep cannot violate TimSort's comparator contract (LC-28).
   */
  public static List<File> snapshotAndSortByModified(
      List<File> files, ToLongFunction<File> modifiedTimeMs) {
    List<LogFileSnapshot> snapshots = snapshotSortedEntries(files, modifiedTimeMs);
    List<File> sorted = new ArrayList<>(snapshots.size());
    for (LogFileSnapshot entry : snapshots) {
      sorted.add(entry.file());
    }
    return sorted;
  }

  private static List<LogFileSnapshot> snapshotSortedEntries(
      List<File> files, ToLongFunction<File> modifiedTimeMs) {
    if (files == null || files.isEmpty()) {
      return List.of();
    }
    ToLongFunction<File> reader = (modifiedTimeMs != null) ? modifiedTimeMs : File::lastModified;
    List<LogFileSnapshot> snapshots = new ArrayList<>(files.size());
    for (File f : files) {
      if (f != null) {
        snapshots.add(
            new LogFileSnapshot(f, reader.applyAsLong(f), Math.max(0L, f.length()), pathKey(f)));
      }
    }
    snapshots.sort(
        Comparator.comparingLong(LogFileSnapshot::lastModifiedMs)
            .thenComparing(LogFileSnapshot::key));
    return snapshots;
  }

  private static void pruneCollectedLogs(
      File logDir, List<File> logFiles, long maxBytes, Path activePath, Set<String> protectedKeys) {
    if (logFiles.isEmpty()) {
      return;
    }
    List<LogFileSnapshot> entries = snapshotSortedEntries(logFiles, File::lastModified);
    long totalSize = 0;
    for (LogFileSnapshot entry : entries) {
      totalSize += entry.lengthBytes();
    }

    int i = 0;
    while (totalSize > maxBytes && i < entries.size()) {
      LogFileSnapshot entry = entries.get(i);
      File target = entry.file();
      if ((activePath != null && isSameLogFile(target, activePath))
          || (protectedKeys != null
              && !protectedKeys.isEmpty()
              && protectedKeys.contains(entry.key()))) {
        i++;
        continue;
      }
      if (target.delete()) {
        totalSize -= entry.lengthBytes();
      }
      i++;
    }
    pruneEmptySubdirectories(logDir, true);
  }

  private static File findNewestWpilogInList(List<File> logFiles) {
    File newest = null;
    long newestTime = Long.MIN_VALUE;
    for (File f : logFiles) {
      if (!f.getName().endsWith(".wpilog")) {
        continue;
      }
      long mod = f.lastModified();
      if (newest == null || mod >= newestTime) {
        newest = f;
        newestTime = mod;
      }
    }
    return newest;
  }

  private static String pathKey(File file) {
    Path normalized = normalizePath(file);
    return normalized != null ? normalized.toString() : file.getAbsolutePath();
  }

  /** Resets the throttled periodic prune timer (intended strictly for deterministic unit tests). */
  public static void resetPruneTimerForTest() {
    LAST_PERIODIC_PRUNE_BITS.set(Double.doubleToRawLongBits(Double.NEGATIVE_INFINITY));
  }

  /** Returns the active retention cap (500 MB on mounted USB {@code /U}, else 120 MB internal). */
  public static long resolveRetentionCapBytes(File logDir) {
    if (logDir == null) {
      return MAX_INTERNAL_STORAGE_BYTES;
    }
    Path normalized = logDir.toPath().toAbsolutePath().normalize();
    if (normalized.startsWith(DEFAULT_USB_MOUNT)
        && isMountedWritableDirectory(DEFAULT_USB_MOUNT, DEFAULT_ROOT_PATH, PROC_MOUNTS)) {
      return MAX_EXTERNAL_STORAGE_BYTES;
    }
    return MAX_INTERNAL_STORAGE_BYTES;
  }

  /** Returns the newest {@code .wpilog} file in {@code logDir}, or {@code null} if none exist. */
  public static File findNewestWpilog(File logDir) {
    if (logDir == null || !logDir.isDirectory()) {
      return null;
    }
    List<File> logFiles = new ArrayList<>();
    collectLogFiles(logDir, logFiles);
    return findNewestWpilogInList(logFiles);
  }

  private static Path normalizePath(File file) {
    if (file == null) {
      return null;
    }
    try {
      return file.toPath().toRealPath();
    } catch (IOException ignored) {
      return file.toPath().toAbsolutePath().normalize();
    }
  }

  private static boolean isSameLogFile(File candidate, Path activeNormalized) {
    Path candidatePath = normalizePath(candidate);
    if (candidatePath != null && candidatePath.equals(activeNormalized)) {
      return true;
    }
    try {
      return Files.exists(candidate.toPath())
          && Files.exists(activeNormalized)
          && Files.isSameFile(candidate.toPath(), activeNormalized);
    } catch (IOException ignored) {
      return false;
    }
  }

  private static void collectLogFiles(File dir, List<File> out) {
    File[] children = dir.listFiles();
    if (children == null) {
      return;
    }
    for (File f : children) {
      if (f.isDirectory()) {
        collectLogFiles(f, out);
      } else if (f.getName().endsWith(".wpilog") || f.getName().endsWith(".hoot")) {
        out.add(f);
      }
    }
  }

  private static void pruneEmptySubdirectories(File dir, boolean isRoot) {
    File[] children = dir.listFiles();
    if (children == null) {
      return;
    }
    for (File f : children) {
      if (f.isDirectory()) {
        pruneEmptySubdirectories(f, false);
      }
    }
    if (!isRoot) {
      File[] remaining = dir.listFiles();
      if (remaining != null && remaining.length == 0) {
        dir.delete();
      }
    }
  }
}
