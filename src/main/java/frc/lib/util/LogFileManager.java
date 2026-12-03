package frc.lib.util;

import edu.wpi.first.wpilibj.Filesystem;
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
import java.util.Set;

/**
 * OS-agnostic AdvantageKit & CTRE log storage manager (`/U/logs` -> operating directory `logs`),
 * verifying that `/U` is a real mounted writable filesystem before writing, recursively cleaning
 * old `.wpilog` / `.hoot` files and empty directories, and atomically writing `run-meta.json` and
 * `/tmp/flux-robot-state`.
 */
public final class LogFileManager {
  public static final long MAX_EXTERNAL_STORAGE_BYTES = 500L * 1024 * 1024; // 500 MB (/U/logs)
  public static final long MAX_INTERNAL_STORAGE_BYTES = 120L * 1024 * 1024; // 120 MB (internal)
  public static final double PERIODIC_PRUNE_INTERVAL_SEC = 60.0;
  private static final long MIN_VALID_RTC_EPOCH_MS = 1_735_689_600_000L; // 2025-01-01T00:00:00Z
  private static final String WRITE_PROBE_PREFIX = ".flux-rw-probe";
  private static final Path DEFAULT_USB_MOUNT = Path.of("/U");
  private static final Path DEFAULT_ROOT_PATH = Path.of("/");
  private static final Path PROC_MOUNTS = Path.of("/proc/mounts");
  private static double lastPeriodicPruneSec = Double.NEGATIVE_INFINITY;

  private LogFileManager() {}

  /**
   * Resolves `/U/logs` only if `/U` is an actually mounted, writable filesystem (never writing to
   * an unmounted root-flash `/U` stub or read-only remounted FAT32 stick), else falls back to
   * `<operatingDir>/logs` with the internal-flash {@code 120 MB} retention cap.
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
    } catch (IOException ignored) {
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
    } catch (IOException ignored) {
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
    } catch (IOException | SecurityException ignored) {
      return false;
    } finally {
      try {
        Files.deleteIfExists(probe);
      } catch (IOException | SecurityException ignored) {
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

  /** Writes per-run `run-meta.json` summary inside the active log directory for FluxTray/FluxProcessor. */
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
   * Atomically writes per-run `run-meta.json` summary including deployed `gitSha` and stable
   * `bootTimestampIso`.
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
   * Atomically writes per-run `run-meta.json` summary including deployed `gitSha`, stable
   * `bootTimestampIso`, and active config channel/preset (`STABLE` vs `EXPERIMENTAL`).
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
    Files.createDirectories(logDir);
    Path metaFile = logDir.resolve("run-meta.json");
    String effectiveGitSha =
        (gitSha != null && !gitSha.isBlank()) ? gitSha : "unknown";
    String effectiveBootIso =
        (bootTimestampIso != null && !bootTimestampIso.isBlank())
            ? bootTimestampIso
            : Instant.now().toString();
    String effectiveChannel =
        (configChannel != null && !configChannel.isBlank()) ? configChannel.trim() : "STABLE";
    String effectivePreset =
        (configPreset != null && !configPreset.isBlank()) ? configPreset.trim() : "STABLE";
    String json =
        "{\n"
            + "  \"robotId\": \""
            + escapeJson(robotId)
            + "\",\n"
            + "  \"profile\": \""
            + escapeJson(profile)
            + "\",\n"
            + "  \"gitSha\": \""
            + escapeJson(effectiveGitSha)
            + "\",\n"
            + "  \"configSha256\": \""
            + escapeJson(configSha256)
            + "\",\n"
            + "  \"configChannel\": \""
            + escapeJson(effectiveChannel)
            + "\",\n"
            + "  \"configPreset\": \""
            + escapeJson(effectivePreset)
            + "\",\n"
            + "  \"batteryName\": \""
            + escapeJson(batteryName)
            + "\",\n"
            + "  \"loopPeriodMs\": "
            + loopPeriodMs
            + ",\n"
            + "  \"bootTimestampIso\": \""
            + escapeJson(effectiveBootIso)
            + "\"\n"
            + "}\n";
    writeStringAtomically(metaFile, json);
    return metaFile;
  }

  /**
   * Atomically writes the robot-side lockout heartbeat file ({@code /tmp/flux-robot-state}) read by
   * {@code FluxTray} SSH pre-flight checks for defense-in-depth safety lockout.
   */
  public static Path writeRobotStateFile(
      Path stateFile,
      boolean enabled,
      boolean fmsAttached,
      long epochMs,
      String robotId,
      long pid)
      throws IOException {
    Path parent = stateFile.getParent();
    if (parent != null) {
      Files.createDirectories(parent);
    }
    String state = fmsAttached ? "FMS" : (enabled ? "ENABLED" : "DISABLED");
    String safeRobotId = (robotId != null && !robotId.isBlank()) ? robotId.trim() : "UNKNOWN";
    String payload =
        "STATE="
            + state
            + "\nENABLED="
            + enabled
            + "\nFMS="
            + fmsAttached
            + "\nEPOCH_MS="
            + epochMs
            + "\nROBOT_ID="
            + safeRobotId
            + "\nPID="
            + pid
            + "\n";
    writeStringAtomically(stateFile, payload);
    return stateFile;
  }

  private static void writeStringAtomically(Path target, String content) throws IOException {
    Path parent = target.getParent();
    Path tmpFile =
        (parent != null)
            ? parent.resolve("." + target.getFileName() + ".tmp")
            : Path.of("." + target.getFileName() + ".tmp");
    Files.writeString(tmpFile, content, StandardCharsets.UTF_8);
    try {
      Files.move(
          tmpFile, target, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
    } catch (AtomicMoveNotSupportedException e) {
      Files.move(tmpFile, target, StandardCopyOption.REPLACE_EXISTING);
    }
  }

  /** Reads `gitSha` from `<deployDir>/deploy-stamp.json` if present, else returns `"unknown"`. */
  public static String readDeployedGitSha(Path deployDir) {
    if (deployDir == null) {
      return "unknown";
    }
    Path stampFile = deployDir.resolve("deploy-stamp.json");
    if (!Files.isRegularFile(stampFile)) {
      return "unknown";
    }
    try {
      String raw = Files.readString(stampFile, StandardCharsets.UTF_8);
      int idx = raw.indexOf("\"gitSha\"");
      if (idx < 0) {
        return "unknown";
      }
      int colon = raw.indexOf(':', idx);
      int firstQuote = raw.indexOf('"', colon + 1);
      int secondQuote = raw.indexOf('"', firstQuote + 1);
      if (colon > 0 && firstQuote > colon && secondQuote > firstQuote) {
        String val = raw.substring(firstQuote + 1, secondQuote).trim();
        return val.isEmpty() ? "unknown" : val;
      }
    } catch (IOException ignored) {
    }
    return "unknown";
  }

  private static String escapeJson(String s) {
    if (s == null) {
      return "";
    }
    return s.replace("\\", "\\\\").replace("\"", "\\\"");
  }

  /**
   * Recursively deletes oldest `.wpilog` and `.hoot` files until total size <= maxBytes, then
   * prunes empty subdirectories left behind.
   */
  public static void cleanOldLogs(File logDir, long maxBytes) {
    cleanOldLogs(logDir, maxBytes, null);
  }

  /**
   * Snapshots normalized path keys of pre-existing `.wpilog` / `.hoot` files in {@code logDir}
   * before {@code WPILOGWriter} opens the current boot's log so live session logs stay identifiable
   * even when the roboRIO RTC is stuck at 1970.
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
   * Recursively deletes oldest `.wpilog` and `.hoot` files until total size <= maxBytes while
   * never deleting {@code activeLogFile}, then prunes empty subdirectories left behind.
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
   * Throttled periodic retention sweep (max once per {@link #PERIODIC_PRUNE_INTERVAL_SEC}) for
   * long disabled sessions while protecting {@code activeLogFile}.
   */
  public static boolean pruneIfNeeded(
      File logDir, long maxBytes, File activeLogFile, double nowSec) {
    if (logDir == null || !Double.isFinite(nowSec)) {
      return false;
    }
    if (Double.isFinite(lastPeriodicPruneSec)
        && nowSec >= lastPeriodicPruneSec
        && (nowSec - lastPeriodicPruneSec) < PERIODIC_PRUNE_INTERVAL_SEC) {
      return false;
    }
    lastPeriodicPruneSec = nowSec;
    cleanOldLogs(logDir, maxBytes, activeLogFile);
    return true;
  }

  /**
   * Throttled periodic retention sweep that checks the 60 s cooldown BEFORE scanning {@code
   * logDir}, then scans once and protects any post-boot `.wpilog` outside {@code preBootLogNames}
   * regardless of 1970 RTC timestamps.
   */
  public static boolean pruneIfNeeded(
      File logDir, long maxBytes, Set<String> preBootLogNames, double nowSec) {
    if (logDir == null || !Double.isFinite(nowSec)) {
      return false;
    }
    if (Double.isFinite(lastPeriodicPruneSec)
        && nowSec >= lastPeriodicPruneSec
        && (nowSec - lastPeriodicPruneSec) < PERIODIC_PRUNE_INTERVAL_SEC) {
      return false;
    }
    lastPeriodicPruneSec = nowSec;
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
      if (System.currentTimeMillis() < MIN_VALID_RTC_EPOCH_MS) {
        return false;
      }
      File newest = findNewestWpilogInList(logFiles);
      if (newest != null) {
        protectedKeys.add(pathKey(newest));
      }
    }
    pruneCollectedLogs(logDir, logFiles, maxBytes, null, protectedKeys);
    return true;
  }

  private static void pruneCollectedLogs(
      File logDir,
      List<File> logFiles,
      long maxBytes,
      Path activePath,
      Set<String> protectedKeys) {
    if (logFiles.isEmpty()) {
      return;
    }
    logFiles.sort(Comparator.comparingLong(File::lastModified));
    long totalSize = 0;
    for (File f : logFiles) {
      totalSize += f.length();
    }

    int i = 0;
    while (totalSize > maxBytes && i < logFiles.size()) {
      File target = logFiles.get(i);
      if ((activePath != null && isSameLogFile(target, activePath))
          || (protectedKeys != null
              && !protectedKeys.isEmpty()
              && protectedKeys.contains(pathKey(target)))) {
        i++;
        continue;
      }
      long fileSize = target.length();
      if (target.delete()) {
        totalSize -= fileSize;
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
    lastPeriodicPruneSec = Double.NEGATIVE_INFINITY;
  }

  /** Returns the active retention cap (500 MB on mounted USB `/U`, else 120 MB internal flash). */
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

  /** Returns the newest `.wpilog` file in {@code logDir}, or {@code null} if none exist. */
  public static File findNewestWpilog(File logDir) {
    if (logDir == null || !logDir.isDirectory()) {
      return null;
    }
    List<File> logFiles = new ArrayList<>();
    collectLogFiles(logDir, logFiles);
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
