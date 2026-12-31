package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.util.datalog.DataLogReader;
import edu.wpi.first.util.datalog.DataLogRecord;
import edu.wpi.first.util.datalog.DataLogWriter;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxWpiLogCodec;
import frc.robot.Robot;
import frc.robot.RobotIdentity;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Isolated-JVM end-to-end verification of {@link Robot.Mode#REPLAY} ({@code ./gradlew
 * verifyReplay}): spawns a child JVM running {@link Robot#startCompetition()} with {@code
 * WPILOGReader} + {@code setUseTiming(false)} (isolating AdvantageKit's EOF {@code System.exit(0)}
 * from JUnit), then parses the flushed {@code replayed_sim.wpilog} and verifies timestamp-aligned
 * {@code Drive/Pose} reproduces the original recorded run within {@code < 1 cm}.
 */
public class DesktopReplayVerificationTest {

  /**
   * Child-JVM entry point invoked by {@link
   * #testFullRobotModeReplayReproducesLoggedPoseWithin1Cm()}.
   */
  public static void main(String[] args) throws Exception {
    if (args.length < 3) {
      System.err.println("Usage: DesktopReplayVerificationTest <stateFile> <inputLog> <outputLog>");
      System.exit(2);
    }
    if (!HAL.initialize(500, 0)) {
      System.err.println("WPILib HAL failed to initialize");
      System.exit(3);
    }
    Path stateFile = Paths.get(args[0]).toAbsolutePath();
    Path inputLog = Paths.get(args[1]).toAbsolutePath();
    Path outputLog = Paths.get(args[2]).toAbsolutePath();
    try (Robot robot = new Robot(stateFile, inputLog, outputLog)) {
      if (robot.getMode() != Robot.Mode.REPLAY) {
        System.err.println("Expected Mode.REPLAY, got " + robot.getMode());
        System.exit(4);
      }
      robot.startCompetition();
    }
  }

  private static final double NUMERIC_REPLAY_EPS = 1e-9;

  private static final List<String> NON_DETERMINISTIC_OUTPUT_PREFIXES =
      List.of(
          "Logger/",
          "LoggedRobot/",
          "Performance/",
          "Console",
          "BatterySim/",
          "PhotonAlerts/",
          "DashboardInputs/");

  // Keys that legitimately differ because of replay invocation mode (not robot control logic).
  private static final Set<String> INVOCATION_DEPENDENT_OUTPUT_KEYS =
      Set.of(
          "Robot/IdentitySource",
          "Robot/HeartbeatOk",
          "Robot/HeartbeatFailureCount",
          "Robot/HeartbeatLastError");

  // Keys tied to the embedded FluxFig snapshot/version when replaying a pinned legacy config hash.
  private static final Set<String> STALE_CONFIG_MIRROR_KEYS =
      Set.of("FluxFig/BootConfigSHA256", "FluxFig/EffectiveVersion", "FluxFig/EffectiveSnapshot");

  // Narrow RS-24 exemption for the two committed 42f83510 (2026-12-05) fixtures, which predate
  // logged /Power/RoboRio/SimBatteryVoltageV and carry the known FUEL cycle-0 trigger edge.
  private static final Set<String> LEGACY_FUEL_42F83510_KEYS =
      Set.of(
          "Drive/Setpoints",
          "Drive/SimSlipRatio",
          "Shooter/AtTarget",
          "Shooter/TargetVelocityRPS",
          "Superstructure/AimHeadingErrorDeg",
          "Superstructure/ShotInRange",
          "Superstructure/State",
          "Superstructure/TargetHoodRot",
          "Superstructure/TargetShooterRPS");

  record TimedPayload(long timestampUs, byte[] bytes) {}

  @Test
  public void testFullRobotModeReplayReproducesLoggedPoseWithin1Cm() throws Exception {
    double maxErrM = Tier5NytrReplayGateTest.resolveMaxPoseErrMeters();
    if (Tier5NytrReplayGateTest.hasExplicitReplayFixtureOverride()) {
      verifyFixtureReplay(Tier5NytrReplayGateTest.resolveReplayFixture(), null, maxErrM);
      return;
    }
    String robotIdentity = System.getProperty("flux.robotIdentity", "").trim();
    if ("CHASSIS_3".equalsIgnoreCase(robotIdentity)) {
      verifyFixtureReplay(
          Tier5NytrReplayGateTest.CHASSIS3_REPLAY_FIXTURE, RobotIdentity.CHASSIS_3, maxErrM);
    } else {
      verifyFixtureReplay(Tier5NytrReplayGateTest.DEFAULT_REPLAY_FIXTURE, null, maxErrM);
    }
  }

  @Test
  public void testChassis3FullRobotModeReplayReproducesLoggedPoseWithin1Um() throws Exception {
    if (Tier5NytrReplayGateTest.hasExplicitReplayFixtureOverride()) {
      return;
    }
    String robotIdentity = System.getProperty("flux.robotIdentity", "").trim();
    if (!robotIdentity.isBlank()) {
      return;
    }
    verifyFixtureReplay(
        Tier5NytrReplayGateTest.CHASSIS3_REPLAY_FIXTURE,
        RobotIdentity.CHASSIS_3,
        Tier5NytrReplayGateTest.resolveMaxPoseErrMeters());
  }

  @Test
  public void testReplayParityComparatorRejectsShiftedOutputAndStaleConfigHash(@TempDir Path tmpDir)
      throws Exception {
    // ConfigSHA256 mismatch on an external log must fail closed.
    assertThrows(
        AssertionError.class,
        () ->
            Tier5NytrReplayGateTest.assertConfigShaMatchesOrPinnedLegacy(
                "42f83510", "87ad3d87", false, false, "external-log.wpilog"),
        "External replay log with stale ConfigSHA256 must fail closed");
    assertThrows(
        AssertionError.class,
        () ->
            Tier5NytrReplayGateTest.assertConfigShaMatchesOrPinnedLegacy(
                "deadbeef", "87ad3d87", true, false, "roborio-2027-chassis3-sim-drive.wpilog"),
        "Unexpected ConfigSHA256 on legacy fixture path must fail closed");
    assertFalse(
        Tier5NytrReplayGateTest.assertConfigShaMatchesOrPinnedLegacy(
            "87ad3d87", "87ad3d87", false, false, "fresh-log.wpilog"),
        "Matching ConfigSHA256 must pass");

    // Shifted deterministic /RealOutputs control output on an interior cycle must fail.
    Path shiftedLog = tmpDir.resolve("shifted-output.wpilog");
    try (DataLogWriter w = new DataLogWriter(shiftedLog.toString())) {
      int poseReal = w.start("/RealOutputs/Drive/Pose", "double", "", 100);
      int poseRep = w.start("/ReplayOutputs/Drive/Pose", "double", "", 100);
      int setReal = w.start("/RealOutputs/Drive/MaxSpeedMps", "double", "", 100);
      int setRep = w.start("/ReplayOutputs/Drive/MaxSpeedMps", "double", "", 100);
      for (int i = 0; i < 5; i++) {
        long ts = 1_000L + i * 20_000L;
        w.appendDouble(poseReal, i * 0.1, ts);
        w.appendDouble(poseRep, i * 0.1, ts);
        w.appendDouble(setReal, 1.5, ts);
        // Shift cycle 2 (interior) only; first and last cycles stay identical.
        w.appendDouble(setRep, (i == 2) ? 2.45 : 1.5, ts);
      }
      w.flush();
    }
    AssertionError err =
        assertThrows(
            AssertionError.class,
            () -> assertDeterministicReplayOutputsMatch(shiftedLog, Set.of()),
            "QT-25: shifted interior deterministic output must fail replay parity");
    assertTrue(
        err.getMessage().contains("Drive/MaxSpeedMps"),
        "Failure must cite offending key: " + err.getMessage());

    // First/last-cycle-only differences are excluded, and sub-1e-9 IEEE-754 noise passes.
    Path cleanLog = tmpDir.resolve("clean-output.wpilog");
    try (DataLogWriter w = new DataLogWriter(cleanLog.toString())) {
      int poseReal = w.start("/RealOutputs/Drive/Pose", "double", "", 100);
      int poseRep = w.start("/ReplayOutputs/Drive/Pose", "double", "", 100);
      int setReal = w.start("/RealOutputs/Drive/MaxSpeedMps", "double", "", 100);
      int setRep = w.start("/ReplayOutputs/Drive/MaxSpeedMps", "double", "", 100);
      for (int i = 0; i < 5; i++) {
        long ts = 1_000L + i * 20_000L;
        w.appendDouble(poseReal, i * 0.1, ts);
        w.appendDouble(poseRep, i * 0.1 + 1e-15, ts);
        w.appendDouble(setReal, 1.5, ts);
        w.appendDouble(setRep, (i == 0 || i == 4) ? 9.9 : 1.5 + 1e-15, ts);
      }
      w.flush();
    }
    assertDeterministicReplayOutputsMatch(cleanLog, Set.of());
  }

  private static void verifyFixtureReplay(
      Path rawInputLog, RobotIdentity forcedIdentity, double maxAllowedErrMeters) throws Exception {
    Path inputLog = rawInputLog.toAbsolutePath();
    assertTrue(Files.isRegularFile(inputLog), "Replay fixture missing: " + inputLog);

    Path outDir = Paths.get("build/m22-replay-verify").toAbsolutePath();
    Files.createDirectories(outDir);
    Path outLog = outDir.resolve("replayed_" + inputLog.getFileName());
    Files.deleteIfExists(outLog);
    String suffix = inputLog.getFileName().toString().replace(".wpilog", "");
    Path unusedLogDir = outDir.resolve("must-not-create-replay-logs-" + suffix);
    if (Files.exists(unusedLogDir)) {
      try (var walk = Files.walk(unusedLogDir)) {
        walk.sorted(java.util.Comparator.reverseOrder())
            .forEach(p -> {
              try {
                Files.deleteIfExists(p);
              } catch (Exception ignored) {
              }
            });
      }
    }
    Path stateFile = outDir.resolve("replay-state-" + suffix);
    Files.deleteIfExists(stateFile);

    String javaBin =
        ProcessHandle.current()
            .info()
            .command()
            .orElse(Paths.get(System.getProperty("java.home"), "bin", "java").toString());
    List<String> cmd = new ArrayList<>();
    cmd.add(javaBin);
    String libPath = System.getProperty("java.library.path");
    if (libPath != null && !libPath.isBlank()) {
      cmd.add("-Djava.library.path=" + libPath);
    }
    DesktopWpilogTelemetryTest.WpilogScan inScan =
        DesktopWpilogTelemetryTest.scanWpilogEntries(inputLog);
    String inputIdentityRaw = inScan.stringValues().get("/RealMetadata/RobotIdentity");
    if (inputIdentityRaw == null) {
      inputIdentityRaw = inScan.stringValues().get("/Metadata/RobotIdentity");
    }
    RobotIdentity inputIdentity =
        (inputIdentityRaw != null && !inputIdentityRaw.isBlank())
            ? RobotIdentity.valueOf(inputIdentityRaw.trim().toUpperCase(Locale.ROOT))
            : RobotIdentity.DEFAULT_FALLBACK;

    String robotIdentity =
        (forcedIdentity != null) ? forcedIdentity.name() : System.getProperty("flux.robotIdentity");
    RobotIdentity expectedIdentity =
        (robotIdentity != null && !robotIdentity.isBlank())
            ? RobotIdentity.valueOf(robotIdentity.trim().toUpperCase(Locale.ROOT))
            : inputIdentity;
    assertEquals(
        inputIdentity,
        expectedIdentity,
        "Requested -Dflux.robotIdentity="
            + expectedIdentity
            + " does not match replay input log RobotIdentity="
            + inputIdentity
            + " ("
            + inputLog.getFileName()
            + "); pass a matching -Dflux.replayFixture");
    FluxFig currentCfg =
        FluxFig.load(Paths.get("src/main/deploy/configs"), expectedIdentity.name());
    String loggedConfigSha = inScan.stringValues().get("/RealMetadata/ConfigSHA256");
    if (loggedConfigSha == null) {
      loggedConfigSha = inScan.stringValues().get("/Metadata/ConfigSHA256");
    }
    if (loggedConfigSha == null) {
      loggedConfigSha = inScan.stringValues().get("/RealOutputs/FluxFig/BootConfigSHA256");
    }
    boolean allowStaleOverride = Tier5NytrReplayGateTest.isAllowStaleConfigOverride();
    boolean isPinnedLegacy =
        Tier5NytrReplayGateTest.assertConfigShaMatchesOrPinnedLegacy(
            loggedConfigSha,
            currentCfg.getConfigSha256(),
            Tier5NytrReplayGateTest.isCommittedLegacyFixture(inputLog),
            allowStaleOverride,
            inputLog.getFileName().toString());
    long expectedCameraCount = currentCfg.getCamerasForRobot(expectedIdentity.name()).size();
    cmd.add("-Dflux.robotIdentity=" + expectedIdentity.name());
    cmd.add("-Dflux.logDir=" + unusedLogDir);
    cmd.add("-cp");
    cmd.add(System.getProperty("java.class.path"));
    cmd.add(DesktopReplayVerificationTest.class.getName());
    cmd.add(stateFile.toString());
    cmd.add(inputLog.toString());
    cmd.add(outLog.toString());

    ProcessBuilder pb = new ProcessBuilder(cmd);
    pb.redirectErrorStream(true);
    Process proc = pb.start();
    StringBuilder childOut = new StringBuilder();
    Thread stdoutDrain =
        new Thread(
            () -> {
              try (BufferedReader br =
                  new BufferedReader(
                      new InputStreamReader(proc.getInputStream(), StandardCharsets.UTF_8))) {
                String line;
                while ((line = br.readLine()) != null) {
                  synchronized (childOut) {
                    childOut.append(line).append('\n');
                  }
                }
              } catch (Exception ignored) {
              }
            },
            "VerifyReplay-StdoutDrain");
    stdoutDrain.setDaemon(true);
    stdoutDrain.start();

    boolean exited = proc.waitFor(60, TimeUnit.SECONDS);
    if (!exited) {
      proc.destroyForcibly();
    }
    stdoutDrain.join(5_000L);
    assertTrue(exited, "Mode.REPLAY child JVM timed out:\n" + childOut);
    assertEquals(0, proc.exitValue(), "Mode.REPLAY child JVM failed:\n" + childOut);

    assertFalse(
        Files.exists(Path.of("REPLAY")),
        "Mode.REPLAY must never create a 'REPLAY' directory in the working directory");
    assertFalse(
        Files.exists(stateFile), "Mode.REPLAY must not write /tmp/flux-robot-state heartbeat");
    assertFalse(
        Files.exists(unusedLogDir),
        "Mode.REPLAY must not probe, prune, or create -Dflux.logDir: " + unusedLogDir);
    assertTrue(
        Files.isRegularFile(outLog) && Files.size(outLog) > 10_000L,
        "Mode.REPLAY must flush a non-empty output .wpilog: " + outLog);

    DesktopWpilogTelemetryTest.WpilogScan outScan =
        DesktopWpilogTelemetryTest.scanWpilogEntries(outLog);
    String replayedIdentity = outScan.stringValues().get("/ReplayMetadata/RobotIdentity");
    if (replayedIdentity == null) {
      replayedIdentity = outScan.stringValues().get("/Metadata/RobotIdentity");
    }
    assertEquals(
        expectedIdentity.name(),
        replayedIdentity,
        "Replayed RobotIdentity metadata must match requested -Dflux.robotIdentity");
    String replayedIdentityOutput = outScan.stringValues().get("/ReplayOutputs/Robot/Identity");
    assertEquals(
        expectedIdentity.name(),
        replayedIdentityOutput,
        "QT-27: /ReplayOutputs/Robot/Identity must publish active RobotIdentity");
    long replayedCameraCount =
        outScan.longValues().getOrDefault("/ReplayOutputs/Vision/CameraCount", -1L);
    assertEquals(
        expectedCameraCount,
        replayedCameraCount,
        "Replayed Vision/CameraCount must match " + expectedIdentity.name() + " cameras.csv count");

    long inputAcceptedVision =
        inScan.longValues().getOrDefault("/RealOutputs/Vision/AcceptedObservations", 0L);
    long replayedAcceptedVision =
        outScan.longValues().getOrDefault("/ReplayOutputs/Vision/AcceptedObservations", 0L);
    if (expectedCameraCount > 0L && inputAcceptedVision > 0L) {
      assertTrue(
          replayedAcceptedVision > 0L,
          "Mode.REPLAY must preserve vision freshness/sight age and accept logged frames (input="
              + inputAcceptedVision
              + ", replayed="
              + replayedAcceptedVision
              + ")");
    }

    FluxWpiLogCodec.ParsedLog orig = FluxWpiLogCodec.read(inputLog);
    FluxWpiLogCodec.ParsedLog replayed = FluxWpiLogCodec.read(outLog);

    List<FluxWpiLogCodec.DoubleSample> origX = orig.getDoubleSeries("/RealOutputs/Drive/Pose.x");
    List<FluxWpiLogCodec.DoubleSample> origY = orig.getDoubleSeries("/RealOutputs/Drive/Pose.y");
    List<FluxWpiLogCodec.DoubleSample> repX =
        replayed.getDoubleSeries("/ReplayOutputs/Drive/Pose.x");
    List<FluxWpiLogCodec.DoubleSample> repY =
        replayed.getDoubleSeries("/ReplayOutputs/Drive/Pose.y");

    assertTrue(origX.size() >= 50, "Original log must have >= 50 Drive/Pose samples");
    assertTrue(repX.size() >= 50, "Replayed log must have >= 50 Drive/Pose samples");

    int matched = 0;
    double maxErrMeters = 0.0;
    int origIdx = 0;
    int origCount = Math.min(origX.size(), origY.size());
    int repCount = Math.min(repX.size(), repY.size());
    for (int i = 0; i < repCount; i++) {
      long repTs = repX.get(i).timestampUs();
      while (origIdx + 1 < origCount && origX.get(origIdx + 1).timestampUs() <= repTs) {
        origIdx++;
      }
      if (Math.abs(origX.get(origIdx).timestampUs() - repTs) <= 2_000L) {
        double dx = repX.get(i).value() - origX.get(origIdx).value();
        double dy = repY.get(i).value() - origY.get(origIdx).value();
        maxErrMeters = Math.max(maxErrMeters, Math.hypot(dx, dy));
        matched++;
      }
    }

    assertTrue(
        matched >= 50,
        "Expected >= 50 timestamp-aligned Drive/Pose comparisons (matched=" + matched + ")");
    assertTrue(
        maxErrMeters <= maxAllowedErrMeters,
        "Full Robot Mode.REPLAY output Drive/Pose must match input within <= "
            + String.format("%.6f", maxAllowedErrMeters)
            + " m (maxErr="
            + String.format("%.6f", maxErrMeters)
            + " m across "
            + matched
            + " matched samples)");
    Set<String> allowedDiffKeys = new LinkedHashSet<>();
    if (isPinnedLegacy || allowStaleOverride) {
      allowedDiffKeys.addAll(STALE_CONFIG_MIRROR_KEYS);
    }
    if (isPinnedLegacy) {
      boolean hasSimVbat = inScan.sampleCounts().containsKey("/Power/RoboRio/SimBatteryVoltageV");
      if (!hasSimVbat) {
        allowedDiffKeys.add("Power/EffectiveBatteryVoltageV");
      }
      if (expectedIdentity == RobotIdentity.FUEL) {
        allowedDiffKeys.addAll(LEGACY_FUEL_42F83510_KEYS);
      }
    }
    int deterministicKeysChecked = assertDeterministicReplayOutputsMatch(outLog, allowedDiffKeys);

    System.out.printf(
        "[verifyReplay] PASS (%s, cameras=%d): %s — %d timestamp-aligned pose samples compared,"
            + " %d deterministic RealOutputs keys verified, maxErr=%.6f m (<= %.6f m)%n",
        replayedIdentity,
        replayedCameraCount,
        inputLog.getFileName(),
        matched,
        deterministicKeysChecked,
        maxErrMeters,
        maxAllowedErrMeters);
  }

  /**
   * Compares every deterministic {@code /RealOutputs/<k>} channel against {@code
   * /ReplayOutputs/<k>} using zero-order hold across interior cycles (excluding first and last
   * cycle) to match AdvantageKit's on-change logging semantics ({@code QT-25}).
   */
  static int assertDeterministicReplayOutputsMatch(Path replayOutLog, Set<String> allowedDiffKeys)
      throws IOException {
    DataLogReader reader = new DataLogReader(replayOutLog.toAbsolutePath().toString());
    assertTrue(reader.isValid(), "Invalid WPILOG output: " + replayOutLog);

    Map<Integer, String> entryNames = new LinkedHashMap<>();
    Map<String, String> typeByName = new LinkedHashMap<>();
    Map<String, List<TimedPayload>> samplesByName = new LinkedHashMap<>();

    for (DataLogRecord rec : reader) {
      if (rec.isStart()) {
        var sd = rec.getStartData();
        entryNames.put(sd.entry, sd.name);
        typeByName.put(sd.name, sd.type);
      } else if (!rec.isControl()) {
        String name = entryNames.get(rec.getEntry());
        if (name != null
            && (name.startsWith("/RealOutputs/") || name.startsWith("/ReplayOutputs/"))) {
          samplesByName
              .computeIfAbsent(name, k -> new ArrayList<>())
              .add(new TimedPayload(rec.getTimestamp(), rec.getRaw()));
        }
      }
    }

    // Derive cycle bounds from per-loop LoggedRobot timing when present so stationary tail cycles
    // (where Drive/Pose is delta-deduplicated) are still checked; fall back to all /RealOutputs/*.
    TreeSet<Long> frameTsSet = new TreeSet<>();
    List<TimedPayload> loopFrames = samplesByName.get("/RealOutputs/LoggedRobot/FullCycleMS");
    if (loopFrames == null || loopFrames.size() < 4) {
      loopFrames = samplesByName.get("/RealOutputs/LoggedRobot/UserCodeMS");
    }
    boolean hasLoggedRobotFrames = loopFrames != null && loopFrames.size() >= 4;
    if (hasLoggedRobotFrames) {
      for (TimedPayload tp : loopFrames) {
        frameTsSet.add(tp.timestampUs());
      }
    } else {
      for (Map.Entry<String, List<TimedPayload>> entry : samplesByName.entrySet()) {
        if (entry.getKey().startsWith("/RealOutputs/")) {
          for (TimedPayload tp : entry.getValue()) {
            frameTsSet.add(tp.timestampUs());
          }
        }
      }
    }
    List<Long> frameTs = new ArrayList<>(frameTsSet);
    // Index 0 in LoggedRobot logs is robotInit() (where warmupBeforeCompetitionLoop runs outside
    // replay); index 1 is periodic cycle 0. Start at index 2 for LoggedRobot logs, 1 for synthetic.
    int startIdx = hasLoggedRobotFrames ? 2 : 1;
    assertTrue(
        frameTs.size() >= startIdx + 2, "Replay output must have >= 3 distinct cycle timestamps");
    long tLo = frameTs.get(startIdx);
    long tHi = frameTs.get(frameTs.size() - 2);

    List<String> realKeys = new ArrayList<>();
    for (String fullName : new TreeSet<>(samplesByName.keySet())) {
      if (!fullName.startsWith("/RealOutputs/")) {
        continue;
      }
      String key = fullName.substring("/RealOutputs/".length());
      if (isIgnoredOutputKey(key) || allowedDiffKeys.contains(key)) {
        continue;
      }
      realKeys.add(key);
    }
    assertFalse(realKeys.isEmpty(), "Expected >= 1 deterministic /RealOutputs/* key to compare");

    List<String> missingInReplay = new ArrayList<>();
    List<String> mismatches = new ArrayList<>();
    for (String key : realKeys) {
      String realName = "/RealOutputs/" + key;
      String repName = "/ReplayOutputs/" + key;
      List<TimedPayload> realSeries = samplesByName.get(realName);
      List<TimedPayload> repSeries = samplesByName.get(repName);
      if (repSeries == null || repSeries.isEmpty()) {
        missingInReplay.add(key);
        continue;
      }
      String type = typeByName.getOrDefault(realName, "");
      String repType = typeByName.getOrDefault(repName, "");
      if (!type.equals(repType)) {
        mismatches.add(key + " (type mismatch real=" + type + " replay=" + repType + ")");
        continue;
      }

      TreeSet<Long> evalTs = new TreeSet<>();
      evalTs.add(tLo);
      for (TimedPayload tp : realSeries) {
        if (tp.timestampUs() >= tLo && tp.timestampUs() <= tHi) {
          evalTs.add(tp.timestampUs());
        }
      }
      for (TimedPayload tp : repSeries) {
        if (tp.timestampUs() >= tLo && tp.timestampUs() <= tHi) {
          evalTs.add(tp.timestampUs());
        }
      }

      int ri = -1;
      int pi = -1;
      byte[] rVal = null;
      byte[] pVal = null;
      int diffCount = 0;
      long firstDiffTs = -1L;
      for (long ts : evalTs) {
        while (ri + 1 < realSeries.size() && realSeries.get(ri + 1).timestampUs() <= ts) {
          ri++;
          rVal = realSeries.get(ri).bytes();
        }
        while (pi + 1 < repSeries.size() && repSeries.get(pi + 1).timestampUs() <= ts) {
          pi++;
          pVal = repSeries.get(pi).bytes();
        }
        if (rVal == null && pVal == null) {
          continue;
        }
        if (rVal == null || pVal == null || !payloadsMatch(type, rVal, pVal)) {
          diffCount++;
          if (firstDiffTs < 0L) {
            firstDiffTs = ts;
          }
        }
      }
      if (diffCount > 0) {
        mismatches.add(
            key + " (" + type + ", diffs=" + diffCount + ", firstTsUs=" + firstDiffTs + ")");
      }
    }

    if (!missingInReplay.isEmpty() || !mismatches.isEmpty()) {
      throw new AssertionError(
          "QT-25: deterministic replay output parity failed"
              + (missingInReplay.isEmpty() ? "" : "; missing=" + missingInReplay)
              + (mismatches.isEmpty() ? "" : "; mismatches=" + mismatches));
    }
    return realKeys.size();
  }

  private static boolean isIgnoredOutputKey(String key) {
    if (INVOCATION_DEPENDENT_OUTPUT_KEYS.contains(key)) {
      return true;
    }
    for (String prefix : NON_DETERMINISTIC_OUTPUT_PREFIXES) {
      if (key.startsWith(prefix)) {
        return true;
      }
    }
    return false;
  }

  private static boolean payloadsMatch(String type, byte[] a, byte[] b) {
    if (Arrays.equals(a, b)) {
      return true;
    }
    if (a.length != b.length) {
      return false;
    }
    if ("double".equals(type) || "double[]".equals(type) || isAllDoubleStruct(type)) {
      if (a.length % 8 != 0) {
        return false;
      }
      ByteBuffer ba = ByteBuffer.wrap(a).order(ByteOrder.LITTLE_ENDIAN);
      ByteBuffer bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
      for (int off = 0; off < a.length; off += 8) {
        double da = ba.getDouble(off);
        double db = bb.getDouble(off);
        if (Double.isNaN(da) && Double.isNaN(db)) {
          continue;
        }
        if (Double.compare(da, db) != 0 && !(Math.abs(da - db) <= NUMERIC_REPLAY_EPS)) {
          return false;
        }
      }
      return true;
    }
    return false;
  }

  private static boolean isAllDoubleStruct(String type) {
    return "struct:Pose2d".equals(type)
        || "struct:Translation2d".equals(type)
        || "struct:Rotation2d".equals(type)
        || "struct:ChassisSpeeds".equals(type)
        || "struct:SwerveModuleState".equals(type)
        || "struct:SwerveModuleState[]".equals(type)
        || "struct:SwerveModulePosition".equals(type)
        || "struct:SwerveModulePosition[]".equals(type)
        || "struct:Pose3d".equals(type);
  }
}
