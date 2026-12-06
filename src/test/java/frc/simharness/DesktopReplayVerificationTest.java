package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxWpiLogCodec;
import frc.robot.Robot;
import frc.robot.RobotIdentity;
import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;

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

  @Test
  public void testFullRobotModeReplayReproducesLoggedPoseWithin1Cm() throws Exception {
    if (Tier5NytrReplayGateTest.hasExplicitReplayFixtureOverride()) {
      verifyFixtureReplay(Tier5NytrReplayGateTest.resolveReplayFixture(), null, 0.010);
      return;
    }
    String robotIdentity = System.getProperty("flux.robotIdentity", "").trim();
    if ("CHASSIS_3".equalsIgnoreCase(robotIdentity)) {
      verifyFixtureReplay(
          Tier5NytrReplayGateTest.CHASSIS3_REPLAY_FIXTURE, RobotIdentity.CHASSIS_3, 1e-6);
    } else {
      verifyFixtureReplay(Tier5NytrReplayGateTest.DEFAULT_REPLAY_FIXTURE, null, 1e-6);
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
        Tier5NytrReplayGateTest.CHASSIS3_REPLAY_FIXTURE, RobotIdentity.CHASSIS_3, 1e-6);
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
    long expectedCameraCount =
        FluxFig.load(Paths.get("src/main/deploy/configs"), expectedIdentity.name())
            .getCamerasForRobot(expectedIdentity.name())
            .size();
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
    System.out.printf(
        "[verifyReplay] PASS (%s, cameras=%d): %s — %d timestamp-aligned pose samples compared,"
            + " maxErr=%.6f m (<= %.6f m)%n",
        replayedIdentity,
        replayedCameraCount,
        inputLog.getFileName(),
        matched,
        maxErrMeters,
        maxAllowedErrMeters);
  }
}
