package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.fluxfig.FluxContracts;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.LinkOption;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Collections;
import java.util.EnumSet;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import java.util.regex.Pattern;

/**
 * Fleet robot identities for FRC Team 10413 (FLUX Robotics), resolving via NI roboRIO / SystemCore
 * hardware hex serial map, persistent identity tag files ({@code /home/lvuser/robot-identity.txt}
 * and {@code /home/systemcore/robot-identity.txt}), deploy tag, Linux device-tree serial, and
 * legacy HAL serial/comments before falling back loudly to the bare-drivetrain {@link #CHASSIS_3}
 * profile (Ghost Superstructure, 0 cameras).
 */
public enum RobotIdentity {
  COMP_2027,
  PRACTICE_2027,
  FUEL,
  CORAL,
  CHASSIS_3;

  /** Safe fallback profile when no serial map entry or identity file matches (0 mechs, 0 cams). */
  public static final RobotIdentity DEFAULT_FALLBACK = CHASSIS_3;

  /** Resolution source token recorded whenever {@link #DEFAULT_FALLBACK} is used. */
  public static final String DEFAULT_FALLBACK_SOURCE = "DEFAULT_CHASSIS_3";

  /** A present but unreadable, empty or unrecognized tag blocks lower-priority identities. */
  public static final String INVALID_TAG_SOURCE = "INVALID_IDENTITY_TAG";

  /** Immutable identity detection result returned by {@link #detectResult()}. */
  public record DetectionResult(RobotIdentity identity, String source, String warning) {
    public boolean usedFallback() {
      return DEFAULT_FALLBACK_SOURCE.equals(source) || INVALID_TAG_SOURCE.equals(source);
    }

    public boolean hasInvalidTag() {
      return INVALID_TAG_SOURCE.equals(source);
    }
  }

  public static final Path DEFAULT_DEVICETREE_SERIAL =
      Paths.get("/sys/firmware/devicetree/base/serial-number");
  public static final Path DEFAULT_ROBORIO_PERSISTENT_TAG =
      Paths.get("/home/lvuser/robot-identity.txt");
  public static final Path DEFAULT_SYSTEMCORE_PERSISTENT_TAG =
      Paths.get("/home/systemcore/robot-identity.txt");
  private static final String DEPLOY_TAG_FILENAME = FluxContracts.ROBOT_IDENTITY_FILENAME;
  private static final Pattern TOKEN_SPLIT_PATTERN = Pattern.compile("[^A-Z0-9_]+");

  /**
   * Known physical controller hex serial numbers mapped to {@link RobotIdentity} (normalized
   * uppercase hex without leading {@code 0x}).
   */
  private static final Map<String, RobotIdentity> HARDWARE_SERIAL_MAP = buildHardwareSerialMap();

  private static final AtomicReference<DetectionResult> LAST_RESULT =
      new AtomicReference<>(new DetectionResult(DEFAULT_FALLBACK, "UNINITIALIZED", ""));

  private static Map<String, RobotIdentity> buildHardwareSerialMap() {
    Map<String, RobotIdentity> map = new LinkedHashMap<>();
    map.put("025CDDCC", CHASSIS_3);
    return Collections.unmodifiableMap(map);
  }

  public static Map<String, RobotIdentity> getHardwareSerialMap() {
    return HARDWARE_SERIAL_MAP;
  }

  public static RobotIdentity fromSerialNumber(String serial) {
    return fromSerialOrComments(serial, "");
  }

  public static RobotIdentity fromSerialOrComments(String serial, String comments) {
    Optional<RobotIdentity> fromMap = resolveFromSerialMap(serial, HARDWARE_SERIAL_MAP);
    if (fromMap.isPresent()) {
      return fromMap.get();
    }
    String combined =
        ((serial == null ? "" : serial) + " " + (comments == null ? "" : comments)).trim();
    return parseExplicitToken(combined).orElse(DEFAULT_FALLBACK);
  }

  /**
   * Resolves the active {@link RobotIdentity} and returns a complete {@link DetectionResult}
   * capturing identity, resolution source, and any diagnostic warning (including invalid {@code
   * -Dflux.robotIdentity} typos).
   */
  public static DetectionResult detectResult() {
    String propWarning = "";
    if (RobotBase.isSimulation()) {
      String rawProp = System.getProperty("flux.robotIdentity");
      if (rawProp != null && !rawProp.isBlank()) {
        Optional<RobotIdentity> fromProp = parseExplicitToken(rawProp);
        if (fromProp.isPresent()) {
          return recordResult(new DetectionResult(fromProp.get(), "SYSTEM_PROPERTY", ""));
        }
        propWarning =
            "Invalid -Dflux.robotIdentity='"
                + rawProp.trim()
                + "' (expected one of "
                + String.join(", ", FluxContracts.KNOWN_ROBOT_IDS)
                + "); ";
        DriverStation.reportError(
            "RobotIdentity: " + propWarning + "falling back to hardware/tag resolution.", false);
      }
    }
    String halSerial = RobotController.getSerialNumber();
    String comments = readHalCommentsSafe();
    Path deployTag = Filesystem.getDeployDirectory().toPath().resolve(DEPLOY_TAG_FILENAME);
    DetectionResult resolved =
        detectResult(
            halSerial,
            comments,
            DEFAULT_DEVICETREE_SERIAL,
            DEFAULT_ROBORIO_PERSISTENT_TAG,
            DEFAULT_SYSTEMCORE_PERSISTENT_TAG,
            deployTag,
            HARDWARE_SERIAL_MAP);
    if (!propWarning.isEmpty()) {
      String combinedWarning =
          resolved.warning().isEmpty() ? propWarning.trim() : propWarning + resolved.warning();
      return recordResult(
          new DetectionResult(resolved.identity(), resolved.source(), combinedWarning));
    }
    return resolved;
  }

  /**
   * Resolves the active {@link RobotIdentity} across system property (sim), hardware hex serial
   * map, persistent identity tags, deploy tag, device-tree serial, and legacy HAL serial/comments
   * before falling back loudly to {@link #CHASSIS_3}.
   */
  public static RobotIdentity detect() {
    return detectResult().identity();
  }

  /** Deterministic overload preserved for unit/sim tests with a single persistent tag path. */
  public static RobotIdentity detect(
      String halSerial,
      String comments,
      Path devicetreeSerialPath,
      Path deployTagPath,
      Path persistentTagPath) {
    return detectResult(
            halSerial,
            comments,
            devicetreeSerialPath,
            persistentTagPath,
            null,
            deployTagPath,
            HARDWARE_SERIAL_MAP)
        .identity();
  }

  /** Full deterministic overload supporting roboRIO/SystemCore tag paths and hex serial maps. */
  public static RobotIdentity detect(
      String halSerial,
      String comments,
      Path devicetreeSerialPath,
      Path roborioPersistentTagPath,
      Path systemcorePersistentTagPath,
      Path deployTagPath,
      Map<String, RobotIdentity> serialMap) {
    return detectResult(
            halSerial,
            comments,
            devicetreeSerialPath,
            roborioPersistentTagPath,
            systemcorePersistentTagPath,
            deployTagPath,
            serialMap)
        .identity();
  }

  /** Full deterministic overload returning an immutable {@link DetectionResult}. */
  public static DetectionResult detectResult(
      String halSerial,
      String comments,
      Path devicetreeSerialPath,
      Path roborioPersistentTagPath,
      Path systemcorePersistentTagPath,
      Path deployTagPath,
      Map<String, RobotIdentity> serialMap) {
    Optional<RobotIdentity> fromHalSerialMap = resolveFromSerialMap(halSerial, serialMap);
    if (fromHalSerialMap.isPresent()) {
      return recordResult(new DetectionResult(fromHalSerialMap.get(), "HAL_SERIAL_MAP", ""));
    }

    DetectionResult fromRioTag =
        resolveExactTagFile(roborioPersistentTagPath, "ROBORIO_PERSISTENT_TAG");
    if (fromRioTag != null) {
      return recordResult(fromRioTag);
    }

    DetectionResult fromSystemCoreTag =
        resolveExactTagFile(systemcorePersistentTagPath, "SYSTEMCORE_PERSISTENT_TAG");
    if (fromSystemCoreTag != null) {
      return recordResult(fromSystemCoreTag);
    }

    DetectionResult fromDeployTag = resolveExactTagFile(deployTagPath, "DEPLOY_TAG");
    if (fromDeployTag != null) {
      return recordResult(fromDeployTag);
    }

    String devTreeRaw = readCleanText(devicetreeSerialPath);
    Optional<RobotIdentity> fromDevTreeMap = resolveFromSerialMap(devTreeRaw, serialMap);
    if (fromDevTreeMap.isPresent()) {
      return recordResult(new DetectionResult(fromDevTreeMap.get(), "DEVICETREE_SERIAL_MAP", ""));
    }
    Optional<RobotIdentity> fromDevTree = parseExplicitToken(devTreeRaw);
    if (fromDevTree.isPresent()) {
      return recordResult(new DetectionResult(fromDevTree.get(), "DEVICETREE_SERIAL", ""));
    }

    String combined =
        ((halSerial == null ? "" : halSerial) + " " + (comments == null ? "" : comments)).trim();
    Optional<RobotIdentity> fromHal = parseExplicitToken(combined);
    if (fromHal.isPresent()) {
      return recordResult(new DetectionResult(fromHal.get(), "HAL_SERIAL_OR_COMMENTS", ""));
    }

    String normalizedHal = normalizeSerial(halSerial);
    String serialDisplay = normalizedHal.isEmpty() ? "<blank>" : normalizedHal;
    String warning =
        "RobotIdentity: unrecognized controller serial '"
            + serialDisplay
            + "' and no valid identity tag found; falling back to bare-drivetrain CHASSIS_3"
            + " profile (Ghost Superstructure, 0 cameras). Write 'CHASSIS_3', 'FUEL', or 'CORAL'"
            + " to /home/lvuser/robot-identity.txt (or add serial to HARDWARE_SERIAL_MAP).";
    DriverStation.reportError(warning, false);
    return recordResult(new DetectionResult(DEFAULT_FALLBACK, DEFAULT_FALLBACK_SOURCE, warning));
  }

  private static DetectionResult recordResult(DetectionResult result) {
    LAST_RESULT.set(result);
    return result;
  }

  public static DetectionResult getLastDetectionResult() {
    return LAST_RESULT.get();
  }

  public static String getLastResolutionSource() {
    return LAST_RESULT.get().source();
  }

  public static boolean usedFallback() {
    return LAST_RESULT.get().usedFallback();
  }

  public static String getLastWarningMessage() {
    return LAST_RESULT.get().warning();
  }

  static Optional<RobotIdentity> resolveFromSerialMap(
      String rawSerial, Map<String, RobotIdentity> serialMap) {
    if (serialMap == null || serialMap.isEmpty()) {
      return Optional.empty();
    }
    String normalized = normalizeSerial(rawSerial);
    if (normalized.isEmpty()) {
      return Optional.empty();
    }
    RobotIdentity direct = serialMap.get(normalized);
    if (direct != null) {
      return Optional.of(direct);
    }
    for (Map.Entry<String, RobotIdentity> entry : serialMap.entrySet()) {
      if (normalized.equals(normalizeSerial(entry.getKey()))) {
        return Optional.of(entry.getValue());
      }
    }
    return Optional.empty();
  }

  static String normalizeSerial(String raw) {
    if (raw == null) {
      return "";
    }
    String cleaned = raw.replace("\0", "").trim().toUpperCase(Locale.ROOT);
    if (cleaned.startsWith("0X")) {
      cleaned = cleaned.substring(2);
    }
    return cleaned;
  }

  /**
   * Matches an exact or word-bounded robot identity token; rejects substring noise and ambiguous
   * multi-identity strings so legacy comments cannot shadow explicit identity files.
   */
  static Optional<RobotIdentity> parseExplicitToken(String raw) {
    if (raw == null || raw.isBlank()) {
      return Optional.empty();
    }
    String upper = raw.replace("\0", "").trim().toUpperCase(Locale.ROOT);
    Optional<RobotIdentity> exact = matchSingleToken(upper);
    if (exact.isPresent()) {
      return exact;
    }

    Set<RobotIdentity> matches = EnumSet.noneOf(RobotIdentity.class);
    for (String token : TOKEN_SPLIT_PATTERN.split(upper)) {
      if (token.isEmpty()) {
        continue;
      }
      matchSingleToken(token).ifPresent(matches::add);
    }
    if (matches.size() == 1) {
      return Optional.of(matches.iterator().next());
    }
    return Optional.empty();
  }

  private static DetectionResult resolveExactTagFile(Path tagPath, String sourceLabel) {
    String raw;
    try {
      // Only a genuinely absent tag allows a lower-priority CAN map. A dangling link is damage.
      if (tagPath == null || Files.notExists(tagPath, LinkOption.NOFOLLOW_LINKS)) {
        return null;
      }
      if (!Files.isRegularFile(tagPath)) {
        return invalidTag(tagPath, "<not a regular file>");
      }
      raw = Files.readString(tagPath, StandardCharsets.UTF_8);
    } catch (IOException | SecurityException ex) {
      return invalidTag(tagPath, "<unreadable: " + ex.getClass().getSimpleName() + ">");
    }
    raw = (raw.startsWith("\uFEFF") ? raw.substring(1) : raw).strip();
    if (raw.isEmpty() || raw.chars().anyMatch(Character::isISOControl)) {
      return invalidTag(tagPath, "<empty or damaged>");
    }
    Optional<RobotIdentity> exact = matchSingleToken(raw.toUpperCase(Locale.ROOT));
    if (exact.isPresent()) {
      return new DetectionResult(exact.get(), sourceLabel, "");
    }
    return invalidTag(tagPath, raw);
  }

  private static DetectionResult invalidTag(Path tagPath, String raw) {
    String warning =
        "RobotIdentity: invalid identity token '"
            + raw
            + "' in "
            + tagPath
            + " (expected exact token from "
            + String.join(", ", FluxContracts.KNOWN_ROBOT_IDS)
            + "); refusing silent fallback to another robot's CAN map.";
    DriverStation.reportError(warning, false);
    return new DetectionResult(DEFAULT_FALLBACK, INVALID_TAG_SOURCE, warning);
  }

  private static Optional<RobotIdentity> matchSingleToken(String token) {
    if (!FluxContracts.isKnownRobotId(token)) {
      return Optional.empty();
    }
    return Optional.of(RobotIdentity.valueOf(FluxContracts.normalizeRobotId(token)));
  }

  private static String readHalCommentsSafe() {
    try {
      // Remove getComments() after the WPILib 2027 GradleRIO cutover (deleted in allwpilib#9645).
      return RobotController.getComments();
    } catch (Throwable ignored) {
      return "";
    }
  }

  private static String readCleanText(Path path) {
    if (path == null) {
      return "";
    }
    try {
      if (!Files.exists(path)) {
        return "";
      }
      return Files.readString(path, StandardCharsets.UTF_8)
          .replace("\uFEFF", "")
          .replace("\0", "")
          .trim();
    } catch (Exception ignored) {
      return "";
    }
  }
}
