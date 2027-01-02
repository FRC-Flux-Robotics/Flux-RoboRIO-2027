package frc.simharness;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.fluxfig.FluxFig;
import frc.lib.fluxfig.FluxFig.MechanismSpec;
import frc.lib.util.BackTo2026Translator;
import frc.robot.util.ShotCalculator;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Tier 1 Verification Gate: Zero SmartDashboard/Preferences, Zero Per-Loop ControlRequest
 * Allocations, strict frc.lib vs. frc.robot separation for BackTo2026, and STUDENTS.md /
 * STUDENT-CHANGELOG.md synchronization.
 */
public class Tier1ArchitectureHygieneTest {

  @Test
  public void testZeroLegacyDashboardAndPreferencesCalls() throws IOException {
    int forbiddenCount = 0;
    try (Stream<Path> walk = Files.walk(Paths.get("src/main/java"))) {
      List<Path> files = walk.filter(p -> p.toString().endsWith(".java")).toList();
      for (Path p : files) {
        String content = Files.readString(p, StandardCharsets.UTF_8);
        if (content.contains("SmartDashboard.")
            || content.contains("SendableChooser")
            || content.contains("edu.wpi.first.wpilibj.Preferences")
            || content.contains("org.wpilib.preferences.Preferences")
            || content.contains("import java.awt.")
            || content.contains("import javax.imageio.")
            || content.contains("AutoSimVideoRenderer")) {
          forbiddenCount++;
        }
      }
    }
    PrecisionReporter.recordLowerIsBetter(
        1,
        "tier1_forbidden_dashboard_calls",
        "Forbidden SmartDashboard/Preferences",
        forbiddenCount,
        0.0,
        0.0,
        "calls");
    assertEquals(0, forbiddenCount, "SmartDashboard and Preferences are banned in 2027 code.");
  }

  @Test
  public void testZeroPerLoopControlRequestAllocations() throws IOException {
    int allocViolations = 0;
    try (Stream<Path> walk = Files.walk(Paths.get("src/main/java"))) {
      List<Path> files = walk.filter(p -> p.toString().endsWith(".java")).toList();
      for (Path p : files) {
        String content = Files.readString(p, StandardCharsets.UTF_8);
        if ((content.contains("new VelocityVoltage(")
                || content.contains("new PositionVoltage(")
                || content.contains("new MotionMagicExpoVoltage(")
                || content.contains("new VoltageOut("))
            && content.contains("periodic(")) {
          allocViolations++;
        }
        if (content.matches("(?s).*\\bimplements\\s+[^\\{]*\\bModuleIO\\b.*")
            && content.contains("new CurrentLimitsConfigs(")) {
          allocViolations++;
        }
        if (content.matches("(?s).*\\bimplements\\s+[^\\{]*\\bMechanismIO\\b.*")
            && content.contains("setPID(")
            && content.substring(content.indexOf("setPID(")).contains("new Slot0Configs(")) {
          allocViolations++;
        }
        for (String line : content.split("\\R")) {
          if (line.matches("^\\s*//\\s*[=-]{4,}.*")
              || line.matches("^\\s*//\\s*([0-9]+\\.|Step\\s+[0-9]+)\\s+.*")
              || line.matches(".*\\b[ms]_[a-zA-Z0-9_]+\\b.*")) {
            allocViolations++;
          }
        }
      }
    }
    PrecisionReporter.recordLowerIsBetter(
        1,
        "tier1_loop_allocations",
        "Per-Loop ControlRequest Allocs",
        allocViolations,
        0.0,
        0.0,
        "allocs");
    assertEquals(0, allocViolations);
  }

  @Test
  public void testFrcLibNeverImportsFrcRobotMechanisms() throws IOException {
    int boundaryViolations = 0;
    try (Stream<Path> walk = Files.walk(Paths.get("src/main/java/frc/lib"))) {
      List<Path> files = walk.filter(p -> p.toString().endsWith(".java")).toList();
      for (Path p : files) {
        String content = Files.readString(p, StandardCharsets.UTF_8);
        if (content.contains("import frc.robot.")) {
          boundaryViolations++;
        }
      }
    }
    assertEquals(
        0,
        boundaryViolations,
        "frc.lib.* (synced by backTo2026) must never import season-specific frc.robot.* classes.");
  }

  @Test
  public void testStudentDocsAndChangelogSynced() throws IOException {
    Path agentsMd = Paths.get("AGENTS.md");
    Path studentsMd = Paths.get("STUDENTS.md");
    Path changelogMd = Paths.get("STUDENT-CHANGELOG.md");
    Path classMapSvg = Paths.get("docs/class-map.svg");
    Path classMapHtml = Paths.get("docs/class-map.html");
    assertTrue(Files.exists(agentsMd), "AGENTS.md must exist");
    assertTrue(Files.exists(studentsMd), "STUDENTS.md must exist");
    assertTrue(Files.exists(changelogMd), "STUDENT-CHANGELOG.md must exist");
    assertTrue(Files.exists(classMapSvg), "docs/class-map.svg must exist");
    assertTrue(Files.exists(classMapHtml), "docs/class-map.html must exist");

    String agentsText = Files.readString(agentsMd, StandardCharsets.UTF_8);
    assertTrue(
        !agentsText.contains("(PLAN-2027.md)")
            && !agentsText.contains("(FRC-TEAMS.md)")
            && !agentsText.contains("(New_Robot/")
            && !agentsText.contains("copies `dist/fluxfig.jar` into `../"),
        "Per-repo AGENTS.md must be 100% standalone with no broken parent-workspace links or"
            + " cross-repo write instructions");

    String studentsText = Files.readString(studentsMd, StandardCharsets.UTF_8);
    String svgText = Files.readString(classMapSvg, StandardCharsets.UTF_8);
    int missingClasses = 0;
    try (Stream<Path> walk = Files.walk(Paths.get("src/main/java"))) {
      List<Path> files = walk.filter(p -> p.toString().endsWith(".java")).toList();
      for (Path p : files) {
        String name = p.getFileName().toString();
        String stem = name.substring(0, name.length() - 5);
        if (!studentsText.contains(name) || !svgText.contains(stem)) {
          missingClasses++;
        }
      }
    }
    PrecisionReporter.recordLowerIsBetter(
        1,
        "tier1_student_docs_missing",
        "Undocumented Classes in STUDENTS.md / class-map.svg",
        missingClasses,
        0.0,
        0.0,
        "classes");
    assertEquals(
        0, missingClasses, "Every class must be indexed in STUDENTS.md and docs/class-map.svg");
  }

  @Test
  public void testElasticLayoutsAndPathPlannerAssetsPresentAndValid() throws IOException {
    Path elasticComp = Paths.get("elastic-competition.json");
    Path elasticTest = Paths.get("elastic-test.json");
    Path ppSettings = Paths.get("src/main/deploy/pathplanner/settings.json");
    Path shopShuttlePath = Paths.get("src/main/deploy/pathplanner/paths/Shop_Center_Shuttle.path");
    Path preKickoffPath =
        Paths.get("src/main/deploy/pathplanner/paths/PreKickoff_2Piece_Template.path");

    assertTrue(Files.exists(elasticComp), "elastic-competition.json must exist");
    assertTrue(Files.exists(elasticTest), "elastic-test.json must exist");
    assertTrue(Files.exists(ppSettings), "pathplanner/settings.json must exist");
    assertTrue(Files.exists(shopShuttlePath), "Shop_Center_Shuttle.path must exist");
    assertTrue(Files.exists(preKickoffPath), "PreKickoff_2Piece_Template.path must exist");

    String compJson = Files.readString(elasticComp, StandardCharsets.UTF_8);
    String testJson = Files.readString(elasticTest, StandardCharsets.UTF_8);
    assertTrue(
        compJson.contains("/AdvantageKit/RealOutputs/PreMatch/ReadyToPlay"),
        "elastic-competition.json must bind to AdvantageKit PreMatch/ReadyToPlay");
    assertTrue(
        compJson.contains("/AdvantageKit/RealOutputs/Robot/MotionAllowedAtBoot")
            && compJson.contains("/AdvantageKit/RealOutputs/Robot/MotionLockoutReason"),
        "elastic-competition.json must expose boot motion lockout tiles");
    assertTrue(
        testJson.contains("/AdvantageKit/RealOutputs/PitCheck/Passed"),
        "elastic-test.json must bind to AdvantageKit PitCheck/Passed");
    for (String requiredTopic :
        List.of(
            "/AdvantageKit/RealOutputs/Robot/Identity",
            "/AdvantageKit/RealOutputs/Robot/MotionAllowedAtBoot",
            "/AdvantageKit/RealOutputs/Robot/MotionLockoutReason",
            "/AdvantageKit/RealOutputs/Phoenix/CanConfigFailures",
            "/AdvantageKit/RealOutputs/Drive/CanBusStatusOk",
            "/AdvantageKit/RealOutputs/Drive/CanBusUtilizationPct",
            "/AdvantageKit/RealOutputs/Drive/OdometryFrequencyHz",
            "/AdvantageKit/RealOutputs/Performance/TotalLoopMs",
            "/AdvantageKit/RealOutputs/Power/EffectiveBatteryVoltageV",
            "/AdvantageKit/RealOutputs/Drive/WheelRadiusCharacterizationMeters",
            "/AdvantageKit/Drive/Gyro/YawVelocityRadPerSec",
            "/FluxFig/Tuning/parameters/joystickSensitivity",
            "/FluxFig/Tuning/parameters/rotationSensitivity")) {
      assertTrue(
          testJson.contains(requiredTopic),
          "elastic-test.json must bind to live bring-up topic " + requiredTopic);
    }
    assertFalse(
        testJson.contains("/Tuning/Drive/JoystickCurve/"),
        "elastic-test.json must not reference dead /Tuning/Drive/JoystickCurve/* topics");
    assertTrue(
        !compJson.contains("/Preferences") && !testJson.contains("/Preferences"),
        "Elastic layouts must not reference legacy /Preferences widget");
  }

  @Test
  public void testRobotLifecycleAndAdvantageKitLoggerWired() throws IOException {
    String robotJava =
        Files.readString(Paths.get("src/main/java/frc/robot/Robot.java"), StandardCharsets.UTF_8);
    String identityJava =
        Files.readString(
            Paths.get("src/main/java/frc/robot/RobotIdentity.java"), StandardCharsets.UTF_8);
    String containerJava =
        Files.readString(
            Paths.get("src/main/java/frc/robot/RobotContainer.java"), StandardCharsets.UTF_8);
    String watchdogJava =
        Files.readString(
            Paths.get("src/main/java/frc/robot/ConfigChangeWatchdog.java"), StandardCharsets.UTF_8);
    String bindingsJava =
        Files.readString(
            Paths.get("src/main/java/frc/robot/OperatorBindings.java"), StandardCharsets.UTF_8);
    String powerJava =
        Files.readString(
            Paths.get("src/main/java/frc/robot/PowerProtectionLoop.java"), StandardCharsets.UTF_8);

    long containerLineCount =
        Files.readAllLines(Paths.get("src/main/java/frc/robot/RobotContainer.java")).size();
    int detectCallCount = countOccurrences(robotJava, "RobotIdentity.detect()");

    int missingHooks = 0;
    if (!robotJava.contains("SignalLogger.enableAutoLogging(false)")) missingHooks++;
    if (!robotJava.contains("WPILOGWriter") || !robotJava.contains("NT4Publisher")) missingHooks++;
    if (!robotJava.contains("Logger.start()")) missingHooks++;
    if (robotJava.indexOf("ConfigSHA256") < 0
        || robotJava.indexOf("ConfigSHA256") > robotJava.indexOf("Logger.start()")) {
      missingHooks++;
    }
    if (!robotJava.contains("setBrownoutVoltage(")
        || !robotJava.contains("LiveWindow.disableAllTelemetry()")
        || !robotJava.contains("LoggedPowerDistribution")
        || !robotJava.contains("writeRobotStateFile(")
        || !robotJava.contains("testInit(")) {
      missingHooks++;
    }
    if (detectCallCount != 1
        || !identityJava.contains("/sys/firmware/devicetree/base/serial-number")
        || !identityJava.contains("/home/lvuser/robot-identity.txt")) {
      missingHooks++;
    }
    if (!robotJava.contains("autonomousInit(") || !robotJava.contains("teleopInit("))
      missingHooks++;
    if (robotJava.indexOf("updateVisionOrientation()") < 0
        || robotJava.indexOf("updateVisionOrientation()")
            > robotJava.indexOf("CommandScheduler.getInstance().run()")) {
      missingHooks++;
    }
    if (containerJava.contains("fluxFig.reloadIfChanged()")
        || !watchdogJava.contains("FluxFig/RestartRequired")) {
      missingHooks++;
    }
    if (!bindingsJava.contains(".b())") || !bindingsJava.contains("isPitTestAllowed")) {
      missingHooks++;
    }
    String photonVisionJava =
        Files.readString(
            Paths.get("src/main/java/frc/lib/vision/VisionIOPhotonVision.java"),
            StandardCharsets.UTF_8);
    if (photonVisionJava.contains("hasReplaySource(")) missingHooks++;
    if (!containerJava.contains("setRobotOrientation(")) missingHooks++;
    if (!powerJava.contains("getBatteryVoltage()")) missingHooks++;
    if (containerLineCount >= 450) missingHooks++;

    PrecisionReporter.recordLowerIsBetter(
        1,
        "tier1_missing_lifecycle_hooks",
        "Missing Robot/Logger/Lifecycle Hooks",
        missingHooks,
        0.0,
        0.0,
        "hooks");

    assertEquals(
        0,
        missingHooks,
        "All Robot/Logger/Lifecycle hooks must be wired (containerLines="
            + containerLineCount
            + ", detectCalls="
            + detectCallCount
            + ")");
    assertTrue(
        containerLineCount < 450,
        "RobotContainer.java must stay decomposed strictly < 450 lines (actual="
            + containerLineCount
            + ")");
    assertEquals(
        1, detectCallCount, "Robot.java must call RobotIdentity.detect() exactly once per boot");
  }

  private static int countOccurrences(String text, String token) {
    int count = 0;
    int idx = 0;
    while ((idx = text.indexOf(token, idx)) >= 0) {
      count++;
      idx += token.length();
    }
    return count;
  }

  @Test
  public void testBackTo2026SourceTranslatorAndDirectorySync() throws IOException {
    String sample2027 =
        "import com.ctre.phoenix6.CANBus;\n"
            + "import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;\n"
            + "import java.util.ArrayList;\n"
            + "import java.util.List;\n"
            + "import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;\n"
            + "import org.wpilib.command2.Command;\n"
            + "import org.wpilib.command2.button.CommandGamepad;\n"
            + "import org.wpilib.driverstation.Alliance;\n"
            + "import org.wpilib.driverstation.DriverStationErrors;\n"
            + "import org.wpilib.driverstation.MatchState;\n"
            + "import org.wpilib.driverstation.RobotState;\n"
            + "import org.wpilib.fields.Field;\n"
            + "import org.wpilib.fields.Fields;\n"
            + "import org.wpilib.framework.RobotBase;\n"
            + "import org.wpilib.hardware.bus.CANPort;\n"
            + "import org.wpilib.hardware.hal.HAL;\n"
            + "import org.wpilib.math.geometry.Pose2d;\n"
            + "import org.wpilib.math.geometry.Rotation2d;\n"
            + "import org.wpilib.math.kinematics.ChassisVelocities;\n"
            + "import org.wpilib.math.kinematics.SwerveModuleVelocity;\n"
            + "import org.wpilib.math.linalg.Matrix;\n"
            + "import org.wpilib.math.linalg.VecBuilder;\n"
            + "import org.wpilib.math.system.DCMotor;\n"
            + "import org.wpilib.math.util.MathUtil;\n"
            + "import org.wpilib.math.util.Units;\n"
            + "import org.wpilib.simulation.DCMotorSim;\n"
            + "import org.wpilib.system.Filesystem;\n"
            + "import org.wpilib.system.RobotController;\n"
            + "import org.wpilib.system.Timer;\n"
            + "public class Sample {\n"
            + "  LoggedNetworkChooser<Command> c;\n"
            + "  LoggedNetworkChooser<Command> autoChooser;\n"
            + "  CommandGamepad driverController;\n"
            + "  CANBus bus = new CANBus(CANPort.CAN_S2);\n"
            + "  SwerveDrivetrainConstants dr = new SwerveDrivetrainConstants().withNetwork(new"
            + " CANBus(CANPort.CAN_S0));\n"
            + "  SwerveDrivetrainConstants dr2 = new"
            + " SwerveDrivetrainConstants().withNetwork(bus);\n"
            + "  boolean d = RobotState.isDisabled() && RobotState.isFMSAttached();\n"
            + "  Object a = MatchState.getAlliance().orElse(Alliance.RED);\n"
            + "  Pose2d p = Pose2d.ZERO;\n"
            + "  Rotation2d r = Rotation2d.ZERO;\n"
            + "  SwerveModuleVelocity v = kinematics.toSwerveModuleVelocities(new"
            + " ChassisVelocities())[0];\n"
            + "  Field f = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);\n"
            + "  double nowSec = Timer.getTimestamp();\n"
            + "  double fpgaSec = RobotController.getTime() / 1.0e9;\n"
            + "  void bind() {\n"
            + "    List<String> items = new ArrayList<>();\n"
            + "    items.add(\"keep-list-add\");\n"
            + "    c.addDefault(\"Auto\", null);\n"
            + "    c.add(\"Other\", null);\n"
            + "    autoChooser.addDefault(\"Main\", null);\n"
            + "    autoChooser.add(\"Alt\", null);\n"
            + "    DriverStationErrors.reportWarning(\"warn\", false);\n"
            + "    driverController.faceDown(); driverController.faceUp();\n"
            + "  }\n"
            + "}\n";

    String translated2026 = BackTo2026Translator.translate2027To2026(sample2027);
    assertTrue(translated2026.contains("import edu.wpi.first.wpilibj2.command.Command;"));
    assertTrue(
        translated2026.contains(
            "import edu.wpi.first.wpilibj2.command.button.CommandXboxController;"));
    assertTrue(translated2026.contains("import edu.wpi.first.apriltag.AprilTagFieldLayout;"));
    assertTrue(translated2026.contains("import edu.wpi.first.apriltag.AprilTagFields;"));
    assertTrue(translated2026.contains("import edu.wpi.first.wpilibj.DriverStation;"));
    assertTrue(translated2026.contains("import edu.wpi.first.wpilibj.DriverStation.Alliance;"));
    assertTrue(translated2026.contains("import edu.wpi.first.wpilibj.RobotBase;"));
    assertTrue(translated2026.contains("import edu.wpi.first.hal.HAL;"));
    assertTrue(translated2026.contains("import edu.wpi.first.math.Matrix;"));
    assertTrue(translated2026.contains("import edu.wpi.first.math.VecBuilder;"));
    assertTrue(translated2026.contains("import edu.wpi.first.math.system.plant.DCMotor;"));
    assertTrue(translated2026.contains("import edu.wpi.first.math.MathUtil;"));
    assertTrue(translated2026.contains("import edu.wpi.first.math.util.Units;"));
    assertTrue(translated2026.contains("import edu.wpi.first.wpilibj.simulation.DCMotorSim;"));
    assertTrue(translated2026.contains("import edu.wpi.first.wpilibj.Filesystem;"));
    assertTrue(translated2026.contains("import edu.wpi.first.wpilibj.RobotController;"));
    assertTrue(translated2026.contains("import edu.wpi.first.wpilibj.Timer;"));
    assertTrue(translated2026.contains("LoggedDashboardChooser<Command> c;"));
    assertTrue(translated2026.contains("CommandXboxController driverController;"));
    assertTrue(translated2026.contains("new CANBus(\"can_s2\")"));
    assertTrue(translated2026.contains(".withCANBusName(\"can_s0\")"));
    assertTrue(translated2026.contains(".withCANBusName(bus.getName())"));
    assertTrue(
        translated2026.contains("DriverStation.isDisabled() && DriverStation.isFMSAttached()"));
    assertTrue(translated2026.contains("DriverStation.getAlliance().orElse(Alliance.Red)"));
    assertTrue(
        translated2026.contains("Pose2d.kZero") && translated2026.contains("Rotation2d.kZero"));
    assertTrue(
        translated2026.contains(
            "SwerveModuleState v = kinematics.toSwerveModuleStates(new ChassisSpeeds())[0];"));
    assertTrue(
        translated2026.contains(
            "AprilTagFieldLayout f ="
                + " AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);"));
    assertTrue(translated2026.contains("double nowSec = Timer.getFPGATimestamp();"));
    assertTrue(translated2026.contains("double fpgaSec = RobotController.getFPGATime() / 1.0e6;"));
    assertTrue(translated2026.contains("items.add(\"keep-list-add\");"));
    assertTrue(translated2026.contains("c.addDefaultOption(\"Auto\", null);"));
    assertTrue(translated2026.contains("c.addOption(\"Other\", null);"));
    assertTrue(translated2026.contains("autoChooser.addDefaultOption(\"Main\", null);"));
    assertTrue(translated2026.contains("autoChooser.addOption(\"Alt\", null);"));
    assertTrue(translated2026.contains("DriverStation.reportWarning(\"warn\", false);"));
    assertTrue(translated2026.contains("driverController.a(); driverController.y();"));

    String roundTrip2027 = BackTo2026Translator.translate2026To2027(translated2026);
    assertEquals(sample2027, roundTrip2027, "2027 -> 2026 -> 2027 translation must be lossless");
    assertEquals(
        translated2026,
        BackTo2026Translator.translate2027To2026(translated2026),
        "translate2027To2026 must be idempotent on already-translated 2026 source");
    assertEquals(
        roundTrip2027,
        BackTo2026Translator.translate2026To2027(roundTrip2027),
        "translate2026To2027 must be idempotent on already-translated 2027 source");

    Path stageDir = Paths.get("build/backTo2026-test/src/main/java/frc/lib");
    int stagedCount =
        BackTo2026Translator.translateDirectory2027To2026(
            Paths.get("src/main/java/frc/lib"), stageDir);
    assertTrue(stagedCount >= 41, "Expected at least 41 shared frc.lib.* classes staged");

    int untranslatedCount = 0;
    if (translated2026.contains("org.wpilib.")
        || translated2026.contains("ChassisVelocities")
        || translated2026.contains("SwerveModuleVelocity")
        || translated2026.contains("CANPort.")
        || translated2026.contains("CANBus.system")
        || translated2026.contains("LoggedNetworkChooser")
        || translated2026.contains("CommandGamepad")
        || translated2026.contains("RobotState.")
        || translated2026.contains("MatchState.")
        || translated2026.contains("DriverStationErrors.")
        || translated2026.contains("Timer.getTimestamp()")) {
      untranslatedCount++;
    }
    try (Stream<Path> walk = Files.walk(stageDir)) {
      List<Path> stagedFiles = walk.filter(p -> p.toString().endsWith(".java")).toList();
      for (Path p : stagedFiles) {
        if (p.getFileName().toString().equals("BackTo2026Translator.java")) continue;
        String text = Files.readString(p, StandardCharsets.UTF_8);
        if (text.contains("import org.wpilib.")
            || text.contains("ChassisVelocities")
            || text.contains("SwerveModuleVelocity")) {
          untranslatedCount++;
        }
        String as2027 = BackTo2026Translator.translate2026To2027(text);
        if (as2027.contains("edu.wpi.first.") || as2027.contains("Rotation2d.k")) {
          untranslatedCount++;
        }
        assertEquals(
            as2027,
            BackTo2026Translator.translate2026To2027(as2027),
            "translate2026To2027 must be idempotent for " + p.getFileName());
        String roundTripReal = BackTo2026Translator.translate2027To2026(as2027);
        assertEquals(
            text,
            roundTripReal,
            "Round-trip 2026->2027->2026 must be lossless for " + p.getFileName());
      }
    }

    PrecisionReporter.recordLowerIsBetter(
        1,
        "tier1_backto2026_untranslated",
        "BackTo2026 Untranslated 2027 Tokens",
        untranslatedCount,
        0.0,
        0.0,
        "tokens");
    assertEquals(0, untranslatedCount, "Zero untranslated 2027 tokens allowed after backTo2026");

    String buildGradle = Files.readString(Paths.get("build.gradle"), StandardCharsets.UTF_8);
    assertTrue(
        buildGradle.contains("generateFluxPkgManifest")
            && buildGradle.contains("\"targetPlatform\": \"roborio-2026\"")
            && buildGradle.contains("(!gitAvailable || gitDirty) ? \"EXPERIMENTAL\"")
            && buildGradle.contains("_fluxpkg.zip")
            && buildGradle.contains("from(\"$buildDir/tmp/fluxpkg/manifest.json\")"),
        "build.gradle must generate manifest.json with targetPlatform=roborio-2026, EXPERIMENTAL"
            + " dirty/unknown-git channel guard, and package into _fluxpkg.zip");

    // Semantic FluxFig record assertions (replacing brittle raw CSV substring checks)
    FluxFig fig = FluxFig.load(Paths.get("src/main/deploy/configs"), "FUEL");
    assertTrue(
        fig.validateStrict().isEmpty(), "Deployed FluxFig configs must pass validateStrict()");
    MechanismSpec compElevator = fig.getMechanismSpec("COMP_2027", "ElevatorLeader");
    assertEquals("ELEVATOR_STATIC", compElevator.gravityType());
    assertEquals(11, compElevator.followerMotorId());
    assertTrue(compElevator.moiKgM2() > 0.0);

    MechanismSpec fuelDrive = fig.getMechanismSpec("FUEL", "SwerveDriveFL");
    assertEquals(6.3947, fuelDrive.gearRatio(), 1e-3);
    assertEquals(0.90, fuelDrive.kP(), 1e-3);
    assertEquals(0.79, fuelDrive.kV(), 1e-3);
    assertTrue(fuelDrive.statorLimitAmps() <= 60.0 && fuelDrive.supplyLimitAmps() <= 40.0);

    for (String mech : List.of("Intake", "Tilter", "Indexer", "Feeder", "Shooter", "Hood")) {
      MechanismSpec spec = fig.getMechanismSpec("FUEL", mech);
      assertEquals("Mech", spec.canBus(), "FUEL " + mech + " must reside on Mech CANivore");
      assertTrue(spec.statorLimitAmps() <= 60.0 && spec.supplyLimitAmps() <= 40.0);
      assertTrue(spec.moiKgM2() > 0.0, "FUEL " + mech + " must declare positive moiKgM2");
    }
    assertEquals("NONE", fig.getMechanismSpec("FUEL", "Tilter").gravityType());
    assertEquals("NONE", fig.getMechanismSpec("FUEL", "Hood").gravityType());

    ShotCalculator shotCalc = ShotCalculator.fromFluxFig(fig);
    assertFalse(shotCalc.isEmpty(), "range_table.csv must populate ShotCalculator");
    assertEquals(33.33, shotCalc.getShortRangePreset().shooterRps(), 1e-2);
    assertEquals(0.0, shotCalc.getShortRangePreset().hoodRotations(), 1e-2);
    assertEquals(40.00, shotCalc.getLongRangePreset().shooterRps(), 1e-2);
    assertEquals(8.85, shotCalc.getLongRangePreset().hoodRotations(), 1e-2);
  }

  @Test
  public void testForwardTo2027DirectoryAndCliStaging(@TempDir Path tempDir) throws IOException {
    Path stagedMain = tempDir.resolve("src/main/java");
    Path stagedTest = tempDir.resolve("src/test/java");
    int mainCount =
        BackTo2026Translator.translateDirectory2026To2027(Paths.get("src/main/java"), stagedMain);
    assertTrue(mainCount >= 64, "Expected at least 64 main Java files staged, got " + mainCount);

    BackTo2026Translator.main(
        new String[] {"--forward", "src/test/java", stagedTest.toAbsolutePath().toString()});
    long testCount;
    try (Stream<Path> walk = Files.walk(stagedTest)) {
      testCount =
          walk.filter(p -> Files.isRegularFile(p) && p.toString().endsWith(".java")).count();
    }
    assertTrue(testCount >= 14, "Expected at least 14 test Java files staged, got " + testCount);

    assertThrows(
        IllegalArgumentException.class,
        () ->
            BackTo2026Translator.main(
                new String[] {"--bogus", "src/main/java", stagedMain.toString()}));
    assertThrows(
        IllegalArgumentException.class,
        () -> BackTo2026Translator.main(new String[] {"--forward", "src/main/java"}));

    Path roundTripMain = tempDir.resolve("roundtrip-main");
    int roundTripCount =
        BackTo2026Translator.translateDirectory2027To2026(stagedMain, roundTripMain);
    assertEquals(mainCount, roundTripCount);

    try (Stream<Path> walk = Files.walk(stagedMain)) {
      List<Path> stagedFiles =
          walk.filter(p -> Files.isRegularFile(p) && p.toString().endsWith(".java")).toList();
      assertEquals(mainCount, stagedFiles.size());
      for (Path stagedFile : stagedFiles) {
        Path rel = stagedMain.relativize(stagedFile);
        String original =
            Files.readString(Paths.get("src/main/java").resolve(rel), StandardCharsets.UTF_8);
        String roundTripped = Files.readString(roundTripMain.resolve(rel), StandardCharsets.UTF_8);
        assertEquals(original, roundTripped, "Directory round-trip mismatch for " + rel);
        if (!stagedFile.getFileName().toString().equals("BackTo2026Translator.java")) {
          String forward = Files.readString(stagedFile, StandardCharsets.UTF_8);
          assertFalse(
              forward.contains("import edu.wpi.first."),
              "Staged 2027 file must not retain edu.wpi.first imports: " + rel);
        }
      }
    }

    String buildGradle = Files.readString(Paths.get("build.gradle"), StandardCharsets.UTF_8);
    assertTrue(
        buildGradle.contains("tasks.register('forwardTo2027')")
            && buildGradle.contains("\"--forward\"")
            && buildGradle.contains("buildDir/forwardTo2027"),
        "build.gradle forwardTo2027 task must stage translated files into build/forwardTo2027");
  }

  @Test
  public void testBackTo2026LegacyNormalizationsAndIdempotence() {
    String legacy2027 =
        "import org.wpilib.vision.apriltag.Fields;\n"
            + "import org.wpilib.vision.apriltag.AprilTagFieldLayout;\n"
            + "import org.wpilib.hal.HAL;\n"
            + "import org.wpilib.wpilibj.Timer;\n"
            + "import org.wpilib.wpilibj.simulation.DCMotorSim;\n"
            + "import org.wpilib.wpilibj2.command.Command;\n"
            + "public class Legacy {\n"
            + "  CANBus b1 = CANBus.systemcore(0);\n"
            + "  CANBus b2 = CANBus.systemCore(2);\n"
            + "  boolean fms = MatchState.isFMSAttached();\n"
            + "  Object f = Fields.k2026RebuiltWelded;\n"
            + "}\n";

    String translated = BackTo2026Translator.translate2027To2026(legacy2027);
    assertTrue(!translated.contains("org.wpilib."));
    assertTrue(!translated.contains("CANBus.system"));
    assertTrue(!translated.contains("MatchState."));
    assertTrue(translated.contains("import edu.wpi.first.apriltag.AprilTagFields;"));
    assertTrue(translated.contains("import edu.wpi.first.apriltag.AprilTagFieldLayout;"));
    assertTrue(translated.contains("import edu.wpi.first.hal.HAL;"));
    assertTrue(translated.contains("import edu.wpi.first.wpilibj.Timer;"));
    assertTrue(translated.contains("import edu.wpi.first.wpilibj.simulation.DCMotorSim;"));
    assertTrue(translated.contains("import edu.wpi.first.wpilibj2.command.Command;"));
    assertTrue(translated.contains("new CANBus(\"can_s0\")"));
    assertTrue(translated.contains("new CANBus(\"can_s2\")"));
    assertTrue(translated.contains("DriverStation.isFMSAttached()"));
    assertTrue(translated.contains("AprilTagFields.k2026RebuiltWelded"));
    assertEquals(
        translated,
        BackTo2026Translator.translate2027To2026(translated),
        "Legacy normalization output must be idempotent");
  }

  @Test
  public void testBackTo2026CommentsStringsNestedGenericsAndPlurals() {
    String edge2026 =
        "import edu.wpi.first.apriltag.AprilTagFieldLayout;\n"
            + "import edu.wpi.first.apriltag.AprilTagFields;\n"
            + "import edu.wpi.first.math.kinematics.SwerveModuleState;\n"
            + "import edu.wpi.first.wpilibj.DriverStation;\n"
            + "import java.util.ArrayList;\n"
            + "import java.util.List;\n"
            + "import java.util.function.Supplier;\n"
            + "import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;\n"
            + "import edu.wpi.first.wpilibj2.command.Command;\n"
            + "public class EdgeCases {\n"
            + "  // Field centric, robot centric\n"
            + "  // Field layout notes & DriverStation.java\n"
            + "  String msg = \"Field origin, calibrated\";\n"
            + "  LoggedDashboardChooser<Supplier<Command>> nestedPicker;\n"
            + "  List<String> itemsInChooser = new ArrayList<>();\n"
            + "  SwerveModuleState[] desiredSwerveModuleStates = new SwerveModuleState[4];\n"
            + "  public AprilTagFieldLayout getTagLayout() {\n"
            + "    return AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);\n"
            + "  }\n"
            + "  void test(Object o) {\n"
            + "    AprilTagFieldLayout x = (AprilTagFieldLayout) o;\n"
            + "    AprilTagFieldLayout.OriginPosition p ="
            + " AprilTagFieldLayout.OriginPosition.kBlueWall;\n"
            + "    itemsInChooser.add(\"NotAChooserCall\");\n"
            + "    nestedPicker.addOption(\"C\", () -> null);\n"
            + "    boolean red = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) =="
            + " DriverStation.Alliance.Red;\n"
            + "  }\n"
            + "}\n";

    String as2027 = BackTo2026Translator.translate2026To2027(edge2026);
    assertTrue(as2027.contains("// Field centric, robot centric"));
    assertTrue(as2027.contains("// Field layout notes & DriverStation.java"));
    assertTrue(as2027.contains("\"Field origin, calibrated\""));
    assertTrue(as2027.contains("LoggedNetworkChooser<Supplier<Command>> nestedPicker;"));
    assertTrue(as2027.contains("itemsInChooser.add(\"NotAChooserCall\");"));
    assertTrue(as2027.contains("nestedPicker.add(\"C\", () -> null);"));
    assertTrue(!as2027.contains("Velocitys"));
    assertTrue(as2027.contains("SwerveModuleVelocity[] desiredSwerveModuleVelocities"));
    assertTrue(as2027.contains("public Field getTagLayout()"));
    assertTrue(as2027.contains("(Field) o"));
    assertTrue(as2027.contains("Field.OriginPosition p = Field.OriginPosition.kBlueWall;"));
    assertTrue(!as2027.contains("DriverStation.Alliance"));
    assertEquals(
        edge2026,
        BackTo2026Translator.translate2027To2026(as2027),
        "Edge-case round-trip 2026->2027->2026 must be lossless");

    String inline2027 =
        "public class InlineDs {\n"
            + "  boolean fms = org.wpilib.driverstation.RobotState.isFMSAttached();\n"
            + "}\n";
    String inline2026 = BackTo2026Translator.translate2027To2026(inline2027);
    assertTrue(!inline2026.contains("edu.wpi.first.wpilibj.driverstation."));
    assertTrue(inline2026.contains("edu.wpi.first.wpilibj.DriverStation.isFMSAttached()"));
  }

  @Test
  public void testCommittedReplayFixturesHaveZeroWorkstationPathLeaks() throws IOException {
    Path replayDir = Paths.get("src/test/resources/replay");
    assertTrue(Files.isDirectory(replayDir), "Missing replay fixtures directory: " + replayDir);
    List<Path> fixtures;
    try (Stream<Path> walk = Files.walk(replayDir)) {
      fixtures =
          walk.filter(p -> Files.isRegularFile(p) && p.toString().endsWith(".wpilog")).toList();
    }
    assertTrue(!fixtures.isEmpty(), "Expected at least one committed .wpilog replay fixture");
    for (Path fixture : fixtures) {
      auditWpilogAdr005Clean(fixture);
    }
  }

  @Test
  public void testFluxPkgManifestHasZeroAdr005LeaksAndValidConfigSha() throws IOException {
    Path buildGradle = Paths.get("build.gradle");
    String gradleText = Files.readString(buildGradle, StandardCharsets.UTF_8);
    assertFalse(
        gradleText.contains("getHostName(") || gradleText.contains("InetAddress.getLocalHost"),
        "build.gradle generateFluxPkgManifest must never embed"
            + " InetAddress.getLocalHost().getHostName()");

    Path stagedManifest = Paths.get("build/tmp/fluxpkg/manifest.json");
    assertTrue(
        Files.isRegularFile(stagedManifest),
        "Expected generated manifest.json at "
            + stagedManifest
            + " (test must depend on generateFluxPkgManifest)");
    auditFluxPkgManifestJson(
        stagedManifest, Files.readString(stagedManifest, StandardCharsets.UTF_8));

    Path packagesDir = Paths.get("build/packages");
    if (Files.isDirectory(packagesDir)) {
      List<Path> zips;
      try (Stream<Path> walk = Files.list(packagesDir)) {
        zips =
            walk.filter(p ->
                    Files.isRegularFile(p) && p.getFileName().toString().endsWith("_fluxpkg.zip"))
                .toList();
      }
      for (Path zipPath : zips) {
        try (ZipFile zf = new ZipFile(zipPath.toFile())) {
          ZipEntry entry = zf.getEntry("manifest.json");
          assertTrue(entry != null, "Missing manifest.json inside " + zipPath.getFileName());
          String json = new String(zf.getInputStream(entry).readAllBytes(), StandardCharsets.UTF_8);
          auditFluxPkgManifestJson(zipPath, json);
        }
      }
    }
  }

  private static void auditFluxPkgManifestJson(Path source, String json) {
    String usrLocalGoogle = "/usr/" + "local/google";
    String corpHost = "." + "c.googlers" + ".com";
    String corpAltHost = "." + "corp.googlers" + ".com";
    String depotGoogle3 = "//" + "depot/google3";
    String googleSrc = "/google/" + "src/";
    String activeUser = System.getProperty("user.name", "").trim();
    Pattern nonRobotHome =
        Pattern.compile(
            "/home/(?!(?:lvuser|systemcore)(?:/|$|\\s))[a-z0-9._-]+", Pattern.CASE_INSENSITIVE);
    Pattern macUsersHome = Pattern.compile("/Users/[a-z0-9._-]+", Pattern.CASE_INSENSITIVE);

    assertAdr005CleanText(
        source,
        "manifest.json",
        json,
        usrLocalGoogle,
        corpHost,
        corpAltHost,
        depotGoogle3,
        googleSrc,
        activeUser,
        nonRobotHome,
        macUsersHome);
    assertFalse(
        json.toLowerCase(java.util.Locale.ROOT).contains("c:\\users\\"),
        source.getFileName() + " manifest.json contains Windows user path");

    Matcher shaMatcher = Pattern.compile("\"configSha\"\\s*:\\s*\"([^\"]+)\"").matcher(json);
    assertTrue(
        shaMatcher.find(),
        source.getFileName() + " manifest.json missing valid quoted configSha field");
    String configSha = shaMatcher.group(1);
    assertTrue(
        configSha.matches("[0-9a-fA-F]{8}") && !"00000000".equals(configSha),
        source.getFileName() + " manifest.json has invalid or fail-open configSha: " + configSha);

    Matcher authorMatcher = Pattern.compile("\"authorLaptop\"\\s*:\\s*\"([^\"]*)\"").matcher(json);
    assertTrue(
        authorMatcher.find(), source.getFileName() + " manifest.json missing authorLaptop field");
    String author = authorMatcher.group(1);
    assertTrue(
        !author.isBlank(), source.getFileName() + " manifest.json authorLaptop must be non-blank");
    if (!activeUser.isBlank()
        && !"lvuser".equalsIgnoreCase(activeUser)
        && !"root".equalsIgnoreCase(activeUser)
        && !"runner".equalsIgnoreCase(activeUser)
        && !"cloudbuild".equalsIgnoreCase(activeUser)
        && !"local".equalsIgnoreCase(activeUser)) {
      assertFalse(
          author.trim().equalsIgnoreCase(activeUser),
          source.getFileName() + " manifest.json authorLaptop leaks active workstation username");
    }
  }

  private static void auditWpilogAdr005Clean(Path file) throws IOException {
    byte[] data = Files.readAllBytes(file);
    assertTrue(data.length >= 12, "WPILOG header truncated: " + file.getFileName());
    assertEquals(
        "WPILOG",
        new String(data, 0, 6, StandardCharsets.US_ASCII),
        "Invalid WPILOG magic: " + file.getFileName());

    // Build forbidden path patterns dynamically so this source file remains air-gapped.
    String usrLocalGoogle = "/usr/" + "local/google";
    String corpHost = "." + "c.googlers" + ".com";
    String corpAltHost = "." + "corp.googlers" + ".com";
    String depotGoogle3 = "//" + "depot/google3";
    String googleSrc = "/google/" + "src/";
    String activeUser = System.getProperty("user.name", "").trim();
    Pattern nonRobotHome =
        Pattern.compile(
            "/home/(?!(?:lvuser|systemcore)(?:/|$|\\s))[a-z0-9._-]+", Pattern.CASE_INSENSITIVE);
    Pattern macUsersHome = Pattern.compile("/Users/[a-z0-9._-]+", Pattern.CASE_INSENSITIVE);

    ByteBuffer buf = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
    int extraLen = buf.getInt(8);
    assertTrue(
        extraLen >= 0 && 12 + extraLen <= data.length,
        "Malformed WPILOG header in " + file.getFileName());
    if (extraLen > 0) {
      String extra = new String(data, 12, extraLen, StandardCharsets.UTF_8);
      assertAdr005CleanText(
          file,
          "header-extra",
          extra,
          usrLocalGoogle,
          corpHost,
          corpAltHost,
          depotGoogle3,
          googleSrc,
          activeUser,
          nonRobotHome,
          macUsersHome);
    }

    int pos = 12 + extraLen;
    Map<Integer, String> entryNames = new LinkedHashMap<>();
    Map<Integer, String> entryTypes = new LinkedHashMap<>();
    int recordIdx = 0;
    while (pos + 4 <= data.length) {
      int hdr = data[pos++] & 0xFF;
      int idLen = (hdr & 0x03) + 1;
      int szLen = ((hdr >> 2) & 0x03) + 1;
      int tsLen = ((hdr >> 4) & 0x07) + 1;
      if (pos + idLen + szLen + tsLen > data.length) {
        break;
      }
      int eid = (int) readUnsignedLe(data, pos, idLen);
      pos += idLen;
      int sz = (int) readUnsignedLe(data, pos, szLen);
      pos += szLen;
      pos += tsLen;
      if (sz < 0 || pos + sz > data.length) {
        break;
      }
      recordIdx++;
      if (eid == 0 && sz >= 1) {
        int ctrl = data[pos] & 0xFF;
        if (ctrl == 0 && sz >= 9) {
          int newEid = buf.getInt(pos + 1);
          int nameLen = buf.getInt(pos + 5);
          int nameStart = pos + 9;
          int typeLenPos = nameStart + nameLen;
          if (nameLen >= 0 && typeLenPos + 4 <= pos + sz) {
            String name = new String(data, nameStart, nameLen, StandardCharsets.UTF_8);
            int typeLen = buf.getInt(typeLenPos);
            int typeStart = typeLenPos + 4;
            int metaLenPos = typeStart + typeLen;
            if (typeLen >= 0 && metaLenPos <= pos + sz) {
              String type = new String(data, typeStart, typeLen, StandardCharsets.UTF_8);
              entryNames.put(newEid, name);
              entryTypes.put(newEid, type);
              assertAdr005CleanText(
                  file,
                  "start-name#" + recordIdx,
                  name,
                  usrLocalGoogle,
                  corpHost,
                  corpAltHost,
                  depotGoogle3,
                  googleSrc,
                  activeUser,
                  nonRobotHome,
                  macUsersHome);
              if (metaLenPos + 4 <= pos + sz) {
                int metaLen = buf.getInt(metaLenPos);
                int metaStart = metaLenPos + 4;
                if (metaLen > 0 && metaStart + metaLen <= pos + sz) {
                  String meta = new String(data, metaStart, metaLen, StandardCharsets.UTF_8);
                  assertAdr005CleanText(
                      file,
                      "start-meta#" + recordIdx,
                      meta,
                      usrLocalGoogle,
                      corpHost,
                      corpAltHost,
                      depotGoogle3,
                      googleSrc,
                      activeUser,
                      nonRobotHome,
                      macUsersHome);
                }
              }
            }
          }
        }
      } else {
        String name = entryNames.getOrDefault(eid, "entry#" + eid);
        String type = entryTypes.get(eid);
        if ("string".equals(type) || "json".equals(type)) {
          String val = new String(data, pos, sz, StandardCharsets.UTF_8);
          assertAdr005CleanText(
              file,
              name + "#" + recordIdx,
              val,
              usrLocalGoogle,
              corpHost,
              corpAltHost,
              depotGoogle3,
              googleSrc,
              activeUser,
              nonRobotHome,
              macUsersHome);
        } else if ("string[]".equals(type) && sz >= 4) {
          int count = buf.getInt(pos);
          int cursor = pos + 4;
          for (int i = 0; i < count && cursor + 4 <= pos + sz; i++) {
            int itemLen = buf.getInt(cursor);
            cursor += 4;
            if (itemLen < 0 || cursor + itemLen > pos + sz) {
              break;
            }
            String item = new String(data, cursor, itemLen, StandardCharsets.UTF_8);
            cursor += itemLen;
            assertAdr005CleanText(
                file,
                name + "[" + i + "]#" + recordIdx,
                item,
                usrLocalGoogle,
                corpHost,
                corpAltHost,
                depotGoogle3,
                googleSrc,
                activeUser,
                nonRobotHome,
                macUsersHome);
          }
        }
      }
      pos += sz;
    }

    String rawUtf8 = new String(data, StandardCharsets.UTF_8);
    assertAdr005CleanText(
        file,
        "raw-utf8",
        rawUtf8,
        usrLocalGoogle,
        corpHost,
        corpAltHost,
        depotGoogle3,
        googleSrc,
        activeUser,
        nonRobotHome,
        macUsersHome,
        false);

    String rawIso = new String(data, StandardCharsets.ISO_8859_1);
    assertAdr005CleanText(
        file,
        "raw-bytes",
        rawIso,
        usrLocalGoogle,
        corpHost,
        corpAltHost,
        depotGoogle3,
        googleSrc,
        activeUser,
        nonRobotHome,
        macUsersHome,
        false);

    String rawUtf16Le = new String(data, StandardCharsets.UTF_16LE);
    assertAdr005CleanText(
        file,
        "raw-utf16le",
        rawUtf16Le,
        usrLocalGoogle,
        corpHost,
        corpAltHost,
        depotGoogle3,
        googleSrc,
        activeUser,
        nonRobotHome,
        macUsersHome,
        false);

    String rawUtf16Be = new String(data, StandardCharsets.UTF_16BE);
    assertAdr005CleanText(
        file,
        "raw-utf16be",
        rawUtf16Be,
        usrLocalGoogle,
        corpHost,
        corpAltHost,
        depotGoogle3,
        googleSrc,
        activeUser,
        nonRobotHome,
        macUsersHome,
        false);

    if (data.length >= 3) {
      byte[] oddBytes = Arrays.copyOfRange(data, 1, data.length);
      assertAdr005CleanText(
          file,
          "raw-utf16le-odd",
          new String(oddBytes, StandardCharsets.UTF_16LE),
          usrLocalGoogle,
          corpHost,
          corpAltHost,
          depotGoogle3,
          googleSrc,
          activeUser,
          nonRobotHome,
          macUsersHome,
          false);
      assertAdr005CleanText(
          file,
          "raw-utf16be-odd",
          new String(oddBytes, StandardCharsets.UTF_16BE),
          usrLocalGoogle,
          corpHost,
          corpAltHost,
          depotGoogle3,
          googleSrc,
          activeUser,
          nonRobotHome,
          macUsersHome,
          false);
    }
  }

  @Test
  public void testStdTestHygieneAdr005LinksSizeAndIgnoreFiles() throws IOException {
    // Verify AGENTS.md size < 24 KB
    Path agentsMd = Paths.get("AGENTS.md");
    assertTrue(
        Files.size(agentsMd) < 24L * 1024L,
        "AGENTS.md must stay concise < 24 KB (actual=" + Files.size(agentsMd) + " bytes)");

    // Verify .gitignore & .gcloudignore required entries
    String gitignore = Files.readString(Paths.get(".gitignore"), StandardCharsets.UTF_8);
    assertTrue(
        gitignore.contains(".env*")
            && gitignore.contains(".gradle-cache/")
            && gitignore.contains("tools/"),
        ".gitignore must ignore .env*, .gradle-cache/, and tools/");
    String gcloudignore = Files.readString(Paths.get(".gcloudignore"), StandardCharsets.UTF_8);
    assertTrue(
        gcloudignore.contains("!src/test/resources/replay/*.wpilog"),
        ".gcloudignore must include !src/test/resources/replay/*.wpilog");

    // Verify relative Markdown links across top-level docs resolve to real files
    Pattern mdLink = Pattern.compile("\\[[^\\]]+\\]\\(([^)\\s#]+)(?:#[^)]*)?\\)");
    for (String docName :
        List.of("README.md", "AGENTS.md", "STUDENTS.md", "STUDENT-CHANGELOG.md")) {
      Path docPath = Paths.get(docName);
      String text = Files.readString(docPath, StandardCharsets.UTF_8);
      Matcher m = mdLink.matcher(text);
      while (m.find()) {
        String target = m.group(1).trim();
        if (target.startsWith("http://")
            || target.startsWith("https://")
            || target.startsWith("mailto:")) {
          continue;
        }
        String decoded = target.replace("%20", " ");
        Path resolved = docPath.toAbsolutePath().getParent().resolve(decoded).normalize();
        assertTrue(
            Files.exists(resolved),
            docName + " contains broken relative Markdown link: (" + target + ")");
      }
    }

    // Full case-folded ADR-005 scan across tracked text sources & docs
    String usrLocalGoogle = "/usr/" + "local/google";
    String corpHost = "." + "c.googlers" + ".com";
    String corpAltHost = "." + "corp.googlers" + ".com";
    String depotGoogle3 = "//" + "depot/google3";
    String googleSrc = "/google/" + "src/";
    String activeUser = System.getProperty("user.name", "").trim();
    Pattern nonRobotHome =
        Pattern.compile(
            "/home/(?!(?:lvuser|systemcore)(?:/|$|\\s))[a-z0-9._-]+", Pattern.CASE_INSENSITIVE);
    Pattern macUsersHome = Pattern.compile("/Users/[a-z0-9._-]+", Pattern.CASE_INSENSITIVE);

    List<Path> scanRoots =
        new ArrayList<>(
            List.of(
                Paths.get("src"),
                Paths.get("scripts"),
                Paths.get("tests"),
                Paths.get("docs"),
                Paths.get("README.md"),
                Paths.get("AGENTS.md"),
                Paths.get("STUDENTS.md"),
                Paths.get("STUDENT-CHANGELOG.md"),
                Paths.get("build.gradle"),
                Paths.get("cloudbuild.yaml")));
    try (Stream<Path> rootList = Files.list(Paths.get("."))) {
      rootList
          .filter(p ->
              Files.isRegularFile(p)
                  && p.getFileName().toString().startsWith("elastic-")
                  && p.getFileName().toString().endsWith(".json"))
          .forEach(scanRoots::add);
    }
    for (Path root : scanRoots) {
      if (!Files.exists(root)) {
        continue;
      }
      List<Path> files;
      if (Files.isRegularFile(root)) {
        files = List.of(root);
      } else {
        try (Stream<Path> walk = Files.walk(root)) {
          files =
              walk.filter(Files::isRegularFile)
                  .filter(p -> {
                    String n = p.getFileName().toString().toLowerCase(Locale.ROOT);
                    return n.endsWith(".java")
                        || n.endsWith(".md")
                        || n.endsWith(".csv")
                        || n.endsWith(".json")
                        || n.endsWith(".py")
                        || n.endsWith(".gradle")
                        || n.endsWith(".yaml")
                        || n.endsWith(".svg")
                        || n.endsWith(".html")
                        || n.endsWith(".path")
                        || n.endsWith(".auto")
                        || n.endsWith(".sh")
                        || n.endsWith(".txt")
                        || n.endsWith(".properties");
                  })
                  .toList();
        }
      }
      for (Path p : files) {
        String content = Files.readString(p, StandardCharsets.UTF_8);
        assertAdr005CleanText(
            p,
            "source",
            content,
            usrLocalGoogle,
            corpHost,
            corpAltHost,
            depotGoogle3,
            googleSrc,
            activeUser,
            nonRobotHome,
            macUsersHome);
      }
    }
  }

  private static void assertAdr005CleanText(
      Path file,
      String location,
      String text,
      String usrLocalGoogle,
      String corpHost,
      String corpAltHost,
      String depotGoogle3,
      String googleSrc,
      String activeUser,
      Pattern nonRobotHome,
      Pattern macUsersHome) {
    assertAdr005CleanText(
        file,
        location,
        text,
        usrLocalGoogle,
        corpHost,
        corpAltHost,
        depotGoogle3,
        googleSrc,
        activeUser,
        nonRobotHome,
        macUsersHome,
        true);
  }

  private static final Pattern WIN_USERS_PATH_PATTERN =
      Pattern.compile("[a-z]:\\\\users\\\\", Pattern.CASE_INSENSITIVE);

  @Test
  public void testWpilogAuditDetectsOddOffsetUtf16LeUtf16BeAndNonCDriveWindowsUsers(
      @TempDir Path tempDir) throws IOException {
    byte[] validHeader = createMinimalWpilogHeaderBytes();
    byte[] oddLeBytes =
        concatBytes(
            validHeader,
            new byte[] {0x20},
            ("/" + "home/" + "alice/odd_le").getBytes(StandardCharsets.UTF_16LE));
    Path oddLeFile = tempDir.resolve("odd_le.wpilog");
    Files.write(oddLeFile, oddLeBytes);
    assertThrows(AssertionError.class, () -> auditWpilogAdr005Clean(oddLeFile));

    byte[] utf16BeBytes =
        concatBytes(validHeader, ("/" + "Users/" + "alice/be").getBytes(StandardCharsets.UTF_16BE));
    Path beFile = tempDir.resolve("utf16be.wpilog");
    Files.write(beFile, utf16BeBytes);
    assertThrows(AssertionError.class, () -> auditWpilogAdr005Clean(beFile));

    byte[] oddBeBytes =
        concatBytes(
            validHeader,
            new byte[] {0x20},
            ("/" + "home/" + "alice/odd_be").getBytes(StandardCharsets.UTF_16BE));
    Path oddBeFile = tempDir.resolve("odd_be.wpilog");
    Files.write(oddBeFile, oddBeBytes);
    assertThrows(AssertionError.class, () -> auditWpilogAdr005Clean(oddBeFile));

    byte[] dDriveBytes =
        concatBytes(
            validHeader, ("D:" + "\\users\\" + "alice\\repo").getBytes(StandardCharsets.UTF_8));
    Path dDriveFile = tempDir.resolve("d_users.wpilog");
    Files.write(dDriveFile, dDriveBytes);
    assertThrows(AssertionError.class, () -> auditWpilogAdr005Clean(dDriveFile));
  }

  @Test
  public void testActiveUserScopeAllowsBenignSubstringsAndBlocksUserHomePaths() {
    Pattern nonRobotHome =
        Pattern.compile(
            "/home/(?!(?:lvuser|systemcore)(?:/|$|\\s))[a-z0-9._-]+", Pattern.CASE_INSENSITIVE);
    Pattern macUsersHome = Pattern.compile("/Users/[a-z0-9._-]+", Pattern.CASE_INSENSITIVE);
    assertAdr005CleanText(
        Paths.get("ManifestProbe.json"),
        "benign-substring",
        "Flux-RoboRIO-2027 roborio probe frc.robot /home/lvuser/deploy",
        "/usr/" + "local/google",
        "." + "c.googlers" + ".com",
        "." + "corp.googlers" + ".com",
        "//" + "depot/google3",
        "/google/" + "src/",
        "rob",
        nonRobotHome,
        macUsersHome);
    assertThrows(
        AssertionError.class,
        () ->
            assertAdr005CleanText(
                Paths.get("LeakProbe.txt"),
                "active-user-home",
                "Workstation path /" + "Users/" + "rob/workspace",
                "/usr/" + "local/google",
                "." + "c.googlers" + ".com",
                "." + "corp.googlers" + ".com",
                "//" + "depot/google3",
                "/google/" + "src/",
                "rob",
                nonRobotHome,
                macUsersHome));
    assertThrows(
        AssertionError.class,
        () ->
            assertAdr005CleanText(
                Paths.get("LeakEmail.txt"),
                "active-user-email",
                "Owner rob" + "@example.org",
                "/usr/" + "local/google",
                "." + "c.googlers" + ".com",
                "." + "corp.googlers" + ".com",
                "//" + "depot/google3",
                "/google/" + "src/",
                "rob",
                nonRobotHome,
                macUsersHome));
  }

  private static byte[] createMinimalWpilogHeaderBytes() {
    byte[] header = new byte[12];
    byte[] magic = "WPILOG".getBytes(StandardCharsets.US_ASCII);
    System.arraycopy(magic, 0, header, 0, magic.length);
    ByteBuffer.wrap(header, 6, 6).order(ByteOrder.LITTLE_ENDIAN).putShort((short) 0x0100).putInt(0);
    return header;
  }

  private static byte[] concatBytes(byte[]... parts) {
    int total = 0;
    for (byte[] p : parts) {
      total += p.length;
    }
    byte[] out = new byte[total];
    int pos = 0;
    for (byte[] p : parts) {
      System.arraycopy(p, 0, out, pos, p.length);
      pos += p.length;
    }
    return out;
  }

  private static void assertAdr005CleanText(
      Path file,
      String location,
      String text,
      String usrLocalGoogle,
      String corpHost,
      String corpAltHost,
      String depotGoogle3,
      String googleSrc,
      String activeUser,
      Pattern nonRobotHome,
      Pattern macUsersHome,
      boolean checkTildeHome) {
    String lower = text.toLowerCase(Locale.ROOT);
    String fileUri = "file:" + "///";
    String tildeHome = "~" + "/";
    String violation = null;
    if (lower.contains(usrLocalGoogle)) {
      violation = "corp-home-prefix";
    } else if (lower.contains(corpHost) || lower.contains(corpAltHost)) {
      violation = "corp-hostname";
    } else if (lower.contains(depotGoogle3) || lower.contains(googleSrc)) {
      violation = "internal-repo-path";
    } else if (WIN_USERS_PATH_PATTERN.matcher(text).find()) {
      violation = "windows-user-path";
    } else if (lower.contains(fileUri)) {
      violation = "file-uri-path";
    } else if (checkTildeHome && lower.contains(tildeHome)) {
      violation = "tilde-home-path";
    } else if (nonRobotHome.matcher(text).find()) {
      violation = "non-lvuser-home-path";
    } else if (macUsersHome.matcher(text).find()) {
      violation = "workstation-users-path";
    } else if (!activeUser.isBlank()
        && !"lvuser".equalsIgnoreCase(activeUser)
        && !"root".equalsIgnoreCase(activeUser)
        && !"runner".equalsIgnoreCase(activeUser)
        && !"cloudbuild".equalsIgnoreCase(activeUser)
        && !"local".equalsIgnoreCase(activeUser)) {
      Pattern scopedActiveUserHome =
          Pattern.compile(
              "(?:/home/|/Users/|"
                  + usrLocalGoogle
                  + "/home/|[a-z]:\\\\users\\\\)"
                  + Pattern.quote(activeUser)
                  + "(?=[/\\\\\\s:\"'$]|$)",
              Pattern.CASE_INSENSITIVE);
      Pattern scopedActiveUserEmail =
          Pattern.compile(
              "(?<![a-z0-9._-])" + Pattern.quote(activeUser) + "@", Pattern.CASE_INSENSITIVE);
      if (scopedActiveUserHome.matcher(text).find() || scopedActiveUserEmail.matcher(text).find()) {
        violation = "active-user-token";
      }
    }
    assertTrue(
        violation == null,
        "Artifact "
            + file.getFileName()
            + " violates ADR-005 hygiene rule ("
            + violation
            + ") at "
            + location);
  }

  private static long readUnsignedLe(byte[] data, int offset, int len) {
    long value = 0L;
    for (int i = 0; i < len; i++) {
      value |= ((long) (data[offset + i] & 0xFF)) << (8 * i);
    }
    return value;
  }
}
