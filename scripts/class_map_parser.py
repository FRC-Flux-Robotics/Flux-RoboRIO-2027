"""Java source parser and column/edge resolver for generate_class_map.py."""
import re
from pathlib import Path

SORT_ORDER = {
    "Main": 1,
    "Robot": 2,
    "RobotContainer": 3,
    "RobotIoFactory": 4,
    "OperatorBindings": 5,
    "ConfigChangeWatchdog": 6,
    "Superstructure": 7,
    "RobotIdentity": 8,
    "ShotCalibrationCmd": 9,
    "ShotCalculator": 10,
    "StudentAutoRoutines": 11,
    "StudentExercises": 12,
    "DriveCommands": 13,
    "DriveToPose": 14,
    "PreMatchCalibrator": 15,
    "PitSystemCheckCmd": 16,
    "HardStopHomingCmd": 17,
    "ZeroPriorBootstrapCmd": 18,
    "ShopStressSuiteCmd": 19,
    "Blitz15MinCmd": 20,
    "Drive": 21,
    "Module": 22,
    "SwerveConfig": 23,
    "PhoenixOdometryThread": 24,
    "Vision": 25,
    "PositionMechanism": 26,
    "VelocityMechanism": 27,
    "VirtualGeofence": 28,
    "FaultSupervisor": 29,
    "BatteryMonitor": 30,
    "ZeroPriorBootstrapSolver": 31,
    "ModuleIO": 40,
    "ModuleIOTalonFX": 41,
    "ModuleIOSim": 42,
    "GyroIO": 43,
    "GyroIOPigeon2": 44,
    "GyroIOSim": 45,
    "VisionIO": 46,
    "VisionIOLimelightSystemCore": 47,
    "VisionIOPhotonVision": 48,
    "VisionIOSim": 49,
    "MechanismIO": 50,
    "MechanismIOTalonFX": 51,
    "MechanismIOSim": 52,
    "BatteryIO": 53,
    "BatteryIOBfgCan": 54,
    "BatteryIOSim": 55,
    "FluxFig": 60,
    "FieldFrame": 61,
    "FieldPositions": 62,
    "LoggedTunableNumber": 63,
    "PiecewiseSensitivity": 64,
    "SafeAutoBuilder": 65,
    "VirtualBatterySim": 66,
    "CarpetSlipSim": 67,
    "PhoenixSignals": 68,
    "PhoenixUtil": 69,
    "LogFileManager": 70,
    "LoggedTracer": 71,
}

_COMMENT_AND_STRING_RE = re.compile(
    r"//[^\n]*|/\*.*?\*/|\"(?:\\.|[^\"\\])*\"|'(?:\\.|[^'\\])*'",
    re.DOTALL,
)
_IO_CLASS_RE = re.compile(r"(?:^|[A-Z][a-z0-9]*)IO(?:$|[A-Z][A-Za-z0-9]*)")


def strip_comments_and_strings(java_source: str) -> str:
    return _COMMENT_AND_STRING_RE.sub(" ", java_source)


def extract_javadoc_summary(text: str, default_summary: str = "Flux 2026/2027 module") -> str:
    doc_match = re.search(r"/\*\*(.*?)\*/", text, re.DOTALL)
    if not doc_match:
        return default_summary
    raw_doc = doc_match.group(1)
    cleaned = []
    for dl in raw_doc.splitlines():
        dl = re.sub(r"^\s*\*\s?", "", dl).strip()
        if dl.startswith("@") or dl.startswith("<p>") or dl.startswith("<ol>"):
            break
        if dl:
            cleaned.append(dl)
    if not cleaned:
        return default_summary
    joined = " ".join(cleaned)
    joined = re.sub(r"\{@link\s+#?([\w\.]+)\}", r"\1", joined)
    joined = re.sub(r"\{@code\s+([^}]+)\}", r"`\1`", joined)
    return joined


def assign_column(class_name: str, pkg: str) -> int:
    if (
        class_name
        in (
            "Main",
            "Robot",
            "RobotContainer",
            "RobotIoFactory",
            "OperatorBindings",
            "ConfigChangeWatchdog",
            "Superstructure",
            "RobotIdentity",
            "StudentAutoRoutines",
            "StudentExercises",
        )
        or pkg
        in (
            "frc.robot",
            "frc.robot.commands",
            "frc.robot.autos",
            "frc.robot.exercises",
            "frc.lib.commands",
        )
    ):
        return 0
    if _IO_CLASS_RE.search(class_name) and not class_name.startswith("RobotIo"):
        return 2
    if (
        class_name
        in (
            "Drive",
            "Module",
            "SwerveConfig",
            "PhoenixOdometryThread",
            "Vision",
            "PositionMechanism",
            "VelocityMechanism",
            "VirtualGeofence",
            "FaultSupervisor",
            "BatteryMonitor",
            "ZeroPriorBootstrapSolver",
        )
        or pkg in ("frc.lib.drive", "frc.lib.safety", "frc.lib.vision", "frc.robot.mechanisms")
    ):
        return 1
    return 3


def parse_java_files(root: Path, src_dir: Path, test_dir: Path, github_base: str):
    java_files = sorted(src_dir.rglob("*.java"))
    test_files = sorted(test_dir.rglob("*.java")) if test_dir.exists() else []
    classes = []
    tests = []
    todos = []

    for tf in test_files:
        rel_path = tf.relative_to(root).as_posix()
        text = tf.read_text(encoding="utf-8")
        tests.append(
            {
                "id": tf.stem,
                "name": tf.name,
                "relPath": rel_path,
                "lines": len(text.splitlines()),
                "summary": extract_javadoc_summary(text, "Verification gate test"),
                "rawCode": strip_comments_and_strings(text),
            }
        )

    for f in java_files:
        rel_path = f.relative_to(root).as_posix()
        text = f.read_text(encoding="utf-8")
        lines = text.splitlines()
        class_name = f.stem
        pkg_match = re.search(r"^\s*package\s+([\w\.]+)\s*;", text, re.MULTILINE)
        pkg = pkg_match.group(1) if pkg_match else "frc.robot"
        summary = extract_javadoc_summary(text)

        methods = []
        for line in lines:
            s = line.strip()
            if (
                (s.startswith("public ") or s.startswith("default "))
                and "(" in s
                and not s.startswith(
                    (
                        "public class ",
                        "public final class ",
                        "public interface ",
                        "public enum ",
                        "public record ",
                    )
                )
            ):
                sig = s.split("{")[0].strip().rstrip(";")
                sig = re.sub(r"^public\s+(static\s+)?(final\s+)?", "", sig)
                sig = re.sub(r"^default\s+", "", sig)
                if len(sig) < 78:
                    methods.append(sig)

        for idx, line in enumerate(lines):
            if "TODO(student)" in line:
                msg = line.split("TODO(student)", 1)[1].lstrip(": -").strip()
                todos.append((f"[`{f.name}:{idx + 1}`]({rel_path}#L{idx + 1})", msg))
            elif "// STUDENT:" in line:
                msg = line.split("// STUDENT:", 1)[1].strip()
                todos.append((f"[`{f.name}:{idx + 1}`]({rel_path}#L{idx + 1})", f"**STUDENT:** {msg}"))

        tested_by = [
            t["id"]
            for t in tests
            if re.search(r"\b" + re.escape(class_name) + r"\b", t["rawCode"])
        ]
        classes.append(
            {
                "id": class_name,
                "name": f.name,
                "pkg": pkg,
                "relPath": rel_path,
                "ghUrl": f"{github_base}/{rel_path}",
                "lines": len(lines),
                "summary": summary,
                "methods": methods[:8],
                "testedBy": tested_by,
                "col": assign_column(class_name, pkg),
                "rawCode": strip_comments_and_strings(text),
            }
        )

    class_ids = {c["id"] for c in classes}
    edges = []
    for caller in classes:
        for dep_id in sorted(class_ids):
            if dep_id == caller["id"]:
                continue
            if re.search(r"\b" + re.escape(dep_id) + r"\b", caller["rawCode"]):
                edges.append((caller["id"], dep_id))

    fluxfig_tested_by = [
        t["id"] for t in tests if "FluxFig" in t["rawCode"] or "MechanismSpec" in t["rawCode"]
    ]
    fluxfig_node = {
        "id": "FluxFig",
        "name": "fluxfig-1.0.0.jar",
        "pkg": "frc.lib.fluxfig (JAR)",
        "relPath": "libs/fluxfig-1.0.0.jar",
        "ghUrl": "https://github.com/FRC-Flux-Robotics/FluxFig/blob/main/src/main/java/frc/lib/fluxfig/FluxFig.java",
        "lines": 340,
        "summary": "Standalone pure-Java 17 CSV config engine (parameters.csv, mechanisms.csv, cameras.csv, apriltags.csv) providing MechanismSpec and FluxContracts.",
        "methods": [
            "getMechanismSpec(robot, name)",
            "getTable(tab, Record.class)",
            "validateStrict()",
            "getConfigSha256()",
        ],
        "testedBy": fluxfig_tested_by,
        "col": 3,
    }
    for caller in classes:
        if "FluxFig" in caller["rawCode"] or "MechanismSpec" in caller["rawCode"]:
            edges.append((caller["id"], "FluxFig"))

    for c in classes:
        del c["rawCode"]
    for t in tests:
        t["ghUrl"] = f"{github_base}/{t['relPath']}"
        del t["rawCode"]

    all_nodes = sorted(
        classes + [fluxfig_node],
        key=lambda n: (n["col"], SORT_ORDER.get(n["id"], 99), n["id"]),
    )
    return all_nodes, edges, tests, todos
