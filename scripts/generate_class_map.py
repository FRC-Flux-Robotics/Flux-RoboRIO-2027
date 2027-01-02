#!/usr/bin/env python3
"""
Auto-generates:
  1. docs/class-map.svg  — Vector Class & Dependency Map
  2. docs/class-map.html — Self-contained interactive HTML Class & Relationship Explorer
  3. STUDENTS.md         — Auto-synced student guide
"""
import html
import json
import sys
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from class_map_parser import parse_java_files  # noqa: E402

ROOT = SCRIPTS_DIR.parent
SRC_DIR = ROOT / "src" / "main" / "java"
TEST_DIR = ROOT / "src" / "test" / "java"
MECH_CSV = ROOT / "src" / "main" / "deploy" / "configs" / "mechanisms.csv"
DOCS_DIR = ROOT / "docs"
SVG_OUT = DOCS_DIR / "class-map.svg"
HTML_OUT = DOCS_DIR / "class-map.html"
STUDENTS_OUT = ROOT / "STUDENTS.md"
HTML_TEMPLATE = SCRIPTS_DIR / "templates" / "class-map.html"
GITHUB_BASE = "https://github.com/FRC-Flux-Robotics/Flux-RoboRIO-2027/blob/main"
LOGO_URL = (
    "https://images.squarespace-cdn.com/content/v1/"
    "678bfe582830c94f0965d1b8/c581de14-67ff-442b-b36b-1959857c428e/"
    "Caitlin+B%26W+Logo+JPEG.jpg?format=1500w"
)


def generate_svg(nodes, edges):
    DOCS_DIR.mkdir(parents=True, exist_ok=True)
    col_buckets = {0: [], 1: [], 2: [], 3: []}
    for n in nodes:
        col_buckets[n["col"]].append(n)

    max_rows = max(len(v) for v in col_buckets.values())
    width = 1040
    height = max(430, 96 + max_rows * 68)
    col_x = [24, 280, 536, 792]
    box_w = 224
    box_h = 52

    pos = {}
    for c_idx, bucket in col_buckets.items():
        for r_idx, n in enumerate(bucket):
            pos[n["id"]] = (col_x[c_idx], 76 + r_idx * 66)

    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="100%">',
        "  <defs>",
        '    <marker id="arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">',
        '      <path d="M 0 1 L 10 5 L 0 9 z" fill="#2B7BFF" opacity="0.9"/>',
        "    </marker>",
        "  </defs>",
        f'  <rect width="{width}" height="{height}" rx="10" fill="#212020" stroke="#254BA0" stroke-width="2"/>',
        '  <text x="24" y="30" fill="#FFFFFF" font-family="system-ui, -apple-system, sans-serif" font-size="16" font-weight="700">FLUX 10413 — Flux-RoboRIO-2027 Live Class &amp; Dependency Map</text>',
        '  <text x="580" y="30" fill="#DEDEDE" font-family="system-ui, -apple-system, sans-serif" font-size="12">Pelham Royal (frc.robot.*)   Dark Slate (frc.lib.*)   Green (FluxFig JAR)</text>',
        '  <line x1="20" y1="42" x2="1020" y2="42" stroke="#254BA0" stroke-width="1.5"/>',
    ]

    headers = [
        "1. ROBOT & CONTAINER (frc.robot.*)",
        "2. SUBSYSTEMS, VISION & SAFETY",
        "3. HARDWARE & SIM IO (*IO)",
        "4. CONFIG, CAN & LOG UTILS",
    ]
    for c_idx, h_text in enumerate(headers):
        svg.append(
            f'  <text x="{col_x[c_idx] + 4}" y="62" fill="#2B7BFF" font-family="system-ui, -apple-system, sans-serif" font-size="11.5" font-weight="700">{html.escape(h_text)}</text>'
        )

    for u, v in edges:
        if u not in pos or v not in pos:
            continue
        x1, y1 = pos[u]
        x2, y2 = pos[v]
        if x1 == x2:
            sx, sy = x1 + box_w * 0.5, y1 + box_h if y1 < y2 else y1
            ex, ey = x2 + box_w * 0.5, y2 if y1 < y2 else y2 + box_h
            d = f"M {sx} {sy} L {ex} {ey}"
        else:
            sx, sy = (x1 + box_w, y1 + box_h * 0.5) if x1 < x2 else (x1, y1 + box_h * 0.5)
            ex, ey = (x2, y2 + box_h * 0.5) if x1 < x2 else (x2 + box_w, y2 + box_h * 0.5)
            mx = (sx + ex) * 0.5
            d = f"M {sx} {sy} C {mx} {sy}, {mx} {ey}, {ex} {ey}"
        svg.append(
            f'  <path d="{d}" fill="none" stroke="#2B7BFF" stroke-width="1.6" stroke-opacity="0.55" marker-end="url(#arrow)"/>'
        )

    for n in nodes:
        x, y = pos[n["id"]]
        if n["id"] == "FluxFig":
            fill, stroke, badge = "#0D6E52", "#10B981", "#A7F3D0"
        elif n["pkg"].startswith("frc.robot"):
            fill, stroke, badge = "#254BA0", "#2B7BFF", "#DEDEDE"
        else:
            fill, stroke, badge = "#2B303A", "#BFBFBF", "#DEDEDE"

        svg.append(f'  <g transform="translate({x}, {y})">')
        svg.append(
            f'    <rect width="{box_w}" height="{box_h}" rx="7" fill="{fill}" stroke="{stroke}" stroke-width="1.6"/>'
        )
        svg.append(
            f'    <text x="12" y="21" fill="#FFFFFF" font-family="ui-monospace, SFMono-Regular, monospace" font-size="12.5" font-weight="700">{html.escape(n["id"])}</text>'
        )
        svg.append(
            f'    <text x="12" y="39" fill="{badge}" font-family="system-ui, -apple-system, sans-serif" font-size="11">{html.escape(n["pkg"])} · {n["lines"]}L</text>'
        )
        svg.append("  </g>")

    svg.append("</svg>")
    SVG_OUT.write_text("\n".join(svg) + "\n", encoding="utf-8")


def generate_html(nodes, edges, tests):
    DOCS_DIR.mkdir(parents=True, exist_ok=True)
    template = HTML_TEMPLATE.read_text(encoding="utf-8")
    rendered = (
        template.replace("__LOGO_URL__", LOGO_URL)
        .replace("__NODES_JSON__", json.dumps(nodes, indent=2))
        .replace("__EDGES_JSON__", json.dumps(edges))
        .replace("__TESTS_JSON__", json.dumps(tests, indent=2))
    )
    HTML_OUT.write_text(rendered, encoding="utf-8")


def generate_students_md(nodes, todos):
    mech_rows = []
    if MECH_CSV.exists():
        for line in MECH_CSV.read_text(encoding="utf-8").splitlines():
            if line.strip():
                mech_rows.append([c.strip() for c in line.split(",")])

    md = [
        "# FLUX Robotics (Team 10413) — 2026/2027 RoboRIO Student Engineering Guide (`STUDENTS.md`)",
        "",
        "> **Auto-Generated by `./gradlew updateStudentDocs` (`scripts/generate_class_map.py`).**",
        "> Whenever you add or edit a Java class, `FluxFig` CSV config, or `TODO(student)` task, run `./gradlew updateStudentDocs` and add a short entry to [`STUDENT-CHANGELOG.md`](STUDENT-CHANGELOG.md).",
        "",
        "---",
        "",
        "## 1. Visual Class & Dependency Map",
        "",
        "![Flux-RoboRIO-2027 Class & Dependency Map](docs/class-map.svg)",
        "",
        "---",
        "",
        "## 2. Student Workstation Setup (Zero Cloud Access Needed) & Operating Modes",
        "",
        "### A. Required Installs & 2026 Field + Hub Shooting 3D Pipeline (`./gradlew renderAuto`)",
        "1. **WPILib 2026 VS Code Installer (includes JDK 17 & GradleRIO)** — required.",
        "2. **Git** — required.",
        "3. **PathPlanner GUI** (`winget install MJansen4857.PathPlanner` on Windows or GitHub Releases) — optional; open the repository root (`File -> Open Project`) to draw/edit splines under **Paths** (`src/main/deploy/pathplanner/paths/*.path`), then use the guarded depot routines in `StudentAutoRoutines.java` *(note: `renderAuto` runs `.path` files wired in `StudentAutoRoutines.java`, not GUI `.auto` files)*.",
        "4. **AdvantageScope** — optional; recommended for live 3D telemetry (`./gradlew simulateJava`).",
        "5. **`ffmpeg`** (`winget install Gyan.FFmpeg` on Windows or `brew install ffmpeg` on Mac) — optional; enables `.mp4` encoding alongside the interactive 3D `.html` viewer.",
        "- **Autonomous 3D Sandbox (`Track A` Fixed Moves & `Track B` PathPlanner `.path`):** Edit the student starter method `createStudentDefaultAuto(...)` in [`src/main/java/frc/robot/autos/StudentAutoRoutines.java`](src/main/java/frc/robot/autos/StudentAutoRoutines.java) using either **Track A** (`driveRelative`, `driveTimedVelocity`, `DriveToPose`, `waitLoopSeconds` — see `createFixedMovesExampleAuto`) or **Track B** (verify the starting position before shooting and stop the whole routine on path failure — see the guarded depot examples), then run **`./gradlew renderAuto`** to generate `build/auto-sim/student-auto.html` + `build/auto-sim/student-auto.mp4` (or **`./gradlew renderAuto -Pauto=list`** to inspect any reference routine).",
        "- **4-Level Student Exercise Kit (`./gradlew checkExercises`):** Open [`src/main/java/frc/robot/exercises/StudentExercises.java`](src/main/java/frc/robot/exercises/StudentExercises.java) and run **`./gradlew checkExercises`** to grade Exercises 1–4 (`FluxFig` safety rules, 2026 `FUEL` shot-release readiness gate, swerve pose alignment math, and 3-volley Hub/Depot autonomous cycle) in under 3 seconds.",
        "",
        "### B. Two Physical Robot Operating Modes",
        "",
        "- **Mode A — Student Live Sandbox & Spot-Deploy (Default whenever a robot is available $\\ge 20\\text{ min}$):**",
        "  Edit Java or `FluxFig` CSVs in VS Code and run **`./gradlew deploy`** to test on the physical robot right away (`deploy` and `buildFluxPkg` run `validateFluxFigConfigs` automatically first, blocking invalid CSVs before anything reaches the robot, even with `-x test`). `frc.lib.*` hardware guardrails (`60 A` stator / `40 A` supply limits, soft limits, and `VirtualGeofence`) protect the robot automatically. To roll back both code and settings while Disabled and off field control, a Pit Lead or mentor confirms **`Restore Stable Code and Settings...`** in `FluxTray.jar` (~30–60 s restart).",
        "- **Mode B — Pre-Built Practice Package (Routine CT / Pit Updates):**",
        "  Drop a signed-off `.fluxpkg.zip` into the team `code/` folder. `FluxTray.jar` stages and validates it without writing to the robot until someone reviews the preview and clicks **`Apply Now`** (~30–60 s restart).",
        "- **Safety Defaults, Boot Lockout & Vision Re-Arm:**",
        "  Default Auto is **`Do Nothing (Safe Default)`**. If any required boot config or motor/sensor update-rate call fails, robot motion, autonomous, and pit commands stay locked out until repair and restart; check **`Motion Allowed`** and **`Boot / Lockout Reason`** on both Elastic dashboards (`elastic-test.json` `Setup` tab and `elastic-competition.json` `Match` tab) or Driver Station enable-attempt errors. On the bare chassis, pressing **`Y`** resets forward heading. When cameras are installed, pressing **`Y`** also pauses vision auto starts until you press **`Driver Back`** while **Disabled** and wait for a fresh 50-sample stationary window.",
        "",
        "---",
        "",
        "## 3. Repository Package & Class Map (`frc.robot.*` -> `frc.lib.*`)",
        "",
        "| Class | Package | Scope | Lines | Summary |",
        "| :--- | :--- | :--- | :---: | :--- |",
    ]

    for n in nodes:
        if n["id"] == "FluxFig":
            continue
        scope = (
            "**Separate per Repo** (`2026 FUEL/CORAL` vs `2027`)"
            if n["pkg"].startswith("frc.robot")
            else "**Core Shared Library** (direct M1–M4 dev; M5.3 forward-port)"
        )
        md.append(
            f"| [`{n['name']}`]({n['relPath']}) | `{n['pkg']}` | {scope} | `{n['lines']}` | {n['summary']} |"
        )

    md.extend(
        [
            "",
            "---",
            "",
            "## 4. `FluxFig` Mechanism Config Cheat-Sheet (`src/main/deploy/configs/mechanisms.csv`)",
            "",
        ]
    )

    if mech_rows:
        header = mech_rows[0]
        md.append("| " + " | ".join(header) + " |")
        md.append("| " + " | ".join([":---"] * len(header)) + " |")
        for row in mech_rows[1:]:
            md.append("| " + " | ".join(f"`{c}`" for c in row) + " |")

    md.extend(
        [
            "",
            "---",
            "",
            "## 5. Active Student Task Board (`TODO(student)`)",
            "",
            "| Location | Student Task Description |",
            "| :--- | :--- |",
        ]
    )

    if todos:
        for loc, desc in todos:
            md.append(f"| {loc} | {desc} |")
    else:
        md.append(
            "| *(All current tasks complete)* | Ready for next sprint `TODO(student)` scaffolding |"
        )

    STUDENTS_OUT.write_text("\n".join(md) + "\n", encoding="utf-8")


def main():
    nodes, edges, tests, todos = parse_java_files(ROOT, SRC_DIR, TEST_DIR, GITHUB_BASE)
    generate_svg(nodes, edges)
    generate_html(nodes, edges, tests)
    generate_students_md(nodes, todos)
    print(
        f"Generated {SVG_OUT.relative_to(ROOT)}, {HTML_OUT.relative_to(ROOT)}, and {STUDENTS_OUT.relative_to(ROOT)} ({len(nodes)} nodes, {len(edges)} edges, {len(tests)} test suites)."
    )


if __name__ == "__main__":
    main()
