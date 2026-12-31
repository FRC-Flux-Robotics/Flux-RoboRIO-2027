import json
import os
import pathlib
import subprocess
import sys
import tempfile
import unittest

SCRIPTS_DIR = pathlib.Path(__file__).resolve().parent.parent / "scripts"
sys.path.insert(0, str(SCRIPTS_DIR))

import post_precision_status as pps  # noqa: E402


class TestPostPrecisionStatus(unittest.TestCase):
    def test_fail_desc_handles_null_measured(self):
        entries = [
            {"id": "tier2_null_metric", "tier": 2, "measured": None, "passed": False},
            {"id": "tier2_num_metric", "tier": 2, "measured": 1.25, "passed": False},
        ]
        msg = pps.fail_desc(2, entries, 0)
        self.assertIn("tier2_null_metric=N/A", msg)
        self.assertIn("tier2_num_metric=1.25", msg)

    def test_select_preferred_package_prefers_stable_over_experimental(self):
        with tempfile.TemporaryDirectory() as tmp:
            pkg_dir = pathlib.Path(tmp)
            (pkg_dir / "EXPERIMENTAL_v2027.1.0_roborio-2026_fluxpkg.zip").write_bytes(b"e")
            (pkg_dir / "STABLE_v2027.1.0_roborio-2026_fluxpkg.zip").write_bytes(b"s")
            self.assertEqual(
                pps.select_preferred_package(pkg_dir),
                "STABLE_v2027.1.0_roborio-2026_fluxpkg.zip",
            )

    def test_write_svg_badge_escapes_xml(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = pathlib.Path(tmp) / "b.svg"
            pps.write_svg_badge(out, "A & <B>", '1 "ok"', True, update_docs=False)
            text = out.read_text(encoding="utf-8")
            self.assertIn("A &amp; &lt;B&gt;", text)
            self.assertIn("1 &quot;ok&quot;", text)

    def test_main_does_not_overwrite_docs_badges_when_any_tier_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            cwd = os.getcwd()
            try:
                os.chdir(tmp)
                pathlib.Path("build").mkdir()
                pathlib.Path("docs/badges").mkdir(parents=True)
                sentinel = "<svg>PRIOR_GREEN</svg>"
                pathlib.Path("docs/badges/tier1-hygiene.svg").write_text(sentinel, encoding="utf-8")
                pathlib.Path("build/gradle-exit-code.txt").write_text("0\n", encoding="utf-8")
                scorecard = {
                    "entries": [
                        {"id": "t1", "tier": 1, "measured": 1.0, "passed": False},
                        {"id": "t2", "tier": 2, "measured": 1.0, "passed": True},
                        {"id": "t3", "tier": 3, "measured": 1.0, "passed": True},
                        {"id": "t4", "tier": 4, "measured": 1.0, "passed": True},
                        {"id": "t5", "tier": 5, "measured": 1.0, "passed": True},
                    ]
                }
                pathlib.Path("build/precision-scorecard.json").write_text(
                    json.dumps(scorecard), encoding="utf-8"
                )
                with self.assertRaises(SystemExit) as ctx:
                    pps.main()
                self.assertEqual(ctx.exception.code, 1)
                self.assertEqual(
                    pathlib.Path("docs/badges/tier1-hygiene.svg").read_text(encoding="utf-8"),
                    sentinel,
                )
            finally:
                os.chdir(cwd)

    def test_main_fails_closed_when_exit_code_file_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            cwd = os.getcwd()
            try:
                os.chdir(tmp)
                pathlib.Path("build").mkdir()
                scorecard = {
                    "entries": [
                        {"id": "t1", "tier": 1, "measured": 1.0, "passed": True},
                        {"id": "t2", "tier": 2, "measured": 1.0, "passed": True},
                        {"id": "t3", "tier": 3, "measured": 1.0, "passed": True},
                        {"id": "t4", "tier": 4, "measured": 1.0, "passed": True},
                        {"id": "t5", "tier": 5, "measured": 1.0, "passed": True},
                    ]
                }
                pathlib.Path("build/precision-scorecard.json").write_text(
                    json.dumps(scorecard), encoding="utf-8"
                )
                with self.assertRaises(SystemExit) as ctx:
                    pps.main()
                self.assertEqual(ctx.exception.code, 1)
            finally:
                os.chdir(cwd)

    def test_git_resolved_env_quotes_shell_metacharacters_and_sanitizes_short_sha(self):
        with tempfile.TemporaryDirectory() as tmp:
            cwd = os.getcwd()
            pwn_marker = pathlib.Path(tmp) / "pwned"
            malicious_branch = f"feat/x$(touch {pwn_marker});'`id`'"
            prev_env = {
                k: os.environ.get(k) for k in ("BRANCH_NAME", "COMMIT_SHA", "GH_REPO", "GITHUB_TOKEN")
            }
            try:
                os.chdir(tmp)
                pathlib.Path("build").mkdir()
                pathlib.Path("build/gradle-exit-code.txt").write_text("0\n", encoding="utf-8")
                scorecard = {
                    "entries": [
                        {"id": f"t{i}", "tier": i, "measured": 1.0, "passed": True}
                        for i in range(1, 6)
                    ]
                }
                pathlib.Path("build/precision-scorecard.json").write_text(
                    json.dumps(scorecard), encoding="utf-8"
                )
                os.environ["BRANCH_NAME"] = malicious_branch
                os.environ["COMMIT_SHA"] = "../../bad;id"
                os.environ["GH_REPO"] = "FRC-Flux-Robotics/Flux-RoboRIO-2027"
                os.environ["GITHUB_TOKEN"] = ""
                pps.main()

                proc = subprocess.run(
                    [
                        "bash",
                        "-c",
                        'set -euo pipefail; source build/git-resolved.env; '
                        'printf "%s\\n%s\\n%s\\n" "$SHORT_SHA" "$BRANCH" "$GH_REPO"',
                    ],
                    cwd=tmp,
                    capture_output=True,
                    text=True,
                    check=True,
                )
                self.assertFalse(pwn_marker.exists())
                self.assertEqual(
                    proc.stdout.splitlines(),
                    ["local-dev", malicious_branch, "FRC-Flux-Robotics/Flux-RoboRIO-2027"],
                )
            finally:
                os.chdir(cwd)
                for k, v in prev_env.items():
                    if v is None:
                        os.environ.pop(k, None)
                    else:
                        os.environ[k] = v

    def test_git_resolved_env_quotes_gh_repo_shell_metacharacters(self):
        with tempfile.TemporaryDirectory() as tmp:
            cwd = os.getcwd()
            gh_pwn_marker = pathlib.Path(tmp) / "gh_repo_pwned"
            malicious_repo = f"FRC-Flux-Robotics/Flux-RoboRIO-2027$(touch {gh_pwn_marker});'`id`'"
            prev_env = {
                k: os.environ.get(k) for k in ("BRANCH_NAME", "COMMIT_SHA", "GH_REPO", "GITHUB_TOKEN")
            }
            try:
                os.chdir(tmp)
                pathlib.Path("build").mkdir()
                pathlib.Path("build/gradle-exit-code.txt").write_text("0\n", encoding="utf-8")
                scorecard = {
                    "entries": [
                        {"id": f"t{i}", "tier": i, "measured": 1.0, "passed": True}
                        for i in range(1, 6)
                    ]
                }
                pathlib.Path("build/precision-scorecard.json").write_text(
                    json.dumps(scorecard), encoding="utf-8"
                )
                os.environ["BRANCH_NAME"] = "main"
                os.environ["COMMIT_SHA"] = "abcdef123456"
                os.environ["GH_REPO"] = malicious_repo
                os.environ["GITHUB_TOKEN"] = ""
                pps.main()

                proc = subprocess.run(
                    [
                        "bash",
                        "-c",
                        'set -euo pipefail; source build/git-resolved.env; printf "%s\\n" "$GH_REPO"',
                    ],
                    cwd=tmp,
                    capture_output=True,
                    text=True,
                    check=True,
                )
                self.assertFalse(gh_pwn_marker.exists())
                self.assertEqual(proc.stdout.rstrip("\n"), malicious_repo)
            finally:
                os.chdir(cwd)
                for k, v in prev_env.items():
                    if v is None:
                        os.environ.pop(k, None)
                    else:
                        os.environ[k] = v


if __name__ == "__main__":
    unittest.main()
