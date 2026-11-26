"""Exercise aggregation and failure behavior that can otherwise hide bad evidence."""

from __future__ import annotations

import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from typing import Any
from unittest.mock import patch

from tools.quality.run import CommandResult, coverage_by_package, main, summarize_complexity


class ReportIntegrityTests(unittest.TestCase):
    def test_package_totals_use_counts_and_include_unexecuted_files(self) -> None:
        def record(
            lines: int, covered: int, branches: int, covered_branches: int
        ) -> dict[str, Any]:
            return {
                "summary": {
                    "num_statements": lines,
                    "covered_lines": covered,
                    "num_branches": branches,
                    "covered_branches": covered_branches,
                }
            }

        coverage = {
            "files": {
                "src/modsim_robotics/one.py": record(10, 10, 2, 2),
                "src/modsim_robotics/two.py": record(90, 0, 8, 0),
                "src/modsim_robotics_studio/app.py": record(20, 5, 0, 0),
            }
        }
        result = coverage_by_package(coverage)
        self.assertEqual(result["core"]["line_percent"], 10.0)
        self.assertEqual(result["core"]["branch_percent"], 20.0)
        self.assertEqual(result["core"]["measured_files"], 2)
        self.assertEqual(result["Studio"]["line_percent"], 25.0)
        self.assertIsNone(result["MuJoCo"]["line_percent"])

    def test_existing_hotspots_are_advisory_and_parse_errors_are_visible(self) -> None:
        summary = summarize_complexity(
            {"src/example.py": [{"name": "large", "complexity": 50, "lineno": 1}]},
            {"src/example.py": {"mi": 3, "rank": "C"}},
            {"src/broken.py": {"error": "invalid syntax"}},
        )
        self.assertTrue(summary["advisory"])
        self.assertEqual(summary["hotspots"][0]["complexity"], 50)
        self.assertEqual(summary["analysis_errors"][0]["file"], "src/broken.py")

    def test_failed_command_still_writes_reports_and_returns_failure(self) -> None:
        def failed(name: str, argv: list[str], output_dir: Path, **kwargs: object) -> CommandResult:
            return CommandResult(name, argv, 2, 0.1, "stdout.log", "stderr.log")

        with tempfile.TemporaryDirectory() as directory, patch("tools.quality.run._run", failed):
            code = main(["--checks", "lint", "--output-dir", directory])
            report = json.loads((Path(directory) / "report.json").read_text())
            self.assertEqual(code, 1)
            self.assertFalse(report["success"])
            self.assertEqual(len(report["commands"]), 2)
            self.assertTrue((Path(directory) / "report.md").exists())

    def test_collection_failure_cannot_reuse_stale_coverage(self) -> None:
        def failed(name: str, argv: list[str], output_dir: Path, **kwargs: object) -> CommandResult:
            return CommandResult(name, argv, 2, 0.1, "stdout.log", "stderr.log")

        with tempfile.TemporaryDirectory() as directory, patch("tools.quality.run._run", failed):
            output = Path(directory)
            (output / "coverage.json").write_text('{"files": {}}')
            code = main(["--checks", "coverage", "--output-dir", directory])
            report = json.loads((output / "report.json").read_text())
            self.assertEqual(code, 1)
            self.assertNotIn("coverage", report)
            self.assertTrue(report["errors"])
            self.assertFalse((output / "coverage.json").exists())

    def test_timeout_retains_logs_and_fails_the_run(self) -> None:
        with (
            tempfile.TemporaryDirectory() as directory,
            patch(
                "tools.quality.run.subprocess.run",
                side_effect=subprocess.TimeoutExpired("ruff", 0.01),
            ),
        ):
            code = main(["--checks", "lint", "--output-dir", directory, "--timeout-s", "0.01"])
            output = Path(directory)
            report = json.loads((output / "report.json").read_text())
            self.assertEqual(code, 1)
            self.assertEqual(report["commands"][0]["returncode"], 124)
            self.assertTrue(report["commands"][0]["timed_out"])
            self.assertIn("exceeded", (output / "ruff-lint.stderr.log").read_text())

    def test_tests_mode_is_uninstrumented_and_cannot_reuse_old_coverage(self) -> None:
        commands: list[list[str]] = []

        def checked(
            name: str, argv: list[str], output_dir: Path, **kwargs: object
        ) -> CommandResult:
            commands.append(argv)
            return CommandResult(name, argv, 0, 0.1, "stdout.log", "stderr.log")

        with tempfile.TemporaryDirectory() as directory, patch("tools.quality.run._run", checked):
            output = Path(directory)
            for name in ("coverage.json", "coverage.xml", "junit.xml"):
                (output / name).write_text("stale")
            code = main(["--checks", "tests", "--output-dir", directory])
            report = json.loads((output / "report.json").read_text())
            self.assertEqual(code, 0)
            self.assertEqual(len(commands), 1)
            self.assertIn("--no-cov", commands[0])
            self.assertFalse(any(arg.startswith("--cov") for arg in commands[0]))
            self.assertFalse(report["coverage_enabled"])
            self.assertNotIn("coverage", report)
            self.assertFalse((output / "coverage.json").exists())
            self.assertFalse((output / "coverage.xml").exists())

    def test_tests_and_coverage_select_one_instrumented_run(self) -> None:
        commands: list[list[str]] = []

        def checked(
            name: str, argv: list[str], output_dir: Path, **kwargs: object
        ) -> CommandResult:
            commands.append(argv)
            (output_dir / "coverage.json").write_text('{"files": {}}')
            return CommandResult(name, argv, 0, 0.1, "stdout.log", "stderr.log")

        with tempfile.TemporaryDirectory() as directory, patch("tools.quality.run._run", checked):
            code = main(["--checks", "tests", "coverage", "--output-dir", directory])
            report = json.loads((Path(directory) / "report.json").read_text())
            self.assertEqual(code, 0)
            self.assertEqual(len(commands), 1)
            self.assertNotIn("--no-cov", commands[0])
            self.assertTrue(report["coverage_enabled"])
            self.assertIn("coverage", report)

    def test_perf_findings_are_advisory_but_tool_errors_fail(self) -> None:
        for exit_code, expected_code in ((1, 0), (2, 1)):
            with self.subTest(exit_code=exit_code), tempfile.TemporaryDirectory() as directory:

                def checked(
                    name: str,
                    argv: list[str],
                    output_dir: Path,
                    *,
                    advisory: bool = False,
                    perf_exit_code: int = exit_code,
                    **kwargs: object,
                ) -> CommandResult:
                    finding = {
                        "code": "PERF203",
                        "filename": "src/example.py",
                        "location": {"row": 3},
                        "message": "Review error handling in this loop",
                    }
                    is_perf = name == "ruff-performance"
                    stdout_log = f"{name}.stdout.log"
                    (output_dir / stdout_log).write_text(json.dumps([finding] if is_perf else {}))
                    return CommandResult(
                        name,
                        argv,
                        perf_exit_code if is_perf else 0,
                        0.1,
                        stdout_log,
                        "stderr.log",
                        advisory=advisory,
                    )

                with patch("tools.quality.run._run", checked):
                    code = main(["--checks", "complexity", "--output-dir", directory])
                report = json.loads((Path(directory) / "report.json").read_text())
                self.assertEqual(code, expected_code)
                self.assertEqual(report["performance_hints"]["count"], 1)
                self.assertEqual(report["commands"][-1]["returncode"], exit_code)

    def test_source_edits_during_checks_are_fingerprinted_and_warned(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "src").mkdir()
            source = root / "src" / "example.py"
            source.write_text("value = 1\n")

            def changed(
                name: str, argv: list[str], output_dir: Path, **kwargs: object
            ) -> CommandResult:
                source.write_text("value = 2\n")
                return CommandResult(name, argv, 0, 0.1, "stdout.log", "stderr.log")

            output = root / "reports"
            with patch("tools.quality.run.ROOT", root), patch("tools.quality.run._run", changed):
                code = main(["--checks", "lint", "--output-dir", str(output)])
            report = json.loads((output / "report.json").read_text())
            self.assertEqual(code, 0)
            self.assertTrue(report["source_changed_during_run"])
            self.assertNotEqual(report["source_start"]["sha256"], report["source_end"]["sha256"])
            self.assertIn("Source changed", report["warnings"][0])


if __name__ == "__main__":
    unittest.main()
