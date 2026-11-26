"""Keep evidence summaries factual across different captures and rerun scopes."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from typing import Any

from tools.performance.summary import build


def write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding="utf-8")


def write_junit(path: Path, cases: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"<testsuites><testsuite>{cases}</testsuite></testsuites>", encoding="utf-8")


class EvidenceSummaryTests(unittest.TestCase):
    def test_failure_supersession_uses_exact_passing_junit_matches(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            write_junit(
                root / "quality/junit.xml",
                '<testcase classname="suite" name="a"><failure message="first a"/></testcase>'
                '<testcase classname="suite" name="b"><error message="first b"/></testcase>'
                '<testcase classname="suite" name="c[param]"><failure/></testcase>',
            )
            write_junit(
                root / "quality-final-focused/junit.xml",
                '<testcase classname="suite" name="a"/>'
                '<testcase classname="suite" name="b"><skipped/></testcase>'
                '<testcase classname="other" name="c[param]"/>',
            )

            report = build(root, root / "review")

            outcomes = {
                case["name"]: case["focused_outcome"] for case in report["first_pass_failures"]
            }
            self.assertEqual(outcomes["a"], "passed in focused rerun")
            self.assertIn("skipped", outcomes["b"])
            self.assertEqual(outcomes["c[param]"], "not rerun in focused scope")
            self.assertEqual(report["first_pass_failures"][0]["message"], "first a")

    def test_tables_escape_text_and_preserve_partial_and_failed_native_captures(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            write_json(
                root / "performance/comparison/comparison.json",
                {
                    "results": [
                        {
                            "workload": "<script>value</script>",
                            "size": 25,
                            "before_s": 0.004,
                            "after_s": 0.002,
                            "speedup": 2,
                        }
                    ],
                    "before_metadata": {"source_sha256": "before-source"},
                    "after_metadata": {"source_sha256": "after-source"},
                },
            )
            write_json(
                root / "performance/a capture/native.json",
                {
                    "backend": "engine",
                    "status": "passed",
                    "child_exit_status": 0,
                    "worker": {
                        "demo": "long-goal",
                        "completed_steps": 8,
                        "requested_steps": 8,
                        "simulation_time_s": 0.016,
                        "scenario_phase": "approaching",
                        "profile_status": "partial",
                        "metadata": {"source_sha256": "worker-source"},
                    },
                    "samples": [
                        {
                            "processes": [
                                {"role": "worker", "rss_bytes": 1024},
                                {"role": "descendant", "rss_bytes": 999999},
                            ]
                        }
                    ],
                },
            )
            write_json(
                root / "performance/failed/native.json",
                {
                    "backend": "engine",
                    "status": "failed",
                    "error": "TimeoutError",
                    "child_exit_status": -15,
                },
            )

            report = build(root, root / "review")
            document = (root / "review/index.html").read_text()

            self.assertIn("<table>", document)
            self.assertNotIn("<pre>", document)
            self.assertNotIn("<script>", document)
            self.assertIn("&lt;script&gt;value&lt;/script&gt;", document)
            self.assertIn("a%20capture/native.json", document)
            self.assertIn("worker-source", document)
            self.assertEqual(len(report["comparison"]["results"]), 1)
            self.assertEqual(len(report["native"]), 2)
            self.assertEqual(report["native"][0]["peak_worker_rss_bytes"], 1024)
            self.assertEqual(report["native"][0]["data"]["worker"]["profile_status"], "partial")
            self.assertEqual(report["native"][1]["data"]["status"], "failed")

    def test_missing_evidence_does_not_invent_failures_or_resolution(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            report = build(root, root / "review")
            self.assertEqual(report["first_pass_failures"], [])
            self.assertEqual(report["native"], [])
            self.assertFalse(report["collection_errors"])

    def test_malformed_existing_evidence_is_reported_and_preserved(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "quality/report.json"
            source.parent.mkdir()
            source.write_text("invalid JSON")

            report = build(root, root / "review")

            self.assertTrue(report["collection_errors"])
            self.assertIn("Evidence collection errors", (root / "review/index.html").read_text())
            self.assertEqual(source.read_text(), "invalid JSON")

    def test_changed_source_withholds_stale_percentages_and_retains_original_data(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            data = {
                "success": True,
                "selected_checks": ["coverage"],
                "commands": [],
                "source_changed_during_run": True,
                "coverage": {
                    "core": {
                        "measured_files": 1,
                        "line_percent": 99.123,
                        "branch_percent": 98.765,
                    }
                },
            }
            write_json(root / "quality/report.json", data)

            report = build(root, root / "review")
            document = (root / "review/index.html").read_text()

            self.assertIn("source changed", document)
            self.assertNotIn("99.123", document)
            self.assertNotIn("98.765", document)
            self.assertEqual(report["quality"][0]["data"]["coverage"], data["coverage"])
            self.assertEqual(json.loads((root / "quality/report.json").read_text()), data)


if __name__ == "__main__":
    unittest.main()
