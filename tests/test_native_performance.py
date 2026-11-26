"""Exercise the isolated native profiling harness without an optional engine."""

from __future__ import annotations

import json
import pstats
import subprocess
import sys
from pathlib import Path

import pytest

from modsim_robotics.runtime.inspection_protocol import RuntimeFrame, decode_runtime_message

pytest.importorskip("psutil", reason="native performance harness tests require the perf group")

ROOT = Path(__file__).resolve().parents[1]
HARNESS = ROOT / "tools/performance/native.py"


def launch(output: Path, *extra: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [
            sys.executable,
            str(HARNESS),
            "--backend",
            "mock",
            "--pack",
            str(ROOT / "examples/robot_packs/generic_cube"),
            "--steps",
            "8",
            "--warmup-steps",
            "2",
            "--output-dir",
            str(output),
            *extra,
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
        timeout=20,
    )


@pytest.mark.parametrize("profiler", ["cprofile", "none"])
def test_native_harness_reports_real_runtime_work_and_protocol_frames(
    tmp_path: Path, profiler: str
) -> None:
    output = tmp_path / profiler
    result = launch(output, "--profiler", profiler)

    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads((output / "native.json").read_text())
    assert report["status"] == "passed"
    assert report["child_exit_status"] == 0
    assert report["worker_pid"] != report["parent_metadata"]["pid"]
    worker = report["worker"]
    assert worker["pid"] == report["worker_pid"]
    assert worker["completed_steps"] == 8
    assert worker["completed_warmup_steps"] == 2
    assert worker["simulation_time_s"] == pytest.approx(0.020)
    assert worker["module_count"] == worker["metrics"]["module_count_total"] == 2
    assert worker["backend_shutdown_completed"] is worker["shutdown_requested"] is True
    assert worker["scenario_phase"] != "failed"
    assert report["samples"]
    assert report["samples"][0]["processes"]
    assert report["gpu_samples"]
    frames = [
        decode_runtime_message(line)
        for line in (output / "frames.jsonl").read_bytes().splitlines(keepends=True)
    ]
    assert len(frames) == worker["frame_count"] >= 2
    assert all(isinstance(frame, RuntimeFrame) for frame in frames)
    assert (
        sum(len(frame.frame.events) for frame in frames if isinstance(frame, RuntimeFrame))
        == (worker["published_event_count"])
    )
    if profiler == "cprofile":
        assert pstats.Stats(str(output / "cpu.pstats")).get_stats_profile().func_profiles
        assert "function calls" in (output / "cpu.txt").read_text()
        assert worker["profile_status"] == "passed"
        assert worker["profile_runner_step_calls"] == 8
    else:
        assert not (output / "cpu.pstats").exists()
        assert worker["profile_status"] == "not-requested"


def test_native_harness_rejects_failed_work_despite_child_reporting_files(tmp_path: Path) -> None:
    result = launch(tmp_path, "--pack", str(tmp_path / "missing-pack"))

    assert result.returncode == 1
    report = json.loads((tmp_path / "native.json").read_text())
    assert report["status"] == "failed"
    assert report["child_exit_status"] != 0
    assert report["worker"]["status"] == "failed"
    assert report["worker"]["backend_shutdown_completed"] is True
    assert report["worker"]["shutdown_requested"] is True
    assert report["error"]


def test_native_harness_timeout_reaps_worker_and_reports_failure(tmp_path: Path) -> None:
    result = launch(tmp_path, "--timeout", "0.000001")

    assert result.returncode == 1
    report = json.loads((tmp_path / "native.json").read_text())
    assert report["status"] == "failed"
    assert report["child_exit_status"] is not None
    assert "TimeoutError" in report["error"]


def test_native_harness_refuses_stale_completion_evidence(tmp_path: Path) -> None:
    (tmp_path / "worker.json").write_text('{"status": "passed"}\n')

    result = launch(tmp_path)

    assert result.returncode != 0
    assert "new output directory" in result.stderr
    assert not (tmp_path / "native.json").exists()
