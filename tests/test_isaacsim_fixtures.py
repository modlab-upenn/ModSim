"""Verify the shared child harness without importing or launching an SDK."""

from __future__ import annotations

import subprocess
from pathlib import Path
from typing import Any

import pytest

import isaacsim_fixtures as shared


@pytest.mark.parametrize("outcome", ["success", "exit", "missing", "malformed", "timeout"])
def test_native_reports_require_both_process_success_and_completed_proof(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, outcome: str
) -> None:
    monkeypatch.setenv(shared.ISAAC_SIM_PYTHON_ENV, "/explicit/isaac-python")
    monkeypatch.setenv("MODSIM_ISAACSIM_NATIVE_BRIDGE", "/selected/feedback.so")

    def child(command: list[str], **options: Any) -> subprocess.CompletedProcess[str]:
        assert command == [
            "/explicit/isaac-python",
            "-c",
            "pass\n",
            str(tmp_path),
            str(tmp_path / "proof.json"),
            "mode",
        ]
        assert options["cwd"] == tmp_path and options["timeout"] == 7
        assert options["stdin"] == subprocess.DEVNULL
        assert options["stderr"] == subprocess.STDOUT and options["check"] is False
        assert options["env"]["PYTHONPATH"] == str(shared.SOURCE_ROOT)
        assert options["env"]["PYTHONNOUSERSITE"] == "1"
        assert options["env"]["PYTHONUNBUFFERED"] == "1"
        assert options["env"]["MODSIM_ISAACSIM_NATIVE_BRIDGE"] == "/selected/feedback.so"
        options["stdout"].write("native diagnostic\n")
        if outcome == "timeout":
            raise subprocess.TimeoutExpired(command, 7)
        if outcome != "missing":
            Path(command[4]).write_text(
                "unfinished {" if outcome == "malformed" else '{"verified": true}',
                encoding="utf-8",
            )
        return subprocess.CompletedProcess(command, 1 if outcome == "exit" else 0)

    monkeypatch.setattr(shared.subprocess, "run", child)

    def run() -> dict[str, Any]:
        return shared.run_native_report(
            "    pass\n",
            tmp_path,
            tmp_path,
            "mode",
            report_name="proof.json",
            log_name="proof.log",
            timeout=7,
        )

    if outcome == "success":
        assert run() == {"verified": True}
    elif outcome == "timeout":
        with pytest.raises(pytest.fail.Exception, match="child killed/reaped"):
            run()
    elif outcome == "malformed":
        with pytest.raises(ValueError):
            run()
    else:
        with pytest.raises(AssertionError, match=r"Native exit 1|Missing native completion report"):
            run()
    assert (tmp_path / "proof.log").read_text() == "native diagnostic\n"


def test_unconfigured_native_checks_skip_before_creating_files_or_processes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv(shared.ISAAC_SIM_PYTHON_ENV, raising=False)

    def forbidden(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("unconfigured check started a process")

    monkeypatch.setattr(shared.subprocess, "run", forbidden)
    with pytest.raises(pytest.skip.Exception, match=shared.ISAAC_SIM_PYTHON_ENV):
        shared.run_native_report("pass", tmp_path, tmp_path)
    assert not tuple(tmp_path.iterdir())
