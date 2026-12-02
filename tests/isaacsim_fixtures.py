"""Small shared Isaac test boundaries; importing this module never starts the SDK."""

from __future__ import annotations

import json
import os
import subprocess
import textwrap
from pathlib import Path
from typing import Any, cast

import pytest

from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV

SOURCE_ROOT = Path(__file__).resolve().parents[1] / "src"


def stub_application(monkeypatch: pytest.MonkeyPatch) -> IsaacSimApplication:
    """Bypass native startup while keeping the real application's other guards."""
    application = IsaacSimApplication()
    monkeypatch.setattr(application, "require_running", lambda: None)
    return application


def stub_adapter(
    monkeypatch: pytest.MonkeyPatch, *, loaded: bool = False
) -> IsaacSimBackendAdapter:
    """Build a fresh SDK-free adapter with an explicit scene-lifecycle state."""
    result = IsaacSimBackendAdapter(stub_application(monkeypatch))
    monkeypatch.setattr(result, "_loaded", loaded)
    return result


@pytest.fixture
def adapter(monkeypatch: pytest.MonkeyPatch) -> IsaacSimBackendAdapter:
    """Provide the unloaded adapter used by asset/preflight boundary tests."""
    return stub_adapter(monkeypatch)


def native_interpreter() -> str:
    """Require explicit opt-in without probing, importing, or starting Isaac."""
    selected = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not selected:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to run this isolated Isaac SDK check")
    return selected


def run_native_report(
    source: str,
    directory: Path,
    first_argument: Path,
    *arguments: str,
    report_name: str = "completed.json",
    log_name: str = "native.log",
    timeout: int = 300,
) -> dict[str, Any]:
    """Run one isolated child and require its explicit pre-shutdown JSON proof.

    The script owns its application, physics oracle, cleanup, and publication
    before native fast shutdown. Exit zero alone never proves completed work.
    All output streams to disk so a deadline preserves the native diagnostic.
    """
    interpreter = native_interpreter()
    report, log = directory / report_name, directory / log_name
    environment = os.environ.copy()
    environment.update(PYTHONPATH=str(SOURCE_ROOT), PYTHONNOUSERSITE="1", PYTHONUNBUFFERED="1")
    try:
        with log.open("w", encoding="utf-8") as output:
            child = subprocess.run(
                [
                    interpreter,
                    "-c",
                    textwrap.dedent(source),
                    str(first_argument),
                    str(report),
                    *arguments,
                ],
                cwd=directory,
                env=environment,
                stdout=output,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                timeout=timeout,
                check=False,
            )
    except subprocess.TimeoutExpired:
        pytest.fail(f"Native Isaac check exceeded {timeout} s; child killed/reaped. Log: {log}")
    diagnostics = log.read_text(encoding="utf-8", errors="replace")[-12_000:]
    assert child.returncode == 0, f"Native exit {child.returncode}; log: {log}\n{diagnostics}"
    assert report.is_file(), f"Missing native completion report; log: {log}\n{diagnostics}"
    result = json.loads(report.read_text(encoding="utf-8"))
    assert isinstance(result, dict), f"Native report must be an object: {report}\n{diagnostics}"
    return cast(dict[str, Any], result)
