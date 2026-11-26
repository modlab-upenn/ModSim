"""Correctness and evidence-integrity tests for development performance tools."""

from __future__ import annotations

import gc
import importlib.util
import json
import weakref
from argparse import Namespace
from pathlib import Path
from typing import Any

import pytest
from benchmarks._workloads import WORKLOADS, Workload, make_workload
from tools.performance import run


@pytest.mark.parametrize("name", [name for name in WORKLOADS if name != "gui-cycle"])
def test_workloads_validate_repeated_real_operations(name: str) -> None:
    fixture = make_workload(name, 4)
    try:
        fixture.validate(fixture.operation())
        fixture.validate(fixture.operation())
    finally:
        fixture.close()


def test_workload_rejects_invalid_dimensions() -> None:
    for size in (0, -1, True):
        with pytest.raises(ValueError, match="positive"):
            make_workload("assemblies", size)
    with pytest.raises(ValueError, match="unknown"):
        make_workload("missing", 1)
    with pytest.raises(ValueError, match="one widget"):
        make_workload("gui-cycle", 100)


def test_measurement_validates_results_instead_of_timing_a_failed_operation() -> None:
    def invalid(_result: object) -> None:
        raise AssertionError("bad result")

    fixture = Workload("incorrect", 1, "fixture", "constant", lambda: False, invalid)
    with pytest.raises(AssertionError, match="bad result"):
        run.measure(fixture, repeats=1, target_s=0.00001)


def test_timing_refuses_an_active_profiler(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(run.sys, "getprofile", lambda: object())
    with pytest.raises(RuntimeError, match="without coverage"):
        run.bench(Namespace(output_dir=tmp_path))


def test_failed_run_leaves_failure_evidence_and_does_not_reuse_success(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    output = tmp_path / "failed"
    monkeypatch.setattr(run.sys, "argv", ["run.py", "bench", "--output-dir", str(output)])

    def failed(_arguments: Any) -> None:
        raise RuntimeError("intentional workload error")

    monkeypatch.setattr(run, "bench", failed)
    with pytest.raises(RuntimeError, match="intentional"):
        run.main()
    status = json.loads((output / "run-status.json").read_text())
    assert status["status"] == "failed"
    assert not (output / "benchmark.json").exists()
    (output / "benchmark.json").write_text("{}")
    with pytest.raises(FileExistsError, match="fresh"):
        run.main()


def test_comparison_rejects_different_workload_definitions(tmp_path: Path) -> None:
    base = {
        "workload": "fixture",
        "size": 1,
        "dimension": "modules",
        "scope": "operations",
        "median_s": 1.0,
    }
    before, after = tmp_path / "before.json", tmp_path / "after.json"
    before.write_text(json.dumps({"metadata": {}, "results": [base]}))
    after.write_text(json.dumps({"metadata": {}, "results": [dict(base, dimension="events")]}))
    with pytest.raises(ValueError, match="Incompatible"):
        run.compare(Namespace(before=before, after=after, output_dir=tmp_path))
    assert not (tmp_path / "comparison.json").exists()


def test_sampling_wrapper_success_requires_workload_child_evidence(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def sampler_succeeds(*_args: object, **_kwargs: object) -> None:
        return None

    monkeypatch.setattr(run.subprocess, "run", sampler_succeeds)
    arguments = Namespace(
        profiler="py-spy",
        output_dir=tmp_path,
        workload="assemblies",
        size=2,
        iterations=2,
    )
    with pytest.raises(RuntimeError, match="did not record"):
        run.profile(arguments)
    assert not (tmp_path / "profile.json").exists()


def test_gui_cycle_fixture_destroys_its_top_level_widgets(
    application: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    from modsim_robotics_studio import runtime_events

    original = runtime_events.RuntimeEventLogWidget
    created: list[weakref.ReferenceType[Any]] = []
    destroyed: list[bool] = []

    def track_widget() -> Any:
        widget = original()
        created.append(weakref.ref(widget))
        widget.destroyed.connect(lambda: destroyed.append(True))
        return widget

    monkeypatch.setattr(runtime_events, "RuntimeEventLogWidget", track_widget)
    fixture = make_workload("gui-cycle", 1)
    try:
        for _ in range(4):
            fixture.validate(fixture.operation())
    finally:
        fixture.close()
    gc.collect()
    assert len(created) == len(destroyed) == 4
    assert all(reference() is None for reference in created)


@pytest.fixture
def application(monkeypatch: pytest.MonkeyPatch) -> Any:
    if importlib.util.find_spec("PySide6") is None:
        pytest.skip("Studio dependencies are unavailable")
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    return QApplication.instance() or QApplication([])
