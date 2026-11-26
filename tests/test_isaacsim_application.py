"""GPU-free checks of the isolated Isaac application's ownership contract."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from threading import Thread
from types import ModuleType, SimpleNamespace

import pytest

from modsim_robotics_backend_isaacsim import _host
from modsim_robotics_backend_isaacsim import application as application_module
from modsim_robotics_backend_isaacsim.application import (
    ISAAC_SIM_VERSION,
    IsaacSimApplication,
    IsaacSimApplicationError,
)


@dataclass
class _NativeApplication:
    running: bool = True
    updates: int = 0
    closes: int = 0
    update_error: bool = False
    close_error: bool = False
    close_exits: bool = False

    def is_running(self) -> bool:
        return self.running

    def update(self) -> None:
        if self.update_error:
            raise RuntimeError("native update failed")
        self.updates += 1

    def close(self) -> None:
        self.closes += 1
        if self.close_error:
            raise RuntimeError("native cleanup failed")
        if self.close_exits:
            raise SystemExit(0)
        self.running = False


@dataclass
class _Runtime:
    native: _NativeApplication = field(default_factory=_NativeApplication)
    configurations: list[dict[str, object]] = field(
        default_factory=lambda: list[dict[str, object]]()
    )
    startup_error: bool = False

    def create(self, configuration: dict[str, object]) -> _NativeApplication:
        self.configurations.append(configuration)
        if self.startup_error:
            raise RuntimeError("native startup failed")
        return self.native


class _NativeModule(ModuleType):
    SimulationApp: Callable[[dict[str, object]], _NativeApplication]


@pytest.fixture
def runtime(monkeypatch: pytest.MonkeyPatch) -> _Runtime:
    runtime = _Runtime()
    native_module = _NativeModule("isaacsim")
    native_module.SimulationApp = runtime.create

    def import_native(name: str) -> ModuleType:
        assert name == "isaacsim"
        return native_module

    def distribution_version(name: str) -> str:
        assert name == "isaacsim"
        return ISAAC_SIM_VERSION

    monkeypatch.setattr(application_module, "_application_claimed", False)
    monkeypatch.setattr(application_module, "sys", SimpleNamespace(version_info=(3, 12)))
    monkeypatch.setattr(application_module.importlib, "import_module", import_native)
    monkeypatch.setattr(application_module.importlib.metadata, "version", distribution_version)
    return runtime


def test_importing_and_constructing_the_backend_does_not_load_native_modules() -> None:
    source = Path(__file__).resolve().parents[1] / "src"
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(source)
    code = (
        "import json,sys; import modsim_robotics_backend_isaacsim as backend; "
        "backend.IsaacSimApplication(); "
        "print(json.dumps(sorted(n for n in sys.modules if "
        "n.split('.')[0] in {'isaacsim','omni','pxr','PySide6','mujoco',"
        "'modsim_robotics','modsim_robotics_studio'})))"
    )
    child = subprocess.run(
        [sys.executable, "-c", code],
        env=environment,
        capture_output=True,
        text=True,
        check=True,
        timeout=15,
    )
    assert json.loads(child.stdout) == []


def test_application_has_one_lifetime_per_process(runtime: _Runtime) -> None:
    application = IsaacSimApplication()
    application.start()
    application.update()
    application.close()
    application.close()

    assert runtime.native.updates == 1
    assert runtime.native.closes == 1
    assert runtime.configurations[0]["fast_shutdown"] is True
    assert runtime.configurations[0]["shutdown_watchdog_timeout"] == 30.0
    with pytest.raises(IsaacSimApplicationError, match="fresh Isaac host"):
        application.start()
    with pytest.raises(IsaacSimApplicationError, match="fresh Isaac host"):
        IsaacSimApplication().start()


@pytest.mark.parametrize("operation", ["start", "update", "close"])
def test_application_rejects_operations_outside_the_main_thread(
    runtime: _Runtime, operation: str
) -> None:
    application = IsaacSimApplication()
    if operation != "start":
        application.start()
    failures: list[Exception] = []
    callback: Callable[[], None] = getattr(application, operation)

    def execute() -> None:
        try:
            callback()
        except Exception as error:
            failures.append(error)

    worker = Thread(target=execute)
    worker.start()
    worker.join(timeout=5)
    assert not worker.is_alive()
    assert len(failures) == 1
    assert isinstance(failures[0], IsaacSimApplicationError)
    assert "main thread" in str(failures[0])
    assert runtime.native.updates == 0
    assert runtime.native.closes == 0
    application.close()


def test_close_before_start_permanently_ends_the_instance(runtime: _Runtime) -> None:
    application = IsaacSimApplication()
    application.close()
    with pytest.raises(IsaacSimApplicationError, match="fresh Isaac host"):
        application.start()
    assert runtime.configurations == []


def test_updates_require_a_running_native_application(runtime: _Runtime) -> None:
    application = IsaacSimApplication()
    with pytest.raises(IsaacSimApplicationError, match="before updating"):
        application.update()
    application.start()
    runtime.native.running = False
    with pytest.raises(IsaacSimApplicationError, match="before updating"):
        application.update()
    application.close()
    with pytest.raises(IsaacSimApplicationError, match="before updating"):
        application.update()
    assert runtime.native.updates == 0


def test_owner_can_clean_up_after_native_window_exit_before_application_close(
    runtime: _Runtime,
) -> None:
    application = IsaacSimApplication()
    with pytest.raises(IsaacSimApplicationError, match="before updating"):
        application.require_owner()
    application.start()
    runtime.native.running = False
    assert application.is_running() is False
    application.require_owner()
    with pytest.raises(IsaacSimApplicationError, match="before updating"):
        application.require_running()
    assert runtime.native.updates == 0
    application.close()
    assert runtime.native.closes == 1
    with pytest.raises(IsaacSimApplicationError, match="before updating"):
        application.require_owner()


def test_missing_distribution_fails_before_importing_native_code(
    runtime: _Runtime, monkeypatch: pytest.MonkeyPatch
) -> None:
    def missing_version(name: str) -> str:
        raise application_module.importlib.metadata.PackageNotFoundError(name)

    monkeypatch.setattr(application_module.importlib.metadata, "version", missing_version)
    with pytest.raises(IsaacSimApplicationError, match="not installed"):
        IsaacSimApplication().start()
    assert runtime.configurations == []


def test_wrong_distribution_fails_before_importing_native_code(
    runtime: _Runtime, monkeypatch: pytest.MonkeyPatch
) -> None:
    def old_version(name: str) -> str:
        assert name == "isaacsim"
        return "5.1.0.0"

    monkeypatch.setattr(application_module.importlib.metadata, "version", old_version)
    with pytest.raises(IsaacSimApplicationError, match=r"found 5\.1\.0\.0"):
        IsaacSimApplication().start()
    assert runtime.configurations == []


def test_wrong_python_fails_before_importing_native_code(
    runtime: _Runtime, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(application_module, "sys", SimpleNamespace(version_info=(3, 11)))
    with pytest.raises(IsaacSimApplicationError, match=r"requires Python 3\.12"):
        IsaacSimApplication().start()
    assert runtime.configurations == []


def test_failed_startup_still_consumes_the_native_process_lifetime(runtime: _Runtime) -> None:
    runtime.startup_error = True
    application = IsaacSimApplication()
    with pytest.raises(IsaacSimApplicationError, match="native startup failed"):
        application.start()
    application.close()
    with pytest.raises(IsaacSimApplicationError, match="fresh Isaac host"):
        IsaacSimApplication().start()
    assert len(runtime.configurations) == 1


def _run_host(
    monkeypatch: pytest.MonkeyPatch,
    report: Path,
    *,
    pack: Path | None = None,
    count: int = 1,
    steps: int = 0,
    dt: float = 1.0 / 240.0,
    ground: bool = False,
    height: float = 1.0,
    demo: str | None = None,
) -> int:
    arguments = [
        "isaac-host",
        "--report",
        str(report),
        "--updates",
        "2",
        "--steps",
        str(steps),
        "--dt",
        str(dt),
        "--height",
        str(height),
    ]
    if pack is not None:
        arguments.extend(["--pack", str(pack), "--count", str(count)])
    if ground:
        arguments.append("--ground")
    if demo is not None:
        arguments.extend(["--demo", demo])
    monkeypatch.setattr(_host.sys, "argv", arguments)
    return _host._main()  # pyright: ignore[reportPrivateUsage]


@pytest.mark.parametrize("failure", ["startup", "update", "cleanup"])
def test_host_does_not_confirm_success_when_native_work_or_cleanup_fails(
    runtime: _Runtime,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    failure: str,
) -> None:
    if failure == "startup":
        runtime.native.running = False
    elif failure == "update":
        runtime.native.update_error = True
    else:
        runtime.native.close_error = True
    report = tmp_path / "completion.json"

    assert _run_host(monkeypatch, report) == 1
    assert not report.exists()
    assert runtime.native.closes == 1


def test_host_reports_completed_updates_and_requests_shutdown(
    runtime: _Runtime, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    report = tmp_path / "completion.json"
    assert _run_host(monkeypatch, report) == 0
    assert runtime.native.closes == 1
    assert runtime.native.running is False
    assert runtime.native.updates == 2
    assert json.loads(report.read_text()) == {
        "version": ISAAC_SIM_VERSION,
        "pid": os.getpid(),
        "headless": True,
        "updates": 2,
        "shutdown_requested": True,
        "pack_id": None,
        "module_count": 0,
        "physics_step_count": 0,
        "simulation_time_s": 0.0,
        "demo": None,
        "demo_completed": False,
        "dock_count": 0,
        "undock_count": 0,
    }


def test_host_loads_a_robot_pack_through_runtime_session_and_releases_it(
    runtime: _Runtime,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    example_pack_dir: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    from modsim_robotics.backends.mock import MockBackendAdapter
    from modsim_robotics_backend_isaacsim import adapter as adapter_module

    released: list[MockBackendAdapter] = []
    original_shutdown = MockBackendAdapter.shutdown

    def make_adapter(
        application: IsaacSimApplication,
        *,
        timestep_s: float,
        ground: bool,
        gravity: tuple[float, float, float],
    ) -> MockBackendAdapter:
        application.require_running()
        assert timestep_s == 1.0 / 240.0
        assert ground is False
        assert gravity == (0.0, 0.0, -9.81)
        return MockBackendAdapter()

    def shutdown(adapter: MockBackendAdapter) -> None:
        released.append(adapter)
        original_shutdown(adapter)

    monkeypatch.setattr(adapter_module, "IsaacSimBackendAdapter", make_adapter)
    monkeypatch.setattr(MockBackendAdapter, "shutdown", shutdown)
    report = tmp_path / "loaded.json"
    assert _run_host(monkeypatch, report, pack=example_pack_dir, count=2) == 0
    evidence = json.loads(report.read_text(encoding="utf-8"))
    assert evidence["pack_id"] == "generic_cube"
    assert evidence["module_count"] == 2
    assert evidence["physics_step_count"] == 0
    assert evidence["simulation_time_s"] == 0.0
    assert len(released) == 1
    assert runtime.native.updates == 2
    output = capsys.readouterr().out
    assert "through RuntimeSession" in output
    assert "generic_cube_0" in output
    assert "generic_cube_1" in output


def test_host_steps_through_session_and_reports_state_before_cleanup(
    runtime: _Runtime,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    example_pack_dir: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    from modsim_robotics import RuntimeSession
    from modsim_robotics.backends.mock import MockBackendAdapter
    from modsim_robotics_backend_isaacsim import adapter as adapter_module

    sessions: list[RuntimeSession] = []
    step_options: list[tuple[float, bool]] = []
    original_step = RuntimeSession.step
    original_shutdown = MockBackendAdapter.shutdown
    shutdown_count = 0

    def make_adapter(
        application: IsaacSimApplication,
        *,
        timestep_s: float,
        ground: bool,
        gravity: tuple[float, float, float],
    ) -> MockBackendAdapter:
        application.require_running()
        assert timestep_s == 0.01
        assert ground is True
        assert gravity == (0.0, 0.0, -9.81)
        return MockBackendAdapter()

    def step(session: RuntimeSession, dt_s: float, *, process_connectors: bool = True) -> None:
        step_options.append((dt_s, process_connectors))
        sessions.append(session)
        original_step(session, dt_s, process_connectors=process_connectors)

    def shutdown(adapter: MockBackendAdapter) -> None:
        nonlocal shutdown_count
        shutdown_count += 1
        original_shutdown(adapter)

    monkeypatch.setattr(adapter_module, "IsaacSimBackendAdapter", make_adapter)
    monkeypatch.setattr(RuntimeSession, "step", step)
    monkeypatch.setattr(MockBackendAdapter, "shutdown", shutdown)
    report = tmp_path / "stepped.json"
    assert (
        _run_host(
            monkeypatch,
            report,
            pack=example_pack_dir,
            count=2,
            steps=3,
            dt=0.01,
            ground=True,
            height=1.5,
        )
        == 0
    )
    evidence = json.loads(report.read_text(encoding="utf-8"))
    assert evidence["physics_step_count"] == 3
    assert evidence["simulation_time_s"] == pytest.approx(0.03)
    assert evidence["updates"] == 2
    assert runtime.native.updates == 5
    assert step_options == [(0.01, False)] * 3
    assert shutdown_count == 1
    assert all(module.pose.translation[2] == 1.5 for module in sessions[0].world.modules.values())
    output = capsys.readouterr().out
    assert "completed 3 physics steps; simulation_time_s=0.03; final poses:" in output


@pytest.mark.parametrize(
    "flags",
    [
        ["--steps", "1"],
        ["--ground"],
        ["--steps", "-1"],
        ["--dt", "0"],
        ["--dt", "nan"],
        ["--height", "inf"],
    ],
)
def test_host_rejects_invalid_physics_configuration_before_startup(
    runtime: _Runtime, monkeypatch: pytest.MonkeyPatch, tmp_path: Path, flags: list[str]
) -> None:
    report = tmp_path / "invalid.json"
    monkeypatch.setattr(_host.sys, "argv", ["isaac-host", "--report", str(report), *flags])
    with pytest.raises(SystemExit) as stopped:
        _host._main()  # pyright: ignore[reportPrivateUsage]
    assert stopped.value.code == 2
    assert runtime.configurations == []
    assert not report.exists()


def test_host_does_not_confirm_a_failed_physics_step(
    runtime: _Runtime,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    example_pack_dir: Path,
) -> None:
    from modsim_robotics.backends.mock import MockBackendAdapter
    from modsim_robotics_backend_isaacsim import adapter as adapter_module

    released: list[MockBackendAdapter] = []
    original_shutdown = MockBackendAdapter.shutdown

    def make_adapter(
        application: IsaacSimApplication,
        *,
        timestep_s: float,
        ground: bool,
        gravity: tuple[float, float, float],
    ) -> MockBackendAdapter:
        application.require_running()
        return MockBackendAdapter()

    def fail_step(adapter: MockBackendAdapter, dt_s: float) -> None:
        raise RuntimeError("physics simulation failed")

    def shutdown(adapter: MockBackendAdapter) -> None:
        released.append(adapter)
        original_shutdown(adapter)

    monkeypatch.setattr(adapter_module, "IsaacSimBackendAdapter", make_adapter)
    monkeypatch.setattr(MockBackendAdapter, "step", fail_step)
    monkeypatch.setattr(MockBackendAdapter, "shutdown", shutdown)
    report = tmp_path / "failed-physics.json"
    assert _run_host(monkeypatch, report, pack=example_pack_dir, steps=1) == 1
    assert not report.exists()
    assert runtime.native.closes == 1
    assert runtime.native.updates == 0
    assert len(released) == 1


@pytest.mark.parametrize("work_succeeds", [True, False])
def test_docking_host_counts_modules_and_reports_only_completed_work_before_fast_exit(
    runtime: _Runtime,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    example_pack_dir: Path,
    work_succeeds: bool,
) -> None:
    from modsim_robotics import RuntimeSession
    from modsim_robotics.backends.mock import MockBackendAdapter
    from modsim_robotics_backend_isaacsim import _docking_demo
    from modsim_robotics_backend_isaacsim import adapter as adapter_module

    def make_adapter(
        application: IsaacSimApplication,
        *,
        timestep_s: float,
        ground: bool,
        gravity: tuple[float, float, float],
    ) -> MockBackendAdapter:
        application.require_running()
        assert timestep_s == 0.01
        assert not ground
        assert gravity == (0.0, 0.0, 0.0)
        return MockBackendAdapter()

    def run_demo(
        session: RuntimeSession, application: IsaacSimApplication, steps: int, dt: float
    ) -> dict[str, object]:
        assert len(session.world.modules) == 2
        assert len(session.handles.bodies) == 10
        if not work_succeeds:
            raise RuntimeError("docking demonstration did not complete")
        for _ in range(steps):
            session.step(dt, process_connectors=False)
            application.update()
        return {"demo": "dock_undock", "demo_completed": True, "dock_count": 1, "undock_count": 1}

    monkeypatch.setattr(adapter_module, "IsaacSimBackendAdapter", make_adapter)
    monkeypatch.setattr(_docking_demo, "run_docking_demo", run_demo)
    runtime.native.close_exits = True
    report = tmp_path / "docking.json"
    with pytest.raises(SystemExit) as stopped:
        _run_host(
            monkeypatch,
            report,
            pack=example_pack_dir.parent / "smores_ep",
            count=2,
            steps=4,
            dt=0.01,
            demo="dock_undock",
        )
    assert stopped.value.code == 0
    assert report.exists() is work_succeeds
    if work_succeeds:
        evidence = json.loads(report.read_text())
        assert evidence["module_count"] == 2
        assert evidence["demo"] == "dock_undock"
        assert evidence["demo_completed"] is True
        assert evidence["dock_count"] == evidence["undock_count"] == 1
        assert evidence["physics_step_count"] == 4
        assert evidence["simulation_time_s"] == pytest.approx(0.04)
        assert runtime.native.updates == 6


@pytest.mark.parametrize("work_succeeds", [True, False])
def test_native_zero_exit_during_close_cannot_turn_failed_work_into_success(
    runtime: _Runtime,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    work_succeeds: bool,
) -> None:
    runtime.native.close_exits = True
    runtime.native.update_error = not work_succeeds
    report = tmp_path / "completion.json"

    with pytest.raises(SystemExit) as stopped:
        _run_host(monkeypatch, report)

    assert stopped.value.code == 0
    assert runtime.native.closes == 1
    assert report.exists() is work_succeeds
    if work_succeeds:
        evidence = json.loads(report.read_text())
        assert evidence["updates"] == 2
        assert evidence["shutdown_requested"] is True
