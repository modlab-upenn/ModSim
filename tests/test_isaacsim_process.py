"""Check the isolated host boundary without requiring NVIDIA in the parent."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace
from typing import TextIO, cast

import pytest

from modsim_robotics_backend_isaacsim import process as process_module
from modsim_robotics_backend_isaacsim.application import ISAAC_SIM_VERSION
from modsim_robotics_backend_isaacsim.process import (
    ISAAC_SIM_PYTHON_ENV,
    IsaacSimProcessError,
    check_isaacsim_process,
)


@dataclass
class _Child:
    report: object = field(
        default_factory=lambda: {
            "version": ISAAC_SIM_VERSION,
            "pid": 4321,
            "headless": True,
            "updates": 3,
            "shutdown_requested": True,
            "physics_step_count": 0,
            "simulation_time_s": 0.0,
            "demo": None,
            "demo_completed": False,
            "dock_count": 0,
            "undock_count": 0,
        }
    )
    write_report: bool = True
    raw_report: str | None = None
    returncode: int = 0
    invalid_log_bytes: bool = False
    command: list[str] = field(default_factory=lambda: list[str]())
    environment: dict[str, str] = field(default_factory=lambda: dict[str, str]())

    def run(
        self,
        command: list[str],
        *,
        cwd: str,
        env: dict[str, str],
        stdin: int,
        stdout: TextIO,
        stderr: int,
        encoding: str,
        errors: str,
        timeout: float,
        check: bool,
    ) -> subprocess.CompletedProcess[str]:
        self.command = command
        self.environment = env
        imports_path = Path(env["PYTHONPATH"])
        assert imports_path.parent == Path(cwd)
        expected_packages = {"modsim_robotics_backend_isaacsim"}
        if "--pack" in command:
            expected_packages.add("modsim_robotics")
            assert (imports_path / "modsim_robotics" / "__init__.py").is_file()
        assert {path.name for path in imports_path.iterdir()} == expected_packages
        staged_package = imports_path / "modsim_robotics_backend_isaacsim"
        assert (staged_package / "application.py").is_file()
        assert (staged_package / "_host.py").is_file()
        assert not list(staged_package.rglob("__pycache__"))
        assert not list(staged_package.rglob("*.pyc"))
        assert stdin == subprocess.DEVNULL
        assert Path(stdout.name).name == "native.log"
        assert stderr == subprocess.STDOUT
        assert encoding == "utf-8"
        assert errors == "replace"
        assert timeout > 0
        assert check is False
        stdout.write("native logs\n")
        if self.invalid_log_bytes:
            stdout.flush()
            os.write(stdout.fileno(), b"invalid UTF-8: \xff\n")
        if self.write_report:
            path = Path(command[command.index("--report") + 1])
            path.write_text(
                self.raw_report if self.raw_report is not None else json.dumps(self.report)
            )
        return subprocess.CompletedProcess(command, self.returncode)


@pytest.fixture
def child(monkeypatch: pytest.MonkeyPatch) -> _Child:
    child = _Child()
    monkeypatch.setattr(process_module.subprocess, "run", child.run)
    return child


def test_explicit_interpreter_preserves_venv_symlink_and_overrides_environment(
    child: _Child, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    interpreter = tmp_path / "venv-python"
    interpreter.symlink_to(sys.executable)
    monkeypatch.setenv(ISAAC_SIM_PYTHON_ENV, "/missing/isaac-python")
    monkeypatch.setenv("PYTHONPATH", "/unrelated/development/site-packages")
    result = check_isaacsim_process(interpreter)

    assert result.python_executable == str(interpreter)
    assert result.process_id == 4321
    assert result.version == ISAAC_SIM_VERSION
    assert result.headless is True
    assert result.update_count == 3
    assert result.physics_step_count == 0
    assert result.simulation_time_s == 0.0
    assert result.output == "native logs\n"
    assert child.command[:3] == [
        str(interpreter),
        "-m",
        "modsim_robotics_backend_isaacsim._host",
    ]
    assert child.environment["PYTHONNOUSERSITE"] == "1"
    assert child.environment["PYTHONPATH"] != str(Path(process_module.__file__).parent.parent)
    assert "--gui" not in child.command


def test_environment_selects_the_dedicated_interpreter(
    child: _Child, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv(ISAAC_SIM_PYTHON_ENV, sys.executable)
    assert check_isaacsim_process().python_executable == sys.executable
    assert child.command[0] == sys.executable


def _pack_report(**changes: object) -> dict[str, object]:
    return {
        "version": ISAAC_SIM_VERSION,
        "pid": 4321,
        "headless": True,
        "updates": 3,
        "shutdown_requested": True,
        "pack_id": "generic_cube",
        "module_count": 2,
        "physics_step_count": 0,
        "simulation_time_s": 0.0,
        "demo": None,
        "demo_completed": False,
        "dock_count": 0,
        "undock_count": 0,
        **changes,
    }


def test_pack_path_and_count_are_forwarded_with_isolated_core_sources(
    child: _Child, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    monkeypatch.chdir(tmp_path)
    pack = tmp_path / "robot_pack"
    pack.mkdir()
    child.report = _pack_report()
    result = check_isaacsim_process(sys.executable, pack_path="robot_pack", module_count=2)

    assert child.command[child.command.index("--pack") + 1] == str(pack)
    assert child.command[child.command.index("--count") + 1] == "2"
    assert result.pack_id == "generic_cube"
    assert result.module_count == 2
    assert child.command[child.command.index("--height") + 1] == "1.0"


def test_physics_options_and_measured_time_are_forwarded_and_checked(
    child: _Child, tmp_path: Path
) -> None:
    child.report = _pack_report(physics_step_count=480, simulation_time_s=1.9999999999999942)
    result = check_isaacsim_process(
        sys.executable,
        pack_path=tmp_path,
        module_count=2,
        physics_steps=480,
        timestep_s=1.0 / 240.0,
        ground=True,
        height_m=1.5,
    )
    assert child.command[child.command.index("--steps") + 1] == "480"
    assert float(child.command[child.command.index("--dt") + 1]) == 1.0 / 240.0
    assert child.command[child.command.index("--height") + 1] == "1.5"
    assert "--ground" in child.command
    assert result.physics_step_count == 480
    assert result.simulation_time_s == pytest.approx(2.0)
    assert result.update_count == 3


def test_docking_demo_is_forwarded_and_requires_complete_lifecycle_evidence(
    child: _Child, tmp_path: Path
) -> None:
    child.report = _pack_report(
        physics_step_count=1200,
        simulation_time_s=5.0,
        demo="dock_undock",
        demo_completed=True,
        dock_count=1,
        undock_count=1,
    )
    result = check_isaacsim_process(
        sys.executable,
        pack_path=tmp_path,
        module_count=2,
        physics_steps=1200,
        demo="dock_undock",
    )
    assert child.command[child.command.index("--demo") + 1] == "dock_undock"
    assert result.demo == "dock_undock"
    assert result.demo_completed is True
    assert result.dock_count == result.undock_count == 1


@pytest.mark.parametrize(
    "settings",
    [
        {"demo": "unknown"},
        {"module_count": 1},
        {"physics_steps": 0},
        {"ground": True},
        {"pack_path": None, "module_count": 1, "physics_steps": 0},
    ],
)
def test_invalid_docking_demo_setup_is_rejected_before_launch(
    child: _Child, tmp_path: Path, settings: dict[str, object]
) -> None:
    options = {
        "pack_path": tmp_path,
        "module_count": 2,
        "physics_steps": 1200,
        "demo": "dock_undock",
        **settings,
    }
    with pytest.raises(ValueError):
        check_isaacsim_process(sys.executable, **options)  # type: ignore[arg-type]
    assert child.command == []


@pytest.mark.parametrize(
    "changes",
    [
        {"demo": None},
        {"demo": "unknown"},
        {"demo_completed": False},
        {"demo_completed": 1},
        {"dock_count": True},
        {"dock_count": 0},
        {"undock_count": 2},
        {"undock_count": 1.0},
    ],
)
def test_docking_demo_report_must_match_the_requested_successful_cycle(
    child: _Child, tmp_path: Path, changes: dict[str, object]
) -> None:
    child.report = _pack_report(
        **{
            "physics_step_count": 1200,
            "simulation_time_s": 5.0,
            "demo": "dock_undock",
            "demo_completed": True,
            "dock_count": 1,
            "undock_count": 1,
            **changes,
        }
    )
    with pytest.raises(IsaacSimProcessError, match="requested docking demonstration"):
        check_isaacsim_process(
            sys.executable,
            pack_path=tmp_path,
            module_count=2,
            physics_steps=1200,
            demo="dock_undock",
        )


def test_ordinary_run_cannot_report_an_unrequested_docking_cycle(child: _Child) -> None:
    cast("dict[str, object]", child.report).update(
        demo="dock_undock", demo_completed=True, dock_count=1, undock_count=1
    )
    with pytest.raises(IsaacSimProcessError, match="requested docking demonstration"):
        check_isaacsim_process(sys.executable)


@pytest.mark.parametrize("fail_dock, steps", [(False, 400), (True, 400), (False, 10)])
def test_private_docking_demo_uses_core_lifecycle_and_only_initial_root_writes(
    example_pack_dir: Path, fail_dock: bool, steps: int
) -> None:
    from modsim_robotics import RobotPackLoader, RuntimeSession, SceneSpec
    from modsim_robotics.backends.base import BackendError
    from modsim_robotics.backends.mock import MockBackendAdapter
    from modsim_robotics.core.ids import ModuleInstanceId
    from modsim_robotics.core.transforms import ZERO_VEC3, Transform, Vec3, vec_add, vec_scale
    from modsim_robotics_backend_isaacsim._docking_demo import run_docking_demo
    from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

    class ForceDrivenMock(MockBackendAdapter):
        """Use core docking with a unit-mass force integrator for scenario checks."""

        def __init__(self) -> None:
            super().__init__()
            self.forces: dict[ModuleInstanceId, Vec3] = {}
            self.root_write_times: list[float] = []
            self.steps_taken = 0

        def set_module_pose(self, module_id: ModuleInstanceId, pose: Transform) -> None:
            self.root_write_times.append(self.time_s)
            super().set_module_pose(module_id, pose)

        def set_module_twist(
            self,
            module_id: ModuleInstanceId,
            *,
            linear_m_s: Vec3 = ZERO_VEC3,
            angular_rad_s: Vec3 = ZERO_VEC3,
        ) -> None:
            self.root_write_times.append(self.time_s)
            super().set_module_twist(module_id, linear_m_s=linear_m_s, angular_rad_s=angular_rad_s)

        def apply_module_wrench(
            self,
            module_id: ModuleInstanceId,
            *,
            force_n: Vec3 = ZERO_VEC3,
            torque_nm: Vec3 = ZERO_VEC3,
        ) -> None:
            assert torque_nm == ZERO_VEC3
            self.forces[module_id] = force_n

        def clear_wrenches(self) -> None:
            self.forces.clear()

        def step(self, dt_s: float) -> None:
            for module_id, force in self.forces.items():
                state = self.snapshot().body(module_id, "base_link")
                assert state is not None
                super().set_module_twist(
                    module_id,
                    linear_m_s=vec_add(state.linear_velocity_m_s, vec_scale(force, dt_s)),
                )
            super().step(dt_s)
            self.steps_taken += 1

    adapter = ForceDrivenMock()
    session = RuntimeSession.create(
        RobotPackLoader().load(example_pack_dir),
        SceneSpec.grid("generic_cube", 2, spacing_m=0.2),
        adapter,
    )
    rendered: list[bool] = []
    application = cast("IsaacSimApplication", SimpleNamespace(update=lambda: rendered.append(True)))
    if fail_dock:
        adapter.fail_next_connection("injected docking refusal")
    try:
        if fail_dock or steps == 10:
            with pytest.raises(BackendError, match=r"refusal|did not complete"):
                run_docking_demo(session, application, steps, 0.01)
        else:
            assert run_docking_demo(session, application, steps, 0.01) == {
                "demo": "dock_undock",
                "demo_completed": True,
                "dock_count": 1,
                "undock_count": 1,
            }
            assert adapter.steps_taken == len(rendered) == steps
            assert session.world.time_s == pytest.approx(steps * 0.01)
            assert not session.world.connections
            assert not adapter.welds
        assert adapter.root_write_times
        assert all(time == 0 for time in adapter.root_write_times)
        assert not adapter.forces
    finally:
        session.shutdown()


@pytest.mark.parametrize("steps", [-1, True, 1.5])
def test_invalid_physics_count_is_rejected_before_launch(child: _Child, steps: int) -> None:
    with pytest.raises(ValueError, match="physics_steps must be a nonnegative integer"):
        check_isaacsim_process(sys.executable, physics_steps=steps)
    assert child.command == []


@pytest.mark.parametrize("dt", [0.0, -1.0, float("inf"), float("nan"), True])
def test_invalid_timestep_is_rejected_before_launch(child: _Child, dt: float) -> None:
    with pytest.raises(ValueError, match="timestep_s must be finite and positive"):
        check_isaacsim_process(sys.executable, timestep_s=dt)
    assert child.command == []


@pytest.mark.parametrize("height", [float("inf"), float("nan"), True])
def test_invalid_height_is_rejected_before_launch(child: _Child, height: float) -> None:
    with pytest.raises(ValueError, match="height_m must be finite"):
        check_isaacsim_process(sys.executable, height_m=height)
    assert child.command == []


@pytest.mark.parametrize("steps, ground", [(1, False), (0, True)])
def test_physics_and_ground_require_a_pack(child: _Child, steps: int, ground: bool) -> None:
    with pytest.raises(ValueError, match="require a Robot Pack"):
        check_isaacsim_process(sys.executable, physics_steps=steps, ground=ground)
    assert child.command == []


@pytest.mark.parametrize("steps, dt", [(2, 1e308), (10**400, 0.01)])
def test_overflowing_requested_time_is_rejected_before_launch(
    child: _Child, tmp_path: Path, steps: int, dt: float
) -> None:
    with pytest.raises(ValueError, match="requested simulation time must be finite"):
        check_isaacsim_process(
            sys.executable, pack_path=tmp_path, physics_steps=steps, timestep_s=dt
        )
    assert child.command == []


@pytest.mark.parametrize(
    "changes",
    [
        {"physics_step_count": None},
        {"physics_step_count": True},
        {"physics_step_count": 2.0},
        {"physics_step_count": 1},
        {"simulation_time_s": True},
        {"simulation_time_s": "0.02"},
        {"simulation_time_s": float("inf")},
        {"simulation_time_s": float("nan")},
        {"simulation_time_s": 0.01},
        {"simulation_time_s": 10**400},
    ],
)
def test_completion_requires_measured_physics_count_and_time(
    child: _Child, tmp_path: Path, changes: dict[str, object]
) -> None:
    child.report = _pack_report(**{"physics_step_count": 2, "simulation_time_s": 0.02, **changes})
    with pytest.raises(IsaacSimProcessError, match="did not confirm completed work"):
        check_isaacsim_process(
            sys.executable,
            pack_path=tmp_path,
            module_count=2,
            physics_steps=2,
            timestep_s=0.01,
        )


def test_developer_cli_runs_the_requested_pack_physics_check(
    child: _Child,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    from modsim_robotics_backend_isaacsim import __main__ as developer_command

    child.report = _pack_report(physics_step_count=2, simulation_time_s=0.02, updates=7)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "isaac-check",
            "--python",
            sys.executable,
            "--pack",
            str(tmp_path),
            "--count",
            "2",
            "--steps",
            "2",
            "--dt",
            "0.01",
            "--ground",
            "--height",
            "0.8",
            "--updates",
            "7",
        ],
    )
    assert developer_command._main() == 0  # pyright: ignore[reportPrivateUsage]
    assert "--ground" in child.command
    assert child.command[child.command.index("--height") + 1] == "0.8"
    output = capsys.readouterr().out
    assert "7 extra application updates" in output
    assert "2 physics steps; 0.02 simulated seconds" in output


@pytest.mark.parametrize("count", [0, -1, True, 1.5])
def test_invalid_module_count_is_rejected_before_launch(
    child: _Child, tmp_path: Path, count: int
) -> None:
    with pytest.raises(ValueError, match="module_count must be a positive integer"):
        check_isaacsim_process(sys.executable, pack_path=tmp_path, module_count=count)
    assert child.command == []


def test_multiple_modules_require_a_pack(child: _Child) -> None:
    with pytest.raises(ValueError, match="requires a Robot Pack"):
        check_isaacsim_process(sys.executable, module_count=2)
    assert child.command == []


def test_missing_pack_path_is_rejected_before_launch(child: _Child, tmp_path: Path) -> None:
    with pytest.raises(IsaacSimProcessError, match="Robot Pack path does not exist"):
        check_isaacsim_process(sys.executable, pack_path=tmp_path / "missing")
    assert child.command == []


@pytest.mark.parametrize(
    "changes",
    [
        {"pack_id": None},
        {"pack_id": " "},
        {"module_count": 1},
        {"module_count": True},
        {"module_count": 2.0},
    ],
)
def test_pack_loading_requires_the_requested_count_and_a_pack_identity(
    child: _Child, tmp_path: Path, changes: dict[str, object]
) -> None:
    child.report = _pack_report(**changes)
    with pytest.raises(IsaacSimProcessError, match="requested Robot Pack module count"):
        check_isaacsim_process(sys.executable, pack_path=tmp_path, module_count=2)


def test_missing_module_count_cannot_confirm_pack_loading(child: _Child, tmp_path: Path) -> None:
    report = _pack_report()
    del report["module_count"]
    child.report = report
    with pytest.raises(IsaacSimProcessError, match="requested Robot Pack module count"):
        check_isaacsim_process(sys.executable, pack_path=tmp_path, module_count=2)


def test_application_only_check_rejects_unexpected_pack_loading(child: _Child) -> None:
    child.report = _pack_report()
    with pytest.raises(IsaacSimProcessError, match="unexpectedly reported a loaded pack"):
        check_isaacsim_process(sys.executable)


def test_missing_selection_never_falls_back_to_the_parent_interpreter(
    child: _Child, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv(ISAAC_SIM_PYTHON_ENV, raising=False)
    with pytest.raises(IsaacSimProcessError, match=ISAAC_SIM_PYTHON_ENV):
        check_isaacsim_process()
    assert child.command == []


def test_invalid_interpreter_does_not_launch_a_child(child: _Child, tmp_path: Path) -> None:
    with pytest.raises(IsaacSimProcessError, match="not an executable file"):
        check_isaacsim_process(tmp_path)
    assert child.command == []


def test_gui_request_is_checked_against_the_child_report(child: _Child) -> None:
    child.report = {
        "version": ISAAC_SIM_VERSION,
        "pid": 4321,
        "headless": False,
        "updates": 7,
        "shutdown_requested": True,
        "physics_step_count": 0,
        "simulation_time_s": 0.0,
        "demo": None,
        "demo_completed": False,
        "dock_count": 0,
        "undock_count": 0,
    }
    result = check_isaacsim_process(sys.executable, headless=False, update_count=7)
    assert result.headless is False
    assert result.update_count == 7
    assert "--gui" in child.command


@pytest.mark.parametrize("count", [0, -1, True, 1.5])
def test_invalid_update_count_is_rejected_before_launch(child: _Child, count: int) -> None:
    with pytest.raises(ValueError, match="positive integer"):
        check_isaacsim_process(sys.executable, update_count=count)
    assert child.command == []


@pytest.mark.parametrize("timeout", [0.0, -1.0, float("inf"), float("nan"), True])
def test_invalid_timeout_is_rejected_before_launch(child: _Child, timeout: float) -> None:
    with pytest.raises(ValueError, match="finite and positive"):
        check_isaacsim_process(sys.executable, timeout_s=timeout)
    assert child.command == []


def test_timeout_reports_captured_diagnostics(monkeypatch: pytest.MonkeyPatch) -> None:
    def timeout(*args: object, **kwargs: object) -> subprocess.CompletedProcess[str]:
        native_log = cast("TextIO", kwargs["stdout"])
        native_log.write("startup was blocked")
        raise subprocess.TimeoutExpired("isaac-host", 0.1)

    monkeypatch.setattr(process_module.subprocess, "run", timeout)
    with pytest.raises(IsaacSimProcessError, match=r"timed out.*killed/reaped") as failure:
        check_isaacsim_process(sys.executable, timeout_s=0.1)
    assert "startup was blocked" in str(failure.value)


def test_native_logs_with_invalid_utf8_remain_available_for_diagnostics(child: _Child) -> None:
    child.invalid_log_bytes = True
    result = check_isaacsim_process(sys.executable)
    assert result.output == "native logs\ninvalid UTF-8: \ufffd\n"


def test_launch_error_is_actionable(monkeypatch: pytest.MonkeyPatch) -> None:
    def unavailable(*args: object, **kwargs: object) -> subprocess.CompletedProcess[str]:
        raise OSError("interpreter disappeared")

    monkeypatch.setattr(process_module.subprocess, "run", unavailable)
    with pytest.raises(IsaacSimProcessError, match=r"Could not launch.*interpreter disappeared"):
        check_isaacsim_process(sys.executable)


def test_nonzero_exit_cannot_be_overridden_by_a_success_report(child: _Child) -> None:
    child.returncode = 9
    with pytest.raises(IsaacSimProcessError, match="exited with status 9") as failure:
        check_isaacsim_process(sys.executable)
    assert "native logs" in str(failure.value)


def test_zero_exit_without_shutdown_confirmation_is_rejected(child: _Child) -> None:
    child.write_report = False
    with pytest.raises(
        IsaacSimProcessError, match="did not confirm completed work and shutdown request"
    ):
        check_isaacsim_process(sys.executable)


@pytest.mark.parametrize(
    "report",
    [
        [],
        {"version": ISAAC_SIM_VERSION, "pid": 4321, "headless": True, "updates": 3},
        {
            "version": "5.1.0.0",
            "pid": 4321,
            "headless": True,
            "updates": 3,
            "shutdown_requested": True,
        },
        {
            "version": ISAAC_SIM_VERSION,
            "pid": True,
            "headless": True,
            "updates": 3,
            "shutdown_requested": True,
        },
        {
            "version": ISAAC_SIM_VERSION,
            "pid": 0,
            "headless": True,
            "updates": 3,
            "shutdown_requested": True,
        },
        {
            "version": ISAAC_SIM_VERSION,
            "pid": 4321,
            "headless": 1,
            "updates": 3,
            "shutdown_requested": True,
        },
        {
            "version": ISAAC_SIM_VERSION,
            "pid": 4321,
            "headless": True,
            "updates": 3.0,
            "shutdown_requested": True,
        },
        {
            "version": ISAAC_SIM_VERSION,
            "pid": 4321,
            "headless": True,
            "updates": 2,
            "shutdown_requested": True,
        },
        {
            "version": ISAAC_SIM_VERSION,
            "pid": 4321,
            "headless": True,
            "updates": 3,
            "shutdown_requested": False,
        },
    ],
)
def test_incomplete_or_mismatched_completion_report_is_rejected(
    child: _Child, report: object
) -> None:
    child.report = report
    with pytest.raises(
        IsaacSimProcessError, match="did not confirm completed work and shutdown request"
    ):
        check_isaacsim_process(sys.executable)


def test_invalid_json_completion_report_is_rejected(child: _Child) -> None:
    child.raw_report = "partially written {"
    with pytest.raises(
        IsaacSimProcessError, match="did not confirm completed work and shutdown request"
    ):
        check_isaacsim_process(sys.executable)


@pytest.mark.isaacsim
def test_real_isaac_application_starts_and_closes_in_a_dedicated_process() -> None:
    interpreter = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not interpreter:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to opt in to the real Isaac GPU lifecycle check")
    result = check_isaacsim_process(interpreter, timeout_s=300)
    assert result.process_id != os.getpid()
    assert result.version == ISAAC_SIM_VERSION
    assert result.headless is True
    assert result.update_count == 3


@pytest.mark.isaacsim
def test_real_pack_command_loads_modsim_in_the_isolated_child(example_pack_dir: Path) -> None:
    interpreter = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not interpreter:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to run the real Robot Pack loading command")
    result = check_isaacsim_process(
        interpreter,
        pack_path=example_pack_dir,
        module_count=2,
        physics_steps=480,
        timestep_s=1.0 / 240.0,
        ground=True,
        height_m=1.0,
        timeout_s=300,
    )
    assert result.process_id != os.getpid()
    assert result.pack_id == "generic_cube"
    assert result.module_count == 2
    assert result.physics_step_count == 480
    assert result.simulation_time_s == pytest.approx(2.0)
    assert "loaded generic_cube through RuntimeSession" in result.output
    assert "completed 480 physics steps" in result.output
    assert "final poses:" in result.output
