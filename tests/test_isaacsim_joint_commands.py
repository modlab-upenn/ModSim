"""Check bounded Isaac effort batches and opt-in native torque execution."""

from __future__ import annotations

import json
import os
import subprocess
import textwrap
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from modsim_robotics.backends.base import BackendError, SupportsJointCommands
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.ids import JointInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.robot_packs.schema import ControlMode
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV


class _Articulation:
    max_dofs = 2

    def __init__(self) -> None:
        self.efforts = np.zeros((1, 2), dtype=np.float32)
        self.calls: list[tuple[tuple[float, ...], tuple[int, ...]]] = []

    def set_dof_actuation_forces(self, values: Any, indices: Any) -> None:
        self.efforts = values.copy()
        self.calls.append((tuple(float(v) for v in values[0]), tuple(int(i) for i in indices)))

    def get_dof_actuation_forces(self) -> Any:
        return self.efforts

    def get_dof_positions(self) -> Any:
        return np.array([[0.1, -0.2]], dtype=np.float32)

    def get_dof_velocities(self) -> Any:
        return np.array([[0.25, -0.5]], dtype=np.float32)


class _Bodies:
    def wake_up(self, indices: Any) -> None:
        del indices

    def get_transforms(self) -> Any:
        return np.empty((0, 7), dtype=np.float32)

    def get_velocities(self) -> Any:
        return np.empty((0, 6), dtype=np.float32)

    def get_coms(self) -> Any:
        return np.empty((0, 7), dtype=np.float32)


@dataclass
class _Simulation:
    view: _Articulation
    steps: int = 0
    fetches: int = 0

    def simulate(self, dt: float, time_s: float) -> None:
        del dt, time_s
        # Every step must receive a newly applied native force array.
        assert len(self.view.calls) == self.steps + 1
        self.steps += 1

    def fetch_results(self) -> None:
        self.fetches += 1


@pytest.fixture
def effort_backend(
    monkeypatch: pytest.MonkeyPatch,
) -> tuple[IsaacSimBackendAdapter, _Articulation, _Simulation]:
    application = IsaacSimApplication()
    monkeypatch.setattr(application, "require_running", lambda: None)
    adapter = IsaacSimBackendAdapter(application)
    module = ModuleInstanceId("robot")
    view = _Articulation()
    simulation = _Simulation(view)
    monkeypatch.setattr(adapter, "_loaded", True)
    monkeypatch.setattr(adapter, "_simulation", simulation)
    monkeypatch.setattr(adapter, "_simulation_view", SimpleNamespace(is_valid=True))
    monkeypatch.setattr(adapter, "_body_view", _Bodies())
    monkeypatch.setattr(adapter, "_module_roots", {module: "base_link"})
    monkeypatch.setattr(adapter, "_body_indices", {(module, "base_link"): 0})
    monkeypatch.setattr(adapter, "_articulations", {module: view})
    monkeypatch.setattr(adapter, "_joint_indices", {module: {"left": 0, "pan": 1}})
    limits = {(module, "left"): 0.04, (module, "pan"): 0.1}
    monkeypatch.setattr(adapter, "_joint_effort_limits", limits)
    monkeypatch.setattr(adapter, "_joint_efforts", dict.fromkeys(limits, 0.0))
    return adapter, view, simulation


def _command(joint: str, value: float, mode: ControlMode = ControlMode.EFFORT) -> JointCommand:
    return JointCommand(JointInstanceId(joint), mode, value)


def test_commands_are_persistent_native_torques_with_measured_effort_readback(
    effort_backend: tuple[IsaacSimBackendAdapter, _Articulation, _Simulation],
) -> None:
    adapter, view, simulation = effort_backend
    assert isinstance(adapter, SupportsJointCommands)
    assert adapter.capabilities().supported_joint_control_modes == {ControlMode.EFFORT}
    adapter.set_joint_commands((_command("robot/left", 0.03), _command("robot/pan", -0.07)))
    assert view.calls == []
    adapter.step(2.0 / 240.0)
    assert simulation.steps == simulation.fetches == 2
    assert len(view.calls) == 2
    for efforts, indices in view.calls:
        assert efforts == pytest.approx((0.03, -0.07))
        assert indices == (0,)
    state = adapter.snapshot().joint_states[ModuleInstanceId("robot")]
    assert state["left"].effort == pytest.approx(0.03)
    assert state["pan"].effort == pytest.approx(-0.07)
    # Readback comes from the native API, not the queued Python command cache.
    view.efforts[0, 0] = 0.012
    assert adapter.snapshot().joint_states[ModuleInstanceId("robot")][
        "left"
    ].effort == pytest.approx(0.012)


@pytest.mark.parametrize(
    "invalid",
    [
        _command("robot/left", 0.041),
        _command("robot/left", -0.041),
        _command("robot/left", float("nan")),
        _command("robot/left", float("inf")),
        _command("robot/left", True),
        _command("robot/unknown", 0.01),
        _command("unknown/left", 0.01),
        _command("malformed", 0.01),
        _command("robot/pan", 0.01, ControlMode.VELOCITY),
        _command("robot/pan", 0.01, ControlMode.POSITION),
    ],
)
def test_a_bad_later_target_cannot_partially_change_a_command_batch(
    effort_backend: tuple[IsaacSimBackendAdapter, _Articulation, _Simulation],
    invalid: JointCommand,
) -> None:
    adapter, view, _ = effort_backend
    adapter.set_joint_commands((_command("robot/left", 0.01), _command("robot/pan", 0.02)))
    before = dict(adapter._joint_efforts)  # pyright: ignore[reportPrivateUsage]
    with pytest.raises(BackendError):
        adapter.set_joint_commands((_command("robot/pan", 0.03), invalid))
    assert adapter._joint_efforts == before  # pyright: ignore[reportPrivateUsage]
    assert view.calls == []


def test_duplicate_set_and_clear_batches_are_atomic(
    effort_backend: tuple[IsaacSimBackendAdapter, _Articulation, _Simulation],
) -> None:
    adapter, _, _ = effort_backend
    commands = (_command("robot/left", 0.01), _command("robot/pan", 0.02))
    adapter.set_joint_commands(commands)
    before = dict(adapter._joint_efforts)  # pyright: ignore[reportPrivateUsage]
    with pytest.raises(BackendError, match="Duplicate"):
        adapter.set_joint_commands((_command("robot/left", 0.03), _command("robot/left", 0.02)))
    with pytest.raises(BackendError, match="Duplicate"):
        adapter.clear_joint_commands((JointInstanceId("robot/left"),) * 2)
    with pytest.raises(BackendError, match="no declared effort actuator"):
        adapter.clear_joint_commands(
            (JointInstanceId("robot/left"), JointInstanceId("robot/unknown"))
        )
    assert adapter._joint_efforts == before  # pyright: ignore[reportPrivateUsage]


def test_selected_and_global_clear_preserve_joint_pose_and_velocity(
    effort_backend: tuple[IsaacSimBackendAdapter, _Articulation, _Simulation],
) -> None:
    adapter, view, _ = effort_backend
    adapter.set_joint_commands((_command("robot/left", 0.04), _command("robot/pan", -0.1)))
    initial = adapter.snapshot().joint_states
    adapter.clear_joint_commands((JointInstanceId("robot/left"),))
    adapter.step(1.0 / 240.0)
    state = adapter.snapshot().joint_states
    module = ModuleInstanceId("robot")
    assert state[module]["left"].effort == 0.0
    assert state[module]["pan"].effort == pytest.approx(-0.1)
    for name, previous in initial[module].items():
        assert state[module][name].position == previous.position
        assert state[module][name].velocity == previous.velocity
    adapter.clear_joint_commands(())
    adapter.set_joint_commands(())
    adapter.step(1.0 / 240.0)
    assert tuple(view.efforts[0]) == pytest.approx((0.0, -0.1))
    adapter.clear_joint_commands()
    adapter.step(1.0 / 240.0)
    assert tuple(view.efforts[0]) == (0.0, 0.0)


@pytest.mark.parametrize("maximum", [None, 0.0, -0.1, float("nan"), float("inf"), True])
def test_effort_declarations_need_a_finite_positive_semantic_torque_limit(
    monkeypatch: pytest.MonkeyPatch,
    smores_loaded_pack: Any,
    maximum: float | None,
) -> None:

    application = IsaacSimApplication()
    monkeypatch.setattr(application, "require_running", lambda: None)
    adapter = IsaacSimBackendAdapter(application)
    pack = smores_loaded_pack.pack
    module = pack.hardware_catalog.module_types["smores_ep"]
    joints = list(module.joints)
    joints[0] = joints[0].model_copy(
        update={"limits": joints[0].limits.model_copy(update={"max_effort_nm": maximum})}
    )
    changed = module.model_copy(update={"joints": tuple(joints)})
    catalog = pack.hardware_catalog.model_copy(update={"module_types": {changed.id: changed}})
    invalid = pack.model_copy(update={"hardware_catalog": catalog})
    with pytest.raises(BackendError, match="max_effort_nm"):
        adapter.load(
            invalid, SceneSpec.grid("smores_ep", 1, spacing_m=0.3), root=smores_loaded_pack.root
        )


_NATIVE_EFFORT_TEST = r"""
import hashlib
import json
import math
import sys
import traceback
from pathlib import Path

pack_root, report_path = map(Path, sys.argv[1:])
sys.argv = [sys.argv[0]]
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
application = IsaacSimApplication()
session = None

def fingerprint():
    return {p.relative_to(pack_root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in pack_root.rglob('*') if p.is_file()}

before = fingerprint()
try:
    application.start()
    from modsim_robotics import RobotPackLoader, RuntimeSession, SceneSpec
    from modsim_robotics.core.entities import JointCommand
    from modsim_robotics.core.ids import JointInstanceId, ModuleInstanceId
    from modsim_robotics.robot_packs.schema import ControlMode
    from modsim_robotics.runtime.session import JointCommandError
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

    loaded = RobotPackLoader().load(pack_root)
    adapter = IsaacSimBackendAdapter(application, gravity=(0,0,0), timestep_s=0.001)
    scene = SceneSpec.grid('smores_ep', 1, spacing_m=0.3, origin=(0,0,1))
    session = RuntimeSession.create(loaded, scene, adapter)
    module = scene.instance_ids[0]
    assert len(session.handles.joints) == 4
    assert len(adapter._joint_indices[module]) == 4
    assert adapter.snapshot().time_s == 0
    assert adapter.capabilities().supported_joint_control_modes == {ControlMode.EFFORT}
    left = JointInstanceId(f'{module}/joint_left_wheel')
    pan = JointInstanceId(f'{module}/joint_pan')
    session.set_joint_commands((
        JointCommand(left, ControlMode.EFFORT, 0.02),
        JointCommand(pan, ControlMode.EFFORT, 0.01),
    ))
    session.step(0.02, process_connectors=False)
    driven = adapter.snapshot().joint_states[module]
    assert driven['joint_left_wheel'].position > 1e-5, driven
    assert driven['joint_left_wheel'].velocity > 1e-4, driven
    assert abs(driven['joint_left_wheel'].effort - 0.02) < 1e-7, driven
    assert abs(driven['joint_pan'].effort - 0.01) < 1e-7, driven
    assert not adapter.snapshot().constraint_forces_n
    try:
        session.set_joint_commands((JointCommand(pan, ControlMode.EFFORT, 0.2),))
    except JointCommandError:
        pass
    else:
        raise AssertionError('Out-of-bounds torque was accepted')
    session.clear_joint_commands((left,))
    session.step(0.005, process_connectors=False)
    selected_clear = adapter.snapshot().joint_states[module]
    assert selected_clear['joint_left_wheel'].effort == 0
    assert abs(selected_clear['joint_pan'].effort - 0.01) < 1e-7
    assert selected_clear['joint_left_wheel'].position != 0
    assert abs(selected_clear['joint_left_wheel'].velocity) > 1e-4
    session.clear_joint_commands()
    session.step(0.005, process_connectors=False)
    cleared = adapter.snapshot().joint_states[module]
    assert all(joint.effort == 0 for joint in cleared.values())
    assert all(math.isfinite(joint.position) and math.isfinite(joint.velocity)
               for joint in cleared.values())
    assert adapter.snapshot().time_s == 0.03
    assert fingerprint() == before
    session.shutdown()
    session = None
    report_path.write_text(json.dumps({
        'verified': True,
        'left_position_rad': driven['joint_left_wheel'].position,
        'left_velocity_rad_s': driven['joint_left_wheel'].velocity,
        'left_effort_nm': driven['joint_left_wheel'].effort,
    }), encoding='utf-8')
except BaseException:
    traceback.print_exc()
finally:
    if session is not None:
        session.shutdown()
    application.close()
"""


@pytest.mark.isaacsim
def test_real_smores_effort_commands_drive_joints_and_clear_without_resetting_state(
    smores_pack_dir: Path,
    tmp_path: Path,
) -> None:
    interpreter = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not interpreter:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to run native effort commands")
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
    environment["PYTHONNOUSERSITE"] = "1"
    environment["PYTHONUNBUFFERED"] = "1"
    report = tmp_path / "completed.json"
    native_log = tmp_path / "native.log"
    with native_log.open("w", encoding="utf-8") as output:
        child = subprocess.run(
            [
                interpreter,
                "-c",
                textwrap.dedent(_NATIVE_EFFORT_TEST),
                str(smores_pack_dir),
                str(report),
            ],
            cwd=tmp_path,
            env=environment,
            stdout=output,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            timeout=300,
            check=False,
        )
    diagnostics = native_log.read_text(encoding="utf-8", errors="replace")[-8000:]
    assert child.returncode == 0, diagnostics
    assert report.is_file(), diagnostics
    result = json.loads(report.read_text(encoding="utf-8"))
    assert result["verified"] is True
    assert result["left_position_rad"] > 1e-5
    assert result["left_velocity_rad_s"] > 1e-4
    assert result["left_effort_nm"] == pytest.approx(0.02)
