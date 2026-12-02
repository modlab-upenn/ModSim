"""Opt-in isolated PhysX acceptance checks for FreeSN mechanics and shared demos.

Run serially with MODSIM_ISAACSIM_PYTHON set. Each case starts one fresh Kit
application; neither test collection nor an unconfigured run imports the SDK.
"""

from __future__ import annotations

import json
import os
import shutil
from pathlib import Path
from typing import Any

import pytest

from isaacsim_fixtures import native_interpreter, run_native_report
from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.freesn import FREESN_DEMOS

pytestmark = pytest.mark.isaacsim

_PACK = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"

_NATIVE_FREESN_TEST = r"""
import dataclasses
import hashlib
import json
import math
import sys
import time
import traceback
from pathlib import Path

pack_root, report_path = map(Path, sys.argv[1:3])
mode = sys.argv[3]
sys.argv = [sys.argv[0]]

from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

application = IsaacSimApplication()
runner = session = None
result = {"verified": False, "mode": mode}
started = time.monotonic()

def fingerprint():
    return {
        p.relative_to(pack_root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in pack_root.rglob("*") if p.is_file()
    }

def require_finite():
    snapshot = session.adapter.snapshot()
    for links in snapshot.link_states.values():
        for body in links.values():
            assert all(math.isfinite(v) for v in (
                *body.pose.translation, *body.pose.rotation,
                *body.linear_velocity_m_s, *body.angular_velocity_rad_s,
            )), body
    for joints in snapshot.joint_states.values():
        for joint in joints.values():
            assert all(math.isfinite(v) for v in (
                joint.position, joint.velocity, joint.effort,
            )), joint

def forbid_root_motion(*args, **kwargs):
    raise AssertionError("FreeSN runtime substituted root pose, twist, or wrench control")

def guard_roots(adapter):
    # The approach scenario has already applied its single initial coasting twist.
    # A new nominal dock may perform one accepted snap transaction, as on MuJoCo;
    # it must not become per-tick scripted locomotion.
    snap = adapter._snap_connection
    create = adapter.create_physical_connection
    restore = adapter._restore_modules
    snapping = False
    creating = False
    restoring = False
    def guarded_create(*args, **kwargs):
        nonlocal creating
        creating = True
        try:
            return create(*args, **kwargs)
        finally:
            creating = False
    def guarded_snap(*args, **kwargs):
        nonlocal snapping
        snapping = True
        try:
            return snap(*args, **kwargs)
        finally:
            snapping = False
    def guarded_restore(*args, **kwargs):
        nonlocal restoring
        assert creating, 'Root restoration is allowed only inside a failed dock transaction'
        restoring = True
        try:
            return restore(*args, **kwargs)
        finally:
            restoring = False
    adapter.create_physical_connection = guarded_create
    adapter._snap_connection = guarded_snap
    adapter._restore_modules = guarded_restore
    for name in ("set_module_pose", "set_module_twist", "apply_module_wrench"):
        original = getattr(adapter, name)
        def guarded(*args, _original=original, **kwargs):
            if snapping or restoring:
                return _original(*args, **kwargs)
            return forbid_root_motion(*args, **kwargs)
        setattr(adapter, name, guarded)

def progress():
    value = {
        "time_s": session.world.time_s,
        "connections": [str(c) for c in session.world.connections],
        "metrics": dataclasses.asdict(session.metrics()),
    }
    if runner is not None:
        value["status"] = dataclasses.asdict(runner.scenario.status)
        value["measurements"] = dict(runner.scenario.measurements)
    report_path.with_suffix(".progress.json").write_text(
        json.dumps(value, default=str, indent=2), encoding="utf-8")
    print("FREESN_PROGRESS " + json.dumps(value, default=str), flush=True)
    result["last_progress"] = value

def capture_event_trace():
    if session is None:
        return
    events = tuple(session.world.event_log)
    result['events'] = [dict(type=type(event).__name__, **dataclasses.asdict(event))
                        for event in events]
    result['dock_count'] = sum(type(event).__name__ == 'DockCommitted' for event in events)
    result['release_count'] = sum(type(event).__name__ == 'ConnectorOverloaded' for event in events)
    if runner is not None:
        result['measurements'] = dict(runner.scenario.measurements)

before = fingerprint()
try:
    application.start()
    from modsim_robotics import RobotPackLoader, RuntimeSession
    from modsim_robotics.core.entities import JointCommand
    from modsim_robotics.core.events import (
        AssemblyMerged, AssemblySplit, ConnectorOverloaded, DockCommitted, UndockCommitted,
    )
    from modsim_robotics.core.ids import JointInstanceId, ModuleInstanceId
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
    from modsim_robotics.core.transforms import Transform, vec_norm, vec_sub
    from modsim_robotics.model_views import SphericalAttachmentView
    from modsim_robotics.robot_packs.schema import ControlMode, SurfaceRealization
    from modsim_robotics.runtime.demos import RuntimeDemo
    from modsim_robotics.runtime.freesn import FreeSNScenario, freesn_demo_duration_s
    from modsim_robotics.runtime.inspector_runner import (
        RuntimeInspectorConfig, RuntimeInspectorRunner,
    )
    from modsim_robotics.runtime.reconfiguration import ReconfigurationPhase
    from modsim_robotics.runtime.session import JointCommandError
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

    adapter = IsaacSimBackendAdapter(
        application, gravity=(0.0, 0.0, 0.0), ground=False, timestep_s=0.001,
        contact_profile="freesn",
    )
    dt = 0.001
    if mode == "mechanics":
        loaded = RobotPackLoader().load(pack_root)
        module = ModuleInstanceId("strut")
        scene = SceneSpec.of([
            ModulePlacement(module, "freesn_strut", Transform.identity(), fixed=True),
        ]).with_world(WorldSettings(timestep_s=dt))
        session = RuntimeSession.create(loaded, scene, adapter)
        guard_roots(adapter)
        assert len(session.handles.joints) == 6
        expected_joints = {joint.id for joint in
                           loaded.pack.hardware_catalog.module_types["freesn_strut"].joints}
        assert set(session.world.module(module).joint_states) == expected_joints
        assert adapter.physics_timestep_s == dt
        root_start = session.world.module(module).pose
        lower = JointInstanceId("strut/dof_lift_lower")
        upper = JointInstanceId("strut/dof_lift_upper")
        wheel = JointInstanceId("strut/dof_wheel_upper_left")

        def advance(seconds):
            for index in range(round(seconds / dt)):
                session.step(dt, process_connectors=False)
                if index % 100 == 0:
                    require_finite()
                    clock = session.world.time_s
                    application.update()
                    assert session.adapter.snapshot().time_s == clock

        advance(0.5)
        assert abs(session.world.joint_state(lower).position) < 2e-5
        assert abs(session.world.joint_state(upper).position) < 2e-5
        session.set_joint_commands((
            JointCommand(lower, ControlMode.EFFORT, -87.0),
            JointCommand(upper, ControlMode.EFFORT, 87.0),
            JointCommand(wheel, ControlMode.EFFORT, 2.0944e-4),
        ))
        advance(0.2)
        starts = {joint: session.world.joint_state(joint).position for joint in (lower, upper)}
        link_start = session.world.link_pose(module, "magnet_array_lower")
        advance(1.0)
        # Rates are authored, engine-independent worm-gear dynamics. Five percent
        # permits different native integration/contact solvers, not a stalled lift.
        for joint, sign in ((lower, -1.0), (upper, 1.0)):
            measured = session.world.joint_state(joint)
            assert math.isclose(measured.velocity, sign * 0.00087, rel_tol=0.05), measured
            assert math.isclose(measured.position - starts[joint], sign * 0.00087,
                                rel_tol=0.05), measured
            assert abs(measured.effort - sign * 87.0) < 1e-3, measured
        link_end = session.world.link_pose(module, "magnet_array_lower")
        assert math.isclose(vec_norm(vec_sub(link_end.translation, link_start.translation)),
                            0.00087, rel_tol=0.05)
        measured_wheel = session.world.joint_state(wheel)
        assert math.isclose(measured_wheel.velocity, 2.0944, rel_tol=0.05), measured_wheel
        assert abs(measured_wheel.effort - 2.0944e-4) < 1e-8, measured_wheel
        before_bad_batch = session.world.joint_state(wheel).effort
        try:
            session.set_joint_commands((
                JointCommand(wheel, ControlMode.EFFORT, -2.0944e-4),
                JointCommand(lower, ControlMode.EFFORT, 87.01),
            ))
        except JointCommandError:
            pass
        else:
            raise AssertionError("An out-of-bounds linear force was accepted")
        advance(0.001)
        assert abs(session.world.joint_state(wheel).effort - before_bad_batch) < 1e-8
        session.clear_joint_commands((lower, upper))
        advance(0.2)
        resting = session.world.joint_state(lower).position
        advance(0.5)
        assert abs(session.world.joint_state(lower).position - resting) < 2.5e-5
        assert session.world.joint_state(lower).effort == 0.0
        assert abs(session.world.joint_state(wheel).effort - 2.0944e-4) < 1e-8
        session.set_joint_commands((JointCommand(lower, ControlMode.EFFORT, 87.0),))
        advance(0.2)
        reverse_start = session.world.joint_state(lower).position
        advance(1.0)
        reverse = session.world.joint_state(lower)
        assert math.isclose(reverse.position - reverse_start, 0.00087, rel_tol=0.05), reverse
        session.clear_joint_commands()
        advance(0.01)
        assert all(state.effort == 0.0
                   for state in session.world.module(module).joint_states.values())
        assert vec_norm(vec_sub(root_start.translation,
                                session.world.module(module).pose.translation)) < 1e-6
        result["mechanics"] = {
            "lift_velocity_m_s": reverse.velocity,
            "lift_travel_m": reverse.position - reverse_start,
            "wheel_velocity_rad_s": measured_wheel.velocity,
            "joint_count": len(session.handles.joints),
        }
        progress()
    else:
        demo = RuntimeDemo(mode)
        config = RuntimeInspectorConfig(
            pack_path=pack_root, demo=demo, backend="isaacsim", dt_s=dt,
            duration_s=freesn_demo_duration_s(demo), view_id="freesn_attachments",
        )
        runner = RuntimeInspectorRunner.create(config, backend_adapter=adapter)
        session = runner.session
        assert isinstance(runner.scenario, FreeSNScenario)
        guard_roots(adapter)
        initial = runner.frame()
        assert isinstance(initial.view, SphericalAttachmentView)
        assert len(initial.view.vertices_local) == 42 and len(initial.view.faces) == 80
        progress()
        next_progress = 5.0
        for index in range(runner.step_count):
            previous = session.world.time_s
            runner.step()
            assert abs(session.world.time_s - previous - dt) < 1e-10
            if index % 100 == 0:
                require_finite()
                application.update()
                assert adapter.snapshot().time_s == session.world.time_s
            if session.world.time_s >= next_progress:
                progress()
                next_progress += 5.0
            if runner.execution_finished:
                break
        progress()
        capture_event_trace()
        assert runner.scenario.status.phase is ReconfigurationPhase.COMPLETE, result
        events = tuple(session.world.event_log)
        docks = [event for event in events if isinstance(event, DockCommitted)]
        releases = [event for event in events if isinstance(event, ConnectorOverloaded)]
        measured = runner.scenario.measurements
        connections = session.world.connections
        assert all(event.realization is SurfaceRealization.DRIVEN_FIXED for event in docks)
        assert all(event.quantity == "magnet_height" and event.released for event in releases)
        # The physical release contract remains 3 mm on every engine. At a 1 ms
        # step the nominal overshoot is under 1 um; 5 um allows float32 readback.
        assert all(event.limit_n == 0.003 and
                   0.003 < event.measured_force_n < 0.003005 for event in releases)
        if demo is RuntimeDemo.FREESN_NODE:
            assert len(docks) == len(releases) == 2 and not connections
            # Analytic differential-drive distances, not a MuJoCo trajectory hash.
            assert math.isclose(measured["driver_travel_m"], 0.0228518, rel_tol=0.05)
            assert math.isclose(measured["spinner_spin_rad"], math.radians(50), rel_tol=0.05)
            assert measured["spinner_travel_m"] < 0.0001
            for event in releases:
                assert abs(event.time_s - measured["lift_started_s"] - 0.003 / 0.00087) < 0.35
        elif demo is RuntimeDemo.FREESN_TRIANGLE:
            assert len(docks) == len(connections) == 6 and not releases
            expected = 0.01 * (2 * math.pi * 20 / 60) / math.sqrt(0.06**2 - 0.024**2) * 1.5
            for node in (1, 2):
                assert math.isclose(measured[f"node_{node}_turn_rad"], expected, rel_tol=0.05)
            assert abs(measured["node_1_edge_m"] - 2 * 0.0934908597) < 0.001
        elif demo is RuntimeDemo.FREESN_CLOSE:
            assert len(docks) == 2 and len(connections) == len(releases) == 1
            assert docks[-1].nominal_alignment_withheld
            assert "node_b/shell" in str(releases[0].connection_id)
            assert all("node_a/shell" in str(connection) for connection in connections)
        elif demo is RuntimeDemo.FREESN_RECONFIGURE:
            assert len(docks) == 9 and len(connections) == 6 and len(releases) == 3
            assert measured["migrations_completed"] == 3
            sequence = tuple(type(event).__name__ for event in events if isinstance(
                event, (UndockCommitted, AssemblySplit, DockCommitted, AssemblyMerged)))
            assert sequence[-12:] == (
                "UndockCommitted", "AssemblySplit", "DockCommitted", "AssemblyMerged",
            ) * 3
        elif demo is RuntimeDemo.FREESN_APPROACH_FLYBY:
            assert not docks and not connections
            assert measured["velocity_refusals"] > 0
        else:
            assert len(docks) == len(connections) == 1 and not releases
            assert 0.0 < measured["latch_speed_m_s"] < 0.05
            if demo is RuntimeDemo.FREESN_APPROACH_SLOW:
                assert abs(measured["latch_speed_m_s"] - 0.01) < 0.001
            else:
                assert measured["velocity_refusals"] > 0
        final = runner.frame()
        assert isinstance(final.view, SphericalAttachmentView)
        assert final.scenario.phase is ReconfigurationPhase.COMPLETE
        frozen_time = session.world.time_s
        assert runner.step() == () and session.world.time_s == frozen_time
        result["measurements"] = dict(measured)
        result["dock_count"] = len(docks)
        result["release_count"] = len(releases)
    require_finite()
    assert fingerprint() == before, "Native execution changed the selected Robot Pack"
    result["verified"] = True
except BaseException:
    result["error"] = traceback.format_exc()
    traceback.print_exc()
finally:
    capture_event_trace()
    try:
        if runner is not None:
            runner.shutdown()
        elif session is not None:
            session.shutdown()
    except BaseException:
        result["verified"] = False
        result["cleanup_error"] = traceback.format_exc()
    result["wall_time_s"] = time.monotonic() - started
    report_path.write_text(json.dumps(result, default=str, indent=2), encoding="utf-8")
    application.close()
"""


def _run_native(directory: Path, mode: str) -> dict[str, Any]:
    native_interpreter()
    if os.environ.get("PYTEST_XDIST_WORKER"):
        pytest.fail("Native Isaac FreeSN tests must run serially without pytest-xdist")
    selected_pack = directory / "selected-freesn-pack"
    shutil.copytree(_PACK, selected_pack)
    result = run_native_report(
        _NATIVE_FREESN_TEST,
        directory,
        selected_pack,
        mode,
        report_name="freesn-completed.json",
        log_name="native-freesn.log",
        timeout=600,
    )
    assert result.get("verified") is True, json.dumps(result, indent=2)
    return result


def test_native_freesn_prismatic_forces_wheel_efforts_and_passive_hold(tmp_path: Path) -> None:
    result = _run_native(tmp_path, "mechanics")
    assert result["mechanics"]["joint_count"] == 6


@pytest.mark.parametrize("demo", sorted(FREESN_DEMOS), ids=lambda demo: demo.value)
def test_every_native_freesn_demo_finishes_with_shared_scenario_semantics(
    demo: RuntimeDemo, tmp_path: Path
) -> None:
    _run_native(tmp_path, demo.value)
