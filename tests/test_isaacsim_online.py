"""Opt-in wheel/contact and genuine online SMORES planning acceptance tests."""

from __future__ import annotations

import json
import os
import subprocess
import textwrap
from pathlib import Path
from typing import Any, cast

import pytest

from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV

pytestmark = pytest.mark.isaacsim


_NATIVE_ONLINE_TEST = r"""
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
budget_s = float(sys.argv[4])
sys.argv = [sys.argv[0]]

from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

application = IsaacSimApplication()
session = None
result = {"verified": False, "mode": mode}
progress = {}
started = time.monotonic()

def fingerprint():
    return {
        path.relative_to(pack_root).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in pack_root.rglob("*") if path.is_file()
    }

def forbid_root_motion(*args, **kwargs):
    raise AssertionError("Physical online execution wrote a root pose, twist, or wrench")

def require_finite():
    for module in session.world.modules.values():
        assert all(math.isfinite(value) for value in (
            *module.pose.translation, *module.pose.rotation,
            *module.linear_velocity_m_s, *module.angular_velocity_rad_s,
        )), module
        assert all(math.isfinite(value) for joint in module.joint_states.values()
                   for value in (joint.position, joint.velocity, joint.effort))

def guard_roots(adapter):
    # Initial scene/forest staging is allowed before these guards are installed.
    # All subsequent motion must come from joint efforts and native contacts.
    for name in ("set_module_pose", "set_module_twist", "apply_module_wrench"):
        setattr(adapter, name, forbid_root_motion)

def summarize(scenario=None):
    value = {
        "time_s": session.world.time_s,
        "wall_time_s": time.monotonic() - started,
        "metrics": dataclasses.asdict(session.metrics()),
        "poses": {
            str(module_id): {
                "xyz_m": module.pose.translation,
                "wxyz": module.pose.rotation,
                "linear_m_s": module.linear_velocity_m_s,
                "joints": {name: dataclasses.asdict(state)
                           for name, state in module.joint_states.items()},
            }
            for module_id, module in session.world.modules.items()
        },
    }
    if scenario is not None:
        snapshot = scenario.planning_snapshot
        value.update({
            "status": dataclasses.asdict(scenario.status),
            "replans": snapshot.replans,
            "planning_time_s": snapshot.planning_time_s,
            "path_length_m": snapshot.path_length_m,
            "actions": [action.model_dump(mode="json", exclude={"path"})
                        for action in snapshot.actions],
            "last_decisions": [decision.model_dump(mode="json")
                               for decision in snapshot.decisions[-15:]],
            "expected_goal": snapshot.plan.goal.model_dump(mode="json"),
            "capture_criteria": [],
        })
        for execution in scenario.executions:
            pair = connector_pair(execution.action.edge)
            a = session.world.connector(pair.fixed_connector)
            b = session.world.connector(pair.moving_connector)
            acceptance = evaluate_acceptance(
                a, b, session.world.connector_type(a.id), session.world.connector_type(b.id))
            value["capture_criteria"].append({
                "action": execution.action.id,
                "connector_a": str(a.id), "connector_b": str(b.id),
                "position_a_m": a.world_pose.translation,
                "position_b_m": b.world_pose.translation,
                "axis_a": a.world_docking_axis, "axis_b": b.world_docking_axis,
                "satisfied": acceptance.satisfied,
                "criteria": [dataclasses.asdict(criterion) for criterion in acceptance.criteria],
            })
    return value

def publish_progress(scenario=None):
    global progress
    progress = summarize(scenario)
    report_path.with_suffix(".progress.json").write_text(
        json.dumps(progress, default=str, indent=2), encoding="utf-8")
    print("ONLINE_PROGRESS " + json.dumps({
        "mode": mode, "time_s": progress["time_s"],
        "wall_time_s": progress["wall_time_s"],
        "connections": len(session.world.connections),
        "status": progress.get("status"), "replans": progress.get("replans"),
    }, default=str), flush=True)

before = fingerprint()
try:
    application.start()
    from modsim_robotics import RobotPackLoader, RuntimeSession
    from modsim_robotics.connectors.acceptance import evaluate_acceptance
    from modsim_robotics.core.entities import JointCommand
    from modsim_robotics.core.ids import (
        ConnectorInstanceId, ModuleInstanceId, connection_id, joint_instance_id,
    )
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec
    from modsim_robotics.core.transforms import Transform, quat_to_rpy, wrap_angle
    from modsim_robotics.planning import AssemblyGoal, GoalEdge
    from modsim_robotics.robot_packs.schema import ControlMode
    from modsim_robotics.runtime.differential_drive import (
        PositionEffortController, VelocityEffortController,
    )
    from modsim_robotics.runtime.inspector_runner import (
        RuntimeInspectorConfig,
        _load_smores_physical_reconfiguration_config,
    )
    from modsim_robotics.runtime.online_planning import OnlineAssemblyScenario, connector_pair
    from modsim_robotics.runtime.reconfiguration import ReconfigurationPhase
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

    loaded = RobotPackLoader().load(pack_root)
    dt = 0.002
    adapter = IsaacSimBackendAdapter(
        application, gravity=(0.0, 0.0, -9.81), ground=True,
        timestep_s=dt, contact_profile="smores_ep",
    )

    def observe_wheel_traction():
        global traction_calls, traction_peak_n
        traction_calls, traction_peak_n = 0, 0.0
        native_apply = adapter._body_view.apply_forces_and_torques_at_position
        wheels = set(adapter._contact_body_indices.values())
        assert adapter._wheel_contacts is not None and len(wheels) > 0

        def measured_apply(forces, torques, positions, indices, is_global=True):
            global traction_calls, traction_peak_n
            assert is_global and torques is None
            assert all(int(index) in wheels for index in indices)
            traction_calls += 1
            traction_peak_n = max(traction_peak_n, max(
                math.sqrt(sum(float(value)**2 for value in forces[int(index)]))
                for index in indices))
            return native_apply(forces, torques, positions, indices, is_global=is_global)

        adapter._body_view.apply_forces_and_torques_at_position = measured_apply

    if mode == "contact":
        module_id = ModuleInstanceId("smoke")
        session = RuntimeSession.create(loaded, SceneSpec.of([
            ModulePlacement(module_id, "smores_ep", Transform.from_translation((0, 0, 0.05)))
        ]), adapter)
        observe_wheel_traction()
        guard_roots(adapter)
        velocity_controller = VelocityEffortController(0.1, 0.04)
        hold_controller = PositionEffortController(1.0, 0.02, 0.1)

        def control(steps, left, right):
            for index in range(steps):
                states = session.world.modules[module_id].joint_states
                commands = []
                for name, target in (("joint_left_wheel", left), ("joint_right_wheel", right)):
                    effort = velocity_controller.effort_nm(target, states[name].velocity)
                    commands.append(JointCommand(joint_instance_id(module_id, name),
                                                 ControlMode.EFFORT, effort))
                for name in ("joint_tilt", "joint_pan"):
                    state = states[name]
                    effort = hold_controller.effort_nm(
                        0.0, state.position, state.velocity, continuous=name == "joint_pan")
                    commands.append(JointCommand(joint_instance_id(module_id, name),
                                                 ControlMode.EFFORT, effort))
                session.set_joint_commands(commands)
                session.step(dt, process_connectors=False)
                if index % 50 == 0:
                    require_finite()

        control(250, 0.0, 0.0)
        settled = session.world.modules[module_id].pose
        roll, pitch, _ = quat_to_rpy(settled.rotation)
        assert abs(settled.translation[2] - 0.04) < 0.008, settled
        assert abs(roll) < 0.15 and abs(pitch) < 0.15, (roll, pitch)
        publish_progress()
        control(1000, 0.75, 0.75)
        driven = session.world.modules[module_id].pose
        forward_distance = driven.translation[0] - settled.translation[0]
        assert 0.025 < forward_distance < 0.12, forward_distance
        assert abs(driven.translation[1] - settled.translation[1]) < 0.025, driven
        wheel_states = session.world.modules[module_id].joint_states
        assert wheel_states["joint_left_wheel"].velocity > 0.3, wheel_states
        assert wheel_states["joint_right_wheel"].velocity > 0.3, wheel_states
        control(250, 0.0, 0.0)
        yaw_before = quat_to_rpy(session.world.modules[module_id].pose.rotation)[2]
        control(1000, -0.5, 0.5)
        turned = session.world.modules[module_id].pose
        yaw_change = wrap_angle(quat_to_rpy(turned.rotation)[2] - yaw_before)
        assert 0.3 < yaw_change < 2.0, yaw_change
        assert abs(turned.translation[2] - 0.04) < 0.008, turned
        require_finite()
        assert traction_calls > 100 and traction_peak_n > 0.001, (traction_calls, traction_peak_n)
        result.update({"forward_distance_m": forward_distance, "yaw_change_rad": yaw_change,
                       "settled_z_m": settled.translation[2],
                       "traction_calls": traction_calls, "traction_peak_n": traction_peak_n})
        publish_progress()
    else:
        assert mode == "pair"
        placements = [
            ModulePlacement(ModuleInstanceId("module_a"), "smores_ep",
                            Transform.from_translation((0.0, 0.0, 0.05))),
            ModulePlacement(ModuleInstanceId("module_b"), "smores_ep",
                            Transform.from_translation((-0.3, 0.0, 0.05))),
        ]
        session = RuntimeSession.create(loaded, SceneSpec.of(placements), adapter)
        config = _load_smores_physical_reconfiguration_config(
            RuntimeInspectorConfig(pack_path=pack_root, dt_s=dt))
        goal = AssemblyGoal(id="native_online_pair", nodes=("a", "b"), edges=(
            GoalEdge(a="a", face_a="bottom", b="b", face_b="pan"),
        ))
        scenario = OnlineAssemblyScenario.create(session, goal, config)
        guard_roots(adapter)
        require_finite()
        publish_progress(scenario)
        next_report_s = 10.0
        step_started = time.monotonic()
        steps = 0
        for steps in range(1, math.ceil(budget_s / dt) + 1):
            previous = session.world.time_s
            scenario.step()
            assert abs(session.world.time_s - previous - dt) < 1e-10
            if steps % 100 == 0:
                require_finite()
            if session.world.time_s >= next_report_s:
                publish_progress(scenario)
                next_report_s += 10.0
            if scenario.status.phase in (
                ReconfigurationPhase.COMPLETE, ReconfigurationPhase.FAILED,
            ):
                break
        publish_progress(scenario)
        assert scenario.status.phase is ReconfigurationPhase.COMPLETE, progress
        assert all(action.phase == "complete" for action in scenario.planning_snapshot.actions)
        assert len(scenario.planning_snapshot.actions) == 1
        plan = scenario.plan
        assignment = {item.goal_node: item.module_id for item in plan.assignments}
        expected = {
            connection_id(ConnectorInstanceId(f"{assignment[edge.a]}/{edge.face_a}"),
                          ConnectorInstanceId(f"{assignment[edge.b]}/{edge.face_b}"))
            for edge in plan.goal.edges
        }
        assert set(session.world.connections) == expected
        metrics = session.metrics()
        assert metrics.connection_count_active == len(plan.goal.edges)
        assert metrics.assembly_count == 1
        assert metrics.docking_success_count == 1
        assert metrics.undocking_success_count == 0
        assert any(decision.kind == "route" for decision in scenario.planning_snapshot.decisions)
        assert any(decision.kind == "dock" for decision in scenario.planning_snapshot.decisions)
        result["solver_steps_per_wall_second"] = steps / (time.monotonic() - step_started)
    result["final"] = progress
    assert fingerprint() == before, "Physical execution changed the source Robot Pack"
    result["verified"] = True
except BaseException:
    result["error"] = traceback.format_exc()
    result["last_progress"] = progress
    traceback.print_exc()
finally:
    try:
        if session is not None:
            session.shutdown()
    except BaseException:
        result["verified"] = False
        result["cleanup_error"] = traceback.format_exc()
    result["wall_time_s"] = time.monotonic() - started
    report_path.write_text(json.dumps(result, default=str, indent=2), encoding="utf-8")
    application.close()
"""


def _run_native(pack_root: Path, directory: Path, mode: str, budget_s: float) -> dict[str, Any]:
    interpreter = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not interpreter:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to run native Isaac online planning tests")
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
    environment["PYTHONNOUSERSITE"] = "1"
    environment["PYTHONUNBUFFERED"] = "1"
    report = directory / "online-completed.json"
    log = directory / "native-online.log"
    with log.open("w", encoding="utf-8") as output:
        child = subprocess.run(
            [
                interpreter,
                "-c",
                textwrap.dedent(_NATIVE_ONLINE_TEST),
                str(pack_root),
                str(report),
                mode,
                str(budget_s),
            ],
            cwd=directory,
            env=environment,
            stdout=output,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            timeout=300,
            check=False,
        )
    diagnostics = log.read_text(encoding="utf-8", errors="replace")[-12_000:]
    assert child.returncode == 0, diagnostics
    assert report.is_file(), diagnostics
    result = cast("dict[str, Any]", json.loads(report.read_text(encoding="utf-8")))
    assert result.get("verified") is True, json.dumps(result, indent=2) + "\n" + diagnostics
    return result


def test_native_smores_contact_profile_settles_drives_and_turns(
    smores_pack_dir: Path, tmp_path: Path
) -> None:
    result = _run_native(smores_pack_dir, tmp_path, "contact", 6.0)
    assert result["forward_distance_m"] > 0.025
    assert result["yaw_change_rad"] > 0.3


def test_native_two_module_online_plan_docks_using_wheel_feedback_only(
    smores_pack_dir: Path, tmp_path: Path
) -> None:
    _run_native(smores_pack_dir, tmp_path, "pair", 60.0)
