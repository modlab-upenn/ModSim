"""Calibrate native Isaac joint feedback and preserve interval-wrench references."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from isaacsim_fixtures import native_interpreter, run_native_report, stub_adapter
from modsim_robotics.backends.base import BackendError, ConnectionRequest
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    ConstraintHandle,
    ModuleInstanceId,
)
from modsim_robotics.core.snapshot import BackendStateSnapshot
from modsim_robotics.core.transforms import Transform, Vec3, vec_add, vec_cross, vec_sub
from modsim_robotics.robot_packs.schema import PhysicalConnectionSpec, PhysicalConstraintType
from modsim_robotics_backend_isaacsim import _native_bridge
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter, isaacsim_capabilities
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication


def _request() -> ConnectionRequest:
    return ConnectionRequest(
        ConnectionId("probe"),
        ModuleInstanceId("a"),
        "root",
        ConnectorInstanceId("a/p"),
        Transform.from_rpy((0.05, -0.02, 0.01), (0.2, 0.3, -0.4)),
        ModuleInstanceId("b"),
        "root",
        ConnectorInstanceId("b/s"),
        Transform.from_rpy((-0.02, 0.03, -0.04), (-0.3, 0.4, 0.1)),
        Transform.from_rpy((0.005, -0.004, 0.003), (0.1, -0.2, 0.3)),
        PhysicalConnectionSpec(constraint=PhysicalConstraintType.FIXED),
    )


def _native_row(pose: Transform) -> tuple[float, ...]:
    w, x, y, z = pose.rotation
    return *pose.translation, x, y, z, w


def _body_b_anchor(
    snapshot: BackendStateSnapshot, request: ConnectionRequest, *, root_anchored: bool = False
) -> Vec3:
    frame = request.connector_b_local.compose(request.relative_transform.inverse())
    if root_anchored:
        frame = frame.compose(request.connector_a_local.inverse())
    return snapshot.link_states[request.module_b][request.link_b].pose.apply_point(
        frame.translation
    )


@pytest.mark.parametrize("available", [False, True])
def test_native_feedback_capabilities_respect_the_selected_contact_solver(
    monkeypatch: pytest.MonkeyPatch, available: bool
) -> None:
    monkeypatch.setattr(_native_bridge, "bridge_available", lambda: available)
    application = IsaacSimApplication()
    for profile in (None, "freesn", "smores_ep"):
        adapter = IsaacSimBackendAdapter(application, contact_profile=profile)
        expected = available and profile != "smores_ep"
        assert adapter.capabilities().supports_constraint_forces is expected
        assert adapter.capabilities().supports_constraint_torques is expected
        if profile is None:
            assert adapter.capabilities() == isaacsim_capabilities()


@pytest.fixture
def sampled_adapter(monkeypatch: pytest.MonkeyPatch) -> IsaacSimBackendAdapter:
    adapter = stub_adapter(monkeypatch)
    adapter._loaded = True
    adapter._time_s = 0.25
    adapter._simulation_view = SimpleNamespace(is_valid=True)
    adapter._bodies = {
        (ModuleInstanceId(owner), "root"): SimpleNamespace(IsValid=lambda: True)
        for owner in ("a", "b")
    }
    adapter._body_indices = {
        (ModuleInstanceId("a"), "root"): 0,
        (ModuleInstanceId("b"), "root"): 1,
    }
    pose_a = Transform.from_rpy((0.3, -0.4, 0.2), (0.5, -0.2, 0.7))
    pose_b = Transform.from_rpy((0.36, -0.43, 0.22), (-0.2, 0.4, -0.3))
    adapter._body_view = SimpleNamespace(
        get_transforms=lambda: np.array([_native_row(pose_a), _native_row(pose_b)]),
        get_velocities=lambda: np.zeros((2, 6)),
        get_coms=lambda: np.array(
            [[0.02, -0.03, 0.01, 0, 0, 0, 1], [-0.01, 0.02, -0.03, 0, 0, 0, 1]]
        ),
    )
    handle = ConstraintHandle("fixed:probe")
    adapter._constraints = {handle: "/World/ModSim/Connections/probe"}
    adapter._native_joint_ids = {"/World/ModSim/Connections/probe": 8}
    adapter._connection_requests = {handle: _request()}

    def read_wrench(_object_id: int) -> tuple[Vec3, Vec3]:
        return (1.0, -2.0, 0.5), (0.1, 0.2, -0.3)

    adapter._joint_feedback = SimpleNamespace(read_wrench=read_wrench)
    return adapter


def test_interval_wrench_keeps_world_axes_and_shifts_only_its_reference_point(
    sampled_adapter: IsaacSimBackendAdapter,
) -> None:
    adapter = sampled_adapter
    handle = ConstraintHandle("fixed:probe")
    adapter._sample_constraint_wrenches()
    original_sample = adapter._constraint_samples[handle]
    first = adapter.snapshot()
    request = adapter._connection_requests[handle]
    body_b_origin = _body_b_anchor(first, request)
    connector_a_origin = first.link_states[request.module_a][request.link_a].pose.apply_point(
        request.connector_a_local.translation
    )
    original_moment = vec_add(
        (0.1, 0.2, -0.3), vec_cross(vec_sub(body_b_origin, connector_a_origin), (1, -2, 0.5))
    )
    assert original_sample[2] == pytest.approx(body_b_origin, abs=1e-12)
    assert first.constraint_wrenches[handle].force_n == (1, -2, 0.5)
    assert first.constraint_wrenches[handle].torque_nm == pytest.approx(original_moment, abs=1e-12)

    moved = Transform.from_rpy((-0.02, 0.04, 0.07), (-0.4, 0.1, 0.3))
    adapter._connection_requests[handle] = replace(request, connector_a_local=moved)
    second = adapter.snapshot()
    world_pose = second.link_states[request.module_a][request.link_a].pose
    new_origin = world_pose.apply_point(moved.translation)
    expected = vec_add(
        (0.1, 0.2, -0.3), vec_cross(vec_sub(body_b_origin, new_origin), (1, -2, 0.5))
    )
    assert second.time_s == first.time_s == 0.25
    assert second.constraint_wrenches[handle].force_n == first.constraint_wrenches[handle].force_n
    assert second.constraint_wrenches[handle].torque_nm == pytest.approx(expected, abs=1e-12)
    assert adapter._constraint_samples[handle] == original_sample
    assert first.constraint_wrenches[handle].torque_nm == pytest.approx(original_moment, abs=1e-12)
    # A repeated snapshot must not accumulate the same lever-arm adjustment.
    assert adapter.snapshot().constraint_wrenches == second.constraint_wrenches


def test_next_completed_interval_replaces_the_previous_wrench_reference(
    sampled_adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> None:
    adapter = sampled_adapter
    handle = ConstraintHandle("fixed:probe")
    adapter._sample_constraint_wrenches()
    adapter._connection_requests[handle] = replace(
        adapter._connection_requests[handle],
        connector_a_local=Transform.from_translation((0.1, 0.2, 0.3)),
    )

    def read_wrench(_object_id: int) -> tuple[Vec3, Vec3]:
        return (-0.4, 0.8, 1.2), (-0.2, 0.1, 0.05)

    monkeypatch.setattr(adapter, "_joint_feedback", SimpleNamespace(read_wrench=read_wrench))
    adapter._time_s += 0.001
    adapter._sample_constraint_wrenches()
    snapshot = adapter.snapshot()
    request = adapter._connection_requests[handle]
    body_b_origin = _body_b_anchor(snapshot, request)
    connector_a_origin = snapshot.link_states[request.module_a][request.link_a].pose.apply_point(
        request.connector_a_local.translation
    )
    expected = vec_add(
        (-0.2, 0.1, 0.05),
        vec_cross(vec_sub(body_b_origin, connector_a_origin), (-0.4, 0.8, 1.2)),
    )
    assert adapter._constraint_samples[handle][2] == pytest.approx(body_b_origin, abs=1e-12)
    assert snapshot.constraint_wrenches[handle].force_n == (-0.4, 0.8, 1.2)
    assert snapshot.constraint_wrenches[handle].torque_nm == pytest.approx(expected, abs=1e-12)
    assert snapshot.time_s == 0.251


@pytest.mark.parametrize("profile", [None, "freesn"])
def test_native_joint_anchors_preserve_the_requested_full_connector_relation(
    profile: str | None,
) -> None:
    adapter = IsaacSimBackendAdapter(IsaacSimApplication(), contact_profile=profile)
    request = _request()
    first, second = adapter._joint_frames(
        request.connector_a_local, request.connector_b_local, request.relative_transform
    )
    a = Transform.from_rpy((0.4, -0.2, 0.7), (0.3, -0.4, 0.2))
    b = (
        a.compose(request.connector_a_local)
        .compose(request.relative_transform)
        .compose(request.connector_b_local.inverse())
    )
    assert a.compose(first).is_close(b.compose(second))
    if profile == "freesn":
        assert first == Transform.identity()
        assert b.compose(second).is_close(a)
    else:
        assert first == request.connector_a_local


def test_freesn_root_anchored_deflection_reports_the_moment_about_connector_a(
    sampled_adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> None:
    adapter = sampled_adapter
    adapter._contact_profile = "freesn"
    request = _request()
    a = Transform.from_rpy((0.3, -0.4, 0.2), (0.5, -0.2, 0.7))
    nominal_b = (
        a.compose(request.connector_a_local)
        .compose(request.relative_transform)
        .compose(request.connector_b_local.inverse())
    )
    b = nominal_b.compose(Transform.from_rpy((0.0004, -0.0002, 0.0003), (0.001, -0.0008, 0.0006)))
    monkeypatch.setattr(
        adapter._body_view,
        "get_transforms",
        lambda: np.array([_native_row(a), _native_row(b)]),
    )
    adapter._sample_constraint_wrenches()
    snapshot = adapter.snapshot()
    body_b_origin = _body_b_anchor(snapshot, request, root_anchored=True)
    connector_a_origin = a.apply_point(request.connector_a_local.translation)
    expected = vec_add(
        (0.1, 0.2, -0.3), vec_cross(vec_sub(body_b_origin, connector_a_origin), (1, -2, 0.5))
    )
    # Finite deflection separates B's native anchor from both A's root and connector.
    assert body_b_origin != pytest.approx(a.translation, abs=1e-6)
    assert body_b_origin != pytest.approx(connector_a_origin, abs=1e-6)
    assert adapter._constraint_samples[ConstraintHandle("fixed:probe")][2] == pytest.approx(
        body_b_origin, abs=1e-12
    )
    assert snapshot.constraint_wrenches[ConstraintHandle("fixed:probe")].torque_nm == pytest.approx(
        expected, abs=1e-12
    )


@pytest.mark.parametrize("failure", ["missing_id", "missing_native_constraint"])
def test_live_connection_feedback_loss_cannot_be_reported_as_zero_load(
    sampled_adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch, failure: str
) -> None:
    adapter = sampled_adapter
    if failure == "missing_id":
        adapter._native_joint_ids.clear()
    else:

        def missing(_object_id: int) -> None:
            return None

        monkeypatch.setattr(adapter, "_joint_feedback", SimpleNamespace(read_wrench=missing))
    with pytest.raises(BackendError, match="lost native constraint feedback"):
        adapter._sample_constraint_wrenches()


@pytest.mark.parametrize("failure", ["missing_id", "missing_constraint", "read_error", "partial"])
def test_failed_feedback_after_fetch_clears_old_loads_and_blocks_further_observation(
    sampled_adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch, failure: str
) -> None:
    adapter = sampled_adapter
    adapter._sample_constraint_wrenches()
    previous = adapter.snapshot()
    adapter._step_count = 60
    calls: list[str] = []

    def simulate(_dt_s: float, _time_s: float) -> None:
        calls.append("simulate")

    def fetch() -> None:
        calls.append("fetch")

    monkeypatch.setattr(
        adapter, "_simulation", SimpleNamespace(simulate=simulate, fetch_results=fetch)
    )
    if failure == "missing_id":
        adapter._native_joint_ids.clear()
    else:
        if failure == "partial":
            handle = ConstraintHandle("fixed:second")
            path = "/World/ModSim/Connections/second"
            adapter._constraints[handle] = path
            adapter._native_joint_ids[path] = 9
            adapter._connection_requests[handle] = replace(
                _request(), connection_id=ConnectionId("second")
            )

        def read(object_id: int) -> tuple[Vec3, Vec3] | None:
            if failure == "missing_constraint":
                return None
            if failure == "partial" and object_id == 8:
                return (9.0, 8.0, 7.0), (6.0, 5.0, 4.0)
            raise BackendError("injected native read failure")

        monkeypatch.setattr(adapter, "_joint_feedback", SimpleNamespace(read_wrench=read))
    with pytest.raises(BackendError, match="feedback sampling failed"):
        adapter.step(adapter._timestep_s)
    assert calls == ["simulate", "fetch"]
    assert adapter._time_s == pytest.approx(previous.time_s + adapter._timestep_s)
    assert adapter._constraint_samples == {}
    assert previous.constraint_wrenches[ConstraintHandle("fixed:probe")].force_n == (1, -2, 0.5)
    with pytest.raises(BackendError, match=r"cannot continue.*feedback sampling failed"):
        adapter.snapshot()
    with pytest.raises(BackendError, match=r"cannot continue.*feedback sampling failed"):
        adapter.step(0.0)
    assert calls == ["simulate", "fetch"]


_NATIVE_WRENCHES = r"""
import json
import math
import sys
import traceback
from pathlib import Path
source, report_path = map(Path, sys.argv[1:])
sys.path.insert(0, str(source / 'src'))
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
application = IsaacSimApplication()
adapter = None
report = {'success': False, 'cases': []}
try:
    application.start()
    from pxr import UsdPhysics
    from modsim_robotics import RobotPackLoader
    from modsim_robotics.backends.base import ConnectionRequest, ConnectionRetarget
    from modsim_robotics.core.ids import (
        ModuleInstanceId, ConnectionId, ConnectorInstanceId)
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
    from modsim_robotics.core.transforms import Transform, vec_add, vec_cross, vec_norm, vec_sub
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
    root = source / 'examples/robot_packs/generic_cube'
    loaded = RobotPackLoader().load(root)
    a, b = ModuleInstanceId('a'), ModuleInstanceId('b')
    for label, force, torque, rpy, lever in (
        ('force', (0, 2, 0), (0, 0, 0), (0, 0, 0), .05),
        ('torque', (0, 0, 0), (0, 0, .3), (0, 0, 0), .05),
        ('combined', (0, 2, 0), (0, 0, .3), (0, 0, 0), .1),
        ('rotated', (1, 2, .5), (.1, -.2, .3), (.3, -.4, .7), .05),
    ):
        placement = Transform.from_rpy((.1, .2, .3), rpy)
        scene = SceneSpec.of([
            ModulePlacement(a, 'generic_cube', placement),
            ModulePlacement(b, 'generic_cube',
                placement.compose(Transform.from_translation((.4, 0, 0))), fixed=True),
        ]).with_world(WorldSettings(timestep_s=.001))
        adapter = IsaacSimBackendAdapter(application, gravity=(0, 0, 0))
        assert adapter.capabilities().supports_constraint_torques
        adapter.load(loaded.pack, scene, root=root)
        assert adapter._stage.GetPrimAtPath('/World/ModSim/PhysicsScene').GetAttribute(
            'physxScene:solverType').Get() == 'PGS'
        request = ConnectionRequest(
            ConnectionId(label), a, 'base_link', ConnectorInstanceId('a/front'),
            Transform.from_rpy((lever, 0, 0), (.3, -.2, .4)),
            b, 'base_link', ConnectorInstanceId('b/rear'),
            Transform.from_rpy((lever - .4, 0, 0), (.3, -.2, .4)),
            Transform.identity(), loaded.pack.hardware_catalog.connector_types[
                'fixed_face'].physical_connection)
        outcome = adapter.create_physical_connection(request)
        assert outcome.success, outcome
        handle = outcome.handle
        ids = dict(adapter._native_joint_ids)
        assert len(ids) == 1
        adapter.apply_module_wrench(a, force_n=force, torque_nm=torque)
        for _ in range(200):
            adapter.step(.001)
        before = adapter.snapshot()
        state = before.link_states[a]['base_link']
        wrench = before.constraint_wrenches[handle]
        com = adapter._body_view.get_coms()[adapter._body_indices[(a, 'base_link')]]
        origin = state.pose.apply_point(request.connector_a_local.translation)
        com_world = state.pose.apply_point(tuple(float(v) for v in com[:3]))
        expected_force = tuple(-v for v in force)
        expected_moment = vec_add(tuple(-v for v in torque),
            vec_cross(vec_sub(origin, com_world), force))
        record = dict(label=label, force_n=wrench.force_n, torque_nm=wrench.torque_nm,
            expected_force_n=expected_force, expected_torque_nm=expected_moment,
            linear_velocity_m_s=state.linear_velocity_m_s,
            angular_velocity_rad_s=state.angular_velocity_rad_s)
        report['cases'].append(record)
        # Independent static balance tests world axes, body-A sign, physical
        # N*m units, and the moment's connector-A reference point. PGS floating
        # point stabilization contributes a small residual in rotated cases.
        assert vec_norm(vec_sub(wrench.force_n, expected_force)) < .01 * vec_norm(force) + .001
        assert vec_norm(vec_sub(wrench.torque_nm, expected_moment)) < (
            .01 * vec_norm(expected_moment) + .0001), record
        assert vec_norm(state.linear_velocity_m_s) < 2e-5
        assert vec_norm(state.angular_velocity_rad_s) < 2e-5
        raw = adapter._joint_feedback.read_wrench(next(iter(ids.values())))
        assert raw[0] == wrench.force_n
        native_b = request.connector_b_local.compose(request.relative_transform.inverse())
        native_origin = before.link_states[b]['base_link'].pose.apply_point(native_b.translation)
        shifted_raw = vec_add(raw[1], vec_cross(vec_sub(native_origin, origin), raw[0]))
        assert all(abs(x-y) < 1e-7 for x,y in zip(shifted_raw, wrench.torque_nm))

        # Retarget the two joint frames together: bodies need not move, but
        # connector A's reference point changes. Keep the old interval wrench.
        update = ConnectionRetarget(handle,
            Transform.from_rpy((lever, .01, 0), (.3, -.2, .4)),
            Transform.from_rpy((lever - .4, .01, 0), (.3, -.2, .4)), Transform.identity())
        assert adapter.retarget_physical_connections((update,)) == (True,)
        shifted = adapter.snapshot()
        assert shifted.time_s == before.time_s
        assert shifted.link_states == before.link_states
        assert adapter._native_joint_ids == ids
        shifted_origin = state.pose.apply_point(update.connector_a_local.translation)
        expected_shift = vec_add(wrench.torque_nm,
            vec_cross(vec_sub(origin, shifted_origin), wrench.force_n))
        shifted_wrench = shifted.constraint_wrenches[handle]
        assert shifted_wrench.force_n == wrench.force_n
        assert all(abs(x-y) < 1e-12 for x,y in zip(shifted_wrench.torque_nm, expected_shift))
        record['shifted_torque_nm'] = shifted_wrench.torque_nm
        assert adapter.remove_physical_connection(handle)
        assert handle not in adapter.snapshot().constraint_wrenches
        adapter.shutdown()
        adapter = None
    report['success'] = True
except BaseException:
    traceback.print_exc()
    report['error'] = traceback.format_exc()
finally:
    if adapter is not None:
        adapter.shutdown()
    report_path.write_text(json.dumps(report, indent=2))
    application.close()
"""


@pytest.mark.isaacsim
def test_native_fixed_joint_wrenches_balance_world_loads_and_keep_interval_references(
    tmp_path: Path,
) -> None:
    native_interpreter()
    if not _native_bridge.bridge_available():
        pytest.skip("Build the matching optional native feedback bridge before this calibration.")
    report = run_native_report(
        _NATIVE_WRENCHES,
        tmp_path,
        Path(__file__).resolve().parents[1],
        report_name="wrenches.json",
        log_name="wrenches.log",
        timeout=120,
    )
    assert report["success"], report
