"""Exercise Isaac surface-docking transactions without launching Kit."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import math
import os
import subprocess
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from isaacsim_fixtures import stub_adapter
from modsim_robotics.backends.base import BackendError, ConnectionRequest, ConnectionRetarget
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    ConstraintHandle,
    ModuleInstanceId,
)
from modsim_robotics.core.snapshot import BackendStateSnapshot, BodyState, JointState
from modsim_robotics.core.transforms import Transform, Vec3, quat_rotate
from modsim_robotics.robot_packs.schema import PhysicalConnectionSpec, PhysicalConstraintType
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV


def _request(name: str, a: str = "a", b: str = "b") -> ConnectionRequest:
    return ConnectionRequest(
        connection_id=ConnectionId(name),
        module_a=ModuleInstanceId(a),
        link_a="root",
        connector_a=ConnectorInstanceId(f"{a}/point"),
        connector_a_local=Transform.from_rpy((0.04, -0.02, 0.01), (0.2, 0.1, 0.3)),
        module_b=ModuleInstanceId(b),
        link_b="root",
        connector_b=ConnectorInstanceId(f"{b}/shell"),
        connector_b_local=Transform.from_rpy((-0.03, 0.02, 0.04), (-0.1, 0.3, -0.2)),
        relative_transform=Transform.from_rpy((0.002, 0.003, -0.004), (0.1, -0.2, 0.4)),
        physical_connection=PhysicalConnectionSpec(constraint=PhysicalConstraintType.FIXED),
    )


def _frames(request: ConnectionRequest) -> tuple[Transform, Transform, Transform]:
    return request.connector_a_local, request.connector_b_local, request.relative_transform


@dataclass
class _RetargetRig:
    adapter: IsaacSimBackendAdapter
    frames: dict[str, tuple[Transform, Transform, Transform]]
    writes: list[str]
    flushes: list[None]

    def updates(self) -> tuple[ConnectionRetarget, ...]:
        return tuple(
            ConnectionRetarget(
                handle,
                Transform.from_rpy((0.1, 0.2, 0.3), (0.4, 0.2, -0.3)),
                Transform.from_rpy((-0.2, 0.05, 0.6), (-0.3, 0.6, 0.1)),
                Transform.from_rpy((0.01, -0.03, 0.02), (0.0, 0.1, -0.2)),
            )
            for handle in self.adapter._constraints
        )


@pytest.fixture
def adapter(monkeypatch: pytest.MonkeyPatch) -> IsaacSimBackendAdapter:
    return stub_adapter(monkeypatch, loaded=True)


@pytest.fixture
def retarget_rig(adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch) -> _RetargetRig:
    frames: dict[str, tuple[Transform, Transform, Transform]] = {}
    for name, a, b in (("ab", "a", "b"), ("bc", "b", "c")):
        request = _request(name, a, b)
        handle, path = ConstraintHandle(f"fixed:{name}"), f"/World/Connections/{name}"
        adapter._constraints[handle] = path
        adapter._connection_requests[handle] = request
        adapter._native_joints.add(path)
        frames[path] = _frames(request)
    writes: list[str] = []
    flushes: list[None] = []

    def write(path: str, a: Transform, b: Transform, relative: Transform) -> None:
        writes.append(path)
        frames[path] = a, b, relative

    def forbidden(*_args: Any, **_kwargs: Any) -> None:
        raise AssertionError("Retargeting must not write root poses or velocities.")

    monkeypatch.setattr(adapter, "_write_joint_frames", write)
    monkeypatch.setattr(adapter, "set_module_pose", forbidden)
    monkeypatch.setattr(adapter, "set_module_twist", forbidden)
    monkeypatch.setattr(
        adapter, "_simulation", SimpleNamespace(flush_changes=lambda: flushes.append(None))
    )
    monkeypatch.setattr(adapter, "_simulation_view", SimpleNamespace(is_valid=True))
    monkeypatch.setattr(adapter, "_time_s", 4.25)
    return _RetargetRig(adapter, frames, writes, flushes)


@pytest.mark.parametrize("damage", ["unknown", "duplicate", "nonfinite", "nonunit"])
def test_retarget_invalid_batch_is_refused_before_any_native_write(
    retarget_rig: _RetargetRig, damage: str
) -> None:
    rig = retarget_rig
    updates = rig.updates()
    if damage == "unknown":
        updates = (updates[0], replace(updates[1], handle=ConstraintHandle("missing")))
    elif damage == "duplicate":
        updates = updates[:1] * 2
    elif damage == "nonfinite":
        updates = (
            updates[0],
            replace(updates[1], connector_b_local=Transform(translation=(math.nan, 0, 0))),
        )
    else:
        updates = (
            updates[0],
            replace(updates[1], relative_transform=Transform(rotation=(2.0, 0, 0, 0))),
        )
    original_frames = dict(rig.frames)
    original_requests = dict(rig.adapter._connection_requests)
    assert rig.adapter.retarget_physical_connections(updates) == (False, False)
    assert rig.frames == original_frames
    assert rig.adapter._connection_requests == original_requests
    assert rig.writes == rig.flushes == []
    assert rig.adapter._time_s == 4.25


def test_empty_retarget_batch_is_a_true_noop(retarget_rig: _RetargetRig) -> None:
    assert retarget_rig.adapter.retarget_physical_connections(()) == ()
    assert retarget_rig.writes == retarget_rig.flushes == []


def test_successful_batch_keeps_handles_and_updates_only_target_metadata(
    retarget_rig: _RetargetRig,
) -> None:
    rig = retarget_rig
    constraints = dict(rig.adapter._constraints)
    original = dict(rig.adapter._connection_requests)
    updates = rig.updates()
    assert rig.adapter.retarget_physical_connections(updates) == (True, True)
    assert rig.adapter._constraints == constraints
    assert rig.writes == list(constraints.values())
    assert len(rig.flushes) == 1
    assert rig.adapter._time_s == 4.25
    for update in updates:
        expected = replace(
            original[update.handle],
            connector_a_local=update.connector_a_local,
            connector_b_local=update.connector_b_local,
            relative_transform=update.relative_transform,
        )
        assert rig.adapter._connection_requests[update.handle] == expected
        assert rig.frames[constraints[update.handle]] == _frames(expected)


def test_partially_written_batch_rolls_back_every_target_and_keeps_metadata(
    retarget_rig: _RetargetRig, monkeypatch: pytest.MonkeyPatch
) -> None:
    rig = retarget_rig
    original_frames = dict(rig.frames)
    original_requests = dict(rig.adapter._connection_requests)
    original_write = rig.adapter._write_joint_frames

    def fail_after_partial_write(
        path: str, a: Transform, b: Transform, relative: Transform
    ) -> None:
        original_write(path, a, b, relative)
        if len(rig.writes) == 2:
            raise BackendError("injected failure after writing the second joint")

    monkeypatch.setattr(rig.adapter, "_write_joint_frames", fail_after_partial_write)
    assert rig.adapter.retarget_physical_connections(rig.updates()) == (False, False)
    assert rig.frames == original_frames
    assert rig.adapter._connection_requests == original_requests
    assert len(rig.writes) == 4 and len(rig.flushes) == 1


def test_native_flush_failure_rolls_back_without_publishing_new_targets(
    retarget_rig: _RetargetRig, monkeypatch: pytest.MonkeyPatch
) -> None:
    rig = retarget_rig
    original_frames = dict(rig.frames)
    original_requests = dict(rig.adapter._connection_requests)

    def flush() -> None:
        rig.flushes.append(None)
        if len(rig.flushes) == 1:
            raise BackendError("injected native write failure")

    monkeypatch.setattr(rig.adapter, "_simulation", SimpleNamespace(flush_changes=flush))
    assert rig.adapter.retarget_physical_connections(rig.updates()) == (False, False)
    assert len(rig.flushes) == 2
    assert rig.frames == original_frames
    assert rig.adapter._connection_requests == original_requests


def test_a_rollback_write_failure_is_loud_and_never_publishes_new_metadata(
    retarget_rig: _RetargetRig, monkeypatch: pytest.MonkeyPatch
) -> None:
    rig = retarget_rig
    original_requests = dict(rig.adapter._connection_requests)
    original_write = rig.adapter._write_joint_frames

    def fail_both_forward_and_rollback(
        path: str, a: Transform, b: Transform, relative: Transform
    ) -> None:
        original_write(path, a, b, relative)
        if len(rig.writes) >= 2:
            raise BackendError("injected persistent native failure")

    monkeypatch.setattr(rig.adapter, "_write_joint_frames", fail_both_forward_and_rollback)
    with pytest.raises(BackendError, match="roll back"):
        rig.adapter.retarget_physical_connections(rig.updates())
    assert rig.adapter._connection_requests == original_requests


def test_transient_native_handle_loss_recovers_old_targets_without_new_metadata(
    retarget_rig: _RetargetRig, monkeypatch: pytest.MonkeyPatch
) -> None:
    rig = retarget_rig
    original_frames = dict(rig.frames)
    original_requests = dict(rig.adapter._connection_requests)
    native = set(rig.adapter._native_joints)

    def flush() -> None:
        rig.flushes.append(None)
        rig.adapter._native_joints = set() if len(rig.flushes) == 1 else native

    monkeypatch.setattr(rig.adapter, "_simulation", SimpleNamespace(flush_changes=flush))
    assert rig.adapter.retarget_physical_connections(rig.updates()) == (False, False)
    assert rig.frames == original_frames
    assert rig.adapter._connection_requests == original_requests
    assert rig.adapter._native_joints == native


@pytest.mark.parametrize("lost", ["handle", "view"])
def test_persistent_native_loss_during_rollback_is_loud(
    retarget_rig: _RetargetRig, monkeypatch: pytest.MonkeyPatch, lost: str
) -> None:
    rig = retarget_rig
    original_requests = dict(rig.adapter._connection_requests)

    def flush() -> None:
        rig.flushes.append(None)
        if lost == "handle":
            rig.adapter._native_joints.clear()
        else:
            rig.adapter._simulation_view.is_valid = False

    monkeypatch.setattr(rig.adapter, "_simulation", SimpleNamespace(flush_changes=flush))
    with pytest.raises(BackendError, match="roll back"):
        rig.adapter.retarget_physical_connections(rig.updates())
    assert rig.adapter._connection_requests == original_requests


@pytest.mark.parametrize("guard", ["fixed_a", "fixed_neighbor", "loop"])
def test_nominal_snap_guards_run_before_claims_or_vendor_access(
    adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch, guard: str
) -> None:
    request = replace(_request("new"), snap_to_nominal=True, snap_side="a")
    adapter._bodies = {
        (ModuleInstanceId(name), "root"): SimpleNamespace(
            IsValid=lambda: True, GetPath=lambda name=name: f"/World/{name}"
        )
        for name in ("a", "b", "c")
    }
    if guard == "fixed_a":
        adapter._fixed_modules = frozenset({ModuleInstanceId("a")})
    else:
        adapter._connection_requests[ConstraintHandle("existing_ac")] = _request("ac", "a", "c")
        if guard == "fixed_neighbor":
            adapter._fixed_modules = frozenset({ModuleInstanceId("c")})
        else:
            adapter._connection_requests[ConstraintHandle("existing_cb")] = _request("cb", "c", "b")

    def forbidden(_name: str) -> Any:
        raise AssertionError("A guarded snap must not import or author USD.")

    monkeypatch.setattr(
        "modsim_robotics_backend_isaacsim.adapter.importlib.import_module", forbidden
    )
    outcome = adapter.create_physical_connection(request)
    assert not outcome.success and outcome.handle is None
    assert outcome.detail is not None and "fixed module or loop" in outcome.detail
    assert adapter._next_constraint == 0
    assert not adapter._constraints and not adapter._excluded_pairs


@pytest.mark.parametrize(
    "cleanup_failure", [None, "remove", "filters", "flush", "restore", "live_joint", "view"]
)
def test_uncommitted_joint_cleanup_failure_blocks_the_scene_instead_of_returning_a_refusal(
    adapter: IsaacSimBackendAdapter,
    monkeypatch: pytest.MonkeyPatch,
    cleanup_failure: str | None,
) -> None:
    from modsim_robotics_backend_isaacsim import adapter as implementation

    request = replace(_request("uncommitted"), snap_to_nominal=True, snap_side="a")
    adapter._bodies = {
        (ModuleInstanceId(owner), "root"): SimpleNamespace(
            IsValid=lambda: True, GetPath=lambda owner=owner: f"/World/{owner}/root"
        )
        for owner in ("a", "b")
    }
    adapter._simulation_view = SimpleNamespace(is_valid=True)
    initial = BackendStateSnapshot(time_s=1.25)
    moved: list[ModuleInstanceId] = []
    calls: list[str] = []

    def snap(
        _request: ConnectionRequest,
        moving: frozenset[ModuleInstanceId],
        snapshot: BackendStateSnapshot | None,
    ) -> None:
        assert snapshot is initial
        moved.extend(moving)

    def restore(_moving: frozenset[ModuleInstanceId], snapshot: BackendStateSnapshot) -> None:
        assert snapshot is initial
        calls.append("restore")
        if cleanup_failure == "restore":
            raise BackendError("injected pose restoration failure")
        moved.clear()

    def set_value(_value: object) -> bool:
        return True

    def no_op(*_args: object) -> None:
        pass

    relation = SimpleNamespace(SetTargets=set_value)
    attribute = SimpleNamespace(Set=set_value)
    joint = SimpleNamespace(
        CreateBody0Rel=lambda: relation,
        CreateBody1Rel=lambda: relation,
        CreateExcludeFromArticulationAttr=lambda: attribute,
        CreateCollisionEnabledAttr=lambda: attribute,
    )

    def define(_stage: object, path: str) -> SimpleNamespace:
        adapter._native_joints.add(path)
        return joint

    def remove(path: str) -> bool:
        calls.append("remove")
        if cleanup_failure == "remove":
            raise BackendError("injected prim removal failure")
        if cleanup_failure != "live_joint":
            adapter._native_joints.discard(path)
        return cleanup_failure != "live_joint"

    def release(_handle: ConstraintHandle) -> None:
        calls.append("filters")
        if cleanup_failure == "filters":
            raise BackendError("injected contact restoration failure")

    flushes = 0

    def flush() -> None:
        nonlocal flushes
        flushes += 1
        calls.append("flush")
        if flushes == 1:
            raise BackendError("injected creation flush failure")
        if cleanup_failure == "flush":
            raise BackendError("injected rollback flush failure")
        if cleanup_failure == "view":
            adapter._simulation_view.is_valid = False

    vendor = SimpleNamespace(FixedJoint=SimpleNamespace(Define=define))

    def import_native(name: str) -> SimpleNamespace:
        assert name == "pxr.UsdPhysics"
        return vendor

    monkeypatch.setattr(implementation, "importlib", SimpleNamespace(import_module=import_native))
    monkeypatch.setattr(adapter, "_stage", SimpleNamespace(RemovePrim=remove))
    monkeypatch.setattr(adapter, "_simulation", SimpleNamespace(flush_changes=flush))
    monkeypatch.setattr(adapter, "snapshot", lambda: initial)
    monkeypatch.setattr(adapter, "_snap_connection", snap)
    monkeypatch.setattr(adapter, "_restore_modules", restore)
    monkeypatch.setattr(adapter, "_write_joint_frames", no_op)
    monkeypatch.setattr(adapter, "_claim_exclusions", no_op)
    monkeypatch.setattr(adapter, "_release_exclusions", release)
    if cleanup_failure is None:
        result = adapter.create_physical_connection(request)
        assert not result.success and result.handle is None
        assert adapter._physics_error is None
        assert not moved and not adapter._native_joints
        assert calls == ["flush", "remove", "filters", "flush", "restore"]
        adapter.step(0.0)
    else:
        with pytest.raises(BackendError, match="roll back an uncommitted Isaac joint"):
            adapter.create_physical_connection(request)
        with pytest.raises(BackendError, match=r"cannot continue.*uncommitted Isaac joint"):
            adapter.step(0.0)
        # Invoke the production observer, bypassing only the setup snapshot stub.
        with pytest.raises(BackendError, match=r"cannot continue.*uncommitted Isaac joint"):
            IsaacSimBackendAdapter.snapshot(adapter)
    assert not adapter._constraints and not adapter._connection_requests


def test_side_a_snap_uses_the_child_connector_and_moves_the_component_rigidly(
    adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> None:
    request = replace(_request("child"), link_a="child", snap_to_nominal=True, snap_side="a")
    a, b, c = (ModuleInstanceId(name) for name in ("a", "b", "c"))
    snapshot = BackendStateSnapshot(
        link_states={
            a: {
                "root": BodyState(
                    Transform.from_rpy((1, 2, 3), (0.2, 0.3, 0.4)), (1, 2, 3), (0.4, 0.5, 0.6)
                ),
                "child": BodyState(Transform.from_rpy((1.1, 1.9, 3.2), (0.4, -0.2, 0.8))),
            },
            b: {"root": BodyState(Transform.from_rpy((-0.2, 0.1, 0.3), (0.1, -0.1, -0.5)))},
            c: {
                "root": BodyState(
                    Transform.from_rpy((2, 1, 4), (-0.1, 0.4, -0.2)), (3, 1, 2), (0.1, 0.2, 0.3)
                )
            },
        },
        joint_states={a: {"hinge": JointState(0.2, 0.7, 0.01)}},
    )
    adapter._module_roots = {a: "root", b: "root", c: "root"}
    velocities = np.array([[0.0]])
    restored: list[np.ndarray[Any, Any]] = []

    def restore_velocities(values: np.ndarray[Any, Any], _indices: np.ndarray[Any, Any]) -> None:
        restored.append(values.copy())

    adapter._articulations = {
        a: SimpleNamespace(
            get_dof_velocities=lambda: velocities,
            set_dof_velocities=restore_velocities,
        )
    }
    adapter._joint_indices = {a: {"hinge": 0}}
    poses: dict[ModuleInstanceId, Transform] = {}
    twists: dict[ModuleInstanceId, tuple[Vec3, Vec3]] = {}

    def twist(module: ModuleInstanceId, *, linear_m_s: Vec3, angular_rad_s: Vec3) -> None:
        twists[module] = linear_m_s, angular_rad_s

    def pose(module: ModuleInstanceId, value: Transform) -> None:
        poses[module] = value

    monkeypatch.setattr(adapter, "set_module_pose", pose)
    monkeypatch.setattr(adapter, "set_module_twist", twist)
    adapter._snap_connection(request, frozenset({a, c}), snapshot)
    delta = poses[a].compose(snapshot.link_states[a]["root"].pose.inverse())
    moved_child = delta.compose(snapshot.link_states[a]["child"].pose)
    actual = moved_child.compose(request.connector_a_local).compose(request.relative_transform)
    expected = snapshot.link_states[b]["root"].pose.compose(request.connector_b_local)
    assert actual.translation == pytest.approx(expected.translation, abs=1e-12)
    assert abs(
        sum(x * y for x, y in zip(actual.rotation, expected.rotation, strict=True))
    ) == pytest.approx(1.0)
    moved_relative = poses[a].inverse().compose(poses[c])
    old_relative = (
        snapshot.link_states[a]["root"].pose.inverse().compose(snapshot.link_states[c]["root"].pose)
    )
    assert moved_relative.translation == pytest.approx(old_relative.translation, abs=1e-12)
    assert abs(
        sum(x * y for x, y in zip(moved_relative.rotation, old_relative.rotation, strict=True))
    ) == pytest.approx(1.0)
    assert b not in poses and b not in twists
    for module in (a, c):
        state = snapshot.link_states[module]["root"]
        assert twists[module][0] == pytest.approx(
            quat_rotate(delta.rotation, state.linear_velocity_m_s)
        )
        assert twists[module][1] == pytest.approx(
            quat_rotate(delta.rotation, state.angular_velocity_rad_s)
        )
    assert len(restored) == 1
    assert restored[0][0, 0] == 0.7
    assert snapshot.joint_states[a]["hinge"].position == 0.2


_USD_TRANSACTIONS = r"""
import sys
from dataclasses import replace
from types import SimpleNamespace
from pxr import Usd, UsdGeom, UsdPhysics
sys.path.insert(0, sys.argv[1])
from modsim_robotics.backends.base import BackendError, ConnectionRequest, ConnectionRetarget
from modsim_robotics.core.ids import (
    ConnectionId, ConnectorInstanceId, ConstraintHandle, ModuleInstanceId)
from modsim_robotics.core.transforms import Transform
from modsim_robotics.robot_packs.schema import PhysicalConnectionSpec, PhysicalConstraintType
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

application = IsaacSimApplication()
application.require_running = lambda: None
adapter = IsaacSimBackendAdapter(application)
adapter._loaded = True
adapter._stage = stage = Usd.Stage.CreateInMemory()
adapter._simulation_view = SimpleNamespace(is_valid=True)
for owner in ('a', 'b'):
    for link in ('root', 'wheel'):
        prim = UsdGeom.Xform.Define(stage, '/World/' + owner + '/' + link).GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        adapter._bodies[(ModuleInstanceId(owner), link)] = prim

def request(name):
    return ConnectionRequest(
        ConnectionId(name), ModuleInstanceId('a'), 'root', ConnectorInstanceId('a/p'),
        Transform.from_rpy((.04, -.02, .01), (.2, .1, .3)),
        ModuleInstanceId('b'), 'root', ConnectorInstanceId('b/s'),
        Transform.from_rpy((-.03, .02, .04), (-.1, .3, -.2)),
        Transform.from_rpy((.002, .003, -.004), (.1, -.2, .4)),
        PhysicalConnectionSpec(constraint=PhysicalConstraintType.FIXED),
        extra_contact_exclusions=(('wheel', 'root'), ('wheel', 'root')))

confirm = True
def flush():
    adapter._native_joints = {
        str(prim.GetPath()) for prim in stage.Traverse()
        if prim.IsA(UsdPhysics.FixedJoint) and confirm
    }
adapter._simulation = SimpleNamespace(flush_changes=flush)

# Shared pair counts: first removal must keep the second owner's exclusion.
one = adapter.create_physical_connection(request('one'))
two = adapter.create_physical_connection(request('two'))
assert one.success and two.success
pair = ('/World/a/wheel', '/World/b/root')
assert adapter._excluded_pairs[pair] == (2, True)
assert len(adapter._connection_exclusions[one.handle]) == 1
relation = UsdPhysics.FilteredPairsAPI(stage.GetPrimAtPath(pair[0])).GetFilteredPairsRel()
assert relation.GetTargets() == [stage.GetPrimAtPath(pair[1]).GetPath()]
assert adapter.remove_physical_connection(one.handle)
assert adapter._excluded_pairs[pair] == (1, True)
assert relation.GetTargets()
assert adapter.remove_physical_connection(two.handle)
assert relation.GetTargets() == [] and not adapter._excluded_pairs

# Existing reverse-direction filters and unrelated targets survive release.
reverse = UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(pair[1])).CreateFilteredPairsRel()
reverse.AddTarget(pair[0])
reverse.AddTarget('/World/unrelated')
before_targets = reverse.GetTargets()
preexisting = adapter.create_physical_connection(request('existing'))
assert preexisting.success and adapter._excluded_pairs[pair] == (1, False)
assert adapter.remove_physical_connection(preexisting.handle)
assert reverse.GetTargets() == before_targets
assert relation.GetTargets() == []

# Failed native creation rolls back every claimed filter and metadata entry.
reverse.ClearTargets(True)
confirm = False
failed = adapter.create_physical_connection(request('not_confirmed'))
assert not failed.success and failed.handle is None
assert not adapter._constraints and not adapter._connection_requests
assert not adapter._excluded_pairs and not adapter._connection_exclusions
assert relation.GetTargets() == []
assert not any(p.IsA(UsdPhysics.FixedJoint) for p in stage.Traverse())

# Real USD joint frames follow A*ca == B*cb*relative^-1 and rollback exactly.
confirm = True
accepted = adapter.create_physical_connection(request('retarget'))
assert accepted.success
handle = accepted.handle
path = adapter._constraints[handle]
joint = UsdPhysics.FixedJoint.Get(stage, path)
original = adapter._connection_requests[handle]
def frames():
    return tuple(stage.GetPrimAtPath(path).GetAttribute(name).Get() for name in
        ('physics:localPos0', 'physics:localRot0', 'physics:localPos1', 'physics:localRot1'))
before = frames()
update = ConnectionRetarget(handle, Transform.from_translation((.1, .2, .3)),
    Transform.from_rpy((-.2, .3, .4), (.4, -.1, .2)),
    Transform.from_rpy((.02, -.03, .01), (.1, .2, -.3)))
assert adapter.retarget_physical_connections((update,)) == (True,)
expected = update.connector_b_local.compose(update.relative_transform.inverse())
assert all(abs(a-b) < 1e-6 for a,b in zip(
    joint.GetLocalPos0Attr().Get(), update.connector_a_local.translation))
assert all(abs(a-b) < 1e-6 for a,b in zip(joint.GetLocalPos1Attr().Get(), expected.translation))
modified = frames()
metadata = dict(adapter._connection_requests)
original_write = adapter._write_joint_frames
writes = 0
def partial_failure(*args):
    global writes
    writes += 1
    original_write(*args)
    if writes == 1:
        raise BackendError('after actual USD frames changed')
adapter._write_joint_frames = partial_failure
old_target = ConnectionRetarget(handle, original.connector_a_local,
    original.connector_b_local, original.relative_transform)
assert adapter.retarget_physical_connections((old_target,)) == (False,)
assert frames() == modified and adapter._connection_requests == metadata
assert path in adapter._native_joints and adapter._constraints[handle] == path
assert not {'omni', 'carb'} & {name.split('.')[0] for name in sys.modules}
print('USD surface transactions verified without Kit')
"""


def test_real_usd_exclusion_ownership_and_transactional_joint_frames() -> None:
    selected = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not selected:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} for the installed-SDK USD-only check.")
    result = subprocess.run(
        [selected, "-c", _USD_TRANSACTIONS, str(Path(__file__).resolve().parents[1] / "src")],
        capture_output=True,
        text=True,
        check=False,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "USD surface transactions verified without Kit" in result.stdout
