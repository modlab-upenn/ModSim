"""Verify fixed docking through native confirmation and ModSim's event pipeline."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from isaacsim_fixtures import run_native_report, stub_adapter
from modsim_robotics.backends.base import BackendError, ConnectionRequest
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    ConstraintHandle,
    ModuleInstanceId,
)
from modsim_robotics.core.transforms import Transform
from modsim_robotics.robot_packs import RobotPack
from modsim_robotics.robot_packs.schema import (
    ComplianceSpec,
    HingeConstraintSpec,
    PhysicalConnectionSpec,
    PhysicalConstraintType,
)
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter


@pytest.fixture
def adapter(monkeypatch: pytest.MonkeyPatch) -> IsaacSimBackendAdapter:
    result = stub_adapter(monkeypatch, loaded=True)
    monkeypatch.setattr(
        result,
        "_bodies",
        {
            (ModuleInstanceId("a"), "base_link"): SimpleNamespace(
                IsValid=lambda: True, GetPath=lambda: "/World/ModSim/a"
            ),
            (ModuleInstanceId("b"), "base_link"): SimpleNamespace(
                IsValid=lambda: True, GetPath=lambda: "/World/ModSim/b"
            ),
        },
    )
    return result


@pytest.fixture
def connection_request(example_pack: RobotPack) -> ConnectionRequest:
    physical = example_pack.hardware_catalog.connector_types["fixed_face"].physical_connection
    assert physical is not None
    return ConnectionRequest(
        connection_id=ConnectionId("a_front_to_b_rear"),
        module_a=ModuleInstanceId("a"),
        link_a="base_link",
        connector_a=ConnectorInstanceId("a/front"),
        connector_a_local=Transform.from_translation((0.05, 0.0, 0.0)),
        module_b=ModuleInstanceId("b"),
        link_b="base_link",
        connector_b=ConnectorInstanceId("b/rear"),
        connector_b_local=Transform.from_rpy((-0.05, 0.0, 0.0), (0.0, 0.0, math.pi)),
        relative_transform=Transform.from_rpy((0.004, 0.0, 0.0), (0.0, 0.0, math.pi)),
        physical_connection=physical,
    )


def test_fixed_connections_and_removal_are_the_only_advertised_constraint_features(
    adapter: IsaacSimBackendAdapter,
) -> None:
    capabilities = adapter.capabilities()
    assert capabilities.supports_runtime_constraints
    assert capabilities.supports_constraint_removal
    from modsim_robotics_backend_isaacsim._native_bridge import bridge_available

    assert capabilities.supports_constraint_forces == bridge_available()
    assert capabilities.supports_constraint_torques == bridge_available()
    assert not capabilities.supports_contact_forces
    assert capabilities.supports_joint_commands


@pytest.mark.parametrize(
    "physical",
    [
        PhysicalConnectionSpec(constraint=PhysicalConstraintType.BALL),
        PhysicalConnectionSpec(constraint=PhysicalConstraintType.CUSTOM),
        PhysicalConnectionSpec(
            constraint=PhysicalConstraintType.HINGE,
            hinge=HingeConstraintSpec(axis=(0.0, 0.0, 1.0), anchor_separation_m=0.01),
        ),
        PhysicalConnectionSpec(
            constraint=PhysicalConstraintType.COMPLIANT,
            compliance=ComplianceSpec(translational_stiffness_n_per_m=1000.0),
        ),
    ],
    ids=["ball", "custom", "hinge", "compliant"],
)
def test_unsupported_connection_kinds_are_refused_without_loading_native_apis(
    adapter: IsaacSimBackendAdapter,
    connection_request: ConnectionRequest,
    physical: PhysicalConnectionSpec,
) -> None:
    outcome = adapter.create_physical_connection(
        replace(connection_request, physical_connection=physical)
    )
    assert not outcome.success
    assert outcome.handle is None
    assert outcome.detail and "fixed" in outcome.detail.lower()


@pytest.mark.parametrize("guard", ["fixed", "loop"])
def test_nominal_snap_refuses_fixed_or_already_connected_components_before_native_edits(
    adapter: IsaacSimBackendAdapter,
    connection_request: ConnectionRequest,
    monkeypatch: pytest.MonkeyPatch,
    guard: str,
) -> None:
    from modsim_robotics_backend_isaacsim import adapter as implementation

    if guard == "fixed":
        monkeypatch.setattr(adapter, "_fixed_modules", frozenset({connection_request.module_b}))
    else:
        monkeypatch.setattr(
            adapter,
            "_connection_requests",
            {ConstraintHandle("fixed:existing"): connection_request},
        )
        connection_request = replace(connection_request, snap_side="a")

    def forbidden_native(_name: str) -> None:
        raise AssertionError("A refused nominal snap must not edit native state")

    monkeypatch.setattr(
        implementation, "importlib", SimpleNamespace(import_module=forbidden_native)
    )
    outcome = adapter.create_physical_connection(replace(connection_request, snap_to_nominal=True))
    assert not outcome.success
    assert outcome.handle is None
    assert outcome.detail and guard in outcome.detail.lower()
    assert not adapter._constraints  # pyright: ignore[reportPrivateUsage]
    assert adapter._next_constraint == 0  # pyright: ignore[reportPrivateUsage]


@pytest.mark.parametrize("unknown", ["module", "link"])
def test_missing_body_handles_cannot_create_a_constraint(
    adapter: IsaacSimBackendAdapter, connection_request: ConnectionRequest, unknown: str
) -> None:
    invalid = (
        replace(connection_request, module_a=ModuleInstanceId("not_loaded"))
        if unknown == "module"
        else replace(connection_request, link_b="not_loaded")
    )
    outcome = adapter.create_physical_connection(invalid)
    assert not outcome.success
    assert outcome.handle is None
    assert outcome.detail


def test_a_body_cannot_be_fixed_to_itself(
    adapter: IsaacSimBackendAdapter, connection_request: ConnectionRequest
) -> None:
    outcome = adapter.create_physical_connection(
        replace(connection_request, module_b=connection_request.module_a)
    )
    assert not outcome.success
    assert outcome.handle is None
    assert outcome.detail and "itself" in outcome.detail.lower()


def test_an_existing_connection_id_cannot_claim_a_second_joint(
    adapter: IsaacSimBackendAdapter,
    connection_request: ConnectionRequest,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        adapter,
        "_constraints",
        {ConstraintHandle(f"fixed:{connection_request.connection_id}"): "/already_owned"},
    )
    outcome = adapter.create_physical_connection(connection_request)
    assert not outcome.success
    assert outcome.handle is None
    assert outcome.detail and "exists" in outcome.detail.lower()


def test_unknown_constraint_removal_reports_failure(adapter: IsaacSimBackendAdapter) -> None:
    assert adapter.remove_physical_connection(ConstraintHandle("not_owned")) is False


@pytest.mark.parametrize("closed", [False, True], ids=["unloaded", "closed"])
def test_constraint_changes_require_a_live_loaded_scene(
    adapter: IsaacSimBackendAdapter,
    connection_request: ConnectionRequest,
    monkeypatch: pytest.MonkeyPatch,
    closed: bool,
) -> None:
    monkeypatch.setattr(adapter, "_loaded", closed)
    monkeypatch.setattr(adapter, "_closed", closed)
    with pytest.raises(BackendError, match="Load an Isaac scene"):
        adapter.create_physical_connection(connection_request)
    with pytest.raises(BackendError, match="Load an Isaac scene"):
        adapter.remove_physical_connection(ConstraintHandle("not_owned"))


_NATIVE_DOCKING_TEST = r"""
import hashlib
import importlib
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
observer = None

def fingerprint():
    return {
        p.relative_to(pack_root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in pack_root.rglob("*") if p.is_file()
    }

def near_vector(actual, expected, tolerance=1e-5):
    assert len(actual) == len(expected)
    assert all(abs(float(a) - float(e)) < tolerance for a, e in zip(actual, expected)), (
        actual, expected
    )

before = fingerprint()
try:
    application.start()
    from modsim_robotics import RobotPackLoader, RuntimeSession
    from modsim_robotics.core.events import (
        AssemblyMerged, AssemblySplit, DockCommitted, DockFailed, UndockCommitted,
    )
    from modsim_robotics.core.ids import ConnectorInstanceId, ModuleInstanceId
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec
    from modsim_robotics.core.transforms import Transform
    from modsim_robotics.robot_packs.schema import AlignmentMode, DockingPolicySpec
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
    from pxr import PhysicsSchemaTools, UsdGeom, UsdPhysics

    stage = importlib.import_module("omni.usd").get_context().get_stage()
    physx = importlib.import_module("omni.physx").get_physx_interface()
    UsdGeom.Xform.Define(stage, "/World/Unrelated")
    native_events = []
    native_joints = {}

    def object_created(encoded_path, object_id, object_type):
        path = str(PhysicsSchemaTools.intToSdfPath(encoded_path))
        if "/World/ModSim/Connections/" in path:
            native_joints[path] = object_id
            native_events.append(("created", path, object_id, object_type,
                                  len(session.world.connections)))

    def object_destroyed(encoded_path, object_id, object_type):
        path = str(PhysicsSchemaTools.intToSdfPath(encoded_path))
        if "/World/ModSim/Connections/" in path:
            native_joints.pop(path, None)
            native_events.append(("destroyed", path, object_id, object_type,
                                  len(session.world.connections)))

    observer = physx.subscribe_object_changed_notifications(
        object_creation_fn=object_created,
        object_destruction_fn=object_destroyed,
        stop_callback_when_sim_stopped=False,
    )
    loaded = RobotPackLoader().load(pack_root)
    ids = tuple(ModuleInstanceId(name) for name in ("a", "b", "unrelated"))
    connector_a = ConnectorInstanceId("a/front")
    connector_b = ConnectorInstanceId("b/rear")
    dt = 1.0 / 240.0

    def new_session(*, third=False, rolled=False, nominal=False):
        source = loaded
        if nominal:
            connector_type = loaded.pack.hardware_catalog.connector_types["fixed_face"]
            connector_type = connector_type.model_copy(update={
                "docking_policy": DockingPolicySpec(alignment=AlignmentMode.NOMINAL),
            })
            catalog = loaded.pack.hardware_catalog.model_copy(update={
                "connector_types": {"fixed_face": connector_type},
            })
            source = loaded.with_pack(loaded.pack.model_copy(update={"hardware_catalog": catalog}))
        placements = [
            ModulePlacement(ids[0], "generic_cube", Transform.identity()),
            ModulePlacement(ids[1], "generic_cube", Transform.from_rpy(
                (0.104, 0.0, 0.0), (math.pi / 2 if rolled else 0.0, 0.0, 0.0))),
        ]
        if third:
            placements.append(ModulePlacement(
                ids[2], "generic_cube", Transform.from_translation((0.104, 0.16, 0.0))))
        adapter = IsaacSimBackendAdapter(application, gravity=(0.0, 0.0, 0.0), timestep_s=dt)
        return RuntimeSession.create(source, SceneSpec.of(placements), adapter), adapter

    def joint_prims():
        return [prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.FixedJoint)]

    def set_velocities(adapter, rows):
        for module_id in session.world.modules:
            velocity = rows.get(module_id, (0.0,) * 6)
            adapter.set_module_twist(
                module_id, linear_m_s=tuple(velocity[:3]), angular_rad_s=tuple(velocity[3:]))

    def commit_pair():
        assert not session.world.connections
        cursor = len(native_events)
        session.request_dock(connector_a, connector_b)
        events = session.step(0.0)
        assert [type(e) for e in events if isinstance(e, (DockCommitted, AssemblyMerged))] == [
            DockCommitted, AssemblyMerged,
        ], events
        assert len(session.world.connections) == 1
        assert session.world.assemblies.count == len(session.world.modules) - 1
        created = [event for event in native_events[cursor:] if event[0] == "created"]
        assert len(created) == 1 and created[0][4] == 0, created
        prims = joint_prims()
        assert len(prims) == 1
        path = str(prims[0].GetPath())
        assert path == created[0][1] and path in native_joints
        return next(iter(session.world.connections.values())), UsdPhysics.FixedJoint(prims[0])

    def release_pair(connection):
        cursor = len(native_events)
        session.request_undock(connection.id)
        events = session.step(0.0)
        assert [type(e) for e in events if isinstance(e, (UndockCommitted, AssemblySplit))] == [
            UndockCommitted, AssemblySplit,
        ], events
        destroyed = [event for event in native_events[cursor:] if event[0] == "destroyed"]
        assert len(destroyed) == 1 and destroyed[0][4] == 1, destroyed
        assert not session.world.connections and not native_joints and not joint_prims()
        assert session.world.assemblies.count == len(session.world.modules)

    def relative_pose(connection):
        a = session.world.connector(connection.connector_a).world_pose
        b = session.world.connector(connection.connector_b).world_pose
        return b.relative_to(a)

    # An asymmetric mating roll and a measured 4 mm gap expose frame mistakes
    # hidden by coincident, axis-aligned connectors.
    session, adapter = new_session(third=True, rolled=True)
    assert session.world.time_s == 0.0
    connection, joint = commit_pair()
    assert session.world.time_s == 0.0, "Docking must not hide a physics step"
    assert joint.GetCollisionEnabledAttr().Get() is False
    assert joint.GetExcludeFromArticulationAttr().Get() is True
    assert list(joint.GetBody0Rel().GetTargets()) == [
        stage.GetPrimAtPath(session.handles.bodies[(ids[0], "base_link")]).GetPath()]
    assert list(joint.GetBody1Rel().GetTargets()) == [
        stage.GetPrimAtPath(session.handles.bodies[(ids[1], "base_link")]).GetPath()]
    world_frames = []
    for module_id, position, rotation in (
        (ids[0], joint.GetLocalPos0Attr().Get(), joint.GetLocalRot0Attr().Get()),
        (ids[1], joint.GetLocalPos1Attr().Get(), joint.GetLocalRot1Attr().Get()),
    ):
        imaginary = rotation.GetImaginary()
        local = Transform(
            tuple(float(value) for value in position),
            (float(rotation.GetReal()), *(float(value) for value in imaginary)),
        )
        world_frames.append(session.world.modules[module_id].pose.compose(local))
    assert world_frames[0].is_close(
        world_frames[1], position_tolerance_m=1e-6, orientation_tolerance_rad=1e-5)
    assert relative_pose(connection).is_close(
        connection.relative_transform, position_tolerance_m=1e-6, orientation_tolerance_rad=1e-5)

    # Only the joined pair is collision-disabled. A force drives the rigid
    # assembly into an unrelated third cube, which must respond to contact.
    third_before = session.world.modules[ids[2]].pose.translation
    first_before = session.world.modules[ids[0]].pose.translation
    adapter.apply_module_wrench(ids[1], force_n=(0.0, 10.0, 0.0))
    adapter.apply_module_wrench(ids[0], torque_nm=(0.0, 0.0, 0.02))
    for _ in range(120):
        session.step(dt, process_connectors=False)
        assert relative_pose(connection).is_close(
            connection.relative_transform,
            position_tolerance_m=0.002, orientation_tolerance_rad=0.02,
        ), "The native fixed joint did not preserve the committed mating pose"
    assert math.dist(session.world.modules[ids[0]].pose.translation, first_before) > 0.02
    assert session.world.modules[ids[2]].pose.translation[1] > third_before[1] + 0.01, (
        "The unrelated cube did not collide with the docked assembly"
    )
    held_relative = relative_pose(connection)
    adapter.clear_wrenches()
    release_pair(connection)
    distance_before = math.dist(
        session.world.modules[ids[0]].pose.translation,
        session.world.modules[ids[1]].pose.translation,
    )
    set_velocities(adapter, {
        ids[0]: (-0.4, 0.0, 0.0, 0.0, 0.0, 0.0),
        ids[1]: (0.4, 0.0, 0.0, 0.0, 0.0, 0.0),
    })
    for _ in range(60):
        session.step(dt)
    distance_after = math.dist(
        session.world.modules[ids[0]].pose.translation,
        session.world.modules[ids[1]].pose.translation,
    )
    assert distance_after > distance_before + 0.05, "Released modules remained constrained"
    session.shutdown()
    session = None
    assert not native_joints and not stage.GetPrimAtPath("/World/ModSim")
    assert stage.GetPrimAtPath("/World/Unrelated")

    # Removing a joint restores collisions between its former operands. Cubes
    # driven toward each other must contact instead of passing through.
    session, adapter = new_session()
    connection, joint = commit_pair()
    release_pair(connection)
    set_velocities(adapter, {
        ids[0]: (0.2, 0.0, 0.0, 0.0, 0.0, 0.0),
        ids[1]: (-0.2, 0.0, 0.0, 0.0, 0.0, 0.0),
    })
    for _ in range(120):
        session.step(dt)
    a_x = session.world.modules[ids[0]].pose.translation[0]
    b_x = session.world.modules[ids[1]].pose.translation[0]
    assert b_x - a_x > 0.095, "Formerly docked cubes lost their collision response"
    session.shutdown()
    session = None

    # A USD joint alone is insufficient evidence. Disable only the adapter's
    # native observer; the independent test observer still sees creation and
    # rollback. The semantic connection must never commit without confirmation.
    session, adapter = new_session()
    assert adapter._object_subscription is not None
    physx.unsubscribe_object_change_notifications(adapter._object_subscription)
    adapter._object_subscription = None
    cursor = len(native_events)
    session.request_dock(connector_a, connector_b)
    events = session.step(0.0)
    failures = [event for event in events if isinstance(event, DockFailed)]
    assert len(failures) == 1 and failures[0].reason.value == "backend_refused", events
    assert not any(isinstance(event, DockCommitted) for event in events)
    assert not session.world.connections and session.world.assemblies.count == 2
    assert not native_joints and not joint_prims()
    attempt = native_events[cursor:]
    assert [event[0] for event in attempt] == ["created", "destroyed"], attempt
    assert attempt[0][2] == attempt[1][2]
    assert all(event[4] == 0 for event in attempt)
    session.shutdown()
    session = None

    # A nominal commit removes the accepted 4 mm gap without advancing time.
    # The confirmed native joint then retains its identity through a solver step.
    session, adapter = new_session(nominal=True)
    initial = {module_id: module.pose for module_id, module in session.world.modules.items()}
    cursor = len(native_events)
    connection, joint = commit_pair()
    assert session.world.time_s == 0.0
    assert session.world.modules[ids[0]].pose.is_close(initial[ids[0]])
    # The commit follows ingestion in RuntimeSession.step. Observe the native
    # snap now, then ingest a fresh snapshot without taking a physics step.
    native = adapter.snapshot()
    near_vector(native.link_states[ids[1]]["base_link"].pose.translation, (0.1, 0.0, 0.0))
    session.step(0.0)
    assert session.world.time_s == 0.0
    near_vector(session.world.modules[ids[1]].pose.translation, (0.1, 0.0, 0.0))
    assert not session.world.modules[ids[1]].pose.is_close(initial[ids[1]])
    nominal = Transform.from_rpy((0.0, 0.0, 0.0), (0.0, 0.0, math.pi))
    assert relative_pose(connection).is_close(
        nominal, position_tolerance_m=1e-6, orientation_tolerance_rad=1e-5)
    assert connection.relative_transform.is_close(nominal)
    path = str(joint.GetPath())
    native_id = native_joints[path]
    assert [event[0] for event in native_events[cursor:]] == ["created"]
    session.step(dt, process_connectors=False)
    assert session.world.time_s == dt
    assert native_joints[path] == native_id and len(joint_prims()) == 1
    assert relative_pose(connection).is_close(
        nominal, position_tolerance_m=1e-5, orientation_tolerance_rad=1e-5)
    assert fingerprint() == before, "Nominal docking changed the source Robot Pack"
    release_pair(connection)
    session.shutdown()
    session = None
    assert not native_joints and not stage.GetPrimAtPath("/World/ModSim")
    assert stage.GetPrimAtPath("/World/Unrelated")
    assert fingerprint() == before, "Runtime docking changed the source Robot Pack"
    print("DOCKING_METRICS " + json.dumps({
        "held_translation_m": held_relative.translation,
        "released_distance_before_m": distance_before,
        "released_distance_after_m": distance_after,
        "collision_restored_separation_m": b_x - a_x,
        "native_joint_creations": sum(event[0] == "created" for event in native_events),
        "native_joint_destructions": sum(event[0] == "destroyed" for event in native_events),
    }), flush=True)
    report_path.write_text(json.dumps({"verified": True, "scenarios": 4}), encoding="utf-8")
except BaseException:
    traceback.print_exc()
finally:
    if session is not None:
        session.shutdown()
    if observer is not None:
        physx.unsubscribe_object_change_notifications(observer)
    application.close()
"""


@pytest.mark.isaacsim
def test_real_fixed_docking_is_confirmed_holds_releases_and_restores_collisions(
    example_pack_dir: Path, tmp_path: Path
) -> None:
    assert run_native_report(
        _NATIVE_DOCKING_TEST,
        tmp_path,
        example_pack_dir,
        report_name="docking-completed.json",
        log_name="native-docking.log",
    ) == {"verified": True, "scenarios": 4}
