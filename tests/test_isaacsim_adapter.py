"""Validate the Isaac adapter boundary and opt-in measured PhysX execution."""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import textwrap
from pathlib import Path
from types import SimpleNamespace

import pytest

from modsim_robotics.backends.base import BackendAdapter, BackendError, ConnectionRequest
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    ConstraintHandle,
    ModuleInstanceId,
)
from modsim_robotics.core.scene import SceneSpec, WorldSettings
from modsim_robotics.core.transforms import Transform
from modsim_robotics.robot_packs import RobotPack, RobotPackLoader
from modsim_robotics.robot_packs.schema import (
    AssetCatalogKind,
    BackendMapping,
    ControlMode,
    ModuleBackendMapping,
)
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.application import (
    IsaacSimApplication,
    IsaacSimApplicationError,
)
from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV


@pytest.fixture
def adapter(monkeypatch: pytest.MonkeyPatch) -> IsaacSimBackendAdapter:
    application = IsaacSimApplication()
    monkeypatch.setattr(application, "require_running", lambda: None)
    return IsaacSimBackendAdapter(application)


def _scene() -> SceneSpec:
    return SceneSpec.grid("generic_cube", 1, spacing_m=0.2)


def test_importing_the_adapter_does_not_import_simulator_or_desktop_modules() -> None:
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
    child = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; from modsim_robotics_backend_isaacsim.adapter import "
            "IsaacSimBackendAdapter; assert not any(n.split('.')[0] in "
            "{'isaacsim','omni','pxr','mujoco','PySide6','modsim_robotics_studio'} "
            "for n in sys.modules)",
        ],
        env=environment,
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    assert child.returncode == 0, child.stderr


def test_adapter_matches_the_contract_and_advertises_only_supported_features(
    adapter: IsaacSimBackendAdapter,
) -> None:
    assert isinstance(adapter, BackendAdapter)
    capabilities = adapter.capabilities()
    assert capabilities.name == "isaacsim"
    assert capabilities.supports_runtime_constraints
    assert capabilities.supports_constraint_removal
    assert not capabilities.supports_constraint_forces
    assert not capabilities.supports_contact_forces
    assert capabilities.supports_joint_commands
    assert capabilities.supports_module_pose_write
    assert capabilities.supports_gravity
    assert capabilities.supports_ground_plane
    assert capabilities.supports_contact_dynamics
    assert not capabilities.supports_external_viewer
    assert capabilities.supported_joint_control_modes == frozenset({ControlMode.EFFORT})


def test_registry_capabilities_are_static_and_match_the_isaac_adapter(
    adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> None:
    from modsim_robotics.backends.registry import BackendEntry, backend_capabilities

    def forbidden_factory(_entry: BackendEntry) -> None:
        raise AssertionError("capability lookup constructed an adapter")

    monkeypatch.setattr(BackendEntry, "factory", forbidden_factory)
    assert backend_capabilities("isaacsim") == adapter.capabilities()


@pytest.mark.parametrize("overrides", [False, True])
def test_load_resolves_scene_world_settings_before_native_imports(
    example_pack: RobotPack,
    example_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
    overrides: bool,
) -> None:
    from modsim_robotics_backend_isaacsim import adapter as adapter_module

    application = IsaacSimApplication()
    monkeypatch.setattr(application, "require_running", lambda: None)
    adapter = (
        IsaacSimBackendAdapter(
            application,
            gravity=(0.0, 0.0, 0.0),
            timestep_s=0.002,
            ground=False,
            ground_height_m=0.0,
        )
        if overrides
        else IsaacSimBackendAdapter(application)
    )
    scene = _scene().with_world(
        WorldSettings(
            gravity_m_s2=(0.0, 0.0, -3.0),
            timestep_s=0.001,
            ground=True,
            ground_height_m=0.25,
        )
    )

    def stop_before_native_load(_name: str) -> None:
        raise ImportError("test stopped at native boundary")

    monkeypatch.setattr(adapter_module.importlib, "import_module", stop_before_native_load)
    with pytest.raises(BackendError, match="test stopped at native boundary"):
        adapter.load(example_pack, scene, root=example_pack_dir)
    assert adapter._gravity == (  # pyright: ignore[reportPrivateUsage]
        (0.0, 0.0, 0.0) if overrides else (0.0, 0.0, -3.0)
    )
    assert adapter._timestep_s == (0.002 if overrides else 0.001)  # pyright: ignore[reportPrivateUsage]
    assert adapter._ground is (not overrides)  # pyright: ignore[reportPrivateUsage]
    assert adapter._ground_height_m == (0.0 if overrides else 0.25)  # pyright: ignore[reportPrivateUsage]
    assert not application.is_running()


def test_sampling_requires_a_loaded_scene_and_shutdown_is_idempotent(
    adapter: IsaacSimBackendAdapter,
) -> None:
    with pytest.raises(BackendError, match="before sampling"):
        adapter.snapshot()
    adapter.shutdown()
    adapter.shutdown()
    with pytest.raises(BackendError, match="before sampling"):
        adapter.snapshot()


class _PhysicsSimulation:
    """Record the native simulation boundary without importing Isaac."""

    def __init__(self) -> None:
        self.calls: list[tuple[str, float | None, float | None]] = []

    def simulate(self, interval: float, current_time: float) -> None:
        self.calls.append(("simulate", interval, current_time))

    def fetch_results(self) -> None:
        self.calls.append(("fetch", None, None))


@pytest.fixture
def loaded_physics(
    adapter: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> tuple[IsaacSimBackendAdapter, _PhysicsSimulation]:
    simulation = _PhysicsSimulation()
    monkeypatch.setattr(adapter, "_loaded", True)
    monkeypatch.setattr(adapter, "_simulation", simulation)
    return adapter, simulation


def test_step_requires_a_loaded_scene_and_rejects_a_closed_adapter(
    adapter: IsaacSimBackendAdapter,
) -> None:
    with pytest.raises(BackendError, match="Load an Isaac scene"):
        adapter.step(0.01)
    adapter.shutdown()
    with pytest.raises(BackendError, match="Load an Isaac scene"):
        adapter.step(0.01)


@pytest.mark.parametrize("interval", [-0.01, math.inf, -math.inf, math.nan, True, False])
def test_invalid_step_intervals_do_not_reach_the_solver(
    loaded_physics: tuple[IsaacSimBackendAdapter, _PhysicsSimulation], interval: float
) -> None:
    adapter, simulation = loaded_physics
    with pytest.raises(BackendError, match="finite and nonnegative"):
        adapter.step(interval)
    assert not simulation.calls
    assert adapter._time_s == 0.0  # pyright: ignore[reportPrivateUsage]


def test_zero_step_does_not_advance_or_fetch_physics(
    loaded_physics: tuple[IsaacSimBackendAdapter, _PhysicsSimulation],
) -> None:
    adapter, simulation = loaded_physics
    adapter.step(0.0)
    assert not simulation.calls
    assert adapter._time_s == 0.0  # pyright: ignore[reportPrivateUsage]


def test_step_uses_whole_fixed_intervals_and_fetches_each_result(
    loaded_physics: tuple[IsaacSimBackendAdapter, _PhysicsSimulation],
) -> None:
    adapter, simulation = loaded_physics
    solver_dt = 1.0 / 240.0
    # A positive substep still advances once; halfway rounds up, and an
    # ordinary nonmultiple rounds to the nearest fixed interval.
    adapter.step(0.1 * solver_dt)
    adapter.step(2.5 * solver_dt)
    adapter.step(2.4 * solver_dt)
    assert simulation.calls == [
        event
        for index in range(6)
        for event in (
            ("simulate", solver_dt, index * solver_dt),
            ("fetch", None, None),
        )
    ]
    assert adapter._time_s == 6 * solver_dt  # pyright: ignore[reportPrivateUsage]


def test_a_playing_timeline_cannot_compete_with_modsim_for_physics_steps(
    loaded_physics: tuple[IsaacSimBackendAdapter, _PhysicsSimulation],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    adapter, simulation = loaded_physics
    monkeypatch.setattr(adapter, "_timeline", SimpleNamespace(is_playing=lambda: True))
    with pytest.raises(BackendError, match="timeline stopped"):
        adapter.step(0.01)
    with pytest.raises(BackendError, match="timeline stopped"):
        adapter.snapshot()
    assert not simulation.calls


def test_finite_interval_that_overflows_the_step_count_is_rejected(
    loaded_physics: tuple[IsaacSimBackendAdapter, _PhysicsSimulation],
) -> None:
    adapter, simulation = loaded_physics
    with pytest.raises(BackendError, match="too large"):
        adapter.step(sys.float_info.max)
    assert not simulation.calls


@pytest.mark.parametrize("timestep", [0.0, -0.01, math.inf, math.nan, True])
def test_constructor_rejects_invalid_solver_intervals(timestep: float) -> None:
    with pytest.raises(ValueError, match="timestep_s"):
        IsaacSimBackendAdapter(IsaacSimApplication(), timestep_s=timestep)


@pytest.mark.parametrize("component", [math.inf, -math.inf, math.nan, True])
def test_constructor_rejects_nonfinite_or_boolean_gravity(component: float) -> None:
    with pytest.raises(ValueError, match="gravity"):
        IsaacSimBackendAdapter(IsaacSimApplication(), gravity=(0.0, 0.0, component))


@pytest.mark.parametrize("height", [math.inf, -math.inf, math.nan, True])
def test_constructor_rejects_invalid_ground_height(height: float) -> None:
    with pytest.raises(ValueError, match="ground_height_m"):
        IsaacSimBackendAdapter(IsaacSimApplication(), ground=True, ground_height_m=height)


@pytest.mark.parametrize("profile", [None, "smores_ep"])
def test_contact_profile_selection_does_not_start_the_native_application(
    profile: str | None,
) -> None:
    application = IsaacSimApplication()
    adapter = IsaacSimBackendAdapter(application, contact_profile=profile)
    assert not application.is_running()
    with pytest.raises(IsaacSimApplicationError, match="before updating"):
        adapter.snapshot()


@pytest.mark.parametrize("profile", ["", "smores", "unknown"])
def test_unknown_contact_profiles_are_rejected_before_native_startup(profile: str) -> None:
    with pytest.raises(ValueError, match="contact_profile"):
        IsaacSimBackendAdapter(IsaacSimApplication(), contact_profile=profile)


def test_incompatible_contact_profile_is_refused_before_native_import_or_asset_changes(
    monkeypatch: pytest.MonkeyPatch,
    example_pack: RobotPack,
    example_pack_dir: Path,
) -> None:
    from modsim_robotics_backend_isaacsim import adapter as adapter_module

    application = IsaacSimApplication()
    monkeypatch.setattr(application, "require_running", lambda: None)
    adapter = IsaacSimBackendAdapter(application, contact_profile="smores_ep")
    before = {path: path.read_bytes() for path in example_pack_dir.rglob("*") if path.is_file()}

    def unexpected_native_import(name: str) -> None:
        raise AssertionError(f"Preflight must not import native module {name}")

    monkeypatch.setattr(
        adapter_module, "importlib", SimpleNamespace(import_module=unexpected_native_import)
    )
    with pytest.raises(BackendError, match="five-link SMORES-EP model"):
        adapter.load(example_pack, _scene(), root=example_pack_dir)
    assert {
        path: path.read_bytes() for path in example_pack_dir.rglob("*") if path.is_file()
    } == before
    assert not application.is_running()


def test_constraint_methods_cannot_claim_a_physical_connection(
    adapter: IsaacSimBackendAdapter, example_pack: RobotPack, monkeypatch: pytest.MonkeyPatch
) -> None:
    physical = example_pack.hardware_catalog.connector_types["fixed_face"].physical_connection
    assert physical is not None
    request = ConnectionRequest(
        connection_id=ConnectionId("test_connection"),
        module_a=ModuleInstanceId("a"),
        link_a="base_link",
        connector_a=ConnectorInstanceId("a/front"),
        connector_a_local=Transform.identity(),
        module_b=ModuleInstanceId("b"),
        link_b="base_link",
        connector_b=ConnectorInstanceId("b/rear"),
        connector_b_local=Transform.identity(),
        relative_transform=Transform.identity(),
        physical_connection=physical,
    )
    monkeypatch.setattr(adapter, "_loaded", True)
    outcome = adapter.create_physical_connection(request)
    assert outcome.success is False
    assert outcome.handle is None
    assert outcome.detail
    assert adapter.remove_physical_connection(ConstraintHandle("not_owned")) is False


def test_load_requires_a_pack_root_before_importing_native_modules(
    adapter: IsaacSimBackendAdapter, example_pack: RobotPack
) -> None:
    with pytest.raises(BackendError, match="root directory"):
        adapter.load(example_pack, _scene())


def test_closed_adapter_cannot_load_a_scene(
    adapter: IsaacSimBackendAdapter, example_pack: RobotPack, example_pack_dir: Path
) -> None:
    adapter.shutdown()
    with pytest.raises(BackendError, match="fresh Isaac adapter"):
        adapter.load(example_pack, _scene(), root=example_pack_dir)


@pytest.mark.parametrize(
    "contents",
    [
        "<robot>",
        '<robot name="bad"><link name="base_link"/><link name="other"/></robot>',
        '<robot name="bad"><link name="base_link"/><joint name="fixed" type="fixed"/></robot>',
        '<robot name="bad"><link name="wrong_root"/></robot>',
    ],
    ids=["invalid-xml", "multiple-links", "source-joint", "wrong-root-link"],
)
def test_unsupported_source_is_rejected_before_native_import(
    adapter: IsaacSimBackendAdapter, copied_pack: Path, contents: str
) -> None:
    asset = copied_pack / "assets/urdf/generic_cube.urdf"
    asset.write_text(contents, encoding="utf-8")
    pack = RobotPackLoader().load(copied_pack).pack
    with pytest.raises(BackendError):
        adapter.load(pack, _scene(), root=copied_pack)


def test_missing_source_is_rejected_before_native_import(
    adapter: IsaacSimBackendAdapter, copied_pack: Path
) -> None:
    pack = RobotPackLoader().load(copied_pack).pack
    (copied_pack / "assets/urdf/generic_cube.urdf").unlink()
    with pytest.raises(BackendError, match="Could not read"):
        adapter.load(pack, _scene(), root=copied_pack)


def test_asset_cannot_escape_the_pack_through_a_symlink(
    adapter: IsaacSimBackendAdapter, copied_pack: Path, tmp_path: Path
) -> None:
    pack = RobotPackLoader().load(copied_pack).pack
    asset = copied_pack / "assets/urdf/generic_cube.urdf"
    outside = tmp_path / "outside.urdf"
    outside.write_bytes(asset.read_bytes())
    asset.unlink()
    asset.symlink_to(outside)
    with pytest.raises(BackendError, match="symlinks inside the Robot Pack"):
        adapter.load(pack, _scene(), root=copied_pack)


def test_named_connector_frames_are_not_silently_approximated(
    adapter: IsaacSimBackendAdapter, example_pack: RobotPack, example_pack_dir: Path
) -> None:
    module = example_pack.hardware_catalog.module_types["generic_cube"]
    connector = module.connectors[0].model_copy(update={"frame": "native", "local_pose": None})
    module = module.model_copy(update={"connectors": (connector,)})
    catalog = example_pack.hardware_catalog.model_copy(update={"module_types": {module.id: module}})
    pack = example_pack.model_copy(update={"hardware_catalog": catalog})
    with pytest.raises(BackendError, match="numeric connector frames"):
        adapter.load(pack, _scene(), root=example_pack_dir)


def test_explicit_native_usd_mapping_is_not_silently_ignored(
    adapter: IsaacSimBackendAdapter, example_pack: RobotPack, example_pack_dir: Path
) -> None:
    mapping = BackendMapping(
        schema_version="0.1",
        backend="isaacsim",
        asset_catalog=AssetCatalogKind.ISAAC_USD,
        module_types={"generic_cube": ModuleBackendMapping()},
    )
    pack = example_pack.model_copy(
        update={"backend_mappings": {**example_pack.backend_mappings, "isaacsim": mapping}}
    )
    with pytest.raises(BackendError, match="URDF assets, not native USD"):
        adapter.load(pack, _scene(), root=example_pack_dir)


_NATIVE_LOAD_TEST = r"""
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

def fingerprint():
    return {
        p.relative_to(pack_root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in pack_root.rglob("*") if p.is_file()
    }

def near_vector(actual, expected, tolerance=1e-6):
    assert len(actual) == len(expected)
    assert all(abs(float(a) - float(e)) < tolerance for a, e in zip(actual, expected)), (
        actual, expected
    )

before = fingerprint()
try:
    application.start()
    from modsim_robotics import RobotPackLoader, RuntimeSession
    from modsim_robotics.backends.base import BackendError
    from modsim_robotics.core.ids import ConnectorInstanceId, ModuleInstanceId
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec
    from modsim_robotics.core.transforms import Transform
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = importlib.import_module("omni.usd").get_context().get_stage()
    UsdGeom.Xform.Define(stage, "/World/Unrelated")
    loaded = RobotPackLoader().load(pack_root)
    poses = (
        Transform.from_rpy((1.0, 2.0, 3.0), (0.0, 0.0, math.pi / 2)),
        Transform.from_translation((-1.0, 0.0, 0.5)),
    )
    ids = (ModuleInstanceId("cube_a"), ModuleInstanceId("cube_b"))
    scene = SceneSpec.of(
        ModulePlacement(instance_id, "generic_cube", pose)
        for instance_id, pose in zip(ids, poses)
    )
    adapter = IsaacSimBackendAdapter(application)
    session = RuntimeSession.create(loaded, scene, adapter)
    assert not importlib.import_module("omni.timeline").get_timeline_interface().is_playing()
    assert len(session.world.modules) == 2
    assert session.world.time_s == 0.0
    paths = [session.handles.bodies[(instance_id, "base_link")] for instance_id in ids]
    assert len(set(paths)) == 2
    for instance_id, pose, path in zip(ids, poses, paths):
        measured = session.world.modules[instance_id].pose
        near_vector(measured.translation, pose.translation)
        assert abs(abs(sum(a*b for a,b in zip(measured.rotation, pose.rotation))) - 1) < 1e-6
        near_vector(session.world.modules[instance_id].linear_velocity_m_s, (0, 0, 0))
        near_vector(session.world.modules[instance_id].angular_velocity_rad_s, (0, 0, 0))
        body = stage.GetPrimAtPath(path)
        assert body and body.HasAPI(UsdPhysics.RigidBodyAPI)
        assert not UsdPhysics.RigidBodyAPI(body).GetKinematicEnabledAttr().Get()
        mass = UsdPhysics.MassAPI(body)
        assert abs(float(mass.GetMassAttr().Get()) - 1.0) < 1e-6
        near_vector(mass.GetDiagonalInertiaAttr().Get(), (0.001666667,) * 3, 1e-7)
        collision_prims = [
            prim for prim in Usd.PrimRange(body) if prim.HasAPI(UsdPhysics.CollisionAPI)
        ]
        assert collision_prims
        assert all(UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is not False
                   for prim in collision_prims)
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy"])
        near_vector(bounds.ComputeWorldBound(body).ComputeAlignedRange().GetSize(), (0.1,) * 3)
    near_vector(
        session.world.connector(ConnectorInstanceId("cube_a/front")).world_pose.translation,
        (1.0, 2.05, 3.0),
    )
    assert all(connector.resolved for connector in session.world.connectors.values())
    assert not session.world.connections

    session.shutdown()
    session = None
    assert all(not stage.GetPrimAtPath(path) for path in paths)
    assert stage.GetPrimAtPath("/World/Unrelated")
    try:
        adapter.snapshot()
    except BackendError:
        pass
    else:
        raise AssertionError("Closed adapter returned a snapshot")
    assert fingerprint() == before, "URDF conversion changed the Robot Pack"
    report_path.write_text(json.dumps({"verified": True, "modules": 2}), encoding="utf-8")
except BaseException:
    traceback.print_exc()
finally:
    if session is not None:
        session.shutdown()
    application.close()
"""


_NATIVE_PHYSICS_TEST = r"""
import hashlib
import importlib
import json
import math
import shutil
import sys
import traceback
import xml.etree.ElementTree as ET
from pathlib import Path

pack_root, report_path = map(Path, sys.argv[1:])
sys.argv = [sys.argv[0]]

from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

application = IsaacSimApplication()
session = None

def fingerprint(root):
    return {
        p.relative_to(root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in root.rglob("*") if p.is_file()
    }

def near_vector(actual, expected, tolerance=1e-6):
    assert len(actual) == len(expected)
    assert all(abs(float(a) - float(e)) < tolerance for a, e in zip(actual, expected)), (
        actual, expected
    )

def near_rotation(actual, expected, tolerance=1e-6):
    assert abs(sum(component * component for component in actual) - 1.0) < tolerance
    assert abs(abs(sum(a * e for a, e in zip(actual, expected))) - 1.0) < tolerance, (
        actual, expected
    )

before = fingerprint(pack_root)
try:
    application.start()
    import numpy as np
    from modsim_robotics import RobotPackLoader, RuntimeSession
    from modsim_robotics.core.ids import ConnectorInstanceId, ModuleInstanceId
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec
    from modsim_robotics.core.transforms import Transform, quat_from_axis_angle, quat_multiply
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
    from pxr import PhysxSchema, UsdGeom

    stage = importlib.import_module("omni.usd").get_context().get_stage()
    UsdGeom.Xform.Define(stage, "/World/Unrelated")
    instance_id = ModuleInstanceId("cube")
    solver_dt = 1.0 / 240.0

    def new_session(root, pose, **settings):
        loaded = RobotPackLoader().load(root)
        scene = SceneSpec.of([ModulePlacement(instance_id, "generic_cube", pose)])
        adapter = IsaacSimBackendAdapter(application, timestep_s=solver_dt, **settings)
        session = RuntimeSession.create(loaded, scene, adapter)
        assert session.world.time_s == 0.0
        assert adapter.snapshot().time_s == 0.0
        return session, adapter

    def body(snapshot):
        state = snapshot.body(instance_id, "base_link")
        assert state is not None
        return state

    def assert_released():
        assert not stage.GetPrimAtPath("/World/ModSim")
        assert stage.GetPrimAtPath("/World/Unrelated")

    # Rendering/application updates must not secretly run the physics timeline.
    initial_pose = Transform.from_rpy((0.2, -0.3, 1.0), (0.0, 0.0, math.pi / 2))
    session, adapter = new_session(pack_root, initial_pose)
    for _ in range(3):
        application.update()
    initial = adapter.snapshot()
    assert initial.time_s == 0.0
    near_vector(body(initial).pose.translation, initial_pose.translation)
    near_vector(body(initial).linear_velocity_m_s, (0.0, 0.0, 0.0))
    near_rotation(body(initial).pose.rotation, initial_pose.rotation)
    session.step(0.0, process_connectors=False)
    assert session.world.time_s == 0.0

    # Measure free fall through RuntimeSession, not by observing an authored USD
    # transform. Semi-implicit integration permits an O(g*t*dt) position error.
    for _ in range(24):
        session.step(solver_dt, process_connectors=False)
    falling = adapter.snapshot()
    elapsed = 24 * solver_dt
    assert abs(falling.time_s - elapsed) < 1e-12
    assert session.world.time_s == falling.time_s
    near_vector(body(falling).pose.translation[:2], initial_pose.translation[:2])
    assert abs(body(falling).pose.translation[2] - (1.0 - 0.5 * 9.81 * elapsed**2)) < 0.005
    near_vector(body(falling).linear_velocity_m_s, (0.0, 0.0, -9.81 * elapsed), 0.001)
    near_vector(body(falling).angular_velocity_rad_s, (0.0, 0.0, 0.0))
    near_rotation(body(falling).pose.rotation, initial_pose.rotation)
    assert not falling.joint_states and not falling.constraint_forces_n
    near_vector(session.world.modules[instance_id].pose.translation, body(falling).pose.translation)
    near_vector(
        session.world.connector(ConnectorInstanceId("cube/front")).world_pose.translation,
        body(falling).pose.apply_point((0.05, 0.0, 0.0)),
    )
    for _ in range(3):
        application.update()
    after_updates = adapter.snapshot()
    assert after_updates.time_s == falling.time_s
    near_vector(body(after_updates).pose.translation, body(falling).pose.translation)
    near_vector(body(after_updates).linear_velocity_m_s, body(falling).linear_velocity_m_s)
    session.shutdown()
    session = None
    assert_released()

    # An explicit raised ground plane stops the 10 cm cube at its half-height.
    session, adapter = new_session(
        pack_root, Transform.from_translation((0.0, 0.0, 1.0)),
        ground=True, ground_height_m=0.2,
    )
    for _ in range(480):
        session.step(solver_dt, process_connectors=False)
    resting = adapter.snapshot()
    assert abs(resting.time_s - 2.0) < 1e-12
    assert abs(body(resting).pose.translation[2] - 0.25) < 0.01
    assert math.dist(body(resting).linear_velocity_m_s, (0.0, 0.0, 0.0)) < 0.03
    session.shutdown()
    session = None
    assert_released()

    # A rotated, stationary body must not acquire gravity or quaternion drift
    # when zero gravity is selected.
    stationary_pose = Transform.from_rpy((0.2, -0.3, 1.0), (0.2, -0.3, 0.4))
    session, adapter = new_session(pack_root, stationary_pose, gravity=(0.0, 0.0, 0.0))
    for _ in range(120):
        session.step(solver_dt, process_connectors=False)
    stationary = adapter.snapshot()
    assert abs(stationary.time_s - 0.5) < 1e-12
    near_vector(body(stationary).pose.translation, stationary_pose.translation)
    near_rotation(body(stationary).pose.rotation, stationary_pose.rotation)
    near_vector(body(stationary).linear_velocity_m_s, (0.0, 0.0, 0.0))
    near_vector(body(stationary).angular_velocity_rad_s, (0.0, 0.0, 0.0))
    session.shutdown()
    session = None
    assert_released()

    # A copied URDF with an offset COM distinguishes the link-origin velocity
    # required by ModSim from PhysX's world COM velocity. Native tensor writes
    # are test setup only; the adapter advertises no public velocity setter.
    offset_root = report_path.parent / "offset-pack"
    shutil.copytree(pack_root, offset_root)
    urdf_path = offset_root / "assets/urdf/generic_cube.urdf"
    tree = ET.parse(urdf_path)
    origin = tree.getroot().find("./link/inertial/origin")
    assert origin is not None
    origin.set("xyz", "0.02 0 0")
    tree.write(urdf_path, encoding="utf-8", xml_declaration=True)
    offset_before = fingerprint(offset_root)
    session, adapter = new_session(offset_root, initial_pose, gravity=(0.0, 0.0, 0.0))
    native_body = stage.GetPrimAtPath(session.handles.bodies[(instance_id, "base_link")])
    rigid_body = PhysxSchema.PhysxRigidBodyAPI.Apply(native_body)
    rigid_body.CreateLinearDampingAttr(0.0)
    rigid_body.CreateAngularDampingAttr(0.0)
    application.update()
    assert adapter.snapshot().time_s == 0.0
    # Flush this test-only USD dynamics edit before injecting tensor velocities;
    # the native scene reparse would otherwise replace the just-written state.
    session.step(solver_dt, process_connectors=False)
    near_vector(adapter._body_view.get_coms()[0, :3], (0.02, 0.0, 0.0))
    velocity_com = (0.2, -0.3, 0.4)
    angular = (0.5, -0.75, 1.25)
    adapter._body_view.set_velocities(
        np.array([(*velocity_com, *angular)], dtype=np.float32),
        np.array([0], dtype=np.uint32),
    )
    adapter._body_view.wake_up()
    moving = adapter.snapshot()
    near_vector(body(moving).angular_velocity_rad_s, angular)
    near_vector(body(moving).linear_velocity_m_s, (0.225, -0.3, 0.39))
    session.world.ingest(moving)
    near_vector(
        body(moving).velocity_at(
            session.world.connector(ConnectorInstanceId("cube/front")).world_pose.translation
        ),
        (0.1625, -0.3, 0.415),
    )
    com_before = body(moving).pose.apply_point((0.02, 0.0, 0.0))
    for _ in range(24):
        session.step(solver_dt, process_connectors=False)
    moved = adapter.snapshot()
    assert abs(moved.time_s - (elapsed + solver_dt)) < 1e-12
    near_vector(
        body(moved).pose.apply_point((0.02, 0.0, 0.0)),
        tuple(
            position + velocity * elapsed
            for position, velocity in zip(com_before, velocity_com)
        ),
        1e-5,
    )
    near_vector(body(moved).angular_velocity_rad_s, angular, 5e-5)
    delta = quat_from_axis_angle(angular, math.sqrt(sum(a*a for a in angular)) * elapsed)
    near_rotation(body(moved).pose.rotation, quat_multiply(delta, initial_pose.rotation), 2e-5)
    session.shutdown()
    session = None
    assert_released()
    assert fingerprint(offset_root) == offset_before, "Loading changed the offset-COM fixture"
    assert fingerprint(pack_root) == before, "Physics changed the source Robot Pack"
    print("PHYSICS_METRICS " + json.dumps({
        "freefall_time_s": falling.time_s,
        "freefall_z_m": body(falling).pose.translation[2],
        "freefall_vz_m_s": body(falling).linear_velocity_m_s[2],
        "ground_center_z_m": body(resting).pose.translation[2],
        "ground_speed_m_s": math.dist(body(resting).linear_velocity_m_s, (0.0, 0.0, 0.0)),
        "offset_link_velocity_m_s": body(moving).linear_velocity_m_s,
        "world_angular_velocity_rad_s": body(moving).angular_velocity_rad_s,
    }), flush=True)
    report_path.write_text(json.dumps({"verified": True, "scenarios": 4}), encoding="utf-8")
except BaseException:
    traceback.print_exc()
finally:
    if session is not None:
        session.shutdown()
    application.close()
"""


def _run_native_adapter_check(
    source: str,
    pack_root: Path,
    tmp_path: Path,
    expected_report: dict[str, object],
) -> None:
    interpreter = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not interpreter:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to run the real Isaac adapter tests")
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
                textwrap.dedent(source),
                str(pack_root),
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
    assert json.loads(report.read_text(encoding="utf-8")) == expected_report


@pytest.mark.isaacsim
def test_real_generic_cube_loads_through_runtime_session(
    example_pack_dir: Path, tmp_path: Path
) -> None:
    _run_native_adapter_check(
        _NATIVE_LOAD_TEST, example_pack_dir, tmp_path, {"verified": True, "modules": 2}
    )


@pytest.mark.isaacsim
def test_real_generic_cube_physics_time_contacts_and_live_twists(
    example_pack_dir: Path, tmp_path: Path
) -> None:
    _run_native_adapter_check(
        _NATIVE_PHYSICS_TEST, example_pack_dir, tmp_path, {"verified": True, "scenarios": 4}
    )


_NATIVE_FIXED_TEST = r"""
import json
import sys
import traceback
from pathlib import Path

pack_root, report_path = map(Path, sys.argv[1:])
sys.argv = [sys.argv[0]]

from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
application = IsaacSimApplication()
session = None
try:
    application.start()
    from modsim_robotics.backends.base import BackendError
    from modsim_robotics.core.entities import JointCommand
    from modsim_robotics.core.ids import JointInstanceId, ModuleInstanceId
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
    from modsim_robotics.core.transforms import Transform
    from modsim_robotics.robot_packs import RobotPackLoader
    from modsim_robotics.robot_packs.schema import ControlMode
    from modsim_robotics.runtime.session import RuntimeSession
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

    held, free = ModuleInstanceId('held'), ModuleInstanceId('free')
    dt = 0.002
    placed = Transform.from_rpy((0.2, -0.3, 1.0), (0.2, -0.1, 0.4))
    scene = SceneSpec.of((
        ModulePlacement(held, 'generic_cube', placed, fixed=True),
        ModulePlacement(free, 'generic_cube', Transform.from_translation((1.0, 0.0, 1.0))),
    )).with_world(WorldSettings(gravity_m_s2=(0.0, 0.0, -9.81), timestep_s=dt))
    adapter = IsaacSimBackendAdapter(application)
    session = RuntimeSession.create(RobotPackLoader().load(pack_root), scene, adapter)
    assert adapter.physics_timestep_s == dt
    assert session.world.module(held).fixed
    for _ in range(100):
        session.step(dt, process_connectors=False)
    assert session.world.module(held).pose.is_close(
        placed, position_tolerance_m=1e-6, orientation_tolerance_rad=1e-6)
    assert session.world.module(free).pose.translation[2] < 0.85
    for operation in (
        lambda: adapter.set_module_pose(held, Transform.identity()),
        lambda: adapter.set_module_twist(held, linear_m_s=(1.0, 0.0, 0.0)),
        lambda: adapter.apply_module_wrench(held, force_n=(1.0, 0.0, 0.0)),
    ):
        try:
            operation()
        except BackendError as error:
            assert 'fixed' in str(error)
        else:
            raise AssertionError('A fixed root accepted a direct movement request')
    session.shutdown()
    session = None

    # Fixing an articulated root must leave its own mechanical DOFs active.
    smores = RobotPackLoader().load(pack_root.parent / 'smores_ep')
    scene = SceneSpec.of((ModulePlacement(held, 'smores_ep', placed, fixed=True),)).with_world(
        WorldSettings(gravity_m_s2=(0.0, 0.0, -9.81), timestep_s=dt))
    adapter = IsaacSimBackendAdapter(application)
    session = RuntimeSession.create(smores, scene, adapter)
    joint = JointInstanceId('held/joint_left_wheel')
    session.set_joint_commands((JointCommand(joint, ControlMode.EFFORT, 0.02),))
    for _ in range(100):
        session.step(dt, process_connectors=False)
    assert session.world.module(held).pose.is_close(
        placed, position_tolerance_m=1e-6, orientation_tolerance_rad=1e-6)
    assert abs(session.world.joint_state(joint).velocity) > 0.01
    report_path.write_text(json.dumps({'verified': True, 'fixed_roots': 2}), encoding='utf-8')
except BaseException:
    traceback.print_exc()
finally:
    if session is not None:
        session.shutdown()
    application.close()
"""


@pytest.mark.isaacsim
def test_real_fixed_roots_resist_gravity_and_retain_articulated_effort(
    example_pack_dir: Path, tmp_path: Path
) -> None:
    _run_native_adapter_check(
        _NATIVE_FIXED_TEST, example_pack_dir, tmp_path, {"verified": True, "fixed_roots": 2}
    )
