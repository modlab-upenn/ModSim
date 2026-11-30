"""Preserve FreeSN core semantics across the renamed registry and Isaac boundary."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from modsim_robotics.backends.base import BackendError, ConnectionRequest
from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.backends.registry import BackendEntry, backend_capabilities
from modsim_robotics.core.ids import ConnectionId, ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.core.state import WorldState, WorldStateError
from modsim_robotics.core.transforms import Transform
from modsim_robotics.robot_packs import RobotPack, RobotPackLoader
from modsim_robotics.robot_packs.schema import (
    ControlMode,
    PhysicalConnectionSpec,
    PhysicalConstraintType,
)
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication


@pytest.fixture
def isaac(monkeypatch: pytest.MonkeyPatch) -> IsaacSimBackendAdapter:
    application = IsaacSimApplication()
    monkeypatch.setattr(application, "require_running", lambda: None)
    return IsaacSimBackendAdapter(application)


def test_registry_capabilities_remain_static_and_match_conservative_adapters(
    isaac: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> None:
    def forbidden_factory(_entry: BackendEntry) -> None:
        raise AssertionError("Static discovery must not construct a backend")

    monkeypatch.setattr(BackendEntry, "factory", forbidden_factory)
    mock = backend_capabilities("mock")
    assert mock == MockBackendAdapter().capabilities()
    assert mock.supported_constraint_types == {PhysicalConstraintType.FIXED}
    assert mock.supports_connection_retarget
    native = backend_capabilities("isaacsim")
    assert native == isaac.capabilities()
    assert native.supported_constraint_types == {PhysicalConstraintType.FIXED}
    assert native.supports_joint_commands
    assert native.supported_joint_control_modes == {ControlMode.EFFORT}
    assert not native.supports_connection_retarget and not native.supports_external_viewer
    assert not native.supports_constraint_forces and not native.supports_constraint_torques
    mujoco = backend_capabilities("mujoco")
    assert mujoco.supports_connection_retarget
    assert mujoco.supported_constraint_types == {
        PhysicalConstraintType.FIXED,
        PhysicalConstraintType.HINGE,
        PhysicalConstraintType.BALL,
    }


def test_new_public_connector_lookup_tracks_the_indexed_catalog(example_pack: RobotPack) -> None:
    world = WorldState.from_scene(example_pack, SceneSpec.grid("generic_cube", 2, spacing_m=0.1))
    connector = ConnectorInstanceId("generic_cube_0/front")
    module = example_pack.hardware_catalog.module_types["generic_cube"]
    assert world.connector_spec(connector) is next(
        spec for spec in module.connectors if spec.id == "front"
    )
    replaced = tuple(
        spec.model_copy(update={"docking_axis": (0.0, 1.0, 0.0)}) for spec in module.connectors
    )
    example_pack.hardware_catalog.module_types[module.id] = module.model_copy(
        update={"connectors": replaced}
    )
    assert world.connector_spec(connector) is next(spec for spec in replaced if spec.id == "front")
    example_pack.hardware_catalog.module_types[module.id] = module.model_copy(
        update={"connectors": ()}
    )
    with pytest.raises(WorldStateError, match="no longer defines connector"):
        world.connector_spec(connector)


@pytest.mark.parametrize("operation", ["pose", "twist", "wrench"])
def test_isaac_fixed_modules_refuse_direct_motion_before_native_access(
    isaac: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch, operation: str
) -> None:
    from modsim_robotics_backend_isaacsim import adapter as implementation

    module = ModuleInstanceId("held")
    monkeypatch.setattr(isaac, "_loaded", True)
    monkeypatch.setattr(isaac, "_fixed_modules", frozenset({module}))

    def forbidden_native(_name: str) -> None:
        raise AssertionError("A fixed-module refusal must precede vendor access")

    monkeypatch.setattr(
        implementation, "importlib", SimpleNamespace(import_module=forbidden_native)
    )
    with pytest.raises(BackendError, match="fixed to the world"):
        if operation == "pose":
            isaac.set_module_pose(module, Transform.from_translation((1.0, 0.0, 0.0)))
        elif operation == "twist":
            isaac.set_module_twist(module, linear_m_s=(1.0, 0.0, 0.0))
        else:
            isaac.apply_module_wrench(module, force_n=(1.0, 0.0, 0.0))
    assert not isaac._wrenches
    isaac.shutdown()
    assert not isaac._fixed_modules


def _request() -> ConnectionRequest:
    return ConnectionRequest(
        connection_id=ConnectionId("surface"),
        module_a=ModuleInstanceId("point"),
        link_a="root",
        connector_a=ConnectorInstanceId("point/apex"),
        connector_a_local=Transform.identity(),
        module_b=ModuleInstanceId("node"),
        link_b="shell",
        connector_b=ConnectorInstanceId("node/sphere"),
        connector_b_local=Transform.identity(),
        relative_transform=Transform.identity(),
        physical_connection=PhysicalConnectionSpec(constraint=PhysicalConstraintType.FIXED),
    )


def test_isaac_refuses_binding_extra_contact_exclusions_without_claiming_a_joint(
    isaac: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(isaac, "_loaded", True)
    request = replace(_request(), extra_contact_exclusions=(("wheel", "shell"),))
    result = isaac.create_physical_connection(request)
    assert not result.success and result.handle is None
    assert result.detail is not None and "contact exclusions" in result.detail
    assert isaac._next_constraint == 0 and not isaac._constraints


def test_isaac_reports_the_actual_loaded_step_and_refuses_unloaded_queries(
    isaac: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> None:
    with pytest.raises(BackendError, match="Load an Isaac scene"):
        _ = isaac.physics_timestep_s
    monkeypatch.setattr(isaac, "_loaded", True)
    monkeypatch.setattr(isaac, "_timestep_s", 0.001)
    assert isaac.physics_timestep_s == 0.001
    isaac.shutdown()
    with pytest.raises(BackendError, match="Load an Isaac scene"):
        _ = isaac.physics_timestep_s


def test_actual_freesn_prismatic_lifts_are_explicitly_refused_before_native_import(
    isaac: IsaacSimBackendAdapter, monkeypatch: pytest.MonkeyPatch
) -> None:
    from modsim_robotics_backend_isaacsim import adapter as implementation

    root = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"
    loaded = RobotPackLoader().load(root)
    before = {path: path.read_bytes() for path in root.rglob("*") if path.is_file()}

    def forbidden_native(_name: str) -> Any:
        raise AssertionError("Unsupported FreeSN prismatic joints must fail before SDK import")

    monkeypatch.setattr(
        implementation, "importlib", SimpleNamespace(import_module=forbidden_native)
    )
    with pytest.raises(BackendError, match="fixed, revolute, and continuous"):
        isaac.load(loaded.pack, SceneSpec.grid("freesn_strut", 1, spacing_m=0.2), root=root)
    assert before == {path: path.read_bytes() for path in root.rglob("*") if path.is_file()}
