"""Train steering retains heading authority and meaningful traversal speed."""

from __future__ import annotations

import math
from collections.abc import Callable, Iterator
from dataclasses import replace

import pytest

from modsim_robotics.core.ids import ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import ModulePlacement, SceneSpec
from modsim_robotics.core.snapshot import JointState
from modsim_robotics.core.transforms import Transform
from modsim_robotics.demo_configs.smores_ep_physical_driver_to_snake import build_config
from modsim_robotics.robot_packs import LoadedRobotPack
from modsim_robotics.runtime.physical_reconfiguration import PhysicalDockController
from modsim_robotics.runtime.reconfiguration import ConnectorPairRef
from modsim_robotics.runtime.session import RuntimeSession

_SPACING_M = 0.09087357
_Factory = Callable[[int, float], PhysicalDockController]


@pytest.fixture
def controller_factory(smores_loaded_pack: LoadedRobotPack) -> Iterator[_Factory]:
    sessions: list[RuntimeSession] = []

    def make(count: int, heading: float) -> PhysicalDockController:
        members = tuple(ModuleInstanceId(f"moving_{index}") for index in range(count))
        placements = [
            ModulePlacement(
                ModuleInstanceId("fixed"), "smores_ep", Transform.from_translation((1, 1, 0.04))
            )
        ]
        placements.extend(
            ModulePlacement(
                member,
                "smores_ep",
                Transform.from_rpy(
                    (
                        -index * _SPACING_M * math.cos(heading),
                        -index * _SPACING_M * math.sin(heading),
                        0.04,
                    ),
                    (0, 0, heading),
                ),
            )
            for index, member in enumerate(members)
        )
        session = RuntimeSession.create(smores_loaded_pack, SceneSpec.of(placements), "mock")
        sessions.append(session)
        # Kinematic fixtures supply coherent zero joint observations; this test
        # exercises steering geometry, not a surrogate for contact physics.
        snapshot = session.adapter.snapshot()
        joint_ids = tuple(
            joint.id
            for joint in smores_loaded_pack.pack.hardware_catalog.module_types["smores_ep"].joints
        )
        session.world.ingest(
            replace(
                snapshot,
                joint_states={
                    module: dict.fromkeys(joint_ids, JointState())
                    for module in session.world.modules
                },
            )
        )
        controller = PhysicalDockController.for_action(
            session,
            ConnectorPairRef(
                fixed_connector=ConnectorInstanceId("fixed/pan"),
                moving_connector=ConnectorInstanceId("moving_0/bottom"),
            ),
            build_config(dt_s=0.002, navigation_speed_m_s=0.03, approach_speed_m_s=0.03),
        )
        controller._moving_modules = members  # pyright: ignore[reportPrivateUsage]
        controller.axle_offset_m = 0.034458 - (count - 1) * _SPACING_M / 2
        return controller

    yield make
    for session in sessions:
        session.shutdown()


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("lateral", [-0.03, 0.03])
@pytest.mark.parametrize("heading", [0.0, 0.7])
def test_train_keeps_heading_authority_in_forward_and_reverse_travel(
    controller_factory: _Factory,
    direction: int,
    lateral: float,
    heading: float,
) -> None:
    controller = controller_factory(2, heading)
    root = controller.session.world.modules[ModuleInstanceId("moving_0")].pose
    yaw_sign = direction * math.copysign(1, lateral)
    waypoint = root.compose(
        Transform.from_rpy((direction * 0.05, lateral, 0), (0, 0, yaw_sign * 0.5))
    )
    linear, yaw = controller._follow_point(  # pyright: ignore[reportPrivateUsage]
        (*waypoint.translation[:2], heading + yaw_sign * 0.5), direction
    )
    assert direction * linear > controller.config.navigation_speed_m_s * 0.5
    assert yaw_sign * yaw > 0
    assert abs(yaw) > 0.5  # No artificial minimum-radius cap on skid steering.


def test_right_angle_train_correction_keeps_meaningful_translation(
    controller_factory: _Factory,
) -> None:
    controller = controller_factory(2, 0)
    linear, yaw = controller._follow_point((0, 0.1, 0), 1)  # pyright: ignore[reportPrivateUsage]
    assert linear == pytest.approx(controller.config.navigation_speed_m_s * 0.25)
    assert yaw == pytest.approx(controller.config.maximum_yaw_rate_rad_s)


def test_single_module_large_heading_error_still_allows_a_pivot(
    controller_factory: _Factory,
) -> None:
    controller = controller_factory(1, 0)
    linear, yaw = controller._follow_point((0, 0.1, 0), 1)  # pyright: ignore[reportPrivateUsage]
    assert linear == 0
    assert yaw > 0
