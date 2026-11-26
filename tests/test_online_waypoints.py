# pyright: reportPrivateUsage=false
"""Measured train clearance controls waypoint advancement before a turn."""

from __future__ import annotations

import math
from collections.abc import Iterator
from pathlib import Path
from types import SimpleNamespace
from typing import cast

import pytest

from modsim_robotics.backends.base import SupportsModuleKinematics
from modsim_robotics.core.ids import ModuleInstanceId
from modsim_robotics.core.scene import ModulePlacement, SceneSpec
from modsim_robotics.core.transforms import Transform
from modsim_robotics.demo_configs.smores_ep_physical_driver_to_snake import build_config
from modsim_robotics.planning.models import (
    AssemblyAction,
    AssemblyGoal,
    AssemblyPlan,
    Assignment,
    GoalEdge,
    Pose2,
    TimedPose,
)
from modsim_robotics.planning.routing import Footprint, swept_clear
from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.runtime.online_planning import OnlineAssemblyScenario, _Execution
from modsim_robotics.runtime.physical_reconfiguration import PhysicalDockController
from modsim_robotics.runtime.session import RuntimeSession

_MOVING = ModuleInstanceId("moving")
_TAIL = ModuleInstanceId("tail")
_RELATIVES = (Pose2(x=0.0, y=0.0), Pose2(x=-0.09087357, y=0.0))
# The next leg exceeds the 0.5 mm departure slack until straight clearance is gained.
_FOLLOWING = Pose2(x=0.0201100939643, y=-0.008, yaw=0.1963491222)


@pytest.fixture
def train(
    example_pack_dir: Path,
) -> Iterator[tuple[RuntimeSession, OnlineAssemblyScenario, _Execution]]:
    placements = (
        (ModuleInstanceId("root"), 0.12, -0.0881),
        (_MOVING, 0.0998, 0.0),
        (_TAIL, 0.0998 - 0.09087357, 0.0),
    )
    session = RuntimeSession.create(
        RobotPackLoader().load(example_pack_dir),
        SceneSpec.of(
            ModulePlacement(module, "generic_cube", Transform.from_translation((x, y, 0.04)))
            for module, x, y in placements
        ),
        "mock",
    )
    goal = AssemblyGoal(
        id="departing_train",
        nodes=("root", "moving", "tail"),
        edges=(
            GoalEdge(a="root", face_a="bottom", b="moving", face_b="pan"),
            GoalEdge(a="moving", face_a="bottom", b="tail", face_b="pan"),
        ),
    )
    action = AssemblyAction(
        id="dock_moving",
        moving="moving",
        moving_face="pan",
        parent="root",
        parent_face="bottom",
        depth=1,
        batch=0,
    )
    plan = AssemblyPlan(
        goal=goal,
        root="root",
        root_module="root",
        assignments=tuple(
            Assignment(goal_node=str(module), module_id=str(module), target=Pose2(x=x, y=y))
            for module, x, y in placements
        ),
        actions=(action,),
        assignment_cost_m=0.0,
    )
    # Only target readback and the axle offset participate in navigation-phase
    # waypoint decisions. No wheel-controller or physics surrogate is needed.
    controller = cast(
        PhysicalDockController,
        SimpleNamespace(axle_offset_m=-0.0109788, target_pose=lambda: (-0.09, -0.0881, 0.0)),
    )
    execution = _Execution(
        action=action,
        controller=controller,
        phase="navigating",
        members=(_MOVING, _TAIL),
        relatives=_RELATIVES,
        path=(
            TimedPose(pose=Pose2(x=0.12, y=0.0), time_s=0.58),
            TimedPose(pose=Pose2(x=0.07, y=0.0), time_s=2.937, direction=-1),
            TimedPose(pose=_FOLLOWING, time_s=5.294, direction=-1),
        ),
    )
    scenario = OnlineAssemblyScenario(
        session,
        plan,
        build_config(dt_s=0.002, navigation_speed_m_s=0.04, approach_speed_m_s=0.02),
        [execution],
        footprint=Footprint(center_x=0.034458),
    )
    try:
        yield session, scenario, execution
    finally:
        session.shutdown()


def _place_train(session: RuntimeSession, x: float) -> None:
    adapter = session.adapter
    assert isinstance(adapter, SupportsModuleKinematics)
    for module, relative in zip((_MOVING, _TAIL), _RELATIVES, strict=True):
        adapter.set_module_pose(module, Transform.from_translation((x + relative.x, 0.0, 0.04)))
    session.world.ingest(adapter.snapshot())


def test_train_cannot_consume_a_near_waypoint_before_its_next_turn_is_clear(
    train: tuple[RuntimeSession, OnlineAssemblyScenario, _Execution],
) -> None:
    session, scenario, execution = train
    pose = Pose2(x=0.0998, y=0.0)
    assert pose.distance(execution.path[1].pose) < 0.03
    assert not swept_clear(
        pose,
        _FOLLOWING,
        members=_RELATIVES,
        footprint=scenario.footprint,
        obstacles=scenario._obstacles(execution),
        departure=pose,
        pivot_offset_m=execution.controller.axle_offset_m,
    )
    scenario._advance()
    assert execution.index == 1, "The train cut the turn while still beside the root"
    assert execution.phase == "navigating"

    # A little more straight travel clears the corner. The existing broad
    # waypoint radius can then advance without demanding an exact pose match.
    _place_train(session, 0.09)
    scenario._advance()
    assert execution.index == 2
    assert execution.phase == "aligning"


def test_clear_next_leg_keeps_the_existing_early_waypoint_tolerance(
    train: tuple[RuntimeSession, OnlineAssemblyScenario, _Execution],
) -> None:
    _session, scenario, execution = train
    execution.path = (
        execution.path[0],
        execution.path[1],
        TimedPose(pose=Pose2(x=0.02, y=0.0), time_s=5.294, direction=-1),
    )
    scenario._advance()
    assert execution.index == 2


def test_turn_waypoints_still_wait_for_their_planned_time(
    train: tuple[RuntimeSession, OnlineAssemblyScenario, _Execution],
) -> None:
    session, scenario, execution = train
    _place_train(session, 0.09)
    execution.path = (
        execution.path[0],
        TimedPose(pose=Pose2(x=0.09, y=0.0), time_s=0.5, direction=0),
        execution.path[2],
    )
    scenario._advance()
    assert execution.index == 1
    session.step(0.6, process_connectors=False)
    scenario._advance()
    assert execution.index == 2


def test_only_a_retried_action_can_advance_out_of_existing_padding_overlap(
    train: tuple[RuntimeSession, OnlineAssemblyScenario, _Execution],
) -> None:
    session, scenario, execution = train
    adapter = session.adapter
    assert isinstance(adapter, SupportsModuleKinematics)
    start = Pose2(x=0.238694, y=0.032279, yaw=-0.959187)
    root = Pose2(x=0.120010, y=-0.000007, yaw=-0.000059)
    for module, pose in ((_MOVING, start), (ModuleInstanceId("root"), root)):
        adapter.set_module_pose(
            module, Transform.from_rpy((pose.x, pose.y, 0.04), (0.0, 0.0, pose.yaw))
        )
    session.world.ingest(adapter.snapshot())
    execution.members = (_MOVING,)
    execution.relatives = (Pose2(x=0.0, y=0.0),)
    execution.controller.axle_offset_m = scenario.footprint.center_x
    axle = start.compose(Pose2(x=scenario.footprint.center_x, y=0.0))
    escaped = Pose2(x=axle.x, y=axle.y, yaw=-math.pi / 2).compose(
        Pose2(x=-scenario.footprint.center_x, y=0.0)
    )
    execution.path = (
        TimedPose(pose=start, time_s=0.0),
        TimedPose(pose=start, time_s=0.0),
        TimedPose(pose=escaped, time_s=1.0),
    )
    scenario._advance()
    assert execution.index == 1
    execution.attempts = 1
    scenario._advance()
    assert execution.index == 2
