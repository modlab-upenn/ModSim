# pyright: reportPrivateUsage=false
"""A clearance relocation freezes the assembly whose corridor it is clearing."""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal, cast

import pytest

from modsim_robotics.backends.base import SupportsModuleKinematics
from modsim_robotics.core.entities import JointCommand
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
from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.runtime import online_planning
from modsim_robotics.runtime.online_planning import OnlineAssemblyScenario, _Execution
from modsim_robotics.runtime.physical_reconfiguration import PhysicalDockController
from modsim_robotics.runtime.session import RuntimeSession


@dataclass
class _Controller:
    axle_offset_m: float = 0.034458
    calls: list[tuple[tuple[ModuleInstanceId, ...], bool]] = field(
        default_factory=list[tuple[tuple[ModuleInstanceId, ...], bool]]
    )

    def target_pose(self) -> tuple[float, float, float]:
        return 0.0, 0.0, 0.0

    def control_commands(self) -> tuple[JointCommand, ...]:
        return ()

    def commands_to(
        self, members: tuple[ModuleInstanceId, ...], *, stopped: bool, **_settings: object
    ) -> tuple[JointCommand, ...]:
        self.calls.append((members, stopped))
        return ()

    def parent_roll_commands(self) -> tuple[JointCommand, ...]:
        return ()


@dataclass
class _Run:
    session: RuntimeSession
    scenario: OnlineAssemblyScenario
    requester: _Execution
    first: _Execution
    second: _Execution
    controllers: tuple[_Controller, ...]
    route_calls: list[tuple[Pose2, Pose2]]


def _blocked(*_args: object, **_kwargs: object) -> bool:
    return False


def _clear(*_args: object, **_kwargs: object) -> bool:
    return True


@pytest.fixture
def relocation(example_pack_dir: Path, monkeypatch: pytest.MonkeyPatch) -> Iterator[_Run]:
    positions = {
        "root": (0.0, 0.0),
        "moving": (-0.3, 0.0),
        "member": (-0.4, 0.0),
        "first": (-0.15, 0.05),
        "second": (-0.15, -0.05),
    }
    session = RuntimeSession.create(
        RobotPackLoader().load(example_pack_dir),
        SceneSpec.of(
            ModulePlacement(
                ModuleInstanceId(module), "generic_cube", Transform.from_translation((*xy, 0.04))
            )
            for module, xy in positions.items()
        ),
        "mock",
    )
    actions = (
        AssemblyAction(
            id="requester",
            moving="moving",
            moving_face="pan",
            parent="root",
            parent_face="bottom",
            depth=1,
            batch=0,
        ),
        AssemblyAction(
            id="first_action",
            moving="first",
            moving_face="pan",
            parent="member",
            parent_face="bottom",
            depth=3,
            batch=1,
            dependencies=("requester",),
        ),
        AssemblyAction(
            id="second_action",
            moving="second",
            moving_face="bottom",
            parent="member",
            parent_face="left",
            depth=3,
            batch=1,
            dependencies=("requester",),
        ),
    )
    goal = AssemblyGoal(
        id="clearance_ownership",
        nodes=tuple(positions),
        edges=(
            *(action.edge for action in actions),
            GoalEdge(a="moving", face_a="bottom", b="member", face_b="pan"),
        ),
    )
    plan = AssemblyPlan(
        goal=goal,
        root="root",
        root_module="root",
        assignments=tuple(
            Assignment(goal_node=module, module_id=module, target=Pose2(x=xy[0], y=xy[1]))
            for module, xy in positions.items()
        ),
        actions=actions,
        assignment_cost_m=0.0,
    )
    controllers = tuple(_Controller() for _ in actions)
    executions = [
        _Execution(action=action, controller=cast(PhysicalDockController, controller))
        for action, controller in zip(actions, controllers, strict=True)
    ]
    requester, first, second = executions
    requester.phase = "approaching"
    requester.members = (ModuleInstanceId("moving"), ModuleInstanceId("member"))
    requester.relatives = (Pose2(x=0.0, y=0.0), Pose2(x=-0.1, y=0.0))
    requester.started_s = 0.0
    scenario = OnlineAssemblyScenario(
        session,
        plan,
        build_config(dt_s=0.002, navigation_speed_m_s=0.04, approach_speed_m_s=0.02),
        executions,
    )
    route_calls: list[tuple[Pose2, Pose2]] = []

    def route(start: Pose2, goal: Pose2, **_settings: object) -> tuple[TimedPose, ...]:
        route_calls.append((start, goal))
        return TimedPose(pose=start, time_s=0.0), TimedPose(pose=goal, time_s=1.0)

    # Force corridor detection, then provide a known relocation path. Geometry
    # and swept motion are exercised separately by the waypoint/route tests.
    monkeypatch.setattr(online_planning, "swept_clear", _blocked)
    monkeypatch.setattr(online_planning, "plan_route", route)
    try:
        yield _Run(session, scenario, requester, first, second, controllers, route_calls)
    finally:
        session.shutdown()


def _start_relocation(run: _Run) -> None:
    run.scenario._clear_corridor(run.requester, Pose2(x=-0.1, y=0.0), Pose2(x=0.0, y=0.0))
    assert run.first.clearing and run.first.clearing_for == run.requester.action.id


def test_requester_holds_all_members_until_its_single_relocator_finishes(
    relocation: _Run, monkeypatch: pytest.MonkeyPatch
) -> None:
    run = relocation
    _start_relocation(run)
    _start_relocation(run)
    assert len(run.route_calls) == 1
    assert not run.second.clearing, "One requester launched a second clearance relocation"

    # A transiently clear short lookahead must not let the requesting train
    # move into the longer path its blocker is already following.
    monkeypatch.setattr(online_planning, "swept_clear", _clear)
    run.scenario._submit_commands()
    assert run.controllers[0].calls[-1] == (run.requester.members, True)
    assert run.controllers[1].calls[-1] == (run.first.members, False)
    assert run.requester.reason.startswith("Measured clearance relocation")

    target = run.first.path[-1].pose
    adapter = run.session.adapter
    assert isinstance(adapter, SupportsModuleKinematics)
    adapter.set_module_pose(
        ModuleInstanceId("first"), Transform.from_translation((target.x, target.y, 0.04))
    )
    run.session.world.ingest(adapter.snapshot())
    run.scenario._advance()
    assert not run.first.clearing and run.first.clearing_for is None
    run.scenario._submit_commands()
    assert run.controllers[0].calls[-1] == (run.requester.members, False)


@pytest.mark.parametrize("phase", ["navigating", "approaching"])
def test_clearance_wait_does_not_trigger_tracking_stall_but_keeps_total_timeout(
    relocation: _Run,
    phase: Literal["navigating", "approaching"],
) -> None:
    run = relocation
    run.requester.phase = phase
    _start_relocation(run)
    run.session.step(30.0, process_connectors=False)
    run.scenario._advance()
    assert run.requester.attempts == 0
    assert run.requester.last_progress_s == 30.0
    assert run.scenario.status.phase.value != "failed"

    run.session.step(151.0, process_connectors=False)
    run.scenario._advance()
    assert run.scenario.status.phase.value == "failed"
    assert "timed out" in run.scenario.status.detail
    assert all(
        not execution.clearing and execution.clearing_for is None
        for execution in run.scenario.executions
    )


@pytest.mark.parametrize("requester_retries", [False, True], ids=["relocator", "requester"])
def test_retry_releases_ownership_and_cancels_an_obsolete_clearance_path(
    relocation: _Run, requester_retries: bool
) -> None:
    run = relocation
    _start_relocation(run)
    run.scenario._retry(run.requester if requester_retries else run.first, "test recovery")
    assert not run.first.clearing and run.first.clearing_for is None
    assert run.first.phase == "waiting"
    assert not run.first.path
    assert not run.scenario._has_clearance_relocator(run.requester)


def test_relocation_cannot_take_a_member_owned_by_another_active_assembly(relocation: _Run) -> None:
    run = relocation
    run.second.phase = "navigating"
    run.second.members = (ModuleInstanceId("first"), ModuleInstanceId("second"))
    run.scenario._clear_corridor(run.requester, Pose2(x=-0.1, y=0.0), Pose2(x=0.0, y=0.0))
    assert not run.first.clearing
    assert run.route_calls == []


def test_live_guard_relocates_a_parked_blocker_without_a_route_search_failure(
    relocation: _Run,
) -> None:
    run = relocation
    run.scenario._submit_commands()
    assert run.route_calls == []
    assert run.requester.guard_held_since_s == 0.0

    run.session.step(2.1, process_connectors=False)
    run.scenario._submit_commands()
    assert run.first.clearing_for == run.requester.action.id
    assert run.first.clearing and not run.second.clearing
    assert len(run.route_calls) == 1
    assert run.controllers[0].calls[-1] == (run.requester.members, True)
    run.scenario._submit_commands()
    assert len(run.route_calls) == 1


def test_first_route_wait_has_a_separate_clock_from_the_action_deadline(
    relocation: _Run, monkeypatch: pytest.MonkeyPatch
) -> None:
    run = relocation
    run.scenario.executions = [run.requester]
    run.requester.phase = "pending"
    run.requester.started_s = None
    run.session.step(30.0, process_connectors=False)
    run.scenario._schedule()
    assert run.requester.blocked_since_s == 30.0
    assert run.requester.started_s is None

    run.session.step(20.0, process_connectors=False)
    monkeypatch.setattr(online_planning, "swept_clear", _clear)
    run.scenario._schedule()
    assert run.requester.phase == "navigating"
    assert run.requester.started_s == 50.0

    run.session.step(161.0, process_connectors=False)
    run.scenario._advance()
    assert run.scenario._failed is None, "Waiting consumed the newly routed action's budget"
    run.session.step(20.0, process_connectors=False)
    run.scenario._advance()
    assert "timed out" in run.scenario.status.detail
