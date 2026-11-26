# pyright: reportPrivateUsage=false
"""Fast contract tests for wheel-driven reconfiguration orchestration."""

from __future__ import annotations

import math
from collections.abc import Iterable, Iterator
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import cast

import pytest

from modsim_robotics.backends.base import BackendCapabilities, BackendHandleRegistry
from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.events import DockCommitted, DockFailed, UndockCommitted, UndockFailed
from modsim_robotics.core.ids import (
    ConnectorInstanceId,
    ConstraintHandle,
    JointInstanceId,
    ModuleInstanceId,
)
from modsim_robotics.core.scene import ModulePlacement, SceneSpec
from modsim_robotics.core.snapshot import BackendStateSnapshot, JointState
from modsim_robotics.core.transforms import (
    Transform,
    quat_from_axis_angle,
    quat_from_rpy,
    quat_multiply,
    quat_rotate,
)
from modsim_robotics.robot_packs import ControlMode, LoadedRobotPack, RobotPack
from modsim_robotics.runtime.differential_drive import (
    DifferentialDriveGeometry,
    PositionEffortController,
    VelocityEffortController,
)
from modsim_robotics.runtime.physical_reconfiguration import (
    DifferentialDriveReconfigurationConfig,
    DifferentialDriveReconfigurationScenario,
    PhysicalActionRoute,
    PhysicalDockController,
    TargetRelativeWaypoint,
)
from modsim_robotics.runtime.physics_docking import (
    DifferentialDriveDockingConfig,
    DifferentialDriveDockingScenario,
    JointHoldTarget,
)
from modsim_robotics.runtime.reconfiguration import (
    ConnectorPairRef,
    ReconfigurationAction,
    ReconfigurationPhase,
    ReconfigurationPlan,
    ReconfigurationScenarioError,
)
from modsim_robotics.runtime.session import RuntimeSession


class _JointFeedbackMock(MockBackendAdapter):
    """Mock kinematics with measured joints and optional effort support."""

    __slots__ = (
        "_joint_ids",
        "_supports_effort",
        "joint_command_batches",
        "pose_write_count",
    )

    def __init__(self, *, supports_effort: bool) -> None:
        super().__init__()
        self._joint_ids: dict[ModuleInstanceId, tuple[str, ...]] = {}
        self._supports_effort = supports_effort
        self.joint_command_batches: list[tuple[JointCommand, ...]] = []
        self.pose_write_count = 0

    def capabilities(self) -> BackendCapabilities:
        modes: frozenset[ControlMode] = (
            frozenset({ControlMode.EFFORT}) if self._supports_effort else frozenset()
        )
        return BackendCapabilities(
            name="joint-feedback-mock",
            supports_runtime_constraints=True,
            supports_constraint_removal=True,
            supports_module_pose_write=True,
            supports_joint_commands=self._supports_effort,
            supported_joint_control_modes=modes,
        )

    def load(
        self,
        pack: RobotPack,
        scene: SceneSpec,
        *,
        root: Path | None = None,
    ) -> BackendHandleRegistry:
        self._joint_ids = {
            placement.instance_id: tuple(
                joint.id
                for joint in pack.hardware_catalog.module_types[placement.module_type_id].joints
            )
            for placement in scene.placements
        }
        return super().load(pack, scene, root=root)

    def snapshot(self) -> BackendStateSnapshot:
        snapshot = super().snapshot()
        return BackendStateSnapshot(
            time_s=snapshot.time_s,
            link_states=snapshot.link_states,
            joint_states={
                module_id: dict.fromkeys(joint_ids, JointState())
                for module_id, joint_ids in self._joint_ids.items()
            },
            connector_frames=snapshot.connector_frames,
            constraint_wrenches=snapshot.constraint_wrenches,
        )

    def set_joint_commands(self, commands: tuple[JointCommand, ...]) -> None:
        self.joint_command_batches.append(commands)

    def clear_joint_commands(
        self,
        joints: tuple[JointInstanceId, ...] | None = None,
    ) -> None:
        del joints

    def set_module_pose(self, module_id: ModuleInstanceId, pose: Transform) -> None:
        self.pose_write_count += 1
        super().set_module_pose(module_id, pose)


def _pair(
    fixed_module: str,
    fixed_connector: str,
    moving_module: str,
    moving_connector: str,
) -> ConnectorPairRef:
    return ConnectorPairRef(
        fixed_connector=ConnectorInstanceId(f"{fixed_module}/{fixed_connector}"),
        moving_connector=ConnectorInstanceId(f"{moving_module}/{moving_connector}"),
    )


def _two_module_plan(*, action: ReconfigurationAction | None = None) -> ReconfigurationPlan:
    initial = _pair("module_1", "bottom", "module_2", "pan")
    replacement = ReconfigurationAction(
        label="replace rear-to-front with front-to-rear",
        undock=initial,
        dock=_pair("module_1", "pan", "module_2", "bottom"),
    )
    return ReconfigurationPlan(
        id="physical_pair",
        name="Physical pair",
        module_ids=(ModuleInstanceId("module_1"), ModuleInstanceId("module_2")),
        initial_connections=(initial,),
        actions=(replacement if action is None else action,),
    )


def _config(*, route_count: int = 1) -> DifferentialDriveReconfigurationConfig:
    route = PhysicalActionRoute(
        waypoints=(TargetRelativeWaypoint(0.05, 0.0),),
        approach_direction=1,
    )
    return DifferentialDriveReconfigurationConfig(
        left_wheel_joint="joint_left_wheel",
        right_wheel_joint="joint_right_wheel",
        hold_joints=(
            JointHoldTarget("joint_tilt"),
            JointHoldTarget("joint_pan", continuous=True),
        ),
        connector_roll_joint="joint_pan",
        connector_roll_connector="pan",
        geometry=DifferentialDriveGeometry(
            wheel_radius_m=0.04,
            track_width_m=0.0672,
        ),
        wheel_controller=VelocityEffortController(
            gain_nm_per_rad_s=0.1,
            max_effort_nm=0.04,
        ),
        hold_controller=PositionEffortController(
            position_gain_nm_per_rad=1.0,
            velocity_gain_nm_per_rad_s=0.02,
            max_effort_nm=0.1,
        ),
        routes=(route,) * route_count,
    )


def _docking_config() -> DifferentialDriveDockingConfig:
    return DifferentialDriveDockingConfig(
        fixed_connector=ConnectorInstanceId("module_1/bottom"),
        moving_connector=ConnectorInstanceId("module_2/pan"),
        left_wheel_joint="joint_left_wheel",
        right_wheel_joint="joint_right_wheel",
        hold_joints=(
            JointHoldTarget("joint_tilt"),
            JointHoldTarget("joint_pan", continuous=True),
        ),
        geometry=DifferentialDriveGeometry(
            wheel_radius_m=0.04,
            track_width_m=0.0672,
        ),
        wheel_controller=VelocityEffortController(
            gain_nm_per_rad_s=0.1,
            max_effort_nm=0.04,
        ),
        hold_controller=PositionEffortController(
            position_gain_nm_per_rad=1.0,
            velocity_gain_nm_per_rad_s=0.02,
            max_effort_nm=0.1,
        ),
    )


def _scene() -> SceneSpec:
    return SceneSpec.of(
        ModulePlacement(
            instance_id=ModuleInstanceId(f"module_{index}"),
            module_type_id="smores_ep",
            pose=Transform.from_translation((0.2 * index, 0.0, 0.05)),
        )
        for index in (1, 2)
    )


@pytest.mark.parametrize("desired", [None, 0.0, math.pi / 2])
def test_pan_roll_control_uses_each_coherently_tilted_connectors_own_axis(
    smores_loaded_pack: LoadedRobotPack, desired: float | None
) -> None:
    adapter = _JointFeedbackMock(supports_effort=True)
    session = RuntimeSession.create(smores_loaded_pack.pack, _scene(), adapter)
    try:
        pair = _pair("module_1", "pan", "module_2", "bottom")
        controller = PhysicalDockController.for_action(session, pair, _config())
        controller.desired_orientation_rad = desired
        tilt, roll, current = 0.03, math.pi / 2 + 0.02, 0.17
        world = quat_from_rpy((0.3, -0.2, 0.4))
        other_rotation = quat_multiply(
            world,
            quat_multiply(
                quat_from_axis_angle((0.0, 0.0, 1.0), tilt),
                quat_from_axis_angle((1.0, 0.0, 0.0), roll),
            ),
        )
        controlled = session.world.connector(pair.fixed_connector)
        other = session.world.connector(pair.moving_connector)
        controlled.world_pose = Transform(rotation=world)
        controlled.world_docking_axis = quat_rotate(world, (1.0, 0.0, 0.0))
        other.world_pose = Transform(rotation=other_rotation)
        other.world_docking_axis = quat_rotate(other_rotation, (-1.0, 0.0, 0.0))
        measured_roll = math.atan2(math.sin(roll), math.cos(tilt) * math.cos(roll))
        wanted = math.pi / 2 if desired is None else desired
        expected = current + math.remainder(measured_roll - wanted, 2 * math.pi)
        assert controller._connector_roll_target(  # pyright: ignore[reportPrivateUsage]
            current,
            controlled_connector=pair.fixed_connector,
            other_connector=pair.moving_connector,
        ) == pytest.approx(expected)
    finally:
        session.shutdown()


@pytest.fixture
def roll_capture(
    smores_loaded_pack: LoadedRobotPack,
) -> Iterator[tuple[DifferentialDriveReconfigurationScenario, _JointFeedbackMock]]:
    """Use real docking transactions with separately controlled joint feedback."""
    adapter = _JointFeedbackMock(supports_effort=True)
    session = RuntimeSession.create(smores_loaded_pack.pack, _scene(), adapter)
    original = _two_module_plan()
    first = original.actions[0]
    assert first.dock is not None
    plan = replace(
        original,
        initial_connections=(),
        actions=(
            first,
            ReconfigurationAction(
                label="release the captured pan",
                undock=first.dock,
                dock=_pair("module_1", "bottom", "module_2", "pan"),
            ),
        ),
    )
    scenario = DifferentialDriveReconfigurationScenario(
        session=session,
        plan=plan,
        config=_config(route_count=2),
        _phase=ReconfigurationPhase.APPROACHING,
        _phase_started_at_s=0.0,
        _detail="Ready to capture",
        _next_control_at_s=0.0,
        _action_index=0,
    )
    target = scenario._target_root_pose()
    adapter.set_module_pose(
        ModuleInstanceId("module_2"),
        Transform.from_rpy(target.position_m, (0.0, 0.0, target.yaw_rad)),
    )
    session.world.ingest(adapter.snapshot())
    # The feedback Mock does not integrate articulation coordinates. A nonzero
    # measured pan isolates preservation of the captured joint target from the
    # already aligned connector geometry used by the real docking transaction.
    captured_module = session.world.modules[ModuleInstanceId("module_1")]
    captured_module.joint_states = {
        **captured_module.joint_states,
        "joint_pan": JointState(position=math.pi / 2),
    }
    try:
        yield scenario, adapter
    finally:
        session.shutdown()


def _pan_hold_effort(
    scenario: DifferentialDriveReconfigurationScenario, module: str = "module_1"
) -> float:
    joint = JointInstanceId(f"{module}/joint_pan")
    return next(
        command.value
        for command in scenario._hold_commands(ModuleInstanceId(module))
        if command.joint == joint
    )


def test_committed_pan_keeps_its_measured_target_until_that_connection_is_released(
    roll_capture: tuple[DifferentialDriveReconfigurationScenario, _JointFeedbackMock],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    scenario, _adapter = roll_capture
    events = scenario._advance_approach()
    assert any(isinstance(event, DockCommitted) for event in events)
    assert scenario._captured_roll_targets == {ConnectorInstanceId("module_1/pan"): math.pi / 2}

    def reject_roll_refinement(
        _self: DifferentialDriveReconfigurationScenario,
        _current_position_rad: float,
        *,
        controlled_connector: ConnectorInstanceId,
        other_connector: ConnectorInstanceId,
    ) -> float:
        del controlled_connector, other_connector
        raise AssertionError("A confirmed measured weld must hold its captured joint position")

    monkeypatch.setattr(type(scenario), "_connector_roll_target", reject_roll_refinement)
    assert _pan_hold_effort(scenario) == pytest.approx(0.0)

    scenario._start_action(1)
    assert _pan_hold_effort(scenario) == pytest.approx(0.0)
    module = scenario.session.world.modules[ModuleInstanceId("module_1")]
    module.joint_states = {
        **module.joint_states,
        "joint_pan": JointState(position=math.pi / 2 + 0.03),
    }
    assert _pan_hold_effort(scenario) == pytest.approx(-0.03)
    assert _pan_hold_effort(scenario, "module_2") == pytest.approx(0.0)

    events = scenario._release_current_connection()
    assert any(isinstance(event, UndockCommitted) for event in events)
    assert not scenario._captured_roll_targets
    assert _pan_hold_effort(scenario) == pytest.approx(
        -scenario.config.hold_controller.max_effort_nm
    )


def _place_stalled_approach(
    scenario: DifferentialDriveReconfigurationScenario,
    adapter: _JointFeedbackMock,
    *,
    lateral_m: float = 0.016,
) -> None:
    target = scenario._target_root_pose()
    module = scenario._moving_reference_module()
    adapter.set_module_pose(
        module,
        Transform.from_rpy(
            (
                target.position_m[0]
                + 0.004 * math.cos(target.yaw_rad)
                - lateral_m * math.sin(target.yaw_rad),
                target.position_m[1]
                + 0.004 * math.sin(target.yaw_rad)
                + lateral_m * math.cos(target.yaw_rad),
                target.position_m[2],
            ),
            (0.0, 0.0, target.yaw_rad),
        ),
    )
    scenario.session.world.ingest(adapter.snapshot())


def test_stalled_approach_reacquires_staging_without_extending_its_action_deadline(
    roll_capture: tuple[DifferentialDriveReconfigurationScenario, _JointFeedbackMock],
) -> None:
    scenario, adapter = roll_capture
    _place_stalled_approach(scenario, adapter)
    scenario._action_motion_started_at_s = 0.0
    scenario._enter_phase(ReconfigurationPhase.APPROACHING, "Measured final approach")
    scenario.session.step(4.002, process_connectors=False)
    writes = adapter.pose_write_count
    assert scenario._advance_approach() == ()
    assert scenario.status.phase is ReconfigurationPhase.HOLDING_SEPARATED
    assert scenario._waypoint_index == len(scenario._current_route().waypoints) - 1
    assert scenario._approach_recoveries == 1
    assert scenario._action_motion_started_at_s == 0.0
    assert adapter.pose_write_count == writes
    assert not scenario.session.world.connections

    # Reusing staging must actually restore run-in, not immediately consume a
    # nearby waypoint and bounce back to the same trapped approach.
    scenario._advance_waypoint()
    assert scenario.status.phase is ReconfigurationPhase.HOLDING_SEPARATED
    staged = scenario._resolve_waypoint(scenario._target_root_pose(), scenario._current_waypoint())
    adapter.set_module_pose(
        scenario._moving_reference_module(),
        Transform.from_rpy(staged.position_m, (0.0, 0.0, staged.yaw_rad)),
    )
    scenario.session.world.ingest(adapter.snapshot())
    scenario._advance_waypoint()
    assert scenario.status.phase is ReconfigurationPhase.APPROACHING
    assert scenario._approach_last_progress_s == scenario.session.world.time_s
    assert scenario._action_motion_started_at_s == 0.0


def test_approach_progress_restarts_the_stall_hold_instead_of_retrying_early(
    roll_capture: tuple[DifferentialDriveReconfigurationScenario, _JointFeedbackMock],
) -> None:
    scenario, adapter = roll_capture
    _place_stalled_approach(scenario, adapter, lateral_m=0.018)
    scenario._enter_phase(ReconfigurationPhase.APPROACHING, "Measured final approach")
    scenario.session.step(2.0, process_connectors=False)
    _place_stalled_approach(scenario, adapter, lateral_m=0.016)
    scenario._advance_approach()
    assert scenario._approach_last_progress_s == 2.0
    scenario.session.step(2.1, process_connectors=False)
    scenario._advance_approach()
    assert scenario.status.phase is ReconfigurationPhase.APPROACHING
    assert scenario._approach_recoveries == 0
    scenario.session.step(2.0, process_connectors=False)
    scenario._advance_approach()
    assert scenario.status.phase is ReconfigurationPhase.HOLDING_SEPARATED
    assert scenario._approach_recoveries == 1


def test_exhausted_approach_recovery_fails_and_brakes_without_a_false_dock(
    roll_capture: tuple[DifferentialDriveReconfigurationScenario, _JointFeedbackMock],
) -> None:
    scenario, adapter = roll_capture
    _place_stalled_approach(scenario, adapter)
    scenario._approach_recoveries = 4
    scenario._enter_phase(ReconfigurationPhase.APPROACHING, "Measured final approach")
    scenario.session.step(4.002, process_connectors=False)
    assert scenario._advance_approach() == ()
    assert scenario.status.phase is ReconfigurationPhase.FAILED
    assert "exhausted bounded connector-approach recoveries" in scenario.status.detail
    assert scenario._moving_modules == ()
    assert not scenario.session.world.connections
    assert adapter.joint_command_batches
    assert all(
        command.value == 0.0
        for command in adapter.joint_command_batches[-1]
        if "wheel" in command.joint
    )


def test_refused_dock_does_not_capture_a_pan_hold_target(
    roll_capture: tuple[DifferentialDriveReconfigurationScenario, _JointFeedbackMock],
) -> None:
    scenario, adapter = roll_capture
    adapter.fail_next_connection()
    events = scenario._advance_approach()
    assert any(isinstance(event, DockFailed) for event in events)
    assert not scenario._captured_roll_targets
    assert not scenario.session.world.connections


def test_refused_release_keeps_the_existing_captured_pan_target(
    roll_capture: tuple[DifferentialDriveReconfigurationScenario, _JointFeedbackMock],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    scenario, adapter = roll_capture
    scenario._advance_approach()
    scenario._start_action(1)

    def refuse_release(_self: _JointFeedbackMock, _handle: ConstraintHandle) -> bool:
        return False

    monkeypatch.setattr(type(adapter), "remove_physical_connection", refuse_release)
    events = scenario._release_current_connection()
    assert any(isinstance(event, UndockFailed) for event in events)
    assert scenario.session.world.connections
    assert scenario._captured_roll_targets == {ConnectorInstanceId("module_1/pan"): math.pi / 2}
    assert _pan_hold_effort(scenario) == pytest.approx(0.0)


def test_online_swept_guard_keeps_a_clear_planned_axle_arc_moving() -> None:
    from modsim_robotics.planning.models import Pose2, TimedPose
    from modsim_robotics.planning.routing import (
        Footprint,
        Obstacle,
        interpolate,
        interpolate_about_axle,
        swept_clear,
    )
    from modsim_robotics.runtime.online_planning import OnlineAssemblyScenario, _Execution

    start = Pose2(x=0.0, y=0.0, yaw=0.0)
    pivot = 0.1186
    target = Pose2(x=pivot, y=-pivot, yaw=math.pi / 2)
    relatives = tuple(Pose2(x=x, y=0.0) for x in (0.0, 0.0856, 0.1712))
    footprint = Footprint()
    obstacles = (Obstacle("parked", Pose2(x=0.245, y=0.13)),)

    def clear(candidate: Pose2) -> bool:
        return swept_clear(
            start,
            candidate,
            members=relatives,
            footprint=footprint,
            obstacles=obstacles,
            pivot_offset_m=pivot,
        )

    # The complete planned turn is clear. Interpolating its root linearly
    # invents a different drive-center motion and falsely intersects parked.
    assert clear(target)
    fraction = 0.025 / start.distance(target)
    assert not clear(interpolate(start, target, fraction))
    assert clear(interpolate_about_axle(start, target, fraction, pivot))

    stopped_values: list[bool] = []
    batches: list[tuple[JointCommand, ...]] = []
    command = JointCommand(JointInstanceId("module_1/joint_left_wheel"), ControlMode.EFFORT, 0.02)

    def commands_to(
        _members: tuple[ModuleInstanceId, ...], *, stopped: bool, **_kwargs: object
    ) -> tuple[JointCommand, ...]:
        stopped_values.append(stopped)
        return (command,) if not stopped else ()

    def submit(commands: Iterable[JointCommand]) -> None:
        batches.append(tuple(commands))

    def measured_obstacles(_execution: object, **_kwargs: object) -> tuple[Obstacle, ...]:
        return obstacles

    def has_clearance_relocator(_execution: object) -> bool:
        return False

    def guard_clear(
        active: _Execution,
        pose: Pose2,
        end: Pose2,
        guard_footprint: Footprint,
        guard_obstacles: tuple[Obstacle, ...],
    ) -> bool:
        return OnlineAssemblyScenario._guard_clear(
            scenario, active, pose, end, guard_footprint, guard_obstacles
        )

    controller = SimpleNamespace(
        axle_offset_m=pivot, control_commands=lambda: (), commands_to=commands_to
    )
    execution = SimpleNamespace(
        controller=controller,
        phase="navigating",
        index=0,
        attempts=0,
        action=SimpleNamespace(moving="module_1"),
        relatives=relatives,
        members=tuple(ModuleInstanceId(f"module_{index}") for index in (1, 2, 3)),
        path=(TimedPose(pose=target, time_s=10.0, direction=1),),
        clearing=False,
        guard_held_since_s=None,
    )
    scenario = cast(
        "OnlineAssemblyScenario",
        SimpleNamespace(
            executions=[execution],
            footprint=footprint,
            _failed=None,
            _complete=False,
            session=SimpleNamespace(
                world=SimpleNamespace(
                    time_s=0.0,
                    modules={ModuleInstanceId("module_1"): SimpleNamespace(pose=Transform())},
                ),
                set_joint_commands=submit,
            ),
            _obstacles=measured_obstacles,
            _has_clearance_relocator=has_clearance_relocator,
            _guard_clear=guard_clear,
        ),
    )
    OnlineAssemblyScenario._submit_commands(scenario)  # pyright: ignore[reportPrivateUsage]
    assert stopped_values == [False]
    assert batches == [(command,)]
    assert stopped_values == [False]
    assert batches == [(command,)]


def _without_left_wheel_effort(pack: RobotPack) -> RobotPack:
    data = pack.model_dump(mode="python")
    module = data["hardware_catalog"]["module_types"]["smores_ep"]
    left_wheel = next(joint for joint in module["joints"] if joint["id"] == "joint_left_wheel")
    left_wheel["control_modes"] = []
    return RobotPack.model_validate(data)


def test_route_value_objects_reject_invalid_direction_and_tolerances() -> None:
    with pytest.raises(ValueError, match="drive_direction must be -1 or 1"):
        TargetRelativeWaypoint(0.0, 0.0, drive_direction=0)
    with pytest.raises(ValueError, match="position_tolerance_m must be greater than zero"):
        TargetRelativeWaypoint(0.0, 0.0, position_tolerance_m=0.0)
    with pytest.raises(ValueError, match="waypoint heading_rad must be finite"):
        TargetRelativeWaypoint(0.0, 0.0, heading_rad=math.nan)
    with pytest.raises(ValueError, match="approach_direction must be -1 or 1"):
        PhysicalActionRoute(waypoints=(), approach_direction=0)


def test_configuration_rejects_ambiguous_or_unsafe_joint_assignments() -> None:
    config = _config()

    with pytest.raises(ValueError, match="left and right wheel joints must differ"):
        replace(config, right_wheel_joint=config.left_wheel_joint)
    with pytest.raises(ValueError, match="duplicate joint IDs"):
        replace(
            config,
            hold_joints=(JointHoldTarget("joint_tilt"), JointHoldTarget("joint_tilt")),
        )
    with pytest.raises(ValueError, match="wheel joints must not also be hold joints"):
        replace(config, hold_joints=(JointHoldTarget(config.left_wheel_joint),))
    with pytest.raises(ValueError, match="must be supplied together"):
        replace(config, connector_roll_connector=None)
    with pytest.raises(ValueError, match="must identify one of the hold joints"):
        replace(config, connector_roll_joint="joint_missing")


def test_configuration_rejects_unstable_timing_and_feedback_values() -> None:
    config = _config()

    with pytest.raises(ValueError, match="dt_s must not exceed"):
        replace(config, dt_s=0.006)
    with pytest.raises(ValueError, match="release_delay_s must not be negative"):
        replace(config, release_delay_s=-0.01)
    with pytest.raises(ValueError, match="action_timeout_s must be greater than zero"):
        replace(config, action_timeout_s=0.0)
    with pytest.raises(ValueError, match="maximum_wheel_speed_rad_s must be finite"):
        replace(config, maximum_wheel_speed_rad_s=math.inf)


def test_scenario_rejects_invalid_plan_shape_before_backend_use() -> None:
    valid_plan = _two_module_plan()
    zero_time = cast(
        RuntimeSession,
        SimpleNamespace(world=SimpleNamespace(time_s=0.0)),
    )

    with pytest.raises(ReconfigurationScenarioError, match=r"1 action\(s\).*0 route\(s\)"):
        DifferentialDriveReconfigurationScenario.create(
            zero_time,
            valid_plan,
            _config(route_count=0),
        )

    dock_only = ReconfigurationAction(
        label="dock only",
        dock=_pair("module_1", "pan", "module_2", "bottom"),
    )
    with pytest.raises(ReconfigurationScenarioError, match="must replace one connection"):
        DifferentialDriveReconfigurationScenario.create(
            zero_time,
            _two_module_plan(action=dock_only),
            _config(),
        )

    advanced = cast(
        RuntimeSession,
        SimpleNamespace(world=SimpleNamespace(time_s=0.01)),
    )
    with pytest.raises(ReconfigurationScenarioError, match="simulation time zero"):
        DifferentialDriveReconfigurationScenario.create(
            advanced,
            valid_plan,
            _config(),
        )


@pytest.mark.parametrize(
    ("supports_effort", "remove_pack_effort", "message"),
    (
        (False, False, "does not support joint commands"),
        (True, True, "does not declare 'effort' control"),
    ),
)
def test_joint_effort_preflight_fails_before_staging_mutates_the_world(
    smores_loaded_pack: LoadedRobotPack,
    supports_effort: bool,
    remove_pack_effort: bool,
    message: str,
) -> None:
    pack = (
        _without_left_wheel_effort(smores_loaded_pack.pack)
        if remove_pack_effort
        else smores_loaded_pack.pack
    )
    adapter = _JointFeedbackMock(supports_effort=supports_effort)
    session = RuntimeSession.create(pack, _scene(), adapter)

    try:
        with pytest.raises(ReconfigurationScenarioError, match=message):
            DifferentialDriveReconfigurationScenario.create(
                session,
                _two_module_plan(),
                _config(),
            )

        assert session.world.time_s == 0.0
        assert not session.world.connections
        assert session.world.assemblies.count == 2
        assert len(session.world.event_log) == 0
        assert adapter.pose_write_count == 0
        assert not adapter.joint_command_batches
    finally:
        session.shutdown()


@pytest.mark.parametrize(
    ("supports_effort", "remove_pack_effort", "message"),
    (
        (False, False, "does not support joint commands"),
        (True, True, "does not declare 'effort' control"),
    ),
)
def test_pair_joint_effort_preflight_fails_without_mutating_root_state(
    smores_loaded_pack: LoadedRobotPack,
    supports_effort: bool,
    remove_pack_effort: bool,
    message: str,
) -> None:
    pack = (
        _without_left_wheel_effort(smores_loaded_pack.pack)
        if remove_pack_effort
        else smores_loaded_pack.pack
    )
    adapter = _JointFeedbackMock(supports_effort=supports_effort)
    session = RuntimeSession.create(pack, _scene(), adapter)
    adapter.set_module_twist(
        ModuleInstanceId("module_1"),
        linear_m_s=(0.1, -0.2, 0.3),
        angular_rad_s=(0.4, -0.5, 0.6),
    )
    adapter.set_module_twist(
        ModuleInstanceId("module_2"),
        linear_m_s=(-0.1, 0.2, -0.3),
        angular_rad_s=(-0.4, 0.5, -0.6),
    )
    session.world.ingest(adapter.snapshot())
    backend_before = adapter.snapshot()
    world_before = {
        module_id: (
            module.pose,
            module.linear_velocity_m_s,
            module.angular_velocity_rad_s,
        )
        for module_id, module in session.world.modules.items()
    }

    try:
        with pytest.raises(ReconfigurationScenarioError, match=message):
            DifferentialDriveDockingScenario.create(
                session,
                _docking_config(),
            )

        assert adapter.snapshot() == backend_before
        assert {
            module_id: (
                module.pose,
                module.linear_velocity_m_s,
                module.angular_velocity_rad_s,
            )
            for module_id, module in session.world.modules.items()
        } == world_before
        assert session.world.time_s == 0.0
        assert not session.world.connections
        assert session.world.assemblies.count == 2
        assert len(session.world.event_log) == 0
        assert adapter.welds == ()
        assert adapter.pose_write_count == 0
        assert not adapter.joint_command_batches
    finally:
        session.shutdown()
