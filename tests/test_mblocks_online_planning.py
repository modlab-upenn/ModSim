# pyright: reportPrivateUsage=false
"""Measured online execution, including a ban on runtime root control."""

from __future__ import annotations

import math
import re
from collections.abc import Iterator
from dataclasses import fields, replace
from pathlib import Path
from types import SimpleNamespace
from typing import cast

import pytest

from modsim_robotics.backends.base import BackendCapabilities, BackendError
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.ids import JointInstanceId, ModuleInstanceId
from modsim_robotics.core.transforms import Transform, quat_from_axis_angle, quat_multiply
from modsim_robotics.model_views import CubicLatticeView
from modsim_robotics.planning.mblocks import LatticePivot, LatticeState, apply_pivot
from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.runtime import mblocks_online_planning
from modsim_robotics.runtime.coordinated_pivot import (
    CoordinatedMomentumPivotScenario,
    CoordinatedMomentumTelemetry,
    CoordinatedPivotPlan,
)
from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.inspection_protocol import (
    RuntimeFrame,
    decode_runtime_message,
    encode_runtime_message,
)
from modsim_robotics.runtime.inspector_runner import RuntimeInspectorConfig, RuntimeInspectorRunner
from modsim_robotics.runtime.mblocks_lattice import (
    face_pairs,
    make_pivot_plan,
    observe_lattice,
    tabletop_scene,
)
from modsim_robotics.runtime.mblocks_online_planning import (
    CAPTURE_YAW_GATE_RAD,
    FINE_RECOVERY_RPM,
    STALL_ERROR_RAD,
    OnlineLatticeScenario,
)
from modsim_robotics.runtime.momentum_pivot import PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S
from modsim_robotics.runtime.reconfiguration import ReconfigurationPhase
from modsim_robotics.runtime.session import RuntimeSession

_PACK = Path(__file__).resolve().parents[1] / "examples/robot_packs/mblocks_3d"


@pytest.fixture
def planning_session(monkeypatch: pytest.MonkeyPatch) -> Iterator[RuntimeSession]:
    """Exercise real pack/topology compilation without stepping a physics engine."""
    session = RuntimeSession.create(RobotPackLoader().load(_PACK), tabletop_scene(), "mock")
    capabilities = replace(session.adapter.capabilities(), supports_joint_commands=True)

    def declared_dynamics(_self: object) -> BackendCapabilities:
        return capabilities

    monkeypatch.setattr(type(session.adapter), "capabilities", declared_dynamics)
    try:
        yield session
    finally:
        session.shutdown()


def test_legacy_rpm_inputs_become_canonical_executor_fields(
    planning_session: RuntimeSession,
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session, quarter_rpm=12000.0, half_rpm=16000.0)
    assert scenario.quarter_speed_rad_s == pytest.approx(12000 * math.tau / 60)
    assert scenario.half_speed_rad_s == pytest.approx(16000 * math.tau / 60)
    assert scenario.quarter_rpm == pytest.approx(12000.0)
    assert scenario.half_rpm == pytest.approx(16000.0)
    names = {field.name for field in fields(scenario)}
    assert "quarter_rpm" not in names and "half_rpm" not in names
    assert "quarter_speed_rad_s" in names and "half_speed_rad_s" in names
    with pytest.raises(AttributeError):
        object.__setattr__(scenario, "quarter_rpm", 1.0)


def test_canonical_create_targets_keep_exact_values(planning_session: RuntimeSession) -> None:
    scenario = OnlineLatticeScenario.create(
        planning_session, quarter_speed_rad_s=1200.125, half_speed_rad_s=1600.25
    )
    assert scenario.quarter_speed_rad_s == 1200.125
    assert scenario.half_speed_rad_s == 1600.25


@pytest.mark.parametrize(
    ("yaw_deg", "tilt_deg", "position_error_m", "ready"),
    [
        (0.5, 0.0, 0.0, True),
        (1.56, 0.0, 0.0, False),
        (90.0, 0.0, 0.0, False),
        (0.0, 6.0, 0.0, False),
        (0.0, 0.0, 0.004, False),
    ],
)
def test_capture_requires_settled_full_pose_lattice_and_the_existing_yaw_gate(
    planning_session: RuntimeSession,
    yaw_deg: float,
    tilt_deg: float,
    position_error_m: float,
    ready: bool,
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session)
    scenario._active = scenario.plan.actions[0]
    scenario._expected = scenario.plan.initial
    moving = planning_session.world.modules[ModuleInstanceId(scenario._active.moving)]
    pose = moving.pose
    rotation = quat_multiply(
        quat_from_axis_angle((0, 0, 1), math.radians(yaw_deg)),
        quat_multiply(quat_from_axis_angle((1, 0, 0), math.radians(tilt_deg)), pose.rotation),
    )
    moving.pose = Transform(
        translation=(
            pose.translation[0] + position_error_m,
            pose.translation[1],
            pose.translation[2],
        ),
        rotation=rotation,
    )
    if ready:
        assert abs(scenario._landing_yaw_error()) == pytest.approx(math.radians(yaw_deg))
    assert scenario._capture_ready() is ready


@pytest.mark.parametrize("yaw_deg", [0.0, 1.56])
def test_goal_capture_waits_for_physical_settling(
    planning_session: RuntimeSession, yaw_deg: float
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session)
    scenario._active = scenario.plan.actions[0]
    scenario._expected = scenario.plan.initial
    moving = planning_session.world.modules[ModuleInstanceId(scenario._active.moving)]
    moving.pose = Transform(
        translation=moving.pose.translation,
        rotation=quat_multiply(
            quat_from_axis_angle((0, 0, 1), math.radians(yaw_deg)), moving.pose.rotation
        ),
    )
    moving.angular_velocity_rad_s = (0, 0, 0.3)
    assert not scenario._capture_ready()


@pytest.mark.parametrize("sign", [-1, 1])
def test_landing_feedback_discards_history_that_opposes_the_current_correction(
    planning_session: RuntimeSession, monkeypatch: pytest.MonkeyPatch, sign: int
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session)
    scenario._active = scenario.plan.actions[0]
    scenario._expected = scenario.plan.initial
    scenario._landing_integral = -sign * 0.4
    scenario._controller = cast(
        CoordinatedMomentumPivotScenario,
        SimpleNamespace(current_telemetry=SimpleNamespace(flywheel_speeds_rad_s=())),
    )
    batches: list[tuple[JointCommand, ...]] = []

    def error(_scenario: OnlineLatticeScenario) -> float:
        return sign * 0.01

    def submit(_session: RuntimeSession, commands: object) -> None:
        batches.append(cast(tuple[JointCommand, ...], commands))

    monkeypatch.setattr(OnlineLatticeScenario, "_landing_yaw_error", error)
    monkeypatch.setattr(RuntimeSession, "set_joint_commands", submit)
    scenario._apply_landing_feedback()
    assert sign * scenario._landing_integral > 0.0
    assert sign * batches[-1][0].value < 0.0  # Motor reaction corrects cube yaw.
    assert abs(batches[-1][0].value) <= 0.03


@pytest.mark.parametrize("overspeed", [False, True])
def test_landing_feedback_does_not_integrate_past_effort_or_speed_saturation(
    planning_session: RuntimeSession, monkeypatch: pytest.MonkeyPatch, overspeed: bool
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session)
    scenario._active = scenario.plan.actions[0]
    scenario._expected = scenario.plan.initial
    scenario._landing_integral = 0.1
    speed = PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S + 1.0 if overspeed else 0.0
    scenario._controller = cast(
        CoordinatedMomentumPivotScenario,
        SimpleNamespace(
            current_telemetry=CoordinatedMomentumTelemetry(
                flywheel_speeds_rad_s=((JointInstanceId("block_3/flywheel_spin"), speed),),
                pivot_angle_rad=0.0,
                maximum_pivot_angle_rad=0.0,
                brake_impulse_nms=0.0,
                maximum_brake_effort_nm=0.0,
                brake_started_at_s=0.0,
                brake_ended_at_s=0.0,
                capture_time_s=None,
            )
        ),
    )

    def error(_scenario: OnlineLatticeScenario) -> float:
        return 1.0

    def ignore_commands(_session: RuntimeSession, _commands: object = None) -> None:
        return None

    monkeypatch.setattr(OnlineLatticeScenario, "_landing_yaw_error", error)
    monkeypatch.setattr(RuntimeSession, "set_joint_commands", ignore_commands)
    monkeypatch.setattr(RuntimeSession, "clear_joint_commands", ignore_commands)
    scenario._apply_landing_feedback()
    assert scenario._landing_integral == 0.1
    if overspeed:
        assert scenario.status.phase is ReconfigurationPhase.FAILED
        assert scenario._landing_effort_nm == 0.0
    else:
        assert scenario._landing_effort_nm == -0.03


@pytest.mark.parametrize(("angle", "correction"), [(0.02, 0.0), (0.2, -0.2)])
def test_landing_position_correction_uses_actual_hinge_and_stops_inside_goal_region(
    planning_session: RuntimeSession, angle: float, correction: float
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session)
    scenario._active = scenario.plan.actions[0]
    scenario._expected = scenario.plan.initial
    plan = make_pivot_plan(
        planning_session, scenario.plan.initial, scenario._active, scenario.frame_transform
    )
    scenario._controller = cast(CoordinatedMomentumPivotScenario, SimpleNamespace(plan=plan))
    moving = planning_session.world.modules[ModuleInstanceId(scenario._active.moving)]
    pivot = planning_session.world.connector(
        plan.actions[0].momentum.edge_hinge.fixed_connector
    ).world_pose.translation
    dx, dy = moving.pose.translation[0] - pivot[0], moving.pose.translation[1] - pivot[1]
    moving.pose = Transform(
        translation=(
            pivot[0] + dx * math.cos(angle) - dy * math.sin(angle),
            pivot[1] + dx * math.sin(angle) + dy * math.cos(angle),
            moving.pose.translation[2],
        ),
        rotation=moving.pose.rotation,
    )
    assert scenario._landing_yaw_error() == pytest.approx(0.0)
    assert scenario._landing_pose_error() == pytest.approx(correction)


def test_canonical_and_legacy_pivot_inputs_compile_identical_plans(
    planning_session: RuntimeSession,
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session)
    common = (
        planning_session,
        scenario.plan.initial,
        scenario.plan.actions[0],
        scenario.frame_transform,
    )
    legacy = make_pivot_plan(*common, quarter_rpm=12000.0, half_rpm=16000.0)
    canonical = make_pivot_plan(
        *common,
        quarter_speed_rad_s=12000.0 * (math.tau / 60),
        half_speed_rad_s=16000.0 * (math.tau / 60),
    )
    assert legacy == canonical
    selected = 12000.0 if abs(scenario.plan.actions[0].turns) == 1 else 16000.0
    assert canonical.actions[0].momentum.target_flywheel_speed_rad_s == pytest.approx(
        selected * math.tau / 60
    )


@pytest.mark.parametrize("kind", ["quarter", "half"])
def test_ambiguous_targets_rejected_before_initialization(
    planning_session: RuntimeSession, kind: str
) -> None:
    with pytest.raises(ValueError, match="not both"):
        if kind == "quarter":
            OnlineLatticeScenario.create(
                planning_session, quarter_rpm=12000.0, quarter_speed_rad_s=1200.0
            )
        else:
            OnlineLatticeScenario.create(
                planning_session, half_rpm=12000.0, half_speed_rad_s=1200.0
            )
    assert planning_session.world.connections == {}


@pytest.mark.parametrize("value", [0.0, -1.0, math.nan, math.inf, True, 2100.0])
def test_canonical_executor_targets_enforce_finite_positive_si_cap(
    planning_session: RuntimeSession, value: float
) -> None:
    # Building the geometric plan is cheap and does not require dynamics.
    from modsim_robotics.planning.mblocks import plan_reconfiguration
    from modsim_robotics.runtime.mblocks_lattice import line_goal, starter_state

    initial = starter_state()
    plan = plan_reconfiguration(initial, line_goal(initial))
    with pytest.raises(ValueError):
        OnlineLatticeScenario(planning_session, plan, 0.0005, quarter_speed_rad_s=value)
    accepted = OnlineLatticeScenario(
        planning_session,
        plan,
        0.0005,
        quarter_speed_rad_s=PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S,
    )
    assert accepted.quarter_speed_rad_s == PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S


def test_pivot_compilation_rejects_ambiguous_or_out_of_range_speed(
    planning_session: RuntimeSession,
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session)
    common = (
        planning_session,
        scenario.plan.initial,
        scenario.plan.actions[0],
        scenario.frame_transform,
    )
    with pytest.raises(ValueError, match="not both"):
        make_pivot_plan(*common, quarter_rpm=12000, quarter_speed_rad_s=1200)
    with pytest.raises(ValueError, match="positive"):
        make_pivot_plan(*common, half_rpm=0)
    with pytest.raises(ValueError, match="exceed"):
        make_pivot_plan(*common, half_speed_rad_s=PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S + 1)


def test_executor_compiles_with_si_targets_without_rpm_round_trip(
    planning_session: RuntimeSession, monkeypatch: pytest.MonkeyPatch
) -> None:
    scenario = OnlineLatticeScenario.create(
        planning_session, quarter_speed_rad_s=1200.125, half_speed_rad_s=1600.25
    )
    scenario._wait_since = -0.3
    captured: dict[str, float] = {}

    class CompilationReached(RuntimeError):
        pass

    def compile_si(
        _session: RuntimeSession,
        _state: LatticeState,
        _action: LatticePivot,
        _frame: Transform,
        **kwargs: float,
    ) -> CoordinatedPivotPlan:
        captured.update(kwargs)
        raise CompilationReached

    def forbidden_rpm(_self: OnlineLatticeScenario) -> float:
        raise AssertionError("Runtime execution read a presentation-only RPM property")

    monkeypatch.setattr(mblocks_online_planning, "make_pivot_plan", compile_si)
    monkeypatch.setattr(OnlineLatticeScenario, "quarter_rpm", property(forbidden_rpm))
    monkeypatch.setattr(OnlineLatticeScenario, "half_rpm", property(forbidden_rpm))
    with pytest.raises(CompilationReached):
        scenario.step()
    assert captured["quarter_speed_rad_s"] == 1200.125
    assert captured["half_speed_rad_s"] == 1600.25
    assert "quarter_rpm" not in captured and "half_rpm" not in captured


def _runner(demo: RuntimeDemo = RuntimeDemo.MBLOCKS_ONLINE_LATTICE) -> RuntimeInspectorRunner:
    return RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=_PACK,
            demo=demo,
            dt_s=0.0005,
            duration_s=60.0,
            gravity=True,
            ground=True,
            height_m=0.025,
        )
    )


@pytest.mark.mujoco
@pytest.mark.parametrize(
    ("demo", "modules", "actions"),
    (
        (RuntimeDemo.MBLOCKS_ONLINE_LATTICE, 4, 8),
        (RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE, 6, 21),
    ),
)
def test_online_line_reaches_measured_goal_without_root_control(
    monkeypatch: pytest.MonkeyPatch,
    demo: RuntimeDemo,
    modules: int,
    actions: int,
) -> None:
    pytest.importorskip("mujoco")
    runner = _runner(demo)
    try:
        scenario = runner.scenario
        assert isinstance(scenario, OnlineLatticeScenario)
        assert len(runner.session.world.modules) == modules
        assert len(scenario.plan.actions) == actions
        assert len({a.moving for a in scenario.plan.actions}) == modules - 1
        adapter_type = type(runner.session.adapter)

        def reject_root_control(*_args: object, **_kwargs: object) -> None:
            raise AssertionError("online planner wrote a root pose, twist, or wrench")

        for method in ("set_module_pose", "set_module_twist", "apply_module_wrench"):
            monkeypatch.setattr(adapter_type, method, reject_root_control)
        peak_landing_effort = 0.0
        for tick in range(120000):
            scenario.step()
            peak_landing_effort = max(peak_landing_effort, abs(scenario._landing_effort_nm))
            if tick % 500 == 0:
                frame = runner.frame()
                assert isinstance(frame.view, CubicLatticeView)
                assert frame.lattice_planning is not None and frame.planning is None
                assert decode_runtime_message(
                    encode_runtime_message(RuntimeFrame(frame=frame))
                ) == RuntimeFrame(frame=frame)
            if scenario.status.phase in (
                ReconfigurationPhase.COMPLETE,
                ReconfigurationPhase.FAILED,
            ):
                break
        assert scenario.status.phase is ReconfigurationPhase.COMPLETE, scenario.status.detail
        assert scenario.planning_snapshot.completed_actions == actions
        # Landing feedback is bounded by the 0.03 N m motor cap; a stalled-landing
        # recovery additionally brakes the flywheel, bounded by the 2.6 N m brake.
        cap = 0.03 if scenario.recovery_impulses == 0 else 2.6
        assert 0 < peak_landing_effort <= cap
        observed, residual = observe_lattice(runner.session, scenario.frame_transform, 0.05)
        assert observed.cells == frozenset(scenario.plan.goal.cells)
        assert residual <= 0.003
        assert set(runner.session.world.connections) == {
            p.connection_id for p in face_pairs(observed, scenario.frame_transform, 0.05)
        }
        assert len(runner.session.world.connections) == modules - 1  # Face tree, no hinge.
        assert scenario._landing_effort_nm == 0.0
    finally:
        runner.shutdown()


@pytest.mark.mujoco
def test_failed_landing_is_terminal_and_keeps_diagnostics(monkeypatch: pytest.MonkeyPatch) -> None:
    pytest.importorskip("mujoco")

    def reject_capture(_self: OnlineLatticeScenario) -> bool:
        return False

    monkeypatch.setattr(OnlineLatticeScenario, "_capture_ready", reject_capture)
    runner = _runner()
    try:
        scenario = runner.scenario
        assert isinstance(scenario, OnlineLatticeScenario)
        for _ in range(12000):
            scenario.step()
            if scenario.status.phase is ReconfigurationPhase.FAILED:
                break
        assert scenario.status.phase is ReconfigurationPhase.FAILED
        snapshot = scenario.planning_snapshot
        assert snapshot.completed_actions == 0
        assert snapshot.active is not None
        assert snapshot.landing_effort_nm == 0.0
        assert "timed out" in snapshot.detail
        assert snapshot.decisions[-1].kind == "failed"
        assert sum(record.phase == "failed" for record in snapshot.history) == 1
        scenario.step()
        assert scenario.status.phase is ReconfigurationPhase.FAILED
        assert scenario.planning_snapshot.decisions == snapshot.decisions
    finally:
        runner.shutdown()


@pytest.mark.mujoco
def test_constraint_solver_option_rejects_invalid_values() -> None:
    pytest.importorskip("mujoco")
    from modsim_robotics_backend_mujoco.adapter import MuJoCoBackendAdapter

    for value in (0.0, -1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="constraint_time_constant"):
            MuJoCoBackendAdapter(constraint_time_constant_s=value)
    with pytest.raises(BackendError, match="twice the timestep"):
        RuntimeSession.create(
            RobotPackLoader().load(_PACK),
            tabletop_scene(),
            "mujoco",
            timestep_s=0.0005,
            constraint_time_constant_s=0.0009,
        )


@pytest.mark.mujoco
def test_recovery_search_yields_physics_without_committing_planned_topology() -> None:
    pytest.importorskip("mujoco")
    runner = _runner()
    try:
        scenario = runner.scenario
        assert isinstance(scenario, OnlineLatticeScenario)
        baseline = set(runner.session.world.connections)
        scenario._start_recovery(scenario.plan.initial)
        for _ in range(210):
            scenario.step()
            assert set(runner.session.world.connections) == baseline
            if scenario._search is None:
                break
        assert scenario._search is None
        assert scenario.status.phase is not ReconfigurationPhase.FAILED, scenario.status.detail
        assert scenario.planning_snapshot.replans == 1
        assert runner.session.world.time_s > 0.0
        state = scenario.plan.initial
        for action in scenario.planning_snapshot.remaining:
            state = apply_pivot(state, action)
        assert state.cells == frozenset(scenario.plan.goal.cells)
        assert scenario.planning_snapshot.decisions[-1].kind == "replanned"
    finally:
        runner.shutdown()


# The placement jitter numpy.random.default_rng(2).normal(0.0, 2e-6, 2) draws for the six
# cubes, in placement order. Frozen here so the core CI job, which has no numpy, can import
# this module; the values reproduce the seeded rebound exactly.
_SEED_2_JITTER_M = (
    (3.781067635870661e-07, -1.0454968829614947e-06),
    (-8.261270867837868e-07, -4.882934765279711e-06),
    (3.599414765441804e-06, 2.2883317440744573e-06),
    (-6.508456737356487e-07, 1.5476131734553228e-06),
    (5.624213395952985e-07, -1.1076456728481047e-06),
    (1.9551349022520714e-06, -6.211130933183051e-07),
)


def _run_shifted_six_cube(jitter: bool) -> tuple[OnlineLatticeScenario, list[str]]:
    """Run the six-cube line moved by (0.123, 0.456) m; return the scenario and decisions."""
    pytest.importorskip("mujoco")
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec
    from modsim_robotics.core.transforms import Transform
    from modsim_robotics.runtime.mblocks_lattice import larger_state, line_goal

    initial = larger_state()
    goal = line_goal(initial)
    shift = Transform.from_translation((0.123, 0.456, 0.0))
    offsets = iter(_SEED_2_JITTER_M)

    def offset() -> Transform:
        if not jitter:
            return Transform()
        dx, dy = next(offsets)
        return Transform.from_translation((dx, dy, 0.0))

    scene = SceneSpec.of(
        ModulePlacement(
            instance_id=p.instance_id,
            module_type_id=p.module_type_id,
            pose=offset().compose(shift.compose(p.pose)),
        )
        for p in tabletop_scene(initial, pitch_m=goal.pitch_m).placements
    )
    session = RuntimeSession.create(
        RobotPackLoader().load(_PACK),
        scene,
        "mujoco",
        gravity=(0.0, 0.0, -9.81),
        ground=True,
        timestep_s=0.0005,
        weld_pool_size=18,
        hinge_pool_size=2,
        constraint_time_constant_s=0.002,
    )
    try:
        scenario = OnlineLatticeScenario.create(session, goal, initial=initial, dt_s=0.0005)
        while session.world.time_s < 60.0 and scenario.status.phase not in (
            ReconfigurationPhase.COMPLETE,
            ReconfigurationPhase.FAILED,
        ):
            scenario.step()
        details = [d.detail for d in scenario.planning_snapshot.decisions if d.kind == "recovery"]
        return scenario, details
    finally:
        session.shutdown()


def test_stalled_landing_recovers_instead_of_winding_up_the_flywheel() -> None:
    """Regression: moving the six-cube start by (0.123, 0.456) m made pivot 19 rebound
    off its target face and stall about 12 degrees short. Landing feedback then wound
    the flywheel up to the 20,000 RPM ceiling. A recovery impulse must finish it.

    Which scene stalls depends on step timing and floating-point details. Under
    split stepping with a one-step connection delay, the plain shifted scene no
    longer stalls this way; a 2 micrometre jitter of each placement (seed 2)
    reproduces a rebound that a recovery impulse resolves.
    """
    scenario, recoveries = _run_shifted_six_cube(jitter=True)
    assert scenario.status.phase is ReconfigurationPhase.COMPLETE, scenario.status.detail
    assert scenario.planning_snapshot.completed_actions == 21
    # The stall itself depends on floating-point details of the platform; when it
    # occurs it must be visible in the decision log and resolved by an impulse.
    assert len(recoveries) == scenario.recovery_impulses


def test_cube_resting_just_outside_the_capture_gate_is_nudged_in() -> None:
    """Regression: under split stepping the plain shifted scene left a slab cube at
    rest 0.76 degrees from its target yaw, just outside the 0.75 degree capture
    gate. The landing law's torque there is below breakaway friction and the
    coarse 2.5 degree stall threshold never tripped, so the pivot timed out. A
    fine impulse must bring such a cube into the gate.
    """
    scenario, recoveries = _run_shifted_six_cube(jitter=False)
    assert scenario.status.phase is ReconfigurationPhase.COMPLETE, scenario.status.detail
    assert scenario.planning_snapshot.completed_actions == 21
    assert len(recoveries) == scenario.recovery_impulses
    for detail in recoveries:
        match = re.search(r"stalled ([+-]?[\d.]+) degrees", detail)
        assert match is not None, detail
        degrees = abs(float(match.group(1)))
        # Fine nudges cover the band between the capture gate and the coarse threshold.
        assert degrees > math.degrees(CAPTURE_YAW_GATE_RAD) - 0.05
        if degrees <= math.degrees(STALL_ERROR_RAD):
            assert f"{FINE_RECOVERY_RPM:.0f} RPM" in detail


@pytest.mark.parametrize("error_rad", [math.radians(1.0), math.radians(10.0)])
def test_stall_recovery_uses_canonical_speed_without_reading_rpm_properties(
    planning_session: RuntimeSession, monkeypatch: pytest.MonkeyPatch, error_rad: float
) -> None:
    scenario = OnlineLatticeScenario.create(planning_session, quarter_speed_rad_s=1200.125)
    scenario._active = scenario.plan.actions[0]
    scenario._stall_since = -0.2

    def forbidden_rpm(_self: OnlineLatticeScenario) -> float:
        raise AssertionError("Recovery read a presentation-only RPM property")

    def keep_target(_self: OnlineLatticeScenario, _speed: float | None) -> None:
        pass

    monkeypatch.setattr(OnlineLatticeScenario, "quarter_rpm", property(forbidden_rpm))
    monkeypatch.setattr(OnlineLatticeScenario, "_advance_recovery", keep_target)
    assert scenario._detect_stall(error_rad, 0.0)
    expected = (
        FINE_RECOVERY_RPM * math.tau / 60.0
        if error_rad <= STALL_ERROR_RAD
        else 1200.125 * math.sqrt(error_rad / (math.pi / 2))
    )
    assert scenario._recovery == ("spinup", expected, 1)
    assert scenario.recovery_impulses == 1
    assert scenario.planning_snapshot.decisions[-1].kind == "recovery"
