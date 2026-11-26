"""Feedback execution of generated planar M-Blocks pivots.

Only the RuntimeSession owner reads WorldState or commands physics. Geometric
planning consumes immutable observations; a discrete move is committed only
after measured capture and settling. Attachment remains the documented ideal
face-weld/edge-hinge approximation, with no magnetic force-field claim.
"""

from __future__ import annotations

import math
from collections.abc import Generator
from dataclasses import dataclass, field
from time import perf_counter
from typing import cast

from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.events import Event
from modsim_robotics.core.ids import JointInstanceId, ModuleInstanceId
from modsim_robotics.core.transforms import Transform, quat_rotate, vec_norm, vec_sub
from modsim_robotics.planning.mblocks import (
    LatticeGoal,
    LatticePivot,
    LatticePlan,
    LatticePlanningError,
    LatticePlanningSnapshot,
    LatticeState,
    apply_pivot,
    plan_reconfiguration,
)
from modsim_robotics.planning.mblocks.models import LatticeActionRecord
from modsim_robotics.planning.mblocks.planner import recovery_search
from modsim_robotics.planning.models import PlannerDecision
from modsim_robotics.robot_packs.schema import ControlMode
from modsim_robotics.runtime.coordinated_pivot import CoordinatedMomentumPivotScenario
from modsim_robotics.runtime.mblocks_lattice import (
    DEFAULT_HALF_SPEED_RAD_S,
    DEFAULT_QUARTER_SPEED_RAD_S,
    PLAN_ID,
    PLAN_NAME,
    block_pose,
    face_pairs,
    line_goal,
    make_pivot_plan,
    observation_frame,
    observe_lattice,
    starter_state,
)
from modsim_robotics.runtime.momentum_pivot import (
    PUBLISHED_BRAKE_EFFORT_CAP_NM,
    PUBLISHED_FLYWHEEL_AXIAL_INERTIA_KG_M2,
    PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S,
    PUBLISHED_SPINUP_EFFORT_CAP_NM,
)
from modsim_robotics.runtime.reconfiguration import (
    ReconfigurationPhase,
    ReconfigurationScenarioError,
    ReconfigurationStatus,
)
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics.units import QuantityKind, from_si, to_si

# Stalled-landing recovery. A pivot can rebound off its target face and come to
# rest short of it, held by ground friction. The landing feedback (at most
# 0.03 N m) cannot break that friction, so without recovery its integral winds
# the flywheel up to the 20,000 RPM ceiling and the run fails. A stall is
# declared when the cube has been still for STALL_HOLD_S while more than
# STALL_ERROR_RAD from its target yaw. Most landings settle inside the capture
# gate below and never trip either threshold.
STALL_ERROR_RAD = math.radians(2.5)
# Capture waits until the cube is within CAPTURE_YAW_GATE_RAD of its target yaw.
# A cube can also come to rest just outside that gate (0.75-1 degree): the
# landing law's torque there is far below breakaway friction, and the coarse
# stall threshold above never trips, so the pivot would time out at the gate
# edge. A cube resting in that band gets a fine impulse of FINE_RECOVERY_RPM.
CAPTURE_YAW_GATE_RAD = math.radians(0.75)
FINE_RECOVERY_RPM = 1000.0
STALL_RATE_RAD_S = 0.05
STALL_HOLD_S = 0.1
MAX_RECOVERY_IMPULSES = 2
# Impulse size: the 90-degree pivot spins to quarter_rpm; friction work grows
# with the remaining angle, kinetic energy with speed squared, so scale the
# spin speed with the square root of the remaining fraction of a quarter turn.
RECOVERY_MIN_RPM = 3000.0
RECOVERY_SETTLED_RAD_S = 1.0
RECOVERY_SPINUP_TOLERANCE_RAD_S = 5.0

_GOAL_POSITION_TOLERANCE_M = 0.003


@dataclass(slots=True)
class OnlineLatticeScenario:
    """Execute measured lattice plans while retaining canonical SI configuration.

    Args:
        session: Session exclusively owned by this executor.
        plan: Discrete plan and its initial lattice observation.
        dt_s: Physics timestep in seconds, at most 0.0005.
        quarter_speed_rad_s: Keyword-only quarter-turn flywheel target in rad/s.
        half_speed_rad_s: Keyword-only half-turn flywheel target in rad/s.

    Use create() for validated initialization and legacy RPM authoring options.
    The instance never stores RPM values; compatibility properties format the
    canonical targets only when explicitly read.
    """

    session: RuntimeSession
    plan: LatticePlan
    dt_s: float
    quarter_speed_rad_s: float = field(default=DEFAULT_QUARTER_SPEED_RAD_S, kw_only=True)
    half_speed_rad_s: float = field(default=DEFAULT_HALF_SPEED_RAD_S, kw_only=True)
    _state: LatticeState = field(init=False)
    _remaining: list[LatticePivot] = field(init=False)
    _controller: CoordinatedMomentumPivotScenario | None = None
    _active: LatticePivot | None = None
    _expected: LatticeState | None = None
    _phase: ReconfigurationPhase = ReconfigurationPhase.HOLDING_INITIAL
    _detail: str = "Settling the initial face-connected lattice"
    _wait_since: float = 0.0
    _completed: int = 0
    _revision: int = 1
    _replans: int = 0
    _planning_time_s: float = 0.0
    _landing_error_m: float = 0.0
    _decisions: list[PlannerDecision] = field(default_factory=list[PlannerDecision])
    _history: list[LatticeActionRecord] = field(default_factory=list[LatticeActionRecord])
    _search: Generator[int, None, tuple[LatticePivot, ...]] | None = None
    _search_state: LatticeState | None = None
    _last_controller_phase: ReconfigurationPhase | None = None
    _landing_integral: float = 0.0
    _landing_effort_nm: float = 0.0
    _stall_since: float | None = None
    _recovery: tuple[str, float, int] | None = None
    """Active recovery impulse: (stage, target flywheel speed rad/s, direction)."""
    _recoveries_this_pivot: int = 0
    _recoveries_total: int = 0

    def __post_init__(self) -> None:
        """Validate SI timing and speed bounds before initializing execution state.

        Raises:
            ValueError: Timing or a target exceeds the supported physical range.
            UnitError: A target is nonnumeric, boolean, or non-finite.
        """
        if not math.isfinite(self.dt_s) or not 0 < self.dt_s <= 0.0005:
            raise ValueError("tabletop planning requires 0 < dt_s <= 0.0005")
        for speed in (self.quarter_speed_rad_s, self.half_speed_rad_s):
            canonical = to_si(speed, "rad/s", kind=QuantityKind.ANGULAR_VELOCITY)
            if not 0 < canonical <= PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S:
                raise ValueError(
                    "flywheel targets must be positive and must not exceed "
                    f"{PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S:g} rad/s"
                )
        self._state = self.plan.initial
        self._remaining = list(self.plan.actions)

    @classmethod
    def create(
        cls,
        session: RuntimeSession,
        goal: LatticeGoal | None = None,
        *,
        initial: LatticeState | None = None,
        dt_s: float = 0.0005,
        quarter_rpm: float | None = None,
        half_rpm: float | None = None,
        quarter_speed_rad_s: float | None = None,
        half_speed_rad_s: float | None = None,
    ) -> OnlineLatticeScenario:
        """Plan and initialize a fresh physical session using explicit input units.

        A named RPM argument is converted once. Canonical rad/s arguments pass
        directly into the executor. Omitted targets retain the existing 14,000
        RPM quarter-turn and 17,000 RPM half-turn reference speeds.

        Args:
            session: Fresh runtime with supported joint/hinge dynamics.
            goal: Target lattice shape; None selects the registered line goal.
            initial: Initial lattice identities/poses; None uses the starter state.
            dt_s: Physics timestep in seconds, positive and no greater than 0.0005.
            quarter_rpm: Legacy quarter-turn target in RPM, or None.
            half_rpm: Legacy half-turn target in RPM, or None.
            quarter_speed_rad_s: Quarter-turn target in rad/s, mutually exclusive
                with quarter_rpm. None selects the legacy input or reference default.
            half_speed_rad_s: Half-turn target in rad/s, mutually exclusive with
                half_rpm. None selects the legacy input or reference default.

        Returns:
            An initialized executor retaining only canonical SI configuration.

        Raises:
            ValueError: Both units are supplied for one target, or timing/speed
                is outside the supported finite positive range.
            UnitError: A target is nonnumeric, boolean, or non-finite.
            ReconfigurationScenarioError: The session is not fresh, dynamics,
                module identities, pitch, measured poses, or face captures are unsupported.
            LatticePlanningError: The geometric planner cannot construct the requested plan.
        """
        if quarter_rpm is not None and quarter_speed_rad_s is not None:
            raise ValueError("Supply quarter_rpm or quarter_speed_rad_s, not both")
        if half_rpm is not None and half_speed_rad_s is not None:
            raise ValueError("Supply half_rpm or half_speed_rad_s, not both")
        quarter_speed = (
            to_si(quarter_rpm, "rpm", kind=QuantityKind.ANGULAR_VELOCITY)
            if quarter_rpm is not None
            else (
                DEFAULT_QUARTER_SPEED_RAD_S if quarter_speed_rad_s is None else quarter_speed_rad_s
            )
        )
        half_speed = (
            to_si(half_rpm, "rpm", kind=QuantityKind.ANGULAR_VELOCITY)
            if half_rpm is not None
            else (DEFAULT_HALF_SPEED_RAD_S if half_speed_rad_s is None else half_speed_rad_s)
        )
        if session.world.time_s != 0.0 or session.world.connections:
            raise ReconfigurationScenarioError(
                "online lattice initialization requires a fresh session"
            )
        if not session.adapter.capabilities().supports_joint_commands:
            raise ReconfigurationScenarioError(
                "online lattice execution requires joint/hinge dynamics"
            )
        requested = starter_state() if initial is None else initial
        selected_goal = line_goal(requested) if goal is None else goal
        if not math.isclose(selected_goal.pitch_m, 0.05, abs_tol=1e-9, rel_tol=0.0):
            raise ReconfigurationScenarioError("Physical M-Blocks require a 50 mm lattice pitch")
        if set(session.world.modules) != {b.id for b in requested.blocks}:
            raise ReconfigurationScenarioError("scene modules do not match the requested lattice")
        started = perf_counter()
        plan = plan_reconfiguration(requested, selected_goal)
        scenario = cls(
            session,
            plan,
            dt_s,
            quarter_speed_rad_s=quarter_speed,
            half_speed_rad_s=half_speed,
        )
        scenario._planning_time_s = perf_counter() - started
        observed, _ = observe_lattice(session, scenario.frame_transform, selected_goal.pitch_m)
        if observed != requested:
            raise ReconfigurationScenarioError(
                "initial measured poses differ from the requested lattice"
            )
        pairs = face_pairs(observed, scenario.frame_transform, selected_goal.pitch_m)
        for pair in pairs:
            session.request_dock(*pair.connectors)
        session.process_docking()
        if set(session.world.connections) != {pair.connection_id for pair in pairs}:
            raise ReconfigurationScenarioError(
                "could not establish the complete initial face topology"
            )
        scenario._decision(
            "planned", f"Sung 2015 planar construction: {len(plan.actions)} generated pivots"
        )
        return scenario

    @property
    def quarter_rpm(self) -> float:
        """Return the legacy quarter-turn RPM presentation of the canonical target.

        Returns:
            Equivalent RPM magnitude; this compatibility property is read-only.
        """
        return from_si(self.quarter_speed_rad_s, "rpm", kind=QuantityKind.ANGULAR_VELOCITY)

    @property
    def half_rpm(self) -> float:
        """Return the legacy half-turn RPM presentation of the canonical target.

        Returns:
            Equivalent RPM magnitude; this compatibility property is read-only.
        """
        return from_si(self.half_speed_rad_s, "rpm", kind=QuantityKind.ANGULAR_VELOCITY)

    @property
    def frame_transform(self) -> Transform:
        anchor = next(b for b in self.plan.initial.blocks if b.id == self.plan.anchor)
        return observation_frame(
            self.session,
            self.plan.anchor,
            self.plan.anchor_cell,
            anchor.quarter_turns,
            self.plan.goal.pitch_m,
        )

    @property
    def recovery_impulses(self) -> int:
        """Return the number of stalled-landing recovery impulses fired.

        Returns:
            Total impulses started across all pivots in this execution.
        """
        return self._recoveries_total

    @property
    def status(self) -> ReconfigurationStatus:
        return ReconfigurationStatus(
            phase=self._phase,
            time_s=self.session.world.time_s,
            plan_id=PLAN_ID,
            plan_name=PLAN_NAME,
            action_index=self._completed,
            action_count=self._completed + len(self._remaining) + int(self._active is not None),
            detail=self._detail,
        )

    @property
    def planning_snapshot(self) -> LatticePlanningSnapshot:
        revision = self.session.world.revision
        frame = self.frame_transform
        axis = frame.apply_direction((1.0, 0.0, 0.0))
        telemetry = self._controller.current_telemetry if self._controller is not None else None
        return LatticePlanningSnapshot(
            time_s=self.session.world.time_s,
            sample_sequence=revision.sample_sequence,
            topology_revision=revision.topology_revision,
            plan_revision=self._revision,
            goal=self.plan.goal,
            anchor=self.plan.anchor,
            origin_world_m=frame.translation,
            frame_yaw_rad=math.atan2(axis[1], axis[0]),
            blocks=self._state.blocks,
            active=self._active,
            remaining=tuple(self._remaining),
            boundary_order=self.plan.boundary_order,
            decisions=tuple(self._decisions[-256:]),
            history=tuple(self._history),
            completed_actions=self._completed,
            replans=self._replans,
            planning_time_s=self._planning_time_s,
            flywheel_angular_velocity_rad_s=(
                telemetry.flywheel_speeds_rad_s[0][1] if telemetry else 0.0
            ),
            pivot_angle_rad=(telemetry.pivot_angle_rad if telemetry else 0.0),
            landing_error_m=self._landing_error_m,
            landing_effort_nm=self._landing_effort_nm,
            phase="planning" if self._search is not None else self._phase.value,
            detail=self._detail,
        )

    def step(self) -> tuple[Event, ...]:
        if self._phase in (ReconfigurationPhase.COMPLETE, ReconfigurationPhase.FAILED):
            return self.session.step(self.dt_s, process_connectors=False)
        if self._controller is not None:
            events = self._controller.step()
            self._phase = self._controller.status.phase
            self._detail = self._controller.status.detail
            telemetry = self._controller.current_telemetry
            if telemetry.brake_ended_at_s is not None:
                if self._phase is ReconfigurationPhase.PIVOTING:
                    self._apply_landing_feedback()
                else:
                    self.session.clear_joint_commands()
                    self._landing_effort_nm = 0.0
                    self._recovery = None
                    self._stall_since = None
            if (
                self._phase != self._last_controller_phase
                and self._phase is not ReconfigurationPhase.FAILED
            ):
                self._record_phase(self._phase.value)
                self._last_controller_phase = self._phase
            if self._phase is ReconfigurationPhase.FAILED:
                if not self._decisions or self._decisions[-1].kind != "failed":
                    self._fail(self._detail)
            elif self._phase is ReconfigurationPhase.COMPLETE:
                self._controller = None
                self._phase = ReconfigurationPhase.HOLDING_CONNECTED
                self._wait_since = self.session.world.time_s
                self._detail = "Verifying the settled measured lattice and all face captures"
            return events

        events = self.session.step(self.dt_s, process_connectors=False)
        if self._search is not None:
            self._advance_search()
            return events
        elapsed = self.session.world.time_s - self._wait_since
        if elapsed < 0.25:
            return events
        if not self._is_settled():
            if elapsed > 3.0:
                self._fail("The assembly did not settle within three seconds")
            return events
        try:
            observed, residual = observe_lattice(
                self.session,
                self.frame_transform,
                self.plan.goal.pitch_m,
            )
            expected_faces = face_pairs(observed, self.frame_transform, self.plan.goal.pitch_m)
            if set(self.session.world.connections) != {
                pair.connection_id for pair in expected_faces
            }:
                raise ReconfigurationScenarioError(
                    "Settled topology does not match measured face adjacency"
                )
            self._landing_error_m = residual
            self._state = observed
            if self._active is not None:
                self._decision(
                    "landed", f"{self._active.moving} captured; residual {residual * 1000:.2f} mm"
                )
                self._record_phase("verified")
                self._completed += 1
                self._active = None
                if observed != self._expected:
                    self._start_recovery(observed)
                    return events
                self._expected = None
            if observed.cells == frozenset(self.plan.goal.cells):
                self._phase = ReconfigurationPhase.COMPLETE
                self._detail = (
                    f"Target reached: {len(observed.blocks)} blocks, "
                    f"{self._completed} verified pivots"
                )
                self._decision("complete", self._detail)
                return events
            if not self._remaining:
                self._start_recovery(observed)
                return events
            action = self._remaining[0]
            self._expected = apply_pivot(observed, action)
            compiled = make_pivot_plan(
                self.session,
                observed,
                action,
                self.frame_transform,
                pitch_m=self.plan.goal.pitch_m,
                dt_s=self.dt_s,
                quarter_speed_rad_s=self.quarter_speed_rad_s,
                half_speed_rad_s=self.half_speed_rad_s,
            )
            self._controller = CoordinatedMomentumPivotScenario.create_from_existing(
                self.session, compiled, capture_ready=self._capture_ready
            )
            self._landing_integral = 0.0
            self._stall_since = None
            self._recovery = None
            self._recoveries_this_pivot = 0
            self._active = self._remaining.pop(0)
            self._phase = self._controller.status.phase
            self._last_controller_phase = None
            self._detail = self._controller.status.detail
            self._decision(
                "selected",
                f"{action.moving}: {action.source} → {action.destination}; "
                f"{abs(action.turns) * 90}° on {action.support}; {action.reason}",
            )
        except (ValueError, ReconfigurationScenarioError) as error:
            self._fail(str(error))
        return events

    def _landing_yaw_error(self) -> float:
        assert self._active is not None and self._expected is not None
        moving = self.session.world.modules[ModuleInstanceId(self._active.moving)]
        expected = next(b for b in self._expected.blocks if b.id == self._active.moving)
        axis = quat_rotate(moving.pose.relative_to(self.frame_transform).rotation, (1.0, 0.0, 0.0))
        return (
            expected.quarter_turns * math.pi / 2 - math.atan2(axis[1], axis[0]) + math.pi
        ) % math.tau - math.pi

    def _capture_ready(self) -> bool:
        # Capture the settled full-pose goal rather than an intermediate pose
        # crossed during the pivot. The coordinator still checks semantic face
        # acceptance, its tighter face gap, and its measured pivot angle. Retain
        # the 0.75-degree yaw gate so a settled near miss gets a fine impulse.
        assert self._expected is not None
        if not self._is_settled() or abs(self._landing_yaw_error()) > CAPTURE_YAW_GATE_RAD:
            return False
        try:
            observed, _ = observe_lattice(
                self.session,
                self.frame_transform,
                self.plan.goal.pitch_m,
                position_tolerance_m=_GOAL_POSITION_TOLERANCE_M,
            )
        except ReconfigurationScenarioError:
            return False
        return observed == self._expected

    def _landing_pose_error(self) -> float:
        """Combine yaw correction with reachable position correction about the hinge."""
        assert self._active is not None and self._expected is not None
        assert self._controller is not None
        error = self._landing_yaw_error()
        moving = self.session.world.modules[ModuleInstanceId(self._active.moving)].pose
        expected = next(block for block in self._expected.blocks if block.id == self._active.moving)
        target = block_pose(expected, self.frame_transform, self.plan.goal.pitch_m).translation
        if vec_norm(vec_sub(target, moving.translation)) <= _GOAL_POSITION_TOLERANCE_M:
            return error
        # Each compiled online controller executes one pivot. Its measured
        # support-side hinge is the actual centre of the available motion.
        pivot = self.session.world.connector(
            self._controller.plan.actions[0].momentum.edge_hinge.fixed_connector
        ).world_pose.translation
        arm_x, arm_y = moving.translation[0] - pivot[0], moving.translation[1] - pivot[1]
        target_x, target_y = target[0] - pivot[0], target[1] - pivot[1]
        if math.hypot(arm_x, arm_y) > 1e-12 and math.hypot(target_x, target_y) > 1e-12:
            error += math.atan2(
                arm_x * target_y - arm_y * target_x, arm_x * target_x + arm_y * target_y
            )
        return error

    def _apply_landing_feedback(self) -> None:
        """Simulation control extension: bounded motor reaction after the brake.

        This is not a controller reproduced from the geometric planning paper.
        It uses only the pack's flywheel effort interface, with no root control.
        """
        assert self._active is not None and self._controller is not None
        telemetry = self._controller.current_telemetry
        if any(
            abs(speed) > PUBLISHED_FLYWHEEL_SPEED_CAP_RAD_S
            for _, speed in telemetry.flywheel_speeds_rad_s
        ):
            self._fail("Landing feedback exceeded the 20,000 RPM ceiling")
            return
        moving = self.session.world.modules[ModuleInstanceId(self._active.moving)]
        anchor = self.session.world.modules[ModuleInstanceId(self.plan.anchor)]
        error = self._landing_pose_error()
        rate = moving.angular_velocity_rad_s[2] - anchor.angular_velocity_rad_s[2]
        if self._recovery is not None:
            self._advance_recovery(telemetry.flywheel_speeds_rad_s[0][1])
            return
        if self._detect_stall(error, rate):
            return
        # Earlier overshoot must not leave integral effort fighting the current
        # correction after the cube contacts its landing support.
        if error * self._landing_integral < 0.0:
            self._landing_integral = 0.0
        integral = max(-0.5, min(0.5, self._landing_integral + error * self.dt_s))
        requested = 0.12 * error + 0.04 * integral - 0.008 * rate
        if abs(requested) <= 0.03 or error * requested <= 0.0:
            self._landing_integral = integral
        effort = max(
            -0.03, min(0.03, -(0.12 * error + 0.04 * self._landing_integral - 0.008 * rate))
        )
        self._landing_effort_nm = effort
        self.session.set_joint_commands(
            (
                JointCommand(
                    JointInstanceId(f"{self._active.moving}/flywheel_spin"),
                    ControlMode.EFFORT,
                    effort,
                ),
            )
        )
        self._detail += f"; landing feedback {effort:.4f} N m"

    def _detect_stall(self, error: float, rate: float) -> bool:
        """Start a recovery impulse once the cube rests short of its target."""
        assert self._active is not None
        now = self.session.world.time_s
        if abs(error) <= CAPTURE_YAW_GATE_RAD or abs(rate) >= STALL_RATE_RAD_S:
            self._stall_since = None
            return False
        if self._stall_since is None:
            self._stall_since = now
            return False
        if now - self._stall_since < STALL_HOLD_S:
            return False
        if self._recoveries_this_pivot >= MAX_RECOVERY_IMPULSES:
            self._fail(
                f"{self._active.moving} stalled {math.degrees(abs(error)):.1f} degrees short "
                f"of its landing after {self._recoveries_this_pivot} recovery impulses"
            )
            return True
        # Braking transfers the flywheel's momentum to the cube in the
        # flywheel's spin direction; the landing law's sign convention gives
        # the correcting direction as the sign of the yaw error.
        direction = 1 if error > 0 else -1
        fraction = min(1.0, abs(error) / (math.pi / 2))
        target_rad_s = (
            FINE_RECOVERY_RPM * math.tau / 60.0
            if abs(error) <= STALL_ERROR_RAD
            else max(
                RECOVERY_MIN_RPM * math.tau / 60.0,
                self.quarter_speed_rad_s * math.sqrt(fraction),
            )
        )
        self._recovery = ("spinup", target_rad_s, direction)
        rpm = from_si(target_rad_s, "rpm", kind=QuantityKind.ANGULAR_VELOCITY)
        self._recoveries_this_pivot += 1
        self._recoveries_total += 1
        self._stall_since = None
        self._decision(
            "recovery",
            f"{self._active.moving} stalled {math.degrees(error):+.1f} degrees from its landing; "
            f"impulse {self._recoveries_this_pivot}/{MAX_RECOVERY_IMPULSES} at {rpm:.0f} RPM",
        )
        self._advance_recovery(None)
        return True

    def _advance_recovery(self, flywheel_rad_s: float | None) -> None:
        """Spin the flywheel gently (below breakaway), then brake it hard."""
        assert self._active is not None and self._recovery is not None
        stage, target, direction = self._recovery
        speed = 0.0 if flywheel_rad_s is None else flywheel_rad_s
        inertia, dt = PUBLISHED_FLYWHEEL_AXIAL_INERTIA_KG_M2, self.dt_s
        effort = 0.0
        if stage == "spinup":
            remaining = target - direction * speed
            # Joint damping makes the last fraction asymptotic: accept being close.
            if remaining <= RECOVERY_SPINUP_TOLERANCE_RAD_S:
                self._recovery = ("brake", target, direction)
                stage = "brake"
            else:
                effort = direction * min(PUBLISHED_SPINUP_EFFORT_CAP_NM, inertia * remaining / dt)
        if stage == "brake":
            if abs(speed) <= RECOVERY_SETTLED_RAD_S:
                self._recovery = None
                self._landing_integral = 0.0
                effort = 0.0
            else:
                magnitude = min(PUBLISHED_BRAKE_EFFORT_CAP_NM, inertia * abs(speed) / dt)
                effort = -math.copysign(magnitude, speed)
        self._landing_effort_nm = effort
        self.session.set_joint_commands(
            (
                JointCommand(
                    JointInstanceId(f"{self._active.moving}/flywheel_spin"),
                    ControlMode.EFFORT,
                    effort,
                ),
            )
        )
        self._detail += f"; recovery {stage} {effort:.4f} N m"

    def _is_settled(self) -> bool:
        return all(
            vec_norm(module.linear_velocity_m_s) <= 0.01
            and vec_norm(module.angular_velocity_rad_s) <= 0.15
            for module in self.session.world.modules.values()
        )

    def _start_recovery(self, state: LatticeState) -> None:
        if self._replans >= 3:
            self._fail("Exhausted three settled-state replanning attempts")
            return
        self._replans += 1
        self._revision += 1
        self._remaining.clear()
        self._expected = None
        self._search_state = state
        self._search = recovery_search(state, self.plan.goal, self.plan.anchor)
        self._detail = "Replanning from the measured settled lattice"
        self._decision("replanning", self._detail)

    def _advance_search(self) -> None:
        assert self._search is not None
        start = perf_counter()
        try:
            expansions = next(self._search)
            self._detail = f"Recovery search: {expansions}/4000 expansions"
        except StopIteration as result:
            # Preserve the generator's declared return type across StopIteration.
            route = cast(tuple[LatticePivot, ...], result.value)
            self._search = None
            try:
                measured, _ = observe_lattice(
                    self.session, self.frame_transform, self.plan.goal.pitch_m
                )
            except ReconfigurationScenarioError as error:
                self._fail(str(error))
                return
            if measured != self._search_state:
                self._start_recovery(measured)
                return
            self._remaining = list(route)
            self._wait_since = self.session.world.time_s
            self._decision("replanned", f"Recovery found {len(self._remaining)} pivots")
        except LatticePlanningError as error:
            self._fail(str(error))
        finally:
            self._planning_time_s = max(self._planning_time_s, (perf_counter() - start))

    def _record_phase(self, phase: str) -> None:
        if self._active is None:
            return
        now = self.session.world.time_s
        if self._history and self._history[-1].ended_at_s is None:
            self._history[-1] = self._history[-1].model_copy(update={"ended_at_s": now})
        self._history.append(
            LatticeActionRecord(
                index=self._completed,
                moving=self._active.moving,
                source=self._active.source,
                destination=self._active.destination,
                turns=self._active.turns,
                phase=phase,
                started_at_s=now,
                detail=self._detail,
                ended_at_s=now if phase in {"verified", "failed"} else None,
            )
        )

    def _decision(self, kind: str, detail: str) -> None:
        self._decisions.append(
            PlannerDecision(
                sequence=len(self._decisions),
                time_s=self.session.world.time_s,
                kind=kind,
                detail=detail,
            )
        )

    def _fail(self, detail: str) -> None:
        self._phase = ReconfigurationPhase.FAILED
        self._detail = detail
        self._search = None
        self._recovery = None
        self._record_phase("failed")
        self.session.clear_joint_commands()
        self._landing_effort_nm = 0.0
        self._decision("failed", detail)
