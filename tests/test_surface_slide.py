"""Sliding point connectors over a surface (docs/reference/continuous-docking.md 11, A2, A3)."""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from modsim_robotics.backends.base import (
    BackendCapabilities,
    BackendError,
    ConnectionOutcome,
    ConnectionRequest,
    ConnectionRetarget,
)
from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.events import DockCommitted, UndockCommitted
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    ConstraintHandle,
    connection_id,
)
from modsim_robotics.core.snapshot import BackendStateSnapshot, JointState
from modsim_robotics.core.surface import central_angle
from modsim_robotics.core.transforms import (
    Transform,
    Vec3,
    vec_dot,
    vec_norm,
    vec_normalize,
    vec_scale,
    vec_sub,
)
from modsim_robotics.robot_packs.schema import (
    PhysicalConnectionSpec,
    PhysicalConstraintType,
    RobotPack,
    SurfaceDriveSpec,
    SurfaceRealization,
)
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics.runtime.surface_slide import (
    SurfaceSlideCommand,
    SurfaceSlideError,
    differential_slide_command,
)
from surface_fixtures import (
    MIN_SEPARATION_RAD,
    NODE,
    RADIUS_M,
    strut_id,
    strut_pose,
    surface_pack,
    surface_scene,
)

SHELL = ConnectorInstanceId("node_0/shell")
DOWN: Vec3 = (0.0, 0.0, -1.0)


def upper(index: int) -> ConnectorInstanceId:
    return ConnectorInstanceId(f"strut_{index}/upper")


def link(index: int) -> ConnectionId:
    return connection_id(upper(index), SHELL)


def direction(polar_rad: float, azimuth_rad: float = 0.0) -> Vec3:
    return (
        math.sin(polar_rad) * math.cos(azimuth_rad),
        math.sin(polar_rad) * math.sin(azimuth_rad),
        -math.cos(polar_rad),
    )


def docked(
    pack: RobotPack, *normals: Vec3, adapter: MockBackendAdapter | None = None
) -> RuntimeSession:
    session = RuntimeSession.create(
        pack, surface_scene(*(strut_pose(n) for n in normals)), adapter or MockBackendAdapter()
    )
    for index in range(len(normals)):
        session.request_dock(upper(index), SHELL)
    events = session.step(0.0)
    assert sum(isinstance(event, DockCommitted) for event in events) == len(normals)
    return session


def normal_of(session: RuntimeSession, index: int) -> Vec3:
    attachment = session.world.surface_attachment(link(index))
    assert attachment is not None
    return attachment.normal_local


def toward(session: RuntimeSession, index: int, target: Vec3, speed: float) -> SurfaceSlideCommand:
    """Return a command moving strut ``index`` along the great circle toward ``target``."""
    attachment = session.world.surface_attachment(link(index))
    assert attachment is not None
    normal = attachment.normal_local
    tangent = vec_normalize(vec_sub(target, vec_scale(normal, vec_dot(target, normal))))
    x_axis = attachment.frame_local.apply_direction((1.0, 0.0, 0.0))
    y_axis = attachment.frame_local.apply_direction((0.0, 1.0, 0.0))
    return SurfaceSlideCommand(
        tangential_velocity_m_s=(speed * vec_dot(tangent, x_axis), speed * vec_dot(tangent, y_axis))
    )


class _BallCapableMock(MockBackendAdapter):
    """A test double that accepts ball requests, only to reach the A3 slide check."""

    __slots__ = ()

    def capabilities(self) -> BackendCapabilities:
        base = super().capabilities()
        return replace(
            base,
            supported_constraint_types=frozenset(
                {PhysicalConstraintType.FIXED, PhysicalConstraintType.BALL}
            ),
        )

    def create_physical_connection(self, request: ConnectionRequest) -> ConnectionOutcome:
        if request.physical_connection.constraint is PhysicalConstraintType.BALL:
            request = replace(
                request,
                physical_connection=PhysicalConnectionSpec(constraint=PhysicalConstraintType.FIXED),
            )
        return super().create_physical_connection(request)


# ----------------------------------------------------------------------
# validation (A3)
# ----------------------------------------------------------------------


def test_only_driven_fixed_connections_accept_slide_commands(example_pack: RobotPack) -> None:
    static = docked(surface_pack(example_pack, realizations=("static_fixed",)), DOWN)
    with pytest.raises(SurfaceSlideError, match="static_fixed"):
        static.set_surface_slide(link(0), SurfaceSlideCommand((0.01, 0.0)))

    ball = docked(
        surface_pack(example_pack, realizations=("ball", "static_fixed")),
        DOWN,
        adapter=_BallCapableMock(),
    )
    runtime = ball.world.connections[link(0)]
    assert runtime.realization is SurfaceRealization.BALL
    assert runtime.constraint is PhysicalConstraintType.BALL
    with pytest.raises(SurfaceSlideError, match="'ball', which cannot be driven"):
        ball.set_surface_slide(link(0), SurfaceSlideCommand((0.01, 0.0)))


def test_invalid_slide_commands_are_rejected(example_pack: RobotPack) -> None:
    session = docked(surface_pack(example_pack), DOWN)
    with pytest.raises(SurfaceSlideError, match="no active connection"):
        session.set_surface_slide(ConnectionId("nope"), SurfaceSlideCommand())
    with pytest.raises(SurfaceSlideError, match="finite"):
        session.set_surface_slide(link(0), SurfaceSlideCommand((math.nan, 0.0)))
    with pytest.raises(SurfaceSlideError, match="finite"):
        session.set_surface_slide(link(0), SurfaceSlideCommand((0.0, 0.0), math.inf))


# ----------------------------------------------------------------------
# motion
# ----------------------------------------------------------------------


def test_a_slide_moves_the_strut_along_the_surface_without_events(
    example_pack: RobotPack,
) -> None:
    session = docked(surface_pack(example_pack), DOWN)
    before_events = len(session.world.event_log)
    start = normal_of(session, 0)
    speed, dt, steps = 0.01, 0.001, 1000

    session.set_surface_slide(link(0), toward(session, 0, (1.0, 0.0, 0.0), speed))
    for _ in range(steps):
        session.step(dt)
    # Each step's retarget is measured at the next ingest; a zero step only observes.
    session.step(0.0)

    assert len(session.world.event_log) == before_events
    travelled = central_angle(start, normal_of(session, 0))
    assert travelled == pytest.approx(speed * dt * steps / RADIUS_M, rel=1e-9)
    attachment = session.world.surface_attachment(link(0))
    assert attachment is not None
    assert attachment.seat_gap_m == pytest.approx(0.0, abs=1e-9)
    assert session.world.modules[NODE].pose.is_close(Transform.identity())


def test_a_spin_command_turns_the_strut_about_the_normal(example_pack: RobotPack) -> None:
    session = docked(surface_pack(example_pack), DOWN)
    before = session.world.surface_attachment(link(0))
    assert before is not None

    session.set_surface_slide(link(0), SurfaceSlideCommand((0.0, 0.0), 1.0))
    for _ in range(50):
        session.step(0.01)
    session.step(0.0)

    after = session.world.surface_attachment(link(0))
    assert after is not None
    assert after.spin_rad - before.spin_rad == pytest.approx(0.5, abs=1e-9)
    assert central_angle(before.normal_local, after.normal_local) == pytest.approx(0.0, abs=1e-12)


def test_clearing_and_undocking_stop_the_slide(example_pack: RobotPack) -> None:
    session = docked(surface_pack(example_pack), DOWN)
    session.set_surface_slide(link(0), SurfaceSlideCommand((0.01, 0.0)))
    session.clear_surface_slide()
    start = normal_of(session, 0)
    session.step(0.1)
    session.step(0.0)
    assert central_angle(start, normal_of(session, 0)) == pytest.approx(0.0, abs=1e-12)

    session.set_surface_slide(link(0), SurfaceSlideCommand((0.01, 0.0)))
    session.request_undock(link(0))
    session.step(0.1)
    assert link(0) not in session.surface_slides.commands


def _redocking_pack(example_pack: RobotPack) -> RobotPack:
    """No cooldown, so the same pair can release and re-dock in one docking pass."""
    return surface_pack(
        example_pack,
        magnet={
            "docking_policy": {
                "auto_latch": False,
                "alignment": "measured",
                "redock_cooldown_s": None,
                "break_force_n": None,
            }
        },
    )


def test_a_release_and_redock_in_one_step_drops_the_slide(example_pack: RobotPack) -> None:
    # Regression for review finding K1: the connection id and the backend
    # handle are both pair-derived, so the re-formed connection looks the same.
    session = docked(_redocking_pack(example_pack), DOWN)
    session.set_surface_slide(link(0), SurfaceSlideCommand((0.01, 0.0)))
    for _ in range(5):
        session.step(0.1)

    session.request_undock(link(0))
    session.request_dock(upper(0), SHELL)
    events = session.step(0.1)
    kinds = [type(event) for event in events]
    assert UndockCommitted in kinds
    assert DockCommitted in kinds
    assert link(0) in session.world.connections
    assert link(0) not in session.surface_slides.commands

    session.step(0.0)
    start = normal_of(session, 0)
    for _ in range(5):
        session.step(0.1)
    session.step(0.0)
    # Compare vectors: acos in central_angle turns ulp differences into ~1e-8.
    assert normal_of(session, 0) == pytest.approx(start, abs=1e-12)


def test_a_release_outside_the_step_is_caught_by_the_commit_time(
    example_pack: RobotPack,
) -> None:
    session = docked(_redocking_pack(example_pack), DOWN)
    session.set_surface_slide(link(0), SurfaceSlideCommand((0.01, 0.0)))
    session.step(0.1)

    # A docking pass run directly is not part of any step's events.
    session.request_undock(link(0))
    released = session.process_docking()
    assert any(isinstance(event, UndockCommitted) for event in released)
    session.request_dock(upper(0), SHELL)
    session.step(0.1)
    assert link(0) in session.world.connections
    assert link(0) not in session.surface_slides.commands


# ----------------------------------------------------------------------
# separation while sliding (A2)
# ----------------------------------------------------------------------


def test_a_slide_toward_a_neighbour_stops_at_the_minimum_separation(
    example_pack: RobotPack,
) -> None:
    session = docked(surface_pack(example_pack), DOWN, direction(math.radians(80.0)))

    # 0.05 m/s for 0.5 s is about 24 degrees, enough to cross the 60 degree limit.
    session.set_surface_slide(link(1), toward(session, 1, DOWN, 0.05))
    session.step(0.5)
    clamps = session.surface_slide_report.clamps
    session.step(0.0)

    angle = central_angle(normal_of(session, 0), normal_of(session, 1))
    assert angle == pytest.approx(MIN_SEPARATION_RAD, abs=1e-9)
    assert angle >= MIN_SEPARATION_RAD - 1e-12
    assert len(clamps) == 1
    assert (clamps[0].connection_id, clamps[0].neighbour) == (link(1), link(0))
    assert 0.0 < clamps[0].allowed_fraction < 1.0

    session.step(0.5)
    session.step(0.0)
    assert central_angle(normal_of(session, 0), normal_of(session, 1)) == pytest.approx(
        MIN_SEPARATION_RAD, abs=1e-9
    )


def test_a_strut_inside_the_boundary_may_only_move_away(example_pack: RobotPack) -> None:
    adapter = MockBackendAdapter()
    session = docked(
        surface_pack(example_pack), DOWN, direction(math.radians(80.0)), adapter=adapter
    )
    # Push strut 1 inside the boundary, as physics might.
    adapter.set_module_pose(strut_id(1), strut_pose(direction(math.radians(50.0))))
    session.step(0.0)
    inside = central_angle(normal_of(session, 0), normal_of(session, 1))
    assert inside == pytest.approx(math.radians(50.0), abs=1e-9)

    session.set_surface_slide(link(1), toward(session, 1, DOWN, 0.01))
    session.step(0.1)
    session.step(0.0)
    assert central_angle(normal_of(session, 0), normal_of(session, 1)) == pytest.approx(
        inside, abs=1e-12
    )

    session.set_surface_slide(link(1), toward(session, 1, (1.0, 0.0, 0.0), 0.01))
    session.step(0.1)
    session.step(0.0)
    assert central_angle(normal_of(session, 0), normal_of(session, 1)) > inside


def test_two_struts_closing_in_one_step_resolve_deterministically(
    example_pack: RobotPack,
) -> None:
    def run() -> tuple[Vec3, Vec3]:
        a, b = direction(math.radians(40.0), 0.0), direction(math.radians(40.0), math.pi)
        session = docked(surface_pack(example_pack), a, b)
        session.set_surface_slide(link(0), toward(session, 0, b, 0.05))
        session.set_surface_slide(link(1), toward(session, 1, a, 0.05))
        session.step(0.5)
        session.step(0.0)
        first, second = normal_of(session, 0), normal_of(session, 1)
        assert central_angle(first, second) >= MIN_SEPARATION_RAD - 1e-9
        return first, second

    first = run()
    for _ in range(3):
        again = run()
        assert vec_norm(vec_sub(again[0], first[0])) == 0.0
        assert vec_norm(vec_sub(again[1], first[1])) == 0.0


# ----------------------------------------------------------------------
# differential drive model
# ----------------------------------------------------------------------


def test_the_differential_drive_model_maps_wheel_rates_to_a_slide() -> None:
    drive = SurfaceDriveSpec(
        left_joint="wheel_left", right_joint="wheel_right", wheel_radius_m=0.01, track_m=0.05
    )

    straight = differential_slide_command(drive, 2.0, 2.0)
    assert straight.tangential_velocity_m_s == pytest.approx((0.02, 0.0))
    assert straight.spin_rate_rad_s == pytest.approx(0.0)

    turning = differential_slide_command(drive, -1.0, 1.0)
    assert turning.tangential_velocity_m_s == pytest.approx((0.0, 0.0))
    assert turning.spin_rate_rad_s == pytest.approx(0.02 / 0.05)


def _tro_eq_7(
    wheel_radius_m: float, node_radius_m: float, wheel_interval_m: float, left: float, right: float
) -> tuple[float, float]:
    """T-RO 2023 Eq. 7, as printed: the vehicle's forward and steering rates about its node.

    [w_f]   [ r_w / sqrt(4 r_n^2 - l_w^2)   r_w / sqrt(4 r_n^2 - l_w^2) ] [w_l]
    [w_s] = [ -r_w / l_w                    r_w / l_w                   ] [w_r]
    """
    gain = wheel_radius_m / math.sqrt(4.0 * node_radius_m**2 - wheel_interval_m**2)
    return (
        gain * left + gain * right,
        -wheel_radius_m / wheel_interval_m * left + wheel_radius_m / wheel_interval_m * right,
    )


@pytest.mark.parametrize(
    ("radius_m", "track_m", "left", "right"),
    [
        (0.06, 0.048, 2.0944, 2.0944),  # FreeSN at 20 RPM
        (0.06, 0.048, -1.0, 1.0),
        (0.06, 0.048, 0.3, 1.7),
        (0.12, 0.056, 2.0, -0.5),
        (0.05, 0.099, 1.0, 1.0),  # contacts almost on the equator
    ],
)
def test_on_a_sphere_the_drive_model_is_t_ro_equation_7(
    radius_m: float, track_m: float, left: float, right: float
) -> None:
    """The forward roll turns the strut at the contact-point radius, not at R.

    The command's tangential velocity is the attachment point's speed on the
    sphere, so the strut's angular rate about the centre is that speed over R.
    """
    drive = SurfaceDriveSpec(
        left_joint="wheel_left", right_joint="wheel_right", wheel_radius_m=0.01, track_m=track_m
    )
    command = differential_slide_command(drive, left, right, sphere_radius_m=radius_m)
    forward_rate, steering_rate = _tro_eq_7(0.01, radius_m, track_m, left, right)
    assert command.tangential_velocity_m_s[0] / radius_m == pytest.approx(forward_rate, rel=1e-12)
    assert command.tangential_velocity_m_s[1] == 0.0
    assert command.spin_rate_rad_s == pytest.approx(steering_rate, rel=1e-12, abs=1e-15)


def test_a_track_as_wide_as_the_sphere_has_no_contact_radius() -> None:
    drive = SurfaceDriveSpec(
        left_joint="wheel_left", right_joint="wheel_right", wheel_radius_m=0.01, track_m=0.12
    )
    with pytest.raises(SurfaceSlideError, match="cannot rest on a sphere"):
        differential_slide_command(drive, 1.0, 1.0, sphere_radius_m=0.06)


# ----------------------------------------------------------------------
# wheel-driven slides (section 11)
# ----------------------------------------------------------------------

WHEEL_RADIUS_M = 0.01
TRACK_M = 0.056


class _WheelReportingMock(MockBackendAdapter):
    """The mock, reporting strut 0's wheel rates as ``rates`` (left, right).

    The mock has no articulated kinematics, so it reports no joint state of
    its own; this double adds the two wheel velocities a real backend would.
    """

    __slots__ = ("rates",)

    def __init__(self, left: float, right: float) -> None:
        super().__init__()
        self.rates = (left, right)

    def snapshot(self) -> BackendStateSnapshot:
        snapshot = super().snapshot()
        left, right = self.rates
        joints = {
            strut_id(0): {
                "wheel_left": JointState(velocity=left),
                "wheel_right": JointState(velocity=right),
            }
        }
        return replace(snapshot, joint_states=joints)


def test_a_wheel_driven_slide_integrates_the_measured_wheel_rates(
    example_pack: RobotPack,
) -> None:
    """On a kinematic backend the slide is exactly the wheels' odometry on the sphere."""
    adapter = _WheelReportingMock(2.0, 2.0)
    session = docked(surface_pack(example_pack), DOWN, adapter=adapter)
    start = session.world.surface_attachment(link(0))
    assert start is not None

    # T-RO Eq. 7: the strut turns about the centre at r (wl + wr) / sqrt(4 R^2 - track^2).
    turn_rate = WHEEL_RADIUS_M * (2.0 + 2.0) / math.sqrt(4 * RADIUS_M**2 - TRACK_M**2)
    command = session.drive_surface_slide_from_wheels(link(0))
    assert command.tangential_velocity_m_s == pytest.approx((turn_rate * RADIUS_M, 0.0))
    dt, steps = 0.01, 50
    for _ in range(steps):
        session.step(dt)
    # The wheels change: the next steps follow the new rates.
    adapter.rates = (-1.0, 1.0)
    for _ in range(steps):
        session.step(dt)
    adapter.rates = (0.0, 0.0)
    session.step(dt)  # measures the last retarget; the wheels are now still

    end = session.world.surface_attachment(link(0))
    assert end is not None
    spin = WHEEL_RADIUS_M * 2.0 / TRACK_M * dt * steps
    assert central_angle(start.normal_local, end.normal_local) == pytest.approx(
        turn_rate * dt * steps, rel=1e-9
    )
    heading = start.frame_local.apply_direction((1.0, 0.0, 0.0))
    moved = vec_sub(end.frame_local.translation, start.frame_local.translation)
    assert vec_dot(moved, heading) > 0.0, "positive wheel rates slide along +x"
    assert end.spin_rad - start.spin_rad == pytest.approx(spin, abs=1e-9)
    assert link(0) in session.surface_slides.wheel_driven


def test_an_explicit_command_or_a_clear_ends_wheel_driving(example_pack: RobotPack) -> None:
    session = docked(surface_pack(example_pack), DOWN, adapter=_WheelReportingMock(1.0, 1.0))
    session.drive_surface_slide_from_wheels(link(0))

    session.set_surface_slide(link(0), SurfaceSlideCommand((0.0, 0.0), 0.5))
    session.step(0.01)
    assert link(0) not in session.surface_slides.wheel_driven
    assert session.surface_slides.commands[link(0)] == SurfaceSlideCommand((0.0, 0.0), 0.5)

    session.drive_surface_slide_from_wheels(link(0))
    session.clear_surface_slide()
    assert not session.surface_slides.wheel_driven
    assert not session.surface_slides.commands


def test_wheel_driving_needs_a_drive_model_and_reported_wheels(example_pack: RobotPack) -> None:
    undriven = docked(
        surface_pack(example_pack, articulated=False),
        DOWN,
        adapter=_WheelReportingMock(1.0, 1.0),
    )
    with pytest.raises(SurfaceSlideError, match="surface_drive"):
        undriven.drive_surface_slide_from_wheels(link(0))

    unreported = docked(surface_pack(example_pack), DOWN)
    with pytest.raises(SurfaceSlideError, match="reports no velocity"):
        unreported.drive_surface_slide_from_wheels(link(0))
    assert not unreported.surface_slides.commands

    static = docked(
        surface_pack(example_pack, realizations=("static_fixed",)),
        DOWN,
        adapter=_WheelReportingMock(1.0, 1.0),
    )
    with pytest.raises(SurfaceSlideError, match="static_fixed"):
        static.drive_surface_slide_from_wheels(link(0))


# ----------------------------------------------------------------------
# refused retargets (section 7.2)
# ----------------------------------------------------------------------


class _RefusingMock(MockBackendAdapter):
    """Refuses every retarget of one handle; the rest of a batch goes through.

    ``reason`` is what ``refusal_reason`` gives for the refused handle. With
    ``None`` it says nothing, and the driver falls back to a fixed detail.
    """

    __slots__ = ("calls", "reason", "refuse")

    def __init__(self) -> None:
        super().__init__()
        self.refuse: ConstraintHandle | None = None
        self.reason: str | None = None
        self.calls: list[tuple[ConstraintHandle, ...]] = []

    def refusal_reason(self, update: ConnectionRetarget) -> str | None:
        if update.handle == self.refuse:
            return self.reason
        return super().refusal_reason(update)

    def retarget_physical_connections(
        self, updates: tuple[ConnectionRetarget, ...]
    ) -> tuple[bool, ...]:
        self.calls.append(tuple(update.handle for update in updates))
        flags = tuple(update.handle != self.refuse for update in updates)
        if not all(flags):
            return flags
        return super().retarget_physical_connections(updates)


@pytest.mark.parametrize(
    ("reason", "detail"),
    [
        ("test double refuses this handle", "test double refuses this handle"),
        (None, "backend refused the retarget"),
    ],
)
def test_a_refused_retarget_is_dropped_reported_and_the_rest_resent(
    example_pack: RobotPack, reason: str | None, detail: str
) -> None:
    adapter = _RefusingMock()
    adapter.reason = reason
    session = docked(surface_pack(example_pack), DOWN, direction(2.0), adapter=adapter)
    refused = session.world.connections[link(0)].constraint_handle
    kept = session.world.connections[link(1)].constraint_handle
    adapter.refuse = refused
    for index in (0, 1):
        session.set_surface_slide(link(index), SurfaceSlideCommand((0.01, 0.0)))
    start = (normal_of(session, 0), normal_of(session, 1))

    session.step(0.1)  # must not raise
    report = session.surface_slide_report
    session.step(0.0)

    assert adapter.calls == [(refused, kept), (kept,)]
    assert [refusal.connection_id for refusal in report.refusals] == [link(0)]
    # The backend's own reason is passed through when it gives one.
    assert report.refusals[0].detail == detail
    assert link(0) not in session.surface_slides.commands
    assert link(1) in session.surface_slides.commands
    assert normal_of(session, 0) == pytest.approx(start[0], abs=1e-12)
    assert central_angle(start[1], normal_of(session, 1)) > 1e-3

    adapter.calls.clear()
    session.step(0.1)
    assert adapter.calls == [(kept,)]
    assert session.surface_slide_report.refusals == ()


class _MiscountingMock(MockBackendAdapter):
    __slots__ = ()

    def retarget_physical_connections(
        self, updates: tuple[ConnectionRetarget, ...]
    ) -> tuple[bool, ...]:
        return (True,) * (len(updates) + 1)


def test_a_retarget_result_of_the_wrong_length_raises(example_pack: RobotPack) -> None:
    session = docked(surface_pack(example_pack), DOWN, adapter=_MiscountingMock())
    session.set_surface_slide(link(0), SurfaceSlideCommand((0.01, 0.0)))
    with pytest.raises(BackendError, match="different number of results"):
        session.step(0.1)
