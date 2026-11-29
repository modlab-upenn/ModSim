"""FreeSN continuous-docking demos on MuJoCo (docs/freesn.md).

Two scenes use the FreeSN Robot Pack in ``examples/robot_packs/freesn``:

``node``
    One node and two struts. Both struts dock on the shell (``driven_fixed``,
    nominal snap). Strut 0 drives forward on its wheels and strut 1 turns in
    place, both as wheel-driven slides that follow the measured wheel rates.
    Then both lift their magnets at the rated 0.87 mm/s. Each connection is
    released once its magnet height passes 3 mm, the interim rule until the
    magnet force curve F(h) is modelled, and neither strut docks again while
    its magnets stay lifted.

``triangle``
    Three nodes and three struts in an equilateral triangle, each strut on
    its node-centre line. The two struts on node 0 drive on their wheels in
    the triangle's plane, which turns the triangle about node 0.

Gravity is off: every module floats on a free joint, and a FreeSN structure
on the ground needs contact with a floor that these scenes leave out.

Examples::

    python examples/scenarios/freesn_demos.py node
    python examples/scenarios/freesn_demos.py triangle

    # watch in the MuJoCo viewer (macOS: use mjpython instead of python)
    mjpython examples/scenarios/freesn_demos.py triangle --view
"""

from __future__ import annotations

import argparse
import contextlib
import math
import time
from collections.abc import Callable, Generator, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from modsim.core.entities import JointCommand
from modsim.core.events import ConnectorOverloaded, DockCommitted, Event, UndockCommitted
from modsim.core.ids import ConnectionId, ConnectorInstanceId, JointInstanceId, ModuleInstanceId
from modsim.core.scene import ModulePlacement, SceneSpec, WorldSettings
from modsim.core.surface import central_angle
from modsim.core.transforms import (
    Transform,
    Vec3,
    angle_between,
    minimal_rotation,
    quat_from_axis_angle,
    quat_multiply,
    vec_add,
    vec_cross,
    vec_dot,
    vec_norm,
    vec_normalize,
    vec_scale,
    vec_sub,
)
from modsim.robot_packs import LoadedRobotPack, RobotPackLoader
from modsim.robot_packs.schema import ControlMode
from modsim.runtime.session import RuntimeSession

PACK = Path(__file__).resolve().parents[1] / "robot_packs" / "freesn"
NODE_TYPE = "freesn_node"
STRUT_TYPE = "freesn_strut"

SHELL_RADIUS_M = 0.06
"""120 mm shell (both papers)."""
STRUT_CENTRE_TO_NODE_M = 0.0934908597
"""Strut centre to node centre when seated: the wheel and caster contacts on the shell."""
WHEEL_RADIUS_M = 0.01
TRACK_M = 0.048
"""The wheels' contact points on the shell, 48 mm apart (T-RO Eq. 7, l_w)."""
WHEEL_EFFORT_NM = 2.0944e-4
"""Full wheel effort: over the 1e-4 N m s joint damping, the 20 RPM rated speed."""
LIFT_EFFORT_N = 87.0
"""Full lift effort: less the 20 N friction loss, over the damping, the 0.87 mm/s rated speed."""
STEP_S = 0.001
UP: Vec3 = (0.0, 0.0, 1.0)


def strut_pose(
    normal: Vec3,
    *,
    connector: str = "upper",
    spin_rad: float = 0.0,
    centre: Vec3 = (0.0, 0.0, 0.0),
) -> Transform:
    """Return a strut pose that seats ``connector`` on the node at ``centre``.

    ``normal`` is the outward shell normal at the attachment. The ``upper``
    connector faces the strut's +z and the ``lower`` one its -z, so the strut's
    z axis points into the node for ``upper`` and out of it for ``lower``.
    ``spin_rad`` turns the strut about that axis.
    """
    n = vec_normalize(normal)
    z_axis = vec_scale(n, -1.0) if connector == "upper" else n
    rotation = quat_multiply(
        quat_from_axis_angle(z_axis, spin_rad), minimal_rotation((0.0, 0.0, 1.0), z_axis)
    )
    return Transform(
        translation=vec_add(centre, vec_scale(n, STRUT_CENTRE_TO_NODE_M)), rotation=rotation
    )


def strut_between(upper_node: Vec3, lower_node: Vec3, *, plane_normal: Vec3 = UP) -> Transform:
    """Return a strut on the line between two node centres, ``upper`` facing ``upper_node``.

    The strut's x axis lies in the plane with normal ``plane_normal``, so its
    wheels, side by side along the strut's y, drive within that plane.
    """
    axis = vec_normalize(vec_sub(upper_node, lower_node))
    rotation = minimal_rotation((0.0, 0.0, 1.0), axis)
    x_now = Transform(rotation=rotation).apply_direction((1.0, 0.0, 0.0))
    x_want = vec_normalize(vec_cross(plane_normal, axis))
    turn = math.atan2(vec_dot(vec_cross(x_now, x_want), axis), vec_dot(x_now, x_want))
    rotation = quat_multiply(quat_from_axis_angle(axis, turn), rotation)
    middle = vec_scale(vec_add(upper_node, lower_node), 0.5)
    return Transform(translation=middle, rotation=rotation)


def _joint(strut: ModuleInstanceId, name: str) -> JointInstanceId:
    return JointInstanceId(f"{strut}/{name}")


def _wheels(
    session: RuntimeSession, strut: ModuleInstanceId, connector: str
) -> tuple[JointInstanceId, JointInstanceId]:
    """Return the (left, right) wheel joints of one end of a strut, as its drive declares them.

    The drive's left wheel is the one on the attachment frame's +y, which the
    CAD calls ``*_right`` (docs/freesn.md), so the pack is read, not the names.
    """
    spec = session.world.connector_spec(ConnectorInstanceId(f"{strut}/{connector}"))
    assert spec.surface_drive is not None
    return (
        _joint(strut, spec.surface_drive.left_joint),
        _joint(strut, spec.surface_drive.right_joint),
    )


def _point_side(connection: ConnectionId) -> tuple[ModuleInstanceId, str]:
    """Return the strut and connector of a node/strut connection id."""
    strut_end = next(end for end in str(connection).split("<->") if not end.endswith("/shell"))
    module, connector = strut_end.split("/")
    return ModuleInstanceId(module), connector


def _wrap(angle: float) -> float:
    return math.remainder(angle, math.tau)


@dataclass(slots=True)
class _Odometry:
    """Wheel odometry of one strut end, integrated from the measured rates by T-RO Eq. 7.

    The vehicle turns about its node at ``r (wl + wr) / sqrt(4 R^2 - track^2)``
    and steers at ``r (wr - wl) / track``; the attachment point travels ``R``
    times the turn.
    """

    left: JointInstanceId
    right: JointInstanceId
    turn_rad: float = 0.0
    spin_rad: float = 0.0
    peak_rate_rad_s: float = 0.0

    @property
    def arc_m(self) -> float:
        return SHELL_RADIUS_M * self.turn_rad

    def add(self, session: RuntimeSession, dt_s: float) -> None:
        left = session.world.joint_state(self.left).velocity
        right = session.world.joint_state(self.right).velocity
        contact_diameter = math.sqrt(4.0 * SHELL_RADIUS_M**2 - TRACK_M**2)
        self.turn_rad += WHEEL_RADIUS_M * (left + right) / contact_diameter * dt_s
        self.spin_rad += WHEEL_RADIUS_M * (right - left) / TRACK_M * dt_s
        self.peak_rate_rad_s = max(self.peak_rate_rad_s, abs(left), abs(right))


class _Runner:
    """Steps a session, keeps its events and peak weld load, and paces an optional viewer."""

    def __init__(self, session: RuntimeSession, viewer: Any | None) -> None:
        self.session = session
        self.viewer = viewer
        self.events: list[Event] = []
        self.peak_force_n = 0.0
        self.peak_moment_nm = 0.0
        self._wall_start = time.perf_counter()
        self._sim_start = session.world.time_s

    def step(self, odometry: Sequence[_Odometry] = ()) -> tuple[Event, ...]:
        events = self.session.step(STEP_S)
        self.events.extend(events)
        for entry in odometry:
            entry.add(self.session, STEP_S)
        for wrench in self.session.adapter.snapshot().constraint_wrenches.values():
            self.peak_force_n = max(self.peak_force_n, wrench.force_magnitude_n)
            if wrench.torque_magnitude_nm is not None:
                self.peak_moment_nm = max(self.peak_moment_nm, wrench.torque_magnitude_nm)
        if self.viewer is not None:
            self._sync()
        return events

    def run(self, duration_s: float, odometry: Sequence[_Odometry] = ()) -> None:
        for _ in range(round(duration_s / STEP_S)):
            self.step(odometry)

    def _sync(self) -> None:
        sim_elapsed = self.session.world.time_s - self._sim_start
        wall_elapsed = time.perf_counter() - self._wall_start
        if sim_elapsed > wall_elapsed:
            time.sleep(sim_elapsed - wall_elapsed)
        assert self.viewer is not None
        self.viewer.sync()


@contextlib.contextmanager
def _maybe_viewer(session: RuntimeSession, view: bool) -> Generator[Any | None, None, None]:
    if not view:
        yield None
        return
    from modsim_backend_mujoco.viewer import (
        _managed_passive_viewer,  # pyright: ignore[reportPrivateUsage]
    )

    with _managed_passive_viewer(session.adapter, None) as viewer:  # type: ignore[arg-type]
        yield viewer


def _session(loaded: LoadedRobotPack, placements: list[ModulePlacement]) -> RuntimeSession:
    scene = SceneSpec.of(placements).with_world(
        WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), timestep_s=STEP_S)
    )
    return RuntimeSession.create(loaded, scene, "mujoco")


def _attachment_normal(session: RuntimeSession, connection: ConnectionId) -> Vec3:
    attachment = session.world.surface_attachment(connection)
    assert attachment is not None, connection
    return attachment.normal_local


def _attachment_spin(session: RuntimeSession, connection: ConnectionId) -> float:
    attachment = session.world.surface_attachment(connection)
    assert attachment is not None, connection
    return attachment.spin_rad


# ----------------------------------------------------------------------
# one node, two struts: dock, slide, spin, undock by lifting
# ----------------------------------------------------------------------

NODE = ModuleInstanceId("node_0")
DRIVER = ModuleInstanceId("strut_0")
"""Docks with its upper connector below the node and drives forward."""
SPINNER = ModuleInstanceId("strut_1")
"""Docks with its lower connector on the node's +x side and turns in place."""


@dataclass(slots=True)
class NodeDemoResult:
    """What the one-node demo measured. Angles in radians, lengths in metres, times in s."""

    docked: tuple[DockCommitted, ...]
    driver_connection: ConnectionId
    spinner_connection: ConnectionId
    driver_travel_m: float
    """Great-circle travel of the driving strut's attachment on the shell."""
    driver_odometry_m: float
    driver_spin_change_rad: float
    driver_peak_wheel_rate_rad_s: float
    spinner_spin_change_rad: float
    spinner_odometry_rad: float
    spinner_travel_m: float
    min_separation_rad: float
    """The smallest central angle between the two attachments while they slid."""
    drive_peak_force_n: float
    drive_peak_moment_nm: float
    lift_started_s: float
    releases: tuple[ConnectorOverloaded, ...]
    release_times_s: tuple[float, ...]
    redocks: int
    """Docks committed after the lift began: the magnet_lifted guard keeps this at 0."""
    other_overloads: int
    connections_at_end: int
    events: list[Event] = field(default_factory=list[Event])


def run_node_demo(
    *,
    drive_s: float = 1.0,
    settle_s: float = 1.0,
    lift_s: float = 4.0,
    hold_s: float = 0.5,
    view: bool = False,
) -> NodeDemoResult:
    """Dock two struts on one node, slide one and spin the other, then lift both off.

    ``settle_s`` lets the welds catch up with the slide targets once the wheels
    stop: they track a moving target with a lag of about 2 to 2.5 weld time
    constants (docs/continuous_docking.md 7.2), and 1 s brings the settled
    attachment within 1 um of the wheel odometry.
    """
    loaded = RobotPackLoader().load(PACK)
    session = _session(
        loaded,
        [
            ModulePlacement(NODE, NODE_TYPE, Transform.identity()),
            ModulePlacement(DRIVER, STRUT_TYPE, strut_pose((0.0, 0.0, -1.0))),
            ModulePlacement(SPINNER, STRUT_TYPE, strut_pose((1.0, 0.0, 0.0), connector="lower")),
        ],
    )
    try:
        with _maybe_viewer(session, view) as viewer:
            runner = _Runner(session, viewer)
            docked = tuple(e for e in runner.step() if isinstance(e, DockCommitted))
            by_strut = {_point_side(e.connection_id)[0]: e.connection_id for e in docked}
            driver, spinner = by_strut[DRIVER], by_strut[SPINNER]

            # Slide and spin on the wheels: the slides follow the measured rates.
            session.drive_surface_slide_from_wheels(driver)
            session.drive_surface_slide_from_wheels(spinner)
            driver_odometry = _Odometry(*_wheels(session, DRIVER, "upper"))
            spinner_odometry = _Odometry(*_wheels(session, SPINNER, "lower"))
            odometry = (driver_odometry, spinner_odometry)
            driver_start = _attachment_normal(session, driver)
            driver_spin = _attachment_spin(session, driver)
            spinner_start = _attachment_normal(session, spinner)
            spinner_spin = _attachment_spin(session, spinner)
            session.set_joint_commands(
                (
                    *(
                        JointCommand(j, ControlMode.EFFORT, WHEEL_EFFORT_NM)
                        for j in _wheels(session, DRIVER, "upper")
                    ),
                    JointCommand(
                        _wheels(session, SPINNER, "lower")[0], ControlMode.EFFORT, -WHEEL_EFFORT_NM
                    ),
                    JointCommand(
                        _wheels(session, SPINNER, "lower")[1], ControlMode.EFFORT, WHEEL_EFFORT_NM
                    ),
                )
            )
            min_separation = math.pi
            for _ in range(round(drive_s / STEP_S)):
                runner.step(odometry)
                min_separation = min(
                    min_separation,
                    central_angle(
                        _attachment_normal(session, driver), _attachment_normal(session, spinner)
                    ),
                )
            session.clear_joint_commands()
            runner.run(settle_s, odometry)
            drive_force, drive_moment = runner.peak_force_n, runner.peak_moment_nm

            driver_end = _attachment_normal(session, driver)
            spinner_end = _attachment_normal(session, spinner)
            driver_spin_change = _wrap(_attachment_spin(session, driver) - driver_spin)
            spinner_spin_change = _wrap(_attachment_spin(session, spinner) - spinner_spin)

            # Lift both magnet arrays: h = -q rises at 0.87 mm/s until each release.
            lift_started = session.world.time_s
            session.set_joint_commands(
                (
                    JointCommand(
                        _joint(DRIVER, "dof_lift_upper"), ControlMode.EFFORT, -LIFT_EFFORT_N
                    ),
                    JointCommand(
                        _joint(SPINNER, "dof_lift_lower"), ControlMode.EFFORT, -LIFT_EFFORT_N
                    ),
                )
            )
            mark = len(runner.events)
            runner.run(lift_s + hold_s)
            after_lift = runner.events[mark:]
    finally:
        session.shutdown()

    releases = tuple(
        e
        for e in after_lift
        if isinstance(e, ConnectorOverloaded) and e.quantity == "magnet_height"
    )
    return NodeDemoResult(
        docked=docked,
        driver_connection=driver,
        spinner_connection=spinner,
        driver_travel_m=angle_between(driver_start, driver_end) * SHELL_RADIUS_M,
        driver_odometry_m=driver_odometry.arc_m,
        driver_spin_change_rad=driver_spin_change,
        driver_peak_wheel_rate_rad_s=driver_odometry.peak_rate_rad_s,
        spinner_spin_change_rad=spinner_spin_change,
        spinner_odometry_rad=spinner_odometry.spin_rad,
        spinner_travel_m=angle_between(spinner_start, spinner_end) * SHELL_RADIUS_M,
        min_separation_rad=min_separation,
        drive_peak_force_n=drive_force,
        drive_peak_moment_nm=drive_moment,
        lift_started_s=lift_started,
        releases=releases,
        release_times_s=tuple(e.time_s for e in releases),
        redocks=sum(isinstance(e, DockCommitted) for e in after_lift),
        other_overloads=sum(
            isinstance(e, ConnectorOverloaded) and e.quantity != "magnet_height"
            for e in runner.events
        ),
        connections_at_end=len(session.world.connections),
        events=runner.events,
    )


# ----------------------------------------------------------------------
# three nodes, three struts: a triangle that turns about node 0
# ----------------------------------------------------------------------

TRIANGLE_EDGE_M = 2 * STRUT_CENTRE_TO_NODE_M
NODES = tuple(ModuleInstanceId(f"node_{index}") for index in range(3))
STRUTS = tuple(ModuleInstanceId(f"strut_{index}") for index in range(3))


@dataclass(slots=True)
class TriangleDemoResult:
    """What the triangle demo measured, relative to node 0."""

    docked: tuple[DockCommitted, ...]
    separation_rad: dict[ModuleInstanceId, float]
    """The central angle between the two attachments on each node, after docking."""
    turned_rad: dict[ModuleInstanceId, float]
    """How far nodes 1 and 2 turned about node 0's z axis, in node 0's frame."""
    odometry_rad: dict[ConnectionId, float]
    """Each node-0 strut's wheel odometry as an angle about node 0, signed along the turn."""
    edge_m: dict[ModuleInstanceId, float]
    """Distance from node 0 to nodes 1 and 2 at the end."""
    peak_force_n: float
    releases: int
    connections_at_end: int
    events: list[Event] = field(default_factory=list[Event])


def _relative_to_node_0(session: RuntimeSession, module: ModuleInstanceId) -> Transform:
    return session.world.module(module).pose.relative_to(session.world.module(NODES[0]).pose)


def run_triangle_demo(
    *, drive_s: float = 1.5, settle_s: float = 0.3, view: bool = False
) -> TriangleDemoResult:
    """Dock an equilateral triangle and turn it about node 0 on the wheels of node 0's struts."""
    loaded = RobotPackLoader().load(PACK)
    edge = TRIANGLE_EDGE_M
    centres: tuple[Vec3, ...] = (
        (0.0, 0.0, 0.0),
        (edge, 0.0, 0.0),
        (edge / 2.0, edge * math.sqrt(3.0) / 2.0, 0.0),
    )
    placements = [
        ModulePlacement(node, NODE_TYPE, Transform(translation=centre))
        for node, centre in zip(NODES, centres, strict=True)
    ]
    # Strut i: upper on node i, lower on node i + 1.
    placements += [
        ModulePlacement(strut, STRUT_TYPE, strut_between(centres[i], centres[(i + 1) % 3]))
        for i, strut in enumerate(STRUTS)
    ]
    session = _session(loaded, placements)
    try:
        with _maybe_viewer(session, view) as viewer:
            runner = _Runner(session, viewer)
            docked = tuple(e for e in runner.step() if isinstance(e, DockCommitted))
            separation: dict[ModuleInstanceId, float] = {}
            for node in NODES:
                held = sorted(c for c in session.world.connections if str(c).startswith(f"{node}/"))
                normals = [_attachment_normal(session, c) for c in held]
                separation[node] = central_angle(normals[0], normals[1])

            # Each strut on node 0 drives along the turn: the turn's velocity at its
            # attachment, w z x q, lies along the attachment's x, so equal wheel
            # efforts, signed to match, turn the triangle with no spin.
            on_node_0 = sorted(
                c for c in session.world.connections if str(c).startswith(f"{NODES[0]}/")
            )
            commands: list[JointCommand] = []
            odometry: dict[ConnectionId, tuple[float, _Odometry]] = {}
            for connection in on_node_0:
                attachment = session.world.surface_attachment(connection)
                assert attachment is not None
                frame = attachment.frame_local
                forward = vec_dot(
                    vec_cross(UP, frame.translation), frame.apply_direction((1.0, 0.0, 0.0))
                )
                sign = 1.0 if forward > 0.0 else -1.0
                strut, connector = _point_side(connection)
                wheels = _wheels(session, strut, connector)
                commands += [
                    JointCommand(j, ControlMode.EFFORT, sign * WHEEL_EFFORT_NM) for j in wheels
                ]
                odometry[connection] = (sign, _Odometry(*wheels))
                session.drive_surface_slide_from_wheels(connection)
            before = {node: _relative_to_node_0(session, node) for node in NODES[1:]}
            session.set_joint_commands(commands)
            runner.run(drive_s, [entry for _, entry in odometry.values()])
            session.clear_joint_commands()
            runner.run(settle_s, [entry for _, entry in odometry.values()])

            turned: dict[ModuleInstanceId, float] = {}
            edge_m: dict[ModuleInstanceId, float] = {}
            for node in NODES[1:]:
                old = before[node].translation
                new = _relative_to_node_0(session, node).translation
                turned[node] = _wrap(math.atan2(new[1], new[0]) - math.atan2(old[1], old[0]))
                edge_m[node] = vec_norm(new)
    finally:
        session.shutdown()

    return TriangleDemoResult(
        docked=docked,
        separation_rad=separation,
        turned_rad=turned,
        odometry_rad={c: sign * entry.turn_rad for c, (sign, entry) in odometry.items()},
        edge_m=edge_m,
        peak_force_n=runner.peak_force_n,
        releases=sum(isinstance(e, (UndockCommitted, ConnectorOverloaded)) for e in runner.events),
        connections_at_end=len(session.world.connections),
        events=runner.events,
    )


# ----------------------------------------------------------------------
# command line
# ----------------------------------------------------------------------


def _print_node(result: NodeDemoResult) -> None:
    print(f"docked: {', '.join(f'{e.connection_id} ({e.realization})' for e in result.docked)}")
    print(
        f"strut_0 drove {result.driver_travel_m * 1000:.2f} mm on the shell "
        f"(wheel odometry {result.driver_odometry_m * 1000:.2f} mm, "
        f"peak wheel rate {result.driver_peak_wheel_rate_rad_s:.3f} rad/s)"
    )
    print(
        f"strut_1 turned {result.spinner_spin_change_rad:.3f} rad in place "
        f"(wheel odometry {result.spinner_odometry_rad:.3f} rad)"
    )
    for event, released_at in zip(result.releases, result.release_times_s, strict=True):
        print(
            f"released {event.connection_id} at h = {event.measured_force_n * 1000:.3f} mm, "
            f"{released_at - result.lift_started_s:.3f} s after the lift began"
        )
    print(
        f"docks after the lift: {result.redocks}; "
        f"connections at the end: {result.connections_at_end}"
    )


def _print_triangle(result: TriangleDemoResult) -> None:
    print(f"docked {len(result.docked)} connections")
    for node, angle in result.separation_rad.items():
        print(f"{node}: attachments {math.degrees(angle):.2f} deg apart")
    for node, angle in result.turned_rad.items():
        print(
            f"{node} turned {angle:.4f} rad about node_0, "
            f"{result.edge_m[node] * 1000:.3f} mm from it"
        )
    for connection, angle in result.odometry_rad.items():
        print(f"wheel odometry of {connection}: {angle:.4f} rad")
    print(f"peak weld force {result.peak_force_n:.4f} N; releases {result.releases}")


def main(argv: Sequence[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Run a FreeSN continuous-docking demo on MuJoCo.")
    parser.add_argument("demo", choices=("node", "triangle"))
    parser.add_argument("--view", action="store_true", help="watch in the MuJoCo viewer")
    options = parser.parse_args(argv)
    runners: dict[str, Callable[[], None]] = {
        "node": lambda: _print_node(run_node_demo(view=options.view)),
        "triangle": lambda: _print_triangle(run_triangle_demo(view=options.view)),
    }
    runners[options.demo]()


if __name__ == "__main__":
    main()
