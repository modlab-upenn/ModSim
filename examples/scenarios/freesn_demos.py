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

``close``
    Node A, fixed in the world, and node B one strut's bridging length away.
    A strut docked on A off the A-B line drives on its wheels so its free end
    swings toward B, slowing near B, and auto-latches on B. Then it lifts its
    magnets on the B end until that connection is released. Idealised: the
    papers give no connect motion, and the casters are kept off node shells
    so the leading one cannot block the sweep (docs/freesn.md).

``approach``
    A free strut is given one initial twist toward a free node and coasts.
    At 10 mm/s on a line that misses the node's centre it latches wherever it
    arrives, snapped to nominal. At 80 mm/s the relative-velocity criterion
    refuses it as it enters the acceptance region; it latches only after its
    impact has slowed it. A fly-by at 80 mm/s, 2 mm off the shell, is refused
    on every step and never latches.

``cube``
    Eight nodes and twelve struts on a cube's edges (ICRA 2022, Fig. 5(a)),
    docked at time zero. In one run the four vertical struts roll at both
    ends so the top face shears sideways to 15 deg and back; in another the
    top face twists 10 deg about the vertical and back. Every strut's wheel
    commands are derived from the desired node motion (see the cube section).

Gravity is off: every module floats on a free joint, and a FreeSN structure
on the ground needs contact with a floor that these scenes leave out. Poses,
the fixed node and the approach twists are set only at initialisation; after
that every motion comes from physics and wheel and lift commands.

Examples::

    python examples/scenarios/freesn_demos.py node
    python examples/scenarios/freesn_demos.py approach

    # watch in the MuJoCo viewer (macOS: use mjpython instead of python);
    # --pace sets wall seconds per simulated second (each scene has a default)
    mjpython examples/scenarios/freesn_demos.py close --view
    mjpython examples/scenarios/freesn_demos.py approach --view --pace 20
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

from modsim.connectors.acceptance import AcceptanceResult
from modsim.connectors.surface import evaluate_surface_acceptance
from modsim.core.entities import JointCommand
from modsim.core.events import ConnectorOverloaded, DockCommitted, Event, UndockCommitted
from modsim.core.ids import ConnectionId, ConnectorInstanceId, JointInstanceId, ModuleInstanceId
from modsim.core.scene import ConnectionBudget, ModulePlacement, SceneSpec, WorldSettings
from modsim.core.surface import central_angle
from modsim.core.transforms import (
    Transform,
    Vec3,
    angle_between,
    minimal_rotation,
    quat_from_axis_angle,
    quat_multiply,
    signed_angle_about,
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
from modsim.runtime.surface_slide import differential_slide_command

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
    """Return the (left, right) wheel joints of one end of a strut, as its drive declares them."""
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
    """Steps a session, keeps its events and peak weld load, and paces an optional viewer.

    ``pace`` is wall seconds per simulated second while a viewer is open: 1
    is real time, 10 shows a 0.3 s impact over 3 s. ``title`` labels the run
    in the viewer's overlay.
    """

    def __init__(
        self,
        session: RuntimeSession,
        viewer: Any | None,
        pace: float = 1.0,
        *,
        title: str = "FreeSN demo",
    ) -> None:
        self.session = session
        self.viewer = viewer
        self.pace = pace
        self.title = title
        _overlay(viewer, title, "running")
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

    def hold(self) -> None:
        """Keep the viewer open on the final state, physics frozen, until it is closed."""
        if self.viewer is None:
            return
        _overlay(self.viewer, self.title, "finished: close the window to continue")
        while self.viewer.is_running():
            self.viewer.sync()
            time.sleep(0.05)

    def _sync(self) -> None:
        sim_elapsed = (self.session.world.time_s - self._sim_start) * self.pace
        wall_elapsed = time.perf_counter() - self._wall_start
        if sim_elapsed > wall_elapsed:
            time.sleep(sim_elapsed - wall_elapsed)
        assert self.viewer is not None
        self.viewer.sync()


def _overlay(viewer: Any | None, title: str, status: str) -> None:
    """Show which run the viewer is playing, and whether it has finished."""
    set_texts = getattr(viewer, "set_texts", None)
    if not callable(set_texts):
        return
    import mujoco

    set_texts(
        (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPRIGHT, title, status)
    )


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


def _touching(session: RuntimeSession, first: ModuleInstanceId, second: ModuleInstanceId) -> bool:
    """Whether MuJoCo reports a contact between any geoms of two modules now."""
    model, data = session.adapter.model, session.adapter.data  # type: ignore[attr-defined]
    prefixes = (f"{first}/", f"{second}/")
    for index in range(int(data.ncon)):
        contact = data.contact[index]
        names = (model.geom(contact.geom1).name, model.geom(contact.geom2).name)
        owners = {prefix for prefix in prefixes for name in names if name.startswith(prefix)}
        if len(owners) == 2:
            return True
    return False


def _pair_acceptance(
    session: RuntimeSession, point: ConnectorInstanceId, surface: ConnectorInstanceId
) -> AcceptanceResult | None:
    """The acceptance of a point-to-surface pair in the current state, as docking evaluates it.

    A step runs physics, then the docking pass on the new state, so called
    after a step this is what that step's pass saw, whether or not it latched.
    ``None`` where there is no closest point to measure from.
    """
    world = session.world
    point_side, surface_side = world.connector(point), world.connector(surface)
    result, _ = evaluate_surface_acceptance(
        point_side,
        surface_side,
        world.connector_type(point),
        world.connector_type(surface),
        surface_link_pose=world.link_pose(surface_side.module_id, surface_side.parent_link),
        surface_velocity_at=lambda at: world.point_velocity(
            surface_side.module_id, surface_side.parent_link, at
        ),
    )
    return result if result.criteria else None


def _strut_pose_heading(
    normal: Vec3, heading: Vec3, *, centre: Vec3 = (0.0, 0.0, 0.0)
) -> Transform:
    """A strut seated by its ``upper`` connector at ``normal``, its x axis toward ``heading``.

    ``heading`` is projected onto the tangent plane, so it need only point
    roughly the way the strut should drive.
    """
    seated = strut_pose(normal, centre=centre)
    axis = vec_scale(vec_normalize(normal), -1.0)
    x_now = seated.apply_direction((1.0, 0.0, 0.0))
    x_want = vec_normalize(vec_sub(heading, vec_scale(axis, vec_dot(heading, axis))))
    turn = math.atan2(vec_dot(vec_cross(x_now, x_want), axis), vec_dot(x_now, x_want))
    return strut_pose(normal, spin_rad=turn, centre=centre)


def _session(
    loaded: LoadedRobotPack,
    placements: list[ModulePlacement],
    *,
    connections: int | None = None,
) -> RuntimeSession:
    """A zero-gravity MuJoCo session; ``connections`` sizes the weld pool when it must."""
    scene = SceneSpec.of(placements).with_world(
        WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), timestep_s=STEP_S)
    )
    if connections is not None:
        scene = scene.with_connection_budget(ConnectionBudget(fixed=connections))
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
            runner = _Runner(session, viewer, title="node: dock, slide, spin, lift off")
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
            runner.hold()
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
            runner = _Runner(session, viewer, title="triangle: turn about node 0")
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
            runner.hold()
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
# close: a strut on node A swings its free end onto node B
# ----------------------------------------------------------------------

NODE_A = ModuleInstanceId("node_a")
NODE_B = ModuleInstanceId("node_b")
BRIDGE = ModuleInstanceId("strut_0")
BRIDGE_LENGTH_M = 2 * STRUT_CENTRE_TO_NODE_M
"""Node centre to node centre across one seated strut, 187 mm."""
CLOSE_START_RAD = -0.6
"""Where the strut starts on A: 0.6 rad (34 deg) off the A-B line."""
CLOSE_SLOW_RAD = 0.15
"""Within this angle of the A-B line the strut slows down for the latch."""
CLOSE_FAST_EFFORT = 0.5
CLOSE_SLOW_EFFORT = 0.15
"""Wheel effort as a fraction of full: the free end moves at about 24 and 7 mm/s."""
ACCEPTANCE_SPEED_M_S = 0.05


@dataclass(slots=True)
class CloseDemoResult:
    """What the close demo measured. Lengths in metres, angles in radians, times in s."""

    docked_on_a: DockCommitted
    docked_on_b: DockCommitted | None
    latch_seat_gap_m: float
    latch_tilt_rad: float
    latch_speed_m_s: float
    """The free end's speed relative to B when it latched (the acceptance criterion)."""
    seat_tolerance_m: float
    tilt_tolerance_rad: float
    peak_free_end_speed_m_s: float
    """The free end's highest speed in the world while it swung toward B."""
    b_moved_before_latch_m: float
    """How far node B moved before the latch: nothing touches it on the way in."""
    swing_s: float
    releases: tuple[ConnectorOverloaded, ...]
    lift_started_s: float
    other_overloads: int
    redocks_on_b: int
    connections_at_end: tuple[ConnectionId, ...]
    events: list[Event] = field(default_factory=list[Event])


def run_close_demo(
    *,
    timeout_s: float = 15.0,
    hold_s: float = 0.5,
    lift_s: float = 4.0,
    view: bool = False,
    pace: float = 1.0,
) -> CloseDemoResult:
    """Swing a strut docked on A until its free end latches on B, then lift it off B.

    A is placed ``fixed``: with A free, driving around it would mostly turn A
    the other way, conserving angular momentum, and the free end would barely
    move. B floats free. The wheel effort is the only input after
    initialisation, chosen each step from how far the attachment still has
    to go.
    """
    loaded = RobotPackLoader().load(PACK)
    start = (math.cos(CLOSE_START_RAD), math.sin(CLOSE_START_RAD), 0.0)
    toward_b = (-math.sin(CLOSE_START_RAD), math.cos(CLOSE_START_RAD), 0.0)
    session = _session(
        loaded,
        [
            ModulePlacement(NODE_A, NODE_TYPE, Transform.identity(), fixed=True),
            ModulePlacement(NODE_B, NODE_TYPE, Transform(translation=(BRIDGE_LENGTH_M, 0.0, 0.0))),
            ModulePlacement(BRIDGE, STRUT_TYPE, _strut_pose_heading(start, toward_b)),
        ],
    )
    free_end = ConnectorInstanceId(f"{BRIDGE}/lower")
    b_shell = ConnectorInstanceId(f"{NODE_B}/shell")
    b_start = session.world.module(NODE_B).pose.translation
    try:
        with _maybe_viewer(session, view) as viewer:
            runner = _Runner(session, viewer, pace, title="close: swing onto node B")
            docked_on_a = next(e for e in runner.step() if isinstance(e, DockCommitted))
            on_a = docked_on_a.connection_id
            session.drive_surface_slide_from_wheels(on_a)
            wheels = _wheels(session, BRIDGE, "upper")
            effort = 0.0
            docked_on_b: DockCommitted | None = None
            acceptance: AcceptanceResult | None = None
            peak_speed = 0.0
            b_moved = 0.0
            swing_started = session.world.time_s
            for _ in range(round(timeout_s / STEP_S)):
                normal = _attachment_normal(session, on_a)
                remaining = -math.atan2(normal[1], normal[0])
                wanted = CLOSE_FAST_EFFORT if remaining > CLOSE_SLOW_RAD else CLOSE_SLOW_EFFORT
                if wanted != effort:
                    effort = wanted
                    session.set_joint_commands(
                        tuple(
                            JointCommand(j, ControlMode.EFFORT, effort * WHEEL_EFFORT_NM)
                            for j in wheels
                        )
                    )
                b_moved = vec_norm(vec_sub(session.world.module(NODE_B).pose.translation, b_start))
                events = runner.step()
                acceptance = _pair_acceptance(session, free_end, b_shell)
                peak_speed = max(
                    peak_speed, vec_norm(session.world.connector(free_end).world_velocity_m_s)
                )
                docked_on_b = next(
                    (
                        e
                        for e in events
                        if isinstance(e, DockCommitted)
                        and b_shell in (e.connector_a, e.connector_b)
                    ),
                    None,
                )
                if docked_on_b is not None:
                    break
            session.clear_joint_commands()
            swing_s = session.world.time_s - swing_started
            assert acceptance is not None, "the free end never came near B"
            runner.run(hold_s)

            # Lift the B end's magnets: h = -q rises at 0.87 mm/s until the release.
            lift_started = session.world.time_s
            session.set_joint_commands(
                (
                    JointCommand(
                        _joint(BRIDGE, "dof_lift_lower"), ControlMode.EFFORT, -LIFT_EFFORT_N
                    ),
                )
            )
            mark = len(runner.events)
            runner.run(lift_s + hold_s)
            after_lift = runner.events[mark:]
            connections_at_end = tuple(sorted(session.world.connections))
            runner.hold()
    finally:
        session.shutdown()

    releases = tuple(
        e
        for e in after_lift
        if isinstance(e, ConnectorOverloaded) and e.quantity == "magnet_height"
    )
    return CloseDemoResult(
        docked_on_a=docked_on_a,
        docked_on_b=docked_on_b,
        latch_seat_gap_m=acceptance.criterion("position").measured,
        latch_tilt_rad=acceptance.criterion("axis_alignment").measured,
        latch_speed_m_s=acceptance.criterion("relative_velocity").measured,
        seat_tolerance_m=acceptance.criterion("position").tolerance,
        tilt_tolerance_rad=acceptance.criterion("axis_alignment").tolerance,
        peak_free_end_speed_m_s=peak_speed,
        b_moved_before_latch_m=b_moved,
        swing_s=swing_s,
        releases=releases,
        lift_started_s=lift_started,
        other_overloads=sum(
            isinstance(e, ConnectorOverloaded) and e.quantity != "magnet_height"
            for e in runner.events
        ),
        redocks_on_b=sum(
            isinstance(e, DockCommitted) and b_shell in (e.connector_a, e.connector_b)
            for e in after_lift
        ),
        connections_at_end=connections_at_end,
        events=runner.events,
    )


# ----------------------------------------------------------------------
# approach: a free strut coasts onto, into or past a free node
# ----------------------------------------------------------------------

LONE_NODE = ModuleInstanceId("node_0")
COASTER = ModuleInstanceId("strut_0")
APPROACH_TARGET: Vec3 = (
    math.sin(math.radians(55)) * math.cos(math.radians(35)),
    math.sin(math.radians(55)) * math.sin(math.radians(35)),
    math.cos(math.radians(55)),
)
"""The shell normal the approaches aim at, 55 deg from +z and 35 deg about it."""
APPROACH_OBLIQUE_RAD = math.radians(15)
"""The approach line is 15 deg off the radius, so it misses the node's centre."""
APPROACH_START_M = 0.025
"""How far back along its line each approach starts."""
FLY_BY_GAP_M = 0.002
"""The fly-by's seat gap at its closest: inside the 3 mm tolerance, clear of the shell."""


@dataclass(slots=True)
class ApproachRun:
    """One coasting strut. Lengths in metres, speeds in m/s, times in s."""

    speed_m_s: float
    fly_by: bool
    docked: DockCommitted | None
    docked_at_s: float | None
    arrival_normal: Vec3 | None
    """Where the apex actually was when it latched: its direction from the node centre."""
    first_contact_s: float | None
    """The first step the strut touched the node, or None if it never did."""
    region_steps: int
    """Steps with the apex inside the seat and tilt tolerances before any contact."""
    refused_on_velocity: int
    """Of those, the steps the relative-velocity criterion refused."""
    latch_speed_m_s: float | None
    """The relative velocity the docking pass measured on the step it latched."""
    min_seat_gap_m: float
    """The smallest seat gap the apex reached before any contact."""
    final_seat_gap_m: float | None
    """The attachment's seat gap at the end of the run: about 0 once a nominal snap applied."""
    events: list[Event] = field(default_factory=list[Event])


@dataclass(slots=True)
class ApproachDemoResult:
    latch: ApproachRun
    """10 mm/s on an off-centre line: latches where it arrives, snapped to nominal."""
    impact: ApproachRun
    """80 mm/s on the same line: refused in the region, latches only once the impact slows it."""
    fly_by: ApproachRun
    """80 mm/s past the node 2 mm off the shell: refused throughout, never latches."""


def _approach_start(speed_m_s: float, *, fly_by: bool) -> tuple[Transform, Vec3]:
    """The strut's initial pose and velocity for one run."""
    seated = strut_pose(APPROACH_TARGET, spin_rad=0.4)
    if fly_by:
        # Along the strut's x: the wheels, at +-y, stay clear all the way past.
        along = seated.apply_direction((1.0, 0.0, 0.0))
        closest = vec_add(seated.translation, vec_scale(APPROACH_TARGET, FLY_BY_GAP_M))
        start = vec_sub(closest, vec_scale(along, 0.03))
    else:
        side = vec_normalize(vec_cross(APPROACH_TARGET, UP))
        along = vec_add(
            vec_scale(APPROACH_TARGET, -math.cos(APPROACH_OBLIQUE_RAD)),
            vec_scale(side, math.sin(APPROACH_OBLIQUE_RAD)),
        )
        start = vec_sub(seated.translation, vec_scale(along, APPROACH_START_M))
    return Transform(translation=start, rotation=seated.rotation), vec_scale(along, speed_m_s)


APPROACH_TITLES = (
    "slow approach",
    "fast approach",
    "fast fly-by",
)
"""The three approach runs, in the order they run."""

ApproachReport = Callable[[str, "ApproachRun"], None]
"""Called with each approach run's title and result as soon as it finishes."""


def _run_approach(
    loaded: LoadedRobotPack,
    speed_m_s: float,
    *,
    fly_by: bool,
    duration_s: float,
    view: bool,
    pace: float,
    title: str,
    on_run: ApproachReport | None,
) -> ApproachRun:
    pose, velocity = _approach_start(speed_m_s, fly_by=fly_by)
    session = _session(
        loaded,
        [
            ModulePlacement(LONE_NODE, NODE_TYPE, Transform.identity()),
            ModulePlacement(COASTER, STRUT_TYPE, pose),
        ],
    )
    # The one initial twist; from here on only physics moves the strut.
    session.adapter.set_module_twist(COASTER, linear_m_s=velocity)  # type: ignore[attr-defined]
    apex = ConnectorInstanceId(f"{COASTER}/upper")
    shell = ConnectorInstanceId(f"{LONE_NODE}/shell")
    docked: DockCommitted | None = None
    docked_at: float | None = None
    arrival: Vec3 | None = None
    first_contact: float | None = None
    region = refused = 0
    latch_speed: float | None = None
    min_gap = math.inf
    try:
        with _maybe_viewer(session, view) as viewer:
            runner = _Runner(session, viewer, pace, title=f"{title} at {speed_m_s * 1000:.0f} mm/s")
            for _ in range(round(duration_s / STEP_S)):
                events = runner.step()
                acceptance = _pair_acceptance(session, apex, shell)
                # Count the latching step too: it is the step the pass accepted.
                latched_before = docked is not None
                if first_contact is None and _touching(session, COASTER, LONE_NODE):
                    first_contact = session.world.time_s
                for event in events:
                    if isinstance(event, DockCommitted) and docked is None:
                        docked, docked_at = event, event.time_s
                        if acceptance is not None:
                            latch_speed = acceptance.criterion("relative_velocity").measured
                        node = session.world.module(LONE_NODE).pose
                        apex_now = session.world.connector(apex).world_pose.translation
                        arrival = node.inverse().apply_direction(
                            vec_normalize(vec_sub(apex_now, node.translation))
                        )
                if acceptance is None or first_contact is not None or latched_before:
                    continue
                min_gap = min(min_gap, acceptance.criterion("position").measured)
                if (
                    acceptance.criterion("position").satisfied
                    and acceptance.criterion("axis_alignment").satisfied
                ):
                    region += 1
                    refused += not acceptance.criterion("relative_velocity").satisfied
            final_gap = None
            if docked is not None:
                attachment = session.world.surface_attachment(docked.connection_id)
                final_gap = None if attachment is None else attachment.seat_gap_m
            run = ApproachRun(
                speed_m_s=speed_m_s,
                fly_by=fly_by,
                docked=docked,
                docked_at_s=docked_at,
                arrival_normal=arrival,
                first_contact_s=first_contact,
                region_steps=region,
                refused_on_velocity=refused,
                latch_speed_m_s=latch_speed,
                min_seat_gap_m=min_gap,
                final_seat_gap_m=final_gap,
                events=runner.events,
            )
            # Report before holding, so the terminal explains what the window shows.
            if on_run is not None:
                on_run(title, run)
            runner.hold()
    finally:
        session.shutdown()
    return run


def run_approach_demo(
    *,
    slow_m_s: float = 0.01,
    fast_m_s: float = 0.08,
    view: bool = False,
    pace: float | None = None,
    on_run: ApproachReport | None = None,
) -> ApproachDemoResult:
    """Coast a free strut onto a free node slowly, into it fast, and past it fast.

    Each run is its own scene. With a viewer, each opens its own window and
    holds its final state until that window is closed; the next run then
    opens. The slow approach plays in real time and the 80 mm/s runs ten
    times slower, unless ``pace`` sets one pace for all three. ``on_run``
    hears about each run as soon as it finishes, before its window holds.
    """
    loaded = RobotPackLoader().load(PACK)
    slow, fast, fly_by = APPROACH_TITLES
    return ApproachDemoResult(
        latch=_run_approach(
            loaded,
            slow_m_s,
            fly_by=False,
            duration_s=3.5,
            view=view,
            pace=pace or 1.0,
            title=slow,
            on_run=on_run,
        ),
        impact=_run_approach(
            loaded,
            fast_m_s,
            fly_by=False,
            duration_s=1.0,
            view=view,
            pace=pace or 10.0,
            title=fast,
            on_run=on_run,
        ),
        fly_by=_run_approach(
            loaded,
            fast_m_s,
            fly_by=True,
            duration_s=0.75,
            view=view,
            pace=pace or 10.0,
            title=fly_by,
            on_run=on_run,
        ),
    )


# ----------------------------------------------------------------------
# cube: eight nodes and twelve struts that shear and twist (ICRA 2022, Fig. 5(a))
# ----------------------------------------------------------------------
#
# How each strut's slide is derived from the desired node motion
# (docs/freesn.md, "Cube"):
#
# A shape parameter s (the shear angle, or the twist angle) gives every
# node's position. The nodes only translate: a node is a sphere, so its
# orientation is invisible, and keeping it fixed is what makes the motion
# drivable. Each strut lies on its edge's centre line, so its axis and pose
# follow from its two nodes, and its x axis follows a rule chosen so that a
# differential drive can produce the motion: along the direction the axis
# tilts for a vertical strut, and horizontal (z x axis) for a face strut.
#
# Relative to its node, a strut end then has an outward normal n(s) and an
# attachment x axis x(s), both in the node frame (= the world frame, since
# the nodes do not turn). Per unit of s:
#
#   turn  = n' . x            the attachment moves along +x (forward)
#   side  = n' . (n x x)      must be zero: the wheels cannot slide sideways
#   spin  = x' . (n x x)      rotation about the outward normal
#
# The drive's inverse (T-RO Eq. 7, rho = sqrt(R^2 - (track/2)^2)) gives the
# wheel rates for a rate ds/dt: left + right = 2 rho turn / r, right - left
# = track spin / r, each times ds/dt. A wheel's steady rate is effort over
# damping, so the wheel's effort is damping times that rate, and the slide
# follows the wheels' measured rates (drive_surface_slide_from_wheels).
#
# Shear: s tilts the four vertical edges in the x-z plane. Their x is the
# world x, turn is +1 at the bottom node and -1 at the top, and spin is 0.
# The face struts do not move.
# Twist: s turns the top face's positions about the vertical axis, and the
# top face drops so the vertical edges keep their length. A vertical strut's
# x follows its tilt direction, which turns slightly as it tilts, so its ends
# spin; each top-face strut turns at +-1 about its node with no spin.

CUBE_NODES = tuple(ModuleInstanceId(f"node_{index}") for index in range(8))
"""0 to 3 the bottom face, counter-clockwise from (+x, +y); 4 to 7 above them."""
CUBE_STRUTS = tuple(ModuleInstanceId(f"strut_{index}") for index in range(12))
CUBE_CORNERS = ((1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0))
CUBE_EDGES: tuple[tuple[int, int], ...] = (
    *((k, (k + 1) % 4) for k in range(4)),
    *((4 + k, 4 + (k + 1) % 4) for k in range(4)),
    *((4 + k, k) for k in range(4)),
)
"""Per strut, (the node its upper connector docks on, the node its lower one does)."""
CUBE_EDGE_M = 2 * STRUT_CENTRE_TO_NODE_M
CUBE_SHEAR_RAD = math.radians(15.0)
CUBE_TWIST_RAD = math.radians(10.0)
CUBE_PEAK_RATE_RAD_S = 0.25
"""The fastest the shape parameter changes: wheel rates stay under 70 % of rated."""
WHEEL_RATED_RAD_S = 2 * math.pi * 20 / 60
WHEEL_DAMPING_NMS = WHEEL_EFFORT_NM / WHEEL_RATED_RAD_S
CONTACT_RADIUS_M = math.sqrt(SHELL_RADIUS_M**2 - (TRACK_M / 2) ** 2)
_DIFF_STEP = 1e-5


def _is_vertical(strut: int) -> bool:
    return strut >= 8


def _cube_nodes(mode: str, s: float) -> tuple[Vec3, ...]:
    """Every node's centre for shape parameter ``s``, in the bottom face's frame."""
    half = CUBE_EDGE_M / 2
    bottom = [(sx * half, sy * half, 0.0) for sx, sy in CUBE_CORNERS]
    top: list[Vec3] = []
    for x, y, _ in bottom:
        if mode == "shear":
            top.append((x + CUBE_EDGE_M * math.sin(s), y, CUBE_EDGE_M * math.cos(s)))
        else:
            turned = (math.cos(s) * x - math.sin(s) * y, math.sin(s) * x + math.cos(s) * y)
            chord_sq = (turned[0] - x) ** 2 + (turned[1] - y) ** 2
            top.append((turned[0], turned[1], math.sqrt(CUBE_EDGE_M**2 - chord_sq)))
    return (*bottom, *top)


def _cube_axis(mode: str, strut: int, s: float) -> Vec3:
    upper, lower = CUBE_EDGES[strut]
    nodes = _cube_nodes(mode, s)
    return vec_normalize(vec_sub(nodes[upper], nodes[lower]))


def _cube_strut_x(mode: str, strut: int, s: float) -> Vec3:
    """The strut's x axis: its tilt direction if vertical, else horizontal (z x axis)."""
    if _is_vertical(strut):
        ahead = _cube_axis(mode, strut, s + _DIFF_STEP)
        behind = _cube_axis(mode, strut, s - _DIFF_STEP)
        return vec_normalize(vec_sub(ahead, behind))
    return vec_normalize(vec_cross(UP, _cube_axis(mode, strut, s)))


def _cube_strut_pose(mode: str, strut: int, s: float) -> Transform:
    upper, lower = CUBE_EDGES[strut]
    nodes = _cube_nodes(mode, s)
    axis = _cube_axis(mode, strut, s)
    rotation = minimal_rotation((0.0, 0.0, 1.0), axis)
    x_now = Transform(rotation=rotation).apply_direction((1.0, 0.0, 0.0))
    x_want = _cube_strut_x(mode, strut, s)
    turn = math.atan2(vec_dot(vec_cross(x_now, x_want), axis), vec_dot(x_now, x_want))
    rotation = quat_multiply(quat_from_axis_angle(axis, turn), rotation)
    middle = vec_scale(vec_add(nodes[upper], nodes[lower]), 0.5)
    return Transform(translation=middle, rotation=rotation)


def _end_frame(mode: str, strut: int, end: str, s: float) -> tuple[Vec3, Vec3]:
    """(outward normal n, attachment x) of one strut end, in its node's frame."""
    axis = _cube_axis(mode, strut, s)
    # The upper connector faces the strut's +z, into its node: n = -axis there.
    normal = vec_scale(axis, -1.0) if end == "upper" else axis
    return normal, _cube_strut_x(mode, strut, s)


def cube_end_rates(mode: str, strut: int, end: str, s: float) -> tuple[float, float, float]:
    """(turn, side, spin) of one strut end per unit of s; side must be zero (see above)."""
    n0, x0 = _end_frame(mode, strut, end, s)
    n1, x1 = _end_frame(mode, strut, end, s + _DIFF_STEP)
    n_1, x_1 = _end_frame(mode, strut, end, s - _DIFF_STEP)
    dn = vec_scale(vec_sub(n1, n_1), 0.5 / _DIFF_STEP)
    dx = vec_scale(vec_sub(x1, x_1), 0.5 / _DIFF_STEP)
    y0 = vec_cross(n0, x0)
    return vec_dot(dn, x0), vec_dot(dn, y0), vec_dot(dx, y0)


def wheel_rates_for(turn_rad_s: float, spin_rad_s: float) -> tuple[float, float]:
    """(left, right) wheel rates that turn a strut end about its node and spin it."""
    total = 2 * CONTACT_RADIUS_M * turn_rad_s / WHEEL_RADIUS_M
    difference = TRACK_M * spin_rad_s / WHEEL_RADIUS_M
    return (total - difference) / 2, (total + difference) / 2


def _cube_profile(amplitude: float, duration_s: float, t: float) -> tuple[float, float]:
    """(s, ds/dt) of a smooth there-and-back: 0 to the amplitude and back to 0."""
    if t >= duration_s:
        return 0.0, 0.0
    phase = 2 * math.pi * t / duration_s
    return (
        amplitude * (1 - math.cos(phase)) / 2,
        amplitude * math.pi / duration_s * math.sin(phase),
    )


def _cube_angle(mode: str, session: RuntimeSession) -> float:
    """The cube's shear or twist angle, measured from the node centres alone.

    In the bottom face's own frame, so a drift or turn of the whole cube in
    zero gravity does not count.
    """
    p = [session.world.module(node).pose.translation for node in CUBE_NODES]
    ex = vec_normalize(vec_add(vec_sub(p[0], p[1]), vec_sub(p[3], p[2])))
    ey0 = vec_add(vec_sub(p[0], p[3]), vec_sub(p[1], p[2]))
    ez = vec_normalize(vec_cross(ex, ey0))
    if mode == "shear":
        angles = []
        for k in range(4):
            edge = vec_sub(p[4 + k], p[k])
            angles.append(math.atan2(vec_dot(edge, ex), vec_dot(edge, ez)))
        return sum(angles) / 4
    return (
        signed_angle_about(vec_sub(p[0], p[2]), vec_sub(p[4], p[6]), ez)
        + signed_angle_about(vec_sub(p[1], p[3]), vec_sub(p[5], p[7]), ez)
    ) / 2


def _cube_edge_error(session: RuntimeSession) -> float:
    """The largest departure of any edge (node centre to node centre) from 2D."""
    worst = 0.0
    for upper, lower in CUBE_EDGES:
        length = vec_norm(
            vec_sub(
                session.world.module(CUBE_NODES[upper]).pose.translation,
                session.world.module(CUBE_NODES[lower]).pose.translation,
            )
        )
        worst = max(worst, abs(length - CUBE_EDGE_M))
    return worst


@dataclass(slots=True)
class CubeRun:
    """One cube motion. Angles in radians, lengths in metres, forces in N."""

    mode: str
    amplitude_rad: float
    docked: tuple[DockCommitted, ...]
    driven: int
    """Strut ends whose slides the motion drives."""
    peak_angle_rad: float
    """The largest shear or twist angle measured from the node centres."""
    final_angle_rad: float
    peak_odometry_rad: float
    """The same angle from the reference ends' wheel odometry, the commanded slides."""
    max_angle_error_rad: float
    """The largest difference between the two over the run."""
    max_side_rate: float
    """The largest sideways rate the derivation asked of any end: zero if drivable."""
    max_wheel_rate_rad_s: float
    max_edge_error_m: float
    peak_force_n: float
    peak_moment_nm: float
    clamps: int
    releases: int
    connections_at_end: int
    events: list[Event] = field(default_factory=list[Event])


CubeReport = Callable[[CubeRun], None]
"""Called with each cube run as soon as it finishes, before its window holds."""


def _run_cube(
    loaded: LoadedRobotPack,
    mode: str,
    amplitude: float,
    *,
    settle_s: float,
    view: bool,
    pace: float,
    on_run: CubeReport | None,
) -> CubeRun:
    nodes = _cube_nodes(mode, 0.0)
    placements = [
        ModulePlacement(node, NODE_TYPE, Transform(translation=centre))
        for node, centre in zip(CUBE_NODES, nodes, strict=True)
    ]
    placements += [
        ModulePlacement(strut, STRUT_TYPE, _cube_strut_pose(mode, index, 0.0))
        for index, strut in enumerate(CUBE_STRUTS)
    ]
    # 24 connections, two per strut, more than MuJoCo's default 16 weld slots.
    session = _session(loaded, placements, connections=2 * len(CUBE_STRUTS))
    duration = amplitude * math.pi / CUBE_PEAK_RATE_RAD_S
    try:
        with _maybe_viewer(session, view) as viewer:
            runner = _Runner(
                session, viewer, pace, title=f"cube {mode} to {math.degrees(amplitude):.0f} deg"
            )
            docked = tuple(e for e in runner.step() if isinstance(e, DockCommitted))
            connection = {_point_side(e.connection_id): e.connection_id for e in docked}
            # Every end the motion moves, with its wheels and its rates per unit of s.
            ends: list[tuple[int, str, tuple[JointInstanceId, JointInstanceId]]] = []
            max_side = 0.0
            for index, strut in enumerate(CUBE_STRUTS):
                for end in ("upper", "lower"):
                    turn, side, spin = cube_end_rates(mode, index, end, amplitude / 2)
                    max_side = max(max_side, abs(side))
                    if abs(turn) + abs(spin) < 1e-9:
                        continue
                    ends.append((index, end, _wheels(session, strut, end)))
                    session.drive_surface_slide_from_wheels(connection[(strut, end)])
            _check_wheel_inverse(session)
            reference = [
                _Odometry(*wheels)
                for index, end, wheels in ends
                if _is_vertical(index) == (mode == "shear")
            ]
            reference_sign = [
                math.copysign(1.0, cube_end_rates(mode, index, end, 0.0)[0])
                for index, end, _ in ends
                if _is_vertical(index) == (mode == "shear")
            ]
            start = session.world.time_s
            peak_angle = peak_odometry = max_error = max_edge = max_wheel = 0.0
            for _ in range(round((duration + settle_s) / STEP_S)):
                s, rate = _cube_profile(amplitude, duration, session.world.time_s - start)
                commands: list[JointCommand] = []
                for index, end, (left, right) in ends:
                    turn, side, spin = cube_end_rates(mode, index, end, s)
                    max_side = max(max_side, abs(side))
                    rates = wheel_rates_for(turn * rate, spin * rate)
                    max_wheel = max(max_wheel, *(abs(r) for r in rates))
                    commands += [
                        JointCommand(joint, ControlMode.EFFORT, WHEEL_DAMPING_NMS * value)
                        for joint, value in zip((left, right), rates, strict=True)
                    ]
                session.set_joint_commands(commands)
                runner.step(reference)
                measured = _cube_angle(mode, session)
                odometry = sum(
                    sign * entry.turn_rad
                    for sign, entry in zip(reference_sign, reference, strict=True)
                ) / len(reference)
                peak_angle = max(peak_angle, measured)
                peak_odometry = max(peak_odometry, odometry)
                max_error = max(max_error, abs(measured - odometry))
                max_edge = max(max_edge, _cube_edge_error(session))
            session.clear_joint_commands()
            run = CubeRun(
                mode=mode,
                amplitude_rad=amplitude,
                docked=docked,
                driven=len(ends),
                peak_angle_rad=peak_angle,
                final_angle_rad=_cube_angle(mode, session),
                peak_odometry_rad=peak_odometry,
                max_angle_error_rad=max_error,
                max_side_rate=max_side,
                max_wheel_rate_rad_s=max_wheel,
                max_edge_error_m=max_edge,
                peak_force_n=runner.peak_force_n,
                peak_moment_nm=runner.peak_moment_nm,
                clamps=len(session.surface_slide_report.clamps),
                releases=sum(
                    isinstance(e, (UndockCommitted, ConnectorOverloaded)) for e in runner.events
                ),
                connections_at_end=len(session.world.connections),
                events=runner.events,
            )
            # Report before holding, so the terminal explains what the window shows.
            if on_run is not None:
                on_run(run)
            runner.hold()
    finally:
        session.shutdown()
    return run


def _check_wheel_inverse(session: RuntimeSession) -> None:
    """Guard the hand inverse of the drive against the drive model itself."""
    spec = session.world.connector_spec(ConnectorInstanceId(f"{CUBE_STRUTS[0]}/upper"))
    assert spec.surface_drive is not None
    left, right = wheel_rates_for(0.1, 0.03)
    command = differential_slide_command(
        spec.surface_drive, left, right, sphere_radius_m=SHELL_RADIUS_M
    )
    assert math.isclose(command.tangential_velocity_m_s[0], SHELL_RADIUS_M * 0.1, rel_tol=1e-9)
    assert math.isclose(command.spin_rate_rad_s, 0.03, rel_tol=1e-9)


@dataclass(slots=True)
class CubeDemoResult:
    shear: CubeRun
    twist: CubeRun


def run_cube_demo(
    *,
    shear_rad: float = CUBE_SHEAR_RAD,
    twist_rad: float = CUBE_TWIST_RAD,
    settle_s: float = 0.5,
    view: bool = False,
    pace: float = 1.0,
    on_run: CubeReport | None = None,
) -> CubeDemoResult:
    """Shear a cube of eight nodes and twelve struts to 15 deg and back, then twist one 10 deg.

    Each motion starts from a fresh cube docked at time zero, because the
    vertical struts' x axes must point along the shear for one and along the
    twist for the other. With a viewer, each opens its own window and holds
    its final state until the window is closed.
    """
    loaded = RobotPackLoader().load(PACK)
    runs = []
    for mode, amplitude in (("shear", shear_rad), ("twist", twist_rad)):
        runs.append(
            _run_cube(
                loaded, mode, amplitude, settle_s=settle_s, view=view, pace=pace, on_run=on_run
            )
        )
    return CubeDemoResult(shear=runs[0], twist=runs[1])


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


def _describe_dock(event: DockCommitted) -> str:
    """One dock event and where it attached on the shell."""
    alignment = event.alignment.value + (
        ", nominal withheld" if event.nominal_alignment_withheld else ""
    )
    realization = event.realization.value if event.realization is not None else "point"
    text = f"{event.time_s:.3f} s docked {event.connection_id} ({realization}, {alignment})"
    attachment = event.attachment
    if attachment is None:
        return text
    normal = ", ".join(f"{value:+.4f}" for value in attachment.normal_local)
    return (
        f"{text}\n    at normal ({normal}), polar {math.degrees(attachment.polar_rad):.2f} deg, "
        f"azimuth {math.degrees(attachment.azimuth_rad):.2f} deg, "
        f"seat gap {attachment.seat_gap_m * 1000:.3f} mm"
    )


def _print_close(result: CloseDemoResult) -> None:
    print(_describe_dock(result.docked_on_a))
    if result.docked_on_b is None:
        print(f"the free end did not latch on node_b within {result.swing_s:.1f} s")
        return
    print(_describe_dock(result.docked_on_b))
    print(
        f"latched after a {result.swing_s:.3f} s swing: seat gap "
        f"{result.latch_seat_gap_m * 1000:.3f} mm (tolerance "
        f"{result.seat_tolerance_m * 1000:.0f} mm), tilt {result.latch_tilt_rad:.4f} rad "
        f"(tolerance {result.tilt_tolerance_rad:.2f} rad), free end at "
        f"{result.latch_speed_m_s * 1000:.2f} mm/s "
        f"(peak {result.peak_free_end_speed_m_s * 1000:.2f} mm/s)"
    )
    print(f"node_b moved {result.b_moved_before_latch_m * 1000:.3f} mm before the latch")
    for event in result.releases:
        print(
            f"released {event.connection_id} at h = {event.measured_force_n * 1000:.3f} mm, "
            f"{event.time_s - result.lift_started_s:.3f} s after the lift began"
        )
    print(f"connections at the end: {', '.join(result.connections_at_end) or 'none'}")


def _print_approach_run(title: str, run: ApproachRun) -> None:
    """Print one approach run; ``run_approach_demo`` calls it as each run finishes."""
    print(f"{title} at {run.speed_m_s * 1000:.0f} mm/s:", flush=True)
    print(
        f"  {run.region_steps} step{'' if run.region_steps == 1 else 's'} inside the seat "
        "and tilt tolerances before any contact, "
        f"{run.refused_on_velocity} refused on relative velocity; "
        f"closest seat gap {run.min_seat_gap_m * 1000:.3f} mm"
    )
    contact = (
        "never touched the node"
        if run.first_contact_s is None
        else f"first touched the node at {run.first_contact_s:.3f} s"
    )
    print(f"  {contact}")
    if run.docked is None:
        print("  never latched", flush=True)
        return
    print(f"  {_describe_dock(run.docked)}".replace("\n", "\n  "))
    assert run.latch_speed_m_s is not None and run.arrival_normal is not None
    arrived = ", ".join(f"{value:+.4f}" for value in run.arrival_normal)
    print(
        f"  arrived at ({arrived}), relative velocity at the latch "
        f"{run.latch_speed_m_s * 1000:.2f} mm/s",
        flush=True,
    )


def _print_cube_run(run: CubeRun) -> None:
    """Print one cube motion; ``run_cube_demo`` calls it as each motion finishes."""
    name = "shear" if run.mode == "shear" else "twist"
    print(f"cube {name} to {math.degrees(run.amplitude_rad):.0f} deg and back:")
    print(
        f"  {len(run.docked)} connections docked at time zero; {run.driven} strut ends "
        f"driven on their wheels (peak wheel rate {run.max_wheel_rate_rad_s:.3f} rad/s)"
    )
    print(
        f"  peak {name} {math.degrees(run.peak_angle_rad):.3f} deg from the node centres, "
        f"{math.degrees(run.peak_odometry_rad):.3f} deg from the wheel odometry; at most "
        f"{math.degrees(run.max_angle_error_rad):.3f} deg apart while moving (weld lag); "
        f"back to {math.degrees(run.final_angle_rad):.3f} deg"
    )
    print(
        f"  edges within {run.max_edge_error_m * 1000:.4f} mm of "
        f"{CUBE_EDGE_M * 1000:.3f} mm; peak weld force {run.peak_force_n:.4f} N, "
        f"moment {run.peak_moment_nm:.5f} N m"
    )
    print(
        f"  separation clamps {run.clamps}; overloads and undocks {run.releases}; "
        f"connections at the end {run.connections_at_end}",
        flush=True,
    )


def main(argv: Sequence[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Run a FreeSN continuous-docking demo on MuJoCo.")
    parser.add_argument("demo", choices=("node", "triangle", "close", "approach", "cube"))
    parser.add_argument("--view", action="store_true", help="watch in the MuJoCo viewer")
    parser.add_argument(
        "--pace",
        type=float,
        default=None,
        help="wall seconds per simulated second in the viewer (default: real time, "
        "and ten times slower for the 80 mm/s approaches)",
    )
    options = parser.parse_args(argv)
    pace = options.pace
    if options.view:
        print(
            "Each viewer window holds its final state when its run ends; close it to "
            "continue (approach opens three in turn, cube two).",
            flush=True,
        )
    runners: dict[str, Callable[[], object]] = {
        "node": lambda: _print_node(run_node_demo(view=options.view)),
        "triangle": lambda: _print_triangle(run_triangle_demo(view=options.view)),
        "close": lambda: _print_close(run_close_demo(view=options.view, pace=pace or 1.0)),
        # Each approach run is printed as it finishes, before its window holds.
        "approach": lambda: run_approach_demo(
            view=options.view, pace=pace, on_run=_print_approach_run
        ),
        "cube": lambda: run_cube_demo(view=options.view, pace=pace or 1.0, on_run=_print_cube_run),
    }
    runners[options.demo]()


if __name__ == "__main__":
    main()
