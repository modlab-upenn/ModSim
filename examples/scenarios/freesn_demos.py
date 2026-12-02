"""FreeSN continuous-docking demos on MuJoCo (docs/reference/robot-models/freesn.md).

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
    so the leading one cannot block the sweep (docs/reference/robot-models/freesn.md).

``approach``
    A free strut is given one initial twist toward a free node and coasts.
    At 10 mm/s on a line that misses the node's centre it latches wherever it
    arrives, snapped to nominal. At 80 mm/s the relative-velocity criterion
    refuses it as it enters the acceptance region; it latches only after its
    impact has slowed it. A fly-by at 80 mm/s, 2 mm off the shell, is refused
    on every step and never latches.

``reconfigure``
    Five nodes, fixed, in a strip of three equilateral triangles, and three
    struts. One after another, each strut lifts the magnets at one end until
    it is released, swings that end 60 deg about the node it still holds,
    lowering the magnets on the way, and latches on the next node. The
    topology goes from A-B, B-C, B-D to A-D, B-E, C-E. Idealised, like close.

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

from modsim_robotics.connectors.acceptance import AcceptanceResult
from modsim_robotics.connectors.surface import evaluate_surface_acceptance
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.events import (
    AssemblyMerged,
    AssemblySplit,
    ConnectorOverloaded,
    DockCommitted,
    Event,
    UndockCommitted,
)
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    JointInstanceId,
    ModuleInstanceId,
)
from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
from modsim_robotics.core.surface import central_angle
from modsim_robotics.core.transforms import (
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
from modsim_robotics.robot_packs import LoadedRobotPack, RobotPackLoader
from modsim_robotics.robot_packs.schema import ControlMode
from modsim_robotics.runtime.session import RuntimeSession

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
    from modsim_robotics_backend_mujoco.viewer import (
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


def _docks_on(event: Event, surface: ConnectorInstanceId) -> bool:
    """Whether ``event`` is a dock onto the surface connector ``surface``."""
    return isinstance(event, DockCommitted) and surface in (event.connector_a, event.connector_b)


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
    constants (docs/reference/continuous-docking.md 7.2), and 1 s brings the settled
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
# reconfigure: three struts migrate across a fixed strip of five nodes
# ----------------------------------------------------------------------
#
# Five nodes, fixed, form a strip of three equilateral triangles with
# 187 mm edges in one plane: A, B and C along the bottom, D over A-B and E
# over B-C. A migration holds a strut's upper end on node P, lifts the
# magnets at its lower end on node Q until the interim 3 mm rule releases
# it, keeps them lifted while the free end swings away from Q, drives on P
# to swing the free end 60 deg about P to node R (slowing near R), lowers
# the magnets on the way, and auto-latches on R.
#
# The triangle P-Q-R must have its third edge Q-R free: a strut there would
# be cut 9 mm into by the swinging strut's casters (docs/reference/robot-models/freesn.md). With
# that rule the sequence below moves each strut once and ends in a
# different topology:
#
#   start   A-B, B-C, B-D
#   1  the B-C strut holds C, swings B -> E   A-B, B-D, C-E
#   2  the B-D strut holds B, swings D -> E   A-B, B-E, C-E
#   3  the A-B strut holds A, swings B -> D   A-D, B-E, C-E

STRIP_NODES = {name: ModuleInstanceId(f"node_{name.lower()}") for name in "ABCDE"}
_STRIP_HEIGHT_M = TRIANGLE_EDGE_M * math.sqrt(3.0) / 2.0
STRIP_CENTRES: dict[str, Vec3] = {
    "A": (0.0, 0.0, 0.0),
    "B": (TRIANGLE_EDGE_M, 0.0, 0.0),
    "C": (2 * TRIANGLE_EDGE_M, 0.0, 0.0),
    "D": (TRIANGLE_EDGE_M / 2, _STRIP_HEIGHT_M, 0.0),
    "E": (1.5 * TRIANGLE_EDGE_M, _STRIP_HEIGHT_M, 0.0),
}
MIGRANTS = tuple(ModuleInstanceId(f"strut_{index}") for index in range(3))
RECONFIGURE_START: dict[ModuleInstanceId, tuple[str, str]] = {
    MIGRANTS[0]: ("A", "B"),
    MIGRANTS[1]: ("C", "B"),
    MIGRANTS[2]: ("B", "D"),
}
"""Each strut's (upper node, lower node) at the start: the upper end is the one it holds."""
RECONFIGURE_SEQUENCE: tuple[tuple[ModuleInstanceId, str, str, str], ...] = (
    (MIGRANTS[1], "C", "B", "E"),
    (MIGRANTS[2], "B", "D", "E"),
    (MIGRANTS[0], "A", "B", "D"),
)
"""(strut, held node P, released node Q, target node R) for each migration, in order."""
RECONFIGURE_START_EDGES = tuple(
    sorted("-".join(sorted(edge)) for edge in RECONFIGURE_START.values())
)
MIGRATION_DEG = 60.0
LIFT_MARGIN_M = 0.0005
"""Lift this far past the 3 mm release before swinging away, then hold there."""
LOWER_AFTER_RAD = math.radians(20.0)
"""Start lowering the magnets once the free end has swung this far from Q."""
MIGRATION_TIMEOUT_S = 20.0


def _topology(session: RuntimeSession) -> tuple[str, ...]:
    """Each connected strut as the edge it spans, e.g. 'A-B', sorted."""
    names = {module: name for name, module in STRIP_NODES.items()}
    ends: dict[ModuleInstanceId, list[str]] = {}
    for connection in session.world.connections:
        strut, _ = _point_side(connection)
        node = next(
            ModuleInstanceId(end.split("/")[0])
            for end in str(connection).split("<->")
            if end.endswith("/shell")
        )
        ends.setdefault(strut, []).append(names[node])
    return tuple(sorted("-".join(sorted(nodes)) for nodes in ends.values() if len(nodes) == 2))


@dataclass(slots=True)
class Migration:
    """One strut migration. Lengths in metres, angles in radians, times in s."""

    strut: ModuleInstanceId
    held: str
    released: str
    target: str
    released_at_h_m: float
    """The magnet height the interim rule released at."""
    sequence: tuple[str, ...]
    """The kinds of the topology events, in order: undock, split, dock, merge."""
    events: tuple[Event, ...]
    docked: DockCommitted | None
    latch_seat_gap_m: float
    latch_tilt_rad: float
    latch_speed_m_s: float
    magnet_height_at_latch_m: float | None
    peak_free_end_speed_m_s: float
    relatched_on_released: int
    """Docks onto the node it left, during this migration: kept at 0 by the lifted magnets."""
    topology_after: tuple[str, ...]
    duration_s: float


@dataclass(slots=True)
class ReconfigureDemoResult:
    start_topology: tuple[str, ...]
    migrations: tuple[Migration, ...]
    other_overloads: int
    """Overloads other than the magnet-height releases that undock each strut."""
    events: list[Event] = field(default_factory=list[Event])


MigrationReport = Callable[[int, Migration], None]
"""Called with each migration's number (from 1) and result as soon as it finishes."""


def _lift(session: RuntimeSession, strut: ModuleInstanceId, effort_n: float) -> None:
    joint = _joint(strut, "dof_lift_lower")
    if effort_n == 0.0:
        session.clear_joint_commands((joint,))
    else:
        session.set_joint_commands((JointCommand(joint, ControlMode.EFFORT, effort_n),))


def _migrate(
    session: RuntimeSession,
    runner: _Runner,
    strut: ModuleInstanceId,
    held: str,
    released: str,
    target: str,
) -> Migration:
    started = session.world.time_s
    mark = len(runner.events)
    free_end = ConnectorInstanceId(f"{strut}/lower")
    old_shell = ConnectorInstanceId(f"{STRIP_NODES[released]}/shell")
    new_shell = ConnectorInstanceId(f"{STRIP_NODES[target]}/shell")
    held_connection = next(
        c for c in session.world.connections if _point_side(c) == (strut, "upper")
    )

    # 1. Lift the free end's magnets past the 3 mm release, then hold them there.
    _lift(session, strut, -LIFT_EFFORT_N)
    released_at = math.nan
    while True:
        events = runner.step()
        for event in events:
            if isinstance(event, ConnectorOverloaded) and event.quantity == "magnet_height":
                released_at = event.measured_force_n
        height = session.world.magnet_height_m(free_end)
        assert height is not None
        if not math.isnan(released_at) and height > released_at + LIFT_MARGIN_M:
            break
        if session.world.time_s - started > MIGRATION_TIMEOUT_S:
            raise RuntimeError(f"{strut} was not released from node {released}")
    _lift(session, strut, 0.0)

    # 2. Swing on the held node toward the target, lowering the magnets on the way.
    centre, start_dir = STRIP_CENTRES[held], STRIP_CENTRES[released]
    end_dir = STRIP_CENTRES[target]
    a_from = math.atan2(start_dir[1] - centre[1], start_dir[0] - centre[0])
    a_to = math.atan2(end_dir[1] - centre[1], end_dir[0] - centre[0])
    sense = math.copysign(1.0, _wrap(a_to - a_from))
    session.drive_surface_slide_from_wheels(held_connection)
    attachment = session.world.surface_attachment(held_connection)
    assert attachment is not None
    normal0 = attachment.normal_local
    x_axis = attachment.frame_local.apply_direction((1.0, 0.0, 0.0))
    # Forward moves the attachment along its +x; the swing needs it along sense * (z x n).
    drive_sign = math.copysign(1.0, vec_dot(vec_scale(vec_cross(UP, normal0), sense), x_axis))
    wheels = _wheels(session, strut, "upper")
    effort = 0.0
    lowering = lowered = False
    docked: DockCommitted | None = None
    acceptance: AcceptanceResult | None = None
    peak_speed = 0.0
    total = math.radians(MIGRATION_DEG)
    while docked is None:
        normal = _attachment_normal(session, held_connection)
        swung = sense * _wrap(math.atan2(normal[1], normal[0]) - math.atan2(normal0[1], normal0[0]))
        remaining = total - swung
        wanted = CLOSE_FAST_EFFORT if remaining > CLOSE_SLOW_RAD else CLOSE_SLOW_EFFORT
        if wanted != effort:
            effort = wanted
            session.set_joint_commands(
                tuple(
                    JointCommand(j, ControlMode.EFFORT, drive_sign * effort * WHEEL_EFFORT_NM)
                    for j in wheels
                )
            )
        height = session.world.magnet_height_m(free_end)
        assert height is not None
        if not lowering and swung > LOWER_AFTER_RAD:
            lowering = True
            _lift(session, strut, LIFT_EFFORT_N)
        if lowering and not lowered and height <= 0.0:
            lowered = True
            _lift(session, strut, 0.0)
        events = runner.step()
        acceptance = _pair_acceptance(session, free_end, new_shell)
        peak_speed = max(peak_speed, vec_norm(session.world.connector(free_end).world_velocity_m_s))
        docked = next((e for e in events if _docks_on(e, new_shell)), None)
        if session.world.time_s - started > MIGRATION_TIMEOUT_S:
            raise RuntimeError(f"{strut} did not latch on node {target}")
    session.clear_joint_commands(wheels)
    _lift(session, strut, 0.0)
    assert acceptance is not None
    window = tuple(runner.events[mark:])
    kinds = (UndockCommitted, AssemblySplit, DockCommitted, AssemblyMerged)
    return Migration(
        strut=strut,
        held=held,
        released=released,
        target=target,
        released_at_h_m=released_at,
        sequence=tuple(type(e).__name__ for e in window if isinstance(e, kinds)),
        events=window,
        docked=docked,
        latch_seat_gap_m=acceptance.criterion("position").measured,
        latch_tilt_rad=acceptance.criterion("axis_alignment").measured,
        latch_speed_m_s=acceptance.criterion("relative_velocity").measured,
        magnet_height_at_latch_m=session.world.magnet_height_m(free_end),
        peak_free_end_speed_m_s=peak_speed,
        relatched_on_released=sum(_docks_on(e, old_shell) for e in window),
        topology_after=_topology(session),
        duration_s=session.world.time_s - started,
    )


def run_reconfigure_demo(
    *,
    settle_s: float = 0.3,
    view: bool = False,
    pace: float = 1.0,
    on_migration: MigrationReport | None = None,
) -> ReconfigureDemoResult:
    """Migrate three struts, one after another, across a fixed strip of five nodes.

    The nodes are placed ``fixed``: a staging simplification, standing in for
    the rest of a structure that would hold them. Only the struts move, by
    their wheels and lifts.
    """
    loaded = RobotPackLoader().load(PACK)
    placements = [
        ModulePlacement(module, NODE_TYPE, Transform(translation=STRIP_CENTRES[name]), fixed=True)
        for name, module in STRIP_NODES.items()
    ]
    placements += [
        ModulePlacement(
            strut, STRUT_TYPE, strut_between(STRIP_CENTRES[upper], STRIP_CENTRES[lower])
        )
        for strut, (upper, lower) in RECONFIGURE_START.items()
    ]
    session = _session(loaded, placements)
    migrations: list[Migration] = []
    try:
        with _maybe_viewer(session, view) as viewer:
            runner = _Runner(session, viewer, pace, title="reconfigure: three migrations")
            runner.step()
            start = _topology(session)
            for number, (strut, held, released, target) in enumerate(RECONFIGURE_SEQUENCE, start=1):
                _overlay(
                    viewer,
                    runner.title,
                    f"move {number}: {strut} holds {held}, swings {released} -> {target}",
                )
                migration = _migrate(session, runner, strut, held, released, target)
                runner.run(settle_s)
                migrations.append(migration)
                if on_migration is not None:
                    on_migration(number, migration)
            result = ReconfigureDemoResult(
                start_topology=start,
                migrations=tuple(migrations),
                other_overloads=sum(
                    isinstance(e, ConnectorOverloaded) and e.quantity != "magnet_height"
                    for e in runner.events
                ),
                events=runner.events,
            )
            runner.hold()
    finally:
        session.shutdown()
    return result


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


def _describe_event(event: Event) -> str:
    """One topology or release event on one line (a dock on two)."""
    if isinstance(event, DockCommitted):
        return _describe_dock(event)
    if isinstance(event, UndockCommitted):
        return f"{event.time_s:.3f} s undocked {event.connection_id}"
    if isinstance(event, ConnectorOverloaded):
        return (
            f"{event.time_s:.3f} s released {event.connection_id}: {event.quantity} "
            f"{event.measured_force_n * 1000:.3f} mm over {event.limit_n * 1000:.0f} mm"
        )
    if isinstance(event, AssemblySplit):
        return f"{event.time_s:.3f} s split {event.source_assembly_id} into {len(event.resulting)}"
    if isinstance(event, AssemblyMerged):
        return f"{event.time_s:.3f} s merged {len(event.merged_from)} into {event.assembly_id}"
    return f"{event.time_s:.3f} s {type(event).__name__}"


def _print_migration(number: int, migration: Migration) -> None:
    """Print one migration; ``run_reconfigure_demo`` calls it as each one finishes."""
    print(
        f"move {number}: {migration.strut} holds {migration.held}, swings its free end "
        f"{migration.released} -> {migration.target} ({migration.duration_s:.2f} s)"
    )
    shown = (UndockCommitted, AssemblySplit, DockCommitted, AssemblyMerged, ConnectorOverloaded)
    for event in migration.events:
        if isinstance(event, shown):
            print("  " + _describe_event(event).replace("\n", "\n  "))
    print(
        f"  latched at seat gap {migration.latch_seat_gap_m * 1000:.3f} mm, tilt "
        f"{migration.latch_tilt_rad:.4f} rad, free end at "
        f"{migration.latch_speed_m_s * 1000:.2f} mm/s (peak "
        f"{migration.peak_free_end_speed_m_s * 1000:.2f} mm/s); docks back on "
        f"{migration.released}: {migration.relatched_on_released}"
    )
    print(f"  topology: {', '.join(migration.topology_after)}", flush=True)


def _run_and_print_reconfigure(*, view: bool, pace: float) -> None:
    print(f"start topology: {', '.join(RECONFIGURE_START_EDGES)}", flush=True)
    result = run_reconfigure_demo(view=view, pace=pace, on_migration=_print_migration)
    print(f"overloads other than the magnet-height releases: {result.other_overloads}")


def main(argv: Sequence[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Run a FreeSN continuous-docking demo on MuJoCo.")
    parser.add_argument("demo", choices=("node", "triangle", "close", "approach", "reconfigure"))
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
            "continue (approach opens three in turn).",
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
        "reconfigure": lambda: _run_and_print_reconfigure(view=options.view, pace=pace or 1.0),
    }
    runners[options.demo]()


if __name__ == "__main__":
    main()
