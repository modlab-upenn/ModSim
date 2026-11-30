"""Nonblocking FreeSN wheel/lift demonstrations using the selected Robot Pack.

The geometry, efforts, and migration rules follow the independent FreeSN
examples. A control generator yields at every physics boundary; only step()
advances the caller-owned RuntimeSession. No example files or viewers are loaded.
"""

from __future__ import annotations

import math
from collections.abc import Generator, Mapping
from dataclasses import replace
from types import MappingProxyType

from modsim_robotics.backends.base import BackendError, SupportsModuleKinematics
from modsim_robotics.connectors.acceptance import AcceptanceResult
from modsim_robotics.connectors.surface import evaluate_surface_acceptance
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.events import ConnectorOverloaded, DockCommitted, Event
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    JointInstanceId,
    ModuleInstanceId,
)
from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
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
from modsim_robotics.robot_packs.schema import ControlMode, RobotPack, SurfaceRealization
from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.reconfiguration import ReconfigurationPhase, ReconfigurationStatus
from modsim_robotics.runtime.requirements import DEMO_REQUIREMENTS
from modsim_robotics.runtime.session import RuntimeSession

FREESN_DEMOS: frozenset[RuntimeDemo] = frozenset(
    demo for demo in RuntimeDemo if demo.value.startswith("freesn_")
)
"""Built-in FreeSN demonstrations with heterogeneous node/strut scenes."""

_NODE_TYPE = "freesn_node"
_STRUT_TYPE = "freesn_strut"
_SHELL_RADIUS_M = 0.06
_STRUT_CENTRE_TO_NODE_M = 0.0934908597
_WHEEL_RADIUS_M = 0.01
_TRACK_M = 0.048
_WHEEL_EFFORT_NM = 2.0944e-4
_LIFT_EFFORT_N = 87.0
_UP: Vec3 = (0.0, 0.0, 1.0)
_NODE = ModuleInstanceId("node_0")
_DRIVER = ModuleInstanceId("strut_0")
_SPINNER = ModuleInstanceId("strut_1")
_NODES = tuple(ModuleInstanceId(f"node_{i}") for i in range(3))
_STRUTS = tuple(ModuleInstanceId(f"strut_{i}") for i in range(3))
_TRIANGLE_EDGE_M = 2 * _STRUT_CENTRE_TO_NODE_M
_NODE_A = ModuleInstanceId("node_a")
_NODE_B = ModuleInstanceId("node_b")
_BRIDGE = ModuleInstanceId("strut_0")
_BRIDGE_LENGTH_M = _TRIANGLE_EDGE_M
_CLOSE_START_RAD = -0.6
_CLOSE_SLOW_RAD = 0.15
_CLOSE_FAST_EFFORT = 0.5
_CLOSE_SLOW_EFFORT = 0.15
_LONE_NODE = _NODE
_COASTER = _DRIVER
_APPROACH_TARGET: Vec3 = (
    math.sin(math.radians(55)) * math.cos(math.radians(35)),
    math.sin(math.radians(55)) * math.sin(math.radians(35)),
    math.cos(math.radians(55)),
)
_APPROACH_OBLIQUE_RAD = math.radians(15)
_APPROACH_START_M = 0.025
_FLY_BY_GAP_M = 0.002
_STRIP_NODES = {name: ModuleInstanceId(f"node_{name.lower()}") for name in "ABCDE"}
_STRIP_HEIGHT_M = _TRIANGLE_EDGE_M * math.sqrt(3.0) / 2.0
_STRIP_CENTRES: dict[str, Vec3] = {
    "A": (0.0, 0.0, 0.0),
    "B": (_TRIANGLE_EDGE_M, 0.0, 0.0),
    "C": (2 * _TRIANGLE_EDGE_M, 0.0, 0.0),
    "D": (_TRIANGLE_EDGE_M / 2, _STRIP_HEIGHT_M, 0.0),
    "E": (1.5 * _TRIANGLE_EDGE_M, _STRIP_HEIGHT_M, 0.0),
}
_RECONFIGURE_START = {_STRUTS[0]: ("A", "B"), _STRUTS[1]: ("C", "B"), _STRUTS[2]: ("B", "D")}
_RECONFIGURE_SEQUENCE = (
    (_STRUTS[1], "C", "B", "E"),
    (_STRUTS[2], "B", "D", "E"),
    (_STRUTS[0], "A", "B", "D"),
)
_Control = Generator[None, tuple[Event, ...], None]


def _strut_pose(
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
        translation=vec_add(centre, vec_scale(n, _STRUT_CENTRE_TO_NODE_M)), rotation=rotation
    )


def _strut_between(upper_node: Vec3, lower_node: Vec3, *, plane_normal: Vec3 = _UP) -> Transform:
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
    seated = _strut_pose(normal, centre=centre)
    axis = vec_scale(vec_normalize(normal), -1.0)
    x_now = seated.apply_direction((1.0, 0.0, 0.0))
    x_want = vec_normalize(vec_sub(heading, vec_scale(axis, vec_dot(heading, axis))))
    turn = math.atan2(vec_dot(vec_cross(x_now, x_want), axis), vec_dot(x_now, x_want))
    return _strut_pose(normal, spin_rad=turn, centre=centre)


def _attachment_normal(session: RuntimeSession, connection: ConnectionId) -> Vec3:
    attachment = session.world.surface_attachment(connection)
    assert attachment is not None, connection
    return attachment.normal_local


def _attachment_spin(session: RuntimeSession, connection: ConnectionId) -> float:
    attachment = session.world.surface_attachment(connection)
    assert attachment is not None, connection
    return attachment.spin_rad


def _approach_start(speed_m_s: float, *, fly_by: bool) -> tuple[Transform, Vec3]:
    """The strut's initial pose and velocity for one run."""
    seated = _strut_pose(_APPROACH_TARGET, spin_rad=0.4)
    if fly_by:
        # Along the strut's x: the wheels, at +-y, stay clear all the way past.
        along = seated.apply_direction((1.0, 0.0, 0.0))
        closest = vec_add(seated.translation, vec_scale(_APPROACH_TARGET, _FLY_BY_GAP_M))
        start = vec_sub(closest, vec_scale(along, 0.03))
    else:
        side = vec_normalize(vec_cross(_APPROACH_TARGET, _UP))
        along = vec_add(
            vec_scale(_APPROACH_TARGET, -math.cos(_APPROACH_OBLIQUE_RAD)),
            vec_scale(side, math.sin(_APPROACH_OBLIQUE_RAD)),
        )
        start = vec_sub(seated.translation, vec_scale(along, _APPROACH_START_M))
    return Transform(translation=start, rotation=seated.rotation), vec_scale(along, speed_m_s)


def _topology(session: RuntimeSession) -> tuple[str, ...]:
    """Each connected strut as the edge it spans, e.g. 'A-B', sorted."""
    names = {module: name for name, module in _STRIP_NODES.items()}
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


def require_freesn_pack(pack: RobotPack) -> None:
    """Validate the heterogeneous module and drive data used by FreeSN presets.

    Args:
        pack: Selected project pack; no backend or files are loaded.

    Raises:
        ValueError: Required node/strut connectors or wheel/lift joints are missing.
    """
    modules = pack.hardware_catalog.module_types
    if not {_NODE_TYPE, _STRUT_TYPE} <= modules.keys():
        raise ValueError("FreeSN demos require freesn_node and freesn_strut module types.")
    node = {c.id: c for c in modules[_NODE_TYPE].connectors}
    strut = {c.id: c for c in modules[_STRUT_TYPE].connectors}
    joints = {j.id for j in modules[_STRUT_TYPE].joints}
    required = {
        f"dof_{kind}_{end}{side}"
        for end in ("upper", "lower")
        for kind, sides in (("lift", ("",)), ("wheel", ("_left", "_right")))
        for side in sides
    }
    if "shell" not in node or not {"upper", "lower"} <= strut.keys() or not required <= joints:
        raise ValueError(
            "FreeSN demos require shell, upper/lower connectors and wheel/lift joints."
        )
    if any(
        strut[end].surface_drive is None or strut[end].magnet_height_joint is None
        for end in ("upper", "lower")
    ):
        raise ValueError("FreeSN strut connectors require surface_drive and magnet_height_joint.")
    if pack.hardware_catalog.connector_types[node["shell"].connector_type].surface is None:
        raise ValueError("FreeSN node shell must declare a spherical surface.")


def freesn_demo_duration_s(demo: RuntimeDemo) -> float:
    """Return the default execution budget in seconds for a FreeSN preset.

    Args:
        demo: FreeSN preset, including one independently runnable approach case.

    Returns:
        Simulation-time budget covering every phase and its bounded waits.

    Raises:
        ValueError: The preset is not a FreeSN demonstration.
    """
    durations = {
        RuntimeDemo.FREESN_NODE: 7.0,
        RuntimeDemo.FREESN_TRIANGLE: 2.0,
        RuntimeDemo.FREESN_CLOSE: 21.0,
        RuntimeDemo.FREESN_APPROACH_SLOW: 3.5,
        RuntimeDemo.FREESN_APPROACH_IMPACT: 1.0,
        RuntimeDemo.FREESN_APPROACH_FLYBY: 0.75,
        RuntimeDemo.FREESN_RECONFIGURE: 65.0,
    }
    if demo not in durations:
        raise ValueError(f"Not a FreeSN demonstration: {demo}")
    return durations[demo]


def build_freesn_scene(demo: RuntimeDemo) -> SceneSpec:
    """Build one heterogeneous FreeSN scene without constructing a backend.

    Args:
        demo: FreeSN preset. Fixed nodes provide the authored staging supports.

    Returns:
        Node/strut placements with zero gravity, no ground, and a 1 ms timestep.

    Raises:
        ValueError: The preset is not a FreeSN demonstration.
    """
    if demo is RuntimeDemo.FREESN_NODE:
        placements = [
            ModulePlacement(_NODE, _NODE_TYPE, Transform.identity()),
            ModulePlacement(_DRIVER, _STRUT_TYPE, _strut_pose((0.0, 0.0, -1.0))),
            ModulePlacement(_SPINNER, _STRUT_TYPE, _strut_pose((1.0, 0.0, 0.0), connector="lower")),
        ]
    elif demo is RuntimeDemo.FREESN_TRIANGLE:
        edge = _TRIANGLE_EDGE_M
        centres: tuple[Vec3, ...] = (
            (0.0, 0.0, 0.0),
            (edge, 0.0, 0.0),
            (edge / 2, edge * math.sqrt(3) / 2, 0.0),
        )
        placements = [
            ModulePlacement(n, _NODE_TYPE, Transform(translation=c))
            for n, c in zip(_NODES, centres, strict=True)
        ]
        placements += [
            ModulePlacement(s, _STRUT_TYPE, _strut_between(centres[i], centres[(i + 1) % 3]))
            for i, s in enumerate(_STRUTS)
        ]
    elif demo is RuntimeDemo.FREESN_CLOSE:
        normal = (math.cos(_CLOSE_START_RAD), math.sin(_CLOSE_START_RAD), 0.0)
        heading = (-math.sin(_CLOSE_START_RAD), math.cos(_CLOSE_START_RAD), 0.0)
        placements = [
            ModulePlacement(_NODE_A, _NODE_TYPE, Transform.identity(), fixed=True),
            ModulePlacement(
                _NODE_B, _NODE_TYPE, Transform(translation=(_BRIDGE_LENGTH_M, 0.0, 0.0))
            ),
            ModulePlacement(_BRIDGE, _STRUT_TYPE, _strut_pose_heading(normal, heading)),
        ]
    elif demo is RuntimeDemo.FREESN_RECONFIGURE:
        placements = [
            ModulePlacement(m, _NODE_TYPE, Transform(translation=_STRIP_CENTRES[n]), fixed=True)
            for n, m in _STRIP_NODES.items()
        ]
        placements += [
            ModulePlacement(
                s, _STRUT_TYPE, _strut_between(_STRIP_CENTRES[upper], _STRIP_CENTRES[lower])
            )
            for s, (upper, lower) in _RECONFIGURE_START.items()
        ]
    elif demo in FREESN_DEMOS:
        pose, _ = _approach_start(
            0.01 if demo is RuntimeDemo.FREESN_APPROACH_SLOW else 0.08,
            fly_by=demo is RuntimeDemo.FREESN_APPROACH_FLYBY,
        )
        placements = [
            ModulePlacement(_LONE_NODE, _NODE_TYPE, Transform.identity()),
            ModulePlacement(_COASTER, _STRUT_TYPE, pose),
        ]
    else:
        raise ValueError(f"Not a FreeSN demonstration: {demo}")
    return SceneSpec.of(placements).with_world(WorldSettings(timestep_s=0.001))


class FreeSNScenario:
    """Advance an effort-driven FreeSN demo on a caller-owned runtime session.

    Args:
        session: Loaded FreeSN session. The caller retains backend shutdown ownership.
        demo: FreeSN preset. No example file, root-pose controller, or viewer is loaded.
        dt_s: Step in seconds, positive and at most 1 ms.

    Raises:
        ValueError: Pack, preset, timestep, or backend capabilities are unsuitable.
        BackendError: An approach backend cannot set the initial module twist.
    """

    def __init__(self, session: RuntimeSession, demo: RuntimeDemo, dt_s: float = 0.001) -> None:
        if demo not in FREESN_DEMOS:
            raise ValueError(f"Not a FreeSN demonstration: {demo}")
        if not math.isfinite(dt_s) or not 0 < dt_s <= 0.001:
            raise ValueError("FreeSN requires a positive timestep no greater than 0.001 s.")
        require_freesn_pack(session.world.pack)
        problems = DEMO_REQUIREMENTS[demo].problems(session.adapter.capabilities())
        if problems:
            raise ValueError("FreeSN physics requires " + ", ".join(problems))
        self.session, self.demo, self.dt_s = session, demo, dt_s
        self._measurements: dict[str, float] = {}
        self.status = ReconfigurationStatus(
            ReconfigurationPhase.HOLDING_INITIAL,
            session.world.time_s,
            demo.value,
            demo.value.replace("_", " ").capitalize(),
            None,
            3 if demo is RuntimeDemo.FREESN_RECONFIGURE else 1,
            "Docking the initial FreeSN scene",
        )
        self._control = self._run()
        next(self._control)

    @property
    def measurements(self) -> Mapping[str, float]:
        """Return measured diagnostic quantities without copying canonical state.

        Returns:
            Read-only scalar measurements in metres, radians, seconds, or counts,
            as indicated by each key's suffix.
        """
        return MappingProxyType(self._measurements)

    def step(self) -> tuple[Event, ...]:
        """Advance one physics step and update commands, diagnostics, and status.

        Returns:
            Canonical step events, or an empty tuple after termination. Controller
            failures clear commands and record FAILED with an actionable detail.
        """
        if self.status.phase in {ReconfigurationPhase.COMPLETE, ReconfigurationPhase.FAILED}:
            return ()
        events = self.session.step(self.dt_s)
        try:
            self._control.send(events)
        except StopIteration:
            self.session.clear_joint_commands()
            self._phase(ReconfigurationPhase.COMPLETE, "FreeSN demonstration complete")
        except (RuntimeError, ValueError, KeyError) as error:
            self.session.clear_joint_commands()
            self._control.close()
            self._phase(ReconfigurationPhase.FAILED, str(error))
        self.status = replace(self.status, time_s=self.session.world.time_s)
        return events

    def _phase(self, phase: ReconfigurationPhase, detail: str, action: int = 0) -> None:
        self.status = replace(
            self.status,
            phase=phase,
            time_s=self.session.world.time_s,
            action_index=action,
            detail=detail,
        )

    def _wait(self, duration_s: float) -> _Control:
        until = self.session.world.time_s + duration_s
        while self.session.world.time_s < until - 1e-10:
            yield

    def _initial_docks(self, events: tuple[Event, ...], count: int) -> tuple[DockCommitted, ...]:
        docked = tuple(e for e in events if isinstance(e, DockCommitted))
        if len(docked) != count or any(
            e.realization is not SurfaceRealization.DRIVEN_FIXED for e in docked
        ):
            raise RuntimeError(f"FreeSN requires {count} initial driven_fixed connections.")
        return docked

    def _wheel_effort(self, strut: ModuleInstanceId, end: str, effort: float) -> None:
        self.session.set_joint_commands(
            tuple(
                JointCommand(j, ControlMode.EFFORT, effort)
                for j in _wheels(self.session, strut, end)
            )
        )

    def _lift(self, strut: ModuleInstanceId, effort: float, end: str = "lower") -> None:
        joint = _joint(strut, f"dof_lift_{end}")
        if effort:
            self.session.set_joint_commands((JointCommand(joint, ControlMode.EFFORT, effort),))
        else:
            self.session.clear_joint_commands((joint,))

    def _run(self) -> _Control:
        if self.demo is RuntimeDemo.FREESN_NODE:
            yield from self._node()
        elif self.demo is RuntimeDemo.FREESN_TRIANGLE:
            yield from self._triangle()
        elif self.demo is RuntimeDemo.FREESN_CLOSE:
            yield from self._close()
        elif self.demo is RuntimeDemo.FREESN_RECONFIGURE:
            yield from self._reconfigure()
        else:
            yield from self._approach()

    def _node(self) -> _Control:
        events = yield
        docked = self._initial_docks(events, 2)
        connections = {_point_side(e.connection_id)[0]: e.connection_id for e in docked}
        driver, spinner = connections[_DRIVER], connections[_SPINNER]
        for connection in (driver, spinner):
            self.session.drive_surface_slide_from_wheels(connection)
        driver_start = _attachment_normal(self.session, driver)
        spinner_start = _attachment_normal(self.session, spinner)
        spin_start = _attachment_spin(self.session, spinner)
        self._wheel_effort(_DRIVER, "upper", _WHEEL_EFFORT_NM)
        left, right = _wheels(self.session, _SPINNER, "lower")
        self.session.set_joint_commands(
            (
                JointCommand(left, ControlMode.EFFORT, -_WHEEL_EFFORT_NM),
                JointCommand(right, ControlMode.EFFORT, _WHEEL_EFFORT_NM),
            )
        )
        self._phase(ReconfigurationPhase.PIVOTING, "Driving and spinning on the node shell")
        yield from self._wait(1.0)
        self.session.clear_joint_commands()
        yield from self._wait(1.0)
        self._measurements.update(
            driver_travel_m=angle_between(driver_start, _attachment_normal(self.session, driver))
            * _SHELL_RADIUS_M,
            spinner_travel_m=angle_between(spinner_start, _attachment_normal(self.session, spinner))
            * _SHELL_RADIUS_M,
            spinner_spin_rad=_wrap(_attachment_spin(self.session, spinner) - spin_start),
        )
        self._phase(
            ReconfigurationPhase.UNDOCKING, "Lifting both magnets past the interim 3 mm release"
        )
        self._lift(_DRIVER, -_LIFT_EFFORT_N, "upper")
        self._lift(_SPINNER, -_LIFT_EFFORT_N)
        self._measurements["lift_started_s"] = self.session.world.time_s
        yield from self._wait(4.5)
        if self.session.world.connections:
            raise RuntimeError("FreeSN magnets did not release both struts.")

    def _triangle(self) -> _Control:
        events = yield
        self._initial_docks(events, 6)
        before = {
            node: self.session.world.module(node).pose.relative_to(
                self.session.world.module(_NODES[0]).pose
            )
            for node in _NODES[1:]
        }
        for connection in sorted(self.session.world.connections):
            if not str(connection).startswith(f"{_NODES[0]}/"):
                continue
            attachment = self.session.world.surface_attachment(connection)
            if attachment is None:
                raise RuntimeError("FreeSN triangle is missing a surface attachment.")
            frame = attachment.frame_local
            forward = vec_dot(
                vec_cross(_UP, frame.translation), frame.apply_direction((1.0, 0.0, 0.0))
            )
            strut, end = _point_side(connection)
            self._wheel_effort(strut, end, math.copysign(_WHEEL_EFFORT_NM, forward))
            self.session.drive_surface_slide_from_wheels(connection)
        self._phase(ReconfigurationPhase.PIVOTING, "Turning the connected triangle about node 0")
        yield from self._wait(1.5)
        self.session.clear_joint_commands()
        yield from self._wait(0.3)
        for node in _NODES[1:]:
            old = before[node].translation
            new = (
                self.session.world.module(node)
                .pose.relative_to(self.session.world.module(_NODES[0]).pose)
                .translation
            )
            self._measurements[f"{node}_turn_rad"] = _wrap(
                math.atan2(new[1], new[0]) - math.atan2(old[1], old[0])
            )
            self._measurements[f"{node}_edge_m"] = vec_norm(new)
        if len(self.session.world.connections) != 6:
            raise RuntimeError("FreeSN triangle lost a connection.")

    def _close(self) -> _Control:
        events = yield
        (on_a,) = self._initial_docks(events, 1)
        self.session.drive_surface_slide_from_wheels(on_a.connection_id)
        self._phase(ReconfigurationPhase.APPROACHING, "Swinging the free end toward node B")
        started = self.session.world.time_s
        shell = ConnectorInstanceId(f"{_NODE_B}/shell")
        while True:
            normal = _attachment_normal(self.session, on_a.connection_id)
            remaining = -math.atan2(normal[1], normal[0])
            effort = _CLOSE_FAST_EFFORT if remaining > _CLOSE_SLOW_RAD else _CLOSE_SLOW_EFFORT
            self._wheel_effort(_BRIDGE, "upper", effort * _WHEEL_EFFORT_NM)
            events = yield
            if any(_docks_on(event, shell) for event in events):
                self._measurements["latch_time_s"] = self.session.world.time_s
                break
            if self.session.world.time_s - started > 15.0:
                raise RuntimeError("FreeSN free end did not latch on node B within 15 s.")
        self.session.clear_joint_commands()
        yield from self._wait(0.5)
        self._phase(ReconfigurationPhase.UNDOCKING, "Lifting the B-end magnets; retaining node A")
        self._measurements["lift_started_s"] = self.session.world.time_s
        self._lift(_BRIDGE, -_LIFT_EFFORT_N)
        yield from self._wait(4.5)
        if tuple(self.session.world.connections) != (on_a.connection_id,):
            raise RuntimeError("FreeSN release must leave only the original node-A connection.")

    def _approach(self) -> _Control:
        slow = self.demo is RuntimeDemo.FREESN_APPROACH_SLOW
        fly_by = self.demo is RuntimeDemo.FREESN_APPROACH_FLYBY
        _, velocity = _approach_start(0.01 if slow else 0.08, fly_by=fly_by)
        if not isinstance(self.session.adapter, SupportsModuleKinematics):
            raise BackendError("FreeSN approach requires an initial module twist.")
        self.session.adapter.set_module_twist(_COASTER, linear_m_s=velocity)
        self._phase(
            ReconfigurationPhase.APPROACHING,
            "Coasting past the node" if fly_by else "Coasting toward the node",
        )
        apex, shell = (
            ConnectorInstanceId(f"{_COASTER}/upper"),
            ConnectorInstanceId(f"{_LONE_NODE}/shell"),
        )
        until = self.session.world.time_s + freesn_demo_duration_s(self.demo)
        latched = False
        self._measurements["velocity_refusals"] = 0.0
        while self.session.world.time_s < until - 1e-10:
            events = yield
            acceptance = _pair_acceptance(self.session, apex, shell)
            if any(isinstance(e, DockCommitted) for e in events) and not latched:
                latched = True
                self._measurements["latch_time_s"] = self.session.world.time_s
                if acceptance is not None:
                    self._measurements["latch_speed_m_s"] = acceptance.criterion(
                        "relative_velocity"
                    ).measured
            if (
                acceptance is not None
                and acceptance.criterion("position").satisfied
                and acceptance.criterion("axis_alignment").satisfied
                and not acceptance.criterion("relative_velocity").satisfied
            ):
                self._measurements["velocity_refusals"] += 1
        if latched == fly_by:
            raise RuntimeError("FreeSN approach did not produce the expected latch/refusal result.")

    def _reconfigure(self) -> _Control:
        events = yield
        self._initial_docks(events, 6)
        for index, (strut, held, released, target) in enumerate(_RECONFIGURE_SEQUENCE):
            self._phase(
                ReconfigurationPhase.UNDOCKING,
                f"{strut}: releasing {released}, holding {held}",
                index,
            )
            yield from self._migrate(strut, held, released, target)
            yield from self._wait(0.3)
            self._measurements["migrations_completed"] = float(index + 1)
        if _topology(self.session) != ("A-D", "B-E", "C-E"):
            raise RuntimeError("FreeSN reconfiguration did not reach A-D, B-E, C-E.")

    def _migrate(self, strut: ModuleInstanceId, held: str, released: str, target: str) -> _Control:
        started = self.session.world.time_s
        free_end = ConnectorInstanceId(f"{strut}/lower")
        new_shell = ConnectorInstanceId(f"{_STRIP_NODES[target]}/shell")
        held_connection = next(
            c for c in self.session.world.connections if _point_side(c) == (strut, "upper")
        )
        self._lift(strut, -_LIFT_EFFORT_N)
        released_at: float | None = None
        while True:
            events = yield
            for event in events:
                if isinstance(event, ConnectorOverloaded) and event.quantity == "magnet_height":
                    released_at = event.measured_force_n
            height = self.session.world.magnet_height_m(free_end)
            if height is not None and released_at is not None and height > released_at + 0.0005:
                break
            if self.session.world.time_s - started > 20.0:
                raise RuntimeError(f"{strut} was not released from node {released}.")
        self._lift(strut, 0.0)
        centre = _STRIP_CENTRES[held]
        start_dir, end_dir = _STRIP_CENTRES[released], _STRIP_CENTRES[target]
        a_from = math.atan2(start_dir[1] - centre[1], start_dir[0] - centre[0])
        a_to = math.atan2(end_dir[1] - centre[1], end_dir[0] - centre[0])
        sense = math.copysign(1.0, _wrap(a_to - a_from))
        self.session.drive_surface_slide_from_wheels(held_connection)
        attachment = self.session.world.surface_attachment(held_connection)
        if attachment is None:
            raise RuntimeError("FreeSN migration lost its held attachment.")
        normal0 = attachment.normal_local
        x_axis = attachment.frame_local.apply_direction((1.0, 0.0, 0.0))
        drive_sign = math.copysign(1.0, vec_dot(vec_scale(vec_cross(_UP, normal0), sense), x_axis))
        lowering = lowered = False
        self._phase(
            ReconfigurationPhase.APPROACHING,
            f"{strut}: swinging {released} to {target}",
            self.status.action_index or 0,
        )
        while True:
            normal = _attachment_normal(self.session, held_connection)
            swung = sense * _wrap(
                math.atan2(normal[1], normal[0]) - math.atan2(normal0[1], normal0[0])
            )
            remaining = math.pi / 3 - swung
            effort = _CLOSE_FAST_EFFORT if remaining > _CLOSE_SLOW_RAD else _CLOSE_SLOW_EFFORT
            self._wheel_effort(strut, "upper", drive_sign * effort * _WHEEL_EFFORT_NM)
            height = self.session.world.magnet_height_m(free_end)
            if height is None:
                raise RuntimeError("FreeSN migration cannot measure magnet height.")
            if not lowering and swung > math.radians(20):
                lowering = True
                self._lift(strut, _LIFT_EFFORT_N)
            if lowering and not lowered and height <= 0.0:
                lowered = True
                self._lift(strut, 0.0)
            events = yield
            if any(_docks_on(event, new_shell) for event in events):
                break
            if self.session.world.time_s - started > 20.0:
                raise RuntimeError(f"{strut} did not latch on node {target}.")
        self.session.clear_joint_commands(_wheels(self.session, strut, "upper"))
        self._lift(strut, 0.0)
