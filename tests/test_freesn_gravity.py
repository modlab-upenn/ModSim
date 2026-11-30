"""FreeSN struts under gravity on a node fixed in the world (MuJoCo).

The demos run without gravity. Here gravity is on: node 0 is placed
``fixed`` (``ModulePlacement.fixed``; MuJoCo attaches its root body to the
world), one strut hangs below it and one sticks out sideways, so the hanging
strut pulls on its connection (normal load) and the side strut shears and
bends it. Both hold, then both drive on their wheels, with no overload, no
release, and no drift beyond the slide tolerance.

The lifts' worm gears cannot be back-driven. With the hanging strut alone,
gravity pulls its connected magnet array away from the node, toward the 3 mm
release, and the lift's friction loss must hold it; driven at full effort it
must still move at the rated 0.87 mm/s. The pack needs a timestep of 1 ms or
less and the session warns on a coarser one.
"""

# ruff: noqa: E402 -- optional MuJoCo must be skipped before backend imports

from __future__ import annotations

import importlib.util
import math
import sys
import warnings
from collections.abc import Iterator
from pathlib import Path
from types import ModuleType

import pytest

mujoco = pytest.importorskip("mujoco", reason="the MuJoCo backend extra is not installed")

from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.events import ConnectorOverloaded, DockCommitted, Event, UndockCommitted
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    JointInstanceId,
    ModuleInstanceId,
)
from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
from modsim_robotics.core.transforms import (
    Transform,
    angle_between,
    vec_dot,
    vec_norm,
    vec_scale,
    vec_sub,
)
from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.robot_packs.schema import ControlMode, SurfaceRealization
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics_backend_mujoco.adapter import MuJoCoBackendAdapter

pytestmark = pytest.mark.mujoco

ROOT = Path(__file__).resolve().parents[1]
STEP_S = 0.001
GRAVITY_M_S2 = 9.81
NODE = ModuleInstanceId("node_0")
HANGING = ModuleInstanceId("strut_0")
SIDE = ModuleInstanceId("strut_1")

SHELL_RADIUS_M = 0.06
WHEEL_RADIUS_M = 0.01
TRACK_M = 0.048
WHEEL_EFFORT_NM = 2.0944e-4
STRUT_MASS_KG = 0.43
APEX_TO_STRUT_CENTRE_M = 0.033491
"""Connector A (the shell-contact apex) to the strut's centre of mass."""
BREAK_LIMITS = {"normal_n": 79.0, "shear_n": 49.0, "bending_nm": 1.6, "torsion_nm": 1.3}

WELD_TIME_CONSTANT_S = 0.005
"""The welds' solver time constant: stiffer than MuJoCo's default 0.02 s.

A weld is soft, so a constant load leaves a static error that grows with the
square of its time constant. At the default 0.02 s a strut's own weight sags
its attachment by about 0.4 mm, more than the slide tolerance; at 5 ms (the
adapter's ``constraint_time_constant_s``, at least twice the 1 ms step) it is
16 times less.
"""

LIFT_EFFORT_N = 87.0
LIFT_RATED_M_S = 0.00087
MAGNET_ARRAY_MASS_KG = 0.055
LIFT_FRICTION_N = 20.0
RELEASE_HEIGHT_M = 0.003

SLIDE_TOLERANCE_M = 1e-4
"""How close a settled slide must be to its target: the Phase 3 tolerance (0.1 mm)."""
SPIN_TOLERANCE_RAD = 1e-3
"""A spin error that moves the strut's 24 mm contact points by under 0.1 mm."""


def _load_demos() -> ModuleType:
    name = "freesn_demos"
    spec = importlib.util.spec_from_file_location(name, ROOT / "examples/scenarios/freesn_demos.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class _Scene:
    """The gravity scene: one node fixed in the world and its docked struts."""

    def __init__(self, *, side: bool = True) -> None:
        demos = _load_demos()
        loaded = RobotPackLoader().load(ROOT / "examples/robot_packs/freesn")
        placements = [
            ModulePlacement(NODE, "freesn_node", Transform.identity(), fixed=True),
            ModulePlacement(HANGING, "freesn_strut", demos.strut_pose((0.0, 0.0, -1.0))),
        ]
        if side:
            placements.append(
                ModulePlacement(
                    SIDE, "freesn_strut", demos.strut_pose((1.0, 0.0, 0.0), connector="lower")
                )
            )
        scene = SceneSpec.of(placements).with_world(
            WorldSettings(gravity_m_s2=(0.0, 0.0, -GRAVITY_M_S2), timestep_s=STEP_S)
        )
        self.session = RuntimeSession.create(
            loaded, scene, "mujoco", constraint_time_constant_s=WELD_TIME_CONSTANT_S
        )
        adapter = self.session.adapter
        assert isinstance(adapter, MuJoCoBackendAdapter)
        self.adapter = adapter
        self.node_start = self.session.world.module(NODE).pose
        self.events: list[Event] = []
        self.peak: dict[str, float] = dict.fromkeys(BREAK_LIMITS, 0.0)
        committed = [e for e in self.step() if isinstance(e, DockCommitted)]
        assert len(committed) == len(placements) - 1
        assert {e.realization for e in committed} == {SurfaceRealization.DRIVEN_FIXED}
        by_strut = {ModuleInstanceId(str(e.connector_a).split("/")[0]): e for e in committed}
        self.hanging: ConnectionId = by_strut[HANGING].connection_id
        if side:
            self.side: ConnectionId = by_strut[SIDE].connection_id

    def step(self) -> tuple[Event, ...]:
        events = self.session.step(STEP_S)
        self.events.extend(events)
        for loads in self.loads().values():
            for key, value in loads.items():
                self.peak[key] = max(self.peak[key], value)
        return events

    def loads(self) -> dict[ConnectionId, dict[str, float]]:
        """Each connection's normal (tension), shear, bending and torsion load now.

        Resolved about connector A's docking axis, as the break check does;
        a weld committed this step has no wrench until the next one.
        """
        world = self.session.world
        wrenches = self.session.adapter.snapshot().constraint_wrenches
        result: dict[ConnectionId, dict[str, float]] = {}
        for connection in world.connections.values():
            if connection.constraint_handle not in wrenches:
                continue
            wrench = wrenches[connection.constraint_handle]
            axis = world.connector(connection.connector_a).world_docking_axis
            normal = vec_dot(wrench.force_n, axis)
            assert wrench.torque_nm is not None
            twist = vec_dot(wrench.torque_nm, axis)
            result[connection.id] = {
                "normal_n": max(normal, 0.0),
                "shear_n": vec_norm(vec_sub(wrench.force_n, vec_scale(axis, normal))),
                "bending_nm": vec_norm(vec_sub(wrench.torque_nm, vec_scale(axis, twist))),
                "torsion_nm": abs(twist),
            }
        return result

    def run(self, seconds: float) -> None:
        for _ in range(round(seconds / STEP_S)):
            self.step()

    def normal(self, connection: ConnectionId) -> tuple[float, float, float]:
        attachment = self.session.world.surface_attachment(connection)
        assert attachment is not None
        return attachment.normal_local

    def spin(self, connection: ConnectionId) -> float:
        attachment = self.session.world.surface_attachment(connection)
        assert attachment is not None
        return attachment.spin_rad

    def releases(self) -> list[Event]:
        return [e for e in self.events if isinstance(e, (ConnectorOverloaded, UndockCommitted))]


@pytest.fixture
def scene() -> Iterator[_Scene]:
    built = _Scene()
    yield built
    built.session.shutdown()


@pytest.fixture
def hanging() -> Iterator[_Scene]:
    """The node and the hanging strut only."""
    built = _Scene(side=False)
    yield built
    built.session.shutdown()


def _wheels(scene: _Scene, strut: ModuleInstanceId, end: str) -> tuple[JointInstanceId, ...]:
    spec = scene.session.world.connector_spec(f"{strut}/{end}")  # type: ignore[arg-type]
    assert spec.surface_drive is not None
    return (
        JointInstanceId(f"{strut}/{spec.surface_drive.left_joint}"),
        JointInstanceId(f"{strut}/{spec.surface_drive.right_joint}"),
    )


def test_two_struts_hold_under_gravity_and_then_slide_on_their_wheels(scene: _Scene) -> None:
    # Hold for 1 s: the welds take the struts' weight and the attachments stay put.
    hanging_start, side_start = scene.normal(scene.hanging), scene.normal(scene.side)
    hanging_spin, side_spin = scene.spin(scene.hanging), scene.spin(scene.side)
    scene.run(1.0)
    assert scene.releases() == []
    for connection, start in ((scene.hanging, hanging_start), (scene.side, side_start)):
        sag = angle_between(start, scene.normal(connection)) * SHELL_RADIUS_M
        assert sag < SLIDE_TOLERANCE_M, f"{connection} sagged {sag * 1e3:.4f} mm"
    # At rest each weld carries its strut's weight: the hanging one in tension,
    # the side one in shear, with the moment of the weight about connector A.
    weight = STRUT_MASS_KG * GRAVITY_M_S2
    loads = scene.loads()
    assert loads[scene.hanging]["normal_n"] == pytest.approx(weight, rel=0.01)
    assert loads[scene.hanging]["shear_n"] < 0.01 * weight
    assert loads[scene.side]["shear_n"] == pytest.approx(weight, rel=0.01)
    assert loads[scene.side]["normal_n"] < 0.01 * weight
    assert loads[scene.side]["bending_nm"] == pytest.approx(
        weight * APEX_TO_STRUT_CENTRE_M, rel=0.02
    )

    # Slide for 1 s at the rated 20 RPM, then let the welds settle.
    contact_diameter = math.sqrt(4 * SHELL_RADIUS_M**2 - TRACK_M**2)
    wheels = (*_wheels(scene, HANGING, "upper"), *_wheels(scene, SIDE, "lower"))
    for connection in (scene.hanging, scene.side):
        scene.session.drive_surface_slide_from_wheels(connection)
    # In reverse: forward, the two struts close on each other and stop at the
    # 1.012 rad separation clamp (amendment A2) after about 16 mm.
    scene.session.set_joint_commands(
        tuple(JointCommand(j, ControlMode.EFFORT, -WHEEL_EFFORT_NM) for j in wheels)
    )
    turn = {HANGING: 0.0, SIDE: 0.0}
    for _ in range(1000):
        scene.step()
        for strut, end in ((HANGING, "upper"), (SIDE, "lower")):
            left, right = (
                scene.session.world.joint_state(j).velocity for j in _wheels(scene, strut, end)
            )
            turn[strut] += WHEEL_RADIUS_M * (left + right) / contact_diameter * STEP_S
    scene.session.clear_joint_commands(wheels)
    scene.run(1.0)

    assert scene.releases() == []
    assert scene.session.surface_slide_report.clamps == ()
    assert len(scene.session.world.connections) == 2
    for connection, strut, start, spin in (
        (scene.hanging, HANGING, hanging_start, hanging_spin),
        (scene.side, SIDE, side_start, side_spin),
    ):
        assert turn[strut] < -0.3, "the wheels should have driven the strut about 0.38 rad back"
        travelled = angle_between(start, scene.normal(connection)) * SHELL_RADIUS_M
        assert travelled == pytest.approx(-SHELL_RADIUS_M * turn[strut], abs=SLIDE_TOLERANCE_M)
        drift = math.remainder(scene.spin(connection) - spin, math.tau)
        assert abs(drift) < SPIN_TOLERANCE_RAD
    for key, limit in BREAK_LIMITS.items():
        assert scene.peak[key] < limit / 4, f"{key} reached {scene.peak[key]:.4g}"
    node = scene.session.world.module(NODE).pose
    assert vec_norm(vec_sub(node.translation, scene.node_start.translation)) < 1e-6


HANGING_MAGNETS = ConnectorInstanceId(f"{HANGING}/upper")
HANGING_LIFT = JointInstanceId(f"{HANGING}/dof_lift_upper")


def _magnet_height(scene: _Scene) -> float:
    height = scene.session.world.magnet_height_m(HANGING_MAGNETS)
    assert height is not None
    return height


HOLD_S = 30.0
HOLD_DRIFT_M = 1e-4 * HOLD_S / 120.0
"""0.1 mm over 120 s, scaled to the hold: the creep is a steady rate (about 0.05 um/s)."""


def test_a_hanging_struts_magnets_hold_their_height(hanging: _Scene) -> None:
    """Gravity pulls the connected magnet array away from the node; the worm gear holds it.

    The 0.54 N load is far below the lift's 20 N friction loss. MuJoCo's
    friction loss is soft and creeps at a steady rate under any load, so this
    bounds that rate: under 0.1 mm per 120 s (25 um over the 30 s hold),
    against 3 mm to the release.
    """
    start = _magnet_height(hanging)
    for _ in range(round(HOLD_S / STEP_S)):
        hanging.session.step(STEP_S)
    drift = _magnet_height(hanging) - start
    assert abs(drift) < HOLD_DRIFT_M, f"the magnets drifted {drift * 1e3:.4f} mm"
    assert len(hanging.session.world.connections) == 1
    assert hanging.releases() == []


def test_a_hanging_struts_lift_still_drives_at_its_rated_speed(hanging: _Scene) -> None:
    """Full effort beats the friction loss and moves the magnets at 0.87 mm/s either way.

    The steady rate is (87 N - 20 N) / damping. The array's weight adds to or
    takes from the 67 N, so the two directions differ by 2 x 0.54 / 67, 1.6 %.
    """
    weight_share = MAGNET_ARRAY_MASS_KG * GRAVITY_M_S2 / (LIFT_EFFORT_N - LIFT_FRICTION_N)
    for effort, sign in ((-LIFT_EFFORT_N, 1.0), (LIFT_EFFORT_N, -1.0)):
        # -q is h: a negative effort lifts the magnets away from the node, with gravity.
        hanging.session.set_joint_commands(
            (JointCommand(HANGING_LIFT, ControlMode.EFFORT, effort),)
        )
        hanging.run(0.2)  # past the start-up transient
        before = _magnet_height(hanging)
        hanging.run(1.0)
        rate = (_magnet_height(hanging) - before) / 1.0
        hanging.session.clear_joint_commands((HANGING_LIFT,))
        expected = sign * LIFT_RATED_M_S * (1.0 + sign * weight_share)
        assert rate == pytest.approx(expected, rel=1e-3)
        assert abs(rate) == pytest.approx(LIFT_RATED_M_S, rel=0.01)
    assert _magnet_height(hanging) < RELEASE_HEIGHT_M
    assert hanging.releases() == []


def _session_at(timestep_s: float) -> RuntimeSession:
    loaded = RobotPackLoader().load(ROOT / "examples/robot_packs/freesn")
    scene = SceneSpec.of(
        [ModulePlacement(NODE, "freesn_node"), ModulePlacement(HANGING, "freesn_strut")]
    ).with_world(WorldSettings(timestep_s=timestep_s))
    return RuntimeSession.create(loaded, scene, "mujoco")


def test_the_session_warns_when_the_timestep_is_coarser_than_the_strut_allows() -> None:
    """The lift friction's 2 ms time constant needs a step of 1 ms or less.

    MuJoCo raises a time constant below twice the timestep to twice the
    timestep, so at 2 ms the friction would act at 4 ms and creep twice as
    fast. The strut declares max_timestep_s: 0.001, and the session warns.
    """
    with pytest.warns(RuntimeWarning, match=r"'freesn_strut'.*at most 0\.001 s.*0\.002 s"):
        _session_at(0.002).shutdown()
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        _session_at(0.001).shutdown()
        _session_at(0.0005).shutdown()
