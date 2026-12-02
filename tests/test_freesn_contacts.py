"""Which FreeSN geoms collide on MuJoCo: the casters stay off node shells.

A caster sits fore or aft of the wheels, so on any sweep one leads and would
block a free end swinging onto a second node. The casters' collision bits
keep them off node shells while they still touch the floor and other struts;
everything else collides as before (docs/reference/robot-models/freesn.md).
"""

# ruff: noqa: E402 -- optional MuJoCo must be skipped before backend imports

from __future__ import annotations

from pathlib import Path

import pytest

mujoco = pytest.importorskip("mujoco", reason="the MuJoCo backend extra is not installed")

from modsim_robotics.core.ids import ModuleInstanceId
from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
from modsim_robotics.core.transforms import Transform, vec_add
from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics_backend_mujoco.scene import GROUND_GEOM

pytestmark = pytest.mark.mujoco

ROOT = Path(__file__).resolve().parents[1]
PACK = ROOT / "examples/robot_packs/freesn"
NODE = ModuleInstanceId("node_0")
STRUT = ModuleInstanceId("strut_0")
OTHER = ModuleInstanceId("strut_1")
CASTER_LOWER_FRONT = (0.026, 0.0, -0.03501)
"""In the strut frame; the casters are 4 mm spheres."""
CASTER_RADIUS_M = 0.004
SHELL_RADIUS_M = 0.06
OVERLAP_M = 0.001


def _session(placements: list[ModulePlacement], *, ground: bool) -> RuntimeSession:
    scene = SceneSpec.of(placements).with_world(
        WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), ground=ground, timestep_s=0.001)
    )
    return RuntimeSession.create(RobotPackLoader().load(PACK), scene, "mujoco")


def _contacts(session: RuntimeSession) -> set[frozenset[str]]:
    """The geom-name pairs MuJoCo finds in contact in the current state."""
    model, data = session.adapter.model, session.adapter.data  # type: ignore[attr-defined]
    mujoco.mj_forward(model, data)
    return {
        frozenset((model.geom(c.geom1).name, model.geom(c.geom2).name))
        for c in data.contact[: data.ncon]
    }


def _collides(session: RuntimeSession, first: str, second: str) -> bool:
    """MuJoCo's filter: either geom's contype shares a bit with the other's conaffinity."""
    model = session.adapter.model  # type: ignore[attr-defined]
    a, b = model.geom(first).id, model.geom(second).id
    return bool(
        (model.geom_contype[a] & model.geom_conaffinity[b])
        or (model.geom_contype[b] & model.geom_conaffinity[a])
    )


def test_the_collision_bits_keep_only_caster_and_shell_apart() -> None:
    session = _session(
        [
            ModulePlacement(NODE, "freesn_node", Transform.from_translation((0.0, 0.0, 1.0))),
            ModulePlacement(STRUT, "freesn_strut", Transform.from_translation((1.0, 0.0, 1.0))),
            ModulePlacement(OTHER, "freesn_strut", Transform.from_translation((2.0, 0.0, 1.0))),
        ],
        ground=True,
    )
    try:
        shell = f"{NODE}/node_shell_collision"
        caster = f"{STRUT}/caster_lower_front"
        assert not _collides(session, caster, shell)
        for other in (
            GROUND_GEOM,
            f"{OTHER}/strut_body_core",
            f"{OTHER}/wheel_lower_left_collision",
            f"{OTHER}/caster_upper_back",
        ):
            assert _collides(session, caster, other), other
        for other in (
            GROUND_GEOM,
            f"{STRUT}/strut_body_core",
            f"{STRUT}/wheel_upper_left_collision",
        ):
            assert _collides(session, shell, other), other
    finally:
        session.shutdown()


def test_a_caster_still_rests_on_a_floor() -> None:
    """A strut standing on its lower end, its lowest caster 1 mm into the floor plane."""
    lowest = -CASTER_LOWER_FRONT[2] + CASTER_RADIUS_M
    session = _session(
        [
            ModulePlacement(
                STRUT, "freesn_strut", Transform.from_translation((0.0, 0.0, lowest - OVERLAP_M))
            ),
        ],
        ground=True,
    )
    try:
        contacts = _contacts(session)
        assert frozenset((f"{STRUT}/caster_lower_front", GROUND_GEOM)) in contacts
        assert frozenset((f"{STRUT}/caster_lower_back", GROUND_GEOM)) in contacts
    finally:
        session.shutdown()


def test_a_caster_overlapping_a_node_shell_makes_no_contact() -> None:
    """Only the front lower caster overlaps the shell, by 1 mm; nothing touches."""
    outward = (0.6, 0.0, -0.8)
    reach = SHELL_RADIUS_M + CASTER_RADIUS_M - OVERLAP_M
    centre = vec_add(CASTER_LOWER_FRONT, tuple(reach * v for v in outward))  # type: ignore[arg-type]
    session = _session(
        [
            ModulePlacement(STRUT, "freesn_strut", Transform.identity()),
            ModulePlacement(NODE, "freesn_node", Transform.from_translation(centre)),
        ],
        ground=False,
    )
    try:
        touching = {
            pair for pair in _contacts(session) if any(name.startswith(f"{NODE}/") for name in pair)
        }
        assert touching == set()
    finally:
        session.shutdown()
