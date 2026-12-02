"""MuJoCo-compilable assets for the synthetic sphere/strut pack.

``surface_fixtures.surface_pack`` reuses the generic cube asset for both module
types, so a MuJoCo strut there is a single body. Phase 3 needs more than that
(docs/reference/continuous-docking.md 7.4): a strut whose surface contact links are on
several bodies, and wheel joints whose measured rates drive a slide. This
module writes a minimal pair of URDFs into a temporary pack directory:

* ``sphere_node``: one body with a sphere collision geom of the shell radius,
  so the shell connector's surface is also the node's physical surface;
* ``wheeled_strut``: a slender ``base_link`` with the two point connectors at
  ``z = +/- HALF_LENGTH_M`` and two wheels on continuous joints about the
  strut's y axis, near the upper end, whose rims touch the shell of a seated
  strut (they reach past the connector plane by the shell's sag at the
  wheels' offset). Their radius and track match the fixture's
  ``surface_drive``.

The wheels follow the differential model's conventions
(``differential_slide_command``) in the attachment frame, whose z is the
outward normal (the strut's -z) and whose x is the strut's x, so its y is the
strut's -y. The left wheel therefore sits at strut ``y = -TRACK_M / 2``, on
the attachment's +y side, and both joints turn about the strut's -y, so a
positive rate rolls the rim against the shell in the direction that carries
the strut along +x.

It is deliberately not the FreeSN pack (Phase 4).
"""

from __future__ import annotations

import math
import shutil
from dataclasses import replace
from pathlib import Path
from typing import Any

from modsim_robotics.robot_packs import LoadedRobotPack
from modsim_robotics.robot_packs.schema import RobotPack
from surface_fixtures import HALF_LENGTH_M, surface_pack

NODE_ASSET = "sphere_node"
STRUT_ASSET = "wheeled_strut"
WHEEL_RADIUS_M = 0.01
TRACK_M = 0.056
WHEEL_WIDTH_M = 0.006
WHEEL_AXIS = (0.0, -1.0, 0.0)
"""Both wheel joints' axis in the strut frame; see the module docstring."""
WHEEL_LINKS = ("wheel_left_link", "wheel_right_link")
STRUT_CONTACT_LINKS = ("base_link", *WHEEL_LINKS)
"""Every strut body, so a ``driven_fixed`` request names three body pairs."""

_STRUT_HALF_WIDTH_M = 0.01


def _box_inertia(mass: float, x: float, y: float, z: float) -> str:
    ixx = mass * (y * y + z * z) / 12.0
    iyy = mass * (x * x + z * z) / 12.0
    izz = mass * (x * x + y * y) / 12.0
    return f'<inertia ixx="{ixx:.9g}" ixy="0" ixz="0" iyy="{iyy:.9g}" iyz="0" izz="{izz:.9g}"/>'


def node_urdf(radius_m: float, mass_kg: float = 0.31) -> str:
    inertia = 0.4 * mass_kg * radius_m * radius_m
    return f"""<?xml version="1.0"?>
<robot name="{NODE_ASSET}">
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="{mass_kg}"/>
      <inertia ixx="{inertia:.9g}" ixy="0" ixz="0" iyy="{inertia:.9g}" iyz="0" izz="{inertia:.9g}"/>
    </inertial>
    <visual><geometry><sphere radius="{radius_m}"/></geometry></visual>
    <collision><geometry><sphere radius="{radius_m}"/></geometry></collision>
  </link>
</robot>
"""


def strut_urdf(
    surface_radius_m: float,
    *,
    wheel_preload_m: float = 0.0,
    body_mass_kg: float = 0.4,
    wheel_mass_kg: float = 0.015,
) -> str:
    """Return the strut URDF for a shell of ``surface_radius_m``.

    ``wheel_preload_m`` moves both wheels that far further out, so a seated
    strut's rims press into the shell as a magnet would press them; with the
    default 0 they just touch it.
    """
    width = 2 * _STRUT_HALF_WIDTH_M
    length = 2 * HALF_LENGTH_M
    wheel_inertia_axle = 0.5 * wheel_mass_kg * WHEEL_RADIUS_M**2
    wheel_inertia_rim = wheel_mass_kg * (3 * WHEEL_RADIUS_M**2 + WHEEL_WIDTH_M**2) / 12.0
    # A seated strut's connector plane is tangent to the shell at its centre;
    # at the wheels' lateral offset the shell lies further in by the sag, so
    # each rim reaches past the plane by that much and touches the shell. The
    # sag is taken at the rim's inner edge, the part nearest the centre, so no
    # part of the rim penetrates the shell.
    inner_edge = TRACK_M / 2 - WHEEL_WIDTH_M / 2
    sag = surface_radius_m - math.sqrt(surface_radius_m**2 - inner_edge**2)
    wheel_z = HALF_LENGTH_M + sag + wheel_preload_m - WHEEL_RADIUS_M
    axis = " ".join(f"{value:g}" for value in WHEEL_AXIS)
    wheels: list[str] = []
    for name, sign in (("wheel_left", -1.0), ("wheel_right", 1.0)):
        wheels.append(
            f"""  <link name="{name}_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="{wheel_mass_kg}"/>
      <inertia ixx="{wheel_inertia_rim:.9g}" ixy="0" ixz="0" iyy="{wheel_inertia_axle:.9g}"
               iyz="0" izz="{wheel_inertia_rim:.9g}"/>
    </inertial>
    <collision>
      <origin xyz="0 0 0" rpy="{math.pi / 2} 0 0"/>
      <geometry><cylinder radius="{WHEEL_RADIUS_M}" length="{WHEEL_WIDTH_M}"/></geometry>
    </collision>
  </link>
  <joint name="{name}" type="continuous">
    <parent link="base_link"/>
    <child link="{name}_link"/>
    <origin xyz="0 {sign * TRACK_M / 2} {wheel_z}" rpy="0 0 0"/>
    <axis xyz="{axis}"/>
  </joint>"""
        )
    return f"""<?xml version="1.0"?>
<robot name="{STRUT_ASSET}">
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="{body_mass_kg}"/>
      {_box_inertia(body_mass_kg, width, width, length)}
    </inertial>
    <collision><geometry><box size="{width} {width} {length}"/></geometry></collision>
  </link>
{chr(10).join(wheels)}
</robot>
"""


def wheeled_surface_pack(
    base: LoadedRobotPack,
    directory: Path,
    *,
    radius_m: float = 0.12,
    wheel_preload_m: float = 0.0,
    **options: Any,
) -> LoadedRobotPack:
    """Return the sphere/strut pack with the wheeled MuJoCo assets, rooted at ``directory``.

    ``wheel_preload_m`` presses the wheels into the shell (see ``strut_urdf``).
    ``options`` go to ``surface_pack``. By default the strut has its two
    wheels (effort-controlled, no lift joint) and lists every body in
    ``surface_contact_links``; the realisation list is the fixture's default.
    """
    asset_dir = directory / "assets" / "urdf"
    asset_dir.mkdir(parents=True, exist_ok=True)
    urdf_catalog = dict(base.pack.manifest.assets.urdf)
    for asset_id, relative in urdf_catalog.items():
        target = directory / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(base.root / relative, target)
        urdf_catalog[asset_id] = relative
    (asset_dir / f"{NODE_ASSET}.urdf").write_text(node_urdf(radius_m))
    (asset_dir / f"{STRUT_ASSET}.urdf").write_text(
        strut_urdf(radius_m, wheel_preload_m=wheel_preload_m)
    )
    urdf_catalog[NODE_ASSET] = f"assets/urdf/{NODE_ASSET}.urdf"
    urdf_catalog[STRUT_ASSET] = f"assets/urdf/{STRUT_ASSET}.urdf"

    settings: dict[str, Any] = {
        "lift": False,
        "contact_links": STRUT_CONTACT_LINKS,
        "wheel_effort_nm": 0.2,
        "wheel_axis": WHEEL_AXIS,
    } | options
    pack = surface_pack(
        base.pack,
        radius_m=radius_m,
        node_asset=NODE_ASSET,
        strut_asset=STRUT_ASSET,
        **settings,
    )
    data = pack.model_dump(mode="python")
    data["manifest"]["assets"]["urdf"] = urdf_catalog
    return replace(
        base,
        root=directory,
        manifest_path=directory / "robot_pack.yaml",
        pack=RobotPack.model_validate(data),
    )
