"""MuJoCo-compilable assets for the synthetic sphere/strut pack.

``surface_fixtures.surface_pack`` reuses the generic cube asset for both module
types, so a MuJoCo strut there is a single body. Phase 3 needs more than that
(docs/continuous_docking.md 14.5): a strut whose surface contact links are on
several bodies, and wheel joints whose measured rates drive a slide. This
module writes a minimal pair of URDFs into a temporary pack directory:

* ``sphere_node``: one body with a sphere collision geom of the shell radius,
  so the shell connector's surface is also the node's physical surface;
* ``wheeled_strut``: a slender ``base_link`` with the two point connectors at
  ``z = +/- HALF_LENGTH_M`` and two wheels on continuous joints about the
  strut's y axis, near the upper end, whose rims reach the upper connector's
  plane. Their radius and track match the fixture's ``surface_drive``.

It is deliberately not the FreeSN pack (Phase 4).
"""

from __future__ import annotations

import math
import shutil
from dataclasses import replace
from pathlib import Path
from typing import Any

from modsim.robot_packs import LoadedRobotPack
from modsim.robot_packs.schema import RobotPack
from surface_fixtures import HALF_LENGTH_M, surface_pack

NODE_ASSET = "sphere_node"
STRUT_ASSET = "wheeled_strut"
WHEEL_RADIUS_M = 0.01
TRACK_M = 0.056
WHEEL_WIDTH_M = 0.006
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


def strut_urdf(body_mass_kg: float = 0.4, wheel_mass_kg: float = 0.015) -> str:
    width = 2 * _STRUT_HALF_WIDTH_M
    length = 2 * HALF_LENGTH_M
    wheel_inertia_axle = 0.5 * wheel_mass_kg * WHEEL_RADIUS_M**2
    wheel_inertia_rim = wheel_mass_kg * (3 * WHEEL_RADIUS_M**2 + WHEEL_WIDTH_M**2) / 12.0
    # The wheel centre sits one radius inside the upper connector's plane, so
    # the rim reaches that plane, where a seated strut meets the shell.
    wheel_z = HALF_LENGTH_M - WHEEL_RADIUS_M
    wheels: list[str] = []
    for name, sign in (("wheel_left", 1.0), ("wheel_right", -1.0)):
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
    <axis xyz="0 1 0"/>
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
    **options: Any,
) -> LoadedRobotPack:
    """Return the sphere/strut pack with the wheeled MuJoCo assets, rooted at ``directory``.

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
    (asset_dir / f"{STRUT_ASSET}.urdf").write_text(strut_urdf())
    urdf_catalog[NODE_ASSET] = f"assets/urdf/{NODE_ASSET}.urdf"
    urdf_catalog[STRUT_ASSET] = f"assets/urdf/{STRUT_ASSET}.urdf"

    settings: dict[str, Any] = {
        "lift": False,
        "contact_links": STRUT_CONTACT_LINKS,
        "wheel_effort_nm": 0.2,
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
