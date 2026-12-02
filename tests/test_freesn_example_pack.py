"""The FreeSN Robot Pack (continuous docking Phase 4; docs/reference/robot-models/freesn.md).

Every figure here is either a published FreeSN figure (ICRA 2022, T-RO 2023;
docs/reference/continuous-docking.md 14.1) or derived from the imported URDF, and the
derivations are repeated independently of the pack so a change to either side
shows up. Nothing here needs MuJoCo: the MJCF is read as XML, and the docking
checks run on the mock.
"""

from __future__ import annotations

import math
from pathlib import Path
from xml.etree import ElementTree

import pytest

from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.events import DockCommitted
from modsim_robotics.core.ids import ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import ModulePlacement, SceneSpec
from modsim_robotics.core.transforms import (
    Transform,
    Vec3,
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
from modsim_robotics.importers import URDFImporter
from modsim_robotics.model_views import ModelViewContext, ModelViewFactory, SphericalAttachmentView
from modsim_robotics.model_views.spherical import icosphere
from modsim_robotics.robot_packs import RobotPackLoader, RobotPackValidator, ValidationProfile
from modsim_robotics.robot_packs.schema import (
    ConnectorSpec,
    ConnectorTypeSpec,
    ModuleType,
    RobotPack,
    SurfaceRealization,
)
from modsim_robotics.runtime.session import RuntimeSession

PACK_ROOT = Path(__file__).resolve().parents[1] / "examples" / "robot_packs" / "freesn"

# Published figures (docs/reference/continuous-docking.md 14.1, Table I of both papers).
SHELL_RADIUS_M = 0.060
WHEEL_RADIUS_M = 0.010
CASTER_RADIUS_M = 0.004
CAPACITY = 12
MIN_SEPARATION_RAD = 1.012
BREAK_LIMITS = {
    "max_normal_force_n": 79.0,
    "max_shear_force_n": 49.0,
    "max_bending_moment_nm": 1.6,
    "max_torsion_moment_nm": 1.3,
}
RELEASE_HEIGHT_M = 0.003
WHEEL_RATED_RAD_S = 2 * math.pi * 20 / 60
LIFT_RATED_M_S = 0.00087
MAGNET_HEIGHT_RANGE_M = (-0.015, 0.010)
MAGNET_ARRAY_MASS_KG = 0.055
GRAVITY_M_S2 = 9.81
NODE_MASS_KG = 0.31
STRUT_MASS_KG = 0.43


@pytest.fixture(scope="module")
def pack() -> RobotPack:
    return RobotPackLoader().load(PACK_ROOT).pack


def _strut(pack: RobotPack) -> ModuleType:
    return pack.hardware_catalog.module_types["freesn_strut"]


def _connector(pack: RobotPack, connector_id: str) -> ConnectorSpec:
    return next(c for c in _strut(pack).connectors if c.id == connector_id)


def _type(pack: RobotPack, type_id: str) -> ConnectorTypeSpec:
    return pack.hardware_catalog.connector_types[type_id]


def test_the_pack_is_valid_for_simulation_with_no_issues() -> None:
    loaded = RobotPackLoader().load(PACK_ROOT)
    for profile in ValidationProfile:
        report = RobotPackValidator().validate(loaded, profile=profile)
        assert report.issues == (), [issue.code for issue in report.issues]


def test_the_connector_types_carry_the_published_figures(pack: RobotPack) -> None:
    shell, magnet = _type(pack, "freesn_shell"), _type(pack, "freesn_magnet")
    assert shell.is_surface and not magnet.is_surface
    assert shell.surface is not None
    assert shell.surface.radius_m == SHELL_RADIUS_M
    assert shell.surface.center_m == (0.0, 0.0, 0.0)
    assert shell.surface.capacity == CAPACITY
    assert shell.surface.min_separation_rad == MIN_SEPARATION_RAD
    assert shell.surface.min_separation_rad < math.pi / 3, "an equilateral triangle must fit"

    assert magnet.physical_connection is not None
    assert magnet.physical_connection.surface_realizations == (
        SurfaceRealization.DRIVEN_FIXED,
        SurfaceRealization.STATIC_FIXED,
    ), "no ball: a free ball would let a strut swing about the node under gravity"
    policy = magnet.effective_docking_policy
    assert policy.break_limits is not None
    assert policy.break_limits.model_dump(exclude_none=True) == BREAK_LIMITS
    assert policy.magnet_release_height_m == RELEASE_HEIGHT_M
    assert policy.auto_latch


def test_the_module_masses_are_the_t_ro_figures(pack: RobotPack) -> None:
    modules = pack.hardware_catalog.module_types
    assert modules["freesn_node"].mass_kg == pytest.approx(NODE_MASS_KG)
    assert modules["freesn_strut"].mass_kg == pytest.approx(STRUT_MASS_KG, abs=1e-5)


def test_the_root_links_are_the_bodies_not_the_onshape_root(pack: RobotPack) -> None:
    """Onshape adds an empty ``root`` link; the surface connector must be on the root link."""
    modules = pack.hardware_catalog.module_types
    assert modules["freesn_node"].root_link == "node_shell"
    assert modules["freesn_strut"].root_link == "strut_body"
    assert all(joint.type.value != "fixed" for joint in _strut(pack).joints)
    for module_id in modules:
        links = pack.backend_mappings["urdf"].module_types[module_id].link_map
        assert "root" not in links


# ----------------------------------------------------------------------
# geometry derived from the imported URDF
# ----------------------------------------------------------------------


def _urdf_joints() -> dict[str, tuple[Vec3, Vec3]]:
    """Return each strut joint's (origin, axis) from the imported URDF, in the strut frame."""
    asset = URDFImporter().load(PACK_ROOT / "assets" / "urdf" / "freesn_strut.urdf")
    return {
        joint.name: (joint.origin_xyz_m, joint.axis or (0.0, 0.0, 0.0))
        for joint in asset.joints
        if joint.parent_link == "strut_body"
    }


def _node_centre(connector: ConnectorSpec) -> Vec3:
    """The centre of the node a seated connector faces, in the strut frame."""
    assert connector.local_pose is not None and connector.docking_axis is not None
    apex = Transform.from_pose_spec(connector.local_pose).translation
    return vec_add(apex, vec_scale(connector.docking_axis, SHELL_RADIUS_M))


def _attachment_axes(connector: ConnectorSpec) -> tuple[Vec3, Vec3, Vec3]:
    """The attachment frame's (x, y, z) in the strut frame for a seated connector."""
    assert connector.local_pose is not None and connector.docking_axis is not None
    z_axis = vec_scale(connector.docking_axis, -1.0)  # the outward normal at the apex
    x_axis = Transform.from_pose_spec(connector.local_pose).apply_direction((1.0, 0.0, 0.0))
    return x_axis, vec_cross(z_axis, x_axis), z_axis


def _contact(centre: Vec3, wheel_centre: Vec3) -> Vec3:
    return vec_add(centre, vec_scale(vec_normalize(vec_sub(wheel_centre, centre)), SHELL_RADIUS_M))


@pytest.mark.parametrize("connector_id", ["upper", "lower"])
def test_the_connector_sits_at_the_apex_where_wheels_and_casters_touch_the_shell(
    pack: RobotPack, connector_id: str
) -> None:
    """Every wheel rim and caster of a seated end touches the 60 mm shell (to 1 um)."""
    connector = _connector(pack, connector_id)
    assert connector.parent_link == "strut_body"
    centre = _node_centre(connector)
    joints = _urdf_joints()
    for side in ("left", "right"):
        origin, _ = joints[f"dof_wheel_{connector_id}_{side}"]
        assert vec_norm(vec_sub(origin, centre)) == pytest.approx(
            SHELL_RADIUS_M + WHEEL_RADIUS_M, abs=1e-6
        )
    casters = _mjcf_spheres("freesn_strut.xml", prefix=f"caster_{connector_id}_")
    assert len(casters) == 2
    for position, radius in casters:
        assert radius == CASTER_RADIUS_M
        assert vec_norm(vec_sub(position, centre)) == pytest.approx(
            SHELL_RADIUS_M + CASTER_RADIUS_M, abs=1e-6
        )
    # D, the strut centre to node centre, from the CAD notes (about 93.5 mm).
    assert vec_norm(centre) == pytest.approx(0.0935, abs=1e-4)


@pytest.mark.parametrize("connector_id", ["upper", "lower"])
def test_the_track_is_the_wheels_contact_chord_not_their_axle_spacing(
    pack: RobotPack, connector_id: str
) -> None:
    connector = _connector(pack, connector_id)
    assert connector.surface_drive is not None
    centre = _node_centre(connector)
    joints = _urdf_joints()
    left = joints[connector.surface_drive.left_joint][0]
    right = joints[connector.surface_drive.right_joint][0]
    contact_chord = vec_norm(vec_sub(_contact(centre, left), _contact(centre, right)))
    axle_spacing = vec_norm(vec_sub(left, right))
    # The apex is authored to 1 um, so the derived chord agrees to well under that.
    assert connector.surface_drive.track_m == pytest.approx(contact_chord, abs=1e-6)
    assert connector.surface_drive.track_m == 0.048
    assert axle_spacing == pytest.approx(0.056, abs=1e-9)
    assert connector.surface_drive.wheel_radius_m == WHEEL_RADIUS_M


@pytest.mark.parametrize("connector_id", ["upper", "lower"])
def test_the_left_wheel_is_on_the_attachment_y_and_a_positive_rate_drives_x(
    pack: RobotPack, connector_id: str
) -> None:
    """The differential model's conventions hold for the pack URDF's wheel axes.

    A rim turning at a unit rate about its joint axis moves at ``a x r`` at the
    contact, relative to the strut; rolling without slip carries the strut the
    other way, which must be the attachment frame's +x, and that is the
    strut's +x (T-RO Fig. 7: forward is the vehicle frame's x, which is the
    strut's x at both ends). The wheel names follow T-RO's sides in that
    frame: ``*_left`` is on the attachment's +y, which is the strut's -y at
    the upper end and +y at the lower end (the Onshape export had them
    mirrored).
    """
    connector = _connector(pack, connector_id)
    assert connector.surface_drive is not None
    assert connector.surface_drive.left_joint == f"dof_wheel_{connector_id}_left"
    assert connector.surface_drive.right_joint == f"dof_wheel_{connector_id}_right"
    centre = _node_centre(connector)
    x_axis, y_axis, _ = _attachment_axes(connector)
    assert x_axis == pytest.approx((1.0, 0.0, 0.0))
    joints = _urdf_joints()
    for joint_id, side in (
        (connector.surface_drive.left_joint, 1.0),
        (connector.surface_drive.right_joint, -1.0),
    ):
        origin, axis = joints[joint_id]
        contact = _contact(centre, origin)
        strut_motion = vec_scale(vec_cross(axis, vec_sub(contact, origin)), -1.0)
        assert vec_dot(strut_motion, x_axis) == pytest.approx(WHEEL_RADIUS_M, rel=1e-4)
        assert side * vec_dot(vec_sub(contact, centre), y_axis) == pytest.approx(0.024, abs=1e-6)


@pytest.mark.parametrize("connector_id", ["upper", "lower"])
def test_the_lift_protrudes_toward_the_node_so_the_magnet_height_is_minus_q(
    pack: RobotPack, connector_id: str
) -> None:
    """Positive lift protrudes the magnets (CAD notes), so h = 0 - q spans [-15, 10] mm.

    The Onshape export had both lift axes pointing inward, against its own
    limits; the pack's URDF, the module type and the MJCF all use the outward
    axis (docs/reference/robot-models/freesn.md).
    """
    connector = _connector(pack, connector_id)
    assert connector.magnet_height_joint == f"dof_lift_{connector_id}"
    assert connector.magnet_height_offset_m == 0.0
    joint = next(j for j in _strut(pack).joints if j.id == connector.magnet_height_joint)
    assert joint.axis is not None and connector.docking_axis is not None
    assert vec_dot(joint.axis, connector.docking_axis) == pytest.approx(1.0)
    assert joint.limits is not None
    lower, upper = joint.limits.lower_position_m, joint.limits.upper_position_m
    assert lower is not None and upper is not None
    assert (lower, upper) == (-0.01, 0.015)
    assert (-upper, -lower) == MAGNET_HEIGHT_RANGE_M
    _, urdf_axis = _urdf_joints()[joint.source_joint_name]
    assert vec_dot(urdf_axis, connector.docking_axis) == pytest.approx(1.0)
    assert _mjcf_joint_axis(joint.source_joint_name) == pytest.approx(joint.axis)


@pytest.mark.parametrize("connector_id", ["upper", "lower"])
def test_surface_contact_links_are_the_body_and_that_ends_wheels(
    pack: RobotPack, connector_id: str
) -> None:
    connector = _connector(pack, connector_id)
    assert connector.surface_contact_links == (
        "strut_body",
        f"wheel_{connector_id}_left",
        f"wheel_{connector_id}_right",
    )


# ----------------------------------------------------------------------
# the MuJoCo asset, read as XML
# ----------------------------------------------------------------------


def _mjcf(name: str) -> ElementTree.Element:
    return ElementTree.parse(PACK_ROOT / "assets" / "mujoco" / name).getroot()


def _floats(text: str | None) -> tuple[float, ...]:
    assert text is not None
    return tuple(float(value) for value in text.split())


def _mjcf_spheres(name: str, *, prefix: str) -> list[tuple[Vec3, float]]:
    result: list[tuple[Vec3, float]] = []
    for geom in _mjcf(name).iter("geom"):
        if geom.get("type") == "sphere" and geom.get("name", "").startswith(prefix):
            x, y, z = _floats(geom.get("pos", "0 0 0"))
            result.append(((x, y, z), _floats(geom.get("size"))[0]))
    return result


def _mjcf_joint_axis(joint_name: str) -> tuple[float, ...]:
    joint = next(j for j in _mjcf("freesn_strut.xml").iter("joint") if j.get("name") == joint_name)
    return _floats(joint.get("axis"))


def _mjcf_joint_default(joint_class: str, attribute: str, missing: str = "nan") -> float:
    default = next(
        d for d in _mjcf("freesn_strut.xml").iter("default") if d.get("class") == joint_class
    )
    joint = default.find("joint")
    assert joint is not None
    return float(joint.get(attribute, missing))


def test_the_mjcf_uses_primitive_collision_geoms() -> None:
    shell = [g for g in _mjcf("freesn_node.xml").iter("geom") if g.get("class") == "collision"]
    assert [(g.get("type"), _floats(g.get("size"))) for g in shell] == [
        ("sphere", (SHELL_RADIUS_M,))
    ]
    strut = [g for g in _mjcf("freesn_strut.xml").iter("geom") if g.get("class") == "collision"]
    kinds = sorted((g.get("type"), g.get("name", "").split("_")[0]) for g in strut)
    assert kinds == sorted(
        [("cylinder", "strut")] + [("sphere", "caster")] * 4 + [("cylinder", "wheel")] * 4
    )
    for geom in strut:
        if geom.get("name", "").startswith("wheel"):
            assert _floats(geom.get("size")) == (WHEEL_RADIUS_M, 0.003)


def test_the_wheel_joints_are_continuous_about_the_urdf_axes(pack: RobotPack) -> None:
    urdf = _urdf_joints()
    wheels = [j for j in _strut(pack).joints if j.id.startswith("dof_wheel_")]
    assert len(wheels) == 4
    for joint in wheels:
        assert joint.type.value == "continuous"
        assert joint.axis == pytest.approx(urdf[joint.source_joint_name][1])
        assert _mjcf_joint_axis(joint.source_joint_name) == pytest.approx(joint.axis, abs=1e-6)
    for element in _mjcf("freesn_strut.xml").iter("joint"):
        if (element.get("name") or "").startswith("dof_wheel_"):
            assert element.get("class") == "wheel"
    default = next(
        d for d in _mjcf("freesn_strut.xml").iter("default") if d.get("class") == "wheel"
    )
    joint = default.find("joint")
    assert joint is not None and joint.get("limited") == "false"


def test_full_effort_over_damping_is_the_rated_speed(pack: RobotPack) -> None:
    """Each worm-gear drive's steady rate at full effort is its Table I no-load speed.

    The steady rate is the effort left after friction loss, over damping.
    """
    for joint in _strut(pack).joints:
        assert joint.limits is not None
        if joint.id.startswith("dof_wheel_"):
            assert joint.limits.max_effort_nm is not None
            assert _mjcf_joint_default("wheel", "frictionloss", "0") == 0.0
            steady = joint.limits.max_effort_nm / _mjcf_joint_default("wheel", "damping")
            assert steady == pytest.approx(WHEEL_RATED_RAD_S, rel=1e-4)
            assert joint.limits.max_velocity_rad_per_s == pytest.approx(steady, rel=1e-4)
        else:
            assert joint.limits.max_effort_n is not None
            net = joint.limits.max_effort_n - _mjcf_joint_default("lift", "frictionloss")
            steady = net / _mjcf_joint_default("lift", "damping")
            assert steady == pytest.approx(LIFT_RATED_M_S, rel=1e-6)
            assert joint.limits.max_velocity_m_per_s == pytest.approx(steady, rel=1e-6)


def test_the_lift_friction_holds_any_gravity_load_and_yields_to_the_drive(
    pack: RobotPack,
) -> None:
    """The worm gear cannot be back-driven: friction loss sits between the two loads.

    Gravity on a 55 g magnet array is 0.54 N; the drive pushes 87 N. The
    friction loss is far above the first and well below the second.
    """
    friction = _mjcf_joint_default("lift", "frictionloss")
    gravity_load = MAGNET_ARRAY_MASS_KG * GRAVITY_M_S2
    for joint in _strut(pack).joints:
        if joint.id.startswith("dof_lift_"):
            assert joint.limits is not None and joint.limits.max_effort_n is not None
            assert 10 * gravity_load < friction < joint.limits.max_effort_n / 2


# ----------------------------------------------------------------------
# docking on the mock: capacity, separation and the grid
# ----------------------------------------------------------------------

NODE = ModuleInstanceId("node_0")
SHELL = ConnectorInstanceId("node_0/shell")
STRUT_CENTRE_TO_NODE_M = 0.0934908597


def _strut_pose(normal: Vec3) -> Transform:
    """Seat a strut's upper connector on node 0 at outward ``normal``."""
    n = vec_normalize(normal)
    inward = vec_scale(n, -1.0)
    rotation = quat_multiply(
        quat_from_axis_angle(inward, 0.0), minimal_rotation((0.0, 0.0, 1.0), inward)
    )
    return Transform(translation=vec_scale(n, STRUT_CENTRE_TO_NODE_M), rotation=rotation)


def _without_moment_limits(pack: RobotPack) -> RobotPack:
    """The mock measures no moments, so it refuses moment break limits; drop them for it."""
    data = pack.model_dump(mode="python")
    limits = data["hardware_catalog"]["connector_types"]["freesn_magnet"]["docking_policy"][
        "break_limits"
    ]
    limits["max_bending_moment_nm"] = limits["max_torsion_moment_nm"] = None
    return RobotPack.model_validate(data)


def _session(pack: RobotPack, normals: list[Vec3]) -> RuntimeSession:
    pack = _without_moment_limits(pack)
    placements = [ModulePlacement(NODE, "freesn_node", Transform.identity())]
    placements += [
        ModulePlacement(ModuleInstanceId(f"strut_{i}"), "freesn_strut", _strut_pose(n))
        for i, n in enumerate(normals)
    ]
    return RuntimeSession.create(pack, SceneSpec.of(placements), MockBackendAdapter())


def test_twelve_struts_fit_on_one_node_and_a_thirteenth_is_refused(pack: RobotPack) -> None:
    """At the icosahedron's vertices, 63.4 degrees apart, the twelve clear 1.012 rad."""
    vertices, _ = icosphere(0)
    session = _session(pack, [*vertices, vec_normalize((1.0, 1.0, 1.0))])
    events = session.step(0.01)
    committed = [e for e in events if isinstance(e, DockCommitted)]
    assert len(committed) == CAPACITY
    assert {e.realization for e in committed} == {SurfaceRealization.DRIVEN_FIXED}
    # A full surface leaves the broad phase; a requested pair is still evaluated.
    session.request_dock(ConnectorInstanceId("strut_12/upper"), SHELL)
    (late,) = (p for p in session.proposals() if p.connector_a == "strut_12/upper")
    assert late.acceptance.satisfied
    assert late.guard.code == "surface_full"


@pytest.mark.parametrize(("degrees", "docks"), [(57.0, False), (59.0, True)])
def test_a_second_strut_docks_only_beyond_the_minimum_separation(
    pack: RobotPack, degrees: float, docks: bool
) -> None:
    angle = math.radians(degrees)
    session = _session(pack, [(0.0, 0.0, -1.0), (math.sin(angle), 0.0, -math.cos(angle))])
    committed = [e for e in session.step(0.01) if isinstance(e, DockCommitted)]
    assert len(committed) == (2 if docks else 1)
    if not docks:
        (late,) = (p for p in session.proposals() if p.connector_a == "strut_1/upper")
        assert late.guard.code == "surface_separation"


def test_the_grid_view_keeps_modsims_numbering_with_the_t_ro_structure(pack: RobotPack) -> None:
    """42 vertices (12 icosahedron vertices, then 30 edge midpoints) and 80 triangles.

    T-RO does not give the grid's orientation on the node or its labels, so the
    recipe keeps the identity orientation (docs/reference/robot-models/freesn.md).
    The paper gives the structure: sensors at the vertices and edge midpoints, and
    triangles of two kinds, the 60 corner triangles that touch an icosahedron
    vertex and the 20 centre triangles that do not.
    """
    (recipe,) = (r for r in pack.manifest.model_views if r.builder == "spherical_attachment")
    assert recipe.configuration == {
        "subdivision": "icosphere_2",
        "grid_orientation_local_wxyz": [1.0, 0.0, 0.0, 0.0],
    }
    session = _session(pack, [(0.0, 0.0, -1.0)])
    session.step(0.01)
    view = ModelViewFactory().build(recipe, ModelViewContext(session.world.pack, session.world))
    assert isinstance(view, SphericalAttachmentView)
    assert len(view.vertices_local) == 42
    assert len(view.faces) == 80
    corner = [f for f in view.faces if sum(v < 12 for v in f.vertices) == 1]
    centre = [f for f in view.faces if all(v >= 12 for v in f.vertices)]
    assert len(corner) == 60 and len(centre) == 20
    assert all(f.index % 4 == 3 for f in centre)
    (surface,) = view.surfaces
    assert surface.capacity == CAPACITY
    assert len(surface.attachments) == 1


def test_the_strut_needs_a_timestep_of_1_ms_or_less(pack: RobotPack) -> None:
    """The lift friction's time constant is 2 ms; MuJoCo raises any below twice the step."""
    assert _strut(pack).max_timestep_s == 0.001
    assert pack.hardware_catalog.module_types["freesn_node"].max_timestep_s is None
    default = next(d for d in _mjcf("freesn_strut.xml").iter("default") if d.get("class") == "lift")
    joint = default.find("joint")
    assert joint is not None
    friction_time_constant_s = float(joint.get("solreffriction", "nan").split()[0])
    assert friction_time_constant_s == pytest.approx(2 * 0.001)
