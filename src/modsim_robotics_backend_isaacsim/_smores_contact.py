"""Explicit SMORES-EP drive-contact bootstrap for Isaac's online demos.

The URDF supplies visual geometry, links, joints, and inertials. This profile
adds the same tire/skid dimensions used by the MuJoCo example while keeping
solver-specific materials and collision groups in the temporary USD stage.
Low native lateral friction and normal-load-bounded longitudinal slip forces
let connected wheel trains steer without imposing a root motion command.
These provisional simulation parameters are not identified hardware values.
"""

from __future__ import annotations

import importlib
import math
from collections.abc import Mapping
from typing import Any

from modsim_robotics.backends.base import BackendError
from modsim_robotics.core.ids import ModuleInstanceId
from modsim_robotics.core.transforms import quat_rotate, vec_add, vec_cross, vec_sub

_ROOT = "/World/ModSim"
SMORES_LINK_IDS = {"base_link", "left_wheel_1", "right_wheel_1", "tilt_body_1", "front_wheel_1"}
SMORES_JOINT_IDS = {"joint_left_wheel", "joint_right_wheel", "joint_tilt", "joint_pan"}
_NATIVE_TIRE_FRICTION = 0.05
_LONGITUDINAL_TIRE_FRICTION = 1.0
_SLIP_DAMPING_N_S_PER_M = 20.0


def configure_smores_contacts(
    stage: Any,
    bodies: Mapping[tuple[ModuleInstanceId, str], Any],
    joints: Mapping[tuple[ModuleInstanceId, str], Any],
) -> None:
    """Configure the named platform's physical contacts before PhysX attach."""
    Usd = importlib.import_module("pxr.Usd")
    UsdGeom = importlib.import_module("pxr.UsdGeom")
    UsdPhysics = importlib.import_module("pxr.UsdPhysics")
    PhysxSchema = importlib.import_module("pxr.PhysxSchema")
    UsdShade = importlib.import_module("pxr.UsdShade")
    Sdf = importlib.import_module("pxr.Sdf")
    Gf = importlib.import_module("pxr.Gf")
    binding = importlib.import_module("omni.physx.bindings._physx")
    owners = {owner for owner, _link in bodies}
    for owner in owners:
        if {link for module, link in bodies if module == owner} != SMORES_LINK_IDS or {
            joint for module, joint in joints if module == owner
        } != SMORES_JOINT_IDS:
            raise BackendError(
                "The smores_ep contact profile requires the five-link SMORES-EP model."
            )

    materials: dict[str, Any] = {}
    # Native friction provides low lateral resistance. The measured-contact
    # traction law below adds only longitudinal resistance to rolling slip.
    for name, friction in (
        ("Ground", 1.0),
        ("Tires", _NATIVE_TIRE_FRICTION),
        ("Skids", 0.08),
        ("Faces", 0.35),
    ):
        material = UsdShade.Material.Define(stage, f"{_ROOT}/DriveMaterials/{name}")
        api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        api.CreateStaticFrictionAttr(friction)
        api.CreateDynamicFrictionAttr(friction)
        api.CreateRestitutionAttr(0.0)
        PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr(
            "multiply"
        )
        materials[name] = material
    groups = {
        name: UsdPhysics.CollisionGroup.Define(stage, f"{_ROOT}/DriveCollisionGroups/{name}")
        for name in materials
    }
    for name, group in groups.items():
        filtered = (
            [groups[other].GetPath() for other in groups if other != "Faces"]
            if name == "Faces"
            else [groups["Faces"].GetPath()]
        )
        group.CreateFilteredGroupsRel().SetTargets(filtered)

    def collision(geom: Any, group: str) -> None:
        prim = geom.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        shape = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        shape.CreateContactOffsetAttr(0.001)
        shape.CreateRestOffsetAttr(0.0)
        groups[group].GetCollidersCollectionAPI().GetIncludesRel().AddTarget(prim.GetPath())
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            materials[group], UsdShade.Tokens.weakerThanDescendants, "physics"
        )

    ground = stage.GetPrimAtPath(f"{_ROOT}/Ground")
    if ground:
        collision(UsdGeom.Plane(ground), "Ground")
        PhysxSchema.PhysxContactReportAPI.Apply(ground).CreateThresholdAttr(0.0)
    PhysxSchema.PhysxSceneAPI(stage.GetPrimAtPath(f"{_ROOT}/PhysicsScene")).CreateSolverTypeAttr(
        "TGS"
    )
    for owner in sorted(owners):
        local = {link: prim for (module, link), prim in bodies.items() if module == owner}
        for prim in local.values():
            # Imported face proxies are replaced with swept disks on rotating
            # wheel faces. Visual meshes remain unchanged and carry no contacts.
            for child in Usd.PrimRange(prim):
                if child.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
            rigid = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            rigid.CreateLinearDampingAttr(0.0)
            rigid.CreateAngularDampingAttr(0.0)
        articulation = PhysxSchema.PhysxArticulationAPI.Apply(local["base_link"])
        articulation.CreateEnabledSelfCollisionsAttr(False)
        articulation.CreateSolverPositionIterationCountAttr(32)
        articulation.CreateSolverVelocityIterationCountAttr(8)
        for joint_name in sorted(SMORES_JOINT_IDS):
            joint = joints[(owner, joint_name)]
            # Codeless schema in Isaac 6.2: no generated Python API class.
            if not joint.ApplyAPI("PhysxJointAxisAPI", "angular"):
                raise BackendError("Isaac's per-axis joint-friction schema is unavailable.")
            wheel = joint_name in {"joint_left_wheel", "joint_right_wheel"}
            joint.CreateAttribute(
                binding.JOINT_AXIS_ATTR_ARMATURE_ANGULAR, Sdf.ValueTypeNames.Float
            ).Set(0.0005 if wheel else 0.0002)
            # USD angular viscous friction is N*m*s/degree; core values use
            # N*m*s/radian. This is passive joint friction, not a PD drive.
            joint.CreateAttribute(
                binding.JOINT_AXIS_ATTR_VISCOUS_FRICTION_COEFFICIENT_ANGULAR,
                Sdf.ValueTypeNames.Float,
            ).Set((0.001 if wheel else 0.01) * math.pi / 180.0)

        def cylinder(
            body: Any,
            name: str,
            xyz: tuple[float, float, float],
            radius: float,
            length: float,
            axis: str,
            group: str,
        ) -> None:
            geom = UsdGeom.Cylinder.Define(stage, f"{body.GetPath()}/DriveContacts/{name}")
            geom.CreateRadiusAttr(radius)
            geom.CreateHeightAttr(length)
            geom.CreateAxisAttr(axis)
            geom.AddTranslateOp().Set(Gf.Vec3d(*xyz))
            geom.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
            collision(geom, group)

        for link, sign in (("left_wheel_1", 1.0), ("right_wheel_1", -1.0)):
            PhysxSchema.PhysxContactReportAPI.Apply(local[link]).CreateThresholdAttr(0.0)
            cylinder(local[link], "Tire", (0, sign * 0.0336, 0), 0.04, 0.0209, "Y", "Tires")
            cylinder(local[link], "Face", (0, sign * 0.04005, 0), 0.0375, 0.008, "Y", "Faces")
        cylinder(local["front_wheel_1"], "Face", (0.001762, 0, 0), 0.035, 0.008, "X", "Faces")
        skid = UsdGeom.Sphere.Define(stage, f"{local['base_link'].GetPath()}/DriveContacts/Skid")
        skid.CreateRadiusAttr(0.004)
        skid.AddTranslateOp().Set(Gf.Vec3d(-0.01, 0, -0.036))
        skid.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
        collision(skid, "Skids")
        bottom = UsdGeom.Cube.Define(stage, f"{local['base_link'].GetPath()}/DriveContacts/Bottom")
        bottom.CreateSizeAttr(1.0)
        bottom.AddTranslateOp().Set(Gf.Vec3d(-0.006741577148, 0, 0))
        bottom.AddScaleOp().Set(Gf.Vec3f(0.008, 0.0651, 0.0708856))
        bottom.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
        collision(bottom, "Faces")


def apply_smores_traction(
    body_view: Any,
    contact_view: Any,
    body_indices_by_path: Mapping[str, int],
    dt_s: float,
) -> None:
    """Apply dissipative tire traction from the last completed PhysX step.

    The explicit SMORES profile supplies static ground and native isotropic
    friction 0.05. This adds a longitudinal slip damper of 20 N/(m/s), bounded
    by 0.95 times measured normal force, at each wheel's normal-force-weighted
    contact point. Its force on the wheel also creates the resisting wheel
    torque through the native lever arm. It never writes a pose or velocity.
    The host skips this call before the first solver step. A pair with no
    reported positive normal force receives no added traction.

    Args:
        body_view: Native NumPy rigid-body view including the wheel links.
        contact_view: Native wheel-to-static-ground contact view with positive
            detailed contact capacity and exactly one ground filter per sensor.
        body_indices_by_path: Exact sensor USD paths mapped to body-view indices.
        dt_s: Positive solver interval in seconds for the measured contact
            impulses; dividing by it converts impulses to normal force in N.

    Raises:
        BackendError: Contact buffers, mapped native states, or the timestep
            are inconsistent or nonfinite. Native API failures propagate.
    """
    if not math.isfinite(dt_s) or dt_s <= 0.0:
        raise BackendError("SMORES traction requires a finite positive solver timestep.")
    np = importlib.import_module("numpy")
    normal_forces, points, normals, separations, counts, starts = (
        contact_view.get_normal_contact_data(dt_s)
    )
    paths = tuple(str(path) for path in contact_view.sensor_paths)
    if counts.shape != (len(paths), 1) or starts.shape != counts.shape:
        raise BackendError("SMORES traction requires one ground contact filter per wheel.")
    capacity = len(normal_forces)
    if (
        normal_forces.shape != (capacity, 1)
        or points.shape != (capacity, 3)
        or normals.shape != (capacity, 3)
        or separations.shape != (capacity, 1)
    ):
        raise BackendError("SMORES traction received inconsistent contact buffers.")
    poses = body_view.get_transforms()
    velocities = body_view.get_velocities()
    coms = body_view.get_coms()
    forces = np.zeros((body_view.count, 3), dtype=np.float32)
    positions = np.zeros_like(forces)
    selected: list[int] = []
    seen: set[int] = set()
    for sensor, path in enumerate(paths):
        index = body_indices_by_path.get(path)
        if index is None or index in seen or not 0 <= index < body_view.count:
            raise BackendError("SMORES traction received an invalid wheel-body mapping.")
        seen.add(index)
        count_value, start_value = counts[sensor, 0], starts[sensor, 0]
        if (
            not np.isfinite(count_value)
            or not np.isfinite(start_value)
            or int(count_value) != count_value
            or int(start_value) != start_value
        ):
            raise BackendError("SMORES traction received invalid contact buffer indices.")
        count, start = int(count_value), int(start_value)
        if count < 0 or start < 0 or start + count > capacity:
            raise BackendError("SMORES traction contact buffer capacity was exceeded.")
        if count == 0:
            continue
        active = slice(start, start + count)
        if not all(
            bool(np.isfinite(values[active]).all())
            for values in (normal_forces, points, normals, separations)
        ):
            raise BackendError("SMORES traction received nonfinite contact data.")
        weights = np.maximum(normal_forces[active, 0], 0.0)
        load = float(weights.sum())
        if not math.isfinite(load):
            raise BackendError("SMORES traction received an invalid total normal load.")
        if load <= 0.0:
            continue
        point = (points[active] * weights[:, None]).sum(axis=0) / load
        normal = (normals[active] * weights[:, None]).sum(axis=0)
        normal_length = float(np.linalg.norm(normal))
        if not math.isfinite(normal_length) or normal_length <= 1e-12:
            raise BackendError("SMORES traction received a degenerate contact normal.")
        if not bool(np.isfinite(point).all()):
            raise BackendError("SMORES traction received an invalid aggregate contact point.")
        normal /= normal_length
        pose, velocity, com = poses[index], velocities[index], coms[index]
        if not all(bool(np.isfinite(value).all()) for value in (pose, velocity, com)):
            raise BackendError("SMORES traction received nonfinite wheel state.")
        quaternion = (float(pose[6]), float(pose[3]), float(pose[4]), float(pose[5]))
        quaternion_length = math.hypot(*quaternion)
        if not math.isfinite(quaternion_length) or quaternion_length <= 1e-12:
            raise BackendError("SMORES traction received an invalid wheel quaternion.")
        quaternion = (
            quaternion[0] / quaternion_length,
            quaternion[1] / quaternion_length,
            quaternion[2] / quaternion_length,
            quaternion[3] / quaternion_length,
        )
        axle = quat_rotate(quaternion, (0.0, 1.0, 0.0))
        tangent = np.cross(axle, normal)
        tangent_length = float(np.linalg.norm(tangent))
        if tangent_length <= 1e-12:
            continue
        tangent /= tangent_length
        centre = vec_add(
            (float(pose[0]), float(pose[1]), float(pose[2])),
            quat_rotate(quaternion, (float(com[0]), float(com[1]), float(com[2]))),
        )
        contact_velocity = vec_add(
            (float(velocity[0]), float(velocity[1]), float(velocity[2])),
            vec_cross(
                (float(velocity[3]), float(velocity[4]), float(velocity[5])),
                vec_sub((float(point[0]), float(point[1]), float(point[2])), centre),
            ),
        )
        slip = float(np.dot(contact_velocity, tangent))
        if not math.isfinite(slip):
            raise BackendError("SMORES traction received a nonfinite contact slip.")
        limit = (_LONGITUDINAL_TIRE_FRICTION - _NATIVE_TIRE_FRICTION) * load
        magnitude = max(-limit, min(limit, -_SLIP_DAMPING_N_S_PER_M * slip))
        if magnitude == 0.0:
            continue
        forces[index] = magnitude * tangent
        positions[index] = point
        selected.append(index)
    if selected:
        indices = np.array(selected, dtype=np.uint32)
        if not bool(np.isfinite(forces[indices]).all() and np.isfinite(positions[indices]).all()):
            raise BackendError("SMORES traction exceeded native finite force or position ranges.")
        body_view.wake_up(indices)
        body_view.apply_forces_and_torques_at_position(
            forces, None, positions, indices, is_global=True
        )
