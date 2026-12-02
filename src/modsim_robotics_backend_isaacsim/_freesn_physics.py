"""Condition temporary FreeSN USD instances with the reviewed passive mechanics.

The imported URDF supplies visual meshes, rigid-body inertials and joint frames.
This profile adds the primitive collisions and effort-driven wheel/lift dynamics
authored in the pack's MuJoCo assets. It changes only the caller's stage, before
PhysX attaches; source URDFs, meshes, masses and inertias remain untouched.
Native Coulomb friction supplies the lift hold. A zero-stiffness implicit drive
supplies its large viscosity; PGS keeps measured velocity consistent with motion
for this combination in Isaac 6.2. No joint state is prescribed or overwritten.
"""

from __future__ import annotations

import importlib
import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Literal

from modsim_robotics.backends.base import BackendError
from modsim_robotics.core.ids import ModuleInstanceId

_ROOT = "/World/ModSim/FreeSNPhysics"
_PHYSICS_SCENE = "/World/ModSim/PhysicsScene"
_LIFT_VISCOSITY_N_S_M = 77011.494
_NODE_LINKS = frozenset({"node_shell"})
_LIFT_JOINTS = frozenset({"dof_lift_upper", "dof_lift_lower"})
_WHEEL_AXES = {
    "wheel_upper_right": (0.0, -0.916515, -0.4),
    "wheel_upper_left": (0.0, -0.916515, 0.4),
    "wheel_lower_right": (0.0, 0.916515, 0.4),
    "wheel_lower_left": (0.0, 0.916515, -0.4),
}
_STRUT_LINKS = frozenset({"strut_body", "magnet_array_upper", "magnet_array_lower", *_WHEEL_AXES})
_STRUT_JOINTS = frozenset({*_LIFT_JOINTS, *(f"dof_{link}" for link in _WHEEL_AXES)})


@dataclass(frozen=True, slots=True)
class _Collider:
    link: str
    name: str
    shape: Literal["sphere", "cylinder"]
    radius_m: float
    length_m: float = 0.0
    xyz_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    axis: tuple[float, float, float] = (0.0, 0.0, 1.0)
    group: Literal["Casters", "Shells"] | None = None


_NODE_COLLIDERS = (_Collider("node_shell", "node_shell_collision", "sphere", 0.06, group="Shells"),)
_STRUT_COLLIDERS = (
    _Collider("strut_body", "strut_body_core", "cylinder", 0.036, 0.03),
    *(
        _Collider(
            "strut_body",
            f"caster_{end}_{side}",
            "sphere",
            0.004,
            xyz_m=(x, 0.0, z),
            group="Casters",
        )
        for end, z in (("upper", 0.03501), ("lower", -0.03501))
        for side, x in (("front", 0.026), ("back", -0.026))
    ),
    *(
        _Collider(link, f"{link}_collision", "cylinder", 0.01, 0.006, axis=axis)
        for link, axis in _WHEEL_AXES.items()
    ),
)


def _module_layouts(
    bodies: Mapping[tuple[ModuleInstanceId, str], Any],
    joints: Mapping[tuple[ModuleInstanceId, str], Any],
) -> dict[ModuleInstanceId, Literal["node", "strut"]]:
    """Validate semantic maps before importing any simulator library."""
    owners = {owner for owner, _ in bodies}
    if not owners or {owner for owner, _ in joints} - owners:
        raise BackendError("The freesn physics profile requires mapped FreeSN modules.")
    layouts: dict[ModuleInstanceId, Literal["node", "strut"]] = {}
    for owner in sorted(owners):
        links = frozenset(link for module, link in bodies if module == owner)
        names = frozenset(joint for module, joint in joints if module == owner)
        if links == _NODE_LINKS and not names:
            layouts[owner] = "node"
        elif links == _STRUT_LINKS and names == _STRUT_JOINTS:
            layouts[owner] = "strut"
        else:
            raise BackendError(
                "The freesn physics profile requires the one-link node or seven-link, "
                f"six-joint strut; module {owner!r} has a different mechanical mapping."
            )
    return layouts


def _joint_axis_values(lift: bool) -> dict[str, float]:
    """Return Isaac 6.2 per-axis values in metre/kilogram/degree USD units."""
    return {
        "armature": 1.0 if lift else 0.0,
        "staticFrictionEffort": 20.0 if lift else 0.0,
        "dynamicFrictionEffort": 20.0 if lift else 0.0,
        # Angular USD viscosity multiplies degrees/s, not radians/s. Linear
        # viscosity is already N*s/m. Armature and Coulomb effort do not use
        # the angular conversion (kg*m^2 and N*m, respectively).
        # Isaac's explicit per-axis viscosity is unstable for the lift's
        # b*dt/m >> 1 at 1 ms. Its zero-stiffness force drive supplies exactly
        # the same passive damping implicitly, without double counting it.
        "viscousFrictionCoefficient": 0.0 if lift else 0.0001 * math.pi / 180.0,
        # The authored motor curve determines speed. A hard clamp at the
        # nominal .00087 m/s would erase the gravity-dependent lift speed.
        "maxJointVelocity": math.inf,
    }


def configure_freesn_physics(
    stage: Any,
    bodies: Mapping[tuple[ModuleInstanceId, str], Any],
    joints: Mapping[tuple[ModuleInstanceId, str], Any],
) -> None:
    """Author FreeSN collision shapes, filtering and passive joint mechanics.

    Call once after every FreeSN instance is mapped and before PhysX attaches
    to the stage. The stage must use metres and kilograms. Colliders are local
    to the semantic link frames retained by URDF import. Existing colliders are
    disabled, and imported joint drives are replaced; link mass/inertia and
    visual meshes are preserved. Wheels use native per-axis viscosity. Lifts
    retain 20 N native static/dynamic friction and 1 kg joint armature, with a
    zero-stiffness force drive damping motion at 77011.494 N*s/m. The drive has
    zero target velocity and unbounded damping force: it is a passive damper,
    independent of the adapter's separately bounded 87 N commanded effort.
    The profile selects PGS on the adapter's physics scene: Isaac 6.2 TGS gives
    inconsistent displacement and final joint velocity for this stiff drive
    with Coulomb friction. No per-step force approximation or state writes occur.

    Casters and shells occupy separate collision groups which filter only
    each other across all instances. Body cores, wheels, floor and unrelated
    objects remain collidable. Per-dock link exclusions are the adapter's
    separate responsibility and must still be owned by each connection.

    Args:
        stage: Caller-owned metre/kilogram USD stage, with Isaac 6.2 PhysX schemas
            registered and the adapter's /World/ModSim/PhysicsScene defined.
        bodies: Exact semantic instance/link keys mapped to rigid-body prims.
            Each instance must be a complete FreeSN node or strut.
        joints: Semantic instance/joint keys mapped to native joint prims.
            Struts require two prismatic lifts and four revolute wheels.

    Raises:
        BackendError: Maps, native prims, stage units, articulation ownership,
            or required PhysX schemas are incompatible. Native USD errors
            propagate. Failed authoring is discarded with the caller's stage.
    """
    layouts = _module_layouts(bodies, joints)
    Usd = importlib.import_module("pxr.Usd")
    UsdGeom = importlib.import_module("pxr.UsdGeom")
    UsdPhysics = importlib.import_module("pxr.UsdPhysics")
    UsdShade = importlib.import_module("pxr.UsdShade")
    Sdf = importlib.import_module("pxr.Sdf")
    Gf = importlib.import_module("pxr.Gf")
    if (
        UsdGeom.GetStageMetersPerUnit(stage) != 1.0
        or UsdPhysics.GetStageKilogramsPerUnit(stage) != 1.0
    ):
        raise BackendError("The freesn physics profile requires metre/kilogram USD stage units.")
    physics_scene = stage.GetPrimAtPath(_PHYSICS_SCENE)
    if not physics_scene or not physics_scene.IsA(UsdPhysics.Scene):
        raise BackendError("The freesn physics profile requires the adapter's physics scene.")

    roots: dict[ModuleInstanceId, Any] = {}
    for (owner, _link), prim in bodies.items():
        if not prim or prim.GetStage() != stage or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            raise BackendError(f"FreeSN module {owner!r} requires valid mapped rigid-body prims.")
    for owner, layout in layouts.items():
        if layout != "strut":
            continue
        root = bodies[(owner, "strut_body")]
        while root and not root.HasAPI(UsdPhysics.ArticulationRootAPI):
            root = root.GetParent()
        if not root:
            raise BackendError(f"FreeSN strut {owner!r} must belong to a native articulation.")
        roots[owner] = root
        for name in _STRUT_JOINTS:
            joint = joints[(owner, name)]
            kind = UsdPhysics.PrismaticJoint if name in _LIFT_JOINTS else UsdPhysics.RevoluteJoint
            if not joint or joint.GetStage() != stage or not joint.IsA(kind):
                raise BackendError(f"FreeSN joint {name!r} has the wrong native joint type.")

    def schema(prim: Any, name: str, axis: str | None = None) -> None:
        applied = prim.ApplyAPI(name, axis) if axis is not None else prim.ApplyAPI(name)
        if not applied:
            raise BackendError(f"FreeSN requires Isaac's {name} schema.")

    def attribute(prim: Any, name: str, value: float) -> None:
        prim.CreateAttribute(name, Sdf.ValueTypeNames.Float, custom=False).Set(value)

    schema(physics_scene, "PhysxSceneAPI")
    physics_scene.CreateAttribute(
        "physxScene:solverType", Sdf.ValueTypeNames.Token, custom=False
    ).Set("PGS")
    material = UsdShade.Material.Define(stage, f"{_ROOT}/Material")
    physics_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics_material.CreateStaticFrictionAttr(0.8)
    physics_material.CreateDynamicFrictionAttr(0.8)
    physics_material.CreateRestitutionAttr(0.0)
    schema(material.GetPrim(), "PhysxMaterialAPI")
    material.GetPrim().CreateAttribute(
        "physxMaterial:frictionCombineMode", Sdf.ValueTypeNames.Token, custom=False
    ).Set("max")
    groups = {
        name: UsdPhysics.CollisionGroup.Define(stage, f"{_ROOT}/CollisionGroups/{name}")
        for name in ("Casters", "Shells")
    }
    groups["Casters"].CreateFilteredGroupsRel().SetTargets([groups["Shells"].GetPath()])
    groups["Shells"].CreateFilteredGroupsRel().SetTargets([groups["Casters"].GetPath()])

    for prim in bodies.values():
        for child in Usd.PrimRange(prim):
            if child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
        schema(prim, "PhysxRigidBodyAPI")
        attribute(prim, "physxRigidBody:linearDamping", 0.0)
        attribute(prim, "physxRigidBody:angularDamping", 0.0)
    for root in roots.values():
        schema(root, "PhysxArticulationAPI")
        root.CreateAttribute(
            "physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool, custom=False
        ).Set(False)
        root.CreateAttribute(
            "physxArticulation:solverPositionIterationCount", Sdf.ValueTypeNames.Int, custom=False
        ).Set(32)
        root.CreateAttribute(
            "physxArticulation:solverVelocityIterationCount", Sdf.ValueTypeNames.Int, custom=False
        ).Set(8)

    for owner, layout in layouts.items():
        for collider in _NODE_COLLIDERS if layout == "node" else _STRUT_COLLIDERS:
            body = bodies[(owner, collider.link)]
            path = f"{body.GetPath()}/FreeSNContacts/{collider.name}"
            if collider.shape == "sphere":
                geom = UsdGeom.Sphere.Define(stage, path)
            else:
                geom = UsdGeom.Cylinder.Define(stage, path)
                geom.CreateHeightAttr(collider.length_m)
                geom.CreateAxisAttr("Z")
            geom.CreateRadiusAttr(collider.radius_m)
            xform = UsdGeom.Xformable(geom.GetPrim())
            xform.ClearXformOpOrder()
            xform.AddTranslateOp().Set(Gf.Vec3d(*collider.xyz_m))
            rotation = Gf.Rotation(Gf.Vec3d(0.0, 0.0, 1.0), Gf.Vec3d(*collider.axis))
            xform.AddOrientOp().Set(Gf.Quatf(rotation.GetQuat()))
            geom.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
            prim = geom.GetPrim()
            UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
            schema(prim, "PhysxCollisionAPI")
            attribute(prim, "physxCollision:contactOffset", 0.0001)
            attribute(prim, "physxCollision:restOffset", 0.0)
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                material, UsdShade.Tokens.weakerThanDescendants, "physics"
            )
            if collider.group is not None:
                groups[collider.group].GetCollidersCollectionAPI().GetIncludesRel().AddTarget(
                    prim.GetPath()
                )
        if layout == "strut":
            for name in sorted(_STRUT_JOINTS):
                joint = joints[(owner, name)]
                lift = name in _LIFT_JOINTS
                axis = "linear" if lift else "angular"
                joint.RemoveAPI(UsdPhysics.DriveAPI, axis)
                schema(joint, "PhysxJointAxisAPI", axis)
                for suffix, value in _joint_axis_values(lift).items():
                    attribute(joint, f"physxJointAxis:{axis}:{suffix}", value)
                if lift:
                    prismatic = UsdPhysics.PrismaticJoint(joint)
                    prismatic.CreateLowerLimitAttr(-0.01)
                    prismatic.CreateUpperLimitAttr(0.015)
                    drive = UsdPhysics.DriveAPI.Apply(joint, "linear")
                    drive.CreateTypeAttr("force")
                    drive.CreateStiffnessAttr(0.0)
                    drive.CreateDampingAttr(_LIFT_VISCOSITY_N_S_M)
                    drive.CreateTargetVelocityAttr(0.0)
                    drive.CreateMaxForceAttr(math.inf)
