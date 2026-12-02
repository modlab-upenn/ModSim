"""Author the FreeSN profile's implicit, numerically soft fixed connections.

MuJoCo's reviewed FreeSN demonstrations use a 20 ms critically damped weld,
anchored at the strut body origin. Six external PhysX soft limits provide the
same kind of solver response without prescribing body motion or suppressing
reaction feedback. Stiffness and damping are derived from native module masses,
inertias and the connection geometry; magnet break limits remain core-owned.
"""

from __future__ import annotations

import importlib
import math
from collections.abc import Collection, Mapping
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from modsim_robotics.backends.base import BackendError, ConnectionRequest
from modsim_robotics.core.ids import ModuleInstanceId
from modsim_robotics.core.transforms import Transform, Vec3, quat_normalize, quat_rotate
from modsim_robotics.robot_packs.schema import PhysicalConstraintType

_AXES = ("transX", "transY", "transZ", "rotX", "rotY", "rotZ")


@dataclass(frozen=True, slots=True)
class _Composite:
    mass_kg: float
    center_world_m: NDArray[np.float64]
    inverse_inertia_world: NDArray[np.float64]


def _rotation(quaternion: tuple[float, float, float, float]) -> NDArray[np.float64]:
    return np.array(
        [
            quat_rotate(quaternion, axis)
            for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        ],
        dtype=np.float64,
    ).T


def _pose(row: NDArray[np.float64]) -> Transform:
    quaternion = (float(row[6]), float(row[3]), float(row[4]), float(row[5]))
    if math.hypot(*quaternion) < 1e-12:
        raise BackendError("FreeSN weld inertia requires nonzero native body quaternions.")
    return Transform((float(row[0]), float(row[1]), float(row[2])), quat_normalize(quaternion))


def _module_composite(
    indices: tuple[int, ...],
    poses: NDArray[np.float64],
    masses: NDArray[np.float64],
    coms: NDArray[np.float64],
    inertias: NDArray[np.float64],
) -> _Composite:
    elements: list[tuple[float, NDArray[np.float64], NDArray[np.float64]]] = []
    for index in indices:
        pose = _pose(poses[index])
        rotation = _rotation(pose.rotation)
        mass = float(masses[index, 0])
        if mass <= 0.0:
            raise BackendError("FreeSN weld inertia requires positive native link masses.")
        com_local: Vec3 = (float(coms[index, 0]), float(coms[index, 1]), float(coms[index, 2]))
        center = np.asarray(pose.apply_point(com_local), dtype=np.float64)
        # Tensor get_inertias() already returns the full tensor about the COM
        # in the rigid-body prim frame, column-major. The quaternion returned
        # by get_coms() describes its principal frame; applying it again here
        # would rotate the inertia twice.
        inertia = inertias[index].reshape((3, 3), order="F")
        if any(
            not math.isclose(
                float(inertia[i, j]), float(inertia[j, i]), rel_tol=1e-6, abs_tol=1e-15
            )
            for i in range(3)
            for j in range(3)
        ):
            raise BackendError("FreeSN weld inertia requires symmetric native link tensors.")
        if float(np.linalg.eigvalsh(inertia).min()) <= 0.0:
            raise BackendError("FreeSN weld inertia requires positive-definite link tensors.")
        elements.append((mass, center, rotation @ inertia @ rotation.T))
    mass = sum(element[0] for element in elements)
    center = np.zeros(3, dtype=np.float64)
    for link_mass, link_center, _ in elements:
        center += link_mass * link_center
    center /= mass
    tensor = np.zeros((3, 3), dtype=np.float64)
    for link_mass, link_center, link_inertia in elements:
        offset = link_center - center
        tensor += link_inertia + link_mass * (
            float(offset @ offset) * np.eye(3) - np.outer(offset, offset)
        )
    return _Composite(mass, center, np.linalg.inv(tensor))


def _spring_coefficients(
    anchor: Transform,
    terms: tuple[_Composite | None, _Composite | None],
    time_constant_s: float,
) -> dict[str, tuple[float, float]]:
    """Compute critical native-SI spring K/B along the body-A anchor axes."""
    if (
        isinstance(time_constant_s, bool)
        or not math.isfinite(time_constant_s)
        or time_constant_s <= 0
    ):
        raise BackendError("FreeSN weld time constant must be finite and positive.")
    squared = time_constant_s * time_constant_s
    if not math.isfinite(squared) or squared <= 0.0:
        raise BackendError("FreeSN weld time constant exceeds the native numerical range.")
    rotation = _rotation(anchor.rotation)
    point = np.asarray(anchor.translation, dtype=np.float64)
    coefficients: dict[str, tuple[float, float]] = {}
    for index, name in enumerate(_AXES):
        direction = rotation[:, index % 3]
        inverse_effective = 0.0
        for term in terms:
            if term is None:
                continue
            if index < 3:
                lever = np.cross(point - term.center_world_m, direction)
                inverse_effective += 1.0 / term.mass_kg + float(
                    lever @ term.inverse_inertia_world @ lever
                )
            else:
                inverse_effective += float(direction @ term.inverse_inertia_world @ direction)
        if not math.isfinite(inverse_effective) or inverse_effective <= 0.0:
            raise BackendError(
                "FreeSN welds require at least one movable module with finite inertia."
            )
        effective = 1.0 / inverse_effective
        stiffness = effective / squared
        damping = 2.0 * effective / time_constant_s
        if any(
            not math.isfinite(value) or not 0.0 < value <= np.finfo(np.float32).max
            for value in (stiffness, damping)
        ):
            raise BackendError("FreeSN weld spring coefficients exceed native float ranges.")
        coefficients[name] = stiffness, damping
    return coefficients


def configure_freesn_connection(
    stage: Any,
    path: str,
    request: ConnectionRequest,
    body_view: Any,
    body_indices: Mapping[tuple[ModuleInstanceId, str], int],
    fixed_modules: Collection[ModuleInstanceId],
    *,
    time_constant_s: float = 0.02,
) -> None:
    """Configure six implicit native soft limits on one owned FreeSN joint.

    The caller first defines an ordinary USD PhysicsJoint, its body relationships
    and local frames, with frame A at the connected strut body's origin. Call
    before flushing the new joint into PhysX. The helper reads current native
    arrays, then authors zero-width limits with K=m_eff/tau² and B=2*m_eff/tau.
    It writes no body pose, velocity, mass, inertia, or actuation effort.

    Each movable module is approximated by its composite rigid inertia at the
    current articulated pose. Internal joints remain active: this is numerical
    spring normalization, not an articulation lock or an exact constrained
    articulation-space mass matrix. Fixed modules contribute zero inverse mass.
    Critical pairwise springs approximate the reviewed MuJoCo weld's response;
    different constraint networks can still have different effective responses.

    In the pinned Isaac 6.2 / Omni PhysX 110.4.4 parser, PhysxLimitAPI consumes
    angular stiffness/damping as N*m/rad and N*m*s/rad despite its schema's
    degree labels. Native torque/step-response probes establish this behavior.
    This differs from PhysxJointAxisAPI angular viscosity, which uses degrees.
    Native limit forces remain included in PxConstraint.getForce; the adapter
    must shift its raw moment from the body-B joint anchor to connector A.

    Args:
        stage: Caller-owned metre/kilogram USD stage with PhysX schemas active.
        path: Existing owned PhysicsJoint path, outside module articulations.
        request: Logical fixed connection and its two semantic module/link IDs.
        body_view: Live NumPy native rigid-body view providing transforms, masses,
            COM frames, and full column-major local inertia tensors.
        body_indices: Complete native link-index mapping for the loaded modules.
        fixed_modules: Semantic instances held fixed to the world by the scene.
        time_constant_s: Positive spring response time in seconds; 0.02 matches
            the reviewed FreeSN demo weld. The adapter enforces tau >= 2*dt.

    Raises:
        BackendError: Native state, mapping, inertia, units, joint frames, schemas,
            time constant, or coefficients are invalid. Native API errors
            propagate. On failed authoring the caller must remove the owned
            uncommitted joint, which may contain partial schema attributes.
    """
    if request.physical_connection.constraint is not PhysicalConstraintType.FIXED:
        raise BackendError("FreeSN numerical weld springs require a logical fixed connection.")
    if any(
        (owner, link) not in body_indices
        for owner, link in ((request.module_a, request.link_a), (request.module_b, request.link_b))
    ):
        raise BackendError("FreeSN weld endpoints must map to loaded native bodies.")
    poses = np.asarray(body_view.get_transforms(), dtype=np.float64)
    masses = np.asarray(body_view.get_masses(), dtype=np.float64)
    coms = np.asarray(body_view.get_coms(), dtype=np.float64)
    inertias = np.asarray(body_view.get_inertias(), dtype=np.float64)
    count = poses.shape[0] if poses.ndim == 2 else 0
    if (
        poses.shape != (count, 7)
        or masses.shape != (count, 1)
        or coms.shape != (count, 7)
        or inertias.shape != (count, 9)
        or not all(bool(np.isfinite(values).all()) for values in (poses, masses, coms, inertias))
        or any(type(index) is not int or not 0 <= index < count for index in body_indices.values())
        or len(set(body_indices.values())) != len(body_indices)
    ):
        raise BackendError(
            "FreeSN welds require finite native body arrays and unique valid indices."
        )
    terms: list[_Composite | None] = []
    for owner in (request.module_a, request.module_b):
        indices = tuple(index for (module, _), index in body_indices.items() if module == owner)
        terms.append(
            None
            if owner in fixed_modules
            else _module_composite(indices, poses, masses, coms, inertias)
        )
    anchor = _pose(poses[body_indices[(request.module_a, request.link_a)]])
    coefficients = _spring_coefficients(anchor, (terms[0], terms[1]), time_constant_s)

    UsdPhysics = importlib.import_module("pxr.UsdPhysics")
    UsdGeom = importlib.import_module("pxr.UsdGeom")
    Sdf = importlib.import_module("pxr.Sdf")
    joint = UsdPhysics.Joint.Get(stage, path)
    if (
        not joint
        or joint.GetPrim().GetTypeName() != "PhysicsJoint"
        or UsdGeom.GetStageMetersPerUnit(stage) != 1.0
        or UsdPhysics.GetStageKilogramsPerUnit(stage) != 1.0
        or tuple(joint.GetLocalPos0Attr().Get()) != (0.0, 0.0, 0.0)
        or abs(float(joint.GetLocalRot0Attr().Get().GetReal())) != 1.0
        or tuple(joint.GetLocalRot0Attr().Get().GetImaginary()) != (0.0, 0.0, 0.0)
    ):
        raise BackendError(
            "FreeSN welds require metre/kg generic joints anchored at body A's origin."
        )
    joint.CreateExcludeFromArticulationAttr(True)
    for axis, (stiffness, damping) in coefficients.items():
        limit = UsdPhysics.LimitAPI.Apply(joint.GetPrim(), axis)
        limit.CreateLowAttr(0.0)
        limit.CreateHighAttr(0.0)
        if not joint.GetPrim().ApplyAPI("PhysxLimitAPI", axis):
            raise BackendError("FreeSN welds require Isaac's external soft-limit schema.")
        for suffix, value in (("stiffness", stiffness), ("damping", damping), ("restitution", 0.0)):
            joint.GetPrim().CreateAttribute(
                f"physxLimit:{axis}:{suffix}", Sdf.ValueTypeNames.Float, custom=False
            ).Set(value)
