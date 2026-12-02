"""Initial robot framing for the native Isaac viewport, on Kit's main thread.

Only registered robot bodies contribute bounds: the ground, lights and physics
helpers must not determine navigation scale. Framing runs once at launch, so
subsequent camera navigation belongs to the user. Importing this module does
not import NVIDIA or USD, start an application, or advance physics.
"""

from __future__ import annotations

import importlib
import math
from collections.abc import Iterable
from itertools import product

_Vec3 = tuple[float, float, float]


def _fit_bounds(
    minimum: _Vec3,
    maximum: _Vec3,
    tan_half_fov_x: float,
    tan_half_fov_y: float,
) -> tuple[_Vec3, _Vec3, float, float]:
    """Return eye, target and clipping distances in the metre/Z-up stage.

    Fit all eight bounds corners with 15 percent screen-space margin, using
    the viewport's conformed horizontal and vertical perspective fields of
    view. A point-sized asset gets a millimetre-scale navigation distance.
    """
    target = tuple((low + high) / 2 for low, high in zip(minimum, maximum, strict=True))
    radius = max(math.dist(minimum, maximum) / 2, 0.001)
    backward_length = math.hypot(1.0, -1.5, 1.1)
    backward = (1.0 / backward_length, -1.5 / backward_length, 1.1 / backward_length)
    right_length = math.hypot(backward[0], backward[1])
    right = (-backward[1] / right_length, backward[0] / right_length, 0.0)
    up = (
        -backward[2] * right[1],
        backward[2] * right[0],
        backward[0] * right[1] - backward[1] * right[0],
    )
    distance = radius * 1.2
    for corner in product(*zip(minimum, maximum, strict=True)):
        offset = tuple(value - centre for value, centre in zip(corner, target, strict=True))
        depth = sum(value * axis for value, axis in zip(offset, backward, strict=True))
        horizontal = sum(value * axis for value, axis in zip(offset, right, strict=True))
        vertical = sum(value * axis for value, axis in zip(offset, up, strict=True))
        distance = max(
            distance,
            depth + 1.15 * abs(horizontal) / tan_half_fov_x,
            depth + 1.15 * abs(vertical) / tan_half_fov_y,
        )
    eye = tuple(centre + axis * distance for centre, axis in zip(target, backward, strict=True))
    near = max(0.000001, min(0.01, radius * 0.001))
    far = max(100.0, distance + 50 * radius)
    return (eye[0], eye[1], eye[2]), (target[0], target[1], target[2]), near, far


def frame_robot_bodies(body_paths: Iterable[str]) -> None:
    """Frame visible robot geometry and set Isaac's orbit/pan/zoom target.

    Requires a running application on its main thread. Paths are the session's
    registered USD rigid bodies, with metre units and Z-up. Missing viewports,
    cameras, or bodies are harmless no-ops. Only the active camera is changed;
    selection, robot transforms, physics and simulation time are untouched.
    """
    viewport = importlib.import_module("omni.kit.viewport.utility").get_active_viewport()
    if viewport is None or viewport.stage is None:
        return
    Gf = importlib.import_module("pxr.Gf")
    UsdGeom = importlib.import_module("pxr.UsdGeom")
    camera = UsdGeom.Camera(viewport.stage.GetPrimAtPath(viewport.camera_path))
    if not camera or camera.GetProjectionAttr().Get() != UsdGeom.Tokens.perspective:
        return
    cache = UsdGeom.BBoxCache(
        viewport.time,
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
    )
    bounds = Gf.Range3d()
    for path in dict.fromkeys(body_paths):
        prim = viewport.stage.GetPrimAtPath(path)
        if not prim:
            continue
        imageable = UsdGeom.Imageable(prim)
        if imageable and (
            imageable.ComputeVisibility(viewport.time) == UsdGeom.Tokens.invisible
            or imageable.ComputePurpose()
            not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy)
        ):
            continue
        body_bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if body_bounds.IsEmpty():
            continue
        if all(math.isfinite(value) for value in (*body_bounds.GetMin(), *body_bounds.GetMax())):
            bounds.UnionWith(body_bounds)
    if bounds.IsEmpty():
        return
    # The UI projection includes aperture conforming, but may extend beyond the
    # rendered texture when it is letterboxed. Fit the visible texture as well.
    projection = viewport.projection
    scale_x, scale_y = abs(projection[0][0]), abs(projection[1][1])
    if abs(projection[3][3]) > 1e-8 or not all(
        math.isfinite(value) and value > 0 for value in (scale_x, scale_y)
    ):
        # Before its first render Kit can report an identity projection. Use a
        # conservative aperture fit until its asynchronous viewport sync occurs.
        lens = camera.GetCamera(viewport.time)
        width, height = viewport.resolution
        if width <= 0 or height <= 0 or lens.focalLength <= 0:
            return
        tan_x = min(
            lens.horizontalAperture / (2 * lens.focalLength),
            lens.verticalAperture / (2 * lens.focalLength) * width / height,
        )
        tan_y = tan_x * height / width
        if not all(math.isfinite(value) and value > 0 for value in (tan_x, tan_y)):
            return
        scale_x, scale_y = 1 / tan_x, 1 / tan_y
    else:
        texture_corner, _ = viewport.map_ndc_to_texture((1.0, 1.0))
        scale_x *= max(1.0, 2 * texture_corner[0] - 1)
        scale_y *= max(1.0, 2 * texture_corner[1] - 1)
    minimum, maximum = bounds.GetMin(), bounds.GetMax()
    eye, target, near, far = _fit_bounds(
        (minimum[0], minimum[1], minimum[2]),
        (maximum[0], maximum[1], maximum[2]),
        1.0 / scale_x,
        1.0 / scale_y,
    )
    camera_state = importlib.import_module("omni.kit.viewport.utility.camera_state")
    state = camera_state.ViewportCameraState(viewport=viewport)
    Usd = importlib.import_module("pxr.Usd")
    # Kit's implicit cameras have stronger session-layer defaults. Keep these
    # presentation edits in that layer so clipping changes actually take effect.
    with Usd.EditContext(viewport.stage, viewport.stage.GetSessionLayer()):
        state.set_position_world(Gf.Vec3d(*eye), False)
        # This also sets omni:kit:centerOfInterest in camera-local space.
        # Transform-only edits leave orbit and navigation scale stale.
        state.set_target_world(Gf.Vec3d(*target), True)
        camera.GetClippingRangeAttr().Set(Gf.Vec2f(near, far))
