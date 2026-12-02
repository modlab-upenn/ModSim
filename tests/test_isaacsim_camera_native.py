"""Opt-in native proof of robot framing, navigation pivot and physics isolation."""

from __future__ import annotations

from pathlib import Path

import pytest

from isaacsim_fixtures import run_native_report

_NATIVE_CAMERA_TEST = r"""
import json
import math
import sys
import traceback
from itertools import product
from pathlib import Path
from types import SimpleNamespace

from modsim_robotics import RobotPackLoader, RuntimeSession, SceneSpec
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim._host import _frame_loaded_scene
from modsim_robotics_backend_isaacsim.runtime_inspector_process import _frame_scene

repo, report_path = map(Path, sys.argv[1:])
sys.argv = [sys.argv[0]]
app = IsaacSimApplication(headless=False)
session = None
results = []
try:
    app.start()
    from pxr import Gf, UsdGeom
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    from omni.kit.viewport.utility.camera_state import ViewportCameraState
    for pack_id, count, resolution in (
        ("generic_cube", 1, (1280, 720)),
        ("smores_ep", 3, (720, 1280)),
        ("freesn", 2, (1280, 720)),
    ):
        loaded = RobotPackLoader().load(repo / "examples/robot_packs" / pack_id)
        module_type = next(iter(loaded.pack.hardware_catalog.module_types))
        scene = SceneSpec.grid(module_type, count, spacing_m=0.22, origin=(2.0, -1.0, 0.3))
        adapter = IsaacSimBackendAdapter(app, ground=True, gravity=(0.0, 0.0, 0.0))
        session = RuntimeSession.create(loaded, scene, adapter)
        viewport = get_active_viewport()
        assert viewport is not None
        viewport.fill_frame = False
        viewport.resolution = resolution
        for _ in range(4):
            app.update()
        stage = viewport.stage
        selection = viewport.usd_context.get_selection().get_selected_prim_paths()
        robot_xforms = {
            path: UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(
                viewport.time
            )
            for path in session.handles.bodies.values()
        }
        if pack_id == "generic_cube":
            _frame_loaded_scene(session)
        else:
            _frame_scene(SimpleNamespace(session=session))
        for _ in range(4):
            app.update()
        camera = ViewportCameraState(viewport=viewport)
        cache = UsdGeom.BBoxCache(
            viewport.time,
            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
        )
        bounds = Gf.Range3d()
        for path in session.handles.bodies.values():
            bounds.UnionWith(cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange())
        centre = bounds.GetMidpoint()
        assert (camera.target_world - centre).GetLength() < 1e-7, (camera.target_world, centre)
        distance = (camera.position_world - centre).GetLength()
        radius = bounds.GetSize().GetLength() / 2
        assert radius < distance < 10 * radius, (radius, distance)
        clipping = camera.usd_camera.GetClippingRangeAttr().Get()
        assert 0 < clipping[0] <= radius * 0.01, (clipping, radius)
        coordinates = []
        for corner in product(*zip(bounds.GetMin(), bounds.GetMax())):
            point = viewport.world_to_ndc.Transform(Gf.Vec3d(*corner))
            assert abs(point[0]) < 0.88 and abs(point[1]) < 0.88, (pack_id, resolution, point)
            uv, in_view = viewport.map_ndc_to_texture((point[0], point[1]))
            assert in_view is not None and all(0.06 < value < 0.94 for value in uv), (
                pack_id, resolution, point, uv
            )
            coordinates.append(tuple(point))
        screenshot = report_path.with_name(f"{pack_id}-camera.png")
        capture = capture_viewport_to_file(viewport, str(screenshot))
        for _ in range(60):
            app.update()
            if screenshot.is_file():
                break
        assert screenshot.is_file(), "Native viewport capture did not complete"
        # Exercise the same Kit state consumed by native orbit and pan gestures.
        # Orbit changes eye position while preserving the world-space pivot.
        eye = camera.position_world
        offset = eye - centre
        orbit_eye = centre + Gf.Vec3d(-offset[1], offset[0], offset[2])
        camera.set_position_world(orbit_eye, True)
        app.update()
        assert (camera.target_world - centre).GetLength() < 1e-7
        assert math.isclose(
            (camera.position_world - camera.target_world).GetLength(), distance, rel_tol=1e-7
        )
        # Pan moves eye and target together, retaining navigation distance.
        pan_target = centre + Gf.Vec3d(0.01, 0.02, 0.0)
        camera.set_target_world(pan_target, False)
        for _ in range(4):
            app.update()
        assert (camera.target_world - pan_target).GetLength() < 1e-7
        assert math.isclose(
            (camera.position_world - camera.target_world).GetLength(), distance, rel_tol=1e-7
        )
        assert session.world.time_s == 0.0
        assert viewport.usd_context.get_selection().get_selected_prim_paths() == selection
        for path, before in robot_xforms.items():
            after = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(
                viewport.time
            )
            assert Gf.IsClose(before, after, 1e-10), path
        results.append({
            "pack": pack_id, "modules": count, "resolution": list(viewport.resolution),
            "target_m": list(centre), "distance_m": distance, "radius_m": radius,
            "clip_m": list(clipping),
            "max_screen_extent": max(max(abs(p[0]), abs(p[1])) for p in coordinates),
            "orbit_pan_verified": True, "physics_time_s": session.world.time_s,
        })
        session.shutdown()
        session = None
    report_path.write_text(
        json.dumps({"verified": True, "cases": results}, indent=2), encoding="utf-8"
    )
except BaseException:
    traceback.print_exc()
finally:
    if session is not None:
        session.shutdown()
    app.close()
"""


@pytest.mark.isaacsim
def test_native_camera_frames_robots_and_sets_navigation_pivot(tmp_path: Path) -> None:
    result = run_native_report(
        _NATIVE_CAMERA_TEST,
        tmp_path,
        Path(__file__).resolve().parents[1],
        report_name="camera-verified.json",
        log_name="native-camera.log",
        timeout=240,
    )
    assert result["verified"] is True and len(result["cases"]) == 3
