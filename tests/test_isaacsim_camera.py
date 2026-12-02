"""Frame robot bounds without clipping, losing the orbit target, or loading Isaac."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import itertools
import math
import os
import subprocess
import sys
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
from typing import cast

import pytest

from modsim_robotics.core.transforms import (
    Vec3,
    vec_cross,
    vec_dot,
    vec_norm,
    vec_normalize,
    vec_sub,
)
from modsim_robotics_backend_isaacsim import _camera


def _projections(
    minimum: Vec3, maximum: Vec3, eye: Vec3, target: Vec3
) -> tuple[tuple[float, float, float], ...]:
    forward = vec_normalize(vec_sub(target, eye))
    right = vec_normalize(vec_cross(forward, (0.0, 0.0, 1.0)))
    up = vec_cross(right, forward)
    result: list[tuple[float, float, float]] = []
    for x, y, z in itertools.product(*zip(minimum, maximum, strict=True)):
        relative = vec_sub((x, y, z), eye)
        depth = vec_dot(relative, forward)
        assert depth > 0, "A bounding-box corner is behind the camera"
        result.append((vec_dot(relative, right) / depth, vec_dot(relative, up) / depth, depth))
    return tuple(result)


@pytest.mark.parametrize(
    ("minimum", "maximum"),
    [
        ((1.7, -2.3, 0.4), (2.7, -0.1, 1.0)),
        ((-4.0, -0.15, -0.2), (5.0, 0.1, 0.1)),
        ((-0.1, -0.08, -3.5), (0.12, 0.05, 6.5)),
        ((-10.0, -10.0, -10.0), (10.0, 10.0, 10.0)),
    ],
    ids=["offset-asymmetric", "wide", "tall", "deep"],
)
@pytest.mark.parametrize(
    ("tan_x", "tan_y"),
    [
        (math.tan(math.radians(30)), math.tan(math.radians(20))),
        (math.tan(math.radians(15)), math.tan(math.radians(35))),
        (math.tan(math.radians(45)), math.tan(math.radians(45))),
    ],
    ids=["landscape", "portrait", "square"],
)
def test_all_eight_geometry_corners_fit_both_camera_axes_with_margin(
    minimum: Vec3, maximum: Vec3, tan_x: float, tan_y: float
) -> None:
    eye, target, near, far = _camera._fit_bounds(minimum, maximum, tan_x, tan_y)
    expected_target = tuple((low + high) / 2 for low, high in zip(minimum, maximum, strict=True))
    assert target == pytest.approx(expected_target, abs=1e-12)
    assert vec_normalize(vec_sub(eye, target)) == pytest.approx(
        vec_normalize((1.0, -1.5, 1.1)), abs=1e-12
    )
    projections = _projections(minimum, maximum, eye, target)
    assert len(projections) == 8
    for x, y, depth in projections:
        assert abs(x) <= tan_x / 1.15 + 1e-12
        assert abs(y) <= tan_y / 1.15 + 1e-12
        assert near < depth < far
    radius = vec_norm(vec_sub(maximum, minimum)) / 2
    assert 0 < near <= 0.01 * radius
    assert far >= 100
    assert all(math.isfinite(value) for value in (*eye, *target, near, far))


@pytest.mark.parametrize(
    ("minimum", "maximum"),
    [
        ((0.0002, -0.0003, 0.0004), (0.0012, 0.0007, 0.0014)),
        ((3.0, -2.0, 1.0), (3.0, -2.0, 1.0)),
        ((0.0, 0.0, 0.0), (1e-12, 1e-12, 1e-12)),
        ((-0.1, -0.2, 0.0), (0.1, 0.2, 0.0)),
    ],
    ids=["millimetre-model", "point", "tiny", "flat"],
)
def test_small_and_degenerate_bounds_keep_a_finite_view_and_usable_near_plane(
    minimum: Vec3, maximum: Vec3
) -> None:
    eye, target, near, far = _camera._fit_bounds(minimum, maximum, 0.5, 0.4)
    assert all(math.isfinite(value) for value in (*eye, *target, near, far))
    assert vec_norm(vec_sub(eye, target)) > 0
    radius = max(0.001, vec_norm(vec_sub(maximum, minimum)) / 2)
    assert 0 < near <= radius * 0.01
    assert far >= 100
    for x, y, depth in _projections(minimum, maximum, eye, target):
        assert abs(x) <= 0.5 + 1e-12 and abs(y) <= 0.4 + 1e-12
        assert near < depth < far


def test_millimetre_geometry_is_framed_nearby_instead_of_at_a_large_fixed_distance() -> None:
    minimum, maximum = (-0.001, -0.001, -0.001), (0.001, 0.001, 0.001)
    eye, target, _, _ = _camera._fit_bounds(minimum, maximum, 0.5, 0.4)
    assert vec_norm(vec_sub(eye, target)) < 0.05
    projected = _projections(minimum, maximum, eye, target)
    assert max(max(abs(x) / 0.5, abs(y) / 0.4) for x, y, _ in projected) > 0.5


def test_narrower_camera_field_of_view_requires_more_distance() -> None:
    minimum, maximum = (-0.2, -0.1, -0.3), (0.3, 0.4, 0.5)
    wide_eye, wide_target, _, _ = _camera._fit_bounds(minimum, maximum, 0.8, 0.6)
    narrow_eye, narrow_target, _, _ = _camera._fit_bounds(minimum, maximum, 0.2, 0.15)
    assert narrow_target == wide_target
    assert vec_norm(vec_sub(narrow_eye, narrow_target)) > vec_norm(vec_sub(wide_eye, wide_target))


def test_bounds_inputs_are_preserved_and_repeat_calls_are_deterministic() -> None:
    minimum, maximum = (1.0, -2.0, 3.0), (4.0, -1.0, 5.0)
    original = minimum, maximum
    first = _camera._fit_bounds(minimum, maximum, 0.5, 0.4)
    assert (minimum, maximum) == original
    assert _camera._fit_bounds(minimum, maximum, 0.5, 0.4) == first


def test_camera_helper_import_stays_independent_of_sdk_gui_and_physics_engines(
    tmp_path: Path,
) -> None:
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
    untouched = tmp_path / "untouched-home"
    environment["MODSIM_PATH"] = str(untouched)
    child = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; from modsim_robotics_backend_isaacsim import _camera; "
            "assert not ({'isaacsim','omni','pxr','carb','PySide6','mujoco',"
            "'modsim_robotics_studio'} & {name.split('.')[0] for name in sys.modules})",
        ],
        env=environment,
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    assert child.returncode == 0, child.stderr
    assert not untouched.exists()


class _Range:
    def __init__(
        self,
        minimum: Vec3 = (math.inf, math.inf, math.inf),
        maximum: Vec3 = (-math.inf, -math.inf, -math.inf),
    ) -> None:
        self.minimum, self.maximum = minimum, maximum

    def IsEmpty(self) -> bool:
        return any(a > b for a, b in zip(self.minimum, self.maximum, strict=True))

    def GetMin(self) -> Vec3:
        return self.minimum

    def GetMax(self) -> Vec3:
        return self.maximum

    def UnionWith(self, other: _Range) -> None:
        self.minimum = cast("Vec3", tuple(map(min, zip(self.minimum, other.minimum, strict=True))))
        self.maximum = cast("Vec3", tuple(map(max, zip(self.maximum, other.maximum, strict=True))))


@pytest.fixture
def viewport_rig(monkeypatch: pytest.MonkeyPatch) -> SimpleNamespace:
    calls: list[tuple[object, ...]] = []
    bounded: list[str] = []
    looked_up: list[str] = []

    def prim(
        name: str, bounds: _Range, visibility: str = "inherited", purpose: str = "default"
    ) -> SimpleNamespace:
        def visible(_time: object) -> str:
            return visibility

        return SimpleNamespace(
            name=name, bounds=bounds, ComputeVisibility=visible, ComputePurpose=lambda: purpose
        )

    lens = SimpleNamespace(horizontalAperture=20.0, verticalAperture=10.0, focalLength=50.0)

    def get_lens(_time: object) -> SimpleNamespace:
        return lens

    def clipping(value: object) -> None:
        calls.append(("clipping", value))

    camera = SimpleNamespace(
        GetProjectionAttr=lambda: SimpleNamespace(Get=lambda: "perspective"),
        GetCamera=get_lens,
        GetClippingRangeAttr=lambda: SimpleNamespace(Set=clipping),
    )
    prims = {
        "/Camera": camera,
        "/robot": prim("robot", _Range((1, -2, 0.1), (2, -1, 0.3))),
        "/hidden": prim("hidden", _Range((-100, -100, -100), (100, 100, 100)), "invisible"),
        "/guide": prim("guide", _Range((-100, -100, -100), (100, 100, 100)), purpose="guide"),
        "/empty": prim("empty", _Range()),
        "/bad": prim("bad", _Range((math.nan, 0, 0), (1, 1, 1))),
        "/Ground": prim("ground", _Range((-20, -20, -1), (20, 20, 0))),
    }

    def get_prim(path: str) -> SimpleNamespace | None:
        looked_up.append(path)
        return prims.get(path)

    def texture_corner(ndc: tuple[float, float]) -> tuple[tuple[float, float], object]:
        assert ndc == (1.0, 1.0)
        return (1.0, 1.0), viewport

    layer = object()
    viewport = SimpleNamespace(
        stage=SimpleNamespace(GetPrimAtPath=get_prim, GetSessionLayer=lambda: layer),
        camera_path="/Camera",
        time=0,
        projection=((2, 0, 0, 0), (0, 3, 0, 0), (0, 0, 1, 1), (0, 0, -1, 0)),
        resolution=(1000, 500),
        map_ndc_to_texture=texture_corner,
    )
    rig = SimpleNamespace(
        viewport=viewport, prims=prims, calls=calls, bounded=bounded, looked_up=looked_up, edits=[]
    )

    def bound(body: SimpleNamespace) -> SimpleNamespace:
        bounded.append(body.name)
        return SimpleNamespace(ComputeAlignedRange=lambda: body.bounds)

    def cache(_time: object, purposes: list[str]) -> SimpleNamespace:
        assert purposes == ["default", "render", "proxy"]
        return SimpleNamespace(ComputeWorldBound=bound)

    def identity(value: object) -> object:
        return value

    def position(point: Vec3, rotate: bool) -> None:
        calls.append(("position", point, rotate))

    def target(point: Vec3, rotate: bool) -> None:
        calls.append(("target", point, rotate))

    def state(*, viewport: object) -> SimpleNamespace:
        assert viewport is rig.viewport
        return SimpleNamespace(set_position_world=position, set_target_world=target)

    def vector(*parts: float) -> tuple[float, ...]:
        return parts

    def edit_context(stage: object, selected_layer: object) -> nullcontext[None]:
        assert stage is rig.viewport.stage and selected_layer is layer
        rig.edits.append(selected_layer)
        return nullcontext()

    modules = {
        "omni.kit.viewport.utility": SimpleNamespace(get_active_viewport=lambda: rig.viewport),
        "pxr.Gf": SimpleNamespace(Range3d=_Range, Vec3d=vector, Vec2f=vector),
        "pxr.Usd": SimpleNamespace(EditContext=edit_context),
        "pxr.UsdGeom": SimpleNamespace(
            Camera=identity,
            Imageable=identity,
            BBoxCache=cache,
            Tokens=SimpleNamespace(
                perspective="perspective",
                default_="default",
                render="render",
                proxy="proxy",
                invisible="invisible",
            ),
        ),
        "omni.kit.viewport.utility.camera_state": SimpleNamespace(ViewportCameraState=state),
    }

    def import_module(name: str) -> SimpleNamespace:
        assert name in modules, f"Camera framing reached an unrelated SDK/physics service: {name}"
        return modules[name]

    monkeypatch.setattr(_camera, "importlib", SimpleNamespace(import_module=import_module))
    return rig


@pytest.mark.parametrize("missing", ["viewport", "stage", "camera", "body"])
def test_missing_view_or_robot_state_is_a_camera_no_op(
    viewport_rig: SimpleNamespace, missing: str
) -> None:
    rig = viewport_rig
    if missing == "viewport":
        rig.viewport = None
    elif missing == "stage":
        rig.viewport.stage = None
    elif missing == "camera":
        rig.prims.pop("/Camera")
    _camera.frame_robot_bodies([] if missing == "body" else ["/robot"])
    assert rig.calls == [] and rig.bounded == [] and rig.edits == []


def test_only_requested_visible_robot_geometry_sets_the_target_and_camera_properties(
    viewport_rig: SimpleNamespace,
) -> None:
    rig = viewport_rig
    _camera.frame_robot_bodies(
        iter(["/robot", "/robot", "/missing", "/hidden", "/guide", "/empty", "/bad"])
    )
    assert rig.bounded == ["robot", "empty", "bad"]
    assert "/Ground" not in rig.looked_up
    assert [call[0] for call in rig.calls] == ["position", "target", "clipping"]
    assert rig.calls[0][2] is False and rig.calls[1][2] is True
    assert len(rig.edits) == 1
    eye, target = rig.calls[0][1], rig.calls[1][1]
    assert target == pytest.approx((1.5, -1.5, 0.2))
    near, far = rig.calls[2][1]
    for x, y, depth in _projections((1, -2, 0.1), (2, -1, 0.3), eye, target):
        assert abs(x) <= 0.5 / 1.15 + 1e-12 and abs(y) <= (1 / 3) / 1.15 + 1e-12
        assert near < depth < far


@pytest.mark.parametrize("resolution", [(1000, 500), (500, 1000)])
def test_identity_viewport_projection_uses_lens_and_real_aspect_for_framing(
    viewport_rig: SimpleNamespace, resolution: tuple[int, int]
) -> None:
    rig = viewport_rig
    rig.viewport.projection = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))
    rig.viewport.resolution = resolution
    _camera.frame_robot_bodies(["/robot"])
    eye, target = rig.calls[0][1], rig.calls[1][1]
    tan_x = min(0.2, 0.1 * resolution[0] / resolution[1])
    tan_y = tan_x * resolution[1] / resolution[0]
    for x, y, _ in _projections((1, -2, 0.1), (2, -1, 0.3), eye, target):
        assert abs(x) <= tan_x / 1.15 + 1e-12
        assert abs(y) <= tan_y / 1.15 + 1e-12


@pytest.mark.parametrize("texture_scale", [(4.0, 1.0), (1.0, 3.0)])
def test_letterboxed_render_texture_contains_the_robot_even_when_ui_projection_is_wider(
    viewport_rig: SimpleNamespace, texture_scale: tuple[float, float]
) -> None:
    rig = viewport_rig

    def map_texture(ndc: tuple[float, float]) -> tuple[tuple[float, float], object]:
        return (
            (0.5 + ndc[0] * texture_scale[0] / 2, 0.5 + ndc[1] * texture_scale[1] / 2),
            rig.viewport,
        )

    rig.viewport.map_ndc_to_texture = map_texture
    _camera.frame_robot_bodies(["/robot"])
    eye, target = rig.calls[0][1], rig.calls[1][1]
    for x, y, _ in _projections((1, -2, 0.1), (2, -1, 0.3), eye, target):
        texture_uv, _ = map_texture((2 * x, 3 * y))
        assert 0.06 <= texture_uv[0] <= 0.94
        assert 0.06 <= texture_uv[1] <= 0.94
        assert abs(x) <= 1 / (2 * texture_scale[0] * 1.15) + 1e-12
        assert abs(y) <= 1 / (3 * texture_scale[1] * 1.15) + 1e-12
