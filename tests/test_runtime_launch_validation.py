"""Boundary values and diagnostic ordering at the API and CLI launch boundaries."""

from __future__ import annotations

import math
import sys
from dataclasses import replace
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest
from typer.testing import CliRunner

from modsim_robotics.cli import app
from modsim_robotics.runtime import (
    RuntimeDemo,
    RuntimeInspectorConfig,
    RuntimeInspectorSetupError,
)
from modsim_robotics.runtime.inspector_runner import validate_runtime_inspector_config
from modsim_robotics.units import UnitPreferences

_PHYSICAL_LIMITS = (
    (RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK, "mujoco", 0.04, 0.005),
    (RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE, "mujoco", 0.04, 0.005),
    (RuntimeDemo.SMORES_ONLINE_ASSEMBLY, "mujoco", 0.04, 0.005),
    (RuntimeDemo.SMORES_ONLINE_ASSEMBLY, "isaacsim", 0.04, 0.005),
    (RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE, "mujoco", 0.04, 0.005),
    (RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE, "isaacsim", 0.04, 0.005),
    (RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT, "mujoco", 0.025, 0.0005),
    (RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE, "mujoco", 0.025, 0.0005),
    (RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE, "mujoco", 0.025, 0.0005),
    (RuntimeDemo.MBLOCKS_ONLINE_LATTICE, "mujoco", 0.025, 0.0005),
    (RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE, "mujoco", 0.025, 0.0005),
    (RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW, "mujoco", 0.025, 0.0005),
)


@pytest.fixture
def captured_runtime_launches(monkeypatch: pytest.MonkeyPatch) -> list[RuntimeInspectorConfig]:
    """Capture validated launches before any GUI or backend resources open."""
    launches: list[RuntimeInspectorConfig] = []
    runtime = ModuleType("modsim_robotics_studio.runtime_app")

    def main(
        config: RuntimeInspectorConfig,
        *,
        home: Path | None = None,
        preferences: UnitPreferences | None = None,
    ) -> int:
        launches.append(config)
        return 0

    runtime.__dict__["main"] = main
    monkeypatch.setitem(sys.modules, runtime.__name__, runtime)
    return launches


@pytest.mark.parametrize(("demo", "backend", "height_m", "dt_s"), _PHYSICAL_LIMITS)
def test_api_physical_limits_are_inclusive(
    demo: RuntimeDemo, backend: str, height_m: float, dt_s: float
) -> None:
    config = RuntimeInspectorConfig(
        pack_path=Path("unused-pack"),
        demo=demo,
        backend=backend,
        gravity=True,
        ground=True,
        height_m=height_m,
        dt_s=dt_s,
    )
    validate_runtime_inspector_config(config)

    for overrides, expected in (
        ({"height_m": math.nextafter(height_m, -math.inf)}, "height_m >="),
        ({"dt_s": math.nextafter(dt_s, math.inf)}, "dt_s <="),
    ):
        with pytest.raises(RuntimeInspectorSetupError, match=expected):
            validate_runtime_inspector_config(replace(config, **overrides))


@pytest.mark.parametrize("command", (("runtime",), ("run", "--gui")))
@pytest.mark.parametrize(("demo", "backend", "height_m", "dt_s"), _PHYSICAL_LIMITS)
def test_cli_accepts_physical_limits_with_explicit_units_and_preserves_overrides(
    example_pack_dir: Path,
    captured_runtime_launches: list[RuntimeInspectorConfig],
    command: tuple[str, ...],
    demo: RuntimeDemo,
    backend: str,
    height_m: float,
    dt_s: float,
) -> None:
    result = CliRunner().invoke(
        app,
        [
            *command,
            str(example_pack_dir),
            "--demo",
            demo.value,
            "--backend",
            backend,
            "--height",
            f"{height_m * 1000:g} mm",
            "--dt",
            f"{dt_s * 1000:g} ms",
            "--duration",
            "250 ms",
            "--no-viewer",
        ],
    )
    assert result.exit_code == 0, result.output
    (config,) = captured_runtime_launches
    assert config.height_m == height_m
    assert config.dt_s == dt_s
    assert config.duration_s == 0.25
    assert config.gravity and config.ground
    assert config.backend == backend
    assert not config.viewer_enabled
    validate_runtime_inspector_config(config)


@pytest.mark.parametrize("command", (("runtime",), ("run", "--gui")))
@pytest.mark.parametrize(("demo", "backend", "height_m", "dt_s"), _PHYSICAL_LIMITS)
@pytest.mark.parametrize("field", ("height", "dt"))
def test_cli_rejects_the_next_float_outside_physical_limits(
    example_pack_dir: Path,
    command: tuple[str, ...],
    demo: RuntimeDemo,
    backend: str,
    height_m: float,
    dt_s: float,
    field: str,
) -> None:
    if field == "height":
        value = math.nextafter(height_m, -math.inf)
        message = f"--demo {demo.value} requires --height >= {height_m:g}."
    else:
        value = math.nextafter(dt_s, math.inf)
        if demo is RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT:
            reason = "its flywheel brake impulse"
        elif height_m == 0.025:
            reason = "its flywheel brake impulses"
        else:
            reason = "its tuned contact/controller model"
        message = f"--demo {demo.value} requires --dt <= {dt_s:g} for {reason}."
    result = CliRunner().invoke(
        app,
        [
            *command,
            str(example_pack_dir),
            "--demo",
            demo.value,
            "--backend",
            backend,
            f"--{field}",
            repr(value),
        ],
    )
    assert result.exit_code == 2
    assert result.stderr == message + "\n"
    assert result.stdout == ""


_DIAGNOSTIC_ORDER = (
    (
        RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT,
        "mblocks_momentum_pivot needs a backend with gravity, a ground plane, "
        "contact dynamics, hinge connections, effort joint control; backend 'mock' lacks them",
        "--demo mblocks_momentum_pivot defines its face and edge connector "
        "transitions; do not supply --fixed-connector or --moving-connector.",
    ),
    (
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE,
        "mblocks_physical_twelve_module_line needs a backend with gravity, a ground plane, "
        "contact dynamics, hinge connections, effort joint control; backend 'mock' lacks them",
        "--demo mblocks_physical_twelve_module_line defines its connector "
        "transitions; do not supply --fixed-connector or --moving-connector.",
    ),
    (
        RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK,
        "smores_diff_drive_dock_undock needs a backend with gravity, a ground plane, "
        "contact dynamics, effort joint control; backend 'mock' lacks them",
        "--demo smores_diff_drive_dock_undock uses fixed bottom and moving pan; "
        "do not supply --fixed-connector or --moving-connector.",
    ),
    (
        RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE,
        "smores_physical_driver_to_snake needs a backend with gravity, a ground plane, "
        "contact dynamics, effort joint control; backend 'mock' lacks them",
        "--demo smores_physical_driver_to_snake defines its connector actions; "
        "do not supply --fixed-connector or --moving-connector.",
    ),
    (
        RuntimeDemo.SMORES_ONLINE_ASSEMBLY,
        "smores_online_assembly needs a backend with gravity, a ground plane, "
        "contact dynamics, effort joint control; backend 'mock' lacks them",
        "--demo smores_online_assembly defines its connector actions; "
        "do not supply --fixed-connector or --moving-connector.",
    ),
)


@pytest.mark.parametrize(("demo", "api_error", "cli_error"), _DIAGNOSTIC_ORDER)
def test_api_and_cli_keep_their_existing_first_error_order(
    example_pack_dir: Path, demo: RuntimeDemo, api_error: str, cli_error: str
) -> None:
    config = RuntimeInspectorConfig(
        pack_path=example_pack_dir,
        demo=demo,
        backend="mock",
        fixed_connector="front",
        moving_connector="rear",
    )
    with pytest.raises(RuntimeInspectorSetupError) as caught:
        validate_runtime_inspector_config(config)
    assert str(caught.value) == api_error
    assert caught.value.__cause__ is None

    for command in (("runtime",), ("run", "--gui")):
        result = CliRunner().invoke(
            app,
            [
                *command,
                str(example_pack_dir),
                "--demo",
                demo.value,
                "--backend",
                "mock",
                "--fixed-connector",
                "front",
                "--moving-connector",
                "rear",
            ],
        )
        assert result.exit_code == 2
        assert result.stderr == cli_error + "\n"
        assert result.stdout == ""


@pytest.mark.parametrize(
    ("overrides", "message", "has_cause"),
    (
        ({"backend": " "}, "backend must not be empty", False),
        (
            {"fixed_connector": "front"},
            "fixed_connector and moving_connector must be supplied together",
            False,
        ),
        (
            {"connector_gap_m": math.nan, "duration_s": 0.0},
            "connector_gap_m must be finite",
            True,
        ),
        (
            {"duration_s": 0.0, "dt_s": 0.0, "retract_m_s": -1.0},
            "duration_s must be greater than zero",
            True,
        ),
    ),
)
def test_api_general_errors_retain_exact_messages_and_causes(
    overrides: dict[str, Any], message: str, has_cause: bool
) -> None:
    config = RuntimeInspectorConfig(pack_path=Path("unused-pack"), backend="mock")
    with pytest.raises(RuntimeInspectorSetupError) as caught:
        validate_runtime_inspector_config(replace(config, **overrides))
    assert str(caught.value) == message
    assert isinstance(caught.value.__cause__, ValueError) == has_cause


def test_cli_numeric_errors_precede_demo_and_viewer_errors(example_pack_dir: Path) -> None:
    result = CliRunner().invoke(
        app,
        [
            "runtime",
            str(example_pack_dir),
            "--demo",
            "mblocks_momentum_pivot",
            "--backend",
            "mock",
            "--duration",
            "0",
            "--dt",
            "0",
            "--fixed-connector",
            "front",
            "--viewer",
        ],
    )
    assert result.exit_code == 2
    assert result.stderr == "--duration must be a finite number greater than 0.\n"
    assert result.stdout == ""
