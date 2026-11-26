"""CLI smoke and behavior tests."""

from __future__ import annotations

import json
import os
import sys
from dataclasses import replace
from pathlib import Path
from types import ModuleType
from typing import cast

import pytest
from typer.testing import CliRunner

from modsim_robotics import __version__
from modsim_robotics.backends import registry as backend_registry
from modsim_robotics.backends.registry import BACKEND_ENV_VAR
from modsim_robotics.cli import app
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.core.state import WorldState
from modsim_robotics.model_views import ModelViewContext, ModelViewFactory
from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.runtime import RuntimeDemo, RuntimeInspectorConfig
from modsim_robotics.units import UnitPreferences

runner = CliRunner()


@pytest.mark.parametrize("command", (("runtime",), ("run", "--gui")))
def test_runtime_accepts_a_capable_registered_engine_without_constructing_it(
    smores_pack_dir: Path, monkeypatch: pytest.MonkeyPatch, command: tuple[str, ...]
) -> None:
    """The CLI refactor must retain main's capability-based engine selection."""
    capabilities = replace(backend_registry.backend_capabilities("mujoco"), name="review_engine")

    def forbidden_loader() -> backend_registry.BackendFactory:
        pytest.fail("CLI configuration must not import or construct the native engine")

    monkeypatch.setitem(
        vars(backend_registry)["_REGISTRY"],
        "review_engine",
        backend_registry.BackendEntry(
            name="review_engine",
            summary="Capability integration regression",
            loader=forbidden_loader,
            capabilities=capabilities,
        ),
    )
    launches: list[RuntimeInspectorConfig] = []
    runtime_app = ModuleType("modsim_robotics_studio.runtime_app")

    def main(
        config: RuntimeInspectorConfig,
        *,
        home: Path | None = None,
        preferences: UnitPreferences | None = None,
    ) -> int:
        launches.append(config)
        return 0

    runtime_app.__dict__["main"] = main
    monkeypatch.setitem(sys.modules, runtime_app.__name__, runtime_app)
    result = runner.invoke(
        app,
        [
            *command,
            str(smores_pack_dir),
            "--backend",
            "review_engine",
            "--demo",
            RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE.value,
        ],
    )
    assert result.exit_code == 0, result.output
    (config,) = launches
    assert config.backend == "review_engine"
    assert config.viewer_enabled
    assert config.duration_s == 270.0


def test_cli_help_succeeds() -> None:
    result = runner.invoke(app, ["--help"])
    assert result.exit_code == 0
    assert "Robot Packs" in result.stdout
    assert "studio" in result.stdout
    assert "run" in result.stdout


def test_cli_version_succeeds() -> None:
    result = runner.invoke(app, ["--version"])
    assert result.exit_code == 0
    assert result.stdout.strip() == f"modsim-robotics {__version__}"


def test_cli_validate_valid_pack_exits_zero(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        ["pack", "validate", str(example_pack_dir), "--profile", "simulation"],
    )
    assert result.exit_code == 0
    assert "VALID" in result.stdout
    assert "generic_cube@0.1.0" in result.stdout


def test_cli_validate_invalid_pack_exits_one(copied_pack: Path) -> None:
    (copied_pack / "assets" / "urdf" / "generic_cube.urdf").unlink()

    result = runner.invoke(app, ["pack", "validate", str(copied_pack)])

    assert result.exit_code == 1
    assert "INVALID" in result.stdout
    assert "asset.missing" in result.stdout
    assert "robot_pack.yaml:/assets/urdf/generic_cube" in result.stdout


def test_cli_json_output_is_machine_readable(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        ["pack", "validate", str(example_pack_dir), "--output", "json"],
    )

    assert result.exit_code == 0
    payload = json.loads(result.stdout)
    assert payload == {
        "valid": True,
        "profile": "authoring",
        "pack": "generic_cube@0.1.0",
        "summary": {"errors": 0, "warnings": 0, "infos": 0},
        "issues": [],
    }


def test_cli_inspect_reports_aggregate_counts(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["pack", "inspect", str(example_pack_dir)])
    assert result.exit_code == 0
    assert "Module types" in result.stdout
    assert "Connector types" in result.stdout
    assert "Model views" in result.stdout


def test_cli_views_lists_pack_recipes_and_registered_builders(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["views", str(example_pack_dir), "--output", "json"])

    assert result.exit_code == 0, result.output
    payload = json.loads(result.stdout)
    assert payload["pack"] == "generic_cube@0.1.0"
    assert [recipe["id"] for recipe in payload["recipes"]] == ["module_topology"]
    assert {builder["builder"] for builder in payload["builders"]} == {
        "cubic_lattice",
        "module_topology_graph",
        "spherical_attachment",
    }


def test_cli_views_generates_exact_json_for_three_isolated_modules(
    example_pack_dir: Path,
) -> None:
    result = runner.invoke(
        app,
        [
            "views",
            str(example_pack_dir),
            "--view",
            "module_topology",
            "--output",
            "json",
        ],
    )

    assert result.exit_code == 0, result.output
    payload = json.loads(result.stdout)
    loaded = RobotPackLoader().load(example_pack_dir)
    recipe = loaded.pack.manifest.model_views[0]
    world = WorldState.from_scene(
        loaded.pack,
        SceneSpec.grid("generic_cube", 3, spacing_m=0.1),
    )
    expected = ModelViewFactory().build(
        recipe,
        ModelViewContext(pack=loaded.pack, world=world),
    )
    assert payload == expected.model_dump(mode="json")
    assert [node["id"] for node in payload["nodes"]] == [
        "generic_cube_0",
        "generic_cube_1",
        "generic_cube_2",
    ]
    assert payload["edges"] == []


def test_cli_views_rejects_an_unknown_recipe(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        ["views", str(example_pack_dir), "--view", "missing_view"],
    )

    assert result.exit_code == 2
    assert "Unknown model-view recipe 'missing_view'" in result.output
    assert "Available recipes: module_topology" in result.output


def test_cli_views_reports_an_unregistered_builder(copied_pack: Path) -> None:
    manifest = copied_pack / "robot_pack.yaml"
    manifest.write_text(
        manifest.read_text().replace(
            "builder: module_topology_graph",
            "builder: unavailable_builder",
            1,
        )
    )

    result = runner.invoke(
        app,
        ["views", str(copied_pack), "--view", "module_topology"],
    )

    assert result.exit_code == 2
    assert "unavailable_builder" in result.output
    assert "is not registered" in result.output
    assert "available: cubic_lattice, module_topology_graph" in result.output


def test_cli_views_rejects_a_recipe_not_enabled_for_runtime(copied_pack: Path) -> None:
    manifest = copied_pack / "robot_pack.yaml"
    manifest.write_text(manifest.read_text().replace("      - runtime\n", "      - authoring\n", 1))

    result = runner.invoke(
        app,
        ["views", str(copied_pack), "--view", "module_topology"],
    )

    assert result.exit_code == 2
    assert "not enabled for runtime generation" in result.output
    assert "configured modes: authoring" in result.output


@pytest.mark.parametrize("spacing", ("nan", "inf", "-inf"))
def test_cli_views_rejects_non_finite_spacing(
    example_pack_dir: Path,
    spacing: str,
) -> None:
    result = runner.invoke(
        app,
        [
            "views",
            str(example_pack_dir),
            "--view",
            "module_topology",
            "--spacing",
            spacing,
        ],
    )

    assert result.exit_code == 2
    assert "--spacing must be a finite number" in result.output


def test_cli_dock_runs_a_mock_session(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["dock", str(example_pack_dir), "--count", "3"])

    assert result.exit_code == 0
    assert "2 dock(s), 0 failure(s)" in result.stdout
    assert "DockCommitted" in result.stdout
    assert "assembly:generic_cube_0" in result.stdout


def test_cli_dock_reports_why_nothing_latched(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["dock", str(example_pack_dir), "--no-latch"])

    assert result.exit_code == 0
    assert "0 dock(s)" in result.stdout
    assert "auto-latching" in result.stdout
    assert "Pass --latch" in result.stdout


def test_cli_dock_undock_restores_free_modules(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        ["dock", str(example_pack_dir), "--count", "3", "--undock", "--output", "json"],
    )

    assert result.exit_code == 0
    payload = json.loads(result.stdout)
    assert payload["pack"] == "generic_cube@0.1.0"
    assert payload["connections"] == []
    assert len(payload["assemblies"]) == 3
    assert payload["metrics"]["undocking_success_count"] == 2


def test_cli_dock_reports_modules_placed_out_of_range(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["dock", str(example_pack_dir), "--spacing", "1.0"])

    assert result.exit_code == 0
    assert "0 dock(s)" in result.stdout
    assert "detection radius" in result.stdout


def test_cli_dock_reports_a_pair_blocked_by_policy(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["dock", str(example_pack_dir), "--no-latch"])

    assert result.exit_code == 0
    assert "Pairs that did not dock" in result.stdout
    assert "generic_cube_0/front" in result.stdout


def test_cli_dock_rejects_an_unknown_module_type(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["dock", str(example_pack_dir), "--module-type", "nope"])

    assert result.exit_code == 2
    assert "unknown module type" in result.output


def test_cli_dock_rejects_an_invalid_pack(copied_pack: Path) -> None:
    (copied_pack / "assets" / "urdf" / "generic_cube.urdf").unlink()

    result = runner.invoke(app, ["dock", str(copied_pack)])

    assert result.exit_code == 1
    assert "INVALID" in result.stdout


def test_cli_backends_lists_the_mock(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv(BACKEND_ENV_VAR, raising=False)
    result = runner.invoke(app, ["backends"])

    assert result.exit_code == 0
    assert "mock (active)" in result.stdout
    assert "mujoco" in result.stdout


def test_cli_backends_json_reports_the_active_backend(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv(BACKEND_ENV_VAR, "mock")
    result = runner.invoke(app, ["backends", "--output", "json"])

    assert result.exit_code == 0
    payload = json.loads(result.stdout)
    assert payload["active"] == "mock"
    assert {entry["name"] for entry in payload["backends"]} >= {"mock", "mujoco"}


def test_cli_dock_reports_the_backend_it_used(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["dock", str(example_pack_dir), "--backend", "mock"])

    assert result.exit_code == 0
    assert "on the mock backend" in result.stdout


def test_cli_dock_honours_the_backend_environment_variable(
    example_pack_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv(BACKEND_ENV_VAR, "mock")
    result = runner.invoke(app, ["dock", str(example_pack_dir), "--output", "json"])

    assert result.exit_code == 0
    assert json.loads(result.stdout)["backend"] == "mock"


def test_cli_dock_rejects_an_unknown_backend(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["dock", str(example_pack_dir), "--backend", "nope"])

    assert result.exit_code == 2
    assert "unknown backend" in result.output


@pytest.mark.parametrize(
    ("command", "option", "value"),
    (
        (("runtime",), "--dt", "0"),
        (("runtime",), "--duration", "0"),
        (("runtime",), "--approach", "nan"),
        (("runtime",), "--publish-hz", "0"),
        (("runtime",), "--speed", "0"),
        (("runtime",), "--speed", "-1"),
        (("runtime",), "--speed", "nan"),
        (("runtime",), "--speed", "inf"),
        (("dock",), "--dt", "0"),
        (("dock",), "--dt", "nan"),
        (("run",), "--dt", "0"),
        (("run",), "--duration", "0"),
        (("run",), "--duration", "nan"),
        (("run", "--gui"), "--dt", "0"),
        (("run", "--gui"), "--duration", "0"),
        (("run", "--gui"), "--approach", "nan"),
        (("run", "--gui"), "--publish-hz", "0"),
        (("run", "--gui"), "--speed", "0"),
        (("run", "--gui"), "--speed", "-1"),
        (("run", "--gui"), "--speed", "nan"),
        (("run", "--gui"), "--speed", "inf"),
    ),
)
def test_cli_rejects_unsafe_time_arguments(
    example_pack_dir: Path,
    command: tuple[str, ...],
    option: str,
    value: str,
) -> None:
    result = runner.invoke(app, [*command, str(example_pack_dir), option, value])

    assert result.exit_code == 2
    assert f"{option} must be a finite number greater than 0" in result.output


def test_cli_runtime_requires_both_selected_connectors(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        ["run", "--gui", str(example_pack_dir), "--fixed-connector", "front"],
    )

    assert result.exit_code == 2
    assert "must be supplied together" in result.output


@pytest.mark.parametrize("command", (("runtime",), ("run", "--gui")))
@pytest.mark.parametrize(
    ("backend", "viewer_arguments", "expected_viewer_enabled"),
    (
        ("mock", (), False),
        (None, (), True),
        ("mujoco", ("--viewer",), True),
        ("mujoco", ("--no-viewer",), False),
        ("isaacsim", (), True),
        ("isaacsim", ("--viewer",), True),
        ("isaacsim", ("--no-viewer",), False),
    ),
)
def test_cli_runtime_launches_the_standalone_inspector_with_resolved_viewer_mode(
    example_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
    command: tuple[str, ...],
    backend: str | None,
    viewer_arguments: tuple[str, ...],
    expected_viewer_enabled: bool,
) -> None:
    captured: dict[str, object] = {}

    runtime_app = ModuleType("modsim_robotics_studio.runtime_app")

    def fake_main(
        config: object, *, home: Path | None = None, preferences: UnitPreferences | None = None
    ) -> int:
        captured["config"] = config
        return 0

    runtime_app.main = fake_main  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "modsim_robotics_studio.runtime_app", runtime_app)

    arguments = [
        *command,
        str(example_pack_dir),
        "--fixed-connector",
        "front",
        "--moving-connector",
        "front",
        "--duration",
        "0.1",
        "--speed",
        "4",
        *viewer_arguments,
    ]
    if backend is not None:
        arguments.extend(("--backend", backend))
    result = runner.invoke(app, arguments)

    assert result.exit_code == 0, result.output
    config = captured["config"]
    assert isinstance(config, RuntimeInspectorConfig)
    assert config.pack_path == example_pack_dir
    assert config.backend == ("mujoco" if backend is None else backend)
    assert config.fixed_connector == "front"
    assert config.moving_connector == "front"
    assert config.duration_s == 0.1
    assert config.real_time_factor == pytest.approx(4.0)
    assert config.viewer_enabled is expected_viewer_enabled


@pytest.mark.parametrize("command", (("runtime",), ("run", "--gui")))
def test_cli_runtime_accepts_the_descriptive_real_time_factor_alias(
    example_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
    command: tuple[str, ...],
) -> None:
    captured: dict[str, object] = {}
    runtime_app = ModuleType("modsim_robotics_studio.runtime_app")

    def fake_main(
        config: object, *, home: Path | None = None, preferences: UnitPreferences | None = None
    ) -> int:
        captured["config"] = config
        return 0

    runtime_app.main = fake_main  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "modsim_robotics_studio.runtime_app", runtime_app)

    result = runner.invoke(
        app,
        [
            *command,
            str(example_pack_dir),
            "--backend",
            "mock",
            "--no-viewer",
            "--real-time-factor",
            "0.5",
        ],
    )

    assert result.exit_code == 0, result.output
    config = captured["config"]
    assert isinstance(config, RuntimeInspectorConfig)
    assert config.real_time_factor == pytest.approx(0.5)


@pytest.mark.parametrize("command", (("runtime",), ("run", "--gui")))
@pytest.mark.parametrize(
    ("demo", "expected_duration_s"),
    (
        (RuntimeDemo.DOCK, 4.0),
        (RuntimeDemo.DOCK_UNDOCK, 6.0),
        (RuntimeDemo.SMORES_DRIVER_TO_SNAKE, 14.0),
    ),
)
def test_cli_runtime_demo_selects_a_reproducible_default_duration(
    example_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
    command: tuple[str, ...],
    demo: RuntimeDemo,
    expected_duration_s: float,
) -> None:
    captured: dict[str, object] = {}
    runtime_app = ModuleType("modsim_robotics_studio.runtime_app")

    def fake_main(
        config: object, *, home: Path | None = None, preferences: UnitPreferences | None = None
    ) -> int:
        captured["config"] = config
        return 0

    runtime_app.main = fake_main  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "modsim_robotics_studio.runtime_app", runtime_app)

    result = runner.invoke(
        app,
        [
            *command,
            str(example_pack_dir),
            "--backend",
            "mock",
            "--demo",
            demo.value,
        ],
    )

    assert result.exit_code == 0, result.output
    config = captured["config"]
    assert isinstance(config, RuntimeInspectorConfig)
    assert config.demo is demo
    assert config.duration_s == expected_duration_s
    assert config.connector_gap_m == pytest.approx(0.02)


@pytest.mark.parametrize("command", (("runtime",), ("run", "--gui")))
@pytest.mark.parametrize(
    ("demo", "expected_duration_s"),
    (
        (RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK, 12.0),
        (RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE, 270.0),
        (RuntimeDemo.SMORES_ONLINE_ASSEMBLY, 360.0),
        (RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE, 360.0),
    ),
)
def test_cli_runtime_physical_smores_demos_supply_physics_defaults(
    smores_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
    command: tuple[str, ...],
    demo: RuntimeDemo,
    expected_duration_s: float,
) -> None:
    captured: dict[str, object] = {}
    runtime_app = ModuleType("modsim_robotics_studio.runtime_app")

    def fake_main(
        config: object, *, home: Path | None = None, preferences: UnitPreferences | None = None
    ) -> int:
        captured["config"] = config
        return 0

    runtime_app.main = fake_main  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "modsim_robotics_studio.runtime_app", runtime_app)

    result = runner.invoke(
        app,
        [
            *command,
            str(smores_pack_dir),
            "--demo",
            demo.value,
            "--no-viewer",
        ],
    )

    assert result.exit_code == 0, result.output
    config = captured["config"]
    assert isinstance(config, RuntimeInspectorConfig)
    assert config.demo is demo
    assert config.duration_s == pytest.approx(expected_duration_s)
    assert config.gravity
    assert config.ground
    assert config.height_m == pytest.approx(0.05)
    if demo is not RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK:
        assert config.connector_gap_m is None
        assert config.retract_m_s is None
    else:
        assert config.connector_gap_m == pytest.approx(0.02)
    assert config.dt_s == pytest.approx(0.002)


def test_cli_runtime_physical_driver_to_snake_rejects_non_mujoco_backend(
    smores_pack_dir: Path,
) -> None:
    result = runner.invoke(
        app,
        [
            "runtime",
            str(smores_pack_dir),
            "--demo",
            RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE.value,
            "--backend",
            "mock",
        ],
    )

    assert result.exit_code == 2
    assert "--demo smores_physical_driver_to_snake needs a backend with" in result.output


@pytest.mark.parametrize("command", (("runtime",), ("run", "--gui")))
@pytest.mark.parametrize(
    ("extra_args", "message"),
    (
        (("--no-ground",), "requires gravity and ground"),
        (("--height", "0.03"), "requires --height >= 0.04"),
        (("--dt", "0.01"), "requires --dt <= 0.005"),
        (("--undock-at", "1"), "defines its own releases"),
        (("--connector-gap", "0.02"), "do not supply --connector-gap"),
        (("--retract", "0.03"), "do not supply --retract"),
        (("--orientation", "0.1"), "keeps the staged modules upright"),
    ),
)
def test_cli_runtime_physical_driver_to_snake_rejects_unsupported_options(
    smores_pack_dir: Path,
    command: tuple[str, ...],
    extra_args: tuple[str, ...],
    message: str,
) -> None:
    result = runner.invoke(
        app,
        [
            *command,
            str(smores_pack_dir),
            "--demo",
            RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE.value,
            *extra_args,
        ],
    )

    assert result.exit_code == 2
    assert message in result.output


def test_cli_runtime_physical_smores_demo_rejects_disabled_ground(
    smores_pack_dir: Path,
) -> None:
    result = runner.invoke(
        app,
        [
            "runtime",
            str(smores_pack_dir),
            "--demo",
            RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK.value,
            "--no-ground",
        ],
    )

    assert result.exit_code == 2
    assert "requires gravity and ground" in result.output


@pytest.mark.parametrize(
    ("extra_args", "message"),
    [
        (["--dt", "0.01"], "requires --dt <= 0.005"),
        (["--retract", "0"], "requires --retract > 0"),
    ],
)
def test_cli_runtime_physical_smores_demo_rejects_unsupported_tuning(
    smores_pack_dir: Path,
    extra_args: list[str],
    message: str,
) -> None:
    result = runner.invoke(
        app,
        [
            "runtime",
            str(smores_pack_dir),
            "--demo",
            RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK.value,
            *extra_args,
        ],
    )

    assert result.exit_code == 2
    assert message in result.output


def test_cli_runtime_rejects_pair_controls_for_the_smores_reconfiguration(
    example_pack_dir: Path,
) -> None:
    result = runner.invoke(
        app,
        [
            "run",
            "--gui",
            str(example_pack_dir),
            "--backend",
            "mock",
            "--demo",
            RuntimeDemo.SMORES_DRIVER_TO_SNAKE.value,
            "--fixed-connector",
            "front",
            "--moving-connector",
            "front",
        ],
    )

    assert result.exit_code == 2
    assert "defines its connector actions" in result.output


@pytest.mark.parametrize("command", [("runtime",), ("run", "--gui")])
def test_cli_isaac_runtime_passes_interpreter_override_without_changing_environment(
    example_pack_dir: Path, monkeypatch: pytest.MonkeyPatch, command: tuple[str, ...]
) -> None:
    captured: list[tuple[RuntimeInspectorConfig, Path | None]] = []
    runtime_app = ModuleType("modsim_robotics_studio.runtime_app")

    def fake_main(
        config: RuntimeInspectorConfig,
        *,
        home: Path | None = None,
        preferences: UnitPreferences | None = None,
        isaacsim_python: Path | None = None,
    ) -> int:
        captured.append((config, isaacsim_python))
        return 0

    runtime_app.main = fake_main  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "modsim_robotics_studio.runtime_app", runtime_app)
    original = os.environ.get("MODSIM_ISAACSIM_PYTHON")
    result = runner.invoke(
        app,
        [
            *command,
            str(example_pack_dir),
            "--backend",
            "isaacsim",
            "--no-viewer",
            "--isaacsim-python",
            sys.executable,
        ],
    )
    assert result.exit_code == 0, result.output
    assert len(captured) == 1
    config, interpreter = captured[0]
    assert config.backend == "isaacsim" and not config.viewer_enabled
    assert interpreter == Path(sys.executable)
    assert os.environ.get("MODSIM_ISAACSIM_PYTHON") == original


@pytest.mark.parametrize("command", [("runtime",), ("run", "--gui")])
@pytest.mark.parametrize(
    "demo", [RuntimeDemo.SMORES_ONLINE_ASSEMBLY, RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE]
)
def test_cli_isaac_online_demos_keep_physical_presets(
    example_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
    command: tuple[str, ...],
    demo: RuntimeDemo,
) -> None:
    captured: list[RuntimeInspectorConfig] = []
    runtime_app = ModuleType("modsim_robotics_studio.runtime_app")

    def fake_main(
        config: RuntimeInspectorConfig,
        *,
        home: Path | None = None,
        preferences: UnitPreferences | None = None,
    ) -> int:
        captured.append(config)
        return 0

    runtime_app.main = fake_main  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "modsim_robotics_studio.runtime_app", runtime_app)
    result = runner.invoke(
        app,
        [
            *command,
            str(example_pack_dir.parent / "smores_ep"),
            "--backend",
            "isaacsim",
            "--demo",
            demo.value,
            "--no-viewer",
        ],
    )
    assert result.exit_code == 0, result.output
    assert len(captured) == 1
    config = captured[0]
    assert config.demo is demo and config.backend == "isaacsim"
    assert config.gravity and config.ground
    assert config.height_m == 0.05 and config.dt_s == 0.002 and config.duration_s == 360.0
    assert config.connector_gap_m is None and config.retract_m_s is None


def test_cli_runtime_rejects_native_viewer_for_non_mujoco_backend(
    example_pack_dir: Path,
) -> None:
    result = runner.invoke(
        app,
        ["run", "--gui", str(example_pack_dir), "--backend", "mock", "--viewer"],
    )

    assert result.exit_code == 2
    assert "--viewer needs a backend with a native viewer" in result.output
    assert "--no-viewer" in result.output


def test_cli_no_gravity_notes_that_the_mock_has_none(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app, ["dock", str(example_pack_dir), "--backend", "mock", "--no-gravity"]
    )

    assert result.exit_code == 0
    assert "has no gravity" in result.output


def test_cli_run_executes_a_scripted_scenario(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        [
            "run",
            str(example_pack_dir),
            "--count",
            "2",
            "--spacing",
            "0.1",
            "--duration",
            "0.2",
            "--output",
            "json",
        ],
    )

    assert result.exit_code == 0
    payload = json.loads(result.stdout)
    assert payload["backend"] == "mock"
    assert len(payload["connections"]) == 1


def test_cli_run_arranges_a_selected_connector_pair(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        [
            "run",
            str(example_pack_dir),
            "--fixed-connector",
            "front",
            "--moving-connector",
            "front",
            "--connector-gap",
            "0.02",
            "--duration",
            "1",
            "--output",
            "json",
        ],
    )

    assert result.exit_code == 0, result.output
    payload = json.loads(result.stdout)
    assert len(payload["connections"]) == 1
    assert payload["metrics"]["docking_success_count"] == 1


def test_cli_run_requires_both_selected_connectors(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        ["run", str(example_pack_dir), "--fixed-connector", "front"],
    )

    assert result.exit_code == 2
    assert "must be supplied together" in result.output


def test_cli_run_reports_an_unknown_selected_connector(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        [
            "run",
            str(example_pack_dir),
            "--fixed-connector",
            "missing",
            "--moving-connector",
            "front",
        ],
    )

    assert result.exit_code == 2
    assert "Could not arrange the connector pair" in result.output
    assert "unknown connector" in result.output


def test_cli_run_releases_at_the_scheduled_time(example_pack_dir: Path) -> None:
    result = runner.invoke(
        app,
        [
            "run",
            str(example_pack_dir),
            "--count",
            "2",
            "--spacing",
            "0.1",
            "--duration",
            "0.4",
            "--undock-at",
            "0.2",
            "--output",
            "json",
        ],
    )

    assert result.exit_code == 0
    payload = json.loads(result.stdout)
    assert payload["connections"] == []
    assert payload["metrics"]["undocking_success_count"] == 1


def run_scenario(example_pack_dir: Path, *extra: str) -> dict[str, object]:
    """Run a scripted scenario and return its JSON report."""
    result = runner.invoke(
        app,
        [
            "run",
            str(example_pack_dir),
            "--count",
            "2",
            "--spacing",
            "0.1",
            "--output",
            "json",
            *extra,
        ],
    )
    assert result.exit_code == 0, result.output
    payload: dict[str, object] = json.loads(result.stdout)
    return payload


def module_gap(payload: dict[str, object]) -> float:
    """Return the x separation between the two modules in a scenario report."""
    positions = cast("dict[str, list[float]]", payload["module_positions"])
    first, second = (positions[name][0] for name in sorted(positions))
    return abs(second - first)


def test_cli_run_retracts_the_driver_after_release(example_pack_dir: Path) -> None:
    """Releasing a weld does not separate anything by itself.

    Two welded modules share a velocity, so on release they coast along
    together. The retract step is what makes an undock visible.
    """
    payload = run_scenario(
        example_pack_dir, "--duration", "3", "--undock-at", "1", "--retract", "0.05"
    )

    assert payload["connections"] == []
    assert module_gap(payload) > 0.15


def test_cli_run_with_zero_retract_leaves_the_pair_coasting(example_pack_dir: Path) -> None:
    payload = run_scenario(
        example_pack_dir, "--duration", "3", "--undock-at", "1", "--retract", "0"
    )

    assert payload["connections"] == []
    # Still adjacent: the constraint is gone but nothing pushed them apart.
    assert module_gap(payload) == pytest.approx(0.1, abs=0.02)


def test_cli_run_requires_mujoco_for_the_viewer(example_pack_dir: Path) -> None:
    result = runner.invoke(app, ["run", str(example_pack_dir), "--backend", "mock", "--view"])

    assert result.exit_code == 2
    assert "needs a backend with a native viewer" in result.output


def test_cli_pack_init_creates_draft(tmp_path: Path, example_pack_dir: Path) -> None:
    destination = tmp_path / "draft"
    urdf = example_pack_dir / "assets" / "urdf" / "generic_cube.urdf"

    result = runner.invoke(
        app,
        ["pack", "init", "--from-urdf", str(urdf), "--out", str(destination)],
    )

    assert result.exit_code == 0
    assert "Created Robot Pack" in result.stdout
    assert (destination / "robot_pack.yaml").is_file()
