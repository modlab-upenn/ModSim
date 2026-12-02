"""Packaged FreeSN controllers reproduce the independent MuJoCo demo outcomes."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import math
import shutil
from dataclasses import replace
from pathlib import Path

import pytest

from modsim_robotics.backends.base import BackendCapabilities
from modsim_robotics.backends.registry import backend_capabilities
from modsim_robotics.core.events import (
    AssemblyMerged,
    AssemblySplit,
    ConnectorOverloaded,
    DockCommitted,
    UndockCommitted,
)
from modsim_robotics.model_views import SphericalAttachmentView
from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.freesn import (
    FREESN_DEMOS,
    FreeSNScenario,
    build_freesn_scene,
    require_freesn_pack,
)
from modsim_robotics.runtime.inspector_runner import (
    RuntimeInspectorRunner,
    RuntimeInspectorSetupError,
    validate_runtime_inspector_config,
)
from modsim_robotics.runtime.reconfiguration import ReconfigurationPhase
from modsim_robotics.runtime.requirements import DEMO_REQUIREMENTS, BackendRequirements
from modsim_robotics_studio.runtime_launch import runtime_config_defaults, validate_runtime_launch

_PACK = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"


@pytest.mark.parametrize("demo", sorted(FREESN_DEMOS))
def test_freesn_presets_define_heterogeneous_scenes_and_safe_physics_defaults(
    demo: RuntimeDemo,
) -> None:
    config = runtime_config_defaults(_PACK, demo)
    assert config.dt_s == 0.001 and not config.gravity and not config.ground
    assert config.connector_gap_m is None
    assert config.module_type is None and config.view_id == "freesn_attachments"
    scene = build_freesn_scene(demo)
    assert {module.module_type_id for module in scene.placements} == {"freesn_node", "freesn_strut"}
    assert scene.world is not None and scene.world.timestep_s == 0.001


@pytest.mark.parametrize("demo", sorted(FREESN_DEMOS))
def test_freesn_physics_refuses_mock_before_loading_a_scene(
    demo: RuntimeDemo,
) -> None:
    config = replace(runtime_config_defaults(_PACK, demo, "mock"), viewer_enabled=False)
    with pytest.raises(RuntimeInspectorSetupError, match=r"contact dynamics|surface sliding"):
        validate_runtime_inspector_config(config)


@pytest.mark.parametrize("demo", sorted(FREESN_DEMOS))
def test_freesn_isaac_preflight_requires_optional_native_feedback_before_loading_a_scene(
    demo: RuntimeDemo, monkeypatch: pytest.MonkeyPatch
) -> None:
    from modsim_robotics_backend_isaacsim import _native_bridge

    monkeypatch.setattr(_native_bridge, "bridge_available", lambda: False)
    config = replace(runtime_config_defaults(_PACK, demo, "isaacsim"), viewer_enabled=False)
    with pytest.raises(
        RuntimeInspectorSetupError, match=r"connection force feedback, connection moment feedback"
    ):
        validate_runtime_inspector_config(config)


def test_connection_feedback_is_optional_for_scenarios_without_wrench_requirements() -> None:
    unmeasured = BackendCapabilities(name="unmeasured")
    assert BackendRequirements().problems(unmeasured) == ()
    assert BackendRequirements(constraint_forces=True).problems(unmeasured) == (
        "connection force feedback",
    )
    assert BackendRequirements(constraint_torques=True).problems(unmeasured) == (
        "connection moment feedback",
    )


@pytest.mark.parametrize("demo", sorted(FREESN_DEMOS))
@pytest.mark.parametrize(
    ("force", "moment", "problems"),
    [
        (False, False, ("connection force feedback", "connection moment feedback")),
        (True, False, ("connection moment feedback",)),
        (True, True, ()),
    ],
)
def test_all_freesn_presets_require_true_force_and_moment_telemetry(
    demo: RuntimeDemo, force: bool, moment: bool, problems: tuple[str, ...]
) -> None:
    requirement = DEMO_REQUIREMENTS[demo]
    assert requirement.constraint_forces and requirement.constraint_torques
    declared = replace(
        backend_capabilities("mujoco"),
        supports_constraint_forces=force,
        supports_constraint_torques=moment,
    )
    assert requirement.problems(declared) == problems


@pytest.mark.parametrize(
    "changes",
    [
        {"dt_s": 0.002},
        {"gravity": True},
        {"ground": True},
        {"fixed_connector": "shell", "moving_connector": "upper"},
        {"connector_gap_m": 0.02},
        {"undock_at_s": 1.0},
    ],
)
def test_freesn_rejects_overrides_of_its_authored_world_and_connector_phases(
    changes: dict[str, object],
) -> None:
    config = runtime_config_defaults(_PACK, RuntimeDemo.FREESN_NODE)
    with pytest.raises(RuntimeInspectorSetupError, match="FreeSN"):
        validate_runtime_inspector_config(replace(config, **changes))  # type: ignore[arg-type]


def test_generic_pack_cannot_claim_to_run_a_freesn_scene(example_pack_dir: Path) -> None:
    pack = RobotPackLoader().load(example_pack_dir)
    with pytest.raises(ValueError, match="freesn_node and freesn_strut"):
        require_freesn_pack(pack.pack)
    config = runtime_config_defaults(example_pack_dir, RuntimeDemo.FREESN_NODE)
    report = validate_runtime_launch(pack, config)
    assert not report.valid
    assert any(issue.code == "runtime.demo_pack" for issue in report.errors)


@pytest.mark.mujoco
@pytest.mark.parametrize("demo", sorted(FREESN_DEMOS))
def test_every_packaged_freesn_demo_finishes_with_the_documented_physics(
    demo: RuntimeDemo, tmp_path: Path
) -> None:
    pytest.importorskip("mujoco")
    selected_pack = tmp_path / "installed-custom-location"
    shutil.copytree(_PACK, selected_pack)
    config = replace(runtime_config_defaults(selected_pack, demo), viewer_enabled=False)
    runner = RuntimeInspectorRunner.create(config)
    try:
        assert runner.session.world.time_s == 0.0
        assert runner.config.pack_path == selected_pack
        assert isinstance(runner.scenario, FreeSNScenario)
        initial = runner.frame()
        assert isinstance(initial.view, SphericalAttachmentView)
        assert len(initial.view.vertices_local) == 42 and len(initial.view.faces) == 80
        for index in range(runner.step_count):
            before = runner.session.world.time_s
            runner.step()
            assert runner.session.world.time_s == pytest.approx(before + config.dt_s, abs=1e-10)
            if index == 0:
                assert runner.frame().metrics.time_s > initial.metrics.time_s
            if runner.execution_finished:
                break
        status = runner.scenario.status
        assert status.phase is ReconfigurationPhase.COMPLETE, status
        events = tuple(runner.session.world.event_log)
        docks = [event for event in events if isinstance(event, DockCommitted)]
        releases = [event for event in events if isinstance(event, ConnectorOverloaded)]
        connections = runner.session.world.connections
        measured = runner.scenario.measurements
        if demo is RuntimeDemo.FREESN_NODE:
            assert len(docks) == len(releases) == 2
            assert not connections
            assert measured["driver_travel_m"] == pytest.approx(0.0228518, abs=1e-6)
            assert measured["spinner_spin_rad"] == pytest.approx(0.8726666, abs=1e-5)
            assert measured["spinner_travel_m"] < 1e-5
            assert all(event.quantity == "magnet_height" for event in releases)
            for event in releases:
                assert event.time_s - measured["lift_started_s"] == pytest.approx(
                    0.003 / 0.00087, abs=0.01
                )
        elif demo is RuntimeDemo.FREESN_TRIANGLE:
            assert len(docks) == len(connections) == 6 and not releases
            expected = 0.01 * (2 * math.pi * 20 / 60) / math.sqrt(0.06**2 - 0.024**2) * 1.5
            assert measured["node_1_turn_rad"] == pytest.approx(expected, abs=1e-4)
            assert measured["node_2_turn_rad"] == pytest.approx(expected, abs=1e-4)
            assert measured["node_1_edge_m"] == pytest.approx(2 * 0.0934908597, abs=1e-5)
        elif demo is RuntimeDemo.FREESN_CLOSE:
            assert len(docks) == 2 and len(connections) == len(releases) == 1
            assert docks[-1].nominal_alignment_withheld
            assert "node_b/shell" in str(releases[0].connection_id)
            assert all("node_a/shell" in str(connection) for connection in connections)
        elif demo is RuntimeDemo.FREESN_RECONFIGURE:
            assert len(docks) == 9 and len(connections) == 6 and len(releases) == 3
            assert measured["migrations_completed"] == 3
            phase_events = tuple(
                type(event).__name__
                for event in events
                if isinstance(
                    event, (UndockCommitted, AssemblySplit, DockCommitted, AssemblyMerged)
                )
            )
            assert (
                phase_events[-12:]
                == ("UndockCommitted", "AssemblySplit", "DockCommitted", "AssemblyMerged") * 3
            )
        elif demo is RuntimeDemo.FREESN_APPROACH_FLYBY:
            assert not docks and not connections
            assert measured["velocity_refusals"] > 100
        else:
            assert len(docks) == len(connections) == 1
            assert measured["latch_speed_m_s"] < 0.05
            if demo is RuntimeDemo.FREESN_APPROACH_SLOW:
                assert measured["latch_speed_m_s"] == pytest.approx(0.01, rel=0.01)
            else:
                assert measured["velocity_refusals"] > 0
        final = runner.frame()
        assert final.scenario is not None and final.scenario.phase is ReconfigurationPhase.COMPLETE
        frozen_time = runner.session.world.time_s
        assert runner.step() == ()
        assert runner.session.world.time_s == frozen_time
    finally:
        runner.shutdown()
