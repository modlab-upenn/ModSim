"""Qt-free Runtime Inspector execution ownership tests."""

from __future__ import annotations

import math
import shutil
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from modsim_robotics.backends.base import BackendCapabilities
from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.events import Event
from modsim_robotics.core.ids import JointInstanceId
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.core.snapshot import BackendStateSnapshot, JointState
from modsim_robotics.model_views import ModuleTopologyGraphView
from modsim_robotics.robot_packs import ControlMode, LoadedRobotPack
from modsim_robotics.runtime import (
    ReconfigurationPhase,
    ReconfigurationStatus,
    RuntimeDemo,
    RuntimeInspectorConfig,
    RuntimeInspectorRunner,
    RuntimeInspectorSetupError,
    ScriptedReconfigurationScenario,
)
from modsim_robotics.runtime.inspector_runner import validate_runtime_inspector_config
from modsim_robotics.runtime.online_planning import OnlineAssemblyScenario
from modsim_robotics.runtime.physical_reconfiguration import (
    DifferentialDriveReconfigurationConfig,
    DifferentialDriveReconfigurationScenario,
)
from modsim_robotics.runtime.reconfiguration import ReconfigurationPlan
from modsim_robotics.runtime.session import RuntimeSession


def test_runtime_inspector_config_defaults_to_real_time_playback() -> None:
    assert RuntimeInspectorConfig(pack_path=Path("pack")).real_time_factor == 1.0


@pytest.mark.parametrize("real_time_factor", (0.0, -1.0, math.nan, math.inf))
def test_runtime_inspector_config_rejects_invalid_real_time_factor(
    real_time_factor: float,
) -> None:
    config = RuntimeInspectorConfig(
        pack_path=Path("pack"),
        backend="mock",
        real_time_factor=real_time_factor,
    )

    with pytest.raises(RuntimeInspectorSetupError, match="real_time_factor must"):
        validate_runtime_inspector_config(config)


def test_runner_owns_scenario_frame_cursor_and_shutdown(example_pack_dir: Path) -> None:
    statuses: list[str] = []
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=example_pack_dir,
            backend="mock",
            connector_gap_m=0.005,
            approach_m_s=0.03,
            duration_s=0.05,
            dt_s=0.01,
            publish_hz=100.0,
            # Presentation topology is intentionally irrelevant to execution.
            viewer_enabled=True,
        ),
        status_callback=statuses.append,
    )
    try:
        assert runner.step_count == 5
        assert runner.event_cursor == 0
        initial = runner.frame()
        assert isinstance(initial.view, ModuleTopologyGraphView)
        assert initial.view.edges == ()
        assert initial.events == ()
        assert runner.event_cursor == 0

        for _ in range(runner.step_count):
            runner.step()

        docked = runner.frame()
        assert isinstance(docked.view, ModuleTopologyGraphView)
        assert len(docked.view.edges) == 1
        assert [row.kind for row in docked.events] == [
            "DockCandidateDetected",
            "DockCommitted",
            "AssemblyMerged",
        ]
        assert docked.event_start_sequence == 0
        assert docked.next_event_sequence == 3
        assert runner.event_cursor == 3

        unchanged = runner.frame()
        assert unchanged.events == ()
        assert unchanged.event_start_sequence == unchanged.next_event_sequence == 3
        assert statuses == [
            "Loading and validating Robot Pack…",
            "Starting mock backend…",
            "Running generic_cube: front ↔ front",
        ]
    finally:
        runner.shutdown()

    runner.shutdown()
    assert runner.closed
    with pytest.raises(RuntimeError, match="shut down"):
        runner.step()
    with pytest.raises(RuntimeError, match="shut down"):
        runner.frame()


def test_runner_rejects_incomplete_connector_pair_before_backend_start(
    example_pack_dir: Path,
) -> None:
    with pytest.raises(ValueError, match="must be supplied together"):
        RuntimeInspectorRunner.create(
            RuntimeInspectorConfig(
                pack_path=example_pack_dir,
                backend="mock",
                fixed_connector="front",
            )
        )


def test_runner_loads_packaged_smores_plan(smores_pack_dir: Path) -> None:
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=smores_pack_dir,
            demo=RuntimeDemo.SMORES_DRIVER_TO_SNAKE,
            backend="mock",
            duration_s=0.01,
            dt_s=0.01,
        )
    )
    try:
        assert isinstance(runner.scenario, ScriptedReconfigurationScenario)
        assert runner.scenario.plan.id == "smores_driver_to_snake"
        assert len(runner.scenario.plan.module_ids) == 7
        assert runner.session.world.assemblies.count == 1
        assert len(runner.session.world.connections) == 6
    finally:
        runner.shutdown()


class _HostIsaacReferenceAdapter(MockBackendAdapter):
    """Exercise host injection without importing or starting NVIDIA's engine."""

    def __init__(self) -> None:
        super().__init__()
        self.shutdown_count = 0

    def capabilities(self) -> BackendCapabilities:
        return replace(
            super().capabilities(),
            name="isaacsim",
            supports_gravity=True,
            supports_ground_plane=True,
        )

    def shutdown(self) -> None:
        self.shutdown_count += 1
        super().shutdown()


class _EffortIsaacReferenceAdapter(_HostIsaacReferenceAdapter):
    """Check online dispatch/effort boundaries without claiming native dynamics."""

    def __init__(self) -> None:
        super().__init__()
        self.command_batches: list[tuple[JointCommand, ...]] = []

    def capabilities(self) -> BackendCapabilities:
        return replace(
            super().capabilities(),
            supports_joint_commands=True,
            supported_joint_control_modes=frozenset({ControlMode.EFFORT}),
        )

    def snapshot(self) -> BackendStateSnapshot:
        snapshot = super().snapshot()
        return replace(
            snapshot,
            joint_states={
                module: dict.fromkeys(
                    ("joint_left_wheel", "joint_right_wheel", "joint_tilt", "joint_pan"),
                    JointState(),
                )
                for module in snapshot.link_states
            },
        )

    def set_joint_commands(self, commands: tuple[JointCommand, ...]) -> None:
        self.command_batches.append(commands)

    def clear_joint_commands(self, joints: tuple[JointInstanceId, ...] | None = None) -> None:
        del joints


@pytest.mark.parametrize(
    "demo", [RuntimeDemo.SMORES_ONLINE_ASSEMBLY, RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE]
)
def test_isaac_online_demos_use_feedback_planning_and_effort_commands(
    smores_pack_dir: Path, demo: RuntimeDemo, monkeypatch: pytest.MonkeyPatch
) -> None:
    adapter = _EffortIsaacReferenceAdapter()
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=smores_pack_dir,
            demo=demo,
            backend="isaacsim",
            gravity=True,
            ground=True,
            height_m=0.05,
            dt_s=0.002,
        ),
        backend_adapter=adapter,
    )
    try:
        assert isinstance(runner.scenario, OnlineAssemblyScenario)
        assert len(runner.session.world.modules) == 7
        assert len(runner.session.world.connections) == (
            6 if demo is RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE else 0
        )
        assert adapter.command_batches
        for command in adapter.command_batches[-1]:
            assert command.mode is ControlMode.EFFORT
            bound = 0.04 if "wheel" in str(command.joint) else 0.1
            assert abs(command.value) <= bound

        def forbidden_root_control(*_args: object, **_kwargs: object) -> None:
            raise AssertionError("Online execution must use joint efforts after initialization")

        for method in ("set_module_pose", "set_module_twist", "apply_module_wrench"):
            monkeypatch.setattr(adapter, method, forbidden_root_control, raising=False)
        runner.step()
        assert runner.session.world.time_s == pytest.approx(0.002)
        frame = runner.frame()
        assert frame.planning is not None
        assert frame.backend_name == "isaacsim"
        assert frame.planning.sample_sequence == frame.view.source.sample_sequence
    finally:
        runner.shutdown()
    assert adapter.shutdown_count == 1


@pytest.mark.parametrize(
    "demo", [RuntimeDemo.SMORES_ONLINE_ASSEMBLY, RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE]
)
@pytest.mark.parametrize(
    "settings, message",
    [
        ({"backend": "mock"}, "needs a backend with"),
        ({"gravity": False}, "requires gravity and the ground"),
        ({"ground": False}, "requires gravity and the ground"),
        ({"height_m": 0.03}, "height_m >= 0.04"),
        ({"dt_s": 0.006}, "dt_s <= 0.005"),
    ],
)
def test_isaac_online_config_keeps_physical_requirements(
    smores_pack_dir: Path, demo: RuntimeDemo, settings: dict[str, Any], message: str
) -> None:
    config = RuntimeInspectorConfig(
        pack_path=smores_pack_dir,
        demo=demo,
        backend="isaacsim",
        gravity=True,
        ground=True,
        height_m=0.05,
        dt_s=0.002,
    )
    with pytest.raises(RuntimeInspectorSetupError, match=message):
        validate_runtime_inspector_config(replace(config, **settings))


def test_runner_uses_the_host_adapter_and_owns_its_shutdown(
    example_pack_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import modsim_robotics.runtime.inspector_runner as runner_module

    def unexpected_factory(*args: object, **kwargs: object) -> None:
        raise AssertionError("The host adapter must bypass registry construction")

    monkeypatch.setattr(runner_module, "create_backend", unexpected_factory)
    adapter = _HostIsaacReferenceAdapter()
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=example_pack_dir,
            backend="isaacsim",
            dt_s=0.01,
            gravity=True,
            ground=True,
            height_m=1.0,
        ),
        backend_adapter=adapter,
    )
    assert runner.session.adapter is adapter
    assert adapter.shutdown_count == 0
    runner.step()
    assert runner.session.world.time_s == pytest.approx(0.01)
    runner.shutdown()
    runner.shutdown()
    assert adapter.shutdown_count == 1


def test_isaac_runner_requires_the_dedicated_host_adapter(example_pack_dir: Path) -> None:
    with pytest.raises(RuntimeInspectorSetupError, match="supplied by its dedicated host"):
        RuntimeInspectorRunner.create(
            RuntimeInspectorConfig(pack_path=example_pack_dir, backend="isaacsim")
        )


def test_runner_rejects_an_adapter_for_a_different_backend(example_pack_dir: Path) -> None:
    with pytest.raises(RuntimeInspectorSetupError, match="must match the configured backend"):
        RuntimeInspectorRunner.create(
            RuntimeInspectorConfig(pack_path=example_pack_dir, backend="isaacsim"),
            backend_adapter=MockBackendAdapter(),
        )


def test_scripted_driver_to_snake_completes_through_a_host_adapter(
    smores_pack_dir: Path,
) -> None:
    adapter = _HostIsaacReferenceAdapter()
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=smores_pack_dir,
            demo=RuntimeDemo.SMORES_DRIVER_TO_SNAKE,
            backend="isaacsim",
            duration_s=20.0,
            dt_s=0.01,
        ),
        backend_adapter=adapter,
    )
    try:
        assert len(runner.session.world.modules) == 7
        assert len(runner.session.world.connections) == 6
        for _ in range(runner.step_count):
            runner.step()
            if runner.execution_finished:
                break
        assert runner.scenario.status.phase is ReconfigurationPhase.COMPLETE
        metrics = runner.session.metrics()
        assert metrics.connection_count_active == 6
        assert metrics.assembly_count == 1
        assert metrics.docking_success_count == 10
        assert metrics.undocking_success_count == 4
        assert metrics.docking_failure_count == metrics.undocking_failure_count == 0
    finally:
        runner.shutdown()
    assert adapter.shutdown_count == 1


def test_physical_driver_to_snake_accepts_a_capable_injected_host_adapter(
    smores_pack_dir: Path,
) -> None:
    adapter = _EffortIsaacReferenceAdapter()
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=smores_pack_dir,
            demo=RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE,
            backend="isaacsim",
            gravity=True,
            ground=True,
            height_m=0.05,
            dt_s=0.002,
        ),
        backend_adapter=adapter,
    )
    try:
        assert runner.session.adapter is adapter
        assert isinstance(runner.scenario, DifferentialDriveReconfigurationScenario)
        assert len(runner.session.world.connections) == 6
    finally:
        runner.shutdown()
    assert adapter.shutdown_count == 1


def test_runner_loads_smores_plan_for_a_staged_pack_copy(
    tmp_path: Path,
    smores_pack_dir: Path,
) -> None:
    staged_pack = tmp_path / ".modsim" / "robot_packs" / "smores_ep"
    shutil.copytree(smores_pack_dir, staged_pack)

    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=staged_pack,
            demo=RuntimeDemo.SMORES_DRIVER_TO_SNAKE,
            backend="mock",
            duration_s=0.01,
            dt_s=0.01,
        )
    )
    try:
        assert isinstance(runner.scenario, ScriptedReconfigurationScenario)
        assert runner.scenario.plan.id == "smores_driver_to_snake"
        assert len(runner.session.world.modules) == 7
        assert len(runner.session.world.connections) == 6
    finally:
        runner.shutdown()


def test_runner_wires_physical_driver_to_snake_without_starting_mujoco(
    monkeypatch: pytest.MonkeyPatch,
    smores_pack_dir: Path,
) -> None:
    import modsim_robotics.runtime.inspector_runner as runner_module

    captured: dict[str, object] = {}

    class StubPhysicalScenario:
        def __init__(self, session: RuntimeSession, plan: ReconfigurationPlan) -> None:
            self.session = session
            self.plan = plan

        @property
        def status(self) -> ReconfigurationStatus:
            return ReconfigurationStatus(
                phase=ReconfigurationPhase.HOLDING_INITIAL,
                time_s=self.session.world.time_s,
                plan_id=self.plan.id,
                plan_name=self.plan.name,
                action_index=None,
                action_count=len(self.plan.actions),
                detail="Physical scenario stub",
            )

        def step(self) -> tuple[Event, ...]:
            return ()

    def fake_create_session(
        loaded: LoadedRobotPack,
        scene: SceneSpec,
        _config: RuntimeInspectorConfig,
    ) -> RuntimeSession:
        captured["scene"] = scene
        return RuntimeSession.create(loaded, scene, MockBackendAdapter())

    def fake_create_scenario(
        session: RuntimeSession,
        plan: ReconfigurationPlan,
        config: DifferentialDriveReconfigurationConfig,
    ) -> StubPhysicalScenario:
        captured["plan"] = plan
        captured["physical_config"] = config
        return StubPhysicalScenario(session, plan)

    monkeypatch.setattr(runner_module, "_create_session", fake_create_session)
    monkeypatch.setattr(
        runner_module.DifferentialDriveReconfigurationScenario,
        "create",
        staticmethod(fake_create_scenario),
    )
    statuses: list[str] = []
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=smores_pack_dir,
            demo=RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE,
            backend="mujoco",
            duration_s=180.0,
            dt_s=0.002,
            gravity=True,
            ground=True,
            height_m=0.05,
        ),
        status_callback=statuses.append,
    )
    try:
        scene = captured["scene"]
        plan = captured["plan"]
        physical_config = captured["physical_config"]
        assert isinstance(scene, SceneSpec)
        assert isinstance(plan, ReconfigurationPlan)
        assert isinstance(physical_config, DifferentialDriveReconfigurationConfig)
        assert len(scene.placements) == 7
        assert tuple(scene.instance_ids) == plan.module_ids
        assert all(placement.pose.translation[2] == 0.05 for placement in scene.placements)
        assert len(plan.actions) == len(physical_config.routes) == 4
        assert physical_config.dt_s == pytest.approx(0.002)
        assert physical_config.navigation_speed_m_s == pytest.approx(0.03)
        assert physical_config.approach_speed_m_s == pytest.approx(0.03)
        assert runner.fixed_connector is None
        assert runner.moving_connector is None
        assert statuses[-1] == (
            "Running smores_physical_driver_to_snake: SMORES-EP Driver to Snake with 7 modules"
        )
    finally:
        runner.shutdown()


@pytest.mark.parametrize(
    ("overrides", "message"),
    (
        ({"backend": "mock"}, "smores_physical_driver_to_snake needs a backend with"),
        ({"gravity": False}, "requires gravity and the ground plane"),
        ({"ground": False}, "requires gravity and the ground plane"),
        ({"height_m": 0.03}, "requires height_m >= 0.04"),
        ({"dt_s": 0.01}, "requires dt_s <= 0.005"),
        ({"orientation_rad": 0.1}, "orientation_rad must be zero"),
        (
            {"fixed_connector": "pan", "moving_connector": "pan"},
            "defines its connector actions",
        ),
        ({"undock_at_s": 1.0}, "defines its own releases"),
        ({"connector_gap_m": 0.02}, "leave connector_gap_m unspecified"),
        ({"retract_m_s": 0.03}, "leave retract_m_s unspecified"),
    ),
)
def test_runner_validates_physical_driver_to_snake_options(
    smores_pack_dir: Path,
    overrides: dict[str, Any],
    message: str,
) -> None:
    base = RuntimeInspectorConfig(
        pack_path=smores_pack_dir,
        demo=RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE,
        backend="mujoco",
        gravity=True,
        ground=True,
        height_m=0.05,
        dt_s=0.002,
    )

    with pytest.raises(RuntimeInspectorSetupError, match=message):
        validate_runtime_inspector_config(replace(base, **overrides))


def test_runner_reports_missing_packaged_demo_configuration(
    monkeypatch: pytest.MonkeyPatch,
    smores_pack_dir: Path,
) -> None:
    monkeypatch.setattr(
        "modsim_robotics.runtime.inspector_runner._SMORES_EXAMPLE_SCENARIO",
        "modsim_robotics.demo_configs.missing_scenario",
    )

    with pytest.raises(
        RuntimeInspectorSetupError,
        match="Could not load packaged demonstration configuration",
    ):
        RuntimeInspectorRunner.create(
            RuntimeInspectorConfig(
                pack_path=smores_pack_dir,
                demo=RuntimeDemo.SMORES_DRIVER_TO_SNAKE,
                backend="mock",
            )
        )


def test_runner_dock_undock_demo_supplies_a_release_schedule(
    example_pack_dir: Path,
) -> None:
    runner = RuntimeInspectorRunner.create(
        RuntimeInspectorConfig(
            pack_path=example_pack_dir,
            demo=RuntimeDemo.DOCK_UNDOCK,
            backend="mock",
            connector_gap_m=0.005,
            approach_m_s=0.03,
            retract_m_s=0.0,
            duration_s=0.1,
            dt_s=0.01,
            publish_hz=100.0,
        )
    )
    try:
        assert isinstance(runner.scenario, ScriptedReconfigurationScenario)
        assert runner.scenario.plan.id == "dock_undock"
        assert runner.scenario.config.release_after_s == pytest.approx(0.055)
        frames = [runner.frame()]
        for _ in range(runner.step_count):
            runner.step()
            frames.append(runner.frame())
    finally:
        runner.shutdown()

    phases: list[ReconfigurationPhase] = []
    edge_counts: list[int] = []
    for frame in frames:
        assert isinstance(frame.scenario, ReconfigurationStatus)
        assert isinstance(frame.view, ModuleTopologyGraphView)
        phases.append(frame.scenario.phase)
        edge_counts.append(len(frame.view.edges))
    assert phases[0] is ReconfigurationPhase.APPROACHING
    assert ReconfigurationPhase.HOLDING_CONNECTED in phases
    assert phases[-1] is ReconfigurationPhase.COMPLETE
    assert edge_counts == [0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0]
    assert [(frame.event_start_sequence, frame.next_event_sequence) for frame in frames] == [
        (0, 0),
        (0, 3),
        (3, 3),
        (3, 3),
        (3, 3),
        (3, 3),
        (3, 3),
        (3, 6),
        (6, 6),
        (6, 6),
        (6, 6),
    ]
    assert [row.kind for frame in frames for row in frame.events] == [
        "DockCandidateDetected",
        "DockCommitted",
        "AssemblyMerged",
        "UndockCommitted",
        "AssemblySplit",
        # The zero-retract faces remain coincident, so candidacy is observed
        # again during the release step without being explicitly re-latched.
        "DockCandidateDetected",
    ]
    final = frames[-1]
    assert final.metrics.docking_success_count == 1
    assert final.metrics.undocking_success_count == 1
    assert final.metrics.connection_count_active == 0
