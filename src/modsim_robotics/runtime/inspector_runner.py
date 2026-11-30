"""Qt-free execution boundary for one Runtime Inspector demonstration.

The runner is the sole owner of its mutable :class:`RuntimeSession`, scripted
docking scenario, model-view factory, and event cursor.  Presentation clients
may execute it in a Qt worker thread or in a dedicated simulator-viewer
process, but they receive only immutable :class:`RuntimeInspectorFrame`
values.
"""

from __future__ import annotations

import logging
import math
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from importlib import import_module
from pathlib import Path
from types import ModuleType
from typing import Protocol, cast, runtime_checkable

from modsim_robotics.backends.base import BackendAdapter, BackendError
from modsim_robotics.backends.registry import backend_capabilities, create_backend
from modsim_robotics.connectors.compatibility import evaluate_compatibility
from modsim_robotics.core.events import Event
from modsim_robotics.core.ids import ModuleInstanceId, connector_instance_id
from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
from modsim_robotics.core.transforms import Transform, quat_from_rpy
from modsim_robotics.core.validation import (
    require_finite,
    require_finite_nonnegative,
    require_finite_positive,
)
from modsim_robotics.model_views import ModelViewFactory
from modsim_robotics.planning.mblocks.models import LatticePlanningSnapshot, LatticeState
from modsim_robotics.planning.models import PlanningSnapshot
from modsim_robotics.planning.smores import (
    driver_to_snake_goal,
    mobile_manipulator_goal,
    paper_initial_poses,
)
from modsim_robotics.robot_packs import (
    LoadedRobotPack,
    ModelViewMode,
    ModelViewSpec,
    RobotPack,
    RobotPackLoader,
    RobotPackValidator,
    ValidationProfile,
)
from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.freesn import (
    FREESN_DEMOS,
    FreeSNScenario,
    build_freesn_scene,
    require_freesn_pack,
)
from modsim_robotics.runtime.inspection import RuntimeInspectorFrame, build_runtime_inspector_frame
from modsim_robotics.runtime.kinematic_pivot import (
    KinematicPivotConfig,
    KinematicPivotRoute,
    KinematicPivotScenario,
)
from modsim_robotics.runtime.mblocks_lattice import (
    elbow_goal,
    larger_state,
    starter_state,
    tabletop_scene,
)
from modsim_robotics.runtime.mblocks_online_planning import OnlineLatticeScenario
from modsim_robotics.runtime.momentum_pivot import (
    MAX_MOMENTUM_TIMESTEP_S,
    MomentumPivotConfig,
    MomentumPivotScenario,
)
from modsim_robotics.runtime.online_planning import OnlineAssemblyScenario
from modsim_robotics.runtime.physical_reconfiguration import (
    DifferentialDriveReconfigurationConfig,
    DifferentialDriveReconfigurationScenario,
)
from modsim_robotics.runtime.physics_docking import (
    MAX_PHYSICAL_TIMESTEP_S,
    DifferentialDriveDockingConfig,
    DifferentialDriveDockingScenario,
)
from modsim_robotics.runtime.reconfiguration import (
    ReconfigurationPlan,
    ReconfigurationStatus,
    ScriptedReconfigurationConfig,
    ScriptedReconfigurationScenario,
    connector_pair_plan,
)
from modsim_robotics.runtime.requirements import (
    DEMO_CONNECTION_BUDGETS,
    demo_backend_problems,
    describe_backend_problems,
    engine_tuning,
)
from modsim_robotics.runtime.script_scenario import (
    RuntimeScript,
    RuntimeScriptError,
    load_runtime_script,
    validate_script_path,
)
from modsim_robotics.runtime.session import RuntimeSession

_LOGGER = logging.getLogger("modsim_robotics.runtime_inspector")
_INITIAL_SCENE_SPACING_M = 0.2
_RECONFIGURATION_SCENE_SPACING_M = 0.12
_DEFAULT_CONNECTOR_GAP_M = 0.02
_MBLOCKS_PHYSICS_LATTICE_VIEW_ID = "mblocks_physics_lattice"
# Executable configurations ship with ModSim; Robot Pack assets stay external.
_SMORES_EXAMPLE_SCENARIO = "modsim_robotics.demo_configs.smores_driver_to_snake"
_SMORES_PHYSICS_SCENARIO = "modsim_robotics.demo_configs.smores_ep_diff_drive_dock_undock"
_SMORES_PHYSICAL_RECONFIGURATION_SCENARIO = (
    "modsim_robotics.demo_configs.smores_ep_physical_driver_to_snake"
)
_MBLOCKS_KINEMATIC_PIVOT_SCENARIO = "modsim_robotics.demo_configs.mblocks_five_module_pivot"
_MBLOCKS_MOMENTUM_PIVOT_SCENARIO = "modsim_robotics.demo_configs.mblocks_two_module_momentum_pivot"
_MBLOCKS_TWELVE_MODULE_LINE_SCENARIO = "modsim_robotics.demo_configs.mblocks_twelve_module_line"
_MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE_SCENARIO = (
    "modsim_robotics.demo_configs.mblocks_twelve_module_physics"
)
_MBLOCKS_TWELVE_MODULE_STAIRCASE_SCENARIO = (
    "modsim_robotics.demo_configs.mblocks_twelve_module_staircase"
)


StatusCallback = Callable[[str], None]


class RuntimeInspectorSetupError(ValueError):
    """Raised when an inspector configuration cannot produce a runtime."""


class RuntimeScenario(Protocol):
    """Minimal scenario surface consumed by the execution owner."""

    @property
    def status(self) -> ReconfigurationStatus:
        """Return immutable presentation state."""
        ...

    def step(self) -> tuple[Event, ...]:
        """Advance one configured simulation step."""
        ...


@runtime_checkable
class RuntimePlanningScenario(Protocol):
    @property
    def planning_snapshot(self) -> PlanningSnapshot | LatticePlanningSnapshot:
        """Expose immutable intent without coupling the runner to one planner."""
        ...


class _TimedScenarioBuilder(Protocol):
    def __call__(self, session: RuntimeSession, *, dt_s: float) -> object:
        """Build one scenario using the runner's fixed timestep."""
        ...


RuntimeScenarioBuilder = Callable[[RuntimeSession], RuntimeScenario]


@dataclass(frozen=True, slots=True)
class RuntimeInspectorConfig:
    """Complete launch request for one Runtime Inspector demonstration.

    ``viewer_enabled`` selects presentation/execution topology for a client;
    the Qt-free runner deliberately ignores it. Connector names are
    module-local Robot Pack IDs. When both are omitted, the first declared
    connector whose type is self-compatible is selected. An absolute script_path
    selects a project script instead of demo; it is imported only by create()
    after an explicit Start request in the owning runtime thread or process.
    """

    pack_path: Path
    demo: RuntimeDemo = RuntimeDemo.DOCK
    module_type: str | None = None
    backend: str = "mujoco"
    fixed_connector: str | None = None
    moving_connector: str | None = None
    connector_gap_m: float | None = None
    orientation_rad: float = 0.0
    approach_m_s: float = 0.03
    retract_m_s: float | None = None
    duration_s: float = 4.0
    dt_s: float = 0.002
    undock_at_s: float | None = None
    gravity: bool = False
    ground: bool = False
    height_m: float = 0.0
    view_id: str | None = None
    publish_hz: float = 20.0
    viewer_enabled: bool = False
    real_time_factor: float = 1.0
    script_path: Path | None = None


@dataclass(slots=True)
class RuntimeInspectorRunner:
    """Authoritative mutable execution state behind immutable inspector frames."""

    config: RuntimeInspectorConfig
    session: RuntimeSession
    scenario: RuntimeScenario
    recipe: ModelViewSpec
    module_type: str
    fixed_connector: str | None
    moving_connector: str | None
    _factory: ModelViewFactory = field(default_factory=ModelViewFactory)
    _event_cursor: int = 0
    _closed: bool = False
    _script: RuntimeScript | None = None

    @classmethod
    def create(
        cls,
        config: RuntimeInspectorConfig,
        *,
        status_callback: StatusCallback | None = None,
        backend_adapter: BackendAdapter | None = None,
    ) -> RuntimeInspectorRunner:
        """Load, validate, stage, and start the configured demonstration.

        Args:
            config: Complete launch request with canonical SI physics settings.
                A script_path imports and executes that local file here, using
                build_scene(pack, config) and build_scenario(session, config),
                rather than selecting a packaged demonstration.
            status_callback: Optional observer for human-readable setup progress.
            backend_adapter: Optional fresh adapter configured by its execution
                host. Its backend name must match ``config.backend``. The host
                sets engine-specific options such as gravity and timestep before
                injection. The runner loads the scene and owns adapter shutdown;
                the host retains ownership of its engine application. Required
                for Isaac Sim so Kit is started only in the dedicated host's
                main thread. None constructs other backends through the registry.
                Online SMORES execution also requires measured link/joint state,
                bounded effort commands, and a wheel/ground contact model prepared
                by the host; it never substitutes scripted root motion.

        Returns:
            Execution owner with an initialized scenario and canonical session.

        Raises:
            RuntimeInspectorSetupError: Configuration, pack readiness, model view,
                or injected backend identity is invalid, or Isaac has no host adapter.
            RuntimeScriptError: A selected script cannot import or produce its
                scene/scenario. The error identifies the source path; any loaded
                backend and run-specific script module are cleaned up.
            modsim_robotics.backends.base.BackendError: Engine construction or
                scene loading fails. A loaded adapter is cleaned up on failure.
            AssertionError: A packaged demonstration violates an internal setup invariant.
        """
        report_status = status_callback if status_callback is not None else _ignore_status
        report_status("Loading and validating Robot Pack…")
        validate_runtime_inspector_config(config)
        loaded = RobotPackLoader().load(config.pack_path)
        validation = RobotPackValidator().validate(
            loaded,
            profile=ValidationProfile.SIMULATION,
        )
        if not validation.valid:
            details = "; ".join(
                f"{issue.location}: {issue.message}" for issue in validation.errors[:4]
            )
            remainder = len(validation.errors) - 4
            if remainder > 0:
                details += f"; and {remainder} more error(s)"
            raise RuntimeInspectorSetupError("Robot Pack is not simulation-ready. " + details)

        pack = loaded.pack
        if config.script_path is not None:
            return _create_script_runner(cls, loaded, config, report_status, backend_adapter)
        demo = _resolve_demo(config.demo)
        if demo in FREESN_DEMOS:
            try:
                require_freesn_pack(pack)
            except ValueError as error:
                raise RuntimeInspectorSetupError(str(error)) from error
            module_type = "freesn_node"
        else:
            module_type = resolve_runtime_module_type(pack, config.module_type)
        requested_view = config.view_id
        if (
            demo
            in {
                RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT,
                RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE,
                RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE,
                RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE,
                RuntimeDemo.MBLOCKS_ONLINE_LATTICE,
                RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE,
                RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW,
            }
            and requested_view is None
        ):
            requested_view = _MBLOCKS_PHYSICS_LATTICE_VIEW_ID
        recipe = resolve_runtime_recipe(pack, requested_view)
        release_after_s: float | None = None
        plan: ReconfigurationPlan | None = None
        lattice_initial: LatticeState | None = None
        pivot_routes: tuple[KinematicPivotRoute, ...] | None = None
        momentum_config: MomentumPivotConfig | None = None
        physical_mblocks_builder: RuntimeScenarioBuilder | None = None
        if demo in FREESN_DEMOS:
            fixed_local = moving_local = None
            scene = build_freesn_scene(demo)
        elif demo in {
            RuntimeDemo.SMORES_DRIVER_TO_SNAKE,
            RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE,
            RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE,
        }:
            plan = _load_smores_example_plan()
            fixed_local = moving_local = None
            scene = SceneSpec.of(
                ModulePlacement(
                    instance_id=module_id,
                    module_type_id=module_type,
                    pose=Transform.from_translation(
                        (
                            index * _RECONFIGURATION_SCENE_SPACING_M,
                            0.0,
                            config.height_m,
                        )
                    ),
                )
                for index, module_id in enumerate(plan.module_ids)
            )
        elif demo in {
            RuntimeDemo.MBLOCKS_ONLINE_LATTICE,
            RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE,
            RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW,
        }:
            fixed_local = moving_local = None
            lattice_initial = (
                larger_state()
                if demo is RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE
                else starter_state()
            )
            scene = tabletop_scene(
                lattice_initial, module_type=module_type, height_m=config.height_m
            )
        elif demo is RuntimeDemo.SMORES_ONLINE_ASSEMBLY:
            fixed_local = moving_local = None
            scene = SceneSpec.of(
                ModulePlacement(
                    instance_id=ModuleInstanceId(module),
                    module_type_id=module_type,
                    pose=Transform(
                        translation=(pose.x, pose.y, config.height_m),
                        rotation=quat_from_rpy((0.0, 0.0, pose.yaw)),
                    ),
                )
                for module, pose in paper_initial_poses().items()
            )
        elif demo in {
            RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT,
            RuntimeDemo.MBLOCKS_TWELVE_MODULE_LINE,
        }:
            if demo is RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT:
                plan, pivot_routes = _load_mblocks_kinematic_pivot_example()
            else:
                plan, pivot_routes = _load_mblocks_twelve_module_line_example()
            fixed_local = moving_local = None
            scene = SceneSpec.of(
                ModulePlacement(
                    instance_id=module_id,
                    module_type_id=module_type,
                    pose=Transform.from_translation(
                        (
                            index * _RECONFIGURATION_SCENE_SPACING_M,
                            0.0,
                            config.height_m,
                        )
                    ),
                )
                for index, module_id in enumerate(plan.module_ids)
            )
        elif demo is RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT:
            fixed_local = moving_local = None
            scene, momentum_config = _load_mblocks_momentum_pivot_example(config)
            if any(placement.module_type_id != module_type for placement in scene.placements):
                raise RuntimeInspectorSetupError(
                    "M-Blocks momentum-pivot example does not match the selected module type "
                    f"'{module_type}'"
                )
        elif demo is RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE:
            fixed_local = moving_local = None
            scene, physical_mblocks_builder = _load_mblocks_physical_twelve_module_example(config)
            if any(placement.module_type_id != module_type for placement in scene.placements):
                raise RuntimeInspectorSetupError(
                    "M-Blocks physical twelve-module example does not match the selected "
                    f"module type '{module_type}'"
                )
        elif demo in {
            RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE,
            RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE,
        }:
            fixed_local = moving_local = None
            scene, physical_mblocks_builder = _load_mblocks_staircase_example(
                config,
                physical=demo is RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE,
            )
            if any(placement.module_type_id != module_type for placement in scene.placements):
                raise RuntimeInspectorSetupError(
                    "M-Blocks staircase example does not match the selected module type "
                    f"'{module_type}'"
                )
        elif demo is RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK:
            fixed_local, moving_local = resolve_runtime_connector_pair(
                pack,
                module_type,
                "bottom",
                "pan",
            )
            scene = SceneSpec.grid(
                module_type,
                2,
                spacing_m=_INITIAL_SCENE_SPACING_M,
                origin=(0.0, 0.0, config.height_m),
            )
        else:
            fixed_local, moving_local = resolve_runtime_connector_pair(
                pack,
                module_type,
                config.fixed_connector,
                config.moving_connector,
            )
            scene = SceneSpec.grid(
                module_type,
                2,
                spacing_m=_INITIAL_SCENE_SPACING_M,
                origin=(0.0, 0.0, config.height_m),
            )
            fixed_id = connector_instance_id(scene.instance_ids[0], fixed_local)
            moving_id = connector_instance_id(scene.instance_ids[1], moving_local)
            release_after_s = config.undock_at_s
            include_undock = demo is RuntimeDemo.DOCK_UNDOCK or release_after_s is not None
            if demo is RuntimeDemo.DOCK_UNDOCK and release_after_s is None:
                release_after_s = config.duration_s * 0.55
            plan = connector_pair_plan(
                fixed_id,
                moving_id,
                include_undock=include_undock,
            )

        report_status(f"Starting {config.backend} backend…")
        session = (
            _create_session(loaded, scene, config)
            if backend_adapter is None
            else _create_session(loaded, scene, config, backend_adapter=backend_adapter)
        )
        try:
            scenario: RuntimeScenario
            if demo in FREESN_DEMOS:
                scenario = FreeSNScenario(session, demo, config.dt_s)
            elif demo in {
                RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT,
                RuntimeDemo.MBLOCKS_TWELVE_MODULE_LINE,
            }:
                if plan is None or pivot_routes is None:  # pragma: no cover - branch invariant
                    raise AssertionError("kinematic pivot runtime demo requires a plan and routes")
                scenario = KinematicPivotScenario.create(
                    session,
                    plan,
                    pivot_routes,
                    KinematicPivotConfig(dt_s=config.dt_s),
                )
            elif demo in {
                RuntimeDemo.MBLOCKS_ONLINE_LATTICE,
                RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE,
                RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW,
            }:
                scenario = OnlineLatticeScenario.create(
                    session,
                    elbow_goal() if demo is RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW else None,
                    initial=lattice_initial,
                    dt_s=config.dt_s,
                )
            elif demo is RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT:
                if momentum_config is None:  # pragma: no cover - branch invariant
                    raise AssertionError("momentum-pivot runtime demo requires a configuration")
                scenario = MomentumPivotScenario.create(session, momentum_config)
            elif demo is RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE:
                if physical_mblocks_builder is None:  # pragma: no cover - branch invariant
                    raise AssertionError(
                        "physical twelve-module runtime demo requires a scenario builder"
                    )
                scenario = physical_mblocks_builder(session)
            elif demo in {
                RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE,
                RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE,
            }:
                if physical_mblocks_builder is None:  # pragma: no cover - branch invariant
                    raise AssertionError("staircase runtime demo requires a scenario builder")
                scenario = physical_mblocks_builder(session)
            elif demo is RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK:
                physical_config = _load_smores_physics_config(
                    scene.instance_ids[0],
                    scene.instance_ids[1],
                    config,
                )
                scenario = DifferentialDriveDockingScenario.create(
                    session,
                    physical_config,
                )
            elif demo in {
                RuntimeDemo.SMORES_ONLINE_ASSEMBLY,
                RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE,
            }:
                reconfiguration_config = _load_smores_physical_reconfiguration_config(config)
                scenario = OnlineAssemblyScenario.create(
                    session,
                    mobile_manipulator_goal()
                    if demo is RuntimeDemo.SMORES_ONLINE_ASSEMBLY
                    else driver_to_snake_goal(),
                    reconfiguration_config,
                    initial=plan,
                    # The driver's preserved 2-3 and 5-6 bonds would otherwise move as
                    # rigid two-module trains, which cannot turn along planned routes.
                    move_single_modules=demo is RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE,
                )
            elif demo is RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE:
                if plan is None:  # pragma: no cover - branch invariant
                    raise AssertionError("physical runtime demo requires a plan")
                reconfiguration_config = _load_smores_physical_reconfiguration_config(config)
                scenario = DifferentialDriveReconfigurationScenario.create(
                    session,
                    plan,
                    reconfiguration_config,
                )
            else:
                if plan is None:  # pragma: no cover - branch invariant
                    raise AssertionError("scripted runtime demo requires a plan")
                scenario = ScriptedReconfigurationScenario.create(
                    session,
                    plan,
                    ScriptedReconfigurationConfig(
                        dt_s=config.dt_s,
                        gap_m=_resolved_connector_gap_m(config),
                        orientation_rad=config.orientation_rad,
                        approach_speed_m_s=config.approach_m_s,
                        initial_hold_s=(1.0 if demo is RuntimeDemo.SMORES_DRIVER_TO_SNAKE else 0.0),
                        retract_speed_m_s=(
                            config.approach_m_s
                            if config.retract_m_s is None
                            else config.retract_m_s
                        ),
                        release_after_s=(
                            None if demo is RuntimeDemo.SMORES_DRIVER_TO_SNAKE else release_after_s
                        ),
                    ),
                )
            if demo in FREESN_DEMOS:
                report_status(
                    f"Running {scenario.status.plan_name} with {len(scene.instance_ids)} modules"
                )
            elif demo in {
                RuntimeDemo.SMORES_DRIVER_TO_SNAKE,
                RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE,
                RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT,
                RuntimeDemo.MBLOCKS_TWELVE_MODULE_LINE,
            }:
                assert plan is not None
                if demo is RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE:
                    report_status(
                        "Running smores_physical_driver_to_snake: "
                        f"{plan.name} with {len(plan.module_ids)} modules"
                    )
                else:
                    report_status(f"Running {plan.name} with {len(plan.module_ids)} modules")
            elif demo is RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT:
                assert momentum_config is not None
                report_status(f"Running {momentum_config.plan_name} with 2 modules")
            elif demo in {
                RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE,
                RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE,
                RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE,
            }:
                report_status(
                    f"Running {scenario.status.plan_name} with {len(scene.instance_ids)} modules"
                )
            elif isinstance(scenario, RuntimePlanningScenario):
                report_status(f"Running {demo.value} with generated routes and online scheduling")
            else:
                assert fixed_local is not None and moving_local is not None
                report_status(f"Running {module_type}: {fixed_local} ↔ {moving_local}")
            return cls(
                config=config,
                session=session,
                scenario=scenario,
                recipe=recipe,
                module_type=module_type,
                fixed_connector=fixed_local,
                moving_connector=moving_local,
            )
        except Exception:
            try:
                session.shutdown()
            except Exception:
                _LOGGER.exception("Backend cleanup after failed inspector setup also failed")
            raise

    @property
    def step_count(self) -> int:
        """Return the configured number of fixed-duration scenario steps."""
        return math.ceil(self.config.duration_s / self.config.dt_s)

    @property
    def execution_finished(self) -> bool:
        """Return whether the scenario has reported a terminal result.

        Returns:
            True for complete or failed scenario status, independent of whether
            the native viewer remains open for inspection.

        Raises:
            RuntimeScriptError: A selected script cannot provide its live status.
        """
        try:
            return self.scenario.status.phase.value in {"complete", "failed"}
        except (Exception, SystemExit) as error:
            if self.config.script_path is None:
                raise
            raise RuntimeScriptError(
                f"Runtime script '{self.config.script_path}' status failed: {error}"
            ) from error

    @property
    def event_cursor(self) -> int:
        """Return the next canonical event sequence that a frame will publish."""
        return self._event_cursor

    @property
    def closed(self) -> bool:
        """Return whether backend shutdown has been requested."""
        return self._closed

    def step(self) -> tuple[Event, ...]:
        """Advance one configured physics/scenario step.

        Returns:
            Canonical lifecycle events returned by the scenario's step.

        Raises:
            RuntimeError: The runner has already shut down.
            RuntimeScriptError: A custom script step fails or returns values
                outside the tuple-of-events protocol; includes the source path.
        """
        self._require_open()
        try:
            events = cast(Callable[[], object], self.scenario.step)()
            if self._script is not None and (
                not isinstance(events, tuple)
                or not all(isinstance(event, Event) for event in cast(tuple[object, ...], events))
            ):
                raise RuntimeScriptError("step() must return a tuple of canonical Event values.")
            return cast(tuple[Event, ...], events)
        except (Exception, SystemExit) as error:
            if self.config.script_path is None:
                raise
            raise RuntimeScriptError(
                f"Runtime script '{self.config.script_path}' step failed: {error}"
            ) from error

    def frame(self) -> RuntimeInspectorFrame:
        """Build one immutable frame and atomically advance its event cursor.

        Returns:
            Measured model view, metrics, lossless event delta, and scenario
            status from the same exclusively owned runtime session.

        Raises:
            RuntimeError: The runner has already shut down.
            RuntimeScriptError: A selected script cannot provide status or
                planning data suitable for a frame; includes its source path.
        """
        self._require_open()
        try:
            return self._build_frame()
        except (Exception, SystemExit) as error:
            if self.config.script_path is None:
                raise
            raise RuntimeScriptError(
                f"Runtime script '{self.config.script_path}' frame failed: {error}"
            ) from error

    def _build_frame(self) -> RuntimeInspectorFrame:
        """Project the current session and optional planner through its recipe."""
        snapshot = (
            self.scenario.planning_snapshot
            if isinstance(self.scenario, RuntimePlanningScenario)
            else None
        )
        recipe = self.recipe
        if isinstance(snapshot, LatticePlanningSnapshot) and recipe.builder == "cubic_lattice":
            # This demo explicitly uses an assembly-relative lattice. The pack
            # recipe remains unchanged; only this generated runtime view follows it.
            recipe = recipe.model_copy(
                update={
                    "configuration": {
                        **recipe.configuration,
                        "origin_world_m": list(snapshot.origin_world_m),
                        "orientation_world_wxyz": list(
                            quat_from_rpy((0.0, 0.0, snapshot.frame_yaw_rad))
                        ),
                        "position_tolerance_m": 0.003,
                    }
                }
            )
        frame = build_runtime_inspector_frame(
            self.session,
            recipe,
            self._factory,
            event_cursor=self._event_cursor,
            scenario_status=self.scenario.status,
            planning=snapshot if isinstance(snapshot, PlanningSnapshot) else None,
            lattice_planning=snapshot if isinstance(snapshot, LatticePlanningSnapshot) else None,
        )
        self._event_cursor = frame.next_event_sequence
        return frame

    def shutdown(self) -> None:
        """Release the backend once and discard this run's imported script module."""
        if self._closed:
            return
        self._closed = True
        try:
            self.session.shutdown()
        finally:
            if self._script is not None:
                self._script.close()

    def _require_open(self) -> None:
        if self._closed:
            raise RuntimeError("Runtime Inspector runner is shut down")


def validate_runtime_inspector_config(config: RuntimeInspectorConfig) -> None:
    """Validate execution fields without interpreting presentation mode.

    Args:
        config: Literal launch request in canonical SI units. Demo-specific
            restrictions are checked before general numeric constraints. With a
            script_path, only its local file path, numeric settings, and world
            capabilities are checked; the script is never imported here.

    Raises:
        RuntimeInspectorSetupError: The backend, paired connector selection,
            demonstration settings, or numeric execution fields are invalid.
    """
    if not config.backend.strip():
        raise RuntimeInspectorSetupError("backend must not be empty")
    if config.script_path is not None:
        try:
            validate_script_path(config.script_path)
            capabilities = backend_capabilities(config.backend)
        except (RuntimeScriptError, BackendError) as error:
            raise RuntimeInspectorSetupError(str(error)) from error
        _validate_runtime_numeric_fields(config)
        problems = capabilities.world_support_problems(runtime_world_settings(config))
        if problems:
            raise RuntimeInspectorSetupError("; ".join(problems))
        return
    if (config.fixed_connector is None) != (config.moving_connector is None):
        raise RuntimeInspectorSetupError(
            "fixed_connector and moving_connector must be supplied together"
        )
    demo = _resolve_demo(config.demo)
    _require_demo_capabilities(demo, config.backend)
    if demo in FREESN_DEMOS:
        if config.gravity or config.ground or config.height_m != 0.0:
            raise RuntimeInspectorSetupError(
                "FreeSN demos require zero gravity, no ground, and height_m=0."
            )
        if config.dt_s > 0.001:
            raise RuntimeInspectorSetupError("FreeSN struts require dt_s no greater than 0.001 s.")
        if (
            config.fixed_connector is not None
            or config.moving_connector is not None
            or config.undock_at_s is not None
            or config.connector_gap_m is not None
            or config.orientation_rad != 0.0
        ):
            raise RuntimeInspectorSetupError(
                "FreeSN demos define their own connector placements and releases."
            )
    elif demo is RuntimeDemo.SMORES_DRIVER_TO_SNAKE:
        _validate_scripted_smores_config(config)
    elif demo in {
        RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT,
        RuntimeDemo.MBLOCKS_TWELVE_MODULE_LINE,
        RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE,
    }:
        _validate_kinematic_mblocks_config(config, demo)
    elif demo is RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT:
        _validate_momentum_mblocks_config(config, demo)
    elif demo in {
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE,
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW,
    }:
        _validate_physical_mblocks_config(config, demo)
    elif demo is RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK:
        _validate_smores_pair_config(config, demo)
    elif demo in {
        RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE,
        RuntimeDemo.SMORES_ONLINE_ASSEMBLY,
        RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE,
    }:
        _validate_smores_routes_config(config, demo)
    _validate_runtime_numeric_fields(config)


def _validate_scripted_smores_config(config: RuntimeInspectorConfig) -> None:
    """Check the scripted SMORES route owns connector actions and staging.

    Args:
        config: Literal launch request in canonical SI units.

    Raises:
        RuntimeInspectorSetupError: A scenario-owned setting is overridden or
            its backend, ground support, or timestep requirements are unmet.
    """
    if config.fixed_connector is not None or config.moving_connector is not None:
        raise RuntimeInspectorSetupError(
            "smores_driver_to_snake defines its connector actions; do not supply "
            "fixed_connector or moving_connector"
        )
    if config.undock_at_s is not None:
        raise RuntimeInspectorSetupError(
            "smores_driver_to_snake defines its own releases; do not supply undock_at_s"
        )
    if config.orientation_rad != 0.0:
        raise RuntimeInspectorSetupError(
            "smores_driver_to_snake uses the paper's nominal orientations; "
            "orientation_rad must be zero"
        )
    if config.gravity or config.ground:
        raise RuntimeInspectorSetupError(
            "smores_driver_to_snake currently requires gravity and ground disabled; "
            "the scripted topology demo does not yet model supported locomotion"
        )


def _validate_kinematic_mblocks_config(config: RuntimeInspectorConfig, demo: RuntimeDemo) -> None:
    """Check kinematic M-Blocks routes own their geometry without dynamics.

    Args:
        config: Literal launch request in canonical SI units.
        demo: Resolved demonstration whose settings are being checked.

    Raises:
        RuntimeInspectorSetupError: A scenario-owned setting is overridden or
            its backend, ground support, or timestep requirements are unmet.
    """
    demo_name = demo.value
    if config.fixed_connector is not None or config.moving_connector is not None:
        raise RuntimeInspectorSetupError(
            f"{demo_name} defines its connector actions; do not supply fixed_connector "
            "or moving_connector"
        )
    if config.undock_at_s is not None:
        raise RuntimeInspectorSetupError(
            f"{demo_name} defines its own releases; do not supply undock_at_s"
        )
    if config.connector_gap_m is not None:
        raise RuntimeInspectorSetupError(
            f"{demo_name} defines exact edge-pivot routes; leave connector_gap_m unspecified"
        )
    if config.retract_m_s is not None:
        raise RuntimeInspectorSetupError(
            f"{demo_name} defines exact edge-pivot routes; leave retract_m_s unspecified"
        )
    if config.orientation_rad != 0.0:
        raise RuntimeInspectorSetupError(
            f"{demo_name} defines its face orientations; orientation_rad must be zero"
        )
    if config.gravity or config.ground:
        raise RuntimeInspectorSetupError(
            f"{demo_name} is explicitly kinematic and requires gravity and ground disabled"
        )


def _validate_momentum_mblocks_config(config: RuntimeInspectorConfig, demo: RuntimeDemo) -> None:
    """Check the momentum pivot owns transitions and has supported dynamics.

    Args:
        config: Literal launch request in canonical SI units.
        demo: Resolved demonstration whose settings are being checked.

    Raises:
        RuntimeInspectorSetupError: A scenario-owned setting is overridden or
            its backend, ground support, or timestep requirements are unmet.
    """
    if config.fixed_connector is not None or config.moving_connector is not None:
        raise RuntimeInspectorSetupError(
            "mblocks_momentum_pivot defines its face and edge connector transitions; "
            "do not supply fixed_connector or moving_connector"
        )
    if config.undock_at_s is not None:
        raise RuntimeInspectorSetupError(
            "mblocks_momentum_pivot controls its own releases; do not supply undock_at_s"
        )
    if config.connector_gap_m is not None:
        raise RuntimeInspectorSetupError(
            "mblocks_momentum_pivot defines its initial face-connected scene; leave "
            "connector_gap_m unspecified"
        )
    if config.retract_m_s is not None:
        raise RuntimeInspectorSetupError(
            "mblocks_momentum_pivot is flywheel-driven; leave retract_m_s unspecified"
        )
    if config.orientation_rad != 0.0:
        raise RuntimeInspectorSetupError(
            "mblocks_momentum_pivot defines its cube orientation; orientation_rad must be zero"
        )
    _validate_mblocks_ground_dynamics(config, demo)


def _validate_physical_mblocks_config(config: RuntimeInspectorConfig, demo: RuntimeDemo) -> None:
    """Check physical M-Blocks sequences own transitions and staging.

    Args:
        config: Literal launch request in canonical SI units.
        demo: Resolved demonstration whose settings are being checked.

    Raises:
        RuntimeInspectorSetupError: A scenario-owned setting is overridden or
            its backend, ground support, or timestep requirements are unmet.
    """
    demo_name = demo.value
    if config.fixed_connector is not None or config.moving_connector is not None:
        raise RuntimeInspectorSetupError(
            f"{demo_name} defines its connector transitions; "
            "do not supply fixed_connector or moving_connector"
        )
    if config.undock_at_s is not None:
        raise RuntimeInspectorSetupError(
            f"{demo_name} controls its own releases; do not supply undock_at_s"
        )
    if config.connector_gap_m is not None:
        raise RuntimeInspectorSetupError(
            f"{demo_name} defines its initial scene; leave connector_gap_m unspecified"
        )
    if config.retract_m_s is not None:
        raise RuntimeInspectorSetupError(
            f"{demo_name} is flywheel-driven; leave retract_m_s unspecified"
        )
    if config.orientation_rad != 0.0:
        raise RuntimeInspectorSetupError(
            f"{demo_name} defines its cube orientations; orientation_rad must be zero"
        )
    _validate_mblocks_ground_dynamics(config, demo)


def _validate_smores_pair_config(config: RuntimeInspectorConfig, demo: RuntimeDemo) -> None:
    """Check the authored SMORES pair owns contacts and release timing.

    Args:
        config: Literal launch request in canonical SI units.
        demo: Resolved demonstration whose settings are being checked.

    Raises:
        RuntimeInspectorSetupError: A scenario-owned setting is overridden or
            its backend, ground support, or timestep requirements are unmet.
    """
    if config.fixed_connector is not None or config.moving_connector is not None:
        raise RuntimeInspectorSetupError(
            "smores_diff_drive_dock_undock uses fixed bottom and moving pan; "
            "do not supply fixed_connector or moving_connector"
        )
    if config.undock_at_s is not None:
        raise RuntimeInspectorSetupError(
            "smores_diff_drive_dock_undock performs its own post-contact release; "
            "do not supply undock_at_s"
        )
    if config.orientation_rad != 0.0:
        raise RuntimeInspectorSetupError(
            "smores_diff_drive_dock_undock keeps both modules upright; orientation_rad must be zero"
        )
    _validate_smores_ground_dynamics(config, demo)
    if config.retract_m_s == 0.0:
        raise RuntimeInspectorSetupError(
            "smores_diff_drive_dock_undock requires a positive retract_m_s"
        )


def _validate_smores_routes_config(config: RuntimeInspectorConfig, demo: RuntimeDemo) -> None:
    """Check wheel-driven SMORES routes own their initial scene and actions.

    Args:
        config: Literal launch request in canonical SI units.
        demo: Resolved demonstration whose settings are being checked.

    Raises:
        RuntimeInspectorSetupError: A scenario-owned setting is overridden or
            its backend, ground support, or timestep requirements are unmet.
    """
    if config.fixed_connector is not None or config.moving_connector is not None:
        raise RuntimeInspectorSetupError(
            f"{demo.value} defines its connector actions; do not "
            "supply fixed_connector or moving_connector"
        )
    if config.undock_at_s is not None:
        raise RuntimeInspectorSetupError(
            f"{demo.value} defines its own releases; do not supply undock_at_s"
        )
    if config.connector_gap_m is not None:
        raise RuntimeInspectorSetupError(
            f"{demo.value} defines its initial seven-module "
            "staging; leave connector_gap_m unspecified"
        )
    if config.retract_m_s is not None:
        raise RuntimeInspectorSetupError(
            f"{demo.value} defines its wheel-driven routes; leave retract_m_s unspecified"
        )
    if config.orientation_rad != 0.0:
        raise RuntimeInspectorSetupError(
            f"{demo.value} keeps the staged modules upright; orientation_rad must be zero"
        )
    _validate_smores_ground_dynamics(config, demo)


def _validate_mblocks_ground_dynamics(config: RuntimeInspectorConfig, demo: RuntimeDemo) -> None:
    """Check ground support and the flywheel timestep for physical M-Blocks.

    Args:
        config: Literal launch request in canonical SI units.
        demo: Resolved physical M-Blocks demonstration.

    Raises:
        RuntimeInspectorSetupError: Ground support, root height in metres, or
            the maximum solver timestep in seconds is unsupported.
    """
    if not config.gravity or not config.ground:
        raise RuntimeInspectorSetupError(
            f"{demo.value} requires gravity and the ground plane; enable both options"
        )
    if config.height_m < 0.025:
        cube = "support cube" if demo is RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT else "lowest cube"
        raise RuntimeInspectorSetupError(
            f"{demo.value} requires height_m >= 0.025 so the {cube} starts on or above the ground"
        )
    if config.dt_s > MAX_MOMENTUM_TIMESTEP_S:
        impulse = (
            "the flywheel brake impulse"
            if demo is RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT
            else "its flywheel brake impulses"
        )
        raise RuntimeInspectorSetupError(
            f"{demo.value} requires dt_s <= {MAX_MOMENTUM_TIMESTEP_S:g} for {impulse}"
        )


def _validate_smores_ground_dynamics(config: RuntimeInspectorConfig, demo: RuntimeDemo) -> None:
    """Check the ground, tire clearance and contact timestep for SMORES.

    Args:
        config: Literal launch request in canonical SI units.
        demo: Resolved physical SMORES demonstration.

    Raises:
        RuntimeInspectorSetupError: Ground support, root height in metres, or
            the maximum solver timestep in seconds is unsupported.
    """
    if not config.gravity or not config.ground:
        raise RuntimeInspectorSetupError(
            f"{demo.value} requires gravity and the ground plane; enable both options"
        )
    if config.height_m < 0.04:
        raise RuntimeInspectorSetupError(
            f"{demo.value} requires height_m >= 0.04 so the tires start above the ground"
        )
    if config.dt_s > MAX_PHYSICAL_TIMESTEP_S:
        raise RuntimeInspectorSetupError(
            f"{demo.value} requires dt_s <= "
            f"{MAX_PHYSICAL_TIMESTEP_S:g} for the tuned contact/controller model"
        )


def _validate_runtime_numeric_fields(config: RuntimeInspectorConfig) -> None:
    """Check finite SI launch values in their established diagnostic order.

    Args:
        config: Literal launch request with optional gap, retract and release.

    Raises:
        RuntimeInspectorSetupError: A required value is non-finite or violates
            its positivity constraint. The underlying ValueError is chained.
    """
    try:
        if config.connector_gap_m is not None:
            require_finite_nonnegative(config.connector_gap_m, "connector_gap_m")
        require_finite(config.orientation_rad, "orientation_rad")
        require_finite_positive(config.approach_m_s, "approach_m_s")
        require_finite_positive(config.duration_s, "duration_s")
        require_finite_positive(config.dt_s, "dt_s")
        require_finite(config.height_m, "height_m")
        require_finite_positive(config.publish_hz, "publish_hz")
        require_finite_positive(config.real_time_factor, "real_time_factor")
        if config.retract_m_s is not None:
            require_finite_nonnegative(config.retract_m_s, "retract_m_s")
        if config.undock_at_s is not None:
            require_finite_nonnegative(config.undock_at_s, "undock_at_s")
    except ValueError as error:
        raise RuntimeInspectorSetupError(str(error)) from error


def resolve_runtime_module_type(pack: RobotPack, requested: str | None) -> str:
    """Resolve the module type instantiated by the selected demonstration."""
    module_types = pack.hardware_catalog.module_types
    if requested is not None:
        if requested not in module_types:
            available = ", ".join(module_types) or "none"
            raise RuntimeInspectorSetupError(
                f"unknown module type '{requested}'; available: {available}"
            )
        return requested
    if len(module_types) == 1:
        return next(iter(module_types))
    available = ", ".join(module_types) or "none"
    raise RuntimeInspectorSetupError(
        "module_type is required when a Robot Pack defines multiple module types; "
        f"available: {available}"
    )


def resolve_runtime_connector_pair(
    pack: RobotPack,
    module_type_id: str,
    fixed: str | None,
    moving: str | None,
) -> tuple[str, str]:
    """Resolve explicit local connectors or the first self-compatible one."""
    module = pack.hardware_catalog.module_types[module_type_id]
    connector_ids = tuple(connector.id for connector in module.connectors)
    if fixed is not None and moving is not None:
        missing = tuple(
            identifier for identifier in (fixed, moving) if identifier not in connector_ids
        )
        if missing:
            available = ", ".join(connector_ids) or "none"
            raise RuntimeInspectorSetupError(
                f"module type '{module_type_id}' has no connector(s) "
                f"{', '.join(missing)}; available: {available}"
            )
        return fixed, moving

    if not connector_ids:
        raise RuntimeInspectorSetupError(
            f"module type '{module_type_id}' has no connectors; add connectors in Studio"
        )
    connector_types = pack.hardware_catalog.connector_types
    for connector in module.connectors:
        connector_type = connector_types.get(connector.connector_type)
        if (
            connector_type is not None
            and evaluate_compatibility(connector_type, connector_type).compatible
        ):
            return connector.id, connector.id
    raise RuntimeInspectorSetupError(
        f"module type '{module_type_id}' has no connector whose type is self-compatible; "
        "specify both fixed_connector and moving_connector explicitly"
    )


def resolve_runtime_recipe(pack: RobotPack, requested: str | None) -> ModelViewSpec:
    """Resolve an explicit recipe or the pack's first default runtime recipe."""
    recipes = pack.manifest.model_views
    if requested is not None:
        recipe = next((candidate for candidate in recipes if candidate.id == requested), None)
        if recipe is None:
            available = ", ".join(candidate.id for candidate in recipes) or "none"
            raise RuntimeInspectorSetupError(
                f"unknown model-view recipe '{requested}'; available: {available}"
            )
        if ModelViewMode.RUNTIME not in recipe.modes:
            raise RuntimeInspectorSetupError(
                f"model-view recipe '{requested}' is not enabled for runtime use"
            )
        return recipe

    recipe = next(
        (
            candidate
            for candidate in recipes
            if candidate.default and ModelViewMode.RUNTIME in candidate.modes
        ),
        None,
    )
    if recipe is None:
        raise RuntimeInspectorSetupError(
            "Robot Pack has no default runtime model-view recipe; mark one as default "
            "in Studio or supply view_id"
        )
    return recipe


def runtime_frame_signature(frame: RuntimeInspectorFrame) -> object:
    """Return fields that determine whether a final frame adds information."""
    source = frame.view.source
    return (
        source.sample_sequence,
        source.topology_revision,
        source.docking_revision,
        source.event_revision,
        frame.next_event_sequence,
        frame.scenario,
        frame.planning,
        frame.lattice_planning,
    )


def _require_demo_capabilities(demo: RuntimeDemo | None, backend: str) -> None:
    """Refuse a demo whose backend lacks a capability it needs."""
    try:
        problems = demo_backend_problems(demo, backend)
    except BackendError as error:
        raise RuntimeInspectorSetupError(str(error)) from error
    if problems and demo is not None:
        raise RuntimeInspectorSetupError(describe_backend_problems(demo, backend, problems))


def runtime_world_settings(config: RuntimeInspectorConfig) -> WorldSettings:
    """Return backend-neutral physical world settings for one launch.

    Args:
        config: Inspector launch settings with gravity/ground switches and an SI
            physics timestep. This function does not create a backend or viewer.

    Returns:
        Immutable scene settings with gravity in world m/s², a ground flag, and
        timestep in simulation seconds.
    """
    return WorldSettings(
        gravity_m_s2=(0.0, 0.0, -9.81) if config.gravity else (0.0, 0.0, 0.0),
        ground=config.ground,
        timestep_s=config.dt_s,
    )


def _create_script_runner(
    runner_type: type[RuntimeInspectorRunner],
    loaded: LoadedRobotPack,
    config: RuntimeInspectorConfig,
    report_status: StatusCallback,
    backend_adapter: BackendAdapter | None,
) -> RuntimeInspectorRunner:
    """Create a custom run in this execution owner, with failure cleanup."""
    assert config.script_path is not None
    recipe = resolve_runtime_recipe(loaded.pack, config.view_id)
    report_status(f"Loading runtime script {config.script_path}…")
    script = load_runtime_script(config.script_path)
    session: RuntimeSession | None = None
    try:
        scene = script.build_scene(loaded.pack, config)
        report_status(f"Starting {config.backend} backend…")
        session = _create_session(loaded, scene, config, backend_adapter=backend_adapter)
        scenario = script.build_scenario(session, config)
        report_status(f"Running runtime script {config.script_path.name}")
        return runner_type(
            config=config,
            session=session,
            scenario=scenario,
            recipe=recipe,
            module_type=scene.placements[0].module_type_id,
            fixed_connector=None,
            moving_connector=None,
            _script=script,
        )
    except BaseException:
        if session is not None:
            try:
                session.shutdown()
            except Exception:
                _LOGGER.exception("Backend cleanup after failed script setup also failed")
        script.close()
        raise


def _create_session(
    loaded: LoadedRobotPack,
    scene: SceneSpec,
    config: RuntimeInspectorConfig,
    *,
    backend_adapter: BackendAdapter | None = None,
) -> RuntimeSession:
    if backend_adapter is not None and backend_adapter.capabilities().name != config.backend:
        raise RuntimeInspectorSetupError(
            f"The injected backend adapter must match the configured backend '{config.backend}'."
        )
    if config.backend == "isaacsim" and backend_adapter is None:
        raise RuntimeInspectorSetupError(
            "Isaac Sim requires a backend adapter supplied by its dedicated host; "
            "launch through Studio or the Runtime Inspector process."
        )
    demo = None if config.script_path is not None else _resolve_demo(config.demo)
    settings = runtime_world_settings(config)
    scene = scene.with_world(
        replace(
            scene.world,
            gravity_m_s2=settings.gravity_m_s2,
            ground=settings.ground,
            timestep_s=settings.timestep_s,
        )
    )
    budget = DEMO_CONNECTION_BUDGETS.get(demo) if demo is not None else None
    if budget is not None:
        scene = scene.with_connection_budget(budget)
    try:
        capabilities = (
            backend_adapter.capabilities()
            if backend_adapter is not None
            else backend_capabilities(config.backend)
        )
    except BackendError as error:
        raise RuntimeInspectorSetupError(str(error)) from error
    problems = capabilities.world_support_problems(scene.world)
    if problems:
        raise RuntimeInspectorSetupError("; ".join(problems))
    adapter = (
        backend_adapter
        if backend_adapter is not None
        else create_backend(config.backend, **engine_tuning(demo, config.backend))
    )
    try:
        return RuntimeSession.create(loaded, scene, adapter)
    except Exception:
        try:
            adapter.shutdown()
        except Exception:
            _LOGGER.exception("Backend cleanup after failed session creation also failed")
        raise


def _ignore_status(message: str) -> None:
    del message


def _load_demo_config(module_name: str) -> ModuleType:
    """Import a built-in configuration without executing source-tree examples."""
    try:
        return import_module(module_name)
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not load packaged demonstration configuration '{module_name}': {error}. "
            "Reinstall ModSim if its demonstration modules are missing or damaged."
        ) from error


def _load_smores_example_plan() -> ReconfigurationPlan:
    scenario_module = _SMORES_EXAMPLE_SCENARIO
    module = _load_demo_config(scenario_module)
    build_plan = getattr(module, "build_plan", None)
    if not callable(build_plan):
        raise RuntimeInspectorSetupError(
            f"SMORES scenario '{scenario_module}' does not define build_plan()"
        )
    try:
        plan = build_plan()
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not build SMORES scenario '{scenario_module}': {error}"
        ) from error
    if not isinstance(plan, ReconfigurationPlan):
        raise RuntimeInspectorSetupError(
            f"SMORES scenario '{scenario_module}' returned an invalid plan"
        )
    return plan


def _load_mblocks_kinematic_pivot_example() -> tuple[
    ReconfigurationPlan, tuple[KinematicPivotRoute, ...]
]:
    """Load the packaged five-module M-Blocks kinematic example."""
    scenario_module = _MBLOCKS_KINEMATIC_PIVOT_SCENARIO
    module = _load_demo_config(scenario_module)
    build_plan = getattr(module, "build_plan", None)
    build_routes = getattr(module, "build_routes", None)
    if not callable(build_plan) or not callable(build_routes):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' must define build_plan() and build_routes()"
        )
    try:
        plan = cast(Callable[[], object], build_plan)()
        route_result = cast(Callable[[], object], build_routes)()
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not build M-Blocks scenario '{scenario_module}': {error}"
        ) from error
    if not isinstance(route_result, tuple):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' returned invalid routes"
        )
    route_values = cast(tuple[object, ...], route_result)
    if not isinstance(plan, ReconfigurationPlan) or not all(
        isinstance(route, KinematicPivotRoute) for route in route_values
    ):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' returned an invalid plan or routes"
        )
    return plan, cast(tuple[KinematicPivotRoute, ...], route_values)


def _load_mblocks_twelve_module_line_example() -> tuple[
    ReconfigurationPlan, tuple[KinematicPivotRoute, ...]
]:
    """Load the packaged twelve-module M-Blocks line benchmark."""
    scenario_module = _MBLOCKS_TWELVE_MODULE_LINE_SCENARIO
    module = _load_demo_config(scenario_module)
    build_plan = getattr(module, "build_plan", None)
    build_routes = getattr(module, "build_routes", None)
    if not callable(build_plan) or not callable(build_routes):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' must define build_plan() and build_routes()"
        )
    try:
        plan = cast(Callable[[], object], build_plan)()
        route_result = cast(Callable[[], object], build_routes)()
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not build M-Blocks twelve-module scenario '{scenario_module}': {error}"
        ) from error
    if not isinstance(route_result, tuple):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' returned invalid routes"
        )
    route_values = cast(tuple[object, ...], route_result)
    if not isinstance(plan, ReconfigurationPlan) or not all(
        isinstance(route, KinematicPivotRoute) for route in route_values
    ):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' returned an invalid plan or routes"
        )
    return plan, cast(tuple[KinematicPivotRoute, ...], route_values)


def _load_mblocks_momentum_pivot_example(
    config: RuntimeInspectorConfig,
) -> tuple[SceneSpec, MomentumPivotConfig]:
    """Load and parameterize the packaged physical M-Blocks pivot."""
    scenario_module = _MBLOCKS_MOMENTUM_PIVOT_SCENARIO
    module = _load_demo_config(scenario_module)
    build_scene = getattr(module, "build_scene", None)
    build_config = getattr(module, "build_config", None)
    if not callable(build_scene) or not callable(build_config):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' must define build_scene() and build_config()"
        )
    try:
        scene = cast(Callable[[], object], build_scene)()
        momentum_config = cast(Callable[[], object], build_config)()
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not build M-Blocks momentum-pivot scenario '{scenario_module}': {error}"
        ) from error
    if not isinstance(scene, SceneSpec) or not isinstance(momentum_config, MomentumPivotConfig):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' returned an invalid scene or configuration"
        )

    minimum_center_height = min(placement.pose.translation[2] for placement in scene.placements)
    height_offset = config.height_m - minimum_center_height
    if abs(height_offset) > 1e-12:
        scene = SceneSpec.of(
            replace(
                placement,
                pose=Transform.from_translation((0.0, 0.0, height_offset)).compose(placement.pose),
            )
            for placement in scene.placements
        )
    return scene, replace(momentum_config, dt_s=config.dt_s)


def _load_mblocks_physical_twelve_module_example(
    config: RuntimeInspectorConfig,
) -> tuple[SceneSpec, RuntimeScenarioBuilder]:
    """Load the packaged physical twelve-module M-Blocks example."""
    scenario_module = _MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE_SCENARIO
    module = _load_demo_config(scenario_module)
    build_scene = getattr(module, "build_scene", None)
    build_scenario = getattr(module, "build_scenario", None)
    if not callable(build_scene) or not callable(build_scenario):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' must define build_scene() and "
            "build_scenario(session, *, dt_s)"
        )
    try:
        scene = cast(Callable[[], object], build_scene)()
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not build M-Blocks physical twelve-module scene '{scenario_module}': {error}"
        ) from error
    if not isinstance(scene, SceneSpec):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' returned an invalid scene"
        )

    minimum_center_height = min(placement.pose.translation[2] for placement in scene.placements)
    height_offset = config.height_m - minimum_center_height
    if abs(height_offset) > 1e-12:
        scene = SceneSpec.of(
            replace(
                placement,
                pose=Transform.from_translation((0.0, 0.0, height_offset)).compose(placement.pose),
            )
            for placement in scene.placements
        )

    def scenario_builder(session: RuntimeSession) -> RuntimeScenario:
        try:
            scenario = build_scenario(session, dt_s=config.dt_s)
        except Exception as error:
            raise RuntimeInspectorSetupError(
                f"Could not build M-Blocks physical twelve-module scenario "
                f"'{scenario_module}': {error}"
            ) from error
        if not isinstance(getattr(scenario, "status", None), ReconfigurationStatus) or not callable(
            getattr(scenario, "step", None)
        ):
            raise RuntimeInspectorSetupError(
                f"M-Blocks scenario '{scenario_module}' returned an invalid runtime scenario"
            )
        return cast(RuntimeScenario, scenario)

    return scene, scenario_builder


def _load_mblocks_staircase_example(
    config: RuntimeInspectorConfig,
    *,
    physical: bool,
) -> tuple[SceneSpec, RuntimeScenarioBuilder]:
    """Load either executor for the shared twelve-module staircase route."""
    scenario_module = _MBLOCKS_TWELVE_MODULE_STAIRCASE_SCENARIO
    module = _load_demo_config(scenario_module)
    build_scene = getattr(module, "build_scene", None)
    builder_name = "build_physical_scenario" if physical else "build_kinematic_scenario"
    build_scenario = getattr(module, builder_name, None)
    if not callable(build_scene) or not callable(build_scenario):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' must define build_scene() and "
            f"{builder_name}(session, *, dt_s)"
        )
    try:
        scene = cast(Callable[[], object], build_scene)()
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not build M-Blocks staircase scene '{scenario_module}': {error}"
        ) from error
    if not isinstance(scene, SceneSpec):
        raise RuntimeInspectorSetupError(
            f"M-Blocks scenario '{scenario_module}' returned an invalid scene"
        )

    minimum_center_height = min(placement.pose.translation[2] for placement in scene.placements)
    height_offset = config.height_m - minimum_center_height
    if abs(height_offset) > 1e-12:
        scene = SceneSpec.of(
            replace(
                placement,
                pose=Transform.from_translation((0.0, 0.0, height_offset)).compose(placement.pose),
            )
            for placement in scene.placements
        )
    timed_builder = cast(_TimedScenarioBuilder, build_scenario)

    def scenario_builder(session: RuntimeSession) -> RuntimeScenario:
        try:
            scenario = timed_builder(session, dt_s=config.dt_s)
        except Exception as error:
            mode = "physical" if physical else "kinematic"
            raise RuntimeInspectorSetupError(
                f"Could not build {mode} M-Blocks staircase scenario '{scenario_module}': {error}"
            ) from error
        if not isinstance(getattr(scenario, "status", None), ReconfigurationStatus) or not callable(
            getattr(scenario, "step", None)
        ):
            raise RuntimeInspectorSetupError(
                f"M-Blocks scenario '{scenario_module}' returned an invalid runtime scenario"
            )
        return cast(RuntimeScenario, scenario)

    return scene, scenario_builder


def _load_smores_physics_config(
    fixed_module: ModuleInstanceId,
    moving_module: ModuleInstanceId,
    config: RuntimeInspectorConfig,
) -> DifferentialDriveDockingConfig:
    """Load the packaged SMORES-EP dynamics configuration."""
    scenario_module = _SMORES_PHYSICS_SCENARIO
    module = _load_demo_config(scenario_module)
    build_config = getattr(module, "build_config", None)
    if not callable(build_config):
        raise RuntimeInspectorSetupError(
            f"SMORES differential-drive scenario '{scenario_module}' does not define build_config()"
        )
    try:
        physical_config = build_config(
            fixed_module,
            moving_module,
            dt_s=config.dt_s,
            initial_gap_m=_resolved_connector_gap_m(config),
            approach_speed_m_s=config.approach_m_s,
            retract_speed_m_s=(
                config.approach_m_s if config.retract_m_s is None else config.retract_m_s
            ),
        )
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not build SMORES differential-drive scenario '{scenario_module}': {error}"
        ) from error
    if not isinstance(physical_config, DifferentialDriveDockingConfig):
        raise RuntimeInspectorSetupError(
            f"SMORES differential-drive scenario '{scenario_module}' returned invalid configuration"
        )
    return physical_config


def _resolved_connector_gap_m(config: RuntimeInspectorConfig) -> float:
    """Return the pair-demo staging default when the option was omitted."""
    return _DEFAULT_CONNECTOR_GAP_M if config.connector_gap_m is None else config.connector_gap_m


def _load_smores_physical_reconfiguration_config(
    config: RuntimeInspectorConfig,
) -> DifferentialDriveReconfigurationConfig:
    """Load the packaged physical Driver-to-Snake configuration."""
    scenario_module = _SMORES_PHYSICAL_RECONFIGURATION_SCENARIO
    module = _load_demo_config(scenario_module)
    build_config = getattr(module, "build_config", None)
    if not callable(build_config):
        raise RuntimeInspectorSetupError(
            "smores_physical_driver_to_snake scenario "
            f"'{scenario_module}' does not define build_config()"
        )
    try:
        physical_config = build_config(
            dt_s=config.dt_s,
            navigation_speed_m_s=config.approach_m_s,
            approach_speed_m_s=config.approach_m_s,
        )
    except Exception as error:
        raise RuntimeInspectorSetupError(
            f"Could not build smores_physical_driver_to_snake scenario '{scenario_module}': {error}"
        ) from error
    if not isinstance(physical_config, DifferentialDriveReconfigurationConfig):
        raise RuntimeInspectorSetupError(
            "smores_physical_driver_to_snake scenario "
            f"'{scenario_module}' returned invalid configuration"
        )
    return physical_config


def _resolve_demo(value: RuntimeDemo | str) -> RuntimeDemo:
    try:
        return RuntimeDemo(value)
    except ValueError as error:
        choices = ", ".join(item.value for item in RuntimeDemo)
        raise RuntimeInspectorSetupError(
            f"unknown runtime demo '{value}'; available: {choices}"
        ) from error


__all__ = [
    "RuntimeInspectorConfig",
    "RuntimeInspectorRunner",
    "RuntimeInspectorSetupError",
    "resolve_runtime_connector_pair",
    "resolve_runtime_module_type",
    "resolve_runtime_recipe",
    "runtime_frame_signature",
    "validate_runtime_inspector_config",
]
