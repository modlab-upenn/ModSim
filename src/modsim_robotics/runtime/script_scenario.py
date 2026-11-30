"""Load explicitly started project scripts inside their owning runtime.

A script defines ``build_scene(pack, config)`` and
``build_scenario(session, config)``. Discovery and launch preflight inspect only
its path; importing this module never imports a project script or simulator.
"""

from __future__ import annotations

import sys
from collections.abc import Callable
from dataclasses import dataclass
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import ModuleType
from typing import TYPE_CHECKING, cast
from uuid import uuid4

from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.robot_packs import RobotPack
from modsim_robotics.runtime.reconfiguration import ReconfigurationStatus
from modsim_robotics.runtime.session import RuntimeSession

if TYPE_CHECKING:
    from modsim_robotics.runtime.inspector_runner import RuntimeInspectorConfig, RuntimeScenario


class RuntimeScriptError(ValueError):
    """A selected script cannot supply a valid runtime scene or scenario."""


def validate_script_path(path: Path) -> None:
    """Check the selected local Python file without importing or executing it.

    Args:
        path: Absolute script path resolved by the project or launch boundary.

    Raises:
        RuntimeScriptError: The path is relative, not a Python file, or missing.
    """
    if not path.is_absolute() or path.suffix.lower() != ".py" or not path.is_file():
        raise RuntimeScriptError(
            f"Runtime script '{path}' must be an existing local .py file at an absolute path."
        )


@dataclass(frozen=True, slots=True)
class RuntimeScript:
    """One imported script retained for the lifetime of its runtime owner.

    Args:
        path: Absolute source path used in errors.
        module: Fresh module containing the script's scene and scenario builders.

    The owner calls close() after backend shutdown, including setup failures.
    """

    path: Path
    module: ModuleType

    def build_scene(self, pack: RobotPack, config: RuntimeInspectorConfig) -> SceneSpec:
        """Call the script's scene builder before creating a backend.

        Args:
            pack: Validated semantic Robot Pack, without desktop state.
            config: Launch request with canonical SI settings. The runtime
                applies its gravity, ground switch, and timestep to the returned
                scene. Other world fields and the explicit connection budget
                remain as authored by the script.

        Returns:
            Scene containing at least one authored module placement.

        Raises:
            RuntimeScriptError: The builder raises or returns an invalid scene.
        """
        builder = cast(
            "Callable[[RobotPack, RuntimeInspectorConfig], object]", self.module.build_scene
        )
        try:
            scene = builder(pack, config)
        except (Exception, SystemExit) as error:
            raise RuntimeScriptError(
                f"Runtime script '{self.path}' build_scene failed: {error}"
            ) from error
        if not isinstance(scene, SceneSpec) or not scene.placements:
            raise RuntimeScriptError(
                f"Runtime script '{self.path}' build_scene must return a nonempty SceneSpec."
            )
        return scene

    def build_scenario(
        self, session: RuntimeSession, config: RuntimeInspectorConfig
    ) -> RuntimeScenario:
        """Build a scenario using the session owned by the execution host.

        Args:
            session: The single already loaded session. The script may initialize
                its state and topology; the runner owns backend shutdown.
            config: The same immutable launch request supplied to build_scene.

        Returns:
            Scenario with a ReconfigurationStatus property and callable step().
            An exposed session attribute must refer to the supplied session.

        Raises:
            RuntimeScriptError: The builder raises or its result violates the
                scenario protocol or exposes a different runtime session.
        """
        builder = cast(
            "Callable[[RuntimeSession, RuntimeInspectorConfig], object]", self.module.build_scenario
        )
        try:
            scenario = builder(session, config)
            status: object = getattr(scenario, "status", None)
            step: object = getattr(scenario, "step", None)
            owner: object = getattr(scenario, "session", session)
        except (Exception, SystemExit) as error:
            raise RuntimeScriptError(
                f"Runtime script '{self.path}' build_scenario failed: {error}"
            ) from error
        if not isinstance(status, ReconfigurationStatus) or not callable(step):
            raise RuntimeScriptError(
                f"Runtime script '{self.path}' build_scenario must return a scenario "
                "with a ReconfigurationStatus status and callable step()."
            )
        if owner is not session:
            raise RuntimeScriptError(
                f"Runtime script '{self.path}' scenario must use the supplied RuntimeSession."
            )
        return cast("RuntimeScenario", scenario)

    def close(self) -> None:
        """Remove this run's module registration without affecting other runs."""
        if sys.modules.get(self.module.__name__) is self.module:
            del sys.modules[self.module.__name__]


def load_runtime_script(path: Path) -> RuntimeScript:
    """Import a fresh script only after an explicit runtime Start request.

    Args:
        path: Existing absolute local Python source path. Import executes its
            top-level code inside the calling runtime thread or process.

    Returns:
        Loaded builders retained until their owner closes the runtime. Each
        call executes a fresh module, including after editing the same file.

    Raises:
        RuntimeScriptError: The path, import, or required builder is invalid.
    """
    validate_script_path(path)
    name = f"_modsim_runtime_script_{uuid4().hex}"
    spec = spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeScriptError(f"Runtime script '{path}' could not be loaded as Python source.")
    module = module_from_spec(spec)
    sys.modules[name] = module
    script = RuntimeScript(path, module)
    try:
        # Read source on each explicit Start. Import bytecode caches can retain
        # a same-size edit saved within one filesystem timestamp interval.
        code = compile(path.read_bytes(), str(path), "exec")
        exec(code, module.__dict__)
        if not callable(getattr(module, "build_scene", None)) or not callable(
            getattr(module, "build_scenario", None)
        ):
            raise RuntimeScriptError(
                f"Runtime script '{path}' must define build_scene(pack, config) and "
                "build_scenario(session, config)."
            )
    except (Exception, SystemExit) as error:
        script.close()
        if isinstance(error, RuntimeScriptError):
            raise
        raise RuntimeScriptError(f"Runtime script '{path}' import failed: {error}") from error
    return script
