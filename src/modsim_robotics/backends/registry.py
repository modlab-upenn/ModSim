"""Named backend selection.

Backends are chosen by name so that a script, a test, or the CLI can swap
physics engines without importing an adapter class. Resolution order is
explicit argument, then the ``MODSIM_BACKEND`` environment variable, then the
default.

Every entry loads its adapter lazily, preserving the boundary documented in
``docs/reference/backend-contract.md``: importing ``modsim_robotics`` never imports ``mujoco``,
VTK, or other engine and desktop modules when only core APIs are imported.
"""

from __future__ import annotations

import os
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from modsim_robotics.backends.base import BackendAdapter, BackendCapabilities, BackendError
from modsim_robotics.robot_packs.schema import ControlMode, PhysicalConstraintType

DEFAULT_BACKEND = "mock"
BACKEND_ENV_VAR = "MODSIM_BACKEND"

BackendFactory = Callable[..., BackendAdapter]
"""Construct an unloaded adapter from engine-specific keyword options."""
ViewerRunner = Callable[..., Any]
"""Runs a session with the backend's native viewer open; see ``BackendEntry.viewer``."""


class BackendUnavailableError(BackendError):
    """Raised when a backend is known but its dependencies are not installed."""


class UnknownBackendError(BackendError):
    """Raised when a backend name is not registered."""


@dataclass(frozen=True, slots=True)
class BackendEntry:
    """Describe lazy construction, capability discovery, and optional viewing.

    Args:
        name: Stable nonempty backend name used by the registry and CLI.
        summary: Short description for backend listings.
        loader: Callback that imports and returns the adapter constructor.
        install_hint: Actionable dependency-installation guidance, or None for
            the generic message.
        viewer_loader: Callback returning an in-process native viewer runner,
            or None when viewing requires another execution mechanism.
        capabilities: Scene-independent declaration for a default adapter, used
            when capabilities_loader is absent. None falls back to constructing
            an unloaded adapter when capabilities are queried.
        capabilities_loader: Optional lazy metadata callback, queried before
            capabilities. It must not construct an engine or depend on a scene;
            it may inspect optional local backend components.
    """

    name: str
    """Stable backend name used by the registry and CLI."""
    summary: str
    """Short description for backend listings."""
    loader: Callable[[], BackendFactory]
    """Import and return the adapter constructor without starting a scene."""
    install_hint: str | None = None
    """Dependency-installation guidance, or None for a generic message."""
    viewer_loader: Callable[[], ViewerRunner] | None = None
    """Lazily import the backend's native viewer runner, if it has one.

    The runner is called as ``runner(session, duration_s=..., step_once=...)``
    and returns the events produced while the viewer was open.
    """
    capabilities: BackendCapabilities | None = None
    """What an adapter built with default options reports, declared up front.

    Lets callers validate a request against an optional engine without importing
    it, so a missing install is reported where the engine is actually needed.
    Must equal the default adapter's capabilities. When neither metadata field
    is supplied, ``factory()().capabilities()`` is queried instead.
    """
    capabilities_loader: Callable[[], BackendCapabilities] | None = None
    """Optional engine-free metadata query, taking precedence over the declaration."""

    def factory(self) -> BackendFactory:
        """Import the adapter constructor without creating a scene.

        Returns:
            The adapter factory returned by this entry's loader.

        Raises:
            BackendUnavailableError: The loader raises ImportError because its
                dependencies cannot be imported in this interpreter.
        """
        try:
            return self.loader()
        except ImportError as error:
            hint = self.install_hint or f"install the '{self.name}' backend dependencies"
            raise BackendUnavailableError(
                f"backend '{self.name}' is not available: {error}. {hint}"
            ) from error

    def viewer(self) -> ViewerRunner:
        """Import the optional in-process native viewer runner.

        Returns:
            A runner called with a session, duration_s in seconds, and a
            step_once callback. Its result contains events produced while viewing.

        Raises:
            BackendError: This entry has no registered viewer loader.
            BackendUnavailableError: The viewer's dependencies cannot be imported.
        """
        if self.viewer_loader is None:
            raise BackendError(f"backend '{self.name}' has no native viewer")
        try:
            return self.viewer_loader()
        except ImportError as error:
            hint = self.install_hint or f"install the '{self.name}' backend dependencies"
            raise BackendUnavailableError(
                f"the '{self.name}' viewer is not available: {error}. {hint}"
            ) from error

    @property
    def installed(self) -> bool:
        """Whether the adapter factory can be imported in this interpreter.

        A separate-process backend can require an external interpreter and
        engine startup checks even when its lightweight adapter is importable.

        Returns:
            Whether the loader succeeds without ImportError. This does not
            construct an adapter or prove that a scene can load.
        """
        try:
            self.loader()
        except ImportError:
            return False
        return True


def _load_mock() -> BackendFactory:
    from modsim_robotics.backends.mock import MockBackendAdapter

    return MockBackendAdapter


def _load_mujoco() -> BackendFactory:
    from modsim_robotics_backend_mujoco.adapter import MuJoCoBackendAdapter

    return MuJoCoBackendAdapter


def _load_mujoco_viewer() -> ViewerRunner:
    from modsim_robotics_backend_mujoco.viewer import run_with_viewer

    return run_with_viewer


def _load_isaacsim() -> BackendFactory:
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

    # The dedicated host supplies the application explicitly. Importing or
    # selecting the registry entry must never start Kit inside Studio.
    return IsaacSimBackendAdapter


def _isaacsim_capabilities() -> BackendCapabilities:
    from modsim_robotics_backend_isaacsim.adapter import isaacsim_capabilities

    return isaacsim_capabilities()


_REGISTRY: dict[str, BackendEntry] = {
    "mock": BackendEntry(
        name="mock",
        summary="Kinematic reference backend. No physics, no dependencies.",
        loader=_load_mock,
        capabilities=BackendCapabilities(
            name="mock",
            supports_runtime_constraints=True,
            supports_constraint_removal=True,
            supports_constraint_forces=True,
            supports_module_pose_write=True,
            supports_connection_retarget=True,
            supported_constraint_types=frozenset({PhysicalConstraintType.FIXED}),
        ),
    ),
    "mujoco": BackendEntry(
        name="mujoco",
        summary="MuJoCo rigid-body physics.",
        loader=_load_mujoco,
        install_hint="Install with: pip install 'modsim-robotics[mujoco]'",
        viewer_loader=_load_mujoco_viewer,
        capabilities=BackendCapabilities(
            name="mujoco",
            supports_runtime_constraints=True,
            supports_constraint_removal=True,
            supports_constraint_forces=True,
            supports_constraint_torques=True,
            supports_contact_forces=True,
            supports_module_pose_write=True,
            supports_joint_commands=True,
            supported_joint_control_modes=frozenset({ControlMode.EFFORT}),
            supports_external_viewer=True,
            supports_gravity=True,
            supports_ground_plane=True,
            supports_contact_dynamics=True,
            supported_constraint_types=frozenset(
                {
                    PhysicalConstraintType.FIXED,
                    PhysicalConstraintType.HINGE,
                    PhysicalConstraintType.BALL,
                }
            ),
            supports_connection_retarget=True,
            connection_change_delay_substeps=1,
        ),
    ),
    "isaacsim": BackendEntry(
        name="isaacsim",
        summary="Isaac Sim CPU PhysX in a dedicated Isaac Python process.",
        loader=_load_isaacsim,
        install_hint=(
            "Install Isaac Sim in its dedicated Python environment and set "
            "MODSIM_ISAACSIM_PYTHON; the host must supply its running application."
        ),
        capabilities_loader=_isaacsim_capabilities,
    ),
}


def register_backend(entry: BackendEntry, *, replace: bool = False) -> None:
    """Register a lazy backend entry in this process.

    Args:
        entry: Backend description to register under its name.
        replace: Whether to replace an existing entry with the same name.

    Raises:
        BackendError: The name is already registered and replace is false.
    """
    if entry.name in _REGISTRY and not replace:
        raise BackendError(f"backend '{entry.name}' is already registered")
    _REGISTRY[entry.name] = entry


def backend_entry(name: str) -> BackendEntry:
    """Look up an entry without importing its engine.

    Args:
        name: Exact registered backend name.

    Returns:
        The immutable registry entry stored under name.

    Raises:
        UnknownBackendError: No entry is registered under name.
    """
    try:
        return _REGISTRY[name]
    except KeyError as error:
        known = ", ".join(available_backends())
        raise UnknownBackendError(f"unknown backend '{name}'; available: {known}") from error


def backend_capabilities(name: str | None = None) -> BackendCapabilities:
    """Return what a backend can do, without loading a scene.

    Adapters must report capabilities that do not depend on a loaded scene.
    A lazy metadata callback takes precedence over an explicit declaration;
    both avoid engine construction. A callback may inspect optional local
    components. If neither is supplied, this constructs an unloaded default
    adapter and asks it. Callers use this to refuse unsupported requests before
    engine work. Errors from user-supplied metadata callbacks propagate.

    Args:
        name: Explicit backend name, or None to resolve the environment and default.

    Returns:
        The callback's current metadata, the entry's declaration, or those of
        a newly constructed unloaded default adapter, in that order. No scene is loaded.

    Raises:
        UnknownBackendError: The resolved backend name is not registered.
        BackendUnavailableError: Capabilities require a factory whose optional
            dependencies cannot be imported.
    """
    entry = backend_entry(resolve_backend_name(name))
    if entry.capabilities_loader is not None:
        return entry.capabilities_loader()
    if entry.capabilities is not None:
        return entry.capabilities
    return entry.factory()().capabilities()


def available_backends() -> tuple[str, ...]:
    """List registered backends without importing their engines.

    Returns:
        All registered backend names in sorted order, including unavailable ones.
    """
    return tuple(sorted(_REGISTRY))


def installed_backends() -> tuple[str, ...]:
    """List entries whose adapter factories can be imported in this interpreter.

    Returns:
        Importable backend names in sorted order. Separate-process engines
        still require their own interpreter and startup validation.
    """
    return tuple(name for name in available_backends() if _REGISTRY[name].installed)


def describe_backends() -> tuple[tuple[str, bool, str], ...]:
    """Describe each registered backend and probe factory importability.

    Returns:
        Tuples of name, factory-importability flag, and summary, sorted by name.
        The flag does not promise that a scene or external host can start.
    """
    return tuple(
        (name, _REGISTRY[name].installed, _REGISTRY[name].summary) for name in available_backends()
    )


def resolve_backend_name(name: str | None = None) -> str:
    """Resolve an explicit name, the environment setting, or the default backend.

    Args:
        name: Explicit backend name, or None/empty to consult MODSIM_BACKEND.

    Returns:
        The explicit name when nonempty, otherwise the stripped environment
        value, otherwise the default mock name. Registration is not checked.
    """
    if name:
        return name
    from_environment = os.environ.get(BACKEND_ENV_VAR, "").strip()
    return from_environment or DEFAULT_BACKEND


def create_backend(name: str | None = None, **options: Any) -> BackendAdapter:
    """Construct a backend adapter by name.

    The constructor receives engine-specific options and explicit overrides of
    scene world settings. This function does not load a Robot Pack or scene.

    Args:
        name: Explicit backend name, or None to resolve the environment and default.
        **options: Keyword arguments forwarded to the selected adapter constructor.

    Returns:
        An unloaded adapter. After loading it, the caller owns shutdown and
        must release backend resources even if execution raises an error.

    Raises:
        UnknownBackendError: The resolved backend name is not registered.
        BackendUnavailableError: The adapter's dependencies cannot be imported.
        BackendError: The constructor rejects supplied options with TypeError.
    """
    resolved = resolve_backend_name(name)
    factory = backend_entry(resolved).factory()
    try:
        return factory(**options)
    except TypeError as error:
        raise BackendError(
            f"backend '{resolved}' rejected the supplied options "
            f"({', '.join(sorted(options)) or 'none'}): {error}"
        ) from error
