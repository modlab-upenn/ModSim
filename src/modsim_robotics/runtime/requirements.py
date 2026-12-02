"""What each demonstration needs from a physics backend.

Demonstrations used to be gated on the backend's *name*. They are now gated on
declared :class:`~modsim_robotics.backends.base.BackendCapabilities`, so any adapter
that reports the right capabilities can run them. Engine-specific tuning that
has no backend-neutral meaning lives in :data:`ENGINE_TUNING`, keyed by the
engine it applies to, and is passed only to that engine.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any

from modsim_robotics.backends.base import BackendCapabilities, BackendError
from modsim_robotics.backends.registry import backend_capabilities
from modsim_robotics.core.scene import ConnectionBudget
from modsim_robotics.robot_packs.schema import ControlMode, PhysicalConstraintType
from modsim_robotics.runtime.demos import RuntimeDemo


@dataclass(frozen=True, slots=True)
class BackendRequirements:
    """Describe the capabilities required before a scenario can load.

    Args:
        gravity: Require a backend that can simulate nonzero gravity.
        ground_plane: Require a backend-provided ground plane.
        contact_dynamics: Require collisions and physical contact response.
        runtime_constraints: Require connections that can be created at runtime.
        constraint_removal: Require connections that can be released at runtime.
        constraint_types: Required physical connection types; empty adds no restriction.
        joint_control_modes: Required joint command modes; empty adds no restriction.
        surface_slide: Require driven surface sliding through connection retargeting.
        constraint_forces: Require measured connection reaction forces in newtons.
        constraint_torques: Require measured connection reaction moments in newton metres.
    """

    gravity: bool = False
    """Require a backend that simulates nonzero gravity."""
    ground_plane: bool = False
    """Require a backend-provided ground plane."""
    contact_dynamics: bool = False
    """Require collisions and physical contact response."""
    runtime_constraints: bool = False
    """Require connections that can be created at runtime."""
    constraint_removal: bool = False
    """Require connections that can be released at runtime."""
    constraint_types: frozenset[PhysicalConstraintType] = field(
        default_factory=frozenset[PhysicalConstraintType]
    )
    """Physical connection types the backend must support; empty adds no restriction."""
    joint_control_modes: frozenset[ControlMode] = field(default_factory=frozenset[ControlMode])
    """Joint command modes the backend must support; empty adds no restriction."""
    surface_slide: bool = False
    """Point connectors are driven over a surface while attached.

    Only ``supports_connection_retarget`` satisfies this. A ``ball`` constraint
    lets a strut slide passively but cannot be driven, because nothing presses
    the wheels onto the surface (docs/reference/continuous-docking.md, amendment A3).
    """
    constraint_forces: bool = False
    """Require measured connection reaction forces in newtons."""
    constraint_torques: bool = False
    """Require measured connection reaction moments in newton metres."""

    def problems(self, capabilities: BackendCapabilities) -> tuple[str, ...]:
        """Describe missing capabilities without loading a backend or scene.

        Args:
            capabilities: Scene-independent declaration to compare with these requirements.

        Returns:
            An immutable tuple of user-facing missing-feature names in stable order;
            empty when every requirement is met.
        """
        missing: list[str] = []
        if self.gravity and not capabilities.supports_gravity:
            missing.append("gravity")
        if self.ground_plane and not capabilities.supports_ground_plane:
            missing.append("a ground plane")
        if self.contact_dynamics and not capabilities.supports_contact_dynamics:
            missing.append("contact dynamics")
        if self.runtime_constraints and not capabilities.supports_runtime_constraints:
            missing.append("runtime connections")
        if self.constraint_removal and not capabilities.supports_constraint_removal:
            missing.append("connection removal")
        if self.constraint_forces and not capabilities.supports_constraint_forces:
            missing.append("connection force feedback")
        if self.constraint_torques and not capabilities.supports_constraint_torques:
            missing.append("connection moment feedback")
        for kind in sorted(self.constraint_types - capabilities.supported_constraint_types):
            missing.append(f"{kind.value} connections")
        for mode in sorted(self.joint_control_modes - capabilities.supported_joint_control_modes):
            missing.append(f"{mode.value} joint control")
        if self.surface_slide and not capabilities.supports_connection_retarget:
            missing.append("driven surface sliding (connection retarget)")
        return tuple(missing)


_PHYSICAL_RECONFIGURATION = BackendRequirements(
    gravity=True,
    ground_plane=True,
    contact_dynamics=True,
    runtime_constraints=True,
    constraint_removal=True,
    constraint_types=frozenset({PhysicalConstraintType.FIXED}),
    joint_control_modes=frozenset({ControlMode.EFFORT}),
)
"""Wheel- or flywheel-driven modules that dock and undock under real contact."""

_PHYSICAL_PIVOTING = BackendRequirements(
    gravity=True,
    ground_plane=True,
    contact_dynamics=True,
    runtime_constraints=True,
    constraint_removal=True,
    constraint_types=frozenset({PhysicalConstraintType.FIXED, PhysicalConstraintType.HINGE}),
    joint_control_modes=frozenset({ControlMode.EFFORT}),
)
"""M-Blocks-style edge pivots: fixed face bonds plus a transient edge hinge."""

DEMO_REQUIREMENTS: Mapping[RuntimeDemo, BackendRequirements] = MappingProxyType(
    {
        **{
            demo: BackendRequirements(
                contact_dynamics=True,
                runtime_constraints=True,
                constraint_removal=True,
                constraint_forces=True,
                constraint_torques=True,
                constraint_types=frozenset({PhysicalConstraintType.FIXED}),
                joint_control_modes=frozenset({ControlMode.EFFORT}),
                surface_slide=True,
            )
            for demo in RuntimeDemo
            if demo.value.startswith("freesn_")
        },
        RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT: _PHYSICAL_PIVOTING,
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE: _PHYSICAL_PIVOTING,
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE: _PHYSICAL_PIVOTING,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE: _PHYSICAL_PIVOTING,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE: _PHYSICAL_PIVOTING,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW: _PHYSICAL_PIVOTING,
        RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK: _PHYSICAL_RECONFIGURATION,
        RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE: _PHYSICAL_RECONFIGURATION,
        RuntimeDemo.SMORES_ONLINE_ASSEMBLY: _PHYSICAL_RECONFIGURATION,
        RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE: _PHYSICAL_RECONFIGURATION,
    }
)
"""Demos absent from this table run on any backend (the kinematic demos)."""

DEMO_CONNECTION_BUDGETS: Mapping[RuntimeDemo, ConnectionBudget] = MappingProxyType(
    {
        RuntimeDemo.FREESN_NODE: ConnectionBudget(fixed=2),
        RuntimeDemo.FREESN_TRIANGLE: ConnectionBudget(fixed=6),
        RuntimeDemo.FREESN_CLOSE: ConnectionBudget(fixed=2),
        RuntimeDemo.FREESN_APPROACH_SLOW: ConnectionBudget(fixed=1),
        RuntimeDemo.FREESN_APPROACH_IMPACT: ConnectionBudget(fixed=1),
        RuntimeDemo.FREESN_APPROACH_FLYBY: ConnectionBudget(fixed=1),
        RuntimeDemo.FREESN_RECONFIGURE: ConnectionBudget(fixed=6),
        RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT: ConnectionBudget(fixed=2, hinge=2),
        # Eleven simultaneous face bonds and one transient hinge. Without a
        # budget a pool-based engine would reserve one slot per directed
        # connector pair (84 here).
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE: ConnectionBudget(fixed=12, hinge=2),
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE: ConnectionBudget(fixed=12, hinge=2),
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE: ConnectionBudget(fixed=12, hinge=2),
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW: ConnectionBudget(fixed=12, hinge=2),
        # The mat begins with 16 cyclic face bonds and finishes with 18; only
        # one edge hinge is active during a coordinated slab pivot.
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE: ConnectionBudget(fixed=24, hinge=2),
        RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE: ConnectionBudget(fixed=24, hinge=2),
    }
)
"""How many connections each demo holds at once. Backend-neutral sizing hints."""

ENGINE_TUNING: Mapping[RuntimeDemo, Mapping[str, Mapping[str, Any]]] = MappingProxyType(
    {
        demo: MappingProxyType({"mujoco": MappingProxyType({"constraint_time_constant_s": 0.002})})
        for demo in (
            RuntimeDemo.MBLOCKS_ONLINE_LATTICE,
            RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE,
            RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW,
        )
    }
)
"""Per-engine solver tuning a demo was validated with.

These are deliberately keyed by engine name: a solver time constant has no
meaning outside the engine it tunes, so another backend simply receives none.
"""


def demo_backend_problems(demo: RuntimeDemo | None, backend: str | None) -> tuple[str, ...]:
    """Return what ``backend`` lacks to run ``demo``; empty when it can.

    Args:
        demo: Selected demonstration, or None to skip capability validation.
        backend: Registered backend name, or None to use environment/default resolution.

    Returns:
        Missing-feature descriptions in stable order. An unlisted or absent
        demonstration has no requirements and returns an empty tuple.

    Raises:
        BackendError: The selected backend is unknown, or its capabilities
            require an adapter whose dependencies are unavailable. Entries with
            declared capabilities can be checked without importing an engine.
    """
    if demo is None or demo not in DEMO_REQUIREMENTS:
        return ()
    return DEMO_REQUIREMENTS[demo].problems(backend_capabilities(backend))


def describe_backend_problems(demo: RuntimeDemo, backend: str, problems: tuple[str, ...]) -> str:
    """Format missing backend capabilities for a launch diagnostic.

    Args:
        demo: Demonstration whose requirements were checked.
        backend: Selected backend name to include in the diagnostic.
        problems: Missing-feature descriptions returned by demo_backend_problems.

    Returns:
        A diagnostic sentence without trailing punctuation.
    """
    return (
        f"{demo.value} needs a backend with {', '.join(problems)}; backend '{backend}' lacks them"
    )


def engine_tuning(demo: RuntimeDemo | None, backend: str) -> dict[str, Any]:
    """Copy the engine-specific constructor options validated for a demonstration.

    Args:
        demo: Selected demonstration, or None when no demonstration is configured.
        backend: Engine name used to select its solver-specific options.

    Returns:
        A fresh mutable options dictionary; empty when no tuning is registered.
        Numeric values retain the units required by the selected adapter.
    """
    if demo is None:
        return {}
    return dict(ENGINE_TUNING.get(demo, {}).get(backend, {}))


__all__ = [
    "DEMO_CONNECTION_BUDGETS",
    "DEMO_REQUIREMENTS",
    "ENGINE_TUNING",
    "BackendError",
    "BackendRequirements",
    "demo_backend_problems",
    "describe_backend_problems",
    "engine_tuning",
]
