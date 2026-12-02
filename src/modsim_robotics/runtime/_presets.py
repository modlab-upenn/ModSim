"""Shared demonstration defaults without presentation or backend startup policy."""

from __future__ import annotations

from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.freesn import FREESN_DEMOS, freesn_demo_duration_s
from modsim_robotics.runtime.momentum_pivot import MAX_MOMENTUM_TIMESTEP_S

KINEMATIC_MBLOCKS = frozenset(
    {
        RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT,
        RuntimeDemo.MBLOCKS_TWELVE_MODULE_LINE,
        RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE,
    }
)
PHYSICAL_MBLOCKS_SEQUENCES = frozenset(
    {
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE,
        RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE,
        RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW,
    }
)
PHYSICAL_SMORES_ROUTES = frozenset(
    {
        RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE,
        RuntimeDemo.SMORES_ONLINE_ASSEMBLY,
        RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE,
    }
)
PHYSICAL_MBLOCKS = PHYSICAL_MBLOCKS_SEQUENCES | {RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT}
PHYSICAL_SMORES = PHYSICAL_SMORES_ROUTES | {RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK}
_DURATIONS_S = {
    **{demo: freesn_demo_duration_s(demo) for demo in FREESN_DEMOS},
    RuntimeDemo.DOCK: 4.0,
    RuntimeDemo.DOCK_UNDOCK: 6.0,
    RuntimeDemo.SMORES_DIFF_DRIVE_DOCK_UNDOCK: 12.0,
    RuntimeDemo.SMORES_DRIVER_TO_SNAKE: 14.0,
    RuntimeDemo.SMORES_PHYSICAL_DRIVER_TO_SNAKE: 270.0,
    RuntimeDemo.SMORES_ONLINE_ASSEMBLY: 360.0,
    RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE: 360.0,
    RuntimeDemo.MBLOCKS_FIVE_MODULE_PIVOT: 8.0,
    RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT: 5.0,
    RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_LINE: 12.0,
    RuntimeDemo.MBLOCKS_PHYSICAL_TWELVE_MODULE_STAIRCASE: 12.0,
    RuntimeDemo.MBLOCKS_TWELVE_MODULE_LINE: 24.0,
    RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE: 28.0,
    RuntimeDemo.MBLOCKS_ONLINE_LATTICE: 120.0,
    RuntimeDemo.MBLOCKS_ONLINE_LATTICE_LARGE: 180.0,
    RuntimeDemo.MBLOCKS_ONLINE_LATTICE_ELBOW: 240.0,
}


def runtime_demo_defaults(demo: RuntimeDemo) -> tuple[float, float, bool, float]:
    """Resolve common timing, world, and placement defaults for a demonstration.

    Args:
        demo: Selected demonstration, independent of backend and presentation.

    Returns:
        Duration in seconds, timestep in seconds, shared gravity/ground default,
        and root height in metres. Consumers retain explicit-option precedence.
    """
    if demo in FREESN_DEMOS:
        dt_s = 0.001
    elif demo in PHYSICAL_MBLOCKS_SEQUENCES:
        dt_s = MAX_MOMENTUM_TIMESTEP_S
    elif demo is RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT:
        dt_s = 0.00025
    else:
        dt_s = 0.002
    if demo in PHYSICAL_MBLOCKS or demo is RuntimeDemo.MBLOCKS_TWELVE_MODULE_STAIRCASE:
        height_m = 0.025
    elif demo in PHYSICAL_SMORES:
        height_m = 0.05
    else:
        height_m = 0.0
    physical = demo in PHYSICAL_MBLOCKS or demo in PHYSICAL_SMORES
    return _DURATIONS_S[demo], dt_s, physical, height_m


def scene_owns_connector_gap(demo: RuntimeDemo) -> bool:
    """Return whether the scenario supplies placement instead of a pair gap.

    Args:
        demo: Selected demonstration.

    Returns:
        True for a predefined scene whose launch connector gap remains None.
        Pair scenes retain the consumer's explicit gap or its 0.02 m default.
    """
    return (
        demo in FREESN_DEMOS
        or demo in PHYSICAL_SMORES_ROUTES
        or demo in KINEMATIC_MBLOCKS
        or demo in PHYSICAL_MBLOCKS
    )
