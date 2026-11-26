"""Bounded passive two-module docking review inside the Isaac host.

Initial placement and velocity are setup only. PhysX owns subsequent motion;
release separation uses a world-frame force rather than another root write.
This is neither magnetic attraction nor wheel-driven locomotion.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, cast

from modsim_robotics.backends.base import BackendError
from modsim_robotics.core.events import (
    DockCommitted,
    DockFailed,
    Event,
    UndockCommitted,
    UndockFailed,
)
from modsim_robotics.core.ids import connection_id, connector_instance_id
from modsim_robotics.core.transforms import vec_norm, vec_scale, vec_sub
from modsim_robotics.runtime.reconfiguration import stage_docking_assembly_pair
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

if TYPE_CHECKING:
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter


def run_docking_demo(
    session: RuntimeSession,
    application: IsaacSimApplication,
    steps: int,
    dt: float,
) -> dict[str, object]:
    """Coast, dock, hold, release, and separate within exactly ``steps`` updates."""
    modules = tuple(sorted(session.world.modules))
    if len(modules) != 2:
        raise BackendError("The Isaac docking demonstration requires exactly two modules.")
    module_types = {module.module_type_id for module in session.world.modules.values()}
    if module_types == {"generic_cube"}:
        fixed_name, moving_name = "front", "rear"
    elif module_types == {"smores_ep"}:
        fixed_name, moving_name = "bottom", "pan"
    else:
        raise BackendError("The Isaac docking demonstration supports Generic Cube and SMORES-EP.")

    fixed_module, moving_module = modules
    fixed = connector_instance_id(fixed_module, fixed_name)
    moving = connector_instance_id(moving_module, moving_name)
    target_connection = connection_id(fixed, moving)
    adapter = cast("IsaacSimBackendAdapter", session.adapter)
    phase = "approach"
    held_since_s = 0.0
    observed: list[Event] = []

    def check_events(events: tuple[Event, ...]) -> None:
        observed.extend(events)
        for event in events:
            if isinstance(event, (DockFailed, UndockFailed)):
                raise BackendError(f"Isaac docking demonstration failed: {event.detail}")

    def gap_m() -> float:
        return vec_norm(
            vec_sub(
                session.world.connector(moving).world_pose.translation,
                session.world.connector(fixed).world_pose.translation,
            )
        )

    adapter.clear_wrenches()
    try:
        setup = stage_docking_assembly_pair(
            session, fixed, moving, gap_m=0.02, preserve_orientation=True
        )
        adapter.set_module_twist(
            moving_module, linear_m_s=vec_scale(setup.approach_direction, 0.02)
        )
        session.world.ingest(adapter.snapshot())
        print("ModSim Isaac docking: coasting toward measured connector contact", flush=True)
        for _ in range(steps):
            check_events(session.step(dt, process_connectors=False))
            if phase == "approach" and gap_m() <= 0.001:
                viable = any(
                    proposal.connection_id == target_connection
                    and proposal.compatibility.compatible
                    and proposal.acceptance.satisfied
                    for proposal in session.proposals()
                )
                if viable:
                    session.request_dock(fixed, moving)
                    check_events(session.process_docking())
                    if target_connection not in session.world.connections:
                        raise BackendError("Isaac docking did not create the requested connection.")
                    held_since_s = session.world.time_s
                    phase = "hold"
                    print("ModSim Isaac docking: fixed constraint committed; holding", flush=True)
            elif phase == "hold":
                if target_connection not in session.world.connections:
                    raise BackendError("Isaac docking connection was lost during the hold.")
                if session.world.time_s - held_since_s >= 0.5:
                    session.request_undock(target_connection)
                    check_events(session.process_docking())
                    if target_connection in session.world.connections:
                        raise BackendError(
                            "Isaac undocking did not remove the requested connection."
                        )
                    adapter.apply_module_wrench(
                        moving_module, force_n=vec_scale(setup.approach_direction, -0.04)
                    )
                    phase = "separate"
                    print(
                        "ModSim Isaac docking: released; separating with an external force",
                        flush=True,
                    )
            elif phase == "separate" and gap_m() >= 0.015:
                adapter.clear_wrenches()
                phase = "complete"
                print("ModSim Isaac docking: completed dock, release, and separation", flush=True)
            application.update()
        dock_count = sum(isinstance(event, DockCommitted) for event in observed)
        undock_count = sum(isinstance(event, UndockCommitted) for event in observed)
        if phase != "complete" or dock_count != 1 or undock_count != 1:
            raise BackendError(
                f"Isaac docking demonstration did not complete within {steps} steps "
                f"(phase={phase}, gap_m={gap_m():.6g}, docks={dock_count}, "
                f"undocks={undock_count})."
            )
        return {
            "demo": "dock_undock",
            "demo_completed": True,
            "dock_count": dock_count,
            "undock_count": undock_count,
        }
    finally:
        adapter.clear_wrenches()
