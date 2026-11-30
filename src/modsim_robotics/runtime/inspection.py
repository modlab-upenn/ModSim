"""Immutable transport objects for runtime-inspector clients.

The simulation thread owns ``RuntimeSession`` and its mutable ``WorldState``.
This module copies only generated model views, metrics, and display-ready event
rows across that boundary, so a Qt, web, or native client never has to traverse
live backend state while physics is stepping.
"""

from __future__ import annotations

from typing import Annotated, TypeAlias, cast

from pydantic import BaseModel, ConfigDict, Discriminator, Field, Tag, model_validator
from pydantic.json_schema import JsonSchemaValue

from modsim_robotics.core.events import (
    AssemblyMerged,
    AssemblySplit,
    ConnectorOverloaded,
    DockCandidateDetected,
    DockCommitted,
    DockFailed,
    Event,
    UndockCommitted,
    UndockFailed,
)
from modsim_robotics.model_views import (
    CubicLatticeView,
    ModelViewContext,
    ModelViewFactory,
    ModuleTopologyGraphView,
    SphericalAttachmentView,
)
from modsim_robotics.planning.mblocks.models import LatticePlanningSnapshot
from modsim_robotics.planning.models import PlanningSnapshot
from modsim_robotics.robot_packs.schema import ModelViewSpec
from modsim_robotics.runtime.metrics import DockingMetrics
from modsim_robotics.runtime.reconfiguration import ReconfigurationStatus
from modsim_robotics.runtime.session import RuntimeSession

RuntimeScenarioStatus = ReconfigurationStatus
RuntimeModelView: TypeAlias = ModuleTopologyGraphView | CubicLatticeView | SphericalAttachmentView


def _runtime_view_tag(value: object) -> str:
    """Select a concrete view while retaining the original untagged defaults."""
    if isinstance(value, ModuleTopologyGraphView):
        return "module_topology_graph"
    if isinstance(value, CubicLatticeView):
        return "cubic_lattice"
    if isinstance(value, SphericalAttachmentView):
        return "spherical_attachment"
    if isinstance(value, dict):
        tag = cast(dict[str, object], value).get("view_type")
        if isinstance(tag, str):
            # Match the concrete DTOs' whitespace normalization, then leave all
            # strict field and model validation to the selected DTO.
            tag = tag.strip()
            if tag in ("module_topology_graph", "cubic_lattice", "spherical_attachment"):
                return tag
    return "untagged"


_TaggedRuntimeModelView: TypeAlias = Annotated[
    Annotated[ModuleTopologyGraphView, Tag("module_topology_graph")]
    | Annotated[CubicLatticeView, Tag("cubic_lattice")]
    | Annotated[SphericalAttachmentView, Tag("spherical_attachment")]
    | Annotated[RuntimeModelView, Tag("untagged")],
    Discriminator(_runtime_view_tag),
]


def _runtime_view_json_schema(schema: JsonSchemaValue) -> None:
    """Keep the original union's schema despite overlapping dispatch branches."""
    alternatives: list[JsonSchemaValue] = []
    for choice in cast(list[JsonSchemaValue], schema.pop("oneOf", [])):
        for alternative in cast(list[JsonSchemaValue], choice.get("anyOf", [choice])):
            if alternative not in alternatives:
                alternatives.append(alternative)
    if alternatives:
        schema["anyOf"] = alternatives


class RuntimeInspectionError(RuntimeError):
    """Raised when a coherent immutable inspector frame cannot be built."""


class _RuntimeInspectionDTO(BaseModel):
    """Strict immutable base shared by inspector transport objects."""

    model_config = ConfigDict(
        allow_inf_nan=False,
        extra="forbid",
        frozen=True,
        strict=True,
        str_strip_whitespace=True,
        validate_default=True,
    )


class RuntimeEventRow(_RuntimeInspectionDTO):
    """One display-ready canonical world event.

    For overloads, ``overload_quantity`` supplies the dimension of the legacy
    ``measured_force_n`` and ``force_limit_n`` slots: force, moment or magnet
    height. Other events leave these fields empty. Values remain canonical SI.
    """

    sequence: int = Field(ge=0)
    time_s: float = Field(ge=0.0)
    kind: str = Field(min_length=1)
    detail: str = ""
    subject: str = ""
    measured_force_n: float | None = None
    force_limit_n: float | None = None
    overload_quantity: str | None = Field(default=None, min_length=1)


class RuntimeInspectorFrame(_RuntimeInspectionDTO):
    """One coherent runtime update safe to publish to a client thread.

    ``events`` is a delta whose sequence interval is
    ``[event_start_sequence, next_event_sequence)``. A client advances its
    cursor to ``next_event_sequence`` only after accepting this frame. Empty
    deltas are valid and keep both cursor values equal.
    """

    backend_name: str = Field(min_length=1)
    # Explicit tags avoid validating every node against both view schemas. The
    # fallback retains support for omitted default tags and malformed diagnostics.
    view: _TaggedRuntimeModelView = Field(json_schema_extra=_runtime_view_json_schema)
    metrics: DockingMetrics
    events: tuple[RuntimeEventRow, ...] = ()
    event_start_sequence: int = Field(ge=0)
    next_event_sequence: int = Field(ge=0)
    scenario: RuntimeScenarioStatus | None = None
    planning: PlanningSnapshot | None = None
    lattice_planning: LatticePlanningSnapshot | None = None

    @model_validator(mode="after")
    def require_contiguous_event_delta(self) -> RuntimeInspectorFrame:
        if self.next_event_sequence < self.event_start_sequence:
            raise ValueError("next_event_sequence must not precede event_start_sequence")
        if len(self.events) != self.next_event_sequence - self.event_start_sequence or any(
            row.sequence != self.event_start_sequence + offset
            for offset, row in enumerate(self.events)
        ):
            raise ValueError(
                "event rows must exactly cover the contiguous inspector event interval"
            )
        if self.planning is not None and self.lattice_planning is not None:
            raise ValueError("an inspector frame may expose only one planner")
        planner = self.planning if self.planning is not None else self.lattice_planning
        if planner is not None:
            source = self.view.source
            if (
                planner.time_s != source.world_time_s
                or planner.sample_sequence != source.sample_sequence
                or planner.topology_revision != source.topology_revision
            ):
                raise ValueError("planner observation and runtime view must share a world sample")
        return self


def event_row(event: Event) -> RuntimeEventRow:
    """Copy one recorded world event into a display-ready immutable row."""
    if event.sequence < 0:
        raise RuntimeInspectionError("cannot publish an event before it is recorded")
    return RuntimeEventRow(
        sequence=event.sequence,
        time_s=event.time_s,
        kind=event.kind,
        detail=format_event_detail(event),
        subject=str(event.connection_id) if isinstance(event, ConnectorOverloaded) else "",
        measured_force_n=event.measured_force_n if isinstance(event, ConnectorOverloaded) else None,
        force_limit_n=event.limit_n if isinstance(event, ConnectorOverloaded) else None,
        overload_quantity=event.quantity if isinstance(event, ConnectorOverloaded) else None,
    )


def build_runtime_inspector_frame(
    session: RuntimeSession,
    recipe: ModelViewSpec,
    factory: ModelViewFactory,
    *,
    event_cursor: int = 0,
    scenario_status: RuntimeScenarioStatus | None = None,
    planning: PlanningSnapshot | None = None,
    lattice_planning: LatticePlanningSnapshot | None = None,
) -> RuntimeInspectorFrame:
    """Copy a coherent supported view, metrics, and event delta from ``session``.

    Callers should invoke this on the same thread that owns and steps the
    session. The returned object is deeply composed of immutable value objects
    and may then be queued safely to a presentation thread.
    """
    event_count = len(session.world.event_log)
    if isinstance(event_cursor, bool):
        raise TypeError("event_cursor must be an integer")
    if event_cursor < 0 or event_cursor > event_count:
        raise ValueError(f"event_cursor must be between 0 and {event_count}")

    generated = factory.build(
        recipe,
        ModelViewContext(pack=session.world.pack, world=session.world),
    )
    if not isinstance(
        generated, ModuleTopologyGraphView | CubicLatticeView | SphericalAttachmentView
    ):
        raise RuntimeInspectionError(
            "Runtime Inspector has no renderer for "
            f"view type '{generated.view_type}' generated by recipe '{recipe.id}'"
        )
    rows = tuple(event_row(event) for event in session.world.event_log.since(event_cursor))
    return RuntimeInspectorFrame(
        backend_name=session.adapter.capabilities().name,
        view=generated,
        metrics=session.metrics(),
        events=rows,
        event_start_sequence=event_cursor,
        next_event_sequence=event_count,
        scenario=scenario_status,
        planning=planning,
        lattice_planning=lattice_planning,
    )


def format_event_detail(event: Event) -> str:
    """Return the shared concise description for one canonical event."""
    if isinstance(event, DockCommitted):
        orientation = (
            "continuous" if event.orientation_index is None else f"index {event.orientation_index}"
        )
        return (
            f"{event.connector_a} <-> {event.connector_b} ({event.constraint.value}, {orientation})"
        )
    if isinstance(event, DockCandidateDetected | UndockCommitted):
        return f"{event.connector_a} <-> {event.connector_b}"
    if isinstance(event, DockFailed):
        return f"{event.connector_a} <-> {event.connector_b}: {event.detail}"
    if isinstance(event, UndockFailed):
        return f"{event.connection_id}: {event.detail}"
    if isinstance(event, AssemblyMerged):
        return f"{' + '.join(event.merged_from)} -> {event.assembly_id}"
    if isinstance(event, AssemblySplit):
        return f"{event.source_assembly_id} -> {' + '.join(event.resulting)}"
    if isinstance(event, ConnectorOverloaded):
        unit = (
            "N*m"
            if event.quantity.endswith("_moment")
            else "m"
            if event.quantity == "magnet_height"
            else "N"
        )
        label = "" if event.quantity == "force_magnitude" else f"{event.quantity} "
        return (
            f"{event.connection_id}: {label}{event.measured_force_n:.4g} {unit} exceeded "
            f"{event.limit_n:.4g} {unit}"
        )
    return ""


__all__ = [
    "RuntimeEventRow",
    "RuntimeInspectionError",
    "RuntimeInspectorFrame",
    "RuntimeModelView",
    "RuntimeScenarioStatus",
    "build_runtime_inspector_frame",
    "event_row",
    "format_event_detail",
]
