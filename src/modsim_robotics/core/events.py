"""Runtime events and the append-only event log.

Every semantic change to a :class:`~modsim_robotics.core.state.WorldState` is expressed
as an event. Nothing else mutates the world, which makes docking history
replayable and makes "what changed and why" answerable from the log alone.

Events are keyword-only so that a subclass can declare required fields without
inheriting the base class's default-ordering constraints.
"""

from __future__ import annotations

from collections.abc import Iterable, Iterator
from dataclasses import dataclass, replace
from enum import StrEnum

from modsim_robotics.core.ids import (
    AssemblyId,
    ConnectionId,
    ConnectorInstanceId,
    ConstraintHandle,
)
from modsim_robotics.core.surface import SurfaceAttachment
from modsim_robotics.core.transforms import Transform
from modsim_robotics.robot_packs.schema import (
    AlignmentMode,
    PhysicalConstraintType,
    SurfaceRealization,
)


class DockFailureReason(StrEnum):
    """Why a dock or undock attempt did not commit."""

    INCOMPATIBLE = "incompatible"
    OUTSIDE_ACCEPTANCE_REGION = "outside_acceptance_region"
    GUARD_REJECTED = "guard_rejected"
    BACKEND_REFUSED = "backend_refused"
    UNKNOWN_CONNECTOR = "unknown_connector"
    UNKNOWN_CONNECTION = "unknown_connection"
    UNDOCKING_UNSUPPORTED = "undocking_unsupported"


@dataclass(frozen=True, slots=True, kw_only=True)
class Event:
    """Base class for every world event."""

    time_s: float
    sequence: int = -1

    @property
    def kind(self) -> str:
        """Return the event class name, which is its stable kind label."""
        return type(self).__name__


@dataclass(frozen=True, slots=True, kw_only=True)
class DockCandidateDetected(Event):
    """A compatible connector pair entered the broad-phase neighbourhood."""

    connector_a: ConnectorInstanceId
    connector_b: ConnectorInstanceId


@dataclass(frozen=True, slots=True, kw_only=True)
class DockCommitted(Event):
    """A logical connection was created after the backend accepted a constraint."""

    connection_id: ConnectionId
    connector_a: ConnectorInstanceId
    connector_b: ConnectorInstanceId
    constraint_handle: ConstraintHandle
    relative_transform: Transform
    constraint: PhysicalConstraintType = PhysicalConstraintType.FIXED
    orientation_rad: float = 0.0
    orientation_index: int | None = None
    realization: SurfaceRealization | None = None
    """How a point-to-surface connection was realised; ``None`` for point-to-point."""
    alignment: AlignmentMode = AlignmentMode.MEASURED
    """Whether the committed relative pose was the measured one or snapped to nominal."""
    nominal_alignment_withheld: bool = False
    """True when nominal alignment was requested but not applied.

    A point-to-surface snap moves the point side, a point-to-point snap side
    B. When the side it would move is fixed to the world
    (``ModulePlacement.fixed``), or is a point side already connected to other
    modules, the commit keeps the measured pose instead and sets this flag.
    It is never true together with ``alignment == AlignmentMode.NOMINAL``:
    ``alignment`` always describes the committed pose, and this flag says
    nominal was requested but not applied.
    """
    attachment: SurfaceAttachment | None = None
    """Where the point side sat on the surface at commit; ``None`` for point-to-point."""


@dataclass(frozen=True, slots=True, kw_only=True)
class DockFailed(Event):
    """A dock attempt was rejected before or by the backend."""

    connector_a: ConnectorInstanceId
    connector_b: ConnectorInstanceId
    reason: DockFailureReason
    detail: str = ""


@dataclass(frozen=True, slots=True, kw_only=True)
class UndockCommitted(Event):
    """A logical connection was removed after the backend released its constraint."""

    connection_id: ConnectionId
    connector_a: ConnectorInstanceId
    connector_b: ConnectorInstanceId


@dataclass(frozen=True, slots=True, kw_only=True)
class UndockFailed(Event):
    """An undock attempt was rejected before or by the backend."""

    connection_id: ConnectionId
    reason: DockFailureReason
    detail: str = ""


@dataclass(frozen=True, slots=True, kw_only=True)
class AssemblyMerged(Event):
    """Two assemblies became one physically connected component."""

    assembly_id: AssemblyId
    merged_from: tuple[AssemblyId, ...] = ()


@dataclass(frozen=True, slots=True, kw_only=True)
class AssemblySplit(Event):
    """One assembly separated into two physically connected components."""

    source_assembly_id: AssemblyId
    resulting: tuple[AssemblyId, ...] = ()


@dataclass(frozen=True, slots=True, kw_only=True)
class ConnectorOverloaded(Event):
    """A connection's measured load exceeded a declared limit.

    ``quantity`` names what was measured. ``force_magnitude`` (the default) is
    the whole constraint force against ``break_force_n``. The per-axis
    quantities, checked against the opt-in ``docking_policy.break_limits``,
    are resolved about connector A's docking axis: ``normal_force`` and
    ``shear_force`` in newtons, ``bending_moment`` and ``torsion_moment`` in
    newton-metres. ``magnet_height`` is the interim release rule
    (``docking_policy.magnet_release_height_m``), in metres: the point side's
    magnets were lifted past the height at which they still hold, which stands
    in for the hold F(h) falling below the load until F(h) is modelled.
    ``measured_force_n`` and ``limit_n`` carry the value and limit in that
    quantity's unit.

    Every exceeded quantity releases the connection. That is an approximation
    for shear and torsion: a real magnetic connector such as FreeSN slips
    under excess shear or torsion and detaches only under excess normal force
    or bending. Slip under load is not modelled.
    """

    connection_id: ConnectionId
    measured_force_n: float
    limit_n: float
    released: bool = False
    quantity: str = "force_magnitude"


class EventLog:
    """Append-only, sequence-numbered log of world events."""

    __slots__ = ("_counts_by_type", "_events", "_sequences_dense")

    def __init__(self, events: Iterable[Event] = ()) -> None:
        self._events: list[Event] = list(events)
        self._counts_by_type: dict[type[Event], int] = {}
        self._sequences_dense = True
        for index, event in enumerate(self._events):
            event_type = type(event)
            self._counts_by_type[event_type] = self._counts_by_type.get(event_type, 0) + 1
            if event.sequence != index:
                self._sequences_dense = False

    def append(self, event: Event) -> Event:
        """Assign the next sequence number and append the event."""
        numbered = replace(event, sequence=len(self._events))
        self._events.append(numbered)
        event_type = type(numbered)
        self._counts_by_type[event_type] = self._counts_by_type.get(event_type, 0) + 1
        return numbered

    def extend(self, events: Iterable[Event]) -> tuple[Event, ...]:
        """Append several events in order and return them with sequence numbers."""
        return tuple(self.append(event) for event in events)

    @property
    def events(self) -> tuple[Event, ...]:
        """Return every recorded event in commit order."""
        return tuple(self._events)

    def of_kind(self, *kinds: type[Event]) -> tuple[Event, ...]:
        """Return every recorded event matching one of the given classes."""
        return tuple(event for event in self._events if isinstance(event, kinds))

    def count_of(self, *kinds: type[Event]) -> int:
        """Return how many recorded events match one of the given classes.

        Args:
            *kinds: Event classes to match, including their subclasses. Overlapping
                classes count each event once; no classes match no events.

        Returns:
            The number of matching events, including constructor-supplied events.
        """
        if any(type(kind) is not type for kind in kinds):
            # Custom instance checks can depend on event values, not just classes.
            return sum(isinstance(event, kinds) for event in self._events)
        return sum(
            count
            for event_type, count in self._counts_by_type.items()
            if issubclass(event_type, kinds)
        )

    def since(self, sequence: int) -> tuple[Event, ...]:
        """Return events whose stored sequence is at least ``sequence``.

        Args:
            sequence: Inclusive lower sequence bound. Constructor-supplied sequence
                numbers are preserved, including unordered or non-dense numbers.

        Returns:
            Matching retained events in commit order.
        """
        if self._sequences_dense:
            return tuple(self._events[max(0, sequence) :])
        return tuple(event for event in self._events if event.sequence >= sequence)

    def __len__(self) -> int:
        return len(self._events)

    def __iter__(self) -> Iterator[Event]:
        return iter(self._events)
