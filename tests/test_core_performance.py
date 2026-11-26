"""Correctness and operation bounds for core runtime projections."""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
from typing import ClassVar, cast

import pytest

from modsim_robotics.core.assemblies import AssemblyIndex
from modsim_robotics.core.entities import ConnectorLifecycleState
from modsim_robotics.core.events import (
    AssemblyMerged,
    DockCandidateDetected,
    DockFailed,
    DockFailureReason,
    Event,
    EventLog,
)
from modsim_robotics.core.ids import AssemblyId, ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.core.snapshot import BackendStateSnapshot
from modsim_robotics.core.state import WorldState, WorldStateError
from modsim_robotics.robot_packs.schema import ConnectorSpec, RobotPack
from modsim_robotics.runtime.metrics import collect_metrics


@dataclass(frozen=True, slots=True, kw_only=True)
class SpecializedFailure(DockFailed):
    """An event subclass whose inherited kind must contribute to metrics."""


class UnscannableEvents(list[Event]):
    """Retain list indexing while rejecting a full event-history traversal."""

    def __iter__(self) -> Iterator[Event]:
        raise AssertionError("query traversed retained event history")


class ComparedModuleId(str):
    """Count ordering comparisons without a machine-speed timing assertion."""

    comparisons: ClassVar[int] = 0

    def __lt__(self, other: str) -> bool:
        type(self).comparisons += 1
        return super().__lt__(other)


class ObservedConnectorSpecs(tuple[ConnectorSpec, ...]):
    """Count traversals of a reusable module type's authored connectors."""

    traversals: ClassVar[int] = 0

    def __iter__(self) -> Iterator[ConnectorSpec]:
        type(self).traversals += 1
        return super().__iter__()


class TimeFilteredEventMeta(type):
    """Exercise the existing instance-check contract for custom event classes."""

    def __instancecheck__(cls, instance: object) -> bool:
        return isinstance(instance, Event) and instance.time_s > 0.0


class TimeFilteredEvent(Event, metaclass=TimeFilteredEventMeta):
    """Match recorded event values rather than their concrete class."""


def failure() -> SpecializedFailure:
    return SpecializedFailure(
        time_s=0.0,
        connector_a=ConnectorInstanceId("generic_cube_0/front"),
        connector_b=ConnectorInstanceId("generic_cube_1/rear"),
        reason=DockFailureReason.BACKEND_REFUSED,
    )


@pytest.mark.parametrize("sequences", [(), (0, 1, 2), (7, -1, 2, 7, 0), (-1, -1, -1)])
@pytest.mark.parametrize("bound", [-10, -1, 0, 1, 2, 3, 7, 100])
def test_event_queries_preserve_constructor_sequences_and_commit_order(
    sequences: tuple[int, ...], bound: int
) -> None:
    initial = tuple(Event(time_s=0.0, sequence=number) for number in sequences)
    log = EventLog(iter(initial))
    recorded = log.append(Event(time_s=1.0, sequence=500))

    assert recorded.sequence == len(initial)
    assert log.events == (*initial, recorded)
    assert log.since(bound) == tuple(event for event in log if event.sequence >= bound)


def test_event_counts_include_subclasses_and_overlapping_class_tuples_once() -> None:
    log = EventLog((Event(time_s=0.0), failure()))
    nested_kinds = cast(type[Event], (DockFailed, (SpecializedFailure, DockFailed)))

    for merge_count in range(2):
        assert log.count_of() == 0
        assert log.count_of(Event) == len(log)
        assert log.count_of(DockFailed, SpecializedFailure, DockFailed) == 1
        assert log.count_of(Event, DockFailed) == len(log)
        assert log.count_of(nested_kinds) == 1
        assert log.count_of(AssemblyMerged) == merge_count
        log.append(AssemblyMerged(time_s=1.0, assembly_id=AssemblyId("assembly:a")))

    log.extend((failure(), failure()))
    assert log.count_of(DockFailed) == 3
    assert log.count_of(AssemblyMerged) == 2
    assert log.count_of(Event) == 6


def test_event_queries_do_not_scan_dense_retained_history(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    log = EventLog(Event(time_s=0.0, sequence=index) for index in range(10_000))
    expected = log.events[-3:]
    monkeypatch.setattr(log, "_events", UnscannableEvents(log.events))

    assert log.since(9_997) == expected
    assert log.since(10_000) == ()
    assert log.count_of(Event) == 10_000
    assert log.count_of(Event, DockFailed) == 10_000
    recorded = log.append(failure())
    assert log.count_of(DockFailed) == 1
    assert log.since(10_000) == (recorded,)


def test_event_counts_preserve_custom_instance_checks() -> None:
    log = EventLog((Event(time_s=-1.0), Event(time_s=0.0), Event(time_s=1.0)))

    assert log.count_of(TimeFilteredEvent) == len(log.of_kind(TimeFilteredEvent)) == 1
    assert log.count_of(TimeFilteredEvent, Event) == 3
    log.append(Event(time_s=2.0))
    assert log.count_of(TimeFilteredEvent) == 2


def test_disconnected_assembly_rebuild_sorts_seeds_once() -> None:
    size = 512
    module_ids = tuple(
        ModuleInstanceId(ComparedModuleId(f"module_{index:04}")) for index in reversed(range(size))
    )
    index = AssemblyIndex()
    ComparedModuleId.comparisons = 0

    index.rebuild(iter(module_ids), {})

    assert index.count == size
    assert ComparedModuleId.comparisons <= 2 * size * size.bit_length()
    assert index.assembly_of(ModuleInstanceId("module_0000")) == "assembly:module_0000"
    assert index.assembly_of(ModuleInstanceId("module_0511")) == "assembly:module_0511"


def test_connector_specs_are_indexed_once_per_type_when_lazily_read(
    example_pack: RobotPack,
) -> None:
    module_type = example_pack.hardware_catalog.module_types["generic_cube"]
    observed = ObservedConnectorSpecs(module_type.connectors)
    example_pack.hardware_catalog.module_types["generic_cube"] = module_type.model_copy(
        update={"connectors": observed}
    )
    world = WorldState.from_scene(example_pack, SceneSpec.grid("generic_cube", 10, spacing_m=0.1))
    ObservedConnectorSpecs.traversals = 0

    world.ingest(BackendStateSnapshot(time_s=0.1))
    world.ingest(BackendStateSnapshot(time_s=0.2))

    # Ingest does not resolve frames; the first read indexes the shared
    # immutable type once for every instance and subsequent sample.
    assert ObservedConnectorSpecs.traversals == 0
    assert all(connector.resolved for connector in world.connectors.values())
    assert ObservedConnectorSpecs.traversals == 1
    world.ingest(BackendStateSnapshot(time_s=0.3))
    assert all(connector.resolved for connector in world.connectors.values())
    assert ObservedConnectorSpecs.traversals == 1


def test_connector_spec_lookup_observes_catalog_replacement(example_pack: RobotPack) -> None:
    world = WorldState.from_scene(example_pack, SceneSpec.grid("generic_cube", 2, spacing_m=0.1))
    module_type = example_pack.hardware_catalog.module_types["generic_cube"]
    updated_specs = tuple(
        spec.model_copy(update={"docking_axis": (0.0, 1.0, 0.0), "approach_axis": (0.0, 0.0, 1.0)})
        for spec in module_type.connectors
    )
    example_pack.hardware_catalog.module_types["generic_cube"] = module_type.model_copy(
        update={"connectors": updated_specs}
    )

    world.ingest(BackendStateSnapshot(time_s=0.1))

    assert all(
        connector.world_docking_axis == (0.0, 1.0, 0.0)
        and connector.world_approach_axis == (0.0, 0.0, 1.0)
        for connector in world.connectors.values()
    )

    example_pack.hardware_catalog.module_types["generic_cube"] = module_type.model_copy(
        update={"connectors": ()}
    )
    world.ingest(BackendStateSnapshot(time_s=0.2))
    with pytest.raises(WorldStateError, match="module type no longer defines connector"):
        _ = world.connector(ConnectorInstanceId("generic_cube_0/front")).world_pose


def test_metrics_count_all_lifecycle_groups_and_update_after_changes(
    example_pack: RobotPack,
) -> None:
    world = WorldState.from_scene(example_pack, SceneSpec.grid("generic_cube", 2, spacing_m=0.1))
    lifecycle_states = tuple(ConnectorLifecycleState)
    for index, connector in enumerate(world.connectors.values()):
        connector.lifecycle_state = lifecycle_states[index % len(lifecycle_states)]
    world.event_log.append(failure())
    world.event_log.append(
        DockCandidateDetected(
            time_s=0.0,
            connector_a=ConnectorInstanceId("generic_cube_0/front"),
            connector_b=ConnectorInstanceId("generic_cube_1/rear"),
        )
    )

    metrics = collect_metrics(world)
    states = [connector.lifecycle_state for connector in world.connectors.values()]
    assert metrics.connector_count_total == len(states)
    assert metrics.connector_count_free == states.count(ConnectorLifecycleState.FREE)
    assert metrics.connector_count_candidate == sum(
        state
        in {
            ConnectorLifecycleState.CANDIDATE_DETECTED,
            ConnectorLifecycleState.IN_ACCEPTANCE_REGION,
        }
        for state in states
    )
    assert metrics.connector_count_docked == sum(
        state in {ConnectorLifecycleState.DOCKED, ConnectorLifecycleState.LOAD_BEARING}
        for state in states
    )
    assert metrics.docking_failure_count == metrics.docking_attempt_count == 1
    assert metrics.event_count_total == 2

    world.event_log.append(failure())
    for connector in world.connectors.values():
        connector.lifecycle_state = ConnectorLifecycleState.FREE
    updated = collect_metrics(world)
    assert updated.connector_count_free == len(world.connectors)
    assert updated.connector_count_candidate == updated.connector_count_docked == 0
    assert updated.docking_failure_count == updated.docking_attempt_count == 2
    assert updated.event_count_total == 3
