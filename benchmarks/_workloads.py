"""Validated workload fixtures shared by ASV and local profiling commands.

Setup and correctness checks stay outside measured operations. Sizes describe
one explicit dimension, rather than treating all simulation work as O(log n).
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from functools import lru_cache
from importlib.resources import files
from pathlib import Path
from typing import Any

from modsim_robotics.connectors.broadphase import candidate_pairs
from modsim_robotics.core.assemblies import AssemblyIndex
from modsim_robotics.core.events import DockFailed, DockFailureReason, Event, EventLog
from modsim_robotics.core.ids import ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.core.state import WorldState
from modsim_robotics.model_views import ModelViewFactory
from modsim_robotics.planning.assembly import minimum_assignment
from modsim_robotics.planning.models import Pose2, TimedPose
from modsim_robotics.planning.routing import (
    Footprint,
    Obstacle,
    Reservation,
    interpolate,
    swept_clear,
)
from modsim_robotics.robot_packs import LoadedRobotPack, RobotPackLoader
from modsim_robotics.runtime.inspection import build_runtime_inspector_frame
from modsim_robotics.runtime.inspection_protocol import (
    RuntimeFrame,
    decode_runtime_message,
    encode_runtime_message,
)
from modsim_robotics.runtime.inspector_runner import resolve_runtime_recipe
from modsim_robotics.runtime.metrics import DockingMetrics, collect_metrics
from modsim_robotics.runtime.session import RuntimeSession


@dataclass
class Workload:
    """One initialized operation and its independent correctness check."""

    name: str
    size: int
    dimension: str
    expected_work: str
    operation: Callable[[], object]
    validate: Callable[[object], None]
    close: Callable[[], None] = lambda: None


@lru_cache(maxsize=1)
def generic_pack() -> LoadedRobotPack:
    """Load the repository fixture, or its authoritative installed-wheel copy."""
    source = Path(__file__).resolve().parents[1] / "examples/robot_packs/generic_cube"
    if not source.is_dir():
        source = Path(str(files("modsim_robotics").joinpath("data/robot_packs/generic_cube")))
    return RobotPackLoader().load(source)


def _log(size: int) -> EventLog:
    log = EventLog()
    for index in range(size):
        event = (
            DockFailed(
                time_s=index * 0.002,
                connector_a=ConnectorInstanceId("generic_cube_0/front"),
                connector_b=ConnectorInstanceId("generic_cube_1/rear"),
                reason=DockFailureReason.GUARD_REJECTED,
            )
            if index % 4 == 0
            else Event(time_s=index * 0.002)
        )
        log.append(event)
    return log


def _nothing(_value: object) -> None:
    return None


def _assert_equal(expected: object) -> Callable[[object], None]:
    def validate(value: object) -> None:
        if value != expected:
            raise AssertionError(f"Workload result differs from expected {expected!r}")

    return validate


def _session(size: int, backend: str = "mock") -> RuntimeSession:
    loaded = generic_pack()
    options: dict[str, Any] = {"gravity": (0.0, 0.0, 0.0)} if backend == "mujoco" else {}
    return RuntimeSession.create(
        loaded, SceneSpec.grid("generic_cube", size, spacing_m=0.15), backend, **options
    )


def _events(name: str, size: int) -> Workload:
    log = _log(size)
    if name == "event-window":
        cursor = max(0, size - 4)
        return Workload(
            name,
            size,
            "retained events; four new events",
            "O(returned events) for dense logs",
            lambda: log.since(cursor),
            _assert_equal(log.events[cursor:]),
        )
    if name == "event-count":
        return Workload(
            name,
            size,
            "retained events",
            "O(distinct event classes), fixed here",
            lambda: log.count_of(Event, DockFailed),
            _assert_equal(size),
        )
    world = WorldState.from_scene(
        generic_pack().pack, SceneSpec.grid("generic_cube", 4, spacing_m=0.15)
    )
    world.event_log.extend(log)

    def validate(value: object) -> None:
        assert isinstance(value, DockingMetrics)
        assert value.event_count_total == size
        assert value.docking_failure_count == math.ceil(size / 4)
        assert value.module_count_total == 4

    return Workload(
        name,
        size,
        "retained events; four fixed modules",
        "O(modules + connectors + event classes)",
        lambda: collect_metrics(world),
        validate,
    )


def _assembly(size: int) -> Workload:
    ids = tuple(ModuleInstanceId(f"module_{index:08d}") for index in range(size))
    index = AssemblyIndex()

    def operation() -> int:
        index.rebuild(ids, {})
        return index.count

    return Workload(
        "assemblies",
        size,
        "disconnected modules",
        "O(n log n), deterministic ordering",
        operation,
        _assert_equal(size),
    )


def _state(size: int) -> Workload:
    session = _session(size)
    snapshot = session.adapter.snapshot()

    def operation() -> int:
        session.world.ingest(snapshot)
        return len(session.world.connectors)

    expected = len(session.world.connectors)
    return Workload(
        "state",
        size,
        "modules with fixed connector count",
        "O(links + joints + connectors)",
        operation,
        _assert_equal(expected),
        session.shutdown,
    )


def _protocol(size: int) -> Workload:
    session = _session(size)
    recipe = resolve_runtime_recipe(generic_pack().pack, None)
    frame = build_runtime_inspector_frame(session, recipe, ModelViewFactory())
    message = RuntimeFrame(frame=frame)

    def operation() -> object:
        return decode_runtime_message(encode_runtime_message(message))

    return Workload(
        "protocol",
        size,
        "modules per full frame",
        "O(payload bytes), plus DTO validation",
        operation,
        _assert_equal(message),
        session.shutdown,
    )


def _broadphase(name: str, size: int) -> Workload:
    dense = name == "broadphase-dense"
    positions = tuple(
        (
            ConnectorInstanceId(f"module_{index}/front"),
            (0.0 if dense else index * 0.1, 0.0, 0.0),
        )
        for index in range(size)
    )
    expected = size * (size - 1) // 2 if dense else 0

    def operation() -> int:
        return len(candidate_pairs(positions, 0.01))

    return Workload(
        name,
        size,
        "connectors in one cell" if dense else "sparse connectors",
        "O(n²) candidate output is intrinsic" if dense else "near O(n), bounded cell occupancy",
        operation,
        _assert_equal(expected),
    )


def _assignment(size: int) -> Workload:
    costs = tuple(tuple(abs(row - col) for col in range(size)) for row in range(size))
    return Workload(
        "assignment",
        size,
        "rows in square assignment matrix",
        "O(n³) worst case; fixture is easy",
        lambda: minimum_assignment(costs),
        _assert_equal(tuple(range(size))),
    )


def _reservation(size: int) -> Workload:
    path = tuple(
        TimedPose(pose=Pose2(x=index * 0.002, y=0.0, yaw=index * 0.01), time_s=index * 0.25)
        for index in range(size + 1)
    )
    reservation = Reservation("prediction", path)
    fractions = tuple(index / 9 for index in range(1, 9))
    queries = tuple((size - 1 + fraction) * 0.25 for fraction in fractions)
    # Calculate independently of the lookup; include the same floating-point
    # time subtraction as interpolation of the final interval requires.
    expected = tuple(
        interpolate(path[-2].pose, path[-1].pose, (time_s - path[-2].time_s) / 0.25)
        for time_s in queries
    )
    return Workload(
        "reservation",
        size,
        "path segments; eight queries in final segment",
        "O(log n) per lookup after O(n) immutable index construction outside timing",
        lambda: tuple(reservation.pose_at(time_s) for time_s in queries),
        _assert_equal(expected),
    )


def _routing_sweep(name: str, size: int) -> Workload:
    blocked = name == "routing-blocked"
    footprint = Footprint()
    members = tuple(Pose2(x=-index * 0.1, y=0.0) for index in range(3))
    obstacles = tuple(
        Obstacle(
            str(index),
            Pose2(x=0.0, y=0.0)
            if blocked and index == 0
            else Pose2(x=index * 0.02, y=0.6, yaw=(index % 8) * 0.1),
        )
        for index in range(size)
    )
    start, end = Pose2(x=0.0, y=0.0), Pose2(x=0.16, y=0.0)
    return Workload(
        name,
        size,
        "static obstacles; first obstacle blocks with departure; three moving members"
        if blocked
        else "static obstacles; fixed sweep distance and three moving members",
        "O(examined obstacles); first collision short-circuits"
        if blocked
        else "O(obstacles) for fixed members and samples; includes query geometry preparation",
        lambda: swept_clear(
            start,
            end,
            members=members,
            footprint=footprint,
            obstacles=obstacles,
            departure=start if blocked else None,
            start_s=0.0,
            end_s=1.0,
        ),
        _assert_equal(not blocked),
    )


def _presenter(size: int) -> Workload:
    from modsim_robotics_studio.runtime_presenter import (
        RuntimeInspectorPresenter,
        RuntimePresentation,
    )

    session = _session(2)
    for _ in range(size):
        session.world.apply(
            DockFailed(
                time_s=0.0,
                connector_a=ConnectorInstanceId("generic_cube_0/front"),
                connector_b=ConnectorInstanceId("generic_cube_1/rear"),
                reason=DockFailureReason.GUARD_REJECTED,
            )
        )
    frame = build_runtime_inspector_frame(
        session, resolve_runtime_recipe(generic_pack().pack, None), ModelViewFactory()
    )
    presenter = RuntimeInspectorPresenter()
    presenter.apply_frame(frame)
    unchanged = frame.model_copy(update={"events": (), "event_start_sequence": size})

    def validate(value: object) -> None:
        assert isinstance(value, RuntimePresentation)
        assert len(value.events) == size

    return Workload(
        "presenter",
        size,
        "retained GUI event rows; no new events",
        "history-independent refresh",
        lambda: presenter.apply_frame(unchanged),
        validate,
        session.shutdown,
    )


def _cycles(name: str, size: int) -> Workload:
    if name == "session-cycle":

        def operation() -> object:
            session = _session(size)
            try:
                session.step(0.002)
                assert len(session.world.modules) == size
            finally:
                session.shutdown()
            return None
    else:
        # Import Qt only for the explicitly selected GUI lifecycle workload.
        from PySide6.QtCore import QCoreApplication, QEvent
        from PySide6.QtWidgets import QApplication

        from modsim_robotics_studio.runtime_events import RuntimeEventLogWidget

        app = QApplication.instance() or QApplication([])

        def operation() -> object:
            widget = RuntimeEventLogWidget()
            widget.close()
            widget.deleteLater()
            QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
            app.processEvents()
            return None

    return Workload(
        name,
        size,
        "modules per session" if name == "session-cycle" else "Qt cycles",
        "bounded retained memory after teardown",
        operation,
        _nothing,
    )


WORKLOADS = (
    "event-window",
    "event-count",
    "metrics",
    "assemblies",
    "state",
    "protocol",
    "broadphase-sparse",
    "broadphase-dense",
    "assignment",
    "reservation",
    "routing-sweep",
    "routing-blocked",
    "presenter",
    "session-cycle",
    "gui-cycle",
)


def make_workload(name: str, size: int) -> Workload:
    """Create one positive-sized workload; the caller must invoke ``close``."""
    if isinstance(size, bool) or size < 1:
        raise ValueError("workload size must be a positive integer")
    if name == "gui-cycle" and size != 1:
        raise ValueError("gui-cycle creates one widget; use --iterations to scale lifecycle cycles")
    if name in {"event-window", "event-count", "metrics"}:
        return _events(name, size)
    if name == "assemblies":
        return _assembly(size)
    if name == "state":
        return _state(size)
    if name == "protocol":
        return _protocol(size)
    if name.startswith("broadphase-") and name in WORKLOADS:
        return _broadphase(name, size)
    if name == "assignment":
        return _assignment(size)
    if name == "reservation":
        return _reservation(size)
    if name in {"routing-sweep", "routing-blocked"}:
        return _routing_sweep(name, size)
    if name == "presenter":
        return _presenter(size)
    if name in {"session-cycle", "gui-cycle"}:
        return _cycles(name, size)
    raise ValueError(f"unknown workload: {name}")
