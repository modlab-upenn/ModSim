# pyright: reportPrivateUsage=false
"""Differential geometry, occupancy, and work bounds for route-local preparation."""

from __future__ import annotations

import math
import random
import tracemalloc
from dataclasses import asdict, astuple, dataclass, field, fields, replace
from typing import TypedDict

import pytest

from modsim_robotics.planning import routing
from modsim_robotics.planning.models import Pose2, TimedPose
from modsim_robotics.planning.routing import (
    Footprint,
    Obstacle,
    Reservation,
    RouteConfig,
    RouteUnavailable,
)


def _legacy_penetration(a: Pose2, b: Pose2, footprint: Footprint) -> float:
    ca, sa, cb, sb = math.cos(a.yaw), math.sin(a.yaw), math.cos(b.yaw), math.sin(b.yaw)
    dx = b.x + cb * footprint.center_x - a.x - ca * footprint.center_x
    dy = b.y + sb * footprint.center_x - a.y - sa * footprint.center_x
    hx, hy = footprint.half_x + footprint.margin, footprint.half_y + footprint.margin
    return min(
        hx * abs(ca * x + sa * y)
        + hy * abs(-sa * x + ca * y)
        + hx * abs(cb * x + sb * y)
        + hy * abs(-sb * x + cb * y)
        - abs(dx * x + dy * y)
        for x, y in ((ca, sa), (-sa, ca), (cb, sb), (-sb, cb))
    )


def _legacy_pose_at(reservation: Reservation, time_s: float) -> Pose2:
    if not reservation.path:
        raise ValueError("a reservation needs a path")
    for a, b in zip(reservation.path, reservation.path[1:], strict=False):
        if time_s <= b.time_s:
            fraction = max(0.0, (time_s - a.time_s) / max(1e-9, b.time_s - a.time_s))
            return routing.interpolate(a.pose, b.pose, min(1.0, fraction))
    return reservation.path[-1].pose


def _legacy_swept_clear(
    start: Pose2,
    end: Pose2,
    *,
    members: tuple[Pose2, ...],
    footprint: Footprint,
    obstacles: tuple[Obstacle, ...],
    reservations: tuple[Reservation, ...] = (),
    start_s: float = 0.0,
    end_s: float = 1.0,
    departure: Pose2 | None = None,
    pivot_offset_m: float | None = None,
    allow_escape: bool = False,
) -> bool:
    radius = max((math.hypot(m.x, m.y) for m in members), default=0.0) + 0.08
    distance = start.distance(end) + radius * abs(routing.angle_delta(end.yaw, start.yaw))
    steps = max(1, math.ceil(distance / 0.008), math.ceil((end_s - start_s) / 0.25))
    for index in range(steps + 1):
        fraction = index / steps
        pose = routing.interpolate_about_axle(
            start, end, fraction, footprint.center_x if pivot_offset_m is None else pivot_offset_m
        )
        time_s = start_s + (end_s - start_s) * fraction
        for relative in members:
            body = pose.compose(relative)
            for obstacle in obstacles:
                allowance = 0.0
                if departure is not None:
                    initial = _legacy_penetration(
                        departure.compose(relative), obstacle.pose, footprint
                    )
                    if initial > 0.0 and (initial <= 0.006 or allow_escape):
                        allowance = initial + 0.0005
                if _legacy_penetration(body, obstacle.pose, footprint) > allowance:
                    return False
            for reservation in reservations:
                other = _legacy_pose_at(reservation, time_s)
                if any(
                    _legacy_penetration(body, other.compose(m), footprint) > 0
                    for m in reservation.members
                ):
                    return False
    return True


def _prepared_penetration(a: Pose2, b: Pose2, footprint: Footprint) -> float:
    return routing._penetration(
        routing._rectangle(a, footprint),
        routing._rectangle(b, footprint),
        footprint.half_x + footprint.margin,
        footprint.half_y + footprint.margin,
    )


def test_prepared_sat_matches_original_bit_for_bit_on_seeded_poses() -> None:
    rng = random.Random(620143)
    for _ in range(4000):
        footprint = Footprint(
            half_x=rng.uniform(0.001, 0.1),
            half_y=rng.uniform(0.001, 0.1),
            center_x=rng.uniform(-0.2, 0.2),
            margin=rng.uniform(0.0, 0.01),
        )
        a, b = (
            Pose2(x=rng.uniform(-2.0, 2.0), y=rng.uniform(-2.0, 2.0), yaw=rng.uniform(-1e8, 1e8))
            for _ in range(2)
        )
        expected = _legacy_penetration(a, b, footprint)
        assert _prepared_penetration(a, b, footprint).hex() == expected.hex()
        assert routing.penetration(a, b, footprint).hex() == expected.hex()


@pytest.mark.parametrize("yaw", [0.0, 1e-14, math.pi / 2, math.pi, -math.pi, 1e6])
@pytest.mark.parametrize("offset", [-0.1, 0.0, 0.033])
def test_prepared_sat_preserves_touching_and_adjacent_float_boundaries(
    yaw: float,
    offset: float,
) -> None:
    footprint = Footprint(half_x=0.0625, half_y=0.03125, center_x=offset, margin=0.0)
    a = Pose2(x=0.0, y=0.0, yaw=yaw)
    for distance in (
        0.0,
        0.119,
        0.125,
        math.nextafter(0.125, -math.inf),
        math.nextafter(0.125, math.inf),
        0.125 + 1e-6,
    ):
        b = Pose2(x=distance * math.cos(yaw), y=distance * math.sin(yaw), yaw=yaw)
        assert (
            _prepared_penetration(a, b, footprint).hex()
            == _legacy_penetration(a, b, footprint).hex()
        )


@pytest.mark.parametrize(
    "times",
    [(), (0.0,), (0.0, 0.0, 1e-12, 2.0, 2.0, 5.0), (5.0, 0.0, 2.0, 3.0), (5.0, 2.0, 4.0, 1.0)],
)
def test_reservation_lookup_preserves_first_interval_for_unusual_times(
    times: tuple[float, ...],
) -> None:
    reservation = Reservation(
        "times",
        tuple(
            TimedPose(time_s=t, pose=Pose2(x=i * 0.2, y=-i * 0.03, yaw=i * 1.1))
            for i, t in enumerate(times)
        ),
    )
    queries = (-math.inf, -1.0, 0.0, 1e-13, 1e-12, 0.5, 2.0, 3.0, 5.0, math.inf, math.nan, 10**1000)
    for time_s in (
        *queries,
        *(math.nextafter(t, direction) for t in times for direction in (-math.inf, math.inf)),
    ):
        if not times:
            with pytest.raises(ValueError, match="needs a path"):
                reservation.pose_at(time_s)
        else:
            assert reservation.pose_at(time_s) == _legacy_pose_at(reservation, time_s)


def test_reservation_lookup_has_logarithmic_comparison_work() -> None:
    class CountedTime(float):
        comparisons = 0

        def __lt__(self, other: float) -> bool:
            CountedTime.comparisons += 1
            return super().__lt__(other)

        def __le__(self, other: float) -> bool:
            CountedTime.comparisons += 1
            return super().__le__(other)

    reservation = Reservation(
        "long",
        tuple(
            TimedPose.model_construct(time_s=CountedTime(i), pose=Pose2(x=i * 0.01, y=0.0))
            for i in range(4097)
        ),
    )
    reservation.pose_at(0.0)  # Lazy O(path length) index setup is outside query work.
    CountedTime.comparisons = 0
    actual = reservation.pose_at(4095.5)
    assert CountedTime.comparisons <= 13
    assert actual == _legacy_pose_at(reservation, 4095.5)


def test_reservation_retains_three_field_dataclass_round_trips_and_replacement() -> None:
    path = (
        TimedPose(time_s=0.0, pose=Pose2(x=0.0, y=0.0)),
        TimedPose(time_s=2.0, pose=Pose2(x=0.2, y=0.0)),
    )
    reservation = Reservation("original", path)
    expected_dict = {"id": reservation.id, "path": path, "members": reservation.members}
    expected_tuple = (reservation.id, path, reservation.members)
    original_hash, original_repr = hash(reservation), repr(reservation)
    assert "_end_times" not in reservation.__dict__
    for _ in range(2):
        assert tuple(item.name for item in fields(reservation)) == ("id", "path", "members")
        assert asdict(reservation) == expected_dict
        assert astuple(reservation) == expected_tuple
        assert Reservation(**asdict(reservation)) == reservation
        assert Reservation(*astuple(reservation)) == reservation
        assert hash(reservation) == original_hash
        assert repr(reservation) == original_repr
        assert reservation.pose_at(1.0) == _legacy_pose_at(reservation, 1.0)

    replacement_path = (
        TimedPose(time_s=0.0, pose=Pose2(x=0.0, y=0.0)),
        TimedPose(time_s=4.0, pose=Pose2(x=0.8, y=0.0)),
    )
    replacement = replace(reservation, id="replacement", path=replacement_path)
    assert "_end_times" not in replacement.__dict__
    assert replacement.pose_at(1.0) == Pose2(x=0.2, y=0.0)
    assert reservation.pose_at(1.0) == Pose2(x=0.1, y=0.0)
    assert replacement._end_times == (4.0,)
    assert reservation._end_times == (2.0,)


class _SweepOptions(TypedDict):
    members: tuple[Pose2, ...]
    footprint: Footprint
    obstacles: tuple[Obstacle, ...]
    reservations: tuple[Reservation, ...]
    start_s: float
    end_s: float
    departure: Pose2 | None
    pivot_offset_m: float | None
    allow_escape: bool


def test_seeded_sweeps_match_original_for_dense_static_and_reserved_occupancy() -> None:
    rng = random.Random(201101)
    for case in range(96):
        footprint = Footprint(half_x=0.02, half_y=0.03, center_x=rng.uniform(-0.05, 0.05))
        start = Pose2(x=rng.uniform(-0.1, 0.1), y=0.0, yaw=rng.uniform(-math.pi, math.pi))
        end = Pose2(
            x=start.x + rng.uniform(-0.15, 0.15),
            y=rng.uniform(-0.1, 0.1),
            yaw=start.yaw + rng.uniform(-2.0, 2.0),
        )
        members = tuple(Pose2(x=-i * 0.09, y=i * 0.01, yaw=i * 0.2) for i in range(case % 4))
        obstacles = tuple(
            Obstacle(
                str(i),
                Pose2(
                    x=rng.uniform(-0.3, 0.3),
                    y=rng.uniform(0.5, 0.8),
                    yaw=rng.uniform(-math.pi, math.pi),
                ),
            )
            for i in range(24)
        )
        if case % 3:
            obstacles += (Obstacle("near", Pose2(x=start.x + 0.04, y=0.04, yaw=end.yaw)),)
        times = (0.0, 0.0, 2.0, 5.0) if case % 2 else (3.0, 1.0, 4.0, 2.0)
        reservation = Reservation(
            "moving",
            tuple(
                TimedPose(time_s=t, pose=Pose2(x=i * 0.05, y=0.7 if case % 4 else 0.0, yaw=i * 0.2))
                for i, t in enumerate(times)
            ),
            members or (Pose2(x=0.0, y=0.0),),
        )
        start_s, end_s = ((0.0, 2.0), (5.0, 5.0), (6.0, 1.0), (-1.0, 0.0))[case % 4]
        options = _SweepOptions(
            members=members,
            footprint=footprint,
            obstacles=obstacles,
            reservations=(reservation,),
            start_s=start_s,
            end_s=end_s,
            departure=start if case % 2 else None,
            pivot_offset_m=(None, -0.01, 0.05)[case % 3],
            allow_escape=bool(case % 3),
        )
        assert routing.swept_clear(start, end, **options) == _legacy_swept_clear(
            start, end, **options
        )


@dataclass(frozen=True)
class _RouteCase:
    start: Pose2
    goal: Pose2
    footprint: Footprint = field(
        default_factory=lambda: Footprint(half_x=0.025, half_y=0.025, center_x=0.0)
    )
    members: tuple[Pose2, ...] = (Pose2(x=0.0, y=0.0),)
    obstacles: tuple[Obstacle, ...] = ()
    reservations: tuple[Reservation, ...] = ()
    escape: bool = False
    bounds: int = 500


@pytest.mark.parametrize(
    "case",
    [
        _RouteCase(
            Pose2(x=0.0, y=0.0),
            Pose2(x=0.3, y=0.0, yaw=math.pi / 2),
            obstacles=(Obstacle("block", Pose2(x=0.15, y=0.0)),),
        ),
        _RouteCase(
            Pose2(x=0.0, y=0.0, yaw=0.2),
            Pose2(x=0.2, y=0.05, yaw=0.4),
            members=(Pose2(x=0.0, y=0.0), Pose2(x=-0.1, y=0.0)),
        ),
        _RouteCase(
            Pose2(x=0.0, y=0.0),
            Pose2(x=0.2, y=0.0),
            reservations=(
                Reservation(
                    "crossing",
                    (
                        TimedPose(time_s=0.0, pose=Pose2(x=0.1, y=-0.1)),
                        TimedPose(time_s=5.0, pose=Pose2(x=0.1, y=0.1)),
                    ),
                ),
            ),
        ),
        _RouteCase(
            Pose2(x=0.238694, y=0.032279, yaw=-0.959187),
            Pose2(x=0.6, y=0.2),
            footprint=Footprint(center_x=0.034458),
            obstacles=(Obstacle("parent", Pose2(x=0.120010, y=-0.000007, yaw=-0.000059)),),
            escape=True,
            bounds=1000,
        ),
        _RouteCase(
            Pose2(x=0.0, y=0.0),
            Pose2(x=0.3, y=0.0),
            obstacles=(Obstacle("blocked", Pose2(x=0.0, y=0.0)),),
            bounds=5,
        ),
    ],
)
def test_complete_routes_and_bounded_failures_match_original_collision_checks(
    monkeypatch: pytest.MonkeyPatch,
    case: _RouteCase,
) -> None:
    def run() -> tuple[TimedPose, ...] | str:
        try:
            return routing.plan_route(
                case.start,
                case.goal,
                footprint=case.footprint,
                members=case.members,
                obstacles=case.obstacles,
                reservations=case.reservations,
                allow_existing_overlap_escape=case.escape,
                config=RouteConfig(max_expansions=case.bounds, max_slots=30),
            )
        except RouteUnavailable as error:
            return str(error)

    actual = run()
    assert isinstance(actual, str) is (case.bounds == 5)

    def original_clear(
        _self: routing._SweepContext,
        start: Pose2,
        end: Pose2,
        *,
        start_s: float,
        end_s: float,
        departure: Pose2 | None,
        pivot_offset_m: float | None,
        allow_escape: bool,
    ) -> bool:
        return _legacy_swept_clear(
            start,
            end,
            footprint=case.footprint,
            members=case.members,
            obstacles=case.obstacles,
            reservations=case.reservations,
            start_s=start_s,
            end_s=end_s,
            departure=departure,
            pivot_offset_m=pivot_offset_m,
            allow_escape=allow_escape,
        )

    monkeypatch.setattr(routing._SweepContext, "clear", original_clear)
    assert run() == actual


def test_route_context_reuses_geometry_and_replaces_its_departure_budget(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    footprint = Footprint(center_x=0.033)
    start, end = Pose2(x=0.0, y=0.0), Pose2(x=0.02, y=0.0)
    members = tuple(Pose2(x=-i * 0.1, y=0.0) for i in range(3))
    obstacles = tuple(Obstacle(str(i), Pose2(x=i * 0.1, y=1.0)) for i in range(24))
    preparations = 0
    original_rectangle = routing._rectangle

    def prepare(pose: Pose2, dimensions: Footprint) -> routing._Rectangle:
        nonlocal preparations
        preparations += 1
        return original_rectangle(pose, dimensions)

    monkeypatch.setattr(routing, "_rectangle", prepare)
    context = routing._SweepContext(members, footprint, obstacles, ())
    assert preparations == 0
    samples = max(1, math.ceil(start.distance(end) / 0.008), math.ceil(0.5 / 0.25)) + 1
    for index, departure in enumerate((start, start, end, None)):
        before = preparations
        assert context.clear(
            start,
            end,
            start_s=0.0,
            end_s=0.5,
            departure=departure,
            pivot_offset_m=None,
            allow_escape=True,
        )
        # Every original sweep sample and body still receives a rectangle.
        expected = samples * len(members)
        if index == 0:
            expected += len(obstacles)
        if index in (0, 2):
            expected += len(members)
        assert preparations - before == expected
        assert context._departure is departure
        assert len(context._obstacle_rectangles) == len(obstacles)
        assert len(context._allowances) == (len(members) if departure is not None else 0)
        assert all(len(row) == len(obstacles) for row in context._allowances)


@pytest.mark.parametrize("obstacle_count", [10, 10000])
@pytest.mark.parametrize("with_departure", [False, True])
@pytest.mark.parametrize("empty_members", [False, True])
def test_first_hit_and_empty_members_prepare_only_visited_geometry(
    monkeypatch: pytest.MonkeyPatch,
    obstacle_count: int,
    with_departure: bool,
    empty_members: bool,
) -> None:
    start = Pose2(x=0.0, y=0.0)
    obstacles = (
        Obstacle("first", start),
        *(Obstacle(str(i), Pose2(x=float(i), y=1.0)) for i in range(1, obstacle_count)),
    )
    preparations = tests = 0
    original_rectangle, original_penetration = routing._rectangle, routing._penetration

    def prepare(pose: Pose2, dimensions: Footprint) -> routing._Rectangle:
        nonlocal preparations
        preparations += 1
        return original_rectangle(pose, dimensions)

    def penetrate(a: routing._Rectangle, b: routing._Rectangle, hx: float, hy: float) -> float:
        nonlocal tests
        tests += 1
        return original_penetration(a, b, hx, hy)

    monkeypatch.setattr(routing, "_rectangle", prepare)
    monkeypatch.setattr(routing, "_penetration", penetrate)
    context = routing._SweepContext(() if empty_members else (start,), Footprint(), obstacles, ())
    assert preparations == tests == 0
    assert context._obstacle_rectangles == context._allowances == context._departure_bodies == []
    departure = Pose2(x=1.0, y=1.0) if with_departure else None
    assert (
        context.clear(
            start,
            start,
            start_s=0.0,
            end_s=0.0,
            departure=departure,
            pivot_offset_m=None,
            allow_escape=False,
        )
        is empty_members
    )
    assert preparations == (0 if empty_members else 2 + int(with_departure))
    assert tests == (0 if empty_members else 1 + int(with_departure))
    assert len(context._obstacle_rectangles) == (0 if empty_members else 1)
    assert len(context._allowances) == int(with_departure and not empty_members)
    assert all(len(row) == 1 for row in context._allowances)

    if not empty_members:
        # The same departure reuses both the first obstacle and overlap budget.
        preparations = tests = 0
        assert not context.clear(
            start,
            start,
            start_s=0.0,
            end_s=0.0,
            departure=departure,
            pivot_offset_m=None,
            allow_escape=False,
        )
        assert preparations == tests == 1


def test_departure_policy_invalidation_keeps_static_prefix_and_sat_visit_order(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    start, departure = Pose2(x=0.0, y=0.0), Pose2(x=1.0, y=1.0)
    obstacles = (
        Obstacle("clear", Pose2(x=-1.0, y=3.0)),
        Obstacle("blocked", start),
        Obstacle("unvisited", Pose2(x=2.0, y=3.0)),
    )
    context = routing._SweepContext((start,), Footprint(), obstacles, ())
    visits: list[tuple[float, float]] = []
    original_penetration = routing._penetration

    def penetrate(a: routing._Rectangle, b: routing._Rectangle, hx: float, hy: float) -> float:
        visits.append((a.x, b.x))
        return original_penetration(a, b, hx, hy)

    monkeypatch.setattr(routing, "_penetration", penetrate)
    queries = (
        (departure, False),
        (departure, False),
        (departure, True),
        (Pose2(x=1.0, y=1.0), True),
        (None, True),
    )
    for index, (query_departure, allow_escape) in enumerate(queries):
        visits.clear()
        assert not context.clear(
            start,
            start,
            start_s=0.0,
            end_s=0.0,
            departure=query_departure,
            pivot_offset_m=None,
            allow_escape=allow_escape,
        )
        assert visits == (
            [(1.0, -1.0), (0.0, -1.0), (1.0, 0.0), (0.0, 0.0)]
            if index in (0, 2, 3)
            else [(0.0, -1.0), (0.0, 0.0)]
        )
        assert len(context._obstacle_rectangles) == 2
        assert [len(row) for row in context._allowances] == (
            [2] if query_departure is not None else []
        )


def test_static_collision_keeps_precedence_over_an_empty_reservation_path() -> None:
    start = Pose2(x=0.0, y=0.0)
    empty = Reservation("empty", ())
    options = _SweepOptions(
        members=(start,),
        footprint=Footprint(),
        obstacles=(Obstacle("block", start),),
        reservations=(empty,),
        start_s=0.0,
        end_s=1.0,
        departure=None,
        pivot_offset_m=None,
        allow_escape=False,
    )
    assert not routing.swept_clear(start, start, **options)
    options["obstacles"] = ()
    with pytest.raises(ValueError, match="needs a path"):
        routing.swept_clear(start, start, **options)


@pytest.mark.parametrize("empty_members", [False, True])
def test_unvisited_reservations_do_not_add_linear_scratch_allocation(empty_members: bool) -> None:
    start = Pose2(x=0.0, y=0.0)
    members = () if empty_members else (start,)
    obstacles = (Obstacle("static blocker", start),)
    empty = Reservation("never reached", ())
    peaks: list[int] = []
    for count in (10, 10000):
        reservations = (empty,) * count
        tracemalloc.start()
        try:
            assert (
                routing.swept_clear(
                    start,
                    start,
                    members=members,
                    footprint=Footprint(),
                    obstacles=obstacles,
                    reservations=reservations,
                )
                is empty_members
            )
            peaks.append(tracemalloc.get_traced_memory()[1])
        finally:
            tracemalloc.stop()
    # Increasing only unvisited reservations must not allocate a full occupancy
    # table. One page permits fixed bookkeeping noise between the two calls.
    assert peaks[1] <= peaks[0] + 4096


def test_first_reserved_collision_prepares_only_visited_reservation_and_member_prefixes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    start = Pose2(x=0.0, y=0.0)
    footprint = Footprint()
    path = (TimedPose(time_s=0.0, pose=start),)
    preparations = tests = queries = 0
    original_rectangle, original_penetration = routing._rectangle, routing._penetration
    original_pose_at = Reservation.pose_at

    def prepare(pose: Pose2, dimensions: Footprint) -> routing._Rectangle:
        nonlocal preparations
        preparations += 1
        return original_rectangle(pose, dimensions)

    def penetrate(a: routing._Rectangle, b: routing._Rectangle, hx: float, hy: float) -> float:
        nonlocal tests
        tests += 1
        return original_penetration(a, b, hx, hy)

    def query(instance: Reservation, time_s: float) -> Pose2:
        nonlocal queries
        queries += 1
        return original_pose_at(instance, time_s)

    monkeypatch.setattr(routing, "_rectangle", prepare)
    monkeypatch.setattr(routing, "_penetration", penetrate)
    monkeypatch.setattr(Reservation, "pose_at", query)
    peaks: list[int] = []
    for member_count, reservation_count in ((10, 1), (10000, 1), (10, 10000)):
        reservation = Reservation("first member blocks", path, (start,) * member_count)
        reservations = (reservation,) * reservation_count
        preparations = tests = queries = 0
        tracemalloc.start()
        try:
            assert not routing.swept_clear(
                start,
                start,
                members=(start,),
                footprint=footprint,
                obstacles=(),
                reservations=reservations,
                start_s=0.0,
                end_s=0.0,
            )
            peaks.append(tracemalloc.get_traced_memory()[1])
        finally:
            tracemalloc.stop()
        assert preparations == 2  # Moving body and reserved member zero only.
        assert tests == 1
        assert queries == 1
    assert max(peaks[1:]) <= peaks[0] + 4096


def test_reserved_member_geometry_and_pose_are_reused_across_moving_members(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    start = Pose2(x=0.0, y=0.0)
    moving = tuple(Pose2(x=-i * 0.1, y=0.0) for i in range(3))
    reserved = tuple(Pose2(x=i * 0.1, y=0.0) for i in range(4))
    reservation = Reservation(
        "clear reservation",
        (TimedPose(time_s=0.0, pose=Pose2(x=0.0, y=1.0)),),
        reserved,
    )
    preparations = tests = queries = 0
    original_rectangle, original_penetration = routing._rectangle, routing._penetration
    original_pose_at = Reservation.pose_at

    def prepare(pose: Pose2, dimensions: Footprint) -> routing._Rectangle:
        nonlocal preparations
        preparations += 1
        return original_rectangle(pose, dimensions)

    def penetrate(a: routing._Rectangle, b: routing._Rectangle, hx: float, hy: float) -> float:
        nonlocal tests
        tests += 1
        return original_penetration(a, b, hx, hy)

    def query(instance: Reservation, time_s: float) -> Pose2:
        nonlocal queries
        queries += 1
        return original_pose_at(instance, time_s)

    monkeypatch.setattr(routing, "_rectangle", prepare)
    monkeypatch.setattr(routing, "_penetration", penetrate)
    monkeypatch.setattr(Reservation, "pose_at", query)
    assert routing.swept_clear(
        start,
        start,
        members=moving,
        footprint=Footprint(),
        obstacles=(),
        reservations=(reservation,),
        start_s=0.0,
        end_s=0.0,
    )
    samples = 2
    assert queries == samples
    assert preparations == samples * (len(moving) + len(reserved))
    assert tests == samples * len(moving) * len(reserved)
