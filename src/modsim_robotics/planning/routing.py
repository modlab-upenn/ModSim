"""Bounded space-time A* with oriented assembly footprints and swept checks.

Reservations are predictions, not a physics guarantee. The runtime checks measured
clearance and renews reservations before following further route segments.
"""

from __future__ import annotations

import heapq
import math
from bisect import bisect_left
from dataclasses import dataclass
from functools import cached_property
from itertools import count, pairwise
from typing import Literal, TypeAlias, cast

from modsim_robotics.planning.models import Pose2, TimedPose

State: TypeAlias = tuple[int, int, int, int]


def angle_delta(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def interpolate(a: Pose2, b: Pose2, fraction: float) -> Pose2:
    return Pose2(
        x=a.x + (b.x - a.x) * fraction,
        y=a.y + (b.y - a.y) * fraction,
        yaw=a.yaw + angle_delta(b.yaw, a.yaw) * fraction,
    )


def interpolate_about_axle(a: Pose2, b: Pose2, fraction: float, offset: float) -> Pose2:
    center = Pose2(x=offset, y=0.0)
    return interpolate(a.compose(center), b.compose(center), fraction).compose(
        Pose2(x=-offset, y=0.0)
    )


@dataclass(frozen=True)
class Footprint:
    half_x: float = 0.044
    half_y: float = 0.044
    center_x: float = 0.033
    margin: float = 0.002

    def __post_init__(self) -> None:
        if not all(
            math.isfinite(v) for v in (self.half_x, self.half_y, self.center_x, self.margin)
        ):
            raise ValueError("footprint dimensions must be finite")
        if min(self.half_x, self.half_y) <= 0 or self.margin < 0:
            raise ValueError("footprint extents must be positive and margin nonnegative")


@dataclass(frozen=True)
class Obstacle:
    id: str
    pose: Pose2


@dataclass(frozen=True)
class Reservation:
    """Immutable assembly occupancy in world metres and simulation seconds.

    Args:
        id: Identifier of the moving assembly or action.
        path: Reference-root poses and simulation times. Authored order is kept,
            including repeated or decreasing times. The first occupancy lookup
            lazily prepares a path-owned index in O(path length). Subsequent
            monotone-endpoint queries use O(log path length) lookup; unordered
            endpoints retain ordered scans.
        members: Member-root poses relative to the reference root, in metres and
            radians. Defaults to a single member at the reference origin.
    """

    id: str
    path: tuple[TimedPose, ...]
    members: tuple[Pose2, ...] = (Pose2(x=0.0, y=0.0),)

    @cached_property
    def _end_times(self) -> tuple[float, ...] | None:
        """Lazily index monotone endpoints without changing dataclass fields."""
        endpoints = tuple(point.time_s for point in self.path[1:])
        monotone = all(math.isfinite(t) for t in endpoints) and all(
            a <= b for a, b in pairwise(endpoints)
        )
        return endpoints if monotone else None

    def pose_at(self, time_s: float) -> Pose2:
        """Interpolate the first matching interval and hold terminal occupancy.

        Args:
            time_s: Requested simulation time in seconds. Times before a matched
                interval clamp to its start; times beyond all endpoints hold the
                final pose. Repeated endpoints select the first matching interval.

        Returns:
            Reference-root world pose in metres and radians; the reservation and
            its immutable path remain unchanged. The first lookup lazily prepares
            an instance-local endpoint index; subsequent calls reuse it.

        Raises:
            ValueError: The reservation path is empty.
        """
        if not self.path:
            raise ValueError("a reservation needs a path")
        if self._end_times is not None:
            # NaN never satisfies the legacy interval comparison.
            index = (
                len(self._end_times) if time_s != time_s else bisect_left(self._end_times, time_s)
            )
            if index == len(self._end_times):
                return self.path[-1].pose
            a, b = self.path[index], self.path[index + 1]
            fraction = max(0.0, (time_s - a.time_s) / max(1e-9, b.time_s - a.time_s))
            return interpolate(a.pose, b.pose, min(1.0, fraction))
        for a, b in zip(self.path, self.path[1:], strict=False):
            if time_s <= b.time_s:
                fraction = max(0.0, (time_s - a.time_s) / max(1e-9, b.time_s - a.time_s))
                return interpolate(a.pose, b.pose, min(1.0, fraction))
        return self.path[-1].pose


def penetration(a: Pose2, b: Pose2, footprint: Footprint) -> float:
    """Signed rectangle penetration via separating axes; negative means clear."""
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


@dataclass(frozen=True, slots=True)
class _Rectangle:
    """SAT inputs prepared once per pose, with the original arithmetic order."""

    x: float
    y: float
    c: float
    s: float
    offset_x: float
    offset_y: float
    center_x: float
    center_y: float
    xx: float
    xy: float
    yx: float
    yy: float


def _rectangle(pose: Pose2, footprint: Footprint) -> _Rectangle:
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    ox, oy = c * footprint.center_x, s * footprint.center_x
    hx, hy = footprint.half_x + footprint.margin, footprint.half_y + footprint.margin
    return _Rectangle(
        pose.x,
        pose.y,
        c,
        s,
        ox,
        oy,
        pose.x + ox,
        pose.y + oy,
        hx * abs(c * c + s * s),
        hy * abs(-s * c + c * s),
        hx * abs(c * -s + s * c),
        hy * abs(-s * -s + c * c),
    )


def _penetration(a: _Rectangle, b: _Rectangle, hx: float, hy: float) -> float:
    """Evaluate all four original separating axes without repeated trig."""
    ca, sa, cb, sb = a.c, a.s, b.c, b.s
    # Keep the subtraction order: subtracting precomputed world centres instead
    # changes last-bit results at touching/overlap allowance boundaries.
    dx = b.center_x - a.x - a.offset_x
    dy = b.center_y - a.y - a.offset_y
    xx = abs(ca * cb + sa * sb)
    xy = abs(ca * -sb + sa * cb)
    yx = abs(-sa * cb + ca * sb)
    yy = abs(-sa * -sb + ca * cb)
    return min(
        a.xx + a.xy + hx * xx + hy * xy - abs(dx * ca + dy * sa),
        a.yx + a.yy + hx * yx + hy * yy - abs(dx * -sa + dy * ca),
        hx * xx + hy * yx + b.xx + b.xy - abs(dx * cb + dy * sb),
        hx * xy + hy * yy + b.yx + b.yy - abs(dx * -sb + dy * cb),
    )


class _SweepContext:
    """Geometry shared by one route or one measured sweep, never globally cached."""

    def __init__(
        self,
        members: tuple[Pose2, ...],
        footprint: Footprint,
        obstacles: tuple[Obstacle, ...],
        reservations: tuple[Reservation, ...],
    ) -> None:
        self.members = members
        self.footprint = footprint
        self.reservations = reservations
        self.obstacles = obstacles
        # Obstacles are always visited in order. Retaining only the examined
        # prefix keeps first-hit rejection independent of unvisited obstacles.
        self._obstacle_rectangles: list[_Rectangle] = []
        self.hx = footprint.half_x + footprint.margin
        self.hy = footprint.half_y + footprint.margin
        self.radius = max((math.hypot(m.x, m.y) for m in members), default=0.0) + 0.08
        self._departure: Pose2 | None = None
        self._allow_escape = False
        self._allowances: list[list[float]] = []
        self._departure_bodies: list[_Rectangle] = []

    def _set_departure(self, departure: Pose2 | None, allow_escape: bool) -> None:
        # At most one departure is retained. Ordinary routes share their start;
        # recovery replaces this entry as it examines a different primitive.
        if departure is self._departure and allow_escape == self._allow_escape:
            return
        self._departure, self._allow_escape = departure, allow_escape
        self._allowances.clear()
        self._departure_bodies.clear()

    def clear(
        self,
        start: Pose2,
        end: Pose2,
        *,
        start_s: float,
        end_s: float,
        departure: Pose2 | None,
        pivot_offset_m: float | None,
        allow_escape: bool,
    ) -> bool:
        distance = start.distance(end) + self.radius * abs(angle_delta(end.yaw, start.yaw))
        steps = max(1, math.ceil(distance / 0.008), math.ceil((end_s - start_s) / 0.25))
        self._set_departure(departure, allow_escape)
        for index in range(steps + 1):
            fraction = index / steps
            pose = interpolate_about_axle(
                start,
                end,
                fraction,
                self.footprint.center_x if pivot_offset_m is None else pivot_offset_m,
            )
            time_s = start_s + (end_s - start_s) * fraction
            # Occupancy is shared across moving members only at this sample.
            # Each reached reservation retains only its examined member prefix,
            # preserving static, reservation, and reserved-member short circuits.
            occupancy: list[tuple[Pose2, list[_Rectangle]]] = []
            for member_index, relative in enumerate(self.members):
                body = _rectangle(pose.compose(relative), self.footprint)
                row: list[float] | None = None
                if departure is not None and self.obstacles:
                    if member_index == len(self._allowances):
                        self._allowances.append([])
                        self._departure_bodies.append(
                            _rectangle(departure.compose(relative), self.footprint)
                        )
                    row = self._allowances[member_index]
                for obstacle_index, obstacle in enumerate(self.obstacles):
                    if obstacle_index == len(self._obstacle_rectangles):
                        self._obstacle_rectangles.append(_rectangle(obstacle.pose, self.footprint))
                    rectangle = self._obstacle_rectangles[obstacle_index]
                    allowance = 0.0
                    if row is not None:
                        if obstacle_index == len(row):
                            initial = _penetration(
                                self._departure_bodies[member_index], rectangle, self.hx, self.hy
                            )
                            row.append(
                                initial + 0.0005
                                if initial > 0.0 and (initial <= 0.006 or allow_escape)
                                else 0.0
                            )
                        allowance = row[obstacle_index]
                    if _penetration(body, rectangle, self.hx, self.hy) > allowance:
                        return False
                for reservation_index, reservation in enumerate(self.reservations):
                    if reservation_index == len(occupancy):
                        occupancy.append((reservation.pose_at(time_s), []))
                    other, rectangles = occupancy[reservation_index]
                    for other_index, member in enumerate(reservation.members):
                        if other_index == len(rectangles):
                            rectangles.append(_rectangle(other.compose(member), self.footprint))
                        if _penetration(body, rectangles[other_index], self.hx, self.hy) > 0:
                            return False
        return True


def swept_clear(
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
    """Check swept translation/rotation, including endpoints and timed occupancy.

    A just-released face can start inside the conservative padding (up to 6 mm).
    Departure may retain that overlap with at most 0.5 mm numerical slack.
    """
    return _SweepContext(members, footprint, obstacles, reservations).clear(
        start,
        end,
        start_s=start_s,
        end_s=end_s,
        departure=departure,
        pivot_offset_m=pivot_offset_m,
        allow_escape=allow_escape,
    )


class RouteUnavailable(ValueError):
    """No route was found within the configured search bounds."""


@dataclass(frozen=True)
class RouteConfig:
    resolution_m: float = 0.05
    speed_m_s: float = 0.03
    yaw_rate_rad_s: float = 0.5
    max_expansions: int = 6000
    max_slots: int = 100

    def __post_init__(self) -> None:
        if any(
            not math.isfinite(v) or v <= 0
            for v in (self.resolution_m, self.speed_m_s, self.yaw_rate_rad_s)
        ):
            raise ValueError("route scales must be finite and positive")
        if self.max_expansions <= 0 or self.max_slots <= 0:
            raise ValueError("search bounds must be positive")


_DEFAULT_FOOTPRINT = Footprint()
_DEFAULT_ROUTE_CONFIG = RouteConfig()


def plan_route(
    start: Pose2,
    goal: Pose2,
    *,
    members: tuple[Pose2, ...] = (Pose2(x=0.0, y=0.0),),
    footprint: Footprint = _DEFAULT_FOOTPRINT,
    obstacles: tuple[Obstacle, ...] = (),
    reservations: tuple[Reservation, ...] = (),
    start_s: float = 0.0,
    config: RouteConfig = _DEFAULT_ROUTE_CONFIG,
    pivot_offset_m: float | None = None,
    allow_existing_overlap_escape: bool = False,
) -> tuple[TimedPose, ...]:
    """Search bounded planar motion primitives without changing runtime state.

    Args:
        start: Measured reference-module root pose in world metres and radians.
        goal: Requested reference-root pose in the same world frame.
        members: Member-root poses relative to the reference root. Defaults to
            a single module at the reference origin.
        footprint: Conservative per-module rectangle and navigation padding,
            expressed in metres.
        obstacles: Measured static module poses using the same footprint.
        reservations: Time-indexed occupancy of other moving assemblies.
        start_s: Simulation time in seconds at the beginning of the route.
        config: Positive motion scales and finite search expansion/slot bounds.
        pivot_offset_m: Reference-root to drive-centre offset along local X in
            metres. None uses the footprint's centre offset.
        allow_existing_overlap_escape: Recovery-only permission to retain or
            reduce existing conservative overlap at each leg's start, allowing
            at most 0.5 mm numerical slack. New obstacle overlap remains forbidden.
            Defaults to false, preserving ordinary fresh-route clearance checks.

    Returns:
        Immutable start and subsequent root waypoints with simulation timestamps in
        seconds and forward, reverse, or stationary direction markers.

    Raises:
        RouteUnavailable: No checked route was found within the configured
            expansion and time-slot bounds.
    """
    sweep = _SweepContext(members, footprint, obstacles, reservations)
    step = config.resolution_m
    pivot = footprint.center_x if pivot_offset_m is None else pivot_offset_m
    axle = Pose2(x=pivot, y=0.0)
    to_root = Pose2(x=-pivot, y=0.0)
    reference = start.compose(axle)
    slot_s = max(step * math.sqrt(2) / config.speed_m_s, math.pi / 4 / config.yaw_rate_rad_s)
    serial = count()
    # Keys include time so waits can avoid moving reservations.
    heading_count = 16 if len(members) == 1 else 32
    heading_step = 2 * math.pi / heading_count
    first: State = (0, 0, 0, 0)
    poses: dict[State, Pose2] = {first: start}
    costs: dict[State, float] = {first: 0.0}
    best_spatial: dict[tuple[int, int, int], float] = {first[:3]: 0.0}
    previous: dict[State, tuple[State, int]] = {}
    queue: list[tuple[float, int, State]] = [(start.distance(goal) / step, next(serial), first)]
    for _ in range(config.max_expansions):
        if not queue:
            break
        _, _, state = heapq.heappop(queue)
        _, _, _, slot = state
        current = poses[state]
        t = start_s + slot * slot_s
        if current.distance(goal) <= step * 1.5:
            # Straight terminal segment followed by a checked in-place alignment.
            current_axle, goal_axle = current.compose(axle), goal.compose(axle)
            bearing = math.atan2(goal_axle.y - current_axle.y, goal_axle.x - current_axle.x)
            terminal_direction: Literal[-1, 1] = 1
            if abs(angle_delta(bearing, current.yaw)) > math.pi / 2:
                bearing += math.pi
                terminal_direction = -1
            terminal_heading = Pose2(x=current_axle.x, y=current_axle.y, yaw=bearing).compose(
                to_root
            )
            arrival = Pose2(x=goal_axle.x, y=goal_axle.y, yaw=bearing).compose(to_root)
            terminal = (current, terminal_heading, arrival, goal)
            modest_turn = len(members) == 1 or (
                abs(angle_delta(bearing, current.yaw)) < 0.3
                and abs(angle_delta(goal.yaw, bearing)) < 0.3
            )
            if modest_turn and all(
                sweep.clear(
                    a,
                    b,
                    start_s=t + i * slot_s,
                    end_s=t + (i + 1) * slot_s,
                    departure=a if allow_existing_overlap_escape else start,
                    pivot_offset_m=pivot,
                    allow_escape=allow_existing_overlap_escape,
                )
                for i, (a, b) in enumerate(pairwise(terminal))
            ):
                path = [
                    TimedPose(pose=goal, time_s=t + 3 * slot_s, direction=0),
                    TimedPose(pose=arrival, time_s=t + 2 * slot_s, direction=terminal_direction),
                    TimedPose(pose=terminal_heading, time_s=t + slot_s, direction=0),
                ]
                while state != first:
                    parent, direction = previous[state]
                    path.append(
                        TimedPose(
                            pose=poses[state],
                            time_s=start_s + state[3] * slot_s,
                            direction=cast(Literal[-1, 0, 1], direction),
                        )
                    )
                    state = parent
                path.append(TimedPose(pose=start, time_s=start_s))
                return tuple(reversed(path))
        if slot >= config.max_slots:
            continue
        center = current.compose(axle)
        candidates: list[tuple[Pose2, int]] = []
        for direction in (1, -1):
            for turn in (0, 1, -1):
                delta = turn * direction * heading_step
                distance = direction * step
                dx = distance if turn == 0 else distance * math.sin(delta) / delta
                dy = 0.0 if turn == 0 else distance * (1 - math.cos(delta)) / delta
                candidates.append(
                    (center.compose(Pose2(x=dx, y=dy, yaw=delta)).compose(to_root), direction)
                )
        # Long rigid differential-drive trains need rolling turns to overcome scrub.
        if len(members) == 1:
            for turn in (-1, 1):
                candidates.append(
                    (
                        center.compose(Pose2(x=0.0, y=0.0, yaw=turn * heading_step)).compose(
                            to_root
                        ),
                        0,
                    )
                )
        if reservations:
            candidates.append((current, 0))
        for target, direction in candidates:
            target_center = target.compose(axle)
            child: State = (
                round((target_center.x - reference.x) / (step / 2)),
                round((target_center.y - reference.y) / (step / 2)),
                round(angle_delta(target.yaw, start.yaw) / heading_step) % heading_count,
                slot + 1,
            )
            cost = costs[state] + 1.0 + (0.05 if direction < 0 else 0.0)
            if cost >= costs.get(child, math.inf):
                continue
            if not reservations and cost >= best_spatial.get(child[:3], math.inf):
                continue
            if not sweep.clear(
                current,
                target,
                start_s=t,
                end_s=t + slot_s,
                departure=current if allow_existing_overlap_escape else start,
                pivot_offset_m=pivot,
                allow_escape=allow_existing_overlap_escape,
            ):
                continue
            costs[child], poses[child], previous[child] = cost, target, (state, direction)
            best_spatial[child[:3]] = cost
            heuristic = target.distance(goal) / (step * math.sqrt(2))
            heapq.heappush(queue, (cost + heuristic, next(serial), child))
    raise RouteUnavailable(
        f"no clear route within {config.max_expansions} expansions / {config.max_slots} slots"
    )
