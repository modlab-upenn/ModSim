"""Recovery may escape existing padding overlap without entering obstacles."""

from __future__ import annotations

import math
from itertools import pairwise

import pytest

from modsim_robotics.planning.models import Pose2
from modsim_robotics.planning.routing import (
    Footprint,
    Obstacle,
    RouteConfig,
    RouteUnavailable,
    interpolate_about_axle,
    penetration,
    plan_route,
    swept_clear,
)


def _case() -> tuple[Pose2, Footprint, Obstacle]:
    # Measured online Driver-to-Snake pose: its rectangular navigation proxy
    # overlaps the parent's padding by 6.0635 mm while native shapes are clear.
    return (
        Pose2(x=0.238694, y=0.032279, yaw=-0.959187),
        Footprint(half_x=0.044, half_y=0.044, center_x=0.034458, margin=0.002),
        Obstacle("parent", Pose2(x=0.120010, y=-0.000007, yaw=-0.000059)),
    )


def _pivot(start: Pose2, footprint: Footprint, yaw: float) -> Pose2:
    axle = start.compose(Pose2(x=footprint.center_x, y=0.0))
    return Pose2(x=axle.x, y=axle.y, yaw=yaw).compose(Pose2(x=-footprint.center_x, y=0.0))


@pytest.mark.parametrize("long_route", [False, True], ids=["terminal-pivot", "multiple-primitives"])
def test_recovery_escapes_overlap_that_an_ordinary_route_must_reject(long_route: bool) -> None:
    start, footprint, obstacle = _case()
    goal = Pose2(x=0.6, y=0.2) if long_route else _pivot(start, footprint, -math.pi / 2)
    assert 0.006 < penetration(start, obstacle.pose, footprint) < 0.0061
    config = RouteConfig(max_expansions=1000, max_slots=30)
    with pytest.raises(RouteUnavailable):
        plan_route(start, goal, footprint=footprint, obstacles=(obstacle,), config=config)

    route = plan_route(
        start,
        goal,
        footprint=footprint,
        obstacles=(obstacle,),
        config=config,
        allow_existing_overlap_escape=True,
    )
    assert route[0].pose == start
    assert route[-1].pose == goal
    if long_route:
        assert len(route) > 4
    for a, b in pairwise(route):
        allowance = max(0.0, penetration(a.pose, obstacle.pose, footprint))
        for sample in range(21):
            pose = interpolate_about_axle(a.pose, b.pose, sample / 20, footprint.center_x)
            assert max(0.0, penetration(pose, obstacle.pose, footprint)) <= allowance + 0.0005
    assert penetration(route[-1].pose, obstacle.pose, footprint) < 0.0


def test_recovery_cannot_deepen_overlap_or_reenter_after_it_has_escaped() -> None:
    start, footprint, obstacle = _case()
    deeper = _pivot(start, footprint, -0.8)
    assert penetration(deeper, obstacle.pose, footprint) > penetration(
        start, obstacle.pose, footprint
    )
    assert not swept_clear(
        start,
        deeper,
        members=(Pose2(x=0.0, y=0.0),),
        footprint=footprint,
        obstacles=(obstacle,),
        departure=start,
        allow_escape=True,
    )
    escaped = _pivot(start, footprint, -math.pi / 2)
    assert penetration(escaped, obstacle.pose, footprint) < 0.0
    assert not swept_clear(
        escaped,
        start,
        members=(Pose2(x=0.0, y=0.0),),
        footprint=footprint,
        obstacles=(obstacle,),
        departure=escaped,
        allow_escape=True,
    ), "A cleared obstacle regained the original overlap allowance"


def test_recovery_has_no_overlap_allowance_for_a_new_obstacle() -> None:
    start, footprint, parent = _case()
    goal = _pivot(start, footprint, -math.pi / 2)
    axle = start.compose(Pose2(x=footprint.center_x, y=0.0))
    new = Obstacle("new", Pose2(x=axle.x + 0.08 - footprint.center_x, y=axle.y + 0.08))
    assert penetration(start, new.pose, footprint) < 0.0
    assert penetration(goal, new.pose, footprint) > 0.0
    assert not swept_clear(
        start,
        goal,
        members=(Pose2(x=0.0, y=0.0),),
        footprint=footprint,
        obstacles=(parent, new),
        departure=start,
        allow_escape=True,
    )
    with pytest.raises(RouteUnavailable):
        plan_route(
            start,
            goal,
            footprint=footprint,
            obstacles=(parent, new),
            config=RouteConfig(max_expansions=300, max_slots=20),
            allow_existing_overlap_escape=True,
        )
