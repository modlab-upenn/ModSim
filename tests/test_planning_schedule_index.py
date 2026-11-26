"""Differential invariants for connected-start dependency indexing."""

from __future__ import annotations

import random
from collections.abc import Sequence

import pytest

# The private scheduler is exercised directly to compare arbitrary component
# trees independently of planar-geometry feasibility and assignment policies.
from modsim_robotics.planning.assembly import (
    _schedule_reconfiguration,  # pyright: ignore[reportPrivateUsage]
)
from modsim_robotics.planning.models import AssemblyAction, GoalEdge


def _reference_schedule(
    actions: list[AssemblyAction],
    existing: tuple[GoalEdge, ...],
    preserved: set[tuple[str, str]],
    module_ids: Sequence[str],
) -> list[AssemblyAction]:
    """Derive dependencies directly from preserved membership, without an index."""
    groups = {module: {module} for module in module_ids}
    for edge in existing:
        if edge.key in preserved:
            merged = groups[edge.a] | groups[edge.b]
            for module in merged:
                groups[module] = merged
    dependencies = {
        action.id: tuple(
            sorted(child.id for child in actions if child.parent in groups[action.moving])
        )
        for action in actions
    }
    batches: dict[str, int] = {}

    def batch(identifier: str) -> int:
        if identifier not in batches:
            batches[identifier] = 1 + max(
                (batch(child) for child in dependencies[identifier]), default=-1
            )
        return batches[identifier]

    return sorted(
        (
            action.model_copy(
                update={"dependencies": dependencies[action.id], "batch": batch(action.id)}
            )
            for action in actions
        ),
        key=lambda action: (action.batch, action.id),
    )


@pytest.mark.parametrize("seed", range(30))
def test_indexed_schedule_matches_component_membership_for_random_preserved_trees(
    seed: int,
) -> None:
    randomizer = random.Random(seed)
    count = randomizer.randrange(2, 100)
    module_ids = [f"physical_{index}" for index in range(count)]
    randomizer.shuffle(module_ids)
    action_ids = list(range(count))
    randomizer.shuffle(action_ids)
    depths = {module_ids[0]: 0}
    actions: list[AssemblyAction] = []
    existing: list[GoalEdge] = []
    preserved: set[tuple[str, str]] = set()
    for index, moving in enumerate(module_ids[1:], start=1):
        parent = module_ids[randomizer.randrange(index)]
        depths[moving] = depths[parent] + 1
        edge = GoalEdge(a=parent, face_a="pan", b=moving, face_b="bottom")
        existing.append(edge)
        if randomizer.random() < 0.4:
            preserved.add(edge.key)
        else:
            actions.append(
                AssemblyAction(
                    id=f"dock_{action_ids[index]}",
                    moving=moving,
                    moving_face="bottom",
                    parent=parent,
                    parent_face="pan",
                    depth=depths[moving],
                    batch=randomizer.randrange(10),
                )
            )
    randomizer.shuffle(actions)
    randomizer.shuffle(existing)
    expected = _reference_schedule(actions, tuple(existing), preserved, module_ids)
    actual = _schedule_reconfiguration(actions, tuple(existing), preserved, module_ids)
    assert actual == expected
    assert (
        _schedule_reconfiguration(
            list(reversed(actions)),
            tuple(reversed(existing)),
            preserved,
            tuple(reversed(module_ids)),
        )
        == expected
    )
