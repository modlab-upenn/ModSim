"""Graph-derived leaf-first scheduling for connected reconfiguration starts."""

from __future__ import annotations

import itertools

from modsim_robotics.demo_configs.smores_driver_to_snake import build_plan
from modsim_robotics.planning import AssemblyGoal, GoalEdge, Pose2
from modsim_robotics.planning.assembly import plan_assembly
from modsim_robotics.planning.smores import (
    driver_to_snake_goal,
    mobile_manipulator_goal,
    paper_initial_poses,
)


def _driver_inputs() -> tuple[AssemblyGoal, dict[str, Pose2], tuple[GoalEdge, ...], dict[str, str]]:
    goal = driver_to_snake_goal()
    poses = {node: Pose2(x=float(index), y=0.0) for index, node in enumerate(goal.nodes)}
    existing: list[GoalEdge] = []
    for pair in build_plan().initial_connections:
        a, face_a = str(pair.fixed_connector).rsplit("/", 1)
        b, face_b = str(pair.moving_connector).rsplit("/", 1)
        existing.append(
            GoalEdge.model_validate(
                {
                    "a": a,
                    "face_a": face_a,
                    "b": b,
                    "face_b": face_b,
                }
            )
        )
    return goal, poses, tuple(existing), {node: node for node in goal.nodes}


def _chain_inputs() -> tuple[AssemblyGoal, dict[str, Pose2], tuple[GoalEdge, ...], dict[str, str]]:
    nodes = tuple("abcdefg")
    goal = AssemblyGoal(
        id="arbitrary_labels",
        nodes=nodes,
        edges=tuple(
            GoalEdge(a=a, face_a="pan", b=b, face_b="bottom") for a, b in itertools.pairwise(nodes)
        ),
    )
    mapping = {node: f"robot_{7 - index}" for index, node in enumerate(nodes)}
    poses = {module: Pose2(x=float(index), y=0.0) for index, module in enumerate(mapping.values())}
    existing = tuple(
        GoalEdge(a=mapping[a], face_a="pan", b=mapping[b], face_b="bottom")
        for a, b in (("b", "c"), ("e", "f"))
    )
    return goal, poses, existing, mapping


def test_fresh_paper_assembly_is_identical():
    actual = plan_assembly(mobile_manipulator_goal(), paper_initial_poses())
    assert actual.root == "goal_0" and actual.root_module == "module_1"
    assert [
        {action.moving for action in actual.actions if action.batch == batch}
        for batch in sorted({action.batch for action in actual.actions})
    ] == [
        {"module_0", "module_5"},
        {"module_2", "module_6"},
        {"module_4"},
        {"module_3"},
    ]


def test_driver_leaves_attach_before_their_own_train_moves_to_root():
    goal, poses, existing, mapping = _driver_inputs()
    plan = plan_assembly(goal, poses, existing=existing, fixed_mapping=mapping)
    by_module = {action.moving: action for action in plan.actions}
    assert by_module["module_1"].dependencies == ()
    assert by_module["module_7"].dependencies == ()
    assert by_module["module_2"].dependencies == (by_module["module_1"].id,)
    assert by_module["module_5"].dependencies == (by_module["module_7"].id,)
    assert [(action.moving, action.batch) for action in plan.actions] == [
        ("module_1", 0),
        ("module_7", 0),
        ("module_2", 1),
        ("module_5", 1),
    ]


def test_preserved_paths_are_contracted_using_physical_mapping():
    goal, poses, existing, mapping = _chain_inputs()
    plan = plan_assembly(goal, poses, existing=existing, fixed_mapping=mapping)
    actions = {action.moving: action for action in plan.actions}
    # b-c and e-f are preserved components, even though IDs and labels differ.
    assert actions[mapping["a"]].dependencies == ()
    assert actions[mapping["g"]].dependencies == ()
    assert actions[mapping["c"]].dependencies == (actions[mapping["a"]].id,)
    assert actions[mapping["e"]].dependencies == (actions[mapping["g"]].id,)
    assert plan.releases == ()


def test_component_containing_root_needs_no_synthetic_outgoing_action():
    goal, poses, _existing, mapping = _chain_inputs()
    existing = tuple(
        GoalEdge(a=mapping[a], face_a="pan", b=mapping[b], face_b="bottom")
        for a, b in (("c", "d"), ("d", "e"))
    )
    plan = plan_assembly(goal, poses, existing=existing, fixed_mapping=mapping)
    actions = {action.moving: action for action in plan.actions}
    assert set(actions) == {mapping[node] for node in "abfg"}
    assert actions[mapping["a"]].dependencies == ()
    assert actions[mapping["g"]].dependencies == ()
    assert actions[mapping["b"]].dependencies == (actions[mapping["a"]].id,)
    assert actions[mapping["f"]].dependencies == (actions[mapping["g"]].id,)


def test_assignments_releases_and_action_geometry_are_unchanged():
    goal, poses, existing, mapping = _driver_inputs()
    before = plan_assembly(goal, poses, fixed_mapping=mapping)
    after = plan_assembly(goal, poses, existing=existing, fixed_mapping=mapping)
    assert after.assignments == before.assignments
    correct_keys = {edge.key for edge in existing} & {action.edge.key for action in before.actions}
    assert after.releases == tuple(edge for edge in existing if edge.key not in correct_keys)
    assert after.root == before.root and after.root_module == before.root_module
    assert after.assignment_cost_m == before.assignment_cost_m
    assert {action.id: (action.edge, action.depth) for action in after.actions} == {
        action.id: (action.edge, action.depth)
        for action in before.actions
        if action.edge.key not in correct_keys
    }


def test_dependencies_are_deterministic_and_acyclic():
    goal, poses, existing, mapping = _chain_inputs()
    first = plan_assembly(goal, poses, existing=existing, fixed_mapping=mapping)
    second = plan_assembly(
        goal.model_copy(
            update={"nodes": tuple(reversed(goal.nodes)), "edges": tuple(reversed(goal.edges))}
        ),
        dict(reversed(tuple(poses.items()))),
        existing=tuple(reversed(existing)),
        fixed_mapping=dict(reversed(tuple(mapping.items()))),
    )
    assert first.actions == second.actions
    by_id = {action.id: action for action in first.actions}
    for action in first.actions:
        assert all(by_id[dependency].batch < action.batch for dependency in action.dependencies)
