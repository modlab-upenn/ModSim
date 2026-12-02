"""Behavior and allocation bounds for reused core runtime projections."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from typing import Any, cast

import pytest

from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.entities import ModuleInstance
from modsim_robotics.core.events import ConnectorOverloaded, UndockCommitted
from modsim_robotics.core.ids import ConnectionId, ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import ModulePlacement, SceneSpec
from modsim_robotics.core.snapshot import BackendStateSnapshot
from modsim_robotics.core.state import WorldState
from modsim_robotics.core.transforms import Transform, Vec3, quat_from_axis_angle
from modsim_robotics.model_views import (
    CubicLatticeView,
    ModelViewContext,
    ModelViewFactory,
    SphericalAttachmentView,
    lattice,
    spherical,
)
from modsim_robotics.model_views.models import CubicLatticeNode
from modsim_robotics.planning import GoalEdge, Pose2, plan_assembly
from modsim_robotics.planning.models import AssemblyAction
from modsim_robotics.planning.smores import driver_to_snake_goal
from modsim_robotics.robot_packs.schema import ModelViewSpec, RobotPack
from modsim_robotics.runtime.session import RuntimeSession


@pytest.fixture
def grid_builds(monkeypatch: pytest.MonkeyPatch) -> Iterator[list[int]]:
    cache = vars(spherical)["_cached_grid"]
    clear = cast(Callable[[], None], cache.cache_clear)
    clear()
    original = spherical.icosphere
    calls: list[int] = []

    def observed(levels: int) -> tuple[tuple[Vec3, ...], tuple[tuple[int, int, int], ...]]:
        calls.append(levels)
        return original(levels)

    monkeypatch.setattr(spherical, "icosphere", observed)
    try:
        yield calls
    finally:
        clear()


def test_spherical_geometry_is_reused_across_samples_and_worlds(
    example_pack: RobotPack, grid_builds: list[int]
) -> None:
    factory = ModelViewFactory()
    recipe = ModelViewSpec(id="attachments", builder="spherical_attachment")
    first_world = WorldState.from_scene(
        example_pack, SceneSpec.grid("generic_cube", 1, spacing_m=0.1)
    )
    first_context = ModelViewContext(example_pack, first_world)
    first = factory.build(recipe, first_context)
    first_world.ingest(BackendStateSnapshot(time_s=0.1))
    resampled = factory.build(recipe, first_context)
    other_world = WorldState.from_scene(
        example_pack, SceneSpec.grid("generic_cube", 2, spacing_m=0.1)
    )
    other = factory.build(recipe, ModelViewContext(example_pack, other_world))

    assert isinstance(first, SphericalAttachmentView)
    assert isinstance(resampled, SphericalAttachmentView)
    assert isinstance(other, SphericalAttachmentView)
    assert resampled.source.sample_sequence != first.source.sample_sequence
    assert first.vertices_local == resampled.vertices_local == other.vertices_local
    assert first.faces == resampled.faces == other.faces
    assert grid_builds == [1]

    # Accepted near-unit input is normalized before choosing the geometry key.
    normalized = recipe.model_copy(
        update={"configuration": {"grid_orientation_local_wxyz": [1.0000001, 0.0, 0.0, 0.0]}}
    )
    assert factory.build(normalized, first_context).model_dump(exclude={"source"}) == (
        first.model_dump(exclude={"source"})
    )
    assert grid_builds == [1]


def test_spherical_geometry_cache_is_bounded_and_distinguishes_rotations(
    example_pack: RobotPack, grid_builds: list[int]
) -> None:
    world = WorldState.from_scene(example_pack, SceneSpec.grid("generic_cube", 1, spacing_m=0.1))
    context = ModelViewContext(example_pack, world)
    factory = ModelViewFactory()
    recipes = tuple(
        ModelViewSpec(
            id="attachments",
            builder="spherical_attachment",
            configuration={
                "grid_orientation_local_wxyz": list(
                    quat_from_axis_angle((0.0, 0.0, 1.0), index * 0.01)
                )
            },
        )
        for index in range(17)
    )
    views = [factory.build(recipe, context) for recipe in recipes]
    assert len(grid_builds) == 17
    assert views[0] != views[1]
    # A separate factory bypasses its latest-result cache, exercising the grid LRU.
    other = ModelViewFactory()
    assert other.build(recipes[-1], context) == views[-1]
    assert len(grid_builds) == 17
    assert other.build(recipes[0], context) == views[0]
    assert len(grid_builds) == 18


def test_lattice_reuses_only_nodes_without_occupancy_conflicts(
    example_pack: RobotPack, monkeypatch: pytest.MonkeyPatch
) -> None:
    generated: dict[str, CubicLatticeNode] = {}
    original = cast(
        Callable[[ModuleInstance, WorldState, object], CubicLatticeNode],
        vars(lattice)["_module_node"],
    )

    def observed(
        module: ModuleInstance, world: WorldState, configuration: object
    ) -> CubicLatticeNode:
        node = original(module, world, configuration)
        generated[node.id] = node
        return node

    monkeypatch.setattr(lattice, "_module_node", observed)
    world = WorldState.from_scene(
        example_pack,
        SceneSpec.of(
            ModulePlacement(
                ModuleInstanceId(identifier),
                "generic_cube",
                Transform(translation=(position, 0.0, 0.0)),
            )
            for identifier, position in (("first", 0.0), ("second", 0.001), ("clear", 0.1))
        ),
    )
    recipe = ModelViewSpec(
        id="lattice",
        builder="cubic_lattice",
        configuration={
            "pitch_m": 0.1,
            "position_tolerance_m": 0.005,
            "orientation_tolerance_rad": 0.08,
        },
    )
    view = ModelViewFactory().build(recipe, ModelViewContext(example_pack, world))
    assert isinstance(view, CubicLatticeView)
    assert len(view.occupancy_conflicts) == 1
    for node in view.nodes:
        assert not generated[node.id].occupancy_conflict
        if node.id == "clear":
            assert node is generated[node.id]
            assert not node.occupancy_conflict
        else:
            assert node is not generated[node.id]
            assert node.occupancy_conflict


def test_idle_overload_pass_skips_wrenches_and_expires_connection_changes(
    example_pack: RobotPack, monkeypatch: pytest.MonkeyPatch
) -> None:
    def unreadable(_snapshot: BackendStateSnapshot) -> object:
        raise AssertionError("idle session read constraint feedback")

    monkeypatch.setattr(BackendStateSnapshot, "constraint_forces_n", property(unreadable))
    session = RuntimeSession.create(
        example_pack, SceneSpec.grid("generic_cube", 1, spacing_m=0.1), "mock"
    )
    try:
        session.record_connection_changes(
            (
                UndockCommitted(
                    time_s=0.0,
                    connection_id=ConnectionId("released"),
                    connector_a=ConnectorInstanceId("generic_cube_0/front"),
                    connector_b=ConnectorInstanceId("removed/rear"),
                ),
            )
        )
        changed = cast(
            dict[ConnectionId, int], object.__getattribute__(session, "_changed_at_step")
        )
        assert changed
        assert session.step(0.001, process_connectors=False) == ()
        assert changed == {}
    finally:
        session.shutdown()


@pytest.mark.parametrize(
    "first,second", [(None, None), (10.0, None), (None, 10.0), (10.0, 20.0), (20.0, 10.0)]
)
def test_overload_uses_the_weaker_declared_half_and_keeps_equal_loads(
    example_pack: RobotPack, first: float | None, second: float | None
) -> None:
    data: dict[str, Any] = example_pack.model_dump(mode="python")
    types = data["hardware_catalog"]["connector_types"]
    original = types["fixed_face"]
    types["second_face"] = {**original, "id": "second_face", "compatible_with": ("fixed_face",)}
    original["compatible_with"] = ("fixed_face", "second_face")
    original["docking_policy"] = {"break_force_n": first}
    types["second_face"]["docking_policy"] = {"break_force_n": second}
    modules = data["hardware_catalog"]["module_types"]
    modules["second_cube"] = {
        **modules["generic_cube"],
        "id": "second_cube",
        "connectors": tuple(
            {**connector, "connector_type": "second_face"}
            for connector in modules["generic_cube"]["connectors"]
        ),
    }
    pack = RobotPack.model_validate(data)
    scene = SceneSpec.of(
        (
            ModulePlacement(ModuleInstanceId("first"), "generic_cube", Transform.identity()),
            ModulePlacement(
                ModuleInstanceId("second"), "second_cube", Transform(translation=(0.1, 0.0, 0.0))
            ),
        )
    )
    adapter = MockBackendAdapter()
    session = RuntimeSession.create(pack, scene, adapter)
    try:
        session.request_dock(ConnectorInstanceId("first/front"), ConnectorInstanceId("second/rear"))
        session.process_docking()
        assert len(session.world.connections) == 1
        handle = adapter.welds[0]
        declared = [value for value in (first, second) if value is not None]
        limit = min(declared) if declared else 1000.0
        adapter.set_constraint_force(handle, limit)
        assert session.step(0.001, process_connectors=False) == ()
        assert len(session.world.connections) == 1
        adapter.set_constraint_force(handle, limit + 1.0)
        events = session.step(0.001, process_connectors=False)
        if declared:
            overloads = [event for event in events if isinstance(event, ConnectorOverloaded)]
            assert len(overloads) == 1
            assert overloads[0].limit_n == limit
            assert not session.world.connections
        else:
            assert events == ()
            assert len(session.world.connections) == 1
    finally:
        session.shutdown()


def test_preserved_assembly_constructs_each_candidate_edge_once(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    original_property = cast(property, vars(AssemblyAction)["edge"])
    original = cast(Callable[[AssemblyAction], GoalEdge], original_property.fget)
    count = 0

    def observed(action: AssemblyAction) -> GoalEdge:
        nonlocal count
        count += 1
        return original(action)

    monkeypatch.setattr(AssemblyAction, "edge", property(observed))
    goal = driver_to_snake_goal()
    poses = {node: Pose2(x=float(index), y=0.0) for index, node in enumerate(goal.nodes)}
    plan = plan_assembly(
        goal, poses, existing=goal.edges, fixed_mapping={node: node for node in goal.nodes}
    )

    assert plan.actions == plan.releases == ()
    assert count == len(goal.edges)
