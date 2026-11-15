"""``ModulePlacement.fixed`` in the core and on the mock backend.

A fixed module is attached to the world for the whole run. The core records
it on the module and never asks a backend to move it for a nominal snap; the
kinematic mock refuses to move it, and holds still any welded group it is in.
"""

from __future__ import annotations

import pytest

from conftest import with_connector_policy
from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.events import DockCommitted
from modsim_robotics.core.ids import ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import ModulePlacement, SceneSpec
from modsim_robotics.core.transforms import Transform, vec_norm, vec_sub
from modsim_robotics.robot_packs.schema import AlignmentMode, RobotPack
from modsim_robotics.runtime.session import RuntimeSession

MODULE_TYPE = "generic_cube"
CONNECTOR_TYPE = "fixed_face"
SPACING_M = 0.1
OFFSET_M = 0.003
CUBE_0 = ModuleInstanceId("generic_cube_0")
CUBE_1 = ModuleInstanceId("generic_cube_1")
FRONT_0 = ConnectorInstanceId("generic_cube_0/front")
REAR_1 = ConnectorInstanceId("generic_cube_1/rear")


def _placements(fixed: ModuleInstanceId | None) -> tuple[ModulePlacement, ...]:
    """Two cubes whose mating faces are offset sideways by 3 mm."""
    return (
        ModulePlacement(CUBE_0, MODULE_TYPE, fixed=fixed == CUBE_0),
        ModulePlacement(
            CUBE_1,
            MODULE_TYPE,
            Transform.from_translation((SPACING_M, OFFSET_M, 0.0)),
            fixed=fixed == CUBE_1,
        ),
    )


def test_a_placement_is_free_unless_it_says_fixed(example_pack: RobotPack) -> None:
    assert ModulePlacement(CUBE_0, MODULE_TYPE).fixed is False
    session = RuntimeSession.create(
        example_pack, SceneSpec(placements=_placements(CUBE_1)), MockBackendAdapter()
    )
    assert session.world.module(CUBE_0).fixed is False
    assert session.world.module(CUBE_1).fixed is True


@pytest.mark.parametrize("fixed", [CUBE_0, CUBE_1])
def test_a_nominal_snap_never_moves_a_fixed_module(
    example_pack: RobotPack, fixed: ModuleInstanceId
) -> None:
    """A point-to-point snap moves module B: if B is fixed, the dock keeps its measured pose."""
    pack = with_connector_policy(
        example_pack, CONNECTOR_TYPE, auto_latch=True, alignment=AlignmentMode.NOMINAL
    )
    session = RuntimeSession.create(
        pack, SceneSpec(placements=_placements(fixed)), MockBackendAdapter()
    )
    start = session.world.module(fixed).pose
    committed = [e for e in session.step(0.01) if isinstance(e, DockCommitted)]
    session.step(0.01)
    assert len(committed) == 1
    event = committed[0]
    module_b = session.world.connector(event.connector_b).module_id
    gap = vec_norm(
        vec_sub(
            session.world.connector(FRONT_0).world_pose.translation,
            session.world.connector(REAR_1).world_pose.translation,
        )
    )
    assert session.world.module(fixed).pose.is_close(start)
    if module_b == fixed:
        assert event.alignment is AlignmentMode.MEASURED
        assert event.nominal_alignment_withheld
        assert gap == pytest.approx(OFFSET_M, abs=1e-12)
    else:
        assert event.alignment is AlignmentMode.NOMINAL
        assert not event.nominal_alignment_withheld
        assert gap == pytest.approx(0.0, abs=1e-9)


def test_the_mock_holds_still_a_group_welded_to_a_fixed_module(example_pack: RobotPack) -> None:
    """The mock moves a welded group by one member's twist, unless a member is fixed."""
    pack = with_connector_policy(example_pack, CONNECTOR_TYPE, auto_latch=True)
    adapter = MockBackendAdapter()
    session = RuntimeSession.create(pack, SceneSpec(placements=_placements(CUBE_0)), adapter)
    session.step(0.01)
    assert len(session.world.connections) == 1
    start = session.world.module(CUBE_1).pose
    adapter.set_module_twist(CUBE_1, linear_m_s=(0.0, 0.0, 1.0))
    for _ in range(10):
        session.step(0.01)
    assert session.world.module(CUBE_1).pose.is_close(start)
    assert session.world.module(CUBE_0).pose.is_close(Transform.identity())
