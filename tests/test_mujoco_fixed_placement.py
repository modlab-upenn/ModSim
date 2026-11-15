"""``ModulePlacement.fixed`` on MuJoCo: the root body is attached to the world.

The scene builder leaves out a fixed module's free joint, so gravity, contact
and welds cannot move it, and the adapter refuses to teleport it, set its
twist or push it. A nominal snap that would move it is withheld by the core.
"""

from __future__ import annotations

from pathlib import Path

import pytest

pytest.importorskip("mujoco", reason="the MuJoCo backend extra is not installed")

from conftest import with_connector_policy
from modsim_robotics.backends.base import BackendError
from modsim_robotics.core.events import DockCommitted
from modsim_robotics.core.ids import ConnectorInstanceId, ModuleInstanceId
from modsim_robotics.core.scene import ModulePlacement, SceneSpec
from modsim_robotics.core.transforms import Transform, vec_norm, vec_sub
from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.robot_packs.schema import AlignmentMode
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics_backend_mujoco.adapter import MuJoCoBackendAdapter

pytestmark = pytest.mark.mujoco

MODULE_TYPE = "generic_cube"
CONNECTOR_TYPE = "fixed_face"
STEP_S = 0.002
SPACING_M = 0.1
OFFSET_M = 0.003
CUBE_0 = ModuleInstanceId("generic_cube_0")
CUBE_1 = ModuleInstanceId("generic_cube_1")
FRONT_0 = ConnectorInstanceId("generic_cube_0/front")
REAR_1 = ConnectorInstanceId("generic_cube_1/rear")


def test_a_fixed_module_stays_put_under_gravity_while_a_free_one_falls(
    example_pack_dir: Path,
) -> None:
    loaded = RobotPackLoader().load(example_pack_dir)
    placements = (
        ModulePlacement(CUBE_0, MODULE_TYPE, fixed=True),
        ModulePlacement(CUBE_1, MODULE_TYPE, Transform.from_translation((1.0, 0.0, 0.0))),
    )
    session = RuntimeSession.create(
        loaded, SceneSpec(placements=placements), "mujoco", gravity=(0.0, 0.0, -9.81)
    )
    try:
        for _ in range(round(1.0 / STEP_S)):
            session.step(STEP_S)
        held = session.world.module(CUBE_0)
        assert held.pose.is_close(
            Transform.identity(), position_tolerance_m=1e-12, orientation_tolerance_rad=1e-12
        )
        assert vec_norm(held.linear_velocity_m_s) == 0.0
        fallen = session.world.module(CUBE_1).pose.translation[2]
        assert fallen < -0.9 * 0.5 * 9.81, "the free cube falls about 4.9 m in 1 s"
    finally:
        session.shutdown()


def test_moving_a_fixed_module_is_refused(example_pack_dir: Path) -> None:
    loaded = RobotPackLoader().load(example_pack_dir)
    placements = (
        ModulePlacement(CUBE_0, MODULE_TYPE, fixed=True),
        ModulePlacement(CUBE_1, MODULE_TYPE, Transform.from_translation((1.0, 0.0, 0.0))),
    )
    session = RuntimeSession.create(
        loaded, SceneSpec(placements=placements), "mujoco", gravity=(0.0, 0.0, 0.0)
    )
    try:
        adapter = session.adapter
        assert isinstance(adapter, MuJoCoBackendAdapter)
        moved = Transform.from_translation((0.0, 0.0, 1.0))
        with pytest.raises(BackendError, match="fixed"):
            adapter.set_module_pose(CUBE_0, moved)
        with pytest.raises(BackendError, match="fixed"):
            adapter.set_module_twist(CUBE_0, linear_m_s=(1.0, 0.0, 0.0))
        with pytest.raises(BackendError, match="fixed"):
            adapter.apply_module_wrench(CUBE_0, force_n=(1.0, 0.0, 0.0))
        adapter.set_module_pose(CUBE_1, moved)  # the free one still moves
    finally:
        session.shutdown()


@pytest.mark.parametrize("fixed", [CUBE_0, CUBE_1])
def test_a_nominal_snap_never_moves_a_fixed_module(
    example_pack_dir: Path, fixed: ModuleInstanceId
) -> None:
    """The snap moves module B; if B is fixed the dock commits at the measured pose."""
    loaded = RobotPackLoader().load(example_pack_dir)
    pack = loaded.with_pack(
        with_connector_policy(
            loaded.pack, CONNECTOR_TYPE, auto_latch=True, alignment=AlignmentMode.NOMINAL
        )
    )
    placements = (
        ModulePlacement(CUBE_0, MODULE_TYPE, fixed=fixed == CUBE_0),
        ModulePlacement(
            CUBE_1,
            MODULE_TYPE,
            Transform.from_translation((SPACING_M, OFFSET_M, 0.0)),
            fixed=fixed == CUBE_1,
        ),
    )
    session = RuntimeSession.create(
        pack, SceneSpec(placements=placements), "mujoco", gravity=(0.0, 0.0, 0.0)
    )
    try:
        start = session.world.module(fixed).pose
        committed = [e for e in session.step(STEP_S) if isinstance(e, DockCommitted)]
        for _ in range(50):
            session.step(STEP_S)
        assert len(committed) == 1
        event = committed[0]
        module_b = session.world.connector(event.connector_b).module_id
        gap = vec_norm(
            vec_sub(
                session.world.connector(FRONT_0).world_pose.translation,
                session.world.connector(REAR_1).world_pose.translation,
            )
        )
        assert session.world.module(fixed).pose.is_close(
            start, position_tolerance_m=1e-12, orientation_tolerance_rad=1e-12
        )
        if module_b == fixed:
            assert event.nominal_alignment_withheld
            assert gap == pytest.approx(OFFSET_M, abs=1e-6)
        else:
            assert event.alignment is AlignmentMode.NOMINAL
            assert gap == pytest.approx(0.0, abs=1e-6)
    finally:
        session.shutdown()
