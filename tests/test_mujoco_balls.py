"""Continuous docking Phase 3b on MuJoCo: the ``ball`` pool (docs/continuous_docking.md 7.3).

A ``ball`` surface realisation pins the strut to the node at the sphere centre
with one ``mjEQ_CONNECT`` equality, from a pool sized by
``ConnectionBudget.ball``. It is passive only (A3): it holds the radial
distance and lets the strut turn freely about the centre, keeps body
collision, and refuses slide commands. Gravity is off, so every load is one
the test applies.
"""

# ruff: noqa: E402 -- optional MuJoCo must be skipped before backend imports

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

mujoco = pytest.importorskip("mujoco", reason="the MuJoCo backend extra is not installed")

import numpy as np

from modsim_robotics.core.events import DockCommitted, DockFailed
from modsim_robotics.core.ids import ConnectorInstanceId
from modsim_robotics.core.scene import ConnectionBudget, SceneSpec, WorldSettings
from modsim_robotics.core.snapshot import ConstraintWrench
from modsim_robotics.core.transforms import Transform, vec_norm, vec_sub
from modsim_robotics.robot_packs import LoadedRobotPack, RobotPackLoader
from modsim_robotics.robot_packs.schema import SurfaceRealization
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics.runtime.surface_slide import SurfaceSlideCommand, SurfaceSlideError
from modsim_robotics_backend_mujoco.adapter import MuJoCoBackendAdapter
from modsim_robotics_backend_mujoco.scene import MIN_BALL_POOL, body_name
from surface_assets import wheeled_surface_pack
from surface_fixtures import NODE, strut_id, strut_pose, surface_scene

pytestmark = pytest.mark.mujoco

RADIUS_M = 0.12
STEP_S = 0.001
SHELL = ConnectorInstanceId("node_0/shell")
UPPER = ConnectorInstanceId("strut_0/upper")
STRUT = strut_id(0)


def _loaded(tmp_path: Path, example_pack_dir: Path, **options: Any) -> LoadedRobotPack:
    base = RobotPackLoader().load(example_pack_dir)
    options = {"realizations": ("ball",)} | options
    return wheeled_surface_pack(base, tmp_path / "pack", radius_m=RADIUS_M, **options)


def _scene(
    *normals: tuple[float, float, float], budget: ConnectionBudget | None = None
) -> SceneSpec:
    scene = surface_scene(*(strut_pose(normal, radius_m=RADIUS_M) for normal in normals))
    scene = scene.with_world(WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), timestep_s=STEP_S))
    return scene if budget is None else scene.with_connection_budget(budget)


def _session(
    loaded: LoadedRobotPack, scene: SceneSpec
) -> tuple[RuntimeSession, MuJoCoBackendAdapter]:
    session = RuntimeSession.create(loaded, scene, "mujoco")
    adapter = session.adapter
    assert isinstance(adapter, MuJoCoBackendAdapter)
    return session, adapter


def _dock_all(session: RuntimeSession) -> tuple[DockCommitted | DockFailed, ...]:
    for proposal in session.proposals():
        session.request_dock(proposal.connector_a, proposal.connector_b)
    events = session.step(STEP_S)
    return tuple(event for event in events if isinstance(event, DockCommitted | DockFailed))


DOWN = (0.0, 0.0, -1.0)
EAST = (1.0, 0.0, 0.0)
NORTH = (0.0, 1.0, 0.0)


# ----------------------------------------------------------------------
# pool sizing and exhaustion
# ----------------------------------------------------------------------


def test_the_ball_pool_is_sized_by_the_connection_budget(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    loaded = _loaded(tmp_path, example_pack_dir)
    session, adapter = _session(loaded, _scene(DOWN, budget=ConnectionBudget(ball=3)))
    try:
        assert adapter.ball_pool.capacity == 3
        assert len(adapter._require_compiled().ball_pool) == 3
    finally:
        session.shutdown()

    session, adapter = _session(loaded, _scene(DOWN))
    try:
        assert adapter.ball_pool.capacity == MIN_BALL_POOL, "an unstated budget uses the default"
    finally:
        session.shutdown()


def test_a_pack_that_cannot_realise_a_ball_reserves_no_ball_slots(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """Packs without a ball realisation (SMORES-EP, M-Blocks) compile exactly as before."""
    loaded = _loaded(tmp_path, example_pack_dir, realizations=("driven_fixed", "static_fixed"))
    session, adapter = _session(loaded, _scene(DOWN))
    try:
        assert adapter.ball_pool.capacity == 0
        names = [adapter.model.equality(i).name for i in range(adapter.model.neq)]
        assert not [name for name in names if name.startswith("modsim_ball_")]
    finally:
        session.shutdown()


def test_an_exhausted_ball_pool_refuses_the_connection(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """With room for one ball, the second strut's dock is refused, not faked."""
    loaded = _loaded(tmp_path, example_pack_dir)
    session, adapter = _session(loaded, _scene(DOWN, EAST, budget=ConnectionBudget(ball=1)))
    try:
        outcomes = _dock_all(session)

        committed = [e for e in outcomes if isinstance(e, DockCommitted)]
        failed = [e for e in outcomes if isinstance(e, DockFailed)]
        assert len(committed) == 1 and len(failed) == 1
        assert committed[0].realization is SurfaceRealization.BALL
        assert "ball" in failed[0].detail and "ball_pool_size" in failed[0].detail
        assert adapter.ball_pool.in_use == 1
        assert len(session.world.connections) == 1
        active = [i for i in range(adapter.model.neq) if adapter.data.eq_active[i]]
        assert len(active) == 1, "the refused dock left a constraint switched on"

        session.request_undock(committed[0].connection_id)
        session.step(STEP_S)
        assert adapter.ball_pool.in_use == 0
    finally:
        session.shutdown()


# ----------------------------------------------------------------------
# passive behaviour (A3)
# ----------------------------------------------------------------------


def test_a_ball_holds_the_radius_lets_the_strut_turn_and_refuses_slides(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    session, adapter = _session(_loaded(tmp_path, example_pack_dir), _scene(DOWN))
    try:
        (committed,) = _dock_all(session)
        assert isinstance(committed, DockCommitted)
        assert committed.realization is SurfaceRealization.BALL
        assert adapter._contact_exclusions.in_use == 0, "a ball keeps body collision"
        with pytest.raises(SurfaceSlideError, match="ball"):
            session.set_surface_slide(
                committed.connection_id, SurfaceSlideCommand(tangential_velocity_m_s=(0.1, 0.0))
            )

        def radius() -> float:
            point = adapter._connector_world_transform(UPPER).translation
            centre = adapter._connector_world_transform(SHELL).translation
            return vec_norm(vec_sub(point, centre))

        seated = radius()
        start = session.world.surface_attachment(committed.connection_id)
        assert start is not None
        # A sideways push turns the strut about the node centre.
        for _ in range(200):
            adapter.apply_module_wrench(STRUT, force_n=(0.5, 0.0, 0.0))
            adapter.apply_module_wrench(NODE, force_n=(-0.5, 0.0, 0.0))
            session.step(STEP_S, process_connectors=False)
        moved = session.world.surface_attachment(committed.connection_id)
        assert moved is not None

        assert radius() == pytest.approx(seated, abs=2e-4)
        turned = float(np.arccos(np.clip(np.dot(start.normal_local, moved.normal_local), -1, 1)))
        assert turned > 0.05, "the ball held the strut's direction as a weld would"
        assert session.world.connections[committed.connection_id].realization is (
            SurfaceRealization.BALL
        )
    finally:
        session.shutdown()


# ----------------------------------------------------------------------
# wrenches
# ----------------------------------------------------------------------


def _solver_generalized_force(adapter: MuJoCoBackendAdapter, equality: int) -> np.ndarray:
    """Return ``J.T @ f`` over one connect equality's three rows."""
    model, data = adapter._require_loaded()
    nefc, nv = data.nefc, model.nv
    jacobian = np.asarray(data.efc_J[: nefc * nv]).reshape(nefc, nv)
    rows = [
        row
        for row in range(nefc)
        if data.efc_type[row] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
        and int(data.efc_id[row]) == equality
    ]
    assert len(rows) == 3
    return jacobian[rows].T @ data.efc_force[rows]


def _wrench_generalized_force(
    adapter: MuJoCoBackendAdapter, wrench: ConstraintWrench
) -> np.ndarray:
    """Return ``Jp.T @ F + Jr.T @ M`` for the wrench applied to the strut at its connector."""
    model, data = adapter._require_loaded()
    body = adapter.model.body(body_name(STRUT, "base_link")).id
    point = adapter._connector_world_transform(UPPER).translation
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jac(model, data, jacp, jacr, np.asarray(point), body)
    assert wrench.torque_nm is not None
    return jacp.T @ np.asarray(wrench.force_n) + jacr.T @ np.asarray(wrench.torque_nm)


def test_a_ball_reports_the_wrench_the_solver_applies(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """As in test_mujoco_wrenches.py: ``J.T @ f`` equals the reported wrench's generalized force.

    The pivot is the sphere centre, 0.12 m from the connector, so the
    reported moment about the connector is the lever arm of the pivot force.
    """
    session, adapter = _session(_loaded(tmp_path, example_pack_dir), _scene(DOWN))
    try:
        model, data = adapter._require_loaded()
        model.opt.jacobian = mujoco.mjtJacobian.mjJAC_DENSE
        (committed,) = _dock_all(session)
        assert isinstance(committed, DockCommitted)
        handle = session.world.connections[committed.connection_id].constraint_handle
        assert str(handle).startswith("ball:")
        adapter.set_module_twist(NODE, angular_rad_s=(0.3, 0.2, 0.4))
        adapter.apply_module_wrench(STRUT, force_n=(0.7, 3.0, -1.2), torque_nm=(0.04, -0.03, 0.05))
        adapter.apply_module_wrench(NODE, force_n=(-0.2, 0.5, 0.4))
        session.step(0.02, process_connectors=False)
        mujoco.mj_forward(model, data)
        wrench = adapter._constraint_forces(data)[handle]
        slot = adapter.ball_pool.slot_for(handle)
        assert slot is not None

        solver = _solver_generalized_force(adapter, slot.equality_id)
        reported = _wrench_generalized_force(adapter, wrench)
        _, _, dof = adapter._free_joint(STRUT)
        dofs = slice(dof, dof + 6)

        assert wrench.force_magnitude_n > 0.1
        assert wrench.torque_magnitude_nm is not None and wrench.torque_magnitude_nm > 1e-3
        np.testing.assert_allclose(reported[dofs], solver[dofs], rtol=1e-9, atol=1e-10)
        # The snapshot carries the same wrench to the core.
        assert handle in session.adapter.snapshot().constraint_wrenches
    finally:
        session.shutdown()


def test_a_ball_retarget_is_refused_with_a_reason(tmp_path: Path, example_pack_dir: Path) -> None:
    from modsim_robotics.backends.base import ConnectionRetarget

    session, adapter = _session(_loaded(tmp_path, example_pack_dir), _scene(DOWN))
    try:
        (committed,) = _dock_all(session)
        assert isinstance(committed, DockCommitted)
        runtime = session.world.connections[committed.connection_id]
        update = ConnectionRetarget(
            handle=runtime.constraint_handle,
            connector_a_local=Transform.identity(),
            connector_b_local=Transform.identity(),
            relative_transform=runtime.relative_transform,
        )
        assert "is a ball" in (adapter.refusal_reason(update) or "")
        assert adapter.retarget_physical_connections((update,)) == (False,)
    finally:
        session.shutdown()
