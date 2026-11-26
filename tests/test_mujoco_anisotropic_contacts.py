"""Verify wheel-frame friction reaches MuJoCo's actual constraint solver."""

# ruff: noqa: E402 -- optional engine must be skipped before backend imports

from __future__ import annotations

from types import SimpleNamespace
from typing import Any, cast

import pytest

mujoco = pytest.importorskip("mujoco")
import numpy as np

from modsim_robotics.backends.base import BackendError, BackendHandleRegistry
from modsim_robotics_backend_mujoco.adapter import MuJoCoBackendAdapter
from modsim_robotics_backend_mujoco.scene import GROUND_GEOM, CompiledScene

pytestmark = pytest.mark.mujoco


def _adapter(
    jacobian: str, cone: str, integrator: str, solver: str, *, tires: bool = True
) -> MuJoCoBackendAdapter:
    model = mujoco.MjModel.from_xml_string(f"""<mujoco>
      <option timestep="0.002" jacobian="{jacobian}" cone="{cone}"
              integrator="{integrator}" solver="{solver}"/>
      <worldbody><geom name="{GROUND_GEOM}" type="plane" size="1 1 .1"/>
        <body pos="0 0 .049"><freejoint/>
          <geom name="tire" type="sphere" size=".05" mass="1"
                quat="0.7071067811865476 -0.5 0.5 0"/>
        </body></worldbody>
      <contact><pair geom1="{GROUND_GEOM}" geom2="tire" condim="3"
                     friction=".05 1 .001 .001 .001"/></contact>
    </mujoco>""")
    data = mujoco.MjData(model)
    data.qvel[:2] = (0.2, 0.1)
    adapter = MuJoCoBackendAdapter()
    adapter._compiled = CompiledScene(  # pyright: ignore[reportPrivateUsage]
        model=model,
        handles=BackendHandleRegistry(),
        anisotropic_ground_geoms=(model.geom("tire").id,) if tires else (),
    )
    adapter._data = data  # pyright: ignore[reportPrivateUsage]
    mujoco.mj_forward(model, data)
    adapter._after_forward(model, data)  # pyright: ignore[reportPrivateUsage]
    return adapter


@pytest.mark.parametrize("jacobian", ["dense", "sparse"])
@pytest.mark.parametrize("cone", ["elliptic", "pyramidal"])
@pytest.mark.parametrize("integrator", ["Euler", "implicitfast"])
@pytest.mark.parametrize("solver", ["Newton", "CG", "PGS"])
def test_aligned_tire_frame_rebuilds_native_jacobian_velocity_and_friction_response(
    jacobian: str, cone: str, integrator: str, solver: str
) -> None:
    adapter = _adapter(jacobian, cone, integrator, solver)
    model, actual = adapter.model, adapter.data
    expected = mujoco.MjData(model)
    expected.qvel[:] = actual.qvel
    mujoco.mj_step1(model, expected)
    original_jacobian = expected.efc_J.copy()
    original_velocity = expected.efc_vel.copy()
    assert adapter._align_anisotropic_ground_contacts(model, expected)  # pyright: ignore[reportPrivateUsage]
    # Changing the displayed frame alone does not change the solver's cache.
    np.testing.assert_array_equal(expected.efc_J, original_jacobian)
    np.testing.assert_array_equal(expected.efc_vel, original_velocity)
    mujoco.mj_makeConstraint(model, expected)
    mujoco.mj_island(model, expected)
    mujoco.mj_projectConstraint(model, expected)
    mujoco.mj_referenceConstraint(model, expected)
    assert float(np.max(np.abs(expected.efc_J - original_jacobian))) > 0.3
    jacobian_velocity = np.zeros(expected.nefc)
    mujoco.mj_mulJacVec(model, expected, jacobian_velocity, expected.qvel)
    np.testing.assert_allclose(expected.efc_vel, jacobian_velocity, atol=1e-12)
    mujoco.mj_step2(model, expected)
    # The adapter prepares the next instant before returning. Rebuild the
    # independent reference at that instant too, preserving current snapshots.
    mujoco.mj_step1(model, expected)
    adapter._prepare_anisotropic_ground_contacts(model, expected)  # pyright: ignore[reportPrivateUsage]

    adapter.step(model.opt.timestep)
    np.testing.assert_allclose(actual.efc_J, expected.efc_J, atol=1e-12)
    np.testing.assert_allclose(actual.efc_vel, expected.efc_vel, atol=1e-12)
    np.testing.assert_allclose(actual.qfrc_constraint, expected.qfrc_constraint, atol=1e-12)
    np.testing.assert_allclose(actual.qvel, expected.qvel, atol=1e-12)
    assert np.isfinite(actual.qpos).all()


def test_models_without_authored_tire_pairs_keep_the_default_native_step() -> None:
    adapter = _adapter("dense", "elliptic", "implicitfast", "Newton", tires=False)
    expected = mujoco.MjData(adapter.model)
    expected.qvel[:] = adapter.data.qvel
    mujoco.mj_step(adapter.model, expected)
    adapter.step(adapter.model.opt.timestep)
    np.testing.assert_array_equal(adapter.data.qvel, expected.qvel)
    np.testing.assert_array_equal(adapter.data.qpos, expected.qpos)


def test_implicit_flex_metric_is_rejected_before_arena_rebuild_or_integration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    adapter = _adapter("dense", "elliptic", "implicitfast", "Newton")
    adapter._data = cast(Any, SimpleNamespace(efm_active=True))  # pyright: ignore[reportPrivateUsage]

    def step1(_model: Any, _data: Any) -> None:
        return None

    def aligned(_adapter: MuJoCoBackendAdapter, _model: Any, _data: Any) -> bool:
        return True

    def forbidden(_model: Any, _data: Any) -> None:
        raise AssertionError("unsafe arena rebuild/integration was attempted")

    monkeypatch.setattr(mujoco, "mj_step1", step1)
    monkeypatch.setattr(MuJoCoBackendAdapter, "_align_anisotropic_ground_contacts", aligned)
    monkeypatch.setattr(mujoco, "mj_makeConstraint", forbidden)
    monkeypatch.setattr(mujoco, "mj_step2", forbidden)
    with pytest.raises(BackendError, match="implicit flex metric"):
        adapter.step(adapter.model.opt.timestep)
