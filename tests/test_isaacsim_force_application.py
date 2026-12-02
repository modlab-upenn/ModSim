"""Root wrench application must not materialize unrelated runtime state."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from isaacsim_fixtures import stub_adapter
from modsim_robotics.core.ids import ModuleInstanceId
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication


def test_root_wrenches_read_native_pose_and_com_once_without_a_full_snapshot(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    adapter = stub_adapter(monkeypatch)
    adapter._loaded = True
    adapter._simulation_view = SimpleNamespace(is_valid=True)
    first, second = ModuleInstanceId("first"), ModuleInstanceId("second")
    adapter._module_roots = {first: "root", second: "base"}
    adapter._body_indices = {(first, "root"): 2, (second, "base"): 0}
    adapter._bodies = {
        key: SimpleNamespace(IsValid=lambda: True)
        for key in ((first, "root"), (second, "base"), (first, "child"))
    }
    # The native body order differs from module iteration order. Row 1 is an
    # unrelated child. Root quaternions use xyzw, including a non-unit input.
    poses = np.array(
        [
            [-0.5, 0.6, -0.7, 0.5, 0.5, 0.5, 0.5],
            [9.0, 8.0, 7.0, 0.0, 0.0, 0.0, 1.0],
            [1.0, -2.0, 3.0, 0.0, 0.0, math.sqrt(2), math.sqrt(2)],
        ],
        dtype=np.float32,
    )
    coms = np.array(
        [[0.03, -0.01, 0.02, 0, 0, 0, 1], [0, 0, 0, 0, 0, 0, 1], [0.1, 0.2, 0.3, 0, 0, 0, 1]],
        dtype=np.float32,
    )
    before_poses, before_coms = poses.copy(), coms.copy()
    reads = {"poses": 0, "coms": 0}
    writes: list[tuple[str, Any]] = []

    def transforms() -> np.ndarray:
        reads["poses"] += 1
        return poses

    def local_coms() -> np.ndarray:
        reads["coms"] += 1
        return coms

    def forbidden(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("Root wrench application read unrelated snapshot or joint state")

    def wake(indices: np.ndarray) -> None:
        writes.append(("wake", indices.copy()))

    def apply(
        force: np.ndarray,
        torque: np.ndarray,
        position: np.ndarray,
        indices: np.ndarray,
        *,
        is_global: bool,
    ) -> None:
        writes.append(
            ("apply", (force.copy(), torque.copy(), position.copy(), indices.copy(), is_global))
        )

    monkeypatch.setattr(adapter, "snapshot", forbidden)
    adapter._articulations = {first: SimpleNamespace(get_dof_positions=forbidden)}
    adapter._body_view = SimpleNamespace(
        count=3,
        get_transforms=transforms,
        get_coms=local_coms,
        get_velocities=forbidden,
        wake_up=wake,
        apply_forces_and_torques_at_position=apply,
    )
    adapter._wrenches = {
        first: ((1.0, -2.0, 3.0), (-0.1, 0.2, -0.3)),
        second: ((-0.4, 0.5, -0.6), (0.7, -0.8, 0.9)),
    }
    adapter._apply_wrenches()

    assert reads == {"poses": 1, "coms": 1}
    assert [name for name, _ in writes] == ["wake", "apply"]
    force, torque, position, indices, is_global = writes[1][1]
    np.testing.assert_array_equal(indices, [2, 0])
    np.testing.assert_array_equal(writes[0][1], indices)
    assert indices.dtype == np.uint32 and is_global is True
    np.testing.assert_allclose(force, [[-0.4, 0.5, -0.6], [0, 0, 0], [1, -2, 3]])
    np.testing.assert_allclose(torque, [[0.7, -0.8, 0.9], [0, 0, 0], [-0.1, 0.2, -0.3]])
    # Independent 120-degree xyz-cycle and 90-degree Z rotations of local COMs.
    np.testing.assert_allclose(position, [[-0.48, 0.63, -0.71], [0, 0, 0], [0.8, -1.9, 3.3]])
    assert force.dtype == torque.dtype == position.dtype == np.float32
    np.testing.assert_array_equal(poses, before_poses)
    np.testing.assert_array_equal(coms, before_coms)
    assert adapter._time_s == 0.0


def test_no_root_wrenches_does_not_read_or_write_native_state() -> None:
    adapter = IsaacSimBackendAdapter(IsaacSimApplication())
    # An empty scene needs neither a view nor a running application for this
    # internal no-op; public stepping still owns all lifecycle validation.
    adapter._apply_wrenches()
    assert adapter._body_view is None and adapter._time_s == 0.0


@pytest.mark.parametrize("invalid", ["closed", "view", "body"])
def test_invalid_native_state_is_rejected_before_applying_root_forces(
    monkeypatch: pytest.MonkeyPatch, invalid: str
) -> None:
    from modsim_robotics.backends.base import BackendError

    adapter = stub_adapter(monkeypatch)
    module_id = ModuleInstanceId("root")
    adapter._loaded = True
    adapter._closed = invalid == "closed"
    adapter._simulation_view = SimpleNamespace(is_valid=invalid != "view")
    adapter._module_roots = {module_id: "root"}
    adapter._body_indices = {(module_id, "root"): 0}
    adapter._bodies = {(module_id, "root"): SimpleNamespace(IsValid=lambda: invalid != "body")}
    adapter._wrenches = {module_id: ((1.0, 0.0, 0.0), (0.0, 0.0, 0.0))}

    def forbidden(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("Invalid native state must not receive physical writes")

    adapter._body_view = SimpleNamespace(
        count=1,
        get_transforms=lambda: np.array([[0, 0, 0, 0, 0, 0, 1]], dtype=np.float32),
        get_coms=lambda: np.zeros((1, 7), dtype=np.float32),
        wake_up=forbidden,
        apply_forces_and_torques_at_position=forbidden,
    )
    with pytest.raises(BackendError, match=r"Load an Isaac|physics view|body was removed"):
        adapter._apply_wrenches()
