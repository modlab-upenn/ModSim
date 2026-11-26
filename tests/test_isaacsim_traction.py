"""Check measured tire slip, load bounds, and wheel-only force application."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest

from modsim_robotics.backends.base import BackendError
from modsim_robotics_backend_isaacsim._smores_contact import apply_smores_traction


class _Bodies:
    count = 3

    def __init__(self) -> None:
        self.poses: Any = np.array([[0, 0, 0.04, 0, 0, 0, 1]] * self.count, dtype=np.float64)
        self.velocities: Any = np.zeros((self.count, 6), dtype=np.float64)
        self.coms: Any = np.array([[0, 0, 0, 0, 0, 0, 1]] * self.count, dtype=np.float64)
        self.calls: list[tuple[Any, Any, Any, Any, bool]] = []
        self.awake: list[int] = []

    def get_transforms(self) -> Any:
        return self.poses

    def get_velocities(self) -> Any:
        return self.velocities

    def get_coms(self) -> Any:
        return self.coms

    def wake_up(self, indices: Any) -> None:
        self.awake.extend(int(index) for index in indices)

    def apply_forces_and_torques_at_position(
        self, forces: Any, torques: Any, positions: Any, indices: Any, is_global: bool
    ) -> None:
        self.calls.append((forces.copy(), torques, positions.copy(), indices.copy(), is_global))


class _Contacts:
    sensor_paths: tuple[str, ...] = ("/right", "/left")

    def __init__(self) -> None:
        self.forces: Any = np.array([[1.0], [2.0]], dtype=np.float64)
        self.points: Any = np.zeros((2, 3), dtype=np.float64)
        self.normals: Any = np.array([[0, 0, 1], [0, 0, 1]], dtype=np.float64)
        self.separations: Any = np.zeros((2, 1), dtype=np.float64)
        self.counts: Any = np.ones((2, 1), dtype=np.uint32)
        self.starts: Any = np.array([[0], [1]], dtype=np.uint32)
        self.requested_dt: list[float] = []

    def get_normal_contact_data(self, dt_s: float) -> tuple[Any, Any, Any, Any, Any, Any]:
        self.requested_dt.append(dt_s)
        return (
            self.forces,
            self.points,
            self.normals,
            self.separations,
            self.counts,
            self.starts,
        )


_INDICES = {"/left": 1, "/right": 2}


def test_spinning_wheels_receive_forward_force_and_resisting_lever_arm_torque() -> None:
    bodies, contacts = _Bodies(), _Contacts()
    bodies.velocities[1:, 4] = 1.0  # Positive Y wheel spin: bottom slips toward -X.
    apply_smores_traction(bodies, contacts, _INDICES, 0.002)
    forces, torques, positions, indices, is_global = bodies.calls[0]
    assert contacts.requested_dt == [0.002]
    assert set(indices) == {1, 2}
    assert forces[0] == pytest.approx((0, 0, 0))  # No root-body propulsion.
    assert forces[1] == pytest.approx((0.8, 0, 0))
    assert forces[2] == pytest.approx((0.8, 0, 0))
    assert torques is None  # Native application at the point supplies the moment.
    assert is_global
    for index in indices:
        radius = positions[index] - bodies.poses[index, :3]
        moment = np.cross(radius, forces[index])
        assert moment == pytest.approx((0, -0.032, 0))
        contact_velocity = np.cross(bodies.velocities[index, 3:], radius)
        assert (
            sum(float(a) * float(b) for a, b in zip(forces[index], contact_velocity, strict=True))
            < 0.0
        )


def test_load_caps_extra_traction_independently_and_preserves_sensor_mapping() -> None:
    bodies, contacts = _Bodies(), _Contacts()
    bodies.velocities[1:, 4] = 100.0
    apply_smores_traction(bodies, contacts, _INDICES, 0.004)
    forces, _, _, _, _ = bodies.calls[0]
    assert forces[1] == pytest.approx((1.9, 0, 0))  # /left has measured load 2 N.
    assert forces[2] == pytest.approx((0.95, 0, 0))


@pytest.mark.parametrize("velocity", [(0.04, 0, 0, 0, 1, 0), (0, 0.3, 0, 0, 0, 0)])
def test_pure_rolling_and_pure_lateral_motion_have_no_added_force(
    velocity: tuple[float, float, float, float, float, float],
) -> None:
    bodies, contacts = _Bodies(), _Contacts()
    bodies.velocities[1:] = velocity
    apply_smores_traction(bodies, contacts, _INDICES, 0.002)
    assert bodies.calls == []
    assert bodies.awake == []


def test_world_heading_and_local_com_offset_determine_actual_contact_slip() -> None:
    bodies, contacts = _Bodies(), _Contacts()
    sine = math.sqrt(0.5)
    bodies.poses[1:, 3:] = (0, 0, sine, sine)  # Local X now world Y; axle now -X.
    bodies.coms[1:, :3] = (0, 0, 0.01)
    bodies.velocities[1:, 3] = -1.0
    apply_smores_traction(bodies, contacts, _INDICES, 0.002)
    forces, _, _, _, _ = bodies.calls[0]
    # Contact lever arm is 5 cm from COM, rather than 4 cm from link origin.
    assert forces[1] == pytest.approx((0, 1.0, 0), abs=1e-7)
    assert forces[2] == pytest.approx((0, 0.95, 0), abs=1e-7)


@pytest.mark.parametrize("mode", ["no_contacts", "no_load", "zero_initial_buffers"])
def test_no_contact_or_no_measured_load_produces_no_force(mode: str) -> None:
    bodies, contacts = _Bodies(), _Contacts()
    bodies.velocities[1:, 4] = 1.0
    if mode == "no_contacts":
        contacts.counts[:] = 0
    elif mode == "no_load":
        contacts.forces[:] = 0
    else:
        contacts.counts[:] = contacts.starts[:] = 0
        contacts.forces[:] = contacts.points[:] = contacts.normals[:] = 0
    apply_smores_traction(bodies, contacts, _INDICES, 0.002)
    assert bodies.calls == []


def test_multiple_patch_points_use_normal_load_weighted_native_point() -> None:
    bodies, contacts = _Bodies(), _Contacts()
    contacts.sensor_paths = ("/left",)
    contacts.forces[:] = [[1], [3]]
    contacts.points[:, 1] = (-0.01, 0.03)
    contacts.counts = np.array([[2]], dtype=np.uint32)
    contacts.starts = np.array([[0]], dtype=np.uint32)
    bodies.velocities[1, 4] = 1.0
    apply_smores_traction(bodies, contacts, _INDICES, 0.002)
    forces, _, positions, indices, _ = bodies.calls[0]
    assert list(indices) == [1]
    assert forces[1] == pytest.approx((0.8, 0, 0))
    assert positions[1] == pytest.approx((0, 0.02, 0))


@pytest.mark.parametrize("invalid", ["contact_nan", "state_nan", "bounds", "mapping"])
def test_invalid_later_sensor_cannot_apply_a_partial_force_batch(invalid: str) -> None:
    bodies, contacts = _Bodies(), _Contacts()
    bodies.velocities[1:, 4] = 1.0
    mapping = dict(_INDICES)
    if invalid == "contact_nan":
        contacts.normals[1, 0] = float("nan")
    elif invalid == "state_nan":
        bodies.velocities[1, 0] = float("nan")
    elif invalid == "bounds":
        contacts.counts[1, 0] = 2
    else:
        del mapping["/left"]
    with pytest.raises(BackendError):
        apply_smores_traction(bodies, contacts, mapping, 0.002)
    assert bodies.calls == []
    assert bodies.awake == []


def test_unused_native_capacity_need_not_contain_finite_values() -> None:
    bodies, contacts = _Bodies(), _Contacts()
    contacts.counts[1, 0] = 0
    contacts.points[1] = contacts.normals[1] = float("nan")
    bodies.velocities[2, 4] = 1.0
    apply_smores_traction(bodies, contacts, _INDICES, 0.002)
    assert list(bodies.calls[0][3]) == [2]


@pytest.mark.parametrize("dt_s", [0.0, -0.1, float("nan"), float("inf")])
def test_invalid_solver_interval_is_rejected_before_native_reads(dt_s: float) -> None:
    bodies, contacts = _Bodies(), _Contacts()
    with pytest.raises(BackendError, match="timestep"):
        apply_smores_traction(bodies, contacts, _INDICES, dt_s)
    assert contacts.requested_dt == []
