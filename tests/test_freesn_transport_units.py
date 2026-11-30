"""Continuous attachments and overload dimensions survive Inspector boundaries."""

from __future__ import annotations

import json
import os
from typing import Any, cast

import pytest

from modsim_robotics.core.ids import ConnectorInstanceId
from modsim_robotics.model_views import ModelViewFactory, SphericalAttachmentView
from modsim_robotics.robot_packs.schema import ModelViewSpec, RobotPack, SurfaceRealization
from modsim_robotics.runtime.inspection import build_runtime_inspector_frame
from modsim_robotics.runtime.inspection_protocol import (
    RUNTIME_PROTOCOL_PREFIX,
    RuntimeFrame,
    RuntimeProtocolError,
    decode_runtime_message,
    encode_runtime_message,
)
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics.units import QuantityKind, UnitPreferences, quantity_for_field
from surface_fixtures import strut_pose, surface_pack, surface_scene


def _surface_message(pack: RobotPack) -> RuntimeFrame:
    session = RuntimeSession.create(
        surface_pack(pack),
        surface_scene(strut_pose((0.0, 0.0, -1.0)), strut_pose((1.0, 0.0, 0.0))),
        "mock",
    )
    try:
        surface = ConnectorInstanceId("node_0/shell")
        for number in range(2):
            session.request_dock(ConnectorInstanceId(f"strut_{number}/upper"), surface)
        session.step(0.002)
        assert len(session.world.connections) == 2
        frame = build_runtime_inspector_frame(
            session,
            ModelViewSpec(id="attachments", builder="spherical_attachment"),
            ModelViewFactory(),
        )
        return RuntimeFrame(frame=frame)
    finally:
        session.shutdown()


def test_spherical_attachments_round_trip_with_capacity_geometry_and_realization(
    example_pack: RobotPack,
) -> None:
    message = _surface_message(example_pack)
    decoded = decode_runtime_message(encode_runtime_message(message))
    assert decoded == message
    assert isinstance(decoded, RuntimeFrame)
    view = decoded.frame.view
    assert isinstance(view, SphericalAttachmentView)
    assert len(view.vertices_local) == 42 and len(view.faces) == 80
    assert len(view.surfaces) == 1
    occupancy = view.surfaces[0]
    assert occupancy.capacity >= 2 and len(occupancy.attachments) == 2
    assert all(
        cell.realization is SurfaceRealization.DRIVEN_FIXED for cell in occupancy.attachments
    )
    assert len({cell.face_index for cell in occupancy.attachments}) == 2
    assert view.model_dump_json() == message.frame.view.model_dump_json()


def test_spherical_transport_rejects_an_attachment_outside_the_grid(
    example_pack: RobotPack,
) -> None:
    document = cast(dict[str, Any], json.loads(_surface_message(example_pack).model_dump_json()))
    document["frame"]["view"]["surfaces"][0]["attachments"][0]["vertex_index"] = 9999
    with pytest.raises(RuntimeProtocolError, match="outside the grid"):
        decode_runtime_message(RUNTIME_PROTOCOL_PREFIX + json.dumps(document) + "\n")


@pytest.mark.parametrize(
    ("quantity", "measured", "limit", "display"),
    [
        ("force_magnitude", 20.0, 10.0, "0.02 kN"),
        ("normal_force", 20.0, 10.0, "0.02 kN"),
        ("shear_force", 20.0, 10.0, "0.02 kN"),
        ("bending_moment", 0.02, 0.01, "20 N*mm"),
        ("torsion_moment", 0.02, 0.01, "20 N*mm"),
        ("magnet_height", 0.004, 0.003, "4 mm"),
    ],
)
def test_overload_units_follow_the_measured_quantity_through_transport(
    quantity: str, measured: float, limit: float, display: str, example_pack: RobotPack
) -> None:
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    from modsim_robotics.runtime.inspection import RuntimeEventRow
    from modsim_robotics_studio.runtime_events import RuntimeEventTableModel

    message = _surface_message(example_pack)
    row = RuntimeEventRow(
        sequence=0,
        time_s=0.002,
        kind="ConnectorOverloaded",
        subject="strut_0/upper <-> node_0/shell",
        detail="Canonical diagnostic",
        measured_force_n=measured,
        force_limit_n=limit,
        overload_quantity=quantity,
    )
    outgoing = RuntimeFrame(
        frame=message.frame.model_copy(
            update={"events": (row,), "event_start_sequence": 0, "next_event_sequence": 1}
        )
    )
    decoded = decode_runtime_message(encode_runtime_message(outgoing))
    assert isinstance(decoded, RuntimeFrame)
    model = RuntimeEventTableModel()
    model.set_units(UnitPreferences(length_unit="mm", force_unit="kN", torque_unit="N*mm"))
    model.set_events(decoded.frame.events)
    assert display in str(model.data(model.index(0, 3)))
    assert decoded.frame.events[0].measured_force_n == measured
    assert decoded.frame.events[0].overload_quantity == quantity


@pytest.mark.parametrize(
    ("field", "kind"),
    [
        ("magnet_height_offset_m", QuantityKind.LENGTH),
        ("magnet_release_height_m", QuantityKind.LENGTH),
        ("track_m", QuantityKind.LENGTH),
        ("center_m", QuantityKind.LENGTH),
        ("seat_gap_m", QuantityKind.LENGTH),
        ("magnet_height_m", QuantityKind.LENGTH),
        ("spin_rad", QuantityKind.ANGLE),
        ("face_residual_rad", QuantityKind.ANGLE),
        ("vertex_residual_rad", QuantityKind.ANGLE),
        ("polar_rad", QuantityKind.ANGLE),
        ("azimuth_rad", QuantityKind.ANGLE),
        ("min_separation_rad", QuantityKind.ANGLE),
        ("tangential_velocity_m_s", QuantityKind.LINEAR_VELOCITY),
        ("spin_rate_rad_s", QuantityKind.ANGULAR_VELOCITY),
        ("physics_timestep_s", QuantityKind.TIME),
        ("max_timestep_s", QuantityKind.TIME),
        ("created_at_s", QuantityKind.TIME),
        ("max_torsion_moment_nm", QuantityKind.TORQUE),
    ],
)
def test_continuous_docking_fields_have_explicit_unit_metadata(
    field: str, kind: QuantityKind
) -> None:
    assert quantity_for_field(field) is kind
