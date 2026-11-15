"""Continuous docking Phase 3 on MuJoCo: retarget, convergence, loops, snapping and loads.

The scenes use the synthetic sphere/strut pack with MuJoCo-compilable assets
(``surface_assets``): a sphere node and a strut with a body and two wheels.
Gravity is off throughout, so every load on a weld is one the test applies.
"""

# ruff: noqa: E402 -- optional MuJoCo must be skipped before backend imports

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import pytest

mujoco = pytest.importorskip("mujoco", reason="the MuJoCo backend extra is not installed")

import numpy as np

from modsim_robotics.backends.base import ConnectionRetarget
from modsim_robotics.core.entities import JointCommand
from modsim_robotics.core.events import ConnectorOverloaded, DockCommitted, Event, UndockCommitted
from modsim_robotics.core.ids import (
    ConnectionId,
    ConnectorInstanceId,
    ConstraintHandle,
    JointInstanceId,
    ModuleInstanceId,
)
from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
from modsim_robotics.core.snapshot import ConstraintWrench
from modsim_robotics.core.transforms import (
    Transform,
    Vec3,
    angle_between,
    minimal_rotation,
    quat_angle,
    quat_from_axis_angle,
    vec_add,
    vec_cross,
    vec_dot,
    vec_norm,
    vec_normalize,
    vec_scale,
    vec_sub,
)
from modsim_robotics.robot_packs import LoadedRobotPack, RobotPackLoader
from modsim_robotics.robot_packs.schema import AlignmentMode, ControlMode, SurfaceRealization
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics.runtime.surface_slide import SurfaceSlideCommand
from modsim_robotics_backend_mujoco.adapter import MuJoCoBackendAdapter
from modsim_robotics_backend_mujoco.scene import body_name
from modsim_robotics_backend_mujoco.welds import (
    ANCHOR,
    RELPOSE_POSITION,
    RELPOSE_ROTATION,
    ContactExclusionPool,
    ContactExclusionPoolExhaustedError,
    body_relative_transform,
    collision_signature,
    weld_body_relpose,
)
from surface_assets import STRUT_CONTACT_LINKS, TRACK_M, WHEEL_RADIUS_M, wheeled_surface_pack
from surface_fixtures import HALF_LENGTH_M, NODE, strut_id, strut_pose, surface_scene

pytestmark = pytest.mark.mujoco

RADIUS_M = 0.12
SHELL = ConnectorInstanceId("node_0/shell")
UPPER = ConnectorInstanceId("strut_0/upper")
STRUT = strut_id(0)
DOWN: Vec3 = (0.0, 0.0, -1.0)
STEP_S = 0.001


def _loaded(tmp_path: Path, example_pack_dir: Path, **options: Any) -> LoadedRobotPack:
    base = RobotPackLoader().load(example_pack_dir)
    return wheeled_surface_pack(base, tmp_path / "pack", radius_m=RADIUS_M, **options)


def _session(
    loaded: LoadedRobotPack, *struts: Transform, timestep_s: float = STEP_S
) -> tuple[RuntimeSession, MuJoCoBackendAdapter]:
    scene = surface_scene(*(struts or (strut_pose(DOWN, radius_m=RADIUS_M),)))
    scene = scene.with_world(WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), timestep_s=timestep_s))
    session = RuntimeSession.create(loaded, scene, "mujoco")
    adapter = session.adapter
    assert isinstance(adapter, MuJoCoBackendAdapter)
    return session, adapter


def _dock(session: RuntimeSession) -> tuple[DockCommitted, ...]:
    for proposal in session.proposals():
        session.request_dock(proposal.connector_a, proposal.connector_b)
    events = session.step(STEP_S)
    return tuple(event for event in events if isinstance(event, DockCommitted))


def _signature(adapter: MuJoCoBackendAdapter, module: ModuleInstanceId, link: str) -> int:
    return collision_signature(
        adapter.model.body(body_name(module, link)).id,
        adapter.model.body(body_name(NODE, "base_link")).id,
    )


# ----------------------------------------------------------------------
# contact-exclusion slots for multi-body struts (14.5)
# ----------------------------------------------------------------------


def test_a_multi_body_strut_docks_as_driven_fixed_and_excludes_every_contact_link(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    session, adapter = _session(_loaded(tmp_path, example_pack_dir))
    try:
        assert adapter._require_compiled().exclusions_per_weld == 1 + len(STRUT_CONTACT_LINKS)

        (committed,) = _dock(session)

        assert committed.realization is SurfaceRealization.DRIVEN_FIXED
        expected = {_signature(adapter, STRUT, link) for link in STRUT_CONTACT_LINKS}
        active = {int(value) for value in adapter.model.exclude_signature if value}
        assert active == expected

        session.request_undock(committed.connection_id)
        assert any(isinstance(event, UndockCommitted) for event in session.step(STEP_S))
        assert not adapter.model.exclude_signature.any()
        assert adapter._contact_exclusions.in_use == 0
        assert adapter.weld_pool.in_use == 0
    finally:
        session.shutdown()


def test_the_exclusion_reservation_fills_every_weld_slot_at_once(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """Every weld slot can hold a multi-body strut, so the pool never runs dry first."""
    struts = (
        strut_pose(DOWN, radius_m=RADIUS_M),
        strut_pose((1.0, 0.0, 0.0), radius_m=RADIUS_M),
        strut_pose((0.0, 1.0, 0.0), radius_m=RADIUS_M),
    )
    session, adapter = _session(_loaded(tmp_path, example_pack_dir), *struts)
    try:
        committed = _dock(session)
        assert len(committed) == 3
        assert {event.realization for event in committed} == {SurfaceRealization.DRIVEN_FIXED}
        assert adapter._contact_exclusions.in_use == 3 * len(STRUT_CONTACT_LINKS)
        assert adapter._contact_exclusions.capacity == adapter.weld_pool.capacity * (
            1 + len(STRUT_CONTACT_LINKS)
        )
    finally:
        session.shutdown()


def test_a_multi_pair_exclusion_claim_is_all_or_nothing() -> None:
    pool = ContactExclusionPool.over(tuple(range(4)))
    first = pool.claim_pairs(ConstraintHandle("a"), ((1, 2), (2, 1), (1, 3)))
    assert len(first) == 2, "pairs with one signature share an entry"

    with pytest.raises(ContactExclusionPoolExhaustedError, match="needs 3"):
        pool.claim_pairs(ConstraintHandle("b"), ((4, 5), (4, 6), (4, 7)))
    assert pool.in_use == 2

    assert pool.signatures_of(ConstraintHandle("a")) == (
        collision_signature(1, 2),
        collision_signature(1, 3),
    )
    assert len(pool.release(ConstraintHandle("a"))) == 2
    assert pool.in_use == 0
    assert pool.signatures_of(ConstraintHandle("a")) == ()


# ----------------------------------------------------------------------
# side-A nominal snapping (12, 14.4)
# ----------------------------------------------------------------------


def test_a_lone_struts_nominal_surface_dock_moves_the_strut_and_not_the_node(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    loaded = _loaded(
        tmp_path,
        example_pack_dir,
        magnet={"docking_policy": {"alignment": "nominal", "redock_cooldown_s": 0.2}},
    )
    pose = strut_pose(
        DOWN,
        radius_m=RADIUS_M,
        gap_m=0.0015,
        spin_rad=0.4,
        tilt_axis=(1.0, 0.0, 0.0),
        tilt_rad=0.06,
    )
    session, _ = _session(loaded, pose)
    try:
        node_before = session.world.module(NODE).pose
        (committed,) = _dock(session)
        assert committed.attachment is not None
        # The event records the measured contact; the snap shows at the next ingest.
        assert committed.alignment is AlignmentMode.NOMINAL
        assert not committed.nominal_alignment_withheld

        for _ in range(100):
            session.step(STEP_S, process_connectors=False)
        attachment = session.world.surface_attachment(committed.connection_id)
        assert attachment is not None
        assert attachment.seat_gap_m == pytest.approx(0.0, abs=1e-6)
        assert attachment.spin_rad == pytest.approx(committed.attachment.spin_rad, abs=1e-6)
        point = session.world.connector(UPPER)
        # Seated below the node, the upper docking axis points straight up at its centre.
        tilt = angle_between(point.world_docking_axis, (0.0, 0.0, 1.0))
        assert tilt == pytest.approx(0.0, abs=1e-6), "the snap kept the strut's tilt"
        assert session.world.module(NODE).pose.is_close(
            node_before, position_tolerance_m=1e-9, orientation_tolerance_rad=1e-9
        ), "the snap moved the node"
    finally:
        session.shutdown()


# ----------------------------------------------------------------------
# retarget and its wrench (7.2)
# ----------------------------------------------------------------------


def _retarget(
    session: RuntimeSession, connection: ConnectionId, angle: float
) -> ConnectionRetarget:
    """A retarget that slides the attachment by ``angle`` about the shell's x axis and spins it."""
    runtime = session.world.connections[connection]
    attachment = session.world.surface_attachment(connection)
    assert attachment is not None
    slide = Transform(rotation=quat_from_axis_angle((1.0, 0.0, 0.0), angle))
    spin = Transform(rotation=quat_from_axis_angle((0.0, 0.0, 1.0), 2 * angle))
    shell = session.world.connector(runtime.connector_b)
    return ConnectionRetarget(
        handle=runtime.constraint_handle,
        connector_a_local=session.world.connector(runtime.connector_a).local_pose,
        connector_b_local=shell.local_pose.compose(slide)
        .compose(attachment.frame_local)
        .compose(spin),
        relative_transform=runtime.relative_transform,
    )


def test_a_retarget_rewrites_only_the_weld_pose(tmp_path: Path, example_pack_dir: Path) -> None:
    """No body is moved directly: the new pose lives in ``eq_data`` until the solver acts.

    A surface weld's anchor is the strut's origin (body A), so a retarget
    rewrites the anchor with the relpose; the relpose position is then the
    same point seen from body A, which is body A's origin.
    """
    session, adapter = _session(_loaded(tmp_path, example_pack_dir))
    try:
        (committed,) = _dock(session)
        handle = session.world.connections[committed.connection_id].constraint_handle
        slot = adapter.weld_pool.slot_for(handle)
        assert slot is not None
        update = _retarget(session, committed.connection_id, 0.3)
        model, data = adapter._require_loaded()
        qpos, qvel = data.qpos.copy(), data.qvel.copy()

        assert adapter.retarget_physical_connections((update,)) == (True,)

        relative = body_relative_transform(
            update.connector_a_local, update.connector_b_local, update.relative_transform
        )
        row = model.eq_data[slot.equality_id]
        held = weld_body_relpose(row)
        np.testing.assert_allclose(held.translation, relative.translation, atol=1e-15)
        np.testing.assert_allclose(held.rotation, relative.rotation, atol=1e-15)
        np.testing.assert_allclose(row[ANCHOR], relative.inverse().translation, atol=1e-15)
        np.testing.assert_allclose(row[RELPOSE_POSITION], (0.0, 0.0, 0.0), atol=1e-15)
        np.testing.assert_allclose(row[RELPOSE_ROTATION], relative.rotation, atol=1e-15)
        np.testing.assert_array_equal(data.qpos, qpos)
        np.testing.assert_array_equal(data.qvel, qvel)
    finally:
        session.shutdown()


# ----------------------------------------------------------------------
# convergence onto a retargeted pose (7.2)
# ----------------------------------------------------------------------

TIME_CONSTANT_S = 0.01
"""The reserved welds' solref time constant in these scenes (``constraint_time_constant_s``)."""
CONTROL_STEP_S = 0.01
CONVERGENCE_M = 1e-4
CONVERGENCE_STEPS = round(5 * TIME_CONSTANT_S / STEP_S)
"""Five constraint time constants, in internal steps."""


class _RecordingAdapter(MuJoCoBackendAdapter):
    """Keeps every accepted retarget, so a test knows the target the weld is driven to."""

    __slots__ = ("accepted",)

    def __init__(self, **options: Any) -> None:
        super().__init__(**options)
        self.accepted: list[ConnectionRetarget] = []

    def retarget_physical_connections(
        self, updates: tuple[ConnectionRetarget, ...]
    ) -> tuple[bool, ...]:
        flags = super().retarget_physical_connections(updates)
        self.accepted.extend(u for u, ok in zip(updates, flags, strict=True) if ok)
        return flags


def _sliding_session(
    tmp_path: Path, example_pack_dir: Path
) -> tuple[RuntimeSession, ConnectionId, _RecordingAdapter]:
    adapter = _RecordingAdapter(constraint_time_constant_s=TIME_CONSTANT_S)
    scene = surface_scene(strut_pose(DOWN, radius_m=RADIUS_M)).with_world(
        WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), timestep_s=STEP_S)
    )
    session = RuntimeSession.create(_loaded(tmp_path, example_pack_dir), scene, adapter)
    (committed,) = _dock(session)
    return session, committed.connection_id, adapter


def _tracking_error(adapter: MuJoCoBackendAdapter, update: ConnectionRetarget) -> float:
    """Return how far the strut's connector is from where ``update`` puts it, in metres."""
    node = adapter._body_world_transform(adapter.model.body(body_name(NODE, "base_link")).id)
    expected = node.compose(update.connector_b_local).compose(update.relative_transform.inverse())
    actual = adapter._connector_world_transform(UPPER)
    return vec_norm(vec_sub(actual.translation, expected.translation))


def _slide_command(speed_m_s: float) -> SurfaceSlideCommand:
    return SurfaceSlideCommand(
        tangential_velocity_m_s=(speed_m_s, 0.0), spin_rate_rad_s=2 * speed_m_s / RADIUS_M
    )


def test_a_step_slide_converges_within_five_time_constants(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """One slide step jumps the target 0.25 mm; the strut is within 0.1 mm of it after 5 tau.

    MuJoCo's weld settles with a slow tail (about a fifth of the jump still
    rings at 6 to 10 tau with this geometry), so the error is checked from 5 tau
    to 20 tau, not only at 5 tau.
    """
    session, connection, adapter = _sliding_session(tmp_path, example_pack_dir)
    try:
        session.set_surface_slide(connection, _slide_command(0.025))
        session.step(CONTROL_STEP_S)
        session.clear_surface_slide()
        (update,) = adapter.accepted
        jump = _tracking_error(adapter, update)
        assert jump > 2e-4, "the step should start well outside the tolerance"

        errors: list[float] = []
        for _ in range(4 * CONVERGENCE_STEPS):
            session.step(STEP_S)
            errors.append(_tracking_error(adapter, update))

        assert len(adapter.accepted) == 1
        assert max(errors[CONVERGENCE_STEPS - 1 :]) < CONVERGENCE_M
    finally:
        session.shutdown()


def test_a_constant_velocity_slide_reaches_each_target_within_five_time_constants(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """At 20 mm/s the strut lags about 2 to 2.5 tau, so it passes every target in 5 tau.

    The distance to the latest target is about that lag times the speed
    (around 0.5 mm here); the bound is on the delay, as the closest of the
    targets commanded during the last five time constants.
    """
    session, connection, adapter = _sliding_session(tmp_path, example_pack_dir)
    try:
        session.set_surface_slide(connection, _slide_command(0.02))
        worst = 0.0
        for index in range(6 * CONVERGENCE_STEPS):
            session.step(STEP_S)
            assert session.surface_slide_report.refusals == ()
            if index < CONVERGENCE_STEPS:
                continue
            window = adapter.accepted[-CONVERGENCE_STEPS:]
            worst = max(worst, min(_tracking_error(adapter, update) for update in window))
        assert worst < CONVERGENCE_M
    finally:
        session.shutdown()


# ----------------------------------------------------------------------
# closed loops of connections (7.2)
# ----------------------------------------------------------------------

LOOP_RATE_RAD_S = 0.5
LOOP_DURATION_S = 1.0
LOOP_TOLERANCE_RAD = 5e-3
TRIANGLE_SEPARATION_RAD = 1.012
"""Just under 60 degrees, as FreeSN's shell should be (docs/continuous_docking.md 14.1)."""
UP: Vec3 = (0.0, 0.0, 1.0)


def _loop_pack(
    tmp_path: Path, example_pack_dir: Path, *, separation_rad: float, tilt_rad: float | None = None
) -> LoadedRobotPack:
    surface = {
        "shape": "sphere",
        "center_m": [0.0, 0.0, 0.0],
        "radius_m": RADIUS_M,
        "capacity": 4,
        "min_separation_rad": separation_rad,
    }
    if tilt_rad is None:
        return _loaded(tmp_path, example_pack_dir, shell={"surface": surface})
    acceptance = {
        "acceptance_region": {
            "shape": "sphere",
            "position_tolerance_m": 0.003,
            "orientation_tolerance_rad": tilt_rad,
            "max_relative_velocity_m_s": 0.05,
        }
    }
    return _loaded(
        tmp_path, example_pack_dir, shell=acceptance | {"surface": surface}, magnet=acceptance
    )


def _azimuth(session: RuntimeSession, connection: ConnectionId) -> float:
    """The attachment's angle about the node's z axis, from its x axis."""
    attachment = session.world.surface_attachment(connection)
    assert attachment is not None
    return math.atan2(attachment.normal_local[1], attachment.normal_local[0])


def _turned(before: float, after: float) -> float:
    """Return ``after - before`` wrapped into (-pi, pi]."""
    return math.remainder(after - before, math.tau)


def _orbit(session: RuntimeSession, connections: list[ConnectionId]) -> tuple[list[Event], float]:
    """Slide ``connections`` as one rigid turn about their node's z axis; return events, peak force.

    The turn, written in each attachment's frame, is the same at every
    instant: tangential velocity ``omega z x p`` and spin ``omega z . n``.
    """
    for connection in connections:
        attachment = session.world.surface_attachment(connection)
        assert attachment is not None
        frame = attachment.frame_local
        velocity = vec_scale(vec_cross(UP, frame.translation), LOOP_RATE_RAD_S)
        session.set_surface_slide(
            connection,
            SurfaceSlideCommand(
                tangential_velocity_m_s=(
                    vec_dot(velocity, frame.apply_direction((1.0, 0.0, 0.0))),
                    vec_dot(velocity, frame.apply_direction((0.0, 1.0, 0.0))),
                ),
                spin_rate_rad_s=LOOP_RATE_RAD_S * frame.apply_direction(UP)[2],
            ),
        )
    events: list[Event] = []
    peak_n = 0.0
    for _ in range(round(LOOP_DURATION_S / CONTROL_STEP_S)):
        events.extend(session.step(CONTROL_STEP_S))
        assert session.surface_slide_report.refusals == ()
        wrenches = session.adapter.snapshot().constraint_wrenches.values()
        peak_n = max(peak_n, *(wrench.force_magnitude_n for wrench in wrenches))
    session.clear_surface_slide()
    for _ in range(20):
        events.extend(session.step(CONTROL_STEP_S))
    return events, peak_n


def _turn_about_node_0(session: RuntimeSession, other: ModuleInstanceId) -> Transform:
    """Return ``other``'s pose in node 0's frame."""
    return session.world.module(other).pose.relative_to(session.world.module(NODE).pose)


def _strut_between(upper_node: Vec3, lower_node: Vec3) -> Transform:
    """A strut on the line between two node centres, ``upper`` pointing at ``upper_node``."""
    axis = vec_normalize(vec_sub(upper_node, lower_node))
    middle = vec_scale(vec_add(upper_node, lower_node), 0.5)
    return Transform(translation=middle, rotation=minimal_rotation(UP, axis))


def test_a_triangle_of_three_struts_on_three_nodes_rotates_about_one_node(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """The main loop case: an equilateral triangle, every strut on its node-centre line.

    The two struts on each node are 60 degrees apart, which the 1.012 rad
    guard admits with the default 0.1 rad tilt tolerance. Sliding both
    attachments on node 0 together turns the triangle about node 0's z axis.
    The mock refuses this retarget, because moving one side would tear the
    loop; MuJoCo's solver resolves it and carries the other two nodes round.
    """
    loaded = _loop_pack(tmp_path, example_pack_dir, separation_rad=TRIANGLE_SEPARATION_RAD)
    edge = 2 * RADIUS_M + 2 * HALF_LENGTH_M
    centres: tuple[Vec3, ...] = (
        (0.0, 0.0, 0.0),
        (edge, 0.0, 0.0),
        (edge / 2, edge * math.sqrt(3.0) / 2, 0.0),
    )
    nodes = [ModuleInstanceId(f"node_{index}") for index in range(3)]
    placements = [
        ModulePlacement(node, "node", Transform(translation=centre))
        for node, centre in zip(nodes, centres, strict=True)
    ]
    # Strut i: upper on node i, lower on node i + 1.
    placements += [
        ModulePlacement(strut_id(i), "strut", _strut_between(centres[i], centres[(i + 1) % 3]))
        for i in range(3)
    ]
    scene = SceneSpec.of(placements).with_world(
        WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), timestep_s=STEP_S)
    )
    session = RuntimeSession.create(loaded, scene, "mujoco")
    try:
        committed = _dock(session)
        assert len(committed) == 6
        assert {event.realization for event in committed} == {SurfaceRealization.DRIVEN_FIXED}
        on_node_0 = sorted(
            e.connection_id for e in committed if str(e.connection_id).startswith("node_0/")
        )
        assert len(on_node_0) == 2
        separation = abs(_azimuth(session, on_node_0[0]) - _azimuth(session, on_node_0[1]))
        assert separation == pytest.approx(math.pi / 3, abs=1e-3)

        start = {connection: _azimuth(session, connection) for connection in on_node_0}
        before = {node: _turn_about_node_0(session, node) for node in nodes[1:]}
        events, peak_n = _orbit(session, on_node_0)

        assert not [e for e in events if isinstance(e, (ConnectorOverloaded, UndockCommitted))]
        assert len(session.world.connections) == 6
        turned = LOOP_RATE_RAD_S * LOOP_DURATION_S
        for connection in on_node_0:
            moved = _turned(start[connection], _azimuth(session, connection))
            assert moved == pytest.approx(turned, abs=LOOP_TOLERANCE_RAD)
        for node in nodes[1:]:
            old, new = before[node].translation, _turn_about_node_0(session, node).translation
            angle = _turned(math.atan2(old[1], old[0]), math.atan2(new[1], new[0]))
            assert angle == pytest.approx(turned, abs=LOOP_TOLERANCE_RAD), f"{node} lagged"
            assert vec_norm(new) == pytest.approx(edge, abs=1e-4), f"{node} drifted off its edge"
        assert peak_n < 1.0, "the loop fought its own retarget"
    finally:
        session.shutdown()


LOOP_OFFSET_M = 0.04
"""Each tilted strut's distance from the line joining the two node centres."""


def test_a_tilted_loop_of_two_struts_on_two_nodes_slides(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """A tilted case: two parallel struts bridge two nodes off their centre line.

    A straight strut seated on two spheres lies on their centre line, so two
    struts between the same two nodes are each tilted about 0.34 rad from the
    normal at both ends. The test widens the tilt tolerance to 0.5 rad and the
    minimum separation down to 0.4 rad to dock them; the triangle above is
    the main loop case. Both upper attachments orbit node 0 together, carrying
    node 1 and the struts round node 0's z axis as one rigid body.
    """
    loaded = _loop_pack(tmp_path, example_pack_dir, separation_rad=0.4, tilt_rad=0.5)
    height = math.sqrt(RADIUS_M**2 - LOOP_OFFSET_M**2)
    span = 2 * HALF_LENGTH_M + 2 * height
    other_node = ModuleInstanceId("node_1")
    scene = SceneSpec.of(
        (
            ModulePlacement(NODE, "node", Transform(translation=(0.0, 0.0, span))),
            ModulePlacement(other_node, "node", Transform.identity()),
            ModulePlacement(
                strut_id(0), "strut", Transform(translation=(LOOP_OFFSET_M, 0.0, span / 2))
            ),
            ModulePlacement(
                strut_id(1), "strut", Transform(translation=(-LOOP_OFFSET_M, 0.0, span / 2))
            ),
        )
    ).with_world(WorldSettings(gravity_m_s2=(0.0, 0.0, 0.0), timestep_s=STEP_S))
    session = RuntimeSession.create(loaded, scene, "mujoco")
    try:
        committed = _dock(session)
        assert len(committed) == 4
        assert {event.realization for event in committed} == {SurfaceRealization.DRIVEN_FIXED}
        uppers = [e.connection_id for e in committed if str(e.connection_id).endswith("/upper")]
        assert len(uppers) == 2

        start = {connection: _azimuth(session, connection) for connection in uppers}
        events, peak_n = _orbit(session, uppers)

        assert not [e for e in events if isinstance(e, (ConnectorOverloaded, UndockCommitted))]
        assert len(session.world.connections) == 4
        turned = LOOP_RATE_RAD_S * LOOP_DURATION_S
        for connection in uppers:
            moved = _turned(start[connection], _azimuth(session, connection))
            assert moved == pytest.approx(turned, abs=LOOP_TOLERANCE_RAD)
        relative = _turn_about_node_0(session, other_node)
        assert quat_angle(relative.rotation) == pytest.approx(turned, abs=LOOP_TOLERANCE_RAD)
        assert relative.apply_direction((1.0, 0.0, 0.0))[1] > 0.0, "node 1 turned the wrong way"
        assert peak_n < 1.0, "the loop fought its own retarget"
    finally:
        session.shutdown()


def test_a_hinge_or_unknown_handle_is_refused_with_a_reason(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    session, adapter = _session(_loaded(tmp_path, example_pack_dir))
    try:
        (committed,) = _dock(session)
        valid = _retarget(session, committed.connection_id, 0.1)
        unknown = ConnectionRetarget(
            handle=ConstraintHandle("weld:no_such"),
            connector_a_local=valid.connector_a_local,
            connector_b_local=valid.connector_b_local,
            relative_transform=valid.relative_transform,
        )
        assert adapter.refusal_reason(valid) is None
        assert "holds no weld" in (adapter.refusal_reason(unknown) or "")
        assert adapter.retarget_physical_connections((valid, unknown)) == (True, False)
    finally:
        session.shutdown()


def _solver_generalized_force(adapter: MuJoCoBackendAdapter, equality: int) -> np.ndarray:
    """Return ``J.T @ f`` over one weld's equality rows."""
    model, data = adapter._require_loaded()
    nefc, nv = data.nefc, model.nv
    jacobian = np.asarray(data.efc_J[: nefc * nv]).reshape(nefc, nv)
    rows = [
        row
        for row in range(nefc)
        if data.efc_type[row] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
        and int(data.efc_id[row]) == equality
    ]
    assert len(rows) == 6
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


def test_a_retargeted_welds_wrench_reproduces_the_solver_force_on_the_strut(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """As in test_mujoco_wrenches.py: ``J.T @ f`` equals the reported wrench's generalized force."""
    session, adapter = _session(_loaded(tmp_path, example_pack_dir), timestep_s=0.0005)
    try:
        model, data = adapter._require_loaded()
        model.opt.jacobian = mujoco.mjtJacobian.mjJAC_DENSE
        (committed,) = _dock(session)
        handle = session.world.connections[committed.connection_id].constraint_handle
        assert adapter.retarget_physical_connections(
            (_retarget(session, committed.connection_id, 0.4),)
        ) == (True,)
        adapter.set_module_twist(NODE, angular_rad_s=(0.3, 0.2, 0.4))
        adapter.apply_module_wrench(STRUT, force_n=(0.7, 3.0, -1.2), torque_nm=(0.04, -0.03, 0.05))
        adapter.apply_module_wrench(NODE, force_n=(-0.2, 0.5, 0.4), torque_nm=(-0.02, 0.01, 0.0))
        session.step(0.05, process_connectors=False)
        mujoco.mj_forward(model, data)
        wrench = adapter._constraint_forces(data)[handle]
        slot = adapter.weld_pool.slot_for(handle)
        assert slot is not None

        solver = _solver_generalized_force(adapter, slot.equality_id)
        reported = _wrench_generalized_force(adapter, wrench)
        _, _, dof = adapter._free_joint(STRUT)
        dofs = slice(dof, dof + 6)

        assert wrench.force_magnitude_n > 0.1
        assert wrench.torque_magnitude_nm is not None and wrench.torque_magnitude_nm > 1e-3
        np.testing.assert_allclose(reported[dofs], solver[dofs], rtol=1e-9, atol=1e-10)
    finally:
        session.shutdown()


# ----------------------------------------------------------------------
# wheel-driven sliding (11) and the residual weld wrench (7.4)
# ----------------------------------------------------------------------

LEFT_WHEEL = JointInstanceId("strut_0/wheel_left")
RIGHT_WHEEL = JointInstanceId("strut_0/wheel_right")
WHEEL_STEP_S = 0.002
WHEEL_EFFORT_NM = 1e-6
"""Spins the 7.5e-7 kg m^2 wheels up by about 1.3 rad/s^2: rim speeds of a few mm/s."""
ODOMETRY_POSITION_M = 1e-5
ODOMETRY_SPIN_RAD = 1e-6
SETTLE_STEPS = 200
"""0.4 s, twenty of MuJoCo's default 0.02 s weld time constants."""


def _wheel_session(
    tmp_path: Path, example_pack_dir: Path, **options: Any
) -> tuple[RuntimeSession, ConnectionId]:
    session, _ = _session(_loaded(tmp_path, example_pack_dir, **options))
    (committed,) = _dock(session)
    assert committed.realization is SurfaceRealization.DRIVEN_FIXED
    command = session.drive_surface_slide_from_wheels(committed.connection_id)
    assert vec_norm((*command.tangential_velocity_m_s, 0.0)) < 1e-9
    assert abs(command.spin_rate_rad_s) < 1e-9
    return session, committed.connection_id


def _drive(session: RuntimeSession, left: float, right: float, steps: int) -> tuple[float, float]:
    """Hold wheel efforts for ``steps``; return the odometry they produced.

    The odometry is integrated here from the measured rates, independently of
    the slide driver, with T-RO 2023 Eq. 7: the strut turns about the centre
    at ``r (wl + wr) / sqrt(4 R^2 - track^2)``, so the attachment point travels
    ``R`` times that per unit time, and spins at ``r (wr - wl) / track``. Each
    step's rates are the ones that step's slide update reads.
    """
    session.set_joint_commands(
        (
            JointCommand(LEFT_WHEEL, ControlMode.EFFORT, left),
            JointCommand(RIGHT_WHEEL, ControlMode.EFFORT, right),
        )
    )
    arc = spin = 0.0
    for _ in range(steps):
        session.step(WHEEL_STEP_S)
        assert session.surface_slide_report.refusals == ()
        left_rate = session.world.joint_state(LEFT_WHEEL).velocity
        right_rate = session.world.joint_state(RIGHT_WHEEL).velocity
        turn = WHEEL_RADIUS_M * (left_rate + right_rate) / math.sqrt(4 * RADIUS_M**2 - TRACK_M**2)
        arc += RADIUS_M * turn * WHEEL_STEP_S
        spin += WHEEL_RADIUS_M * (right_rate - left_rate) / TRACK_M * WHEEL_STEP_S
    return arc, spin


def _settle(session: RuntimeSession) -> None:
    session.clear_joint_commands((LEFT_WHEEL, RIGHT_WHEEL))
    for _ in range(SETTLE_STEPS):
        session.step(WHEEL_STEP_S)


@pytest.mark.parametrize("motion", ("forward", "turn"))
def test_a_wheel_driven_slide_follows_wheel_odometry(
    tmp_path: Path, example_pack_dir: Path, motion: str
) -> None:
    """Measured wheel rates drive the slide; once settled it matches odometry.

    The wheels are spun up for 0.5 s and back down for 0.5 s, so they end at
    rest: equal efforts roll the strut forward along the attachment's +x, and
    opposite efforts turn it in place about the normal. The settled attachment
    is within 10 um and 1 urad of the odometry; while moving it lags by the
    weld's tracking delay (about 2 to 2.5 time constants of travel).
    """
    session, connection = _wheel_session(tmp_path, example_pack_dir)
    try:
        start = session.world.surface_attachment(connection)
        assert start is not None
        left, right = (1.0, 1.0) if motion == "forward" else (-1.0, 1.0)
        half = 250
        arc_up, spin_up = _drive(session, left * WHEEL_EFFORT_NM, right * WHEEL_EFFORT_NM, half)
        arc_down, spin_down = _drive(
            session, -left * WHEEL_EFFORT_NM, -right * WHEEL_EFFORT_NM, half
        )
        arc, spin = arc_up + arc_down, spin_up + spin_down
        _settle(session)

        end = session.world.surface_attachment(connection)
        assert end is not None
        travelled = angle_between(start.normal_local, end.normal_local) * RADIUS_M
        if motion == "forward":
            assert arc > 2e-3, "the wheels should roll the strut a few millimetres"
            assert travelled == pytest.approx(arc, abs=ODOMETRY_POSITION_M)
            heading = start.frame_local.apply_direction((1.0, 0.0, 0.0))
            moved = vec_sub(end.frame_local.translation, start.frame_local.translation)
            assert vec_dot(moved, heading) > 0.99 * vec_norm(moved), "it did not roll along +x"
            assert end.spin_rad - start.spin_rad == pytest.approx(0.0, abs=ODOMETRY_SPIN_RAD)
        else:
            assert spin > 0.05, "the right wheel ran forward, so the strut turns left"
            assert travelled == pytest.approx(0.0, abs=ODOMETRY_POSITION_M)
            assert end.spin_rad - start.spin_rad == pytest.approx(spin, abs=ODOMETRY_SPIN_RAD)
    finally:
        session.shutdown()


RESIDUAL_FORCE_BOUND_N = 2e-3
RESIDUAL_MOMENT_BOUND_NM = 1e-4
"""Regression bounds on the weld wrench during a steady slide with the wheels excluded.

Measured when written: about 0.34 mN and 1.1e-5 N m at about 13 mm/s, gravity
off, with the wheels pressed 0.2 mm into the shell. The bounds are some 6 and
9 times that, and 1/24000 and 1/13000 of the magnet's smallest force (49 N)
and moment (1.3 N m) limits.
"""


WHEEL_PRELOAD_M = 2e-4
"""How far the residual test's wheels press into the shell, so unexcluded rims drag."""


def _steady_slide_residual(
    session: RuntimeSession, connection: ConnectionId
) -> tuple[float, float]:
    """Spin the wheels up, coast at constant rate, and return the peak weld force and moment."""
    _drive(session, 2 * WHEEL_EFFORT_NM, 2 * WHEEL_EFFORT_NM, 250)
    handle = session.world.connections[connection].constraint_handle
    peak_force = peak_moment = 0.0
    session.clear_joint_commands((LEFT_WHEEL, RIGHT_WHEEL))
    for index in range(500):
        session.step(WHEEL_STEP_S)
        if index < 100:  # let the weld take up the new speed first
            continue
        wrench = session.adapter.snapshot().constraint_wrenches[handle]
        assert wrench.torque_magnitude_nm is not None
        peak_force = max(peak_force, wrench.force_magnitude_n)
        peak_moment = max(peak_moment, wrench.torque_magnitude_nm)
    return peak_force, peak_moment


def test_the_residual_weld_wrench_of_a_steady_slide_stays_far_below_the_limits(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """With the A4 exclusions, the weld carries almost nothing while the strut slides.

    Gravity is off, so the residual is the slide's own: the centripetal force
    of the orbit and the reaction of the coasting wheels. Without the wheel
    exclusions (only the strut body listed) the rims, pressed 0.2 mm into the
    shell, drag on it and the weld takes that friction instead, which is what
    A4 removes.
    """
    session, connection = _wheel_session(
        tmp_path, example_pack_dir, wheel_preload_m=WHEEL_PRELOAD_M
    )
    try:
        force, moment = _steady_slide_residual(session, connection)
        rate = session.world.joint_state(LEFT_WHEEL).velocity
        assert rate > 1.2, "the wheels should still be coasting at about 1.3 rad/s"
        assert force < RESIDUAL_FORCE_BOUND_N
        assert moment < RESIDUAL_MOMENT_BOUND_NM
        assert force < 49.0 / 1e4 and moment < 1.3 / 1e4
    finally:
        session.shutdown()

    session, connection = _wheel_session(
        tmp_path / "unexcluded",
        example_pack_dir,
        wheel_preload_m=WHEEL_PRELOAD_M,
        contact_links=("base_link",),
    )
    try:
        dragged, _ = _steady_slide_residual(session, connection)
        assert dragged > 100 * force, "without the wheel exclusions the rims should drag"
    finally:
        session.shutdown()


# ----------------------------------------------------------------------
# per-axis overload (8.1, A5)
# ----------------------------------------------------------------------

BREAK_LIMITS = {
    "max_normal_force_n": 4.0,
    "max_shear_force_n": 4.0,
    "max_bending_moment_nm": 0.08,
    "max_torsion_moment_nm": 0.08,
}
QUANTITY_OF_LIMIT = {
    "max_normal_force_n": "normal_force",
    "max_shear_force_n": "shear_force",
    "max_bending_moment_nm": "bending_moment",
    "max_torsion_moment_nm": "torsion_moment",
}


def _limited(tmp_path: Path, example_pack_dir: Path) -> LoadedRobotPack:
    return _loaded(
        tmp_path,
        example_pack_dir,
        realizations=("driven_fixed",),
        magnet={"docking_policy": {"redock_cooldown_s": 0.2, "break_limits": BREAK_LIMITS}},
    )


def _load_about_connector(
    session: RuntimeSession,
    adapter: MuJoCoBackendAdapter,
    force_n: Vec3,
    moment_nm: Vec3,
) -> None:
    """Load the strut with a wrench about its connector and balance it on the node.

    ``force_n`` and ``moment_nm`` are the external wrench on the strut, about
    the upper connector's origin. The node gets the opposite wrench about the
    same point, so the pair stays in equilibrium and the weld carries exactly
    the strut's load: the connection applies ``-force_n`` and ``-moment_nm``
    to the strut.
    """
    connector = session.world.connector(UPPER).world_pose.translation
    strut = session.world.module(STRUT).pose.translation
    node = session.world.module(NODE).pose.translation
    # xfrc_applied acts at each body's centre of mass, which is its origin here.
    strut_torque = vec_sub(moment_nm, vec_cross(vec_sub(strut, connector), force_n))
    reverse = (-force_n[0], -force_n[1], -force_n[2])
    reverse_moment = (-moment_nm[0], -moment_nm[1], -moment_nm[2])
    node_torque = vec_sub(reverse_moment, vec_cross(vec_sub(node, connector), reverse))
    adapter.apply_module_wrench(STRUT, force_n=force_n, torque_nm=strut_torque)
    adapter.apply_module_wrench(NODE, force_n=reverse, torque_nm=node_torque)


RAMP_STEPS = 400
"""Steps over which a test load rises from zero, keeping the weld quasi-static.

A load applied in one step is first met by about 0.9 of itself (MuJoCo's
constraint impedance), and translational and rotational rows respond
differently, so a sudden shear force reads briefly as a bending moment. A ramp
keeps every axis within a fraction of a percent of the static wrench.
"""


def _ramp(
    session: RuntimeSession,
    adapter: MuJoCoBackendAdapter,
    force_n: Vec3,
    moment_nm: Vec3,
    *,
    hold_steps: int = 0,
) -> list[Event]:
    """Raise the balanced load linearly to its full value, then hold it.

    Stops at the first overload, so the reported value is the load at which
    the connection let go.
    """
    events: list[Event] = []
    for index in range(1, RAMP_STEPS + hold_steps + 1):
        fraction = min(1.0, index / RAMP_STEPS)
        _load_about_connector(
            session,
            adapter,
            (force_n[0] * fraction, force_n[1] * fraction, force_n[2] * fraction),
            (moment_nm[0] * fraction, moment_nm[1] * fraction, moment_nm[2] * fraction),
        )
        step = session.step(STEP_S)
        events.extend(step)
        if any(isinstance(event, ConnectorOverloaded) for event in step):
            break
    return events


# The strut sits below the node, so its upper docking axis is world +z and
# points toward the node. An external -z force on the strut pulls it away:
# the connection then applies +z to the strut, which is tension.
@pytest.mark.parametrize(
    ("force", "moment", "limit", "expected"),
    [
        ((0.0, 0.0, -8.0), (0.0, 0.0, 0.0), "max_normal_force_n", 8.0),
        ((6.0, -4.5, 0.0), (0.0, 0.0, 0.0), "max_shear_force_n", 7.5),
        ((0.0, 0.0, 0.0), (0.12, 0.09, 0.0), "max_bending_moment_nm", 0.15),
        ((0.0, 0.0, 0.0), (0.0, 0.0, -0.15), "max_torsion_moment_nm", 0.15),
    ],
)
def test_a_load_along_one_axis_breaks_only_on_that_axis(
    tmp_path: Path,
    example_pack_dir: Path,
    force: Vec3,
    moment: Vec3,
    limit: str,
    expected: float,
) -> None:
    session, adapter = _session(_limited(tmp_path, example_pack_dir))
    try:
        (committed,) = _dock(session)
        events = _ramp(session, adapter, force, moment)

        overloads = [event for event in events if isinstance(event, ConnectorOverloaded)]
        assert len(overloads) == 1, overloads
        (overload,) = overloads
        assert overload.connection_id == committed.connection_id
        assert overload.quantity == QUANTITY_OF_LIMIT[limit]
        assert overload.limit_n == BREAK_LIMITS[limit]
        # The load crosses the limit partway up the ramp to twice the limit.
        assert BREAK_LIMITS[limit] < overload.measured_force_n < 1.02 * BREAK_LIMITS[limit]
        assert expected == pytest.approx(2.0 * BREAK_LIMITS[limit], rel=0.1)
        assert not session.world.connections
    finally:
        session.shutdown()


def test_compression_beyond_the_normal_limit_never_breaks_but_tension_does(
    tmp_path: Path, example_pack_dir: Path
) -> None:
    """Only tension counts as normal load (review finding G3)."""
    session, adapter = _session(_limited(tmp_path, example_pack_dir))
    try:
        (committed,) = _dock(session)
        handle = session.world.connections[committed.connection_id].constraint_handle
        # +z on the strut presses it into the node: three times the normal limit.
        events = _ramp(session, adapter, (0.0, 0.0, 12.0), (0.0, 0.0, 0.0), hold_steps=200)

        assert not [event for event in events if isinstance(event, ConnectorOverloaded)]
        assert committed.connection_id in session.world.connections
        wrench = adapter.snapshot().constraint_wrenches[handle]
        assert wrench.force_n[2] == pytest.approx(-12.0, rel=0.01), "the weld carries compression"

        events = _ramp(session, adapter, (0.0, 0.0, -12.0), (0.0, 0.0, 0.0))

        (overload,) = (event for event in events if isinstance(event, ConnectorOverloaded))
        assert overload.quantity == "normal_force"
        limit = BREAK_LIMITS["max_normal_force_n"]
        assert limit < overload.measured_force_n < 1.02 * limit
    finally:
        session.shutdown()
