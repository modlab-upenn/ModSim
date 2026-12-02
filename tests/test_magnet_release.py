"""The interim magnet-height release rule (``docking_policy.magnet_release_height_m``).

Until the magnet force curve F(h) is modelled (Phase 5,
docs/reference/continuous-docking.md 8.2), a point connector whose type declares a
release height lets go once its magnets are lifted above it, and cannot dock
while they are. FreeSN declares 3 mm (ICRA 2022: a connector can be pulled off
once its magnet height exceeds 3 mm). The mock has no articulated kinematics,
so a test double reports the strut's lift joint the way a physics backend
would.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.events import ConnectorOverloaded, DockCommitted, UndockCommitted
from modsim_robotics.core.ids import ConnectionId, ConnectorInstanceId, connection_id
from modsim_robotics.core.snapshot import BackendStateSnapshot, JointState
from modsim_robotics.robot_packs import (
    LoadedRobotPack,
    RobotPackLoader,
    RobotPackValidator,
    RobotPackWriter,
    ValidationProfile,
)
from modsim_robotics.robot_packs.schema import RobotPack
from modsim_robotics.runtime.inspection import format_event_detail
from modsim_robotics.runtime.session import RuntimeSession
from surface_fixtures import strut_id, strut_pose, surface_pack, surface_scene

RELEASE_HEIGHT_M = 0.003
SHELL = ConnectorInstanceId("node_0/shell")
UPPER = ConnectorInstanceId("strut_0/upper")
LINK: ConnectionId = connection_id(UPPER, SHELL)
DOWN = (0.0, 0.0, -1.0)


def _policy(**extra: Any) -> dict[str, Any]:
    return {
        "auto_latch": True,
        "alignment": "measured",
        "redock_cooldown_s": 0.2,
        **extra,
    }


def _pack(example_pack: RobotPack, *, release: float | None = RELEASE_HEIGHT_M) -> RobotPack:
    policy = _policy() if release is None else _policy(magnet_release_height_m=release)
    shell_policy = {"docking_policy": _policy()}
    return surface_pack(example_pack, magnet={"docking_policy": policy}, shell=shell_policy)


class _LiftReportingMock(MockBackendAdapter):
    """The mock, reporting strut 0's ``lift_upper`` position as ``lift_m``.

    Positive lift protrudes the magnets, so the magnet height is ``-lift_m``.
    """

    __slots__ = ("lift_m",)

    def __init__(self, lift_m: float = 0.0) -> None:
        super().__init__()
        self.lift_m = lift_m

    def snapshot(self) -> BackendStateSnapshot:
        snapshot = super().snapshot()
        joints = {strut_id(0): {"lift_upper": JointState(position=self.lift_m)}}
        return replace(snapshot, joint_states=joints)


def _session(pack: RobotPack, lift_m: float = 0.0) -> tuple[RuntimeSession, _LiftReportingMock]:
    adapter = _LiftReportingMock(lift_m)
    session = RuntimeSession.create(pack, surface_scene(strut_pose(DOWN)), adapter)
    return session, adapter


def test_a_connection_holds_up_to_the_release_height_and_releases_above_it(
    example_pack: RobotPack,
) -> None:
    session, adapter = _session(_pack(example_pack))
    events = session.step(0.01)
    assert [e.connection_id for e in events if isinstance(e, DockCommitted)] == [LINK]

    adapter.lift_m = -RELEASE_HEIGHT_M  # h = 3 mm exactly: still held
    assert not [e for e in session.step(0.01) if isinstance(e, UndockCommitted)]
    assert LINK in session.world.connections

    adapter.lift_m = -RELEASE_HEIGHT_M - 1e-4
    events = session.step(0.01)
    overloads = [e for e in events if isinstance(e, ConnectorOverloaded)]
    assert len(overloads) == 1
    (overload,) = overloads
    assert overload.connection_id == LINK
    assert overload.quantity == "magnet_height"
    assert overload.measured_force_n == pytest.approx(RELEASE_HEIGHT_M + 1e-4)
    assert overload.limit_n == RELEASE_HEIGHT_M
    assert overload.released
    assert [e.connection_id for e in events if isinstance(e, UndockCommitted)] == [LINK]
    assert LINK not in session.world.connections
    assert format_event_detail(overload) == f"{LINK}: magnet_height 0.0031 m exceeded 0.003 m"


def test_a_lifted_strut_cannot_dock_until_its_magnets_are_lowered(
    example_pack: RobotPack,
) -> None:
    session, adapter = _session(_pack(example_pack), lift_m=-0.005)
    (proposal,) = (p for p in session.proposals() if p.connector_a == UPPER)
    assert proposal.acceptance.satisfied
    assert proposal.guard.code == "magnet_lifted"
    for _ in range(50):
        assert not [e for e in session.step(0.01) if isinstance(e, DockCommitted)]

    adapter.lift_m = 0.0
    events = session.step(0.01)
    assert [e.connection_id for e in events if isinstance(e, DockCommitted)] == [LINK]


def test_a_released_strut_stays_free_while_its_magnets_stay_lifted(
    example_pack: RobotPack,
) -> None:
    """Auto-latch would re-dock a seated strut after the cooldown without the guard."""
    session, adapter = _session(_pack(example_pack))
    session.step(0.01)
    adapter.lift_m = -0.01
    session.step(0.01)
    assert LINK not in session.world.connections
    for _ in range(100):  # 1 s, five redock cooldowns
        assert not [e for e in session.step(0.01) if isinstance(e, DockCommitted)]


def test_without_a_release_height_lifting_releases_nothing(example_pack: RobotPack) -> None:
    session, adapter = _session(_pack(example_pack, release=None))
    session.step(0.01)
    adapter.lift_m = -0.01
    for _ in range(10):
        assert not [e for e in session.step(0.01) if isinstance(e, UndockCommitted)]
    assert LINK in session.world.connections


def _codes(base: LoadedRobotPack, pack: RobotPack, profile: ValidationProfile) -> dict[str, str]:
    loaded = LoadedRobotPack(base.root, base.manifest_path, pack)
    report = RobotPackValidator().validate(loaded, profile=profile)
    return {issue.code: issue.severity.value for issue in report.issues}


def test_the_rule_needs_a_magnet_height_joint_on_every_connector_of_the_type(
    example_pack_dir: Path,
) -> None:
    """The fixture's ``lower`` connector declares no lift joint, so the rule cannot apply."""
    base = RobotPackLoader().load(example_pack_dir)
    pack = _pack(base.pack)
    code = "connector.magnet_release_without_height_joint"
    assert _codes(base, pack, ValidationProfile.AUTHORING)[code] == "warning"
    assert _codes(base, pack, ValidationProfile.SIMULATION)[code] == "error"
    unset = _pack(base.pack, release=None)
    assert code not in _codes(base, unset, ValidationProfile.SIMULATION)


def test_the_rule_is_refused_on_a_surface_connector_type(example_pack_dir: Path) -> None:
    base = RobotPackLoader().load(example_pack_dir)
    pack = surface_pack(base.pack, shell={"docking_policy": _policy(magnet_release_height_m=0.003)})
    for profile in ValidationProfile:
        assert _codes(base, pack, profile)["connector.magnet_release_on_surface"] == "error"


def test_the_release_height_round_trips_and_is_left_out_at_its_default(
    example_pack_dir: Path, tmp_path: Path
) -> None:
    base = RobotPackLoader().load(example_pack_dir)
    for release, name in ((RELEASE_HEIGHT_M, "declared"), (None, "default")):
        pack = _pack(base.pack, release=release)
        written = RobotPackWriter().write(
            LoadedRobotPack(base.root, base.manifest_path, pack), tmp_path / name
        )
        text = (written.root / written.pack.manifest.specs.connectors).read_text()
        assert ("magnet_release_height_m" in text) is (release is not None)
        reloaded = RobotPackLoader().load(written.root).pack
        policy = reloaded.hardware_catalog.connector_types["magnet"].effective_docking_policy
        assert policy.magnet_release_height_m == release
