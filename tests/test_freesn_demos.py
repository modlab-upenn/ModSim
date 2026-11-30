"""The FreeSN demos on MuJoCo, checked against the documented FreeSN figures.

``examples/scenarios/freesn_demos.py`` runs the scenes (docs/freesn.md). The
figures they are held to:

* wheels: 20 RPM no-load rated speed (both papers' Table I), radius 10 mm,
  track 48 mm, the contact chord, and the kinematics of T-RO Eq. 7;
* lift: 0.87 mm/s rated speed (T-RO Table I), released above 3 mm (ICRA);
* shell: 60 mm radius, minimum separation 1.012 rad (14.1);
* the triangle: edge 2D, D = 93.491 mm from strut centre to node centre;
* acceptance: 3 mm seat gap, 0.1 rad tilt, 50 mm/s relative velocity;
* the break limits (14.1), which nothing in any scene comes near.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any

import pytest

pytest.importorskip("mujoco", reason="the MuJoCo backend extra is not installed")

from modsim.core.events import ConnectorOverloaded, UndockCommitted
from modsim.core.transforms import angle_between
from modsim.robot_packs.schema import AlignmentMode, SurfaceRealization

pytestmark = pytest.mark.mujoco

ROOT = Path(__file__).resolve().parents[1]

WHEEL_RATED_RAD_S = 2 * math.pi * 20 / 60
WHEEL_RADIUS_M = 0.01
TRACK_M = 0.048
SHELL_RADIUS_M = 0.06
CONTACT_DIAMETER_M = math.sqrt(4 * SHELL_RADIUS_M**2 - TRACK_M**2)
"""T-RO Eq. 7's sqrt(4 r_n^2 - l_w^2): twice the contact points' distance from the turn axis."""
LIFT_RATED_M_S = 0.00087
RELEASE_HEIGHT_M = 0.003
MIN_SEPARATION_RAD = 1.012
STRUT_CENTRE_TO_NODE_M = 0.0934908597
SMALLEST_FORCE_LIMIT_N = 49.0
SMALLEST_MOMENT_LIMIT_NM = 1.3
SEAT_TOLERANCE_M = 0.003
TILT_TOLERANCE_RAD = 0.1
ACCEPTANCE_SPEED_M_S = 0.05

ODOMETRY_POSITION_M = 1e-6
ODOMETRY_SPIN_RAD = 1e-5
"""The settled attachment against the wheel odometry (the Phase 3 bound was 10 um, 1 urad)."""


def _load_demos() -> ModuleType:
    name = "freesn_demos"
    spec = importlib.util.spec_from_file_location(name, ROOT / "examples/scenarios/freesn_demos.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # dataclasses resolve their module while executing
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def demos() -> ModuleType:
    return _load_demos()


@pytest.fixture(scope="module")
def node_demo(demos: ModuleType) -> Any:
    return demos.run_node_demo()


@pytest.fixture(scope="module")
def triangle_demo(demos: ModuleType) -> Any:
    return demos.run_triangle_demo()


@pytest.fixture(scope="module")
def close_demo(demos: ModuleType) -> Any:
    return demos.run_close_demo()


@pytest.fixture(scope="module")
def approach_demo(demos: ModuleType) -> Any:
    return demos.run_approach_demo()


@pytest.fixture(scope="module")
def cube_demo(demos: ModuleType) -> Any:
    return demos.run_cube_demo()


# ----------------------------------------------------------------------
# one node, two struts
# ----------------------------------------------------------------------


def test_both_struts_dock_as_driven_fixed_snapped_to_nominal(node_demo: Any) -> None:
    assert len(node_demo.docked) == 2
    for event in node_demo.docked:
        assert event.realization is SurfaceRealization.DRIVEN_FIXED
        assert event.alignment is AlignmentMode.NOMINAL, "each strut was alone, so it snapped"
        assert not str(event.connector_a).endswith("/shell"), "side A is the point side"
    assert {str(e.connector_a) for e in node_demo.docked} == {"strut_0/upper", "strut_1/lower"}


def test_the_driving_strut_slides_as_far_as_its_wheels_roll(node_demo: Any) -> None:
    """At the rated 20 RPM for 1 s the attachment travels about 22.9 mm (T-RO Eq. 7).

    The strut turns about the node at 2 r w / sqrt(4 R^2 - l_w^2), so the
    attachment point on the shell moves R / rho = 1.091 times the 20.9 mm the
    rims roll.
    """
    assert node_demo.driver_peak_wheel_rate_rad_s == pytest.approx(WHEEL_RATED_RAD_S, rel=1e-3)
    turn_rate = 2 * WHEEL_RADIUS_M * WHEEL_RATED_RAD_S / CONTACT_DIAMETER_M
    rated_arc = SHELL_RADIUS_M * turn_rate * 1.0
    assert node_demo.driver_odometry_m == pytest.approx(rated_arc, rel=1e-3)
    assert node_demo.driver_travel_m == pytest.approx(
        node_demo.driver_odometry_m, abs=ODOMETRY_POSITION_M
    )
    assert node_demo.driver_spin_change_rad == pytest.approx(0.0, abs=ODOMETRY_SPIN_RAD)


def test_the_spinning_strut_turns_in_place_at_the_differential_rate(node_demo: Any) -> None:
    """Opposite rated wheel rates turn the strut at 2 r w / track, about 0.873 rad/s."""
    rated_spin = 2 * WHEEL_RADIUS_M * WHEEL_RATED_RAD_S / TRACK_M * 1.0
    assert node_demo.spinner_odometry_rad == pytest.approx(rated_spin, rel=1e-3)
    assert node_demo.spinner_spin_change_rad == pytest.approx(
        node_demo.spinner_odometry_rad, abs=ODOMETRY_SPIN_RAD
    )
    assert node_demo.spinner_travel_m < 1e-5, "it turned in place"


def test_the_slides_stay_apart_and_far_below_the_break_limits(node_demo: Any) -> None:
    assert node_demo.min_separation_rad > MIN_SEPARATION_RAD
    assert node_demo.drive_peak_force_n < SMALLEST_FORCE_LIMIT_N / 100
    assert node_demo.drive_peak_moment_nm < SMALLEST_MOMENT_LIMIT_NM / 100
    assert node_demo.other_overloads == 0


def test_lifting_the_magnets_releases_each_strut_once_it_passes_3_mm(node_demo: Any) -> None:
    """At the rated 0.87 mm/s the magnets pass 3 mm after 3 mm / 0.87 mm/s = 3.45 s."""
    released = {e.connection_id for e in node_demo.releases}
    assert released == {node_demo.driver_connection, node_demo.spinner_connection}
    one_step_of_lift = LIFT_RATED_M_S * 0.001
    for event in node_demo.releases:
        assert event.quantity == "magnet_height"
        assert event.limit_n == RELEASE_HEIGHT_M
        assert RELEASE_HEIGHT_M < event.measured_force_n < RELEASE_HEIGHT_M + 2 * one_step_of_lift
        assert event.released
    for released_at in node_demo.release_times_s:
        elapsed = released_at - node_demo.lift_started_s
        assert elapsed == pytest.approx(RELEASE_HEIGHT_M / LIFT_RATED_M_S, abs=0.01)
    undocked = [
        e.connection_id
        for e in node_demo.events
        if isinstance(e, UndockCommitted) and e.connection_id in released
    ]
    assert sorted(undocked) == sorted(released)


def test_a_released_strut_does_not_dock_again_while_its_magnets_stay_lifted(
    node_demo: Any,
) -> None:
    """The scene holds 0.5 s after the lift ends, two and a half redock cooldowns."""
    assert node_demo.redocks == 0
    assert node_demo.connections_at_end == 0


# ----------------------------------------------------------------------
# the triangle
# ----------------------------------------------------------------------


def test_the_triangle_docks_all_six_connections_60_degrees_apart(triangle_demo: Any) -> None:
    assert len(triangle_demo.docked) == 6
    assert {e.realization for e in triangle_demo.docked} == {SurfaceRealization.DRIVEN_FIXED}
    withheld = [e for e in triangle_demo.docked if e.nominal_alignment_withheld]
    assert len(withheld) == 3, "the docks that closed onto a larger assembly kept their pose"
    for separation in triangle_demo.separation_rad.values():
        assert separation == pytest.approx(math.pi / 3, abs=1e-6)
        assert separation > MIN_SEPARATION_RAD


def test_the_triangle_turns_about_node_0_on_its_struts_wheels(triangle_demo: Any) -> None:
    """Both struts on node 0 drive at the rated speed for 1.5 s, a turn of about 0.571 rad.

    T-RO Eq. 7: the turn rate is 2 r w / sqrt(4 R^2 - l_w^2).
    """
    rated_turn = 2 * WHEEL_RADIUS_M * WHEEL_RATED_RAD_S / CONTACT_DIAMETER_M * 1.5
    for odometry in triangle_demo.odometry_rad.values():
        assert odometry == pytest.approx(rated_turn, rel=1e-3)
    expected = sum(triangle_demo.odometry_rad.values()) / len(triangle_demo.odometry_rad)
    for node, turned in triangle_demo.turned_rad.items():
        assert turned == pytest.approx(expected, abs=1e-5), f"{node} lagged the wheels"
        assert triangle_demo.edge_m[node] == pytest.approx(2 * STRUT_CENTRE_TO_NODE_M, abs=1e-5), (
            f"{node} drifted off its edge"
        )


def test_the_triangle_holds_together_with_almost_no_load(triangle_demo: Any) -> None:
    assert triangle_demo.releases == 0
    assert triangle_demo.connections_at_end == 6
    assert triangle_demo.peak_force_n < SMALLEST_FORCE_LIMIT_N / 1000
    assert not [e for e in triangle_demo.events if isinstance(e, ConnectorOverloaded)]


def test_the_command_line_prints_each_demos_summary(
    demos: ModuleType,
    node_demo: Any,
    triangle_demo: Any,
    close_demo: Any,
    approach_demo: Any,
    cube_demo: Any,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """``main`` runs the chosen scene and prints it; the runs are the fixtures' results."""
    monkeypatch.setattr(demos, "run_node_demo", lambda **_: node_demo)
    monkeypatch.setattr(demos, "run_triangle_demo", lambda **_: triangle_demo)
    monkeypatch.setattr(demos, "run_close_demo", lambda **_: close_demo)

    def approach(**options: Any) -> Any:
        runs = (approach_demo.latch, approach_demo.impact, approach_demo.fly_by)
        for title, run in zip(demos.APPROACH_TITLES, runs, strict=True):
            options["on_run"](title, run)
        return approach_demo

    monkeypatch.setattr(demos, "run_approach_demo", approach)

    def cube(**options: Any) -> Any:
        for run in (cube_demo.shear, cube_demo.twist):
            options["on_run"](run)
        return cube_demo

    monkeypatch.setattr(demos, "run_cube_demo", cube)
    demos.main(["node"])
    demos.main(["triangle"])
    demos.main(["close", "--pace", "2"])
    demos.main(["approach"])
    demos.main(["cube"])
    demos.main(["node", "--view"])  # the viewer itself is replaced; only the hint prints
    output = capsys.readouterr().out
    assert "released node_0/shell<->strut_0/upper" in output
    assert "node_1 turned" in output
    on_b = "docked node_b/shell<->strut_0/lower (driven_fixed, measured, nominal withheld)"
    assert on_b in output
    assert "released node_b/shell<->strut_0/lower" in output
    assert "at normal (" in output and "never latched" in output
    assert "close it to continue" in output
    assert "cube shear to 15 deg and back:" in output
    assert "cube twist to 10 deg and back:" in output


# ----------------------------------------------------------------------
# close: a strut on node A swings its free end onto node B
# ----------------------------------------------------------------------


def test_the_free_end_latches_on_b_within_the_seat_and_tilt_tolerances(close_demo: Any) -> None:
    latched = close_demo.docked_on_b
    assert latched is not None, "the free end never latched on node B"
    assert {str(latched.connector_a), str(latched.connector_b)} == {
        "strut_0/lower",
        "node_b/shell",
    }
    assert latched.realization is SurfaceRealization.DRIVEN_FIXED
    assert close_demo.seat_tolerance_m == SEAT_TOLERANCE_M
    assert close_demo.tilt_tolerance_rad == TILT_TOLERANCE_RAD
    assert 0.0 <= close_demo.latch_seat_gap_m < SEAT_TOLERANCE_M
    assert close_demo.latch_tilt_rad < TILT_TOLERANCE_RAD
    assert latched.attachment is not None
    assert latched.attachment.seat_gap_m == pytest.approx(close_demo.latch_seat_gap_m, abs=1e-12)


def test_the_latch_on_b_keeps_its_measured_pose_because_the_strut_is_on_a(
    close_demo: Any,
) -> None:
    """A surface snap moves the strut, which is already docked on A, so it is withheld."""
    assert close_demo.docked_on_a.alignment is AlignmentMode.NOMINAL, "alone on A, it snapped"
    latched = close_demo.docked_on_b
    assert latched.alignment is AlignmentMode.MEASURED
    assert latched.nominal_alignment_withheld


def test_the_free_end_swings_well_under_the_acceptance_speed_and_slows_for_the_latch(
    close_demo: Any,
) -> None:
    assert close_demo.peak_free_end_speed_m_s < ACCEPTANCE_SPEED_M_S / 2
    assert close_demo.latch_speed_m_s < ACCEPTANCE_SPEED_M_S / 5
    assert close_demo.b_moved_before_latch_m < 1e-6, "nothing touched node B on the way in"


def test_the_swing_overloads_nothing_and_lifting_releases_only_the_b_end(close_demo: Any) -> None:
    assert close_demo.other_overloads == 0
    assert [str(e.connection_id) for e in close_demo.releases] == [
        str(close_demo.docked_on_b.connection_id)
    ]
    event = close_demo.releases[0]
    assert event.limit_n == RELEASE_HEIGHT_M
    assert event.time_s - close_demo.lift_started_s == pytest.approx(
        RELEASE_HEIGHT_M / LIFT_RATED_M_S, abs=0.01
    )
    assert close_demo.redocks_on_b == 0
    assert close_demo.connections_at_end == (close_demo.docked_on_a.connection_id,)


# ----------------------------------------------------------------------
# approach: a free strut coasts onto, into or past a free node
# ----------------------------------------------------------------------


def test_a_slow_strut_latches_where_it_arrives_snapped_to_nominal(approach_demo: Any) -> None:
    run = approach_demo.latch
    assert run.docked is not None
    assert run.first_contact_s is None, "it latched before touching the shell"
    assert run.region_steps >= 1 and run.refused_on_velocity == 0
    assert run.latch_speed_m_s == pytest.approx(0.01, rel=0.01)
    assert run.docked.attachment is not None
    assert angle_between(run.docked.attachment.normal_local, run.arrival_normal) < 1e-9
    assert run.docked.alignment is AlignmentMode.NOMINAL
    assert not run.docked.nominal_alignment_withheld, "the strut was alone, so it snapped"
    assert run.final_seat_gap_m == pytest.approx(0.0, abs=1e-6)


def test_a_fast_strut_is_refused_on_relative_velocity_until_its_impact_slows_it(
    approach_demo: Any,
) -> None:
    """At 80 mm/s every step in the acceptance region before contact is refused.

    The impact then absorbs its speed and it latches below 50 mm/s, which is
    what the acceptance policy says should happen.
    """
    run = approach_demo.impact
    assert run.region_steps > 0
    assert run.refused_on_velocity == run.region_steps
    assert run.first_contact_s is not None
    assert run.docked is not None and run.docked_at_s > run.first_contact_s
    assert run.latch_speed_m_s < ACCEPTANCE_SPEED_M_S


def test_a_fast_fly_by_inside_the_tolerances_is_refused_throughout_and_never_latches(
    approach_demo: Any,
) -> None:
    run = approach_demo.fly_by
    assert run.min_seat_gap_m == pytest.approx(0.002, abs=1e-4), "2 mm off the shell"
    assert run.region_steps > 100
    assert run.refused_on_velocity == run.region_steps
    assert run.first_contact_s is None, "no wheel or caster touched the shell"
    assert run.docked is None


def test_a_viewed_run_holds_its_final_state_until_the_window_is_closed(
    demos: ModuleType,
) -> None:
    """With a viewer, a run ends by holding its last frame and saying so, not by closing."""

    class Viewer:
        def __init__(self) -> None:
            self.open_for = 3
            self.synced = 0
            self.texts: list[tuple[Any, ...]] = []

        def is_running(self) -> bool:
            self.open_for -= 1
            return self.open_for > 0

        def sync(self) -> None:
            self.synced += 1

        def set_texts(self, texts: tuple[Any, ...]) -> None:
            self.texts.append(texts)

    viewer = Viewer()
    session = SimpleNamespace(world=SimpleNamespace(time_s=0.0))
    runner = demos._Runner(session, viewer, title="slow approach at 10 mm/s")
    assert viewer.texts[-1][2:] == ("slow approach at 10 mm/s", "running")
    runner.hold()
    assert viewer.synced == 2, "it kept refreshing until the window closed"
    assert viewer.texts[-1][2] == "slow approach at 10 mm/s"
    assert viewer.texts[-1][3].startswith("finished: close the window")


# ----------------------------------------------------------------------
# cube: eight nodes and twelve struts that shear and twist
# ----------------------------------------------------------------------

CUBE_EDGE_M = 2 * STRUT_CENTRE_TO_NODE_M
SHEAR_RAD = math.radians(15.0)
TWIST_RAD = math.radians(10.0)
VERTICAL = range(8, 12)
TOP_FACE = range(4, 8)


@pytest.mark.parametrize("mode", ["shear", "twist"])
def test_every_derived_slide_is_one_a_differential_drive_can_make(
    demos: ModuleType, mode: str
) -> None:
    """No strut end is ever asked to move sideways, at any point of either stroke."""
    amplitude = SHEAR_RAD if mode == "shear" else TWIST_RAD
    for step in range(11):
        s = amplitude * step / 10
        for strut in range(12):
            for end in ("upper", "lower"):
                _, side, _ = demos.cube_end_rates(mode, strut, end, s)
                assert abs(side) < 1e-9, (mode, strut, end, s)


def test_shear_rolls_only_the_vertical_struts_at_equal_and_opposite_rates(
    demos: ModuleType,
) -> None:
    """Each vertical strut turns by the shear angle at both ends, with no spin."""
    for strut in range(12):
        for end in ("upper", "lower"):
            turn, _, spin = demos.cube_end_rates("shear", strut, end, SHEAR_RAD / 2)
            if strut in VERTICAL:
                assert abs(turn) == pytest.approx(1.0, abs=1e-9)
                assert spin == pytest.approx(0.0, abs=1e-9)
            else:
                assert (turn, spin) == pytest.approx((0.0, 0.0), abs=1e-9)
        if strut in VERTICAL:
            upper = demos.cube_end_rates("shear", strut, "upper", 0.0)[0]
            lower = demos.cube_end_rates("shear", strut, "lower", 0.0)[0]
            assert upper == pytest.approx(-lower, abs=1e-9)


def test_twist_turns_the_top_face_struts_by_the_twist_and_spins_the_verticals(
    demos: ModuleType,
) -> None:
    """The top face's struts turn about their nodes; the vertical ones tilt and spin."""
    for strut in range(12):
        for end in ("upper", "lower"):
            turn, _, spin = demos.cube_end_rates("twist", strut, end, 0.0)
            if strut in TOP_FACE:
                assert abs(turn) == pytest.approx(1.0, abs=1e-9)
                assert spin == pytest.approx(0.0, abs=1e-9)
            elif strut in VERTICAL:
                # At the start the top corner moves tangentially at R_face = L / sqrt 2
                # per radian, so the edge tilts at 1 / sqrt 2; its tilt direction
                # turns with the top face, so the strut spins at 1 about its axis.
                assert abs(turn) == pytest.approx(1 / math.sqrt(2), abs=1e-6)
                assert abs(spin) == pytest.approx(1.0, abs=1e-6)
            else:
                assert (turn, spin) == pytest.approx((0.0, 0.0), abs=1e-9)


def test_the_wheel_rates_invert_the_drive_model(demos: ModuleType) -> None:
    """The cube's wheel commands, fed back through T-RO Eq. 7, give the asked-for slide."""
    from modsim.robot_packs import RobotPackLoader
    from modsim.runtime.surface_slide import differential_slide_command

    pack = RobotPackLoader().load(ROOT / "examples/robot_packs/freesn").pack
    strut = pack.hardware_catalog.module_types["freesn_strut"]
    drive = next(c.surface_drive for c in strut.connectors if c.id == "upper")
    assert drive is not None
    for turn, spin in ((0.2, 0.0), (0.0, 0.3), (-0.1, 0.25)):
        left, right = demos.wheel_rates_for(turn, spin)
        command = differential_slide_command(drive, left, right, sphere_radius_m=SHELL_RADIUS_M)
        assert command.tangential_velocity_m_s == pytest.approx((SHELL_RADIUS_M * turn, 0.0))
        assert command.spin_rate_rad_s == pytest.approx(spin)


@pytest.mark.parametrize("mode", ["shear", "twist"])
def test_the_cube_docks_whole_and_stays_whole(cube_demo: Any, mode: str) -> None:
    run = getattr(cube_demo, mode)
    assert len(run.docked) == 24
    assert {e.realization for e in run.docked} == {SurfaceRealization.DRIVEN_FIXED}
    assert run.driven == (8 if mode == "shear" else 16)
    assert run.releases == 0, "no overload and no undock"
    assert run.clamps == 0, "no separation clamp"
    assert run.connections_at_end == 24
    assert run.max_wheel_rate_rad_s < WHEEL_RATED_RAD_S


@pytest.mark.parametrize("mode", ["shear", "twist"])
def test_every_edge_keeps_its_length_to_a_tenth_of_a_millimetre(cube_demo: Any, mode: str) -> None:
    assert getattr(cube_demo, mode).max_edge_error_m < 1e-4


@pytest.mark.parametrize(("mode", "amplitude"), [("shear", SHEAR_RAD), ("twist", TWIST_RAD)])
def test_the_measured_angle_follows_the_commanded_slides(
    cube_demo: Any, mode: str, amplitude: float
) -> None:
    """Measured from the node centres, against the wheel odometry the slides follow.

    The peak and the return agree to a hundredth of a degree. While moving,
    the welds trail their slide targets by about two time constants, which at
    the peak rate of 0.25 rad/s is about 0.6 deg.
    """
    run = getattr(cube_demo, mode)
    assert run.peak_odometry_rad == pytest.approx(amplitude, abs=math.radians(0.01))
    assert run.peak_angle_rad == pytest.approx(run.peak_odometry_rad, abs=math.radians(0.05))
    assert run.final_angle_rad == pytest.approx(0.0, abs=math.radians(0.01))
    assert run.max_angle_error_rad < math.radians(1.0)


@pytest.mark.parametrize("mode", ["shear", "twist"])
def test_the_peak_weld_force_is_reported_and_far_below_the_limits(
    cube_demo: Any, mode: str
) -> None:
    run = getattr(cube_demo, mode)
    assert 0.0 < run.peak_force_n < SMALLEST_FORCE_LIMIT_N / 100
    assert run.peak_moment_nm < SMALLEST_MOMENT_LIMIT_NM / 100
