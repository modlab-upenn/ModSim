"""Opt-in measured FreeSN gravity acceptance in one isolated Isaac application.

This extends the zero-gravity demonstrations with the same hanging/side scene
and physical load, travel, and worm-gear hold limits used by the core tests.
The Isaac spring time is explicitly calibrated for these gravity tolerances;
it is not claimed to equal MuJoCo's numerical time constant.
"""

from __future__ import annotations

import json
import os
import shutil
from pathlib import Path

import pytest

from isaacsim_fixtures import native_interpreter, run_native_report
from modsim_robotics_backend_isaacsim import _native_bridge

pytestmark = pytest.mark.isaacsim

_PACK = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"

_NATIVE_GRAVITY = r"""
import dataclasses
import hashlib
import json
import math
import sys
import time
import traceback
from pathlib import Path

pack_root, report_path = map(Path, sys.argv[1:3])
hold_seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
sys.argv = [sys.argv[0]]
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

application = IsaacSimApplication(headless=True)
active = None
result = {'verified': False, 'constraint_time_constant_s': .002, 'dt_s': .001}
started = time.monotonic()

def fingerprint():
    return {p.relative_to(pack_root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in pack_root.rglob('*') if p.is_file()}

def publish(phase):
    result['phase'] = phase
    print('GRAVITY_METRICS ' + json.dumps(result, default=str), flush=True)

before = fingerprint()
try:
    application.start()
    from modsim_robotics.core.entities import JointCommand
    from modsim_robotics.core.events import ConnectorOverloaded, DockCommitted, UndockCommitted
    from modsim_robotics.core.ids import ConnectorInstanceId, JointInstanceId, ModuleInstanceId
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
    from modsim_robotics.core.transforms import (
        Transform, angle_between, minimal_rotation, vec_dot, vec_norm,
        vec_normalize, vec_scale, vec_sub,
    )
    from modsim_robotics.robot_packs import RobotPackLoader
    from modsim_robotics.robot_packs.schema import ControlMode, SurfaceRealization
    from modsim_robotics.runtime.session import RuntimeSession
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

    dt, radius, track, wheel_radius = .001, .06, .048, .01
    node, hanging, side = map(ModuleInstanceId, ('node_0', 'strut_0', 'strut_1'))
    limits = {'normal_n': 79., 'shear_n': 49., 'bending_nm': 1.6, 'torsion_nm': 1.3}

    def strut_pose(normal, connector='upper'):
        normal = vec_normalize(normal)
        axis = vec_scale(normal, -1. if connector == 'upper' else 1.)
        return Transform(vec_scale(normal, .0934908597), minimal_rotation((0., 0., 1.), axis))

    def placements(include_side):
        rows = [
            ModulePlacement(node, 'freesn_node', Transform.identity(), fixed=True),
            ModulePlacement(hanging, 'freesn_strut', strut_pose((0., 0., -1.))),
        ]
        if include_side:
            rows.append(ModulePlacement(
                side, 'freesn_strut', strut_pose((1., 0., 0.), connector='lower')))
        return rows

    def forbid_root_motion(*_args, **_kwargs):
        raise AssertionError('Gravity verification substituted root pose, twist, or wrench control')

    class Scene:
        def __init__(self, include_side=True):
            global active
            self.events = []
            self.peak = dict.fromkeys(limits, 0.)
            self.adapter = IsaacSimBackendAdapter(
                application, contact_profile='freesn', constraint_time_constant_s=.002)
            loaded = RobotPackLoader().load(pack_root)
            scene = SceneSpec.of(placements(include_side)).with_world(WorldSettings(
                gravity_m_s2=(0., 0., -9.81), timestep_s=dt, ground=False))
            self.session = RuntimeSession.create(loaded, scene, self.adapter)
            # Keep cleanup ownership even if a setup assertion fails below.
            active = self
            self.node_start = self.session.world.module(node).pose
            docks = [e for e in self.step() if isinstance(e, DockCommitted)]
            assert len(docks) == (2 if include_side else 1), docks
            assert all(e.realization is SurfaceRealization.DRIVEN_FIXED for e in docks)
            by_strut = {str(e.connector_a).split('/')[0]: e.connection_id for e in docks}
            self.hanging = by_strut[str(hanging)]
            self.side = by_strut.get(str(side))
            for name in ('set_module_pose', 'set_module_twist', 'apply_module_wrench'):
                setattr(self.adapter, name, forbid_root_motion)

        def loads(self):
            world = self.session.world
            wrenches = self.adapter.snapshot().constraint_wrenches
            values = {}
            for connection in world.connections.values():
                if connection.constraint_handle not in wrenches:
                    continue
                wrench = wrenches[connection.constraint_handle]
                axis = world.connector(connection.connector_a).world_docking_axis
                normal = vec_dot(wrench.force_n, axis)
                assert wrench.torque_nm is not None
                twist = vec_dot(wrench.torque_nm, axis)
                values[connection.id] = {
                    'normal_n': max(normal, 0.),
                    'shear_n': vec_norm(vec_sub(wrench.force_n, vec_scale(axis, normal))),
                    'bending_nm': vec_norm(vec_sub(wrench.torque_nm, vec_scale(axis, twist))),
                    'torsion_nm': abs(twist),
                }
            return values

        def step(self):
            previous = self.session.world.time_s
            events = self.session.step(dt)
            assert abs(self.session.world.time_s - previous - dt) < 1e-10
            self.events.extend(events)
            for values in self.loads().values():
                for key, value in values.items():
                    self.peak[key] = max(self.peak[key], value)
            if round(self.session.world.time_s / dt) % 500 == 0:
                application.update()
                assert self.adapter.snapshot().time_s == self.session.world.time_s
            return events

        def run(self, seconds):
            for _ in range(round(seconds / dt)):
                self.step()

        def normal(self, connection):
            attachment = self.session.world.surface_attachment(connection)
            assert attachment is not None
            return attachment.normal_local

        def spin(self, connection):
            attachment = self.session.world.surface_attachment(connection)
            assert attachment is not None
            return attachment.spin_rad

        def wheels(self, owner, end):
            spec = self.session.world.connector_spec(ConnectorInstanceId(f'{owner}/{end}'))
            assert spec.surface_drive is not None
            return tuple(JointInstanceId(f'{owner}/{joint}') for joint in (
                spec.surface_drive.left_joint, spec.surface_drive.right_joint))

        def releases(self):
            return [e for e in self.events if isinstance(e, (ConnectorOverloaded, UndockCommitted))]

        def assert_fixed_node(self):
            pose = self.session.world.module(node).pose
            assert pose.is_close(self.node_start, position_tolerance_m=1e-6,
                                 orientation_tolerance_rad=1e-6), pose

    active = Scene()
    scene = active
    connections = (scene.hanging, scene.side)
    starts = {c: scene.normal(c) for c in connections}
    spins = {c: scene.spin(c) for c in connections}
    scene.run(1.)
    loads = scene.loads()
    sag = {str(c): radius * angle_between(starts[c], scene.normal(c)) for c in connections}
    gaps = {}
    center = scene.session.world.link_pose(node, 'node_shell').translation
    for c in connections:
        connector = scene.session.world.connector(scene.session.world.connections[c].connector_a)
        gaps[str(c)] = abs(vec_norm(vec_sub(connector.world_pose.translation, center)) - radius)
    result['hold'] = {'loads': {str(c): v for c, v in loads.items()},
                      'normal_sag_m': sag, 'seat_gap_m': gaps, 'peak': dict(scene.peak)}
    publish('one-second-static-hold')
    scene.assert_fixed_node()
    assert not scene.releases(), scene.releases()
    assert all(v < .0001 for v in sag.values()), result['hold']
    assert all(v < .0001 for v in gaps.values()), result['hold']
    weight = .43 * 9.81
    assert math.isclose(loads[scene.hanging]['normal_n'], weight, rel_tol=.01), result['hold']
    assert loads[scene.hanging]['shear_n'] < .01 * weight, result['hold']
    assert math.isclose(loads[scene.side]['shear_n'], weight, rel_tol=.01), result['hold']
    assert loads[scene.side]['normal_n'] < .01 * weight, result['hold']
    assert math.isclose(loads[scene.side]['bending_nm'], weight * .033491,
                        rel_tol=.02), result['hold']

    pairs = ((scene.hanging, hanging, 'upper'), (scene.side, side, 'lower'))
    wheels = tuple(j for _, owner, end in pairs for j in scene.wheels(owner, end))
    for connection in connections:
        scene.session.drive_surface_slide_from_wheels(connection)
    scene.session.set_joint_commands(tuple(
        JointCommand(j, ControlMode.EFFORT, -2.0944e-4) for j in wheels))
    turn = {hanging: 0., side: 0.}
    contact_diameter = math.sqrt(4 * radius**2 - track**2)
    # Integrate measured wheel odometry through both drive and physical coast.
    for driving in (True, False):
        if not driving:
            scene.session.clear_joint_commands(wheels)
        for _ in range(1000):
            scene.step()
            for _, owner, end in pairs:
                left, right = (scene.session.world.joint_state(j).velocity
                               for j in scene.wheels(owner, end))
                turn[owner] += wheel_radius * (left + right) / contact_diameter * dt
    travel = {}
    for connection, owner, _ in pairs:
        measured = radius * angle_between(starts[connection], scene.normal(connection))
        expected = -radius * turn[owner]
        spin = math.remainder(scene.spin(connection) - spins[connection], math.tau)
        travel[str(owner)] = {'travel_m': measured, 'wheel_odometry_m': expected,
                             'error_m': measured - expected, 'spin_drift_rad': spin,
                             'turn_rad': turn[owner]}
    result['travel'] = travel
    result['peak'] = dict(scene.peak)
    publish('one-second-wheel-drive-plus-settle')
    assert not scene.releases(), scene.releases()
    assert len(scene.session.world.connections) == 2
    assert scene.session.surface_slide_report.clamps == ()
    for values in travel.values():
        assert values['turn_rad'] < -.3, travel
        assert abs(values['error_m']) < .0001, travel
        assert abs(values['spin_drift_rad']) < .001, travel
    assert all(scene.peak[key] < value / 4 for key, value in limits.items()), scene.peak
    scene.assert_fixed_node()
    scene.session.shutdown()
    active = None

    if hold_seconds:
        active = Scene(include_side=False)
        scene = active
        magnets = ConnectorInstanceId(f'{hanging}/upper')
        initial_height = scene.session.world.magnet_height_m(magnets)
        assert initial_height is not None
        scene.run(hold_seconds)
        final_height = scene.session.world.magnet_height_m(magnets)
        assert final_height is not None
        drift = final_height - initial_height
        result['magnet_hold'] = {'seconds': hold_seconds, 'drift_m': drift,
                                 'initial_height_m': initial_height,
                                 'final_height_m': final_height}
        publish('passive-magnet-hold')
        assert abs(drift) < 25e-6, result['magnet_hold']
        assert len(scene.session.world.connections) == 1
        assert not scene.releases(), scene.releases()
        scene.assert_fixed_node()
    assert fingerprint() == before, 'Gravity execution changed the selected Robot Pack'
    assert 'mujoco' not in sys.modules, 'The Isaac check imported the other simulator'
    result['verified'] = True
except BaseException:
    result['error'] = traceback.format_exc()
    traceback.print_exc()
finally:
    if active is not None:
        result['events'] = [dict(dataclasses.asdict(e), event=type(e).__name__)
                            for e in active.events]
        try:
            active.session.shutdown()
        except BaseException:
            result['verified'] = False
            result['cleanup_error'] = traceback.format_exc()
    # Kit fast shutdown may exit the process inside close(). Persist the
    # completed work and adapter cleanup first; the parent also checks exit0.
    result['wall_time_s'] = time.monotonic() - started
    report_path.write_text(json.dumps(result, default=str, indent=2), encoding='utf-8')
    try:
        application.close()
    except BaseException:
        result['verified'] = False
        result['application_close_error'] = traceback.format_exc()
        report_path.write_text(json.dumps(result, default=str, indent=2), encoding='utf-8')
if not result['verified']:
    raise SystemExit(1)
"""


def test_native_freesn_gravity_loads_wheel_odometry_and_passive_magnet_hold(tmp_path: Path) -> None:
    native_interpreter()
    if not _native_bridge.bridge_available():
        pytest.skip("Build the matching native feedback bridge for gravity verification")
    if os.environ.get("PYTEST_XDIST_WORKER"):
        pytest.fail("Native Isaac gravity verification must run serially without pytest-xdist")
    selected_pack = shutil.copytree(_PACK, tmp_path / "selected-freesn-pack")
    result = run_native_report(
        _NATIVE_GRAVITY,
        tmp_path,
        selected_pack,
        "30",
        report_name="gravity-completed.json",
        log_name="native-gravity.log",
        timeout=240,
    )
    assert result.get("verified") is True, json.dumps(result, indent=2)
    assert result["magnet_hold"]["seconds"] == 30.0
