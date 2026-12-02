"""Check the FreeSN profile against its independent MJCF and native USD schemas."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import math
import os
import subprocess
import sys
import textwrap
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import pytest

from isaacsim_fixtures import run_native_report
from modsim_robotics.backends.base import BackendError
from modsim_robotics.core.ids import ModuleInstanceId
from modsim_robotics_backend_isaacsim import _freesn_physics as profile
from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV

_ROOT = Path(__file__).resolve().parents[1]
_ASSETS = _ROOT / "examples/robot_packs/freesn/assets/mujoco"


@pytest.mark.parametrize(
    ("asset", "recipe"),
    [("freesn_node.xml", profile._NODE_COLLIDERS), ("freesn_strut.xml", profile._STRUT_COLLIDERS)],
)
def test_profile_collision_shapes_match_the_independent_authored_model(
    asset: str, recipe: tuple[profile._Collider, ...]
) -> None:
    tree = ET.parse(_ASSETS / asset)
    native = {
        geom.attrib["name"]: (body.attrib["name"], geom)
        for body in tree.iter("body")
        for geom in body.findall("geom")
        if geom.get("class") == "collision"
    }
    assert {collider.name for collider in recipe} == set(native)
    for collider in recipe:
        link, geom = native[collider.name]
        assert collider.link == link
        assert collider.shape == geom.get("type")
        size = tuple(float(value) for value in geom.attrib["size"].split())
        assert collider.radius_m == size[0]
        assert collider.length_m == (2 * size[1] if collider.shape == "cylinder" else 0.0)
        assert collider.xyz_m == tuple(float(value) for value in geom.get("pos", "0 0 0").split())
        assert collider.axis == tuple(float(value) for value in geom.get("zaxis", "0 0 1").split())
        assert collider.group == (
            "Shells"
            if link == "node_shell"
            else "Casters"
            if collider.name.startswith("caster")
            else None
        )
    assert not any(collider.link.startswith("magnet_array") for collider in recipe)


def test_passive_joint_values_preserve_the_motor_curves_and_reflected_inertia() -> None:
    tree = ET.parse(_ASSETS / "freesn_strut.xml")
    defaults = tree.find("default")
    assert defaults is not None
    wheel = defaults.find("default[@class='wheel']/joint")
    lift = defaults.find("default[@class='lift']/joint")
    assert wheel is not None and lift is not None
    angular = profile._joint_axis_values(False)
    linear = profile._joint_axis_values(True)
    assert angular["viscousFrictionCoefficient"] == pytest.approx(
        float(wheel.attrib["damping"]) * math.pi / 180
    )
    assert (
        angular["armature"]
        == angular["staticFrictionEffort"]
        == angular["dynamicFrictionEffort"]
        == 0
    )
    assert linear["viscousFrictionCoefficient"] == 0.0
    assert float(lift.attrib["damping"]) == profile._LIFT_VISCOSITY_N_S_M
    assert linear["armature"] == float(lift.attrib["armature"])
    assert (
        linear["staticFrictionEffort"]
        == linear["dynamicFrictionEffort"]
        == float(lift.attrib["frictionloss"])
    )
    wheel_rate_deg_s = 0.00020944 / angular["viscousFrictionCoefficient"]
    assert math.radians(wheel_rate_deg_s) == pytest.approx(2.0944)
    assert (87 - linear["dynamicFrictionEffort"]) / profile._LIFT_VISCOSITY_N_S_M == pytest.approx(
        0.00087, rel=1e-7
    )
    assert math.isinf(linear["maxJointVelocity"])
    assert math.isinf(angular["maxJointVelocity"])


def _maps() -> tuple[
    dict[tuple[ModuleInstanceId, str], Any], dict[tuple[ModuleInstanceId, str], Any]
]:
    return (
        {
            **{(ModuleInstanceId("node"), link): object() for link in profile._NODE_LINKS},
            **{(ModuleInstanceId("strut"), link): object() for link in profile._STRUT_LINKS},
        },
        {(ModuleInstanceId("strut"), joint): object() for joint in profile._STRUT_JOINTS},
    )


def test_heterogeneous_profile_maps_require_complete_mechanical_instances() -> None:
    bodies, joints = _maps()
    assert profile._module_layouts(bodies, joints) == {"node": "node", "strut": "strut"}
    assert profile._module_layouts({(ModuleInstanceId("node"), "node_shell"): object()}, {}) == {
        "node": "node"
    }
    joints.pop((ModuleInstanceId("strut"), "dof_lift_lower"))
    with pytest.raises(BackendError, match="six-joint strut"):
        profile._module_layouts(bodies, joints)


@pytest.mark.parametrize("damage", ["empty", "foreign_link", "foreign_joint_owner"])
def test_invalid_profiles_fail_before_loading_vendor_code(
    monkeypatch: pytest.MonkeyPatch, damage: str
) -> None:
    bodies, joints = _maps()
    if damage == "empty":
        bodies, joints = {}, {}
    elif damage == "foreign_link":
        bodies[(ModuleInstanceId("node"), "root")] = object()
    else:
        joints[(ModuleInstanceId("other"), "joint")] = object()

    def forbidden(_name: str) -> Any:
        raise AssertionError("Invalid maps must be refused without vendor imports.")

    monkeypatch.setattr(profile.importlib, "import_module", forbidden)
    with pytest.raises(BackendError, match="freesn physics profile"):
        profile.configure_freesn_physics(None, bodies, joints)


def test_profile_module_is_lazy_without_any_simulator_or_gui_imports() -> None:
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            textwrap.dedent("""\
            import sys
            import modsim_robotics_backend_isaacsim._freesn_physics
            assert not ({'pxr', 'omni', 'isaacsim', 'mujoco', 'PySide6'} &
                        {name.split('.')[0] for name in sys.modules})
            """),
        ],
        capture_output=True,
        text=True,
        check=False,
        timeout=20,
    )
    assert result.returncode == 0, result.stdout + result.stderr


_USD_CHECK = r"""
import importlib.util
import math
import sys
from pathlib import Path

from pxr import Gf, Plug, Usd, UsdGeom, UsdPhysics

# Register schemas only: no SimulationApp, Kit, omni or GPU context is started.
spec = importlib.util.find_spec('isaacsim')
assert spec is not None and spec.submodule_search_locations
isaac_root = Path(next(iter(spec.submodule_search_locations)))
for resources in (isaac_root / 'extscache').glob('omni.usd.schema.physx-*/plugins/*/resources'):
    Plug.Registry().RegisterPlugins(str(resources))
sys.path.insert(0, sys.argv[1])
from modsim_robotics.core.ids import ModuleInstanceId
from modsim_robotics_backend_isaacsim import _freesn_physics as p

stage = Usd.Stage.CreateInMemory()
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
UsdPhysics.Scene.Define(stage, p._PHYSICS_SCENE)
bodies, joints, masses = {}, {}, {}
for instance, links in [('node_0', p._NODE_LINKS), ('node_1', p._NODE_LINKS),
                        ('strut_0', p._STRUT_LINKS), ('strut_1', p._STRUT_LINKS)]:
    owner = ModuleInstanceId(instance)
    wrapper = UsdGeom.Xform.Define(stage, '/World/' + instance).GetPrim()
    if instance.startswith('strut'):
        # Fixed placements can put the articulation root on an ancestor.
        UsdPhysics.ArticulationRootAPI.Apply(wrapper)
    for link in links:
        prim = UsdGeom.Xform.Define(stage, str(wrapper.GetPath()) + '/' + link).GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(0.31 if instance.startswith('node') else 0.005)
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.001, 0.002, 0.003))
        mass.CreateCenterOfMassAttr(Gf.Vec3f(0.01, 0.02, 0.03))
        masses[(owner, link)] = tuple(prim.GetAttribute(name).Get() for name in
            ['physics:mass', 'physics:diagonalInertia', 'physics:centerOfMass'])
        bodies[(owner, link)] = prim
        old = UsdGeom.Sphere.Define(stage, str(prim.GetPath()) + '/ImportedCollision')
        UsdPhysics.CollisionAPI.Apply(old.GetPrim())
    if instance.startswith('strut'):
        for name in p._STRUT_JOINTS:
            lift = name in p._LIFT_JOINTS
            kind = UsdPhysics.PrismaticJoint if lift else UsdPhysics.RevoluteJoint
            prim = kind.Define(stage, str(wrapper.GetPath()) + '/Joints/' + name).GetPrim()
            UsdPhysics.DriveAPI.Apply(prim, 'linear' if lift else 'angular').CreateDampingAttr(123)
            joints[(owner, name)] = prim

for _ in range(2):
    p.configure_freesn_physics(stage, bodies, joints)
    for (owner, link), body in bodies.items():
        assert masses[(owner, link)] == tuple(body.GetAttribute(name).Get() for name in
            ['physics:mass', 'physics:diagonalInertia', 'physics:centerOfMass'])
        assert not stage.GetPrimAtPath(str(body.GetPath()) + '/ImportedCollision').GetAttribute(
            'physics:collisionEnabled').Get()
        colliders = p._NODE_COLLIDERS if link == 'node_shell' else p._STRUT_COLLIDERS
        for c in (c for c in colliders if c.link == link):
            prim = stage.GetPrimAtPath(str(body.GetPath()) + '/FreeSNContacts/' + c.name)
            assert prim and prim.HasAPI(UsdPhysics.CollisionAPI)
            assert prim.GetAttribute('physics:collisionEnabled').Get()
            assert math.isclose(prim.GetAttribute('radius').Get(), c.radius_m)
            if c.shape == 'cylinder':
                assert math.isclose(prim.GetAttribute('height').Get(), c.length_m)
            assert len(UsdGeom.Xformable(prim).GetOrderedXformOps()) == 2
            rotation = Gf.Rotation(prim.GetAttribute('xformOp:orient').Get())
            axis = rotation.TransformDir(Gf.Vec3d(0, 0, 1))
            assert (axis - Gf.Vec3d(*c.axis).GetNormalized()).GetLength() < 1e-6
            assert prim.GetAttribute('physxCollision:restOffset').Get() == 0
            offset = prim.GetAttribute('physxCollision:contactOffset').Get()
            assert math.isclose(offset, .0001, rel_tol=1e-6)
        assert body.GetAttribute('physxRigidBody:linearDamping').Get() == 0
        assert body.GetAttribute('physxRigidBody:angularDamping').Get() == 0
    for (_owner, name), joint in joints.items():
        lift = name in p._LIFT_JOINTS
        axis = 'linear' if lift else 'angular'
        drive = UsdPhysics.DriveAPI(joint, axis)
        if lift:
            assert drive and drive.GetTypeAttr().Get() == 'force'
            assert drive.GetStiffnessAttr().Get() == 0
            assert drive.GetTargetVelocityAttr().Get() == 0
            assert math.isinf(drive.GetMaxForceAttr().Get())
            assert math.isclose(drive.GetDampingAttr().Get(), p._LIFT_VISCOSITY_N_S_M,
                                rel_tol=1e-6)
        else:
            assert not drive
        assert 'PhysxJointAxisAPI:' + axis in joint.GetAppliedSchemas()
        for suffix, expected in p._joint_axis_values(lift).items():
            actual = joint.GetAttribute('physxJointAxis:' + axis + ':' + suffix).Get()
            assert math.isclose(actual, expected, rel_tol=1e-6), (name, suffix, actual, expected)
        if lift:
            assert math.isclose(joint.GetAttribute('physics:lowerLimit').Get(), -.01, rel_tol=1e-6)
            assert math.isclose(joint.GetAttribute('physics:upperLimit').Get(), .015, rel_tol=1e-6)

caster = UsdPhysics.CollisionGroup.Get(stage, p._ROOT + '/CollisionGroups/Casters')
assert stage.GetPrimAtPath(p._PHYSICS_SCENE).GetAttribute('physxScene:solverType').Get() == 'PGS'
shell = UsdPhysics.CollisionGroup.Get(stage, p._ROOT + '/CollisionGroups/Shells')
assert caster.GetFilteredGroupsRel().GetTargets() == [shell.GetPath()]
assert shell.GetFilteredGroupsRel().GetTargets() == [caster.GetPath()]
caster_paths = caster.GetCollidersCollectionAPI().GetIncludesRel().GetTargets()
shell_paths = shell.GetCollidersCollectionAPI().GetIncludesRel().GetTargets()
assert len(caster_paths) == 8 and len(shell_paths) == 2
assert all('caster_' in str(path) for path in caster_paths)
assert all('node_shell_collision' in str(path) for path in shell_paths)
assert not any('wheel_' in str(path) or 'strut_body_core' in str(path)
               for path in caster_paths + shell_paths)
other = UsdPhysics.CollisionGroup.Define(stage, '/OrdinaryGeometry')
table = UsdPhysics.CollisionGroup.ComputeCollisionGroupTable(stage)
for a in (caster, shell, other):
    for b in (caster, shell, other):
        filtered = {a.GetPath(), b.GetPath()} == {caster.GetPath(), shell.GetPath()}
        assert table.IsCollisionEnabled(a.GetPath(), b.GetPath()) == (not filtered)

# Invalid units/joint types are rejected before the profile authors any USD.
layer_before = stage.GetRootLayer().ExportToString()
UsdGeom.SetStageMetersPerUnit(stage, .01)
invalid_units_before = stage.GetRootLayer().ExportToString()
try:
    p.configure_freesn_physics(stage, bodies, joints)
except p.BackendError as error:
    assert 'stage units' in str(error)
else:
    raise AssertionError('centimetre stage accepted')
assert stage.GetRootLayer().ExportToString() == invalid_units_before
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
assert stage.GetRootLayer().ExportToString() == layer_before
damaged = dict(joints)
damaged[(ModuleInstanceId('strut_0'), 'dof_lift_lower')] = bodies[
    (ModuleInstanceId('strut_0'), 'strut_body')]
try:
    p.configure_freesn_physics(stage, bodies, damaged)
except p.BackendError as error:
    assert 'wrong native joint type' in str(error)
else:
    raise AssertionError('non-prismatic lift accepted')
assert stage.GetRootLayer().ExportToString() == layer_before
assert not {'omni', 'carb'} & {name.split('.')[0] for name in sys.modules}
print('USD FreeSN profile verified without Kit')
"""


def test_native_usd_authors_profile_without_starting_kit() -> None:
    selected = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not selected:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to run the installed-SDK USD-only check.")
    result = subprocess.run(
        [selected, "-c", _USD_CHECK, str(_ROOT / "src")],
        capture_output=True,
        text=True,
        check=False,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "USD FreeSN profile verified without Kit" in result.stdout


_NATIVE_MECHANICS = r"""
import json
import sys
import traceback
from pathlib import Path
source, report_path = map(Path, sys.argv[1:])
sys.path.insert(0, str(source / 'src'))
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
app = IsaacSimApplication()
adapter = None
report = {'success': False, 'hold_samples': [], 'drive_samples': []}
try:
    app.start()
    from modsim_robotics import RobotPackLoader
    from modsim_robotics.core.entities import JointCommand
    from modsim_robotics.core.ids import JointInstanceId, ModuleInstanceId
    from modsim_robotics.core.scene import ModulePlacement, SceneSpec, WorldSettings
    from modsim_robotics.core.transforms import Transform
    from modsim_robotics.robot_packs.schema import ControlMode
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
    root = source / 'examples/robot_packs/freesn'
    loaded = RobotPackLoader().load(root)
    owner = ModuleInstanceId('strut')
    scene = SceneSpec.of([
        ModulePlacement(owner, 'freesn_strut', Transform.identity(), fixed=True)
    ]).with_world(WorldSettings(timestep_s=.001, gravity_m_s2=(0, 0, -9.81)))
    adapter = IsaacSimBackendAdapter(app, contact_profile='freesn')
    adapter.load(loaded.pack, scene, root=root)
    lower = JointInstanceId('strut/dof_lift_lower')
    wheel = JointInstanceId('strut/dof_wheel_upper_left')
    def state(name):
        return adapter.snapshot().joint_states[owner][name]
    def run(steps):
        for _ in range(steps):
            adapter.step(.001)
    initial = {name: state(name).position for name in
               ('dof_lift_lower', 'dof_lift_upper')}
    for second in range(30):
        run(1000)
        sample = {name: state(name).position for name in initial}
        report['hold_samples'].append(sample)
        assert all(abs(sample[name] - initial[name]) < 25e-6 for name in initial)
    report['hold_drift_m'] = {name: state(name).position - initial[name] for name in initial}

    # A physical 87 N input beats 20 N native Coulomb friction. Gravity acts
    # along +q of the lower lift; no commanded state or velocity is injected.
    for effort in (-87., 87.):
        adapter.set_joint_commands((JointCommand(lower, ControlMode.EFFORT, effort),))
        run(200)
        before = state('dof_lift_lower').position
        run(1000)
        measured = state('dof_lift_lower')
        position_rate = measured.position - before
        expected = (1 if effort > 0 else -1) * 67 / 77011.494 + .0549998 * 9.81 / 77011.494
        sample = {'effort_n': effort, 'position_rate_m_s': position_rate,
                  'velocity_m_s': measured.velocity, 'expected_m_s': expected}
        report['drive_samples'].append(sample)
        assert abs(position_rate / expected - 1) < .001, sample
        assert abs(measured.velocity / expected - 1) < .001, sample
        assert abs(position_rate / measured.velocity - 1) < .001, sample

    adapter.set_joint_commands((JointCommand(lower, ControlMode.EFFORT, 0),
        JointCommand(wheel, ControlMode.EFFORT, .00020944)))
    run(200)
    start = state('dof_wheel_upper_left').position
    run(1000)
    measured = state('dof_wheel_upper_left')
    report['wheel_rate_rad_s'] = measured.velocity
    report['wheel_position_rate_rad_s'] = measured.position - start
    assert abs(measured.velocity / 2.0944 - 1) < .001
    assert abs(report['wheel_position_rate_rad_s'] / measured.velocity - 1) < .001
    report['success'] = True
except BaseException:
    traceback.print_exc()
    report['error'] = traceback.format_exc()
finally:
    if adapter is not None:
        adapter.shutdown()
    report_path.write_text(json.dumps(report, indent=2))
    app.close()
"""


@pytest.mark.isaacsim
def test_native_free_sn_lifts_hold_and_follow_the_passive_motor_curve(tmp_path: Path) -> None:
    report = run_native_report(
        _NATIVE_MECHANICS,
        tmp_path,
        _ROOT,
        report_name="mechanics.json",
        log_name="mechanics.log",
        timeout=120,
    )
    assert report["success"], report
