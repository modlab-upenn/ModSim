"""Validate articulated SMORES assets and opt-in native link/joint observations."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import textwrap
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import pytest

from modsim_robotics.backends.base import BackendError
from modsim_robotics.core.scene import SceneSpec
from modsim_robotics.robot_packs import LoadedRobotPack, RobotPack
from modsim_robotics.robot_packs.schema import JointType
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV


@pytest.fixture
def adapter(monkeypatch: pytest.MonkeyPatch) -> IsaacSimBackendAdapter:
    application = IsaacSimApplication()
    monkeypatch.setattr(application, "require_running", lambda: None)
    return IsaacSimBackendAdapter(application)


def _with_module(pack: RobotPack, **updates: Any) -> RobotPack:
    module = pack.hardware_catalog.module_types["smores_ep"].model_copy(update=updates)
    catalog = pack.hardware_catalog.model_copy(update={"module_types": {module.id: module}})
    return pack.model_copy(update={"hardware_catalog": catalog})


def test_smores_preparation_preserves_all_mechanical_links_and_joints(
    adapter: IsaacSimBackendAdapter, smores_loaded_pack: LoadedRobotPack
) -> None:
    loaded = smores_loaded_pack
    scene = SceneSpec.grid("smores_ep", 2, spacing_m=0.3)
    prepared = adapter._prepare_assets(loaded.pack, scene, loaded.root)  # pyright: ignore[reportPrivateUsage]
    assert len(prepared) == 2
    mapping = loaded.pack.backend_mappings["urdf"].module_types["smores_ep"]
    for placement, source, links, joints in prepared:
        assert placement in scene.placements
        assert source == loaded.root / "assets/urdf/smores_ep.urdf"
        assert links == mapping.link_map
        assert joints == mapping.joint_map
        assert len(links) == 5
        assert len(joints) == 4
        assert links["base_link"] == "base_link"


@pytest.mark.parametrize("joint_type", [JointType.PRISMATIC, JointType.PLANAR, JointType.FLOATING])
def test_unsupported_mechanical_joint_types_are_refused_before_native_loading(
    adapter: IsaacSimBackendAdapter, smores_loaded_pack: LoadedRobotPack, joint_type: JointType
) -> None:
    loaded = smores_loaded_pack
    joints = list(loaded.pack.hardware_catalog.module_types["smores_ep"].joints)
    joints[0] = joints[0].model_copy(update={"type": joint_type})
    pack = _with_module(loaded.pack, joints=tuple(joints))
    with pytest.raises(BackendError, match="fixed, revolute, and continuous"):
        adapter.load(pack, SceneSpec.grid("smores_ep", 1, spacing_m=0.3), root=loaded.root)


def test_the_semantic_module_root_must_be_the_actual_urdf_tree_root(
    adapter: IsaacSimBackendAdapter, smores_loaded_pack: LoadedRobotPack
) -> None:
    loaded = smores_loaded_pack
    pack = _with_module(loaded.pack, root_link="left_wheel_1")
    with pytest.raises(BackendError, match="single tree rooted at the module root"):
        adapter.load(pack, SceneSpec.grid("smores_ep", 1, spacing_m=0.3), root=loaded.root)


@pytest.fixture
def mechanical_copy(tmp_path: Path, smores_loaded_pack: LoadedRobotPack) -> Path:
    """Copy only the mechanical XML; preflight does not import or need meshes."""
    relative = Path("assets/urdf/smores_ep.urdf")
    target = tmp_path / relative
    target.parent.mkdir(parents=True)
    shutil.copyfile(smores_loaded_pack.root / relative, target)
    return tmp_path


@pytest.mark.parametrize("damage", ["parent", "child", "joint_name", "link_name"])
def test_mechanical_endpoints_and_names_must_match_the_pack_mapping(
    adapter: IsaacSimBackendAdapter,
    smores_loaded_pack: LoadedRobotPack,
    mechanical_copy: Path,
    damage: str,
) -> None:
    path = mechanical_copy / "assets/urdf/smores_ep.urdf"
    tree = ET.parse(path)
    robot = tree.getroot()
    joint = robot.find("joint")
    assert joint is not None
    if damage in {"parent", "child"}:
        endpoint = joint.find(damage)
        assert endpoint is not None
        endpoint.set("link", "front_wheel_1")
        expected = "joint types and endpoints"
    elif damage == "joint_name":
        joint.set("name", "unknown_joint")
        expected = "mechanical mapping"
    else:
        link = robot.find("link")
        assert link is not None
        link.set("name", "unknown_link")
        expected = "mechanical mapping"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with pytest.raises(BackendError, match=expected):
        adapter.load(
            smores_loaded_pack.pack,
            SceneSpec.grid("smores_ep", 1, spacing_m=0.3),
            root=mechanical_copy,
        )


def test_a_disconnected_joint_cycle_is_not_accepted_as_a_single_rooted_tree(
    adapter: IsaacSimBackendAdapter,
    smores_loaded_pack: LoadedRobotPack,
    mechanical_copy: Path,
) -> None:
    # This invalid graph still has one apparent root and one parent per child;
    # matching names/endpoints alone cannot detect its disconnected cycle.
    replacements = {
        "joint_left_wheel": "right_wheel_1",
        "joint_right_wheel": "left_wheel_1",
    }
    module = smores_loaded_pack.pack.hardware_catalog.module_types["smores_ep"]
    joints = tuple(
        joint.model_copy(update={"parent_link": replacements[joint.id]})
        if joint.id in replacements
        else joint
        for joint in module.joints
    )
    pack = _with_module(smores_loaded_pack.pack, joints=joints)
    path = mechanical_copy / "assets/urdf/smores_ep.urdf"
    tree = ET.parse(path)
    for joint in tree.getroot().findall("joint"):
        parent = replacements.get(joint.get("name", ""))
        if parent is not None:
            endpoint = joint.find("parent")
            assert endpoint is not None
            endpoint.set("link", parent)
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with pytest.raises(BackendError, match="must connect every mapped link"):
        adapter.load(pack, SceneSpec.grid("smores_ep", 1, spacing_m=0.3), root=mechanical_copy)


_NATIVE_SMORES_TEST = r"""
import hashlib
import importlib
import json
import math
import sys
import traceback
from pathlib import Path

pack_root, report_path = map(Path, sys.argv[1:])
sys.argv = [sys.argv[0]]
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication
application = IsaacSimApplication()
session = None

def fingerprint():
    return {p.relative_to(pack_root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in pack_root.rglob('*') if p.is_file()}

def near(actual, expected, tolerance=2e-6):
    assert len(actual) == len(expected)
    assert all(abs(a-b) < tolerance for a,b in zip(actual, expected)), (actual, expected)

def same_pose(actual, expected):
    near(actual.translation, expected.translation)
    assert abs(abs(sum(a*b for a,b in zip(actual.rotation, expected.rotation))) - 1) < 2e-6

def usd_matches_native(snapshot, module_id):
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for name, body in snapshot.link_states[module_id].items():
        prim = stage.GetPrimAtPath(session.handles.bodies[(module_id, name)])
        world = cache.GetLocalToWorldTransform(prim)
        rotation = world.ExtractRotationQuat()
        usd_pose = Transform(
            translation=tuple(world.ExtractTranslation()),
            rotation=(rotation.GetReal(), *rotation.GetImaginary()),
        )
        same_pose(usd_pose, body.pose)

before = fingerprint()
try:
    application.start()
    import numpy as np
    from pxr import Usd, UsdGeom, UsdPhysics
    from modsim_robotics import RobotPackLoader, RuntimeSession
    from modsim_robotics.core.scene import SceneSpec
    from modsim_robotics.core.transforms import Transform, vec_add
    from modsim_robotics.robot_packs.schema import ControlMode
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

    loaded = RobotPackLoader().load(pack_root)
    module = loaded.pack.hardware_catalog.module_types['smores_ep']
    adapter = IsaacSimBackendAdapter(application, gravity=(0,0,0), timestep_s=1/240)
    scene = SceneSpec.grid('smores_ep', 2, spacing_m=0.5, origin=(0,0,1))
    session = RuntimeSession.create(loaded, scene, adapter)
    ids = scene.instance_ids
    assert len(session.handles.bodies) == 10
    assert len(session.handles.joints) == 8
    assert len(adapter._articulations) == 2
    assert all(v.count == 1 and v.max_links == 5 and v.max_dofs == 4
               for v in adapter._articulations.values())
    assert all(not v.get_metatype(0).fixed_base for v in adapter._articulations.values())
    assert session.world.time_s == adapter.snapshot().time_s == 0
    assert len(session.world.connectors) == 8
    assert all(c.resolved for c in session.world.connectors.values())
    assert adapter.capabilities().supports_joint_commands
    assert adapter.capabilities().supported_joint_control_modes == {ControlMode.EFFORT}
    stage = importlib.import_module('omni.usd').get_context().get_stage()
    for path in session.handles.joints.values():
        joint = stage.GetPrimAtPath(path)
        assert joint.IsA(UsdPhysics.RevoluteJoint)
        drive = UsdPhysics.DriveAPI(joint, 'angular')
        if drive:
            assert not drive.GetStiffnessAttr().Get()
            assert not drive.GetDampingAttr().Get()
    initial = adapter.snapshot()
    assert all(len(joints) == 4 for joints in initial.joint_states.values())
    assert all(s.position == s.velocity == s.effort == 0
               for joints in initial.joint_states.values() for s in joints.values())

    # Root initialization must move every native link without a warmup step.
    root_id = ids[0]
    root_before = initial.link_states[root_id][module.root_link].pose
    desired = Transform.from_rpy((0.1,0.2,1), (0,0,math.pi/2))
    relative_links = {name: root_before.inverse().compose(body.pose)
                      for name, body in initial.link_states[root_id].items()}
    adapter.set_module_pose(root_id, desired)
    placed = adapter.snapshot()
    assert placed.time_s == 0
    for name, relative in relative_links.items():
        same_pose(placed.link_states[root_id][name].pose, desired.compose(relative))
    # A paused viewer and a joint created in this same pass consume USD;
    # it must already match native tensor poses before another step.
    usd_matches_native(placed, root_id)
    assert adapter.snapshot().time_s == 0
    velocity = (0.02,-0.01,0.005)
    for module_id in ids:
        adapter.set_module_twist(module_id, linear_m_s=velocity)
    initialized = adapter.snapshot()
    assert initialized.time_s == 0
    for links in initialized.link_states.values():
        for body in links.values():
            near(body.linear_velocity_m_s, velocity)
            near(body.angular_velocity_rad_s, (0,0,0))
    session.world.ingest(initialized)
    for _ in range(3):
        application.update()
    assert adapter.snapshot().time_s == 0

    # Physics owns the translation of all links; no motors or root pose writes.
    session.step(0.1, process_connectors=False)
    coasted = adapter.snapshot()
    assert abs(coasted.time_s - 0.1) < 1e-12
    for module_id, links in initialized.link_states.items():
        for name, body in links.items():
            measured = coasted.link_states[module_id][name]
            expected = vec_add(body.pose.translation, tuple(v*0.1 for v in velocity))
            near(measured.pose.translation, expected)
            near(measured.linear_velocity_m_s, velocity)
    assert all(c.resolved for c in session.world.connectors.values())

    # Test setup injects a passive native DOF velocity; it is not a public motor API.
    articulation = adapter._articulations[root_id]
    dof_index = articulation.get_metatype(0).dof_names.index('joint_pan')
    rates = np.zeros((1, articulation.max_dofs), dtype=np.float32)
    rates[0, dof_index] = 0.5
    articulation.set_dof_velocities(rates, np.array([0], dtype=np.uint32))
    assert abs(adapter.snapshot().joint_states[root_id]['joint_pan'].velocity - 0.5) < 1e-6
    session.step(0.1, process_connectors=False)
    passive = adapter.snapshot().joint_states[root_id]['joint_pan']
    assert 0.01 < abs(passive.position) < 0.1, passive
    assert passive.effort == 0
    # Mirror a later pose change with a nonzero internal angle, preserving the
    # measured joint positions while clearing root/internal velocities.
    before_move = adapter.snapshot()
    later_pose = Transform.from_rpy((0.3,0.4,1), (0,0,-0.4))
    adapter.set_module_pose(root_id, later_pose)
    moved = adapter.snapshot()
    assert moved.time_s == before_move.time_s
    same_pose(moved.link_states[root_id][module.root_link].pose, later_pose)
    for name, joint in before_move.joint_states[root_id].items():
        assert abs(moved.joint_states[root_id][name].position - joint.position) < 1e-6
        assert abs(moved.joint_states[root_id][name].velocity) < 1e-6
    for body in moved.link_states[root_id].values():
        near(body.linear_velocity_m_s, (0,0,0))
        near(body.angular_velocity_rad_s, (0,0,0))
    usd_matches_native(moved, root_id)
    assert fingerprint() == before, 'Isaac modified the source Robot Pack'
    session.shutdown()
    session = None
    assert not stage.GetPrimAtPath('/World/ModSim')
    assert fingerprint() == before
    report_path.write_text(json.dumps({
        'verified': True, 'bodies': 10, 'joints': 8, 'connectors': 8,
        'passive_pan_position_rad': passive.position,
    }), encoding='utf-8')
except BaseException:
    traceback.print_exc()
finally:
    if session is not None:
        session.shutdown()
    application.close()
"""


@pytest.mark.isaacsim
def test_real_smores_articulations_and_passive_joint_readback(
    smores_pack_dir: Path, tmp_path: Path
) -> None:
    interpreter = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not interpreter:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to run the articulated Isaac test")
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
    environment["PYTHONNOUSERSITE"] = "1"
    environment["PYTHONUNBUFFERED"] = "1"
    report = tmp_path / "completed.json"
    native_log = tmp_path / "native.log"
    with native_log.open("w", encoding="utf-8") as output:
        child = subprocess.run(
            [
                interpreter,
                "-c",
                textwrap.dedent(_NATIVE_SMORES_TEST),
                str(smores_pack_dir),
                str(report),
            ],
            cwd=tmp_path,
            env=environment,
            stdout=output,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            timeout=300,
            check=False,
        )
    diagnostics = native_log.read_text(encoding="utf-8", errors="replace")[-8000:]
    assert child.returncode == 0, diagnostics
    assert report.is_file(), diagnostics
    result = json.loads(report.read_text(encoding="utf-8"))
    assert result["verified"] is True
    assert (result["bodies"], result["joints"], result["connectors"]) == (10, 8, 8)
    assert 0.01 < abs(result["passive_pan_position_rad"]) < 0.1
