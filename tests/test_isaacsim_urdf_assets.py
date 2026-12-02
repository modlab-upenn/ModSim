"""Temporary FreeSN URDF normalization preserves mechanics and source assets."""

from __future__ import annotations

import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from modsim_robotics.backends.base import BackendError
from modsim_robotics.core.transforms import Transform, quat_from_axis_angle, vec_scale
from modsim_robotics.importers.urdf import ImportedRobotAsset, URDFImporter
from modsim_robotics.robot_packs import LoadedRobotPack, RobotPackLoader
from modsim_robotics_backend_isaacsim._urdf_assets import prepare_urdf_asset


@pytest.fixture
def freesn(tmp_path: Path) -> LoadedRobotPack:
    source = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"
    return RobotPackLoader().load(shutil.copytree(source, tmp_path / "pack"))


def _prepare(loaded: LoadedRobotPack, module_id: str, directory: Path) -> Path:
    mapping = loaded.pack.backend_mappings["urdf"].module_types[module_id]
    module = loaded.pack.hardware_catalog.module_types[module_id]
    source = loaded.root / loaded.pack.manifest.assets.urdf[module.asset_ref]
    return prepare_urdf_asset(
        source,
        pack_root=loaded.root,
        expected_root=mapping.link_map[module.root_link],
        expected_links=set(mapping.link_map.values()),
        expected_joints=set(mapping.joint_map.values()),
        directory=directory,
    )


def _poses(asset: ImportedRobotAsset, coordinates: dict[str, float]) -> dict[str, Transform]:
    assert len(asset.root_links) == 1
    result = {asset.root_links[0]: Transform.identity()}
    pending = list(asset.joints)
    while pending:
        ready = next(joint for joint in pending if joint.parent_link in result)
        origin = Transform.from_rpy(ready.origin_xyz_m, ready.origin_rpy_rad)
        value = coordinates.get(ready.name, 0.0)
        if ready.type == "prismatic":
            assert ready.axis is not None
            motion = Transform.from_translation(vec_scale(ready.axis, value))
        elif ready.type in {"continuous", "revolute"}:
            assert ready.axis is not None
            motion = Transform(rotation=quat_from_axis_angle(ready.axis, value))
        else:
            motion = Transform.identity()
        result[ready.child_link] = result[ready.parent_link].compose(origin).compose(motion)
        pending.remove(ready)
    return result


@pytest.mark.parametrize("module_id", ["freesn_node", "freesn_strut"])
def test_actual_freesn_assets_match_semantics_without_changing_kinematics_or_sources(
    freesn: LoadedRobotPack, tmp_path: Path, module_id: str
) -> None:
    before = {path: path.read_bytes() for path in freesn.root.rglob("*") if path.is_file()}
    module = freesn.pack.hardware_catalog.module_types[module_id]
    source = freesn.root / freesn.pack.manifest.assets.urdf[module.asset_ref]
    original = URDFImporter().load(source)
    staged_path = _prepare(freesn, module_id, tmp_path / "temporary")
    staged = URDFImporter().load(staged_path)
    mapping = freesn.pack.backend_mappings["urdf"].module_types[module_id]
    assert staged_path.is_file() and not staged_path.is_relative_to(freesn.root)
    assert staged.root_links == (module.root_link,)
    assert {link.name for link in staged.links} == set(mapping.link_map.values())
    assert {joint.name for joint in staged.joints} == set(mapping.joint_map.values())
    assert staged.joints == tuple(
        joint for joint in original.joints if joint.name != "fixed_node_to_root_joint"
    )
    coordinates = {
        "dof_lift_upper": 0.004,
        "dof_lift_lower": -0.002,
        "dof_wheel_upper_left": 0.4,
        "dof_wheel_lower_right": -0.8,
    }
    original_poses, staged_poses = _poses(original, coordinates), _poses(staged, coordinates)
    for link in staged.links:
        assert staged_poses[link.name].is_close(original_poses[link.name])
        old = original.link(link.name)
        assert link.mass_kg == old.mass_kg
        assert [visual.origin_xyz_m for visual in link.visuals] == [
            visual.origin_xyz_m for visual in old.visuals
        ]
        assert [visual.geometry.resolved_mesh_path for visual in link.visuals] == [
            visual.geometry.resolved_mesh_path for visual in old.visuals
        ]
    for mesh in ET.parse(staged_path).getroot().iter("mesh"):
        resolved = Path(mesh.attrib["filename"])
        assert (
            resolved.is_absolute() and resolved.is_file() and resolved.is_relative_to(freesn.root)
        )
    assert before == {path: path.read_bytes() for path in freesn.root.rglob("*") if path.is_file()}
    assert _prepare(freesn, module_id, tmp_path / "temporary") == staged_path
    assert len(list((tmp_path / "temporary").glob("*.urdf"))) == 1


def test_already_mapped_smores_asset_keeps_its_original_path_without_creating_staging(
    smores_loaded_pack: LoadedRobotPack, tmp_path: Path
) -> None:
    mapping = smores_loaded_pack.pack.backend_mappings["urdf"].module_types["smores_ep"]
    source = smores_loaded_pack.root / "assets/urdf/smores_ep.urdf"
    directory = tmp_path / "not-created"
    assert (
        prepare_urdf_asset(
            source,
            pack_root=smores_loaded_pack.root,
            expected_root="base_link",
            expected_links=set(mapping.link_map.values()),
            expected_joints=set(mapping.joint_map.values()),
            directory=directory,
        )
        == source
    )
    assert not directory.exists()


@pytest.mark.parametrize(
    "change",
    [
        "robot-name",
        "moving-bridge",
        "translated-bridge",
        "rotated-bridge",
        "nonempty-root",
        "unmapped-link",
        "unsupported-tag",
        "wrong-child",
    ],
)
def test_unexpected_wrapper_changes_are_refused_without_dropping_transforms_or_writing(
    freesn: LoadedRobotPack, tmp_path: Path, change: str
) -> None:
    source = freesn.root / "assets/urdf/freesn_node.urdf"
    tree = ET.parse(source)
    robot = tree.getroot()
    bridge = robot.find("./joint[@name='fixed_node_to_root_joint']")
    root = robot.find("./link[@name='root']")
    assert bridge is not None and root is not None
    origin, child = bridge.find("origin"), bridge.find("child")
    assert origin is not None and child is not None
    if change == "robot-name":
        robot.set("name", "unrelated_robot")
    elif change == "moving-bridge":
        bridge.set("type", "revolute")
    elif change == "translated-bridge":
        origin.set("xyz", "0.001 0 0")
    elif change == "rotated-bridge":
        origin.set("rpy", "0 0 0.1")
    elif change == "nonempty-root":
        ET.SubElement(root, "inertial")
    elif change == "unmapped-link":
        ET.SubElement(robot, "link", name="unmapped")
    elif change == "unsupported-tag":
        ET.SubElement(robot, "transmission", name="unsupported")
    else:
        assert change == "wrong-child"
        child.set("link", "wrong")
    tree.write(source)
    before = source.read_bytes()
    output = tmp_path / "not-created"
    with pytest.raises(BackendError):
        _prepare(freesn, "freesn_node", output)
    assert source.read_bytes() == before and not output.exists()


@pytest.mark.parametrize(
    "reference",
    ["../missing.stl", "https://example.com/mesh.stl", "package://pkg/mesh.stl", "/etc/hosts"],
)
def test_unsafe_missing_or_nonlocal_mesh_references_are_refused_before_writing(
    freesn: LoadedRobotPack, tmp_path: Path, reference: str
) -> None:
    source = freesn.root / "assets/urdf/freesn_node.urdf"
    tree = ET.parse(source)
    mesh = tree.getroot().find(".//mesh")
    assert mesh is not None
    mesh.set("filename", reference)
    tree.write(source)
    before = source.read_bytes()
    directory = tmp_path / "not-created"
    with pytest.raises(BackendError):
        _prepare(freesn, "freesn_node", directory)
    assert not directory.exists() and source.read_bytes() == before


def test_symlinked_mesh_is_refused_even_when_its_target_is_inside_the_pack(
    freesn: LoadedRobotPack, tmp_path: Path
) -> None:
    source = freesn.root / "assets/urdf/freesn_node.urdf"
    target = freesn.root / "assets/meshes/freesn_node/meshes/node_shell.stl"
    alias = source.parent / "alias.stl"
    alias.symlink_to(target)
    tree = ET.parse(source)
    mesh = tree.getroot().find(".//mesh")
    assert mesh is not None
    mesh.set("filename", "alias.stl")
    tree.write(source)
    with pytest.raises(BackendError, match="symlinks"):
        _prepare(freesn, "freesn_node", tmp_path / "staging")
    assert not (tmp_path / "staging").exists()


@pytest.mark.parametrize(
    "unsafe", ["source-pack", "symlink-directory", "symlink-target", "occupied-target"]
)
def test_temporary_destination_cannot_overwrite_pack_files_or_follow_symlinks(
    freesn: LoadedRobotPack, tmp_path: Path, unsafe: str
) -> None:
    staging = tmp_path / "staging"
    target = _prepare(freesn, "freesn_node", staging)
    payload = target.read_bytes()
    sentinel = tmp_path / "keep.txt"
    sentinel.write_text("keep")
    if unsafe == "source-pack":
        staging = freesn.root / "temporary"
    elif unsafe == "symlink-directory":
        link = tmp_path / "stage-link"
        link.symlink_to(staging, target_is_directory=True)
        staging = link
    elif unsafe == "symlink-target":
        target.unlink()
        target.symlink_to(sentinel)
    else:
        target.write_text("occupied")
    with pytest.raises(BackendError):
        _prepare(freesn, "freesn_node", staging)
    assert sentinel.read_text() == "keep"
    if unsafe == "occupied-target":
        assert target.read_text() == "occupied"
    elif unsafe not in {"symlink-target"}:
        assert target.read_bytes() == payload
