"""Prepare narrowly normalized FreeSN import copies without modifying Robot Packs."""

from __future__ import annotations

import hashlib
import math
import xml.etree.ElementTree as ET
from collections.abc import Collection
from contextlib import suppress
from pathlib import Path

from modsim_robotics.backends.base import BackendError

_FREESN_ROOTS = {"freesn_node": "node_shell", "freesn_strut": "strut_body"}
_WRAPPER_LINK = "root"
_WRAPPER_JOINT = "fixed_node_to_root_joint"


def prepare_urdf_asset(
    source: Path,
    *,
    pack_root: Path,
    expected_root: str,
    expected_links: Collection[str],
    expected_joints: Collection[str],
    directory: Path,
) -> Path:
    """Stage the documented identity FreeSN wrapper removal when required.

    Already mapped URDFs are returned unchanged. The only accepted mismatch is
    FreeSN's empty ``root`` and its identity fixed joint to the semantic root.
    Every retained joint, inertia, visual, and collision element is preserved;
    staged mesh references become absolute regular files inside the Robot Pack.
    This helper does not replace the adapter's mechanical-tree validation.

    Args:
        source: Original URDF, a regular file inside pack_root without symlinks.
        pack_root: Existing Robot Pack directory; no files in it are written.
        expected_root: Native link mapped from the semantic module root.
        expected_links: Complete set of native links required by the mapping.
        expected_joints: Complete set of native joints required by the mapping.
        directory: Caller-owned temporary directory outside pack_root. It is
            created only when normalization succeeds and must remain alive until
            native import finishes. Repeated identical inputs reuse their copy.

    Returns:
        Original absolute source path, or a content-addressed temporary URDF.

    Raises:
        BackendError: Input, wrapper, mapping, mesh reference, or temporary output
            is unsafe or unsupported, or a file cannot be read or written.
    """
    try:
        root = pack_root.absolute()
        if root.is_symlink() or not root.is_dir():
            raise BackendError("The Robot Pack must be a regular directory without symlinks.")
        root = root.resolve(strict=True)
        source = _safe_pack_file(source.absolute(), root)
        tree = ET.parse(source)
        robot = tree.getroot()
        if robot.tag != "robot":
            raise BackendError("Isaac assets must contain a URDF robot element.")
        links, joints = robot.findall("link"), robot.findall("joint")
        if _matches(links, expected_links) and _matches(joints, expected_joints):
            return source
        if _FREESN_ROOTS.get(robot.get("name", "")) != expected_root:
            raise BackendError("URDF links and joints do not match the mechanical mapping.")
        wrapper = next((link for link in links if link.get("name") == _WRAPPER_LINK), None)
        bridge = next((joint for joint in joints if joint.get("name") == _WRAPPER_JOINT), None)
        if (
            wrapper is None
            or wrapper.attrib != {"name": _WRAPPER_LINK}
            or len(wrapper)
            or (wrapper.text or "").strip()
            or bridge is None
            or not _identity_bridge(bridge, expected_root)
            or any(element.tag not in {"link", "joint", "material"} for element in robot)
            or any(
                endpoint.get("link") == _WRAPPER_LINK
                for joint in joints
                if joint is not bridge
                for endpoint in (*joint.findall("parent"), *joint.findall("child"))
            )
            or not _matches([link for link in links if link is not wrapper], expected_links)
            or not _matches([joint for joint in joints if joint is not bridge], expected_joints)
        ):
            raise BackendError(
                "FreeSN normalization requires only an empty root and its identity fixed joint "
                "to the mapped module root; all remaining links and joints must match."
            )
        robot.remove(wrapper)
        robot.remove(bridge)
        for mesh in robot.iter("mesh"):
            filename = mesh.get("filename")
            if not filename or ":" in filename or "\\" in filename:
                raise BackendError("Staged URDF meshes require local in-pack file references.")
            raw = Path(filename)
            candidate = raw if raw.is_absolute() else source.parent / raw
            mesh.set("filename", _safe_pack_file(candidate, root).as_posix())
        output = directory.absolute()
        if output.is_relative_to(root) or output.resolve().is_relative_to(root):
            raise BackendError("Temporary URDF copies must be outside the source Robot Pack.")
        if any(path.is_symlink() for path in (output, *output.parents)):
            raise BackendError("Temporary URDF directories must not traverse symlinks.")
        payload = ET.tostring(robot, encoding="utf-8", xml_declaration=True)
        digest = hashlib.sha256(payload).hexdigest()[:20]
        target = output / f"{source.stem}-{digest}.urdf"
        output.mkdir(parents=True, exist_ok=True)
        if target.is_symlink():
            raise BackendError("Temporary URDF copies must not be symbolic links.")
        if target.exists():
            if not target.is_file() or target.read_bytes() != payload:
                raise BackendError("A different file occupies the temporary URDF location.")
            return target
        created = False
        try:
            with target.open("xb") as stream:
                created = True
                stream.write(payload)
        except OSError:
            if created:
                with suppress(OSError):
                    target.unlink(missing_ok=True)
            raise
        return target
    except (OSError, ValueError, ET.ParseError) as error:
        raise BackendError(f"Could not prepare Isaac URDF asset '{source}': {error}") from error


def _matches(elements: list[ET.Element], expected: Collection[str]) -> bool:
    names = [element.get("name") for element in elements]
    return len(names) == len(expected) == len(set(expected)) and set(names) == set(expected)


def _identity_bridge(joint: ET.Element, expected_root: str) -> bool:
    if joint.attrib != {"name": _WRAPPER_JOINT, "type": "fixed"}:
        return False
    if any(child.tag not in {"parent", "child", "origin", "axis"} for child in joint):
        return False
    if any(len(child) or (child.text or "").strip() for child in joint):
        return False
    if any(len(joint.findall(tag)) > 1 for tag in ("parent", "child", "origin", "axis")):
        return False
    parent, child = joint.find("parent"), joint.find("child")
    if (
        parent is None
        or parent.attrib != {"link": _WRAPPER_LINK}
        or child is None
        or child.attrib != {"link": expected_root}
    ):
        return False
    origin = joint.find("origin")
    if origin is not None:
        if set(origin.attrib) - {"xyz", "rpy"}:
            return False
        for field in ("xyz", "rpy"):
            try:
                values = tuple(float(value) for value in origin.get(field, "0 0 0").split())
            except ValueError:
                return False
            if len(values) != 3 or any(not math.isfinite(value) or value != 0 for value in values):
                return False
    return True


def _safe_pack_file(candidate: Path, pack_root: Path) -> Path:
    # Walk before resolving '..', so a symlink followed by '..' cannot be hidden
    # by lexical normalization. Relative FreeSN ../meshes paths remain supported.
    cursor = Path(candidate.anchor)
    for part in candidate.parts[1:]:
        cursor = cursor.parent if part == ".." else cursor / part
        if cursor.is_relative_to(pack_root) and cursor.is_symlink():
            raise BackendError("Isaac URDF assets and meshes must not traverse symlinks.")
    resolved = candidate.resolve(strict=True)
    if not resolved.is_relative_to(pack_root) or not resolved.is_file():
        raise BackendError("Isaac URDF assets and meshes must be regular files inside the pack.")
    return resolved
