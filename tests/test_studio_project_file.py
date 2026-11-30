"""Portable project metadata, staged edits, and atomic named-run persistence."""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import sys
from dataclasses import FrozenInstanceError, fields, replace
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from modsim_robotics.runtime.inspector_runner import RuntimeInspectorConfig
from modsim_robotics.user_data import (
    initialize_user_home,
    install_robot_pack,
    prepare_robot_pack_library,
)
from modsim_robotics_studio.project_file import (
    PROJECT_FILE_NAME,
    ProjectFileError,
    ProjectSettings,
    RunSettings,
    StudioProjectFile,
)


def _config(path: Path, **updates: Any) -> RuntimeInspectorConfig:
    return replace(RuntimeInspectorConfig(pack_path=path, backend="mock"), **updates)


def _write_yaml(path: Path, value: object) -> None:
    with path.open("w") as stream:
        YAML(typ="safe").dump(value, stream)  # pyright: ignore[reportUnknownMemberType]


def test_empty_project_has_no_implicit_pack_and_stages_immutable_edits(tmp_path: Path) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Workbench")
    assert project.path == project.root / PROJECT_FILE_NAME
    assert project.name == "Workbench"
    assert not project.dirty
    assert not project.robot_packs and not project.runs and project.default_run is None
    assert all((project.root / name).is_dir() for name in ("runs", "scripts", "results"))
    assert not (project.root / "robot_packs").exists()
    assert (project.root / ".gitignore").read_text() == "results/\n"
    edited = project.with_name("Renamed")
    assert edited.dirty and project.name == "Workbench"
    assert StudioProjectFile.open(project.root).name == "Workbench"
    saved = edited.save()
    assert not saved.dirty and edited.dirty
    assert StudioProjectFile.open(saved.path).name == "Renamed"
    with pytest.raises(FrozenInstanceError):
        project.dirty = True  # type: ignore[misc]
    with pytest.raises(TypeError):
        project.runs["unsafe"] = "runs/unsafe.yaml"  # type: ignore[index]


def test_project_interpreter_is_staged_and_persisted_without_expansion_or_home_setup(
    tmp_path: Path,
) -> None:
    home = tmp_path / "not-initialized-home"
    project = StudioProjectFile.create(tmp_path / "work", "Study", home=home)
    assert project.settings == ProjectSettings() and project.settings.isaacsim_python is None
    before = project.path.read_bytes()
    edited = project.with_isaacsim_python("  ~/missing-isaac/python.sh  ")
    assert edited.dirty and not project.dirty
    assert edited.settings.isaacsim_python == "~/missing-isaac/python.sh"
    assert project.settings.isaacsim_python is None and project.path.read_bytes() == before
    saved = edited.save()
    assert not saved.dirty and edited.dirty
    reopened = StudioProjectFile.open(saved.path, home=home)
    assert reopened.settings.isaacsim_python == "~/missing-isaac/python.sh"
    assert not home.exists()
    assert "~/missing-isaac/python.sh" in saved.path.read_text()
    with pytest.raises(ValueError, match="frozen"):
        reopened.settings.isaacsim_python = "another"  # type: ignore[misc]


@pytest.mark.parametrize("value", [None, "", "   "])
def test_project_interpreter_can_be_cleared_without_touching_run_settings(
    tmp_path: Path, example_pack_dir: Path, value: str | None
) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Study", example_pack_dir)
    project = (
        project.save_run("default", _config(example_pack_dir))
        .with_isaacsim_python("/unavailable/isaac/python.sh")
        .save()
    )
    run_path = project.root / project.runs["default"]
    run_before = run_path.read_bytes()
    cleared = project.with_isaacsim_python(value)
    assert cleared.settings.isaacsim_python is None
    assert project.settings.isaacsim_python == "/unavailable/isaac/python.sh"
    reopened = StudioProjectFile.open(cleared.save().path)
    assert reopened.settings.isaacsim_python is None
    assert run_path.read_bytes() == run_before
    assert "isaacsim_python" not in run_path.read_text()


def test_old_project_without_settings_uses_defaults_without_rewriting_or_setup(
    tmp_path: Path,
) -> None:
    manifest = tmp_path / PROJECT_FILE_NAME
    original = "schema_version: '0.1'\nname: Existing\n"
    manifest.write_text(original)
    home = tmp_path / "missing-home"
    project = StudioProjectFile.open(manifest, home=home)
    assert project.settings.isaacsim_python is None and not project.dirty
    assert project.save() is project
    assert manifest.read_text() == original and not home.exists()


@pytest.mark.parametrize(
    "settings",
    [
        None,
        [],
        {"unknown": "value"},
        {"isaacsim_python": True},
        {"isaacsim_python": 42},
        {"isaacsim_python": ["python"]},
        {"isaacsim_python": "python\nsh"},
        {"isaacsim_python": "\tpython"},
        {"isaacsim_python": "python\x7f"},
        {"isaacsim_python": "python\u0080sh"},
    ],
)
def test_project_settings_reject_malformed_values_without_rewriting(
    tmp_path: Path, settings: object
) -> None:
    manifest = tmp_path / PROJECT_FILE_NAME
    _write_yaml(manifest, {"schema_version": "0.1", "name": "Invalid", "settings": settings})
    before = manifest.read_bytes()
    with pytest.raises(ProjectFileError):
        StudioProjectFile.open(manifest)
    assert manifest.read_bytes() == before


@pytest.mark.parametrize(
    "value", [False, 2, Path("python"), "python\x00", "python\r", "python\u0085sh"]
)
def test_invalid_project_interpreter_edit_preserves_the_original_snapshot(
    tmp_path: Path, value: Any
) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Study")
    before = project.path.read_bytes()
    with pytest.raises(ProjectFileError):
        project.with_isaacsim_python(value)
    assert project.settings.isaacsim_python is None and not project.dirty
    assert project.path.read_bytes() == before


def test_named_run_round_trip_preserves_si_and_does_not_touch_pack(
    tmp_path: Path,
    example_pack_dir: Path,
) -> None:
    before = {path: path.read_bytes() for path in example_pack_dir.rglob("*") if path.is_file()}
    project = StudioProjectFile.create(tmp_path / "work", "Experiment", example_pack_dir)
    reference = next(iter(project.robot_packs))
    config = _config(
        example_pack_dir,
        orientation_rad=math.pi / 7,
        dt_s=0.001,
        duration_s=12.75,
        view_id="module_topology",
        gravity=False,
    )
    staged = project.save_run("check", config, name="Checking docking")
    assert staged.dirty and staged.default_run == "check" and not project.runs
    assert not (project.root / "runs/check.yaml").exists()
    assert staged.load_run("check").robot_pack == reference
    saved = staged.save()
    opened = StudioProjectFile.open(saved.root)
    run = opened.load_run("check")
    assert run.name == "Checking docking"
    assert run.to_runtime_config(opened.resolve_pack(reference)) == config
    assert run.settings.orientation_rad == math.pi / 7
    assert run.settings.view_id == "module_topology"
    serialized = (saved.root / "runs/check.yaml").read_text()
    assert "pack_path" not in serialized and str(example_pack_dir) not in serialized
    assert before == {
        path: path.read_bytes() for path in example_pack_dir.rglob("*") if path.is_file()
    }


def test_relative_pack_and_script_relocate_with_project_without_script_execution(
    tmp_path: Path,
    example_pack_dir: Path,
) -> None:
    root = tmp_path / "original"
    pack = root / "robot_packs/cube"
    pack.parent.mkdir(parents=True)
    shutil.copytree(example_pack_dir, pack)
    project = StudioProjectFile.create(root, "Portable", pack)
    script = root / "scripts/control.py"
    script.write_text("raise RuntimeError('opening must not execute me')\n")
    project = project.save_run("custom", _config(pack), script=script).save()
    moved = tmp_path / "moved"
    shutil.move(str(root), moved)
    opened = StudioProjectFile.open(moved)
    reference = next(iter(opened.robot_packs))
    assert opened.resolve_pack(reference) == moved / "robot_packs/cube"
    assert opened.load_run("custom").script == "scripts/control.py"
    assert opened.script_paths == (moved / "scripts/control.py",)
    assert opened.resolve_script("scripts/control.py") == moved / "scripts/control.py"


def test_selector_resolution_uses_local_home_without_serializing_it(tmp_path: Path) -> None:
    home = tmp_path / "machine-home"
    installed = initialize_user_home(home=home)
    project = StudioProjectFile.create(tmp_path / "work", "Library", home=home)
    project = project.add_pack(selector="generic_cube@0.1.0", ref="cube").save()
    assert project.resolve_pack("cube") == installed.starter_pack
    assert str(home) not in project.path.read_text()
    assert (
        StudioProjectFile.open(project.path, home=home).resolve_pack("cube")
        == installed.starter_pack
    )


def test_exact_library_reference_survives_relocating_both_project_and_home(
    tmp_path: Path,
    example_pack_dir: Path,
) -> None:
    home = tmp_path / "first_home"
    installed = install_robot_pack(example_pack_dir, home)
    project = StudioProjectFile.create(tmp_path / "work", "Library references", home=home)
    project = project.add_library_pack(installed.path, ref="cube")
    project = project.save_run("check", _config(installed.path)).save()
    assert project.robot_packs["cube"].library_path == "local/generic_cube/0.1.0"
    assert project.resolve_pack("cube") == installed.path
    assert str(home) not in project.path.read_text()
    moved_home = Path(shutil.move(str(home), tmp_path / "moved_home"))
    moved_project = Path(shutil.move(str(project.root), tmp_path / "moved_project"))
    opened = StudioProjectFile.open(moved_project, home=moved_home)
    assert opened.resolve_pack("cube") == moved_home / "robot_packs/local/generic_cube/0.1.0"
    assert opened.load_run("check").robot_pack == "cube"


def test_exact_library_references_do_not_depend_on_global_identity_uniqueness(
    tmp_path: Path,
    example_pack_dir: Path,
) -> None:
    home = tmp_path / "home"
    library = prepare_robot_pack_library(home)
    first = Path(shutil.copytree(example_pack_dir, library / "vendor_one/cube"))
    second = Path(shutil.copytree(example_pack_dir, library / "vendor_two/cube"))
    project = StudioProjectFile.create(tmp_path / "work", "Two versions", home=home)
    project = (
        project.add_library_pack(first, ref="first").add_library_pack(second, ref="second").save()
    )
    opened = StudioProjectFile.open(project.path, home=home)
    assert opened.resolve_pack("first") == first and opened.resolve_pack("second") == second


@pytest.mark.parametrize("relative", ["../outside", "/machine/pack", "local/../../outside"])
def test_library_relative_reference_cannot_escape_configured_storage(
    tmp_path: Path,
    relative: str,
) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Safe", home=tmp_path / "home")
    with pytest.raises(ProjectFileError):
        project.add_pack(library_path=relative)


def test_library_association_rejects_external_paths_and_symlinked_packs(tmp_path: Path) -> None:
    home = tmp_path / "home"
    library = prepare_robot_pack_library(home)
    project = StudioProjectFile.create(tmp_path / "work", "Safe", home=home)
    outside = tmp_path / "outside"
    outside.mkdir()
    with pytest.raises(ProjectFileError, match="inside the configured"):
        project.add_library_pack(outside)
    (library / "linked").symlink_to(outside, target_is_directory=True)
    with pytest.raises(ProjectFileError, match="symlink"):
        project.add_pack(library_path="linked")


def test_existing_project_local_pack_folders_are_not_removed_or_rewritten(tmp_path: Path) -> None:
    root = tmp_path / "work"
    existing = root / "robot_packs/keep.txt"
    existing.parent.mkdir(parents=True)
    existing.write_text("existing legacy content")
    StudioProjectFile.create(root, "Preserve old folders")
    assert existing.read_text() == "existing legacy content"


@pytest.mark.parametrize(
    "document",
    [
        "!!python/object/apply:os.system ['echo unsafe']",
        "name: Missing version\n",
        "schema_version: '9.0'\nname: Invalid\n",
        "schema_version: '0.1'\nname: First\nname: Duplicate\n",
        "schema_version: '0.1'\nname: Invalid\nextra: true\n",
        "schema_version: '0.1'\nname: Invalid\ndefault_run: missing\n",
        "schema_version: '0.1'\nname: Invalid\nruns: {bad: ../outside.yaml}\n",
        "schema_version: '0.1'\nname: Invalid\nrobot_packs: {bad: {path: /machine/path}}\n",
        "schema_version: '0.1'\nname: Invalid\nrobot_packs: {bad: {path: pack, selector: cube}}\n",
    ],
)
def test_malformed_or_unsafe_manifests_are_rejected(tmp_path: Path, document: str) -> None:
    path = tmp_path / PROJECT_FILE_NAME
    path.write_text(document)
    with pytest.raises(ProjectFileError):
        StudioProjectFile.open(path)


@pytest.mark.parametrize("alias", ["runs/./one.yaml", "runs//one.yaml"])
def test_named_runs_cannot_alias_the_same_document_through_path_normalization(
    tmp_path: Path,
    alias: str,
) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Distinct runs").add_pack(
        tmp_path / "cube"
    )
    project = project.save_run("one", _config(tmp_path)).save()
    original = (project.root / "runs/one.yaml").read_bytes()
    _write_yaml(
        project.path,
        {
            "schema_version": "0.1",
            "name": project.name,
            "robot_packs": {
                reference: ref.model_dump(mode="python")
                for reference, ref in project.robot_packs.items()
            },
            "default_run": "one",
            "runs": {"one": "runs/one.yaml", "two": alias},
        },
    )

    with pytest.raises(ProjectFileError, match="each named run must use its own document"):
        StudioProjectFile.open(project.path)

    assert (project.root / "runs/one.yaml").read_bytes() == original


@pytest.mark.parametrize(
    "settings",
    [
        {"gravity": "false"},
        {"ground": 1},
        {"viewer_enabled": "yes"},
        {"dt_s": 0.0},
        {"duration_s": math.inf},
        {"orientation_rad": math.nan},
        {"approach_m_s": True},
        {"backend": 123},
        {"demo": "missing_demo"},
        {"pack_path": "/machine/pack"},
        {"isaacsim_python": "/machine/python"},
        {"script_path": "/machine/control.py"},
    ],
)
def test_run_yaml_is_typed_finite_and_rejects_machine_paths(
    tmp_path: Path,
    settings: dict[str, object],
) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Strict").add_pack(tmp_path / "cube")
    project = project.save_run("run", _config(tmp_path)).save()
    _write_yaml(
        project.root / "runs/run.yaml",
        {
            "name": "Invalid",
            "robot_pack": next(iter(project.robot_packs)),
            "settings": settings,
        },
    )
    with pytest.raises(ProjectFileError):
        StudioProjectFile.open(project.root)


@pytest.mark.parametrize(
    "script",
    [
        "../outside.py",
        "/tmp/outside.py",
        "scripts/../../outside.py",
        "runs/control.py",
        "scripts\\control.py",
    ],
)
def test_script_references_cannot_escape_project(tmp_path: Path, script: str) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Safe").add_pack(tmp_path / "cube")
    with pytest.raises(ProjectFileError):
        project.save_run("unsafe", _config(tmp_path), script=script)


def test_script_symlink_escape_is_refused_without_importing_it(tmp_path: Path) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Safe")
    outside = tmp_path / "outside.py"
    outside.write_text("raise AssertionError('must not execute')\n")
    (project.root / "scripts/linked.py").symlink_to(outside)
    with pytest.raises(ProjectFileError, match="symlink"):
        project.resolve_script("scripts/linked.py")
    with pytest.raises(ProjectFileError, match="symlink"):
        _ = project.script_paths


def test_delete_and_resave_run_are_staged_until_explicit_save(tmp_path: Path) -> None:
    project = StudioProjectFile.create(tmp_path / "work", "Runs").add_pack(tmp_path / "cube")
    project = project.save_run("one", _config(tmp_path)).save()
    deleted = project.delete_run("one")
    assert deleted.dirty and not deleted.runs and deleted.default_run is None
    assert StudioProjectFile.open(project.root).default_run == "one"
    revived = deleted.save_run("one", _config(tmp_path, duration_s=9.0)).save()
    assert revived.load_run("one").settings.duration_s == 9.0
    assert StudioProjectFile.open(project.root).load_run("one").settings.duration_s == 9.0
    cleared = revived.delete_run("one").save()
    assert not (project.root / "runs/one.yaml").exists()
    assert not StudioProjectFile.open(cleared.root).runs


@pytest.mark.parametrize("failure", ["manifest", "second_run"])
def test_failed_write_rolls_back_existing_runs_and_retains_dirty_state(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    failure: str,
) -> None:
    from modsim_robotics_studio import project_file

    project = StudioProjectFile.create(tmp_path / "work", "Atomic").add_pack(tmp_path / "cube")
    project = project.save_run("one", _config(tmp_path)).save_run("two", _config(tmp_path)).save()
    original_run = (project.root / "runs/one.yaml").read_bytes()
    original_second = (project.root / "runs/two.yaml").read_bytes()
    original_manifest = project.path.read_bytes()
    staged = (
        project.save_run("one", _config(tmp_path, duration_s=13.0))
        .save_run("two", _config(tmp_path, duration_s=17.0))
        .with_name("Changed")
    )
    original_replace = os.replace
    failed_path = project.path if failure == "manifest" else project.root / "runs/two.yaml"

    def fail_manifest(source: str | Path, destination: str | Path) -> None:
        if Path(destination) == failed_path:
            raise OSError("injected manifest failure")
        original_replace(source, destination)

    monkeypatch.setattr(project_file.os, "replace", fail_manifest)
    with pytest.raises(OSError, match="injected manifest failure"):
        staged.save()
    assert staged.dirty and staged.load_run("one").settings.duration_s == 13.0
    assert not project.dirty
    assert (project.root / "runs/one.yaml").read_bytes() == original_run
    assert (project.root / "runs/two.yaml").read_bytes() == original_second
    assert project.path.read_bytes() == original_manifest
    assert not tuple(project.root.rglob("*.tmp"))


def test_runtime_setting_coverage_tracks_the_typed_config_without_machine_paths() -> None:
    allowed = {item.name for item in fields(RuntimeInspectorConfig)} - {"pack_path", "script_path"}
    assert set(RunSettings.model_fields) == allowed


def test_project_import_does_not_load_desktop_or_simulator_libraries() -> None:
    child = subprocess.run(
        [
            sys.executable,
            "-c",
            "import json,sys; import modsim_robotics_studio.project_file; "
            "print(json.dumps(sorted(n for n in sys.modules if n.split('.')[0] in "
            "{'PySide6','vtk','pyvista','mujoco','isaacsim','omni','pxr'})))",
        ],
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    assert child.returncode == 0, child.stderr
    assert json.loads(child.stdout) == []
