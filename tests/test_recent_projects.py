"""Local recent-project history is bounded, non-destructive, and optional."""

from __future__ import annotations

import json
import subprocess
import sys
from dataclasses import FrozenInstanceError
from pathlib import Path

import pytest

from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics_studio import recent_projects
from modsim_robotics_studio.recent_projects import RecentProject, RecentProjectsStore


@pytest.fixture(autouse=True)
def isolated_home_environment(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("MODSIM_PATH", raising=False)
    monkeypatch.delenv("MODSIM_HOME", raising=False)


def _manifest(root: Path) -> Path:
    root.mkdir(parents=True)
    path = root / "project.modsim.yaml"
    # History must not parse project contents, not even for availability.
    path.write_text("This is deliberately not a project YAML document.\n")
    return path


def test_blank_history_read_and_absent_removal_never_initialize_home(tmp_path: Path) -> None:
    home = tmp_path / "not-created"
    store = RecentProjectsStore(home)
    assert store.history_path == home / "recent_projects.json"
    assert store.entries() == ()
    assert store.remove(tmp_path / "missing/project.modsim.yaml")
    assert not home.exists()


def test_explicit_record_round_trips_metadata_without_parsing_projects_or_creating_library(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    project = _manifest(tmp_path / "project")
    original = project.read_bytes()

    def forbidden_load(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("recent history must not load Robot Packs")

    monkeypatch.setattr(RobotPackLoader, "load", forbidden_load)
    home = tmp_path / "home"
    store = RecentProjectsStore(home)
    assert store.record(project, "My experiment")
    assert RecentProjectsStore(home).entries() == (RecentProject(project, "My experiment", True),)
    assert set(path.name for path in home.iterdir()) == {"recent_projects.json"}
    assert project.read_bytes() == original
    assert store.history_path is not None
    payload = json.loads(store.history_path.read_text())
    assert payload == {
        "schema_version": 1,
        "projects": [{"path": str(project), "name": "My experiment"}],
    }


def test_canonical_aliases_deduplicate_and_update_name_and_recency(tmp_path: Path) -> None:
    first, second = _manifest(tmp_path / "first"), _manifest(tmp_path / "second")
    store = RecentProjectsStore(tmp_path / "home")
    assert store.record(first, "First") and store.record(second, "Second")
    alias = tmp_path / "first_alias"
    try:
        alias.symlink_to(first.parent, target_is_directory=True)
    except OSError:
        pytest.skip("Creating symbolic links requires platform privileges")
    assert store.record(alias, "Renamed first")
    assert store.entries() == (
        RecentProject(first, "Renamed first", True),
        RecentProject(second, "Second", True),
    )


def test_history_is_most_recent_first_and_bounded_to_ten(tmp_path: Path) -> None:
    store = RecentProjectsStore(tmp_path / "home")
    projects = [_manifest(tmp_path / f"project_{index}") for index in range(13)]
    for index, path in enumerate(projects):
        assert store.record(path, f"Experiment {index}")
    assert tuple(entry.path for entry in store.entries()) == tuple(reversed(projects[-10:]))
    assert store.record(projects[5], "Experiment five")
    assert store.entries()[0].path == projects[5]
    assert len(store.entries()) == 10


def test_missing_projects_stay_visible_until_removed_without_deleting_other_files(
    tmp_path: Path,
) -> None:
    first, second = _manifest(tmp_path / "first"), _manifest(tmp_path / "second")
    store = RecentProjectsStore(tmp_path / "home")
    assert store.record(first, "First") and store.record(second, "Second")
    first.unlink()
    assert store.history_path is not None
    before = store.history_path.read_bytes()
    assert store.entries() == (
        RecentProject(second, "Second", True),
        RecentProject(first, "First", False),
    )
    assert store.history_path.read_bytes() == before
    assert store.remove(first)
    assert store.entries() == (RecentProject(second, "Second", True),)
    assert first.parent.is_dir() and second.is_file()
    assert store.remove(second)
    assert store.entries() == () and second.is_file()


def test_recording_a_missing_project_does_not_create_history(tmp_path: Path) -> None:
    home = tmp_path / "home"
    store = RecentProjectsStore(home)
    assert not store.record(tmp_path / "missing/project.modsim.yaml", "Missing")
    assert not home.exists()


def test_manifest_alias_cannot_record_an_unrelated_filename(tmp_path: Path) -> None:
    target = tmp_path / "unrelated.yaml"
    target.write_text("unrelated content")
    alias = tmp_path / "project.modsim.yaml"
    alias.symlink_to(target)
    home = tmp_path / "home"
    store = RecentProjectsStore(home)
    assert not store.record(alias, "Unrelated")
    assert not home.exists()
    assert target.read_text() == "unrelated content"


@pytest.mark.parametrize(
    "contents",
    [
        "not JSON",
        "[]",
        '{"schema_version": 2, "projects": []}',
        '{"schema_version": true, "projects": []}',
        '{"schema_version": 1, "projects": {}}',
        '{"schema_version": 1, "projects": [42]}',
        '{"schema_version": 1, "projects": [{"name": "Missing path"}]}',
        '{"schema_version": 1, "projects": [{"name": "Relative", "path": "project.modsim.yaml"}]}',
    ],
)
def test_corrupt_history_is_logged_and_ignored_without_rewriting_it(
    tmp_path: Path,
    contents: str,
    caplog: pytest.LogCaptureFixture,
) -> None:
    store = RecentProjectsStore(tmp_path)
    assert store.history_path is not None
    store.history_path.write_text(contents)
    assert store.entries() == ()
    assert "Cannot read recent-project history" in caplog.text
    assert store.history_path.read_text() == contents


def test_explicit_record_can_recover_from_corrupt_history(tmp_path: Path) -> None:
    store = RecentProjectsStore(tmp_path / "home")
    assert store.history_path is not None
    store.history_path.parent.mkdir()
    store.history_path.write_text("broken history")
    project = _manifest(tmp_path / "project")
    assert store.record(project, "Recovered")
    assert store.entries() == (RecentProject(project, "Recovered", True),)


def test_failed_atomic_replace_preserves_previous_history_and_project_files(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    first, second = _manifest(tmp_path / "first"), _manifest(tmp_path / "second")
    store = RecentProjectsStore(tmp_path / "home")
    assert store.record(first, "First")
    assert store.history_path is not None
    before = store.history_path.read_bytes()

    def fail_replace(_source: Path, _target: Path) -> None:
        raise OSError("injected replace failure")

    monkeypatch.setattr(recent_projects.os, "replace", fail_replace)
    assert not store.record(second, "Second")
    assert store.history_path.read_bytes() == before
    assert "injected replace failure" in caplog.text
    assert list(store.history_path.parent.glob(".recent-projects-*")) == []
    assert first.is_file() and second.is_file()


def test_symlinked_history_is_refused_without_modifying_its_target(tmp_path: Path) -> None:
    target = tmp_path / "outside.json"
    target.write_text("private external content")
    home = tmp_path / "home"
    home.mkdir()
    (home / "recent_projects.json").symlink_to(target)
    store = RecentProjectsStore(home)
    project = _manifest(tmp_path / "project")
    assert store.entries() == ()
    assert not store.record(project, "Experiment")
    assert target.read_text() == "private external content"


def test_history_write_failure_does_not_raise_or_change_the_opened_project(tmp_path: Path) -> None:
    blocked_home = tmp_path / "home"
    blocked_home.write_text("a file occupies the home directory")
    project = _manifest(tmp_path / "project")
    original = project.read_bytes()
    store = RecentProjectsStore(blocked_home)
    assert store.entries() == ()
    assert not store.record(project, "Experiment")
    assert project.read_bytes() == original


def test_history_follows_explicit_home_before_environment(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    project = _manifest(tmp_path / "project")
    current, legacy, explicit = (tmp_path / name for name in ("current", "legacy", "explicit"))
    monkeypatch.setenv("MODSIM_PATH", str(current))
    monkeypatch.setenv("MODSIM_HOME", str(legacy))
    assert RecentProjectsStore().record(project, "Current")
    assert (current / "recent_projects.json").is_file() and not legacy.exists()
    assert RecentProjectsStore(explicit).record(project, "Explicit")
    assert (explicit / "recent_projects.json").is_file()


def test_invalid_home_preference_disables_history_without_blocking_callers(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    monkeypatch.setenv("MODSIM_PATH", "")
    store = RecentProjectsStore()
    assert store.history_path is None and store.entries() == ()
    assert not store.record(_manifest(tmp_path / "project"), "Experiment")
    assert "Cannot resolve recent-project history" in caplog.text


def test_recent_entry_is_immutable_and_service_import_does_not_load_gui_or_simulators(
    tmp_path: Path,
) -> None:
    entry = RecentProject(tmp_path / "project.modsim.yaml", "Missing", False)
    with pytest.raises(FrozenInstanceError):
        entry.name = "Changed"  # type: ignore[misc]
    child = subprocess.run(
        [
            sys.executable,
            "-c",
            "import json,sys; import modsim_robotics_studio.recent_projects; "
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
