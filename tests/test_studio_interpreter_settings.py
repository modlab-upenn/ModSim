"""Project Isaac overrides and ModSim defaults stay separate from named runs."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
import sys
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyvistaqt")
pytest.importorskip("pyqtgraph")

from PySide6.QtCore import QCoreApplication, QEvent, QObject, QTimer, Signal
from PySide6.QtWidgets import QApplication, QDialogButtonBox, QMessageBox
from tests.studio_fixtures import ClearingViewportStub as _ViewportStub
from tests.studio_fixtures import application as application
from tests.studio_fixtures import discard_window, isolated_window_settings
from tests.studio_fixtures import edit_project_interpreter as _edit_project_interpreter

from modsim_robotics.runtime import RuntimeInspectorConfig
from modsim_robotics_studio import main_window, runtime_window
from modsim_robotics_studio.project_file import StudioProjectFile
from modsim_robotics_studio.project_settings_dialog import ProjectSettingsDialog
from modsim_robotics_studio.settings_dialog import StudioSettingsDialog
from modsim_robotics_studio.studio_settings import (
    StudioSettings,
    load_studio_settings,
    save_studio_settings,
)


class _IsaacController(QObject):
    frame_ready = Signal(object)
    status_changed = Signal(str)
    playback_changed = Signal(bool)
    failed = Signal(str)
    finished = Signal()

    def __init__(self, parent: QObject) -> None:
        super().__init__(parent)
        self.running = False

    def start(self) -> None:
        self.running = True

    def is_running(self) -> bool:
        return self.running

    def request_interruption(self) -> None:
        self.stop_and_wait()

    def set_paused(self, paused: bool) -> None:
        self.playback_changed.emit(paused)

    def stop_and_wait(self, _timeout_ms: int = 10_000) -> bool:
        if self.running:
            self.running = False
            self.finished.emit()
        return True


@dataclass
class _Harness:
    application: QApplication
    home: Path
    windows: list[main_window.MainWindow] = field(default_factory=list[main_window.MainWindow])
    errors: list[str] = field(default_factory=list[str])
    launches: list[str | Path | None] = field(default_factory=list[str | Path | None])
    answers: list[QMessageBox.StandardButton] = field(
        default_factory=list[QMessageBox.StandardButton]
    )

    def window(self, home: Path | None = None) -> main_window.MainWindow:
        window = main_window.MainWindow(initial_path=None, home=home or self.home)
        self.windows.append(window)
        window.show()
        self.application.processEvents()
        return window


@pytest.fixture
def harness(
    application: QApplication, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> Iterator[_Harness]:
    selected = _Harness(application, tmp_path / "modsim-home")
    monkeypatch.setenv("MODSIM_PATH", str(selected.home))
    monkeypatch.delenv("MODSIM_HOME", raising=False)
    monkeypatch.delenv("MODSIM_ISAACSIM_PYTHON", raising=False)
    isolated_window_settings(monkeypatch, tmp_path / "studio.ini")

    def show_error(_window: main_window.MainWindow, title: str, error: BaseException) -> None:
        selected.errors.append(f"{title}: {error}")

    def question(*_args: object, **_kwargs: object) -> QMessageBox.StandardButton:
        assert selected.answers, "Unexpected unsaved-changes question"
        return selected.answers.pop(0)

    def controller(
        config: RuntimeInspectorConfig,
        parent: QObject,
        *,
        isaacsim_python: str | Path | None = None,
    ) -> _IsaacController:
        assert config.backend == "isaacsim" and not config.viewer_enabled
        selected.launches.append(isaacsim_python)
        return _IsaacController(parent)

    def forbidden_thread(*_args: object, **_kwargs: object) -> None:
        pytest.fail("Isaac must retain its dedicated process even when its viewer is disabled")

    monkeypatch.setattr(main_window, "RobotViewport", _ViewportStub)
    monkeypatch.setattr(main_window.MainWindow, "_show_error", show_error)
    monkeypatch.setattr(main_window.QMessageBox, "question", question)
    monkeypatch.setattr(runtime_window, "RuntimeInspectorProcessController", controller)
    monkeypatch.setattr(runtime_window, "RuntimeInspectorThreadController", forbidden_thread)
    try:
        yield selected
    finally:
        for window in selected.windows:
            assert window.runtime_workspace.stop_and_wait()
            discard_window(window)
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        application.processEvents()


def _executable(path: Path) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.symlink_to(sys.executable)
    return str(path.absolute())


def _project_interpreter(window: main_window.MainWindow) -> str | None:
    return window.project_file.settings.isaacsim_python if window.project_file is not None else None


def _project(root: Path, pack: Path, override: str | None = None) -> StudioProjectFile:
    project = StudioProjectFile.create(root, root.name, pack)
    config = RuntimeInspectorConfig(
        pack,
        backend="isaacsim",
        viewer_enabled=False,
        view_id="module_topology",
        duration_s=0.02,
    )
    return (
        project.save_run("first", config)
        .save_run("second", config)
        .with_default_run("first")
        .with_isaacsim_python(override)
        .save()
    )


@pytest.mark.parametrize("tier", ["project", "default", "environment"])
def test_preflight_and_process_launch_use_the_same_interpreter_precedence_without_sdk_imports(
    harness: _Harness,
    tmp_path: Path,
    copied_pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    tier: str,
) -> None:
    project_python = _executable(tmp_path / "project-sdk" / "bin" / "python")
    default_python = _executable(tmp_path / "default-sdk" / "bin" / "python")
    environment_python = _executable(tmp_path / "environment-sdk" / "bin" / "python")
    monkeypatch.setenv("MODSIM_ISAACSIM_PYTHON", environment_python)
    save_studio_settings(
        StudioSettings(isaacsim_python=default_python if tier != "environment" else None),
        harness.home,
    )
    project = _project(
        tmp_path / "project", copied_pack, project_python if tier == "project" else None
    )
    window = harness.window()
    window.open_project(project.path)
    workspace = window.runtime_workspace
    expected = (
        project_python if tier == "project" else default_python if tier == "default" else None
    )
    assert _project_interpreter(window) == (project_python if tier == "project" else None)
    assert workspace._isaacsim_python_override() == expected
    assert {
        "project": "Project override",
        "default": "ModSim default",
        "environment": "MODSIM_ISAACSIM_PYTHON",
    }[tier] in workspace.isaacsim_python_source.text()
    before = set(sys.modules)
    report = workspace.validate_runtime()
    assert report is not None and report.valid
    workspace.start_button.click()
    assert workspace.inspector is not None and workspace.is_running
    assert harness.launches == [expected]
    assert workspace.stop_and_wait()
    assert os.environ["MODSIM_ISAACSIM_PYTHON"] == environment_python
    assert not any(
        name.startswith(("isaacsim", "omni.", "pxr")) for name in set(sys.modules) - before
    )
    assert not harness.errors


@pytest.mark.parametrize("tier", ["project", "default"])
def test_invalid_higher_priority_interpreter_blocks_preflight_and_start(
    harness: _Harness,
    tmp_path: Path,
    copied_pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    tier: str,
) -> None:
    valid = _executable(tmp_path / "valid" / "python")
    invalid = str(tmp_path / "missing-sdk" / "python")
    monkeypatch.setenv("MODSIM_ISAACSIM_PYTHON", valid)
    save_studio_settings(
        StudioSettings(isaacsim_python=valid if tier == "project" else invalid), harness.home
    )
    project = _project(tmp_path / "project", copied_pack, invalid if tier == "project" else None)
    window = harness.window()
    window.open_project(project.path)
    workspace = window.runtime_workspace
    report = workspace.validate_runtime()
    assert report is not None and not report.valid
    assert any(invalid in issue.message for issue in report.errors)
    workspace.start_button.click()
    assert workspace.inspector is None and not workspace.is_running
    assert not harness.launches


@pytest.mark.parametrize("edit", ["interpreter", "name", "unchanged"])
def test_project_settings_dialog_invalidates_only_changed_interpreter_readiness(
    harness: _Harness, tmp_path: Path, copied_pack: Path, edit: str
) -> None:
    interpreter = _executable(tmp_path / "valid-sdk" / "python")
    project = _project(tmp_path / "project", copied_pack, interpreter)
    window = harness.window()
    window.open_project(project.path)
    window.workspaces.setCurrentIndex(1)
    workspace = window.runtime_workspace
    configuration = workspace.launch_config()
    report = workspace.validate_runtime()
    assert report is not None and report.valid
    previous_report = (
        workspace.readiness_label.text(),
        workspace.readiness_label.property("state"),
        workspace.readiness.toPlainText(),
    )
    missing = str(tmp_path / "new-missing-sdk" / "python")
    seen: list[str] = []

    def edit_dialog() -> None:
        dialog = harness.application.activeModalWidget()
        if not isinstance(dialog, ProjectSettingsDialog):
            return
        seen.append(dialog.windowTitle())
        if edit == "interpreter":
            dialog.isaacsim_python.setText(missing)
        elif edit == "name":
            dialog.name.setText("Renamed after validation")
        apply = dialog.buttons.button(QDialogButtonBox.StandardButton.Apply)
        apply.click()

    timer = QTimer(window)
    timer.setInterval(5)
    timer.timeout.connect(edit_dialog)
    timer.start()
    try:
        window.project_settings_action.trigger()
    finally:
        timer.stop()
        timer.deleteLater()
    assert seen == ["Project settings"]
    assert workspace.launch_config() == configuration
    assert not workspace.has_unsaved_runtime_changes
    if edit == "interpreter":
        assert _project_interpreter(window) == missing
        assert workspace.readiness.toPlainText() == ""
        assert workspace.readiness_label.property("state") == ""
        assert "validate before starting" in workspace.readiness_label.text()
        workspace.start_button.click()
        assert workspace.inspector is None and not harness.launches
        assert missing in workspace.readiness.toPlainText()
    else:
        assert _project_interpreter(window) == interpreter
        assert (
            workspace.readiness_label.text(),
            workspace.readiness_label.property("state"),
            workspace.readiness.toPlainText(),
        ) == previous_report
        assert window.project_file is not None
        assert window.project_file.name == (
            "Renamed after validation" if edit == "name" else project.name
        )
    assert not harness.errors


def test_project_override_persists_across_run_and_backend_switches_without_rewriting_runs(
    harness: _Harness, tmp_path: Path, copied_pack: Path
) -> None:
    project = _project(tmp_path / "project", copied_pack)
    run_files = {path: path.read_bytes() for path in (project.root / "runs").glob("*.yaml")}
    interpreter = _executable(tmp_path / "project-sdk" / "python")
    window = harness.window()
    window.open_project(project.path)
    workspace = window.runtime_workspace
    _edit_project_interpreter(window, f"  {interpreter}  ")
    assert not workspace._run_dirty
    assert window.project_file is not None and window.project_file.dirty
    assert window.project_file.settings.isaacsim_python == interpreter
    assert window.save_project()
    assert not workspace.has_unsaved_runtime_changes
    assert workspace.select_saved_run("second")
    assert workspace.select_saved_run("first")
    assert not workspace.has_unsaved_runtime_changes
    assert _project_interpreter(window) == interpreter
    workspace.backend.setCurrentIndex(workspace.backend.findData("mock"))
    assert workspace._isaacsim_python_override() is None
    workspace.backend.setCurrentIndex(workspace.backend.findData("isaacsim"))
    assert workspace._isaacsim_python_override() == interpreter
    assert _project_interpreter(window) == interpreter
    assert window.project_file is not None
    assert set(window.project_file.runs) == {"first", "second"}
    assert {path: path.read_bytes() for path in run_files} == run_files
    reopened = harness.window()
    reopened.open_project(project.path)
    assert _project_interpreter(reopened) == interpreter
    assert reopened.runtime_workspace._isaacsim_python_override() == interpreter
    assert not reopened.runtime_workspace.has_unsaved_runtime_changes
    assert not harness.errors


def test_project_switch_close_and_new_never_reuse_the_previous_project_override(
    harness: _Harness, tmp_path: Path, copied_pack: Path
) -> None:
    project_python = _executable(tmp_path / "project-sdk" / "python")
    default_python = _executable(tmp_path / "default-sdk" / "python")
    save_studio_settings(StudioSettings(isaacsim_python=default_python), harness.home)
    first = _project(tmp_path / "first", copied_pack, project_python)
    second = _project(tmp_path / "second", copied_pack)
    window = harness.window()
    window.open_project(first.path)
    workspace = window.runtime_workspace
    assert workspace._isaacsim_python_override() == project_python
    window.open_project(second.path)
    assert _project_interpreter(window) is None
    assert workspace._isaacsim_python_override() == default_python
    assert window.close_project()
    assert _project_interpreter(window) is None
    assert project_python not in workspace.isaacsim_python_source.text()
    assert window.create_project(tmp_path / "new", "New project")
    assert window.project_file is not None and window.project_file.settings.isaacsim_python is None
    assert _project_interpreter(window) is None
    assert default_python in workspace.isaacsim_python_source.text()
    assert not harness.errors


def test_cancelled_or_failed_open_preserves_the_pending_project_interpreter(
    harness: _Harness, tmp_path: Path, copied_pack: Path
) -> None:
    first = _project(tmp_path / "first", copied_pack)
    second = _project(tmp_path / "second", copied_pack)
    interpreter = _executable(tmp_path / "project-sdk" / "python")
    window = harness.window()
    window.open_project(first.path)
    workspace = window.runtime_workspace
    _edit_project_interpreter(window, interpreter)
    harness.answers.append(QMessageBox.StandardButton.Cancel)
    window.open_project(second.path)
    assert window.project_file is not None and window.project_file.path == first.path
    assert _project_interpreter(window) == interpreter
    assert window.save_project()
    invalid = tmp_path / "bad" / "project.modsim.yaml"
    invalid.parent.mkdir()
    invalid.write_text("schema_version: invalid\n")
    window.open_project(invalid)
    assert window.project_file is not None and window.project_file.path == first.path
    assert workspace._isaacsim_python_override() == interpreter
    assert len(harness.errors) == 1


def test_default_refresh_and_reset_preserve_clean_run_and_project_override(
    harness: _Harness, tmp_path: Path, copied_pack: Path
) -> None:
    old_default = _executable(tmp_path / "old-default" / "python")
    new_default = _executable(tmp_path / "new-default" / "python")
    override = _executable(tmp_path / "override" / "python")
    save_studio_settings(StudioSettings(isaacsim_python=old_default), harness.home)
    project = _project(tmp_path / "project", copied_pack)
    window = harness.window()
    window.open_project(project.path)
    workspace = window.runtime_workspace
    save_studio_settings(StudioSettings(isaacsim_python=new_default), harness.home)
    workspace.refresh_studio_settings()
    assert workspace._isaacsim_python_override() == new_default
    assert not workspace.has_unsaved_runtime_changes
    assert window.project_file is not None and not window.project_file.dirty
    _edit_project_interpreter(window, override)
    assert window.save_project()
    save_studio_settings(StudioSettings(isaacsim_python=old_default), harness.home)
    workspace.refresh_studio_settings()
    assert workspace._isaacsim_python_override() == override
    assert not workspace.has_unsaved_runtime_changes
    assert window.project_file is not None and not window.project_file.dirty
    _edit_project_interpreter(window, "")
    assert _project_interpreter(window) is None
    assert workspace._isaacsim_python_override() == old_default
    assert not workspace._run_dirty
    assert window.project_file is not None and window.project_file.settings.isaacsim_python is None
    assert window.project_file.dirty
    assert window.save_project()
    assert StudioProjectFile.open(project.path).settings.isaacsim_python is None


def test_distinct_modsim_homes_keep_independent_saved_interpreters(
    harness: _Harness, tmp_path: Path, copied_pack: Path
) -> None:
    other_home = tmp_path / "other-home"
    first_python = _executable(tmp_path / "first-sdk" / "python")
    second_python = _executable(tmp_path / "second-sdk" / "python")
    save_studio_settings(StudioSettings(isaacsim_python=first_python), harness.home)
    save_studio_settings(StudioSettings(isaacsim_python=second_python), other_home)
    project = _project(tmp_path / "project", copied_pack)
    first = harness.window()
    second = harness.window(other_home)
    first.open_project(project.path)
    second.open_project(project.path)
    assert first.runtime_workspace._isaacsim_python_override() == first_python
    assert second.runtime_workspace._isaacsim_python_override() == second_python
    first.runtime_workspace.refresh_studio_settings()
    assert first.runtime_workspace._isaacsim_python_override() == first_python
    assert second.runtime_workspace._isaacsim_python_override() == second_python


@pytest.mark.parametrize("tier", ["project", "default"])
@pytest.mark.parametrize("tilde", [False, True])
def test_relative_and_tilde_paths_use_the_correct_base_and_preserve_venv_symlinks(
    harness: _Harness,
    tmp_path: Path,
    copied_pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    tier: str,
    tilde: bool,
) -> None:
    project = _project(tmp_path / "project", copied_pack)
    user_home = tmp_path / "user-home"
    monkeypatch.setenv("HOME", str(user_home))
    base = user_home if tilde else project.root if tier == "project" else harness.home
    expected = _executable(base / "venv" / "bin" / "python")
    raw = "~/venv/bin/python" if tilde else "venv/bin/python"
    if tier == "project":
        project = project.with_isaacsim_python(raw).save()
    else:
        save_studio_settings(StudioSettings(isaacsim_python=raw), harness.home)
    elsewhere = tmp_path / "different-working-directory"
    elsewhere.mkdir()
    monkeypatch.chdir(elsewhere)
    window = harness.window()
    window.open_project(project.path)
    workspace = window.runtime_workspace
    assert workspace._isaacsim_python_override() == expected
    assert Path(expected).is_symlink()
    assert expected != str(Path(expected).resolve())
    report = workspace.validate_runtime()
    assert report is not None and report.valid


def test_unknown_tilde_user_is_saveable_but_blocks_readiness_without_losing_the_project(
    harness: _Harness, tmp_path: Path, copied_pack: Path
) -> None:
    project = _project(tmp_path / "project", copied_pack)
    window = harness.window()
    window.open_project(project.path)
    workspace = window.runtime_workspace
    missing_user = "~modsim_missing_user_827361/bin/python"
    _edit_project_interpreter(window, missing_user)
    assert missing_user in workspace.isaacsim_python_source.text()
    assert window.save_project()
    assert StudioProjectFile.open(project.path).settings.isaacsim_python == missing_user
    report = workspace.validate_runtime()
    assert report is None or not report.valid
    assert "expand" in workspace.readiness.toPlainText().lower()
    assert window.project_file is not None and window.project_file.path == project.path
    assert not harness.launches
    assert not harness.errors


@pytest.mark.parametrize("save", [False, True])
def test_file_settings_dialog_save_or_cancel_does_not_change_the_active_project_override(
    harness: _Harness, tmp_path: Path, copied_pack: Path, save: bool
) -> None:
    old_default = _executable(tmp_path / "old-default" / "python")
    new_default = _executable(tmp_path / "new-default" / "python")
    override = _executable(tmp_path / "project-sdk" / "python")
    save_studio_settings(StudioSettings(isaacsim_python=old_default), harness.home)
    project = _project(tmp_path / "project", copied_pack, override)
    window = harness.window()
    window.open_project(project.path)
    visited: list[StudioSettingsDialog] = []

    def edit_dialog() -> None:
        dialog = harness.application.activeModalWidget()
        assert isinstance(dialog, StudioSettingsDialog)
        visited.append(dialog)
        dialog.isaacsim_python.setText(new_default)
        button = dialog.buttons.button(
            QDialogButtonBox.StandardButton.Save if save else QDialogButtonBox.StandardButton.Cancel
        )
        assert button is not None
        button.click()

    QTimer.singleShot(20, edit_dialog)
    window.settings_action.trigger()
    assert len(visited) == 1
    assert load_studio_settings(harness.home).isaacsim_python == (
        new_default if save else old_default
    )
    workspace = window.runtime_workspace
    assert _project_interpreter(window) == override
    assert workspace._isaacsim_python_override() == override
    assert not workspace.has_unsaved_runtime_changes
    assert window.project_file is not None and not window.project_file.dirty
    assert not harness.errors
