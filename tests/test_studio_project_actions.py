"""Shared project chrome saves all drafts and routes metadata through one editor."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
from collections.abc import Callable, Iterator
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyvistaqt")
pytest.importorskip("pyqtgraph")

from PySide6.QtCore import QCoreApplication, QEvent, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import (
    QApplication,
    QDialog,
    QDialogButtonBox,
    QFormLayout,
    QLabel,
    QLineEdit,
    QMenu,
    QMessageBox,
    QToolButton,
)
from tests.studio_fixtures import ViewportStub as _Viewport
from tests.studio_fixtures import application as application
from tests.studio_fixtures import discard_window, isolated_window_settings

from modsim_robotics.robot_packs import RobotPackLoader
from modsim_robotics.runtime import RuntimeInspectorConfig
from modsim_robotics_studio import _window_sizing, main_window
from modsim_robotics_studio.appearance import theme_manager
from modsim_robotics_studio.project_file import StudioProjectFile
from modsim_robotics_studio.project_settings_dialog import ProjectSettingsDialog


@pytest.fixture
def windows(
    application: QApplication, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> Iterator[Callable[[], main_window.MainWindow]]:
    preferences = isolated_window_settings(monkeypatch, tmp_path / "studio.ini")

    def no_error(_window: main_window.MainWindow, title: str, error: BaseException) -> None:
        pytest.fail(f"Unexpected error: {title}: {error}")

    def no_question(*_args: object, **_kwargs: object) -> QMessageBox.StandardButton:
        pytest.fail("Shared project actions must not create an unexpected confirmation")

    monkeypatch.setattr(main_window, "QSettings", _window_sizing.QSettings)
    monkeypatch.setattr(theme_manager(), "_settings", preferences)
    monkeypatch.setattr(main_window, "RobotViewport", _Viewport)
    monkeypatch.setattr(main_window.MainWindow, "_show_error", no_error)
    monkeypatch.setattr(QMessageBox, "question", no_question)
    created: list[main_window.MainWindow] = []

    def create() -> main_window.MainWindow:
        window = main_window.MainWindow(home=tmp_path / "home")
        created.append(window)
        window.show()
        application.processEvents()
        return window

    yield create
    for window in created:
        window.runtime_workspace.stop_and_wait()
        discard_window(window)
    QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    application.processEvents()


def _project(root: Path, pack: Path) -> StudioProjectFile:
    return (
        StudioProjectFile.create(root, "First study", pack)
        .save_run("default", RuntimeInspectorConfig(pack, backend="mock", viewer_enabled=False))
        .save()
    )


def _click_action(window: main_window.MainWindow, action_name: str) -> None:
    action = getattr(window, action_name)
    button = window.project_toolbar.widgetForAction(action)
    assert isinstance(button, QToolButton) and button.isVisible() and button.isEnabled()
    QTest.mouseClick(button, Qt.MouseButton.LeftButton)


def _pack_name(window: main_window.MainWindow) -> QLineEdit:
    assert window.project is not None
    assert window._select_tree_entity(("pack", window.project.pack.id, ""))
    panel = window._inspector_widget
    assert panel is not None
    for form in panel.findChildren(QFormLayout):
        for editor in panel.findChildren(QLineEdit):
            label = form.labelForField(editor)
            if isinstance(label, QLabel) and label.text() == "Name":
                return editor
    raise AssertionError("Robot Pack name editor was not selected")


def _accept_settings(
    monkeypatch: pytest.MonkeyPatch, *, name: str | None = None, interpreter: str | None = None
) -> None:
    def edit(dialog: ProjectSettingsDialog) -> int:
        if name is not None:
            dialog.name.setText(name)
        if interpreter is not None:
            dialog.isaacsim_python.setText(interpreter)
        dialog.accept()
        assert dialog.result() == int(QDialog.DialogCode.Accepted)
        return dialog.result()

    monkeypatch.setattr(ProjectSettingsDialog, "exec", edit)


@pytest.mark.parametrize("page", [0, 1, 2])
def test_shared_save_captures_runtime_and_unapplied_authoring_fields_in_every_workspace(
    windows: Callable[[], main_window.MainWindow], tmp_path: Path, copied_pack: Path, page: int
) -> None:
    project = _project(tmp_path / "project", copied_pack)
    window = windows()
    window.open_project(project.path)
    _pack_name(window).setText("Captured Robot Pack draft")
    workspace = window.runtime_workspace
    workspace.duration.setValue(17.25)
    workspace.timestep.setValue(0.0035)
    window.workspaces.setCurrentIndex(page)
    assert window.project_toolbar.isVisible()
    assert window.document_toolbar.isVisible() is (page == 0)
    menu = next(
        owner for owner in window.new_project_action.associatedObjects() if isinstance(owner, QMenu)
    )
    for action in (
        window.new_project_action,
        window.open_project_action,
        window.close_project_action,
        window.save_action,
        window.project_settings_action,
    ):
        assert menu.actions().count(action) == 1
        assert window.project_toolbar.actions().count(action) == 1
        assert action not in window.document_toolbar.actions()
    _click_action(window, "save_action")
    saved = StudioProjectFile.open(project.path)
    assert saved.load_run("default").settings.duration_s == 17.25
    assert saved.load_run("default").settings.dt_s == 0.0035
    assert RobotPackLoader().load(copied_pack).pack.manifest.name == "Captured Robot Pack draft"
    assert not window._has_project_changes()
    reopened = windows()
    reopened.open_project(project.path)
    assert reopened.runtime_workspace.launch_config() == workspace.launch_config()


@pytest.mark.parametrize("page", [0, 1, 2])
def test_project_settings_stage_from_any_workspace_without_discarding_other_drafts(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    copied_pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    page: int,
) -> None:
    project = _project(tmp_path / "project", copied_pack)
    window = windows()
    window.open_project(project.path)
    authoring = _pack_name(window)
    authoring.setText("Keep this Inspector draft")
    workspace = window.runtime_workspace
    workspace.duration.setValue(19.5)
    expected = workspace.launch_config()
    window.workspaces.setCurrentIndex(page)
    _accept_settings(monkeypatch, name="Renamed study", interpreter=" sdk/bin/python ")
    _click_action(window, "project_settings_action")
    assert window.project_file is not None and window.project_file.dirty
    assert window.project_file.name == "Renamed study"
    assert window.project_file.settings.isaacsim_python == "sdk/bin/python"
    assert authoring.text() == "Keep this Inspector draft" and window._has_inspector_changes()
    assert workspace.launch_config() == expected
    assert not any(
        field.accessibleName() == "Isaac Sim Python" for field in workspace.findChildren(QLineEdit)
    )
    assert str(project.root / "sdk/bin/python") in workspace.isaacsim_python_source.text()
    assert StudioProjectFile.open(project.path).name == "First study"
    _click_action(window, "save_action")
    saved = StudioProjectFile.open(project.path)
    assert saved.name == "Renamed study" and saved.settings.isaacsim_python == "sdk/bin/python"
    assert saved.load_run("default").settings.duration_s == 19.5
    assert RobotPackLoader().load(copied_pack).pack.manifest.name == "Keep this Inspector draft"


@pytest.mark.parametrize("accepted", [False, True])
def test_shared_save_preserves_or_names_a_new_run_draft(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    copied_pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    accepted: bool,
) -> None:
    project = _project(tmp_path / "project", copied_pack)
    original = project.load_run("default")
    window = windows()
    window.open_project(project.path)
    workspace = window.runtime_workspace
    workspace.saved_run.setCurrentIndex(0)
    workspace.duration.setValue(13.5)
    window.workspaces.setCurrentIndex(2)

    def choose_name(*_args: object, **_kwargs: object) -> tuple[str, bool]:
        return "Sweep trial", accepted

    monkeypatch.setattr(main_window.QInputDialog, "getText", choose_name)
    _click_action(window, "save_action")
    saved = StudioProjectFile.open(project.path)
    assert saved.load_run("default") == original
    if accepted:
        assert saved.load_run("sweep_trial").settings.duration_s == 13.5
        assert not workspace.has_unsaved_runtime_changes
    else:
        assert set(saved.runs) == {"default"}
        assert (
            workspace.has_unsaved_runtime_changes and workspace.launch_config().duration_s == 13.5
        )


def test_project_settings_validate_both_fields_and_preserve_staged_runs(
    application: QApplication, tmp_path: Path, copied_pack: Path
) -> None:
    project = _project(tmp_path / "project", copied_pack)
    staged = project.save_run("pending", RuntimeInspectorConfig(copied_pack, duration_s=23.0))
    dialog = ProjectSettingsDialog(staged)
    try:
        dialog.show()
        application.processEvents()
        dialog.name.setText("Edited study")
        dialog.isaacsim_python.setText("/invalid\npython")
        apply = dialog.buttons.button(QDialogButtonBox.StandardButton.Apply)
        assert apply is not None
        apply.click()
        assert dialog.result() != int(QDialog.DialogCode.Accepted) and dialog.isVisible()
        assert dialog.error_label.isVisible()
        assert project.name == "First study" and staged.settings.isaacsim_python is None
        dialog.isaacsim_python.clear()
        apply.click()
        assert dialog.result() == int(QDialog.DialogCode.Accepted)
        updated = dialog.updated_project()
        assert (
            updated.name == "Edited study" and updated.load_run("pending").settings.duration_s == 23
        )
        assert StudioProjectFile.open(project.path).name == "First study"
        assert set(StudioProjectFile.open(project.path).runs) == {"default"}
    finally:
        dialog.close()
        dialog.deleteLater()
        application.processEvents()


def test_shared_settings_and_save_lock_while_running_then_reenable(
    windows: Callable[[], main_window.MainWindow], tmp_path: Path, copied_pack: Path
) -> None:
    project = _project(tmp_path / "project", copied_pack)
    window = windows()
    window.open_project(project.path)
    workspace = window.runtime_workspace
    workspace.duration.setValue(1000)
    workspace.start_simulation()
    assert workspace.is_running and window.project_toolbar.isVisible()
    assert not window.save_action.isEnabled() and not window.project_settings_action.isEnabled()
    assert not window.new_project_action.isEnabled() and not window.open_project_action.isEnabled()
    assert window.close_project_action.isEnabled()
    assert workspace.stop_and_wait()
    assert window.save_action.isEnabled() and window.project_settings_action.isEnabled()
