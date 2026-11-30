"""Project lifecycle callbacks preserve files and protect pending Studio edits."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
import time
from collections.abc import Callable, Iterator
from dataclasses import dataclass, field
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyvistaqt")
pytest.importorskip("pyqtgraph")

from PySide6.QtCore import QCoreApplication, QEvent, QSettings, Signal
from PySide6.QtTest import QTest
from PySide6.QtWidgets import (
    QApplication,
    QFormLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QToolButton,
    QWidget,
)

from modsim_robotics.importers import ImportedRobotAsset
from modsim_robotics.robot_packs import ModuleType, RobotPackLoader
from modsim_robotics.runtime import RuntimeInspectorConfig
from modsim_robotics_studio import _window_sizing, main_window
from modsim_robotics_studio.appearance import theme_manager
from modsim_robotics_studio.project_file import StudioProjectFile

_Answer = QMessageBox.StandardButton


class _ViewportStub(QWidget):
    entity_selected = Signal(str, str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.rendered: tuple[ImportedRobotAsset, ModuleType] | None = None
        self.clear_count = 0
        self.on_clear: Callable[[], None] | None = None

    def render_module(self, asset: ImportedRobotAsset, module: ModuleType) -> None:
        self.rendered = asset, module

    def clear_scene(self) -> None:
        if self.on_clear is not None:
            self.on_clear()
        self.rendered = None
        self.clear_count += 1

    def set_layer_visibility(self, **_kwargs: bool) -> None:
        pass

    def select_entity(self, *_args: str) -> None:
        pass

    def fit_module(self) -> None:
        pass


@dataclass
class _Harness:
    application: QApplication
    home: Path
    windows: list[main_window.MainWindow] = field(default_factory=list[main_window.MainWindow])
    errors: list[dict[str, str]] = field(default_factory=list[dict[str, str]])
    dialogs: list[dict[str, str]] = field(default_factory=list[dict[str, str]])
    answers: list[_Answer] = field(default_factory=list[_Answer])

    def window(self, *, no_arguments: bool = False) -> main_window.MainWindow:
        window = (
            main_window.MainWindow()
            if no_arguments
            else main_window.MainWindow(initial_path=None, home=self.home)
        )
        self.windows.append(window)
        window.show()
        self.application.processEvents()
        return window


@pytest.fixture(scope="module")
def application() -> QApplication:
    existing = QApplication.instance()
    return existing if isinstance(existing, QApplication) else QApplication([])


@pytest.fixture
def harness(
    application: QApplication, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> Iterator[_Harness]:
    selected = _Harness(application, tmp_path / "modsim-home")
    monkeypatch.setenv("MODSIM_PATH", str(selected.home))
    monkeypatch.delenv("MODSIM_HOME", raising=False)
    preferences = QSettings(str(tmp_path / "studio.ini"), QSettings.Format.IniFormat)

    def local_settings(*_args: object, **_kwargs: object) -> QSettings:
        return preferences

    def show_error(_self: main_window.MainWindow, title: str, error: BaseException) -> None:
        selected.errors.append({"title": title, "message": str(error)})

    def question(
        _parent: QWidget | None, title: str, text: str, *_args: object, **_kwargs: object
    ) -> _Answer:
        selected.dialogs.append({"title": title, "message": text})
        if not selected.answers:
            pytest.fail(f"Unexpected modal question: {title}: {text}")
        return selected.answers.pop(0)

    def forbidden_dialog(*_args: object, **_kwargs: object) -> str:
        pytest.fail("This lifecycle callback should not open a file/name picker")

    monkeypatch.setattr(_window_sizing, "QSettings", local_settings)
    monkeypatch.setattr(main_window, "QSettings", local_settings)
    monkeypatch.setattr(theme_manager(), "_settings", preferences)
    monkeypatch.setattr(main_window, "RobotViewport", _ViewportStub)
    monkeypatch.setattr(main_window.MainWindow, "_show_error", show_error)
    monkeypatch.setattr(main_window.QMessageBox, "question", question)
    monkeypatch.setattr(main_window, "_select_path", forbidden_dialog)
    monkeypatch.setattr(main_window.QInputDialog, "getText", forbidden_dialog)
    try:
        yield selected
    finally:
        for window in selected.windows:
            window.runtime_workspace.stop_and_wait()
            window.project = None
            window.project_file = None
            window.runtime_workspace.configure_project(None)
            window.close()
            window.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        application.processEvents()


def _saved_project(
    root: Path,
    pack: Path,
    *,
    name: str = "First study",
    duration: float = 6.0,
) -> StudioProjectFile:
    return (
        StudioProjectFile.create(root, name, pack)
        .save_run(
            "default",
            RuntimeInspectorConfig(
                pack_path=pack,
                backend="mock",
                duration_s=duration,
                dt_s=0.01,
                viewer_enabled=False,
            ),
        )
        .save()
    )


def _recent_button(window: main_window.MainWindow, path: Path) -> QPushButton:
    return next(
        button
        for button in window.landing_page.findChildren(QPushButton, "RecentProjectButton")
        if button.property("projectPath") == str(path)
    )


def _inspector_line(window: main_window.MainWindow, label: str) -> QLineEdit:
    panel = window._inspector_widget
    assert panel is not None
    for form in panel.findChildren(QFormLayout):
        for editor in panel.findChildren(QLineEdit):
            caption = form.labelForField(editor)
            if isinstance(caption, QLabel) and caption.text() == label:
                return editor
    raise AssertionError(f"No Inspector line named {label}")


def _wait_until(application: QApplication, predicate: Callable[[], bool]) -> None:
    deadline = time.monotonic() + 5
    while not predicate() and time.monotonic() < deadline:
        application.processEvents()
        QTest.qWait(5)
    assert predicate(), "Mock runtime did not reach the expected state"


@pytest.mark.parametrize("no_arguments", [False, True])
def test_blank_window_has_only_project_entry_routes_and_no_storage_writes(
    harness: _Harness, no_arguments: bool
) -> None:
    window = harness.window(no_arguments=no_arguments)
    assert window.workspaces.currentWidget() is window.landing_page
    assert window.project is None and window.project_file is None
    assert not window.close_project_action.isEnabled()
    assert window.close_project_action.shortcut().toString() == "Ctrl+W"
    assert window.new_project_action.shortcut().toString() == "Ctrl+N"
    assert window.open_project_action.shortcut().toString() == "Ctrl+O"
    assert window.new_project_action.isEnabled() and window.open_project_action.isEnabled()
    for action in (
        window.create_action,
        window.open_action,
        window.add_library_pack_action,
        window.new_script_action,
        window.save_action,
        window.export_action,
    ):
        assert not action.isEnabled()
    assert not harness.home.exists()
    assert not harness.errors and not harness.dialogs


def test_direct_import_callbacks_cannot_bypass_the_project_landing_guard(
    harness: _Harness, tmp_path: Path
) -> None:
    window = harness.window()
    before = set(tmp_path.rglob("*"))
    window._create_from_urdf_dialog()
    window._add_project_pack_dialog()
    window._add_library_pack_dialog()
    window._open_dialog()
    window.open_robot_pack(tmp_path / "external-pack")
    assert not window._add_project_pack(tmp_path / "external-pack")
    assert not window._import_urdf_to_library(tmp_path / "robot.urdf", pack_id="robot")
    assert set(tmp_path.rglob("*")) == before
    assert window.project_file is None and window.project is None
    assert window.workspaces.currentWidget() is window.landing_page
    assert not harness.home.exists() and not harness.errors


def test_new_close_and_recent_click_reopen_the_persistent_empty_project(
    harness: _Harness, tmp_path: Path
) -> None:
    window = harness.window()
    assert window.create_project(tmp_path / "new-study", "New study")
    project = window.project_file
    assert project is not None
    before = project.path.read_bytes()
    assert window.close_project()
    assert window.project_file is None and window.project is None
    assert window.workspaces.currentWidget() is window.landing_page
    assert project.path.read_bytes() == before
    assert all((project.root / name).is_dir() for name in ("runs", "scripts", "results"))
    assert not window.close_project_action.isEnabled()
    button = _recent_button(window, project.path)
    assert button.isEnabled()
    button.click()
    assert window.project_file is not None and window.project_file.path == project.path
    assert window.project_file.name == "New study"
    assert window.workspaces.currentWidget() is window.project_overview
    assert len(window._recent_projects.entries()) == 1
    assert not harness.errors and not harness.dialogs


def test_switching_projects_restores_their_own_runs_and_updates_canonical_mru(
    harness: _Harness, tmp_path: Path, copied_pack: Path
) -> None:
    first = _saved_project(tmp_path / "first", copied_pack, duration=3.25)
    second = _saved_project(tmp_path / "second", copied_pack, name="Second study", duration=8.75)
    window = harness.window()
    window.open_project(first.path)
    assert window.runtime_workspace.duration.value_si() == 3.25
    window.open_project(second.root)
    assert window.project_file is not None and window.project_file.path == second.path
    assert window.runtime_workspace.duration.value_si() == 8.75
    assert window.runtime_workspace.inspector is None
    assert window.close_project()
    _recent_button(window, first.path).click()
    assert window.project_file is not None and window.project_file.path == first.path
    assert window.runtime_workspace.duration.value_si() == 3.25
    assert tuple(entry.path for entry in window._recent_projects.entries()) == (
        first.path,
        second.path,
    )
    assert not harness.dialogs and not harness.errors


def test_saved_project_name_updates_history_and_survives_close(
    harness: _Harness, tmp_path: Path
) -> None:
    window = harness.window()
    assert window.create_project(tmp_path / "study", "Original name")
    window._select_tree_entity(("studio_project", "", ""))
    _inspector_line(window, "Name").setText("Renamed study")
    assert window.save_project()
    assert window._recent_projects.entries()[0].name == "Renamed study"
    assert window.close_project()
    entry = window._recent_projects.entries()[0]
    _recent_button(window, entry.path).click()
    assert window.project_file is not None and window.project_file.name == "Renamed study"
    assert not harness.errors and not harness.dialogs


def test_unavailable_recent_entry_never_opens_and_removal_only_changes_history(
    harness: _Harness, tmp_path: Path
) -> None:
    window = harness.window()
    assert window.create_project(tmp_path / "missing-study", "Missing study")
    project = window.project_file
    assert project is not None and window.close_project()
    project.path.unlink()
    sentinel = project.root / "results" / "keep.txt"
    sentinel.write_text("retain results")
    window._refresh_recent_projects()
    assert window._recent_projects.entries()[0].available is False
    button = _recent_button(window, project.path)
    assert not button.isEnabled()
    button.click()
    assert window.project_file is None and not harness.errors
    remove = next(
        button
        for button in window.landing_page.findChildren(QToolButton)
        if button.property("projectPath") == str(project.path)
    )
    remove.click()
    assert window._recent_projects.entries() == ()
    assert sentinel.read_text() == "retain results"
    assert not project.path.exists()
    assert window.workspaces.currentWidget() is window.landing_page


@pytest.mark.parametrize("answer", [_Answer.Save, _Answer.Discard, _Answer.Cancel])
def test_close_protects_actual_runtime_form_edits(
    harness: _Harness, tmp_path: Path, copied_pack: Path, answer: _Answer
) -> None:
    project = _saved_project(tmp_path / "study", copied_pack, duration=6.0)
    window = harness.window()
    window.open_project(project.path)
    window.runtime_workspace.duration.setValue(19.5)
    assert window.runtime_workspace.has_unsaved_runtime_changes
    harness.answers.append(answer)
    assert window.close_project() is (answer != _Answer.Cancel)
    saved = StudioProjectFile.open(project.path).load_run("default")
    assert saved.settings.duration_s == (19.5 if answer == _Answer.Save else 6.0)
    if answer == _Answer.Cancel:
        assert window.project_file is not None
        assert window.runtime_workspace.duration.value_si() == 19.5
        assert window.runtime_workspace.has_unsaved_runtime_changes
    else:
        assert window.project_file is None and window.runtime_workspace.inspector is None
        assert window.workspaces.currentWidget() is window.landing_page
    assert project.path.is_file() and len(harness.dialogs) == 1 and not harness.errors


@pytest.mark.parametrize("answer", [_Answer.Save, _Answer.Discard, _Answer.Cancel])
def test_close_protects_unapplied_robot_pack_inspector_name(
    harness: _Harness, tmp_path: Path, copied_pack: Path, answer: _Answer
) -> None:
    project = _saved_project(tmp_path / "study", copied_pack)
    window = harness.window()
    window.open_project(project.path)
    document = window.project
    assert document is not None
    original_name = document.pack.manifest.name
    editor = _inspector_line(window, "Name")
    editor.setText("Unapplied robot name")
    assert not document.dirty and window._has_inspector_changes()
    harness.answers.append(answer)
    assert window.close_project() is (answer != _Answer.Cancel)
    saved = RobotPackLoader().load(copied_pack)
    assert saved.pack.manifest.name == (
        "Unapplied robot name" if answer == _Answer.Save else original_name
    )
    if answer == _Answer.Cancel:
        assert window.project is document and editor.text() == "Unapplied robot name"
        assert window._has_inspector_changes()
    else:
        assert window.project is None and window.project_file is None
        viewport = window.viewport
        assert isinstance(viewport, _ViewportStub) and viewport.clear_count == 1
        assert viewport.rendered is None
    assert project.path.is_file() and len(harness.dialogs) == 1 and not harness.errors


@pytest.mark.parametrize("answer", [_Answer.Save, _Answer.Discard, _Answer.Cancel])
def test_close_protects_applied_project_metadata_without_deleting_the_manifest(
    harness: _Harness, tmp_path: Path, answer: _Answer
) -> None:
    window = harness.window()
    assert window.create_project(tmp_path / "study", "Original project")
    project = window.project_file
    assert project is not None
    window._select_tree_entity(("studio_project", "", ""))
    _inspector_line(window, "Name").setText("Pending project name")
    panel = window._inspector_widget
    assert panel is not None
    next(
        button for button in panel.findChildren(QPushButton) if button.text().startswith("Apply")
    ).click()
    assert window.project_file is not None and window.project_file.dirty
    harness.answers.append(answer)
    assert window.close_project() is (answer != _Answer.Cancel)
    assert StudioProjectFile.open(project.path).name == (
        "Pending project name" if answer == _Answer.Save else "Original project"
    )
    if answer == _Answer.Cancel:
        assert (
            window.project_file is not None and window.project_file.name == "Pending project name"
        )
    assert project.path.is_file() and len(harness.dialogs) == 1 and not harness.errors


def test_invalid_unapplied_version_blocks_save_close_and_preserves_the_editor(
    harness: _Harness, tmp_path: Path, copied_pack: Path
) -> None:
    project = _saved_project(tmp_path / "study", copied_pack)
    window = harness.window()
    window.open_project(project.path)
    document, file = window.project, window.project_file
    before = (copied_pack / "robot_pack.yaml").read_bytes()
    version = _inspector_line(window, "Version")
    version.setText("not-a-version")
    harness.answers.append(_Answer.Save)
    assert not window.close_project()
    assert window.project is document and window.project_file is file
    assert version.text() == "not-a-version" and window._has_inspector_changes()
    assert window.workspaces.currentWidget() is not window.landing_page
    assert (copied_pack / "robot_pack.yaml").read_bytes() == before
    assert project.path.is_file() and len(harness.errors) == 1
    assert harness.errors[0]["title"] == "Could not apply edit"


def test_failed_save_keeps_the_project_and_pending_form_for_retry(
    harness: _Harness, tmp_path: Path, copied_pack: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    project = _saved_project(tmp_path / "study", copied_pack)
    window = harness.window()
    window.open_project(project.path)
    window.runtime_workspace.duration.setValue(23.0)
    before = project.path.read_bytes()

    def fail_save(_self: StudioProjectFile) -> StudioProjectFile:
        raise OSError("injected project write failure")

    harness.answers.append(_Answer.Save)
    with monkeypatch.context() as failure:
        failure.setattr(StudioProjectFile, "save", fail_save)
        assert not window.close_project()
    assert window.project_file is not None and window.project is not None
    assert window.runtime_workspace.duration.value_si() == 23.0
    assert window.project_file.dirty
    assert project.path.read_bytes() == before
    assert harness.errors[-1]["message"] == "injected project write failure"
    assert window.save_project() and window.close_project()
    assert StudioProjectFile.open(project.path).load_run("default").settings.duration_s == 23.0


def test_running_mock_must_stop_before_close_clears_documents_and_another_project_opens(
    harness: _Harness, tmp_path: Path, copied_pack: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    first = _saved_project(tmp_path / "first", copied_pack, duration=30.0)
    second = StudioProjectFile.create(tmp_path / "second", "Empty second")
    window = harness.window()
    window.open_project(first.path)
    workspace = window.runtime_workspace
    workspace.start_button.click()
    inspector = workspace.inspector
    assert inspector is not None
    _wait_until(harness.application, lambda: inspector._latest_frame is not None)
    assert workspace.is_running and inspector.last_error is None
    document, file = window.project, window.project_file
    viewport = window.viewport
    assert isinstance(viewport, _ViewportStub)
    old_count = viewport.clear_count
    with monkeypatch.context() as failure:
        failure.setattr(inspector._controller, "stop_and_wait", lambda _timeout_ms=10_000: False)
        assert not window.close_project()
        assert window.project is document and window.project_file is file
        assert workspace.inspector is inspector and workspace.is_running
        assert viewport.clear_count == old_count and inspector._latest_frame is not None
    observed_running: list[bool] = []
    viewport.on_clear = lambda: observed_running.append(inspector.is_running)
    assert window.close_project()
    assert observed_running == [False]
    assert not inspector.is_running and workspace.inspector is None
    assert window.project is None and window.project_file is None
    assert viewport.rendered is None and viewport.clear_count == old_count + 1
    assert window.workspaces.currentWidget() is window.landing_page
    window.open_project(second.path)
    assert window.project_file is not None and window.project_file.path == second.path
    assert window.project is None and workspace.inspector is None
    assert workspace.selected_run_id is None and not workspace.model_view.count()
    assert not window.yaml_preview.toPlainText() and window._current_selection is None
    assert not harness.errors and not harness.dialogs
