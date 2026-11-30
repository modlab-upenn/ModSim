"""Project entry points install robots in the library before associating them."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import json
import os
import shutil
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import cast

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyvistaqt")

from PySide6.QtCore import QSettings, Qt, QTimer, Signal
from PySide6.QtGui import QAction
from PySide6.QtTest import QTest
from PySide6.QtWidgets import (
    QApplication,
    QInputDialog,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QWidget,
)

from modsim_robotics.importers import ImportedRobotAsset
from modsim_robotics.robot_packs import ModuleType, RobotPackLoader
from modsim_robotics.runtime.inspector_runner import RuntimeInspectorConfig
from modsim_robotics.runtime.reconfiguration import ReconfigurationPhase
from modsim_robotics.user_data import install_robot_pack
from modsim_robotics_studio import _window_sizing, main_window
from modsim_robotics_studio.project_file import PROJECT_FILE_NAME, StudioProjectFile


class _ViewportStub(QWidget):
    entity_selected = Signal(str, str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.rendered: tuple[ImportedRobotAsset, ModuleType] | None = None

    def render_module(self, asset: ImportedRobotAsset, module: ModuleType) -> None:
        self.rendered = asset, module

    def set_layer_visibility(self, **_kwargs: bool) -> None:
        pass

    def select_entity(self, *_args: str) -> None:
        pass

    def fit_module(self) -> None:
        pass


@pytest.fixture(scope="module")
def application() -> QApplication:
    existing = QApplication.instance()
    return existing if isinstance(existing, QApplication) else QApplication([])


@pytest.fixture
def home(tmp_path: Path) -> Path:
    return tmp_path / "modsim-home"


@pytest.fixture
def library(tmp_path: Path, home: Path) -> Path:
    """Use an explicit alternate library rather than the developer's preferences."""
    path = tmp_path / "shared-library"
    home.mkdir()
    (home / "config.toml").write_text(
        f"schema_version = 1\n\n[paths]\nrobot_packs = {json.dumps(str(path))}\n",
        encoding="utf-8",
    )
    return path


@pytest.fixture
def reported_errors() -> list[tuple[str, str]]:
    return []


@pytest.fixture
def clean_window_preferences(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> QSettings:
    preferences = QSettings(str(tmp_path / "studio-ui.ini"), QSettings.Format.IniFormat)

    def local_settings(*_args: object, **_kwargs: object) -> QSettings:
        return preferences

    monkeypatch.setattr(_window_sizing, "QSettings", local_settings)
    return preferences


@pytest.fixture
def windows(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    clean_window_preferences: QSettings,
    home: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
) -> Iterator[Callable[[], main_window.MainWindow]]:
    def report(_self: main_window.MainWindow, title: str, error: BaseException) -> None:
        reported_errors.append((title, str(error)))

    def cancel(*_args: object, **_kwargs: object) -> QMessageBox.StandardButton:
        return QMessageBox.StandardButton.Cancel

    def cancel_name(*_args: object, **_kwargs: object) -> tuple[str, bool]:
        return "", False

    monkeypatch.setattr(main_window, "RobotViewport", _ViewportStub)
    monkeypatch.setattr(main_window.MainWindow, "_show_error", report)
    monkeypatch.setattr(main_window.QMessageBox, "question", cancel)
    monkeypatch.setattr(main_window.QInputDialog, "getText", cancel_name)
    created: list[main_window.MainWindow] = []

    def create() -> main_window.MainWindow:
        window = main_window.MainWindow(initial_path=None, home=home)
        created.append(window)
        window.show()
        application.processEvents()
        return window

    try:
        yield create
    finally:
        for window in created:
            window.project = None
            window.project_file = None
            window.runtime_workspace.configure_project(None)
            window.close()
            window.deleteLater()
        application.processEvents()


@pytest.fixture
def external_pack(tmp_path: Path, example_pack_dir: Path) -> Path:
    source = tmp_path / "external-robot"
    shutil.copytree(example_pack_dir, source)
    return source


@pytest.fixture
def urdf(tmp_path: Path) -> Path:
    path = tmp_path / "source-assets" / "practice_cube.urdf"
    path.parent.mkdir()
    path.write_text(
        '<robot name="practice_cube"><link name="base_link">'
        '<inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" '
        'iyy="0.01" iyz="0" izz="0.01"/></inertial>'
        '<visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>'
        '<collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>'
        "</link></robot>",
        encoding="utf-8",
    )
    return path


def _contents(root: Path) -> dict[str, bytes]:
    return {
        path.relative_to(root).as_posix(): path.read_bytes()
        for path in root.rglob("*")
        if path.is_file()
    }


def _wait_until(condition: Callable[[], bool], timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not condition() and time.monotonic() < deadline:
        QTest.qWait(10)
    assert condition(), "The UI did not reach the expected state before the timeout"


def _assert_association(
    window: main_window.MainWindow, home: Path, installed: Path, library: Path
) -> StudioProjectFile:
    project = window.project_file
    assert project is not None
    assert window.project is not None
    assert window.project.loaded.root == installed
    saved = StudioProjectFile.open(project.path, home=home)
    assert len(saved.robot_packs) == 1
    reference = next(iter(saved.robot_packs))
    metadata = saved.robot_packs[reference]
    assert metadata.library_path == installed.relative_to(library).as_posix()
    assert metadata.path is None and metadata.selector is None
    assert saved.resolve_pack(reference) == installed
    assert saved.default_run == "default"
    assert list(saved.runs) == ["default"]
    assert saved.load_run("default").robot_pack == reference
    assert saved.load_run("default").name == "Default run"
    assert window.runtime_workspace.selected_run_id == "default"
    assert window.runtime_workspace.launch_config().pack_path == installed
    assert not project.dirty
    assert not (project.root / "robot_packs").exists()
    return saved


def test_new_project_is_empty_even_after_opening_a_robot_and_blocks_empty_runtime(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    external_pack: Path,
    home: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    assert window.create_project(tmp_path / "previous-project", "Previous robot work")
    window.open_robot_pack(external_pack)
    assert window.project is not None
    assert window.project_file is not None
    assert window.project.loaded.root == library / "local" / "generic_cube" / "0.1.0"
    library_before = _contents(library)
    assert window.create_project(tmp_path / "fresh-project", "Fresh project")
    assert window.project is None
    assert window.project_file is not None
    saved = StudioProjectFile.open(window.project_file.path, home=home)
    assert not saved.robot_packs and not saved.runs
    assert saved.default_run is None
    assert window.workspaces.widget(2) is window.project_overview
    assert window.workspaces.currentIndex() == 2
    assert not (saved.root / "robot_packs").exists()
    assert _contents(library) == library_before
    assert not (home / "robot_packs").exists()
    window.workspaces.setCurrentIndex(1)
    assert window.workspaces.currentIndex() == 2
    assert not reported_errors


def test_overview_buttons_dispatch_to_the_project_workflows(
    windows: Callable[[], main_window.MainWindow],
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    urdf: Path,
) -> None:
    called: list[str] = []
    handlers = {
        "import_urdf_button": "_create_from_urdf_dialog",
        "import_pack_button": "_add_project_pack_dialog",
        "choose_library_button": "_add_library_pack_dialog",
        "edit_pack_button": "_show_pack_workspace",
        "model_view_button": "_add_project_model_view",
        "runtime_button": "_show_runtime_workspace",
    }

    def record(name: str) -> Callable[[main_window.MainWindow], None]:
        def handler(_window: main_window.MainWindow) -> None:
            called.append(name)

        return handler

    for handler in handlers.values():
        monkeypatch.setattr(main_window.MainWindow, handler, record(handler))
    window = windows()
    assert window.create_project(tmp_path / "project", "Overview actions")
    assert window._import_urdf_to_library(urdf, pack_id="overview_robot")
    called.clear()
    for button_name, handler in handlers.items():
        button = cast(QPushButton, getattr(window.project_overview, button_name))
        assert button.isEnabled(), button_name
        button.click()
        assert called[-1] == handler
    assert called == list(handlers.values())


def test_urdf_import_uses_managed_library_and_reopens_the_persisted_default_run(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    urdf: Path,
    home: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    source_before = _contents(urdf.parent)
    assert window.create_project(tmp_path / "project", "My imported robot")
    assert window._import_urdf_to_library(
        urdf, pack_id="my_robot", name="My robot", version="0.2.0"
    )
    installed = library / "local" / "my_robot" / "0.2.0"
    saved = _assert_association(window, home, installed, library)
    assert RobotPackLoader().load(installed).pack.manifest.name == "My robot"
    assert window.workspaces.currentIndex() == 0
    viewport = cast(_ViewportStub, window.viewport)
    assert viewport.rendered is not None
    assert window.preview_stack.currentWidget() is viewport
    assert _contents(urdf.parent) == source_before
    assert not installed.is_relative_to(saved.root)
    window.close()
    reopened = windows()
    reopened.open_project(saved.path)
    _assert_association(reopened, home, installed, library)
    assert not reported_errors


def test_external_pack_is_copied_once_and_original_is_unchanged(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    external_pack: Path,
    home: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    source_before = _contents(external_pack)
    assert window.create_project(tmp_path / "project", "Imported Robot Pack")
    assert window._add_project_pack(external_pack)
    installed = library / "local" / "generic_cube" / "0.1.0"
    saved = _assert_association(window, home, installed, library)
    assert installed != external_pack
    assert RobotPackLoader().load(installed).pack.id == "generic_cube"
    assert _contents(external_pack) == source_before
    library_before = _contents(library)
    assert window._add_project_pack(installed)
    repeated = _assert_association(window, home, installed, library)
    assert repeated.robot_packs == saved.robot_packs
    assert _contents(library) == library_before
    assert _contents(external_pack) == source_before
    assert not reported_errors


def test_choose_installed_pack_reuses_it_and_restored_mock_run_passes_preflight(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    external_pack: Path,
    home: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    installed = install_robot_pack(external_pack, home=home).path
    library_before = _contents(library)
    window = windows()
    assert window.create_project(tmp_path / "project", "Installed robot")
    assert window._add_project_pack(selector="generic_cube@0.1.0")
    saved = _assert_association(window, home, installed, library)
    workspace = window.runtime_workspace
    workspace.backend.setCurrentIndex(workspace.backend.findData("mock"))
    workspace.viewer.setChecked(False)
    report = workspace.validate_runtime()
    assert report is not None and not report.errors
    assert window.save_project()
    window.close()
    reopened = windows()
    reopened.open_project(saved.path)
    _assert_association(reopened, home, installed, library)
    config = reopened.runtime_workspace.launch_config()
    assert config.backend == "mock" and not config.viewer_enabled
    report = reopened.runtime_workspace.validate_runtime()
    assert report is not None and not report.errors
    assert _contents(library) == library_before
    assert not reported_errors


def test_empty_library_choice_keeps_project_setup_available_without_creating_storage(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    assert not library.exists()
    window = windows()
    assert window.create_project(tmp_path / "empty-library-project", "Choose robot")
    project = window.project_file
    window.project_overview.choose_library_button.click()
    assert window.project_file is project and window.project is None
    assert window.workspaces.currentWidget() is window.project_overview
    assert window.project_overview.import_urdf_button.isEnabled()
    assert "Import a URDF or Robot Pack" in window.statusBar().currentMessage()
    assert not library.exists()
    assert not reported_errors


def test_import_robot_pack_file_action_preserves_the_active_project(
    windows: Callable[[], main_window.MainWindow],
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    external_pack: Path,
    home: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    assert window.create_project(tmp_path / "project", "Keep this project")
    assert window.project_file is not None
    project_path = window.project_file.path

    def select(*_args: object, **_kwargs: object) -> str:
        return str(external_pack)

    monkeypatch.setattr(main_window, "_select_path", select)
    window.add_project_pack_action.trigger()
    saved = _assert_association(window, home, library / "local" / "generic_cube" / "0.1.0", library)
    assert saved.path == project_path
    assert saved.name == "Keep this project"
    assert not reported_errors


@pytest.mark.parametrize("has_robot", [False, True])
def test_failed_association_save_keeps_the_previous_project_and_runtime_form(
    windows: Callable[[], main_window.MainWindow],
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    external_pack: Path,
    urdf: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
    has_robot: bool,
) -> None:
    window = windows()
    assert window.create_project(tmp_path / "project", "Keep previous context")
    if has_robot:
        assert window._add_project_pack(external_pack)
    document_before = window.project
    project_before = window.project_file
    assert project_before is not None
    files_before = _contents(project_before.root)
    selection_before = window.runtime_workspace.selected_run_id
    config_before = window.runtime_workspace.launch_config() if has_robot else None
    page_before = window.workspaces.currentIndex()

    def fail_save(_self: StudioProjectFile) -> StudioProjectFile:
        raise OSError("project metadata is read only")

    monkeypatch.setattr(StudioProjectFile, "save", fail_save)
    assert not window._import_urdf_to_library(urdf, pack_id="new_robot")
    assert window.project is document_before
    assert window.project_file is project_before
    assert window.workspaces.currentIndex() == page_before
    assert window.runtime_workspace.selected_run_id == selection_before
    if has_robot:
        assert window.runtime_workspace.launch_config() == config_before
    assert _contents(project_before.root) == files_before
    assert (library / "local" / "new_robot" / "0.1.0" / "robot_pack.yaml").is_file()
    assert any("project metadata is read only" in error for _, error in reported_errors)


@pytest.mark.parametrize(
    "dialog", ["_open_project_dialog", "_create_from_urdf_dialog", "_add_project_pack_dialog"]
)
def test_cancelled_file_selection_keeps_the_project_and_does_not_install(
    windows: Callable[[], main_window.MainWindow],
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
    dialog: str,
) -> None:
    window = windows()
    assert window.create_project(tmp_path / "project", "Cancelled file operation")
    project_before = window.project_file
    assert project_before is not None
    files_before = _contents(project_before.root)

    def cancel(*_args: object, **_kwargs: object) -> str:
        return ""

    monkeypatch.setattr(main_window, "_select_path", cancel)
    cast(Callable[[], None], getattr(window, dialog))()
    assert window.project_file is project_before
    assert window.project is None
    assert window.workspaces.currentIndex() == 2
    assert _contents(project_before.root) == files_before
    assert not library.exists()
    assert not reported_errors


def test_cancelled_dirty_pack_change_keeps_context_without_installing_another_robot(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    external_pack: Path,
    urdf: Path,
    library: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    assert window.create_project(tmp_path / "project", "Unsaved robot edits")
    assert window._add_project_pack(external_pack)
    assert window.project is not None
    dirty = window.project.update_manifest(name="Unsaved name", version="0.1.0", description=None)
    window._set_project(dirty)
    project_before = window.project_file
    assert project_before is not None
    files_before = _contents(project_before.root)
    library_before = _contents(library)
    assert not window._import_urdf_to_library(urdf, pack_id="cancelled_robot")
    assert not window.create_project(tmp_path / "should-not-exist", "Cancelled new project")
    assert window.project is dirty
    assert window.project_file is project_before
    assert _contents(project_before.root) == files_before
    assert _contents(library) == library_before
    assert not (tmp_path / "should-not-exist" / PROJECT_FILE_NAME).exists()
    assert not reported_errors


def test_project_import_edit_run_and_reopen_through_the_actual_ui(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    clean_window_preferences: QSettings,
    tmp_path: Path,
    external_pack: Path,
    home: Path,
    library: Path,
) -> None:
    """Exercise the real editor and Mock controller from the project's entry point."""
    assert not clean_window_preferences.allKeys()
    monkeypatch.setattr(main_window, "RobotViewport", _ViewportStub)
    source_before = _contents(external_pack)
    project_root = tmp_path / "click-through-project"
    choices = iter((str(project_root), str(external_pack)))

    def select(*_args: object, **_kwargs: object) -> str:
        return next(choices)

    monkeypatch.setattr(main_window, "_select_path", select)
    unexpected_dialogs: list[str] = []
    modal_guard = QTimer()

    def dismiss_unexpected_message() -> None:
        modal = application.activeModalWidget()
        if isinstance(modal, QMessageBox):
            unexpected_dialogs.append(f"{modal.windowTitle()}: {modal.text()}")
            modal.reject()

    modal_guard.timeout.connect(dismiss_unexpected_message)
    modal_guard.start(20)
    created: list[main_window.MainWindow] = []

    def click_navigation(window: main_window.MainWindow, action: QAction, index: int) -> None:
        button = window.workspace_toolbar.widgetForAction(action)
        assert button is not None and button.isVisible() and button.isEnabled()
        QTest.mouseClick(button, Qt.MouseButton.LeftButton)
        application.processEvents()
        assert window.workspaces.currentIndex() == index

    try:
        window = main_window.MainWindow(initial_path=None, home=home)
        created.append(window)
        window.show()
        application.processEvents()
        assert window.workspaces.currentIndex() == 3
        assert window.workspaces.currentWidget() is window.landing_page
        assert window.new_project_action.shortcut().toString() == "Ctrl+N"
        assert window.open_project_action.shortcut().toString() == "Ctrl+O"
        assert window.add_project_pack_action.shortcut().isEmpty()
        assert window.create_action.shortcut().isEmpty()

        def enter_project_name() -> None:
            dialog = application.activeModalWidget()
            if isinstance(dialog, QInputDialog):
                editor = dialog.findChild(QLineEdit)
                assert editor is not None
                editor.selectAll()
                QTest.keyClicks(editor, "Click-through project")
                dialog.accept()

        QTimer.singleShot(20, enter_project_name)
        new_project = window.landing_page.new_project_button
        assert new_project.isVisible() and new_project.isEnabled()
        QTest.mouseClick(new_project, Qt.MouseButton.LeftButton)
        assert window.project_file is not None
        assert window.project_file.path == project_root / PROJECT_FILE_NAME
        assert window.project_file.name == "Click-through project"
        assert window.workspaces.currentIndex() == 2
        assert window.project is None

        import_button = window.project_overview.import_pack_button
        window.project_overview.scroll_area.ensureWidgetVisible(import_button)
        QTest.mouseClick(import_button, Qt.MouseButton.LeftButton)
        installed = library / "local" / "generic_cube" / "0.1.0"
        _assert_association(window, home, installed, library)
        assert window.workspaces.currentIndex() == 0
        assert window.viewport.isVisible()
        inspector_dock = window._authoring_docks[1]
        document_dock = window._authoring_docks[2]
        assert inspector_dock.isVisible()
        assert window.properties.isVisible()
        metadata_button = next(
            button
            for button in window.properties.findChildren(QPushButton)
            if button.text() == "Apply metadata"
        )
        assert metadata_button.isVisible() and metadata_button.isEnabled()
        assert window.project is not None
        name_editor = next(
            editor
            for editor in window.properties.findChildren(QLineEdit)
            if editor.text() == window.project.pack.manifest.name
        )
        name_editor.selectAll()
        QTest.keyClicks(name_editor, "Edited through the Inspector")
        window.properties_scroll.ensureWidgetVisible(metadata_button)
        QTest.mouseClick(metadata_button, Qt.MouseButton.LeftButton)
        assert window.project.dirty
        assert window.project.pack.manifest.name == "Edited through the Inspector"
        save_button = window.document_toolbar.widgetForAction(window.save_action)
        assert save_button is not None and save_button.isVisible() and save_button.isEnabled()
        QTest.mouseClick(save_button, Qt.MouseButton.LeftButton)
        assert not window.project.dirty
        assert (
            RobotPackLoader().load(installed).pack.manifest.name == "Edited through the Inspector"
        )

        assert document_dock.isVisible()
        document_dock.toggleViewAction().trigger()
        assert document_dock.isHidden()
        dock_preferences = {dock: not dock.isHidden() for dock in window._authoring_docks}
        click_navigation(window, window.project_workspace_action, 2)
        assert window.project_dock.isVisible() and inspector_dock.isHidden()
        runtime_button = window.project_overview.runtime_button
        window.project_overview.scroll_area.ensureWidgetVisible(runtime_button)
        assert runtime_button.isVisible() and runtime_button.isEnabled()
        QTest.mouseClick(runtime_button, Qt.MouseButton.LeftButton)
        assert window.workspaces.currentIndex() == 1
        assert inspector_dock.isHidden() and document_dock.isHidden()
        click_navigation(window, window.robot_pack_workspace_action, 0)
        assert {dock: not dock.isHidden() for dock in window._authoring_docks} == dock_preferences
        click_navigation(window, window.project_workspace_action, 2)
        QTest.mouseClick(runtime_button, Qt.MouseButton.LeftButton)
        assert window.workspaces.currentIndex() == 1

        workspace = window.runtime_workspace
        assert workspace.settings.isVisible() and workspace.settings.isEnabled()
        workspace.backend.setCurrentIndex(workspace.backend.findData("mock"))
        workspace.viewer.setChecked(False)
        workspace.gap.set_value_si(0.0)
        workspace.duration.setValue(4.0)
        workspace.speed.setValue(2.0)
        QTest.mouseClick(workspace.validate_button, Qt.MouseButton.LeftButton)
        assert workspace.readiness_label.text() == "Runtime preflight passed"
        assert workspace.start_button.isEnabled()
        QTest.mouseClick(workspace.start_button, Qt.MouseButton.LeftButton)
        first = workspace.inspector
        assert first is not None
        _wait_until(lambda: bool(first.events.model.events))
        assert workspace.is_running and first.is_running
        assert first.last_error is None
        assert first._latest_frame is not None
        assert first._latest_frame.metrics.module_count_total == 2
        assert first.events.model.events
        assert first.stop_button.isVisible() and first.stop_button.isEnabled()
        QTest.mouseClick(first.stop_button, Qt.MouseButton.LeftButton)
        _wait_until(lambda: not workspace.is_running)
        assert not first.is_running and first.last_error is None

        QTest.mouseClick(workspace.back_button, Qt.MouseButton.LeftButton)
        assert workspace.pages.currentWidget() is workspace.setup_page
        workspace.duration.setValue(0.05)
        workspace.speed.setValue(10.0)
        QTest.mouseClick(workspace.start_button, Qt.MouseButton.LeftButton)
        second = workspace.inspector
        assert second is not None and second is not first
        _wait_until(lambda: not workspace.is_running)
        assert not second.is_running and second.last_error is None
        assert second._latest_frame is not None
        assert 0 < second._latest_frame.metrics.time_s <= 0.05
        assert second._latest_frame.scenario is not None
        assert second._latest_frame.scenario.phase is ReconfigurationPhase.COMPLETE
        assert second.events.model.events
        assert not second.stop_button.isEnabled()
        click_navigation(window, window.robot_pack_workspace_action, 0)
        assert {dock: not dock.isHidden() for dock in window._authoring_docks} == dock_preferences
        QTest.mouseClick(save_button, Qt.MouseButton.LeftButton)
        saved = StudioProjectFile.open(project_root, home=home)
        run = saved.load_run("default")
        assert run.settings.backend == "mock" and not run.settings.viewer_enabled
        assert run.settings.duration_s == pytest.approx(0.05)
        assert run.settings.real_time_factor == 10.0
        assert window.close()

        reopened = main_window.MainWindow(initial_path=saved.path, home=home)
        created.append(reopened)
        reopened.show()
        application.processEvents()
        _assert_association(reopened, home, installed, library)
        assert reopened.project is not None
        assert reopened.project.pack.manifest.name == "Edited through the Inspector"
        restored = reopened.runtime_workspace.launch_config()
        assert restored.backend == "mock" and not restored.viewer_enabled
        assert restored.duration_s == pytest.approx(0.05)
        assert restored.real_time_factor == 10.0
        assert _contents(external_pack) == source_before
        assert not unexpected_dialogs
    finally:
        modal_guard.stop()
        for current in created:
            assert current.runtime_workspace.stop_and_wait()
            current.project = None
            current.project_file = None
            current.runtime_workspace.configure_project(None)
            current.close()
            current.deleteLater()
        application.processEvents()


def test_open_empty_project_retains_saved_hidden_inspector_when_a_robot_is_imported(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    clean_window_preferences: QSettings,
    tmp_path: Path,
    external_pack: Path,
    home: Path,
    library: Path,
) -> None:
    monkeypatch.setattr(main_window, "RobotViewport", _ViewportStub)
    seed_project = (
        StudioProjectFile.create(tmp_path / "layout-project", "Authoring layout", external_pack)
        .save_run(
            "default",
            RuntimeInspectorConfig(external_pack, backend="mock", view_id="module_topology"),
        )
        .save()
    )
    seed = main_window.MainWindow(initial_path=seed_project.path, home=home)
    seed.show()
    application.processEvents()
    assert seed.workspaces.currentIndex() == 0
    assert seed._authoring_docks[1].isVisible()
    seed._authoring_docks[1].hide()
    assert seed.close()
    seed.deleteLater()
    application.processEvents()
    assert clean_window_preferences.contains("windows/studio/dock_state")
    project = StudioProjectFile.create(tmp_path / "empty-project", "Saved empty project", home=home)
    window = main_window.MainWindow(initial_path=project.path, home=home)
    try:
        window.show()
        application.processEvents()
        assert window.workspaces.currentIndex() == 2
        assert window._add_project_pack(external_pack)
        _assert_association(window, home, library / "local" / "generic_cube" / "0.1.0", library)
        assert window.workspaces.currentIndex() == 0
        assert window.viewport.isVisible()
        assert window._authoring_docks[1].isHidden()
    finally:
        window.project = None
        window.project_file = None
        window.runtime_workspace.configure_project(None)
        window.close()
        window.deleteLater()
        application.processEvents()
