"""Project files, named runs, and pack editing stay independent in the Studio shell."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
import shutil
from collections.abc import Callable, Iterator
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyvistaqt")

from PySide6.QtCore import QSettings, Signal
from PySide6.QtWidgets import (
    QApplication,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QTreeWidgetItem,
    QWidget,
)

from modsim_robotics.importers import ImportedRobotAsset
from modsim_robotics.robot_packs import ModuleType
from modsim_robotics.runtime.inspector_runner import RuntimeInspectorConfig
from modsim_robotics.user_data import library_pack_destination
from modsim_robotics_studio import _window_sizing, main_window
from modsim_robotics_studio.project_file import PROJECT_FILE_NAME, StudioProjectFile


class _ViewportStub(QWidget):
    entity_selected = Signal(str, str)

    def render_module(self, _asset: ImportedRobotAsset, _module: ModuleType) -> None:
        pass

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
def reported_errors() -> list[tuple[str, str]]:
    return []


@pytest.fixture
def windows(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    reported_errors: list[tuple[str, str]],
) -> Iterator[Callable[[], main_window.MainWindow]]:
    def capture_error(_self: main_window.MainWindow, title: str, error: BaseException) -> None:
        reported_errors.append((title, str(error)))

    def cancel_question(*_args: object, **_kwargs: object) -> QMessageBox.StandardButton:
        return QMessageBox.StandardButton.Cancel

    def second_name(*_args: object, **_kwargs: object) -> tuple[str, bool]:
        return "second", True

    preferences = QSettings(str(tmp_path / "studio-window.ini"), QSettings.Format.IniFormat)

    def local_settings(*_args: object, **_kwargs: object) -> QSettings:
        return preferences

    monkeypatch.setattr(_window_sizing, "QSettings", local_settings)
    monkeypatch.setattr(main_window, "RobotViewport", _ViewportStub)
    monkeypatch.setattr(main_window.MainWindow, "_show_error", capture_error)
    monkeypatch.setattr(main_window.QMessageBox, "question", cancel_question)
    monkeypatch.setattr(main_window.QInputDialog, "getText", second_name)
    created: list[main_window.MainWindow] = []

    def create() -> main_window.MainWindow:
        window = main_window.MainWindow(initial_path=None, home=tmp_path / "local-home")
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
def pack(tmp_path: Path, example_pack_dir: Path) -> Path:
    destination = tmp_path / "first_cube"
    shutil.copytree(example_pack_dir, destination)
    manifest = destination / "robot_pack.yaml"
    text = manifest.read_text()
    text = text.replace(
        "\nassets:\n",
        "\n  - id: alternate_view\n    name: Alternative inspection\n"
        "    builder: module_topology_graph\n    modes: [runtime]\n"
        "    default: false\n    configuration: {}\n\nassets:\n",
    )
    manifest.write_text(text)
    return destination


def _project(tmp_path: Path, pack: Path, *, name: str = "Saved work") -> StudioProjectFile:
    project = StudioProjectFile.create(tmp_path / name.replace(" ", "_"), name, pack)
    return project.save_run(
        "default",
        RuntimeInspectorConfig(
            pack_path=pack,
            backend="mock",
            view_id="module_topology",
            duration_s=8.0,
        ),
    ).save()


@pytest.mark.parametrize("manifest", [False, True])
def test_legacy_pack_target_is_rejected_without_an_active_project(
    windows: Callable[[], main_window.MainWindow],
    pack: Path,
    reported_errors: list[tuple[str, str]],
    manifest: bool,
) -> None:
    window = windows()
    window.open_project(pack / "robot_pack.yaml" if manifest else pack)
    assert window.project_file is None
    assert window.project is None
    assert window.workspaces.currentIndex() == 3
    assert window.workspaces.currentWidget() is window.landing_page
    assert not (pack / PROJECT_FILE_NAME).exists()
    assert len(reported_errors) == 1
    assert "project" in reported_errors[0][1].lower()


def _node(window: main_window.MainWindow, kind: str, identifier: str = "") -> QTreeWidgetItem:
    pending = [
        window.project_tree.topLevelItem(i) for i in range(window.project_tree.topLevelItemCount())
    ]
    while pending:
        item = pending.pop()
        if item is None:
            continue
        if (
            item.data(0, main_window._KIND_ROLE) == kind
            and item.data(0, main_window._ID_ROLE) == identifier
        ):
            return item
        pending.extend(item.child(index) for index in range(item.childCount()))
    raise AssertionError(f"missing explorer node: {kind}/{identifier}")


def test_empty_create_and_open_restore_manifest_without_an_implicit_pack(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    assert window.create_project(tmp_path / "empty", "Empty experiment")
    assert window.project_file is not None and window.project is None
    assert not window.project_file.robot_packs and not window.project_file.runs
    assert window.workspaces.currentWidget() is window.project_overview
    path = window.project_file.path
    assert path.name == PROJECT_FILE_NAME and path.is_file()
    assert not (path.parent / "robot_packs").exists()
    root = _node(window, "studio_project")
    assert {root.child(i).text(0) for i in range(root.childCount())} == {
        "Robot Packs",
        "Runs",
        "Scripts",
        "Results",
    }
    reopened = windows()
    reopened.open_project(path.parent)
    assert reopened.project_file is not None and reopened.project_file.path == path
    assert reopened.project is None
    assert reopened.workspaces.currentWidget() is reopened.project_overview
    assert not reported_errors


def test_create_from_current_pack_starts_fresh_until_an_explicit_library_import(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    assert window.create_project(tmp_path / "previous-project", "Previous work")
    window.open_robot_pack(pack)
    installed = library_pack_destination("generic_cube", "0.1.0", tmp_path / "local-home")
    assert window.project is not None and window.project_file is not None
    assert window.project.loaded.root == installed
    original_manifest = (pack / "robot_pack.yaml").read_bytes()
    assert window.create_project(tmp_path / "experiment", "Docking study")
    project = window.project_file
    assert project is not None and not project.dirty
    assert not project.robot_packs and not project.runs and project.default_run is None
    assert window.project is None
    assert window.workspaces.currentWidget() is window.project_overview
    assert window.runtime_workspace.selected_run_id is None
    assert not (project.root / "robot_packs").exists()

    assert window._add_project_pack(installed)
    saved = StudioProjectFile.open(project.path, home=tmp_path / "local-home")
    assert saved.default_run == "default" and set(saved.runs) == {"default"}
    run = saved.load_run("default")
    assert saved.resolve_pack(run.robot_pack) == installed
    assert window.project is not None and window.project.loaded.root == installed
    assert installed != pack and (installed / "robot_pack.yaml").is_file()
    assert run.to_runtime_config(installed) == window.runtime_workspace.launch_config()
    assert (pack / "robot_pack.yaml").read_bytes() == original_manifest
    assert not (project.root / "robot_packs").exists()
    assert not reported_errors


def test_save_close_reopen_restores_literal_runtime_settings_and_selected_view(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    project = _project(tmp_path, pack)
    window.open_project(project.path)
    workspace = window.runtime_workspace
    workspace.backend.setCurrentIndex(workspace.backend.findData("mock"))
    workspace.model_view.setCurrentIndex(workspace.model_view.findData("alternate_view"))
    workspace.timestep.setValue(0.0035)
    workspace.duration.setValue(17.25)
    expected = workspace.launch_config()
    assert workspace.has_unsaved_runtime_changes
    assert window.save_project()
    saved = StudioProjectFile.open(project.path).load_run("default")
    assert saved.to_runtime_config(pack) == expected
    assert saved.settings.dt_s == 0.0035 and saved.settings.duration_s == 17.25
    assert saved.settings.view_id == "alternate_view"
    assert window.close()
    reopened = windows()
    reopened.open_project(project.path)
    assert reopened.project is not None and reopened.project.loaded.root == pack
    assert reopened.runtime_workspace.launch_config() == expected
    assert not reopened.runtime_workspace.has_unsaved_runtime_changes
    assert not reported_errors


def test_project_explorer_run_and_script_double_clicks_dispatch_without_execution(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_errors: list[tuple[str, str]],
) -> None:
    project = _project(tmp_path, pack)
    script = project.root / "scripts/control.py"
    script.write_text("raise AssertionError('tree activation must not execute scripts')\n")
    project = (
        project.save_run(
            "second",
            RuntimeInspectorConfig(
                pack_path=pack,
                backend="mock",
                duration_s=11.5,
            ),
            name="Second experiment",
        )
        .with_default_run("default")
        .save()
    )
    window = windows()
    window.open_project(project.path)
    assert window.project is not None
    active_pack = _node(window, "pack", window.project.pack.id)
    assert {active_pack.child(index).text(0) for index in range(active_pack.childCount())} >= {
        "Assets",
        "Model Views",
        "Connector Types",
        "Module Types",
    }
    run = _node(window, "project_run", "second")
    assert run.text(0) == "Second experiment"
    window.project_tree.itemDoubleClicked.emit(run, 0)
    assert window.workspaces.currentIndex() == 1
    assert window.runtime_workspace.launch_config().duration_s == 11.5
    opened: list[Path | None] = []
    monkeypatch.setattr(window.runtime_workspace, "edit_project_script", opened.append)
    window.project_tree.itemDoubleClicked.emit(
        _node(window, "project_script", "scripts/control.py"), 0
    )
    assert opened == [script]
    assert not reported_errors


def test_selecting_another_pack_creates_a_new_run_without_overwriting_the_old_one(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    project = _project(tmp_path, pack)
    old_run = project.load_run("default")
    other = tmp_path / "second_cube"
    shutil.copytree(pack, other)
    manifest = other / "robot_pack.yaml"
    manifest.write_text(manifest.read_text().replace("id: generic_cube\n", "id: second_cube\n", 1))
    window = windows()
    window.open_project(project.path)
    assert window._add_project_pack(other)
    installed = library_pack_destination("second_cube", "0.1.0", tmp_path / "local-home")
    assert window.project is not None and window.project.loaded.root == installed
    assert installed != other
    second_id = window.runtime_workspace.selected_run_id
    assert second_id is not None and second_id != "default"
    associated = StudioProjectFile.open(project.path, home=tmp_path / "local-home")
    assert associated.default_run == second_id
    assert set(associated.runs) == {"default", second_id}
    assert associated.load_run("default") == old_run
    assert associated.resolve_pack(associated.load_run(second_id).robot_pack) == installed
    window.runtime_workspace.duration.setValue(19.75)
    assert window.save_project()
    saved = StudioProjectFile.open(project.path, home=tmp_path / "local-home")
    assert saved.load_run("default") == old_run
    second = saved.load_run(second_id)
    assert second.settings.duration_s == 19.75
    assert second.robot_pack != old_run.robot_pack
    assert saved.resolve_pack(second.robot_pack) == installed
    window._select_project_pack(old_run.robot_pack)
    assert window.project is not None and window.project.loaded.root == pack
    assert StudioProjectFile.open(project.path).load_run("default") == old_run
    assert not reported_errors


def test_cancelled_close_keeps_unsaved_project_and_runtime_state(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
) -> None:
    window = windows()
    project = _project(tmp_path, pack)
    window.open_project(project.path)
    document = window.project
    window.runtime_workspace.duration.setValue(23.0)
    assert window.runtime_workspace.has_unsaved_runtime_changes
    assert not window.close()
    assert window.isVisible() and window.project is document
    assert window.project_file is not None and window.project_file.path == project.path
    assert window.runtime_workspace.launch_config().duration_s == 23.0
    assert StudioProjectFile.open(project.path).load_run("default").settings.duration_s == 8.0


@pytest.mark.parametrize(
    "pack_choice",
    [
        None,
        QMessageBox.StandardButton.Save,
        QMessageBox.StandardButton.Discard,
        QMessageBox.StandardButton.Cancel,
    ],
)
def test_cross_pack_run_switch_confirms_each_draft_once_and_keeps_discarded_run_unsaved(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_errors: list[tuple[str, str]],
    pack_choice: QMessageBox.StandardButton | None,
) -> None:
    project = _project(tmp_path, pack)
    other = Path(shutil.copytree(pack, tmp_path / "second_cube"))
    project = (
        project.add_pack(other, ref="other")
        .save_run(
            "second",
            RuntimeInspectorConfig(other, backend="mock", duration_s=16.0),
            robot_pack="other",
        )
        .with_default_run("default")
        .save()
    )
    window = windows()
    window.open_project(project.path)
    assert window.project is not None
    original_name = window.project.pack.manifest.name
    if pack_choice is not None:
        manifest = window.project.pack.manifest
        window.project = window.project.update_manifest(
            name="Edited cube", version=manifest.version, description=manifest.description
        )
    workspace = window.runtime_workspace
    workspace.duration.setValue(23.0)
    questions: list[str] = []

    def answer(
        _parent: QWidget, title: str, *_args: object, **_kwargs: object
    ) -> QMessageBox.StandardButton:
        questions.append(title)
        if title == "Unsaved run configuration":
            return QMessageBox.StandardButton.Discard
        return pack_choice or QMessageBox.StandardButton.Cancel

    monkeypatch.setattr(main_window.QMessageBox, "question", answer)
    switched = workspace.select_saved_run("second")
    expected_questions = ["Unsaved run configuration"]
    if pack_choice is not None:
        expected_questions.append("Unsaved project changes")
    assert questions == expected_questions
    cancelled = pack_choice == QMessageBox.StandardButton.Cancel
    assert switched is not cancelled
    assert window.project.loaded.root == (pack if cancelled else other)
    assert workspace.selected_run_id == ("default" if cancelled else "second")
    assert workspace.launch_config().duration_s == (23.0 if cancelled else 16.0)
    assert workspace.has_unsaved_runtime_changes is cancelled
    assert window.project_file is not None
    assert window.project_file.load_run("default").settings.duration_s == 8.0
    assert StudioProjectFile.open(project.path).load_run("default").settings.duration_s == 8.0
    saved_pack = main_window.StudioProject.open(pack)
    assert saved_pack.pack.manifest.name == (
        "Edited cube" if pack_choice == QMessageBox.StandardButton.Save else original_name
    )
    assert not reported_errors


@pytest.mark.parametrize("target", ["project", "pack"])
def test_cancelled_open_preserves_pending_settings_and_current_document(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    target: str,
) -> None:
    original = _project(tmp_path, pack)
    other = StudioProjectFile.create(tmp_path / "other", "Other")
    window = windows()
    window.open_project(original.path)
    document = window.project
    window.runtime_workspace.duration.setValue(21.0)
    if target == "project":
        window.open_project(other.path)
    else:
        window.open_robot_pack(pack)
    assert window.project is document
    assert window.project_file is not None and window.project_file.path == original.path
    assert window.runtime_workspace.launch_config().duration_s == 21.0


def test_invalid_open_and_add_pack_leave_the_previous_project_intact(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    original = _project(tmp_path, pack)
    window = windows()
    window.open_project(original.path)
    document, project_file = window.project, window.project_file
    invalid = tmp_path / "invalid"
    invalid.mkdir()
    (invalid / PROJECT_FILE_NAME).write_text("schema_version: 'wrong'\nname: Invalid\n")
    window.open_project(invalid)
    assert window.project is document and window.project_file is project_file
    window._add_project_pack(tmp_path / "missing_pack")
    assert window.project is document and window.project_file is project_file
    assert len(reported_errors) == 2


def test_failed_creation_of_project_manifest_retains_the_previous_project_and_workspace(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_errors: list[tuple[str, str]],
) -> None:
    original = _project(tmp_path, pack)
    window = windows()
    window.open_project(original.path)
    document, project_file = window.project, window.project_file
    destination = tmp_path / "new_project"
    original_save = StudioProjectFile.save

    def failed_save(project: StudioProjectFile) -> StudioProjectFile:
        if project.root == destination:
            raise OSError("injected project-manifest write failure")
        return original_save(project)

    monkeypatch.setattr(StudioProjectFile, "save", failed_save)
    assert not window.create_project(destination, "New experiment")
    assert window.project is document and window.project_file is project_file
    assert window.runtime_workspace.launch_config().duration_s == 8.0
    assert window.runtime_workspace.saved_run.currentData() == "default"
    assert not (destination / PROJECT_FILE_NAME).exists()
    assert len(reported_errors) == 1


def test_failed_project_save_retains_pending_settings_and_original_disk_state(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_errors: list[tuple[str, str]],
) -> None:
    original = _project(tmp_path, pack)
    window = windows()
    window.open_project(original.path)
    document = window.project
    window.runtime_workspace.duration.setValue(18.0)

    def failed_save(_project: StudioProjectFile) -> StudioProjectFile:
        raise OSError("injected project save failure")

    monkeypatch.setattr(StudioProjectFile, "save", failed_save)
    assert not window.save_project()
    assert window.project is document
    assert window.project_file is not None and window.project_file.path == original.path
    assert window.project_file.dirty
    assert window.project_file.load_run("default").settings.duration_s == 18.0
    assert window.runtime_workspace.launch_config().duration_s == 18.0
    assert StudioProjectFile.open(original.path).load_run("default").settings.duration_s == 8.0
    assert len(reported_errors) == 1


def test_cancelled_run_name_prevents_save_and_keeps_the_form_draft(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    original = _project(tmp_path, pack)
    window = windows()
    window.open_project(original.path)
    workspace = window.runtime_workspace
    workspace.saved_run.setCurrentIndex(0)
    workspace.duration.setValue(27.0)

    def cancel_name(*_args: object, **_kwargs: object) -> tuple[str, bool]:
        return "", False

    monkeypatch.setattr(main_window.QInputDialog, "getText", cancel_name)
    assert not window.save_project()
    assert workspace.has_unsaved_runtime_changes
    assert workspace.launch_config().duration_s == 27.0
    assert StudioProjectFile.open(original.path).load_run("default").settings.duration_s == 8.0


def test_first_pack_added_to_empty_project_selects_and_saves_only_the_default_run(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_errors: list[tuple[str, str]],
) -> None:
    window = windows()
    assert window.create_project(tmp_path / "empty_then_pack", "Initially empty")
    naming_prompts: list[bool] = []
    questions: list[bool] = []

    def unexpected_name(*_args: object, **_kwargs: object) -> tuple[str, bool]:
        naming_prompts.append(True)
        return "unexpected", False

    def unexpected_question(*_args: object, **_kwargs: object) -> QMessageBox.StandardButton:
        questions.append(True)
        return QMessageBox.StandardButton.Cancel

    monkeypatch.setattr(main_window.QInputDialog, "getText", unexpected_name)
    monkeypatch.setattr(main_window.QMessageBox, "question", unexpected_question)
    assert window._add_project_pack(pack)
    installed = library_pack_destination("generic_cube", "0.1.0", tmp_path / "local-home")
    assert window.project is not None and window.project.loaded.root == installed
    assert window.runtime_workspace.selected_run_id == "default"
    assert window.project_file is not None and set(window.project_file.runs) == {"default"}
    opened = StudioProjectFile.open(window.project_file.path, home=tmp_path / "local-home")
    assert set(opened.runs) == {"default"} and opened.default_run == "default"
    assert opened.resolve_pack(opened.load_run("default").robot_pack) == installed
    assert not (opened.root / "robot_packs").exists()

    # Selecting the installed robot again reuses its association and saved run.
    assert window._add_project_pack(installed)
    assert window.runtime_workspace.selected_run_id == "default"
    assert window.project_file is not None and len(window.project_file.robot_packs) == 1
    assert window.save_project()
    opened = StudioProjectFile.open(window.project_file.path, home=tmp_path / "local-home")
    assert set(opened.runs) == {"default"} and opened.default_run == "default"
    assert opened.resolve_pack(opened.load_run("default").robot_pack) == installed
    assert naming_prompts == questions == []
    assert not reported_errors


def test_reopening_same_project_after_discard_restores_disk_settings(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_errors: list[tuple[str, str]],
) -> None:
    original = _project(tmp_path, pack)
    window = windows()
    window.open_project(original.path)
    workspace = window.runtime_workspace
    workspace.duration.setValue(31.5)
    assert workspace.has_unsaved_runtime_changes
    questions: list[str] = []

    def discard(
        _parent: QWidget, title: str, *_args: object, **_kwargs: object
    ) -> QMessageBox.StandardButton:
        questions.append(title)
        return QMessageBox.StandardButton.Discard

    monkeypatch.setattr(main_window.QMessageBox, "question", discard)
    window.open_project(original.root)
    assert questions == ["Unsaved project changes"]
    assert workspace.selected_run_id == "default"
    assert workspace.launch_config().duration_s == 8.0
    assert not workspace.has_unsaved_runtime_changes
    assert window.project_file is not None and not window.project_file.dirty
    assert StudioProjectFile.open(original.path).load_run("default").settings.duration_s == 8.0
    assert not reported_errors


def test_switching_pack_preserves_pending_project_metadata_without_a_save_prompt(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_errors: list[tuple[str, str]],
) -> None:
    original = _project(tmp_path, pack)
    other = tmp_path / "second_cube"
    shutil.copytree(pack, other)
    original = original.add_pack(other, ref="second_cube").save()
    window = windows()
    window.open_project(original.path)
    window.project_tree.setCurrentItem(_node(window, "studio_project"))
    name = next(
        field
        for field in window.properties.findChildren(QLineEdit)
        if field.accessibleName() == "Project name"
    )
    name.setText("Pending project metadata")
    next(
        button
        for button in window.properties.findChildren(QPushButton)
        if button.text() == "Apply project name"
    ).click()
    assert window.project_file is not None and window.project_file.dirty
    assert not window.runtime_workspace.has_unsaved_runtime_changes
    questions: list[bool] = []

    def unexpected_question(*_args: object, **_kwargs: object) -> QMessageBox.StandardButton:
        questions.append(True)
        return QMessageBox.StandardButton.Cancel

    monkeypatch.setattr(main_window.QMessageBox, "question", unexpected_question)
    window._select_project_pack("second_cube")
    assert questions == []
    assert window.project is not None and window.project.loaded.root == other
    assert window.project_file.name == "Pending project metadata" and window.project_file.dirty
    assert StudioProjectFile.open(original.path).name == original.name
    assert not reported_errors


def test_unsafe_unreferenced_script_rejects_open_before_replacing_the_current_project(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    reported_errors: list[tuple[str, str]],
) -> None:
    original = _project(tmp_path, pack)
    window = windows()
    window.open_project(original.path)
    document, project_file = window.project, window.project_file
    launch = window.runtime_workspace.launch_config()
    unsafe = StudioProjectFile.create(tmp_path / "unsafe_project", "Unsafe scripts")
    outside = tmp_path / "outside.py"
    marker = tmp_path / "executed.txt"
    outside.write_text(f"from pathlib import Path\nPath({str(marker)!r}).write_text('executed')\n")
    (unsafe.root / "scripts/linked.py").symlink_to(outside)
    assert not unsafe.runs

    window.open_project(unsafe.root)

    assert window.project is document and window.project_file is project_file
    assert window.runtime_workspace.selected_run_id == "default"
    assert window.runtime_workspace.launch_config() == launch
    assert len(reported_errors) == 1 and "symlink" in reported_errors[0][1]
    assert not marker.exists()


def test_deleting_last_run_survives_project_save_and_reopen(
    windows: Callable[[], main_window.MainWindow],
    tmp_path: Path,
    pack: Path,
    monkeypatch: pytest.MonkeyPatch,
    reported_errors: list[tuple[str, str]],
) -> None:
    project = _project(tmp_path, pack)
    window = windows()
    window.open_project(project.path)
    questions: list[str] = []

    def confirm_delete(
        _parent: QWidget, title: str, *_args: object, **_kwargs: object
    ) -> QMessageBox.StandardButton:
        questions.append(title)
        assert title == "Delete run configuration", f"Unexpected confirmation: {title}"
        return QMessageBox.StandardButton.Yes

    def unexpected_name(*_args: object, **_kwargs: object) -> tuple[str, bool]:
        pytest.fail("Saving an unchanged project must not ask to create a run")

    monkeypatch.setattr(main_window.QMessageBox, "question", confirm_delete)
    monkeypatch.setattr(main_window.QInputDialog, "getText", unexpected_name)
    window.runtime_workspace._delete_run()
    assert window.runtime_workspace.selected_run_id is None
    assert not window.runtime_workspace.has_unsaved_runtime_changes
    assert not (project.root / project.runs["default"]).exists()
    assert window.save_project()
    saved = StudioProjectFile.open(project.path)
    assert not saved.runs and saved.default_run is None

    reopened = windows()
    reopened.open_project(project.path)
    assert reopened.project is not None and reopened.project.loaded.root == pack
    assert reopened.project_file is not None
    assert not reopened.project_file.runs and reopened.project_file.default_run is None
    assert reopened.runtime_workspace.selected_run_id is None
    assert reopened.save_project()
    assert not StudioProjectFile.open(project.path).runs
    assert questions == ["Delete run configuration"]
    assert not reported_errors

    # A deliberate form edit can still create an explicitly named replacement.
    names: list[bool] = []

    def replacement_name(*_args: object, **_kwargs: object) -> tuple[str, bool]:
        names.append(True)
        return "Resumed simulation", True

    monkeypatch.setattr(main_window.QInputDialog, "getText", replacement_name)
    reopened.runtime_workspace.duration.setValue(19.5)
    assert reopened.save_project()
    saved = StudioProjectFile.open(project.path)
    assert set(saved.runs) == {"resumed_simulation"}
    assert saved.load_run("resumed_simulation").settings.duration_s == 19.5
    assert names == [True]
    assert questions == ["Delete run configuration"]
    assert not reported_errors
