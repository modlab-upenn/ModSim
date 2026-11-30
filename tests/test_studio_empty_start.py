"""The landing page requires a project before importing a robot without a GPU."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
from collections.abc import Callable, Iterator
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyvistaqt")

from PySide6.QtCore import QSettings, Signal
from PySide6.QtGui import QAction, QFont
from PySide6.QtWidgets import (
    QApplication,
    QDialog,
    QDialogButtonBox,
    QLabel,
    QLineEdit,
    QPushButton,
    QStyle,
    QStyleOptionFrame,
    QWidget,
)

from modsim_robotics.importers import ImportedRobotAsset
from modsim_robotics.robot_packs import ModuleType, RobotPackLoader, ValidationProfile
from modsim_robotics_studio import _window_sizing, main_window
from modsim_robotics_studio.appearance import theme_manager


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


@pytest.fixture(autouse=True)
def local_settings(
    application: QApplication, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    settings = QSettings(str(tmp_path / "studio.ini"), QSettings.Format.IniFormat)

    def selected_settings(*_args: object, **_kwargs: object) -> QSettings:
        return settings

    monkeypatch.setattr(_window_sizing, "QSettings", selected_settings)
    monkeypatch.setattr(main_window, "QSettings", selected_settings)
    monkeypatch.setattr(theme_manager(), "_settings", settings)


@pytest.fixture
def builder(
    application: QApplication, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> Iterator[main_window.MainWindow]:
    monkeypatch.setattr(main_window, "RobotViewport", _ViewportStub)
    window = main_window.MainWindow(initial_path=None, home=tmp_path / "modsim-home")
    window.show()
    application.processEvents()
    try:
        yield window
    finally:
        window.project = None
        window.project_file = None
        window.runtime_workspace.configure_project(None)
        window.close()
        window.deleteLater()
        application.processEvents()


@pytest.fixture
def urdf(tmp_path: Path) -> Path:
    path = tmp_path / "practice_cube.urdf"
    path.write_text(
        '<robot name="practice_cube"><link name="base_link">'
        '<inertial><mass value="1"/></inertial>'
        '<visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>'
        "</link></robot>",
        encoding="utf-8",
    )
    return path


def _button(parent: QWidget, text: str) -> QPushButton:
    return next(button for button in parent.findChildren(QPushButton) if button.text() == text)


def _file_selection(*paths: str) -> Callable[..., str]:
    choices = iter(paths)

    def select(*_args: object, **_kwargs: object) -> str:
        return next(choices)

    return select


@pytest.mark.parametrize("point_size", [9, 14, 18])
def test_builder_fits_a_small_screen_without_clipping_action_labels(
    application: QApplication, monkeypatch: pytest.MonkeyPatch, tmp_path: Path, point_size: int
) -> None:
    original = QFont(application.font())
    manager = theme_manager()
    enlarged = QFont(original)
    enlarged.setPointSize(point_size)
    application.setFont(enlarged)
    manager._apply()
    monkeypatch.setattr(main_window, "RobotViewport", _ViewportStub)
    window = main_window.MainWindow(home=tmp_path / "modsim-home")
    try:
        window.resize(800, 600)
        window.show()
        application.processEvents()
        assert window.width() <= 800 and window.height() <= 600
        welcome = window.workspaces.currentWidget()
        assert welcome is window.landing_page
        for title in ("New Project", "Open Project"):
            button = _button(welcome, title)
            assert button.width() >= button.minimumSizeHint().width()
            assert button.height() >= button.minimumSizeHint().height()
        for action in window.findChildren(QAction):
            assert not action.text().endswith(("…", "...")), action.text()
    finally:
        window.close()
        window.deleteLater()
        application.setFont(original)
        manager._apply()
        application.processEvents()


def test_metadata_rows_and_editors_fit_an_enlarged_font(application: QApplication) -> None:
    editor = main_window._MetadataEditor({"label": "front"})
    font = QFont(editor.font())
    font.setPointSize(18)
    editor.setFont(font)
    editor.resize(600, 300)
    try:
        editor.show()
        application.processEvents()
        table = editor.table
        item = table.item(0, 1)
        assert item is not None
        table.editItem(item)
        application.processEvents()
        cell = table.findChild(QLineEdit)
        assert cell is not None
        option = QStyleOptionFrame()
        cell.initStyleOption(option)
        content = cell.style().subElementRect(QStyle.SubElement.SE_LineEditContents, option, cell)
        assert table.rowHeight(0) >= cell.fontMetrics().height()
        assert content.height() >= cell.fontMetrics().height()
    finally:
        editor.close()
        editor.deleteLater()
        application.processEvents()


def test_blank_landing_blocks_robot_import_without_opening_dialogs_or_writing_home(
    builder: main_window.MainWindow,
    urdf: Path,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    landing = builder.landing_page
    assert builder.workspaces.currentWidget() is landing
    assert {button.text() for button in landing.findChildren(QPushButton)} == {
        "New Project",
        "Open Project",
    }
    before = set(tmp_path.rglob("*"))

    def forbidden_dialog(*_args: object, **_kwargs: object) -> str:
        pytest.fail("A project is required before any robot import dialog")

    monkeypatch.setattr(main_window, "_select_path", forbidden_dialog)
    builder._create_from_urdf_dialog()
    builder._open_dialog()
    builder.open_robot_pack(urdf.parent / "missing_pack")
    assert builder.project_file is None and builder.project is None
    assert builder.workspaces.currentWidget() is landing
    assert not builder.create_action.isEnabled() and not builder.open_action.isEnabled()
    assert not builder.save_action.isEnabled() and not builder.export_action.isEnabled()
    assert set(tmp_path.rglob("*")) == before
    assert not (tmp_path / "modsim-home").exists()


@pytest.mark.parametrize("cancel_at", ("urdf", "identity"))
def test_project_overview_survives_cancelled_first_import(
    builder: main_window.MainWindow,
    urdf: Path,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    cancel_at: str,
) -> None:
    assert builder.create_project(tmp_path / "project", "First robot")
    project_file = builder.project_file
    welcome = builder.workspaces.currentWidget()
    assert welcome is builder.project_overview
    assert _button(welcome, "Import Robot Pack").isEnabled()
    create = _button(welcome, "Import URDF")
    assert create.isEnabled()
    assert builder.save_action.isEnabled() and not builder.export_action.isEnabled()
    original_files = set(tmp_path.rglob("*"))
    monkeypatch.setattr(
        main_window,
        "_select_path",
        _file_selection("" if cancel_at == "urdf" else str(urdf)),
    )

    def cancel_identity(_name: str) -> None:
        return None

    monkeypatch.setattr(builder, "_choose_urdf_identity", cancel_identity)

    create.click()

    assert builder.project is None
    assert builder.project_file is project_file
    assert builder.workspaces.currentWidget() is welcome
    assert builder.project_tree.topLevelItemCount() == 1
    assert builder.save_action.isEnabled() and not builder.export_action.isEnabled()
    assert set(tmp_path.rglob("*")) == original_files
    assert isinstance(builder.viewport, _ViewportStub) and builder.viewport.rendered is None


def test_first_urdf_import_becomes_an_editable_saved_pack(
    builder: main_window.MainWindow,
    urdf: Path,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    assert builder.create_project(tmp_path / "project", "First robot")
    destination = tmp_path / "modsim-home/robot_packs/local/practice_cube/0.1.0"
    monkeypatch.setattr(main_window, "_select_path", _file_selection(str(urdf)))

    def choose_identity(_name: str) -> tuple[str, str, str]:
        return "practice_cube", "0.1.0", "Practice cube"

    monkeypatch.setattr(builder, "_choose_urdf_identity", choose_identity)
    builder.project_overview.import_urdf_button.click()

    project = builder.project
    assert project is not None and project.loaded.root == destination
    assert project.validate(ValidationProfile.AUTHORING).valid
    assert builder.preview_stack.currentWidget() is builder.viewport
    assert builder.save_action.isEnabled() and builder.export_action.isEnabled()
    assert builder.project_tree.topLevelItemCount() == 1
    assert builder.project_file is not None and builder.project_file.default_run is not None
    assert isinstance(builder.viewport, _ViewportStub)
    assert builder.viewport.rendered is not None
    asset, module = builder.viewport.rendered
    assert asset.root_links == ("base_link",) and module.root_link == "base_link"

    # Edit the newly imported document through its real Inspector controls,
    # then exercise Save and reload the on-disk pack independently.
    name = builder.properties.findChildren(QLineEdit)[0]
    name.setText("My first RobotPack")
    _button(builder.properties, "Apply metadata").click()
    assert builder.project is not None and builder.project.dirty
    builder.save_action.trigger()

    assert builder.project is not None and not builder.project.dirty
    reloaded = RobotPackLoader().load(destination)
    assert reloaded.pack.manifest.name == "My first RobotPack"
    assert reloaded.pack == builder.project.pack


@pytest.mark.parametrize("occupied", [False, True])
def test_import_identity_shows_library_destination_and_blocks_invalid_or_existing_targets(
    application: QApplication,
    builder: main_window.MainWindow,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    occupied: bool,
) -> None:
    assert builder.create_project(tmp_path / "project", "Import identity")
    library = tmp_path / "modsim-home/robot_packs"
    destination = library / "local/practice_cube/0.1.0"
    if occupied:
        destination.mkdir(parents=True)
    before = set(tmp_path.rglob("*"))

    def inspect(dialog: main_window._FormDialog) -> int:
        dialog.show()
        application.processEvents()
        identifier, name, version = dialog.findChildren(QLineEdit)
        buttons = dialog.findChild(QDialogButtonBox)
        assert buttons is not None
        confirm = buttons.button(QDialogButtonBox.StandardButton.Ok)
        assert confirm is not None and confirm.text() == "Import URDF"
        assert confirm.isEnabled() is not occupied
        labels = [label.text() for label in dialog.findChildren(QLabel)]
        assert (
            any("already installed" in label for label in labels)
            if occupied
            else str(destination) in labels
        )
        assert identifier.text() == "practice_cube" and name.text() == "Practice Cube"
        identifier.setText("different_cube")
        version.setText("0.2.0")
        application.processEvents()
        assert confirm.isEnabled()
        assert str(library / "local/different_cube/0.2.0") in [
            label.text() for label in dialog.findChildren(QLabel)
        ]
        version.setText("../invalid")
        assert not confirm.isEnabled()
        dialog.reject()
        return int(QDialog.DialogCode.Rejected)

    monkeypatch.setattr(main_window._FormDialog, "exec", inspect)
    assert builder._choose_urdf_identity("Practice Cube") is None
    assert set(tmp_path.rglob("*")) == before
