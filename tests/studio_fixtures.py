"""Explicit opt-in helpers for Studio tests; core collection does not import Qt."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path
from typing import TYPE_CHECKING

import pytest
from PySide6.QtCore import QSettings, Signal
from PySide6.QtWidgets import QApplication, QWidget

if TYPE_CHECKING:
    from modsim_robotics.importers import ImportedRobotAsset
    from modsim_robotics.robot_packs import ModuleType
    from modsim_robotics_studio.main_window import MainWindow


class ViewportStub(QWidget):
    """Expose Builder viewport signals without creating VTK or a GPU context."""

    entity_selected = Signal(str, str)

    def render_module(self, asset: ImportedRobotAsset, module: ModuleType) -> None:
        pass

    def set_layer_visibility(self, **_kwargs: bool) -> None:
        pass

    def select_entity(self, *_args: str) -> None:
        pass

    def fit_module(self) -> None:
        pass


class RenderedViewportStub(ViewportStub):
    """Record the selected mechanical asset for project/import assertions."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.rendered: tuple[ImportedRobotAsset, ModuleType] | None = None

    def render_module(self, asset: ImportedRobotAsset, module: ModuleType) -> None:
        self.rendered = asset, module


class CountingViewportStub(ViewportStub):
    """Count explicit redraws for appearance and display-unit tests."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.render_count = 0

    def render_module(self, asset: ImportedRobotAsset, module: ModuleType) -> None:
        self.render_count += 1


class ClearingViewportStub(ViewportStub):
    """Provide the optional no-op scene-release hook for project lifecycle tests."""

    def clear_scene(self) -> None:
        pass


def _application() -> QApplication:
    existing = QApplication.instance()
    return existing if isinstance(existing, QApplication) else QApplication([])


@pytest.fixture(scope="module")
def application() -> QApplication:
    """Reuse Qt's application with the existing per-module fixture lifetime."""
    return _application()


@pytest.fixture(scope="module")
def application_with_events() -> Iterator[QApplication]:
    """Retain module-scope application cleanup for runtime-widget test modules."""
    selected = _application()
    yield selected
    selected.processEvents()


@pytest.fixture(autouse=True)
def local_settings(
    application: QApplication, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Isolate window geometry and theme preferences for importing test modules."""
    from modsim_robotics_studio import _window_sizing, main_window
    from modsim_robotics_studio.appearance import theme_manager

    settings = isolated_window_settings(monkeypatch, tmp_path / "studio.ini")
    monkeypatch.setattr(main_window, "QSettings", _window_sizing.QSettings)
    monkeypatch.setattr(theme_manager(), "_settings", settings)


def isolated_window_settings(monkeypatch: pytest.MonkeyPatch, path: Path) -> QSettings:
    """Replace only sizing preferences, preserving each caller's additional policy."""
    from modsim_robotics_studio import _window_sizing

    settings = QSettings(str(path), QSettings.Format.IniFormat)

    def selected_settings(*_args: object, **_kwargs: object) -> QSettings:
        return settings

    monkeypatch.setattr(_window_sizing, "QSettings", selected_settings)
    return settings


def discard_window(window: MainWindow) -> None:
    """Discard deliberately unsaved fixture documents before scheduling deletion.

    The caller retains execution shutdown and deferred-event processing so their
    test-specific assertions and cleanup ordering remain unchanged.
    """
    window.project = None
    window.project_file = None
    window.runtime_workspace.configure_project(None)
    window.close()
    window.deleteLater()


def edit_project_interpreter(window: MainWindow, value: str) -> None:
    """Accept the real project-settings dialog with one interpreter edit."""

    from modsim_robotics_studio.project_settings_dialog import ProjectSettingsDialog

    def edit(dialog: ProjectSettingsDialog) -> int:
        dialog.isaacsim_python.setText(value)
        dialog.accept()
        return dialog.result()

    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(ProjectSettingsDialog, "exec", edit)
        window.project_settings_action.trigger()
