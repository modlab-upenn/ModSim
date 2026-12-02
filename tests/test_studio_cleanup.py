"""Project summaries refresh on demand without filesystem work during editing."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyvistaqt")

from PySide6.QtCore import QCoreApplication, QEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QFormLayout, QLabel, QLineEdit
from tests.studio_fixtures import RenderedViewportStub
from tests.studio_fixtures import application as application
from tests.studio_fixtures import local_settings as local_settings

from modsim_robotics.runtime import RuntimeInspectorConfig
from modsim_robotics_studio import main_window
from modsim_robotics_studio.project_file import StudioProjectFile


@pytest.mark.parametrize("invalid_library", [False, True])
def test_editing_skips_hidden_overview_io_and_entry_refreshes_current_summary(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    copied_pack: Path,
    invalid_library: bool,
) -> None:
    home = tmp_path / "home"
    project = (
        StudioProjectFile.create(tmp_path / "study", "Robot study", copied_pack, home=home)
        .save_run(
            "default",
            RuntimeInspectorConfig(copied_pack, backend="mock", viewer_enabled=False),
        )
        .save()
    )
    monkeypatch.setattr(main_window, "RobotViewport", RenderedViewportStub)
    window = main_window.MainWindow(home=home)
    window.show()
    try:
        window.open_project(project.path)
        assert window.project is not None
        assert window._select_tree_entity(("pack", window.project.pack.id, ""))
        panel = window._inspector_widget
        assert panel is not None
        editor = next(
            field
            for form in panel.findChildren(QFormLayout)
            for field in panel.findChildren(QLineEdit)
            for label in (form.labelForField(field),)
            if isinstance(label, QLabel) and label.text() == "Name"
        )
        resolutions: list[Path | None] = []
        original = main_window.resolve_robot_pack_library

        def resolve(*, home: Path | None = None) -> Path:
            resolutions.append(home)
            return original(home=home)

        monkeypatch.setattr(main_window, "resolve_robot_pack_library", resolve)
        editor.setFocus()
        QTest.keyClicks(editor, " edited")
        assert window._has_inspector_changes()
        assert "*" in window.windowTitle()
        assert not resolutions

        window.runtime_workspace.duration.setValue(17.25)
        window.runtime_workspace.refresh_project()
        window.workspaces.setCurrentWidget(window.runtime_workspace)
        assert window.runtime_workspace.has_unsaved_runtime_changes
        assert not resolutions
        assert window._apply_pending_inspector()
        assert window.project is not None
        assert window.project.pack.manifest.name.endswith(" edited")

        assert window.project_file is not None
        window.project_file = window.project_file.with_name("Renamed study")
        window.runtime_workspace.configure_project(window.project_file)
        if invalid_library:
            home.mkdir(parents=True, exist_ok=True)
            (home / "config.toml").write_text("[paths\n", encoding="utf-8")
        window.project_workspace_action.trigger()
        assert window.workspaces.currentWidget() is window.project_overview
        assert resolutions
        assert window.project_overview.title.text() == "Renamed study"
        assert " edited" in window.project_overview.robot_status.text()
        if invalid_library:
            assert "library unavailable" in window.project_overview.library_location.text()
            assert "config.toml" in window.project_overview.library_location.text()
        else:
            assert str(home / "robot_packs") in window.project_overview.library_location.text()
        assert window.project_overview.runtime_button.isEnabled()
    finally:
        window.project = None
        window.project_file = None
        window.runtime_workspace.configure_project(None)
        window.close()
        window.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
