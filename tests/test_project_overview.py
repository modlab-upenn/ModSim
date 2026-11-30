"""Project overview actions remain visible, reachable, and owned by the shell."""

from __future__ import annotations

import os
from collections.abc import Callable, Iterator
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from modsim_robotics_studio.project_overview import ProjectOverview


@pytest.fixture(scope="module")
def application() -> QApplication:
    existing = QApplication.instance()
    return existing if isinstance(existing, QApplication) else QApplication([])


@pytest.fixture
def overview(application: QApplication) -> Iterator[ProjectOverview]:
    widget = ProjectOverview()
    widget.resize(500, 600)
    widget.show()
    application.processEvents()
    yield widget
    widget.close()
    widget.deleteLater()
    application.processEvents()


def _set_project(widget: ProjectOverview, root: Path, *, pack: bool, view: bool, runs: int) -> None:
    widget.set_project(
        name="Docking study",
        project_path=root / "experiment" / "project.modsim.yaml",
        library_path=root / "selected-home" / "robot_packs",
        pack_name="My robot" if pack else None,
        pack_path=root / "selected-home" / "robot_packs" / "robot" if pack else None,
        has_runtime_view=view,
        run_count=runs,
    )


def _record(events: list[str], name: str) -> Callable[[], None]:
    def received() -> None:
        events.append(name)

    return received


def test_empty_project_has_enabled_robot_actions_and_actual_locations(
    overview: ProjectOverview, tmp_path: Path
) -> None:
    _set_project(overview, tmp_path, pack=False, view=False, runs=0)
    assert overview.title.text() == "Docking study"
    assert str(tmp_path / "experiment" / "project.modsim.yaml") in overview.project_location.text()
    assert str(tmp_path / "selected-home" / "robot_packs") in overview.library_location.text()
    assert "step 1" in overview.next_step.text()
    assert overview.import_urdf_button.isEnabled()
    assert overview.import_pack_button.isEnabled()
    assert overview.choose_library_button.isEnabled()
    assert not overview.edit_pack_button.isEnabled()
    assert not overview.model_view_button.isEnabled()
    assert not overview.runtime_button.isEnabled()
    assert not (tmp_path / "experiment").exists()
    assert not (tmp_path / "selected-home").exists()


def test_every_visible_workflow_action_emits_its_shell_signal(
    overview: ProjectOverview, application: QApplication, tmp_path: Path
) -> None:
    _set_project(overview, tmp_path, pack=True, view=False, runs=0)
    events: list[str] = []
    actions = (
        (overview.import_urdf_button, overview.import_urdf_requested, "urdf"),
        (overview.import_pack_button, overview.import_pack_requested, "pack"),
        (overview.choose_library_button, overview.choose_library_requested, "library"),
        (overview.edit_pack_button, overview.edit_pack_requested, "edit"),
        (overview.model_view_button, overview.model_view_requested, "view"),
        (overview.runtime_button, overview.runtime_requested, "runtime"),
    )
    for button, signal, name in actions:
        signal.connect(_record(events, name))
        overview.scroll_area.ensureWidgetVisible(button)
        application.processEvents()
        assert button.isVisible() and button.isEnabled()
        QTest.mouseClick(button, Qt.MouseButton.LeftButton)
    assert events == ["urdf", "pack", "library", "edit", "view", "runtime"]


def test_readiness_and_running_state_preserve_correct_action_availability(
    overview: ProjectOverview, tmp_path: Path
) -> None:
    _set_project(overview, tmp_path, pack=True, view=True, runs=2)
    assert "2 saved run configurations" in overview.run_status.text()
    assert "Ready" in overview.next_step.text()
    assert overview.edit_pack_button.isEnabled() and overview.runtime_button.isEnabled()
    assert not overview.model_view_button.isEnabled()
    overview.set_busy(True)
    _set_project(overview, tmp_path, pack=True, view=False, runs=1)
    buttons = (
        overview.import_urdf_button,
        overview.import_pack_button,
        overview.choose_library_button,
        overview.edit_pack_button,
        overview.model_view_button,
        overview.runtime_button,
    )
    assert all(not button.isEnabled() for button in buttons)
    overview.set_busy(False)
    assert all(button.isEnabled() for button in buttons)
    assert overview.run_status.text() == "1 saved run configuration."
    assert "prepare a model view" in overview.next_step.text()


def test_narrow_overview_stacks_actions_and_scrolls_to_runtime(
    overview: ProjectOverview, application: QApplication, tmp_path: Path
) -> None:
    _set_project(overview, tmp_path, pack=True, view=True, runs=0)
    overview.resize(340, 420)
    QTest.qWait(20)
    assert (
        overview.import_urdf_button.geometry().bottom()
        < overview.import_pack_button.geometry().top()
    )
    assert (
        overview.import_pack_button.geometry().bottom()
        < overview.choose_library_button.geometry().top()
    )
    assert overview.scroll_area.verticalScrollBar().maximum() > 0
    overview.scroll_area.ensureWidgetVisible(overview.runtime_button)
    application.processEvents()
    bounds = overview.scroll_area.viewport().rect()
    point = overview.runtime_button.mapTo(
        overview.scroll_area.viewport(), overview.runtime_button.rect().center()
    )
    assert bounds.contains(point)
    overview.resize(1000, 900)
    QTest.qWait(20)
    assert (
        overview.import_urdf_button.geometry().right()
        < overview.import_pack_button.geometry().left()
    )


def test_unavailable_library_keeps_project_and_explicit_import_actions_usable(
    overview: ProjectOverview, tmp_path: Path
) -> None:
    overview.set_project(
        name="Existing project",
        project_path=tmp_path / "project.modsim.yaml",
        library_path=None,
        library_error="Correct paths.robot_packs in the selected home's config.toml.",
        pack_name=None,
        pack_path=None,
        has_runtime_view=False,
        run_count=0,
    )
    assert overview.title.text() == "Existing project"
    assert "Correct paths.robot_packs" in overview.library_location.text()
    assert overview.import_urdf_button.isEnabled()
    assert overview.import_pack_button.isEnabled()
    assert overview.choose_library_button.isEnabled()
    assert not (tmp_path / "project.modsim.yaml").exists()


def test_labels_are_plain_text_and_invalid_counts_do_not_mutate_state(
    overview: ProjectOverview, tmp_path: Path
) -> None:
    _set_project(overview, tmp_path, pack=False, view=False, runs=0)
    assert overview.title.textFormat() == Qt.TextFormat.PlainText
    with pytest.raises(ValueError, match="non-negative"):
        _set_project(overview, tmp_path, pack=True, view=True, runs=-1)
    assert not overview.runtime_button.isEnabled()
