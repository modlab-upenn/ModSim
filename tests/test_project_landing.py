"""Landing actions open explicit projects and never own history or robot assets."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
from collections.abc import Iterator
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtCore import QPoint, Qt
from PySide6.QtGui import QFont
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QLabel, QPushButton, QToolButton

from modsim_robotics_studio._loading import BrandLogo
from modsim_robotics_studio._splash_animation import AnimatedBrandLogo
from modsim_robotics_studio.appearance import theme_manager
from modsim_robotics_studio.project_landing import ProjectLanding
from modsim_robotics_studio.recent_projects import RecentProject


@pytest.fixture(scope="module")
def application() -> QApplication:
    existing = QApplication.instance()
    return existing if isinstance(existing, QApplication) else QApplication([])


@pytest.fixture
def landing(application: QApplication) -> Iterator[ProjectLanding]:
    widget = ProjectLanding()
    widget.resize(1100, 700)
    widget.show()
    application.processEvents()
    yield widget
    widget.close()
    widget.deleteLater()
    application.processEvents()


def _recent_names(widget: ProjectLanding) -> list[QPushButton]:
    return widget.findChildren(QPushButton, "RecentProjectButton")


def _click(widget: ProjectLanding, button: QPushButton | QToolButton) -> None:
    widget.scroll_area.ensureWidgetVisible(button)
    QTest.mouseClick(button, Qt.MouseButton.LeftButton)


def test_landing_offers_only_new_open_and_empty_recent_history(
    landing: ProjectLanding, tmp_path: Path
) -> None:
    events: list[str] = []
    landing.new_project_requested.connect(lambda: events.append("new"))
    landing.open_project_requested.connect(lambda: events.append("open"))
    landing.recent_project_requested.connect(events.append)
    landing.set_recent_projects(())
    assert events == []
    assert landing.empty_label.isVisible()
    assert {button.text() for button in landing.findChildren(QPushButton)} == {
        "New Project",
        "Open Project",
    }
    _click(landing, landing.new_project_button)
    _click(landing, landing.open_project_button)
    assert events == ["new", "open"]
    assert not tuple(tmp_path.iterdir())
    assert landing.findChild(BrandLogo) is None
    assert landing.findChild(AnimatedBrandLogo) is None


def test_recent_name_opens_exact_manifest_and_remove_only_emits_history_request(
    landing: ProjectLanding, tmp_path: Path
) -> None:
    manifest = tmp_path / "project.modsim.yaml"
    contents = "schema_version: '0.1'\nname: Robot study\n"
    manifest.write_text(contents)
    entry = RecentProject(path=manifest, name="Robot study", available=True)
    opened: list[str] = []
    removed: list[str] = []
    landing.recent_project_requested.connect(opened.append)
    landing.remove_recent_requested.connect(removed.append)
    landing.set_recent_projects((entry,))
    assert not landing.empty_label.isVisible()
    assert opened == removed == []
    name = _recent_names(landing)[0]
    assert name.accessibleName() == "Open project Robot study"
    assert name.property("projectPath") == str(manifest)
    assert any(label.text() == str(manifest) for label in landing.findChildren(QLabel))
    _click(landing, name)
    assert opened == [str(manifest)] and not removed
    remove = landing.findChildren(QToolButton)[0]
    _click(landing, remove)
    assert removed == [str(manifest)] and opened == [str(manifest)]
    assert len(_recent_names(landing)) == 1  # The shell refreshes after accepting removal.
    assert manifest.read_text() == contents


def test_missing_projects_stay_readable_and_removable_without_opening(
    landing: ProjectLanding, tmp_path: Path
) -> None:
    missing = tmp_path / "missing/project.modsim.yaml"
    opened: list[str] = []
    removed: list[str] = []
    landing.recent_project_requested.connect(opened.append)
    landing.remove_recent_requested.connect(removed.append)
    landing.set_recent_projects(
        (RecentProject(path=missing, name="Missing study", available=False),)
    )
    name = _recent_names(landing)[0]
    assert not name.isEnabled()
    assert any(label.text().startswith("Missing —") for label in landing.findChildren(QLabel))
    _click(landing, name)
    remove = landing.findChildren(QToolButton)[0]
    assert remove.isEnabled()
    _click(landing, remove)
    assert opened == [] and removed == [str(missing)]
    assert not missing.parent.exists()


def test_history_is_capped_ordered_and_replaced_while_busy(
    landing: ProjectLanding, tmp_path: Path
) -> None:
    entries = tuple(
        RecentProject(
            path=tmp_path / str(index) / "project.modsim.yaml",
            name=f"Study {index}",
            available=True,
        )
        for index in range(12)
    )
    landing.set_busy(True)
    landing.set_recent_projects(entries)
    names = _recent_names(landing)
    assert [button.property("projectPath") for button in names] == [
        str(entry.path) for entry in entries[:10]
    ]
    buttons = [*names, landing.new_project_button, landing.open_project_button]
    assert all(not button.isEnabled() for button in buttons)
    assert all(not button.isEnabled() for button in landing.findChildren(QToolButton))
    landing.set_busy(False)
    assert all(button.isEnabled() for button in buttons)
    landing.set_recent_projects(entries[3:4])
    assert [button.property("projectPath") for button in _recent_names(landing)] == [
        str(entries[3].path)
    ]
    landing.set_recent_projects(())
    assert not _recent_names(landing) and landing.empty_label.isVisible()


def test_cover_copy_growth_reflows_history_without_resizing_the_window(
    landing: ProjectLanding, application: QApplication, tmp_path: Path
) -> None:
    landing.set_recent_projects(
        (RecentProject(path=tmp_path / "project.modsim.yaml", name="Robot study", available=True),)
    )
    landing.resize(360, 460)
    application.processEvents()
    previous_height = landing.cover.height()
    landing.cover.set_stage("Create a new project or open an existing project.\n" * 12)
    QTest.qWait(20)
    assert landing.cover.height() > previous_height
    assert landing.cover.geometry().bottom() < landing.recent_list.geometry().top()
    name = _recent_names(landing)[0]
    landing.scroll_area.ensureWidgetVisible(name)
    application.processEvents()
    point = name.mapTo(landing.scroll_area.viewport(), name.rect().center())
    assert landing.scroll_area.viewport().rect().contains(point)


@pytest.mark.parametrize("font_size", [10.0, 18.0])
def test_narrow_landing_scrolls_without_clipping_actions_or_scaling_text(
    landing: ProjectLanding, application: QApplication, tmp_path: Path, font_size: float
) -> None:
    original = QFont(application.font())
    font = QFont(original)
    font.setPointSizeF(font_size)
    application.setFont(font)
    manager = theme_manager()
    manager._apply()
    try:
        entries = tuple(
            RecentProject(
                path=tmp_path / ("long_robot_directory_" * 3) / str(index) / "project.modsim.yaml",
                name="Robot research & a very long descriptive project name " * 3,
                available=True,
            )
            for index in range(10)
        )
        landing.set_recent_projects(entries)
        landing.resize(360, 460)
        QTest.qWait(20)
        assert landing.width() == 360
        assert landing.cover.geometry().bottom() < landing.recent_list.geometry().top()
        assert landing.scroll_area.verticalScrollBar().maximum() > 0
        assert landing.scroll_area.horizontalScrollBar().maximum() == 0
        for button in (
            landing.new_project_button,
            landing.open_project_button,
            _recent_names(landing)[-1],
        ):
            landing.scroll_area.ensureWidgetVisible(button)
            application.processEvents()
            point = button.mapTo(landing.scroll_area.viewport(), button.rect().center())
            assert landing.scroll_area.viewport().rect().contains(point)
            assert button.height() >= button.minimumSizeHint().height()
            assert button.font().pointSizeF() == font_size
        assert _recent_names(landing)[-1].text().endswith("…")
        landing.resize(1200, 800)
        QTest.qWait(20)
        assert landing.cover.geometry().right() < landing.recent_list.geometry().left()
        assert landing.rect().contains(landing.scroll_area.mapTo(landing, QPoint()))
    finally:
        application.setFont(original)
        manager._apply()
