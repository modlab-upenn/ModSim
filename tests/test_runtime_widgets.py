"""Focused native widget tests for the Runtime Inspector graph and event table."""

from __future__ import annotations

import math
import os
from collections.abc import Iterator
from dataclasses import replace
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyqtgraph")

from PySide6.QtCore import QEvent, QPoint, QPointF, QRect, QSettings, QSize, Qt
from PySide6.QtGui import QFont
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QStyle, QStyleOptionButton

from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.inspection import RuntimeEventRow, RuntimeInspectorFrame
from modsim_robotics.runtime.inspector_runner import RuntimeInspectorConfig
from modsim_robotics_studio import runtime_window
from modsim_robotics_studio._window_sizing import manage_window
from modsim_robotics_studio.appearance import THEMES, theme_manager
from modsim_robotics_studio.runtime_events import (
    RuntimeEventLogWidget,
    RuntimeEventTableModel,
)
from modsim_robotics_studio.runtime_graph import TopologyGraphWidget
from modsim_robotics_studio.runtime_lattice import CubicLatticeWidget, LatticeViewBox
from modsim_robotics_studio.runtime_lattice_presenter import (
    CubicLatticeGeometry,
    LatticeProjection,
    PresentedGridLine,
    PresentedLatticeAxis,
    PresentedLatticeCell,
    PresentedLatticeConnection,
    PresentedLatticeFace,
    PresentedLatticeModule,
    PresentedOrientationAxis,
)
from modsim_robotics_studio.runtime_presenter import (
    CubicLatticePresentation,
    GraphSelection,
    PresentedConnectionEdge,
    PresentedModuleNode,
    RuntimePresentation,
)
from modsim_robotics_studio.runtime_window import RuntimeInspectorWindow


def test_live_theme_changes_preserve_runtime_selection_camera_and_geometry(
    application: QApplication,
) -> None:
    manager = theme_manager()
    original = manager.theme.id
    graph = TopologyGraphWidget()
    lattice = CubicLatticeWidget()
    graph.set_presentation(presentation(selected=True))
    lattice.set_presentation(lattice_presentation())
    graph.plot.setRange(xRange=(-4, 5), yRange=(-3, 4), padding=0)
    lattice.plot.setRange(xRange=(-5, 6), yRange=(-2, 3), padding=0)
    graph_range = graph.plot.viewRange()
    lattice_range = lattice.plot.viewRange()
    module_faces = dict(lattice._module_face_items)
    try:
        for identifier, theme in THEMES.items():
            manager.set_theme(identifier, persist=False)
            assert graph.displayed_selection == ("edge", "connection:one")
            assert graph.displayed_node_ids == ("alpha", "beta")
            assert lattice.displayed_node_ids == ("alpha", "beta")
            assert lattice._module_face_items == module_faces
            assert graph.plot.viewRange() == graph_range
            assert lattice.plot.viewRange() == lattice_range
            assert graph.plot.backgroundBrush().color().name() == theme.viewport
            assert lattice.plot.backgroundBrush().color().name() == theme.viewport
            assert graph._labels[0].color.name() == theme.text
            assert lattice._module_label_items["alpha"].color.name() == theme.text
    finally:
        manager.set_theme(original, persist=False)
        graph.deleteLater()
        lattice.deleteLater()


@pytest.fixture(scope="module")
def application() -> Iterator[QApplication]:
    existing = QApplication.instance()
    app = existing if isinstance(existing, QApplication) else QApplication([])
    yield app
    app.processEvents()


def presentation(
    *,
    selected: bool = False,
    edge: bool = True,
    show_labels: bool = True,
) -> RuntimePresentation:
    selection = GraphSelection("edge", "connection:one") if selected and edge else None
    return RuntimePresentation(
        nodes=(
            PresentedModuleNode(
                id="alpha",
                label="alpha",
                module_type_id="generic_cube",
                assembly_id="assembly:alpha",
                position=(-1.0, 0.0),
            ),
            PresentedModuleNode(
                id="beta",
                label="beta",
                module_type_id="generic_cube",
                assembly_id="assembly:alpha" if edge else "assembly:beta",
                position=(1.0, 0.0),
            ),
        ),
        edges=(
            PresentedConnectionEdge(
                id="connection:one",
                source="alpha",
                target="beta",
                connector_a="alpha/front",
                connector_b="beta/rear",
                path=((-1.0, 0.0), (0.0, 0.0), (1.0, 0.0)),
                selected=selected,
            ),
        )
        if edge
        else (),
        events=(),
        selection=selection,
        source_text="generic_cube@0.1.0 | sample=1",
        status_text="mock | docked",
        show_labels=show_labels,
    )


def lattice_presentation(
    *,
    projection: LatticeProjection = LatticeProjection.ISOMETRIC,
    layer_z: int | None = None,
    show_labels: bool = True,
) -> CubicLatticePresentation:
    """Return representative immutable geometry without a live runtime."""
    geometry = CubicLatticeGeometry(
        projection=projection,
        layer_z=layer_z,
        available_layers_z=(0, 1),
        grid_lines=(
            PresentedGridLine(start=(-1.0, 0.0), end=(2.0, 0.0), axis="x", major=True),
            PresentedGridLine(start=(0.0, -1.0), end=(0.0, 2.0), axis="y"),
        ),
        lattice_axes=(
            PresentedLatticeAxis(axis="x", start=(-1.0, -1.0), end=(-0.2, -1.0)),
            PresentedLatticeAxis(axis="y", start=(-1.0, -1.0), end=(-1.0, -0.2)),
            PresentedLatticeAxis(axis="z", start=(-1.0, -1.0), end=(-0.6, -0.6)),
        ),
        cells=(
            PresentedLatticeCell(
                id="cell:0,0,0",
                cell=(0, 0, 0),
                center=(0.0, 0.0),
                outline_segments=(
                    ((-0.45, -0.45), (0.45, -0.45)),
                    ((0.45, -0.45), (0.45, 0.45)),
                    ((0.45, 0.45), (-0.45, 0.45)),
                    ((-0.45, 0.45), (-0.45, -0.45)),
                ),
                occupant_ids=("alpha",),
                occupancy_conflict=False,
            ),
            PresentedLatticeCell(
                id="cell:1,0,1",
                cell=(1, 0, 1),
                center=(1.0, 1.0),
                outline_segments=(),
                occupant_ids=("beta",),
                occupancy_conflict=False,
            ),
        ),
        nodes=(
            PresentedLatticeModule(
                id="alpha",
                label="alpha",
                module_type_id="mblock",
                assembly_id="assembly:alpha",
                cell=(0, 0, 0),
                measured_lattice_position=(0.0, 0.0, 0.0),
                center=(0.0, 0.0),
                faces=(
                    PresentedLatticeFace(
                        points=((-0.4, -0.4), (0.4, -0.4), (0.4, 0.4), (-0.4, 0.4)),
                        depth=0.0,
                        brightness=0.8,
                    ),
                ),
                orientation_axes=(
                    PresentedOrientationAxis(axis="x", start=(0.0, 0.0), end=(0.3, 0.0)),
                    PresentedOrientationAxis(axis="y", start=(0.0, 0.0), end=(0.0, 0.3)),
                    PresentedOrientationAxis(axis="z", start=(0.0, 0.0), end=(0.2, 0.2)),
                ),
                tether=None,
                position_residual_m=0.0,
                orientation_residual_rad=0.0,
                off_lattice=False,
                occupancy_conflict=False,
            ),
            PresentedLatticeModule(
                id="beta",
                label="beta",
                module_type_id="mblock",
                assembly_id="assembly:alpha",
                cell=(1, 0, 1),
                measured_lattice_position=(1.15, 0.0, 1.0),
                center=(1.15, 1.0),
                faces=(
                    PresentedLatticeFace(
                        points=((0.75, 0.6), (1.55, 0.6), (1.55, 1.4), (0.75, 1.4)),
                        depth=1.0,
                        brightness=0.65,
                    ),
                ),
                orientation_axes=(),
                tether=((1.15, 1.0), (1.0, 1.0)),
                position_residual_m=0.015,
                orientation_residual_rad=0.0,
                off_lattice=True,
                occupancy_conflict=False,
            ),
        ),
        edges=(
            PresentedLatticeConnection(
                id="connection:one",
                source="alpha",
                target="beta",
                connector_a="alpha/positive_x",
                connector_b="beta/negative_x",
                source_face="positive_x",
                target_face="negative_x",
                source_face_residual_rad=0.0,
                target_face_residual_rad=0.0,
                path=((0.4, 0.0), (0.6, 0.5), (0.75, 1.0)),
                marker=(0.6, 0.5),
            ),
        ),
        bounds=(-1, 2, -1, 1, -1, 2),
    )
    return CubicLatticePresentation(
        geometry=geometry,
        events=(),
        selection=None,
        source_text="mblocks_3d@0.1.0 | sample=1",
        status_text="mock | pivoting",
        show_snap_cells=True,
        show_orientation_axes=True,
        show_labels=show_labels,
    )


def test_graph_widget_updates_topology_and_selection_without_a_window(
    application: QApplication,
) -> None:
    widget = TopologyGraphWidget()
    try:
        widget.set_presentation(presentation())
        application.processEvents()
        assert widget.displayed_node_ids == ("alpha", "beta")
        assert widget.displayed_edge_ids == ("connection:one",)
        assert widget.displayed_selection is None
        assert widget.displayed_label_count == 2

        widget.set_presentation(presentation(selected=True))
        application.processEvents()
        assert widget.displayed_selection == ("edge", "connection:one")

        widget.set_presentation(presentation(edge=False))
        application.processEvents()
        assert widget.displayed_node_ids == ("alpha", "beta")
        assert widget.displayed_edge_ids == ()
        assert widget.displayed_selection is None

        widget.set_presentation(presentation(edge=False, show_labels=False))
        application.processEvents()
        assert widget.displayed_label_count == 0
    finally:
        widget.close()


def test_lattice_widget_draws_entities_and_emits_view_controls(
    application: QApplication,
) -> None:
    widget = CubicLatticeWidget()
    projections: list[str] = []
    layers: list[object] = []
    snap_cells: list[bool] = []
    orientation_axes: list[bool] = []
    orbits: list[tuple[float, float]] = []
    widget.projection_changed.connect(projections.append)
    widget.layer_changed.connect(layers.append)
    widget.snap_cells_changed.connect(snap_cells.append)
    widget.orientation_axes_changed.connect(orientation_axes.append)
    widget.orbit_requested.connect(lambda azimuth, elevation: orbits.append((azimuth, elevation)))
    try:
        widget.set_presentation(lattice_presentation())
        application.processEvents()

        assert widget.displayed_node_ids == ("alpha", "beta")
        assert widget.displayed_edge_ids == ("connection:one",)
        assert widget.displayed_cell_ids == ("cell:0,0,0", "cell:1,0,1")
        assert widget.displayed_selection is None
        assert widget.projection_combo.currentData() == "isometric"
        assert tuple(widget.layer_combo.itemData(index) for index in range(3)) == (
            None,
            0,
            1,
        )
        assert widget.snap_cells_checkbox.isChecked()
        assert widget.orientation_axes_checkbox.isChecked()
        assert widget.displayed_label_count == 2

        widget.projection_combo.setCurrentIndex(widget.projection_combo.findData("xz"))
        widget.layer_combo.setCurrentIndex(widget.layer_combo.findData(1))
        widget.snap_cells_checkbox.setChecked(False)
        widget.orientation_axes_checkbox.setChecked(False)
        widget._view_box.orbit_dragged.emit(10.0, -5.0)
        application.processEvents()

        assert projections == ["xz"]
        assert layers == [1]
        assert snap_cells == [False]
        assert orientation_axes == [False]
        assert orbits[0] == pytest.approx((-math.radians(4.0), -math.radians(2.0)))

        widget.set_presentation(
            lattice_presentation(
                projection=LatticeProjection.XZ,
                layer_z=1,
                show_labels=False,
            )
        )
        application.processEvents()
        assert widget.displayed_label_count == 0
        assert set(widget._lattice_axis_labels) == {"x", "y", "z"}
    finally:
        widget.close()


class _RightDragEvent:
    def __init__(self, current: QPointF, previous: QPointF) -> None:
        self._current = current
        self._previous = previous
        self.accepted = False

    def button(self) -> Qt.MouseButton:
        return Qt.MouseButton.RightButton

    def pos(self) -> QPointF:
        return self._current

    def lastPos(self) -> QPointF:
        return self._previous

    def accept(self) -> None:
        self.accepted = True


def test_lattice_right_drag_requests_orbit_without_scaling_view() -> None:
    view_box = LatticeViewBox()
    requested: list[tuple[float, float]] = []
    view_box.orbit_dragged.connect(lambda x_value, y_value: requested.append((x_value, y_value)))
    view_box.setRange(xRange=(-2.0, 2.0), yRange=(-3.0, 3.0), padding=0.0)
    before = view_box.viewRange()
    event = _RightDragEvent(QPointF(18.0, 7.0), QPointF(5.0, 11.0))

    view_box.mouseDragEvent(event)

    assert event.accepted
    assert requested == [(13.0, -4.0)]
    assert view_box.viewRange() == before


def test_lattice_widget_reuses_scene_items_and_preserves_manual_view_range(
    application: QApplication,
) -> None:
    widget = CubicLatticeWidget()
    try:
        initial = lattice_presentation()
        widget.set_presentation(initial)
        widget._plot_item.setXRange(-8.0, 8.0, padding=0.0)
        widget._plot_item.setYRange(-6.0, 6.0, padding=0.0)
        application.processEvents()
        original_range = widget._plot_item.viewRange()
        face_item = widget._module_face_items["alpha"][0]
        grid_item = widget._grid_items[0]

        moved_node = replace(initial.geometry.nodes[0], center=(0.2, 0.1))
        moved = replace(
            initial,
            geometry=replace(
                initial.geometry,
                nodes=(moved_node, initial.geometry.nodes[1]),
            ),
        )
        widget.set_presentation(moved)
        application.processEvents()

        assert widget._module_face_items["alpha"][0] is face_item
        assert widget._grid_items[0] is grid_item
        assert widget._plot_item.viewRange() == original_range
    finally:
        widget.close()


def test_event_table_model_appends_and_resets_rows(application: QApplication) -> None:
    model = RuntimeEventTableModel()
    first = RuntimeEventRow(
        sequence=0,
        time_s=0.125,
        kind="DockCandidateDetected",
        detail="alpha/front <-> beta/rear",
    )
    second = RuntimeEventRow(
        sequence=1,
        time_s=0.25,
        kind="DockCommitted",
        detail="alpha/front <-> beta/rear (index 0)",
    )
    model.set_events((first,))
    model.set_events((first, second))
    application.processEvents()

    assert model.rowCount() == 2
    assert model.columnCount() == 4
    assert model.data(model.index(0, 0)) == "0"
    assert model.data(model.index(0, 1)) == "0.125"
    assert model.data(model.index(1, 2)) == "DockCommitted"
    assert model.data(model.index(1, 3)) == second.detail
    assert (
        model.headerData(2, Qt.Orientation.Horizontal, int(Qt.ItemDataRole.DisplayRole)) == "Event"
    )

    model.set_events((second,))
    assert model.rowCount() == 1
    assert model.events == (second,)


def test_event_log_widget_exposes_accumulated_model(application: QApplication) -> None:
    widget = RuntimeEventLogWidget()
    rows = (
        RuntimeEventRow(sequence=0, time_s=0.1, kind="DockCandidateDetected"),
        RuntimeEventRow(sequence=1, time_s=0.2, kind="DockCommitted", detail="docked"),
    )
    try:
        widget.set_events(rows)
        application.processEvents()
        assert widget.model.events == rows
        assert widget.table.model() is widget.model
    finally:
        widget.close()


def test_event_table_rejects_unsorted_or_duplicate_sequences() -> None:
    model = RuntimeEventTableModel()
    duplicate = RuntimeEventRow(sequence=0, time_s=0.1, kind="Duplicate")
    with pytest.raises(ValueError, match="unique ascending"):
        model.set_events((duplicate, duplicate))


def test_runtime_tables_resize_default_rows_when_the_font_changes(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    window = RuntimeInspectorWindow(
        RuntimeInspectorConfig(pack_path=tmp_path / "pack", backend="mock")
    )
    rows = tuple(
        RuntimeEventRow(sequence=index, time_s=index * 0.01, kind="DockCommitted")
        for index in range(10_000)
    )
    tables = (
        window.events.table,
        window.planning.action_table,
        window.planning.decisions,
        window.lattice_planning.moves,
        window.lattice_planning.candidates,
        window.lattice_planning.decisions,
    )
    try:
        window.events.set_events(rows)
        for point_size in (18, 9):
            for table in tables:
                font = QFont(table.font())
                font.setPointSize(point_size)
                table.setFont(font)
            application.processEvents()
            for table in tables:
                assert (
                    table.verticalHeader().defaultSectionSize() >= table.fontMetrics().height() + 4
                )
            for index in (0, 5_000, 9_999):
                assert (
                    window.events.table.rowHeight(index)
                    >= window.events.table.fontMetrics().height() + 4
                )
            assert window.events.model.events == rows
    finally:
        window.close()
        window.deleteLater()
        application.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def test_runtime_window_keeps_target_speed_visible_across_presentations(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    # The window normally auto-starts on the next event-loop turn. This focused
    # presentation test deliberately keeps its controller dormant.
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    window = RuntimeInspectorWindow(
        RuntimeInspectorConfig(
            pack_path=tmp_path / "pack",
            backend="mock",
            real_time_factor=4.0,
        )
    )
    try:
        assert window.speed_label.text() == "Target speed: 4x"
        assert "motor speeds and physics are unchanged" in window.speed_label.toolTip()

        window._apply_presentation(presentation())
        application.processEvents()

        assert window.speed_label.text() == "Target speed: 4x"
        assert window.source_label.text() == "generic_cube@0.1.0 | sample=1"
    finally:
        window.close()


@pytest.mark.parametrize("window_size", [QSize(1280, 720), QSize(800, 600)])
@pytest.mark.parametrize("font_scale", [1.0, 1.5, 2.0])
def test_runtime_workspace_scrolls_without_hiding_playback_controls(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    window_size: QSize,
    font_scale: float,
) -> None:
    theme_manager()
    original_font = QFont(application.font())
    enlarged_font = QFont(original_font)
    enlarged_font.setPointSizeF(original_font.pointSizeF() * font_scale)
    application.setFont(enlarged_font)
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    window = RuntimeInspectorWindow(
        RuntimeInspectorConfig(pack_path=tmp_path / "pack", backend="mock")
    )
    try:
        window.show()
        # Let the native first-exposure/configure events and their queued size
        # correction settle before simulating a later, explicit user resize.
        assert QTest.qWaitForWindowExposed(window)
        QTest.qWait(1)
        # The initial show applies the monitor-aware policy; subsequent user
        # resizing remains free so this test can inspect constrained layouts.
        window.resize(window_size)
        application.processEvents()
        assert window.size() == window_size
        assert window.workspace_stack.currentWidget() is window.loading_panel

        window.workspace_stack.setCurrentWidget(window.workspace_tabs)
        window.workspace_tabs.setTabVisible(1, True)
        for stack, page, button in (
            (window.view_stack, window.graph, window.graph.legend.toggle),
            (window.view_stack, window.lattice, window.lattice.fit_button),
            (window.target_view_stack, window.target_graph, window.target_graph.legend.toggle),
            (window.target_view_stack, window.target_lattice, window.target_lattice.fit_button),
            (window.planning_stack, window.planning, window.planning.history.fit_button),
            (
                window.planning_stack,
                window.lattice_planning,
                window.lattice_planning.history.fit_button,
            ),
        ):
            window.workspace_tabs.setCurrentIndex(1 if stack is window.planning_stack else 0)
            if stack is window.target_view_stack:
                window.target_panel.show()
            stack.setCurrentWidget(page)
            viewport = window.workspace_scroll.viewport()
            # Nested splitters and stacks post layout requests as each view
            # becomes visible. Scroll against the settled content geometry.
            for _ in range(10):
                application.processEvents()
                window.workspace_scroll.ensureWidgetVisible(button)
                application.processEvents()
                button_rect = QRect(button.mapTo(viewport, QPoint()), button.size())
                if viewport.rect().contains(button_rect):
                    break
            assert viewport.rect().contains(button_rect)
            for control in (window.pause_button, window.labels_button, window.stop_button):
                assert window.rect().contains(
                    QRect(control.mapTo(window, QPoint()), control.size())
                )
                option = QStyleOptionButton()
                option.initFrom(control)
                contents = control.style().subElementRect(
                    QStyle.SubElement.SE_PushButtonContents, option, control
                )
                assert contents.height() >= control.fontMetrics().height()

        planning_scroll = window.workspace_scroll.verticalScrollBar().maximum()
        window.workspace_tabs.setCurrentIndex(2)
        application.processEvents()
        assert window.events.isVisible()
        assert window.workspace_scroll.verticalScrollBar().maximum() <= planning_scroll
        assert window.size() == window_size
    finally:
        window.close()
        window.deleteLater()
        application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        application.setFont(original_font)


def test_runtime_window_restores_normal_size_without_reopening_maximized(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    settings = QSettings(str(tmp_path / "window-sizes.ini"), QSettings.Format.IniFormat)
    monkeypatch.setattr(
        runtime_window,
        "manage_window",
        lambda window, key, **options: manage_window(window, key, settings=settings, **options),
    )
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    config = RuntimeInspectorConfig(pack_path=tmp_path / "pack", backend="mock")
    first = RuntimeInspectorWindow(config)
    second: RuntimeInspectorWindow | None = None
    try:
        first.show()
        application.processEvents()
        assert not first.isMaximized()
        available = first.screen().availableGeometry()
        assert first.width() < available.width()
        assert first.height() < available.height()

        first.resize(first.size() - QSize(12, 12))
        application.processEvents()
        normal_size = first.size()
        first.showMaximized()
        application.processEvents()
        first.close()
        application.processEvents()

        second = RuntimeInspectorWindow(config)
        second.show()
        application.processEvents()
        assert not second.isMaximized()
        assert second.size() == normal_size
        assert settings.allKeys()
    finally:
        first.close()
        first.deleteLater()
        if second is not None:
            second.close()
            second.deleteLater()
        application.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def test_runtime_window_stop_keeps_results_and_shows_shutdown_progress(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    window = RuntimeInspectorWindow(RuntimeInspectorConfig(pack_path=tmp_path, backend="mock"))
    running = True
    stops: list[bool] = []
    monkeypatch.setattr(window._controller, "is_running", lambda: running)
    monkeypatch.setattr(window._controller, "request_interruption", lambda: stops.append(True))
    try:
        window._apply_presentation(presentation())
        window._receive_playback_state(False)
        window.request_stop()
        assert stops == [True]
        assert "Stopping simulation" in window.run_state.text()
        assert not window.stop_button.isEnabled()
        assert not window.pause_button.isEnabled()
        # A queued pause acknowledgement must not restore a running/paused banner.
        window._receive_playback_state(True)
        assert "Stopping simulation" in window.run_state.text()
        running = False
        window._runtime_finished()
        assert "Simulation stopped" in window.run_state.text()
        assert window.graph.displayed_node_ids == ("alpha", "beta")
        assert window.last_error is None
        assert window.exit_code == 0
    finally:
        running = False
        window.close()


def test_runtime_window_pause_control_waits_for_authoritative_acknowledgement(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    window = RuntimeInspectorWindow(
        RuntimeInspectorConfig(
            pack_path=tmp_path / "pack",
            backend="mock",
            real_time_factor=3.0,
        )
    )
    requested: list[bool] = []
    running = True
    monkeypatch.setattr(window._controller, "is_running", lambda: running)
    monkeypatch.setattr(window._controller, "set_paused", requested.append)
    try:
        assert not window.pause_button.isEnabled()

        window._receive_playback_state(False)
        assert window.pause_button.isEnabled()
        assert window.pause_button.text() == "Pause"

        window.pause_button.click()
        application.processEvents()
        assert requested == [True]
        assert not window.pause_button.isEnabled()
        assert window.pause_button.text() == "Pausing"

        window._receive_playback_state(True)
        assert window.pause_button.isEnabled()
        assert window.pause_button.text() == "Resume"
        assert window.speed_label.text() == "Target speed: 3x · Paused"

        # This is the same acknowledgement delivered after Space is pressed in
        # the native MuJoCo window; the Inspector must follow it without having
        # initiated the transition itself.
        window._receive_playback_state(False)
        assert window.pause_button.text() == "Pause"
        assert window.speed_label.text() == "Target speed: 3x"

        window._runtime_finished()
        window._receive_playback_state(True)
        assert not window.pause_button.isEnabled()
    finally:
        running = False
        window.close()


def test_runtime_window_exposes_one_global_label_toggle(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    window = RuntimeInspectorWindow(
        RuntimeInspectorConfig(
            pack_path=tmp_path / "pack",
            backend="mock",
        )
    )
    requested: list[bool] = []
    try:
        window.show()
        application.processEvents()
        assert window.labels_button.isVisible()
        assert not window.labels_button.isEnabled()
        assert window.labels_button.text() == "Labels: On"

        window._apply_presentation(presentation())
        application.processEvents()
        assert window.labels_button.isEnabled()
        assert window.labels_button.isChecked()

        monkeypatch.setattr(
            window._presenter,
            "set_labels_visible",
            lambda visible: requested.append(visible) or presentation(show_labels=visible),
        )
        window.labels_button.click()
        application.processEvents()

        assert requested == [False]
        assert not window.labels_button.isChecked()
        assert window.labels_button.text() == "Labels: Off"
        assert window.graph.displayed_label_count == 0

        window._apply_presentation(lattice_presentation(show_labels=False))
        application.processEvents()
        assert window.labels_button.isVisible()
        assert window.view_stack.currentWidget() is window.lattice
        assert window.lattice.displayed_label_count == 0
    finally:
        window.close()


def test_runtime_window_batches_frame_bursts_before_painting(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    window = RuntimeInspectorWindow(
        RuntimeInspectorConfig(
            pack_path=tmp_path / "pack",
            backend="mock",
        )
    )
    first = RuntimeInspectorFrame.model_construct()
    second = RuntimeInspectorFrame.model_construct()
    received: list[tuple[RuntimeInspectorFrame, ...]] = []
    monkeypatch.setattr(
        window._presenter,
        "apply_frames",
        lambda frames: received.append(frames) or presentation(),
    )
    try:
        window._receive_frame(first)
        window._receive_frame(second)

        assert window._pending_frames == [first, second]
        assert received == []

        window._runtime_finished()
        application.processEvents()

        assert received == [(first, second)]
        assert window._pending_frames == []
        assert window.graph.displayed_node_ids == ("alpha", "beta")
    finally:
        window.close()


def test_runtime_window_switches_between_topology_and_lattice_renderers(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    monkeypatch.setattr(RuntimeInspectorWindow, "start", lambda _self: None)
    window = RuntimeInspectorWindow(
        RuntimeInspectorConfig(
            pack_path=tmp_path / "pack",
            backend="mock",
        )
    )
    try:
        window._apply_presentation(presentation())
        application.processEvents()
        assert window.view_stack.currentWidget() is window.graph
        assert window.graph.displayed_node_ids == ("alpha", "beta")

        window._apply_presentation(lattice_presentation())
        application.processEvents()
        assert window.view_stack.currentWidget() is window.lattice
        assert window.lattice.displayed_node_ids == ("alpha", "beta")
        assert window.lattice.displayed_edge_ids == ("connection:one",)
        assert window.source_label.text() == "mblocks_3d@0.1.0 | sample=1"
        assert window.status_label.text() == "mock | pivoting"

        window._apply_presentation(presentation(edge=False))
        application.processEvents()
        assert window.view_stack.currentWidget() is window.graph
        assert window.graph.displayed_edge_ids == ()
    finally:
        window.close()


def test_project_script_window_uses_script_identity_without_starting_it(
    application: QApplication, example_pack_dir: Path, tmp_path: Path
) -> None:
    script = tmp_path / "my_custom_scene.py"
    marker = tmp_path / "executed"
    script.write_text(
        f"from pathlib import Path\nPath({str(marker)!r}).touch()\n"
        "raise RuntimeError('Opening the window must not execute this script')\n"
    )
    config = RuntimeInspectorConfig(
        pack_path=example_pack_dir,
        backend="mock",
        script_path=script,
        demo=RuntimeDemo.MBLOCKS_MOMENTUM_PIVOT,
    )
    window = RuntimeInspectorWindow(config, embedded=True, auto_start=False)
    try:
        assert script.stem in window.windowTitle()
        assert str(script) in window.source_label.text()
        assert "Project script:" in window.source_label.text()
        assert not marker.exists()
    finally:
        window.close()
        application.processEvents()
