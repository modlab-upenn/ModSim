"""FreeSN shell inspection and saved runtime choices work without a native simulator."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import os
import shutil
import sys
import time
from collections.abc import Iterator
from dataclasses import replace
from pathlib import Path
from typing import Any, cast

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyqtgraph")
pytest.importorskip("pyvistaqt")

from PySide6.QtCore import QObject, QPointF, QSettings, Qt, Signal
from PySide6.QtGui import QFont
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QMessageBox
from tests.studio_fixtures import ClearingViewportStub as _Viewport
from tests.studio_fixtures import application as application

from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.ids import ConnectionId, ConnectorInstanceId
from modsim_robotics.model_views import ModelViewFactory, SphericalAttachmentView
from modsim_robotics.robot_packs import ModelViewSpec, RobotPack, RobotPackLoader
from modsim_robotics.runtime import ReconfigurationPhase, RuntimeDemo, RuntimeInspectorConfig
from modsim_robotics.runtime.freesn import FREESN_DEMOS
from modsim_robotics.runtime.inspection import RuntimeInspectorFrame, build_runtime_inspector_frame
from modsim_robotics.runtime.session import RuntimeSession
from modsim_robotics.units import UnitPreferences
from modsim_robotics_studio import _window_sizing, main_window, runtime_window
from modsim_robotics_studio.appearance import theme_manager
from modsim_robotics_studio.project_file import StudioProjectFile
from modsim_robotics_studio.runtime_graph import TopologyGraphWidget
from modsim_robotics_studio.runtime_launch import runtime_config_defaults, validate_runtime_launch
from modsim_robotics_studio.runtime_presenter import (
    RuntimeInspectorPresenter,
    SphericalAttachmentPresentation,
)
from modsim_robotics_studio.runtime_spherical import SphericalAttachmentWidget
from modsim_robotics_studio.unit_preferences import UnitManager
from surface_fixtures import strut_pose, surface_pack, surface_scene


@pytest.mark.parametrize("demo", sorted(FREESN_DEMOS))
@pytest.mark.parametrize("valid_interpreter", [True, False])
def test_isaac_freesn_preflight_explains_missing_bridge_separately_from_interpreter(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    demo: RuntimeDemo,
    valid_interpreter: bool,
) -> None:
    bridge = tmp_path / "unbuilt-backend/libmodsim_isaac_joint_wrench.so"
    monkeypatch.setenv("MODSIM_ISAACSIM_NATIVE_BRIDGE", str(bridge))
    source = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"
    loaded = RobotPackLoader().load(source)
    config = runtime_config_defaults(source, demo, "isaacsim")
    report = validate_runtime_launch(
        loaded,
        config,
        isaacsim_python=sys.executable if valid_interpreter else tmp_path / "missing-sdk/python",
    )
    assert not report.valid
    issue = next(issue for issue in report.errors if issue.code == "runtime.native_bridge")
    assert str(bridge) in issue.message
    assert issue.suggested_fix is not None
    assert "python -m modsim_robotics_backend_isaacsim._native_bridge" in issue.suggested_fix
    assert "--kit-root" in issue.suggested_fix and "--physx-include" in issue.suggested_fix
    assert "MODSIM_ISAACSIM_NATIVE_BRIDGE" in issue.suggested_fix
    assert "Linux developer build" in issue.suggested_fix
    interpreter_errors = [issue for issue in report.errors if issue.code == "runtime.backend"]
    assert bool(interpreter_errors) is not valid_interpreter
    assert not bridge.parent.exists(), "Preflight must not build or create the backend cache"


def test_isaac_freesn_preflight_discovers_present_bridge_without_loading_it(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import ctypes

    bridge = tmp_path / "explicit-bridge.so"
    bridge.write_bytes(b"File discovery only; ABI check belongs to the native host")
    monkeypatch.setenv("MODSIM_ISAACSIM_NATIVE_BRIDGE", str(bridge))

    def forbidden_load(_path: str) -> None:
        raise AssertionError("Preflight must not load a native shared library")

    monkeypatch.setattr(ctypes, "CDLL", forbidden_load)
    source = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"
    loaded = RobotPackLoader().load(source)
    report = validate_runtime_launch(
        loaded,
        runtime_config_defaults(source, RuntimeDemo.FREESN_NODE, "isaacsim"),
        isaacsim_python=sys.executable,
    )
    assert report.valid, report.errors
    assert not any(issue.code == "runtime.native_bridge" for issue in report.issues)


def test_native_bridge_help_does_not_apply_to_mock_or_custom_script_fallback(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("MODSIM_ISAACSIM_NATIVE_BRIDGE", str(tmp_path / "missing.so"))
    source = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"
    loaded = RobotPackLoader().load(source)
    mock = runtime_config_defaults(source, RuntimeDemo.FREESN_NODE, "mock")
    mock_report = validate_runtime_launch(loaded, mock)
    assert not mock_report.valid
    assert not any(issue.code == "runtime.native_bridge" for issue in mock_report.issues)
    script = tmp_path / "project_script.py"
    script.write_text("raise AssertionError('Preflight must not import this file')\n")
    scripted = replace(mock, backend="isaacsim", script_path=script)
    script_report = validate_runtime_launch(loaded, scripted, isaacsim_python=sys.executable)
    assert script_report.valid, script_report.errors
    assert not any(issue.code == "runtime.native_bridge" for issue in script_report.issues)


@pytest.fixture
def surface_session(example_pack: RobotPack) -> Iterator[RuntimeSession]:
    pack = surface_pack(example_pack)
    session = RuntimeSession.create(
        pack, surface_scene(strut_pose((0.0, 0.0, -1.0), gap_m=0.001)), MockBackendAdapter()
    )
    session.request_dock(ConnectorInstanceId("strut_0/upper"), ConnectorInstanceId("node_0/shell"))
    session.step(0.0)
    assert session.world.connections
    yield session


def _frame(session: RuntimeSession, cursor: int = 0) -> RuntimeInspectorFrame:
    return build_runtime_inspector_frame(
        session,
        ModelViewSpec(id="surface_grid", builder="spherical_attachment"),
        ModelViewFactory(),
        event_cursor=cursor,
    )


def test_spherical_presenter_retains_full_view_events_and_stable_connection_selection(
    surface_session: RuntimeSession,
) -> None:
    presenter = RuntimeInspectorPresenter()
    frame = _frame(surface_session)
    presentation = presenter.apply_frame(frame)
    assert isinstance(presentation, SphericalAttachmentPresentation)
    assert presentation.view is frame.view
    assert len(presentation.view.vertices_local) == 42 and len(presentation.view.faces) == 80
    cell = presentation.view.surfaces[0].attachments[0]
    assert cell.realization is not None
    selected = presenter.select("edge", cell.connection_id)
    assert selected.selection is not None and selected.selection.entity_id == cell.connection_id
    refreshed = presenter.apply_frame(_frame(surface_session, frame.next_event_sequence))
    assert refreshed.selection == selected.selection and refreshed.events == presentation.events
    assert presenter.target_presentation() is None
    presenter.set_labels_visible(False)
    surface_session.request_undock(ConnectionId(cell.connection_id))
    surface_session.step(0.0)
    empty = presenter.apply_frame(_frame(surface_session, frame.next_event_sequence))
    assert empty.selection is None and not empty.show_labels


def test_spherical_widget_shows_occupancy_realization_and_display_units(
    application: QApplication, surface_session: RuntimeSession
) -> None:
    presentation = RuntimeInspectorPresenter().apply_frame(_frame(surface_session))
    assert isinstance(presentation, SphericalAttachmentPresentation)
    widget = SphericalAttachmentWidget()
    try:
        widget.resize(800, 650)
        widget.show()
        widget.set_presentation(presentation)
        application.processEvents()
        assert widget.displayed_grid_counts == (42, 80)
        assert len(widget.displayed_attachment_ids) == 1
        assert "1/" in widget.occupancy_label.text()
        assert widget.node_combo.currentData() == "node_0"
        assert widget.surface_combo.currentData() == "node_0/shell"
        text = widget.detail_label.text()
        assert "Realisation: driven_fixed" in text
        assert "Normal (surface frame)" in text and "Seat gap:" in text
        assert "Node-strut attachment references: 1" in text
        selected: list[tuple[str, str]] = []

        def record(kind: str, identifier: str) -> None:
            selected.append((kind, identifier))

        widget.entity_selected.connect(record)
        plot = cast(Any, widget.plot)
        point = plot.mapFromScene(plot.getViewBox().mapViewToScene(QPointF(1.25, 0.0)))
        QTest.mouseClick(plot.viewport(), Qt.MouseButton.LeftButton, pos=point)
        assert selected == [("edge", widget.displayed_attachment_ids[0])]
        widget.set_units(UnitPreferences(length_unit="cm", angle_unit="deg"))
        assert "0.1 cm" in widget.detail_label.text()
        assert "deg" in widget.detail_label.text()
        assert presentation.view.surfaces[0].attachments[0].attachment.seat_gap_m == pytest.approx(
            0.001
        )
    finally:
        widget.close()
        widget.deleteLater()
        application.processEvents()


def test_topology_surface_tooltips_refresh_when_only_display_units_change(
    application: QApplication, surface_session: RuntimeSession
) -> None:
    frame = build_runtime_inspector_frame(
        surface_session,
        ModelViewSpec(id="topology", builder="module_topology_graph"),
        ModelViewFactory(),
    )
    presenter = RuntimeInspectorPresenter()
    presentation = presenter.apply_frame(frame)
    from modsim_robotics_studio.runtime_presenter import RuntimePresentation

    assert isinstance(presentation, RuntimePresentation)
    widget = TopologyGraphWidget()
    try:
        widget.set_presentation(presentation)
        identifier = presentation.edges[0].id
        assert "1.000 mm" in widget._edge_items[identifier].toolTip()
        presenter.set_units(UnitPreferences(length_unit="cm", angle_unit="deg"))
        changed = presenter.presentation
        assert isinstance(changed, RuntimePresentation)
        widget.set_presentation(changed)
        assert "0.1 cm" in widget._edge_items[identifier].toolTip()
        assert "deg" in widget._edge_items[identifier].toolTip()
        assert presenter.frame is frame
    finally:
        widget.close()
        widget.deleteLater()
        application.processEvents()


def test_small_large_font_spherical_view_keeps_geometry_and_condenses_labels(
    application: QApplication, surface_session: RuntimeSession
) -> None:
    original = QFont(application.font())
    font = QFont(original)
    font.setPointSize(18)
    application.setFont(font)
    appearance = theme_manager()
    appearance._apply()
    presenter = RuntimeInspectorPresenter()
    presentation = presenter.apply_frame(_frame(surface_session))
    assert isinstance(presentation, SphericalAttachmentPresentation)
    connection = presentation.view.surfaces[0].attachments[0].connection_id
    selected = presenter.select("edge", connection)
    assert isinstance(selected, SphericalAttachmentPresentation)
    widget = SphericalAttachmentWidget()
    try:
        widget.resize(800, 600)
        widget.set_presentation(selected)
        widget.show()
        QTest.qWait(30)
        assert widget.size().width() <= 800 and widget.size().height() <= 600
        assert widget.displayed_grid_counts == (42, 80)
        assert widget.displayed_vertex_label_count == 1
        assert "Seat gap:" in widget.detail_label.text()
        assert widget.detail_label.font().pointSize() == 18
    finally:
        widget.close()
        widget.deleteLater()
        application.processEvents()
        application.setFont(original)
        appearance._apply()


class _Controller(QObject):
    frame_ready = Signal(object)
    status_changed = Signal(str)
    playback_changed = Signal(bool)
    failed = Signal(str)
    finished = Signal()

    def __init__(self, _config: RuntimeInspectorConfig, parent: QObject) -> None:
        super().__init__(parent)

    def is_running(self) -> bool:
        return False

    def stop_and_wait(self, _timeout_ms: int = 10_000) -> bool:
        return True


def test_runtime_window_switches_spherical_and_topology_frames_and_routes_selection(
    application: QApplication,
    surface_session: RuntimeSession,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    monkeypatch.setattr(runtime_window, "RuntimeInspectorThreadController", _Controller)
    window = runtime_window.RuntimeInspectorWindow(
        RuntimeInspectorConfig(tmp_path, backend="mock", viewer_enabled=False),
        auto_start=False,
        embedded=True,
        units=UnitManager(home=tmp_path / "home"),
    )
    try:
        frame = _frame(surface_session)
        window._receive_frame(frame)
        window._flush_pending_frames()
        assert window.view_stack.currentWidget() is window.spherical
        connection = window.spherical.displayed_attachment_ids[0]
        window.spherical.entity_selected.emit("edge", connection)
        assert window._presenter.presentation is not None
        assert window._presenter.presentation.selection is not None
        assert window._presenter.presentation.selection.entity_id == connection
        window.spherical.entity_selected.emit("node", "node_0")
        assert "surface connector frame" in window.pose_label.text()
        topology = build_runtime_inspector_frame(
            surface_session,
            ModelViewSpec(id="topology", builder="module_topology_graph"),
            ModelViewFactory(),
            event_cursor=frame.next_event_sequence,
        )
        window._receive_frame(topology)
        window._flush_pending_frames()
        assert window.view_stack.currentWidget() is window.graph
        assert "node_0" in window.graph.displayed_node_ids
        assert window.last_error is None
    finally:
        window.close()
        window.deleteLater()
        application.processEvents()


def test_project_import_selects_freesn_scene_and_saved_presets_remain_literal(
    application: QApplication, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    home = tmp_path / "home"
    pack = home / "robot_packs/local/freesn/0.1.0"
    source = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"
    shutil.copytree(source, pack)
    monkeypatch.setattr(main_window, "RobotViewport", _Viewport)
    settings = QSettings(str(tmp_path / "window.ini"), QSettings.Format.IniFormat)

    def local_settings(*_args: object, **_kwargs: object) -> QSettings:
        return settings

    def discard(*_args: object, **_kwargs: object) -> QMessageBox.StandardButton:
        return QMessageBox.StandardButton.Discard

    monkeypatch.setattr(_window_sizing, "QSettings", local_settings)
    monkeypatch.setattr(QMessageBox, "question", discard)
    window = main_window.MainWindow(home=home)
    try:
        assert window.create_project(tmp_path / "project", "Shell experiment")
        assert window._add_project_pack(pack)
        workspace = window.runtime_workspace
        config = workspace.launch_config()
        assert config.demo is RuntimeDemo.FREESN_NODE
        assert config.view_id == "freesn_attachments"
        assert config.module_type is None and not workspace.module_type.isEnabled()
        assert config.dt_s == 0.001
        for demo in FREESN_DEMOS:
            workspace.demo.setCurrentIndex(workspace.demo.findData(demo.value))
            assert workspace.launch_config().dt_s == 0.001
            assert workspace.launch_config().module_type is None
        workspace.backend.setCurrentIndex(workspace.backend.findData("mock"))
        workspace.duration.setValue(11.25)
        workspace.timestep.setValue(0.003)
        expected = workspace.launch_config()
        report = workspace.validate_runtime()
        assert report is not None and not report.valid
        assert not any(issue.code == "runtime.module_type" for issue in report.errors)
        assert any("backend 'mock' lacks" in issue.message for issue in report.errors)
        assert window.save_project()
        assert window.project_file is not None
        saved = StudioProjectFile.open(window.project_file.path, home=home)
        assert saved.default_run is not None
        assert saved.load_run(saved.default_run).to_runtime_config(pack) == expected
        workspace.refresh_project()
        assert workspace.launch_config() == expected
    finally:
        window.project = None
        window.project_file = None
        window.runtime_workspace.configure_project(None)
        window.close()
        window.deleteLater()
        application.processEvents()


def test_project_freesn_runtime_completes_and_reopens_with_saved_settings(
    application: QApplication, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Use real MuJoCo physics through the Studio worker and spherical renderer."""
    pytest.importorskip("mujoco")
    home = tmp_path / "home"
    source = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"
    monkeypatch.setattr(main_window, "RobotViewport", _Viewport)
    settings = QSettings(str(tmp_path / "window.ini"), QSettings.Format.IniFormat)

    def local_settings(*_args: object, **_kwargs: object) -> QSettings:
        return settings

    monkeypatch.setattr(_window_sizing, "QSettings", local_settings)
    window = main_window.MainWindow(home=home)
    frames: list[RuntimeInspectorFrame] = []
    workspace = window.runtime_workspace

    def observe(active: bool) -> None:
        if active and workspace.inspector is not None:
            workspace.inspector._controller.frame_ready.connect(frames.append)

    workspace.execution_active_changed.connect(observe)
    try:
        assert window.create_project(tmp_path / "project", "FreeSN physics")
        assert window._add_project_pack(source)
        workspace.viewer.setChecked(False)
        workspace.speed.setValue(50.0)
        assert window.save_project()
        assert window.project_file is not None
        manifest = window.project_file.path
        config = workspace.launch_config()
        assert config.demo is RuntimeDemo.FREESN_NODE and config.backend == "mujoco"
        assert config.pack_path.is_relative_to(home / "robot_packs")
        workspace.start_simulation()
        assert workspace.inspector is not None
        deadline = time.monotonic() + 30.0
        while workspace.is_running and time.monotonic() < deadline:
            application.processEvents()
            QTest.qWait(5)
        assert not workspace.is_running
        inspector = workspace.inspector
        inspector._flush_pending_frames()
        assert inspector.last_error is None
        assert frames and frames[-1].scenario is not None
        assert frames[-1].scenario.phase is ReconfigurationPhase.COMPLETE
        assert all(isinstance(frame.view, SphericalAttachmentView) for frame in frames)
        assert any(frame.metrics.connection_count_active == 2 for frame in frames)
        assert frames[-1].metrics.connection_count_active == 0
        assert inspector.view_stack.currentWidget() is inspector.spherical
        assert window.close_project()
        window.open_project(manifest)
        assert workspace.launch_config() == config
    finally:
        assert workspace.stop_and_wait()
        window.project = None
        window.project_file = None
        workspace.configure_project(None)
        window.close()
        window.deleteLater()
        application.processEvents()
