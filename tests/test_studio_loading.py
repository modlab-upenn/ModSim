"""Studio loading feedback remains responsive and cleans up failed work."""

# pyright: reportPrivateUsage=false

from __future__ import annotations

import gc
import os
import subprocess
import sys
import textwrap
from concurrent.futures import ThreadPoolExecutor
from itertools import pairwise
from pathlib import Path
from threading import Event, get_ident

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtCore import QElapsedTimer, QPoint, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPixmap
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QLabel, QMainWindow, QPushButton, QVBoxLayout, QWidget
from tests.studio_fixtures import application as application

from modsim_robotics_studio import _loading
from modsim_robotics_studio._loading import BrandLogo, BusyDialog, LoadingPanel, StartupSplash
from modsim_robotics_studio._splash_animation import AnimatedBrandLogo
from modsim_robotics_studio.appearance import theme_manager
from modsim_robotics_studio.chrome import StudioHeader


def test_startup_intro_stays_visible_for_three_seconds_and_services_events(
    application: QApplication,
) -> None:
    splash = StartupSplash("Robot Pack Builder")
    window = QWidget()
    elapsed = QElapsedTimer()
    heartbeat: list[int] = []
    timer = QTimer()
    timer.setInterval(25)
    timer.timeout.connect(lambda: heartbeat.append(elapsed.elapsed()))
    try:
        elapsed.start()
        splash.show()
        timer.start()
        QTest.mouseClick(splash, Qt.MouseButton.LeftButton)
        assert splash.isVisible()
        assert splash.play_intro()
        assert elapsed.elapsed() >= 1_100
        assert not window.isVisible()
        assert splash.present(window)
        assert elapsed.elapsed() >= 3_000
        assert window.isVisible() and not splash.isVisible()
        assert len(heartbeat) > 10
        assert splash.findChild(BrandLogo) is None
        assert splash.findChild(AnimatedBrandLogo) is None
        assert splash.findChild(QTimer, "modsimLogoAnimation") is None
    finally:
        timer.stop()
        window.close()
        splash.close()
        window.deleteLater()
        splash.deleteLater()
        application.processEvents()


def test_completed_startup_does_not_add_another_three_second_wait(
    application: QApplication, monkeypatch: pytest.MonkeyPatch
) -> None:
    splash = StartupSplash("Runtime Inspector")

    class CompletedClock:
        def isValid(self) -> bool:
            return True

        def elapsed(self) -> int:
            return 3_001

    try:
        splash.show()
        monkeypatch.setattr(splash, "_shown_clock", CompletedClock())
        assert splash._wait_until(3_000)
        assert splash._waiting_loop is None
    finally:
        splash.close()
        splash.deleteLater()
        application.processEvents()


def test_closing_startup_cancels_reveal_without_an_overlay_logo(application: QApplication) -> None:
    splash = StartupSplash("Runtime Inspector")
    window = QWidget()
    try:
        splash.show()
        QTimer.singleShot(40, splash.close)
        assert not splash.present(window)
        assert not window.isVisible() and not splash.isVisible()
        assert splash.findChild(BrandLogo) is None
        assert splash.findChild(AnimatedBrandLogo) is None
        assert not splash.play_intro()
    finally:
        splash.close()
        window.close()
        splash.deleteLater()
        window.deleteLater()
        application.processEvents()


def test_header_keeps_workspace_beside_wordmark(application: QApplication) -> None:
    window = QMainWindow()
    window.resize(1000, 600)
    header = StudioHeader(window, "Robot Pack Builder")
    window.addToolBar(header)
    try:
        window.show()
        application.processEvents()
        logo = header.findChild(BrandLogo)
        workspace = header.findChild(QLabel, "Workspace")
        assert logo is not None and workspace is not None
        assert logo.geometry().right() < workspace.geometry().left()
    finally:
        window.close()
        window.deleteLater()
        application.processEvents()


def test_small_loading_panel_reserves_wrapped_title_height(application: QApplication) -> None:
    panel = LoadingPanel("Robot Pack Builder")
    panel.resize(680, 382)
    try:
        panel.show()
        application.processEvents()
        title = panel.findChild(QLabel, "BrandTitle")
        assert title is not None
        assert title.height() >= title.heightForWidth(title.width())
        assert title.geometry().bottom() < panel.stage.geometry().top()
        assert panel.copy.geometry().bottom() < panel.height()
    finally:
        panel.close()
        panel.deleteLater()
        application.processEvents()


@pytest.mark.parametrize("size", [(460, 400), (720, 405), (1000, 650)])
@pytest.mark.parametrize("point_size", [10.0, 18.0])
@pytest.mark.parametrize("content_kind", ["runtime", "welcome"])
def test_cover_fills_panel_and_controls_stay_in_the_faded_overlay(
    application: QApplication,
    size: tuple[int, int],
    point_size: float,
    content_kind: str,
) -> None:
    original = QFont(application.font())
    font = QFont(original)
    font.setPointSizeF(point_size)
    application.setFont(font)
    manager = theme_manager()
    manager._apply()
    panel = LoadingPanel(
        "Build your Robot Pack" if content_kind == "welcome" else "Runtime Inspector"
    )
    buttons: list[QPushButton] = []
    if content_kind == "runtime":
        panel.set_steps(
            (
                "Prepare runtime execution",
                "Load and validate Robot Pack",
                "Initialize simulation backend",
                "Receive first simulation state",
            )
        )
        panel.set_stage(
            "Initializing the backend", "Loading module geometry and connector metadata."
        )
    else:
        panel.set_busy(False)
        panel.set_stage("Import a URDF or open an existing Robot Pack to begin authoring.")
        actions = QVBoxLayout()
        for text in ("Create from URDF", "Open Robot Pack"):
            button = QPushButton(text)
            actions.addWidget(button)
            buttons.append(button)
        panel._content.insertLayout(panel._content.count() - 1, actions)
    panel.resize(*size)
    try:
        panel.show()
        application.processEvents()
        panel.grab()  # Exercise the exact artwork rectangle used by painting.
        application.processEvents()
        cover = panel._cover_rect
        controls = QRectF(panel.copy.geometry())
        assert cover.width() > 0 and cover.height() > 0
        assert cover.width() / cover.height() == pytest.approx(16 / 9, rel=0.01)
        assert cover.contains(QRectF(panel.rect()))
        assert panel._fade_rect.contains(controls)
        assert panel.rect().contains(panel.copy.geometry())
        assert panel.findChild(BrandLogo) is None
        assert panel.findChild(AnimatedBrandLogo) is None
        for widget in [
            *panel.copy.findChildren(QLabel),
            *buttons,
            panel.progress,
        ]:
            if widget.isHidden():
                continue
            assert widget.isVisible()
            if widget is not panel.progress:
                assert widget.height() >= widget.minimumSizeHint().height()
            rectangle = QRectF(widget.mapTo(panel, QPoint()), widget.size())
            assert controls.contains(rectangle)
            assert panel._fade_rect.contains(rectangle)
        for button in buttons:
            assert button.width() >= button.minimumSizeHint().width()
    finally:
        panel.close()
        panel.deleteLater()
        application.setFont(original)
        manager._apply()
        application.processEvents()


def test_cover_fade_blends_smoothly_without_an_opaque_panel_edge(application: QApplication) -> None:
    manager = theme_manager()
    previous_theme = manager.theme.id
    manager.set_theme("midnight", persist=False)
    panel = LoadingPanel("Robot Pack Builder")
    source = QColor("#808080")
    backdrop = QPixmap(1920, 1080)
    backdrop.fill(source)
    panel._background = backdrop
    panel._scaled_background = None
    panel._background_scale = None
    panel.resize(900, 506)
    try:
        panel.show()
        application.processEvents()
        image = panel.grab().toImage()
        ratio = image.devicePixelRatio()
        fade = panel._fade_rect
        assert fade.top() > 20
        assert fade.bottom() >= panel.height() - 1

        def pixel(y: int) -> QColor:
            # The controls have a 24px margin; this column sees only artwork
            # and the full-width fade, never labels or progress animation.
            return image.pixelColor(round(8 * ratio), round(y * ratio))

        assert pixel(20) == source
        assert pixel(int(fade.top()) - 8) == source
        colors = [pixel(y) for y in range(int(fade.top()) + 4, panel.height() - 20)]
        differences = [
            sum(abs(channel - 128) for channel in (color.red(), color.green(), color.blue()))
            for color in colors
        ]
        assert differences[-1] > 100
        # A fade should change progressively, rather than introduce the hard
        # color jump that made the previous floating rectangle conspicuous.
        assert max(abs(after - before) for before, after in pairwise(differences)) < 20
        assert all(after >= before - 3 for before, after in pairwise(differences))
        blank_y = panel.copy.geometry().bottom() - 2
        blank_x = panel.copy.geometry().right() - 8
        assert image.pixelColor(round(blank_x * ratio), round(blank_y * ratio)) == pixel(blank_y)
    finally:
        panel.close()
        panel.deleteLater()
        manager.set_theme(previous_theme, persist=False)
        application.processEvents()


def test_document_work_runs_off_the_gui_thread_while_events_remain_responsive(
    application: QApplication,
) -> None:
    parent = QWidget()
    parent.show()
    released = Event()
    heartbeat: list[bool] = []
    gui_thread = get_ident()

    def release() -> None:
        heartbeat.append(True)
        released.set()

    def operation() -> int:
        assert released.wait(2), "The GUI timer was blocked by document work"
        return get_ident()

    try:
        with BusyDialog("Importing URDF…", parent) as loading:
            assert loading.panel.progress.maximum() == 0
            QTimer.singleShot(40, release)
            worker_thread = loading.run(operation)
            assert heartbeat == [True]
            assert worker_thread != gui_thread
            assert loading.isVisible()
        assert not loading.isVisible()
    finally:
        parent.close()
        parent.deleteLater()
        application.processEvents()


def test_failed_document_work_closes_loading_feedback(application: QApplication) -> None:
    parent = QWidget()
    parent.show()

    def fail() -> None:
        raise ValueError("Invalid test URDF")

    try:
        with (
            pytest.raises(ValueError, match="Invalid test URDF"),
            BusyDialog("Importing URDF…", parent) as loading,
        ):
            loading.run(fail)
        assert not loading.isVisible()
        assert loading.panel.progress.maximum() == 1
    finally:
        parent.close()
        parent.deleteLater()
        application.processEvents()


@pytest.mark.parametrize("initially_enabled", [False, True])
@pytest.mark.parametrize("fails", [False, True])
def test_document_work_keeps_gc_disabled_through_join_and_restores_on_gui_thread(
    application: QApplication,
    monkeypatch: pytest.MonkeyPatch,
    initially_enabled: bool,
    fails: bool,
) -> None:
    original_enabled = gc.isenabled()
    real_collect = gc.collect
    gui_thread = get_ident()
    joined = Event()
    collection_threads: list[int] = []
    worker_threads: list[int] = []

    def executor(*, max_workers: int, thread_name_prefix: str) -> ThreadPoolExecutor:
        assert not gc.isenabled(), "Executor allocation must not collect pending Qt wrappers"
        selected = ThreadPoolExecutor(
            max_workers=max_workers, thread_name_prefix=thread_name_prefix
        )
        shutdown = selected.shutdown

        def checked_shutdown(wait: bool = True, *, cancel_futures: bool = False) -> None:
            assert not gc.isenabled(), "Worker shutdown must finish before collection resumes"
            shutdown(wait=wait, cancel_futures=cancel_futures)
            joined.set()

        monkeypatch.setattr(selected, "shutdown", checked_shutdown)
        return selected

    def collect(generation: int = 2) -> int:
        assert joined.is_set(), "Pending cycles cannot be collected before the worker joins"
        collection_threads.append(get_ident())
        return real_collect(generation)

    def operation() -> int:
        assert not gc.isenabled()
        worker_threads.append(get_ident())
        if fails:
            raise ValueError("document failure with cyclic collection paused")
        return 17

    parent = QWidget()
    try:
        with BusyDialog("GC lifecycle", parent) as loading:
            monkeypatch.setattr(_loading, "ThreadPoolExecutor", executor)
            monkeypatch.setattr(gc, "collect", collect)
            (gc.enable if initially_enabled else gc.disable)()
            if fails:
                with pytest.raises(ValueError, match="document failure"):
                    loading.run(operation)
            else:
                assert loading.run(operation) == 17
            assert joined.is_set()
            assert worker_threads and all(thread != gui_thread for thread in worker_threads)
            assert gc.isenabled() is initially_enabled
            assert collection_threads == ([gui_thread] if initially_enabled else [])
    finally:
        (gc.enable if original_enabled else gc.disable)()
        parent.close()
        parent.deleteLater()
        application.processEvents()


def test_nested_document_work_does_not_resume_outer_gc_early(application: QApplication) -> None:
    original_enabled = gc.isenabled()
    parent = QWidget()
    released = Event()
    nested_states: list[bool] = []

    def inner() -> None:
        with BusyDialog("Nested document", parent) as nested:
            assert nested.run(gc.isenabled) is False
            nested_states.append(gc.isenabled())
        released.set()

    def outer() -> bool:
        assert released.wait(2), "The nested document operation did not return"
        return gc.isenabled()

    try:
        gc.enable()
        with BusyDialog("Outer document", parent) as loading:
            QTimer.singleShot(0, inner)
            assert loading.run(outer) is False
        assert nested_states == [False]
        assert gc.isenabled()
    finally:
        (gc.enable if original_enabled else gc.disable)()
        parent.close()
        parent.deleteLater()
        application.processEvents()


@pytest.mark.parametrize("failure", ["construction", "submit"])
def test_document_executor_setup_errors_restore_gc_after_any_shutdown(
    application: QApplication, monkeypatch: pytest.MonkeyPatch, failure: str
) -> None:
    original_enabled = gc.isenabled()
    real_collect = gc.collect
    gui_thread = get_ident()
    joined = Event()
    collection_threads: list[int] = []

    def executor(*, max_workers: int, thread_name_prefix: str) -> ThreadPoolExecutor:
        assert not gc.isenabled()
        if failure == "construction":
            raise OSError("executor construction failed")
        selected = ThreadPoolExecutor(
            max_workers=max_workers, thread_name_prefix=thread_name_prefix
        )
        shutdown = selected.shutdown

        def fail_submit(_operation: object) -> None:
            assert not gc.isenabled()
            raise OSError("executor submit failed")

        def checked_shutdown(wait: bool = True, *, cancel_futures: bool = False) -> None:
            assert not gc.isenabled()
            shutdown(wait=wait, cancel_futures=cancel_futures)
            joined.set()

        monkeypatch.setattr(selected, "submit", fail_submit)
        monkeypatch.setattr(selected, "shutdown", checked_shutdown)
        return selected

    def collect(generation: int = 2) -> int:
        assert joined.is_set() is (failure == "submit")
        collection_threads.append(get_ident())
        return real_collect(generation)

    parent = QWidget()
    try:
        with BusyDialog("Executor setup failure", parent) as loading:
            monkeypatch.setattr(_loading, "ThreadPoolExecutor", executor)
            monkeypatch.setattr(gc, "collect", collect)
            gc.enable()
            with pytest.raises(OSError, match=f"executor {failure} failed"):
                loading.run(lambda: 17)
            assert gc.isenabled() and collection_threads == [gui_thread]
    finally:
        (gc.enable if original_enabled else gc.disable)()
        parent.close()
        parent.deleteLater()
        application.processEvents()


def test_unreachable_qt_cycles_are_collected_on_gui_thread_after_document_work() -> None:
    code = textwrap.dedent(
        """
        import gc
        import weakref
        from threading import get_ident
        from PySide6.QtWidgets import QApplication, QMenu, QWidget
        from modsim_robotics_studio._loading import BusyDialog

        application = QApplication([])
        parent = QWidget()
        gui_thread = get_ident()
        collected = []
        with BusyDialog('Collect pending Qt cycles', parent) as loading:
            gc.collect()
            gc.set_threshold(1000, 1000000, 1000000)
            gc.disable()
            menu = QMenu('Unreachable menu')
            menu.addAction('Unreachable action')
            menu.cycle = menu
            reference = weakref.ref(menu, lambda _ref: collected.append(get_ident()))
            del menu
            gc.enable()

            def operation():
                assert reference() is not None
                cycles = []
                for _ in range(5000):
                    cycle = []
                    cycle.append(cycle)
                    cycles.append(cycle)
                return len(cycles)

            assert loading.run(operation) == 5000
            assert reference() is None
            assert collected == [gui_thread], collected
            assert gc.isenabled()
        parent.close()
        application.processEvents()
        print('Qt cycles collected on GUI thread')
        """
    )
    try:
        probe = subprocess.run(
            [sys.executable, "-c", code],
            capture_output=True,
            text=True,
            check=False,
            timeout=20,
        )
    except subprocess.TimeoutExpired as error:
        pytest.fail(f"Document work deadlocked while collecting pending Qt wrappers: {error}")
    assert probe.returncode == 0, probe.stdout + probe.stderr
    assert "Qt cycles collected on GUI thread" in probe.stdout


def test_studio_entry_module_defers_plotting_and_builder_imports() -> None:
    probe = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; import modsim_robotics_studio.app; "
            "assert 'modsim_robotics_studio.main_window' not in sys.modules; "
            "assert 'pyvista' not in sys.modules; assert 'pyvistaqt' not in sys.modules; "
            "assert 'pyqtgraph' not in sys.modules",
        ],
        text=True,
        capture_output=True,
        timeout=20,
    )
    assert probe.returncode == 0, probe.stderr


def test_failed_startup_closes_splash_and_restores_exception_hook(
    application: QApplication, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from modsim_robotics_studio import app

    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "desktop-data"))
    monkeypatch.delenv("MODSIM_STUDIO_LOG", raising=False)
    hook = sys.excepthook

    def fail(**_kwargs: object) -> QWidget:
        splash = next(
            widget for widget in application.topLevelWidgets() if isinstance(widget, StartupSplash)
        )
        assert splash.isVisible()
        assert splash.panel.stage.text() == ""
        assert splash.panel.stage.isHidden()
        raise RuntimeError("Builder initialization failed")

    monkeypatch.setattr(app, "_create_window", fail)
    with pytest.raises(RuntimeError, match="Builder initialization failed"):
        app.main()
    assert sys.excepthook is hook
    assert not any(
        widget.isVisible()
        for widget in application.topLevelWidgets()
        if isinstance(widget, StartupSplash)
    )
