# pyright: reportPrivateUsage=false
"""Thread completion waits for native cleanup before releasing GUI owners."""

from __future__ import annotations

import os
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtCore import QEvent, QEventLoop, QObject, QThread, QTimer
from PySide6.QtWidgets import QApplication
from shiboken6 import isValid

from modsim_robotics.runtime import RuntimeInspectorConfig
from modsim_robotics_studio.runtime_process import RuntimeInspectorThreadController


@pytest.fixture(scope="module")
def application() -> Iterator[QApplication]:
    existing = QApplication.instance()
    app = existing if isinstance(existing, QApplication) else QApplication([])
    yield app
    app.processEvents()


def _run_to_finished(controller: RuntimeInspectorThreadController) -> None:
    loop = QEventLoop()
    completed: list[bool] = []

    def finish() -> None:
        completed.append(True)
        loop.quit()

    controller.finished.connect(finish)
    timer = QTimer()
    timer.setSingleShot(True)
    timer.timeout.connect(loop.quit)
    timer.start(5_000)
    try:
        controller.start()
        loop.exec()
        assert completed == [True]
        assert controller.stop_and_wait(3_000)
    finally:
        timer.stop()
        controller.finished.disconnect(finish)
        assert controller.stop_and_wait(3_000)


@pytest.fixture
def completed_controller(
    application: QApplication,
    example_pack_dir: Path,
) -> Iterator[RuntimeInspectorThreadController]:
    controller = RuntimeInspectorThreadController(
        RuntimeInspectorConfig(
            pack_path=example_pack_dir,
            backend="mock",
            duration_s=0.01,
            dt_s=0.01,
            real_time_factor=100.0,
        )
    )
    _run_to_finished(controller)
    controller._finished_emitted = False
    try:
        yield controller
    finally:
        if isValid(controller):
            controller._finish_timer.stop()
            controller.deleteLater()
            application.sendPostedEvents(None, QEvent.Type.DeferredDelete)


@dataclass
class _NativeCleanupThread:
    """A stopped Qt event loop whose native cleanup has not necessarily joined."""

    joined: bool = False
    waits: list[int] = field(default_factory=list[int])

    def isRunning(self) -> bool:
        return False

    def wait(self, timeout_ms: int) -> bool:
        self.waits.append(timeout_ms)
        return self.joined


def test_finished_waits_nonblockingly_for_native_cleanup_and_emits_once(
    application: QApplication,
    completed_controller: RuntimeInspectorThreadController,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    controller = completed_controller
    native = _NativeCleanupThread()
    monkeypatch.setattr(controller, "_thread", native)
    observed: list[bool] = []
    controller.finished.connect(lambda: observed.append(native.joined))

    controller._emit_finished()

    assert native.waits == [0]
    assert observed == []
    assert controller._finish_timer.isActive()
    assert controller.is_running()
    # A late pause/stop request must not touch the already deleted worker.
    controller.set_paused(True)
    controller.request_interruption()
    assert observed == []
    native.joined = True
    loop = QEventLoop()
    controller.finished.connect(loop.quit)
    timeout = QTimer()
    timeout.setSingleShot(True)
    timeout.timeout.connect(loop.quit)
    timeout.start(1_000)
    try:
        loop.exec()
    finally:
        timeout.stop()
    assert observed == [True]
    assert not controller._finish_timer.isActive()
    assert not controller.is_running()
    controller._emit_finished()
    application.processEvents()
    assert observed == [True]


@pytest.mark.parametrize("joined", (False, True))
def test_stop_and_wait_joins_cleanup_after_qt_is_running_becomes_false(
    completed_controller: RuntimeInspectorThreadController,
    monkeypatch: pytest.MonkeyPatch,
    joined: bool,
) -> None:
    native = _NativeCleanupThread(joined=joined)
    monkeypatch.setattr(completed_controller, "_thread", native)

    assert completed_controller.stop_and_wait(17) is joined
    assert native.waits == [17]
    assert completed_controller.is_running() is not joined


def test_deleting_completed_owner_cancels_pending_finish_retry(
    application: QApplication,
    completed_controller: RuntimeInspectorThreadController,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    controller = completed_controller
    native = _NativeCleanupThread()
    monkeypatch.setattr(controller, "_thread", native)
    observed: list[bool] = []
    controller.finished.connect(lambda: observed.append(True))
    timer = controller._finish_timer
    assert timer.parent() is controller
    controller._emit_finished()
    assert timer.isActive()

    controller.deleteLater()
    application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    assert not isValid(controller)
    assert not isValid(timer)
    native.joined = True
    loop = QEventLoop()
    QTimer.singleShot(5, loop.quit)
    loop.exec()
    assert observed == []


@pytest.mark.parametrize("stop_mode", ("natural", "request", "synchronous"))
def test_repeated_real_mock_completion_joins_before_gui_disposal(
    application: QApplication,
    example_pack_dir: Path,
    stop_mode: str,
) -> None:
    for _ in range(6):
        controller = RuntimeInspectorThreadController(
            RuntimeInspectorConfig(
                pack_path=example_pack_dir,
                backend="mock",
                duration_s=0.02 if stop_mode == "natural" else 3.0,
                dt_s=0.01,
                real_time_factor=100.0 if stop_mode == "natural" else 1.0,
            )
        )
        thread = controller.findChild(QThread)
        assert thread is not None
        worker = controller._worker
        retry_timer = controller._finish_timer
        states: list[tuple[bool, bool, bool]] = []
        failures: list[str] = []
        stop_results: list[bool] = []
        stop_requests: list[bool] = []

        def completed(
            results: list[tuple[bool, bool, bool]] = states,
            native: QThread = thread,
            runtime_worker: QObject = worker,
            execution: RuntimeInspectorThreadController = controller,
        ) -> None:
            results.append((native.wait(0), isValid(runtime_worker), execution.is_running()))

        def stop_once(
            _status: str,
            requests: list[bool] = stop_requests,
            results: list[bool] = stop_results,
            execution: RuntimeInspectorThreadController = controller,
        ) -> None:
            if requests or stop_mode == "natural":
                return
            requests.append(True)
            if stop_mode == "request":
                execution.request_interruption()
            else:
                results.append(execution.stop_and_wait(3_000))

        controller.finished.connect(completed)
        controller.failed.connect(failures.append)
        controller.status_changed.connect(stop_once)
        try:
            assert not controller.is_running()
            _run_to_finished(controller)
            assert states == [(True, False, False)]
            assert failures == []
            if stop_mode == "synchronous":
                assert stop_results == [True]
            assert not controller.is_running()
            assert thread.isFinished()
        finally:
            assert controller.stop_and_wait(3_000)
            controller.deleteLater()
            application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        assert not isValid(controller)
        assert not isValid(thread)
        assert not isValid(worker)
        assert not isValid(retry_timer)
