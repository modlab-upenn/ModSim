"""Repeated real-worker and protocol-child shutdown releases their Qt owners."""

from __future__ import annotations

import gc
import os
import sys
import weakref
from collections.abc import Iterator
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyqtgraph")

from PySide6.QtCore import QEvent, QEventLoop, QObject, QProcess, QThread, QTimer
from PySide6.QtWidgets import QApplication
from shiboken6 import isValid

from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.runtime import RuntimeInspectorConfig, RuntimeInspectorRunner
from modsim_robotics.runtime.inspection_protocol import (
    RuntimeFinished,
    RuntimeFinishedReason,
    RuntimeHello,
    RuntimeStatus,
    encode_runtime_message,
)
from modsim_robotics_studio.runtime_process import RuntimeInspectorProcessController
from modsim_robotics_studio.runtime_window import RuntimeInspectorWindow


@pytest.fixture(scope="module")
def application() -> Iterator[QApplication]:
    existing = QApplication.instance()
    app = existing if isinstance(existing, QApplication) else QApplication([])
    yield app
    app.processEvents()


def test_repeated_inspector_teardown_releases_workers_backends_and_widget_trees(
    application: QApplication,
    example_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    original_shutdown = RuntimeInspectorRunner.shutdown
    backend_ids: list[int] = []
    window_refs: list[weakref.ReferenceType[RuntimeInspectorWindow]] = []

    def record_shutdown(runner: RuntimeInspectorRunner) -> None:
        backend_ids.append(id(runner.session.adapter))
        original_shutdown(runner)

    monkeypatch.setattr(RuntimeInspectorRunner, "shutdown", record_shutdown)
    for _ in range(4):
        window = RuntimeInspectorWindow(
            RuntimeInspectorConfig(
                pack_path=example_pack_dir,
                backend="mock",
                duration_s=0.02,
                dt_s=0.01,
                real_time_factor=20.0,
            ),
            embedded=True,
            auto_start=False,
        )
        window_refs.append(weakref.ref(window))
        thread = window.findChild(QThread)
        assert thread is not None
        loop = QEventLoop()
        finished: list[bool] = []
        failures: list[str] = []

        def completed(
            results: list[bool] = finished,
            event_loop: QEventLoop = loop,
        ) -> None:
            results.append(True)
            event_loop.quit()

        window.execution_finished.connect(completed)
        window.execution_failed.connect(failures.append)
        timer = QTimer()
        timer.setSingleShot(True)
        timer.timeout.connect(loop.quit)
        timer.start(5_000)
        try:
            window.start()
            loop.exec()
            assert finished == [True]
            assert failures == []
            assert window.stop_and_wait(3_000)
            assert thread.isFinished()
            children = window.findChildren(QObject)
            window.close()
            window.deleteLater()
            application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
            assert not isValid(window)
            assert all(not isValid(child) for child in children)
        finally:
            timer.stop()
            if isValid(window):
                assert window.stop_and_wait(3_000)
                window.deleteLater()
                application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        del window, thread, children
    gc.collect()
    assert len(backend_ids) == 4
    # The slotted mock intentionally has no weak-reference support. Search
    # tracked instances after collection without retaining the adapters here.
    assert not any(
        isinstance(value, MockBackendAdapter) and id(value) in backend_ids
        for value in gc.get_objects()
    )
    assert all(reference() is None for reference in window_refs)


def test_repeated_process_teardown_reaps_children_and_destroys_timers(
    application: QApplication,
    example_pack_dir: Path,
) -> None:
    hello = encode_runtime_message(RuntimeHello())
    ready = encode_runtime_message(RuntimeStatus(message="ready for teardown"))
    finished_message = encode_runtime_message(RuntimeFinished(reason=RuntimeFinishedReason.STOPPED))
    child_code = "\n".join(
        (
            "import sys",
            f"sys.stdout.buffer.write({hello!r}); sys.stdout.buffer.flush()",
            "assert sys.stdin.buffer.readline()",
            f"sys.stdout.buffer.write({ready!r}); sys.stdout.buffer.flush()",
            "assert sys.stdin.buffer.readline()",
            f"sys.stdout.buffer.write({finished_message!r}); sys.stdout.buffer.flush()",
        )
    )
    controller_refs: list[weakref.ReferenceType[RuntimeInspectorProcessController]] = []
    for _ in range(4):
        controller = RuntimeInspectorProcessController(
            RuntimeInspectorConfig(pack_path=example_pack_dir, viewer_enabled=True),
            command=(sys.executable, "-u", "-c", child_code),
        )
        controller_refs.append(weakref.ref(controller))
        process = controller.findChild(QProcess)
        assert process is not None
        loop = QEventLoop()
        child_pids: list[int] = []
        failures: list[str] = []

        def stop_child(
            message: str,
            child_process: QProcess = process,
            execution: RuntimeInspectorProcessController = controller,
            pids: list[int] = child_pids,
        ) -> None:
            if message == "ready for teardown":
                pids.append(child_process.processId())
                execution.request_interruption()

        controller.status_changed.connect(stop_child)
        controller.failed.connect(failures.append)
        controller.finished.connect(loop.quit)
        timer = QTimer()
        timer.setSingleShot(True)
        timer.timeout.connect(loop.quit)
        timer.start(5_000)
        try:
            controller.start()
            loop.exec()
            assert controller.stop_and_wait(3_000)
            assert failures == []
            assert len(child_pids) == 1 and child_pids[0] > 0
            assert process.state() == QProcess.ProcessState.NotRunning
            assert all(not child.isActive() for child in controller.findChildren(QTimer))
            if os.name == "posix":
                with pytest.raises(ChildProcessError):
                    os.waitpid(child_pids[0], os.WNOHANG)
            children = controller.findChildren(QObject)
            controller.deleteLater()
            application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
            assert not isValid(controller)
            assert all(not isValid(child) for child in children)
        finally:
            timer.stop()
            if isValid(controller):
                assert controller.stop_and_wait(3_000)
                controller.deleteLater()
                application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        del controller, process, children, stop_child
    gc.collect()
    assert all(reference() is None for reference in controller_refs)
