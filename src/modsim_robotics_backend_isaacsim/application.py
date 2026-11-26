"""Main-thread ownership of NVIDIA's application inside a dedicated host.

This module has only standard-library dependencies. NVIDIA imports happen in
``start()``, before importing any startup-sensitive USD or physics APIs. Each
host process supports one application lifetime; use a fresh process for a new
run. Application updates are separate from the backend's fixed physics steps.
"""

from __future__ import annotations

import importlib
import importlib.metadata
import sys
from threading import current_thread, main_thread
from typing import Protocol, cast

ISAAC_SIM_VERSION = "6.2.0.0"
_application_claimed = False


class IsaacSimApplicationError(RuntimeError):
    """An Isaac host has an incompatible environment or invalid lifecycle."""


class _SimulationApp(Protocol):
    """Typing-only description of the NVIDIA object; never instantiated here."""

    def update(self) -> None: ...
    def is_running(self) -> bool: ...
    def close(self) -> None: ...


def _check_runtime() -> None:
    if sys.version_info[:2] != (3, 12):
        raise IsaacSimApplicationError(
            "Isaac Sim 6.2 requires Python 3.12; launch using the dedicated Isaac interpreter."
        )
    try:
        version = importlib.metadata.version("isaacsim")
    except importlib.metadata.PackageNotFoundError as error:
        raise IsaacSimApplicationError(
            "Isaac Sim is not installed in this interpreter. Use the dedicated Isaac environment."
        ) from error
    if version != ISAAC_SIM_VERSION:
        raise IsaacSimApplicationError(
            f"This integration targets isaacsim=={ISAAC_SIM_VERSION}; found {version}."
        )


def _require_main_thread() -> None:
    if current_thread() is not main_thread():
        raise IsaacSimApplicationError("Isaac application operations require the host main thread.")


class IsaacSimApplication:
    """Own one Kit application on the dedicated host process's main thread.

    Construction is inert. Call ``start()`` explicitly, perform work, and call
    ``close()`` in a ``finally`` block. Never start this application inside
    Studio's process or a Qt worker. License acceptance remains NVIDIA's normal
    first-launch interaction; this wrapper does not accept licenses for users.

    Args:
        headless: Whether to disable window creation. Defaults to true. This
            controls presentation, not process isolation or physics execution.
    """

    def __init__(self, *, headless: bool = True) -> None:
        self._headless = headless
        self._app: _SimulationApp | None = None
        self._closed = False

    def start(self) -> None:
        """Start the pinned Isaac application, allocating engine resources.

        Requires Python 3.12 with the full Isaac Sim 6.2 bundle installed. Only
        one startup attempt is allowed per process because Kit is process-wide.
        NVIDIA's process-oriented fast shutdown is enabled: ``close()`` can
        terminate the host instead of returning to Python.

        Raises:
            IsaacSimApplicationError: Called outside the main thread, the
                application/process was already used, or engine startup fails.
        """
        global _application_claimed
        _require_main_thread()
        if self._closed or self._app is not None or _application_claimed:
            raise IsaacSimApplicationError("Start a fresh Isaac host process for another run.")
        _check_runtime()
        _application_claimed = True
        launch_config = {
            "headless": self._headless,
            "multi_gpu": False,
            "disable_viewport_updates": self._headless,
            "fast_shutdown": True,
            "shutdown_watchdog_timeout": 30.0,
            "extra_args": ["--no-assert-dialog"] if self._headless else [],
        }
        try:
            isaacsim = importlib.import_module("isaacsim")
            # Construct NVIDIA's real application directly. The cast only
            # describes the returned object's methods to the type checker.
            self._app = cast("_SimulationApp", isaacsim.SimulationApp(launch_config))
            if not self._app.is_running():
                raise IsaacSimApplicationError("Isaac returned without a running application.")
        except Exception as error:
            raise IsaacSimApplicationError(f"Isaac application startup failed: {error}") from error

    def update(self) -> None:
        """Process one application update on the owning main thread.

        This services Kit; it is not a promise to advance a fixed physics
        interval. No physics scene or playing timeline is created here.

        Raises:
            IsaacSimApplicationError: Called outside the main thread, before
                startup, after closing, or after the native application stops.
        """
        self.require_running()
        assert self._app is not None
        self._app.update()

    def require_running(self) -> None:
        """Check engine ownership before accessing startup-sensitive APIs.

        This performs no application update and allocates no resources. The
        adapter uses the same check as ``update()`` before accessing USD.

        Raises:
            IsaacSimApplicationError: Called outside the main thread, before
                startup, after closing, or after the native application stops.
        """
        self.require_owner()
        assert self._app is not None
        if not self._app.is_running():
            raise IsaacSimApplicationError(
                "Start the Isaac application before updating or using it."
            )

    def require_owner(self) -> None:
        """Check application ownership, including during a native-window exit.

        The native application must have started and not yet been closed by
        its owner. A native window exit request may already have stopped its
        event loop; backend teardown still runs before ``close()`` releases Kit.

        Raises:
            IsaacSimApplicationError: Called outside the main thread, before
                startup, or after owner shutdown.
        """
        _require_main_thread()
        if self._app is None or self._closed:
            raise IsaacSimApplicationError(
                "Start the Isaac application before updating or using it."
            )

    def is_running(self) -> bool:
        """Report whether the owned native application remains active.

        Returns:
            False before startup, after close, or after the native window exits.
            Does not service the application loop or advance physics.

        Raises:
            IsaacSimApplicationError: Called outside the host's main thread.
        """
        _require_main_thread()
        return self._app is not None and not self._closed and self._app.is_running()

    def close(self) -> None:
        """Release application resources once, on the owning main thread.

        Safe before startup or after a previous close. Closing permanently ends
        this instance's lifetime. NVIDIA's fast shutdown can exit the process
        here; callers must finish reporting application work first. Cleanup
        errors propagate if Python returns. The parent enforces a timeout and
        reaps an unresponsive process; full extension teardown is not promised.

        Raises:
            IsaacSimApplicationError: Called outside the host main thread.
        """
        _require_main_thread()
        if self._closed:
            return
        self._closed = True
        app, self._app = self._app, None
        if app is not None:
            app.close()
