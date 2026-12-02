"""Check the Isaac host protocol and cleanup without starting NVIDIA or Qt."""

from __future__ import annotations

import io
import queue
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from pathlib import Path
from threading import Event
from typing import Any, BinaryIO, cast

import pytest

from modsim_robotics.backends.base import BackendAdapter, BackendCapabilities
from modsim_robotics.backends.mock import MockBackendAdapter
from modsim_robotics.core.transforms import Vec3
from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.freesn import FREESN_DEMOS
from modsim_robotics.runtime.inspection_protocol import (
    RuntimeError as RuntimeErrorMessage,
)
from modsim_robotics.runtime.inspection_protocol import (
    RuntimeFinished,
    RuntimeFinishedReason,
    RuntimeFrame,
    RuntimeInitialize,
    RuntimePlaybackState,
    RuntimeProtocolMessage,
    RuntimeStop,
    decode_runtime_message,
    encode_runtime_message,
)
from modsim_robotics.runtime.inspector_runner import (
    RuntimeInspectorConfig,
    RuntimeInspectorRunner,
    StatusCallback,
)
from modsim_robotics_backend_isaacsim import runtime_inspector_process as host
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication


class _Controls:
    """Keep stdin open until the parent receives the terminal record."""

    def __init__(self) -> None:
        self.lines: queue.Queue[bytes] = queue.Queue()

    def send(self, message: RuntimeProtocolMessage) -> None:
        self.lines.put(encode_runtime_message(message))

    def readline(self, limit: int) -> bytes:
        return self.lines.get(timeout=3)[:limit]

    def close(self) -> None:
        self.lines.put(b"")


class _Output(io.BytesIO):
    def __init__(self, runtime: _Runtime) -> None:
        super().__init__()
        self.runtime = runtime
        self.messages: list[RuntimeProtocolMessage] = []

    def write(self, buffer: Any, /) -> int:
        written = super().write(buffer)
        message = decode_runtime_message(bytes(buffer))
        self.messages.append(message)
        if isinstance(message, RuntimeFinished):
            self.runtime.events.append(f"terminal:{message.reason.value}")
            self.runtime.controls.close()
        return written


class _Application:
    def __init__(self, runtime: _Runtime) -> None:
        self.runtime = runtime
        self.running = False
        self.updates = 0

    def start(self) -> None:
        self.runtime.events.append("application_start")
        self.running = True
        if self.runtime.on_start is not None:
            self.runtime.on_start()

    def update(self) -> None:
        self.runtime.events.append("application_update")
        self.updates += 1
        if self.runtime.on_update is not None:
            self.runtime.on_update(self)

    def is_running(self) -> bool:
        return self.running

    def close(self) -> None:
        self.runtime.events.append("application_close")
        self.running = False
        if self.runtime.fast_exit:
            raise SystemExit(0)


class _Adapter(MockBackendAdapter):
    def __init__(self, runtime: _Runtime) -> None:
        super().__init__()
        self.runtime = runtime

    def capabilities(self) -> BackendCapabilities:
        return replace(super().capabilities(), name="isaacsim")

    def shutdown(self) -> None:
        self.runtime.events.append("adapter_cleanup")
        super().shutdown()


class _Runner(RuntimeInspectorRunner):
    runtime: _Runtime

    def step(self) -> tuple[Any, ...]:
        self.runtime.events.append("physics_step")
        if self.runtime.step_error:
            raise ValueError("physics step failed")
        events = super().step()
        if self.runtime.on_step is not None:
            self.runtime.on_step()
        return events

    def shutdown(self) -> None:
        self.runtime.events.append("runner_cleanup")
        super().shutdown()
        if self.runtime.cleanup_error:
            raise ValueError("scene cleanup failed")


@dataclass
class _Runtime:
    events: list[str] = field(default_factory=list[str])
    contact_profiles: list[str | None] = field(default_factory=list[str | None])
    controls: _Controls = field(default_factory=_Controls)
    control_done: Event = field(default_factory=Event)
    application: _Application | None = None
    runner: _Runner | None = None
    on_start: Callable[[], None] | None = None
    on_update: Callable[[_Application], None] | None = None
    on_step: Callable[[], None] | None = None
    fast_exit: bool = False
    step_error: bool = False
    cleanup_error: bool = False

    def make_application(self, *, headless: bool) -> _Application:
        del headless
        self.application = _Application(self)
        return self.application

    def make_adapter(
        self,
        application: _Application,
        *,
        timestep_s: float,
        ground: bool,
        gravity: Vec3,
        contact_profile: str | None = None,
    ) -> _Adapter:
        del application, timestep_s, ground, gravity
        self.contact_profiles.append(contact_profile)
        self.events.append("adapter_create")
        return _Adapter(self)

    def make_runner(
        self,
        config: RuntimeInspectorConfig,
        *,
        backend_adapter: BackendAdapter,
        status_callback: StatusCallback | None = None,
    ) -> RuntimeInspectorRunner:
        runner = cast(
            "_Runner",
            _Runner.create(
                config, backend_adapter=backend_adapter, status_callback=status_callback
            ),
        )
        runner.runtime = self
        self.runner = runner
        return runner


@pytest.fixture
def runtime(monkeypatch: pytest.MonkeyPatch) -> _Runtime:
    runtime = _Runtime()
    watch = host._watch_controls  # pyright: ignore[reportPrivateUsage]

    def watch_controls(
        stream: BinaryIO, stop: Event, paused: Event, errors: queue.SimpleQueue[Exception]
    ) -> None:
        try:
            watch(stream, stop, paused, errors)
        finally:
            runtime.control_done.set()

    def frame_scene(runner: RuntimeInspectorRunner) -> None:
        del runner

    monkeypatch.setattr(host, "IsaacSimApplication", runtime.make_application)
    monkeypatch.setattr(host, "IsaacSimBackendAdapter", runtime.make_adapter)
    monkeypatch.setattr(
        host,
        "RuntimeInspectorRunner",
        type("Factory", (), {"create": staticmethod(runtime.make_runner)}),
    )
    monkeypatch.setattr(host, "_watch_controls", watch_controls)
    monkeypatch.setattr(host, "_frame_scene", frame_scene)
    return runtime


def _config(pack: Path, *, viewer: bool = False) -> RuntimeInspectorConfig:
    return RuntimeInspectorConfig(
        pack_path=pack,
        backend="isaacsim",
        duration_s=0.03,
        dt_s=0.01,
        publish_hz=100,
        real_time_factor=1_000_000,
        viewer_enabled=viewer,
    )


def _run(runtime: _Runtime, config: RuntimeInspectorConfig, output: _Output) -> int:
    runtime.controls.send(RuntimeInitialize(config=config))
    return host.run_runtime_inspector_process(
        cast("BinaryIO", runtime.controls), output, io.StringIO()
    )


def test_completed_work_is_cleaned_before_terminal_and_native_fast_exit(
    runtime: _Runtime,
    example_pack_dir: Path,
) -> None:
    runtime.fast_exit = True
    output = _Output(runtime)
    with pytest.raises(SystemExit) as exited:
        _run(runtime, _config(example_pack_dir), output)
    assert exited.value.code == 0
    assert runtime.events.count("physics_step") == 3
    assert runtime.events.index("adapter_cleanup") < runtime.events.index("terminal:completed")
    assert runtime.events.index("terminal:completed") < runtime.events.index("application_close")
    assert runtime.control_done.is_set()
    frames = [m.frame for m in output.messages if isinstance(m, RuntimeFrame)]
    assert frames[-1].view.source.world_time_s == pytest.approx(0.03)


@pytest.mark.parametrize("failure", ["step", "cleanup"])
def test_failed_work_cannot_be_reported_as_success_by_native_zero_exit(
    runtime: _Runtime,
    example_pack_dir: Path,
    failure: str,
) -> None:
    runtime.fast_exit = True
    runtime.step_error = failure == "step"
    runtime.cleanup_error = failure == "cleanup"
    output = _Output(runtime)
    with pytest.raises(SystemExit) as exited:
        _run(runtime, _config(example_pack_dir), output)
    assert exited.value.code == 0
    assert runtime.events.index("adapter_cleanup") < runtime.events.index("terminal:failed")
    assert runtime.events.index("terminal:failed") < runtime.events.index("application_close")
    assert any(isinstance(m, RuntimeErrorMessage) and failure in m.message for m in output.messages)
    assert isinstance(output.messages[-1], RuntimeFinished)
    assert output.messages[-1].reason is RuntimeFinishedReason.FAILED


@pytest.mark.parametrize("malformed", [False, True])
def test_control_during_startup_skips_backend_loading_and_preserves_failure(
    runtime: _Runtime,
    example_pack_dir: Path,
    malformed: bool,
) -> None:
    def control_during_startup() -> None:
        if malformed:
            runtime.controls.lines.put(b"invalid control\n")
        else:
            runtime.controls.send(RuntimeStop())
        assert runtime.control_done.wait(2), "control reader did not observe startup command"

    runtime.on_start = control_during_startup
    output = _Output(runtime)
    result = _run(runtime, _config(example_pack_dir), output)
    assert result == (1 if malformed else 0)
    assert "adapter_create" not in runtime.events
    assert "physics_step" not in runtime.events
    assert runtime.application is not None
    reason = RuntimeFinishedReason.FAILED if malformed else RuntimeFinishedReason.STOPPED
    assert isinstance(output.messages[-1], RuntimeFinished)
    assert output.messages[-1].reason is reason
    assert runtime.events.index(f"terminal:{reason.value}") < runtime.events.index(
        "application_close"
    )


def test_native_window_exit_is_a_controlled_viewer_close(
    runtime: _Runtime,
    example_pack_dir: Path,
) -> None:
    def close_window(application: _Application) -> None:
        application.running = False

    runtime.on_update = close_window
    output = _Output(runtime)
    assert _run(runtime, _config(example_pack_dir, viewer=True), output) == 0
    assert "physics_step" not in runtime.events
    assert "adapter_cleanup" in runtime.events
    assert isinstance(output.messages[-1], RuntimeFinished)
    assert output.messages[-1].reason is RuntimeFinishedReason.VIEWER_CLOSED
    assert not any(isinstance(m, RuntimeErrorMessage) for m in output.messages)


def test_invalid_control_after_physics_cleans_up_and_reports_failure(
    runtime: _Runtime,
    example_pack_dir: Path,
) -> None:
    config = _config(example_pack_dir)

    def invalid_control() -> None:
        # Initialization is legal only as the first command, never mid-run.
        runtime.controls.send(RuntimeInitialize(config=config))
        assert runtime.control_done.wait(2), "control reader did not reject invalid command"

    runtime.on_step = invalid_control
    output = _Output(runtime)
    assert _run(runtime, config, output) == 1
    assert runtime.events.count("physics_step") == 1
    assert runtime.events.index("adapter_cleanup") < runtime.events.index("terminal:failed")
    assert any(
        isinstance(message, RuntimeErrorMessage) and "pause or stop" in message.message
        for message in output.messages
    )


@pytest.mark.parametrize(
    "demo, expected_profile",
    [
        *((demo, "freesn") for demo in sorted(FREESN_DEMOS)),
        (RuntimeDemo.SMORES_ONLINE_ASSEMBLY, "smores_ep"),
        (RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE, "smores_ep"),
        (RuntimeDemo.SMORES_DRIVER_TO_SNAKE, None),
        (RuntimeDemo.DOCK_UNDOCK, None),
    ],
)
def test_host_selects_contact_profile_for_each_built_in_physics_family(
    runtime: _Runtime,
    smores_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
    demo: RuntimeDemo,
    expected_profile: str | None,
) -> None:
    def stop_before_scene_loading(
        config: RuntimeInspectorConfig,
        *,
        backend_adapter: BackendAdapter,
        status_callback: StatusCallback | None = None,
    ) -> RuntimeInspectorRunner:
        del config, backend_adapter, status_callback
        raise ValueError("Test stopped before native scene loading")

    monkeypatch.setattr(
        host,
        "RuntimeInspectorRunner",
        type("Factory", (), {"create": staticmethod(stop_before_scene_loading)}),
    )
    config = replace(
        _config(smores_pack_dir), demo=demo, dt_s=0.001 if demo in FREESN_DEMOS else 0.01
    )
    output = _Output(runtime)
    assert _run(runtime, config, output) == 1
    assert runtime.contact_profiles == [expected_profile]
    assert "adapter_cleanup" in runtime.events
    assert "physics_step" not in runtime.events
    assert any(
        isinstance(message, RuntimeErrorMessage)
        and "Test stopped before native scene loading" in message.message
        for message in output.messages
    )


def test_pause_acknowledges_a_frozen_frame_while_kit_keeps_updating(
    runtime: _Runtime,
    example_pack_dir: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    application = runtime.make_application(headless=True)
    application.start()
    runner = runtime.make_runner(_config(example_pack_dir), backend_adapter=_Adapter(runtime))
    stop, paused = Event(), Event()
    paused.set()

    def render_paused(application: _Application) -> None:
        if application.updates <= 3:
            assert runner.session.world.time_s == 0.0
        if application.updates == 3:
            paused.clear()

    runtime.on_update = render_paused
    clock = [0.0]

    def monotonic() -> float:
        clock[0] += 0.02
        return clock[0]

    monkeypatch.setattr(host.time, "monotonic", monotonic)
    output = _Output(runtime)
    try:
        reason = host._execute(  # pyright: ignore[reportPrivateUsage]
            runner, cast("IsaacSimApplication", application), output, stop, paused
        )
        assert reason is RuntimeFinishedReason.COMPLETED
        acknowledgements = [m for m in output.messages if isinstance(m, RuntimePlaybackState)]
        assert [m.paused for m in acknowledgements] == [False, True, False]
        for index, message in enumerate(output.messages):
            if isinstance(message, RuntimePlaybackState) and message.paused:
                frozen = output.messages[index - 1]
                assert isinstance(frozen, RuntimeFrame)
                assert frozen.frame.view.source.world_time_s == 0.0
        assert application.updates >= 3
        assert runtime.events.count("physics_step") == 3
        assert runner.session.world.time_s == pytest.approx(0.03)
    finally:
        runner.shutdown()


@pytest.mark.parametrize(
    "fallback", [RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE, *sorted(FREESN_DEMOS)]
)
def test_custom_script_does_not_inherit_the_fallback_demo_contact_profile(
    runtime: _Runtime, example_pack_dir: Path, tmp_path: Path, fallback: RuntimeDemo
) -> None:
    script = tmp_path / "custom.py"
    script.write_text(
        "from types import SimpleNamespace\n"
        "from modsim_robotics.core.scene import SceneSpec\n"
        "from modsim_robotics.runtime.reconfiguration import "
        "ReconfigurationPhase, ReconfigurationStatus\n"
        "def build_scene(pack, config):\n"
        "    return SceneSpec.grid('generic_cube', 1, spacing_m=0.2)\n"
        "def build_scenario(session, config):\n"
        "    status = ReconfigurationStatus(ReconfigurationPhase.APPROACHING, 0.0, "
        "'custom', 'Custom', None, 0, 'Running')\n"
        "    return SimpleNamespace(session=session, status=status, "
        "step=lambda: session.step(config.dt_s))\n"
    )
    output = _Output(runtime)
    config = replace(
        _config(example_pack_dir),
        demo=fallback,
        script_path=script,
    )
    assert _run(runtime, config, output) == 0
    assert runtime.contact_profiles == [None]
    assert runtime.events.count("physics_step") == 3
    assert runtime.events.index("adapter_cleanup") < runtime.events.index("application_close")
