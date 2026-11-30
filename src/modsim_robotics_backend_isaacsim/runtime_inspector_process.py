"""Main-thread Isaac host for Studio's existing Runtime Inspector protocol.

One child owns the application, backend, shared scenario runner, and model
views. Qt receives immutable protocol frames. Native stdout is redirected to
stderr by ``main()``; a private duplicate of stdout carries protocol records.
"""

from __future__ import annotations

import importlib
import os
import queue
import sys
import time
import traceback
from contextlib import redirect_stdout, suppress
from threading import Event, Thread
from typing import BinaryIO, TextIO

from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.inspection_protocol import (
    MAX_RUNTIME_MESSAGE_BYTES,
    RuntimeFinished,
    RuntimeFinishedReason,
    RuntimeFrame,
    RuntimeHello,
    RuntimeInitialize,
    RuntimePlaybackState,
    RuntimeProtocolError,
    RuntimeProtocolMessage,
    RuntimeSetPaused,
    RuntimeStatus,
    RuntimeStop,
    decode_runtime_message,
    encode_runtime_message,
)
from modsim_robotics.runtime.inspection_protocol import (
    RuntimeError as RuntimeErrorMessage,
)
from modsim_robotics.runtime.inspector_runner import (
    RuntimeInspectorConfig,
    RuntimeInspectorRunner,
    RuntimeInspectorSetupError,
)
from modsim_robotics.runtime.pacing import wall_clock_deadline_s
from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
from modsim_robotics_backend_isaacsim.application import IsaacSimApplication


def _send(stream: BinaryIO, message: RuntimeProtocolMessage) -> None:
    stream.write(encode_runtime_message(message))
    stream.flush()


def _read_configuration(stream: BinaryIO) -> RuntimeInspectorConfig:
    message = decode_runtime_message(stream.readline(MAX_RUNTIME_MESSAGE_BYTES + 1))
    if not isinstance(message, RuntimeInitialize) or message.config.backend != "isaacsim":
        raise RuntimeProtocolError("Isaac requires an initialize message selecting isaacsim.")
    return message.config


def _watch_controls(
    stream: BinaryIO,
    stop: Event,
    paused: Event,
    errors: queue.SimpleQueue[Exception],
) -> None:
    # The reader only changes control flags. All Kit/runtime work stays on the
    # main thread, and only that thread writes protocol records.
    try:
        while not stop.is_set():
            line = stream.readline(MAX_RUNTIME_MESSAGE_BYTES + 1)
            if not line:
                stop.set()
                return
            message = decode_runtime_message(line)
            if isinstance(message, RuntimeStop):
                stop.set()
            elif isinstance(message, RuntimeSetPaused):
                paused.set() if message.paused else paused.clear()
            else:
                raise RuntimeProtocolError("Isaac accepts only pause or stop after initialization.")
    except Exception as error:
        errors.put(error)
        stop.set()


def _frame_scene(runner: RuntimeInspectorRunner) -> None:
    """Frame the initial modules and add lighting without creating physics."""
    Gf = importlib.import_module("pxr.Gf")
    UsdGeom = importlib.import_module("pxr.UsdGeom")
    UsdLux = importlib.import_module("pxr.UsdLux")
    context = importlib.import_module("omni.usd").get_context()
    stage = context.get_stage()
    UsdLux.DomeLight.Define(stage, "/World/ModSim/RuntimeLight").CreateIntensityAttr(1000.0)
    viewport = importlib.import_module("omni.kit.viewport.utility").get_active_viewport()
    if viewport is None:
        return
    positions = [module.pose.translation for module in runner.session.world.modules.values()]
    centre = tuple(
        sum(position[axis] for position in positions) / len(positions) for axis in range(3)
    )
    extent = max(
        max(abs(position[axis] - centre[axis]) for axis in range(3)) for position in positions
    )
    distance = max(0.3, extent * 2.0 + 0.2)
    target = Gf.Vec3d(*centre)
    eye = target + Gf.Vec3d(distance, -1.5 * distance, 1.1 * distance)
    camera = UsdGeom.Xformable(stage.GetPrimAtPath(viewport.camera_path))
    camera.ClearXformOpOrder()
    camera.AddTransformOp().Set(
        Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse()
    )


def _execute(
    runner: RuntimeInspectorRunner,
    application: IsaacSimApplication,
    output: BinaryIO,
    stop: Event,
    paused: Event,
) -> RuntimeFinishedReason:
    config = runner.config
    _send(output, RuntimeFrame(frame=runner.frame()))
    _send(output, RuntimePlaybackState(paused=False))
    if config.viewer_enabled:
        _frame_scene(runner)
    completed_steps = 0
    was_paused = False
    terminal = False
    wall_started = time.monotonic()
    simulated_started = runner.session.world.time_s
    next_publish = wall_started + 1.0 / config.publish_hz
    next_update = wall_started
    while not stop.is_set():
        if not application.is_running():
            return RuntimeFinishedReason.VIEWER_CLOSED
        now = time.monotonic()
        if now >= next_update:
            application.update()
            next_update = time.monotonic() + 1.0 / 60.0
            if not application.is_running():
                return RuntimeFinishedReason.VIEWER_CLOSED
        requested_pause = paused.is_set()
        if requested_pause != was_paused and not terminal:
            _send(output, RuntimeFrame(frame=runner.frame()))
            _send(output, RuntimePlaybackState(paused=requested_pause))
            was_paused = requested_pause
            wall_started = time.monotonic()
            simulated_started = runner.session.world.time_s
        if terminal or requested_pause:
            stop.wait(0.01)
            continue
        deadline = wall_clock_deadline_s(
            wall_started, runner.session.world.time_s - simulated_started, config.real_time_factor
        )
        remaining = deadline - time.monotonic()
        if remaining > 0:
            stop.wait(min(remaining, 0.01))
            continue
        runner.step()
        completed_steps += 1
        if time.monotonic() >= next_publish:
            _send(output, RuntimeFrame(frame=runner.frame()))
            next_publish = time.monotonic() + 1.0 / config.publish_hz
        if completed_steps >= runner.step_count or runner.execution_finished:
            _send(output, RuntimeFrame(frame=runner.frame()))
            phase = runner.scenario.status.phase.value
            if phase == "failed":
                raise RuntimeInspectorSetupError(runner.scenario.status.detail)
            message = "Simulation complete" if phase == "complete" else "Time limit reached"
            _send(output, RuntimeStatus(message=message))
            if not config.viewer_enabled:
                return RuntimeFinishedReason.COMPLETED
            _send(
                output,
                RuntimeStatus(
                    message=f"{message}; Isaac viewer is holding the final state. "
                    "Close it or press Stop."
                ),
            )
            terminal = True
    return RuntimeFinishedReason.STOPPED


def _join_reader(stream: BinaryIO, thread: Thread | None, diagnostic: TextIO) -> None:
    if thread is None:
        return
    thread.join(timeout=0.5)
    if thread.is_alive():
        # A conforming parent closes stdin after RuntimeFinished. This fallback
        # is bounded for disconnected parents; never block Kit shutdown on I/O.
        with suppress(OSError, ValueError, AttributeError):
            os.close(stream.fileno())
        thread.join(timeout=0.5)
        if thread.is_alive():
            print("Isaac control reader did not stop before application shutdown", file=diagnostic)


def run_runtime_inspector_process(
    input_stream: BinaryIO,
    output_stream: BinaryIO,
    diagnostic_stream: TextIO,
) -> int:
    """Execute one Studio-controlled runtime on the Isaac process main thread.

    Application/backend initialization is deferred until a valid initialize
    message arrives. Pause and stop are read on a control thread; all mutable
    simulation state stays on this thread. Runtime resources are released before
    the terminal record; native application shutdown follows that record because
    NVIDIA's fast shutdown can exit Python inside ``close()``.

    Args:
        input_stream: Parent's bounded newline protocol commands.
        output_stream: Dedicated binary protocol stream, isolated from native logs.
        diagnostic_stream: Human-readable diagnostics, normally child stderr.

    Returns:
        Zero for controlled completion/stop, one for failure if Python returns.
        A failed terminal protocol record remains authoritative when native fast
        shutdown exits zero. The parent must require a terminal record and check
        its reason as well as the OS process status.
    """
    application: IsaacSimApplication | None = None
    adapter: IsaacSimBackendAdapter | None = None
    runner: RuntimeInspectorRunner | None = None
    config: RuntimeInspectorConfig | None = None
    reader: Thread | None = None
    stop, paused = Event(), Event()
    errors: queue.SimpleQueue[Exception] = queue.SimpleQueue()
    failure: Exception | None = None
    reason = RuntimeFinishedReason.FAILED
    connected = True
    with redirect_stdout(diagnostic_stream):
        try:
            _send(output_stream, RuntimeHello())
            config = _read_configuration(input_stream)
            reader = Thread(
                target=_watch_controls,
                args=(input_stream, stop, paused, errors),
                name="ModSimIsaacControl",
                daemon=True,
            )
            reader.start()
            if stop.is_set():
                reason = RuntimeFinishedReason.STOPPED
            else:
                _send(output_stream, RuntimeStatus(message="Starting Isaac Sim application…"))
                application = IsaacSimApplication(headless=not config.viewer_enabled)
                application.start()
                if stop.is_set():
                    reason = RuntimeFinishedReason.STOPPED
                else:
                    adapter = IsaacSimBackendAdapter(
                        application,
                        timestep_s=config.dt_s,
                        ground=config.ground,
                        gravity=(0.0, 0.0, -9.81) if config.gravity else (0.0, 0.0, 0.0),
                        contact_profile="smores_ep"
                        if config.script_path is None
                        and config.demo
                        in {
                            RuntimeDemo.SMORES_ONLINE_ASSEMBLY,
                            RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE,
                        }
                        else None,
                    )
                    runner = RuntimeInspectorRunner.create(
                        config,
                        backend_adapter=adapter,
                        status_callback=lambda status: _send(
                            output_stream, RuntimeStatus(message=status)
                        ),
                    )
                    reason = _execute(runner, application, output_stream, stop, paused)
            if not errors.empty():
                raise errors.get_nowait()
        except (BrokenPipeError, ConnectionError):
            connected = False
            reason = RuntimeFinishedReason.STOPPED
        except Exception as error:
            failure = error
            traceback.print_exception(error, file=diagnostic_stream)
        finally:
            try:
                if runner is not None:
                    runner.shutdown()
                elif adapter is not None:
                    adapter.shutdown()
            except Exception as error:
                failure = error
                traceback.print_exception(error, file=diagnostic_stream)
            if failure is not None:
                reason = RuntimeFinishedReason.FAILED
            if connected:
                with suppress(BrokenPipeError, OSError):
                    if failure is not None:
                        detail = str(failure).strip() or type(failure).__name__
                        location = f" for {config.pack_path}" if config is not None else ""
                        _send(
                            output_stream,
                            RuntimeErrorMessage(
                                message=f"Isaac Runtime Inspector failed{location}: {detail}"[:8192]
                            ),
                        )
                    _send(output_stream, RuntimeFinished(reason=reason))
            stop.set()
            _join_reader(input_stream, reader, diagnostic_stream)
            if application is not None:
                application.close()
    return 1 if failure is not None else 0


def main() -> None:
    """Reserve a clean protocol pipe before starting any native application.

    Raises:
        SystemExit: The host has finished; its status is passed to the interpreter.
    """
    # A Python-only redirect cannot intercept C++ writes to fd1. Native Kit and
    # its descendants inherit stderr for stdout; only this private, non-inherited
    # descriptor can write to the parent's protocol pipe.
    sys.stdout.flush()
    protocol_fd = os.dup(sys.stdout.fileno())
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    with os.fdopen(protocol_fd, "wb", buffering=0) as protocol:
        raise SystemExit(run_runtime_inspector_process(sys.stdin.buffer, protocol, sys.stderr))


if __name__ == "__main__":
    main()
