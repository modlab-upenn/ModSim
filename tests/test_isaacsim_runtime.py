"""Opt-in native Runtime Inspector protocol and seven-module execution checks."""

from __future__ import annotations

import hashlib
import json
import math
import os
import queue
import shutil
import subprocess
import sys
import time
from collections import Counter, deque
from contextlib import suppress
from pathlib import Path
from threading import Thread
from types import TracebackType

import pytest

from modsim_robotics.core.transforms import angle_between
from modsim_robotics.demo_configs.smores_driver_to_snake import build_plan
from modsim_robotics.model_views.models import ModuleTopologyGraphView, SphericalAttachmentView
from modsim_robotics.robot_packs.schema import SurfaceRealization
from modsim_robotics.runtime.demos import RuntimeDemo
from modsim_robotics.runtime.inspection import RuntimeEventRow, RuntimeInspectorFrame
from modsim_robotics.runtime.inspection_protocol import (
    RuntimeError,
    RuntimeFinished,
    RuntimeFinishedReason,
    RuntimeFrame,
    RuntimeHello,
    RuntimeInitialize,
    RuntimePlaybackState,
    RuntimeProtocolFramer,
    RuntimeProtocolMessage,
    RuntimeSetPaused,
    RuntimeStop,
    encode_runtime_message,
)
from modsim_robotics.runtime.inspector_runner import RuntimeInspectorConfig
from modsim_robotics_backend_isaacsim._native_bridge import bridge_available, bridge_path
from modsim_robotics_backend_isaacsim.process import ISAAC_SIM_PYTHON_ENV

pytestmark = pytest.mark.isaacsim


class _NativeRuntime:
    """Control a real host while validating every stdout byte as protocol."""

    def __init__(self, interpreter: str, directory: Path) -> None:
        self.log_path = directory / "native-runtime.log"
        self._diagnostics = self.log_path.open("wb")
        environment = os.environ.copy()
        environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
        environment["PYTHONNOUSERSITE"] = "1"
        environment["PYTHONUNBUFFERED"] = "1"
        self.process = subprocess.Popen(
            [
                interpreter,
                "-m",
                "modsim_robotics_backend_isaacsim.runtime_inspector_process",
            ],
            cwd=directory,
            env=environment,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=self._diagnostics,
        )
        assert self.process.stdin is not None and self.process.stdout is not None
        self._input = self.process.stdin
        self._output = self.process.stdout
        self._chunks: queue.Queue[bytes | Exception | None] = queue.Queue()
        self._framer = RuntimeProtocolFramer()
        self._pending: deque[RuntimeProtocolMessage] = deque()
        self.messages: list[RuntimeProtocolMessage] = []
        self._eof = False
        self._reader = Thread(target=self._read_stdout, name="IsaacRuntimeTestOutput", daemon=True)
        self._reader.start()

    def _read_stdout(self) -> None:
        try:
            while chunk := os.read(self._output.fileno(), 64 * 1024):
                self._chunks.put(chunk)
        except Exception as error:
            self._chunks.put(error)
        finally:
            self._chunks.put(None)

    def send(self, *messages: RuntimeProtocolMessage) -> None:
        self._input.write(b"".join(encode_runtime_message(message) for message in messages))
        self._input.flush()

    def receive(self, timeout_s: float) -> RuntimeProtocolMessage | None:
        deadline = time.monotonic() + timeout_s
        while not self._pending:
            if self._eof:
                return None
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            try:
                chunk = self._chunks.get(timeout=remaining)
            except queue.Empty:
                return None
            if chunk is None:
                self._eof = True
                self._framer.finish()
                return None
            if isinstance(chunk, Exception):
                raise AssertionError(f"Could not read runtime stdout: {chunk}") from chunk
            # Do not filter Kit logs here: a single unframed stdout line must
            # fail this test just as it would fail the actual Studio client.
            self._pending.extend(self._framer.feed(chunk))
        message = self._pending.popleft()
        self.messages.append(message)
        if isinstance(message, RuntimeFinished):
            # The parent closes its write channel at the terminal message so
            # the child's blocked control reader can finish before Kit closes.
            self._input.close()
        return message

    def wait_for(self, kind: type[RuntimeProtocolMessage], timeout_s: float = 180.0) -> object:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            message = self.receive(max(0.0, deadline - time.monotonic()))
            if isinstance(message, kind):
                return message
            if message is None:
                break
        raise AssertionError(
            f"Runtime did not publish {kind.__name__}; "
            f"received {[message.kind for message in self.messages]}\n{self.diagnostics()}"
        )

    def wait_for_playback(self, *, paused: bool) -> None:
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            message = self.receive(max(0.0, deadline - time.monotonic()))
            if isinstance(message, RuntimePlaybackState) and message.paused is paused:
                return
            if message is None or isinstance(message, RuntimeError | RuntimeFinished):
                break
        raise AssertionError(f"Runtime did not acknowledge paused={paused}\n{self.diagnostics()}")

    def collect_for(self, duration_s: float) -> tuple[RuntimeProtocolMessage, ...]:
        collected: list[RuntimeProtocolMessage] = []
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            message = self.receive(max(0.0, deadline - time.monotonic()))
            if message is None:
                break
            collected.append(message)
        return tuple(collected)

    def finish(self) -> int:
        exit_code = self.process.wait(timeout=30)
        self.collect_for(5.0)
        self._reader.join(timeout=5)
        assert not self._reader.is_alive(), self.diagnostics()
        assert self._eof and self._framer.buffered_bytes == 0, self.diagnostics()
        assert isinstance(self.messages[-1], RuntimeFinished), self.diagnostics()
        assert "control reader did not stop cleanly" not in self.diagnostics()
        assert "Fatal Python error" not in self.diagnostics()
        return exit_code

    def diagnostics(self) -> str:
        self._diagnostics.flush()
        return self.log_path.read_text(encoding="utf-8", errors="replace")[-12_000:]

    def close(self) -> None:
        if self.process.poll() is None:
            with suppress(BrokenPipeError, OSError, ValueError):
                self.send(RuntimeStop())
            with suppress(OSError, ValueError):
                self._input.close()
            try:
                self.process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=10)
        self._reader.join(timeout=5)
        self._output.close()
        self._input.close()
        self._diagnostics.close()

    def __enter__(self) -> _NativeRuntime:
        return self

    def __exit__(
        self,
        exception_type: type[BaseException] | None,
        exception: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()


@pytest.fixture
def isaac_interpreter() -> str:
    interpreter = os.environ.get(ISAAC_SIM_PYTHON_ENV)
    if not interpreter:
        pytest.skip(f"Set {ISAAC_SIM_PYTHON_ENV} to run native Isaac runtime tests")
    return interpreter


def _fingerprint(directory: Path) -> dict[str, str]:
    return {
        path.relative_to(directory).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in directory.rglob("*")
        if path.is_file()
    }


def _frames(runtime: _NativeRuntime) -> tuple[RuntimeInspectorFrame, ...]:
    return tuple(message.frame for message in runtime.messages if isinstance(message, RuntimeFrame))


def test_native_runtime_completes_full_driver_to_snake_and_obeys_pause_resume(
    isaac_interpreter: str, smores_pack_dir: Path, tmp_path: Path
) -> None:
    source_before = _fingerprint(smores_pack_dir)
    config = RuntimeInspectorConfig(
        pack_path=smores_pack_dir,
        backend="isaacsim",
        demo=RuntimeDemo.SMORES_DRIVER_TO_SNAKE,
        duration_s=14.0,
        dt_s=0.002,
        publish_hz=100.0,
        real_time_factor=100.0,
        viewer_enabled=False,
    )
    with _NativeRuntime(isaac_interpreter, tmp_path) as runtime:
        runtime.send(RuntimeInitialize(config=config))
        runtime.wait_for(RuntimeHello)
        runtime.wait_for(RuntimeFrame)
        runtime.send(RuntimeSetPaused(paused=True))
        runtime.wait_for_playback(paused=True)
        paused_time = _frames(runtime)[-1].metrics.time_s
        paused_messages = runtime.collect_for(0.15)
        assert not any(
            isinstance(message, RuntimeError | RuntimeFinished) for message in paused_messages
        )
        assert all(
            message.frame.metrics.time_s == paused_time
            for message in paused_messages
            if isinstance(message, RuntimeFrame)
        ), "Authoritative physics advanced after acknowledging pause"
        assert runtime.process.poll() is None
        runtime.send(RuntimeSetPaused(paused=False))
        runtime.wait_for_playback(paused=False)
        finished = runtime.wait_for(RuntimeFinished)
        assert finished == RuntimeFinished(reason=RuntimeFinishedReason.COMPLETED), (
            runtime.diagnostics()
        )
        assert runtime.finish() == 0, runtime.diagnostics()
        assert not any(isinstance(message, RuntimeError) for message in runtime.messages)
        frames = _frames(runtime)

    assert frames[0].backend_name == "isaacsim"
    assert frames[0].metrics.time_s == 0.0
    assert isinstance(frames[0].view, ModuleTopologyGraphView)
    assert len(frames[0].view.nodes) == 7
    assert len(frames[0].view.edges) == 6
    assert frames[0].metrics.assembly_count == 1
    cursor = 0
    events: list[str] = []
    for frame in frames:
        assert isinstance(frame.view, ModuleTopologyGraphView)
        assert frame.backend_name == "isaacsim"
        assert frame.event_start_sequence == cursor, (
            "Runtime lost or duplicated canonical event rows"
        )
        cursor = frame.next_event_sequence
        events.extend(row.kind for row in frame.events)
        assert frame.view.source.world_time_s == frame.metrics.time_s
        assert len(frame.view.nodes) == 7
        assert all(
            math.isfinite(value)
            for node in frame.view.nodes
            for value in (*node.world_position_m, *node.world_orientation_wxyz)
        )
    final = frames[-1]
    assert final.scenario is not None
    assert final.scenario.plan_id == "smores_driver_to_snake"
    assert final.scenario.phase.value == "complete"
    assert final.scenario.action_index == 3 and final.scenario.action_count == 4
    assert 0.0 < final.metrics.time_s <= config.duration_s
    assert final.metrics.time_s / config.dt_s == pytest.approx(
        round(final.metrics.time_s / config.dt_s), abs=1e-6
    )
    assert final.metrics.connection_count_active == 6
    assert final.metrics.assembly_count == 1
    assert final.metrics.largest_assembly_size == 7
    assert final.metrics.docking_success_count == 10
    assert final.metrics.undocking_success_count == 4
    assert final.metrics.docking_failure_count == 0
    assert final.metrics.undocking_failure_count == 0
    assert final.metrics.event_count_total == cursor
    kinds = Counter(events)
    assert kinds["DockCommitted"] == 10
    assert kinds["UndockCommitted"] == 4
    assert kinds["AssemblyMerged"] == 10
    assert kinds["AssemblySplit"] == 4
    assert kinds["DockFailed"] == kinds["UndockFailed"] == 0
    plan = build_plan()
    expected_connections = {str(pair.connection_id) for pair in plan.initial_connections}
    for action in plan.actions:
        assert action.undock is not None and action.dock is not None
        expected_connections.remove(str(action.undock.connection_id))
        expected_connections.add(str(action.dock.connection_id))
    assert isinstance(final.view, ModuleTopologyGraphView)
    assert {edge.connection_id for edge in final.view.edges} == expected_connections
    assert _fingerprint(smores_pack_dir) == source_before


def test_native_freesn_host_uses_default_bridge_and_streams_drive_lift_and_release(
    isaac_interpreter: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Run the Studio host with automatic FreeSN tuning and the global bridge cache."""
    monkeypatch.delenv("MODSIM_ISAACSIM_NATIVE_BRIDGE", raising=False)
    assert bridge_available(), (
        f"Build the matching native bridge in the default backend cache: {bridge_path()}. "
        "This acceptance case deliberately does not use an explicit bridge override."
    )
    source = Path(__file__).resolve().parents[1] / "examples/robot_packs/freesn"
    source_before = _fingerprint(source)
    pack = tmp_path / "selected-robot-pack"
    shutil.copytree(source, pack)
    config = RuntimeInspectorConfig(
        pack_path=pack,
        backend="isaacsim",
        demo=RuntimeDemo.FREESN_NODE,
        duration_s=7.0,
        dt_s=0.001,
        view_id="freesn_attachments",
        publish_hz=100.0,
        real_time_factor=10.0,
        viewer_enabled=False,
    )
    with _NativeRuntime(isaac_interpreter, tmp_path) as runtime:
        runtime.send(RuntimeInitialize(config=config))
        runtime.wait_for(RuntimeHello)
        runtime.wait_for(RuntimeFrame)
        runtime.send(RuntimeSetPaused(paused=True))
        runtime.wait_for_playback(paused=True)
        paused_time = _frames(runtime)[-1].metrics.time_s
        assert paused_time < config.duration_s
        paused_messages = runtime.collect_for(0.15)
        assert not any(
            isinstance(message, RuntimeError | RuntimeFinished) for message in paused_messages
        )
        assert all(
            message.frame.metrics.time_s == paused_time
            for message in paused_messages
            if isinstance(message, RuntimeFrame)
        )
        assert runtime.process.poll() is None
        runtime.send(RuntimeSetPaused(paused=False))
        runtime.wait_for_playback(paused=False)
        assert _frames(runtime)[-1].metrics.time_s == paused_time, (
            "Physics advanced while the host acknowledged a frozen pause boundary"
        )
        finished = runtime.wait_for(RuntimeFinished)
        assert finished == RuntimeFinished(reason=RuntimeFinishedReason.COMPLETED), (
            runtime.diagnostics()
        )
        assert runtime.finish() == 0, runtime.diagnostics()
        assert not any(isinstance(message, RuntimeError) for message in runtime.messages)
        frames = _frames(runtime)
    assert frames[0].metrics.time_s == 0.0
    cursor = 0
    rows: list[RuntimeEventRow] = []
    driver_travel: list[float] = []
    spinner_spin: list[float] = []
    spinner_samples: list[dict[str, float | str]] = []
    settled_spinner: tuple[float, float] | None = None
    spinner_start: float | None = None
    for frame in frames:
        assert frame.backend_name == "isaacsim"
        assert isinstance(frame.view, SphericalAttachmentView)
        assert frame.view.view_type == "spherical_attachment"
        assert len(frame.view.vertices_local) == 42 and len(frame.view.faces) == 80
        assert frame.view.source.world_time_s == frame.metrics.time_s
        assert frame.metrics.module_count_total == 3
        assert frame.event_start_sequence == cursor, "Lost or duplicated canonical event rows"
        cursor = frame.next_event_sequence
        rows.extend(frame.events)
        for surface in frame.view.surfaces:
            for cell in surface.attachments:
                assert cell.realization is SurfaceRealization.DRIVEN_FIXED
                assert all(
                    math.isfinite(value)
                    for value in (
                        *cell.normal_local,
                        cell.attachment.spin_rad,
                        cell.attachment.seat_gap_m,
                    )
                )
                if cell.point_module == "strut_0":
                    driver_travel.append(angle_between((0.0, 0.0, -1.0), cell.normal_local) * 0.06)
                elif cell.point_module == "strut_1":
                    if spinner_start is None:
                        spinner_start = cell.attachment.spin_rad
                    spinner_spin.append(
                        math.remainder(cell.attachment.spin_rad - spinner_start, math.tau)
                    )
                    travel = angle_between((1.0, 0.0, 0.0), cell.normal_local) * 0.06
                    phase = frame.scenario.phase.value if frame.scenario is not None else ""
                    spinner_samples.append(
                        {
                            "time_s": frame.metrics.time_s,
                            "phase": phase,
                            "travel_m": travel,
                            "spin_rad": cell.attachment.spin_rad,
                        }
                    )
                    if phase == "pivoting":
                        settled_spinner = (frame.metrics.time_s, travel)
    (tmp_path / "freesn-spinner-samples.json").write_text(json.dumps(spinner_samples, indent=2))
    (tmp_path / "freesn-final-frame.json").write_text(frames[-1].model_dump_json(indent=2))
    # DTO publication samples the physical trajectory. These bounds allow a few
    # missed early samples while distinguishing driving/spinning from a static weld.
    assert driver_travel and max(driver_travel) == pytest.approx(0.0228518, abs=0.0015)
    assert spinner_spin and max(spinner_spin) == pytest.approx(math.radians(50), abs=0.05)
    # The shared scenario measures drift after 1 s of drive and 1 s of settling,
    # immediately before the magnet-lift phase. Match that physical phase.
    assert settled_spinner is not None and settled_spinner[0] >= 1.8
    assert settled_spinner[1] < 0.0001
    final = frames[-1]
    assert final.scenario is not None and final.scenario.plan_id == "freesn_node"
    assert final.scenario.phase.value == "complete"
    assert 6.5 <= final.metrics.time_s <= config.duration_s
    assert final.metrics.time_s / config.dt_s == pytest.approx(
        round(final.metrics.time_s / config.dt_s), abs=1e-6
    )
    assert final.metrics.connection_count_active == final.metrics.surface_slots_occupied == 0
    assert final.metrics.docking_success_count == final.metrics.undocking_success_count == 2
    assert final.metrics.connector_overload_count == 2 and final.metrics.assembly_count == 3
    assert final.metrics.docking_failure_count == final.metrics.undocking_failure_count == 0
    assert final.metrics.event_count_total == cursor
    assert isinstance(final.view, SphericalAttachmentView)
    assert not any(surface.attachments for surface in final.view.surfaces)
    kinds = Counter(row.kind for row in rows)
    assert kinds["DockCommitted"] == kinds["UndockCommitted"] == 2
    assert kinds["AssemblyMerged"] == kinds["AssemblySplit"] == 2
    releases = [row for row in rows if row.kind == "ConnectorOverloaded"]
    assert len(releases) == 2
    for row in releases:
        assert row.overload_quantity == "magnet_height"
        assert row.force_limit_n == 0.003
        assert row.measured_force_n is not None and 0.003 < row.measured_force_n < 0.003005
    assert _fingerprint(pack) == source_before
    assert _fingerprint(source) == source_before


def test_native_runtime_honors_stop_sent_during_startup(
    isaac_interpreter: str, smores_pack_dir: Path, tmp_path: Path
) -> None:
    config = RuntimeInspectorConfig(
        pack_path=smores_pack_dir,
        backend="isaacsim",
        demo=RuntimeDemo.SMORES_DRIVER_TO_SNAKE,
        duration_s=14.0,
        dt_s=0.002,
        viewer_enabled=False,
    )
    with _NativeRuntime(isaac_interpreter, tmp_path) as runtime:
        # One write keeps Stop next to initialization even during cold Kit
        # startup. The host must honor it before entering the scenario loop.
        runtime.send(RuntimeInitialize(config=config), RuntimeStop())
        finished = runtime.wait_for(RuntimeFinished)
        assert finished == RuntimeFinished(reason=RuntimeFinishedReason.STOPPED), (
            runtime.diagnostics()
        )
        assert runtime.finish() == 0, runtime.diagnostics()
        assert isinstance(runtime.messages[0], RuntimeHello)
        assert not any(isinstance(message, RuntimeError) for message in runtime.messages)
        assert all(frame.metrics.time_s == 0.0 for frame in _frames(runtime))


def test_native_runtime_reports_failed_initialization_and_closes_cleanly(
    isaac_interpreter: str, tmp_path: Path
) -> None:
    missing = tmp_path / "missing-pack"
    config = RuntimeInspectorConfig(pack_path=missing, backend="isaacsim", viewer_enabled=False)
    with _NativeRuntime(isaac_interpreter, tmp_path) as runtime:
        runtime.send(RuntimeInitialize(config=config))
        finished = runtime.wait_for(RuntimeFinished)
        assert finished == RuntimeFinished(reason=RuntimeFinishedReason.FAILED), (
            runtime.diagnostics()
        )
        # NVIDIA's fast application shutdown can exit zero after a failure;
        # the strict terminal protocol reason remains authoritative.
        assert runtime.finish() in {0, 1}, runtime.diagnostics()
        failures = [message for message in runtime.messages if isinstance(message, RuntimeError)]
        assert len(failures) == 1
        assert "missing-pack" in failures[0].message
        assert isinstance(runtime.messages[0], RuntimeHello)
        assert not _frames(runtime)


@pytest.mark.parametrize(
    "demo",
    (RuntimeDemo.SMORES_ONLINE_ASSEMBLY, RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE),
)
def test_native_online_runtime_reaches_the_committed_seven_module_goal(
    isaac_interpreter: str, smores_pack_dir: Path, tmp_path: Path, demo: RuntimeDemo
) -> None:
    """Exercise the exact Studio host, including planner DTOs and native docking."""
    source_before = _fingerprint(smores_pack_dir)
    config = RuntimeInspectorConfig(
        pack_path=smores_pack_dir,
        backend="isaacsim",
        demo=demo,
        duration_s=360.0,
        dt_s=0.002,
        gravity=True,
        ground=True,
        height_m=0.05,
        publish_hz=5.0,
        real_time_factor=100.0,
        viewer_enabled=False,
    )
    with _NativeRuntime(isaac_interpreter, tmp_path) as runtime:
        runtime.send(RuntimeInitialize(config=config))
        deadline = time.monotonic() + 1800.0
        next_progress = 0.0
        finished = None
        while time.monotonic() < deadline:
            message = runtime.receive(30.0)
            if isinstance(message, RuntimeFrame):
                frame = message.frame
                assert isinstance(frame.view, ModuleTopologyGraphView)
                assert frame.planning is not None
                assert len(frame.view.nodes) == 7
                assert frame.view.source.world_time_s == frame.metrics.time_s
                if frame.metrics.time_s >= next_progress:
                    assert frame.scenario is not None
                    (tmp_path / "online-progress.json").write_text(
                        frame.model_dump_json(indent=2), encoding="utf-8"
                    )
                    print(
                        f"{demo.value}: {frame.metrics.time_s:.1f}s {frame.scenario.detail}; "
                        + "; ".join(
                            f"{action.action.id}={action.phase} ({action.reason})"
                            for action in frame.planning.actions
                            if action.phase != "pending"
                        ),
                        file=sys.stderr,
                        flush=True,
                    )
                    next_progress = frame.metrics.time_s + 20.0
            if isinstance(message, RuntimeFinished):
                finished = message
                break
            if message is None and runtime.process.poll() is not None:
                break
        if _frames(runtime):
            (tmp_path / "online-final.json").write_text(
                _frames(runtime)[-1].model_dump_json(indent=2), encoding="utf-8"
            )
        assert finished == RuntimeFinished(reason=RuntimeFinishedReason.COMPLETED), (
            f"{finished}; last frame: {_frames(runtime)[-1].scenario if _frames(runtime) else None}"
            f"\n{runtime.diagnostics()}"
        )
        assert runtime.finish() == 0, runtime.diagnostics()
        assert not any(isinstance(message, RuntimeError) for message in runtime.messages)
        frames = _frames(runtime)
    final = frames[-1]
    assert isinstance(final.view, ModuleTopologyGraphView)
    assert final.scenario is not None and final.scenario.phase.value == "complete"
    assert final.planning is not None
    plan = final.planning.plan
    assignment = {item.goal_node: item.module_id for item in plan.assignments}
    expected = {
        tuple(
            sorted((f"{assignment[edge.a]}/{edge.face_a}", f"{assignment[edge.b]}/{edge.face_b}"))
        )
        for edge in plan.goal.edges
    }
    assert {
        tuple(sorted((edge.connector_a, edge.connector_b))) for edge in final.view.edges
    } == expected
    assert final.metrics.connection_count_active == 6
    assert final.metrics.assembly_count == 1
    assert final.metrics.docking_failure_count == 0
    assert final.metrics.undocking_failure_count == 0
    assert _fingerprint(smores_pack_dir) == source_before
