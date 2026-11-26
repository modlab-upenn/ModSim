"""Profile real backend runtime loops in isolated, externally sampled children.

The normal project interpreter owns psutil and optional nvidia-smi sampling.
The Isaac worker imports only the two namespaces staged by its normal launcher
and its existing SDK dependencies. No profiling package is installed in the SDK.
"""

from __future__ import annotations

import argparse
import cProfile
import hashlib
import importlib.metadata
import json
import math
import os
import platform
import pstats
import shutil
import signal
import subprocess
import sys
import time
import traceback
from collections.abc import Generator
from contextlib import contextmanager, suppress
from datetime import UTC, datetime
from pathlib import Path
from types import CodeType
from typing import Any

ROOT = Path(__file__).resolve().parents[2]


def _write_json(path: Path, value: object) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def _metadata() -> dict[str, Any]:
    import modsim_robotics

    source = Path(modsim_robotics.__file__).resolve().parent.parent
    digest = hashlib.sha256()
    for path in sorted(source.glob("modsim*/**/*.py")):
        digest.update(path.relative_to(source).as_posix().encode())
        digest.update(path.read_bytes())
    versions: dict[str, str | None] = {}
    for name in ("modsim-robotics", "numpy", "pydantic", "mujoco", "isaacsim"):
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            versions[name] = None
    return {
        "utc": datetime.now(UTC).isoformat(),
        "pid": os.getpid(),
        "python": sys.version,
        "executable": sys.executable,
        "sys_prefix": sys.prefix,
        "sys_path": list(sys.path),
        "platform": platform.platform(),
        "source_root": str(source),
        "source_sha256": digest.hexdigest(),
        "versions": versions,
    }


def _state(output: Path, phase: str) -> None:
    _write_json(output / "worker-state.json", {"phase": phase, "pid": os.getpid()})


def _worker(arguments: argparse.Namespace) -> int:
    # Keep this branch independent of psutil, matplotlib, memray, and the parent's
    # site-packages: this same stdlib-only entry point executes inside the SDK.
    from modsim_robotics.runtime.demos import RuntimeDemo
    from modsim_robotics.runtime.inspection_protocol import RuntimeFrame, encode_runtime_message
    from modsim_robotics.runtime.inspector_runner import (
        RuntimeInspectorConfig,
        RuntimeInspectorRunner,
    )

    output = arguments.output_dir
    report: dict[str, Any] = {
        "schema_version": 1,
        "status": "failed",
        "pid": os.getpid(),
        "backend": arguments.backend,
        "demo": arguments.demo,
        "requested_steps": arguments.steps,
        "completed_steps": 0,
        "warmup_steps": arguments.warmup_steps,
        "completed_warmup_steps": 0,
        "dt_s": arguments.dt,
        "frame_count": 0,
        "published_event_count": 0,
        "shutdown_requested": False,
        "backend_shutdown_completed": False,
        "profile_status": "not-requested" if arguments.profiler == "none" else "not-started",
    }
    application = adapter = runner = None
    profiler = cProfile.Profile() if arguments.profiler == "cprofile" else None
    profiling_started = False
    result = 1
    try:
        _state(output, "startup")
        report["metadata"] = _metadata()
        demo = RuntimeDemo(arguments.demo)
        config = RuntimeInspectorConfig(
            pack_path=arguments.pack,
            demo=demo,
            backend=arguments.backend,
            duration_s=(arguments.steps + arguments.warmup_steps) * arguments.dt,
            dt_s=arguments.dt,
            gravity=arguments.gravity,
            ground=arguments.ground,
            height_m=arguments.height,
            publish_hz=arguments.publish_hz,
            viewer_enabled=False,
        )
        if arguments.backend == "isaacsim":
            from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter
            from modsim_robotics_backend_isaacsim.application import IsaacSimApplication

            application = IsaacSimApplication(headless=True)
            application.start()
            adapter = IsaacSimBackendAdapter(
                application,
                timestep_s=config.dt_s,
                ground=config.ground,
                gravity=(0.0, 0.0, -9.81) if config.gravity else (0.0, 0.0, 0.0),
                contact_profile="smores_ep"
                if demo
                in {RuntimeDemo.SMORES_ONLINE_ASSEMBLY, RuntimeDemo.SMORES_ONLINE_DRIVER_TO_SNAKE}
                else None,
            )
        runner = RuntimeInspectorRunner.create(config, backend_adapter=adapter)
        report["initial_time_s"] = runner.session.world.time_s
        report["module_count"] = len(runner.session.world.modules)
        _state(output, "warmup")
        for _ in range(arguments.warmup_steps):
            runner.step()
            report["completed_warmup_steps"] += 1
        initial_frame = runner.frame()
        report["measurement_initial_time_s"] = runner.session.world.time_s
        # Match the live host's 60 Hz Kit service cadence without wall-clock
        # pacing. Frame publication follows simulation time and includes encoding.
        next_update = time.monotonic()
        publish_every = max(1, round(1.0 / (arguments.dt * arguments.publish_hz)))
        report["publish_every_steps"] = publish_every
        _state(output, "profiled-loop")
        started = time.perf_counter()
        if profiler is not None:
            profiler.enable()
            profiling_started = True
        with (output / "frames.jsonl").open("wb") as frames:
            frames.write(encode_runtime_message(RuntimeFrame(frame=initial_frame)))
            report["frame_count"] += 1
            report["published_event_count"] += len(initial_frame.events)
            for step in range(1, arguments.steps + 1):
                if application is not None and time.monotonic() >= next_update:
                    application.update()
                    next_update = time.monotonic() + 1.0 / 60.0
                runner.step()
                report["completed_steps"] = step
                if runner.scenario.status.phase.value == "failed":
                    raise RuntimeError(runner.scenario.status.detail)
                if step % publish_every == 0 or step == arguments.steps:
                    frame = runner.frame()
                    frames.write(encode_runtime_message(RuntimeFrame(frame=frame)))
                    report["frame_count"] += 1
                    report["published_event_count"] += len(frame.events)
        if profiler is not None:
            profiler.disable()
        report["loop_wall_s"] = time.perf_counter() - started
        frame = runner.frame()
        report.update(
            status="passed",
            simulation_time_s=runner.session.world.time_s,
            scenario_phase=runner.scenario.status.phase.value,
            scenario_detail=runner.scenario.status.detail,
            metrics=frame.metrics.as_dict(),
            event_count=len(runner.session.world.event_log),
        )
        result = 0
    except Exception as error:
        report["error"] = f"{type(error).__name__}: {error}"
        traceback.print_exc()
    finally:
        if profiler is not None and profiling_started:
            profiler.disable()
            try:
                observed_calls = sum(
                    entry.callcount
                    for entry in profiler.getstats()
                    if isinstance(entry.code, CodeType)
                    and entry.code.co_filename.endswith("/runtime/inspector_runner.py")
                    and entry.code.co_name == "step"
                )
                report["profile_status"] = (
                    "passed" if observed_calls == report["completed_steps"] else "partial"
                )
                report["profile_runner_step_calls"] = observed_calls
                if report["profile_status"] == "partial":
                    report["profile_warning"] = (
                        "cProfile did not record every confirmed RuntimeInspectorRunner.step call. "
                        "Native engine instrumentation may interfere; use an external sampler "
                        "for CPU attribution and do not treat these cumulative times as complete."
                    )
                profiler.dump_stats(str(output / "cpu.pstats"))
                with (output / "cpu.txt").open("w", encoding="utf-8") as stream:
                    if report.get("profile_warning"):
                        stream.write(f"WARNING: {report['profile_warning']}\n\n")
                    pstats.Stats(profiler, stream=stream).sort_stats("cumulative").print_stats(80)
            except Exception as error:
                report.update(status="failed", error=f"Profile export: {error}")
                result = 1
                traceback.print_exc()
        _state(output, "cleanup")
        try:
            if runner is not None:
                runner.shutdown()
            elif adapter is not None:
                adapter.shutdown()
            report["backend_shutdown_completed"] = True
        except Exception as error:
            report.update(status="failed", error=f"Backend cleanup: {error}")
            result = 1
            traceback.print_exc()
        # Kit fast shutdown may terminate Python inside close(): these durable
        # artifacts plus the OS exit status are the parent's completion evidence.
        report["shutdown_requested"] = True
        _write_json(output / "worker.json", report)
        if application is not None:
            application.close()
    return result


@contextmanager
def _launch(
    arguments: argparse.Namespace,
) -> Generator[tuple[str, dict[str, str], Path], None, None]:
    environment = os.environ.copy()
    environment.update(PYTHONNOUSERSITE="1", PYTHONUNBUFFERED="1")
    if arguments.backend == "isaacsim":
        from modsim_robotics_backend_isaacsim.process import isaacsim_runtime_launch

        with isaacsim_runtime_launch(arguments.isaacsim_python) as (command, environment, working):
            yield command[0], environment, working
    else:
        yield sys.executable, environment, ROOT


def _process_sample(
    process: Any, elapsed: float, previous: dict[int, tuple[float, float]]
) -> list[dict[str, Any]]:
    import psutil

    rows: list[dict[str, Any]] = []
    try:
        processes = [process, *process.children(recursive=True)]
    except psutil.Error:
        processes = [process]
    for current in processes:
        try:
            memory = current.memory_full_info()
            cpu = current.cpu_times()
            total = cpu.user + cpu.system
            old = previous.get(current.pid)
            percent = (
                100.0 * (total - old[1]) / (elapsed - old[0])
                if old is not None and elapsed > old[0]
                else None
            )
            previous[current.pid] = elapsed, total
            rows.append(
                {
                    "pid": current.pid,
                    "role": "worker" if current.pid == process.pid else "descendant",
                    "created_at_s": current.create_time(),
                    "rss_bytes": memory.rss,
                    "uss_bytes": getattr(memory, "uss", None),
                    "pss_bytes": getattr(memory, "pss", None),
                    "cpu_user_s": cpu.user,
                    "cpu_system_s": cpu.system,
                    "cpu_percent": percent,
                    "threads": current.num_threads(),
                }
            )
        except psutil.AccessDenied:
            rows.append({"pid": current.pid, "error": "access denied"})
        except psutil.Error:
            continue
    return rows


def _gpu_sample() -> dict[str, Any]:
    executable = shutil.which("nvidia-smi")
    if executable is None:
        return {"available": False, "error": "nvidia-smi is not installed"}
    try:
        completed = subprocess.run(
            [
                executable,
                "--query-gpu=index,name,memory.used,memory.total,utilization.gpu",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            timeout=2,
            check=False,
        )
        if completed.returncode:
            return {
                "available": False,
                "error": completed.stderr.strip() or completed.stdout.strip(),
            }
        devices: list[dict[str, str | int | float]] = []
        for line in completed.stdout.splitlines():
            index, name, used, total, utilization = (part.strip() for part in line.split(","))
            devices.append(
                {
                    "index": int(index),
                    "name": name,
                    "used_mib": float(used),
                    "total_mib": float(total),
                    "utilization_percent": float(utilization),
                }
            )
        return {"available": True, "devices": devices}
    except (OSError, ValueError, subprocess.TimeoutExpired) as error:
        return {"available": False, "error": str(error)}


def _stop(child: subprocess.Popen[bytes]) -> None:
    if child.poll() is not None:
        return
    with suppress(ProcessLookupError):
        os.killpg(child.pid, signal.SIGTERM)
    try:
        child.wait(timeout=5)
    except subprocess.TimeoutExpired:
        with suppress(ProcessLookupError):
            os.killpg(child.pid, signal.SIGKILL)
        child.wait(timeout=5)


def _validate_worker(worker: dict[str, Any], arguments: argparse.Namespace, pid: int) -> None:
    if (
        worker.get("status") != "passed"
        or worker.get("pid") != pid
        or worker.get("backend") != arguments.backend
        or worker.get("demo") != arguments.demo
        or worker.get("shutdown_requested") is not True
        or worker.get("backend_shutdown_completed") is not True
        or worker.get("completed_steps") != arguments.steps
        or worker.get("completed_warmup_steps") != arguments.warmup_steps
        or worker.get("scenario_phase") == "failed"
        or not isinstance(worker.get("module_count"), int)
        or worker["module_count"] < 1
        or not isinstance(worker.get("frame_count"), int)
        or worker["frame_count"] < 1
    ):
        raise ValueError(
            f"Worker did not confirm completed runtime work: {worker.get('error', '')}"
        )
    initial = worker.get("measurement_initial_time_s")
    final = worker.get("simulation_time_s")
    if (
        not isinstance(initial, (float, int))
        or isinstance(initial, bool)
        or not isinstance(final, (float, int))
        or isinstance(final, bool)
        or not math.isfinite(final)
        or not math.isclose(
            final - initial, arguments.steps * arguments.dt, rel_tol=1e-7, abs_tol=1e-9
        )
    ):
        raise ValueError("Worker did not advance the requested measured simulation time")
    metrics = worker.get("metrics", {})
    if (
        metrics.get("module_count_total") != worker["module_count"]
        or metrics.get("event_count_total") != worker.get("event_count")
        or metrics.get("time_s") != final
        or worker.get("published_event_count") != worker.get("event_count")
    ):
        raise ValueError("Worker metrics and canonical world counts disagree")


def _parent(arguments: argparse.Namespace) -> int:
    import psutil

    output = arguments.output_dir
    if any((output / name).exists() for name in ("native.json", "worker.json", "cpu.pstats")):
        raise FileExistsError("Use a new output directory to avoid stale profiling evidence")
    report: dict[str, Any] = {
        "schema_version": 1,
        "kind": "native-runtime-profile",
        "backend": arguments.backend,
        "profiler": arguments.profiler,
        "status": "failed",
        "parent_metadata": _metadata(),
        "configuration": {
            key: str(value) if isinstance(value, Path) else value
            for key, value in vars(arguments).items()
            if key != "worker"
        },
        "memory_scope": "Externally sampled worker and descendants; summed RSS can double-count "
        "shared pages. USS/PSS are OS observations. A bounded sample is not proof of no leaks.",
        "gpu_scope": "System-wide per-device nvidia-smi totals at most once per second, including "
        "other applications; not ModSim allocation attribution or CPU PhysX GPU utilization.",
        "cpu_scope": "cProfile covers the post-warmup runtime loop and frame encoding; "
        "startup, warmup, cleanup excluded. Instrumented timing is not an unprofiled benchmark.",
        "samples": [],
        "gpu_samples": [],
    }
    started = time.monotonic()
    with _launch(arguments) as (python, environment, working):
        command = [
            str(python),
            str(Path(__file__).resolve()),
            "--worker",
            "--backend",
            arguments.backend,
            "--pack",
            str(arguments.pack),
            "--demo",
            arguments.demo,
            "--steps",
            str(arguments.steps),
            "--warmup-steps",
            str(arguments.warmup_steps),
            "--dt",
            str(arguments.dt),
            "--profiler",
            arguments.profiler,
            "--publish-hz",
            str(arguments.publish_hz),
            "--height",
            str(arguments.height),
            "--output-dir",
            str(output),
        ]
        if arguments.gravity:
            command.append("--gravity")
        if arguments.ground:
            command.append("--ground")
        report["command"] = command
        with (
            (output / "stdout.log").open("wb") as stdout,
            (output / "stderr.log").open("wb") as stderr,
            (output / "memory.jsonl").open("w", encoding="utf-8", buffering=1) as observations,
        ):
            child = subprocess.Popen(
                command,
                cwd=working,
                env=environment,
                stdin=subprocess.DEVNULL,
                stdout=stdout,
                stderr=stderr,
                start_new_session=True,
            )
            process = psutil.Process(child.pid)
            report["worker_pid"] = child.pid
            previous: dict[int, tuple[float, float]] = {}
            next_sample = next_gpu = 0.0
            try:
                while child.poll() is None:
                    elapsed = time.monotonic() - started
                    if elapsed > arguments.timeout:
                        raise TimeoutError(f"Runtime exceeded {arguments.timeout:g} seconds")
                    if elapsed >= next_sample:
                        try:
                            phase = json.loads((output / "worker-state.json").read_text())["phase"]
                        except (OSError, ValueError, KeyError):
                            phase = "launching"
                        row = {
                            "elapsed_s": elapsed,
                            "phase": phase,
                            "processes": _process_sample(process, elapsed, previous),
                        }
                        report["samples"].append(row)
                        observations.write(json.dumps(row, allow_nan=False) + "\n")
                        next_sample = elapsed + 1.0
                    if elapsed >= next_gpu:
                        report["gpu_samples"].append({"elapsed_s": elapsed, **_gpu_sample()})
                        next_gpu = time.monotonic() - started + 1.0
                    time.sleep(0.05)
                report["child_exit_status"] = child.wait()
                worker = json.loads((output / "worker.json").read_text())
                report["worker"] = worker
                if child.returncode != 0:
                    raise RuntimeError(f"Runtime child exited with status {child.returncode}")
                _validate_worker(worker, arguments, child.pid)
                report["status"] = "passed"
            except (OSError, ValueError, RuntimeError, TimeoutError) as error:
                report["error"] = f"{type(error).__name__}: {error}"
            finally:
                _stop(child)
                report["child_exit_status"] = child.returncode
                report["wall_s"] = time.monotonic() - started
                _write_json(output / "native.json", report)
    print(f"{arguments.backend}: {report['status']}; report: {output / 'native.json'}")
    if report.get("worker", {}).get("profile_warning"):
        print(f"CPU profile warning: {report['worker']['profile_warning']}")
    return 0 if report["status"] == "passed" else 1


def _positive(value: str) -> float:
    parsed = float(value)
    if not math.isfinite(parsed) or parsed <= 0.0:
        raise argparse.ArgumentTypeError("must be positive and finite")
    return parsed


def _count(value: str) -> int:
    parsed = int(value)
    if parsed < 1:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return parsed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("mock", "mujoco", "isaacsim"), required=True)
    parser.add_argument("--isaacsim-python", type=Path)
    parser.add_argument("--pack", type=Path, required=True)
    parser.add_argument("--demo", default="dock")
    parser.add_argument("--steps", type=_count, default=1000)
    parser.add_argument("--warmup-steps", type=int, default=10)
    parser.add_argument("--dt", type=_positive, default=0.002)
    parser.add_argument("--timeout", type=_positive, default=180.0)
    parser.add_argument("--profiler", choices=("cprofile", "none"), default="cprofile")
    parser.add_argument("--publish-hz", type=_positive, default=20.0)
    parser.add_argument("--gravity", action="store_true")
    parser.add_argument("--ground", action="store_true")
    parser.add_argument("--height", type=float, default=0.0)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    arguments = parser.parse_args()
    if arguments.warmup_steps < 0 or not math.isfinite(arguments.height):
        parser.error("warmup-steps must be nonnegative and height must be finite")
    arguments.pack = arguments.pack.expanduser().absolute()
    arguments.output_dir = arguments.output_dir.expanduser().absolute()
    arguments.output_dir.mkdir(parents=True, exist_ok=True)
    return _worker(arguments) if arguments.worker else _parent(arguments)


if __name__ == "__main__":
    raise SystemExit(main())
