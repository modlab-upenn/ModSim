"""Run reproducible CPU, allocation, scaling, and retention investigations.

Reports describe measured workloads and source fingerprints. They do not prove
worst-case Big-O or that an entire application is free of memory leaks.
"""

from __future__ import annotations

import argparse
import cProfile
import gc
import hashlib
import html
import importlib.metadata
import importlib.util
import json
import math
import os
import platform
import pstats
import statistics
import subprocess
import sys
import time
import tracemalloc
from collections.abc import Callable
from datetime import UTC, datetime
from pathlib import Path
from typing import Any, cast

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from benchmarks._workloads import WORKLOADS, Workload, make_workload  # noqa: E402


def write_json(path: Path, value: object) -> None:
    """Write a portable, finite JSON report with a final newline."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def _git(*arguments: str) -> str:
    result = subprocess.run(
        ["git", *arguments], cwd=ROOT, capture_output=True, text=True, check=False, timeout=10
    )
    return result.stdout.strip() if result.returncode == 0 else "unavailable"


def metadata() -> dict[str, Any]:
    """Identify actual imported code, dirty worktree, hardware and interpreter."""
    import modsim_robotics

    source = Path(modsim_robotics.__file__).resolve().parent.parent
    digest = hashlib.sha256()
    for path in sorted(source.glob("modsim*/**/*.py")):
        digest.update(path.relative_to(source).as_posix().encode())
        digest.update(path.read_bytes())
    versions = {}
    for package in ("modsim-robotics", "numpy", "pydantic", "PySide6", "mujoco", "memray", "asv"):
        try:
            versions[package] = importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError:
            versions[package] = None
    return {
        "utc": datetime.now(UTC).isoformat(),
        "python": sys.version,
        "executable": sys.executable,
        "platform": platform.platform(),
        "cpu": platform.processor(),
        "cpu_count": os.cpu_count(),
        "commit": _git("rev-parse", "HEAD"),
        "branch": _git("branch", "--show-current"),
        "dirty": bool(_git("status", "--porcelain")),
        "source_root": str(source),
        "source_sha256": digest.hexdigest(),
        "versions": versions,
        "timing_instrumented": sys.getprofile() is not None or sys.gettrace() is not None,
    }


def _positive(value: str) -> int:
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("must be positive")
    return number


def _batch(operation: Callable[[], object], loops: int) -> tuple[float, object]:
    started = time.perf_counter_ns()
    result = None
    for _ in range(loops):
        result = operation()
    return (time.perf_counter_ns() - started) / 1e9, result


def measure(fixture: Workload, repeats: int, target_s: float) -> dict[str, Any]:
    """Measure warmed batch averages; percentiles describe batch-average samples."""
    fixture.validate(fixture.operation())
    fixture.validate(fixture.operation())
    loops = 1
    while True:
        elapsed, result = _batch(fixture.operation, loops)
        fixture.validate(result)
        if elapsed >= target_s or loops >= 1_000_000:
            break
        loops = min(1_000_000, max(loops + 1, loops * 5))
    samples: list[float] = []
    for _ in range(repeats):
        elapsed, result = _batch(fixture.operation, loops)
        fixture.validate(result)
        samples.append(elapsed / loops)
    return {
        "workload": fixture.name,
        "size": fixture.size,
        "dimension": fixture.dimension,
        "expected_work": fixture.expected_work,
        "iterations_per_sample": loops,
        "samples_s": samples,
        "median_s": statistics.median(samples),
        "min_s": min(samples),
        "max_s": max(samples),
        "correctness": "passed",
        "scope": "operation only; fixture setup and validation excluded; GC left enabled",
    }


def _chart(output: Path, rows: list[dict[str, Any]], *, memory: bool = False) -> None:
    os.environ.setdefault("MPLCONFIGDIR", str(output / ".matplotlib"))
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    plt.style.use("dark_background")
    raw_figure, raw_axes = plt.subplots(figsize=(9, 5), layout="constrained")
    figure, axes = cast(Any, raw_figure), cast(Any, raw_axes)
    figure.set_facecolor("#131c26")
    axes.set_facecolor("#131c26")
    if memory:
        for key, label in (("rss", "RSS"), ("uss", "USS")):
            points = [
                (int(row["iterations"]), float(row[key]))
                for row in rows
                if row.get(key) is not None
            ]
            if points:
                axes.plot([p[0] for p in points], [p[1] / 1048576 for p in points], label=label)
        axes.set(xlabel="Completed lifecycle/operation iterations", ylabel="Process memory (MiB)")
        axes.set_ylim(bottom=0)
    else:
        for name in sorted({row["workload"] for row in rows}):
            selected = sorted(
                (row for row in rows if row["workload"] == name), key=lambda r: r["size"]
            )
            axes.loglog(
                [r["size"] for r in selected],
                [r["median_s"] * 1000 for r in selected],
                marker="o",
                label=name,
            )
        axes.set(
            xlabel="Workload size (see report dimensions)", ylabel="Median time per operation (ms)"
        )
    axes.grid(True, alpha=0.25)
    axes.legend()
    stem = "memory" if memory else "scaling"
    figure.savefig(output / f"{stem}.svg")
    figure.savefig(output / f"{stem}.png", dpi=150)
    plt.close(figure)


def _index(output: Path, title: str, report: dict[str, Any]) -> None:
    links = "".join(
        f'<li><a href="{html.escape(path.name)}">{html.escape(path.name)}</a></li>'
        for path in sorted(output.iterdir())
        if path.is_file() and path.name != "index.html"
    )
    document = (
        '<!doctype html><meta charset="utf-8"><title>' + html.escape(title) + "</title>"
        "<style>body{font:16px system-ui;max-width:1100px;margin:3rem auto;padding:0 1rem;"
        "background:#131c26;color:#e5edf4}a{color:#6dd4c2}pre{white-space:pre-wrap;"
        "overflow-wrap:anywhere;background:#1d2b38;padding:1rem}</style><h1>"
        + html.escape(title)
        + "</h1><ul>"
        + links
        + "</ul><pre>"
        + html.escape(json.dumps(report, indent=2))
        + "</pre>"
    )
    (output / "index.html").write_text(document, encoding="utf-8")


def bench(arguments: argparse.Namespace) -> None:
    info = metadata()
    if info["timing_instrumented"] or os.environ.get("COVERAGE_PROCESS_START"):
        raise RuntimeError("Run timing benchmarks without coverage, tracing or profiling")
    rows: list[dict[str, Any]] = []
    for name in arguments.workloads:
        for size in arguments.sizes:
            fixture = make_workload(name, size)
            try:
                rows.append(measure(fixture, arguments.repeats, arguments.target_ms / 1000))
                print(f"{name} size={size}: {rows[-1]['median_s'] * 1000:.6g} ms", flush=True)
            finally:
                fixture.close()
    report = {
        "schema_version": 1,
        "kind": "benchmark",
        "metadata": info,
        "results": rows,
        "interpretation": "Observed size scaling is evidence, not proof of worst-case Big-O.",
    }
    write_json(arguments.output_dir / "benchmark.json", report)
    _chart(arguments.output_dir, rows)
    _index(arguments.output_dir, "ModSim performance benchmarks", report)


def exercise(arguments: argparse.Namespace) -> None:
    fixture = make_workload(arguments.workload, arguments.size)
    try:
        for _ in range(arguments.iterations):
            fixture.operation()
        fixture.validate(fixture.operation())
    finally:
        fixture.close()
    write_json(
        arguments.output_dir / "exercise.json",
        {
            "workload": arguments.workload,
            "size": arguments.size,
            "completed_iterations": arguments.iterations,
            "correctness": "passed",
        },
    )


def profile(arguments: argparse.Namespace) -> None:
    output = arguments.output_dir
    fixture = make_workload(arguments.workload, arguments.size)
    fixture.validate(fixture.operation())
    try:
        if arguments.profiler == "cprofile":
            profiler = cProfile.Profile()
            profiler.runcall(_batch, fixture.operation, arguments.iterations)
            profiler.dump_stats(str(output / "cpu.pstats"))
            with (output / "cpu.txt").open("w", encoding="utf-8") as stream:
                pstats.Stats(profiler, stream=stream).sort_stats("cumulative").print_stats(60)
        elif arguments.profiler == "memray":
            import memray

            capture = output / "allocations.bin"
            if capture.exists():
                raise FileExistsError(f"Use a new output directory; {capture} already exists")
            with memray.Tracker(str(capture), native_traces=True):
                _batch(fixture.operation, arguments.iterations)
            subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "memray",
                    "flamegraph",
                    "--temporal",
                    "-o",
                    str(output / "allocations.html"),
                    str(capture),
                ],
                check=True,
            )
        else:
            command = [
                str(Path(sys.executable).with_name("py-spy")),
                "record",
                "--subprocesses",
                "--format",
                "speedscope",
                "-o",
                str(output / "cpu.speedscope.json"),
                "--",
                sys.executable,
                str(Path(__file__).resolve()),
                "exercise",
                "--workload",
                arguments.workload,
                "--size",
                str(arguments.size),
                "--iterations",
                str(arguments.iterations),
                "--output-dir",
                str(output),
            ]
            subprocess.run(command, check=True)
            # A sampling wrapper can exit successfully after its target failed.
            # Require durable evidence from the actual benchmark child as well.
            evidence = output / "exercise.json"
            if not evidence.is_file():
                raise RuntimeError("Sampler target did not record successful workload completion")
            completed = json.loads(evidence.read_text())
            expected = {
                "workload": arguments.workload,
                "size": arguments.size,
                "completed_iterations": arguments.iterations,
                "correctness": "passed",
            }
            if completed != expected:
                raise RuntimeError("Sampler target reported inconsistent workload completion")
        fixture.validate(fixture.operation())
    finally:
        fixture.close()
    report = {
        "schema_version": 1,
        "kind": "profile",
        "metadata": metadata(),
        "profiler": arguments.profiler,
        "workload": arguments.workload,
        "size": arguments.size,
        "iterations": arguments.iterations,
        "correctness": "passed",
        "timing_comparable_to_uninstrumented": False,
    }
    write_json(output / "profile.json", report)
    _index(output, "ModSim diagnostic profile", report)


def _memory(iterations: int) -> dict[str, Any]:
    import psutil

    process = psutil.Process()
    basic = process.memory_info()
    try:
        full = process.memory_full_info()
    except (psutil.AccessDenied, psutil.Error):
        full = basic
    return {
        "iterations": iterations,
        "elapsed_s": time.monotonic(),
        "rss": basic.rss,
        "uss": getattr(full, "uss", None),
        "pss": getattr(full, "pss", None),
        "threads": process.num_threads(),
    }


def soak(arguments: argparse.Namespace) -> None:
    output = arguments.output_dir
    fixture = make_workload(arguments.workload, arguments.size)
    for _ in range(10):
        fixture.validate(fixture.operation())
    gc.collect()
    spec = importlib.util.find_spec("modsim_robotics")
    if spec is None or spec.origin is None:
        raise RuntimeError("Cannot locate the imported ModSim package")
    source = Path(spec.origin).resolve().parent.parent
    filters = [tracemalloc.Filter(True, str(source / "modsim*" / "*"), all_frames=True)]
    observations = output / "memory.jsonl"
    tracemalloc.start(10)
    before = tracemalloc.take_snapshot().filter_traces(filters)
    started = time.monotonic()
    try:
        with observations.open("w", encoding="utf-8", buffering=1) as stream:
            stream.write(json.dumps(_memory(0)) + "\n")
            for iteration in range(1, arguments.iterations + 1):
                fixture.validate(fixture.operation())
                if iteration % arguments.batch_size == 0 or iteration == arguments.iterations:
                    gc.collect()
                    stream.write(json.dumps(_memory(iteration)) + "\n")
        gc.collect()
        after = tracemalloc.take_snapshot().filter_traces(filters)
        differences = after.compare_to(before, "lineno")
        retained = sum(item.size_diff for item in differences)
        top = [
            {
                "source": str(item.traceback),
                "size_diff": item.size_diff,
                "count_diff": item.count_diff,
            }
            for item in differences[:20]
        ]
    finally:
        tracemalloc.stop()
        fixture.close()
    rows = [json.loads(line) for line in observations.read_text().splitlines()]
    origin = rows[0]["elapsed_s"]
    for row in rows:
        row["elapsed_s"] -= origin
    report = {
        "schema_version": 1,
        "kind": "retention",
        "metadata": metadata(),
        "workload": arguments.workload,
        "size": arguments.size,
        "completed_iterations": arguments.iterations,
        "duration_s": time.monotonic() - started,
        "modsim_traced_retained_bytes": retained,
        "top_allocation_differences": top,
        "samples": rows,
        "correctness": "passed",
        "interpretation": (
            "Bounded observation after warm-up; RSS includes allocator caches. "
            "Python snapshots exclude untracked native/GPU allocations. "
            "This is not a proof of no leaks."
        ),
    }
    write_json(output / "retention.json", report)
    _chart(output, rows, memory=True)
    _index(output, "ModSim memory retention investigation", report)


def compare(arguments: argparse.Namespace) -> None:
    before = json.loads(arguments.before.read_text())
    after = json.loads(arguments.after.read_text())
    old = {(row["workload"], row["size"]): row for row in before["results"]}
    rows: list[dict[str, Any]] = []
    for row in after["results"]:
        key = (row["workload"], row["size"])
        if key in old:
            if row["dimension"] != old[key]["dimension"] or row["scope"] != old[key]["scope"]:
                raise ValueError(f"Incompatible benchmark definitions for {key}")
            previous = old[key]["median_s"]
            rows.append(
                {
                    "workload": key[0],
                    "size": key[1],
                    "before_s": previous,
                    "after_s": row["median_s"],
                    "speedup": previous / row["median_s"],
                }
            )
    if not rows:
        raise ValueError("Benchmark files have no matching workloads and sizes")
    report = {
        "schema_version": 1,
        "kind": "comparison",
        "results": rows,
        "before_metadata": before["metadata"],
        "after_metadata": after["metadata"],
        "interpretation": (
            "Compare matching environments and workloads; speedup is observed, "
            "not an asymptotic guarantee."
        ),
    }
    write_json(arguments.output_dir / "comparison.json", report)
    _index(arguments.output_dir, "ModSim before/after comparison", report)


def parser() -> argparse.ArgumentParser:
    command = argparse.ArgumentParser(description=__doc__)
    actions = command.add_subparsers(dest="action", required=True)
    common = argparse.ArgumentParser(add_help=False)
    default_output = ROOT / "artifacts/performance" / datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ")
    common.add_argument("--output-dir", type=Path, default=default_output)
    for name, handler in (
        ("bench", bench),
        ("profile", profile),
        ("exercise", exercise),
        ("soak", soak),
    ):
        sub = actions.add_parser(name, parents=[common])
        sub.set_defaults(handler=handler)
        if name == "bench":
            sub.add_argument(
                "--workloads",
                nargs="+",
                choices=WORKLOADS,
                default=["event-window", "metrics", "assemblies", "state", "protocol", "presenter"],
            )
            sub.add_argument("--sizes", nargs="+", type=_positive, default=[100, 1000, 10000])
            sub.add_argument("--repeats", type=_positive, default=7)
            sub.add_argument("--target-ms", type=float, default=10.0)
        else:
            sub.add_argument(
                "--workload",
                choices=WORKLOADS,
                default="session-cycle" if name == "soak" else "state",
            )
            sub.add_argument("--size", type=_positive, default=100)
            sub.add_argument(
                "--iterations", type=_positive, default=1000 if name == "profile" else 100
            )
        if name == "profile":
            sub.add_argument(
                "--profiler", choices=["cprofile", "memray", "py-spy"], default="cprofile"
            )
        if name == "soak":
            sub.add_argument("--batch-size", type=_positive, default=10)
    comparison = actions.add_parser("compare", parents=[common])
    comparison.add_argument("before", type=Path)
    comparison.add_argument("after", type=Path)
    comparison.set_defaults(handler=compare)
    return command


def main() -> None:
    arguments = parser().parse_args()
    arguments.output_dir = arguments.output_dir.resolve()
    if getattr(arguments, "target_ms", 1) <= 0 or not math.isfinite(
        getattr(arguments, "target_ms", 1)
    ):
        raise ValueError("target-ms must be positive and finite")
    arguments.output_dir.mkdir(parents=True, exist_ok=True)
    for name in (
        "benchmark.json",
        "profile.json",
        "retention.json",
        "comparison.json",
        "exercise.json",
    ):
        if (arguments.output_dir / name).exists() and arguments.action != "exercise":
            raise FileExistsError("Use a fresh output directory to preserve previous evidence")
    status_file = arguments.output_dir / "run-status.json"
    if arguments.action == "exercise":
        arguments.handler(arguments)
        return
    write_json(status_file, {"status": "running", "action": arguments.action})
    try:
        arguments.handler(arguments)
    except BaseException as error:
        write_json(
            status_file,
            {"status": "failed", "error": str(error), "exception": type(error).__name__},
        )
        raise
    write_json(status_file, {"status": "completed", "action": arguments.action})


if __name__ == "__main__":
    main()
