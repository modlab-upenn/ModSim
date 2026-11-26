"""Run repository checks and retain honest, machine-readable quality evidence.

Install with ``uv sync --extra dev --extra mujoco --group quality --group perf``. This
developer tool does not import simulation packages or invoke native Isaac Sim.
Complexity findings are advisory; failed check commands still fail the run.
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import json
import os
import platform
import shlex
import subprocess
import sys
import time
from collections import Counter
from dataclasses import asdict, dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any, cast

ROOT = Path(__file__).resolve().parents[2]
PACKAGES = {
    "core": "modsim_robotics",
    "Studio": "modsim_robotics_studio",
    "MuJoCo": "modsim_robotics_backend_mujoco",
    "Isaac Sim (unit mocks only)": "modsim_robotics_backend_isaacsim",
}
CHECKS = ("lint", "types", "coverage", "complexity")


@dataclass(frozen=True)
class CommandResult:
    """Describe one completed check without discarding its original output."""

    name: str
    argv: list[str]
    returncode: int
    duration_s: float
    stdout_log: str
    stderr_log: str
    timed_out: bool = False
    advisory: bool = False


def _run(
    name: str,
    argv: list[str],
    output_dir: Path,
    *,
    timeout_s: float,
    env: dict[str, str],
    advisory: bool = False,
) -> CommandResult:
    """Execute a check and save both streams, including on process timeout."""
    print(f"[{name}] {shlex.join(argv)}", flush=True)
    started = time.perf_counter()
    timed_out = False
    stdout_log = output_dir / f"{name}.stdout.log"
    stderr_log = output_dir / f"{name}.stderr.log"
    # Write directly so long-running checks remain inspectable and cancellation
    # cannot discard all evidence buffered in the runner's memory.
    with (
        stdout_log.open("w", encoding="utf-8") as stdout,
        stderr_log.open("w", encoding="utf-8") as stderr,
    ):
        try:
            process = subprocess.run(
                argv, cwd=ROOT, env=env, stdout=stdout, stderr=stderr, timeout=timeout_s
            )
            returncode = process.returncode
        except subprocess.TimeoutExpired:
            timed_out = True
            returncode = 124
            stderr.write(f"\nCheck exceeded {timeout_s:g} seconds.\n")
        except OSError as exc:
            returncode = 127
            stderr.write(f"{type(exc).__name__}: {exc}\n")
    result = CommandResult(
        name=name,
        argv=argv,
        returncode=returncode,
        duration_s=round(time.perf_counter() - started, 3),
        stdout_log=stdout_log.name,
        stderr_log=stderr_log.name,
        timed_out=timed_out,
        advisory=advisory,
    )
    print(f"[{name}] exit {returncode} ({result.duration_s:.3f}s)", flush=True)
    return result


def _read_json(path: Path) -> dict[str, Any]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Expected an object in {path}")
    return cast(dict[str, Any], data)


def coverage_by_package(data: dict[str, Any]) -> dict[str, Any]:
    """Aggregate counts, including unexecuted files recorded by coverage.py.

    Args:
        data: Parsed coverage.py JSON containing per-file statement and branch counts.

    Returns:
        Per-package totals and percentages; absent measurements have null percentages.
    """
    result: dict[str, Any] = {}
    for label, package in PACKAGES.items():
        totals: Counter[str] = Counter()
        files = 0
        for filename, record in data["files"].items():
            parts = Path(filename.replace("\\", "/")).parts
            if package not in parts:
                continue
            files += 1
            summary = record["summary"]
            for key in ("num_statements", "covered_lines", "num_branches", "covered_branches"):
                totals[key] += summary.get(key, 0)
        statements, branches = totals["num_statements"], totals["num_branches"]
        result[label] = {
            "package": package,
            "measured_files": files,
            **dict(totals),
            "line_percent": round(100 * totals["covered_lines"] / statements, 2)
            if statements
            else None,
            "branch_percent": round(100 * totals["covered_branches"] / branches, 2)
            if branches
            else None,
        }
    return result


def summarize_complexity(
    cyclomatic: dict[str, Any], maintainability: dict[str, Any], raw: dict[str, Any]
) -> dict[str, Any]:
    """Rank advisory hotspots without imposing a new gate on existing debt.

    Args:
        cyclomatic: Parsed Radon cyclomatic-complexity JSON.
        maintainability: Parsed Radon maintainability-index JSON.
        raw: Parsed Radon raw line-count JSON.

    Returns:
        Original metrics, ranked advisory hotspots, and visible parser errors.
    """
    hotspots: list[dict[str, Any]] = []
    errors: list[dict[str, Any]] = []
    for filename, blocks in cyclomatic.items():
        if isinstance(blocks, dict) and "error" in blocks:
            errors.append({"file": filename, "error": blocks["error"]})
            continue
        for block in cast(list[dict[str, Any]], blocks):
            if block["complexity"] >= 11:
                hotspots.append({"file": filename, **block})
    hotspots.sort(key=lambda item: (-item["complexity"], item["file"], item["lineno"]))
    low_maintainability = [
        {"file": filename, **record}
        for filename, record in maintainability.items()
        if "mi" in record and record["mi"] < 20
    ]
    low_maintainability.sort(key=lambda item: (item["mi"], item["file"]))
    for records in (maintainability, raw):
        errors.extend(
            {"file": filename, "error": record["error"]}
            for filename, record in records.items()
            if "error" in record
        )
    return {
        "advisory": True,
        "scope": ["src", "tests", "tools"],
        "cyclomatic_hotspot_threshold": 11,
        "maintainability_hotspot_threshold": 20,
        "hotspots": hotspots,
        "low_maintainability": low_maintainability,
        "analysis_errors": errors,
        "cyclomatic": cyclomatic,
        "maintainability": maintainability,
        "raw": raw,
    }


def _percent(value: float | None) -> str:
    return "n/a" if value is None else f"{value:.2f}%"


def _tool_versions() -> dict[str, str]:
    versions: dict[str, str] = {}
    for name in (
        "ruff",
        "pyright",
        "pytest",
        "pytest-cov",
        "coverage",
        "radon",
        "mujoco",
        "psutil",
        "asv",
        "py-spy",
        "memray",
        "pytest-memray",
        "matplotlib",
    ):
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            versions[name] = "not installed"
    return versions


def source_snapshot() -> dict[str, Any]:
    """Fingerprint Python source and build/check configuration at one instant.

    Returns:
        A SHA256 digest, scope and file count, read errors, and Git provenance.
        Git failures are recorded without preventing source fingerprinting.
    """
    paths: set[Path] = set()
    directories = ("src", "tests", "tools", "benchmarks")
    for directory in directories:
        paths.update((ROOT / directory).rglob("*.py"))
    paths.update(ROOT.glob("pyright*.json"))
    paths.update(
        path
        for path in (ROOT / "pyproject.toml", ROOT / "uv.lock", ROOT / "asv.conf.json")
        if path.is_file()
    )
    digest = hashlib.sha256()
    read_errors: list[str] = []
    for path in sorted(paths):
        relative = path.relative_to(ROOT).as_posix()
        digest.update(relative.encode("utf-8") + b"\0")
        try:
            digest.update(hashlib.sha256(path.read_bytes()).digest())
        except OSError as exc:
            read_errors.append(f"{relative}: {exc}")
            digest.update(b"unreadable\0")
    git: dict[str, Any] = {}
    for key, arguments in (
        ("head", ["rev-parse", "HEAD"]),
        ("branch", ["branch", "--show-current"]),
        ("status", ["status", "--porcelain", "--untracked-files=normal"]),
    ):
        try:
            process = subprocess.run(
                ["git", *arguments], cwd=ROOT, capture_output=True, text=True, timeout=10
            )
            if process.returncode:
                git[key] = None
                git[f"{key}_error"] = process.stderr.strip()
            else:
                git[key] = process.stdout.strip()
        except (OSError, subprocess.TimeoutExpired) as exc:
            git[key] = None
            git[f"{key}_error"] = str(exc)
    status = git.pop("status")
    git["dirty"] = bool(status) if status is not None else None
    git["dirty_file_count"] = len(status.splitlines()) if status is not None else None
    return {
        "captured_at": datetime.now(UTC).isoformat(),
        "sha256": digest.hexdigest(),
        "file_count": len(paths),
        "scope": [
            *(f"{directory}/**/*.py" for directory in directories),
            "pyright*.json",
            "pyproject.toml",
            "uv.lock",
            "asv.conf.json",
        ],
        "read_errors": read_errors,
        "git": git,
    }


def _markdown(report: dict[str, Any]) -> str:
    status = "passed" if report["success"] else "failed"
    versions = ", ".join(f"{name} {version}" for name, version in report["tool_versions"].items())
    lines = [
        f"# Repository quality: {status}",
        "",
        f"Generated {report['generated_at']} with Python {report['python_version']}.",
        f"Platform: {report['platform']}; logical CPUs: {report['logical_cpu_count']}.",
        f"Tool versions: {versions}.",
        f"Git HEAD: `{report['source_start']['git']['head']}`; "
        f"branch: `{report['source_start']['git']['branch'] or 'detached HEAD'}`; "
        f"dirty: {report['source_start']['git']['dirty']}.",
        f"Source SHA256 at start: `{report['source_start']['sha256']}`.",
        f"Source SHA256 at end: `{report['source_end']['sha256']}`.",
        "Fingerprint scope: Python files under src/tests/tools/benchmarks "
        "and root build/type configs.",
        "",
        "| Check | Exit code | Seconds | Logs |",
        "| --- | ---: | ---: | --- |",
    ]
    for command in report["commands"]:
        logs = f"[stdout]({command['stdout_log']}), [stderr]({command['stderr_log']})"
        name = command["name"] + (" (advisory)" if command["advisory"] else "")
        lines.append(f"| {name} | {command['returncode']} | {command['duration_s']:.3f} | {logs} |")
    if report["errors"]:
        lines.extend(["", "Report errors:", ""])
        lines.extend(f"- {error}" for error in report["errors"])
    if report["warnings"]:
        lines.extend(["", "Evidence warnings:", ""])
        lines.extend(f"- {warning}" for warning in report["warnings"])
    if "coverage" in report:
        lines.extend(
            [
                "",
                "## Package coverage",
                "",
                "One combined pytest run measures all four source packages, including unexecuted",
                f"files. Test selection: `-m '{report['pytest_marker']}'`. Isaac Sim",
                "figures describe unit tests and mocks; they do not validate NVIDIA/GPU execution.",
                "",
                "| Package | Files | Covered/total lines | Line coverage | Branch coverage |",
                "| --- | ---: | ---: | ---: | ---: |",
            ]
        )
        for package, summary in report["coverage"].items():
            counts = f"{summary.get('covered_lines', 0)}/{summary.get('num_statements', 0)}"
            lines.append(
                f"| {package} | {summary['measured_files']} | {counts} | "
                f"{_percent(summary['line_percent'])} | {_percent(summary['branch_percent'])} |"
            )
        lines.extend(["", "Interactive file/line detail: [HTML coverage](htmlcov/index.html)."])
    if "complexity" in report:
        complexity = report["complexity"]
        lines.extend(
            [
                "",
                "## Advisory complexity",
                "",
                "Radon scans `src`, `tests`, and `tools`. Complexity is advisory: existing",
                "hotspots do not fail this check. Tool/parse failures still fail the run.",
                f"Found {complexity['hotspot_count']} blocks with cyclomatic complexity >= 11 "
                f"and {complexity['low_maintainability_count']} files with MI < 20.",
                "Full metrics are in [complexity.json](complexity.json).",
                "",
                "| File | Block | Line | Complexity |",
                "| --- | --- | ---: | ---: |",
            ]
        )
        for hotspot in complexity["top_hotspots"]:
            name = ".".join(filter(None, (hotspot.get("classname"), hotspot["name"])))
            lines.append(
                f"| `{hotspot['file']}` | `{name}` | {hotspot['lineno']} | "
                f"{hotspot['complexity']} |"
            )
    if "performance_hints" in report:
        hints = report["performance_hints"]
        counts = ", ".join(f"{rule}: {count}" for rule, count in hints["rules"].items()) or "none"
        lines.extend(
            [
                "",
                "## Advisory Ruff performance patterns",
                "",
                f"Found {hints['count']} hints ({counts}). "
                "Raw findings are in [performance-hints.json](performance-hints.json).",
                "These source-pattern hints do not prove runtime overhead. No fixes are applied.",
                "Review PERF203 against Python 3.11 behavior and the required error lifecycle",
                "before moving an exception handler across a loop or resource boundary.",
                "",
                "| Rule | File | Line | Hint |",
                "| --- | --- | ---: | --- |",
            ]
        )
        for finding in hints["top_findings"]:
            message = finding["message"].replace("|", "\\|").replace("\n", " ")
            lines.append(
                f"| {finding['code']} | `{finding['filename']}` | "
                f"{finding['location']['row']} | {message} |"
            )
    lines.extend(
        [
            "",
            "Check failures make the runner exit nonzero. Advisory PERF findings (Ruff exit 1)",
            "and complexity hotspots are retained without imposing new gates on existing debt.",
            "",
        ]
    )
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    """Run selected developer checks and write JSON, Markdown, and raw logs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "artifacts" / "quality")
    parser.add_argument(
        "--checks",
        nargs="+",
        choices=(*CHECKS, "tests"),
        default=list(CHECKS),
        help="Select checks; tests runs pytest without coverage unless coverage is also selected.",
    )
    parser.add_argument("--timeout-s", type=float, default=1800, help="Timeout per command.")
    parser.add_argument(
        "--tests", nargs="+", default=["tests"], help="Pytest paths/node IDs for the coverage run."
    )
    parser.add_argument(
        "--exclude-mujoco",
        action="store_true",
        help="Exclude tests marked mujoco as well as isaacsim.",
    )
    args = parser.parse_args(argv)
    if args.timeout_s <= 0:
        parser.error("--timeout-s must be positive")
    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.setdefault("QT_QPA_PLATFORM", "offscreen")
    env["COVERAGE_FILE"] = str(output_dir / ".coverage")
    commands: list[CommandResult] = []
    errors: list[str] = []
    warnings: list[str] = []
    marker = "not isaacsim and not mujoco" if args.exclude_mujoco else "not isaacsim"
    report: dict[str, Any] = {
        "schema_version": 1,
        "generated_at": datetime.now(UTC).isoformat(),
        "python_version": platform.python_version(),
        "platform": platform.platform(),
        "logical_cpu_count": os.cpu_count(),
        "tool_versions": _tool_versions(),
        "selected_checks": args.checks,
        "pytest_marker": marker,
        "pytest_paths": args.tests,
        "native_isaacsim_executed": False,
        "errors": errors,
        "warnings": warnings,
        "source_start": source_snapshot(),
    }

    def run(name: str, *command: str, advisory: bool = False) -> CommandResult:
        result = _run(
            name, list(command), output_dir, timeout_s=args.timeout_s, env=env, advisory=advisory
        )
        commands.append(result)
        return result

    if "lint" in args.checks:
        run("ruff-lint", sys.executable, "-m", "ruff", "check", ".")
        run("ruff-format", sys.executable, "-m", "ruff", "format", "--check", ".")
    if "types" in args.checks:
        run("pyright-core", sys.executable, "-m", "pyright")
        for scope in ("studio", "mujoco"):
            run(
                f"pyright-{scope}",
                sys.executable,
                "-m",
                "pyright",
                "--project",
                f"pyright-{scope}.json",
            )
        run("pyright-quality", sys.executable, "-m", "pyright", "tools/quality")
        run(
            "pyright-performance",
            sys.executable,
            "-m",
            "pyright",
            "tools/performance",
            "benchmarks",
        )
    if "coverage" in args.checks or "tests" in args.checks:
        coverage_enabled = "coverage" in args.checks
        report["coverage_enabled"] = coverage_enabled
        # Reusing an output directory must never report a previous run's coverage.
        for filename in ("coverage.json", "coverage.xml", "junit.xml"):
            (output_dir / filename).unlink(missing_ok=True)
        # Override default addopts so the selected instrumentation is explicit.
        # Keep strict configuration/marker behavior in either mode.
        instrumentation = (
            [
                "--cov-branch",
                *(f"--cov={package}" for package in PACKAGES.values()),
                "--cov-report=term-missing",
                f"--cov-report=xml:{output_dir / 'coverage.xml'}",
                f"--cov-report=json:{output_dir / 'coverage.json'}",
                f"--cov-report=html:{output_dir / 'htmlcov'}",
            ]
            if coverage_enabled
            else ["--no-cov"]
        )
        run(
            "pytest",
            sys.executable,
            "-m",
            "pytest",
            "-o",
            "addopts=-ra --strict-config --strict-markers",
            "-m",
            marker,
            f"--basetemp={output_dir / 'pytest-tmp'}",
            *instrumentation,
            f"--junitxml={output_dir / 'junit.xml'}",
            *args.tests,
        )
        if coverage_enabled:
            try:
                report["coverage"] = coverage_by_package(_read_json(output_dir / "coverage.json"))
            except (OSError, ValueError, KeyError, TypeError) as exc:
                errors.append(f"Unable to summarize coverage: {exc}")
    if "complexity" in args.checks:
        metrics: dict[str, dict[str, Any]] = {}
        for metric, command in (("cyclomatic", "cc"), ("maintainability", "mi"), ("raw", "raw")):
            result = run(
                f"radon-{metric}",
                sys.executable,
                "-m",
                "radon",
                command,
                "-j",
                "src",
                "tests",
                "tools",
            )
            try:
                metrics[metric] = _read_json(output_dir / result.stdout_log)
            except (OSError, ValueError) as exc:
                errors.append(f"Unable to summarize Radon {metric}: {exc}")
        if len(metrics) == 3:
            try:
                summary = summarize_complexity(**metrics)
                (output_dir / "complexity.json").write_text(
                    json.dumps(summary, indent=2) + "\n", encoding="utf-8"
                )
                errors.extend(
                    f"Radon could not parse {item['file']}: {item['error']}"
                    for item in summary["analysis_errors"]
                )
                report["complexity"] = {
                    "advisory": True,
                    "hotspot_count": len(summary["hotspots"]),
                    "low_maintainability_count": len(summary["low_maintainability"]),
                    "top_hotspots": summary["hotspots"][:30],
                }
            except (ValueError, KeyError, TypeError) as exc:
                errors.append(f"Unable to summarize complexity: {exc}")
        result = run(
            "ruff-performance",
            sys.executable,
            "-m",
            "ruff",
            "check",
            "--no-fix",
            "--select",
            "PERF",
            "--output-format=json",
            "src",
            "tests",
            "tools",
            advisory=True,
        )
        try:
            raw_hints = json.loads((output_dir / result.stdout_log).read_text(encoding="utf-8"))
            if not isinstance(raw_hints, list):
                raise ValueError("Expected a list of Ruff findings")
            findings = cast(list[dict[str, Any]], raw_hints)
            if result.returncode == 1 and not findings:
                raise ValueError("Ruff exited 1 without reporting any advisory findings")
            if any(not str(item.get("code", "")).startswith("PERF") for item in findings):
                raise ValueError("Ruff emitted non-PERF findings, possibly syntax errors")
            (output_dir / "performance-hints.json").write_text(
                json.dumps(findings, indent=2) + "\n", encoding="utf-8"
            )
            report["performance_hints"] = {
                "advisory": True,
                "count": len(findings),
                "rules": dict(sorted(Counter(item["code"] for item in findings).items())),
                "top_findings": findings[:20],
            }
        except (OSError, ValueError, KeyError, TypeError) as exc:
            errors.append(f"Unable to summarize Ruff performance hints: {exc}")
    report["source_end"] = source_snapshot()
    report["source_changed_during_run"] = (
        report["source_start"]["sha256"] != report["source_end"]["sha256"]
        or report["source_start"]["git"]["head"] != report["source_end"]["git"]["head"]
    )
    if report["source_changed_during_run"]:
        warnings.append(
            "Source changed during this run. Results span multiple source snapshots; "
            "repeat the selected checks after edits finish for a frozen-source assessment."
        )
    for snapshot in ("source_start", "source_end"):
        if report[snapshot]["read_errors"]:
            warnings.append(f"Some files could not be fingerprinted in {snapshot}.")
    report["commands"] = [asdict(command) for command in commands]
    report["success"] = not errors and all(
        command.returncode == 0 or (command.advisory and command.returncode == 1)
        for command in commands
    )
    (output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    (output_dir / "report.md").write_text(_markdown(report), encoding="utf-8")
    print(f"Quality report: {output_dir / 'report.md'}", flush=True)
    return 0 if report["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
