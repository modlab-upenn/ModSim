"""Build a local HTML/Markdown index from recorded quality/performance evidence."""

from __future__ import annotations

import argparse
import html
import json
import os
import xml.etree.ElementTree as ET
from collections import Counter
from dataclasses import dataclass, field
from datetime import UTC, datetime
from pathlib import Path
from typing import Any, cast
from urllib.parse import quote

QUALITY_SCOPES = (
    ("quality", "Comprehensive test run"),
    ("quality-final-static", "Final static checks"),
    ("quality-final-focused", "Final focused regression tests"),
)
SCOPE = (
    "Recorded static checks, fixture measurements, bounded lifecycle observations, and native "
    "backend samples. Separate runs and source snapshots remain separate. Bounded observations "
    "do not prove universal leak freedom, worst-case complexity, or completion of a longer goal."
)


@dataclass(frozen=True)
class Cell:
    """Represent escaped display text and an optional local artifact link."""

    text: str
    href: str | None = None


@dataclass
class Section:
    """Hold one readable table shared by the HTML and Markdown renderers."""

    title: str
    description: str
    headers: tuple[str, ...]
    rows: list[list[Cell]] = field(default_factory=list[list[Cell]])


@dataclass
class Context:
    """Resolve local evidence while retaining collection errors in the report."""

    artifacts: Path
    output: Path
    errors: list[str] = field(default_factory=list[str])

    def relative(self, path: Path) -> str:
        """Return a portable path relative to the artifact root."""
        return path.relative_to(self.artifacts).as_posix()

    def link(self, path: Path, label: str | None = None) -> Cell:
        """Create a URL-escaped link relative to the generated index."""
        target = quote(Path(os.path.relpath(path, self.output)).as_posix(), safe="/:")
        return Cell(label or self.relative(path), target)

    def read(self, path: Path) -> dict[str, Any] | None:
        """Read an optional JSON object and retain failures without inventing data."""
        if not path.exists():
            return None
        try:
            value = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(value, dict):
                raise ValueError("expected a JSON report object")
            return cast(dict[str, Any], value)
        except (OSError, ValueError) as exc:
            self.errors.append(f"{self.relative(path)}: {exc}")
            return None


def _cell(value: object) -> Cell:
    return Cell("not recorded" if value is None else str(value))


def _number(value: Any, *, multiplier: float = 1, suffix: str = "") -> Cell:
    return Cell("not recorded" if value is None else f"{float(value) * multiplier:.6g}{suffix}")


def _junit(context: Context, path: Path) -> dict[str, Any] | None:
    if not path.exists():
        return None
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError) as exc:
        context.errors.append(f"{context.relative(path)}: {exc}")
        return None
    cases: list[dict[str, Any]] = []
    for case in root.iter("testcase"):
        outcome = next(
            (name for name in ("failure", "error", "skipped") if case.find(name) is not None),
            "passed",
        )
        detail = case.find(outcome)
        message = (detail.get("message") or detail.text or "") if detail is not None else ""
        cases.append(
            {
                "classname": case.get("classname", ""),
                "name": case.get("name", ""),
                "outcome": outcome,
                "message": message,
            }
        )
    return {
        "report": context.relative(path),
        "counts": dict(Counter(case["outcome"] for case in cases)),
        "tests": len(cases),
        "cases": cases,
    }


def _rerun_outcome(original: dict[str, Any], focused: dict[str, Any] | None) -> str:
    if focused is None:
        return "focused evidence not recorded"
    matches = [
        case
        for case in focused["cases"]
        if (case["classname"], case["name"]) == (original["classname"], original["name"])
    ]
    if not matches:
        return "not rerun in focused scope"
    outcomes = {case["outcome"] for case in matches}
    if outcomes & {"failure", "error"}:
        return "failed in focused rerun"
    if "skipped" in outcomes:
        return "skipped in focused rerun; no passing result"
    return "passed in focused rerun"


def _quality(context: Context) -> list[dict[str, Any]]:
    entries: list[dict[str, Any]] = []
    for directory, label in QUALITY_SCOPES:
        path = context.artifacts / directory / "report.json"
        data = context.read(path)
        entries.append(
            {
                "scope": directory,
                "label": label,
                "report": context.relative(path) if data is not None else None,
                "data": data,
                "junit": _junit(context, path.with_name("junit.xml")),
            }
        )
    return entries


def _validation_sections(context: Context, report: dict[str, Any]) -> list[Section]:
    validation = Section(
        "Validation scopes",
        "Comprehensive, static, and focused runs are separate evidence. Missing focused cases "
        "are not inferred to pass. Isaac Sim package coverage describes unit tests/mocks.",
        ("Scope", "Recorded checks", "Result", "JUnit outcomes", "Source changed"),
    )
    commands = Section(
        "Check commands",
        "Original return codes remain visible.",
        ("Scope", "Command", "Exit", "Result", "Output"),
    )
    for entry in report["quality"]:
        data, junit = entry["data"], entry["junit"]
        if data is None:
            validation.rows.append([_cell(entry["label"]), *[_cell(None)] * 4])
            continue
        junit_data: dict[str, Any] = junit or {}
        counts: dict[str, int] = junit_data.get("counts", {})
        outcomes = ", ".join(f"{count} {name}" for name, count in counts.items())
        selected = data.get("selected_checks", [row["name"] for row in data["commands"]])
        validation.rows.append(
            [
                context.link(context.artifacts / entry["report"], entry["label"]),
                _cell(", ".join(selected)),
                _cell("passed" if data["success"] else "failed"),
                _cell(outcomes or "not applicable / not recorded"),
                _cell(data.get("source_changed_during_run")),
            ]
        )
        _command_rows(context, entry, commands)
    return [validation, commands, _failure_section(context, report)]


def _command_rows(context: Context, entry: dict[str, Any], section: Section) -> None:
    for command in entry["data"]["commands"]:
        code = command["returncode"]
        status = "passed" if code == 0 else "failed"
        if command.get("advisory") and code == 1:
            status = "advisory findings"
        path = context.artifacts / entry["scope"] / command["stdout_log"]
        section.rows.append(
            [
                _cell(entry["label"]),
                _cell(command["name"]),
                _cell(code),
                _cell(status),
                context.link(path, "stdout"),
            ]
        )


def _failure_section(context: Context, report: dict[str, Any]) -> Section:
    section = Section(
        "Comprehensive failures and focused reruns",
        "Each row derives from an original JUnit failure/error and an exact classname/name "
        "match in focused JUnit. A missing or skipped rerun does not establish a resolution.",
        ("Original case", "Original message", "Focused outcome", "Evidence"),
    )
    original: dict[str, Any] = report["quality"][0]["junit"] or {}
    focused: dict[str, Any] | None = report["quality"][2]["junit"]
    failures: list[dict[str, Any]] = []
    cases: list[dict[str, Any]] = original.get("cases", [])
    for case in cases:
        if case["outcome"] not in {"failure", "error"}:
            continue
        entry = {**case, "focused_outcome": _rerun_outcome(case, focused)}
        failures.append(entry)
        section.rows.append(
            [
                _cell(f"{case['classname']}::{case['name']}"),
                _cell(case["message"][:400]),
                _cell(entry["focused_outcome"]),
                context.link(context.artifacts / original["report"], "original JUnit"),
            ]
        )
    report["first_pass_failures"] = failures
    return section


def _benchmark_section(context: Context, report: dict[str, Any]) -> Section:
    data = context.read(context.artifacts / "performance/comparison/comparison.json")
    report["comparison"] = data
    section = Section(
        "Measured before/after",
        "Observed fixture timings are not an asymptotic guarantee or an end-to-end runtime "
        "speedup. Consult raw captures for warmup, fixture setup, validation, and GC scope.",
        ("Workload", "Size", "Before (ms)", "After (ms)", "Observed speedup"),
    )
    if data is not None:
        for row in data["results"]:
            section.rows.append(
                [
                    _cell(row["workload"]),
                    _cell(row["size"]),
                    _number(row["before_s"], multiplier=1000),
                    _number(row["after_s"], multiplier=1000),
                    _number(row["speedup"], suffix="x"),
                ]
            )
    return section


def _memory_section(context: Context, report: dict[str, Any]) -> Section:
    section = Section(
        "Bounded memory observations",
        "Retained bytes are traced ModSim allocations; RSS includes allocator/native caches. "
        "Repeated bounded observations do not prove leak freedom or justify extrapolation.",
        (
            "Capture",
            "Workload",
            "Iterations",
            "Seconds",
            "Traced retained bytes",
            "RSS delta bytes",
        ),
    )
    for path in sorted((context.artifacts / "performance").glob("*/retention.json")):
        data = context.read(path)
        if data is None:
            continue
        samples = data.get("samples", [])
        delta = samples[-1]["rss"] - samples[0]["rss"] if samples else None
        report["memory"].append(
            {
                "report": context.relative(path),
                "capture": path.parent.name,
                "rss_change_bytes": delta,
                "data": data,
            }
        )
        section.rows.append(
            [
                context.link(path, path.parent.name),
                _cell(data["workload"]),
                _cell(data["completed_iterations"]),
                _number(data.get("duration_s")),
                _cell(data.get("modsim_traced_retained_bytes")),
                _cell(delta),
            ]
        )
    return section


def _peak_worker_rss(data: dict[str, Any]) -> int | None:
    values = [
        process["rss_bytes"]
        for sample in data.get("samples", [])
        for process in sample.get("processes", [])
        if process.get("role") == "worker" and process.get("rss_bytes") is not None
    ]
    return max(values) if values else None


def _native_section(context: Context, report: dict[str, Any]) -> Section:
    section = Section(
        "Native samples and unsuccessful attempts",
        "Runtime status describes the requested bounded sample. Scenario phase is separate "
        "from sample success; an approaching prefix does not establish goal completion. "
        "Profiler completeness is separate from runtime success. Peak RSS is the sampled worker "
        "only; shared pages and system-wide GPU totals are not ModSim allocation attribution.",
        (
            "Capture",
            "Backend / demo",
            "Runtime / exit",
            "Steps done/requested",
            "Simulation s",
            "Scenario phase",
            "Worker cProfile status",
            "Peak worker RSS MiB",
            "Error / profiler warning",
        ),
    )
    for path in sorted((context.artifacts / "performance").glob("*/native.json")):
        data = context.read(path)
        if data is None:
            continue
        worker: dict[str, Any] = data.get("worker") or {}
        configuration = data.get("configuration", {})
        peak = _peak_worker_rss(data)
        report["native"].append(
            {
                "report": context.relative(path),
                "capture": path.parent.name,
                "peak_worker_rss_bytes": peak,
                "data": {
                    key: value
                    for key, value in data.items()
                    if key not in {"samples", "gpu_samples"}
                },
            }
        )
        steps = worker.get("requested_steps", configuration.get("steps", "not recorded"))
        demo = worker.get("demo", configuration.get("demo", "not recorded"))
        section.rows.append(
            [
                context.link(path, path.parent.name),
                _cell(f"{data['backend']} / {demo}"),
                _cell(f"{data['status']} / {data.get('child_exit_status', 'not recorded')}"),
                _cell(f"{worker.get('completed_steps', 'not recorded')}/{steps}"),
                _number(worker.get("simulation_time_s")),
                _cell(worker.get("scenario_phase")),
                _cell(worker.get("profile_status")),
                _number(peak, multiplier=1 / 1048576),
                _cell(data.get("error") or worker.get("profile_warning") or "none recorded"),
            ]
        )
    return section


def _profile_section(context: Context, report: dict[str, Any]) -> Section:
    section = Section(
        "Operation profiler captures",
        "Instrumented profiles identify attribution within their recorded workload. They are "
        "not interchangeable with unprofiled benchmark timings; native scopes are listed above.",
        ("Capture", "Profiler", "Workload", "Size", "Iterations", "Comparable to uninstrumented"),
    )
    for path in sorted((context.artifacts / "performance").glob("*/profile.json")):
        data = context.read(path)
        if data is None:
            continue
        report["profiles"].append({"report": context.relative(path), "data": data})
        section.rows.append(
            [
                context.link(path, path.parent.name),
                _cell(data.get("profiler")),
                _cell(data.get("workload")),
                _cell(data.get("size")),
                _cell(data.get("iterations")),
                _cell(data.get("timing_comparable_to_uninstrumented")),
            ]
        )
    return section


def _sampler_section(context: Context, report: dict[str, Any]) -> Section:
    section = Section(
        "External sampler verification",
        "Sampler success and captured frames are separate from the bounded runtime outcome. "
        "Startup samples, blocked attempts, and capture limits remain visible in raw evidence.",
        (
            "Capture",
            "Native outcome",
            "Sampler exit",
            "Captured Runner.step",
            "Samples total/in step",
            "Scope",
        ),
    )
    for path in sorted((context.artifacts / "performance").glob("*/sampler-verification.json")):
        data = context.read(path)
        if data is None:
            continue
        report["samplers"].append({"report": context.relative(path), "data": data})
        section.rows.append(
            [
                context.link(path, path.parent.name),
                _cell(data.get("native_status")),
                _cell(data.get("sampler_exit")),
                _cell(data.get("captured_runner_step")),
                _cell(
                    f"{data.get('sample_count', 'not recorded')}/"
                    f"{data.get('samples_inside_runner_step', 'not recorded')}"
                ),
                _cell(data.get("sampling", data.get("capture_scope"))),
            ]
        )
    return section


def _coverage_section(context: Context, report: dict[str, Any]) -> Section:
    section = Section(
        "Coverage by original run and package",
        "Runs are never combined here. Isaac Sim numbers describe unit tests/mocks. "
        "Percentages are withheld if source changed during the run: line mappings may be stale. "
        "Original coverage remains in the linked report; missing provenance stays unverified.",
        ("Scope", "Package", "Measured files", "Line %", "Branch %", "Evidence"),
    )
    for entry in report["quality"]:
        data: dict[str, Any] = entry["data"] or {}
        packages: dict[str, dict[str, Any]] = data.get("coverage", {})
        for package, coverage in packages.items():
            source_changed = data.get("source_changed_during_run") is True
            section.rows.append(
                [
                    _cell(entry["label"]),
                    _cell(package),
                    _cell(coverage.get("measured_files")),
                    _cell("source changed")
                    if source_changed
                    else _number(coverage.get("line_percent")),
                    _cell("source changed")
                    if source_changed
                    else _number(coverage.get("branch_percent")),
                    context.link(context.artifacts / entry["report"], "run report"),
                ]
            )
    return section


def _provenance_rows(report: dict[str, Any]) -> list[tuple[str, dict[str, Any]]]:
    rows: list[tuple[str, dict[str, Any]]] = []
    for entry in report["quality"]:
        data: dict[str, Any] = entry["data"] or {}
        for moment in ("source_start", "source_end"):
            snapshot = data.get(moment)
            if snapshot:
                rows.append((f"{entry['label']}: {moment}", snapshot))
    comparison: dict[str, Any] = report["comparison"] or {}
    for label in ("before", "after"):
        rows.append((f"Benchmark {label}", comparison.get(f"{label}_metadata", {})))
    for category in ("memory", "profiles"):
        for entry in report[category]:
            rows.append((entry["report"], entry["data"].get("metadata", {})))
    for entry in report["native"]:
        worker: dict[str, Any] = entry["data"].get("worker") or {}
        rows.append((f"{entry['capture']}: worker", worker.get("metadata", {})))
        rows.append((f"{entry['capture']}: parent", entry["data"].get("parent_metadata", {})))
    return rows


def _provenance_section(report: dict[str, Any]) -> Section:
    section = Section(
        "Source and measurement provenance",
        "Source hashes are meaningful within their recorded source root/scope. Native worker "
        "and parent interpreters/scopes differ. Missing first-pass fingerprints remain unrecorded.",
        ("Capture / scope", "Source SHA256", "Source root / hashed scope", "Interpreter / version"),
    )
    for label, data in _provenance_rows(report):
        section.rows.append(
            [
                _cell(label),
                _cell(data.get("source_sha256", data.get("sha256"))),
                _cell(data.get("source_root", ", ".join(data.get("scope", [])))),
                _cell(data.get("executable", data.get("python"))),
            ]
        )
    return section


def _documents(context: Context) -> list[Path]:
    suffixes = {
        ".md",
        ".html",
        ".svg",
        ".json",
        ".csv",
        ".xml",
        ".txt",
        ".log",
        ".nsys-rep",
        ".jsonl",
        ".pstats",
        ".bin",
        ".sqlite",
    }
    excluded = {"pytest-tmp", ".matplotlib", "env", "__pycache__"}
    return sorted(
        path
        for path in context.artifacts.rglob("*")
        if path.is_file()
        and context.output not in path.parents
        and path.suffix in suffixes
        and not excluded.intersection(path.relative_to(context.artifacts).parts)
        and ("htmlcov" not in path.parts or path.name == "index.html")
    )


def _markdown_cell(cell: Cell) -> str:
    text = cell.text.replace("|", "\\|").replace("\n", " ")
    return f"[{text}]({cell.href})" if cell.href else text


def _markdown(sections: list[Section], links: list[Cell], errors: list[str]) -> str:
    lines = ["# ModSim quality and performance review", "", SCOPE, ""]
    for section in sections:
        lines.extend([f"## {section.title}", "", section.description, ""])
        if not section.rows:
            lines.extend(["No matching evidence recorded.", ""])
            continue
        lines.extend(
            [
                "| " + " | ".join(section.headers) + " |",
                "| " + " | ".join("---" for _ in section.headers) + " |",
            ]
        )
        lines.extend("| " + " | ".join(map(_markdown_cell, row)) + " |" for row in section.rows)
        lines.append("")
    if errors:
        lines.extend(["## Evidence collection errors", "", *(f"- {error}" for error in errors), ""])
    lines.extend(["## Detailed reports", "", *(f"- {_markdown_cell(link)}" for link in links), ""])
    return "\n".join(lines)


def _html_cell(cell: Cell) -> str:
    text = html.escape(cell.text)
    return f'<a href="{html.escape(cell.href, quote=True)}">{text}</a>' if cell.href else text


def _html_section(section: Section) -> str:
    heading = f"<h2>{html.escape(section.title)}</h2><p>{html.escape(section.description)}</p>"
    if not section.rows:
        return heading + "<p>No matching evidence recorded.</p>"
    headers = "".join(f'<th scope="col">{html.escape(value)}</th>' for value in section.headers)
    rows = "".join(
        "<tr>" + "".join(f"<td>{_html_cell(cell)}</td>" for cell in row) + "</tr>"
        for row in section.rows
    )
    return (
        heading + f'<div class="table-wrap"><table><thead><tr>{headers}</tr></thead>'
        f"<tbody>{rows}</tbody></table></div>"
    )


def _html(sections: list[Section], links: list[Cell], errors: list[str]) -> str:
    error_html = "".join(f"<li>{html.escape(error)}</li>" for error in errors)
    return (
        '<!doctype html><html lang="en"><head><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width,initial-scale=1">'
        "<title>ModSim quality and performance</title><style>"
        "body{font:15px/1.55 system-ui;margin:2rem auto;padding:0 1rem;max-width:1400px;"
        "background:#111b25;color:#e7eef5}a{color:#73e2d0}h1,h2{line-height:1.2}"
        "h2{margin-top:2.5rem}p{max-width:1050px;color:#c5d4e0}.table-wrap{overflow-x:auto;"
        "border:1px solid #385166;border-radius:8px}table{border-collapse:collapse;width:100%;"
        "font-size:13px}th,td{text-align:left;vertical-align:top;padding:.7rem;"
        "border-bottom:1px solid #2c4051;overflow-wrap:anywhere}th{background:#203343;"
        "white-space:nowrap}tbody tr:nth-child(even){background:#162633}li{overflow-wrap:anywhere}"
        "</style></head><body><h1>ModSim quality and performance review</h1>"
        f"<p>{html.escape(SCOPE)}</p>"
        + "".join(map(_html_section, sections))
        + (f"<h2>Evidence collection errors</h2><ul>{error_html}</ul>" if errors else "")
        + "<h2>Detailed reports</h2><ul>"
        + "".join(f"<li>{_html_cell(link)}</li>" for link in links)
        + "</ul></body></html>"
    )


def build(artifacts: Path, output: Path) -> dict[str, Any]:
    """Build a factual index without combining coverage or inferring passing reruns.

    Args:
        artifacts: Directory containing separate recorded quality/performance runs.
        output: Destination for index.html and report.md/report.json.

    Returns:
        Collected evidence and collection errors; original artifacts remain unchanged.
    """
    context = Context(artifacts.resolve(), output.resolve())
    context.output.mkdir(parents=True, exist_ok=True)
    report: dict[str, Any] = {
        "schema_version": 1,
        "generated_utc": datetime.now(UTC).isoformat(),
        "scope": SCOPE,
        "artifacts_root": str(context.artifacts),
        "output_dir": str(context.output),
        "quality": _quality(context),
        "memory": [],
        "native": [],
        "profiles": [],
        "samplers": [],
        "collection_errors": context.errors,
    }
    sections = [
        *_validation_sections(context, report),
        _coverage_section(context, report),
        _benchmark_section(context, report),
        _memory_section(context, report),
        _native_section(context, report),
        _profile_section(context, report),
        _sampler_section(context, report),
    ]
    sections.append(_provenance_section(report))
    links = [context.link(path) for path in _documents(context)]
    report["documents"] = [{"label": link.text, "href": link.href} for link in links]
    (context.output / "report.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8"
    )
    (context.output / "report.md").write_text(
        _markdown(sections, links, context.errors), encoding="utf-8"
    )
    (context.output / "index.html").write_text(
        _html(sections, links, context.errors), encoding="utf-8"
    )
    print(context.output / "index.html")
    return report


def main() -> int:
    """Build the index and fail if existing evidence could not be collected."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--artifacts", type=Path, default=Path("artifacts"))
    parser.add_argument("--output-dir", type=Path, default=Path("artifacts/review"))
    arguments = parser.parse_args()
    report = build(arguments.artifacts, arguments.output_dir)
    return 1 if report["collection_errors"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
