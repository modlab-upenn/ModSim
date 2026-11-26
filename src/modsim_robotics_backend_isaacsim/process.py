"""Launch the Isaac host with an explicit, isolated Python interpreter.

The parent uses only the standard library; NVIDIA modules stay in the child.
The lifecycle check exchanges a work/shutdown report through a temporary file,
since native Kit logs can write to stdout. The live Runtime Inspector launcher
stages the same isolated sources for a separate protocol-controlled host.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import tempfile
from collections.abc import Generator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import cast

from modsim_robotics_backend_isaacsim.application import ISAAC_SIM_VERSION

ISAAC_SIM_PYTHON_ENV = "MODSIM_ISAACSIM_PYTHON"


class IsaacSimProcessError(RuntimeError):
    """Isaac interpreter selection, host execution, or completion failed."""


def resolve_isaacsim_python(python_executable: str | Path | None = None) -> Path:
    """Resolve an explicitly configured Isaac interpreter without importing it.

    Args:
        python_executable: Executable path, or None to read
            ``MODSIM_ISAACSIM_PYTHON``. Virtual-environment symlinks are preserved.

    Returns:
        Absolute executable path. This filesystem check does not establish
        NVIDIA package, GPU, driver, or license readiness; the child checks startup.

    Raises:
        IsaacSimProcessError: No interpreter is configured or it is not executable.
    """
    selected = (
        python_executable
        if python_executable is not None
        else os.environ.get(ISAAC_SIM_PYTHON_ENV, "")
    )
    if not str(selected).strip():
        raise IsaacSimProcessError(
            f"Supply the dedicated Isaac Python executable or set {ISAAC_SIM_PYTHON_ENV}."
        )
    python = Path(selected).expanduser().absolute()
    if not python.is_file() or not os.access(python, os.X_OK):
        raise IsaacSimProcessError(f"Isaac interpreter is not an executable file: {python}")
    return python


def _stage_sources(imports_path: Path, *, include_core: bool) -> None:
    package_path = Path(__file__).absolute().parent
    names = [package_path.name, "modsim_robotics"] if include_core else [package_path.name]
    try:
        for name in names:
            shutil.copytree(
                package_path.parent / name,
                imports_path / name,
                ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
            )
    except OSError as error:
        raise IsaacSimProcessError(f"Could not stage the Isaac host package: {error}") from error


@contextmanager
def isaacsim_runtime_launch(
    python_executable: str | Path | None = None,
) -> Generator[tuple[tuple[str, ...], dict[str, str], Path], None, None]:
    """Prepare isolated sources for a live Inspector child without starting it.

    Keep this context open until the child has exited. Only ModSim's core and
    Isaac backend namespaces enter its import path; Studio and the parent's
    site-packages are not exposed to NVIDIA's environment. No dependencies or
    license choices are installed or changed.

    Args:
        python_executable: Dedicated Isaac Python, or None for the configured
            ``MODSIM_ISAACSIM_PYTHON`` environment variable.

    Yields:
        Shell-free command tuple, child environment, and working directory.
        The caller owns process startup, IPC, and termination. Temporary imports
        are removed when this context exits, after the caller reaps the child.

    Raises:
        IsaacSimProcessError: Interpreter selection or source staging fails.
    """
    python = resolve_isaacsim_python(python_executable)
    with tempfile.TemporaryDirectory(prefix="modsim-isaacsim-runtime-") as directory:
        working = Path(directory)
        imports = working / "imports"
        _stage_sources(imports, include_core=True)
        environment = os.environ.copy()
        environment.update(PYTHONPATH=str(imports), PYTHONNOUSERSITE="1", PYTHONUNBUFFERED="1")
        yield (
            (str(python), "-m", "modsim_robotics_backend_isaacsim.runtime_inspector_process"),
            environment,
            working,
        )


@dataclass(frozen=True, slots=True)
class IsaacSimProcessResult:
    """Evidence of completed application/physics work and normal host exit."""

    python_executable: str
    """Absolute child interpreter path, preserving virtual-environment links."""
    version: str
    """Installed Isaac Sim distribution version."""
    process_id: int
    """Child OS process identifier."""
    headless: bool
    """Whether the child ran without a native window."""
    update_count: int
    """Extra Kit updates after physics; excludes one render update per physics step."""
    output: str
    """Combined native/Python stdout and stderr for diagnosis."""
    pack_id: str | None = None
    """Loaded Robot Pack ID, or None for an application-only check."""
    module_count: int = 0
    """Number of module instances loaded through RuntimeSession."""
    physics_step_count: int = 0
    """Completed RuntimeSession steps; zero for loading/application-only checks."""
    simulation_time_s: float = 0.0
    """Measured final simulation time in seconds, before scene cleanup."""
    demo: str | None = None
    """Completed demonstration name, or None for an ordinary physics check."""
    demo_completed: bool = False
    """Whether the requested docking cycle and physical separation completed."""
    dock_count: int = 0
    """Number of docking commits in the bounded demonstration."""
    undock_count: int = 0
    """Number of undocking commits in the bounded demonstration."""


def _read_native_log(path: Path) -> str:
    """Read diagnostics even if native code wrote invalid UTF-8 bytes."""
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError as error:
        return f"Could not read Isaac native log: {error}"


def check_isaacsim_process(
    python_executable: str | Path | None = None,
    *,
    headless: bool = True,
    update_count: int = 3,
    timeout_s: float = 180.0,
    pack_path: str | Path | None = None,
    module_count: int = 1,
    physics_steps: int = 0,
    timestep_s: float = 1.0 / 240.0,
    ground: bool = False,
    height_m: float = 1.0,
    demo: str | None = None,
) -> IsaacSimProcessResult:
    """Start, update, and close one Isaac application in a fresh child process.

    The current checkout/package is made importable in the child without
    installing Studio's dependencies into NVIDIA's environment. When a pack is
    supplied, its single module type is loaded through RuntimeSession; ModSim's
    core dependencies must already be available there. Optional physics steps
    run through RuntimeSession with passive connector processing disabled.
    The optional docking demonstration explicitly requests one measured-contact
    dock and release, then separates the pair using an external force. It uses
    zero gravity without ground; it is neither magnetic nor wheel-driven motion.
    Each step is followed by one Kit/render update, in addition to
    ``update_count`` extra application updates.
    The call blocks
    until the child exits; the child is killed and reaped on timeout. NVIDIA's
    fast shutdown can terminate the child inside ``close()``. A report of work
    completed before closing plus zero exit confirms the lifecycle; it does not
    claim that every native extension performed full teardown.

    Args:
        python_executable: Isaac environment's Python executable. When omitted,
            read ``MODSIM_ISAACSIM_PYTHON``. Never guess a home-directory path
            or fall back to Studio's interpreter. Venv symlinks are preserved.
        headless: Disable the child's native window when true. Defaults to true.
        update_count: Positive number of extra Kit updates before shutdown.
            Defaults to three. Excludes one render update per physics step.
        timeout_s: Positive finite wall-clock timeout in seconds, including
            startup and cleanup. Defaults to 180 seconds for initial warm-up.
        pack_path: Optional Robot Pack directory or manifest. None keeps the
            application-only check. Paths are made absolute before child launch.
        module_count: Positive number of instances of the pack's sole module
            type, spaced 0.2 metres along world X. Defaults to one. Requires a
            pack when different from one.
        physics_steps: Nonnegative number of fixed RuntimeSession steps.
            Defaults to zero, preserving the load-only check. Requires a pack.
        timestep_s: Positive finite solver interval in seconds, defaulting to
            1/240. Each requested physics step advances exactly this interval.
        ground: Add a static ground plane at world Z zero. Defaults to false.
            Requires a pack.
        height_m: Finite initial world Z of every module's root in metres.
            Defaults to one, including for load-only checks with a pack.
        demo: Optional ``"dock_undock"`` demonstration. Requires a pack, exactly
            two modules, positive physics_steps, and ground disabled. None keeps
            the ordinary application/loading/physics check.

    Returns:
        Immutable work/shutdown-request evidence and captured logs, only after
        a zero child exit status. A report alone never establishes success.

    Raises:
        ValueError: A count, timeout, timestep, height, or pack requirement is invalid.
        IsaacSimProcessError: Interpreter selection fails, startup/update/cleanup
            fails, the report is invalid, or the child exceeds its timeout.
    """
    if type(update_count) is not int or update_count < 1:
        raise ValueError("update_count must be a positive integer")
    if isinstance(timeout_s, bool) or not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError("timeout_s must be finite and positive")
    if type(module_count) is not int or module_count < 1:
        raise ValueError("module_count must be a positive integer")
    if pack_path is None and module_count != 1:
        raise ValueError("module_count requires a Robot Pack")
    if type(physics_steps) is not int or physics_steps < 0:
        raise ValueError("physics_steps must be a nonnegative integer")
    if isinstance(timestep_s, bool) or not math.isfinite(timestep_s) or timestep_s <= 0:
        raise ValueError("timestep_s must be finite and positive")
    if isinstance(height_m, bool) or not math.isfinite(height_m):
        raise ValueError("height_m must be finite")
    if type(ground) is not bool:
        raise ValueError("ground must be a boolean")
    if pack_path is None and (physics_steps or ground):
        raise ValueError("physics_steps and ground require a Robot Pack")
    if demo is not None:
        if demo != "dock_undock":
            raise ValueError("demo must be 'dock_undock' or None")
        if pack_path is None or module_count != 2 or physics_steps < 1 or ground:
            raise ValueError(
                "dock_undock requires a Robot Pack, two modules, positive physics_steps, "
                "and ground disabled"
            )
    try:
        expected_time_s = physics_steps * timestep_s
    except OverflowError as error:
        raise ValueError("requested simulation time must be finite") from error
    if not math.isfinite(expected_time_s):
        raise ValueError("requested simulation time must be finite")
    pack = Path(pack_path).expanduser().absolute() if pack_path is not None else None
    if pack is not None and not pack.exists():
        raise IsaacSimProcessError(f"Robot Pack path does not exist: {pack}")
    python = resolve_isaacsim_python(python_executable)
    environment = os.environ.copy()
    environment["PYTHONNOUSERSITE"] = "1"
    environment["PYTHONUNBUFFERED"] = "1"
    with tempfile.TemporaryDirectory(prefix="modsim-isaacsim-") as directory:
        report_path = Path(directory) / "completed.json"
        log_path = Path(directory) / "native.log"
        imports_path = Path(directory) / "imports"
        _stage_sources(imports_path, include_core=pack is not None)
        # A wheel places this package beside Studio's dependencies. Exposing
        # that whole site-packages directory would shadow NVIDIA's pinned set.
        environment["PYTHONPATH"] = str(imports_path)
        command = [
            str(python),
            "-m",
            "modsim_robotics_backend_isaacsim._host",
            "--report",
            str(report_path),
            "--updates",
            str(update_count),
        ]
        if not headless:
            command.append("--gui")
        if pack is not None:
            command.extend(
                [
                    "--pack",
                    str(pack),
                    "--count",
                    str(module_count),
                    "--steps",
                    str(physics_steps),
                    "--dt",
                    str(timestep_s),
                    "--height",
                    str(height_m),
                ]
            )
            if ground:
                command.append("--ground")
            if demo is not None:
                command.extend(["--demo", demo])
        try:
            # A descendant can inherit stdout beyond the Kit host's lifetime.
            # A regular file avoids waiting for that descendant to close a pipe.
            with log_path.open("w", encoding="utf-8") as native_log:
                child = subprocess.run(
                    command,
                    cwd=directory,
                    env=environment,
                    stdin=subprocess.DEVNULL,
                    stdout=native_log,
                    stderr=subprocess.STDOUT,
                    encoding="utf-8",
                    errors="replace",
                    timeout=timeout_s,
                    check=False,
                )
        except subprocess.TimeoutExpired as error:
            output = _read_native_log(log_path)
            raise IsaacSimProcessError(
                f"Isaac host timed out after {timeout_s:g} s and was killed/reaped.\n"
                f"{output[-4000:]}"
            ) from error
        except OSError as error:
            output = _read_native_log(log_path)
            raise IsaacSimProcessError(
                f"Could not launch Isaac interpreter: {error}.\n{output[-4000:]}"
            ) from error
        output = _read_native_log(log_path)
        if child.returncode:
            raise IsaacSimProcessError(
                f"Isaac host exited with status {child.returncode}.\n{output[-4000:]}"
            )
        try:
            value: object = json.loads(report_path.read_text(encoding="utf-8"))
            report = cast("dict[str, object]", value) if isinstance(value, dict) else {}
            if (
                report.get("version") != ISAAC_SIM_VERSION
                or report.get("shutdown_requested") is not True
                or report.get("headless") is not headless
                or type(report.get("updates")) is not int
                or report.get("updates") != update_count
                or type(report.get("pid")) is not int
                or cast("int", report["pid"]) <= 0
            ):
                raise ValueError("invalid host completion fields")
            loaded_pack = report.get("pack_id")
            loaded_count = report.get("module_count", 0)
            if pack is None:
                if loaded_pack is not None or type(loaded_count) is not int or loaded_count != 0:
                    raise ValueError("application-only host unexpectedly reported a loaded pack")
            elif (
                not isinstance(loaded_pack, str)
                or not loaded_pack.strip()
                or type(loaded_count) is not int
                or loaded_count != module_count
            ):
                raise ValueError("host did not confirm the requested Robot Pack module count")
            completed_steps = report.get("physics_step_count")
            simulation_time = report.get("simulation_time_s")
            if (
                type(completed_steps) is not int
                or completed_steps != physics_steps
                or type(simulation_time) not in (int, float)
                or not math.isfinite(cast("float", simulation_time))
                or not math.isclose(
                    cast("float", simulation_time), expected_time_s, rel_tol=1e-9, abs_tol=0.0
                )
            ):
                raise ValueError(
                    "host did not confirm the requested physics steps and simulation time"
                )
            if (
                "demo" not in report
                or report["demo"] != demo
                or type(report.get("demo_completed")) is not bool
                or report["demo_completed"] is not (demo is not None)
                or type(report.get("dock_count")) is not int
                or report["dock_count"] != (1 if demo is not None else 0)
                or type(report.get("undock_count")) is not int
                or report["undock_count"] != (1 if demo is not None else 0)
            ):
                raise ValueError("host did not confirm the requested docking demonstration")
        except (OSError, ValueError, OverflowError) as error:
            raise IsaacSimProcessError(
                f"Isaac host did not confirm completed work and shutdown request: {error}.\n"
                f"{output[-4000:]}"
            ) from error
        return IsaacSimProcessResult(
            python_executable=str(python),
            version=ISAAC_SIM_VERSION,
            process_id=cast("int", report["pid"]),
            headless=headless,
            update_count=update_count,
            output=output,
            pack_id=loaded_pack,
            module_count=loaded_count,
            physics_step_count=completed_steps,
            simulation_time_s=float(cast("float", simulation_time)),
            demo=demo,
            demo_completed=cast("bool", report["demo_completed"]),
            dock_count=cast("int", report["dock_count"]),
            undock_count=cast("int", report["undock_count"]),
        )
