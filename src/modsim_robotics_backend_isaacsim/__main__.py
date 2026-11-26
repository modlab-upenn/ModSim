"""Developer command for isolated Isaac application and Robot Pack physics checks."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from modsim_robotics_backend_isaacsim.process import IsaacSimProcessError, check_isaacsim_process


def _main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--python", type=Path, help="Dedicated Isaac Python; otherwise use env var")
    parser.add_argument("--gui", action="store_true", help="Briefly show the native application")
    parser.add_argument(
        "--updates", type=int, default=3, help="Extra Kit updates, excluding per-step rendering"
    )
    parser.add_argument(
        "--timeout", type=float, default=180.0, help="Wall-clock timeout in seconds"
    )
    parser.add_argument("--log", type=Path, help="Save successful child diagnostics")
    parser.add_argument("--pack", type=Path, help="Load a single-module-type Robot Pack")
    parser.add_argument("--count", type=int, default=1, help="Number of module instances to load")
    parser.add_argument("--steps", type=int, default=0, help="Physics steps; requires --pack")
    parser.add_argument(
        "--demo", choices=("dock_undock",), help="Two-module zero-gravity dock/release check"
    )
    parser.add_argument(
        "--dt", type=float, default=1.0 / 240.0, help="Fixed physics timestep in seconds"
    )
    parser.add_argument("--ground", action="store_true", help="Add ground at Z=0; requires --pack")
    parser.add_argument(
        "--height", type=float, default=1.0, help="Initial module root height in metres"
    )
    args = parser.parse_args()
    try:
        result = check_isaacsim_process(
            args.python,
            headless=not args.gui,
            update_count=args.updates,
            timeout_s=args.timeout,
            pack_path=args.pack,
            module_count=args.count,
            physics_steps=args.steps,
            timestep_s=args.dt,
            ground=args.ground,
            height_m=args.height,
            demo=args.demo,
        )
        if args.log is not None:
            args.log.write_text(result.output, encoding="utf-8")
    except (IsaacSimProcessError, ValueError, OSError) as error:
        print(str(error), file=sys.stderr)
        return 1
    print(
        f"Isaac Sim {result.version}: child PID {result.process_id}; "
        f"{result.update_count} extra application updates; shutdown requested; exited normally."
    )
    if result.pack_id is not None:
        print(
            f"Loaded Robot Pack {result.pack_id}: {result.module_count} module(s); "
            f"{result.physics_step_count} physics steps; "
            f"{result.simulation_time_s:g} simulated seconds."
        )
    if result.demo is not None:
        print(
            f"Completed {result.demo}: {result.dock_count} dock(s), "
            f"{result.undock_count} release(s), and physical separation."
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
