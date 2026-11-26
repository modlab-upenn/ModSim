"""Dedicated main-thread host for startup, Robot Pack loading, and physics checks."""

from __future__ import annotations

import argparse
import importlib
import json
import math
import os
import sys
import traceback
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from modsim_robotics.runtime.session import RuntimeSession
    from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

from modsim_robotics_backend_isaacsim.application import ISAAC_SIM_VERSION, IsaacSimApplication


def _main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--updates", type=int, default=3)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--pack", type=Path)
    parser.add_argument("--count", type=int, default=1)
    parser.add_argument("--steps", type=int, default=0)
    parser.add_argument("--dt", type=float, default=1.0 / 240.0)
    parser.add_argument("--ground", action="store_true")
    parser.add_argument("--height", type=float, default=1.0)
    parser.add_argument("--demo", choices=("dock_undock",))
    args = parser.parse_args()
    if args.updates < 1:
        parser.error("--updates must be positive")
    if args.count < 1 or (args.pack is None and args.count != 1):
        parser.error("--count must be positive and requires --pack")
    if args.steps < 0:
        parser.error("--steps must be nonnegative")
    if not math.isfinite(args.dt) or args.dt <= 0:
        parser.error("--dt must be finite and positive")
    if not math.isfinite(args.height):
        parser.error("--height must be finite")
    if args.pack is None and (args.steps or args.ground):
        parser.error("--steps and --ground require --pack")
    if args.demo is not None and (
        args.pack is None or args.count != 2 or args.steps < 1 or args.ground
    ):
        parser.error(
            "--demo dock_undock requires --pack, --count 2, positive --steps, and no ground"
        )
    try:
        expected_time_s = args.steps * args.dt
    except OverflowError:
        parser.error("requested simulation time must be finite")
    if not math.isfinite(expected_time_s):
        parser.error("requested simulation time must be finite")
    # SimulationApp parses argv too; our host arguments are not Kit settings.
    sys.argv = [sys.argv[0]]
    application = IsaacSimApplication(headless=not args.gui)
    session: RuntimeSession | None = None
    adapter: IsaacSimBackendAdapter | None = None
    pack_id: str | None = None
    loaded_count = 0
    completed_steps = 0
    simulation_time_s = 0.0
    demo_result: dict[str, object] = {
        "demo": None,
        "demo_completed": False,
        "dock_count": 0,
        "undock_count": 0,
    }
    try:
        try:
            print("ModSim Isaac host: starting application", flush=True)
            application.start()
            print("ModSim Isaac host: application started", flush=True)
            if args.pack is not None:
                # Core stays optional for the application-only check. This is
                # the real ModSim loader/session path, not direct cube creation.
                from modsim_robotics import RobotPackLoader, RuntimeSession, SceneSpec
                from modsim_robotics_backend_isaacsim.adapter import IsaacSimBackendAdapter

                loaded = RobotPackLoader().load(args.pack)
                module_types = tuple(loaded.pack.hardware_catalog.module_types)
                if len(module_types) != 1:
                    raise ValueError("This loading command requires a pack with one module type.")
                scene = SceneSpec.grid(
                    module_types[0], args.count, spacing_m=0.2, origin=(0.0, 0.0, args.height)
                )
                adapter = IsaacSimBackendAdapter(
                    application,
                    timestep_s=args.dt,
                    ground=args.ground,
                    gravity=(0.0, 0.0, 0.0) if args.demo is not None else (0.0, 0.0, -9.81),
                )
                session = RuntimeSession.create(loaded, scene, adapter)
                pack_id = loaded.pack.id
                loaded_count = len(session.world.modules)
                print(
                    f"ModSim Isaac host: loaded {pack_id} through RuntimeSession: "
                    f"{[(str(key), value.pose) for key, value in session.world.modules.items()]}",
                    flush=True,
                )
                if args.gui:
                    _frame_loaded_scene(args.count, args.height, args.ground)
                if args.demo is not None:
                    from modsim_robotics_backend_isaacsim._docking_demo import run_docking_demo

                    demo_result = run_docking_demo(session, application, args.steps, args.dt)
                    completed_steps = args.steps
                else:
                    for _ in range(args.steps):
                        session.step(args.dt, process_connectors=False)
                        completed_steps += 1
                        application.update()
                simulation_time_s = session.world.time_s
                print(
                    f"ModSim Isaac host: completed {completed_steps} physics steps; "
                    f"simulation_time_s={simulation_time_s:g}; final poses: "
                    f"{[(str(key), value.pose) for key, value in session.world.modules.items()]}",
                    flush=True,
                )
            for _ in range(args.updates):
                application.update()
            if session is not None:
                session.shutdown()
                session = None
                adapter = None
            # close() may exit natively. Record successful work first; parent
            # still requires normal child exit and rejects errors/timeouts.
            args.report.write_text(
                json.dumps(
                    {
                        "version": ISAAC_SIM_VERSION,
                        "pid": os.getpid(),
                        "headless": not args.gui,
                        "updates": args.updates,
                        "shutdown_requested": True,
                        "pack_id": pack_id,
                        "module_count": loaded_count,
                        "physics_step_count": completed_steps,
                        "simulation_time_s": simulation_time_s,
                        **demo_result,
                    }
                ),
                encoding="utf-8",
            )
        finally:
            try:
                if session is not None:
                    session.shutdown()
                elif adapter is not None:
                    adapter.shutdown()
            finally:
                print("ModSim Isaac host: requesting application shutdown", flush=True)
                application.close()
    except Exception:
        args.report.unlink(missing_ok=True)
        traceback.print_exc(file=sys.stderr)
        return 1
    return 0


def _frame_loaded_scene(count: int, height_m: float, ground: bool) -> None:
    """Make small loaded modules visible; this creates no physics or ground."""
    viewport_utils = importlib.import_module("omni.kit.viewport.utility")
    omni_usd = importlib.import_module("omni.usd")
    Gf = importlib.import_module("pxr.Gf")
    UsdGeom = importlib.import_module("pxr.UsdGeom")
    UsdLux = importlib.import_module("pxr.UsdLux")
    stage = omni_usd.get_context().get_stage()
    light = UsdLux.DomeLight.Define(stage, "/World/ModSim/ReviewLight")
    light.CreateIntensityAttr(1000.0)
    viewport = viewport_utils.get_active_viewport()
    if viewport is not None:
        target = Gf.Vec3d(0.1 * (count - 1), 0.0, height_m / 2.0 if ground else height_m)
        distance = max(float(count), abs(height_m) * 2.0 if ground else 0.0)
        eye = target + Gf.Vec3d(0.35 * distance, -0.45 * distance, 0.3 * distance)
        camera = UsdGeom.Xformable(stage.GetPrimAtPath(viewport.camera_path))
        camera.ClearXformOpOrder()
        camera.AddTransformOp().Set(
            Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse()
        )


if __name__ == "__main__":
    raise SystemExit(_main())
