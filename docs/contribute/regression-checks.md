---
title: Regression checks
sidebar_label: Regression checks
---

Checks that a change to ModSim's library code leaves behaviour **bit-for-bit
identical**. Use it for refactors under `src/` that should preserve the selected scenarios
and numerical results. Run the commands from the repository root.

```bash
scripts/regression/check_refactor.sh self-test    # 1. prove the suite catches a 1e-15 change (~10 s)
scripts/regression/check_refactor.sh quick        # 2. lint, types, pytest + 33 A/B cases (~10 min)
scripts/regression/check_refactor.sh full         # 3. + long physics demos and scaling run (~1 h)
```

Each command takes an optional `BASE_REF`, the pre-change code. It defaults to
the merge base with local `main` on a branch, or `HEAD` on main itself. Pass an
explicit ref when comparing a different point:

```bash
scripts/regression/check_refactor.sh quick main     # change committed on a branch off main
scripts/regression/check_refactor.sh quick HEAD~1   # change is the latest commit
```

Useful environment variables:

- `PYTHON=.venv/bin/python` selects the interpreter.
- `ONLY='^demo_smores'` runs a subset of cases.
- `SKIP_STATIC=1` skips lint, type checks and pytest.
- `OUT=dir` keeps the results somewhere specific.
- `ADDED_DEFAULTS=0` compares the fields continuous docking added as well
  (below). They are allowed at their defaults unless this is set.

## How each case runs

- **Two runs per case.** Each case runs once with the baseline's `src/` and
  `examples/` (extracted with `git archive` into the results folder) and once
  with your working tree. Both runs use the same interpreter and arguments;
  example scripts and Robot Packs come from each side's tree. Your checkout and
  `.git` are never modified.
- **Import check.** Each run records the package it actually imported, and the
  case is marked `ERROR` if that is not the expected tree. The orchestrator
  explicitly selects `modsim_robotics` or the historical `modsim` namespace
  from that tree, so baselines from before the rename remain usable. Direct
  helper invocations use `modsim_robotics`; set
  `MODSIM_REGRESSION_NAMESPACE=modsim` only for a historical source tree on
  `PYTHONPATH`.
- **What a case can drive:**
  - `modsim-robotics runtime …` / `modsim-robotics run --gui …` demos go through the real CLI,
    including every per-demo default. Only the Qt launch is intercepted, and the
    same Qt-free `RuntimeInspectorRunner` the GUI worker uses drives the demo.
    Inspector frames are published on a fixed simulated-time cadence.
  - Other CLI commands: `pack`, `views`, `dock`, headless `run`.
  - Example scripts. Each side runs its own copy of the script, from its own
    `examples/`, because a script may call APIs that changed between the two
    (the scaling benchmark calls a private session method whose signature
    continuous docking changed).

## What is compared

| File | Contents |
|---|---|
| `trace.txt` | Every 250 steps and at shutdown: every module pose, velocity, link pose and joint state; every connector's lifecycle, frame, axes, point velocity and `resolved` flag; connections, assemblies and the full event log. Floats are written as `float.hex`. |
| `frames.jsonl` | Every Runtime Inspector frame the GUI would have displayed. |
| `summary.json` | Final scenario phase and detail, step count, metrics and connections. |
| `stdout.txt`, `exit_code.txt` | CLI and script output. JSON output is compared structurally. |
| `snapshot.json`, `result.json` | Planner snapshots and scaling-benchmark results. |

Wall-clock fields (`planning_ms` and the scaling script's timing columns) are
the only things ignored, apart from the fields continuous docking added.

**Fields continuous docking added.** A baseline from before continuous docking
(for example `654b35c`) does not record `DockCommitted`'s `alignment`,
`attachment`, `nominal_alignment_withheld` and `realization`, nor the
`surface_slots_occupied` metric. `added_fields.py` lists them with their
defaults. With `compare_runs.py --allow-added-defaults`, which
`check_refactor.sh` passes unless `ADDED_DEFAULTS=0`, each one is first checked
to hold its default and only then dropped, on both sides. A non-default value
is reported as a difference (`added field not at its default`), so the filter
hides a field's presence, never a change in behaviour. On a difference, the report names the first differing
line of the trace, or the JSON path, for example
`$.view.nodes[1].world_orientation_wxyz[1]`.

The [manual checks below](#manual-gui-regression-checks) cover windows, rendering,
pause/resume and Studio.

## Files

| Script | Purpose |
|---|---|
| `check_refactor.sh` | Orchestrator and case table. Add a case by adding one line. |
| `run_demo.py` | Runs one Runtime Inspector demo headlessly, with tracing. |
| `run_traced.py` | Runs a CLI command or script, with tracing. |
| `state_trace.py` | The exact world-state dump. |
| `compare_runs.py` | The A/B comparator: `compare_runs.py BASE_DIR NEW_DIR [CASE…]`. |

## Manual GUI regression checks

`check_refactor.sh` proves that simulation results are bit-identical: world
state, Runtime Inspector frames, CLI output and planner snapshots. These manual
checks cover what it cannot see: windows, rendering, live panels and
interactive controls.

### Running one demo side by side with the baseline

Every command below can be run against the pre-change code by putting the
extracted baseline first on `PYTHONPATH`. `check_refactor.sh` prints where it
put it; any run leaves it under `$OUT/baseline-src/src`.

```bash
# candidate (your working tree)
modsim-robotics runtime examples/robot_packs/mblocks_3d --demo mblocks_online_lattice

# baseline (same command, old library code)
cd "$OUT/baseline-src"
namespace=modsim_robotics
[[ -d src/modsim_robotics ]] || namespace=modsim
PYTHONPATH="$PWD/src" \
  python -m "$namespace" runtime ./examples/robot_packs/mblocks_3d --demo mblocks_online_lattice
```

Set `OUT` to the results directory printed by the suite. To confirm which code
a window is running, start Python the same way and inspect the selected
package's `__file__` (`modsim_robotics` for current source, `modsim` before the
namespace rename).

### 1. Runtime Inspector with the MuJoCo companion viewer

Run each of these and tick the boxes. The final status text and event counts
should match what `check_refactor.sh` recorded in
`$OUT/new/<case>/summary.json`.

| Demo | Command |
|---|---|
| Four-cube online lattice | `modsim-robotics runtime examples/robot_packs/mblocks_3d --demo mblocks_online_lattice` |
| Six-cube online lattice | `modsim-robotics runtime examples/robot_packs/mblocks_3d --demo mblocks_online_lattice_large --speed 0.5` |
| Momentum pivot | `modsim-robotics runtime examples/robot_packs/mblocks_3d --demo mblocks_momentum_pivot` |
| Physical twelve-module line | `modsim-robotics runtime examples/robot_packs/mblocks_3d --demo mblocks_physical_twelve_module_line --speed 4` |
| SMORES differential-drive dock/undock | `modsim-robotics runtime examples/robot_packs/smores_ep --backend mujoco --demo smores_diff_drive_dock_undock --model-view smores_topology` |
| SMORES dock/undock (`run --gui`) | `modsim-robotics run --gui examples/robot_packs/smores_ep --backend mujoco --demo dock_undock --fixed-connector pan --moving-connector pan --model-view smores_topology --connector-gap 0.02 --approach 0.03 --retract 0.03 --duration 6.0 --dt 0.002 --no-gravity` |

For each one:

- [ ] Both windows open: the Qt Runtime Inspector and the MuJoCo viewer.
- [ ] Cubes and wheels move smoothly in the viewer. No module jumps, jitters at rest, or freezes while time advances.
- [ ] **Connector markers / frames** (where the view draws them) sit on the module faces and follow them through each pivot or approach. A stale-frame bug would show up as markers left behind for a frame or more.
- [ ] The topology/lattice graph adds and removes edges at the same moments the viewer shows faces latching and releasing.
- [ ] The Event log lists `DockCommitted` / `UndockCommitted` / `AssemblyMerged` / `AssemblySplit` events in a sensible order. After completion, the count matches `events` in `summary.json`.
- [ ] Telemetry panels (flywheel RPM, pivot angle, landing effort, settled error; wheel speeds for SMORES) update continuously and are non-zero during motion.
- [ ] The final status reads the same as in `summary.json` (for example *Target reached: 6 blocks, 21 verified pivots* for the six-cube lattice).
- [ ] **Pause / Resume** (the button and the Space key in the MuJoCo window): everything freezes. The view can still be rotated while paused. Resume continues without a jump.
- [ ] Stop and closing either window shut both down cleanly, with no traceback in the terminal.

### 2. Inspector without the native viewer

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d --backend mock --demo mblocks_twelve_module_staircase --no-viewer
modsim-robotics runtime examples/robot_packs/mblocks_3d --demo mblocks_online_lattice --no-viewer
```

- [ ] The semantic view and panels update without a MuJoCo window (worker-thread path).
- [ ] The mock-backend staircase completes; the lattice view shows each module's cell change.

### 3. Headless MuJoCo passive viewer (`run --view`)

```bash
modsim-robotics run examples/robot_packs/generic_cube --backend mujoco --count 2 --duration 8 --view
modsim-robotics run examples/robot_packs/smores_ep --backend mujoco --fixed-connector pan --moving-connector pan --undock-at 4 --view
```

- [ ] The modules approach, latch (they then move as one) and, in the second command, separate after about 4 s.
- [ ] The terminal summary after the window closes matches the `cli_run_*` case output in `$OUT/new/.../stdout.txt`.

This path uses passive docking, which reads every connector frame on every
step. It is the most demanding consumer of the lazily resolved frames.

### 4. Studio (pack authoring; no runtime state involved)

```bash
modsim-robotics studio
```

Create or open a project and import the M-Blocks or SMORES example pack through
the Project page. Repeat for each pack in an isolated test library.

- [ ] The project retains its pack association, the 3D viewport renders modules
  and connector frames, and validation shows no new issues.

### 5. Scaling benchmark sanity

```bash
python examples/scenarios/mblocks_parallel_scaling.py --sweep 1,4,16 --duration 2 --csv /tmp/scaling.csv
```

- [ ] Compare `sync_wall_s`, physics and controller timing columns with the baseline,
  alongside completion and failure counts. Report measured changes and their environment.
- [ ] `completed` / `failed` per X match a baseline run of the same command (run it with the baseline `PYTHONPATH` shown above).

### If something looks different

1. Re-run that case on its own:
   `ONLY='^demo_mb_online_lattice$' scripts/regression/check_refactor.sh quick`
2. Open `$OUT/base/<case>/trace.txt` and `$OUT/new/<case>/trace.txt`. Each
   `=== session N step K` header marks one recorded sample, and
   `compare_runs.py` names the first line that differs.
3. Compare `$OUT/{base,new}/<case>/frames.jsonl` to see what the Inspector would
   have displayed at each publish.
