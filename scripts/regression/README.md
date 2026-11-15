# A/B regression suite

Checks that a change to ModSim's library code leaves behaviour **bit-for-bit
identical**. It was written for the lazy kinematic sampling change, but it works
for any refactor under `src/` that should not change results.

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

`MANUAL_CHECKS.md` lists what still needs eyes on screen: windows, rendering,
pause/resume and Studio.

## Files

| Script | Purpose |
|---|---|
| `check_refactor.sh` | Orchestrator and case table. Add a case by adding one line. |
| `run_demo.py` | Runs one Runtime Inspector demo headlessly, with tracing. |
| `run_traced.py` | Runs a CLI command or script, with tracing. |
| `state_trace.py` | The exact world-state dump. |
| `compare_runs.py` | The A/B comparator: `compare_runs.py BASE_DIR NEW_DIR [CASE…]`. |
