---
title: Run M-Blocks demonstrations
sidebar_label: Run M-Blocks
---

Use Studio to compare an authored lattice route with flywheel-driven execution,
then run the online planar planner. The [M-Blocks model reference](../reference/robot-models/mblocks.md)
defines the geometry, connector tolerances, controller limits, and evidence
behind each demonstration.

## Prepare the project

Install [ModSim and the MuJoCo backend](installation.md#install-mujoco).
Obtain a compatible `mblocks_3d` RobotPack with its URDF, meshes, connectors,
and model views. Those assets are separate from the Python package. A library
pack or exported pack can replace `examples/robot_packs/mblocks_3d` from a
source checkout. Check the source asset's redistribution status before sharing
copies; see [asset provenance](../reference/robot-models/mblocks.md#research-and-asset-provenance).

1. Run `modsim-robotics studio`.
2. Choose **New Project** or **Open Project**. On the Project page, choose
   **Import Robot Pack** for an external pack or **Choose installed Robot Pack**
   for a pack already in your library. The project stores its pack association;
   imported assets belong in the ModSim library rather than beside a wheel's
   installed source.
3. Open **Edit Robot Pack** to inspect the three links, two joints, primitive
   collision box, visual meshes, and fourteen connector frames. Resolve asset
   and pack validation errors before running.
4. Choose **Open Runtime** or switch to **Runtime**. Select module type
   `mblocks_3d`, then a demonstration from the table below.

Project metadata, RobotPack data, and a saved run configuration have different
roles. See the [Studio project contract](../reference/studio-workspace.md)
for storage locations and shared project actions.

## Choose the demonstration and settings

Names in the picker use spaces; terminal identifiers use underscores.

| Demonstration identifier | Purpose | Model view | Budget / step |
| --- | --- | --- | --- |
| `mblocks_five_module_pivot` | Three authored 90° arcs across a four-cube base | `mblocks_lattice` | 8 s / 2 ms |
| `mblocks_twelve_module_line` | Authored structure-to-line route | `mblocks_lattice` | 24 s / 2 ms |
| `mblocks_twelve_module_staircase` | Authored two-module-slab staircase | `mblocks_physics_lattice` | 28 s / 2 ms |
| `mblocks_momentum_pivot` | Two-cube flywheel-driven 180° pivot | `mblocks_physics_lattice` | 5 s / 0.25 ms |
| `mblocks_physical_twelve_module_line` | Eleven flywheel-driven pivots | `mblocks_physics_lattice` | 12 s / 0.5 ms |
| `mblocks_physical_twelve_module_staircase` | Eleven coordinated two-module-slab pivots | `mblocks_physics_lattice` | 12 s / 0.5 ms |
| `mblocks_online_lattice` | Generated four-cube square-to-line plan | `mblocks_physics_lattice` | 120 s / 0.5 ms |
| `mblocks_online_lattice_large` | Generated six-cube rectangle-to-line plan | `mblocks_physics_lattice` | 180 s / 0.5 ms |
| `mblocks_online_lattice_elbow` | Experimental reverse-target execution | `mblocks_physics_lattice` | 240 s / 0.5 ms |

For the three **kinematic references**, choose **Mock** for a fast semantic
check or **MuJoCo** for meshes and endpoint constraints. Disable gravity and
ground. Initial height is zero except for the staircase, which uses **25 mm**
to match the grounded lattice origin. Their root poses follow authored arcs;
they do not measure flywheel-driven locomotion.

For the **momentum, physical, and online** presets, use **MuJoCo** to reproduce
the validated physical route. Enable gravity and ground and keep the initial
height at **25 mm**. Their setup requires contact, effort control, removable
fixed bonds, and hinges; a backend satisfying those capabilities still needs
its own physical validation. All physical presets reject steps above **0.5 ms**.
The two-cube preset defaults to **0.25 ms** to resolve its brake impulse.

Verify the table's **Model view** explicitly when switching demos; a preset
that does not request a view can retain an earlier selection. Leave connector,
gap, release, and retraction fields at preset values because these scenarios
own staging and connection transitions. Choose **Reset demonstration settings**
to restore preset values after tuning. Changing **Backend** preserves tuning;
changing **Demonstration** reapplies defaults.

## Validate, save, and start

1. Enable **Native 3D viewer** if you want MuJoCo's scene beside the embedded
   Inspector. A visible Inspector/viewer requires a desktop display.
2. Save the run with **Save** beside **Saved run configuration**. **Save Project**
   is also available from the shared project actions, regardless of active tab.
3. Choose **Validate runtime**. This checks the chosen backend, view, pack, and
   settings; it does not execute physics or guarantee the controller will finish.
4. Choose **Start simulation**. If pack edits are pending, use **Save and start**
   to run the saved definition.

**Playback speed** changes wall-clock pacing, without changing simulated
timestamps, solver/controller steps, effort bounds, or flywheel targets.
For example, `0.5` displays the six-cube online reference in about 55 wall-clock
seconds when the machine keeps pace. A duration is a simulated-time budget,
not a completion criterion.

## Inspect the result

In **Runtime state**, compare solid measured cubes with dashed nearest-cell
ghosts. Select XY/XZ/YZ or isometric projection, filter Z layers, and inspect
axes and face-labelled connections. Amber residuals and red occupancy conflicts
are diagnostics; they do not move the bodies.

For online demos, **Planning** shows generated moves, eligibility at the last
settled observation, moving/support cubes, goal/swept cells, pivot point, and
arc. **Action history** shows phase durations, flywheel speed, pivot angle,
landing effort, residuals, and replans. Canonical connector changes and planner
decisions appear separately in **Event log**.

Check the terminal banner and final measured topology:

| Route | Expected result |
| --- | --- |
| Five-module reference | Five modules, four bonds, one assembly; moving cube ends at `(3,0,1)` |
| Two-cube momentum pivot | Cells `(0,0,0)` and `(1,0,0)`, one fixed bond, no hinge |
| Twelve-module line | Cells `(0,0,0)` through `(11,0,0)`, eleven fixed bonds, one assembly |
| Twelve-module staircase | Eighteen fixed bonds, one assembly, six occupied cells in each Y row as defined in the model reference |
| Four/six-cube online line | Measured goal cells and exact face adjacency, with no transient hinge |

Only **Target reached · Simulation complete** establishes an online goal.
Failure, manual stop, or a time limit is a different result. The small and
large online line references complete near **9.25 s** and **27.59 s** simulated
time. The experimental elbow can fail at a later landing's flywheel-speed
ceiling. Other geometrically valid shapes can also fail contact/alignment or
actuator limits; do not interpret generated-plan success as physical success.

The physical staircase can finish at the correct nearest cells and exact
18-bond topology while retaining amber fixed-world residuals (reference peaks
about 6.8 mm / 4.5°). Check measured poses and bonds as well as the projection.
The [model reference](../reference/robot-models/mblocks.md#composed-twelve-module-physics)
explains that approximation and event accounting.

Use **Pause**/**Resume** and **Stop** in the Inspector. Results remain available
after execution ends. Stop or close a native companion holding its final scene
to release resources, then choose **Back to setup** before another run.

## Repeat a run from the terminal

An installed pack ID can replace an explicit path. These commands open the
standalone Inspector with the same packaged preset:

```bash
modsim-robotics runtime /absolute/path/to/mblocks_3d \
  --backend mock --demo mblocks_five_module_pivot

modsim-robotics runtime /absolute/path/to/mblocks_3d \
  --backend mujoco --demo mblocks_momentum_pivot

modsim-robotics runtime /absolute/path/to/mblocks_3d \
  --backend mujoco --demo mblocks_online_lattice_large --speed 0.5
```

`--no-viewer` omits the native window; the Qt Inspector still needs a display.
Use `--model-view mblocks_topology` for connectivity-only inspection, or the
table's lattice recipe for geometry. Keep physics/scene overrides at defaults
when reproducing reference results.

## Generate plans and diagnostic snapshots from a checkout

The developer runner at `examples/scenarios/mblocks_online_planning.py` supports
headless MuJoCo execution and geometric planning without MuJoCo/Qt:

```bash
python examples/scenarios/mblocks_online_planning.py --plan-only
python examples/scenarios/mblocks_online_planning.py --goal elbow --plan-only
python examples/scenarios/mblocks_online_planning.py \
  --goal line --snapshot /tmp/mblocks-result.json
python examples/scenarios/mblocks_online_planning.py \
  --preset large --snapshot /tmp/mblocks-large-result.json
```

This runner requires the checkout and its example pack, unlike packaged Studio
presets. It accepts `--preset small|large`, `--initial-file` (`LatticeState`
JSON), `--goal-file` (`LatticeGoal` JSON), `--quarter-rpm`, `--half-rpm`, `--dt`,
and `--duration`. Unknown goal fields are rejected. For example:

```json
{"id":"elbow","cells":[[1,1],[0,1],[0,0],[0,-1]],"pitch_m":0.05,"frame":"assembly_relative"}
```

An initial file overrides the preset; the default line goal adapts to it.
The large preset uses `rectangle_state(2, 3)` from
`modsim_robotics.runtime.mblocks_lattice`. A JSON dump of
`rectangle_state(3, 2)` is useful as a stress input, but its physical completion
is not established by the two passing line presets. The
[online-planner reference](../reference/robot-models/mblocks.md#online-planar-planner)
defines supported shapes, observation tolerances, and bounded recovery.
