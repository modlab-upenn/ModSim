# Runtime Inspector

The Runtime Inspector is ModSim Studio's first live runtime visualization. It
runs a named demonstration and displays ModSim's semantic state through the
selected model-view recipe:

- the topology renderer represents modules as stable nodes and committed
  connections as selectable edges;
- the cubic-lattice renderer represents measured module poses as cubes and
  their nearest integer cells as diagnostic snap targets;
- the canonical event log is shown in sequence order; and
- the header shows backend, scenario phase, module/assembly/connection counts,
  simulation time, and source revision counters.

The experimental `smores_online_assembly` and `smores_online_driver_to_snake`
demos run the same feedback planner with MuJoCo or Isaac Sim and place target
topology next to live topology in **Runtime state**, using
the same node-and-edge graphics and layout. Their **Planning** tab shows measured
XY footprints, goals, generated paths, action dependencies/status, and action
history. **Event log** is its own tab with canonical events and a separate planner
decision table. See [Online planar planning](planning.md) for the algorithms,
launch settings, validation scope, and remaining physical-control limitations.
Planner intent travels separately from canonical state, as introduced in protocol
version 3. The current protocol is version 4, which adds optional surface
attachment and realisation fields to view edges (see
[Continuous docking](continuous_docking.md)); the GUI and the runtime child must
run the same installed version.
The `mblocks_online_lattice` and `mblocks_online_lattice_large` demos add a measured/target cubic-lattice pair,
generated pivot and clearance overlays, actuator telemetry, and the same event
log and completion states. See [M-Blocks planning](mblocks_planning.md) for the
passing four- and six-block presets and experimental elbow/larger-cluster limitations.

With MuJoCo or Isaac Sim selected, **Native 3D viewer** opens that engine's 3D
companion; standalone runtime commands enable it by default. The two windows
show the same authoritative runtime in parallel: the backend renders the physical model while Studio renders the
selected generated view and canonical events. The native viewer is a separate
process and window, not an embedded widget or a second simulation.

The Inspector is embedded in Studio's **Runtime** workspace and can also run
as a standalone Qt window. Authoring and live simulation retain separate state
and execution ownership even when they share one application window.

## Display physical quantities

Studio's **View → Display units** and the standalone Inspector's **Display units**
button open the same local profile. Length, angle, time, speed, mass, force,
torque, inertia, acceleration, stiffness, damping, and frequency choices map
onto fixed canonical simulation values. The active profile is restored from the
selected ModSim home's `units.toml`; `--home` and the environment/default rules
match the pack-library home.

Select a module to inspect its measured world XYZ and fixed-axis RPY readout.
The underlying orientation remains a quaternion. Planning times, flywheel
speed, pivot angles, pose residuals, event times, typed event details, and plot
axis labels use the selected units. Plot coordinates, camera ranges, hit tests,
and simulation state remain canonical. Integer lattice coordinates remain
**cells**, and the MuJoCo companion retains its native viewer controls.

Runtime setup fields accept compatible explicit suffixes, such as `2 ms`,
`10 mm`, `90 deg`, or `20 mm/s`. Bare input uses the field's displayed unit;
blank optional fields remain automatic. Switching profiles preserves physical
launch values, valid pending edits, and unfinished text in its previous units.
Changing units during execution does not reset or restart the run.

Machine-readable JSON and raw event payloads retain canonical units. Diagnostic
prose can include explicitly labeled values; it is not rewritten through text
matching. [Units and orientation](explanation/units-and-orientation.md) documents
the quantity registry, profile, rotation conventions, and legacy decoding.

## Launch from Studio

Open a pack with `modsim-robotics studio` and switch from **Robot Pack** to
**Runtime**. Choose **Backend**, **Demonstration**, **Module type**, and
**Model view**. Set duration and playback speed; expand **Advanced runtime
settings** for connector selection, physics timing, gravity/ground, and
scenario-specific approach and release settings. **Native 3D viewer** enables
the selected engine's companion window. With **Isaac Sim**, select the installed
environment's executable in **Isaac Sim Python**, using **Browse** or the
default from `MODSIM_ISAACSIM_PYTHON`. The path is local to this desktop session.

Use **Add topology view** if the pack has no suitable recipe. This explicitly
adds a generic runtime topology recipe to the authoring document; it does not
silently rewrite the pack. A selected runtime-enabled recipe can be used
without making it the pack default.

Click **Validate runtime**, or use **Validate → Runtime Launch** (`F8`), to
check the selected launch. Unlike F6/F7 pack
validation, this also checks the Inspector's model-view requirements and the
selected backend/demo/settings. It does not execute physics. Click
**Start simulation** to repeat the checks and run. If there are unsaved pack
edits, **Save and start** persists them through the existing transactional
writer; **Cancel** returns to editing. The launch checks the saved pack again
before creating execution resources.

The embedded Inspector retains its existing Pause/Resume, Stop, loading,
planning, and event-log behavior. Final results stay visible. **Back to setup**
is available after execution finishes so another run can be configured in the
same Studio session. A native companion can hold the final scene after the
demonstration completes; use **Stop** or close the companion before returning
to setup if its execution resources are still active. Only one run is active
at a time. Opening/creating,
saving, or exporting a pack is blocked during execution; in-memory authoring
edits apply to a later launch. Closing Studio shuts down its active execution
owner and companion viewer.

The initial Studio preset is **Dock undock** (`dock_undock`), with MuJoCo,
a native viewer, and a six-second budget. Changing **Backend** preserves
scenario tuning and changes only native-viewer availability and its checked
state. Changing **Demonstration** or choosing **Reset demonstration settings**
reapplies the preset's defaults and clears connector overrides. Launch settings
remain in the current desktop session; they are not saved into the Robot Pack.
The model-view recipe added through **Add topology view** is authored pack data
and is persisted when the pack is saved.

See [the Studio workflow](studio.md#author-and-run-in-one-window) for the
validation layers and document ownership. The terminal workflow below remains
available for repeatable standalone launches.

## Install and launch

Studio is included in the default package installation. Add the optional MuJoCo
backend to a source checkout with:

```bash
python -m pip install -e ".[mujoco]"
```

Prepare the local home once with `modsim-robotics setup`. The home's `config.toml`
locates the library with `[paths].robot_packs`; it does not select a robot. List
installed packs with `modsim-robotics pack list`, then select Generic Cube by name:

```bash
modsim-robotics runtime generic_cube \
  --fixed-connector front \
  --moving-connector front
```

Run the same two-module approach, docking, release, and retraction as an
explicit named demonstration:

```bash
modsim-robotics runtime generic_cube \
  --demo dock_undock \
  --fixed-connector front \
  --moving-connector front \
  --duration 6.0
```

A positional name or `--pack generic_cube` selects an installed pack. Use
`generic_cube@0.1.0` for a version-qualified name; multiple matches report an
error rather than choosing the newest. An absolute path or a relative path
beginning with `./` bypasses library configuration. Every launch requires a
selector, even if only one pack is installed.

`--home PATH` selects another home for library lookup; otherwise home selection
uses `MODSIM_PATH`, then legacy `MODSIM_HOME`, then `~/.modsim`. These launch
commands do not initialize the home implicitly.

For Isaac Sim, select its separate Python environment and the same scripted
SMORES demonstration from the terminal:

```bash
modsim-robotics runtime smores_ep \
  --backend isaacsim --demo smores_driver_to_snake \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python \
  --duration 14 --dt 0.002
```

The interpreter can instead come from `MODSIM_ISAACSIM_PYTHON`. Isaac Sim
6.2.0.0 and its Python 3.12 environment are installed separately; see
[Isaac Sim setup](contribute/isaacsim-backend.md#run-through-studio-or-the-runtime-inspector).
The example selects an obtained SMORES-EP pack by its installed library ID;
an explicit pack directory works as well. Running the pack does not require
cloning ModSim, and SMORES assets are not bundled with the Python package.
Add `--no-viewer` to omit Isaac's 3D window. The engine still runs in its
dedicated child process and the Qt Inspector retains the final semantic view
and events after that child exits. With the native viewer enabled, the host
holds the completed scene until **Stop** or native-window closure.

The two online SMORES demos also run under Isaac with actual wheel-effort
feedback and the host's explicit temporary tire/skid/contact profile:

```bash
modsim-robotics runtime smores_ep \
  --backend isaacsim --demo smores_online_assembly \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python
```

Use `--demo smores_online_driver_to_snake` for online reconfiguration. Select
the same entries in Studio's **Demonstration** picker; their presets enable
gravity and ground, use height 0.05 m and timestep 0.002 s, and provide a 360 s
budget. **Planning** exposes generated paths, feedback progress, and recovery.
The separate authored physical SMORES presets are capability-gated; their
physical execution under Isaac Sim remains unverified. See
[online planning](planning.md) for the measured-contact tire/slip model, effort
readback semantics, measured two-module result, and seven-module validation status.

The Runtime Inspector uses MuJoCo by default and opens both the semantic window
and native viewer. Use `--no-viewer` when only the semantic view and event log
are wanted or the backend should run without its native 3D window. Pass
`--backend mock` for a fast kinematic UI check; the mock has no native viewer,
so omitting the viewer option opens only the Runtime Inspector. Explicit
`--viewer` with the mock backend is rejected rather than silently ignored.
The semantic window still requires a desktop display or Xvfb; use the existing
non-GUI `modsim-robotics run` workflow for a fully headless process.

`modsim-robotics run --gui PACK` launches the same inspector as `modsim-robotics runtime PACK`,
with the same demo defaults, physics validation, and `--speed` /
`--real-time-factor` playback controls. Headless `modsim-robotics run` keeps its own
scene defaults. Either form accepts a library name or path, supplied positionally
or with `--pack`; neither form chooses a robot implicitly.

The command-line default is backend-aware: omitted means enabled for MuJoCo
and Isaac Sim, and disabled for Mock. Programmatic `RuntimeInspectorConfig` construction keeps
`viewer_enabled=False` as its conservative backward-compatible default, so API
clients opt into creating a native companion explicitly.

The CLI also resolves demo-aware physics defaults. A programmatic launch of
`smores_diff_drive_dock_undock` must explicitly set `backend="mujoco"`,
`gravity=True`, `ground=True`, `height_m>=0.04`, a positive retract speed (or
leave it `None`), `dt_s<=0.005`, and a duration long enough for the cycle (the
CLI uses 12 s). This keeps `RuntimeInspectorConfig` a literal launch request
rather than silently rewriting values supplied by API clients.

Likewise, a programmatic `mblocks_momentum_pivot` launch must request MuJoCo,
gravity, ground, `height_m>=0.025`, `dt_s<=0.0005`, and the scenario-defined
connectors. The CLI's reference values are a 0.00025 s step, 0.025 m root
height, five-second duration, and the `mblocks_physics_lattice` view. The
`mblocks_physical_twelve_module_line` launch has the same backend, gravity,
ground, height, timestep ceiling, and connector-override requirements; it
defaults to a 0.0005 s step and 12 simulated seconds and also selects
`mblocks_physics_lattice`. The
`mblocks_twelve_module_line` CLI default is a 24-second, gravity-free kinematic
run using the pack's ordinary `mblocks_lattice` default. The matched staircase
entries use the grounded lattice origin: `mblocks_twelve_module_staircase` is
a 28-second gravity-free reference, while
`mblocks_physical_twelve_module_staircase` uses MuJoCo, gravity, ground, a
0.0005-second step, and a 12-second budget.

If both connector options are omitted, ModSim selects the first declared
connector whose type is self-compatible. Supplying explicit connector IDs is
recommended for real platforms because it makes the scenario intent
reproducible.

The Inspector requires a runtime-enabled model-view recipe. Studio selects it
in **Model view**; a standalone launch uses a default runtime recipe unless
`--model-view RECIPE_ID` selects one explicitly. An explicit selection does not
require the default flag. The Inspector currently renders results from the
generic `module_topology_graph` and `cubic_lattice` builders; another result
type is rejected with the recipe and unsupported view type in the error.
Model views remain optional for general Robot Packs and core/headless runtimes;
this requirement belongs to the Inspector's visualization workflow.

The useful scenario controls are:

```text
--backend mock|mujoco|isaacsim
--isaacsim-python PYTHON_EXECUTABLE
--demo dock|dock_undock|mblocks_five_module_pivot|mblocks_momentum_pivot|mblocks_physical_twelve_module_line|mblocks_physical_twelve_module_staircase|mblocks_twelve_module_line|mblocks_twelve_module_staircase|smores_diff_drive_dock_undock|smores_driver_to_snake|smores_physical_driver_to_snake
--connector-gap METRES
--orientation RADIANS
--approach METRES_PER_SECOND
--duration SECONDS
--dt SECONDS
--undock-at SECONDS
--retract METRES_PER_SECOND
--publish-hz HERTZ
--speed FACTOR
--gravity / --no-gravity
--ground / --no-ground
--height METRES
--viewer / --no-viewer
```

`--speed` (also accepted as `--real-time-factor`) controls wall-clock pacing:
`1` is real time, `2` requests twice real time, and `0.5` requests slow motion.
It never scales the physics timestep, motor limits, controller commands,
simulated duration, or event timestamps. The target is best-effort—when model,
contact, rendering, or hardware throughput is the limit, ModSim runs as fast as
it can without skipping physics steps. `--publish-hz` remains a wall-clock UI
refresh limit; event deltas remain contiguous and lossless at every speed.

### Pause and resume

The Runtime Inspector header provides one **Pause**/**Resume** button. With the
native MuJoCo companion open, pressing **Space** in that window toggles the
same authoritative playback state; either input is acknowledged back to the
Inspector, so the button and MuJoCo status overlay stay synchronized.

A pause is applied at the next simulation-step boundary. While paused, ModSim
does not advance physics, `WorldState` time, scenario logic, connector
lifecycle processing, or canonical events, and both the native model and
generated semantic view remain at the same state. Both windows stay responsive
for camera, pan, zoom, selection, and close actions. Resume establishes a new
wall-clock pacing epoch, preventing elapsed pause time from producing a burst
of catch-up steps. **Stop** and either window's close control remain effective
while paused.

MuJoCo's built-in **Run/Pause** menu item remains disabled. That control belongs
to a viewer-owned physics loop, whereas ModSim deliberately uses MuJoCo's
passive viewer and owns every physics and semantic step. The ModSim button,
**Space** shortcut, and `RUNNING`/`PAUSED` native-viewer overlay provide the
equivalent synchronized control without transferring runtime ownership. The
MuJoCo `--no-viewer` worker-thread path exposes the same Inspector button; it
has no native window or keyboard shortcut. Isaac also uses the Inspector's
button in both display modes; its headless mode retains the dedicated child.
The MuJoCo native overlay is
feature-detected because older supported MuJoCo releases may not expose public
text overlays; the synchronized controls remain available without it.

`--undock-at` is optional for `dock`. The `dock_undock` demonstration supplies a
release time automatically unless `--undock-at` overrides it. After
`UndockCommitted`, the edge is removed and the moving module retracts at the
requested speed.

## Model-view renderers

The topology renderer keeps a logical layout stable while physical poses
change. Disconnected modules remain visible, parallel connections use separate
curved paths, and clicking a node or edge selects it by stable runtime ID.
The target graph shares live node positions and assembly colors. Its dashed edges
show required connections; green edges show goal connections already committed.
Target intent does not add edges to canonical live topology. Hovering a
connection edge shows its connectors and state; for a point-to-surface
connection it also shows the realisation and the live attachment (normal in
the surface frame, θ, φ, ψ, seat gap and, when declared, magnet height). In
the lattice view a surface endpoint has no face label and shows "—". Each
graphical view has a **Legend** toggle that can also be hovered for an explanation of its colors,
line styles, and controls.

Assembly colors come from distinct categorical hues, shared between live and
target topology and the lattice view. Up to nine visible assemblies receive
separate colors; larger populations reuse that palette, with module labels and
connections identifying membership. Colors survive presentation updates where
possible and use darker inks in ModSim Light. Selection has a magenta outline;
pending target connections are dashed violet, reached connections are solid
green, and ordinary committed edges are neutral.

The Planning tab's **Action history** is a state-duration chart, not a motion or
sensor plot. One row represents a module's docking action; segment width measures
simulation time in that state. Hover segments for details. Wheel and drag operate
on time only; a separate scrollbar moves through module rows. **Follow time**
automatically fits the elapsed run and turns off when the user navigates manually.
**Fit all** restores the time range without rescaling the row dimension.
State colors are consistent in the history, route overlays, and action table:
pending is neutral, waiting gold, navigating blue (navy in ModSim Light), aligning
violet, approaching cyan, holding orange, retreating magenta, complete green,
and failed red. On the XY map, violet dashed outlines mark goals, cyan strokes
show headings, and orange trails show travelled paths. Shape and line-style
differences accompany the colors; hover/toggle legends explain each view.

The cubic-lattice renderer is a 2.5-D diagnostic view rather than a second 3-D
physics viewport. Its default isometric projection draws solid cubes at the
measured lattice-space poses and dashed ghost cubes at the nearest integer
cells. A dotted tether exposes any measured-to-snap displacement. Normal cubes
are coloured by assembly; gold marks a pose outside the recipe's position or
orientation tolerance, red marks modules and cells involved in an occupancy
conflict, and a magenta outline marks the current selection. Committed connections
remain visible as selectable curves and midpoint diamonds, with lattice-face
names in their hover text.

The projection selector offers **Isometric**, **XY**, **XZ**, and **YZ**. The
**Z layer** selector shows all occupied layers or only modules snapped to one
integer Z coordinate; connections whose other endpoint is hidden are hidden as
well. **Snap cells** and **Local axes** toggle the two diagnostic overlays, and
**Fit** restores the finite grid to the viewport. The always-visible
**Labels: On/Off** button in the Runtime Inspector header, beside **Stop**,
hides or restores module names and cell coordinates for either renderer.
Left-drag pans, right-drag orbits the projected cubes, and the mouse wheel
zooms. The first orbit from a fixed XY,
XZ, or YZ view switches to the isometric/orbit projection; choosing any fixed
projection resets the orbit camera. Camera pitch is bounded before the poles
so the view cannot invert. Labelled global X/Y/Z axes and measured local axes
use red, green, and blue; the global axis letters and occupancy-conflict badges
remain visible when module labels are off. Modules, docking markers/curves, and
warning cells are selectable; module hover text reports its snapped cell,
measured coordinates in cell units, residuals, and assembly. The topology
renderer has the same module-label toggle but no 3-D orbit because its node
layout is an abstract graph.

All projection, orbit-camera, layer, overlay, label, pan, zoom, and selection
state belongs to the presenter/widget. None of those actions modifies the
canonical `WorldState`, the backend, or Robot Pack YAML.

Changing measured lattice geometry is updated in retained graphics items
rather than clearing and recreating the whole Qt scene. Frames that arrive in
one GUI burst are accumulated in order, including every event delta, then only
the newest accepted geometry is painted. This prevents rendering backlog from
blocking normal mouse processing while preserving a lossless canonical event
table. MuJoCo still consumes real CPU/GPU capacity, especially with a small
physics timestep and high `--speed`; `--publish-hz 10` or `5` is available when
a machine cannot sustain the default 20 Hz semantic refresh.

## Named demonstrations

Studio displays each identifier below with underscores replaced by spaces and
the first letter capitalized. For example, `dock_undock` appears as
**Dock undock**, and `mblocks_momentum_pivot` appears as **Mblocks momentum
pivot**. Select the matching pack and module before validating the launch.
The generic connector-pair demos work with any pack that supplies a compatible
pair; the SMORES and M-Blocks presets depend on their platform definitions.
See [SMORES online planning](planning.md#launch-from-studio),
[M-Blocks online planning](mblocks_planning.md#launch), and
[M-Blocks reference and physics presets](mblocks_3d.md#run-from-studio) for
Studio selection tables. The CLI examples below remain supported for
reproducible standalone runs.

The connector-pair and scripted SMORES demonstrations run through the generic
`ScriptedReconfigurationScenario` engine. The five- and twelve-module
M-Blocks visual benchmarks use the backend-neutral `KinematicPivotScenario`,
which rotates a released assembly through explicitly authored edge arcs. The
two-module M-Blocks physics entry uses `MomentumPivotScenario`, which commands
an internal flywheel and transitions fixed face to hinge to target face while
MuJoCo owns motion. The physical twelve-module entry uses
`MomentumPivotSequenceScenario` to compose eleven of those primitives without
taking ownership of root motion. The mat-to-staircase pair instead shares a
cyclic-capable `CoordinatedPivotPlan`: its reference executor moves a detached
two-module slab along an authored arc, while its physical executor commands
both slab flywheels and keeps one temporary hinge. The two generic module entries are small
dock-only or dock-then-undock plan builders. The physical SMORES entry instead
uses a differential-drive controller that sends bounded joint efforts while
MuJoCo integrates contact and dynamics. Platform dimensions and tuned
bootstrap parameters live in the installed
`modsim_robotics.demo_configs.smores_ep_diff_drive_dock_undock` module.
The seven-module SMORES connector plan and physical platform configurations
also ship under `modsim_robotics.demo_configs`; the corresponding files in
`examples/scenarios/` provide compatibility imports and example entry points.
Selecting a built-in demonstration does not require the source checkout.
The caller must still supply a compatible Robot Pack: the SMORES and M-Blocks
assets are not bundled with the Python package. A pack may be opened from the
checkout's `examples/robot_packs`, copied, exported, or stored in the local
library without changing how the packaged demo configuration is resolved.

### `dock` and `dock_undock`

The connector-pair demonstrations create exactly two modules. `dock` approaches and
commits one connection. `dock_undock` follows the same path, then releases the
connection and retracts the moving module.

### `mblocks_five_module_pivot`

The CAD-derived 3D M-Blocks Robot Pack includes an authored five-module
traversal:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --backend mujoco \
  --demo mblocks_five_module_pivot
```

Four modules form a fixed horizontal base. A fifth begins above the first and
crosses to the fourth through three 90-degree, positive-y edge rotations. Each
replacement publishes a normal `UndockCommitted`/`AssemblySplit` pair before
the arc and a normal candidate/dock/merge sequence at its endpoint. The
default lattice renderer shows `block_5` move continuously along each arc,
with its dashed nearest-cell target and changing local axes, while the
connection overlay shows three `4 → 3 → 4` edge transitions. It finishes as
one five-module assembly. The default eight-second display duration is
sufficient for the authored scenario, which normally completes around 6.0
simulated seconds. Pass `--model-view mblocks_topology` to use the
connectivity-only graph instead.

Gravity and the ground plane remain disabled. The scenario writes the released
module's root pose along each analytical arc while MuJoCo provides mesh
rendering and endpoint weld constraints. It does not model magnetic edge-hinge
forces, flywheel spin-up/braking, impact, or passive target-face capture, and
must not be interpreted as momentum-driven physics. The packaged scenario
data lives in `modsim_robotics.demo_configs.mblocks_five_module_pivot`; the
pack and fidelity gate are documented in the
[3D M-Blocks integration notes](mblocks_3d.md).

### `mblocks_momentum_pivot`

This is the first momentum-driven M-Blocks physics bootstrap:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --demo mblocks_momentum_pivot
```

The CLI supplies MuJoCo, gravity, an infinite ground plane, a 25 mm root
height, a 0.00025 s solver/controller step, a five-second display duration,
and the grounded `mblocks_physics_lattice` recipe. The normal `--speed` option
changes wall-clock pacing only. The native viewer and lattice/event window run
from the same authoritative session.

At time zero, `moving_block` is staged above `support_block` with its initial
fixed face and coincident +Y edge magnets engaged. The controller settles,
spins the one-plane flywheel toward 9,000 RPM using at most 0.03 N m, releases
the face while retaining a two-point hinge, then applies at most 2.6 N m until
the wheel crosses zero. MuJoCo integrates the equal-and-opposite shell motion,
ground/support contact, and the 180-degree edge roll. Once measured target-face
acceptance is within 1 mm, the fixed target face commits and the transient
hinge releases. The event table labels each `DockCommitted` event as `fixed` or
`hinge`; scenario detail shows live flywheel speed, pivot angle, and
accumulated brake impulse. No root pose, velocity, or external wrench is
written after initialization.

The controller uses published reference ceilings: 0.150 kg module mass,
`8.4e-6 kg m^2` flywheel axial inertia, 20,000 RPM maximum speed, 0.03 N m
spin-up effort, and 2.6 N m mechanical-brake effort. A convergence regression
at 0.5, 0.25, and 0.1 ms completes at approximately 0.8585, 0.8595, and 0.8596
simulated seconds. Across those steps, the final moving-root world x coordinate
is about 0.0502–0.0507 m and the integrated brake impulse is
0.00763–0.00767 N m s.

This is a deterministic face-to-hinge-to-face approximation of the passive
magnet mechanism, not continuous magnetic-field fidelity. It models one +Y
actuation plane and does not implement the published three-detent carrier,
force-selected face/edge bond changes, or robust capture from arbitrary state.
Use `0 < --dt <= 0.0005`; the CLI rejects incompatible connector, gravity,
ground, height, backend, and motion-staging overrides.

### `mblocks_twelve_module_line`

Run the larger lattice/graph demonstration with either MuJoCo rendering or the
fast mock backend:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --backend mujoco \
  --demo mblocks_twelve_module_line
```

Eleven blocks begin as a connected horizontal substrate and `block_12` begins
above its first cell. It executes ten authored 90-degree surface traverses and
one final 180-degree convex roll, finishing as one connected 12-cell line. The
default 24-second display budget includes holds; the current route completes
near 21.30 simulated seconds. Each replacement still uses canonical undock,
split, dock, and merge events, so both the lattice and event log expose all 11
topology transitions.

The 2019 M-Blocks work physically demonstrated decentralized line formation,
but does not publish a replayable per-module move sequence. This benchmark is
therefore paper-inspired, deterministic, and kinematic: it writes the released
module root pose along analytical arcs with gravity disabled. It is not the
exact 2019 hardware sequence, momentum-driven execution, or autonomous
planning.

### `mblocks_physical_twelve_module_line`

Run the physical counterpart through the same lattice/event interface:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --demo mblocks_physical_twelve_module_line \
  --speed 4
```

The CLI selects MuJoCo, gravity, an infinite ground plane, a 25 mm minimum
root height, a 0.0005 s solver/controller step, a 12-second simulated-time
budget, and `mblocks_physics_lattice`. It reserves enough runtime constraints
for the eleven simultaneous fixed face bonds and one transient hinge. The
native viewer and Runtime Inspector still observe one authoritative session;
`--speed 4` requests four simulated seconds per wall-clock second without
changing physics or event time.

Eleven substrate blocks begin in a horizontal face-connected chain and
`block_12` begins above `block_1`. The scenario commits that complete initial
tree only at time zero. It then executes ten 90-degree momentum-driven surface
traverses and one final 180-degree roll. Quarter turns use a 6,000 RPM
flywheel target; the final half-turn uses 9,000 RPM. Each action pre-engages
the appropriate two-point +Y edge hinge, spins the internal flywheel, releases
the old fixed face, applies bounded braking while MuJoCo integrates contact and
shell motion, captures the measured target face, releases the hinge, and holds
the new connection before continuing.

No module root pose, velocity, or wrench is written after initialization. The
lattice view therefore follows backend-measured cube poses, while the event
table and connection overlay expose each temporary `hinge`, old-face release,
target `fixed` commit, and hinge release. If an action fails to commit or
disturbs an unrelated baseline connection, the sequence reports failure and
does not advance. A successful final state is one 12-cell line with 11 fixed
connections, no hinge, and one assembly.

The maintained real-MuJoCo full-route regression at the 0.0005 s demo default
verifies all 11 pivots, that exact final topology, 33 `DockCommitted` and 22
`UndockCommitted` events, cells `x = 0..11`, and no node outside the grounded
lattice recipe's 3 mm / 3 degree tolerances. It also installs failing guards on
backend root pose, twist, and wrench controls after scenario creation; the
sequence completes without calling them. A separate 0.00025 s three-block
regression covers the first surface traversal; broader full-route timestep and
perturbation convergence is not yet characterized.

This is a ModSim-authored, one-plane physics realization of the same endpoint
plan as the kinematic benchmark. It is not the exact unpublished 2019 hardware
move sequence, a continuous magnetic-force model, a three-plane carrier, or an
autonomous planner. The 12-second duration is a configured budget, not a
published hardware performance result.

### `mblocks_twelve_module_staircase`

This is the deterministic reference for the mat-to-staircase route:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --backend mock \
  --demo mblocks_twelve_module_staircase \
  --no-viewer
```

Replace `--backend mock --no-viewer` with `--backend mujoco` to show the CAD
meshes beside the semantic window. Gravity and ground remain disabled because
the scenario analytically moves both roots in each released slab. The initial
2×6 mat has 16 fixed connections; the final two-block-deep staircase has 18.
Eleven positive-Y pivots produce column heights 1, 2, and 3 and finish near
25.22 simulated seconds inside the default 28-second budget. The event log
contains the actual multiple-face releases and landings, including assembly
split/merge transitions.

### `mblocks_physical_twelve_module_staircase`

Run the same topology route through full MuJoCo dynamics:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --demo mblocks_physical_twelve_module_staircase \
  --speed 4
```

The CLI supplies MuJoCo, gravity, the infinite ground plane, a 25 mm minimum
center height, the grounded lattice recipe, a 0.0005-second step, a 12-second
budget, 24 weld slots, and two hinge slots. For each action the controller
pre-engages one edge hinge, spins both moving slab flywheels, releases two or
four fixed faces, applies bounded brake impulses, waits until all two or four
landing faces pass measured acceptance, commits them, and releases the hinge.
It never writes a module pose, twist, or root wrench after initialization.

The maintained real-MuJoCo regression completes all eleven pivots around 9.5
simulated seconds and ends with 18 fixed connections, one assembly, 53 dock
commits, and 35 undock commits. Some measured cubes can be amber in the strict
fixed-world lattice recipe because accumulated physical drift is larger than
3 mm / 3 degrees; the nearest integer cells and final topology are still
verified. Quarter turns use 6,000 RPM, ordinary half turns 15,000 RPM, and the
elevated half turn 19,500 RPM, below the declared 20,000 RPM limit.

No M-Blocks paper publishes this exact planar-mat-to-staircase trace. It is a
ModSim-designed demonstration based on the 2015 edge-pivot primitives and
planning model. The result occupies three Z layers, but every active pivot is
still about +Y; it is not evidence of an implemented three-plane carrier or an
autonomous planner.

### `smores_diff_drive_dock_undock`

This is the first dynamics-based SMORES-EP locomotion demonstration. MuJoCo
settles two free modules under gravity on the ground, actively brakes the fixed
module, holds both pan/tilt joints, and drives the moving module's two tire
joints toward the fixed module's rear `bottom` connector. Its front `pan`
connector latches only after the measured frames satisfy the ordinary connector
acceptance rules. After a one-second connected hold and an 80 ms face-release
delay, the fixed weld is disabled and the moving module reverses through wheel
effort. No root-pose writes occur after the one-time initial placement.

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo smores_diff_drive_dock_undock \
  --model-view smores_topology
```

Gravity, the ground plane, a 0.05 m initial root height, a 0.02 m connector gap,
a 0.002 s solver step, and a 12 s display duration are defaults for this demo.
Its tire/skid contacts, friction, drivetrain damping/armature, effort limits,
and feedback gains are provisional simulation bootstrap values. The latch is
still an ideal fixed weld; magnetic attraction and electrical face-state
dynamics are not yet modelled. The controller therefore continues inside the
pack's broader 6 mm acceptance region to a 1 mm near-contact gate before
latching. This tuned path requires `0 < --dt <= 0.005` and a positive retract
speed. It starts from a deterministic heading-aligned pose; general navigation
and recovery from arbitrary lateral/yaw offsets remain outside this slice.

### `smores_driver_to_snake`

The included SMORES-EP Robot Pack can run a seven-module Driver-to-Snake
reconfiguration demonstration under Mock, MuJoCo, or Isaac Sim:

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo smores_driver_to_snake \
  --duration 14.0 \
  --dt 0.002 \
  --connector-gap 0.02 \
  --approach 0.03 \
  --no-gravity
```

Do not add `--ground`: this demonstration requires gravity and the ground
plane to remain disabled. The graph holds the initial seven-node, six-edge
Driver topology, then shows four separate `6 → 5 → 6` edge-count
transitions as one connection is released and its replacement is committed.
The final result has six connections in one seven-module assembly: ten total
docking commits include the six initial links and four replacement links,
alongside four releases. For Isaac, replace `--backend mujoco` with
`--backend isaacsim` and supply `--isaacsim-python` or
`MODSIM_ISAACSIM_PYTHON` as described above. This is the same scripted
whole-assembly route across the three engines. The separate
`smores_physical_driver_to_snake` wheel-driven demonstration is capability-gated,
with physical execution under Isaac Sim still unverified.
It finishes as the physical-module chain
`module_1–module_3–module_2–module_4–module_5–module_6–module_7`. The event log
and metrics show every ordinary undock, assembly split, dock, and assembly
merge along the way.

The configuration and four connector replacements are based on Figure 16 and
Table III of Chao Liu, Michael Whitzer, and Mark Yim,
[*A Distributed Reconfiguration Planning Algorithm for Modular Robots*](https://www.modlabupenn.org/wp-content/uploads/2019/08/chao_smores_reconfiguration_2019.pdf),
IEEE Robotics and Automation Letters, 2019,
DOI [`10.1109/LRA.2019.2930432`](https://doi.org/10.1109/LRA.2019.2930432).
The paper directly specifies the action pairs; ModSim maps paper face `TOP` to
the pack's `pan` connector and retains `bottom`, `left`, and `right`.

ModSim executes those four pairs sequentially in Table III order using
deterministic kinematic component staging. That ordering and motion staging are
the demonstration's reproducible presentation, not a claim that ModSim has
implemented the paper's autonomous planner or path planner, or that this
seven-module presentation uses physical SMORES locomotion.

### `smores_physical_driver_to_snake`

This demonstration executes the same Table III connector replacements through
MuJoCo contact dynamics and SMORES wheel efforts:

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo smores_physical_driver_to_snake \
  --model-view smores_topology \
  --speed 4
```

The initial seven-module Driver tree is staged upright once at simulation time
zero and settles under gravity. After that boundary the scenario cannot write
module root poses or velocities and does not apply root wrenches. It submits one
bounded all-module effort batch each controller step: stationary wheels are
braked, pan/tilt joints are held, and the moving component's left/right wheels
receive differential-drive targets. Actions one and two move individual leaf
modules; actions three and four move connected three-module components.

Every replacement follows the ordinary runtime lifecycle: an 80 ms release
delay, weld removal, wheel-driven clearance/navigation, measured-frame final
approach, compatibility and acceptance evaluation, fixed-weld commit, and a
short connected hold. Active pan-face roll is aligned through its articulated
joint before capture. The graph and event table therefore show four physical
`6 → 5 → 6` transitions on a successful run. Completion requires the same
exact final chain as the scripted demo.

The CLI allocates a 270-second simulation budget, nominally 67.5 wall-clock
seconds at 4×. A time-limit stop alone does not establish successful completion;
check the scenario result, committed connections, and final topology. Playback
speed leaves the physics timestep unchanged, and the native viewer retains
the final scene until Stop or close. Actual throughput can be lower than the
requested factor on a compute- or render-limited machine.

The authored controller includes bounded approach recovery. If an approach
has less than 5 mm of axial room, lateral error above the larger of 12 mm or
twice the latch distance, and no 1 mm position-error improvement for four
seconds, it returns under wheel control to the final authored staging waypoint.
It then retries the measured-frame approach, with at most four retries per
action and the original 180 s action deadline. Capture retains the same 6 mm
latch distance and compatibility checks. The physical regression checks the
four replacements and stable final hold without allowing runtime root pose,
twist, or wrench writes. The online planner has separate generated-route
validation; see [online planning](planning.md).

The 2019 paper specifies the endpoint topologies and connector replacements,
not an end-to-end hardware trajectory for this Driver-to-Snake task. ModSim's
collision-clearance corridors and feedback tuning are deterministic authored
example data. They use the published differential-drive/unicycle control model
as a basis, but this remains a physics realization rather than autonomous
planning or a replay of measured robot motion. Tire/skid contact, motor effort,
support geometry, magnetic capture, and the post-capture ideal weld retain the
provisional limitations described for the two-module physical demo.

## Reproducible SMORES-EP workflows

The commands in this section are the complete reference for the committed
`examples/robot_packs/smores_ep` pack. Run them from the repository root after
installing the package with its `mujoco` extra. Studio is included by default.
The examples use `modsim-robotics`; an
unactivated source checkout can use `uv run --no-sync modsim-robotics` or
`.venv/bin/modsim-robotics` instead.

### Inspect and validate

First inspect the aggregate pack contents:

```bash
modsim-robotics pack inspect examples/robot_packs/smores_ep
```

The report should identify pack `smores_ep` at version `0.1.0` and report one
module type, one connector type, two capabilities, one model-view recipe, and
one backend mapping. For machine-readable output, append `--output json`.

Run authoring validation and then the stricter simulation-readiness profile:

```bash
modsim-robotics pack validate examples/robot_packs/smores_ep
modsim-robotics pack validate \
  examples/robot_packs/smores_ep \
  --profile simulation
```

Both commands should report zero errors. Authoring validation permits certain
incomplete fields as warnings; simulation validation promotes required runtime
metadata and mapping gaps to errors. Neither command launches MuJoCo. Append
`--output json` when the result will be consumed by another tool.

Confirm that MuJoCo is installed and registered before launching a runtime:

```bash
modsim-robotics backends
```

### Two modules: dock

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo dock \
  --fixed-connector pan \
  --moving-connector pan \
  --model-view smores_topology \
  --connector-gap 0.02 \
  --approach 0.03 \
  --duration 4.0 \
  --dt 0.002 \
  --no-gravity
```

The graph begins with two isolated nodes. After the moving module reaches the
fixed module, one edge appears and the event table contains, in order:

```text
DockCandidateDetected
DockCommitted
AssemblyMerged
```

The final state has two modules, one assembly, one active connection, and one
successful dock. No undock event is expected. Replace both `pan` arguments with
`bottom`, `left`, or `right` to exercise the other same-face pairs.

### Two modules: dock and undock

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo dock_undock \
  --fixed-connector pan \
  --moving-connector pan \
  --model-view smores_topology \
  --connector-gap 0.02 \
  --approach 0.03 \
  --retract 0.03 \
  --duration 6.0 \
  --dt 0.002 \
  --no-gravity
```

The graph follows `0 → 1 → 0` edges. In addition to the docking events above,
the event table records `UndockCommitted` and `AssemblySplit`; the moving
module then retracts so the released bodies visibly separate. The final state
has two modules, two assemblies, no active connection, one successful dock,
and one successful undock.

### Two modules: physical differential-drive dock and undock

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo smores_diff_drive_dock_undock \
  --model-view smores_topology
```

Unlike the preceding scripted demonstration, this path enables gravity and the
ground by default and moves through the left/right wheel joints. The graph still
follows `0 → 1 → 0` edges, while the native viewer shows tire contact, a physical
approach, the held connection, release, and reverse separation. Expected final
metrics are one successful dock, one successful undock, zero failures, two
assemblies, and no active connection. Keep `--dt` at or below 0.005 s.

For a fully non-GUI version of the scripted lifecycle (not the wheel-driven
physics controller), run:

```bash
modsim-robotics run examples/robot_packs/smores_ep \
  --backend mujoco \
  --fixed-connector pan \
  --moving-connector pan \
  --connector-gap 0.02 \
  --approach 0.03 \
  --duration 1.5 \
  --dt 0.002 \
  --undock-at 1.0 \
  --retract 0.03
```

### Seven modules: Driver to Snake

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo smores_driver_to_snake \
  --model-view smores_topology \
  --duration 14.0 \
  --dt 0.002 \
  --connector-gap 0.02 \
  --approach 0.03 \
  --no-gravity
```

Do not add `--ground`; this scripted staging demonstration requires both
gravity and the ground plane to remain disabled. It starts with seven graph
nodes, six connections, and one assembly. Four replacements each remove one
edge and commit another, producing four visible `6 → 5 → 6` transitions:

| Action | Undock | Dock |
|---:|---|---|
| 1 | `module_1/bottom ↔ module_2/pan` | `module_1/pan ↔ module_3/bottom` |
| 2 | `module_7/pan ↔ module_5/bottom` | `module_7/bottom ↔ module_6/pan` |
| 3 | `module_2/right ↔ module_4/left` | `module_2/pan ↔ module_4/bottom` |
| 4 | `module_5/left ↔ module_4/right` | `module_5/bottom ↔ module_4/pan` |

The final topology is:

```text
module_1 — module_3 — module_2 — module_4 — module_5 — module_6 — module_7
```

Expected final metrics are seven modules, six active connections, one
assembly, ten successful docks (six initial connections plus four
replacements), four successful undocks, and zero dock or undock failures. This
is deterministic execution of a predefined plan, not autonomous planning or
SMORES joint/wheel locomotion.

### Viewer and display behavior

The selected MuJoCo or Isaac backend opens its native viewer alongside the Qt
Runtime Inspector, backed by one authoritative runtime. Add `--no-viewer` to
hide the native window; Qt still requires a display or Xvfb. Isaac retains its
dedicated process in this mode. Use the documented
`modsim-robotics run` command for a completely non-GUI process. On macOS, the runtime
launcher automatically selects `mjpython` for a MuJoCo viewer child.

## What happens during a connector-pair run

The runtime owner loads and simulation-validates the pack, creates exactly two
module instances, and stages the selected connectors using frames measured
from the loaded backend. It then drives the second module along the selected
approach axis. Only the selected pair is eligible for the scripted dock and
release.

A successful docking run produces:

```text
DockCandidateDetected
DockCommitted
AssemblyMerged
```

An optional release adds:

```text
UndockCommitted
AssemblySplit
```

The graph edge appears only after `DockCommitted`; candidate and failure events
never become edges. The graph layout belongs to the renderer, so node positions
do not jump when the physical modules move or an edge is added. Clicking a node
or edge selects it by stable runtime ID. Selection survives ordinary updates
and is cleared when a selected connection disappears.

## Appearance

The Inspector shares Studio's ModSim Light, ModSim Dark, and ModSim Midnight
brand release 5.0 production themes, outlined wordmark, application icon, and
toolbar glyphs. The shared loading background uses the supplied theme-matched
robot cover artwork filling the panel. Live status controls blend over its
lower portion through a soft fade, without an additional overlay logo.
Use the **Theme** picker in the header; see [Studio appearance](studio.md#appearance-and-workspace) for
preference storage and behavior across separate processes. Colors apply to
the controls, event table, topology graph, and lattice presentation, including
backgrounds, grids, and labels. Switching themes preserves selection, pan/zoom,
projection, label visibility, event history, and playback state. It repaints
the latest immutable presentation without sending a runtime command or
restarting the simulation. The native MuJoCo viewer uses its own appearance.

The Inspector preserves the system body-font size and uses proportional point
sizes for headings and status text. It uses the shared
[window-sizing policy](studio.md#startup-and-loading-feedback): a new window
fits within 88% of the usable screen width and 86% of its height, accounting
for its contents and font metrics. Subsequent launches restore the last normal
size and position, constrained to the available monitor; maximized state is
not restored. Geometry preferences remain local to the desktop application.
The runtime workspace
scrolls while the header, status, and **Stop** control remain outside that
scrolling area. The active graph, planner, and tab determine workspace sizing.
Event and planner table row heights follow font metrics and are refreshed on
font or style changes; frame updates retain those sizing metrics.

On Linux, the Inspector and Builder share the desktop identity
`io.github.modlab_upenn.ModSim` and the registered ModSim dock icon. Identity and
per-user desktop registration are configured before the splash or main window
is created. Activating the shared application launcher opens the blank Builder
using the Python environment of the most recent GUI launch. Open a pack and
use **Runtime** there, or launch a standalone Inspector with an explicit pack
selector through the commands above. See
[Linux dock and application launcher](studio.md#linux-dock-and-application-launcher)
for file locations and registration-failure behavior.

Windows configures the shared process AppUserModelID before `QApplication` is
constructed. Qt also supplies runtime application icons on Windows and macOS;
persistent Windows launcher branding and macOS Finder/Launchpad branding require
native packaging. See [Windows and macOS application identity](studio.md#windows-and-macos-application-identity)
for the current scope and platform-validation limits. SVG wordmarks and toolbar
icons support high-DPI displays; the loading artwork remains a 1920×1080 raster
source, scaled to physical display pixels.

The launcher shows the shared ModSim cover splash before importing the
plotting workspace. Normal startup keeps it visible for at least three seconds
from first display, including the approximately 1.1-second intro wait and window
initialization. Slow initialization counts toward that minimum. Clicking the
splash leaves it open; closing it cancels startup, and startup failure closes it
immediately. See [Startup and loading feedback](studio.md#startup-and-loading-feedback)
for the progress animation and timing behavior.

A standalone Inspector starts its runtime when the main window is first
shown. An embedded Inspector is created without automatic start and begins
only after Studio's **Start simulation** action has passed its checks. Its
workspace then shows a themed loading panel until
the presenter accepts and displays its first valid runtime frame. The panel
shows four startup milestones:

1. **Prepare runtime execution**
2. **Load and validate Robot Pack**
3. **Initialize simulation backend**
4. **Receive first simulation state**

Actual worker or process status callbacks advance these steps. The first
accepted frame completes the sequence and replaces the loading panel with the
normal tabs. This runtime-readiness stage has no minimum display time; the
three-second minimum belongs to the earlier branding splash. The progress bar remains
indeterminate because initialization does not report a measurable percentage.
The header and **Stop** control remain available during initialization. Stopping,
failed initialization, or a run ending before its first frame stops the animation
and displays the corresponding stopped or failed state. This feedback preserves
execution ownership, frame validation, and event ordering.

## Process, thread, and data boundary

The Qt thread never reads a live `WorldState`, `RuntimeSession`, or simulator
object. Runtime execution follows the selected backend:

| Backend | Runtime owner |
| --- | --- |
| Mock | A worker thread in the Qt process. |
| MuJoCo | A dedicated child with the native viewer, or a worker thread when that viewer is disabled. |
| Isaac Sim | A dedicated child using **Isaac Sim Python**, whether or not the native viewer is enabled. |

An execution owner loads the pack, creates the backend, steps the scenario and
physics, processes docking, generates model views, and shuts down its backend.
Isaac's host additionally owns the native application on its main thread and
injects its configured adapter into `RuntimeInspectorRunner`. The runner owns
the session and adapter. The launcher stages only ModSim core and the Isaac
backend into the external interpreter's import path; Studio's Qt environment
is not copied into NVIDIA's environment.

For worker-thread runs, completion is published only after the native thread
has joined, including deferred worker deletion. The controller retries that
join without blocking the GUI; running-state and Stop/close checks use the
same cleanup boundary. Qt's earlier `finished` signal alone does not establish
that teardown has ended; see [Qt's thread lifecycle documentation](https://doc.qt.io/qtforpython-6/PySide6/QtCore/QThread.html).

Child processes exchange protocol-version-4 messages through stdin/stdout.
Isaac's Kit and Python diagnostics are redirected to stderr before startup,
leaving stdout exclusively for protocol records. On macOS MuJoCo's viewer
child uses the `mjpython` installed beside the active environment's Python,
because its Cocoa viewer must own that process's main thread. Users do not
need to launch or synchronize a second command.

Every execution path publishes only frozen frames containing:

- an immutable `ModuleTopologyGraphView` or `CubicLatticeView`;
- a `DockingMetrics` snapshot;
- a contiguous, lossless event delta; and
- immutable scenario status.

The Qt-free presenter accumulates event deltas, rejects regressing model-view
source stamps, owns selection and renderer controls, and supplies
renderer-ready 2-D geometry. It keeps a stable logical topology layout or
projects measured lattice poses through the active fixed/orbit camera. The Qt
window batches already-received frame bursts before asking the presenter for
one paintable result; the presenter consumes every frame's event delta before
projecting the newest accepted state. PyQtGraph and Qt remain in
`modsim_robotics_studio`; neither is imported by the core package. The companion process
does not create a second `RuntimeSession`; the semantic view, events, and native
3D image always describe the same simulation.

Pause requests from the Inspector and, for MuJoCo, **Space** presses from its
native viewer converge on one playback state owned by the runtime. At a pause boundary,
the owner publishes the exact frozen frame before acknowledging the new state.
The worker-thread and Isaac headless-child paths follow the same step-boundary
and acknowledgement contract. The Isaac host keeps Kit's timeline stopped;
ModSim's explicit PhysX calls own the simulation clock.

## Window lifetime and logging

The scenario is paced to the requested wall-clock real-time factor while both
windows are open. The factor is fixed for one launch and applies equally to the
native-viewer process and execution without a native viewer. Pausing freezes simulated
time while the windows continue servicing input; resuming resets the pacing
origin. Interactive hosts stop stepping when the scenario reports completion or
failure, or when the configured simulated duration ends. The final state remains
visible for inspection. A persistent header banner distinguishes **Target reached ·
Simulation complete**, **Simulation failed**, **Simulation stopped**, and **Time
limit reached**. An online planner reaching its time limit without completion is
explicitly labelled **Target not reached**. A finished companion process is not
treated as proof that a goal succeeded. The native viewer switches its playback
overlay to **FINISHED**, and the Inspector disables Pause/Resume for the frozen
result. Camera navigation, legends, graph selection, and the Event log still work.
Closing the standalone Runtime Inspector, or closing Studio with an embedded
Inspector, requests a cooperative shutdown and closes the native viewer.
Closing the native viewer first ends the simulation while leaving the last
complete semantic view and event log visible in the Inspector. Switching
between Studio's Robot Pack and Runtime workspaces does not start a second
runtime or stop the active one.
The **Stop** control follows the same cooperative shutdown path and remains
available while playback is paused. The banner shows **Stopping simulation…**
during cleanup, then **Simulation stopped** while the final semantic view and
event log remain available. MuJoCo's passive-viewer close requests are asynchronous;
the host waits for threads created by the viewer launch to exit before releasing
the backend and sending its final completion message. This prevents interpreter
and GLFW teardown from racing a still-active render thread. Pre-existing threads,
including the control reader and macOS UI thread, are not joined by this step.

The Qt process is the only writer that initializes and truncates the Studio
session log. Diagnostics from the native-viewer child are captured and mirrored
into that log, preventing two processes from racing to rewrite the same file.
Expected user actions such as closing the native viewer are recorded as normal
shutdown, while startup, protocol, backend, or display failures appear inline
in the embedded Inspector or in the standalone window's error dialog. The
session log retains the full local traceback or child diagnostic.

## Current boundary

The Runtime Inspector window shows ModSim semantics, not the backend's 3D
geometry, contacts, or forces. The selected engine's separately launched
native companion provides the 3D physics view. On macOS the MuJoCo companion must run under
`mjpython`; ModSim resolves and launches it automatically. If it is unavailable,
the launch fails with an installation-oriented message instead of a raw Cocoa
or GLFW traceback. If only the MuJoCo native window is unavailable, leave
**Native 3D viewer** unchecked in Studio, or use `--no-viewer` for a standalone
launch; the Qt semantic window still needs a display or Xvfb. For Isaac Sim,
disabling the native viewer also retains its dedicated external process.

The inspector has topology and cubic-lattice renderers, one event table, a
generic scripted scenario engine with small connector-pair plan builders,
five- and twelve-module kinematic M-Blocks routes, a two-module one-plane
M-Blocks momentum controller, an eleven-action twelve-module physical M-Blocks
line sequence, matched reference/physical twelve-module staircase routes, one
packaged seven-module SMORES plan, one physical SMORES
differential-drive controller, synchronized Pause/Resume control, and a Stop
control, plus the experimental online SMORES planner and its Planning workspace.
General scenes, arbitrary-configuration planning, continuous
magnetic fields, a three-plane M-Blocks carrier, interactive/manual joint
controls, position/velocity backend command modes, metric plots,
docking-lifecycle panels, and further model-view renderers remain later
increments. Studio's Runtime workspace can return to setup and launch a new
run after the previous execution has ended; it does not reset a live backend
in place.

Runtime Inspector launches use the same per-session, truncated Studio log
described in `studio.md`. Worker or child startup, validation, backend,
presentation, protocol, and shutdown failures are logged with tracebacks or
captured native diagnostics.
