---
title: Runtime Inspector
sidebar_label: Runtime Inspector
---

The Runtime Inspector displays immutable samples from one authoritative ModSim
runtime. It renders generated model views, canonical events, scenario status,
and optional planner intent. The native simulator companion renders the same
session's mechanical scene in a separate window.

The Inspector is embedded in Studio's Runtime page and is also available as a
standalone Qt window. Studio adds saved projects, run configurations, and script
editing; the standalone window accepts an explicit launch request. See the
[Studio workspace reference](studio-workspace.md) for project persistence.

## Launch and demonstration selection

Use [Run a Robot Pack](../how-to/run-robot-pack.md) for launch steps. The
`modsim-robotics runtime PACK` command and `modsim-robotics run --gui PACK` open
the Inspector; the fully headless `run` command has its own scene defaults.
The Qt window needs a desktop display even when the native viewer is disabled.

Demonstration recipes and platform prerequisites belong in their own guides:

| Platform or workflow | Reference |
| --- | --- |
| Generic compatible connector pair | [Run a Robot Pack](../how-to/run-robot-pack.md) |
| Online SMORES planning | [Run SMORES online](../how-to/run-smores-online.md) |
| M-Blocks scenarios | [Run M-Blocks](../how-to/run-mblocks.md) |
| FreeSN | [FreeSN robot model](robot-models/freesn.md) |
| M-Blocks | [M-Blocks robot model](robot-models/mblocks.md) |
| SMORES-EP | [SMORES robot model](robot-models/smores.md) |

The backend is an explicit choice. MuJoCo is the launch default; unsupported
backend/demo combinations produce readiness errors rather than silently
selecting a different engine. Mock supplies supported kinematic execution,
not contact dynamics. Physical demonstrations require the capabilities and
platform data declared by their scenario.

Studio initially uses **Dock undock** with a six-second budget, except when
association of a compatible FreeSN pack selects its platform preset. The
standalone CLI's default is `dock`. Restoring a saved run keeps
its literal backend, demonstration, view, and tuning. Changing Backend preserves
scenario tuning; changing Demonstration reapplies its preset defaults.

FreeSN built-ins construct heterogeneous scenes and use automatic module
selection. A custom project script can also provide a heterogeneous scene.
A generic ambiguous pack instead needs an explicit module choice. These cases
must not be collapsed into the same single-module fallback.

## Launch settings

`RuntimeInspectorConfig` is an immutable, canonical-SI request. The GUI presents
compatible display units without changing that request's physical meaning.
Connector choices are module-local IDs, not runtime instance IDs.

| Setting | Meaning |
| --- | --- |
| Backend | Registered execution engine, independent of pack lookup. |
| Demonstration / project script | Scenario builder selected for the launch. A script takes execution precedence over the fallback demo field. |
| Module type | Explicit type for applicable scenes, or automatic scene/pack resolution. |
| Model view | Runtime-enabled recipe ID; automatic uses the applicable preset/default resolution. |
| Duration | Simulation-time budget in seconds. Completion or failure can stop stepping earlier. |
| Timestep | Fixed physics/semantic step duration in seconds; scenario limits still apply. |
| Playback speed | Requested wall-clock real-time factor; it does not change the fixed timestep. |
| UI publish frequency | Wall-clock refresh limit for Inspector frames, independent of stepping correctness. |
| Native 3D viewer | Whether the selected engine's separate companion window is wanted. |
| Gravity / ground / initial height | World setup for the selected scenario. |
| Connector pair / gap / orientation | Pair-scene launch geometry where that scenario accepts overrides. |
| Approach / release / retraction | Pair-scene motion and release settings where applicable. |

Scenario-owned scenes can reject pair-scene overrides. Optional values remain
automatic rather than being coerced to zero. Studio retains unavailable recipe,
module, and connector IDs in a restored form so the user can correct them.

The companion defaults to enabled for MuJoCo and Isaac Sim and disabled for
Mock. An explicit viewer request on a backend without one is rejected.
Disabling Isaac's viewer does not move execution into the Qt interpreter.

## Readiness and start

Runtime readiness checks the launch values, declared backend capabilities,
scenario/pack prerequisites, connector selection where applicable, and the
selected generated-view recipe. Supported view types are
`module_topology_graph`, `cubic_lattice`, and `spherical_attachment`.
A headless core session does not itself require an Inspector view.

The check resolves factory availability for in-process backends. For Isaac it
resolves the dedicated Python executable; FreeSN also checks discovery of the
optional native constraint-feedback bridge. Missing interpreter and bridge
requirements are reported separately. Native library loading and actual SDK
startup remain execution-time boundaries.

Readiness does not step physics, import a project script, or prove that an engine
will compile mechanical assets or finish a controller's goal. Script preflight
checks its local path and general launch/world requirements using a
representative recipe world; the script's actual scene is built after Start.

Studio repeats readiness on Start, confirms dirty authored pack data for saving,
then reloads the saved pack before allocating the runtime. An invalid saved
pack or failed save leaves setup visible. Unsaved named-run form edits can be
used for a launch without automatically persisting that named configuration.

The embedded Inspector starts only after its live page is selected. The
standalone window similarly waits until it is shown. A loading panel reports
startup stages until the first accepted frame; that frame reveals the live
workspace. Indeterminate progress is not a simulation completion percentage.

## Execution ownership

The GUI thread never reads a live `WorldState`, backend, or `RuntimeSession`.
The selected execution owner loads the pack, builds the scene/scenario, owns
stepping and docking, generates frames, and shuts down its backend.

| Backend/display choice | Execution owner |
| --- | --- |
| Mock, without a native viewer | Worker thread in the Qt process. |
| MuJoCo, native viewer disabled | Worker thread in the Qt process. |
| MuJoCo, native viewer enabled | Dedicated child process owning the passive viewer. |
| Isaac Sim, either viewer setting | Dedicated child in the selected Isaac Python environment. |

The worker or child creates one runner/session. Its native image and semantic
frames describe that session; the companion is not a second simulation. An
Isaac host owns its application on the child main thread and injects its
configured adapter into the shared runner. The child stages core/backend imports
without copying Qt or Studio into the SDK environment.

MuJoCo's macOS companion uses the `mjpython` beside the active environment's
Python so its native UI can own the process main thread. Failure to locate the
required launcher is an actionable startup error. The user does not need to
start or synchronize a second command manually.

Qt worker completion is published only after the native thread has joined,
including deferred cleanup. A preliminary `QThread.finished` notification alone
is not permission to destroy its owner. Process controllers likewise retain
execution ownership until the child has exited and cleanup has completed.

## Frames, events, and protocol

A `RuntimeInspectorFrame` contains a frozen generated view, docking metrics,
scenario status, a contiguous event delta, and optional planning data. Its view
can be topology, cubic lattice, or spherical attachments. Source stamps identify
the pack, sampled world time, and relevant sample/revision counters.

The current child transport is newline-framed strict JSON with the
`MODSIM_RUNTIME/4 ` prefix and protocol version 4. Hello/initialize, status,
frame, playback acknowledgement, error, and finished messages carry data rather
than simulator objects. Commands request pause state or stopping.

Protocol version 4 carries canonical-SI quantities and continuous surface
attachments/realizations. The decoder also upgrades supported legacy version-3
records before strict validation; that compatibility does not permit arbitrary
mixed schema versions. GUI and child should use the same installed ModSim
version. Malformed framing, invalid JSON, unsupported versions, inconsistent
frames, and event-sequence errors are reported rather than silently ignored.

Isaac redirects Kit/Python diagnostics to stderr before startup, keeping stdout
for protocol records. Child stderr is captured separately and mirrored into the
Qt session log. Process-boundary validation is the same whether or not a native
window is enabled.

The Qt-free presenter accumulates canonical event deltas, detects gaps or
conflicting repeated sequence numbers, and rejects regressing source samples.
It owns logical layout, selection, and renderer controls. Qt batches an
already-received burst of frames, merges every event delta, then projects the
latest accepted geometry once. Rendering coalescing never discards canonical
events to keep up with the GUI.

The Event log is a read-only table with sequence, time, event kind, and detail.
Typed overload quantities use force, torque, or length display units as
appropriate. Raw event/protocol data remains canonical; arbitrary diagnostic
prose is not rewritten through unit-name substitution.

## Generated-view renderers

All renderer controls affect presentation only. Selection, camera movement,
projection, layers, labels, and legends do not edit Robot Pack YAML, the backend,
or `WorldState`. See [Model views](../explanation/model-views.md) for the
separation between authored recipes and generated results.
Selecting a module exposes measured world XYZ and fixed-axis RPY readouts;
the underlying orientation remains a quaternion.

### Module topology

Nodes represent modules and committed edges represent connections. Layout is
logical and stable while physical poses change; it is not a map of measured
positions. Disconnected modules remain visible and parallel connections have
distinct paths. Clicking a node or edge selects its stable runtime ID.

Edge details show endpoint connectors and state. A point-to-surface connection
also exposes its realization and continuous attachment: local normal, angular
coordinates/spin, seat gap, and magnet height when present. Surface endpoints
are not given invented lattice face names.

Assembly colors are categorical and shared with target/lattice views. The
finite palette can repeat for larger populations; labels and topology still
identify membership. Colors adjust their ink for the active theme.

### Cubic lattice

The lattice view is a measured-pose diagnostic projection. Solid cubes use
measured lattice-space poses; dashed ghost cells show nearest integer cells.
Tethers expose measured-to-snap displacement. Position/orientation tolerance
warnings and occupancy conflicts are diagnostic state, not corrections applied
to the simulation.

Projection choices are Isometric, XY, XZ, and YZ. Z layer can show all layers or
one occupied integer layer. Snap cells and Local axes control overlays; Fit
restores the visible range. Connections whose endpoint is hidden follow the
layer filter. The Labels control affects module/cell labels while global axis
labels and conflict diagnostics remain available.

Left-drag pans, right-drag orbits, and the wheel zooms. Orbiting from a fixed
projection enters the isometric/orbit view; selecting a fixed projection resets
that camera. Pitch is bounded before the poles. Target-lattice camera controls
follow the live projection without moving canonical modules.

### Spherical attachments

The spherical renderer shows a selected node and surface through projected
hemispheres. The FreeSN shell recipe supplies a 42-vertex, 80-triangle grid;
those discrete cells identify directions without quantizing the continuous
attachment normal or spin.

Node, surface, and attachment choices retain valid selections across updates.
The view exposes occupancy, active connection IDs, realization, local normal,
spin, seat gap, and reference counts supplied by the generated result. Selecting
an attachment selects its canonical connection for details. Compact layouts
reduce grid-label density while retaining geometry and selected attachment
information.

The drawing is in the surface connector's frame. It is not a reconstruction of
world robot positions, magnetic fields, or unreported forces. No synthetic robot
pose is introduced merely to place an attachment marker.

## Planning and target intent

Scenarios that publish planning data add live/target views and a Planning tab.
A target topology shares live node positions, using distinct pending/reached
edge styles. A target lattice shows requested cells in its declared frame.
Target intent never adds connections or poses to canonical live state.

SMORES planning displays measured XY footprints, goals, routes, action status,
and decision records. M-Blocks planning uses lattice moves, pivot/clearance
overlays, and actuator telemetry. Planner-specific controls and prerequisites
are described in the platform guides linked above.

Action history is a state-duration chart: segment width measures simulated
time in an action state. It is not a motion or sensor plot. Follow time fits
elapsed history; manual time navigation disables following, and Fit all restores
the time range. A separate row scrollbar handles longer action lists. Hover
and legend controls explain colors and line styles.

## Pause and playback

Pause requests are applied at a simulation-step boundary. The owner publishes
the exact frozen sample before acknowledging the new playback state. Pausing
stops physics, world time, scenario logic, connector lifecycle processing, and
canonical event generation; windows still handle cameras, selection, and close.

Resume establishes a new wall-clock pacing epoch, so paused time does not cause
a burst of catch-up steps. Playback speed changes pacing, not the timestep or
number of physics steps required to reach a simulation time. Lowering publish
frequency reduces presentation work without skipping physics or event deltas.

The Inspector Pause/Resume button controls every supported execution path.
Space in the MuJoCo native window reaches the same authoritative state. Its
built-in viewer-owned Run/Pause menu is not used because ModSim owns stepping.
Native overlays are feature-detected; absence of an overlay does not remove
the synchronized playback controls. Isaac uses the Inspector's button and keeps
Kit's timeline stopped while ModSim explicitly advances PhysX.

## Execution lifetime

Only one embedded run owns resources at a time. Completion, scenario failure,
or exhaustion of the configured simulation duration stops stepping. Persistent
banners distinguish completion, failure, explicit stopping, and time limit;
a planner reaching its budget without its goal is labelled Target not reached.
A clean child exit is not by itself evidence of a completed goal.

With a native viewer enabled, a host can hold its finished scene for inspection
until Stop or native-window closure. The Inspector retains its final view and
events after the execution owner exits. Selection, camera, legend, and event
inspection remain available while Pause/Resume is disabled for a final result.

Stop requests cooperative shutdown and remains usable while paused. Closing
the native companion ends execution but leaves the last semantic result in the
Inspector. Closing the standalone Inspector, closing its Studio project, or
closing Studio must release the active execution owner before destruction.
If cleanup has not finished, the owner stays alive and the close/reset can be
retried instead of deleting a live worker.

The MuJoCo host waits for viewer-created threads before releasing physics and
sending completion; unrelated pre-existing threads are not joined as viewer
resources. Child controllers use bounded termination escalation if cooperative
shutdown does not complete. Backend cleanup belongs to the runtime owner,
including startup failures.

Back to setup becomes available after execution releases its resources. A
completed scene still held by a native companion must first be stopped. A new
launch creates a new runner/session; the GUI does not reset a live backend in
place. Switching Studio pages does not start another simulation or implicitly
stop the current one.

## Units, appearance, and diagnostics

Studio's Display units and the standalone header's Display units chooser share
the selected home's `units.toml` profile. Pose, event, planning, and typed load
readouts convert at the display boundary. Quaternion order, canonical SI,
lattice cell indices, projection coordinates, and simulation state are unchanged.
Theme/unit changes preserve selection, camera state, event history, and playback.

The Qt interface uses the shared Midnight, Dark, and Light themes and respects
the system body font. Content scrolls within bounded window sizes. Native
simulator rendering and controls are separate from these preferences.

Startup/protocol/backend failures are shown in the embedded readiness/live
area or standalone error dialog, with full diagnostics in the local session log.
The Qt process is the sole session-log initializer/writer; workers and child
stderr feed it rather than truncating competing log files. Log location and
persistence ownership are detailed in the
[Studio reference](studio-workspace.md#session-logging-and-package-boundary).
