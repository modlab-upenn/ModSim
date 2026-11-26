# Online planar planning

ModSim provides an experimental SMORES-EP online planner with two demonstrations.
Both can be configured in Studio's **Runtime** workspace or launched through
the standalone Inspector CLI.

## Launch from Studio

Open the supplied SMORES-EP pack in Studio:

```bash
modsim-robotics studio examples/robot_packs/smores_ep
```

Switch to **Runtime**, choose **MuJoCo** or **Isaac Sim** as **Backend**, and select the
`smores_ep` **Module type** and **SMORES Topology** (`smores_topology`)
**Model view**. Choose one of these **Demonstration** entries:

| Studio demonstration | CLI identifier | Simulation budget |
| --- | --- | --- |
| **Smores online assembly** | `smores_online_assembly` | 360 s |
| **Smores online driver to snake** | `smores_online_driver_to_snake` | 360 s |

Selecting the demonstration applies gravity, ground, a 0.05 m initial height,
and a 0.002 s timestep. Leave connector and approach/release overrides at the
preset values; these demos own their multi-module staging and routes. For Isaac,
set **Isaac Sim Python** to the executable in its separate environment, or use
the `MODSIM_ISAACSIM_PYTHON` default. Enable **Native 3D viewer** when the selected
engine's companion is wanted. Click
**Validate runtime**, then **Start simulation**; confirm **Save and start** if
there are pack edits to persist.

The embedded Inspector exposes **Runtime state**, **Planning**, and **Event
log**. **Pause**/**Resume** and **Stop** control the same simulation as the
native viewer. Use **Stop** or close a companion holding the final scene before
**Back to setup**. A new launch creates a fresh run; launch settings do not
become pack data. See [the Studio workflow](studio.md#author-and-run-in-one-window).

The SMORES assets must be supplied separately from the installed Python
package. These examples use the repository copy, but an exported or locally
installed compatible pack works with the same packaged demonstration configs.

## Standalone and headless launch

For repeatable terminal launches:

```bash
modsim-robotics runtime examples/robot_packs/smores_ep --demo smores_online_assembly
modsim-robotics runtime examples/robot_packs/smores_ep --demo smores_online_driver_to_snake
```

Both use MuJoCo by default. To run the same feedback planner with Isaac:

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend isaacsim --demo smores_online_assembly \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend isaacsim --demo smores_online_driver_to_snake \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python
```

Use `--no-viewer` for the Qt Inspector without its native companion. Isaac still
runs in the separate interpreter. For the existing MuJoCo headless checkout
script with an optional final JSON frame:

```bash
python examples/scenarios/smores_online_planning.py --snapshot /tmp/planning-frame.json
```

The script also accepts `--demo smores_online_driver_to_snake` and `--duration`.
It exits unsuccessfully when the planner fails or the budget expires before
completion. With either physics backend selected in Studio, these presets and CLI defaults
enable gravity and ground, set a 0.05 m initial height, and use a 0.002 s step
and a 360 s simulation budget. `--speed` changes display pacing,
not physics or the controller. Programmatic `RuntimeInspectorConfig` callers
must specify the physical settings explicitly. Shared controller configuration
ships in `modsim_robotics.demo_configs`; built-in runtime demos do not need a
source checkout. The `examples/scenarios/smores_online_planning.py` headless
entry point above is a checkout script and uses the repository's SMORES pack.

These are experimental planning demonstrations, not validated hardware motion
plans. Their terminal status and decision log report blocked routes, contact
alignment stalls, lost connections, and exhausted recovery attempts. Reaching
the display duration alone is not evidence of a completed assembly.

## Isaac wheel and contact model

The two online identifiers explicitly select the temporary `smores_ep` contact
profile in the Isaac host. URDF supplies the original visuals, links, joints,
and inertials. The profile adds 40 mm tire cylinders, a rear skid, and face
contact proxies in the generated USD stage. Faces contact other faces while
being filtered from tire, skid, and floor contacts. Imported visual meshes do
not become collision shapes. Source Robot Pack files remain unchanged, and
other scripted/passive demonstrations keep the ordinary URDF loading path.

Native PhysX materials remain isotropic: ground `1.0`, tires `0.05`, skid
`0.08`, and faces `0.35`, combined multiplicatively. Low native tire friction
permits lateral scrub. A separate provisional longitudinal slip law supplies
rolling grip; this is not native anisotropic material support or a direct
copy of MuJoCo's anisotropic tire-pair model.

After a completed solver step, the private tire law reads actual wheel-ground
normal-contact buffers, forms the normal-load-weighted contact point, and
computes its velocity from world COM velocity plus `omega × lever_arm`.
Longitudinal force opposes the measured slip with gain `20 N/(m/s)` and is
limited to `0.95 × measured normal load`. Together with native friction, its
longitudinal bound is at most `1.0 × normal load`. The force acts on the wheel
at that contact point, naturally producing wheel reaction torque. No extra
traction is applied before the first completed step or when contact count or
positive normal load is absent. This dissipative model uses no root wrench,
pose write, or velocity write.

Normal-contact data is private to the tire law; public contact-force and
constraint-force snapshot capabilities remain false. These are provisional
simulation parameters rather than identified hardware tire data.
Passive angular armature and viscous friction regularize the small wheel and
pan/tilt inertias; no implicit position/velocity drive is enabled.

The same online controller submits bounded `effort` batches to either engine:
up to 0.04 N·m for each drive wheel and 0.1 N·m for pan/tilt. Isaac writes native
articulation actuation-force channels and reads them back as
`JointState.effort`; this is applied actuator effort, not a measured joint
reaction or connector load. After initial staging, motion comes from joint
efforts, gravity, contacts, and constraints. The online path never replaces
feedback execution with root-pose writes or external root wrenches.

The separately authored `smores_diff_drive_dock_undock` and
`smores_physical_driver_to_snake` presets now use capability checks instead of
engine-name guards. Their authored physical execution under Isaac Sim remains
unverified; the existing contact-profile validation covers the online presets.

## Algorithm and provenance

The fresh-assembly path implements root selection, planar unfolding,
distance-based assignment, and depth-group scheduling from Liu, Lin, Kim, and Yim,
[Parallel Self-Assembly with SMORES-EP (ICRA 2020)](https://www.modlabupenn.org/wp-content/uploads/2022/03/liu_smores_assembly_2020.pdf).
The [expanded journal paper](https://arxiv.org/pdf/2104.00800.pdf) supplies the
branch-count root criterion and the reconfiguration parallelization in §6.4.
The seven-module assembly goal and initial poses reproduce its Task 1 topology
and Table 1. Runtime geometry comes from measured pack connector frames, so
physical target poses and costs need not match the paper's ideal 80 mm cubes.

The graph root is a tree centroid: no connector branch contains more than half
the modules. The physical root is closest to the average XY location. With that
pair fixed, a deterministic Hungarian solver minimizes total straight-line
assignment distance. This cost does not include obstacles, controller dynamics,
or execution duration. Ties have deterministic ID/order resolution.

For fresh, unconnected assembly, actions at the same tree depth are candidates
for concurrent execution. The root's left/right face group precedes its
pan/bottom group. Earlier groups must commit and settle before dependent groups
start. Paper TOP maps to pack `pan`.
Tree goals, unique connector use, a bijective fixed mapping, and distinct
unfolded target locations are checked before execution. Moving wheel-face
attachments requiring a helping module are explicitly rejected.

Connected starts begin with an explicit module-to-goal correspondence. The planner
computes releases and preserves already-correct bonds, then contracts those
preserved components for scheduling. A component receives its required leaf
components before moving toward its own parent. An attachment waits only for
the child attachments that build its moving component; independent branches
can progress concurrently. This leaf-inward order avoids attaching an
incomplete train to the root while its remaining participant still needs an
approach corridor. Dependencies and batches are derived from connector graphs,
without benchmark module IDs or authored routes.

The online Driver-to-Snake preset selects single-module execution: it releases
movable trains, reassigns non-root modules by minimum travel when all movable
bonds are released, and schedules their attachments parent-first. The default
component-preserving mode retains the leaf-inward dependency order above.

This connected-start scheduling is a ModSim policy, separate from the fresh
assembly's depth barriers. Driver-to-Snake starts from the existing benchmark's
explicit correspondence; its single-module mode may minimize non-root travel
after release. It does **not** implement the 2019 paper's general initial-to-goal
graph correspondence search. The original scripted and authored
physical demos remain separate references.

All planner code is an original implementation in this repository. No external
research code, planner framework, or GUI dependency was added.

The five implementation stages map to these components:

| Stage | Implementation |
| --- | --- |
| Goal and observation models | `modsim_robotics.planning.models`: immutable, serializable planner inputs and snapshots |
| Assembly algorithm | `modsim_robotics.planning.assembly`: root choice, Hungarian assignment, fresh-assembly depth groups, connected-component dependencies, releases |
| Navigation and concurrency | `modsim_robotics.planning.routing`: bounded route search, swept footprints, timed reservations |
| Feedback execution | `modsim_robotics.runtime.online_planning`: scheduling, wheel control, capture, backoff, replanning |
| SMORES integration | Two runtime demos, headless runner, and the Inspector's Planning tab; connected-train execution remains experimental |

## Ownership and execution

`modsim_robotics.planning` contains immutable goals, assignments, actions, observations,
the assignment algorithm, and the route search. It imports neither Studio nor
MuJoCo. A goal is scenario input; it is not a Robot Pack schema extension.

`OnlineAssemblyScenario` owns scheduling and feedback. It reads measured poses
from `WorldState`, computes scoped efforts with `PhysicalDockController`, merges
them with braking/holding commands, and steps `RuntimeSession` exactly once.
Initialization is the only stage that can write root poses. Docking and release
always use the session lifecycle and backend confirmation. A completed plan
must match the requested committed connector topology.

Routes are generated by bounded space-time search over forward/reverse motion,
rolling turns, single-module pivots, and waits. Collision checks sweep the
rectangular footprint of every member of a moving assembly. Turns account for
the imported root-to-axle offset. Moving trains use an approximate assembly
drive center and rolling turns. Both the footprint profile and contact model
are provisional; this is not a dynamics feasibility or collision-freedom proof.

Reservations predict the remaining motion of active actions and hold their
terminal occupancy. Runtime motion also checks measured clearance ahead using
the same axle-centred interpolation and pivot offset as route collision checks;
it does not replace a turning train's arc with linear root translation. Before
consuming a nearby waypoint, the executor also checks the following leg from
the current measured pose, so a broad waypoint tolerance cannot trigger an
unsafe early turn. The final mating corridor excludes the intended receiving
module and removes the extra navigation padding so legitimate close-packed
docking is possible; other modules remain obstacles. Fresh routes retain the
existing face-release exception: at most 6 mm of conservative footprint overlap
at departure may be retained within a 0.5 mm numerical slack allowance;
clear obstacles receive no overlap allowance.
`plan_route(..., allow_existing_overlap_escape=False)` keeps that default.
Recovery after a failed attempt enables this flag: a motion primitive may
retain pre-existing conservative overlap of any depth, using that primitive's
departure pose plus the same 0.5 mm slack as its overlap budget. The terminal leg uses its
own departure pose too. Each member/obstacle pair that was clear at departure
still has zero overlap allowance, and reservations retain their ordinary
clearance checks. This permits escape from conservative padding without
globally enlarging the safety margin or growing an existing overlap beyond
that bounded numerical allowance. The next-leg guard uses recovery attempts, and measured lookahead
enables the same rule during recovery or wheel-driven retreat.

A free future participant blocking an approach can be given an explicit
clearance relocation before its docking dependencies are ready.
That relocation has an explicit requesting action (`clearing_for`). The
requester's entire moving component brakes while its participant moves aside;
the controller does not hold only the reference module. A requester can own
one relocation at a time, and active-motion ownership checks include every
component member. Completion, retry, and failure release clearance ownership.
Waiting for an owned relocation pauses the requester's progress-stall timer,
while its overall 180 s action deadline remains in force.

Train navigation follows drive-centre waypoints with measured heading feedback.
Forward speed receives one heading-error cosine attenuation; train yaw uses
the controller's bounded heading correction, which can command opposing wheel
directions when needed. This remains a feedback controller approximation, not
a convergence guarantee.

Routing/scheduling runs at a separate cadence from effort control. Search has
finite expansion and horizon bounds. Planning currently executes synchronously
in the simulation owner; physics does not advance during a search, so a result
cannot race a newer world sample. Costly searches can lower wall-clock speed.
Frames include sample, topology, and plan revisions for future asynchronous use.

The executor tracks progress, recomputes receiving connector targets, and
replans after target drift, tracking/alignment stalls, or rejected captures.
Failed approaches back away under wheel control before generating another route;
this recovery is visible as a `retreating` interval and a decision-log entry.
Recovery attempts and action execution time are bounded. Assignment stays fixed
during route recovery. Unexpected loss of a committed connection stops the plan
with a failure instead of silently treating the goal as achieved.

## Runtime Inspector

Online demos expose three Inspector tabs. **Runtime state** places live and
target topology side by side using the same node-and-edge renderer and stable
logical layout. Both use current assembly colors; target edges are dashed while
needed and green when committed. Planned edges never become live graph edges.

**Planning** contains:

- measured XY module outlines, heading indicators, and recent movement trails;
- dashed goal poses, generated routes, and footprint samples along those routes;
- per-action dependency batches, current phases, dependencies, and waiting reasons;
- an **Action history** chart: one row per docking action, with colored segments
  showing time spent in each state using simulation timestamps;
- connector position, axis, and relative-velocity diagnostics for a selected action;
- plan revision, peak planning-cycle time, accumulated travel, replanning count,
  and action diagnostics.

**Event log** contains separate tables for canonical simulation events and planner
decisions. Both remain available when the run ends.

The history chart zooms and pans only along time. Module rows keep their height
and can be scrolled vertically without hiding the time axis. Hover a segment for
its state, start/end times, and duration. **Follow time** keeps the whole run in
view; manual time navigation turns it off so incoming updates preserve the chosen
range. **Fit all** restores the full time range. The divider above the chart
resizes it independently of the workspace. Every graphical view has a collapsible
legend; hovering its legend control provides the same explanation.

Paths and goal poses can be hidden independently. Theme switching and manual
camera ranges are preserved. Pause/Resume/Stop control the same authoritative
simulation as the MuJoCo window. Planner intent is an optional immutable field
in `RuntimeInspectorFrame`, separate from generated world views and canonical
events. IPC protocol version 4 carries the extended frame with canonical
`planning_time_s` timing; parent and companion must use the same installation.
The record decoder can import version-3 records and convert legacy telemetry
to SI. That import path does not negotiate live compatibility between mixed
software versions. Studio formats readouts and physical plot axes using the
shared display-unit profile while retaining canonical coordinates.

Interactive runs stop advancing on a terminal scenario result. **Target reached ·
Simulation complete** appears only after the planner reports completion. Failures,
manual stops, and a time limit reached before completion have distinct banners.
The Inspector and native viewer retain the frozen final result for inspection;
completion disables Pause/Resume. Stop remains available while the native
viewer holds execution resources, and releases those resources so Studio can
return to setup. The direct `RuntimeInspectorRunner.step()`
API still permits additional steps for physical hold/validation experiments.

## Validation and limits

The maintained focused tests check the published assignment and parallel groups,
Hungarian costs against exhaustive small assignments, topology/helper validation,
fixed-mapping reconfiguration, swept assembly collisions, timed reservations,
bounded search failure, physical single and parallel docking without root writes,
recovery after an injected backend capture rejection, coherent world-sample stamps,
frame serialization, and the native planning widget across all three themes.

Run them with the relevant optional dependencies installed:

```bash
pytest tests/test_planning.py tests/test_online_planning.py \
  tests/test_runtime_planning_widgets.py
```

The current Isaac measured-contact tire model has passed instrumented wheel
forward/turn checks and genuine two-module online docking, without root control
after initialization. The seven-module online assembly completed through the
real Studio host/protocol at 120.926 simulated seconds with no replans. All
six new goal actions committed, ending with the exact six goal bonds in one
seven-module assembly, zero docking/undocking failures, and unchanged source
pack files.

The current-model Isaac online Driver-to-Snake integration completed through
the real Studio host/protocol at 96.730 simulated seconds with no replans. Its
single-module policy released all six initial bonds, reassigned non-root modules
for minimum travel, and completed six new goal attachments. The final state had
the exact six assigned snake connections in one seven-module assembly. The run
recorded twelve successful docks including its six initial bonds, six successful
releases, zero docking/undocking failures, and unchanged source pack files. This
validates the supplied benchmark under the tested model; it does not guarantee
completion for arbitrary scenes, solver versions, or hardware.

The separate authored MuJoCo `smores_physical_driver_to_snake` preset uses
fixed routes and four connector replacements. Its measured-frame approach now
has bounded staging recovery: when axial run-in is exhausted and lateral error
stalls, wheel control returns to the action's final authored staging waypoint
before approaching again. It permits at most four retries per action within
the existing 180 s action deadline. The original physical regression checks
completion within the 270 s display budget, exact connector topology and event
order, bounded wheel control, and a stable final hold. These authored-route
checks are separate from the generated-route Isaac results above.

Train tracking and crowded clearance still operate within finite recovery and
time bounds. Search failure reports its bounds and is not a mathematical proof
that the task is impossible. Helper lifting, loop closure, arbitrary 3D goals,
general 2019 graph correspondence,
perception/SLAM, arbitrary scene-obstacle import, and hardware execution remain
outside this implementation.
