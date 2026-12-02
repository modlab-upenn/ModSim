---
title: SMORES-EP model and online planner
sidebar_label: SMORES-EP
---

The `smores_ep` example combines an imported mechanical model, connector
semantics, generated topology, and effort-driven planar assembly. The pack is
separate data; the named demonstration configurations ship with ModSim.
For the Studio procedure, see [Run SMORES online planning](../../how-to/run-smores-online.md).
This page defines the algorithm, execution boundary, and contact approximation.

## Research basis and supported goals

The fresh-assembly algorithm follows root selection, planar unfolding,
distance-based assignment, and depth-group scheduling from Liu, Lin, Kim, and
Yim, [*Parallel Self-Assembly with SMORES-EP*, ICRA 2020](https://www.modlabupenn.org/wp-content/uploads/2022/03/liu_smores_assembly_2020.pdf).
The [expanded journal paper](https://arxiv.org/pdf/2104.00800.pdf) supplies the
branch-count root criterion and reconfiguration parallelization in §6.4.
The seven-module assembly goal and initial poses follow its Task 1 topology
and Table 1. Geometry is computed from measured pack connector frames;
physical target poses and costs can differ from the paper's ideal 80 mm cubes.
The planner and controller are original ModSim implementations.

Goals are immutable scenario input, separate from the RobotPack schema.
They require a tree, unique connector use, a bijective module mapping, and
distinct unfolded target positions. Paper TOP maps to the pack's `pan` face.
Wheel-face attachments that need a helping module are rejected. Helper lifting,
loop closure, arbitrary 3D goals, perception/SLAM, scene-obstacle import, and
hardware execution are outside this implementation.

## Assignment and scheduling

For fresh assembly, the graph root is a tree centroid: no branch at its
connectors contains more than half the modules. The physical root is the module
closest to the mean measured XY position. With that pair fixed, a deterministic
Hungarian solver minimizes total straight-line assignment distance. This cost
does not account for obstacles, dynamics, or execution duration; ties resolve
by stable ID/order rules.

Actions at the same tree depth may execute concurrently. The root's left/right
face group precedes its pan/bottom group. Earlier groups must commit and settle
before dependent groups start.

Connected starts use an explicit module-to-goal correspondence. The planner
computes releases, preserves already-correct bonds, and contracts preserved
components for scheduling. In the default component-preserving mode, a moving
component receives its child components before attaching toward its parent.
This leaf-inward order avoids joining an incomplete train to the root while a
remaining participant still needs an approach corridor. Independent branches
can progress concurrently; dependencies come from connector graphs.

`smores_online_driver_to_snake` instead selects single-module execution. It
releases movable trains, reassigns non-root modules for minimum travel after
the movable bonds are released, and schedules new attachments parent-first.
This is a ModSim connected-start policy, separate from fresh-assembly depth
barriers. It does not implement the general initial-to-goal graph
correspondence search described in the 2019 work.

## Ownership and data flow

| Component | Responsibility |
| --- | --- |
| `modsim_robotics.planning.models` | Immutable, serializable goals, assignments, actions, observations, and snapshots |
| `modsim_robotics.planning.assembly` | Root selection, assignment, depth groups, component dependencies, and releases |
| `modsim_robotics.planning.routing` | Bounded route search, swept footprints, and timed reservations |
| `modsim_robotics.runtime.online_planning.OnlineAssemblyScenario` | Scheduling, effort control, capture, retreat, and replanning |
| `PhysicalDockController` | Measured connector approach and bounded joint efforts |
| `RuntimeSession` | Physics stepping, canonical state, and confirmed docking/undocking lifecycle |

The planning package imports neither Studio nor a physics engine.
`OnlineAssemblyScenario` reads measured poses from `WorldState`, merges scoped
controller efforts with braking/holding commands, and steps its session once
per simulation tick. Only initialization may stage root poses. Later movement
comes from joint effort, gravity, contact, and constraints. Docking and release
use the [session lifecycle](../docking-semantics.md); a plan completes only
when its requested connector topology is committed.

Planning/search and effort control have separate cadences. Search runs
synchronously in the simulation owner, with finite expansion and horizon
bounds; physics pauses during a search, so a result cannot race a newer world
sample. Expensive searches can reduce wall-clock speed. Snapshots carry sample,
topology, and plan revisions.

## Route geometry and recovery

Routes use bounded space-time search over forward/reverse motion, rolling
turns, single-module pivots, and waits. Collision checks sweep the rectangular
footprint of every moving assembly member. Turns include the imported
root-to-axle offset; trains use an approximate assembly drive centre and
rolling turns. This is a geometric/controller approximation, not a proof of
dynamics feasibility or collision freedom.

Reservations predict active actions' remaining motion and hold terminal
occupancy. Measured lookahead uses the same axle-centred interpolation and
pivot offset as search. Before accepting a nearby waypoint, the executor
checks the following leg from its current measured pose, preventing a broad
waypoint tolerance from starting a turn too early. The final mating corridor
excludes the intended receiver and removes navigation padding; all other
modules remain obstacles.

The overlap rules are deliberately local:

| Context | Allowed conservative-footprint overlap |
| --- | --- |
| Fresh route | At most 6 mm of existing departure overlap, plus 0.5 mm numerical slack |
| Recovery with `allow_existing_overlap_escape=True` | Existing overlap at each primitive's own departure pose, plus the same 0.5 mm slack |
| Pair clear at departure | No overlap allowance |
| Reservation checks | Ordinary clearance rules remain active |

The terminal leg uses its own departure pose. Recovery permits escape from
existing conservative padding without increasing an overlap beyond its local
budget. Next-leg checks use this rule during recovery attempts; measured
lookahead also uses it during wheel-driven retreat.

A free participant blocking an approach may receive an explicit parking route
before its own docking dependencies are ready. That relocation records a
requesting action (`clearing_for`). The requester's entire moving component
brakes until the relocation finishes. Each requester owns at most one
relocation; active-motion ownership includes every component member. Completion,
retry, and failure release ownership. Clearance waits pause progress-stall
detection, while the overall **180 s action deadline** remains active.

Train navigation follows drive-centre waypoints with measured heading feedback.
Forward speed receives one cosine attenuation for heading error. Bounded yaw
correction may command opposite wheel directions. The executor recomputes
receiver targets and replans after target drift, tracking/alignment stalls, or
rejected capture. Failed approaches retreat under wheel control before a new
route; assignment remains fixed during recovery. Retry counts and execution
time are bounded. Losing a committed connection fails the plan.

## Isaac Sim contact and actuation model

Only `smores_online_assembly` and `smores_online_driver_to_snake` select the
temporary SMORES contact profile in the Isaac host. It retains imported URDF
visuals, links, joints, and inertials, and creates tire cylinders of **40 mm
radius**, a rear skid, and face proxies in the generated USD stage. Faces
collide with other faces and are filtered from tires, skid, and floor.
Visual meshes do not become collision shapes. Source pack files are unchanged;
other presets use the ordinary URDF loading path.

Native PhysX friction is isotropic and combined multiplicatively:

| Surface | Native coefficient |
| --- | ---: |
| Ground | 1.0 |
| Tire | 0.05 |
| Skid | 0.08 |
| Face | 0.35 |

Low native tire friction permits lateral scrub. A separate longitudinal slip
law supplies rolling grip; it is neither native anisotropic material support
nor a copy of MuJoCo's tire-pair model. After a completed solver step, it reads
actual wheel-ground normal contacts and uses their load-weighted contact point.
Point velocity is the world centre-of-mass velocity plus `omega × lever_arm`.
The opposing slip force has gain **20 N/(m/s)** and is capped at **0.95 × normal
load**. Including native friction, the longitudinal bound is at most **1.0 ×
normal load**. It acts on the wheel at the contact point, producing reaction
torque. There is no added traction before a completed step or without a
positive measured contact load, and no root steering force or state write.

Contact buffers are private to this tire law; public contact-force and
constraint-force snapshots remain unsupported for this profile. Angular
armature and viscous friction regularize the drivetrain. No implicit engine
position/velocity drive is enabled.

The shared online controller sends bounded effort batches to either engine:
**0.04 N·m per drive wheel** and **0.1 N·m for pan/tilt**. Isaac's
`JointState.effort` is native articulation actuation-force readback, not a joint
reaction or connector load. Tire and drivetrain parameters are provisional
simulation parameters, not identified hardware data.

## Demonstration scope and result interpretation

| Preset | Motion policy | Reference result |
| --- | --- | --- |
| `smores_online_assembly` | Generated routes and fresh-assembly schedule | Seven modules, six new goal bonds, one assembly |
| `smores_online_driver_to_snake` | Generated routes, single-module release/reassignment | Six releases, six new snake bonds, one assembly |
| `smores_driver_to_snake` | Scripted whole-assembly root motion | Semantic/visual reference |
| `smores_physical_driver_to_snake` | Authored wheel-driven routes and four replacements | Separate physical controller |

Recorded real-Isaac runs through the Studio host/protocol completed the two
online seven-module presets at **120.926 s** and **96.730 s** respectively, with
zero replans and no docking/undocking failures. The connected-start run counted
twelve successful docks including its six initial bonds and six successful
releases. Both ended at the exact assigned six-bond topology with unchanged
source assets. Instrumented forward/turn tests and genuine two-module docking
exercise the same contact model. These are simulator observations for the
supplied benchmarks, not guarantees for arbitrary layouts, solver versions,
or hardware.

The authored `smores_diff_drive_dock_undock` and
`smores_physical_driver_to_snake` presets use backend capability checks.
Their authored physical execution under Isaac is unverified by the online
contact-profile results. The separate MuJoCo authored-route regression checks
completion inside a 270 s budget, exact connector/event order, bounded wheel
control, and stable final hold. Its final approach can return to the last
authored staging waypoint after axial run-in and lateral-error stall, with
at most four retries per action inside the same 180 s deadline.

The Inspector keeps planned intent separate from measured topology and
[canonical events](../runtime-inspector.md). **Target reached · Simulation
complete** requires planner completion and the exact committed goal. Failure,
manual stop, and time-budget exhaustion are distinct outcomes. Search failure
reports a finite bound; it does not prove the task impossible. Connected-train
tracking and crowded clearance remain experimental within those limits.
