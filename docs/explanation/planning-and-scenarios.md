---
title: Planning, controllers, and scenarios
sidebar_label: Planning and scenarios
---

ModSim separates a requested configuration, a plan for reaching it, the
controller that attempts each action, and the measured result. This separation
lets the same connector lifecycle support a deterministic visual example,
wheel-driven assembly, or a momentum-driven cube pivot without treating a
planned edge as an existing physical connection.

The [architecture overview](index.md) shows the full dependency direction.
`modsim_robotics.planning` contains simulator-independent inputs, algorithms,
and immutable observations. `modsim_robotics.runtime` owns execution against
`RuntimeSession`. Simulator adapters integrate mechanics, and Studio displays
the resulting state and planner intent through separate payloads.

## A common scenario boundary

The Inspector's `RuntimeScenario` protocol requires `status` and `step()`.
A step advances a configured scenario and returns canonical events.
`RuntimePlanningScenario` adds `planning_snapshot` for scenarios exposing
generated intent. `RuntimeInspectorRunner` selects an implementation from
`RuntimeDemo`, constructs its scene and session, and publishes its status.
Controllers and planners therefore share the same execution host without
requiring Qt or a viewer in their implementation.

Studio exposes these existing entries through **Runtime → Demonstration**.
Changing that selection loads its scene and physics defaults; users can then
edit runtime settings, validate, and start the embedded Inspector. Backend
changes preserve those edits. The form selects existing demonstrations rather
than authoring an arbitrary `SceneSpec` or defining a new planner. A new
general scene or control loop still belongs in Python experiment code, as
described in [Write a runtime experiment](../how-to/write-runtime-experiment.md).

Two plan families serve different geometries:

```mermaid
classDiagram
  direction TB
  class AssemblyGoal {
    +nodes
    +edges
    +validate_tree()
  }
  class AssemblyPlan {
    +assignments
    +actions
    +releases
  }
  class AssemblyAction {
    +moving
    +parent
    +dependencies
  }
  class OnlineAssemblyScenario {
    +AssemblyPlan plan
    +step()
    +planning_snapshot
  }
  class RuntimeSession {
    +step(dt_s)
    +set_joint_commands(commands)
    +request_dock(a, b)
  }
  class LatticeState {
    +blocks
    +cells
  }
  class LatticeGoal {
    +cells
    +pitch_m
  }
  class LatticePlan {
    +anchor
    +actions
  }
  class OnlineLatticeScenario {
    +LatticePlan plan
    +step()
    +planning_snapshot
  }
  AssemblyPlan "1" --> "1" AssemblyGoal : goal
  AssemblyPlan "1" o-- "0..*" AssemblyAction : actions
  OnlineAssemblyScenario "1" --> "1" AssemblyPlan : executes
  OnlineAssemblyScenario "1" --> "1" RuntimeSession : commands and steps
  LatticePlan "1" --> "1" LatticeState : initial
  LatticePlan "1" --> "1" LatticeGoal : goal
  OnlineLatticeScenario "1" --> "1" LatticePlan : executes
  OnlineLatticeScenario "1" --> "1" RuntimeSession : commands and steps
```

The arrows represent held plan/session references. The plans contain immutable
values; mutable execution progress belongs to the scenario. A RobotPack defines
what connectors and joints mean. Goals and plans are scenario inputs rather
than new fields silently added to that format.

## Scripted and physical execution families

The runtime has several reference executors. Their names describe which layer
supplies motion, not interchangeable levels of physical fidelity:

| Runtime source and principal types | Execution responsibility |
| --- | --- |
| `reconfiguration.py`: `ReconfigurationPlan`, `ReconfigurationAction`, `ScriptedReconfigurationScenario` | Stage an authored initial topology and execute ordered connection replacements with controlled approach/release motion. Includes the two-cube `dock` and `dock_undock` demos and the scripted SMORES reference. |
| `physics_docking.py`: `DifferentialDriveDockingScenario` | Drive a two-module SMORES approach, dock, hold, release, and retract using joint efforts and measured feedback. |
| `physical_reconfiguration.py`: `DifferentialDriveReconfigurationScenario`, `PhysicalDockController`, `PhysicalActionRoute` | Execute an authored SMORES route using wheel control, articulated-joint holding, and target-relative waypoints. |
| `differential_drive.py`: `DifferentialDriveGeometry`, `VelocityEffortController`, `PositionEffortController` | Convert desired planar motion and joint feedback into bounded efforts; report assembly wheel-allocation lateral residuals. |
| `kinematic_pivot.py`: `KinematicPivotScenario`, `KinematicPivotRoute` | Move a detached assembly along an authored rigid arc and commit its landing connection through the normal lifecycle. |
| `momentum_pivot.py`: `MomentumPivotScenario`, `MomentumPivotConfig`, `MomentumPivotTelemetry` | Execute one physical face-to-hinge-to-face pivot through flywheel spin-up, braking, measured rotation, and capture. |
| `momentum_sequence.py`: `MomentumPivotSequencePlan`, `MomentumPivotSequenceScenario` | Compose authored single-cube physical pivots without taking over rigid-body motion. |
| `coordinated_pivot.py`: `CoordinatedPivotPlan`, `CoordinatedKinematicPivotScenario`, `CoordinatedMomentumPivotScenario` | Release/capture every required face of a moving slab; support cyclic face topology and several acting flywheels. |
| `online_planning.py`: `OnlineAssemblyScenario` | Schedule generated SMORES actions, plan routes, merge commands, and recover from bounded navigation/capture failures. |
| `mblocks_lattice.py`, `mblocks_online_planning.py`: `OnlineLatticeScenario` and lattice observation/compilation functions | Translate between measured cubes, discrete moves, physical controllers, and settled-state verification. |

Kinematic executors may write root poses along prescribed paths. Their purpose
is a deterministic geometric and semantic reference. Physical wheel and
momentum executors limit root staging to initialization, then use joint efforts
and ordinary connector requests. MuJoCo supplies contact, gravity, inertia,
reaction torque, and constraints. Running a kinematic executor on MuJoCo does
not turn its prescribed motion into an actuator-driven controller.

`demo_configs/` contains shipped Python presets for SMORES Driver-to-Snake,
two-module docking, M-Blocks five-module pivots, twelve-module lines, and
mat-to-staircase transformations. `examples/scenarios/` provides executable
entry scripts. Robot assets remain external RobotPacks. In particular, the
staircase preset feeds the same coordinated topology/route to its kinematic
and physical executors; it is an authored demonstration, not an online planner.

`RuntimeDemo` currently exposes 16 names. The five SMORES-specific names select
wheel docking, scripted/physical Driver-to-Snake, online assembly, or online
Driver-to-Snake. M-Blocks names select five-module kinematic pivots, a momentum
pivot, kinematic/physical twelve-module line and staircase references, or
small/large/elbow online lattice runs. The two remaining names are the generic
two-cube docking examples. `demos.py` is the authoritative name list;
`inspector_runner.py` resolves presets and validates their backend, timestep,
ground, gravity, and connector requirements.

### Authored connector-approach recovery

The authored physical Driver-to-Snake controller can retry a stalled final
approach through its existing last staging waypoint. Recovery requires less
than 5 mm of axial room, lateral error above the larger of 12 mm or twice the
latch distance, and four seconds without 1 mm of position-error improvement.
Wheel feedback reacquires the waypoint and approaches again, with at most four
recoveries per action inside the original 180 s action deadline. The 6 mm
capture gate, measured compatibility checks, effort limits, and ordinary
connection lifecycle remain in force. This recovery belongs to the authored
controller; the online executor retains its own generated-route recovery.

## SMORES assignment, routes, and feedback

`planning/models.py` defines `AssemblyGoal`, `AssemblyPlan`, `Assignment`,
`AssemblyAction`, and `PlanningSnapshot`. Goals require a connected tree,
unique connector use, and supported planar mating orientations.
`planning/assembly.py` implements the following decomposition:

```mermaid
flowchart TD
  A[Goal tree and measured module poses] --> B[Choose graph centroid and physical root]
  B --> C[Unfold targets from connector geometry]
  C --> D[Assign modules or validate fixed mapping]
  D --> E{Existing connections?}
  E -->|No| F[Fresh-assembly depth and face groups]
  E -->|Yes| M{Single-module execution?}
  M -->|No| K[Preserve correct components and build leaf-inward dependencies]
  M -->|Yes| N[Release movable trains and schedule parent-first]
  F --> L[Bounded space-time routes and reservations]
  K --> L
  N --> L
  L --> G[Wheel feedback and connector requests]
  G --> H{Measured committed goal reached?}
  H -->|Yes| I[Complete]
  H -->|Recoverable drift or stall| L
  H -->|Bound or connection failure| J[Failed with diagnostics]
```

`tree_root()` uses a tree centroid based on branch counts. Without a supplied
mapping, the physical root is nearest the average XY module location, and
`minimum_assignment()` uses deterministic Hungarian assignment to minimize
straight-line distance. It does not optimize obstacle-aware travel time.
`plan_assembly()` unfolds target poses. Fresh, unconnected assembly retains
depth barriers and root-face groups from the parallel assembly algorithm.
Connected starts begin with a supplied module correspondence. Default
component-preserving mode retains correct bonds, builds each moving component
from its required children, and attaches that component toward the goal root;
independent branches may run concurrently. The online Driver-to-Snake preset
selects single-module mode: it releases movable trains, minimizes non-root
assignment travel when all movable bonds are released, and attaches parent-first.
Batches follow these graph dependencies. These policies are ModSim extensions;
they do not implement general initial-to-goal graph correspondence search.

`planning/routing.py` performs bounded space-time search over translation,
rolling turns, pivots, and waits. `Footprint`, `Obstacle`, and `Reservation`
represent oriented rectangles and predicted assembly occupancy.
`swept_clear()` checks intermediate motion, not just endpoints. Search defaults
bound expansions and time slots; failure means no route was found within those
bounds, rather than proving that no route exists.

`OnlineAssemblyScenario` keeps assignment fixed during route recovery.
Its `_schedule()` checks dependencies and reservations at a planning cadence;
`_advance()` tracks motion and capture; `_submit_commands()` merges active
control with holding/braking commands. The scenario then calls the session's
physics step once. Planner search runs synchronously in that owner, so physics
does not race an observation during a search, although costly searches can
slow wall-clock playback.

For a moving train, the controller follows its drive-centre waypoint using
measured heading correction and one cosine attenuation of forward speed.
Runtime clearance uses the same axle-centred interpolation as route sweeping.
A nearby waypoint is consumed only when the following leg is clear from the
current measured pose, preventing an early turn across an obstacle.

Receiving targets are recomputed from measured connector frames. Tracking or
alignment stalls can trigger wheel-driven retreat and replanning. Recovery
routes can enable `allow_existing_overlap_escape`, which defaults to false.
It budgets conservative footprint overlap separately at each motion leg's
departure: an existing overlap may remain or shrink, even beyond the ordinary
6 mm face-release exception, with at most 0.5 mm numerical slack. An obstacle clear at departure
has zero allowance. The next-waypoint and measured-motion guards apply the
same recovery rule; timed reservations retain their clearance checks. This
allows a robot to leave conservative padding without enlarging all route
margins. Recovery attempts and action times are finite. Losing a preserved or completed bond,
refusing a required release, or finishing with the wrong committed topology
produces failure. The final mating corridor treats the intended receiving
module differently from other obstacles so legitimate close-packed docking
can occur; footprint and dynamics approximations still limit route guarantees.

A free future participant may receive a wheel-driven parking route to clear
an approach. That execution records its requesting action in `clearing_for`.
While the participant moves aside, the requester brakes its entire component.
Only one relocator may belong to a requester, and ownership checks cover every
member of active components. Progress-stall timing pauses during this wait;
the 180 s total action bound still applies. Completion, retry, and failure
release ownership. Clearance never uses a hidden root pose or velocity write.

## M-Blocks geometric planning and measured execution

`planning/mblocks/models.py` describes a connected planar lattice of 2–32
cubes, an unlabelled shape goal in an assembly-relative frame, and identity-
preserving quarter/half-turn actions. `geometry.py` checks admissibility,
stationary-remainder connectivity, boundary order, and swept-cell clearance.
`planner.py` constructs a common line, including its P3 removal queue, and
reverses the target's line construction to generate shape-to-shape moves.
`LatticePlanningError` reports unsupported geometry or exhausted bounds.

The geometric result is a proposed discrete route. `OnlineLatticeScenario`
must observe and execute each move before advancing that route:

```mermaid
sequenceDiagram
  participant O as OnlineLatticeScenario
  participant W as WorldState
  participant P as Lattice planner
  participant C as Coordinated momentum controller
  participant S as RuntimeSession
  O->>W: Observe settled cells and face topology
  O->>P: Plan or bounded recovery from observation
  P-->>O: LatticePivot sequence
  O->>O: make_pivot_plan() resolves real connectors
  O->>C: create_from_existing(session, compiled plan)
  loop Until capture, timeout, or actuator failure
    O->>C: step()
    C->>S: Efforts, connector requests and physics step
    S->>W: Ingest measurements and committed events
  end
  O->>W: Verify settling, cells, orientations and all faces
  alt Observed move matches expectation
    O->>O: Commit discrete progress and select next move
  else Valid settled deviation
    O->>P: Cooperative bounded recovery search
  else Invalid landing or exhausted bounds
    O->>S: Clear joint commands and retain diagnostics
  end
```

`mblocks_lattice.observe_lattice()` measures the assembly-relative frame from
the anchor. `make_pivot_plan()` compiles geometric action identities into actual
face/hinge connector pairs. The coordinated momentum controller releases
incident faces, uses a transient hinge and bounded flywheel efforts, and
captures landing faces after physical settling and exact expected-lattice
observation within the existing 3 mm position and 5 degree full-quaternion
orientation bounds, together with a stricter 0.75 degree canonical-yaw gate.
Semantic acceptance, the 1 mm face-gap gate, and the measured pivot-angle check
still apply. Other committed faces must remain
correct. There is no root pose, twist, or wrench correction after initialization
in this physical path.

Bounded landing motor feedback corrects canonical yaw and, while outside the
3 mm valid position region, the angular root-position error about the measured
hinge. Once inside that region it stops pursuing an exact centre that may be
unreachable on the actual hinge circle. Integral anti-windup removes history
opposing the current correction and avoids further accumulation into torque
saturation. Outside the 0.75 degree yaw gate, stalled fine correction uses
1,000 RPM feedback and at most two motor/brake impulses. The 20,000 RPM speed
ceiling, 0.03 N m motor and 2.6 N m brake limits,
and goal-observation bounds remain unchanged.

After capture, the scenario waits for settling and verifies observed cells,
orientation, and exact face adjacency. A valid deviation may invoke cooperative
BFS recovery, yielding every 20 expansions, with a 4,000-expansion bound and at
most three replans. Physics and cancellation can proceed between batches.
Off-lattice observation, missing captures, topology mismatch, speed ceilings,
or timeouts terminate explicitly. The physical integration currently requires
the supplied 50 mm pack and one actuation plane; its settling feedback is a
simulation control extension, not a hardware-calibrated magnetic model.
The anchor defines observation coordinates while remaining physically movable.
Arbitrary 3D goals, prescribed final ID-to-cell assignments, simultaneous group
moves, and general orientation-constrained shape goals are outside this online
planar implementation.

## Results, limits, and extension points

The focused physical tests exercise four-block and six-block line-forming
presets, requiring 8 and 21 generated pivots respectively. They verify measured
goal cells, final face topology without a transient hinge, bounded effort, and
the absence of runtime root control. The elbow reversal and broader clusters
remain experimental: geometric plans can exist while physical capture or
actuator limits prevent completion.

Both seven-module SMORES online benchmarks completed under Isaac's
measured-contact tire law through the real Studio host/protocol. Assembly
finished at 120.926 simulated seconds with six new attachments and no replans.
Driver-to-Snake finished at 96.730 simulated seconds with no replans, six
releases, and six new attachments under its single-module schedule. Each run
reached its exact six-edge goal in one seven-module assembly without
docking/undocking failures or source-file changes. Train tracking and crowded
approaches still have finite recovery bounds; these measured integrations do
not establish completion for arbitrary layouts. A successful geometric search
alone does not establish physical completion.

`PlanningSnapshot` and `LatticePlanningSnapshot` carry decisions, action
histories, plan revisions, and measured diagnostics. They remain separate from
canonical events and generated live edges. Inspector frames require matching
sample/time/topology stamps, and the current transport protocol is version 4.
Planning time is `planning_time_s`; M-Blocks flywheel speed and pivot angle are
`flywheel_angular_velocity_rad_s` and `pivot_angle_rad`. Canonical models and
serialization use these SI fields. Deprecated read-only Python properties can
still expose milliseconds, RPM, and degrees for older readers. The protocol
reader can normalize declared version-3 telemetry before strict validation;
its version-4 writer emits canonical fields.

Inspector text, axis ticks, tooltips, and action times use the selected display
profile. Lattice coordinates stay in cells; paths and interaction geometry stay
canonical. Free-form decision/detail strings retain their explicit units.
See [units and orientation](units-and-orientation.md), [model views](model-views.md),
and [Studio and Inspector](studio-and-inspector.md) for display ownership.

Add a planner by defining immutable goals/results, keeping geometric search
independent of adapters, and implementing an executor that owns session
commands and stepping. Validate a requested action through the existing
[docking lifecycle](docking-lifecycle.md), report bounded failures, and test
measured success conditions. Add presets and runner validation deliberately;
a new enum name alone does not supply execution behavior. The remaining
runtime modules provide sessions, metrics, pacing, inspection frames, protocol,
and host selection rather than additional planning algorithms. Continue with
[backend boundaries](backends.md) or the [Python API](../reference/python-api.mdx)
when tracing how an action reaches simulator mechanics.
