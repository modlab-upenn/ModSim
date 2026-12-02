---
title: M-Blocks model and planning
sidebar_label: M-Blocks
---

The `mblocks_3d` RobotPack combines a supplied Fusion 360 export with
paper-derived cube geometry and connector semantics. It supports generated
lattice views, authored kinematic routes, flywheel-driven pivots, and online
planar reconfiguration. The implemented actuator operates in one plane;
the pack is not a hardware-validated full three-axis M-Blocks model.
See [Run M-Blocks demonstrations](../../how-to/run-mblocks.md) for Studio setup.

## Research and asset provenance

The mechanical reference is Romanishin, Gilpin, Claici, and Rus,
[*3D M-Blocks: Self-reconfiguring Robots Capable of Locomotion via Pivoting in
Three Dimensions*, ICRA 2015](https://doi.org/10.1109/ICRA.2015.7139450).
The discrete model follows Sung, Bern, Romanishin, and Rus,
[*Reconfiguration Planning for Pivoting Cube Modular Robots*, ICRA 2015](https://doi.org/10.1109/ICRA.2015.7139451).
The larger line demonstration is motivated by Romanishin et al.,
[*Decentralized Control for 3D M-Blocks for Path Following, Line Formation,
and Light Gradient Aggregation*, IROS 2019](https://doi.org/10.1109/IROS40897.2019.8967810).
That publication does not supply an exact replayable line-formation trace;
ModSim's authored line and staircase routes are original demonstrations,
not reproduced experiments or decentralized planning results.

The published module is a nominal **50 mm cube**. It pivots by 90° or 180°
about shared edges. Passive permanent magnets create face bonds and temporary
edge hinges. An internal flywheel supplies reaction torque; the physical 3D
mechanism changes its carrier among three orthogonal planes. ModSim currently
models a fixed local **+Y flywheel axis**.

The asset export's source ROS package has no usable redistribution-license
declaration. Pack metadata records redistribution as pending; possession of
the repository copy does not establish permission to redistribute those assets.

## Pack and mechanical model

The repository example is `examples/robot_packs/mblocks_3d`. Like other
[RobotPacks](../robot-pack-format.md), it separates mechanical assets from
connector/control semantics:

```text
mblocks_3d/
├── robot_pack.yaml
├── assets/
│   ├── urdf/mblocks_3d.urdf
│   ├── mujoco/mblocks_3d.xml
│   └── meshes/
├── specs/
│   ├── module_types.yaml
│   ├── connector_types.yaml
│   └── capabilities.yaml
└── mappings/urdf_mapping.yaml
```

The URDF is the imported mechanical source used by Studio. It preserves three
source meshes but uses a nominal 50 mm collision box. URDF and MJCF use the
same links/joints, **0.150 kg** total mass, +Y flywheel axis, and
**8.4 × 10⁻⁶ kg·m²** flywheel axial inertia. The pack exposes the flywheel
through ordinary joint effort commands. The original export's
**0.1628758277 kg** mass, diagonal flywheel axis, and approximately
**6 × 10⁻⁶ kg·m²** source inertia remain provenance, rather than the active
physics model.

The detailed shell has a **53 mm visual envelope**. Adjacent modules at 50 mm
pitch can show up to 3 mm visual overlap even when collision boxes and
connector frames meet exactly. The opaque external shell hides the flywheel.

RobotPacks contain data rather than executable routes. Packaged configurations
live in `modsim_robotics.demo_configs`; runtime executors live in
`modsim_robotics.runtime`. Named demos do not require a source checkout.
The M-Blocks assets themselves are separate from the Python distribution.

## Connector contract

There are fourteen connector frames: six face ports and eight directed edge
ports. A connected face is one logical connection/topology edge, independent
of the number of physical magnets.

| Property | `mblock_magnetic_face` | `mblock_magnetic_edge_hinge` |
| --- | --- | --- |
| Instances | `pos_x`, `neg_x`, `pos_y`, `neg_y`, `pos_z`, `neg_z` | Four XZ corners, each approached through an X-normal or Z-normal face |
| Gender/activity | Passive, genderless | Passive, genderless |
| Frame position | 25 mm from the root centre | At the corresponding corner |
| Mating orientation | Four quarter turns | Continuous about hinge axis |
| Position acceptance | 3 mm | 3 mm |
| Tilt acceptance | 10° | 5° |
| Relative speed | 0.1 m/s | 0.2 m/s |
| Physical realization | Measured fixed weld | Two-point hinge, local axis `[0, 1, 0]`, 40 mm anchor separation |
| Auto latch / cooldown | Enabled / 1 s | Disabled / 0.1 s |

The 3 mm hinge envelope allows engagement after a measured landing without
snapping the cube. Co-located X- and Z-normal ports are distinct because
acceptance must identify the opposed outward normals at each quarter turn.
They cover repeated pivots in the +Y plane, not every edge/approach in three
planes. The authored controllers activate one variant at a time; no schema
exclusivity group prevents a generic caller from requesting both co-located
variants.

Both connector types declare **23 N** normal force, **18 N** shear, and
**0.45 N·m** bending limits. The normal/hinge scale originates in the 2013
M-Blocks characterization; shear/bending values and other tolerances are
provisional simulation mappings. These descriptive values do not constitute
a calibrated or force-selected magnetic breakaway model. Face and hinge
transitions use [runtime docking semantics](../docking-semantics.md), not an
integrated permanent-magnet force field.

The MuJoCo realization can expose scalar equality-row net-force estimates;
these do not provide a complete connector force-and-moment characterization.

## Generated model views

| Recipe | Derived representation | Origin and tolerance |
| --- | --- | --- |
| `mblocks_topology` | `module_topology_graph`, connectivity only | No lattice projection |
| `mblocks_lattice` (default) | `cubic_lattice`, 50 mm pitch | World origin, 2 mm / 3° |
| `mblocks_physics_lattice` | Same lattice for grounded cubes | Origin raised 25 mm, 3 mm / 3° |

The lattice derives nearest integer cells, one of the 24 proper cube
orientations, pose residuals, occupancy conflicts, assemblies, and face-labelled
connections. Measured poses and committed bonds in `WorldState` remain
canonical; a [view recipe](../model-view-recipes.md) never snaps the simulation.

The Inspector renders solid measured cubes and dashed nearest-cell ghosts.
Isometric/XY/XZ/YZ projection, Z-layer filtering, global/local axes, connection
labels, and stable selections expose geometry and topology together. Amber
indicates an off-lattice pose; red indicates conflicting occupancy. Assembly
colours identify connected components. These are display diagnostics, not
simulation corrections.

## Authored kinematic routes

`KinematicPivotScenario` moves a detached assembly along analytical rigid
arcs, preserving every member's relative transform and evaluating its reference
frame each step. It writes root poses, so it is a semantic/visual reference,
not a physics experiment. Edges still change only through committed session
connections, with release/split and capture/merge events.

| Demo | Route | Final state / reference events |
| --- | --- | --- |
| `mblocks_five_module_pivot` | `block_5` makes three 90° traverses above four base cubes | Cells `(0,0,1)` → `(3,0,1)`; five modules, four bonds, one assembly; seven docks and three undocks; movement near 6.0 s |
| `mblocks_twelve_module_line` | `block_12` crosses eleven support cubes with ten quarter turns and a final half-turn | Cells `(0,0,0)` through `(11,0,0)`; eleven replacements/bonds, one assembly; completion near 21.30 s |

The five-module graph passes through three `4 → 3 → 4` bond-count transitions.
The kinematic and physical line routes share an endpoint, but root-written
motion does not demonstrate momentum-driven execution.

## Momentum-driven pivot primitive

`MomentumPivotScenario` stages the initial fixed face and coincident +Y edge
hinge at time zero. After initialization it uses bounded internal flywheel
effort, gravity/contact, and the retained hinge. It never commands root pose,
root velocity, or root wrench.

1. Settle and spin the moving flywheel while the current face holds geometry.
2. Release that face while retaining the hinge.
3. Brake the flywheel and let physics integrate shell rotation and contact.
4. Commit accepted target faces from measured connector frames.
5. Release the temporary hinge and hold the final fixed topology.

Pre-engaging the hinge while the face still holds it avoids drift outside the
narrow capture envelope. That redundant-constraint interval can introduce
preload; it approximates engagement rather than deriving it from measured
magnetic forces. The hinge retains body collision.

| Parameter | Reference value |
| --- | ---: |
| Module mass | 0.150 kg |
| Flywheel axial inertia | 8.4 × 10⁻⁶ kg·m² |
| Flywheel speed ceiling | 20,000 RPM |
| Spin-up effort ceiling | 0.03 N·m |
| Short mechanical-brake effort ceiling | 2.6 N·m |
| Maximum accepted physics timestep | 0.5 ms |

The brake value is a short peak bound, not a continuous motor rating.
Braking stops at the sampled zero crossing. Contact friction, damping,
armature, capture tolerances, and controller targets remain provisional.

The two-module preset starts `moving_block` above `support_block`, with
`pos_z ↔ neg_z` fixed and `edge_pos_x_pos_z ↔ edge_pos_x_neg_z` hinged.
A **9,000 RPM** target produces a 180° roll. The target `pos_x ↔ pos_x` face
must enter a **1 mm capture gate** before the hinge is released. The final
cells are `(0,0,0)` and `(1,0,0)`, with one fixed bond and one assembly.

Recorded MuJoCo convergence measurements are:

| Step | Completion | Final moving-root x | Brake impulse |
| --- | --- | --- | --- |
| 0.5 ms | ~0.8585 s | 0.0502–0.0507 m | 0.00763–0.00767 N·m·s |
| 0.25 ms | ~0.8595 s | 0.0502–0.0507 m | 0.00763–0.00767 N·m·s |
| 0.1 ms | ~0.8596 s | 0.0502–0.0507 m | 0.00763–0.00767 N·m·s |

These are simulator regression ranges, not hardware measurements.

## Composed twelve-module physics

### Structure to line

`MomentumPivotSequenceScenario` composes eleven primitive actions: ten
quarter-turn traverses and a final half-turn beside `block_11`. Targets are
**6,000 RPM** for quarter turns and **9,000 RPM** for the half-turn. Capture
requires the **1 mm** position gate and **20°** agreement with the authored
positive turn (sign is equivalent at 180°). The moving face cycles through
`neg_z`, `pos_x`, `pos_z`, and `neg_x`; directed hinges cycle with it.

The 0.5 ms MuJoCo regression checks eleven final fixed bonds, one assembly,
cells `x = 0..11`, and residuals inside **3 mm / 3°**. Event accounting is
**33 docks** (11 initial, 11 hinges, 11 target faces) and **22 undocks**
(11 old faces, 11 hinges). Failing guards on root-pose, twist, and wrench
controls verify their absence after initialization. A three-block 90°
surface-traverse regression also runs at 0.25 ms; no full-route convergence or
repeatability range is established by those checks alone.

### Mat to staircase

Six two-module Y slabs, A through F, form a **2 × 6 mat**. Each slab retains
its internal `pos_y ↔ neg_y` connection. Two X bonds between neighbouring
slabs give **16 initial fixed bonds**. The goal, duplicated at both `y=0`
and `y=1`, is:

```text
z=2:          C
z=1:        B A
z=0:      D E F
```

The occupied cells are `(3,y,0)`, `(4,y,0)`, `(5,y,0)`, `(4,y,1)`, `(5,y,1)`,
and `(5,y,2)`. The goal has **18 fixed bonds**: six within slabs, four in the
ground tier, two in the middle tier, and six vertical.

The eleven positive +Y rotations comprise one 180° lift and four 90° traverses
for A; one lift and two traverses for B; and two lifts plus one traverse for C.
Actions 8/9 land on bottom and side faces; action 10 releases four faces.
`CoordinatedPivotPlan` accepts cycles while checking that each complete face
cut detaches exactly its declared moving slab, leaves the stationary structure
connected, uses each connector once, and restores one connected goal.

| Executor | Motion and reference result |
| --- | --- |
| `CoordinatedKinematicPivotScenario` | One rigid arc for both moving roots, normal lifecycle at every cut/landing; ~25.22 s, 42 docks, 24 undocks, 11 runtime splits and 11 landing merges, plus 11 initial merges |
| `CoordinatedMomentumPivotScenario` | One row-0 hinge, bounded effort on both flywheels, complete face cut and synchronous braking; ~9.50 s at 0.5 ms, 53 docks and 35 undocks |

The physical event counts include 16 initial faces, 11 hinges, and 26 landing
faces; releases include 24 take-off faces and 11 hinges. Every landing pair
must simultaneously pass connector acceptance and a **2.8 mm near-contact
gate**. One hinge suffices because the retained Y weld makes the slab rigid;
two collinear hinges would redundantly constrain the system. The backend
reserves **24 weld / 2 hinge slots**, with at most **18 welds / 1 hinge** active.

Quarter turns target **6,000 RPM**; ground-level half turns use **15,000 RPM**,
and elevated C-over-B uses **19,500 RPM**, under the 20,000 RPM ceiling.
Per-flywheel spin-up/brake limits remain 0.03/2.6 N·m. No root-motion or
wrench controls run after staging.

The final nearest cells and 18-bond topology are correct, but reference
fixed-world residuals reached approximately **6.8 mm / 4.5°** through capture
error and assembly drift. The stricter physics lattice therefore marks some
cubes amber. `WorldState` remains canonical. A two-cell-deep, three-cell-tall
endpoint does not demonstrate arbitrary three-axis actuation: all these
motions are an extrusion of one +Y plane.

## Online planar planner

`modsim_robotics.planning.mblocks` is an independent geometric implementation
of planar forbidden patterns, boundary traversal toward a common line, the
P3 removal queue, and reversal of target-to-line construction from Sung et al.
Every 90°/180° pivot checks swept cells and stationary-remainder connectivity,
and stops at the first available face contact. Module IDs and quarter-turn
orientations are preserved. Explicit move/search bounds can report unsupported
constructions; ModSim does not claim the paper's full completeness guarantee.

Inputs contain **2–32 cubes** in one connected admissible XY lattice. A goal is
an **unlabelled shape**, relative to a named extreme anchor; shapes share that
extreme cell except for the canonical line extending above it. Unsupported
inputs include arbitrary world-position goals, ID-to-cell assignments, final
orientation constraints, disconnected aggregation, simultaneous group moves,
and general 3D/hole algorithms. Physical execution uses the supplied 50 mm pack.
Discrete states have four orientations in the chosen actuation plane; the
live view still classifies all 24 cube orientations. Unsupported tilted settled
poses fail observation rather than being projected into the simulation.

`OnlineLatticeScenario` observes `WorldState`, compiles the next move into real
face/hinge IDs, and delegates to the coordinated momentum controller. It
releases all incident faces and captures every required landing face, leaving
all unrelated bonds unchanged. After settling, it checks exact adjacency,
orientation, occupancy, and pose before advancing the discrete state. Success
requires the measured goal and no remaining transient hinge.

For valid settled deviations, cooperative BFS preserves the anchor and yields
between **20-expansion batches**, with **4,000 total expansions** and at most
**three replans**. Off-lattice observations, missing captures, topology mismatch,
timeouts, and actuator limits fail explicitly and clear joint commands.
The observation frame follows the measured anchor, so whole-assembly drift
does not change the declared assembly-relative goal.

### Online controller and observation limits

The modules are initially rotated so local +Y points along world +Z. Gravity,
contact, friction, recoil, and flywheel dynamics remain active; there is no
planar lock and no root pose/twist/wrench command after initialization.

| Setting | Online value |
| --- | ---: |
| Quarter/half-turn target | 14,000 / 17,000 RPM |
| Speed / spin-up / brake ceilings | 20,000 RPM / 0.03 N·m / 2.6 N·m |
| Position / full-quaternion observation tolerance | 3 mm / 5° |
| Settled linear / angular speed | At most 0.01 m/s / 0.15 rad/s for every module |
| Capture | Semantic acceptance, tighter 1 mm face gap, measured pivot angle, settled yaw within 0.75° |
| MuJoCo constraint time constant | 2 ms for reserved welds/hinges |

After braking, bounded motor feedback corrects canonical yaw. Outside the
3 mm valid-position region it also corrects angular position about the measured
support hinge. Inside that region it continues yaw correction without chasing
an unreachable exact lattice centre. Integral anti-windup clears correction
opposing the current error and prevents integration into the 0.03 N·m ceiling.
This is a ModSim simulation-control extension, not the geometric paper's
controller. Solver stiffness is not magnetic strength; faces latch at their
measured pose without attractive force or enforced magnetic breakaway.

A stalled landing can use at most **two recovery impulses per pivot**. The
trigger is a yaw error outside the 0.75° capture gate with relative angular
rate below **0.05 rad/s** for **0.1 s**. Errors up to **2.5°** use a **1,000 RPM**
fine nudge; larger errors scale the quarter-turn target by the square root of
the remaining quarter-turn fraction, with a **3,000 RPM** minimum. Recovery
spins up within 0.03 N·m and brakes within 2.6 N·m, then clears the landing
integral. Exhausted impulses fail with the measured error retained. These
effort-only corrections address contact rebound/static friction; they are
separate from geometric BFS replanning and do not relax the final observation
or actuator bounds.

### Validated scope

| Preset | Initial shape | Moving cubes / pivots | Reference completion |
| --- | --- | --- | --- |
| `mblocks_online_lattice` | 2 × 2 square | 3 / 8 | ~9.25 s |
| `mblocks_online_lattice_large` | 2 × 3 rectangle | 5 / 21 | ~27.59 s |
| `mblocks_online_lattice_elbow` | Reverse target construction | Experimental physical route | Can fail at a later landing's speed ceiling |

The passing physical MuJoCo checks use a 0.5 ms timestep, require every
non-anchor cube to participate, and prohibit runtime root controls. The wider
3 × 2 rectangle and eight-block clusters can still fail capture/alignment or
actuator limits. A geometrically legal plan does not imply physical completion.
Primitive timestep convergence does not establish whole-route convergence,
contact sensitivity, or hardware fidelity.

## Inspector data and units

**Runtime state** shows measured and target lattice views. **Planning** shows
measured footprints, the moving/support cube, target/swept cells, hinge and
arc, generated actions, and eligibility at the last settled observation.
**Action history** separates phase intervals in simulation time and exposes
flywheel speed, pivot angle, landing effort, residuals, and replans.
Canonical connector events and planner decisions remain separate.

Protocol version 4 transports optional immutable `lattice_planning` snapshots,
matching the live frame's sample, time, and topology revision. A frame contains
either this payload or SMORES `planning`, never both. Parent and runtime child
must use the same installed version. Record decoding can normalize version-3
telemetry; it does not permit mixed-version live peers.

Timing, speed, and angle fields use canonical `planning_time_s`,
`flywheel_angular_velocity_rad_s`, and `pivot_angle_rad`. Display profiles
format those SI values; named RPM authoring inputs convert once to rad/s.
See the [Inspector contract](../runtime-inspector.md) for lifecycle and terminal
status handling.
