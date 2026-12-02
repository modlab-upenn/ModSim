---
title: FreeSN model and continuous docking
sidebar_label: FreeSN
---

The `freesn` RobotPack defines a steel-shell node and a strut with a magnetic
lift and two-wheel differential drive at each end. A point connector can attach
anywhere on the shell; one node accepts up to twelve struts. A docked strut can
drive over that shell through a `driven_fixed` connection.

The repository example is `examples/robot_packs/freesn`. It contains the
`freesn_node` and `freesn_strut` module types and the `freesn_shell` surface and
`freesn_magnet` point connector types. Assets are separate from the Python
package. See the [RobotPack format](../robot-pack-format.md),
[continuous-docking contract](../continuous-docking.md), and
[Studio project workflow](../studio-workspace.md) for shared behavior.

## Research and asset provenance

- Tu, Liang, and Lam, *FreeSN: A Freeform Strut-node Structured Modular
  Self-reconfigurable Robot*, ICRA 2022: connector, force characterization,
  and Table I.
- Tu et al., *configuration identification* of FreeSN, IEEE T-RO 2023:
  42-sensor node, strength tests, Table I, module frames (Fig. 7), and drive
  kinematics (Eq. 7).

T-RO values take precedence where the papers differ. The meshes and URDFs are
an original CAD reconstruction from published dimensions, **not official
FreeSN CAD**. They use the repository's MIT license. The papers specify the
120 mm shell diameter, 0.8 mm shell thickness, 20 mm wheels, 8 mm caster balls,
77 mm module height, eight 10 × 10 mm magnets, magnet-height range, and masses.
The remaining dimensions are estimates, marked **(est.)** below.

| Estimated parameter | Value | Affected model properties |
| --- | --- | --- |
| Wheel contact chord `l_w` | 48 mm | Track, wheel positions/axes, connector apex |
| Caster lateral offset | 26 mm | Caster positions |
| Body profile | Bicone, radius 44 mm at the middle and 28 mm at ±30 mm | Body mesh and collision cylinder |
| Magnet layout | 2 × 4 grid, 10.5 mm pitch | Visual geometry |
| Mass split | 300 g body, 55 g per magnet array, 5 g per wheel | Inertias; total 430 g from T-RO |

The strut-centre to node-centre distance `D` is derived from the estimated
wheel chord and 77 mm module height. The CAD's 93.5 mm value agrees with the
93.491 mm geometric derivation below.

## Mechanical import conventions

Each module was imported from its own URDF, then combined into one pack with
both module definitions, mappings, and shared meshes. Connector/control
semantics and model views are authored separately from the mechanical import.
The following corrections are part of the pack's canonical model.

**Root links.** Onshape adds an empty `root` link with a fixed joint to the
real body. A surface connector must sit on the module's root link; the mock
reports links at the module pose, so the node's root link is
`node_shell` and the strut's is `strut_body`. The `root` links and their fixed
joints are left out of the module types and mappings, though the URDFs keep
them. The MJCF has no `root` body.

**Lift axes, corrected in the pack's URDF.** The export's lift joints pointed
inward: a positive `dof_lift_upper` moved the magnets along the strut's −z,
away from their node, and `dof_lift_lower` along +z. That contradicts the
export's own limits. The CAD notes say that positive lift protrudes the
magnets, so h = −q, and the limits of −10 to +15 mm then give
h ∈ [−15, 10] mm, the range in both papers' Table I. Read with the exported
axes, the same limits would give [−10, 15] mm. The pack's
`assets/urdf/freesn_strut.urdf`, the module type and the MJCF therefore all
use outward axes: +z for `dof_lift_upper` and −z for `dof_lift_lower`. The
magnet height is h = `magnet_height_offset_m` − q, with an offset of 0.

**Wheel axes, corrected in the pack's URDF.** In the export, a positive rate
of any of the four wheel joints rolled a seated strut along its own −x. In
T-RO Fig. 7 a vehicle drives forward along its x. Both vehicle frames have
the strut's x (the lower one is the strut frame, and the upper one is the
strut frame with y and z reversed), so forward is the strut's +x at both
ends. The pack's URDF, the module type and the MJCF flip all four wheel axes,
so that a positive rate drives the strut along +x. Flipping an axis leaves a
wheel's inertia unchanged.

**Wheel names, corrected in the pack.** The export named each end's wheels
mirrored: its `wheel_upper_left` was T-RO's right wheel at the upper end, and
so on at both ends. The pack swaps `left` and `right` in the wheel links,
joints, mesh files, mappings, module type and MJCF, so every name matches
T-RO's side (below). Each body keeps its own geometry and inertia; only the
names move.

## Geometry

Every length below comes from the pack's URDF (wheel joint origins and
axes), the `strut_body` mesh (casters) and the papers (shell and wheel
diameters).

| Quantity | Value | How |
|---|---|---|
| Shell radius R | 60 mm | 120 mm diameter, both papers; the shell mesh agrees |
| Wheel radius r | 10 mm | 20 mm wheels, both papers; the wheel meshes agree |
| Wheel centres | y = ±28 mm, z = ±29.3348 mm *(est.)* | URDF joint origins, which follow from l_w |
| Strut centre to node centre D | 93.491 mm *(est.)* | a seated wheel centre is R + r = 70 mm from the node centre, so D = 29.3348 + √(70² − 28²) mm. The casters give the same D to 0.1 µm. |
| Connector (apex) | z = ±33.491 mm on `strut_body` *(est.)* | D − R. This is the shell-contact apex (`contact_upper`/`contact_lower` in the CAD), the point connector location. |
| Wheel contact points | y = ±24 mm, 23.6° from the strut axis *(est.)* | the point at R on the line from the node centre to each wheel centre |
| Track `track_m` | **48 mm** *(est.)* | the distance between the two contact points, 2R · 28/70, which is l_w. The axle spacing, 56 mm, is not the track. |
| Contact radius ρ | 54.991 mm *(est.)* | √(R² − (l_w/2)²): the contact points' distance from the axis a forward roll turns about |
| Casters | 4 mm spheres at x = ±26 mm *(est.)*, z = ±35.01 mm | fitted to the `strut_body` mesh (residual under 1 µm); 8 mm caster balls in both papers |

### Connector frames and the drive conventions

The [differential surface-drive model](../continuous-docking.md) works in the
attachment frame. Its z axis is the outward normal and its x axis is the point
connector's x axis projected onto the tangent plane. Forward is +x, the left
wheel is on +y, and the spin is positive when the right wheel is faster.
T-RO's vehicle frames are the attachment frames: z is the outward normal at
both ends, and Eq. 7's steering rate is positive when the right wheel is
faster, which puts the left wheel on +y.

Both connectors have their x axis along the strut's +x. `upper` has rpy
(0, 0, 0). `lower` has rpy (π, 0, 0), which turns its z axis to its docking
axis, the strut's −z, and keeps x.

**Which wheel is left.** Left and right are seen in each end's attachment
frame: x the strut's +x (forward), z the shell's outward normal, from the
node toward the strut, so the left wheel is on the frame's +y.

| End | Attachment z | Left wheel (`*_left`) | Right wheel (`*_right`) |
|---|---|---|---|
| `upper` | strut −z (the node is above the strut's +z end) | strut y = −28 mm | strut y = +28 mm |
| `lower` | strut +z | strut y = +28 mm | strut y = −28 mm |

So the same side of the strut body carries the left wheel at one end and the
right wheel at the other. `surface_drive` names them directly:
`left_joint: dof_wheel_<end>_left`, `right_joint: dof_wheel_<end>_right`.
The URDF geometry fixes these left/right and positive-drive conventions.

### Forward speed (T-RO Eq. 7)

T-RO Eq. 7 gives a vehicle's angular rates about its node:

```text
forward  = r (w_l + w_r) / sqrt(4 R^2 - l_w^2)
steering = r (w_r - w_l) / l_w
```

The strut turns about an axis through the node centre, and its wheels touch
the shell at the contact radius ρ = √(R² − (l_w/2)²) from that axis, not at R.
`differential_slide_command` therefore converts forward roll on a sphere
at ρ. The attachment point moves at R/ρ times
the mean rim speed, 1.091 times for FreeSN. The spin is the rim-speed
difference over `track_m`. With `track_m` = l_w, both rates match Eq. 7.

## Connector settings

| Field | Value | Source |
|---|---|---|
| `freesn_shell.surface` | sphere, centre 0, radius 0.06 m, capacity 12, `min_separation_rad` 1.012 | T-RO geometry. 1.012 rad (58°) admits an equilateral triangle, whose struts are 60° apart on each node. Twelve struts at the icosahedron's vertices are 63.4° apart. |
| acceptance (both types) | sphere, 3 mm seat gap, 0.1 rad tilt, 0.05 m/s | Simulation acceptance values, not measured on hardware |
| `freesn_magnet.physical_connection` | `fixed`, `surface_realizations: [driven_fixed, static_fixed]` | `ball` is left out: a free ball would let a strut swing about the node under gravity, which the non-back-drivable worm-gear wheels prevent |
| `freesn_magnet.docking_policy.break_limits` | 79 N normal, 49 N shear, 1.6 N·m bending, 1.3 N·m torsion | T-RO, seated on the wheels |
| `freesn_magnet.docking_policy.magnet_release_height_m` | 0.003 m | ICRA 2022: a connector can be pulled off once its magnet height exceeds 3 mm. Threshold approximation (below). |
| `docking_policy` | `auto_latch: true`, `alignment: nominal`, 0.2 s cooldown | |
| `surface_contact_links` | `strut_body` and the two wheels of that end | the casters are part of `strut_body` |
| `magnet_height_joint` | `dof_lift_upper` / `dof_lift_lower`, offset 0 | the CAD zero pose has h = 0 |
| `surface_drive` | differential, `dof_wheel_<end>_left` and `_right`, r = 0.01 m, track 0.048 m *(est.)* | above |

The descriptive `limits` repeat the break limits on both types.

## MuJoCo model

`assets/mujoco/freesn_node.xml` and `freesn_strut.xml` keep the meshes as
visuals only and collide with primitives:

- the shell: one 60 mm sphere;
- the wheels: cylinders of radius 10 mm and half-width 3 mm about each
  wheel joint's axis. Seated, each rim touches the shell at its contact
  point;
- the casters: four 4 mm spheres. Their geometry touches the shell when
  seated, but their collision bits keep them off node shells (below);
- the strut body: a cylinder of radius 36 mm and half-height 15 mm,
  inscribed in the bicone *(est.)*, for contact between struts. It stays
  at least 26 mm clear of a seated node.

**The casters do not collide with node shells.** A caster is a ball
transfer unit fore or aft of the wheels, as a differential drive needs, so on
any sweep one of them leads. Swinging a strut docked on one node so its free
end meets a second node 2D away, the leading caster would meet the second
shell 0.37 to 0.40 rad before alignment and need to pass up to 8 mm through
it, while a latch needs the strut within 0.03 rad. The casters therefore have
`contype` 5 and `conaffinity` 4, and the node shell `contype` 3 and
`conaffinity` 2. MuJoCo makes two geoms collide when either one's `contype`
shares a bit with the other's `conaffinity`. With these bits a caster still
touches the floor, other struts' bodies, wheels and casters, while a shell
still touches the floor, other shells and a strut's body and wheels. Only a
caster and a shell never touch. The ground and every other geom keep (1, 1),
so other packs are unaffected. Under `driven_fixed`, the surface collision
policy already excludes the docked shell from the strut body, including its
casters, so docked behaviour is unchanged. Contact regressions check the collision bits, floor
support, and the excluded caster/shell pair independently.

The magnet arrays have no collision geometry. The magnetic hold is the
runtime connection, and at h = 0 their faces would otherwise press on the
shell. Under `driven_fixed` the core excludes the strut body and that end's
wheels from colliding with the shell, so the wheels spin freely and their
measured rates drive the slide.

The wheel joints are continuous (unlimited hinges). Each worm-gear drive is
driven by a bounded effort, and its damping is the motor's speed–torque line,
so its steady rate is the effort left after any friction loss, over damping:

- **Wheels.** 2.0944e-4 N·m over 1e-4 N·m·s is 2.094 rad/s, the 20 RPM no-load
  rated speed.
- **Lifts.** (87 N − 20 N) over 77011.494 N·s/m is 0.87 mm/s, the T-RO rated
  lift speed. The real lift works against a 79 to 160 N magnet pull, so its
  effort is of that order.

**The lifts resist back-driving.** A worm gear holds its load by friction,
so each lift has a 20 N friction loss: far above any gravity load on its
55 g magnet array (0.54 N) and well below the drive's 87 N. MuJoCo's friction
loss is a soft constraint. Below its limit it acts as a damper of coefficient
b/R, with b = 2/(d·τ) and R = (1 − d)/d divided by the joint's effective
mass, so it creeps under any load at the load over b/R. With MuJoCo's
defaults (τ = 0.02 s, d = 0.9) and a 55 g array that is about 50 N·s/m: a
hanging array would creep 10 mm/s, and at the drive's speed the friction
would never reach its 20 N. The lift joints therefore set
`solreffriction="0.002 1"` and `solimpfriction="0.9999 0.9999 0.001"`, and a
1 kg `armature`, which stands for the worm gear's reflected inertia (the
real one is far larger). Together these raise b/R to about 1e7 N·s/m: a
hanging strut's magnets creep about 0.05 µm/s (6 µm in 120 s), and the
drive still runs at 0.87 mm/s, give or take the array's weight (0.877 mm/s
with gravity and 0.863 against it).

**The strut needs a timestep of 1 ms or less.** MuJoCo raises any solver time
constant below twice the timestep to twice the timestep. The lift friction's
2 ms time constant therefore holds as authored only at a step of 1 ms or
less; at 2 ms it acts at 4 ms and the creep doubles. The FreeSN demos and
tests step at 1 ms. The strut module type declares
`max_timestep_s: 0.001` ([RobotPack format](../robot-pack-format.md)), and `RuntimeSession.create`
warns with a `RuntimeWarning` when the backend steps more coarsely. MuJoCo's
own default is 2 ms, so a FreeSN scene must set it:

```python
scene = scene.with_world(WorldSettings(timestep_s=0.001))
```

Both drives are effort-controlled, which is what the MuJoCo adapter supports,
and the module type's `max_effort` and `max_velocity` limits state those
figures. Masses and inertias are the URDF's: 310 g per node and 430 g per
strut (T-RO), split as estimated above.

MuJoCo anchors a surface weld at the strut rather than at the node centre
([backend contract](../backend-contract.md)). Under gravity a weld anchored at the
node centre held a strut on the side of a node 6 mm low.

**Recommended setting: a 5 ms weld time constant.** A weld is a soft
constraint, so a constant load leaves a static error that grows with the
square of its time constant. At MuJoCo's default 0.02 s a strut's own weight
sags its attachment by about 0.4 mm, more than the 0.1 mm slide tolerance;
at 5 ms it is 16 times less. Pass it to the session:

```python
session = RuntimeSession.create(loaded, scene, "mujoco", constraint_time_constant_s=0.005)
```

Keep it at least about twice the physics timestep: below that MuJoCo's
integrator cannot resolve the constraint, and the adapter refuses a value
under twice the timestep. With the 1 ms step used here, 5 ms leaves a margin
of 2.5. A 2.5 ms step would need 5 ms exactly; a coarser step needs a longer
time constant, and the sag grows with it. The gravity test runs at 5 ms. The
demos run without gravity, where nothing loads a weld, and keep the default.

## Magnet-height release approximation

FreeSN undocks by lifting its magnets until the hold no longer holds. The
magnet type declares `docking_policy.magnet_release_height_m: 0.003`. Above
3 mm the connection is released, reported as
`ConnectorOverloaded(quantity="magnet_height")`, and the `magnet_lifted`
guard keeps the strut from latching again while its magnets stay up
([docking semantics](../docking-semantics.md)). This is a threshold on the
lift joint rather than a force curve: the hold
is as strong at 2.9 mm as at 0 mm. A height-dependent magnetic force `F(h)`
is not implemented.

## Sensor-grid mapping

The pack's `freesn_attachments` view uses the `spherical_attachment` builder
with `icosphere_2` and the identity `grid_orientation_local_wxyz`. The
[model-view contract](../model-view-recipes.md) permits a grid orientation
and label mapping, but the paper does not specify either relative to ModSim's
node frame.

**The hardware label mapping is unspecified.** T-RO
defines the node frame only by its origin, at the sphere centre. It places
the 42 sensors "at the spherical projection of the vertices and edge
midpoints of the regular icosahedron", and draws the grid (Fig. 4) in
perspective with no numbered vertices or triangles and no node axes on the
grid. It names a triangle T_k and its vertices P_k1 to P_k3 without
enumerating k. The neural network's output is an 80-entry tensor, but its
order is not published. Neither the orientation nor the labels can be read
from the paper, so the identity orientation and ModSim's numbering stay.

What the paper does fix is the structure, and ModSim's grid matches it:

| T-RO | ModSim `icosphere_2` |
|---|---|
| 42 sensors: 12 at icosahedron vertices, 30 at edge midpoints | `vertex_index` 0–11 are the icosahedron's vertices, and 12–41 are the edge midpoints in order of first use |
| 80 spherical triangles in "two base types" | `face_index` 4k, 4k+1 and 4k+2 are the 60 corner triangles, each touching one icosahedron vertex; 4k+3 are the 20 centre triangles, made of three midpoints |

The two-types row is an inference from symmetry: the paper attributes the
classification to geometric symmetry and manufacturing constraints.
Consequently, ModSim's identity orientation and deterministic indices must not
be interpreted as identified hardware sensor/triangle labels.
Pack regressions check this structure and the identity orientation.

## Built-in demonstrations

Start Studio with `modsim-robotics studio`, create or open a project, then
**Import Robot Pack** or **Choose installed Robot Pack** on its Project page.
Choose the FreeSN pack, open **Runtime**, and select a demonstration below.
Use **MuJoCo** to reproduce the model's reference measurements. Select
`freesn_topology` for connectivity or `freesn_attachments` for the shell grid.
The scenarios build heterogeneous node/strut scenes; a single-module-type
selection does not replace that staging.

All seven presets use a **1 ms timestep**, with **gravity and ground disabled**.
Leave connector, gap, release, and retraction overrides at preset values.
Save the run and **Save Project**, then choose **Validate runtime** and
**Start simulation**. Pack authoring/simulation validation and backend/runtime
readiness are separate checks. See [runtime setup](../runtime-inspector.md).

| Identifier | Scene | Default budget |
| --- | --- | ---: |
| `freesn_node` | One node, two sliding/turning struts, magnet-height release | 7 s |
| `freesn_triangle` | Three nodes and three struts, closed-loop sliding | 2 s |
| `freesn_close` | Swing a strut's free end onto a second node, then release it | 21 s |
| `freesn_approach_slow` | Oblique 10 mm/s approach | 3.5 s |
| `freesn_approach_impact` | Oblique 80 mm/s approach and impact | 1 s |
| `freesn_approach_flyby` | 80 mm/s noncontact fly-by | 0.75 s |
| `freesn_reconfigure` | Three sequential migrations across five fixed nodes | 65 s |

A standalone equivalent for the first scene is:

```bash
modsim-robotics runtime /absolute/path/to/freesn \
  --backend mujoco --demo freesn_node
```

The integrated runtime uses the selected pack; it does not import a checkout
script. `examples/scenarios/freesn_demos.py` remains a developer reference
runner for the same families of scenes. Its `approach` command runs the three
approaches consecutively rather than selecting one Inspector preset. Runtime
acceptance depends on backend capabilities, including fixed connections,
removal, measured force/moment feedback, effort control, contact, and driven
surface retargeting. The numerical observations below describe the MuJoCo
reference model; they are not cross-engine or hardware performance guarantees.

### Sliding and closure behavior

In the node scene, both struts dock using `driven_fixed`. At full effort for
1 s, one advances about **22.9 mm** over the shell and the other turns about
**0.87 rad**; both follow measured wheel rates. Lifting at **0.87 mm/s** crosses
the 3 mm release threshold after about **3.45 s** and prevents relatching while
the magnets remain raised.

The triangle uses edges of `2D = 187 mm`, with 60° between struts on each
node. Driving both struts on one node for 1.5 s rotates the triangle about
**0.571 rad**, with reference peak weld force about **0.016 N** and no release.

In the closure scene, node A is fixed and free node B is `2D` away. A strut
starts **0.6 rad** from the A–B line. Wheel effort drops from **50%** to **15%**
within **0.15 rad** of alignment. The free end peaks near **24 mm/s**, arrives
near **7 mm/s**, and latches near **4.4 s**, with **0.2 mm** seat gap and tilt
just below **0.1 rad**. Because the strut already holds A, the second latch
retains its measured pose (`nominal_alignment_withheld`). Raising the B-end
magnets releases only that end about 3.45 s later.

Fixing A is a staging approximation: if A is free, wheel motion mainly turns
the node in the opposite direction through angular-momentum conservation.
The papers do not specify this connecting motion, and caster/shell collision
filtering permits the otherwise obstructed sweep. Closure is therefore an
idealized simulation demonstration.

### Approach acceptance

The oblique approaches start 15° from the node radius. Attachment uses the
apex's actual arrival direction, rather than the initially aimed point.

| Case | Reference behavior |
| --- | --- |
| 10 mm/s approach | Latches at arrival; an otherwise free strut can align nominally and the seat gap settles to zero |
| 80 mm/s impact | Rejected while above the 50 mm/s acceptance speed; contact slows the strut, which latches about 5 ms later at roughly 46 mm/s |
| 80 mm/s fly-by, 2 mm shell gap | Wheels remain clear; all 155 in-tolerance steps are rejected by speed and no latch occurs |

### Three-strut migration

Five fixed nodes form a strip of three equilateral triangles with 187 mm
edges. A, B, and C lie on the bottom row; D is above A–B and E above B–C.
The seven available edges are A–B, B–C, A–D, B–D, B–E, C–E, and D–E.

| Move | Strut | Held node | Free end | Occupied edges afterward |
| --- | --- | --- | --- | --- |
| Initial | — | — | — | A–B, B–C, B–D |
| 1 | `strut_1` | C | B → E | A–B, B–D, C–E |
| 2 | `strut_2` | B | D → E | A–B, B–E, C–E |
| 3 | `strut_0` | A | B → D | A–D, B–E, C–E |

Each migration lifts the free end until the 3 mm release, then another
0.5 mm. The held end drives a 60° swing at 50% effort, dropping to 15% within
0.15 rad of the target. Magnets remain raised through the first **20°** so
the strut cannot relatch on its departure node. Lowering at the rated speed
returns the magnets to zero before capture. The effort sign comes from the
measured attachment x axis.

The swept triangle's target and third edge must both be free. A strut on the
third edge would intersect the moving casters by up to 9 mm at intermediate
20°/40° positions. For the authored sequence, static MuJoCo sweeps retain at
least **5.45 mm** clearance to the other struts, and shell attachments remain
at least **60°** apart, above the **1.012 rad** separation bound. These are
checks of this sequence, not a general collision-free planner.

Reference migrations take approximately **10.7 s** each. They release at
**3.001 mm** magnet height and latch at approximately **0.20 mm** seat gap,
**0.0998 rad** tilt, **7.25 mm/s** free-end speed, and **−0.02 mm** magnet
height; peak free-end speed is **25.4 mm/s**. No strut relatches on its
departure node. Each release emits `ConnectorOverloaded(quantity="magnet_height")`,
then `UndockCommitted` and `AssemblySplit`; arrival emits `DockCommitted`
and `AssemblyMerged`.

## Validation scope and limitations

Pack tests check published parameters, derived geometry, lift/wheel axes and
names, inertia assets, capacity/separation, and sensor-grid structure. Demo
tests check Eq. 7 independently, acceptance decisions, realization/alignment,
ordered topology changes, and magnet-height release. Contact tests distinguish
floor contact from the excluded caster/shell pair.

Gravity tests use a fixed node, a 1 ms step, and a 5 ms weld time constant.
A hanging or side-mounted strut loads its weld by about **4.2 N**, in tension
or shear with the corresponding apex moment. A 1 s backward slide settles
within **0.1 mm** of wheel odometry without overload or a separation clamp.
A hanging array drifts about **1.5 µm in 30 s** (test limit **25 µm**), while
full-effort lift speed remains within the gravity-dependent **1%** of its
0.87 mm/s rating. Coarser 2 ms steps trigger the declared timestep warning.

The limits of this model are explicit:

- CAD estimates affect contact geometry and kinematics; the assets are not the
  robot authors' CAD.
- Magnetic hold uses runtime constraints and a lift-height release threshold.
  A continuous `F(h)` law, shear/torsional slip, and wheel normal-load sharing
  are not modeled.
- MuJoCo lift friction creeps slowly below its static limit (about 6 µm per
  120 s for a hanging array), and requires at most 1 ms steps. Damped wheel
  joints can back-drive under sufficiently large loads; under `driven_fixed`
  they carry no contact load.
- The built-in scenes omit gravity/ground. Closure and migration fix nodes and
  exclude caster/shell collisions; they do not establish hardware feasibility.
- Acceptance tolerances are simulation settings. Sensor orientation and labels
  cannot be identified from the published description.
