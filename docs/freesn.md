# FreeSN Robot Pack

`examples/robot_packs/freesn` is the continuous-docking example pack (Phase 4
of `continuous_docking.md`). A FreeSN **node** is a 120 mm steel sphere. A
**strut** has a magnet array on a lift at each end and a two-wheel
differential drive around each array. A strut's magnets attach anywhere on a
node's shell, up to twelve struts share one node, and a docked strut can
drive over the shell.

The pack has two module types, `freesn_node` and `freesn_strut`, and two
connector types, `freesn_shell` (a surface connector) and `freesn_magnet` (a
point connector). It runs on the mock and on MuJoCo.

## Sources

- Tu, Liang, Lam, *FreeSN: A Freeform Strut-node Structured Modular
  Self-reconfigurable Robot*, ICRA 2022: the connector, its force
  characterisation and Table I.
- Tu et al., *configuration identification* of FreeSN, IEEE T-RO 2023: the
  42-sensor node, the strength tests, Table I, the module frames (Fig. 7) and
  the drive kinematics (Eq. 7).
- A CAD model of the two modules in a public Onshape document, exported to
  URDF. Its notes are in `Claude outputs/freesn_reference/onshape-freesn-notes.md`
  (local, gitignored, with the papers).

Where the papers differ, the T-RO value is used (`continuous_docking.md`
§14.1).

### The CAD is a reconstruction, not FreeSN's own

**The meshes and URDFs are a CAD reconstruction made for ModSim from the
dimensions the papers publish. They are not the FreeSN authors' CAD.** The
papers give the shell (120 mm, 0.8 mm), the wheels (20 mm), the caster balls
(8 mm), the module height (77 mm), the magnets (eight, 10 × 10 mm), the
magnet-height range and the masses. Everything else was estimated to make a
buildable model, and every figure in this document that rests on an estimate
is marked *(est.)*. The reconstruction is original work made for this
repository and, like the rest of it, is released under the repository's MIT
licence (`LICENSE`). The estimated parameters are:

| Estimated parameter | Value | What depends on it |
|---|---|---|
| Wheel contact chord l_w | 48 mm | the track, the wheel positions and axes, and so the connector apex |
| Caster lateral offset | 26 mm | the caster positions |
| Body profile | a bicone, radius 44 mm at the middle to 28 mm at ±30 mm | the body mesh and its collision cylinder |
| Magnet layout | a 2 × 4 grid at 10.5 mm pitch | the magnet meshes (visual only) |
| Mass split | body 300 g, each magnet array 55 g, each wheel 5 g | the inertias; the 430 g total is T-RO's |

The distance from the strut centre to a node centre, D, follows from l_w and
the 77 mm module height. It is therefore an estimate too, but the CAD notes'
93.5 mm agrees with the 93.491 mm derived below.

## How the pack was made

1. Each URDF was imported with ModSim's own importer:

   ```bash
   modsim pack init --from-urdf freesn_node/urdf/freesn_node.urdf --out drafts/freesn_node \
     --asset-root urdf
   modsim pack init --from-urdf freesn_strut/urdf/freesn_strut.urdf --out drafts/freesn_strut \
     --asset-root urdf
   ```

   The importer takes one URDF per pack, so the two drafts were merged into
   one: both module types, both URDFs, both mappings and the shared mesh
   directory, otherwise unchanged. That merge is its own commit, so the
   difference between the importer's output and the authored pack can be
   read in the history.
2. The semantics were then added through `RobotPackWriter`, so the YAML is
   in the writer's canonical form and Studio can load, edit and save it:
   connector types, connectors, joint control modes and limits,
   capabilities, model views, and the MuJoCo assets.
3. The joint axes and the wheel names in the pack's copy of the strut URDF
   were then corrected (below).

### Departures from the export

**Root links.** Onshape adds an empty `root` link with a fixed joint to the
real body. A surface connector must sit on the module's root link (§3.2:
the mock reports every link at the module pose), so the node's root link is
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

The source URDFs outside the repository are unchanged.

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
| Connector (apex) | z = ±33.491 mm on `strut_body` *(est.)* | D − R. This is the shell-contact apex (`contact_upper`/`contact_lower` in the CAD), where §4.1 puts the point connector. |
| Wheel contact points | y = ±24 mm, 23.6° from the strut axis *(est.)* | the point at R on the line from the node centre to each wheel centre |
| Track `track_m` | **48 mm** *(est.)* | the distance between the two contact points, 2R · 28/70, which is l_w. The axle spacing, 56 mm, is not the track. |
| Contact radius ρ | 54.991 mm *(est.)* | √(R² − (l_w/2)²): the contact points' distance from the axis a forward roll turns about |
| Casters | 4 mm spheres at x = ±26 mm *(est.)*, z = ±35.01 mm | fitted to the `strut_body` mesh (residual under 1 µm); 8 mm caster balls in both papers |

### Connector frames and the drive conventions

The differential model (`continuous_docking.md` §11) works in the attachment
frame. Its z axis is the outward normal and its x axis is the point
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
`test_the_left_wheel_is_on_the_attachment_y_and_a_positive_rate_drives_x`
checks this from the URDF geometry.

### Forward speed (T-RO Eq. 7)

T-RO Eq. 7 gives a vehicle's angular rates about its node:

```text
forward  = r (w_l + w_r) / sqrt(4 R^2 - l_w^2)
steering = r (w_r - w_l) / l_w
```

The strut turns about an axis through the node centre, and its wheels touch
the shell at the contact radius ρ = √(R² − (l_w/2)²) from that axis, not at R.
`differential_slide_command` therefore converts the forward roll on a sphere
at ρ (`continuous_docking.md` §11). The attachment point moves at R/ρ times
the mean rim speed, 1.091 times for FreeSN. The spin is the rim-speed
difference over `track_m`. With `track_m` = l_w both rates are Eq. 7, and
`test_on_a_sphere_the_drive_model_is_t_ro_equation_7` checks them against the
equation written out independently.

## Connector settings

| Field | Value | Source |
|---|---|---|
| `freesn_shell.surface` | sphere, centre 0, radius 0.06 m, capacity 12, `min_separation_rad` 1.012 | §14.1. 1.012 rad (58°) admits an equilateral triangle, whose struts are 60° apart on each node. Twelve struts at the icosahedron's vertices are 63.4° apart. |
| acceptance (both types) | sphere, 3 mm seat gap, 0.1 rad tilt, 0.05 m/s | as the Phase 3 fixture; not measured on hardware |
| `freesn_magnet.physical_connection` | `fixed`, `surface_realizations: [driven_fixed, static_fixed]` | `ball` is left out: a free ball would let a strut swing about the node under gravity, which the non-back-drivable worm-gear wheels prevent |
| `freesn_magnet.docking_policy.break_limits` | 79 N normal, 49 N shear, 1.6 N·m bending, 1.3 N·m torsion | §14.1 (T-RO, seated on the wheels) |
| `freesn_magnet.docking_policy.magnet_release_height_m` | 0.003 m | ICRA 2022: a connector can be pulled off once its magnet height exceeds 3 mm. Interim (below). |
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
so other packs are unaffected. Under `driven_fixed` the docked shell was
already excluded from the strut body, casters included (A4), so docked
behaviour is unchanged. `tests/test_freesn_contacts.py` checks the bits, a
caster resting on a floor plane, and a caster overlapping a shell.

The magnet arrays have no collision geometry. The magnetic hold is the
runtime connection, and at h = 0 their faces would otherwise press on the
shell. Under `driven_fixed` the core excludes the strut body and that end's
wheels from colliding with the shell (A4), so the wheels spin freely and
their measured rates drive the slide.

The wheel joints are continuous (unlimited hinges). Each worm-gear drive is
driven by a bounded effort, and its damping is the motor's speed–torque line,
so its steady rate is the effort left after any friction loss, over damping:

- **Wheels.** 2.0944e-4 N·m over 1e-4 N·m·s is 2.094 rad/s, the 20 RPM no-load
  rated speed.
- **Lifts.** (87 N − 20 N) over 77011.494 N·s/m is 0.87 mm/s, the T-RO rated
  lift speed. The real lift works against a 79 to 160 N magnet pull, so its
  effort is of that order.

**The lifts cannot be back-driven.** A worm gear holds its load by friction,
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
`max_timestep_s: 0.001` (`robot_pack_spec.md`), and `RuntimeSession.create`
warns with a `RuntimeWarning` when the backend steps more coarsely. MuJoCo's
own default is 2 ms, so a FreeSN scene must set it:

```python
scene = scene.with_world(WorldSettings(timestep_s=0.001))
```

Both drives are effort-controlled, which is what the MuJoCo adapter supports,
and the module type's `max_effort` and `max_velocity` limits state those
figures. Masses and inertias are the URDF's: 310 g per node and 430 g per
strut (T-RO), split as estimated above.

Since Phase 4, MuJoCo anchors a surface weld at the strut rather than at the
node centre (`backends.md`, weld anchor). Under gravity a weld anchored at the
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

## Interim undocking

FreeSN undocks by lifting its magnets until the hold no longer holds. Until
the force curve F(h) is digitised and `physical` mode exists (Phase 5), the
magnet type declares `docking_policy.magnet_release_height_m: 0.003`. Above
3 mm the connection is released, reported as
`ConnectorOverloaded(quantity="magnet_height")`, and the `magnet_lifted`
guard keeps the strut from latching again while its magnets stay up
(`docking_semantics.md` §8). This rule is interim: it is a threshold on the
lift joint, not a force, so the hold is as strong at 2.9 mm as at 0 mm. Phase 5
replaces it with F(h).

## Sensor-grid mapping

The pack's `freesn_attachments` view uses the `spherical_attachment` builder
with `icosphere_2` and the identity `grid_orientation_local_wxyz`. The
`model_views.md` contract asks the FreeSN pack for a mapping to the T-RO
sensor layout: the grid's orientation on the node, and a table from ModSim's
vertex and face indices to the paper's labels.

**That mapping is a gap: T-RO does not give enough to build it.** The paper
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

The two-types row is an inference from symmetry: the paper says the types
are classified "based on geometric symmetricity and some manufacturing
issues". To close the gap, someone with the hardware or the authors' code
needs to supply the node frame's axes relative to the sensor skeleton, and
the sensor and triangle numbering. The orientation then goes into
`grid_orientation_local_wxyz`, and the table into this section.
`test_the_grid_view_keeps_modsims_numbering_with_the_t_ro_structure` checks
the structure and the identity orientation.

## Demos

`examples/scenarios/freesn_demos.py` runs five scenes on MuJoCo with
gravity off (the modules float on free joints, and there is no floor). Poses,
fixed placements and initial twists are set only at initialisation; after
that every motion comes from physics and wheel and lift commands.

```bash
python examples/scenarios/freesn_demos.py node
python examples/scenarios/freesn_demos.py triangle
python examples/scenarios/freesn_demos.py close
python examples/scenarios/freesn_demos.py approach
python examples/scenarios/freesn_demos.py reconfigure
mjpython examples/scenarios/freesn_demos.py close --view   # macOS viewer
```

`--pace` sets the viewer's wall seconds per simulated second. The default is
real time, and ten times slower for the 80 mm/s approaches. The overlay names
the run. When a run ends, its window holds the final state until you close
it. `reconfigure` plays its three moves in one window. `approach` runs three
scenes, each in its own window in turn, and prints
each run's results before its window holds.

- **`node`**: one node and two struts. Both dock as `driven_fixed`, snapped
  to nominal. Strut 0 drives forward at full wheel effort for 1 s, about
  22.9 mm on the shell, and strut 1 turns in place by about 0.87 rad. Both
  follow their measured wheel rates. Then both lift their magnets at
  0.87 mm/s. Each connection is released 3.45 s later, when h passes 3 mm,
  and neither strut docks again.
- **`triangle`**: three nodes and three struts in an equilateral triangle
  (edge 2D = 187 mm, 60° between the two struts on each node). The two struts
  on node 0 drive at full effort for 1.5 s, which turns the triangle about
  0.571 rad about node 0, with peak weld force about 0.016 N and no release.
- **`close`** *(idealised)*: node A, placed `fixed`, and node B 2D = 187 mm
  away, free. A strut docked on A 0.6 rad off the A–B line drives on its
  wheels so its free end swings toward B. It runs at half effort, then at
  15 % within 0.15 rad of the line, so the free end peaks at about 24 mm/s
  and arrives at about 7 mm/s, well under the 50 mm/s acceptance speed. It
  auto-latches on B after about 4.4 s, at a seat gap of 0.2 mm and a tilt
  just under 0.1 rad. The latch keeps its measured pose
  (`nominal_alignment_withheld`), because snapping would move a strut already
  docked on A. Lifting the B end's magnets then releases that connection
  3.45 s later, and the strut stays on A. A is fixed because with A free,
  driving around it mostly turns A the other way, conserving angular
  momentum.

  The scene is idealised. The papers list no motion for connecting a strut
  to a second node. On the modelled geometry the leading caster would block
  a sweep onto node B, which is why the casters do not collide with node
  shells (above).
- **`approach`**: a free node and a free strut, given one initial twist
  toward it on a line 15° off the node's radius, so it misses the centre.
  - At 10 mm/s the strut latches where it arrives. The attachment normal is
    the direction of its apex at the latch, which is not the point it was
    aimed at. Alone, it snaps to nominal, and the seat gap settles to zero.
  - At 80 mm/s the relative-velocity criterion refuses every step the apex
    spends in the seat and tilt tolerances before it touches the shell. The
    impact then absorbs its speed, and it latches about 5 ms later at about
    46 mm/s, below the 50 mm/s limit. This is what the acceptance policy
    says should happen.
  - In a fly-by at 80 mm/s, the strut passes the node along its own x, 2 mm
    off the shell: inside the seat tolerance, with its wheels clear. It is
    refused on all 155 steps inside the tolerances, touches nothing, and
    never latches.
- **`reconfigure`** *(idealised)*: three struts migrate, one after another,
  across a fixed strip of five nodes (below).

### Reconfigure

Five nodes form a strip of three equilateral triangles with 187 mm (2D)
edges, in one plane. A, B and C lie along the bottom, D sits over A–B and E
over B–C, giving seven edges: A–B, B–C, A–D, B–D, B–E, C–E and D–E. Three
struts start on A–B, B–C and B–D.

**A migration.** A strut holds its upper end on node P and releases its
lower end from node Q:

1. It lifts the lower end's magnets at the rated 0.87 mm/s. After 3.45 s the
   magnet height passes 3 mm, and the interim rule releases the connection.
   The lift goes 0.5 mm further and stops there; the lift's friction holds
   it.
2. It drives on P to swing the free end 60° about P toward node R: at half
   wheel effort, then at 15 % within 0.15 rad of R. The free end peaks at
   about 25 mm/s and arrives at about 7 mm/s, against the 50 mm/s acceptance
   speed. The swing's direction and the sign of the wheel effort come from
   the attachment's measured x axis.
3. The magnets stay lifted until the free end has swung 20° from Q, so the
   `magnet_lifted` guard keeps it from latching on Q again. They are then
   lowered at the rated speed, reaching h = 0 before the free end nears R.
4. The free end auto-latches on R, inside the seat and tilt tolerances. The
   latch keeps its measured pose (`nominal_alignment_withheld`), because the
   strut still holds P.

Each migration takes 10.7 s and reports, in order, `UndockCommitted`,
`AssemblySplit`, `DockCommitted` and `AssemblyMerged`. The release before
them is reported as `ConnectorOverloaded(quantity="magnet_height")`.

**The sequence.** A swing from edge P–Q to P–R sweeps the free end across
the triangle P–Q–R, so the target edge P–R must be free, and so must the
third edge, Q–R. A strut on Q–R would be cut into: in MuJoCo the swinging
strut's casters reach 9 mm into its body at 20° and 40° into the swing.

On the four-node rhombus first asked for, two triangles sharing A–B, three
struts on its five edges leave no three-move sequence that changes the
topology without one strut undoing its own move. The strip has a third
triangle, so each strut can migrate exactly once:

| Move | Strut | Holds | Swings | Topology after |
|---|---|---|---|---|
| start | | | | A–B, B–C, B–D |
| 1 | `strut_1` | C | B → E | A–B, B–D, C–E |
| 2 | `strut_2` | B | D → E | A–B, B–E, C–E |
| 3 | `strut_0` | A | B → D | A–D, B–E, C–E |

Before each move the third edge of its triangle is free: B–E, D–E and B–D,
in turn. A static sweep of each move in MuJoCo, with the other two struts in
place, keeps at least 5.45 mm between the swinging strut and them. On the
held node the swinging attachment never comes nearer than 60° to another
one, above the 1.012 rad minimum separation.

**What it shows.** In each migration:

| | Value |
|---|---|
| Released at | 3.001 mm magnet height |
| Latched at | seat gap 0.20 mm, tilt 0.0998 rad |
| Free end at the latch | 7.25 mm/s |
| Peak free-end speed | 25.4 mm/s |
| Magnet height at the latch | −0.02 mm |
| Latches back on the node it left | none |

There are no other overloads. The command line prints every release,
undock, split, dock (with its attachment point) and merge, and the topology
after each move. With `--view` the overlay names the move in progress.

**Idealised, for the same reasons as `close`.**
- The papers list no motion for disconnecting a strut and connecting it to
  another node.
- On the modelled geometry, a leading caster would block a sweep onto a
  node. This is why the casters do not collide with node shells (MuJoCo
  model, above).
- The fixed nodes are a staging simplification: they stand in for the rest
  of a structure that would hold the nodes still while one strut moves.
  With free nodes, driving round P would mostly turn P the other way,
  conserving angular momentum, as `close` shows.

## Tests

- `tests/test_freesn_example_pack.py`: the published figures, the geometry
  derived from the URDF, the drive conventions and the wheel naming, the
  corrected lift and wheel axes, the MJCF, and capacity, separation and the
  grid on the mock.
- `tests/test_freesn_demos.py`: runs the demos and holds them to the figures
  above, including T-RO Eq. 7 and, for `close` and `approach`, the acceptance
  tolerances, the realisation and alignment recorded, and the releases. For
  `reconfigure`, it checks:
  - the event order in each migration;
  - the topology after every move;
  - that the only overloads are the magnet-height releases;
  - that no strut latches again on the node it left;
  - each latch's tolerances, speeds and magnet height.
- `tests/test_freesn_contacts.py`: the casters' collision bits, a caster on a
  floor plane, and no contact between a caster and a shell.
- `tests/test_freesn_gravity.py`: gravity on, a node placed `fixed`
  (`ModulePlacement.fixed`, `backends.md`), the welds at the recommended
  5 ms time constant.
  - One strut hangs below the node and one sits on its side. Both hold, with
    each weld carrying its strut's weight: 4.2 N in tension, or in shear with
    the weight's moment about the apex. Both then slide backward on their
    wheels for 1 s with no overload, release or separation clamp, and settle
    within 0.1 mm of the wheel odometry. Forward, they would close on each
    other and stop at the 1.012 rad separation.
  - With the hanging strut alone, gravity pulls its connected magnet array
    toward the release for 30 s. The magnet height must drift less than
    25 µm, the 0.1 mm-per-120 s bound scaled to the hold, since the creep is
    a steady rate (it drifts about 1.5 µm). At full effort the lift must then
    still move at 0.87 mm/s in both directions, within the array's weight
    (1 %).
  - A session stepping at 2 ms warns that the strut needs 1 ms or less; at
    1 ms and 0.5 ms it does not.

## Limitations

- The CAD is a reconstruction with estimated dimensions (above), not
  FreeSN's own.
- The magnetic hold is a constraint, and the interim release is a threshold
  (above). F(h), slip under shear and torsion, and the wheels' share of the
  normal load wait for Phase 5.
- The sensor-grid orientation and labels are unknown (above).
- The lifts' worm gears are modelled with MuJoCo's soft friction loss, which
  creeps slowly under any load below its limit (6 µm in 120 s for a hanging
  array). It needs a timestep of 1 ms or less (above). The wheels' worm
  gears are damped joints, so a large enough load still back-drives them
  slowly. Under `driven_fixed` the wheels carry no
  load.
- The demos run without gravity and without a floor. `close` and
  `reconfigure` are idealised (above).
- The casters do not collide with node shells (above).
- Acceptance tolerances are not measured on hardware.
