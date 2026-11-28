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
  42-sensor node, the strength tests, Table I and the drive kinematics
  (Eq. 7).
- The public Onshape document for the two assemblies, exported to URDF. Its
  notes are in `Claude outputs/freesn_reference/onshape-freesn-notes.md`
  (local, gitignored, with the papers).

Where the papers differ, the T-RO value is used (`continuous_docking.md`
§14.1).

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

The URDFs and meshes are kept as exported. The two places where the pack
departs from them are listed next.

### Departures from the URDF

**Root links.** Onshape adds an empty `root` link with a fixed joint to the
real body. A surface connector must sit on the module's root link (§3.2:
the mock reports every link at the module pose), so the node's root link is
`node_shell` and the strut's is `strut_body`. The `root` links and their fixed
joints are left out of the module types and mappings. The MJCF has no `root`
body.

**Lift axes.** The URDF's lift joints point inward: `dof_lift_upper` moves
along the strut's −z and `dof_lift_lower` along +z, so a positive position
retracts the magnets away from their node. That contradicts the URDF's own
limits. The CAD notes say that positive lift protrudes the magnets and that
h = −q, and limits of −10 to +15 mm then give h ∈ [−15, 10] mm, the range
in both papers' Table I. Read with the exported axes, the same limits would
give [−10, 15] mm. The module type and the MJCF therefore use outward axes,
+z for `dof_lift_upper` and −z for `dof_lift_lower`, so that
h = `magnet_height_offset_m` − q with an offset of 0. The URDF is not edited,
and `test_the_lift_protrudes_toward_the_node_so_the_magnet_height_is_minus_q`
pins both facts.

## Geometry

Every length below comes from the URDF (wheel joint origins and axes), the
`strut_body` mesh (casters) and the papers (shell and wheel diameters).

| Quantity | Value | How |
|---|---|---|
| Shell radius R | 60 mm | 120 mm diameter, both papers; the shell mesh agrees |
| Wheel radius r | 10 mm | 20 mm wheels, both papers; the wheel meshes agree |
| Wheel centres | y = ±28 mm, z = ±29.3348 mm | URDF joint origins |
| Strut centre to node centre D | 93.491 mm | a seated wheel centre is R + r = 70 mm from the node centre: D = 29.3348 + √(70² − 28²) mm. The casters give the same D to 0.1 µm. The CAD notes give about 93.5 mm. |
| Connector (apex) | z = ±33.491 mm on `strut_body` | D − R. This is the shell-contact apex (`contact_upper`/`contact_lower` in the CAD), where §4.1 puts the point connector |
| Wheel contact points | y = ±24 mm, 23.6° from the strut axis | the point at R on the line from the node centre to each wheel centre |
| Track `track_m` | **48 mm** | the distance between the two contact points: 2R · 28/70. This is T-RO's l_w and the CAD's "wheel contact chord". The axle spacing, 56 mm, is not the track. |
| Casters | 4 mm spheres at x = ±26 mm, z = ±35.01 mm | fitted to the `strut_body` mesh (residual under 1 µm); 8 mm caster balls in both papers |

### Connector frames and the drive conventions

The differential model (`continuous_docking.md` §11) works in the attachment
frame. Its z axis is the outward normal and its x axis is the point
connector's x axis projected onto the tangent plane. Forward is +x, the
left wheel is on +y, and the spin is positive when the right wheel is faster.

From the URDF's axes, a positive rate of any of the four wheel joints rolls
a seated strut along its own −x. Both connectors therefore have their x axis
along the strut's −x. `upper` has rpy (0, 0, π) and `lower` has rpy (0, π, 0),
which also turns its z axis to the docking axis. With these frames, the
CAD's `*_left` wheel is on the attachment's +y at both ends, and equal
positive rates drive forward. `surface_drive` names the CAD's left and right
joints as they are.

The CAD notes say that a positive rate drives the vehicle along "+X of its
vehicle frame", and T-RO says that the lower vehicle frame is parallel to the
strut frame. Read together, these give the opposite sign to the exported
axes. The pack follows the URDF axes, and
`test_the_left_wheel_is_on_the_attachment_y_and_a_positive_rate_drives_x`
checks the convention from the URDF directly.

### Forward speed: a known gap in the drive model

T-RO Eq. 7 gives a vehicle's angular rates about its node:

```text
forward  = r (w_l + w_r) / sqrt(4 R^2 - l_w^2)
steering = r (w_r - w_l) / l_w
```

`differential_slide_command` takes the forward speed as r(w_l + w_r)/2 at the
shell, an angular rate of r(w_l + w_r)/(2R). It reads the steering rate
exactly as Eq. 7 does once `track_m` = l_w = 48 mm. The forward rate, though,
is low by the factor ρ/R = √(1 − (l_w/2R)²) = 0.917. The contact points are
ρ = 55 mm from the axis the strut turns about, not R = 60 mm, so the real strut
covers about 9.1 % more ground than the model integrates.

Two parameters cannot fix both rates while `track_m` is the contact chord.
Setting `wheel_radius_m` = rR/ρ and `track_m` = l_w R/ρ would reproduce Eq. 7
exactly, but then the track would not be the contact chord. The pack keeps
the physical values, r = 10 mm and `track_m` = 48 mm, as Phase 4 asked. A
sphere-aware drive model (one that knows R, or a contact radius) would close
the gap. It is recorded here and in the pack metadata (`forward_speed_note`)
for review.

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
| `surface_drive` | differential, that end's left and right wheels, r = 0.01 m, track 0.048 m | above |

The descriptive `limits` repeat the break limits on both types.

## MuJoCo model

`assets/mujoco/freesn_node.xml` and `freesn_strut.xml` keep the Onshape
meshes as visuals only and collide with primitives:

- the shell: one 60 mm sphere;
- the wheels: cylinders of radius 10 mm and half-width 3 mm about each
  wheel joint's axis. Seated, each rim touches the shell at its contact
  point;
- the casters: four 4 mm spheres, which also touch the shell when seated;
- the strut body: a cylinder of radius 36 mm and half-height 15 mm,
  inscribed in the 44-to-28 mm bicone, for contact between struts. It stays
  at least 26 mm clear of a seated node.

The magnet arrays have no collision geometry. The magnetic hold is the
runtime connection, and at h = 0 their faces would otherwise press on the
shell. Under `driven_fixed` the core excludes the strut body and that end's
wheels from colliding with the shell (A4), so the wheels spin freely and
their measured rates drive the slide.

The wheel joints are continuous (unlimited hinges). Each worm-gear drive is a
damped joint driven by a bounded effort, so its steady rate is effort over
damping. A wheel's 2.0944e-4 N·m over 1e-4 N·m·s is 2.094 rad/s, the 20 RPM
no-load rated speed. A lift's 0.087 N over 100 N·s/m is 0.87 mm/s, the T-RO
rated lift speed. Both joints are effort-controlled, which is what the MuJoCo
adapter supports, and the module type's `max_effort` and `max_velocity`
limits state those figures. Masses and inertias are the URDF's: 310 g per
node and 430 g per strut (T-RO).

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

`examples/scenarios/freesn_demos.py` runs two scenes on MuJoCo with gravity
off (the modules float on free joints, and there is no floor):

```bash
python examples/scenarios/freesn_demos.py node
python examples/scenarios/freesn_demos.py triangle
mjpython examples/scenarios/freesn_demos.py triangle --view   # macOS viewer
```

- **`node`**: one node and two struts. Both dock as `driven_fixed`, snapped
  to nominal. Strut 0 drives forward at full wheel effort for 1 s (about
  21 mm on the shell), and strut 1 turns in place (about 0.87 rad). Both
  follow their measured wheel rates. Then both lift their magnets at
  0.87 mm/s. Each connection is released 3.45 s later, when h passes 3 mm,
  and neither strut docks again.
- **`triangle`**: three nodes and three struts in an equilateral triangle
  (edge 2D = 187 mm, 60° between the two struts on each node). The two struts
  on node 0 drive at full effort for 1.5 s, which turns the triangle π/6 about
  node 0, with peak weld force about 0.014 N and no release.

`tests/test_freesn_demos.py` runs both demos and checks them against the
figures above. `tests/test_freesn_example_pack.py` checks the pack: the
published figures, the geometry derived from the URDF, the drive
conventions, the MJCF, and capacity, separation and the grid on the mock.

## Limitations

- The magnetic hold is a constraint, and the interim release is a threshold
  (above). F(h), slip under shear and torsion, and the wheels' share of the
  normal load wait for Phase 5.
- The forward speed of a wheel-driven slide is 8.3 % lower than T-RO Eq. 7
  (above).
- The sensor-grid orientation and labels are unknown (above).
- The worm gears are modelled as damped, back-drivable joints. Under
  `driven_fixed` the wheels carry no load, so this matters only for
  `static_fixed`.
- The scenes run without gravity and without a floor.
- Acceptance tolerances are not measured on hardware.
