# Robot Pack format 0.1

This document is the implemented format 0.1 contract for Robot Packs. The broader
architecture in `archive/HANDOFF.md` is a roadmap; when examples differ, this document
and the typed models in `src/modsim_robotics/robot_packs/schema.py` describe the code that
currently runs.

Format 0.1 covers structural authoring, persistence, validation, and the
connector semantics consumed by the runtime. The separate URDF importer can
generate a draft format-0.1 pack and source-name mapping. Format validation
still does not launch a simulator or prove that a backend can execute a pack;
that is verified by a runtime session and backend-specific tests.

## Implementation status

Implemented now are the strict split-document loader and schema, authoring and
simulation validation profiles, deterministic new-directory export,
transactional in-place save, URDF-to-draft-pack import, Studio editor surfaces,
backend-neutral fixed/compliant/hinge connection semantics, fixed dock/undock
execution under the mock backend, fixed plus hinge constraints under the
optional MuJoCo backend, and point-to-surface connectors (schema, validation,
and runtime semantics on the mock backend; see `docs/continuous_docking.md`).

The current Isaac Sim adapter loads single-link URDF assets and rooted trees
with fixed, revolute, or continuous joints through `RuntimeSession`. It reports
measured link poses, velocities, and angular joint state; advances physics
with gravity and optional ground; and confirms measured-pose fixed docking
joints before logical commit. Studio and the Runtime Inspector can select
Isaac through its dedicated interpreter and live runtime host. The same
seven-module scripted Driver-to-Snake route runs under Mock, MuJoCo, and Isaac;
its root-kinematic staging remains distinct from the MuJoCo-only physical
wheel-driven variant. The two online SMORES demos can also use Isaac's bounded
effort interface and explicit temporary wheel/contact profile, including a
measured-contact longitudinal tire-slip law. Internal normal-load data does not
become public contact-force feedback. The profile does not alter source URDF,
semantic YAML, or this pack format. Interpreter paths
and launch settings are session-local. Other Isaac connection kinds,
position/velocity commands, and constraint-force feedback remain deferred; see
[the backend contract](backends.md#isaac-sim-development).

Still deferred are the remaining Isaac Sim features listed above, capability
execution, actuator and transmission catalogs, position/velocity command implementations,
validator-level cross-checking of authored source names against referenced
URDF files, complete backend-mapping resolution in MuJoCo, and simulation
support for compliant and `custom` physical connections. MuJoCo also supports
`ball` connections. The runtime accepts backend-neutral bounded joint commands.
MuJoCo and Isaac implement `effort`; MuJoCo runs the authored physical SMORES-EP
and one-plane M-Blocks
demonstrations.

## Directory layout

A Robot Pack is a self-contained directory with a fixed root manifest name:

```text
my_robot_pack/
  robot_pack.yaml
  assets/
    urdf/
    meshes/
    mujoco/
    isaac/
  specs/
    module_types.yaml
    connector_types.yaml
    capabilities.yaml
  mappings/
    urdf_mapping.yaml
```

All YAML documents require `schema_version: "0.1"`. Referenced paths:

- are relative to the pack root;
- use `/`, including on Windows;
- cannot be absolute, home-relative, or contain `..`;
- cannot contain control characters;
- must resolve inside the pack;
- cannot give the same path both an asset and document role.

Asset trees must contain regular files and directories only. Symlinks, FIFOs,
sockets, and device entries are rejected so that a pack remains self-contained.
The pack root, root manifest, and referenced YAML documents also cannot be
symlinks.

Identifiers use lower snake case, begin with a letter, and are at most 64
characters. Pack versions use semantic version syntax such as `0.1.0`.

## Local user library

The wheel bundles the small Generic Cube example. `modsim-robotics setup` materializes
it as an ordinary self-contained pack in the user library, with this layout:

```text
~/.modsim/
  config.toml
  robot_packs/modlab/generic_cube/0.1.0/
  catalog/
  cache/downloads/
  workspaces/
```

Home resolution uses this order: an explicit `--home PATH`, `MODSIM_PATH`, the
legacy `MODSIM_HOME` setting, then `.modsim` in the user's home directory.
`MODSIM_PATH` names the ModSim data home; it is separate from the executable
search `PATH`. Importing ModSim, displaying command help, and installing the
Python package do not create this directory. Setup is explicit and needs no
network or simulator dependency.

A newly created `config.toml` locates the installed RobotPack library:

```toml
schema_version = 1

[paths]
robot_packs = "robot_packs"
```

The configured library directory resolves relative to the selected ModSim home
or can be an absolute directory. Setup seeds Generic Cube under
`<library>/modlab/generic_cube/0.1.0/`. Configuration locates the library; it does
not select a robot for launch. Repeated setup preserves existing configuration
bytes. A legacy configuration without `[paths].robot_packs` uses the standard
`robot_packs` library directory; a legacy `[defaults].robot_pack` is ignored.

Setup validates the starter with the simulation profile before placing it in
the library. Repeating setup preserves an existing valid starter, extra files,
and configuration. An invalid existing pack causes an error and remains
untouched. The library path does not change the Robot Pack schema: loaders and
backends still receive a pack directory. Copy packs into a workspace when
developing a variant that should have its own identity or version.

Use `modsim-robotics pack list` to list installed pack IDs, versions, and paths.
The CLI commands `runtime`, `run`, `dock`, `views`, `pack inspect`, and
`pack validate` require an explicit pack selector, supplied positionally or with
`--pack`. A name such as `generic_cube` resolves in the configured library;
`generic_cube@0.1.0` requests a specific version. Multiple matches cause an
ambiguity error rather than selecting the newest version automatically. Use a
version-qualified name or an explicit path to disambiguate.

An absolute path or a relative path such as `./my_robot_pack` bypasses library
configuration. `--home PATH` selects the home for library lookup. The standalone
`modsim-robotics-studio` launcher accepts the same selectors and home selection.
`modsim-robotics studio` and `modsim-robotics-studio` open a blank Builder when no
selector is supplied. That authoring window can create a pack from URDF or open
an existing directory without initializing a library. A supplied selector still
resolves the chosen name or path. The pack-reading and runtime commands listed
above still reject an omitted selector even when only the starter is installed.
There is no implicit default robot, and these commands never run setup implicitly.

Setup prints shell configuration guidance but does not edit a shell profile or
persist environment variables. Users can export `MODSIM_PATH` in their shell's
startup file, or set a Windows user environment variable. The Python pack loader
and runtime APIs continue to receive explicit pack data and filesystem context.

`catalog/` and `cache/downloads/` reserve locations for future library tooling;
there is no remote catalog or pack download command yet. The installed package
contains application code, while this user directory contains local data.

## Custom metadata

Format 0.1 provides a `metadata` mapping on the root manifest, every connector
instance, and every connector-type definition. Use it for project- or
hardware-specific data that does not yet have a normative Robot Pack field.
Metadata values may be JSON-compatible strings, finite numbers, booleans,
nulls, lists, or nested mappings. A metadata mapping may contain at most 128
fields. Field names must begin with a letter, be at most 128 characters, and
may then contain letters, numbers, `_`, `.`, `:`, or `-`.

```yaml
metadata:
  hardware.revision: EP-4
  manufacturer: ModLab
  calibration:
    encoder_offsets_rad: [0.0, 0.012, -0.008]
  experimentally_verified: false
```

Custom data must be placed under `metadata`; arbitrary sibling fields remain
forbidden by the strict schema. Metadata is descriptive and is preserved by
load, Studio editing, Save, and Export As, but it does not alter validation or
runtime behavior unless a future consumer explicitly interprets a field.

## Units and directions

All physical values use SI units. Units are carried in field names:

- position: metres (`_m`) or radians (`_rad`);
- linear velocity: metres per second (`_m_per_s` or `_m_s`);
- angular velocity: radians per second (`_rad_per_s`);
- force: newtons (`_n`);
- torque or moment: newton-metres (`_nm`);
- stiffness: newtons per metre (`_n_per_m`) or newton-metres per radian
  (`_nm_per_rad`).

Display preferences do not change this persistence contract. Studio's physical
quantity controls convert compatible explicit inputs and selected display units
before updating the pack. This covers module mass, joint limits, connector
rules and poses, and the built-in cubic-lattice recipe. Context determines
whether a scalar joint effort is force or torque. Positions and orientations
still persist as `xyz_m` and `rpy_rad`; runtime poses use quaternions.
Python authoring can use `PoseSpec.from_rpy(..., length_unit="mm", angle_unit="deg")`
for the same conversion. Format 0.1 YAML retains numeric SI fields and does not
accept a global unit override or unit-bearing strings in those fields.

`rpy_rad` uses URDF fixed-axis roll, pitch, and yaw:
`Rz(yaw) Ry(pitch) Rx(roll)`. Runtime `Transform` orientations use unit
quaternions in scalar-first `(w, x, y, z)` order. Euler angles are an authoring
representation; runtime rotation composition operates on quaternions. See
[Units and orientation](explanation/units-and-orientation.md) for the conversion
boundaries and current editor coverage.

`xyz_m` and `rpy_rad` are three-element vectors. Joint, docking, approach, and
hinge axes are three-element unit vectors. Joint axes follow URDF semantics and
are expressed in the source joint frame. Connector docking and approach axes
are expressed in the connector's parent-link frame. A physical hinge axis is
instead expressed in **each endpoint connector frame**; the two mating types
must declare identical hinge geometry.

Physical numeric fields accept YAML numbers, including integer literals, but
reject booleans and quoted numeric strings.

An explicit YAML `null` means “known to be unknown.” Missing optional authoring
data and explicit unknown limits produce warnings in the `authoring` profile
and errors in the `simulation` profile when required by a declared control
mode.

## Root manifest

```yaml
schema_version: "0.1"
id: my_robot
name: My Modular Robot
version: 0.1.0
description: Optional description.
metadata:
  hardware.revision: prototype_a

model_views:
  - id: module_topology
    name: Module Topology
    builder: module_topology_graph
    modes: [runtime]
    default: true
    configuration: {}

assets:
  urdf:
    base_module: assets/urdf/base_module.urdf
    tool_module: assets/urdf/tool_module.urdf
  mesh_directories:
    robot_meshes: assets/meshes
  mujoco: {}
  isaac_usd: {}
  thumbnails: {}

specs:
  modules: specs/module_types.yaml
  connectors: specs/connector_types.yaml
  capabilities: specs/capabilities.yaml

mappings:
  urdf: mappings/urdf_mapping.yaml
```

Asset catalogs are keyed, so a pack can contain multiple module types and
multiple mechanical assets:

- `urdf` is required and contains at least one file.
- `mesh_directories` contains directories copied as part of the pack.
- `mujoco`, `isaac_usd`, and `thumbnails` contain optional files.

Catalog keys are stable asset IDs. Paths must be unique across all catalogs.
A `ModuleType.asset_ref` always names an entry in `assets.urdf`. A backend
mapping declares which mechanical catalog its asset references use.

## Model-view recipes

The optional root-manifest `model_views` sequence declares named recipes for
generating reusable model views. A recipe configures a registered builder; it
does not store graph nodes, edges, poses, or other generated results in the
Robot Pack. Builders derive those results from the Robot Pack and, for live
views, the current runtime state.

Omitting this sequence is valid for authoring and core/headless simulation.
Studio's Runtime Inspector requires a runtime-enabled recipe because it
displays the generated representation. Its **Model view** selector supplies an
explicit recipe ID, so that recipe does not also need to be a default. A
standalone Inspector launch uses a default runtime recipe unless
`--model-view RECIPE_ID` selects one explicitly.

```yaml
model_views:
  - id: smores_topology
    name: SMORES Topology
    builder: module_topology_graph
    modes: [runtime]
    default: true
    configuration: {}
```

- `id` is the stable lower-snake-case recipe ID and must be unique within the
  Robot Pack.
- `name` is optional display text.
- `builder` is the stable ID of a model-view builder registered with the
  factory. Schema validation checks the ID syntax but does not require the
  corresponding optional plugin to be installed.
- `modes` is a non-empty, duplicate-free sequence containing `authoring`,
  `runtime`, or both. Omitting it selects `runtime`.
- `default` is a presentation hint for clients choosing which compatible view
  to open first. It defaults to `false`; format 0.1 permits multiple defaults.
- `configuration` is a builder-specific, JSON-compatible mapping with the same
  128-field bound and portable field-name rules as custom metadata. Unknown
  configuration keys are preserved for the selected builder to interpret.

`module_topology_graph` is the first generic builder. It represents every
module instance as a node and every active docked connection as a distinct
edge, including disconnected modules as isolated nodes. This invariant is not
a configuration option, and the initial builder currently accepts an empty
`configuration` mapping only. The result is generated dynamically, so docking
and undocking change the view without rewriting the Robot Pack YAML. Additional
generic or platform-specific builders can be registered without adding their
output to the canonical hardware state.

Studio's **Runtime → Add topology view** action adds a uniquely named generic
recipe to the in-memory `StudioProject`; it does not write the pack immediately.
The action marks the new recipe default only when the pack lacks an existing
runtime default. Saving the pack, including through **Save and start**, persists
that edit. Backend, demonstration, duration, and other launch selections remain
session settings rather than additions to the Robot Pack schema.

## Module types

Catalog IDs are YAML mapping keys and are not repeated inside each item:

```yaml
schema_version: "0.1"

module_types:
  base_module:
    name: Base Module
    asset_ref: base_module
    root_link: base_link
    mass_kg: 1.25
    joints:
      - id: wheel
        source_joint_name: wheel_joint
        type: continuous
        parent_link: base_link
        child_link: wheel_link
        axis: [0.0, 1.0, 0.0]
        control_modes: [velocity]
        limits:
          lower_position_rad: null
          upper_position_rad: null
          lower_position_m: null
          upper_position_m: null
          max_velocity_rad_per_s: 12.0
          max_velocity_m_per_s: null
          max_effort_nm: 0.8
          max_effort_n: null
    connectors:
      - id: front
        connector_type: magnetic_face
        parent_link: base_link
        frame: null
        local_pose:
          xyz_m: [0.05, 0.0, 0.0]
          rpy_rad: [0.0, 0.0, 0.0]
        docking_axis: [1.0, 0.0, 0.0]
        approach_axis: [1.0, 0.0, 0.0]
        metadata:
          face_label: front
          electrical_channels: 4
    capabilities: [dock, undock]
```

Module rules:

- At least one module type is required.
- Joint and connector IDs are unique within their module type.
- `asset_ref`, connector types, and capabilities must resolve to their catalogs.
- A capability's required connector types must be present on the advertising
  module.
- A connector needs `frame`, `local_pose`, or both.
- `max_timestep_s` (optional, positive, omitted when null) is the largest
  physics timestep at which the module type's simulation assets behave as
  authored, for example because a solver time constant in its MJCF must stay
  at least twice the step. A session whose backend steps more coarsely warns
  (`backends.md`). FreeSN's strut declares 0.001 s (`freesn.md`).

Joint types are `fixed`, `revolute`, `continuous`, `prismatic`, `floating`, and
`planar`. Revolute, continuous, prismatic, and planar joints require a unit
axis. Fixed and floating joints forbid an axis. Only revolute, continuous, and
prismatic joints support scalar control modes and limits in format 0.1.

Angular joints use the `_rad`, `_rad_per_s`, and `_nm` limit fields. Prismatic
joints use `_m`, `_m_per_s`, and `_n`. Continuous joints cannot define angular
position bounds. Control modes are `position`, `velocity`, and `effort`.
Actuator and transmission catalogs are not part of format 0.1; imported
transmission declarations are not represented rather than being stored as
unresolvable string references.

`control_modes` declares which command values a runtime is allowed to send to
that joint; it does not promise that every backend implements every declared
mode. The current MuJoCo adapter accepts `effort` commands and enforces the
corresponding unit-bearing joint limit before applying them. Position and
velocity modes remain schema vocabulary for future adapters/controllers.

## Connector types

```yaml
schema_version: "0.1"

connector_types:
  magnetic_face:
    name: Magnetic Face
    active: true
    gender: hermaphroditic
    compatible_with: [magnetic_face]
    allowed_orientations:
      mode: discrete
      values_rad: [0.0, 1.5707963267948966, 3.141592653589793]
    acceptance_region:
      shape: box
      position_tolerance_m: 0.006
      orientation_tolerance_rad: 0.13962634015954636
      max_relative_velocity_m_s: 0.05
    physical_connection:
      constraint: fixed
      compliance: null
    limits:
      max_normal_force_n: 90.0
      max_shear_force_n: 40.0
      max_bending_moment_nm: 1.8
    supports_undocking: true
    docking_policy:
      auto_latch: false
      alignment: measured
      redock_cooldown_s: null
      break_force_n: null
    metadata:
      interface.standard: smores_ep
```

`docking_policy` is optional runtime behaviour rather than mechanical
description, so omitting it is identical to the defaults shown above:

- `auto_latch` latches as soon as acceptance is satisfied, without an explicit
  dock command. Passive connectors such as permanent magnets are usually
  auto-latching; commanded connectors are not.
- `alignment` is `measured` or `nominal`. `measured` freezes the observed
  relative pose; `nominal` snaps the connector frames coincident with the
  matched discrete orientation, which prevents pose drift accumulating over
  repeated reconfiguration.
- `redock_cooldown_s` is the minimum time a connector stays free after undocking
  or a failed dock.
- `break_force_n` releases the connection when the measured constraint force
  exceeds it. Null means the connection never breaks under load.
- `break_limits` (optional) releases the connection when one axis of the
  measured wrench exceeds its limit. It uses the `limits` field names plus
  `max_torsion_moment_nm`. Unlike `limits`, which is descriptive datasheet
  data and never breaks a connection, `break_limits` is consumed by the
  runtime. `max_normal_force_n` there limits tension (pull-off) only;
  compression never breaks a connection. Moment limits require a backend
  that reports constraint moments.
- `magnet_release_height_m` (optional, point connector types only) is an
  **interim** release rule. A connection is released once the point side's
  magnet height, read from its connector's `magnet_height_joint`, exceeds
  it, and a dock is refused while it does. It stands in for the magnet force
  curve F(h), which replaces it in Phase 5 (`continuous_docking.md` §8.2).
  FreeSN declares 3 mm.

`docs/docking_semantics.md` describes how the runtime evaluates these fields.
The optional `metadata` and `docking_policy` mappings are independent: custom
descriptive fields are preserved without changing docking behaviour, while the
typed policy fields are consumed by the runtime.

Connector genders are `male`, `female`, `hermaphroditic`, and `genderless`.
Orientation mode is either:

- `discrete`, with one or more unique `values_rad`; or
- `continuous`, with an empty `values_rad` list.

Acceptance shapes are `box`, `sphere`, and `cylinder`. Format 0.1 fully models
`fixed`, `compliant`, and `hinge` connection intent. A compliant connection
requires at least one positive stiffness:

```yaml
physical_connection:
  constraint: compliant
  compliance:
    translational_stiffness_n_per_m: 10000.0
    rotational_stiffness_nm_per_rad: 1000.0
```

A hinge requires its shared axis and a positive anchor separation:

```yaml
physical_connection:
  constraint: hinge
  compliance: null
  hinge:
    axis: [0.0, 1.0, 0.0]
    anchor_separation_m: 0.04
```

`axis` is interpreted independently in each connector's local frame. The
backend constrains two corresponding points centred on the connector origins,
separated by `anchor_separation_m` along that axis. Two compatible connector
types must declare the same complete hinge specification; ModSim rejects a
conflicting pair rather than choosing one side. `hinge` is forbidden for every
non-hinge constraint, just as `compliance` is forbidden for every
non-compliant constraint.

The backend-neutral runtime and simulation-validation profile support hinge
intent. Backend support remains adapter-specific: MuJoCo executes it, while
the mock backend explicitly refuses it.

A ball connection names its pivot in connector A's frame:

```yaml
physical_connection:
  constraint: ball
  ball:
    anchor_m: [0.0, 0.0, 0.0]
```

`ball:` may be omitted while authoring, but the simulation profile then reports
the ball as unsupported. No backend executes `ball` yet: the mock refuses it.
`custom` may be recorded during authoring, and the simulation profile reports it
as unsupported because its parameters are not modelled.

`limits` also accepts `max_torsion_moment_nm`. It is optional and, unlike the
other three limits, not a simulation-profile completeness requirement.

### Surface connectors

A connector type is a point connector unless it declares
`interface: surface`. A surface connector mates with point connectors anywhere
on an analytic surface, and several point connectors can share it:

```yaml
connector_types:
  shell:
    interface: surface
    gender: genderless
    compatible_with: [magnet]
    allowed_orientations: {mode: continuous, values_rad: []}
    surface:
      shape: sphere                 # the only shape in format 0.1
      center_m: [0.0, 0.0, 0.0]     # in the connector frame
      radius_m: 0.06
      capacity: 12
      min_separation_rad: 1.0471975511965976
    physical_connection:
      constraint: fixed
  magnet:
    compatible_with: [shell]
    allowed_orientations: {mode: continuous, values_rad: []}
    physical_connection:
      constraint: fixed
      surface_realizations: [driven_fixed, ball, static_fixed]
```

`surface` is required with `interface: surface` and forbidden otherwise. For a
surface pair, `acceptance_region.position_tolerance_m` bounds the seat gap and
`orientation_tolerance_rad` bounds tilt from the surface normal.

**On a pair that includes a surface connector, `physical_connection.constraint`
must be `fixed`.** The constraint that actually runs is chosen at commit from
`surface_realizations`, in order, among those the backend supports, and is
recorded on the commit event; so `constraint: fixed` next to a `ball`
realisation is not a contradiction. `surface_realizations` is allowed only with
`constraint: fixed`; values are `driven_fixed`, `ball`, `static_fixed` and the
reserved `physical`. A pair that declares no list is realised as
`static_fixed`. When both types declare a list, the lists must be identical.

Validation rules for surface connectors:

| Code | Severity | Rule |
|---|---|---|
| `connector.surface_orientation_discrete` | error | a surface type's `allowed_orientations` must be continuous or omitted |
| `connector.surface_pair_invalid` | error | two surface types cannot be compatible |
| `connector.surface_constraint_invalid` | error | a surface pair must author `constraint: fixed` |
| `connector.surface_realizations_conflict` | error | two declared lists differ |
| `connector.surface_realizations_unused` | completeness | a list on a type with no surface partner |
| `connector.surface_realization_unsupported` | completeness | `physical` is listed |
| `connector.surface_not_on_root_link` | completeness | the mock backend cannot place a surface connector off the root link |
| `connector.magnet_height_joint_invalid` | error | not a prismatic joint of the module |
| `connector.magnet_release_on_surface` | error | a surface type declares `magnet_release_height_m` |
| `connector.magnet_release_without_height_joint` | completeness | a connector's type declares `magnet_release_height_m`, but the connector declares no `magnet_height_joint` |
| `connector.surface_drive_joint_invalid` | error | not a revolute or continuous joint of the module |

"Completeness" issues are warnings in the authoring profile and errors in the
simulation profile.

Point connector instances may declare surface-related fields:

```yaml
connectors:
  - id: upper
    connector_type: magnet
    parent_link: strut_body
    local_pose: {xyz_m: [0.0, 0.0, 0.03], rpy_rad: [0.0, 0.0, 0.0]}
    docking_axis: [0.0, 0.0, 1.0]
    magnet_height_joint: lift_upper   # prismatic; h = offset - joint position
    magnet_height_offset_m: 0.0
    surface_contact_links: [strut_body, wheel_left, wheel_right]
    surface_drive:
      model: differential
      left_joint: wheel_left
      right_joint: wheel_right
      wheel_radius_m: 0.01
      track_m: 0.056
```

`surface_contact_links` names the links of the module that touch a mated
surface. For a `driven_fixed` connection the runtime asks the backend not to
collide each of them with the surface link (`backends.md`,
`extra_contact_exclusions`); other realisations ignore it. Each entry must be a
link of the module (its root link, a joint's parent or child link, or a
connector's parent link), or validation reports
`connector.surface_contact_link_unknown` as an error. `surface_drive` describes how two wheels slide the connector over a
surface; the runtime does not yet feed it measured wheel rates.

## Capabilities

```yaml
schema_version: "0.1"

capabilities:
  dock:
    name: Dock
    kind: primitive_action
    description: Form a compatible connector connection.
    required_connector_types: [magnetic_face]
```

Capability kinds are `primitive_action` and `behavior`. Capability definitions
advertise semantic support; current tooling validates but does not execute them.

## Backend mappings

Mappings translate stable ModSim IDs and source names into names understood by a
backend or source format:

```yaml
schema_version: "0.1"
backend: urdf
asset_catalog: urdf

module_types:
  base_module:
    asset_ref: base_module
    link_map:
      base_link: base_link
      wheel_link: wheel_link
    joint_map:
      wheel: wheel_joint
    connector_frame_map: {}
    constraint_map: {}
```

- `asset_catalog` is `urdf`, `mujoco`, or `isaac_usd`.
- `asset_ref` names an entry in that catalog. It may be omitted for an URDF
  mapping, where the module type's URDF asset is the default.
- `link_map` maps source link names to backend link names.
- `joint_map` maps ModSim joint IDs to backend joint names.
- `connector_frame_map` maps ModSim connector IDs to backend frame names.
- `constraint_map` is reserved for backend constraint names.

Every manifest mapping entry must have exactly one corresponding loaded mapping
document, and its `backend` must match the manifest key. Simulation-profile
validation requires mapping coverage for every module type, root link, joint,
and connector that relies only on a named frame.

## Validation profiles

```bash
modsim-robotics pack inspect path/to/pack
modsim-robotics pack validate path/to/pack
modsim-robotics pack validate path/to/pack --profile simulation
modsim-robotics pack validate path/to/pack --output json
```

`authoring` is the default. It reports incomplete docking, joint, and mapping
metadata as warnings where continued editing is reasonable. Cross-reference,
schema, path, and asset failures are always errors.

`simulation` promotes completeness warnings to errors. It means “structurally
ready to attempt a simulator adapter.” `RobotPackValidator` does not run
physics, parse referenced URDF files, cross-check authored source names against
those files, or guarantee that a selected backend supports every requested
feature.

In Studio, F6 selects **Authoring Profile** and F7 selects
**Simulation Metadata (Structural)**. Both are generic pack checks: neither
requires a model-view recipe, resolves an installed builder, or selects the
backend and demonstration that a user intends to launch.

The separate **Runtime → Validate runtime** action, also accessible through
**Validate → Runtime Launch** (F8), checks that specific launch. It combines
simulation-profile results with backend dependency availability, configuration,
module/connector or platform-preset requirements, and generation of a supported
runtime model view. It never creates a physics backend or proves asset
compilation or scenario success. **Start simulation** repeats these checks,
saves confirmed document edits, and checks the saved files again before
starting the Inspector's execution owner. The full desktop workflow is
described in [the Studio contract](studio.md#author-and-run-in-one-window).

Issues include a stable code, severity, document, JSON-pointer-style path,
optional entity reference, and optional suggested fix. Invalid packs produce
CLI exit status 1; valid packs produce 0.

## Python loading, export, and save

```python
from pathlib import Path

from modsim_robotics.robot_packs import (
    RobotPackLoader,
    RobotPackValidator,
    RobotPackWriter,
    ValidationProfile,
)

loaded = RobotPackLoader().load(Path("path/to/my_robot_pack"))
report = RobotPackValidator().validate(
    loaded,
    profile=ValidationProfile.AUTHORING,
)
report.raise_for_errors()

exported = RobotPackWriter().write(
    loaded,
    Path("path/to/new_export_directory"),
)
```

`RobotPackWriter.write` is a canonical, non-destructive exporter:

- the destination must not already exist;
- the supplied destination cannot be a symbolic link;
- a complete export is staged, reloaded, compared with the source model, and
  then atomically published;
- declared assets are copied without following symlinks;
- source files are never modified.

`RobotPackWriter.update` is the explicit transactional in-place save operation
used by Studio. It stages and verifies a complete sibling copy, swaps the
existing directory only after verification, and attempts to restore the
original directory if publication fails.

Both operations produce deterministic YAML for a given model. Canonical writing
does not preserve comments, anchors, quote choices, or hand formatting.

Fields added to format 0.1 after its first release are written only when they
differ from their default. A pack that does not use them therefore saves
exactly as it did before they existed, and builds from before those fields
can still load it, although their models reject unknown keys. Each model
lists these fields in `omitted_at_default`. For the continuous-docking fields
these are:

- `interface` and `surface` on connector types;
- `ball` and `surface_realizations` on `physical_connection`;
- `break_limits` and `magnet_release_height_m` on `docking_policy`;
- `max_torsion_moment_nm` on connector limits; and
- `magnet_height_joint`, `magnet_height_offset_m`, `surface_contact_links` and
  `surface_drive` on module connectors.

A pack that sets any of these fields needs a build that knows them. A field
added to 0.1 later must be listed in the same way, or the format must change
version. `tests/test_writer.py` checks the generic cube, SMORES-EP and
M-Blocks packs against the pre-continuous-docking writer's output.

Model attributes and sequence fields are frozen, but keyed catalogs are
currently shallow-frozen Python dictionaries. Treat loaded models as read-only.
For programmatic edits, rebuild models through Pydantic validation and run
`RobotPackValidator` before export; the validator and writer both revalidate
their in-memory snapshots.

`StudioProject` provides strictly revalidated editing methods. Its `save()`
method calls the transactional in-place update, while `export()` writes a new
pack directory.

## Starting a SMORES-EP pack

Create the initial draft directly from a local URDF:

```bash
modsim-robotics pack init \
  --from-urdf path/to/smores_ep.urdf \
  --out path/to/smores_ep_pack
```

Add one or more `--asset-root path/to/local/assets` options when mesh references
cannot be resolved relative to the URDF. The importer parses link, joint,
geometry, mass, and limit data; copies resolvable local meshes; rewrites their
paths into the self-contained pack; resolves named and inline URDF solid-color
materials for Studio preview; and creates the initial URDF mapping. It refuses
to overwrite an existing destination or create a pack with unresolved mesh
references. Texture material references are detected but their image
dependencies are not yet copied or rendered.

Then open the draft in Studio or edit its YAML documents to:

1. Review the generated module ID, root link, joints, limits, and mapping.
2. Add connector instances, connector frames or poses, and docking and approach
   axes.
3. Define connector compatibility, orientation states, docking tolerances,
   physical connection intent, and known load limits.
4. Define advertised capabilities and their required connector types.
5. Run inspect, authoring validation, and then simulation-profile validation.
6. For a desktop run, switch to Studio's **Runtime** workspace, select the
   backend, demonstration, and runtime model view, then **Validate runtime** and
   **Start simulation**. Add a topology recipe explicitly if the pack lacks a
   suitable view; a headless experiment does not require that recipe.

`examples/robot_packs/generic_cube` is the minimal simulator-neutral format
reference. `examples/robot_packs/smores_ep` is a complete real-platform example
with an imported URDF, detailed visual meshes, collision proxies, four authored
connectors, capabilities, mapping, a runtime model-view recipe, and a
physics-oriented MuJoCo asset with tire/support contacts and effort-controlled
joints. The latter's contact and actuator parameters are explicitly provisional
simulation values rather than measured hardware specifications.

`examples/robot_packs/mblocks_3d` adds a 50 mm cubic-lattice example with six
face connectors and eight directed edge-hinge connectors. The hinge ports
distinguish X-normal and Z-normal approaches at the four XZ corners, allowing
the same moving cube to repeat +Y-plane quarter turns as its body orientation
cycles. They support the two-module primitive and composed twelve-module
one-plane physics route, but are not a complete three-dimensional M-Blocks edge
catalog; see `docs/mblocks_3d.md` for the implemented fidelity boundary.

`examples/robot_packs/freesn` is the continuous-docking example: a node with
a spherical `freesn_shell` surface connector, and a strut with two
`freesn_magnet` point connectors that each carry `magnet_height_joint`,
`surface_contact_links`, a differential `surface_drive`, per-axis
`break_limits` and the interim `magnet_release_height_m`. It was imported from
Onshape URDFs with `modsim pack init` and has a primitive-contact MuJoCo asset;
see `docs/freesn.md` for its derivations and known gaps.

Do not add proprietary or redistribution-restricted CAD, URDF, or mesh assets
to the repository until their distribution terms are confirmed. The included
SMORES-EP assets were explicitly authorized for repository collaborator access;
that authorization does not define a general policy for other robot assets.
