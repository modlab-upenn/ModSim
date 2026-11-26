# Backends

ModSim owns modular-robot semantics; a backend owns physics. This document
covers how backends are selected, what an adapter must provide, and how the
three available engines differ.

The default `pip install modsim-robotics` installation includes Studio and the
mock backend. Physics backends remain additional dependencies; install MuJoCo
with `pip install "modsim-robotics[mujoco]"`. The Studio backend picker can list
MuJoCo before it is installed; choose **Mock** for supported kinematic demos or
add MuJoCo before starting a physics run. Isaac Sim uses its own separately
installed Python environment and a dedicated runtime process.

## Selecting a backend

In Studio, open the Robot Pack and switch to **Runtime**. The **Backend** field
explicitly chooses the execution engine; it initially selects **MuJoCo**.
Select a demonstration and model view, then **Validate runtime** and
**Start simulation**. MuJoCo and Isaac Sim support a native 3D companion.
Selecting Isaac Sim also exposes **Isaac Sim Python**: select that environment's
Python executable with **Browse**, or set `MODSIM_ISAACSIM_PYTHON` as its default.
This interpreter choice is local to the Studio session, not Robot Pack data.
Changing the backend preserves the current duration, timestep, connectors, and
other scenario tuning; it updates the companion-viewer choice and invalidates
the previous readiness report. Changing the demonstration or clicking
**Reset demonstration settings** applies the demonstration's preset defaults.

Studio's preflight checks whether the selected backend's factory can be
imported, without constructing it, and checks the selected Isaac interpreter
when applicable. A pass does not prove that its mechanical
assets compile or that it supports every requested physical feature. Those
remain backend-loading and execution boundaries. See
[the Studio workflow](studio.md#author-and-run-in-one-window).

For registry-based selection in `create_backend()` and core sessions, the
resolution order is explicit argument, then `MODSIM_BACKEND`, then `mock`.
Studio and the Runtime Inspector pass an explicit backend choice; their
MuJoCo default therefore does not change the registry's mock fallback.

```bash
modsim-robotics backends                                   # what is registered and installed
modsim-robotics dock path/to/pack --backend mujoco
MODSIM_BACKEND=mujoco modsim-robotics dock path/to/pack    # applies to the whole run
```

Pack selection is separate from backend selection. After `modsim-robotics setup`,
`modsim-robotics dock generic_cube --backend mujoco` selects Generic Cube by ID
from the configured library. `pack list` shows installed IDs, versions, and paths.
Use `generic_cube@0.1.0` to specify a version or `--pack generic_cube` to supply
the selector as an option. Ambiguous names report an error; a missing selector
does not choose a default robot.

`--home PATH` selects the home explicitly; otherwise `MODSIM_PATH`, legacy
`MODSIM_HOME`, and `~/.modsim` are tried in that order. `[paths].robot_packs`
locates the library relative to that home or by an absolute directory. An
absolute pack path or one beginning with `./` bypasses library configuration.
Commands do not run setup implicitly.

Given a validated `loaded_pack` from `RobotPackLoader.load()` and the MuJoCo
extra, create a session and release its resources after use:

```python
from modsim_robotics import RuntimeSession, SceneSpec
from modsim_robotics.core.scene import WorldSettings

scene = SceneSpec.grid("generic_cube", 2, spacing_m=0.1).with_world(
    WorldSettings(gravity_m_s2=(0.0, 0.0, -9.81), ground=True, timestep_s=0.002)
)
session = RuntimeSession.create(loaded_pack, scene, "mujoco")
try:
    session.step(0.002)
finally:
    session.shutdown()
```

`RuntimeSession.create` accepts an adapter instance, a registered backend name,
or `None`.

**World settings and connection budgets live in the scene.** Gravity, the
ground plane and the physics timestep describe the world, not an engine, so
they travel in `SceneSpec.world` (`WorldSettings`) and every adapter reads them
from there. `None` means "use the backend's default". A backend that cannot
honour a setting (gravity on the kinematic mock, say) refuses the scene with
`BackendError` instead of ignoring it; `RuntimeSession.create` checks this
against the backend's capabilities before loading.
**A placement can be fixed to the world.** `ModulePlacement(fixed=True)` holds
a module's root link at its placed pose for the whole run: gravity, contact
and connections do not move it, modules docked to it hang from it, and its
own joints still move. This is how a scene stands a structure on something,
for example a FreeSN node held in place under gravity. A nominal snap never
moves a fixed module; the dock keeps its measured pose and sets
`DockCommitted.nominal_alignment_withheld` (`docking_semantics.md` §7). Every
backend refuses to move it directly: `set_module_pose` and `set_module_twist`
(`SupportsModuleKinematics`), and `apply_module_wrench` on a backend with
dynamics (`SupportsModuleWrenches`), raise `BackendError`. MuJoCo leaves out
the module's free joint. The kinematic mock, which has no wrenches, holds
still any welded group that contains a fixed module.
`test_every_backend_refuses_to_move_a_fixed_module` in
`tests/test_backend_conformance.py` checks this on every installed backend.

**A module type can need a fine timestep.** `ModuleType.max_timestep_s`
(`robot_pack_spec.md`) states the largest physics step at which the type's
assets behave as authored. A backend that reports its step implements
`ReportsPhysicsTimestep` (`physics_timestep_s`, the step it actually uses,
which is the engine default when the scene names none). After loading,
`RuntimeSession.create` emits a `RuntimeWarning` for each module type in the
scene whose limit that step exceeds. The mock has no step and is not checked.
`SceneSpec.connection_budget` (`ConnectionBudget`) states how many connections
of each constraint type can be active at once. It is a sizing hint for engines
that reserve constraint storage in advance; engines that allocate on demand
ignore it.

Extra keyword arguments to `RuntimeSession.create` are still forwarded to the
adapter's constructor. They are for genuinely engine-specific settings, such as
MuJoCo's `constraint_time_constant_s`, and as overrides: the MuJoCo adapter's
`gravity`, `timestep_s`, `ground`, `weld_pool_size`, `hinge_pool_size` and
`ball_pool_size` options win over the scene when given.

Registration is open, so a new engine does not require changing ModSim:

```python
from modsim_robotics.backends import BackendEntry, register_backend

register_backend(
    BackendEntry(
        name="my_engine",
        summary="Experimental backend.",
        loader=lambda: MyAdapter,
        install_hint="Install with: pip install my-engine",
        viewer_loader=lambda: run_my_engine_viewer,  # optional native viewer
    )
)
```

Callers check `backend_capabilities(name)` (from `modsim_robotics.backends.registry`)
rather than a backend's name. The Runtime Inspector demos declare what they need
in `modsim_robotics.runtime.requirements.DEMO_REQUIREMENTS`, for example gravity, a ground
plane, contact dynamics, hinge connections and effort joint control. Any adapter
whose capabilities cover a demo's requirements can run it. A native viewer is
found through the registry entry's `viewer_loader`, gated on
`supports_external_viewer`. This is the in-process viewer contract used by
headless `run --view`. Isaac Sim's Inspector companion is opened by its
dedicated host instead; its registry entry has no in-process viewer runner.

Entries load lazily. Importing `modsim_robotics` does not import MuJoCo or Studio.
The default distribution installs desktop dependencies, while core imports
remain independent of GUI and simulator libraries. Non-physics tests
and headless mock execution can run without the MuJoCo extra.

### Isaac Sim development

`src/modsim_robotics_backend_isaacsim/` contains an incremental adapter targeting
Isaac Sim 6.2.0.0 on Python 3.12. A dedicated host starts the application, loads
the Generic Cube or SMORES-EP Robot Pack through `RuntimeSession.create()`, and
advances it through `RuntimeSession.step()`. The adapter imports the pack's URDF mechanical
asset, returns stable ModSim-to-USD link handles, and reports measured PhysX
state to canonical `WorldState`.

This increment uses CPU PhysX for single-link URDF modules and rooted URDF
trees with fixed, revolute, or continuous joints. Imported articulated robots
retain their native joints and floating-base articulations. All mapped links
and joints receive stable handles; snapshots include joint positions and
velocities in rad and rad/s. The optional joint-command interface supports
`effort` only, with atomic persistent targets and native actuation-channel
readback. This effort is not a joint reaction or connector force. Gravity and an optional ground plane are available. Constructor
options are `gravity`, `timestep_s`,
`ground`, `ground_height_m`, and the explicit `contact_profile`. `step(dt_s)` uses whole fixed solver steps,
rounding a positive requested interval to the nearest step count with a minimum
of one; half-step ties round up. Zero is a no-op. Snapshots report the actual
simulated time, world link poses in metres and `wxyz` quaternions, and world
linear/angular velocities in m/s and rad/s. Linear velocity is measured at the
link origin rather than the centre of mass.

The adapter calls PhysX directly while the application timeline remains
stopped. Application updates service Kit and rendering; they do not provide
the physics clock. Measured-pose fixed docking joints and their removal are
supported: PhysX must confirm the native joint before ModSim commits its
logical connection. The joint disables collision only between its two linked
bodies. Nominal snapping, compliance, hinges, and constraint-force feedback
remain unsupported. Setup APIs can set a whole module's pose or twist; a
persistent world wrench acts at its root body's centre of mass each solver step.

The bounded `--demo dock_undock` developer command stages two modules once,
coasts into contact without gravity, holds the fixed joint, releases it, and
separates with an external force. It does not model wheels or magnetic
attraction. The registered `isaacsim` backend is available in Studio's picker.
Its live runtime host always uses the selected external interpreter, including
when **Native 3D viewer** is disabled. The host owns the Isaac application;
`RuntimeInspectorRunner` receives an explicit adapter instance and owns its
session cleanup. The adapter releases its scene and physics resources before
the host closes Isaac. Core registry construction requires the owning
application explicitly; importing the registry does not start Kit.

The same seven-module `smores_driver_to_snake` scripted route runs under Mock,
MuJoCo, and Isaac Sim. Its four edge replacements use whole-assembly root
kinematics. The two online SMORES presets run the shared feedback planner under
MuJoCo or Isaac using wheel efforts. Isaac selects a temporary `smores_ep`
contact profile for those two identifiers: tire/skid primitives, filtered face
contacts, passive drivetrain armature/friction, and provisional tire traction.
Native tire friction is isotropic `0.05`; a private longitudinal slip law adds
force with gain `20 N/(m/s)`, capped at `0.95 × measured normal load`, at the
actual wheel contact point. It creates wheel reaction torque without root
control and applies no extra force without positive measured contact load.
This is not native anisotropic material support. Internal tire contact buffers
do not enable public contact-force snapshots. Source URDF files are unchanged
and implicit PD drives remain disabled.
The authored `smores_diff_drive_dock_undock` and
`smores_physical_driver_to_snake` presets are capability-gated, but their
authored physical execution under Isaac Sim remains unverified. See
[online planning](planning.md) for commands, parameters, and measured validation limits.

```bash
modsim-robotics runtime smores_ep \
  --backend isaacsim --demo smores_driver_to_snake \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python \
  --duration 14 --dt 0.002
```

The Inspector exchanges protocol-4 frames and playback commands with the
Isaac host. Kit diagnostics use stderr, while stdout carries only protocol
records. Add `--no-viewer` to omit the native 3D window; Isaac still runs in its
own process and the Qt Inspector retains its display requirement.
Here `smores_ep` selects an obtained pack in the local library; an explicit
pack directory is also accepted, without requiring a repository checkout.
Loading requires a fresh dedicated stage and sets its global units to metres
and kilograms with a Z-up axis; merging arbitrary pre-existing USD scenes is
outside this slice.
Follow [the implementation and review sequence](contribute/isaacsim-backend.md).

## The adapter contract

Seven methods. ModSim never asks a backend what a connector *means*; it asks for
observations and constraints, and the backend answers.

| Method | Responsibility |
|---|---|
| `capabilities()` | Declare what the backend can actually do |
| `load(pack, scene, *, root)` | Instantiate every placement, return the handle registry |
| `step(dt_s)` | Advance simulation |
| `snapshot()` | Report link poses, twists, optional connector frames and constraint wrenches |
| `create_physical_connection(request)` | Attempt the constraint, accept or refuse |
| `remove_physical_connection(handle)` | Release it |
| `shutdown()` | Free resources |

`root` is the Robot Pack directory. A backend that reads mechanical assets needs
it; the mock ignores it, which is why the mock can run from an in-memory pack.

**Capabilities are load-bearing, not documentation.** The docking engine checks
`supports_runtime_constraints` before attempting a commit. A backend that
reports `False` causes `DockFailed` rather than a silently faked connection.
Capabilities must not depend on a loaded scene, because callers query them
before loading. Built-in entries declare them without constructing adapters;
a custom entry without a declaration is queried through an unloaded default adapter.

| Capability | Meaning |
|---|---|
| `supports_runtime_constraints`, `supports_constraint_removal` | Connections can be created and released while running |
| `supported_constraint_types` | Which `PhysicalConstraintType`s `create_physical_connection` realises |
| `supports_constraint_forces`, `supports_constraint_torques` | Snapshots carry the force, and the moment, of each connection's wrench |
| `supports_gravity`, `supports_ground_plane` | `WorldSettings.gravity_m_s2` and `ground` are honoured |
| `supports_contact_dynamics` | Bodies collide and respond with friction |
| `supported_joint_control_modes` | Joint command modes accepted |
| `supports_module_pose_write`, `supports_external_viewer` | Pose/twist writes; a native viewer exists |
| `supports_connection_retarget` | The adapter implements `SupportsConnectionRetarget` for fixed connections |
| `supports_contact_forces` | Reserved: no snapshot field carries contact forces yet |
| `connection_change_delay_substeps` | Internal steps before a connection change acts (see the timing contract) |

### Point-to-surface requests and retargeting

A point-to-surface connection (see `continuous_docking.md`) reaches the backend
as an ordinary `fixed` or `ball` request: side A is the point connector, and
`connector_b_local` is a virtual attachment frame on the surface, in link B's
frame. A backend needs no surface knowledge. `ConnectionRequest` adds four
defaulted fields:

- `snap_side` (`"b"` by default) says which side a nominal snap moves. Surface
  pairs set `"a"`, so the strut moves rather than the node. A backend that
  cannot snap side A must refuse the request. Both the mock and MuJoCo move
  side A's connected component, and refuse when it already reaches module B.
- `surface_realization` and `surface_center_link_b` are informational.
- `extra_contact_exclusions` (`()` by default) lists link pairs
  `(link of module A, link of module B)` that must not collide, on top of
  whatever contact the backend already excludes between the two constrained
  links. It is binding: a backend that cannot honour every pair must refuse
  the request, and the runtime then tries the next realisation. The core fills
  it only for a `driven_fixed` surface connection, with every
  `(link, surface link)` pair for the links in the point connector's
  `surface_contact_links`. The mock simulates no contact, so it honours any
  pair whose links exist and refuses one that names an unknown link. MuJoCo
  honours every pair on a weld whose links resolve, using the exclusion entries
  reserved with each weld slot (see below), and refuses an unknown link and any
  pair on a hinge.

`ball` requests carry `physical_connection.ball.anchor_m`, the pivot in
connector A's frame.

Sliding uses the optional `SupportsConnectionRetarget` protocol, advertised by
`supports_connection_retarget`. `retarget_physical_connections(updates)` takes
one batch of `ConnectionRetarget(handle, connector_a_local, connector_b_local,
relative_transform)` per step and returns one flag per update. The batch is
atomic: if any flag is `False` (handle not held, or the update refused),
nothing in it was applied. A retarget is a connection change under rule 5 of
the timing contract. The mock and MuJoCo implement it. An adapter
may also implement `ExplainsRetargetRefusals.refusal_reason(update)`, which
returns why an update would be refused or `None`. The slide driver puts that
reason in `SlideRefusal.detail`. Both backends implement it.

`tests/test_backend_conformance.py` checks both optional protocols on every
installed backend: the capability flag implies the protocol; a backend that
explains refusals also retargets; an empty batch returns `()`; a batch with
one unknown handle returns one flag per update and changes nothing, judged
after the backend has had time to settle; and `refusal_reason` is `None`
exactly for the updates the batch accepts. A backend that does not advertise
retarget skips the batch checks.

Backends realise a retarget in one of two ways, and they differ on loops. A
kinematic backend (the mock) moves one side onto the new pose, which would
tear a closed loop of connections, so it refuses a retarget whose two sides
stay connected without the retargeted connection. A physics backend (MuJoCo)
only changes the constraint's target and lets its solver pull the bodies over,
which resolves a loop like any other set of constraints, so it accepts one.
The cross-backend conformance test therefore compares only cases without
loops, and it compares the constraint target each backend accepted, to 1e-6,
rather than the measured pose, which a physics backend reaches only after a
few constraint time constants.

### Timing contract

Every adapter must honour these rules, so that controllers and docking behave
the same on every engine. They are also stated in `modsim_robotics.backends.base`.

1. **One instant per snapshot.** After `load`, `step` or a pose/twist write
   returns, `snapshot()` describes the single instant `time_s`: every link pose,
   twist, joint state and connector frame is the state at that time. A backend
   must not mix state from before and after its last internal step.
2. **Wrenches cover the last step.** `constraint_wrenches` are what the solver
   applied during the step that ended at `time_s`. Before the first step they
   may be empty or come from a static solve. Only connections that still exist
   are reported.
3. **Commands act over the whole next step.** Joint commands set between steps
   are held for the entire next `step` call.
4. **Pose and twist writes are immediate.** They appear in the next
   `snapshot()` without stepping.
5. **Connection changes have a declared delay.** A connection created or
   removed between steps is enforced, or released, no later than
   `connection_change_delay_substeps` internal steps into the next `step`.
   Zero means from the first internal step. ModSim's logical connection
   changes immediately either way.

The MuJoCo adapter meets rules 1–4 by splitting each internal step into
`mj_step2` (solve and integrate) followed by `mj_step1` (kinematics, collision
and constraint rows for the new state), so the state after `step` is current
and no extra forward pass is needed. Physics integration is identical to
`mj_step`. The constraint rows for the next solve are therefore built before
ModSim's between-step commands run. For rule 5 the adapter offers two modes:

| `immediate_connection_changes` | Delay | Cost of a dock or undock |
|---|---|---|
| `False` (default) | 1 internal step | O(log P) pool work only, independent of world size |
| `True` | 0 | one extra `mj_step1` on the next `step`, shared by every change made before it |

Real latches do not engage instantly either, and other engines have their own
delays, so ModSim's controllers are written to tolerate one: where timing
matters they wait on `RuntimeSession.connection_change_pending(connection_id)`,
which is True while the next `step` may still be solved without a recent dock
or undock. For example, the M-Blocks pivots release the face weld and brake
the flywheel only once the release is in effect. Otherwise the brake reacts
against a weld the engine still holds, which pushes the support cube by
millimetres. A backend with a different stepping model declares its own delay
(PhysX, for example, applies joint changes at its next simulate call).

### Constraint wrenches

`snapshot().constraint_wrenches` maps each active connection's handle to a
`ConstraintWrench`:

- `force_n` is the world-frame force the connection applies to module A's
  connected link;
- `torque_nm` is the world-frame moment it applies to that link, taken about
  connector A's origin, or `None` if the backend measures force only;
- module B receives the equal and opposite wrench about the same point.

"Module A" is the `module_a` of the `ConnectionRequest` that created the
connection. `wrench.resolved_in(connector_a_world_frame)` gives the components a
connector datasheet uses: normal and shear force, twist and bending moment.
`snapshot().constraint_forces_n` remains as a derived, read-only view of the
force magnitudes, which is what break-force overload checks use. Opt-in
per-axis `break_limits` read the wrench itself, decomposed about connector A's
docking axis, and only when such limits are declared, so a backend can keep
computing moments lazily. Connector A's docking axis points toward module B,
so a positive normal component F·â is tension (the modules being pulled
apart). Only tension counts against `max_normal_force_n`. A session whose pack declares moment limits on a
backend without `supports_constraint_torques` is refused at creation.

**Measured connector frames are optional but preferred.** A backend that
materialises connector frames natively should report them in
`snapshot().connector_frames`; `WorldState` prefers them over recomposing the
parent link pose with the authored offset, which removes any chance of ModSim
and the engine disagreeing about where a connector is.

**Snapshots may be lazy, but must be frozen.** The mappings in a
`BackendStateSnapshot` may be plain dictionaries or `FrozenMapping` views
(`modsim_robotics.core.snapshot`). A `FrozenMapping` promises that its contents never
change after `snapshot()` returns and that each lookup returns the same
immutable value; `WorldState` then keeps it by reference instead of copying
every body and joint. Plain dictionaries are still copied on ingest.

The MuJoCo adapter takes one bulk copy of the needed `MjData` rows per
snapshot (body positions and quaternions, inertial-frame positions `xipos`,
`cvel`, root `subtree_com`, site frames, `qpos`, `qvel`, actuator forces), gathered through index arrays built once at
`load`. `BodyState`, `JointState`, and connector `Transform` values are built
on first lookup with the same MuJoCo routines the eager code used, so they are
bit-identical to it. As before, a `BodyState` pose is the body frame (`xpos`,
`xquat`) while its twist is that of the body's inertial frame, matching
`mj_objectVelocity(mjOBJ_BODY)` (`tests/test_mujoco_lazy_sampling.py`). Because the rows
are copied, later steps and dock commits cannot change an issued snapshot.
Constraint forces stay eager, since overload evaluation reads each active one
every step; their solver rows are grouped by equality in one pass per snapshot
rather than rescanned per connection.

## Backend comparison

| | `mock` | `mujoco` | `isaacsim` |
|---|---|---|---|
| Dependencies | none | `modsim-robotics[mujoco]` | Separate Isaac Sim 6.2.0.0 / Python 3.12 environment |
| Dynamics | kinematic | rigid-body | CPU PhysX rigid-body |
| Gravity, contacts, mass | no | yes | yes |
| Articulated kinematics | no | yes | native URDF articulations |
| Joint state | omitted | position, velocity, actuator effort | angular position/velocity and native actuator-channel effort |
| Joint commands | no | declared scalar effort modes | declared scalar effort mode |
| Connector frames | composed from local pose | measured from sites | composed from measured link pose and local offset |
| Runtime docking | fixed only; other types explicitly refused | fixed welds, two-point hinges and one-point balls | native-confirmed measured fixed joints |
| Connection retarget | yes; moves side A's welded component, refuses loops | yes; rewrites the weld relpose, solver moves bodies, loops allowed | not supported |
| Constraint wrenches | injectable force, moment unmeasured | full force and moment for active welds, hinges and balls | not reported |
| Connection change delay | 0 | 1 internal step by default; 0 with `immediate_connection_changes=True` | 0; joint changes act on the next solver call |
| Contact exclusion on dock | not applicable | welded pair and requested extra pairs, reserved per weld; none for hinges or balls | joint disables collision between its linked bodies only |
| Inspector execution | Qt worker | Qt worker or native-viewer child | dedicated child, with or without native viewer |

### mock

Deliberately kinematic. Bodies move at whatever twist they are given, nothing
falls, and nothing collides. What it models faithfully is the part ModSim
depends on: a physical connection makes two modules move as one rigid body, and
removing it lets them move independently.

Every link of a module reports the module pose, because the mock has no
articulated kinematics. Modules with internal joints therefore need a real
backend before their non-root connectors mean anything.

It stays in the project permanently as the CI backend and as the reference
semantics the conformance suite compares against.

The mock advertises and realises `fixed` connections only. It refuses
`hinge`, `compliant`, `ball` and `custom` requests. Approximating any of them
as one of its rigid welds would erase the compliance or rotational freedom the
Robot Pack asked for, and could make a dynamics scenario appear to pass
without the physics it names.

The mock's retarget moves the connected component that contains side A (the
sliding strut), once the retargeted weld is ignored, so the node and every
other strut on it stay put. A retarget whose two sides stay connected without
that weld would have to move a closed loop, which a kinematic backend cannot
resolve, so it is refused; `refusal_reason` explains why. A side-A nominal
snap that would have to move such a loop is refused for the same reason. The
core asks for a side-A snap only when the strut is alone in its assembly, so
this refusal is a defence rather than a path the docking pass takes.

### mujoco

`load` composes one MuJoCo model from per-instance copies of each module's
mechanical asset:

- each placement is attached under its own name prefix, so `generic_cube_0`'s
  base link becomes the body `generic_cube_0/base_link`;
- every module's root link gets a free joint, because a URDF root attaches
  rigidly to the world and modules must be able to move. A module placed
  `fixed` is left out, so its root stays attached to the world at its placed
  pose and the adapter refuses to move it;
- every connector becomes a site at its authored local pose, namespaced as
  `<module>/connector/<connector>`;
- pools of inactive weld and two-point hinge equality constraints are reserved,
  and a pool of single connect equalities for balls when a connector in the
  scene can realise one;
- optionally a ground plane, off by default so it cannot intersect a module
  placed at the origin.

World settings come from `SceneSpec.world` and pool sizes from
`SceneSpec.connection_budget` (`fixed` sizes the weld pool, `hinge` the hinge
pool, `ball` the ball pool). Constructor options `gravity`, `timestep_s`,
`weld_pool_size`, `hinge_pool_size`, `ball_pool_size`, `ground` and
`ground_height_m` override the scene when given.
MuJoCo's integrator step is a model property, so `step(dt_s)` covers the
requested interval with whole solver steps and `snapshot().time_s` reports the
time actually reached.

#### Docking via reserved constraint pools

MuJoCo fixes model topology at compile time, so docking cannot *create* a
constraint — it claims one of the reserved welds, re-points it, and activates
it. `create_physical_connection` writes `eq_obj1id`, `eq_obj2id`, `eq_objtype`,
and `eq_data`, then sets `eq_active`. Release deactivates the slot and returns
it to the pool. An exhausted pool refuses the connection, which the two-phase
commit reports as `DockFailed` rather than faking a latch.

Each weld slot has `1 + k` precompiled contact-exclusion entries, where `k` is
the longest `surface_contact_links` list among the scene's connectors (so
`k = 0`, one entry per weld, for packs without surface connectors). Claiming a
weld publishes the constrained body-pair signature, plus one signature per
distinct extra pair in `extra_contact_exclusions`, alongside any authored
static exclusions, keeps MuJoCo's signature array sorted, and returns every
entry on release. The claim is all or nothing. The exclusions cover exactly
those body pairs; they do not recursively suppress contacts involving other
articulated bodies in either module or assembly.

#### Retarget and side-A snapping

`retarget_physical_connections` rewrites each weld's `eq_data` relpose to
`body_relative_transform` of the update's three transforms (and, for a surface
weld, the anchor that follows body A; below), with no recompile, and moves no
body. The weld then drives both sides onto the new pose under its
solver settings (`constraint_time_constant_s` sets the time constant τ of the
reserved welds). Like a dock, the new pose acts from the next constraint rows
built: one internal step later by default, at once with
`immediate_connection_changes=True`. A jump in the target is reached over a few
τ, and a target moving at constant speed is followed about 2 to 2.5 τ behind
(`tests/test_mujoco_surface_docking.py` checks both to 0.1 mm within 5 τ).
Because nothing is moved kinematically, a retarget inside a closed loop of
connections is accepted, and a consistent slide of every attachment in the
loop moves the loop. The batch is validated first: an unknown handle or a
hinge handle is refused, and then nothing is applied; `refusal_reason`
explains each case. The wrenches of the last step are kept, and the wrench
reference moves with `connector_a_local`.

A side-A nominal snap (`snap_side="a"`) is the one place the adapter moves
bodies directly: at commit, it moves the connected component that contains
module A rigidly through the module roots' free joints (articulated joints
keep their configuration, and root velocities turn with the motion), so that
the requested connector relation holds. It is refused before any slot is
claimed when that component already contains module B. A side-B snap moves
module B on its own, as before.

A runtime hinge claims a separate slot containing two precompiled
`mjEQ_CONNECT` equalities. The adapter places their corresponding point anchors
symmetrically around the measured connector origins, separated by
`HingeConstraintSpec.anchor_separation_m` along the axis expressed in each
connector frame. Two constrained points preserve rotation about their common
line while removing the other five relative degrees of freedom. Hinge release
deactivates and returns both equalities together. Hinges deliberately retain
body collision and do not consume a contact-exclusion slot, which is required
for contact-driven edge pivots.

A runtime ball (docs/continuous_docking.md 7.3) claims one precompiled
`mjEQ_CONNECT` equality from its own pool. Its pivot is `ball.anchor_m` in
connector A's frame, and on side B the same point carried by the committed
relative transform, so both anchors follow from the request. A ball holds the
two bodies together at that point and leaves all three rotations free. Like a
hinge it retains body collision and claims no contact-exclusion entry, refuses
`extra_contact_exclusions`, and cannot be retargeted (`refusal_reason` says it
is a ball). It is passive only (A3): a surface `ball` slides under external
load, and `set_surface_slide` refuses it.

`weld_pool_size` counts welds; `hinge_pool_size` counts complete hinge slots,
not individual point constraints; `ball_pool_size` counts balls. The weld and
hinge pools have automatic minima of eight slots each. The ball pool is empty
unless a connector type in the scene can realise a ball (an authored `ball`
constraint, or `ball` in `surface_realizations`), and then has the same
minimum, so packs without one compile exactly as before. Exhausting any pool
refuses the request through normal two-phase commit.

Optional `constraint_time_constant_s` sets the positive-format MuJoCo `solref`
time constant, with damping ratio 1, for reserved runtime welds, hinges and
balls only.
It must be finite, positive, and at least twice the compiled timestep. Omitting
it preserves previous defaults and authored equalities are never altered. The
[online M-Blocks baseline](mblocks_planning.md) uses 0.002 s. This numerical
stiffness setting is not a magnetic-force or breakaway parameter.

ModSim commits a relative pose between *connector frames*; a weld constrains
*bodies*. `modsim_robotics_backend_mujoco.welds.body_relative_transform` performs the
conversion:

```text
T_bodyA_bodyB = T_bodyA_connA . T_connA_connB . T_connB_bodyB
```

It lives in its own module so the geometry can be checked without a simulation
running, which is where a frame-convention error is cheapest to read.

`eq_data` layout is `[0:3]` anchor, `[3:6]` relpose position, `[6:10]` relpose
quaternion, `[10]` torque scale.

**Weld anchor.** MuJoCo puts body B's end of a weld at the anchor (a point in
body B) and body A's end at the relpose *position* (a point in body A); the
weld's translational rows act there and only its rotational rows act
elsewhere. A point-to-point weld keeps MuJoCo's default anchor, body B's
origin, so its relpose position is body B's origin in body A. A **surface**
weld (a request with `surface_realization` set; side A is the strut) is
anchored at body A's origin instead, which the relpose position then states as
zero. Body B is the node, and its origin is the sphere centre: anchored there,
a strut turning about the centre, as gravity turns one on the side of a node,
strained only the rotational rows, which MuJoCo regularises from the bodies'
own small inertias, and the weld held the strut several times more loosely
than its time constant implies (6 mm of sag for a FreeSN strut, against
0.4 mm when anchored at the strut). A retarget moves the anchor with body A.
`welds.weld_body_relpose` recovers body B's pose in body A from an `eq_data`
row whatever its anchor.

Snapshots report a full wrench for every active runtime constraint. A weld's
three translational equality rows are the world-frame force on body A at its
weld point (the relpose position in body A). Its three rotational rows are mapped back to a moment in N m by
inverting MuJoCo's weld rotation Jacobian,
`0.5 * torquescale * vec(neg(q_b) * omega * q_a * relpose)`, so the moment is
`A.T @ rows`. The anchor's lever arm about connector A is then added. A
hinge's two point forces sum to the net force, and their moments about
connector A sum to the transmitted moment. A ball's one point force is the
net force, and its moment about connector A is the moment.
`tests/test_mujoco_balls.py` checks a ball's wrench against `J.T @ f` the same
way. Each wrench costs O(1) per active
connection. `tests/test_mujoco_wrenches.py` checks that the reported wrench,
applied at connector A, reproduces the solver's own generalized force `J.T @ f`
on module A's degrees of freedom to 1e-9 relative. The force magnitudes equal
the previous scalar values, up to the last floating-point bit.

Nominal snapping can target a connector on an articulated child body. The
adapter measures that body's transform relative to the module root, computes
the desired constrained-body pose, and converts it back to a root free-joint
pose before activating the weld. Treating the child body as the root injects a
large pose error and is covered by an articulated regression test.

The current adapter expects Robot Pack link/joint names to match the selected
URDF or MJCF asset. Full use of `asset_ref`, `link_map`, `joint_map`, and
`connector_frame_map` is the next backend-boundary task. A connector with only
a named `frame` is refused until that mapping is implemented; use a numeric
`local_pose` for the current MuJoCo slice.

#### The viewer

`modsim-robotics run --view` opens MuJoCo's passive viewer, paced to wall clock, and
holds the window open when the scenario ends so the final configuration can be
inspected. Runtime Inspector launches additionally accept `--speed FACTOR`
(`--real-time-factor` is an alias): the viewer targets simulated elapsed time
divided by that positive factor. This changes pacing only—solver steps, motor
limits, controller targets, simulated duration, and event timestamps remain
unchanged. A high requested factor is best-effort when physics or rendering
throughput cannot keep up.

For Inspector launches from Studio or `modsim-robotics runtime`, MuJoCo's
built-in **Run/Pause** item remains disabled by design. ModSim uses the passive
viewer and retains ownership of physics steps,
scenario progression, `WorldState`, and events; handing control to a
viewer-owned simulation loop would bypass that boundary. ModSim instead adds a
synchronized **Pause**/**Resume** button to the Runtime Inspector, a **Space**
shortcut in the native window, and a `RUNNING`/`PAUSED` viewer overlay. Both
inputs change one runtime-owned state at a completed-step boundary. While
paused, both displayed model states remain frozen but their windows and view
controls stay interactive. Resume resets wall-clock pacing so no catch-up burst
occurs, and Stop or window close remains available. The overlay is
feature-detected for compatibility with older supported MuJoCo releases; pause
control does not depend on it.

MuJoCo normally discards URDF `<visual>` geometry unless the URDF opts out.
The ModSim adapter retains it by default, while respecting an explicit
`discardvisual` setting authored in the URDF. When separate visual geometry is
available, imported URDF collision geoms are assigned to geom group 3. The
native viewer starts that debug group hidden, so detailed meshes in visual
group 1 are shown without opaque collision proxies covering them. Contacts
still use the hidden collision geoms; the viewer's **Group 3** toggle reveals
them when debugging. The ModSim ground belongs to visible environment group 2.
Its pale, near-white blue-gray surface keeps rendered modules and shadows
legible in screenshots; the color is visual only and does not change ground
contact or friction. Hand-authored MJCF geom groups are not rewritten.

**On macOS this must run under `mjpython`.** MuJoCo's passive viewer needs to own
the main thread, so `python` raises. The MuJoCo wheel installs `mjpython`
alongside `python` in the same environment:

```bash
mjpython -m modsim_robotics run path/to/pack --backend mujoco --view
```

The adapter translates MuJoCo's error into that instruction rather than letting
a raw traceback through.

Studio's **Start simulation** launches the embedded Inspector and, when
**Native 3D viewer** is enabled, MuJoCo's separate companion window. The
standalone `modsim-robotics runtime PACK` command uses the same execution
arrangement. Qt owns the main process and renders ModSim's selected 2-D
semantic model view and event log. The built-in choices are a logical topology
graph and a cubic-lattice
projection. A companion process owns the one authoritative MuJoCo session,
native viewer, physics stepping, and model-view generation. Immutable
inspector frames cross the process boundary, so the 3-D model, selected
semantic view, and events always describe the same simulation rather than two
approximately synchronized runs.

Playback requests cross that boundary in the opposite direction. The runtime
owner publishes the exact frame at a pause boundary and acknowledges the
resulting state, keeping the Inspector button and native-viewer overlay in
sync. The `--no-viewer` worker-thread arrangement honors the same Inspector
control and pause semantics without launching the companion process.

For MuJoCo, Studio's **Native 3D viewer** checkbox selects the same process
arrangement; clearing it uses the worker-thread arrangement. Isaac Sim always
uses its dedicated runtime child, with the checkbox controlling only the
native 3D window. This does not make the Qt
Inspector headless, and it does not remove that consumer's model-view
requirement. Core `RuntimeSession` execution and native-only `run --view` do
not require a model-view recipe.

The public command is identical on macOS and Linux. On macOS ModSim
automatically locates the `mjpython` installed beside the active environment's
Python and uses it only for the viewer child. The native viewer is enabled by
default for MuJoCo; use `--no-viewer` to keep the existing headless-worker
arrangement when the native 3D window is not wanted:

```bash
modsim-robotics runtime path/to/pack --backend mujoco
modsim-robotics runtime path/to/pack --backend mujoco --no-viewer
```

The first command opens separate MuJoCo and Runtime Inspector windows. It does
not embed MuJoCo in Qt. Closing the Runtime Inspector shuts down its companion;
closing the native viewer first stops the runtime while leaving the final
semantic view and events available for inspection. The `--no-viewer` path still
opens the Qt semantic window and therefore requires a display or Xvfb; use
`modsim-robotics run` without `--view` for a completely non-GUI process.

#### Driving modules

`MuJoCoBackendAdapter` implements `SupportsModuleKinematics`, so a scenario can
place and drive modules directly. `set_module_twist` takes **world-frame**
velocities: a free joint stores angular velocity in the body frame, and the
adapter converts, so callers work in world coordinates everywhere in ModSim.
`apply_module_wrench` applies a persistent force that survives contact and
gravity, which is what driving against resistance needs.

These methods are scenario controls over a module's root free joint, not robot
actuator commands. Physical robot control uses the separate optional
`SupportsJointCommands` contract. A `JointCommand` carries a stable
`<module>/<joint>` ID, one declared Robot Pack control mode, and an SI target.
`RuntimeSession` validates a complete batch for existence, declaration,
backend support, finiteness, and limits before forwarding any command.

The current MuJoCo implementation supports `effort`. Scene composition creates
one unit-gear motor for every Robot Pack joint that declares effort control and
a finite matching effort limit. Commands persist in `data.ctrl` until replaced
or cleared. Snapshots report every semantic joint's position, velocity, and
actuator effort. Other modes and actuator/transmission catalogs remain later
work; the command boundary does not infer motors from arbitrary URDF tags.

`modsim-robotics run --fixed-connector ID --moving-connector ID` uses the measured root
and connector frames to arrange exactly two modules, then drives along the
fixed connector's docking axis. This is preferred over the legacy row layout
for robot packs whose connectors are not aligned with world X.

#### Named Runtime Inspector demonstrations

The M-Blocks traversal uses MuJoCo for detailed mesh rendering, backend state,
and endpoint face welds while a backend-neutral scenario writes the released
assembly along authored edge arcs:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --backend mujoco \
  --demo mblocks_five_module_pivot
```

The M-Blocks pack defaults to `mblocks_lattice`, whose Runtime Inspector
renderer shows measured cubes, integer snap cells, axes, face-labelled
connections, and off-lattice/occupancy diagnostics in isometric or axis-plane
projections. Pass `--model-view mblocks_topology` for the connectivity-only
graph.

During an authored arc, `RuntimeSession.step(...,
process_connectors=False)` retains session-owned stepping, snapshot ingestion,
and overload handling while deferring passive connector capture until the exact
endpoint. Gravity and ground are disabled. This is intentionally kinematic and
does not claim a flywheel-, magnetic-hinge-, or contact-driven M-Block pivot.

The physical two-module M-Blocks path uses the new hinge pool, internal-joint
effort, ground contact, and gravity:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --demo mblocks_momentum_pivot
```

The demo stages its initial face/edge contacts only at time zero. It then spins
the moving flywheel, releases the fixed face onto the retained +Y hinge,
applies a bounded brake pulse, captures the measured target face, and releases
the hinge. It never writes a module root pose, twist, or wrench after
initialization. This is a one-plane, deterministic face-to-hinge-to-face
approximation; continuous magnetic attraction, force-selected bond breakage,
and the published three-plane carrier remain deferred.

The larger kinematic visualization benchmark remains available as a fast
reference:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --backend mujoco \
  --demo mblocks_twelve_module_line
```

Eleven cubes form a substrate while the twelfth performs ten authored quarter
traverses and one final half-turn to complete a 12-cell line. It is inspired by
the published 2019 line-formation experiments, not their exact unpublished
move trace, and it is not physical or autonomous.

The corresponding one-plane physics route has its own demo ID:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --demo mblocks_physical_twelve_module_line \
  --speed 4
```

This path reserves 12 weld slots and two hinge slots, commits the complete
eleven-face initial structure at simulation time zero, and then composes eleven
`MomentumPivotScenario` primitives. Ten use 6,000 RPM targets for quarter-turn
surface traverses; the last uses a 9,000 RPM target for the half-turn into the
line. Every primitive pre-engages the appropriate directed edge hinge,
releases the old face, commands bounded flywheel effort, captures the measured
target face, and releases the hinge. The sequence never calls backend root
pose, twist, or wrench controls after initialization.

MuJoCo therefore remains responsible for gravity, contact, the two-point hinge,
flywheel reaction torque, and shell motion throughout the route. ModSim remains
responsible for action order, joint-command bounds, connector transitions,
canonical events, and the derived lattice view. The CLI defaults to the
validated 0.0005 s solver/controller step; its 12-second duration is a
simulated-time budget, and `--speed` only changes wall-clock pacing.

The route is a deterministic one-plane engineering approximation. It does not
add continuous magnetic attraction, force-selected bond changes, the physical
three-plane carrier, autonomous planning, or the exact unpublished 2019
hardware move trace.

The mat-to-staircase benchmark exercises a cyclic topology and coordinated
two-module motion through matched reference and physics entries:

```bash
modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --backend mock \
  --demo mblocks_twelve_module_staircase \
  --no-viewer

modsim-robotics runtime examples/robot_packs/mblocks_3d \
  --demo mblocks_physical_twelve_module_staircase \
  --speed 4
```

`CoordinatedPivotPlan` declares complete tuples of take-off and landing faces
instead of assuming one edge replacement. Its reference executor writes the
detached slab along an analytical arc. Its physics executor sends the same
bounded effort law to both flywheels, retains one two-point hinge, and never
writes a module root after initialization. MuJoCo integrates gravity, contact,
constraints, reaction torque, and all root motion. The backend reserves 24
weld slots because the initial 2×6 mat has 16 fixed bonds and the final
staircase has 18; only one of its two hinge slots is active at once.

The maintained 0.5 ms MuJoCo regression completes eleven physical pivots near
9.5 simulated seconds. The exact route and controller targets are ModSim
engineering choices based on published M-Blocks primitives, not a reproduced
hardware trace or an autonomous planner. All rotations remain in one +Y plane
even though the final staircase occupies two Y rows and three Z layers.

The physical SMORES-EP cycle enables real gravity/contact and drives the wheel
joints rather than a module root:

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --demo smores_diff_drive_dock_undock
```

The pack selects a backend-specific MJCF for MuJoCo while retaining its URDF
as the Studio/imported mechanical source. Detailed STL meshes are visual-only.
Primitive tire cylinders and a rear skid carry ground contact; connector-face
proxies use a separate contact category so they can meet each other without
dragging on the floor. The scenario places an upright `pan`/TOP-to-`bottom`
pair once, settles under gravity, runs a bounded differential-drive effort
controller, commits the ordinary measured-frame fixed weld, waits 80 ms before
release, and reverses through the wheels. It never writes a root pose or twist
after initial placement. Because magnetic attraction is deferred, the physical
controller adds a 1 mm near-contact latch gate inside the pack's broader
acceptance region; the tuned model supports solver steps up to 0.005 s.

MuJoCo aligns each configured anisotropic tire contact's friction basis with
the measured wheel axle and rolling direction. After changing that basis, the
adapter rebuilds the contact constraint Jacobian and dependent solver data
before completing the physics step, so the solver uses those same directions.
Combining these tire contacts with an implicit flex metric is currently
unsupported and raises `BackendError`.

The tire/skid friction, effort gains and limits, damping, armature, and skid
shape are provisional simulation parameters. The 40 mm wheel radius and 67.2
mm track come from the Fusion-derived geometry; the 90°/s wheel cap comes from
published SMORES-EP descriptions. Magnetic attraction before latch is not yet
represented.

The Runtime Inspector exposes the two-module dock/release lifecycle as a named
demonstration:

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo dock_undock \
  --fixed-connector pan \
  --moving-connector pan \
  --duration 6.0 \
  --no-gravity
```

The SMORES-EP pack also supports a seven-module topology demonstration:

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo smores_driver_to_snake \
  --duration 14.0 \
  --no-gravity
```

The second run keeps the ground plane disabled, starts with seven nodes and six
connections, performs four `6 → 5 → 6` connection-count transitions,
and finishes as the chain `1–3–2–4–5–6–7`. Its topology and four connector
replacement pairs are based on Figure 16 and Table III of Liu, Whitzer, and
Yim's 2019
[*A Distributed Reconfiguration Planning Algorithm for Modular Robots*](https://www.modlabupenn.org/wp-content/uploads/2019/08/chao_smores_reconfiguration_2019.pdf)
([DOI `10.1109/LRA.2019.2930432`](https://doi.org/10.1109/LRA.2019.2930432)).

This is sequential kinematic staging through the ordinary backend connection
API, not autonomous planning, actuator control, collision-free locomotion, or
a reproduction of hardware dynamics. Gravity and ground are deliberately off.

The companion physics realization uses the same connector plan but drives the
left/right wheel joints of each moving component:

```bash
modsim-robotics runtime examples/robot_packs/smores_ep \
  --backend mujoco \
  --demo smores_physical_driver_to_snake \
  --speed 4
```

Its six initial connections are staged once at time zero. Thereafter all four
replacement actions use effort commands, gravity, ground/tire contact, measured
connector frames, runtime weld release/commit, and one preallocated contact
exclusion paired with each active weld. The final two actions command coherent
wheel targets across connected three-module components. The routes and control
tuning are ModSim-authored physics-demo inputs, not trajectories supplied by
the 2019 topology-planning paper and not autonomous reconfiguration planning.
The MuJoCo adapter remains the authoritative runtime owner, so the 3D viewer,
semantic view, event log, and metrics still describe one session.

The authored controller recovers when a nearly closed approach cannot remove
its sideways error. After four seconds without 1 mm of position-error progress,
less than 5 mm of axial room and lateral error above the larger of 12 mm or
twice the latch distance trigger a return to the final authored staging
waypoint. Existing wheel feedback then reacquires that waypoint and retries
the approach, at most four times per action within the original 180 s action
deadline. Docking still requires the ordinary measured acceptance and 6 mm
latch distance. The regression checks all four replacements within the 270 s
budget and holds the final snake through the remaining budget, for at least
20 seconds. See [online planning](planning.md) for the separate generated-route
Isaac measurements.

## Cross-backend conformance

`tests/test_backend_conformance.py` runs the same pack and scene through every
installed backend and asserts they agree on the semantic picture: the same
modules, the same assemblies, the same connector world frames, the same docking
verdicts, and no drift when nothing is applied.

Comparisons run with gravity disabled, which isolates adapter correctness from
physics — a difference then means the adapter is wrong, not that the modules
fell. This is the test that catches a mismapped link, a connector reported in
the wrong frame, or a lost module.

It also compares the **committed event sequence**: both backends run the same
scripted dock-then-release scenario and must reach the same semantic
conclusions in the same order, along with the same connection identities and
mating orientation indices. Poses legitimately differ once dynamics act; the
decisions do not, because every one of them is made by backend-agnostic core
code from the state the backend reported.

The suite degrades gracefully: MuJoCo tests skip when the extra is not
installed, and conformance skips when fewer than two backends are available.

## Type checking

MuJoCo does not publish complete static declarations for its generated Python
API, so `src/modsim_robotics_backend_mujoco` is excluded from the strict core Pyright
configuration and checked separately by `pyright-mujoco.json`. That checker
uses standard mode and suppresses missing generated-attribute reports while
retaining ordinary Python type checking. This mirrors the separate handling of
the Qt-heavy Studio modules.

```bash
pyright                            # core, strict
pyright -p pyright-mujoco.json     # MuJoCo adapter, standard
pyright -p pyright-studio.json     # Studio, strict
```
