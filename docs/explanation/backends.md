---
title: Simulator adapters and physical constraints
sidebar_label: Backend boundary
---

A backend turns a semantic scene into mechanical state and executes physical
constraint requests. ModSim retains the meaning of connectors, docking policy,
connections, and assemblies. This boundary lets the mock, MuJoCo, and Isaac Sim adapters
exercise the same connection lifecycle while providing very different levels
of mechanical fidelity.

The [backend contract](../reference/backend-contract.md) defines the implemented
interface. This explanation follows `src/modsim_robotics/backends/` and
`src/modsim_robotics_backend_mujoco/` and `src/modsim_robotics_backend_isaacsim/`; it complements the
[runtime orchestration](runtime-model.mdx) and
[docking lifecycle](docking-lifecycle.md) pages.

## Keep engine objects behind an adapter

`BackendAdapter` in `backends/base.py` is a runtime-checkable protocol with seven
operations. `load()` receives a typed `RobotPack`, a `SceneSpec`, and optional
asset root; it returns a `BackendHandleRegistry`. `step()` advances the engine,
`snapshot()` reports observations, and `shutdown()` releases resources.
Connection creation and removal acknowledge whether the physical operation
actually succeeded. `capabilities()` declares supported features.

The UML below shows protocol conformance and exchanged data, not inheritance
from a common implementation base. Optional control protocols remain separate
from the minimum adapter contract.

```mermaid
classDiagram
    class BackendAdapter {
        <<interface>>
        +capabilities()
        +load(pack, scene, root)
        +step(dt_s)
        +snapshot()
        +create_physical_connection(request)
        +remove_physical_connection(handle)
        +shutdown()
    }
    class BackendCapabilities {
        +bool supports_runtime_constraints
        +bool supports_joint_commands
        +set supported_joint_control_modes
    }
    class BackendHandleRegistry {
        +Mapping bodies
        +Mapping joints
        +Mapping connector_frames
    }
    class BackendStateSnapshot {
        +float time_s
        +Mapping link_states
        +Mapping joint_states
        +Mapping constraint_forces_n
    }
    class ConnectionRequest {
        +ConnectionId connection_id
        +Transform relative_transform
        +PhysicalConnectionSpec physical_connection
        +bool snap_to_nominal
    }
    class ConnectionOutcome {
        +bool success
        +ConstraintHandle handle
        +str detail
    }
    class SupportsJointCommands {
        <<interface>>
        +set_joint_commands(commands)
        +clear_joint_commands(joints)
    }
    class SupportsModuleKinematics {
        <<interface>>
        +set_module_pose(id, pose)
        +set_module_twist(id, velocities)
    }
    class MockBackendAdapter
    class MuJoCoBackendAdapter
    class IsaacSimBackendAdapter
    BackendAdapter <|.. MockBackendAdapter : conforms
    BackendAdapter <|.. MuJoCoBackendAdapter : conforms
    BackendAdapter <|.. IsaacSimBackendAdapter : conforms
    SupportsJointCommands <|.. MuJoCoBackendAdapter : conforms
    SupportsJointCommands <|.. IsaacSimBackendAdapter : conforms
    SupportsModuleKinematics <|.. MockBackendAdapter : conforms
    SupportsModuleKinematics <|.. MuJoCoBackendAdapter : conforms
    SupportsModuleKinematics <|.. IsaacSimBackendAdapter : conforms
    BackendAdapter ..> BackendCapabilities : reports
    BackendAdapter ..> BackendHandleRegistry : load returns
    BackendAdapter ..> BackendStateSnapshot : snapshot returns
    BackendAdapter ..> ConnectionRequest : consumes
    BackendAdapter ..> ConnectionOutcome : create returns
```

Backend-native handles map stable ModSim identifiers onto engine objects.
They do not replace module, joint, or connector IDs in the semantic world.
Likewise, a snapshot contains the world-frame measurements needed by core
logic, rather than exposing an `MjModel`, renderer state, or a GUI object.

## Selection and capabilities keep simulator backends optional

`backends/registry.py` stores `BackendEntry` records containing a name, summary,
lazy loader, and installation hint. `create_backend()` resolves an explicit
name first, then `MODSIM_BACKEND`, then the mock default. Unknown names and
unavailable dependencies produce different backend errors. Constructor options
are forwarded to the chosen factory, keeping engine-specific settings out of
`BackendAdapter`.

Gravity, ground, and solver timestep are shared world settings in
`SceneSpec.world`; `SceneSpec.connection_budget` supplies backend-neutral sizing
hints for fixed and hinge storage. Explicit adapter options can override these
values. `RuntimeSession.create()` rejects world settings outside the adapter's
capabilities before loading. `backend_capabilities()` reads built-in declarations
without constructing adapters or importing simulators. Demonstrations express
physical requirements in `runtime/requirements.py`; solver tuning remains keyed
by engine. Registry viewer runners support in-process native viewing, while
Isaac's separate host owns its Inspector companion.

Importing the core package does not import MuJoCo, Isaac, or Studio. Checking whether
an optional backend is installed can invoke its loader, while normal named
registration remains lazy. A new engine can register its factory without
adding simulator imports to core modules.

A plain `pip install modsim-robotics` includes Studio and the mock backend.
Installing `modsim-robotics[mujoco]` adds the MuJoCo engine.
Isaac Sim uses a separate pinned simulator/Python environment selected at launch.
Default installation contents and core import boundaries are separate contracts: installed GUI
libraries are only loaded by clients that use them.

Studio's **Runtime** workspace passes the **Backend** selection explicitly;
its initial MuJoCo choice does not change the registry's mock fallback.
Switching engines preserves scenario tuning and updates native-viewer
availability. Changing the demonstration or using **Reset demonstration
settings** loads preset defaults. The backend-independent launch helper checks
factory importability without constructing an adapter. Asset compilation and
physical feature support are still checked when the runtime actually loads
and executes the selected backend.

Isaac's registered factory needs a live, host-owned `IsaacSimApplication`.
The Runtime Inspector's dedicated child constructs that application and
injects a configured adapter into the runner; the Qt process does not start
Kit. Studio saves its **Isaac Sim Python** choice in project settings and can
use a local default or `MODSIM_ISAACSIM_PYTHON`. **Native 3D viewer** controls the
Isaac window, while the dedicated process is used in both display modes.

Capabilities affect behavior: docking refuses before creation when runtime
constraints are unsupported; joint-command validation checks advertised modes
and the optional `SupportsJointCommands` protocol. A schema declaration is
therefore not a guarantee that every adapter can execute it. Other capability
flags let clients discover facilities such as a viewer or pose writing.

## The mock isolates semantic behavior

`MockBackendAdapter` in `backends/mock.py` creates one kinematic body per module
and reports that pose for every semantic link. It does not read URDF geometry,
simulate contacts or gravity, or articulate internal joints. Within a welded
group, stepping propagates the representative module's rigid motion to the
other members.

This is useful for testing connector decisions and assembly changes without
engine dependencies. `fail_next_connection()` and `set_constraint_force()` let
tests exercise refusal and overload paths deliberately. Reported mock forces
are injected values, not a mechanical force solution.

The mock explicitly refuses hinges instead of pretending a rigid weld has a
rotational degree of freedom. Its successful fixed-style welds establish
connection-lifecycle semantics; they are not a substitute for a dynamics test.
Use MuJoCo or Isaac Sim for supported articulated motion and contact-dependent scenarios.

## MuJoCo compiles a whole scene once

`MuJoCoBackendAdapter.load()` calls `build_scene()` in
`modsim_robotics_backend_mujoco/scene.py`. It requires a pack directory because
it reads mechanical assets. Each placement imports an asset under an instance
prefix, gets a root free joint, and receives connector sites at authored poses.
Declared effort-controlled joints get bounded unit-gear motors. The composed
spec also reserves inactive runtime constraints before compilation.

This flow diagram is a conceptual grouping of `build_scene()` stages. It shows
data preparation and compilation, rather than a second runtime state machine.

```mermaid
flowchart TD
    Inputs["RobotPack, asset root and SceneSpec"] --> Resolve["Resolve mechanical assets per placement"]
    Resolve --> Attach["Attach with instance name prefixes and initial poses"]
    Attach --> Bodies["Root free joints, effort motors and connector sites"]
    Bodies --> Pools["Reserve weld, hinge and contact-exclusion slots"]
    Pools --> Compile["Compile one MuJoCo model"]
    Compile -->|"success"| Registry["CompiledScene IDs and handle registry"]
    Compile -->|"compile error"| Failure["MuJoCoSceneError"]
    Registry --> State["Create MjData and run initial forward calculation"]
```

A root free joint makes a module movable rather than rigidly fixed to the
world. The optional ground is a scene setting; module placement must account
for its height. `step(dt_s)` uses whole compiled solver steps, so a positive
request is rounded to a number of engine steps rather than changing the
integrator timestep. `snapshot().time_s` is the actual time reached.

Snapshots measure link poses and world-frame twists, joint state, connector
site frames, and active constraint-force magnitudes. The core then resolves
connector velocities and makes semantic decisions from those measurements.

## Runtime docking claims precompiled resources

MuJoCo model topology is fixed after compilation. A runtime connection claims
an existing inactive slot, configures it, and activates it. Weld and hinge pools
are separate; automatic capacities are at least eight slots each, while
explicit pool settings may choose another capacity.
The slot registries are implemented in `welds.py` and `hinges.py`; their capacity
and claim/release operations are independent of connector compatibility policy.

```mermaid
sequenceDiagram
    participant Core as DockingManager
    participant Adapter as MuJoCoBackendAdapter
    participant Welds as WeldPool
    participant Exclusions as ContactExclusionPool
    participant Hinges as HingePool
    participant Model as MuJoCo model and data
    Core->>Adapter: create_physical_connection(request)
    alt Fixed connection
        Adapter->>Welds: claim(handle)
        alt Weld pool exhausted
            Adapter-->>Core: Refused outcome
        else Weld claimed
            Adapter->>Exclusions: claim(handle, body_a, body_b)
            alt Contact-exclusion reservation fails
                Adapter->>Welds: release(handle)
                Adapter-->>Core: Refused outcome
            else Both resources reserved
                Adapter->>Model: Configure body-relative weld and contact exclusion
                Adapter->>Model: Activate equality and run forward calculation
                Adapter-->>Core: Accepted handle
            end
        end
    else Hinge connection
        Adapter->>Hinges: claim(handle)
        alt No hinge slot available
            Adapter-->>Core: Refused outcome
        else Slot reserved
            Adapter->>Model: Configure two point equalities along connector-local axis
            Adapter->>Model: Activate both equalities and run forward calculation
            Adapter-->>Core: Accepted handle
        end
    else Unsupported constraint kind
        Adapter-->>Core: Refused outcome
    end
```

A fixed connection claims one weld and one contact-exclusion slot. The exclusion
suppresses contact for the exact constrained body pair, alongside authored
static exclusions; it does not disable collision throughout two articulated
modules or their assemblies. `welds.body_relative_transform()` converts the
connector-frame relationship into the body-relative relationship MuJoCo needs.

A hinge slot contains two `mjEQ_CONNECT` point equalities. Their anchors lie on
the line described by the connector-local hinge axis and authored separation.
Together they leave rotation about that line while constraining the other
relative degrees of freedom. Hinges retain collision and consume no weld
contact-exclusion slot. They are physical hinges, not a special visualization
of a fixed connection.

Release deactivates the corresponding equality or pair and returns pool resources.
Connection changes take effect within the adapter's declared delay: one internal
step for MuJoCo's default mode, or zero with `immediate_connection_changes=True`.
Controllers use `RuntimeSession.connection_change_pending()` when the next load
depends on a release or commit. Unexpected setup exceptions release claimed
slots before propagating; this resource cleanup is not a promise that every
other engine-side effect is transactionally reversible. Pool exhaustion or a
normal unsupported request returns a refusal, which core records as a failed
dock without adding a logical edge.

## Forces, controls, and present limits

Snapshots expose each active MuJoCo connection's world-frame force and moment
as a `ConstraintWrench`. The force acts on module A's connected link; the moment
is taken about connector A's origin. Weld rotational rows and hinge point-force
lever arms contribute the moment. `resolved_in(connector_frame)` yields normal
and shear force plus twist and bending moment. The derived `constraint_forces_n`
view still supplies force magnitudes for break-force overload handling; moments
are not mixed into a value expressed in newtons. Isaac Sim does not yet report
connection force or moment feedback.

`SupportsModuleKinematics` permits explicit root pose/twist control for setup
and authored scenarios. This differs from robot actuator commands.
`SupportsJointCommands` uses stable semantic joint IDs and declared control
modes. Current MuJoCo execution supports **effort**; commands persist until
replaced or cleared. Position and velocity control remain schema vocabulary,
not implemented controllers. See [planning and scenarios](planning-and-scenarios.md)
for the distinction between authored motion and physically driven behavior.

MuJoCo does not execute compliant, ball, or custom runtime constraints. The
mock's fixed-style connection path is not an implementation of compliant
dynamics; ball and custom requests are rejected by the core guards.
Full backend mapping resolution remains incomplete: authored link and joint
names must match the chosen asset, and a connector specified only by a named
`frame` is refused by the current MuJoCo path. Numeric `local_pose` is the
supported connector placement route. A simulation-profile validation pass does
not remove these implementation limits.

## Isaac Sim keeps the application and PhysX clock explicit

`IsaacSimBackendAdapter` imports URDF mechanics after its owning application
has started. It keeps semantic module/link/joint IDs mapped to namespaced USD
prims and native articulations. CPU PhysX advances through explicit
fixed-interval `simulate()`/`fetch_results()` calls while Kit's timeline stays
stopped. Application updates process rendering and input separately from the
physics clock.

Snapshots read native body tensors, convert scalar-last quaternions into
ModSim's `wxyz` convention, and shift world COM velocity to the semantic link
origin. Revolute and continuous joint measurements use radians. The optional
joint interface applies persistent atomic `effort` batches through native
articulation channels; readback is actuator effort rather than joint reaction.
Setup APIs can reposition whole modules or set root twists; persistent external wrenches
act at the root body's world centre of mass.

A fixed connection is a runtime `UsdPhysics.FixedJoint` outside the robots'
articulations. Its two local frames reproduce the accepted connector-relative
pose. The joint disables collision only between its linked bodies. Flushing
USD edits must produce a native PhysX creation notification before the
adapter accepts; removal likewise requires native destruction before core
releases the logical edge. Failed creation removes the partial joint and
returns a refusal. Existing collision filters are preserved.

The seven-module `smores_driver_to_snake` route uses the same
`ScriptedReconfigurationScenario` under all three engines. It stages whole
assemblies through root kinematics, preserving the core connection lifecycle.
The two online SMORES demos instead use the same feedback planner and wheel
effort controllers as MuJoCo, with an explicit temporary Isaac tire/skid/contact
profile. Low native isotropic tire friction (`0.05`) permits lateral slip;
a private dissipative longitudinal law adds force from actual wheel-ground
contact load, with gain `20 N/(m/s)` and a `0.95 × normal load` cap. Applying
that force at the measured contact point produces wheel torque through the
lever arm. There is no extra traction without measured positive contact load,
and no root steering wrench or state write. This differs from native material
anisotropy and MuJoCo's tire-pair model. The internal contact buffers are not
public contact-force feedback. Neither the source URDF nor semantic pack data is rewritten,
and implicit PD drives are disabled. The authored physical SMORES presets
use capability checks; their physical execution under Isaac Sim remains unverified.
The adapter also supports guarded nominal snapping, transactional fixed-joint
retargeting, and FreeSN fixed connections. Reaction-wrench feedback depends on
the native bridge and selected profile; the SMORES contact profile does not
advertise it. Hinges, ball joints, compliance, and position/velocity commands
remain unsupported. Consult the [backend contract](../reference/backend-contract.md)
for these capability boundaries. See the
[Isaac implementation guide](../contribute/isaacsim-backend.md) for the host
sequence, setup, and native acceptance tests.

For a new adapter, implement the protocol, report capabilities honestly, map
stable IDs to native handles, and exercise the shared lifecycle in
`tests/test_backend_conformance.py`. Keep simulator-specific imports and model
objects in the adapter package. The [Studio/Inspector explanation](studio-and-inspector.md)
shows how native rendering consumes this runtime without creating a second
physics owner; the [Python API reference](../reference/python-api.mdx) documents
the shared protocol and data types.
