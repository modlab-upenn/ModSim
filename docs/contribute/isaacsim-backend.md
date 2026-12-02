---
title: Developing the Isaac Sim backend
sidebar_label: Isaac Sim backend
---

The Isaac Sim implementation lives in `src/modsim_robotics_backend_isaacsim/`.
The adapter loads Generic Cube, articulated SMORES-EP, and heterogeneous
FreeSN scenes through ModSim's `RuntimeSession`, maps their links to temporary
USD prims, advances fixed-step CPU PhysX simulation, and reports measured poses
and velocities into canonical `WorldState`. The engine runs in its own Python
process. Fixed docking connections are confirmed by native PhysX before
core commit. Studio and the standalone Runtime Inspector can select Isaac Sim
and run the existing seven-module scripted Driver-to-Snake demonstration.
This integration targets Isaac Sim **6.2.0.0**
and Python **3.12**.

The registry exposes the backend without importing NVIDIA libraries. The Isaac
runtime host creates an adapter with its application and the selected physics
settings, then injects it into `RuntimeInspectorRunner.create()`. Selecting the
backend in Studio starts this dedicated host even when its 3D window is disabled.
The bounded developer checks below remain useful independently of the live
Runtime Inspector workflow.

## Run through Studio or the Runtime Inspector

Open a Studio project, select its associated Robot Pack, switch to **Runtime**,
and select **Isaac Sim**.
Set **Isaac Sim Python** to the Python executable of the installed Isaac Sim
environment. Save it in **Project settings** for reuse with the project;
**ModSim settings** can supply a default. An explicit launch override and
`MODSIM_ISAACSIM_PYTHON` are also supported. The path is not RobotPack metadata.
Isaac Sim and Studio retain separate Python environments; installation and
dependency requirements are described below.

Choose **SMORES Driver to Snake** with a compatible SMORES-EP pack to run the
same scripted route available under Mock and MuJoCo: seven modules, six initial
connections, and four release-and-redock actions. The route explicitly stages
whole assemblies through root kinematics. For actual feedback-driven wheel
motion, choose **Smores online assembly** or **Smores online driver to snake**.
These run the shared online planner with bounded efforts and an explicit Isaac
contact profile. Their presets enable gravity and ground with a 0.05 m height,
0.002 s timestep, and 360 s budget. The authored physical two-module and
Driver-to-Snake presets are capability-gated, with their physical execution
under Isaac Sim still unverified.

The standalone command uses the same host. Select an installed pack by its
library ID, as below, or supply its explicit directory; a source checkout is
not required to run an obtained pack:

```bash
modsim-robotics runtime smores_ep \
  --backend isaacsim --demo smores_driver_to_snake \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python \
  --duration 14 --dt 0.002
```

The online entry points use the same Inspector and separate interpreter:

```bash
modsim-robotics runtime smores_ep \
  --backend isaacsim --demo smores_online_assembly \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python
modsim-robotics runtime smores_ep \
  --backend isaacsim --demo smores_online_driver_to_snake \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python
```

Use the compatible pack's explicit directory instead of `smores_ep` when it is
not in the local library. See [online planning](../how-to/run-smores-online.md) for controller
scope, contact parameters, and the current validation limits.

The native 3D window is enabled by default for this command. Add `--no-viewer`
to run Isaac headlessly while the Qt Inspector displays the semantic state.
Isaac remains in its own process in either mode. With the 3D viewer enabled,
the host holds the completed scene until **Stop** or native-window closure;
without it, the host exits after completion. The Inspector retains the final
view and event log in both cases.

```mermaid
sequenceDiagram
    participant UI as Studio / Runtime Inspector
    participant Host as Isaac runtime host
    participant App as IsaacSimApplication
    participant Runner as RuntimeInspectorRunner
    participant Adapter as IsaacSimBackendAdapter
    participant PhysX as CPU PhysX
    UI->>Host: Start selected interpreter; initialize (protocol 4)
    Host->>App: Start on the host main thread
    Host->>Adapter: Construct with application and physics settings
    Host->>Runner: Create with injected adapter
    Runner->>Adapter: Load pack and initial scene
    Adapter->>PhysX: Import mechanics and confirm native joints
    loop Runtime steps
        Host->>Runner: Step the selected scenario
        opt Online SMORES feedback control
            Runner->>Adapter: Set validated persistent effort batch
        end
        Runner->>Adapter: Step and snapshot
        Adapter->>PhysX: Simulate fixed interval and read measured state
        Runner-->>Host: Frozen view, metrics, and event delta
        Host-->>UI: RuntimeFrame
    end
    UI->>Host: Pause / resume / stop
    Host-->>UI: Frozen pause frame and playback acknowledgement
    Host->>Runner: Shut down session and adapter
    Host-->>UI: RuntimeFinished
    Host->>App: Close native application
```

The host owns the native application; the runner owns its session and adapter.
Protocol version 4 carries immutable frames and contiguous event deltas over
stdin/stdout. Kit's native stdout and Python diagnostics are redirected to
stderr before startup so they cannot corrupt protocol records. The Studio
controller captures those diagnostics in the session log.

## Classes and ownership

The implementation has one lifecycle wrapper around NVIDIA's real application
and one adapter implementing ModSim's backend contract. The host starts the
application, supplies it to the adapter, and creates a `RuntimeSession` with
that adapter. The wrapper stores the NVIDIA object in `_app`; it does not
inherit from NVIDIA's class. Startup calls the constructor directly:

```python
isaacsim = importlib.import_module("isaacsim")
self._app = cast("_SimulationApp", isaacsim.SimulationApp(launch_config))
```

`_SimulationApp` is a private, typing-only `Protocol` describing three methods.
It is never instantiated and does not create another application layer.
`cast()` supplies type information; it does not wrap, convert, or validate the
returned object at runtime. There is no custom factory class.

```mermaid
classDiagram
    direction TB
    class RuntimeSession {
        <<ModSim core>>
        +create(source, scene, adapter)
        +step(dt_s)
        +process_docking()
    }
    class BackendAdapter {
        <<Protocol>>
        +capabilities()
        +load(pack, scene, root)
        +step(dt_s)
        +snapshot()
        +create_physical_connection(request)
        +remove_physical_connection(handle)
        +shutdown()
    }
    class IsaacSimBackendAdapter {
        +capabilities()
        +load(pack, scene, root)
        +step(dt_s)
        +snapshot()
        +set_joint_commands(commands)
        +clear_joint_commands(joints)
        +create_physical_connection(request)
        +remove_physical_connection(handle)
        +set_module_pose(module_id, pose)
        +set_module_twist(module_id, linear_m_s, angular_rad_s)
        +apply_module_wrench(module_id, force_n, torque_nm)
        +clear_wrenches()
        +shutdown()
    }
    class IsaacSimApplication {
        -bool _headless
        -bool _closed
        -_SimulationApp _app
        +start() None
        +require_running() None
        +update() None
        +close() None
    }
    class SimulationApp {
        <<NVIDIA>>
        +update() None
        +is_running() bool
        +close() None
    }
    class _SimulationApp {
        <<Protocol>>
        +update() None
        +is_running() bool
        +close() None
    }
    RuntimeSession --> BackendAdapter : uses contract
    RuntimeSession --> IsaacSimBackendAdapter : supplied adapter instance
    IsaacSimBackendAdapter ..|> BackendAdapter : structural implementation
    IsaacSimBackendAdapter --> IsaacSimApplication : uses running application
    IsaacSimApplication "1" *-- "0..1" SimulationApp : owns _app
    IsaacSimApplication ..> _SimulationApp : typing only
    note for _SimulationApp "No instances or inheritance relationship"
    note for IsaacSimBackendAdapter "Owns scene, PhysX stepping, and confirmed fixed joints; semantics remain in core"
```

The solid diamond denotes ownership of the actual engine object. The dotted
arrow to `_SimulationApp` denotes a source-level type dependency, not a chain
of runtime calls. The realization arrow to `BackendAdapter` means that the
adapter provides its required methods; Python inheritance is not required.
There is no inheritance hierarchy between the wrapper and NVIDIA's class.

The diagram focuses on runtime ownership and the backend contract. Supporting
types are data and errors, not additional managers:

| Type | Role |
| --- | --- |
| `IsaacSimProcessResult` | Immutable result returned to the parent by `check_isaacsim_process()`. |
| `IsaacSimApplicationError` | Application startup, thread-ownership, and lifecycle errors. |
| `IsaacSimProcessError` | Parent-side launch, timeout, and report-validation errors. |

The entry points and launcher below are module-level functions, not classes:

| File | Function or class | Responsibility |
| --- | --- | --- |
| `__main__.py` | `_main()` | Parse developer arguments, invoke the check, print its result. |
| `process.py` | `check_isaacsim_process()` | Launch the isolated interpreter, wait with a timeout, validate its report, return a result. |
| `_host.py` | `_main()` | Start Isaac, optionally create and step a ModSim session, service application updates, report, and shut down. |
| `_docking_demo.py` | `run_docking_demo()` | Stage two modules once, coast into contact, request core docking/release, and separate with an external force. |
| `_smores_contact.py` | `configure_smores_contacts()`, `apply_smores_traction()` | Configure temporary wheel/skid contacts and apply measured-load-bounded longitudinal tire forces for online SMORES. |
| `runtime_inspector_process.py` | `run_runtime_inspector_process()`, `main()` | Own the live Isaac application and injected runner; transport runtime frames and playback controls over protocol 4. |
| `adapter.py` | `IsaacSimBackendAdapter` | Import mechanics/articulations, own PhysX stepping and effort channels, report measured state, and confirm fixed joints. |
| `application.py` | `IsaacSimApplication` | Own the NVIDIA object and enforce its lifecycle and main-thread requirements. |
| `__init__.py` | Package exports | Expose public names without starting an engine. |

The adapter is called by the real `RuntimeSession.create()` and
`RuntimeSession.step()` paths. Physics execution lives in the adapter. The bounded docking driver is a
private module-level function. Consult the [backend contract](../reference/backend-contract.md)
for supported commands, connection kinds, and feedback capabilities.

## Bounded developer process and call sequence

```mermaid
sequenceDiagram
    box Parent development process
        participant CLI as __main__._main()
        participant Launch as process.check_isaacsim_process()
    end
    box Dedicated Isaac process
        participant Host as _host._main()
        participant Owner as IsaacSimApplication
        participant Kit as NVIDIA SimulationApp
        participant Session as RuntimeSession
        participant Adapter as IsaacSimBackendAdapter
        participant PhysX as NVIDIA PhysX
    end
    CLI->>Launch: Interpreter, pack, physics options, updates, timeout
    Launch->>Host: Spawn with startup arguments and isolated imports
    Host->>Owner: Construct inert wrapper
    Host->>Owner: start()
    Owner->>Owner: Check main thread, Python, version, and lifetime
    Owner->>Kit: Construct application directly
    opt Robot Pack supplied
        Host->>Host: Load pack YAML and construct SceneSpec
        Host->>Adapter: Construct with running application
        Host->>Session: create(loaded_pack, scene, adapter)
        Session->>Adapter: load(pack, scene, root)
        Adapter->>Kit: Import URDF and instantiate module prims
        Adapter-->>Session: BackendHandleRegistry
        Session->>Adapter: snapshot()
        Adapter-->>Session: Initial BackendStateSnapshot
        Session->>Session: WorldState.ingest(snapshot)
    end
    opt Physics steps requested for loaded pack
        loop Requested ModSim steps
            Host->>Session: step(dt_s, process_connectors=False)
            Session->>Adapter: step(dt_s)
            Adapter->>PhysX: simulate(fixed_dt, time), fetch_results()
            Session->>Adapter: snapshot()
            Adapter->>PhysX: Read rigid-body transforms and velocities
            Adapter-->>Session: Canonical BackendStateSnapshot
            Session->>Session: WorldState.ingest(snapshot)
            Host->>Owner: update() for application/rendering
            Owner->>Kit: update()
        end
    end
    loop Extra application updates before shutdown
        Host->>Owner: update()
        Owner->>Kit: update()
        Kit-->>Owner: Return from application-loop cycle
    end
    opt ModSim session loaded
        Host->>Session: shutdown()
        Session->>Adapter: shutdown()
    end
    Host->>Host: Write completed-work / shutdown-request report
    Host->>Owner: close() in finally
    Owner->>Kit: close() with native process shutdown
    Host-->>Launch: Process exit
    Launch->>Launch: Validate exit status and report
    Launch-->>CLI: IsaacSimProcessResult or exception
```

Importing the package or constructing `IsaacSimApplication` starts no engine.
`start()`, `update()`, and `close()` must run on the host's main thread. Only one
application startup attempt is allowed per process. A new run uses a new
process instead of attempting to restart Kit in place.

The parent reads a separate temporary report because Isaac's native logs can
write to stdout. It requires both successful application work, recorded just
before shutdown, and a zero exit status. A timeout kills and reaps the child.
When a pack was loaded, session and adapter cleanup finish before the success
report is written. The application remains alive until the host closes it.
The host uses NVIDIA's default fast-shutdown route because full extension
teardown can hang; `close()` can terminate the process without returning to
Python. A 30-second native shutdown watchdog and the parent timeout bound that
path. A report alone is never sufficient, and full extension teardown is not
claimed. Headless runs disable modal assert dialogs while retaining diagnostic
logs and normal driver checks. This report belongs to the bounded lifecycle
and loading/physics checks. The separate `runtime_inspector_process.py` host
uses the Inspector protocol for live commands and immutable runtime frames.

The application timeline remains stopped. The adapter attaches the stage to
PhysX and explicitly calls `simulate()` and `fetch_results()` for each solver
step. `IsaacSimApplication.update()` services the application and rendering;
it is not a physics step and cannot advance an additional timeline simulation.
Fixed joints are physical constraints confirmed by PhysX; core remains
responsible for compatibility, acceptance, logical connections, and events.

## Supported loading path

The fixtures are ordinary Robot Packs at `examples/robot_packs/generic_cube`
and `examples/robot_packs/smores_ep`. Their YAML remains the semantic description,
their URDF supplies mechanics, and
the imported scene supplies rigid bodies to PhysX. Observations use metres and
scalar-first `wxyz` quaternions, matching ModSim's canonical state contract.

The loading path supports single-link URDF modules and rooted trees with
fixed, revolute, continuous, or prismatic joints. All mapped links and joints retain
stable semantic/native handles. Generic
Cube is a 0.1 m cube with mass 1 kg and diagonal inertia approximately
0.001666667 kg·m². Separate placements have separate native prim paths and
stable ModSim instance IDs.

SMORES-EP imports five rigid links and four angular joints, retaining its
floating-base articulation. Its left and right wheel joints, tilt joint, and
pan joint remain physical joints; the robot is not flattened into one body.
Snapshots report measured child-link frames and angular joint position/velocity
in rad and rad/s. `JointState.effort` reads the native actuation channel in N·m;
it is not joint-reaction torque or connector load. Implicit drives are disabled.
The optional command interface implements `effort` only. Ordinary URDF loading
remains passive unless commands are submitted; wheel/ground contact geometry
is enabled only through the explicit online profile below.

The adapter uses an explicit `isaacsim` URDF mapping when supplied, otherwise
the pack's `urdf` mapping. Native USD catalogs and named connector frames are
not supported by this loading path; connector frames use numeric offsets
composed by ModSim from measured link poses.

The host owns application startup and shutdown. The adapter borrows that
running application and owns its imported scene resources. It does not create
a second application or accept semantic docking decisions on the engine's
behalf.

Use a fresh stage in the dedicated Isaac host. `load()` sets the stage's global
units to metres and kilograms and its up axis to Z. Loading is not
a merge operation for an arbitrary pre-existing USD scene with different unit
or axis conventions. It rejects a playing timeline or an existing physics scene.

Imported USD assets are temporary. Adapter shutdown removes its own
`/World/ModSim` subtree and conversion files and detaches its physics resources,
then the host shuts down Isaac.
The importer preserves the URDF link
structure with passive native joints. Movable placements retain a floating base;
`ModulePlacement(fixed=True)` anchors the root to the world while retaining
internal joint motion. Pose/twist setup writes and external root wrenches
refuse to move a fixed module. The optional asset-transformer pass is not used.
FreeSN's empty URDF wrapper is normalized in a temporary copy so its authored
semantic root and imported mechanical tree agree; source assets are unchanged.

## Physics stepping and observations

`IsaacSimBackendAdapter(application, ...)` keeps engine-specific settings at
the backend boundary:

| Option | Default | Meaning |
| --- | --- | --- |
| `gravity` | `(0.0, 0.0, -9.81)` | World acceleration in m/s². |
| `timestep_s` | `1 / 240` | Positive fixed PhysX solver interval in seconds. |
| `ground` | `False` | Add an owned horizontal collision plane. |
| `ground_height_m` | `0.0` | Plane height along world Z, in metres. |
| `contact_profile` | `None` | Explicit `"smores_ep"` or `"freesn"` temporary mechanics profile selected by the corresponding runtime host. |
| `constraint_time_constant_s` | `0.02` | Positive FreeSN fixed-weld response time in seconds; must cover at least two resolved solver intervals. |

`step(dt_s)` converts a positive requested interval to a whole number of fixed
solver steps, rounding to the nearest count with half-step ties rounded up and
a minimum of one. A zero interval does nothing; negative or non-finite values
are rejected. The caller reads `snapshot().time_s` for the actual simulated
time reached, which can differ from the requested interval after rounding.
Neither wall-clock time nor display refresh rate determines that value.

Snapshots read live PhysX body state rather than assuming authored USD
transforms are current. PhysX's `xyzw` quaternion order is converted to ModSim's
`wxyz`. Linear velocities are world-space m/s **at the link origin**; the
adapter accounts for the centre-of-mass offset with
`v_link = v_com + omega × (p_link - p_com)`. Angular velocities are world-space
rad/s. ModSim composes numeric connector offsets from these link poses and
twists; engine state does not change the Robot Pack's semantic description.

Prismatic joint positions, velocities, and applied efforts use m, m/s, and N;
rotational joints use rad, rad/s, and N·m. Native actuation-channel effort is
not constraint reaction feedback. With the matching optional native bridge,
`snapshot().constraint_wrenches` instead contains true reaction force and
moment from the last completed interval, in world coordinates and about
connector A's origin. The adapter shifts the native body-B-anchor moment to
that reference point; it does not substitute motor effort for a wrench.
Unsolved new connections have no load sample, and missing feedback for a live
solved joint invalidates further observation instead of reporting zero load.


`RuntimeSession.step()` remains the owner of the shared runtime pipeline:
adapter integration, measured snapshot ingestion, overload evaluation, and
connector processing. The adapter only supplies physics and observations.
Ordinary physics checks pass `process_connectors=False`. The docking demo uses
the same stepping path and explicitly calls `process_docking()` at measured
contact and release; semantic events still pass through core.

`set_module_pose()` and `set_module_twist()` support setup of a whole module,
including an imported articulation. They bypass dynamics and belong to initial
placement or testing. `apply_module_wrench()` instead stores a persistent
world-frame force/torque applied at the root body's centre of mass before each
solver step. `clear_wrenches()` removes it. The docking demo performs no root
pose or twist writes after initialization.

`RuntimeSession.set_joint_commands()` validates declared modes and canonical
limits before the adapter resolves a complete batch and changes persistent
effort targets. Isaac reapplies those native targets before each solver step;
`clear_joint_commands()` clears selected targets or all of them. Position and
velocity command modes remain unsupported. The online controller closes its
wheel-speed and pan/tilt feedback loops in ModSim rather than enabling implicit
engine PD drives.

## SMORES online contact profile

Only `smores_online_assembly` and `smores_online_driver_to_snake` cause the live
host to pass `contact_profile="smores_ep"`. The profile preserves URDF visuals,
inertials, links, and joints while adding temporary 40 mm tire cylinders, a
rear skid, swept face proxies, and contact filters. Faces contact one another
without dragging on the floor. Other passive/scripted runs keep the existing
URDF collision path. No source pack files or semantic YAML are changed.

Native isotropic material coefficients are ground `1.0`, tires `0.05`, skid
`0.08`, and faces `0.35`, with multiplicative combination. A private longitudinal
slip law adds rolling grip while retaining low lateral resistance. It is not
native anisotropic material support. Angular armature is 0.0005 kg·m² for
the wheels and 0.0002 kg·m² for pan/tilt. Passive viscous friction is
0.001 N·m·s/rad and 0.01 N·m·s/rad respectively, converted at the USD boundary.
These are provisional simulation parameters rather than calibrated hardware
values. No implicit position/velocity drives are enabled.

After a completed solver step, `apply_smores_traction()` obtains actual
wheel-ground data with PhysX 6.2's `get_normal_contact_data(dt_s)`. It computes
a normal-load-weighted contact point and the point velocity from world COM
velocity plus `omega × (point - COM)`. The force opposes longitudinal slip:

```text
F_long = clamp(-20 N/(m/s) × slip, -0.95 × F_normal, 0.95 × F_normal)
```

Applied at the wheel's measured contact point, this force naturally produces
the resisting wheel torque. With native friction its longitudinal bound is
at most `1.0 × F_normal`. It applies no extra force before the first completed
step, without contacts, or without positive measured normal load. The law is
dissipative and uses no root steering force, pose write, or velocity write.
Internal contact buffers serve this tire law only; public
`supports_contact_forces` and constraint-force feedback remain false.

The current native tire smoke observed 2,477 force calls, a 0.264 N peak force,
57.6 mm forward travel in 2 s, and 1.028 rad turning in 2 s. A genuine online
two-module docking action has also passed with the new law and no root control
after setup. With the same tire law, seven-module online assembly completed
through the real Studio host/protocol at 120.926 simulated seconds: all six
new goal actions committed with no replans and the exact six goal bonds in
one seven-module assembly. The seven-module online Driver-to-Snake run
completed through that host/protocol at 96.730 simulated seconds with no
replans. Its single-module schedule released all six initial bonds and
committed six new goal actions, ending with the exact six assigned snake
connections in one seven-module assembly. It recorded twelve successful docks
including six initial bonds and six successful releases. Both runs had zero
docking/undocking failures and unchanged source files. These are observed
integration results, not guarantees for arbitrary layouts or calibrated
hardware motion.

These results are specific to the online presets and current Isaac model.
The separate authored MuJoCo `smores_physical_driver_to_snake` preset uses fixed
routes and four replacements. Its approach controller now has bounded staging
recovery for lateral stalls, checked by its own physical regression. This
recovery does not change the online executor or Isaac contact profile; the
native online measurements above validate their own generated-route workflow.

The online executor is shared with MuJoCo. Fresh unconnected assembly retains
its depth and root-face barriers. Default component-preserving connected plans
retain correct bonds, build each moving component from its required children,
and attach it toward the root; independent branches may proceed concurrently.
The online Driver-to-Snake preset instead releases movable trains for
single-module execution, reassigns non-root modules for minimum travel, and
attaches parent-first. These schedules are derived from graphs and measured
positions; they do not implement general initial-to-goal graph correspondence.

Train navigation uses measured heading feedback and a single cosine reduction
of forward speed. Measured lookahead follows the same axle-centred arc as route
checks, and waypoint
advance checks the next leg before accepting an early turn. For a generated
clearance relocation, `clearing_for` identifies the requesting action: its
whole moving component brakes until its one owned relocator parks. Ownership
is released on completion, retry, or failure. Progress-stall timing pauses
during that wait, but the total 180 s action bound is retained. These controller
and scheduling rules do not establish completion without a measured native run.

Routing keeps `allow_existing_overlap_escape=False` by default and retains
the fresh-route 6 mm face-release exception. After a failed attempt, recovery
may retain or reduce a deeper pre-existing conservative footprint overlap,
using each primitive's current departure as its budget. It cannot deepen that
overlap or enter an obstacle that was clear. The terminal route leg, next-leg
guard, and measured recovery/retreat lookahead follow this rule; timed
reservations remain strict. This is a bounded escape rule for conservative
geometry, not a global reduction in navigation clearance.

## Confirmed fixed docking

The adapter accepts fixed connections, using measured connector-relative
frames or a guarded nominal snap. The core withholds a snap that would move a
fixed module or an already-connected point-side surface component; the adapter
also rejects unsafe snap requests before editing native state.

A connection joint is excluded from the robots' internal articulations. Its
contact-filter ownership covers the constrained body pair and any explicitly
requested extra pairs, while unrelated contacts and authored filters remain
intact. Multiple connections may share a filter; releasing one retains it while
another owner still needs it.

```mermaid
sequenceDiagram
    participant Core as Core DockingManager
    participant Adapter as IsaacSimBackendAdapter
    participant PhysX as Native PhysX
    Core->>Adapter: create_physical_connection(fixed request)
    Adapter->>PhysX: Author fixed joint and flush changes
    PhysX-->>Adapter: Native joint creation callback
    Adapter-->>Core: Accepted handle
    Core->>Core: DockCommitted and AssemblyMerged
    Core->>Adapter: remove_physical_connection(handle)
    Adapter->>PhysX: Remove joint and flush changes
    PhysX-->>Adapter: Native joint destruction callback
    Adapter-->>Core: Removal confirmed
    Core->>Core: UndockCommitted and AssemblySplit
```

A USD prim alone is not a successful physical connection. If PhysX does not
confirm creation, the adapter rolls the partial joint back and refuses the
request. Release similarly requires native destruction before core changes
the logical assembly. Neither operation advances simulation time; release
adds no separating impulse.

Fixed retargeting updates a batch of joint frames atomically without moving
root poses or stepping physics. A refused update leaves every target unchanged;
rollback failure blocks the scene rather than publishing uncommitted native
state. Hinges, balls, generic compliant connections, and custom constraints are
refused.

Force and moment capabilities depend on a matching locally installed optional
native feedback bridge. Metadata discovery does not start Isaac. The bridge
reads actual native joint constraint reactions; calibrated feedback requires
PGS, and the `smores_ep` contact profile does not advertise these capabilities.
FreeSN preflight requires both force and moment measurements plus retargeting,
so a missing bridge is reported before runtime startup.

Generic and SMORES connections retain hard fixed joints. The explicit FreeSN
profile uses root-anchored six-axis zero-width spring limits derived from
composite mass and inertia. This is a numerical fixed-weld approximation, not
support for the schema's compliant type or exact equivalence to MuJoCo's solver
softness. See the [backend contract](../reference/backend-contract.md) and
[FreeSN model](../reference/robot-models/freesn.md) for its response and load
conventions.

## Prepare the dedicated interpreter

Keep Studio's existing `.venv` and NVIDIA's environment separate. No editable
ModSim installation or extra desktop dependencies are needed in the Isaac
environment: the launcher stages only ModSim's core and backend namespaces in
a temporary import directory. It never adds Studio's entire `site-packages` to
the child's import path, so NVIDIA's pinned dependencies remain authoritative.
Select the interpreter explicitly; the code never assumes where a user
installed Isaac.

The Isaac interpreter must also satisfy ModSim's core NumPy, Pydantic, and
`ruamel.yaml` requirements from `pyproject.toml`. This launcher does not install
dependencies or copy Studio's dependency environment. If the YAML dependency
is missing, install it with that dedicated interpreter:

```bash
/absolute/path/to/isaac-environment/bin/python -m pip install "ruamel.yaml>=0.18,<0.20"
```

Preserve NVIDIA's installed dependency pins when adding a missing core package.

Supply that interpreter through `--python`, or set `MODSIM_ISAACSIM_PYTHON` and
omit `--python`. The explicit argument takes precedence. Use the environment's
`bin/python` path as written, preserving its virtual-environment symlink.

NVIDIA's usual license acceptance remains the user's responsibility; the host
does not set license-acceptance variables. Use an environment in which the
normal Isaac launch has already completed successfully.

## Load and step Generic Cube through ModSim

From the repository root, select the Robot Pack explicitly. Omitting `--steps`
preserves the loading-only check:

```bash
.venv/bin/python -m modsim_robotics_backend_isaacsim --python /absolute/path/to/isaac-environment/bin/python --pack examples/robot_packs/generic_cube --count 1 --log /tmp/modsim-isaacsim-cube.log
```

To run physics, add `--steps`. This command drops one cube from a root height
of 1 m onto a ground plane at Z = 0 for 240 steps at the default `1 / 240` s
solver interval, giving one simulated second:

```bash
.venv/bin/python -m modsim_robotics_backend_isaacsim --python /absolute/path/to/isaac-environment/bin/python --pack examples/robot_packs/generic_cube --steps 240 --ground --log /tmp/modsim-isaacsim-cube-physics.log
```

The command is a bounded developer check. It creates and steps the real ModSim
session in the child process. This bounded check returns its completed result
after child exit. Use the Studio or standalone Runtime Inspector workflow
above for live playback controls and streamed frames. Both hosts keep physics
stepping inside the child; neither sends one IPC request per solver step.

For a visual review of two independently falling cubes, run:

```bash
.venv/bin/python -m modsim_robotics_backend_isaacsim --python /absolute/path/to/isaac-environment/bin/python --pack examples/robot_packs/generic_cube --count 2 --gui --steps 480 --ground --updates 120 --log /tmp/modsim-isaacsim-cubes.log
```

The host adds review lighting and frames the loaded modules with the viewport
camera. Each requested physics step goes through `RuntimeSession.step()`,
followed by an application update for visualization. The timeline remains
stopped, and `--updates` adds application-loop cycles independently of physics.
Update counts and physics counts are not wall-clock durations or a promise of
real-time playback.

| CLI option | Helper argument | Default | Purpose |
| --- | --- | --- | --- |
| `--steps` | `physics_steps` | `0` | Number of session steps; zero keeps the loading-only check. |
| `--dt` | `timestep_s` | `1 / 240` | Solver and requested session-step interval, in seconds. |
| `--ground` | `ground` | `False` | Include a ground plane at world Z = 0. |
| `--height` | `height_m` | `1.0` | Initial module root height in metres. |
| `--demo` | `demo` | `None` | Select the bounded `dock_undock` cycle instead of an ordinary physics check. |

`--steps` and `--ground` require `--pack`; timestep and height settings affect
the pack-loading path. The helper is `check_isaacsim_process()`; its parameters
carry canonical SI values and do not depend on Studio display-unit preferences.
The command uses `--height` for initial placement even in a loading-only check;
direct Python callers choose
their initial poses in `SceneSpec`. Omitting `--ground` runs free fall
without a collision plane. With ground enabled, the 0.1 m cube rests with its
centre approximately 0.05 m above the plane, subject to the contact solver's
tolerances.

The command defaults to three application updates without a window and a
180-second wall-clock timeout. `--updates` changes the extra application
updates after physics; the result's `update_count` excludes the render update
after each physics step. `--timeout` changes the startup/cleanup allowance in
seconds. The
result includes the loaded pack ID, module count, `physics_step_count`, and
`simulation_time_s`. Docking reviews also report `demo`, `demo_completed`,
`dock_count`, and `undock_count`; ordinary checks report `None`, `False`, zero,
and zero for those fields. A requested docking review must confirm one dock,
one release, and completed separation. Measured-state diagnostics are saved by
`--log`; the
parent requires normal child exit and a matching report. Failures include a
diagnostic log tail.

Review the load through these entry points:

1. `RobotPackLoader` reads the manifest and semantic YAML.
2. `SceneSpec` identifies placements and their initial world poses.
3. `RuntimeSession.create()` calls the supplied adapter's `load()`.
4. `IsaacSimBackendAdapter` imports the URDF and returns native link handles.
5. The session requests `snapshot()` and ingests it into `WorldState`.
6. For each requested physics step, `RuntimeSession.step()` advances the
   adapter and ingests a fresh measured snapshot.

For the earlier application-only lifecycle check, omit `--pack`:

```bash
.venv/bin/python -m modsim_robotics_backend_isaacsim --python /absolute/path/to/isaac-environment/bin/python --log /tmp/modsim-isaacsim-lifecycle.log
```

That diagnostic starts Isaac and services a few application-loop cycles; it
does not load a robot or create a ModSim session.

## Review two-module docking

Select the demonstration explicitly. It requires a pack, `--count 2`, a positive
`--steps` budget, and no `--ground`; the host sets gravity to zero for this
review. For Generic Cube:

```bash
.venv/bin/python -m modsim_robotics_backend_isaacsim --python /absolute/path/to/isaac-environment/bin/python --pack examples/robot_packs/generic_cube --count 2 --demo dock_undock --steps 1200 --gui --log /tmp/modsim-isaacsim-cube-docking.log
```

For passive articulated SMORES-EP:

```bash
.venv/bin/python -m modsim_robotics_backend_isaacsim --python /absolute/path/to/isaac-environment/bin/python --pack examples/robot_packs/smores_ep --count 2 --demo dock_undock --steps 1200 --gui --log /tmp/modsim-isaacsim-smores-docking.log
```

Remove `--gui` for a headless run. These commands have a five-second simulated
budget at the default timestep; rendering and startup take separate wall-clock
time. A short budget or a failed docking stage produces a failed check rather
than a success report.

The private `run_docking_demo()` function performs this sequence:

1. Use core `stage_docking_assembly_pair()` once to align front-to-rear for
   Generic Cube or bottom-to-pan for SMORES-EP, with a 0.02 m initial gap.
2. Give the moving module a 0.02 m/s approach velocity once. PhysX integrates
   all subsequent motion, including the passive SMORES joints.
3. At a measured connector gap of at most 0.001 m, check compatibility and
   acceptance, request docking, and let core evaluate the actual guards and
   perform the two-phase native constraint commit.
4. Hold the confirmed connection for 0.5 s, then request release through core.
5. Apply a 0.04 N world force outward at the moving module's root centre of mass
   until the connector gap reaches 0.015 m, then clear the force.
6. Continue physics to the requested step budget. Each step has one application
   update; `--updates` adds its separate final application cycles.

This is a passive physics and fixed-constraint review. There is no ground,
gravity, wheel controller, magnetic attraction, or separating impulse on joint
removal. SMORES-EP retains its native five-link/four-joint mechanism, but this
demo does not use the MuJoCo-specific tire/skid model or claim wheel locomotion.

## Test and review

Run the GPU-free lifecycle, import, and process-boundary checks:

```bash
.venv/bin/python -m pytest --no-cov -m "not isaacsim" tests/test_isaacsim_application.py tests/test_isaacsim_process.py tests/test_isaacsim_adapter.py tests/test_isaacsim_docking.py tests/test_isaacsim_smores.py
```

The real engine test is opt-in. It runs from the development environment and
spawns the supplied Isaac interpreter; it does not need pytest installed in
NVIDIA's environment:

```bash
MODSIM_ISAACSIM_PYTHON=/absolute/path/to/isaac-environment/bin/python .venv/bin/python -m pytest --no-cov -m isaacsim tests/test_isaacsim_process.py tests/test_isaacsim_adapter.py tests/test_isaacsim_docking.py tests/test_isaacsim_smores.py tests/test_isaacsim_runtime.py
```

`tests/test_isaacsim_adapter.py` checks the real loading path, initial translated
and rotated poses, native mass/inertia and collision properties, and release
of owned scene resources. Physics checks cover free fall, ground contact,
simulated time, and live velocities. Its GPU-free checks cover the supported
subset, fixed-step interval handling, and lifecycle boundaries. The native
offset-centre-of-mass case verifies world velocity, link-origin conversion,
quaternion ordering, and angular motion in radians.

Docking tests exercise native confirmation before logical commit, measured
fixed-joint invariance under load, release, restored contact, and rollback when
native confirmation is missing. Passive articulation checks exercise mapped
links and joints without enabling joint commands. The host/process tests cover
strict demonstration evidence, module-versus-body counts, exact step/render
budgets, and failure reporting across native fast shutdown. They also run the
private scenario against core docking with a small force-driven test backend.

`tests/test_isaacsim_runtime.py` exercises the live protocol host with the full
SMORES-EP scripted route: seven modules, ten docking commits including initial
staging, four releases, and six final connections in one assembly. It verifies
pause/resume acknowledgements, frozen paused state, contiguous event delivery,
finite measured poses, exact final topology, and unchanged source assets.
Startup cancellation and failed initialization exercise the same terminal
protocol and cleanup path. Native fast shutdown can exit zero after an error,
so clients require `RuntimeFinished` and inspect its reason as well as process
exit; `RuntimeError` followed by a failed terminal reason is a failed run.

Review `adapter.py` for the supported asset subset, link mapping, fixed-step
execution, and snapshot conversion. Review `application.py` for engine import
order, main-thread ownership, and shutdown. Review `process.py` for interpreter
selection, timeout handling, and work/shutdown reporting. `_host.py` is the child entry point;
`_docking_demo.py` contains the bounded scenario, and `__main__.py` is the
developer command. `runtime_inspector_process.py` is the live Studio host with
pause/resume, stop, and final-scene lifetime control. The
[source map](../explanation/codebase-map.md) and
[Python API reference](../reference/python-api.mdx) describe the backend namespace.

Review changes against the [backend architecture](../explanation/backends.md)
and the repository contract in `docs/reference/backend-contract.md` before extending the supported scope.
The application-only check proves hosting; the loading-only check additionally
exercises asset import and initial canonical state. A physics run verifies the
rigid-body stepping path; docking tests additionally verify the measured fixed
constraint bridge. The live-host tests establish scripted runtime execution and protocol controls.
Dedicated effort, FreeSN mechanics, and known-load wrench tests establish the
bounded actuation and reaction-feedback paths described above; hosting or
loading checks alone do not. None of these checks establishes magnetic force
capture, unsupported connection types, or hardware-level fidelity.
