---
title: Continuous docking
---

This reference defines point-to-surface acceptance, shared surface occupancy,
measured attachment state, retargeting, wheel-driven sliding, and load release.
It extends [Docking semantics](docking-semantics.md) without changing ordinary
point-to-point mating. All lengths, forces, moments, speeds, and angles use
canonical SI units; quaternions use `wxyz` order.

## 1. Scope

A point connector can attach anywhere on a declared analytic spherical surface.
The runtime chooses an explicitly supported realisation and records it on the
connection. `driven_fixed`, passive `ball`, and `static_fixed` have the distinct
contracts in §7; the schema's `physical` value is not executable (§10).
The mock realises fixed connections only. MuJoCo supports fixed and ball
surface connections, and Isaac supports fixed surface connections with
retargeting. Force/moment overload checks require the corresponding advertised
measurements; public contact-force telemetry is not available.

## 2. Shared invariants

- **Event-only mutation.** `WorldState` changes only through events and
  `ingest`. Sliding writes no events (§6.3).
- **Two-phase commit.** A logical surface connection exists only after the
  backend accepts an ordinary fixed or ball request.
- **Deterministic ordering.** Candidate pairs are evaluated in sorted order.
  Several struts competing for one surface resolve in that order (§5.2).
- **Explicit degradation.** The runtime chooses a realisation from the
  backend's capabilities and records which one it used. A backend that lacks a
  primitive refuses it rather than faking it (§7.1).
- **Membership-derived assembly ids** and pair-derived connection ids
  (`connection_id(a, b)` in [ids.py](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics/core/ids.py)). A point
  connector holds at most one connection, so the pair id is unique while the
  connection is live, throughout its lifetime.
- **Core imports no simulator.** Surface geometry, slide integration, the
  differential-drive model and break limits are all in `modsim_robotics`.
- **Point-to-point docking** keeps its current behaviour bit for bit. SMORES-EP
  and M-Blocks packs declare no surface connectors, and surface fields are
  optional with a default that reproduces point-only behaviour. The writer
  leaves these fields out while they hold their defaults, so re-saving a
  point-only pack gives the same YAML as before and earlier builds can still
  load it (`robot-pack-format.md`, persistence).

## 3. Schema

### 3.1 Connector types

```yaml
connector_types:
  freesn_shell:
    interface: surface                # default "point"
    gender: genderless
    compatible_with: [freesn_magnet]
    allowed_orientations: {mode: continuous, values_rad: []}
    surface:                          # required iff interface: surface
      shape: sphere                   # only value in 0.1; plane/cylinder reserved
      center_m: [0.0, 0.0, 0.0]       # in the connector frame
      radius_m: 0.060
      capacity: 12                    # both papers
      min_separation_rad: 1.012           # just under 60 deg (58 deg); see 14.1
    acceptance_region:
      shape: sphere
      position_tolerance_m: 0.003     # seat-gap tolerance, see 4.1
      orientation_tolerance_rad: 0.10 # tilt from the normal
      max_relative_velocity_m_s: 0.05
    supports_undocking: true

  freesn_magnet:
    gender: genderless
    compatible_with: [freesn_shell]
    allowed_orientations: {mode: continuous, values_rad: []}
    acceptance_region: {...}
    physical_connection:
      constraint: fixed
      surface_realizations: [driven_fixed, ball, static_fixed]   # ordered preferences
    limits: {...}
    docking_policy:
      auto_latch: true
      alignment: nominal
      redock_cooldown_s: 0.2
      break_limits:                   # opt-in, see 8 and 14.1
        max_normal_force_n: 79.0      # seated on wheels (T-RO); NOT the 140-160 N contact pull
        max_shear_force_n: 49.0       # T-RO side direction (front: 54 N)
        max_bending_moment_nm: 1.6    # T-RO front direction (side: 1.8 N m)
        max_torsion_moment_nm: 1.3    # T-RO
```

Schema fields:

| Model | Field | Rule |
|---|---|---|
| `ConnectorTypeSpec` | `interface: ConnectorInterface = POINT` | `StrEnum` with values `point` and `surface` |
| `ConnectorTypeSpec` | `surface: SurfaceSpec \| None = None` | required iff `interface: surface`, forbidden otherwise (same pattern as `hinge`) |
| `SurfaceSpec` | `shape`, `center_m`, `radius_m > 0`, `capacity >= 1`, `min_separation_rad` in [0, π] | strict |
| `PhysicalConnectionSpec` | `surface_realizations: tuple[SurfaceRealization, ...] = ()` | empty selects the default; otherwise duplicate-free and allowed only with `constraint: fixed` |
| `PhysicalConnectionSpec` | `ball: BallConstraintSpec \| None` | optional while authoring; required for simulation of `constraint: ball` (§7.3) |
| `ConnectorLimits` | `max_torsion_moment_nm` | optional positive moment limit in N·m. |
| `DockingPolicySpec` | `break_limits: ConnectorLimits \| None = None` | opt-in per-axis breaking (§8) |
| `ConnectorSpec` | `magnet_height_joint: Identifier \| None` and `magnet_height_offset_m` (h₀, default 0) | optional prismatic joint whose position gives the magnet height h = h₀ − q (§8.2, A8) |
| `ConnectorSpec` | `surface_contact_links: tuple[str, ...] = ()` | links that touch a mated surface; excluded from colliding with it under `driven_fixed` (A4, §7.4) |
| `ConnectorSpec` | `surface_drive: SurfaceDriveSpec \| None` | `model: differential`, `left_joint`, `right_joint`, `wheel_radius_m`, `track_m` (§11) |

**`ball` parameters are optional while authoring.** A bare `constraint: ball`
is valid authoring data, so `ball:` is not required by the schema. The simulation profile reports a ball
without its anchor as `connector.physical_connection_unsupported`, and the
guards refuse it, exactly as before. `ball:` is forbidden on any other
constraint.

**On a pair that includes a surface connector, the authored `constraint` must
be `fixed`** (A7). The constraint that actually runs comes from the chosen
entry in `surface_realizations` and is recorded on `DockCommitted.constraint`.
A pair that declares no `surface_realizations` is realised as `static_fixed`.

`SurfaceRealization` takes the values `driven_fixed`, `ball`, `static_fixed`
and `physical`. The `physical` value is accepted by the schema but rejected
by the simulation profile.

### 3.2 Validator rules

- A surface type must declare `allowed_orientations` as `continuous`, or omit
  it.
- Two surface types are never compatible. Point-to-surface and point-to-point
  pairs are allowed.
- `surface_realizations` is meaningful only on a pair that includes a surface
  connector. On a point-only pair it is a warning in the authoring profile and
  an error in the simulation profile.
- Any authored constraint other than `fixed` on a surface pair is an error
  (`connector.surface_constraint_invalid`, A7). That includes `hinge`, whose
  line on a sphere is undefined.
- `physical` in `surface_realizations` is a warning in the authoring profile and
  an error in the simulation profile (`connector.surface_realization_unsupported`).
- `magnet_height_joint` must name a prismatic joint of the module, and the
  `surface_drive` joints must be revolute or continuous joints of the module.
- Every entry of `surface_contact_links` must be a link of the module: its root
  link, a joint's parent or child link, or a connector's parent link
  (`connector.surface_contact_link_unknown`, an error in both profiles).
- `max_torsion_moment_nm` is not a completeness requirement, so existing packs
  that declare normal, shear and bending only stay valid for simulation.
- A surface connector must be on the module's **root link**, or the simulation
  profile reports that the mock backend cannot place it. This is the existing
  mock limitation ([mock.py](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics/backends/mock.py) reports every link
  at the module pose), stated for this case.
- When both connector types declare `surface_realizations`, the lists must be
  identical. Otherwise the pair is rejected as conflicting, the same rule as
  for hinge parameters in `resolve_physical_connection`.

### 3.3 Authoring the realisation

The preference list belongs on `physical_connection`, not on the connector type
body and not in backend options.

- It describes how the physical hold is realised. That is what
  `physical_connection` already describes, and the hinge precedent put its
  parameters there, together with the conflict rule.
- It is a hardware fact. FreeSN's worm-gear wheels cannot be back-driven, which
  is why `driven_fixed` is physically reasonable. A pack author knows this; a
  backend does not.
- Backend options are engine-specific tuning and must not change semantics.

The runtime selects the first authored entry the backend supports and records
it (§7.1). `SceneSpec` does not provide a realisation-preference override.

## 4. Point-to-surface geometry

### 4.1 Acceptance

Let the surface connector's world frame be S, the sphere centre
c = S·`center_m`, and the radius R. Let the point connector's origin be p and
its world docking axis â.

```text
n        = (p − c) / |p − c|          outward normal at the closest point
q        = c + R n                    attachment point on the surface
gap      = |p − c| − R                signed seat gap (geometric)
```

| Criterion | Measured | Tolerance |
|---|---|---|
| `position` | the seat gap, evaluated with each side's acceptance shape (below) | `position_tolerance_m` |
| `axis_alignment` | angle between â and **−n** (antiparallel, as in `docking-semantics.md` §4.3) | `orientation_tolerance_rad` |
| `orientation` | always zero error, because both types are `continuous`. Spin ψ is recorded (§6.1) | n/a |
| `relative_velocity` | \|v_p − v_S(q)\|, where v_S(q) is the surface body's velocity **at q**, including the lever arm | `max_relative_velocity_m_s` |

The point side applies its acceptance shape to the offset q − p, expressed in
its own frame, exactly as `_position_satisfied` does for point pairs. The surface side's
offset is purely radial by construction, so its shape reduces to
\|gap\| ≤ tolerance. The stricter-tolerance rule (§4.1 of
`docking-semantics.md`) is unchanged.

**Seat gap and magnet height are distinct.** Magnet height h is not the position error.
For FreeSN, a strut is *seated* when its wheels and casters rest on the shell.
The magnets can then be anywhere in their −15 to +10 mm stroke. Two quantities
are therefore needed:

- the **seat gap**: geometric, measured at the point connector, and used for
  acceptance; and
- the **magnet height**: taken from the lift joint, and used for force and
  release (§8.2).

Authoring the FreeSN point connector on `strut_body` at the shell-contact apex
(`contact_upper` in the CAD notes) rather than on `magnet_array_*` has three
benefits. The seat gap becomes the true standoff. The connector works on the
mock, which has no articulated links. And a weld on `strut_body` leaves the
prismatic lift joint free, so the magnet height stays observable.

**Relative velocity must use v_S(q).** Today the connector velocity is the
parent body's velocity at the connector origin
([state.py:386](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics/core/state.py#L386)). For a shell connector that
origin is the sphere centre. A spinning node would look stationary there and
could latch a strut against a moving surface. This is the same defect that
`docking-semantics.md` §2.1 warns about for the lever-arm term.

### 4.2 Nominal snapping

The core builds a *virtual attachment frame* A_q at q. Its z axis is n, and its
x axis is the point connector's x axis projected onto the tangent plane, so the
measured spin is kept. A_q is expressed in the surface connector's **link**
frame and is used in place of the surface connector's `local_pose` everywhere
in the request (§7). The point side and A_q then form an ordinary point-to-point
pair:

- `measured` alignment freezes `pose_q.relative_to(pose_p)`;
- `nominal` alignment calls the existing `nominal_relative_transform` with
  A_q as the surface side and **roll 0**. A_q's x axis is already the point
  connector's own x axis projected onto the tangent plane, so roll 0 keeps the
  measured spin; passing the measured roll would turn the strut by that roll
  a second time. Snapping therefore removes gap and tilt and keeps the tangent
  position and spin. **No new snapping code is needed.**
- `orientation_rad` describes the committed relative pose. On a nominal
  surface commit it is therefore 0 on the `ConnectionRequest`, on
  `DockCommitted` and on `ConnectionRuntime`, not the measured roll that
  acceptance reported. On a measured commit, including one whose snap was
  withheld (§5.3), it is the measured roll. The spin about the normal lives in
  A_q and in the attachment (§6), not in `orientation_rad`.

### 4.3 Broad phase

The existing hash ([broadphase.py](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics/connectors/broadphase.py))
pairs *point origins* within `position_tolerance_m`. A shell connector's origin
is the sphere centre, about 60 mm from any magnet, so the existing hash never
pairs them. Surface connectors are therefore removed from the point hash, and
`candidate_surface_pairs` is added:

- insert the centre of every surface connector that has spare capacity, with
  cell size max(R) + max(`position_tolerance_m`) over the pack;
- query the 27 neighbouring cells for every resolved free point connector whose
  type lists a surface type in `compatible_with`, and keep the pairs with
  \|p − c\| ≤ R + tolerance;
- the tolerance in both is the largest `position_tolerance_m` of **every**
  connector type in the pack, point types included. It is the same detection
  radius the point hash uses, so a pair is detected (and its connectors marked
  `CANDIDATE_DETECTED`) whenever either side's tolerance could admit it.
  Acceptance then applies the stricter of the two tolerances (§4.1);
- emit the pairs in sorted order and merge them with the point pairs and the
  requested pairs before evaluation.

The expected cost is O(S + N) per step, for S point connectors and N surfaces.
Explicitly requested pairs are still always evaluated.

## 5. Multi-occupancy

### 5.1 Connector occupancy and lifecycle

| Consumer | Contract |
|---|---|
| `ConnectorInstance.connection_ids` | Sorted tuple of active connection IDs. The compatibility property `connection_id` returns the sole ID or None. |
| `is_engaged` and `has_capacity` | Engaged means at least one connection. A free point connector has capacity; a surface has capacity until its declared slot limit. Detection and guards use capacity rather than treating every engaged surface as unavailable. |
| Dock commit | Reject a connector without capacity, append the connection ID, and retain `DOCKED` while at least one connection exists. |
| Undock and failed attempts | Remove only the affected connection. A surface becomes `FREE` only when empty. Cooldown and failed-attempt state apply to the point side, so one strut does not lock out the shared surface. |
| Detection states | An occupied surface remains `DOCKED` rather than flickering through candidate states. Point-to-point broad phase uses point connectors; surface detection considers available capacity. |
| Ordered commit | At most one commit per point connector per pass. A surface may accept several, with guards rechecked against every earlier commit (§5.2). Requests become stale when the point is engaged or the surface is full. |
| Assembly membership | Pair-derived connection IDs, parallel graph edges, and neighbor reference counts retain their usual meanings. A shared surface does not merge separate connection records into one edge. |
| Metrics | `connector_count_docked` counts connectors, not slots. `surface_slots_occupied` counts occupied surface slots. |
| Lattice endpoints | A surface endpoint has no face label: its authored docking axis is not an attachment normal. |

### 5.2 Capacity and separation guards

For a surface connector C and a candidate attachment normal n:

```text
surface_full        len(C.connection_ids) >= capacity
surface_separation  min over existing connections k on C of angle(n, n_k) < min_separation_rad
```

Here n_k is the **measured** attachment normal of connection k from the current
sample (§6). Proposals from one pass are evaluated in sorted order. Before a
surface pair commits, `commit` re-evaluates both guards against
`connection_ids` as they stand, including commits made earlier in the same pass.
Of two struts that reach the same spot in the same step, the one first in
sorted order wins, and the other is refused with `surface_separation`. That
refusal is logged only if the dock was commanded, as for every other near-miss.

### 5.3 Side ordering

For a surface connection, **side A is always the point connector**. This holds
in `DockProposal`, `ConnectionRequest`, `DockCommitted` and `ConnectionRuntime`.
The connection id is still sorted (`connection_id` sorts internally), so ids
are unaffected. The reasons:

- The wrench is reported about connector A's origin
  (`ConstraintWrench` docstring; MuJoCo stores that origin once at commit in
  `_wrench_reference`, [adapter.py:840](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics_backend_mujoco/adapter.py#L840)).
  With the point side as A, the reference point is fixed in the strut and
  never moves when the strut slides.
- `wrench.resolved_in(point_connector_frame)` then gives normal, shear,
  bending and torsion directly in the magnet frame, which is the frame the
  break limits are written in.

The views already sort endpoints themselves
([topology.py `_connection_edge`](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics/model_views/topology.py)).
No consumer may require `connector_a < connector_b`: the
only ordering comparison is `DockingManager._canonical`, which keys requested
pairs, and planners key on connection ids. The requested-pair and detection
sets keep canonical sorted keys; only the proposal and everything after it use
point-first order.

**Snapping moves side A for a surface pair.**
`ConnectionRequest.snap_side` (default `"b"`) is set to `"a"` for surface pairs,
so the strut moves instead of the node and its other attached struts. Each
adapter either honors that side selection or refuses the request.

**A surface snap happens only when the strut is alone** (and
not placed `fixed`: a snap never moves a fixed module). Moving side A is safe
only when side A's assembly is the strut by itself. If the strut already
belongs to a larger assembly (for example it is docked to another node), the
snap would drag that structure or, when the dock closes a loop such as a
triangle of nodes and struts, could not be done at all. In that case the
commit keeps the **measured** pose: `DockCommitted.alignment` is `measured` and
`DockCommitted.nominal_alignment_withheld` is true. Every `DockCommitted` now
records the alignment it actually used. `alignment` describes the committed
pose; `nominal_alignment_withheld` is true exactly when nominal was requested
and the pose is measured, so it is never true together with
`alignment: nominal`. `docking-semantics.md` §7 tabulates the three cases. (The mock still refuses a side-A snap
that would move a weld loop, as a defence; the core no longer asks for one.)

## 6. Attachment state

### 6.1 Representation

```python
@dataclass(frozen=True, slots=True)
class SurfaceAttachment:
    normal_local: Vec3  # n in the surface connector frame
    frame_local: Transform  # A_q in the surface connector frame (spin included)
    seat_gap_m: float
    magnet_height_m: float | None  # from magnet_height_joint, if declared
```

`polar_rad`, `azimuth_rad`, `spin_rad` and `spin_reference_degenerate` are
derived properties of `SurfaceAttachment` (`modsim_robotics.core.surface`).

(θ, φ, ψ) are **derived display coordinates**, not canonical state. That
chart is singular at the poles. By
the hairy-ball theorem *no* tangent reference for ψ is continuous over the
whole sphere. A unit normal plus a frame has no singularity. The view DTO
reports θ and φ, and reports ψ against a documented reference (the surface
frame's x axis projected onto the tangent plane, falling back to y near ±x),
together with a flag when that reference is near-degenerate.

### 6.2 Canonical ownership

Attachment state lives in **`WorldState`**, as a lazily resolved accessor over
the current sample: `world.surface_attachment(connection_id)`. It is computed
from the two connector frames already resolved lazily, and cached per sample
stamp, so a step that reads no attachment pays nothing. It is not stored on
`ConnectionRuntime` (a plain dataclass whose fields come only from events) and
not on the snapshot (backends must not need surface semantics).

`ConnectionRuntime.relative_transform` keeps its current meaning: the pose
committed by `DockCommitted`. It is **not** rewritten as the strut slides,
because only events may write it. The live relative pose is the measured
attachment.

The attachment reaches the Runtime Inspector through the view DTO (§9), not
through a measured frame field. That keeps the rule that the inspector shows
generated views of canonical state.

### 6.3 Events

Sliding writes **no** events: no per-step events, and no slide start or stop
events.

- The attachment comes from samples. Like a module pose, it can be reproduced
  from events plus samples, which is the replay model.
- A slide command is controller intent, like a joint command, and joint
  commands are not logged either. The precedent from the planning work is that
  intent travels separately from canonical state (protocol version 3 carries
  planner intent beside the event log, not inside it).
- "Slide started" or "slide stopped" would have to be inferred from a velocity
  threshold, which is a presentation choice. A view or the scenario status can
  show it without changing the log.

`DockCommitted` carries `realization: SurfaceRealization | None = None` (§7.1)
and `attachment: SurfaceAttachment | None = None`, holding the attachment at
commit time. `ConnectionRuntime` copies them as `realization` and
`committed_attachment`. `UndockCommitted` is unchanged. The attachment at
commit is measured before any nominal snap; the snapped pose appears in the
live attachment from the next sample.

## 7. Backend contract

### 7.1 Realisations and degradation

| Realisation | Backend constraint | Capability required | Behaviour |
|---|---|---|---|
| `driven_fixed` | `FIXED` + retarget | `FIXED` in `supported_constraint_types` and `supports_connection_retarget` | Core integrates slide commands into a target attachment each step and sends one batched retarget. |
| `ball` | `BALL` anchored at the sphere centre | `BALL` in `supported_constraint_types` | Passive slide and spin about the centre under external load. Not wheel-driven in 0.1 (A3). |
| `static_fixed` | `FIXED` | `FIXED` | No sliding. Slide commands for this connection are refused with `SurfaceSlideError`. |
| `physical` | none | unavailable | Rejected by simulation validation (§10). |

At commit, the runtime tries the realisations in the resolved list whose
capability the backend advertises, in order. A backend refusal falls through
to the next one (A4), and only the last refusal fails the dock, with every
refusal in the detail. If no listed realisation is advertised, the dock fails
with `DockFailed(BACKEND_REFUSED)` and a detail naming the list and the
backend.
The chosen realisation is recorded on `DockCommitted` and `ConnectionRuntime`.
`DockCommitted.constraint` records the executed constraint type (`fixed` or
`ball`), so views and replay see what physically existed.

**Retargeting preserves connection identity.** Re-creating the constraint every k steps
changes its backend handle. A handle that changes outside an event breaks
event-only mutation. A handle change made through events produces
`UndockCommitted`, `AssemblySplit`, `DockCommitted` and `AssemblyMerged` every
k steps, which floods the log and changes the topology revision. Between the
remove and the create, nothing holds the strut. `static_fixed` is the honest
fallback, and the mock implements retarget cheaply (§7.2), so the slide
semantics can still be tested without a physics engine.

### 7.2 Retarget

Retargeting uses a capability flag plus an optional protocol,
as for `SupportsJointCommands` and `SupportsModuleKinematics`. The seven-method
`BackendAdapter` is unchanged.

```python
@dataclass(frozen=True, slots=True)
class ConnectionRetarget:
    handle: ConstraintHandle
    connector_a_local: Transform
    connector_b_local: Transform  # for surfaces: the new A_q in link B
    relative_transform: Transform


@runtime_checkable
class SupportsConnectionRetarget(Protocol):
    def retarget_physical_connections(
        self, updates: tuple[ConnectionRetarget, ...]
    ) -> tuple[bool, ...]: ...
```

- **One call per step** for every sliding connection.
- **Generic.** It retargets any fixed connection, not only surface
  connections.
- **Timing.** A retarget is a connection change under rule 5. It acts within
  `connection_change_delay_substeps` of the next step.
- **Atomic, as joint commands are.** The whole batch is validated before any
  update is applied. Each update gets a flag; `False` marks an update whose
  handle is not held or that the backend refused, and then **no** update in the
  batch was applied.
- **Refusal handling.** The slide driver drops the refused updates, resends the
  rest, stops sliding the refused connections and reports them in
  `RuntimeSession.surface_slide_report.refusals`. A backend may also implement
  the optional `ExplainsRetargetRefusals` protocol
  (`refusal_reason(update) -> str | None`). The driver calls it for each
  refused update before resending and uses the reason as
  `SlideRefusal.detail`, falling back to a fixed string. It does not raise: a refused
  loop retarget on the mock is a legitimate limitation, not an adapter bug. A
  batch whose result count does not match raises `BackendError`.

**MuJoCo.** Rewrite the weld's `eq_data` relpose,
which is `body_relative_transform` of the three new transforms, and nothing
else but the anchor: a surface weld is anchored at the strut
(body A), and the anchor moves with it (`backend-contract.md`, weld anchor). This is O(1) per connection and needs no recompile. No body is moved
directly: the weld drives both sides onto the new pose under its own solver
settings, like any other constraint error. Like a dock, the new pose acts from
the next constraint rows built, one internal step later, or at once with
`immediate_connection_changes`. A target that jumps is reached over a few
constraint time constants τ (the reserved welds' solref time constant); one
that moves at constant speed is followed with a delay of about 2 to 2.5 τ. The
wrenches of the last step are kept. The wrench reference follows
`connector_a_local`, which for a surface connection is unchanged because side A
is the point side (§5.3). A hinge handle and an unknown handle are refused, and
`refusal_reason` explains each. Direct moves remain only for a side-A nominal
snap at commit (§5.3).

**Mock.** The mock moves the connected component that contains **side A** (the
sliding strut), once this weld is ignored, as a rigid body so the commanded
relative pose holds. Side B and everything else welded to it stay put, so the
node and its other struts do not move (A1). It refuses a retarget when both
sides stay connected without this weld (a loop), and
`MockBackendAdapter.refusal_reason` explains why.

**Loops.** The two kinds of backend differ only on loops. A kinematic backend
(the mock) realises a retarget by moving one side, which would tear a closed
loop of connections, so it refuses a loop retarget. A physics backend (MuJoCo)
realises every retarget through its solver, which resolves a loop like any
other set of constraints, so it accepts one; a consistent slide of every
attachment in the loop then moves the whole loop. The main case is an
equilateral triangle of three struts on three nodes, turned about one node
(`test_a_triangle_of_three_struts_on_three_nodes_rotates_about_one_node`); a
tilted case of two struts between two nodes is also covered
(`test_a_tilted_loop_of_two_struts_on_two_nodes_slides`). Cross-backend
conformance therefore compares only cases without loops, and it compares the
constraint target each backend accepted (to 1e-6), not the measured pose,
which a physics backend reaches only after the solver has pulled it over.

### 7.3 Ball

A ball uses the general physical-connection specification:

```yaml
physical_connection:
  constraint: ball
  ball:
    anchor_m: [0.0, 0.0, 0.0]  # in connector A's frame
```

`anchor_m` is the pivot in **connector A's frame**; connector B's anchor is the
same point carried by the committed relative transform. For a surface
realisation, the core builds the spec itself: the
anchor is the sphere centre expressed in the point connector's frame at commit.
The backend therefore sees an ordinary ball request.

**`ball` is free-sliding only in 0.1** (A3). A ball holds the radial distance,
so nothing presses the wheels onto the shell, and wheel friction has no normal
load. A `ball` connection slides and spins passively under external load;
`set_surface_slide` on it raises `SurfaceSlideError`. Wheel-driven `ball` needs
magnetic preload, which is not part of the current execution contract.

**MuJoCo.** A pool of single `mjEQ_CONNECT`
equalities, sized by the already-existing `ConnectionBudget.ball` (or the
adapter's `ball_pool_size`). With no stated budget the pool is empty unless a
connector type in the scene can realise a ball, so packs without one compile
exactly as before. The anchors are `anchor_m` in connector A's frame and the
same point carried to side B by the committed relative transform. Wrenches
reuse the connect-row capture used for hinges, with one point. Like hinges,
ball constraints keep body collision, which the wheels need for traction, and
claim no contact-exclusion entry. A ball handle is refused by retarget with a
reason. Exhausting the pool refuses the connection (`DockFailed`); with only
`ball` in the list there is no fallback.

**Mock.** Refuse `ball`, as it refuses `hinge`. A kinematic backend cannot
represent the free rotation.

The other physical types are not used here. `compliant` is unsupported: it
needs the `solref` conversion described in `docking-semantics.md` §9. `custom`
is not used.

### 7.4 Contact exclusion

Under `driven_fixed`, any wheel contact that does not match the odometry loads
the weld, and that load feeds the per-axis break check. So:

- `ConnectionRequest.extra_contact_exclusions: tuple[tuple[str, str], ...]`
  defaults to `()`. Each pair is `(link of module A, link of module B)`, on
  top of whatever contact the backend already excludes between the two
  constrained links. Unlike `surface_realization`, the field is binding;
- for a `driven_fixed` surface connection, the core fills it with every
  (point-side link, surface link) pair whose point-side link is listed in
  `ConnectorSpec.surface_contact_links` (FreeSN: the four wheels and the strut
  body), in authored order without duplicates. `static_fixed` and `ball`
  requests carry none;
- a backend that cannot honour the exclusions refuses the request, and the
  runtime falls through to the next realisation (§7.1). The mock has no
  contact and honours any pair whose links exist. MuJoCo honours a pair that
  resolves, from `1 + k` entries reserved per weld slot, where `k` is the
  longest `surface_contact_links` in the scene.
  The entries are claimed and released with the weld, all or nothing, so a
  strut whose wheels are separate bodies docks as `driven_fixed`. MuJoCo
  refuses an unknown link and any exclusion on a hinge;
- A steady-slide regression measures the residual weld wrench. With the wheels pressed
  0.2 mm into the shell, gravity off and the strut coasting at about 13 mm/s
  on its wheels, the weld carries about 0.34 mN and 1.1e-5 N·m. The
  regression bounds are 2 mN and 1e-4 N·m, about 1/24000 and 1/13000 of the
  magnet's smallest force and moment limits. Without the wheel exclusions the
  pressed rims drag on the shell, stall the wheels, and load the weld about
  a thousand times harder (about 0.35 N), which is the load A4 removes.

### 7.5 Contact forces

`BackendCapabilities.supports_contact_forces` is reserved: the snapshot has no
public contact-force field ([snapshot.py](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics/core/snapshot.py)).
Internal engine contact buffers do not constitute connector reaction wrenches
or a backend-neutral contact telemetry API.

### 7.6 Changes to `ConnectionRequest`

These are defaulted fields after the existing ones, as was done for hinges:

```python
surface_realization: SurfaceRealization | None = None
surface_center_link_b: Vec3 | None = None  # informational; ball anchors are in the spec
```

`connector_b_local` carries A_q, `physical_connection` carries the realised
spec (`fixed`, or `ball` with its anchor), and A is the point side. A backend
that ignores the two new fields still builds the correct constraint. A third
field, `snap_side: Literal["a", "b"] = "b"`, says which side a nominal snap
moves (§5.3); a backend that cannot snap side A must refuse such a request.

**Open question 1, answered.** Reuse `ConnectionRequest`. The hinge
precedent added only a sub-spec under `physical_connection` and one defaulted
field on the event and on the runtime record. It did not add a sibling request
type. A surface connection reduces to a fixed or ball request between a real
connector frame and a virtual one. A sibling type would make every backend
branch on it for no physical difference.

### 7.7 Capabilities

| Field | mock | MuJoCo | Isaac Sim |
|---|---|---|---|
| `supports_connection_retarget` | yes | yes | yes |
| `supported_constraint_types` | `{FIXED}` | `{FIXED, HINGE, BALL}` | `{FIXED}` |
| Constraint force/moment feedback | injected force only | force and moment | matching optional bridge and supported profile |

`BackendRequirements.surface_slide` requires connection retargeting (A3).
FreeSN scenarios also require effort control and both force and moment feedback;
a passive ball constraint or a missing native bridge cannot satisfy those gates.

## 8. Load and release

### 8.1 Per-axis break limits

`DockingPolicySpec.break_limits` is an **opt-in** field. The existing
`ConnectorLimits` is not reused for breaking, because the generic cube,
SMORES-EP and M-Blocks packs already declare `limits` as datasheet
documentation. M-Blocks declares a 23 N normal limit, and consuming it could
break the existing hinge pivots. This has not been measured. With `break_limits`
declared, `RuntimeSession._evaluate_overloads` decomposes the wrench about
connector A's **world docking axis** â (the axis is authored in the parent-link
frame and need not be the connector frame's z):

```text
normal   max(F·â, 0)      shear    |F − (F·â)â|
torsion  |M·â|            bending  |M − (M·â)â|
```

**Sign convention.** F and M are what the connection applies to side A
(`backend-contract.md`, constraint wrenches), and â points from connector A toward
side B. F·â > 0 is therefore the connection pulling A back toward B: tension,
the load that separates the pair. Only tension counts as normal load.
Compression (F·â < 0, side A pressed into side B, for example a strut whose
wheels carry load) is carried by contact and never releases a connection, so
the normal quantity is clamped at zero. Shear, torsion and bending have no
sign. The MuJoCo wrench gives F·â > 0 when the modules are pulled apart.

The whole-force `break_force_n` check runs first, as before. For each axis
quantity, the lower limit of the two sides governs. The first exceeded quantity
is reported as `ConnectorOverloaded(quantity=...)` with values in that
quantity's unit, and the connection is released. The wrench is read only when
`break_limits` are declared, because a backend may compute moments lazily.
`ConnectorOverloaded.quantity` defaults to `"force_magnitude"`, so events without that field retain their whole-force meaning, and a per-axis event does not overwrite
`ConnectionRuntime.measured_force_n`.

Checking a moment limit needs `supports_constraint_torques`. On a backend
without it, a moment limit is a `BackendError` from `RuntimeSession.create`,
raised before the backend loads, not a silently skipped check. The mock
reports `torque_nm=None`, matching its capabilities; `set_constraint_force`
also accepts a world-frame force vector.

**Every exceeded axis releases the connection; that is an approximation**
(A5). Real FreeSN slips when shear or torsion exceeds its limit and detaches
only under excess normal force or bending. Slip under load is out of scope
until `physical` mode.

### 8.2 Magnet height and release

If the point connector declares `magnet_height_joint`, its measured magnet
height is h = h₀ − q_lift, where h₀ is `magnet_height_offset_m`. Positive joint
travel protrudes the magnet. `WorldState.magnet_height_m` and
`SurfaceAttachment.magnet_height_m` report this length in metres. The joint,
not the geometrically constrained seat gap, is the height source.

A point connector type may declare `docking_policy.magnet_release_height_m`.
After the load checks, each step releases a connection whose point-side magnets
are lifted above that height. The event is
`ConnectorOverloaded(quantity="magnet_height")`, with measurement and threshold
in metres; `magnet_lifted` refuses new docks while the magnets remain lifted.
FreeSN uses 3 mm. This threshold does not change the connection's load limit
before release, and it does not claim to implement a magnetic force-distance
curve F(h). `docking-semantics.md` §8 states the lifecycle contract.

## 9. Views and the Runtime Inspector

- `DockedConnectionEdge` carries `attachment: SurfaceAttachmentDTO | None = None`
  (normal in the surface frame, θ and φ, ψ with a degeneracy flag, seat gap,
  magnet height) and `realization: SurfaceRealization | None = None`. Both are
  filled for topology and lattice edges. A lattice edge's surface endpoint has
  no face label (`source_face`/`target_face` and their residuals are `None`). Edge and node sets are
  unchanged. The topology builder's cache token already includes
  `sample_sequence`, so a sliding attachment refreshes the view without a
  topology revision.
- Model-view DTOs and protocol messages are `extra="forbid"`
  ([models.py](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics/model_views/models.py),
  [inspection_protocol.py](https://github.com/modlab-upenn/ModSim/blob/main/src/modsim_robotics/runtime/inspection_protocol.py)), so
  these fields belong to Runtime Inspector protocol 4. Both ends of a live
  Inspector session must use the same installed protocol version.
- Discrete identity is a separate builder,
  `spherical_attachment`, configured
  with `subdivision: icosphere_2`. A frequency-2 icosphere has 42 vertices and
  80 faces, which matches the T-RO paper's 42 sensors and 80 spherical
  triangles (confirmed, §14.1).
  The builder reports each attachment's triangle index and residual, and also
  its nearest vertex (the T-RO sensors sit on the 42 vertices), and derives
  its result without writing to `WorldState`, as the cubic lattice does. The
  grid is in each surface connector frame and may be rotated by
  `grid_orientation_local_wxyz`. `model-view-recipes.md` states the full contract.
  The Runtime Inspector renders the spherical grid and attachment markers.
- Topology and lattice edge tooltips list the realisation, normal, θ, φ, ψ,
  seat gap, and magnet height. A surface endpoint has no lattice face label.
  The spherical renderer consumes the same immutable attachment data.

## 10. Unsupported physical-field realisation

`physical` is a reserved schema value and is rejected by simulation validation.
There is no executable magnetic force-distance curve, batched per-link field
API, or public contact-force snapshot on which such a realisation could rely.
A backend must not silently replace it with an ideal fixed connection. The
joint-height release rule in §8.2 is a threshold approximation, not F(h).

## 11. Slide driving

The core holds a `SurfaceSlideDriver` beside the `DockingManager` in
`RuntimeSession`. It is not part of `WorldState`.

- `session.set_surface_slide(connection_id, SurfaceSlideCommand)` takes a
  backend-neutral command: a tangential velocity in the attachment frame (m/s)
  and a spin rate (rad/s). It is validated like a joint command. An unknown
  connection, a non-sliding realisation or non-finite values raise
  `SurfaceSlideError`.
- Only `driven_fixed` connections accept commands. `static_fixed` and `ball`
  raise `SurfaceSlideError` (A3), as does a backend without
  `supports_connection_retarget`. Commands persist until
  `clear_surface_slide` or until the connection is released. A command
  belongs to the connection it was set for, not to the connector pair: a
  release followed by a re-dock of the same pair ends it, even within one
  docking pass. Connection ids and backend handles are both derived from the
  pair, so the driver drops a command when an `UndockCommitted` for its id is
  among the step's events, or when the connection now present has a different
  `created_at_s` (a release outside `step`, such as a direct
  `process_docking`).
- A drive model on the point `ConnectorSpec` turns wheel joint rates into that
  command: `surface_drive: {model: differential, left_joint, right_joint,
  wheel_radius_m, track_m}`. The pure function
  `differential_slide_command` implements it, and
  `session.drive_surface_slide_from_wheels(connection_id)` feeds it the
  measured wheel rates. Each step's slide update reads the point module's left
  and right wheel velocities from that step's sample and integrates the
  resulting command, so the attachment follows wheel odometry. The connector
  must declare a `surface_drive` whose two joints the backend reports
  (otherwise `SurfaceSlideError`), and a later `set_surface_slide` or
  `clear_surface_slide` ends it. The model's conventions are in the
  attachment frame (z the outward normal): forward is +x, the left wheel is
  on the +y side, and the spin is positive when the right wheel is faster. On
  MuJoCo, a forward roll and a turn in place of the synthetic wheeled strut
  settle within 10 µm and 1 µrad of the odometry integrated from the measured
  rates; while moving, the strut lags by the weld's tracking delay (§7.2).
  On a sphere of radius R the forward roll is converted at the
  wheels' contact-point radius ρ = √(R² − (track/2)²), the contact points'
  distance from the axis the strut turns about: the strut turns at
  r(ω_l + ω_r)/(2ρ), and the attachment point moves R/ρ times the mean rim
  speed. This is T-RO 2023 Eq. 7 with l_w = `track_m`, and
  `test_on_a_sphere_the_drive_model_is_t_ro_equation_7` checks it against
  the equation written out independently. A track as wide as the sphere is
  refused with `SurfaceSlideError`. The spin is unchanged. Using R in place of
  ρ would understate FreeSN's forward speed by about 8.3 %.
- Step order: `adapter.step` → `snapshot` → `ingest` → overloads → docking pass
  → **slide update**. The slide update integrates each `driven_fixed` command
  on the sphere (a rotation about the centre plus a spin about the normal) and
  sends one retarget batch. Running after the docking pass means connections
  released in this step are skipped, and connections committed in this step
  start sliding at the next one. The world measures each retarget at the next
  ingest. The commanded target is integrated from the measured attachment at
  the time the command was set.

**Sliding is guarded** (A2). Before sending a batch, the update checks each
target against the other connections on the same surface: their new targets if
they were processed earlier in this step, otherwise their measured attachments.

- A target inside `min_separation_rad` of another connection is clamped to the
  boundary along the commanded great circle (found by bisection, so it never
  lands inside). The spin part of the command still applies.
- An attachment already inside the boundary (for example after physics pushed
  it there) may only move away; a move that would bring it closer is dropped.
- Commands are processed in sorted connection-id order, so two struts closing
  on each other in one step give the same result on every run.

Clamps are reported in `RuntimeSession.surface_slide_report.clamps`, not as
events; like the command, a clamp is controller-side (§6.3).

## 12. Verification boundary

Schema and pure geometry tests exercise the stricter tolerances, surface-frame
velocity, deterministic capacity/separation guards, nominal snapping, and
sample-derived attachment coordinates. Cross-backend conformance compares
accepted targets and lifecycle events rather than requiring a physics solver's
transient pose to equal a kinematic backend's instantaneous pose. Native
physics checks cover retargeting, exclusion ownership, true reaction wrenches,
wheel odometry, gravity holding, and release. These tests do not turn a
kinematic mock into a contact or force model.

## 13. Limits

Surface geometry is spherical only. `ball` is passive and cannot satisfy a
wheel-driven slide requirement. Per-axis overload release is a connector
failure approximation, and magnet-height release is a joint threshold rather
than a measured force curve. Realisation preferences are authored on connector
physical-connection specifications; there is no per-scene override field.

## 14. Physical quantities and additional conventions

### 14.1 FreeSN physical quantities

Sources are Tu et al., ICRA 2022 and T-RO 2023. The T-RO value governs where the
papers differ; the [FreeSN model](robot-models/freesn.md) records provenance and geometry.

| Quantity | Value to use | Source and notes |
|---|---|---|
| Shell diameter / thickness | 120 mm / 0.8 mm | both papers |
| Capacity | 12 | both papers |
| Minimum separation | 1.012 rad (about 58°), just under 60° | Admits equilateral triangles with about 2° margin; twelve struts at icosahedron vertices (63.4° apart) also fit. The guard rejects measured angles below the limit. |
| Discrete grid | 42 vertices, 80 spherical triangles | T-RO: sensors sit at the icosahedron's vertices and edge midpoints. This confirms the `icosphere_2` inference in §9. |
| Magnet pull with the magnets touching the shell | about 140 N (T-RO), 160 N (ICRA) | Wheels lifted. This is **not** the normal strength of a seated strut. |
| Normal strength, seated on wheels | **about 79 N** | T-RO. The magnetic force is shared with the wheels. Shear, bending and torsion reach their maxima in this state. |
| Shear | 49 N side, 54 N front | T-RO (ICRA: 45 N). Use 49 N as the single isotropic value in 0.1. |
| Bending | 1.6 N·m front, 1.8 N·m side, at about a 9 cm arm | T-RO (ICRA: 1.5 N·m). Use 1.6 N·m in 0.1. |
| Torsion | 1.3 N·m | T-RO (ICRA: 1.5 N·m) |
| F(h) | plots only | ICRA Fig. 3, T-RO Fig. 2. Text anchors: maximum at contact, under 30 N by about 8 mm. A strut can pull off once h > 3 mm (ICRA). A digitised force curve is not part of the current model. |

### 14.2 Protocol and attachment ownership

The Runtime Inspector uses protocol 4, including optional attachment and
realisation fields. `WorldState` and its ingested samples remain canonical;
sliding and view generation do not invent topology events.

### 14.3 Additional conventions

These identifiers name technical rules also used by the conformance tests:

- **A1** (§7.2): a mock retarget moves side A's component, leaving side B fixed.
- **A2** (§5.2, §11): separation is enforced during sliding by clamping at its boundary.
- **A3** (§7.1, §7.3, §7.7): `ball` is passive; only fixed retargeting satisfies `surface_slide`.
- **A4** (§7.4): `driven_fixed` requests own the additional contact exclusions they require.
- **A5** (§8.1): every exceeded axis releases; normal force counts tension only.
- **A6** (§1): the mock advertises and realises fixed constraints only.
- **A7** (§3.1, §3.2): a surface pair authors `constraint: fixed`.
- **A8** (§8.2): `magnet_height_offset_m` supplies the defaulted height offset h₀.
