# Continuous docking 0.1

**Status: Phases 1 to 4 implemented (Phase 3 = MuJoCo, in parts 3a and 3b,
§14.6; Phase 4 = the FreeSN pack, §14.7); Phase 5 is draft.**
The schema, validator, core semantics and mock backend (§14.4), and the
contract and cross-backend conformance work (§14.5), the MuJoCo work (§14.6)
and the FreeSN pack (§14.7) run and are tested. Sections and bullets marked
*(Phase 5)* are still draft contract. **§14
records the review decisions. Where §14 and an earlier section differ, §14
wins;** amendments that are implemented have been folded into the sections
they amend. The implemented parts are also stated in `docking_semantics.md`,
`backends.md`, `robot_pack_spec.md` and `model_views.md`.

Implemented in Phases 1 to 4:

| Area | Code |
|---|---|
| Schema and validator rules (§3) | `robot_packs/schema.py`, `robot_packs/validator.py` |
| Surface geometry and attachment state (§4, §6) | `core/surface.py`, `WorldState.surface_attachment` |
| Point-to-surface acceptance and broad phase (§4) | `connectors/surface.py` |
| Multi-occupancy, guards, side ordering (§5) | `core/entities.py`, `core/state.py`, `connectors/guards.py`, `connectors/docking.py` |
| Realisation selection and retarget contract (§7) | `connectors/docking.py`, `backends/base.py`, `backends/mock.py` |
| Per-axis break limits (§8.1) | `runtime/session.py` |
| View fields and protocol version 4 (§9) | `model_views/`, `runtime/inspection_protocol.py` |
| Slide driving (§11) | `runtime/surface_slide.py` |
| Contact exclusion on the request (§7.4, A4; Phase 2) | `ConnectionRequest.extra_contact_exclusions`, `connectors/docking.py`, both adapters |
| `spherical_attachment` builder (§9; Phase 2) | `model_views/spherical.py` |
| MuJoCo retarget, side-A snapping, exclusion slots per weld (§7.2, §7.4; Phase 3a) | `modsim_backend_mujoco/adapter.py`, `scene.py`, `welds.py` |
| MuJoCo ball pool and wrenches (§7.3; Phase 3b) | `modsim_backend_mujoco/adapter.py`, `scene.py`, `welds.py`, `wrenches.py` |
| Wheel-driven slides (§11; Phase 3b) | `RuntimeSession.drive_surface_slide_from_wheels`, `runtime/surface_slide.py` |
| Interim magnet-height release (§8.2; Phase 4) | `DockingPolicySpec.magnet_release_height_m`, `RuntimeSession._evaluate_magnet_releases`, the `magnet_lifted` guard in `connectors/guards.py` |
| FreeSN pack and demos (Phase 4) | `examples/robot_packs/freesn`, `examples/scenarios/freesn_demos.py`, `docs/freesn.md` |

Tests: `tests/test_continuous_docking.py`,
`tests/test_continuous_docking_schema.py`, `tests/test_surface_slide.py`,
`tests/test_break_limits.py`, `tests/test_mock_constraint_types.py`,
`tests/test_studio_surface_round_trip.py` (Studio edit, save and reload keep
the new fields) and, from Phase 2, the point-to-surface section of
`tests/test_backend_conformance.py` and `tests/test_spherical_attachment_view.py`,
using the synthetic pack in `tests/surface_fixtures.py`; from Phase 3,
`tests/test_mujoco_surface_docking.py` and `tests/test_mujoco_balls.py`, with
the MuJoCo-compilable sphere node and wheeled strut in
`tests/surface_assets.py`; and from Phase 4, `tests/test_magnet_release.py`,
`tests/test_freesn_example_pack.py` and `tests/test_freesn_demos.py`, on the
FreeSN pack.

Continuous (freeform) docking means a point connector can attach **anywhere**
on a surface connector, several point connectors can share one surface, and an
attached point connector can keep sliding over the surface. The first target is
FreeSN: a strut's magnet array attaches anywhere on a node's steel sphere.

Physical figures were checked against both FreeSN papers during review
(§14.1). The magnet force curve F(h) appears only as plots, so it still has to
be digitised before Phase 5.

## 1. Summary of the verdicts

| Hypothesis | Verdict | Where it changes |
|---|---|---|
| `interface: point \| surface`, sphere shape, `capacity`, `min_separation_rad` | **Holds** | §3 |
| Position error is the magnet height h = \|p − c\| − R | **Revised.** Acceptance uses the geometric *seat gap*. Magnet height is a separate quantity taken from the lift joint. | §4.1, §8 |
| Axis error is measured against the outward normal | **Holds**, but stated as *antiparallel* to keep the convention in §4.3 of `docking_semantics.md` | §4.1 |
| No roll criterion, because `continuous` already exists | **Holds** | §4.1 |
| Nominal snap projects onto the surface and keeps tangent position and spin | **Holds**, and the existing `nominal_relative_transform` already does it | §4.2 |
| `already_engaged` becomes capacity plus separation | **Holds, but larger than stated.** One-connection-per-connector is assumed in 14 places. | §5 |
| Attachment coordinates are measured state, not events | **Holds.** Stored as a frame, not as (θ, φ, ψ). | §6 |
| Broad phase on sphere centres, O(S + N) | **Holds.** It needs a separate point-to-surface query. | §4.3 |
| Per-axis overload from the connector-frame wrench | **Holds, but must be opt-in.** Existing packs already declare `limits`. | §8 |
| Topology view unchanged; 80-triangle quantisation | **Revised.** Edges gain an optional attachment field, which needs protocol version 4. Quantisation becomes its own builder. | §9 |
| Physics models live in core; backends see generic requests | **Holds.** A surface connection reaches the backend as an ordinary fixed or ball request. | §7 |
| Retarget primitive | **Holds**, as an optional protocol in the style of `SupportsJointCommands` | §7.2 |
| `ball` constraint | **Holds.** Implement the deferred `ball` type in general. | §7.3 |
| Link-wrench primitive | **Deferred** to `physical` mode (Phase 5) | §10 |
| Runtime contact-filter primitive | **Revised.** It belongs in the connection request, not in a separate call. Deferred until Phase 3 shows it is needed. | §7.4 |
| Contact forces per body pair "exist" | **Wrong.** `supports_contact_forces` is advertised, but no snapshot field or API carries contact forces. | §7.5 |
| `stepwise_fixed` fallback (re-create every k steps) | **Rejected.** It either breaks event-only mutation or spams dock, undock, split and merge events. It is replaced by `static_fixed`. | §7.1 |

Phase 0 found two existing defects. Both are fixed:

- The mock advertised `BALL`, `CUSTOM` and `COMPLIANT` but welded every one of
  them rigidly. Because the guards accept `compliant`, a compliant dock on the
  mock was silently faked as a weld (A6). The mock now advertises `{FIXED}` and
  refuses every other type with `DockFailed(BACKEND_REFUSED)`.
- `docking_semantics.md` §6 said a commit re-checks guards. The code reuses the
  proposal from the same pass, which is equivalent for point connectors only.
  Surface pairs are now re-guarded at commit (§5.2), and the contract says so.

## 2. What does not change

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
  (`connection_id(a, b)` in [ids.py](../src/modsim/core/ids.py)). A point
  connector holds at most one connection, so the pair id is unique while the
  connection is live, exactly as today.
- **Core imports no simulator.** Surface geometry, slide integration, the
  differential-drive model and break limits are all in `modsim`.
- **Point-to-point docking** keeps its current behaviour bit for bit. SMORES-EP
  and M-Blocks packs declare no surface connectors, and every new field is
  optional with a default that reproduces today's behaviour. The writer
  leaves these fields out while they hold their defaults, so re-saving a
  point-only pack gives the same YAML as before and earlier builds can still
  load it (`robot_pack_spec.md`, persistence).

## 3. Schema

### 3.1 Connector types

```yaml
connector_types:
  freesn_shell:
    interface: surface                # new; default "point"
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
      surface_realizations: [driven_fixed, ball, static_fixed]   # new, ordered
    limits: {...}
    docking_policy:
      auto_latch: true
      alignment: nominal
      redock_cooldown_s: 0.2
      break_limits:                   # new, opt-in, see 8 and 14.1
        max_normal_force_n: 79.0      # seated on wheels (T-RO); NOT the 140-160 N contact pull
        max_shear_force_n: 49.0       # T-RO side direction (front: 54 N)
        max_bending_moment_nm: 1.6    # T-RO front direction (side: 1.8 N m)
        max_torsion_moment_nm: 1.3    # T-RO
```

Additions to `schema.py`:

| Model | Field | Rule |
|---|---|---|
| `ConnectorTypeSpec` | `interface: ConnectorInterface = POINT` | new `StrEnum` with values `point` and `surface` |
| `ConnectorTypeSpec` | `surface: SurfaceSpec \| None = None` | required iff `interface: surface`, forbidden otherwise (same pattern as `hinge`) |
| `SurfaceSpec` | `shape`, `center_m`, `radius_m > 0`, `capacity >= 1`, `min_separation_rad` in [0, π] | strict |
| `PhysicalConnectionSpec` | `surface_realizations: tuple[SurfaceRealization, ...] = ()` | non-empty and duplicate-free when present; allowed only with `constraint: fixed` |
| `PhysicalConnectionSpec` | `ball: BallConstraintSpec \| None` | required iff `constraint: ball` (§7.3) |
| `ConnectorLimits` | `max_torsion_moment_nm` | new and optional. The model has no torsion field today ([schema.py:385](../src/modsim/robot_packs/schema.py#L385)). |
| `DockingPolicySpec` | `break_limits: ConnectorLimits \| None = None` | opt-in per-axis breaking (§8) |
| `ConnectorSpec` | `magnet_height_joint: Identifier \| None` and `magnet_height_offset_m` (h₀, default 0) | optional prismatic joint whose position gives the magnet height h = h₀ − q (§8.2, A8) |
| `ConnectorSpec` | `surface_contact_links: tuple[str, ...] = ()` | links that touch a mated surface; excluded from colliding with it under `driven_fixed` (A4, §7.4) |
| `ConnectorSpec` | `surface_drive: SurfaceDriveSpec \| None` | `model: differential`, `left_joint`, `right_joint`, `wheel_radius_m`, `track_m` (§11) |

**`ball` parameters are optional while authoring.** A bare `constraint: ball`
was already valid authoring data, and an existing test relies on it, so
`ball:` is not required by the schema. The simulation profile reports a ball
without its anchor as `connector.physical_connection_unsupported`, and the
guards refuse it, exactly as before. `ball:` is forbidden on any other
constraint.

**On a pair that includes a surface connector, the authored `constraint` must
be `fixed`** (A7). The constraint that actually runs comes from the chosen
entry in `surface_realizations` and is recorded on `DockCommitted.constraint`.
A pair that declares no `surface_realizations` is realised as `static_fixed`.

`SurfaceRealization` takes the values `driven_fixed`, `ball`, `static_fixed`
and `physical`. In Phase 1, `physical` is accepted by the schema but rejected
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
  (`connector.surface_contact_link_unknown`, an error in both profiles;
  Phase 2).
- `max_torsion_moment_nm` is not a completeness requirement, so existing packs
  that declare normal, shear and bending only stay valid for simulation.
- A surface connector must be on the module's **root link**, or the simulation
  profile reports that the mock backend cannot place it. This is the existing
  mock limitation ([mock.py](../src/modsim/backends/mock.py) reports every link
  at the module pose), stated for this case.
- When both connector types declare `surface_realizations`, the lists must be
  identical. Otherwise the pair is rejected as conflicting, the same rule as
  for hinge parameters in `resolve_physical_connection`.

### 3.3 Where the realisation is authored (open question 4)

The preference list belongs on `physical_connection`, not on the connector type
body and not in backend options.

- It describes how the physical hold is realised. That is what
  `physical_connection` already describes, and the hinge precedent put its
  parameters there, together with the conflict rule.
- It is a hardware fact. FreeSN's worm-gear wheels cannot be back-driven, which
  is why `driven_fixed` is physically reasonable. A pack author knows this; a
  backend does not.
- Backend options are engine-specific tuning and must not change semantics.

*(Not in Phase 1.)* Experiments may override the list per scene with an
optional `SceneSpec.surface_realizations`, following the precedent of
`connection_budget`. §14.4 did not include it, so it is not implemented yet.
The runtime selects the first entry the backend supports and records it
(§7.1).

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
| `axis_alignment` | angle between â and **−n** (antiparallel, as in `docking_semantics.md` §4.3) | `orientation_tolerance_rad` |
| `orientation` | always zero error, because both types are `continuous`. Spin ψ is recorded (§6.1) | n/a |
| `relative_velocity` | \|v_p − v_S(q)\|, where v_S(q) is the surface body's velocity **at q**, including the lever arm | `max_relative_velocity_m_s` |

The point side applies its acceptance shape to the offset q − p, expressed in
its own frame, exactly as `_position_satisfied` does today. The surface side's
offset is purely radial by construction, so its shape reduces to
\|gap\| ≤ tolerance. The stricter-tolerance rule (§4.1 of
`docking_semantics.md`) is unchanged.

**Revision.** The hypothesis used the magnet height h as the position error.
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
([state.py:386](../src/modsim/core/state.py#L386)). For a shell connector that
origin is the sphere centre. A spinning node would look stationary there and
could latch a strut against a moving surface. This is the same defect that
`docking_semantics.md` §2.1 warns about for the lever-arm term.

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

The existing hash ([broadphase.py](../src/modsim/connectors/broadphase.py))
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

### 5.1 Every place that assumes one connection per connector (open question 3)

| # | Location | Assumption | Change |
|---|---|---|---|
| 1 | `ConnectorInstance.connection_id` ([entities.py:240](../src/modsim/core/entities.py#L240)) | single slot | add `connection_ids: tuple[ConnectionId, ...]` (sorted). `connection_id` becomes a read-only property that returns the sole id or `None`. |
| 2 | `ConnectorInstance.is_engaged` / `ENGAGED_STATES` ([entities.py:63](../src/modsim/core/entities.py#L63), [358](../src/modsim/core/entities.py#L358)) | engaged means unavailable | keep `is_engaged` meaning "holds at least one connection". Add `has_capacity`, which is true for a free point connector or for a surface connector below capacity. Rows 3 to 9 switch to `has_capacity`. |
| 3 | `_apply_dock_committed` raises if either side is engaged ([state.py:460](../src/modsim/core/state.py#L460)) | | raise if `not has_capacity` |
| 4 | `_apply_dock_committed` sets `connection_id` and `DOCKED` | | append to `connection_ids`. A surface connector is `DOCKED` while it holds at least one connection. |
| 5 | `_apply_undock_committed` frees both ends and starts both cooldowns ([state.py:486-495](../src/modsim/core/state.py#L486-L495)) | | remove the id. A surface connector returns to `FREE` only at zero connections. **The cooldown applies to the point side only**, so one strut leaving does not lock out the other eleven. |
| 6 | `_apply_dock_failed` sets `FAILED` and the cooldown on both ends ([state.py:505](../src/modsim/core/state.py#L505)) | | point side only, for the same reason |
| 7 | `mark_lifecycle` ignores engaged connectors ([state.py:559](../src/modsim/core/state.py#L559)) | | unchanged. A surface connector with connections shows `DOCKED` and does not flicker through detection states. |
| 8 | `evaluate_dock_guards`, `already_engaged` ([guards.py:100](../src/modsim/connectors/guards.py#L100)) | | split into `already_engaged` (point side) and the new codes `surface_full` and `surface_separation` (§5.2). The cooldown guard is checked on the point side only. |
| 9 | `DockingManager.detect` broad-phase filter ([docking.py:146](../src/modsim/connectors/docking.py#L146)) | | point hash uses point connectors only; surface hash uses `has_capacity` (§4.3) |
| 10 | `DockingManager.run` "one commit per connector per pass" ([docking.py:419](../src/modsim/connectors/docking.py#L419)) | | still one per point connector. A surface connector accepts several per pass, each re-guarded against commits earlier in the pass (§5.2). |
| 11 | `DockingManager._is_stale` drops a request if either end is engaged ([docking.py:435](../src/modsim/connectors/docking.py#L435)) | | stale if the point end is engaged or the surface is full |
| 12 | `free_connectors` ([docking.py:485](../src/modsim/connectors/docking.py#L485)) | | returns connectors with `has_capacity` |
| 13 | `collect_metrics`, `connector_count_docked` ([metrics.py:85](../src/modsim/runtime/metrics.py#L85)) | counts lifecycle states | unchanged in meaning (connectors, not slots). Add `surface_slots_occupied`. |
| 14 | Lattice view face labels use the connector's docking axis ([lattice.py](../src/modsim/model_views/lattice.py)) | | a surface endpoint gets no face label. The surface has no docking axis of its own. |

Places where the assumption does **not** appear: `connection_id()`, the
`_link`/`_unlink` neighbour counts (parallel edges between two modules are
already supported), `AssemblyIndex`, the topology view (it keys edges by
connection id and already allows parallel edges), the online planners (they
key on connection ids), and the session's overload loop.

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
  `_wrench_reference`, [adapter.py:840](../src/modsim_backend_mujoco/adapter.py#L840)).
  With the point side as A, the reference point is fixed in the strut and
  never moves when the strut slides.
- `wrench.resolved_in(point_connector_frame)` then gives normal, shear,
  bending and torsion directly in the magnet frame, which is the frame the
  break limits are written in.

The views already sort endpoints themselves
([topology.py `_connection_edge`](../src/modsim/model_views/topology.py)).
Phase 1 confirmed that no consumer requires `connector_a < connector_b`: the
only ordering comparison is `DockingManager._canonical`, which keys requested
pairs, and planners key on connection ids. The requested-pair and detection
sets keep canonical sorted keys; only the proposal and everything after it use
point-first order.

**Snapping moves side A for a surface pair.** Both backends' nominal snap moved
module B, which for a surface pair is the node and would drag every other strut
on it. `ConnectionRequest.snap_side` (default `"b"`) is set to `"a"` for surface
pairs, so the strut moves. The MuJoCo adapter refuses side-A snapping until
Phase 3 implements it, rather than moving the wrong module.

**A surface snap happens only when the strut is alone** (and, since review,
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
`alignment: nominal`. `docking_semantics.md` §7 tabulates the three cases. (The mock still refuses a side-A snap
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
derived properties of `SurfaceAttachment` (`modsim.core.surface`).

(θ, φ, ψ) are **derived display coordinates**, not canonical state. The
hypothesis stored (θ, φ, ψ). That chart is singular at the poles. Worse, by
the hairy-ball theorem *no* tangent reference for ψ is continuous over the
whole sphere. A unit normal plus a frame has no singularity. The view DTO
reports θ and φ, and reports ψ against a documented reference (the surface
frame's x axis projected onto the tangent plane, falling back to y near ±x),
together with a flag when that reference is near-degenerate.

### 6.2 Where it lives (open question 2)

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
through a new frame field. That keeps the rule that the inspector shows
generated views of canonical state.

### 6.3 Events (open question 5)

Sliding writes **no** events: no per-step events, and no slide start or stop
events.

- The attachment comes from samples. Like a module pose, it can be reproduced
  from events plus samples, which is the replay model today.
- A slide command is controller intent, like a joint command, and joint
  commands are not logged either. The precedent from the planning work is that
  intent travels separately from canonical state (protocol version 3 carries
  planner intent beside the event log, not inside it).
- "Slide started" or "slide stopped" would have to be inferred from a velocity
  threshold, which is a presentation choice. A view or the scenario status can
  show it without changing the log.

`DockCommitted` gains `realization: SurfaceRealization | None = None` (§7.1)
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
| `physical` | none (core force field) | `supports_link_wrench` | Phase 5 (§10) |

At commit, the runtime tries the realisations in the resolved list whose
capability the backend advertises, in order. A backend refusal falls through
to the next one (A4), and only the last refusal fails the dock, with every
refusal in the detail. If no listed realisation is advertised, the dock fails
with `DockFailed(BACKEND_REFUSED)` and a detail naming the list and the
backend.
The chosen realisation is recorded on `DockCommitted` and `ConnectionRuntime`.
`DockCommitted.constraint` records the executed constraint type (`fixed` or
`ball`), so views and replay see what physically existed.

**Why `stepwise_fixed` is dropped.** Re-creating the constraint every k steps
changes its backend handle. A handle that changes outside an event breaks
event-only mutation. A handle change made through events produces
`UndockCommitted`, `AssemblySplit`, `DockCommitted` and `AssemblyMerged` every
k steps, which floods the log and changes the topology revision. Between the
remove and the create, nothing holds the strut. `static_fixed` is the honest
fallback, and the mock implements retarget cheaply (§7.2), so the slide
semantics can still be tested without a physics engine.

### 7.2 Retarget

This follows the existing pattern: a capability flag plus an optional protocol,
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

**MuJoCo** *(implemented in Phase 3a)*. Rewrite the weld's `eq_data` relpose,
which is `body_relative_transform` of the three new transforms, and nothing
else but the anchor: since Phase 4 a surface weld is anchored at the strut
(body A), and the anchor moves with it (`backends.md`, weld anchor). This is O(1) per connection and needs no recompile. No body is moved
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

### 7.3 Ball (open question 6)

Implement the deferred `ball` type in general, rather than adding a
surface-only primitive:

```yaml
physical_connection:
  constraint: ball
  ball:
    anchor_m: [0.0, 0.0, 0.0]  # in connector A's frame
```

`anchor_m` is the pivot in **connector A's frame**; connector B's anchor is the
same point carried by the committed relative transform. The draft said "in
each endpoint connector frame", which is ambiguous when the two frames are not
coincident. For a surface realisation, the core builds the spec itself: the
anchor is the sphere centre expressed in the point connector's frame at commit.
The backend therefore sees an ordinary ball request.

**`ball` is free-sliding only in 0.1** (A3). A ball holds the radial distance,
so nothing presses the wheels onto the shell, and wheel friction has no normal
load. A `ball` connection slides and spins passively under external load;
`set_surface_slide` on it raises `SurfaceSlideError`. Wheel-driven `ball` needs
the magnet preload and therefore the link-wrench primitive (Phase 5).

**MuJoCo** *(implemented in Phase 3b)*. A new pool of single `mjEQ_CONNECT`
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

The other existing types are not used here. `compliant` remains deferred: it
needs the `solref` conversion described in `docking_semantics.md` §9. `custom`
is not used.

### 7.4 Contact exclusion *(implemented in Phase 2; decided by A4)*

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
  longest `surface_contact_links` in the scene (*implemented in Phase 3a*).
  The entries are claimed and released with the weld, all or nothing, so a
  strut whose wheels are separate bodies docks as `driven_fixed`. MuJoCo
  refuses an unknown link and any exclusion on a hinge;
- Phase 3 measures the residual weld wrench during a steady slide as a
  regression check (*implemented in Phase 3b*). With the wheels pressed
  0.2 mm into the shell, gravity off and the strut coasting at about 13 mm/s
  on its wheels, the weld carries about 0.34 mN and 1.1e-5 N·m. The
  regression bounds are 2 mN and 1e-4 N·m, about 1/24000 and 1/13000 of the
  magnet's smallest force and moment limits. Without the wheel exclusions the
  pressed rims drag on the shell, stall the wheels, and load the weld about
  a thousand times harder (about 0.35 N), which is the load A4 removes.

### 7.5 Contact forces

`BackendCapabilities.supports_contact_forces` exists and MuJoCo sets it, but
`BackendStateSnapshot` deliberately carries no contacts
([snapshot.py](../src/modsim/core/snapshot.py)). The hypothesis's "load on a
connection that has no constraint" would need a new snapshot field. It is
needed only in `physical` mode and is deferred to Phase 5. Until then the flag
should be documented as "reserved", because no current consumer can read
contact forces.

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

| Field | mock | MuJoCo |
|---|---|---|
| `supports_connection_retarget` (new) | yes | yes (Phase 3a) |
| `supported_constraint_types` | `{FIXED}` | `{FIXED, HINGE, BALL}` (`BALL` from Phase 3b) |
| `supports_link_wrench` (new, Phase 5) | no | Phase 5 |

`BackendRequirements` gains `surface_slide`, which only
`supports_connection_retarget` satisfies (A3).

## 8. Load and release

### 8.1 Per-axis break limits

`DockingPolicySpec.break_limits` is a new, **opt-in** field. The existing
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
(`backends.md`, constraint wrenches), and â points from connector A toward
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
`ConnectorOverloaded.quantity` defaults to `"force_magnitude"`, so existing
events keep their meaning, and a per-axis event does not overwrite
`ConnectionRuntime.measured_force_n`.

Checking a moment limit needs `supports_constraint_torques`. On a backend
without it, a moment limit is a `BackendError` from `RuntimeSession.create`,
raised before the backend loads, not a silently skipped check. The mock now
reports `torque_nm=None`, matching its capabilities; `set_constraint_force`
also accepts a world-frame force vector.

**Every exceeded axis releases the connection; that is an approximation**
(A5). Real FreeSN slips when shear or torsion exceeds its limit and detaches
only under excess normal force or bending. Slip under load is out of scope
until `physical` mode.

### 8.2 Height-dependent hold (optional in Phase 3, required in Phase 5)

If the point connector declares `magnet_height_joint`, the magnet height
h = h₀ − q_lift is read from that joint's state, with h₀ the defaulted
`magnet_height_offset_m` (0 for FreeSN, whose CAD zero pose has h = 0). Phase 1
implements the reading (`WorldState.magnet_height_m` and
`SurfaceAttachment.magnet_height_m`); the force curve below is Phase 5. The sign follows the CAD
notes: positive lift protrudes the magnet. The axial limit becomes F(h), and
the shear limit becomes μ·F(h). Retracting the magnets therefore releases the
connection through the ordinary overload path. In constrained realisations the
geometric gap is pinned by the constraint, so the joint is the only valid
source. F(h) is a tabulated curve on the connector type
(`magnet_force_curve: [[h_m, force_n], ...]`, interpolated monotonically). The
values must be digitised from the force plots (ICRA Fig. 3, T-RO Fig. 2). The
text gives only anchors: about 140–160 N with the magnets touching the shell,
about 79 N normal strength when seated on the wheels, and under 30 N by about
8 mm (§14.1).

**Interim release (Phase 4).** Until F(h) is digitised, a point connector
type may declare `docking_policy.magnet_release_height_m`. Each step, after
the load checks, a connection whose point side has its magnets lifted above
that height is released, reported as
`ConnectorOverloaded(quantity="magnet_height")` in metres, and the
`magnet_lifted` guard refuses a new dock while the magnets stay lifted. The
FreeSN pack declares 3 mm, the height above which ICRA 2022 says a connector
can be pulled off by the module's other connector. The rule is a threshold
on the joint, not a force, so the load the connection carries before the
release is unaffected. Phase 5 removes it from the FreeSN pack in favour of
F(h). `docking_semantics.md` §8 states the contract.

## 9. Views and the Runtime Inspector

- `DockedConnectionEdge` gains `attachment: SurfaceAttachmentDTO | None = None`
  (normal in the surface frame, θ and φ, ψ with a degeneracy flag, seat gap,
  magnet height) and `realization: SurfaceRealization | None = None`. Both are
  filled for topology and lattice edges. A lattice edge's surface endpoint has
  no face label (`source_face`/`target_face` and their residuals are `None`). Edge and node sets are
  unchanged. The topology builder's cache token already includes
  `sample_sequence`, so a sliding attachment refreshes the view without a
  topology revision.
- Model-view DTOs and protocol messages are `extra="forbid"`
  ([models.py](../src/modsim/model_views/models.py),
  [inspection_protocol.py](../src/modsim/runtime/inspection_protocol.py)), so
  adding these fields changes the wire format. **The Runtime Inspector protocol
  moves to version 4.** The framing tests in
  `tests/test_runtime_inspection_protocol.py` are updated accordingly.
- *(Implemented in Phase 2.)* Discrete identity is a separate builder,
  `spherical_attachment`, configured
  with `subdivision: icosphere_2`. A frequency-2 icosphere has 42 vertices and
  80 faces, which matches the T-RO paper's 42 sensors and 80 spherical
  triangles (confirmed, §14.1).
  The builder reports each attachment's triangle index and residual, and also
  its nearest vertex (the T-RO sensors sit on the 42 vertices), and derives
  its result without writing to `WorldState`, as the cubic lattice does. The
  grid is in each surface connector frame and may be rotated by
  `grid_orientation_local_wxyz`. `model_views.md` states the full contract.
  The Runtime Inspector does not render it yet.
- Rendering the attachment in the inspector (a sphere glyph with markers) is
  outside Phases 1 to 3. Until then the edge tooltip shows the DTO fields:
  the topology and lattice tooltips list the realisation, the normal, θ, φ,
  ψ, the seat gap and the magnet height, and the lattice tooltip shows "—" for
  a surface endpoint's face. The text is built by the Studio presenters
  (`modsim_studio/connection_details.py`), so it is tested without Qt.

## 10. `physical` mode (Phase 5, needs its own review)

With no backend constraint, the two-phase commit has nothing to confirm. The
proposal: the logical connection is backed by a core-owned force element whose
handle is `field:<connection_id>`. Commit succeeds only if the backend
advertises `supports_link_wrench` and accepts the first wrench batch. Each step,
the core applies F(h) along −n at the magnet link through one batched
`apply_link_wrenches` call. Load needs either contact forces (§7.5) or an
estimate from the applied field. Because a force is held constant across a
step's substeps, this mode is valid only below a timestep bound that the
runtime checks at session creation. This section is a placeholder that marks
where the contract tension lies, not a design.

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
  wheel_radius_m, track_m}`. Phase 1 provides it as the pure function
  `differential_slide_command`. *Phase 3b:*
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
  *Phase 4:* on a sphere of radius R the forward roll is converted at the
  wheels' contact-point radius ρ = √(R² − (track/2)²), the contact points'
  distance from the axis the strut turns about: the strut turns at
  r(ω_l + ω_r)/(2ρ), and the attachment point moves R/ρ times the mean rim
  speed. This is T-RO 2023 Eq. 7 with l_w = `track_m`, and
  `test_on_a_sphere_the_drive_model_is_t_ro_equation_7` checks it against
  the equation written out independently. A track as wide as the sphere is
  refused with `SurfaceSlideError`. The spin is unchanged. Before Phase 4 the
  forward roll was converted at R, which read FreeSN's forward speed 8.3 %
  low.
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

## 12. Test plan

**Phase 1: schema, core and mock** (`tests/test_continuous_docking.py`, with a
synthetic in-memory pack: a sphere module with one root-link `shell`, and a
strut module with two root-link point connectors)

- schema and validator: every rule in §3.2, both profiles, YAML round-trip
  through `RobotPackWriter`;
- acceptance: seat gap on both sides of zero, tilt at the tolerance, velocity
  using v_S(q) with a spinning sphere (it must reject when the origin velocity
  alone would accept), and the stricter tolerance applied across mixed types;
- nominal snap keeps the tangent position and spin to 1e-9;
- broad phase: point-to-surface pairs found, far pairs not found, requested
  pairs always evaluated, deterministic order, and a scaling check that per-step
  work grows linearly with the number of struts;
- multi-occupancy: fill to capacity, then `surface_full`; separation just
  inside and just outside the limit; two struts on one spot in one pass, where
  the first in sorted order wins; undocking one of three leaves the shell
  `DOCKED`; cooldown on the strut only; `DockFailed` does not cool the shell
  down;
- realisation selection and degradation: a list with no supported entry gives
  `DockFailed(BACKEND_REFUSED)`; `static_fixed` refuses slide commands; the
  chosen realisation appears on the event, the runtime record and the view
  edge;
- side ordering: A is the point side even when its id sorts after the shell's;
- event log: a 1,000-step slide adds zero events; replaying the events plus the
  samples reproduces the attachments;
- the mock no longer advertises `ball`, `custom` or `compliant`. No existing
  test relied on those flags, so none was changed for A6.

All of the Phase 1 items above, and the amendment tests listed in §14.4, are
implemented.

**Phase 2: contract and conformance** (`tests/test_backend_conformance.py`)

- a second fixture: the synthetic sphere/strut pack. Both backends agree on the
  surface-pair proposals, the committed sequence, the realisation chosen (when
  their capabilities match) and the attachment at commit, to 1e-6;
- retarget: both backends command the same constraint target, to 1e-6, for a
  strut on a node with no loop (gravity off; see §7.2 for why the target and
  not the measured pose);
- a backend without `supports_connection_retarget` falls back to the next
  realisation, and the conformance test asserts the recorded fallback rather
  than equality.

All of the Phase 2 items above are implemented, with one difference: MuJoCo
does not retarget until Phase 3, so the retarget test compares every
retarget-capable backend (today, the mock) with a target computed
independently of the slide driver, and with each other. MuJoCo is covered by
the recorded fallback (`static_fixed`, and `set_surface_slide` refused). The
fallback test also runs on a mock with retarget switched off, so it runs
without MuJoCo. §14.5 lists the rest.

**Phase 3: MuJoCo**

- the retarget and the reported wrench agree with `J.T @ f`, as in
  `tests/test_mujoco_wrenches.py`;
- ball pool exhaustion refuses the connection; ball wrenches;
- per-axis overload: a load applied along each axis breaks only on that axis's
  limit;
- side-A nominal snapping: a lone strut's nominal surface dock moves the strut
  (root free joint) and not the node, replacing the current refusal;
- the `driven_fixed` slide follows wheel odometry within a tolerance, and the
  weld wrench stays below a bound during a steady slide (this measurement
  decides §7.4).

**Throughout:** ruff, all three pyright projects and the full pytest suite
pass. SMORES-EP and M-Blocks tests are untouched.

The only existing test changed in Phase 1 is
`tests/test_runtime_inspection_protocol.py`, whose framing cases name the
protocol version and were moved to version 4 (14.2 item 3).

## 13. Open items for the reviewer

1. Approve dropping `stepwise_fixed` in favour of `static_fixed` plus a mock
   retarget (§7.1).
2. Approve putting the FreeSN point connector on `strut_body` and separating
   the seat gap from the magnet height (§4.1). This affects how the Phase 4
   pack is authored.
3. Approve the protocol bump to version 4 in Phase 1, or defer the edge
   attachment field until the inspector renders it.
4. Approve fixing the mock's over-advertised constraint types in Phase 1. Some
   existing tests may assert the current set.
5. Paper figures (capacity 12, 60° separation, 160/45–49 N, 1.5/1.3 N·m, F(h),
   the 42/80 division) need checking against the PDFs. They could not be
   extracted here because `poppler`/`pypdf` are not installed.

All five items were resolved in review. See §14.

## 14. Review decisions (2026-11-25)

The user reviewed this draft. Every verdict in §1 is accepted except where an
amendment below changes it. Where this section and an earlier one differ, this
section wins. When an amendment is implemented, fold it into the section it
amends and keep a one-line note here.

### 14.1 Paper figures, checked

Sources: Tu et al., ICRA 2022 (the FreeSN connector) and T-RO 2023
(configuration identification). Use the T-RO value where they differ. Local
copies are in `Claude outputs/freesn_reference/papers/` (gitignored).

| Quantity | Value to use | Source and notes |
|---|---|---|
| Shell diameter / thickness | 120 mm / 0.8 mm | both papers |
| Capacity | 12 | both papers |
| Minimum separation | just under 60°: use 1.012 rad (58°) | Both papers give the minimum central angle as just under 60°. *Corrected in Phase 3b:* this table first said 60°, which would refuse an equilateral triangle, where the two struts on each node are exactly 60° apart: the guard refuses an angle below the limit, and a measured 60° can come out a hair under it. 1.012 rad admits the triangle with about 2° of margin, and twelve struts at icosahedron vertices (63.4° apart) still fit. **Phase 4:** the FreeSN pack must author `min_separation_rad: 1.012`, not π/3. `test_a_triangle_of_three_struts_on_three_nodes_rotates_about_one_node` covers the triangle. |
| Discrete grid | 42 vertices, 80 spherical triangles | T-RO: sensors sit at the icosahedron's vertices and edge midpoints. This confirms the `icosphere_2` inference in §9. |
| Magnet pull with the magnets touching the shell | about 140 N (T-RO), 160 N (ICRA) | Wheels lifted. This is **not** the normal strength of a seated strut. |
| Normal strength, seated on wheels | **about 79 N** | T-RO. The magnetic force is shared with the wheels. Shear, bending and torsion reach their maxima in this state. |
| Shear | 49 N side, 54 N front | T-RO (ICRA: 45 N). Use 49 N as the single isotropic value in 0.1. |
| Bending | 1.6 N·m front, 1.8 N·m side, at about a 9 cm arm | T-RO (ICRA: 1.5 N·m). Use 1.6 N·m in 0.1. |
| Torsion | 1.3 N·m | T-RO (ICRA: 1.5 N·m) |
| F(h) | plots only | ICRA Fig. 3, T-RO Fig. 2. Text anchors: maximum at contact, under 30 N by about 8 mm. A strut can pull off once h > 3 mm (ICRA). The curve must be digitised. It is not needed until Phase 5. |

### 14.2 Open items in §13, resolved

1. Drop `stepwise_fixed` for `static_fixed` plus a mock retarget: **approved**.
2. FreeSN point connector on `strut_body` at the shell-contact apex, with seat
   gap separate from magnet height: **approved**. This matches the T-RO
   physics, where the magnetic force is shared with the wheels once they touch
   the shell.
3. Runtime Inspector protocol version 4 in Phase 1: **approved**. Add the
   edge's attachment and realisation fields now, not when rendering lands.
4. Stop the mock advertising constraint types it does not implement:
   **approved for Phase 1**. See also A6.
5. Paper figures: **resolved** by §14.1, except for digitising F(h).

### 14.3 Amendments

Implemented amendments are folded into the sections they amend; each keeps a
one-line note here.

- **A1** (§7.2): the mock retarget moves side A's component, not side B's.
  Implemented.
- **A2** (§5.2, §11): separation is enforced while sliding, by clamping at the
  boundary. Implemented.
- **A3** (§7.1, §7.3, §7.7): `ball` is free-sliding only; only retarget
  satisfies `surface_slide`. Implemented.
- **A4** (§7.4): contact exclusion under `driven_fixed`. Implemented: the
  schema field and fall-through in Phase 1, the request field and its use in
  Phase 2.
- **A5** (§8.1): every exceeded axis releases; documented as an approximation.
  Implemented. Normal load counts tension only (review finding G3).
- **A6** (§1): the mock advertises and realises `fixed` only. Implemented as its
  own commit; no existing test relied on the old set.
- **A7** (§3.1, §3.2): a surface pair must author `constraint: fixed`.
  Implemented, and stated in `robot_pack_spec.md`.
- **A8** (§8.2): h₀ is the defaulted `magnet_height_offset_m`. Implemented.

### 14.4 Phase 1 scope

**Delivered**, with these differences from the list below:

- the `spherical_attachment` builder (item 9) is deferred to Phase 2, as this
  section allows;
- `ball:` parameters are optional while authoring (§3.1), the ball anchor is
  expressed in connector A's frame (§7.3), and `ConnectionRequest` gained
  `snap_side` so a surface snap moves the strut (§5.3);
- a surface snap is applied only when the strut is alone in its assembly;
  otherwise the commit keeps the measured pose and records that on
  `DockCommitted` (§5.3);
- the MuJoCo adapter changed in one place only: it refuses side-A snapping
  rather than moving the wrong module.

**Deferred:**

- `SceneSpec.surface_realizations`, the per-scene override of the realisation
  list (§3.3). It was not in the Phase 1 list, and Phase 2 did not take it up
  either; it is still unscheduled.
- **Side-A snapping in MuJoCo was a Phase 3 item.** Delivered in Phase 3a
  (§14.6): the adapter moves the strut's connected component through its root
  free joint, and refuses only a snap whose component already reaches module
  B.
- The `spherical_attachment` builder. Delivered in Phase 2 (§14.5).
- **Phase 4 note: reconfiguration retraction from a surface.** *Still open:
  Phase 4 added the pack and its demos but no scripted reconfiguration plan,
  so nothing yet retracts from a surface.* The scripted
  reconfiguration planner retracts along the fixed connector's
  `world_docking_axis` (`runtime/reconfiguration.py`, where the retraction
  `direction` is set). A surface connector's authored axis is not the
  attachment normal (for the fixture shell it is the node's z axis), so a plan
  that names a surface connector as `fixed_connector` would retract a strut on
  the side of a node along the wrong direction. No current plan does this. It
  is the same assumption as §5.1 row 14 (a surface has no docking axis of its
  own). When Phase 4 adds the FreeSN pack and its plans, retract along the
  live attachment normal (`world.surface_attachment(...)`) for a surface
  connector.
- **Phase 4 note: minimum separation.** Author the FreeSN shell's
  `min_separation_rad` as 1.012 rad (58°), just under 60°, not π/3, so that
  equilateral triangles dock (§14.1, corrected in Phase 3b). *Done in
  Phase 4.*

Phase 1 = schema, validator, core semantics and the mock backend. It runs
without MuJoCo. Implement, in this order, and stop for review at the end:

1. **Mock capability fix (A6).** Do this first, as its own commit, so any
   fallout is separate from the new feature.
2. **Schema and validator (§3, A7, A8).** `ConnectorInterface`, `SurfaceSpec`,
   `SurfaceRealization`, `surface_realizations`, `BallConstraintSpec` (schema
   only; no backend runs it in Phase 1), `break_limits`,
   `max_torsion_moment_nm`, `magnet_height_joint` with h₀, and
   `surface_contact_links` (A4; schema only in Phase 1). Every §3.2 rule, in
   both profiles, plus YAML round-trip through `RobotPackWriter`.
3. **Point-to-surface geometry (§4).** Acceptance with the seat gap and v_S(q),
   the virtual attachment frame A_q, nominal snapping through the existing
   `nominal_relative_transform`, and `candidate_surface_pairs`.
4. **Multi-occupancy (§5).** All 14 rows of §5.1, the `surface_full` and
   `surface_separation` guards, re-checking at commit, and side A = point side
   (§5.3), including the check that no consumer requires
   `connector_a < connector_b`.
5. **Attachment state and events (§6).** `SurfaceAttachment`,
   `world.surface_attachment(...)`, and the new defaulted fields on
   `DockCommitted` and `ConnectionRuntime`.
6. **Realisation selection (§7.1, A3).** Choose the realisation at commit and
   record it. Add `supports_connection_retarget` and the
   `SupportsConnectionRetarget` protocol (§7.2) to `backends/base.py` and
   implement it in the mock (A1). The mock refuses `ball`.
7. **Slide driving (§11, A2, A3).** `SurfaceSlideDriver`, `set_surface_slide`,
   the separation clamp, and the step-order slot after the docking pass. The
   `surface_drive` wheel model is schema plus a pure function, tested on its
   own; nothing drives it from wheel joints until Phase 3.
8. **Per-axis overload (§8.1, A5).** Opt-in `break_limits`, the
   `ConnectorOverloaded.quantity` field, the session-creation error when a
   moment limit meets a backend without torque support, and the mock reporting
   `torque_nm=None`.
9. **Views and protocol version 4 (§9, 14.2 item 3).** The edge's
   `attachment` and `realization` fields, the protocol bump, and updated
   framing tests. The `spherical_attachment` builder may wait for Phase 2 if
   Phase 1 runs long; say so at the review.
10. **Contracts.** Update `docking_semantics.md`, `backends.md` and
    `robot_pack_spec.md` for everything implemented, and move the implemented
    parts of this document from "draft" to "implemented".

**Not in Phase 1:** MuJoCo changes, `extra_contact_exclusions` on the request
(Phase 2), the FreeSN example pack (Phase 4), F(h) and `physical` mode
(Phase 5).

**Tests to add for the amendments**, on top of the §12 Phase 1 plan:

- A1: a retarget on the mock moves the strut's component, and the node and the
  other struts on it do not move; a retarget that closes a loop is refused with
  a message.
- A2: a slide toward a neighbour stops at `min_separation_rad` (to 1e-9); a
  strut already inside the boundary can move away but not closer; two struts
  closing on each other in one step give the same result on every run.
- A3: `set_surface_slide` on a `ball` connection raises `SurfaceSlideError`;
  `SURFACE_SLIDE` is not satisfied by `BALL` alone.
- A6: the mock refuses `compliant`, `ball` and `custom` with
  `BACKEND_REFUSED`.
- A7: a surface pair authored with `constraint: ball` or `hinge` fails
  validation.

**Done for Phase 1** means: all §12 Phase 1 tests and the tests above pass;
ruff, all three pyright projects and the full pytest suite pass; SMORES-EP and
M-Blocks tests are unchanged apart from any updated only because of A6, each
named in the review summary; and the contracts are updated.

### 14.5 Phase 2 scope

Phase 2 = the backend contract and cross-backend conformance. It changes
MuJoCo only where the contract requires.

**Delivered:**

1. **`ConnectionRequest.extra_contact_exclusions`** (§7.4, A4), filled by the
   core for `driven_fixed` only. The mock honours pairs whose links exist; the
   MuJoCo adapter honours pairs that resolve to the weld's own two bodies and
   refuses everything else. That refusal check is the only MuJoCo change; no
   physics changed. `WorldState.connector_spec` is new, so the core can read
   `surface_contact_links`.
2. **A second conformance fixture**: the sphere/strut pack, built with
   `surface_pack(..., articulated=False, radius_m=0.12)`. The strut has no
   wheel or lift joints, because the cube asset has no such links and MuJoCo
   could not compile them, and the 0.12 m shell keeps a seated strut's 0.1 m
   cube clear of the node's cube, so no contact moves a strut before it
   commits. Three struts at least 90° apart cover spin, tilt and both signs of
   the seat gap, with the list `[driven_fixed, ball, static_fixed]`.
3. **The §12 Phase 2 tests**: surface proposals (verdicts, side A = point,
   normal and seat gap), the committed sequence through dock and undock, the
   realisation each backend records (first entry its capabilities admit;
   equal across backends with equal capabilities), the attachment at commit
   to 1e-6, retarget against an independent target, and the recorded
   fallback. Also tested: `driven_fixed` requests carry the exclusions and
   other realisations do not; a backend that refuses exclusions falls through
   to `static_fixed`; every backend accepts exclusions of the welded links and
   refuses an unknown link without leaking a constraint.
4. **The optional protocols in conformance**: the capability flag implies
   `SupportsConnectionRetarget`; `ExplainsRetargetRefusals` implies it too; an
   empty batch returns `()`; a batch with an unknown handle returns
   `(True, False)` and moves nothing; and `refusal_reason` is `None` exactly
   for accepted updates. A backend without retarget skips the batch checks on
   that capability, not on its name, with a reason naming Phase 3, so the
   checks run on MuJoCo as soon as it advertises retarget.
5. **The `spherical_attachment` builder** (§9) with its DTOs
   (`SphericalAttachmentView`, `SphericalSurfaceOccupancy`,
   `SphericalAttachmentCell`, `SphericalGridFace`), registered as a built-in.
6. **Validator rule `connector.surface_contact_link_unknown`**: an error, in
   both profiles, when `surface_contact_links` names a link that is not the
   module's root link, a joint's parent or child link, or a connector's parent
   link. Without it, a misspelt link would make every backend refuse
   `driven_fixed`, and the dock would fall back to the next realisation with
   nothing but the recorded realisation to show for it.

**Existing tests changed:** `tests/test_model_views.py` and
`tests/test_cli.py` each assert the exact set of built-in builders and now
include `spherical_attachment`. `tests/surface_fixtures.py` gained the
`articulated` and `radius_m` options; its defaults are unchanged.

**Carried to Phase 3 as deliverables**, on top of the §12 Phase 3 list:

- **The cross-backend retarget agreement test** (revised in Phase 3a to
  compare constraint targets; §7.2, §14.6). §12 asks both backends to
  move the strut to the same commanded attachment. Phase 2 could check only
  the mock against an independent target, because MuJoCo does not retarget.
  Phase 3 implements MuJoCo retarget, advertises
  `supports_connection_retarget`, and shows the existing conformance tests
  running on MuJoCo: `test_retarget_moves_the_strut_to_the_commanded_attachment`
  then compares the two backends with each other, and the two protocol tests
  that skip on the capability today must pass without a skip.
- **Enough MuJoCo exclusion slots for multi-body struts.** The adapter
  reserves one contact-exclusion slot per weld, so it can honour only an
  exclusion between the weld's own two bodies. A FreeSN strut lists its body
  and four wheels in `surface_contact_links`, so a `driven_fixed` request
  carries pairs on other bodies, and MuJoCo would refuse it and fall back to
  `static_fixed`. Phase 3 reserves enough slots for the largest
  `surface_contact_links` in the pack per weld (sized with the weld pool from
  `ConnectionBudget`), claims and releases them with the weld, and tests that a
  multi-body strut docks as `driven_fixed`.

**Otherwise not in Phase 2:** MuJoCo `ball` and side-A snapping (Phase 3);
`SceneSpec.surface_realizations` (unscheduled); inspector rendering of the
spherical-attachment view.

### 14.6 Phase 3 scope

Phase 3 = MuJoCo. It is delivered in two parts, each stopped for review:
3a (retargeting and docking mechanics) and 3b (ball constraints and
wheel-driven sliding). SMORES-EP and M-Blocks behaviour does not change:
their packs declare no `surface_contact_links`, so their weld slots keep one
exclusion entry each, and their requests never set `snap_side="a"` or reach
the retarget path.

**3a, delivered:**

1. **Retarget** (§7.2). `MuJoCoBackendAdapter` implements
   `SupportsConnectionRetarget` and `ExplainsRetargetRefusals` and advertises
   `supports_connection_retarget`. It rewrites the weld relpose only and
   leaves the motion to the solver, so it also accepts a retarget inside a
   loop (§7.2). On MuJoCo the `[driven_fixed, ball, static_fixed]` list now
   resolves to `driven_fixed`.
2. **Side-A nominal snapping** (§5.3, §14.4). Replaces the former refusal.
3. **Exclusion slots for multi-body struts** (§7.4, §14.5). `1 + k` entries
   per weld slot, sized with the weld pool from `ConnectionBudget.fixed`.
4. **Conformance.** The cross-backend retarget test,
   `test_retarget_commands_the_same_constraint_target_on_every_backend`,
   compares the constraint target MuJoCo and the mock accept, to 1e-6, with
   each other and with an independent target, for one strut and no loop. The
   two protocol tests
   (`test_a_retarget_batch_is_atomic_with_one_flag_per_update`,
   `test_refusal_reasons_agree_with_the_retarget_flags`) run on MuJoCo with no
   skip.
5. **Tests** in `tests/test_mujoco_surface_docking.py`: a multi-body strut
   docks as `driven_fixed` with every contact link excluded, and releases them
   all; every weld slot can hold such a strut at once; the multi-pair claim is
   all or nothing; a lone strut's nominal surface dock moves the strut and not
   the node; a retarget rewrites only the weld relpose and moves no body; a
   step slide (a 0.25 mm jump) is within 0.1 mm of its target from 5 τ on, and
   a 20 mm/s constant-velocity slide passes within 0.1 mm of every target it
   was commanded in the last 5 τ (it lags about 2 to 2.5 τ, about 0.5 mm, behind
   the latest one); an equilateral triangle of three struts on three nodes
   (strut axes on the node-centre lines, 0.1 rad tilt tolerance, 1.012 rad
   separation) turns 0.5 rad about one node when both struts on that node
   slide together, added at the start of 3b; a tilted loop of two struts on
   two nodes slides the same way; a retargeted weld's wrench reproduces `J.T @ f` on the strut's free-joint
   degrees of freedom; a load ramped along each of normal, shear, bending and
   torsion breaks the connection on that axis only, just above its limit; and
   three times the normal limit in compression never breaks the connection,
   while the same load in tension does.

**Existing tests changed in 3a:** in `tests/test_mujoco_docking.py`,
`test_side_a_nominal_snapping_is_refused_and_side_b_still_welds` asserted the
former refusal. It is replaced by `test_a_nominal_snap_moves_only_the_side_it_names`
(both sides) and `test_a_side_a_snap_that_would_tear_a_loop_is_refused`. In
`tests/test_backend_conformance.py`,
`test_a_backend_that_cannot_retarget_records_the_fallback_and_refuses_slides`
skipped on a backend that retargets, which would now skip it on MuJoCo; it
switches retarget off on every backend instead (it did so on the mock already),
so the fallback stays covered on both. The Phase 2 retarget agreement test,
`test_retarget_moves_the_strut_to_the_commanded_attachment`, compared measured
poses one step after the retarget; it is replaced by the target comparison in
item 4, because a physics backend reaches the target only through its solver.
`test_a_retarget_batch_is_atomic_with_one_flag_per_update` now judges whether
an update was applied after letting the backend settle for 0.2 s, for the same
reason. `tests/surface_fixtures.py` gained
opt-in options (`lift`, `contact_links`, `wheel_effort_nm`, `node_asset`,
`strut_asset`); its defaults are unchanged.

**3b, delivered:**

1. **Triangle loop** (§7.2, §14.1). Added first, on review:
   `test_a_triangle_of_three_struts_on_three_nodes_rotates_about_one_node`
   docks three struts on three nodes as an equilateral triangle. Each strut
   is on its node-centre line, with the default 0.1 rad tilt tolerance and a
   1.012 rad minimum separation. Sliding both struts on node 0 together turns
   the triangle 0.5 rad about node 0 with no overload or undock. The
   two-strut, two-node test is now labelled the tilted case,
   `test_a_tilted_loop_of_two_struts_on_two_nodes_slides`. §14.1 is corrected:
   FreeSN's minimum separation is just under 60°, with a Phase 4 note.
2. **Ball pool** (§7.3, A3). One `mjEQ_CONNECT` per ball, sized by
   `ConnectionBudget.ball`, with wrenches; MuJoCo advertises `BALL`.
   `tests/test_mujoco_balls.py` covers:
   - the pool sizing, including no reservation for a pack that cannot realise
     a ball;
   - exhaustion refusing the second connection without leaving a constraint
     active;
   - a ball holding the radius while the strut turns freely, keeping
     collision, and refusing slides;
   - the wrench against `J.T @ f` to 1e-9;
   - a retarget of a ball handle refused with a reason.
3. **Wheel-driven sliding** (§11). `drive_surface_slide_from_wheels`, tested
   exactly on a mock that reports wheel rates (`tests/test_surface_slide.py`)
   and within 10 µm and 1 µrad on MuJoCo.
4. **Residual weld wrench** (§7.4). Measured during a steady slide with the A4
   exclusions and kept as a regression bound far below the break limits,
   with a control run without the wheel exclusions.

**Existing tests and fixtures changed in 3b:**

- In `tests/test_backend_conformance.py`, the retarget-off fallback test
  asserted `static_fixed`. MuJoCo now admits `ball`, which is the next entry
  in the list, so the test asserts the first realisation each backend admits:
  `ball` on MuJoCo, `static_fixed` on the mock.
- The synthetic wheeled strut in `tests/surface_assets.py` changed in three
  ways:
  - its wheels follow the differential model's conventions: the left wheel is
    at strut y = −0.028, and both axes are −y;
  - its rims touch a seated strut's shell, measured at the rims' inner edge,
    where before they only reached the connector plane;
  - an opt-in `wheel_preload_m` presses them into the shell.
- `surface_pack` gained `wheel_axis`; its default is unchanged.
- In `tests/test_mujoco_backend.py`,
  `test_a_compliant_connection_is_refused_instead_of_rigidly_welded` matched
  the refusal text "supports fixed and hinge physical connections", which now
  reads "fixed, hinge and ball".
- The loop tests wrap azimuth differences.

### 14.7 Phase 4 scope

Phase 4 = the FreeSN example pack, `examples/robot_packs/freesn`. `freesn.md`
records every figure and derivation in it. SMORES-EP and M-Blocks behaviour
does not change: the new docking-policy field defaults to off, is left out of
saved YAML at its default, and costs nothing when no connector type declares
it.

**Delivered:**

1. **Interim undocking** (§8.2). `docking_policy.magnet_release_height_m` on a
   point connector type releases a connection once the point side's magnet
   height exceeds it. The release is reported as
   `ConnectorOverloaded(quantity="magnet_height")`, in metres, and the
   `magnet_lifted` guard refuses a dock while the magnets stay lifted, so an
   auto-latching strut that is still seated does not latch again after its
   cooldown. There are two validator rules: the field is refused on a surface
   type, and a connector of the type without a `magnet_height_joint` is a
   completeness issue. Studio keeps the field when editing. The rule is
   interim, and F(h) replaces it in Phase 5. Tested in
   `tests/test_magnet_release.py` on a mock that reports the lift joint.
2. **The pack**, imported with `modsim pack init --from-urdf` (one draft per
   URDF, merged and committed unchanged) and then authored through
   `RobotPackWriter`:
   - point connectors on `strut_body` at the shell-contact apex (§4.1),
     z = ±33.491 mm;
   - `surface_contact_links`: the body and that end's two wheels;
   - `magnet_height_joint` on each lift joint, with offset 0;
   - shell capacity 12 and `min_separation_rad` 1.012;
   - the §14.1 break limits and a 3 mm release height;
   - realisations `[driven_fixed, static_fixed]`, without `ball`;
   - `track_m` 48 mm, the wheels' contact chord on the shell rather than
     their 56 mm axle spacing.
3. **A MuJoCo model** that collides with primitives (a sphere shell,
   cylinder wheels, sphere casters, and an inscribed body cylinder), with
   continuous wheel joints and damped worm-gear drives whose full effort
   reaches the Table I rated speeds.
4. **The grid mapping.** It is recorded as a gap, because T-RO gives neither
   the grid's orientation on the node nor its labels. The view keeps the
   identity orientation, and `freesn.md` tabulates the structural
   correspondence the paper does fix.
5. **Demos** (`examples/scenarios/freesn_demos.py`). In `node`, two struts
   dock, slide and spin on their wheels, and undock by lifting their magnets.
   In `triangle`, three nodes and three struts turn about one node on its
   struts' wheels. Since review, `close` swings a strut docked on a fixed
   node until its free end latches on a second node (idealised), and
   `approach` coasts a free strut onto, into and past a node, and `cube`
   shears and twists a cube of eight nodes and twelve struts (ICRA 2022
   Fig. 5(a)) with every strut's wheel commands derived from the node motion.
   `tests/test_freesn_demos.py` checks them against the documented figures,
   and `tests/test_freesn_example_pack.py` checks the pack.

**Changed on review, before merge:**

6. **The drive model is sphere-aware** (§11). On a sphere the forward roll is
   converted at the contact-point radius √(R² − (track/2)²), not at R, which
   is T-RO Eq. 7. Before, FreeSN's forward speed read 8.3 % low.
7. **The pack's URDF is corrected.** The Onshape export's lift axes pointed
   inward, against its own limits and the CAD notes, and its wheel axes drove
   a seated strut along its −x. The pack's copy of the URDF, the module type
   and the MJCF now use outward lift axes (h = −q spans the papers'
   [−15, 10] mm) and wheel axes that drive along +x, the forward direction of
   T-RO Fig. 7. Both connector frames' x is the strut's +x. The export's
   wheel names were mirrored; the pack swaps `left` and `right` in the wheel
   links, joints and meshes, so each name is T-RO's side in the attachment
   frame and `surface_drive` names `dof_wheel_<end>_left` as its left joint
   (`freesn.md`, which wheel is left).
8. **The lifts cannot be back-driven.** Each lift has a 20 N friction loss,
   far above gravity on its 55 g magnet array and well below the 87 N drive,
   with stiff friction-constraint settings and a 1 kg armature so that
   MuJoCo's soft friction creeps under 0.1 µm/s. The damping is the motor's
   speed–torque line: (87 − 20) N over it is the 0.87 mm/s rated speed. With
   the defaults, gravity alone would lift a hanging strut's magnets past 3 mm
   in under a second.
9. **Surface welds are anchored at the strut** (`backends.md`, weld anchor).
   A MuJoCo weld acts translationally at its anchor, which was the node's
   centre. Under gravity a side strut turned about that centre, held only by
   the weakly regularised rotational rows, and sagged 6 mm. Anchored at the
   strut it sags 0.4 mm at the default 0.02 s time constant. Point-to-point
   welds are unchanged.
10. **A gravity test** (`tests/test_freesn_gravity.py`): a node fixed in the
    world with one strut hanging below it and one on its side. Both hold, each
    weld carrying its strut's weight, then both slide on their wheels with
    no overload, release or separation clamp, within 0.1 mm of the wheel
    odometry. A hanging strut's magnets creep about 0.05 µm/s (tested over 30 s),
    and its lift still drives at 0.87 mm/s. The weld time constant is 5 ms,
    since the static sag grows with its square; `freesn.md` records it as the
    recommended FreeSN setting, at least about twice the timestep.
11. **A placement can be fixed to the world** (`ModulePlacement.fixed`,
    `backends.md`). Every backend refuses to move it directly (a conformance
    test checks pose, twist and, where a backend has them, wrenches); MuJoCo
    leaves out the module's free joint, and the mock holds still any welded
    group it is in. A nominal snap never moves a fixed
    module: the dock keeps its measured pose and sets
    `nominal_alignment_withheld`, which point-to-point docks can now do too
    (`docking_semantics.md` §7). The gravity test uses it.
12. **FreeSN needs a timestep of 1 ms or less.** The lift friction's 2 ms
    time constant would be raised by MuJoCo at any coarser step. The strut
    declares `ModuleType.max_timestep_s: 0.001`, and a session on a backend
    that steps more coarsely warns (`backends.md`, `ReportsPhysicsTimestep`).
13. **The regression suite compares against a pre-continuous-docking
    baseline.** `scripts/regression/` drops the fields this branch added
    once each is checked to hold its default, and runs each side's own copy
    of a script case (`scripts/regression/README.md`).
14. **The casters do not collide with node shells.** On any sweep one caster
    leads and would block a free end swinging onto a second node. Their
    collision bits keep them off node shells, still touching the floor and
    other struts (`freesn.md`, MuJoCo model).

**Existing tests changed:**

- `tests/test_studio_surface_round_trip.py` declares
  `magnet_release_height_m` in its fixture, so the editor round trip covers
  the new field.
- The expected forward slide in `tests/test_surface_slide.py`
  (`test_a_wheel_driven_slide_integrates_the_measured_wheel_rates`) and the
  independent odometry in `tests/test_mujoco_surface_docking.py` (`_drive`)
  now follow T-RO Eq. 7.
- `test_a_retarget_rewrites_only_the_weld_relpose` is now
  `test_a_retarget_rewrites_only_the_weld_pose`, and checks the body relpose
  through `weld_body_relpose` along with the anchor that moves with the strut.

**Not in Phase 4:** a scripted FreeSN reconfiguration plan, and with it the
retraction along the attachment normal (the §14.4 note stays open); F(h)
and `physical` mode (Phase 5); and `SceneSpec.surface_realizations`
(unscheduled).
