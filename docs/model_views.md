# Model views

Model views are immutable, derived representations of ModSim's canonical robot
state. They make hardware and runtime state convenient for algorithms and user
interfaces without turning a graph, matrix, or platform-specific projection
into a second source of truth.

Model-view recipes are optional Robot Pack data. A core `RuntimeSession` or a
headless `modsim-robotics run` can simulate and process docking without one.
The Runtime Inspector needs a supported runtime view to display its semantic
state, whether it is embedded in Studio or launched separately.

The built-in module-topology graph provides the simplest runtime projection:

- every module instance is a node, including disconnected modules;
- every committed docked connection is an undirected edge;
- parallel connections between the same pair of modules remain separate edges;
- nodes and edges use stable runtime identifiers and deterministic ordering; and
- live poses and connection data are copied into an immutable snapshot.

This representation fits SMORES-EP, but the builder is generic and works with
any Robot Pack whose runtime state uses ModSim modules and connections.

The second built-in view is a cubic-lattice graph. It quantizes each module's
root pose to a nearest integer cell and one of the 24 proper axis-aligned cube
orientations. The result retains the measured world pose, reports translation
and angular residuals, marks poses outside configured tolerances, reports
multiple position-valid modules assigned to one cell, and labels connection
endpoints by their nearest lattice-facing side. It is a derived diagnostic
view; quantization never modifies `WorldState`.

The third built-in view, `spherical_attachment`, gives every point-to-surface
attachment a discrete identity: the triangle of a geodesic grid on its sphere
that contains the attachment normal, and the nearest grid vertex, each with an
angular residual. It is to a continuous attachment what the cubic lattice is
to a module pose, and it does not modify `WorldState` either.

## Architecture

Model-view generation has four separate responsibilities:

1. `WorldState` and the Robot Pack remain canonical state.
2. A `ModelViewBuilder` derives one typed representation from that state.
3. `ModelViewFactory` registers builders, resolves named recipes, and caches the
   latest immutable result for each view.
4. A client such as Studio, a future browser frontend, or an algorithm renders
   or consumes the result.

Builders are registered through Python code. Robot Packs select builders by a
stable identifier; they never contain an import path or executable plugin
code. This keeps packs portable and prevents a data file from executing
arbitrary Python. External plugin discovery can be added later on top of the
same registration contract.

The public result objects are strict, immutable Pydantic models containing only
JSON-safe data. They deliberately do not expose Qt, MuJoCo, NetworkX, NumPy, or
mutable `WorldState` objects. A client may convert the DTO into its preferred
rendering or analysis library.

## Robot Pack recipe

A pack declares named recipes in `robot_pack.yaml`:

```yaml
model_views:
  - id: module_topology
    name: Module Topology
    builder: module_topology_graph
    modes:
      - runtime
    default: true
    configuration: {}
```

The recipe records how the view should be generated, not its current nodes and
edges. The graph itself is regenerated from live `WorldState`, so docking and
undocking are reflected without rewriting the Robot Pack.

Recipe fields are:

- `id`: stable, pack-local recipe identifier;
- `name`: optional display name;
- `builder`: registered builder identifier;
- `modes`: one or both of `authoring` and `runtime`;
- `default`: whether a client should open the view automatically; and
- `configuration`: bounded JSON-compatible builder configuration.

An unknown builder remains valid pack data because builder availability depends
on the installed application and plugins. Attempting to build it produces an
actionable factory error. `module_topology_graph` has no configuration options.
`cubic_lattice` and `spherical_attachment` use the configurations described
below. All three built-ins currently support runtime state only.

### Select and validate a view in Studio

Open a pack in Studio, switch to **Runtime**, and select its recipe in
**Model view**. The selection is explicit, so the recipe need not have
`default: true`. When no suitable recipe exists, **Add topology view** creates
a uniquely named `module_topology_graph` recipe as an unsaved pack edit. It is
marked default only when no runtime default already exists. **Save** or the
**Save and start** confirmation persists that recipe; merely changing the
runtime selector does not edit the manifest.

**Validate runtime** runs the simulation-profile metadata checks and checks the
selected recipe's runtime mode, registered builder, configuration, and
supported Inspector result type. It generates a small canonical sample world
to exercise view construction without loading a simulator or advancing physics.
F6 authoring validation and F7 **Simulation Metadata (Structural)** do not
perform these consumer-specific checks. A view-free pack can therefore pass
both profiles while needing a recipe before it can use the Inspector.

The standalone Inspector selects a default runtime recipe when
`--model-view RECIPE_ID` is omitted. Neither Studio selection nor this CLI
selection makes views a requirement of the core runtime. See
[Studio's launch workflow](studio.md#author-and-run-in-one-window) for the
save and execution handoff.

### Cubic-lattice recipe

```yaml
model_views:
  - id: module_lattice
    name: Module Lattice
    builder: cubic_lattice
    modes: [runtime]
    default: false
    configuration:
      pitch_m: 0.05
      position_tolerance_m: 0.002
      orientation_tolerance_rad: 0.08726646259971647
      origin_world_m: [0.0, 0.0, 0.0]
      orientation_world_wxyz: [1.0, 0.0, 0.0, 0.0]
```

`pitch_m`, `position_tolerance_m`, and `orientation_tolerance_rad` are
required. Pitch must be positive, position tolerance must be nonnegative and
less than half a cell, and orientation tolerance must be between zero and
pi/4. `origin_world_m` and `orientation_world_wxyz` describe the lattice frame
in world coordinates and default to the world origin and identity rotation;
the quaternion must have unit length. Unknown fields and non-finite values are
rejected with a `ModelViewBuildError`.

The module root frame defines its local cube axes. Position is expressed in the
lattice frame, divided by pitch, and rounded to the nearest integer; exact
half-cell ties round away from zero. The closest proper cube rotation supplies
an orientation index and descriptive orientation ID. The immutable result also
contains the complete 24-orientation catalog, so consumers need not duplicate
that convention. A node is `off_lattice` when either its position or orientation
residual exceeds the configured tolerance.

Occupancy conflicts include only modules whose position residual is within the
configured tolerance. A module with a valid cell but invalid orientation can
therefore participate in a conflict, while a module merely quantized to a
nearby cell from outside the positional tolerance cannot. Connection face
labels are the nearest cardinal lattice directions to the live connector
docking axes; their angular residuals remain in the DTO so consumers can judge
non-axis-aligned measurements.

### Spherical-attachment recipe

```yaml
model_views:
  - id: node_attachments
    name: Node Attachments
    builder: spherical_attachment
    modes: [runtime]
    configuration:
      subdivision: icosphere_2
      grid_orientation_local_wxyz: [1.0, 0.0, 0.0, 0.0]
```

Both fields are optional. `subdivision` selects the grid; the only value in
0.1 is `icosphere_2`, an icosahedron with every triangle split into four at
its edge midpoints: 42 vertices (the 12 icosahedron vertices and 30 edge
midpoints) and 80 spherical triangles. This is the division the FreeSN
configuration-identification work uses (`continuous_docking.md` §14.1).
`grid_orientation_local_wxyz` rotates the grid relative to each surface
connector frame and defaults to identity; it must be a unit quaternion.
Unknown fields and invalid values are a `ModelViewBuildError`.

The grid lives in each surface connector's own frame, so the identity of an
attachment does not change when the node moves. Vertex and face order is
deterministic: the twelve icosahedron vertices, then midpoints in the order
they are first met; each icosahedron face is replaced by its three corner
triangles and then its centre triangle. The view carries the full catalog
(`vertices_local`, and `faces` with their vertex indices and unit centroid
directions), so consumers need not rebuild it.

**The numbering and orientation are ModSim's own.** Vertex and face indices
follow the construction above, and the grid's default orientation comes from
the icosahedron coordinates ModSim uses, (0, ±1, ±φ) and their cyclic
permutations, in the surface connector frame. Neither is taken from the T-RO
paper. The paper's 42 sensors and 80 triangles have the same count and
structure, but their labels and the grid's placement on the physical node are
the hardware's. Comparing a `vertex_index` or `face_index` with a T-RO sensor
or triangle label therefore needs a mapping: a `grid_orientation_local_wxyz`
that places the grid as the sensors sit on the shell, and a table from ModSim
indices to the paper's labels. The paper does not give enough to build
either: it defines the node frame only by its origin and publishes no sensor
or triangle numbering. The FreeSN pack therefore keeps the identity
orientation and ModSim's numbering, and `freesn.md` records the gap together
with the structural correspondence the paper does fix (vertex and triangle
classes).

`surfaces` lists every spherical surface connector in the world, sorted by
connector id, with its capacity and its current attachments sorted by
connection id. Each attachment reports its canonical `normal_local`, its
`face_index` with `face_residual_rad` (the angle to the face centroid), its
`vertex_index` with `vertex_residual_rad`, and the same `SurfaceAttachmentDTO`
the topology edge carries. An attachment normal lies inside its face; one on a
shared edge or vertex goes to the lowest-numbered face that contains it. A
connection whose attachment is undefined in the current sample (an
unresolved connector frame) is left out. The builder observes sample and
topology revisions, so a sliding attachment refreshes the view.

## Generate a view

List recipes and builders, then generate the initial three-module runtime
snapshot from the command line:

```bash
modsim-robotics views examples/robot_packs/generic_cube
modsim-robotics views examples/robot_packs/generic_cube \
  --view module_topology \
  --count 3 \
  --output json
```

After setup, select the installed pack by name instead of repeating its path:

```bash
modsim-robotics views generic_cube --view module_topology --count 3 --output json
```

Use `pack list` to inspect installed pack names and versions. A version-qualified
name such as `generic_cube@0.1.0` or an explicit path disambiguates multiple
matches. The selector can be positional or supplied with `--pack`. `--home PATH`
selects another home for library lookup. View generation requires a selector and
does not initialize the home or choose a robot implicitly.

The command creates canonical in-memory state but does not launch a physics
backend. A runtime client uses the same API with its live world:

```python
from modsim_robotics import ModelViewContext, ModelViewFactory

factory = ModelViewFactory()
context = ModelViewContext(pack=session.world.pack, world=session.world)

# Build every default runtime recipe declared by the Robot Pack.
views = factory.build_default_runtime(context)

session.step(0.002)
updated_views = factory.build_default_runtime(context)
```

`ModelViewFactory()` registers the built-in builders for ordinary clients. A
platform package can subclass `ModelViewBuilder` and call `factory.register()`
to add a view implementation. The factory is an ordinary per-client object,
not a singleton, so registrations and cached results cannot leak between
independent runtimes.

## Runtime updates and caching

`WorldState.revision` exposes independent counters for backend samples,
topology changes, docking-state changes, and appended events. A builder states
which counters affect its output. The factory keeps only the latest result for
each source and recipe, so repeated reads of unchanged state reuse the same
immutable object and long simulations do not grow an unbounded cache.

Both built-in graphs observe backend samples because module poses and connector
directions can move, and topology revisions because docking or undocking can
add or remove edges. Only `DockCommitted` and `UndockCommitted` change graph
topology; candidates, failed attempts, and planned connections do not become
graph edges. Each committed edge copies its physical constraint type from the
canonical runtime connection, so a fixed bond and a transient hinge remain
distinguishable in generated topology and lattice DTOs.

A point-to-surface connection's edge also carries its `realization` and its
live `attachment` (`SurfaceAttachmentDTO`: the normal in the surface frame,
polar and azimuth angles, spin with a flag where its reference degenerates,
seat gap and magnet height). Both are `None` on point-to-point edges. Because
builders already observe sample revisions, a sliding attachment refreshes the
view without a topology revision. In the cubic-lattice view a surface endpoint
has no lattice face: its `source_face`/`target_face` and residual are `None`,
and the renderer draws the edge from the module centre.

## Runtime Inspector consumer

The Runtime Inspector consumes generated model views inside Studio's
**Runtime** workspace or as the standalone `modsim-robotics runtime PACK`
application. Both use the same runner and execution controllers. In
semantic-only mode a dedicated worker thread owns `RuntimeSession`, the
backend, and `ModelViewFactory`; with the native MuJoCo viewer enabled, one
companion process owns the same responsibilities. After stepping, either owner
copies the selected supported view, metrics, event delta, and scenario status
into an immutable `RuntimeInspectorFrame`. The Qt thread sees only those
values. The supported frame payload is currently a `ModuleTopologyGraphView`
or `CubicLatticeView`; selecting another builder produces an actionable
renderer error before the window starts publishing updates.

The Qt-free presenter keeps renderer settings and selection as client state.
For topology graphs, module nodes stay in place across physical pose samples,
docking adds an edge without relaying out the graph, and parallel connections
use separate curved paths. For cubic lattices, a Qt-free projector derives
finite 2-D geometry in orbitable isometric, XY, XZ, or YZ projection while
preserving the measured module pose independently of its nearest integer snap
cell. Orbit-camera state is presentation-only and never enters the model-view
DTO. An undock clears selection only when the selected edge disappears. Event
deltas are contiguous and deduplicated, so throttling publication or batching
GUI paints does not lose canonical events. See `runtime_inspector.md` for the
executable workflow.

### Cubic-lattice rendering

The lattice widget draws solid, assembly-coloured cubes at measured poses and
dashed ghost cubes at their nearest integer cells. A dotted tether makes a
measured-to-snap offset visible. Amber marks an off-lattice pose, red marks an
occupancy conflict, and yellow outlines the current selection. Global lattice
X/Y/Z axes and optional measured local axes share red, green, and blue colours.
Committed face-labelled connections are selectable curves with a midpoint
marker.

The lattice toolbar switches among isometric/orbit, XY, XZ, and YZ projections,
filters to one occupied integer Z layer or all layers, toggles snap cells and
local axes, and fits the finite, auto-expanding grid. A prominent
**Labels: On/Off** button in the Runtime Inspector header controls module
labels for both supported renderers. Left-drag pans, right-drag orbits, and the
wheel zooms. A fixed projection selection resets the camera; beginning an
orbit from a fixed view returns to isometric/orbit mode.
Modules, connections, and warning cells use stable IDs for selection; hover
text reports the snapped cell, measured position in cell units, pose residuals,
assembly, and connector-face mapping. Graphics objects are retained and
updated across live samples, while frame bursts are consumed losslessly and
painted once. These controls and optimizations change presentation state only
and never write to `WorldState` or the Robot Pack.

## Current scope

The general factory currently includes the module-topology and cubic-lattice
graphs and the spherical-attachment view. The Runtime Inspector does not yet
render the spherical-attachment view; selecting it there produces the same
actionable error as any other unsupported builder. The following remain later extensions built through the same interface:

- frame, port, matrix, and hybrid docking views;
- platform-specific configuration-coordinate views;
- third-party builder discovery;
- incremental graph patches or event streaming.

The implemented Runtime Inspector receives and renders complete immutable
module-topology or cubic-lattice snapshots. Incremental patches are not
required for the current two- and twelve-module physical M-Blocks routes, the
five- and twelve-module kinematic M-Blocks references, or the seven-module
SMORES named demonstrations.
