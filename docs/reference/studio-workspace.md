---
title: Studio workspace
sidebar_label: Studio workspace
---

ModSim Studio is the desktop client for saved projects, Robot Pack authoring,
and live runtime inspection. Its **Project**, **Robot Pack**, and **Runtime**
pages share one application shell. A project groups library-pack associations,
named run configurations, and project scripts; a Robot Pack describes a robot.
The two documents have separate ownership and persistence.

For a first session, use [Getting started](../tutorials/getting-started.md).
For execution steps, use [Run a Robot Pack](../how-to/run-robot-pack.md).
The [Runtime Inspector reference](runtime-inspector.md) describes live views,
playback, transport, and execution lifetime.

## Entry points and navigation

`modsim-robotics studio`, `modsim-robotics-studio`, and
`python -m modsim_robotics_studio` enter the same desktop shell.
A blank Studio launch shows **New Project**, **Open Project**, and recent
projects. It does not select or open an implicit robot. Supplying a startup
target requires an existing project directory or `project.modsim.yaml` manifest;
a Robot Pack must be imported or selected from within an open project.

The project toolbar exposes the same New, Open, Save, Close, and Project settings
actions as the File menu. These actions remain available across the Project,
Robot Pack, and Runtime pages, subject to execution locks. Builder-specific
import, export, and validation controls belong to the Robot Pack page.

| Action | Meaning |
| --- | --- |
| **New Project** (`Ctrl+N`) | Create a fresh, empty project; the current pack is not inherited. |
| **Open Project** (`Ctrl+O`) | Open a saved manifest or project directory. |
| **Save Project** (`Ctrl+S`) | Capture pending project/run and authoring edits, then save them. |
| **Close Project** (`Ctrl+W`) | Protect drafts, stop execution, clear the workspace, and return to the landing page. |
| **Project settings** | Stage the project name and optional Isaac interpreter override. |

A newly created empty project opens its Project overview. The overview exposes
robot import/library selection, pack/model-view editing, and runtime entry.
Runtime execution requires an associated pack. A missing library configuration
is reported on the overview without preventing the project from opening.

Recent projects are a local, most-recent-first list of at most ten manifests.
An unavailable project stays visible as missing and cannot be opened from its
row. Removing that row changes history only; it does not delete the project.
Nothing opens automatically from the recent list.

## Documents and storage

The selected ModSim home follows `--home`, `MODSIM_PATH`, legacy `MODSIM_HOME`,
then `~/.modsim`. Its `config.toml` selects the Robot Pack library through
`[paths].robot_packs`. A custom library need not be inside the home.

| Stored item | Location and ownership |
| --- | --- |
| Project manifest | `<project>/project.modsim.yaml`: project name, pack references, named-run paths, selected default run, and project settings. |
| Named runs | `<project>/runs/<id>.yaml`: pack association and portable launch settings. |
| Project scripts | `<project>/scripts/*.py`: explicitly edited Python sources. |
| Project results | `<project>/results/`: available for local output; ignored by a newly created project's `.gitignore`. |
| Imported robot | `<configured-library>/local/<pack-id>/<version>/`: shared Robot Pack and copied mechanical assets. |
| Local defaults | `<home>/studio.toml`: default Isaac interpreter. |
| Display units | `<home>/units.toml`: local input/display profile. |
| Recent projects | `<home>/recent_projects.json`: local history, not project content. |
| Appearance/layout | Qt user settings: theme, window geometry, and authoring dock layout. |

Studio imports an external Robot Pack into the managed library, or associates
an already installed pack. URDF import creates a self-contained library pack
with an explicit ID, name, and version. The project stores the association;
it does not create another private robot copy under the project directory.
An identical installed pack can be reused rather than installed twice.

Each newly associated pack receives a selected initial named run. Other packs'
runs remain in the project. A repeated association reuses the existing reference
and run. FreeSN-compatible packs receive the FreeSN initial preset; other packs
receive the generic docking preset.
The association and initial run are saved before Studio replaces the open pack.

The library pack is shared data. Saving its authoring changes affects other
projects that reference the same installed pack. Exporting a pack creates a
separate authored copy; it is not a project backup or an automatic association
change. See [Import URDF](../how-to/import-urdf.md) and
[Validate and save](../how-to/validate-and-save.md) for those operations.

## Save, discard, and failure behavior

Project and pack edits are staged in memory. Save Project includes unapplied
Inspector fields and a dirty runtime form, even when another page is visible.
A new unnamed runtime draft needs a run name before it can be captured.
Cancelling that name prompt leaves the form available for correction.
New Project explicitly writes its initial empty manifest and directories;
selecting pages or listing recent projects does not perform that creation.

Project persistence stages run documents and the manifest before replacement,
with rollback on a failed transaction. Robot Pack saving has its own atomic
writer. These are separate save boundaries: a successfully saved pack is not
rolled back merely because a later project save fails. Failed project saving
retains pending project settings for retry.

Opening, creating, closing, or switching away from dirty content offers
Save, Discard, or Cancel where applicable. Cancel keeps the existing document
and form. Discard abandons the relevant unsaved draft; it does not reverse an
earlier explicit save or remove files from the library.

Close Project waits for active runtime resources to stop before clearing the
pack document, preview, Inspector, and runtime result. An incomplete shutdown
leaves the project open for retry. Closing the application uses the same
save protection and execution shutdown requirements.

## Project settings and Isaac interpreter selection

**Project settings** is the single editor for project metadata. Apply validates
both the name and interpreter text, then stages an immutable project snapshot.
It does not write the manifest; Save Project persists the accepted changes.
The project-root Inspector is a read-only summary of these settings.

The optional Isaac interpreter override applies to all runs in that project.
An empty override inherits the local default in **File → ModSim settings**,
which is saved independently of any project. Runtime shows the effective path
and its source, with a shortcut to Project settings.

Interpreter precedence is:

1. The project's nonempty Isaac Sim Python override.
2. The selected ModSim home's nonempty `studio.toml` default.
3. `MODSIM_ISAACSIM_PYTHON` through the backend interpreter resolver.

Relative project overrides resolve against the project directory. Relative
local defaults resolve against the selected ModSim home. `~` is expanded at
launch; Browse selects an executable path. Stored strings are trimmed and
reject control characters, but saving settings does not execute or validate
that interpreter. An invalid higher-priority path remains an error rather
than silently falling back to another interpreter.

Changing the project interpreter invalidates existing launch readiness.
Changing only the project name preserves that result. An already running
child retains the interpreter with which it was started. Project settings and
persistence are locked while execution owns resources.

See [Isaac Sim setup](../contribute/isaacsim-backend.md) for the separately
installed SDK environment and optional FreeSN native-feedback bridge.

## Named run configurations

The Runtime page's saved-run picker displays human-readable names while stable
run IDs identify their YAML documents. Selecting a run restores its associated
pack, backend, demonstration or script, model view, viewer choice, and tuning.
It does not execute the run.

Run settings store canonical SI values, including:

- duration, timestep, UI publish frequency, and real-time factor;
- gravity, ground, and initial height;
- module type, model-view recipe, and connector overrides; and
- connector gap, relative orientation, approach/retraction speed, and release time.

A script association is project-relative. The pack's resolved machine path and
Isaac interpreter are not copied into each run's settings. The interpreter
belongs to the project/default settings described above.

**New** stages another named configuration from the current form. **Save** in
the run controls explicitly writes the selected run and manifest. **Delete**
asks for confirmation, then writes the removal. Deleting the last run leaves
the project with no runs; a later Save Project does not recreate a default run
from the lingering form.

Switching runs protects dirty form settings. The Save choice in that switch
stages the draft into the project; use Save Project to persist the project.
The run-controls Save button is an explicit disk save. These operations are
distinct from merely selecting a saved run.

Restoration preserves intentional Automatic choices and unavailable IDs.
Refreshing a recipe/module/connector list must not silently replace those
values with its first item. Unavailable choices remain visible for correction
and are checked by readiness. Heterogeneous FreeSN demonstrations use automatic
module selection rather than coercing the scene into a single module type.

Changing Backend preserves scenario tuning and adjusts native-viewer controls.
Changing Demonstration or **Reset demonstration settings** reapplies that
preset's timing/world defaults and clears connector overrides. Saved-run
restoration does not reapply a preset afterward.

## Project scripts

Execution mode selects **Built-in demo** or **Project script**. The script
chooser discovers local Python files under the project's `scripts/` directory.
New/edit actions open a plain-text editor that compiles the source for syntax
checking before writing it; that check does not execute the script.

The runner imports the selected script only after an explicit Start request.
Its interface is:

```python
build_scene(pack: RobotPack, config: RuntimeInspectorConfig) -> SceneSpec
build_scenario(session: RuntimeSession, config: RuntimeInspectorConfig) -> RuntimeScenario
```

The scenario supplies immutable `status` and a `step()` method. It uses the
provided session; the execution owner retains backend shutdown responsibility.
The script can construct a heterogeneous scene. Project-relative path checks
reject paths outside the scripts directory and symlink escapes.

Opening a project, listing scripts, restoring a run, and preflight do not import
project code. Preflight checks the script path, numeric/world settings, backend
requirements, and a representative view; it cannot prove that arbitrary script
builders will succeed. A saved script edit is read on the next explicit launch.
See [Write a runtime experiment](../how-to/write-runtime-experiment.md) for
working examples and the core session lifecycle.

## Robot Pack authoring

The Robot Pack page contains the searchable project tree, scrollable property
Inspector, mechanical preview, canonical YAML preview, and validation output.
It edits pack/module metadata, joints, connectors, connector types, and
model-view recipes through the document model.

Connector placement uses numeric XYZ and RPY fields. RPY is a fixed-axis editing
representation; canonical transforms retain quaternions. Connector parent-link
changes are checked against the imported mechanical asset. Named-frame and
numeric local-pose modes are preserved, although arbitrary named-frame-only
connectors do not have a resolved preview glyph.

Connector-type editors expose compatibility, acceptance, physical constraints,
compliance, loads, and docking policy. Fields not represented by an editor are
preserved when unrelated fields are changed. Custom metadata accepts validated
JSON values and is not interpreted as physical quantities.

Model-view recipes are authored pack data: builder ID, configuration, modes,
and default-selection hints. **Add topology view** explicitly stages a recipe
and requires saving the pack. It does not silently make runtime state part of
Robot Pack YAML. See [Model views](../explanation/model-views.md).

The preview renders one module in the URDF zero-joint configuration. Supported
solid URDF materials are retained; collision geometry and frame/axis overlays
are diagnostic layers. Link picking highlights geometry; connector placement
uses tree selection and numeric fields. The preview is not a running physics
scene, a multi-module assembly editor, or an interactive joint/pose gizmo.

## Validation and execution boundaries

| Check | Scope |
| --- | --- |
| **Authoring Profile** (`F6`) | Structural authoring consistency, allowing incomplete simulation metadata as warnings. |
| **Simulation Metadata (Structural)** (`F7`) | Declared connector, joint, and backend-mapping metadata needed to attempt simulation. |
| **Runtime Launch** (`F8`) or **Validate runtime** | The chosen backend, demo/script settings, pack, and supported Inspector recipe. |

Pack validation does not require a model-view recipe. The Inspector does.
Readiness resolves backend availability and selected Isaac interpreter/bridge
requirements without starting physics. It does not prove that an engine will
compile the assets or that a controller will reach its goal.

Start repeats readiness and checks the saved pack independently. Dirty authored
pack data needs **Save and start** or cancellation. Otherwise the current launch
form can run without first saving it as a named configuration.

In-memory authoring can continue while the saved snapshot runs. Saving,
exporting, importing, replacing the project, and changing project settings wait
until execution releases its resources. Switching visible pages neither
restarts nor stops the simulation. The Inspector's Stop and close behavior is
described in [Runtime lifetime](runtime-inspector.md#execution-lifetime).

## Units, appearance, and sizing

**View → Display units** edits the selected home's `units.toml` profile.
The standalone Inspector exposes the same chooser. Length, angle, time, mass,
force, torque, inertia, velocity, acceleration, stiffness, damping, and frequency
are input/display choices; stored run values, pack quantities, and runtime
transport remain canonical SI.

Fields accept compatible explicit suffixes such as `2 ms`, `10 mm`, or `90 deg`.
Bare numbers use the displayed unit. Blank optional fields remain automatic.
Unit changes preserve physical values and valid pending edits; unfinished text
stays in its previous units rather than being silently reinterpreted. See
[Units and orientation](../explanation/units-and-orientation.md).

The shared Theme picker selects Midnight, Dark, or Light. Qt user settings keep
appearance and window/dock preferences independently of projects. Theme changes
preserve document edits, selection, cameras, and runtime state. Materials and
native simulator windows retain their own appearance.

Studio respects the system body font. Forms scroll and dialogs are bounded by
the available display; Runtime setup keeps its launch actions outside the
scrolling body. Layout preferences do not become project content. The startup
splash has a three-second minimum; document loading/persistence finishes when
its work completes, with indeterminate progress rather than a claimed percentage.

Linux startup registers a per-user desktop launcher/icon for
`io.github.modlab_upenn.ModSim`, using `XDG_DATA_HOME` or `~/.local/share`.
Windows sets the same process application identity. The Python installation
does not create a Windows shortcut/native executable or macOS `.app` bundle.

## Session logging and package boundary

A launch selects one session log and truncates its previous contents once.
`MODSIM_STUDIO_LOG` overrides the location. Otherwise a project startup uses
`<project-parent>/.modsim/logs/<project-folder>/studio.log`; a blank startup uses
`<working-directory>/.modsim/logs/studio.log`. Opening another project later does
not move the current session log.

The Session Log tab mirrors that file. Dialogs show concise field-oriented
errors; the log retains full local tracebacks and child diagnostics. The Qt
process owns log initialization and mirrors child stderr, avoiding concurrent
truncation by a native host.

Document I/O workers do not construct Qt/VTK objects. Widgets and the authoring
preview belong to the GUI thread. Core schemas, import, validation, persistence,
runtime state, and generated views remain in `modsim_robotics`; they do not
import Qt, PyVista, VTK, or PyQtGraph. Studio is a client of those APIs.
