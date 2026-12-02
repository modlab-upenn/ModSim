---
title: Run a RobotPack in the Runtime Inspector
sidebar_label: Run your RobotPack
---

Load the saved workshop cube into a two-module docking and release
demonstration. The Runtime Inspector shows committed connections and events;
the selected engine's native viewer shows the corresponding physical scene.

Complete [Validate and save](validate-and-save.md), including the
`module_topology` runtime recipe used by this Inspector workflow. Follow
[Install MuJoCo](installation.md#install-mujoco) in the same Python environment
for the settings below. Isaac Sim is an alternative when its separate
environment is installed; its selection is described after the settings table.
The Inspector and a visible native viewer need a working desktop display.

## Configure the run in Studio

Keep the saved workshop project open and switch from **Robot Pack** to
**Runtime**. If you closed Studio, launch it again:

```bash
modsim-robotics studio
```

Choose **Open Project** or its recent-project entry to restore the pack
association and saved run. If starting a new project, choose **New Project**,
then **Choose installed Robot Pack** for `workshop_cube`, or **Import Robot Pack**
for an external saved copy. Open **Runtime** after selecting the pack.

Choose these settings:

| Setting | Value and purpose |
| --- | --- |
| **Backend** | **MuJoCo** executes mechanics and physical constraints. |
| **Demonstration** | **Dock undock** (`dock_undock`) approaches, docks, and releases a connector pair. |
| **Module type** | `workshop_cube` uses the imported module definition. |
| **Model view** | **Module Topology (module_topology_graph)** selects the `module_topology` recipe that displays committed connections. |
| **Native 3D viewer** | Enabled to show the physical scene in the companion window. |
| **Duration** | `6 s` gives the demonstration a six-second simulated-time budget. |
| **Playback speed** | `0.25` requests quarter-speed playback. |

To use Isaac instead, choose **Isaac Sim** under **Backend**, then open the
shared **Project settings** and set **Isaac Sim Python** to that environment's
Python executable with **Browse**.
For example, select `/absolute/path/to/isaac-environment/bin/python`.
Leave the project override empty to inherit **File → ModSim settings** or
`MODSIM_ISAACSIM_PYTHON`. Apply the settings and use **Save Project** to persist
the project override; the executable path is not RobotPack data.
See [Isaac Sim setup](../contribute/isaacsim-backend.md#run-through-studio-or-the-runtime-inspector).
Use the project's associated pack or choose another installed pack from its
Project page; running it does not require cloning the ModSim repository.

Expand **Advanced runtime settings**, select `front` as the fixed connector
and `rear` as the moving connector, and disable gravity and ground. These
settings isolate connector behavior without falling or floor contact.

Physical fields show their selected units. For example, enter `6 s` or
`6000 ms` for the same duration, and use suffixes such as `2 ms`, `10 mm`,
`90 deg`, or `20 mm/s` in the relevant advanced fields. A bare number uses
that field's displayed unit. Empty **Connector gap**, **Undock at**, and
**Retraction speed** retain the demonstration's automatic behavior.
**View → Display units** changes the profile without changing the launch's
physical values or pending valid edits. See
[Units and orientation](../explanation/units-and-orientation.md).


Click **Validate runtime** and inspect the result. This checks the actual
backend, demo settings, and selected Inspector view in addition to structural
pack validation. It does not step physics or prove the faces will mate.
A missing view can be added explicitly with **Add topology view**, then selected.
That action changes the in-memory pack and needs saving.
**Validate → Runtime Launch** (`F8`) opens this workspace and runs the same
launch check.

Save the configuration with **Save** beside **Saved run configuration**, or
use the project-wide **Save Project** action to capture pending run and
authoring edits. A new run needs a name. These settings remain available when
you reopen the project.

Click **Start simulation**. Studio repeats readiness checks and, if the pack
has unsaved edits, offers **Save and start** or **Cancel**. Execution uses the
saved pack after a second check of its files. The Runtime workspace displays
the embedded Inspector, and the selected native companion opens beside Studio.

The runtime creates two instances of `workshop_cube`, stages the chosen frames,
and starts the demonstration. This scripts the approach and sends docking and
release requests. It is a connector lifecycle check, not an autonomous
controller or a validation of hardware locomotion.

## Observe docking and release

In **Runtime state**, look for two module nodes. They should first become
connected by an edge, then separate logically after release. The node layout
is a connectivity presentation; use the native viewer to observe positions
and motion.

In **Event log**, inspect this sequence:

```text
DockCandidateDetected
DockCommitted
AssemblyMerged
UndockCommitted
AssemblySplit
```

An assembly is a connected group of modules, including a single disconnected
module. The expected counts through this run are:

| Stage | Modules | Active connections | Assemblies |
| --- | --- | --- | --- |
| Before docking | 2 | 0 | 2 |
| Docked | 2 | 1 | 1 |
| Released | 2 | 0 | 2 |

The edge appears only after a committed connection. Candidate detection or
close physical proximity alone does not establish it. Releasing the constraint
does not itself push bodies apart. The Inspector can stop at scenario completion
before a further retraction step produces a visible gap. Confirm release from
`UndockCommitted`, the removed edge, and the two final assemblies.

## Inspect and finish the run

Select a module in **Runtime state** to read its measured world XYZ and
fixed-axis roll/pitch/yaw. The runtime retains a quaternion; the readout converts
that orientation for inspection. Inspector times, tolerances, event quantities,
and planning plots follow the same profile. Lattice axes remain **cells**.
The standalone Inspector exposes its own **Display units** button.

Use **Pause** and **Resume** in the Inspector to stop and continue at simulation
step boundaries. Pressing **Space** in the native MuJoCo window controls the
same playback state. Pausing freezes simulated time and lifecycle processing
while leaving camera and graph interaction available.

When the scenario finishes, the **Simulation complete** banner and final
state remain available. A time limit or failure banner is a different outcome;
check the events instead of treating elapsed time as success. **Stop** ends
execution cooperatively and retains the last semantic state for inspection.
If the native companion is holding the completed scene, use **Stop** or close
that companion to release its execution resources. Once **Back to setup** is
enabled, choose it to change settings or start another run. You can inspect
**Robot Pack** during execution, but saving,
exporting, opening, and creating packs are blocked until the run has stopped.
In-memory edits apply to a later run after saving. Closing Studio stops its
active execution and closes its companion viewer.

Changing **Backend** preserves your duration, playback speed, timestep,
connector selections, and other tuning. It changes the native-viewer
availability and default: enabled for MuJoCo and Isaac Sim, disabled for Mock.
Choose another **Demonstration**, or click **Reset demonstration settings**, to
restore that demonstration's preset values before tuning it. Validate again
after either change. The authored physical SMORES presets have their physical
reference validation under MuJoCo.
The existing seven-module **SMORES Driver to Snake** preset runs its scripted
whole-assembly route under Mock, MuJoCo, or Isaac Sim when a compatible SMORES
pack is open. It is a separate demonstration from the physical wheel-driven variant.

For the shared feedback planner, open the compatible SMORES-EP pack and choose
**Smores online assembly** or **Smores online driver to snake** with MuJoCo or
Isaac. With Isaac, select its separate Python executable and keep the online
preset's gravity, ground, 0.05 m height, 0.002 s timestep, and 360 s budget.
The host explicitly applies its provisional wheel/contact and load-bounded
tire-traction profile; **Planning**
shows generated routes, feedback progress, and recovery. These online demos use
joint efforts after initial staging. See [online planning](run-smores-online.md) for
exact commands and the current validation limits.

Named run configurations persist the backend, duration, model view, and other
launch settings in the project. **Save Project** is available regardless of
active tab and captures pending run and authoring edits; **Save** in the run
controls explicitly saves that run and the project manifest. RobotPack data,
including view recipes, remains separate from project/run settings. See the
[Studio workspace reference](../reference/studio-workspace.md#named-run-configurations).

Disable **Native 3D viewer** in setup for the Qt Inspector alone. It still
needs a display. Isaac retains its dedicated interpreter process with that
checkbox cleared; Mock and MuJoCo without a native viewer use a Qt worker.
The standalone `modsim-robotics runtime` launcher remains
available for repeatable terminal launches; for fully headless execution, use
the corresponding [CLI workflow](cli.md#run-the-lifecycle-headlessly).

If the view is missing or docking fails, use
[Troubleshoot a RobotPack](troubleshoot-robot-pack.md). Recheck the saved path,
selected runtime view, connector IDs, axes, acceptance values, and
undocking support before widening tolerances.

Previous: [Validate and save](validate-and-save.md).
Continue with [a Python runtime experiment](write-runtime-experiment.md), or
[configure joint control](configure-joints.md) for a module with actuators.
