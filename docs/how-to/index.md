---
title: Build and run your own RobotPack
sidebar_label: How-to guides
---

Use these guides to start with a module's URDF and build a RobotPack, author its docking
interfaces in Studio, and run a two-module simulation in the same window.
Create or open a project first, author in **Robot Pack**, then configure and
launch in **Runtime**. The example is a
standalone 0.1 m cube named `workshop_cube`; you can create it with an installed
ModSim package and a text editor.

If you are opening ModSim for the first time, complete
[Installation](installation.md) and [Getting started](../tutorials/getting-started.md)
first.

## The five ideas you need to work with ModSim

ModSim adds a few concepts that a physics engine does not provide on its own.
The guides below build on these five ideas:

| | |
| --- | --- |
| **Module** | One physical unit of your robot. A system contains instances of one or more module types. |
| **Connector** | A spot on a module where it can attach to another module: a magnetic face, a latch, a hinge port, etc. |
| **Connector type** | The shared rules for a kind of connector: what it can mate with, how precisely two must line up, and what joint forms when they do. |
| **RobotPack** | A folder holding your URDF plus a few YAML files that describe your modules and connectors. It supplies the robot data associated with your Studio project. |
| **Assembly** | A group of modules that are currently connected. A module on its own counts as an assembly of one. |

ModSim decides **whether two connectors should dock** and tracks their
connections and assemblies. The **backend** handles motion and physical
constraints: `mock` provides deterministic kinematic checks without physical
dynamics, while MuJoCo and Isaac Sim provide rigid-body physics and contacts.
Isaac runs in its separate simulator environment. A connection is committed
only after the backend confirms that its constraint was created.

## Follow the authoring workflow

Launch `modsim-robotics studio`, choose **New Project** or **Open Project**,
then use the Project page to import a URDF, import a RobotPack, or choose an
installed pack. The project retains that robot association and its named runs.

| Task | Result |
| --- | --- |
| [Prepare a URDF](prepare-urdf.md) | A local mechanical model with geometry, collision shape, mass, and inertia. |
| [Import the model](import-urdf.md) | A self-contained library RobotPack associated with the project and open in the Builder. |
| [Author connectors](author-connectors.md) | One reusable fixed connector type and two placed interfaces. |
| [Validate and save](validate-and-save.md) | A saved, structurally valid pack with a topology recipe for the Inspector. |
| [Run the pack](run-robot-pack.md) | A validated launch, docking and undocking in Studio's Runtime workspace, and a companion MuJoCo viewer. |


## Keep source, project, and library separate

Save your source `workshop_cube.urdf` in a working folder. Create the Studio
project in a separate directory. Import the URDF from that project's overview
with pack ID `workshop_cube`; Studio creates the self-contained pack under
`<configured-library>/local/<pack-id>/<version>/` and saves its project association.

The configured RobotPack library also contains installed packs such as
`generic_cube`. **Choose installed Robot Pack** associates an existing library
pack without creating a project-private copy. Project manifests, scripts, and
saved runs belong in the project directory; robot definitions and assets belong
in the library. Copying a folder does not change its pack ID.

**Save Project** is available across Project, Robot Pack, and Runtime. It
persists project/run settings and pending authoring edits. See the
[Studio workspace reference](../reference/studio-workspace.md) for storage and
save behavior.

The commands in these guides use the default home. If setup prepared another
home, substitute its actual absolute path. In file dialogs, browse to that
directory rather than relying on `~` or an environment-variable name to expand.

## Extend the workflow

- [Run SMORES online planning](run-smores-online.md) with a compatible SMORES-EP
  pack and the shared wheel-effort planner under MuJoCo or Isaac Sim.
- [Configure joint control](configure-joints.md) for a model with actuated joints.
- [Write a runtime experiment](write-runtime-experiment.md) to create your own scene
  and react to docking events in Python.
- [Use the CLI](cli.md) for terminal import, validation, mock checks, and headless runs.
- [Troubleshoot a pack](troubleshoot-robot-pack.md) when import, validation, or docking
  does not produce the expected result.

For the reasoning behind the workflow, continue with the
[architecture explanations](../explanation/index.md).
