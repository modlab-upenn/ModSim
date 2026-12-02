---
title: Import a URDF in Studio
sidebar_label: Import a URDF
---

Import a mechanical model into a new self-contained RobotPack. The Builder
copies the URDF and resolved mesh assets, creates the YAML documents and URDF
name mapping, and opens the resulting draft.

Before starting, complete [Prepare a URDF](prepare-urdf.md) and
[Installation](installation.md), which includes Studio by default. This page uses
`workshop_cube.urdf` and the default managed destination
`~/.modsim/robot_packs/local/workshop_cube/0.1.0`. If `[paths].robot_packs` in
your ModSim home's `config.toml` points elsewhere, substitute that configured
library for `~/.modsim/robot_packs`.

## Open the Builder

Launch Studio from your active Python environment:

```bash
modsim-robotics studio
```

Studio opens its project landing page with **New Project**, **Open Project**,
and recent projects. Choose **New Project**, select a new project folder such
as `Documents/ModSim/workshop_project` inside your home directory, and enter
`Workshop project` as its name. The Project overview opens with no robot selected.
A blank launch does not require an installed starter or RobotPack library setup.

To continue an existing project, use **Open Project** or launch Studio with
`--project /absolute/path/to/project`. RobotPack names and paths are selected
inside that project; they are not Studio startup targets.

## Create the draft

1. Click **Import URDF** on the Project overview, choose
   **File → Create from URDF**, or click **Import URDF** in the Builder toolbar.
2. In **Select a URDF**, browse to `workshop_cube.urdf` and select it.
3. For the mesh-free cube, Studio proceeds directly to the pack identity dialog.
   For another model with unresolved mesh references, it first opens
   **Select the package or mesh asset root**. Select the directory containing
   the required local assets.
4. In **Import URDF into Robot Pack library**, use **Pack ID** `workshop_cube`,
   **Version** `0.1.0`, and **Name** `workshop_cube`. Check the computed
   **Library destination**. **Do not create that destination in advance.**
   The importer creates it and refuses an existing ID/version destination.
5. Click **Import URDF**. Wait for the managed pack to appear in the Project
   tree and for the cube to render in the viewport. Studio saves the project
   association and an initial named run.

The pack identity is initially suggested from the URDF robot name. The library
location comes from the selected ModSim home; the project directory stores its
association, scripts, and run settings separately. If the ID/version already
exists, choose that installed pack or supply another ID/version.

Enable **Show hidden files and folders** in the picker if `.modsim` is hidden
in your home directory. Studio remembers this choice across its file dialogs.

If you have not run setup, the explicit import prepares the configured library
as needed. You do not need to create a `workspaces` folder or a project-local
RobotPack directory.

Canceling a dialog before completion leaves the import unfinished. If Studio
reports **Could not inspect URDF** or **Could not import URDF**, read the
message before retrying. The [troubleshooting guide](troubleshoot-robot-pack.md)
explains malformed XML, unresolved meshes, and existing destinations.

## Inspect what was imported

The cube's root pack and module initially use `workshop_cube` as their display
name. Select these rows:

| Project selection | Expected result |
| --- | --- |
| Associated RobotPack root | **Pack ID** `workshop_cube`, version `0.1.0`. |
| **Assets → workshop_cube** | The imported URDF asset. |
| **Module Types → workshop_cube** | **Module ID** `workshop_cube`, **Root link** `base_link`, **Mass** `1 kg`. |
| **Module Types → workshop_cube → Links → base_link** | The single imported link. |
| Module **Joints** and **Connectors** | Empty for this source model. |
| **Connector Types** and **Model Views** | Empty; the importer does not infer these semantics. |

Use **Fit** above the viewport to center the cube. Drag to orbit and use the
wheel to zoom. Toggle **Collision** to compare the collision box with the
visual box. **Frames** displays the link frame; its origin should be at the
center of the cube.

You can give the pack a friendlier label without changing its identity. Select
the root pack, set **Name** to `Workshop Cube`, and click **Apply metadata**.
Then select its module, set **Name** to `Workshop Cube`, and click
**Apply module metadata**. The read-only IDs remain `workshop_cube`.

## Understand the draft files

The import immediately writes the new draft to the managed library. For this
example it creates:

```text
<library>/local/workshop_cube/0.1.0/
  robot_pack.yaml
  assets/urdf/workshop_cube.urdf
  specs/module_types.yaml
  specs/connector_types.yaml
  specs/capabilities.yaml
  mappings/urdf_mapping.yaml
```

There is no mesh directory because the cube uses a primitive shape. The
capability and connector catalogs initially contain no authored entries. The
mapping preserves the imported URDF link and joint correspondence.

Subsequent property edits are held in memory until **Save Project** or **Export As**.
Save Project updates the associated library pack and project/run settings.
Export As writes a separate copy without changing the current association.
Use **YAML Preview** in the bottom **Document** panel to inspect their canonical
representation. It is read-only; edit through the Inspector during this workflow.

An imported draft is a starting point. A validation profile can pass when no
connectors have been declared, so that result alone does not mean the pack can
perform the docking demonstration. Add its interfaces and runtime recipe next.
When those edits are ready, switch to **Runtime** to configure and validate the
actual launch; no separate Inspector command is needed.

Previous: [Prepare a URDF](prepare-urdf.md).
Next: [Author connectors](author-connectors.md).
