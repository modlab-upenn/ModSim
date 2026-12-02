---
title: Run SMORES online planning
sidebar_label: Run SMORES online
---

Run the feedback-driven SMORES-EP planner from Studio or the standalone Runtime
Inspector. These demonstrations generate routes and drive wheel joints through
bounded efforts after initial staging. The separate **Smores driver to snake**
preset is a scripted reference with whole-assembly root motion.

## Prepare the pack and backend

Install ModSim and obtain a compatible SMORES-EP RobotPack containing its URDF,
meshes, connectors, four actuated joints, and runtime topology view. SMORES
assets are not bundled with the Python package. Use an exported pack, an
installed library pack, or the repository example.

Choose [MuJoCo](installation.md#install-mujoco) in the ModSim environment, or
prepare the separate [Isaac Sim environment](../contribute/isaacsim-backend.md#prepare-the-dedicated-interpreter).
Isaac uses its own Python executable; Studio and the engine remain separate
processes. A visible Inspector requires a desktop display.

## Configure Studio

Launch Studio:

```bash
modsim-robotics studio
```

1. Choose **New Project** or **Open Project**. On the Project page, choose
   **Import Robot Pack** for your external SMORES pack, or
   **Choose installed Robot Pack** for one already in your library.
2. Open **Runtime**, then select **MuJoCo** or **Isaac Sim** as **Backend**.
   For Isaac, set the interpreter in the shared **Project settings**, or inherit
   the default from **File → ModSim settings** or `MODSIM_ISAACSIM_PYTHON`.
3. Select the `smores_ep` module type and **SMORES Topology**
   (`smores_topology`) model view.
4. Choose **Smores online assembly** (`smores_online_assembly`) or
   **Smores online driver to snake** (`smores_online_driver_to_snake`).
   Keep gravity and ground enabled, initial height `0.05 m`, timestep `0.002 s`,
   and duration `360 s`. Leave connector, gap, and release overrides at their
   preset values; the planner owns staging and routes.
5. Save the configuration with **Save** beside **Saved run configuration**,
   or use the project-wide **Save Project** action. The project retains the
   pack association and named run for another session.
6. Enable **Native 3D viewer** when wanted. Click **Validate runtime**, then
   **Start simulation**; confirm **Save and start** if authoring edits need saving.

**Runtime state** displays measured and target topology. **Planning** displays
generated paths, action progress, and recovery; **Event log** records committed
connection changes. The native window displays the same runtime's mechanical
scene. Use **Pause**/**Resume** and **Stop** in the Inspector.

The two online presets use different dependency schedules. Fresh assembly
works outward through depth and root-face groups. Driver-to-Snake releases its
movable trains, reassigns non-root modules for minimum travel, and attaches
individual modules parent-first. Default component-preserving plans instead
build each moving subassembly from its leaves before attaching it toward the
root. A waiting action can therefore be intentional even when another module
is near its final position. These schedules come from goal and connection
graphs and measured positions, rather than a fixed list of routes.

If a free participant blocks an approach, the planner can give it a generated
parking route. Its requesting assembly brakes until that relocation finishes;
the decision log explains the clearance wait. This pauses progress-stall
detection while preserving the total action deadline. A clearance wait alone
is not a failed run.

## Launch from the terminal

The same Isaac workflows accept an explicit pack directory:

```bash
modsim-robotics runtime /absolute/path/to/smores_ep \
  --backend isaacsim --demo smores_online_assembly \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python
modsim-robotics runtime /absolute/path/to/smores_ep \
  --backend isaacsim --demo smores_online_driver_to_snake \
  --isaacsim-python /absolute/path/to/isaac-environment/bin/python
```

An installed pack ID such as `smores_ep` can replace the directory. Omit
`--isaacsim-python` when its environment variable is configured. For MuJoCo,
choose `--backend mujoco` and remove the Isaac interpreter option.
`--no-viewer` omits the native window; Isaac still uses its dedicated process
and the Qt Inspector still requires a display. `--speed` changes playback
pacing without changing the physics timestep.

## Interpret the result

Opening the engine, moving a robot, and generating a route are separate from
reaching the requested topology. **Target reached · Simulation complete**
requires planner completion and the exact committed goal connections. These
seven-module tree goals finish with six goal connections and one assembly.
A failure, manual stop, or time-limit banner is a different result.

The [SMORES model reference](../reference/robot-models/smores.md#demonstration-scope-and-result-interpretation)
records the supplied benchmarks' measured results and validation limits.
Train tracking and crowded clearance have finite recovery/time bounds; a
successful reference run does not guarantee arbitrary layouts or hardware motion.

Use the online presets on this page for generated-route workflows. The
separate **Smores physical driver to snake** MuJoCo preset follows authored
routes and four replacements, with bounded staging recovery for a stalled
final approach. Its physical regression checks that separate controller;
see [the Runtime Inspector contract](../explanation/planning-and-scenarios.md#authored-connector-approach-recovery)
for its lifecycle and validation scope.

## Understand the contact approximation

Only the two online identifiers select Isaac's temporary SMORES contact profile.
It retains URDF visuals, inertials, links, and joints while adding tire/skid
primitives and filtered face contacts. Source pack files remain unchanged.
Native isotropic friction coefficients are ground `1.0`, tires `0.05`, skid
`0.08`, and faces `0.35`, combined multiplicatively. A private slip law adds
longitudinal grip from actual positive wheel-ground contact loads: force opposes
slip with gain `20 N/(m/s)`, capped at `0.95 × normal load`. It acts at the
measured wheel contact point, producing wheel reaction torque without root
steering forces or state writes. No extra traction acts without measured
contact/load. This is a provisional tire model, not native anisotropic material
support or a direct copy of MuJoCo's tire-pair model.

Passive armature and viscous friction regularize the drivetrain. No implicit
engine PD drive is enabled. ModSim submits effort commands; Isaac's effort
readback is its native actuation channel, not joint-reaction or connector load.
The tire law's normal-contact data is internal; public contact-force reporting
remains unsupported.
The authored physical two-module and Driver-to-Snake presets are separately
validated under MuJoCo; the online results do not establish their physical
execution under Isaac.

Continue with [planning and scenario architecture](../explanation/planning-and-scenarios.md)
to trace the goal, route, controller, measured state, and canonical event flow.
