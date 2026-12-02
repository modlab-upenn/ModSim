---
title: Reference
sidebar_label: Reference
slug: /reference
---

Use this section to look up file formats, interface contracts, runtime behavior,
and robot-specific model parameters. For a guided workflow, start with the
[tutorial](../tutorials/getting-started.md) or [how-to guides](../how-to/index.md).
For the reasoning behind these boundaries, read the
[architecture explanation](../explanation/index.md).

## Formats and runtime contracts

| Reference | Scope |
| --- | --- |
| [RobotPack format](robot-pack-format.md) | YAML schema, filesystem rules, validation, and persistence. |
| [Docking semantics](docking-semantics.md) | Acceptance, connection lifecycle, commit, release, and events. |
| [Continuous docking](continuous-docking.md) | Point-to-surface geometry, attachment state, sliding, and release rules. |
| [Backend contract](backend-contract.md) | Simulator capabilities, measurements, controls, constraints, and lifecycle. |
| [Model-view recipes](model-view-recipes.md) | Authored recipes and generated topology, lattice, and spherical views. |
| [Studio workspace](studio-workspace.md) | Project ownership, persisted settings, and desktop operations. |
| [Runtime Inspector](runtime-inspector.md) | Run configuration, telemetry, transport, playback, and shutdown. |

## Robot models

- [SMORES-EP](robot-models/smores.md): online planning and wheel/contact control.
- [M-Blocks](robot-models/mblocks.md): cube geometry, pivot models, and planning limits.
- [FreeSN](robot-models/freesn.md): node/strut geometry, continuous docking, and model provenance.

## Python APIs

The [Python API reference](python-api.mdx) is generated from source signatures
and docstrings. It shares this manual's theme, navigation, and build process.
