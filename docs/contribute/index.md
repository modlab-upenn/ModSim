---
title: Contribute
sidebar_label: Contribute
slug: /contribute
---

Contribute to ModSim by improving the documentation, adding robot descriptions,
fixing bugs, or extending the runtime, backends, and planners. This section
collects the development workflows and contribution process for those changes.

For documentation changes, begin with [Local development](local-development.md).
It explains how to run the documentation application, edit Markdown, and check
the rendered pages.

For the combined project website and manual, follow
[Website preview and GitHub Pages](github-pages.md). It covers local review,
downloadable branch builds, an isolated hosted branch preview, and the later
production cutover.

For colors, logos, illustrations, and visual changes, follow the
[Brand guidelines](branding.md). They describe the shared production assets and
how to apply them consistently across the manual and desktop applications.

For Python API pages and code-derived UML diagrams, follow
[Documentation generation](documentation-generation.md). Edit Python docstrings
and the diagram scope, then regenerate their output as part of the local build.

For code changes, follow [Development setup](development-setup.md) to create a
branch, install the editable package, run checks, and prepare a pull request.
Its [Studio workflow checks](development-setup.md#exercise-the-studio-workflow)
cover the authoring-to-runtime handoff, launch validation, playback controls,
and worker/viewer shutdown.
Public Python API changes must also follow
[API documentation](api-documentation.md), including source docstrings, type
annotations, scope registration, and the required documentation checks.
For repository-wide checks, measured optimization, profiling, and lifecycle
investigations, follow [Performance and code quality](performance-and-quality.md).
It explains the retained reports, native-engine scope, and follow-up workflow
for complexity and maintenance debt.
Maintainers can then use the [Release process](release-process.md) to prepare
checked distributions and configure publication.

For the incremental simulator integration, follow
[Developing the Isaac Sim backend](isaacsim-backend.md). It explains the integration boundary, dedicated interpreter, and
separate-process engine checks.

## Work on a contribution

1. Describe the change and the behavior or documentation it should improve.
2. Read the [current architecture contract](#current-architecture-contracts) for
   the part of ModSim you are changing.
3. Make a focused change, updating the relevant documentation alongside code.
4. Run the checks appropriate to the change and review its diff.
5. Open a pull request explaining the result and how it was verified.

## Current architecture contracts

Read the relevant document in the repository before changing its behavior:

| Area | Reference |
| --- | --- |
| RobotPack schema and persistence | [RobotPack format](../reference/robot-pack-format.md) |
| Connector rules and lifecycle | [Docking semantics](../reference/docking-semantics.md) and [continuous docking](../reference/continuous-docking.md) |
| Core/backend boundary | [Backend contract](../reference/backend-contract.md) |
| Generated model views | [Model-view recipes](../reference/model-view-recipes.md) |
| Live runtime visualization | [Runtime Inspector](../reference/runtime-inspector.md) |
| Desktop shell, authoring, and embedded runtime workflow | [Studio workspace](../reference/studio-workspace.md) |

Keep core code independent of desktop and simulator dependencies. Treat URDF
as an imported mechanical asset, RobotPack YAML as the semantic description,
`WorldState` as canonical runtime state, and graphs as generated views. Follow
the [API documentation contract](api-documentation.md) for public Python APIs.

Keep development plans, agent transcripts, run logs, and draft reports local.
Only maintained documentation belongs in the manual. See
[regression checks](regression-checks.md) for numerical and interactive review,
and [site assets](site-assets.md) for media provenance and licenses.
