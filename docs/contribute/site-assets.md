---
title: Website assets and provenance
sidebar_label: Site assets
---

The Docusaurus homepage and manual use local artwork, fonts, recordings, and
browser demonstrations. Follow the [brand guidelines](branding.md) when changing
their appearance and the [theme implementation](website-theme.md) for CSS roles.

## Branding artwork

`website/static/branding/` contains the Light and Midnight subsets of the
packaged production artwork in `src/modsim_robotics_studio/assets/branding/`.
The desktop's additional Dark theme is independent of the website's two modes.
The asset collection is **5.0 / Final Honeycomb System**, prepared 17 November
2026; that version identifies the artwork, not the Python package.

Each theme preserves the supplied paths:

| Path within a theme | Use |
| --- | --- |
| `logos/svg/modsim-horizontal.svg` | Outlined wordmark, rendered at its original 5:1 ratio. |
| `icons/svg/modsim-symbol.svg` | Compact symbol. |
| `backgrounds/robot-cover-1920x1080.png` | Approved cover with its logo already included. |
| `patterns/module-pattern.svg` | Decorative honeycomb motif. |

`website/static/branding/asset-manifest.json` records source paths, byte counts,
and SHA-256 hashes, including the compatibility logos under `static/img/` and
the favicon. The manifest excludes itself. Verify replacements against the
approved source assets and update provenance together. Keep the original
source-pack guidelines and manifests with the packaged artwork.

The cover is illustrative brand art. Preserve its proportions and keep reading
surfaces clear. Use the theme-matched asset, and retain the single logo already
in each cover.

## Fonts and licenses

Fonts live in `website/static/fonts/`; `website/static/theme/fonts.css` declares
them with `font-display: swap`. They are the Latin subsets supplied by the
[Google Fonts CSS API](https://fonts.googleapis.com/css2?family=Archivo:wdth,wght@112..125,500..800&family=IBM+Plex+Mono:wght@400;500;600&family=IBM+Plex+Sans:ital,wght@0,400..600;1,400&display=swap).
Other characters use the configured fallbacks.

| Family | Files | Styles |
| --- | --- | --- |
| Archivo v25 | `archivo-latin-variable.woff2` | Normal, weight 500–800, width 112–125%. |
| IBM Plex Sans v23 | `ibm-plex-sans-latin-variable.woff2`, `ibm-plex-sans-latin-italic.woff2` | Normal weight 400–700 and italic weight 400. |
| IBM Plex Mono v23 | `ibm-plex-mono-latin-{400,500,600}.woff2` | Three static normal weights. |

Retain `OFL-Archivo.txt`, `OFL-IBM-Plex-Sans.txt`, and `OFL-IBM-Plex-Mono.txt`
with redistributed binaries. All three families use the SIL Open Font License
1.1. The supplied binaries remain unmodified.

## Recordings

`website/static/media/asset-manifest.json` records each recording's immutable
source commit on the former `gh-pages` branch, Git blob, size, and SHA-256.
Their filenames preserve public `/ModSim/media/` URLs.

| Recording | Content | Playback |
| --- | --- | --- |
| `studio_walkthrough_2x.mp4` | Studio authoring walkthrough. | 2× |
| `inspector_lattice.mp4` | Runtime Inspector lattice view. | As recorded |
| `inspector_smores_planning.mp4` | Runtime Inspector SMORES planning view. | As recorded |
| `inspector_mblocks_planning.mp4` | Runtime Inspector M-Blocks planning view. | As recorded |
| `smores_online_assembly_6x.mp4` | SMORES-EP online assembly. | 6× |
| `mblocks_planar_reconf_3x.mp4` | M-Blocks planar reconfiguration. | 3× |

The Studio recording predates the integrated project and runtime workflow.
Keep current instructions in the manual and identify historical interface
differences in captions. Accelerated playback is not a benchmark. Provide
descriptive labels and visible controls, and use base-aware media URLs.

## Browser demonstrations

`DockingDemo`, `TopologyPlayground`, and `ModelViewDemo` in
`website/src/components/home/` use React/SVG, local fonts, and shared theme
tokens. They require no simulator or external data request.

The docking and topology widgets are illustrative browser models. The docking
diagram omits roll acceptance and some policy guards; the topology playground
uses cardinal alignment, release-time snapping, and a simple collision check.
Their event labels do not report a live backend's decisions.

`replayData.ts` preserves three datasets from `origin/gh-pages:index.html`,
commit `c519375`:

- Four actions from the scripted SMORES-EP Driver-to-Snake route.
- Twenty-one pivots from a six-cube planar M-Blocks plan.
- 658 sampled SMORES-EP online-assembly frames with routes, plan revisions, and
  connection events.

Update replays through an intentional new capture with source/version
provenance. Recorded examples do not establish current controller or hardware
performance. Keep animation user-controlled, support reduced motion and
scrubbing, cancel animation frames and listeners during navigation, and avoid
browser APIs during module import or server rendering.
