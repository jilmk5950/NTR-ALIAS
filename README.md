# NTR Alias

**English** | [简体中文](./README.zh-CN.md)

Alias-style **Class-A surfacing and curve modeling plugin for Rhino 9** (`.NET 8.0`).

![Rhino 9](https://img.shields.io/badge/Rhino-9-111827?style=flat-square)
![.NET 8.0](https://img.shields.io/badge/.NET-8.0-512BD4?style=flat-square)
![C#](https://img.shields.io/badge/Language-C%23-239120?style=flat-square)
![Commands](https://img.shields.io/badge/Commands-17%20Toolsets%20%C2%B7%2028%20Commands-0EA5E9?style=flat-square)
![Tests](https://img.shields.io/badge/Tests-xUnit-10B981?style=flat-square)
[![License: MIT](https://img.shields.io/badge/License-MIT-F59E0B?style=flat-square)](./LICENSE)
[![Buy Me a Coffee](https://img.shields.io/badge/Buy%20Me%20a%20Coffee-Alipay-FFDD00?style=flat-square&logo=buy-me-a-coffee&logoColor=000000)](#sponsor)

---

## Overview

**NTR Alias** brings Alias-style surfacing, alignment, drafting, and curve editing workflows directly into **Rhino 9**. The plugin focuses on explicit mathematical control, predictable CV layouts, non-blocking 3D viewport manipulation, and full parameter persistence.

### Key Highlights

- **Class-A Explicit Control**: Explicit U/V degree (`1–9`) and span locks, pure non-rational polynomial B-spline / single-span Bézier outputs, live G0/G1/G2/G3 continuity and deviation analysis, curvature combs, and X-ray CV control hull display.
- **Alias-Style Interactive UX**: Panel-first pre-selection workflow (`PreSelectionHost`), non-blocking 3D viewport manipulators (`DisplayConduit` + `MouseCallback`), clickable HUD continuity/flow badges, OSnap-aware range dragging, and live Zebra/EMap preview.
- **History & Query Edit**: Full parameter serialization to `ObjectAttributes.UserDictionary` (persisted in `.3dm` files), native Rhino `ReplayHistory` automatic updates, and 11 dedicated `*Edit` commands for re-opening handles and controls at any time.
- **Decoupled Architecture**: Pure-math `FreeformBlend.Core` library (zero `RhinoCommon` dependency, covered by `xUnit` tests) cleanly separated from `FreeformBlend.Rhino` (Rhino 9 plugin, UI dialogs, conduits, persistence, and `.rui` toolbar).

---

## Command Suite

The plugin includes **17 toolsets (28 Rhino commands)** organized into three groups:

### Surface Creation (6)

| Command | Edit Command | Alias Reference | Status | Summary |
| :--- | :--- | :--- | :--- | :--- |
| `FreeformBlend` | `FreeformBlendEdit` | *Surfaces > Freeform Blend* | Stable (Phase 2) | Explicit single-span Bézier blend with unified Flow Control (`Default` / `Edge Align` / `Connect` / `Extend` / `Perpendicular`), 3D Form Factor / Modify Range handles, clickable HUD pills, and Query Edit. |
| `FreeformFillet` | `FreeformFilletEdit` | *Surfaces > Surface Fillet* | Polishing (Phase 2 S1–S3) | Pure non-rational G0–G3 surface fillet (`Radius` / `Arc Chord` / `Existing Theoretical`), asymmetric Bias/Lead, 3-span G2 Curvature/Arc + Specify Both, closed-loop C2, variable radius handles, and polysurface partial Auto Trim. ([Roadmap](./docs/FreeformFillet-Phase2-Roadmap.md) · [Known Issues](./docs/FreeformFillet-Known-Issues.md)) |
| `FreeformSquare` | `FreeformSquareEdit` | *Surfaces > Boundary Surfaces > Square* | Phase 1 Done | 4-sided boundary surface powered by a coupled SPD + Damped Gauss-Newton solver, with per-edge Free/G0/G1/G2, Collinear, Rebuild, Linear/Cubic blend, Fairing, and Auto single-knot insertion. ([Roadmap](./docs/FreeformSquare-Phase2-Roadmap.md)) |
| `FreeformRail` | `FreeformRailEdit` | *Surfaces > Swept Surfaces > Rail* | Phase 2 In Progress (P2-S1/S2 Done) | Mono-Rail & Bi-Rail swept surfaces (`1G1R` / `2G1R` / `1G2R` / `2G2R` + `2+` multi-generation curves), Curve Segments partial range dragging with OSnap, dynamic 2–4 row continuity table, and explicit / Auto span control. ([Roadmap](./docs/FreeformRail-Roadmap.md)) |
| `FreeformDraft` | `FreeformDraftEdit` | *Surfaces > Draft Surfaces > Multi-Surface Draft* | Stable (Phase 3) | True Mold Draft & Vector Tilt, G0 Intersect Flanges, Crown, Trim Convert, `Shift+Click` variable multi-station draft, batch disjoint chains, Modify Range, and Rhino Group output. ([Roadmap](./docs/FreeformDraft-Roadmap.md)) |
| `FreeformAcceleratedSurface` | `FreeformAcceleratedSurfaceEdit` | *Surfaces > Accelerated Surface* | Phase 1 Done | Pure non-rational G1–G3 accelerated surface lift from geodesic surface offset, `Form Factor [0.1–2.0]`, Explicit Control, `Off` / `Curves on Surface` / `Automatic` trim with lossless restore, grouped output, `ReplayHistory`, and Query Edit. ([Roadmap](./docs/FreeformAcceleratedSurface-Roadmap.md)) |

### Surface Edit & Align (7)

| Command | Edit Command | Alias Reference | Status | Summary |
| :--- | :--- | :--- | :--- | :--- |
| `FreeformAlign` | `FreeformAlignEdit` | *Object Edit > Align (Surface & Curve)* | Stable (Phase 2) | Unified surface & curve G0–G3 align with `Project` / `Vector` / `Use-COS` modes, split Edge/Project picking, `Optimize CVs` in Explicit Control, multi-surface COS auto-detection, VSR-style Custom CV editing, clickable `Flip Tan` viewport arrow, and live In-Place history re-align. |
| `FreeformSymmetryAlign` | `FreeformSymmetryAlignEdit` | *Object Edit > Align > Symmetry Plane Align* | Stable (Phase 1) | Surface boundary and curve endpoint G0/G1/G2 alignment to symmetry planes with full Query Edit support. |
| `FreeformSymmetricModeling` | `FreeformSymmetricModelingEdit` | *Object Edit > Symmetric Modeling* | Phase 1 Done (Known Issue) | Bidirectional live CV mirroring for curves & single surfaces, World/CPlane/2-Pt/3-Pt/Pick Plane symmetry, and Plane Follows Object. ([Known Issues](./docs/FreeformSymmetricModeling-Known-Issues.md)) |
| `FreeformExtend` | — | *Object Edit > Extend (Along Edge)* | Stable (Phase 1) | In-place along-edge extend/trim (`Distance` & `Percentage`), Mid shift preserving slope, G1 Chain Select, Inter Continuity Check, and 60fps drag optimization. ([Summary](./docs/FreeformExtend-Summary.md)) |
| `FreeformPlanarizeHull` | — | *Surface Edit > Planarize Hull* | Stable (Phase 1) | In-place CV hull row planarization (`View based` / `Best fit`), viewport hull line hit-testing, `Shift` multi-surface selection, preserving trim edges via `ChangeSurface + RebuildEdges`. |
| `FreeformTrimConvert` | — | *Surface Edit > Trim > Trim Convert* | Phase 1 Done | Standalone 4-sided trimmed surface to untrimmed non-rational B-spline converter with 2D Coons + Laplace smoothing, Class-A Auto Fit, `Switch U/V`, and 3D boundary/surface deviation HUD. |
| `FreeformSmooth` | — | *Object Edit > Smooth* | Phase 1 Done | Curvature-preserving 1D/2D Greville CV smoother with tangential CV spacing, Coons-Gordon `Edge Influence`, editable G0/G1/G2 boundary protection, deterministic step replay, and live conduit preview. |

### Curve Tools (4)

| Command | Edit Command | Alias Reference | Status | Summary |
| :--- | :--- | :--- | :--- | :--- |
| `FreeformCurveBlend` | `FreeformCurveBlendEdit` | *Curves > Blend Curve* | Stable (Phase 1) | Real-time G0–G3 curve blend with Curve Flow alignment, OSnap anchor sliding, and Query Edit. |
| `FreeformCurveFillet` | `FreeformCurveFilletEdit` | *Curves > Fillet Curves* | Stable (Phase 2 Synced) | Curve fillet synced with Surface Fillet Phase 2 (Bias/Lead, G0–G3 & G2 Curvature/Arc, MinR readout, and Query Edit). |
| `FreeformCurvePlanarize` | — | *Curve Edit > Curve Planarize* | Stable (Phase 1) | `Best` / `View` / `CPlane` curve planarization preserving degree, knots, spans, and rational weights. |
| `FreeformCurveStretch` | — | *Curve Edit > Stretch* | Stable (Phase 1) | Alias-aligned open curve stretching/fairing with adaptive order energy, incremental live baseline (64-step session undo), Rhino-style Gumball, and 3D tangent arc manipulators. |

---

## Build & Test

### Prerequisites

- **Rhino 9** (compatible with `RhinoCommon 9.0.26300.9401`)
- **.NET 8.0 SDK**

### Commands

```powershell
dotnet build FreeformBlend.sln -c Release
dotnet test FreeformBlend.sln -c Release
```

Compiled output artifacts:

- `src/FreeformBlend.Rhino/bin/Release/net8.0/FreeformBlend.rhp`
- `src/FreeformBlend.Rhino/bin/Release/net8.0/FreeformBlend.Core.dll`
- `src/FreeformBlend.Rhino/bin/Release/net8.0/FreeformBlend.rui`

---

## Loading in Rhino 9

1. Open **Rhino 9**.
2. Drag and drop `src/FreeformBlend.Rhino/bin/Release/net8.0/FreeformBlend.rhp` into the Rhino 9 viewport (or load via `PlugInManager`).
3. Keep `FreeformBlend.Core.dll` and `FreeformBlend.rui` in the same folder as `FreeformBlend.rhp`.
4. If the toolbar does not appear automatically, run Rhino's `Toolbar` command and load `FreeformBlend.rui`.

---

## Project Structure

```text
.
├── Directory.Build.props
├── FreeformBlend.sln
├── src/
│   ├── FreeformBlend.Core/        # Pure-math solvers, models & continuity analyzers (net8.0, no RhinoCommon)
│   └── FreeformBlend.Rhino/       # Rhino 9 plugin: Commands, UI, Interaction, Geometry, Persistence, Resources
├── tests/
│   └── FreeformBlend.Core.Tests/  # xUnit unit tests for Core solvers
├── tools/                         # RUI generator, Git hooks installer & offline HTML workbench scripts
└── docs/                          # Roadmaps, summaries, known issues & manual test plans
```

---

## Developer Tools & Documentation

### Offline Command Workbench

This repository includes an auto-updating offline HTML workbench (`docs/workbench.html`, ignored by Git) that tracks command progress, source stats, tests, and roadmap links:

```powershell
# Configure repository .githooks and generate docs/workbench.html immediately
pwsh -File tools/Install-GitHooks.ps1

# Or regenerate docs/workbench.html manually
pwsh -File tools/Update-Workbench.ps1
```

### Technical Documentation

- [FreeformFillet — Phase 2 Roadmap](./docs/FreeformFillet-Phase2-Roadmap.md)
- [FreeformFillet — Known Issues](./docs/FreeformFillet-Known-Issues.md)
- [FreeformSquare — Phase 2 Roadmap](./docs/FreeformSquare-Phase2-Roadmap.md)
- [FreeformRail — Roadmap](./docs/FreeformRail-Roadmap.md)
- [FreeformDraft — Roadmap](./docs/FreeformDraft-Roadmap.md)
- [FreeformAcceleratedSurface — Roadmap](./docs/FreeformAcceleratedSurface-Roadmap.md)
- [FreeformExtend — Summary](./docs/FreeformExtend-Summary.md)
- [FreeformSymmetricModeling — Known Issues](./docs/FreeformSymmetricModeling-Known-Issues.md)

---

## Contributing

Contributions are welcome! Please read the contributing guide before opening an issue or pull request:

- [CONTRIBUTING.md](./CONTRIBUTING.md) (English)
- [CONTRIBUTING.zh-CN.md](./CONTRIBUTING.zh-CN.md) (简体中文)

## Bug Reports & Feature Requests

Found a bug or have a feature request? You can reach out through either channel:

- **GitHub Issues**: [Open an Issue](https://github.com/jilmk5950/NTR-ALIAS/issues)
- **Email**: [zxxchow@gmail.com](mailto:zxxchow@gmail.com)

When reporting a bug, please include your **Rhino 9** version, command name, key parameters, and a minimal `.3dm` file or screenshot if possible.

<a id="sponsor"></a>
## Sponsor / Buy Me a Coffee

If **NTR Alias** helps your Rhino 9 surfacing workflow and you'd like to support ongoing development, feel free to buy me a coffee via **Alipay**:

<p align="left">
  <img src="./docs/assets/alipay-sponsor.jpg" alt="Alipay Sponsor QR Code" width="220" />
</p>

## License

This project is licensed under the [MIT License](./LICENSE) — Copyright (c) 2026 `jilmk5950`.
