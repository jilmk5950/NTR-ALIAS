# Emit Separate Grouped Breps for Multiple Surfaces and Enforce Single Surface Invariant

Across all **Ribbon Surface Family** commands (Blend, Fillet, Accelerated Surface, Draft), **Multiple Surfaces** outputs separate unjoined single-face Brep objects placed in a shared Rhino Group (removing `Brep.JoinBreps` from Blend and Fillet), and **Single Surface** is enforced as a hard solver invariant that strictly outputs one NURBS surface per continuous input chain.

## Considered Options

- **Join patches into one Brep polysurface (previous Blend & Fillet behavior)**: Rejected because Class-A surfacing workflows using **Multiple Surfaces** or **Bezier Surfaces** require inspecting control polygons and editing/aligning individual patches directly without manually exploding a polysurface first.
- **Allow Fillet Auto hotspot splitting under Single Surface (previous Fillet behavior)**: Rejected because silently outputting multiple patches when the user explicitly selected **Single Surface** violates user intent and breaks consistency across commands.

## Consequences

- `BlendSolveService` / `BlendHistoryHandler` and `FilletSolveService` / `FilletHistoryHandler` must migrate from single joined-Brep commit/history records to the multi-Brep grouped commit & Query Edit pattern already used by `AcceleratedSurface` and `Draft`.
- Fillet's Stage-2 minimal-patch hotspot splitter is strictly gated behind `Output Type = Multiple Surfaces` (Auto mode, `Bezier Surfaces = OFF`).
- Switching `Output Type` to `Single Surface` disables `Bezier Surfaces` at both UI and Core solver layers, closing the previous solver-side state leak.
