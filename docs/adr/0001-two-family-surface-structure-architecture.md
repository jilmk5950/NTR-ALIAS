# Split Surface Structure into Ribbon and Patch Families

We split the six commands exposing **Surface Structure** into two distinct domain families — the **Ribbon Surface Family** (Blend, Fillet, Accelerated Surface, Draft) and the **Patch Surface Family** (Square, Rail) — and explicitly exclude editing/rebuild commands (Align, Symmetry Align, Curve Align, Curve Fillet, Trim Convert) from **Surface Structure**.

## Considered Options

- **Single unified Auto engine for all 6 commands**: Rejected because four-sided/swept patches (Square, Rail) refine both U and V via iterative single-knot insertion (`Max Spans` + `Insert at Midpoint`) with no rail chain or multi-patch splitting, whereas ribbon commands have a dominant chain direction (U) with parent seam topologies and **Bezier Surfaces** output.
- **Include editing commands (`Align`, `TrimConvert`, etc.)**: Rejected because editing commands modify or refit an existing surface's CV net via **Explicit Control** without multi-patch **Output Type** semantics.

## Consequences

- Each family owns one shared Core refinement engine (`RibbonStructureEngine` and `PatchAutoRefinementEngine`), eliminating per-command algorithm drift while preserving topology-appropriate Alias workflows.
- `Square` and `Rail` remain single-surface commands without `Output Type` or `Bezier Surfaces`.
