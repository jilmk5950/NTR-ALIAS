# FreeformBlend Surface Creation

Domain vocabulary for Class-A NURBS surface creation commands and their structural output contracts.

## Surface Structure

**Surface Structure**:
The structural contract governing how a surface creation command determines polynomial degree, span layout, and single- versus multi-patch output.

**Ribbon Surface Family**:
Surface creation commands built along a continuous chain direction (U) with a cross-section direction (V) — Freeform Blend, Freeform Fillet, Accelerated Surface, and Draft — that expose **Output Type**, **Bezier Surfaces**, and **Explicit Control**.

**Patch Surface Family**:
Four-sided and swept surface creation commands — Square and Rail — that output a single surface and refine U and V via **Continuity Options** under **Auto Structure**.

**Output Type**:
The **Surface Structure** selector on **Ribbon Surface Family** commands choosing between **Single Surface** and **Multiple Surfaces**.
_Avoid_: Type, Surface Type

**Single Surface**:
An **Output Type** invariant guaranteeing strictly one NURBS surface per continuous input chain, never split into multiple patches by **Auto Structure** or **Bezier Surfaces**.

**Multiple Surfaces**:
An **Output Type** producing separate individual single-face surfaces (grouped together rather than joined into a polysurface), split at **Parent Segment Boundaries**, G0 corners, or **Bezier Surfaces** seams.

**Bezier Surfaces**:
A **Multiple Surfaces** option requiring every output patch to be a strict single-span Bézier surface in both U and V (one U span and one V span), never a multi-span B-spline.

**C2 Bezier Seam**:
An internal boundary between adjacent **Bezier Surfaces** patches maintaining exact C2 continuity (preserving Class-A highlight flow) while allowing adaptive non-uniform patch widths.

**Parent Segment Boundary**:
A topological seam inherited from adjacent input parent faces, input curves, or G0 corners along which **Multiple Surfaces** splits output when **Bezier Surfaces** is off.

**Short Seam Tolerance**:
A dual-rail **Ribbon Surface Family** threshold (Blend and Fillet) below which nearly-coincident opposing **Parent Segment Boundaries** are merged before splitting.

**Explicit Control**:
A **Surface Structure** override (default OFF) in which the user specifies exact target polynomial degrees and span counts, bypassing **Auto Structure**.
_Avoid_: Max Spans (as an upper bound inside Explicit Control)

**Auto Structure**:
The default **Surface Structure** mode (**Explicit Control** OFF) in which the command automatically determines degree and span layout to meet continuity and position tolerances.

**Continuity Options**:
The **Auto Structure** refinement controls (`Max Spans` and `Insert at Midpoint`) on **Patch Surface Family** commands governing iterative single-knot insertion along U and V.
