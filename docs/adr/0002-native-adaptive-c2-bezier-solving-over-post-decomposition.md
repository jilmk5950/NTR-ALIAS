# Solve Bezier Surfaces Natively with Adaptive C2 Seams Instead of Post-Decomposing B-Splines

When **Output Type** is **Multiple Surfaces** and **Bezier Surfaces** is enabled, **Ribbon Surface Family** commands solve natively in an adaptive **C2 Bezier Seam** knot space (interior knot multiplicity `max(1, degree - 2)`) with error-driven seam placement and IRLS minimax boundary fitting, rather than post-decomposing a simple-knot B-spline into Bézier patches.

## Considered Options

- **Post-decompose the Auto simple-knot B-spline**: Rejected because a simple-knot degree-5 B-spline enforces C4 continuity across every span (only 1 extra DOF per span), forcing excessive span counts (e.g., 18 spans) that then shatter into 18 Bézier surfaces where 3–5 C2 Bézier patches suffice.
- **Uniformly spaced C2 Bézier knots**: Rejected as the sole layout because localized curvature starves high-curvature regions while wasting CVs on flatter regions, causing fixed-span **Explicit Control** fits (e.g., degree 5, 3 spans) to miss G0 tolerance unnecessarily.
- **Auto-elevate degree (6–9) before splitting, or relax seam continuity to C1/G1**: Rejected because Class-A workflows prefer clean degree-5 C2 Bézier chains with unbroken highlight flow over high-degree Runge oscillation or C1 seam kinks.

## Consequences

- **Auto Structure + Bezier Surfaces** starts at degree 5 (or exact input degree) and inserts C2 seams at peak-error regions to find the minimum Bézier patch count.
- **Explicit Control + Bezier Surfaces** optimizes seam locations and minimax Row-0 weights at the user's exact `(Degree, Spans)` while strictly preserving C2 inter-patch continuity; if tolerance is still physically unattainable, the solver reports failure honestly.
- **Bezier Surfaces** decomposes both U and V (`DecomposeSurfaceUVToBezier`) so every emitted patch is strictly 1×1 single-span Bézier.
