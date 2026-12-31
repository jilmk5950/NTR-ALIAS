using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;

namespace FreeformBlend.Core.Models;

/// <summary>
/// Geometric continuity order along a blend boundary (Alias G0..G3).
/// </summary>
public enum ContinuityOrder
{
    G0 = 0,
    G1 = 1,
    G2 = 2,
    G3 = 3
}

/// <summary>
/// Blend Control mode selecting between Shape, unified Form Factor, and Custom (VSR) direct manipulation.
/// </summary>
public enum BlendControlMode
{
    Shape = 0,
    FormFactor = 1,
    Custom = 2
}

/// <summary>
/// Manual per-CV offset stored in the local parent-edge orthonormal frame (CrossTangent, EdgeTangent, SurfaceNormal)
/// so manual CV adjustments stay aligned with parent surface edits and preserve boundary continuity constraints.
/// </summary>
public readonly record struct CvOffsetEntry(
    int UIndex,
    int VIndex,
    double DeltaCross,
    double DeltaEdge,
    double DeltaNormal);

/// <summary>
/// Alias Crown Mode options for controlling profile bulge.
/// </summary>
public enum CrownMode
{
    Off = 0,
    Proportional = 1,
    Absolute = 2
}

/// <summary>
/// Flow Control / Edge Align strategy for Start and End boundaries (U=0 and U=1).
/// - Default: follows parent surface UV structure line (isoparm) direction.
/// - Perpendicular: strict 90-degree orthogonal departure from the blend edge.
/// </summary>
public enum EdgeAlignMode
{
    Default = 0,
    Edge = 1,
    ConnectEnds = 2,
    Extend = 3,
    ProjectX = 4,
    ProjectY = 5,
    ProjectZ = 6,
    ProjectVector = 7,
    Perpendicular = 8
}

/// <summary>
/// Alias Surface Structure mode (Single-Span vs Explicit Multi-Span).
/// </summary>
public enum BlendSurfaceStructure
{
    SingleSpanBezier = 0,
    ExplicitMultiSpan = 1
}

/// <summary>
/// Alias Surface Type controlling whether a blend produces one unified surface or multiple joined patches.
/// </summary>
public enum BlendOutputType
{
    SingleSurface = 0,
    MultipleSurfaces = 1
}

/// <summary>
/// Alias Flow Control Interior strategy for internal seams between adjacent patches in Multiple Surfaces mode.
/// </summary>
public enum InteriorFlowMode
{
    Free = 0,
    Default = 1,
    Perpendicular = 2,
    Edge = 3,
    Connect = 4
}

/// <summary>
/// Display metric for G2 curvature continuity error.
/// - AliasNormalized: dimensionless |k1 - k2| / (|k1| + |k2|) in [0, 1] (Autodesk Alias standard).
/// - RelativePercent: relative percentage |k1 - k2| / max(|k_parent|, eps) * 100%.
/// </summary>
public enum G2MetricMode
{
    AliasNormalized = 0,
    RelativePercent = 1
}

/// <summary>
/// Controls when 3D viewport handle drags rebuild the live Rhino document surface and analysis meshes.
/// </summary>
public enum DragUpdateMode
{
    /// <summary>Rebuild live document surface and Rhino analysis meshes continuously while dragging.</summary>
    Live = 0,

    /// <summary>Solve and preview lightweight wireframe + CV net during drag; sync live document on mouse release.</summary>
    WireframeOnDrag = 1,

    /// <summary>Defer solving and document surface rebuild until mouse button release.</summary>
    OnRelease = 2
}

/// <summary>
/// Differential geometry sample at a normalized parameter u in [0, 1] along one input edge.
/// </summary>
public readonly record struct EdgeSample(
    double NormalizedU,
    Vec3 Position,
    Vec3 EdgeTangent,
    Vec3 CrossTangent,
    Vec3 SurfaceNormal,
    double KappaEE,
    double KappaEC,
    double KappaCC,
    bool HasSurface,
    double CrossCurvatureRate = 0.0,
    Vec3? IsoCrossDirection = null)
{
    /// <summary>
    /// Evaluates the exact normal curvature of the parent surface along an arbitrary unit direction
    /// in the local orthonormal tangent plane spanned by (EdgeTangent, CrossTangent).
    /// </summary>
    public double NormalCurvatureAlong(Vec3 unitTangentDir)
    {
        if (!HasSurface)
            return 0.0;

        double d1 = Vec3.Dot(unitTangentDir, EdgeTangent);
        double d2 = Vec3.Dot(unitTangentDir, CrossTangent);
        double lenSq = d1 * d1 + d2 * d2;
        if (lenSq < 1e-12)
            return KappaCC;

        double invLenSq = 1.0 / lenSq;
        return (KappaEE * d1 * d1 + 2.0 * KappaEC * d1 * d2 + KappaCC * d2 * d2) * invLenSq;
    }
}

/// <summary>
/// Control-point strip extracted from an untrimmed non-rational isoparametric parent boundary
/// for exact algebraic CV-to-CV (G0/G1/G2/G3) continuity.
/// </summary>
public sealed class UntrimmedIsoStrip
{
    public required int AlongDegree { get; init; }
    public required int AlongSpans { get; init; }
    public required bool IsAlongUniform { get; init; }

    /// <summary>
    /// Optional full clamped along-edge knot vector (length Row0.Length + AlongDegree + 1).
    /// When null, a clamped uniform knot vector on [0, 1] is assumed.
    /// </summary>
    public double[]? AlongKnots { get; init; }

    /// <summary>
    /// Normalized parent cross-edge basis derivative coefficients pointing INTO the parent surface:
    /// A_w(0)   = CrossC11 * (A1 - A0)
    /// A_ww(0)  = CrossC21 * (A1 - A0) + CrossC22 * (A2 - A0)
    /// A_www(0) = CrossC31 * (A1 - A0) + CrossC32 * (A2 - A0) + CrossC33 * (A3 - A0)
    /// </summary>
    public required double CrossC11 { get; init; }
    public required double CrossC21 { get; init; }
    public required double CrossC22 { get; init; }
    public double CrossC31 { get; init; }
    public double CrossC32 { get; init; }
    public double CrossC33 { get; init; }

    /// <summary>Boundary CVs oriented along the blend's U direction (u = 0 .. 1).</summary>
    public required Vec3[] Row0 { get; init; }

    /// <summary>First interior CV row stepping into the parent surface.</summary>
    public required Vec3[] Row1 { get; init; }

    /// <summary>Second interior CV row stepping into the parent surface (null if parent cross-count &lt; 3).</summary>
    public Vec3[]? Row2 { get; init; }

    /// <summary>Third interior CV row stepping into the parent surface (null if parent cross-count &lt; 4).</summary>
    public Vec3[]? Row3 { get; init; }

    /// <summary>When true, reverses the departure cross-direction 180° (using A1 - A0 instead of A0 - A1).</summary>
    public bool FlipCrossDirection { get; init; } = false;
}

/// <summary>
/// Non-rational boundary curve CVs oriented along the blend's U direction (u = 0 .. 1),
/// enabling exact G0 CV-to-CV locking even when full G1/G2 strip matching does not apply
/// (e.g. Custom VSR, non-orthogonal Flow Control, trimmed non-iso curve, or free curve).
/// </summary>
public sealed class ExactBoundaryCurve
{
    public required int Degree { get; init; }
    public required int Spans { get; init; }
    public required bool IsUniform { get; init; }
    public required Vec3[] ControlPoints { get; init; }
}

/// <summary>
/// Complete sampled boundary input for one side of the blend.
/// </summary>
public sealed class EdgeBoundaryInput
{
    public required EdgeSample[] Samples { get; init; }
    public UntrimmedIsoStrip? UntrimmedStrip { get; init; }
    public ExactBoundaryCurve? ExactCurve { get; init; }
    public Vec3? AdjacentStartTangent { get; init; }
    public Vec3? AdjacentEndTangent { get; init; }
}

/// <summary>
/// Complete Alias 2026 Freeform Blend parameter model.
/// </summary>
public sealed record BlendParameters
{
    // Continuity
    public ContinuityOrder Side1Continuity { get; init; } = ContinuityOrder.G2;
    public ContinuityOrder Side2Continuity { get; init; } = ContinuityOrder.G2;

    // Blend Control (Shape vs Form Factor vs Custom VSR)
    public BlendControlMode BlendControl { get; init; } = BlendControlMode.Shape;
    public bool SymmetricFormFactor { get; init; } = true; // Alias "Lock Shape Controls"
    public double FormFactor1 { get; init; } = 1.0;        // Alias "Side 1 Shape"
    public double FormFactor2 { get; init; } = 1.0;        // Alias "Side 2 Shape"
    public double UnifiedFormFactor { get; init; } = 1.0;  // Alias "Form Factor" (0.1..2.0)

    /// <summary>
    /// Asymmetric Side 1 vs Side 2 boundary hull-weight ratio in [0.20, 5.00] (1.0 = symmetric).
    /// </summary>
    public double LeadRatio { get; init; } = 1.0;

    // Custom (VSR) Direct Manipulation Mode:
    // 1. Per-corner tangent departure angle offsets in degrees (-75..+75) inside parent tangent plane
    public double CustomSide1StartAngleDeg { get; init; } = 0.0;
    public double CustomSide1EndAngleDeg { get; init; } = 0.0;
    public double CustomSide2StartAngleDeg { get; init; } = 0.0;
    public double CustomSide2EndAngleDeg { get; init; } = 0.0;

    // 2. Per-station (Start / Mid / End) scale multipliers on Side 1 & Side 2 (0.15..3.0)
    public double CustomSide1StartScale { get; init; } = 1.0;
    public double CustomSide1MidScale { get; init; } = 1.0;
    public double CustomSide1EndScale { get; init; } = 1.0;
    public double CustomSide2StartScale { get; init; } = 1.0;
    public double CustomSide2MidScale { get; init; } = 1.0;
    public double CustomSide2EndScale { get; init; } = 1.0;
    public bool CustomLockSideScales { get; init; } = false;

    // 3. Individual CV dragging (false = continuity-constrained tangent-plane drag; true = free 3D sculpt)
    public bool CustomFree3DCvDrag { get; init; } = false;
    public int CustomCvGridUCount { get; init; } = 0;
    public int CustomCvGridVCount { get; init; } = 0;
    public IReadOnlyList<CvOffsetEntry>? CustomCvOffsets { get; init; }

    // Modify Parameter (inward contact-line shift on parent surfaces, 0.0..0.90)
    public bool ModifyParameter { get; init; } = false;
    public double Side1Parameter { get; init; } = 0.0;
    public double Side2Parameter { get; init; } = 0.0;

    // Crown Options
    public CrownMode CrownMode { get; init; } = CrownMode.Off;
    public double Crown { get; init; } = 0.05;             // Proportional (0..0.5) or Absolute (model units)
    public bool FlipCrown { get; init; } = false;
    public double CrownShape { get; init; } = 1.0;         // 0.2..2.0 (1.0 = standard, >1 wider/fuller roof, <1 narrower/sharper peak)
    public double CrownPosition { get; init; } = 0.0;      // -1.0..1.0 (0.0 = centered, <0 toward Side 1, >0 toward Side 2)

    // Explicit Control & Surface Structure (unified default: ExplicitControl = false / Auto Structure)
    public bool ExplicitControl { get; init; } = false;
    public BlendSurfaceStructure SurfaceStructure { get; init; } = BlendSurfaceStructure.SingleSpanBezier;
    public BlendOutputType OutputType { get; init; } = BlendOutputType.SingleSurface;
    public bool BezierSurfaces { get; init; } = false;
    public bool UseExactCvToCv { get; init; } = false;
    public int UDegree { get; init; } = 5;
    public int USpans { get; init; } = 1;
    public int VDegree { get; init; } = 5;
    public int VSpans { get; init; } = 1;
    public double FairingWeight { get; init; } = 0.0;
    public double ShortEdgeTolerance { get; init; } = 0.01;

    // Flow Control & Modify Range
    public EdgeAlignMode StartAlign { get; init; } = EdgeAlignMode.Default;
    public InteriorFlowMode InteriorFlow { get; init; } = InteriorFlowMode.Free;
    public EdgeAlignMode EndAlign { get; init; } = EdgeAlignMode.Default;
    public Vec3 ProjectPlaneNormal { get; init; } = Vec3.YAxis;

    public bool ModifyRange { get; init; } = true;
    public bool RangeStartManual { get; init; } = false;
    public bool RangeEndManual { get; init; } = false;
    public double Side1RangeStart { get; init; } = 0.0;
    public double Side1RangeEnd { get; init; } = 1.0;
    public double Side2RangeStart { get; init; } = 0.0;
    public double Side2RangeEnd { get; init; } = 1.0;

    public bool FlipSide1Direction { get; init; } = false;
    public bool FlipSide2Direction { get; init; } = false;

    public bool FlipSide1Tangent { get; init; } = false;
    public bool FlipSide2Tangent { get; init; } = false;

    /// <summary>
    /// Computes the minimum V degree required to satisfy the requested continuity orders (and G0 crown) with VSpans.
    /// </summary>
    public int MinimumVDegree(bool side1HasSurface, bool side2HasSurface)
    {
        int c1 = side1HasSurface ? (int)Side1Continuity : 0;
        int c2 = side2HasSurface ? (int)Side2Continuity : 0;
        int minControlPoints = (c1 + 1) + (c2 + 1);

        // When Crown is enabled:
        // - G0+G0 needs at least 4 CVs (V degree 3, matching Autodesk Alias) so 2 free interior CVs
        //   provide full geometric freedom for Crown Value, Crown Shape, and Crown Position.
        // - In Auto mode (ExplicitControl == false) with G1/G2/G3 continuity, reserve up to 2 free interior
        //   CVs (capped at V degree 7) so Crown Shape & Crown Position visibly sculpt the arch without breaking G1/G2.
        if (CrownMode != CrownMode.Off)
        {
            if (c1 == 0 && c2 == 0)
                minControlPoints = System.Math.Max(minControlPoints, 4);
            else if (!ExplicitControl)
                minControlPoints = System.Math.Min(minControlPoints + 2, 10);
        }

        int spans = ExplicitControl
            ? System.Math.Max(1, VSpans)
            : 1;
        int maxC = System.Math.Max(c1, c2);
        int minDegForContinuity = spans > 1
            ? maxC + 1
            : System.Math.Max(1, maxC);
        return System.Math.Max(minDegForContinuity, minControlPoints - spans);
    }
}

/// <summary>
/// Pure-C# representation of a clamped B-Spline / Bezier surface.
/// </summary>
public sealed class BSplineSurfaceData
{
    public required int UDegree { get; init; }
    public required int VDegree { get; init; }
    public required double[] UKnots { get; init; }
    public required double[] VKnots { get; init; }

    /// <summary>Control points indexed as [uIndex, vIndex].</summary>
    public required Vec3[,] ControlPoints { get; init; }

    /// <summary>
    /// Optional positive rational weights indexed as [uIndex, vIndex].
    /// Null represents a non-rational B-Spline surface (all weights equal to 1.0).
    /// </summary>
    public double[,]? Weights { get; init; }

    public bool IsRational => Weights != null;

    public int UCount => ControlPoints.GetLength(0);
    public int VCount => ControlPoints.GetLength(1);
    public int USpans => CountDistinctSpans(UKnots, UDegree, UCount);
    public int VSpans => CountDistinctSpans(VKnots, VDegree, VCount);
    public bool IsSingleSpan => USpans == 1 && VSpans == 1;

    private static int CountDistinctSpans(double[]? knots, int degree, int count)
    {
        if (knots is null || knots.Length < count + degree + 1 || count <= degree)
            return System.Math.Max(1, count - degree);

        int spans = 0;
        for (int i = degree; i < count; i++)
        {
            if (knots[i + 1] - knots[i] > 1e-12)
                spans++;
        }
        return System.Math.Max(1, spans);
    }
}

/// <summary>
/// Deviation metrics measured along one boundary of the solved blend surface (G0/G1/G2/G3).
/// </summary>
public sealed record BoundaryContinuityMetrics
{
    public double MaxPositionError { get; init; }
    public Vec3 MaxPositionErrorPoint { get; init; }

    public double MaxTangentAngleDeg { get; init; }
    public Vec3 MaxTangentErrorPoint { get; init; }

    public double MaxCurvatureRelativeError { get; init; }
    public double MaxCurvatureAbsoluteError { get; init; }

    /// <summary>Autodesk Alias normalized dimensionless G2 metric: |k1 - k2| / (|k1| + |k2|) in [0, 1].</summary>
    public double MaxCurvatureAliasError { get; init; }

    public Vec3 MaxCurvatureErrorPoint { get; init; }

    /// <summary>Maximum G3 curvature-rate (dKappa/ds) absolute error along the departure curve.</summary>
    public double MaxCurvatureRateError { get; init; }
}

/// <summary>
/// Combined output of the Freeform Blend solver.
/// </summary>
public sealed class BlendSolveResult
{
    public required BSplineSurfaceData Surface { get; init; }
    public required int EffectiveUDegree { get; init; }
    public required int EffectiveUSpans { get; init; }
    public required int EffectiveVDegree { get; init; }
    public required int EffectiveVSpans { get; init; }
    public bool UsedExactCvSide1 { get; init; }
    public bool UsedExactCvSide2 { get; init; }
    public required BoundaryContinuityMetrics Side1Metrics { get; init; }
    public required BoundaryContinuityMetrics Side2Metrics { get; init; }

    /// <summary>
    /// Solved control points prior to applying Custom (VSR) per-CV manual offsets,
    /// used as a drift-free reference frame for interactive CV dragging.
    /// </summary>
    public Vec3[,]? BaseControlPoints { get; init; }

    /// <summary>
    /// All solved patch surfaces (count == 1 for SingleSurface; count >= 1 for MultipleSurfaces).
    /// </summary>
    public IReadOnlyList<BSplineSurfaceData>? PatchSurfaces { get; init; }

    /// <summary>
    /// Worst-case internal seam continuity metrics between adjacent patches in MultipleSurfaces mode.
    /// </summary>
    public BoundaryContinuityMetrics? InterPatchMetrics { get; init; }
}
