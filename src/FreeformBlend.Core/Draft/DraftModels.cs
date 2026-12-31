using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;

namespace FreeformBlend.Core.Draft;

/// <summary>
/// Draft surface generation mode matching Autodesk Alias Multi-Surface Draft.
/// </summary>
public enum DraftType
{
    /// <summary>Extrude along the support surface normal tilted by AngleDegrees toward the cross-tangent.</summary>
    Normal = 0,

    /// <summary>Extrude along a global pull vector tilted by AngleDegrees.</summary>
    Draft = 1
}

/// <summary>
/// Angle definition used in <see cref="DraftType.Draft"/> mode.
/// </summary>
public enum DraftAngleMode
{
    /// <summary>
    /// True mold draft: solves the ruled direction so the resulting surface normal satisfies
    /// |n_s . p_e| = |sin(theta)| even along 3D sloped curves.
    /// </summary>
    TrueMoldDraft = 0,

    /// <summary>
    /// Simple vector tilt: tilts the pull vector directly by theta in the plane spanned by pull vector and binormal.
    /// </summary>
    VectorTilt = 1
}

/// <summary>
/// One variable draft station anchored at normalized arc-length parameter u in [0, 1] along the full chain.
/// </summary>
public readonly record struct VariableDraftStation(double ParamU, double Length, double AngleDegrees);

/// <summary>
/// Immutable parameter model for Alias 2026 Multi-Surface Draft (FreeformDraft).
/// </summary>
public sealed record DraftParameters
{
    public DraftType Type { get; init; } = DraftType.Draft;
    public DraftAngleMode AngleMode { get; init; } = DraftAngleMode.TrueMoldDraft;
    public AlignVectorSpec PullVector { get; init; } = new() { Mode = AlignVectorMode.Z };
    public double Length { get; init; } = 10.0;
    public double AngleDegrees { get; init; } = 0.0;
    public bool FlipDirection { get; init; } = false;
    public bool FlipAngle { get; init; } = false;
    public bool DoubleSided { get; init; } = false;
    public bool DoubleSidedSingleSurface { get; init; } = false;
    public bool IntersectFlanges { get; init; } = true;
    public bool TrimConvert { get; init; } = false;
    public BlendOutputType OutputType { get; init; } = BlendOutputType.SingleSurface;
    public bool BezierSurfaces { get; init; } = false;
    public bool ExplicitControl { get; init; } = false;
    public int UDegree { get; init; } = 3;

    private readonly int _uSpans = 1;

    /// <summary>Exact target U span count when <see cref="ExplicitControl"/> is enabled.</summary>
    public int USpans
    {
        get => _uSpans;
        init => _uSpans = value;
    }

    /// <summary>Backward-compatible alias for <see cref="USpans"/>.</summary>
    public int MaxSpans
    {
        get => _uSpans;
        init => _uSpans = value;
    }

    // Crown controls (Phase 2 S1, matching Alias 2026 Multi-Surface Draft)
    public CrownMode CrownMode { get; init; } = CrownMode.Off;
    public double Crown { get; init; } = 0.05;
    public bool FlipCrown { get; init; } = false;
    public double CrownShape { get; init; } = 1.0;
    public double CrownPosition { get; init; } = 0.0;

    /// <summary>Returns the maximum allowed Crown value for the current CrownMode.</summary>
    public double MaxCrownValue => CrownMode == CrownMode.Absolute ? 50.0 : 0.50;

    /// <summary>Returns the sanitized Crown height/ratio clamped to [0, MaxCrownValue] (0 when Off).</summary>
    public double EffectiveCrown =>
        (CrownMode == CrownMode.Off || !double.IsFinite(Crown))
            ? 0.0
            : System.Math.Clamp(Crown, 0.0, MaxCrownValue);

    /// <summary>True when Crown is enabled with a non-zero arch height.</summary>
    public bool HasActiveCrown => CrownMode != CrownMode.Off && EffectiveCrown > 1e-7;

    /// <summary>Returns the sanitized Crown shape fullness clamped to [0.20, 2.00].</summary>
    public double EffectiveCrownShape =>
        double.IsFinite(CrownShape) ? System.Math.Clamp(CrownShape, 0.20, 2.00) : 1.0;

    /// <summary>Returns the sanitized Crown peak position clamped to [-1.0, 1.0].</summary>
    public double EffectiveCrownPosition =>
        double.IsFinite(CrownPosition) ? System.Math.Clamp(CrownPosition, -1.0, 1.0) : 0.0;

    // Variable multi-station Draft (Phase 2 S3)
    public bool VariableDraft { get; init; } = false;
    public IReadOnlyList<VariableDraftStation>? VariableStations { get; init; }

    /// <summary>True when variable multi-station draft is enabled with at least one station.</summary>
    public bool HasActiveVariableStations => VariableDraft && VariableStations is { Count: >= 1 };

    // Modify Range controls (Phase 3 S2, single open chain only)
    public bool ModifyRange { get; init; } = false;
    public double RangeStart { get; init; } = 0.0;
    public double RangeEnd { get; init; } = 1.0;

    /// <summary>Sanitized start ratio in [0.0, 0.98] when ModifyRange is enabled, else 0.0.</summary>
    public double EffectiveRangeStart =>
        ModifyRange && double.IsFinite(RangeStart)
            ? System.Math.Clamp(RangeStart, 0.0, 0.98)
            : 0.0;

    /// <summary>Sanitized end ratio in [EffectiveRangeStart + 0.02, 1.0] when ModifyRange is enabled, else 1.0.</summary>
    public double EffectiveRangeEnd =>
        ModifyRange && double.IsFinite(RangeEnd)
            ? System.Math.Clamp(RangeEnd, EffectiveRangeStart + 0.02, 1.0)
            : 1.0;

    // Per-chain flip overrides for batch disjoint chains (Phase 3 S1):
    // flips Angle side in Draft mode, or Direction in Normal mode.
    public IReadOnlyList<int>? FlippedChainIndices { get; init; }

    /// <summary>Returns true when the given disjoint chain index has its per-chain flip override enabled.</summary>
    public bool IsChainFlipped(int chainIndex)
    {
        if (FlippedChainIndices is null || FlippedChainIndices.Count == 0)
            return false;
        for (int i = 0; i < FlippedChainIndices.Count; i++)
        {
            if (FlippedChainIndices[i] == chainIndex)
                return true;
        }
        return false;
    }

    /// <summary>Returns the sanitized flange length clamped to >= 1e-4.</summary>
    public double EffectiveLength =>
        double.IsFinite(Length) ? System.Math.Max(1e-4, Length) : 10.0;

    /// <summary>
    /// Maximum allowed absolute draft angle in degrees:
    /// 180 in Normal mode, 90 in Draft + VectorTilt, 89 in Draft + TrueMoldDraft (avoids tan(90°) cone singularity).
    /// </summary>
    public double MaxAngleDegrees =>
        Type == DraftType.Normal
            ? 180.0
            : (AngleMode == DraftAngleMode.VectorTilt ? 90.0 : 89.0);

    /// <summary>
    /// Returns the sanitized draft angle in degrees clamped to [-MaxAngleDegrees, MaxAngleDegrees].
    /// </summary>
    public double EffectiveAngleDegrees
    {
        get
        {
            double raw = double.IsFinite(AngleDegrees) ? AngleDegrees : 0.0;
            double limit = MaxAngleDegrees;
            return System.Math.Clamp(raw, -limit, limit);
        }
    }

    /// <summary>Returns the sanitized U degree clamped to [1, 9].</summary>
    public int EffectiveUDegree => System.Math.Clamp(UDegree, 1, 9);

    /// <summary>Returns the sanitized exact target U spans clamped to [1, MaxExplicitSpans].</summary>
    public int EffectiveUSpans => System.Math.Clamp(_uSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);

    /// <summary>Backward-compatible alias for <see cref="EffectiveUSpans"/>.</summary>
    public int EffectiveMaxSpans => EffectiveUSpans;
}

/// <summary>
/// Exact non-rational NURBS curve representation preserving the original degree, full clamped
/// normalized knot vector on [0, 1], and control points for machine-zero G0 base locking.
/// </summary>
public sealed class DraftExactCurve
{
    public required int Degree { get; init; }
    public required double[] Knots { get; init; }
    public required Vec3[] ControlPoints { get; init; }
    public bool IsPeriodicClosed { get; init; }
}

/// <summary>
/// Input description for one continuous curve/edge sub-chain to draft.
/// </summary>
public sealed class DraftSubChainInput
{
    public required EdgeSample[] Samples { get; init; }
    public ExactBoundaryCurve? ExactCurve { get; init; }
    public DraftExactCurve? ExactDraftCurve { get; init; }
    public IReadOnlyList<DraftSubChainInput>? AtomicSegments { get; init; }
    public double[]? SegmentBreakFractions { get; init; }
    public bool IsClosedLoop { get; init; }
    /// <summary>
    /// True when a closed loop is curvature-continuous (C2/G2) across its seam (e.g. circles or periodic splines).
    /// Set false for G0/G1-only closed curves so the solver preserves original seam continuity instead of distorting it.
    /// </summary>
    public bool IsC2ContinuousAtSeam { get; init; } = true;
    public bool HasSupportSurface { get; init; }
    public int ChainIndex { get; init; } = 0;
    public int SubChainIndex { get; init; }
    /// <summary>Global normalized arc-length start parameter in [0, 1] across the entire input chain.</summary>
    public double GlobalUStart { get; init; } = 0.0;
    /// <summary>Global normalized arc-length end parameter in [0, 1] across the entire input chain.</summary>
    public double GlobalUEnd { get; init; } = 1.0;
}

/// <summary>
/// One solved non-rational B-Spline draft surface patch with provenance and diagnostic metadata.
/// </summary>
public sealed class DraftPatchResult
{
    public required BSplineSurfaceData Surface { get; init; }
    public int ChainIndex { get; init; } = 0;
    public int SubChainIndex { get; init; }
    public int SegmentIndex { get; init; }
    public bool IsSecondSide { get; init; }
    public int CornerGroupIndex { get; init; }
    public double MaxBaseG0Error { get; init; }
    public bool HasSteepSlopeWarning { get; init; }
}

/// <summary>
/// Aggregated output of the Multi-Surface Draft solver across all input sub-chains.
/// </summary>
public sealed class DraftSolveResult
{
    public required IReadOnlyList<DraftPatchResult> Patches { get; init; }
    public double MaxBaseG0Error { get; init; }
    public bool HasSteepSlopeWarning { get; init; }
    public int MaxUDegree { get; init; }
    public int MaxUSpans { get; init; }
    public int MaxVDegree { get; init; }
    public int MaxVSpans { get; init; }
}
