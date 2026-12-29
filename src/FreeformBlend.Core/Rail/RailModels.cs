using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Rail;

/// <summary>
/// Per-boundary geometric continuity order for an Alias-style Rail surface.
/// </summary>
public enum RailEdgeContinuity
{
    Free = 0,
    G0 = 1,
    G1 = 2,
    G2 = 3
}

/// <summary>
/// Sweep orientation mode for Mono-Rail (RailCount == 1).
/// Phase 1 implements Natural (RMF) and Parallel; Phase 2/3 extend with View and Spine.
/// </summary>
public enum MonoRailSweepMode
{
    Natural = 0,
    Parallel = 1
}

/// <summary>
/// Sweep parameterization mode for Bi-Rail (RailCount == 2) when at least one rail is rebuilt.
/// </summary>
public enum BiRailSweepMode
{
    Proportional = 0
}

/// <summary>
/// Cross-rail generation curve transformation mode for Bi-Rail (RailCount == 2).
/// Phase 1 implements Scale (uniform proportional) and NonPropScale (chord-axis scaling).
/// </summary>
public enum BiRailTransformControl
{
    Scale = 0,
    NonPropScale = 1
}

/// <summary>
/// Fixed curve selection for Mono-Rail when generation and rail curves do not physically touch.
/// </summary>
public enum RailFixedCurve
{
    Rail = 0,
    Gen = 1
}

/// <summary>
/// Sweep pivot mode for Mono-Rail attachment (Phase 1 supports Closest).
/// </summary>
public enum RailSweepPivotMode
{
    Closest = 0
}

/// <summary>
/// Immutable per-boundary settings for one active boundary slot of a Rail surface.
/// Slot indices:
///   0 -> Gen 1  (West,  u = 0, v: 0 -> 1)
///   1 -> Gen 2  (East,  u = 1, v: 0 -> 1) [active when GenerationCount == 2]
///   2 -> Rail 1 (South, v = 0, u: 0 -> 1)
///   3 -> Rail 2 (North, v = 1, u: 0 -> 1) [active when RailCount == 2]
/// </summary>
public sealed record RailEdgeSettings
{
    public RailEdgeContinuity Continuity { get; init; } = RailEdgeContinuity.G0;
    public bool Collinear { get; init; } = false;
    public bool Rebuild { get; init; } = false;
}

/// <summary>
/// Immutable parameter record for the Alias-style Rail surface solver (Phase 1).
/// Parameterization convention:
///   U runs along the Rail direction (0 -> 1, from Gen 1 toward Gen 2 / rail end).
///   V runs along the Generation direction (0 -> 1, from Rail 1 toward Rail 2 / gen end).
/// </summary>
public sealed record RailParameters
{
    public const int MaxGenerationCount = 32;
    public const double MinCurveSegmentGap = 0.02;

    /// <summary>Number of generation curves (1, 2, or 2+ up to 32).</summary>
    public int GenerationCount { get; init; } = 1;

    /// <summary>Number of rail curves (1 = Mono-Rail, 2 = Bi-Rail).</summary>
    public int RailCount { get; init; } = 2;

    /// <summary>When true in 2+ multi-gen mode, reparameterize interior generation curves by uniform arc-length.</summary>
    public bool RebuildInteriorGens { get; init; } = false;

    /// <summary>When true in 1-Gen mode, restrict Rail (and Mono-Rail Gen 1) to partial [Start..End] arc-length ranges.</summary>
    public bool CurveSegments { get; init; } = false;

    public double Rail1RangeStart { get; init; } = 0.0;
    public double Rail1RangeEnd { get; init; } = 1.0;
    public double Rail2RangeStart { get; init; } = 0.0;
    public double Rail2RangeEnd { get; init; } = 1.0;
    public double Gen1RangeStart { get; init; } = 0.0;
    public double Gen1RangeEnd { get; init; } = 1.0;

    // Per-boundary continuity, collinear, and rebuild settings
    public RailEdgeSettings Gen1 { get; init; } = new() { Continuity = RailEdgeContinuity.G2 };
    public RailEdgeSettings Gen2 { get; init; } = new() { Continuity = RailEdgeContinuity.G2 };
    public RailEdgeSettings Rail1 { get; init; } = new() { Continuity = RailEdgeContinuity.G2 };
    public RailEdgeSettings Rail2 { get; init; } = new() { Continuity = RailEdgeContinuity.G2 };

    // Mono-Rail settings (RailCount == 1)
    public MonoRailSweepMode MonoSweepMode { get; init; } = MonoRailSweepMode.Natural;
    public RailSweepPivotMode SweepPivot { get; init; } = RailSweepPivotMode.Closest;
    public RailFixedCurve FixedCurve { get; init; } = RailFixedCurve.Rail;

    /// <summary>Total rotation in degrees applied along the rail for 1-Gen Mono-Rail (default 0).</summary>
    public double RotateXformDeg { get; init; } = 0.0;

    /// <summary>End scale factor applied along the rail for 1-Gen Mono-Rail (default 1.0).</summary>
    public double ScaleXform { get; init; } = 1.0;

    // Bi-Rail settings (RailCount == 2)
    public BiRailSweepMode BiSweepMode { get; init; } = BiRailSweepMode.Proportional;
    public BiRailTransformControl TransformControl { get; init; } = BiRailTransformControl.Scale;

    // 2-Gen Blend Control
    /// <summary>
    /// Alias Gen. Blend Value in [0.0, 1.0] (0.5 = equal midpoint blend, toward 1 = stronger Gen 1, toward 0 = stronger Gen 2).
    /// </summary>
    public double GenBlendValue { get; init; } = 0.50;

    // Surface Structure & Auto Continuity Options
    public bool ExplicitControl { get; init; } = false;
    public int UDegree { get; init; } = 5;
    public int USpans { get; init; } = 1;
    public int VDegree { get; init; } = 5;
    public int VSpans { get; init; } = 1;

    /// <summary>Maximum new spans inserted per axis during Auto refinement (0..20).</summary>
    public int MaxNewSpans { get; init; } = 10;

    /// <summary>When true, Auto refinement inserts knots at the midpoint of the worst span.</summary>
    public bool InsertAtMidpoint { get; init; } = true;

    /// <summary>Optional thin-plate fairing weight in [0.0, 1.0].</summary>
    public double FairingWeight { get; init; } = 0.0;

    /// <summary>Diagnostic continuity check mode for viewport comb display.</summary>
    public AlignContinuityCheckType ContinuityCheck { get; init; } = AlignContinuityCheckType.ToolDefined;

    public int EffectiveGenerationCount => System.Math.Clamp(GenerationCount, 1, MaxGenerationCount);
    public int EffectiveRailCount => System.Math.Clamp(RailCount, 1, 2);
    public bool IsMonoRail => EffectiveRailCount == 1;
    public bool IsBiRail => EffectiveRailCount == 2;
    public bool HasGen2 => EffectiveGenerationCount >= 2;
    public bool HasMultiGen => EffectiveGenerationCount >= 3;
    public bool HasRail2 => EffectiveRailCount >= 2;
    public bool HasEffectiveCurveSegments => CurveSegments && !HasGen2;

    public double EffectiveRail1RangeStart => HasEffectiveCurveSegments ? ClampStart(Rail1RangeStart) : 0.0;
    public double EffectiveRail1RangeEnd => HasEffectiveCurveSegments ? ClampEnd(Rail1RangeStart, Rail1RangeEnd) : 1.0;
    public double EffectiveRail2RangeStart => (HasEffectiveCurveSegments && IsBiRail) ? ClampStart(Rail2RangeStart) : 0.0;
    public double EffectiveRail2RangeEnd => (HasEffectiveCurveSegments && IsBiRail) ? ClampEnd(Rail2RangeStart, Rail2RangeEnd) : 1.0;
    public double EffectiveGen1RangeStart => (HasEffectiveCurveSegments && IsMonoRail) ? ClampStart(Gen1RangeStart) : 0.0;
    public double EffectiveGen1RangeEnd => (HasEffectiveCurveSegments && IsMonoRail) ? ClampEnd(Gen1RangeStart, Gen1RangeEnd) : 1.0;

    private static double ClampStart(double s) =>
        double.IsFinite(s) ? System.Math.Clamp(s, 0.0, 1.0 - MinCurveSegmentGap) : 0.0;

    private static double ClampEnd(double s, double e)
    {
        double start = ClampStart(s);
        return double.IsFinite(e) ? System.Math.Clamp(e, start + MinCurveSegmentGap, 1.0) : 1.0;
    }

    /// <summary>Returns whether the 0-based boundary slot (0=Gen1, 1=Gen2, 2=Rail1, 3=Rail2) is active.</summary>
    public bool IsBoundaryActive(int slotIndex) => slotIndex switch
    {
        0 => true,
        1 => HasGen2,
        2 => true,
        3 => HasRail2,
        _ => throw new ArgumentOutOfRangeException(nameof(slotIndex), slotIndex, "Boundary slot must be in [0, 3].")
    };

    /// <summary>Returns the boundary settings for 0-based slot (0=Gen1, 1=Gen2, 2=Rail1, 3=Rail2).</summary>
    public RailEdgeSettings GetBoundary(int slotIndex) => slotIndex switch
    {
        0 => Gen1,
        1 => Gen2,
        2 => Rail1,
        3 => Rail2,
        _ => throw new ArgumentOutOfRangeException(nameof(slotIndex), slotIndex, "Boundary slot must be in [0, 3].")
    };

    /// <summary>Returns a copy with the specified 0-based slot replaced.</summary>
    public RailParameters WithBoundary(int slotIndex, RailEdgeSettings settings)
    {
        ArgumentNullException.ThrowIfNull(settings);
        return slotIndex switch
        {
            0 => this with { Gen1 = settings },
            1 => this with { Gen2 = settings },
            2 => this with { Rail1 = settings },
            3 => this with { Rail2 = settings },
            _ => throw new ArgumentOutOfRangeException(nameof(slotIndex), slotIndex, "Boundary slot must be in [0, 3].")
        };
    }

    /// <summary>
    /// Resolves effective continuity for a boundary slot given active state and support surface availability.
    /// Inactive boundaries resolve to Free; G1/G2 downgrade to G0 without a support surface.
    /// </summary>
    public static RailEdgeContinuity ResolveEffectiveContinuity(
        RailEdgeContinuity requested,
        bool isActive,
        bool hasSurface)
    {
        if (!isActive || requested == RailEdgeContinuity.Free)
            return RailEdgeContinuity.Free;
        if (!hasSurface && requested > RailEdgeContinuity.G0)
            return RailEdgeContinuity.G0;
        return requested;
    }

    /// <summary>
    /// Computes the minimum U degree (along Rail) required to satisfy Gen 1 (u=0) and Gen 2 (u=1) continuities.
    /// </summary>
    public int MinimumUDegree(bool gen1HasSurf, bool gen2HasSurf)
    {
        int spans = ExplicitControl ? System.Math.Clamp(USpans, 1, 32) : 1;
        var cStart = ResolveEffectiveContinuity(Gen1.Continuity, isActive: true, gen1HasSurf);
        var cEnd = ResolveEffectiveContinuity(Gen2.Continuity, isActive: HasGen2, gen2HasSurf);
        return ComputeMinimumDegree(cStart, cEnd, spans);
    }

    /// <summary>
    /// Computes the minimum V degree (along Generation) required to satisfy Rail 1 (v=0) and Rail 2 (v=1) continuities.
    /// </summary>
    public int MinimumVDegree(bool rail1HasSurf, bool rail2HasSurf)
    {
        int spans = ExplicitControl ? System.Math.Clamp(VSpans, 1, 32) : 1;
        var cStart = ResolveEffectiveContinuity(Rail1.Continuity, isActive: true, rail1HasSurf);
        var cEnd = ResolveEffectiveContinuity(Rail2.Continuity, isActive: HasRail2, rail2HasSurf);
        return ComputeMinimumDegree(cStart, cEnd, spans);
    }

    private static int ComputeMinimumDegree(
        RailEdgeContinuity cStart,
        RailEdgeContinuity cEnd,
        int spans)
    {
        int rowsStart = RequiredRows(cStart);
        int rowsEnd = RequiredRows(cEnd);
        int minControlPoints = rowsStart + rowsEnd;

        int maxOrder = System.Math.Max(ContinuityOrderValue(cStart), ContinuityOrderValue(cEnd));
        int minDegForOrder = spans > 1
            ? System.Math.Max(1, maxOrder + 1)
            : System.Math.Max(1, maxOrder);

        // If one side is Free and the other requests G1/G2, guarantee at least 1 extra free row beyond the constrained rows.
        if (cStart == RailEdgeContinuity.Free && rowsEnd >= 2)
            minControlPoints = System.Math.Max(minControlPoints, rowsEnd + 1);
        else if (cEnd == RailEdgeContinuity.Free && rowsStart >= 2)
            minControlPoints = System.Math.Max(minControlPoints, rowsStart + 1);

        int minDeg = System.Math.Max(minDegForOrder, minControlPoints - spans);
        return System.Math.Clamp(minDeg, 1, 9);
    }

    private static int RequiredRows(RailEdgeContinuity c) => c switch
    {
        RailEdgeContinuity.Free => 0,
        RailEdgeContinuity.G0 => 1,
        RailEdgeContinuity.G1 => 2,
        RailEdgeContinuity.G2 => 3,
        _ => 1
    };

    private static int ContinuityOrderValue(RailEdgeContinuity c) => c switch
    {
        RailEdgeContinuity.Free => 0,
        RailEdgeContinuity.G0 => 0,
        RailEdgeContinuity.G1 => 1,
        RailEdgeContinuity.G2 => 2,
        _ => 0
    };
}

/// <summary>
/// Oriented boundary inputs for the Rail surface solver.
/// Parameterization conventions:
///   Gen1  (West,  u = 0): v runs 0 -> 1 (from Rail 1 toward Rail 2 / free end)
///   Gen2  (East,  u = 1): v runs 0 -> 1 (null for 1-Gen mode)
///   Rail1 (South, v = 0): u runs 0 -> 1 (from Gen 1 toward Gen 2 / free end)
///   Rail2 (North, v = 1): u runs 0 -> 1 (null for Mono-Rail mode)
/// </summary>
public sealed class RailBoundaryInput
{
    public required EdgeBoundaryInput Gen1 { get; init; }
    public EdgeBoundaryInput? Gen2 { get; init; }
    public required EdgeBoundaryInput Rail1 { get; init; }
    public EdgeBoundaryInput? Rail2 { get; init; }

    /// <summary>
    /// For Mono-Rail: normalized V attachment fraction along Gen 1 where Rail 1 connects (default 0.0).
    /// Values within 0.02 of 0.0 treat Rail 1 as the exact v=0 surface boundary.
    /// </summary>
    public double MonoGen1AttachV { get; init; } = 0.0;

    /// <summary>
    /// For Mono-Rail: normalized U attachment fraction along Rail 1 where Gen 1 connects (default 0.0).
    /// </summary>
    public double MonoRail1AttachU { get; init; } = 0.0;

    /// <summary>
    /// For 2-Gen / Multi-Gen Mono-Rail: normalized V attachment fraction along Gen 2 (end gen) where Rail 1 connects (default 0.0).
    /// </summary>
    public double MonoGen2AttachV { get; init; } = 0.0;

    /// <summary>Interior generation curves strictly between Gen 1 (u = 0) and Gen 2 (u = 1) for 2+ multi-gen mode.</summary>
    public IReadOnlyList<EdgeBoundaryInput> InteriorGens { get; init; } = Array.Empty<EdgeBoundaryInput>();

    /// <summary>Strictly increasing canonical U parameters in (0, 1) corresponding to <see cref="InteriorGens"/>.</summary>
    public IReadOnlyList<double> InteriorGenU { get; init; } = Array.Empty<double>();

    /// <summary>Optional per-interior-gen normalized V attachment fraction along Rail 1 in Mono-Rail mode.</summary>
    public IReadOnlyList<double> InteriorGenMonoAttachV { get; init; } = Array.Empty<double>();

    /// <summary>Optional physical Rail 1 normalized length fractions for skewed Bi-Rail parameter synchronization.</summary>
    public IReadOnlyList<double> InteriorGenRail1U { get; init; } = Array.Empty<double>();

    /// <summary>Optional physical Rail 2 normalized length fractions for skewed Bi-Rail parameter synchronization.</summary>
    public IReadOnlyList<double> InteriorGenRail2U { get; init; } = Array.Empty<double>();

    /// <summary>True when Curve Segments trimmed the start of the rail(s), detaching Gen 1 from the original boundary.</summary>
    public bool Gen1DetachedByRange { get; init; } = false;

    /// <summary>True when Mono-Rail Curve Segments trimmed Gen 1 away from its original Rail 1 attachment.</summary>
    public bool Rail1DetachedByRange { get; init; } = false;

    /// <summary>Original full-Gen 1 attachment point on Rail 1 so trimming Gen 1 keeps the strip at its exact offset.</summary>
    public Vec3? MonoCustomGen1Pivot { get; init; } = null;

    /// <summary>Returns the boundary input for 0-based slot (0=Gen1, 1=Gen2, 2=Rail1, 3=Rail2).</summary>
    public EdgeBoundaryInput? GetBoundary(int slotIndex) => slotIndex switch
    {
        0 => Gen1,
        1 => Gen2,
        2 => Rail1,
        3 => Rail2,
        _ => throw new ArgumentOutOfRangeException(nameof(slotIndex), slotIndex, "Boundary slot must be in [0, 3].")
    };
}

/// <summary>
/// Output of <see cref="RailSolver.Solve"/>.
/// </summary>
public sealed class RailSolveResult
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public BSplineSurfaceData? Surface { get; init; }
    public int EffectiveUDegree { get; init; }
    public int EffectiveUSpans { get; init; }
    public int EffectiveVDegree { get; init; }
    public int EffectiveVSpans { get; init; }
    public BoundaryContinuityMetrics Gen1Metrics { get; init; } = new();
    public BoundaryContinuityMetrics Gen2Metrics { get; init; } = new();
    public BoundaryContinuityMetrics Rail1Metrics { get; init; } = new();
    public BoundaryContinuityMetrics Rail2Metrics { get; init; } = new();

    /// <summary>
    /// Actual effective continuities enforced by the solver per slot (0=Gen1, 1=Gen2, 2=Rail1, 3=Rail2),
    /// reflecting automatic downgrades for curve-only, shifted, or interior-attached Mono-Rail boundaries.
    /// </summary>
    public RailEdgeContinuity[] EffectiveContinuities { get; init; } =
    [
        RailEdgeContinuity.Free,
        RailEdgeContinuity.Free,
        RailEdgeContinuity.Free,
        RailEdgeContinuity.Free
    ];

    public double MaxInteriorGenError { get; init; } = 0.0;
    public IReadOnlyList<double> InteriorGenErrors { get; init; } = Array.Empty<double>();

    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();

    /// <summary>Returns the continuity metrics for 0-based slot (0=Gen1, 1=Gen2, 2=Rail1, 3=Rail2).</summary>
    public BoundaryContinuityMetrics GetBoundaryMetrics(int slotIndex) => slotIndex switch
    {
        0 => Gen1Metrics,
        1 => Gen2Metrics,
        2 => Rail1Metrics,
        3 => Rail2Metrics,
        _ => throw new ArgumentOutOfRangeException(nameof(slotIndex), slotIndex, "Boundary slot must be in [0, 3].")
    };
}
