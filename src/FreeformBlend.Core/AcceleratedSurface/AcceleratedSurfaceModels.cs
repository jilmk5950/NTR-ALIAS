using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.AcceleratedSurface;

public enum AcceleratedTrimType
{
    Off = 0,
    CurvesOnSurface = 1,
    Automatic = 2
}

public enum AcceleratedFlowMode
{
    Default = 0,
    EdgeAlign = 1,
    Perpendicular = 2
}

/// <summary>
/// Immutable parameter record for the Alias 2026.1 Accelerated Surface math kernel.
/// </summary>
public sealed record AcceleratedSurfaceParameters
{
    public double Length { get; init; } = 10.0;
    public double NormalDistance { get; init; } = 5.0;
    public ContinuityOrder Continuity { get; init; } = ContinuityOrder.G2; // G1, G2, G3
    public double FormFactor { get; init; } = 1.0; // [0.1 .. 2.0]
    public bool ExplicitControl { get; init; } = false;
    public int UDegree { get; init; } = 5; // [1 .. 9]
    public int USpans { get; init; } = 1; // [1 .. 32]
    public int VDegree { get; init; } = 3; // [MinimumVDegree .. 9]
    public int VSpans { get; init; } = 1; // [1 .. 16]
    public BlendOutputType OutputType { get; init; } = BlendOutputType.SingleSurface;
    public bool BezierSurfaces { get; init; } = false;
    public AcceleratedFlowMode StartFlow { get; init; } = AcceleratedFlowMode.Default;
    public AcceleratedFlowMode EndFlow { get; init; } = AcceleratedFlowMode.Default;

    public int MinimumVDegree => Continuity switch
    {
        ContinuityOrder.G1 => 2,
        ContinuityOrder.G3 => 4,
        _ => 3
    };

    public double EffectiveFormFactor => System.Math.Clamp(FormFactor, 0.1, 2.0);
    public int EffectiveUDegree => System.Math.Clamp(UDegree, 1, 9);
    public int EffectiveUSpans => System.Math.Clamp(USpans, 1, 32);
    public int EffectiveVDegree => System.Math.Clamp(System.Math.Max(VDegree, MinimumVDegree), 2, 9);
    public int EffectiveVSpans => System.Math.Clamp(VSpans, 1, 16);
}

/// <summary>
/// Sampled segment input for one accelerated surface strip between an offset boundary on the parent surface
/// (v = 0) and a 1-to-1 matched input curve (v = 1 target offset by NormalDistance along SurfaceNormal).
/// </summary>
public sealed class AcceleratedSurfaceSegmentInput
{
    public int SegmentIndex { get; init; }

    /// <summary>v = 0 on parent surface; CrossTangent points from OffsetBoundary toward InputCurve.</summary>
    public required EdgeSample[] OffsetBoundarySamples { get; init; }

    /// <summary>1-to-1 matched with OffsetBoundarySamples; SurfaceNormal consistent.</summary>
    public required EdgeSample[] InputCurveSamples { get; init; }

    public bool IsClosedLoop { get; init; }
    public bool IsC2ContinuousAtSeam { get; init; }
    public Vec3? StartAlignedDirection { get; init; }
    public Vec3? EndAlignedDirection { get; init; }
    public bool HasSelfIntersection { get; init; }
    public double[]? SegmentBreakFractions { get; init; }
    public IReadOnlyList<AcceleratedSurfaceSegmentInput>? AtomicSegments { get; init; }
}

/// <summary>
/// Result for a single solved non-rational accelerated surface patch.
/// </summary>
public sealed class AcceleratedSurfacePatchResult
{
    /// <summary>Solved non-rational surface (Weights is guaranteed to be null).</summary>
    public required BSplineSurfaceData Surface { get; init; }

    public int SegmentIndex { get; init; }
    public required BoundaryContinuityMetrics OffsetContinuityMetrics { get; init; }
    public double MaxInputEdgeG0Error { get; init; }
    public bool HasSelfIntersectionWarning { get; init; }
}

/// <summary>
/// Combined solve result across all generated accelerated surface patches.
/// </summary>
public sealed class AcceleratedSurfaceSolveResult
{
    public required IReadOnlyList<AcceleratedSurfacePatchResult> Patches { get; init; }
    public required BoundaryContinuityMetrics WorstContinuityMetrics { get; init; }
    public double MaxInputEdgeG0Error { get; init; }
    public bool HasSelfIntersectionWarning { get; init; }
    public int MaxUDegree { get; init; }
    public int MaxUSpans { get; init; }
    public int MaxVDegree { get; init; }
    public int MaxVSpans { get; init; }
}
