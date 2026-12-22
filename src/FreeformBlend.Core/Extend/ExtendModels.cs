using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Extend;

/// <summary>
/// Measurement unit mode for Alias 2026 Extend -> Along Edge.
/// </summary>
public enum ExtendMeasurementMode
{
    /// <summary>Signed extension/shrink amount specified in model-space arc-length units.</summary>
    Distance = 0,

    /// <summary>Signed extension/shrink amount specified as a percentage of each side edge's arc length.</summary>
    Percentage = 1
}

/// <summary>
/// Active viewport manipulator handle driving interactive Extend -> Along Edge adjustments.
/// </summary>
public enum ExtendActiveHandle
{
    /// <summary>Middle handle moves both start and end sides proportionally.</summary>
    Middle = 0,

    /// <summary>Start handle (u = 0) pivots/adjusts the start side edge.</summary>
    Start = 1,

    /// <summary>End handle (u = 1) pivots/adjusts the end side edge.</summary>
    End = 2
}

/// <summary>
/// Immutable parameter record for Alias 2026 Surface Extend (Along Edge, In-Place).
/// </summary>
public sealed record ExtendParameters
{
    /// <summary>Default zero-extension parameters.</summary>
    public static readonly ExtendParameters Default = new();

    public ExtendMeasurementMode Measurement { get; init; } = ExtendMeasurementMode.Distance;

    /// <summary>Signed target arc-length delta along the start side edge (u = 0). Positive extends, negative shrinks.</summary>
    public double StartDistance { get; init; } = 0.0;

    /// <summary>Signed target arc-length delta along the end side edge (u = 1). Positive extends, negative shrinks.</summary>
    public double EndDistance { get; init; } = 0.0;

    /// <summary>Signed target percentage delta along the start side edge (u = 0), e.g., 50.0 = +50%, -25.0 = -25%.</summary>
    public double StartPercentage { get; init; } = 0.0;

    /// <summary>Signed target percentage delta along the end side edge (u = 1), e.g., 50.0 = +50%, -25.0 = -25%.</summary>
    public double EndPercentage { get; init; } = 0.0;

    /// <summary>When true, automatically chain-selects tangent-continuous adjacent surface boundaries.</summary>
    public bool ChainSelect { get; init; } = false;

    /// <summary>When true, evaluates G0/G1/G2 continuity across shared side seams of multi-surface extends.</summary>
    public bool InterContinuityCheck { get; init; } = false;

    /// <summary>Currently active manipulator handle (used to resolve sign priority when start/end signs conflict).</summary>
    public ExtendActiveHandle ActiveHandle { get; init; } = ExtendActiveHandle.Middle;

    /// <summary>
    /// Tolerance-aware value equality comparison for dirty-checking interactive UI updates.
    /// </summary>
    public bool NearlyEquals(ExtendParameters? other, double tolerance = 1e-9)
    {
        if (other is null)
            return false;
        if (ReferenceEquals(this, other))
            return true;

        return Measurement == other.Measurement
            && ChainSelect == other.ChainSelect
            && InterContinuityCheck == other.InterContinuityCheck
            && ActiveHandle == other.ActiveHandle
            && System.Math.Abs(StartDistance - other.StartDistance) <= tolerance
            && System.Math.Abs(EndDistance - other.EndDistance) <= tolerance
            && System.Math.Abs(StartPercentage - other.StartPercentage) <= tolerance
            && System.Math.Abs(EndPercentage - other.EndPercentage) <= tolerance;
    }
}

/// <summary>
/// Summary arc-length and applied extension metrics for one solved surface.
/// </summary>
public sealed record ExtendSurfaceMetrics
{
    public double StartSideArcLength { get; init; }
    public double EndSideArcLength { get; init; }
    public double AppliedStartDistance { get; init; }
    public double AppliedEndDistance { get; init; }
    public double AppliedStartPercentage { get; init; }
    public double AppliedEndPercentage { get; init; }
    public bool IsProportional { get; init; }
}

/// <summary>
/// Output of <see cref="ExtendAlongEdgeSolver.Solve"/> for a single B-Spline / NURBS surface.
/// </summary>
public sealed class ExtendSurfaceResult
{
    public BSplineSurfaceData? Surface { get; init; }
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;

    public double StartSideArcLength { get; init; }
    public double EndSideArcLength { get; init; }
    public double AppliedStartDistance { get; init; }
    public double AppliedEndDistance { get; init; }
    public double AppliedStartPercentage { get; init; }
    public double AppliedEndPercentage { get; init; }
    public bool IsProportional { get; init; }

    /// <summary>Structured metrics projection of the applied extension values.</summary>
    public ExtendSurfaceMetrics Metrics => new()
    {
        StartSideArcLength = StartSideArcLength,
        EndSideArcLength = EndSideArcLength,
        AppliedStartDistance = AppliedStartDistance,
        AppliedEndDistance = AppliedEndDistance,
        AppliedStartPercentage = AppliedStartPercentage,
        AppliedEndPercentage = AppliedEndPercentage,
        IsProportional = IsProportional
    };

    public static ExtendSurfaceResult Failure(string errorMessage) => new()
    {
        Surface = null,
        Success = false,
        ErrorMessage = errorMessage ?? "Extend solve failed."
    };
}

/// <summary>
/// Inter-surface seam continuity evaluation between two adjacent extended surfaces.
/// </summary>
public sealed record ExtendSeamContinuityResult
{
    public int FirstSurfaceIndex { get; init; }
    public int SecondSurfaceIndex { get; init; }
    public BoundaryContinuityMetrics Metrics { get; init; } = new();
    public bool PassedG0 { get; init; }
    public bool PassedG1 { get; init; }
    public bool PassedG2 { get; init; }
    public bool PassedOverall { get; init; }
    public Vec3 SeamMidpoint { get; init; }
}
