using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Square;

/// <summary>
/// Per-edge continuity order for an Alias-style 4-sided Square surface.
/// </summary>
public enum SquareEdgeContinuity
{
    Free = 0,
    G0 = 1,
    G1 = 2,
    G2 = 3
}

/// <summary>
/// Immutable per-boundary settings for one side of a Square surface.
/// </summary>
public sealed record SquareEdgeSettings
{
    public SquareEdgeContinuity Continuity { get; init; } = SquareEdgeContinuity.G2;
    public bool Collinear { get; init; } = false;
    public bool Rebuild { get; init; } = false;
}

/// <summary>
/// Interior blending method for constructing the Square initial surface net.
/// </summary>
public enum SquareBlendType
{
    Linear = 0,
    Cubic = 1
}

/// <summary>
/// Immutable parameter record for the Alias-style Square surface solver (Phase 1).
/// Boundary index convention:
///   0 -> Edge1 (South, v = 0, u: 0 -> 1)
///   1 -> Edge2 (East,  u = 1, v: 0 -> 1)
///   2 -> Edge3 (North, v = 1, u: 0 -> 1)
///   3 -> Edge4 (West,  u = 0, v: 0 -> 1)
/// </summary>
public sealed record SquareParameters
{
    public SquareEdgeSettings Edge1 { get; init; } = new();
    public SquareEdgeSettings Edge2 { get; init; } = new();
    public SquareEdgeSettings Edge3 { get; init; } = new();
    public SquareEdgeSettings Edge4 { get; init; } = new();

    /// <summary>Alias 1-3 Boundary Blend weight in [0.0, 1.0] (0.50 = symmetric).</summary>
    public double Blend13 { get; init; } = 0.50;

    /// <summary>Alias 2-4 Boundary Blend weight in [0.0, 1.0] (0.50 = symmetric).</summary>
    public double Blend24 { get; init; } = 0.50;

    /// <summary>Interior blending mode (Linear Coons-Gordon vs Cubic Coons-Hermite).</summary>
    public SquareBlendType BlendType { get; init; } = SquareBlendType.Linear;

    /// <summary>Influence of Edges 1 &amp; 3 on Cubic interior blending in [0.0, 1.0] (1.0 = full).</summary>
    public double Influence13 { get; init; } = 1.0;

    /// <summary>Influence of Edges 2 &amp; 4 on Cubic interior blending in [0.0, 1.0] (1.0 = full).</summary>
    public double Influence24 { get; init; } = 1.0;

    // Surface Structure / Explicit Control
    public bool ExplicitControl { get; init; } = false;
    public int UDegree { get; init; } = 5;
    public int USpans { get; init; } = 1;
    public int VDegree { get; init; } = 5;
    public int VSpans { get; init; } = 1;

    /// <summary>Maximum number of new spans inserted per axis during Auto refinement (0..20).</summary>
    public int MaxNewSpans { get; init; } = 10;

    /// <summary>When true, Auto refinement inserts knots at the midpoint of the worst knot span; when false, at the worst error location.</summary>
    public bool InsertAtMidpoint { get; init; } = true;

    /// <summary>Thin-plate fairing regularization weight in [0.0, 1.0].</summary>
    public double FairingWeight { get; init; } = 0.0;

    /// <summary>Diagnostic continuity check mode for viewport comb display.</summary>
    public AlignContinuityCheckType ContinuityCheck { get; init; } = AlignContinuityCheckType.ToolDefined;

    /// <summary>Returns the edge settings for 0-based edge index (0=Edge1..3=Edge4).</summary>
    public SquareEdgeSettings GetEdge(int index) => index switch
    {
        0 => Edge1,
        1 => Edge2,
        2 => Edge3,
        3 => Edge4,
        _ => throw new ArgumentOutOfRangeException(nameof(index), index, "Edge index must be in [0, 3].")
    };

    /// <summary>Returns a copy of this record with the specified 0-based edge (0=Edge1..3=Edge4) replaced.</summary>
    public SquareParameters WithEdge(int index, SquareEdgeSettings settings)
    {
        ArgumentNullException.ThrowIfNull(settings);
        return index switch
        {
            0 => this with { Edge1 = settings },
            1 => this with { Edge2 = settings },
            2 => this with { Edge3 = settings },
            3 => this with { Edge4 = settings },
            _ => throw new ArgumentOutOfRangeException(nameof(index), index, "Edge index must be in [0, 3].")
        };
    }

    /// <summary>
    /// Resolves effective continuity for an edge given whether it has an underlying support surface.
    /// G1/G2 automatically downgrade to G0 when no support surface is available; Free remains Free.
    /// </summary>
    public static SquareEdgeContinuity ResolveEffectiveContinuity(SquareEdgeContinuity requested, bool hasSurface)
    {
        if (requested == SquareEdgeContinuity.Free)
            return SquareEdgeContinuity.Free;
        if (!hasSurface && requested > SquareEdgeContinuity.G0)
            return SquareEdgeContinuity.G0;
        return requested;
    }

    /// <summary>
    /// Computes the minimum U degree required to satisfy Edge4 (u=0) and Edge2 (u=1) continuities.
    /// </summary>
    public int MinimumUDegree(bool edge4HasSurf, bool edge2HasSurf)
    {
        int spans = ExplicitControl ? System.Math.Clamp(USpans, 1, 32) : 1;
        return ComputeMinimumDegree(Edge4.Continuity, edge4HasSurf, Edge2.Continuity, edge2HasSurf, spans);
    }

    /// <summary>
    /// Computes the minimum V degree required to satisfy Edge1 (v=0) and Edge3 (v=1) continuities.
    /// </summary>
    public int MinimumVDegree(bool edge1HasSurf, bool edge3HasSurf)
    {
        int spans = ExplicitControl ? System.Math.Clamp(VSpans, 1, 32) : 1;
        return ComputeMinimumDegree(Edge1.Continuity, edge1HasSurf, Edge3.Continuity, edge3HasSurf, spans);
    }

    private static int ComputeMinimumDegree(
        SquareEdgeContinuity startReq,
        bool startHasSurf,
        SquareEdgeContinuity endReq,
        bool endHasSurf,
        int spans)
    {
        var cStart = ResolveEffectiveContinuity(startReq, startHasSurf);
        var cEnd = ResolveEffectiveContinuity(endReq, endHasSurf);

        int rowsStart = RequiredRows(cStart);
        int rowsEnd = RequiredRows(cEnd);
        int minControlPoints = rowsStart + rowsEnd;

        int maxOrder = System.Math.Max(ContinuityOrderValue(cStart), ContinuityOrderValue(cEnd));
        int minDegForOrder = spans > 1
            ? System.Math.Max(1, maxOrder + 1)
            : System.Math.Max(1, maxOrder);

        int minDeg = System.Math.Max(minDegForOrder, minControlPoints - spans);

        // When either opposing boundary is Free, ensure at least cubic degree so the free boundary
        // retains interior freedom and smoothly satisfies adjacent boundary conditions.
        if (cStart == SquareEdgeContinuity.Free || cEnd == SquareEdgeContinuity.Free)
            minDeg = System.Math.Max(minDeg, 3);

        return System.Math.Clamp(minDeg, 1, 9);
    }

    private static int RequiredRows(SquareEdgeContinuity c) => c switch
    {
        SquareEdgeContinuity.Free => 0,
        SquareEdgeContinuity.G0 => 1,
        SquareEdgeContinuity.G1 => 2,
        SquareEdgeContinuity.G2 => 3,
        _ => 1
    };

    private static int ContinuityOrderValue(SquareEdgeContinuity c) => c switch
    {
        SquareEdgeContinuity.Free => 0,
        SquareEdgeContinuity.G0 => 0,
        SquareEdgeContinuity.G1 => 1,
        SquareEdgeContinuity.G2 => 2,
        _ => 0
    };
}

/// <summary>
/// Four oriented boundary inputs for the Square solver.
/// Parameterization conventions:
///   Edge1 (South, v = 0): u runs 0 -> 1 (West to East)
///   Edge2 (East,  u = 1): v runs 0 -> 1 (South to North)
///   Edge3 (North, v = 1): u runs 0 -> 1 (West to East)
///   Edge4 (West,  u = 0): v runs 0 -> 1 (South to North)
/// </summary>
public sealed class SquareBoundaryInput
{
    public required EdgeBoundaryInput Edge1 { get; init; }
    public required EdgeBoundaryInput Edge2 { get; init; }
    public required EdgeBoundaryInput Edge3 { get; init; }
    public required EdgeBoundaryInput Edge4 { get; init; }

    /// <summary>Returns the boundary input for 0-based edge index (0=Edge1..3=Edge4).</summary>
    public EdgeBoundaryInput GetEdge(int index) => index switch
    {
        0 => Edge1,
        1 => Edge2,
        2 => Edge3,
        3 => Edge4,
        _ => throw new ArgumentOutOfRangeException(nameof(index), index, "Edge index must be in [0, 3].")
    };
}

/// <summary>
/// Output of <see cref="SquareSolver.Solve"/>.
/// </summary>
public sealed class SquareSolveResult
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public BSplineSurfaceData? Surface { get; init; }
    public int EffectiveUDegree { get; init; }
    public int EffectiveUSpans { get; init; }
    public int EffectiveVDegree { get; init; }
    public int EffectiveVSpans { get; init; }
    public BoundaryContinuityMetrics Edge1Metrics { get; init; } = new();
    public BoundaryContinuityMetrics Edge2Metrics { get; init; } = new();
    public BoundaryContinuityMetrics Edge3Metrics { get; init; } = new();
    public BoundaryContinuityMetrics Edge4Metrics { get; init; } = new();
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();

    /// <summary>Returns the continuity metrics for 0-based edge index (0=Edge1..3=Edge4).</summary>
    public BoundaryContinuityMetrics GetEdgeMetrics(int index) => index switch
    {
        0 => Edge1Metrics,
        1 => Edge2Metrics,
        2 => Edge3Metrics,
        3 => Edge4Metrics,
        _ => throw new ArgumentOutOfRangeException(nameof(index), index, "Edge index must be in [0, 3].")
    };
}
