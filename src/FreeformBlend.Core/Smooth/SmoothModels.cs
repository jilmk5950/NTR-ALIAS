using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Smooth;

/// <summary>
/// Scope controlling whether smoothing operates on entire curves/surfaces or only selected hull rows.
/// </summary>
public enum SmoothTargetScope
{
    WholeObject = 0,
    HullRows = 1
}

/// <summary>
/// Boundary continuity protection width when <see cref="SmoothParameters.FixedEdges"/> is enabled.
/// Maps directly to the number of locked boundary control-point rows/columns (G0 = 1, G1 = 2, G2 = 3).
/// </summary>
public enum SmoothBoundaryProtection
{
    G0 = 0,
    G1 = 1,
    G2 = 2
}

/// <summary>
/// Parametric direction identifying a hull row on a surface control net.
/// </summary>
public enum SmoothHullDirection
{
    U = 0,
    V = 1
}

/// <summary>
/// Reference to a single control-polygon hull row on a surface in the solver input list.
/// For <see cref="SmoothHullDirection.U"/>, <paramref name="RowIndex"/> is the fixed V index and points vary along U.
/// For <see cref="SmoothHullDirection.V"/>, <paramref name="RowIndex"/> is the fixed U index and points vary along V.
/// </summary>
public readonly record struct SmoothHullRowRef(int SurfaceIndex, SmoothHullDirection Direction, int RowIndex);

/// <summary>
/// Parameter model for Alias-style curvature-preserving NURBS smoothing.
/// </summary>
public sealed record SmoothParameters
{
    public const double MinSmoothingFactor = 0.01;
    public const double MaxSmoothingFactor = 1.0;
    public const double DefaultSmoothingFactor = 0.15;

    public const double MinUndo = 0.0;
    public const double MaxUndo = 1.0;
    public const double DefaultUndo = 1.0;

    public const double MinEdgeInfluence = 0.0;
    public const double MaxEdgeInfluence = 1.0;
    public const double DefaultEdgeInfluence = 0.0;

    public const int MinSteps = 0;
    public const int MaxSteps = 200;

    public static readonly SmoothParameters Default = new();

    public bool SmoothU { get; init; } = true;
    public bool SmoothV { get; init; } = true;
    public double SmoothingFactor { get; init; } = DefaultSmoothingFactor;
    public double Undo { get; init; } = DefaultUndo;
    public bool FixedEdges { get; init; } = true;
    public SmoothBoundaryProtection BoundaryProtection { get; init; } = SmoothBoundaryProtection.G0;
    public double EdgeInfluence { get; init; } = DefaultEdgeInfluence;
    public SmoothTargetScope TargetScope { get; init; } = SmoothTargetScope.WholeObject;
    public bool ProxyDisplay { get; init; } = true;
    public bool CheckDeviation { get; init; } = false;
    public bool KeepOriginals { get; init; } = false;

    public double EffectiveSmoothingFactor =>
        System.Math.Clamp(SmoothingFactor, MinSmoothingFactor, MaxSmoothingFactor);

    public double EffectiveUndo =>
        System.Math.Clamp(Undo, MinUndo, MaxUndo);

    public double EffectiveEdgeInfluence =>
        System.Math.Clamp(EdgeInfluence, MinEdgeInfluence, MaxEdgeInfluence);

    public int LockedBoundaryRows =>
        FixedEdges ? (int)BoundaryProtection + 1 : 0;
}

/// <summary>
/// Per-curve output from <see cref="SmoothSolver.Solve"/>.
/// </summary>
public sealed class SmoothCurveResult
{
    public required int CurveIndex { get; init; }
    public required BSplineCurveData Curve { get; init; }
    public required double MaxCvDisplacement { get; init; }
    public required double MaxCurveDeviation { get; init; }
    public required Vec3 MaxDeviationOriginalPoint { get; init; }
    public required Vec3 MaxDeviationMovedPoint { get; init; }
    public required bool WasModified { get; init; }
}

/// <summary>
/// Per-surface output from <see cref="SmoothSolver.Solve"/>.
/// </summary>
public sealed class SmoothSurfaceResult
{
    public required int SurfaceIndex { get; init; }
    public required BSplineSurfaceData Surface { get; init; }
    public required double MaxCvDisplacement { get; init; }
    public required double MaxSurfaceDeviation { get; init; }
    public required Vec3 MaxDeviationOriginalPoint { get; init; }
    public required Vec3 MaxDeviationMovedPoint { get; init; }
    public required bool WasModified { get; init; }
}

/// <summary>
/// Combined output of <see cref="SmoothSolver.Solve"/>.
/// </summary>
public sealed class SmoothSolveResult
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public int StepsApplied { get; init; }
    public IReadOnlyList<SmoothCurveResult> Curves { get; init; } = Array.Empty<SmoothCurveResult>();
    public IReadOnlyList<SmoothSurfaceResult> Surfaces { get; init; } = Array.Empty<SmoothSurfaceResult>();
    public double MaxCvDisplacement { get; init; }
    public double MaxGeometryDeviation { get; init; }
}
