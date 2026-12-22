using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.PlanarizeHull;

/// <summary>
/// Controls which CV hull rows are planarized (matches Autodesk Alias Planarize Hull Type).
/// </summary>
public enum PlanarizeHullType
{
    Single = 0,
    AllU = 1,
    AllV = 2,
    UAndV = 3
}

/// <summary>
/// Controls how the target projection plane is computed for each hull row (or shared multi-surface hull set).
/// </summary>
public enum PlanarizePlaneMode
{
    /// <summary>Plane spanned by the active viewport view direction and the end-to-end CV chord vector.</summary>
    ViewBased = 0,

    /// <summary>Least-squares best-fit plane passing through both end CVs (or 3D PCA plane for multi-row shared sets).</summary>
    BestFit = 1
}

/// <summary>
/// Controls the trajectory along which each CV is projected onto the target plane.
/// </summary>
public enum PlanarizeProjectVector
{
    /// <summary>Projects each CV along whichever adjacent cross-hull segment is most perpendicular to the plane.</summary>
    Adaptive = 0,

    /// <summary>Projects each CV strictly perpendicular to the target plane.</summary>
    ClosestPoint = 1,

    /// <summary>Projects each CV along the adjacent cross-hull segment pointing toward the nearest surface boundary.</summary>
    ClosestBoundary = 2
}

/// <summary>
/// Parametric direction of a single CV hull row on a NURBS surface.
/// - U: varies along U (u = 0..UCount-1) at a fixed V row index.
/// - V: varies along V (v = 0..VCount-1) at a fixed U column index.
/// </summary>
public enum PlanarizeHullDirection
{
    U = 0,
    V = 1
}

/// <summary>
/// Identifies a specific CV hull row on a target surface (by surface index within the solve batch).
/// </summary>
public readonly record struct PlanarizeHullRowRef(
    int SurfaceIndex,
    PlanarizeHullDirection Direction,
    int RowIndex);

/// <summary>
/// Immutable 3D plane defined by an origin point on the plane and a unit normal vector.
/// </summary>
public readonly record struct PlanarizePlane(Vec3 Origin, Vec3 Normal)
{
    public bool IsValid => Origin.IsFinite && Normal.IsFinite && Normal.LengthSquared > 0.5;

    public double SignedDistanceTo(Vec3 point) => Vec3.Dot(point - Origin, Normal);

    public Vec3 ProjectClosestPoint(Vec3 point) => point - Normal * SignedDistanceTo(point);
}

/// <summary>
/// User-configurable options for Planarize Hull, mirroring Autodesk Alias 2026 Surface Edit > Planarize Hull.
/// </summary>
public sealed record PlanarizeHullParameters
{
    public const int MinIterations = 1;
    public const int MaxIterations = 100;
    public const int DefaultIterations = 10;

    public static readonly PlanarizeHullParameters Default = new();

    public PlanarizeHullType Type { get; init; } = PlanarizeHullType.Single;
    public PlanarizePlaneMode PlaneMode { get; init; } = PlanarizePlaneMode.ViewBased;
    public bool IncludeEdges { get; init; } = false;
    public int Iterations { get; init; } = DefaultIterations;
    public PlanarizeProjectVector ProjectVector { get; init; } = PlanarizeProjectVector.Adaptive;
    public bool ProxyDisplay { get; init; } = true;
    public bool CheckDeviation { get; init; } = false;
    public bool ShowPlane { get; init; } = false;

    public int EffectiveIterations => System.Math.Clamp(Iterations, MinIterations, MaxIterations);
}

/// <summary>
/// Per-row diagnostic record produced by <see cref="PlanarizeHullSolver"/>.
/// </summary>
public sealed record PlanarizeHullRowResult(
    PlanarizeHullRowRef Row,
    PlanarizePlane Plane,
    double MaxCvDisplacement,
    double MaxPlanarityResidual,
    bool PlaneFellBackToBestFit,
    int ProjectionFallbackCount);

/// <summary>
/// Solved output for a single target surface within a Planarize Hull operation.
/// </summary>
public sealed class PlanarizeHullSurfaceResult
{
    public required int SurfaceIndex { get; init; }
    public required BSplineSurfaceData Surface { get; init; }
    public required double MaxCvDisplacement { get; init; }
    public required double MaxSurfaceDeviation { get; init; }
    public required Vec3 MaxDeviationOriginalPoint { get; init; }
    public required Vec3 MaxDeviationMovedPoint { get; init; }
    public required double MaxPlanarityResidual { get; init; }
    public required bool WasModified { get; init; }
}

/// <summary>
/// Aggregated result of a Planarize Hull solve across one or more target surfaces.
/// </summary>
public sealed class PlanarizeHullSolveResult
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public IReadOnlyList<PlanarizeHullSurfaceResult> Surfaces { get; init; } = Array.Empty<PlanarizeHullSurfaceResult>();
    public IReadOnlyList<PlanarizeHullRowResult> RowResults { get; init; } = Array.Empty<PlanarizeHullRowResult>();
    public PlanarizePlane? SharedPlane { get; init; }
    public double MaxCvDisplacement { get; init; }
    public double MaxSurfaceDeviation { get; init; }
    public double MaxPlanarityResidual { get; init; }
    public int IterationsPerformed { get; init; }
    public int ViewFallbackCount { get; init; }
    public int ProjectionFallbackCount { get; init; }
}
