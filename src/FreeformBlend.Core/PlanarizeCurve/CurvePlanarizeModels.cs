using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;

namespace FreeformBlend.Core.PlanarizeCurve;

/// <summary>
/// Controls how the target projection plane is determined for each curve in Curve Planarize.
/// </summary>
public enum CurvePlanarizePlaneMode
{
    /// <summary>Least-squares best-fit plane minimizing modification to the curve.</summary>
    Best = 0,

    /// <summary>Plane spanned by the active viewport view vector and the end-to-end CV chord vector.</summary>
    View = 1,

    /// <summary>Active viewport construction plane (Rhino CPlane).</summary>
    CPlane = 2
}

/// <summary>
/// User-configurable options for Curve Planarize, mirroring Autodesk Alias 2026 Curve Edit > Curve Planarize
/// with Rhino CPlane projection support.
/// </summary>
public sealed record CurvePlanarizeParameters
{
    public static readonly CurvePlanarizeParameters Default = new();

    public CurvePlanarizePlaneMode PlaneMode { get; init; } = CurvePlanarizePlaneMode.Best;

    /// <summary>
    /// Available when <see cref="PlaneMode"/> is <see cref="CurvePlanarizePlaneMode.Best"/>.
    /// Prevents curve endpoints from moving during planarization.
    /// </summary>
    public bool LockEnds { get; init; } = false;

    /// <summary>
    /// Keeps the original curve(s) in the document and creates new planarized curve(s) when true.
    /// Standalone curves are replaced In-Place when false; surface edges always create new curves.
    /// </summary>
    public bool KeepOriginals { get; init; } = false;

    /// <summary>Displays green proxy of the original unmodified curve and CV hull.</summary>
    public bool ProxyDisplay { get; init; } = true;

    /// <summary>Measures and displays maximum 3D geometric deviation between original and planarized curves.</summary>
    public bool CheckDeviation { get; init; } = false;

    /// <summary>Displays target projection plane wireframe reference(s) in the viewport.</summary>
    public bool ShowPlane { get; init; } = false;
}

/// <summary>
/// Solved output and diagnostics for a single curve within a Curve Planarize batch.
/// </summary>
public sealed class CurvePlanarizeItemResult
{
    public required int CurveIndex { get; init; }
    public required BSplineCurveData Curve { get; init; }
    public required PlanarizePlane Plane { get; init; }
    public required double MaxCvDisplacement { get; init; }
    public required double MaxCurveDeviation { get; init; }
    public required Vec3 MaxDeviationOriginalPoint { get; init; }
    public required Vec3 MaxDeviationMovedPoint { get; init; }
    public required double MaxPlanarityResidual { get; init; }
    public required bool WasModified { get; init; }
    public required bool ViewFellBackToBestFit { get; init; }
}

/// <summary>
/// Aggregated result of a Curve Planarize solve across one or more input curves.
/// </summary>
public sealed class CurvePlanarizeSolveResult
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public IReadOnlyList<CurvePlanarizeItemResult> Curves { get; init; } = Array.Empty<CurvePlanarizeItemResult>();
    public double MaxCvDisplacement { get; init; }
    public double MaxCurveDeviation { get; init; }
    public double MaxPlanarityResidual { get; init; }
    public int ViewFallbackCount { get; init; }
}
