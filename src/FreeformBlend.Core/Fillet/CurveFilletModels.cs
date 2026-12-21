using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Fillet;

/// <summary>
/// Alias 2026.1 Curve Fillet construction type governing how contact points are determined.
/// </summary>
public enum CurveFilletConstructionType
{
    /// <summary>Rolling-circle / tangent-offset / center-radius driven curve fillet.</summary>
    Radius = 0,

    /// <summary>Symmetrical chordal-length or tangent-length driven curve fillet.</summary>
    Chord = 1
}

/// <summary>
/// Alias 2026.1 Curve Fillet Specify mode (for Radius construction with G1Tangent / G2 / G3).
/// </summary>
public enum CurveFilletSpecifyMode
{
    /// <summary>Contact points determined by equal offset radius; Form Factor shapes peak curvature.</summary>
    TangentOffset = 0,

    /// <summary>Peak curvature radius at arc-length midpoint is fixed; contact points shift automatically.</summary>
    CenterRadius = 1,

    /// <summary>Both contact points (from Radius) and midpoint CenterRadius are fixed; Form Factor is solved automatically.</summary>
    Both = 2
}

/// <summary>
/// Width-driven specification for Chord construction mode.
/// </summary>
public enum CurveFilletChordalType
{
    /// <summary>Straight-line chord distance between the two contact points.</summary>
    ChordalLength = 0,

    /// <summary>Distance along each curve tangent from the theoretical corner to the contact point.</summary>
    TangentLength = 1
}

/// <summary>
/// Fillet projection plane determination mode for 3D non-planar input curves.
/// </summary>
public enum CurveFilletPlaneMode
{
    /// <summary>Automatically derive the best-fit fillet plane from the input curves.</summary>
    Automatic = 0,

    /// <summary>Use an explicitly specified vector/plane normal (or interactive manip vector).</summary>
    Specify = 1
}

/// <summary>
/// Complete pure-C# parameter model for Alias 2026.1 Curve Fillet.
/// </summary>
public sealed record CurveFilletParameters
{
    public const int MaxExplicitDegree = 9;
    public const double MinFormFactor = 0.1;
    public const double MaxFormFactor = 2.0;

    public CurveFilletConstructionType ConstructionType { get; init; } = CurveFilletConstructionType.Radius;
    public FilletSectionType SectionType { get; init; } = FilletSectionType.G1Circular;
    public FilletCurvatureSides CurvatureSide { get; init; } = FilletCurvatureSides.Both;
    public CurveFilletSpecifyMode SpecifyMode { get; init; } = CurveFilletSpecifyMode.TangentOffset;
    public CurveFilletChordalType ChordalType { get; init; } = CurveFilletChordalType.ChordalLength;

    /// <summary>Primary radius or tangent-offset distance (used for Radius, TangentOffset, or Both).</summary>
    public double Radius { get; init; } = 5.0;

    /// <summary>Target curvature radius at the true arc-length midpoint (used for CenterRadius or Both).</summary>
    public double CenterRadius { get; init; } = 5.0;

    /// <summary>Chordal length or tangent length (used when ConstructionType == Chord).</summary>
    public double ChordLength { get; init; } = 5.0;

    /// <summary>Alias Form Factor in [0.1, 2.0] (1.0 = equal hull spacing; lower = sharper, higher = flatter).</summary>
    public double FormFactor { get; init; } = 1.0;

    // Fillet plane specification (3D non-planar inputs)
    public CurveFilletPlaneMode PlaneMode { get; init; } = CurveFilletPlaneMode.Automatic;
    public AlignVectorSpec PlaneVector { get; init; } = new();
    public bool IsManipVector { get; init; } = false;

    // Explicit Control (single-span Bezier degree in [MinimumDegree(), 9])
    public bool ExplicitControl { get; init; } = false;
    public int Degree { get; init; } = 5;

    /// <summary>
    /// Returns true when Form Factor applies to the current section type (G1Tangent, G2Curvature, G3Curvature).
    /// </summary>
    public bool SupportsFormFactor =>
        SectionType is FilletSectionType.G1Tangent or FilletSectionType.G2Curvature or FilletSectionType.G3Curvature;

    /// <summary>
    /// Returns true when CurvatureSide (Both / Side1 / Side2) applies (G2Curvature or G3Curvature).
    /// </summary>
    public bool SupportsCurvatureSide =>
        SectionType is FilletSectionType.G2Curvature or FilletSectionType.G3Curvature;

    /// <summary>
    /// Returns true when Radius + Both specify mode is active, requiring Form Factor inversion to match CenterRadius.
    /// </summary>
    public bool IsBothSpecifyActive =>
        ConstructionType == CurveFilletConstructionType.Radius &&
        SupportsFormFactor &&
        SpecifyMode == CurveFilletSpecifyMode.Both;

    /// <summary>
    /// Resolves the effective <see cref="CurveFilletSpecifyMode"/> for Radius construction.
    /// For G0Chamfer and G1Circular, falls back to TangentOffset (radius-driven contact points).
    /// </summary>
    public CurveFilletSpecifyMode ResolveEffectiveSpecify()
    {
        if (!SupportsFormFactor)
            return CurveFilletSpecifyMode.TangentOffset;

        return SpecifyMode;
    }

    /// <summary>
    /// Maps <see cref="SectionType"/> and <see cref="CurvatureSide"/> to per-side continuity orders.
    /// For asymmetric G2/G3 (Side1 or Side2), the non-curvature side uses G1 Tangent (never G0)
    /// so no corner kink is introduced.
    /// </summary>
    public (ContinuityOrder Side1, ContinuityOrder Side2) ResolveSideContinuities()
    {
        return SectionType switch
        {
            FilletSectionType.G0Chamfer => (ContinuityOrder.G0, ContinuityOrder.G0),
            FilletSectionType.G1Circular => (ContinuityOrder.G1, ContinuityOrder.G1),
            FilletSectionType.G1Tangent => (ContinuityOrder.G1, ContinuityOrder.G1),
            FilletSectionType.G2Curvature => CurvatureSide switch
            {
                FilletCurvatureSides.Side1 => (ContinuityOrder.G2, ContinuityOrder.G1),
                FilletCurvatureSides.Side2 => (ContinuityOrder.G1, ContinuityOrder.G2),
                _ => (ContinuityOrder.G2, ContinuityOrder.G2)
            },
            FilletSectionType.G3Curvature => CurvatureSide switch
            {
                FilletCurvatureSides.Side1 => (ContinuityOrder.G3, ContinuityOrder.G1),
                FilletCurvatureSides.Side2 => (ContinuityOrder.G1, ContinuityOrder.G3),
                _ => (ContinuityOrder.G3, ContinuityOrder.G3)
            },
            _ => (ContinuityOrder.G1, ContinuityOrder.G1)
        };
    }

    /// <summary>
    /// Computes the natural minimum single-span Bezier degree required for the current section type and continuity:
    /// G0Chamfer = 1, G1Circular = 5, G1Tangent = 3, G2 Both = 5, G2 Side1/2 = 4, G3 Both = 7, G3 Side1/2 = 5.
    /// </summary>
    public int MinimumDegree()
    {
        if (SectionType == FilletSectionType.G1Circular)
            return 5;

        var (c1, c2) = ResolveSideContinuities();
        return System.Math.Max(1, (int)c1 + (int)c2 + 1);
    }

    /// <summary>
    /// Computes the effective single-span Bezier degree after applying ExplicitControl clamping to [MinimumDegree(), 9].
    /// </summary>
    public int EffectiveDegree()
    {
        int minDeg = MinimumDegree();
        return ExplicitControl ? System.Math.Clamp(Degree, minDeg, MaxExplicitDegree) : minDeg;
    }
}

/// <summary>
/// Complete pure-C# solve result produced by <see cref="CurveFilletSolver"/>.
/// </summary>
public sealed class CurveFilletSolveResult
{
    public required BSplineCurveData Curve { get; init; }
    public required int EffectiveDegree { get; init; }
    public required CurveContinuityMetrics Metrics { get; init; }
    public required Vec3 Side1DepartureTangent { get; init; }
    public required Vec3 Side2DepartureTangent { get; init; }

    /// <summary>Actual Form Factor used (equals the inverted Form Factor when SpecifyMode == Both).</summary>
    public double EffectiveFormFactor { get; init; } = 1.0;

    /// <summary>Curvature radius 1 / kappa measured at the true arc-length midpoint of the solved fillet curve.</summary>
    public double MeasuredCenterRadius { get; init; }

    /// <summary>True when SpecifyMode != Both or the requested CenterRadius was achieved within tolerance.</summary>
    public bool CenterRadiusAchieved { get; init; } = true;

    /// <summary>Minimum center curvature radius reachable across FormFactor in [0.1, 2.0] (populated in Both mode).</summary>
    public double ReachableMinCenterRadius { get; init; }

    /// <summary>Maximum center curvature radius reachable across FormFactor in [0.1, 2.0] (populated in Both mode).</summary>
    public double ReachableMaxCenterRadius { get; init; }
}
