using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Fillet;

/// <summary>
/// Alias 2026 Surface Fillet construction type governing how contact lines are determined.
/// </summary>
public enum FilletConstructionType
{
    /// <summary>Rolling-ball / tangent-offset or center-radius driven fillet.</summary>
    Radius = 0,

    /// <summary>Symmetrical chordal or tangent-length width-driven fillet.</summary>
    ArcChord = 1,

    /// <summary>Uses the true (or smoothly extended) theoretical intersection of the input surface sets.</summary>
    ExistingTheoretical = 2
}

/// <summary>
/// Alias 2026 Surface Fillet cross-section profile continuity type.
/// </summary>
public enum FilletSectionType
{
    G0Chamfer = 0,
    G1Circular = 1,
    G1Tangent = 2,
    G2Curvature = 3,
    G3Curvature = 4,
    G2CurvatureArc = 5
}

/// <summary>
/// Curvature continuity assignment for G2 / G3 section types (Alias Curvature option).
/// </summary>
public enum FilletCurvatureSides
{
    /// <summary>Apply G2/G3 continuity to both input surface sets.</summary>
    Both = 0,

    /// <summary>Apply G2/G3 to Side 1 (Pink) and G0 Position to Side 2 (Yellow).</summary>
    Side1 = 1,

    /// <summary>Apply G2/G3 to Side 2 (Yellow) and G0 Position to Side 1 (Pink).</summary>
    Side2 = 2
}

/// <summary>
/// Alias 2026 Surface Fillet Specify mode controlling what the size parameter drives.
/// </summary>
public enum FilletSpecifyMode
{
    /// <summary>True circular rolling-ball radius (G1 Circular + Radius construction).</summary>
    Radius = 0,

    /// <summary>Contact lines from equal surface offsets; Form Factor adjusts center sharpness while keeping contact lines fixed.</summary>
    TangentOffset = 1,

    /// <summary>Constant peak radius at section center; Form Factor adjusts lead-in while contact lines shift automatically.</summary>
    CenterRadius = 2,

    /// <summary>Straight-line chord width between the two contact lines.</summary>
    ChordalLength = 3,

    /// <summary>Straight-line distance along each surface tangent from the theoretical intersection to the contact line.</summary>
    TangentLength = 4,

    /// <summary>Both Tangent Offset (Size) and Center Radius are specified simultaneously; Form Factor is solved automatically.</summary>
    Both = 5
}

/// <summary>
/// Parent surface trimming behavior on commit (and live preview).
/// </summary>
public enum FilletTrimType
{
    Off = 0,
    CurvesOnSurface = 1,
    Trim = 2
}

/// <summary>
/// One size-control station along the normalized [0, 1] fillet spine for Variable Fillets.
/// </summary>
public readonly record struct VariableFilletStation(double ParamU, double Size);

/// <summary>
/// Complete pure-C# parameter model for Alias 2026 Surface Fillet (Phase 1).
/// </summary>
public sealed record FilletParameters
{
    public FilletConstructionType ConstructionType { get; init; } = FilletConstructionType.Radius;
    public FilletSectionType SectionType { get; init; } = FilletSectionType.G2Curvature;
    public FilletCurvatureSides CurvatureSides { get; init; } = FilletCurvatureSides.Both;
    public FilletSpecifyMode SpecifyMode { get; init; } = FilletSpecifyMode.TangentOffset;

    /// <summary>Primary fillet size (Radius, Tangent Offset, Center Radius, Chordal Length, or Tangent Length).</summary>
    public double Size { get; init; } = 5.0;

    /// <summary>Target cross-section center radius used when SpecifyMode is <see cref="FilletSpecifyMode.Both"/>.</summary>
    public double CenterRadius { get; init; } = 3.5;

    /// <summary>Alias Form Factor in [0.1, 2.0] (1.0 = equal hull spacing; lower = sharper, higher = flatter).</summary>
    public double FormFactor { get; init; } = 1.0;

    /// <summary>
    /// Ratio of Side 1 vs Side 2 contact offset in [0.20, 5.00] (1.0 = symmetric; &gt;1 = wider Side 1, &lt;1 = wider Side 2).
    /// </summary>
    public double Bias { get; init; } = 1.0;

    /// <summary>
    /// Asymmetric shoulder/hull fullness ratio in [0.20, 5.00] (1.0 = symmetric; &gt;1 = fuller Side 1, &lt;1 = fuller Side 2).
    /// </summary>
    public double Lead { get; init; } = 1.0;

    // Use Minimum Radius safety protection (ArcChord / ExistingTheoretical modes)
    public bool UseMinimumRadius { get; init; } = false;
    public double MinimumRadius { get; init; } = 2.0;

    // Crown options (available for G0 Chamfer, matching Alias 2026)
    public CrownMode CrownMode { get; init; } = CrownMode.Off;
    public double Crown { get; init; } = 0.05;
    public bool FlipCrown { get; init; } = false;
    public double CrownShape { get; init; } = 1.0;
    public double CrownPosition { get; init; } = 0.0;

    // Variable Fillets
    public bool VariableFillets { get; init; } = false;
    public IReadOnlyList<VariableFilletStation>? VariableStations { get; init; }

    // Quadrant normal orientation flips (Pink Set 1 / Yellow Set 2)
    public bool FlipSide1Normal { get; init; } = false;
    public bool FlipSide2Normal { get; init; } = false;

    // Flow Control & Modify Range (aligned with FreeformBlend: Default, Edge, ConnectEnds, Extend, Perpendicular)
    public EdgeAlignMode StartFlow { get; init; } = EdgeAlignMode.Default;
    public EdgeAlignMode EndFlow { get; init; } = EdgeAlignMode.Default;
    public InteriorFlowMode InteriorFlow { get; init; } = InteriorFlowMode.Free;
    public bool ModifyRange { get; init; } = false;
    public double RangeStart { get; init; } = 0.0;
    public double RangeEnd { get; init; } = 1.0;

    // Explicit Control & Surface Structure
    public bool ExplicitControl { get; init; } = false;
    public BlendOutputType OutputType { get; init; } = BlendOutputType.SingleSurface;
    public bool BezierSurfaces { get; init; } = false;
    public int UDegree { get; init; } = 5;
    public int USpans { get; init; } = 1;
    public int VDegree { get; init; } = 5;
    public int VSpans { get; init; } = 1;
    public double ShortEdgeTolerance { get; init; } = 0.01;

    /// <summary>
    /// Resolves the valid <see cref="FilletSpecifyMode"/> for the current <see cref="ConstructionType"/>
    /// and <see cref="SectionType"/> combination.
    /// </summary>
    public FilletSpecifyMode ResolveEffectiveSpecify()
    {
        if (ConstructionType == FilletConstructionType.Radius)
        {
            if (SectionType == FilletSectionType.G1Circular)
                return FilletSpecifyMode.Radius;

            if (SectionType == FilletSectionType.G0Chamfer)
                return SpecifyMode == FilletSpecifyMode.ChordalLength
                    ? FilletSpecifyMode.ChordalLength
                    : FilletSpecifyMode.TangentOffset;

            return SpecifyMode switch
            {
                FilletSpecifyMode.CenterRadius => FilletSpecifyMode.CenterRadius,
                FilletSpecifyMode.Both => FilletSpecifyMode.Both,
                _ => FilletSpecifyMode.TangentOffset
            };
        }

        // ArcChord or ExistingTheoretical: width-driven via ChordalLength or TangentLength.
        return SpecifyMode == FilletSpecifyMode.TangentLength
            ? FilletSpecifyMode.TangentLength
            : FilletSpecifyMode.ChordalLength;
    }

    /// <summary>
    /// Returns true when Form Factor applies to the current section type (G1 Tangent, G2, G3, G2 Curvature/Arc).
    /// </summary>
    public bool SupportsFormFactor =>
        SectionType is FilletSectionType.G1Tangent
            or FilletSectionType.G2Curvature
            or FilletSectionType.G3Curvature
            or FilletSectionType.G2CurvatureArc;

    /// <summary>
    /// Returns true when Radius construction with a Form-Factor section uses Specify = Both
    /// (simultaneous Tangent Offset + Center Radius driving an automatically solved Form Factor).
    /// </summary>
    public bool IsBothSpecifyActive =>
        ConstructionType == FilletConstructionType.Radius
        && SupportsFormFactor
        && ResolveEffectiveSpecify() == FilletSpecifyMode.Both;

    /// <summary>
    /// Returns true when asymmetric Lead hull weighting applies to the current section type (G1 Tangent, G2, G3).
    /// </summary>
    public bool SupportsLead => SupportsFormFactor;

    /// <summary>
    /// Returns true when Use Minimum Radius protection applies (width-driven construction + Form Factor section).
    /// </summary>
    public bool SupportsMinimumRadius =>
        ConstructionType != FilletConstructionType.Radius && SupportsFormFactor;

    /// <summary>
    /// Maps <see cref="SectionType"/> and <see cref="CurvatureSides"/> to per-side continuity orders.
    /// </summary>
    public (ContinuityOrder Side1, ContinuityOrder Side2) ResolveSideContinuities()
    {
        return SectionType switch
        {
            FilletSectionType.G0Chamfer => (ContinuityOrder.G0, ContinuityOrder.G0),
            FilletSectionType.G1Circular => (ContinuityOrder.G1, ContinuityOrder.G1),
            FilletSectionType.G1Tangent => (ContinuityOrder.G1, ContinuityOrder.G1),
            FilletSectionType.G2Curvature or FilletSectionType.G2CurvatureArc => CurvatureSides switch
            {
                FilletCurvatureSides.Side1 => (ContinuityOrder.G2, ContinuityOrder.G0),
                FilletCurvatureSides.Side2 => (ContinuityOrder.G0, ContinuityOrder.G2),
                _ => (ContinuityOrder.G2, ContinuityOrder.G2)
            },
            FilletSectionType.G3Curvature => CurvatureSides switch
            {
                FilletCurvatureSides.Side1 => (ContinuityOrder.G3, ContinuityOrder.G0),
                FilletCurvatureSides.Side2 => (ContinuityOrder.G0, ContinuityOrder.G3),
                _ => (ContinuityOrder.G3, ContinuityOrder.G3)
            },
            _ => (ContinuityOrder.G2, ContinuityOrder.G2)
        };
    }

    /// <summary>
    /// Computes the minimum cross-section (V) degree required for the current section type and continuity.
    /// </summary>
    public int MinimumVDegree()
    {
        if (SectionType == FilletSectionType.G1Circular)
            return 5;

        if (SectionType == FilletSectionType.G2CurvatureArc)
        {
            int arcSpans = ExplicitControl ? System.Math.Max(1, VSpans) : 3;
            return System.Math.Max(arcSpans > 1 ? 5 : 7, 8 - arcSpans);
        }

        var (c1, c2) = ResolveSideContinuities();
        int minCps = ((int)c1 + 1) + ((int)c2 + 1);
        if (SectionType == FilletSectionType.G0Chamfer && CrownMode != CrownMode.Off)
            minCps = System.Math.Max(minCps, 4);

        int spans = ExplicitControl ? System.Math.Max(1, VSpans) : 1;
        int maxC = System.Math.Max((int)c1, (int)c2);
        int minDegForCont = spans > 1 ? maxC + 1 : System.Math.Max(1, maxC);
        return System.Math.Max(minDegForCont, minCps - spans);
    }
}

/// <summary>
/// One evaluated contact-rail station along the fillet spine u in [0, 1].
/// </summary>
public readonly record struct FilletRailStation(
    double NormalizedU,
    Vec3 SpinePoint,
    Vec3 CenterPoint,
    Vec3 TheoreticalCorner,
    double TargetSize,
    double EffectiveRadius,
    double OpeningAngleRad,
    EdgeSample Side1Sample,
    EdgeSample Side2Sample);

/// <summary>
/// One sample along a cross-section curvature comb plot (Alias 2025.1 Curvature Comb).
/// </summary>
public readonly record struct FilletCurvatureCombPoint(
    Vec3 Position,
    Vec3 Normal,
    double Curvature,
    bool IsParentExtension);

/// <summary>
/// Complete pure-C# solve result produced by <see cref="FilletSectionSolver"/>.
/// </summary>
public sealed class FilletSolveResult
{
    public required BSplineSurfaceData Surface { get; init; }
    public IReadOnlyList<BSplineSurfaceData>? PatchSurfaces { get; init; }

    public required int EffectiveUDegree { get; init; }
    public required int EffectiveUSpans { get; init; }
    public required int EffectiveVDegree { get; init; }
    public required int EffectiveVSpans { get; init; }

    public required BoundaryContinuityMetrics Side1Metrics { get; init; }
    public required BoundaryContinuityMetrics Side2Metrics { get; init; }
    public BoundaryContinuityMetrics? InterPatchMetrics { get; init; }

    /// <summary>Optional per-patch Side 1 continuity metrics for 3D per-patch badges.</summary>
    public IReadOnlyList<BoundaryContinuityMetrics>? PatchSide1Metrics { get; init; }

    /// <summary>Optional per-patch Side 2 continuity metrics for 3D per-patch badges.</summary>
    public IReadOnlyList<BoundaryContinuityMetrics>? PatchSide2Metrics { get; init; }

    /// <summary>Measured minimum cross-section radius of curvature across the solved fillet.</summary>
    public double MeasuredMinRadius { get; init; }

    /// <summary>Normalized U location in [0, 1] where <see cref="MeasuredMinRadius"/> occurs.</summary>
    public double MeasuredMinRadiusU { get; init; }

    /// <summary>Normalized V location in [0, 1] where <see cref="MeasuredMinRadius"/> occurs.</summary>
    public double MeasuredMinRadiusV { get; init; } = 0.5;

    /// <summary>3D surface point where <see cref="MeasuredMinRadius"/> occurs (for Curvature Comb highlighting).</summary>
    public Vec3? MeasuredMinRadiusPoint { get; init; }

    /// <summary>Outward curvature-comb unit normal at <see cref="MeasuredMinRadiusPoint"/>.</summary>
    public Vec3? MeasuredMinRadiusNormal { get; init; }

    /// <summary>True when the solved fillet forms a closed C2 loop along U.</summary>
    public bool IsClosedLoop { get; init; }

    /// <summary>Actual Form Factor used (may be elevated by Use Minimum Radius or solved automatically in Both mode).</summary>
    public double EffectiveFormFactor { get; init; } = 1.0;

    /// <summary>Measured cross-section curvature radius at the section center (u = 0.5, center V).</summary>
    public double MeasuredCenterRadius { get; init; }

    /// <summary>True unless Specify = Both requested a CenterRadius outside the reachable Form Factor range.</summary>
    public bool CenterRadiusAchieved { get; init; } = true;

    /// <summary>Minimum reachable center radius across the valid Form Factor range in Specify = Both mode.</summary>
    public double ReachableMinCenterRadius { get; init; }

    /// <summary>Maximum reachable center radius across the valid Form Factor range in Specify = Both mode.</summary>
    public double ReachableMaxCenterRadius { get; init; }

    /// <summary>True when Use Minimum Radius automatically increased Form Factor.</summary>
    public bool MinRadiusAdjusted { get; init; }

    /// <summary>True when Use Minimum Radius is off or the target minimum radius was achieved.</summary>
    public bool MinRadiusAchieved { get; init; } = true;
}
