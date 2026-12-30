using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Identifies which of the four natural isoparametric boundaries of a B-Spline / NURBS surface is being aligned.
/// </summary>
public enum SurfaceBoundarySide
{
    /// <summary>v = vMin (u runs along the edge, +v points inward).</summary>
    SouthVMin = 0,

    /// <summary>v = vMax (u runs along the edge, -v points inward).</summary>
    NorthVMax = 1,

    /// <summary>u = uMin (v runs along the edge, +u points inward).</summary>
    WestUMin = 2,

    /// <summary>u = uMax (v runs along the edge, -u points inward).</summary>
    EastUMax = 3
}

/// <summary>
/// Outer edge flow direction mode for the start (u=0) or end (u=1) corner of the aligned edge.
/// </summary>
public enum AlignOuterEdgeMode
{
    /// <summary>Align departure direction with the master's adjacent edge / isoparametric tangent flow.</summary>
    EdgeAlign = 0,

    /// <summary>Rotate departure direction inside the master tangent plane by an explicit skew angle.</summary>
    Skew = 1
}

/// <summary>
/// Controls whether committing Align replaces the input object in place or keeps the original and adds a copy.
/// </summary>
public enum AlignModifyMode
{
    InPlace = 0,
    KeepOriginal = 1
}

/// <summary>
/// Selects which continuity diagnostic comb is displayed in the viewport.
/// </summary>
public enum AlignContinuityCheckType
{
    ToolDefined = 0,
    G0 = 1,
    G1 = 2,
    G2 = 3,
    G3 = 4
}

/// <summary>
/// Surface alignment mode matching Alias 2026 Surface Align:
/// Edge (align to boundary edge / curve / isoparm) or Project (project boundary onto target surfaces).
/// </summary>
public enum SurfaceAlignmentType
{
    Edge = 0,
    Project = 1
}

/// <summary>
/// Immutable parameter record for Alias-style Surface Align (Edge, Edge+Vector, and Project).
/// </summary>
public sealed record AlignParameters
{
    // Alignment mode & projection / vector constraint options (P1-A)
    public SurfaceAlignmentType AlignmentType { get; init; } = SurfaceAlignmentType.Edge;
    public bool VectorConstraint { get; init; } = false;
    public AlignVectorSpec VectorSpec { get; init; } = new(Mode: AlignVectorMode.Normal);
    public bool ShrinkToFit { get; init; } = false;
    public bool NoCos { get; init; } = false;
    public bool ExtendCos { get; init; } = true;

    // Continuity & position row controls
    public ContinuityOrder Continuity { get; init; } = ContinuityOrder.G2;
    public bool LockPositionRow { get; init; } = false;

    /// <summary>
    /// Parameterization matching blend in [0, 1].
    /// 0.0 preserves input edge parameterization with minimal lateral CV shift;
    /// 1.0 conforms input parameterization to master parameterization.
    /// </summary>
    public double PositionInfluence { get; init; } = 0.0;

    // Structure / Explicit Control
    public bool ExplicitControl { get; init; } = false;
    public bool OptimizeCvLayout { get; init; } = false;
    public int? ExplicitUDegree { get; init; } = null;
    public int? ExplicitVDegree { get; init; } = null;
    public int? ExplicitUSpans { get; init; } = null;
    public int? ExplicitVSpans { get; init; } = null;

    // Blending & opposite edge preservation
    public bool Blending { get; init; } = false;
    public int ExtraCvRows { get; init; } = 0;

    /// <summary>
    /// Blending falloff exponent control in [-1, +1]:
    /// 0.0 = linear falloff; > 0 = exponential decay inward; &lt; 0 = stronger retention inward.
    /// </summary>
    public double BlendFactor { get; init; } = 0.0;

    /// <summary>
    /// Continuity order to preserve on the opposite boundary (-1 = free, 0 = G0, 1 = G1, 2 = G2, 3 = G3).
    /// </summary>
    public int OppositeEdgeLock { get; init; } = -1;

    // Tangent / curvature / G3 flow and scaling
    public bool TangentBalance { get; init; } = false;
    public bool AlignStartEndTogether { get; init; } = false;

    public AlignOuterEdgeMode StartOuterEdge { get; init; } = AlignOuterEdgeMode.EdgeAlign;
    public AlignOuterEdgeMode EndOuterEdge { get; init; } = AlignOuterEdgeMode.EdgeAlign;
    public double StartSkewAngleDeg { get; init; } = 0.0;
    public double EndSkewAngleDeg { get; init; } = 0.0;

    public double StartTangentScale { get; init; } = 1.0;
    public double EndTangentScale { get; init; } = 1.0;
    public double StartCurvatureScale { get; init; } = 1.0;
    public double EndCurvatureScale { get; init; } = 1.0;
    public double StartG3Scale { get; init; } = 1.0;
    public double EndG3Scale { get; init; } = 1.0;

    /// <summary>Automatically scales G2 (and G3) arm lengths proportionally when scaling G1 tangent.</summary>
    public bool AutoScaleG2 { get; init; } = false;

    /// <summary>Automatically scales G3 arm lengths proportionally when scaling G1 or G2 (mutually exclusive with AutoScaleG2).</summary>
    public bool AutoScaleG3 { get; init; } = false;

    // Partial sub-domain alignment along master [0, 1]
    public bool Partial { get; init; } = false;
    public double PartialStart { get; init; } = 0.0;
    public double PartialEnd { get; init; } = 1.0;

    // Orientation & output options
    public bool FlipMasterDirection { get; init; } = false;
    public bool FlipMasterNormal { get; init; } = false;
    public bool FlipTangent { get; init; } = false;
    public bool MakeNonRational { get; init; } = false;
    public AlignModifyMode ModifyMode { get; init; } = AlignModifyMode.InPlace;
    public AlignContinuityCheckType ContinuityCheck { get; init; } = AlignContinuityCheckType.ToolDefined;
    public double FairingWeight { get; init; } = 0.0;

    // Custom (VSR-style) manual CV editing offsets stored in canonical (alongIdx, crossIdx) grid space
    public bool CustomCvEnabled { get; init; } = false;
    public bool CustomFree3DCvDrag { get; init; } = false;
    public int CustomCvGridUCount { get; init; } = 0;
    public int CustomCvGridVCount { get; init; } = 0;
    public IReadOnlyList<CvOffsetEntry>? CustomCvOffsets { get; init; } = null;

    public AlignOuterEdgeMode EffectiveEndOuterEdge => AlignStartEndTogether ? StartOuterEdge : EndOuterEdge;
    public double EffectiveEndSkewAngleDeg => AlignStartEndTogether ? StartSkewAngleDeg : EndSkewAngleDeg;
    public double EffectiveEndTangentScale => (AlignStartEndTogether || TangentBalance) ? StartTangentScale : EndTangentScale;
    public double EffectiveEndCurvatureScale => (AlignStartEndTogether || TangentBalance) ? StartCurvatureScale : EndCurvatureScale;
    public double EffectiveEndG3Scale => (AlignStartEndTogether || TangentBalance) ? StartG3Scale : EndG3Scale;

    public bool EffectiveAutoScaleG3 => AutoScaleG3;
    public bool EffectiveAutoScaleG2 => AutoScaleG2 && !AutoScaleG3;

    /// <summary>
    /// Compares two <see cref="AlignParameters"/> instances by value across all scalar fields
    /// and element-by-element across <see cref="CustomCvOffsets"/> (treating null and empty as equal).
    /// </summary>
    public static bool AreEqualByValue(AlignParameters? a, AlignParameters? b)
    {
        if (ReferenceEquals(a, b))
            return true;
        if (a is null || b is null)
            return false;

        if ((a with { CustomCvOffsets = null }) != (b with { CustomCvOffsets = null }))
            return false;

        var listA = a.CustomCvOffsets;
        var listB = b.CustomCvOffsets;
        int countA = listA?.Count ?? 0;
        int countB = listB?.Count ?? 0;
        if (countA != countB)
            return false;

        for (int i = 0; i < countA; i++)
        {
            if (listA![i] != listB![i])
                return false;
        }
        return true;
    }
}

/// <summary>
/// Target (Master) boundary data for Align, containing dense differential-geometry samples
/// and an optional exact untrimmed non-rational control-point strip for Regime A structural matching.
/// </summary>
public sealed class AlignMasterBoundary
{
    public required EdgeSample[] Samples { get; init; }
    public UntrimmedIsoStrip? UntrimmedStrip { get; init; }
    public Vec3? AdjacentStartTangent { get; init; }
    public Vec3? AdjacentEndTangent { get; init; }
    public bool HasSurface { get; init; } = true;

    /// <summary>
    /// Smoothly evaluates master differential geometry at an arbitrary normalized parameter t in [0, 1].
    /// </summary>
    public EdgeSample EvaluateAt(double t, bool flipDirection = false, bool flipNormal = false, bool flipTangent = false)
    {
        if (Samples == null || Samples.Length == 0)
            throw new InvalidOperationException("Master boundary contains no samples.");

        double rawT = System.Math.Clamp(t, 0.0, 1.0);
        if (flipDirection)
            rawT = 1.0 - rawT;

        EdgeSample sample;
        if (Samples.Length == 1)
        {
            sample = Samples[0];
        }
        else if (rawT <= Samples[0].NormalizedU)
        {
            sample = Samples[0];
        }
        else if (rawT >= Samples[^1].NormalizedU)
        {
            sample = Samples[^1];
        }
        else
        {
            // Binary search bracketing segment [lo, hi].
            int lo = 0;
            int hi = Samples.Length - 1;
            while (hi - lo > 1)
            {
                int mid = (lo + hi) >> 1;
                if (Samples[mid].NormalizedU <= rawT)
                    lo = mid;
                else
                    hi = mid;
            }

            EdgeSample s0 = Samples[lo];
            EdgeSample s1 = Samples[hi];
            double dt = s1.NormalizedU - s0.NormalizedU;
            double u = dt > 1e-14 ? System.Math.Clamp((rawT - s0.NormalizedU) / dt, 0.0, 1.0) : 0.0;

            Vec3 pos;
            if (UntrimmedStrip != null && UntrimmedStrip.Row0.Length > UntrimmedStrip.AlongDegree)
            {
                // Exact B-Spline curve evaluation when the untrimmed strip is available.
                pos = EvaluateStripRow0Exact(UntrimmedStrip, rawT);
            }
            else
            {
                // Cubic Hermite position interpolation using unit edge tangents scaled by chord length.
                Vec3 chordVec = s1.Position - s0.Position;
                double chordLen = chordVec.Length;
                Vec3 m0 = s0.EdgeTangent;
                Vec3 m1 = s1.EdgeTangent;
                if (chordLen > 1e-12)
                {
                    if (Vec3.Dot(m0, chordVec) < 0.0) m0 = -m0;
                    if (Vec3.Dot(m1, chordVec) < 0.0) m1 = -m1;
                    m0 *= chordLen;
                    m1 *= chordLen;
                }
                else
                {
                    m0 = Vec3.Zero;
                    m1 = Vec3.Zero;
                }

                double u2 = u * u;
                double u3 = u2 * u;
                double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
                double h10 = u3 - 2.0 * u2 + u;
                double h01 = -2.0 * u3 + 3.0 * u2;
                double h11 = u3 - u2;
                pos = s0.Position * h00 + m0 * h10 + s1.Position * h01 + m1 * h11;
            }

            Vec3 edgeTan = Vec3.Lerp(s0.EdgeTangent, s1.EdgeTangent, u).UnitizeOrDefault(s0.EdgeTangent);
            Vec3 normal = Vec3.Lerp(s0.SurfaceNormal, s1.SurfaceNormal, u).UnitizeOrDefault(s0.SurfaceNormal);
            Vec3 crossTan = Vec3.Lerp(s0.CrossTangent, s1.CrossTangent, u).ProjectOntoPlane(normal).UnitizeOrDefault(s0.CrossTangent);
            edgeTan = edgeTan.ProjectOntoPlane(normal).UnitizeOrDefault(edgeTan);

            if (UntrimmedStrip != null && UntrimmedStrip.Row0.Length > UntrimmedStrip.AlongDegree && UntrimmedStrip.Row1 != null)
            {
                EvaluateStripFrameExact(UntrimmedStrip, rawT, normal, crossTan, out edgeTan, out normal, out crossTan);
            }

            Vec3? isoCross = null;
            if (s0.IsoCrossDirection.HasValue && s1.IsoCrossDirection.HasValue)
            {
                isoCross = Vec3.Lerp(s0.IsoCrossDirection.Value, s1.IsoCrossDirection.Value, u)
                    .UnitizeOrDefault(s0.IsoCrossDirection.Value);
            }
            else
            {
                isoCross = s0.IsoCrossDirection ?? s1.IsoCrossDirection;
            }

            double kappaEE = s0.KappaEE + (s1.KappaEE - s0.KappaEE) * u;
            double kappaEC = s0.KappaEC + (s1.KappaEC - s0.KappaEC) * u;
            double kappaCC = s0.KappaCC + (s1.KappaCC - s0.KappaCC) * u;
            double rate = s0.CrossCurvatureRate + (s1.CrossCurvatureRate - s0.CrossCurvatureRate) * u;

            sample = new EdgeSample(
                NormalizedU: rawT,
                Position: pos,
                EdgeTangent: edgeTan,
                CrossTangent: crossTan,
                SurfaceNormal: normal,
                KappaEE: kappaEE,
                KappaEC: kappaEC,
                KappaCC: kappaCC,
                HasSurface: HasSurface && s0.HasSurface && s1.HasSurface,
                CrossCurvatureRate: rate,
                IsoCrossDirection: isoCross);
        }

        double nSign = flipNormal ? -1.0 : 1.0;
        double eSign = flipDirection ? -1.0 : 1.0;
        double cSign = flipTangent ? -1.0 : 1.0;

        Vec3 outEdge = sample.EdgeTangent * eSign;
        Vec3 outCross = sample.CrossTangent * cSign;
        Vec3 outNormal = sample.SurfaceNormal * nSign;
        Vec3? outIsoCross = sample.IsoCrossDirection.HasValue
            ? sample.IsoCrossDirection.Value * cSign
            : null;

        // Flipping EdgeTangent flips KappaEC; flipping CrossTangent (FlipTangent) flips KappaEC and
        // odd-order CrossCurvatureRate while keeping KappaEE and KappaCC invariant.
        // Flipping SurfaceNormal flips all curvatures and rate.
        return new EdgeSample(
            NormalizedU: t,
            Position: sample.Position,
            EdgeTangent: outEdge,
            CrossTangent: outCross,
            SurfaceNormal: outNormal,
            KappaEE: sample.KappaEE * nSign,
            KappaEC: sample.KappaEC * nSign * eSign * cSign,
            KappaCC: sample.KappaCC * nSign,
            HasSurface: HasSurface && sample.HasSurface,
            CrossCurvatureRate: sample.CrossCurvatureRate * nSign * cSign,
            IsoCrossDirection: outIsoCross);
    }

    /// <summary>
    /// Evaluates geodesic torsion tau_g = II(t, n x t) along a unit tangent direction in the master tangent plane,
    /// accounting for the actual handedness of (EdgeTangent, CrossTangent, SurfaceNormal).
    /// </summary>
    public static double EvaluateGeodesicTorsion(in EdgeSample sample, Vec3 unitTangentDir)
    {
        if (!sample.HasSurface)
            return 0.0;

        double te = Vec3.Dot(unitTangentDir, sample.EdgeTangent);
        double tc = Vec3.Dot(unitTangentDir, sample.CrossTangent);
        double lenSq = te * te + tc * tc;
        if (lenSq < 1e-12)
            return 0.0;

        double invLenSq = 1.0 / lenSq;
        double hand = Vec3.Dot(Vec3.Cross(sample.SurfaceNormal, sample.EdgeTangent), sample.CrossTangent) >= 0.0 ? 1.0 : -1.0;
        return hand * ((sample.KappaCC - sample.KappaEE) * te * tc + sample.KappaEC * (te * te - tc * tc)) * invLenSq;
    }

    private static Vec3 EvaluateStripRow0Exact(UntrimmedIsoStrip strip, double rawT)
    {
        int n = strip.Row0.Length;
        int deg = strip.AlongDegree;
        double[] knots = strip.AlongKnots != null && strip.AlongKnots.Length == n + deg + 1
            ? BSplineBasis.NormalizeKnots(strip.AlongKnots, deg, n, out _, out _)
            : BSplineBasis.CreateClampedUniformKnots(deg, strip.AlongSpans);

        double u = System.Math.Clamp(rawT, 0.0, 1.0);
        int span = BSplineBasis.FindSpan(n, deg, knots, u);
        int stride = deg + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        BSplineBasis.EvaluateBasisDerivativesInto(span, u, deg, knots, 0, basis);

        Vec3 p = Vec3.Zero;
        int start = span - deg;
        for (int j = 0; j <= deg; j++)
            p += strip.Row0[start + j] * basis[j];
        return p;
    }

    private static void EvaluateStripFrameExact(
        UntrimmedIsoStrip strip,
        double rawT,
        Vec3 refNormal,
        Vec3 refCross,
        out Vec3 edgeTan,
        out Vec3 normal,
        out Vec3 crossTan)
    {
        int n = strip.Row0.Length;
        int deg = strip.AlongDegree;
        double[] knots = strip.AlongKnots != null && strip.AlongKnots.Length == n + deg + 1
            ? BSplineBasis.NormalizeKnots(strip.AlongKnots, deg, n, out _, out _)
            : BSplineBasis.CreateClampedUniformKnots(deg, strip.AlongSpans);

        double u = System.Math.Clamp(rawT, 0.0, 1.0);
        int span = BSplineBasis.FindSpan(n, deg, knots, u);
        int stride = deg + 1;
        Span<double> ders = 2 * stride <= 64 ? stackalloc double[2 * stride] : new double[2 * stride];
        BSplineBasis.EvaluateBasisDerivativesInto(span, u, deg, knots, 1, ders);

        Vec3 su = Vec3.Zero;
        Vec3 crossLeg = Vec3.Zero;
        int start = span - deg;
        double sign = strip.FlipCrossDirection ? 1.0 : -1.0;
        for (int j = 0; j <= deg; j++)
        {
            su += strip.Row0[start + j] * ders[stride + j];
            crossLeg += (strip.Row1[start + j] - strip.Row0[start + j]) * (sign * ders[j]);
        }

        edgeTan = su.UnitizeOrDefault(Vec3.XAxis);
        Vec3 rawN = Vec3.Cross(su, crossLeg);
        if (rawN.TryUnitize(out normal))
        {
            if (Vec3.Dot(normal, refNormal) < 0.0)
                normal = -normal;
        }
        else
        {
            normal = refNormal;
        }

        crossTan = Vec3.Cross(normal, edgeTan).UnitizeOrDefault(refCross);
        if (Vec3.Dot(crossTan, refCross) < 0.0)
            crossTan = -crossTan;
    }
}

/// <summary>
/// Per-station boundary deviation data for real-time viewport deviation comb rendering.
/// </summary>
public readonly record struct AlignDeviationStation(
    double NormalizedU,
    Vec3 Position,
    Vec3 MasterPosition,
    Vec3 SurfaceNormal,
    Vec3 PositionErrorVector,
    double PositionError,
    double TangentAngleDeg,
    double CurvatureSignedDiff,
    double CurvatureAbsError,
    double CurvatureAliasError,
    double CurvatureRelativeError,
    double CurvatureRateSignedDiff,
    double CurvatureRateAbsError);

/// <summary>
/// Combined aggregate min/max boundary continuity metrics and per-station comb samples.
/// </summary>
public sealed class AlignDiagnosticsResult
{
    public required BoundaryContinuityMetrics Metrics { get; init; }
    public double MinPositionError { get; init; }
    public double MinTangentAngleDeg { get; init; }
    public double MinCurvatureAliasError { get; init; }
    public double MinCurvatureRateError { get; init; }
    public required AlignDeviationStation[] Stations { get; init; }
}

/// <summary>
/// Positive 1.0x reference CV arm lengths (in model units, floored at 1e-4) extracted from the
/// canonical original input surface along Start (u=0), Mid (u=0.5), and End (u=1) for rows 0-&gt;1, 1-&gt;2, and 2-&gt;3.
/// </summary>
public readonly record struct AlignBaseArmLengths(
    double StartArm01,
    double EndArm01,
    double MidArm01,
    double StartArm12,
    double EndArm12,
    double MidArm12,
    double StartArm23,
    double EndArm23,
    double MidArm23);

/// <summary>
/// Output of <see cref="AlignSolver.Solve"/>.
/// </summary>
public sealed class AlignSolveResult
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public BSplineSurfaceData? Surface { get; init; }
    public AlignDiagnosticsResult? Diagnostics { get; init; }
    public AlignBaseArmLengths BaseArmLengths { get; init; }
    public bool UsedExactRegimeA { get; init; }
    public int EffectiveAlongDegree { get; init; }
    public int EffectiveAlongSpans { get; init; }
    public int EffectiveCrossDegree { get; init; }
    public int EffectiveCrossSpans { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();

    /// <summary>Canonical control net (nAlong x nCross) after base alignment and blending, before applying CustomCvOffsets.</summary>
    public Vec3[,]? CanonicalBaseControlPoints { get; init; }

    /// <summary>Canonical control net (nAlong x nCross) after applying CustomCvOffsets and continuity Re-Match.</summary>
    public Vec3[,]? CanonicalSolvedControlPoints { get; init; }

    /// <summary>Master boundary parameter tG_i in [0, 1] sampled at each canonical column's Greville abscissa.</summary>
    public double[]? CanonicalColumnMasterT { get; init; }
}
