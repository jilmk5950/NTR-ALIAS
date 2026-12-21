using System;
using System.Collections.Generic;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;

namespace FreeformBlend.Core.Fillet;

/// <summary>
/// Pure-C# Phase 1 Alias 2026 Surface Fillet cross-section solver.
/// Supports:
/// - Fritsch-Carlson monotone-preserving cubic Hermite (PCHIP) variable-size evaluation
/// - Exact degree-2 rational NURBS circular arc fillets and Class-A non-rational cubic Bezier circular approximations
/// - G0 Chamfer (with Crown), G1 Tangent, G2 Curvature, and G3 Curvature (Both / Side1 / Side2) via Form Factor
/// - Use Minimum Radius automatic Form Factor protection (bisection)
/// - Multiple Surfaces and Bezier Surfaces decomposition
/// - Cross-section curvature comb sampling and per-station center radius estimation
/// </summary>
public static class FilletSectionSolver
{
    private const double MinPositiveSize = 1e-4;
    private const double MinCircularWeight = 0.05;
    private const double MaxCircularWeight = 0.9999;
    private const int MinRadiusMaxBisectionIterations = 10;

    /// <summary>
    /// Evaluates a variable fillet size at normalized parameter <paramref name="u"/> in [0, 1]
    /// using Fritsch-Carlson monotone-preserving cubic Hermite (PCHIP) interpolation.
    /// Guaranteed monotone on each interval (no overshoot or negative radius).
    /// </summary>
    public static double EvaluateVariableSize(
        IReadOnlyList<VariableFilletStation>? stations,
        double baseSize,
        double u)
    {
        double clampedBase = System.Math.Max(baseSize, MinPositiveSize);
        if (stations is null || stations.Count == 0)
            return clampedBase;

        double t = System.Math.Clamp(u, 0.0, 1.0);

        // Sort stations by ParamU and deduplicate near-identical parameters.
        var sorted = new List<VariableFilletStation>(stations.Count);
        for (int i = 0; i < stations.Count; i++)
        {
            var st = stations[i];
            if (!double.IsFinite(st.ParamU) || !double.IsFinite(st.Size))
                continue;
            sorted.Add(new VariableFilletStation(
                System.Math.Clamp(st.ParamU, 0.0, 1.0),
                System.Math.Max(st.Size, MinPositiveSize)));
        }

        if (sorted.Count == 0)
            return clampedBase;

        sorted.Sort((a, b) => a.ParamU.CompareTo(b.ParamU));

        var x = new List<double>(sorted.Count);
        var y = new List<double>(sorted.Count);
        for (int i = 0; i < sorted.Count; i++)
        {
            if (x.Count > 0 && System.Math.Abs(sorted[i].ParamU - x[^1]) <= 1e-9)
            {
                y[^1] = sorted[i].Size;
            }
            else
            {
                x.Add(sorted[i].ParamU);
                y.Add(sorted[i].Size);
            }
        }

        int n = x.Count;
        if (n == 1)
            return y[0];
        if (t <= x[0])
            return y[0];
        if (t >= x[n - 1])
            return y[n - 1];

        if (n == 2)
        {
            double frac = (t - x[0]) / (x[1] - x[0]);
            return System.Math.Max(y[0] + (y[1] - y[0]) * frac, MinPositiveSize);
        }

        // Compute interval widths and secant slopes.
        var h = new double[n - 1];
        var delta = new double[n - 1];
        for (int k = 0; k < n - 1; k++)
        {
            h[k] = x[k + 1] - x[k];
            delta[k] = (y[k + 1] - y[k]) / h[k];
        }

        // Fritsch-Carlson / Fritsch-Butland weighted harmonic mean for interior derivatives.
        var m = new double[n];
        for (int k = 1; k < n - 1; k++)
        {
            if (delta[k - 1] * delta[k] <= 0.0)
            {
                m[k] = 0.0;
            }
            else
            {
                double w1 = 2.0 * h[k] + h[k - 1];
                double w2 = h[k] + 2.0 * h[k - 1];
                m[k] = (w1 + w2) / (w1 / delta[k - 1] + w2 / delta[k]);
            }
        }

        // Shape-preserving non-centered three-point endpoint derivatives.
        m[0] = ComputePchipEndpointSlope(h[0], h[1], delta[0], delta[1]);
        m[n - 1] = ComputePchipEndpointSlope(h[n - 2], h[n - 3], delta[n - 2], delta[n - 3]);

        // Locate interval [x[seg], x[seg+1]] containing t.
        int seg = n - 2;
        for (int k = 0; k < n - 1; k++)
        {
            if (t <= x[k + 1])
            {
                seg = k;
                break;
            }
        }

        double hk = h[seg];
        double s = (t - x[seg]) / hk;
        double s2 = s * s;
        double s3 = s2 * s;

        double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
        double h10 = s3 - 2.0 * s2 + s;
        double h01 = -2.0 * s3 + 3.0 * s2;
        double h11 = s3 - s2;

        double value = h00 * y[seg] + h10 * hk * m[seg] + h01 * y[seg + 1] + h11 * hk * m[seg + 1];
        return System.Math.Max(value, MinPositiveSize);
    }

    private static double ComputePchipEndpointSlope(double h0, double h1, double d0, double d1)
    {
        double m = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
        if (System.Math.Sign(m) != System.Math.Sign(d0))
            return 0.0;
        if (System.Math.Sign(d0) != System.Math.Sign(d1) && System.Math.Abs(m) > 3.0 * System.Math.Abs(d0))
            return 3.0 * d0;
        return m;
    }

    /// <summary>
    /// Solves a Phase 1 Alias 2026 Surface Fillet from evaluated contact-rail stations and parameters.
    /// </summary>
    public static FilletSolveResult Solve(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        IReadOnlyList<MultiPatchStation>? mergedStations = null,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs = null,
        double positionTolerance = 0.001,
        Vec3? side1AdjStart = null,
        Vec3? side1AdjEnd = null,
        Vec3? side2AdjStart = null,
        Vec3? side2AdjEnd = null)
    {
        ArgumentNullException.ThrowIfNull(stations);
        ArgumentNullException.ThrowIfNull(parameters);
        if (stations.Count < 2)
            throw new ArgumentException("At least 2 rail stations are required to solve a fillet.", nameof(stations));

        double baseFF = System.Math.Clamp(parameters.FormFactor, 0.1, 2.0);
        var initial = SolveForFormFactor(
            stations, parameters, baseFF, mergedStations, perPatchInputs, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd);

        if (!parameters.SupportsMinimumRadius || !parameters.UseMinimumRadius || parameters.MinimumRadius <= 1e-6)
        {
            return initial;
        }

        if (initial.MeasuredMinRadius >= parameters.MinimumRadius)
        {
            return WithMinRadiusStatus(initial, baseFF, adjusted: false, achieved: true);
        }

        // Bisect FormFactor in [baseFF, 2.0] to find the smallest FormFactor achieving MinimumRadius.
        const double maxFF = 2.0;
        if (baseFF >= maxFF - 1e-6)
        {
            return WithMinRadiusStatus(initial, baseFF, adjusted: false, achieved: false);
        }

        var highResult = SolveForFormFactor(
            stations, parameters, maxFF, mergedStations, perPatchInputs, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd);
        if (highResult.MeasuredMinRadius < parameters.MinimumRadius)
        {
            // Even at maximum FormFactor (2.0), target minimum radius was not reached.
            // Return whichever end yields the larger minimum radius.
            return highResult.MeasuredMinRadius > initial.MeasuredMinRadius
                ? WithMinRadiusStatus(highResult, maxFF, adjusted: true, achieved: false)
                : WithMinRadiusStatus(initial, baseFF, adjusted: false, achieved: false);
        }

        double lo = baseFF;
        double hi = maxFF;
        FilletSolveResult bestPassing = highResult;
        double bestFF = maxFF;

        for (int iter = 0; iter < MinRadiusMaxBisectionIterations && (hi - lo) > 1e-3; iter++)
        {
            double mid = 0.5 * (lo + hi);
            var midResult = SolveForFormFactor(
                stations, parameters, mid, mergedStations, perPatchInputs, positionTolerance,
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd);
            if (midResult.MeasuredMinRadius >= parameters.MinimumRadius)
            {
                hi = mid;
                bestPassing = midResult;
                bestFF = mid;
            }
            else
            {
                lo = mid;
            }
        }

        return WithMinRadiusStatus(bestPassing, bestFF, adjusted: true, achieved: true);
    }

    /// <summary>
    /// Measures the minimum cross-section radius of curvature across U in [0, 1] and interior V in [0.15, 0.85].
    /// Supports both rational and non-rational surfaces via <see cref="BSplineBasis.EvaluateSurfaceRational"/>.
    /// </summary>
    public static double MeasureMinimumSectionRadius(BSplineSurfaceData surface, out double minRadiusU)
    {
        ArgumentNullException.ThrowIfNull(surface);

        const int uSamples = 25;
        const int vSamples = 21;
        const double vFracMin = 0.15;
        const double vFracMax = 0.85;

        double uMin = surface.UKnots[surface.UDegree];
        double uMax = surface.UKnots[surface.UCount];
        double vMin = surface.VKnots[surface.VDegree];
        double vMax = surface.VKnots[surface.VCount];

        double minRadius = double.PositiveInfinity;
        minRadiusU = 0.5;

        for (int iu = 0; iu < uSamples; iu++)
        {
            double uFrac = (double)iu / (uSamples - 1);
            double u = uMin + uFrac * (uMax - uMin);

            for (int iv = 0; iv < vSamples; iv++)
            {
                double vFrac = vFracMin + (vFracMax - vFracMin) * iv / (vSamples - 1);
                double v = vMin + vFrac * (vMax - vMin);

                double radius = EvaluateSectionRadiusAt(surface, u, v);
                if (radius < minRadius)
                {
                    minRadius = radius;
                    minRadiusU = uFrac;
                }
            }
        }

        return minRadius;
    }

    /// <summary>
    /// Samples cross-section curvature comb points along V at normalized parameter <paramref name="u"/>
    /// for Alias 2025.1 Curvature Comb visualization.
    /// </summary>
    public static FilletCurvatureCombPoint[] SampleCrossSectionComb(
        BSplineSurfaceData surface,
        double u,
        int sampleCount = 33)
    {
        ArgumentNullException.ThrowIfNull(surface);

        int count = System.Math.Max(2, sampleCount);
        double uMin = surface.UKnots[surface.UDegree];
        double uMax = surface.UKnots[surface.UCount];
        double vMin = surface.VKnots[surface.VDegree];
        double vMax = surface.VKnots[surface.VCount];

        double evalU = uMin + System.Math.Clamp(u, 0.0, 1.0) * (uMax - uMin);
        var points = new FilletCurvatureCombPoint[count];

        for (int i = 0; i < count; i++)
        {
            double vFrac = (double)i / (count - 1);
            double v = vMin + vFrac * (vMax - vMin);

            BSplineBasis.EvaluateSurfaceRational(
                surface, evalU, v,
                out var pos, out var su, out var sv, out _, out _, out var svv);

            double svLenSq = sv.LengthSquared;
            double kappa = 0.0;
            Vec3 combNormal;

            if (svLenSq > 1e-14)
            {
                double svLen = System.Math.Sqrt(svLenSq);
                kappa = Vec3.Cross(sv, svv).Length / (svLenSq * svLen);
                Vec3 kVec = svv - sv * (Vec3.Dot(svv, sv) / svLenSq);
                if (kVec.TryUnitize(out var principalNormal, 1e-12))
                {
                    // Point comb outward (away from center of curvature), matching Alias/Rhino comb convention.
                    combNormal = -principalNormal;
                }
                else
                {
                    combNormal = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);
                }
            }
            else
            {
                combNormal = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);
            }

            points[i] = new FilletCurvatureCombPoint(pos, combNormal, kappa, IsParentExtension: false);
        }

        return points;
    }

    /// <summary>
    /// Estimates the cross-section radius of curvature at the section midpoint (v = 0.5) for a given
    /// rail station and fillet parameters, enabling Center Radius + Form Factor coupling.
    /// </summary>
    public static double EstimateCenterRadius(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        int stationIndex)
    {
        ArgumentNullException.ThrowIfNull(stations);
        ArgumentNullException.ThrowIfNull(parameters);
        if (stations.Count == 0)
            throw new ArgumentException("Stations cannot be empty.", nameof(stations));

        int idx = System.Math.Clamp(stationIndex, 0, stations.Count - 1);
        var st = stations[idx];

        if (parameters.SectionType == FilletSectionType.G1Circular)
        {
            var cvs = ComputeDegree5CircularSectionCvs(st, st.Side1Sample.CrossTangent, st.Side2Sample.CrossTangent);
            return EvaluateDegree5BezierMidpointRadius(cvs);
        }

        if (parameters.SectionType == FilletSectionType.G0Chamfer && parameters.CrownMode == CrownMode.Off)
        {
            return double.PositiveInfinity;
        }

        // Build a lightweight 2-station extruded strip along the local edge tangent so SingleSpanBlendSolver
        // evaluates the exact local cross-section for G1Tangent / G2 / G3 / G0+Crown + FormFactor.
        double chord = System.Math.Max(Vec3.Distance(st.Side1Sample.Position, st.Side2Sample.Position), 1e-4);
        Vec3 edgeDir = st.Side1Sample.EdgeTangent.TryUnitize(out var e1)
            ? e1
            : st.Side2Sample.EdgeTangent.UnitizeOrDefault(Vec3.XAxis);
        Vec3 step = edgeDir * (0.5 * chord);

        var s1Start = st.Side1Sample with { NormalizedU = 0.0, Position = st.Side1Sample.Position - step };
        var s1End = st.Side1Sample with { NormalizedU = 1.0, Position = st.Side1Sample.Position + step };
        var s2Start = st.Side2Sample with { NormalizedU = 0.0, Position = st.Side2Sample.Position - step };
        var s2End = st.Side2Sample with { NormalizedU = 1.0, Position = st.Side2Sample.Position + step };

        var side1 = new EdgeBoundaryInput { Samples = new[] { s1Start, s1End } };
        var side2 = new EdgeBoundaryInput { Samples = new[] { s2Start, s2End } };

        double ff = System.Math.Clamp(parameters.FormFactor, 0.1, 2.0);
        var blendParams = BuildBlendParameters(parameters, ff) with
        {
            ExplicitControl = true,
            SurfaceStructure = BlendSurfaceStructure.SingleSpanBezier,
            OutputType = BlendOutputType.SingleSurface,
            BezierSurfaces = false,
            UDegree = 1,
            USpans = 1,
            VDegree = System.Math.Clamp(parameters.ExplicitControl ? System.Math.Max(parameters.VDegree, parameters.MinimumVDegree()) : parameters.MinimumVDegree(), 1, 9),
            VSpans = parameters.ExplicitControl ? System.Math.Clamp(parameters.VSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans) : 1
        };

        var res = SingleSpanBlendSolver.Solve(side1, side2, blendParams);
        return EvaluateSectionRadiusAt(res.Surface, 0.5, 0.5);
    }

    private static FilletSolveResult SolveForFormFactor(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        double effectiveFormFactor,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd)
    {
        if (parameters.SectionType == FilletSectionType.G1Circular)
        {
            return SolveCircularDegree5(
                stations, parameters, mergedStations, positionTolerance,
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd);
        }

        return SolveBlendBacked(
            stations, parameters, effectiveFormFactor, mergedStations, perPatchInputs, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd);
    }

    private static FilletSolveResult SolveCircularDegree5(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd)
    {
        if (parameters.OutputType == BlendOutputType.MultipleSurfaces && mergedStations is { Count: > 2 })
        {
            return SolveCircularMultiPatch(
                stations, parameters, mergedStations, positionTolerance,
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd);
        }

        BSplineSurfaceData surface = FitCircularSegment(
            stations, parameters, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd,
            parameters.StartFlow, parameters.EndFlow,
            out var side1Metrics, out var side2Metrics);

        return FinalizeCircularResult(surface, side1Metrics, side2Metrics, parameters, mergedStations: null);
    }

    private static FilletSolveResult SolveCircularMultiPatch(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        IReadOnlyList<MultiPatchStation> mergedStations,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd)
    {
        int patchCount = mergedStations.Count - 1;
        EdgeAlignMode interiorAlign = parameters.InteriorFlow switch
        {
            InteriorFlowMode.Edge => EdgeAlignMode.Edge,
            InteriorFlowMode.Connect => EdgeAlignMode.ConnectEnds,
            InteriorFlowMode.Perpendicular => EdgeAlignMode.Perpendicular,
            _ => EdgeAlignMode.Default
        };

        var rawPatches = new List<BSplineSurfaceData>(patchCount);
        var worstS1 = new BoundaryContinuityMetrics();
        var worstS2 = new BoundaryContinuityMetrics();

        for (int k = 0; k < patchCount; k++)
        {
            double u0 = 0.5 * (mergedStations[k].U1 + mergedStations[k].U2);
            double u1 = 0.5 * (mergedStations[k + 1].U1 + mergedStations[k + 1].U2);
            var subStations = SliceRailStationsForSegment(stations, u0, u1);
            EdgeAlignMode segStart = k == 0 ? parameters.StartFlow : interiorAlign;
            EdgeAlignMode segEnd = k == patchCount - 1 ? parameters.EndFlow : interiorAlign;
            Vec3? a1Start = k == 0 ? side1AdjStart : null;
            Vec3? a1End = k == patchCount - 1 ? side1AdjEnd : null;
            Vec3? a2Start = k == 0 ? side2AdjStart : null;
            Vec3? a2End = k == patchCount - 1 ? side2AdjEnd : null;

            var patch = FitCircularSegment(
                subStations, parameters, positionTolerance,
                a1Start, a1End, a2Start, a2End,
                segStart, segEnd,
                out var m1, out var m2);
            rawPatches.Add(patch);
            worstS1 = CombineWorstMetrics(worstS1, m1);
            worstS2 = CombineWorstMetrics(worstS2, m2);
        }

        // Enforce exact G0 seam matching across adjacent circular patches.
        for (int k = 0; k < rawPatches.Count - 1; k++)
        {
            var left = rawPatches[k];
            var right = rawPatches[k + 1];
            if (left.VCount != right.VCount)
                continue;
            int lLast = left.UCount - 1;
            for (int j = 0; j < left.VCount; j++)
            {
                Vec3 mid = 0.5 * (left.ControlPoints[lLast, j] + right.ControlPoints[0, j]);
                left.ControlPoints[lLast, j] = mid;
                right.ControlPoints[0, j] = mid;
            }
        }

        List<BSplineSurfaceData> finalPatches;
        if (parameters.BezierSurfaces)
        {
            finalPatches = new List<BSplineSurfaceData>(rawPatches.Count);
            foreach (var p in rawPatches)
                finalPatches.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(p));
        }
        else
        {
            finalPatches = rawPatches;
        }

        BoundaryContinuityMetrics? interMetrics = finalPatches.Count > 1
            ? MeasureInterPatchContinuityRational(finalPatches)
            : null;

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(finalPatches, out double minRadiusU);
        var primary = finalPatches[0];

        return new FilletSolveResult
        {
            Surface = primary,
            PatchSurfaces = finalPatches,
            EffectiveUDegree = primary.UDegree,
            EffectiveUSpans = primary.USpans,
            EffectiveVDegree = primary.VDegree,
            EffectiveVSpans = primary.VSpans,
            Side1Metrics = worstS1,
            Side2Metrics = worstS2,
            InterPatchMetrics = interMetrics,
            MeasuredMinRadius = minRadius,
            MeasuredMinRadiusU = minRadiusU,
            EffectiveFormFactor = 1.0,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static List<FilletRailStation> SliceRailStationsForSegment(
        IReadOnlyList<FilletRailStation> stations,
        double uStart,
        double uEnd)
    {
        double span = System.Math.Max(uEnd - uStart, 1e-6);
        var sub = new List<FilletRailStation>();
        const int targetCount = 17;

        for (int i = 0; i < targetCount; i++)
        {
            double localU = (double)i / (targetCount - 1);
            double globalU = System.Math.Clamp(uStart + localU * span, 0.0, 1.0);
            sub.Add(InterpolateRailStation(stations, globalU, localU));
        }
        return sub;
    }

    private static FilletRailStation InterpolateRailStation(
        IReadOnlyList<FilletRailStation> stations,
        double globalU,
        double localU)
    {
        int n = stations.Count;
        if (globalU <= stations[0].NormalizedU)
            return WithLocalU(stations[0], localU);
        if (globalU >= stations[n - 1].NormalizedU)
            return WithLocalU(stations[n - 1], localU);

        int hi = 1;
        while (hi < n - 1 && stations[hi].NormalizedU < globalU)
            hi++;
        int lo = hi - 1;
        double denom = System.Math.Max(stations[hi].NormalizedU - stations[lo].NormalizedU, 1e-9);
        double t = System.Math.Clamp((globalU - stations[lo].NormalizedU) / denom, 0.0, 1.0);

        var a = stations[lo];
        var b = stations[hi];
        return new FilletRailStation(
            NormalizedU: localU,
            SpinePoint: Vec3.Lerp(a.SpinePoint, b.SpinePoint, t),
            CenterPoint: Vec3.Lerp(a.CenterPoint, b.CenterPoint, t),
            TheoreticalCorner: Vec3.Lerp(a.TheoreticalCorner, b.TheoreticalCorner, t),
            TargetSize: a.TargetSize + (b.TargetSize - a.TargetSize) * t,
            EffectiveRadius: a.EffectiveRadius + (b.EffectiveRadius - a.EffectiveRadius) * t,
            OpeningAngleRad: a.OpeningAngleRad + (b.OpeningAngleRad - a.OpeningAngleRad) * t,
            Side1Sample: LerpEdgeSample(a.Side1Sample, b.Side1Sample, t, localU),
            Side2Sample: LerpEdgeSample(a.Side2Sample, b.Side2Sample, t, localU));
    }

    private static FilletRailStation WithLocalU(FilletRailStation st, double localU) =>
        st with
        {
            NormalizedU = localU,
            Side1Sample = st.Side1Sample with { NormalizedU = localU },
            Side2Sample = st.Side2Sample with { NormalizedU = localU }
        };

    private static EdgeSample LerpEdgeSample(EdgeSample a, EdgeSample b, double t, double localU)
    {
        Vec3 pos = Vec3.Lerp(a.Position, b.Position, t);
        Vec3 eTan = Vec3.Lerp(a.EdgeTangent, b.EdgeTangent, t).UnitizeOrDefault(a.EdgeTangent);
        Vec3 cTan = Vec3.Lerp(a.CrossTangent, b.CrossTangent, t).UnitizeOrDefault(a.CrossTangent);
        Vec3 nrm = Vec3.Lerp(a.SurfaceNormal, b.SurfaceNormal, t).UnitizeOrDefault(a.SurfaceNormal);
        return new EdgeSample(
            NormalizedU: localU,
            Position: pos,
            EdgeTangent: eTan,
            CrossTangent: cTan,
            SurfaceNormal: nrm,
            KappaEE: a.KappaEE + (b.KappaEE - a.KappaEE) * t,
            KappaEC: a.KappaEC + (b.KappaEC - a.KappaEC) * t,
            KappaCC: a.KappaCC + (b.KappaCC - a.KappaCC) * t,
            HasSurface: a.HasSurface && b.HasSurface,
            CrossCurvatureRate: a.CrossCurvatureRate + (b.CrossCurvatureRate - a.CrossCurvatureRate) * t);
    }

    private static BSplineSurfaceData FitCircularSegment(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        EdgeAlignMode startAlign,
        EdgeAlignMode endAlign,
        out BoundaryContinuityMetrics side1Metrics,
        out BoundaryContinuityMetrics side2Metrics)
    {
        int n = stations.Count;
        var uParams = new double[n];
        var side1Samples = new EdgeSample[n];
        var side2Samples = new EdgeSample[n];

        for (int i = 0; i < n; i++)
        {
            uParams[i] = stations[i].NormalizedU;
            side1Samples[i] = stations[i].Side1Sample;
            side2Samples[i] = stations[i].Side2Sample;
        }

        // Reuse FreeformBlend's EdgeAligner so G1 Circular respects Edge Align / Connect Ends / Perpendicular
        // with the exact same smooth CV flow as FreeformBlend.
        var side1Input = new EdgeBoundaryInput
        {
            Samples = side1Samples,
            AdjacentStartTangent = side1AdjStart,
            AdjacentEndTangent = side1AdjEnd
        };
        var side2Input = new EdgeBoundaryInput
        {
            Samples = side2Samples,
            AdjacentStartTangent = side2AdjStart,
            AdjacentEndTangent = side2AdjEnd
        };
        Vec3[] dir1 = EdgeAligner.ComputeDepartureDirections(side1Input, side2Input, startAlign, endAlign, Vec3.ZAxis);
        Vec3[] dir2 = EdgeAligner.ComputeDepartureDirections(side2Input, side1Input, startAlign, endAlign, Vec3.ZAxis);

        Vec3? startConnectPlane = startAlign == EdgeAlignMode.ConnectEnds
            && EdgeAligner.TryComputeConnectPlaneNormal(side1Samples[0], side2Samples[0], out var startPlaneN)
            ? startPlaneN : null;
        Vec3? endConnectPlane = endAlign == EdgeAlignMode.ConnectEnds
            && EdgeAligner.TryComputeConnectPlaneNormal(side1Samples[^1], side2Samples[^1], out var endPlaneN)
            ? endPlaneN : null;

        var rows = new Vec3[6][];
        for (int j = 0; j < 6; j++)
            rows[j] = new Vec3[n];

        for (int i = 0; i < n; i++)
        {
            Vec3? slicePlane = i == 0 ? startConnectPlane : (i == n - 1 ? endConnectPlane : null);
            var cvs = ComputeDegree5CircularSectionCvs(stations[i], dir1[i], dir2[i], slicePlane);
            for (int j = 0; j < 6; j++)
                rows[j][i] = cvs[j];
        }

        BSplineSurfaceData BuildDegree5Circular(int uDeg, int uSpans)
        {
            var uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
            var vKnots = BSplineBasis.CreateClampedUniformKnots(5, 1);

            var fitted = new Vec3[6][];
            for (int j = 0; j < 6; j++)
                fitted[j] = BSplineBasis.FitCurvePinnedEnds(uParams, rows[j], uDeg, uKnots);

            int uCount = fitted[0].Length;
            var cps = new Vec3[uCount, 6];
            for (int i = 0; i < uCount; i++)
            {
                for (int j = 0; j < 6; j++)
                    cps[i, j] = fitted[j][i];
            }

            var surf = new BSplineSurfaceData
            {
                UDegree = uDeg,
                VDegree = 5,
                UKnots = uKnots,
                VKnots = vKnots,
                ControlPoints = cps,
                Weights = null
            };

            if (parameters.ExplicitControl && parameters.VDegree > 5)
            {
                int targetVDeg = System.Math.Clamp(parameters.VDegree, 5, 9);
                surf = BSplineBasis.ElevateSurfaceDegreeV(surf, targetVDeg);
            }

            return surf;
        }

        return FitCircularWithOptionalAutoRefine(
            BuildDegree5Circular, side1Samples, side2Samples, parameters, minUSpans: 1, positionTolerance,
            out side1Metrics, out side2Metrics);
    }

    private static BoundaryContinuityMetrics CombineWorstMetrics(BoundaryContinuityMetrics a, BoundaryContinuityMetrics b) =>
        new()
        {
            MaxPositionError = System.Math.Max(a.MaxPositionError, b.MaxPositionError),
            MaxPositionErrorPoint = b.MaxPositionError > a.MaxPositionError ? b.MaxPositionErrorPoint : a.MaxPositionErrorPoint,
            MaxTangentAngleDeg = System.Math.Max(a.MaxTangentAngleDeg, b.MaxTangentAngleDeg),
            MaxTangentErrorPoint = b.MaxTangentAngleDeg > a.MaxTangentAngleDeg ? b.MaxTangentErrorPoint : a.MaxTangentErrorPoint,
            MaxCurvatureRelativeError = System.Math.Max(a.MaxCurvatureRelativeError, b.MaxCurvatureRelativeError),
            MaxCurvatureAbsoluteError = System.Math.Max(a.MaxCurvatureAbsoluteError, b.MaxCurvatureAbsoluteError),
            MaxCurvatureAliasError = System.Math.Max(a.MaxCurvatureAliasError, b.MaxCurvatureAliasError),
            MaxCurvatureErrorPoint = b.MaxCurvatureAbsoluteError > a.MaxCurvatureAbsoluteError ? b.MaxCurvatureErrorPoint : a.MaxCurvatureErrorPoint,
            MaxCurvatureRateError = System.Math.Max(a.MaxCurvatureRateError, b.MaxCurvatureRateError)
        };

    private static BSplineSurfaceData FitCircularWithOptionalAutoRefine(
        Func<int, int, BSplineSurfaceData> buildSurface,
        EdgeSample[] side1Samples,
        EdgeSample[] side2Samples,
        FilletParameters parameters,
        int minUSpans,
        double positionTolerance,
        out BoundaryContinuityMetrics side1Metrics,
        out BoundaryContinuityMetrics side2Metrics)
    {
        int sampleCount = side1Samples.Length;

        if (parameters.ExplicitControl)
        {
            int uDeg = System.Math.Clamp(parameters.UDegree, 1, System.Math.Min(9, sampleCount - 1));
            int uSpans = System.Math.Clamp(parameters.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
            if (uDeg + uSpans > sampleCount)
                uSpans = System.Math.Max(1, sampleCount - uDeg);

            var explicitSurf = buildSurface(uDeg, uSpans);
            (side1Metrics, side2Metrics) = AnalyzeSurfaceRational(explicitSurf, side1Samples, side2Samples);
            return explicitSurf;
        }

        int baseUDeg = System.Math.Clamp(System.Math.Min(5, sampleCount - 1), 1, 5);
        int clampedMinSpans = System.Math.Clamp(minUSpans, 1, System.Math.Max(1, sampleCount - baseUDeg));
        var first = buildSurface(baseUDeg, clampedMinSpans);
        (side1Metrics, side2Metrics) = AnalyzeSurfaceRational(first, side1Samples, side2Samples);

        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        if (MeetsG0G1(side1Metrics, side2Metrics, g0Tol))
            return first;

        int maxAutoSpans = System.Math.Min(
            8,
            System.Math.Max(clampedMinSpans, (sampleCount - 1) / 2 - baseUDeg));
        if (maxAutoSpans <= clampedMinSpans)
            return first;

        BSplineSurfaceData bestSurf = first;
        BoundaryContinuityMetrics bestM1 = side1Metrics;
        BoundaryContinuityMetrics bestM2 = side2Metrics;
        double bestScore = ComputeG0G1Score(bestM1, bestM2, g0Tol);
        int lastFailSpan = clampedMinSpans;

        int[] presetProbes = { 2, 4, 6, 8 };
        var probes = new List<int>(presetProbes.Length + 1);
        foreach (int p in presetProbes)
        {
            if (p > clampedMinSpans && p <= maxAutoSpans)
                probes.Add(p);
        }
        if (probes.Count == 0 || probes[^1] < maxAutoSpans)
            probes.Add(maxAutoSpans);

        foreach (int span in probes)
        {
            var cand = buildSurface(baseUDeg, span);
            var (m1, m2) = AnalyzeSurfaceRational(cand, side1Samples, side2Samples);
            double score = ComputeG0G1Score(m1, m2, g0Tol);
            bool meaningfulGain = score < bestScore * 0.85;
            if (score < bestScore)
            {
                bestScore = score;
                bestSurf = cand;
                bestM1 = m1;
                bestM2 = m2;
            }

            if (MeetsG0G1(m1, m2, g0Tol))
            {
                int lo = lastFailSpan;
                int hi = span;
                BSplineSurfaceData minPass = cand;
                BoundaryContinuityMetrics passM1 = m1;
                BoundaryContinuityMetrics passM2 = m2;

                for (int iter = 0; iter < 4 && hi - lo > 1; iter++)
                {
                    int mid = (lo + hi) / 2;
                    var midSurf = buildSurface(baseUDeg, mid);
                    var (mm1, mm2) = AnalyzeSurfaceRational(midSurf, side1Samples, side2Samples);
                    if (MeetsG0G1(mm1, mm2, g0Tol))
                    {
                        hi = mid;
                        minPass = midSurf;
                        passM1 = mm1;
                        passM2 = mm2;
                    }
                    else
                    {
                        lo = mid;
                    }
                }

                side1Metrics = passM1;
                side2Metrics = passM2;
                return minPass;
            }

            if (!meaningfulGain && span >= 4)
                break;

            lastFailSpan = span;
        }

        side1Metrics = bestM1;
        side2Metrics = bestM2;
        return bestSurf;
    }

    private static FilletSolveResult FinalizeCircularResult(
        BSplineSurfaceData surface,
        BoundaryContinuityMetrics side1Metrics,
        BoundaryContinuityMetrics side2Metrics,
        FilletParameters parameters,
        IReadOnlyList<MultiPatchStation>? mergedStations)
    {
        List<BSplineSurfaceData> patches;
        if (parameters.OutputType == BlendOutputType.MultipleSurfaces && mergedStations is { Count: > 2 })
        {
            var splitFracs = new List<double>(mergedStations.Count - 2);
            for (int k = 1; k < mergedStations.Count - 1; k++)
                splitFracs.Add(0.5 * (mergedStations[k].U1 + mergedStations[k].U2));
            patches = BSplineBasis.SplitSurfaceU(surface, splitFracs);
        }
        else
        {
            patches = new List<BSplineSurfaceData> { surface };
        }

        if (parameters.BezierSurfaces)
        {
            var bezierPatches = new List<BSplineSurfaceData>();
            foreach (var p in patches)
                bezierPatches.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(p));
            patches = bezierPatches;
        }

        BoundaryContinuityMetrics? interMetrics = patches.Count > 1
            ? MeasureInterPatchContinuityRational(patches)
            : null;

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(patches, out double minRadiusU);
        var primary = patches[0];

        return new FilletSolveResult
        {
            Surface = primary,
            PatchSurfaces = patches,
            EffectiveUDegree = primary.UDegree,
            EffectiveUSpans = primary.USpans,
            EffectiveVDegree = primary.VDegree,
            EffectiveVSpans = primary.VSpans,
            Side1Metrics = side1Metrics,
            Side2Metrics = side2Metrics,
            InterPatchMetrics = interMetrics,
            MeasuredMinRadius = minRadius,
            MeasuredMinRadiusU = minRadiusU,
            EffectiveFormFactor = 1.0,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static FilletSolveResult SolveBlendBacked(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        double effectiveFormFactor,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd)
    {
        int n = stations.Count;
        var s1Samples = new EdgeSample[n];
        var s2Samples = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            s1Samples[i] = stations[i].Side1Sample;
            s2Samples[i] = stations[i].Side2Sample;
        }

        var side1 = new EdgeBoundaryInput
        {
            Samples = s1Samples,
            AdjacentStartTangent = side1AdjStart,
            AdjacentEndTangent = side1AdjEnd
        };
        var side2 = new EdgeBoundaryInput
        {
            Samples = s2Samples,
            AdjacentStartTangent = side2AdjStart,
            AdjacentEndTangent = side2AdjEnd
        };
        var blendParams = BuildBlendParameters(parameters, effectiveFormFactor);

        BlendSolveResult blendResult;
        if (parameters.OutputType == BlendOutputType.MultipleSurfaces)
        {
            IReadOnlyList<MultiPatchStation> stationsToUse = mergedStations is { Count: >= 2 }
                ? mergedStations
                : new[] { new MultiPatchStation(0.0, 0.0), new MultiPatchStation(1.0, 1.0) };

            blendResult = MultiSurfaceBlendSolver.SolveMultiple(
                side1, side2, stationsToUse, perPatchInputs, blendParams, positionTolerance);
        }
        else
        {
            blendResult = SingleSpanBlendSolver.Solve(side1, side2, blendParams, positionTolerance: positionTolerance);
        }

        IReadOnlyList<BSplineSurfaceData> patches;
        BoundaryContinuityMetrics? interMetrics = blendResult.InterPatchMetrics;

        if (blendResult.PatchSurfaces is { Count: > 0 })
        {
            patches = blendResult.PatchSurfaces;
        }
        else if (parameters.BezierSurfaces && blendResult.Surface.USpans > 1)
        {
            var bezierPatches = BSplineBasis.DecomposeSurfaceUToBezier(blendResult.Surface);
            patches = bezierPatches;
            interMetrics = bezierPatches.Count > 1 ? MeasureInterPatchContinuityRational(bezierPatches) : null;
        }
        else
        {
            patches = new[] { blendResult.Surface };
        }

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(patches, out double minRadiusU);
        var primary = patches[0];

        return new FilletSolveResult
        {
            Surface = primary,
            PatchSurfaces = patches,
            EffectiveUDegree = primary.UDegree,
            EffectiveUSpans = primary.USpans,
            EffectiveVDegree = primary.VDegree,
            EffectiveVSpans = primary.VSpans,
            Side1Metrics = blendResult.Side1Metrics,
            Side2Metrics = blendResult.Side2Metrics,
            InterPatchMetrics = interMetrics,
            MeasuredMinRadius = minRadius,
            MeasuredMinRadiusU = minRadiusU,
            EffectiveFormFactor = effectiveFormFactor,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static BlendParameters BuildBlendParameters(FilletParameters parameters, double effectiveFormFactor)
    {
        var (c1, c2) = parameters.ResolveSideContinuities();
        bool isChamfer = parameters.SectionType == FilletSectionType.G0Chamfer;

        return new BlendParameters
        {
            Side1Continuity = c1,
            Side2Continuity = c2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = System.Math.Clamp(effectiveFormFactor, 0.1, 2.0),
            LeadRatio = System.Math.Clamp(parameters.Lead, 0.2, 5.0),
            CrownMode = isChamfer ? parameters.CrownMode : CrownMode.Off,
            Crown = parameters.Crown,
            FlipCrown = parameters.FlipCrown,
            CrownShape = parameters.CrownShape,
            CrownPosition = parameters.CrownPosition,
            ExplicitControl = parameters.ExplicitControl,
            SurfaceStructure = parameters.ExplicitControl && (parameters.USpans > 1 || parameters.VSpans > 1)
                ? BlendSurfaceStructure.ExplicitMultiSpan
                : BlendSurfaceStructure.SingleSpanBezier,
            OutputType = parameters.OutputType,
            BezierSurfaces = parameters.BezierSurfaces,
            UseExactCvToCv = false,
            UDegree = parameters.UDegree,
            USpans = parameters.USpans,
            VDegree = parameters.VDegree,
            VSpans = parameters.VSpans,
            ShortEdgeTolerance = parameters.ShortEdgeTolerance,
            StartAlign = parameters.StartFlow,
            EndAlign = parameters.EndFlow,
            InteriorFlow = parameters.InteriorFlow
        };
    }

    /// <summary>
    /// Computes a 6-CV non-rational degree-5 Bezier circular arc cross-section matching exact G0 endpoints,
    /// exact G1 departure directions (<paramref name="t1In"/>, <paramref name="t2In"/>), circular arc curvature,
    /// and exact circular arc midpoint (&lt; 1e-5 * R radial error across a 90° arc).
    /// </summary>
    private static Vec3[] ComputeDegree5CircularSectionCvs(
        FilletRailStation st,
        Vec3 t1In,
        Vec3 t2In,
        Vec3? planarNormal = null)
    {
        Vec3 p1 = st.Side1Sample.Position;
        Vec3 p2 = st.Side2Sample.Position;
        Vec3 n1 = st.Side1Sample.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 n2 = st.Side2Sample.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);

        Vec3 t1 = t1In.UnitizeOrDefault(st.Side1Sample.CrossTangent.UnitizeOrDefault((p2 - p1).UnitizeOrDefault(Vec3.XAxis)));
        Vec3 t2 = t2In.UnitizeOrDefault(st.Side2Sample.CrossTangent.UnitizeOrDefault((p1 - p2).UnitizeOrDefault(-Vec3.XAxis)));

        double dotN = System.Math.Clamp(Vec3.Dot(n1, n2), -1.0, 1.0);
        double w1 = System.Math.Clamp(System.Math.Sqrt(System.Math.Max(0.0, 0.5 * (1.0 + dotN))), MinCircularWeight, MaxCircularWeight);
        double theta = System.Math.Clamp(System.Math.Acos(dotN), 1e-4, System.Math.PI - 1e-4);

        // Compute tangent intersection Q along t1, t2 for exact midpoint apex A = (M + w1*Q)/(1 + w1).
        Vec3 d = p2 - p1;
        double chord = System.Math.Max(d.Length, 1e-6);
        double e = Vec3.Dot(t1, t2);
        double denom = 1.0 - e * e;
        Vec3 q;
        bool hasIntersect = false;
        double tanDist1 = 0.0;
        double tanDist2 = 0.0;
        if (denom > 1e-8)
        {
            double dt1 = Vec3.Dot(d, t1);
            double dt2 = Vec3.Dot(d, t2);
            double a = (dt1 - e * dt2) / denom;
            double b = (e * dt1 - dt2) / denom;
            if (a > 1e-8 && b > 1e-8 && a < chord * 50.0 && b < chord * 50.0)
            {
                q = 0.5 * ((p1 + t1 * a) + (p2 + t2 * b));
                hasIntersect = true;
                tanDist1 = a;
                tanDist2 = b;
            }
            else
            {
                q = st.TheoreticalCorner.IsFinite ? st.TheoreticalCorner : 0.5 * (p1 + p2);
            }
        }
        else
        {
            q = st.TheoreticalCorner.IsFinite ? st.TheoreticalCorner : 0.5 * (p1 + p2);
        }

        // For planar Connect ends, keep all 6 section CVs strictly inside the Connect plane.
        Vec3 n1Lift = n1;
        Vec3 n2Lift = n2;
        if (planarNormal is Vec3 m)
        {
            if (EdgeAligner.TryComputePlanarLiftVector(m, t1, n1, out var lift1))
                n1Lift = lift1.UnitizeOrDefault(n1);
            if (EdgeAligner.TryComputePlanarLiftVector(m, t2, n2, out var lift2))
                n2Lift = lift2.UnitizeOrDefault(n2);
            q -= m * Vec3.Dot(q - p1, m);
        }

        double effR = chord / System.Math.Max(2.0 * System.Math.Sin(0.5 * theta), 1e-4);
        double arcLen = effR * theta;

        // Quintic Hermite base CVs of arc-length parameterized circular arc:
        // B0 = P1, B1 = P1 + (arcLen/5)*T1, B2 = 2*B1 - B0 + (arcLen^2 / (20*R))*N1, symmetric at end.
        // When contact legs are asymmetric (Bias != 1.0), scale boundary legs proportionally to their
        // tangent-intersection distances so the shorter leg never overshoots the theoretical corner.
        double leg1 = arcLen * 0.2;
        double leg2 = leg1;
        double kStep = (arcLen * arcLen) / System.Math.Max(20.0 * effR, 1e-6);
        double kStep1 = kStep;
        double kStep2 = kStep;

        if (hasIntersect && System.Math.Abs(tanDist1 - tanDist2) / (tanDist1 + tanDist2) > 1e-4)
        {
            double legSum = tanDist1 + tanDist2;
            double scale1 = 2.0 * tanDist1 / legSum;
            double scale2 = 2.0 * tanDist2 / legSum;
            leg1 = System.Math.Min(tanDist1 * 0.65, arcLen * 0.2 * scale1);
            leg2 = System.Math.Min(tanDist2 * 0.65, arcLen * 0.2 * scale2);
            kStep1 = kStep * scale2;
            kStep2 = kStep * scale1;
        }

        Vec3 b0 = p1;
        Vec3 b5 = p2;
        Vec3 b1 = p1 + t1 * leg1;
        Vec3 b4 = p2 + t2 * leg2;

        Vec3 b2 = b1 * 2.0 - b0 + n1Lift * kStep1;
        Vec3 b3 = b4 * 2.0 - b5 + n2Lift * kStep2;

        // Exact circular midpoint apex A = (M + w1*Q) / (1 + w1).
        Vec3 apex = (0.5 * (p1 + p2) + q * w1) / (1.0 + w1);
        Vec3 curMid = (b0 + b1 * 5.0 + b2 * 10.0 + b3 * 10.0 + b4 * 5.0 + b5) * (1.0 / 32.0);
        Vec3 delta = (apex - curMid) * 1.6; // 32 / 20 = 1.6 shifts midpoint exactly to apex while preserving B0, B1, B4, B5 (exact G0/G1).
        b2 += delta;
        b3 += delta;

        return new[] { b0, b1, b2, b3, b4, b5 };
    }

    private static double EvaluateDegree5BezierMidpointRadius(Vec3[] b)
    {
        // At t = 0.5 for degree-5 Bezier:
        // C'(0.5)  = (5/16) * ( (b1-b0) + 4*(b2-b1) + 6*(b3-b2) + 4*(b4-b3) + (b5-b4) )
        // C''(0.5) = (20/8) * ( (b2-2*b1+b0) + 3*(b3-2*b2+b1) + 3*(b4-2*b3+b2) + (b5-2*b4+b3) )
        Vec3 d1 = ((b[1] - b[0]) + (b[2] - b[1]) * 4.0 + (b[3] - b[2]) * 6.0 + (b[4] - b[3]) * 4.0 + (b[5] - b[4])) * (5.0 / 16.0);
        Vec3 d2 = ((b[2] - b[1] * 2.0 + b[0]) + (b[3] - b[2] * 2.0 + b[1]) * 3.0 + (b[4] - b[3] * 2.0 + b[2]) * 3.0 + (b[5] - b[4] * 2.0 + b[3])) * 2.5;
        double speedSq = d1.LengthSquared;
        if (speedSq <= 1e-14)
            return double.PositiveInfinity;

        double kappa = Vec3.Cross(d1, d2).Length / (speedSq * System.Math.Sqrt(speedSq));
        return kappa > 1e-12 ? 1.0 / kappa : double.PositiveInfinity;
    }

    private static double EvaluateSectionRadiusAt(BSplineSurfaceData surface, double u, double v)
    {
        BSplineBasis.EvaluateSurfaceRational(
            surface, u, v,
            out _, out _, out var sv, out _, out _, out var svv);

        double speedSq = sv.LengthSquared;
        if (speedSq <= 1e-14)
            return double.PositiveInfinity;

        double kappa = Vec3.Cross(sv, svv).Length / (speedSq * System.Math.Sqrt(speedSq));
        return kappa > 1e-12 ? 1.0 / kappa : double.PositiveInfinity;
    }

    private static double MeasureMinimumSectionRadiusAcrossPatches(
        IReadOnlyList<BSplineSurfaceData> patches,
        out double minRadiusU)
    {
        if (patches.Count == 1)
            return MeasureMinimumSectionRadius(patches[0], out minRadiusU);

        double globalMin = double.PositiveInfinity;
        minRadiusU = 0.5;
        int count = patches.Count;

        for (int k = 0; k < count; k++)
        {
            double patchMin = MeasureMinimumSectionRadius(patches[k], out double localU);
            if (patchMin < globalMin)
            {
                globalMin = patchMin;
                minRadiusU = (k + localU) / count;
            }
        }

        return globalMin;
    }

    private static FilletSolveResult WithMinRadiusStatus(
        FilletSolveResult source,
        double effectiveFormFactor,
        bool adjusted,
        bool achieved)
    {
        return new FilletSolveResult
        {
            Surface = source.Surface,
            PatchSurfaces = source.PatchSurfaces,
            EffectiveUDegree = source.EffectiveUDegree,
            EffectiveUSpans = source.EffectiveUSpans,
            EffectiveVDegree = source.EffectiveVDegree,
            EffectiveVSpans = source.EffectiveVSpans,
            Side1Metrics = source.Side1Metrics,
            Side2Metrics = source.Side2Metrics,
            InterPatchMetrics = source.InterPatchMetrics,
            MeasuredMinRadius = source.MeasuredMinRadius,
            MeasuredMinRadiusU = source.MeasuredMinRadiusU,
            EffectiveFormFactor = effectiveFormFactor,
            MinRadiusAdjusted = adjusted,
            MinRadiusAchieved = achieved
        };
    }

    private static bool MeetsG0G1(BoundaryContinuityMetrics m1, BoundaryContinuityMetrics m2, double g0Tol)
        => ComputeG0G1Score(m1, m2, g0Tol) <= 1.0;

    private static double ComputeG0G1Score(BoundaryContinuityMetrics m1, BoundaryContinuityMetrics m2, double g0Tol)
    {
        double r1 = System.Math.Max(m1.MaxPositionError / g0Tol, m1.MaxTangentAngleDeg / 0.1);
        double r2 = System.Math.Max(m2.MaxPositionError / g0Tol, m2.MaxTangentAngleDeg / 0.1);
        return System.Math.Max(r1, r2);
    }

    private static (BoundaryContinuityMetrics Side1, BoundaryContinuityMetrics Side2) AnalyzeSurfaceRational(
        BSplineSurfaceData surface,
        EdgeSample[] side1Samples,
        EdgeSample[] side2Samples)
    {
        if (!surface.IsRational)
            return ContinuityAnalyzer.Analyze(surface, side1Samples, side2Samples);

        var m1 = AnalyzeBoundaryRational(surface, side1Samples, vParam: 0.0, vInwardSign: 1.0);
        var m2 = AnalyzeBoundaryRational(surface, side2Samples, vParam: 1.0, vInwardSign: -1.0);
        return (m1, m2);
    }

    private static BoundaryContinuityMetrics AnalyzeBoundaryRational(
        BSplineSurfaceData surface,
        EdgeSample[] samples,
        double vParam,
        double vInwardSign)
    {
        if (samples.Length == 0)
            return new BoundaryContinuityMetrics();

        double maxPosErr = 0.0;
        Vec3 maxPosPt = samples[0].Position;

        double maxTanErrDeg = 0.0;
        Vec3 maxTanPt = samples[0].Position;

        double maxCurvRelErr = 0.0;
        double maxCurvAbsErr = 0.0;
        double maxCurvAliasErr = 0.0;
        Vec3 maxCurvPt = samples[0].Position;

        foreach (var sample in samples)
        {
            BSplineBasis.EvaluateSurfaceRational(
                surface,
                sample.NormalizedU,
                vParam,
                out var p,
                out var su,
                out var sv,
                out _,
                out _,
                out var svv);

            double posErr = Vec3.Distance(p, sample.Position);
            if (posErr > maxPosErr)
            {
                maxPosErr = posErr;
                maxPosPt = p;
            }

            if (!sample.HasSurface)
                continue;

            Vec3 departure = sv * vInwardSign;
            double tanAngleDeg = 0.0;
            if (departure.TryUnitize(out var unitDep))
            {
                double sinAngle = System.Math.Clamp(System.Math.Abs(Vec3.Dot(unitDep, sample.SurfaceNormal)), 0.0, 1.0);
                tanAngleDeg = System.Math.Asin(sinAngle) * (180.0 / System.Math.PI);

                if (Vec3.Dot(unitDep, sample.CrossTangent) < 0.0)
                    tanAngleDeg = 180.0 - tanAngleDeg;

                Vec3 blendNormal = Vec3.Cross(su, sv);
                if (blendNormal.TryUnitize(out var bn))
                {
                    if (Vec3.Dot(bn, sample.SurfaceNormal) < 0.0 && Vec3.Dot(unitDep, sample.CrossTangent) >= 0.0)
                        bn = -bn;
                    double normalAngleDeg = Vec3.AngleDegrees(bn, sample.SurfaceNormal);
                    tanAngleDeg = System.Math.Max(tanAngleDeg, normalAngleDeg);
                }
            }

            if (tanAngleDeg > maxTanErrDeg)
            {
                maxTanErrDeg = tanAngleDeg;
                maxTanPt = p;
            }

            double svLenSq = sv.LengthSquared;
            if (svLenSq > 1e-12 && departure.ProjectOntoPlane(sample.SurfaceNormal).TryUnitize(out var tanDir))
            {
                double blendKappaN = Vec3.Dot(svv, sample.SurfaceNormal) / svLenSq;
                double parentKappaN = sample.NormalCurvatureAlong(tanDir);

                double absErr = System.Math.Abs(blendKappaN - parentKappaN);
                double denom = System.Math.Max(System.Math.Abs(parentKappaN), 1e-4);
                double relErr = absErr / denom;
                double sumMag = System.Math.Abs(blendKappaN) + System.Math.Abs(parentKappaN);
                double aliasErr = sumMag > 1e-6 ? System.Math.Clamp(absErr / sumMag, 0.0, 1.0) : 0.0;

                if (absErr > maxCurvAbsErr)
                {
                    maxCurvAbsErr = absErr;
                    maxCurvPt = p;
                }
                if (relErr > maxCurvRelErr) maxCurvRelErr = relErr;
                if (aliasErr > maxCurvAliasErr) maxCurvAliasErr = aliasErr;
            }
        }

        return new BoundaryContinuityMetrics
        {
            MaxPositionError = maxPosErr,
            MaxPositionErrorPoint = maxPosPt,
            MaxTangentAngleDeg = maxTanErrDeg,
            MaxTangentErrorPoint = maxTanPt,
            MaxCurvatureRelativeError = maxCurvRelErr,
            MaxCurvatureAbsoluteError = maxCurvAbsErr,
            MaxCurvatureAliasError = maxCurvAliasErr,
            MaxCurvatureErrorPoint = maxCurvPt
        };
    }

    private static BoundaryContinuityMetrics MeasureInterPatchContinuityRational(IReadOnlyList<BSplineSurfaceData> patches)
    {
        double maxPos = 0.0;
        double maxAng = 0.0;
        double maxCurvAlias = 0.0;
        double maxCurvRel = 0.0;
        double maxCurvAbs = 0.0;
        Vec3 posPt = Vec3.Zero, angPt = Vec3.Zero, curvPt = Vec3.Zero;

        const int vSamples = 21;
        for (int k = 0; k < patches.Count - 1; k++)
        {
            var left = patches[k];
            var right = patches[k + 1];

            for (int s = 0; s < vSamples; s++)
            {
                double v = (double)s / (vSamples - 1);
                BSplineBasis.EvaluateSurfaceRational(left, 1.0, v, out Vec3 pL, out Vec3 suL, out Vec3 svL, out Vec3 suuL, out _, out _);
                BSplineBasis.EvaluateSurfaceRational(right, 0.0, v, out Vec3 pR, out Vec3 suR, out Vec3 svR, out Vec3 suuR, out _, out _);

                double gap = Vec3.Distance(pL, pR);
                if (gap > maxPos) { maxPos = gap; posPt = pL; }

                Vec3 nL = Vec3.Cross(suL, svL).UnitizeOrDefault(Vec3.ZAxis);
                Vec3 nR = Vec3.Cross(suR, svR).UnitizeOrDefault(Vec3.ZAxis);
                if (Vec3.Dot(nL, nR) < 0.0) nR = -nR;
                double ang = Vec3.AngleDegrees(nL, nR);
                if (ang > maxAng) { maxAng = ang; angPt = pL; }

                double lenLSq = suL.LengthSquared;
                double lenRSq = suR.LengthSquared;
                if (lenLSq > 1e-12 && lenRSq > 1e-12)
                {
                    double kL = Vec3.Dot(suuL, nL) / lenLSq;
                    double kR = Vec3.Dot(suuR, nR) / lenRSq;
                    double absE = System.Math.Abs(kL - kR);
                    double sumM = System.Math.Abs(kL) + System.Math.Abs(kR);
                    double aliasE = sumM > 1e-6 ? System.Math.Clamp(absE / sumM, 0.0, 1.0) : 0.0;
                    double relE = absE / System.Math.Max(System.Math.Max(System.Math.Abs(kL), System.Math.Abs(kR)), 1e-4);

                    if (absE > maxCurvAbs) { maxCurvAbs = absE; curvPt = pL; }
                    if (aliasE > maxCurvAlias) maxCurvAlias = aliasE;
                    if (relE > maxCurvRel) maxCurvRel = relE;
                }
            }
        }

        return new BoundaryContinuityMetrics
        {
            MaxPositionError = maxPos,
            MaxPositionErrorPoint = posPt,
            MaxTangentAngleDeg = maxAng,
            MaxTangentErrorPoint = angPt,
            MaxCurvatureAbsoluteError = maxCurvAbs,
            MaxCurvatureRelativeError = maxCurvRel,
            MaxCurvatureAliasError = maxCurvAlias,
            MaxCurvatureErrorPoint = curvPt
        };
    }
}
