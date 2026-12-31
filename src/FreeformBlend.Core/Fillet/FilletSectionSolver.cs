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
        Vec3? side2AdjEnd = null,
        bool isClosedLoop = false,
        bool hasDiscontinuousSeams = false,
        IReadOnlyList<FilletRailStation[]>? perSegmentStations = null)
    {
        ArgumentNullException.ThrowIfNull(stations);
        ArgumentNullException.ThrowIfNull(parameters);
        if (stations.Count < 2)
            throw new ArgumentException("At least 2 rail stations are required to solve a fillet.", nameof(stations));

        if (hasDiscontinuousSeams && perSegmentStations is { Count: > 1 })
        {
            return SolveDiscontinuousSegments(
                perSegmentStations, parameters, positionTolerance,
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);
        }

        if (isClosedLoop && (parameters.StartFlow != EdgeAlignMode.Default || parameters.EndFlow != EdgeAlignMode.Default))
        {
            parameters = parameters with
            {
                StartFlow = EdgeAlignMode.Default,
                EndFlow = EdgeAlignMode.Default
            };
        }

        if (parameters.IsBothSpecifyActive)
        {
            return SolveBothSpecify(
                stations, parameters, mergedStations, perPatchInputs, positionTolerance,
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);
        }

        double baseFF = System.Math.Clamp(parameters.FormFactor, 0.1, 2.0);
        var initial = SolveForFormFactor(
            stations, parameters, baseFF, mergedStations, perPatchInputs, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);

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
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);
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
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);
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
        => MeasureMinimumSectionRadius(surface, out minRadiusU, out _, out _, out _);

    /// <summary>
    /// Measures the minimum cross-section radius of curvature across U in [0, 1] and interior V in [0.15, 0.85],
    /// returning its normalized (U, V) location, 3D surface point, and outward curvature-comb normal.
    /// </summary>
    public static double MeasureMinimumSectionRadius(
        BSplineSurfaceData surface,
        out double minRadiusU,
        out double minRadiusV,
        out Vec3 minRadiusPoint,
        out Vec3 minRadiusNormal)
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
        minRadiusV = 0.5;
        minRadiusPoint = Vec3.Zero;
        minRadiusNormal = Vec3.ZAxis;

        for (int iu = 0; iu < uSamples; iu++)
        {
            double uFrac = (double)iu / (uSamples - 1);
            double u = uMin + uFrac * (uMax - uMin);

            for (int iv = 0; iv < vSamples; iv++)
            {
                double vFrac = vFracMin + (vFracMax - vFracMin) * iv / (vSamples - 1);
                double v = vMin + vFrac * (vMax - vMin);

                BSplineBasis.EvaluateSurfaceRational(
                    surface, u, v,
                    out var pos, out var su, out var sv, out _, out _, out var svv);

                double speedSq = sv.LengthSquared;
                if (speedSq <= 1e-14)
                    continue;

                double kappa = Vec3.Cross(sv, svv).Length / (speedSq * System.Math.Sqrt(speedSq));
                if (kappa <= 1e-12)
                    continue;

                double radius = 1.0 / kappa;
                if (radius < minRadius)
                {
                    minRadius = radius;
                    minRadiusU = uFrac;
                    minRadiusV = vFrac;
                    minRadiusPoint = pos;

                    Vec3 kVec = svv - sv * (Vec3.Dot(svv, sv) / speedSq);
                    minRadiusNormal = kVec.TryUnitize(out var principalNormal, 1e-12)
                        ? -principalNormal
                        : Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);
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

        if (parameters.SectionType == FilletSectionType.G2CurvatureArc)
        {
            var (c1Order, c2Order) = parameters.ResolveSideContinuities();
            int c1 = st.Side1Sample.HasSurface ? (int)c1Order : 0;
            int c2 = st.Side2Sample.HasSurface ? (int)c2Order : 0;
            double ffArc = System.Math.Clamp(parameters.FormFactor, 0.02, 8.0);
            double leadArc = System.Math.Clamp(parameters.Lead, 0.2, 5.0);

            if (ShouldUseG2ArcTripleKnotLayout(parameters, c1, c2))
            {
                var layout = BuildG2ArcTripleKnotLayout(st, c1, c2, ffArc, leadArc);
                var cvs = ComputeG2CurvatureArcTripleKnotSectionCvs(
                    st, st.Side1Sample.CrossTangent, st.Side2Sample.CrossTangent,
                    c1, c2, layout, ffArc, leadArc, planarNormal: null);
                double vMid = 0.5 * (layout.VArcStart + layout.VArcEnd);
                return EvaluateBSplineCurveRadiusAt(cvs, layout.VDegree, layout.VKnots, vMid);
            }

            ResolveG2ArcUniformVStructure(parameters, out int vDeg, out int vSpans, out double[] vKnots);
            int vCount = vDeg + vSpans;
            BSplineBasis.EvaluateStartDerivativeCoefficients(vCount, vDeg, vKnots, out double b11, out _, out double b22);
            var uniformCvs = ComputeG2CurvatureArcSectionCvs(
                st, st.Side1Sample.CrossTangent, st.Side2Sample.CrossTangent,
                c1, c2, vDeg, vSpans, vKnots, b11, b22, ffArc, leadArc, planarNormal: null);
            return EvaluateBSplineCurveRadiusAt(uniformCvs, vDeg, vKnots, 0.5);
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
        Vec3? side2AdjEnd,
        bool isClosedLoop)
    {
        var baseResult = SolveForFormFactorCore(
            stations, parameters, effectiveFormFactor, mergedStations, perPatchInputs, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        if (!parameters.ExplicitControl
            && parameters.OutputType == BlendOutputType.MultipleSurfaces
            && !effectiveBezier
            && stations.Count >= 17)
        {
            var (c1Order, c2Order) = parameters.ResolveSideContinuities();
            bool hasS1 = false, hasS2 = false;
            for (int i = 0; i < stations.Count; i++)
            {
                if (stations[i].Side1Sample.HasSurface) hasS1 = true;
                if (stations[i].Side2Sample.HasSurface) hasS2 = true;
                if (hasS1 && hasS2) break;
            }
            int c1 = hasS1 ? (int)c1Order : 0;
            int c2 = hasS2 ? (int)c2Order : 0;

            var basePrio = EvaluateFilletPriorityScore(baseResult.Side1Metrics, baseResult.Side2Metrics, c1, c2, positionTolerance);
            if (!basePrio.PassesAll)
            {
                var refined = TryRefineWithMinimalPatches(
                    baseResult, basePrio, stations, parameters, effectiveFormFactor, mergedStations, positionTolerance,
                    side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop, c1, c2);
                if (refined is not null)
                    return refined;
            }
        }

        return EnsurePerPatchMetrics(baseResult, stations);
    }

    private static FilletSolveResult SolveForFormFactorCore(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        double effectiveFormFactor,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        bool isClosedLoop)
    {
        if (parameters.SectionType == FilletSectionType.G1Circular)
        {
            return SolveCircularDegree5(
                stations, parameters, mergedStations, perPatchInputs, positionTolerance,
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);
        }

        if (parameters.SectionType == FilletSectionType.G2CurvatureArc)
        {
            return SolveG2CurvatureArc(
                stations, parameters, effectiveFormFactor, mergedStations, perPatchInputs, positionTolerance,
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);
        }

        return SolveBlendBacked(
            stations, parameters, effectiveFormFactor, mergedStations, perPatchInputs, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);
    }

    private static FilletSolveResult SolveCircularDegree5(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        bool isClosedLoop)
    {
        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        if (!isClosedLoop && parameters.OutputType == BlendOutputType.MultipleSurfaces &&
            ((perPatchInputs is { Count: > 1 }) || mergedStations is { Count: > 2 }) &&
            (!effectiveBezier || parameters.InteriorFlow != InteriorFlowMode.Free))
        {
            return SolveCircularMultiPatch(
                stations, parameters, mergedStations, perPatchInputs, positionTolerance,
                side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd);
        }

        List<double>? mandatoryBreaks = null;
        if (effectiveBezier && mergedStations is { Count: > 2 })
        {
            mandatoryBreaks = new List<double>(mergedStations.Count - 2);
            for (int k = 1; k < mergedStations.Count - 1; k++)
                mandatoryBreaks.Add(0.5 * (mergedStations[k].U1 + mergedStations[k].U2));
        }

        BSplineSurfaceData surface = FitCircularSegment(
            stations, parameters, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd,
            parameters.StartFlow, parameters.EndFlow,
            isClosedLoop,
            out var side1Metrics, out var side2Metrics,
            mandatoryBreaks: mandatoryBreaks);

        return FinalizeCircularResult(
            surface, side1Metrics, side2Metrics, parameters, mergedStations, isClosedLoop,
            skipSplitU: mandatoryBreaks is { Count: > 0 });
    }

    private static FilletSolveResult SolveCircularMultiPatch(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd)
    {
        int patchCount = perPatchInputs is { Count: > 1 }
            ? perPatchInputs.Count
            : mergedStations!.Count - 1;
        bool hasStations = mergedStations is not null && mergedStations.Count == patchCount + 1;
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
            double u0 = hasStations ? 0.5 * (mergedStations![k].U1 + mergedStations[k].U2) : (double)k / patchCount;
            double u1 = hasStations ? 0.5 * (mergedStations![k + 1].U1 + mergedStations[k + 1].U2) : (double)(k + 1) / patchCount;
            EdgeAlignMode segStart = k == 0 ? parameters.StartFlow : interiorAlign;
            EdgeAlignMode segEnd = k == patchCount - 1 ? parameters.EndFlow : interiorAlign;
            Vec3? a1Start = k == 0 ? side1AdjStart : null;
            Vec3? a1End = k == patchCount - 1 ? side1AdjEnd : null;
            Vec3? a2Start = k == 0 ? side2AdjStart : null;
            Vec3? a2End = k == patchCount - 1 ? side2AdjEnd : null;

            List<FilletRailStation> subStations;
            if (perPatchInputs is { Count: > 1 } && k < perPatchInputs.Count)
            {
                var (subIn1, subIn2) = perPatchInputs[k];
                subStations = BuildSubStationsFromInputs(stations, subIn1.Samples, subIn2.Samples, u0, u1);
                if (subIn1.AdjacentStartTangent.HasValue) a1Start = subIn1.AdjacentStartTangent;
                if (subIn1.AdjacentEndTangent.HasValue) a1End = subIn1.AdjacentEndTangent;
                if (subIn2.AdjacentStartTangent.HasValue) a2Start = subIn2.AdjacentStartTangent;
                if (subIn2.AdjacentEndTangent.HasValue) a2End = subIn2.AdjacentEndTangent;
            }
            else
            {
                subStations = SliceRailStationsForSegment(stations, u0, u1);
            }

            int segUSpans = parameters.ExplicitControl
                ? System.Math.Max(1, (System.Math.Max(patchCount, parameters.USpans) / patchCount) + (k < (System.Math.Max(patchCount, parameters.USpans) % patchCount) ? 1 : 0))
                : 1;
            var patchParams = parameters.ExplicitControl
                ? parameters with { USpans = segUSpans }
                : parameters;

            var patch = FitCircularSegment(
                subStations, patchParams, positionTolerance,
                a1Start, a1End, a2Start, a2End,
                segStart, segEnd,
                isClosedLoop: false,
                out var m1, out var m2);
            rawPatches.Add(patch);
            worstS1 = CombineWorstMetrics(worstS1, m1);
            worstS2 = CombineWorstMetrics(worstS2, m2);
        }

        // Enforce exact G0 seam matching across adjacent circular patches.
        RibbonStructureEngine.CoupleG0SeamColumns(rawPatches, isClosedChain: false);

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        List<BSplineSurfaceData> uChainPatches = rawPatches;
        if (effectiveBezier)
        {
            uChainPatches = new List<BSplineSurfaceData>(rawPatches.Count);
            foreach (var p in rawPatches)
                uChainPatches.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(p));
        }

        BoundaryContinuityMetrics? interMetrics = uChainPatches.Count > 1
            ? MeasureInterPatchContinuityRational(uChainPatches)
            : null;

        List<BSplineSurfaceData> finalPatches = uChainPatches;
        if (effectiveBezier)
        {
            finalPatches = new List<BSplineSurfaceData>(uChainPatches.Count);
            foreach (var p in uChainPatches)
                finalPatches.AddRange(BSplineBasis.DecomposeSurfaceVToBezier(p));
        }

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(
            finalPatches, out double minRadiusU, out double minRadiusV, out Vec3 minRadiusPt, out Vec3 minRadiusNrm);
        double centerRadius = MeasureSectionCenterRadiusAcrossPatches(finalPatches);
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
            MeasuredMinRadiusV = minRadiusV,
            MeasuredMinRadiusPoint = double.IsFinite(minRadius) ? minRadiusPt : null,
            MeasuredMinRadiusNormal = double.IsFinite(minRadius) ? minRadiusNrm : null,
            MeasuredCenterRadius = centerRadius,
            IsClosedLoop = false,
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
        int targetCount = System.Math.Clamp(System.Math.Max(49, stations.Count / 2 + 17), 49, 97);
        var sub = new List<FilletRailStation>(targetCount);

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
        bool isClosedLoop,
        out BoundaryContinuityMetrics side1Metrics,
        out BoundaryContinuityMetrics side2Metrics,
        IReadOnlyList<double>? mandatoryBreaks = null)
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

        Vec3? startConnectPlane = EdgeAligner.TryResolveEndPlaneNormal(
            startAlign, side1Samples[0], side2Samples[0],
            side1AdjStart, side2AdjStart, Vec3.ZAxis, out var startPlaneN)
            ? startPlaneN : null;
        Vec3? endConnectPlane = EdgeAligner.TryResolveEndPlaneNormal(
            endAlign, side1Samples[^1], side2Samples[^1],
            side1AdjEnd, side2AdjEnd, Vec3.ZAxis, out var endPlaneN)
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

        BSplineSurfaceData BuildDegree5CircularForKnots(int uDeg, double[] uKnots)
        {
            var vKnots = BSplineBasis.CreateClampedUniformKnots(5, 1);

            var fitted = new Vec3[6][];
            for (int j = 0; j < 6; j++)
            {
                bool isBoundaryRow = j == 0 || j == 5;
                fitted[j] = isClosedLoop
                    ? BSplineBasis.FitClosedC2Curve(uParams, rows[j], uDeg, uKnots)
                    : (isBoundaryRow
                        ? BSplineBasis.FitCurvePinnedEndsIrls(uParams, rows[j], uDeg, uKnots)
                        : BSplineBasis.FitCurvePinnedEnds(uParams, rows[j], uDeg, uKnots));
            }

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

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);

        BSplineSurfaceData BuildDegree5Circular(int uDeg, int uSpans)
        {
            bool useC2Bezier = parameters.ExplicitControl && effectiveBezier && uSpans > 1 && uDeg >= 4;
            var uKnots = useC2Bezier
                ? BSplineBasis.CreateClampedC2BezierKnots(uDeg, uSpans, System.Math.Max(uDeg + uSpans, (n * 3) / 4))
                : BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
            return BuildDegree5CircularForKnots(uDeg, uKnots);
        }

        if (isClosedLoop && !parameters.ExplicitControl && !effectiveBezier && n >= 25)
        {
            int uDeg = System.Math.Clamp(System.Math.Min(5, n - 1), 1, 5);
            return FitClosedAdaptiveSurface(
                uKnots => BuildDegree5CircularForKnots(uDeg, uKnots),
                side1Samples, side2Samples,
                c1: 1, c2: 1,
                uDeg: uDeg,
                seedBreaks: null,
                positionTolerance: positionTolerance,
                out side1Metrics, out side2Metrics);
        }

        int minSpans = isClosedLoop ? (effectiveBezier ? 2 : 6) : 1;
        return FitCircularWithOptionalAutoRefine(
            BuildDegree5Circular, BuildDegree5CircularForKnots, side1Samples, side2Samples,
            parameters, effectiveBezier, isClosedLoop, minUSpans: minSpans, positionTolerance,
            out side1Metrics, out side2Metrics, mandatoryBreaks);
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
        Func<int, double[], BSplineSurfaceData> buildSurfaceForKnots,
        EdgeSample[] side1Samples,
        EdgeSample[] side2Samples,
        FilletParameters parameters,
        bool effectiveBezier,
        bool isClosedLoop,
        int minUSpans,
        double positionTolerance,
        out BoundaryContinuityMetrics side1Metrics,
        out BoundaryContinuityMetrics side2Metrics,
        IReadOnlyList<double>? mandatoryBreaks = null)
    {
        int sampleCount = side1Samples.Length;
        double g0Tol = System.Math.Max(positionTolerance, 1e-6);

        RibbonCandidate<(BSplineSurfaceData Surf, BoundaryContinuityMetrics M1, BoundaryContinuityMetrics M2)> EvalCircularKnots(
            int deg, double[] uKnots)
        {
            var surf = buildSurfaceForKnots(deg, uKnots);
            var (m1, m2) = AnalyzeSurfaceRational(surf, side1Samples, side2Samples);
            var score = RibbonStructureEngine.ComputePairPriorityScore(
                m1, m2, side1HasSurface: true, side2HasSurface: true,
                ContinuityOrder.G1, ContinuityOrder.G1, g0Tol);
            var sampleU = new double[sampleCount];
            for (int i = 0; i < sampleCount; i++)
                sampleU[i] = side1Samples[i].NormalizedU;
            double[] residuals = ContinuityAnalyzer.EvaluatePairSampleResiduals(
                surf, side1Samples, side2Samples, ContinuityOrder.G1, ContinuityOrder.G1, g0Tol);
            return new RibbonCandidate<(BSplineSurfaceData, BoundaryContinuityMetrics, BoundaryContinuityMetrics)>(
                (surf, m1, m2), score, sampleU, residuals);
        }

        if (parameters.ExplicitControl)
        {
            int uDeg = System.Math.Clamp(parameters.UDegree, 1, System.Math.Min(9, sampleCount - 1));
            int uSpans = System.Math.Clamp(parameters.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
            if (uDeg + uSpans > sampleCount)
                uSpans = System.Math.Max(1, sampleCount - uDeg);

            if (effectiveBezier && (uSpans > 1 || mandatoryBreaks is { Count: > 0 }) && uDeg >= 4)
            {
                int maxCtrl = System.Math.Max(uDeg + uSpans, (sampleCount * 3) / 4);
                var sampleU = new double[sampleCount];
                for (int i = 0; i < sampleCount; i++) sampleU[i] = side1Samples[i].NormalizedU;
                double[] curvWeights = RibbonStructureEngine.ComputeBoundaryCurvatureWeights(side1Samples, side2Samples);
                var solved = RibbonStructureEngine.SolveExplicitOptimizedC2Bezier(
                    uDeg, uSpans, maxCtrl,
                    uKnots => EvalCircularKnots(uDeg, uKnots),
                    sampleU, curvWeights, maxRebalanceIterations: 5,
                    mandatoryBreaks: mandatoryBreaks);
                side1Metrics = solved.M1;
                side2Metrics = solved.M2;
                return solved.Surf;
            }

            var explicitSurf = buildSurface(uDeg, uSpans);
            (side1Metrics, side2Metrics) = AnalyzeSurfaceRational(explicitSurf, side1Samples, side2Samples);
            return explicitSurf;
        }

        int baseUDeg = System.Math.Clamp(System.Math.Min(5, sampleCount - 1), 1, 5);

        if (effectiveBezier)
        {
            int maxCtrl = System.Math.Max(baseUDeg + 2, (sampleCount * 3) / 4);
            var solved = RibbonStructureEngine.SolveAutoAdaptiveC2Bezier(
                baseUDeg, maxPatches: 24, maxControlPoints: maxCtrl,
                uKnots => EvalCircularKnots(baseUDeg, uKnots),
                mandatoryBreaks: mandatoryBreaks,
                minPatches: isClosedLoop ? 2 : 1);
            side1Metrics = solved.M1;
            side2Metrics = solved.M2;
            return solved.Surf;
        }

        int clampedMinSpans = System.Math.Clamp(minUSpans, 1, System.Math.Max(1, sampleCount - baseUDeg));
        int maxAutoSpans = System.Math.Min(
            24,
            System.Math.Max(clampedMinSpans, (sampleCount - 1) / 2 - baseUDeg));

        var best = RibbonStructureEngine.SolveAutoUniformUSpans(
            baseUDegree: baseUDeg,
            multiUDegree: baseUDeg,
            minUSpans: clampedMinSpans,
            maxUSpans: maxAutoSpans,
            hintSpan: null,
            solveNominal: (deg, spans) =>
            {
                var cand = buildSurface(deg, spans);
                var (m1, m2) = AnalyzeSurfaceRational(cand, side1Samples, side2Samples);
                var score = RibbonStructureEngine.ComputePairPriorityScore(
                    m1, m2, side1HasSurface: true, side2HasSurface: true,
                    ContinuityOrder.G1, ContinuityOrder.G1, g0Tol);
                return ((cand, m1, m2), score);
            });

        side1Metrics = best.m1;
        side2Metrics = best.m2;
        return best.cand;
    }

    private static FilletSolveResult FinalizeCircularResult(
        BSplineSurfaceData surface,
        BoundaryContinuityMetrics side1Metrics,
        BoundaryContinuityMetrics side2Metrics,
        FilletParameters parameters,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        bool isClosedLoop,
        bool skipSplitU = false)
    {
        List<BSplineSurfaceData> patches;
        if (!skipSplitU && parameters.OutputType == BlendOutputType.MultipleSurfaces && mergedStations is { Count: > 2 })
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

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        if (effectiveBezier)
        {
            var uBezier = new List<BSplineSurfaceData>();
            foreach (var p in patches)
                uBezier.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(p));
            patches = uBezier;
        }

        BoundaryContinuityMetrics? interMetrics = patches.Count > 1
            ? MeasureInterPatchContinuityRational(patches, isClosedLoop)
            : null;

        if (effectiveBezier)
        {
            var uvBezier = new List<BSplineSurfaceData>();
            foreach (var p in patches)
                uvBezier.AddRange(BSplineBasis.DecomposeSurfaceVToBezier(p));
            patches = uvBezier;
        }

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(
            patches, out double minRadiusU, out double minRadiusV, out Vec3 minRadiusPt, out Vec3 minRadiusNrm);
        double centerRadius = MeasureSectionCenterRadiusAcrossPatches(patches);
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
            MeasuredMinRadiusV = minRadiusV,
            MeasuredMinRadiusPoint = double.IsFinite(minRadius) ? minRadiusPt : null,
            MeasuredMinRadiusNormal = double.IsFinite(minRadius) ? minRadiusNrm : null,
            MeasuredCenterRadius = centerRadius,
            IsClosedLoop = isClosedLoop,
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
        Vec3? side2AdjEnd,
        bool isClosedLoop)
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
        if (isClosedLoop && !blendParams.ExplicitControl)
        {
            blendParams = blendParams with
            {
                OutputType = BlendOutputType.SingleSurface,
                StartAlign = EdgeAlignMode.Default,
                EndAlign = EdgeAlignMode.Default
            };
        }

        BSplineSurfaceData solvedSurface;
        BoundaryContinuityMetrics side1Metrics;
        BoundaryContinuityMetrics side2Metrics;
        BlendSolveResult? blendResult = null;
        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        bool bakedClosedBreaks = false;

        if (isClosedLoop && n >= 25 && (!parameters.ExplicitControl || (effectiveBezier && parameters.USpans > 1 && parameters.UDegree >= 4)))
        {
            var (c1Order, c2Order) = parameters.ResolveSideContinuities();
            bool s1Surf = Array.Exists(s1Samples, s => s.HasSurface);
            bool s2Surf = Array.Exists(s2Samples, s => s.HasSurface);
            int c1 = s1Surf ? (int)c1Order : 0;
            int c2 = s2Surf ? (int)c2Order : 0;
            int uDeg = parameters.ExplicitControl
                ? System.Math.Clamp(parameters.UDegree, 1, System.Math.Min(9, n - 1))
                : System.Math.Clamp(System.Math.Min(5, n - 1), 1, 5);
            int minVDeg = blendParams.MinimumVDegree(s1Surf, s2Surf);
            int vDeg = parameters.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(parameters.VDegree, minVDeg), 1, 9)
                : System.Math.Clamp(minVDeg, 1, 9);
            int vSpans = parameters.ExplicitControl
                ? System.Math.Clamp(parameters.VSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans)
                : 1;

            List<double>? seedBreaks = null;
            if (mergedStations is { Count: > 2 })
            {
                seedBreaks = new List<double>(mergedStations.Count - 2);
                for (int k = 1; k < mergedStations.Count - 1; k++)
                    seedBreaks.Add(0.5 * (mergedStations[k].U1 + mergedStations[k].U2));
            }

            if (effectiveBezier)
            {
                double g0Tol = System.Math.Max(positionTolerance, 1e-6);
                var sampleU = new double[n];
                for (int i = 0; i < n; i++) sampleU[i] = s1Samples[i].NormalizedU;
                int maxCtrl = System.Math.Max(uDeg + 2, (n * 3) / 4);

                RibbonCandidate<(BSplineSurfaceData Surf, BoundaryContinuityMetrics M1, BoundaryContinuityMetrics M2)> EvalClosedKnots(double[] uKnots)
                {
                    var surf = BuildClosedBlendSurfaceForKnots(
                        side1, side2, s1Samples, s2Samples, blendParams, uKnots, uDeg, vDeg, vSpans, c1, c2);
                    var (m1, m2) = ContinuityAnalyzer.Analyze(surf, s1Samples, s2Samples);
                    var score = RibbonStructureEngine.ComputePairPriorityScore(
                        m1, m2, s1Surf, s2Surf, c1Order, c2Order, g0Tol);
                    double[] residuals = ContinuityAnalyzer.EvaluatePairSampleResiduals(
                        surf, s1Samples, s2Samples, c1Order, c2Order, g0Tol);
                    return new RibbonCandidate<(BSplineSurfaceData, BoundaryContinuityMetrics, BoundaryContinuityMetrics)>(
                        (surf, m1, m2), score, sampleU, residuals);
                }

                if (parameters.ExplicitControl)
                {
                    double[] curvWeights = RibbonStructureEngine.ComputeBoundaryCurvatureWeights(s1Samples, s2Samples);
                    var solved = RibbonStructureEngine.SolveExplicitOptimizedC2Bezier(
                        uDeg, parameters.USpans, maxCtrl, EvalClosedKnots,
                        sampleU, curvWeights, maxRebalanceIterations: 5,
                        mandatoryBreaks: seedBreaks);
                    solvedSurface = solved.Surf;
                    side1Metrics = solved.M1;
                    side2Metrics = solved.M2;
                }
                else
                {
                    var solved = RibbonStructureEngine.SolveAutoAdaptiveC2Bezier(
                        uDeg, maxPatches: 24, maxControlPoints: maxCtrl, EvalClosedKnots,
                        mandatoryBreaks: seedBreaks, minPatches: 2);
                    solvedSurface = solved.Surf;
                    side1Metrics = solved.M1;
                    side2Metrics = solved.M2;
                }
                bakedClosedBreaks = true;
            }
            else
            {
                solvedSurface = FitClosedAdaptiveSurface(
                    uKnots => BuildClosedBlendSurfaceForKnots(
                        side1, side2, s1Samples, s2Samples, blendParams, uKnots, uDeg, vDeg, vSpans, c1, c2),
                    s1Samples, s2Samples,
                    c1, c2, uDeg, seedBreaks, positionTolerance,
                    out side1Metrics, out side2Metrics);
            }
        }
        else
        {
            if (!isClosedLoop && parameters.OutputType == BlendOutputType.MultipleSurfaces)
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

            solvedSurface = blendResult.Surface;
            side1Metrics = blendResult.Side1Metrics;
            side2Metrics = blendResult.Side2Metrics;

            if (isClosedLoop && blendResult.PatchSurfaces is not { Count: > 1 })
            {
                solvedSurface = RefitSurfaceClosedC2AlongU(solvedSurface, minUSpans: 6, sampleCount: System.Math.Max(n, 49));
                (side1Metrics, side2Metrics) = ContinuityAnalyzer.Analyze(solvedSurface, s1Samples, s2Samples);
            }
        }

        IReadOnlyList<BSplineSurfaceData> patches;
        BoundaryContinuityMetrics? interMetrics = blendResult?.InterPatchMetrics;

        if (!isClosedLoop && blendResult?.PatchSurfaces is { Count: > 0 })
        {
            patches = blendResult.PatchSurfaces;
        }
        else if (isClosedLoop && !bakedClosedBreaks && parameters.OutputType == BlendOutputType.MultipleSurfaces && mergedStations is { Count: > 2 })
        {
            var splitFracs = new List<double>(mergedStations.Count - 2);
            for (int k = 1; k < mergedStations.Count - 1; k++)
                splitFracs.Add(0.5 * (mergedStations[k].U1 + mergedStations[k].U2));

            var splitPatches = BSplineBasis.SplitSurfaceU(solvedSurface, splitFracs);
            if (effectiveBezier)
            {
                var uBezier = new List<BSplineSurfaceData>(splitPatches.Count);
                foreach (var p in splitPatches)
                    uBezier.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(p));
                interMetrics = uBezier.Count > 1 ? MeasureInterPatchContinuityRational(uBezier, isClosedLoop: true) : null;
                var uvBezier = new List<BSplineSurfaceData>(uBezier.Count);
                foreach (var p in uBezier)
                    uvBezier.AddRange(BSplineBasis.DecomposeSurfaceVToBezier(p));
                patches = uvBezier;
            }
            else
            {
                patches = splitPatches;
                interMetrics = patches.Count > 1 ? MeasureInterPatchContinuityRational(patches, isClosedLoop: true) : null;
            }
        }
        else if (effectiveBezier && (solvedSurface.USpans > 1 || solvedSurface.VSpans > 1))
        {
            var uBezier = BSplineBasis.DecomposeSurfaceUToBezier(solvedSurface);
            interMetrics = uBezier.Count > 1 ? MeasureInterPatchContinuityRational(uBezier, isClosedLoop) : null;
            var uvBezier = new List<BSplineSurfaceData>(uBezier.Count);
            foreach (var p in uBezier)
                uvBezier.AddRange(BSplineBasis.DecomposeSurfaceVToBezier(p));
            patches = uvBezier;
        }
        else
        {
            patches = new[] { solvedSurface };
        }

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(
            patches, out double minRadiusU, out double minRadiusV, out Vec3 minRadiusPt, out Vec3 minRadiusNrm);
        double centerRadius = MeasureSectionCenterRadiusAcrossPatches(patches);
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
            MeasuredMinRadiusV = minRadiusV,
            MeasuredMinRadiusPoint = double.IsFinite(minRadius) ? minRadiusPt : null,
            MeasuredMinRadiusNormal = double.IsFinite(minRadius) ? minRadiusNrm : null,
            MeasuredCenterRadius = centerRadius,
            IsClosedLoop = isClosedLoop,
            EffectiveFormFactor = effectiveFormFactor,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static BSplineSurfaceData RefitSurfaceClosedC2AlongU(
        BSplineSurfaceData openSurface,
        int minUSpans,
        int sampleCount)
    {
        int uDeg = System.Math.Max(openSurface.UDegree, 3);
        int uSpans = System.Math.Max(openSurface.USpans, minUSpans);
        double[] uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
        int uCount = uDeg + uSpans;
        int vCount = openSurface.VCount;

        int n = System.Math.Max(sampleCount, uCount * 3);
        var uParams = new double[n];
        for (int i = 0; i < n; i++)
            uParams[i] = (double)i / (n - 1);

        var newCps = new Vec3[uCount, vCount];
        var rowPts = new Vec3[n];
        var origRow = new Vec3[openSurface.UCount];

        for (int j = 0; j < vCount; j++)
        {
            for (int i = 0; i < openSurface.UCount; i++)
                origRow[i] = openSurface.ControlPoints[i, j];

            var rowCurve = new BSplineCurveData
            {
                Degree = openSurface.UDegree,
                Knots = openSurface.UKnots,
                ControlPoints = origRow,
                Weights = null
            };
            double uMin = openSurface.UKnots[openSurface.UDegree];
            double uMax = openSurface.UKnots[openSurface.UCount];
            for (int s = 0; s < n; s++)
            {
                double uEval = uMin + uParams[s] * (uMax - uMin);
                BSplineBasis.EvaluateCurve(rowCurve, uEval, out rowPts[s], out _, out _, out _);
            }
            // Enforce exact endpoint coincidence before C2 periodic fit.
            Vec3 seamAvg = (rowPts[0] + rowPts[n - 1]) * 0.5;
            rowPts[0] = seamAvg;
            rowPts[n - 1] = seamAvg;

            Vec3[] closedRow = BSplineBasis.FitClosedC2Curve(uParams, rowPts, uDeg, uKnots);
            for (int i = 0; i < uCount; i++)
                newCps[i, j] = closedRow[i];
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = openSurface.VDegree,
            UKnots = uKnots,
            VKnots = (double[])openSurface.VKnots.Clone(),
            ControlPoints = newCps,
            Weights = null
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
            BezierSurfaces = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces),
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

    internal sealed class G2ArcTripleKnotLayout
    {
        public required int VDegree { get; init; }
        public required int VCount { get; init; }
        public required int VSpans { get; init; }
        public required double[] VKnots { get; init; }
        public required int ArcStartCtrl { get; init; }
        public required double VArcStart { get; init; }
        public required double VArcEnd { get; init; }
        public required double[,] ArcBezierToBSpline { get; init; }
        public required double B11Side1 { get; init; }
        public required double B21Side1 { get; init; }
        public required double B22Side1 { get; init; }
        public required double B11Side2 { get; init; }
        public required double B21Side2 { get; init; }
        public required double B22Side2 { get; init; }
    }

    private static bool ShouldUseG2ArcTripleKnotLayout(FilletParameters parameters, int c1, int c2)
    {
        bool hasS1 = c1 >= 2;
        bool hasS2 = c2 >= 2;
        if (!hasS1 && !hasS2)
            return false;

        if (!parameters.ExplicitControl)
            return true;

        int naturalSpans = (hasS1 ? 1 : 0) + 1 + (hasS2 ? 1 : 0);
        return parameters.VSpans == naturalSpans;
    }

    private static void ResolveG2ArcUniformVStructure(
        FilletParameters parameters,
        out int vDeg,
        out int vSpans,
        out double[] vKnots)
    {
        vSpans = parameters.ExplicitControl ? System.Math.Clamp(parameters.VSpans, 1, 8) : 1;
        int minVDeg = System.Math.Max(vSpans > 1 ? 5 : 7, 8 - vSpans);
        vDeg = parameters.ExplicitControl
            ? System.Math.Clamp(System.Math.Max(parameters.VDegree, minVDeg), minVDeg, 9)
            : minVDeg;
        vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);
    }

    private static FilletSolveResult SolveG2CurvatureArc(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        double effectiveFormFactor,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        bool isClosedLoop)
    {
        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        List<double>? mandatoryBreaks = null;
        if (effectiveBezier && mergedStations is { Count: > 2 })
        {
            mandatoryBreaks = new List<double>(mergedStations.Count - 2);
            for (int k = 1; k < mergedStations.Count - 1; k++)
                mandatoryBreaks.Add(0.5 * (mergedStations[k].U1 + mergedStations[k].U2));
        }

        if (!isClosedLoop && parameters.OutputType == BlendOutputType.MultipleSurfaces)
        {
            if (parameters.InteriorFlow != InteriorFlowMode.Free &&
                ((perPatchInputs is { Count: > 1 }) || (mergedStations is { Count: > 2 })))
            {
                return SolveG2CurvatureArcMultiPatchExplicit(
                    stations, parameters, effectiveFormFactor, mergedStations, perPatchInputs, positionTolerance,
                    side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd);
            }

            if (mergedStations is { Count: > 2 })
            {
                int segmentCount = mergedStations.Count - 1;
                BSplineSurfaceData unified = FitG2CurvatureArcSegment(
                    stations, parameters, effectiveFormFactor, positionTolerance,
                    side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd,
                    parameters.StartFlow, parameters.EndFlow,
                    minUSpans: segmentCount,
                    isClosedLoop: false,
                    out var m1, out var m2,
                    mandatoryBreaks: mandatoryBreaks);

                return FinalizeG2CurvatureArcResult(
                    unified, m1, m2, parameters, effectiveFormFactor, mergedStations, isClosedLoop: false,
                    skipSplitU: mandatoryBreaks is { Count: > 0 });
            }
        }

        BSplineSurfaceData surface = FitG2CurvatureArcSegment(
            stations, parameters, effectiveFormFactor, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd,
            parameters.StartFlow, parameters.EndFlow,
            minUSpans: isClosedLoop ? (effectiveBezier ? 2 : 6) : 1,
            isClosedLoop: isClosedLoop,
            out var side1Metrics, out var side2Metrics,
            mandatoryBreaks: mandatoryBreaks);

        return FinalizeG2CurvatureArcResult(
            surface, side1Metrics, side2Metrics, parameters, effectiveFormFactor, mergedStations, isClosedLoop,
            skipSplitU: mandatoryBreaks is { Count: > 0 });
    }

    private static FilletSolveResult SolveG2CurvatureArcMultiPatchExplicit(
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
        int patchCount = perPatchInputs is { Count: > 1 }
            ? perPatchInputs.Count
            : mergedStations!.Count - 1;

        EdgeAlignMode interiorAlign = parameters.InteriorFlow switch
        {
            InteriorFlowMode.Edge => EdgeAlignMode.Edge,
            InteriorFlowMode.Connect => EdgeAlignMode.ConnectEnds,
            InteriorFlowMode.Perpendicular => EdgeAlignMode.Perpendicular,
            _ => EdgeAlignMode.Default
        };

        bool hasStations = mergedStations is not null && mergedStations.Count == patchCount + 1;
        var rawPatches = new List<BSplineSurfaceData>(patchCount);
        var patchSideSamples = new List<(EdgeSample[] Side1, EdgeSample[] Side2)>(patchCount);

        for (int k = 0; k < patchCount; k++)
        {
            double u0 = hasStations ? 0.5 * (mergedStations![k].U1 + mergedStations[k].U2) : (double)k / patchCount;
            double u1 = hasStations ? 0.5 * (mergedStations![k + 1].U1 + mergedStations[k + 1].U2) : (double)(k + 1) / patchCount;

            List<FilletRailStation> subStations;
            Vec3? a1Start = k == 0 ? side1AdjStart : null;
            Vec3? a1End = k == patchCount - 1 ? side1AdjEnd : null;
            Vec3? a2Start = k == 0 ? side2AdjStart : null;
            Vec3? a2End = k == patchCount - 1 ? side2AdjEnd : null;

            if (perPatchInputs is { Count: > 1 } && k < perPatchInputs.Count)
            {
                var (subIn1, subIn2) = perPatchInputs[k];
                subStations = BuildSubStationsFromInputs(stations, subIn1.Samples, subIn2.Samples, u0, u1);
                if (subIn1.AdjacentStartTangent.HasValue) a1Start = subIn1.AdjacentStartTangent;
                if (subIn1.AdjacentEndTangent.HasValue) a1End = subIn1.AdjacentEndTangent;
                if (subIn2.AdjacentStartTangent.HasValue) a2Start = subIn2.AdjacentStartTangent;
                if (subIn2.AdjacentEndTangent.HasValue) a2End = subIn2.AdjacentEndTangent;
            }
            else
            {
                subStations = SliceRailStationsForSegment(stations, u0, u1);
            }

            EdgeAlignMode segStart = k == 0 ? parameters.StartFlow : interiorAlign;
            EdgeAlignMode segEnd = k == patchCount - 1 ? parameters.EndFlow : interiorAlign;

            int segUSpans = parameters.ExplicitControl
                ? System.Math.Max(1, (System.Math.Max(patchCount, parameters.USpans) / patchCount) + (k < (System.Math.Max(patchCount, parameters.USpans) % patchCount) ? 1 : 0))
                : 1;
            var patchParams = parameters.ExplicitControl
                ? parameters with { USpans = segUSpans }
                : parameters;

            var patch = FitG2CurvatureArcSegment(
                subStations, patchParams, effectiveFormFactor, positionTolerance,
                a1Start, a1End, a2Start, a2End,
                segStart, segEnd,
                minUSpans: 1,
                isClosedLoop: false,
                out _, out _);

            var s1Arr = new EdgeSample[subStations.Count];
            var s2Arr = new EdgeSample[subStations.Count];
            for (int i = 0; i < subStations.Count; i++)
            {
                s1Arr[i] = subStations[i].Side1Sample;
                s2Arr[i] = subStations[i].Side2Sample;
            }

            rawPatches.Add(patch);
            patchSideSamples.Add((s1Arr, s2Arr));
        }

        var (c1Order, c2Order) = parameters.ResolveSideContinuities();
        int c1 = Array.Exists(patchSideSamples[0].Side1, s => s.HasSurface) ? (int)c1Order : 0;
        int c2 = Array.Exists(patchSideSamples[0].Side2, s => s.HasSurface) ? (int)c2Order : 0;
        CoupleAdjacentG2ArcPatches(rawPatches, patchSideSamples, c1, c2);

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        List<BSplineSurfaceData> uChainPatches = rawPatches;
        if (effectiveBezier)
        {
            uChainPatches = new List<BSplineSurfaceData>(rawPatches.Count);
            foreach (var p in rawPatches)
                uChainPatches.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(p));
        }

        var worstS1 = new BoundaryContinuityMetrics();
        var worstS2 = new BoundaryContinuityMetrics();
        for (int k = 0; k < rawPatches.Count; k++)
        {
            var (m1, m2) = ContinuityAnalyzer.Analyze(rawPatches[k], patchSideSamples[k].Side1, patchSideSamples[k].Side2);
            worstS1 = CombineWorstMetrics(worstS1, m1);
            worstS2 = CombineWorstMetrics(worstS2, m2);
        }

        BoundaryContinuityMetrics? interMetrics = uChainPatches.Count > 1
            ? MeasureInterPatchContinuityRational(uChainPatches)
            : null;

        List<BSplineSurfaceData> finalPatches = uChainPatches;
        if (effectiveBezier)
        {
            finalPatches = new List<BSplineSurfaceData>(uChainPatches.Count);
            foreach (var p in uChainPatches)
                finalPatches.AddRange(BSplineBasis.DecomposeSurfaceVToBezier(p));
        }

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(
            finalPatches, out double minRadiusU, out double minRadiusV, out Vec3 minRadiusPt, out Vec3 minRadiusNrm);
        double centerRadius = MeasureSectionCenterRadiusAcrossPatches(finalPatches);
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
            MeasuredMinRadiusV = minRadiusV,
            MeasuredMinRadiusPoint = double.IsFinite(minRadius) ? minRadiusPt : null,
            MeasuredMinRadiusNormal = double.IsFinite(minRadius) ? minRadiusNrm : null,
            MeasuredCenterRadius = centerRadius,
            IsClosedLoop = false,
            EffectiveFormFactor = effectiveFormFactor,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static List<FilletRailStation> BuildSubStationsFromInputs(
        IReadOnlyList<FilletRailStation> globalStations,
        EdgeSample[] subSide1,
        EdgeSample[] subSide2,
        double uStart,
        double uEnd)
    {
        int count = System.Math.Min(subSide1.Length, subSide2.Length);
        var result = new List<FilletRailStation>(count);
        double span = System.Math.Max(uEnd - uStart, 1e-6);

        for (int i = 0; i < count; i++)
        {
            double localU = count > 1 ? (double)i / (count - 1) : 0.0;
            double globalU = System.Math.Clamp(uStart + localU * span, 0.0, 1.0);
            var interp = InterpolateRailStation(globalStations, globalU, localU);
            result.Add(interp with
            {
                NormalizedU = localU,
                Side1Sample = subSide1[i] with { NormalizedU = localU },
                Side2Sample = subSide2[i] with { NormalizedU = localU }
            });
        }

        return result;
    }

    private static void CoupleAdjacentG2ArcPatches(
        List<BSplineSurfaceData> patches,
        List<(EdgeSample[] Side1, EdgeSample[] Side2)> patchSamples,
        int c1,
        int c2)
    {
        for (int k = 0; k < patches.Count - 1; k++)
        {
            var left = patches[k];
            var right = patches[k + 1];
            if (left.VCount != right.VCount || left.UCount < 2 || right.UCount < 2)
                continue;

            int lLast = left.UCount - 1;
            int vCount = left.VCount;
            int lastV = vCount - 1;

            Vec3 s1LeftTan = patchSamples[k].Side1[^1].EdgeTangent;
            Vec3 s1RightTan = patchSamples[k + 1].Side1[0].EdgeTangent;
            Vec3 s2LeftTan = patchSamples[k].Side2[^1].EdgeTangent;
            Vec3 s2RightTan = patchSamples[k + 1].Side2[0].EdgeTangent;
            bool smoothSeam = Vec3.AngleDegrees(s1LeftTan, s1RightTan) <= 5.0
                && Vec3.AngleDegrees(s2LeftTan, s2RightTan) <= 5.0;

            double uLeftNeighbor = ComputeSingleGreville(lLast - 1, left.UDegree, left.UKnots);
            double uRightNeighbor = ComputeSingleGreville(1, right.UDegree, right.UKnots);

            for (int j = 0; j < vCount; j++)
            {
                Vec3 seamPt = (left.ControlPoints[lLast, j] + right.ControlPoints[0, j]) * 0.5;
                left.ControlPoints[lLast, j] = seamPt;
                right.ControlPoints[0, j] = seamPt;

                if (!smoothSeam || j == 0 || j == lastV)
                    continue;

                Vec3 origL = left.ControlPoints[lLast - 1, j];
                Vec3 origR = right.ControlPoints[1, j];
                Vec3 vL = seamPt - origL;
                Vec3 vR = origR - seamPt;
                double lenL = vL.Length;
                double lenR = vR.Length;
                if (lenL <= 1e-6 || lenR <= 1e-6)
                    continue;

                Vec3 avgDir = (vL / lenL + vR / lenR).UnitizeOrDefault(vL / lenL);
                Vec3 targetL = seamPt - avgDir * lenL;
                Vec3 targetR = seamPt + avgDir * lenR;

                bool side1Row = c1 >= 1 && j <= c1;
                bool side2Row = c2 >= 1 && j >= lastV - c2;
                if (side1Row)
                {
                    targetL = PreserveNormalHeight(origL, targetL, left.ControlPoints[lLast - 1, 0],
                        SampleNormalNearU(patchSamples[k].Side1, uLeftNeighbor));
                    targetR = PreserveNormalHeight(origR, targetR, right.ControlPoints[1, 0],
                        SampleNormalNearU(patchSamples[k + 1].Side1, uRightNeighbor));
                }
                else if (side2Row)
                {
                    targetL = PreserveNormalHeight(origL, targetL, left.ControlPoints[lLast - 1, lastV],
                        SampleNormalNearU(patchSamples[k].Side2, uLeftNeighbor));
                    targetR = PreserveNormalHeight(origR, targetR, right.ControlPoints[1, lastV],
                        SampleNormalNearU(patchSamples[k + 1].Side2, uRightNeighbor));
                }

                left.ControlPoints[lLast - 1, j] = targetL;
                right.ControlPoints[1, j] = targetR;

                if (side1Row || side2Row)
                {
                    double t = lenL / (lenL + lenR);
                    Vec3 newSeam = targetL + (targetR - targetL) * t;
                    left.ControlPoints[lLast, j] = newSeam;
                    right.ControlPoints[0, j] = newSeam;
                }
            }
        }
    }

    private static Vec3 SampleNormalNearU(EdgeSample[] samples, double u)
    {
        if (samples.Length == 0) return Vec3.ZAxis;
        int idx = System.Math.Clamp((int)System.Math.Round(u * (samples.Length - 1)), 0, samples.Length - 1);
        return samples[idx].HasSurface ? samples[idx].SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis) : Vec3.ZAxis;
    }

    private static Vec3 PreserveNormalHeight(Vec3 origPt, Vec3 targetPt, Vec3 boundaryPt, Vec3 unitNormal)
    {
        double origH = Vec3.Dot(origPt - boundaryPt, unitNormal);
        double newH = Vec3.Dot(targetPt - boundaryPt, unitNormal);
        return targetPt + unitNormal * (origH - newH);
    }

    private static FilletSolveResult FinalizeG2CurvatureArcResult(
        BSplineSurfaceData surface,
        BoundaryContinuityMetrics side1Metrics,
        BoundaryContinuityMetrics side2Metrics,
        FilletParameters parameters,
        double effectiveFormFactor,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        bool isClosedLoop,
        bool skipSplitU = false)
    {
        List<BSplineSurfaceData> patches;
        if (!skipSplitU && parameters.OutputType == BlendOutputType.MultipleSurfaces && mergedStations is { Count: > 2 })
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

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        if (effectiveBezier)
        {
            var uBezier = new List<BSplineSurfaceData>();
            foreach (var p in patches)
                uBezier.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(p));
            patches = uBezier;
        }

        BoundaryContinuityMetrics? interMetrics = patches.Count > 1
            ? MeasureInterPatchContinuityRational(patches, isClosedLoop)
            : null;

        if (effectiveBezier)
        {
            var uvBezier = new List<BSplineSurfaceData>();
            foreach (var p in patches)
                uvBezier.AddRange(BSplineBasis.DecomposeSurfaceVToBezier(p));
            patches = uvBezier;
        }

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(
            patches, out double minRadiusU, out double minRadiusV, out Vec3 minRadiusPt, out Vec3 minRadiusNrm);
        double centerRadius = MeasureSectionCenterRadiusAcrossPatches(patches);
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
            MeasuredMinRadiusV = minRadiusV,
            MeasuredMinRadiusPoint = double.IsFinite(minRadius) ? minRadiusPt : null,
            MeasuredMinRadiusNormal = double.IsFinite(minRadius) ? minRadiusNrm : null,
            MeasuredCenterRadius = centerRadius,
            IsClosedLoop = isClosedLoop,
            EffectiveFormFactor = effectiveFormFactor,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static BSplineSurfaceData FitG2CurvatureArcSegment(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        double effectiveFormFactor,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        EdgeAlignMode startAlign,
        EdgeAlignMode endAlign,
        int minUSpans,
        bool isClosedLoop,
        out BoundaryContinuityMetrics side1Metrics,
        out BoundaryContinuityMetrics side2Metrics,
        IReadOnlyList<double>? mandatoryBreaks = null)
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

        Vec3? startConnectPlane = EdgeAligner.TryResolveEndPlaneNormal(
            startAlign, side1Samples[0], side2Samples[0],
            side1AdjStart, side2AdjStart, Vec3.ZAxis, out var startPlaneN)
            ? startPlaneN : null;
        Vec3? endConnectPlane = EdgeAligner.TryResolveEndPlaneNormal(
            endAlign, side1Samples[^1], side2Samples[^1],
            side1AdjEnd, side2AdjEnd, Vec3.ZAxis, out var endPlaneN)
            ? endPlaneN : null;

        var (c1Order, c2Order) = parameters.ResolveSideContinuities();
        bool s1HasSurf = Array.Exists(side1Samples, s => s.HasSurface);
        bool s2HasSurf = Array.Exists(side2Samples, s => s.HasSurface);
        int c1 = s1HasSurf ? (int)c1Order : 0;
        int c2 = s2HasSurf ? (int)c2Order : 0;

        double ff = System.Math.Clamp(effectiveFormFactor, 0.02, 8.0);
        double lead = System.Math.Clamp(parameters.Lead, 0.2, 5.0);

        bool useTripleKnot = ShouldUseG2ArcTripleKnotLayout(parameters, c1, c2);
        G2ArcTripleKnotLayout? tripleLayout = null;
        int vDeg;
        int vSpans;
        int vCount;
        double[] vKnots;
        double b11Side1, b21Side1, b22Side1, b31Side1, b32Side1, b33Side1;
        double b11Side2, b21Side2, b22Side2, b31Side2, b32Side2, b33Side2;

        if (useTripleKnot)
        {
            tripleLayout = BuildG2ArcTripleKnotLayout(stations[n / 2], c1, c2, ff, lead);
            vDeg = tripleLayout.VDegree;
            vSpans = tripleLayout.VSpans;
            vCount = tripleLayout.VCount;
            vKnots = tripleLayout.VKnots;
            b11Side1 = tripleLayout.B11Side1;
            b21Side1 = tripleLayout.B21Side1;
            b22Side1 = tripleLayout.B22Side1;
            b31Side1 = b32Side1 = b33Side1 = 0.0;
            b11Side2 = tripleLayout.B11Side2;
            b21Side2 = tripleLayout.B21Side2;
            b22Side2 = tripleLayout.B22Side2;
            b31Side2 = b32Side2 = b33Side2 = 0.0;
        }
        else
        {
            ResolveG2ArcUniformVStructure(parameters, out vDeg, out vSpans, out vKnots);
            vCount = vDeg + vSpans;
            BSplineBasis.EvaluateStartDerivativeCoefficients(
                vCount, vDeg, vKnots,
                out b11Side1, out b21Side1, out b22Side1,
                out b31Side1, out b32Side1, out b33Side1);
            BSplineBasis.EvaluateEndDerivativeCoefficients(
                vCount, vDeg, vKnots,
                out b11Side2, out b21Side2, out b22Side2);
            b31Side2 = b31Side1;
            b32Side2 = b32Side1;
            b33Side2 = b33Side1;
        }

        var rows = new Vec3[vCount][];
        for (int j = 0; j < vCount; j++)
            rows[j] = new Vec3[n];

        for (int i = 0; i < n; i++)
        {
            Vec3? slicePlane = i == 0 ? startConnectPlane : (i == n - 1 ? endConnectPlane : null);
            var cvs = useTripleKnot
                ? ComputeG2CurvatureArcTripleKnotSectionCvs(
                    stations[i], dir1[i], dir2[i],
                    c1, c2, tripleLayout!,
                    ff, lead, slicePlane)
                : ComputeG2CurvatureArcSectionCvs(
                    stations[i], dir1[i], dir2[i],
                    c1, c2, vDeg, vSpans, vKnots, b11Side1, b22Side1,
                    ff, lead, slicePlane);
            for (int j = 0; j < vCount; j++)
                rows[j][i] = cvs[j];
        }

        BSplineSurfaceData BuildG2ArcSurfaceForKnots(int uDeg, double[] uKnots)
        {
            int uSpans = BSplineBasis.CountDistinctSpans(uKnots, uDeg);
            int uCount = uKnots.Length - uDeg - 1;

            var cps = new Vec3[uCount, vCount];
            for (int j = 0; j < vCount; j++)
            {
                bool isBoundaryRow = j == 0 || j == vCount - 1;
                Vec3[] fittedRow = isClosedLoop
                    ? BSplineBasis.FitClosedC2Curve(uParams, rows[j], uDeg, uKnots)
                    : (isBoundaryRow
                        ? BSplineBasis.FitCurvePinnedEndsIrls(uParams, rows[j], uDeg, uKnots)
                        : BSplineBasis.FitCurvePinnedEnds(uParams, rows[j], uDeg, uKnots));
                for (int i = 0; i < uCount; i++)
                    cps[i, j] = fittedRow[i];
            }

            double normalAutoFairing = ComputeG2ArcNormalAutoFairing(uDeg, uSpans, uCount);
            if (c1 >= 1 && s1HasSurf)
            {
                SingleSpanBlendSolver.ReMatchSideContinuity(
                    cps, side1Input, uDeg, uKnots,
                    isSide2: false, c1, b11Side1, b21Side1, b22Side1, b31Side1, b32Side1, b33Side1,
                    normalFairingWeight: normalAutoFairing,
                    startPlaneNormal: startConnectPlane,
                    endPlaneNormal: endConnectPlane);
                if (isClosedLoop)
                {
                    EnforceClosedRowC2(cps, 1, uDeg, uKnots);
                    if (c1 >= 2) EnforceClosedRowC2(cps, 2, uDeg, uKnots);
                }
            }

            if (c2 >= 1 && s2HasSurf)
            {
                SingleSpanBlendSolver.ReMatchSideContinuity(
                    cps, side2Input, uDeg, uKnots,
                    isSide2: true, c2, b11Side2, b21Side2, b22Side2, b31Side2, b32Side2, b33Side2,
                    normalFairingWeight: normalAutoFairing,
                    startPlaneNormal: startConnectPlane,
                    endPlaneNormal: endConnectPlane);
                if (isClosedLoop)
                {
                    EnforceClosedRowC2(cps, vCount - 2, uDeg, uKnots);
                    if (c2 >= 2) EnforceClosedRowC2(cps, vCount - 3, uDeg, uKnots);
                }
            }

            var surf = new BSplineSurfaceData
            {
                UDegree = uDeg,
                VDegree = vDeg,
                UKnots = uKnots,
                VKnots = vKnots,
                ControlPoints = cps,
                Weights = null
            };

            if (useTripleKnot && parameters.ExplicitControl && parameters.VDegree > vDeg)
            {
                int targetVDeg = System.Math.Clamp(parameters.VDegree, vDeg, 9);
                surf = BSplineBasis.ElevateSurfaceDegreeV(surf, targetVDeg);
            }

            return surf;
        }

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);

        BSplineSurfaceData BuildG2ArcSurface(int uDeg, int uSpans)
        {
            bool useC2Bezier = parameters.ExplicitControl && effectiveBezier && uSpans > 1 && uDeg >= 4;
            var uKnots = useC2Bezier
                ? BSplineBasis.CreateClampedC2BezierKnots(uDeg, uSpans, System.Math.Max(uDeg + uSpans, (n * 3) / 4))
                : BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
            return BuildG2ArcSurfaceForKnots(uDeg, uKnots);
        }

        if (isClosedLoop && !parameters.ExplicitControl && !effectiveBezier && n >= 25)
        {
            int uDeg = System.Math.Clamp(System.Math.Min(5, n - 1), 1, 5);
            return FitClosedAdaptiveSurface(
                uKnots => BuildG2ArcSurfaceForKnots(uDeg, uKnots),
                side1Samples, side2Samples,
                c1, c2, uDeg, seedBreaks: null, positionTolerance,
                out side1Metrics, out side2Metrics);
        }

        return FitG2ArcWithOptionalAutoRefine(
            BuildG2ArcSurface, BuildG2ArcSurfaceForKnots, side1Samples, side2Samples,
            c1, c2, parameters, effectiveBezier, isClosedLoop, minUSpans, positionTolerance,
            out side1Metrics, out side2Metrics, mandatoryBreaks);
    }

    private static BSplineSurfaceData FitG2ArcWithOptionalAutoRefine(
        Func<int, int, BSplineSurfaceData> buildSurface,
        Func<int, double[], BSplineSurfaceData> buildSurfaceForKnots,
        EdgeSample[] side1Samples,
        EdgeSample[] side2Samples,
        int c1,
        int c2,
        FilletParameters parameters,
        bool effectiveBezier,
        bool isClosedLoop,
        int minUSpans,
        double positionTolerance,
        out BoundaryContinuityMetrics side1Metrics,
        out BoundaryContinuityMetrics side2Metrics,
        IReadOnlyList<double>? mandatoryBreaks = null)
    {
        int sampleCount = side1Samples.Length;
        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        ContinuityOrder o1 = (ContinuityOrder)System.Math.Clamp(c1, 0, 3);
        ContinuityOrder o2 = (ContinuityOrder)System.Math.Clamp(c2, 0, 3);

        RibbonCandidate<(BSplineSurfaceData Surf, BoundaryContinuityMetrics M1, BoundaryContinuityMetrics M2)> EvalG2ArcKnots(
            int deg, double[] uKnots)
        {
            var surf = buildSurfaceForKnots(deg, uKnots);
            var (m1, m2) = ContinuityAnalyzer.Analyze(surf, side1Samples, side2Samples);
            var score = RibbonStructureEngine.ComputePairPriorityScore(
                m1, m2, c1 > 0, c2 > 0, o1, o2, g0Tol);
            var sampleU = new double[sampleCount];
            for (int i = 0; i < sampleCount; i++) sampleU[i] = side1Samples[i].NormalizedU;
            double[] residuals = ContinuityAnalyzer.EvaluatePairSampleResiduals(
                surf, side1Samples, side2Samples, o1, o2, g0Tol);
            return new RibbonCandidate<(BSplineSurfaceData, BoundaryContinuityMetrics, BoundaryContinuityMetrics)>(
                (surf, m1, m2), score, sampleU, residuals);
        }

        if (parameters.ExplicitControl)
        {
            int uDeg = System.Math.Clamp(parameters.UDegree, 1, System.Math.Min(9, sampleCount - 1));
            int uSpans = System.Math.Clamp(parameters.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
            if (uDeg + uSpans > sampleCount)
                uSpans = System.Math.Max(1, sampleCount - uDeg);

            if (effectiveBezier && (uSpans > 1 || mandatoryBreaks is { Count: > 0 }) && uDeg >= 4)
            {
                int maxCtrl = System.Math.Max(uDeg + uSpans, (sampleCount * 3) / 4);
                var sampleU = new double[sampleCount];
                for (int i = 0; i < sampleCount; i++) sampleU[i] = side1Samples[i].NormalizedU;
                double[] curvWeights = RibbonStructureEngine.ComputeBoundaryCurvatureWeights(side1Samples, side2Samples);
                var solved = RibbonStructureEngine.SolveExplicitOptimizedC2Bezier(
                    uDeg, uSpans, maxCtrl,
                    uKnots => EvalG2ArcKnots(uDeg, uKnots),
                    sampleU, curvWeights, maxRebalanceIterations: 5,
                    mandatoryBreaks: mandatoryBreaks);
                side1Metrics = solved.M1;
                side2Metrics = solved.M2;
                return solved.Surf;
            }

            var explicitSurf = buildSurface(uDeg, uSpans);
            (side1Metrics, side2Metrics) = ContinuityAnalyzer.Analyze(explicitSurf, side1Samples, side2Samples);
            return explicitSurf;
        }

        int baseUDeg = System.Math.Clamp(System.Math.Min(5, sampleCount - 1), 1, 5);

        if (effectiveBezier)
        {
            int maxCtrl = System.Math.Max(baseUDeg + 2, (sampleCount * 3) / 4);
            var solved = RibbonStructureEngine.SolveAutoAdaptiveC2Bezier(
                baseUDeg, maxPatches: 24, maxControlPoints: maxCtrl,
                uKnots => EvalG2ArcKnots(baseUDeg, uKnots),
                mandatoryBreaks: mandatoryBreaks,
                minPatches: isClosedLoop ? 2 : 1);
            side1Metrics = solved.M1;
            side2Metrics = solved.M2;
            return solved.Surf;
        }

        int clampedMinSpans = System.Math.Clamp(minUSpans, 1, System.Math.Max(1, sampleCount - baseUDeg));
        int maxAutoSpans = System.Math.Min(
            24,
            System.Math.Max(clampedMinSpans, (sampleCount - 1) / 2 - baseUDeg));

        var best = RibbonStructureEngine.SolveAutoUniformUSpans(
            baseUDegree: baseUDeg,
            multiUDegree: baseUDeg,
            minUSpans: clampedMinSpans,
            maxUSpans: maxAutoSpans,
            hintSpan: null,
            solveNominal: (deg, spans) =>
            {
                var cand = buildSurface(deg, spans);
                var (m1, m2) = ContinuityAnalyzer.Analyze(cand, side1Samples, side2Samples);
                var score = RibbonStructureEngine.ComputePairPriorityScore(
                    m1, m2, c1 > 0, c2 > 0, o1, o2, g0Tol);
                return ((cand, m1, m2), score);
            });

        side1Metrics = best.m1;
        side2Metrics = best.m2;
        return best.cand;
    }

    private static double ComputeG0G1G2Score(
        BoundaryContinuityMetrics m1,
        BoundaryContinuityMetrics m2,
        int c1,
        int c2,
        double g0Tol)
    {
        static double SideScore(BoundaryContinuityMetrics m, int c, double tol)
        {
            double ratio = m.MaxPositionError / tol;
            if (c >= 1)
                ratio = System.Math.Max(ratio, m.MaxTangentAngleDeg / 0.1);
            if (c >= 2 && m.MaxCurvatureAbsoluteError > 1e-4)
                ratio = System.Math.Max(ratio, m.MaxCurvatureAliasError / 0.05);
            return ratio;
        }

        return System.Math.Max(SideScore(m1, c1, g0Tol), SideScore(m2, c2, g0Tol));
    }

    private static double ComputeG2ArcNormalAutoFairing(int uDegree, int uSpans, int uCount)
    {
        if (uSpans > 1 || uCount < 3 || uDegree <= 5)
            return 0.0;

        return uDegree switch
        {
            6 => 2e-6,
            7 => 6e-6,
            8 => 1.5e-5,
            _ => 3e-5
        };
    }

    internal static double ComputeSingleGreville(int index, int degree, double[] knots)
    {
        double sum = 0.0;
        for (int r = 1; r <= degree; r++)
            sum += knots[index + r];
        return sum / degree;
    }

    internal readonly struct G2Arc2DSolution
    {
        public required bool Valid { get; init; }
        public required double ArcRadius { get; init; }
        public required double ArcAngle { get; init; }
        public required double Alpha1 { get; init; }
        public required double Alpha2 { get; init; }
        public required double ClothLen1 { get; init; }
        public required double ClothLen2 { get; init; }
        public required double ArcLen { get; init; }
        public required double Ox { get; init; }
        public required double Oy { get; init; }
        public required double A1x { get; init; }
        public required double A1y { get; init; }
        public required double T1Ax { get; init; }
        public required double T1Ay { get; init; }
        public required double N1Ax { get; init; }
        public required double N1Ay { get; init; }
        public required double A2x { get; init; }
        public required double A2y { get; init; }
        public required double T2Ax { get; init; }
        public required double T2Ay { get; init; }
        public required double N2Ax { get; init; }
        public required double N2Ay { get; init; }
    }

    // 4-point Gauss-Legendre nodes and weights mapped to [0, 1] for exact Fresnel clothoid integrals.
    private static readonly double[] Gauss4U =
    {
        0.06943184420297371,
        0.33000947820757187,
        0.6699905217924281,
        0.9305681557970263
    };

    private static readonly double[] Gauss4W =
    {
        0.17392742256872693,
        0.32607257743127307,
        0.32607257743127307,
        0.17392742256872693
    };

    /// <summary>
    /// Evaluates one linear-curvature clothoid lead-in shoulder (turning through <paramref name="alpha"/>
    /// from parent curvature <paramref name="kappaWall"/> to circular core curvature 1/R) using 4-point
    /// Gauss-Legendre quadrature. Returns the circle center's normal offset <paramref name="hDist"/>
    /// from the parent tangent line, tangent advance <paramref name="xOff"/> from contact point, and shoulder arc length.
    /// </summary>
    internal static void EvaluateClothoidShoulder(
        double radius,
        double alpha,
        double kappaWall,
        out double hDist,
        out double xOff,
        out double deltaT,
        out double deltaN,
        out double arcLen)
    {
        if (alpha <= 1e-8 || radius <= 1e-12)
        {
            hDist = radius;
            xOff = 0.0;
            deltaT = 0.0;
            deltaN = 0.0;
            arcLen = 0.0;
            return;
        }

        double kappaArc = 1.0 / radius;
        double kappaEff = System.Math.Clamp(kappaWall, -0.55 * kappaArc, 0.85 * kappaArc);
        arcLen = (2.0 * alpha) / (kappaEff + kappaArc);

        double dt = 0.0;
        double dn = 0.0;
        double dKappa = kappaArc - kappaEff;
        for (int k = 0; k < 4; k++)
        {
            double u = Gauss4U[k];
            double w = Gauss4W[k];
            double ang = arcLen * (kappaEff * u + 0.5 * dKappa * u * u);
            dt += w * System.Math.Cos(ang);
            dn += w * System.Math.Sin(ang);
        }

        deltaT = arcLen * dt;
        deltaN = arcLen * dn;
        hDist = deltaN + radius * System.Math.Cos(alpha);
        xOff = deltaT - radius * System.Math.Sin(alpha);
    }

    private static void ComputeG2ArcShoulderAngles(
        double theta,
        int c1,
        int c2,
        double formFactor,
        double lead,
        out double alpha1,
        out double alpha2)
    {
        double ff = System.Math.Clamp(formFactor, 0.02, 8.0);
        double clampedLead = System.Math.Clamp(lead, 0.2, 5.0);

        // Smooth, strictly monotone decreasing shoulder fraction over FF in [0.02..8.0]:
        // higher FF -> narrower shoulders, wider circular core, larger locked center radius (exact 0.40 at FF=1.0).
        double totalFrac = 0.06 + 0.80 / (1.0 + 1.35 * System.Math.Pow(ff, 1.05));

        bool hasS1 = c1 >= 2;
        bool hasS2 = c2 >= 2;

        if (hasS1 && hasS2)
        {
            double w1 = System.Math.Pow(clampedLead, 0.75);
            double w2 = 1.0 / w1;
            double r1 = System.Math.Clamp(w1 / (w1 + w2), 0.12, 0.88);
            double r2 = 1.0 - r1;
            alpha1 = theta * totalFrac * r1;
            alpha2 = theta * totalFrac * r2;
        }
        else if (hasS1)
        {
            alpha1 = theta * (0.5 * totalFrac);
            alpha2 = 0.0;
        }
        else if (hasS2)
        {
            alpha1 = 0.0;
            alpha2 = theta * (0.5 * totalFrac);
        }
        else
        {
            alpha1 = 0.0;
            alpha2 = 0.0;
        }
    }

    internal static G2Arc2DSolution SolveG2Arc2DGeometry(
        double chord,
        double t1x, double t1y,
        double t2x, double t2y,
        double kappa1, double kappa2,
        int c1, int c2,
        double formFactor,
        double lead)
    {
        // Inward normals pointing toward +eY (rolling-ball center side).
        double n1x = -t1y;
        double n1y = t1x;
        double n2x = t2y;
        double n2y = -t2x;

        double dotN = System.Math.Clamp(n1x * n2x + n1y * n2y, -1.0, 1.0);
        double theta = System.Math.Acos(dotN);
        if (theta < 0.03 || theta > System.Math.PI - 0.03 || chord <= 1e-8)
            return new G2Arc2DSolution { Valid = false, ArcRadius = 0, ArcAngle = 0, Alpha1 = 0, Alpha2 = 0, ClothLen1 = 0, ClothLen2 = 0, ArcLen = 0, Ox = 0, Oy = 0, A1x = 0, A1y = 0, T1Ax = 0, T1Ay = 0, N1Ax = 0, N1Ay = 0, A2x = 0, A2y = 0, T2Ax = 0, T2Ay = 0, N2Ax = 0, N2Ay = 0 };

        ComputeG2ArcShoulderAngles(theta, c1, c2, formFactor, lead, out double alpha1, out double alpha2);

        double sinTheta = System.Math.Sin(theta);
        double cosTheta = System.Math.Cos(theta);

        bool hasS1 = c1 >= 2;
        bool hasS2 = c2 >= 2;

        if (hasS1 && hasS2)
        {
            // Tangent intersection Q = d1*t1 = (chord, 0) + d2*t2.
            double det = -t1x * t2y + t1y * t2x;
            double d1, d2;
            if (det > 1e-6)
            {
                d1 = (-chord * t2y) / det;
                d2 = (-chord * t1y) / det;
            }
            else
            {
                d1 = d2 = 0.5 * chord / System.Math.Max(System.Math.Cos(0.5 * theta), 1e-3);
            }

            if (d1 <= 1e-6 * chord || d2 <= 1e-6 * chord || d1 > chord * 50.0 || d2 > chord * 50.0)
                return new G2Arc2DSolution { Valid = false, ArcRadius = 0, ArcAngle = 0, Alpha1 = 0, Alpha2 = 0, ClothLen1 = 0, ClothLen2 = 0, ArcLen = 0, Ox = 0, Oy = 0, A1x = 0, A1y = 0, T1Ax = 0, T1Ay = 0, N1Ax = 0, N1Ay = 0, A2x = 0, A2y = 0, T2Ax = 0, T2Ay = 0, N2Ax = 0, N2Ay = 0 };

            double alphaTotal = alpha1 + alpha2;
            double clampedLead = System.Math.Clamp(lead, 0.2, 5.0);
            double wLead1 = System.Math.Pow(clampedLead, 0.75);
            double wLead2 = 1.0 / wLead1;
            double leadFrac = System.Math.Clamp(wLead1 / (wLead1 + wLead2), 0.12, 0.88);
            bool hasCurvatureAsymmetry = System.Math.Abs(kappa1 - kappa2) > 1e-7;

            // Solve the curvature-balanced angle split alpha1* in [0.08, 0.92]*alphaTotal where
            // D1(r, alpha1*) == D2(r, alphaTotal - alpha1*) so opposite-curvature curved walls (e.g. convex vs concave)
            // have zero artificial tangent slack and strictly monotone shoulder curvature (zero MinR dip!).
            // When Lead != 1.0, smoothly shift around the balanced split using Lead's asymmetry ratio.
            void ComputeCurvatureBalancedAlphas(double r, out double a1, out double a2)
            {
                double r1Bal = 0.5;
                if (hasCurvatureAsymmetry)
                {
                    double EvalDiff(double frac)
                    {
                        double t1a = alphaTotal * frac;
                        double t2a = alphaTotal * (1.0 - frac);
                        EvaluateClothoidShoulder(r, t1a, kappa1, out double h1, out double x1, out _, out _, out _);
                        EvaluateClothoidShoulder(r, t2a, kappa2, out double h2, out double x2, out _, out _, out _);
                        double req1 = x1 + (h2 - h1 * cosTheta) / sinTheta;
                        double req2 = x2 + (h1 - h2 * cosTheta) / sinTheta;
                        return req1 - req2;
                    }

                    double fLo = 0.08;
                    double fHi = 0.92;
                    double dLo = EvalDiff(fLo);
                    double dHi = EvalDiff(fHi);
                    if (dLo * dHi <= 0.0)
                    {
                        for (int k = 0; k < 14; k++)
                        {
                            double fMid = 0.5 * (fLo + fHi);
                            double dMid = EvalDiff(fMid);
                            if (dMid * dLo <= 0.0)
                            {
                                fHi = fMid;
                                dHi = dMid;
                            }
                            else
                            {
                                fLo = fMid;
                                dLo = dMid;
                            }
                        }
                        r1Bal = 0.5 * (fLo + fHi);
                    }
                    else
                    {
                        r1Bal = System.Math.Abs(dLo) < System.Math.Abs(dHi) ? fLo : fHi;
                    }
                }

                // Combine balanced fraction r1Bal with Lead asymmetry via odds multiplication:
                // at Lead == 1.0 (leadFrac == 0.5) => r1 == r1Bal exactly;
                // on flat walls (r1Bal == 0.5) => r1 == leadFrac exactly.
                double odds = (r1Bal / (1.0 - r1Bal)) * (leadFrac / (1.0 - leadFrac));
                double r1 = System.Math.Clamp(odds / (1.0 + odds), 0.08, 0.92);
                a1 = alphaTotal * r1;
                a2 = alphaTotal * (1.0 - r1);
            }

            double EvalMaxRatio(double r)
            {
                ComputeCurvatureBalancedAlphas(r, out double a1, out double a2);
                EvaluateClothoidShoulder(r, a1, kappa1, out double h1, out double x1, out _, out _, out _);
                EvaluateClothoidShoulder(r, a2, kappa2, out double h2, out double x2, out _, out _, out _);
                double req1 = x1 + (h2 - h1 * cosTheta) / sinTheta;
                double req2 = x2 + (h1 - h2 * cosTheta) / sinTheta;
                return System.Math.Max(req1 / d1, req2 / d2);
            }

            double rLo = 1e-6 * chord;
            double rHi = System.Math.Max(d1, d2) / System.Math.Max(System.Math.Tan(0.5 * theta), 1e-3) * 1.5;
            while (EvalMaxRatio(rHi) < 1.0 && rHi < chord * 100.0)
                rHi *= 2.0;

            for (int iter = 0; iter < 30; iter++)
            {
                double rMid = 0.5 * (rLo + rHi);
                if (EvalMaxRatio(rMid) < 1.0)
                    rLo = rMid;
                else
                    rHi = rMid;
            }

            double rArc = 0.5 * (rLo + rHi);
            ComputeCurvatureBalancedAlphas(rArc, out alpha1, out alpha2);
            EvaluateClothoidShoulder(rArc, alpha1, kappa1, out double h1F, out double x1F, out double dt1F, out double dn1F, out double cloth1);
            EvaluateClothoidShoulder(rArc, alpha2, kappa2, out double h2F, out double x2F, out double dt2F, out double dn2F, out double cloth2);

            double qx = d1 * t1x;
            double qy = d1 * t1y;
            double a1Dist = (h2F - h1F * cosTheta) / sinTheta;
            double ox = qx - a1Dist * t1x + h1F * n1x;
            double oy = qy - a1Dist * t1y + h1F * n1y;

            // When asymmetric Lead != 1.0 leaves extra tangent slack on the tighter side, slide the circle
            // center safely toward the tighter shoulder within the opposite shoulder's convex-hull bound.
            // Keep shift == 0 when Lead == 1.0 so curved-wall clothoids stay strictly monotone with zero overshoot.
            double leadBlend = System.Math.Clamp(System.Math.Abs(System.Math.Log(clampedLead)) / System.Math.Log(2.0), 0.0, 1.0);
            if (leadBlend > 1e-4)
            {
                double s1Slack = System.Math.Max(0.0, d1 - (x1F + a1Dist));
                double a2Dist = (h1F - h2F * cosTheta) / sinTheta;
                double s2Slack = System.Math.Max(0.0, d2 - (x2F + a2Dist));
                if (clampedLead > 1.0 && s2Slack > 1e-6 * chord)
                {
                    double maxDn1 = 0.65 * dt1F * System.Math.Tan(System.Math.Min(alpha1, 1.2));
                    double maxShift = System.Math.Max(0.0, (maxDn1 - dn1F) / System.Math.Max(sinTheta, 1e-3));
                    double shift = System.Math.Min(0.85 * s2Slack, maxShift) * leadBlend;
                    ox -= shift * t2x;
                    oy -= shift * t2y;
                }
                else if (clampedLead < 1.0 && s1Slack > 1e-6 * chord)
                {
                    double maxDn2 = 0.65 * dt2F * System.Math.Tan(System.Math.Min(alpha2, 1.2));
                    double maxShift = System.Math.Max(0.0, (maxDn2 - dn2F) / System.Math.Max(sinTheta, 1e-3));
                    double shift = System.Math.Min(0.85 * s1Slack, maxShift) * leadBlend;
                    ox -= shift * t1x;
                    oy -= shift * t1y;
                }
            }

            double cosA1 = System.Math.Cos(alpha1), sinA1 = System.Math.Sin(alpha1);
            double t1Ax = cosA1 * t1x + sinA1 * n1x;
            double t1Ay = cosA1 * t1y + sinA1 * n1y;
            double n1Ax = -sinA1 * t1x + cosA1 * n1x;
            double n1Ay = -sinA1 * t1y + cosA1 * n1y;

            double cosA2 = System.Math.Cos(alpha2), sinA2 = System.Math.Sin(alpha2);
            double t2Ax = cosA2 * t2x + sinA2 * n2x;
            double t2Ay = cosA2 * t2y + sinA2 * n2y;
            double n2Ax = -sinA2 * t2x + cosA2 * n2x;
            double n2Ay = -sinA2 * t2y + cosA2 * n2y;

            double a1x = ox - rArc * n1Ax;
            double a1y = oy - rArc * n1Ay;
            double a2x = ox - rArc * n2Ax;
            double a2y = oy - rArc * n2Ay;
            double phi = System.Math.Max(theta - alpha1 - alpha2, 1e-4);

            return new G2Arc2DSolution
            {
                Valid = true,
                ArcRadius = rArc,
                ArcAngle = phi,
                Alpha1 = alpha1,
                Alpha2 = alpha2,
                ClothLen1 = cloth1,
                ClothLen2 = cloth2,
                ArcLen = rArc * phi,
                Ox = ox,
                Oy = oy,
                A1x = a1x,
                A1y = a1y,
                T1Ax = t1Ax,
                T1Ay = t1Ay,
                N1Ax = n1Ax,
                N1Ay = n1Ay,
                A2x = a2x,
                A2y = a2y,
                T2Ax = t2Ax,
                T2Ay = t2Ay,
                N2Ax = n2Ax,
                N2Ay = n2Ay
            };
        }

        if (hasS1)
        {
            // Side 1 is G2 (clothoid shoulder + circular arc), Side 2 is G0 (arc terminates exactly at P2 = (chord, 0)).
            double cosA1 = System.Math.Cos(alpha1), sinA1 = System.Math.Sin(alpha1);
            double t1Ax = cosA1 * t1x + sinA1 * n1x;
            double t1Ay = cosA1 * t1y + sinA1 * n1y;
            double n1Ax = -sinA1 * t1x + cosA1 * n1x;
            double n1Ay = -sinA1 * t1y + cosA1 * n1y;

            double EvalResidualS1(double r)
            {
                EvaluateClothoidShoulder(r, alpha1, kappa1, out _, out _, out double dt1, out double dn1, out _);
                double a1x = dt1 * t1x + dn1 * n1x;
                double a1y = dt1 * t1y + dn1 * n1y;
                double wx = chord - a1x;
                double wy = -a1y;
                double wDotN = wx * n1Ax + wy * n1Ay;
                if (wDotN <= 1e-9)
                    return 1.0;
                double rReq = (wx * wx + wy * wy) / (2.0 * wDotN);
                return r - rReq;
            }

            double rLo = 1e-6 * chord;
            double rHi = chord / System.Math.Max(2.0 * System.Math.Sin(0.5 * theta), 1e-3) * 2.5;
            while (EvalResidualS1(rHi) < 0.0 && rHi < chord * 100.0)
                rHi *= 2.0;

            for (int iter = 0; iter < 30; iter++)
            {
                double rMid = 0.5 * (rLo + rHi);
                if (EvalResidualS1(rMid) < 0.0)
                    rLo = rMid;
                else
                    rHi = rMid;
            }

            double rArc = 0.5 * (rLo + rHi);
            EvaluateClothoidShoulder(rArc, alpha1, kappa1, out _, out _, out double dt1F, out double dn1F, out double cloth1);
            double a1xF = dt1F * t1x + dn1F * n1x;
            double a1yF = dt1F * t1y + dn1F * n1y;
            double ox = a1xF + rArc * n1Ax;
            double oy = a1yF + rArc * n1Ay;

            double a2x = chord;
            double a2y = 0.0;
            double dx2 = ox - a2x;
            double dy2 = oy - a2y;
            double len2 = System.Math.Sqrt(dx2 * dx2 + dy2 * dy2);
            if (len2 <= 1e-9)
                return new G2Arc2DSolution { Valid = false, ArcRadius = 0, ArcAngle = 0, Alpha1 = 0, Alpha2 = 0, ClothLen1 = 0, ClothLen2 = 0, ArcLen = 0, Ox = 0, Oy = 0, A1x = 0, A1y = 0, T1Ax = 0, T1Ay = 0, N1Ax = 0, N1Ay = 0, A2x = 0, A2y = 0, T2Ax = 0, T2Ay = 0, N2Ax = 0, N2Ay = 0 };

            double n2Ax = dx2 / len2;
            double n2Ay = dy2 / len2;
            // Inward tangent at A2 pointing back toward A1 (perpendicular to n2A).
            double t2Ax = -n2Ay;
            double t2Ay = n2Ax;
            if (t2Ax * (a1xF - a2x) + t2Ay * (a1yF - a2y) < 0.0)
            {
                t2Ax = -t2Ax;
                t2Ay = -t2Ay;
            }

            double phi = System.Math.Acos(System.Math.Clamp(n1Ax * n2Ax + n1Ay * n2Ay, -1.0, 1.0));
            phi = System.Math.Max(phi, 1e-4);

            return new G2Arc2DSolution
            {
                Valid = true,
                ArcRadius = rArc,
                ArcAngle = phi,
                Alpha1 = alpha1,
                Alpha2 = 0.0,
                ClothLen1 = cloth1,
                ClothLen2 = 0.0,
                ArcLen = rArc * phi,
                Ox = ox,
                Oy = oy,
                A1x = a1xF,
                A1y = a1yF,
                T1Ax = t1Ax,
                T1Ay = t1Ay,
                N1Ax = n1Ax,
                N1Ay = n1Ay,
                A2x = a2x,
                A2y = a2y,
                T2Ax = t2Ax,
                T2Ay = t2Ay,
                N2Ax = n2Ax,
                N2Ay = n2Ay
            };
        }

        // Side 2 is G2 (circular arc starting at P1 = (0,0) + Side 2 clothoid shoulder), Side 1 is G0.
        {
            double cosA2 = System.Math.Cos(alpha2), sinA2 = System.Math.Sin(alpha2);
            double t2Ax = cosA2 * t2x + sinA2 * n2x;
            double t2Ay = cosA2 * t2y + sinA2 * n2y;
            double n2Ax = -sinA2 * t2x + cosA2 * n2x;
            double n2Ay = -sinA2 * t2y + cosA2 * n2y;

            double EvalResidualS2(double r)
            {
                EvaluateClothoidShoulder(r, alpha2, kappa2, out _, out _, out double dt2, out double dn2, out _);
                double a2x = chord + dt2 * t2x + dn2 * n2x;
                double a2y = dt2 * t2y + dn2 * n2y;
                double wx = -a2x;
                double wy = -a2y;
                double wDotN = wx * n2Ax + wy * n2Ay;
                if (wDotN <= 1e-9)
                    return 1.0;
                double rReq = (wx * wx + wy * wy) / (2.0 * wDotN);
                return r - rReq;
            }

            double rLo = 1e-6 * chord;
            double rHi = chord / System.Math.Max(2.0 * System.Math.Sin(0.5 * theta), 1e-3) * 2.5;
            while (EvalResidualS2(rHi) < 0.0 && rHi < chord * 100.0)
                rHi *= 2.0;

            for (int iter = 0; iter < 30; iter++)
            {
                double rMid = 0.5 * (rLo + rHi);
                if (EvalResidualS2(rMid) < 0.0)
                    rLo = rMid;
                else
                    rHi = rMid;
            }

            double rArc = 0.5 * (rLo + rHi);
            EvaluateClothoidShoulder(rArc, alpha2, kappa2, out _, out _, out double dt2F, out double dn2F, out double cloth2);
            double a2xF = chord + dt2F * t2x + dn2F * n2x;
            double a2yF = dt2F * t2y + dn2F * n2y;
            double ox = a2xF + rArc * n2Ax;
            double oy = a2yF + rArc * n2Ay;

            double a1x = 0.0;
            double a1y = 0.0;
            double dx1 = ox - a1x;
            double dy1 = oy - a1y;
            double len1 = System.Math.Sqrt(dx1 * dx1 + dy1 * dy1);
            if (len1 <= 1e-9)
                return new G2Arc2DSolution { Valid = false, ArcRadius = 0, ArcAngle = 0, Alpha1 = 0, Alpha2 = 0, ClothLen1 = 0, ClothLen2 = 0, ArcLen = 0, Ox = 0, Oy = 0, A1x = 0, A1y = 0, T1Ax = 0, T1Ay = 0, N1Ax = 0, N1Ay = 0, A2x = 0, A2y = 0, T2Ax = 0, T2Ay = 0, N2Ax = 0, N2Ay = 0 };

            double n1Ax = dx1 / len1;
            double n1Ay = dy1 / len1;
            double t1Ax = n1Ay;
            double t1Ay = -n1Ax;
            if (t1Ax * (a2xF - a1x) + t1Ay * (a2yF - a1y) < 0.0)
            {
                t1Ax = -t1Ax;
                t1Ay = -t1Ay;
            }

            double phi = System.Math.Acos(System.Math.Clamp(n1Ax * n2Ax + n1Ay * n2Ay, -1.0, 1.0));
            phi = System.Math.Max(phi, 1e-4);

            return new G2Arc2DSolution
            {
                Valid = true,
                ArcRadius = rArc,
                ArcAngle = phi,
                Alpha1 = 0.0,
                Alpha2 = alpha2,
                ClothLen1 = 0.0,
                ClothLen2 = cloth2,
                ArcLen = rArc * phi,
                Ox = ox,
                Oy = oy,
                A1x = a1x,
                A1y = a1y,
                T1Ax = t1Ax,
                T1Ay = t1Ay,
                N1Ax = n1Ax,
                N1Ay = n1Ay,
                A2x = a2xF,
                A2y = a2yF,
                T2Ax = t2Ax,
                T2Ay = t2Ay,
                N2Ax = n2Ax,
                N2Ay = n2Ay
            };
        }
    }

    private static void BuildCrossSectionFrame(
        FilletRailStation st,
        Vec3 t1In,
        Vec3 t2In,
        Vec3? planarNormal,
        out Vec3 p1,
        out Vec3 ex,
        out Vec3 ey,
        out Vec3 ez,
        out double chord,
        out Vec3 t1Unit,
        out Vec3 t2Unit,
        out double t1x, out double t1y, out double t1z,
        out double t2x, out double t2y, out double t2z)
    {
        var e1 = st.Side1Sample;
        var e2 = st.Side2Sample;
        p1 = e1.Position;
        Vec3 p2 = e2.Position;
        Vec3 d = p2 - p1;
        chord = System.Math.Max(d.Length, 1e-6);
        ex = d / chord;

        Vec3 n1 = e1.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 n2 = e2.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 nSum = n1 + n2;

        if (planarNormal is Vec3 m)
        {
            ez = m.UnitizeOrDefault(Vec3.ZAxis);
            ey = Vec3.Cross(ez, ex).UnitizeOrDefault(Vec3.YAxis);
            if (Vec3.Dot(ey, nSum) < 0.0)
            {
                ey = -ey;
                ez = -ez;
            }
        }
        else
        {
            Vec3 nProj = nSum - ex * Vec3.Dot(nSum, ex);
            if (!nProj.TryUnitize(out ey))
            {
                Vec3 alt = n1 - ex * Vec3.Dot(n1, ex);
                ey = alt.TryUnitize(out var a) ? a : Vec3.ZAxis;
            }
            ez = Vec3.Cross(ex, ey).UnitizeOrDefault(Vec3.ZAxis);
        }

        t1Unit = t1In.UnitizeOrDefault(e1.CrossTangent.UnitizeOrDefault(ex));
        t2Unit = t2In.UnitizeOrDefault(e2.CrossTangent.UnitizeOrDefault(-ex));

        t1z = Vec3.Dot(t1Unit, ez);
        t2z = Vec3.Dot(t2Unit, ez);

        double raw1x = Vec3.Dot(t1Unit, ex);
        double raw1y = Vec3.Dot(t1Unit, ey);
        double len1 = System.Math.Sqrt(raw1x * raw1x + raw1y * raw1y);
        if (len1 > 1e-8)
        {
            t1x = raw1x / len1;
            t1y = raw1y / len1;
        }
        else
        {
            t1x = 1.0;
            t1y = 0.0;
        }

        double raw2x = Vec3.Dot(t2Unit, ex);
        double raw2y = Vec3.Dot(t2Unit, ey);
        double len2 = System.Math.Sqrt(raw2x * raw2x + raw2y * raw2y);
        if (len2 > 1e-8)
        {
            t2x = raw2x / len2;
            t2y = raw2y / len2;
        }
        else
        {
            t2x = -1.0;
            t2y = 0.0;
        }
    }

    private static G2ArcTripleKnotLayout BuildG2ArcTripleKnotLayout(
        FilletRailStation refStation,
        int c1,
        int c2,
        double formFactor,
        double lead)
    {
        const int vDeg = 5;
        bool hasS1 = c1 >= 2;
        bool hasS2 = c2 >= 2;

        BuildCrossSectionFrame(
            refStation, refStation.Side1Sample.CrossTangent, refStation.Side2Sample.CrossTangent, planarNormal: null,
            out _, out _, out _, out _, out double chord, out var t1U, out var t2U,
            out double t1x, out double t1y, out _, out double t2x, out double t2y, out _);

        double k1 = refStation.Side1Sample.HasSurface ? refStation.Side1Sample.NormalCurvatureAlong(t1U) : 0.0;
        double k2 = refStation.Side2Sample.HasSurface ? refStation.Side2Sample.NormalCurvatureAlong(t2U) : 0.0;
        var sol = SolveG2Arc2DGeometry(chord, t1x, t1y, t2x, t2y, k1, k2, c1, c2, formFactor, lead);

        double[] vKnots;
        int vCount;
        int vSpans;
        int arcStartCtrl;
        double vArcStart;
        double vArcEnd;

        if (hasS1 && hasS2)
        {
            double l0 = sol.Valid ? System.Math.Max(sol.ClothLen1, 1e-6) : 0.3;
            double l1 = sol.Valid ? System.Math.Max(sol.ArcLen, 1e-6) : 0.4;
            double l2 = sol.Valid ? System.Math.Max(sol.ClothLen2, 1e-6) : 0.3;
            double sum = l0 + l1 + l2;
            double w0 = System.Math.Clamp(l0 / sum, 0.12, 0.42);
            double w2 = System.Math.Clamp(l2 / sum, 0.12, 0.42);
            double w1 = System.Math.Max(0.16, 1.0 - w0 - w2);
            double renorm = w0 + w1 + w2;
            w0 /= renorm;
            w1 /= renorm;

            double v1 = w0;
            double v2 = w0 + w1;
            vSpans = 3;
            vCount = 12;
            arcStartCtrl = 3;
            vArcStart = v1;
            vArcEnd = v2;
            vKnots = new[]
            {
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                v1, v1, v1,
                v2, v2, v2,
                1.0, 1.0, 1.0, 1.0, 1.0, 1.0
            };
        }
        else if (hasS1)
        {
            double l0 = sol.Valid ? System.Math.Max(sol.ClothLen1, 1e-6) : 0.35;
            double l1 = sol.Valid ? System.Math.Max(sol.ArcLen, 1e-6) : 0.65;
            double v1 = System.Math.Clamp(l0 / (l0 + l1), 0.15, 0.55);
            vSpans = 2;
            vCount = 9;
            arcStartCtrl = 3;
            vArcStart = v1;
            vArcEnd = 1.0;
            vKnots = new[]
            {
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                v1, v1, v1,
                1.0, 1.0, 1.0, 1.0, 1.0, 1.0
            };
        }
        else
        {
            double l1 = sol.Valid ? System.Math.Max(sol.ArcLen, 1e-6) : 0.65;
            double l2 = sol.Valid ? System.Math.Max(sol.ClothLen2, 1e-6) : 0.35;
            double v2 = 1.0 - System.Math.Clamp(l2 / (l1 + l2), 0.15, 0.55);
            vSpans = 2;
            vCount = 9;
            arcStartCtrl = 0;
            vArcStart = 0.0;
            vArcEnd = v2;
            vKnots = new[]
            {
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                v2, v2, v2,
                1.0, 1.0, 1.0, 1.0, 1.0, 1.0
            };
        }

        double[,] basisToBSpline = BuildArcSpanBezierToBSplineMatrix(vCount, vDeg, vKnots, arcStartCtrl, vArcStart, vArcEnd);

        BSplineBasis.EvaluateStartDerivativeCoefficients(vCount, vDeg, vKnots, out double b11S1, out double b21S1, out double b22S1);
        BSplineBasis.EvaluateEndDerivativeCoefficients(vCount, vDeg, vKnots, out double b11S2, out double b21S2, out double b22S2);

        return new G2ArcTripleKnotLayout
        {
            VDegree = vDeg,
            VCount = vCount,
            VSpans = vSpans,
            VKnots = vKnots,
            ArcStartCtrl = arcStartCtrl,
            VArcStart = vArcStart,
            VArcEnd = vArcEnd,
            ArcBezierToBSpline = basisToBSpline,
            B11Side1 = b11S1,
            B21Side1 = b21S1,
            B22Side1 = b22S1,
            B11Side2 = b11S2,
            B21Side2 = b21S2,
            B22Side2 = b22S2
        };
    }

    /// <summary>
    /// Computes the exact 6x6 change-of-basis matrix mapping a degree-5 Bezier curve M[0..5] on
    /// [vStart, vEnd] to the 6 active B-spline control points B[arcStartCtrl .. arcStartCtrl + 5].
    /// </summary>
    internal static double[,] BuildArcSpanBezierToBSplineMatrix(
        int vCount,
        int vDeg,
        double[] vKnots,
        int arcStartCtrl,
        double vStart,
        double vEnd)
    {
        const int n = 6;
        var aMat = new double[n, n];
        var rhs = new double[n, n];
        Span<double> bspBasis = stackalloc double[n];
        double vSpan = vEnd - vStart;

        for (int k = 0; k < n; k++)
        {
            double s = (double)k / (n - 1);
            // Pull endpoints slightly inside [vStart, vEnd] so FindSpan always selects the middle span cleanly.
            double vEval = vStart + System.Math.Clamp(s, 1e-9, 1.0 - 1e-9) * vSpan;
            int span = BSplineBasis.FindSpan(vCount, vDeg, vKnots, vEval);
            BSplineBasis.EvaluateBasisDerivativesInto(span, vEval, vDeg, vKnots, 0, bspBasis);
            int jStart = span - vDeg;
            for (int r = 0; r < n; r++)
            {
                int ctrlIdx = jStart + r - arcStartCtrl;
                if (ctrlIdx >= 0 && ctrlIdx < n)
                    aMat[k, ctrlIdx] = bspBasis[r];
            }

            double u = 1.0 - s;
            double u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
            double s2 = s * s, s3 = s2 * s, s4 = s3 * s, s5 = s4 * s;
            rhs[k, 0] = u5;
            rhs[k, 1] = 5.0 * u4 * s;
            rhs[k, 2] = 10.0 * u3 * s2;
            rhs[k, 3] = 10.0 * u2 * s3;
            rhs[k, 4] = 5.0 * u * s4;
            rhs[k, 5] = s5;
        }

        return DenseLinearSolver.SolveMultiRhs(aMat, rhs);
    }

    /// <summary>
    /// Computes closed-form dimensionless leg parameters (lambda, mu) for a symmetric degree-5 non-rational
    /// Bezier circular arc of sweep angle <paramref name="arcAngle"/> that simultaneously achieves:
    /// - Exact endpoint position, tangent, and curvature (kappa(0) = kappa(1) = 1/R)
    /// - Exact midpoint position on the circle (M(0.5) = A_mid)
    /// - Near-zero tangent acceleration (mu ~= 2 * lambda) and &lt; 0.02% curvature variation up to 90°.
    /// </summary>
    internal static void SolveOptimalDegree5CircularArcParams(double arcAngle, out double lambda, out double mu)
    {
        double phi = System.Math.Clamp(arcAngle, 1e-4, System.Math.PI - 0.02);
        double psi = 0.5 * phi;
        double sinP = System.Math.Sin(psi);
        double cosP = System.Math.Cos(psi);

        lambda = 0.2 * phi;
        if (sinP < 1e-5)
        {
            mu = 0.4 * phi;
            return;
        }

        mu = (1.6 * (1.0 - cosP) + 1.25 * lambda * lambda * cosP) / sinP - 0.5 * lambda;
    }

    /// <summary>
    /// Computes the exact 3-span (V(5/3sp), 12 CVs) or single-sided 2-span (V(5/2sp), 9 CVs) non-rational
    /// C2 B-spline cross-section for G2 Curvature/Arc:
    /// - The middle span [VArcStart, VArcEnd] is an exact degree-5 non-rational circular arc of locked radius R_arc
    ///   (decoupled from boundary G0/G1/G2 CVs B[0..2] and B[last-2..last], so parent curvature and ReMatchSideContinuity
    ///   never perturb the circular core).
    /// - Side G2 shoulders are quintic C2 clothoid-like transitions with zero tangent acceleration (arm2 = 2 * arm1)
    ///   and strict planar Connect compliance when <paramref name="planarNormal"/> is set.
    /// </summary>
    private static Vec3[] ComputeG2CurvatureArcTripleKnotSectionCvs(
        FilletRailStation st,
        Vec3 t1In,
        Vec3 t2In,
        int c1,
        int c2,
        G2ArcTripleKnotLayout layout,
        double formFactor,
        double lead,
        Vec3? planarNormal)
    {
        var e1 = st.Side1Sample;
        var e2 = st.Side2Sample;
        Vec3 n1 = e1.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 n2 = e2.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);

        BuildCrossSectionFrame(
            st, t1In, t2In, planarNormal,
            out Vec3 p1, out Vec3 ex, out Vec3 ey, out Vec3 ez, out double chord,
            out Vec3 t1Unit, out Vec3 t2Unit,
            out double t1x, out double t1y, out double t1z,
            out double t2x, out double t2y, out double t2z);

        double kappa1 = e1.HasSurface ? e1.NormalCurvatureAlong(t1Unit) : 0.0;
        double kappa2 = e2.HasSurface ? e2.NormalCurvatureAlong(t2Unit) : 0.0;

        var sol = SolveG2Arc2DGeometry(chord, t1x, t1y, t2x, t2y, kappa1, kappa2, c1, c2, formFactor, lead);
        if (!sol.Valid)
        {
            // Degenerate geometry fallback (nearly flat < 2 deg or U-turn > 178 deg).
            return ComputeG2CurvatureArcSectionCvs(
                st, t1In, t2In, c1, c2,
                layout.VDegree, layout.VCount - layout.VDegree, layout.VKnots,
                layout.B11Side1, layout.B22Side1, formFactor, lead, planarNormal);
        }

        // Lift 2D section points (x, y) to 3D with optional smooth cubic Hermite out-of-plane twist
        // when 3D Edge Align tilts t1 or t2 out of the cross-section plane (strictly 0 for planar Connect).
        double totalArcApprox = System.Math.Max(sol.ClothLen1 + sol.ArcLen + sol.ClothLen2, chord);
        bool hasOutOfPlane = !planarNormal.HasValue && (System.Math.Abs(t1z) + System.Math.Abs(t2z) > 1e-7);

        double EvalHermiteZ(double sGlobal)
        {
            if (!hasOutOfPlane) return 0.0;
            double s = System.Math.Clamp(sGlobal, 0.0, 1.0);
            double s2 = s * s;
            double s3 = s2 * s;
            double h10 = s3 - 2.0 * s2 + s;
            double h11 = s3 - s2;
            return h10 * (totalArcApprox * t1z) + h11 * (-totalArcApprox * t2z);
        }

        Vec3 Lift2D(double x, double y, double sGlobal)
            => p1 + ex * x + ey * y + ez * EvalHermiteZ(sGlobal);

        // Build ultra-accurate G2/midpoint-curvature-exact degree-5 non-rational circular arc Bezier M[0..5]
        // on [VArcStart, VArcEnd] (< 0.01% curvature variation even for wide 90+ deg arc cores).
        double rArc = sol.ArcRadius;
        SolveOptimalDegree5CircularArcParams(sol.ArcAngle, out double lambdaOpt, out double muOpt);
        double leg1 = lambdaOpt * rArc;
        double leg2 = muOpt * rArc;
        double h2Arc = 1.25 * lambdaOpt * lambdaOpt * rArc;

        double m0x = sol.A1x, m0y = sol.A1y;
        double m5x = sol.A2x, m5y = sol.A2y;
        double m1x = m0x + sol.T1Ax * leg1, m1y = m0y + sol.T1Ay * leg1;
        double m4x = m5x + sol.T2Ax * leg1, m4y = m5y + sol.T2Ay * leg1;
        double m2x = m0x + sol.T1Ax * leg2 + sol.N1Ax * h2Arc;
        double m2y = m0y + sol.T1Ay * leg2 + sol.N1Ay * h2Arc;
        double m3x = m5x + sol.T2Ax * leg2 + sol.N2Ax * h2Arc;
        double m3y = m5y + sol.T2Ay * leg2 + sol.N2Ay * h2Arc;

        double sStart = layout.VArcStart;
        double sSpan = layout.VArcEnd - layout.VArcStart;
        Span<Vec3> arcBezier = stackalloc Vec3[6];
        arcBezier[0] = Lift2D(m0x, m0y, sStart);
        arcBezier[1] = Lift2D(m1x, m1y, sStart + 0.2 * sSpan);
        arcBezier[2] = Lift2D(m2x, m2y, sStart + 0.4 * sSpan);
        arcBezier[3] = Lift2D(m3x, m3y, sStart + 0.6 * sSpan);
        arcBezier[4] = Lift2D(m4x, m4y, sStart + 0.8 * sSpan);
        arcBezier[5] = Lift2D(m5x, m5y, sStart + sSpan);

        // Pin arc endpoints directly to contact points when a side is G0.
        if (c1 < 2) arcBezier[0] = e1.Position;
        if (c2 < 2) arcBezier[5] = e2.Position;

        var cvs = new Vec3[layout.VCount];
        var wMat = layout.ArcBezierToBSpline;
        for (int r = 0; r < 6; r++)
        {
            Vec3 pt = Vec3.Zero;
            for (int m = 0; m < 6; m++)
                pt += arcBezier[m] * wMat[r, m];
            cvs[layout.ArcStartCtrl + r] = pt;
        }

        // Exact planar G2 curvature lift vectors when planar Connect is active.
        Vec3 g2Lift1 = n1;
        Vec3 g2Lift2 = n2;
        if (planarNormal is Vec3 pm)
        {
            if (EdgeAligner.TryComputePlanarLiftVector(pm, t1Unit, n1, out var lift1))
                g2Lift1 = lift1;
            if (EdgeAligner.TryComputePlanarLiftVector(pm, t2Unit, n2, out var lift2))
                g2Lift2 = lift2;
        }

        // Side 1 G0/G1/G2 shoulder CVs: B[0], B[1], B[2].
        if (c1 >= 2)
        {
            double v1 = layout.VArcStart;
            double ratio1 = v1 / System.Math.Max(sSpan, 1e-6);
            Vec3 q4 = arcBezier[0] - (arcBezier[1] - arcBezier[0]) * ratio1;
            Vec3 q3 = q4 * 2.0 - arcBezier[0] + (arcBezier[2] - arcBezier[1] * 2.0 + arcBezier[0]) * (ratio1 * ratio1);

            double dAvail1 = Vec3.Dot(q3 - e1.Position, t1Unit);
            double dMin1 = System.Math.Max(chord * 0.02, 1e-5);
            double dSafe1 = System.Math.Max(dAvail1, dMin1);
            double arm1 = dSafe1 / 3.0;
            double arm2 = 2.0 * arm1;

            cvs[0] = e1.Position;
            cvs[1] = e1.Position + t1Unit * arm1;
            double svSpeed1 = System.Math.Abs(layout.B11Side1) * arm1;
            double hN2_1 = System.Math.Abs(layout.B22Side1) > 1e-12
                ? (kappa1 * svSpeed1 * svSpeed1) / layout.B22Side1
                : 0.0;
            cvs[2] = e1.Position + t1Unit * arm2 + g2Lift1 * hN2_1;
        }

        // Side 2 G0/G1/G2 shoulder CVs: B[last], B[last - 1], B[last - 2].
        if (c2 >= 2)
        {
            int last = layout.VCount - 1;
            double v2Len = 1.0 - layout.VArcEnd;
            double ratio2 = v2Len / System.Math.Max(sSpan, 1e-6);
            Vec3 q4 = arcBezier[5] - (arcBezier[4] - arcBezier[5]) * ratio2;
            Vec3 q3 = q4 * 2.0 - arcBezier[5] + (arcBezier[3] - arcBezier[4] * 2.0 + arcBezier[5]) * (ratio2 * ratio2);

            double dAvail2 = Vec3.Dot(q3 - e2.Position, t2Unit);
            double dMin2 = System.Math.Max(chord * 0.02, 1e-5);
            double dSafe2 = System.Math.Max(dAvail2, dMin2);
            double arm1 = dSafe2 / 3.0;
            double arm2 = 2.0 * arm1;

            cvs[last] = e2.Position;
            cvs[last - 1] = e2.Position + t2Unit * arm1;
            double svSpeed2 = System.Math.Abs(layout.B11Side2) * arm1;
            double hN2_2 = System.Math.Abs(layout.B22Side2) > 1e-12
                ? (kappa2 * svSpeed2 * svSpeed2) / layout.B22Side2
                : 0.0;
            cvs[last - 2] = e2.Position + t2Unit * arm2 + g2Lift2 * hN2_2;
        }

        return cvs;
    }

    /// <summary>
    /// Computes non-rational B-spline / Bezier control points for one G2 Curvature/Arc cross-section:
    /// exact G0/G1/G2 boundary lead-in shoulders coupled via SPD least-squares to a Form-Factor-modulated
    /// circular-arc core target curve. Guarantees strict coplanarity when <paramref name="planarNormal"/> is set.
    /// </summary>
    private static Vec3[] ComputeG2CurvatureArcSectionCvs(
        FilletRailStation st,
        Vec3 t1In,
        Vec3 t2In,
        int c1,
        int c2,
        int vDeg,
        int vSpans,
        double[] vKnots,
        double b11,
        double b22,
        double formFactor,
        double lead,
        Vec3? planarNormal)
    {
        int vCount = vDeg + vSpans;
        int last = vCount - 1;

        var e1 = st.Side1Sample;
        var e2 = st.Side2Sample;
        Vec3 p1 = e1.Position;
        Vec3 p2 = e2.Position;
        Vec3 n1 = e1.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 n2 = e2.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);

        Vec3 t1 = t1In.UnitizeOrDefault(e1.CrossTangent.UnitizeOrDefault((p2 - p1).UnitizeOrDefault(Vec3.XAxis)));
        Vec3 t2 = t2In.UnitizeOrDefault(e2.CrossTangent.UnitizeOrDefault((p1 - p2).UnitizeOrDefault(-Vec3.XAxis)));

        double dotN = System.Math.Clamp(Vec3.Dot(n1, n2), -1.0, 1.0);
        double w1 = System.Math.Clamp(System.Math.Sqrt(System.Math.Max(0.0, 0.5 * (1.0 + dotN))), MinCircularWeight, MaxCircularWeight);
        double theta = System.Math.Clamp(System.Math.Acos(dotN), 1e-4, System.Math.PI - 1e-4);

        // Compute tangent intersection Q along t1, t2 for the reference circular-arc core and safe shoulder clamping.
        Vec3 d = p2 - p1;
        double chord = System.Math.Max(d.Length, 1e-6);
        double eDot = Vec3.Dot(t1, t2);
        double denom = 1.0 - eDot * eDot;
        Vec3 q;
        bool hasIntersect = false;
        double tanDist1 = 0.0;
        double tanDist2 = 0.0;
        if (denom > 1e-8)
        {
            double dt1 = Vec3.Dot(d, t1);
            double dt2 = Vec3.Dot(d, t2);
            double a = (dt1 - eDot * dt2) / denom;
            double b = (eDot * dt1 - dt2) / denom;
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

        // Keep reference arc and boundary curvature lifts strictly inside planar Connect end plane when active.
        Vec3 n1Lift = n1;
        Vec3 n2Lift = n2;
        Vec3 g2Lift1 = n1;
        Vec3 g2Lift2 = n2;
        if (planarNormal is Vec3 m)
        {
            if (EdgeAligner.TryComputePlanarLiftVector(m, t1, n1, out var lift1))
            {
                g2Lift1 = lift1;
                n1Lift = lift1.UnitizeOrDefault(n1);
            }
            if (EdgeAligner.TryComputePlanarLiftVector(m, t2, n2, out var lift2))
            {
                g2Lift2 = lift2;
                n2Lift = lift2.UnitizeOrDefault(n2);
            }
            q -= m * Vec3.Dot(q - p1, m);
        }

        double effR = chord / System.Math.Max(2.0 * System.Math.Sin(0.5 * theta), 1e-4);
        double arcLen = effR * theta;

        double ff = System.Math.Clamp(formFactor, 0.1, 2.0);
        double clampedLead = System.Math.Clamp(lead, 0.2, 5.0);

        double biasScale1 = 1.0;
        double biasScale2 = 1.0;
        if (hasIntersect && System.Math.Abs(tanDist1 - tanDist2) / (tanDist1 + tanDist2) > 1e-4)
        {
            double legSum = tanDist1 + tanDist2;
            biasScale1 = 2.0 * tanDist1 / legSum;
            biasScale2 = 2.0 * tanDist2 / legSum;
        }

        // Place exact G0 / G1 / G2 boundary CVs on each constrained side.
        var cvs = new Vec3[vCount];
        var isFixed = new bool[vCount];

        cvs[0] = p1;
        isFixed[0] = true;
        cvs[last] = p2;
        isFixed[last] = true;

        double g1 = ComputeSingleGreville(1, vDeg, vKnots);
        double g2 = ComputeSingleGreville(2, vDeg, vKnots);
        double g2Ratio = g1 > 1e-12 ? (0.85 * g2 / g1) : 1.70;

        // Higher FormFactor shortens G2 shoulders and flattens the arc core (larger MeasuredMinRadius);
        // lower FormFactor lengthens G2 shoulders and sharpens the arc core (smaller MeasuredMinRadius).
        double shoulderScale = 1.25 * System.Math.Pow(ff, -0.25);

        double s1 = System.Math.Sqrt(clampedLead);
        double s2 = 1.0 / s1;

        double ComputeSafeArm(double rawArm1, bool hasTanCap, double tanCap, out double outArm1)
        {
            double maxArm1 = hasTanCap ? tanCap * 0.42 : chord * 0.24;
            double maxArm2 = hasTanCap ? tanCap * 0.78 : chord * 0.42;
            double a1 = System.Math.Min(rawArm1, maxArm1);
            double a2 = a1 * g2Ratio;
            if (a2 > maxArm2 && a2 > 1e-12)
            {
                double shrink = maxArm2 / a2;
                a1 *= shrink;
                a2 = maxArm2;
            }

            double minA1 = 1e-5 * chord;
            if (a1 < minA1) a1 = minA1;
            if (a2 < a1 * 1.15) a2 = a1 * 1.15;
            outArm1 = a1;
            return a2;
        }

        double inset1 = 0.0;
        double inset2 = 0.0;

        if (c1 >= 2 && e1.HasSurface && System.Math.Abs(b22) > 1e-12)
        {
            double baseArc1 = arcLen * biasScale1;
            double arm1_2 = ComputeSafeArm(
                baseArc1 * g1 * shoulderScale * s1,
                hasIntersect, tanDist1, out double arm1_1);

            cvs[1] = p1 + t1 * arm1_1;
            double svSpeed1 = System.Math.Abs(b11) * arm1_1;
            double kappa1 = e1.NormalCurvatureAlong(t1);
            double hN2_1 = (kappa1 * svSpeed1 * svSpeed1) / b22;
            cvs[2] = p1 + t1 * arm1_2 + g2Lift1 * hN2_1;
            isFixed[1] = true;
            isFixed[2] = true;

            double maxInset1 = hasIntersect ? tanDist1 * 0.55 : chord * 0.22;
            inset1 = System.Math.Min(0.48 * arm1_1, maxInset1);
        }

        if (c2 >= 2 && e2.HasSurface && System.Math.Abs(b22) > 1e-12)
        {
            double baseArc2 = arcLen * biasScale2;
            double arm2_2 = ComputeSafeArm(
                baseArc2 * g1 * shoulderScale * s2,
                hasIntersect, tanDist2, out double arm2_1);

            cvs[last - 1] = p2 + t2 * arm2_1;
            double svSpeed2 = System.Math.Abs(b11) * arm2_1;
            double kappa2 = e2.NormalCurvatureAlong(t2);
            double hN2_2 = (kappa2 * svSpeed2 * svSpeed2) / b22;
            cvs[last - 2] = p2 + t2 * arm2_2 + g2Lift2 * hN2_2;
            isFixed[last - 1] = true;
            isFixed[last - 2] = true;

            double maxInset2 = hasIntersect ? tanDist2 * 0.55 : chord * 0.22;
            inset2 = System.Math.Min(0.48 * arm2_1, maxInset2);
        }

        // Construct the inset degree-5 circular-arc core target curve A(v) tangent to t1, t2 along the
        // G2 lead-in shoulders so the transition from boundary curvature to the flat-top circular plateau
        // is strictly monotone with zero shoulder overshoot.
        Vec3 pc1 = p1 + t1 * inset1;
        Vec3 pc2 = p2 + t2 * inset2;
        double coreChord = System.Math.Max(Vec3.Distance(pc1, pc2), 1e-6);
        double coreEffR = coreChord / System.Math.Max(2.0 * System.Math.Sin(0.5 * theta), 1e-4);
        double coreArcLen = coreEffR * theta;

        double wScale = ff >= 1.0
            ? 1.0 / (1.0 + 0.18 * (ff - 1.0))
            : System.Math.Pow(ff, -0.35);
        double wEff = System.Math.Clamp(w1 * wScale, 0.05, 6.0);

        double baseLeg1 = coreArcLen * 0.2;
        double baseLeg2 = baseLeg1;
        double kStep = (coreArcLen * coreArcLen) / System.Math.Max(20.0 * coreEffR, 1e-6);
        double kStep1 = kStep;
        double kStep2 = kStep;

        double coreTan1 = hasIntersect ? System.Math.Max(tanDist1 - inset1, 1e-6) : 0.0;
        double coreTan2 = hasIntersect ? System.Math.Max(tanDist2 - inset2, 1e-6) : 0.0;
        if (hasIntersect && System.Math.Abs(coreTan1 - coreTan2) / (coreTan1 + coreTan2) > 1e-4)
        {
            double cLegSum = coreTan1 + coreTan2;
            double cScale1 = 2.0 * coreTan1 / cLegSum;
            double cScale2 = 2.0 * coreTan2 / cLegSum;
            baseLeg1 = System.Math.Min(coreTan1 * 0.65, coreArcLen * 0.2 * cScale1);
            baseLeg2 = System.Math.Min(coreTan2 * 0.65, coreArcLen * 0.2 * cScale2);
            kStep1 = kStep * cScale2;
            kStep2 = kStep * cScale1;
        }

        Vec3 tb0 = pc1;
        Vec3 tb5 = pc2;
        Vec3 tb1 = pc1 + t1 * baseLeg1;
        Vec3 tb4 = pc2 + t2 * baseLeg2;
        Vec3 tb2 = tb1 * 2.0 - tb0 + n1Lift * kStep1;
        Vec3 tb3 = tb4 * 2.0 - tb5 + n2Lift * kStep2;

        Vec3 apex = (0.5 * (pc1 + pc2) + q * wEff) / (1.0 + wEff);
        Vec3 curMid = (tb0 + tb1 * 5.0 + tb2 * 10.0 + tb3 * 10.0 + tb4 * 5.0 + tb5) * (1.0 / 32.0);
        Vec3 delta = (apex - curMid) * 1.6;
        tb2 += delta;
        tb3 += delta;

        // Collect all free interior V-CV indices.
        var freeIndices = new List<int>(vCount);
        Span<int> idxToFree = vCount <= 32 ? stackalloc int[vCount] : new int[vCount];
        idxToFree.Fill(-1);
        for (int j = 0; j < vCount; j++)
        {
            if (!isFixed[j])
            {
                idxToFree[j] = freeIndices.Count;
                freeIndices.Add(j);
            }
        }

        int mFree = freeIndices.Count;
        if (mFree == 0)
            return cvs;

        // Solve free interior V-CVs in P1-relative coordinates via SPD least squares matching A(v)
        // plus light 2nd-difference control-polygon fairing so the polygon stays convex and smooth.
        // Because all fixed CVs and A(v) lie in planarNormal, the affine SPD solution stays strictly planar.
        var ata = new double[mFree, mFree];
        var atb = new double[mFree, 3];

        const int sampleCount = 25;
        double vMinSample = c1 >= 2 ? 0.20 : 0.05;
        double vMaxSample = c2 >= 2 ? 0.80 : 0.95;
        double sampleWeight = 1.0 / sampleCount;

        int vStride = vDeg + 1;
        Span<double> basis = vStride <= 32 ? stackalloc double[vStride] : new double[vStride];

        for (int s = 0; s < sampleCount; s++)
        {
            double v = vMinSample + (vMaxSample - vMinSample) * s / (sampleCount - 1);
            Vec3 targetRel = EvaluateDegree5BezierPoint(tb0, tb1, tb2, tb3, tb4, tb5, v) - p1;

            int span = BSplineBasis.FindSpan(vCount, vDeg, vKnots, v);
            BSplineBasis.EvaluateBasisDerivativesInto(span, v, vDeg, vKnots, 0, basis);
            int jStart = span - vDeg;

            Vec3 rhs = targetRel;
            for (int r = 0; r <= vDeg; r++)
            {
                int j = jStart + r;
                if (isFixed[j])
                    rhs -= (cvs[j] - p1) * basis[r];
            }

            for (int ra = 0; ra <= vDeg; ra++)
            {
                int ja = jStart + ra;
                int row = idxToFree[ja];
                if (row < 0) continue;

                double wNa = sampleWeight * basis[ra];
                atb[row, 0] += wNa * rhs.X;
                atb[row, 1] += wNa * rhs.Y;
                atb[row, 2] += wNa * rhs.Z;

                for (int rb = 0; rb <= vDeg; rb++)
                {
                    int jb = jStart + rb;
                    int col = idxToFree[jb];
                    if (col >= 0)
                        ata[row, col] += wNa * basis[rb];
                }
            }
        }

        // Light 2nd-difference control-polygon fairing (D2 = [1, -2, 1]).
        const double fairWeight = 4e-3;
        Span<int> d2Idx = stackalloc int[3];
        Span<double> d2Coeff = stackalloc double[3] { 1.0, -2.0, 1.0 };

        for (int j = 1; j < vCount - 1; j++)
        {
            d2Idx[0] = j - 1;
            d2Idx[1] = j;
            d2Idx[2] = j + 1;

            Vec3 fixedRhs = Vec3.Zero;
            for (int t = 0; t < 3; t++)
            {
                int idx = d2Idx[t];
                if (isFixed[idx])
                    fixedRhs -= (cvs[idx] - p1) * d2Coeff[t];
            }

            for (int ta = 0; ta < 3; ta++)
            {
                int row = idxToFree[d2Idx[ta]];
                if (row < 0) continue;

                double wCa = fairWeight * d2Coeff[ta];
                atb[row, 0] += wCa * fixedRhs.X;
                atb[row, 1] += wCa * fixedRhs.Y;
                atb[row, 2] += wCa * fixedRhs.Z;

                for (int tb = 0; tb < 3; tb++)
                {
                    int col = idxToFree[d2Idx[tb]];
                    if (col >= 0)
                        ata[row, col] += wCa * d2Coeff[tb];
                }
            }
        }

        for (int r = 0; r < mFree; r++)
            ata[r, r] += 1e-12;

        double[,] solved = DenseLinearSolver.SolveMultiRhs(ata, atb);
        for (int k = 0; k < mFree; k++)
        {
            int j = freeIndices[k];
            cvs[j] = p1 + new Vec3(solved[k, 0], solved[k, 1], solved[k, 2]);
        }

        return cvs;
    }

    private static Vec3 EvaluateDegree5BezierPoint(
        Vec3 b0, Vec3 b1, Vec3 b2, Vec3 b3, Vec3 b4, Vec3 b5,
        double t)
    {
        double u = 1.0 - t;
        double u2 = u * u;
        double u3 = u2 * u;
        double u4 = u3 * u;
        double u5 = u4 * u;
        double t2 = t * t;
        double t3 = t2 * t;
        double t4 = t3 * t;
        double t5 = t4 * t;

        return b0 * u5
            + b1 * (5.0 * u4 * t)
            + b2 * (10.0 * u3 * t2)
            + b3 * (10.0 * u2 * t3)
            + b4 * (5.0 * u * t4)
            + b5 * t5;
    }

    private static double EvaluateBSplineCurveRadiusAt(Vec3[] cvs, int degree, double[] knots, double t)
    {
        var curve = new BSplineCurveData
        {
            Degree = degree,
            Knots = knots,
            ControlPoints = cvs,
            Weights = null
        };
        BSplineBasis.EvaluateCurve(curve, t, out _, out var d1, out var d2, out _);
        double speedSq = d1.LengthSquared;
        if (speedSq <= 1e-14)
            return double.PositiveInfinity;

        double kappa = Vec3.Cross(d1, d2).Length / (speedSq * System.Math.Sqrt(speedSq));
        return kappa > 1e-12 ? 1.0 / kappa : double.PositiveInfinity;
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
        out double minRadiusU,
        out double minRadiusV,
        out Vec3 minRadiusPoint,
        out Vec3 minRadiusNormal)
    {
        if (patches.Count == 1)
            return MeasureMinimumSectionRadius(patches[0], out minRadiusU, out minRadiusV, out minRadiusPoint, out minRadiusNormal);

        double globalMin = double.PositiveInfinity;
        minRadiusU = 0.5;
        minRadiusV = 0.5;
        minRadiusPoint = Vec3.Zero;
        minRadiusNormal = Vec3.ZAxis;
        int count = patches.Count;

        for (int k = 0; k < count; k++)
        {
            double patchMin = MeasureMinimumSectionRadius(
                patches[k], out double localU, out double localV, out Vec3 pt, out Vec3 nrm);
            if (patchMin < globalMin)
            {
                globalMin = patchMin;
                minRadiusU = (k + localU) / count;
                minRadiusV = localV;
                minRadiusPoint = pt;
                minRadiusNormal = nrm;
            }
        }

        return globalMin;
    }

    private static BSplineSurfaceData BuildClosedBlendSurfaceForKnots(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        EdgeSample[] s1Samples,
        EdgeSample[] s2Samples,
        BlendParameters blendParams,
        double[] uKnots,
        int uDeg,
        int vDeg,
        int vSpans,
        int c1,
        int c2)
    {
        // Densify parent contact samples inside any narrow adaptive knot span (< 3 samples/span)
        // using smooth periodic cubic Catmull-Rom interpolation so both FitClosedC2Curve and
        // ReMatchSideContinuity remain strictly overdetermined and well-conditioned at any span depth.
        BuildSpanSafeClosedSamples(s1Samples, s2Samples, uKnots, uDeg, out EdgeSample[] denseS1, out EdgeSample[] denseS2);
        var denseSide1 = new EdgeBoundaryInput { Samples = denseS1 };
        var denseSide2 = new EdgeBoundaryInput { Samples = denseS2 };

        var openResDense = SingleSpanBlendSolver.SolveWithCustomUKnots(denseSide1, denseSide2, blendParams, uKnots, uDeg, vDeg, vSpans);
        var openSurfDense = openResDense.Surface;
        int uCount = uKnots.Length - uDeg - 1;
        int vCount = openSurfDense.VCount;
        var newCps = new Vec3[uCount, vCount];

        int sn = denseS1.Length;
        var sampleU = new double[sn];
        var s1Pos = new Vec3[sn];
        var s2Pos = new Vec3[sn];
        for (int i = 0; i < sn; i++)
        {
            sampleU[i] = denseS1[i].NormalizedU;
            s1Pos[i] = denseS1[i].Position;
            s2Pos[i] = denseS2[i].Position;
        }
        Vec3 s1Seam = (s1Pos[0] + s1Pos[sn - 1]) * 0.5;
        s1Pos[0] = s1Seam; s1Pos[sn - 1] = s1Seam;
        Vec3 s2Seam = (s2Pos[0] + s2Pos[sn - 1]) * 0.5;
        s2Pos[0] = s2Seam; s2Pos[sn - 1] = s2Seam;

        Vec3[] row0 = BSplineBasis.FitClosedC2Curve(sampleU, s1Pos, uDeg, uKnots);
        Vec3[] rowLast = BSplineBasis.FitClosedC2Curve(sampleU, s2Pos, uDeg, uKnots);
        for (int i = 0; i < uCount; i++)
        {
            newCps[i, 0] = row0[i];
            newCps[i, vCount - 1] = rowLast[i];
        }

        // Fit interior rows 1..vCount-2 from the open blend surface sampled at dense span-safe parameters,
        // then re-match exact G1/G2/G3 continuity on the exact closed knot vector.
        var rowPts = new Vec3[sn];
        var origRow = new Vec3[openSurfDense.UCount];
        for (int j = 1; j < vCount - 1; j++)
        {
            for (int i = 0; i < openSurfDense.UCount; i++)
                origRow[i] = openSurfDense.ControlPoints[i, j];

            var rowCurve = new BSplineCurveData
            {
                Degree = openSurfDense.UDegree,
                Knots = openSurfDense.UKnots,
                ControlPoints = origRow,
                Weights = null
            };
            double uMin = openSurfDense.UKnots[openSurfDense.UDegree];
            double uMax = openSurfDense.UKnots[openSurfDense.UCount];
            for (int s = 0; s < sn; s++)
            {
                double uEval = uMin + sampleU[s] * (uMax - uMin);
                BSplineBasis.EvaluateCurve(rowCurve, uEval, out rowPts[s], out _, out _, out _);
            }

            Vec3 seamAvg = (rowPts[0] + rowPts[sn - 1]) * 0.5;
            rowPts[0] = seamAvg;
            rowPts[sn - 1] = seamAvg;

            Vec3[] closedRow = BSplineBasis.FitClosedC2Curve(sampleU, rowPts, uDeg, uKnots);
            for (int i = 0; i < uCount; i++)
                newCps[i, j] = closedRow[i];
        }

        // Re-match G1/G2/G3 continuity directly against dense span-safe parent samples on the exact closed knot vector,
        // then re-enforce exact periodic C2 seam closure on the adjusted rows.
        BSplineBasis.EvaluateStartDerivativeCoefficients(
            vCount, openSurfDense.VDegree, openSurfDense.VKnots,
            out double b11, out double b21, out double b22,
            out double b31, out double b32, out double b33);

        if (c1 >= 1)
        {
            SingleSpanBlendSolver.ReMatchSideContinuity(
                newCps, denseSide1, uDeg, uKnots,
                isSide2: false, c1, b11, b21, b22, b31, b32, b33,
                normalFairingWeight: 0.0, startPlaneNormal: null, endPlaneNormal: null);
            for (int r = 1; r <= System.Math.Min(c1, vCount - 2); r++)
                EnforceClosedRowC2(newCps, r, uDeg, uKnots);
        }
        if (c2 >= 1)
        {
            SingleSpanBlendSolver.ReMatchSideContinuity(
                newCps, denseSide2, uDeg, uKnots,
                isSide2: true, c2, b11, b21, b22, b31, b32, b33,
                normalFairingWeight: 0.0, startPlaneNormal: null, endPlaneNormal: null);
            for (int r = 1; r <= System.Math.Min(c2, vCount - 2); r++)
                EnforceClosedRowC2(newCps, vCount - 1 - r, uDeg, uKnots);
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = openSurfDense.VDegree,
            UKnots = (double[])uKnots.Clone(),
            VKnots = (double[])openSurfDense.VKnots.Clone(),
            ControlPoints = newCps,
            Weights = null
        };
    }

    private static void BuildSpanSafeClosedSamples(
        EdgeSample[] s1,
        EdgeSample[] s2,
        double[] uKnots,
        int uDeg,
        out EdgeSample[] denseS1,
        out EdgeSample[] denseS2)
    {
        int uCount = uKnots.Length - uDeg - 1;
        var evalU = new List<double>(s1.Length + uCount * 4);
        for (int i = 0; i < s1.Length; i++)
            evalU.Add(s1[i].NormalizedU);

        // Ensure every knot span [k_i, k_{i+1}] has at least 4 well-spaced interior evaluation parameters.
        for (int i = uDeg; i < uCount; i++)
        {
            double a = uKnots[i];
            double b = uKnots[i + 1];
            double w = b - a;
            if (w <= 1e-9)
                continue;
            evalU.Add(a + 0.20 * w);
            evalU.Add(a + 0.40 * w);
            evalU.Add(a + 0.60 * w);
            evalU.Add(a + 0.80 * w);
        }

        evalU.Sort();
        var uniqueU = new List<double>(evalU.Count);
        foreach (double u in evalU)
        {
            double uc = System.Math.Clamp(u, 0.0, 1.0);
            if (uniqueU.Count == 0 || uc - uniqueU[^1] > 1e-7)
                uniqueU.Add(uc);
        }
        if (uniqueU[^1] < 1.0 - 1e-7)
            uniqueU.Add(1.0);
        else
            uniqueU[^1] = 1.0;

        denseS1 = new EdgeSample[uniqueU.Count];
        denseS2 = new EdgeSample[uniqueU.Count];
        for (int i = 0; i < uniqueU.Count; i++)
        {
            double u = uniqueU[i];
            denseS1[i] = EvaluateHermiteEdgeSample(s1, u);
            denseS2[i] = EvaluateHermiteEdgeSample(s2, u);
        }
    }

    private static EdgeSample EvaluatePeriodicCatmullRomEdgeSample(EdgeSample[] samples, double u)
    {
        int n = samples.Length;
        int period = n - 1;
        if (period <= 1)
            return samples[0] with { NormalizedU = u };

        double uc = System.Math.Clamp(u, 0.0, 1.0);
        int hi = 1;
        while (hi < n - 1 && samples[hi].NormalizedU < uc)
            hi++;
        int lo = hi - 1;
        double denom = System.Math.Max(samples[hi].NormalizedU - samples[lo].NormalizedU, 1e-9);
        double t = System.Math.Clamp((uc - samples[lo].NormalizedU) / denom, 0.0, 1.0);

        if (t <= 1e-7)
            return samples[lo] with { NormalizedU = uc };
        if (t >= 1.0 - 1e-7)
            return samples[hi] with { NormalizedU = uc };

        int i0 = (lo - 1 + period) % period;
        int i1 = lo % period;
        int i2 = hi % period;
        int i3 = (hi + 1) % period;

        static Vec3 CatmullRom(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, double s)
        {
            double s2 = s * s;
            double s3 = s2 * s;
            return 0.5 * (
                (2.0 * p1) +
                (-p0 + p2) * s +
                (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * s2 +
                (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * s3);
        }

        var a = samples[lo];
        var b = samples[hi];
        Vec3 pos = CatmullRom(samples[i0].Position, samples[i1].Position, samples[i2].Position, samples[i3].Position, t);
        Vec3 eTan = CatmullRom(samples[i0].EdgeTangent, samples[i1].EdgeTangent, samples[i2].EdgeTangent, samples[i3].EdgeTangent, t)
            .UnitizeOrDefault(Vec3.Lerp(a.EdgeTangent, b.EdgeTangent, t).UnitizeOrDefault(a.EdgeTangent));
        Vec3 cTan = CatmullRom(samples[i0].CrossTangent, samples[i1].CrossTangent, samples[i2].CrossTangent, samples[i3].CrossTangent, t)
            .UnitizeOrDefault(Vec3.Lerp(a.CrossTangent, b.CrossTangent, t).UnitizeOrDefault(a.CrossTangent));
        Vec3 nrm = CatmullRom(samples[i0].SurfaceNormal, samples[i1].SurfaceNormal, samples[i2].SurfaceNormal, samples[i3].SurfaceNormal, t)
            .UnitizeOrDefault(Vec3.Lerp(a.SurfaceNormal, b.SurfaceNormal, t).UnitizeOrDefault(a.SurfaceNormal));

        return new EdgeSample(
            NormalizedU: uc,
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

    /// <summary>
    /// Error-driven adaptive non-uniform knot refinement for smooth closed loops:
    /// starts from coarse knots (aligned with parent face seams when present) and bisects only the
    /// knot spans exceeding G0/G1/G2 tolerance, concentrating spans in sharp S-bends while keeping
    /// smooth regions sparse (matching Alias adaptive Bezier/NURBS topology).
    /// </summary>
    private static BSplineSurfaceData FitClosedAdaptiveSurface(
        Func<double[], BSplineSurfaceData> buildForKnots,
        EdgeSample[] side1Samples,
        EdgeSample[] side2Samples,
        int c1,
        int c2,
        int uDeg,
        IReadOnlyList<double>? seedBreaks,
        double positionTolerance,
        out BoundaryContinuityMetrics side1Metrics,
        out BoundaryContinuityMetrics side2Metrics)
    {
        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        int sampleCount = side1Samples.Length;
        int maxSpans = System.Math.Clamp((sampleCount * 3) / 4 - uDeg, 16, 72);

        // Seed interior breaks: include parent seam breaks (when well-separated) and ensure no initial span exceeds 1/10.
        var breaks = new List<double> { 0.0, 1.0 };
        if (seedBreaks is not null)
        {
            foreach (double b in seedBreaks)
            {
                if (b > 0.02 && b < 0.98)
                    breaks.Add(b);
            }
        }
        breaks.Sort();

        var clean = new List<double> { 0.0 };
        for (int i = 1; i < breaks.Count - 1; i++)
        {
            if (breaks[i] - clean[^1] >= 0.02 && 1.0 - breaks[i] >= 0.02)
                clean.Add(breaks[i]);
        }
        clean.Add(1.0);

        var initial = new List<double> { 0.0 };
        for (int i = 0; i < clean.Count - 1; i++)
        {
            double a = clean[i];
            double b = clean[i + 1];
            double w = b - a;
            int sub = System.Math.Max(1, (int)System.Math.Ceiling(w / 0.10));
            for (int k = 1; k <= sub; k++)
                initial.Add(a + w * k / sub);
        }
        breaks = BalanceSeamBoundarySpans(initial);

        static List<double> BalanceSeamBoundarySpans(List<double> brk)
        {
            // Keep the first and last span widths within 2x of each other so C2 seam elimination
            // at u = 0/1 stays well-conditioned even when a sharp S-bend touches u = 0.
            var res = new List<double>(brk);
            for (int guard = 0; guard < 3 && res.Count >= 3; guard++)
            {
                double wFirst = res[1] - res[0];
                double wLast = res[^1] - res[^2];
                if (wLast > wFirst * 2.0 && wLast >= 0.008)
                {
                    res.Insert(res.Count - 1, res[^1] - System.Math.Min(wFirst * 1.5, wLast * 0.5));
                }
                else if (wFirst > wLast * 2.0 && wFirst >= 0.008)
                {
                    res.Insert(1, res[0] + System.Math.Min(wLast * 1.5, wFirst * 0.5));
                }
                else
                {
                    break;
                }
            }
            return res;
        }

        static double[] BuildClampedKnotsFromBreaks(int deg, List<double> brk)
        {
            int interior = System.Math.Max(0, brk.Count - 2);
            var knots = new double[2 * (deg + 1) + interior];
            for (int i = 0; i <= deg; i++) knots[i] = 0.0;
            for (int i = 0; i < interior; i++) knots[deg + 1 + i] = brk[i + 1];
            for (int i = 0; i <= deg; i++) knots[deg + 1 + interior + i] = 1.0;
            return knots;
        }

        // Smooth composite objective so refinement never stalls when G2 hits 1.0 while G0/G1 are rapidly dropping.
        double ComputeCompositeObjective(BoundaryContinuityMetrics m1, BoundaryContinuityMetrics m2)
        {
            double g0 = System.Math.Max(m1.MaxPositionError, m2.MaxPositionError) / g0Tol;
            double g1 = (c1 >= 1 || c2 >= 1)
                ? System.Math.Max(c1 >= 1 ? m1.MaxTangentAngleDeg : 0.0, c2 >= 1 ? m2.MaxTangentAngleDeg : 0.0) / 0.1
                : 0.0;
            double g2 = (c1 >= 2 || c2 >= 2)
                ? System.Math.Max(
                    c1 >= 2 && m1.MaxCurvatureAbsoluteError > 1e-4 ? m1.MaxCurvatureAliasError : 0.0,
                    c2 >= 2 && m2.MaxCurvatureAbsoluteError > 1e-4 ? m2.MaxCurvatureAliasError : 0.0) / 0.05
                : 0.0;
            return g0 + 0.5 * g1 + 0.25 * g2;
        }

        BSplineSurfaceData bestSurf = buildForKnots(BuildClampedKnotsFromBreaks(uDeg, breaks));
        var (bestM1, bestM2) = ContinuityAnalyzer.Analyze(bestSurf, side1Samples, side2Samples);
        double bestMaxScore = ComputeG0G1G2Score(bestM1, bestM2, c1, c2, g0Tol);
        double bestObj = ComputeCompositeObjective(bestM1, bestM2);

        BSplineSurfaceData currentSurf = bestSurf;
        var currentBreaks = breaks;

        const int maxRounds = 6;
        for (int round = 0; round < maxRounds && bestMaxScore > 1.0; round++)
        {
            int curSpans = currentBreaks.Count - 1;
            if (curSpans >= maxSpans)
                break;

            var intervalMaxRatio = new double[curSpans];
            var intervalSampleCount = new int[curSpans];

            void AccumulateSide(EdgeSample[] samples, double vParam, double vSign, int cOrder)
            {
                for (int s = 0; s < samples.Length; s++)
                {
                    var sample = samples[s];
                    double u = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
                    int iv = 0;
                    while (iv < curSpans - 1 && currentBreaks[iv + 1] < u)
                        iv++;
                    intervalSampleCount[iv]++;

                    BSplineBasis.EvaluateSurfaceRational(
                        currentSurf, u, vParam,
                        out var p, out var su, out var sv, out _, out _, out var svv);

                    double ratio = Vec3.Distance(p, sample.Position) / g0Tol;
                    if (sample.HasSurface && cOrder >= 1)
                    {
                        Vec3 dep = sv * vSign;
                        if (dep.TryUnitize(out var uDep))
                        {
                            double sinA = System.Math.Clamp(System.Math.Abs(Vec3.Dot(uDep, sample.SurfaceNormal)), 0.0, 1.0);
                            double tanDeg = System.Math.Asin(sinA) * (180.0 / System.Math.PI);
                            if (Vec3.Dot(uDep, sample.CrossTangent) < 0.0) tanDeg = 180.0 - tanDeg;
                            Vec3 bn = Vec3.Cross(su, sv);
                            if (bn.TryUnitize(out var ubn))
                            {
                                if (Vec3.Dot(ubn, sample.SurfaceNormal) < 0.0 && Vec3.Dot(uDep, sample.CrossTangent) >= 0.0)
                                    ubn = -ubn;
                                tanDeg = System.Math.Max(tanDeg, Vec3.AngleDegrees(ubn, sample.SurfaceNormal));
                            }
                            ratio = System.Math.Max(ratio, tanDeg / 0.1);
                        }

                        if (cOrder >= 2 && sv.LengthSquared > 1e-12 &&
                            dep.ProjectOntoPlane(sample.SurfaceNormal).TryUnitize(out var tanDir))
                        {
                            double bk = Vec3.Dot(svv, sample.SurfaceNormal) / sv.LengthSquared;
                            double pk = sample.NormalCurvatureAlong(tanDir);
                            double absE = System.Math.Abs(bk - pk);
                            double sumM = System.Math.Abs(bk) + System.Math.Abs(pk);
                            if (absE > 1e-4 && sumM > 1e-6)
                                ratio = System.Math.Max(ratio, System.Math.Clamp(absE / sumM, 0.0, 1.0) / 0.05);
                        }
                    }

                    if (ratio > intervalMaxRatio[iv])
                        intervalMaxRatio[iv] = ratio;
                }
            }

            AccumulateSide(side1Samples, 0.0, +1.0, c1);
            AccumulateSide(side2Samples, 1.0, -1.0, c2);

            var toSplit = new List<(int Idx, double Ratio)>();
            for (int iv = 0; iv < curSpans; iv++)
            {
                double w = currentBreaks[iv + 1] - currentBreaks[iv];
                if (intervalMaxRatio[iv] > 1.0 && w >= 0.004)
                    toSplit.Add((iv, intervalMaxRatio[iv]));
            }

            if (toSplit.Count == 0)
                break;

            toSplit.Sort((a, b) => b.Ratio.CompareTo(a.Ratio));
            int budget = maxSpans - curSpans;
            var splitSet = new HashSet<int>();
            for (int i = 0; i < System.Math.Min(toSplit.Count, budget); i++)
                splitSet.Add(toSplit[i].Idx);

            var nextBreaks = new List<double>(currentBreaks.Count + splitSet.Count);
            for (int iv = 0; iv < curSpans; iv++)
            {
                nextBreaks.Add(currentBreaks[iv]);
                if (splitSet.Contains(iv))
                    nextBreaks.Add(0.5 * (currentBreaks[iv] + currentBreaks[iv + 1]));
            }
            nextBreaks.Add(1.0);
            nextBreaks = BalanceSeamBoundarySpans(nextBreaks);
            if (nextBreaks.Count - 1 > maxSpans + 4)
                break;

            var candSurf = buildForKnots(BuildClampedKnotsFromBreaks(uDeg, nextBreaks));
            var (cm1, cm2) = ContinuityAnalyzer.Analyze(candSurf, side1Samples, side2Samples);
            double candMaxScore = ComputeG0G1G2Score(cm1, cm2, c1, c2, g0Tol);
            double candObj = ComputeCompositeObjective(cm1, cm2);

            currentSurf = candSurf;
            currentBreaks = nextBreaks;

            if (candObj < bestObj)
            {
                bestSurf = candSurf;
                bestM1 = cm1;
                bestM2 = cm2;
                bestMaxScore = candMaxScore;
                bestObj = candObj;
            }
            else if (candObj > bestObj * 1.5 && round >= 2)
            {
                break;
            }
        }

        side1Metrics = bestM1;
        side2Metrics = bestM2;
        return bestSurf;
    }

    private static void EnforceClosedRowC2(Vec3[,] cps, int rowIdx, int uDeg, double[] uKnots)
    {
        int uCount = cps.GetLength(0);
        if (uCount < 6 || uDeg < 2)
            return;

        BSplineBasis.EvaluateStartDerivativeCoefficients(uCount, uDeg, uKnots, out double s11, out double s21, out double s22);
        BSplineBasis.EvaluateEndDerivativeCoefficients(uCount, uDeg, uKnots, out double e11, out double e21, out double e22);

        Vec3 seam = (cps[0, rowIdx] + cps[uCount - 1, rowIdx]) * 0.5;
        cps[0, rowIdx] = seam;
        cps[uCount - 1, rowIdx] = seam;

        if (System.Math.Abs(s11) > 1e-12 && System.Math.Abs(e11) > 1e-12)
        {
            Vec3 d1Start = (cps[1, rowIdx] - seam) * s11;
            Vec3 d1End = (seam - cps[uCount - 2, rowIdx]) * e11;
            Vec3 d1Avg = (d1Start + d1End) * 0.5;
            cps[1, rowIdx] = seam + d1Avg / s11;
            cps[uCount - 2, rowIdx] = seam - d1Avg / e11;

            if (System.Math.Abs(s22) > 1e-12 && System.Math.Abs(e22) > 1e-12)
            {
                Vec3 c2Start = (cps[1, rowIdx] - seam) * s21 + (cps[2, rowIdx] - seam) * s22;
                Vec3 c2End = (cps[uCount - 2, rowIdx] - seam) * e21 + (cps[uCount - 3, rowIdx] - seam) * e22;
                Vec3 c2Avg = (c2Start + c2End) * 0.5;
                cps[2, rowIdx] = seam + (c2Avg - (cps[1, rowIdx] - seam) * s21) / s22;
                cps[uCount - 3, rowIdx] = seam + (c2Avg - (cps[uCount - 2, rowIdx] - seam) * e21) / e22;
            }
        }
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
            PatchSide1Metrics = source.PatchSide1Metrics,
            PatchSide2Metrics = source.PatchSide2Metrics,
            MeasuredMinRadius = source.MeasuredMinRadius,
            MeasuredMinRadiusU = source.MeasuredMinRadiusU,
            MeasuredMinRadiusV = source.MeasuredMinRadiusV,
            MeasuredMinRadiusPoint = source.MeasuredMinRadiusPoint,
            MeasuredMinRadiusNormal = source.MeasuredMinRadiusNormal,
            MeasuredCenterRadius = source.MeasuredCenterRadius,
            IsClosedLoop = source.IsClosedLoop,
            EffectiveFormFactor = effectiveFormFactor,
            CenterRadiusAchieved = source.CenterRadiusAchieved,
            ReachableMinCenterRadius = source.ReachableMinCenterRadius,
            ReachableMaxCenterRadius = source.ReachableMaxCenterRadius,
            MinRadiusAdjusted = adjusted,
            MinRadiusAchieved = achieved
        };
    }

    /// <summary>
    /// Solves Radius + Specify = Both (simultaneous Tangent Offset contact rails + target Center Radius)
    /// for G1 Tangent, G2 Curvature, G2 Curvature/Arc, and G3 Curvature by bisecting Form Factor
    /// over its safe monotone range to match <see cref="FilletParameters.CenterRadius"/>.
    /// </summary>
    private static FilletSolveResult SolveBothSpecify(
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        bool isClosedLoop)
    {
        double targetCenterR = System.Math.Max(parameters.CenterRadius, MinPositiveSize);
        bool isG2Arc = parameters.SectionType == FilletSectionType.G2CurvatureArc;
        double ffMin = isG2Arc ? 0.02 : 0.10;
        double ffMax = isG2Arc ? 8.00 : 2.00;
        int midIdx = stations.Count / 2;

        double EvalAtFF(double ff) => EstimateCenterRadius(stations, parameters with { FormFactor = ff }, midIdx);

        double rAtMin = EvalAtFF(ffMin);
        double rAtMax = EvalAtFF(ffMax);
        double reachMin = System.Math.Min(rAtMin, rAtMax);
        double reachMax = System.Math.Max(rAtMin, rAtMax);
        bool increasing = rAtMax >= rAtMin;

        double solvedFF;
        bool achieved;

        if (!double.IsFinite(rAtMin) || !double.IsFinite(rAtMax))
        {
            solvedFF = System.Math.Clamp(parameters.FormFactor, 0.1, 2.0);
            achieved = false;
        }
        else if (targetCenterR <= reachMin)
        {
            solvedFF = increasing ? ffMin : ffMax;
            achieved = System.Math.Abs(reachMin - targetCenterR) <= System.Math.Max(1e-3, targetCenterR * 0.01);
        }
        else if (targetCenterR >= reachMax)
        {
            solvedFF = increasing ? ffMax : ffMin;
            achieved = System.Math.Abs(reachMax - targetCenterR) <= System.Math.Max(1e-3, targetCenterR * 0.01);
        }
        else
        {
            double lo = ffMin;
            double hi = ffMax;
            for (int iter = 0; iter < 22 && (hi - lo) > 1e-4; iter++)
            {
                double mid = 0.5 * (lo + hi);
                double rMid = EvalAtFF(mid);
                if (!double.IsFinite(rMid))
                    break;

                if (System.Math.Abs(rMid - targetCenterR) <= System.Math.Max(1e-4, targetCenterR * 2e-4))
                {
                    lo = hi = mid;
                    break;
                }

                bool goHigher = increasing ? (rMid < targetCenterR) : (rMid > targetCenterR);
                if (goHigher)
                    lo = mid;
                else
                    hi = mid;
            }
            solvedFF = 0.5 * (lo + hi);
            achieved = true;
        }

        var solved = SolveForFormFactor(
            stations, parameters, solvedFF, mergedStations, perPatchInputs, positionTolerance,
            side1AdjStart, side1AdjEnd, side2AdjStart, side2AdjEnd, isClosedLoop);

        double measuredCenterR = solved.MeasuredCenterRadius > 0.0 && double.IsFinite(solved.MeasuredCenterRadius)
            ? solved.MeasuredCenterRadius
            : MeasureSectionCenterRadiusAcrossPatches(solved.PatchSurfaces ?? new[] { solved.Surface });

        return new FilletSolveResult
        {
            Surface = solved.Surface,
            PatchSurfaces = solved.PatchSurfaces,
            EffectiveUDegree = solved.EffectiveUDegree,
            EffectiveUSpans = solved.EffectiveUSpans,
            EffectiveVDegree = solved.EffectiveVDegree,
            EffectiveVSpans = solved.EffectiveVSpans,
            Side1Metrics = solved.Side1Metrics,
            Side2Metrics = solved.Side2Metrics,
            InterPatchMetrics = solved.InterPatchMetrics,
            PatchSide1Metrics = solved.PatchSide1Metrics,
            PatchSide2Metrics = solved.PatchSide2Metrics,
            MeasuredMinRadius = solved.MeasuredMinRadius,
            MeasuredMinRadiusU = solved.MeasuredMinRadiusU,
            MeasuredMinRadiusV = solved.MeasuredMinRadiusV,
            MeasuredMinRadiusPoint = solved.MeasuredMinRadiusPoint,
            MeasuredMinRadiusNormal = solved.MeasuredMinRadiusNormal,
            MeasuredCenterRadius = measuredCenterR,
            IsClosedLoop = solved.IsClosedLoop,
            EffectiveFormFactor = solvedFF,
            CenterRadiusAchieved = achieved,
            ReachableMinCenterRadius = reachMin,
            ReachableMaxCenterRadius = reachMax,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static double MeasureSectionCenterRadiusAcrossPatches(IReadOnlyList<BSplineSurfaceData> patches)
    {
        if (patches.Count == 0)
            return double.PositiveInfinity;

        var midPatch = patches[patches.Count / 2];
        double uMin = midPatch.UKnots[midPatch.UDegree];
        double uMax = midPatch.UKnots[midPatch.UCount];
        double uMid = 0.5 * (uMin + uMax);
        double vMid = ResolveSectionCenterV(midPatch);
        return EvaluateSectionRadiusAt(midPatch, uMid, vMid);
    }

    private static double ResolveSectionCenterV(BSplineSurfaceData surface)
    {
        double vMin = surface.VKnots[surface.VDegree];
        double vMax = surface.VKnots[surface.VCount];

        // For 3-span triple-knot G2 Curvature/Arc VKnots = [0x(p+1), v1x(m), v2x(m), 1x(p+1)],
        // evaluate at the midpoint of the middle circular-arc span [v1, v2].
        if (surface.VSpans == 3)
        {
            var breaks = new List<double>(2);
            for (int i = surface.VDegree + 1; i < surface.VCount; i++)
            {
                double k = surface.VKnots[i];
                if (k > vMin + 1e-9 && k < vMax - 1e-9 &&
                    (breaks.Count == 0 || System.Math.Abs(k - breaks[^1]) > 1e-9))
                {
                    breaks.Add(k);
                }
            }
            if (breaks.Count == 2)
                return 0.5 * (breaks[0] + breaks[1]);
        }

        return 0.5 * (vMin + vMax);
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
                double aliasErr = (sumMag > 1e-6 && (absErr > 1e-4 || sumMag > 1e-3))
                    ? System.Math.Clamp(absErr / sumMag, 0.0, 1.0)
                    : 0.0;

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

    private readonly record struct FilletPriorityScore(double G0Ratio, double G1Ratio, double G2Ratio)
    {
        public bool PassesAll => G0Ratio <= 1.0 && G1Ratio <= 1.0 && G2Ratio <= 1.0;

        public bool IsStrictlyBetterThan(FilletPriorityScore other)
        {
            // Strict lexicographic priority: G0 -> G1 -> G2.
            if (G0Ratio > 1.0 || other.G0Ratio > 1.0)
            {
                if (G0Ratio <= 1.0 && other.G0Ratio > 1.0) return true;
                if (other.G0Ratio <= 1.0 && G0Ratio > 1.0) return false;
                return G0Ratio < other.G0Ratio * 0.995;
            }
            if (G1Ratio > 1.0 || other.G1Ratio > 1.0)
            {
                if (G1Ratio <= 1.0 && other.G1Ratio > 1.0) return true;
                if (other.G1Ratio <= 1.0 && G1Ratio > 1.0) return false;
                return G1Ratio < other.G1Ratio * 0.995;
            }
            if (G2Ratio > 1.0 || other.G2Ratio > 1.0)
            {
                if (G2Ratio <= 1.0 && other.G2Ratio > 1.0) return true;
                if (other.G2Ratio <= 1.0 && G2Ratio > 1.0) return false;
                return G2Ratio < other.G2Ratio * 0.995;
            }
            return (G0Ratio + 0.5 * G1Ratio + 0.25 * G2Ratio)
                 < (other.G0Ratio + 0.5 * other.G1Ratio + 0.25 * other.G2Ratio);
        }
    }

    private static FilletPriorityScore EvaluateFilletPriorityScore(
        BoundaryContinuityMetrics m1,
        BoundaryContinuityMetrics m2,
        int c1,
        int c2,
        double positionTolerance)
    {
        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        double g0 = System.Math.Max(m1.MaxPositionError, m2.MaxPositionError) / g0Tol;
        double g1 = 0.0;
        if (c1 >= 1) g1 = System.Math.Max(g1, m1.MaxTangentAngleDeg / 0.1);
        if (c2 >= 1) g1 = System.Math.Max(g1, m2.MaxTangentAngleDeg / 0.1);
        double g2 = 0.0;
        if (c1 >= 2 && m1.MaxCurvatureAbsoluteError > 3e-4) g2 = System.Math.Max(g2, m1.MaxCurvatureAliasError / 0.05);
        if (c2 >= 2 && m2.MaxCurvatureAbsoluteError > 3e-4) g2 = System.Math.Max(g2, m2.MaxCurvatureAliasError / 0.05);
        return new FilletPriorityScore(g0, g1, g2);
    }

    /// <summary>
    /// Minimal-patch tolerance-driven subdivision engine (priority: G0 -> G1 -> G2).
    /// When a single surface cannot satisfy target continuity tolerances, recursively splits ONLY the
    /// single worst-violating region at its exact hotspot into independent locally-adapted patches
    /// coupled seamlessly across interior (and wrap-around) seams, stopping as soon as tolerances pass.
    /// </summary>
    private static FilletSolveResult? TryRefineWithMinimalPatches(
        FilletSolveResult baseResult,
        FilletPriorityScore baseScore,
        IReadOnlyList<FilletRailStation> stations,
        FilletParameters parameters,
        double effectiveFormFactor,
        IReadOnlyList<MultiPatchStation>? mergedStations,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        bool isClosedLoop,
        int c1,
        int c2)
    {
        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        int maxPatches = isClosedLoop ? 16 : 8;
        double minPatchWidth = 0.012;

        // Collect true parent seam breaks (when available) as a candidate seed partition.
        var parentSeamBreaks = new List<double> { 0.0, 1.0 };
        if (mergedStations is { Count: > 2 })
        {
            for (int k = 1; k < mergedStations.Count - 1; k++)
            {
                double b = 0.5 * (mergedStations[k].U1 + mergedStations[k].U2);
                if (b >= minPatchWidth && b <= 1.0 - minPatchWidth)
                    parentSeamBreaks.Add(b);
            }
            parentSeamBreaks.Sort();
            var dedup = new List<double> { 0.0 };
            for (int i = 1; i < parentSeamBreaks.Count - 1; i++)
            {
                if (parentSeamBreaks[i] - dedup[^1] >= minPatchWidth && 1.0 - parentSeamBreaks[i] >= minPatchWidth)
                    dedup.Add(parentSeamBreaks[i]);
            }
            dedup.Add(1.0);
            parentSeamBreaks = dedup;
        }

        bool preferParentSeamsFirst = parameters.OutputType == BlendOutputType.MultipleSurfaces && parentSeamBreaks.Count > 2;
        var primarySeedBreaks = preferParentSeamsFirst ? parentSeamBreaks : new List<double> { 0.0, 1.0 };
        var fallbackSeedBreaks = preferParentSeamsFirst
            ? new List<double> { 0.0, 1.0 }
            : (parentSeamBreaks.Count > 2 ? parentSeamBreaks : null);

        // Convert original stations into EdgeSample arrays once for exact per-patch truth evaluation.
        int nGlobal = stations.Count;
        var origS1 = new EdgeSample[nGlobal];
        var origS2 = new EdgeSample[nGlobal];
        for (int i = 0; i < nGlobal; i++)
        {
            origS1[i] = stations[i].Side1Sample;
            origS2[i] = stations[i].Side2Sample;
        }

        // Cache raw (pre-coupled) per-interval solves so splitting one patch never re-solves unchanged neighbors.
        var rawPatchCache = new Dictionary<(long, long, bool, bool), (BSplineSurfaceData Surface, EdgeSample[] S1, EdgeSample[] S2)>();

        static BSplineSurfaceData CloneSurface(BSplineSurfaceData src)
        {
            var cps = (Vec3[,])src.ControlPoints.Clone();
            var weights = src.Weights is not null ? (double[,])src.Weights.Clone() : null;
            return new BSplineSurfaceData
            {
                UDegree = src.UDegree,
                VDegree = src.VDegree,
                UKnots = (double[])src.UKnots.Clone(),
                VKnots = (double[])src.VKnots.Clone(),
                ControlPoints = cps,
                Weights = weights
            };
        }

        bool TryEvaluatePartition(
            List<double> partBreaks,
            out List<BSplineSurfaceData> patches,
            out List<BoundaryContinuityMetrics> pm1,
            out List<BoundaryContinuityMetrics> pm2,
            out BoundaryContinuityMetrics worstM1,
            out BoundaryContinuityMetrics worstM2,
            out BoundaryContinuityMetrics? interMetrics,
            out FilletPriorityScore partScore,
            out double[] patchWorstU,
            out FilletPriorityScore[] patchScores,
            out int worstSeamIndex)
        {
            int kCount = partBreaks.Count - 1;
            patches = new List<BSplineSurfaceData>(kCount);
            pm1 = new List<BoundaryContinuityMetrics>(kCount);
            pm2 = new List<BoundaryContinuityMetrics>(kCount);
            patchWorstU = new double[kCount];
            patchScores = new FilletPriorityScore[kCount];
            worstM1 = new BoundaryContinuityMetrics();
            worstM2 = new BoundaryContinuityMetrics();
            interMetrics = null;
            worstSeamIndex = -1;
            partScore = new FilletPriorityScore(double.MaxValue, double.MaxValue, double.MaxValue);

            var patchS1Samples = new List<EdgeSample[]>(kCount);
            var patchS2Samples = new List<EdgeSample[]>(kCount);

            for (int k = 0; k < kCount; k++)
            {
                double u0 = partBreaks[k];
                double u1 = partBreaks[k + 1];
                bool isFirst = !isClosedLoop && k == 0;
                bool isLast = !isClosedLoop && k == kCount - 1;
                var cacheKey = (
                    (long)System.Math.Round(u0 * 1_000_000.0),
                    (long)System.Math.Round(u1 * 1_000_000.0),
                    isFirst,
                    isLast);

                if (!rawPatchCache.TryGetValue(cacheKey, out var cached))
                {
                    int subN = System.Math.Clamp(
                        System.Math.Max(49, (int)System.Math.Ceiling((u1 - u0) * nGlobal * 1.5)),
                        49, 65);
                    var sub = SampleSubRailStations(stations, origS1, origS2, u0, u1, isClosedLoop, subN);

                    var segParams = parameters with
                    {
                        OutputType = BlendOutputType.SingleSurface,
                        BezierSurfaces = false,
                        StartFlow = isFirst ? parameters.StartFlow : EdgeAlignMode.Default,
                        EndFlow = isLast ? parameters.EndFlow : EdgeAlignMode.Default
                    };

                    var segRes = SolveForFormFactorCore(
                        sub, segParams, effectiveFormFactor,
                        mergedStations: null, perPatchInputs: null, positionTolerance: positionTolerance,
                        side1AdjStart: isFirst ? side1AdjStart : null,
                        side1AdjEnd: isLast ? side1AdjEnd : null,
                        side2AdjStart: isFirst ? side2AdjStart : null,
                        side2AdjEnd: isLast ? side2AdjEnd : null,
                        isClosedLoop: false);

                    var s1Arr = new EdgeSample[sub.Length];
                    var s2Arr = new EdgeSample[sub.Length];
                    for (int i = 0; i < sub.Length; i++)
                    {
                        s1Arr[i] = sub[i].Side1Sample;
                        s2Arr[i] = sub[i].Side2Sample;
                    }

                    cached = (segRes.Surface, s1Arr, s2Arr);
                    rawPatchCache[cacheKey] = cached;
                }

                patches.Add(CloneSurface(cached.Surface));
                patchS1Samples.Add(cached.S1);
                patchS2Samples.Add(cached.S2);
            }

            if (kCount > 1)
            {
                CoupleFilletPatchesSeamless(patches, patchS1Samples, patchS2Samples, c1, c2, isClosedLoop);
            }

            for (int k = 0; k < kCount; k++)
            {
                double u0 = partBreaks[k];
                double u1 = partBreaks[k + 1];
                var (m1, m2) = AnalyzeSurfaceRational(patches[k], patchS1Samples[k], patchS2Samples[k]);
                pm1.Add(m1);
                pm2.Add(m2);
                worstM1 = CombineWorstMetrics(worstM1, m1);
                worstM2 = CombineWorstMetrics(worstM2, m2);
                patchScores[k] = EvaluateFilletPriorityScore(m1, m2, c1, c2, positionTolerance);
                patchWorstU[k] = LocatePatchWorstPriorityGlobalU(
                    patches[k], patchS1Samples[k], patchS2Samples[k], u0, u1, c1, c2, g0Tol);
            }

            if (kCount > 1)
            {
                interMetrics = MeasureInterPatchContinuityRational(patches, isClosedLoop, out worstSeamIndex);
            }
            partScore = EvaluateFilletPriorityScore(worstM1, worstM2, c1, c2, positionTolerance);
            return true;
        }

        List<BSplineSurfaceData>? bestPatches = null;
        List<BoundaryContinuityMetrics>? bestPm1 = null;
        List<BoundaryContinuityMetrics>? bestPm2 = null;
        BoundaryContinuityMetrics bestM1 = baseResult.Side1Metrics;
        BoundaryContinuityMetrics bestM2 = baseResult.Side2Metrics;
        BoundaryContinuityMetrics? bestInter = baseResult.InterPatchMetrics;
        FilletPriorityScore bestScore = baseScore;

        bool IsAcceptableSeam(BoundaryContinuityMetrics? im) =>
            im is null ||
            (im.MaxPositionError <= System.Math.Max(g0Tol * 2.0, 0.002) &&
             im.MaxTangentAngleDeg <= 0.50);

        void RunSplitSearch(List<double> initialBreaks)
        {
            List<double> currentBreaks = new(initialBreaks);
            double[] currentWorstU;
            FilletPriorityScore[] currentPatchScores;
            BoundaryContinuityMetrics? currentInter = null;
            int currentWorstSeam = -1;

            if (currentBreaks.Count - 1 > 1)
            {
                TryEvaluatePartition(
                    currentBreaks,
                    out var initPatches, out var initPm1, out var initPm2,
                    out var initM1, out var initM2, out currentInter,
                    out var initScore, out currentWorstU, out currentPatchScores, out currentWorstSeam);

                if (IsAcceptableSeam(currentInter) && initScore.IsStrictlyBetterThan(bestScore))
                {
                    bestPatches = initPatches;
                    bestPm1 = initPm1;
                    bestPm2 = initPm2;
                    bestM1 = initM1;
                    bestM2 = initM2;
                    bestInter = currentInter;
                    bestScore = initScore;
                }
            }
            else
            {
                // Seed worst hotspot on the single baseline surface [0, 1].
                double uHot = LocatePatchWorstPriorityGlobalU(
                    baseResult.Surface, origS1, origS2, 0.0, 1.0, c1, c2, g0Tol);
                currentWorstU = new[] { uHot };
                currentPatchScores = new[] { baseScore };
            }

            int nonImprovingStreak = 0;
            int seamRepairCount = 0;
            int maxNonImproving = isClosedLoop ? 8 : 5;
            while (currentBreaks.Count - 1 < maxPatches && !bestScore.PassesAll)
            {
                int kCount = currentBreaks.Count - 1;
                int kWorst = -1;
                double forcedSplitU = double.NaN;
                bool isSeamRepairStep = false;

                // If an inter-patch seam violates G1 (> 0.50 deg), refine the wider side adjacent to that seam
                // first so seam neighbor CVs tighten and restore smooth G1 inter-patch continuity.
                if (currentInter is not null && currentInter.MaxTangentAngleDeg > 0.50 && currentWorstSeam >= 0 && kCount > 1 && seamRepairCount < 4)
                {
                    int kL = currentWorstSeam % kCount;
                    int kR = (currentWorstSeam + 1) % kCount;
                    double wL = currentBreaks[kL + 1] - currentBreaks[kL];
                    double wR = currentBreaks[kR + 1] - currentBreaks[kR];
                    if (wL >= wR && wL >= minPatchWidth * 2.05)
                    {
                        kWorst = kL;
                        double maxPeel = System.Math.Max(minPatchWidth, wL * 0.45);
                        double peel = System.Math.Clamp(wL * 0.25, minPatchWidth, maxPeel);
                        forcedSplitU = currentBreaks[kL + 1] - peel;
                        isSeamRepairStep = true;
                        seamRepairCount++;
                    }
                    else if (wR >= minPatchWidth * 2.05)
                    {
                        kWorst = kR;
                        double maxPeel = System.Math.Max(minPatchWidth, wR * 0.45);
                        double peel = System.Math.Clamp(wR * 0.25, minPatchWidth, maxPeel);
                        forcedSplitU = currentBreaks[kR] + peel;
                        isSeamRepairStep = true;
                        seamRepairCount++;
                    }
                }

                if (kWorst < 0)
                {
                    FilletPriorityScore worstPatchScore = new(0.0, 0.0, 0.0);
                    for (int k = 0; k < kCount; k++)
                    {
                        double w = currentBreaks[k + 1] - currentBreaks[k];
                        if (w < minPatchWidth * 2.05)
                            continue;
                        var ps = currentPatchScores[k];
                        if (ps.PassesAll)
                            continue;

                        if (kWorst < 0 || worstPatchScore.IsStrictlyBetterThan(ps))
                        {
                            kWorst = k;
                            worstPatchScore = ps;
                        }
                    }
                }

                if (kWorst < 0)
                    break;

                double uA = currentBreaks[kWorst];
                double uB = currentBreaks[kWorst + 1];
                double width = uB - uA;
                double uSplit;

                if (double.IsFinite(forcedSplitU))
                {
                    uSplit = System.Math.Clamp(forcedSplitU, uA + minPatchWidth, uB - minPatchWidth);
                }
                else
                {
                    double uHot = System.Math.Clamp(currentWorstU[kWorst], uA, uB);

                    // Peel off a compact tip patch when the hotspot is clustered near an endpoint (e.g. Extend curl),
                    // otherwise split right at the exact hotspot inside the patch.
                    double maxTip = System.Math.Max(minPatchWidth, width * 0.40);
                    double tipWidth = System.Math.Clamp(System.Math.Max(width * 0.14, minPatchWidth * 1.6), minPatchWidth, maxTip);
                    if (uHot < uA + 0.18 * width)
                    {
                        uSplit = uA + tipWidth;
                    }
                    else if (uHot > uB - 0.18 * width)
                    {
                        uSplit = uB - tipWidth;
                    }
                    else
                    {
                        double lo = uA + System.Math.Max(minPatchWidth, 0.20 * width);
                        double hi = uB - System.Math.Max(minPatchWidth, 0.20 * width);
                        uSplit = lo <= hi ? System.Math.Clamp(uHot, lo, hi) : 0.5 * (uA + uB);
                    }
                }

                var nextBreaks = new List<double>(currentBreaks);
                nextBreaks.Insert(kWorst + 1, uSplit);

                TryEvaluatePartition(
                    nextBreaks,
                    out var candPatches, out var candPm1, out var candPm2,
                    out var candM1, out var candM2, out var candInter,
                    out var candScore, out var candWorstU, out var candPatchScores, out var candWorstSeam);

                currentBreaks = nextBreaks;
                currentWorstU = candWorstU;
                currentPatchScores = candPatchScores;
                currentInter = candInter;
                currentWorstSeam = candWorstSeam;

                if (IsAcceptableSeam(candInter) && candScore.IsStrictlyBetterThan(bestScore))
                {
                    bestPatches = candPatches;
                    bestPm1 = candPm1;
                    bestPm2 = candPm2;
                    bestM1 = candM1;
                    bestM2 = candM2;
                    bestInter = candInter;
                    bestScore = candScore;
                    nonImprovingStreak = 0;
                    seamRepairCount = 0;
                }
                else if (!isSeamRepairStep)
                {
                    nonImprovingStreak++;
                    if (nonImprovingStreak >= maxNonImproving)
                        break;
                }
            }
        }

        RunSplitSearch(primarySeedBreaks);

        // If the primary seed strategy could not reach tight G0 tolerance, also evaluate the complementary seed
        // (parent seams <-> unconstrained [0, 1]) reusing the raw patch cache and keep the strictly better partition.
        if (fallbackSeedBreaks is not null && !bestScore.PassesAll && (bestPatches is null || bestScore.G0Ratio > 2.0))
        {
            RunSplitSearch(fallbackSeedBreaks);
        }

        if (bestPatches is null || bestPatches.Count <= 1)
            return null;

        List<BSplineSurfaceData> finalPatches;
        List<BoundaryContinuityMetrics> finalPm1;
        List<BoundaryContinuityMetrics> finalPm2;

        if (RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces))
        {
            finalPatches = new List<BSplineSurfaceData>(bestPatches.Count * 2);
            finalPm1 = new List<BoundaryContinuityMetrics>(bestPatches.Count * 2);
            finalPm2 = new List<BoundaryContinuityMetrics>(bestPatches.Count * 2);
            for (int k = 0; k < bestPatches.Count; k++)
            {
                var bez = BSplineBasis.DecomposeSurfaceUVToBezier(bestPatches[k]);
                foreach (var bp in bez)
                {
                    finalPatches.Add(bp);
                    finalPm1.Add(bestPm1![k]);
                    finalPm2.Add(bestPm2![k]);
                }
            }
            bestInter = finalPatches.Count > 1 ? MeasureInterPatchContinuityRational(finalPatches, isClosedLoop) : null;
        }
        else
        {
            finalPatches = bestPatches;
            finalPm1 = bestPm1!;
            finalPm2 = bestPm2!;
        }

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(
            finalPatches, out double minRadiusU, out double minRadiusV, out Vec3 minRadiusPt, out Vec3 minRadiusNrm);
        double centerRadius = MeasureSectionCenterRadiusAcrossPatches(finalPatches);
        var primary = finalPatches[0];

        return new FilletSolveResult
        {
            Surface = primary,
            PatchSurfaces = finalPatches,
            EffectiveUDegree = primary.UDegree,
            EffectiveUSpans = primary.USpans,
            EffectiveVDegree = primary.VDegree,
            EffectiveVSpans = primary.VSpans,
            Side1Metrics = bestM1,
            Side2Metrics = bestM2,
            InterPatchMetrics = bestInter,
            PatchSide1Metrics = finalPm1,
            PatchSide2Metrics = finalPm2,
            MeasuredMinRadius = minRadius,
            MeasuredMinRadiusU = minRadiusU,
            MeasuredMinRadiusV = minRadiusV,
            MeasuredMinRadiusPoint = double.IsFinite(minRadius) ? minRadiusPt : null,
            MeasuredMinRadiusNormal = double.IsFinite(minRadius) ? minRadiusNrm : null,
            MeasuredCenterRadius = centerRadius,
            IsClosedLoop = isClosedLoop,
            EffectiveFormFactor = effectiveFormFactor,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static FilletRailStation[] SampleSubRailStations(
        IReadOnlyList<FilletRailStation> globalStations,
        EdgeSample[] globalS1,
        EdgeSample[] globalS2,
        double uStart,
        double uEnd,
        bool isClosedLoop,
        int subCount)
    {
        double span = System.Math.Max(uEnd - uStart, 1e-6);
        int count = System.Math.Max(subCount, 33);
        var result = new FilletRailStation[count];

        // Sample uniformly in localU so every uniform B-spline knot span inside SingleSpanBlendSolver
        // has balanced conditioning, while pulling exact high-resolution geometry from the adaptively
        // densified global rail via chord-length cubic Hermite + SLERP normal interpolation.
        for (int i = 0; i < count; i++)
        {
            double localU = (double)i / (count - 1);
            double globalU = System.Math.Clamp(uStart + localU * span, uStart, uEnd);
            var interp = InterpolateRailStation(globalStations, globalU, localU);
            EdgeSample e1 = EvaluateHermiteEdgeSample(globalS1, globalU) with { NormalizedU = localU };
            EdgeSample e2 = EvaluateHermiteEdgeSample(globalS2, globalU) with { NormalizedU = localU };
            result[i] = interp with
            {
                NormalizedU = localU,
                Side1Sample = e1,
                Side2Sample = e2
            };
        }
        return result;
    }

    /// <summary>
    /// Evaluates a spacing-independent chord-length cubic Hermite EdgeSample at parameter <paramref name="u"/>
    /// using the exact true EdgeTangents at adjacent stations so non-uniformly densified rails never overshoot.
    /// </summary>
    private static EdgeSample EvaluateHermiteEdgeSample(EdgeSample[] samples, double u)
    {
        int n = samples.Length;
        if (n <= 1)
            return samples[0] with { NormalizedU = u };

        double uc = System.Math.Clamp(u, 0.0, 1.0);
        int hi = 1;
        while (hi < n - 1 && samples[hi].NormalizedU < uc)
            hi++;
        int lo = hi - 1;
        double denom = System.Math.Max(samples[hi].NormalizedU - samples[lo].NormalizedU, 1e-9);
        double t = System.Math.Clamp((uc - samples[lo].NormalizedU) / denom, 0.0, 1.0);

        if (t <= 1e-7) return samples[lo] with { NormalizedU = uc };
        if (t >= 1.0 - 1e-7) return samples[hi] with { NormalizedU = uc };

        var a = samples[lo];
        var b = samples[hi];
        double chord = Vec3.Distance(a.Position, b.Position);
        double t2 = t * t;
        double t3 = t2 * t;
        double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        double h10 = t3 - 2.0 * t2 + t;
        double h01 = -2.0 * t3 + 3.0 * t2;
        double h11 = t3 - t2;

        Vec3 tA = a.EdgeTangent.UnitizeOrDefault(Vec3.XAxis);
        Vec3 tB = b.EdgeTangent.UnitizeOrDefault(tA);
        if (Vec3.Dot(tA, b.Position - a.Position) < 0.0) tA = -tA;
        if (Vec3.Dot(tB, b.Position - a.Position) < 0.0) tB = -tB;

        Vec3 pos = a.Position * h00 + tA * (h10 * chord) + b.Position * h01 + tB * (h11 * chord);
        Vec3 dPos = a.Position * (6.0 * t2 - 6.0 * t)
                  + tA * ((3.0 * t2 - 4.0 * t + 1.0) * chord)
                  + b.Position * (-6.0 * t2 + 6.0 * t)
                  + tB * ((3.0 * t2 - 2.0 * t) * chord);

        // Spherical linear interpolation (SLERP) for unit surface normals so midpoints stay accurate on tight arcs.
        Vec3 nA = a.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 nB = b.SurfaceNormal.UnitizeOrDefault(nA);
        if (Vec3.Dot(nA, nB) < 0.0) nB = -nB;
        double cosTheta = System.Math.Clamp(Vec3.Dot(nA, nB), -1.0, 1.0);
        Vec3 nrm;
        if (cosTheta > 0.9999)
        {
            nrm = Vec3.Lerp(nA, nB, t).UnitizeOrDefault(nA);
        }
        else
        {
            double theta = System.Math.Acos(cosTheta);
            double sinTheta = System.Math.Sin(theta);
            nrm = ((nA * System.Math.Sin((1.0 - t) * theta) + nB * System.Math.Sin(t * theta)) / sinTheta)
                .UnitizeOrDefault(nA);
        }

        Vec3 eTan = dPos.ProjectOntoPlane(nrm).UnitizeOrDefault(Vec3.Lerp(a.EdgeTangent, b.EdgeTangent, t).UnitizeOrDefault(a.EdgeTangent));
        Vec3 cTan = Vec3.Lerp(a.CrossTangent, b.CrossTangent, t).ProjectOntoPlane(nrm).UnitizeOrDefault(a.CrossTangent);

        return new EdgeSample(
            NormalizedU: uc,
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

    private static void CoupleFilletPatchesSeamless(
        List<BSplineSurfaceData> patches,
        List<EdgeSample[]> side1Samples,
        List<EdgeSample[]> side2Samples,
        int c1,
        int c2,
        bool isClosedLoop)
    {
        int kCount = patches.Count;
        if (kCount <= 1)
            return;

        int seamCount = isClosedLoop ? kCount : kCount - 1;
        for (int s = 0; s < seamCount; s++)
        {
            int kL = s;
            int kR = (s + 1) % kCount;
            var left = patches[kL];
            var right = patches[kR];
            if (left.VCount != right.VCount || left.UCount < 2 || right.UCount < 2)
                continue;

            int lLast = left.UCount - 1;
            int vCount = left.VCount;
            int lastV = vCount - 1;

            var s1Seam = side1Samples[kR][0];
            var s2Seam = side2Samples[kR][0];

            double uLeftNeighbor = ComputeSingleGreville(lLast - 1, left.UDegree, left.UKnots);
            double uRightNeighbor = ComputeSingleGreville(1, right.UDegree, right.UKnots);

            // Step 1: Exact G0 seam matching (boundary rows locked to true parent contact points;
            // G1/G2 rows locked to exact parent tangent-plane height at the seam).
            for (int j = 0; j < vCount; j++)
            {
                Vec3 seamPt = j == 0
                    ? s1Seam.Position
                    : (j == lastV ? s2Seam.Position : 0.5 * (left.ControlPoints[lLast, j] + right.ControlPoints[0, j]));

                if (j == 1 && c1 >= 1 && s1Seam.HasSurface)
                {
                    Vec3 n1 = s1Seam.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
                    seamPt -= n1 * Vec3.Dot(seamPt - s1Seam.Position, n1);
                }
                else if (j == lastV - 1 && c2 >= 1 && s2Seam.HasSurface)
                {
                    Vec3 n2 = s2Seam.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
                    seamPt -= n2 * Vec3.Dot(seamPt - s2Seam.Position, n2);
                }

                left.ControlPoints[lLast, j] = seamPt;
                right.ControlPoints[0, j] = seamPt;
            }

            // Step 2: Smooth G1 seam alignment across all V-rows while strictly preserving parent normal heights
            // at both the seam and its immediate neighbor CVs (never lifting Row 1 / Row lastV-1 off the parent plane).
            for (int j = 0; j < vCount; j++)
            {
                Vec3 seamPt = left.ControlPoints[lLast, j];
                Vec3 origL = left.ControlPoints[lLast - 1, j];
                Vec3 origR = right.ControlPoints[1, j];
                Vec3 vL = seamPt - origL;
                Vec3 vR = origR - seamPt;
                double lenL = vL.Length;
                double lenR = vR.Length;
                if (lenL <= 1e-6 || lenR <= 1e-6)
                    continue;

                Vec3 avgDir = (vL / lenL + vR / lenR).UnitizeOrDefault(vL / lenL);
                if (j == 0 && s1Seam.HasSurface)
                    avgDir = avgDir.ProjectOntoPlane(s1Seam.SurfaceNormal).UnitizeOrDefault(avgDir);
                else if (j == lastV && s2Seam.HasSurface)
                    avgDir = avgDir.ProjectOntoPlane(s2Seam.SurfaceNormal).UnitizeOrDefault(avgDir);

                Vec3 targetL = seamPt - avgDir * lenL;
                Vec3 targetR = seamPt + avgDir * lenR;

                bool side1Row = c1 >= 1 && j >= 1 && j <= c1;
                bool side2Row = c2 >= 1 && j <= lastV - 1 && j >= lastV - c2;
                if (side1Row)
                {
                    targetL = PreserveNormalHeight(origL, targetL, left.ControlPoints[lLast - 1, 0],
                        SampleNormalNearU(side1Samples[kL], uLeftNeighbor));
                    targetR = PreserveNormalHeight(origR, targetR, right.ControlPoints[1, 0],
                        SampleNormalNearU(side1Samples[kR], uRightNeighbor));
                }
                else if (side2Row)
                {
                    targetL = PreserveNormalHeight(origL, targetL, left.ControlPoints[lLast - 1, lastV],
                        SampleNormalNearU(side2Samples[kL], uLeftNeighbor));
                    targetR = PreserveNormalHeight(origR, targetR, right.ControlPoints[1, lastV],
                        SampleNormalNearU(side2Samples[kR], uRightNeighbor));
                }

                left.ControlPoints[lLast - 1, j] = targetL;
                right.ControlPoints[1, j] = targetR;

                // Keep seam CV strictly collinear with targetL and targetR so inter-patch G1 stays ~0.00°.
                // With adaptively densified rails, uLeftNeighbor and uRightNeighbor lie within ~1-2° of uSeam,
                // so the collinear chord stays within ~0.02° of the parent tangent plane at the seam as well.
                if (side1Row || side2Row)
                {
                    double t = lenL / (lenL + lenR);
                    Vec3 newSeam = targetL + (targetR - targetL) * t;
                    left.ControlPoints[lLast, j] = newSeam;
                    right.ControlPoints[0, j] = newSeam;
                }
            }
        }
    }

    private static double LocatePatchWorstPriorityGlobalU(
        BSplineSurfaceData patch,
        EdgeSample[] s1,
        EdgeSample[] s2,
        double uStart,
        double uEnd,
        int c1,
        int c2,
        double g0Tol)
    {
        double worstG0 = -1.0, uG0 = 0.5;
        double worstG1 = -1.0, uG1 = 0.5;
        double worstG2 = -1.0, uG2 = 0.5;

        double uMin = patch.UKnots[patch.UDegree];
        double uMax = patch.UKnots[patch.UCount];
        double vMin = patch.VKnots[patch.VDegree];
        double vMax = patch.VKnots[patch.VCount];

        void ScanSide(EdgeSample[] samples, double vParam, double vSign, int cOrder)
        {
            for (int i = 0; i < samples.Length; i++)
            {
                var sample = samples[i];
                double localU = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
                double uEval = uMin + localU * (uMax - uMin);
                BSplineBasis.EvaluateSurfaceRational(
                    patch, uEval, vParam,
                    out var p, out var su, out var sv, out _, out _, out var svv);

                double g0Ratio = Vec3.Distance(p, sample.Position) / g0Tol;
                if (g0Ratio > worstG0) { worstG0 = g0Ratio; uG0 = localU; }

                if (sample.HasSurface && cOrder >= 1)
                {
                    Vec3 dep = sv * vSign;
                    if (dep.TryUnitize(out var uDep))
                    {
                        double sinA = System.Math.Clamp(System.Math.Abs(Vec3.Dot(uDep, sample.SurfaceNormal)), 0.0, 1.0);
                        double tanDeg = System.Math.Asin(sinA) * (180.0 / System.Math.PI);
                        if (Vec3.Dot(uDep, sample.CrossTangent) < 0.0) tanDeg = 180.0 - tanDeg;
                        Vec3 bn = Vec3.Cross(su, sv);
                        if (bn.TryUnitize(out var ubn))
                        {
                            if (Vec3.Dot(ubn, sample.SurfaceNormal) < 0.0 && Vec3.Dot(uDep, sample.CrossTangent) >= 0.0)
                                ubn = -ubn;
                            tanDeg = System.Math.Max(tanDeg, Vec3.AngleDegrees(ubn, sample.SurfaceNormal));
                        }
                        double g1Ratio = tanDeg / 0.1;
                        if (g1Ratio > worstG1) { worstG1 = g1Ratio; uG1 = localU; }
                    }

                    if (cOrder >= 2 && sv.LengthSquared > 1e-12 &&
                        dep.ProjectOntoPlane(sample.SurfaceNormal).TryUnitize(out var tanDir))
                    {
                        double bk = Vec3.Dot(svv, sample.SurfaceNormal) / sv.LengthSquared;
                        double pk = sample.NormalCurvatureAlong(tanDir);
                        double absE = System.Math.Abs(bk - pk);
                        double sumM = System.Math.Abs(bk) + System.Math.Abs(pk);
                        if (absE > 1e-4 && sumM > 1e-6)
                        {
                            double g2Ratio = System.Math.Clamp(absE / sumM, 0.0, 1.0) / 0.05;
                            if (g2Ratio > worstG2) { worstG2 = g2Ratio; uG2 = localU; }
                        }
                    }
                }
            }
        }

        ScanSide(s1, vMin, +1.0, c1);
        ScanSide(s2, vMax, -1.0, c2);

        double chosenLocalU = worstG0 > 1.0 ? uG0 : (worstG1 > 1.0 ? uG1 : uG2);
        return uStart + chosenLocalU * (uEnd - uStart);
    }

    private static FilletSolveResult EnsurePerPatchMetrics(
        FilletSolveResult result,
        IReadOnlyList<FilletRailStation> stations)
    {
        if (result.PatchSide1Metrics is not null && result.PatchSide2Metrics is not null)
            return result;

        var patches = result.PatchSurfaces;
        if (patches is null || patches.Count <= 1)
        {
            return new FilletSolveResult
            {
                Surface = result.Surface,
                PatchSurfaces = result.PatchSurfaces,
                EffectiveUDegree = result.EffectiveUDegree,
                EffectiveUSpans = result.EffectiveUSpans,
                EffectiveVDegree = result.EffectiveVDegree,
                EffectiveVSpans = result.EffectiveVSpans,
                Side1Metrics = result.Side1Metrics,
                Side2Metrics = result.Side2Metrics,
                InterPatchMetrics = result.InterPatchMetrics,
                PatchSide1Metrics = new[] { result.Side1Metrics },
                PatchSide2Metrics = new[] { result.Side2Metrics },
                MeasuredMinRadius = result.MeasuredMinRadius,
                MeasuredMinRadiusU = result.MeasuredMinRadiusU,
                MeasuredMinRadiusV = result.MeasuredMinRadiusV,
                MeasuredMinRadiusPoint = result.MeasuredMinRadiusPoint,
                MeasuredMinRadiusNormal = result.MeasuredMinRadiusNormal,
                MeasuredCenterRadius = result.MeasuredCenterRadius,
                IsClosedLoop = result.IsClosedLoop,
                EffectiveFormFactor = result.EffectiveFormFactor,
                CenterRadiusAchieved = result.CenterRadiusAchieved,
                ReachableMinCenterRadius = result.ReachableMinCenterRadius,
                ReachableMaxCenterRadius = result.ReachableMaxCenterRadius,
                MinRadiusAdjusted = result.MinRadiusAdjusted,
                MinRadiusAchieved = result.MinRadiusAchieved
            };
        }

        // Measure per-patch metrics by matching each global rail station to its nearest patch boundary.
        int kCount = patches.Count;
        var pm1 = new List<BoundaryContinuityMetrics>(kCount);
        var pm2 = new List<BoundaryContinuityMetrics>(kCount);
        for (int k = 0; k < kCount; k++)
        {
            double u0 = (double)k / kCount;
            double u1 = (double)(k + 1) / kCount;
            var subS1 = new List<EdgeSample>();
            var subS2 = new List<EdgeSample>();
            for (int i = 0; i < stations.Count; i++)
            {
                double u = stations[i].NormalizedU;
                if (u >= u0 - 1e-6 && u <= u1 + 1e-6)
                {
                    double lu = System.Math.Clamp((u - u0) / System.Math.Max(u1 - u0, 1e-9), 0.0, 1.0);
                    subS1.Add(stations[i].Side1Sample with { NormalizedU = lu });
                    subS2.Add(stations[i].Side2Sample with { NormalizedU = lu });
                }
            }
            if (subS1.Count >= 2)
            {
                var (m1, m2) = AnalyzeSurfaceRational(patches[k], subS1.ToArray(), subS2.ToArray());
                pm1.Add(m1);
                pm2.Add(m2);
            }
            else
            {
                pm1.Add(result.Side1Metrics);
                pm2.Add(result.Side2Metrics);
            }
        }

        return new FilletSolveResult
        {
            Surface = result.Surface,
            PatchSurfaces = result.PatchSurfaces,
            EffectiveUDegree = result.EffectiveUDegree,
            EffectiveUSpans = result.EffectiveUSpans,
            EffectiveVDegree = result.EffectiveVDegree,
            EffectiveVSpans = result.EffectiveVSpans,
            Side1Metrics = result.Side1Metrics,
            Side2Metrics = result.Side2Metrics,
            InterPatchMetrics = result.InterPatchMetrics,
            PatchSide1Metrics = pm1,
            PatchSide2Metrics = pm2,
            MeasuredMinRadius = result.MeasuredMinRadius,
            MeasuredMinRadiusU = result.MeasuredMinRadiusU,
            MeasuredMinRadiusV = result.MeasuredMinRadiusV,
            MeasuredMinRadiusPoint = result.MeasuredMinRadiusPoint,
            MeasuredMinRadiusNormal = result.MeasuredMinRadiusNormal,
            MeasuredCenterRadius = result.MeasuredCenterRadius,
            IsClosedLoop = result.IsClosedLoop,
            EffectiveFormFactor = result.EffectiveFormFactor,
            CenterRadiusAchieved = result.CenterRadiusAchieved,
            ReachableMinCenterRadius = result.ReachableMinCenterRadius,
            ReachableMaxCenterRadius = result.ReachableMaxCenterRadius,
            MinRadiusAdjusted = result.MinRadiusAdjusted,
            MinRadiusAchieved = result.MinRadiusAchieved
        };
    }

    private static FilletSolveResult SolveDiscontinuousSegments(
        IReadOnlyList<FilletRailStation[]> perSegmentStations,
        FilletParameters parameters,
        double positionTolerance,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        bool isClosedLoop)
    {
        var allPatches = new List<BSplineSurfaceData>(perSegmentStations.Count);
        var allPm1 = new List<BoundaryContinuityMetrics>(perSegmentStations.Count);
        var allPm2 = new List<BoundaryContinuityMetrics>(perSegmentStations.Count);
        var worstS1 = new BoundaryContinuityMetrics();
        var worstS2 = new BoundaryContinuityMetrics();
        BoundaryContinuityMetrics? worstInter = null;
        double effectiveFF = parameters.FormFactor;
        bool anyMinRadiusAdjusted = false;
        bool allMinRadiusAchieved = true;
        bool allCenterRadiusAchieved = true;
        double reachMin = 0.0;
        double reachMax = double.PositiveInfinity;

        int segCount = perSegmentStations.Count;
        for (int k = 0; k < segCount; k++)
        {
            var segStations = perSegmentStations[k];
            if (segStations.Length < 2)
                continue;

            var segParams = parameters with
            {
                OutputType = parameters.OutputType,
                StartFlow = (!isClosedLoop && k == 0) ? parameters.StartFlow : EdgeAlignMode.Default,
                EndFlow = (!isClosedLoop && k == segCount - 1) ? parameters.EndFlow : EdgeAlignMode.Default
            };

            var segResult = Solve(
                segStations,
                segParams,
                mergedStations: null,
                perPatchInputs: null,
                positionTolerance: positionTolerance,
                side1AdjStart: (!isClosedLoop && k == 0) ? side1AdjStart : null,
                side1AdjEnd: (!isClosedLoop && k == segCount - 1) ? side1AdjEnd : null,
                side2AdjStart: (!isClosedLoop && k == 0) ? side2AdjStart : null,
                side2AdjEnd: (!isClosedLoop && k == segCount - 1) ? side2AdjEnd : null,
                isClosedLoop: false,
                hasDiscontinuousSeams: false,
                perSegmentStations: null);

            if (segResult.PatchSurfaces is { Count: > 0 })
            {
                allPatches.AddRange(segResult.PatchSurfaces);
                for (int pi = 0; pi < segResult.PatchSurfaces.Count; pi++)
                {
                    allPm1.Add(segResult.PatchSide1Metrics is not null && pi < segResult.PatchSide1Metrics.Count
                        ? segResult.PatchSide1Metrics[pi]
                        : segResult.Side1Metrics);
                    allPm2.Add(segResult.PatchSide2Metrics is not null && pi < segResult.PatchSide2Metrics.Count
                        ? segResult.PatchSide2Metrics[pi]
                        : segResult.Side2Metrics);
                }
            }
            else
            {
                allPatches.Add(segResult.Surface);
                allPm1.Add(segResult.Side1Metrics);
                allPm2.Add(segResult.Side2Metrics);
            }

            worstS1 = CombineWorstMetrics(worstS1, segResult.Side1Metrics);
            worstS2 = CombineWorstMetrics(worstS2, segResult.Side2Metrics);
            if (segResult.InterPatchMetrics is not null)
            {
                worstInter = worstInter is null
                    ? segResult.InterPatchMetrics
                    : CombineWorstMetrics(worstInter, segResult.InterPatchMetrics);
            }

            if (k == 0)
            {
                effectiveFF = segResult.EffectiveFormFactor;
                reachMin = segResult.ReachableMinCenterRadius;
                reachMax = segResult.ReachableMaxCenterRadius;
            }
            anyMinRadiusAdjusted |= segResult.MinRadiusAdjusted;
            allMinRadiusAchieved &= segResult.MinRadiusAchieved;
            allCenterRadiusAchieved &= segResult.CenterRadiusAchieved;
        }

        double minRadius = MeasureMinimumSectionRadiusAcrossPatches(
            allPatches, out double minRadiusU, out double minRadiusV, out Vec3 minRadiusPt, out Vec3 minRadiusNrm);
        double centerRadius = MeasureSectionCenterRadiusAcrossPatches(allPatches);
        var primary = allPatches[0];

        return new FilletSolveResult
        {
            Surface = primary,
            PatchSurfaces = allPatches,
            EffectiveUDegree = primary.UDegree,
            EffectiveUSpans = primary.USpans,
            EffectiveVDegree = primary.VDegree,
            EffectiveVSpans = primary.VSpans,
            Side1Metrics = worstS1,
            Side2Metrics = worstS2,
            InterPatchMetrics = worstInter,
            PatchSide1Metrics = allPm1,
            PatchSide2Metrics = allPm2,
            MeasuredMinRadius = minRadius,
            MeasuredMinRadiusU = minRadiusU,
            MeasuredMinRadiusV = minRadiusV,
            MeasuredMinRadiusPoint = double.IsFinite(minRadius) ? minRadiusPt : null,
            MeasuredMinRadiusNormal = double.IsFinite(minRadius) ? minRadiusNrm : null,
            MeasuredCenterRadius = centerRadius,
            IsClosedLoop = isClosedLoop,
            EffectiveFormFactor = effectiveFF,
            CenterRadiusAchieved = allCenterRadiusAchieved,
            ReachableMinCenterRadius = reachMin,
            ReachableMaxCenterRadius = reachMax,
            MinRadiusAdjusted = anyMinRadiusAdjusted,
            MinRadiusAchieved = allMinRadiusAchieved
        };
    }

    private static BoundaryContinuityMetrics MeasureInterPatchContinuityRational(
        IReadOnlyList<BSplineSurfaceData> patches,
        bool isClosedLoop = false)
        => MeasureInterPatchContinuityRational(patches, isClosedLoop, out _);

    private static BoundaryContinuityMetrics MeasureInterPatchContinuityRational(
        IReadOnlyList<BSplineSurfaceData> patches,
        bool isClosedLoop,
        out int worstTangentSeamIndex)
    {
        double maxPos = 0.0;
        double maxAng = 0.0;
        worstTangentSeamIndex = -1;
        double maxCurvAlias = 0.0;
        double maxCurvRel = 0.0;
        double maxCurvAbs = 0.0;
        Vec3 posPt = Vec3.Zero, angPt = Vec3.Zero, curvPt = Vec3.Zero;

        const int vSamples = 21;
        int seamCount = isClosedLoop && patches.Count > 1 ? patches.Count : patches.Count - 1;
        for (int k = 0; k < seamCount; k++)
        {
            var left = patches[k];
            var right = patches[(k + 1) % patches.Count];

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
                if (ang > maxAng) { maxAng = ang; angPt = pL; worstTangentSeamIndex = k; }

                double lenLSq = suL.LengthSquared;
                double lenRSq = suR.LengthSquared;
                if (lenLSq > 1e-12 && lenRSq > 1e-12)
                {
                    double kL = Vec3.Dot(suuL, nL) / lenLSq;
                    double kR = Vec3.Dot(suuR, nR) / lenRSq;
                    double absE = System.Math.Abs(kL - kR);
                    double sumM = System.Math.Abs(kL) + System.Math.Abs(kR);
                    double aliasE = (sumM > 1e-6 && (absE > 1e-4 || sumM > 1e-3))
                        ? System.Math.Clamp(absE / sumM, 0.0, 1.0)
                        : 0.0;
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
