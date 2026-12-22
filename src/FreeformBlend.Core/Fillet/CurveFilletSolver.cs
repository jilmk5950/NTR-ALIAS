using System;
using System.Collections.Generic;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;

namespace FreeformBlend.Core.Fillet;

/// <summary>
/// Pure-C# Alias 2026.1 Curve Fillet solver producing Class-A non-rational B-Spline / Bezier
/// fillet curves:
/// - G0 Chamfer, G1 Circular degree-5 Bezier, G1 Tangent, G2 Curvature, G2 Curvature/Arc
///   (3-span Both, 2-span Side1/Side2 with exact G1 Tangent opposite side, and 1-span ExplicitControl),
///   and G3 Curvature (Both / Side1 / Side2)
/// - Asymmetric Lead shoulder/hull weighting [0.20, 5.00]
/// - Specify = Both automatic Form Factor inversion across all Form Factor sections
/// - Global minimum radius measurement (extremum parameter, 3D point, outward normal) and
///   Use Minimum Radius automatic Form Factor elevation in Chord mode
/// - ExplicitControl lossless degree elevation up to degree 9
/// </summary>
public static class CurveFilletSolver
{
    private const double MinCircularWeight = 0.05;
    private const double MaxCircularWeight = 0.999999;
    private const double BothModeRelativeTol = 1e-5;
    private const double BothModeInternalTol = 1e-6;
    private const int MinRadiusMaxBisectionIterations = 14;

    // 3-point Gauss-Legendre nodes and weights on [-1, 1] for high-accuracy arc-length quadrature.
    private static readonly double[] Gauss3Nodes = { -0.7745966692414834, 0.0, 0.7745966692414834 };
    private static readonly double[] Gauss3Weights = { 0.5555555555555556, 0.8888888888888888, 0.5555555555555556 };

    /// <summary>
    /// Solves a non-rational B-Spline / Bezier curve fillet between two contact-point constraints.
    /// </summary>
    public static CurveFilletSolveResult Solve(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        CurveFilletParameters parameters,
        Vec3 theoreticalCorner,
        Vec3 filletPlaneNormal)
    {
        ArgumentNullException.ThrowIfNull(side1);
        ArgumentNullException.ThrowIfNull(side2);
        ArgumentNullException.ThrowIfNull(parameters);

        if (!side1.Position.IsFinite)
            throw new ArgumentException("Side 1 position must be finite.", nameof(side1));
        if (!side2.Position.IsFinite)
            throw new ArgumentException("Side 2 position must be finite.", nameof(side2));

        int targetDegree = parameters.EffectiveDegree();
        int targetSpans = parameters.EffectiveSpans();

        // Orient departure constraints toward theoreticalCorner so CurveFlow departs into the corner.
        var oriented1 = OrientConstraintTowardCorner(side1, side2.Position, theoreticalCorner, out Vec3 dep1);
        var oriented2 = OrientConstraintTowardCorner(side2, side1.Position, theoreticalCorner, out Vec3 dep2);

        if (parameters.SectionType == FilletSectionType.G0Chamfer)
        {
            return SolveChamfer(oriented1, oriented2, dep1, dep2, targetDegree);
        }

        if (parameters.SectionType == FilletSectionType.G1Circular)
        {
            return SolveG1Circular(oriented1, oriented2, dep1, dep2, theoreticalCorner, filletPlaneNormal, targetDegree);
        }

        // FormFactor-enabled sections: G1Tangent, G2Curvature, G2CurvatureArc, G3Curvature.
        double requestedFf = SanitizeFormFactor(parameters.FormFactor);
        double lead = SanitizeLead(parameters.Lead);

        if (parameters.IsBothSpecifyActive &&
            double.IsFinite(parameters.CenterRadius) &&
            parameters.CenterRadius > 1e-9)
        {
            double solvedFf = InvertFormFactorForCenterRadius(
                oriented1, oriented2, dep1, dep2,
                parameters, targetDegree, targetSpans, lead,
                theoreticalCorner, filletPlaneNormal,
                parameters.CenterRadius,
                out bool centerAchieved,
                out double reachMinR,
                out double reachMaxR);

            var bothRes = SolveFormFactorSectionOnce(
                oriented1, oriented2, dep1, dep2,
                parameters, targetDegree, targetSpans,
                solvedFf, lead, theoreticalCorner, filletPlaneNormal);

            if (double.IsFinite(bothRes.MeasuredCenterRadius))
            {
                centerAchieved = System.Math.Abs(bothRes.MeasuredCenterRadius - parameters.CenterRadius) <=
                                 BothModeRelativeTol * parameters.CenterRadius;
            }

            return WithBothSpecifyStatus(bothRes, solvedFf, centerAchieved, reachMinR, reachMaxR);
        }

        var initial = SolveFormFactorSectionOnce(
            oriented1, oriented2, dep1, dep2,
            parameters, targetDegree, targetSpans,
            requestedFf, lead, theoreticalCorner, filletPlaneNormal);

        if (!parameters.SupportsMinimumRadius ||
            !parameters.UseMinimumRadius ||
            !double.IsFinite(parameters.MinimumRadius) ||
            parameters.MinimumRadius <= 1e-6)
        {
            return initial;
        }

        if (initial.MeasuredMinRadius >= parameters.MinimumRadius)
        {
            return WithMinRadiusStatus(initial, requestedFf, adjusted: false, achieved: true);
        }

        const double maxFf = CurveFilletParameters.MaxFormFactor;
        if (requestedFf >= maxFf - 1e-6)
        {
            return WithMinRadiusStatus(initial, requestedFf, adjusted: false, achieved: false);
        }

        var highResult = SolveFormFactorSectionOnce(
            oriented1, oriented2, dep1, dep2,
            parameters, targetDegree, targetSpans,
            maxFf, lead, theoreticalCorner, filletPlaneNormal);

        if (highResult.MeasuredMinRadius < parameters.MinimumRadius)
        {
            return highResult.MeasuredMinRadius > initial.MeasuredMinRadius
                ? WithMinRadiusStatus(highResult, maxFf, adjusted: true, achieved: false)
                : WithMinRadiusStatus(initial, requestedFf, adjusted: false, achieved: false);
        }

        double lo = requestedFf;
        double hi = maxFf;
        CurveFilletSolveResult bestPassing = highResult;
        double bestFf = maxFf;

        for (int iter = 0; iter < MinRadiusMaxBisectionIterations && (hi - lo) > 1e-4; iter++)
        {
            double mid = 0.5 * (lo + hi);
            var midResult = SolveFormFactorSectionOnce(
                oriented1, oriented2, dep1, dep2,
                parameters, targetDegree, targetSpans,
                mid, lead, theoreticalCorner, filletPlaneNormal);

            if (midResult.MeasuredMinRadius >= parameters.MinimumRadius)
            {
                hi = mid;
                bestPassing = midResult;
                bestFf = mid;
            }
            else
            {
                lo = mid;
            }
        }

        return WithMinRadiusStatus(bestPassing, bestFf, adjusted: true, achieved: true);
    }

    /// <summary>
    /// Computes the true arc-length midpoint of <paramref name="curve"/> via composite 3-point
    /// Gauss-Legendre quadrature and Newton-Raphson refinement, then evaluates curvature radius 1 / kappa there.
    /// Returns <see cref="double.PositiveInfinity"/> for straight or degenerate curves.
    /// </summary>
    public static double MeasureArcLengthMidpointRadius(BSplineCurveData curve)
    {
        ArgumentNullException.ThrowIfNull(curve);

        double tMid = FindArcLengthMidpointParameter(curve, out double totalLength);
        if (totalLength <= 1e-12)
            return double.PositiveInfinity;

        BSplineBasis.EvaluateCurveRational(curve, tMid, out _, out var d1, out var d2);
        double speedSq = d1.LengthSquared;
        if (speedSq <= 1e-18)
            return double.PositiveInfinity;

        double kappa = Vec3.Cross(d1, d2).Length / (speedSq * System.Math.Sqrt(speedSq));
        return kappa > 1e-12 ? 1.0 / kappa : double.PositiveInfinity;
    }

    /// <summary>
    /// Measures the global minimum radius of curvature across all spans of <paramref name="curve"/>.
    /// Returns <see cref="double.PositiveInfinity"/> for straight or degenerate curves.
    /// </summary>
    public static double MeasureMinimumRadius(BSplineCurveData curve)
        => MeasureMinimumRadius(curve, out _, out _, out _);

    /// <summary>
    /// Measures the global minimum radius of curvature 1 / max(kappa) across all spans of <paramref name="curve"/>,
    /// using dense per-span sampling followed by golden-section extremum refinement.
    /// Outputs normalized parameter <paramref name="minT"/> in [0, 1], 3D point <paramref name="minPt"/>,
    /// and outward curvature-comb unit normal <paramref name="minOutwardNormal"/> (-kappaVec / kappa).
    /// </summary>
    public static double MeasureMinimumRadius(
        BSplineCurveData curve,
        out double minT,
        out Vec3 minPt,
        out Vec3 minOutwardNormal)
    {
        ArgumentNullException.ThrowIfNull(curve);

        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];
        double domain = tMax - tMin;

        if (domain <= 1e-14)
        {
            BSplineBasis.EvaluateCurveRational(curve, tMin, out minPt, out _, out _);
            minT = 0.5;
            minOutwardNormal = Vec3.Zero;
            return double.PositiveInfinity;
        }

        // Collect distinct knot span breakpoints [b_0, b_1, ..., b_m] so every span is sampled cleanly.
        Span<double> breaks = stackalloc double[System.Math.Min(curve.Count - curve.Degree + 2, 64)];
        int breakCount = ExtractSpanBreakpoints(curve, breaks);

        int subPerSpan = breakCount <= 2 ? 64 : 32;
        int totalSamples = (breakCount - 1) * subPerSpan + 1;
        Span<double> tGrid = totalSamples <= 256 ? stackalloc double[totalSamples] : new double[totalSamples];
        Span<double> kGrid = totalSamples <= 256 ? stackalloc double[totalSamples] : new double[totalSamples];

        int writeIdx = 0;
        for (int s = 0; s < breakCount - 1; s++)
        {
            double a = breaks[s];
            double b = breaks[s + 1];
            int countInSpan = (s == breakCount - 2) ? subPerSpan + 1 : subPerSpan;
            for (int j = 0; j < countInSpan; j++)
            {
                double t = a + (b - a) * j / subPerSpan;
                tGrid[writeIdx] = t;
                kGrid[writeIdx] = EvaluateCurvatureAt(curve, t, out _, out _);
                writeIdx++;
            }
        }

        int bestIdx = 0;
        double maxKappa = kGrid[0];
        for (int i = 1; i < writeIdx; i++)
        {
            if (kGrid[i] > maxKappa)
            {
                maxKappa = kGrid[i];
                bestIdx = i;
            }
        }

        if (maxKappa <= 1e-12)
        {
            BSplineBasis.EvaluateCurveRational(curve, tMin + 0.5 * domain, out minPt, out _, out _);
            minT = 0.5;
            minOutwardNormal = Vec3.Zero;
            return double.PositiveInfinity;
        }

        // Refine around the best grid sample (and any competing local peak within 5% of maxKappa)
        // using golden-section maximization within single-span sub-brackets.
        double bestParam = tGrid[bestIdx];
        double bestKappa = maxKappa;

        RefineCurvatureBracket(
            curve,
            tGrid[System.Math.Max(0, bestIdx - 1)],
            tGrid[System.Math.Min(writeIdx - 1, bestIdx + 1)],
            ref bestKappa,
            ref bestParam);

        double threshold = 0.95 * maxKappa;
        for (int i = 1; i < writeIdx - 1; i++)
        {
            if (System.Math.Abs(i - bestIdx) > 1 &&
                kGrid[i] >= threshold &&
                kGrid[i] >= kGrid[i - 1] &&
                kGrid[i] >= kGrid[i + 1])
            {
                RefineCurvatureBracket(curve, tGrid[i - 1], tGrid[i + 1], ref bestKappa, ref bestParam);
            }
        }

        double finalKappa = EvaluateCurvatureAt(curve, bestParam, out minPt, out minOutwardNormal);
        if (finalKappa <= 1e-12)
        {
            minT = 0.5;
            minOutwardNormal = Vec3.Zero;
            return double.PositiveInfinity;
        }

        minT = System.Math.Clamp((bestParam - tMin) / domain, 0.0, 1.0);
        return 1.0 / finalKappa;
    }

    /// <summary>
    /// Samples curvature comb points uniformly in parameter along <paramref name="curve"/>.
    /// Each point's <see cref="FilletCurvatureCombPoint.Normal"/> points outward away from the center
    /// of curvature (opposite the principal normal) with non-negative <see cref="FilletCurvatureCombPoint.Curvature"/>.
    /// </summary>
    public static FilletCurvatureCombPoint[] SampleCurveComb(
        BSplineCurveData curve,
        int sampleCount = 41,
        bool isParentExtension = false)
    {
        ArgumentNullException.ThrowIfNull(curve);

        int count = System.Math.Max(2, sampleCount);
        var samples = new FilletCurvatureCombPoint[count];

        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];
        double span = tMax - tMin;

        for (int i = 0; i < count; i++)
        {
            double frac = (double)i / (count - 1);
            double t = tMin + frac * span;
            double kappa = EvaluateCurvatureAt(curve, t, out var p, out var combNormal);
            samples[i] = new FilletCurvatureCombPoint(p, combNormal, kappa, isParentExtension);
        }

        return samples;
    }

    private static void RefineCurvatureBracket(
        BSplineCurveData curve,
        double lo,
        double hi,
        ref double bestKappa,
        ref double bestParam)
    {
        if (hi - lo <= 1e-14)
            return;

        const double invPhi = 0.6180339887498948482;
        double c = hi - invPhi * (hi - lo);
        double d = lo + invPhi * (hi - lo);
        double kc = EvaluateCurvatureAt(curve, c, out _, out _);
        double kd = EvaluateCurvatureAt(curve, d, out _, out _);

        for (int iter = 0; iter < 24; iter++)
        {
            if (kc >= kd)
            {
                hi = d;
                d = c;
                kd = kc;
                c = hi - invPhi * (hi - lo);
                kc = EvaluateCurvatureAt(curve, c, out _, out _);
            }
            else
            {
                lo = c;
                c = d;
                kc = kd;
                d = lo + invPhi * (hi - lo);
                kd = EvaluateCurvatureAt(curve, d, out _, out _);
            }
        }

        double candT = kc >= kd ? c : d;
        double candK = kc >= kd ? kc : kd;
        if (candK > bestKappa)
        {
            bestKappa = candK;
            bestParam = candT;
        }
    }

    private static double MeasureFilletCenterRadius(
        BSplineCurveData curve,
        FilletSectionType sectionType,
        FilletCurvatureSides curvatureSide)
    {
        if (sectionType == FilletSectionType.G2CurvatureArc && curve.Spans > 1)
        {
            Span<double> breaks = stackalloc double[System.Math.Min(curve.Count - curve.Degree + 2, 16)];
            int breakCount = ExtractSpanBreakpoints(curve, breaks);
            double tArcMid = -1.0;

            if (breakCount == 4)
            {
                // 3-span Both [0, v1, v2, 1]: circular arc core occupies [v1, v2].
                tArcMid = 0.5 * (breaks[1] + breaks[2]);
            }
            else if (breakCount == 3)
            {
                // 2-span Side1 [0, v1, 1] -> arc is [v1, 1]; Side2 [0, v2, 1] -> arc is [0, v2].
                tArcMid = curvatureSide == FilletCurvatureSides.Side1
                    ? 0.5 * (breaks[1] + breaks[2])
                    : 0.5 * (breaks[0] + breaks[1]);
            }

            if (tArcMid >= 0.0)
            {
                double kappa = EvaluateCurvatureAt(curve, tArcMid, out _, out _);
                return kappa > 1e-12 ? 1.0 / kappa : double.PositiveInfinity;
            }
        }

        return MeasureArcLengthMidpointRadius(curve);
    }

    private static double EvaluateCurvatureAt(
        BSplineCurveData curve,
        double t,
        out Vec3 pos,
        out Vec3 outwardNormal)
    {
        BSplineBasis.EvaluateCurveRational(curve, t, out pos, out var d1, out var d2);
        double speedSq = d1.LengthSquared;
        if (speedSq <= 1e-18)
        {
            outwardNormal = Vec3.Zero;
            return 0.0;
        }

        double invSpeed = 1.0 / System.Math.Sqrt(speedSq);
        Vec3 unitT = d1 * invSpeed;
        Vec3 kappaVec = d2.ProjectOntoPlane(unitT) / speedSq;
        double kappa = kappaVec.Length;
        outwardNormal = kappa > 1e-12 ? (-kappaVec / kappa) : Vec3.Zero;
        return kappa;
    }

    private static CurveFilletSolveResult SolveChamfer(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        Vec3 dep1,
        Vec3 dep2,
        int targetDegree)
    {
        var baseCurve = new BSplineCurveData
        {
            Degree = 1,
            Knots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            ControlPoints = new[] { side1.Position, side2.Position }
        };

        var finalCurve = targetDegree > 1
            ? BSplineBasis.ElevateSingleSpanCurveDegree(baseCurve, targetDegree)
            : baseCurve;

        var analysisParams = new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow
        };

        var metrics = CurveContinuityAnalyzer.Analyze(finalCurve, side1, side2, analysisParams);

        return new CurveFilletSolveResult
        {
            Curve = finalCurve,
            EffectiveDegree = finalCurve.Degree,
            EffectiveSpans = 1,
            Metrics = metrics,
            Side1DepartureTangent = dep1,
            Side2DepartureTangent = dep2,
            EffectiveFormFactor = 1.0,
            MeasuredCenterRadius = double.PositiveInfinity,
            CenterRadiusAchieved = true,
            ReachableMinCenterRadius = double.PositiveInfinity,
            ReachableMaxCenterRadius = double.PositiveInfinity,
            MeasuredMinRadius = double.PositiveInfinity,
            MeasuredMinRadiusT = 0.5,
            MeasuredMinRadiusPoint = null,
            MeasuredMinRadiusNormal = null,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    /// <summary>
    /// Constructs a Class-A degree-5 non-rational single-span Bezier circular arc matching exact 3D G0
    /// endpoints and exact 3D G1 tangents while approximating the circular arc in the fillet plane
    /// to better than 1e-5 * R radial error (elevated losslessly if ExplicitControl requests degree &gt; 5).
    /// </summary>
    private static CurveFilletSolveResult SolveG1Circular(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        Vec3 t1,
        Vec3 t2,
        Vec3 theoreticalCorner,
        Vec3 filletPlaneNormal,
        int targetDegree)
    {
        Vec3 p1 = side1.Position;
        Vec3 p2 = side2.Position;
        Vec3 d = p2 - p1;
        double chord3D = d.Length;

        Vec3[] cvs;
        if (chord3D <= 1e-9)
        {
            cvs = new[] { p1, p1, p1, p1, p1, p1 };
        }
        else
        {
            Vec3 nPlane = ResolveFilletPlaneNormal(p1, p2, t1, t2, filletPlaneNormal);

            // Turning angle and quadratic weight computed in the fillet plane.
            Vec3 t1Proj = t1.ProjectOntoPlane(nPlane).UnitizeOrDefault(t1);
            Vec3 t2Proj = t2.ProjectOntoPlane(nPlane).UnitizeOrDefault(t2);
            double cosTheta = System.Math.Clamp(Vec3.Dot(t1Proj, -t2Proj), -1.0, 1.0);
            double theta = System.Math.Clamp(System.Math.Acos(cosTheta), 1e-4, System.Math.PI - 1e-4);
            double w1 = System.Math.Clamp(
                System.Math.Sqrt(System.Math.Max(0.0, 0.5 * (1.0 + cosTheta))),
                MinCircularWeight,
                MaxCircularWeight);

            // Closest-point intersection Q along 3D tangent rays (p1 + a*t1, p2 + b*t2).
            double e = Vec3.Dot(t1, t2);
            double denom = 1.0 - e * e;
            Vec3 q;
            if (denom > 1e-8)
            {
                double dt1 = Vec3.Dot(d, t1);
                double dt2 = Vec3.Dot(d, t2);
                double a = (dt1 - e * dt2) / denom;
                double b = (e * dt1 - dt2) / denom;
                if (a > 1e-8 && b > 1e-8 && a < chord3D * 50.0 && b < chord3D * 50.0)
                    q = 0.5 * ((p1 + t1 * a) + (p2 + t2 * b));
                else
                    q = theoreticalCorner.IsFinite ? theoreticalCorner : 0.5 * (p1 + p2);
            }
            else
            {
                q = theoreticalCorner.IsFinite ? theoreticalCorner : 0.5 * (p1 + p2);
            }

            // Inward curvature normals perpendicular to exact 3D tangents and aligned with the fillet plane.
            Vec3 n1Proj = Vec3.Cross(nPlane, t1Proj).UnitizeOrDefault(d.ProjectOntoPlane(t1).UnitizeOrDefault(Vec3.ZAxis));
            if (Vec3.Dot(n1Proj, d) < 0.0)
                n1Proj = -n1Proj;
            Vec3 n1 = n1Proj.ProjectOntoPlane(t1).UnitizeOrDefault(d.ProjectOntoPlane(t1).UnitizeOrDefault(n1Proj));

            Vec3 n2Proj = Vec3.Cross(nPlane, t2Proj).UnitizeOrDefault((-d).ProjectOntoPlane(t2).UnitizeOrDefault(Vec3.ZAxis));
            if (Vec3.Dot(n2Proj, -d) < 0.0)
                n2Proj = -n2Proj;
            Vec3 n2 = n2Proj.ProjectOntoPlane(t2).UnitizeOrDefault((-d).ProjectOntoPlane(t2).UnitizeOrDefault(n2Proj));

            double effR = chord3D / System.Math.Max(2.0 * System.Math.Sin(0.5 * theta), 1e-4);
            double arcLen = effR * theta;

            Vec3 b0 = p1;
            Vec3 b5 = p2;
            Vec3 b1 = p1 + t1 * (arcLen * 0.2);
            Vec3 b4 = p2 + t2 * (arcLen * 0.2);

            double kStep = (arcLen * arcLen) / System.Math.Max(20.0 * effR, 1e-6);
            Vec3 b2 = b1 * 2.0 - b0 + n1 * kStep;
            Vec3 b3 = b4 * 2.0 - b5 + n2 * kStep;

            Vec3 apex = (0.5 * (p1 + p2) + q * w1) / (1.0 + w1);
            Vec3 curMid = (b0 + b1 * 5.0 + b2 * 10.0 + b3 * 10.0 + b4 * 5.0 + b5) * (1.0 / 32.0);
            Vec3 delta = (apex - curMid) * 1.6;
            b2 += delta;
            b3 += delta;

            cvs = new[] { b0, b1, b2, b3, b4, b5 };
        }

        var baseCurve = new BSplineCurveData
        {
            Degree = 5,
            Knots = BSplineBasis.CreateClampedUniformKnots(5, 1),
            ControlPoints = cvs,
            Weights = null
        };

        var finalCurve = targetDegree > 5
            ? BSplineBasis.ElevateSingleSpanCurveDegree(baseCurve, targetDegree)
            : baseCurve;

        var analysisParams = new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G1,
            Side2Continuity = ContinuityOrder.G1,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow
        };

        var metrics = CurveContinuityAnalyzer.Analyze(finalCurve, side1, side2, analysisParams);
        double measuredCenterR = MeasureArcLengthMidpointRadius(finalCurve);
        double minR = MeasureMinimumRadius(finalCurve, out double minT, out Vec3 minPt, out Vec3 minNorm);
        bool hasMinPt = double.IsFinite(minR);

        return new CurveFilletSolveResult
        {
            Curve = finalCurve,
            EffectiveDegree = finalCurve.Degree,
            EffectiveSpans = finalCurve.Spans,
            Metrics = metrics,
            Side1DepartureTangent = t1,
            Side2DepartureTangent = t2,
            EffectiveFormFactor = 1.0,
            MeasuredCenterRadius = measuredCenterR,
            CenterRadiusAchieved = true,
            ReachableMinCenterRadius = measuredCenterR,
            ReachableMaxCenterRadius = measuredCenterR,
            MeasuredMinRadius = minR,
            MeasuredMinRadiusT = minT,
            MeasuredMinRadiusPoint = hasMinPt ? minPt : null,
            MeasuredMinRadiusNormal = hasMinPt ? minNorm : null,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static CurveFilletSolveResult SolveFormFactorSectionOnce(
        CurveEndpointConstraint oriented1,
        CurveEndpointConstraint oriented2,
        Vec3 dep1,
        Vec3 dep2,
        CurveFilletParameters parameters,
        int targetDegree,
        int targetSpans,
        double effectiveFf,
        double lead,
        Vec3 theoreticalCorner,
        Vec3 filletPlaneNormal)
    {
        var (c1, c2) = parameters.ResolveSideContinuities();

        BSplineCurveData finalCurve;
        CurveContinuityMetrics metrics;
        Vec3 outDep1 = dep1;
        Vec3 outDep2 = dep2;

        if (parameters.SectionType == FilletSectionType.G2CurvatureArc)
        {
            finalCurve = BuildG2CurvatureArcCurve(
                oriented1, oriented2, dep1, dep2,
                (int)c1, (int)c2, targetDegree, targetSpans,
                effectiveFf, lead, theoreticalCorner, filletPlaneNormal);

            var analysisParams = BuildBlendParameters(c1, c2, effectiveFf, lead);
            metrics = CurveContinuityAnalyzer.Analyze(finalCurve, oriented1, oriented2, analysisParams);
        }
        else
        {
            var blendParams = BuildBlendParameters(c1, c2, effectiveFf, lead);
            var blendResult = CurveBlendSolver.Solve(oriented1, oriented2, blendParams);

            finalCurve = blendResult.Curve;
            if (targetDegree > finalCurve.Degree)
            {
                finalCurve = BSplineBasis.ElevateSingleSpanCurveDegree(finalCurve, targetDegree);
            }

            metrics = targetDegree > blendResult.Curve.Degree
                ? CurveContinuityAnalyzer.Analyze(finalCurve, oriented1, oriented2, blendParams)
                : blendResult.Metrics;
            outDep1 = blendResult.Side1DepartureTangent;
            outDep2 = blendResult.Side2DepartureTangent;
        }

        double measuredCenterR = MeasureFilletCenterRadius(finalCurve, parameters.SectionType, parameters.CurvatureSide);
        double minR = MeasureMinimumRadius(finalCurve, out double minT, out Vec3 minPt, out Vec3 minNorm);
        bool hasMinPt = double.IsFinite(minR);

        return new CurveFilletSolveResult
        {
            Curve = finalCurve,
            EffectiveDegree = finalCurve.Degree,
            EffectiveSpans = finalCurve.Spans,
            Metrics = metrics,
            Side1DepartureTangent = outDep1,
            Side2DepartureTangent = outDep2,
            EffectiveFormFactor = effectiveFf,
            MeasuredCenterRadius = measuredCenterR,
            CenterRadiusAchieved = true,
            ReachableMinCenterRadius = measuredCenterR,
            ReachableMaxCenterRadius = measuredCenterR,
            MeasuredMinRadius = minR,
            MeasuredMinRadiusT = minT,
            MeasuredMinRadiusPoint = hasMinPt ? minPt : null,
            MeasuredMinRadiusNormal = hasMinPt ? minNorm : null,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };
    }

    private static BSplineCurveData BuildFormFactorCurveOnly(
        CurveEndpointConstraint oriented1,
        CurveEndpointConstraint oriented2,
        Vec3 dep1,
        Vec3 dep2,
        CurveFilletParameters parameters,
        int targetDegree,
        int targetSpans,
        double effectiveFf,
        double lead,
        Vec3 theoreticalCorner,
        Vec3 filletPlaneNormal)
    {
        var (c1, c2) = parameters.ResolveSideContinuities();
        if (parameters.SectionType == FilletSectionType.G2CurvatureArc)
        {
            return BuildG2CurvatureArcCurve(
                oriented1, oriented2, dep1, dep2,
                (int)c1, (int)c2, targetDegree, targetSpans,
                effectiveFf, lead, theoreticalCorner, filletPlaneNormal);
        }

        var blendParams = BuildBlendParameters(c1, c2, effectiveFf, lead);
        var blendResult = CurveBlendSolver.Solve(oriented1, oriented2, blendParams);
        return targetDegree > blendResult.Curve.Degree
            ? BSplineBasis.ElevateSingleSpanCurveDegree(blendResult.Curve, targetDegree)
            : blendResult.Curve;
    }

    /// <summary>
    /// Constructs a pure non-rational G2 Curvature/Arc curve:
    /// - Multi-span (EffectiveSpans &gt; 1): 3-span degree-5 (12 CVs) for Both, or 2-span degree-5 (9 CVs)
    ///   for Side1/Side2 with exact 3D G1 Tangent continuity on the non-curvature side and exact 3D G2
    ///   shoulder(s) decoupled from the degree-5 circular arc core (elevated losslessly when targetDegree &gt; 5).
    /// - Single-span (EffectiveSpans == 1): single-span non-rational Bezier (degree 7..9 for Both, 6..9 for Side1/Side2)
    ///   matching exact 3D boundary constraints and SPD least-squares fitting the circular-arc core.
    /// </summary>
    private static BSplineCurveData BuildG2CurvatureArcCurve(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        Vec3 t1Unit,
        Vec3 t2Unit,
        int c1,
        int c2,
        int targetDegree,
        int targetSpans,
        double formFactor,
        double lead,
        Vec3 theoreticalCorner,
        Vec3 filletPlaneNormal)
    {
        Vec3 p1 = side1.Position;
        Vec3 p2 = side2.Position;
        Vec3 d = p2 - p1;
        double chord = d.Length;

        if (chord <= 1e-9)
        {
            var degCvs = new Vec3[targetDegree + 1];
            Array.Fill(degCvs, p1);
            return new BSplineCurveData
            {
                Degree = targetDegree,
                Knots = BSplineBasis.CreateClampedUniformKnots(targetDegree, 1),
                ControlPoints = degCvs,
                Weights = null
            };
        }

        BuildCurveSectionFrame(
            p1, p2, t1Unit, t2Unit, filletPlaneNormal,
            out Vec3 ex, out Vec3 ey, out Vec3 ez,
            out double t1x, out double t1y, out double t1z,
            out double t2x, out double t2y, out double t2z);

        Vec3 curv1 = SanitizeVec(side1.CurveCurvature).ProjectOntoPlane(t1Unit);
        Vec3 curv2 = SanitizeVec(side2.CurveCurvature).ProjectOntoPlane(t2Unit);

        Vec3 n1Inward3D = ex * (-t1y) + ey * t1x;
        Vec3 n2Inward3D = ex * t2y + ey * (-t2x);
        double kappa1 = Vec3.Dot(curv1, n1Inward3D);
        double kappa2 = Vec3.Dot(curv2, n2Inward3D);

        if (targetSpans <= 1)
        {
            return BuildSingleSpanG2CurvatureArcCurve(
                p1, p2, t1Unit, t2Unit, curv1, curv2, n1Inward3D, n2Inward3D,
                c1, c2, targetDegree, formFactor, lead, theoreticalCorner);
        }

        var sol = SolveCurveG2Arc2DGeometry(
            chord, t1x, t1y, t2x, t2y, kappa1, kappa2,
            c1, c2, formFactor, lead,
            out double s1G1Slack, out double s2G1Slack);

        if (!sol.Valid)
        {
            int fallbackDeg = System.Math.Max(targetDegree, c1 >= 2 && c2 >= 2 ? 7 : 6);
            return BuildSingleSpanG2CurvatureArcCurve(
                p1, p2, t1Unit, t2Unit, curv1, curv2, n1Inward3D, n2Inward3D,
                c1, c2, fallbackDeg, formFactor, lead, theoreticalCorner);
        }

        const int baseDeg = 5;
        bool hasS1 = c1 >= 2;
        bool hasS2 = c2 >= 2;

        double[] knots;
        int cvCount;
        int arcStartCtrl;
        double vArcStart;
        double vArcEnd;

        if (hasS1 && hasS2)
        {
            double l0 = System.Math.Max(sol.ClothLen1, 1e-6);
            double l1 = System.Math.Max(sol.ArcLen, 1e-6);
            double l2 = System.Math.Max(sol.ClothLen2, 1e-6);
            double sum = l0 + l1 + l2;
            double w0 = System.Math.Clamp(l0 / sum, 0.12, 0.42);
            double w2 = System.Math.Clamp(l2 / sum, 0.12, 0.42);
            double w1 = System.Math.Max(0.16, 1.0 - w0 - w2);
            double renorm = w0 + w1 + w2;
            w0 /= renorm;
            w1 /= renorm;

            double v1 = w0;
            double v2 = w0 + w1;
            cvCount = 12;
            arcStartCtrl = 3;
            vArcStart = v1;
            vArcEnd = v2;
            knots = new[]
            {
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                v1, v1, v1,
                v2, v2, v2,
                1.0, 1.0, 1.0, 1.0, 1.0, 1.0
            };
        }
        else if (hasS1)
        {
            double l0 = System.Math.Max(sol.ClothLen1, 1e-6);
            double l1 = System.Math.Max(sol.ArcLen + s2G1Slack, 1e-6);
            double v1 = System.Math.Clamp(l0 / (l0 + l1), 0.15, 0.55);
            cvCount = 9;
            arcStartCtrl = 3;
            vArcStart = v1;
            vArcEnd = 1.0;
            knots = new[]
            {
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                v1, v1, v1,
                1.0, 1.0, 1.0, 1.0, 1.0, 1.0
            };
        }
        else
        {
            double l1 = System.Math.Max(sol.ArcLen + s1G1Slack, 1e-6);
            double l2 = System.Math.Max(sol.ClothLen2, 1e-6);
            double v2 = 1.0 - System.Math.Clamp(l2 / (l1 + l2), 0.15, 0.55);
            cvCount = 9;
            arcStartCtrl = 0;
            vArcStart = 0.0;
            vArcEnd = v2;
            knots = new[]
            {
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                v2, v2, v2,
                1.0, 1.0, 1.0, 1.0, 1.0, 1.0
            };
        }

        double[,] bezierToBSpline = FilletSectionSolver.BuildArcSpanBezierToBSplineMatrix(
            cvCount, baseDeg, knots, arcStartCtrl, vArcStart, vArcEnd);
        BSplineBasis.EvaluateStartDerivativeCoefficients(
            cvCount, baseDeg, knots, out double b11Side1, out _, out double b22Side1);
        BSplineBasis.EvaluateEndDerivativeCoefficients(
            cvCount, baseDeg, knots, out double b11Side2, out _, out double b22Side2);

        // Smooth cubic Hermite out-of-plane Z lift when 3D input tangents tilt out of (ex, ey).
        double totalArcApprox = System.Math.Max(sol.ClothLen1 + sol.ArcLen + sol.ClothLen2 + s1G1Slack + s2G1Slack, chord);
        bool hasOutOfPlane = System.Math.Abs(t1z) + System.Math.Abs(t2z) > 1e-7;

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

        double rArc = sol.ArcRadius;
        FilletSectionSolver.SolveOptimalDegree5CircularArcParams(sol.ArcAngle, out double lambdaOpt, out double muOpt);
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

        double sStart = vArcStart;
        double sSpan = vArcEnd - vArcStart;
        Span<Vec3> arcBezier = stackalloc Vec3[6];
        arcBezier[0] = Lift2D(m0x, m0y, sStart);
        arcBezier[1] = Lift2D(m1x, m1y, sStart + 0.2 * sSpan);
        arcBezier[2] = Lift2D(m2x, m2y, sStart + 0.4 * sSpan);
        arcBezier[3] = Lift2D(m3x, m3y, sStart + 0.6 * sSpan);
        arcBezier[4] = Lift2D(m4x, m4y, sStart + 0.8 * sSpan);
        arcBezier[5] = Lift2D(m5x, m5y, sStart + sSpan);

        // When one side is G1 Tangent (2-span Side1 or Side2), extend the circular arc Bezier endpoint
        // directly to the 3D contact point along the exact 3D departure tangent with zero tangent acceleration.
        double armG1Side1 = leg1 + 0.5 * s1G1Slack;
        double armG1Side2 = leg1 + 0.5 * s2G1Slack;
        if (!hasS1)
        {
            arcBezier[0] = p1;
            arcBezier[1] = p1 + t1Unit * armG1Side1;
        }
        if (!hasS2)
        {
            arcBezier[5] = p2;
            arcBezier[4] = p2 + t2Unit * armG1Side2;
        }

        var cvs = new Vec3[cvCount];
        for (int r = 0; r < 6; r++)
        {
            Vec3 pt = Vec3.Zero;
            for (int m = 0; m < 6; m++)
                pt += arcBezier[m] * bezierToBSpline[r, m];
            cvs[arcStartCtrl + r] = pt;
        }

        // Exact 3D G0 + G1 pinning on any G1-only side (eliminating linear-solver rounding).
        if (!hasS1)
        {
            cvs[0] = p1;
            cvs[1] = p1 + t1Unit * armG1Side1;
        }
        if (!hasS2)
        {
            int last = cvCount - 1;
            cvs[last] = p2;
            cvs[last - 1] = p2 + t2Unit * armG1Side2;
        }

        // Exact 3D G0/G1/G2 shoulder CVs on Side 1: B[0], B[1], B[2].
        if (hasS1)
        {
            double ratio1 = vArcStart / System.Math.Max(sSpan, 1e-6);
            Vec3 q4 = arcBezier[0] - (arcBezier[1] - arcBezier[0]) * ratio1;
            Vec3 q3 = q4 * 2.0 - arcBezier[0] + (arcBezier[2] - arcBezier[1] * 2.0 + arcBezier[0]) * (ratio1 * ratio1);

            double dAvail1 = Vec3.Dot(q3 - p1, t1Unit);
            double dMin1 = System.Math.Max(chord * 0.02, 1e-5);
            double dSafe1 = System.Math.Max(dAvail1, dMin1);
            double arm1 = dSafe1 / 3.0;
            double arm2 = 2.0 * arm1;

            cvs[0] = p1;
            cvs[1] = p1 + t1Unit * arm1;
            double speed1 = System.Math.Abs(b11Side1) * arm1;
            Vec3 h2_1 = System.Math.Abs(b22Side1) > 1e-12
                ? curv1 * ((speed1 * speed1) / b22Side1)
                : Vec3.Zero;
            cvs[2] = p1 + t1Unit * arm2 + h2_1;
        }

        // Exact 3D G0/G1/G2 shoulder CVs on Side 2: B[last], B[last - 1], B[last - 2].
        if (hasS2)
        {
            int last = cvCount - 1;
            double v2Len = 1.0 - vArcEnd;
            double ratio2 = v2Len / System.Math.Max(sSpan, 1e-6);
            Vec3 q4 = arcBezier[5] - (arcBezier[4] - arcBezier[5]) * ratio2;
            Vec3 q3 = q4 * 2.0 - arcBezier[5] + (arcBezier[3] - arcBezier[4] * 2.0 + arcBezier[5]) * (ratio2 * ratio2);

            double dAvail2 = Vec3.Dot(q3 - p2, t2Unit);
            double dMin2 = System.Math.Max(chord * 0.02, 1e-5);
            double dSafe2 = System.Math.Max(dAvail2, dMin2);
            double arm1 = dSafe2 / 3.0;
            double arm2 = 2.0 * arm1;

            cvs[last] = p2;
            cvs[last - 1] = p2 + t2Unit * arm1;
            double speed2 = System.Math.Abs(b11Side2) * arm1;
            Vec3 h2_2 = System.Math.Abs(b22Side2) > 1e-12
                ? curv2 * ((speed2 * speed2) / b22Side2)
                : Vec3.Zero;
            cvs[last - 2] = p2 + t2Unit * arm2 + h2_2;
        }

        var baseCurve = new BSplineCurveData
        {
            Degree = baseDeg,
            Knots = knots,
            ControlPoints = cvs,
            Weights = null
        };

        if (targetDegree > baseDeg)
        {
            BSplineBasis.ElevateCurveDegree(
                baseCurve.ControlPoints, null, baseCurve.Degree, baseCurve.Knots, targetDegree,
                out var elevPts, out _, out var elevKnots);

            return new BSplineCurveData
            {
                Degree = targetDegree,
                Knots = elevKnots,
                ControlPoints = elevPts,
                Weights = null
            };
        }

        return baseCurve;
    }

    private static FilletSectionSolver.G2Arc2DSolution SolveCurveG2Arc2DGeometry(
        double chord,
        double t1x, double t1y,
        double t2x, double t2y,
        double kappa1, double kappa2,
        int c1, int c2,
        double formFactor,
        double lead,
        out double s1G1Slack,
        out double s2G1Slack)
    {
        s1G1Slack = 0.0;
        s2G1Slack = 0.0;

        bool hasS1 = c1 >= 2;
        bool hasS2 = c2 >= 2;
        if (hasS1 && hasS2)
        {
            return FilletSectionSolver.SolveG2Arc2DGeometry(
                chord, t1x, t1y, t2x, t2y, kappa1, kappa2, 2, 2, formFactor, lead);
        }

        // Single-sided G2 + opposite G1 Tangent (2-span Curve Fillet):
        // Solve a circular arc core that connects G2-continuously to the active clothoid shoulder
        // AND is strictly tangent to the opposite side's G1 tangent ray (P_opp + s * T_opp).
        double n1x = -t1y;
        double n1y = t1x;
        double n2x = t2y;
        double n2y = -t2x;

        double dotN = System.Math.Clamp(n1x * n2x + n1y * n2y, -1.0, 1.0);
        double theta = System.Math.Acos(dotN);
        if (theta < 0.03 || theta > System.Math.PI - 0.03 || chord <= 1e-8)
            return InvalidG2Arc2DSolution();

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
            return InvalidG2Arc2DSolution();

        double ff = System.Math.Clamp(formFactor, 0.02, 8.0);
        double clampedLead = System.Math.Clamp(lead, 0.2, 5.0);
        double totalFrac = 0.06 + 0.80 / (1.0 + 1.35 * System.Math.Pow(ff, 1.05));
        double wLead = System.Math.Pow(clampedLead, 0.75);
        double leadFrac1 = System.Math.Clamp(wLead / (wLead + 1.0 / wLead), 0.12, 0.88);
        double leadScale = hasS1 ? (2.0 * leadFrac1) : (2.0 * (1.0 - leadFrac1));

        double alphaActive = System.Math.Clamp(theta * 0.5 * totalFrac * leadScale, 1e-3, 0.75 * theta);
        double alpha1 = hasS1 ? alphaActive : 0.0;
        double alpha2 = hasS2 ? alphaActive : 0.0;

        double sinTheta = System.Math.Sin(theta);
        double cosTheta = System.Math.Cos(theta);

        double EvalMaxRatio(double r)
        {
            FilletSectionSolver.EvaluateClothoidShoulder(r, alpha1, kappa1, out double h1, out double x1, out _, out _, out _);
            FilletSectionSolver.EvaluateClothoidShoulder(r, alpha2, kappa2, out double h2, out double x2, out _, out _, out _);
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
        FilletSectionSolver.EvaluateClothoidShoulder(rArc, alpha1, kappa1, out double h1F, out double x1F, out _, out _, out double cloth1);
        FilletSectionSolver.EvaluateClothoidShoulder(rArc, alpha2, kappa2, out double h2F, out double x2F, out _, out _, out double cloth2);

        double qx = d1 * t1x;
        double qy = d1 * t1y;
        double a1Dist = (h2F - h1F * cosTheta) / sinTheta;
        double a2Dist = (h1F - h2F * cosTheta) / sinTheta;
        double ox = qx - a1Dist * t1x + h1F * n1x;
        double oy = qy - a1Dist * t1y + h1F * n1y;

        double slack1 = System.Math.Max(0.0, d1 - (x1F + a1Dist));
        double slack2 = System.Math.Max(0.0, d2 - (x2F + a2Dist));
        if (!hasS1) s1G1Slack = slack1;
        if (!hasS2) s2G1Slack = slack2;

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

        return new FilletSectionSolver.G2Arc2DSolution
        {
            Valid = true,
            ArcRadius = rArc,
            ArcAngle = phi,
            Alpha1 = alpha1,
            Alpha2 = alpha2,
            ClothLen1 = hasS1 ? cloth1 + slack1 : 0.0,
            ClothLen2 = hasS2 ? cloth2 + slack2 : 0.0,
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

    private static FilletSectionSolver.G2Arc2DSolution InvalidG2Arc2DSolution() =>
        new()
        {
            Valid = false,
            ArcRadius = 0.0,
            ArcAngle = 0.0,
            Alpha1 = 0.0,
            Alpha2 = 0.0,
            ClothLen1 = 0.0,
            ClothLen2 = 0.0,
            ArcLen = 0.0,
            Ox = 0.0,
            Oy = 0.0,
            A1x = 0.0,
            A1y = 0.0,
            T1Ax = 0.0,
            T1Ay = 0.0,
            N1Ax = 0.0,
            N1Ay = 0.0,
            A2x = 0.0,
            A2y = 0.0,
            T2Ax = 0.0,
            T2Ay = 0.0,
            N2Ax = 0.0,
            N2Ay = 0.0
        };

    private static BSplineCurveData BuildSingleSpanG2CurvatureArcCurve(
        Vec3 p1,
        Vec3 p2,
        Vec3 t1,
        Vec3 t2,
        Vec3 curv1,
        Vec3 curv2,
        Vec3 n1Inward,
        Vec3 n2Inward,
        int c1,
        int c2,
        int degree,
        double formFactor,
        double lead,
        Vec3 theoreticalCorner)
    {
        int minDeg = (c1 >= 2 && c2 >= 2) ? 7 : 6;
        int vDeg = System.Math.Clamp(System.Math.Max(degree, minDeg), minDeg, CurveFilletParameters.MaxExplicitDegree);
        int vCount = vDeg + 1;
        int last = vCount - 1;
        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, 1);

        BSplineBasis.EvaluateStartDerivativeCoefficients(vCount, vDeg, vKnots, out double b11, out _, out double b22);

        Vec3 d = p2 - p1;
        double chord = System.Math.Max(d.Length, 1e-6);
        double cosTheta = System.Math.Clamp(Vec3.Dot(t1, -t2), -1.0, 1.0);
        double theta = System.Math.Clamp(System.Math.Acos(cosTheta), 1e-4, System.Math.PI - 1e-4);
        double w1 = System.Math.Clamp(
            System.Math.Sqrt(System.Math.Max(0.0, 0.5 * (1.0 + cosTheta))),
            MinCircularWeight,
            MaxCircularWeight);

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
                q = theoreticalCorner.IsFinite ? theoreticalCorner : 0.5 * (p1 + p2);
            }
        }
        else
        {
            q = theoreticalCorner.IsFinite ? theoreticalCorner : 0.5 * (p1 + p2);
        }

        double effR = chord / System.Math.Max(2.0 * System.Math.Sin(0.5 * theta), 1e-4);
        double arcLen = effR * theta;

        double ff = SanitizeFormFactor(formFactor);
        double clampedLead = SanitizeLead(lead);

        double biasScale1 = 1.0;
        double biasScale2 = 1.0;
        if (hasIntersect && System.Math.Abs(tanDist1 - tanDist2) / (tanDist1 + tanDist2) > 1e-4)
        {
            double legSum = tanDist1 + tanDist2;
            biasScale1 = 2.0 * tanDist1 / legSum;
            biasScale2 = 2.0 * tanDist2 / legSum;
        }

        var cvs = new Vec3[vCount];
        var isFixed = new bool[vCount];

        cvs[0] = p1;
        isFixed[0] = true;
        cvs[last] = p2;
        isFixed[last] = true;

        double g1 = FilletSectionSolver.ComputeSingleGreville(1, vDeg, vKnots);
        double g2 = FilletSectionSolver.ComputeSingleGreville(2, vDeg, vKnots);
        double g2Ratio = g1 > 1e-12 ? (0.85 * g2 / g1) : 1.70;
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

        if (c1 >= 1)
        {
            double baseArc1 = arcLen * biasScale1;
            double arm1_2 = ComputeSafeArm(
                baseArc1 * g1 * shoulderScale * s1,
                hasIntersect, tanDist1, out double arm1_1);

            cvs[1] = p1 + t1 * arm1_1;
            isFixed[1] = true;

            if (c1 >= 2 && System.Math.Abs(b22) > 1e-12)
            {
                double speed1 = System.Math.Abs(b11) * arm1_1;
                Vec3 h2_1 = curv1 * ((speed1 * speed1) / b22);
                cvs[2] = p1 + t1 * arm1_2 + h2_1;
                isFixed[2] = true;

                double maxInset1 = hasIntersect ? tanDist1 * 0.55 : chord * 0.22;
                inset1 = System.Math.Min(0.48 * arm1_1, maxInset1);
            }
        }

        if (c2 >= 1)
        {
            double baseArc2 = arcLen * biasScale2;
            double arm2_2 = ComputeSafeArm(
                baseArc2 * g1 * shoulderScale * s2,
                hasIntersect, tanDist2, out double arm2_1);

            cvs[last - 1] = p2 + t2 * arm2_1;
            isFixed[last - 1] = true;

            if (c2 >= 2 && System.Math.Abs(b22) > 1e-12)
            {
                double speed2 = System.Math.Abs(b11) * arm2_1;
                Vec3 h2_2 = curv2 * ((speed2 * speed2) / b22);
                cvs[last - 2] = p2 + t2 * arm2_2 + h2_2;
                isFixed[last - 2] = true;

                double maxInset2 = hasIntersect ? tanDist2 * 0.55 : chord * 0.22;
                inset2 = System.Math.Min(0.48 * arm2_1, maxInset2);
            }
        }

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

        Vec3 n1Lift = n1Inward.ProjectOntoPlane(t1).UnitizeOrDefault(n1Inward);
        Vec3 n2Lift = n2Inward.ProjectOntoPlane(t2).UnitizeOrDefault(n2Inward);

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

        var freeIndices = new List<int>(vCount);
        Span<int> idxToFree = stackalloc int[vCount];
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
        if (mFree > 0)
        {
            var ata = new double[mFree, mFree];
            var atb = new double[mFree, 3];

            const int sampleCount = 25;
            double vMinSample = c1 >= 2 ? 0.20 : 0.12;
            double vMaxSample = c2 >= 2 ? 0.80 : 0.88;
            double sampleWeight = 1.0 / sampleCount;

            int vStride = vDeg + 1;
            Span<double> basis = stackalloc double[vStride];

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
        }

        return new BSplineCurveData
        {
            Degree = vDeg,
            Knots = vKnots,
            ControlPoints = cvs,
            Weights = null
        };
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

    private static void BuildCurveSectionFrame(
        Vec3 p1,
        Vec3 p2,
        Vec3 t1Unit,
        Vec3 t2Unit,
        Vec3 requestedPlaneNormal,
        out Vec3 ex,
        out Vec3 ey,
        out Vec3 ez,
        out double t1x, out double t1y, out double t1z,
        out double t2x, out double t2y, out double t2z)
    {
        Vec3 d = p2 - p1;
        double chord = System.Math.Max(d.Length, 1e-9);
        ex = d / chord;

        // Inward direction points away from the corner (opposite t1 + t2) toward the center of curvature.
        Vec3 inwardHint = -(t1Unit + t2Unit);
        Vec3 inwardPerp = inwardHint.ProjectOntoPlane(ex);
        Vec3 nPlane = ResolveFilletPlaneNormal(p1, p2, t1Unit, t2Unit, requestedPlaneNormal);

        Vec3 eyCand = Vec3.Cross(nPlane, ex);
        if (!eyCand.TryUnitize(out ey))
        {
            ey = inwardPerp.TryUnitize(out var inU) ? inU : BuildOrthogonalUnit(ex);
        }

        if (inwardPerp.LengthSquared > 1e-12 && Vec3.Dot(ey, inwardPerp) < 0.0)
        {
            ey = -ey;
        }

        ez = Vec3.Cross(ex, ey).UnitizeOrDefault(Vec3.ZAxis);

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

    private static CurveBlendParameters BuildBlendParameters(
        ContinuityOrder c1,
        ContinuityOrder c2,
        double formFactor,
        double leadRatio = 1.0)
    {
        double ff = SanitizeFormFactor(formFactor);
        double lead = SanitizeLead(leadRatio);
        if (c1 == c2 && c1 >= ContinuityOrder.G1)
        {
            return new CurveBlendParameters
            {
                Side1Continuity = c1,
                Side2Continuity = c2,
                Side1Alignment = CurveAlignMode.CurveFlow,
                Side2Alignment = CurveAlignMode.CurveFlow,
                BlendControl = CurveBlendControlMode.FormFactor,
                FormFactor = ff,
                LeadRatio = lead
            };
        }

        // Asymmetric continuities (G2+G1, G3+G1): map FormFactor monotonically onto locked Shape
        // so smaller FormFactor yields a sharper peak (smaller center radius) and larger FormFactor
        // yields a flatter peak (larger center radius), with ff == 1.0 mapping identically to Shape == 1.0.
        double shape = MapFormFactorToAsymmetricShape(ff);
        return new CurveBlendParameters
        {
            Side1Continuity = c1,
            Side2Continuity = c2,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow,
            BlendControl = CurveBlendControlMode.Shape,
            LockShapeControls = true,
            Side1Shape = shape,
            Side2Shape = shape,
            LeadRatio = lead
        };
    }

    private static double MapFormFactorToAsymmetricShape(double ff)
    {
        if (ff <= 1.0)
            return 1.0 + 0.35 * (1.0 - ff) / (1.0 - CurveFilletParameters.MinFormFactor);

        return 1.0 / (1.0 + 1.0 * (ff - 1.0));
    }

    /// <summary>
    /// Solves for FormFactor in [0.1, 2.0] so the arc-length midpoint curvature radius matches
    /// <paramref name="targetCenterRadius"/> within relative error &lt; 1e-5 using coarse bracketing
    /// followed by Brent's root-finding method. Clamps cleanly when unreachable.
    /// </summary>
    private static double InvertFormFactorForCenterRadius(
        CurveEndpointConstraint oriented1,
        CurveEndpointConstraint oriented2,
        Vec3 dep1,
        Vec3 dep2,
        CurveFilletParameters parameters,
        int targetDegree,
        int targetSpans,
        double lead,
        Vec3 theoreticalCorner,
        Vec3 filletPlaneNormal,
        double targetCenterRadius,
        out bool achieved,
        out double reachableMinR,
        out double reachableMaxR)
    {
        double EvalRadius(double ff)
        {
            var crv = BuildFormFactorCurveOnly(
                oriented1, oriented2, dep1, dep2,
                parameters, targetDegree, targetSpans,
                ff, lead, theoreticalCorner, filletPlaneNormal);
            return MeasureFilletCenterRadius(crv, parameters.SectionType, parameters.CurvatureSide);
        }

        ReadOnlySpan<double> grid = stackalloc double[]
        {
            0.1, 0.2, 0.35, 0.5, 0.65, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0
        };

        Span<double> radii = stackalloc double[grid.Length];
        reachableMinR = double.PositiveInfinity;
        reachableMaxR = 0.0;
        double ffAtMin = grid[0];
        double ffAtMax = grid[^1];

        for (int i = 0; i < grid.Length; i++)
        {
            double r = EvalRadius(grid[i]);
            radii[i] = r;
            if (double.IsFinite(r))
            {
                if (r < reachableMinR)
                {
                    reachableMinR = r;
                    ffAtMin = grid[i];
                }
                if (r > reachableMaxR)
                {
                    reachableMaxR = r;
                    ffAtMax = grid[i];
                }
            }
        }

        if (!double.IsFinite(reachableMinR) || reachableMaxR <= 0.0)
        {
            reachableMinR = double.PositiveInfinity;
            reachableMaxR = double.PositiveInfinity;
            achieved = false;
            return 1.0;
        }

        for (int i = 0; i < grid.Length - 1; i++)
        {
            double r0 = radii[i];
            double r1 = radii[i + 1];
            if (!double.IsFinite(r0) || !double.IsFinite(r1))
                continue;

            double f0 = r0 - targetCenterRadius;
            double f1 = r1 - targetCenterRadius;

            if (System.Math.Abs(f0) <= BothModeInternalTol * targetCenterRadius)
            {
                achieved = true;
                return grid[i];
            }
            if (System.Math.Abs(f1) <= BothModeInternalTol * targetCenterRadius)
            {
                achieved = true;
                return grid[i + 1];
            }

            if ((f0 < 0.0 && f1 > 0.0) || (f0 > 0.0 && f1 < 0.0))
            {
                double rootFf = BrentRoot(
                    ff => EvalRadius(ff) - targetCenterRadius,
                    grid[i], f0,
                    grid[i + 1], f1,
                    BothModeInternalTol * targetCenterRadius,
                    out double residual);

                achieved = System.Math.Abs(residual) <= BothModeRelativeTol * targetCenterRadius;
                return rootFf;
            }
        }

        achieved = false;
        double distMin = System.Math.Abs(targetCenterRadius - reachableMinR);
        double distMax = System.Math.Abs(targetCenterRadius - reachableMaxR);
        return distMin <= distMax ? ffAtMin : ffAtMax;
    }

    private static CurveFilletSolveResult WithBothSpecifyStatus(
        CurveFilletSolveResult src,
        double effectiveFf,
        bool centerAchieved,
        double reachMinR,
        double reachMaxR) =>
        new()
        {
            Curve = src.Curve,
            EffectiveDegree = src.EffectiveDegree,
            EffectiveSpans = src.EffectiveSpans,
            Metrics = src.Metrics,
            Side1DepartureTangent = src.Side1DepartureTangent,
            Side2DepartureTangent = src.Side2DepartureTangent,
            EffectiveFormFactor = effectiveFf,
            MeasuredCenterRadius = src.MeasuredCenterRadius,
            CenterRadiusAchieved = centerAchieved,
            ReachableMinCenterRadius = reachMinR,
            ReachableMaxCenterRadius = reachMaxR,
            MeasuredMinRadius = src.MeasuredMinRadius,
            MeasuredMinRadiusT = src.MeasuredMinRadiusT,
            MeasuredMinRadiusPoint = src.MeasuredMinRadiusPoint,
            MeasuredMinRadiusNormal = src.MeasuredMinRadiusNormal,
            MinRadiusAdjusted = false,
            MinRadiusAchieved = true
        };

    private static CurveFilletSolveResult WithMinRadiusStatus(
        CurveFilletSolveResult src,
        double effectiveFf,
        bool adjusted,
        bool achieved) =>
        new()
        {
            Curve = src.Curve,
            EffectiveDegree = src.EffectiveDegree,
            EffectiveSpans = src.EffectiveSpans,
            Metrics = src.Metrics,
            Side1DepartureTangent = src.Side1DepartureTangent,
            Side2DepartureTangent = src.Side2DepartureTangent,
            EffectiveFormFactor = effectiveFf,
            MeasuredCenterRadius = src.MeasuredCenterRadius,
            CenterRadiusAchieved = src.CenterRadiusAchieved,
            ReachableMinCenterRadius = src.ReachableMinCenterRadius,
            ReachableMaxCenterRadius = src.ReachableMaxCenterRadius,
            MeasuredMinRadius = src.MeasuredMinRadius,
            MeasuredMinRadiusT = src.MeasuredMinRadiusT,
            MeasuredMinRadiusPoint = src.MeasuredMinRadiusPoint,
            MeasuredMinRadiusNormal = src.MeasuredMinRadiusNormal,
            MinRadiusAdjusted = adjusted,
            MinRadiusAchieved = achieved
        };

    /// <summary>
    /// Safeguarded Brent-Dekker root finder on a sign-changing bracket [a, b].
    /// </summary>
    private static double BrentRoot(
        Func<double, double> f,
        double a, double fa,
        double b, double fb,
        double fTol,
        out double fBest)
    {
        double c = a;
        double fc = fa;
        double d = b - a;
        double e = d;

        for (int iter = 0; iter < 40; iter++)
        {
            if ((fb > 0.0 && fc > 0.0) || (fb < 0.0 && fc < 0.0))
            {
                c = a;
                fc = fa;
                d = b - a;
                e = d;
            }

            if (System.Math.Abs(fc) < System.Math.Abs(fb))
            {
                a = b; b = c; c = a;
                fa = fb; fb = fc; fc = fa;
            }

            double tol1 = 2.0 * 2.220446049250313e-16 * System.Math.Abs(b) + 1e-10;
            double xm = 0.5 * (c - b);

            if (System.Math.Abs(fb) <= fTol || System.Math.Abs(xm) <= tol1)
            {
                fBest = fb;
                return b;
            }

            if (System.Math.Abs(e) >= tol1 && System.Math.Abs(fa) > System.Math.Abs(fb))
            {
                double s = fb / fa;
                double p, q;
                if (System.Math.Abs(a - c) <= 1e-15)
                {
                    p = 2.0 * xm * s;
                    q = 1.0 - s;
                }
                else
                {
                    q = fa / fc;
                    double r = fb / fc;
                    p = s * (2.0 * xm * q * (q - r) - (b - a) * (r - 1.0));
                    q = (q - 1.0) * (r - 1.0) * (s - 1.0);
                }

                if (p > 0.0) q = -q;
                p = System.Math.Abs(p);

                double min1 = 3.0 * xm * q - System.Math.Abs(tol1 * q);
                double min2 = System.Math.Abs(e * q);
                if (2.0 * p < (min1 < min2 ? min1 : min2))
                {
                    e = d;
                    d = p / q;
                }
                else
                {
                    d = xm;
                    e = d;
                }
            }
            else
            {
                d = xm;
                e = d;
            }

            a = b;
            fa = fb;
            if (System.Math.Abs(d) > tol1)
                b += d;
            else
                b += xm >= 0.0 ? tol1 : -tol1;

            fb = f(b);
            if (!double.IsFinite(fb))
            {
                fBest = fa;
                return a;
            }
        }

        fBest = fb;
        return b;
    }

    private static CurveEndpointConstraint OrientConstraintTowardCorner(
        CurveEndpointConstraint side,
        Vec3 otherPosition,
        Vec3 theoreticalCorner,
        out Vec3 departureUnitTangent)
    {
        Vec3 chord = otherPosition - side.Position;
        Vec3 toCorner = theoreticalCorner.IsFinite && (theoreticalCorner - side.Position).LengthSquared > 1e-16
            ? (theoreticalCorner - side.Position)
            : chord;

        Vec3 rawTan = side.CurveTangent.IsFinite ? side.CurveTangent : Vec3.Zero;
        Vec3 fallbackDir = toCorner.UnitizeOrDefault(chord.UnitizeOrDefault(Vec3.XAxis));
        Vec3 unitRaw = rawTan.UnitizeOrDefault(fallbackDir);

        double desiredSign = Vec3.Dot(unitRaw, toCorner) < -1e-12 ? -1.0 : 1.0;
        if (side.FlipTangent)
            desiredSign = -desiredSign;

        departureUnitTangent = unitRaw * desiredSign;

        double solverAutoSign = Vec3.Dot(unitRaw, chord) < -1e-12 ? -1.0 : 1.0;
        bool neededFlip = (solverAutoSign * desiredSign) < 0.0;

        if (neededFlip == side.FlipTangent && rawTan.LengthSquared > 1e-16)
            return side;

        return new CurveEndpointConstraint
        {
            Position = side.Position,
            CurveTangent = unitRaw,
            CurveCurvature = side.CurveCurvature,
            CurveCurvatureDerivPerp = side.CurveCurvatureDerivPerp,
            Surface = side.Surface,
            FlipTangent = neededFlip
        };
    }

    private static Vec3 ResolveFilletPlaneNormal(
        Vec3 p1,
        Vec3 p2,
        Vec3 t1,
        Vec3 t2,
        Vec3 requestedNormal)
    {
        if (requestedNormal.IsFinite && requestedNormal.TryUnitize(out var nReq))
            return nReq;

        if (Vec3.Cross(t1, -t2).TryUnitize(out var nTan, 1e-7))
            return nTan;

        if (Vec3.Cross(t1, p2 - p1).TryUnitize(out var nChord, 1e-7))
            return nChord;

        return Vec3.ZAxis;
    }

    private static int ExtractSpanBreakpoints(BSplineCurveData curve, Span<double> breaks)
    {
        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];
        int count = 0;
        breaks[count++] = tMin;

        for (int i = curve.Degree; i < curve.Count; i++)
        {
            double next = curve.Knots[i + 1];
            if (next - breaks[count - 1] > 1e-12 && count < breaks.Length - 1)
            {
                breaks[count++] = next;
            }
        }

        if (System.Math.Abs(breaks[count - 1] - tMax) > 1e-12)
            breaks[count++] = tMax;

        if (count < 2)
            breaks[count++] = tMax;

        return count;
    }

    private static double FindArcLengthMidpointParameter(BSplineCurveData curve, out double totalLength)
    {
        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];

        // Preserve bit-for-bit identical 32-segment partition on single-span curves;
        // on multi-span curves, align segment boundaries with distinct interior knots.
        Span<double> breaks = stackalloc double[System.Math.Min(curve.Count - curve.Degree + 2, 64)];
        int breakCount = ExtractSpanBreakpoints(curve, breaks);
        int subPerSpan = breakCount <= 2 ? 32 : 16;
        int segments = (breakCount - 1) * subPerSpan;

        Span<double> segBounds = segments + 1 <= 128 ? stackalloc double[segments + 1] : new double[segments + 1];
        Span<double> cumLen = segments + 1 <= 128 ? stackalloc double[segments + 1] : new double[segments + 1];

        int idx = 0;
        for (int s = 0; s < breakCount - 1; s++)
        {
            double a = breaks[s];
            double b = breaks[s + 1];
            for (int j = 0; j < subPerSpan; j++)
                segBounds[idx++] = a + (b - a) * j / subPerSpan;
        }
        segBounds[segments] = tMax;

        cumLen[0] = 0.0;
        for (int i = 0; i < segments; i++)
        {
            cumLen[i + 1] = cumLen[i] + IntegrateArcLengthGauss3(curve, segBounds[i], segBounds[i + 1]);
        }

        totalLength = cumLen[segments];
        if (totalLength <= 1e-12)
            return 0.5 * (tMin + tMax);

        double halfLen = 0.5 * totalLength;

        int seg = segments - 1;
        for (int i = 0; i < segments; i++)
        {
            if (cumLen[i + 1] >= halfLen)
            {
                seg = i;
                break;
            }
        }

        double segA = segBounds[seg];
        double segB = segBounds[seg + 1];
        double segLen = cumLen[seg + 1] - cumLen[seg];
        double frac = segLen > 1e-15 ? (halfLen - cumLen[seg]) / segLen : 0.5;
        double t = segA + System.Math.Clamp(frac, 0.0, 1.0) * (segB - segA);

        double tol = 1e-11 * totalLength;
        for (int iter = 0; iter < 8; iter++)
        {
            double s = cumLen[seg] + IntegrateArcLengthGauss3(curve, segA, t);
            double err = s - halfLen;
            if (System.Math.Abs(err) <= tol)
                break;

            BSplineBasis.EvaluateCurveRational(curve, t, out _, out var d1, out _);
            double speed = d1.Length;
            if (speed <= 1e-12)
                break;

            t = System.Math.Clamp(t - err / speed, segA, segB);
        }

        return t;
    }

    private static double IntegrateArcLengthGauss3(BSplineCurveData curve, double a, double b)
    {
        double half = 0.5 * (b - a);
        if (System.Math.Abs(half) <= 1e-15)
            return 0.0;

        double mid = 0.5 * (a + b);
        double sum = 0.0;
        for (int k = 0; k < 3; k++)
        {
            double tk = mid + half * Gauss3Nodes[k];
            BSplineBasis.EvaluateCurveRational(curve, tk, out _, out var d1, out _);
            sum += Gauss3Weights[k] * d1.Length;
        }

        return half * sum;
    }

    private static double SanitizeFormFactor(double ff)
    {
        if (!double.IsFinite(ff))
            return 1.0;

        return System.Math.Clamp(ff, CurveFilletParameters.MinFormFactor, CurveFilletParameters.MaxFormFactor);
    }

    private static double SanitizeLead(double lead)
    {
        if (!double.IsFinite(lead))
            return 1.0;

        return System.Math.Clamp(lead, CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead);
    }

    private static Vec3 SanitizeVec(Vec3 v) => v.IsFinite ? v : Vec3.Zero;

    private static Vec3 BuildOrthogonalUnit(Vec3 unitDir)
    {
        Vec3 axis = System.Math.Abs(Vec3.Dot(unitDir, Vec3.ZAxis)) < 0.9 ? Vec3.ZAxis : Vec3.XAxis;
        return Vec3.Cross(unitDir, axis).UnitizeOrDefault(Vec3.YAxis);
    }
}
