using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Solver;

/// <summary>
/// Per-iteration evaluation summary returned by a Patch Surface Family solver
/// (<c>SquareSolver</c>, <c>RailSolver</c>) to <see cref="PatchAutoRefinementEngine"/>.
/// </summary>
public readonly record struct PatchRefinementStep<TResult>(
    TResult Result,
    BSplineSurfaceData? Surface,
    bool Success,
    double WorstScore,
    bool UNeedsRefine,
    bool VNeedsRefine,
    double UAxisWorstRatio,
    double VAxisWorstRatio);

/// <summary>
/// Shared Auto Structure single-knot refinement engine for the Patch Surface Family
/// (<c>FreeformSquare</c> and <c>FreeformRail</c>).
/// Encapsulates axis degree/span inference, worst-error boundary parameter discovery,
/// midpoint vs. peak-error knot insertion, CV budget arbitration, and bounded iterative refinement.
/// </summary>
public static class PatchAutoRefinementEngine
{
    public const double FlatCurvatureAbsoluteTolerance = 1e-4;

    /// <summary>
    /// Infers initial (degree, spans) for a U or V axis from its opposing non-Free, non-Rebuilt boundaries.
    /// </summary>
    public static void InferAxisStructure(
        EdgeBoundaryInput? edgeA,
        bool isFreeA,
        bool rebuildA,
        EdgeBoundaryInput? edgeB,
        bool isFreeB,
        bool rebuildB,
        int minDegree,
        bool axisRebuilt,
        int defaultUnknownDegree,
        int maxAutoInitialSpans,
        out int outDeg,
        out int outSpans)
    {
        if (axisRebuilt)
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, defaultUnknownDegree), 1, 9);
            outSpans = 1;
            return;
        }

        int degA = 0, spansA = 0, degB = 0, spansB = 0;
        bool hasA = !isFreeA && !rebuildA && TryProbeBoundaryStructure(edgeA, requireUniform: defaultUnknownDegree >= 5, out degA, out spansA);
        bool hasB = !isFreeB && !rebuildB && TryProbeBoundaryStructure(edgeB, requireUniform: defaultUnknownDegree >= 5, out degB, out spansB);

        if (hasA && hasB)
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, System.Math.Max(degA, degB)), 1, 9);
            outSpans = System.Math.Clamp(System.Math.Max(spansA, spansB), 1, maxAutoInitialSpans);
        }
        else if (hasA)
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, degA), 1, 9);
            outSpans = System.Math.Clamp(spansA, 1, maxAutoInitialSpans);
        }
        else if (hasB)
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, degB), 1, 9);
            outSpans = System.Math.Clamp(spansB, 1, maxAutoInitialSpans);
        }
        else
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, defaultUnknownDegree), 1, 9);
            outSpans = 1;
        }
    }

    /// <summary>
    /// Extracts natural non-rational degree and span counts from a boundary's untrimmed strip or exact curve.
    /// </summary>
    public static bool TryProbeBoundaryStructure(EdgeBoundaryInput? edge, bool requireUniform, out int degree, out int spans)
    {
        degree = 0;
        spans = 1;
        if (edge == null)
            return false;

        if (edge.UntrimmedStrip != null &&
            (!requireUniform || (edge.UntrimmedStrip.IsAlongUniform &&
                                 edge.UntrimmedStrip.Row0.Length == edge.UntrimmedStrip.AlongDegree + edge.UntrimmedStrip.AlongSpans)))
        {
            degree = edge.UntrimmedStrip.AlongDegree;
            spans = edge.UntrimmedStrip.AlongSpans;
            return degree >= 1 && spans >= 1;
        }

        if (edge.ExactCurve != null &&
            (!requireUniform || (edge.ExactCurve.IsUniform &&
                                 edge.ExactCurve.ControlPoints.Length == edge.ExactCurve.Degree + edge.ExactCurve.Spans)))
        {
            degree = edge.ExactCurve.Degree;
            spans = edge.ExactCurve.Spans;
            return degree >= 1 && spans >= 1;
        }

        return false;
    }

    /// <summary>
    /// Finds the worst normalized continuity error parameter across two opposing boundaries along one axis.
    /// </summary>
    public static double FindWorstAxisParameter(
        BSplineSurfaceData surface,
        EdgeBoundaryInput? edgeA,
        SurfaceBoundarySide sideA,
        ContinuityOrder? contA,
        EdgeBoundaryInput? edgeB,
        SurfaceBoundarySide sideB,
        ContinuityOrder? contB,
        double g0Tol,
        out double worstRatio)
    {
        FindWorstBoundaryParameter(surface, edgeA, sideA, contA, g0Tol, out double rA, out double tA);
        FindWorstBoundaryParameter(surface, edgeB, sideB, contB, g0Tol, out double rB, out double tB);
        worstRatio = System.Math.Max(rA, rB);
        return rA >= rB ? tA : tB;
    }

    /// <summary>
    /// Finds the parameter along a single boundary with the largest normalized G0/G1/G2 residual ratio.
    /// Pass <paramref name="cont"/> = <c>null</c> for Free boundaries.
    /// </summary>
    public static void FindWorstBoundaryParameter(
        BSplineSurfaceData surface,
        EdgeBoundaryInput? edge,
        SurfaceBoundarySide side,
        ContinuityOrder? cont,
        double g0Tol,
        out double worstRatio,
        out double worstT)
    {
        worstRatio = -1.0;
        worstT = 0.5;
        if (!cont.HasValue || edge?.Samples == null || edge.Samples.Length == 0)
            return;

        ContinuityOrder target = cont.Value;
        var canonical = AlignCanonicalizer.ToCanonical(surface, side, out _);
        foreach (var sample in edge.Samples)
        {
            double u = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
            BSplineBasis.EvaluateSurface(
                canonical, u, 0.0,
                out Vec3 p, out Vec3 su, out Vec3 sv, out _, out _, out Vec3 svv);

            double ratio = Vec3.Distance(p, sample.Position) / g0Tol;

            if (sample.HasSurface && target >= ContinuityOrder.G1)
            {
                double tanAngleDeg = 0.0;
                if (sv.TryUnitize(out Vec3 unitDep))
                {
                    double sinAngle = System.Math.Clamp(System.Math.Abs(Vec3.Dot(unitDep, sample.SurfaceNormal)), 0.0, 1.0);
                    tanAngleDeg = System.Math.Asin(sinAngle) * (180.0 / System.Math.PI);
                    if (Vec3.Dot(unitDep, sample.CrossTangent) < 0.0)
                        tanAngleDeg = 180.0 - tanAngleDeg;

                    Vec3 blendNormal = Vec3.Cross(su, sv);
                    if (blendNormal.TryUnitize(out Vec3 bn))
                    {
                        if (Vec3.Dot(bn, sample.SurfaceNormal) < 0.0 && Vec3.Dot(unitDep, sample.CrossTangent) >= 0.0)
                            bn = -bn;
                        tanAngleDeg = System.Math.Max(tanAngleDeg, Vec3.AngleDegrees(bn, sample.SurfaceNormal));
                    }
                }
                ratio = System.Math.Max(ratio, tanAngleDeg / 0.1);

                if (target >= ContinuityOrder.G2)
                {
                    double svLenSq = sv.LengthSquared;
                    if (svLenSq > 1e-12 && sv.ProjectOntoPlane(sample.SurfaceNormal).TryUnitize(out Vec3 tanDir))
                    {
                        double blendKappaN = Vec3.Dot(svv, sample.SurfaceNormal) / svLenSq;
                        double parentKappaN = sample.NormalCurvatureAlong(tanDir);
                        double absErr = System.Math.Abs(blendKappaN - parentKappaN);
                        if (absErr > FlatCurvatureAbsoluteTolerance)
                        {
                            double sumMag = System.Math.Abs(blendKappaN) + System.Math.Abs(parentKappaN);
                            double aliasErr = sumMag > 1e-6 ? System.Math.Clamp(absErr / sumMag, 0.0, 1.0) : 0.0;
                            ratio = System.Math.Max(ratio, aliasErr / 0.05);
                        }
                    }
                }
            }

            if (ratio > worstRatio)
            {
                worstRatio = ratio;
                worstT = u;
            }
        }
    }

    /// <summary>
    /// Computes the next simple knot parameter to insert for <paramref name="tWorst"/>,
    /// supporting Alias <c>Insert at Midpoint</c> vs. clamped worst-error placement,
    /// degenerate-span fallback, and symmetric adjacent-span tie-breaking when <paramref name="tWorst"/>
    /// lies directly on an existing interior knot.
    /// </summary>
    public static double ComputeInsertionKnot(double[] knots, int degree, double tWorst, bool insertAtMidpoint)
    {
        int nCtrl = knots.Length - degree - 1;
        double uMin = knots[degree];
        double uMax = knots[nCtrl];
        double t = System.Math.Clamp(tWorst, uMin, uMax);

        int span = BSplineBasis.FindSpan(nCtrl, degree, knots, t);

        // When tWorst sits right on an existing interior knot, split the wider adjacent span.
        if (span > degree && System.Math.Abs(t - knots[span]) <= 1e-4)
        {
            double leftWidth = knots[span] - knots[span - 1];
            double rightWidth = knots[span + 1] - knots[span];
            if (leftWidth >= rightWidth - 1e-9)
                span--;
        }

        double lo = knots[span];
        double hi = knots[span + 1];
        double spanLen = hi - lo;

        if (spanLen <= 1e-12)
        {
            double bestLen = -1.0;
            int bestSpan = degree;
            for (int k = degree; k < nCtrl; k++)
            {
                double len = knots[k + 1] - knots[k];
                if (len > bestLen)
                {
                    bestLen = len;
                    bestSpan = k;
                }
            }
            lo = knots[bestSpan];
            hi = knots[bestSpan + 1];
            spanLen = hi - lo;
        }

        double mid = 0.5 * (lo + hi);
        if (insertAtMidpoint)
            return mid;

        double margin = System.Math.Max(1e-3, 0.08 * spanLen);
        if (spanLen <= 2.0 * margin)
            return mid;

        return System.Math.Clamp(t, lo + margin, hi - margin);
    }

    /// <summary>
    /// Returns a new knot vector with a single simple knot inserted in sorted order.
    /// </summary>
    public static double[] InsertSimpleKnot(double[] knots, double tIns)
    {
        var result = new double[knots.Length + 1];
        int insertPos = 0;
        while (insertPos < knots.Length && knots[insertPos] <= tIns)
        {
            result[insertPos] = knots[insertPos];
            insertPos++;
        }

        result[insertPos] = tIns;
        for (int i = insertPos; i < knots.Length; i++)
            result[i + 1] = knots[i];

        return result;
    }

    /// <summary>
    /// Checks whether a clamped knot vector is uniform on [0, 1].
    /// </summary>
    public static bool IsUniformClampedKnots(double[] knots, int degree, int spans)
    {
        if (spans <= 1)
            return true;

        double invSpans = 1.0 / spans;
        for (int i = 1; i < spans; i++)
        {
            if (System.Math.Abs(knots[degree + i] - i * invSpans) > 1e-9)
                return false;
        }
        return true;
    }

    /// <summary>
    /// Verifies that all surface control points remain finite and within an expanded bounding box envelope.
    /// </summary>
    public static bool IsControlNetBounded(BSplineSurfaceData surface, Vec3 minPt, Vec3 maxPt, double margin)
    {
        int nu = surface.UCount;
        int nv = surface.VCount;
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                Vec3 p = surface.ControlPoints[i, j];
                if (!double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z))
                    return false;
                if (p.X < minPt.X - margin || p.X > maxPt.X + margin ||
                    p.Y < minPt.Y - margin || p.Y > maxPt.Y + margin ||
                    p.Z < minPt.Z - margin || p.Z > maxPt.Z + margin)
                    return false;
            }
        }
        return true;
    }

    /// <summary>
    /// Runs the shared Alias-style iterative single-knot U/V Auto refinement loop.
    /// </summary>
    public static TResult RunIterativeRefinement<TResult>(
        int uDegree,
        int vDegree,
        double[] initialUKnots,
        double[] initialVKnots,
        int maxNewSpans,
        bool insertAtMidpoint,
        int maxAutoTotalCvs,
        Func<double[], double[], PatchRefinementStep<TResult>> solveStep,
        Func<TResult, BSplineSurfaceData, bool, bool, (double TWorstU, double TWorstV)> findWorstParameters,
        Func<BSplineSurfaceData, bool>? acceptSurfaceGuard,
        int? maxStagnantSteps,
        out bool exhaustedMaxNewSpans)
    {
        exhaustedMaxNewSpans = false;

        double[] curUKnots = initialUKnots;
        double[] curVKnots = initialVKnots;

        PatchRefinementStep<TResult> best = solveStep(curUKnots, curVKnots);
        if (!best.Success || best.Surface == null || best.WorstScore <= 1.0)
            return best.Result;

        int uInserted = 0;
        int vInserted = 0;
        int stagnantCount = 0;
        PatchRefinementStep<TResult> cur = best;

        while (best.WorstScore > 1.0)
        {
            bool canInsertU = cur.UNeedsRefine && uInserted < maxNewSpans;
            bool canInsertV = cur.VNeedsRefine && vInserted < maxNewSpans;
            if (!canInsertU && !canInsertV)
                break;

            int curNU = curUKnots.Length - uDegree - 1;
            int curNV = curVKnots.Length - vDegree - 1;
            int nextNU = curNU + (canInsertU ? 1 : 0);
            int nextNV = curNV + (canInsertV ? 1 : 0);

            if (nextNU * nextNV > maxAutoTotalCvs)
            {
                if (canInsertU && canInsertV)
                {
                    if (cur.UAxisWorstRatio >= cur.VAxisWorstRatio && (curNU + 1) * curNV <= maxAutoTotalCvs)
                        canInsertV = false;
                    else if ((curNV + 1) * curNU <= maxAutoTotalCvs)
                        canInsertU = false;
                    else
                        break;
                }
                else
                {
                    break;
                }
            }

            var (tWorstU, tWorstV) = findWorstParameters(cur.Result, cur.Surface!, canInsertU, canInsertV);

            double[] nextUKnots = curUKnots;
            double[] nextVKnots = curVKnots;
            int nextUInserted = uInserted;
            int nextVInserted = vInserted;

            if (canInsertU)
            {
                double tInsU = ComputeInsertionKnot(curUKnots, uDegree, tWorstU, insertAtMidpoint);
                nextUKnots = InsertSimpleKnot(curUKnots, tInsU);
                nextUInserted++;
            }

            if (canInsertV)
            {
                double tInsV = ComputeInsertionKnot(curVKnots, vDegree, tWorstV, insertAtMidpoint);
                nextVKnots = InsertSimpleKnot(curVKnots, tInsV);
                nextVInserted++;
            }

            PatchRefinementStep<TResult> cand = solveStep(nextUKnots, nextVKnots);
            if (!cand.Success || cand.Surface == null || (acceptSurfaceGuard != null && !acceptSurfaceGuard(cand.Surface)))
                break;

            cur = cand;
            curUKnots = nextUKnots;
            curVKnots = nextVKnots;
            uInserted = nextUInserted;
            vInserted = nextVInserted;

            if (maxStagnantSteps.HasValue)
            {
                if (cand.WorstScore < best.WorstScore * 0.985)
                {
                    best = cand;
                    stagnantCount = 0;
                }
                else
                {
                    if (cand.WorstScore < best.WorstScore)
                        best = cand;
                    stagnantCount++;
                    if (stagnantCount >= maxStagnantSteps.Value)
                        break;
                }
            }
            else if (cand.WorstScore < best.WorstScore)
            {
                best = cand;
            }

            if (cand.WorstScore <= 1.0)
                return cand.Result;
        }

        if (best.WorstScore > 1.0 && ((cur.UNeedsRefine && uInserted >= maxNewSpans) || (cur.VNeedsRefine && vInserted >= maxNewSpans)))
            exhaustedMaxNewSpans = true;

        return best.Result;
    }
}
