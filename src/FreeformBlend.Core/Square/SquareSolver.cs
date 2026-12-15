using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Square;

/// <summary>
/// Coupled 4-boundary Alias-style Square surface solver (Phase 1 + Round 4 Alias parity).
/// Solves a clamped B-Spline / single-span Bezier surface matching per-edge Free/G0/G1/G2 continuity,
/// per-edge Alias-style Collinear corner/isoparm flow, 1-3 / 2-4 Boundary Blend weighting,
/// Linear (Coons-Gordon) vs Cubic (Coons-Hermite) interior blending, Explicit vs Auto iterative
/// single-knot refinement (MaxNewSpans + InsertAtMidpoint), Rebuild chord-length smoothing,
/// and thin-plate fairing via a decoupled 2-stage SPD Gauss-Newton formulation.
/// </summary>
public static class SquareSolver
{
    public const int MaxExplicitSpans = 32;
    public const int MaxAutoNewSpansLimit = 20;
    private const int MaxAutoInitialSpans = 12;
    private const int MaxAutoTotalCvs = 225;
    private const int MaxGaussNewtonIterations = 8;

    private const double FlatCurvatureAbsoluteTolerance = 1.0e-5;

    // Well-conditioned weights: G1 dominant over G2 (~6.7:1), balanced cleanly against Coons-relative regularization.
    private const double WeightG1 = 4.0e4;
    private const double WeightG2 = 6.0e3;
    private const double WeightCollinearLateral = 120.0;
    private const double WeightCollinearLongitudinal = 30.0;
    private const double WeightInwardAnchor = 25.0;
    private const double WeightTangentLateral = 6.0;
    private const double WeightFreeEdge = 8.0;
    private const double WeightRelativeBend = 4.0;
    private const double WeightCoonsAnchor = 0.25;
    private const double WeightTwistRatio = 0.5;
    private const double WeightAntiRungeD3 = 1.5;
    private const double GaussNewtonDamping = 0.55;

    /// <summary>
    /// Solves a 4-sided B-Spline surface matching the requested per-edge continuity (Free/G0/G1/G2),
    /// Collinear corner flow, Blend13/Blend24 interior bias, BlendType (Linear/Cubic),
    /// and Explicit/Auto structure controls.
    /// </summary>
    public static SquareSolveResult Solve(
        SquareBoundaryInput input,
        SquareParameters parameters,
        double positionTolerance = 0.001)
    {
        if (input == null)
            return Fail("Square boundary input cannot be null.");
        if (parameters == null)
            return Fail("Square parameters cannot be null.");

        var edges = new[] { input.Edge1, input.Edge2, input.Edge3, input.Edge4 };
        var hasSamples = new bool[4];
        var hasSurface = new bool[4];
        var effCont = new SquareEdgeContinuity[4];
        var warnings = new List<string>();

        int nonFreeCount = 0;
        for (int e = 0; e < 4; e++)
        {
            if (edges[e] == null)
                return Fail($"Boundary edge {e + 1} cannot be null.");

            hasSamples[e] = edges[e].Samples != null && edges[e].Samples.Length >= 2;
            hasSurface[e] = hasSamples[e] && Array.Exists(edges[e].Samples, s => s.HasSurface);

            var req = parameters.GetEdge(e).Continuity;
            effCont[e] = SquareParameters.ResolveEffectiveContinuity(req, hasSurface[e]);

            if (effCont[e] != SquareEdgeContinuity.Free)
            {
                if (!hasSamples[e])
                    return Fail($"Non-Free boundary edge {e + 1} must contain at least 2 samples.");
                nonFreeCount++;
            }
        }

        if (nonFreeCount < 2)
            return Fail("Square requires at least 2 non-Free boundaries.");

        int minUDeg = parameters.MinimumUDegree(hasSurface[3], hasSurface[1]);
        int minVDeg = parameters.MinimumVDegree(hasSurface[0], hasSurface[2]);

        if (parameters.ExplicitControl)
        {
            int uSpans = System.Math.Clamp(parameters.USpans, 1, MaxExplicitSpans);
            int vSpans = System.Math.Clamp(parameters.VSpans, 1, MaxExplicitSpans);
            int reqUDeg = System.Math.Clamp(parameters.UDegree, 1, 9);
            int reqVDeg = System.Math.Clamp(parameters.VDegree, 1, 9);

            int uDeg = System.Math.Max(reqUDeg, minUDeg);
            int vDeg = System.Math.Max(reqVDeg, minVDeg);

            if (uDeg > reqUDeg)
                warnings.Add($"U degree raised from {reqUDeg} to {uDeg} to satisfy Edge 2/4 continuity requirements.");
            if (vDeg > reqVDeg)
                warnings.Add($"V degree raised from {reqVDeg} to {vDeg} to satisfy Edge 1/3 continuity requirements.");

            return SolveFixedStructure(
                edges, hasSamples, effCont, parameters, uDeg, uSpans, vDeg, vSpans, warnings);
        }

        return SolveAutoRefined(
            edges, hasSamples, effCont, parameters, minUDeg, minVDeg, positionTolerance, warnings);
    }

    private static SquareSolveResult SolveAutoRefined(
        EdgeBoundaryInput[] edges,
        bool[] hasSamples,
        SquareEdgeContinuity[] effCont,
        SquareParameters parameters,
        int minUDeg,
        int minVDeg,
        double positionTolerance,
        List<string> warnings)
    {
        bool uRebuilt = (effCont[0] != SquareEdgeContinuity.Free && parameters.Edge1.Rebuild)
                     || (effCont[2] != SquareEdgeContinuity.Free && parameters.Edge3.Rebuild);
        bool vRebuilt = (effCont[1] != SquareEdgeContinuity.Free && parameters.Edge2.Rebuild)
                     || (effCont[3] != SquareEdgeContinuity.Free && parameters.Edge4.Rebuild);

        // Probe natural degree/spans from non-Free boundaries when Rebuild is off; rebuilt axes start at 1 span.
        InferAxisStructure(
            edges[0], effCont[0], parameters.Edge1.Rebuild,
            edges[2], effCont[2], parameters.Edge3.Rebuild,
            minUDeg, uRebuilt, out int baseUDeg, out int baseUSpans);

        InferAxisStructure(
            edges[3], effCont[3], parameters.Edge4.Rebuild,
            edges[1], effCont[1], parameters.Edge2.Rebuild,
            minVDeg, vRebuilt, out int baseVDeg, out int baseVSpans);

        double[] curUKnots = BSplineBasis.CreateClampedUniformKnots(baseUDeg, baseUSpans);
        double[] curVKnots = BSplineBasis.CreateClampedUniformKnots(baseVDeg, baseVSpans);

        var best = SolveFixedKnots(
            edges, hasSamples, effCont, parameters, baseUDeg, curUKnots, baseVDeg, curVKnots, warnings);
        if (!best.Success || best.Surface == null)
            return best;

        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        double bestScore = ComputeWorstToleranceScore(best, effCont, g0Tol, out bool uNeedsRefine, out bool vNeedsRefine);
        if (bestScore <= 1.0)
            return best;

        int maxNew = System.Math.Clamp(parameters.MaxNewSpans, 0, MaxAutoNewSpansLimit);
        int uInserted = 0;
        int vInserted = 0;
        var curResult = best;

        // Iterative Alias-style single-knot refinement bounded by MaxNewSpans per axis.
        while (bestScore > 1.0)
        {
            bool canInsertU = uNeedsRefine && uInserted < maxNew;
            bool canInsertV = vNeedsRefine && vInserted < maxNew;
            if (!canInsertU && !canInsertV)
                break;

            int curNU = curUKnots.Length - baseUDeg - 1;
            int curNV = curVKnots.Length - baseVDeg - 1;

            int nextNU = curNU + (canInsertU ? 1 : 0);
            int nextNV = curNV + (canInsertV ? 1 : 0);
            if (nextNU * nextNV > MaxAutoTotalCvs)
            {
                // If inserting on both axes exceeds CV cap, try inserting only on the worse axis if it fits.
                if (canInsertU && canInsertV)
                {
                    double uWorst = System.Math.Max(
                        EdgeToleranceRatio(curResult.Edge1Metrics, effCont[0], g0Tol),
                        EdgeToleranceRatio(curResult.Edge3Metrics, effCont[2], g0Tol));
                    double vWorst = System.Math.Max(
                        EdgeToleranceRatio(curResult.Edge2Metrics, effCont[1], g0Tol),
                        EdgeToleranceRatio(curResult.Edge4Metrics, effCont[3], g0Tol));

                    if (uWorst >= vWorst && (curNU + 1) * curNV <= MaxAutoTotalCvs)
                        canInsertV = false;
                    else if ((curNV + 1) * curNU <= MaxAutoTotalCvs)
                        canInsertU = false;
                    else
                        break;
                }
                else
                {
                    break;
                }
            }

            double[] nextUKnots = curUKnots;
            double[] nextVKnots = curVKnots;
            int nextUInserted = uInserted;
            int nextVInserted = vInserted;

            if (canInsertU)
            {
                double tWorstU = FindWorstAxisParameter(
                    curResult.Surface!, edges[0], SurfaceBoundarySide.SouthVMin, effCont[0],
                    edges[2], SurfaceBoundarySide.NorthVMax, effCont[2], g0Tol);
                double tInsU = ComputeInsertionKnot(curUKnots, baseUDeg, tWorstU, parameters.InsertAtMidpoint);
                nextUKnots = InsertSimpleKnot(curUKnots, tInsU);
                nextUInserted++;
            }

            if (canInsertV)
            {
                double tWorstV = FindWorstAxisParameter(
                    curResult.Surface!, edges[3], SurfaceBoundarySide.WestUMin, effCont[3],
                    edges[1], SurfaceBoundarySide.EastUMax, effCont[1], g0Tol);
                double tInsV = ComputeInsertionKnot(curVKnots, baseVDeg, tWorstV, parameters.InsertAtMidpoint);
                nextVKnots = InsertSimpleKnot(curVKnots, tInsV);
                nextVInserted++;
            }

            var cand = SolveFixedKnots(
                edges, hasSamples, effCont, parameters, baseUDeg, nextUKnots, baseVDeg, nextVKnots, warnings);
            if (!cand.Success || cand.Surface == null)
                break;

            double candScore = ComputeWorstToleranceScore(cand, effCont, g0Tol, out bool nextUNeeds, out bool nextVNeeds);

            curResult = cand;
            curUKnots = nextUKnots;
            curVKnots = nextVKnots;
            uInserted = nextUInserted;
            vInserted = nextVInserted;
            uNeedsRefine = nextUNeeds;
            vNeedsRefine = nextVNeeds;

            if (candScore < bestScore)
            {
                best = cand;
                bestScore = candScore;
            }

            if (candScore <= 1.0)
                return cand;
        }

        if (bestScore > 1.0 && ((uNeedsRefine && uInserted >= maxNew) || (vNeedsRefine && vInserted >= maxNew)))
        {
            var finalWarnings = new List<string>(best.Warnings.Count + 1);
            finalWarnings.AddRange(best.Warnings);
            finalWarnings.Add($"Continuity tolerance not met within Max. New Spans ({maxNew}).");
            return new SquareSolveResult
            {
                Success = best.Success,
                ErrorMessage = best.ErrorMessage,
                Surface = best.Surface,
                EffectiveUDegree = best.EffectiveUDegree,
                EffectiveUSpans = best.EffectiveUSpans,
                EffectiveVDegree = best.EffectiveVDegree,
                EffectiveVSpans = best.EffectiveVSpans,
                Edge1Metrics = best.Edge1Metrics,
                Edge2Metrics = best.Edge2Metrics,
                Edge3Metrics = best.Edge3Metrics,
                Edge4Metrics = best.Edge4Metrics,
                Warnings = finalWarnings.ToArray()
            };
        }

        return best;
    }

    private static double FindWorstAxisParameter(
        BSplineSurfaceData surface,
        EdgeBoundaryInput edgeA,
        SurfaceBoundarySide sideA,
        SquareEdgeContinuity contA,
        EdgeBoundaryInput edgeB,
        SurfaceBoundarySide sideB,
        SquareEdgeContinuity contB,
        double g0Tol)
    {
        FindWorstBoundaryParameter(surface, edgeA, sideA, contA, g0Tol, out double ratioA, out double tA);
        FindWorstBoundaryParameter(surface, edgeB, sideB, contB, g0Tol, out double ratioB, out double tB);
        return ratioA >= ratioB ? tA : tB;
    }

    private static void FindWorstBoundaryParameter(
        BSplineSurfaceData surface,
        EdgeBoundaryInput edge,
        SurfaceBoundarySide side,
        SquareEdgeContinuity cont,
        double g0Tol,
        out double worstRatio,
        out double worstT)
    {
        worstRatio = -1.0;
        worstT = 0.5;
        if (cont == SquareEdgeContinuity.Free || edge.Samples == null || edge.Samples.Length == 0)
            return;

        var canonical = AlignCanonicalizer.ToCanonical(surface, side, out _);
        foreach (var sample in edge.Samples)
        {
            double u = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
            BSplineBasis.EvaluateSurface(
                canonical, u, 0.0,
                out var p, out var su, out var sv, out _, out _, out var svv);

            double ratio = Vec3.Distance(p, sample.Position) / g0Tol;

            if (sample.HasSurface && cont >= SquareEdgeContinuity.G1)
            {
                double tanAngleDeg = 0.0;
                if (sv.TryUnitize(out var unitDep))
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
                        tanAngleDeg = System.Math.Max(tanAngleDeg, Vec3.AngleDegrees(bn, sample.SurfaceNormal));
                    }
                }
                ratio = System.Math.Max(ratio, tanAngleDeg / 0.1);

                if (cont >= SquareEdgeContinuity.G2)
                {
                    double svLenSq = sv.LengthSquared;
                    if (svLenSq > 1e-12 && sv.ProjectOntoPlane(sample.SurfaceNormal).TryUnitize(out var tanDir))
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

    private static double ComputeInsertionKnot(double[] knots, int degree, double tWorst, bool insertAtMidpoint)
    {
        int nCtrl = knots.Length - degree - 1;
        double uMin = knots[degree];
        double uMax = knots[nCtrl];
        double t = System.Math.Clamp(tWorst, uMin, uMax);

        int span = BSplineBasis.FindSpan(nCtrl, degree, knots, t);
        double lo = knots[span];
        double hi = knots[span + 1];
        double spanLen = hi - lo;

        if (spanLen <= 1e-12)
        {
            // Fallback to the widest non-degenerate knot span.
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

    private static double[] InsertSimpleKnot(double[] knots, double tIns)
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

    private static bool IsUniformClampedKnots(double[] knots, int degree, int spans)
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

    private static void InferAxisStructure(
        EdgeBoundaryInput edgeA,
        SquareEdgeContinuity contA,
        bool rebuildA,
        EdgeBoundaryInput edgeB,
        SquareEdgeContinuity contB,
        bool rebuildB,
        int minDegree,
        bool axisRebuilt,
        out int outDeg,
        out int outSpans)
    {
        if (axisRebuilt)
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, 5), 1, 9);
            outSpans = 1;
            return;
        }

        int degA = 0, spansA = 0, degB = 0, spansB = 0;
        bool hasA = contA != SquareEdgeContinuity.Free && !rebuildA && TryProbeBoundaryStructure(edgeA, out degA, out spansA);
        bool hasB = contB != SquareEdgeContinuity.Free && !rebuildB && TryProbeBoundaryStructure(edgeB, out degB, out spansB);

        if (hasA && hasB)
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, System.Math.Max(degA, degB)), 1, 9);
            outSpans = System.Math.Clamp(System.Math.Max(spansA, spansB), 1, MaxAutoInitialSpans);
        }
        else if (hasA)
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, degA), 1, 9);
            outSpans = System.Math.Clamp(spansA, 1, MaxAutoInitialSpans);
        }
        else if (hasB)
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, degB), 1, 9);
            outSpans = System.Math.Clamp(spansB, 1, MaxAutoInitialSpans);
        }
        else
        {
            outDeg = System.Math.Clamp(System.Math.Max(minDegree, 5), 1, 9);
            outSpans = 1;
        }
    }

    private static bool TryProbeBoundaryStructure(EdgeBoundaryInput edge, out int deg, out int spans)
    {
        if (edge.UntrimmedStrip != null &&
            edge.UntrimmedStrip.IsAlongUniform &&
            edge.UntrimmedStrip.AlongDegree >= 1 &&
            edge.UntrimmedStrip.AlongSpans >= 1 &&
            edge.UntrimmedStrip.Row0.Length == edge.UntrimmedStrip.AlongDegree + edge.UntrimmedStrip.AlongSpans)
        {
            deg = edge.UntrimmedStrip.AlongDegree;
            spans = edge.UntrimmedStrip.AlongSpans;
            return true;
        }

        if (edge.ExactCurve != null &&
            edge.ExactCurve.IsUniform &&
            edge.ExactCurve.Degree >= 1 &&
            edge.ExactCurve.Spans >= 1 &&
            edge.ExactCurve.ControlPoints.Length == edge.ExactCurve.Degree + edge.ExactCurve.Spans)
        {
            deg = edge.ExactCurve.Degree;
            spans = edge.ExactCurve.Spans;
            return true;
        }

        deg = 0;
        spans = 0;
        return false;
    }

    private static double ComputeWorstToleranceScore(
        SquareSolveResult result,
        SquareEdgeContinuity[] effCont,
        double g0Tol,
        out bool uNeedsRefine,
        out bool vNeedsRefine)
    {
        double s0 = EdgeToleranceRatio(result.Edge1Metrics, effCont[0], g0Tol);
        double s1 = EdgeToleranceRatio(result.Edge2Metrics, effCont[1], g0Tol);
        double s2 = EdgeToleranceRatio(result.Edge3Metrics, effCont[2], g0Tol);
        double s3 = EdgeToleranceRatio(result.Edge4Metrics, effCont[3], g0Tol);

        uNeedsRefine = s0 > 1.0 || s2 > 1.0;
        vNeedsRefine = s1 > 1.0 || s3 > 1.0;
        return System.Math.Max(System.Math.Max(s0, s1), System.Math.Max(s2, s3));
    }

    private static double EdgeToleranceRatio(BoundaryContinuityMetrics m, SquareEdgeContinuity cont, double g0Tol)
    {
        if (cont == SquareEdgeContinuity.Free)
            return 0.0;

        double ratio = m.MaxPositionError / g0Tol;
        if (cont >= SquareEdgeContinuity.G1)
            ratio = System.Math.Max(ratio, m.MaxTangentAngleDeg / 0.1);
        if (cont >= SquareEdgeContinuity.G2 && m.MaxCurvatureAbsoluteError > FlatCurvatureAbsoluteTolerance)
            ratio = System.Math.Max(ratio, m.MaxCurvatureAliasError / 0.05);
        return ratio;
    }

    private static SquareSolveResult SolveFixedStructure(
        EdgeBoundaryInput[] edges,
        bool[] hasSamples,
        SquareEdgeContinuity[] effCont,
        SquareParameters parameters,
        int uDeg,
        int uSpans,
        int vDeg,
        int vSpans,
        List<string> warnings)
    {
        var uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
        var vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);
        return SolveFixedKnots(edges, hasSamples, effCont, parameters, uDeg, uKnots, vDeg, vKnots, warnings);
    }

    private static SquareSolveResult SolveFixedKnots(
        EdgeBoundaryInput[] edges,
        bool[] hasSamples,
        SquareEdgeContinuity[] effCont,
        SquareParameters parameters,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots,
        List<string> warnings)
    {
        int nU = uKnots.Length - uDeg - 1;
        int nV = vKnots.Length - vDeg - 1;
        int uSpans = nU - uDeg;
        int vSpans = nV - vDeg;
        bool uUniform = IsUniformClampedKnots(uKnots, uDeg, uSpans);
        bool vUniform = IsUniformClampedKnots(vKnots, vDeg, vSpans);

        var grevilleU = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, uKnots);
        var grevilleV = BSplineBasis.ComputeGrevilleAbscissae(nV, vDeg, vKnots);

        double blend13 = System.Math.Clamp(parameters.Blend13, 0.0, 1.0);
        double blend24 = System.Math.Clamp(parameters.Blend24, 0.0, 1.0);

        // Stage 2: Fit non-Free outer boundaries (and soft references for Free edges that carry samples),
        // then construct the Linear (Coons-Gordon) or Cubic (Coons-Hermite) initial CV net.
        var cps = new Vec3[nU, nV];
        var locked = new bool[nU, nV];

        bool active1 = effCont[0] != SquareEdgeContinuity.Free;
        bool active2 = effCont[1] != SquareEdgeContinuity.Free;
        bool active3 = effCont[2] != SquareEdgeContinuity.Free;
        bool active4 = effCont[3] != SquareEdgeContinuity.Free;

        bool hasRef1 = active1 || hasSamples[0];
        bool hasRef2 = active2 || hasSamples[1];
        bool hasRef3 = active3 || hasSamples[2];
        bool hasRef4 = active4 || hasSamples[3];

        // Resolve shared corners cleanly: active edges take priority; Free edges with samples supply fallback corners.
        Vec3 cSW = ResolveCorner(active1, hasRef1, GetEndpoint(edges[0], hasRef1, atEnd: false), active4, hasRef4, GetEndpoint(edges[3], hasRef4, atEnd: false));
        Vec3 cSE = ResolveCorner(active1, hasRef1, GetEndpoint(edges[0], hasRef1, atEnd: true), active2, hasRef2, GetEndpoint(edges[1], hasRef2, atEnd: false));
        Vec3 cNE = ResolveCorner(active3, hasRef3, GetEndpoint(edges[2], hasRef3, atEnd: true), active2, hasRef2, GetEndpoint(edges[1], hasRef2, atEnd: true));
        Vec3 cNW = ResolveCorner(active3, hasRef3, GetEndpoint(edges[2], hasRef3, atEnd: false), active4, hasRef4, GetEndpoint(edges[3], hasRef4, atEnd: true));

        var freeEdgeRefs = new Vec3[]?[4];

        if (hasRef1)
        {
            var row = FitBoundaryCurve(edges[0], cSW, cSE, uDeg, uSpans, uKnots, uUniform, parameters.Edge1.Rebuild);
            for (int i = 0; i < nU; i++)
            {
                cps[i, 0] = row[i];
                if (active1) locked[i, 0] = true;
            }
            if (!active1) freeEdgeRefs[0] = row;
        }

        if (hasRef3)
        {
            var row = FitBoundaryCurve(edges[2], cNW, cNE, uDeg, uSpans, uKnots, uUniform, parameters.Edge3.Rebuild);
            for (int i = 0; i < nU; i++)
            {
                cps[i, nV - 1] = row[i];
                if (active3) locked[i, nV - 1] = true;
            }
            if (!active3) freeEdgeRefs[2] = row;
        }

        if (hasRef4)
        {
            var col = FitBoundaryCurve(edges[3], cSW, cNW, vDeg, vSpans, vKnots, vUniform, parameters.Edge4.Rebuild);
            for (int j = 0; j < nV; j++)
            {
                cps[0, j] = col[j];
                if (active4) locked[0, j] = true;
            }
            if (!active4) freeEdgeRefs[3] = col;
        }

        if (hasRef2)
        {
            var col = FitBoundaryCurve(edges[1], cSE, cNE, vDeg, vSpans, vKnots, vUniform, parameters.Edge2.Rebuild);
            for (int j = 0; j < nV; j++)
            {
                cps[nU - 1, j] = col[j];
                if (active2) locked[nU - 1, j] = true;
            }
            if (!active2) freeEdgeRefs[1] = col;
        }

        // Compute warped Greville coordinates for Blend13 (v: 0=Edge1, 1=Edge3) and Blend24 (u: 0=Edge4, 1=Edge2).
        var warpedU = new double[nU];
        for (int i = 0; i < nU; i++)
            warpedU[i] = WarpBlend(grevilleU[i], 1.0 - blend24);

        var warpedV = new double[nV];
        for (int j = 0; j < nV; j++)
            warpedV[j] = WarpBlend(grevilleV[j], blend13);

        if (parameters.BlendType == SquareBlendType.Cubic)
        {
            double inf13 = System.Math.Clamp(parameters.Influence13, 0.0, 1.0);
            double inf24 = System.Math.Clamp(parameters.Influence24, 0.0, 1.0);
            InitializeCubicHermiteNet(
                cps, edges, effCont, hasRef1, hasRef2, hasRef3, hasRef4,
                grevilleU, grevilleV, warpedU, warpedV, inf13, inf24);
        }
        else
        {
            InitializeCoonsGordonNet(cps, hasRef1, hasRef2, hasRef3, hasRef4, grevilleU, grevilleV, warpedU, warpedV);
        }

        // Stage 3: Decoupled 2-stage coupled 4-edge SPD optimization (Stage 3a G1 baseline -> Stage 3b damped G2).
        bool solvedOk = OptimizeCoupledSpd(
            cps, locked, edges, effCont, freeEdgeRefs, parameters,
            uDeg, uSpans, uKnots, vDeg, vSpans, vKnots,
            grevilleU, grevilleV, warpedU, warpedV);

        if (!solvedOk)
            return Fail("Coupled Square linear system failed to produce finite control points.");

        var surface = new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps,
            Weights = null
        };

        // Stage 4: Evaluate 4-edge continuity metrics.
        var m1 = active1
            ? ContinuityAnalyzer.AnalyzeSingleBoundary(surface, edges[0].Samples, SurfaceBoundarySide.SouthVMin)
            : new BoundaryContinuityMetrics();
        var m2 = active2
            ? ContinuityAnalyzer.AnalyzeSingleBoundary(surface, edges[1].Samples, SurfaceBoundarySide.EastUMax)
            : new BoundaryContinuityMetrics();
        var m3 = active3
            ? ContinuityAnalyzer.AnalyzeSingleBoundary(surface, edges[2].Samples, SurfaceBoundarySide.NorthVMax)
            : new BoundaryContinuityMetrics();
        var m4 = active4
            ? ContinuityAnalyzer.AnalyzeSingleBoundary(surface, edges[3].Samples, SurfaceBoundarySide.WestUMin)
            : new BoundaryContinuityMetrics();

        return new SquareSolveResult
        {
            Success = true,
            Surface = surface,
            EffectiveUDegree = uDeg,
            EffectiveUSpans = uSpans,
            EffectiveVDegree = vDeg,
            EffectiveVSpans = vSpans,
            Edge1Metrics = m1,
            Edge2Metrics = m2,
            Edge3Metrics = m3,
            Edge4Metrics = m4,
            Warnings = warnings.Count == 0 ? Array.Empty<string>() : warnings.ToArray()
        };
    }

    private static Vec3 GetEndpoint(EdgeBoundaryInput edge, bool hasSamples, bool atEnd)
    {
        if (!hasSamples || edge.Samples == null || edge.Samples.Length == 0)
            return Vec3.Zero;
        return atEnd ? edge.Samples[^1].Position : edge.Samples[0].Position;
    }

    private static Vec3 ResolveCorner(
        bool activeA, bool hasRefA, Vec3 pA,
        bool activeB, bool hasRefB, Vec3 pB)
    {
        if (activeA && activeB)
            return (pA + pB) * 0.5;
        if (activeA)
            return pA;
        if (activeB)
            return pB;
        if (hasRefA && hasRefB)
            return (pA + pB) * 0.5;
        if (hasRefA)
            return pA;
        if (hasRefB)
            return pB;
        return Vec3.Zero;
    }

    private static Vec3[] FitBoundaryCurve(
        EdgeBoundaryInput edge,
        Vec3 pStart,
        Vec3 pEnd,
        int deg,
        int spans,
        double[] knots,
        bool isUniform,
        bool rebuild)
    {
        // Exact CV-to-CV fast path only when Rebuild is disabled, knots are uniform, and endpoints match corners.
        if (!rebuild && isUniform && TryExtractExactBoundaryCvs(edge, pStart, pEnd, deg, spans, out var exactCvs))
            return exactCvs;

        var samples = edge.Samples;
        var tParams = new double[samples.Length];
        var pts = new Vec3[samples.Length];
        for (int i = 0; i < samples.Length; i++)
        {
            tParams[i] = System.Math.Clamp(samples[i].NormalizedU, 0.0, 1.0);
            pts[i] = samples[i].Position;
        }

        // Pin start and end exactly to the stitched corner positions.
        pts[0] = pStart;
        pts[^1] = pEnd;

        if (rebuild)
        {
            // Recompute uniform cumulative 3D chord-length parameterization and apply clean smoothing.
            tParams[0] = 0.0;
            double totalLen = 0.0;
            for (int i = 1; i < pts.Length; i++)
            {
                totalLen += Vec3.Distance(pts[i - 1], pts[i]);
                tParams[i] = totalLen;
            }

            if (totalLen > 1e-12)
            {
                for (int i = 1; i < pts.Length - 1; i++)
                    tParams[i] /= totalLen;
                tParams[^1] = 1.0;
            }
            else
            {
                for (int i = 0; i < pts.Length; i++)
                    tParams[i] = (double)i / (pts.Length - 1);
            }

            return BSplineBasis.FitCurvePinnedEnds(tParams, pts, deg, knots, fairingWeight: 2e-5, autoD3Weight: 1e-4);
        }

        double autoD3 = deg >= 6 ? 1e-7 : 0.0;
        return BSplineBasis.FitCurvePinnedEnds(tParams, pts, deg, knots, fairingWeight: 0.0, autoD3Weight: autoD3);
    }

    private static bool TryExtractExactBoundaryCvs(
        EdgeBoundaryInput edge,
        Vec3 pStart,
        Vec3 pEnd,
        int targetDeg,
        int targetSpans,
        out Vec3[] result)
    {
        const double cornerTol = 1e-6;

        if (edge.UntrimmedStrip != null &&
            edge.UntrimmedStrip.IsAlongUniform &&
            edge.UntrimmedStrip.Row0.Length == edge.UntrimmedStrip.AlongDegree + edge.UntrimmedStrip.AlongSpans)
        {
            var row0 = edge.UntrimmedStrip.Row0;
            if (Vec3.Distance(row0[0], pStart) <= cornerTol && Vec3.Distance(row0[^1], pEnd) <= cornerTol)
            {
                if (edge.UntrimmedStrip.AlongDegree == targetDeg && edge.UntrimmedStrip.AlongSpans == targetSpans)
                {
                    result = (Vec3[])row0.Clone();
                    result[0] = pStart;
                    result[^1] = pEnd;
                    return true;
                }

                if (edge.UntrimmedStrip.AlongSpans == 1 && targetSpans == 1 && edge.UntrimmedStrip.AlongDegree < targetDeg)
                {
                    result = BSplineBasis.ElevateBezierDegree(row0, targetDeg);
                    result[0] = pStart;
                    result[^1] = pEnd;
                    return true;
                }
            }
        }

        if (edge.ExactCurve != null &&
            edge.ExactCurve.IsUniform &&
            edge.ExactCurve.ControlPoints.Length == edge.ExactCurve.Degree + edge.ExactCurve.Spans)
        {
            var ctrl = edge.ExactCurve.ControlPoints;
            if (Vec3.Distance(ctrl[0], pStart) <= cornerTol && Vec3.Distance(ctrl[^1], pEnd) <= cornerTol)
            {
                if (edge.ExactCurve.Degree == targetDeg && edge.ExactCurve.Spans == targetSpans)
                {
                    result = (Vec3[])ctrl.Clone();
                    result[0] = pStart;
                    result[^1] = pEnd;
                    return true;
                }

                if (edge.ExactCurve.Spans == 1 && targetSpans == 1 && edge.ExactCurve.Degree < targetDeg)
                {
                    result = BSplineBasis.ElevateBezierDegree(ctrl, targetDeg);
                    result[0] = pStart;
                    result[^1] = pEnd;
                    return true;
                }
            }
        }

        result = Array.Empty<Vec3>();
        return false;
    }

    /// <summary>
    /// Smooth C-infinity Mobius parameter warp on [0, 1] satisfying w(0)=0, w(1)=1, and w(t; 0.5)=t.
    /// Maps user blend [0.0, 1.0] smoothly into effective Mobius bias [0.25, 0.75] so extreme slider
    /// positions shift interior CVs strongly without pinching boundary tangent rows or degrading G1/G2.
    /// </summary>
    private static double WarpBlend(double t, double blend)
    {
        t = System.Math.Clamp(t, 0.0, 1.0);
        blend = System.Math.Clamp(blend, 0.0, 1.0);
        if (System.Math.Abs(blend - 0.5) < 1e-12)
            return t;

        double effBlend = 0.25 + 0.5 * blend;
        double num = effBlend * t;
        double den = (1.0 - effBlend) * (1.0 - t) + num;
        return den > 1e-15 ? num / den : t;
    }

    private static void InitializeCoonsGordonNet(
        Vec3[,] cps,
        bool hasRef1,
        bool hasRef2,
        bool hasRef3,
        bool hasRef4,
        double[] grevilleU,
        double[] grevilleV,
        double[] wu,
        double[] wv,
        double influence13 = 1.0,
        double influence24 = 1.0)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);

        int refCount = (hasRef1 ? 1 : 0) + (hasRef2 ? 1 : 0) + (hasRef3 ? 1 : 0) + (hasRef4 ? 1 : 0);

        if (refCount == 2)
        {
            // Two opposite edges populated (2-sided ruled surface).
            if (hasRef1 && hasRef3)
            {
                for (int i = 0; i < nU; i++)
                    for (int j = 1; j < nV - 1; j++)
                        cps[i, j] = cps[i, 0] * (1.0 - wv[j]) + cps[i, nV - 1] * wv[j];
                return;
            }

            if (hasRef4 && hasRef2)
            {
                for (int i = 1; i < nU - 1; i++)
                    for (int j = 0; j < nV; j++)
                        cps[i, j] = cps[0, j] * (1.0 - wu[i]) + cps[nU - 1, j] * wu[i];
                return;
            }

            // Two adjacent edges populated (translational surface: C_u + C_v - Corner).
            if (hasRef1 && hasRef4)
            {
                Vec3 c00 = cps[0, 0];
                for (int i = 1; i < nU; i++)
                    for (int j = 1; j < nV; j++)
                        cps[i, j] = cps[i, 0] + cps[0, j] - c00;
                return;
            }

            if (hasRef1 && hasRef2)
            {
                Vec3 c10 = cps[nU - 1, 0];
                for (int i = 0; i < nU - 1; i++)
                    for (int j = 1; j < nV; j++)
                        cps[i, j] = cps[i, 0] + cps[nU - 1, j] - c10;
                return;
            }

            if (hasRef3 && hasRef4)
            {
                Vec3 c01 = cps[0, nV - 1];
                for (int i = 1; i < nU; i++)
                    for (int j = 0; j < nV - 1; j++)
                        cps[i, j] = cps[i, nV - 1] + cps[0, j] - c01;
                return;
            }

            if (hasRef3 && hasRef2)
            {
                Vec3 c11 = cps[nU - 1, nV - 1];
                for (int i = 0; i < nU - 1; i++)
                    for (int j = 0; j < nV - 1; j++)
                        cps[i, j] = cps[i, nV - 1] + cps[nU - 1, j] - c11;
                return;
            }
        }

        // If 1 edge lacks reference samples, complete it via translational interpolation from its neighbors.
        if (!hasRef1)
        {
            for (int i = 1; i < nU - 1; i++)
                cps[i, 0] = cps[i, nV - 1]
                    + (cps[0, 0] - cps[0, nV - 1]) * (1.0 - grevilleU[i])
                    + (cps[nU - 1, 0] - cps[nU - 1, nV - 1]) * grevilleU[i];
        }
        else if (!hasRef3)
        {
            for (int i = 1; i < nU - 1; i++)
                cps[i, nV - 1] = cps[i, 0]
                    + (cps[0, nV - 1] - cps[0, 0]) * (1.0 - grevilleU[i])
                    + (cps[nU - 1, nV - 1] - cps[nU - 1, 0]) * grevilleU[i];
        }
        else if (!hasRef4)
        {
            for (int j = 1; j < nV - 1; j++)
                cps[0, j] = cps[nU - 1, j]
                    + (cps[0, 0] - cps[nU - 1, 0]) * (1.0 - grevilleV[j])
                    + (cps[0, nV - 1] - cps[nU - 1, nV - 1]) * grevilleV[j];
        }
        else if (!hasRef2)
        {
            for (int j = 1; j < nV - 1; j++)
                cps[nU - 1, j] = cps[0, j]
                    + (cps[nU - 1, 0] - cps[0, 0]) * (1.0 - grevilleV[j])
                    + (cps[nU - 1, nV - 1] - cps[0, nV - 1]) * grevilleV[j];
        }

        // 1. Construct exact unwarped discrete Coons-Gordon interior net on Greville abscissae.
        Vec3 p00 = cps[0, 0];
        Vec3 p10 = cps[nU - 1, 0];
        Vec3 p01 = cps[0, nV - 1];
        Vec3 p11 = cps[nU - 1, nV - 1];

        for (int i = 1; i < nU - 1; i++)
        {
            double a = grevilleU[i];
            double oma = 1.0 - a;
            for (int j = 1; j < nV - 1; j++)
            {
                double b = grevilleV[j];
                double omb = 1.0 - b;

                Vec3 ruledV = cps[i, 0] * omb + cps[i, nV - 1] * b;
                Vec3 ruledU = cps[0, j] * oma + cps[nU - 1, j] * a;
                Vec3 bilinear = p00 * (oma * omb) + p10 * (a * omb) + p01 * (oma * b) + p11 * (a * b);
                Vec3 shape13 = ruledV - bilinear;
                Vec3 shape24 = ruledU - bilinear;
                cps[i, j] = bilinear + shape13 * influence13 + shape24 * influence24;
            }
        }

        // 2. When Blend13 or Blend24 is non-symmetric, re-evaluate interior CVs along the Coons net
        //    at warped coordinates (wu[i], wv[j]) so interior CVs shift smoothly without flattening the 3D bulge.
        bool needsWarp = false;
        for (int i = 1; i < nU - 1 && !needsWarp; i++)
            if (System.Math.Abs(wu[i] - grevilleU[i]) > 1e-9) needsWarp = true;
        for (int j = 1; j < nV - 1 && !needsWarp; j++)
            if (System.Math.Abs(wv[j] - grevilleV[j]) > 1e-9) needsWarp = true;

        if (!needsWarp)
            return;

        var baseCoons = (Vec3[,])cps.Clone();
        for (int i = 1; i < nU - 1; i++)
        {
            FindBracket(grevilleU, wu[i], out int i0, out int i1, out double tu);
            for (int j = 1; j < nV - 1; j++)
            {
                FindBracket(grevilleV, wv[j], out int j0, out int j1, out double tv);
                Vec3 c0 = Vec3.Lerp(baseCoons[i0, j0], baseCoons[i1, j0], tu);
                Vec3 c1 = Vec3.Lerp(baseCoons[i0, j1], baseCoons[i1, j1], tu);
                cps[i, j] = Vec3.Lerp(c0, c1, tv);
            }
        }
    }

    /// <summary>
    /// Builds a Coons-Hermite interior prior incorporating boundary cross-tangent ribbons (cubic Hermite basis
    /// for G1/G2 edges) and clamped normal curvature ribbons (quintic Hermite basis for G2 edges),
    /// modulated by Blend13/Blend24 warped coordinates so Cubic produces a fuller, smoother interior than Linear.
    /// Restricts Influence13/Influence24 strictly to Row 3+ CVs (2 &lt;= i &lt;= nU-3, 2 &lt;= j &lt;= nV-3) so the
    /// outer boundary and entire 2nd CV ring remain untouched at their full (1.0, 1.0) baseline.
    /// </summary>
    private static void InitializeCubicHermiteNet(
        Vec3[,] cps,
        EdgeBoundaryInput[] edges,
        SquareEdgeContinuity[] effCont,
        bool hasRef1,
        bool hasRef2,
        bool hasRef3,
        bool hasRef4,
        double[] grevilleU,
        double[] grevilleV,
        double[] wu,
        double[] wv,
        double inf13,
        double inf24)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);

        bool applyInfluence = nU >= 5 && nV >= 5 && (inf13 < 1.0 - 1e-12 || inf24 < 1.0 - 1e-12);
        Vec3[,]? boundarySnapshot = applyInfluence ? (Vec3[,])cps.Clone() : null;

        // 1. Compute full (1.0, 1.0) baseline Coons-Hermite net into cps.
        BuildCubicHermiteNet(
            cps, edges, effCont, hasRef1, hasRef2, hasRef3, hasRef4,
            grevilleU, grevilleV, wu, wv, inf13: 1.0, inf24: 1.0);

        if (!applyInfluence || boundarySnapshot == null)
            return;

        // 2. Compute (inf13, inf24)-weighted Coons-Hermite net and copy ONLY Row 3+ CVs
        //    (2 <= i <= nU - 3 && 2 <= j <= nV - 3), protecting the entire 2nd CV ring.
        BuildCubicHermiteNet(
            boundarySnapshot, edges, effCont, hasRef1, hasRef2, hasRef3, hasRef4,
            grevilleU, grevilleV, wu, wv, inf13, inf24);

        for (int i = 2; i <= nU - 3; i++)
        {
            for (int j = 2; j <= nV - 3; j++)
            {
                cps[i, j] = boundarySnapshot[i, j];
            }
        }
    }

    private static void BuildCubicHermiteNet(
        Vec3[,] cps,
        EdgeBoundaryInput[] edges,
        SquareEdgeContinuity[] effCont,
        bool hasRef1,
        bool hasRef2,
        bool hasRef3,
        bool hasRef4,
        double[] grevilleU,
        double[] grevilleV,
        double[] wu,
        double[] wv,
        double inf13,
        double inf24)
    {
        // Start from the influence-weighted Coons-Gordon base net (already handles Free edges and Blend13/Blend24 warping).
        InitializeCoonsGordonNet(cps, hasRef1, hasRef2, hasRef3, hasRef4, grevilleU, grevilleV, wu, wv, inf13, inf24);

        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        if (nU < 3 || nV < 3)
            return;

        double patchScale = ComputeCharacteristicScale(cps);
        double maxOffset = 0.35 * patchScale;

        // Compute excess cross-tangents (D - chord) and clamped curvature vectors along V (from Edge 1 & Edge 3)
        // and along U (from Edge 4 & Edge 2).
        var dVStartExcess = new Vec3[nU];
        var dVEndExcess = new Vec3[nU];
        var curvVStart = new Vec3[nU];
        var curvVEnd = new Vec3[nU];

        for (int i = 0; i < nU; i++)
        {
            Vec3 chordV = cps[i, nV - 1] - cps[i, 0];
            double chordLen = chordV.Length;
            if (chordLen <= 1e-8)
                continue;

            if (effCont[0] >= SquareEdgeContinuity.G1)
            {
                var s1 = EvaluateEdgeSample(edges[0], grevilleU[i]);
                if (s1.HasSurface)
                {
                    Vec3 d0 = ComputeClampedRibbonTangent(chordV, chordLen, s1, out double d0Len);
                    dVStartExcess[i] = d0 - chordV;
                    if (effCont[0] == SquareEdgeContinuity.G2)
                        curvVStart[i] = ComputeClampedCurvatureRibbon(d0, d0Len, chordLen, s1);
                }
            }

            if (effCont[2] >= SquareEdgeContinuity.G1)
            {
                var s3 = EvaluateEdgeSample(edges[2], grevilleU[i]);
                if (s3.HasSurface)
                {
                    // Edge 3 inward direction is -v, so parametric +v derivative at v=1 is -dInward.
                    Vec3 dInward = ComputeClampedRibbonTangent(-chordV, chordLen, s3, out double dInLen);
                    dVEndExcess[i] = (-dInward) - chordV;
                    if (effCont[2] == SquareEdgeContinuity.G2)
                        curvVEnd[i] = ComputeClampedCurvatureRibbon(dInward, dInLen, chordLen, s3);
                }
            }
        }

        var dUStartExcess = new Vec3[nV];
        var dUEndExcess = new Vec3[nV];
        var curvUStart = new Vec3[nV];
        var curvUEnd = new Vec3[nV];

        for (int j = 0; j < nV; j++)
        {
            Vec3 chordU = cps[nU - 1, j] - cps[0, j];
            double chordLen = chordU.Length;
            if (chordLen <= 1e-8)
                continue;

            if (effCont[3] >= SquareEdgeContinuity.G1)
            {
                var s4 = EvaluateEdgeSample(edges[3], grevilleV[j]);
                if (s4.HasSurface)
                {
                    Vec3 d0 = ComputeClampedRibbonTangent(chordU, chordLen, s4, out double d0Len);
                    dUStartExcess[j] = d0 - chordU;
                    if (effCont[3] == SquareEdgeContinuity.G2)
                        curvUStart[j] = ComputeClampedCurvatureRibbon(d0, d0Len, chordLen, s4);
                }
            }

            if (effCont[1] >= SquareEdgeContinuity.G1)
            {
                var s2 = EvaluateEdgeSample(edges[1], grevilleV[j]);
                if (s2.HasSurface)
                {
                    Vec3 dInward = ComputeClampedRibbonTangent(-chordU, chordLen, s2, out double dInLen);
                    dUEndExcess[j] = (-dInward) - chordU;
                    if (effCont[1] == SquareEdgeContinuity.G2)
                        curvUEnd[j] = ComputeClampedCurvatureRibbon(dInward, dInLen, chordLen, s2);
                }
            }
        }

        // Apply Boolean-sum Coons-Hermite excess offset to interior CVs.
        for (int i = 1; i < nU - 1; i++)
        {
            double a = wu[i];
            double oma = 1.0 - a;
            double h10U = a * oma * oma;
            double h11U = -a * a * oma;
            double q0U = 0.5 * a * a * oma * oma * oma;
            double q1U = 0.5 * a * a * a * oma * oma;

            for (int j = 1; j < nV - 1; j++)
            {
                double b = wv[j];
                double omb = 1.0 - b;
                double h10V = b * omb * omb;
                double h11V = -b * b * omb;
                double q0V = 0.5 * b * b * omb * omb * omb;
                double q1V = 0.5 * b * b * b * omb * omb;

                Vec3 deltaV = dVStartExcess[i] * h10V + dVEndExcess[i] * h11V
                            + curvVStart[i] * q0V + curvVEnd[i] * q1V;
                Vec3 deltaU = dUStartExcess[j] * h10U + dUEndExcess[j] * h11U
                            + curvUStart[j] * q0U + curvUEnd[j] * q1U;

                // Subtract corner-interpolated V-excess so U and V Hermite ribbons do not double-count near corners.
                Vec3 deltaVStart = dVStartExcess[0] * h10V + dVEndExcess[0] * h11V
                                 + curvVStart[0] * q0V + curvVEnd[0] * q1V;
                Vec3 deltaVEnd = dVStartExcess[nU - 1] * h10V + dVEndExcess[nU - 1] * h11V
                               + curvVStart[nU - 1] * q0V + curvVEnd[nU - 1] * q1V;
                Vec3 cornerBlend = deltaVStart * oma + deltaVEnd * a;

                Vec3 totalDelta = deltaV * inf13 + deltaU * inf24 - cornerBlend * (inf13 * inf24);
                double deltaLen = totalDelta.Length;
                if (deltaLen > maxOffset)
                    totalDelta *= (maxOffset / deltaLen);

                cps[i, j] += totalDelta;
            }
        }
    }

    private static Vec3 ComputeClampedRibbonTangent(Vec3 inwardChord, double chordLen, in EdgeSample sample, out double clampedLen)
    {
        Vec3 tan = inwardChord.ProjectOntoPlane(sample.SurfaceNormal);
        double inward = Vec3.Dot(tan, sample.CrossTangent);
        double minInward = 0.20 * chordLen;
        if (inward < minInward)
            tan += sample.CrossTangent * (minInward - inward);

        double len = tan.Length;
        double minLen = 0.35 * chordLen;
        double maxLen = 1.35 * chordLen;
        if (len > 1e-12)
        {
            clampedLen = System.Math.Clamp(len, minLen, maxLen);
            return tan * (clampedLen / len);
        }

        clampedLen = chordLen;
        return sample.CrossTangent * chordLen;
    }

    private static Vec3 ComputeClampedCurvatureRibbon(Vec3 inwardTan, double tanLen, double chordLen, in EdgeSample sample)
    {
        Vec3 dir = tanLen > 1e-12 ? inwardTan / tanLen : sample.CrossTangent;
        double kappa = sample.NormalCurvatureAlong(dir);
        double amp = System.Math.Clamp(kappa * tanLen * tanLen, -0.15 * chordLen, 0.15 * chordLen);
        return sample.SurfaceNormal * amp;
    }

    private static void FindBracket(double[] grid, double value, out int lo, out int hi, out double frac)
    {
        int n = grid.Length;
        if (value <= grid[0])
        {
            lo = 0; hi = 0; frac = 0.0;
            return;
        }
        if (value >= grid[n - 1])
        {
            lo = n - 1; hi = n - 1; frac = 0.0;
            return;
        }

        lo = 0;
        hi = n - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (grid[mid] <= value)
                lo = mid;
            else
                hi = mid;
        }

        double span = grid[hi] - grid[lo];
        frac = span > 1e-14 ? System.Math.Clamp((value - grid[lo]) / span, 0.0, 1.0) : 0.0;
    }

    private static bool OptimizeCoupledSpd(
        Vec3[,] cps,
        bool[,] locked,
        EdgeBoundaryInput[] edges,
        SquareEdgeContinuity[] effCont,
        Vec3[]?[] freeEdgeRefs,
        SquareParameters parameters,
        int uDeg,
        int uSpans,
        double[] uKnots,
        int vDeg,
        int vSpans,
        double[] vKnots,
        double[] grevilleU,
        double[] grevilleV,
        double[] warpedU,
        double[] warpedV)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);

        // Assign contiguous unknown indices [0 .. freeCount-1] to all non-locked CVs.
        var varIndex = new int[nU, nV];
        var freeU = new List<int>(nU * nV);
        var freeV = new List<int>(nU * nV);

        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                if (locked[i, j])
                {
                    varIndex[i, j] = -1;
                }
                else
                {
                    varIndex[i, j] = freeU.Count;
                    freeU.Add(i);
                    freeV.Add(j);
                }
            }
        }

        int freeCount = freeU.Count;
        if (freeCount == 0)
            return ValidateFinite(cps);

        int dim = 3 * freeCount;
        var priorCps = (Vec3[,])cps.Clone();

        // Precompute exact inward boundary derivative coefficients at BOTH start and end of U and V
        // so asymmetric non-uniform knot vectors have exact G1/G2 derivatives on all 4 sides.
        BSplineBasis.EvaluateStartDerivativeCoefficients(nU, uDeg, uKnots, out double uStartC11, out double uStartC21, out double uStartC22);
        BSplineBasis.EvaluateEndDerivativeCoefficients(nU, uDeg, uKnots, out double uEndC11, out double uEndC21, out double uEndC22);
        BSplineBasis.EvaluateStartDerivativeCoefficients(nV, vDeg, vKnots, out double vStartC11, out double vStartC21, out double vStartC22);
        BSplineBasis.EvaluateEndDerivativeCoefficients(nV, vDeg, vKnots, out double vEndC11, out double vEndC21, out double vEndC22);

        double[] edgeC11 = { vStartC11, uEndC11, vEndC11, uStartC11 };
        double[] edgeC21 = { vStartC21, uEndC21, vEndC21, uStartC21 };
        double[] edgeC22 = { vStartC22, uEndC22, vEndC22, uStartC22 };

        double patchScale = ComputeCharacteristicScale(cps);

        // Precompute collocation sample arrays for active G1/G2 edges.
        var edgeStations = new EdgeSample[4][];
        bool anyG2 = false;
        for (int e = 0; e < 4; e++)
        {
            if (effCont[e] >= SquareEdgeContinuity.G1)
            {
                int alongCount = (e == 0 || e == 2) ? nU : nV;
                edgeStations[e] = GetCollocationSamples(edges[e], System.Math.Max(alongCount * 3, 25));
                if (effCont[e] == SquareEdgeContinuity.G2)
                    anyG2 = true;
            }
            else
            {
                edgeStations[e] = Array.Empty<EdgeSample>();
            }
        }

        double fairing = System.Math.Clamp(parameters.FairingWeight, 0.0, 1.0);
        double wAbsFair = fairing > 0.0 ? (fairing * 1.5 + fairing * fairing * 25.0) : 0.0;

        var hBase = new double[dim, dim];
        var gBase = new double[dim];

        double regScaleU = parameters.BlendType == SquareBlendType.Cubic
            ? 0.15 + 0.85 * System.Math.Clamp(parameters.Influence24, 0.0, 1.0)
            : 1.0;
        double regScaleV = parameters.BlendType == SquareBlendType.Cubic
            ? 0.15 + 0.85 * System.Math.Clamp(parameters.Influence13, 0.0, 1.0)
            : 1.0;

        // 1. Coons-relative thin-plate regularization (scaled gently with multi-span count & Cubic Influence) + anti-Runge D3.
        AccumulateRegularization(
            hBase, gBase, cps, priorCps, varIndex,
            uSpans, vSpans, warpedU, warpedV, wAbsFair, regScaleU, regScaleV);

        // 2. Soft position attraction for Free edges that carry sampled reference curves.
        for (int e = 0; e < 4; e++)
        {
            if (effCont[e] == SquareEdgeContinuity.Free && freeEdgeRefs[e] != null)
                AccumulateFreeEdgeAttraction(hBase, gBase, varIndex, e, freeEdgeRefs[e]!, nU, nV);
        }

        // 3. Linear G1 tangent-plane equations (with adaptive corner taper) + inward/collinear tangent-plane anchors.
        for (int e = 0; e < 4; e++)
        {
            if (effCont[e] < SquareEdgeContinuity.G1)
                continue;

            int alongDeg = (e == 0 || e == 2) ? uDeg : vDeg;
            double[] alongKnots = (e == 0 || e == 2) ? uKnots : vKnots;
            double[] grevilleAlong = (e == 0 || e == 2) ? grevilleU : grevilleV;

            EvaluateCornerG1Taper(cps, locked, e, edgeStations[e], out bool taperStartG1, out bool taperEndG1);

            AccumulateEdgeG1(
                hBase, gBase, cps, varIndex,
                e, edgeStations[e], alongDeg, alongKnots, edgeC11[e],
                taperStartG1, taperEndG1);

            if (parameters.GetEdge(e).Collinear)
            {
                AccumulateEdgeCollinear(
                    hBase, gBase, cps, priorCps, varIndex,
                    e, edges[e], effCont[e], grevilleAlong, patchScale);
            }
            else
            {
                AccumulateEdgeInwardAnchor(
                    hBase, gBase, cps, priorCps, varIndex,
                    e, edges[e], grevilleAlong, patchScale);
            }
        }

        // Stage 3a: Solve clean fold-free G1 baseline first (NO G2 yet).
        double[] solBase;
        try
        {
            solBase = DenseLinearSolver.SolveSpd(hBase, gBase);
        }
        catch
        {
            return false;
        }

        for (int k = 0; k < freeCount; k++)
        {
            var next = new Vec3(solBase[3 * k], solBase[3 * k + 1], solBase[3 * k + 2]);
            if (!double.IsFinite(next.X) || !double.IsFinite(next.Y) || !double.IsFinite(next.Z))
                return false;
            cps[freeU[k], freeV[k]] = next;
        }

        ProjectRow1InwardSafety(cps, locked, edges, effCont, grevilleU, grevilleV, patchScale);

        if (!anyG2)
            return ValidateFinite(cps);

        // Precompute adaptive G2 corner taper flags once from the locked boundary geometry.
        var g2TaperStart = new bool[4];
        var g2TaperEnd = new bool[4];
        for (int e = 0; e < 4; e++)
        {
            if (effCont[e] != SquareEdgeContinuity.G2)
                continue;

            int crossCount = (e == 0 || e == 2) ? nV : nU;
            int crossDeg = (e == 0 || e == 2) ? vDeg : uDeg;
            if (crossCount < 3 || crossDeg < 2)
                continue;

            EvaluateCornerG2Taper(
                cps, locked, effCont, e, edgeStations[e],
                edgeC11[e], edgeC21[e], edgeC22[e],
                out g2TaperStart[e], out g2TaperEnd[e]);
        }

        // Stage 3b: Damped Gauss-Newton refinement for G2 starting from Stage 3a's clean G1 surface.
        var hWork = new double[dim, dim];
        var gWork = new double[dim];
        double maxStepDist = 1.5 * patchScale;

        for (int iter = 0; iter < MaxGaussNewtonIterations; iter++)
        {
            Array.Copy(hBase, hWork, hBase.Length);
            Array.Copy(gBase, gWork, gBase.Length);

            for (int e = 0; e < 4; e++)
            {
                if (effCont[e] != SquareEdgeContinuity.G2)
                    continue;

                int crossCount = (e == 0 || e == 2) ? nV : nU;
                int crossDeg = (e == 0 || e == 2) ? vDeg : uDeg;
                if (crossCount < 3 || crossDeg < 2)
                    continue;

                int alongDeg = (e == 0 || e == 2) ? uDeg : vDeg;
                double[] alongKnots = (e == 0 || e == 2) ? uKnots : vKnots;

                AccumulateEdgeG2(
                    hWork, gWork, cps, varIndex,
                    e, edgeStations[e], alongDeg, alongKnots,
                    edgeC11[e], edgeC21[e], edgeC22[e], patchScale,
                    g2TaperStart[e], g2TaperEnd[e]);
            }

            double[] sol;
            try
            {
                sol = DenseLinearSolver.SolveSpd(hWork, gWork);
            }
            catch
            {
                return false;
            }

            double alpha = iter == 0 ? 0.75 : GaussNewtonDamping;
            double maxDelta = 0.0;

            for (int k = 0; k < freeCount; k++)
            {
                int i = freeU[k];
                int j = freeV[k];
                var target = new Vec3(sol[3 * k], sol[3 * k + 1], sol[3 * k + 2]);
                if (!double.IsFinite(target.X) || !double.IsFinite(target.Y) || !double.IsFinite(target.Z))
                    return false;

                Vec3 step = (target - cps[i, j]) * alpha;
                double stepLen = step.Length;
                if (stepLen > maxStepDist)
                    step *= (maxStepDist / stepLen);

                cps[i, j] += step;
                if (stepLen > maxDelta)
                    maxDelta = stepLen;
            }

            ProjectRow1InwardSafety(cps, locked, edges, effCont, grevilleU, grevilleV, patchScale);

            if (maxDelta <= 1e-8 * patchScale)
                break;
        }

        return ValidateFinite(cps);
    }

    private static void ProjectRow1InwardSafety(
        Vec3[,] cps,
        bool[,] locked,
        EdgeBoundaryInput[] edges,
        SquareEdgeContinuity[] effCont,
        double[] grevilleU,
        double[] grevilleV,
        double patchScale)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);

        for (int e = 0; e < 4; e++)
        {
            if (effCont[e] < SquareEdgeContinuity.G1)
                continue;

            double[] grevilleAlong = (e == 0 || e == 2) ? grevilleU : grevilleV;
            int crossCount = (e == 0 || e == 2) ? nV : nU;
            double refArmLen = System.Math.Max(patchScale / System.Math.Max(1, crossCount - 1), 1e-4);
            double minInward = 0.12 * refArmLen;
            double maxTanLen = 2.2 * refArmLen;

            for (int a = 0; a < grevilleAlong.Length; a++)
            {
                MapEdgeRowIndex(e, a, rowDepth: 0, nU, nV, out int u0, out int v0);
                MapEdgeRowIndex(e, a, rowDepth: 1, nU, nV, out int u1, out int v1);
                if (locked[u1, v1])
                    continue;

                var sample = EvaluateEdgeSample(edges[e], grevilleAlong[a]);
                if (!sample.HasSurface)
                    continue;

                Vec3 arm = cps[u1, v1] - cps[u0, v0];
                double normalComp = Vec3.Dot(arm, sample.SurfaceNormal);
                Vec3 tanComp = arm - sample.SurfaceNormal * normalComp;

                bool modified = false;
                double inward = Vec3.Dot(tanComp, sample.CrossTangent);
                if (inward < minInward)
                {
                    tanComp += sample.CrossTangent * (minInward - inward);
                    modified = true;
                }

                double tanLen = tanComp.Length;
                if (tanLen > maxTanLen)
                {
                    tanComp *= (maxTanLen / tanLen);
                    modified = true;
                }

                if (modified)
                    cps[u1, v1] = cps[u0, v0] + tanComp + sample.SurfaceNormal * normalComp;
            }
        }
    }

    private static void EvaluateCornerG1Taper(
        Vec3[,] cps,
        bool[,] locked,
        int edgeIndex,
        EdgeSample[] stations,
        out bool taperStart,
        out bool taperEnd)
    {
        taperStart = false;
        taperEnd = false;
        if (stations.Length < 2)
            return;

        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int alongCount = (edgeIndex == 0 || edgeIndex == 2) ? nU : nV;

        taperStart = IsCornerG1Incompatible(cps, locked, edgeIndex, 0, stations[0], nU, nV);
        taperEnd = IsCornerG1Incompatible(cps, locked, edgeIndex, alongCount - 1, stations[^1], nU, nV);
    }

    private static bool IsCornerG1Incompatible(
        Vec3[,] cps,
        bool[,] locked,
        int edgeIndex,
        int alongIdx,
        in EdgeSample cornerSample,
        int nU,
        int nV)
    {
        if (!cornerSample.HasSurface)
            return false;

        MapEdgeRowIndex(edgeIndex, alongIdx, rowDepth: 0, nU, nV, out int u0, out int v0);
        MapEdgeRowIndex(edgeIndex, alongIdx, rowDepth: 1, nU, nV, out int u1, out int v1);
        if (!locked[u1, v1])
            return false;

        Vec3 arm = cps[u1, v1] - cps[u0, v0];
        double len = arm.Length;
        if (len <= 1e-10)
            return true;

        double sinAngle = System.Math.Abs(Vec3.Dot(arm, cornerSample.SurfaceNormal)) / len;
        return sinAngle > 0.005 || Vec3.Dot(arm, cornerSample.CrossTangent) <= 0.0;
    }

    private static void EvaluateCornerG2Taper(
        Vec3[,] cps,
        bool[,] locked,
        SquareEdgeContinuity[] effCont,
        int edgeIndex,
        EdgeSample[] stations,
        double c11,
        double c21,
        double c22,
        out bool taperStart,
        out bool taperEnd)
    {
        taperStart = false;
        taperEnd = false;
        if (stations.Length < 2)
            return;

        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int alongCount = (edgeIndex == 0 || edgeIndex == 2) ? nU : nV;

        GetAdjacentEdgeIndices(edgeIndex, out int adjStartEdge, out int adjEndEdge);

        taperStart = effCont[adjStartEdge] == SquareEdgeContinuity.G0
                  || IsCornerG2Incompatible(cps, locked, edgeIndex, 0, stations[0], nU, nV, c11, c21, c22);
        taperEnd = effCont[adjEndEdge] == SquareEdgeContinuity.G0
                || IsCornerG2Incompatible(cps, locked, edgeIndex, alongCount - 1, stations[^1], nU, nV, c11, c21, c22);
    }

    private static void GetAdjacentEdgeIndices(int edgeIndex, out int startAdjEdge, out int endAdjEdge)
    {
        switch (edgeIndex)
        {
            case 0: // South (u:0->1): start=West(3), end=East(1)
                startAdjEdge = 3; endAdjEdge = 1; break;
            case 1: // East (v:0->1): start=South(0), end=North(2)
                startAdjEdge = 0; endAdjEdge = 2; break;
            case 2: // North (u:0->1): start=West(3), end=East(1)
                startAdjEdge = 3; endAdjEdge = 1; break;
            case 3: // West (v:0->1): start=South(0), end=North(2)
                startAdjEdge = 0; endAdjEdge = 2; break;
            default:
                throw new ArgumentOutOfRangeException(nameof(edgeIndex));
        }
    }

    private static bool IsCornerG2Incompatible(
        Vec3[,] cps,
        bool[,] locked,
        int edgeIndex,
        int alongIdx,
        in EdgeSample cornerSample,
        int nU,
        int nV,
        double c11,
        double c21,
        double c22)
    {
        if (!cornerSample.HasSurface)
            return false;

        MapEdgeRowIndex(edgeIndex, alongIdx, rowDepth: 0, nU, nV, out int u0, out int v0);
        MapEdgeRowIndex(edgeIndex, alongIdx, rowDepth: 1, nU, nV, out int u1, out int v1);
        MapEdgeRowIndex(edgeIndex, alongIdx, rowDepth: 2, nU, nV, out int u2, out int v2);
        if (!locked[u1, v1] || !locked[u2, v2])
            return false;

        Vec3 s1 = (cps[u1, v1] - cps[u0, v0]) * c11;
        double s1LenSq = s1.LengthSquared;
        if (s1LenSq <= 1e-12)
            return true;

        Vec3 s2 = cps[u0, v0] * (-(c21 + c22)) + cps[u1, v1] * c21 + cps[u2, v2] * c22;
        double cornerKappa = Vec3.Dot(s2, cornerSample.SurfaceNormal) / s1LenSq;
        Vec3 dir = s1.ProjectOntoPlane(cornerSample.SurfaceNormal).UnitizeOrDefault(cornerSample.CrossTangent);
        double targetKappa = cornerSample.NormalCurvatureAlong(dir);

        double absErr = System.Math.Abs(cornerKappa - targetKappa);
        double sumMag = System.Math.Abs(cornerKappa) + System.Math.Abs(targetKappa);
        double aliasErr = sumMag > 1e-6 ? System.Math.Clamp(absErr / sumMag, 0.0, 1.0) : 0.0;
        return aliasErr > 0.05 && absErr > 1e-4;
    }

    private static double SmoothStepTaper(double u, double minVal)
    {
        u = System.Math.Clamp(u, 0.0, 1.0);
        double s = u * u * (3.0 - 2.0 * u);
        return minVal + (1.0 - minVal) * s;
    }

    private static void AccumulateRegularization(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        Vec3[,] priorCps,
        int[,] varIndex,
        int uSpans,
        int vSpans,
        double[] warpedU,
        double[] warpedV,
        double wAbsFair,
        double regScaleU,
        double regScaleV)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);

        double baseBendU = WeightRelativeBend * (1.0 + 0.5 * (uSpans - 1));
        double baseBendV = WeightRelativeBend * (1.0 + 0.5 * (vSpans - 1));

        Span<int> idxU = stackalloc int[4];
        Span<int> idxV = stackalloc int[4];
        Span<double> coeff = stackalloc double[4];

        // Second differences along U (warped by Blend24):
        // - Relative to Coons net (preserves 3D Coons dome/bulge with zero collapse when FairingWeight == 0).
        // - Directional Cubic Influence scaling applies strictly inside Row 3+ (2 <= i <= nU-3, 2 <= j <= nV-3)
        //   so the 2nd CV ring keeps full 1.0 regularization and stays rock-solid.
        // - Optional absolute fairing D2(P) = 0 when FairingWeight > 0.
        if (nU >= 3)
        {
            for (int i = 1; i < nU - 1; i++)
            {
                double hPrev = System.Math.Max(warpedU[i] - warpedU[i - 1], 1e-6);
                double hNext = System.Math.Max(warpedU[i + 1] - warpedU[i], 1e-6);
                double invSum = 1.0 / (hPrev + hNext);
                double cPrev = 2.0 * hNext * invSum;
                double cNext = 2.0 * hPrev * invSum;

                idxU[0] = i - 1; idxU[1] = i; idxU[2] = i + 1;
                coeff[0] = cPrev; coeff[1] = -2.0; coeff[2] = cNext;

                for (int j = 0; j < nV; j++)
                {
                    bool inDeepInterior = i >= 2 && i <= nU - 3 && j >= 2 && j <= nV - 3;
                    double wBendU = inDeepInterior ? baseBendU * regScaleU : baseBendU;

                    idxV[0] = j; idxV[1] = j; idxV[2] = j;
                    Vec3 priorD2 = priorCps[i - 1, j] * cPrev - priorCps[i, j] * 2.0 + priorCps[i + 1, j] * cNext;
                    AccumulateVectorEquation(h, g, cps, varIndex, idxU[..3], idxV[..3], coeff[..3], priorD2, wBendU);

                    if (wAbsFair > 0.0)
                        AccumulateVectorEquation(h, g, cps, varIndex, idxU[..3], idxV[..3], coeff[..3], Vec3.Zero, wAbsFair);
                }
            }
        }

        // Second differences along V (warped by Blend13).
        if (nV >= 3)
        {
            for (int j = 1; j < nV - 1; j++)
            {
                double hPrev = System.Math.Max(warpedV[j] - warpedV[j - 1], 1e-6);
                double hNext = System.Math.Max(warpedV[j + 1] - warpedV[j], 1e-6);
                double invSum = 1.0 / (hPrev + hNext);
                double cPrev = 2.0 * hNext * invSum;
                double cNext = 2.0 * hPrev * invSum;

                idxV[0] = j - 1; idxV[1] = j; idxV[2] = j + 1;
                coeff[0] = cPrev; coeff[1] = -2.0; coeff[2] = cNext;

                for (int i = 0; i < nU; i++)
                {
                    bool inDeepInterior = i >= 2 && i <= nU - 3 && j >= 2 && j <= nV - 3;
                    double wBendV = inDeepInterior ? baseBendV * regScaleV : baseBendV;

                    idxU[0] = i; idxU[1] = i; idxU[2] = i;
                    Vec3 priorD2 = priorCps[i, j - 1] * cPrev - priorCps[i, j] * 2.0 + priorCps[i, j + 1] * cNext;
                    AccumulateVectorEquation(h, g, cps, varIndex, idxU[..3], idxV[..3], coeff[..3], priorD2, wBendV);

                    if (wAbsFair > 0.0)
                        AccumulateVectorEquation(h, g, cps, varIndex, idxU[..3], idxV[..3], coeff[..3], Vec3.Zero, wAbsFair);
                }
            }
        }

        // Mixed twist differences D_uv relative to Coons net (and optional absolute twist fairing).
        double wRelTwist = 0.5 * (baseBendU + baseBendV) * WeightTwistRatio;
        double wAbsTwist = wAbsFair * WeightTwistRatio;
        coeff[0] = 1.0; coeff[1] = -1.0; coeff[2] = -1.0; coeff[3] = 1.0;
        for (int i = 0; i < nU - 1; i++)
        {
            for (int j = 0; j < nV - 1; j++)
            {
                idxU[0] = i; idxV[0] = j;
                idxU[1] = i + 1; idxV[1] = j;
                idxU[2] = i; idxV[2] = j + 1;
                idxU[3] = i + 1; idxV[3] = j + 1;
                Vec3 priorTwist = priorCps[i, j] - priorCps[i + 1, j] - priorCps[i, j + 1] + priorCps[i + 1, j + 1];
                AccumulateVectorEquation(h, g, cps, varIndex, idxU, idxV, coeff, priorTwist, wRelTwist);

                if (wAbsTwist > 0.0)
                    AccumulateVectorEquation(h, g, cps, varIndex, idxU, idxV, coeff, Vec3.Zero, wAbsTwist);
            }
        }

        // Anti-Runge 3rd-difference smoothing relative to Coons net whenever nU >= 4 / nV >= 4.
        coeff[0] = 1.0; coeff[1] = -3.0; coeff[2] = 3.0; coeff[3] = -1.0;
        if (nU >= 4)
        {
            for (int i = 0; i <= nU - 4; i++)
            {
                idxU[0] = i; idxU[1] = i + 1; idxU[2] = i + 2; idxU[3] = i + 3;
                for (int j = 0; j < nV; j++)
                {
                    idxV[0] = j; idxV[1] = j; idxV[2] = j; idxV[3] = j;
                    Vec3 priorD3 = priorCps[i, j] - priorCps[i + 1, j] * 3.0 + priorCps[i + 2, j] * 3.0 - priorCps[i + 3, j];
                    AccumulateVectorEquation(h, g, cps, varIndex, idxU, idxV, coeff, priorD3, WeightAntiRungeD3);
                }
            }
        }

        if (nV >= 4)
        {
            for (int j = 0; j <= nV - 4; j++)
            {
                idxV[0] = j; idxV[1] = j + 1; idxV[2] = j + 2; idxV[3] = j + 3;
                for (int i = 0; i < nU; i++)
                {
                    idxU[0] = i; idxU[1] = i; idxU[2] = i; idxU[3] = i;
                    Vec3 priorD3 = priorCps[i, j] - priorCps[i, j + 1] * 3.0 + priorCps[i, j + 2] * 3.0 - priorCps[i, j + 3];
                    AccumulateVectorEquation(h, g, cps, varIndex, idxU, idxV, coeff, priorD3, WeightAntiRungeD3);
                }
            }
        }

        // Gentle anchor to initial Coons-Gordon / Coons-Hermite net guarantees strict SPD and preserves interior fullness.
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                int k = varIndex[i, j];
                if (k < 0) continue;
                int b = 3 * k;
                h[b, b] += WeightCoonsAnchor;
                h[b + 1, b + 1] += WeightCoonsAnchor;
                h[b + 2, b + 2] += WeightCoonsAnchor;
                g[b] += WeightCoonsAnchor * priorCps[i, j].X;
                g[b + 1] += WeightCoonsAnchor * priorCps[i, j].Y;
                g[b + 2] += WeightCoonsAnchor * priorCps[i, j].Z;
            }
        }
    }

    private static void AccumulateFreeEdgeAttraction(
        double[,] h,
        double[] g,
        int[,] varIndex,
        int edgeIndex,
        Vec3[] refCurveCvs,
        int nU,
        int nV)
    {
        for (int a = 0; a < refCurveCvs.Length; a++)
        {
            MapEdgeRowIndex(edgeIndex, a, rowDepth: 0, nU, nV, out int u, out int v);
            int k = varIndex[u, v];
            if (k < 0) continue;

            int b = 3 * k;
            h[b, b] += WeightFreeEdge;
            h[b + 1, b + 1] += WeightFreeEdge;
            h[b + 2, b + 2] += WeightFreeEdge;
            g[b] += WeightFreeEdge * refCurveCvs[a].X;
            g[b + 1] += WeightFreeEdge * refCurveCvs[a].Y;
            g[b + 2] += WeightFreeEdge * refCurveCvs[a].Z;
        }
    }

    private static void AccumulateEdgeInwardAnchor(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        Vec3[,] priorCps,
        int[,] varIndex,
        int edgeIndex,
        EdgeBoundaryInput edge,
        double[] grevilleAlong,
        double patchScale)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int alongCount = grevilleAlong.Length;
        int crossCount = (edgeIndex == 0 || edgeIndex == 2) ? nV : nU;
        double refArmLen = System.Math.Max(patchScale / System.Math.Max(1, crossCount - 1), 1e-4);
        double minInward = 0.15 * refArmLen;
        double maxArmLen = 2.2 * refArmLen;

        Span<int> idxU = stackalloc int[2];
        Span<int> idxV = stackalloc int[2];
        Span<double> coeff = stackalloc double[2] { -1.0, 1.0 };

        for (int a = 0; a < alongCount; a++)
        {
            double t = System.Math.Clamp(grevilleAlong[a], 0.0, 1.0);
            var sample = EvaluateEdgeSample(edge, t);
            if (!sample.HasSurface)
                continue;

            MapEdgeRowIndex(edgeIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
            MapEdgeRowIndex(edgeIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);
            if (varIndex[u0, v0] < 0 && varIndex[u1, v1] < 0)
                continue;

            // Project Coons initial arm into parent tangent plane and clamp inward component strictly positive.
            Vec3 armTan = (priorCps[u1, v1] - priorCps[u0, v0]).ProjectOntoPlane(sample.SurfaceNormal);
            double inwardComp = Vec3.Dot(armTan, sample.CrossTangent);
            if (inwardComp < minInward)
                armTan += sample.CrossTangent * (minInward - inwardComp);

            double armLen = armTan.Length;
            if (armLen > maxArmLen)
                armTan *= (maxArmLen / armLen);

            double targetInward = System.Math.Max(Vec3.Dot(armTan, sample.CrossTangent), minInward);
            double targetLateral = Vec3.Dot(armTan, sample.EdgeTangent);

            idxU[0] = u0; idxV[0] = v0;
            idxU[1] = u1; idxV[1] = v1;

            // Both CrossTangent and EdgeTangent are strictly orthogonal to SurfaceNormal, so these never fight G1/G2.
            AccumulateDotNormalEquation(h, g, cps, varIndex, idxU, idxV, coeff, sample.CrossTangent, targetInward, WeightInwardAnchor);
            AccumulateDotNormalEquation(h, g, cps, varIndex, idxU, idxV, coeff, sample.EdgeTangent, targetLateral, WeightTangentLateral);
        }
    }

    private static void AccumulateEdgeG1(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        int[,] varIndex,
        int edgeIndex,
        EdgeSample[] stations,
        int alongDeg,
        double[] alongKnots,
        double c11,
        bool taperStart,
        bool taperEnd)
    {
        if (stations.Length == 0 || System.Math.Abs(c11) < 1e-14)
            return;

        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int alongCount = (edgeIndex == 0 || edgeIndex == 2) ? nU : nV;
        int stride = alongDeg + 1;

        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        var termIdxU = new int[2 * stride];
        var termIdxV = new int[2 * stride];
        var termCoeff = new double[2 * stride];

        double invCount = 1.0 / System.Math.Max(1, stations.Length - 1);

        for (int s = 0; s < stations.Length; s++)
        {
            var sample = stations[s];
            if (!sample.HasSurface)
                continue;

            double t = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
            double cornerFactor = 1.0;
            if (taperStart && t < 0.12)
                cornerFactor = System.Math.Min(cornerFactor, SmoothStepTaper(t / 0.12, 0.05));
            if (taperEnd && (1.0 - t) < 0.12)
                cornerFactor = System.Math.Min(cornerFactor, SmoothStepTaper((1.0 - t) / 0.12, 0.05));

            double trapWeight = (s == 0 || s == stations.Length - 1) ? 0.5 : 1.0;
            double w = WeightG1 * cornerFactor * trapWeight * invCount;

            int span = BSplineBasis.FindSpan(alongCount, alongDeg, alongKnots, t);
            BSplineBasis.EvaluateBasisDerivativesInto(span, t, alongDeg, alongKnots, 0, basis);
            int aStart = span - alongDeg;

            // Normalized G1 equation: (1 / c11) * S_cross(t) . n = sum_a N_a(t) * (P_row1[a] - P_row0[a]) . n = 0.
            int count = 0;
            for (int k = 0; k <= alongDeg; k++)
            {
                double nb = basis[k];
                if (System.Math.Abs(nb) < 1e-15)
                    continue;

                int a = aStart + k;
                MapEdgeRowIndex(edgeIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
                MapEdgeRowIndex(edgeIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);

                termIdxU[count] = u0; termIdxV[count] = v0; termCoeff[count] = -nb; count++;
                termIdxU[count] = u1; termIdxV[count] = v1; termCoeff[count] = nb; count++;
            }

            AccumulateDotNormalEquation(
                h, g, cps, varIndex,
                termIdxU.AsSpan(0, count),
                termIdxV.AsSpan(0, count),
                termCoeff.AsSpan(0, count),
                sample.SurfaceNormal,
                rhs: 0.0,
                weight: w);
        }
    }

    private static void AccumulateEdgeG2(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        int[,] varIndex,
        int edgeIndex,
        EdgeSample[] stations,
        int alongDeg,
        double[] alongKnots,
        double c11,
        double c21,
        double c22,
        double patchScale,
        bool taperStart,
        bool taperEnd)
    {
        if (stations.Length == 0 || System.Math.Abs(c22) < 1e-14)
            return;

        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int alongCount = (edgeIndex == 0 || edgeIndex == 2) ? nU : nV;
        int crossCount = (edgeIndex == 0 || edgeIndex == 2) ? nV : nU;
        int stride = alongDeg + 1;

        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        var termIdxU = new int[3 * stride];
        var termIdxV = new int[3 * stride];
        var termCoeff = new double[3 * stride];

        double invC22 = 1.0 / c22;
        double c20Norm = -(c21 + c22) * invC22;
        double c21Norm = c21 * invC22;
        double invCount = 1.0 / System.Math.Max(1, stations.Length - 1);

        double refCrossLen = System.Math.Max(System.Math.Abs(c11) * (patchScale / System.Math.Max(1, crossCount - 1)), 1e-4);
        double minCrossLen = 0.2 * refCrossLen;
        double maxCrossLen = 2.2 * refCrossLen;

        for (int s = 0; s < stations.Length; s++)
        {
            var sample = stations[s];
            if (!sample.HasSurface)
                continue;

            double t = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
            double cornerFactor = 1.0;
            if (taperStart && t < 0.18)
                cornerFactor = System.Math.Min(cornerFactor, SmoothStepTaper(t / 0.18, 0.02));
            if (taperEnd && (1.0 - t) < 0.18)
                cornerFactor = System.Math.Min(cornerFactor, SmoothStepTaper((1.0 - t) / 0.18, 0.02));

            double trapWeight = (s == 0 || s == stations.Length - 1) ? 0.5 : 1.0;
            double w = WeightG2 * cornerFactor * trapWeight * invCount;

            int span = BSplineBasis.FindSpan(alongCount, alongDeg, alongKnots, t);
            BSplineBasis.EvaluateBasisDerivativesInto(span, t, alongDeg, alongKnots, 0, basis);
            int aStart = span - alongDeg;

            // Evaluate current inward S_cross(t) and clamp to strictly positive inward magnitude to prevent quadratic blow-up.
            Vec3 sCross = Vec3.Zero;
            int count = 0;
            for (int k = 0; k <= alongDeg; k++)
            {
                double nb = basis[k];
                if (System.Math.Abs(nb) < 1e-15)
                    continue;

                int a = aStart + k;
                MapEdgeRowIndex(edgeIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
                MapEdgeRowIndex(edgeIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);
                MapEdgeRowIndex(edgeIndex, a, rowDepth: 2, nU, nV, out int u2, out int v2);

                sCross += (cps[u1, v1] - cps[u0, v0]) * (c11 * nb);

                termIdxU[count] = u0; termIdxV[count] = v0; termCoeff[count] = nb * c20Norm; count++;
                termIdxU[count] = u1; termIdxV[count] = v1; termCoeff[count] = nb * c21Norm; count++;
                termIdxU[count] = u2; termIdxV[count] = v2; termCoeff[count] = nb; count++;
            }

            Vec3 sCrossTan = sCross.ProjectOntoPlane(sample.SurfaceNormal);
            double inward = Vec3.Dot(sCrossTan, sample.CrossTangent);
            if (inward < minCrossLen)
                sCrossTan += sample.CrossTangent * (minCrossLen - inward);

            double rawLen = sCrossTan.Length;
            Vec3 tanDir = rawLen > 1e-12 ? sCrossTan / rawLen : sample.CrossTangent;
            double clampedLen = System.Math.Clamp(rawLen, minCrossLen, maxCrossLen);
            double crossLenSq = clampedLen * clampedLen;

            double kappaTarget = sample.NormalCurvatureAlong(tanDir);
            double rhs = kappaTarget * crossLenSq * invC22;

            AccumulateDotNormalEquation(
                h, g, cps, varIndex,
                termIdxU.AsSpan(0, count),
                termIdxV.AsSpan(0, count),
                termCoeff.AsSpan(0, count),
                sample.SurfaceNormal,
                rhs: rhs,
                weight: w);
        }
    }

    private static void AccumulateEdgeCollinear(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        Vec3[,] priorCps,
        int[,] varIndex,
        int edgeIndex,
        EdgeBoundaryInput edge,
        SquareEdgeContinuity cont,
        double[] grevilleAlong,
        double patchScale)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int alongCount = grevilleAlong.Length;
        int crossCount = (edgeIndex == 0 || edgeIndex == 2) ? nV : nU;
        double refArmLen = System.Math.Max(patchScale / System.Math.Max(1, crossCount - 1), 1e-4);
        double minArm = 0.2 * refArmLen;
        double maxArm = 2.2 * refArmLen;

        Span<int> idxU = stackalloc int[2];
        Span<int> idxV = stackalloc int[2];
        Span<double> coeff = stackalloc double[2] { -1.0, 1.0 };

        for (int a = 0; a < alongCount; a++)
        {
            double t = System.Math.Clamp(grevilleAlong[a], 0.0, 1.0);
            var sample = EvaluateEdgeSample(edge, t);
            if (!sample.HasSurface)
                continue;

            Vec3 colDir = ResolveCollinearDirection(edge, priorCps, edgeIndex, sample, t);
            Vec3 lateral = Vec3.Cross(sample.SurfaceNormal, colDir);
            if (!lateral.TryUnitize(out var unitLateral))
                continue;

            // Soften corner-adjacent stations so twist CVs blend smoothly with adjacent boundaries.
            bool isCornerAdjacent = (a == 1 || a == alongCount - 2);
            double wLat = isCornerAdjacent ? 0.35 * WeightCollinearLateral : WeightCollinearLateral;

            MapEdgeRowIndex(edgeIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
            MapEdgeRowIndex(edgeIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);

            // Row 1: lateral collinearity + strictly positive inward longitudinal anchor along colDir.
            // Both unitLateral and colDir are orthogonal to SurfaceNormal, so neither fights G1 or G2.
            if (varIndex[u0, v0] >= 0 || varIndex[u1, v1] >= 0)
            {
                Vec3 coonsArm1 = (priorCps[u1, v1] - priorCps[u0, v0]).ProjectOntoPlane(sample.SurfaceNormal);
                double targetArm1 = System.Math.Clamp(Vec3.Dot(coonsArm1, colDir), minArm, maxArm);

                idxU[0] = u0; idxV[0] = v0;
                idxU[1] = u1; idxV[1] = v1;
                AccumulateDotNormalEquation(h, g, cps, varIndex, idxU, idxV, coeff, unitLateral, rhs: 0.0, weight: wLat);
                AccumulateDotNormalEquation(h, g, cps, varIndex, idxU, idxV, coeff, colDir, rhs: targetArm1, weight: WeightCollinearLongitudinal);
            }

            // Row 2 for G2 edges: keep 3-CV hull straight and strictly advancing inward along colDir.
            if (cont == SquareEdgeContinuity.G2 && crossCount >= 3)
            {
                MapEdgeRowIndex(edgeIndex, a, rowDepth: 2, nU, nV, out int u2, out int v2);
                if (varIndex[u0, v0] >= 0 || varIndex[u2, v2] >= 0)
                {
                    idxU[0] = u0; idxV[0] = v0;
                    idxU[1] = u2; idxV[1] = v2;
                    AccumulateDotNormalEquation(h, g, cps, varIndex, idxU, idxV, coeff, unitLateral, rhs: 0.0, weight: wLat * 0.5);
                }

                if (varIndex[u1, v1] >= 0 || varIndex[u2, v2] >= 0)
                {
                    Vec3 coonsArm2 = (priorCps[u2, v2] - priorCps[u1, v1]).ProjectOntoPlane(sample.SurfaceNormal);
                    double targetArm2 = System.Math.Clamp(Vec3.Dot(coonsArm2, colDir), minArm, maxArm);

                    idxU[0] = u1; idxV[0] = v1;
                    idxU[1] = u2; idxV[1] = v2;
                    AccumulateDotNormalEquation(h, g, cps, varIndex, idxU, idxV, coeff, colDir, rhs: targetArm2, weight: WeightCollinearLongitudinal * 0.5);
                }
            }
        }
    }

    private static Vec3 ResolveCollinearDirection(
        EdgeBoundaryInput edge,
        Vec3[,] priorCps,
        int edgeIndex,
        in EdgeSample sample,
        double t)
    {
        int nU = priorCps.GetLength(0);
        int nV = priorCps.GetLength(1);
        int alongCount = (edgeIndex == 0 || edgeIndex == 2) ? nU : nV;

        // 1. Compute corner-compatible adjacent departure directions (start at t=0, end at t=1)
        //    from AdjacentStartTangent/AdjacentEndTangent, falling back to fitted corner boundary chords.
        Vec3 dirStart = ResolveCornerAdjacentDirection(edge.AdjacentStartTangent, priorCps, edgeIndex, 0, sample, nU, nV);
        Vec3 dirEnd = ResolveCornerAdjacentDirection(edge.AdjacentEndTangent, priorCps, edgeIndex, alongCount - 1, sample, nU, nV);

        // 2. Smooth corner-to-corner flow inside the parent tangent plane.
        Vec3 adjFlow = Vec3.Lerp(dirStart, dirEnd, t).ProjectOntoPlane(sample.SurfaceNormal).UnitizeOrDefault(sample.CrossTangent);
        if (Vec3.Dot(adjFlow, sample.CrossTangent) < 0.1)
            adjFlow = sample.CrossTangent;

        // 3. Only blend parent UV isoparm / CV departure direction in the interior (4*t*(1-t))
        //    when it is reasonably aligned with the corner-to-corner flow (Dot > 0.70, within ~45 deg).
        Vec3 resolved = adjFlow;
        if (TryResolveParentCrossDirection(edge, sample, t, out var parentDir) &&
            Vec3.Dot(parentDir, adjFlow) > 0.70)
        {
            double interiorBlend = 4.0 * t * (1.0 - t);
            resolved = Vec3.Lerp(adjFlow, parentDir, interiorBlend)
                .ProjectOntoPlane(sample.SurfaceNormal)
                .UnitizeOrDefault(adjFlow);
        }

        // Guarantee strictly positive inward component so Collinear never slides parallel to or outside the patch.
        double dotInward = Vec3.Dot(resolved, sample.CrossTangent);
        if (dotInward < 0.15)
            resolved = (resolved + sample.CrossTangent * (0.25 - dotInward)).ProjectOntoPlane(sample.SurfaceNormal).UnitizeOrDefault(sample.CrossTangent);

        return resolved;
    }

    private static Vec3 ResolveCornerAdjacentDirection(
        Vec3? explicitTangent,
        Vec3[,] priorCps,
        int edgeIndex,
        int cornerAlongIdx,
        in EdgeSample sample,
        int nU,
        int nV)
    {
        Vec3 rawDir;
        if (explicitTangent.HasValue && explicitTangent.Value.LengthSquared > 1e-12)
        {
            rawDir = explicitTangent.Value;
        }
        else
        {
            MapEdgeRowIndex(edgeIndex, cornerAlongIdx, rowDepth: 0, nU, nV, out int u0, out int v0);
            MapEdgeRowIndex(edgeIndex, cornerAlongIdx, rowDepth: 1, nU, nV, out int u1, out int v1);
            rawDir = priorCps[u1, v1] - priorCps[u0, v0];
        }

        Vec3 proj = rawDir.ProjectOntoPlane(sample.SurfaceNormal);
        if (proj.TryUnitize(out var uDir))
        {
            if (Vec3.Dot(uDir, sample.CrossTangent) < 0.0)
                uDir = -uDir;
            if (Vec3.Dot(uDir, sample.CrossTangent) >= 0.1)
                return uDir;
        }

        return sample.CrossTangent;
    }

    private static bool TryResolveParentCrossDirection(
        EdgeBoundaryInput edge,
        in EdgeSample sample,
        double t,
        out Vec3 parentDir)
    {
        if (edge.UntrimmedStrip != null &&
            edge.UntrimmedStrip.Row0.Length > edge.UntrimmedStrip.AlongDegree &&
            edge.UntrimmedStrip.Row1 != null &&
            edge.UntrimmedStrip.Row1.Length == edge.UntrimmedStrip.Row0.Length &&
            TryEvaluateStripDepartureDirection(edge.UntrimmedStrip, t, out var stripDir))
        {
            Vec3 proj = stripDir.ProjectOntoPlane(sample.SurfaceNormal);
            if (proj.TryUnitize(out parentDir))
            {
                if (Vec3.Dot(parentDir, sample.CrossTangent) < 0.0)
                    parentDir = -parentDir;
                return true;
            }
        }

        if (sample.IsoCrossDirection.HasValue)
        {
            Vec3 proj = sample.IsoCrossDirection.Value.ProjectOntoPlane(sample.SurfaceNormal);
            if (proj.TryUnitize(out parentDir))
            {
                if (Vec3.Dot(parentDir, sample.CrossTangent) < 0.0)
                    parentDir = -parentDir;
                return true;
            }
        }

        parentDir = Vec3.Zero;
        return false;
    }

    private static bool TryEvaluateStripDepartureDirection(UntrimmedIsoStrip strip, double t, out Vec3 direction)
    {
        int n = strip.Row0.Length;
        int deg = strip.AlongDegree;
        double[] knots = strip.AlongKnots != null && strip.AlongKnots.Length == n + deg + 1
            ? BSplineBasis.NormalizeKnots(strip.AlongKnots, deg, n, out _, out _)
            : BSplineBasis.CreateClampedUniformKnots(deg, strip.AlongSpans);

        double u = System.Math.Clamp(t, 0.0, 1.0);
        int span = BSplineBasis.FindSpan(n, deg, knots, u);
        int stride = deg + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        BSplineBasis.EvaluateBasisDerivativesInto(span, u, deg, knots, 0, basis);

        int start = span - deg;
        double sign = strip.FlipCrossDirection ? 1.0 : -1.0;
        Vec3 dep = Vec3.Zero;
        for (int j = 0; j <= deg; j++)
            dep += (strip.Row1[start + j] - strip.Row0[start + j]) * (sign * basis[j]);

        return dep.TryUnitize(out direction);
    }

    /// <summary>
    /// Maps (edgeIndex, alongIndex, inwardRowDepth) to grid indices (uIdx, vIdx).
    /// </summary>
    private static void MapEdgeRowIndex(
        int edgeIndex,
        int alongIdx,
        int rowDepth,
        int nU,
        int nV,
        out int uIdx,
        out int vIdx)
    {
        switch (edgeIndex)
        {
            case 0: // South (v = 0, inward +v)
                uIdx = alongIdx;
                vIdx = rowDepth;
                break;
            case 1: // East (u = nU-1, inward -u)
                uIdx = nU - 1 - rowDepth;
                vIdx = alongIdx;
                break;
            case 2: // North (v = nV-1, inward -v)
                uIdx = alongIdx;
                vIdx = nV - 1 - rowDepth;
                break;
            case 3: // West (u = 0, inward +u)
                uIdx = rowDepth;
                vIdx = alongIdx;
                break;
            default:
                throw new ArgumentOutOfRangeException(nameof(edgeIndex));
        }
    }

    /// <summary>
    /// Accumulates `weight * (sum_m coeff[m] * (P[u_m, v_m] . dir) - rhs)^2` into symmetric normal equations (H, g).
    /// Locked CVs are moved to the RHS automatically.
    /// </summary>
    private static void AccumulateDotNormalEquation(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        int[,] varIndex,
        ReadOnlySpan<int> idxU,
        ReadOnlySpan<int> idxV,
        ReadOnlySpan<double> coeff,
        Vec3 dir,
        double rhs,
        double weight)
    {
        int n = coeff.Length;
        Span<int> freeVar = n <= 64 ? stackalloc int[n] : new int[n];
        Span<double> freeCoeff = n <= 64 ? stackalloc double[n] : new double[n];
        int freeCount = 0;

        double effRhs = rhs;
        for (int m = 0; m < n; m++)
        {
            double c = coeff[m];
            if (c == 0.0) continue;

            int u = idxU[m];
            int v = idxV[m];
            int k = varIndex[u, v];
            if (k < 0)
            {
                effRhs -= c * Vec3.Dot(cps[u, v], dir);
            }
            else
            {
                int existing = -1;
                for (int e = 0; e < freeCount; e++)
                {
                    if (freeVar[e] == k)
                    {
                        existing = e;
                        break;
                    }
                }

                if (existing >= 0)
                {
                    freeCoeff[existing] += c;
                }
                else
                {
                    freeVar[freeCount] = k;
                    freeCoeff[freeCount] = c;
                    freeCount++;
                }
            }
        }

        if (freeCount == 0)
            return;

        double dx = dir.X;
        double dy = dir.Y;
        double dz = dir.Z;

        for (int a = 0; a < freeCount; a++)
        {
            double wca = weight * freeCoeff[a];
            int rowBase = 3 * freeVar[a];

            g[rowBase] += wca * dx * effRhs;
            g[rowBase + 1] += wca * dy * effRhs;
            g[rowBase + 2] += wca * dz * effRhs;

            for (int b = 0; b < freeCount; b++)
            {
                double wcab = wca * freeCoeff[b];
                int colBase = 3 * freeVar[b];

                h[rowBase, colBase] += wcab * dx * dx;
                h[rowBase, colBase + 1] += wcab * dx * dy;
                h[rowBase, colBase + 2] += wcab * dx * dz;

                h[rowBase + 1, colBase] += wcab * dy * dx;
                h[rowBase + 1, colBase + 1] += wcab * dy * dy;
                h[rowBase + 1, colBase + 2] += wcab * dy * dz;

                h[rowBase + 2, colBase] += wcab * dz * dx;
                h[rowBase + 2, colBase + 1] += wcab * dz * dy;
                h[rowBase + 2, colBase + 2] += wcab * dz * dz;
            }
        }
    }

    /// <summary>
    /// Accumulates `weight * ||sum_m coeff[m] * P[u_m, v_m] - rhs||^2` into symmetric normal equations (H, g).
    /// </summary>
    private static void AccumulateVectorEquation(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        int[,] varIndex,
        ReadOnlySpan<int> idxU,
        ReadOnlySpan<int> idxV,
        ReadOnlySpan<double> coeff,
        Vec3 rhs,
        double weight)
    {
        int n = coeff.Length;
        Span<int> freeVar = stackalloc int[4];
        Span<double> freeCoeff = stackalloc double[4];
        int freeCount = 0;

        Vec3 effRhs = rhs;
        for (int m = 0; m < n; m++)
        {
            double c = coeff[m];
            if (c == 0.0) continue;

            int u = idxU[m];
            int v = idxV[m];
            int k = varIndex[u, v];
            if (k < 0)
            {
                effRhs -= cps[u, v] * c;
            }
            else
            {
                freeVar[freeCount] = k;
                freeCoeff[freeCount] = c;
                freeCount++;
            }
        }

        if (freeCount == 0)
            return;

        for (int a = 0; a < freeCount; a++)
        {
            double wca = weight * freeCoeff[a];
            int rowBase = 3 * freeVar[a];

            g[rowBase] += wca * effRhs.X;
            g[rowBase + 1] += wca * effRhs.Y;
            g[rowBase + 2] += wca * effRhs.Z;

            for (int b = 0; b < freeCount; b++)
            {
                double wcab = wca * freeCoeff[b];
                int colBase = 3 * freeVar[b];
                h[rowBase, colBase] += wcab;
                h[rowBase + 1, colBase + 1] += wcab;
                h[rowBase + 2, colBase + 2] += wcab;
            }
        }
    }

    private static EdgeSample[] GetCollocationSamples(EdgeBoundaryInput edge, int minCount)
    {
        if (edge.Samples.Length >= minCount)
            return edge.Samples;

        var resampled = new EdgeSample[minCount];
        for (int i = 0; i < minCount; i++)
        {
            double t = (double)i / (minCount - 1);
            resampled[i] = EvaluateEdgeSample(edge, t);
        }
        return resampled;
    }

    private static EdgeSample EvaluateEdgeSample(EdgeBoundaryInput edge, double t)
    {
        var samples = edge.Samples;
        if (samples.Length == 1)
            return samples[0];

        t = System.Math.Clamp(t, 0.0, 1.0);
        if (t <= samples[0].NormalizedU)
            return samples[0];
        if (t >= samples[^1].NormalizedU)
            return samples[^1];

        int lo = 0;
        int hi = samples.Length - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (samples[mid].NormalizedU <= t)
                lo = mid;
            else
                hi = mid;
        }

        var s0 = samples[lo];
        var s1 = samples[hi];
        double dt = s1.NormalizedU - s0.NormalizedU;
        double u = dt > 1e-14 ? System.Math.Clamp((t - s0.NormalizedU) / dt, 0.0, 1.0) : 0.0;

        Vec3 pos = Vec3.Lerp(s0.Position, s1.Position, u);
        Vec3 normal = Vec3.Lerp(s0.SurfaceNormal, s1.SurfaceNormal, u).UnitizeOrDefault(s0.SurfaceNormal);
        Vec3 edgeTan = Vec3.Lerp(s0.EdgeTangent, s1.EdgeTangent, u).ProjectOntoPlane(normal).UnitizeOrDefault(s0.EdgeTangent);
        Vec3 crossTan = Vec3.Lerp(s0.CrossTangent, s1.CrossTangent, u).ProjectOntoPlane(normal).UnitizeOrDefault(s0.CrossTangent);

        Vec3? isoCross = null;
        if (s0.IsoCrossDirection.HasValue && s1.IsoCrossDirection.HasValue)
            isoCross = Vec3.Lerp(s0.IsoCrossDirection.Value, s1.IsoCrossDirection.Value, u).UnitizeOrDefault(s0.IsoCrossDirection.Value);
        else
            isoCross = s0.IsoCrossDirection ?? s1.IsoCrossDirection;

        return new EdgeSample(
            NormalizedU: t,
            Position: pos,
            EdgeTangent: edgeTan,
            CrossTangent: crossTan,
            SurfaceNormal: normal,
            KappaEE: s0.KappaEE + (s1.KappaEE - s0.KappaEE) * u,
            KappaEC: s0.KappaEC + (s1.KappaEC - s0.KappaEC) * u,
            KappaCC: s0.KappaCC + (s1.KappaCC - s0.KappaCC) * u,
            HasSurface: s0.HasSurface && s1.HasSurface,
            CrossCurvatureRate: s0.CrossCurvatureRate + (s1.CrossCurvatureRate - s0.CrossCurvatureRate) * u,
            IsoCrossDirection: isoCross);
    }

    private static double ComputeCharacteristicScale(Vec3[,] cps)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        double d1 = Vec3.Distance(cps[0, 0], cps[nU - 1, 0]);
        double d2 = Vec3.Distance(cps[0, nV - 1], cps[nU - 1, nV - 1]);
        double d3 = Vec3.Distance(cps[0, 0], cps[0, nV - 1]);
        double d4 = Vec3.Distance(cps[nU - 1, 0], cps[nU - 1, nV - 1]);
        double mean = 0.25 * (d1 + d2 + d3 + d4);
        return System.Math.Max(mean, 1e-4);
    }

    private static bool ValidateFinite(Vec3[,] cps)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                var p = cps[i, j];
                if (!double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z))
                    return false;
            }
        }
        return true;
    }

    private static SquareSolveResult Fail(string message) => new()
    {
        Success = false,
        ErrorMessage = message
    };
}
