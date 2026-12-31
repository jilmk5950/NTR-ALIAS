using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Solver;

/// <summary>
/// Normalized continuity error ratios (<= 1.0 means passing) with strict lexicographic priority:
/// G0 -> G1 -> G2 -> G3.
/// </summary>
public readonly record struct RibbonPriorityScore(
    double G0Ratio,
    double G1Ratio,
    double G2Ratio,
    double G3Ratio = 0.0)
{
    public double MaxRatio => System.Math.Max(
        System.Math.Max(G0Ratio, G1Ratio),
        System.Math.Max(G2Ratio, G3Ratio));

    public bool Passes => MaxRatio <= 1.0;

    /// <summary>
    /// Returns true if this score is strictly better than <paramref name="other"/>
    /// under strict lexicographic G0 -> G1 -> G2 -> G3 priority.
    /// </summary>
    public bool IsBetterThan(RibbonPriorityScore other)
    {
        if (G0Ratio > 1.0 || other.G0Ratio > 1.0)
        {
            if (G0Ratio <= 1.0 && other.G0Ratio > 1.0) return true;
            if (other.G0Ratio <= 1.0 && G0Ratio > 1.0) return false;
            return G0Ratio < other.G0Ratio;
        }
        if (G1Ratio > 1.0 || other.G1Ratio > 1.0)
        {
            if (G1Ratio <= 1.0 && other.G1Ratio > 1.0) return true;
            if (other.G1Ratio <= 1.0 && G1Ratio > 1.0) return false;
            return G1Ratio < other.G1Ratio;
        }
        if (G2Ratio > 1.0 || other.G2Ratio > 1.0)
        {
            if (G2Ratio <= 1.0 && other.G2Ratio > 1.0) return true;
            if (other.G2Ratio <= 1.0 && G2Ratio > 1.0) return false;
            return G2Ratio < other.G2Ratio;
        }
        if (G3Ratio > 1.0 || other.G3Ratio > 1.0)
        {
            if (G3Ratio <= 1.0 && other.G3Ratio > 1.0) return true;
            if (other.G3Ratio <= 1.0 && G3Ratio > 1.0) return false;
            return G3Ratio < other.G3Ratio;
        }

        double weightedThis = G0Ratio + 0.5 * G1Ratio + 0.25 * G2Ratio + 0.125 * G3Ratio;
        double weightedOther = other.G0Ratio + 0.5 * other.G1Ratio + 0.25 * other.G2Ratio + 0.125 * other.G3Ratio;
        return weightedThis < weightedOther;
    }

    public bool ImprovedMeaningfullyOver(RibbonPriorityScore previous)
    {
        if (!IsBetterThan(previous))
            return false;

        // Crossing any pass threshold (<= 1.0) that previous failed is always meaningful.
        if (G0Ratio <= 1.0 && previous.G0Ratio > 1.0) return true;
        if (G1Ratio <= 1.0 && previous.G1Ratio > 1.0) return true;
        if (G2Ratio <= 1.0 && previous.G2Ratio > 1.0) return true;
        if (G3Ratio <= 1.0 && previous.G3Ratio > 1.0) return true;

        // Otherwise require >= 5% reduction on the active highest-priority failing metric.
        if (previous.G0Ratio > 1.0) return G0Ratio < previous.G0Ratio * 0.95;
        if (previous.G1Ratio > 1.0) return G1Ratio < previous.G1Ratio * 0.95;
        if (previous.G2Ratio > 1.0) return G2Ratio < previous.G2Ratio * 0.95;
        if (previous.G3Ratio > 1.0) return G3Ratio < previous.G3Ratio * 0.95;

        return G0Ratio < previous.G0Ratio * 0.95 ||
               G1Ratio < previous.G1Ratio * 0.95 ||
               G2Ratio < previous.G2Ratio * 0.95 ||
               G3Ratio < previous.G3Ratio * 0.95;
    }
}

/// <summary>
/// Candidate solution returned by a Ribbon command's fixed-knot solver callback.
/// </summary>
public readonly record struct RibbonCandidate<TResult>(
    TResult Payload,
    RibbonPriorityScore Score,
    double[] SampleU,
    double[] SampleResiduals);

/// <summary>
/// Shared Surface Structure refinement engine for all Ribbon Surface Family commands
/// (FreeformBlend, FreeformFillet, FreeformAcceleratedSurface, FreeformDraft).
/// Implements unified uniform-span auto probing (R1/R3), native adaptive C2 Bezier minimal-patch solving (R5),
/// and fixed-span C2 Bezier break rebalancing (R6).
/// </summary>
public static class RibbonStructureEngine
{
    public static readonly int[] DefaultUniformSpanProbes = { 2, 4, 8, 12, 16, 24, 32 };

    /// <summary>
    /// Enforces the domain invariant that Bezier Surfaces is only active under Multiple Surfaces.
    /// </summary>
    public static bool EffectiveBezierSurfaces(BlendOutputType outputType, bool bezierSurfaces)
        => outputType == BlendOutputType.MultipleSurfaces && bezierSurfaces;

    /// <summary>
    /// Computes normalized continuity priority score for a two-sided ribbon boundary pair.
    /// </summary>
    public static RibbonPriorityScore ComputePairPriorityScore(
        BoundaryContinuityMetrics side1Metrics,
        BoundaryContinuityMetrics side2Metrics,
        bool side1HasSurface,
        bool side2HasSurface,
        ContinuityOrder side1Continuity,
        ContinuityOrder side2Continuity,
        double positionTolerance)
    {
        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        double g0 = System.Math.Max(side1Metrics.MaxPositionError, side2Metrics.MaxPositionError) / g0Tol;

        double g1 = 0.0;
        if (side1HasSurface && side1Continuity >= ContinuityOrder.G1)
            g1 = System.Math.Max(g1, side1Metrics.MaxTangentAngleDeg / 0.1);
        if (side2HasSurface && side2Continuity >= ContinuityOrder.G1)
            g1 = System.Math.Max(g1, side2Metrics.MaxTangentAngleDeg / 0.1);

        double g2 = 0.0;
        if (side1HasSurface && side1Continuity >= ContinuityOrder.G2 && side1Metrics.MaxCurvatureAbsoluteError > 1e-4)
            g2 = System.Math.Max(g2, side1Metrics.MaxCurvatureAliasError / 0.05);
        if (side2HasSurface && side2Continuity >= ContinuityOrder.G2 && side2Metrics.MaxCurvatureAbsoluteError > 1e-4)
            g2 = System.Math.Max(g2, side2Metrics.MaxCurvatureAliasError / 0.05);

        double g3 = 0.0;
        if (side1HasSurface && side1Continuity >= ContinuityOrder.G3)
            g3 = System.Math.Max(g3, side1Metrics.MaxCurvatureRateError / 0.02);
        if (side2HasSurface && side2Continuity >= ContinuityOrder.G3)
            g3 = System.Math.Max(g3, side2Metrics.MaxCurvatureRateError / 0.02);

        return new RibbonPriorityScore(g0, g1, g2, g3);
    }

    /// <summary>
    /// Computes discrete curvature-variation weights along a boundary pair for Stage A initial break seeding.
    /// </summary>
    public static double[] ComputeBoundaryCurvatureWeights(EdgeSample[] side1, EdgeSample[]? side2 = null)
    {
        int n = side1.Length;
        var weights = new double[n];
        if (n < 3)
        {
            for (int i = 0; i < n; i++) weights[i] = 1.0;
            return weights;
        }

        static double DiscreteBend(EdgeSample[] s, int i)
        {
            Vec3 dPrev = s[i].Position - s[i - 1].Position;
            Vec3 dNext = s[i + 1].Position - s[i].Position;
            double lPrev = dPrev.Length;
            double lNext = dNext.Length;
            if (lPrev <= 1e-9 || lNext <= 1e-9)
                return 0.0;
            double cosA = System.Math.Clamp(Vec3.Dot(dPrev / lPrev, dNext / lNext), -1.0, 1.0);
            double angle = System.Math.Acos(cosA);
            double ds = 0.5 * (lPrev + lNext);
            return angle / System.Math.Max(ds, 1e-6);
        }

        double mean = 0.0;
        for (int i = 1; i < n - 1; i++)
        {
            double k = DiscreteBend(side1, i);
            if (side2 is not null && side2.Length == n)
                k = System.Math.Max(k, DiscreteBend(side2, i));
            weights[i] = k;
            mean += k;
        }
        mean /= System.Math.Max(n - 2, 1);

        double floor = System.Math.Max(mean * 0.1, 1e-6);
        weights[0] = System.Math.Max(weights[1], floor);
        weights[n - 1] = System.Math.Max(weights[n - 2], floor);
        for (int i = 1; i < n - 1; i++)
            weights[i] = System.Math.Max(weights[i], floor);

        return weights;
    }

    /// <summary>
    /// Mode R1 / R3: Unified uniform-knot U-span probing + 4-step binary search for the fewest spans
    /// satisfying continuity tolerances.
    /// </summary>
    public static TResult SolveAutoUniformUSpans<TResult>(
        int baseUDegree,
        int multiUDegree,
        int minUSpans,
        int maxUSpans,
        int? hintSpan,
        Func<int, int, (TResult Payload, RibbonPriorityScore Score)> solveNominal,
        Func<int, int, TResult>? resolveActual = null,
        (TResult Payload, RibbonPriorityScore Score)? precomputedFirst = null)
    {
        var first = precomputedFirst ?? solveNominal(baseUDegree, minUSpans);
        if (first.Score.Passes || maxUSpans <= minUSpans)
            return resolveActual is null ? first.Payload : resolveActual(baseUDegree, minUSpans);

        TResult evalBestPayload = first.Payload;
        RibbonPriorityScore bestScore = first.Score;
        int bestUDeg = baseUDegree;
        int bestSpans = minUSpans;
        int lastFailSpan = minUSpans;
        int stagnantSteps = 0;

        var probes = new List<int>(DefaultUniformSpanProbes.Length + 2);
        foreach (int p in DefaultUniformSpanProbes)
        {
            if (p > minUSpans && p <= maxUSpans)
                probes.Add(p);
        }
        if (hintSpan.HasValue && hintSpan.Value > minUSpans && hintSpan.Value <= maxUSpans && !probes.Contains(hintSpan.Value))
        {
            probes.Add(hintSpan.Value);
            probes.Sort();
        }
        if (probes.Count == 0 || probes[^1] < maxUSpans)
            probes.Add(maxUSpans);

        foreach (int span in probes)
        {
            var cand = solveNominal(multiUDegree, span);
            bool improved = cand.Score.IsBetterThan(bestScore);
            bool improvedMeaningfully = cand.Score.ImprovedMeaningfullyOver(bestScore);
            if (improved)
            {
                bestScore = cand.Score;
                evalBestPayload = cand.Payload;
                bestUDeg = multiUDegree;
                bestSpans = span;
            }

            if (cand.Score.Passes)
            {
                int lo = lastFailSpan;
                int hi = span;
                TResult minPass = cand.Payload;
                for (int iter = 0; iter < 4 && hi - lo > 1; iter++)
                {
                    int mid = (lo + hi) / 2;
                    var midRes = solveNominal(multiUDegree, mid);
                    if (midRes.Score.Passes)
                    {
                        hi = mid;
                        minPass = midRes.Payload;
                    }
                    else
                    {
                        lo = mid;
                    }
                }

                return resolveActual is null ? minPass : resolveActual(multiUDegree, hi);
            }

            if (improvedMeaningfully)
                stagnantSteps = 0;
            else
                stagnantSteps++;

            if (span >= 12 && stagnantSteps >= 2 && bestScore.G0Ratio <= 1.2)
                break;

            lastFailSpan = span;
        }

        return resolveActual is null ? evalBestPayload : resolveActual(bestUDeg, bestSpans);
    }

    /// <summary>
    /// Mode R5 (Auto + Multiple Surfaces + Bezier Surfaces):
    /// Solves natively in an adaptive C2 Bezier knot space (interior multiplicity max(1, degree - 2)),
    /// pinning any <paramref name="mandatoryBreaks"/> (parent segment boundaries) and inserting each
    /// additional C2 seam into the highest-residual interval until tolerances pass, yielding the
    /// minimum Bezier patch count with exact C2 inter-patch continuity.
    /// </summary>
    public static TResult SolveAutoAdaptiveC2Bezier<TResult>(
        int uDegree,
        int maxPatches,
        int maxControlPoints,
        Func<double[], RibbonCandidate<TResult>> solveNominalWithKnots,
        Func<double[], TResult>? resolveActualWithKnots = null,
        IReadOnlyList<double>? mandatoryBreaks = null,
        int minPatches = 1)
    {
        int clampedDeg = System.Math.Clamp(uDegree, 1, 9);
        var pinnedBreaks = SanitizeInteriorBreaks(mandatoryBreaks);
        int startPatches = System.Math.Max(System.Math.Max(1, minPatches), pinnedBreaks.Count + 1);
        int clampedMaxPatches = System.Math.Max(startPatches, maxPatches);

        var breaks = BuildInitialSeedBreaks(pinnedBreaks, startPatches);
        double[] startKnots = breaks.Count == 0
            ? BSplineBasis.CreateClampedUniformKnots(clampedDeg, 1)
            : BSplineBasis.CreateClampedC2BezierKnots(clampedDeg, breaks, maxControlPoints);

        var current = solveNominalWithKnots(startKnots);
        if (current.Score.Passes || clampedMaxPatches <= startPatches || maxControlPoints <= clampedDeg + 1)
            return resolveActualWithKnots is null ? current.Payload : resolveActualWithKnots(startKnots);

        double[] bestKnots = startKnots;
        var best = current;
        int stagnantIncrements = 0;
        int targetMult = clampedDeg <= 3 ? 1 : clampedDeg - 2;

        for (int nPatches = startPatches + 1; nPatches <= clampedMaxPatches; nPatches++)
        {
            // Keep full C2 multiplicity intact rather than silently downgrading to rigid C3/C4 B-splines
            // when sample conditioning runs out (always allow at least one split beyond startPatches).
            if (clampedDeg + nPatches > maxControlPoints)
                break;
            if (nPatches > startPatches + 1 && clampedDeg + 1 + (nPatches - 1) * targetMult > maxControlPoints)
                break;

            double minWidth = System.Math.Max(0.04, 0.25 / nPatches);
            if (!TrySelectNextBreak(breaks, current.SampleU, current.SampleResiduals, minWidth,
                    out double peakBreak, out double midBreak))
            {
                break;
            }

            // Evaluate error-weighted centroid break first; fallback to interval midpoint if peak placement regresses.
            var candBreaks = InsertSortedCopy(breaks, peakBreak);
            double[] candKnots = BSplineBasis.CreateClampedC2BezierKnots(clampedDeg, candBreaks, maxControlPoints);
            var cand = solveNominalWithKnots(candKnots);

            if (!cand.Score.Passes && System.Math.Abs(midBreak - peakBreak) > 1e-3)
            {
                var midBreaks = InsertSortedCopy(breaks, midBreak);
                double[] midKnots = BSplineBasis.CreateClampedC2BezierKnots(clampedDeg, midBreaks, maxControlPoints);
                var midCand = solveNominalWithKnots(midKnots);
                if (midCand.Score.IsBetterThan(cand.Score))
                {
                    cand = midCand;
                    candBreaks = midBreaks;
                    candKnots = midKnots;
                }
            }

            // Borderline rebalance: if reasonably close to passing at N patches, rebalance free seams before paying for N+1 patches.
            if (!cand.Score.Passes && cand.Score.MaxRatio <= 6.0)
            {
                var rebalanced = RebalanceBreaks(
                    clampedDeg, maxControlPoints, candBreaks, candKnots, cand,
                    solveNominalWithKnots, maxIterations: 3, minWidthFloor: minWidth,
                    pinnedBreaks: pinnedBreaks);
                if (rebalanced.Candidate.Score.IsBetterThan(cand.Score))
                {
                    cand = rebalanced.Candidate;
                    candBreaks = rebalanced.Breaks;
                    candKnots = rebalanced.Knots;
                }
            }

            bool improvedMeaningfully = cand.Score.Passes || cand.Score.ImprovedMeaningfullyOver(best.Score);
            breaks = candBreaks;
            current = cand;

            if (cand.Score.Passes)
                return resolveActualWithKnots is null ? cand.Payload : resolveActualWithKnots(candKnots);

            // Parsimony guard: only trade up to more Bezier patches when the bottleneck continuity metric
            // improves meaningfully (>= 5% or newly passes a tier), avoiding 20-32 patch explosions on noise floors.
            if (improvedMeaningfully)
            {
                best = cand;
                bestKnots = candKnots;
                stagnantIncrements = 0;
            }
            else
            {
                stagnantIncrements++;
            }

            if (stagnantIncrements >= 3)
                break;
        }

        return resolveActualWithKnots is null ? best.Payload : resolveActualWithKnots(bestKnots);
    }

    /// <summary>
    /// Mode R6 (Explicit Control + Multiple Surfaces + Bezier Surfaces):
    /// Optimizes internal C2 Bezier seam positions for a user-fixed patch count N via
    /// curvature seeding + damped error-equalization rebalancing while strictly preserving C2 inter-patch continuity
    /// and pinning any <paramref name="mandatoryBreaks"/> (parent segment boundaries).
    /// </summary>
    public static TResult SolveExplicitOptimizedC2Bezier<TResult>(
        int uDegree,
        int targetPatches,
        int maxControlPoints,
        Func<double[], RibbonCandidate<TResult>> solveWithKnots,
        double[]? sampleUForSeeding = null,
        double[]? curvatureWeightsForSeeding = null,
        int maxRebalanceIterations = 3,
        IReadOnlyList<double>? mandatoryBreaks = null)
    {
        int clampedDeg = System.Math.Clamp(uDegree, 1, 9);
        var pinnedBreaks = SanitizeInteriorBreaks(mandatoryBreaks);
        int nPatches = System.Math.Max(1, System.Math.Max(targetPatches, pinnedBreaks.Count + 1));

        if (nPatches <= 1)
        {
            double[] singleKnots = BSplineBasis.CreateClampedUniformKnots(clampedDeg, 1);
            return solveWithKnots(singleKnots).Payload;
        }

        double minWidth = System.Math.Max(0.06, 0.35 / nPatches);

        // Stage A1: Uniform breaks baseline (respecting any pinned parent segment boundaries).
        var uniformBreaks = BuildInitialSeedBreaks(pinnedBreaks, nPatches);

        double[] bestKnots = BSplineBasis.CreateClampedC2BezierKnots(clampedDeg, uniformBreaks, maxControlPoints);
        var bestBreaks = uniformBreaks;
        var best = solveWithKnots(bestKnots);

        if (best.Score.Passes || pinnedBreaks.Count >= nPatches - 1)
            return best.Payload;

        // Stage A2: Curvature-variation equalized seeding when curvature varies strongly along U (> 3x)
        // and no parent seams are pinned.
        if (pinnedBreaks.Count == 0 &&
            sampleUForSeeding is not null && curvatureWeightsForSeeding is not null &&
            sampleUForSeeding.Length == curvatureWeightsForSeeding.Length &&
            sampleUForSeeding.Length >= 5 &&
            TryBuildCurvatureSeedBreaks(sampleUForSeeding, curvatureWeightsForSeeding, nPatches, minWidth, out var curvBreaks))
        {
            double[] curvKnots = BSplineBasis.CreateClampedC2BezierKnots(clampedDeg, curvBreaks, maxControlPoints);
            var curvCand = solveWithKnots(curvKnots);
            if (curvCand.Score.IsBetterThan(best.Score))
            {
                best = curvCand;
                bestBreaks = curvBreaks;
                bestKnots = curvKnots;
                if (best.Score.Passes)
                    return best.Payload;
            }
        }

        // Stage C: Damped adaptive break rebalancing to equalize peak residual across the fixed N patches
        // while keeping any mandatory parent seams pinned.
        var rebalanced = RebalanceBreaks(
            clampedDeg, maxControlPoints, bestBreaks, bestKnots, best,
            solveWithKnots, maxRebalanceIterations, minWidthFloor: minWidth,
            pinnedBreaks: pinnedBreaks);

        return rebalanced.Candidate.Payload;
    }

    private static List<double> SanitizeInteriorBreaks(IReadOnlyList<double>? raw)
    {
        var result = new List<double>();
        if (raw is null || raw.Count == 0)
            return result;

        var sorted = new List<double>(raw.Count);
        for (int i = 0; i < raw.Count; i++)
        {
            double b = raw[i];
            if (double.IsFinite(b) && b > 1e-4 && b < 1.0 - 1e-4)
                sorted.Add(b);
        }
        sorted.Sort();
        for (int i = 0; i < sorted.Count; i++)
        {
            if (result.Count == 0 || sorted[i] - result[^1] > 1e-4)
                result.Add(sorted[i]);
        }
        return result;
    }

    private static List<double> BuildInitialSeedBreaks(List<double> pinnedBreaks, int totalPatches)
    {
        if (totalPatches <= 1)
            return new List<double>();

        if (pinnedBreaks.Count == 0)
        {
            var uniform = new List<double>(totalPatches - 1);
            for (int k = 1; k < totalPatches; k++)
                uniform.Add((double)k / totalPatches);
            return uniform;
        }

        int baseSegs = pinnedBreaks.Count + 1;
        if (totalPatches <= baseSegs)
            return new List<double>(pinnedBreaks);

        // Allocate extra patches proportionally to parent segment widths so every pinned seam is preserved exactly.
        int extra = totalPatches - baseSegs;
        var segWidths = new double[baseSegs];
        var segSubs = new int[baseSegs];
        for (int s = 0; s < baseSegs; s++)
        {
            double lo = s == 0 ? 0.0 : pinnedBreaks[s - 1];
            double hi = s == baseSegs - 1 ? 1.0 : pinnedBreaks[s];
            segWidths[s] = System.Math.Max(hi - lo, 1e-6);
            segSubs[s] = 1;
        }

        for (int e = 0; e < extra; e++)
        {
            int widest = 0;
            double bestAvg = segWidths[0] / segSubs[0];
            for (int s = 1; s < baseSegs; s++)
            {
                double avg = segWidths[s] / segSubs[s];
                if (avg > bestAvg)
                {
                    bestAvg = avg;
                    widest = s;
                }
            }
            segSubs[widest]++;
        }

        var seeded = new List<double>(totalPatches - 1);
        for (int s = 0; s < baseSegs; s++)
        {
            double lo = s == 0 ? 0.0 : pinnedBreaks[s - 1];
            double hi = s == baseSegs - 1 ? 1.0 : pinnedBreaks[s];
            int sub = segSubs[s];
            for (int k = 1; k < sub; k++)
                seeded.Add(lo + (hi - lo) * k / sub);
            if (s < pinnedBreaks.Count)
                seeded.Add(pinnedBreaks[s]);
        }
        return seeded;
    }

    private static (List<double> Breaks, double[] Knots, RibbonCandidate<TResult> Candidate) RebalanceBreaks<TResult>(
        int uDegree,
        int maxControlPoints,
        List<double> startBreaks,
        double[] startKnots,
        RibbonCandidate<TResult> startCandidate,
        Func<double[], RibbonCandidate<TResult>> solveWithKnots,
        int maxIterations,
        double minWidthFloor,
        IReadOnlyList<double>? pinnedBreaks = null)
    {
        var bestBreaks = new List<double>(startBreaks);
        double[] bestKnots = startKnots;
        var best = startCandidate;
        int nPatches = bestBreaks.Count + 1;
        if (nPatches <= 1 || maxIterations <= 0)
            return (bestBreaks, bestKnots, best);

        bool hasPinned = pinnedBreaks is { Count: > 0 };
        if (hasPinned && pinnedBreaks!.Count >= bestBreaks.Count)
            return (bestBreaks, bestKnots, best);

        double minWidth = System.Math.Min(minWidthFloor, 0.85 / nPatches);
        const double gamma = 0.45;

        for (int iter = 0; iter < maxIterations; iter++)
        {
            double[] patchErrors = ComputePerPatchMaxResiduals(bestBreaks, best.SampleU, best.SampleResiduals);

            List<double> targetBreaks;
            if (!hasPinned)
            {
                double minE = double.MaxValue;
                double maxE = 0.0;
                for (int m = 0; m < nPatches; m++)
                {
                    if (patchErrors[m] < minE) minE = patchErrors[m];
                    if (patchErrors[m] > maxE) maxE = patchErrors[m];
                }

                if (maxE <= 1e-9 || maxE / System.Math.Max(minE, 1e-6) < 1.12)
                    break;

                var targetWidths = new double[nPatches];
                for (int m = 0; m < nPatches; m++)
                {
                    double lo = m == 0 ? 0.0 : bestBreaks[m - 1];
                    double hi = m == nPatches - 1 ? 1.0 : bestBreaks[m];
                    double curW = System.Math.Max(hi - lo, 1e-6);
                    double errFloor = System.Math.Max(patchErrors[m], maxE * 0.05);
                    targetWidths[m] = curW * System.Math.Pow(errFloor, -gamma);
                }

                NormalizeAndClampWidths(targetWidths, minWidth);

                targetBreaks = new List<double>(nPatches - 1);
                double acc = 0.0;
                for (int m = 0; m < nPatches - 1; m++)
                {
                    acc += targetWidths[m];
                    targetBreaks.Add(acc);
                }
            }
            else
            {
                // Rebalance free interior breaks strictly inside each parent interval between pinned seams.
                targetBreaks = new List<double>(bestBreaks.Count);
                bool anyMoved = false;
                int segCount = pinnedBreaks!.Count + 1;
                int patchCursor = 0;

                for (int s = 0; s < segCount; s++)
                {
                    double segLo = s == 0 ? 0.0 : pinnedBreaks[s - 1];
                    double segHi = s == segCount - 1 ? 1.0 : pinnedBreaks[s];
                    double segW = System.Math.Max(segHi - segLo, 1e-6);

                    var localFree = new List<double>();
                    for (int i = 0; i < bestBreaks.Count; i++)
                    {
                        double b = bestBreaks[i];
                        if (b > segLo + 1e-5 && b < segHi - 1e-5)
                            localFree.Add(b);
                    }

                    int localN = localFree.Count + 1;
                    if (localN > 1)
                    {
                        double minE = double.MaxValue;
                        double maxE = 0.0;
                        for (int m = 0; m < localN; m++)
                        {
                            double e = patchErrors[patchCursor + m];
                            if (e < minE) minE = e;
                            if (e > maxE) maxE = e;
                        }

                        if (maxE > 1e-9 && maxE / System.Math.Max(minE, 1e-6) >= 1.12)
                        {
                            anyMoved = true;
                            var localWidths = new double[localN];
                            for (int m = 0; m < localN; m++)
                            {
                                double lo = m == 0 ? segLo : localFree[m - 1];
                                double hi = m == localN - 1 ? segHi : localFree[m];
                                double curW = System.Math.Max(hi - lo, 1e-6);
                                double errFloor = System.Math.Max(patchErrors[patchCursor + m], maxE * 0.05);
                                localWidths[m] = curW * System.Math.Pow(errFloor, -gamma);
                            }

                            double localMinFrac = System.Math.Min(minWidth / segW, 0.85 / localN);
                            NormalizeAndClampWidths(localWidths, localMinFrac);
                            double acc = segLo;
                            for (int m = 0; m < localN - 1; m++)
                            {
                                acc += localWidths[m] * segW;
                                targetBreaks.Add(acc);
                            }
                        }
                        else
                        {
                            targetBreaks.AddRange(localFree);
                        }
                    }

                    patchCursor += localN;
                    if (s < pinnedBreaks.Count)
                        targetBreaks.Add(pinnedBreaks[s]);
                }

                if (!anyMoved)
                    break;
            }

            // Try damping beta = 0.7 first, then half-step beta = 0.35 if overshoot occurs.
            bool accepted = false;
            foreach (double beta in new[] { 0.70, 0.35 })
            {
                var trialBreaks = new List<double>(nPatches - 1);
                for (int k = 0; k < nPatches - 1; k++)
                    trialBreaks.Add((1.0 - beta) * bestBreaks[k] + beta * targetBreaks[k]);

                double[] trialKnots = BSplineBasis.CreateClampedC2BezierKnots(uDegree, trialBreaks, maxControlPoints);
                var cand = solveWithKnots(trialKnots);
                if (cand.Score.IsBetterThan(best.Score))
                {
                    best = cand;
                    bestBreaks = trialBreaks;
                    bestKnots = trialKnots;
                    accepted = true;
                    break;
                }
            }

            if (!accepted || best.Score.Passes)
                break;
        }

        return (bestBreaks, bestKnots, best);
    }

    private static bool TrySelectNextBreak(
        List<double> existingBreaks,
        double[] sampleU,
        double[] sampleResiduals,
        double minWidth,
        out double peakBreak,
        out double midBreak)
    {
        peakBreak = 0.5;
        midBreak = 0.5;

        int nPatches = existingBreaks.Count + 1;
        int bestSpan = -1;
        double bestSpanErr = -1.0;

        for (int m = 0; m < nPatches; m++)
        {
            double lo = m == 0 ? 0.0 : existingBreaks[m - 1];
            double hi = m == nPatches - 1 ? 1.0 : existingBreaks[m];
            if (hi - lo <= 2.0 * minWidth + 1e-4)
                continue;

            double maxErr = 0.0;
            for (int i = 0; i < sampleU.Length; i++)
            {
                double u = sampleU[i];
                if (u >= lo - 1e-9 && u <= hi + 1e-9 && sampleResiduals[i] > maxErr)
                    maxErr = sampleResiduals[i];
            }

            if (maxErr > bestSpanErr)
            {
                bestSpanErr = maxErr;
                bestSpan = m;
            }
        }

        if (bestSpan < 0)
        {
            // Fallback: split widest remaining span if all spans are narrow.
            double widest = 0.0;
            for (int m = 0; m < nPatches; m++)
            {
                double lo = m == 0 ? 0.0 : existingBreaks[m - 1];
                double hi = m == nPatches - 1 ? 1.0 : existingBreaks[m];
                if (hi - lo > widest)
                {
                    widest = hi - lo;
                    bestSpan = m;
                }
            }
            if (bestSpan < 0 || widest <= 2e-3)
                return false;
        }

        double spanLo = bestSpan == 0 ? 0.0 : existingBreaks[bestSpan - 1];
        double spanHi = bestSpan == nPatches - 1 ? 1.0 : existingBreaks[bestSpan];
        midBreak = 0.5 * (spanLo + spanHi);

        // Compute error-weighted centroid focused on the top half of residuals within the target span.
        double threshold = 0.5 * System.Math.Max(bestSpanErr, 0.0);
        double wSum = 0.0;
        double uSum = 0.0;
        for (int i = 0; i < sampleU.Length; i++)
        {
            double u = sampleU[i];
            if (u <= spanLo + 1e-9 || u >= spanHi - 1e-9)
                continue;
            double r = sampleResiduals[i];
            if (r < threshold)
                continue;
            double w = r * r;
            wSum += w;
            uSum += w * u;
        }

        double rawBreak = wSum > 1e-12 ? uSum / wSum : midBreak;
        double effMargin = System.Math.Min(minWidth, 0.45 * (spanHi - spanLo));
        peakBreak = System.Math.Clamp(rawBreak, spanLo + effMargin, spanHi - effMargin);
        return true;
    }

    private static double[] ComputePerPatchMaxResiduals(
        List<double> breaks,
        double[] sampleU,
        double[] sampleResiduals)
    {
        int nPatches = breaks.Count + 1;
        var patchErrors = new double[nPatches];

        for (int i = 0; i < sampleU.Length; i++)
        {
            double u = sampleU[i];
            int m = 0;
            while (m < breaks.Count && u > breaks[m])
                m++;
            if (sampleResiduals[i] > patchErrors[m])
                patchErrors[m] = sampleResiduals[i];
        }

        return patchErrors;
    }

    private static bool TryBuildCurvatureSeedBreaks(
        double[] sampleU,
        double[] curvWeights,
        int nPatches,
        double minWidth,
        out List<double> breaks)
    {
        breaks = new List<double>(nPatches - 1);
        int n = sampleU.Length;
        var cdf = new double[n];
        cdf[0] = 0.0;
        for (int i = 1; i < n; i++)
        {
            double du = System.Math.Max(sampleU[i] - sampleU[i - 1], 0.0);
            double w = 0.5 * (curvWeights[i - 1] + curvWeights[i]);
            cdf[i] = cdf[i - 1] + du * System.Math.Sqrt(System.Math.Max(w, 1e-12));
        }

        double total = cdf[^1];
        if (total <= 1e-9)
            return false;

        // Only trigger curvature seeding when curvature density varies meaningfully (> 3x) across uniform bins.
        double minBin = double.MaxValue;
        double maxBin = 0.0;
        for (int m = 0; m < nPatches; m++)
        {
            double c0 = SampleCdf(sampleU, cdf, (double)m / nPatches);
            double c1 = SampleCdf(sampleU, cdf, (double)(m + 1) / nPatches);
            double bin = c1 - c0;
            if (bin < minBin) minBin = bin;
            if (bin > maxBin) maxBin = bin;
        }
        if (maxBin / System.Math.Max(minBin, 1e-9) < 3.0)
            return false;

        var rawWidths = new double[nPatches];
        double prevU = 0.0;
        for (int k = 1; k < nPatches; k++)
        {
            double target = total * k / nPatches;
            double uBreak = InvertCdf(sampleU, cdf, target);
            rawWidths[k - 1] = System.Math.Max(uBreak - prevU, 1e-6);
            prevU = uBreak;
        }
        rawWidths[nPatches - 1] = System.Math.Max(1.0 - prevU, 1e-6);

        NormalizeAndClampWidths(rawWidths, System.Math.Min(minWidth, 0.85 / nPatches));
        double acc = 0.0;
        for (int k = 0; k < nPatches - 1; k++)
        {
            acc += rawWidths[k];
            breaks.Add(acc);
        }

        return true;
    }

    private static double SampleCdf(double[] sampleU, double[] cdf, double uQuery)
    {
        if (uQuery <= sampleU[0]) return cdf[0];
        if (uQuery >= sampleU[^1]) return cdf[^1];
        for (int i = 1; i < sampleU.Length; i++)
        {
            if (sampleU[i] >= uQuery)
            {
                double denom = System.Math.Max(sampleU[i] - sampleU[i - 1], 1e-12);
                double t = (uQuery - sampleU[i - 1]) / denom;
                return cdf[i - 1] + t * (cdf[i] - cdf[i - 1]);
            }
        }
        return cdf[^1];
    }

    private static double InvertCdf(double[] sampleU, double[] cdf, double target)
    {
        if (target <= cdf[0]) return sampleU[0];
        if (target >= cdf[^1]) return sampleU[^1];
        for (int i = 1; i < cdf.Length; i++)
        {
            if (cdf[i] >= target)
            {
                double denom = System.Math.Max(cdf[i] - cdf[i - 1], 1e-12);
                double t = (target - cdf[i - 1]) / denom;
                return sampleU[i - 1] + t * (sampleU[i] - sampleU[i - 1]);
            }
        }
        return sampleU[^1];
    }

    private static void NormalizeAndClampWidths(double[] widths, double minWidth)
    {
        int n = widths.Length;
        double sum = 0.0;
        for (int i = 0; i < n; i++) sum += widths[i];
        if (sum <= 1e-12)
        {
            for (int i = 0; i < n; i++) widths[i] = 1.0 / n;
            return;
        }
        for (int i = 0; i < n; i++) widths[i] /= sum;

        // Iteratively project onto the simplex {w_i >= minWidth, sum(w_i) == 1}.
        for (int pass = 0; pass < n; pass++)
        {
            double deficit = 0.0;
            double freeExcess = 0.0;
            for (int i = 0; i < n; i++)
            {
                if (widths[i] < minWidth)
                {
                    deficit += minWidth - widths[i];
                    widths[i] = minWidth;
                }
                else
                {
                    freeExcess += widths[i] - minWidth;
                }
            }
            if (deficit <= 1e-12 || freeExcess <= 1e-12)
                break;

            double shrink = System.Math.Clamp(deficit / freeExcess, 0.0, 1.0);
            for (int i = 0; i < n; i++)
            {
                if (widths[i] > minWidth)
                    widths[i] -= (widths[i] - minWidth) * shrink;
            }
        }

        double finalSum = 0.0;
        for (int i = 0; i < n; i++) finalSum += widths[i];
        for (int i = 0; i < n; i++) widths[i] /= finalSum;
    }

    private static List<double> InsertSortedCopy(List<double> sorted, double val)
    {
        var copy = new List<double>(sorted.Count + 1);
        bool inserted = false;
        for (int i = 0; i < sorted.Count; i++)
        {
            if (!inserted && val < sorted[i])
            {
                copy.Add(val);
                inserted = true;
            }
            copy.Add(sorted[i]);
        }
        if (!inserted)
            copy.Add(val);
        return copy;
    }

    /// <summary>
    /// Enforces exact G0 seam position match between adjacent U-patches by averaging shared boundary CV columns.
    /// </summary>
    public static void CoupleG0SeamColumns(IReadOnlyList<BSplineSurfaceData> patches, bool isClosedChain)
    {
        int count = patches.Count;
        int seamPairs = isClosedChain ? count : count - 1;
        for (int k = 0; k < seamPairs; k++)
        {
            var left = patches[k];
            var right = patches[(k + 1) % count];
            if (left.VCount != right.VCount || left.UCount < 2 || right.UCount < 2)
                continue;

            int lLast = left.UCount - 1;
            int vCount = left.VCount;
            for (int j = 0; j < vCount; j++)
            {
                Vec3 seamPt = (left.ControlPoints[lLast, j] + right.ControlPoints[0, j]) * 0.5;
                left.ControlPoints[lLast, j] = seamPt;
                right.ControlPoints[0, j] = seamPt;
            }
        }
    }
}
