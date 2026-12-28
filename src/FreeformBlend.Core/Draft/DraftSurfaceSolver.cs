using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Draft;

/// <summary>
/// Pure-C# mathematical kernel for Alias 2026 Multi-Surface Draft (FreeformDraft).
/// Produces strictly non-rational B-Spline surfaces (Weights == null).
/// </summary>
public static class DraftSurfaceSolver
{
    /// <summary>
    /// Solves a single input sub-chain into one or more non-rational draft surface patches.
    /// </summary>
    public static DraftSolveResult Solve(
        DraftSubChainInput subChain,
        DraftParameters parameters,
        Vec3? resolvedPullVector = null,
        double positionTolerance = 1e-3)
    {
        ArgumentNullException.ThrowIfNull(subChain);
        return Solve(new[] { subChain }, parameters, resolvedPullVector, positionTolerance);
    }

    /// <summary>
    /// Solves all input sub-chains into non-rational draft surface patches with G0 and steep-slope diagnostics.
    /// </summary>
    public static DraftSolveResult Solve(
        IReadOnlyList<DraftSubChainInput> subChains,
        DraftParameters parameters,
        Vec3? resolvedPullVector = null,
        double positionTolerance = 1e-3)
    {
        ArgumentNullException.ThrowIfNull(subChains);
        ArgumentNullException.ThrowIfNull(parameters);

        Vec3 pull = resolvedPullVector.HasValue && resolvedPullVector.Value.TryUnitize(out var uPull)
            ? uPull
            : DraftFrameBuilder.ResolvePullVector(parameters.PullVector);

        double length = parameters.EffectiveLength;
        double safeTol = positionTolerance > 1e-7 ? positionTolerance : 1e-3;

        var patches = new List<DraftPatchResult>();
        double maxG0Error = 0.0;
        bool anySteepWarning = false;
        int maxUDeg = 0;
        int maxUSpans = 0;
        int maxVDeg = 0;
        int maxVSpans = 0;

        for (int chainIdx = 0; chainIdx < subChains.Count; chainIdx++)
        {
            DraftSubChainInput subChain = subChains[chainIdx];
            if (subChain.Samples is null || subChain.Samples.Length < 2)
                continue;

            var chainPatches = SolveSubChain(subChain, parameters, pull, length, safeTol);
            foreach (var patch in chainPatches)
            {
                patches.Add(patch);
                if (patch.MaxBaseG0Error > maxG0Error)
                    maxG0Error = patch.MaxBaseG0Error;
                if (patch.HasSteepSlopeWarning)
                    anySteepWarning = true;
                if (patch.Surface.UDegree > maxUDeg)
                    maxUDeg = patch.Surface.UDegree;
                if (patch.Surface.USpans > maxUSpans)
                    maxUSpans = patch.Surface.USpans;
                if (patch.Surface.VDegree > maxVDeg)
                    maxVDeg = patch.Surface.VDegree;
                if (patch.Surface.VSpans > maxVSpans)
                    maxVSpans = patch.Surface.VSpans;
            }
        }

        return new DraftSolveResult
        {
            Patches = patches,
            MaxBaseG0Error = maxG0Error,
            HasSteepSlopeWarning = anySteepWarning,
            MaxUDegree = maxUDeg,
            MaxUSpans = maxUSpans,
            MaxVDegree = maxVDeg,
            MaxVSpans = maxVSpans
        };
    }

    private static List<DraftPatchResult> SolveSubChain(
        DraftSubChainInput subChain,
        DraftParameters parameters,
        Vec3 pull,
        double length,
        double positionTolerance)
    {
        // In Multiple Surfaces mode, solve each atomic segment independently so every segment
        // preserves its own exact curve type (e.g. straight lines stay U-degree 1 / 1 span).
        if (parameters.OutputType == BlendOutputType.MultipleSurfaces &&
            subChain.AtomicSegments is { Count: > 1 } atomicSegments)
        {
            var perSegmentResults = new List<DraftPatchResult>();
            int nextSegIdxSide0 = 0;
            int nextSegIdxSide1 = 0;

            for (int a = 0; a < atomicSegments.Count; a++)
            {
                DraftSubChainInput atom = atomicSegments[a];
                if (atom.Samples is null || atom.Samples.Length < 2)
                    continue;

                var atomPatches = SolveSingleUnit(atom, parameters, pull, length, positionTolerance, allowBreakSplit: false);
                foreach (var p in atomPatches)
                {
                    int segIdx = p.IsSecondSide ? nextSegIdxSide1++ : nextSegIdxSide0++;
                    perSegmentResults.Add(new DraftPatchResult
                    {
                        Surface = p.Surface,
                        SubChainIndex = subChain.SubChainIndex,
                        SegmentIndex = segIdx,
                        IsSecondSide = p.IsSecondSide,
                        CornerGroupIndex = p.CornerGroupIndex,
                        MaxBaseG0Error = p.MaxBaseG0Error,
                        HasSteepSlopeWarning = p.HasSteepSlopeWarning
                    });
                }
            }

            return perSegmentResults;
        }

        return SolveSingleUnit(subChain, parameters, pull, length, positionTolerance, allowBreakSplit: true);
    }

    private static List<DraftPatchResult> SolveSingleUnit(
        DraftSubChainInput subChain,
        DraftParameters parameters,
        Vec3 pull,
        double length,
        double positionTolerance,
        bool allowBreakSplit)
    {
        EdgeSample[] samples = subChain.Samples;
        int nSamples = samples.Length;

        var uParams = new double[nSamples];
        var basePts = new Vec3[nSamples];
        for (int i = 0; i < nSamples; i++)
        {
            uParams[i] = samples[i].NormalizedU;
            basePts[i] = samples[i].Position;
        }

        Vec3[] dirsPos = DraftFrameBuilder.ComputeDirections(
            samples, parameters, pull, secondSide: false, out bool hasSteepWarning);

        var topPos = new Vec3[nSamples];
        for (int i = 0; i < nSamples; i++)
            topPos[i] = basePts[i] + dirsPos[i] * length;

        // Determine U-direction structure and fit base + offset rows.
        ResolveUStructureAndFit(
            subChain,
            parameters,
            uParams,
            basePts,
            topPos,
            positionTolerance,
            out int uDegree,
            out double[] uKnots,
            out Vec3[] rowBase,
            out Vec3[] rowTopPos);

        // Opposite side for DoubleSided is algebraically collinear: C - L*d = 2*C - (C + L*d).
        Vec3[]? rowTopNeg = null;
        if (parameters.DoubleSided)
        {
            rowTopNeg = new Vec3[rowBase.Length];
            for (int i = 0; i < rowBase.Length; i++)
                rowTopNeg[i] = rowBase[i] * 2.0 - rowTopPos[i];
        }

        var rawSurfaces = new List<(BSplineSurfaceData Surface, bool IsSecondSide, double BaseV)>();

        if (!parameters.DoubleSided)
        {
            rawSurfaces.Add((BuildRuledTwoRowSurface(uDegree, uKnots, rowBase, rowTopPos), false, 0.0));
        }
        else if (!parameters.DoubleSidedSingleSurface)
        {
            rawSurfaces.Add((BuildRuledTwoRowSurface(uDegree, uKnots, rowBase, rowTopPos), false, 0.0));
            rawSurfaces.Add((BuildRuledTwoRowSurface(uDegree, uKnots, rowBase, rowTopNeg!), true, 0.0));
        }
        else
        {
            // Double-sided single surface at ANY angle: strictly collinear V=1 single-span surface
            // from C - L*d to C + L*d, passing through the base curve exactly at v = 0.5.
            rawSurfaces.Add((BuildRuledTwoRowSurface(uDegree, uKnots, rowTopNeg!, rowTopPos), false, 0.5));
        }

        var results = new List<DraftPatchResult>();

        foreach (var (baseSurf, isSecondSide, baseV) in rawSurfaces)
        {
            double g0Err = MeasureBaseG0Error(baseSurf, uParams, basePts, baseV);

            List<BSplineSurfaceData> finalPatches;
            if (parameters.OutputType == BlendOutputType.MultipleSurfaces)
            {
                List<BSplineSurfaceData> splitPatches =
                    allowBreakSplit && subChain.SegmentBreakFractions is { Length: > 0 }
                        ? BSplineBasis.SplitSurfaceU(baseSurf, subChain.SegmentBreakFractions)
                        : new List<BSplineSurfaceData> { baseSurf };

                if (parameters.BezierSurfaces)
                {
                    finalPatches = new List<BSplineSurfaceData>();
                    foreach (var segSurf in splitPatches)
                        finalPatches.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(segSurf));
                }
                else
                {
                    finalPatches = splitPatches;
                }
            }
            else
            {
                finalPatches = new List<BSplineSurfaceData> { baseSurf };
            }

            for (int segIdx = 0; segIdx < finalPatches.Count; segIdx++)
            {
                results.Add(new DraftPatchResult
                {
                    Surface = finalPatches[segIdx],
                    SubChainIndex = subChain.SubChainIndex,
                    SegmentIndex = segIdx,
                    IsSecondSide = isSecondSide,
                    CornerGroupIndex = -1,
                    MaxBaseG0Error = g0Err,
                    HasSteepSlopeWarning = hasSteepWarning
                });
            }
        }

        return results;
    }

    private static void ResolveUStructureAndFit(
        DraftSubChainInput subChain,
        DraftParameters parameters,
        double[] uParams,
        Vec3[] basePts,
        Vec3[] topPos,
        double positionTolerance,
        out int uDegree,
        out double[] uKnots,
        out Vec3[] rowBase,
        out Vec3[] rowTopPos)
    {
        // Case A: Exact non-rational NURBS curve with full normalized knots (machine-zero G0 base lock).
        if (!parameters.ExplicitControl &&
            subChain.ExactDraftCurve is { } exactDraft &&
            !exactDraft.IsPeriodicClosed &&
            exactDraft.Degree >= 1 &&
            exactDraft.ControlPoints.Length > exactDraft.Degree &&
            exactDraft.Knots.Length == exactDraft.ControlPoints.Length + exactDraft.Degree + 1)
        {
            uDegree = exactDraft.Degree;
            uKnots = (double[])exactDraft.Knots.Clone();
            rowBase = (Vec3[])exactDraft.ControlPoints.Clone();
            rowTopPos = (uDegree == 1 && rowBase.Length == 2)
                ? new[] { topPos[0], topPos[^1] }
                : BSplineBasis.FitCurvePinnedEnds(uParams, topPos, uDegree, uKnots);
            return;
        }

        bool useClosedC2 = subChain.IsClosedLoop && subChain.IsC2ContinuousAtSeam;

        // Case B: Legacy ExactBoundaryCurve (uniform knots).
        if (!parameters.ExplicitControl &&
            subChain.ExactCurve is { } exact &&
            exact.ControlPoints.Length > exact.Degree &&
            exact.Degree >= 1)
        {
            uDegree = exact.Degree;
            int nCtrl = exact.ControlPoints.Length;
            int uSpans = System.Math.Max(1, nCtrl - uDegree);
            uKnots = BSplineBasis.CreateClampedUniformKnots(uDegree, uSpans);
            rowBase = (Vec3[])exact.ControlPoints.Clone();
            rowTopPos = (uDegree == 1 && rowBase.Length == 2)
                ? new[] { topPos[0], topPos[^1] }
                : FitRow(uParams, topPos, uDegree, uKnots, useClosedC2);
            return;
        }

        int nSamples = uParams.Length;
        double targetTol = System.Math.Max(positionTolerance, 1e-4);

        if (parameters.ExplicitControl)
        {
            uDegree = System.Math.Min(parameters.EffectiveUDegree, System.Math.Max(1, nSamples - 1));
            // Guarantee an overdetermined linear system (nCtrl < nSamples) so low-sample inputs can never explode.
            int maxSafeSpans = System.Math.Max(1, nSamples - uDegree - 2);
            int maxSpans = System.Math.Min(parameters.EffectiveMaxSpans, maxSafeSpans);
            int startSpans = (useClosedC2 && uDegree >= 2)
                ? System.Math.Min(maxSpans, System.Math.Max(1, 6 - uDegree))
                : 1;

            // Treat MaxSpans as a true upper bound (Alias "Max. Spans" semantics): stop at the fewest spans meeting tolerance.
            uKnots = BSplineBasis.CreateClampedUniformKnots(uDegree, startSpans);
            rowBase = FitRow(uParams, basePts, uDegree, uKnots, useClosedC2);
            double bestExplicitErr = MeasureCurveError(uDegree, uKnots, rowBase, uParams, basePts);

            for (int spans = startSpans + 1; spans <= maxSpans && bestExplicitErr > targetTol; spans++)
            {
                double[] trialKnots = BSplineBasis.CreateClampedUniformKnots(uDegree, spans);
                Vec3[] trialBase = FitRow(uParams, basePts, uDegree, trialKnots, useClosedC2);
                double trialErr = MeasureCurveError(uDegree, trialKnots, trialBase, uParams, basePts);
                if (trialErr < bestExplicitErr)
                {
                    uKnots = trialKnots;
                    rowBase = trialBase;
                    bestExplicitErr = trialErr;
                }
            }

            rowTopPos = FitRow(uParams, topPos, uDegree, uKnots, useClosedC2);
            return;
        }

        // Case C: Adaptive tolerance-driven non-rational fitting (rational circles/arcs, closed loops,
        // or multi-segment G1 chains merged into Single Surface).
        // For open rational arcs, prefer single-span cubic or quintic Bezier before introducing interior knots.
        if (!subChain.IsClosedLoop && nSamples >= 12)
        {
            foreach (int singleDeg in new[] { 3, 5 })
            {
                if (singleDeg >= nSamples - 1)
                    continue;
                double[] singleKnots = BSplineBasis.CreateClampedUniformKnots(singleDeg, 1);
                Vec3[] singleBase = FitRow(uParams, basePts, singleDeg, singleKnots, isClosedLoop: false);
                if (MeasureCurveError(singleDeg, singleKnots, singleBase, uParams, basePts) <= targetTol)
                {
                    uDegree = singleDeg;
                    uKnots = singleKnots;
                    rowBase = singleBase;
                    rowTopPos = FitRow(uParams, topPos, uDegree, uKnots, isClosedLoop: false);
                    return;
                }
            }
        }

        uDegree = System.Math.Min(3, System.Math.Max(1, nSamples - 1));
        int maxWellConditionedSpans = System.Math.Clamp((nSamples - uDegree - 1) / 2, 1, 48);
        int[] candidates = subChain.IsClosedLoop
            ? new[] { 8, 12, 16, 24, 32 }
            : new[] { 4, 8, 12, 16, 24, 32 };

        uKnots = BSplineBasis.CreateClampedUniformKnots(uDegree, System.Math.Min(candidates[0], maxWellConditionedSpans));
        rowBase = FitRow(uParams, basePts, uDegree, uKnots, useClosedC2);
        double bestErr = MeasureCurveError(uDegree, uKnots, rowBase, uParams, basePts);

        for (int c = 1; c < candidates.Length && bestErr > targetTol; c++)
        {
            int spans = System.Math.Min(candidates[c], maxWellConditionedSpans);
            if (useClosedC2 && uDegree >= 2 && uDegree + spans < 6)
                spans = System.Math.Max(spans, 6 - uDegree);

            double[] trialKnots = BSplineBasis.CreateClampedUniformKnots(uDegree, spans);
            Vec3[] trialBase = FitRow(uParams, basePts, uDegree, trialKnots, useClosedC2);
            double trialErr = MeasureCurveError(uDegree, trialKnots, trialBase, uParams, basePts);
            if (trialErr < bestErr)
            {
                uKnots = trialKnots;
                rowBase = trialBase;
                bestErr = trialErr;
            }
            if (spans >= maxWellConditionedSpans)
                break;
        }

        rowTopPos = FitRow(uParams, topPos, uDegree, uKnots, useClosedC2);
    }

    private static double MeasureCurveError(
        int degree,
        double[] knots,
        Vec3[] ctrlPts,
        double[] uParams,
        Vec3[] targetPts)
    {
        var crv = new BSplineCurveData { Degree = degree, Knots = knots, ControlPoints = ctrlPts, Weights = null };
        double maxErr = 0.0;
        for (int i = 0; i < uParams.Length; i++)
        {
            BSplineBasis.EvaluateCurve(crv, uParams[i], out Vec3 p, out _, out _, out _);
            double err = Vec3.Distance(p, targetPts[i]);
            if (err > maxErr)
                maxErr = err;
        }
        return maxErr;
    }

    private static Vec3[] FitRow(
        double[] uParams,
        Vec3[] points,
        int degree,
        double[] knots,
        bool isClosedLoop)
    {
        if (isClosedLoop && uParams.Length >= 4)
            return BSplineBasis.FitClosedC2Curve(uParams, points, degree, knots);

        return BSplineBasis.FitCurvePinnedEnds(uParams, points, degree, knots);
    }

    private static BSplineSurfaceData BuildRuledTwoRowSurface(
        int uDegree,
        double[] uKnots,
        Vec3[] row0,
        Vec3[] row1)
    {
        int uCount = row0.Length;
        var cps = new Vec3[uCount, 2];
        for (int i = 0; i < uCount; i++)
        {
            cps[i, 0] = row0[i];
            cps[i, 1] = row1[i];
        }

        return new BSplineSurfaceData
        {
            UDegree = uDegree,
            VDegree = 1,
            UKnots = (double[])uKnots.Clone(),
            VKnots = new[] { 0.0, 0.0, 1.0, 1.0 },
            ControlPoints = cps,
            Weights = null
        };
    }

    private static double MeasureBaseG0Error(
        BSplineSurfaceData surface,
        double[] uParams,
        Vec3[] basePts,
        double baseV)
    {
        double maxErr = 0.0;
        for (int i = 0; i < uParams.Length; i++)
        {
            BSplineBasis.EvaluateSurface(surface, uParams[i], baseV, out Vec3 p, out _, out _, out _, out _, out _);
            double err = Vec3.Distance(p, basePts[i]);
            if (err > maxErr)
                maxErr = err;
        }
        return maxErr;
    }
}
