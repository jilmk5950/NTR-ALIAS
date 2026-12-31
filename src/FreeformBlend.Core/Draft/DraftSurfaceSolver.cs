using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;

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

        bool hasDisjointChains = false;
        if (subChains.Count > 1)
        {
            int firstChainIdx = subChains[0].ChainIndex;
            for (int i = 1; i < subChains.Count; i++)
            {
                if (subChains[i].ChainIndex != firstChainIdx)
                {
                    hasDisjointChains = true;
                    break;
                }
            }
        }

        for (int chainIdx = 0; chainIdx < subChains.Count; chainIdx++)
        {
            DraftSubChainInput subChain = subChains[chainIdx];
            if (subChain.Samples is null || subChain.Samples.Length < 2)
                continue;

            DraftParameters chainParams = parameters;
            if (hasDisjointChains && chainParams.VariableDraft)
                chainParams = chainParams with { VariableDraft = false };

            if (chainParams.IsChainFlipped(subChain.ChainIndex))
            {
                chainParams = chainParams.Type == DraftType.Normal
                    ? chainParams with { FlipDirection = !chainParams.FlipDirection }
                    : chainParams with { FlipAngle = !chainParams.FlipAngle };
            }

            var chainPatches = SolveSubChain(subChain, chainParams, pull, length, safeTol);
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
                        ChainIndex = subChain.ChainIndex,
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

        double[]? sampleLengths = null;
        double[]? sampleAngles = null;
        if (parameters.HasActiveVariableStations)
        {
            sampleLengths = new double[nSamples];
            sampleAngles = new double[nSamples];
            double gSpan = subChain.GlobalUEnd - subChain.GlobalUStart;
            for (int i = 0; i < nSamples; i++)
            {
                double globalU = subChain.GlobalUStart + samples[i].NormalizedU * gSpan;
                DraftVariableEvaluator.EvaluateAtGlobalU(parameters, globalU, out sampleLengths[i], out sampleAngles[i]);
            }
        }

        Vec3[] dirsPos = DraftFrameBuilder.ComputeDirections(
            samples, parameters, pull, secondSide: false, sampleAngles, out bool hasSteepWarning);

        var topPos = new Vec3[nSamples];
        for (int i = 0; i < nSamples; i++)
        {
            double localLen = sampleLengths is not null ? sampleLengths[i] : length;
            topPos[i] = basePts[i] + dirsPos[i] * localLen;
        }

        IReadOnlyList<double>? mandatoryBreaks =
            allowBreakSplit &&
            parameters.OutputType == BlendOutputType.MultipleSurfaces &&
            subChain.SegmentBreakFractions is { Length: > 0 }
                ? subChain.SegmentBreakFractions
                : null;

        // Determine U-direction structure and fit base + offset rows.
        ResolveUStructureAndFit(
            subChain,
            parameters,
            uParams,
            basePts,
            topPos,
            positionTolerance,
            mandatoryBreaks,
            out int uDegree,
            out double[] uKnots,
            out Vec3[] rowBase,
            out Vec3[] rowTopPos,
            out bool bakedMandatoryBreaks);

        // Opposite side for DoubleSided is algebraically collinear: C - L*d = 2*C - (C + L*d).
        Vec3[]? rowTopNeg = null;
        if (parameters.DoubleSided)
        {
            rowTopNeg = new Vec3[rowBase.Length];
            for (int i = 0; i < rowBase.Length; i++)
                rowTopNeg[i] = rowBase[i] * 2.0 - rowTopPos[i];
        }

        // Optional pure non-rational V-Bezier Crown arch offset vector row.
        Vec3[]? rowCrown = null;
        if (parameters.HasActiveCrown)
        {
            Vec3[] crownNormals = DraftFrameBuilder.ComputeCrownNormals(samples, dirsPos, parameters.FlipCrown);
            var crownOffsets = new Vec3[nSamples];
            for (int i = 0; i < nSamples; i++)
            {
                double localLen = sampleLengths is not null ? sampleLengths[i] : length;
                double chordSpan = (parameters.DoubleSided && parameters.DoubleSidedSingleSurface) ? (2.0 * localLen) : localLen;
                double crownHeight = parameters.CrownMode == CrownMode.Proportional
                    ? parameters.EffectiveCrown * chordSpan
                    : parameters.EffectiveCrown;
                crownOffsets[i] = crownNormals[i] * crownHeight;
            }

            bool useClosedC2 = subChain.IsClosedLoop && subChain.IsC2ContinuousAtSeam;
            rowCrown = (uDegree == 1 && rowBase.Length == 2)
                ? new[] { crownOffsets[0], crownOffsets[^1] }
                : FitRow(uParams, crownOffsets, uDegree, uKnots, useClosedC2);
        }

        double crownShape = parameters.EffectiveCrownShape;
        double crownPos = parameters.EffectiveCrownPosition;

        BSplineSurfaceData BuildSurface(Vec3[] r0, Vec3[] r1, bool pinMidVToBase) =>
            rowCrown is not null
                ? BuildCrownedSurface(uDegree, uKnots, r0, r1, rowCrown, crownShape, crownPos, pinMidVToBase)
                : BuildRuledTwoRowSurface(uDegree, uKnots, r0, r1);

        var rawSurfaces = new List<(BSplineSurfaceData Surface, bool IsSecondSide, double BaseV)>();

        if (!parameters.DoubleSided)
        {
            rawSurfaces.Add((BuildSurface(rowBase, rowTopPos, pinMidVToBase: false), false, 0.0));
        }
        else if (!parameters.DoubleSidedSingleSurface)
        {
            rawSurfaces.Add((BuildSurface(rowBase, rowTopPos, pinMidVToBase: false), false, 0.0));
            rawSurfaces.Add((BuildSurface(rowBase, rowTopNeg!, pinMidVToBase: false), true, 0.0));
        }
        else
        {
            // Double-sided single surface at ANY angle: strictly collinear V-single-span surface
            // from C - L*d to C + L*d, passing through the base curve exactly at v = 0.5.
            rawSurfaces.Add((BuildSurface(rowTopNeg!, rowTopPos, pinMidVToBase: true), false, 0.5));
        }

        var results = new List<DraftPatchResult>();

        foreach (var (baseSurf, isSecondSide, baseV) in rawSurfaces)
        {
            double g0Err = MeasureBaseG0Error(baseSurf, uParams, basePts, baseV);

            List<BSplineSurfaceData> finalPatches;
            if (parameters.OutputType == BlendOutputType.MultipleSurfaces)
            {
                List<BSplineSurfaceData> splitPatches =
                    !bakedMandatoryBreaks && allowBreakSplit && subChain.SegmentBreakFractions is { Length: > 0 }
                        ? BSplineBasis.SplitSurfaceU(baseSurf, subChain.SegmentBreakFractions)
                        : new List<BSplineSurfaceData> { baseSurf };

                if (RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces))
                {
                    finalPatches = new List<BSplineSurfaceData>();
                    foreach (var segSurf in splitPatches)
                        finalPatches.AddRange(BSplineBasis.DecomposeSurfaceUVToBezier(segSurf));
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
                    ChainIndex = subChain.ChainIndex,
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
        IReadOnlyList<double>? mandatoryBreaks,
        out int uDegree,
        out double[] uKnots,
        out Vec3[] rowBase,
        out Vec3[] rowTopPos,
        out bool bakedMandatoryBreaks)
    {
        bakedMandatoryBreaks = false;
        double targetTol = System.Math.Max(positionTolerance, 1e-4);
        bool isVariable = parameters.HasActiveVariableStations;
        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        bool useClosedC2 = subChain.IsClosedLoop && subChain.IsC2ContinuousAtSeam;

        // Case A: Exact non-rational NURBS curve with full normalized knots (machine-zero G0 base lock).
        // Under Auto + Bezier Surfaces, preserve exact single-span inputs directly; multi-span inputs fall through
        // to Mode R5 native adaptive C2 Bezier solving so they are not over-shattered.
        if (!parameters.ExplicitControl &&
            subChain.ExactDraftCurve is { } exactDraft &&
            !exactDraft.IsPeriodicClosed &&
            exactDraft.Degree >= 1 &&
            exactDraft.ControlPoints.Length > exactDraft.Degree &&
            exactDraft.Knots.Length == exactDraft.ControlPoints.Length + exactDraft.Degree + 1 &&
            (!effectiveBezier || (BSplineBasis.CountDistinctSpans(exactDraft.Knots, exactDraft.Degree) <= 1 && mandatoryBreaks is not { Count: > 0 })))
        {
            int candDeg = exactDraft.Degree;
            double[] candKnots = (double[])exactDraft.Knots.Clone();
            Vec3[] candBase = (Vec3[])exactDraft.ControlPoints.Clone();
            Vec3[] candTop = (candDeg == 1 && candBase.Length == 2)
                ? new[] { topPos[0], topPos[^1] }
                : BSplineBasis.FitCurvePinnedEndsIrls(uParams, topPos, candDeg, candKnots);

            // When Variable Draft bends the top edge away from a low-degree base (e.g., straight line),
            // fall through to adaptive fitting so the variable top curve is captured accurately.
            if (!isVariable || MeasureCurveError(candDeg, candKnots, candTop, uParams, topPos) <= targetTol)
            {
                uDegree = candDeg;
                uKnots = candKnots;
                rowBase = candBase;
                rowTopPos = candTop;
                return;
            }
        }

        // Case B: Legacy ExactBoundaryCurve (uniform knots).
        if (!parameters.ExplicitControl &&
            subChain.ExactCurve is { } exact &&
            exact.ControlPoints.Length > exact.Degree &&
            exact.Degree >= 1 &&
            (!effectiveBezier || (exact.Spans <= 1 && mandatoryBreaks is not { Count: > 0 })))
        {
            int candDeg = exact.Degree;
            int nCtrl = exact.ControlPoints.Length;
            int uSpans = System.Math.Max(1, nCtrl - candDeg);
            double[] candKnots = BSplineBasis.CreateClampedUniformKnots(candDeg, uSpans);
            Vec3[] candBase = (Vec3[])exact.ControlPoints.Clone();
            Vec3[] candTop = (candDeg == 1 && candBase.Length == 2)
                ? new[] { topPos[0], topPos[^1] }
                : FitRow(uParams, topPos, candDeg, candKnots, useClosedC2);

            if (!isVariable || MeasureCurveError(candDeg, candKnots, candTop, uParams, topPos) <= targetTol)
            {
                uDegree = candDeg;
                uKnots = candKnots;
                rowBase = candBase;
                rowTopPos = candTop;
                return;
            }
        }

        int nSamples = uParams.Length;

        double EvalCombinedErr(int deg, double[] knots, Vec3[] bRow, Vec3[] tRow)
        {
            double bErr = MeasureCurveError(deg, knots, bRow, uParams, basePts);
            if (!isVariable) return bErr;
            double tErr = MeasureCurveError(deg, knots, tRow, uParams, topPos);
            return System.Math.Max(bErr, tErr);
        }

        RibbonCandidate<(double[] Knots, Vec3[] BaseRow, Vec3[] TopRow)> BuildDraftCandidate(int deg, double[] knots)
        {
            Vec3[] bRow = useClosedC2
                ? FitRow(uParams, basePts, deg, knots, isClosedLoop: true)
                : BSplineBasis.FitCurvePinnedEndsIrls(uParams, basePts, deg, knots);
            Vec3[] tRow = useClosedC2
                ? FitRow(uParams, topPos, deg, knots, isClosedLoop: true)
                : BSplineBasis.FitCurvePinnedEndsIrls(uParams, topPos, deg, knots);

            var cBase = new BSplineCurveData { Degree = deg, Knots = knots, ControlPoints = bRow };
            var cTop = isVariable ? new BSplineCurveData { Degree = deg, Knots = knots, ControlPoints = tRow } : null;
            var residuals = new double[nSamples];
            double maxErr = 0.0;
            for (int i = 0; i < nSamples; i++)
            {
                BSplineBasis.EvaluateCurve(cBase, uParams[i], out Vec3 pb, out _, out _, out _);
                double err = Vec3.Distance(pb, basePts[i]);
                if (cTop is not null)
                {
                    BSplineBasis.EvaluateCurve(cTop, uParams[i], out Vec3 pt, out _, out _, out _);
                    err = System.Math.Max(err, Vec3.Distance(pt, topPos[i]));
                }
                if (err > maxErr) maxErr = err;
                residuals[i] = err / targetTol;
            }
            var score = new RibbonPriorityScore(maxErr / targetTol, 0.0, 0.0, 0.0);
            return new RibbonCandidate<(double[], Vec3[], Vec3[])>((knots, bRow, tRow), score, uParams, residuals);
        }

        if (parameters.ExplicitControl)
        {
            int explicitDeg = System.Math.Min(parameters.EffectiveUDegree, System.Math.Max(1, nSamples - 1));
            uDegree = explicitDeg;
            // Guarantee an overdetermined linear system (nCtrl < nSamples) so low-sample inputs can never explode.
            int maxSafeSpans = System.Math.Max(1, nSamples - explicitDeg - 2);
            int minSpans = (useClosedC2 && explicitDeg >= 2)
                ? System.Math.Min(maxSafeSpans, System.Math.Max(1, 6 - explicitDeg))
                : 1;
            int targetSpans = System.Math.Clamp(parameters.EffectiveUSpans, minSpans, maxSafeSpans);

            if (effectiveBezier && (targetSpans > 1 || mandatoryBreaks is { Count: > 0 }) && explicitDeg >= 4)
            {
                // Mode R6: Fixed-span C2 Bezier with adaptive break rebalancing + IRLS minimax row fitting.
                int maxCtrl = System.Math.Max(explicitDeg + targetSpans, (nSamples * 3) / 4);
                double[] curvWeights = RibbonStructureEngine.ComputeBoundaryCurvatureWeights(subChain.Samples);
                var solved = RibbonStructureEngine.SolveExplicitOptimizedC2Bezier(
                    uDegree: explicitDeg,
                    targetPatches: targetSpans,
                    maxControlPoints: maxCtrl,
                    solveWithKnots: knots => BuildDraftCandidate(explicitDeg, knots),
                    sampleUForSeeding: uParams,
                    curvatureWeightsForSeeding: curvWeights,
                    maxRebalanceIterations: 5,
                    mandatoryBreaks: mandatoryBreaks);
                uKnots = solved.Knots;
                rowBase = solved.BaseRow;
                rowTopPos = solved.TopRow;
                bakedMandatoryBreaks = true;
                return;
            }

            // Mode R2 / R4: Exact target (uDegree, targetSpans) on clamped uniform knots.
            uKnots = BSplineBasis.CreateClampedUniformKnots(explicitDeg, targetSpans);
            rowBase = useClosedC2
                ? FitRow(uParams, basePts, explicitDeg, uKnots, isClosedLoop: true)
                : BSplineBasis.FitCurvePinnedEndsIrls(uParams, basePts, explicitDeg, uKnots);
            rowTopPos = useClosedC2
                ? FitRow(uParams, topPos, explicitDeg, uKnots, isClosedLoop: true)
                : BSplineBasis.FitCurvePinnedEndsIrls(uParams, topPos, explicitDeg, uKnots);
            return;
        }

        // Mode R5: Auto + Multiple Surfaces + Bezier Surfaces (open & closed) -> native adaptive C2 Bezier minimal-patch solve.
        if (effectiveBezier)
        {
            int bezDeg = System.Math.Min(5, System.Math.Max(1, nSamples - 1));
            int maxCtrl = System.Math.Max(bezDeg + 2, (nSamples * 3) / 4);
            var solved = RibbonStructureEngine.SolveAutoAdaptiveC2Bezier(
                uDegree: bezDeg,
                maxPatches: SingleSpanBlendSolver.MaxExplicitSpans,
                maxControlPoints: maxCtrl,
                solveNominalWithKnots: knots => BuildDraftCandidate(bezDeg, knots),
                mandatoryBreaks: mandatoryBreaks,
                minPatches: useClosedC2 ? 2 : 1);
            uDegree = bezDeg;
            uKnots = solved.Knots;
            rowBase = solved.BaseRow;
            rowTopPos = solved.TopRow;
            bakedMandatoryBreaks = true;
            return;
        }

        // Case C (Mode R1 / R3): Adaptive tolerance-driven non-rational fitting.
        if (!subChain.IsClosedLoop && nSamples >= 12)
        {
            foreach (int singleDeg in new[] { 3, 5 })
            {
                if (singleDeg >= nSamples - 1)
                    continue;
                double[] singleKnots = BSplineBasis.CreateClampedUniformKnots(singleDeg, 1);
                Vec3[] singleBase = BSplineBasis.FitCurvePinnedEndsIrls(uParams, basePts, singleDeg, singleKnots);
                Vec3[] singleTop = BSplineBasis.FitCurvePinnedEndsIrls(uParams, topPos, singleDeg, singleKnots);
                if (EvalCombinedErr(singleDeg, singleKnots, singleBase, singleTop) <= targetTol)
                {
                    uDegree = singleDeg;
                    uKnots = singleKnots;
                    rowBase = singleBase;
                    rowTopPos = singleTop;
                    return;
                }
            }
        }

        int autoDeg = System.Math.Min(3, System.Math.Max(1, nSamples - 1));
        int maxWellConditionedSpans = System.Math.Clamp((nSamples - autoDeg - 1) / 2, 1, 32);
        int minAutoSpans = subChain.IsClosedLoop
            ? System.Math.Min(8, maxWellConditionedSpans)
            : System.Math.Min(4, maxWellConditionedSpans);

        var uniformSolved = RibbonStructureEngine.SolveAutoUniformUSpans(
            baseUDegree: autoDeg,
            multiUDegree: autoDeg,
            minUSpans: minAutoSpans,
            maxUSpans: maxWellConditionedSpans,
            hintSpan: null,
            solveNominal: (deg, spans) =>
            {
                int safeSpans = spans;
                if (useClosedC2 && deg >= 2 && deg + safeSpans < 6)
                    safeSpans = System.Math.Max(safeSpans, 6 - deg);
                double[] trialKnots = BSplineBasis.CreateClampedUniformKnots(deg, safeSpans);
                Vec3[] trialBase = FitRow(uParams, basePts, deg, trialKnots, useClosedC2);
                Vec3[] trialTop = FitRow(uParams, topPos, deg, trialKnots, useClosedC2);
                double err = EvalCombinedErr(deg, trialKnots, trialBase, trialTop);
                return ((trialKnots, trialBase, trialTop), new RibbonPriorityScore(err / targetTol, 0.0, 0.0, 0.0));
            });

        uDegree = autoDeg;
        uKnots = uniformSolved.trialKnots;
        rowBase = uniformSolved.trialBase;
        rowTopPos = uniformSolved.trialTop;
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

    private static BSplineSurfaceData BuildCrownedSurface(
        int uDegree,
        double[] uKnots,
        Vec3[] row0,
        Vec3[] row1,
        Vec3[] rowCrown,
        double crownShape,
        double crownPosition,
        bool pinMidVToBase)
    {
        int uCount = row0.Length;
        bool useQuadratic = System.Math.Abs(crownShape - 1.0) < 1e-4 && System.Math.Abs(crownPosition) < 1e-4;

        if (useQuadratic)
        {
            // Quadratic single-span V-Bezier: peak lift at v = 0.5 equals exactly 1.0 * rowCrown.
            var cps = new Vec3[uCount, 3];
            for (int i = 0; i < uCount; i++)
            {
                Vec3 p0 = row0[i];
                Vec3 p2 = row1[i];
                Vec3 p1 = (p0 + p2) * 0.5 + rowCrown[i] * 2.0;

                if (pinMidVToBase)
                {
                    Vec3 shift = rowCrown[i];
                    p0 -= shift;
                    p1 -= shift;
                    p2 -= shift;
                }

                cps[i, 0] = p0;
                cps[i, 1] = p1;
                cps[i, 2] = p2;
            }

            return new BSplineSurfaceData
            {
                UDegree = uDegree,
                VDegree = 2,
                UKnots = (double[])uKnots.Clone(),
                VKnots = new[] { 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 },
                ControlPoints = cps,
                Weights = null
            };
        }

        // Cubic single-span V-Bezier with Shape fullness and asymmetric peak Position [-1..+1].
        double halfSep = crownShape >= 1.0
            ? (1.0 / 6.0) + (0.40 - 1.0 / 6.0) * (crownShape - 1.0)
            : 0.04 + ((1.0 / 6.0) - 0.04) * ((crownShape - 0.20) / 0.80);
        halfSep = System.Math.Clamp(halfSep, 0.04, 0.40);

        double maxShift = System.Math.Max(0.5 - 0.06 - halfSep, 0.0);
        double center = 0.5 + crownPosition * maxShift;
        double s1 = center - halfSep;
        double s2 = center + halfSep;

        double w1 = 1.0 - 0.45 * crownPosition;
        double w2 = 1.0 + 0.45 * crownPosition;

        double maxGain = ComputeCubicCrownPeakGain(w1, w2);
        double scale1 = w1 / maxGain;
        double scale2 = w2 / maxGain;
        double midLiftFactor = 0.375 * (scale1 + scale2);

        var cubicCps = new Vec3[uCount, 4];
        for (int i = 0; i < uCount; i++)
        {
            Vec3 p0 = row0[i];
            Vec3 p3 = row1[i];
            Vec3 cr = rowCrown[i];
            Vec3 p1 = p0 * (1.0 - s1) + p3 * s1 + cr * scale1;
            Vec3 p2 = p0 * (1.0 - s2) + p3 * s2 + cr * scale2;

            if (pinMidVToBase)
            {
                // Subtract the exact v=0.5 deviation (both chord offset from asymmetric s1/s2 and crown lift)
                // so S(u, 0.5) passes strictly through the input base curve 0.5*(p0 + p3).
                double chordMidFactor = 0.375 * (s1 + s2) + 0.125 - 0.5;
                Vec3 shift = (p3 - p0) * chordMidFactor + cr * midLiftFactor;
                p0 -= shift;
                p1 -= shift;
                p2 -= shift;
                p3 -= shift;
            }

            cubicCps[i, 0] = p0;
            cubicCps[i, 1] = p1;
            cubicCps[i, 2] = p2;
            cubicCps[i, 3] = p3;
        }

        return new BSplineSurfaceData
        {
            UDegree = uDegree,
            VDegree = 3,
            UKnots = (double[])uKnots.Clone(),
            VKnots = new[] { 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0 },
            ControlPoints = cubicCps,
            Weights = null
        };
    }

    private static double ComputeCubicCrownPeakGain(double w1, double w2)
    {
        double Eval(double v)
        {
            double omv = 1.0 - v;
            return 3.0 * v * omv * (omv * w1 + v * w2);
        }

        double maxGain = 1e-6;
        for (int i = 0; i <= 100; i++)
        {
            double val = Eval(i * 0.01);
            if (val > maxGain)
                maxGain = val;
        }

        // Refine using the exact roots of d/dv [w1*v*(1-v)^2 + w2*v^2*(1-v)] = 0.
        double a = 3.0 * (w1 - w2);
        double b = 2.0 * (w2 - 2.0 * w1);
        double c = w1;
        if (System.Math.Abs(a) > 1e-12)
        {
            double disc = b * b - 4.0 * a * c;
            if (disc >= 0.0)
            {
                double sqrtD = System.Math.Sqrt(disc);
                foreach (double r in new[] { (-b - sqrtD) / (2.0 * a), (-b + sqrtD) / (2.0 * a) })
                {
                    if (r > 0.0 && r < 1.0)
                    {
                        double val = Eval(r);
                        if (val > maxGain)
                            maxGain = val;
                    }
                }
            }
        }
        else if (System.Math.Abs(b) > 1e-12)
        {
            double r = -c / b;
            if (r > 0.0 && r < 1.0)
            {
                double val = Eval(r);
                if (val > maxGain)
                    maxGain = val;
            }
        }

        return maxGain;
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
