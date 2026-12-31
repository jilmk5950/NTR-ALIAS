using System;
using System.Collections.Generic;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Solver;

/// <summary>
/// Explicit single-span / multi-span Freeform Blend surface solver implementing Alias 2026 semantics:
/// - G0 / G1 / G2 / G3 continuity (Exact CV-to-CV with constant or linear-lambda(u) Bernstein product,
///   plus general differential-geometry fitting)
/// - Blend Control:
///     * Shape (with Lock Shape Controls): scales per-side tangent/curvature control arms
///     * Form Factor (0.1..2.0): exact Alias hull-length ratio (central_hull / boundary_hull = FF,
///       intermediate hulls linearly interpolated between 1.0 and FF, 1.0 = equal hull spacing),
///       bounded analytically by the tangent-ray virtual corner so skewed/curved surfaces never explode.
/// - Full Crown Mode (Off / Proportional / Absolute + Value / Flip / Shape / Position)
/// - Explicit Control (manual degree/spans) vs Auto Single-Span mode
/// - Flow Control / Edge Align (Default, Edge, ConnectEnds, Extend, Project X/Y/Z/Vector)
/// </summary>
public static class SingleSpanBlendSolver
{
    public const int MaxExplicitSpans = 32;

    public static BlendSolveResult Solve(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double? referenceMeanChord = null,
        double positionTolerance = 0.001)
    {
        if (side1.Samples.Length < 2 || side1.Samples.Length != side2.Samples.Length)
            throw new ArgumentException("Side1 and Side2 must have identical sample counts >= 2.");

        bool side1HasSurface = Array.Exists(side1.Samples, s => s.HasSurface);
        bool side2HasSurface = Array.Exists(side2.Samples, s => s.HasSurface);
        int minVDegree = parameters.MinimumVDegree(side1HasSurface, side2HasSurface);

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);

        if (!parameters.ExplicitControl)
        {
            int autoUDeg = InferAutoUDegree(side1, side2);
            int autoVDeg = System.Math.Clamp(minVDegree, 1, 9);

            if (effectiveBezier && parameters.CustomCvOffsets is not { Count: > 0 } && parameters.BlendControl != BlendControlMode.Custom)
            {
                return SolveAutoAdaptiveC2Bezier(
                    side1, side2, parameters, referenceMeanChord,
                    positionTolerance, autoUDeg, autoVDeg, baseVSpans: 1);
            }

            return SolveAutoRefined(
                side1, side2, parameters, referenceMeanChord,
                positionTolerance,
                minUSpans: 1,
                baseUDegree: autoUDeg,
                baseVDegree: autoVDeg,
                baseVSpans: 1);
        }

        int uSpans = System.Math.Clamp(parameters.USpans, 1, MaxExplicitSpans);
        int vSpans = System.Math.Clamp(parameters.VSpans, 1, MaxExplicitSpans);
        int uDegree = System.Math.Clamp(parameters.UDegree, 1, 9);
        int vDegree = System.Math.Clamp(System.Math.Max(parameters.VDegree, minVDegree), 1, 9);

        if (effectiveBezier && uSpans > 1 && uDegree >= 4
            && parameters.BlendControl != BlendControlMode.Custom
            && parameters.CustomCvOffsets is not { Count: > 0 })
        {
            return SolveExplicitOptimizedC2Bezier(
                side1, side2, parameters, referenceMeanChord,
                positionTolerance, uDegree, uSpans, vDegree, vSpans);
        }

        return SolveFixedStructure(side1, side2, parameters, referenceMeanChord, uDegree, uSpans, vDegree, vSpans);
    }

    internal static BlendSolveResult SolveAutoRefined(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double? referenceMeanChord,
        double positionTolerance,
        int minUSpans,
        int baseUDegree,
        int baseVDegree,
        int baseVSpans)
    {
        int clampedMinSpans = System.Math.Clamp(minUSpans, 1, MaxExplicitSpans);
        int clampedBaseUDeg = System.Math.Clamp(baseUDegree, 1, 9);
        int clampedBaseVDeg = System.Math.Clamp(baseVDegree, 1, 9);
        int clampedBaseVSpans = System.Math.Clamp(baseVSpans, 1, MaxExplicitSpans);

        BlendSolveResult first = SolveFixedStructure(
            side1, side2, parameters, referenceMeanChord,
            clampedBaseUDeg, clampedMinSpans, clampedBaseVDeg, clampedBaseVSpans);

        if ((first.UsedExactCvSide1 && first.UsedExactCvSide2) ||
            parameters.CustomCvOffsets is { Count: > 0 })
        {
            return first;
        }

        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        bool firstG0Pass = first.Side1Metrics.MaxPositionError <= g0Tol && first.Side2Metrics.MaxPositionError <= g0Tol;

        bool isNominal = System.Math.Abs(parameters.UnifiedFormFactor - 1.0) < 1e-6
            && System.Math.Abs(parameters.FormFactor1 - 1.0) < 1e-6
            && System.Math.Abs(parameters.FormFactor2 - 1.0) < 1e-6
            && System.Math.Abs(parameters.LeadRatio - 1.0) < 1e-6
            && parameters.CrownMode == CrownMode.Off;

        BlendParameters evalParams = isNominal
            ? parameters
            : parameters with
            {
                UnifiedFormFactor = 1.0,
                FormFactor1 = 1.0,
                FormFactor2 = 1.0,
                LeadRatio = 1.0,
                CrownMode = CrownMode.Off
            };

        BlendSolveResult refFirst = isNominal
            ? first
            : SolveFixedStructure(
                side1, side2, evalParams, referenceMeanChord,
                clampedBaseUDeg, clampedMinSpans, clampedBaseVDeg, clampedBaseVSpans);

        if (MeetsContinuityTolerances(refFirst, side1, side2, evalParams, positionTolerance) && firstG0Pass)
            return first;

        // Preserve exact input degree >= 3 during multi-span refinement instead of forcing degree 5 on cubic/quartic curves.
        bool hasKnown1 = TryGetBoundaryStructure(side1, out _, out int knownSpans1, out _);
        bool hasKnown2 = TryGetBoundaryStructure(side2, out _, out int knownSpans2, out _);
        bool bothHaveKnownBoundary = hasKnown1 && hasKnown2;
        int multiUDeg = bothHaveKnownBoundary
            ? System.Math.Clamp(System.Math.Max(clampedBaseUDeg, 3), 1, 9)
            : System.Math.Clamp(System.Math.Max(clampedBaseUDeg, 5), 1, 9);
        int maxAutoSpans = System.Math.Min(MaxExplicitSpans, System.Math.Max(clampedMinSpans, (side1.Samples.Length - 1) / 2 - multiUDeg));
        if (maxAutoSpans <= clampedMinSpans)
            return first;

        return RibbonStructureEngine.SolveAutoUniformUSpans(
            baseUDegree: clampedBaseUDeg,
            multiUDegree: multiUDeg,
            minUSpans: clampedMinSpans,
            maxUSpans: maxAutoSpans,
            hintSpan: bothHaveKnownBoundary ? System.Math.Max(knownSpans1, knownSpans2) : null,
            solveNominal: (deg, spans) =>
            {
                var res = SolveFixedStructure(side1, side2, evalParams, referenceMeanChord, deg, spans, clampedBaseVDeg, clampedBaseVSpans);
                return (res, ComputeRibbonScore(res, side1, side2, evalParams, positionTolerance));
            },
            resolveActual: isNominal
                ? null
                : (deg, spans) => SolveFixedStructure(side1, side2, parameters, referenceMeanChord, deg, spans, clampedBaseVDeg, clampedBaseVSpans),
            precomputedFirst: (refFirst, ComputeRibbonScore(refFirst, side1, side2, evalParams, positionTolerance)));
    }

    /// <summary>
    /// Mode R5: Native adaptive C2 Bezier minimal-patch solver for Auto + Multiple Surfaces + Bezier Surfaces.
    /// </summary>
    internal static BlendSolveResult SolveAutoAdaptiveC2Bezier(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double? referenceMeanChord,
        double positionTolerance,
        int baseUDegree,
        int baseVDegree,
        int baseVSpans,
        IReadOnlyList<double>? mandatoryBreaks = null)
    {
        bool hasKnown1 = TryGetBoundaryStructure(side1, out _, out _, out _);
        bool hasKnown2 = TryGetBoundaryStructure(side2, out _, out _, out _);
        // Q8: Keep degree 5 for Class-A C2 Bezier chains (preserve higher exact input degree if known).
        int bezierUDeg = (hasKnown1 && hasKnown2 && baseUDegree > 5)
            ? System.Math.Clamp(baseUDegree, 5, 9)
            : 5;
        int clampedVDeg = System.Math.Clamp(baseVDegree, 1, 9);
        int clampedVSpans = System.Math.Clamp(baseVSpans, 1, MaxExplicitSpans);

        bool isNominal = System.Math.Abs(parameters.UnifiedFormFactor - 1.0) < 1e-6
            && System.Math.Abs(parameters.FormFactor1 - 1.0) < 1e-6
            && System.Math.Abs(parameters.FormFactor2 - 1.0) < 1e-6
            && System.Math.Abs(parameters.LeadRatio - 1.0) < 1e-6
            && parameters.CrownMode == CrownMode.Off;

        BlendParameters evalParams = isNominal
            ? parameters
            : parameters with
            {
                UnifiedFormFactor = 1.0,
                FormFactor1 = 1.0,
                FormFactor2 = 1.0,
                LeadRatio = 1.0,
                CrownMode = CrownMode.Off
            };

        int maxCtrl = System.Math.Max(bezierUDeg + 2, (side1.Samples.Length * 3) / 4);

        return RibbonStructureEngine.SolveAutoAdaptiveC2Bezier(
            uDegree: bezierUDeg,
            maxPatches: MaxExplicitSpans,
            maxControlPoints: maxCtrl,
            solveNominalWithKnots: uKnots => SolveCandidateWithUKnots(
                side1, side2, evalParams, referenceMeanChord, positionTolerance,
                bezierUDeg, uKnots, clampedVDeg, clampedVSpans, mandatoryBreaks),
            resolveActualWithKnots: isNominal
                ? null
                : uKnots => SolveFixedStructure(
                    side1, side2, parameters, referenceMeanChord,
                    bezierUDeg, BSplineBasis.CountDistinctSpans(uKnots, bezierUDeg),
                    clampedVDeg, clampedVSpans, overrideUKnots: uKnots,
                    pinnedUFractions: mandatoryBreaks),
            mandatoryBreaks: mandatoryBreaks);
    }

    /// <summary>
    /// Mode R6: Fixed-span C2 Bezier solver with curvature seeding + damped break rebalancing + IRLS Row-0 fitting.
    /// </summary>
    internal static BlendSolveResult SolveExplicitOptimizedC2Bezier(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double? referenceMeanChord,
        double positionTolerance,
        int uDegree,
        int uSpans,
        int vDegree,
        int vSpans,
        IReadOnlyList<double>? mandatoryBreaks = null)
    {
        int maxCtrl = System.Math.Max(uDegree + uSpans, (side1.Samples.Length * 3) / 4);
        var sampleU = new double[side1.Samples.Length];
        for (int i = 0; i < sampleU.Length; i++)
            sampleU[i] = side1.Samples[i].NormalizedU;
        double[] curvWeights = RibbonStructureEngine.ComputeBoundaryCurvatureWeights(side1.Samples, side2.Samples);

        return RibbonStructureEngine.SolveExplicitOptimizedC2Bezier(
            uDegree: uDegree,
            targetPatches: uSpans,
            maxControlPoints: maxCtrl,
            solveWithKnots: uKnots => SolveCandidateWithUKnots(
                side1, side2, parameters, referenceMeanChord, positionTolerance,
                uDegree, uKnots, vDegree, vSpans, mandatoryBreaks),
            sampleUForSeeding: sampleU,
            curvatureWeightsForSeeding: curvWeights,
            maxRebalanceIterations: 5,
            mandatoryBreaks: mandatoryBreaks);
    }

    private static RibbonCandidate<BlendSolveResult> SolveCandidateWithUKnots(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double? referenceMeanChord,
        double positionTolerance,
        int uDegree,
        double[] uKnots,
        int vDegree,
        int vSpans,
        IReadOnlyList<double>? pinnedUFractions = null)
    {
        int distinctSpans = BSplineBasis.CountDistinctSpans(uKnots, uDegree);
        var res = SolveFixedStructureCore(
            side1, side2, parameters, referenceMeanChord,
            uDegree, distinctSpans, vDegree, vSpans,
            overrideUKnots: uKnots,
            out EdgeBoundaryInput evalSide1,
            out EdgeBoundaryInput evalSide2,
            pinnedUFractions);

        var score = ComputeRibbonScore(res, evalSide1, evalSide2, parameters, positionTolerance);
        var sampleU = new double[evalSide1.Samples.Length];
        for (int i = 0; i < sampleU.Length; i++)
            sampleU[i] = evalSide1.Samples[i].NormalizedU;

        double[] residuals = ContinuityAnalyzer.EvaluatePairSampleResiduals(
            res.Surface, evalSide1.Samples, evalSide2.Samples,
            parameters.Side1Continuity, parameters.Side2Continuity, positionTolerance);

        return new RibbonCandidate<BlendSolveResult>(res, score, sampleU, residuals);
    }

    private static RibbonPriorityScore ComputeRibbonScore(
        BlendSolveResult result,
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double positionTolerance)
    {
        bool s1Surf = Array.Exists(side1.Samples, s => s.HasSurface);
        bool s2Surf = Array.Exists(side2.Samples, s => s.HasSurface);
        return RibbonStructureEngine.ComputePairPriorityScore(
            result.Side1Metrics, result.Side2Metrics,
            s1Surf, s2Surf,
            parameters.Side1Continuity, parameters.Side2Continuity,
            positionTolerance);
    }

    private static bool MeetsContinuityTolerances(
        BlendSolveResult result,
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double positionTolerance)
    {
        return ComputeRibbonScore(result, side1, side2, parameters, positionTolerance).Passes;
    }

    public static BlendSolveResult SolveWithCustomUKnots(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double[] customUKnots,
        int uDegree,
        int vDegree,
        int vSpans)
    {
        int uSpans = BSplineBasis.CountDistinctSpans(customUKnots, uDegree);
        return SolveFixedStructure(
            side1, side2, parameters, referenceMeanChord: null,
            uDegree, uSpans, vDegree, vSpans, overrideUKnots: customUKnots);
    }

    private static BlendSolveResult SolveFixedStructure(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double? referenceMeanChord,
        int uDegree,
        int uSpans,
        int vDegree,
        int vSpans,
        double[]? overrideUKnots = null,
        IReadOnlyList<double>? pinnedUFractions = null)
    {
        return SolveFixedStructureCore(
            side1, side2, parameters, referenceMeanChord,
            uDegree, uSpans, vDegree, vSpans, overrideUKnots,
            out _, out _, pinnedUFractions);
    }

    private static BlendSolveResult SolveFixedStructureCore(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        double? referenceMeanChord,
        int uDegree,
        int uSpans,
        int vDegree,
        int vSpans,
        double[]? overrideUKnots,
        out EdgeBoundaryInput workSide1Out,
        out EdgeBoundaryInput workSide2Out,
        IReadOnlyList<double>? pinnedUFractions = null)
    {
        int sampleCount = side1.Samples.Length;
        bool side1HasSurface = Array.Exists(side1.Samples, s => s.HasSurface);
        bool side2HasSurface = Array.Exists(side2.Samples, s => s.HasSurface);

        int c1 = side1HasSurface ? (int)parameters.Side1Continuity : 0;
        int c2 = side2HasSurface ? (int)parameters.Side2Continuity : 0;

        bool isCustomVsr = parameters.BlendControl == BlendControlMode.Custom;
        bool useFormFactorRatio = (parameters.BlendControl == BlendControlMode.FormFactor || isCustomVsr)
            && (c1 >= 1 || c2 >= 1);
        double aliasFormFactor = System.Math.Clamp(parameters.UnifiedFormFactor, 0.1, 2.0);

        // Detect whether the gap or parent CV step varies significantly between Start (u=0) and End (u=1).
        // When it does (like tapered/fanned Class-A panels), Alias auto-raises U degree by +1 so
        // linear lambda(u) gives balanced hull spacing at BOTH Start and End while keeping exact G0/G1!
        bool needsVaryingScale = DetectVaryingScaleAlongU(side1, side2);

        int minVDegree = parameters.MinimumVDegree(side1HasSurface, side2HasSurface);
        uDegree = System.Math.Clamp(uDegree, 1, 9);
        uSpans = overrideUKnots is not null
            ? BSplineBasis.CountDistinctSpans(overrideUKnots, uDegree)
            : System.Math.Clamp(uSpans, 1, MaxExplicitSpans);
        vDegree = System.Math.Clamp(System.Math.Max(vDegree, minVDegree), 1, 9);
        vSpans = System.Math.Clamp(vSpans, 1, MaxExplicitSpans);

        int vCount = vDegree + vSpans;
        var vKnots = BSplineBasis.CreateClampedUniformKnots(vDegree, vSpans);
        double[] grevilleV = ComputeGrevilleAbscissae(vCount, vDegree, vKnots);

        BSplineBasis.EvaluateStartDerivativeCoefficients(vCount, vDegree, vKnots,
            out double b11, out double b21, out double b22,
            out double b31, out double b32, out double b33);

        double[] hullWeights = ComputeFormFactorHullWeights(vCount - 1, aliasFormFactor, parameters.LeadRatio);

        double shape1 = System.Math.Clamp(parameters.FormFactor1, 0.05, 5.0);
        double shape2 = parameters.SymmetricFormFactor
            ? shape1
            : System.Math.Clamp(parameters.FormFactor2, 0.05, 5.0);

        bool canUseExactKnotMatch = overrideUKnots is null || uSpans <= 1;
        bool exact1 = canUseExactKnotMatch && !isCustomVsr && parameters.UseExactCvToCv
            && CanUseExactCvWithFlow(side1, c1, uDegree, uSpans, parameters.StartAlign, parameters.EndAlign);
        bool exact2 = canUseExactKnotMatch && !isCustomVsr && parameters.UseExactCvToCv
            && CanUseExactCvWithFlow(side2, c2, uDegree, uSpans, parameters.StartAlign, parameters.EndAlign);

        // Layered Exact G0: even when full G1/G2 CV-to-CV strip does not apply (Custom VSR,
        // non-orthogonal Flow Control, low parent cross-degree, or non-iso polynomial curve),
        // lock Row 0 exactly to the non-rational boundary CVs whenever degree/spans are compatible.
        var exactG0Src1 = (canUseExactKnotMatch && parameters.UseExactCvToCv) ? GetExactG0Source(side1) : null;
        var exactG0Src2 = (canUseExactKnotMatch && parameters.UseExactCvToCv) ? GetExactG0Source(side2) : null;
        bool exactG0_1 = !exact1 && CanUseExactG0(exactG0Src1, uDegree, uSpans);
        bool exactG0_2 = !exact2 && CanUseExactG0(exactG0Src2, uDegree, uSpans);

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        bool useC2BezierUKnots = overrideUKnots is null && parameters.ExplicitControl && effectiveBezier
            && uSpans > 1 && uDegree >= 4
            && !exact1 && !exact2 && !exactG0_1 && !exactG0_2 && !isCustomVsr;
        var uKnots = overrideUKnots is not null
            ? (double[])overrideUKnots.Clone()
            : (useC2BezierUKnots
                ? BSplineBasis.CreateClampedC2BezierKnots(
                    uDegree, uSpans, System.Math.Max(uDegree + uSpans, (sampleCount * 3) / 4))
                : BSplineBasis.CreateClampedUniformKnots(uDegree, uSpans));
        int uCount = uKnots.Length - uDegree - 1;

        // Optimize shared monotone U-parameterization (Joint Hoschek) for explicit or custom-knot non-exact rails so
        // curves with varying curvature/speed do not waste polynomial DOFs fighting tangential parameterization.
        EdgeBoundaryInput workSide1 = side1;
        EdgeBoundaryInput workSide2 = side2;
        if ((parameters.ExplicitControl || overrideUKnots is not null)
            && !exact1 && !exact2 && !exactG0_1 && !exactG0_2 && !isCustomVsr
            && sampleCount >= uCount + 4)
        {
            double optD3 = ComputeRow0AutoD3Fairing(uDegree, uSpans, uCount);
            OptimizeJointRailParameters(side1, side2, uDegree, uKnots, optD3, out workSide1, out workSide2, pinnedUFractions);
        }
        workSide1Out = workSide1;
        workSide2Out = workSide2;

        // Determine whether each exact side can use exact linear-lambda(u) Bernstein product
        // (requires single-span target UDegree >= parent AlongDegree + 1 and varying scale along U).
        bool linearLambda1 = exact1 && needsVaryingScale && uSpans == 1
            && side1.UntrimmedStrip!.AlongSpans == 1
            && uDegree >= side1.UntrimmedStrip.AlongDegree + 1;
        bool linearLambda2 = exact2 && needsVaryingScale && uSpans == 1
            && side2.UntrimmedStrip!.AlongSpans == 1
            && uDegree >= side2.UntrimmedStrip.AlongDegree + 1;

        var controlPoints = new Vec3[uCount, vCount];
        var fixedRows = new bool[vCount];

        double meanChord;
        if (referenceMeanChord is > 1e-6)
        {
            meanChord = referenceMeanChord.Value;
        }
        else
        {
            meanChord = 0.0;
            for (int s = 0; s < sampleCount; s++)
                meanChord += Vec3.Distance(side1.Samples[s].Position, side2.Samples[s].Position);
            meanChord = System.Math.Max(meanChord / sampleCount, 1e-6);
        }

        bool hasNoFreeInteriorRows = (vCount == c1 + c2 + 2);
        double tanCrownRatio = (hasNoFreeInteriorRows && parameters.CrownMode != CrownMode.Off)
            ? ComputeNormalizedCrownRatio(parameters, meanChord)
            : 0.0;

        // Precompute departure direction arrays once and reuse across FormFactor sizing and differential boundary solve.
        double s1StartAng = isCustomVsr ? parameters.CustomSide1StartAngleDeg : 0.0;
        double s1EndAng = isCustomVsr ? parameters.CustomSide1EndAngleDeg : 0.0;
        double s2StartAng = isCustomVsr ? parameters.CustomSide2StartAngleDeg : 0.0;
        double s2EndAng = isCustomVsr ? parameters.CustomSide2EndAngleDeg : 0.0;

        Vec3[]? precomputedDir1 = (!exact1 || useFormFactorRatio)
            ? EdgeAligner.ComputeDepartureDirections(workSide1, workSide2, parameters.StartAlign, parameters.EndAlign, parameters.ProjectPlaneNormal, s1StartAng, s1EndAng)
            : null;
        Vec3[]? precomputedDir2 = (!exact2 || useFormFactorRatio)
            ? EdgeAligner.ComputeDepartureDirections(workSide2, workSide1, parameters.StartAlign, parameters.EndAlign, parameters.ProjectPlaneNormal, s2StartAng, s2EndAng)
            : null;

        // Precompute FormFactor hull lengths at Start, Mid, and End for single-exact / linear-lambda sides.
        double ffHullStart = 0.0, ffHullMid = 0.0, ffHullEnd = 0.0;
        if (useFormFactorRatio && (exact1 || exact2) && !(exact1 && exact2 && !linearLambda1 && !linearLambda2))
        {
            int mid = sampleCount / 2;
            ffHullStart = SolveSliceFormFactorForExact(side1, side2, precomputedDir1!, precomputedDir2!, 0, c1, c2, exact1, exact2, vCount, hullWeights, b11, b21, b22, b32, b33);
            ffHullMid = SolveSliceFormFactorForExact(side1, side2, precomputedDir1!, precomputedDir2!, mid, c1, c2, exact1, exact2, vCount, hullWeights, b11, b21, b22, b32, b33);
            ffHullEnd = SolveSliceFormFactorForExact(side1, side2, precomputedDir1!, precomputedDir2!, sampleCount - 1, c1, c2, exact1, exact2, vCount, hullWeights, b11, b21, b22, b32, b33);
        }

        // Step 1A: Exact algebraic CV-to-CV rows (G0/G1/G2/G3) for eligible untrimmed parent side(s).
        if (useFormFactorRatio && exact1 && exact2 && !linearLambda1 && !linearLambda2)
        {
            // Solve Form Factor directly on each CV column (Q[i,0]..Q[i,last]) with strictly symmetric
            // boundary arms (a1 == a2 == a) so every column achieves exact Alias 1 : (1+FF)/2 : FF
            // hull ratios while strictly preserving machine-zero G0/G1/G2/G3 continuity.
            FillExactCvBothSidesFormFactor(
                controlPoints, fixedRows,
                side1, side2,
                c1, c2, uDegree, uSpans, vDegree, vSpans, uKnots, vKnots,
                b11, b21, b22, b31, b32, b33,
                hullWeights);
        }
        else
        {
            if (exact1)
            {
                FillExactCvSide(
                    controlPoints, fixedRows,
                    side1.UntrimmedStrip!, c1, uDegree,
                    isSide2: false, vCount,
                    b11, b21, b22, b31, b32, b33,
                    grevilleV[1],
                    Vec3.Distance(side1.Samples[0].Position, side2.Samples[0].Position),
                    meanChord,
                    Vec3.Distance(side1.Samples[^1].Position, side2.Samples[^1].Position),
                    shape1, tanCrownRatio,
                    useFormFactorRatio, ffHullStart, ffHullMid, ffHullEnd, hullWeights,
                    linearLambda1);
            }

            if (exact2)
            {
                FillExactCvSide(
                    controlPoints, fixedRows,
                    side2.UntrimmedStrip!, c2, uDegree,
                    isSide2: true, vCount,
                    b11, b21, b22, b31, b32, b33,
                    1.0 - grevilleV[vCount - 2],
                    Vec3.Distance(side1.Samples[0].Position, side2.Samples[0].Position),
                    meanChord,
                    Vec3.Distance(side1.Samples[^1].Position, side2.Samples[^1].Position),
                    shape2, tanCrownRatio,
                    useFormFactorRatio, ffHullStart, ffHullMid, ffHullEnd, hullWeights,
                    linearLambda2);
            }
        }

        Vec3? startConnectPlane = EdgeAligner.TryResolveEndPlaneNormal(
            parameters.StartAlign, side1.Samples[0], side2.Samples[0],
            side1.AdjacentStartTangent, side2.AdjacentStartTangent,
            parameters.ProjectPlaneNormal, out var startPlaneN)
            ? startPlaneN : null;
        Vec3? endConnectPlane = EdgeAligner.TryResolveEndPlaneNormal(
            parameters.EndAlign, side1.Samples[^1], side2.Samples[^1],
            side1.AdjacentEndTangent, side2.AdjacentEndTangent,
            parameters.ProjectPlaneNormal, out var endPlaneN)
            ? endPlaneN : null;

        // Step 1B: General differential-geometry boundary rows for non-exact side(s).
        if (!exact1 || !exact2)
        {
            Vec3[]? exactRow0Side1 = exactG0_1 ? ResolveExactRow0(exactG0Src1!, uDegree) : null;
            Vec3[]? exactRow0Side2 = exactG0_2 ? ResolveExactRow0(exactG0Src2!, uDegree) : null;

            FillDifferentialBoundaryRows(
                controlPoints, fixedRows,
                workSide1, workSide2, parameters,
                c1, c2, !exact1, !exact2,
                uDegree, uSpans, uKnots, vCount,
                grevilleV, b11, b21, b22, b31, b32, b33,
                shape1, shape2, tanCrownRatio,
                useFormFactorRatio, hullWeights,
                precomputedDir1, precomputedDir2,
                exactRow0Side1, exactRow0Side2,
                startConnectPlane, endConnectPlane);
        }

        // Step 2: Solve free interior V-rows directly on the CV net (bending-energy fairing + Alias Crown).
        SolveFreeControlNetRows(
            controlPoints, fixedRows, grevilleV, vDegree, vKnots,
            workSide1.Samples, workSide2.Samples, parameters,
            startConnectPlane, endConnectPlane);

        // Snapshot pre-offset CV net so interactive Custom (VSR) CV dragging has zero cumulative drift.
        Vec3[,]? baseControlPoints = null;
        if (isCustomVsr)
        {
            baseControlPoints = (Vec3[,])controlPoints.Clone();
            if (parameters.CustomCvOffsets is { Count: > 0 })
            {
                IReadOnlyList<CvOffsetEntry> effectiveOffsets = parameters.CustomCvOffsets;
                if (parameters.CustomCvGridUCount >= 2 && parameters.CustomCvGridVCount >= 2 &&
                    (parameters.CustomCvGridUCount != uCount || parameters.CustomCvGridVCount != vCount))
                {
                    effectiveOffsets = RemapCustomCvOffsets(
                        parameters.CustomCvOffsets,
                        parameters.CustomCvGridUCount,
                        parameters.CustomCvGridVCount,
                        uCount, vCount,
                        uDegree, uSpans, vDegree, vSpans);
                }

                if (effectiveOffsets.Count > 0)
                {
                    double[] grevilleU = ComputeGrevilleAbscissae(uCount, uDegree, uKnots);
                    ApplyCustomCvOffsets(
                        controlPoints, side1, side2, parameters, effectiveOffsets,
                        c1, c2, grevilleU, grevilleV,
                        uDegree, uSpans, uKnots,
                        b11, b21, b22, b31, b32, b33);
                }
            }
        }

        var surface = new BSplineSurfaceData
        {
            UDegree = uDegree,
            VDegree = vDegree,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = controlPoints
        };

        var (m1, m2) = ContinuityAnalyzer.Analyze(surface, workSide1.Samples, workSide2.Samples);

        return new BlendSolveResult
        {
            Surface = surface,
            EffectiveUDegree = uDegree,
            EffectiveUSpans = uSpans,
            EffectiveVDegree = vDegree,
            EffectiveVSpans = vSpans,
            UsedExactCvSide1 = exact1 || (c1 == 0 && exactG0_1),
            UsedExactCvSide2 = exact2 || (c2 == 0 && exactG0_2),
            Side1Metrics = m1,
            Side2Metrics = m2,
            BaseControlPoints = baseControlPoints
        };
    }

    private static bool DetectVaryingScaleAlongU(EdgeBoundaryInput side1, EdgeBoundaryInput side2)
    {
        double chordStart = Vec3.Distance(side1.Samples[0].Position, side2.Samples[0].Position);
        double chordEnd = Vec3.Distance(side1.Samples[^1].Position, side2.Samples[^1].Position);
        double minC = System.Math.Min(chordStart, chordEnd);
        double maxC = System.Math.Max(chordStart, chordEnd);
        if (minC > 1e-6 && (maxC / minC) > 1.12)
            return true;

        static bool StripStepVaries(UntrimmedIsoStrip? st)
        {
            if (st is null || st.Row0.Length < 2) return false;
            double d0 = Vec3.Distance(st.Row0[0], st.Row1[0]);
            double d1 = Vec3.Distance(st.Row0[^1], st.Row1[^1]);
            double mn = System.Math.Min(d0, d1);
            double mx = System.Math.Max(d0, d1);
            return mn > 1e-6 && (mx / mn) > 1.12;
        }

        return StripStepVaries(side1.UntrimmedStrip) || StripStepVaries(side2.UntrimmedStrip);
    }

    private static double SolveSliceFormFactorForExact(
        EdgeBoundaryInput side1, EdgeBoundaryInput side2,
        Vec3[] fallbackDir1, Vec3[] fallbackDir2, int sampleIndex,
        int c1, int c2, bool exact1, bool exact2,
        int vCount, double[] hullWeights,
        double b11, double b21, double b22, double b32, double b33)
    {
        Vec3 d1 = ResolveSampleDepartureDirection(side1, fallbackDir1, sampleIndex, exact1);
        Vec3 d2 = ResolveSampleDepartureDirection(side2, fallbackDir2, sampleIndex, exact2);
        return SolveFormFactorBoundaryHullLength(
            side1.Samples[sampleIndex], d1, c1,
            side2.Samples[sampleIndex], d2, c2,
            vCount, hullWeights, b11, b21, b22, b32, b33);
    }

    private static Vec3 ResolveSampleDepartureDirection(
        EdgeBoundaryInput side,
        Vec3[] fallbackDirs,
        int sampleIndex,
        bool useExactStrip)
    {
        if (useExactStrip && side.UntrimmedStrip is { } st)
        {
            double s = st.FlipCrossDirection ? -1.0 : 1.0;
            int n = st.Row0.Length;
            int cvIdx = sampleIndex == 0 ? 0 : (sampleIndex >= side.Samples.Length - 1 ? n - 1 : n / 2);
            if (((st.Row0[cvIdx] - st.Row1[cvIdx]) * s).TryUnitize(out var u))
                return u;
        }

        return fallbackDirs[sampleIndex];
    }

    /// <summary>
    /// Computes Alias Form Factor linear hull-length ratios w[0..hullCount-1]:
    ///   - Symmetric (leadRatio == 1.0): boundary hulls w[0] = w[hullCount-1] = 1.0, central hull(s) = formFactor,
    ///     intermediate hulls linearly interpolated between 1.0 and formFactor.
    ///   - Asymmetric (leadRatio != 1.0, clamped to [0.20, 5.00]): Side 1 boundary hull = sqrt(leadRatio),
    ///     Side 2 boundary hull = 1 / sqrt(leadRatio) so w[0] / w[^1] == leadRatio, with each half linearly
    ///     interpolated toward formFactor at the central hull(s).
    /// </summary>
    public static double[] ComputeFormFactorHullWeights(int hullCount, double formFactor, double leadRatio = 1.0)
    {
        if (hullCount <= 0)
            return Array.Empty<double>();

        var w = new double[hullCount];
        if (System.Math.Abs(leadRatio - 1.0) < 1e-6)
        {
            int symMaxDist = (hullCount - 1) / 2;
            if (symMaxDist == 0)
            {
                for (int k = 0; k < hullCount; k++) w[k] = 1.0;
                return w;
            }

            for (int k = 0; k < hullCount; k++)
            {
                int distFromBoundary = System.Math.Min(k, hullCount - 1 - k);
                double t = (double)distFromBoundary / symMaxDist;
                w[k] = 1.0 + t * (formFactor - 1.0);
            }

            return w;
        }

        if (hullCount == 1)
        {
            w[0] = 1.0;
            return w;
        }

        double clampedLead = System.Math.Clamp(leadRatio, 0.20, 5.00);
        double s1 = System.Math.Sqrt(clampedLead);
        double s2 = 1.0 / s1;

        if (hullCount == 2)
        {
            w[0] = s1;
            w[1] = s2;
            return w;
        }

        int maxDist = (hullCount - 1) / 2;
        int rightStart = hullCount - 1 - maxDist;
        for (int k = 0; k < hullCount; k++)
        {
            if (k < maxDist)
            {
                double t = (double)k / maxDist;
                w[k] = s1 + t * (formFactor - s1);
            }
            else if (k > rightStart)
            {
                int dist2 = hullCount - 1 - k;
                double t = (double)dist2 / maxDist;
                w[k] = s2 + t * (formFactor - s2);
            }
            else
            {
                w[k] = formFactor;
            }
        }

        return w;
    }

    /// <summary>
    /// Solves the bounded symmetric boundary hull length `a > 0` (a1 == a2 == a) for one cross-section slice
    /// such that:
    ///   || Q_{last - c2}(a) - Q_{c1}(a) || = W_gap * a
    /// This strictly matches Alias Form Factor semantics (at FF = 1.0, every CV hull segment along the
    /// section has equal length `a : a : a : a : a` without introducing opposite-direction skew across U).
    /// </summary>
    private static double SolveFormFactorBoundaryHullLength(
        EdgeSample e1, Vec3 dir1, int c1,
        EdgeSample e2, Vec3 dir2, int c2,
        int vCount,
        double[] hullWeights,
        double b11, double b21, double b22, double b32, double b33,
        Vec3? planarNormal = null)
    {
        int last = vCount - 1;
        double chordLen = System.Math.Max(Vec3.Distance(e1.Position, e2.Position), 1e-6);

        double gapWeight = 0.0;
        for (int k = c1; k < last - c2; k++)
            gapWeight += hullWeights[k];
        gapWeight = System.Math.Max(gapWeight, 0.05);

        double armWeight1 = 0.0;
        for (int k = 0; k < c1; k++) armWeight1 += hullWeights[k];

        double armWeight2 = 0.0;
        for (int k = last - c2; k < last; k++) armWeight2 += hullWeights[k];

        ComputeFormFactorConvergenceBounds(
            e2.Position - e1.Position, chordLen,
            dir1, armWeight1, dir2, armWeight2, gapWeight,
            out double nominalA, out _, out double wConv, out double aSafeCap, out double aFlat);

        if (wConv <= 0.0)
            return nominalA;

        double aConv;
        double k1 = System.Math.Abs(e1.NormalCurvatureAlong(dir1));
        double k2 = System.Math.Abs(e2.NormalCurvatureAlong(dir2));
        if (k1 < 1e-9 && k2 < 1e-9)
        {
            aConv = aFlat;
        }
        else
        {
            double EvalInnerDist(double a)
            {
                ComputeFormFactorSideSlice(e1, dir1, c1, a, hullWeights, isSide2: false, vCount, b11, b21, b22, b32, b33,
                    out var q10, out var q11, out var q12, out var q13, planarNormal);
                ComputeFormFactorSideSlice(e2, dir2, c2, a, hullWeights, isSide2: true, vCount, b11, b21, b22, b32, b33,
                    out var q20, out var q21, out var q22, out var q23, planarNormal);

                Vec3 inner1 = c1 switch { 0 => q10, 1 => q11, 2 => q12, _ => q13 };
                Vec3 inner2 = c2 switch { 0 => q20, 1 => q21, 2 => q22, _ => q23 };
                return Vec3.Distance(inner2, inner1);
            }

            aConv = SolveMonotoneSkewCompensatedRoot(EvalInnerDist, aSafeCap, gapWeight, 1e-11 * chordLen);
        }

        return (1.0 - wConv) * nominalA + wConv * aConv;
    }

    private static double SmoothStep(double edge0, double edge1, double x)
    {
        double t = System.Math.Clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    /// <summary>
    /// Computes virtual-corner convergence bounds for Form Factor sizing and smoothly blends out virtual-corner
    /// clamping when departure arms do not actually converge toward each other (e.g. S-hooks / flipped tangents).
    /// </summary>
    internal static void ComputeFormFactorConvergenceBounds(
        Vec3 cVec, double chordLen,
        Vec3 dir1, double armWeight1,
        Vec3 dir2, double armWeight2,
        double gapWeight,
        out double nominalA, out double grazingCap,
        out double convergenceWeight, out double aSafeCap, out double aFlat)
    {
        double armSum = armWeight1 + armWeight2;
        double totalWeight = System.Math.Max(armSum + gapWeight, 1.0);
        nominalA = chordLen / totalWeight;
        grazingCap = (chordLen / System.Math.Max(armSum, 0.5)) * 2.5;

        Vec3 vVec = dir2 * armWeight2 - dir1 * armWeight1;
        double vLenSq = vVec.LengthSquared;
        double cDotV = Vec3.Dot(cVec, vVec);

        if (vLenSq <= 1e-12 || cDotV >= 0.0)
        {
            convergenceWeight = 0.0;
            aSafeCap = grazingCap;
            aFlat = nominalA;
            return;
        }

        double vLen = System.Math.Sqrt(vLenSq);
        double cParallel = -cDotV / vLen;
        double cosTheta = cParallel / chordLen;

        Vec3 cHat = cVec / chordLen;
        double d1Toward = Vec3.Dot(dir1, cHat);
        double d2Toward = Vec3.Dot(dir2, -cHat);
        double minToward = (armWeight1 > 1e-9 && armWeight2 > 1e-9)
            ? System.Math.Min(d1Toward, d2Toward)
            : (armWeight1 > 1e-9 ? d1Toward : d2Toward);

        convergenceWeight = SmoothStep(0.0, 0.15, minToward) * SmoothStep(0.10, 0.35, cosTheta);
        if (convergenceWeight <= 1e-9)
        {
            convergenceWeight = 0.0;
            aSafeCap = grazingCap;
            aFlat = nominalA;
            return;
        }

        double aClosest = cParallel / vLen;
        aSafeCap = System.Math.Min(aClosest, grazingCap);
        aFlat = System.Math.Min(cParallel / (vLen + gapWeight), grazingCap);
    }

    /// <summary>
    /// Solves D(a) = sqrt((gapWeight * a)^2 + dMin^2) on [0, aMin], where aMin = argmin_{a in [0, aCap]} D(a)
    /// and dMin = D(aMin). Because F(0) = D(0) - dMin >= 0 and F(aMin) = dMin - sqrt((W*aMin)^2 + dMin^2) < 0
    /// strictly for every W > 0, a unique smooth root exists for ALL 3D skew, curvature, and FF in [0.1, 2.0]
    /// with zero jumps and zero grazing-tangency cliffs; when dMin == 0 it solves D(a) = W*a to machine precision.
    /// </summary>
    internal static double SolveMonotoneSkewCompensatedRoot(
        Func<double, double> evalDist, double aCap, double gapWeight, double distTol)
    {
        if (aCap <= 1e-12)
            return 0.0;

        // 1. Locate the first minimizer aMin of D(a) on [0, aCap] (coarse bracket + golden-section refinement).
        const int steps = 16;
        int bestIdx = 0;
        double bestDist = evalDist(0.0);

        for (int k = 1; k <= steps; k++)
        {
            double currA = aCap * k / steps;
            double currD = evalDist(currA);
            if (currD < bestDist)
            {
                bestDist = currD;
                bestIdx = k;
            }
        }

        double lo = aCap * System.Math.Max(0, bestIdx - 1) / steps;
        double hi = aCap * System.Math.Min(steps, bestIdx + 1) / steps;
        const double invPhi = 0.6180339887498948482;

        double c = hi - invPhi * (hi - lo);
        double d = lo + invPhi * (hi - lo);
        double dc = evalDist(c);
        double dd = evalDist(d);

        for (int iter = 0; iter < 28; iter++)
        {
            if (dc < dd)
            {
                hi = d;
                d = c;
                dd = dc;
                c = hi - invPhi * (hi - lo);
                dc = evalDist(c);
            }
            else
            {
                lo = c;
                c = d;
                dc = dd;
                d = lo + invPhi * (hi - lo);
                dd = evalDist(d);
            }
        }

        double aMin = 0.5 * (lo + hi);
        double dMin = evalDist(aMin);
        if (bestDist < dMin)
        {
            aMin = aCap * bestIdx / steps;
            dMin = bestDist;
        }

        if (aMin <= 1e-12)
            return 0.0;

        // 2. Strictly-bracketed bisection on [0, aMin]: F(0) >= 0, F(aMin) < 0 strictly!
        double dMinSq = dMin * dMin;
        double wSq = gapWeight * gapWeight;
        double aLo = 0.0;
        double aHi = aMin;

        for (int iter = 0; iter < 36; iter++)
        {
            double aMid = 0.5 * (aLo + aHi);
            double fMid = evalDist(aMid) - System.Math.Sqrt(wSq * aMid * aMid + dMinSq);
            if (System.Math.Abs(fMid) <= distTol)
                return aMid;

            if (fMid > 0.0)
                aLo = aMid;
            else
                aHi = aMid;
        }

        return 0.5 * (aLo + aHi);
    }

    private static void ComputeFormFactorSideSlice(
        EdgeSample e,
        Vec3 dir,
        int continuity,
        double a,
        double[] hullWeights,
        bool isSide2,
        int vCount,
        double b11, double b21, double b22, double b32, double b33,
        out Vec3 q0, out Vec3 q1, out Vec3 q2, out Vec3 q3,
        Vec3? planarNormal = null)
    {
        q0 = e.Position;
        q1 = q0;
        q2 = q0;
        q3 = q0;

        if (continuity < 1)
            return;

        int hullCount = vCount - 1;
        double w0 = isSide2 ? hullWeights[hullCount - 1] : hullWeights[0];
        double w1 = hullCount > 1 ? (isSide2 ? hullWeights[hullCount - 2] : hullWeights[1]) : 1.0;
        double w2 = hullCount > 2 ? (isSide2 ? hullWeights[hullCount - 3] : hullWeights[2]) : 1.0;

        double len1 = w0 * a;
        q1 = q0 + dir * len1;

        if (continuity < 2 || System.Math.Abs(b22) < 1e-12)
            return;

        Vec3 liftVec = (planarNormal.HasValue &&
            EdgeAligner.TryComputePlanarLiftVector(planarNormal.Value, dir, e.SurfaceNormal, out var planarLift))
            ? planarLift
            : e.SurfaceNormal;

        double svSpeed = System.Math.Abs(b11) * len1;
        double kappa = e.NormalCurvatureAlong(dir);
        double hN2 = (kappa * svSpeed * svSpeed) / b22;

        Vec3 offN2 = liftVec * hN2;
        double targetHull1 = w1 * a;
        double step12Sq = targetHull1 * targetHull1 - offN2.LengthSquared;
        double tanStep12 = System.Math.Sqrt(System.Math.Max(step12Sq, 0.25 * targetHull1 * targetHull1));
        double tanDist2 = len1 + tanStep12;

        q2 = q0 + dir * tanDist2 + offN2;

        if (continuity < 3 || System.Math.Abs(b33) < 1e-12)
            return;

        double svDotSvv = svSpeed * (b21 * len1 + b22 * tanDist2);
        double hN3 = ((e.CrossCurvatureRate * svSpeed * svSpeed * svSpeed + 3.0 * kappa * svDotSvv) - b32 * hN2) / b33;

        Vec3 offN3 = liftVec * hN3;
        double targetHull2 = w2 * a;
        double step23Sq = targetHull2 * targetHull2 - (offN3 - offN2).LengthSquared;
        double tanStep23 = System.Math.Sqrt(System.Math.Max(step23Sq, 0.25 * targetHull2 * targetHull2));
        double tanDist3 = tanDist2 + tanStep23;

        q3 = q0 + dir * tanDist3 + offN3;
    }

    /// <summary>
    /// Extracts the natural U-direction degree, span count, and knot uniformity from either
    /// an untrimmed parent surface strip or an exact boundary curve (free curve / non-rational edge).
    /// </summary>
    public static bool TryGetBoundaryStructure(
        EdgeBoundaryInput side,
        out int degree,
        out int spans,
        out bool isUniform)
    {
        if (side.UntrimmedStrip is { } strip)
        {
            degree = strip.AlongDegree;
            spans = strip.AlongSpans;
            isUniform = strip.IsAlongUniform;
            return true;
        }

        if (side.ExactCurve is { } curve)
        {
            degree = curve.Degree;
            spans = curve.Spans;
            isUniform = curve.IsUniform;
            return true;
        }

        degree = 0;
        spans = 0;
        isUniform = false;
        return false;
    }

    internal static int InferAutoUDegree(EdgeBoundaryInput side1, EdgeBoundaryInput side2)
    {
        bool has1 = TryGetBoundaryStructure(side1, out int deg1, out _, out _);
        bool has2 = TryGetBoundaryStructure(side2, out int deg2, out _, out _);

        if (has1 && has2)
        {
            // Use the highest U-degree across both inputs (surface+surface, surface+curve, or curve+curve)
            // without artificially elevating lower-degree inputs to degree 5.
            return System.Math.Clamp(System.Math.Max(deg1, deg2), 1, 9);
        }

        // When either side is a rational curve or multi-segment chain with unknown single-curve degree,
        // use at least degree 5 (or the known side's higher degree) for a clean single-span fit.
        int maxKnown = System.Math.Max(has1 ? deg1 : 0, has2 ? deg2 : 0);
        return System.Math.Clamp(System.Math.Max(5, maxKnown), 1, 9);
    }

    private static bool CanUseExactCvWithFlow(
        EdgeBoundaryInput side,
        int continuity,
        int targetUDegree,
        int targetUSpans,
        EdgeAlignMode startAlign,
        EdgeAlignMode endAlign)
    {
        var strip = side.UntrimmedStrip;
        if (!CanUseExactCv(strip, continuity, targetUDegree, targetUSpans))
            return false;

        bool CheckEnd(EdgeAlignMode mode, bool isStart)
        {
            if (mode == EdgeAlignMode.Default)
                return true;

            if (mode == EdgeAlignMode.Edge)
            {
                // On untrimmed natural boundaries Adjacent*Tangent matches the iso row; on trimmed faces
                // with diagonal side edges, fall back to differential G1/G2 + Layered Exact G0 so Edge Align works!
                Vec3? adj = isStart ? side.AdjacentStartTangent : side.AdjacentEndTangent;
                return IsStripAlignedWithAdjacentTangent(strip!, isStart, adj);
            }

            if (mode == EdgeAlignMode.Perpendicular)
                return IsStripOrthogonalAtEnd(strip!, isStart);

            return false;
        }

        return CheckEnd(startAlign, isStart: true) && CheckEnd(endAlign, isStart: false);
    }

    private static bool IsStripAlignedWithAdjacentTangent(UntrimmedIsoStrip strip, bool isStart, Vec3? adjacentTangent)
    {
        if (!adjacentTangent.HasValue || !adjacentTangent.Value.TryUnitize(out var uAdj))
            return true;

        int n = strip.Row0.Length;
        if (n < 2) return true;

        double s = strip.FlipCrossDirection ? -1.0 : 1.0;
        Vec3 crossTan = (isStart
            ? (strip.Row0[0] - strip.Row1[0])
            : (strip.Row0[n - 1] - strip.Row1[n - 1])) * s;
        if (!crossTan.TryUnitize(out var uCross))
            return true;

        return Vec3.Cross(uCross, uAdj).Length <= 0.026;
    }

    private static bool IsStripOrthogonalAtEnd(UntrimmedIsoStrip strip, bool isStart)
    {
        int n = strip.Row0.Length;
        if (n < 2) return true;

        Vec3 edgeTan = isStart
            ? (strip.Row0[1] - strip.Row0[0])
            : (strip.Row0[n - 1] - strip.Row0[n - 2]);
        double s = strip.FlipCrossDirection ? -1.0 : 1.0;
        Vec3 crossTan = (isStart
            ? (strip.Row0[0] - strip.Row1[0])
            : (strip.Row0[n - 1] - strip.Row1[n - 1])) * s;

        if (!edgeTan.TryUnitize(out var uEdge) || !crossTan.TryUnitize(out var uCross))
            return true;

        return System.Math.Abs(Vec3.Dot(uEdge, uCross)) <= 0.026;
    }

    private static bool CanUseExactCv(UntrimmedIsoStrip? strip, int continuity, int targetUDegree, int targetUSpans)
    {
        if (strip is null || !strip.IsAlongUniform)
            return false;

        if (continuity >= 1 && System.Math.Abs(strip.CrossC11) < 1e-12)
            return false;
        if (continuity >= 2 && (strip.Row2 is null || System.Math.Abs(strip.CrossC22) < 1e-12))
            return false;
        if (continuity >= 3 && (strip.Row3 is null || System.Math.Abs(strip.CrossC33) < 1e-12))
            return false;

        if (strip.AlongSpans == 1 && targetUSpans == 1 && strip.AlongDegree <= targetUDegree)
            return true;

        if (strip.AlongSpans == targetUSpans && strip.AlongDegree == targetUDegree)
            return true;

        return false;
    }

    private static ExactBoundaryCurve? GetExactG0Source(EdgeBoundaryInput side)
    {
        if (side.UntrimmedStrip is { } st)
        {
            return new ExactBoundaryCurve
            {
                Degree = st.AlongDegree,
                Spans = st.AlongSpans,
                IsUniform = st.IsAlongUniform,
                ControlPoints = st.Row0
            };
        }

        return side.ExactCurve;
    }

    private static bool CanUseExactG0(ExactBoundaryCurve? curve, int targetUDegree, int targetUSpans)
    {
        if (curve is null || !curve.IsUniform || curve.ControlPoints.Length < 2)
            return false;

        if (curve.Spans == 1 && targetUSpans == 1 && curve.Degree <= targetUDegree)
            return true;

        if (curve.Spans == targetUSpans && curve.Degree == targetUDegree)
            return true;

        return false;
    }

    private static Vec3[] ResolveExactRow0(ExactBoundaryCurve curve, int targetUDegree)
    {
        return (curve.Spans == 1 && curve.Degree < targetUDegree)
            ? BSplineBasis.ElevateBezierDegree(curve.ControlPoints, targetUDegree)
            : curve.ControlPoints;
    }

    /// <summary>
    /// Computes the exact degree-(p+1) Bezier control points of the product lambda(u) * D(u)
    /// where lambda(u) = (1 - u)*lambda0 + u*lambda1 and D(u) is a degree-p Bezier vector curve.
    /// </summary>
    private static Vec3[] MultiplyBezierByLinearScalar(Vec3[] d, double lambda0, double lambda1)
    {
        int p = d.Length - 1;
        var res = new Vec3[p + 2];
        double invP1 = 1.0 / (p + 1);

        res[0] = d[0] * lambda0;
        res[p + 1] = d[p] * lambda1;
        for (int k = 1; k <= p; k++)
        {
            double w0 = (p + 1 - k) * invP1 * lambda0;
            double w1 = k * invP1 * lambda1;
            res[k] = d[k] * w0 + d[k - 1] * w1;
        }
        return res;
    }

    /// <summary>
    /// Solves Form Factor directly on each CV column (i = 0 .. uCount - 1) for dual Exact CV-to-CV surfaces,
    /// ensuring every column's actual CV hulls satisfy Alias's exact 1 : (1+FF)/2 : FF ratio even when
    /// arched edges have CV chords much wider than surface-midpoint chords.
    /// Automatically verifies Class-A G1/G2/G3 continuity and smoothly blends toward constant-lambda
    /// only if strong 3D twist causes per-column scaling to exceed tight continuity tolerances.
    /// </summary>
    private static void FillExactCvBothSidesFormFactor(
        Vec3[,] controlPoints,
        bool[] fixedRows,
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        int c1, int c2,
        int uDegree, int uSpans,
        int vDegree, int vSpans,
        double[] uKnots, double[] vKnots,
        double b11, double b21, double b22,
        double b31, double b32, double b33,
        double[] hullWeights)
    {
        var st1 = side1.UntrimmedStrip!;
        var st2 = side2.UntrimmedStrip!;
        int uCount = uDegree + uSpans;
        int vCount = vDegree + vSpans;
        int last = vCount - 1;
        int hullCount = vCount - 1;

        bool elev1 = st1.AlongSpans == 1 && st1.AlongDegree < uDegree;
        bool elev2 = st2.AlongSpans == 1 && st2.AlongDegree < uDegree;

        Vec3[] r0_1 = elev1 ? BSplineBasis.ElevateBezierDegree(st1.Row0, uDegree) : st1.Row0;
        Vec3[] r1_1 = elev1 ? BSplineBasis.ElevateBezierDegree(st1.Row1, uDegree) : st1.Row1;
        Vec3[]? r2_1 = st1.Row2 is null ? null : (elev1 ? BSplineBasis.ElevateBezierDegree(st1.Row2, uDegree) : st1.Row2);
        Vec3[]? r3_1 = st1.Row3 is null ? null : (elev1 ? BSplineBasis.ElevateBezierDegree(st1.Row3, uDegree) : st1.Row3);

        Vec3[] r0_2 = elev2 ? BSplineBasis.ElevateBezierDegree(st2.Row0, uDegree) : st2.Row0;
        Vec3[] r1_2 = elev2 ? BSplineBasis.ElevateBezierDegree(st2.Row1, uDegree) : st2.Row1;
        Vec3[]? r2_2 = st2.Row2 is null ? null : (elev2 ? BSplineBasis.ElevateBezierDegree(st2.Row2, uDegree) : st2.Row2);
        Vec3[]? r3_2 = st2.Row3 is null ? null : (elev2 ? BSplineBasis.ElevateBezierDegree(st2.Row3, uDegree) : st2.Row3);

        double w0_s1 = hullWeights[0];
        double w1_s1 = hullCount > 1 ? hullWeights[1] : 1.0;
        double w2_s1 = hullCount > 2 ? hullWeights[2] : 1.0;
        double r1_s1 = w0_s1 > 1e-9 ? w1_s1 / w0_s1 : w1_s1;
        double r2_s1 = w0_s1 > 1e-9 ? w2_s1 / w0_s1 : w2_s1;

        double w0_s2 = hullWeights[hullCount - 1];
        double w1_s2 = hullCount > 1 ? hullWeights[hullCount - 2] : 1.0;
        double w2_s2 = hullCount > 2 ? hullWeights[hullCount - 3] : 1.0;
        double r1_s2 = w0_s2 > 1e-9 ? w1_s2 / w0_s2 : w1_s2;
        double r2_s2 = w0_s2 > 1e-9 ? w2_s2 / w0_s2 : w2_s2;

        // Solve per-column target lambdas directly on each CV column's actual 3D control points
        // using boundary hull lengths (w0_s1 * aCol, w0_s2 * aCol) plus safe non-crossing upper caps.
        var perColLam1 = new double[uCount];
        var perColLam2 = new double[uCount];
        double sumLam1 = 0.0;
        double sumLam2 = 0.0;
        double minCapLam1 = double.MaxValue;
        double minCapLam2 = double.MaxValue;

        for (int i = 0; i < uCount; i++)
        {
            double step1 = System.Math.Max(Vec3.Distance(r0_1[i], r1_1[i]), 1e-6);
            double step2 = System.Math.Max(Vec3.Distance(r0_2[i], r1_2[i]), 1e-6);

            SolveExactCvColumnHullLength(
                r0_1[i], r1_1[i], r2_1?[i], r3_1?[i], st1, c1, w0_s1, r1_s1, r2_s1,
                r0_2[i], r1_2[i], r2_2?[i], r3_2?[i], st2, c2, w0_s2, r1_s2, r2_s2,
                vCount, hullWeights, b11, b21, b22, b31, b32, b33,
                out double aCol, out double capACol);

            perColLam1[i] = System.Math.Clamp((aCol * w0_s1) / step1, 1e-4, 1e4);
            perColLam2[i] = System.Math.Clamp((aCol * w0_s2) / step2, 1e-4, 1e4);
            sumLam1 += perColLam1[i];
            sumLam2 += perColLam2[i];

            minCapLam1 = System.Math.Min(minCapLam1, System.Math.Clamp((0.92 * capACol * w0_s1) / step1, 1e-4, 1e4));
            minCapLam2 = System.Math.Min(minCapLam2, System.Math.Clamp((0.92 * capACol * w0_s2) / step2, 1e-4, 1e4));
        }

        // Base constant-lambda guarantees machine-zero G0/G1/G2/G3 AND prevents end-column overshoot on tapered S-bends.
        double baseLam1 = System.Math.Min(sumLam1 / uCount, minCapLam1);
        double baseLam2 = System.Math.Min(sumLam2 / uCount, minCapLam2);

        // Pure parent-geometry check (independent of FF so dragging FF NEVER switches branches!):
        // per-column lambda is algebraically exact to machine zero when cross-tangents are parallel
        // across U and cross-profile is linear for c >= 2 (e.g. extruded/cylindrical/planar arches).
        bool usePerCol1 = SupportsPerColumnExactLambda(r0_1, r1_1, r2_1, r3_1, c1);
        bool usePerCol2 = SupportsPerColumnExactLambda(r0_2, r1_2, r2_2, r3_2, c2);

        for (int i = 0; i < uCount; i++)
        {
            double l1 = usePerCol1 ? perColLam1[i] : baseLam1;
            double l2 = usePerCol2 ? perColLam2[i] : baseLam2;

            EvalExactCvColumnPoints(r0_1[i], r1_1[i], r2_1?[i], r3_1?[i], st1, c1, l1, r1_s1, r2_s1,
                b11, b21, b22, b31, b32, b33, out var s10, out var s11, out var s12, out var s13);
            controlPoints[i, 0] = s10;
            if (c1 >= 1) controlPoints[i, 1] = s11;
            if (c1 >= 2) controlPoints[i, 2] = s12;
            if (c1 >= 3) controlPoints[i, 3] = s13;

            EvalExactCvColumnPoints(r0_2[i], r1_2[i], r2_2?[i], r3_2?[i], st2, c2, l2, r1_s2, r2_s2,
                b11, b21, b22, b31, b32, b33, out var s20, out var s21, out var s22, out var s23);
            controlPoints[i, last] = s20;
            if (c2 >= 1) controlPoints[i, last - 1] = s21;
            if (c2 >= 2) controlPoints[i, last - 2] = s22;
            if (c2 >= 3) controlPoints[i, last - 3] = s23;
        }

        for (int j = 0; j <= c1; j++) fixedRows[j] = true;
        for (int j = 0; j <= c2; j++) fixedRows[last - j] = true;
    }

    private static bool SupportsPerColumnExactLambda(
        Vec3[] r0, Vec3[] r1, Vec3[]? r2, Vec3[]? r3, int continuity)
    {
        if (continuity <= 0 || r0.Length <= 1)
            return true;

        // 1. All columns must share the same outward departure direction (zero 3D cross-twist along U).
        if (!(r0[0] - r1[0]).TryUnitize(out var refDir))
            return false;

        for (int i = 0; i < r0.Length; i++)
        {
            Vec3 d1 = r0[i] - r1[i];
            if (!d1.TryUnitize(out var uDir))
                return false;

            if (Vec3.Cross(refDir, uDir).Length > 1e-6)
                return false;

            // 2. For G2+, non-zero cross-curvature breaks exact G2 under non-constant lambda (Jensen's inequality E[l^2] != E[l]^2).
            if (continuity >= 2 && r2 is not null)
            {
                Vec3 d2 = r2[i] - r0[i];
                double d2Len = d2.Length;
                if (d2Len > 1e-9 && Vec3.Cross(d2 / d2Len, uDir).Length > 1e-6)
                    return false;
            }

            if (continuity >= 3 && r3 is not null)
            {
                Vec3 d3 = r3[i] - r0[i];
                double d3Len = d3.Length;
                if (d3Len > 1e-9 && Vec3.Cross(d3 / d3Len, uDir).Length > 1e-6)
                    return false;
            }
        }

        return true;
    }

    private static void SolveExactCvColumnHullLength(
        Vec3 a0_1, Vec3 a1_1, Vec3? a2_1, Vec3? a3_1, UntrimmedIsoStrip st1, int c1, double w0_1, double r1_1, double r2_1,
        Vec3 a0_2, Vec3 a1_2, Vec3? a2_2, Vec3? a3_2, UntrimmedIsoStrip st2, int c2, double w0_2, double r1_2, double r2_2,
        int vCount, double[] hullWeights,
        double b11, double b21, double b22,
        double b31, double b32, double b33,
        out double solvedA, out double capA)
    {
        int last = vCount - 1;
        double chordLen = System.Math.Max(Vec3.Distance(a0_1, a0_2), 1e-6);

        double gapWeight = 0.0;
        for (int k = c1; k < last - c2; k++) gapWeight += hullWeights[k];
        gapWeight = System.Math.Max(gapWeight, 0.05);

        double armWeight1 = 0.0;
        for (int k = 0; k < c1; k++) armWeight1 += hullWeights[k];
        double armWeight2 = 0.0;
        for (int k = last - c2; k < last; k++) armWeight2 += hullWeights[k];

        double step1 = System.Math.Max(Vec3.Distance(a0_1, a1_1), 1e-6);
        double step2 = System.Math.Max(Vec3.Distance(a0_2, a1_2), 1e-6);
        double s1 = st1.FlipCrossDirection ? -1.0 : 1.0;
        double s2 = st2.FlipCrossDirection ? -1.0 : 1.0;
        Vec3 dir1 = (a0_1 - a1_1) * (s1 / step1);
        Vec3 dir2 = (a0_2 - a1_2) * (s2 / step2);

        ComputeFormFactorConvergenceBounds(
            a0_2 - a0_1, chordLen,
            dir1, armWeight1, dir2, armWeight2, gapWeight,
            out double nominalA, out double grazingCap, out double wConv, out double aSafeCap, out double aFlat);

        if (wConv <= 0.0)
        {
            solvedA = nominalA;
            capA = grazingCap;
            return;
        }

        capA = (1.0 - wConv) * grazingCap + wConv * aSafeCap;

        double aConv;
        bool flat1 = c1 < 2 || a2_1 is null || Vec3.Cross(a2_1.Value - a0_1, dir1).Length <= 1e-9 * chordLen;
        bool flat2 = c2 < 2 || a2_2 is null || Vec3.Cross(a2_2.Value - a0_2, dir2).Length <= 1e-9 * chordLen;
        if (flat1 && flat2)
        {
            aConv = aFlat;
        }
        else
        {
            double EvalColDist(double a)
            {
                double l1 = (a * w0_1) / step1;
                double l2 = (a * w0_2) / step2;
                EvalExactCvColumnPoints(a0_1, a1_1, a2_1, a3_1, st1, c1, l1, r1_1, r2_1,
                    b11, b21, b22, b31, b32, b33, out var p10, out var p11, out var p12, out var p13);
                EvalExactCvColumnPoints(a0_2, a1_2, a2_2, a3_2, st2, c2, l2, r1_2, r2_2,
                    b11, b21, b22, b31, b32, b33, out var p20, out var p21, out var p22, out var p23);

                Vec3 in1 = c1 switch { 0 => p10, 1 => p11, 2 => p12, _ => p13 };
                Vec3 in2 = c2 switch { 0 => p20, 1 => p21, 2 => p22, _ => p23 };
                return Vec3.Distance(in2, in1);
            }

            aConv = SolveMonotoneSkewCompensatedRoot(EvalColDist, aSafeCap, gapWeight, 1e-11 * chordLen);
        }

        solvedA = (1.0 - wConv) * nominalA + wConv * aConv;
    }

    private static void EvalExactCvColumnPoints(
        Vec3 a0, Vec3 a1, Vec3? a2, Vec3? a3,
        UntrimmedIsoStrip strip,
        int continuity,
        double lambda,
        double w1, double w2,
        double b11, double b21, double b22,
        double b31, double b32, double b33,
        out Vec3 q0, out Vec3 q1, out Vec3 q2, out Vec3 q3)
    {
        q0 = a0;
        q1 = a0;
        q2 = a0;
        q3 = a0;

        if (continuity < 1) return;

        double s = strip.FlipCrossDirection ? -1.0 : 1.0;
        q1 = a0 + (a0 - a1) * (s * lambda);
        if (continuity < 2 || a2 is null) return;

        double a11 = strip.CrossC11;
        double a21 = strip.CrossC21;
        double a22 = strip.CrossC22;
        double mu = (b11 * lambda) / a11;
        double mu2 = mu * mu;

        double nuA11 = -s * (b21 + (1.0 + w1) * b22) * lambda;
        double nu = nuA11 / a11;

        double coeffA2 = (mu2 * a22) / b22;
        double coeffA1 = (mu2 * a21 + s * lambda * b21 + nuA11) / b22;

        Vec3 d1 = a1 - a0;
        Vec3 d2 = a2.Value - a0;
        q2 = a0 + d2 * coeffA2 + d1 * coeffA1;

        if (continuity < 3 || a3 is null || System.Math.Abs(b33) < 1e-12) return;

        double mu3 = mu2 * mu;
        Vec3 d3 = a3.Value - a0;
        Vec3 aww = d1 * a21 + d2 * a22;
        Vec3 awww = d1 * strip.CrossC31 + d2 * strip.CrossC32 + d3 * strip.CrossC33;
        double gammaA11 = -s * (b31 + b32 * (1.0 + w1) + b33 * (1.0 + w1 + w2)) * lambda;
        Vec3 bvvvTarget = -awww * (s * mu3) - aww * (s * 3.0 * mu * nu) + d1 * gammaA11;

        Vec3 q1m0 = q1 - a0;
        Vec3 q2m0 = q2 - a0;
        q3 = a0 + (bvvvTarget - q1m0 * b31 - q2m0 * b32) / b33;
    }

    private static void FillExactCvSide(
        Vec3[,] controlPoints,
        bool[] fixedRows,
        UntrimmedIsoStrip strip,
        int continuity,
        int targetUDegree,
        bool isSide2,
        int vCount,
        double b11, double b21, double b22,
        double b31, double b32, double b33,
        double grevilleStep1,
        double chordStart,
        double meanChord,
        double chordEnd,
        double shapeFactor,
        double crownTanBoost,
        bool useFormFactorRatio,
        double ffHullStart,
        double ffHullMid,
        double ffHullEnd,
        double[] hullWeights,
        bool useLinearLambda)
    {
        bool elevate = strip.AlongSpans == 1 && strip.AlongDegree < targetUDegree;

        Vec3[] r0 = elevate ? BSplineBasis.ElevateBezierDegree(strip.Row0, targetUDegree) : strip.Row0;
        int uCount = r0.Length;
        int idx0 = isSide2 ? vCount - 1 : 0;
        int idx1 = isSide2 ? vCount - 2 : 1;
        int idx2 = isSide2 ? vCount - 3 : 2;
        int idx3 = isSide2 ? vCount - 4 : 3;

        // Exact G0: Q0 = A0 (always 0.000000 mm error!).
        for (int i = 0; i < uCount; i++)
            controlPoints[i, idx0] = r0[i];
        fixedRows[idx0] = true;

        if (continuity < 1)
            return;

        int hullCount = vCount - 1;
        double w0 = isSide2 ? hullWeights[hullCount - 1] : hullWeights[0];
        double w1 = hullCount > 1 ? (isSide2 ? hullWeights[hullCount - 2] : hullWeights[1]) : 1.0;
        double w2 = hullCount > 2 ? (isSide2 ? hullWeights[hullCount - 3] : hullWeights[2]) : 1.0;
        double hullRatio1 = w0 > 1e-9 ? w1 / w0 : w1;
        double hullRatio2 = w0 > 1e-9 ? w2 / w0 : w2;

        double a11 = strip.CrossC11;
        double a21 = strip.CrossC21;
        double a22 = strip.CrossC22;
        double sSign = strip.FlipCrossDirection ? -1.0 : 1.0;

        // --- Branch A: Linearly-varying lambda(u) across U (Alias-matched balanced Start & End hulls!) ---
        if (useLinearLambda)
        {
            int pOrig = strip.AlongDegree;
            double stepStart = System.Math.Max(Vec3.Distance(strip.Row0[0], strip.Row1[0]), 1e-6);
            double stepEnd = System.Math.Max(Vec3.Distance(strip.Row0[^1], strip.Row1[^1]), 1e-6);

            double targetStart = useFormFactorRatio ? ffHullStart * w0 : grevilleStep1 * chordStart * shapeFactor;
            double targetEnd = useFormFactorRatio ? ffHullEnd * w0 : grevilleStep1 * chordEnd * shapeFactor;

            double lambda0 = System.Math.Clamp(targetStart / stepStart, 1e-4, 1e4);
            double lambda1 = System.Math.Clamp(targetEnd / stepEnd, 1e-4, 1e4);

            // Exact G1: Q1(u) = A0(u) + sSign * lambda(u) * (A0(u) - A1(u)) -> exact degree (pOrig + 1) Bezier!
            var diffOut = new Vec3[pOrig + 1];
            for (int i = 0; i <= pOrig; i++)
                diffOut[i] = (strip.Row0[i] - strip.Row1[i]) * sSign;

            Vec3[] prodDegP1 = MultiplyBezierByLinearScalar(diffOut, lambda0, lambda1);
            Vec3[] q1Offset = (pOrig + 1 < targetUDegree)
                ? BSplineBasis.ElevateBezierDegree(prodDegP1, targetUDegree)
                : prodDegP1;

            for (int i = 0; i < uCount; i++)
                controlPoints[i, idx1] = r0[i] + q1Offset[i];
            fixedRows[idx1] = true;

            if (continuity < 2 || strip.Row2 is null || System.Math.Abs(b22) < 1e-12)
                return;

            // Exact G2 at every u via sampling the exact analytical C^2 formula with lambda(u) and fitting pinned ends!
            // (If targetUDegree >= pOrig + 2, this reproduces Q2(u) to machine zero; at pOrig + 1, < 0.05%!)
            var origUKnots = BSplineBasis.CreateClampedUniformKnots(pOrig, 1);
            int evalCount = System.Math.Max(25, targetUDegree * 6 + 1);
            var uParams = new double[evalCount];
            var q2Samples = new Vec3[evalCount];
            var q3Samples = (continuity >= 3 && strip.Row3 is not null && System.Math.Abs(b33) > 1e-12)
                ? new Vec3[evalCount]
                : null;

            double shapeBoostStep = continuity >= 3 ? 0.0 : 0.35 * crownTanBoost;

            for (int s = 0; s < evalCount; s++)
            {
                double u = (double)s / (evalCount - 1);
                uParams[s] = u;

                Vec3 a0u = EvalBezierPoint(strip.Row0, pOrig, origUKnots, u);
                Vec3 a1u = EvalBezierPoint(strip.Row1, pOrig, origUKnots, u);
                Vec3 a2u = EvalBezierPoint(strip.Row2, pOrig, origUKnots, u);

                double lam = (1.0 - u) * lambda0 + u * lambda1;
                double mu = (b11 * lam) / a11;
                double mu2 = mu * mu;

                double nuA11 = useFormFactorRatio
                    ? -sSign * (b21 + (1.0 + hullRatio1) * b22) * lam
                    : -sSign * (shapeBoostStep * lam * b22);
                double nu = nuA11 / a11;

                double cA2 = (mu2 * a22) / b22;
                double cA1 = (mu2 * a21 + sSign * lam * b21 + nuA11) / b22;

                Vec3 d1 = a1u - a0u;
                Vec3 d2 = a2u - a0u;
                Vec3 q2u = a0u + d2 * cA2 + d1 * cA1;
                q2Samples[s] = q2u;

                if (q3Samples is not null && strip.Row3 is not null && System.Math.Abs(b33) > 1e-12)
                {
                    Vec3 a3u = EvalBezierPoint(strip.Row3, pOrig, origUKnots, u);
                    Vec3 d3 = a3u - a0u;
                    Vec3 aww = d1 * a21 + d2 * a22;
                    Vec3 awww = d1 * strip.CrossC31 + d2 * strip.CrossC32 + d3 * strip.CrossC33;
                    double gammaA11 = useFormFactorRatio
                        ? -sSign * (b31 + b32 * (1.0 + hullRatio1) + b33 * (1.0 + hullRatio1 + hullRatio2)) * lam
                        : 0.0;
                    Vec3 bvvv = -awww * (sSign * mu2 * mu) - aww * (sSign * 3.0 * mu * nu) + d1 * gammaA11;
                    Vec3 q1m0 = (a0u - a1u) * (sSign * lam);
                    Vec3 q2m0 = q2u - a0u;
                    q3Samples[s] = a0u + (bvvv - q1m0 * b31 - q2m0 * b32) / b33;
                }
            }

            Vec3[] fittedQ2 = BSplineBasis.FitCurvePinnedEnds(uParams, q2Samples, targetUDegree, 1, 0.0);
            for (int i = 0; i < uCount; i++)
                controlPoints[i, idx2] = fittedQ2[i];
            fixedRows[idx2] = true;

            if (q3Samples is not null)
            {
                Vec3[] fittedQ3 = BSplineBasis.FitCurvePinnedEnds(uParams, q3Samples, targetUDegree, 1, 0.0);
                for (int i = 0; i < uCount; i++)
                    controlPoints[i, idx3] = fittedQ3[i];
                fixedRows[idx3] = true;
            }

            return;
        }

        // --- Branch B: Constant lambda across U (exact machine-zero G0/G1/G2/G3 on same-degree parents) ---
        Vec3[] r1 = elevate ? BSplineBasis.ElevateBezierDegree(strip.Row1, targetUDegree) : strip.Row1;
        Vec3[]? r2 = strip.Row2 is null ? null : (elevate ? BSplineBasis.ElevateBezierDegree(strip.Row2, targetUDegree) : strip.Row2);
        Vec3[]? r3 = strip.Row3 is null ? null : (elevate ? BSplineBasis.ElevateBezierDegree(strip.Row3, targetUDegree) : strip.Row3);

        double constStepStart = System.Math.Max(Vec3.Distance(r0[0], r1[0]), 1e-6);
        double constStepEnd = System.Math.Max(Vec3.Distance(r0[^1], r1[^1]), 1e-6);
        double meanParentStep = 0.0;
        for (int i = 0; i < uCount; i++)
            meanParentStep += Vec3.Distance(r0[i], r1[i]);
        meanParentStep = System.Math.Max(meanParentStep / uCount, 1e-6);

        double lambda;
        if (useFormFactorRatio)
        {
            // Compute ideal lambda at Start, Mid, and End and cap by the tightest end so neither
            // Start nor End overshoots its local corner on tapered / stepped 3D surfaces!
            double lamStart = (ffHullStart * w0) / constStepStart;
            double lamMid = (ffHullMid * w0) / meanParentStep;
            double lamEnd = (ffHullEnd * w0) / constStepEnd;
            double minEndLam = System.Math.Min(lamStart, lamEnd);
            double chosen = System.Math.Min(lamMid, minEndLam * 1.05);
            lambda = System.Math.Clamp(chosen, 1e-4, 1e4);
        }
        else
        {
            double targetStep = grevilleStep1 * meanChord * shapeFactor;
            lambda = System.Math.Clamp(targetStep / meanParentStep, 1e-4, 1e4);
        }

        for (int i = 0; i < uCount; i++)
            controlPoints[i, idx1] = r0[i] + (r0[i] - r1[i]) * (sSign * lambda);
        fixedRows[idx1] = true;

        if (continuity < 2 || r2 is null || System.Math.Abs(b22) < 1e-12)
            return;

        double muConst = (b11 * lambda) / a11;
        double mu2Const = muConst * muConst;

        double nuA11Const = useFormFactorRatio
            ? -sSign * (b21 + (1.0 + hullRatio1) * b22) * lambda
            : -sSign * ((continuity >= 3 ? 0.0 : 0.35 * crownTanBoost) * lambda * b22);
        double nuConst = nuA11Const / a11;

        double coeffA2 = (mu2Const * a22) / b22;
        double coeffA1 = (mu2Const * a21 + sSign * lambda * b21 + nuA11Const) / b22;

        for (int i = 0; i < uCount; i++)
        {
            Vec3 d1 = r1[i] - r0[i];
            Vec3 d2 = r2[i] - r0[i];
            controlPoints[i, idx2] = r0[i] + d2 * coeffA2 + d1 * coeffA1;
        }
        fixedRows[idx2] = true;

        if (continuity < 3 || r3 is null || System.Math.Abs(b33) < 1e-12)
            return;

        double mu3Const = mu2Const * muConst;
        double a31 = strip.CrossC31;
        double a32 = strip.CrossC32;
        double a33 = strip.CrossC33;

        double gammaA11Const = useFormFactorRatio
            ? -sSign * (b31 + b32 * (1.0 + hullRatio1) + b33 * (1.0 + hullRatio1 + hullRatio2)) * lambda
            : 0.0;

        for (int i = 0; i < uCount; i++)
        {
            Vec3 a1m0 = r1[i] - r0[i];
            Vec3 a2m0 = r2[i] - r0[i];
            Vec3 a3m0 = r3[i] - r0[i];

            Vec3 aww = a1m0 * a21 + a2m0 * a22;
            Vec3 awww = a1m0 * a31 + a2m0 * a32 + a3m0 * a33;
            Vec3 bvvvTarget = -awww * (sSign * mu3Const) - aww * (sSign * 3.0 * muConst * nuConst) + a1m0 * gammaA11Const;

            Vec3 q1m0 = controlPoints[i, idx1] - r0[i];
            Vec3 q2m0 = controlPoints[i, idx2] - r0[i];

            Vec3 rhs = bvvvTarget - q1m0 * b31 - q2m0 * b32;
            controlPoints[i, idx3] = r0[i] + rhs / b33;
        }
        fixedRows[idx3] = true;
    }

    private static Vec3 EvalBezierPoint(Vec3[] cps, int degree, double[] knots, double u)
    {
        int span = BSplineBasis.FindSpan(cps.Length, degree, knots, u);
        int stride = degree + 1;
        Span<double> n = stride <= 32 ? stackalloc double[stride] : new double[stride];
        BSplineBasis.EvaluateBasisDerivativesInto(span, u, degree, knots, 0, n);
        int iStart = span - degree;
        Vec3 pt = Vec3.Zero;
        for (int k = 0; k <= degree; k++)
            pt += cps[iStart + k] * n[k];
        return pt;
    }

    private static void FillDifferentialBoundaryRows(
        Vec3[,] controlPoints,
        bool[] fixedRows,
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        int c1,
        int c2,
        bool solveSide1,
        bool solveSide2,
        int uDegree,
        int uSpans,
        double[] uKnots,
        int vCount,
        double[] grevilleV,
        double b11,
        double b21,
        double b22,
        double b31,
        double b32,
        double b33,
        double shape1,
        double shape2,
        double crownTanBoost,
        bool useFormFactorRatio,
        double[] hullWeights,
        Vec3[]? precomputedDir1,
        Vec3[]? precomputedDir2,
        Vec3[]? exactRow0Side1 = null,
        Vec3[]? exactRow0Side2 = null,
        Vec3? startConnectPlane = null,
        Vec3? endConnectPlane = null)
    {
        int sampleCount = side1.Samples.Length;
        int uCount = controlPoints.GetLength(0);

        bool isCustomVsr = parameters.BlendControl == BlendControlMode.Custom;
        Vec3[] dir1 = precomputedDir1 ?? Array.Empty<Vec3>();
        Vec3[] dir2 = precomputedDir2 ?? Array.Empty<Vec3>();

        var uParams = new double[sampleCount];
        var rowSamples = new Vec3[vCount][];
        for (int j = 0; j < vCount; j++)
            rowSamples[j] = new Vec3[sampleCount];

        bool hasB22 = System.Math.Abs(b22) > 1e-12;
        bool hasB33 = System.Math.Abs(b33) > 1e-12;

        int last = vCount - 1;
        for (int s = 0; s < sampleCount; s++)
        {
            var e1 = side1.Samples[s];
            var e2 = side2.Samples[s];
            uParams[s] = e1.NormalizedU;

            double chordLen = System.Math.Max((e2.Position - e1.Position).Length, 1e-6);
            Vec3? slicePlane = s == 0 ? startConnectPlane : (s == sampleCount - 1 ? endConnectPlane : null);

            if (useFormFactorRatio)
            {
                double sliceA = SolveFormFactorBoundaryHullLength(
                    e1, dir1[s], c1,
                    e2, dir2[s], c2,
                    vCount, hullWeights,
                    b11, b21, b22, b32, b33,
                    slicePlane);

                double mult1 = isCustomVsr
                    ? EvalQuadraticStationScale(e1.NormalizedU, parameters.CustomSide1StartScale, parameters.CustomSide1MidScale, parameters.CustomSide1EndScale)
                    : 1.0;
                double mult2 = isCustomVsr
                    ? EvalQuadraticStationScale(e2.NormalizedU, parameters.CustomSide2StartScale, parameters.CustomSide2MidScale, parameters.CustomSide2EndScale)
                    : 1.0;

                if (solveSide1)
                {
                    ComputeFormFactorSideSlice(e1, dir1[s], c1, sliceA * mult1, hullWeights, isSide2: false, vCount, b11, b21, b22, b32, b33,
                        out var q0, out var q1, out var q2, out var q3, slicePlane);
                    rowSamples[0][s] = q0;
                    if (c1 >= 1) rowSamples[1][s] = q1;
                    if (c1 >= 2 && hasB22) rowSamples[2][s] = q2;
                    if (c1 >= 3 && hasB33) rowSamples[3][s] = q3;
                }

                if (solveSide2)
                {
                    ComputeFormFactorSideSlice(e2, dir2[s], c2, sliceA * mult2, hullWeights, isSide2: true, vCount, b11, b21, b22, b32, b33,
                        out var q0, out var q1, out var q2, out var q3, slicePlane);
                    rowSamples[last][s] = q0;
                    if (c2 >= 1) rowSamples[last - 1][s] = q1;
                    if (c2 >= 2 && hasB22) rowSamples[last - 2][s] = q2;
                    if (c2 >= 3 && hasB33) rowSamples[last - 3][s] = q3;
                }
            }
            else
            {
                if (solveSide1)
                {
                    ComputeDifferentialSideSlice(
                        e1, dir1[s], c1, chordLen, shape1, crownTanBoost,
                        grevilleV[1], vCount > 2 ? grevilleV[2] : 0.0, vCount > 3 ? grevilleV[3] : 0.0,
                        b11, b21, b22, b32, b33,
                        out var q0, out var q1, out var q2, out var q3, slicePlane);

                    rowSamples[0][s] = q0;
                    if (c1 >= 1) rowSamples[1][s] = q1;
                    if (c1 >= 2 && hasB22) rowSamples[2][s] = q2;
                    if (c1 >= 3 && hasB33) rowSamples[3][s] = q3;
                }

                if (solveSide2)
                {
                    ComputeDifferentialSideSlice(
                        e2, dir2[s], c2, chordLen, shape2, crownTanBoost,
                        1.0 - grevilleV[last - 1],
                        vCount > 2 ? 1.0 - grevilleV[last - 2] : 0.0,
                        vCount > 3 ? 1.0 - grevilleV[last - 3] : 0.0,
                        b11, b21, b22, b32, b33,
                        out var q0, out var q1, out var q2, out var q3, slicePlane);

                    rowSamples[last][s] = q0;
                    if (c2 >= 1) rowSamples[last - 1][s] = q1;
                    if (c2 >= 2 && hasB22) rowSamples[last - 2][s] = q2;
                    if (c2 >= 3 && hasB33) rowSamples[last - 3][s] = q3;
                }
            }
        }

        // Never apply D2 fairing regularization to G0 contact rows (0 / last), as shrinking CVs toward the chord breaks G0!
        // For non-exact boundary contact rows, apply monotone-guarded IRLS minimax fitting to suppress peak G0 errors.
        void FitAndStoreRow(int rowIdx, double rowFairing, double rowAutoD3 = 0.0, Vec3? startSurfN = null, Vec3? endSurfN = null)
        {
            bool isContactRow = rowIdx == 0 || rowIdx == last;
            Vec3[] fitted;
            if (isContactRow && rowFairing == 0.0)
            {
                fitted = BSplineBasis.FitCurvePinnedEndsIrls(
                    uParams, rowSamples[rowIdx], uDegree, uKnots,
                    fairingWeight: 0.0, autoD3Weight: rowAutoD3,
                    startSurfaceNormal: startSurfN, endSurfaceNormal: endSurfN,
                    maxIterations: 4);
            }
            else if (rowFairing == 0.0 && (startSurfN.HasValue || endSurfN.HasValue))
            {
                fitted = BSplineBasis.FitCurvePinnedEndsWithTangentPlanes(
                    uParams, rowSamples[rowIdx], uDegree, uKnots, startSurfN, endSurfN, rowAutoD3);
            }
            else
            {
                fitted = BSplineBasis.FitCurvePinnedEnds(
                    uParams, rowSamples[rowIdx], uDegree, uKnots, rowFairing, rowAutoD3);
            }
            for (int i = 0; i < uCount; i++)
                controlPoints[i, rowIdx] = fitted[i];
            fixedRows[rowIdx] = true;
        }

        int effC1 = c1 >= 3 && !hasB33 ? (hasB22 ? 2 : 1) : (c1 == 2 && !hasB22 ? 1 : c1);
        int effC2 = c2 >= 3 && !hasB33 ? (hasB22 ? 2 : 1) : (c2 == 2 && !hasB22 ? 1 : c2);

        double row0AutoD3 = ComputeRow0AutoD3Fairing(uDegree, uSpans, uCount);
        double normalAutoFairing = ComputeNormalAutoFairing(uDegree, uSpans, uCount);
        double[] grevilleU = ComputeGrevilleAbscissae(uCount, uDegree, uKnots);

        // Degree-adaptive anti-oscillation fairing floor for single-span high-degree LSQ fallback only;
        // multi-span B-splines have local support and must not be penalized when adding degree/spans.
        double highDegFloor = uSpans > 1
            ? 0.0
            : uDegree switch
            {
                <= 5 => 0.0,
                6 => 2e-5,
                7 => 8e-5,
                8 => 2e-4,
                _ => 5e-4
            };

        void SolveNonExactInnerRowsByColumnPrior(
            EdgeBoundaryInput side,
            Vec3[] sideDirs,
            int effC,
            bool isSide2)
        {
            int idx0 = isSide2 ? last : 0;
            int idx1 = isSide2 ? last - 1 : 1;
            int idx2 = isSide2 ? last - 2 : 2;
            int idx3 = isSide2 ? last - 3 : 3;

            var dist1 = new double[sampleCount];
            var dist2 = effC >= 2 ? new double[sampleCount] : null;
            var dist3 = effC >= 3 ? new double[sampleCount] : null;
            var normH2 = effC >= 2 ? new double[sampleCount] : null;
            var normH3 = effC >= 3 ? new double[sampleCount] : null;

            for (int s = 0; s < sampleCount; s++)
            {
                Vec3 q0 = rowSamples[idx0][s];
                Vec3 d = sideDirs[s];
                Vec3 n = side.Samples[s].SurfaceNormal;
                double d1 = System.Math.Max(Vec3.Dot(rowSamples[idx1][s] - q0, d), 1e-6);
                dist1[s] = d1;
                if (dist2 != null)
                {
                    Vec3 rel2 = rowSamples[idx2][s] - q0;
                    dist2[s] = System.Math.Max(Vec3.Dot(rel2, d), d1 * 1.1);
                    normH2![s] = Vec3.Dot(rel2, n);
                }
                if (dist3 != null)
                {
                    Vec3 rel3 = rowSamples[idx3][s] - q0;
                    dist3[s] = System.Math.Max(Vec3.Dot(rel3, d), dist2![s] * 1.1);
                    normH3![s] = Vec3.Dot(rel3, n);
                }
            }

            SmoothScalarProfilePreserveEnds(dist1, iterations: 2);
            if (dist2 != null) SmoothScalarProfilePreserveEnds(dist2, iterations: 2);
            if (dist3 != null) SmoothScalarProfilePreserveEnds(dist3, iterations: 2);

            for (int i = 0; i < uCount; i++)
            {
                double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                Vec3 nI = InterpolateSampleNormal(side.Samples, uG);
                Vec3 rawDirI = InterpolateUnitDirection(uParams, sideDirs, uG, side.Samples);
                Vec3 dirI = rawDirI.ProjectOntoPlane(nI).UnitizeOrDefault(rawDirI);

                Vec3? endPlane = i == 0 ? startConnectPlane : (i == uCount - 1 ? endConnectPlane : null);
                Vec3 liftI = (endPlane.HasValue &&
                    EdgeAligner.TryComputePlanarLiftVector(endPlane.Value, dirI, nI, out var planarLiftI))
                    ? planarLiftI
                    : nI;

                Vec3 p0 = controlPoints[i, idx0];
                controlPoints[i, idx1] = p0 + dirI * InterpolateScalarTable(uParams, dist1, uG);
                fixedRows[idx1] = true;

                if (dist2 != null && idx2 > 0 && idx2 < last)
                {
                    controlPoints[i, idx2] = p0 + dirI * InterpolateScalarTable(uParams, dist2, uG)
                        + liftI * InterpolateScalarTable(uParams, normH2!, uG);
                    fixedRows[idx2] = true;
                }

                if (dist3 != null && idx3 > 0 && idx3 < last)
                {
                    controlPoints[i, idx3] = p0 + dirI * InterpolateScalarTable(uParams, dist3, uG)
                        + liftI * InterpolateScalarTable(uParams, normH3!, uG);
                    fixedRows[idx3] = true;
                }
            }

            ReMatchSideContinuity(
                controlPoints, side, uDegree, uKnots,
                isSide2: isSide2, effC, b11, b21, b22, b31, b32, b33,
                normalFairingWeight: normalAutoFairing,
                startPlaneNormal: startConnectPlane,
                endPlaneNormal: endConnectPlane);
        }

        if (solveSide1)
        {
            bool isExactSide1 = exactRow0Side1 is not null && exactRow0Side1.Length == uCount;
            if (isExactSide1)
            {
                for (int i = 0; i < uCount; i++)
                    controlPoints[i, 0] = exactRow0Side1![i];
                fixedRows[0] = true;
            }
            else
            {
                Vec3? s1StartN = effC1 >= 1 && side1.Samples[0].HasSurface ? side1.Samples[0].SurfaceNormal : null;
                Vec3? s1EndN = effC1 >= 1 && side1.Samples[^1].HasSurface ? side1.Samples[^1].SurfaceNormal : null;
                FitAndStoreRow(0, 0.0, row0AutoD3, s1StartN, s1EndN);
            }

            bool hasSurf1 = Array.Exists(side1.Samples, s => s.HasSurface);
            if (effC1 >= 1 && !isExactSide1 && hasSurf1 && dir1.Length == sampleCount)
            {
                SolveNonExactInnerRowsByColumnPrior(side1, dir1, effC1, isSide2: false);
            }
            else
            {
                double side1InnerFairing = !isExactSide1
                    ? System.Math.Max(parameters.FairingWeight, highDegFloor)
                    : parameters.FairingWeight;

                for (int j = 1; j <= effC1; j++)
                    FitAndStoreRow(j, side1InnerFairing);

                if (side1InnerFairing > 0.0 && effC1 >= 1 && hasSurf1)
                {
                    ReMatchSideContinuity(
                        controlPoints, side1, uDegree, uKnots,
                        isSide2: false, effC1, b11, b21, b22, b31, b32, b33,
                        normalFairingWeight: normalAutoFairing,
                        startPlaneNormal: startConnectPlane,
                        endPlaneNormal: endConnectPlane);
                }
            }
        }

        if (solveSide2)
        {
            bool isExactSide2 = exactRow0Side2 is not null && exactRow0Side2.Length == uCount;
            if (isExactSide2)
            {
                for (int i = 0; i < uCount; i++)
                    controlPoints[i, last] = exactRow0Side2![i];
                fixedRows[last] = true;
            }
            else
            {
                Vec3? s2StartN = effC2 >= 1 && side2.Samples[0].HasSurface ? side2.Samples[0].SurfaceNormal : null;
                Vec3? s2EndN = effC2 >= 1 && side2.Samples[^1].HasSurface ? side2.Samples[^1].SurfaceNormal : null;
                FitAndStoreRow(last, 0.0, row0AutoD3, s2StartN, s2EndN);
            }

            bool hasSurf2 = Array.Exists(side2.Samples, s => s.HasSurface);
            if (effC2 >= 1 && !isExactSide2 && hasSurf2 && dir2.Length == sampleCount)
            {
                SolveNonExactInnerRowsByColumnPrior(side2, dir2, effC2, isSide2: true);
            }
            else
            {
                double side2InnerFairing = !isExactSide2
                    ? System.Math.Max(parameters.FairingWeight, highDegFloor)
                    : parameters.FairingWeight;

                for (int j = 1; j <= effC2; j++)
                    FitAndStoreRow(last - j, side2InnerFairing);

                if (side2InnerFairing > 0.0 && effC2 >= 1 && hasSurf2)
                {
                    ReMatchSideContinuity(
                        controlPoints, side2, uDegree, uKnots,
                        isSide2: true, effC2, b11, b21, b22, b31, b32, b33,
                        normalFairingWeight: normalAutoFairing,
                        startPlaneNormal: startConnectPlane,
                        endPlaneNormal: endConnectPlane);
                }
            }
        }
    }

    private static void ComputeDifferentialSideSlice(
        EdgeSample e,
        Vec3 dir,
        int continuity,
        double chordLen,
        double shapeFactor,
        double crownTanBoost,
        double g1, double g2, double g3,
        double b11, double b21, double b22, double b32, double b33,
        out Vec3 q0, out Vec3 q1, out Vec3 q2, out Vec3 q3,
        Vec3? planarNormal = null)
    {
        q0 = e.Position;
        q1 = q0;
        q2 = q0;
        q3 = q0;

        if (continuity < 1)
            return;

        double len1 = g1 * chordLen * shapeFactor;
        q1 = q0 + dir * len1;

        if (continuity < 2 || System.Math.Abs(b22) < 1e-12)
            return;

        Vec3 liftVec = (planarNormal.HasValue &&
            EdgeAligner.TryComputePlanarLiftVector(planarNormal.Value, dir, e.SurfaceNormal, out var planarLift))
            ? planarLift
            : e.SurfaceNormal;

        double tanDist2 = g2 * chordLen * shapeFactor * (continuity >= 3 ? 1.0 : (1.0 + 0.35 * crownTanBoost));
        if (tanDist2 < len1 * 1.1) tanDist2 = len1 * 1.1;

        double svSpeed = System.Math.Abs(b11) * len1;
        double kappa = e.NormalCurvatureAlong(dir);
        double hN2 = (kappa * svSpeed * svSpeed) / b22;

        q2 = q0 + dir * tanDist2 + liftVec * hN2;

        if (continuity < 3 || System.Math.Abs(b33) < 1e-12)
            return;

        double tanDist3 = g3 * chordLen * shapeFactor;
        if (tanDist3 < tanDist2 + (tanDist2 - len1) * 0.5)
            tanDist3 = tanDist2 + (tanDist2 - len1);

        double svDotSvv = svSpeed * (b21 * len1 + b22 * tanDist2);
        double hN3 = ((e.CrossCurvatureRate * svSpeed * svSpeed * svSpeed + 3.0 * kappa * svDotSvv) - b32 * hN2) / b33;

        q3 = q0 + dir * tanDist3 + liftVec * hN3;
    }

    private static void SolveFreeControlNetRows(
        Vec3[,] controlPoints,
        bool[] fixedRows,
        double[] grevilleV,
        int vDegree,
        double[] vKnots,
        EdgeSample[] side1Samples,
        EdgeSample[] side2Samples,
        BlendParameters parameters,
        Vec3? startConnectPlane = null,
        Vec3? endConnectPlane = null)
    {
        int uCount = controlPoints.GetLength(0);
        int vCount = controlPoints.GetLength(1);

        var freeIndices = new List<int>();
        for (int j = 0; j < vCount; j++)
        {
            if (!fixedRows[j])
                freeIndices.Add(j);
        }

        if (freeIndices.Count == 0)
            return;

        // Solve all U-columns' free interior V-rows in ONE multi-RHS matrix factorization!
        SolveAllInteriorColumnsBatched(controlPoints, fixedRows, freeIndices);

        if (parameters.CrownMode == CrownMode.Off)
            return;

        // Autodesk Alias-style parallel-roof Crown formulation:
        // - All free interior CV rows receive the SAME uniform normal lift (keeping the interior crown bar
        //   strictly parallel to the chord with zero zig-zag/kink).
        // - Crown Shape (0.2..2.0, default 1.0) scales the horizontal width of the interior CV bar around its center.
        // - Crown Position (-1.0..+1.0, default 0.0) translates the entire interior CV bar horizontally within
        //   the actual free span [leftAnchor, rightAnchor] so CVs never fold past fixed G1/G2/G3 rows.
        double pos = System.Math.Clamp(parameters.CrownPosition, -1.0, 1.0);
        double crownShape = System.Math.Clamp(parameters.CrownShape, 0.20, 2.00);

        int freeStart = freeIndices[0];
        int freeEnd = freeIndices[^1];
        double gLeft = freeStart > 0 ? grevilleV[freeStart - 1] : 0.0;
        double gRight = freeEnd < vCount - 1 ? grevilleV[freeEnd + 1] : 1.0;
        double gSpan = System.Math.Max(gRight - gLeft, 1e-6);
        double gMid = 0.5 * (gLeft + gRight);

        double maxOrigHalf = 0.0;
        foreach (int j in freeIndices)
            maxOrigHalf = System.Math.Max(maxOrigHalf, System.Math.Abs(grevilleV[j] - gMid) / gSpan);

        const double maxSafeHalf = 0.44;
        const double safeBoundaryMargin = 0.04;
        double targetHalf = crownShape <= 1.0
            ? maxOrigHalf * crownShape
            : maxOrigHalf + System.Math.Max(maxSafeHalf - maxOrigHalf, 0.0) * (crownShape - 1.0);
        double widthScale = maxOrigHalf > 1e-6 ? (targetHalf / maxOrigHalf) : 1.0;

        double maxShift = System.Math.Max(0.5 - safeBoundaryMargin - targetHalf, 0.0);
        double parallelShift = pos * maxShift;

        var rowLocalDelta = new double[vCount];
        int spanApex = BSplineBasis.FindSpan(vCount, vDegree, vKnots, gMid);
        int vStride = vDegree + 1;
        Span<double> nvApex = vStride <= 32 ? stackalloc double[vStride] : new double[vStride];
        BSplineBasis.EvaluateBasisDerivativesInto(spanApex, gMid, vDegree, vKnots, 0, nvApex);
        int vStartApex = spanApex - vDegree;
        double evalApexGain = 0.0;

        foreach (int j in freeIndices)
        {
            double g = grevilleV[j];
            double rel0 = (g - gMid) / gSpan;
            double gTargetLocal = System.Math.Clamp(0.5 + parallelShift + rel0 * widthScale, safeBoundaryMargin, 1.0 - safeBoundaryMargin);
            rowLocalDelta[j] = gTargetLocal - (0.5 + rel0);

            int localJ = j - vStartApex;
            if (localJ >= 0 && localJ <= vDegree)
                evalApexGain += nvApex[localJ];
        }

        double normFactor = evalApexGain > 1e-4 ? System.Math.Clamp(1.0 / evalApexGain, 1.0, 6.0) : 1.0;

        int sampleCount = side1Samples.Length;
        int leftAnchorIdx = freeStart > 0 ? freeStart - 1 : 0;
        int rightAnchorIdx = freeEnd < vCount - 1 ? freeEnd + 1 : vCount - 1;

        // Precompute Crown directions starting from the midpoint outward so all U stations share one
        // consistent sign matching the 3D viewport Crown handle and never flip mid-surface.
        var crownDirs = new Vec3[uCount];
        int midU = uCount / 2;
        int midSIdx = System.Math.Clamp((int)System.Math.Round((uCount > 1 ? (double)midU / (uCount - 1) : 0.0) * (sampleCount - 1)), 0, sampleCount - 1);
        crownDirs[midU] = ComputeCrownDirection(
            side1Samples[midSIdx], side2Samples[midSIdx],
            controlPoints[midU, vCount - 1] - controlPoints[midU, 0]);

        for (int i = midU - 1; i >= 0; i--)
        {
            double uFrac = uCount > 1 ? (double)i / (uCount - 1) : 0.0;
            int sIdx = System.Math.Clamp((int)System.Math.Round(uFrac * (sampleCount - 1)), 0, sampleCount - 1);
            crownDirs[i] = ComputeCrownDirection(
                side1Samples[sIdx], side2Samples[sIdx],
                controlPoints[i, vCount - 1] - controlPoints[i, 0],
                crownDirs[i + 1]);
        }

        for (int i = midU + 1; i < uCount; i++)
        {
            double uFrac = uCount > 1 ? (double)i / (uCount - 1) : 0.0;
            int sIdx = System.Math.Clamp((int)System.Math.Round(uFrac * (sampleCount - 1)), 0, sampleCount - 1);
            crownDirs[i] = ComputeCrownDirection(
                side1Samples[sIdx], side2Samples[sIdx],
                controlPoints[i, vCount - 1] - controlPoints[i, 0],
                crownDirs[i - 1]);
        }

        for (int i = 0; i < uCount; i++)
        {
            Vec3 chordVec = controlPoints[i, vCount - 1] - controlPoints[i, 0];
            double chordLen = System.Math.Max(chordVec.Length, 1e-6);

            double height = ComputeCrownHeight(parameters, chordLen);
            if (System.Math.Abs(height) <= 1e-9)
                continue;

            Vec3 crownDir = crownDirs[i];
            Vec3? colPlane = i == 0 ? startConnectPlane : (i == uCount - 1 ? endConnectPlane : null);
            bool colPlaneCoplanar = colPlane.HasValue &&
                System.Math.Abs(Vec3.Dot(chordVec, colPlane.Value)) <= 0.08 * chordLen;
            if (colPlaneCoplanar)
                crownDir = crownDir.ProjectOntoPlane(colPlane!.Value).UnitizeOrDefault(crownDir);

            Vec3 uniformNormalLift = crownDir * (height * normFactor);
            Vec3 freeSpanVec = (controlPoints[i, rightAnchorIdx] - controlPoints[i, leftAnchorIdx]).ProjectOntoPlane(crownDir);
            if (colPlaneCoplanar)
                freeSpanVec = freeSpanVec.ProjectOntoPlane(colPlane!.Value);

            foreach (int j in freeIndices)
                controlPoints[i, j] += freeSpanVec * rowLocalDelta[j] + uniformNormalLift;
        }
    }

    private static double ComputeCrownHeight(BlendParameters p, double chordLen)
    {
        double sign = p.FlipCrown ? -1.0 : 1.0;
        return p.CrownMode switch
        {
            CrownMode.Proportional => sign * p.Crown * chordLen,
            CrownMode.Absolute => sign * p.Crown,
            _ => 0.0
        };
    }

    private static double ComputeNormalizedCrownRatio(BlendParameters p, double meanChord)
    {
        if (p.CrownMode == CrownMode.Off) return 0.0;
        double h = ComputeCrownHeight(p, meanChord);
        return System.Math.Clamp(h / System.Math.Max(meanChord, 1e-6), -1.0, 1.0);
    }

    /// <summary>
    /// Computes the unit positive Crown lift direction strictly perpendicular to the local blend
    /// chord-edge frame (avgEdge x chord), using parent surface normals only to orient the +/- sign
    /// when they unambiguously agree. Prevents angled/opposing parent walls (including G0 COS blends)
    /// from skewing Crown lift sideways into the blend plane.
    /// </summary>
    public static Vec3 ComputeCrownDirection(EdgeSample e1, EdgeSample e2, Vec3 chord, Vec3? previousDirection = null)
    {
        Vec3 avgEdge = e1.EdgeTangent + e2.EdgeTangent;
        if (!avgEdge.TryUnitize(out Vec3 edgeUnit))
            edgeUnit = e1.EdgeTangent.UnitizeOrDefault(e2.EdgeTangent.UnitizeOrDefault(Vec3.XAxis));

        Vec3 cross = Vec3.Cross(edgeUnit, chord);
        if (cross.TryUnitize(out Vec3 n))
        {
            if (previousDirection.HasValue)
            {
                if (Vec3.Dot(n, previousDirection.Value) < 0.0)
                    n = -n;
                return n;
            }

            if (e1.HasSurface && e2.HasSurface)
            {
                double sumDot = Vec3.Dot(e1.SurfaceNormal, n) + Vec3.Dot(e2.SurfaceNormal, n);
                if (System.Math.Abs(sumDot) > 0.15 && sumDot < 0.0)
                    n = -n;
            }
            else if (e1.HasSurface)
            {
                double d1 = Vec3.Dot(e1.SurfaceNormal, n);
                if (System.Math.Abs(d1) > 0.15 && d1 < 0.0)
                    n = -n;
            }
            else if (e2.HasSurface)
            {
                double d2 = Vec3.Dot(e2.SurfaceNormal, n);
                if (System.Math.Abs(d2) > 0.15 && d2 < 0.0)
                    n = -n;
            }

            return n;
        }

        if (e1.HasSurface && e2.HasSurface && (e1.SurfaceNormal + e2.SurfaceNormal).TryUnitize(out var avgN))
            return avgN;
        if (e1.HasSurface)
            return e1.SurfaceNormal;
        if (e2.HasSurface)
            return e2.SurfaceNormal;

        return Vec3.ZAxis;
    }

    private static double[] ComputeGrevilleAbscissae(int count, int degree, double[] knots)
    {
        var g = new double[count];
        for (int i = 0; i < count; i++)
            g[i] = ComputeSingleGreville(i, degree, knots);
        return g;
    }

    private static double ComputeSingleGreville(int index, int degree, double[] knots)
    {
        double sum = 0.0;
        for (int r = 1; r <= degree; r++)
            sum += knots[index + r];
        return sum / degree;
    }

    private static void SolveAllInteriorColumnsBatched(
        Vec3[,] controlPoints,
        bool[] isFixed,
        List<int> freeIndices)
    {
        int uCount = controlPoints.GetLength(0);
        int n = controlPoints.GetLength(1);
        int m = freeIndices.Count;
        Span<int> idxToFree = n <= 64 ? stackalloc int[n] : new int[n];
        idxToFree.Fill(-1);
        for (int k = 0; k < m; k++)
            idxToFree[freeIndices[k]] = k;

        var ata = new double[m, m];
        var atb = new double[m, 3 * uCount];

        Span<int> tIdx = stackalloc int[3];
        Span<double> tCoeff = stackalloc double[3];
        tCoeff[0] = 1.0;
        tCoeff[1] = -2.0;
        tCoeff[2] = 1.0;

        for (int j = 1; j < n - 1; j++)
        {
            tIdx[0] = j - 1;
            tIdx[1] = j;
            tIdx[2] = j + 1;

            for (int ta = 0; ta < 3; ta++)
            {
                int row = idxToFree[tIdx[ta]];
                if (row < 0) continue;
                double ca = tCoeff[ta];

                for (int tb = 0; tb < 3; tb++)
                {
                    int col = idxToFree[tIdx[tb]];
                    if (col >= 0)
                        ata[row, col] += ca * tCoeff[tb];
                }

                for (int i = 0; i < uCount; i++)
                {
                    Vec3 fixedRhs = Vec3.Zero;
                    for (int tf = 0; tf < 3; tf++)
                    {
                        int fIdx = tIdx[tf];
                        if (isFixed[fIdx])
                            fixedRhs -= controlPoints[i, fIdx] * tCoeff[tf];
                    }

                    int rhsCol = 3 * i;
                    atb[row, rhsCol + 0] += ca * fixedRhs.X;
                    atb[row, rhsCol + 1] += ca * fixedRhs.Y;
                    atb[row, rhsCol + 2] += ca * fixedRhs.Z;
                }
            }
        }

        const double firstDiffWeight = 1e-3;
        Span<int> fIdx2 = stackalloc int[2];
        Span<double> fCoeff2 = stackalloc double[2];
        fCoeff2[0] = -1.0;
        fCoeff2[1] = 1.0;

        for (int j = 0; j < n - 1; j++)
        {
            fIdx2[0] = j;
            fIdx2[1] = j + 1;

            for (int ta = 0; ta < 2; ta++)
            {
                int row = idxToFree[fIdx2[ta]];
                if (row < 0) continue;
                double ca = fCoeff2[ta];

                for (int tb = 0; tb < 2; tb++)
                {
                    int col = idxToFree[fIdx2[tb]];
                    if (col >= 0)
                        ata[row, col] += firstDiffWeight * ca * fCoeff2[tb];
                }

                for (int i = 0; i < uCount; i++)
                {
                    Vec3 fixedRhs = Vec3.Zero;
                    for (int tf = 0; tf < 2; tf++)
                    {
                        int fIdx = fIdx2[tf];
                        if (isFixed[fIdx])
                            fixedRhs -= controlPoints[i, fIdx] * fCoeff2[tf];
                    }

                    int rhsCol = 3 * i;
                    atb[row, rhsCol + 0] += firstDiffWeight * ca * fixedRhs.X;
                    atb[row, rhsCol + 1] += firstDiffWeight * ca * fixedRhs.Y;
                    atb[row, rhsCol + 2] += firstDiffWeight * ca * fixedRhs.Z;
                }
            }
        }

        var solved = DenseLinearSolver.SolveMultiRhs(ata, atb);
        for (int i = 0; i < uCount; i++)
        {
            int rhsCol = 3 * i;
            for (int k = 0; k < m; k++)
            {
                int j = freeIndices[k];
                controlPoints[i, j] = new Vec3(solved[k, rhsCol], solved[k, rhsCol + 1], solved[k, rhsCol + 2]);
            }
        }
    }

    /// <summary>
    /// Smooth quadratic Lagrange interpolation of Start (u=0), Mid (u=0.5), and End (u=1) scale multipliers.
    /// </summary>
    public static double EvalQuadraticStationScale(double u, double sStart, double sMid, double sEnd)
    {
        double t = System.Math.Clamp(u, 0.0, 1.0);
        double w0 = (1.0 - t) * (1.0 - 2.0 * t);
        double w1 = 4.0 * t * (1.0 - t);
        double w2 = t * (2.0 * t - 1.0);
        return System.Math.Clamp(w0 * sStart + w1 * sMid + w2 * sEnd, 0.10, 4.00);
    }

    /// <summary>
    /// Computes the local orthonormal frame (CrossTangent, EdgeTangent, SurfaceNormal) and continuity-lock status
    /// for control point [uIdx, vIdx], shared by both Core CV-offset application and Rhino 3D CV dragging.
    /// </summary>
    public static void GetCvLocalFrame(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BSplineSurfaceData surface,
        BlendParameters parameters,
        int uIdx,
        int vIdx,
        out Vec3 crossDir,
        out Vec3 edgeDir,
        out Vec3 normalDir,
        out bool isNormalLocked)
    {
        int uCount = surface.UCount;
        int vCount = surface.VCount;
        int lastV = vCount - 1;

        double u = ComputeSingleGreville(System.Math.Clamp(uIdx, 0, uCount - 1), surface.UDegree, surface.UKnots);

        bool s1Surf = Array.Exists(side1.Samples, s => s.HasSurface);
        bool s2Surf = Array.Exists(side2.Samples, s => s.HasSurface);
        int c1 = s1Surf ? (int)parameters.Side1Continuity : 0;
        int c2 = s2Surf ? (int)parameters.Side2Continuity : 0;

        var e1 = SampleBoundaryAtU(side1.Samples, u);
        var e2 = SampleBoundaryAtU(side2.Samples, u);

        if (vIdx <= c1 && s1Surf)
        {
            crossDir = e1.CrossTangent;
            edgeDir = e1.EdgeTangent;
            normalDir = e1.SurfaceNormal;
            isNormalLocked = !parameters.CustomFree3DCvDrag;
            return;
        }

        if (vIdx >= lastV - c2 && s2Surf)
        {
            crossDir = e2.CrossTangent;
            edgeDir = e2.EdgeTangent;
            normalDir = e2.SurfaceNormal;
            isNormalLocked = !parameters.CustomFree3DCvDrag;
            return;
        }

        // Free interior row (or curve-only boundary): build a clean orthonormal frame in 3D.
        BuildFreeInteriorFrame(e1, e2, out crossDir, out edgeDir, out normalDir);
        isNormalLocked = false;
    }

    private static void BuildFreeInteriorFrame(
        EdgeSample e1,
        EdgeSample e2,
        out Vec3 crossDir,
        out Vec3 edgeDir,
        out Vec3 normalDir)
    {
        Vec3 n1 = e1.HasSurface ? e1.SurfaceNormal : Vec3.Zero;
        Vec3 n2 = e2.HasSurface ? e2.SurfaceNormal : Vec3.Zero;
        if (e1.HasSurface && e2.HasSurface && Vec3.Dot(n1, n2) < 0.0)
            n2 = -n2;

        Vec3 fallbackN = e1.HasSurface ? n1 : (e2.HasSurface ? n2 : Vec3.ZAxis);
        Vec3 nAvg = (n1 + n2).UnitizeOrDefault(fallbackN.UnitizeOrDefault(Vec3.ZAxis));
        Vec3 chord = (e2.Position - e1.Position).ProjectOntoPlane(nAvg);
        crossDir = chord.UnitizeOrDefault(e1.CrossTangent.UnitizeOrDefault(Vec3.YAxis));
        edgeDir = Vec3.Cross(nAvg, crossDir).UnitizeOrDefault(e1.EdgeTangent.UnitizeOrDefault(Vec3.XAxis));
        normalDir = Vec3.Cross(crossDir, edgeDir).UnitizeOrDefault(nAvg);
        if (Vec3.Dot(normalDir, nAvg) < 0.0)
            normalDir = -normalDir;
    }

    /// <summary>
    /// Computes VSR / ICEM Surf style 1D CV gizmo axes for control point [uIdx, vIdx]:
    /// - vHullAxis (Red): along the V-direction control polygon line Q[i,j-1]->Q[i,j]->Q[i,j+1]
    /// - uHullAxis (Green): along the U-direction control polygon line Q[i-1,j]->Q[i,j]->Q[i+1,j]
    /// - normalAxis (Blue): surface normal (unlocked only for free interior rows or Free 3D mode)
    /// In continuity-constrained mode on boundary rows, vHullAxis and uHullAxis are projected onto the
    /// parent tangent plane so dragging stays clean and aligned with G1/G2 continuity.
    /// </summary>
    public static void GetCvHullAxes(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BSplineSurfaceData surface,
        BlendParameters parameters,
        int uIdx,
        int vIdx,
        out Vec3 vHullAxis,
        out Vec3 uHullAxis,
        out Vec3 normalAxis,
        out bool isNormalLocked)
    {
        GetCvLocalFrame(side1, side2, surface, parameters, uIdx, vIdx,
            out Vec3 crossDir, out Vec3 edgeDir, out normalAxis, out isNormalLocked);

        var cps = surface.ControlPoints;
        int uCount = surface.UCount;
        int vCount = surface.VCount;
        int lastU = uCount - 1;
        int lastV = vCount - 1;

        Vec3 rawV;
        if (vIdx == 1)
            rawV = cps[uIdx, 1] - cps[uIdx, 0];
        else if (vIdx == lastV - 1)
            rawV = cps[uIdx, lastV - 1] - cps[uIdx, lastV];
        else if (vIdx > 0 && vIdx < lastV)
            rawV = cps[uIdx, vIdx + 1] - cps[uIdx, vIdx - 1];
        else
            rawV = crossDir;

        Vec3 rawU;
        if (uCount <= 1)
            rawU = edgeDir;
        else if (uIdx == 0)
            rawU = cps[1, vIdx] - cps[0, vIdx];
        else if (uIdx == lastU)
            rawU = cps[lastU, vIdx] - cps[lastU - 1, vIdx];
        else
            rawU = cps[uIdx + 1, vIdx] - cps[uIdx - 1, vIdx];

        if (isNormalLocked)
        {
            rawV = rawV.ProjectOntoPlane(normalAxis);
            rawU = rawU.ProjectOntoPlane(normalAxis);
        }

        vHullAxis = rawV.UnitizeOrDefault(crossDir);
        uHullAxis = rawU.UnitizeOrDefault(edgeDir);

        if (!isNormalLocked)
        {
            Vec3 localN = Vec3.Cross(uHullAxis, vHullAxis);
            if (localN.TryUnitize(out var uLocalN))
            {
                if (Vec3.Dot(uLocalN, normalAxis) < 0.0)
                    uLocalN = -uLocalN;
                normalAxis = uLocalN;
            }
        }
    }

    private static EdgeSample SampleBoundaryAtU(EdgeSample[] samples, double u)
    {
        double t = System.Math.Clamp(u, 0.0, 1.0);
        int n = samples.Length;
        if (n == 1 || t <= 0.0) return samples[0];
        if (t >= 1.0) return samples[n - 1];

        double scaled = t * (n - 1);
        int idx0 = System.Math.Clamp((int)System.Math.Floor(scaled), 0, n - 2);
        int idx1 = idx0 + 1;
        double frac = scaled - idx0;

        var a = samples[idx0];
        var b = samples[idx1];

        Vec3 pos = Vec3.Lerp(a.Position, b.Position, frac);
        Vec3 norm = Vec3.Lerp(a.SurfaceNormal, b.SurfaceNormal, frac).UnitizeOrDefault(a.SurfaceNormal);
        Vec3 edge = Vec3.Lerp(a.EdgeTangent, b.EdgeTangent, frac).ProjectOntoPlane(norm).UnitizeOrDefault(a.EdgeTangent);
        Vec3 rawCross = Vec3.Lerp(a.CrossTangent, b.CrossTangent, frac).ProjectOntoPlane(norm);
        Vec3 cross = (rawCross - edge * Vec3.Dot(rawCross, edge)).UnitizeOrDefault(a.CrossTangent);

        return new EdgeSample(
            t, pos, edge, cross, norm,
            a.KappaEE + frac * (b.KappaEE - a.KappaEE),
            a.KappaEC + frac * (b.KappaEC - a.KappaEC),
            a.KappaCC + frac * (b.KappaCC - a.KappaCC),
            a.HasSurface && b.HasSurface,
            a.CrossCurvatureRate + frac * (b.CrossCurvatureRate - a.CrossCurvatureRate));
    }

    private static void ApplyCustomCvOffsets(
        Vec3[,] controlPoints,
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        IReadOnlyList<CvOffsetEntry> offsets,
        int c1,
        int c2,
        double[] grevilleU,
        double[] grevilleV,
        int uDegree,
        int uSpans,
        double[] uKnots,
        double b11,
        double b21,
        double b22,
        double b31,
        double b32,
        double b33)
    {
        int uCount = controlPoints.GetLength(0);
        int vCount = controlPoints.GetLength(1);
        int lastV = vCount - 1;
        bool free3D = parameters.CustomFree3DCvDrag;
        bool touchedSide1 = false;
        bool touchedSide2 = false;

        // Pass 1: Apply G1 boundary-row offsets first so G2/G3 normal heights can auto-relock cleanly.
        foreach (var entry in offsets)
        {
            int i = entry.UIndex;
            int j = entry.VIndex;
            if (i < 0 || i >= uCount || j <= 0 || j >= lastV)
                continue;

            bool isSide1G1 = c1 >= 1 && j == 1;
            bool isSide2G1 = c2 >= 1 && j == lastV - 1;
            if (!isSide1G1 && !isSide2G1)
                continue;

            bool isSide1 = isSide1G1;
            if (isSide1) touchedSide1 = true;
            else touchedSide2 = true;

            var e = SampleBoundaryAtU(isSide1 ? side1.Samples : side2.Samples, grevilleU[i]);
            int j0 = isSide1 ? 0 : lastV;
            int j2 = isSide1 ? 2 : lastV - 2;
            int j3 = isSide1 ? 3 : lastV - 3;
            int cSide = isSide1 ? c1 : c2;

            Vec3 baseLeg1 = controlPoints[i, j] - controlPoints[i, j0];
            double normOffset = (!free3D && e.HasSurface) ? 0.0 : entry.DeltaNormal;
            controlPoints[i, j] += e.CrossTangent * entry.DeltaCross + e.EdgeTangent * entry.DeltaEdge + e.SurfaceNormal * normOffset;

            // Continuity-constrained G1 drag: update Q2 (and Q3) normal height locally prior to global Re-Match.
            if (!free3D && e.HasSurface && cSide >= 2 && System.Math.Abs(b22) > 1e-12 && j2 > 0 && j2 < lastV)
            {
                Vec3 newLeg1 = controlPoints[i, j] - controlPoints[i, j0];
                double oldLen1 = baseLeg1.Length;
                double newLen1 = newLeg1.Length;
                if (oldLen1 > 1e-9 && newLen1 > 1e-9)
                {
                    double oldKappa = e.NormalCurvatureAlong(baseLeg1 / oldLen1);
                    double newKappa = e.NormalCurvatureAlong(newLeg1 / newLen1);
                    double oldSv = System.Math.Abs(b11) * oldLen1;
                    double newSv = System.Math.Abs(b11) * newLen1;

                    double oldHn2 = (oldKappa * oldSv * oldSv) / b22;
                    double newHn2 = (newKappa * newSv * newSv) / b22;
                    controlPoints[i, j2] += e.SurfaceNormal * (newHn2 - oldHn2);

                    if (cSide >= 3 && System.Math.Abs(b33) > 1e-12 && j3 > 0 && j3 < lastV)
                    {
                        double oldTan2 = Vec3.Dot(controlPoints[i, j2] - controlPoints[i, j0], baseLeg1 / oldLen1);
                        double newTan2 = Vec3.Dot(controlPoints[i, j2] - controlPoints[i, j0], newLeg1 / newLen1);
                        double oldHn3 = ((e.CrossCurvatureRate * oldSv * oldSv * oldSv + 3.0 * oldKappa * oldSv * (b21 * oldLen1 + b22 * oldTan2)) - b32 * oldHn2) / b33;
                        double newHn3 = ((e.CrossCurvatureRate * newSv * newSv * newSv + 3.0 * newKappa * newSv * (b21 * newLen1 + b22 * newTan2)) - b32 * newHn2) / b33;
                        controlPoints[i, j3] += e.SurfaceNormal * (newHn3 - oldHn3);
                    }
                }
            }
        }

        // Pass 2: Apply G2/G3 boundary-row offsets (tangent-plane locked unless free3D) and free interior row offsets.
        foreach (var entry in offsets)
        {
            int i = entry.UIndex;
            int j = entry.VIndex;
            if (i < 0 || i >= uCount || j <= 0 || j >= lastV)
                continue;

            bool isSide1G1 = c1 >= 1 && j == 1;
            bool isSide2G1 = c2 >= 1 && j == lastV - 1;
            if (isSide1G1 || isSide2G1)
                continue;

            var e1 = SampleBoundaryAtU(side1.Samples, grevilleU[i]);
            var e2 = SampleBoundaryAtU(side2.Samples, grevilleU[i]);

            Vec3 crossDir, edgeDir, normalDir;
            bool lockNormal;

            if (j <= c1 && e1.HasSurface)
            {
                crossDir = e1.CrossTangent;
                edgeDir = e1.EdgeTangent;
                normalDir = e1.SurfaceNormal;
                lockNormal = !free3D;
                touchedSide1 = true;
            }
            else if (j >= lastV - c2 && e2.HasSurface)
            {
                crossDir = e2.CrossTangent;
                edgeDir = e2.EdgeTangent;
                normalDir = e2.SurfaceNormal;
                lockNormal = !free3D;
                touchedSide2 = true;
            }
            else
            {
                BuildFreeInteriorFrame(e1, e2, out crossDir, out edgeDir, out normalDir);
                lockNormal = false;
            }

            double dNorm = lockNormal ? 0.0 : entry.DeltaNormal;
            controlPoints[i, j] += crossDir * entry.DeltaCross + edgeDir * entry.DeltaEdge + normalDir * dNorm;
        }

        // Pass 3 (Live Global Boundary Re-Match):
        // On curved/twisted parent surfaces where n(u) rotates along U, a single CV offset affects the entire
        // boundary via global B-Spline support. Re-projecting the boundary rows onto the parent tangent plane (G1)
        // and curvature sheet (G2/G3) preserves the user's sculpted shape while keeping global G1/G2/G3 Class-A!
        if (!free3D)
        {
            if (touchedSide1 && c1 >= 1 && Array.Exists(side1.Samples, s => s.HasSurface))
            {
                ReMatchSideContinuity(
                    controlPoints, side1, uDegree, uKnots,
                    isSide2: false, c1, b11, b21, b22, b31, b32, b33,
                    normalFairingWeight: ComputeNormalAutoFairing(uDegree, uSpans, uCount),
                    allowLowDegree3DRelaxation: uDegree <= 5);
            }

            if (touchedSide2 && c2 >= 1 && Array.Exists(side2.Samples, s => s.HasSurface))
            {
                ReMatchSideContinuity(
                    controlPoints, side2, uDegree, uKnots,
                    isSide2: true, c2, b11, b21, b22, b31, b32, b33,
                    normalFairingWeight: ComputeNormalAutoFairing(uDegree, uSpans, uCount),
                    allowLowDegree3DRelaxation: uDegree <= 5);
            }
        }
    }

    internal static void ReMatchSideContinuity(
        Vec3[,] controlPoints,
        EdgeBoundaryInput side,
        int uDegree,
        double[] uKnots,
        bool isSide2,
        int cSide,
        double b11, double b21, double b22,
        double b31, double b32, double b33,
        double normalFairingWeight = 0.0,
        bool allowLowDegree3DRelaxation = false,
        Vec3? startPlaneNormal = null,
        Vec3? endPlaneNormal = null)
    {
        int uCount = controlPoints.GetLength(0);
        int vCount = controlPoints.GetLength(1);
        int lastV = vCount - 1;
        int idx0 = isSide2 ? lastV : 0;
        int idx1 = isSide2 ? lastV - 1 : 1;
        int idx2 = isSide2 ? lastV - 2 : 2;
        int idx3 = isSide2 ? lastV - 3 : 3;

        int sampleCount = side.Samples.Length;
        var uParams = new double[sampleCount];
        for (int s = 0; s < sampleCount; s++)
            uParams[s] = side.Samples[s].NormalizedU;

        Vec3[] ExtractRow(int rowIdx)
        {
            var row = new Vec3[uCount];
            for (int i = 0; i < uCount; i++) row[i] = controlPoints[i, rowIdx];
            return row;
        }

        void StoreRow(int rowIdx, Vec3[] row)
        {
            for (int i = 0; i < uCount; i++) controlPoints[i, rowIdx] = row[i];
        }

        Vec3[] row0 = ExtractRow(idx0);

        // 1. Re-Match G1: decoupled 1D Greville-normal solve (R1(u) - R0(u)) . n(u) == 0 across all u
        //    so interior CVs never slide laterally along U!
        Vec3[] row1 = ExtractRow(idx1);
        var zeroTargetH = new double[sampleCount];
        row1 = allowLowDegree3DRelaxation
            ? ProjectRowNormalConstraint3D(row1, row0, side.Samples, zeroTargetH, uDegree, uKnots, enforceOutward: true, startPlaneNormal, endPlaneNormal)
            : ProjectRowNormalConstraint(row1, row0, side.Samples, zeroTargetH, uDegree, uKnots, enforceOutward: true, normalFairingWeight: normalFairingWeight, startPlaneNormal, endPlaneNormal);
        StoreRow(idx1, row1);

        if (cSide < 2 || System.Math.Abs(b22) < 1e-12 || idx2 <= 0 || idx2 >= lastV)
            return;

        // 2. Re-Match G2: decoupled 1D Greville-normal solve (R2(u) - R0(u)) . n(u) == hN2(u) across all u!
        Vec3[] row2 = ExtractRow(idx2);
        var hN2Samples = new double[sampleCount];
        for (int s = 0; s < sampleCount; s++)
        {
            var e = side.Samples[s];
            double u = uParams[s];
            Vec3 r0u = EvalBezierPoint(row0, uDegree, uKnots, u);
            Vec3 r1u = EvalBezierPoint(row1, uDegree, uKnots, u);
            Vec3 leg1 = r1u - r0u;
            double len1 = System.Math.Max(leg1.Length, 1e-9);
            Vec3 dir1 = leg1 / len1;
            double svSpeed = System.Math.Abs(b11) * len1;
            double kappa = e.NormalCurvatureAlong(dir1);
            hN2Samples[s] = (kappa * svSpeed * svSpeed) / b22;
        }

        row2 = allowLowDegree3DRelaxation
            ? ProjectRowNormalConstraint3D(row2, row0, side.Samples, hN2Samples, uDegree, uKnots, enforceOutward: false, startPlaneNormal, endPlaneNormal)
            : ProjectRowNormalConstraint(row2, row0, side.Samples, hN2Samples, uDegree, uKnots, enforceOutward: false, normalFairingWeight: normalFairingWeight, startPlaneNormal, endPlaneNormal);
        StoreRow(idx2, row2);

        if (cSide < 3 || System.Math.Abs(b33) < 1e-12 || idx3 <= 0 || idx3 >= lastV)
            return;

        // 3. Re-Match G3: decoupled 1D Greville-normal solve (R3(u) - R0(u)) . n(u) == hN3(u) across all u!
        Vec3[] row3 = ExtractRow(idx3);
        var hN3Samples = new double[sampleCount];
        for (int s = 0; s < sampleCount; s++)
        {
            var e = side.Samples[s];
            double u = uParams[s];
            Vec3 r0u = EvalBezierPoint(row0, uDegree, uKnots, u);
            Vec3 r1u = EvalBezierPoint(row1, uDegree, uKnots, u);
            Vec3 r2u = EvalBezierPoint(row2, uDegree, uKnots, u);

            Vec3 leg1 = r1u - r0u;
            double len1 = System.Math.Max(leg1.Length, 1e-9);
            Vec3 dir1 = leg1 / len1;
            double svSpeed = System.Math.Abs(b11) * len1;
            double kappa = e.NormalCurvatureAlong(dir1);

            Vec3 bv = leg1 * b11;
            Vec3 bvv = leg1 * b21 + (r2u - r0u) * b22;
            double svDotSvv = Vec3.Dot(bv, bvv);
            hN3Samples[s] = ((e.CrossCurvatureRate * svSpeed * svSpeed * svSpeed + 3.0 * kappa * svDotSvv) - b32 * hN2Samples[s]) / b33;
        }

        row3 = allowLowDegree3DRelaxation
            ? ProjectRowNormalConstraint3D(row3, row0, side.Samples, hN3Samples, uDegree, uKnots, enforceOutward: false, startPlaneNormal, endPlaneNormal)
            : ProjectRowNormalConstraint(row3, row0, side.Samples, hN3Samples, uDegree, uKnots, enforceOutward: false, normalFairingWeight: normalFairingWeight, startPlaneNormal, endPlaneNormal);
        StoreRow(idx3, row3);
    }

    private static Vec3 PinBoundaryRowEndpoint(Vec3 p, Vec3 p0, EdgeSample e, double hTarget, bool outward, Vec3? planeNormal)
    {
        if (!e.HasSurface)
            return p;

        Vec3 rel = p - p0;
        if (planeNormal.HasValue)
        {
            Vec3 m = planeNormal.Value;
            Vec3 dir = Vec3.Cross(m, e.SurfaceNormal);
            if (dir.TryUnitize(out dir))
            {
                if (Vec3.Dot(dir, e.CrossTangent) < 0.0)
                    dir = -dir;

                // Keep endpoint strictly inside the Connect plane when not clamped by MaxTiltRadians.
                if (Vec3.Dot(dir, e.CrossTangent) >= System.Math.Cos(75.0 * System.Math.PI / 180.0) - 1e-4 &&
                    EdgeAligner.TryComputePlanarLiftVector(m, dir, e.SurfaceNormal, out var planarLift))
                {
                    double tanAlong = Vec3.Dot(rel, dir);
                    if (outward && tanAlong < 1e-3)
                        tanAlong = 1e-3;
                    return p0 + dir * tanAlong + planarLift * hTarget;
                }
            }
        }

        Vec3 tan = rel - e.SurfaceNormal * Vec3.Dot(rel, e.SurfaceNormal);
        if (outward)
        {
            double edgeComp = Vec3.Dot(tan, e.EdgeTangent);
            double crossComp = Vec3.Dot(tan, e.CrossTangent);
            double minOutward = System.Math.Max(1e-3, System.Math.Abs(edgeComp) * 0.267949); // cot(75 deg)
            if (crossComp < minOutward)
                tan = e.EdgeTangent * edgeComp + e.CrossTangent * minOutward;
        }
        return p0 + tan + e.SurfaceNormal * hTarget;
    }

    /// <summary>
    /// Decoupled 1D Greville-normal SPD solver (matching AlignSolver.SolveConstrainedDirectionRow):
    /// moves each interior CV strictly along its local Greville unit normal n_i (P_i = P_base_i + lambda_i * n_i)
    /// to satisfy (R(u_s) - R0(u_s)) . n(u_s) == targetNormalH[s] across all boundary stations with zero lateral CV sliding,
    /// plus optional degree-adaptive D2 auto-fairing on lambda_i for high-degree (Deg >= 6) anti-oscillation.
    /// Pins Start (i=0) and End (i=uCount-1) directly to their exact normal height.
    /// </summary>
    private static Vec3[] ProjectRowNormalConstraint(
        Vec3[] rowDragged,
        Vec3[] row0,
        EdgeSample[] samples,
        double[] targetNormalH,
        int uDegree,
        double[] uKnots,
        bool enforceOutward,
        double normalFairingWeight = 0.0,
        Vec3? startPlaneNormal = null,
        Vec3? endPlaneNormal = null)
    {
        int n = rowDragged.Length;
        var res = (Vec3[])rowDragged.Clone();
        if (n < 2)
            return res;

        res[0] = PinBoundaryRowEndpoint(rowDragged[0], row0[0], samples[0], targetNormalH[0], enforceOutward, startPlaneNormal);
        res[n - 1] = PinBoundaryRowEndpoint(rowDragged[n - 1], row0[n - 1], samples[^1], targetNormalH[^1], enforceOutward, endPlaneNormal);

        int m = n - 2; // Interior free CVs: i = 1 .. n - 2
        if (m <= 0)
            return res;

        double[] grevilleU = ComputeGrevilleAbscissae(n, uDegree, uKnots);
        var grevilleNormals = new Vec3[m];
        for (int k = 0; k < m; k++)
            grevilleNormals[k] = InterpolateSampleNormal(samples, System.Math.Clamp(grevilleU[k + 1], 0.0, 1.0));

        var aMat = new double[m, m];
        var bVec = new double[m];
        Span<double> mRow = m <= 32 ? stackalloc double[m] : new double[m];
        int uStride = uDegree + 1;
        Span<double> basis = uStride <= 32 ? stackalloc double[uStride] : new double[uStride];

        for (int s = 0; s < samples.Length; s++)
        {
            var e = samples[s];
            if (!e.HasSurface)
                continue;

            double sw = (s == 0 || s == samples.Length - 1) ? 4.0 : 1.0;
            double u = e.NormalizedU;
            Vec3 norm = e.SurfaceNormal;
            Vec3 r0u = EvalBezierPoint(row0, uDegree, uKnots, u);

            int span = BSplineBasis.FindSpan(n, uDegree, uKnots, u);
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, uDegree, uKnots, 0, basis);
            int iStart = span - uDegree;

            mRow.Clear();
            Vec3 baseAtS = Vec3.Zero;
            for (int r = 0; r <= uDegree; r++)
            {
                int i = iStart + r;
                double bVal = basis[r];
                if (bVal == 0.0) continue;

                Vec3 pt = (i == 0 || i == n - 1) ? res[i] : rowDragged[i];
                baseAtS += pt * bVal;

                if (i > 0 && i < n - 1)
                {
                    int k = i - 1;
                    mRow[k] = bVal * Vec3.Dot(grevilleNormals[k], norm);
                }
            }

            double residual = (Vec3.Dot(r0u, norm) + targetNormalH[s]) - Vec3.Dot(baseAtS, norm);
            for (int p = 0; p < m; p++)
            {
                double mp = mRow[p];
                if (mp == 0.0) continue;
                double wmp = sw * mp;
                bVec[p] += wmp * residual;
                for (int q = p; q < m; q++)
                {
                    double mq = mRow[q];
                    if (mq != 0.0)
                        aMat[p, q] += wmp * mq;
                }
            }
        }

        if (normalFairingWeight > 0.0 && n >= 3)
        {
            // 2nd-difference (D2 = [1, -2, 1]) fairing on lambda (with boundary lambdas pinned at 0).
            double wf = normalFairingWeight * samples.Length;
            Span<int> idx = stackalloc int[3];
            Span<double> coeff = stackalloc double[3] { 1.0, -2.0, 1.0 };
            for (int i = 1; i <= n - 2; i++)
            {
                idx[0] = i - 1;
                idx[1] = i;
                idx[2] = i + 1;
                for (int ta = 0; ta < 3; ta++)
                {
                    int ia = idx[ta];
                    if (ia <= 0 || ia >= n - 1) continue;
                    int pa = ia - 1;
                    for (int tb = ta; tb < 3; tb++)
                    {
                        int ib = idx[tb];
                        if (ib <= 0 || ib >= n - 1) continue;
                        int pb = ib - 1;
                        if (pb >= pa)
                            aMat[pa, pb] += wf * coeff[ta] * coeff[tb];
                    }
                }
            }
        }

        double trace = 0.0;
        for (int r = 0; r < m; r++)
        {
            trace += aMat[r, r];
            for (int c = r + 1; c < m; c++)
                aMat[c, r] = aMat[r, c];
        }
        double reg = System.Math.Max(1e-12, 1e-10 * (trace / m));
        for (int r = 0; r < m; r++)
            aMat[r, r] += reg;

        double[] lambda = DenseLinearSolver.TryFactorizeCholesky(aMat, out var lower)
            ? DenseLinearSolver.SolveCholesky(lower, bVec)
            : DenseLinearSolver.Solve(aMat, bVec);

        for (int k = 0; k < m; k++)
            res[k + 1] = rowDragged[k + 1] + grevilleNormals[k] * lambda[k];

        return res;
    }

    private static Vec3[] ProjectRowNormalConstraint3D(
        Vec3[] rowDragged,
        Vec3[] row0,
        EdgeSample[] samples,
        double[] targetNormalH,
        int uDegree,
        double[] uKnots,
        bool enforceOutward,
        Vec3? startPlaneNormal = null,
        Vec3? endPlaneNormal = null)
    {
        int n = rowDragged.Length;
        var res = (Vec3[])rowDragged.Clone();
        if (n < 2)
            return res;

        res[0] = PinBoundaryRowEndpoint(rowDragged[0], row0[0], samples[0], targetNormalH[0], enforceOutward, startPlaneNormal);
        res[n - 1] = PinBoundaryRowEndpoint(rowDragged[n - 1], row0[n - 1], samples[^1], targetNormalH[^1], enforceOutward, endPlaneNormal);

        int m = n - 2;
        if (m <= 0)
            return res;

        int dim = 3 * m;
        var aMat = new double[dim, dim];
        var bVec = new double[dim];

        for (int k = 0; k < m; k++)
        {
            Vec3 p0Drag = rowDragged[k + 1];
            int idx = 3 * k;
            aMat[idx + 0, idx + 0] = 1.0;
            aMat[idx + 1, idx + 1] = 1.0;
            aMat[idx + 2, idx + 2] = 1.0;
            bVec[idx + 0] = p0Drag.X;
            bVec[idx + 1] = p0Drag.Y;
            bVec[idx + 2] = p0Drag.Z;
        }

        const double normalWeight = 10000.0;
        double sampleScale = normalWeight / System.Math.Max(samples.Length, 1);

        var rowCoeffs = new double[dim];
        int uStride = uDegree + 1;
        Span<double> basis = uStride <= 32 ? stackalloc double[uStride] : new double[uStride];

        for (int s = 0; s < samples.Length; s++)
        {
            var e = samples[s];
            if (!e.HasSurface)
                continue;

            double u = e.NormalizedU;
            Vec3 norm = e.SurfaceNormal;
            Vec3 r0u = EvalBezierPoint(row0, uDegree, uKnots, u);

            int span = BSplineBasis.FindSpan(n, uDegree, uKnots, u);
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, uDegree, uKnots, 0, basis);
            int iStart = span - uDegree;

            Array.Clear(rowCoeffs, 0, dim);
            double fixedNormalContrib = 0.0;

            for (int r = 0; r <= uDegree; r++)
            {
                int i = iStart + r;
                double bVal = basis[r];
                if (i == 0 || i == n - 1)
                {
                    fixedNormalContrib += bVal * Vec3.Dot(res[i], norm);
                }
                else
                {
                    int k = i - 1;
                    rowCoeffs[3 * k + 0] = bVal * norm.X;
                    rowCoeffs[3 * k + 1] = bVal * norm.Y;
                    rowCoeffs[3 * k + 2] = bVal * norm.Z;
                }
            }

            double rhs = Vec3.Dot(r0u, norm) + targetNormalH[s] - fixedNormalContrib;

            for (int p = 0; p < dim; p++)
            {
                double cp = rowCoeffs[p];
                if (cp == 0.0) continue;
                double wcp = sampleScale * cp;
                bVec[p] += wcp * rhs;
                for (int q = 0; q < dim; q++)
                {
                    double cq = rowCoeffs[q];
                    if (cq != 0.0)
                        aMat[p, q] += wcp * cq;
                }
            }
        }

        double[] sol = DenseLinearSolver.Solve(aMat, bVec);
        for (int k = 0; k < m; k++)
        {
            int idx = 3 * k;
            res[k + 1] = new Vec3(sol[idx], sol[idx + 1], sol[idx + 2]);
        }

        return res;
    }

    private static double ComputeRow0AutoD3Fairing(int uDegree, int uSpans, int uCount)
    {
        // Multi-span B-splines have local basis support and do not suffer global polynomial Runge oscillation;
        // applying D3 regularization on multi-span curves degrades G0 accuracy as degree increases.
        if (uSpans > 1 || uCount < 4 || uDegree <= 6)
            return 0.0;

        return uDegree switch
        {
            7 => 1e-6,
            8 => 3e-6,
            _ => 8e-6
        };
    }

    private static double ComputeNormalAutoFairing(int uDegree, int uSpans, int uCount)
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

    /// <summary>
    /// Computes an optimal shared monotone U-parameterization (Joint Hoschek parameter correction)
    /// for a pair of non-exact contact rails so varying curvature or arc-length speed does not waste
    /// polynomial degrees of freedom. Only accepts the reparameterization when it strictly lowers
    /// the worst G0 fitting error across both rails.
    /// </summary>
    private static void OptimizeJointRailParameters(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        int uDegree,
        double[] uKnots,
        double row0AutoD3,
        out EdgeBoundaryInput optSide1,
        out EdgeBoundaryInput optSide2,
        IReadOnlyList<double>? pinnedUFractions = null)
    {
        optSide1 = side1;
        optSide2 = side2;

        int n = side1.Samples.Length;
        if (n < 5)
            return;

        var pts1 = new Vec3[n];
        var pts2 = new Vec3[n];
        var baseU = new double[n];
        for (int i = 0; i < n; i++)
        {
            pts1[i] = side1.Samples[i].Position;
            pts2[i] = side2.Samples[i].Position;
            baseU[i] = side1.Samples[i].NormalizedU;
        }

        // Pin mandatory parent-seam sample positions so Joint Hoschek never slides seam geometry off its split knot.
        var isPinned = new bool[n];
        isPinned[0] = true;
        isPinned[n - 1] = true;
        bool hasInteriorPins = false;
        if (pinnedUFractions is { Count: > 0 })
        {
            for (int p = 0; p < pinnedUFractions.Count; p++)
            {
                double b = pinnedUFractions[p];
                if (!double.IsFinite(b) || b <= 1e-4 || b >= 1.0 - 1e-4)
                    continue;

                int closest = 0;
                double bestDiff = double.MaxValue;
                for (int i = 0; i < n; i++)
                {
                    double d = System.Math.Abs(baseU[i] - b);
                    if (d < bestDiff)
                    {
                        bestDiff = d;
                        closest = i;
                    }
                }

                isPinned[closest] = true;
                if (bestDiff > 1e-4)
                {
                    if (baseU[closest] < b && closest + 1 < n)
                        isPinned[closest + 1] = true;
                    else if (baseU[closest] > b && closest - 1 >= 0)
                        isPinned[closest - 1] = true;
                }
                hasInteriorPins = true;
            }
        }

        double EvaluateFitError(double[] uVec, out BSplineCurveData c1, out BSplineCurveData c2)
        {
            var cp1 = BSplineBasis.FitCurvePinnedEnds(uVec, pts1, uDegree, uKnots, 0.0, row0AutoD3);
            var cp2 = BSplineBasis.FitCurvePinnedEnds(uVec, pts2, uDegree, uKnots, 0.0, row0AutoD3);
            c1 = new BSplineCurveData { Degree = uDegree, Knots = uKnots, ControlPoints = cp1 };
            c2 = new BSplineCurveData { Degree = uDegree, Knots = uKnots, ControlPoints = cp2 };

            double maxErr = 0.0;
            for (int i = 0; i < n; i++)
            {
                BSplineBasis.EvaluateCurve(c1, uVec[i], out Vec3 q1, out _, out _, out _);
                BSplineBasis.EvaluateCurve(c2, uVec[i], out Vec3 q2, out _, out _, out _);
                double e1 = Vec3.Distance(q1, pts1[i]);
                double e2 = Vec3.Distance(q2, pts2[i]);
                if (e1 > maxErr) maxErr = e1;
                if (e2 > maxErr) maxErr = e2;
            }
            return maxErr;
        }

        double baseErr = EvaluateFitError(baseU, out _, out _);
        if (baseErr <= 1e-6)
            return;

        // Seed with combined chord-length parameterization piecewise between consecutive pinned indices.
        var workU = new double[n];
        if (!hasInteriorPins)
        {
            double totalChord = 0.0;
            for (int i = 1; i < n; i++)
            {
                totalChord += 0.5 * (Vec3.Distance(pts1[i - 1], pts1[i]) + Vec3.Distance(pts2[i - 1], pts2[i]));
                workU[i] = totalChord;
            }
            if (totalChord <= 1e-9)
                return;
            for (int i = 1; i < n - 1; i++)
                workU[i] /= totalChord;
            workU[0] = 0.0;
            workU[n - 1] = 1.0;
        }
        else
        {
            int segStart = 0;
            while (segStart < n - 1)
            {
                int segEnd = segStart + 1;
                while (segEnd < n - 1 && !isPinned[segEnd])
                    segEnd++;

                workU[segStart] = baseU[segStart];
                workU[segEnd] = baseU[segEnd];
                double segChord = 0.0;
                for (int i = segStart + 1; i <= segEnd; i++)
                {
                    segChord += 0.5 * (Vec3.Distance(pts1[i - 1], pts1[i]) + Vec3.Distance(pts2[i - 1], pts2[i]));
                    workU[i] = segChord;
                }
                double uSpan = baseU[segEnd] - baseU[segStart];
                if (segChord > 1e-9)
                {
                    for (int i = segStart + 1; i < segEnd; i++)
                        workU[i] = baseU[segStart] + (workU[i] / segChord) * uSpan;
                }
                else
                {
                    for (int i = segStart + 1; i < segEnd; i++)
                        workU[i] = baseU[i];
                }
                workU[segEnd] = baseU[segEnd];
                segStart = segEnd;
            }
        }

        double bestErr = baseErr;
        double[]? bestU = null;

        const int maxIterations = 6;
        var nextU = new double[n];
        for (int iter = 0; iter < maxIterations; iter++)
        {
            double err = EvaluateFitError(workU, out var c1, out var c2);
            if (err < bestErr * 0.995)
            {
                bestErr = err;
                bestU = (double[])workU.Clone();
                if (bestErr <= 1e-6)
                    break;
            }

            if (iter == maxIterations - 1)
                break;

            nextU[0] = baseU[0];
            nextU[n - 1] = baseU[n - 1];
            for (int i = 1; i < n - 1; i++)
            {
                if (isPinned[i])
                {
                    nextU[i] = baseU[i];
                    continue;
                }

                BSplineBasis.EvaluateCurve(c1, workU[i], out Vec3 q1, out Vec3 d1, out _, out _);
                BSplineBasis.EvaluateCurve(c2, workU[i], out Vec3 q2, out Vec3 d2, out _, out _);
                Vec3 r1 = pts1[i] - q1;
                Vec3 r2 = pts2[i] - q2;
                double den = d1.LengthSquared + d2.LengthSquared;
                double cand = workU[i];
                if (den > 1e-12)
                {
                    double du = (Vec3.Dot(r1, d1) + Vec3.Dot(r2, d2)) / den;
                    cand = workU[i] + 0.75 * du;
                }
                double lo = 0.5 * (workU[i - 1] + workU[i]);
                double hi = 0.5 * (workU[i] + workU[i + 1]);
                nextU[i] = System.Math.Clamp(cand, lo, hi);
            }

            Array.Copy(nextU, workU, n);
        }

        if (bestU is null || bestErr >= baseErr * 0.98)
            return;

        var newS1 = new EdgeSample[n];
        var newS2 = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            newS1[i] = side1.Samples[i] with { NormalizedU = bestU[i] };
            newS2[i] = side2.Samples[i] with { NormalizedU = bestU[i] };
        }

        optSide1 = new EdgeBoundaryInput
        {
            Samples = newS1,
            UntrimmedStrip = side1.UntrimmedStrip,
            ExactCurve = side1.ExactCurve,
            AdjacentStartTangent = side1.AdjacentStartTangent,
            AdjacentEndTangent = side1.AdjacentEndTangent
        };
        optSide2 = new EdgeBoundaryInput
        {
            Samples = newS2,
            UntrimmedStrip = side2.UntrimmedStrip,
            ExactCurve = side2.ExactCurve,
            AdjacentStartTangent = side2.AdjacentStartTangent,
            AdjacentEndTangent = side2.AdjacentEndTangent
        };
    }

    private static void SmoothScalarProfilePreserveEnds(double[] values, int iterations)
    {
        int n = values.Length;
        if (n < 3 || iterations <= 0)
            return;

        var buf = new double[n];
        for (int iter = 0; iter < iterations; iter++)
        {
            buf[0] = values[0];
            buf[n - 1] = values[n - 1];
            for (int i = 1; i < n - 1; i++)
                buf[i] = 0.25 * values[i - 1] + 0.50 * values[i] + 0.25 * values[i + 1];
            Array.Copy(buf, values, n);
        }
    }

    private static double InterpolateScalarTable(double[] xs, double[] ys, double x)
    {
        int n = xs.Length;
        if (n == 0) return 0.0;
        if (n == 1 || x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n - 1];

        int lo = 0, hi = n - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (xs[mid] <= x) lo = mid;
            else hi = mid;
        }

        double span = xs[hi] - xs[lo];
        double alpha = span > 1e-14 ? (x - xs[lo]) / span : 0.0;
        return ys[lo] + (ys[hi] - ys[lo]) * alpha;
    }

    private static Vec3 InterpolateUnitDirection(double[] xs, Vec3[] dirs, double x, EdgeSample[] samples)
    {
        int n = xs.Length;
        if (n == 0) return Vec3.YAxis;
        if (n == 1 || x <= xs[0]) return dirs[0].UnitizeOrDefault(samples[0].CrossTangent);
        if (x >= xs[n - 1]) return dirs[n - 1].UnitizeOrDefault(samples[^1].CrossTangent);

        int lo = 0, hi = n - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (xs[mid] <= x) lo = mid;
            else hi = mid;
        }

        double span = xs[hi] - xs[lo];
        double alpha = span > 1e-14 ? (x - xs[lo]) / span : 0.0;
        return Vec3.Lerp(dirs[lo], dirs[hi], alpha).UnitizeOrDefault(dirs[lo]);
    }

    private static Vec3 InterpolateSampleNormal(EdgeSample[] samples, double u)
    {
        int n = samples.Length;
        if (n == 0) return Vec3.ZAxis;
        if (n == 1 || u <= samples[0].NormalizedU) return samples[0].SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        if (u >= samples[n - 1].NormalizedU) return samples[n - 1].SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);

        int lo = 0, hi = n - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (samples[mid].NormalizedU <= u) lo = mid;
            else hi = mid;
        }

        double span = samples[hi].NormalizedU - samples[lo].NormalizedU;
        double alpha = span > 1e-14 ? (u - samples[lo].NormalizedU) / span : 0.0;
        return Vec3.Lerp(samples[lo].SurfaceNormal, samples[hi].SurfaceNormal, alpha)
            .UnitizeOrDefault(samples[lo].SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis));
    }

    /// <summary>
    /// Smoothly remaps manual Custom (VSR) CV offsets from an old (oldUCount x oldVCount) control net
    /// to a new (newUCount x newVCount) control net when the user changes U/V degree or spans:
    /// - Single-span degree elevation uses exact Bezier degree elevation (zero shape drift, evenly distributed CVs).
    /// - Degree reduction or multi-span changes use least-squares projection of the continuous offset field.
    /// Boundary rows (v=0 and v=last) always remain strictly zero (G0 locked).
    /// </summary>
    public static List<CvOffsetEntry> RemapCustomCvOffsets(
        IReadOnlyList<CvOffsetEntry> oldOffsets,
        int oldUCount,
        int oldVCount,
        int newUCount,
        int newVCount,
        int newUDegree,
        int newUSpans,
        int newVDegree,
        int newVSpans)
    {
        return CvOffsetRemapper.Remap(
            oldOffsets,
            oldUCount,
            oldVCount,
            newUCount,
            newVCount,
            newUDegree,
            newUSpans,
            newVDegree,
            newVSpans,
            lockedEndRows: 1);
    }

    /// <summary>
    /// Performs one Class-A-safe Laplacian relaxation pass over interior CVs to even out uneven CV spacing.
    /// Converts the relaxed positions back into local-frame `CvOffsetEntry` offsets relative to `BaseControlPoints`
    /// so the subsequent Solve automatically runs Live Global G1/G2/G3 Re-Match!
    /// </summary>
    public static List<CvOffsetEntry> SmoothCustomCvNet(
        EdgeBoundaryInput side1,
        EdgeBoundaryInput side2,
        BlendParameters parameters,
        BlendSolveResult currentResult,
        double relaxFactor = 0.45)
    {
        var surf = currentResult.Surface;
        var cps = surf.ControlPoints;
        var baseCps = currentResult.BaseControlPoints ?? cps;
        int uCount = surf.UCount;
        int vCount = surf.VCount;
        int lastU = uCount - 1;
        int lastV = vCount - 1;

        // Smooth the manual displacement field (cps - baseCps) rather than raw 3D coordinates
        // so natural arch curvature, Form Factor hull ratios, and Crown height remain 100% intact!
        var deltaField = new Vec3[uCount, vCount];
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
                deltaField[i, j] = cps[i, j] - baseCps[i, j];
        }

        var relaxed = new Vec3[uCount, vCount];
        double alpha = System.Math.Clamp(relaxFactor, 0.05, 0.90);

        for (int i = 0; i < uCount; i++)
        {
            for (int j = 1; j < lastV; j++)
            {
                Vec3 vAvg = (deltaField[i, j - 1] + deltaField[i, j + 1]) * 0.5;
                Vec3 targetDelta;
                if (i > 0 && i < lastU)
                {
                    Vec3 uAvg = (deltaField[i - 1, j] + deltaField[i + 1, j]) * 0.5;
                    targetDelta = (uAvg + vAvg) * 0.5;
                }
                else
                {
                    // Start/End edges relax strictly along their V-hull chain.
                    targetDelta = vAvg;
                }

                Vec3 smoothedDelta = deltaField[i, j] + (targetDelta - deltaField[i, j]) * alpha;
                relaxed[i, j] = baseCps[i, j] + smoothedDelta;
            }
        }

        var offsets = new List<CvOffsetEntry>();
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 1; j < lastV; j++)
            {
                GetCvLocalFrame(side1, side2, surf, parameters, i, j,
                    out Vec3 crossDir, out Vec3 edgeDir, out Vec3 normalDir, out bool normalLocked);

                Vec3 delta = relaxed[i, j] - baseCps[i, j];
                double dCross = Vec3.Dot(delta, crossDir);
                double dEdge = Vec3.Dot(delta, edgeDir);
                double dNorm = normalLocked ? 0.0 : Vec3.Dot(delta, normalDir);

                if (dCross * dCross + dEdge * dEdge + dNorm * dNorm > 1e-12)
                    offsets.Add(new CvOffsetEntry(i, j, dCross, dEdge, dNorm));
            }
        }

        return offsets;
    }
}
