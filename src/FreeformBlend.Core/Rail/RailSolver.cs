using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Rail;

/// <summary>
/// Two-stage Alias-style Rail surface solver (Phase 1: 1/2 Gen x 1/2 Rail).
/// Stage A (<see cref="RailSweepBuilder"/>) constructs a pure non-rational kinematic sweep prior net S0(u, v).
/// Stage B refines free CVs via a coupled SPD + Damped Gauss-Newton formulation matching per-boundary
/// Free/G0/G1/G2 continuity, Collinear hull alignment, Rebuild smoothing, Thin-Plate Fairing,
/// Explicit Control, and Auto iterative single-knot refinement (MaxNewSpans + InsertAtMidpoint).
///
/// Canonical surface boundary mapping:
///   Slot 0 = Gen 1  -> West  (u = 0, v: 0 -> 1)
///   Slot 1 = Gen 2  -> East  (u = 1, v: 0 -> 1) [active when GenerationCount == 2]
///   Slot 2 = Rail 1 -> South (v = 0, u: 0 -> 1) [boundary-locked when MonoGen1AttachV <= 0.02 or Bi-Rail]
///   Slot 3 = Rail 2 -> North (v = 1, u: 0 -> 1) [active when RailCount == 2]
/// </summary>
public static class RailSolver
{
    public const int MaxExplicitSpans = 32;
    public const int MaxAutoNewSpansLimit = 20;
    private const int MaxAutoInitialSpans = 12;
    private const int MaxAutoTotalCvs = 121;
    private const int MaxGaussNewtonIterations = 8;
    private const int MaxAutoProbeGaussNewtonIterations = 5;

    private const double FlatCurvatureAbsoluteTolerance = 1.0e-5;
    private const double BoundaryAttachThreshold = 0.02;

    // Coupled optimization weights (aligned with SquareSolver stability ratios).
    private const double WeightG1 = 4.0e4;
    private const double WeightG2 = 3.0e4;
    private const double WeightInteriorGenG0 = 6.0e3;
    private const double WeightCollinearLateral = 120.0;
    private const double WeightCollinearLongitudinal = 30.0;
    private const double WeightInwardAnchor = 25.0;
    private const double WeightTangentLateral = 6.0;
    private const double WeightRelativeBend = 4.0;
    private const double WeightSweepAnchor = 0.65;
    private const double WeightSweepAnchorFreeOpposing = 0.06;
    private const double WeightTwistRatio = 0.5;
    private const double WeightAntiRungeD3 = 1.5;
    private const double GaussNewtonDamping = 0.55;

    private static readonly SurfaceBoundarySide[] SlotSides =
    [
        SurfaceBoundarySide.WestUMin,  // Slot 0: Gen 1  (u = 0)
        SurfaceBoundarySide.EastUMax,  // Slot 1: Gen 2  (u = 1)
        SurfaceBoundarySide.SouthVMin, // Slot 2: Rail 1 (v = 0)
        SurfaceBoundarySide.NorthVMax  // Slot 3: Rail 2 (v = 1)
    ];

    /// <summary>
    /// Remaps a Bi-Rail boundary's sample <see cref="EdgeSample.NormalizedU"/> values through the inverse
    /// of a strictly-monotone Fritsch-Carlson PCHIP map <c>canonicalU -> railU</c>.
    /// </summary>
    public static EdgeBoundaryInput SynchronizeBiRailEdgeSamples(
        EdgeBoundaryInput railEdge,
        IReadOnlyList<double> canonicalU,
        IReadOnlyList<double> railU) =>
        RailSweepBuilder.SynchronizeBiRailEdgeSamples(railEdge, canonicalU, railU);

    /// <summary>
    /// Transports a 1-Gen Mono-Rail generation curve along the full rail from <paramref name="fromU"/> to
    /// <paramref name="toU"/> using RMF (Natural) or translation (Parallel).
    /// </summary>
    public static EdgeBoundaryInput TransportMonoGenAlongRail(
        EdgeBoundaryInput gen1,
        EdgeBoundaryInput fullRail1,
        double fromU,
        double toU,
        MonoRailSweepMode mode,
        ref Vec3 pivot) =>
        RailSweepBuilder.TransportMonoGenAlongRail(gen1, fullRail1, fromU, toU, mode, ref pivot);

    /// <summary>
    /// Solves a pure non-rational Alias-style Rail surface for 1/2/2+ Generation curves and 1/2 Rail curves.
    /// </summary>
    public static RailSolveResult Solve(
        RailBoundaryInput input,
        RailParameters parameters,
        double positionTolerance = 0.001)
    {
        if (input == null)
            return Fail("Rail boundary input cannot be null.");
        if (parameters == null)
            return Fail("Rail parameters cannot be null.");
        if (input.Gen1 == null || input.Gen1.Samples == null || input.Gen1.Samples.Length < 2)
            return Fail("Gen 1 must contain at least 2 samples.");
        if (input.Rail1 == null || input.Rail1.Samples == null || input.Rail1.Samples.Length < 2)
            return Fail("Rail 1 must contain at least 2 samples.");
        if (parameters.HasGen2 && (input.Gen2 == null || input.Gen2.Samples == null || input.Gen2.Samples.Length < 2))
            return Fail("Gen 2 is required when Generation Curves is set to 2 or more.");
        if (parameters.HasRail2 && (input.Rail2 == null || input.Rail2.Samples == null || input.Rail2.Samples.Length < 2))
            return Fail("Rail 2 is required when Rail Curves is set to 2.");

        int intCount = input.InteriorGens?.Count ?? 0;
        if (parameters.HasMultiGen && intCount == 0)
            return Fail("At least one interior generation curve is required in 2+ multi-gen mode.");
        if (intCount > 0)
        {
            if (input.InteriorGenU == null || input.InteriorGenU.Count != intCount)
                return Fail("InteriorGenU must have the same count as InteriorGens.");

            double prevU = 0.0;
            for (int m = 0; m < intCount; m++)
            {
                var ig = input.InteriorGens![m];
                if (ig == null || ig.Samples == null || ig.Samples.Length < 2)
                    return Fail($"Interior generation curve {m + 1} must contain at least 2 samples.");

                double um = input.InteriorGenU[m];
                if (!double.IsFinite(um) || um <= 0.001 || um >= 0.999 || um <= prevU + 1e-4)
                    return Fail("Interior generation curve U parameters must be strictly increasing in (0, 1).");
                prevU = um;
            }

            // Ensure GenerationCount reflects actual interior gen count when called directly from tests/services.
            if (parameters.EffectiveGenerationCount < intCount + 2)
                parameters = parameters with { GenerationCount = intCount + 2 };

            // Synchronize skewed Bi-Rail rail samples to canonical U if physical rail fractions are provided.
            if (parameters.IsBiRail && input.Rail2 != null)
            {
                bool syncR1 = input.InteriorGenRail1U != null && input.InteriorGenRail1U.Count == intCount;
                bool syncR2 = input.InteriorGenRail2U != null && input.InteriorGenRail2U.Count == intCount;
                if (syncR1 || syncR2)
                {
                    var canonU = new double[intCount + 2];
                    canonU[0] = 0.0;
                    canonU[^1] = 1.0;
                    for (int m = 0; m < intCount; m++)
                        canonU[m + 1] = input.InteriorGenU[m];

                    EdgeBoundaryInput r1Synced = input.Rail1;
                    if (syncR1)
                    {
                        var r1U = new double[intCount + 2];
                        r1U[0] = 0.0;
                        r1U[^1] = 1.0;
                        for (int m = 0; m < intCount; m++)
                            r1U[m + 1] = input.InteriorGenRail1U![m];
                        r1Synced = RailSweepBuilder.SynchronizeBiRailEdgeSamples(input.Rail1, canonU, r1U);
                    }

                    EdgeBoundaryInput r2Synced = input.Rail2;
                    if (syncR2)
                    {
                        var r2U = new double[intCount + 2];
                        r2U[0] = 0.0;
                        r2U[^1] = 1.0;
                        for (int m = 0; m < intCount; m++)
                            r2U[m + 1] = input.InteriorGenRail2U![m];
                        r2Synced = RailSweepBuilder.SynchronizeBiRailEdgeSamples(input.Rail2, canonU, r2U);
                    }

                    input = new RailBoundaryInput
                    {
                        Gen1 = input.Gen1,
                        Gen2 = input.Gen2,
                        Rail1 = r1Synced,
                        Rail2 = r2Synced,
                        MonoGen1AttachV = input.MonoGen1AttachV,
                        MonoRail1AttachU = input.MonoRail1AttachU,
                        MonoGen2AttachV = input.MonoGen2AttachV,
                        InteriorGens = input.InteriorGens ?? Array.Empty<EdgeBoundaryInput>(),
                        InteriorGenU = input.InteriorGenU ?? Array.Empty<double>(),
                        InteriorGenMonoAttachV = input.InteriorGenMonoAttachV ?? Array.Empty<double>(),
                        InteriorGenRail1U = input.InteriorGenRail1U ?? Array.Empty<double>(),
                        InteriorGenRail2U = input.InteriorGenRail2U ?? Array.Empty<double>()
                    };
                }
            }
        }

        var slots = new EdgeBoundaryInput?[] { input.Gen1, input.Gen2, input.Rail1, input.Rail2 };
        var isActive = new bool[4];
        var hasSurface = new bool[4];
        var effCont = new RailEdgeContinuity[4];
        var warnings = new List<string>();

        // Determine if Rail 1 sits on the v = 0 boundary (true for Bi-Rail and edge-attached Mono-Rail).
        bool interiorAttachOnV0 = true;
        for (int m = 0; m < intCount; m++)
        {
            double mv = m < input.InteriorGenMonoAttachV.Count ? input.InteriorGenMonoAttachV[m] : 0.0;
            if (System.Math.Abs(mv) > BoundaryAttachThreshold)
            {
                interiorAttachOnV0 = false;
                break;
            }
        }
        bool rail1OnV0 = parameters.IsBiRail
            || (System.Math.Abs(input.MonoGen1AttachV) <= BoundaryAttachThreshold
                && (!parameters.HasGen2 || System.Math.Abs(input.MonoGen2AttachV) <= BoundaryAttachThreshold)
                && interiorAttachOnV0);

        // When Mono-Rail uses FixedCurve = Gen and curves are separated, Rail 1 is shifted in space so
        // its original curve position/support surface no longer lies at the original coordinates.
        bool monoRailShifted = parameters.IsMonoRail
            && parameters.FixedCurve == RailFixedCurve.Gen
            && EstimateMonoAttachGap(input) > System.Math.Max(positionTolerance * 2.0, 1e-4);

        bool monoGenShifted = parameters.IsMonoRail
            && parameters.FixedCurve == RailFixedCurve.Rail
            && EstimateMonoAttachGap(input) > System.Math.Max(positionTolerance * 2.0, 1e-4);

        // If 1-Gen Mono-Rail attaches at an interior u > 0.02 on Rail 1, Gen 1 is not at u = 0.
        bool gen1OnU0 = parameters.HasGen2 || parameters.IsBiRail || System.Math.Abs(input.MonoRail1AttachU) <= BoundaryAttachThreshold;

        for (int s = 0; s < 4; s++)
        {
            isActive[s] = parameters.IsBoundaryActive(s) && slots[s] != null;
            hasSurface[s] = isActive[s] && Array.Exists(slots[s]!.Samples, pt => pt.HasSurface);

            bool canEnforceBoundary = s switch
            {
                0 => gen1OnU0 && !monoGenShifted && !input.Gen1DetachedByRange,
                1 => isActive[1] && !monoGenShifted,
                2 => rail1OnV0 && !monoRailShifted && !input.Rail1DetachedByRange,
                3 => isActive[3],
                _ => false
            };

            if (!canEnforceBoundary)
            {
                effCont[s] = RailEdgeContinuity.Free;
            }
            else
            {
                effCont[s] = RailParameters.ResolveEffectiveContinuity(
                    parameters.GetBoundary(s).Continuity,
                    isActive[s],
                    hasSurface[s]);
            }
        }

        int minUDeg = parameters.MinimumUDegree(
            effCont[0] != RailEdgeContinuity.Free && hasSurface[0],
            effCont[1] != RailEdgeContinuity.Free && hasSurface[1]);
        int minVDeg = parameters.MinimumVDegree(
            effCont[2] != RailEdgeContinuity.Free && hasSurface[2],
            effCont[3] != RailEdgeContinuity.Free && hasSurface[3]);

        // For 1-Gen Mono-Rail with non-zero Rotate Xform, use at least cubic U degree so twist is smooth.
        if (parameters.IsMonoRail && !parameters.HasGen2 && System.Math.Abs(parameters.RotateXformDeg) > 1e-3)
            minUDeg = System.Math.Max(minUDeg, 3);

        // Ensure Gen. Blend Value uses at least cubic U degree so skewed cubic blend weights fit with zero overshoot.
        if (parameters.HasGen2 && System.Math.Abs(parameters.GenBlendValue - 0.5) > 1e-6)
            minUDeg = System.Math.Max(minUDeg, 3);

        bool alignMonoToRailSurface = parameters.IsMonoRail
            && parameters.MonoSweepMode == MonoRailSweepMode.Natural
            && effCont[2] >= RailEdgeContinuity.G1
            && hasSurface[2];

        if (parameters.ExplicitControl)
        {
            int uSpans = System.Math.Clamp(parameters.USpans, 1, MaxExplicitSpans);
            int vSpans = System.Math.Clamp(parameters.VSpans, 1, MaxExplicitSpans);
            int reqUDeg = System.Math.Clamp(parameters.UDegree, 1, 9);
            int reqVDeg = System.Math.Clamp(parameters.VDegree, 1, 9);

            int uDeg = System.Math.Max(reqUDeg, minUDeg);
            int vDeg = System.Math.Max(reqVDeg, minVDeg);

            if (uDeg > reqUDeg)
                warnings.Add($"U degree raised from {reqUDeg} to {uDeg} to satisfy Gen boundary continuity requirements.");
            if (vDeg > reqVDeg)
                warnings.Add($"V degree raised from {reqVDeg} to {vDeg} to satisfy Rail boundary continuity requirements.");

            return SolveFixedKnots(
                input, slots, effCont, parameters,
                uDeg, BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans),
                vDeg, BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans),
                alignMonoToRailSurface, monoGenShifted, positionTolerance, sweepCache: null,
                maxGnIter: MaxGaussNewtonIterations,
                warnings);
        }

        return SolveAutoRefined(
            input, slots, effCont, parameters, minUDeg, minVDeg, positionTolerance, alignMonoToRailSurface, monoGenShifted, warnings);
    }

    private static RailSolveResult SolveAutoRefined(
        RailBoundaryInput input,
        EdgeBoundaryInput?[] slots,
        RailEdgeContinuity[] effCont,
        RailParameters parameters,
        int minUDeg,
        int minVDeg,
        double positionTolerance,
        bool alignMonoToRailSurface,
        bool monoGenShifted,
        List<string> warnings)
    {
        bool uRebuilt = (effCont[2] != RailEdgeContinuity.Free && parameters.Rail1.Rebuild)
                     || (effCont[3] != RailEdgeContinuity.Free && parameters.Rail2.Rebuild);
        bool vRebuilt = (effCont[0] != RailEdgeContinuity.Free && parameters.Gen1.Rebuild)
                     || (effCont[1] != RailEdgeContinuity.Free && parameters.Gen2.Rebuild);

        int intCount = input.InteriorGens?.Count ?? 0;
        if (intCount > 0)
            minUDeg = System.Math.Max(minUDeg, intCount >= 2 ? 3 : 2);

        // U runs along Rails (slots 2 & 3); V runs along Gens (slots 0 & 1 + interior gens).
        InferAxisStructure(
            slots[2], effCont[2], parameters.Rail1.Rebuild,
            slots[3], effCont[3], parameters.Rail2.Rebuild,
            minUDeg, uRebuilt, out int baseUDeg, out int baseUSpans);

        InferAxisStructure(
            slots[0], effCont[0], parameters.Gen1.Rebuild,
            slots[1], effCont[1], parameters.Gen2.Rebuild,
            minVDeg, vRebuilt, out int baseVDeg, out int baseVSpans);

        if (intCount > 0)
        {
            if (!parameters.RebuildInteriorGens)
            {
                for (int m = 0; m < intCount; m++)
                {
                    var ig = input.InteriorGens![m];
                    if (ig.ExactCurve != null)
                    {
                        baseVDeg = System.Math.Clamp(System.Math.Max(baseVDeg, ig.ExactCurve.Degree), 1, 9);
                        if (!vRebuilt)
                            baseVSpans = System.Math.Clamp(System.Math.Max(baseVSpans, ig.ExactCurve.Spans), 1, MaxAutoInitialSpans);
                    }
                }
            }

            int minAutoUCvs = RequiredRowsForSlot(effCont[0]) + RequiredRowsForSlot(effCont[1]) + intCount;
            baseUSpans = System.Math.Clamp(System.Math.Max(baseUSpans, System.Math.Max(1, minAutoUCvs - baseUDeg)), 1, MaxAutoInitialSpans);

            // When both rails enforce G1/G2 with interior sections, reserve at least one free interior V row.
            if (effCont[2] >= RailEdgeContinuity.G1 && effCont[3] >= RailEdgeContinuity.G1)
            {
                int minAutoVCvs = RequiredRowsForSlot(effCont[2]) + RequiredRowsForSlot(effCont[3]) + 1;
                baseVSpans = System.Math.Clamp(System.Math.Max(baseVSpans, System.Math.Max(1, minAutoVCvs - baseVDeg)), 1, MaxAutoInitialSpans);
            }
        }

        int effectiveMaxAutoCvs = intCount > 0
            ? System.Math.Max(MaxAutoTotalCvs, (RequiredRowsForSlot(effCont[0]) + RequiredRowsForSlot(effCont[1]) + intCount + 4) * 9)
            : MaxAutoTotalCvs;

        double[] curUKnots = BSplineBasis.CreateClampedUniformKnots(baseUDeg, baseUSpans);
        double[] curVKnots = BSplineBasis.CreateClampedUniformKnots(baseVDeg, baseVSpans);

        // Build the dense kinematic sweep grid once and share it across all Auto refinement iterations.
        var sweepCache = RailSweepBuilder.BuildSweepGrid(input, parameters, alignMonoToRailSurface, gridU: 49, gridV: 49);

        var best = SolveFixedKnots(
            input, slots, effCont, parameters, baseUDeg, curUKnots, baseVDeg, curVKnots,
            alignMonoToRailSurface, monoGenShifted, positionTolerance, sweepCache, maxGnIter: MaxAutoProbeGaussNewtonIterations, warnings);
        if (!best.Success || best.Surface == null)
            return best;

        // Capture a bounding envelope from the kinematic sweep grid so ill-conditioned knot insertions never explode CVs.
        ComputeGridBounds(sweepCache.GridPts, out Vec3 envMin, out Vec3 envMax, out double envDiag);
        double envMargin = System.Math.Max(envDiag * 3.0, 1.0);

        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        double bestScore = ComputeWorstToleranceScore(best, effCont, g0Tol, out bool uNeedsRefine, out bool vNeedsRefine);
        if (bestScore <= 1.0)
            return best;

        int maxNew = System.Math.Clamp(parameters.MaxNewSpans, 0, MaxAutoNewSpansLimit);
        int uInserted = 0;
        int vInserted = 0;
        int stagnantCount = 0;
        var curResult = best;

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

            if (nextNU * nextNV > effectiveMaxAutoCvs)
            {
                if (canInsertU && canInsertV)
                {
                    double uWorst = System.Math.Max(
                        SlotToleranceRatio(curResult.Rail1Metrics, effCont[2], g0Tol),
                        SlotToleranceRatio(curResult.Rail2Metrics, effCont[3], g0Tol));
                    double vWorst = System.Math.Max(
                        SlotToleranceRatio(curResult.Gen1Metrics, effCont[0], g0Tol),
                        SlotToleranceRatio(curResult.Gen2Metrics, effCont[1], g0Tol));

                    if (uWorst >= vWorst && (curNU + 1) * curNV <= effectiveMaxAutoCvs)
                        canInsertV = false;
                    else if ((curNV + 1) * curNU <= effectiveMaxAutoCvs)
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

            double worstIntRatio = 0.0;
            double worstIntU = 0.5;
            double worstIntV = 0.5;
            if (intCount > 0)
            {
                FindWorstInteriorGenError(
                    curResult.Surface!, input, parameters, monoGenShifted, positionTolerance, g0Tol,
                    out worstIntRatio, out worstIntU, out worstIntV);
            }

            if (canInsertU)
            {
                double tWorstU = FindWorstAxisParameter(
                    curResult.Surface!,
                    slots[2], SlotSides[2], effCont[2],
                    slots[3], SlotSides[3], effCont[3],
                    g0Tol, out double bestURatio);
                if (worstIntRatio > bestURatio)
                {
                    bestURatio = worstIntRatio;
                    tWorstU = worstIntU;
                }
                double r0Cross = SlotCrossToleranceRatio(curResult.Gen1Metrics, effCont[0]);
                double r1Cross = SlotCrossToleranceRatio(curResult.Gen2Metrics, effCont[1]);
                if (r0Cross > bestURatio)
                {
                    bestURatio = r0Cross;
                    tWorstU = 0.05;
                }
                if (r1Cross > bestURatio)
                    tWorstU = 0.95;

                double tInsU = ComputeInsertionKnot(curUKnots, baseUDeg, tWorstU, parameters.InsertAtMidpoint);
                nextUKnots = InsertSimpleKnot(curUKnots, tInsU);
                nextUInserted++;
            }

            if (canInsertV)
            {
                double tWorstV = FindWorstAxisParameter(
                    curResult.Surface!,
                    slots[0], SlotSides[0], effCont[0],
                    slots[1], SlotSides[1], effCont[1],
                    g0Tol, out double bestVRatio);
                if (worstIntRatio > bestVRatio)
                {
                    bestVRatio = worstIntRatio;
                    tWorstV = worstIntV;
                }
                double r2Cross = SlotCrossToleranceRatio(curResult.Rail1Metrics, effCont[2]);
                double r3Cross = SlotCrossToleranceRatio(curResult.Rail2Metrics, effCont[3]);
                if (r2Cross > bestVRatio)
                {
                    bestVRatio = r2Cross;
                    tWorstV = 0.05;
                }
                if (r3Cross > bestVRatio)
                    tWorstV = 0.95;

                double tInsV = ComputeInsertionKnot(curVKnots, baseVDeg, tWorstV, parameters.InsertAtMidpoint);
                nextVKnots = InsertSimpleKnot(curVKnots, tInsV);
                nextVInserted++;
            }

            var cand = SolveFixedKnots(
                input, slots, effCont, parameters, baseUDeg, nextUKnots, baseVDeg, nextVKnots,
                alignMonoToRailSurface, monoGenShifted, positionTolerance, sweepCache, maxGnIter: MaxAutoProbeGaussNewtonIterations, warnings);
            if (!cand.Success || cand.Surface == null || !IsControlNetBounded(cand.Surface, envMin, envMax, envMargin))
                break;

            double candScore = ComputeWorstToleranceScore(cand, effCont, g0Tol, out bool nextUNeeds, out bool nextVNeeds);

            curResult = cand;
            curUKnots = nextUKnots;
            curVKnots = nextVKnots;
            uInserted = nextUInserted;
            vInserted = nextVInserted;
            uNeedsRefine = nextUNeeds;
            vNeedsRefine = nextVNeeds;

            if (candScore < bestScore * 0.985)
            {
                best = cand;
                bestScore = candScore;
                stagnantCount = 0;
            }
            else
            {
                if (candScore < bestScore)
                {
                    best = cand;
                    bestScore = candScore;
                }
                stagnantCount++;
                if (stagnantCount >= 2)
                    break;
            }

            if (candScore <= 1.0)
                return cand;
        }

        if (bestScore > 1.0 && ((uNeedsRefine && uInserted >= maxNew) || (vNeedsRefine && vInserted >= maxNew)))
        {
            var finalWarnings = new List<string>(best.Warnings.Count + 1);
            finalWarnings.AddRange(best.Warnings);
            finalWarnings.Add($"Continuity tolerance not met within Max. New Spans ({maxNew}).");
            return new RailSolveResult
            {
                Success = best.Success,
                ErrorMessage = best.ErrorMessage,
                Surface = best.Surface,
                EffectiveUDegree = best.EffectiveUDegree,
                EffectiveUSpans = best.EffectiveUSpans,
                EffectiveVDegree = best.EffectiveVDegree,
                EffectiveVSpans = best.EffectiveVSpans,
                Gen1Metrics = best.Gen1Metrics,
                Gen2Metrics = best.Gen2Metrics,
                Rail1Metrics = best.Rail1Metrics,
                Rail2Metrics = best.Rail2Metrics,
                EffectiveContinuities = (RailEdgeContinuity[])effCont.Clone(),
                MaxInteriorGenError = best.MaxInteriorGenError,
                InteriorGenErrors = best.InteriorGenErrors,
                Warnings = finalWarnings.ToArray()
            };
        }

        return best;
    }

    private static RailSolveResult SolveFixedKnots(
        RailBoundaryInput input,
        EdgeBoundaryInput?[] slots,
        RailEdgeContinuity[] effCont,
        RailParameters parameters,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots,
        bool alignMonoToRailSurface,
        bool monoGenShifted,
        double positionTolerance,
        RailSweepBuilder.SweepGridCache? sweepCache,
        int maxGnIter,
        List<string> warnings)
    {
        int nU = uKnots.Length - uDeg - 1;
        int nV = vKnots.Length - vDeg - 1;
        int uSpans = nU - uDeg;
        int vSpans = nV - vDeg;

        // Stage A: Construct kinematic sweep prior control net S0(u, v) using shared sweep grid cache when available.
        Vec3[,] priorCps = sweepCache is not null
            ? RailSweepBuilder.FitGridToControlNet(sweepCache.GridPts, sweepCache.UGrid, sweepCache.VGrid, uDeg, uKnots, vDeg, vKnots)
            : RailSweepBuilder.BuildSweepPriorNet(input, parameters, uDeg, uKnots, vDeg, vKnots, alignMonoToRailSurface);
        var cps = (Vec3[,])priorCps.Clone();
        var locked = new bool[nU, nV];

        // Lock exact boundary CVs for each active non-Free boundary slot.
        bool lockGen1 = effCont[0] != RailEdgeContinuity.Free && slots[0] != null;
        bool lockGen2 = effCont[1] != RailEdgeContinuity.Free && slots[1] != null;
        bool lockRail1 = effCont[2] != RailEdgeContinuity.Free && slots[2] != null;
        bool lockRail2 = effCont[3] != RailEdgeContinuity.Free && slots[3] != null;

        // Compute stitched corners from active boundaries (falling back to priorCps where a boundary is Free).
        Vec3 c00 = ComputeCornerPoint(lockGen1 ? slots[0]!.Samples[0].Position : null, lockRail1 ? slots[2]!.Samples[0].Position : null, priorCps[0, 0]);
        Vec3 c10 = ComputeCornerPoint(lockGen2 ? slots[1]!.Samples[0].Position : null, lockRail1 ? slots[2]!.Samples[^1].Position : null, priorCps[nU - 1, 0]);
        Vec3 c01 = ComputeCornerPoint(lockGen1 ? slots[0]!.Samples[^1].Position : null, lockRail2 ? slots[3]!.Samples[0].Position : null, priorCps[0, nV - 1]);
        Vec3 c11 = ComputeCornerPoint(lockGen2 ? slots[1]!.Samples[^1].Position : null, lockRail2 ? slots[3]!.Samples[^1].Position : null, priorCps[nU - 1, nV - 1]);

        if (lockGen1)
        {
            Vec3[] gen1Cvs = FitBoundaryCvs(slots[0]!, c00, c01, vDeg, vKnots, parameters.Gen1.Rebuild);
            for (int j = 0; j < nV; j++)
            {
                cps[0, j] = gen1Cvs[j];
                locked[0, j] = true;
            }
        }

        if (lockGen2)
        {
            Vec3[] gen2Cvs = FitBoundaryCvs(slots[1]!, c10, c11, vDeg, vKnots, parameters.Gen2.Rebuild);
            for (int j = 0; j < nV; j++)
            {
                cps[nU - 1, j] = gen2Cvs[j];
                locked[nU - 1, j] = true;
            }
        }

        if (lockRail1)
        {
            Vec3[] rail1Cvs = FitBoundaryCvs(slots[2]!, c00, c10, uDeg, uKnots, parameters.Rail1.Rebuild);
            for (int i = 0; i < nU; i++)
            {
                cps[i, 0] = rail1Cvs[i];
                locked[i, 0] = true;
            }
        }

        if (lockRail2)
        {
            Vec3[] rail2Cvs = FitBoundaryCvs(slots[3]!, c01, c11, uDeg, uKnots, parameters.Rail2.Rebuild);
            for (int i = 0; i < nU; i++)
            {
                cps[i, nV - 1] = rail2Cvs[i];
                locked[i, nV - 1] = true;
            }
        }

        // Smoothly propagate boundary deltas into priorCps so regularization never pulls interior CVs back toward an un-stitched edge.
        PropagateBoundaryDeltasToPrior(priorCps, cps, lockGen1, lockGen2, lockRail1, lockRail2, uKnots, uDeg, vKnots, vDeg);

        // Stage B: Coupled SPD + Damped Gauss-Newton optimization for G1/G2/Collinear/Fairing.
        bool anyHigherContinuity = effCont[0] >= RailEdgeContinuity.G1
                                || effCont[1] >= RailEdgeContinuity.G1
                                || effCont[2] >= RailEdgeContinuity.G1
                                || effCont[3] >= RailEdgeContinuity.G1;
        bool hasFairing = parameters.FairingWeight > 1e-6;
        bool hasInteriorGens = input.InteriorGens is { Count: > 0 };

        if (anyHigherContinuity || hasFairing || hasInteriorGens)
        {
            bool optOk = OptimizeFreeCvs(
                cps, priorCps, locked, input, slots, effCont, parameters, uDeg, uKnots, vDeg, vKnots,
                monoGenShifted, positionTolerance, maxGnIter);
            if (!optOk)
                return Fail("Rail coupled continuity solver failed to converge to a finite solution.");
        }

        var surface = new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps
        };

        // Evaluate continuity metrics for all 4 slots (inactive slots return empty metrics).
        var m0 = slots[0] != null ? ContinuityAnalyzer.AnalyzeSingleBoundary(surface, slots[0]!.Samples, SlotSides[0]) : new BoundaryContinuityMetrics();
        var m1 = slots[1] != null ? ContinuityAnalyzer.AnalyzeSingleBoundary(surface, slots[1]!.Samples, SlotSides[1]) : new BoundaryContinuityMetrics();
        var m2 = slots[2] != null ? ContinuityAnalyzer.AnalyzeSingleBoundary(surface, slots[2]!.Samples, SlotSides[2]) : new BoundaryContinuityMetrics();
        var m3 = slots[3] != null ? ContinuityAnalyzer.AnalyzeSingleBoundary(surface, slots[3]!.Samples, SlotSides[3]) : new BoundaryContinuityMetrics();

        double maxInteriorErr = 0.0;
        double[] interiorErrs = Array.Empty<double>();
        if (hasInteriorGens)
        {
            interiorErrs = EvaluateInteriorGenErrors(
                surface, input, parameters, monoGenShifted, positionTolerance, out maxInteriorErr);
        }

        return new RailSolveResult
        {
            Success = true,
            Surface = surface,
            EffectiveUDegree = uDeg,
            EffectiveUSpans = uSpans,
            EffectiveVDegree = vDeg,
            EffectiveVSpans = vSpans,
            Gen1Metrics = m0,
            Gen2Metrics = m1,
            Rail1Metrics = m2,
            Rail2Metrics = m3,
            EffectiveContinuities = (RailEdgeContinuity[])effCont.Clone(),
            MaxInteriorGenError = maxInteriorErr,
            InteriorGenErrors = interiorErrs,
            Warnings = warnings.ToArray()
        };
    }

    private static bool OptimizeFreeCvs(
        Vec3[,] cps,
        Vec3[,] priorCps,
        bool[,] locked,
        RailBoundaryInput input,
        EdgeBoundaryInput?[] slots,
        RailEdgeContinuity[] effCont,
        RailParameters parameters,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots,
        bool monoGenShifted,
        double positionTolerance,
        int maxGnIter)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int uSpans = nU - uDeg;
        int vSpans = nV - vDeg;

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
        double[] grevilleU = ComputeGrevilleAbscissae(uKnots, uDeg, nU);
        double[] grevilleV = ComputeGrevilleAbscissae(vKnots, vDeg, nV);
        double patchScale = ComputePatchScale(cps);

        // Precompute cross-derivative coefficients for each slot:
        // Slot 0 (Gen1, u=0): inward is +U; Slot 1 (Gen2, u=1): inward is -U
        // Slot 2 (Rail1, v=0): inward is +V; Slot 3 (Rail2, v=1): inward is -V
        BSplineBasis.EvaluateStartDerivativeCoefficients(nU, uDeg, uKnots, out double uStartC11, out double uStartC21, out double uStartC22);
        BSplineBasis.EvaluateEndDerivativeCoefficients(nU, uDeg, uKnots, out double uEndC11, out double uEndC21, out double uEndC22);
        BSplineBasis.EvaluateStartDerivativeCoefficients(nV, vDeg, vKnots, out double vStartC11, out double vStartC21, out double vStartC22);
        BSplineBasis.EvaluateEndDerivativeCoefficients(nV, vDeg, vKnots, out double vEndC11, out double vEndC21, out double vEndC22);

        double[] slotC11 = [uStartC11, uEndC11, vStartC11, vEndC11];
        double[] slotC21 = [uStartC21, uEndC21, vStartC21, vEndC21];
        double[] slotC22 = [uStartC22, uEndC22, vStartC22, vEndC22];

        var slotStations = new EdgeSample[4][];
        bool anyG2 = false;
        for (int s = 0; s < 4; s++)
        {
            if (effCont[s] >= RailEdgeContinuity.G1 && slots[s] != null)
            {
                int alongCount = IsRailSlot(s) ? nU : nV;
                slotStations[s] = GetCollocationSamples(slots[s]!, System.Math.Max(alongCount * 3, 25));
                if (effCont[s] == RailEdgeContinuity.G2)
                    anyG2 = true;
            }
            else
            {
                slotStations[s] = Array.Empty<EdgeSample>();
            }
        }

        double fairing = System.Math.Clamp(parameters.FairingWeight, 0.0, 1.0);
        double wAbsFair = fairing > 0.0 ? (fairing * 1.5 + fairing * fairing * 25.0) : 0.0;

        var hBase = new double[dim, dim];
        var gBase = new double[dim];

        // Precompute local cross-direction chord lengths per slot so slender ribbons never inflate Row 1 arm lengths.
        var slotCrossLens = new double[4][];
        var slotAvgCrossLen = new double[4];
        for (int s = 0; s < 4; s++)
            slotCrossLens[s] = ComputeSlotCrossLengths(priorCps, s, out slotAvgCrossLen[s]);

        bool uFreeOpposing = (effCont[0] >= RailEdgeContinuity.G1 && effCont[1] == RailEdgeContinuity.Free)
                          || (effCont[1] >= RailEdgeContinuity.G1 && effCont[0] == RailEdgeContinuity.Free);
        bool vFreeOpposing = (effCont[2] >= RailEdgeContinuity.G1 && effCont[3] == RailEdgeContinuity.Free)
                          || (effCont[3] >= RailEdgeContinuity.G1 && effCont[2] == RailEdgeContinuity.Free);
        double anchorWeight = (uFreeOpposing || vFreeOpposing) ? WeightSweepAnchorFreeOpposing : WeightSweepAnchor;

        // 1. Sweep-relative thin-plate regularization + optional absolute fairing + anti-Runge D3.
        AccumulateRegularization(hBase, gBase, cps, priorCps, varIndex, uSpans, vSpans, grevilleU, grevilleV, wAbsFair, anchorWeight);

        // 1b. Interior generation curve G0 positional constraints for 2+ multi-gen mode.
        if (input.InteriorGens is { Count: > 0 })
        {
            AccumulateInteriorGenG0(
                hBase, gBase, cps, locked, varIndex,
                input, parameters, uDeg, uKnots, vDeg, vKnots,
                effCont, monoGenShifted, positionTolerance);
        }

        // 2. Linear G1 tangent-plane constraints + Collinear / Inward anchors on each active G1/G2 boundary.
        for (int s = 0; s < 4; s++)
        {
            if (effCont[s] < RailEdgeContinuity.G1 || slots[s] == null)
                continue;

            int alongDeg = IsRailSlot(s) ? uDeg : vDeg;
            double[] alongKnots = IsRailSlot(s) ? uKnots : vKnots;
            double[] grevilleAlong = IsRailSlot(s) ? grevilleU : grevilleV;

            EvaluateCornerG1Taper(cps, locked, s, slotStations[s], out bool taperStart, out bool taperEnd);

            AccumulateSlotG1(
                hBase, gBase, cps, varIndex,
                s, slotStations[s], alongDeg, alongKnots, slotC11[s],
                taperStart, taperEnd);

            if (parameters.GetBoundary(s).Collinear)
            {
                AccumulateSlotCollinear(
                    hBase, gBase, cps, priorCps, varIndex,
                    s, slots[s]!, effCont[s], grevilleAlong, slotCrossLens[s]);
            }
            else
            {
                AccumulateSlotInwardAnchor(
                    hBase, gBase, cps, priorCps, varIndex,
                    s, slots[s]!, grevilleAlong, slotCrossLens[s]);
            }
        }

        // Stage 3a: Solve fold-free G1 baseline first.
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

        ProjectRow1InwardSafety(cps, locked, slots, effCont, grevilleU, grevilleV, slotCrossLens);

        if (!anyG2)
            return ValidateFinite(cps);

        var g2TaperStart = new bool[4];
        var g2TaperEnd = new bool[4];
        for (int s = 0; s < 4; s++)
        {
            if (effCont[s] != RailEdgeContinuity.G2 || slots[s] == null)
                continue;

            int crossCount = IsRailSlot(s) ? nV : nU;
            int crossDeg = IsRailSlot(s) ? vDeg : uDeg;
            if (crossCount < 3 || crossDeg < 2)
                continue;

            EvaluateCornerG2Taper(
                cps, locked, effCont, s, slotStations[s],
                slotC11[s], slotC21[s], slotC22[s],
                out g2TaperStart[s], out g2TaperEnd[s]);
        }

        // Stage 3b: Damped Gauss-Newton refinement for G2 curvature continuity.
        var hWork = new double[dim, dim];
        var gWork = new double[dim];
        double maxStepDist = 1.5 * patchScale;

        for (int iter = 0; iter < maxGnIter; iter++)
        {
            Array.Copy(hBase, hWork, hBase.Length);
            Array.Copy(gBase, gWork, gBase.Length);

            for (int s = 0; s < 4; s++)
            {
                if (effCont[s] != RailEdgeContinuity.G2 || slots[s] == null)
                    continue;

                int crossCount = IsRailSlot(s) ? nV : nU;
                int crossDeg = IsRailSlot(s) ? vDeg : uDeg;
                if (crossCount < 3 || crossDeg < 2)
                    continue;

                int alongDeg = IsRailSlot(s) ? uDeg : vDeg;
                double[] alongKnots = IsRailSlot(s) ? uKnots : vKnots;

                AccumulateSlotG2(
                    hWork, gWork, cps, varIndex,
                    s, slotStations[s], alongDeg, alongKnots,
                    slotC11[s], slotC21[s], slotC22[s], slotAvgCrossLen[s],
                    g2TaperStart[s], g2TaperEnd[s]);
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

            double maxRawStep = 0.0;
            for (int k = 0; k < freeCount; k++)
            {
                int i = freeU[k];
                int j = freeV[k];
                var target = new Vec3(sol[3 * k], sol[3 * k + 1], sol[3 * k + 2]);
                if (!double.IsFinite(target.X) || !double.IsFinite(target.Y) || !double.IsFinite(target.Z))
                    return false;
                double d = (target - cps[i, j]).Length;
                if (d > maxRawStep)
                    maxRawStep = d;
            }

            // Use full Newton steps once close to convergence so flat G2 rails hit < 1e-5 curvature error cleanly.
            double alpha = (iter > 0 && maxRawStep <= 0.15 * patchScale)
                ? 1.0
                : (iter == 0 ? 0.85 : 0.75);
            double maxDelta = 0.0;

            for (int k = 0; k < freeCount; k++)
            {
                int i = freeU[k];
                int j = freeV[k];
                var target = new Vec3(sol[3 * k], sol[3 * k + 1], sol[3 * k + 2]);

                Vec3 step = (target - cps[i, j]) * alpha;
                double stepLen = step.Length;
                if (stepLen > maxStepDist)
                    step *= (maxStepDist / stepLen);

                cps[i, j] += step;
                if (stepLen > maxDelta)
                    maxDelta = stepLen;
            }

            ProjectRow1InwardSafety(cps, locked, slots, effCont, grevilleU, grevilleV, slotCrossLens);

            if (maxDelta <= 1e-5 * patchScale)
                break;
        }

        return ValidateFinite(cps);
    }

    private static void AccumulateRegularization(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        Vec3[,] priorCps,
        int[,] varIndex,
        int uSpans,
        int vSpans,
        double[] grevilleU,
        double[] grevilleV,
        double wAbsFair,
        double anchorWeight)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);

        double baseBendU = WeightRelativeBend * (1.0 + 0.5 * (uSpans - 1));
        double baseBendV = WeightRelativeBend * (1.0 + 0.5 * (vSpans - 1));

        Span<int> idxU = stackalloc int[4];
        Span<int> idxV = stackalloc int[4];
        Span<double> coeff = stackalloc double[4];

        if (nU >= 3)
        {
            for (int i = 1; i < nU - 1; i++)
            {
                double hPrev = System.Math.Max(grevilleU[i] - grevilleU[i - 1], 1e-6);
                double hNext = System.Math.Max(grevilleU[i + 1] - grevilleU[i], 1e-6);
                double invSum = 1.0 / (hPrev + hNext);
                double cPrev = 2.0 * hNext * invSum;
                double cNext = 2.0 * hPrev * invSum;

                idxU[0] = i - 1; idxU[1] = i; idxU[2] = i + 1;
                coeff[0] = cPrev; coeff[1] = -2.0; coeff[2] = cNext;

                for (int j = 0; j < nV; j++)
                {
                    idxV[0] = j; idxV[1] = j; idxV[2] = j;
                    Vec3 priorD2 = priorCps[i - 1, j] * cPrev - priorCps[i, j] * 2.0 + priorCps[i + 1, j] * cNext;
                    AccumulateVectorEquation(h, g, cps, varIndex, idxU[..3], idxV[..3], coeff[..3], priorD2, baseBendU);

                    if (wAbsFair > 0.0)
                        AccumulateVectorEquation(h, g, cps, varIndex, idxU[..3], idxV[..3], coeff[..3], Vec3.Zero, wAbsFair);
                }
            }
        }

        if (nV >= 3)
        {
            for (int j = 1; j < nV - 1; j++)
            {
                double hPrev = System.Math.Max(grevilleV[j] - grevilleV[j - 1], 1e-6);
                double hNext = System.Math.Max(grevilleV[j + 1] - grevilleV[j], 1e-6);
                double invSum = 1.0 / (hPrev + hNext);
                double cPrev = 2.0 * hNext * invSum;
                double cNext = 2.0 * hPrev * invSum;

                idxV[0] = j - 1; idxV[1] = j; idxV[2] = j + 1;
                coeff[0] = cPrev; coeff[1] = -2.0; coeff[2] = cNext;

                for (int i = 0; i < nU; i++)
                {
                    idxU[0] = i; idxU[1] = i; idxU[2] = i;
                    Vec3 priorD2 = priorCps[i, j - 1] * cPrev - priorCps[i, j] * 2.0 + priorCps[i, j + 1] * cNext;
                    AccumulateVectorEquation(h, g, cps, varIndex, idxU[..3], idxV[..3], coeff[..3], priorD2, baseBendV);

                    if (wAbsFair > 0.0)
                        AccumulateVectorEquation(h, g, cps, varIndex, idxU[..3], idxV[..3], coeff[..3], Vec3.Zero, wAbsFair);
                }
            }
        }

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

        // Sweep-prior anchor keeps the free interior and any free opposing boundary faithful to the sweep kinematics.
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                int k = varIndex[i, j];
                if (k < 0) continue;
                int b = 3 * k;
                h[b, b] += anchorWeight;
                h[b + 1, b + 1] += anchorWeight;
                h[b + 2, b + 2] += anchorWeight;
                g[b] += anchorWeight * priorCps[i, j].X;
                g[b + 1] += anchorWeight * priorCps[i, j].Y;
                g[b + 2] += anchorWeight * priorCps[i, j].Z;
            }
        }
    }

    private static void AccumulateSlotG1(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        int[,] varIndex,
        int slotIndex,
        EdgeSample[] stations,
        int alongDeg,
        double[] alongKnots,
        double c11,
        bool taperStart,
        bool taperEnd)
    {
        if (stations.Length == 0 || System.Math.Abs(c11) <= 1e-12)
            return;

        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int alongCount = IsRailSlot(slotIndex) ? nU : nV;
        double stationScale = (double)alongCount / stations.Length;

        var basis = new double[alongDeg + 1];
        var termVar = new int[2 * (alongDeg + 1)];
        var termCoeff = new double[2 * (alongDeg + 1)];

        foreach (var sample in stations)
        {
            if (!sample.HasSurface)
                continue;

            double t = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
            double wTaper = 1.0;
            if (taperStart && t < 0.15)
                wTaper = System.Math.Min(wTaper, SmoothStepTaper(t / 0.15, 0.05));
            if (taperEnd && t > 0.85)
                wTaper = System.Math.Min(wTaper, SmoothStepTaper((1.0 - t) / 0.15, 0.05));

            int span = BSplineBasis.FindSpan(alongCount, alongDeg, alongKnots, t);
            BSplineBasis.EvaluateBasisDerivativesInto(span, t, alongDeg, alongKnots, 0, basis);

            int aStart = span - alongDeg;
            double knownDotN = 0.0;
            int termCount = 0;

            for (int r = 0; r <= alongDeg; r++)
            {
                int a = aStart + r;
                double w = basis[r] * c11;
                if (System.Math.Abs(w) <= 1e-15)
                    continue;

                MapSlotRowIndex(slotIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
                MapSlotRowIndex(slotIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);

                int k0 = varIndex[u0, v0];
                if (k0 >= 0)
                {
                    termVar[termCount] = k0;
                    termCoeff[termCount] = -w;
                    termCount++;
                }
                else
                {
                    knownDotN -= w * Vec3.Dot(cps[u0, v0], sample.SurfaceNormal);
                }

                int k1 = varIndex[u1, v1];
                if (k1 >= 0)
                {
                    termVar[termCount] = k1;
                    termCoeff[termCount] = w;
                    termCount++;
                }
                else
                {
                    knownDotN += w * Vec3.Dot(cps[u1, v1], sample.SurfaceNormal);
                }
            }

            if (termCount == 0)
                continue;

            AccumulateNormalScalarEquation(
                h, g, termVar, termCoeff, termCount,
                sample.SurfaceNormal, rhs: -knownDotN, weight: WeightG1 * stationScale * wTaper);
        }
    }

    private static void AccumulateSlotG2(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        int[,] varIndex,
        int slotIndex,
        EdgeSample[] stations,
        int alongDeg,
        double[] alongKnots,
        double c11,
        double c21,
        double c22,
        double slotAvgCrossLen,
        bool taperStart,
        bool taperEnd)
    {
        if (stations.Length == 0 || System.Math.Abs(c11) <= 1e-12)
            return;

        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int alongCount = IsRailSlot(slotIndex) ? nU : nV;
        double stationScale = (double)alongCount / stations.Length;

        var basis = new double[alongDeg + 1];
        var termVar = new int[3 * (alongDeg + 1)];
        var termCoeff = new double[3 * (alongDeg + 1)];

        double c20 = -(c21 + c22);
        double minS1Len = 1e-3 * System.Math.Max(slotAvgCrossLen, 1e-4);

        foreach (var sample in stations)
        {
            if (!sample.HasSurface)
                continue;

            double t = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
            double wTaper = 1.0;
            if (taperStart && t < 0.20)
                wTaper = System.Math.Min(wTaper, SmoothStepTaper(t / 0.20, 0.02));
            if (taperEnd && t > 0.80)
                wTaper = System.Math.Min(wTaper, SmoothStepTaper((1.0 - t) / 0.20, 0.02));

            int span = BSplineBasis.FindSpan(alongCount, alongDeg, alongKnots, t);
            BSplineBasis.EvaluateBasisDerivativesInto(span, t, alongDeg, alongKnots, 0, basis);

            int aStart = span - alongDeg;

            // Evaluate current first cross-derivative S_cross(t) to linearize G2: S_cc . N = kappa_n * |S_c|^2.
            Vec3 s1 = Vec3.Zero;
            for (int r = 0; r <= alongDeg; r++)
            {
                int a = aStart + r;
                double nb = basis[r];
                MapSlotRowIndex(slotIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
                MapSlotRowIndex(slotIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);
                s1 += (cps[u1, v1] - cps[u0, v0]) * (nb * c11);
            }

            double s1Len = s1.Length;
            if (s1Len < minS1Len)
                continue;

            Vec3 tanDir = s1.ProjectOntoPlane(sample.SurfaceNormal).UnitizeOrDefault(sample.CrossTangent);
            double kappaTarget = sample.NormalCurvatureAlong(tanDir);
            double targetDotN = kappaTarget * (s1Len * s1Len);

            double knownDotN = 0.0;
            int termCount = 0;

            for (int r = 0; r <= alongDeg; r++)
            {
                int a = aStart + r;
                double nb = basis[r];
                if (System.Math.Abs(nb) <= 1e-15)
                    continue;

                double w0 = nb * c20;
                double w1 = nb * c21;
                double w2 = nb * c22;

                MapSlotRowIndex(slotIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
                MapSlotRowIndex(slotIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);
                MapSlotRowIndex(slotIndex, a, rowDepth: 2, nU, nV, out int u2, out int v2);

                AddScalarTerm(u0, v0, w0, cps, varIndex, sample.SurfaceNormal, termVar, termCoeff, ref termCount, ref knownDotN);
                AddScalarTerm(u1, v1, w1, cps, varIndex, sample.SurfaceNormal, termVar, termCoeff, ref termCount, ref knownDotN);
                AddScalarTerm(u2, v2, w2, cps, varIndex, sample.SurfaceNormal, termVar, termCoeff, ref termCount, ref knownDotN);
            }

            if (termCount == 0)
                continue;

            // Scale G2 residual by 1 / s1Len (matching physical curvature sensitivity as c22 grows with spans),
            // capped so |c22 * normScale| <= 250 to preserve SPD conditioning.
            double rawNormScale = 1.0 / System.Math.Max(s1Len, 1e-3);
            double maxAllowedScale = 250.0 / System.Math.Max(System.Math.Abs(c22), 1.0);
            double normScale = System.Math.Min(rawNormScale, maxAllowedScale);
            for (int idx = 0; idx < termCount; idx++)
                termCoeff[idx] *= normScale;

            double rhs = (targetDotN - knownDotN) * normScale;
            AccumulateNormalScalarEquation(
                h, g, termVar, termCoeff, termCount,
                sample.SurfaceNormal, rhs, weight: WeightG2 * stationScale * wTaper);
        }
    }

    private static void AccumulateSlotInwardAnchor(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        Vec3[,] priorCps,
        int[,] varIndex,
        int slotIndex,
        EdgeBoundaryInput edge,
        double[] grevilleAlong,
        double[] crossLens)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int crossCount = IsRailSlot(slotIndex) ? nV : nU;
        double denom = System.Math.Max(1, crossCount - 1);

        Span<int> idxU = stackalloc int[2];
        Span<int> idxV = stackalloc int[2];
        Span<double> coeff = stackalloc double[2] { -1.0, 1.0 };

        for (int a = 0; a < grevilleAlong.Length; a++)
        {
            double refArmLen = System.Math.Max(crossLens[a] / denom, 1e-4);
            double minInward = 0.15 * refArmLen;
            double maxArmLen = 2.2 * refArmLen;

            double t = System.Math.Clamp(grevilleAlong[a], 0.0, 1.0);
            var sample = EvaluateEdgeSample(edge, t);
            if (!sample.HasSurface)
                continue;

            MapSlotRowIndex(slotIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
            MapSlotRowIndex(slotIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);
            if (varIndex[u0, v0] < 0 && varIndex[u1, v1] < 0)
                continue;

            Vec3 armTan = (priorCps[u1, v1] - priorCps[u0, v0]).ProjectOntoPlane(sample.SurfaceNormal);
            double inwardComp = Vec3.Dot(armTan, sample.CrossTangent);
            if (inwardComp < minInward)
                armTan += sample.CrossTangent * (minInward - inwardComp);

            double armLen = armTan.Length;
            if (armLen > maxArmLen)
                armTan *= (maxArmLen / armLen);

            idxU[0] = u0; idxV[0] = v0;
            idxU[1] = u1; idxV[1] = v1;

            AccumulateProjectedAxisEquation(
                h, g, cps, varIndex, idxU, idxV, coeff,
                sample.CrossTangent, Vec3.Dot(armTan, sample.CrossTangent), WeightInwardAnchor);
            AccumulateProjectedAxisEquation(
                h, g, cps, varIndex, idxU, idxV, coeff,
                sample.EdgeTangent, Vec3.Dot(armTan, sample.EdgeTangent), WeightTangentLateral);
        }
    }

    private static void AccumulateSlotCollinear(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        Vec3[,] priorCps,
        int[,] varIndex,
        int slotIndex,
        EdgeBoundaryInput edge,
        RailEdgeContinuity cont,
        double[] grevilleAlong,
        double[] crossLens)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int crossCount = IsRailSlot(slotIndex) ? nV : nU;
        double denom = System.Math.Max(1, crossCount - 1);

        Span<int> idxU = stackalloc int[2];
        Span<int> idxV = stackalloc int[2];
        Span<double> coeff = stackalloc double[2] { -1.0, 1.0 };

        for (int a = 0; a < grevilleAlong.Length; a++)
        {
            double refArmLen = System.Math.Max(crossLens[a] / denom, 1e-4);
            double minInward = 0.15 * refArmLen;
            double maxArmLen = 2.2 * refArmLen;

            double t = System.Math.Clamp(grevilleAlong[a], 0.0, 1.0);
            var sample = EvaluateEdgeSample(edge, t);
            if (!sample.HasSurface)
                continue;

            // Preferred hull direction: parent isoparm cross direction when available, else orthogonal CrossTangent.
            Vec3 hullDir = sample.IsoCrossDirection.HasValue
                ? sample.IsoCrossDirection.Value.ProjectOntoPlane(sample.SurfaceNormal).UnitizeOrDefault(sample.CrossTangent)
                : sample.CrossTangent;
            if (Vec3.Dot(hullDir, sample.CrossTangent) < 0.1)
                hullDir = sample.CrossTangent;

            Vec3 lateralDir = Vec3.Cross(sample.SurfaceNormal, hullDir).UnitizeOrDefault(sample.EdgeTangent);

            MapSlotRowIndex(slotIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
            MapSlotRowIndex(slotIndex, a, rowDepth: 1, nU, nV, out int u1, out int v1);
            if (varIndex[u0, v0] >= 0 || varIndex[u1, v1] >= 0)
            {
                Vec3 priorArm = (priorCps[u1, v1] - priorCps[u0, v0]).ProjectOntoPlane(sample.SurfaceNormal);
                double targetLen = System.Math.Clamp(Vec3.Dot(priorArm, hullDir), minInward, maxArmLen);

                idxU[0] = u0; idxV[0] = v0;
                idxU[1] = u1; idxV[1] = v1;

                AccumulateProjectedAxisEquation(h, g, cps, varIndex, idxU, idxV, coeff, lateralDir, 0.0, WeightCollinearLateral);
                AccumulateProjectedAxisEquation(h, g, cps, varIndex, idxU, idxV, coeff, hullDir, targetLen, WeightCollinearLongitudinal);
            }

            // For G2 + Collinear, also align row 2 laterally with the parent hull direction.
            if (cont == RailEdgeContinuity.G2 && crossCount >= 4)
            {
                MapSlotRowIndex(slotIndex, a, rowDepth: 2, nU, nV, out int u2, out int v2);
                if (varIndex[u1, v1] >= 0 || varIndex[u2, v2] >= 0)
                {
                    idxU[0] = u1; idxV[0] = v1;
                    idxU[1] = u2; idxV[1] = v2;
                    AccumulateProjectedAxisEquation(h, g, cps, varIndex, idxU, idxV, coeff, lateralDir, 0.0, WeightCollinearLateral * 0.5);
                }
            }
        }
    }

    private static void ProjectRow1InwardSafety(
        Vec3[,] cps,
        bool[,] locked,
        EdgeBoundaryInput?[] slots,
        RailEdgeContinuity[] effCont,
        double[] grevilleU,
        double[] grevilleV,
        double[][] slotCrossLens)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);

        for (int s = 0; s < 4; s++)
        {
            if (effCont[s] < RailEdgeContinuity.G1 || slots[s] == null)
                continue;

            double[] grevilleAlong = IsRailSlot(s) ? grevilleU : grevilleV;
            int crossCount = IsRailSlot(s) ? nV : nU;
            double denom = System.Math.Max(1, crossCount - 1);
            double[] crossLens = slotCrossLens[s];

            for (int a = 0; a < grevilleAlong.Length; a++)
            {
                double refArmLen = System.Math.Max(crossLens[a] / denom, 1e-4);
                double minInward = 0.12 * refArmLen;
                double maxTanLen = 2.2 * refArmLen;

                MapSlotRowIndex(s, a, rowDepth: 0, nU, nV, out int u0, out int v0);
                MapSlotRowIndex(s, a, rowDepth: 1, nU, nV, out int u1, out int v1);
                if (locked[u1, v1])
                    continue;

                var sample = EvaluateEdgeSample(slots[s]!, grevilleAlong[a]);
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

    private static double[] ComputeSlotCrossLengths(Vec3[,] priorCps, int slotIndex, out double avgCrossLen)
    {
        int nU = priorCps.GetLength(0);
        int nV = priorCps.GetLength(1);
        int alongCount = IsRailSlot(slotIndex) ? nU : nV;
        int crossCount = IsRailSlot(slotIndex) ? nV : nU;

        var lens = new double[alongCount];
        double sum = 0.0;

        for (int a = 0; a < alongCount; a++)
        {
            MapSlotRowIndex(slotIndex, a, rowDepth: 0, nU, nV, out int u0, out int v0);
            MapSlotRowIndex(slotIndex, a, rowDepth: crossCount - 1, nU, nV, out int uEnd, out int vEnd);
            double len = Vec3.Distance(priorCps[u0, v0], priorCps[uEnd, vEnd]);
            lens[a] = len;
            sum += len;
        }

        avgCrossLen = System.Math.Max(sum / System.Math.Max(1, alongCount), 1e-4);
        double floorLen = System.Math.Max(0.25 * avgCrossLen, 1e-4);
        for (int a = 0; a < alongCount; a++)
        {
            if (lens[a] < floorLen)
                lens[a] = floorLen;
        }

        return lens;
    }

    private static void EvaluateCornerG1Taper(
        Vec3[,] cps,
        bool[,] locked,
        int slotIndex,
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
        int alongCount = IsRailSlot(slotIndex) ? nU : nV;

        taperStart = IsCornerG1Incompatible(cps, locked, slotIndex, 0, stations[0], nU, nV);
        taperEnd = IsCornerG1Incompatible(cps, locked, slotIndex, alongCount - 1, stations[^1], nU, nV);
    }

    private static bool IsCornerG1Incompatible(
        Vec3[,] cps,
        bool[,] locked,
        int slotIndex,
        int alongIdx,
        in EdgeSample cornerSample,
        int nU,
        int nV)
    {
        if (!cornerSample.HasSurface)
            return false;

        MapSlotRowIndex(slotIndex, alongIdx, rowDepth: 0, nU, nV, out int u0, out int v0);
        MapSlotRowIndex(slotIndex, alongIdx, rowDepth: 1, nU, nV, out int u1, out int v1);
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
        RailEdgeContinuity[] effCont,
        int slotIndex,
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
        int alongCount = IsRailSlot(slotIndex) ? nU : nV;

        GetAdjacentSlots(slotIndex, out int adjStart, out int adjEnd);

        taperStart = effCont[adjStart] == RailEdgeContinuity.G0
                  || IsCornerG2Incompatible(cps, locked, slotIndex, 0, stations[0], nU, nV, c11, c21, c22);
        taperEnd = effCont[adjEnd] == RailEdgeContinuity.G0
                || IsCornerG2Incompatible(cps, locked, slotIndex, alongCount - 1, stations[^1], nU, nV, c11, c21, c22);
    }

    private static bool IsCornerG2Incompatible(
        Vec3[,] cps,
        bool[,] locked,
        int slotIndex,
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

        MapSlotRowIndex(slotIndex, alongIdx, rowDepth: 0, nU, nV, out int u0, out int v0);
        MapSlotRowIndex(slotIndex, alongIdx, rowDepth: 1, nU, nV, out int u1, out int v1);
        MapSlotRowIndex(slotIndex, alongIdx, rowDepth: 2, nU, nV, out int u2, out int v2);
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

    private static void GetAdjacentSlots(int slotIndex, out int startAdj, out int endAdj)
    {
        switch (slotIndex)
        {
            case 0: // Gen 1 (West, v: 0->1): start=Rail1(2), end=Rail2(3)
            case 1: // Gen 2 (East, v: 0->1): start=Rail1(2), end=Rail2(3)
                startAdj = 2; endAdj = 3; break;
            case 2: // Rail 1 (South, u: 0->1): start=Gen1(0), end=Gen2(1)
            case 3: // Rail 2 (North, u: 0->1): start=Gen1(0), end=Gen2(1)
                startAdj = 0; endAdj = 1; break;
            default:
                throw new ArgumentOutOfRangeException(nameof(slotIndex));
        }
    }

    private static bool IsRailSlot(int slotIndex) => slotIndex == 2 || slotIndex == 3;

    private static void MapSlotRowIndex(
        int slotIndex,
        int alongIdx,
        int rowDepth,
        int nU,
        int nV,
        out int uIdx,
        out int vIdx)
    {
        switch (slotIndex)
        {
            case 0: // Gen 1 (West, u = 0, inward +U)
                uIdx = rowDepth;
                vIdx = alongIdx;
                break;
            case 1: // Gen 2 (East, u = nU - 1, inward -U)
                uIdx = nU - 1 - rowDepth;
                vIdx = alongIdx;
                break;
            case 2: // Rail 1 (South, v = 0, inward +V)
                uIdx = alongIdx;
                vIdx = rowDepth;
                break;
            case 3: // Rail 2 (North, v = nV - 1, inward -V)
                uIdx = alongIdx;
                vIdx = nV - 1 - rowDepth;
                break;
            default:
                throw new ArgumentOutOfRangeException(nameof(slotIndex));
        }
    }

    private static void PropagateBoundaryDeltasToPrior(
        Vec3[,] priorCps,
        Vec3[,] lockedCps,
        bool lockGen1,
        bool lockGen2,
        bool lockRail1,
        bool lockRail2,
        double[] uKnots,
        int uDeg,
        double[] vKnots,
        int vDeg)
    {
        int nU = priorCps.GetLength(0);
        int nV = priorCps.GetLength(1);
        double[] gu = ComputeGrevilleAbscissae(uKnots, uDeg, nU);
        double[] gv = ComputeGrevilleAbscissae(vKnots, vDeg, nV);

        var dU0 = new Vec3[nV];
        var dU1 = new Vec3[nV];
        if (lockGen1)
            for (int j = 0; j < nV; j++) dU0[j] = lockedCps[0, j] - priorCps[0, j];
        if (lockGen2)
            for (int j = 0; j < nV; j++) dU1[j] = lockedCps[nU - 1, j] - priorCps[nU - 1, j];

        var dV0 = new Vec3[nU];
        var dV1 = new Vec3[nU];
        if (lockRail1)
            for (int i = 0; i < nU; i++) dV0[i] = lockedCps[i, 0] - priorCps[i, 0];
        if (lockRail2)
            for (int i = 0; i < nU; i++) dV1[i] = lockedCps[i, nV - 1] - priorCps[i, nV - 1];

        for (int i = 0; i < nU; i++)
        {
            double a = gu[i];
            double oma = 1.0 - a;
            for (int j = 0; j < nV; j++)
            {
                double b = gv[j];
                double omb = 1.0 - b;

                Vec3 du = (lockGen1 ? dU0[j] * oma : Vec3.Zero) + (lockGen2 ? dU1[j] * a : Vec3.Zero);
                Vec3 dv = (lockRail1 ? dV0[i] * omb : Vec3.Zero) + (lockRail2 ? dV1[i] * b : Vec3.Zero);

                // Subtract doubly-counted corners where orthogonal locked boundaries meet.
                Vec3 corner = Vec3.Zero;
                if (lockGen1 && lockRail1) corner += dU0[0] * (oma * omb);
                if (lockGen2 && lockRail1) corner += dU1[0] * (a * omb);
                if (lockGen1 && lockRail2) corner += dU0[nV - 1] * (oma * b);
                if (lockGen2 && lockRail2) corner += dU1[nV - 1] * (a * b);

                priorCps[i, j] += du + dv - corner;
            }
        }
    }

    private static Vec3[] FitBoundaryCvs(
        EdgeBoundaryInput edge,
        Vec3 pStart,
        Vec3 pEnd,
        int deg,
        double[] knots,
        bool rebuild)
    {
        int nCtrl = knots.Length - deg - 1;
        int spans = nCtrl - deg;

        if (!rebuild && IsUniformClampedKnots(knots, deg, spans) &&
            TryExtractExactBoundaryCvs(edge, pStart, pEnd, deg, spans, out Vec3[] exact))
        {
            return exact;
        }

        var samples = edge.Samples;
        var tParams = new double[samples.Length];
        var pts = new Vec3[samples.Length];
        for (int i = 0; i < samples.Length; i++)
        {
            tParams[i] = System.Math.Clamp(samples[i].NormalizedU, 0.0, 1.0);
            pts[i] = samples[i].Position;
        }

        pts[0] = pStart;
        pts[^1] = pEnd;

        if (rebuild)
        {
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
                    tParams[i] = (double)i / System.Math.Max(1, pts.Length - 1);
            }

            return BSplineBasis.FitCurvePinnedEnds(tParams, pts, deg, knots, fairingWeight: 2e-5, autoD3Weight: 1e-4);
        }

        double autoD3 = deg >= 6 ? (spans > 1 ? 1e-5 : 1e-7) : 0.0;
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

    private static Vec3 ComputeCornerPoint(Vec3? a, Vec3? b, Vec3 fallback)
    {
        if (a.HasValue && b.HasValue)
            return (a.Value + b.Value) * 0.5;
        if (a.HasValue)
            return a.Value;
        if (b.HasValue)
            return b.Value;
        return fallback;
    }

    private static double EstimateMonoAttachGap(RailBoundaryInput input)
    {
        var g = EvaluateEdgeSample(input.Gen1, input.MonoGen1AttachV).Position;
        var r = EvaluateEdgeSample(input.Rail1, input.MonoRail1AttachU).Position;
        return Vec3.Distance(g, r);
    }

    private static void InferAxisStructure(
        EdgeBoundaryInput? edgeA,
        RailEdgeContinuity contA,
        bool rebuildA,
        EdgeBoundaryInput? edgeB,
        RailEdgeContinuity contB,
        bool rebuildB,
        int minDeg,
        bool axisRebuilt,
        out int deg,
        out int spans)
    {
        int maxNaturalDeg = 0;
        int maxNaturalSpans = 1;

        void Probe(EdgeBoundaryInput? edge, RailEdgeContinuity cont, bool rebuild)
        {
            if (edge == null || cont == RailEdgeContinuity.Free || rebuild)
                return;

            if (edge.UntrimmedStrip != null)
            {
                maxNaturalDeg = System.Math.Max(maxNaturalDeg, edge.UntrimmedStrip.AlongDegree);
                maxNaturalSpans = System.Math.Max(maxNaturalSpans, edge.UntrimmedStrip.AlongSpans);
            }
            else if (edge.ExactCurve != null)
            {
                maxNaturalDeg = System.Math.Max(maxNaturalDeg, edge.ExactCurve.Degree);
                maxNaturalSpans = System.Math.Max(maxNaturalSpans, edge.ExactCurve.Spans);
            }
        }

        Probe(edgeA, contA, rebuildA);
        Probe(edgeB, contB, rebuildB);

        int defaultDeg = maxNaturalDeg > 0 ? maxNaturalDeg : 3;
        deg = System.Math.Clamp(System.Math.Max(defaultDeg, minDeg), 1, 9);
        spans = axisRebuilt ? 1 : System.Math.Clamp(maxNaturalSpans, 1, MaxAutoInitialSpans);
    }

    private static int RequiredRowsForSlot(RailEdgeContinuity c) => c switch
    {
        RailEdgeContinuity.Free => 0,
        RailEdgeContinuity.G0 => 1,
        RailEdgeContinuity.G1 => 2,
        RailEdgeContinuity.G2 => 3,
        _ => 1
    };

    private static Vec3 ComputeInteriorGenMonoShift(
        RailBoundaryInput input,
        RailParameters parameters,
        int m,
        double uM,
        bool monoGenShifted,
        double positionTolerance)
    {
        if (!monoGenShifted || !parameters.IsMonoRail || parameters.FixedCurve != RailFixedCurve.Rail)
            return Vec3.Zero;

        double attachV = m < input.InteriorGenMonoAttachV.Count ? input.InteriorGenMonoAttachV[m] : 0.0;
        Vec3 railPt = EvaluateEdgeSample(input.Rail1, uM).Position;
        Vec3 genPt = EvaluateEdgeSample(input.InteriorGens[m], attachV).Position;
        Vec3 delta = railPt - genPt;
        return delta.Length > System.Math.Max(positionTolerance * 2.0, 1e-4) ? delta : Vec3.Zero;
    }

    private static void AccumulateInteriorGenG0(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        bool[,] locked,
        int[,] varIndex,
        RailBoundaryInput input,
        RailParameters parameters,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots,
        RailEdgeContinuity[] effCont,
        bool monoGenShifted,
        double positionTolerance)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int intCount = input.InteriorGens.Count;
        int vCount = System.Math.Clamp(System.Math.Max(nV * 3, 17), 17, 41);

        var vParams = new double[vCount];
        for (int s = 0; s < vCount; s++)
            vParams[s] = (double)s / (vCount - 1);

        bool lockRail1 = effCont[2] != RailEdgeContinuity.Free;
        bool lockRail2 = effCont[3] != RailEdgeContinuity.Free;
        bool rail1HighCont = effCont[2] >= RailEdgeContinuity.G1;
        bool rail2HighCont = effCont[3] >= RailEdgeContinuity.G1;
        double taperEndZone = 0.15;

        Span<double> nUbuf = uDeg + 1 <= 32 ? stackalloc double[uDeg + 1] : new double[uDeg + 1];
        Span<double> nVbuf = vDeg + 1 <= 32 ? stackalloc double[vDeg + 1] : new double[vDeg + 1];

        int maxTerms = (uDeg + 1) * (vDeg + 1);
        var termVar = new int[maxTerms];
        var termCoeff = new double[maxTerms];

        double wSample = WeightInteriorGenG0 * nV / vCount;

        for (int m = 0; m < intCount; m++)
        {
            double uM = System.Math.Clamp(input.InteriorGenU[m], 0.0, 1.0);
            int uSpan = BSplineBasis.FindSpan(nU, uDeg, uKnots, uM);
            BSplineBasis.EvaluateBasisDerivativesInto(uSpan, uM, uDeg, uKnots, 0, nUbuf);
            int uStart = uSpan - uDeg;

            Vec3 shift = ComputeInteriorGenMonoShift(input, parameters, m, uM, monoGenShifted, positionTolerance);
            Vec3[] targets = RailSweepBuilder.SampleCurvePositions(input.InteriorGens[m], vParams, useArcLength: parameters.RebuildInteriorGens);

            for (int s = 0; s < vCount; s++)
            {
                if (s == 0 && lockRail1) continue;
                if (s == vCount - 1 && lockRail2) continue;

                double v = vParams[s];
                double wTaper = 1.0;
                if (rail1HighCont && v < taperEndZone)
                    wTaper = System.Math.Min(wTaper, SmoothStepTaper(v / taperEndZone, 0.0));
                if (rail2HighCont && v > 1.0 - taperEndZone)
                    wTaper = System.Math.Min(wTaper, SmoothStepTaper((1.0 - v) / taperEndZone, 0.0));
                double wEff = wSample * wTaper;
                if (wEff <= 1e-12) continue;

                int vSpan = BSplineBasis.FindSpan(nV, vDeg, vKnots, v);
                BSplineBasis.EvaluateBasisDerivativesInto(vSpan, v, vDeg, vKnots, 0, nVbuf);
                int vStart = vSpan - vDeg;

                Vec3 rhs = targets[s] + shift;
                int termCount = 0;

                for (int a = 0; a <= uDeg; a++)
                {
                    double nu = nUbuf[a];
                    if (System.Math.Abs(nu) <= 1e-15) continue;
                    int iu = uStart + a;

                    for (int b = 0; b <= vDeg; b++)
                    {
                        double nv = nVbuf[b];
                        double coeff = nu * nv;
                        if (System.Math.Abs(coeff) <= 1e-15) continue;
                        int iv = vStart + b;

                        if (locked[iu, iv])
                        {
                            rhs = rhs - cps[iu, iv] * coeff;
                        }
                        else
                        {
                            termVar[termCount] = varIndex[iu, iv];
                            termCoeff[termCount] = coeff;
                            termCount++;
                        }
                    }
                }

                for (int p = 0; p < termCount; p++)
                {
                    int vp = termVar[p];
                    double cp = termCoeff[p];
                    double wcp = wEff * cp;
                    int bp = 3 * vp;
                    g[bp] += wcp * rhs.X;
                    g[bp + 1] += wcp * rhs.Y;
                    g[bp + 2] += wcp * rhs.Z;

                    for (int q = 0; q < termCount; q++)
                    {
                        int bq = 3 * termVar[q];
                        double wcpq = wcp * termCoeff[q];
                        h[bp, bq] += wcpq;
                        h[bp + 1, bq + 1] += wcpq;
                        h[bp + 2, bq + 2] += wcpq;
                    }
                }
            }
        }
    }

    private static double[] EvaluateInteriorGenErrors(
        BSplineSurfaceData surface,
        RailBoundaryInput input,
        RailParameters parameters,
        bool monoGenShifted,
        double positionTolerance,
        out double maxError)
    {
        int intCount = input.InteriorGens.Count;
        var errors = new double[intCount];
        maxError = 0.0;

        const int evalCount = 33;
        var vParams = new double[evalCount];
        for (int s = 0; s < evalCount; s++)
            vParams[s] = (double)s / (evalCount - 1);

        for (int m = 0; m < intCount; m++)
        {
            double uM = System.Math.Clamp(input.InteriorGenU[m], 0.0, 1.0);
            Vec3 shift = ComputeInteriorGenMonoShift(input, parameters, m, uM, monoGenShifted, positionTolerance);
            Vec3[] targets = RailSweepBuilder.SampleCurvePositions(input.InteriorGens[m], vParams, useArcLength: parameters.RebuildInteriorGens);

            double maxM = 0.0;
            for (int s = 0; s < evalCount; s++)
            {
                BSplineBasis.EvaluateSurface(surface, uM, vParams[s], out Vec3 pt, out _, out _, out _, out _, out _);
                double d = Vec3.Distance(pt, targets[s] + shift);
                if (d > maxM)
                    maxM = d;
            }
            errors[m] = maxM;
            if (maxM > maxError)
                maxError = maxM;
        }

        return errors;
    }

    private static void FindWorstInteriorGenError(
        BSplineSurfaceData surface,
        RailBoundaryInput input,
        RailParameters parameters,
        bool monoGenShifted,
        double positionTolerance,
        double g0Tol,
        out double worstRatio,
        out double worstU,
        out double worstV)
    {
        worstRatio = 0.0;
        worstU = 0.5;
        worstV = 0.5;
        int intCount = input.InteriorGens.Count;
        if (intCount == 0)
            return;

        const int evalCount = 33;
        var vParams = new double[evalCount];
        for (int s = 0; s < evalCount; s++)
            vParams[s] = (double)s / (evalCount - 1);

        for (int m = 0; m < intCount; m++)
        {
            double uM = System.Math.Clamp(input.InteriorGenU[m], 0.0, 1.0);
            Vec3 shift = ComputeInteriorGenMonoShift(input, parameters, m, uM, monoGenShifted, positionTolerance);
            Vec3[] targets = RailSweepBuilder.SampleCurvePositions(input.InteriorGens[m], vParams, useArcLength: parameters.RebuildInteriorGens);

            for (int s = 0; s < evalCount; s++)
            {
                BSplineBasis.EvaluateSurface(surface, uM, vParams[s], out Vec3 pt, out _, out _, out _, out _, out _);
                double ratio = Vec3.Distance(pt, targets[s] + shift) / g0Tol;
                if (ratio > worstRatio)
                {
                    worstRatio = ratio;
                    worstU = uM;
                    worstV = vParams[s];
                }
            }
        }
    }

    private static void ComputeGridBounds(Vec3[,] gridPts, out Vec3 minPt, out Vec3 maxPt, out double diagonal)
    {
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        int nU = gridPts.GetLength(0);
        int nV = gridPts.GetLength(1);
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                Vec3 p = gridPts[i, j];
                if (p.X < minX) minX = p.X;
                if (p.Y < minY) minY = p.Y;
                if (p.Z < minZ) minZ = p.Z;
                if (p.X > maxX) maxX = p.X;
                if (p.Y > maxY) maxY = p.Y;
                if (p.Z > maxZ) maxZ = p.Z;
            }
        }
        minPt = new Vec3(minX, minY, minZ);
        maxPt = new Vec3(maxX, maxY, maxZ);
        diagonal = Vec3.Distance(minPt, maxPt);
    }

    private static bool IsControlNetBounded(BSplineSurfaceData surface, Vec3 minPt, Vec3 maxPt, double margin)
    {
        double x0 = minPt.X - margin, y0 = minPt.Y - margin, z0 = minPt.Z - margin;
        double x1 = maxPt.X + margin, y1 = maxPt.Y + margin, z1 = maxPt.Z + margin;
        for (int i = 0; i < surface.UCount; i++)
        {
            for (int j = 0; j < surface.VCount; j++)
            {
                Vec3 p = surface.ControlPoints[i, j];
                if (!double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z))
                    return false;
                if (p.X < x0 || p.X > x1 || p.Y < y0 || p.Y > y1 || p.Z < z0 || p.Z > z1)
                    return false;
            }
        }
        return true;
    }

    private static double SlotCrossToleranceRatio(BoundaryContinuityMetrics m, RailEdgeContinuity cont)
    {
        if (cont < RailEdgeContinuity.G1)
            return 0.0;

        double ratio = m.MaxTangentAngleDeg / 0.1;
        if (cont >= RailEdgeContinuity.G2 && m.MaxCurvatureAbsoluteError > FlatCurvatureAbsoluteTolerance)
        {
            double g2Ratio = m.MaxCurvatureAliasError / 0.05;
            if (m.MaxCurvatureAliasError >= 0.99)
                g2Ratio += m.MaxCurvatureAbsoluteError / 1.0e-4;
            ratio = System.Math.Max(ratio, g2Ratio);
        }
        return ratio;
    }

    private static double ComputeWorstToleranceScore(
        RailSolveResult result,
        RailEdgeContinuity[] effCont,
        double g0Tol,
        out bool uNeedsRefine,
        out bool vNeedsRefine)
    {
        double r0 = SlotToleranceRatio(result.Gen1Metrics, effCont[0], g0Tol);
        double r1 = SlotToleranceRatio(result.Gen2Metrics, effCont[1], g0Tol);
        double r2 = SlotToleranceRatio(result.Rail1Metrics, effCont[2], g0Tol);
        double r3 = SlotToleranceRatio(result.Rail2Metrics, effCont[3], g0Tol);
        double rInt = result.InteriorGenErrors.Count > 0 ? result.MaxInteriorGenError / g0Tol : 0.0;

        // Rail G1/G2 act along V; Gen G1/G2 act along U. Include cross-derivative failures on the opposite axis.
        double r0Cross = SlotCrossToleranceRatio(result.Gen1Metrics, effCont[0]);
        double r1Cross = SlotCrossToleranceRatio(result.Gen2Metrics, effCont[1]);
        double r2Cross = SlotCrossToleranceRatio(result.Rail1Metrics, effCont[2]);
        double r3Cross = SlotCrossToleranceRatio(result.Rail2Metrics, effCont[3]);

        uNeedsRefine = r2 > 1.0 || r3 > 1.0 || r0Cross > 1.0 || r1Cross > 1.0 || rInt > 1.0;
        vNeedsRefine = r0 > 1.0 || r1 > 1.0 || r2Cross > 1.0 || r3Cross > 1.0
            || (rInt > 1.0 && result.Surface != null && result.Surface.VSpans < MaxAutoInitialSpans);

        return System.Math.Max(rInt, System.Math.Max(System.Math.Max(r0, r1), System.Math.Max(r2, r3)));
    }

    private static double SlotToleranceRatio(BoundaryContinuityMetrics m, RailEdgeContinuity cont, double g0Tol)
    {
        if (cont == RailEdgeContinuity.Free)
            return 0.0;

        double ratio = m.MaxPositionError / g0Tol;
        if (cont >= RailEdgeContinuity.G1)
            ratio = System.Math.Max(ratio, m.MaxTangentAngleDeg / 0.1);
        if (cont >= RailEdgeContinuity.G2 && m.MaxCurvatureAbsoluteError > FlatCurvatureAbsoluteTolerance)
        {
            double g2Ratio = m.MaxCurvatureAliasError / 0.05;
            if (m.MaxCurvatureAliasError >= 0.99)
                g2Ratio += m.MaxCurvatureAbsoluteError / 1.0e-4;
            ratio = System.Math.Max(ratio, g2Ratio);
        }

        return ratio;
    }

    private static double FindWorstAxisParameter(
        BSplineSurfaceData surface,
        EdgeBoundaryInput? edgeA,
        SurfaceBoundarySide sideA,
        RailEdgeContinuity contA,
        EdgeBoundaryInput? edgeB,
        SurfaceBoundarySide sideB,
        RailEdgeContinuity contB,
        double g0Tol,
        out double worstRatio)
    {
        FindWorstBoundaryParameter(surface, edgeA, sideA, contA, g0Tol, out double rA, out double tA);
        FindWorstBoundaryParameter(surface, edgeB, sideB, contB, g0Tol, out double rB, out double tB);
        worstRatio = System.Math.Max(rA, rB);
        return rA >= rB ? tA : tB;
    }

    private static void FindWorstBoundaryParameter(
        BSplineSurfaceData surface,
        EdgeBoundaryInput? edge,
        SurfaceBoundarySide side,
        RailEdgeContinuity cont,
        double g0Tol,
        out double worstRatio,
        out double worstT)
    {
        worstRatio = -1.0;
        worstT = 0.5;
        if (cont == RailEdgeContinuity.Free || edge?.Samples == null || edge.Samples.Length == 0)
            return;

        var canonical = AlignCanonicalizer.ToCanonical(surface, side, out _);
        foreach (var sample in edge.Samples)
        {
            BSplineBasis.EvaluateSurface(
                canonical, sample.NormalizedU, 0.0,
                out Vec3 p, out Vec3 su, out Vec3 sv, out _, out _, out Vec3 svv);

            double ratio = Vec3.Distance(p, sample.Position) / g0Tol;

            if (cont >= RailEdgeContinuity.G1 && sample.HasSurface && sv.TryUnitize(out Vec3 unitDep))
            {
                double sinA = System.Math.Clamp(System.Math.Abs(Vec3.Dot(unitDep, sample.SurfaceNormal)), 0.0, 1.0);
                double tanDeg = System.Math.Asin(sinA) * (180.0 / System.Math.PI);
                if (Vec3.Dot(unitDep, sample.CrossTangent) < 0.0)
                    tanDeg = 180.0 - tanDeg;

                Vec3 bn = Vec3.Cross(su, sv);
                if (bn.TryUnitize(out Vec3 unitBn))
                {
                    if (Vec3.Dot(unitBn, sample.SurfaceNormal) < 0.0 && Vec3.Dot(unitDep, sample.CrossTangent) >= 0.0)
                        unitBn = -unitBn;
                    tanDeg = System.Math.Max(tanDeg, Vec3.AngleDegrees(unitBn, sample.SurfaceNormal));
                }

                ratio = System.Math.Max(ratio, tanDeg / 0.1);
            }

            if (cont >= RailEdgeContinuity.G2 && sample.HasSurface)
            {
                double svLenSq = sv.LengthSquared;
                if (svLenSq > 1e-12 && sv.ProjectOntoPlane(sample.SurfaceNormal).TryUnitize(out Vec3 tanDir))
                {
                    double kSurf = Vec3.Dot(svv, sample.SurfaceNormal) / svLenSq;
                    double kParent = sample.NormalCurvatureAlong(tanDir);
                    double absErr = System.Math.Abs(kSurf - kParent);
                    if (absErr > FlatCurvatureAbsoluteTolerance)
                    {
                        double sumMag = System.Math.Abs(kSurf) + System.Math.Abs(kParent);
                        double aliasErr = sumMag > 1e-6 ? System.Math.Clamp(absErr / sumMag, 0.0, 1.0) : 0.0;
                        ratio = System.Math.Max(ratio, aliasErr / 0.05);
                    }
                }
            }

            if (ratio > worstRatio)
            {
                worstRatio = ratio;
                worstT = System.Math.Clamp(sample.NormalizedU, 0.0, 1.0);
            }
        }
    }

    private static double ComputeInsertionKnot(double[] knots, int deg, double worstT, bool insertAtMidpoint)
    {
        int nCtrl = knots.Length - deg - 1;
        int span = BSplineBasis.FindSpan(nCtrl, deg, knots, worstT);

        // When worstT sits on an existing interior knot (common for interior generation curves),
        // split the wider adjacent span so refinement balances both sides symmetrically.
        if (span > deg && System.Math.Abs(worstT - knots[span]) <= 1e-4)
        {
            double leftWidth = knots[span] - knots[span - 1];
            double rightWidth = knots[span + 1] - knots[span];
            if (leftWidth >= rightWidth - 1e-9)
                span--;
        }

        double t0 = knots[span];
        double t1 = knots[span + 1];
        if (insertAtMidpoint)
            return 0.5 * (t0 + t1);

        double margin = 0.1 * (t1 - t0);
        return System.Math.Clamp(worstT, t0 + margin, t1 - margin);
    }

    private static double[] InsertSimpleKnot(double[] knots, double tNew)
    {
        var next = new double[knots.Length + 1];
        int i = 0;
        while (i < knots.Length && knots[i] <= tNew)
        {
            next[i] = knots[i];
            i++;
        }
        next[i] = tNew;
        while (i < knots.Length)
        {
            next[i + 1] = knots[i];
            i++;
        }
        return next;
    }

    private static void AddScalarTerm(
        int u,
        int v,
        double weight,
        Vec3[,] cps,
        int[,] varIndex,
        Vec3 normal,
        int[] termVar,
        double[] termCoeff,
        ref int termCount,
        ref double knownDotN)
    {
        if (System.Math.Abs(weight) <= 1e-15)
            return;

        int k = varIndex[u, v];
        if (k >= 0)
        {
            termVar[termCount] = k;
            termCoeff[termCount] = weight;
            termCount++;
        }
        else
        {
            knownDotN += weight * Vec3.Dot(cps[u, v], normal);
        }
    }

    private static void AccumulateNormalScalarEquation(
        double[,] h,
        double[] g,
        int[] termVar,
        double[] termCoeff,
        int termCount,
        Vec3 normal,
        double rhs,
        double weight)
    {
        double nx = normal.X;
        double ny = normal.Y;
        double nz = normal.Z;

        for (int a = 0; a < termCount; a++)
        {
            int ka = termVar[a];
            double ca = termCoeff[a];
            int ba = 3 * ka;
            double wa = weight * ca;

            g[ba] += wa * nx * rhs;
            g[ba + 1] += wa * ny * rhs;
            g[ba + 2] += wa * nz * rhs;

            for (int b = 0; b < termCount; b++)
            {
                int kb = termVar[b];
                double cb = termCoeff[b];
                int bb = 3 * kb;
                double wab = wa * cb;

                h[ba, bb] += wab * nx * nx;
                h[ba, bb + 1] += wab * nx * ny;
                h[ba, bb + 2] += wab * nx * nz;
                h[ba + 1, bb] += wab * ny * nx;
                h[ba + 1, bb + 1] += wab * ny * ny;
                h[ba + 1, bb + 2] += wab * ny * nz;
                h[ba + 2, bb] += wab * nz * nx;
                h[ba + 2, bb + 1] += wab * nz * ny;
                h[ba + 2, bb + 2] += wab * nz * nz;
            }
        }
    }

    private static void AccumulateProjectedAxisEquation(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        int[,] varIndex,
        ReadOnlySpan<int> idxU,
        ReadOnlySpan<int> idxV,
        ReadOnlySpan<double> coeff,
        Vec3 axis,
        double targetScalar,
        double weight)
    {
        var termVar = new int[idxU.Length];
        var termCoeff = new double[idxU.Length];
        int termCount = 0;
        double known = 0.0;

        for (int t = 0; t < idxU.Length; t++)
        {
            int k = varIndex[idxU[t], idxV[t]];
            if (k >= 0)
            {
                termVar[termCount] = k;
                termCoeff[termCount] = coeff[t];
                termCount++;
            }
            else
            {
                known += coeff[t] * Vec3.Dot(cps[idxU[t], idxV[t]], axis);
            }
        }

        if (termCount == 0)
            return;

        AccumulateNormalScalarEquation(h, g, termVar, termCoeff, termCount, axis, targetScalar - known, weight);
    }

    private static void AccumulateVectorEquation(
        double[,] h,
        double[] g,
        Vec3[,] cps,
        int[,] varIndex,
        ReadOnlySpan<int> idxU,
        ReadOnlySpan<int> idxV,
        ReadOnlySpan<double> coeff,
        Vec3 target,
        double weight)
    {
        Span<int> freeVars = stackalloc int[4];
        Span<double> freeCoeffs = stackalloc double[4];
        int freeCount = 0;
        Vec3 known = Vec3.Zero;

        for (int t = 0; t < idxU.Length; t++)
        {
            int k = varIndex[idxU[t], idxV[t]];
            if (k >= 0)
            {
                freeVars[freeCount] = k;
                freeCoeffs[freeCount] = coeff[t];
                freeCount++;
            }
            else
            {
                known += cps[idxU[t], idxV[t]] * coeff[t];
            }
        }

        if (freeCount == 0)
            return;

        Vec3 rhs = target - known;
        for (int a = 0; a < freeCount; a++)
        {
            int ba = 3 * freeVars[a];
            double wa = weight * freeCoeffs[a];
            g[ba] += wa * rhs.X;
            g[ba + 1] += wa * rhs.Y;
            g[ba + 2] += wa * rhs.Z;

            for (int b = 0; b < freeCount; b++)
            {
                int bb = 3 * freeVars[b];
                double wab = wa * freeCoeffs[b];
                h[ba, bb] += wab;
                h[ba + 1, bb + 1] += wab;
                h[ba + 2, bb + 2] += wab;
            }
        }
    }

    private static EdgeSample[] GetCollocationSamples(EdgeBoundaryInput edge, int targetCount)
    {
        var samples = edge.Samples;
        if (samples.Length <= targetCount)
            return samples;

        var res = new EdgeSample[targetCount];
        for (int i = 0; i < targetCount; i++)
        {
            double t = (double)i / (targetCount - 1);
            res[i] = EvaluateEdgeSample(edge, t);
        }
        return res;
    }

    private static EdgeSample EvaluateEdgeSample(EdgeBoundaryInput edge, double u)
    {
        var samples = edge.Samples;
        if (samples.Length == 1)
            return samples[0];

        u = System.Math.Clamp(u, 0.0, 1.0);
        int lo = 0;
        int hi = samples.Length - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) / 2;
            if (samples[mid].NormalizedU <= u)
                lo = mid;
            else
                hi = mid;
        }

        var s0 = samples[lo];
        var s1 = samples[hi];
        double du = s1.NormalizedU - s0.NormalizedU;
        double f = du > 1e-12 ? System.Math.Clamp((u - s0.NormalizedU) / du, 0.0, 1.0) : 0.0;

        Vec3 pos = Vec3.Lerp(s0.Position, s1.Position, f);
        Vec3 edgeTan = Vec3.Lerp(s0.EdgeTangent, s1.EdgeTangent, f).UnitizeOrDefault(s0.EdgeTangent);
        bool hasSurf = s0.HasSurface && s1.HasSurface;
        Vec3 crossTan = hasSurf ? Vec3.Lerp(s0.CrossTangent, s1.CrossTangent, f).UnitizeOrDefault(s0.CrossTangent) : Vec3.Zero;
        Vec3 normal = hasSurf ? Vec3.Lerp(s0.SurfaceNormal, s1.SurfaceNormal, f).UnitizeOrDefault(s0.SurfaceNormal) : Vec3.ZAxis;

        Vec3? isoDir = (s0.IsoCrossDirection.HasValue && s1.IsoCrossDirection.HasValue)
            ? Vec3.Lerp(s0.IsoCrossDirection.Value, s1.IsoCrossDirection.Value, f).UnitizeOrDefault(s0.IsoCrossDirection.Value)
            : (s0.IsoCrossDirection ?? s1.IsoCrossDirection);

        return new EdgeSample(
            NormalizedU: u,
            Position: pos,
            EdgeTangent: edgeTan,
            CrossTangent: crossTan,
            SurfaceNormal: normal,
            KappaEE: s0.KappaEE + (s1.KappaEE - s0.KappaEE) * f,
            KappaEC: s0.KappaEC + (s1.KappaEC - s0.KappaEC) * f,
            KappaCC: s0.KappaCC + (s1.KappaCC - s0.KappaCC) * f,
            HasSurface: hasSurf,
            CrossCurvatureRate: s0.CrossCurvatureRate + (s1.CrossCurvatureRate - s0.CrossCurvatureRate) * f,
            IsoCrossDirection: isoDir);
    }

    private static double[] ComputeGrevilleAbscissae(double[] knots, int deg, int nCtrl)
    {
        var g = new double[nCtrl];
        for (int i = 0; i < nCtrl; i++)
        {
            double sum = 0.0;
            for (int r = 1; r <= deg; r++)
                sum += knots[i + r];
            g[i] = sum / deg;
        }
        return g;
    }

    private static double ComputePatchScale(Vec3[,] cps)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;

        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                var p = cps[i, j];
                if (p.X < minX) minX = p.X;
                if (p.Y < minY) minY = p.Y;
                if (p.Z < minZ) minZ = p.Z;
                if (p.X > maxX) maxX = p.X;
                if (p.Y > maxY) maxY = p.Y;
                if (p.Z > maxZ) maxZ = p.Z;
            }
        }

        double dx = maxX - minX;
        double dy = maxY - minY;
        double dz = maxZ - minZ;
        return System.Math.Max(System.Math.Sqrt(dx * dx + dy * dy + dz * dz), 1e-3);
    }

    private static bool IsUniformClampedKnots(double[] knots, int deg, int spans)
    {
        if (knots.Length != deg + spans + deg + 1)
            return false;
        double[] uniform = BSplineBasis.CreateClampedUniformKnots(deg, spans);
        for (int i = 0; i < knots.Length; i++)
        {
            if (System.Math.Abs(knots[i] - uniform[i]) > 1e-9)
                return false;
        }
        return true;
    }

    private static double SmoothStepTaper(double u, double minVal)
    {
        u = System.Math.Clamp(u, 0.0, 1.0);
        double s = u * u * (3.0 - 2.0 * u);
        return minVal + (1.0 - minVal) * s;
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

    private static RailSolveResult Fail(string message) => new()
    {
        Success = false,
        ErrorMessage = message
    };
}
