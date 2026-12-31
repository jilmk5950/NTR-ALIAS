using System;
using System.Collections.Generic;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Solver;

/// <summary>
/// Paired normalized split station (U1 on Side 1, U2 on Side 2) representing an internal
/// parent-surface boundary seam in Alias-style Multiple Surfaces mode.
/// </summary>
public readonly record struct MultiPatchStation(double U1, double U2);

/// <summary>
/// Multi-surface Freeform Blend solver implementing Autodesk Alias 2026 Surface Structure semantics:
/// - Multiple Surfaces (grouped/joined patches matching parent boundaries)
/// - Bezier Surfaces (exact single-span Bezier decomposition via lossless knot insertion)
/// - Short Edge Tolerance (merges adjacent split stations closer than tolerance to eliminate sliver surfaces)
/// - Flow Control Interior (Free / Default / Perpendicular / Edge Align / Connect) with inter-patch G0/G1/G2 continuity.
/// </summary>
public static class MultiSurfaceBlendSolver
{
    /// <summary>
    /// Filters, sorts, and merges candidate internal split stations according to `shortEdgeTolerance`
    /// (Alias Short Edge Tolerance): any adjacent stations separated by less than `shortEdgeTolerance`
    /// on either Side 1 or Side 2 are merged so tiny sliver surfaces are never generated.
    /// Always returns monotonically increasing stations starting with (0, 0) and ending with (1, 1).
    /// </summary>
    public static List<MultiPatchStation> MergeShortSplitStations(
        IReadOnlyList<MultiPatchStation> rawInteriorStations,
        double side1Length,
        double side2Length,
        double shortEdgeTolerance)
    {
        double tol = System.Math.Max(shortEdgeTolerance, 1e-6);
        double len1 = System.Math.Max(side1Length, 1e-6);
        double len2 = System.Math.Max(side2Length, 1e-6);

        var sorted = new List<MultiPatchStation>();
        foreach (var st in rawInteriorStations)
        {
            if (st.U1 > 1e-6 && st.U1 < 1.0 - 1e-6 && st.U2 > 1e-6 && st.U2 < 1.0 - 1e-6)
                sorted.Add(st);
        }

        sorted.Sort((a, b) => (a.U1 + a.U2).CompareTo(b.U1 + b.U2));

        // Enforce strict monotonicity on both U1 and U2 before merging.
        var clean = new List<MultiPatchStation> { new(0.0, 0.0) };
        foreach (var st in sorted)
        {
            var prev = clean[^1];
            if (st.U1 <= prev.U1 + 1e-6 || st.U2 <= prev.U2 + 1e-6)
                continue;
            clean.Add(st);
        }
        clean.Add(new MultiPatchStation(1.0, 1.0));

        // Iteratively merge the shortest sub-interval violating shortEdgeTolerance.
        bool mergedAny = true;
        while (mergedAny && clean.Count > 2)
        {
            mergedAny = false;
            int worstSeg = -1;
            double worstLen = double.MaxValue;

            for (int k = 0; k < clean.Count - 1; k++)
            {
                double d1 = (clean[k + 1].U1 - clean[k].U1) * len1;
                double d2 = (clean[k + 1].U2 - clean[k].U2) * len2;
                double minD = System.Math.Min(d1, d2);
                if (minD < tol && minD < worstLen)
                {
                    worstLen = minD;
                    worstSeg = k;
                }
            }

            if (worstSeg >= 0)
            {
                mergedAny = true;
                if (worstSeg == 0)
                {
                    // Absorb near-start interior station into (0, 0).
                    clean.RemoveAt(1);
                }
                else if (worstSeg == clean.Count - 2)
                {
                    // Absorb near-end interior station into (1, 1).
                    clean.RemoveAt(clean.Count - 2);
                }
                else
                {
                    // Merge two interior stations into their midpoint.
                    var a = clean[worstSeg];
                    var b = clean[worstSeg + 1];
                    clean[worstSeg] = new MultiPatchStation(0.5 * (a.U1 + b.U1), 0.5 * (a.U2 + b.U2));
                    clean.RemoveAt(worstSeg + 1);
                }
            }
        }

        return clean;
    }

    /// <summary>
    /// Solves a Multiple Surfaces Freeform Blend producing 1 or more joined patches with
    /// inter-patch continuity metrics.
    /// </summary>
    public static BlendSolveResult SolveMultiple(
        EdgeBoundaryInput fullSide1,
        EdgeBoundaryInput fullSide2,
        IReadOnlyList<MultiPatchStation> mergedStations,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs,
        BlendParameters parameters,
        double positionTolerance = 0.001)
    {
        int segmentCount = System.Math.Max(1, mergedStations.Count - 1);

        // Extract normalized interior split fractions along the unified chain [0, 1].
        var splitFracs = new List<double>();
        for (int k = 1; k < mergedStations.Count - 1; k++)
            splitFracs.Add(0.5 * (mergedStations[k].U1 + mergedStations[k].U2));

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(
            BlendOutputType.MultipleSurfaces, parameters.BezierSurfaces);

        // Path A: Interior = Free (or single segment split into Bezier spans).
        // Solves ONE smooth multi-span surface across the entire chain and losslessly splits at the
        // exact interior seams (and optional Bezier spans), guaranteeing exact machine-zero inter-patch G0/G1/G2!
        if (parameters.InteriorFlow == InteriorFlowMode.Free ||
            perPatchInputs is null || perPatchInputs.Count <= 1)
        {
            int targetUSpans = parameters.ExplicitControl
                ? System.Math.Clamp(parameters.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans)
                : System.Math.Clamp(segmentCount, 1, SingleSpanBlendSolver.MaxExplicitSpans);
            if (segmentCount > 1)
                targetUSpans = System.Math.Clamp(System.Math.Max(targetUSpans, segmentCount), 1, SingleSpanBlendSolver.MaxExplicitSpans);

            int targetUDeg = parameters.ExplicitControl
                ? System.Math.Clamp(parameters.UDegree, 1, 9)
                : SingleSpanBlendSolver.InferAutoUDegree(fullSide1, fullSide2);
            int targetVDeg = parameters.ExplicitControl
                ? parameters.VDegree
                : parameters.MinimumVDegree(
                    Array.Exists(fullSide1.Samples, s => s.HasSurface),
                    Array.Exists(fullSide2.Samples, s => s.HasSurface));
            int targetVSpans = parameters.ExplicitControl
                ? System.Math.Clamp(parameters.VSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans)
                : 1;

            BlendSolveResult unified;
            bool bakedSplitFracs = false;
            if (!parameters.ExplicitControl)
            {
                if (effectiveBezier &&
                    parameters.CustomCvOffsets is not { Count: > 0 } &&
                    parameters.BlendControl != BlendControlMode.Custom)
                {
                    // Mode R5: Pin parent segment seams directly inside the native adaptive C2 Bezier knot vector
                    // so multi-face chains never fall back to rigid simple-knot B-splines + post-shattering.
                    unified = SingleSpanBlendSolver.SolveAutoAdaptiveC2Bezier(
                        fullSide1, fullSide2,
                        parameters with { OutputType = BlendOutputType.MultipleSurfaces },
                        referenceMeanChord: null,
                        positionTolerance: positionTolerance,
                        baseUDegree: targetUDeg,
                        baseVDegree: targetVDeg,
                        baseVSpans: 1,
                        mandatoryBreaks: splitFracs);
                    bakedSplitFracs = true;
                }
                else
                {
                    unified = SingleSpanBlendSolver.SolveAutoRefined(
                        fullSide1, fullSide2, parameters, referenceMeanChord: null,
                        positionTolerance: positionTolerance,
                        minUSpans: System.Math.Max(1, segmentCount),
                        baseUDegree: targetUDeg,
                        baseVDegree: targetVDeg,
                        baseVSpans: 1);
                }
            }
            else if (effectiveBezier && targetUSpans > 1 && targetUDeg >= 4 &&
                     parameters.CustomCvOffsets is not { Count: > 0 } &&
                     parameters.BlendControl != BlendControlMode.Custom)
            {
                // Mode R6: Pin parent seams and optimize any remaining free C2 Bezier breaks without extra sliver splits.
                var unifiedParams = parameters with
                {
                    ExplicitControl = true,
                    OutputType = BlendOutputType.MultipleSurfaces,
                    SurfaceStructure = BlendSurfaceStructure.ExplicitMultiSpan,
                    UDegree = targetUDeg,
                    USpans = targetUSpans,
                    VDegree = targetVDeg,
                    VSpans = targetVSpans
                };
                unified = SingleSpanBlendSolver.SolveExplicitOptimizedC2Bezier(
                    fullSide1, fullSide2, unifiedParams,
                    referenceMeanChord: null,
                    positionTolerance: positionTolerance,
                    uDegree: targetUDeg,
                    uSpans: targetUSpans,
                    vDegree: targetVDeg,
                    vSpans: targetVSpans,
                    mandatoryBreaks: splitFracs);
                bakedSplitFracs = true;
            }
            else
            {
                var unifiedParams = parameters with
                {
                    ExplicitControl = true,
                    OutputType = BlendOutputType.MultipleSurfaces,
                    SurfaceStructure = targetUSpans > 1 ? BlendSurfaceStructure.ExplicitMultiSpan : BlendSurfaceStructure.SingleSpanBezier,
                    UDegree = targetUDeg,
                    USpans = targetUSpans,
                    VDegree = targetVDeg,
                    VSpans = targetVSpans
                };
                unified = SingleSpanBlendSolver.Solve(fullSide1, fullSide2, unifiedParams, positionTolerance: positionTolerance);
            }

            List<BSplineSurfaceData> uPatches = (!bakedSplitFracs && splitFracs.Count > 0)
                ? BSplineBasis.SplitSurfaceU(unified.Surface, splitFracs)
                : new List<BSplineSurfaceData> { unified.Surface };

            if (effectiveBezier)
            {
                var uBezier = new List<BSplineSurfaceData>();
                foreach (var patch in uPatches)
                    uBezier.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(patch));
                uPatches = uBezier;
            }

            // Measure U-seam continuity across consecutive U-strips before lossless V-decomposition.
            var interMetrics = uPatches.Count > 1 ? MeasureInterPatchContinuity(uPatches) : null;

            List<BSplineSurfaceData> patches = uPatches;
            if (effectiveBezier)
            {
                var uvBezier = new List<BSplineSurfaceData>();
                foreach (var patch in uPatches)
                    uvBezier.AddRange(BSplineBasis.DecomposeSurfaceVToBezier(patch));
                patches = uvBezier;
            }

            return new BlendSolveResult
            {
                Surface = patches[0],
                PatchSurfaces = patches,
                EffectiveUDegree = patches[0].UDegree,
                EffectiveUSpans = patches[0].USpans,
                EffectiveVDegree = patches[0].VDegree,
                EffectiveVSpans = patches[0].VSpans,
                UsedExactCvSide1 = unified.UsedExactCvSide1,
                UsedExactCvSide2 = unified.UsedExactCvSide2,
                Side1Metrics = unified.Side1Metrics,
                Side2Metrics = unified.Side2Metrics,
                InterPatchMetrics = interMetrics,
                // Base CV snapshot only matches PatchSurfaces[0] when the unified surface was not split.
                BaseControlPoints = patches.Count == 1 ? unified.BaseControlPoints : null
            };
        }

        // Path B: Explicit Interior Flow Control (Default / Perpendicular / Edge Align / Connect).
        // Solves each parent-boundary sub-patch with explicit seam flow alignment, then couples
        // adjacent patches across internal seams for smooth G0/G1 continuity!
        EdgeAlignMode interiorAlign = MapInteriorMode(parameters.InteriorFlow);
        var rawPatches = new List<BSplineSurfaceData>(perPatchInputs.Count);
        var patchResults = new List<BlendSolveResult>(perPatchInputs.Count);
        bool isCustomVsr = parameters.BlendControl == BlendControlMode.Custom;
        bool stationsMatchPatches = mergedStations.Count == perPatchInputs.Count + 1;

        // Compute one unified chain meanChord so adjacent narrow/wide sub-patches share consistent
        // cross-section arm scaling and proportional crown height across internal seams.
        double globalMeanChord = 0.0;
        int fullN = System.Math.Min(fullSide1.Samples.Length, fullSide2.Samples.Length);
        for (int s = 0; s < fullN; s++)
            globalMeanChord += Vec3.Distance(fullSide1.Samples[s].Position, fullSide2.Samples[s].Position);
        globalMeanChord = fullN > 0 ? System.Math.Max(globalMeanChord / fullN, 1e-6) : 1.0;

        int totalExplicitUSpans = parameters.ExplicitControl
            ? System.Math.Max(perPatchInputs.Count, System.Math.Clamp(parameters.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans))
            : perPatchInputs.Count;
        int baseSegUSpans = totalExplicitUSpans / perPatchInputs.Count;
        int remSegUSpans = totalExplicitUSpans % perPatchInputs.Count;

        for (int k = 0; k < perPatchInputs.Count; k++)
        {
            var (sub1, sub2) = perPatchInputs[k];
            int segUSpans = parameters.ExplicitControl
                ? System.Math.Max(1, baseSegUSpans + (k < remSegUSpans ? 1 : 0))
                : 1;
            int segVSpans = parameters.ExplicitControl
                ? System.Math.Clamp(parameters.VSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans)
                : 1;
            var subParams = parameters with
            {
                OutputType = BlendOutputType.MultipleSurfaces,
                StartAlign = k == 0 ? parameters.StartAlign : interiorAlign,
                EndAlign = k == perPatchInputs.Count - 1 ? parameters.EndAlign : interiorAlign,
                SurfaceStructure = (parameters.ExplicitControl && (segUSpans > 1 || segVSpans > 1))
                    ? BlendSurfaceStructure.ExplicitMultiSpan
                    : BlendSurfaceStructure.SingleSpanBezier,
                USpans = segUSpans,
                VSpans = segVSpans
            };

            if (isCustomVsr)
                subParams = MapCustomParamsToSubPatch(subParams, parameters, mergedStations, k, stationsMatchPatches);

            var res = SingleSpanBlendSolver.Solve(
                sub1, sub2, subParams,
                referenceMeanChord: globalMeanChord,
                positionTolerance: positionTolerance);
            patchResults.Add(res);
            rawPatches.Add(res.Surface);
        }

        // Couple adjacent patches across internal seams (exact G0 + smooth G1 when parents are tangent).
        int effC1 = Array.Exists(fullSide1.Samples, s => s.HasSurface) ? (int)parameters.Side1Continuity : 0;
        int effC2 = Array.Exists(fullSide2.Samples, s => s.HasSurface) ? (int)parameters.Side2Continuity : 0;
        CoupleAdjacentPatches(rawPatches, perPatchInputs, effC1, effC2);

        // Optional Bezier decomposition: decompose U first so U-seam continuity metrics compare adjacent U strips,
        // then losslessly decompose V so every output patch is strictly 1x1 single-span Bezier.
        var uChainPatches = new List<BSplineSurfaceData>();
        if (parameters.BezierSurfaces)
        {
            foreach (var p in rawPatches)
                uChainPatches.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(p));
        }
        else
        {
            uChainPatches = rawPatches;
        }

        // Re-evaluate worst-case boundary metrics across all coupled sub-patches.
        var worstS1 = new BoundaryContinuityMetrics();
        var worstS2 = new BoundaryContinuityMetrics();
        for (int k = 0; k < rawPatches.Count; k++)
        {
            var (m1, m2) = ContinuityAnalyzer.Analyze(rawPatches[k], perPatchInputs[k].Side1.Samples, perPatchInputs[k].Side2.Samples);
            worstS1 = CombineWorstMetrics(worstS1, m1);
            worstS2 = CombineWorstMetrics(worstS2, m2);
        }

        var inter = uChainPatches.Count > 1 ? MeasureInterPatchContinuity(uChainPatches) : null;

        List<BSplineSurfaceData> finalPatches = uChainPatches;
        if (parameters.BezierSurfaces)
        {
            finalPatches = new List<BSplineSurfaceData>();
            foreach (var p in uChainPatches)
                finalPatches.AddRange(BSplineBasis.DecomposeSurfaceVToBezier(p));
        }

        return new BlendSolveResult
        {
            Surface = finalPatches[0],
            PatchSurfaces = finalPatches,
            EffectiveUDegree = finalPatches[0].UDegree,
            EffectiveUSpans = finalPatches[0].USpans,
            EffectiveVDegree = finalPatches[0].VDegree,
            EffectiveVSpans = finalPatches[0].VSpans,
            UsedExactCvSide1 = patchResults.TrueForAll(r => r.UsedExactCvSide1),
            UsedExactCvSide2 = patchResults.TrueForAll(r => r.UsedExactCvSide2),
            Side1Metrics = worstS1,
            Side2Metrics = worstS2,
            InterPatchMetrics = inter
        };
    }

    private static EdgeAlignMode MapInteriorMode(InteriorFlowMode mode) => mode switch
    {
        InteriorFlowMode.Default => EdgeAlignMode.Default,
        InteriorFlowMode.Perpendicular => EdgeAlignMode.Perpendicular,
        InteriorFlowMode.Edge => EdgeAlignMode.Edge,
        InteriorFlowMode.Connect => EdgeAlignMode.ConnectEnds,
        _ => EdgeAlignMode.Default
    };

    /// <summary>
    /// Maps global Custom (VSR) corner angles and Start/Mid/End scale stations onto sub-patch k's local [0, 1]
    /// domain so multi-patch Custom blends vary smoothly across seams (no sawtooth repetition per patch).
    /// Single-surface CV offsets are suppressed because their grid indices do not apply per sub-patch.
    /// </summary>
    private static BlendParameters MapCustomParamsToSubPatch(
        BlendParameters subParams,
        BlendParameters global,
        IReadOnlyList<MultiPatchStation> stations,
        int k,
        bool stationsMatchPatches)
    {
        double u1a = stationsMatchPatches ? stations[k].U1 : 0.0;
        double u1b = stationsMatchPatches ? stations[k + 1].U1 : 1.0;
        double u2a = stationsMatchPatches ? stations[k].U2 : 0.0;
        double u2b = stationsMatchPatches ? stations[k + 1].U2 : 1.0;

        static double Lerp(double a, double b, double t) => a + (b - a) * t;
        static double Q(double u, double s0, double sm, double s1) =>
            SingleSpanBlendSolver.EvalQuadraticStationScale(u, s0, sm, s1);

        return subParams with
        {
            CustomSide1StartAngleDeg = Lerp(global.CustomSide1StartAngleDeg, global.CustomSide1EndAngleDeg, u1a),
            CustomSide1EndAngleDeg = Lerp(global.CustomSide1StartAngleDeg, global.CustomSide1EndAngleDeg, u1b),
            CustomSide2StartAngleDeg = Lerp(global.CustomSide2StartAngleDeg, global.CustomSide2EndAngleDeg, u2a),
            CustomSide2EndAngleDeg = Lerp(global.CustomSide2StartAngleDeg, global.CustomSide2EndAngleDeg, u2b),
            CustomSide1StartScale = Q(u1a, global.CustomSide1StartScale, global.CustomSide1MidScale, global.CustomSide1EndScale),
            CustomSide1MidScale = Q(0.5 * (u1a + u1b), global.CustomSide1StartScale, global.CustomSide1MidScale, global.CustomSide1EndScale),
            CustomSide1EndScale = Q(u1b, global.CustomSide1StartScale, global.CustomSide1MidScale, global.CustomSide1EndScale),
            CustomSide2StartScale = Q(u2a, global.CustomSide2StartScale, global.CustomSide2MidScale, global.CustomSide2EndScale),
            CustomSide2MidScale = Q(0.5 * (u2a + u2b), global.CustomSide2StartScale, global.CustomSide2MidScale, global.CustomSide2EndScale),
            CustomSide2EndScale = Q(u2b, global.CustomSide2StartScale, global.CustomSide2MidScale, global.CustomSide2EndScale),
            CustomCvOffsets = null,
            CustomCvGridUCount = 0,
            CustomCvGridVCount = 0
        };
    }

    /// <summary>
    /// Enforces exact G0 seam matching and smooth G1 tangent collinearity across adjacent sub-patches
    /// when the underlying parent boundary chains are tangent-continuous across the seam.
    /// Only rows constrained by parent continuity (1..c1 and last-c2..last-1) preserve their parent normal height;
    /// the seam CV is then re-placed on the line between its neighbors so Seam G1 collinearity stays exact.
    /// </summary>
    private static void CoupleAdjacentPatches(
        List<BSplineSurfaceData> patches,
        IReadOnlyList<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)> inputs,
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

            // Check whether parent boundary tangents across the seam are tangent-continuous (< 5 deg).
            Vec3 s1LeftTan = inputs[k].Side1.Samples[^1].EdgeTangent;
            Vec3 s1RightTan = inputs[k + 1].Side1.Samples[0].EdgeTangent;
            Vec3 s2LeftTan = inputs[k].Side2.Samples[^1].EdgeTangent;
            Vec3 s2RightTan = inputs[k + 1].Side2.Samples[0].EdgeTangent;
            bool smoothSeam = Vec3.AngleDegrees(s1LeftTan, s1RightTan) <= 5.0
                && Vec3.AngleDegrees(s2LeftTan, s2RightTan) <= 5.0;

            double uLeftNeighbor = GrevilleAt(left.UKnots, left.UDegree, lLast - 1);
            double uRightNeighbor = GrevilleAt(right.UKnots, right.UDegree, 1);

            for (int j = 0; j < vCount; j++)
            {
                // Exact G0 seam position (endpoints j=0 and j=vCount-1 already coincide on parent boundaries).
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
                        SampleNormalNearU(inputs[k].Side1.Samples, uLeftNeighbor));
                    targetR = PreserveNormalHeight(origR, targetR, right.ControlPoints[1, 0],
                        SampleNormalNearU(inputs[k + 1].Side1.Samples, uRightNeighbor));
                }
                else if (side2Row)
                {
                    targetL = PreserveNormalHeight(origL, targetL, left.ControlPoints[lLast - 1, lastV],
                        SampleNormalNearU(inputs[k].Side2.Samples, uLeftNeighbor));
                    targetR = PreserveNormalHeight(origR, targetR, right.ControlPoints[1, lastV],
                        SampleNormalNearU(inputs[k + 1].Side2.Samples, uRightNeighbor));
                }

                left.ControlPoints[lLast - 1, j] = targetL;
                right.ControlPoints[1, j] = targetR;

                if (side1Row || side2Row)
                {
                    // Re-place seam CV on the segment targetL -> targetR (same arm-length ratio) for exact Seam G1.
                    double t = lenL / (lenL + lenR);
                    Vec3 newSeam = targetL + (targetR - targetL) * t;
                    left.ControlPoints[lLast, j] = newSeam;
                    right.ControlPoints[0, j] = newSeam;
                }
            }
        }
    }

    private static double GrevilleAt(double[] knots, int degree, int index)
    {
        double sum = 0.0;
        for (int r = 1; r <= degree; r++)
            sum += knots[index + r];
        return sum / degree;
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

    /// <summary>
    /// Evaluates worst-case inter-patch G0 position, G1 normal angle, and G2 normal curvature difference
    /// along all internal seams between consecutive patches.
    /// </summary>
    public static BoundaryContinuityMetrics MeasureInterPatchContinuity(IReadOnlyList<BSplineSurfaceData> patches)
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
                BSplineBasis.EvaluateSurface(left, 1.0, v, out Vec3 pL, out Vec3 suL, out Vec3 svL, out Vec3 suuL, out _, out _);
                BSplineBasis.EvaluateSurface(right, 0.0, v, out Vec3 pR, out Vec3 suR, out Vec3 svR, out Vec3 suuR, out _, out _);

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

    private static BoundaryContinuityMetrics CombineWorstMetrics(BoundaryContinuityMetrics a, BoundaryContinuityMetrics b)
    {
        return new BoundaryContinuityMetrics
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
    }
}
