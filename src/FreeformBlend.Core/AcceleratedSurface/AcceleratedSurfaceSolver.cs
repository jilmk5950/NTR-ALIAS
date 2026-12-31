using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;

namespace FreeformBlend.Core.AcceleratedSurface;

/// <summary>
/// Thin pure-C# adapter for Alias 2026.1 Accelerated Surface that converts offset-boundary and
/// normal-lifted input curves into a (Side1 = G1/G2/G3, Side2 = G0) pair and delegates solving
/// directly to <see cref="SingleSpanBlendSolver"/>, <see cref="MultiSurfaceBlendSolver"/>, and
/// <see cref="EdgeAligner"/>. Closed C2-periodic loops retain a compact periodic B-Spline path.
/// Guarantees strict non-rational output (Weights == null) and zero RhinoCommon dependencies.
/// </summary>
public static class AcceleratedSurfaceSolver
{
    private const int MaxAutoUSpans = 32;
    private const double MinFirstStation = 0.05;
    private const double MinStationStep = 0.03;

    private static readonly int[] AutoUSpanProbes = { 2, 4, 8, 12, 16, 24 };

    /// <summary>
    /// Computes strictly monotone normalized V station parameters t[0..vCount-1] with t[0] = 0 and t[vCount-1] = 1.
    /// - At formFactor == 1.0: exact uniform spacing t[k] = k / (vCount - 1).
    /// - At formFactor &gt; 1.0: pushes interior stations toward 1.0 (flatter lead-in, tighter acceleration at input edge).
    /// - At formFactor &lt; 1.0: pulls interior stations toward 0.0 (earlier, gentler acceleration).
    /// </summary>
    public static double[] ComputeNormalizedVStations(int vCount, int continuityOrder, double formFactor)
    {
        if (vCount < 2)
            throw new ArgumentOutOfRangeException(nameof(vCount), "vCount must be >= 2.");

        _ = continuityOrder;
        var t = new double[vCount];
        t[0] = 0.0;
        t[vCount - 1] = 1.0;

        if (vCount == 2)
            return t;

        double ff = System.Math.Clamp(formFactor, 0.1, 2.0);
        int intervals = vCount - 1;

        if (System.Math.Abs(ff - 1.0) < 1e-12)
        {
            for (int k = 1; k < intervals; k++)
                t[k] = (double)k / intervals;
            return t;
        }

        double exponent = System.Math.Pow(0.55, ff - 1.0);
        for (int k = 1; k < intervals; k++)
        {
            double u = (double)k / intervals;
            t[k] = System.Math.Pow(u, exponent);
        }

        double maxFeasibleStep = 0.5 / intervals;
        double minFirst = System.Math.Min(MinFirstStation, maxFeasibleStep);
        double minStep = System.Math.Min(MinStationStep, maxFeasibleStep);

        if (t[1] < minFirst)
            t[1] = minFirst;

        for (int k = 2; k < intervals; k++)
        {
            double lower = t[k - 1] + minStep;
            if (t[k] < lower)
                t[k] = lower;
        }

        for (int k = intervals - 1; k >= 1; k--)
        {
            double upper = t[k + 1] - minStep;
            if (t[k] > upper)
                t[k] = upper;
        }

        return t;
    }

    public static AcceleratedSurfaceSolveResult Solve(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance = 1e-3)
    {
        ArgumentNullException.ThrowIfNull(input);
        ArgumentNullException.ThrowIfNull(parameters);

        if (parameters.OutputType == BlendOutputType.MultipleSurfaces && input.AtomicSegments is { Count: > 0 })
            return Solve(input.AtomicSegments, parameters, positionTolerance);

        var patches = SolveSegmentPatches(input, parameters, positionTolerance);
        return AggregateResult(patches);
    }

    public static AcceleratedSurfaceSolveResult Solve(
        IReadOnlyList<AcceleratedSurfaceSegmentInput> inputs,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance = 1e-3)
    {
        ArgumentNullException.ThrowIfNull(inputs);
        ArgumentNullException.ThrowIfNull(parameters);

        if (inputs.Count == 0)
            throw new ArgumentException("At least one segment input is required.", nameof(inputs));

        if (inputs.Count == 1)
            return AggregateResult(SolveSegmentPatches(inputs[0], parameters, positionTolerance));

        bool anyClosed = false;
        for (int i = 0; i < inputs.Count; i++)
        {
            ValidateInput(inputs[i]);
            if (inputs[i].IsClosedLoop && inputs[i].IsC2ContinuousAtSeam)
            {
                anyClosed = true;
                break;
            }
        }

        if (!anyClosed)
            return SolveMultipleOpenSegments(inputs, parameters, positionTolerance);

        var allPatches = new List<AcceleratedSurfacePatchResult>(inputs.Count);
        for (int i = 0; i < inputs.Count; i++)
            allPatches.AddRange(SolveSegmentPatches(inputs[i], parameters, positionTolerance));

        return AggregateResult(allPatches);
    }

    private static List<AcceleratedSurfacePatchResult> SolveSegmentPatches(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance)
    {
        ValidateInput(input);

        if (input.IsClosedLoop && input.IsC2ContinuousAtSeam)
            return SolveClosedLoopPatches(input, parameters, positionTolerance);

        return SolveSingleOpenSegment(input, parameters, positionTolerance);
    }

    private static List<AcceleratedSurfacePatchResult> SolveSingleOpenSegment(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance)
    {
        BuildBlendBoundaryPair(input, parameters, out var side1, out var side2, out _);
        bool isMultiple = parameters.OutputType == BlendOutputType.MultipleSurfaces;
        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        BlendParameters blendParams = BuildBlendParameters(parameters, isMultipleSurfaces: isMultiple);

        bool hasBreakFracs = isMultiple && input.SegmentBreakFractions is { Length: > 0 };
        bool bakedBreakFracs = false;
        BlendSolveResult blendRes;
        if (effectiveBezier && hasBreakFracs)
        {
            if (!blendParams.ExplicitControl)
            {
                blendRes = SingleSpanBlendSolver.SolveAutoAdaptiveC2Bezier(
                    side1, side2, blendParams, referenceMeanChord: null, positionTolerance: positionTolerance,
                    baseUDegree: SingleSpanBlendSolver.InferAutoUDegree(side1, side2),
                    baseVDegree: blendParams.VDegree, baseVSpans: 1,
                    mandatoryBreaks: input.SegmentBreakFractions);
                bakedBreakFracs = true;
            }
            else if (blendParams.UDegree >= 4 && (blendParams.USpans > 1 || input.SegmentBreakFractions!.Length > 0))
            {
                blendRes = SingleSpanBlendSolver.SolveExplicitOptimizedC2Bezier(
                    side1, side2, blendParams, referenceMeanChord: null, positionTolerance: positionTolerance,
                    uDegree: blendParams.UDegree, uSpans: blendParams.USpans,
                    vDegree: blendParams.VDegree, vSpans: blendParams.VSpans,
                    mandatoryBreaks: input.SegmentBreakFractions);
                bakedBreakFracs = true;
            }
            else
            {
                blendRes = SingleSpanBlendSolver.Solve(
                    side1, side2, blendParams, referenceMeanChord: null, positionTolerance: positionTolerance);
            }
        }
        else
        {
            blendRes = SingleSpanBlendSolver.Solve(
                side1, side2, blendParams, referenceMeanChord: null, positionTolerance: positionTolerance);
        }

        var splitSurfaces = (!bakedBreakFracs && isMultiple && input.SegmentBreakFractions is { Length: > 0 })
            ? BSplineBasis.SplitSurfaceU(blendRes.Surface, input.SegmentBreakFractions)
            : new List<BSplineSurfaceData> { blendRes.Surface };

        var finalSurfaces = new List<BSplineSurfaceData>(splitSurfaces.Count);
        foreach (var surf in splitSurfaces)
        {
            if (effectiveBezier && (surf.USpans > 1 || surf.VSpans > 1))
                finalSurfaces.AddRange(BSplineBasis.DecomposeSurfaceUVToBezier(surf));
            else
                finalSurfaces.Add(surf);
        }

        var patches = new List<AcceleratedSurfacePatchResult>(finalSurfaces.Count);
        for (int p = 0; p < finalSurfaces.Count; p++)
        {
            patches.Add(new AcceleratedSurfacePatchResult
            {
                Surface = EnsureNonRational(finalSurfaces[p]),
                SegmentIndex = input.SegmentIndex,
                OffsetContinuityMetrics = blendRes.Side1Metrics,
                MaxInputEdgeG0Error = blendRes.Side2Metrics.MaxPositionError,
                HasSelfIntersectionWarning = input.HasSelfIntersection
            });
        }

        return patches;
    }

    private static AcceleratedSurfaceSolveResult SolveMultipleOpenSegments(
        IReadOnlyList<AcceleratedSurfaceSegmentInput> inputs,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance)
    {
        int segCount = inputs.Count;
        var perPatchInputs = new List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>(segCount);

        double chordSum = 0.0;
        int chordSamples = 0;
        for (int k = 0; k < segCount; k++)
        {
            BuildBlendBoundaryPair(inputs[k], parameters, out var sub1, out var sub2, out _);
            perPatchInputs.Add((sub1, sub2));

            int sCount = System.Math.Min(sub1.Samples.Length, sub2.Samples.Length);
            for (int i = 0; i < sCount; i++)
            {
                chordSum += Vec3.Distance(sub1.Samples[i].Position, sub2.Samples[i].Position);
                chordSamples++;
            }
        }

        double globalMeanChord = chordSamples > 0 ? System.Math.Max(chordSum / chordSamples, 1e-6) : 1.0;
        bool isClosedChain = segCount >= 2 &&
            Vec3.Distance(perPatchInputs[^1].Side1.Samples[^1].Position, perPatchInputs[0].Side1.Samples[0].Position)
            <= System.Math.Max(globalMeanChord * 1e-2, 1e-2);

        BlendParameters blendParams = BuildBlendParameters(parameters, isMultipleSurfaces: true);
        var rawSurfaces = new List<BSplineSurfaceData>(segCount);

        for (int k = 0; k < segCount; k++)
        {
            var (sub1, sub2) = perPatchInputs[k];
            var subParams = blendParams with
            {
                StartAlign = (!isClosedChain && k == 0) ? blendParams.StartAlign : EdgeAlignMode.Default,
                EndAlign = (!isClosedChain && k == segCount - 1) ? blendParams.EndAlign : EdgeAlignMode.Default,
                OutputType = parameters.OutputType
            };

            BlendSolveResult res = SingleSpanBlendSolver.Solve(
                sub1, sub2, subParams, referenceMeanChord: globalMeanChord, positionTolerance: positionTolerance);
            rawSurfaces.Add(EnsureNonRational(res.Surface));
        }

        // Enforce exact G0 position match along shared seam columns ONLY (do not average unit tangents
        // across tiny fillet arcs and long straight edges, which kicks straight-edge interior CVs).
        RibbonStructureEngine.CoupleG0SeamColumns(rawSurfaces, isClosedChain);

        var patches = new List<AcceleratedSurfacePatchResult>(segCount);
        for (int k = 0; k < segCount; k++)
        {
            var seg = inputs[k];
            var (sub1, sub2) = perPatchInputs[k];
            var baseSurf = rawSurfaces[k];

            var metrics = ContinuityAnalyzer.AnalyzeSingleBoundary(
                baseSurf, sub1.Samples, SurfaceBoundarySide.SouthVMin);
            double inputG0 = ComputeMaxRowG0Error(baseSurf, sub2.Samples, v: 1.0);

            bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
            var decomposed = (effectiveBezier && (baseSurf.USpans > 1 || baseSurf.VSpans > 1))
                ? BSplineBasis.DecomposeSurfaceUVToBezier(baseSurf)
                : new List<BSplineSurfaceData> { baseSurf };

            foreach (var d in decomposed)
            {
                patches.Add(new AcceleratedSurfacePatchResult
                {
                    Surface = EnsureNonRational(d),
                    SegmentIndex = seg.SegmentIndex,
                    OffsetContinuityMetrics = metrics,
                    MaxInputEdgeG0Error = inputG0,
                    HasSelfIntersectionWarning = seg.HasSelfIntersection
                });
            }
        }

        return AggregateResult(patches);
    }

    private static void BuildBlendBoundaryPair(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters,
        out EdgeBoundaryInput side1,
        out EdgeBoundaryInput side2,
        out Vec3[] targetLastRow)
    {
        var offsetSamples = input.OffsetBoundarySamples;
        var inputSamples = input.InputCurveSamples;
        int n = offsetSamples.Length;

        var side2Samples = new EdgeSample[n];
        targetLastRow = new Vec3[n];

        for (int i = 0; i < n; i++)
        {
            var e0 = offsetSamples[i];
            var eIn = inputSamples[i];
            Vec3 nIn = eIn.SurfaceNormal.UnitizeOrDefault(e0.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis));
            Vec3 qLast = eIn.Position + nIn * parameters.NormalDistance;
            targetLastRow[i] = qLast;

            Vec3 backCross = (e0.Position - qLast).UnitizeOrDefault(-e0.CrossTangent);
            side2Samples[i] = new EdgeSample(
                NormalizedU: e0.NormalizedU,
                Position: qLast,
                EdgeTangent: eIn.EdgeTangent,
                CrossTangent: backCross,
                SurfaceNormal: nIn,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: false,
                CrossCurvatureRate: 0.0);
        }

        Vec3? adjStart = (parameters.StartFlow == AcceleratedFlowMode.EdgeAlign && input.StartAlignedDirection.HasValue)
            ? TrySanitizeAlignedDirection(input.StartAlignedDirection.Value, offsetSamples[0], inputSamples[0])
            : null;
        Vec3? adjEnd = (parameters.EndFlow == AcceleratedFlowMode.EdgeAlign && input.EndAlignedDirection.HasValue)
            ? TrySanitizeAlignedDirection(input.EndAlignedDirection.Value, offsetSamples[^1], inputSamples[^1])
            : null;

        side1 = new EdgeBoundaryInput
        {
            Samples = offsetSamples,
            UntrimmedStrip = null,
            ExactCurve = TryBuildCollinearExactCurve(offsetSamples),
            AdjacentStartTangent = adjStart,
            AdjacentEndTangent = adjEnd
        };

        side2 = new EdgeBoundaryInput
        {
            Samples = side2Samples,
            UntrimmedStrip = null,
            ExactCurve = TryBuildCollinearExactCurve(side2Samples)
        };
    }

    private static ExactBoundaryCurve? TryBuildCollinearExactCurve(EdgeSample[] samples)
    {
        if (samples.Length < 2)
            return null;

        Vec3 p0 = samples[0].Position;
        Vec3 p1 = samples[^1].Position;
        Vec3 chord = p1 - p0;
        double len = chord.Length;
        if (len <= 1e-6)
            return null;

        Vec3 dir = chord / len;
        double tol = System.Math.Max(len * 1e-4, 1e-4);
        for (int i = 1; i < samples.Length - 1; i++)
        {
            Vec3 rel = samples[i].Position - p0;
            double proj = Vec3.Dot(rel, dir);
            Vec3 closest = p0 + dir * System.Math.Clamp(proj, 0.0, len);
            if (Vec3.Distance(samples[i].Position, closest) > tol)
                return null;
        }

        return new ExactBoundaryCurve
        {
            Degree = 1,
            Spans = 1,
            IsUniform = true,
            ControlPoints = new[] { p0, p1 }
        };
    }

    private static Vec3? TrySanitizeAlignedDirection(Vec3 alignedDir, EdgeSample offsetSample, EdgeSample inputSample)
    {
        Vec3 normal = offsetSample.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 cross = offsetSample.CrossTangent.ProjectOntoPlane(normal).UnitizeOrDefault(offsetSample.CrossTangent);
        Vec3 toInput = (inputSample.Position - offsetSample.Position).ProjectOntoPlane(normal);

        Vec3 proj = alignedDir.ProjectOntoPlane(normal);
        if (!proj.TryUnitize(out var uDir))
            return null;

        if (toInput.LengthSquared > 1e-16 && Vec3.Dot(uDir, toInput) < 0.0)
            uDir = -uDir;

        // Guard against severely kinked cross tangents triggering a sideways/backward flip.
        if (Vec3.Dot(uDir, cross) <= 0.15)
            return null;

        return uDir;
    }

    private static BlendParameters BuildBlendParameters(
        AcceleratedSurfaceParameters parameters,
        bool isMultipleSurfaces)
    {
        int c = (int)parameters.Continuity;
        int vDeg = parameters.EffectiveVDegree;
        int vSpans = parameters.ExplicitControl ? parameters.EffectiveVSpans : 1;
        int vCount = vDeg + vSpans;
        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);

        double gLast = 0.0;
        for (int k = 1; k <= vDeg; k++)
            gLast += vKnots[c + k];
        gLast /= vDeg;

        double ff = parameters.EffectiveFormFactor;
        double shape1;
        if (System.Math.Abs(ff - 1.0) < 1e-12)
        {
            shape1 = 1.0;
        }
        else if (ff < 1.0)
        {
            shape1 = 0.20 + (ff - 0.1) / 0.9 * 0.80;
        }
        else
        {
            double maxShape = System.Math.Clamp(0.92 / System.Math.Max(gLast, 0.2), 1.05, 1.75);
            shape1 = 1.0 + (ff - 1.0) * (maxShape - 1.0);
        }

        return new BlendParameters
        {
            Side1Continuity = parameters.Continuity,
            Side2Continuity = ContinuityOrder.G0,
            BlendControl = BlendControlMode.Shape,
            SymmetricFormFactor = false,
            FormFactor1 = shape1,
            FormFactor2 = 1.0,
            StartAlign = MapFlowMode(parameters.StartFlow),
            EndAlign = MapFlowMode(parameters.EndFlow),
            ExplicitControl = parameters.ExplicitControl,
            UDegree = parameters.EffectiveUDegree,
            USpans = parameters.EffectiveUSpans,
            VDegree = vDeg,
            VSpans = vSpans,
            SurfaceStructure = (parameters.ExplicitControl && (parameters.EffectiveUSpans > 1 || vSpans > 1))
                ? BlendSurfaceStructure.ExplicitMultiSpan
                : BlendSurfaceStructure.SingleSpanBezier,
            OutputType = isMultipleSurfaces ? BlendOutputType.MultipleSurfaces : BlendOutputType.SingleSurface,
            BezierSurfaces = parameters.BezierSurfaces,
            InteriorFlow = InteriorFlowMode.Default,
            UseExactCvToCv = false,
            CrownMode = CrownMode.Off
        };
    }

    private static EdgeAlignMode MapFlowMode(AcceleratedFlowMode mode) => mode switch
    {
        AcceleratedFlowMode.EdgeAlign => EdgeAlignMode.Edge,
        AcceleratedFlowMode.Perpendicular => EdgeAlignMode.Perpendicular,
        _ => EdgeAlignMode.ConnectEnds
    };

    // Compact closed C2-periodic seam path (SingleSpanBlendSolver handles open chains only).
    private static List<AcceleratedSurfacePatchResult> SolveClosedLoopPatches(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance)
    {
        int continuityOrder = (int)parameters.Continuity;
        int minVDegree = parameters.MinimumVDegree;
        int vDegree = parameters.ExplicitControl ? parameters.EffectiveVDegree : minVDegree;
        int vSpans = parameters.ExplicitControl ? parameters.EffectiveVSpans : 1;
        int vCount = vDegree + vSpans;

        double[] uParams = BuildNormalizedUParameters(input.OffsetBoundarySamples);
        BuildBlendBoundaryPair(input, parameters, out var side1, out var side2, out var targetLastRow);

        Vec3[] departureDirs = EdgeAligner.ComputeDepartureDirections(
            side1, side2,
            MapFlowMode(parameters.StartFlow),
            MapFlowMode(parameters.EndFlow),
            Vec3.ZAxis);

        Vec3[,] stationRows = BuildClosedLoopStationRows(
            input, departureDirs, targetLastRow, continuityOrder, vCount, vDegree, vSpans, parameters.EffectiveFormFactor);

        bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(parameters.OutputType, parameters.BezierSurfaces);
        IReadOnlyList<double>? mandatoryBreaks = (parameters.OutputType == BlendOutputType.MultipleSurfaces &&
                                                  input.SegmentBreakFractions is { Length: > 0 })
            ? input.SegmentBreakFractions
            : null;
        bool bakedBreaks = false;

        RibbonCandidate<AcceleratedSurfacePatchResult> EvalClosedKnots(int uDeg, double[] uKnots)
        {
            var cand = SolveClosedLoopForKnots(input, uParams, stationRows, targetLastRow, uDeg, uKnots, vDegree, vSpans);
            double g0Tol = System.Math.Max(positionTolerance, 1e-6);
            var m = cand.OffsetContinuityMetrics;
            double g0 = System.Math.Max(m.MaxPositionError, cand.MaxInputEdgeG0Error) / g0Tol;
            double g1 = continuityOrder >= 1 ? m.MaxTangentAngleDeg / 0.1 : 0.0;
            double g2 = (continuityOrder >= 2 && m.MaxCurvatureAbsoluteError > 1e-4) ? m.MaxCurvatureAliasError / 0.05 : 0.0;
            double g3 = continuityOrder >= 3 ? m.MaxCurvatureRateError / 0.02 : 0.0;
            var score = new RibbonPriorityScore(g0, g1, g2, g3);

            double[] resOffset = ContinuityAnalyzer.EvaluateBoundarySampleResiduals(
                cand.Surface, input.OffsetBoundarySamples, vParam: 0.0, vInwardSign: 1.0, parameters.Continuity, g0Tol);
            for (int i = 0; i < uParams.Length; i++)
            {
                BSplineBasis.EvaluateSurface(cand.Surface, uParams[i], 1.0, out var pEnd, out _, out _, out _, out _, out _);
                double endRatio = Vec3.Distance(pEnd, targetLastRow[i]) / g0Tol;
                if (endRatio > resOffset[i]) resOffset[i] = endRatio;
            }
            return new RibbonCandidate<AcceleratedSurfacePatchResult>(cand, score, uParams, resOffset);
        }

        AcceleratedSurfacePatchResult basePatch;
        if (parameters.ExplicitControl)
        {
            int uDeg = System.Math.Clamp(parameters.EffectiveUDegree, 2, System.Math.Min(9, uParams.Length - 1));
            int uSpans = parameters.EffectiveUSpans;
            if (effectiveBezier && uDeg >= 4 && (uSpans > 1 || mandatoryBreaks is { Count: > 0 }))
            {
                int maxCtrl = System.Math.Max(uDeg + uSpans, (uParams.Length * 3) / 4);
                double[] curvWeights = RibbonStructureEngine.ComputeBoundaryCurvatureWeights(input.OffsetBoundarySamples);
                basePatch = RibbonStructureEngine.SolveExplicitOptimizedC2Bezier(
                    uDeg, uSpans, maxCtrl,
                    uKnots => EvalClosedKnots(uDeg, uKnots),
                    uParams, curvWeights, maxRebalanceIterations: 5,
                    mandatoryBreaks: mandatoryBreaks);
                bakedBreaks = true;
            }
            else
            {
                basePatch = SolveClosedLoopFixedU(input, uParams, stationRows, targetLastRow,
                    parameters.EffectiveUDegree, parameters.EffectiveUSpans, vDegree, vSpans);
            }
        }
        else if (effectiveBezier)
        {
            int bezDeg = System.Math.Clamp(System.Math.Min(5, uParams.Length - 1), 2, 5);
            int maxCtrl = System.Math.Max(bezDeg + 2, (uParams.Length * 3) / 4);
            basePatch = RibbonStructureEngine.SolveAutoAdaptiveC2Bezier(
                bezDeg, maxPatches: 24, maxControlPoints: maxCtrl,
                uKnots => EvalClosedKnots(bezDeg, uKnots),
                mandatoryBreaks: mandatoryBreaks,
                minPatches: 2);
            bakedBreaks = true;
        }
        else
        {
            basePatch = SolveClosedLoopAutoU(input, uParams, stationRows, targetLastRow,
                vDegree, vSpans, continuityOrder, positionTolerance);
        }

        var splitSurfaces = !bakedBreaks &&
                            parameters.OutputType == BlendOutputType.MultipleSurfaces &&
                            input.SegmentBreakFractions is { Length: > 0 }
            ? BSplineBasis.SplitSurfaceU(basePatch.Surface, input.SegmentBreakFractions)
            : new List<BSplineSurfaceData> { basePatch.Surface };

        var patches = new List<AcceleratedSurfacePatchResult>();
        foreach (var surf in splitSurfaces)
        {
            var decomposed = (effectiveBezier && (surf.USpans > 1 || surf.VSpans > 1))
                ? BSplineBasis.DecomposeSurfaceUVToBezier(surf)
                : new List<BSplineSurfaceData> { surf };

            foreach (var d in decomposed)
            {
                patches.Add(new AcceleratedSurfacePatchResult
                {
                    Surface = EnsureNonRational(d),
                    SegmentIndex = input.SegmentIndex,
                    OffsetContinuityMetrics = basePatch.OffsetContinuityMetrics,
                    MaxInputEdgeG0Error = basePatch.MaxInputEdgeG0Error,
                    HasSelfIntersectionWarning = input.HasSelfIntersection
                });
            }
        }

        return patches;
    }

    private static AcceleratedSurfacePatchResult SolveClosedLoopAutoU(
        AcceleratedSurfaceSegmentInput input,
        double[] uParams,
        Vec3[,] stationRows,
        Vec3[] targetLastRow,
        int vDegree,
        int vSpans,
        int continuityOrder,
        double positionTolerance)
    {
        int sampleCount = uParams.Length;
        AcceleratedSurfacePatchResult? best = null;
        double bestScore = double.MaxValue;

        foreach (int deg in new[] { 3, 5 })
        {
            int maxSpans = System.Math.Max(1, System.Math.Min(MaxAutoUSpans, (sampleCount - 1) / (deg + 1)));
            var probes = new List<int> { 1 };
            foreach (int p in AutoUSpanProbes)
            {
                if (p >= 3 && p <= maxSpans)
                    probes.Add(p);
            }
            if (probes[^1] < maxSpans && maxSpans >= 3)
                probes.Add(maxSpans);

            foreach (int span in probes)
            {
                var cand = SolveClosedLoopFixedU(input, uParams, stationRows, targetLastRow, deg, span, vDegree, vSpans);
                double score = ComputeToleranceScore(cand, continuityOrder, positionTolerance);
                if (score < bestScore)
                {
                    best = cand;
                    bestScore = score;
                }
                if (score <= 1.0)
                    return cand;
            }
        }

        return best!;
    }

    private static AcceleratedSurfacePatchResult SolveClosedLoopFixedU(
        AcceleratedSurfaceSegmentInput input,
        double[] uParams,
        Vec3[,] stationRows,
        Vec3[] targetLastRow,
        int uDegree,
        int uSpans,
        int vDegree,
        int vSpans)
    {
        int sampleCount = uParams.Length;
        int clampedUDeg = System.Math.Clamp(uDegree, 2, System.Math.Min(9, sampleCount - 1));
        int maxAllowedSpans = System.Math.Max(1, System.Math.Min(MaxAutoUSpans, (sampleCount - 1) / (clampedUDeg + 1)));
        int clampedUSpans = System.Math.Clamp(uSpans, 1, maxAllowedSpans);
        double[] uKnots = BSplineBasis.CreateClampedUniformKnots(clampedUDeg, clampedUSpans);
        return SolveClosedLoopForKnots(input, uParams, stationRows, targetLastRow, clampedUDeg, uKnots, vDegree, vSpans);
    }

    private static AcceleratedSurfacePatchResult SolveClosedLoopForKnots(
        AcceleratedSurfaceSegmentInput input,
        double[] uParams,
        Vec3[,] stationRows,
        Vec3[] targetLastRow,
        int clampedUDeg,
        double[] uKnots,
        int vDegree,
        int vSpans)
    {
        int sampleCount = uParams.Length;
        int vCount = vDegree + vSpans;
        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDegree, vSpans);
        int uCount = uKnots.Length - clampedUDeg - 1;

        var controlPoints = new Vec3[uCount, vCount];
        var rowSamples = new Vec3[sampleCount];

        for (int j = 0; j < vCount; j++)
        {
            for (int i = 0; i < sampleCount; i++)
                rowSamples[i] = stationRows[i, j];

            Vec3[] fittedRow = (uCount >= 6 && sampleCount >= 4)
                ? BSplineBasis.FitClosedC2Curve(uParams, rowSamples, clampedUDeg, uKnots)
                : BSplineBasis.FitCurvePinnedEnds(uParams, rowSamples, clampedUDeg, uKnots);

            for (int i = 0; i < uCount; i++)
                controlPoints[i, j] = fittedRow[i];
        }

        var surface = new BSplineSurfaceData
        {
            UDegree = clampedUDeg,
            VDegree = vDegree,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = controlPoints,
            Weights = null
        };

        var metrics = ContinuityAnalyzer.AnalyzeSingleBoundary(
            surface, input.OffsetBoundarySamples, SurfaceBoundarySide.SouthVMin);

        double maxInputG0Err = ComputeMaxInputEdgeG0Error(surface, uParams, targetLastRow);

        return new AcceleratedSurfacePatchResult
        {
            Surface = surface,
            SegmentIndex = input.SegmentIndex,
            OffsetContinuityMetrics = metrics,
            MaxInputEdgeG0Error = maxInputG0Err,
            HasSelfIntersectionWarning = input.HasSelfIntersection
        };
    }

    private static Vec3[,] BuildClosedLoopStationRows(
        AcceleratedSurfaceSegmentInput input,
        Vec3[] departureDirs,
        Vec3[] targetLastRow,
        int continuityOrder,
        int vCount,
        int vDegree,
        int vSpans,
        double formFactor)
    {
        var offsetSamples = input.OffsetBoundarySamples;
        var inputSamples = input.InputCurveSamples;
        int sampleCount = offsetSamples.Length;

        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDegree, vSpans);
        BSplineBasis.EvaluateStartDerivativeCoefficients(
            vCount, vDegree, vKnots,
            out double b11, out double b21, out double b22,
            out _, out double b32, out double b33);

        double[] tStations = ComputeNormalizedVStations(vCount, continuityOrder, formFactor);
        var rows = new Vec3[sampleCount, vCount];
        int last = vCount - 1;
        int effectiveC = System.Math.Min(continuityOrder, last - 1);

        for (int i = 0; i < sampleCount; i++)
        {
            var e0 = offsetSamples[i];
            Vec3 q0 = e0.Position;
            Vec3 n0 = e0.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
            Vec3 d = departureDirs[i];
            Vec3 qLast = targetLastRow[i];

            double chordDist = Vec3.Distance(inputSamples[i].Position, q0);
            double dTan = System.Math.Max(Vec3.Dot(qLast - q0, d), System.Math.Max(chordDist, 1e-4));

            rows[i, 0] = q0;
            rows[i, last] = qLast;

            double s1 = tStations[1] * dTan;
            if (effectiveC >= 1)
                rows[i, 1] = q0 + d * s1;

            double h2 = 0.0;
            double s2 = 0.0;
            double kappaN = e0.HasSurface ? e0.NormalCurvatureAlong(d) : 0.0;
            if (effectiveC >= 2)
            {
                s2 = tStations[2] * dTan;
                double svSpeed = b11 * s1;
                h2 = System.Math.Abs(b22) > 1e-12 ? (kappaN * svSpeed * svSpeed) / b22 : 0.0;
                rows[i, 2] = q0 + d * s2 + n0 * h2;
            }

            if (effectiveC >= 3)
            {
                double s3 = tStations[3] * dTan;
                double svSpeed = b11 * s1;
                double svDotSvv = svSpeed * (b21 * s1 + b22 * s2);
                double rate = e0.HasSurface ? e0.CrossCurvatureRate : 0.0;
                double h3 = System.Math.Abs(b33) > 1e-12
                    ? ((rate * svSpeed * svSpeed * svSpeed + 3.0 * kappaN * svDotSvv) - b32 * h2) / b33
                    : 0.0;
                rows[i, 3] = q0 + d * s3 + n0 * h3;
            }

            for (int j = effectiveC + 1; j < last; j++)
            {
                double alpha = (double)(j - effectiveC) / (last - effectiveC);
                rows[i, j] = rows[i, effectiveC] * (1.0 - alpha) + qLast * alpha;
            }
        }

        return rows;
    }

    private static double[] BuildNormalizedUParameters(EdgeSample[] samples)
    {
        int n = samples.Length;
        var uParams = new double[n];
        bool valid = true;
        for (int i = 0; i < n; i++)
        {
            double u = samples[i].NormalizedU;
            if (!double.IsFinite(u) || u < -1e-9 || u > 1.0 + 1e-9 || (i > 0 && u - uParams[i - 1] <= 1e-6))
            {
                valid = false;
                break;
            }
            uParams[i] = System.Math.Clamp(u, 0.0, 1.0);
        }

        if (valid && (uParams[0] > 1e-4 || uParams[^1] < 1.0 - 1e-4))
            valid = false;

        if (!valid)
        {
            for (int i = 0; i < n; i++)
                uParams[i] = (double)i / (n - 1);
        }

        return uParams;
    }

    private static double ComputeMaxInputEdgeG0Error(
        BSplineSurfaceData surface,
        double[] uParams,
        Vec3[] targetLastRow)
    {
        double maxErr = 0.0;
        for (int i = 0; i < uParams.Length; i++)
        {
            BSplineBasis.EvaluateSurface(surface, uParams[i], 1.0, out var p, out _, out _, out _, out _, out _);
            double err = Vec3.Distance(p, targetLastRow[i]);
            if (err > maxErr)
                maxErr = err;
        }
        return maxErr;
    }

    private static double ComputeMaxRowG0Error(BSplineSurfaceData surface, EdgeSample[] samples, double v)
    {
        double maxErr = 0.0;
        for (int i = 0; i < samples.Length; i++)
        {
            BSplineBasis.EvaluateSurface(surface, samples[i].NormalizedU, v, out var p, out _, out _, out _, out _, out _);
            double err = Vec3.Distance(p, samples[i].Position);
            if (err > maxErr)
                maxErr = err;
        }
        return maxErr;
    }

    private static double ComputeToleranceScore(
        AcceleratedSurfacePatchResult patch,
        int continuityOrder,
        double positionTolerance)
    {
        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        var m = patch.OffsetContinuityMetrics;

        double ratio = System.Math.Max(m.MaxPositionError, patch.MaxInputEdgeG0Error) / g0Tol;
        if (continuityOrder >= 1)
            ratio = System.Math.Max(ratio, m.MaxTangentAngleDeg / 0.05);
        if (continuityOrder >= 2 && m.MaxCurvatureAbsoluteError > 1e-4)
            ratio = System.Math.Max(ratio, m.MaxCurvatureAliasError / 0.01);
        if (continuityOrder >= 3)
            ratio = System.Math.Max(ratio, m.MaxCurvatureRateError / 0.01);

        return ratio;
    }

    private static BSplineSurfaceData EnsureNonRational(BSplineSurfaceData surf)
    {
        if (surf.Weights is null)
            return surf;

        return new BSplineSurfaceData
        {
            UDegree = surf.UDegree,
            VDegree = surf.VDegree,
            UKnots = surf.UKnots,
            VKnots = surf.VKnots,
            ControlPoints = surf.ControlPoints,
            Weights = null
        };
    }

    private static AcceleratedSurfaceSolveResult AggregateResult(List<AcceleratedSurfacePatchResult> patches)
    {
        double maxPos = 0.0;
        Vec3 maxPosPt = default;
        double maxTan = 0.0;
        Vec3 maxTanPt = default;
        double maxCurvRel = 0.0;
        double maxCurvAbs = 0.0;
        double maxCurvAlias = 0.0;
        Vec3 maxCurvPt = default;
        double maxRate = 0.0;
        double maxInputG0 = 0.0;
        bool hasSelfIntersection = false;
        int maxUDeg = 0;
        int maxUSpans = 0;
        int maxVDeg = 0;
        int maxVSpans = 0;

        foreach (var p in patches)
        {
            var m = p.OffsetContinuityMetrics;
            if (m.MaxPositionError >= maxPos) { maxPos = m.MaxPositionError; maxPosPt = m.MaxPositionErrorPoint; }
            if (m.MaxTangentAngleDeg >= maxTan) { maxTan = m.MaxTangentAngleDeg; maxTanPt = m.MaxTangentErrorPoint; }
            if (m.MaxCurvatureRelativeError > maxCurvRel) maxCurvRel = m.MaxCurvatureRelativeError;
            if (m.MaxCurvatureAbsoluteError >= maxCurvAbs) { maxCurvAbs = m.MaxCurvatureAbsoluteError; maxCurvPt = m.MaxCurvatureErrorPoint; }
            if (m.MaxCurvatureAliasError > maxCurvAlias) maxCurvAlias = m.MaxCurvatureAliasError;
            if (m.MaxCurvatureRateError > maxRate) maxRate = m.MaxCurvatureRateError;
            if (p.MaxInputEdgeG0Error > maxInputG0) maxInputG0 = p.MaxInputEdgeG0Error;
            if (p.HasSelfIntersectionWarning) hasSelfIntersection = true;
            if (p.Surface.UDegree > maxUDeg) maxUDeg = p.Surface.UDegree;
            if (p.Surface.USpans > maxUSpans) maxUSpans = p.Surface.USpans;
            if (p.Surface.VDegree > maxVDeg) maxVDeg = p.Surface.VDegree;
            if (p.Surface.VSpans > maxVSpans) maxVSpans = p.Surface.VSpans;
        }

        return new AcceleratedSurfaceSolveResult
        {
            Patches = patches,
            WorstContinuityMetrics = new BoundaryContinuityMetrics
            {
                MaxPositionError = maxPos,
                MaxPositionErrorPoint = maxPosPt,
                MaxTangentAngleDeg = maxTan,
                MaxTangentErrorPoint = maxTanPt,
                MaxCurvatureRelativeError = maxCurvRel,
                MaxCurvatureAbsoluteError = maxCurvAbs,
                MaxCurvatureAliasError = maxCurvAlias,
                MaxCurvatureErrorPoint = maxCurvPt,
                MaxCurvatureRateError = maxRate
            },
            MaxInputEdgeG0Error = maxInputG0,
            HasSelfIntersectionWarning = hasSelfIntersection,
            MaxUDegree = maxUDeg,
            MaxUSpans = maxUSpans,
            MaxVDegree = maxVDeg,
            MaxVSpans = maxVSpans
        };
    }

    private static void ValidateInput(AcceleratedSurfaceSegmentInput input)
    {
        if (input.OffsetBoundarySamples is null || input.OffsetBoundarySamples.Length < 2)
            throw new ArgumentException("OffsetBoundarySamples must contain at least 2 samples.", nameof(input));

        if (input.InputCurveSamples is null || input.InputCurveSamples.Length != input.OffsetBoundarySamples.Length)
            throw new ArgumentException("InputCurveSamples must match OffsetBoundarySamples length.", nameof(input));
    }
}
