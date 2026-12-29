using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Rail;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Evaluated Rail surface result ready for viewport rendering, continuity pill tags,
/// deviation combs, corner warning arrows, or committing to RhinoDoc.
/// </summary>
public sealed class RailSolveOutput : IDisposable
{
    public required RailSolveResult SolveResult { get; init; }
    public required NurbsSurface Surface { get; init; }
    public required Brep Brep { get; init; }
    public required RailBoundaryInput BoundaryInput { get; init; }
    public required RailResolvedTopology ResolvedTopology { get; init; }

    /// <summary>Trimmed oriented active boundary curves indexed by slot (0=Gen1, 1=Gen2, 2=Rail1, 3=Rail2).</summary>
    public required Curve?[] BoundaryCurves { get; init; }

    /// <summary>Full un-trimmed oriented guide curves for Curve Segments sliding arrows (0=Gen1, 2=Rail1, 3=Rail2).</summary>
    public Curve?[] FullRangeCurves { get; init; } = new Curve?[4];

    /// <summary>Trimmed oriented display curves for interior generation curves in 2+ multi-gen mode.</summary>
    public Curve?[] InteriorGenCurves { get; init; } = Array.Empty<Curve?>();

    /// <summary>3D midpoint anchors for viewport continuity pills (0=Gen1..3=Rail2).</summary>
    public required Point3d[] BoundaryMidpoints { get; init; }

    /// <summary>Whether each slot is active in the current Gen/Rail configuration.</summary>
    public required bool[] BoundaryActive { get; init; }

    /// <summary>Whether each active slot has an underlying support surface.</summary>
    public required bool[] BoundaryHasSurface { get; init; }

    public void Dispose()
    {
        Surface.Dispose();
        Brep.Dispose();
        for (int i = 0; i < BoundaryCurves.Length; i++)
            BoundaryCurves[i]?.Dispose();
        for (int i = 0; i < FullRangeCurves.Length; i++)
            FullRangeCurves[i]?.Dispose();
        for (int i = 0; i < InteriorGenCurves.Length; i++)
            InteriorGenCurves[i]?.Dispose();
    }
}

/// <summary>
/// Reusable cache of resolved Rhino boundary topology, differential samples, and display curves
/// so interactive parameter edits (continuity pills, Blend sliders, Explicit toggles) bypass
/// expensive Brep/Curve intersections and surface evaluations when parents have not changed.
/// </summary>
public sealed class RailSampledInputCache : IDisposable
{
    public required RailResolvedTopology Topology { get; init; }
    public required RailBoundaryInput BoundaryInput { get; init; }
    public required Curve?[] BoundaryCurves { get; init; }
    public required Curve?[] FullRangeCurves { get; init; }
    public required Curve?[] InteriorGenCurves { get; init; }
    public required bool[] BoundaryActive { get; init; }
    public required bool[] BoundaryHasSurface { get; init; }
    public required int SamplesU { get; init; }
    public required int SamplesV { get; init; }
    public required int GenerationCount { get; init; }
    public required int InteriorGenCount { get; init; }
    public required bool RebuildInteriorGens { get; init; }
    public required int RailCount { get; init; }
    public required bool CurveSegments { get; init; }
    public required double Rail1RangeStart { get; init; }
    public required double Rail1RangeEnd { get; init; }
    public required double Rail2RangeStart { get; init; }
    public required double Rail2RangeEnd { get; init; }
    public required double Gen1RangeStart { get; init; }
    public required double Gen1RangeEnd { get; init; }

    public void Dispose()
    {
        for (int i = 0; i < BoundaryCurves.Length; i++)
            BoundaryCurves[i]?.Dispose();
        for (int i = 0; i < FullRangeCurves.Length; i++)
            FullRangeCurves[i]?.Dispose();
        for (int i = 0; i < InteriorGenCurves.Length; i++)
            InteriorGenCurves[i]?.Dispose();
    }
}

/// <summary>
/// Central service evaluating a <see cref="RailDefinition"/> into a disposable <see cref="RailSolveOutput"/>.
/// </summary>
public static class RailSolveService
{
    public static bool TrySolve(
        RhinoDoc doc,
        RailDefinition def,
        out RailSolveOutput? output,
        out string? error)
    {
        RailSampledInputCache? noCache = null;
        try
        {
            return TrySolve(doc, def, out output, out error, ref noCache, isHistoryReplay: false);
        }
        finally
        {
            noCache?.Dispose();
        }
    }

    public static bool TrySolve(
        RhinoDoc doc,
        RailDefinition def,
        out RailSolveOutput? output,
        out string? error,
        ref RailSampledInputCache? cache,
        bool isHistoryReplay = false)
    {
        output = null;
        error = null;

        if (doc is null || def is null)
        {
            error = "Invalid document or Rail definition.";
            return false;
        }

        var p = def.Parameters;
        bool useCache = cache is not null
            && cache.GenerationCount == p.EffectiveGenerationCount
            && cache.InteriorGenCount == def.InteriorGenSegments.Count
            && cache.RebuildInteriorGens == p.RebuildInteriorGens
            && cache.RailCount == p.EffectiveRailCount
            && cache.CurveSegments == p.CurveSegments
            && System.Math.Abs(cache.Rail1RangeStart - p.EffectiveRail1RangeStart) <= 1e-6
            && System.Math.Abs(cache.Rail1RangeEnd - p.EffectiveRail1RangeEnd) <= 1e-6
            && System.Math.Abs(cache.Rail2RangeStart - p.EffectiveRail2RangeStart) <= 1e-6
            && System.Math.Abs(cache.Rail2RangeEnd - p.EffectiveRail2RangeEnd) <= 1e-6
            && System.Math.Abs(cache.Gen1RangeStart - p.EffectiveGen1RangeStart) <= 1e-6
            && System.Math.Abs(cache.Gen1RangeEnd - p.EffectiveGen1RangeEnd) <= 1e-6;

        NurbsSurface? nurbs = null;
        Brep? brep = null;
        Curve?[] outputCurves = new Curve?[4];
        Curve?[] outputFullCurves = new Curve?[4];
        Curve?[] outputInteriorCurves = Array.Empty<Curve?>();
        bool transferred = false;

        try
        {
            RailSampledInputCache? activeCache = useCache ? cache : null;
            int requiredU;
            int requiredV;

            if (isHistoryReplay)
            {
                requiredU = !p.ExplicitControl ? 49 : 33;
                requiredV = !p.ExplicitControl ? 49 : 33;
            }
            else if (activeCache is not null)
            {
                int maxSegsU = System.Math.Max(
                    activeCache.Topology.Rail1.Segments.Count,
                    activeCache.Topology.Rail2.HasValue ? activeCache.Topology.Rail2.Value.Segments.Count : 1);
                int maxSegsV = System.Math.Max(
                    activeCache.Topology.Gen1.Segments.Count,
                    activeCache.Topology.Gen2.HasValue ? activeCache.Topology.Gen2.Value.Segments.Count : 1);
                ComputeRequiredSamples(p, maxSegsU, maxSegsV, p.EffectiveGenerationCount, isHistoryReplay: false, out requiredU, out requiredV);
            }
            else
            {
                requiredU = int.MaxValue;
                requiredV = int.MaxValue;
            }

            if (activeCache is null || activeCache.SamplesU < requiredU || activeCache.SamplesV < requiredV)
            {
                if (!TryBuildSampledCache(doc, def, isHistoryReplay, out var rebuilt, out string? sampleErr) || rebuilt is null)
                {
                    error = sampleErr ?? "Failed to resolve Rail boundary topology.";
                    return false;
                }

                cache?.Dispose();
                cache = rebuilt;
                activeCache = rebuilt;
            }

            var topo = activeCache.Topology;
            var boundaryInput = activeCache.BoundaryInput;
            var active = (bool[])activeCache.BoundaryActive.Clone();
            var hasSurface = (bool[])activeCache.BoundaryHasSurface.Clone();

            // Always duplicate cached curves because RailSolveOutput.Dispose() owns and disposes its curves.
            for (int s = 0; s < 4; s++)
            {
                outputCurves[s] = activeCache.BoundaryCurves[s]?.DuplicateCurve();
                outputFullCurves[s] = activeCache.FullRangeCurves[s]?.DuplicateCurve();
            }

            if (activeCache.InteriorGenCurves.Length > 0)
            {
                outputInteriorCurves = new Curve?[activeCache.InteriorGenCurves.Length];
                for (int m = 0; m < activeCache.InteriorGenCurves.Length; m++)
                    outputInteriorCurves[m] = activeCache.InteriorGenCurves[m]?.DuplicateCurve();
            }

            double posTol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
            RailSolveResult solved = RailSolver.Solve(boundaryInput, p, positionTolerance: posTol);
            if (!solved.Success || solved.Surface is null)
            {
                error = solved.ErrorMessage ?? "Rail solver did not produce a valid surface.";
                return false;
            }

            nurbs = RhinoSurfaceBuilder.ToNurbsSurface(solved.Surface);
            brep = nurbs.ToBrep() ?? throw new InvalidOperationException("Failed to convert Rail NurbsSurface to Brep.");

            var midpoints = new Point3d[4];
            midpoints[0] = EvaluateSurfacePoint(solved.Surface, 0.0, 0.5, topo.Gen1.Midpoint);
            midpoints[1] = active[1] ? EvaluateSurfacePoint(solved.Surface, 1.0, 0.5, topo.Gen2!.Value.Midpoint) : Point3d.Unset;
            midpoints[2] = EvaluateSurfacePoint(solved.Surface, 0.5, 0.0, topo.Rail1.Midpoint);
            midpoints[3] = active[3] ? EvaluateSurfacePoint(solved.Surface, 0.5, 1.0, topo.Rail2!.Value.Midpoint) : Point3d.Unset;

            output = new RailSolveOutput
            {
                SolveResult = solved,
                Surface = nurbs,
                Brep = brep,
                BoundaryInput = boundaryInput,
                ResolvedTopology = topo,
                BoundaryCurves = outputCurves,
                FullRangeCurves = outputFullCurves,
                InteriorGenCurves = outputInteriorCurves,
                BoundaryMidpoints = midpoints,
                BoundaryActive = active,
                BoundaryHasSurface = hasSurface
            };

            transferred = true;
            return true;
        }
        catch (Exception ex)
        {
            error = ex.Message;
            return false;
        }
        finally
        {
            if (!transferred)
            {
                nurbs?.Dispose();
                brep?.Dispose();
                for (int s = 0; s < 4; s++)
                {
                    outputCurves[s]?.Dispose();
                    outputFullCurves[s]?.Dispose();
                }
                for (int m = 0; m < outputInteriorCurves.Length; m++)
                    outputInteriorCurves[m]?.Dispose();
            }
        }
    }

    private static void ComputeRequiredSamples(
        RailParameters p,
        int maxSegsU,
        int maxSegsV,
        int genCount,
        bool isHistoryReplay,
        out int samplesU,
        out int samplesV)
    {
        int multiGenSamples = genCount >= 3 ? System.Math.Min(129, (genCount - 1) * 17 + 1) : 0;
        if (isHistoryReplay)
        {
            int maxU = genCount >= 3 ? 65 : 49;
            samplesU = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(33, System.Math.Max(maxSegsU * 17, multiGenSamples)), 33, maxU)
                : System.Math.Clamp(System.Math.Max(33, multiGenSamples), 33, maxU);
            samplesV = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(33, maxSegsV * 17), 33, 49)
                : 33;
            return;
        }

        int explicitUCount = System.Math.Clamp(p.UDegree, 1, 9) + System.Math.Clamp(p.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
        int explicitVCount = System.Math.Clamp(p.VDegree, 1, 9) + System.Math.Clamp(p.VSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);

        samplesU = !p.ExplicitControl
            ? System.Math.Clamp(System.Math.Max(65, System.Math.Max(maxSegsU * 25, multiGenSamples)), 65, 129)
            : System.Math.Clamp(System.Math.Max(33, System.Math.Max(maxSegsU * 17, System.Math.Max(explicitUCount * 3 + 1, multiGenSamples))), 33, 129);

        samplesV = !p.ExplicitControl
            ? System.Math.Clamp(System.Math.Max(65, maxSegsV * 25), 65, 129)
            : System.Math.Clamp(System.Math.Max(33, System.Math.Max(maxSegsV * 17, explicitVCount * 3 + 1)), 33, 129);
    }

    private static bool TryBuildSampledCache(
        RhinoDoc doc,
        RailDefinition def,
        bool isHistoryReplay,
        out RailSampledInputCache? built,
        out string? error)
    {
        built = null;
        error = null;

        var contexts = new SampledBoundaryContext?[4];
        var curves = new Curve?[4];
        var fullRangeCurves = new Curve?[4];
        Curve?[] interiorCurves = Array.Empty<Curve?>();
        SampledBoundaryContext?[] interiorContexts = Array.Empty<SampledBoundaryContext?>();
        bool transferred = false;

        try
        {
            if (!RailBoundaryResolver.TryResolveTopology(doc, def, out var topo, out string? topoErr) || topo is null)
            {
                error = topoErr ?? "Failed to resolve Rail boundary topology.";
                return false;
            }

            var p = def.Parameters;
            int maxSegsU = System.Math.Max(
                topo.Rail1.Segments.Count,
                topo.Rail2.HasValue ? topo.Rail2.Value.Segments.Count : 1);
            int maxSegsV = System.Math.Max(
                topo.Gen1.Segments.Count,
                topo.Gen2.HasValue ? topo.Gen2.Value.Segments.Count : 1);

            ComputeRequiredSamples(p, maxSegsU, maxSegsV, topo.InteriorGens.Length + (topo.Gen2.HasValue ? 2 : 1), isHistoryReplay, out int samplesU, out int samplesV);

            Point3d[] interiorRefs =
            [
                topo.Gen2.HasValue ? topo.Gen2.Value.Midpoint : topo.Rail1.Midpoint,
                topo.Gen1.Midpoint,
                topo.Rail2.HasValue ? topo.Rail2.Value.Midpoint : topo.Gen1.Midpoint,
                topo.Rail1.Midpoint
            ];

            Vector3d[] startInward =
            [
                topo.Rail1.StartTangent,
                -topo.Rail1.EndTangent,
                topo.Gen1.StartTangent,
                -topo.Gen1.EndTangent
            ];

            Vector3d[] endInward =
            [
                topo.Rail2.HasValue ? topo.Rail2.Value.StartTangent : topo.Rail1.StartTangent,
                topo.Rail2.HasValue ? -topo.Rail2.Value.EndTangent : -topo.Rail1.EndTangent,
                topo.Gen2.HasValue ? topo.Gen2.Value.StartTangent : topo.Gen1.StartTangent,
                topo.Gen2.HasValue ? -topo.Gen2.Value.EndTangent : -topo.Gen1.EndTangent
            ];

            int[] sampleCounts = [samplesV, samplesV, samplesU, samplesU];
            var active = new bool[4];
            var hasSurface = new bool[4];
            var effectiveSpecs = new ResolvedRailEdgeSpec?[4];
            bool curveSegsOn = p.HasEffectiveCurveSegments;
            double r1S = p.EffectiveRail1RangeStart;
            double r1E = p.EffectiveRail1RangeEnd;
            double r2S = p.EffectiveRail2RangeStart;
            double r2E = p.EffectiveRail2RangeEnd;
            double g1S = p.EffectiveGen1RangeStart;
            double g1E = p.EffectiveGen1RangeEnd;

            EdgeBoundaryInput? fullMonoRail1ForTransport = null;
            Vec3? customMonoGen1Pivot = null;
            bool gen1DetachedByRange = false;
            bool rail1DetachedByRange = false;
            double effMonoRail1AttachU = topo.MonoRail1AttachU;

            for (int s = 0; s < 4; s++)
            {
                var specOpt = topo.GetSlot(s);
                if (!specOpt.HasValue)
                    continue;
                effectiveSpecs[s] = specOpt.Value;
            }

            if (curveSegsOn)
            {
                int[] rangeSlots = p.IsMonoRail ? [0, 2] : [2, 3];
                foreach (int rs in rangeSlots)
                {
                    if (!effectiveSpecs[rs].HasValue)
                        continue;

                    var baseSpec = effectiveSpecs[rs]!.Value;
                    var orderedBase = BoundaryChainSampler.OrderSegments(doc, baseSpec.Segments, out Curve? rawBaseCurve);
                    if (orderedBase.Count == 0 || rawBaseCurve is null)
                    {
                        rawBaseCurve?.Dispose();
                        continue;
                    }

                    try
                    {
                        // Extract oriented guide curve covering the full base [RangeStart..RangeEnd].
                        using var baseCtx = SampleEdge(doc, baseSpec, sampleCounts[rs], flipTangent: false, oppositeMidPoint: null);
                        fullRangeCurves[rs] = ExtractTrimmedOrientedCurve(baseCtx, baseSpec);

                        if (p.IsMonoRail && rs == 2 && r1S > 0.005)
                            fullMonoRail1ForTransport = baseCtx.BoundaryInput;

                        if (p.IsMonoRail && rs == 0 && fullRangeCurves[0] is not null)
                        {
                            double pivV = System.Math.Clamp(topo.MonoGen1AttachV, 0.0, 1.0);
                            if (!fullRangeCurves[0]!.NormalizedLengthParameter(pivV, out double tPiv))
                                tPiv = fullRangeCurves[0]!.Domain.ParameterAt(pivV);
                            customMonoGen1Pivot = RhinoEdgeSampler.ToVec3(fullRangeCurves[0]!.PointAt(tPiv));
                        }

                        double subS = rs == 0 ? g1S : (rs == 2 ? r1S : r2S);
                        double subE = rs == 0 ? g1E : (rs == 2 ? r1E : r2E);
                        effectiveSpecs[rs] = RailBoundaryResolver.ApplySubRange(baseSpec, rawBaseCurve, subS, subE);
                    }
                    finally
                    {
                        rawBaseCurve.Dispose();
                    }
                }

                if (p.IsMonoRail)
                {
                    if (r1S > 0.005)
                    {
                        gen1DetachedByRange = true;
                        effMonoRail1AttachU = 0.0;
                    }
                    if (g1S > 0.005 || g1E < 0.995)
                    {
                        if (topo.MonoGen1AttachV < g1S - 0.02 || topo.MonoGen1AttachV > g1E + 0.02 ||
                            (topo.MonoGen1AttachV <= 0.02 && g1S > 0.02))
                        {
                            rail1DetachedByRange = true;
                        }
                    }
                }
                else
                {
                    gen1DetachedByRange = r1S > 0.005 || r2S > 0.005;
                }
            }

            for (int s = 0; s < 4; s++)
            {
                if (!effectiveSpecs[s].HasValue)
                    continue;

                var spec = effectiveSpecs[s]!.Value;
                active[s] = true;
                Point3d intRef = interiorRefs[s].IsValid ? interiorRefs[s] : topo.Centroid;

                var ctx = SampleEdge(doc, spec, sampleCounts[s], flipTangent: false, oppositeMidPoint: intRef);
                if (SquareBoundaryResolver.ShouldFlipCrossTangentInward(
                        ctx.BoundaryInput,
                        intRef,
                        startInward[s],
                        endInward[s]))
                {
                    ctx.Dispose();
                    ctx = SampleEdge(doc, spec, sampleCounts[s], flipTangent: true, oppositeMidPoint: intRef);
                }

                contexts[s] = ctx;
                hasSurface[s] = spec.Segments.Exists(seg => seg.HasSupportSurface) &&
                                ctx.BoundaryInput.Samples.Length > 0 &&
                                Array.Exists(ctx.BoundaryInput.Samples, pt => pt.HasSurface);

                curves[s] = ExtractTrimmedOrientedCurve(ctx, spec);
            }

            EdgeBoundaryInput gen1Input = WithAdjacentTangents(contexts[0]!.BoundaryInput, startInward[0], endInward[0]);
            if (curveSegsOn && p.IsMonoRail && r1S > 0.005 && fullMonoRail1ForTransport is not null)
            {
                Vec3 pivot = customMonoGen1Pivot ?? gen1Input.Samples[0].Position;
                gen1Input = RailSolver.TransportMonoGenAlongRail(
                    gen1Input, fullMonoRail1ForTransport, topo.MonoRail1AttachU, r1S, p.MonoSweepMode, ref pivot);
                customMonoGen1Pivot = pivot;
            }

            int intCount = topo.InteriorGens.Length;
            EdgeBoundaryInput[] interiorInputs = Array.Empty<EdgeBoundaryInput>();
            double[] interiorU = Array.Empty<double>();
            double[] interiorMonoAttachV = Array.Empty<double>();
            double[] interiorR1U = Array.Empty<double>();
            double[] interiorR2U = Array.Empty<double>();

            EdgeBoundaryInput rail1Input = WithAdjacentTangents(contexts[2]!.BoundaryInput, startInward[2], endInward[2]);
            EdgeBoundaryInput? rail2Input = contexts[3] is not null ? WithAdjacentTangents(contexts[3]!.BoundaryInput, startInward[3], endInward[3]) : null;

            if (intCount > 0)
            {
                interiorCurves = new Curve?[intCount];
                interiorInputs = new EdgeBoundaryInput[intCount];
                interiorU = new double[intCount];
                interiorMonoAttachV = new double[intCount];
                interiorR1U = new double[intCount];
                interiorR2U = new double[intCount];

                for (int m = 0; m < intCount; m++)
                {
                    var ispec = topo.InteriorGens[m];
                    EdgeBoundaryInput intInput = SampleInteriorGenCurve(
                        doc, ispec.Edge, samplesV, p.RebuildInteriorGens, out interiorCurves[m]);

                    // Verify start-to-end orientation against sampled Rail 1 (and Rail 2 for Bi-Rail).
                    if (intInput.Samples.Length >= 2 && p.IsBiRail && rail2Input is not null)
                    {
                        ProjectPointToSampledEdgeParam(rail1Input, intInput.Samples[0].Position, out double dStartR1);
                        ProjectPointToSampledEdgeParam(rail1Input, intInput.Samples[^1].Position, out double dEndR1);
                        if (dEndR1 < dStartR1)
                        {
                            intInput = ReverseEdgeSamples(intInput);
                            interiorCurves[m]?.Reverse();
                        }
                    }

                    interiorInputs[m] = intInput;
                    interiorMonoAttachV[m] = ispec.MonoAttachV;

                    // Re-project interior gen endpoints onto the actual sampled rails so parameters match native UV / curve domain.
                    if (intInput.Samples.Length >= 2)
                    {
                        if (p.IsBiRail && rail2Input is not null)
                        {
                            interiorR1U[m] = ProjectPointToSampledEdgeParam(rail1Input, intInput.Samples[0].Position, out _);
                            interiorR2U[m] = ProjectPointToSampledEdgeParam(rail2Input, intInput.Samples[^1].Position, out _);
                            interiorU[m] = 0.5 * (interiorR1U[m] + interiorR2U[m]);
                        }
                        else
                        {
                            double mv = System.Math.Clamp(ispec.MonoAttachV, 0.0, 1.0);
                            int aIdx = System.Math.Clamp((int)System.Math.Round(mv * (intInput.Samples.Length - 1)), 0, intInput.Samples.Length - 1);
                            double projU = ProjectPointToSampledEdgeParam(rail1Input, intInput.Samples[aIdx].Position, out _);
                            interiorU[m] = projU;
                            interiorR1U[m] = projU;
                            interiorR2U[m] = projU;
                        }
                    }
                    else
                    {
                        interiorU[m] = ispec.UOnRail;
                        interiorR1U[m] = ispec.UOnRail1;
                        interiorR2U[m] = ispec.UOnRail2;
                    }
                }

                // Fallback to resolver arc-length fractions if re-projected parameters are not strictly increasing in (0.005, 0.995).
                if (!AreStrictlyIncreasingInRange(interiorU, 0.005, 0.995) ||
                    (p.IsBiRail && (!AreStrictlyIncreasingInRange(interiorR1U, 0.005, 0.995) || !AreStrictlyIncreasingInRange(interiorR2U, 0.005, 0.995))))
                {
                    for (int m = 0; m < intCount; m++)
                    {
                        interiorU[m] = topo.InteriorGens[m].UOnRail;
                        interiorR1U[m] = topo.InteriorGens[m].UOnRail1;
                        interiorR2U[m] = topo.InteriorGens[m].UOnRail2;
                    }
                }

                // Pre-synchronize Bi-Rail sample U coordinates so deviation combs and solver agree identically.
                if (p.IsBiRail && rail2Input is not null)
                {
                    var canonU = new double[intCount + 2];
                    var r1U = new double[intCount + 2];
                    var r2U = new double[intCount + 2];
                    canonU[0] = 0.0; canonU[^1] = 1.0;
                    r1U[0] = 0.0; r1U[^1] = 1.0;
                    r2U[0] = 0.0; r2U[^1] = 1.0;
                    for (int m = 0; m < intCount; m++)
                    {
                        canonU[m + 1] = interiorU[m];
                        r1U[m + 1] = interiorR1U[m];
                        r2U[m + 1] = interiorR2U[m];
                    }
                    rail1Input = RailSolver.SynchronizeBiRailEdgeSamples(rail1Input, canonU, r1U);
                    rail2Input = RailSolver.SynchronizeBiRailEdgeSamples(rail2Input, canonU, r2U);
                }
            }

            var boundaryInput = new RailBoundaryInput
            {
                Gen1 = gen1Input,
                Gen2 = contexts[1] is not null ? WithAdjacentTangents(contexts[1]!.BoundaryInput, startInward[1], endInward[1]) : null,
                Rail1 = rail1Input,
                Rail2 = rail2Input,
                MonoGen1AttachV = topo.MonoGen1AttachV,
                MonoRail1AttachU = effMonoRail1AttachU,
                MonoGen2AttachV = topo.MonoGen2AttachV,
                InteriorGens = interiorInputs,
                InteriorGenU = interiorU,
                InteriorGenMonoAttachV = interiorMonoAttachV,
                InteriorGenRail1U = Array.Empty<double>(),
                InteriorGenRail2U = Array.Empty<double>(),
                Gen1DetachedByRange = gen1DetachedByRange,
                Rail1DetachedByRange = rail1DetachedByRange,
                MonoCustomGen1Pivot = (curveSegsOn && p.IsMonoRail && (g1S > 0.005 || g1E < 0.995 || r1S > 0.005))
                    ? customMonoGen1Pivot
                    : null
            };

            built = new RailSampledInputCache
            {
                Topology = topo,
                BoundaryInput = boundaryInput,
                BoundaryCurves = curves,
                FullRangeCurves = fullRangeCurves,
                InteriorGenCurves = interiorCurves,
                BoundaryActive = active,
                BoundaryHasSurface = hasSurface,
                SamplesU = samplesU,
                SamplesV = samplesV,
                GenerationCount = p.EffectiveGenerationCount,
                InteriorGenCount = def.InteriorGenSegments.Count,
                RebuildInteriorGens = p.RebuildInteriorGens,
                RailCount = p.EffectiveRailCount,
                CurveSegments = p.CurveSegments,
                Rail1RangeStart = r1S,
                Rail1RangeEnd = r1E,
                Rail2RangeStart = r2S,
                Rail2RangeEnd = r2E,
                Gen1RangeStart = g1S,
                Gen1RangeEnd = g1E
            };

            transferred = true;
            return true;
        }
        catch (Exception ex)
        {
            error = ex.Message;
            return false;
        }
        finally
        {
            for (int s = 0; s < 4; s++)
                contexts[s]?.Dispose();
            for (int m = 0; m < interiorContexts.Length; m++)
                interiorContexts[m]?.Dispose();

            if (!transferred)
            {
                for (int s = 0; s < 4; s++)
                {
                    curves[s]?.Dispose();
                    fullRangeCurves[s]?.Dispose();
                }
                for (int m = 0; m < interiorCurves.Length; m++)
                    interiorCurves[m]?.Dispose();
            }
        }
    }

    private static SampledBoundaryContext SampleEdge(
        RhinoDoc doc,
        ResolvedRailEdgeSpec spec,
        int sampleCount,
        bool flipTangent,
        Point3d? oppositeMidPoint)
    {
        if (spec.Segments.Count > 1)
        {
            return BoundaryChainSampler.SampleMultiSegmentContext(
                doc,
                spec.Segments,
                spec.RangeStart,
                spec.RangeEnd,
                spec.FlipDirection,
                sampleCount,
                extendStartTarget: null,
                extendEndTarget: null,
                exactSampleCount: true,
                applyRangeAfterExtend: false,
                flipTangent: flipTangent,
                parameterOffset: 0.0,
                oppositeMidPoint: oppositeMidPoint);
        }

        return RhinoEdgeSampler.SampleContextFromSegment(
            doc,
            spec.Segments[0],
            spec.RangeStart,
            spec.RangeEnd,
            spec.FlipDirection,
            sampleCount,
            parameterOffset: 0.0,
            extendStartTarget: null,
            extendEndTarget: null,
            applyRangeAfterExtend: false,
            flipTangent: flipTangent,
            oppositeMidPoint: oppositeMidPoint);
    }

    private static Curve? ExtractTrimmedOrientedCurve(SampledBoundaryContext ctx, ResolvedRailEdgeSpec spec)
    {
        Curve? src = ctx.FullContactCurve;
        if (src is null)
            return null;

        Curve? dup = src.DuplicateCurve();
        if (dup is null)
            return null;

        try
        {
            if (spec.IsTrimmed && !ctx.IsFullCurvePreOriented)
            {
                if (!dup.NormalizedLengthParameter(spec.RangeStart, out double t0))
                    t0 = dup.Domain.ParameterAt(spec.RangeStart);
                if (!dup.NormalizedLengthParameter(spec.RangeEnd, out double t1))
                    t1 = dup.Domain.ParameterAt(spec.RangeEnd);

                if (t1 > t0 + 1e-9)
                {
                    Curve? trimmed = dup.Trim(t0, t1);
                    if (trimmed is not null)
                    {
                        dup.Dispose();
                        dup = trimmed;
                    }
                }
            }

            if (spec.FlipDirection && !ctx.IsFullCurvePreOriented)
                dup.Reverse();

            return dup;
        }
        catch
        {
            dup.Dispose();
            return null;
        }
    }

    private static EdgeBoundaryInput WithAdjacentTangents(
        EdgeBoundaryInput src,
        Vector3d startInward,
        Vector3d endInward)
    {
        Vec3? adjStart = TryToUnitVec3(startInward) ?? src.AdjacentStartTangent;
        Vec3? adjEnd = TryToUnitVec3(endInward) ?? src.AdjacentEndTangent;

        return new EdgeBoundaryInput
        {
            Samples = src.Samples,
            UntrimmedStrip = src.UntrimmedStrip,
            ExactCurve = src.ExactCurve,
            AdjacentStartTangent = adjStart,
            AdjacentEndTangent = adjEnd
        };
    }

    private static Vec3? TryToUnitVec3(Vector3d v) =>
        v.IsValid && v.Unitize() ? RhinoEdgeSampler.ToVec3(v) : null;

    private static EdgeBoundaryInput SampleInteriorGenCurve(
        RhinoDoc doc,
        ResolvedRailEdgeSpec spec,
        int sampleCount,
        bool rebuildByArcLength,
        out Curve? displayCurve)
    {
        displayCurve = null;
        var ordered = BoundaryChainSampler.OrderSegments(doc, spec.Segments, out Curve? joined);
        if (ordered.Count == 0 || joined is null || !joined.IsValid)
        {
            joined?.Dispose();
            using var fallbackCtx = SampleEdge(doc, spec, sampleCount, flipTangent: false, oppositeMidPoint: null);
            return fallbackCtx.BoundaryInput;
        }

        Curve active = joined;
        try
        {
            if (spec.IsTrimmed)
            {
                if (!active.NormalizedLengthParameter(spec.RangeStart, out double t0))
                    t0 = active.Domain.ParameterAt(spec.RangeStart);
                if (!active.NormalizedLengthParameter(spec.RangeEnd, out double t1))
                    t1 = active.Domain.ParameterAt(spec.RangeEnd);

                if (t1 > t0 + 1e-9)
                {
                    Curve? trimmed = active.Trim(t0, t1);
                    if (trimmed is not null)
                    {
                        active.Dispose();
                        active = trimmed;
                    }
                }
            }

            if (spec.FlipDirection)
                active.Reverse();

            ExactBoundaryCurve? exact = null;
            if (!rebuildByArcLength)
            {
                using NurbsCurve? nurbs = active.ToNurbsCurve();
                if (nurbs is not null && nurbs.Degree >= 1 && nurbs.SpanCount >= 1)
                {
                    exact = new ExactBoundaryCurve
                    {
                        Degree = nurbs.Degree,
                        Spans = nurbs.SpanCount,
                        IsUniform = false,
                        ControlPoints = Array.Empty<Vec3>()
                    };
                }
            }

            var samples = new EdgeSample[sampleCount];
            for (int i = 0; i < sampleCount; i++)
            {
                double uNorm = (double)i / (sampleCount - 1);
                double t;
                if (rebuildByArcLength)
                {
                    if (!active.NormalizedLengthParameter(uNorm, out t))
                        t = active.Domain.ParameterAt(uNorm);
                }
                else
                {
                    // Native curve domain parameter faithfully preserves non-uniform knot/CV parameterization.
                    t = active.Domain.ParameterAt(uNorm);
                }

                Point3d pt = active.PointAt(t);
                Vector3d tan = active.TangentAt(t);
                if (!tan.Unitize())
                    tan = Vector3d.XAxis;

                samples[i] = new EdgeSample(
                    NormalizedU: uNorm,
                    Position: RhinoEdgeSampler.ToVec3(pt),
                    EdgeTangent: RhinoEdgeSampler.ToVec3(tan),
                    CrossTangent: Vec3.YAxis,
                    SurfaceNormal: Vec3.ZAxis,
                    KappaEE: 0.0,
                    KappaEC: 0.0,
                    KappaCC: 0.0,
                    HasSurface: false);
            }

            displayCurve = active;
            active = null!;
            return new EdgeBoundaryInput
            {
                Samples = samples,
                ExactCurve = exact
            };
        }
        finally
        {
            active?.Dispose();
        }
    }

    private static EdgeBoundaryInput ReverseEdgeSamples(EdgeBoundaryInput src)
    {
        int n = src.Samples.Length;
        var rev = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            var s = src.Samples[n - 1 - i];
            rev[i] = s with
            {
                NormalizedU = 1.0 - System.Math.Clamp(s.NormalizedU, 0.0, 1.0),
                EdgeTangent = -s.EdgeTangent
            };
        }
        return new EdgeBoundaryInput
        {
            Samples = rev,
            UntrimmedStrip = src.UntrimmedStrip,
            ExactCurve = src.ExactCurve,
            AdjacentStartTangent = src.AdjacentStartTangent,
            AdjacentEndTangent = src.AdjacentEndTangent
        };
    }

    private static double ProjectPointToSampledEdgeParam(EdgeBoundaryInput edge, Vec3 pt, out double minDist)
    {
        var samples = edge.Samples;
        int n = samples.Length;
        if (n == 0)
        {
            minDist = double.MaxValue;
            return 0.0;
        }
        if (n == 1)
        {
            minDist = Vec3.Distance(pt, samples[0].Position);
            return System.Math.Clamp(samples[0].NormalizedU, 0.0, 1.0);
        }

        double bestDistSq = double.MaxValue;
        double bestU = 0.0;
        for (int i = 0; i < n - 1; i++)
        {
            Vec3 a = samples[i].Position;
            Vec3 b = samples[i + 1].Position;
            Vec3 ab = b - a;
            double abLenSq = ab.LengthSquared;
            double t = abLenSq > 1e-18
                ? System.Math.Clamp(Vec3.Dot(pt - a, ab) / abLenSq, 0.0, 1.0)
                : 0.0;
            Vec3 proj = a + ab * t;
            double dSq = (pt - proj).LengthSquared;
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestU = samples[i].NormalizedU + (samples[i + 1].NormalizedU - samples[i].NormalizedU) * t;
            }
        }

        minDist = System.Math.Sqrt(bestDistSq);
        return System.Math.Clamp(bestU, 0.0, 1.0);
    }

    private static bool AreStrictlyIncreasingInRange(double[] values, double minVal, double maxVal)
    {
        double prev = minVal;
        for (int i = 0; i < values.Length; i++)
        {
            double v = values[i];
            if (!double.IsFinite(v) || v <= prev + 1e-4 || v >= maxVal)
                return false;
            prev = v;
        }
        return true;
    }

    private static Point3d EvaluateSurfacePoint(BSplineSurfaceData surface, double u, double v, Point3d fallback)
    {
        try
        {
            BSplineBasis.EvaluateSurface(surface, u, v, out Vec3 pt, out _, out _, out _, out _, out _);
            Point3d p3 = RhinoEdgeSampler.ToPoint3d(pt);
            return p3.IsValid ? p3 : fallback;
        }
        catch
        {
            return fallback;
        }
    }
}
