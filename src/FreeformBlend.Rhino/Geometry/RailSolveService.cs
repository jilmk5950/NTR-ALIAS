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
    public required bool[] BoundaryActive { get; init; }
    public required bool[] BoundaryHasSurface { get; init; }
    public required int SamplesU { get; init; }
    public required int SamplesV { get; init; }
    public required int GenerationCount { get; init; }
    public required int RailCount { get; init; }

    public void Dispose()
    {
        for (int i = 0; i < BoundaryCurves.Length; i++)
            BoundaryCurves[i]?.Dispose();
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
            && cache.RailCount == p.EffectiveRailCount;

        NurbsSurface? nurbs = null;
        Brep? brep = null;
        Curve?[] outputCurves = new Curve?[4];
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
                ComputeRequiredSamples(p, maxSegsU, maxSegsV, isHistoryReplay: false, out requiredU, out requiredV);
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
                outputCurves[s] = activeCache.BoundaryCurves[s]?.DuplicateCurve();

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
                    outputCurves[s]?.Dispose();
            }
        }
    }

    private static void ComputeRequiredSamples(
        RailParameters p,
        int maxSegsU,
        int maxSegsV,
        bool isHistoryReplay,
        out int samplesU,
        out int samplesV)
    {
        if (isHistoryReplay)
        {
            samplesU = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(33, maxSegsU * 17), 33, 49)
                : 33;
            samplesV = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(33, maxSegsV * 17), 33, 49)
                : 33;
            return;
        }

        int explicitUCount = System.Math.Clamp(p.UDegree, 1, 9) + System.Math.Clamp(p.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
        int explicitVCount = System.Math.Clamp(p.VDegree, 1, 9) + System.Math.Clamp(p.VSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);

        samplesU = !p.ExplicitControl
            ? System.Math.Clamp(System.Math.Max(65, maxSegsU * 25), 65, 129)
            : System.Math.Clamp(System.Math.Max(33, System.Math.Max(maxSegsU * 17, explicitUCount * 3 + 1)), 33, 129);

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

            ComputeRequiredSamples(p, maxSegsU, maxSegsV, isHistoryReplay, out int samplesU, out int samplesV);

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

            for (int s = 0; s < 4; s++)
            {
                var specOpt = topo.GetSlot(s);
                if (!specOpt.HasValue)
                    continue;

                var spec = specOpt.Value;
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

            var boundaryInput = new RailBoundaryInput
            {
                Gen1 = WithAdjacentTangents(contexts[0]!.BoundaryInput, startInward[0], endInward[0]),
                Gen2 = contexts[1] is not null ? WithAdjacentTangents(contexts[1]!.BoundaryInput, startInward[1], endInward[1]) : null,
                Rail1 = WithAdjacentTangents(contexts[2]!.BoundaryInput, startInward[2], endInward[2]),
                Rail2 = contexts[3] is not null ? WithAdjacentTangents(contexts[3]!.BoundaryInput, startInward[3], endInward[3]) : null,
                MonoGen1AttachV = topo.MonoGen1AttachV,
                MonoRail1AttachU = topo.MonoRail1AttachU,
                MonoGen2AttachV = topo.MonoGen2AttachV
            };

            built = new RailSampledInputCache
            {
                Topology = topo,
                BoundaryInput = boundaryInput,
                BoundaryCurves = curves,
                BoundaryActive = active,
                BoundaryHasSurface = hasSurface,
                SamplesU = samplesU,
                SamplesV = samplesV,
                GenerationCount = p.EffectiveGenerationCount,
                RailCount = p.EffectiveRailCount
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

            if (!transferred)
            {
                for (int s = 0; s < 4; s++)
                    curves[s]?.Dispose();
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
