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
        output = null;
        error = null;

        if (doc is null || def is null)
        {
            error = "Invalid document or Rail definition.";
            return false;
        }

        var contexts = new SampledBoundaryContext?[4];
        var curves = new Curve?[4];
        NurbsSurface? nurbs = null;
        Brep? brep = null;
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

            int explicitUCount = System.Math.Clamp(p.UDegree, 1, 9) + System.Math.Clamp(p.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
            int explicitVCount = System.Math.Clamp(p.VDegree, 1, 9) + System.Math.Clamp(p.VSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);

            int samplesU = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(65, maxSegsU * 25), 65, 129)
                : System.Math.Clamp(System.Math.Max(33, System.Math.Max(maxSegsU * 17, explicitUCount * 3 + 1)), 33, 129);

            int samplesV = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(65, maxSegsV * 25), 65, 129)
                : System.Math.Clamp(System.Math.Max(33, System.Math.Max(maxSegsV * 17, explicitVCount * 3 + 1)), 33, 129);

            // Compute inward reference points and adjacent departure tangents for each boundary slot.
            Point3d[] interiorRefs =
            [
                topo.Gen2.HasValue ? topo.Gen2.Value.Midpoint : topo.Rail1.Midpoint, // Slot 0 (Gen 1)
                topo.Gen1.Midpoint,                                                  // Slot 1 (Gen 2)
                topo.Rail2.HasValue ? topo.Rail2.Value.Midpoint : topo.Gen1.Midpoint,// Slot 2 (Rail 1)
                topo.Rail1.Midpoint                                                  // Slot 3 (Rail 2)
            ];

            Vector3d[] startInward =
            [
                topo.Rail1.StartTangent,                                             // Gen 1 start (v=0): Rail 1 departs +U
                -topo.Rail1.EndTangent,                                              // Gen 2 start (v=0): Rail 1 departs -U
                topo.Gen1.StartTangent,                                              // Rail 1 start (u=0): Gen 1 departs +V
                -topo.Gen1.EndTangent                                                // Rail 2 start (u=0): Gen 1 departs -V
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
                BoundaryCurves = curves,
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
            for (int s = 0; s < 4; s++)
                contexts[s]?.Dispose();

            if (!transferred)
            {
                nurbs?.Dispose();
                brep?.Dispose();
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
