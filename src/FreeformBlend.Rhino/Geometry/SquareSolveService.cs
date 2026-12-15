using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Core.Square;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Evaluated Square surface result ready for viewport rendering, continuity pill tags,
/// 4-edge deviation combs, or committing to RhinoDoc.
/// </summary>
public sealed class SquareSolveOutput : IDisposable
{
    public required SquareSolveResult SolveResult { get; init; }
    public required NurbsSurface Surface { get; init; }
    public required Brep Brep { get; init; }
    public required SquareBoundaryInput BoundaryInput { get; init; }
    public required SquareResolvedLoop ResolvedLoop { get; init; }

    /// <summary>Trimmed, oriented active boundary curves for conduit rendering (0=Edge1..3=Edge4).</summary>
    public Curve? Edge1Curve { get; init; }
    public Curve? Edge2Curve { get; init; }
    public Curve? Edge3Curve { get; init; }
    public Curve? Edge4Curve { get; init; }

    /// <summary>Resolved 3D corner points in order: [0]=SW, [1]=SE, [2]=NE, [3]=NW.</summary>
    public required Point3d[] Corners { get; init; }

    /// <summary>3D midpoint anchors for the 4 edge continuity pills (0=Edge1..3=Edge4).</summary>
    public required Point3d[] EdgeMidpoints { get; init; }

    /// <summary>Whether each edge has an underlying support surface (0=Edge1..3=Edge4).</summary>
    public required bool[] EdgeHasSurface { get; init; }

    /// <summary>Returns the trimmed active boundary curve for 0-based edge index (0=Edge1..3=Edge4).</summary>
    public Curve? GetEdgeCurve(int index) => index switch
    {
        0 => Edge1Curve,
        1 => Edge2Curve,
        2 => Edge3Curve,
        3 => Edge4Curve,
        _ => throw new ArgumentOutOfRangeException(nameof(index), index, "Edge index must be in [0, 3].")
    };

    public void Dispose()
    {
        Surface.Dispose();
        Brep.Dispose();
        Edge1Curve?.Dispose();
        Edge2Curve?.Dispose();
        Edge3Curve?.Dispose();
        Edge4Curve?.Dispose();
    }
}

/// <summary>
/// Central service evaluating a <see cref="SquareDefinition"/> into a disposable <see cref="SquareSolveOutput"/>.
/// </summary>
public static class SquareSolveService
{
    public static bool TrySolve(
        RhinoDoc doc,
        SquareDefinition def,
        out SquareSolveOutput? output,
        out string? error)
    {
        output = null;
        error = null;

        if (doc is null || def is null)
        {
            error = "Invalid document or Square definition.";
            return false;
        }

        if (def.Edge1Segments.Count == 0 ||
            def.Edge2Segments.Count == 0 ||
            def.Edge3Segments.Count == 0 ||
            def.Edge4Segments.Count == 0)
        {
            error = "All 4 boundary chains are required to solve a Square surface.";
            return false;
        }

        var contexts = new SampledBoundaryContext?[4];
        var edgeCurves = new Curve?[4];
        NurbsSurface? nurbs = null;
        Brep? brep = null;
        bool transferredToOutput = false;

        try
        {
            if (!SquareBoundaryResolver.TryResolveLoop(
                    doc,
                    def.Edge1Segments,
                    def.Edge2Segments,
                    def.Edge3Segments,
                    def.Edge4Segments,
                    out SquareResolvedLoop? loop,
                    out string? loopErr,
                    preserveOrder: true) || loop is null)
            {
                error = loopErr ?? "Failed to resolve 4-sided Square boundary loop.";
                return false;
            }

            var p = def.Parameters;
            int maxSegsU = System.Math.Max(loop.Edge1.Segments.Count, loop.Edge3.Segments.Count);
            int maxSegsV = System.Math.Max(loop.Edge2.Segments.Count, loop.Edge4.Segments.Count);

            int explicitUCount = System.Math.Clamp(p.UDegree, 1, 9) + System.Math.Clamp(p.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
            int explicitVCount = System.Math.Clamp(p.VDegree, 1, 9) + System.Math.Clamp(p.VSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);

            int samplesU = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(65, maxSegsU * 25), 65, 129)
                : System.Math.Clamp(System.Math.Max(33, System.Math.Max(maxSegsU * 17, explicitUCount * 3 + 1)), 33, 129);

            int samplesV = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(65, maxSegsV * 25), 65, 129)
                : System.Math.Clamp(System.Math.Max(33, System.Math.Max(maxSegsV * 17, explicitVCount * 3 + 1)), 33, 129);

            // Opposite edge midpoint for each edge (used for COS departure & inward CrossTangent verification).
            Point3d[] oppMids =
            {
                loop.Edge3.Midpoint, // Opposite of Edge 1 (South) is Edge 3 (North)
                loop.Edge4.Midpoint, // Opposite of Edge 2 (East)  is Edge 4 (West)
                loop.Edge1.Midpoint, // Opposite of Edge 3 (North) is Edge 1 (South)
                loop.Edge2.Midpoint  // Opposite of Edge 4 (West)  is Edge 2 (East)
            };

            // Adjacent edge departure tangents pointing into the Square interior at each edge's Start and End corners.
            Vector3d[] startCornerInward =
            {
                loop.Edge4.StartTangent,  // Edge 1 (South) Start=SW -> Edge 4 (West) departs +V
                -loop.Edge1.EndTangent,   // Edge 2 (East)  Start=SE -> Edge 1 (South) departs -U
                -loop.Edge4.EndTangent,   // Edge 3 (North) Start=NW -> Edge 4 (West) departs -V
                loop.Edge1.StartTangent   // Edge 4 (West)  Start=SW -> Edge 1 (South) departs +U
            };
            Vector3d[] endCornerInward =
            {
                loop.Edge2.StartTangent,  // Edge 1 (South) End=SE -> Edge 2 (East) departs +V
                -loop.Edge3.EndTangent,   // Edge 2 (East)  End=NE -> Edge 3 (North) departs -U
                -loop.Edge2.EndTangent,   // Edge 3 (North) End=NE -> Edge 2 (East) departs -V
                loop.Edge3.StartTangent   // Edge 4 (West)  End=NW -> Edge 3 (North) departs +U
            };

            int[] sampleCounts = { samplesU, samplesV, samplesU, samplesV };
            var edgeHasSurface = new bool[4];

            for (int e = 0; e < 4; e++)
            {
                var spec = loop.GetEdge(e);
                Point3d interiorRef = oppMids[e].IsValid ? oppMids[e] : loop.Centroid;

                SampledBoundaryContext ctx = SampleEdge(doc, spec, sampleCounts[e], flipTangent: false, oppositeMidPoint: interiorRef);
                if (SquareBoundaryResolver.ShouldFlipCrossTangentInward(
                        ctx.BoundaryInput,
                        interiorRef,
                        startCornerInward[e],
                        endCornerInward[e]))
                {
                    ctx.Dispose();
                    ctx = SampleEdge(doc, spec, sampleCounts[e], flipTangent: true, oppositeMidPoint: interiorRef);
                }

                contexts[e] = ctx;
                edgeHasSurface[e] = spec.Segments.Exists(s => s.HasSupportSurface) &&
                                    ctx.BoundaryInput.Samples.Length > 0 &&
                                    Array.Exists(ctx.BoundaryInput.Samples, s => s.HasSurface);

                edgeCurves[e] = ExtractTrimmedOrientedCurve(ctx, spec);
            }

            var boundaryInput = new SquareBoundaryInput
            {
                Edge1 = WithAdjacentTangents(contexts[0]!.BoundaryInput, startCornerInward[0], endCornerInward[0]),
                Edge2 = WithAdjacentTangents(contexts[1]!.BoundaryInput, startCornerInward[1], endCornerInward[1]),
                Edge3 = WithAdjacentTangents(contexts[2]!.BoundaryInput, startCornerInward[2], endCornerInward[2]),
                Edge4 = WithAdjacentTangents(contexts[3]!.BoundaryInput, startCornerInward[3], endCornerInward[3])
            };

            double posTol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
            SquareSolveResult solved = SquareSolver.Solve(boundaryInput, p, positionTolerance: posTol);
            if (!solved.Success || solved.Surface is null)
            {
                error = solved.ErrorMessage ?? "Square solver did not produce a valid surface.";
                return false;
            }

            nurbs = RhinoSurfaceBuilder.ToNurbsSurface(solved.Surface);
            brep = nurbs.ToBrep() ?? throw new InvalidOperationException("Failed to convert Square NurbsSurface to Brep.");

            // Compute 3D midpoint anchors on the solved surface boundaries for viewport continuity pills.
            var midpoints = new Point3d[4];
            midpoints[0] = EvaluateSurfacePoint(solved.Surface, 0.5, 0.0, loop.Edge1.Midpoint);
            midpoints[1] = EvaluateSurfacePoint(solved.Surface, 1.0, 0.5, loop.Edge2.Midpoint);
            midpoints[2] = EvaluateSurfacePoint(solved.Surface, 0.5, 1.0, loop.Edge3.Midpoint);
            midpoints[3] = EvaluateSurfacePoint(solved.Surface, 0.0, 0.5, loop.Edge4.Midpoint);

            var cornersCopy = new Point3d[4];
            Array.Copy(loop.Corners, cornersCopy, 4);

            output = new SquareSolveOutput
            {
                SolveResult = solved,
                Surface = nurbs,
                Brep = brep,
                BoundaryInput = boundaryInput,
                ResolvedLoop = loop,
                Edge1Curve = edgeCurves[0],
                Edge2Curve = edgeCurves[1],
                Edge3Curve = edgeCurves[2],
                Edge4Curve = edgeCurves[3],
                Corners = cornersCopy,
                EdgeMidpoints = midpoints,
                EdgeHasSurface = edgeHasSurface
            };

            transferredToOutput = true;
            return true;
        }
        catch (Exception ex)
        {
            error = ex.Message;
            return false;
        }
        finally
        {
            for (int e = 0; e < 4; e++)
                contexts[e]?.Dispose();

            if (!transferredToOutput)
            {
                nurbs?.Dispose();
                brep?.Dispose();
                for (int e = 0; e < 4; e++)
                    edgeCurves[e]?.Dispose();
            }
        }
    }

    private static SampledBoundaryContext SampleEdge(
        RhinoDoc doc,
        ResolvedSquareEdgeSpec spec,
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

    private static Curve? ExtractTrimmedOrientedCurve(SampledBoundaryContext ctx, ResolvedSquareEdgeSpec spec)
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

    private static Vec3? TryToUnitVec3(Vector3d v)
    {
        if (!v.IsValid || !v.Unitize())
            return null;
        return RhinoEdgeSampler.ToVec3(v);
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
