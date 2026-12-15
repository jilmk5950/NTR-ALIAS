using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Resolved parameterization range, orientation, and source index for one boundary of a Square loop.
/// </summary>
public readonly record struct ResolvedSquareEdgeSpec(
    int SourceIndex,
    List<BoundarySegmentRef> Segments,
    double RangeStart,
    double RangeEnd,
    bool FlipDirection,
    bool IsTrimmed,
    Point3d Midpoint,
    Vector3d StartTangent = default,
    Vector3d EndTangent = default);

/// <summary>
/// Resolved 4-boundary topology for an Alias-style Square surface:
///   Edge 0 (South, v=0): u: 0 -> 1 (SW -> SE)
///   Edge 1 (East,  u=1): v: 0 -> 1 (SE -> NE)
///   Edge 2 (North, v=1): u: 0 -> 1 (NW -> NE)
///   Edge 3 (West,  u=0): v: 0 -> 1 (SW -> NW)
/// Corners: [0]=SW, [1]=SE, [2]=NE, [3]=NW.
/// </summary>
public sealed class SquareResolvedLoop
{
    public required ResolvedSquareEdgeSpec Edge1 { get; init; }
    public required ResolvedSquareEdgeSpec Edge2 { get; init; }
    public required ResolvedSquareEdgeSpec Edge3 { get; init; }
    public required ResolvedSquareEdgeSpec Edge4 { get; init; }

    /// <summary>Resolved 3D corner points in order: [0]=SW, [1]=SE, [2]=NE, [3]=NW.</summary>
    public required Point3d[] Corners { get; init; }

    /// <summary>3D corner gaps in order: [0]=SW, [1]=SE, [2]=NE, [3]=NW.</summary>
    public required double[] CornerGaps { get; init; }

    public double MaxCornerGap { get; init; }
    public Point3d Centroid { get; init; }

    public ResolvedSquareEdgeSpec GetEdge(int index) => index switch
    {
        0 => Edge1,
        1 => Edge2,
        2 => Edge3,
        3 => Edge4,
        _ => throw new ArgumentOutOfRangeException(nameof(index), index, "Edge index must be in [0, 3].")
    };
}

/// <summary>
/// Resolves 4 picked Square boundary chains into a canonical closed loop anchored at Edge 1 (South):
/// automatic topological loop ordering, curve-curve intersection / closest-point corner trimming,
/// consistent (+U / +V) parameterization orientation, inward CrossTangent orientation verification,
/// and initial U/V degree &amp; span structure probing.
/// </summary>
public static class SquareBoundaryResolver
{
    private readonly record struct CornerMatch(
        double ParamA,
        double ParamB,
        double FracA,
        double FracB,
        Point3d Point,
        double Gap);

    private static readonly int[][] CandidatePermutations =
    {
        new[] { 1, 2, 3 }, // E=1, N=2, W=3
        new[] { 1, 3, 2 }, // E=1, N=3, W=2
        new[] { 2, 1, 3 }, // E=2, N=1, W=3
        new[] { 2, 3, 1 }, // E=2, N=3, W=1
        new[] { 3, 1, 2 }, // E=3, N=1, W=2
        new[] { 3, 2, 1 }  // E=3, N=2, W=1
    };

    /// <summary>
    /// Orders 4 arbitrary picked boundary lists into canonical Square order anchored at boundary 0:
    /// [0]=Edge1 (South), [1]=Edge2 (East), [2]=Edge3 (North), [3]=Edge4 (West).
    /// </summary>
    public static bool TryOrderPickedBoundaries(
        RhinoDoc doc,
        IReadOnlyList<List<BoundarySegmentRef>> pickedBoundaries,
        out List<BoundarySegmentRef>[] orderedBoundaries,
        out SquareResolvedLoop? resolvedLoop,
        out string? error)
    {
        orderedBoundaries = Array.Empty<List<BoundarySegmentRef>>();
        resolvedLoop = null;
        error = null;

        if (pickedBoundaries is null || pickedBoundaries.Count != 4)
        {
            error = "Exactly 4 boundary chains are required for Square.";
            return false;
        }

        if (!TryResolveLoop(
                doc,
                pickedBoundaries[0],
                pickedBoundaries[1],
                pickedBoundaries[2],
                pickedBoundaries[3],
                out resolvedLoop,
                out error) || resolvedLoop is null)
        {
            return false;
        }

        orderedBoundaries = new[]
        {
            new List<BoundarySegmentRef>(resolvedLoop.Edge1.Segments),
            new List<BoundarySegmentRef>(resolvedLoop.Edge2.Segments),
            new List<BoundarySegmentRef>(resolvedLoop.Edge3.Segments),
            new List<BoundarySegmentRef>(resolvedLoop.Edge4.Segments)
        };
        return true;
    }

    /// <summary>
    /// Resolves loop ordering (anchored at <paramref name="boundary1"/>), corner intersections / trimming ranges,
    /// and consistent +U / +V orientation for 4 boundary chains.
    /// When <paramref name="preserveOrder"/> is true, keeps the canonical input order (0=South, 1=East, 2=North, 3=West)
    /// without permuting edges, so persisted <c>Parameters.Edge1..Edge4</c> bindings never swap during edits or History Replay.
    /// </summary>
    public static bool TryResolveLoop(
        RhinoDoc doc,
        List<BoundarySegmentRef> boundary1,
        List<BoundarySegmentRef> boundary2,
        List<BoundarySegmentRef> boundary3,
        List<BoundarySegmentRef> boundary4,
        out SquareResolvedLoop? resolvedLoop,
        out string? error,
        bool preserveOrder = false)
    {
        resolvedLoop = null;
        error = null;

        var rawLists = new[] { boundary1, boundary2, boundary3, boundary4 };
        for (int i = 0; i < 4; i++)
        {
            if (rawLists[i] is null || rawLists[i].Count == 0)
            {
                error = $"Boundary {i + 1} has no valid segments.";
                return false;
            }
        }

        var rawCurves = new Curve?[4];
        try
        {
            double maxCurveLen = 0.0;
            for (int i = 0; i < 4; i++)
            {
                var ordered = BoundaryChainSampler.OrderSegments(doc, rawLists[i], out Curve? joined);
                if (ordered.Count == 0 || joined is null || !joined.IsValid)
                {
                    joined?.Dispose();
                    error = $"Failed to extract geometry for Boundary {i + 1}.";
                    return false;
                }

                double len = joined.GetLength();
                if (len <= 1e-6)
                {
                    joined.Dispose();
                    error = $"Boundary {i + 1} has zero length.";
                    return false;
                }

                rawCurves[i] = joined;
                if (len > maxCurveLen)
                    maxCurveLen = len;
            }

            double intersectTol = System.Math.Max(doc.ModelAbsoluteTolerance * 5.0, 1e-3);

            // Precompute pairwise corner matches between all 6 unordered pairs of curves.
            var pairMatches = new CornerMatch[4, 4];
            for (int a = 0; a < 4; a++)
            {
                for (int b = a + 1; b < 4; b++)
                {
                    CornerMatch m = ComputeBestCornerMatch(rawCurves[a]!, rawCurves[b]!, intersectTol);
                    pairMatches[a, b] = m;
                    pairMatches[b, a] = new CornerMatch(m.ParamB, m.ParamA, m.FracB, m.FracA, m.Point, m.Gap);
                }
            }

            // Evaluate all 6 permutations of (East, North, West) anchored at South = 0,
            // or lock to the identity permutation (0, 1, 2, 3) when preserveOrder is requested.
            int bestPermIdx = -1;
            double bestScore = double.MaxValue;
            bool bestRequiresSouthFlip = false;
            int permCount = preserveOrder ? 1 : CandidatePermutations.Length;

            for (int pIdx = 0; pIdx < permCount; pIdx++)
            {
                int iS = 0;
                int iE = CandidatePermutations[pIdx][0];
                int iN = CandidatePermutations[pIdx][1];
                int iW = CandidatePermutations[pIdx][2];

                CornerMatch sw = pairMatches[iS, iW]; // A=S, B=W
                CornerMatch se = pairMatches[iS, iE]; // A=S, B=E
                CornerMatch ne = pairMatches[iN, iE]; // A=N, B=E
                CornerMatch nw = pairMatches[iN, iW]; // A=N, B=W

                double spanS = System.Math.Abs(se.FracA - sw.FracA);
                double spanE = System.Math.Abs(ne.FracB - se.FracB);
                double spanN = System.Math.Abs(ne.FracA - nw.FracA);
                double spanW = System.Math.Abs(nw.FracB - sw.FracB);

                double gapSum = sw.Gap + se.Gap + ne.Gap + nw.Gap;
                double penalty = 0.0;

                // Heavily penalize degenerate / collapsed edge spans.
                const double minSpan = 0.02;
                if (spanS < minSpan) penalty += (minSpan - spanS) * maxCurveLen * 20.0 + maxCurveLen;
                if (spanE < minSpan) penalty += (minSpan - spanE) * maxCurveLen * 20.0 + maxCurveLen;
                if (spanN < minSpan) penalty += (minSpan - spanN) * maxCurveLen * 20.0 + maxCurveLen;
                if (spanW < minSpan) penalty += (minSpan - spanW) * maxCurveLen * 20.0 + maxCurveLen;

                // Prefer permutations where Edge 1 (South) runs naturally from SW -> SE without flipping.
                bool southNeedsFlip = sw.FracA > se.FracA;
                if (southNeedsFlip)
                    penalty += System.Math.Max(intersectTol * 10.0, 1e-2);

                double score = gapSum + penalty;
                if (score < bestScore)
                {
                    bestScore = score;
                    bestPermIdx = pIdx;
                    bestRequiresSouthFlip = southNeedsFlip;
                }
            }

            if (bestPermIdx < 0)
            {
                error = "Could not resolve a valid 4-sided loop from the selected boundaries.";
                return false;
            }

            int sIdx = 0;
            int eIdx = CandidatePermutations[bestPermIdx][0];
            int nIdx = CandidatePermutations[bestPermIdx][1];
            int wIdx = CandidatePermutations[bestPermIdx][2];

            CornerMatch cSW = pairMatches[sIdx, wIdx];
            CornerMatch cSE = pairMatches[sIdx, eIdx];
            CornerMatch cNE = pairMatches[nIdx, eIdx];
            CornerMatch cNW = pairMatches[nIdx, wIdx];

            // Build trimmed & oriented edge specs:
            // Edge 1 (South): SW -> SE (+U)
            var spec1 = BuildEdgeSpec(sIdx, rawLists[sIdx], rawCurves[sIdx]!, cSW.FracA, cSE.FracA, forceFlipCheck: bestRequiresSouthFlip);
            // Edge 2 (East):  SE -> NE (+V)
            var spec2 = BuildEdgeSpec(eIdx, rawLists[eIdx], rawCurves[eIdx]!, cSE.FracB, cNE.FracB, forceFlipCheck: false);
            // Edge 3 (North): NW -> NE (+U)
            var spec3 = BuildEdgeSpec(nIdx, rawLists[nIdx], rawCurves[nIdx]!, cNW.FracA, cNE.FracA, forceFlipCheck: false);
            // Edge 4 (West):  SW -> NW (+V)
            var spec4 = BuildEdgeSpec(wIdx, rawLists[wIdx], rawCurves[wIdx]!, cSW.FracB, cNW.FracB, forceFlipCheck: false);

            var corners = new[] { cSW.Point, cSE.Point, cNE.Point, cNW.Point };
            var gaps = new[] { cSW.Gap, cSE.Gap, cNE.Gap, cNW.Gap };
            double maxGap = System.Math.Max(System.Math.Max(cSW.Gap, cSE.Gap), System.Math.Max(cNE.Gap, cNW.Gap));
            Point3d centroid = 0.25 * (spec1.Midpoint + spec2.Midpoint + spec3.Midpoint + spec4.Midpoint);

            resolvedLoop = new SquareResolvedLoop
            {
                Edge1 = spec1,
                Edge2 = spec2,
                Edge3 = spec3,
                Edge4 = spec4,
                Corners = corners,
                CornerGaps = gaps,
                MaxCornerGap = maxGap,
                Centroid = centroid
            };

            return true;
        }
        finally
        {
            for (int i = 0; i < rawCurves.Length; i++)
                rawCurves[i]?.Dispose();
        }
    }

    /// <summary>
    /// Checks whether a sampled boundary's <see cref="EdgeSample.CrossTangent"/> vectors point into the
    /// interior of the Square patch using both the adjacent edge departure tangents at the start/end corners
    /// (primary signal, robust on steep domes and 3-way corner trims) and the opposite edge midpoint / centroid.
    /// Returns true if the edge needs its cross-tangent flipped 180 degrees.
    /// </summary>
    public static bool ShouldFlipCrossTangentInward(
        EdgeBoundaryInput input,
        Point3d interiorTarget,
        Vector3d? startCornerInwardDir = null,
        Vector3d? endCornerInwardDir = null)
    {
        if (input?.Samples is null || input.Samples.Length == 0)
            return false;

        int n = input.Samples.Length;

        // 1. Primary signal: check CrossTangent against the adjacent boundary departure tangents at Start and End corners.
        double cornerDotSum = 0.0;
        int cornerVotes = 0;

        if (startCornerInwardDir.HasValue && TryFindNearEndSurfaceSample(input.Samples, fromStart: true, out EdgeSample sStart))
        {
            if (TryProjectUnitIntoTangentPlane(startCornerInwardDir.Value, sStart.SurfaceNormal, out Vec3 projStart))
            {
                cornerDotSum += Vec3.Dot(sStart.CrossTangent, projStart);
                cornerVotes++;
            }
        }

        if (endCornerInwardDir.HasValue && TryFindNearEndSurfaceSample(input.Samples, fromStart: false, out EdgeSample sEnd))
        {
            if (TryProjectUnitIntoTangentPlane(endCornerInwardDir.Value, sEnd.SurfaceNormal, out Vec3 projEnd))
            {
                cornerDotSum += Vec3.Dot(sEnd.CrossTangent, projEnd);
                cornerVotes++;
            }
        }

        if (cornerVotes == 2)
        {
            double avgCornerDot = cornerDotSum * 0.5;
            if (avgCornerDot < -0.15)
                return true;
            if (avgCornerDot > 0.15)
                return false;
        }

        // 2. Secondary signal: interior average alignment toward opposite edge midpoint / patch centroid.
        double avgMidDot = 0.0;
        int midCount = 0;
        if (interiorTarget.IsValid)
        {
            int iLo = System.Math.Max(0, n / 6);
            int iHi = System.Math.Min(n - 1, n - 1 - n / 6);
            if (iLo > iHi) { iLo = 0; iHi = n - 1; }

            double dotSum = 0.0;
            var targetVec = RhinoEdgeSampler.ToVec3(interiorTarget);

            for (int i = iLo; i <= iHi; i++)
            {
                var s = input.Samples[i];
                if (!s.HasSurface)
                    continue;

                Vec3 toInterior = targetVec - s.Position;
                Vec3 inPlane = toInterior - s.SurfaceNormal * Vec3.Dot(toInterior, s.SurfaceNormal);
                double inPlaneLen = inPlane.Length;
                double toInteriorLen = toInterior.Length;
                Vec3 refDir = inPlaneLen > 1e-6
                    ? inPlane / inPlaneLen
                    : (toInteriorLen > 1e-6 ? toInterior / toInteriorLen : Vec3.Zero);
                if (refDir.LengthSquared <= 1e-12)
                    continue;

                dotSum += Vec3.Dot(s.CrossTangent, refDir);
                midCount++;
            }

            if (midCount > 0)
                avgMidDot = dotSum / midCount;
        }

        if (cornerVotes > 0 && midCount > 0)
        {
            double avgCornerDot = cornerDotSum / cornerVotes;
            double combined = 0.6 * avgCornerDot + 0.4 * avgMidDot;
            return combined < -0.15;
        }

        if (cornerVotes > 0)
            return (cornerDotSum / cornerVotes) < -0.15;

        if (midCount > 0)
            return avgMidDot < -0.15;

        return false;
    }

    private static bool TryFindNearEndSurfaceSample(EdgeSample[] samples, bool fromStart, out EdgeSample found)
    {
        int n = samples.Length;
        int maxSearch = System.Math.Max(1, n / 6);
        if (fromStart)
        {
            for (int i = 0; i < System.Math.Min(n, maxSearch); i++)
            {
                if (samples[i].HasSurface)
                {
                    found = samples[i];
                    return true;
                }
            }
        }
        else
        {
            for (int i = n - 1; i >= System.Math.Max(0, n - maxSearch); i--)
            {
                if (samples[i].HasSurface)
                {
                    found = samples[i];
                    return true;
                }
            }
        }

        found = default;
        return false;
    }

    private static bool TryProjectUnitIntoTangentPlane(Vector3d dir3d, Vec3 surfaceNormal, out Vec3 projectedUnit)
    {
        projectedUnit = Vec3.Zero;
        if (!dir3d.IsValid || !dir3d.Unitize())
            return false;

        Vec3 dir = RhinoEdgeSampler.ToVec3(dir3d);
        Vec3 inPlane = dir - surfaceNormal * Vec3.Dot(dir, surfaceNormal);
        double inPlaneLen = inPlane.Length;
        if (inPlaneLen > 0.15)
        {
            projectedUnit = inPlane / inPlaneLen;
            return true;
        }

        // Nearly perpendicular to tangent plane: fall back to raw 3D direction only if non-zero.
        projectedUnit = dir;
        return true;
    }

    /// <summary>
    /// Probes initial U/V degree and span counts from the 4 resolved Square boundaries
    /// (Edges 1 &amp; 3 govern U; Edges 2 &amp; 4 govern V) for Explicit Control defaults.
    /// </summary>
    public static void ProbeInitialStructure(
        RhinoDoc doc,
        SquareResolvedLoop loop,
        out int initialUDegree,
        out int initialUSpans,
        out int initialVDegree,
        out int initialVSpans)
    {
        ProbeDirectionStructure(doc, loop.Edge1, loop.Edge3, out initialUDegree, out initialUSpans);
        ProbeDirectionStructure(doc, loop.Edge4, loop.Edge2, out initialVDegree, out initialVSpans);
    }

    private static void ProbeDirectionStructure(
        RhinoDoc doc,
        ResolvedSquareEdgeSpec edgeA,
        ResolvedSquareEdgeSpec edgeB,
        out int degree,
        out int spans)
    {
        degree = 5;
        spans = 1;

        bool aIsSingle = edgeA.Segments.Count == 1;
        bool bIsSingle = edgeB.Segments.Count == 1;

        if (aIsSingle && bIsSingle)
        {
            try
            {
                using var ctxA = RhinoEdgeSampler.SampleContextFromSegment(
                    doc, edgeA.Segments[0], edgeA.RangeStart, edgeA.RangeEnd, edgeA.FlipDirection, sampleCount: 3);
                using var ctxB = RhinoEdgeSampler.SampleContextFromSegment(
                    doc, edgeB.Segments[0], edgeB.RangeStart, edgeB.RangeEnd, edgeB.FlipDirection, sampleCount: 3);

                bool hasA = SingleSpanBlendSolver.TryGetBoundaryStructure(ctxA.BoundaryInput, out int degA, out int spA, out _);
                bool hasB = SingleSpanBlendSolver.TryGetBoundaryStructure(ctxB.BoundaryInput, out int degB, out int spB, out _);

                if (hasA && hasB)
                {
                    degree = System.Math.Clamp(System.Math.Max(degA, degB), 1, 9);
                    spans = System.Math.Clamp(System.Math.Max(spA, spB), 1, SingleSpanBlendSolver.MaxExplicitSpans);
                }
                else if (hasA || hasB)
                {
                    int knownDeg = hasA ? degA : degB;
                    int knownSpans = hasA ? spA : spB;
                    degree = System.Math.Clamp(System.Math.Max(5, knownDeg), 1, 9);
                    spans = System.Math.Clamp(knownSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
                }
            }
            catch
            {
                // Keep defaults if probing fails.
            }
            return;
        }

        // Multi-segment chain on one or both opposing sides.
        spans = System.Math.Clamp(
            System.Math.Max(edgeA.Segments.Count, edgeB.Segments.Count),
            1,
            SingleSpanBlendSolver.MaxExplicitSpans);

        int maxDeg = 0;
        bool allResolved = true;
        try
        {
            foreach (var seg in edgeA.Segments)
            {
                using var ctx = RhinoEdgeSampler.SampleContextFromSegment(doc, seg, 0.0, 1.0, false, sampleCount: 3);
                if (SingleSpanBlendSolver.TryGetBoundaryStructure(ctx.BoundaryInput, out int d, out _, out _))
                    maxDeg = System.Math.Max(maxDeg, d);
                else
                    allResolved = false;
            }
            foreach (var seg in edgeB.Segments)
            {
                using var ctx = RhinoEdgeSampler.SampleContextFromSegment(doc, seg, 0.0, 1.0, false, sampleCount: 3);
                if (SingleSpanBlendSolver.TryGetBoundaryStructure(ctx.BoundaryInput, out int d, out _, out _))
                    maxDeg = System.Math.Max(maxDeg, d);
                else
                    allResolved = false;
            }

            if (maxDeg > 0)
                degree = System.Math.Clamp(allResolved ? maxDeg : System.Math.Max(5, maxDeg), 1, 9);
        }
        catch
        {
            // Keep default degree 5 if probing fails.
        }
    }

    private static ResolvedSquareEdgeSpec BuildEdgeSpec(
        int sourceIndex,
        List<BoundarySegmentRef> segments,
        Curve curve,
        double startFrac,
        double endFrac,
        bool forceFlipCheck)
    {
        _ = forceFlipCheck;
        bool flip = startFrac > endFrac;
        double r0 = flip ? endFrac : startFrac;
        double r1 = flip ? startFrac : endFrac;

        // Snap near-endpoints to exact [0, 1] so untrimmed natural edges keep exact CV structure.
        const double snapTol = 1e-4;
        if (r0 < snapTol) r0 = 0.0;
        if (r1 > 1.0 - snapTol) r1 = 1.0;
        if (r1 - r0 < 1e-4)
        {
            r0 = 0.0;
            r1 = 1.0;
        }

        bool isTrimmed = r0 > 0.0 || r1 < 1.0;
        double midFrac = 0.5 * (r0 + r1);
        if (!curve.NormalizedLengthParameter(midFrac, out double tMid))
            tMid = curve.Domain.ParameterAt(midFrac);
        Point3d midPt = curve.PointAt(tMid);

        double startEdgeFrac = flip ? r1 : r0;
        double endEdgeFrac = flip ? r0 : r1;
        if (!curve.NormalizedLengthParameter(startEdgeFrac, out double tStart))
            tStart = curve.Domain.ParameterAt(startEdgeFrac);
        if (!curve.NormalizedLengthParameter(endEdgeFrac, out double tEnd))
            tEnd = curve.Domain.ParameterAt(endEdgeFrac);

        Vector3d startTan = curve.TangentAt(tStart);
        Vector3d endTan = curve.TangentAt(tEnd);
        if (flip)
        {
            startTan.Reverse();
            endTan.Reverse();
        }
        startTan.Unitize();
        endTan.Unitize();

        return new ResolvedSquareEdgeSpec(
            SourceIndex: sourceIndex,
            Segments: segments,
            RangeStart: r0,
            RangeEnd: r1,
            FlipDirection: flip,
            IsTrimmed: isTrimmed,
            Midpoint: midPt,
            StartTangent: startTan,
            EndTangent: endTan);
    }

    private static CornerMatch ComputeBestCornerMatch(Curve curveA, Curve curveB, double intersectTol)
    {
        // 1. Prefer exact 3D curve-curve intersection (handles overshooting / T-junction / # grid curves).
        var events = Intersection.CurveCurve(curveA, curveB, intersectTol, intersectTol);
        if (events is { Count: > 0 })
        {
            bool found = false;
            double bestGap = double.MaxValue;
            double bestParamA = 0.0;
            double bestParamB = 0.0;
            Point3d bestPt = Point3d.Unset;

            for (int i = 0; i < events.Count; i++)
            {
                var ev = events[i];
                if (!ev.IsPoint)
                    continue;

                double gap = ev.PointA.DistanceTo(ev.PointB);
                if (!found || gap < bestGap)
                {
                    found = true;
                    bestGap = gap;
                    bestParamA = ev.ParameterA;
                    bestParamB = ev.ParameterB;
                    bestPt = 0.5 * (ev.PointA + ev.PointB);
                }
            }

            if (found)
            {
                return new CornerMatch(
                    bestParamA,
                    bestParamB,
                    GetNormalizedLengthFraction(curveA, bestParamA),
                    GetNormalizedLengthFraction(curveB, bestParamB),
                    bestPt,
                    bestGap);
            }
        }

        // 2. Fallback: global closest points between the two curves (handles small gaps or slight misses).
        if (curveA.ClosestPoints(curveB, out Point3d ptA, out Point3d ptB) &&
            curveA.ClosestPoint(ptA, out double tA) &&
            curveB.ClosestPoint(ptB, out double tB))
        {
            return new CornerMatch(
                tA,
                tB,
                GetNormalizedLengthFraction(curveA, tA),
                GetNormalizedLengthFraction(curveB, tB),
                0.5 * (ptA + ptB),
                ptA.DistanceTo(ptB));
        }

        // 3. Final fallback: closest endpoint pair.
        Point3d[] ptsA = { curveA.PointAtStart, curveA.PointAtEnd };
        double[] paramsA = { curveA.Domain.T0, curveA.Domain.T1 };
        double[] fracsA = { 0.0, 1.0 };

        Point3d[] ptsB = { curveB.PointAtStart, curveB.PointAtEnd };
        double[] paramsB = { curveB.Domain.T0, curveB.Domain.T1 };
        double[] fracsB = { 0.0, 1.0 };

        double minDist = double.MaxValue;
        int bi = 0, bj = 0;
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                double d = ptsA[i].DistanceTo(ptsB[j]);
                if (d < minDist)
                {
                    minDist = d;
                    bi = i;
                    bj = j;
                }
            }
        }

        return new CornerMatch(
            paramsA[bi],
            paramsB[bj],
            fracsA[bi],
            fracsB[bj],
            0.5 * (ptsA[bi] + ptsB[bj]),
            minDist);
    }

    private static double GetNormalizedLengthFraction(Curve curve, double t)
    {
        double tClamped = System.Math.Clamp(t, curve.Domain.T0, curve.Domain.T1);
        double totalLen = curve.GetLength();
        if (totalLen <= 1e-12)
            return curve.Domain.NormalizedParameterAt(tClamped);

        if (System.Math.Abs(tClamped - curve.Domain.T0) <= 1e-12)
            return 0.0;
        if (System.Math.Abs(tClamped - curve.Domain.T1) <= 1e-12)
            return 1.0;

        double subLen = curve.GetLength(new Interval(curve.Domain.T0, tClamped));
        return System.Math.Clamp(subLen / totalLen, 0.0, 1.0);
    }
}
