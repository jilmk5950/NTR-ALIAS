using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Orders, orients, auto-chains, and samples multi-segment continuous boundary chains
/// across single or multiple Rhino Breps/Curves.
/// </summary>
public static class BoundaryChainSampler
{
    public readonly record struct OrderedSegment(
        BoundarySegmentRef Ref,
        GeometryBase Geometry,
        bool Reversed,
        double CumStart,
        double CumEnd);

    /// <summary>
    /// Walks tangent-continuous open/naked surface edges starting from a seed Brep edge
    /// (both within the same Brep and across separate touching surfaces in the document).
    /// </summary>
    public static List<BoundarySegmentRef> AutoChainTangentEdges(
        RhinoDoc doc,
        BoundarySegmentRef seed,
        double gapTolerance = 0.05,
        double angleToleranceDeg = 18.0)
    {
        var result = new List<BoundarySegmentRef> { seed };
        var candidates = new List<(BoundarySegmentRef Ref, Point3d Start, Point3d End, Vector3d TanStart, Vector3d TanEnd, double Length)>();

        if (seed.EdgeIndex < 0)
        {
            // Standalone open curve chaining across normal, unlocked, visible curves in the document.
            foreach (var rhObj in doc.Objects.GetObjectList(new ObjectEnumeratorSettings
            {
                NormalObjects = true,
                LockedObjects = false,
                HiddenObjects = false,
                DeletedObjects = false,
                ObjectTypeFilter = ObjectType.Curve
            }))
            {
                if (rhObj.Geometry is not Curve crv)
                    continue;

                double len = crv.GetLength();
                double closedTol = System.Math.Max(1e-4, len * 1e-4);
                Point3d start = crv.PointAtStart;
                Point3d end = crv.PointAtEnd;
                if (crv.IsClosed || len <= 1e-6 || start.DistanceTo(end) <= closedTol)
                    continue;

                Vector3d ts = crv.TangentAtStart;
                Vector3d te = crv.TangentAtEnd;
                if (!ts.Unitize() || !te.Unitize())
                    continue;

                candidates.Add((new BoundarySegmentRef(rhObj.Id, -1, -1), start, end, ts, te, len));
            }
        }
        else
        {
            bool seedIsNaked = true;
            var seedObj = doc.Objects.FindId(seed.ObjectId);
            if (seedObj is not null &&
                RhinoEdgeSampler.TryResolveBrep(seedObj.Geometry, out Brep? seedBrep, out bool ownsSeedBrep) &&
                seedBrep is not null)
            {
                try
                {
                    if (seed.EdgeIndex < seedBrep.Edges.Count)
                        seedIsNaked = seedBrep.Edges[seed.EdgeIndex].Valence == EdgeAdjacency.Naked;
                }
                finally
                {
                    if (ownsSeedBrep)
                        seedBrep.Dispose();
                }
            }

            // Collect candidate open/naked (or seed-object interior) boundary edges across normal Breps/Surfaces/Extrusions.
            foreach (var rhObj in doc.Objects.GetObjectList(new ObjectEnumeratorSettings
            {
                NormalObjects = true,
                LockedObjects = false,
                HiddenObjects = false,
                DeletedObjects = false,
                ObjectTypeFilter = ObjectType.Brep | ObjectType.Surface | ObjectType.Extrusion
            }))
            {
                if (!seedIsNaked && rhObj.Id != seed.ObjectId)
                    continue;

                if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
                    continue;

                try
                {
                    for (int eIdx = 0; eIdx < brep.Edges.Count; eIdx++)
                    {
                        var edge = brep.Edges[eIdx];
                        if (seedIsNaked && edge.Valence != EdgeAdjacency.Naked)
                            continue;

                        double len = edge.GetLength();
                        double closedTol = System.Math.Max(1e-4, len * 1e-4);
                        Point3d start = edge.PointAtStart;
                        Point3d end = edge.PointAtEnd;
                        if (edge.IsClosed || len <= 1e-6 || start.DistanceTo(end) <= closedTol)
                            continue;

                        Vector3d ts = edge.TangentAtStart;
                        Vector3d te = edge.TangentAtEnd;
                        if (!ts.Unitize() || !te.Unitize())
                            continue;

                        int faceIdx = (rhObj.Id == seed.ObjectId && eIdx == seed.EdgeIndex && seed.FaceIndex >= 0)
                            ? seed.FaceIndex
                            : ResolveFirstFaceIndex(brep, edge);
                        if (faceIdx < 0)
                            continue;

                        candidates.Add((new BoundarySegmentRef(rhObj.Id, eIdx, faceIdx), start, end, ts, te, len));
                    }
                }
                finally
                {
                    if (ownsBrep)
                        brep.Dispose();
                }
            }
        }

        int seedIdx = candidates.FindIndex(c => c.Ref.ObjectId == seed.ObjectId && c.Ref.EdgeIndex == seed.EdgeIndex);
        if (seedIdx < 0)
            return result;

        var used = new HashSet<int> { seedIdx };
        double cosMin = System.Math.Cos(angleToleranceDeg * System.Math.PI / 180.0);
        double minLen = candidates[seedIdx].Length;
        double absTol = doc.ModelAbsoluteTolerance;

        // Grow forward from seed End
        Point3d tailPt = candidates[seedIdx].End;
        Vector3d tailTan = candidates[seedIdx].TanEnd;
        while (TryFindNextTangent(candidates, used, tailPt, tailTan, gapTolerance, minLen, absTol, cosMin,
            out int nextIdx, out bool nextReversed))
        {
            used.Add(nextIdx);
            minLen = System.Math.Min(minLen, candidates[nextIdx].Length);
            result.Add(candidates[nextIdx].Ref);
            tailPt = nextReversed ? candidates[nextIdx].Start : candidates[nextIdx].End;
            tailTan = nextReversed ? -candidates[nextIdx].TanStart : candidates[nextIdx].TanEnd;
        }

        // Grow backward from seed Start
        Point3d headPt = candidates[seedIdx].Start;
        Vector3d headTan = -candidates[seedIdx].TanStart; // outward backward direction
        while (TryFindNextTangent(candidates, used, headPt, headTan, gapTolerance, minLen, absTol, cosMin,
            out int prevIdx, out bool prevReversed))
        {
            used.Add(prevIdx);
            minLen = System.Math.Min(minLen, candidates[prevIdx].Length);
            result.Insert(0, candidates[prevIdx].Ref);
            headPt = prevReversed ? candidates[prevIdx].Start : candidates[prevIdx].End;
            headTan = prevReversed ? -candidates[prevIdx].TanStart : candidates[prevIdx].TanEnd;
        }

        return result;
    }

    /// <summary>
    /// Orders an arbitrary collection of picked segments into a head-to-tail continuous chain.
    /// </summary>
    public static List<OrderedSegment> OrderSegments(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> rawSegments,
        out Curve? joinedCurve,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        joinedCurve = null;
        if (rawSegments.Count == 0)
            return new List<OrderedSegment>();

        var items = new List<(BoundarySegmentRef Ref, GeometryBase Geom, Curve Crv)>();
        try
        {
            foreach (var seg in rawSegments)
            {
                GeometryBase? geom = null;
                if (seg.EdgeIndex >= 0 &&
                    parentBrepOverrides is not null &&
                    parentBrepOverrides.TryGetValue(seg.ObjectId, out Brep? overrideBrep) &&
                    overrideBrep is not null)
                {
                    geom = overrideBrep;
                }
                else
                {
                    var obj = doc.Objects.FindId(seg.ObjectId);
                    if (obj is null) continue;
                    geom = obj.Geometry;
                }

                Curve? crv = ExtractCurveFromSegment(doc, geom, seg, parentBrepOverrides);
                if (crv is null) continue;
                items.Add((seg, geom, crv));
            }

            if (items.Count == 0)
                return new List<OrderedSegment>();

            var ordered = new List<(int Index, bool Reversed)> { (0, false) };
            var used = new HashSet<int> { 0 };

            while (used.Count < items.Count)
            {
                var first = ordered[0];
                var last = ordered[^1];
                Point3d chainStart = first.Reversed ? items[first.Index].Crv.PointAtEnd : items[first.Index].Crv.PointAtStart;
                Point3d chainEnd = last.Reversed ? items[last.Index].Crv.PointAtStart : items[last.Index].Crv.PointAtEnd;

                int bestIdx = -1;
                bool attachToEnd = true;
                bool bestRev = false;
                double bestDist = double.MaxValue;

                for (int i = 0; i < items.Count; i++)
                {
                    if (used.Contains(i)) continue;
                    Point3d pStart = items[i].Crv.PointAtStart;
                    Point3d pEnd = items[i].Crv.PointAtEnd;

                    double dEndStart = chainEnd.DistanceTo(pStart);
                    if (dEndStart < bestDist) { bestDist = dEndStart; bestIdx = i; attachToEnd = true; bestRev = false; }

                    double dEndEnd = chainEnd.DistanceTo(pEnd);
                    if (dEndEnd < bestDist) { bestDist = dEndEnd; bestIdx = i; attachToEnd = true; bestRev = true; }

                    double dStartEnd = chainStart.DistanceTo(pEnd);
                    if (dStartEnd < bestDist) { bestDist = dStartEnd; bestIdx = i; attachToEnd = false; bestRev = false; }

                    double dStartStart = chainStart.DistanceTo(pStart);
                    if (dStartStart < bestDist) { bestDist = dStartStart; bestIdx = i; attachToEnd = false; bestRev = true; }
                }

                if (bestIdx < 0) break;
                used.Add(bestIdx);

                if (attachToEnd)
                    ordered.Add((bestIdx, bestRev));
                else
                    ordered.Insert(0, (bestIdx, bestRev));
            }

            var result = new List<OrderedSegment>(ordered.Count);
            if (ordered.Count == 1)
            {
                var (idx, rev) = ordered[0];
                Curve single = items[idx].Crv.DuplicateCurve();
                try
                {
                    if (rev) single.Reverse();
                    double len = System.Math.Max(single.GetLength(), 1e-7);
                    result.Add(new OrderedSegment(items[idx].Ref, items[idx].Geom, rev, 0.0, len));
                    joinedCurve = single;
                    return result;
                }
                catch
                {
                    single.Dispose();
                    throw;
                }
            }

            var poly = new PolyCurve();
            try
            {
                double cum = 0.0;
                foreach (var (idx, rev) in ordered)
                {
                    using var crv = items[idx].Crv.DuplicateCurve();
                    if (rev) crv.Reverse();
                    double len = System.Math.Max(crv.GetLength(), 1e-7);
                    if (!poly.AppendSegment(crv))
                        continue;
                    result.Add(new OrderedSegment(items[idx].Ref, items[idx].Geom, rev, cum, cum + len));
                    cum += len;
                }

                if (poly.SegmentCount == 0)
                {
                    poly.Dispose();
                    return new List<OrderedSegment>();
                }

                joinedCurve = poly;
                return result;
            }
            catch
            {
                poly.Dispose();
                throw;
            }
        }
        finally
        {
            foreach (var item in items)
                item.Crv.Dispose();
        }
    }

    public static bool ShouldAutoFlipSide2(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> side1Segments,
        IReadOnlyList<BoundarySegmentRef> side2Segments)
    {
        OrderSegments(doc, side1Segments, out Curve? c1);
        OrderSegments(doc, side2Segments, out Curve? c2);
        using (c1)
        using (c2)
        {
            if (c1 is null || c2 is null) return false;
            return RhinoEdgeSampler.ShouldAutoFlipCurves(c1, c2);
        }
    }

    /// <summary>
    /// Samples a multi-segment continuous boundary chain into a unified EdgeBoundaryInput
    /// with consistent surface normal orientation, per-segment differential G0/G1/G2/G3 evaluation,
    /// seam-synchronized multi-surface Modify Parameter support, Flow Control range/extension support,
    /// and end adjacent-edge tangents.
    /// </summary>
    public static SampledBoundaryContext SampleMultiSegmentContext(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> segments,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        int sampleCount,
        Point3d? extendStartTarget,
        Point3d? extendEndTarget,
        bool exactSampleCount = false,
        bool applyRangeAfterExtend = false,
        bool flipTangent = false,
        double parameterOffset = 0.0,
        Point3d? oppositeMidPoint = null,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        var ordered = OrderSegments(doc, segments, out Curve? joinedRaw, parentBrepOverrides);
        if (ordered.Count == 0 || joinedRaw is null)
        {
            joinedRaw?.Dispose();
            throw new InvalidOperationException("No valid boundary segments found in chain.");
        }

        double totalLen = ordered[^1].CumEnd;
        double r0 = System.Math.Clamp(rangeStart, 0.0, 1.0 - 1e-5);
        double r1 = System.Math.Clamp(rangeEnd, r0 + 1e-5, 1.0);
        double paramShift = System.Math.Clamp(parameterOffset, 0.0, 0.90);

        bool hasExtension = extendStartTarget.HasValue || extendEndTarget.HasValue;
        Curve activeCurve = joinedRaw;

        // Pre-resolve segment curves (oriented along chain) and Breps (including Extrusions) once outside the sample loop.
        var segCurves = new Curve?[ordered.Count];
        var segBreps = new (Brep? Brep, bool Owns)[ordered.Count];
        NurbsSurface?[]? chainBaseNurbs = null;
        RhinoEdgeSampler.SegmentIsoMeta[]? chainIsoMetas = null;
        double[]? chainMaxCross = null;
        Curve? paramSlideCurve = null;
        Curve? paramSlideCurveStart = null;
        Curve? paramSlideCurveEnd = null;
        Curve? shiftedContactCurve = null;
        List<ParentTrimEntry>? parentTrims = null;
        bool transferredOutputs = false;

        try
        {
            for (int k = 0; k < ordered.Count; k++)
            {
                var seg = ordered[k];
                if (seg.Ref.IsShortPathCos || seg.Ref.HasCosWarp)
                {
                    Curve? sc = ShortPathCosResolver.TryBuildDraggableCosCurve(
                        doc, seg.Ref, parentBrepOverrides, out Brep? supBrep, out bool ownsSup, out _);
                    if (sc is not null && seg.Reversed) sc.Reverse();
                    segCurves[k] = sc;
                    if (supBrep is not null)
                        segBreps[k] = (supBrep, ownsSup);
                }
                else if (seg.Ref.EdgeIndex >= 0 &&
                    RhinoEdgeSampler.TryResolveBrep(seg.Geometry, out Brep? resolvedBrep, out bool ownsBrep) &&
                    resolvedBrep is not null)
                {
                    segBreps[k] = (resolvedBrep, ownsBrep);
                    if (seg.Ref.EdgeIndex < resolvedBrep.Edges.Count)
                    {
                        Curve? sc = resolvedBrep.Edges[seg.Ref.EdgeIndex].DuplicateCurve();
                        if (sc is not null && seg.Reversed) sc.Reverse();
                        segCurves[k] = sc;
                    }
                }
                else if (seg.Geometry is Curve c)
                {
                    Curve? sc = c.DuplicateCurve();
                    if (sc is not null && seg.Reversed) sc.Reverse();
                    segCurves[k] = sc;

                    // Resolve optional COS support surface for standalone curves lying on a parent face.
                    if (seg.Ref.IsCurveOnSurface &&
                        RhinoEdgeSampler.TryResolveSupportBrep(doc, seg.Ref.SupportObjectId, parentBrepOverrides, out Brep? supBrep, out bool ownsSup) &&
                        supBrep is not null)
                    {
                        segBreps[k] = (supBrep, ownsSup);
                    }
                }
            }

            // Detect seam-compatible multi-segment iso chain (supports both untrimmed & iso-trimmed patches)
            // and apply seam-propagated Modify Parameter shift when requested.
            bool hasChainIso = TryPrepareChainIsoShift(
                ordered, segBreps, segCurves, totalLen, paramShift,
                out chainBaseNurbs, out chainIsoMetas, out chainMaxCross,
                out Curve? shiftedPoly, out List<ParentTrimEntry>? trimsOut, out double shiftedTotalLen);

            if (hasChainIso && shiftedPoly is not null)
            {
                shiftedContactCurve = shiftedPoly.DuplicateCurve();
                activeCurve.Dispose();
                activeCurve = shiftedPoly;
                totalLen = shiftedTotalLen;
                parentTrims = trimsOut;
            }

            if (hasExtension)
            {
                Curve ext = RhinoEdgeSampler.BuildExtendedOrientedCurvePublic(
                    activeCurve, flipDirection, extendStartTarget, extendEndTarget);
                activeCurve.Dispose();
                activeCurve = ext;
                if (!applyRangeAfterExtend)
                {
                    r0 = 0.0;
                    r1 = 1.0;
                }
            }

            if (hasChainIso && chainBaseNurbs is not null && chainIsoMetas is not null && chainMaxCross is not null)
            {
                double startArc = (flipDirection ? r1 : r0) * totalLen;
                double endArc = (flipDirection ? r0 : r1) * totalLen;
                double midArc = 0.5 * (startArc + endArc);
                paramSlideCurve = ExtractChainSlideCurveAtArc(ordered, segCurves, chainBaseNurbs, chainIsoMetas, chainMaxCross, midArc);
                paramSlideCurveStart = ExtractChainSlideCurveAtArc(ordered, segCurves, chainBaseNurbs, chainIsoMetas, chainMaxCross, startArc);
                paramSlideCurveEnd = ExtractChainSlideCurveAtArc(ordered, segCurves, chainBaseNurbs, chainIsoMetas, chainMaxCross, endArc);
            }

            double activeLen = System.Math.Max(activeCurve.GetLength(), 1e-6);
            double probeEps = System.Math.Clamp(activeLen * 1e-3, 1e-4, 0.05);

            int effectiveSamples = exactSampleCount
                ? System.Math.Max(sampleCount, 5)
                : System.Math.Max(sampleCount, ordered.Count * 17);
            var samples = new EdgeSample[effectiveSamples];
            var ownerIndices = new int[effectiveSamples];
            var rawSu = new Vector3d[effectiveSamples];
            var rawSv = new Vector3d[effectiveSamples];
            Vec3? prevNormal = null;

            for (int i = 0; i < effectiveSamples; i++)
            {
                double uNorm = (double)i / (effectiveSamples - 1);
                bool effectiveFlip = hasExtension ? false : flipDirection;
                double frac = effectiveFlip
                    ? r1 - uNorm * (r1 - r0)
                    : r0 + uNorm * (r1 - r0);

                if (!activeCurve.NormalizedLengthParameter(frac, out double tCurve))
                    tCurve = activeCurve.Domain.ParameterAt(frac);

                Point3d pt = activeCurve.PointAt(tCurve);
                Vector3d tan = activeCurve.TangentAt(tCurve);
                if (effectiveFlip) tan.Reverse();
                tan.Unitize();

                // Locate the owning segment (by arc length when unextended, or closest pre-extracted curve when extended).
                int ownerIdx = hasExtension
                    ? FindClosestSegmentIndex(segCurves, pt)
                    : FindSegmentIndexByArcLength(ordered, frac * totalLen);
                ownerIndices[i] = ownerIdx;

                RhinoEdgeSampler.SegmentIsoMeta? segMeta = (hasChainIso && chainIsoMetas is not null)
                    ? chainIsoMetas[ownerIdx]
                    : null;

                EdgeSample sample = EvaluatePointOnSegment(
                    ordered[ownerIdx], segBreps[ownerIdx].Brep, pt, tan, probeEps, prevNormal, segMeta, oppositeMidPoint,
                    out Vector3d su, out Vector3d sv);
                if (sample.HasSurface)
                    prevNormal = sample.SurfaceNormal;

                rawSu[i] = su;
                rawSv[i] = sv;
                samples[i] = sample with { NormalizedU = uNorm };
            }

            // Propagate consistent outward CrossTangent sign from an interior HasSurface seed outward to both
            // ends so acute trimmed corners at i=0 or i=effectiveSamples-1 can never flip CrossTangent by 180 deg.
            EnforceChainCrossContinuity(samples);

            // Vote ONE consistent crossing UV iso (su vs sv) per segment so diagonal/curved trims
            // never switch iso direction mid-segment.
            var segSumDotU = new double[ordered.Count];
            var segSumDotV = new double[ordered.Count];
            for (int i = 0; i < effectiveSamples; i++)
            {
                if (!samples[i].HasSurface) continue;
                int segIdx = ownerIndices[i];
                Vector3d e2i = RhinoEdgeSampler.ToVector3d(samples[i].CrossTangent);
                Vector3d ni = RhinoEdgeSampler.ToVector3d(samples[i].SurfaceNormal);
                Vector3d uProj = rawSu[i] - ni * Vector3d.Multiply(rawSu[i], ni);
                Vector3d vProj = rawSv[i] - ni * Vector3d.Multiply(rawSv[i], ni);
                if (uProj.Unitize()) segSumDotU[segIdx] += System.Math.Abs(Vector3d.Multiply(uProj, e2i));
                if (vProj.Unitize()) segSumDotV[segIdx] += System.Math.Abs(Vector3d.Multiply(vProj, e2i));
            }

            for (int i = 0; i < effectiveSamples; i++)
            {
                if (!samples[i].HasSurface) continue;
                int segIdx = ownerIndices[i];
                bool? segAlongIsU = (segSumDotU[segIdx] > 0.0 || segSumDotV[segIdx] > 0.0)
                    ? segSumDotV[segIdx] >= segSumDotU[segIdx]
                    : null;
                Vector3d e2i = RhinoEdgeSampler.ToVector3d(samples[i].CrossTangent);
                Vector3d ni = RhinoEdgeSampler.ToVector3d(samples[i].SurfaceNormal);
                Vector3d isoCross = RhinoEdgeSampler.ComputeOutwardIsoDirection(rawSu[i], rawSv[i], ni, e2i, segAlongIsU);
                samples[i] = samples[i] with { IsoCrossDirection = RhinoEdgeSampler.ToVec3(isoCross) };
            }

            // Adjacent side/seam edge tangents at the active range start and end (for EdgeAlignMode.Edge).
            double junctionTol = System.Math.Max(totalLen * 1e-3, 1e-3);
            Vec3? adjStart;
            Vec3? adjEnd;
            if (hasExtension)
            {
                Point3d startPt = RhinoEdgeSampler.ToPoint3d(samples[0].Position);
                Point3d endPt = RhinoEdgeSampler.ToPoint3d(samples[^1].Position);
                adjStart = FindAdjacentTangentAtPoint(ordered, segCurves, startPt, junctionTol, preferOutgoingIntoSubRange: !flipDirection);
                adjEnd = FindAdjacentTangentAtPoint(ordered, segCurves, endPt, junctionTol, preferOutgoingIntoSubRange: flipDirection);
            }
            else
            {
                double startArc = (flipDirection ? r1 : r0) * totalLen;
                double endArc = (flipDirection ? r0 : r1) * totalLen;
                adjStart = FindAdjacentTangentAtArc(ordered, startArc, junctionTol, preferOutgoingIntoSubRange: !flipDirection);
                adjEnd = FindAdjacentTangentAtArc(ordered, endArc, junctionTol, preferOutgoingIntoSubRange: flipDirection);
            }

            if (flipTangent)
            {
                for (int i = 0; i < effectiveSamples; i++)
                {
                    if (!samples[i].HasSurface) continue;
                    samples[i] = samples[i] with
                    {
                        CrossTangent = -samples[i].CrossTangent,
                        KappaEC = -samples[i].KappaEC,
                        CrossCurvatureRate = -samples[i].CrossCurvatureRate,
                        IsoCrossDirection = samples[i].IsoCrossDirection.HasValue ? -samples[i].IsoCrossDirection!.Value : null
                    };
                }

                if (adjStart.HasValue) adjStart = -adjStart.Value;
                if (adjEnd.HasValue) adjEnd = -adjEnd.Value;
            }

            if (!adjStart.HasValue && effectiveSamples > 0 && samples[0].HasSurface)
            {
                int owner0 = ownerIndices[0];
                if (owner0 >= 0 && owner0 < ordered.Count && ordered[owner0].Ref.IsCurveOnSurface && segBreps[owner0].Brep is { Faces.Count: > 0 } b0)
                {
                    int f0 = System.Math.Clamp(ordered[owner0].Ref.SupportFaceIndex, 0, b0.Faces.Count - 1);
                    adjStart = RhinoEdgeSampler.FindCosEndpointAdjacentBoundaryTangent(b0.Faces[f0], samples[0], activeLen);
                }
            }
            if (!adjEnd.HasValue && effectiveSamples > 0 && samples[^1].HasSurface)
            {
                int ownerLast = ownerIndices[effectiveSamples - 1];
                if (ownerLast >= 0 && ownerLast < ordered.Count && ordered[ownerLast].Ref.IsCurveOnSurface && segBreps[ownerLast].Brep is { Faces.Count: > 0 } bLast)
                {
                    int fLast = System.Math.Clamp(ordered[ownerLast].Ref.SupportFaceIndex, 0, bLast.Faces.Count - 1);
                    adjEnd = RhinoEdgeSampler.FindCosEndpointAdjacentBoundaryTangent(bLast.Faces[fLast], samples[^1], activeLen);
                }
            }

            // Populate COS Auto Trim entries for any Curve-on-Surface segments in the chain.
            if (parentTrims is null)
            {
                List<ParentTrimEntry>? cosTrims = null;
                for (int k = 0; k < ordered.Count; k++)
                {
                    var seg = ordered[k];
                    if (!seg.Ref.IsCurveOnSurface || segCurves[k] is null || segBreps[k].Brep is null)
                        continue;

                    Brep supBrep = segBreps[k].Brep!;
                    if (supBrep.Faces.Count == 0) continue;
                    int safeFaceIdx = System.Math.Clamp(seg.Ref.SupportFaceIndex, 0, supBrep.Faces.Count - 1);
                    BrepFace supFace = supBrep.Faces[safeFaceIdx];

                    // Find a representative sample belonging to segment k to pick the kept side (-CrossTangent).
                    int repSampleIdx = -1;
                    for (int i = 0; i < effectiveSamples; i++)
                    {
                        if (ownerIndices[i] == k && samples[i].HasSurface)
                        {
                            repSampleIdx = i;
                            if (i >= effectiveSamples / 4) break;
                        }
                    }

                    Point3d keepPt = Point3d.Unset;
                    if (repSampleIdx >= 0)
                    {
                        Point3d sPt = RhinoEdgeSampler.ToPoint3d(samples[repSampleIdx].Position);
                        Vector3d sE2 = RhinoEdgeSampler.ToVector3d(samples[repSampleIdx].CrossTangent);
                        double step = System.Math.Max(probeEps * 4.0, (ordered[k].CumEnd - ordered[k].CumStart) * 0.02);
                        Point3d probe = sPt - sE2 * step;
                        keepPt = supFace.UnderlyingSurface().ClosestPoint(probe, out double ku, out double kv)
                            ? supFace.UnderlyingSurface().PointAt(ku, kv)
                            : probe;
                    }

                    cosTrims ??= new List<ParentTrimEntry>();
                    cosTrims.Add(new ParentTrimEntry
                    {
                        ObjectId = seg.Ref.SupportObjectId,
                        SegmentIndex = k,
                        OriginalEdgeIndex = -1,
                        FaceIndex = safeFaceIdx,
                        IsFullUntrimmedBoundary = false,
                        IsCosTrim = true,
                        UntrimmedReplacementSurface = null,
                        SegmentContactCurve = segCurves[k]!.DuplicateCurve(),
                        KeepInteriorPoint = keepPt
                    });
                }
                if (cosTrims is { Count: > 0 })
                    parentTrims = cosTrims;
            }

            // Compute normalized interior segment junction fractions in (0, 1) along the oriented active range.
            var breakFracs = new List<double>();
            if (ordered.Count > 1 && totalLen > 1e-6 && (r1 - r0) > 1e-6)
            {
                if (hasExtension)
                {
                    // Locate segment seams directly on the extended oriented activeCurve via ClosestPoint
                    // so extension overhang lengths and orientation are reflected accurately without double-flipping.
                    for (int k = 0; k < ordered.Count - 1; k++)
                    {
                        Curve? sc = segCurves[k];
                        if (sc is null) continue;
                        Point3d junctionPt = sc.PointAtEnd;
                        if (!activeCurve.ClosestPoint(junctionPt, out double tJunc))
                            continue;

                        double subLen = activeCurve.GetLength(new Interval(activeCurve.Domain.T0, tJunc));
                        double extFrac = System.Math.Clamp(subLen / activeLen, 0.0, 1.0);
                        if (extFrac > r0 + 1e-4 && extFrac < r1 - 1e-4)
                        {
                            double activeFrac = (extFrac - r0) / (r1 - r0);
                            if (activeFrac > 1e-4 && activeFrac < 1.0 - 1e-4)
                                breakFracs.Add(activeFrac);
                        }
                    }
                }
                else
                {
                    for (int k = 0; k < ordered.Count - 1; k++)
                    {
                        double rawFrac = ordered[k].CumEnd / totalLen;
                        if (rawFrac > r0 + 1e-4 && rawFrac < r1 - 1e-4)
                        {
                            double activeFrac = flipDirection
                                ? (r1 - rawFrac) / (r1 - r0)
                                : (rawFrac - r0) / (r1 - r0);
                            if (activeFrac > 1e-4 && activeFrac < 1.0 - 1e-4)
                                breakFracs.Add(activeFrac);
                        }
                    }
                }
                breakFracs.Sort();
            }

            var context = new SampledBoundaryContext
            {
                BoundaryInput = new EdgeBoundaryInput
                {
                    Samples = samples,
                    UntrimmedStrip = null, // Multi-segment chain uses general differential fitting
                    AdjacentStartTangent = adjStart,
                    AdjacentEndTangent = adjEnd
                },
                FullContactCurve = activeCurve,
                ParamSlideCurve = paramSlideCurve,
                ParamSlideCurveStart = paramSlideCurveStart,
                ParamSlideCurveEnd = paramSlideCurveEnd,
                ShiftedContactCurve = shiftedContactCurve,
                ParentTrims = parentTrims is { Count: > 0 } ? parentTrims : null,
                SegmentBreakFractions = breakFracs.Count > 0 ? breakFracs : null,
                IsFullCurvePreOriented = hasExtension
            };
            transferredOutputs = true;
            return context;
        }
        finally
        {
            if (!transferredOutputs)
            {
                activeCurve.Dispose();
                paramSlideCurve?.Dispose();
                paramSlideCurveStart?.Dispose();
                paramSlideCurveEnd?.Dispose();
                shiftedContactCurve?.Dispose();
                if (parentTrims is not null)
                {
                    foreach (var ptEntry in parentTrims)
                        ptEntry.Dispose();
                }
            }

            if (chainBaseNurbs is not null)
            {
                for (int k = 0; k < chainBaseNurbs.Length; k++)
                    chainBaseNurbs[k]?.Dispose();
            }

            for (int k = 0; k < segCurves.Length; k++)
                segCurves[k]?.Dispose();

            for (int k = 0; k < segBreps.Length; k++)
            {
                if (segBreps[k].Owns)
                    segBreps[k].Brep?.Dispose();
            }
        }
    }

    /// <summary>
    /// Extracts the oriented contact curve for a multi-segment chain, honoring Modify Parameter shift
    /// when parameterOffset > 0 (used by FlowControlResolver).
    /// </summary>
    public static Curve? ExtractOrientedChainCurve(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> segments,
        bool flipDirection,
        double parameterOffset,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        if (parameterOffset > 1e-5)
        {
            using var ctx = SampleMultiSegmentContext(
                doc, segments, 0.0, 1.0, flipDirection, sampleCount: 5,
                extendStartTarget: null, extendEndTarget: null,
                exactSampleCount: true, parameterOffset: parameterOffset,
                parentBrepOverrides: parentBrepOverrides);
            Curve? crv = ctx.FullContactCurve?.DuplicateCurve();
            if (crv is not null && flipDirection)
                crv.Reverse();
            return crv;
        }

        OrderSegments(doc, segments, out Curve? joined, parentBrepOverrides);
        if (joined is not null && flipDirection)
            joined.Reverse();
        return joined;
    }

    private static bool TryPrepareChainIsoShift(
        List<OrderedSegment> ordered,
        (Brep? Brep, bool Owns)[] segBreps,
        Curve?[] segCurves,
        double totalLen,
        double parameterOffset,
        out NurbsSurface?[]? baseNurbsOut,
        out RhinoEdgeSampler.SegmentIsoMeta[]? metasOut,
        out double[]? maxCrossOut,
        out Curve? shiftedPolyOut,
        out List<ParentTrimEntry>? parentTrimsOut,
        out double shiftedTotalLen)
    {
        baseNurbsOut = null;
        metasOut = null;
        maxCrossOut = null;
        shiftedPolyOut = null;
        parentTrimsOut = null;
        shiftedTotalLen = totalLen;

        int n = ordered.Count;
        if (n < 2)
            return false;

        var nurbs = new NurbsSurface?[n];
        var faces = new BrepFace?[n];
        var metas = new RhinoEdgeSampler.SegmentIsoMeta[n];
        var seamEndIsos = new Curve?[n];
        var seamStartIsos = new Curve?[n];
        bool transferredNurbs = false;

        try
        {
            for (int k = 0; k < n; k++)
            {
                var seg = ordered[k];
                Brep? brep = segBreps[k].Brep;
                if (seg.Ref.EdgeIndex < 0 || brep is null || seg.Ref.EdgeIndex >= brep.Edges.Count)
                    return false;

                BrepEdge edge = brep.Edges[seg.Ref.EdgeIndex];
                BrepTrim? trim = RhinoEdgeSampler.ResolveTrim(brep, edge, seg.Ref.FaceIndex);
                if (trim?.Face is null)
                    return false;

                BrepFace face = trim.Face;
                NurbsSurface? ns = face.UnderlyingSurface().ToNurbsSurface();
                if (ns is null)
                    return false;

                nurbs[k] = ns;
                faces[k] = face;
                // Pass seg.Reversed so meta.IncreasingAlong follows the ordered chain direction.
                if (!RhinoEdgeSampler.TryAnalyzeSegmentIso(face, trim, edge, ns, seg.Reversed, out metas[k]))
                    return false;
            }

            static Point3d EvalNurbsIso(NurbsSurface s, RhinoEdgeSampler.SegmentIsoMeta m, double alongP, double crossP) =>
                s.PointAt(m.AlongIsU ? alongP : crossP, m.AlongIsU ? crossP : alongP);

            static double ClampBetween(double val, double a, double b) =>
                a <= b ? System.Math.Clamp(val, a, b) : System.Math.Clamp(val, b, a);

            // Check cross-direction consistency across every seam and cache seam cross-iso curves.
            for (int k = 0; k < n - 1; k++)
            {
                double alongEndK = metas[k].IncreasingAlong ? metas[k].EdgeAlongMax : metas[k].EdgeAlongMin;
                double alongStartNext = metas[k + 1].IncreasingAlong ? metas[k + 1].EdgeAlongMin : metas[k + 1].EdgeAlongMax;

                double uA = metas[k].AlongIsU ? alongEndK : metas[k].BaseCrossParam;
                double vA = metas[k].AlongIsU ? metas[k].BaseCrossParam : alongEndK;
                double uB = metas[k + 1].AlongIsU ? alongStartNext : metas[k + 1].BaseCrossParam;
                double vB = metas[k + 1].AlongIsU ? metas[k + 1].BaseCrossParam : alongStartNext;

                if (!nurbs[k]!.Evaluate(uA, vA, 1, out _, out Vector3d[] dA) || dA.Length < 2)
                    return false;
                if (!nurbs[k + 1]!.Evaluate(uB, vB, 1, out _, out Vector3d[] dB) || dB.Length < 2)
                    return false;

                Vector3d inA = (metas[k].AlongIsU ? dA[1] : dA[0]) * (metas[k].CrossAtStart ? 1.0 : -1.0);
                Vector3d inB = (metas[k + 1].AlongIsU ? dB[1] : dB[0]) * (metas[k + 1].CrossAtStart ? 1.0 : -1.0);
                if (!inA.Unitize() || !inB.Unitize() || Vector3d.Multiply(inA, inB) < 0.25)
                    return false;

                seamEndIsos[k] = nurbs[k]!.IsoCurve(metas[k].CrossDir, alongEndK);
                seamStartIsos[k + 1] = nurbs[k + 1]!.IsoCurve(metas[k + 1].CrossDir, alongStartNext);
                if (seamEndIsos[k] is null || seamStartIsos[k + 1] is null)
                    return false;
            }

            bool PropagateForward(double leadFrac, double[] outCross, out double maxGap, out int overshootIdx)
            {
                maxGap = 0.0;
                overshootIdx = -1;
                outCross[0] = metas[0].BaseCrossParam + leadFrac * (metas[0].CrossLimit - metas[0].BaseCrossParam);

                for (int k = 0; k < n - 1; k++)
                {
                    double alongEndK = metas[k].IncreasingAlong ? metas[k].EdgeAlongMax : metas[k].EdgeAlongMin;
                    Point3d seamPt = EvalNurbsIso(nurbs[k]!, metas[k], alongEndK, outCross[k]);

                    Curve nextIso = seamStartIsos[k + 1]!;
                    if (!nextIso.ClosestPoint(seamPt, out double cNext))
                        return false;

                    double gap = seamPt.DistanceTo(nextIso.PointAt(cNext));
                    if (gap > maxGap) maxGap = gap;

                    double spanNext = metas[k + 1].CrossLimit - metas[k + 1].BaseCrossParam;
                    if (System.Math.Abs(spanNext) <= 1e-12)
                        return false;

                    double fNext = (cNext - metas[k + 1].BaseCrossParam) / spanNext;
                    if (fNext < -0.02)
                        return false;
                    if (fNext > 1.0 + 1e-4)
                    {
                        overshootIdx = k + 1;
                        return false;
                    }

                    outCross[k + 1] = ClampBetween(cNext, metas[k + 1].BaseCrossParam, metas[k + 1].CrossLimit);
                }

                return true;
            }

            double PropagateBackwardToLeadFrac(int fromIdx, double fromCross)
            {
                double c = fromCross;
                for (int k = fromIdx; k >= 1; k--)
                {
                    double alongStartK = metas[k].IncreasingAlong ? metas[k].EdgeAlongMin : metas[k].EdgeAlongMax;
                    Point3d seamPt = EvalNurbsIso(nurbs[k]!, metas[k], alongStartK, c);
                    Curve prevIso = seamEndIsos[k - 1]!;
                    if (!prevIso.ClosestPoint(seamPt, out double cPrev))
                        return 0.0;
                    c = ClampBetween(cPrev, metas[k - 1].BaseCrossParam, metas[k - 1].CrossLimit);
                }

                double span0 = metas[0].CrossLimit - metas[0].BaseCrossParam;
                if (System.Math.Abs(span0) <= 1e-12) return 0.0;
                return System.Math.Clamp((c - metas[0].BaseCrossParam) / span0, 0.0, 1.0);
            }

            // Compute the maximum synchronized cross reach across all segments so narrower patches never run out of domain.
            double maxLeadFrac = 1.0;
            var maxCross = new double[n];
            for (int iter = 0; iter < n + 1; iter++)
            {
                if (PropagateForward(maxLeadFrac, maxCross, out _, out int overshootIdx))
                    break;

                if (overshootIdx <= 0)
                    return false;

                double tightened = PropagateBackwardToLeadFrac(overshootIdx, metas[overshootIdx].CrossLimit);
                if (tightened >= maxLeadFrac - 1e-5)
                    tightened = maxLeadFrac * 0.9;
                maxLeadFrac = tightened;
                if (maxLeadFrac <= 1e-3)
                    return false;
            }

            if (maxLeadFrac <= 1e-3 || !PropagateForward(maxLeadFrac, maxCross, out _, out _))
                return false;

            // Verify seam G0 compatibility at an interior slide probe so disconnected cross-seams cleanly opt out.
            double seamTol = System.Math.Max(0.05, totalLen * 0.005);
            var probeCross = new double[n];
            if (!PropagateForward(maxLeadFrac * 0.15, probeCross, out double probeGap, out _) || probeGap > seamTol)
                return false;

            if (parameterOffset > 1e-5)
            {
                var contactCross = new double[n];
                if (!PropagateForward(parameterOffset * maxLeadFrac, contactCross, out double shiftGap, out _) || shiftGap > seamTol * 4.0)
                    return false;

                var shiftedPoly = new PolyCurve();
                var shiftedSegs = new Curve?[n];
                var trims = new List<ParentTrimEntry>(n);
                bool transferredShifted = false;
                try
                {
                    double cum = 0.0;
                    for (int k = 0; k < n; k++)
                    {
                        var m = metas[k];
                        BrepFace face = faces[k]!;
                        NurbsSurface ns = nurbs[k]!;

                        double aMin = m.EdgeAlongMin;
                        double aMax = m.EdgeAlongMax;
                        if (!m.IsFullUntrimmedBoundary &&
                            RhinoEdgeSampler.TryComputeTrimmedAlongExtent(face, m.AlongIsU, contactCross[k], m.AlongDomain, aMin, aMax, out double tMin, out double tMax))
                        {
                            aMin = tMin;
                            aMax = tMax;
                        }

                        Curve? rawIso = ns.IsoCurve(m.AlongDir, contactCross[k]);
                        if (rawIso is null)
                            return false;

                        Interval isoDom = rawIso.Domain;
                        double trimTol = isoDom.Length * 1e-5;
                        Curve segIso = rawIso;
                        if (aMin > isoDom.T0 + trimTol || aMax < isoDom.T1 - trimTol)
                        {
                            Curve? trimmed = rawIso.Trim(aMin, aMax);
                            if (trimmed is not null)
                            {
                                rawIso.Dispose();
                                segIso = trimmed;
                            }
                        }

                        if (!m.IncreasingAlong)
                            segIso.Reverse();

                        shiftedSegs[k] = segIso;
                        if (!shiftedPoly.AppendSegment(segIso))
                            return false;

                        double segLen = System.Math.Max(segIso.GetLength(), 1e-7);
                        ordered[k] = ordered[k] with { CumStart = cum, CumEnd = cum + segLen };
                        cum += segLen;

                        Surface? untrimmedRepl = null;
                        if (m.IsFullUntrimmedBoundary)
                        {
                            using NurbsSurface? splitSrf = RhinoEdgeSampler.SplitNurbsKeepHalf(ns, m.CrossDir, contactCross[k], keepUpper: m.CrossAtStart);
                            if (splitSrf is not null)
                                untrimmedRepl = splitSrf.Duplicate() as Surface;
                        }

                        double keepCross = contactCross[k] + 0.5 * (maxCross[k] - contactCross[k]);
                        double keepAlong = 0.5 * (aMin + aMax);
                        Point3d keepInteriorPt = EvalNurbsIso(ns, m, keepAlong, keepCross);

                        trims.Add(new ParentTrimEntry
                        {
                            ObjectId = ordered[k].Ref.ObjectId,
                            SegmentIndex = k,
                            OriginalEdgeIndex = ordered[k].Ref.EdgeIndex,
                            FaceIndex = face.FaceIndex,
                            IsFullUntrimmedBoundary = m.IsFullUntrimmedBoundary,
                            UntrimmedReplacementSurface = untrimmedRepl,
                            SegmentContactCurve = segIso.DuplicateCurve(),
                            KeepInteriorPoint = keepInteriorPt
                        });
                    }

                    // Replace cached segment curves with shifted iso curves so slide extraction & extension tracking match.
                    for (int k = 0; k < n; k++)
                    {
                        segCurves[k]?.Dispose();
                        segCurves[k] = shiftedSegs[k];
                        shiftedSegs[k] = null;
                    }

                    shiftedPolyOut = shiftedPoly;
                    parentTrimsOut = trims;
                    shiftedTotalLen = cum;
                    transferredShifted = true;
                }
                finally
                {
                    if (!transferredShifted)
                    {
                        shiftedPoly.Dispose();
                        for (int k = 0; k < n; k++)
                            shiftedSegs[k]?.Dispose();
                        foreach (var tr in trims)
                            tr.Dispose();
                    }
                }
            }

            baseNurbsOut = nurbs;
            metasOut = metas;
            maxCrossOut = maxCross;
            transferredNurbs = true;
            return true;
        }
        finally
        {
            for (int k = 0; k < n; k++)
            {
                seamEndIsos[k]?.Dispose();
                seamStartIsos[k]?.Dispose();
                if (!transferredNurbs)
                    nurbs[k]?.Dispose();
            }
        }
    }

    private static Curve? ExtractChainSlideCurveAtArc(
        List<OrderedSegment> ordered,
        Curve?[] segCurves,
        NurbsSurface?[] baseNurbs,
        RhinoEdgeSampler.SegmentIsoMeta[] metas,
        double[] maxCross,
        double arcPos)
    {
        int k = FindSegmentIndexByArcLength(ordered, arcPos);
        NurbsSurface? ns = baseNurbs[k];
        Curve? sc = segCurves[k];
        if (ns is null || sc is null)
            return null;

        var m = metas[k];
        double segLen = System.Math.Max(ordered[k].CumEnd - ordered[k].CumStart, 1e-7);
        double localFrac = System.Math.Clamp((arcPos - ordered[k].CumStart) / segLen, 0.0, 1.0);
        if (!sc.NormalizedLengthParameter(localFrac, out double tSeg))
            tSeg = sc.Domain.ParameterAt(localFrac);
        Point3d pt = sc.PointAt(tSeg);

        double alongParam;
        if (ns.ClosestPoint(pt, out double uSrf, out double vSrf))
        {
            alongParam = System.Math.Clamp(m.AlongIsU ? uSrf : vSrf, m.AlongDomain.T0, m.AlongDomain.T1);
        }
        else
        {
            alongParam = m.IncreasingAlong
                ? m.EdgeAlongMin + localFrac * (m.EdgeAlongMax - m.EdgeAlongMin)
                : m.EdgeAlongMax - localFrac * (m.EdgeAlongMax - m.EdgeAlongMin);
        }

        return RhinoEdgeSampler.ExtractTrimmedSlideCurve(ns, m.CrossDir, alongParam, m.BaseCrossParam, maxCross[k]);
    }

    private static Vec3? FindAdjacentTangentAtPoint(
        List<OrderedSegment> ordered,
        Curve?[] segCurves,
        Point3d targetPt,
        double junctionTol,
        bool preferOutgoingIntoSubRange)
    {
        Vec3? fallback = null;
        for (int i = 0; i < ordered.Count; i++)
        {
            Curve? sc = segCurves[i];
            if (sc is null) continue;
            var seg = ordered[i];

            if (sc.PointAtStart.DistanceTo(targetPt) <= junctionTol)
            {
                bool atRawEnd = seg.Reversed;
                var tan = RhinoEdgeSampler.FindAdjacentTangentAtEnd(seg.Geometry, seg.Ref.EdgeIndex, seg.Ref.FaceIndex, atRawEnd);
                if (tan.HasValue)
                {
                    if (preferOutgoingIntoSubRange)
                        return tan;
                    fallback ??= tan;
                }
            }

            if (sc.PointAtEnd.DistanceTo(targetPt) <= junctionTol)
            {
                bool atRawEnd = !seg.Reversed;
                var tan = RhinoEdgeSampler.FindAdjacentTangentAtEnd(seg.Geometry, seg.Ref.EdgeIndex, seg.Ref.FaceIndex, atRawEnd);
                if (tan.HasValue)
                {
                    if (!preferOutgoingIntoSubRange)
                        return tan;
                    fallback ??= tan;
                }
            }
        }

        return fallback;
    }

    private static Vec3? FindAdjacentTangentAtArc(
        List<OrderedSegment> ordered,
        double arcPos,
        double junctionTol,
        bool preferOutgoingIntoSubRange)
    {
        if (ordered.Count == 0)
            return null;

        // Check whether arcPos sits at any segment's start or end boundary (outer corner or interior seam).
        // Prefer the segment lying inside the sub-range, falling back to the neighbor sharing the junction.
        Vec3? fallback = null;
        for (int i = 0; i < ordered.Count; i++)
        {
            var seg = ordered[i];
            if (System.Math.Abs(arcPos - seg.CumStart) <= junctionTol)
            {
                bool atRawEnd = seg.Reversed;
                var tan = RhinoEdgeSampler.FindAdjacentTangentAtEnd(seg.Geometry, seg.Ref.EdgeIndex, seg.Ref.FaceIndex, atRawEnd);
                if (tan.HasValue)
                {
                    if (preferOutgoingIntoSubRange)
                        return tan;
                    fallback ??= tan;
                }
            }

            if (System.Math.Abs(arcPos - seg.CumEnd) <= junctionTol)
            {
                bool atRawEnd = !seg.Reversed;
                var tan = RhinoEdgeSampler.FindAdjacentTangentAtEnd(seg.Geometry, seg.Ref.EdgeIndex, seg.Ref.FaceIndex, atRawEnd);
                if (tan.HasValue)
                {
                    if (!preferOutgoingIntoSubRange)
                        return tan;
                    fallback ??= tan;
                }
            }
        }

        return fallback;
    }

    private static void EnforceChainCrossContinuity(EdgeSample[] samples)
    {
        int n = samples.Length;
        if (n < 3) return;

        // Pick the interior-most HasSurface sample as seed (falls back to first HasSurface sample in mixed chains).
        int seed = -1;
        int mid = n / 2;
        for (int offset = 0; offset <= mid; offset++)
        {
            int hi = mid + offset;
            if (hi < n && samples[hi].HasSurface) { seed = hi; break; }
            int lo = mid - offset;
            if (lo >= 0 && samples[lo].HasSurface) { seed = lo; break; }
        }
        if (seed < 0) return;

        static EdgeSample FlipCrossIfOpposite(EdgeSample s, Vec3 refCross)
        {
            if (!s.HasSurface || Vec3.Dot(s.CrossTangent, refCross) >= 0.0)
                return s;

            return s with
            {
                CrossTangent = -s.CrossTangent,
                KappaEC = -s.KappaEC,
                CrossCurvatureRate = -s.CrossCurvatureRate,
                IsoCrossDirection = s.IsoCrossDirection.HasValue ? -s.IsoCrossDirection.Value : null
            };
        }

        Vec3 refBack = samples[seed].CrossTangent;
        for (int i = seed - 1; i >= 0; i--)
        {
            samples[i] = FlipCrossIfOpposite(samples[i], refBack);
            if (samples[i].HasSurface) refBack = samples[i].CrossTangent;
        }

        Vec3 refFwd = samples[seed].CrossTangent;
        for (int i = seed + 1; i < n; i++)
        {
            samples[i] = FlipCrossIfOpposite(samples[i], refFwd);
            if (samples[i].HasSurface) refFwd = samples[i].CrossTangent;
        }
    }

    private static EdgeSample EvaluatePointOnSegment(
        OrderedSegment seg,
        Brep? resolvedBrep,
        Point3d pt,
        Vector3d edgeTan,
        double probeEps,
        Vec3? previousNormal,
        RhinoEdgeSampler.SegmentIsoMeta? isoMeta,
        Point3d? oppositeMidPoint,
        out Vector3d suOut,
        out Vector3d svOut)
    {
        suOut = Vector3d.Zero;
        svOut = Vector3d.Zero;

        bool isCos = seg.Ref.IsCurveOnSurface;
        if (!isCos && (seg.Ref.EdgeIndex < 0 || resolvedBrep is null || seg.Ref.EdgeIndex >= resolvedBrep.Edges.Count))
        {
            return new EdgeSample(
                NormalizedU: 0.0,
                Position: RhinoEdgeSampler.ToVec3(pt),
                EdgeTangent: RhinoEdgeSampler.ToVec3(edgeTan),
                CrossTangent: Vec3.YAxis,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0, KappaEC: 0.0, KappaCC: 0.0,
                HasSurface: false);
        }

        if (resolvedBrep is null || resolvedBrep.Faces.Count == 0)
        {
            return new EdgeSample(
                0.0, RhinoEdgeSampler.ToVec3(pt), RhinoEdgeSampler.ToVec3(edgeTan),
                Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, 0.0, false);
        }

        BrepEdge? edge = !isCos ? resolvedBrep.Edges[seg.Ref.EdgeIndex] : null;
        BrepFace? face;
        if (isCos)
        {
            int safeSupFace = System.Math.Clamp(seg.Ref.SupportFaceIndex, 0, resolvedBrep.Faces.Count - 1);
            face = resolvedBrep.Faces[safeSupFace];
        }
        else
        {
            face = (seg.Ref.FaceIndex >= 0 && seg.Ref.FaceIndex < resolvedBrep.Faces.Count)
                ? resolvedBrep.Faces[seg.Ref.FaceIndex]
                : ResolveFirstFace(resolvedBrep, edge!);
        }

        if (face is null)
        {
            return new EdgeSample(
                0.0, RhinoEdgeSampler.ToVec3(pt), RhinoEdgeSampler.ToVec3(edgeTan),
                Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, 0.0, false);
        }

        // Evaluate on underlying surface (works cleanly even when slightly extended past original end).
        Surface evalSrf = face.UnderlyingSurface();
        if (!evalSrf.ClosestPoint(pt, out double uSrf, out double vSrf) ||
            !evalSrf.Evaluate(uSrf, vSrf, 2, out Point3d srfPt, out Vector3d[] ders) || ders.Length < 5)
        {
            return new EdgeSample(
                0.0, RhinoEdgeSampler.ToVec3(pt), RhinoEdgeSampler.ToVec3(edgeTan),
                Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, 0.0, false);
        }

        if (isCos)
            pt = srfPt;

        Vector3d su = ders[0], sv = ders[1], suu = ders[2], suv = ders[3], svv = ders[4];
        suOut = su;
        svOut = sv;

        Vector3d rawNormal = Vector3d.CrossProduct(su, sv);
        if (!rawNormal.Unitize())
        {
            rawNormal = evalSrf.NormalAt(uSrf, vSrf);
            rawNormal.Unitize();
        }

        Vector3d faceNormal = face.OrientationIsReversed ? -rawNormal : rawNormal;

        // Enforce consistent normal sign across joined faces in a chain to prevent normal-flip creases.
        if (previousNormal.HasValue)
        {
            var prevN = RhinoEdgeSampler.ToVector3d(previousNormal.Value);
            if (Vector3d.Multiply(faceNormal, prevN) < 0.0)
                faceNormal.Reverse();
        }

        Vector3d e1 = edgeTan - faceNormal * Vector3d.Multiply(edgeTan, faceNormal);
        if (!e1.Unitize()) e1 = edgeTan;

        Vector3d crossCand = Vector3d.CrossProduct(faceNormal, e1);
        crossCand.Unitize();

        Vector3d e2;
        if (isoMeta.HasValue)
        {
            var m = isoMeta.Value;
            Vector3d crossDeriv = m.AlongIsU ? sv : su;
            Vector3d outwardHint = m.CrossAtStart ? -crossDeriv : crossDeriv;
            e2 = Vector3d.Multiply(crossCand, outwardHint) >= 0.0 ? crossCand : -crossCand;
        }
        else if (isCos)
        {
            bool plusInside = face.ClosestPoint(pt + crossCand * probeEps, out double up, out double vp)
                && face.IsPointOnFace(up, vp) == PointFaceRelation.Interior;
            bool minusInside = face.ClosestPoint(pt - crossCand * probeEps, out double um, out double vm)
                && face.IsPointOnFace(um, vm) == PointFaceRelation.Interior;

            if (plusInside != minusInside)
                e2 = !plusInside ? crossCand : -crossCand;
            else if (oppositeMidPoint.HasValue)
                e2 = Vector3d.Multiply(crossCand, oppositeMidPoint.Value - pt) >= 0.0 ? crossCand : -crossCand;
            else
                e2 = crossCand;
        }
        else
        {
            e2 = RhinoEdgeSampler.TryResolveTrimOutwardDirection(resolvedBrep, edge!, face, uSrf, vSrf, su, sv, out Vector3d trimOut)
                ? (Vector3d.Multiply(crossCand, trimOut) >= 0.0 ? crossCand : -crossCand)
                : RhinoEdgeSampler.ResolveOutwardCrossTangentPublic(face, pt, crossCand, probeEps);
        }
        Vector3d isoCross = RhinoEdgeSampler.ComputeOutwardIsoDirection(su, sv, faceNormal, e2, alongIsU: isoMeta.HasValue ? isoMeta.Value.AlongIsU : null);

        RhinoEdgeSampler.ComputeSecondFundamentalFormPublic(su, sv, suu, suv, svv, faceNormal, e1, e2,
            out double kappaEE, out double kappaEC, out double kappaCC);

        double rate = RhinoEdgeSampler.EstimateCrossCurvatureRatePublic(evalSrf, faceNormal, pt, e2, kappaCC, probeEps);

        return new EdgeSample(
            NormalizedU: 0.0,
            Position: RhinoEdgeSampler.ToVec3(pt),
            EdgeTangent: RhinoEdgeSampler.ToVec3(e1),
            CrossTangent: RhinoEdgeSampler.ToVec3(e2),
            SurfaceNormal: RhinoEdgeSampler.ToVec3(faceNormal),
            KappaEE: kappaEE,
            KappaEC: kappaEC,
            KappaCC: kappaCC,
            HasSurface: true,
            CrossCurvatureRate: rate,
            IsoCrossDirection: RhinoEdgeSampler.ToVec3(isoCross));
    }

    private static int FindSegmentIndexByArcLength(List<OrderedSegment> ordered, double arcPos)
    {
        for (int k = 0; k < ordered.Count; k++)
        {
            if (arcPos <= ordered[k].CumEnd + 1e-6)
                return k;
        }
        return ordered.Count - 1;
    }

    private static int FindClosestSegmentIndex(Curve?[] segCurves, Point3d pt)
    {
        int bestIdx = 0;
        double bestDist = double.MaxValue;
        for (int k = 0; k < segCurves.Length; k++)
        {
            Curve? c = segCurves[k];
            if (c is null) continue;
            if (c.ClosestPoint(pt, out double t))
            {
                double d = c.PointAt(t).DistanceTo(pt);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestIdx = k;
                }
            }
        }
        return bestIdx;
    }

    private static bool TryFindNextTangent(
        List<(BoundarySegmentRef Ref, Point3d Start, Point3d End, Vector3d TanStart, Vector3d TanEnd, double Length)> candidates,
        HashSet<int> used,
        Point3d targetPt,
        Vector3d outgoingDir,
        double gapTol,
        double currentMinLen,
        double absTol,
        double cosMin,
        out int foundIdx,
        out bool reversed)
    {
        foundIdx = -1;
        reversed = false;
        double bestScore = -1.0;

        for (int i = 0; i < candidates.Count; i++)
        {
            if (used.Contains(i)) continue;
            var c = candidates[i];
            double pairMaxGap = System.Math.Min(gapTol, System.Math.Max(System.Math.Min(currentMinLen, c.Length) * 0.25, absTol * 10.0));

            if (c.Start.DistanceTo(targetPt) <= pairMaxGap)
            {
                double dot = Vector3d.Multiply(outgoingDir, c.TanStart);
                if (dot >= cosMin && dot > bestScore)
                {
                    bestScore = dot;
                    foundIdx = i;
                    reversed = false;
                }
            }

            if (c.End.DistanceTo(targetPt) <= pairMaxGap)
            {
                double dot = Vector3d.Multiply(outgoingDir, -c.TanEnd);
                if (dot >= cosMin && dot > bestScore)
                {
                    bestScore = dot;
                    foundIdx = i;
                    reversed = true;
                }
            }
        }

        return foundIdx >= 0;
    }

    internal static Curve? ExtractCurveFromSegment(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        if (seg.IsShortPathCos || seg.HasCosWarp)
        {
            Curve? c = ShortPathCosResolver.TryBuildDraggableCosCurve(doc, seg, parentBrepOverrides, out Brep? supBrep, out bool ownsSup, out _);
            if (ownsSup) supBrep?.Dispose();
            return c;
        }

        if (seg.EdgeIndex >= 0 &&
            parentBrepOverrides is not null &&
            parentBrepOverrides.TryGetValue(seg.ObjectId, out Brep? overrideBrep) &&
            overrideBrep is not null)
        {
            return ExtractCurve(overrideBrep, seg.EdgeIndex);
        }

        var obj = doc.Objects.FindId(seg.ObjectId);
        return obj is not null ? ExtractCurve(obj.Geometry, seg.EdgeIndex) : null;
    }

    internal static Curve? ExtractCurveFromSegment(
        RhinoDoc doc,
        GeometryBase geom,
        BoundarySegmentRef seg,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        if (seg.IsShortPathCos || seg.HasCosWarp)
        {
            Curve? c = ShortPathCosResolver.TryBuildDraggableCosCurve(doc, seg, parentBrepOverrides, out Brep? supBrep, out bool ownsSup, out _);
            if (ownsSup) supBrep?.Dispose();
            return c;
        }

        if (seg.EdgeIndex >= 0 &&
            parentBrepOverrides is not null &&
            parentBrepOverrides.TryGetValue(seg.ObjectId, out Brep? overrideBrep) &&
            overrideBrep is not null)
        {
            return ExtractCurve(overrideBrep, seg.EdgeIndex);
        }

        return ExtractCurve(geom, seg.EdgeIndex);
    }

    internal static Curve? ExtractCurvePublic(GeometryBase geom, int edgeIndex)
        => ExtractCurve(geom, edgeIndex);

    private static Curve? ExtractCurve(GeometryBase geom, int edgeIndex)
    {
        if (edgeIndex >= 0 && RhinoEdgeSampler.TryResolveBrep(geom, out Brep? brep, out bool ownsBrep) && brep is not null)
        {
            try
            {
                if (edgeIndex < brep.Edges.Count)
                    return brep.Edges[edgeIndex].DuplicateCurve();
            }
            finally
            {
                if (ownsBrep)
                    brep.Dispose();
            }
        }
        if (geom is Curve crv)
            return crv.DuplicateCurve();
        return null;
    }

    private static int ResolveFirstFaceIndex(Brep brep, BrepEdge edge)
    {
        foreach (int tIdx in edge.TrimIndices())
        {
            var trim = brep.Trims[tIdx];
            if (trim.Face is not null && trim.TrimType != BrepTrimType.Seam)
                return trim.Face.FaceIndex;
        }
        return -1;
    }

    private static BrepFace? ResolveFirstFace(Brep brep, BrepEdge edge)
    {
        int idx = ResolveFirstFaceIndex(brep, edge);
        return idx >= 0 ? brep.Faces[idx] : null;
    }
}
