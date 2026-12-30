using System;
using System.Collections.Generic;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Candidate parent Brep face supporting a standalone 3D curve as a Curve-on-Surface (COS).
/// </summary>
public readonly record struct CosSupportCandidate(
    Guid ObjectId,
    int FaceIndex,
    double MaxDistance,
    bool MidpointInterior);

/// <summary>
/// Detects whether standalone 3D Rhino curves (from Project, Pull, InterpCrvOnSrf, ExtractIsocurve,
/// Intersect, or Curves-on-Surface trim) lie on a parent BrepFace within tolerance so FreeformBlend
/// can treat them as Alias-style COS curves with full G0/G1/G2/G3 continuity and Auto Trim.
/// </summary>
public static class CosSupportResolver
{
    public static double GetDefaultCosTolerance(RhinoDoc doc) =>
        System.Math.Max(doc.ModelAbsoluteTolerance * 5.0, 0.01);

    /// <summary>
    /// Scans visible, unlocked Breps/Surfaces/Extrusions in the document and returns all faces
    /// containing the curve within tolerance, sorted by interior match first and smallest distance.
    /// </summary>
    public static List<CosSupportCandidate> FindSupportingFaces(
        RhinoDoc doc,
        Curve curve,
        double tolerance)
    {
        var results = new List<CosSupportCandidate>();
        if (curve is null || !curve.IsValid)
            return results;

        double tol = System.Math.Max(tolerance, 1e-4);
        BoundingBox curveBox = curve.GetBoundingBox(true);
        if (!curveBox.IsValid)
            return results;

        BoundingBox inflatedBox = curveBox;
        inflatedBox.Inflate(System.Math.Max(tol * 2.0, 0.05));

        const int sampleCount = 13;
        var samplePts = new Point3d[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double frac = (double)k / (sampleCount - 1);
            if (!curve.NormalizedLengthParameter(frac, out double t))
                t = curve.Domain.ParameterAt(frac);
            samplePts[k] = curve.PointAt(t);
        }
        Point3d midPt = samplePts[sampleCount / 2];

        foreach (var rhObj in doc.Objects.GetObjectList(new ObjectEnumeratorSettings
        {
            NormalObjects = true,
            LockedObjects = false,
            HiddenObjects = false,
            DeletedObjects = false,
            ObjectTypeFilter = ObjectType.Brep | ObjectType.Surface | ObjectType.Extrusion
        }))
        {
            BoundingBox objBox = rhObj.Geometry.GetBoundingBox(false);
            if (!objBox.IsValid || !BoundingBox.Intersection(inflatedBox, objBox).IsValid)
                continue;

            if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
                continue;

            try
            {
                foreach (BrepFace face in brep.Faces)
                {
                    BoundingBox faceBox = face.GetBoundingBox(false);
                    if (!faceBox.IsValid || !BoundingBox.Intersection(inflatedBox, faceBox).IsValid)
                        continue;

                    // Fast reject using curve midpoint first.
                    if (!face.ClosestPoint(midPt, out double uMid, out double vMid))
                        continue;

                    double midDist = face.PointAt(uMid, vMid).DistanceTo(midPt);
                    if (midDist > tol)
                        continue;

                    PointFaceRelation midRel = face.IsPointOnFace(uMid, vMid);
                    if (midRel == PointFaceRelation.Exterior)
                        continue;

                    double maxDist = midDist;
                    bool allOnFace = true;
                    for (int k = 0; k < sampleCount; k++)
                    {
                        if (k == sampleCount / 2)
                            continue;

                        Point3d pt = samplePts[k];
                        if (!face.ClosestPoint(pt, out double u, out double v))
                        {
                            allOnFace = false;
                            break;
                        }

                        double d = face.PointAt(u, v).DistanceTo(pt);
                        if (d > tol)
                        {
                            allOnFace = false;
                            break;
                        }

                        if (d > maxDist)
                            maxDist = d;

                        PointFaceRelation rel = face.IsPointOnFace(u, v);
                        if (rel == PointFaceRelation.Exterior)
                        {
                            // Allow tiny numerical trim-boundary bleed only at endpoints if distance is within tol.
                            bool isEndpoint = k == 0 || k == sampleCount - 1;
                            if (!isEndpoint || d > tol * 0.5)
                            {
                                allOnFace = false;
                                break;
                            }
                        }
                    }

                    if (allOnFace)
                    {
                        results.Add(new CosSupportCandidate(
                            rhObj.Id,
                            face.FaceIndex,
                            maxDist,
                            midRel == PointFaceRelation.Interior));
                    }
                }
            }
            finally
            {
                if (ownsBrep)
                    brep.Dispose();
            }
        }

        results.Sort((a, b) =>
        {
            int intCmp = b.MidpointInterior.CompareTo(a.MidpointInterior);
            if (intCmp != 0) return intCmp;
            return a.MaxDistance.CompareTo(b.MaxDistance);
        });

        return results;
    }

    /// <summary>
    /// Resolves COS support surfaces for any standalone curve segments in a boundary chain.
    /// Automatically binds unambiguous tolerance matches; prompts only on multi-face ambiguity
    /// or when the user explicitly requests PickSupport.
    /// </summary>
    public static List<BoundarySegmentRef> ResolveCosSupportsInteractive(
        RhinoDoc doc,
        List<BoundarySegmentRef> segments,
        string sideLabel,
        bool autoCos,
        bool forcePickSupport,
        out int resolvedCosCount)
    {
        resolvedCosCount = 0;
        if (segments.Count == 0 || (!autoCos && !forcePickSupport))
            return segments;

        double tol = GetDefaultCosTolerance(doc);
        var updated = new List<BoundarySegmentRef>(segments.Count);

        for (int i = 0; i < segments.Count; i++)
        {
            var seg = segments[i];
            if (seg.EdgeIndex >= 0 || seg.IsCurveOnSurface)
            {
                if (seg.IsCurveOnSurface) resolvedCosCount++;
                updated.Add(seg);
                continue;
            }

            var rhObj = doc.Objects.FindId(seg.ObjectId);
            if (rhObj?.Geometry is not Curve curve)
            {
                updated.Add(seg);
                continue;
            }

            if (forcePickSupport)
            {
                if (TryPromptSupportFace(doc, $"{sideLabel}: Select support surface for curve (Enter to keep as G0 free curve)", null, out Guid supId, out int supFace))
                {
                    updated.Add(seg with { SupportObjectId = supId, SupportFaceIndex = supFace });
                    resolvedCosCount++;
                }
                else
                {
                    updated.Add(seg);
                }
                continue;
            }

            var candidates = FindSupportingFaces(doc, curve, tol);
            if (candidates.Count == 0)
            {
                updated.Add(seg);
                continue;
            }

            if (candidates.Count == 1)
            {
                updated.Add(seg with { SupportObjectId = candidates[0].ObjectId, SupportFaceIndex = candidates[0].FaceIndex });
                resolvedCosCount++;
                continue;
            }

            // Multiple candidate faces: if exactly one contains the curve midpoint strictly in its interior,
            // auto-bind it without interrupting the user.
            int interiorCount = 0;
            CosSupportCandidate uniqueInterior = default;
            foreach (var c in candidates)
            {
                if (c.MidpointInterior)
                {
                    interiorCount++;
                    uniqueInterior = c;
                }
            }

            if (interiorCount == 1)
            {
                updated.Add(seg with { SupportObjectId = uniqueInterior.ObjectId, SupportFaceIndex = uniqueInterior.FaceIndex });
                resolvedCosCount++;
                continue;
            }

            // Genuine ambiguity (curve along a shared seam or overlapping surfaces): prompt with Enter = default.
            var allowed = new HashSet<(Guid, int)>();
            foreach (var c in candidates)
                allowed.Add((c.ObjectId, c.FaceIndex));

            if (TryPromptSupportFace(
                doc,
                $"{sideLabel} COS curve touches {candidates.Count} surfaces; pick support face (Enter for default)",
                allowed,
                out Guid chosenId,
                out int chosenFace))
            {
                updated.Add(seg with { SupportObjectId = chosenId, SupportFaceIndex = chosenFace });
                resolvedCosCount++;
            }
            else
            {
                // User pressed Enter (or skipped): use best-ranked default candidate.
                updated.Add(seg with { SupportObjectId = candidates[0].ObjectId, SupportFaceIndex = candidates[0].FaceIndex });
                resolvedCosCount++;
            }
        }

        return updated;
    }

    /// <summary>
    /// Detects whether a standalone 3D curve lies continuously across one or more visible surfaces/faces
    /// (for example a curve projected across multiple unjoined patches or polysurface faces),
    /// returning all distinct supporting object IDs ordered by coverage along the curve.
    /// </summary>
    public static bool TryFindMultiSurfaceSupports(
        RhinoDoc doc,
        Curve curve,
        double tolerance,
        Guid excludeObjectId,
        out List<Guid> supportObjectIds,
        out Guid primarySupportObjectId,
        out int primarySupportFaceIndex,
        out int distinctFaceCount)
    {
        supportObjectIds = new List<Guid>();
        primarySupportObjectId = Guid.Empty;
        primarySupportFaceIndex = -1;
        distinctFaceCount = 0;

        if (doc is null || curve is null || !curve.IsValid)
            return false;

        double tol = System.Math.Max(tolerance, 1e-4);
        BoundingBox curveBox = curve.GetBoundingBox(true);
        if (!curveBox.IsValid)
            return false;

        BoundingBox inflatedBox = curveBox;
        inflatedBox.Inflate(System.Math.Max(tol * 2.0, 0.05));

        const int sampleCount = 25;
        var samplePts = new Point3d[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double frac = (double)k / (sampleCount - 1);
            if (!curve.NormalizedLengthParameter(frac, out double t))
                t = curve.Domain.ParameterAt(frac);
            samplePts[k] = curve.PointAt(t);
        }

        var ownedBreps = new List<Brep>();
        var candidates = new List<(Guid ObjId, int FaceIdx, BrepFace Face)>();

        try
        {
            foreach (var rhObj in doc.Objects.GetObjectList(new ObjectEnumeratorSettings
            {
                NormalObjects = true,
                LockedObjects = false,
                HiddenObjects = false,
                DeletedObjects = false,
                ObjectTypeFilter = ObjectType.Brep | ObjectType.Surface | ObjectType.Extrusion
            }))
            {
                if (rhObj.Id == excludeObjectId)
                    continue;

                BoundingBox objBox = rhObj.Geometry.GetBoundingBox(false);
                if (!objBox.IsValid || !BoundingBox.Intersection(inflatedBox, objBox).IsValid)
                    continue;

                if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
                    continue;

                if (ownsBrep)
                    ownedBreps.Add(brep);

                foreach (BrepFace face in brep.Faces)
                {
                    BoundingBox faceBox = face.GetBoundingBox(false);
                    if (!faceBox.IsValid || !BoundingBox.Intersection(inflatedBox, faceBox).IsValid)
                        continue;

                    candidates.Add((rhObj.Id, face.FaceIndex, face));
                }
            }

            if (candidates.Count == 0)
                return false;

            var winners = new int[sampleCount];
            for (int k = 0; k < sampleCount; k++)
            {
                Point3d pt = samplePts[k];
                bool isEndpoint = k == 0 || k == sampleCount - 1;
                int bestIdx = -1;
                bool bestInterior = false;
                double bestDist = double.PositiveInfinity;

                for (int c = 0; c < candidates.Count; c++)
                {
                    BrepFace face = candidates[c].Face;
                    if (!face.ClosestPoint(pt, out double u, out double v))
                        continue;

                    double d = face.PointAt(u, v).DistanceTo(pt);
                    if (d > tol)
                        continue;

                    PointFaceRelation rel = face.IsPointOnFace(u, v);
                    if (rel == PointFaceRelation.Exterior && (!isEndpoint || d > tol * 0.5))
                        continue;

                    bool isInterior = rel == PointFaceRelation.Interior;
                    if (bestIdx < 0 ||
                        (isInterior && !bestInterior) ||
                        (isInterior == bestInterior && d < bestDist))
                    {
                        bestIdx = c;
                        bestInterior = isInterior;
                        bestDist = d;
                    }
                }

                if (bestIdx < 0)
                    return false;

                winners[k] = bestIdx;
            }

            // Clean up isolated endpoint hits caused by touching neighbor walls.
            if (winners[0] != winners[1] && FaceCoversEndpoint(candidates[winners[1]].Face, samplePts[0], tol))
                winners[0] = winners[1];
            if (winners[sampleCount - 1] != winners[sampleCount - 2] &&
                FaceCoversEndpoint(candidates[winners[sampleCount - 2]].Face, samplePts[sampleCount - 1], tol))
            {
                winners[sampleCount - 1] = winners[sampleCount - 2];
            }

            var faceCounts = new Dictionary<(Guid ObjId, int FaceIdx), int>();
            var objCounts = new Dictionary<Guid, int>();
            for (int k = 0; k < sampleCount; k++)
            {
                var cand = candidates[winners[k]];
                var key = (cand.ObjId, cand.FaceIdx);
                faceCounts[key] = faceCounts.TryGetValue(key, out int fc) ? fc + 1 : 1;
                objCounts[cand.ObjId] = objCounts.TryGetValue(cand.ObjId, out int oc) ? oc + 1 : 1;
            }

            if (faceCounts.Count == 0)
                return false;

            distinctFaceCount = faceCounts.Count;

            var orderedFaces = new List<KeyValuePair<(Guid ObjId, int FaceIdx), int>>(faceCounts);
            orderedFaces.Sort((a, b) => b.Value.CompareTo(a.Value));
            primarySupportObjectId = orderedFaces[0].Key.ObjId;
            primarySupportFaceIndex = orderedFaces[0].Key.FaceIdx;

            var orderedObjs = new List<KeyValuePair<Guid, int>>(objCounts);
            orderedObjs.Sort((a, b) => b.Value.CompareTo(a.Value));
            for (int i = 0; i < orderedObjs.Count; i++)
                supportObjectIds.Add(orderedObjs[i].Key);

            return supportObjectIds.Count > 0;
        }
        finally
        {
            for (int i = 0; i < ownedBreps.Count; i++)
                ownedBreps[i].Dispose();
        }
    }

    private static bool FaceCoversEndpoint(BrepFace face, Point3d pt, double tol)
    {
        if (!face.ClosestPoint(pt, out double u, out double v))
            return false;

        double d = face.PointAt(u, v).DistanceTo(pt);
        if (d > tol)
            return false;

        PointFaceRelation rel = face.IsPointOnFace(u, v);
        return rel != PointFaceRelation.Exterior || d <= tol * 0.5;
    }

    private static bool TryPromptSupportFace(
        RhinoDoc doc,
        string prompt,
        HashSet<(Guid ObjId, int FaceIdx)>? preferredCandidates,
        out Guid supportObjectId,
        out int supportFaceIndex)
    {
        supportObjectId = Guid.Empty;
        supportFaceIndex = -1;

        using var go = new GetObject();
        go.SetCommandPrompt(prompt);
        go.GeometryFilter = ObjectType.Surface;
        go.SubObjectSelect = true;
        go.EnablePreSelect(false, true);
        go.DeselectAllBeforePostSelect = true;
        go.AcceptNothing(true);

        if (preferredCandidates is { Count: > 0 })
        {
            go.SetCustomGeometryFilter((rhObj, geom, ci) =>
            {
                if (rhObj is null) return false;
                int fIdx = ci.ComponentIndexType == ComponentIndexType.BrepFace ? ci.Index : 0;
                return preferredCandidates.Contains((rhObj.Id, fIdx));
            });
        }

        GetResult res = go.Get();
        doc.Objects.UnselectAll();

        if (res != GetResult.Object || go.ObjectCount == 0)
            return false;

        ObjRef picked = go.Object(0);
        Guid objId = picked.ObjectId;
        int faceIdx = picked.GeometryComponentIndex.ComponentIndexType == ComponentIndexType.BrepFace
            ? picked.GeometryComponentIndex.Index
            : 0;

        var rhObjRef = doc.Objects.FindId(objId);
        if (rhObjRef is null || !RhinoEdgeSampler.TryResolveBrep(rhObjRef.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
            return false;

        try
        {
            if (faceIdx < 0 || faceIdx >= brep.Faces.Count)
                faceIdx = 0;
            if (brep.Faces.Count == 0)
                return false;

            supportObjectId = objId;
            supportFaceIndex = faceIdx;
            return true;
        }
        finally
        {
            if (ownsBrep)
                brep.Dispose();
        }
    }

    /// <summary>
    /// Computes the geometric midpoint of the opposite boundary chain so interior COS curves
    /// automatically orient their default departure cross-tangent toward the opposite side.
    /// </summary>
    public static Point3d? TryGetBoundaryMidpoint(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> segments,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        if (segments.Count == 0)
            return null;

        try
        {
            BoundaryChainSampler.OrderSegments(doc, segments, out Curve? joined, parentBrepOverrides);
            using (joined)
            {
                if (joined is null)
                    return null;

                if (!joined.NormalizedLengthParameter(0.5, out double tMid))
                    tMid = joined.Domain.Mid;
                Point3d pt = joined.PointAt(tMid);
                return pt.IsValid ? pt : null;
            }
        }
        catch
        {
            return null;
        }
    }
}
