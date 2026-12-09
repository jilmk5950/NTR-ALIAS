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
