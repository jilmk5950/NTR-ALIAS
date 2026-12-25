using System;
using System.Collections.Generic;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// One resolved input face in a Surface Fillet set, carrying its oriented normal convention,
/// underlying surface, smoothly extended evaluation surface, and single-face vs polysurface metadata.
/// </summary>
public sealed class ResolvedFilletFace : IDisposable
{
    public required FilletFaceRef Ref { get; init; }
    public required Brep SourceBrep { get; init; }
    public required bool OwnsSourceBrep { get; init; }
    public required BrepFace Face { get; init; }
    public required Surface UnderlyingSurface { get; init; }
    public required Surface ExtendedSurface { get; init; }
    public required bool OwnsExtendedSurface { get; init; }
    public required bool IsSingleFaceBrep { get; init; }
    public required bool ReverseNormal { get; init; }
    public required BoundingBox WorldBounds { get; init; }

    /// <summary>
    /// Evaluates the unit surface normal oriented toward the active fillet quadrant at (u, v).
    /// </summary>
    public Vector3d EvaluateOrientedNormal(double u, double v, bool useExtended = true)
    {
        Surface srf = useExtended ? ExtendedSurface : UnderlyingSurface;
        Vector3d n = srf.NormalAt(u, v);
        if (!n.Unitize())
            n = Vector3d.ZAxis;
        if (Face.OrientationIsReversed)
            n = -n;
        if (ReverseNormal)
            n = -n;
        return n;
    }

    /// <summary>
    /// Evaluates point, 1st/2nd derivatives, and quadrant-oriented unit normal on this face.
    /// </summary>
    public bool TryEvaluate(
        double u,
        double v,
        bool useExtended,
        out Point3d point,
        out Vector3d su,
        out Vector3d sv,
        out Vector3d suu,
        out Vector3d suv,
        out Vector3d svv,
        out Vector3d orientedNormal)
    {
        Surface srf = useExtended ? ExtendedSurface : UnderlyingSurface;
        if (!srf.Evaluate(u, v, 2, out point, out Vector3d[] d) || d.Length < 5)
        {
            su = sv = suu = suv = svv = orientedNormal = Vector3d.Unset;
            return false;
        }

        su = d[0];
        sv = d[1];
        suu = d[2];
        suv = d[3];
        svv = d[4];

        Vector3d rawN = Vector3d.CrossProduct(su, sv);
        if (!rawN.Unitize())
        {
            rawN = srf.NormalAt(u, v);
            if (!rawN.Unitize())
                rawN = Vector3d.ZAxis;
        }

        if (Face.OrientationIsReversed)
            rawN = -rawN;
        if (ReverseNormal)
            rawN = -rawN;

        orientedNormal = rawN;
        return true;
    }

    public void Dispose()
    {
        if (OwnsExtendedSurface)
            ExtendedSurface.Dispose();
        if (OwnsSourceBrep)
            SourceBrep.Dispose();
    }
}

/// <summary>
/// Resolved, G1-ordered, normal-unified face set for one side (Pink Set 1 or Yellow Set 2) of a Surface Fillet.
/// </summary>
public sealed class ResolvedFilletFaceSet : IDisposable
{
    public required IReadOnlyList<ResolvedFilletFace> Faces { get; init; }
    public required bool IsAllSingleFaceBreps { get; init; }
    public required bool HasPolysurfaceFaces { get; init; }
    public required bool FlipNormal { get; init; }
    public required BoundingBox CombinedBounds { get; init; }

    /// <summary>
    /// Finds the closest face in this set to <paramref name="queryPoint"/> on either the trimmed
    /// face domain or the smoothly extended surface.
    /// </summary>
    public bool TryFindClosestFace(
        Point3d queryPoint,
        bool useExtended,
        out ResolvedFilletFace? bestFace,
        out int bestIndex,
        out double bestU,
        out double bestV,
        out Point3d bestPoint)
    {
        bestFace = null;
        bestIndex = -1;
        bestU = 0.0;
        bestV = 0.0;
        bestPoint = Point3d.Unset;
        double bestScore = double.MaxValue;

        for (int i = 0; i < Faces.Count; i++)
        {
            var rf = Faces[i];
            Surface srf = useExtended ? rf.ExtendedSurface : rf.UnderlyingSurface;
            if (!srf.ClosestPoint(queryPoint, out double u, out double v))
                continue;

            Point3d pt = srf.PointAt(u, v);
            double dist = pt.DistanceTo(queryPoint);

            // Strongly prefer faces whose real trimmed BrepFace domain actually contains queryPoint.
            // Without this, overlapping G1-smooth ExtendedSurfaces across an interior seam have ~0
            // distance on both faces and cause face-index flip-flopping along the rail.
            double penalty = 0.0;
            if (!useExtended || Faces.Count > 1)
            {
                Interval uDom = rf.Face.Domain(0);
                Interval vDom = rf.Face.Domain(1);
                double uReal = u;
                double vReal = v;
                if (useExtended && !rf.UnderlyingSurface.ClosestPoint(queryPoint, out uReal, out vReal))
                {
                    uReal = u;
                    vReal = v;
                }

                double uClamp = System.Math.Clamp(uReal, uDom.T0, uDom.T1);
                double vClamp = System.Math.Clamp(vReal, vDom.T0, vDom.T1);
                Point3d realPt = rf.UnderlyingSurface.PointAt(uClamp, vClamp);

                // World-space excursion measures how far pt on ExtendedSurface lies outside the real face bounds.
                double excursion = useExtended ? realPt.DistanceTo(pt) : 0.0;
                bool exteriorTrim = rf.Face.IsPointOnFace(uClamp, vClamp) == PointFaceRelation.Exterior;

                if (excursion > 1e-5 || exteriorTrim)
                {
                    double baseBias = 1e-3 * System.Math.Max(1.0, rf.WorldBounds.Diagonal.Length * 1e-2);
                    penalty = excursion + baseBias;
                }
            }

            double score = dist + penalty;
            if (score < bestScore)
            {
                bestScore = score;
                bestFace = rf;
                bestIndex = i;
                bestU = u;
                bestV = v;
                bestPoint = pt;
            }
        }

        return bestFace is not null;
    }

    public void Dispose()
    {
        foreach (var f in Faces)
            f.Dispose();
    }
}

/// <summary>
/// Resolves Surface Fillet input face references, orders G1-adjacent face chains,
/// unifies face normals toward the target fillet quadrant, and builds smoothly extended
/// temporary surfaces for intersection and rolling-ball rail solving.
/// </summary>
public static class FilletSurfaceSetResolver
{
    /// <summary>
    /// Collects all faces G1-tangent-continuous with <paramref name="seed"/> (within the same Brep
    /// or touching standalone Breps in the document), ordered into a continuous chain.
    /// </summary>
    public static List<FilletFaceRef> CollectG1AdjacentFaces(
        RhinoDoc doc,
        FilletFaceRef seed,
        double angleTolDeg = 5.0,
        double gapTol = 0.0)
    {
        var result = new List<FilletFaceRef>();
        if (doc is null || seed.ObjectId == Guid.Empty || seed.FaceIndex < 0)
            return result;

        double tol = gapTol > 0.0 ? gapTol : System.Math.Max(doc.ModelAbsoluteTolerance * 5.0, 1e-3);
        double cosTol = System.Math.Cos(System.Math.Clamp(angleTolDeg, 0.5, 45.0) * System.Math.PI / 180.0);

        var visited = new HashSet<FilletFaceRef> { seed };
        var queue = new Queue<FilletFaceRef>();
        queue.Enqueue(seed);
        result.Add(seed);

        // Cache Breps for objects touched during BFS (dispose owned extrusions at the end).
        var brepCache = new Dictionary<Guid, (Brep Brep, bool Owns)>();
        try
        {
            if (!TryGetCachedBrep(doc, seed.ObjectId, brepCache, out Brep? seedBrep) ||
                seedBrep is null ||
                seed.FaceIndex >= seedBrep.Faces.Count)
            {
                return result;
            }

            // Pre-collect nearby Brep objects for cross-object standalone surface chaining.
            var docCandidates = new List<(Guid Id, Brep Brep, BoundingBox Box)>();
            foreach (var obj in doc.Objects)
            {
                if (obj is null || obj.IsDeleted || obj.IsHidden || obj.IsLocked)
                    continue;
                if (obj.ObjectType is not (ObjectType.Brep or ObjectType.Surface or ObjectType.Extrusion))
                    continue;
                if (TryGetCachedBrep(doc, obj.Id, brepCache, out Brep? candBrep) && candBrep is { Faces.Count: > 0 })
                {
                    BoundingBox box = candBrep.GetBoundingBox(false);
                    if (box.IsValid)
                        docCandidates.Add((obj.Id, candBrep, box));
                }
            }

            while (queue.Count > 0 && result.Count < 64)
            {
                var curr = queue.Dequeue();
                if (!TryGetCachedBrep(doc, curr.ObjectId, brepCache, out Brep? currBrep) ||
                    currBrep is null ||
                    curr.FaceIndex < 0 ||
                    curr.FaceIndex >= currBrep.Faces.Count)
                {
                    continue;
                }

                BrepFace currFace = currBrep.Faces[curr.FaceIndex];

                // 1. Same-Brep interior edge neighbors.
                foreach (int edgeIdx in currFace.AdjacentEdges())
                {
                    if (edgeIdx < 0 || edgeIdx >= currBrep.Edges.Count)
                        continue;
                    BrepEdge edge = currBrep.Edges[edgeIdx];
                    foreach (int adjFaceIdx in edge.AdjacentFaces())
                    {
                        if (adjFaceIdx == curr.FaceIndex || adjFaceIdx < 0 || adjFaceIdx >= currBrep.Faces.Count)
                            continue;

                        var nextRef = new FilletFaceRef(curr.ObjectId, adjFaceIdx);
                        if (visited.Contains(nextRef))
                            continue;

                        if (AreSameBrepFacesG1AcrossEdge(currFace, currBrep.Faces[adjFaceIdx], edge, cosTol))
                        {
                            visited.Add(nextRef);
                            queue.Enqueue(nextRef);
                            result.Add(nextRef);
                        }
                    }
                }

                // 2. Touching standalone/other-Brep faces sharing a naked boundary edge within tol and G1.
                BoundingBox currBox = currFace.GetBoundingBox(false);
                currBox.Inflate(tol * 2.0);

                var currNakedEdges = new List<BrepEdge>();
                foreach (int edgeIdx in currFace.AdjacentEdges())
                {
                    if (edgeIdx < 0 || edgeIdx >= currBrep.Edges.Count)
                        continue;
                    BrepEdge e = currBrep.Edges[edgeIdx];
                    if (e.Valence == EdgeAdjacency.Naked)
                        currNakedEdges.Add(e);
                }

                if (currNakedEdges.Count == 0)
                    continue;

                foreach (var (candId, candBrep, candBox) in docCandidates)
                {
                    if (candId == curr.ObjectId)
                        continue;
                    if (!BoundingBoxOverlap(currBox, candBox))
                        continue;

                    for (int fi = 0; fi < candBrep.Faces.Count; fi++)
                    {
                        var nextRef = new FilletFaceRef(candId, fi);
                        if (visited.Contains(nextRef))
                            continue;

                        BrepFace candFace = candBrep.Faces[fi];
                        if (AreSeparateFacesG1AlongNakedEdges(currFace, currNakedEdges, candFace, candBrep, tol, cosTol))
                        {
                            visited.Add(nextRef);
                            queue.Enqueue(nextRef);
                            result.Add(nextRef);
                        }
                    }
                }
            }
        }
        finally
        {
            foreach (var kv in brepCache.Values)
            {
                if (kv.Owns)
                    kv.Brep.Dispose();
            }
        }

        return result;
    }

    /// <summary>
    /// Auto-detects initial quadrant normal flips so both sets' normals point toward the opposite set.
    /// </summary>
    public static (bool FlipSide1, bool FlipSide2) DetectInitialQuadrantFlips(
        RhinoDoc doc,
        IReadOnlyList<FilletFaceRef> side1,
        IReadOnlyList<FilletFaceRef> side2,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        if (doc is null || side1.Count == 0 || side2.Count == 0)
            return (false, false);

        using var set1 = Resolve(doc, side1, flipNormal: false, parentBrepOverrides: parentBrepOverrides, extensionFactor: 0.05);
        using var set2 = Resolve(doc, side2, flipNormal: false, parentBrepOverrides: parentBrepOverrides, extensionFactor: 0.05);
        if (set1.Faces.Count == 0 || set2.Faces.Count == 0)
            return (false, false);

        Point3d c1 = ComputeSetCenter(set1, out Vector3d n1);
        Point3d c2 = ComputeSetCenter(set2, out Vector3d n2);

        // Find closest pair of surface points between the two sets for a more accurate local quadrant test.
        if (set2.TryFindClosestFace(c1, useExtended: false, out var f2Near, out _, out double u2, out double v2, out Point3d p2Near) && f2Near is not null)
        {
            if (set1.TryFindClosestFace(p2Near, useExtended: false, out var f1Near, out _, out double u1, out double v1, out Point3d p1Near) && f1Near is not null)
            {
                Vector3d n1Loc = f1Near.EvaluateOrientedNormal(u1, v1, useExtended: false);
                Vector3d n2Loc = f2Near.EvaluateOrientedNormal(u2, v2, useExtended: false);

                // Vector from face 1 toward face 2 interior (center of set 2) and vice versa.
                Vector3d to2 = c2 - p1Near;
                Vector3d to1 = c1 - p2Near;
                bool flip1 = to2.SquareLength > 1e-12 && Vector3d.Multiply(n1Loc, to2) < 0.0;
                bool flip2 = to1.SquareLength > 1e-12 && Vector3d.Multiply(n2Loc, to1) < 0.0;
                return (flip1, flip2);
            }
        }

        Vector3d delta12 = c2 - c1;
        bool f1 = Vector3d.Multiply(n1, delta12) < 0.0;
        bool f2 = Vector3d.Multiply(n2, -delta12) < 0.0;
        return (f1, f2);
    }

    /// <summary>
    /// Computes clean interior 3D anchor points and unified unit surface normals on Set 1 (Pink) and Set 2 (Yellow)
    /// for interactive pre-solve direction confirmation arrows (handles trimmed holes and multi-face chains safely).
    /// </summary>
    public static bool TryComputeDirectionArrowAnchors(
        RhinoDoc doc,
        IReadOnlyList<FilletFaceRef> side1,
        IReadOnlyList<FilletFaceRef> side2,
        bool flipSide1,
        bool flipSide2,
        out Point3d origin1,
        out Vector3d normal1,
        out Point3d origin2,
        out Vector3d normal2,
        out double arrowWorldHint)
    {
        origin1 = Point3d.Unset;
        normal1 = Vector3d.ZAxis;
        origin2 = Point3d.Unset;
        normal2 = Vector3d.ZAxis;
        arrowWorldHint = 4.0;

        if (doc is null || side1.Count == 0 || side2.Count == 0)
            return false;

        using var set1 = Resolve(doc, side1, flipNormal: flipSide1, extensionFactor: 0.0);
        using var set2 = Resolve(doc, side2, flipNormal: flipSide2, extensionFactor: 0.0);
        if (set1.Faces.Count == 0 || set2.Faces.Count == 0)
            return false;

        Point3d approxC1 = set1.CombinedBounds.IsValid ? set1.CombinedBounds.Center : ComputeSetCenter(set1, out _);
        Point3d approxC2 = set2.CombinedBounds.IsValid ? set2.CombinedBounds.Center : ComputeSetCenter(set2, out _);

        bool ok1 = TryFindInteriorSetArrowAnchor(set1, approxC2, out origin1, out normal1);
        bool ok2 = TryFindInteriorSetArrowAnchor(set2, ok1 ? origin1 : approxC1, out origin2, out normal2);

        BoundingBox combined = set1.CombinedBounds;
        combined.Union(set2.CombinedBounds);
        double diag = combined.IsValid ? combined.Diagonal.Length : 20.0;
        arrowWorldHint = System.Math.Clamp(diag * 0.12, 1.0, 25.0);

        return ok1 && ok2;
    }

    private static bool TryFindInteriorSetArrowAnchor(
        ResolvedFilletFaceSet set,
        Point3d oppositeRefPoint,
        out Point3d anchor,
        out Vector3d normal)
    {
        anchor = Point3d.Unset;
        normal = Vector3d.ZAxis;

        if (set.Faces.Count == 0)
            return false;

        // Collect strictly-interior candidate points across the set (prioritizing the middle face of a chain)
        // so faces with central trim holes never place the arrow in empty space.
        int midFaceIdx = set.Faces.Count / 2;
        double bestScore = double.MaxValue;

        double[] grid = { 0.5, 0.35, 0.65, 0.22, 0.78 };
        for (int fi = 0; fi < set.Faces.Count; fi++)
        {
            var rf = set.Faces[fi];
            Interval uDom = rf.Face.Domain(0);
            Interval vDom = rf.Face.Domain(1);
            double faceOrderPenalty = System.Math.Abs(fi - midFaceIdx) * 0.15;

            foreach (double fu in grid)
            {
                double u = uDom.ParameterAt(fu);
                foreach (double fv in grid)
                {
                    double v = vDom.ParameterAt(fv);
                    if (rf.Face.IsPointOnFace(u, v) != PointFaceRelation.Interior)
                        continue;

                    Point3d pt = rf.Face.PointAt(u, v);
                    if (!pt.IsValid)
                        continue;

                    // Prefer points centered on the face (small radial offset from (0.5, 0.5)) and reasonably close
                    // to the opposite set without collapsing directly onto a shared intersection edge.
                    double centerBias = System.Math.Sqrt((fu - 0.5) * (fu - 0.5) + (fv - 0.5) * (fv - 0.5));
                    double distToOpp = oppositeRefPoint.IsValid ? pt.DistanceTo(oppositeRefPoint) : 0.0;
                    double diag = rf.WorldBounds.IsValid ? System.Math.Max(rf.WorldBounds.Diagonal.Length, 1.0) : 10.0;
                    double normDist = distToOpp / diag;
                    double score = normDist * 0.6 + centerBias * 0.9 + faceOrderPenalty;

                    if (score < bestScore)
                    {
                        bestScore = score;
                        anchor = pt;
                        normal = rf.EvaluateOrientedNormal(u, v, useExtended: false);
                    }
                }
            }
        }

        if (anchor.IsValid && normal.Unitize())
            return true;

        // Fallback to face midpoint if face is very narrow or degenerate.
        var fallbackFace = set.Faces[midFaceIdx];
        double mu = fallbackFace.Face.Domain(0).Mid;
        double mv = fallbackFace.Face.Domain(1).Mid;
        anchor = fallbackFace.Face.PointAt(mu, mv);
        normal = fallbackFace.EvaluateOrientedNormal(mu, mv, useExtended: false);
        return anchor.IsValid && normal.Unitize();
    }

    /// <summary>
    /// Resolves a list of <see cref="FilletFaceRef"/> into an ordered, normal-unified
    /// <see cref="ResolvedFilletFaceSet"/> with smoothly extended temporary evaluation surfaces.
    /// </summary>
    public static ResolvedFilletFaceSet Resolve(
        RhinoDoc doc,
        IReadOnlyList<FilletFaceRef> faceRefs,
        bool flipNormal,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null,
        double extensionFactor = 0.35)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(faceRefs);

        var rawItems = new List<(FilletFaceRef Ref, Brep Brep, bool OwnsBrep, BrepFace Face, bool IsSingleFace, BoundingBox Box)>();
        var seen = new HashSet<FilletFaceRef>();

        try
        {
            foreach (var fref in faceRefs)
            {
                if (fref.ObjectId == Guid.Empty || fref.FaceIndex < 0 || !seen.Add(fref))
                    continue;

                if (!RhinoEdgeSampler.TryResolveSupportBrep(doc, fref.ObjectId, parentBrepOverrides, out Brep? brep, out bool ownsBrep) ||
                    brep is null ||
                    fref.FaceIndex >= brep.Faces.Count)
                {
                    if (ownsBrep)
                        brep?.Dispose();
                    continue;
                }

                BrepFace face = brep.Faces[fref.FaceIndex];
                BoundingBox box = face.GetBoundingBox(true);
                rawItems.Add((fref, brep, ownsBrep, face, brep.Faces.Count == 1, box));
            }

            if (rawItems.Count == 0)
                throw new InvalidOperationException("No valid input faces could be resolved for fillet set.");

            // Order faces along a continuous chain (adjacent faces first).
            var orderedIndices = OrderFaceChain(rawItems, System.Math.Max(doc.ModelAbsoluteTolerance * 10.0, 1e-2));

            // Unify face normals consistently along the ordered chain so adjacent faces agree in orientation.
            var perFaceReverse = ComputeUnifiedNormalFlags(rawItems, orderedIndices, flipNormal);

            var resolved = new List<ResolvedFilletFace>(orderedIndices.Count);
            bool allSingle = true;
            bool hasPoly = false;
            BoundingBox combined = BoundingBox.Empty;

            for (int k = 0; k < orderedIndices.Count; k++)
            {
                int idx = orderedIndices[k];
                var item = rawItems[idx];
                Surface underlying = item.Face.UnderlyingSurface();
                Surface extSrf = BuildSmoothlyExtendedSurface(underlying, extensionFactor, out bool ownsExt);

                if (item.IsSingleFace)
                    allSingle &= true;
                else
                {
                    allSingle = false;
                    hasPoly = true;
                }

                if (item.Box.IsValid)
                    combined.Union(item.Box);

                resolved.Add(new ResolvedFilletFace
                {
                    Ref = item.Ref,
                    SourceBrep = item.Brep,
                    OwnsSourceBrep = item.OwnsBrep,
                    Face = item.Face,
                    UnderlyingSurface = underlying,
                    ExtendedSurface = extSrf,
                    OwnsExtendedSurface = ownsExt,
                    IsSingleFaceBrep = item.IsSingleFace,
                    ReverseNormal = perFaceReverse[k],
                    WorldBounds = item.Box
                });
            }

            return new ResolvedFilletFaceSet
            {
                Faces = resolved,
                IsAllSingleFaceBreps = allSingle,
                HasPolysurfaceFaces = hasPoly,
                FlipNormal = flipNormal,
                CombinedBounds = combined
            };
        }
        catch
        {
            foreach (var item in rawItems)
            {
                if (item.OwnsBrep)
                    item.Brep.Dispose();
            }
            throw;
        }
    }

    private static Surface BuildSmoothlyExtendedSurface(Surface underlying, double extensionFactor, out bool ownsExtended)
    {
        ownsExtended = false;
        if (extensionFactor <= 1e-4)
            return underlying;

        BoundingBox box = underlying.GetBoundingBox(false);
        double diag = box.IsValid ? box.Diagonal.Length : 10.0;
        double extLen = System.Math.Clamp(diag * extensionFactor, 0.5, System.Math.Max(diag * 0.75, 5.0));

        Surface? current = underlying.Duplicate() as Surface;
        if (current is null)
            return underlying;

        try
        {
            IsoStatus[] sides = { IsoStatus.West, IsoStatus.East, IsoStatus.South, IsoStatus.North };
            foreach (var side in sides)
            {
                // Skip closed/periodic directions to avoid self-overlap.
                int dir = side is IsoStatus.West or IsoStatus.East ? 0 : 1;
                if (current.IsClosed(dir))
                    continue;

                Surface? next = current.Extend(side, extLen, smooth: true);
                if (next is not null && next.IsValid)
                {
                    current.Dispose();
                    current = next;
                }
                else
                {
                    next?.Dispose();
                }
            }

            ownsExtended = true;
            return current;
        }
        catch
        {
            current.Dispose();
            ownsExtended = false;
            return underlying;
        }
    }

    private static List<int> OrderFaceChain(
        List<(FilletFaceRef Ref, Brep Brep, bool OwnsBrep, BrepFace Face, bool IsSingleFace, BoundingBox Box)> items,
        double tol)
    {
        int n = items.Count;
        if (n <= 1)
            return new List<int> { 0 };

        // Build adjacency list between faces based on shared edges or close bounding-box/boundary proximity.
        var adj = new List<int>[n];
        for (int i = 0; i < n; i++)
            adj[i] = new List<int>();

        for (int i = 0; i < n; i++)
        {
            for (int j = i + 1; j < n; j++)
            {
                if (AreItemsAdjacent(items[i], items[j], tol))
                {
                    adj[i].Add(j);
                    adj[j].Add(i);
                }
            }
        }

        // Start from an endpoint (degree <= 1) if possible, else index 0.
        int start = 0;
        for (int i = 0; i < n; i++)
        {
            if (adj[i].Count <= 1)
            {
                start = i;
                break;
            }
        }

        var ordered = new List<int>(n);
        var visited = new bool[n];

        // Walk greedily along adjacency chains; if disconnected components exist, append them in nearest-centroid order.
        int current = start;
        while (ordered.Count < n)
        {
            if (!visited[current])
            {
                visited[current] = true;
                ordered.Add(current);
            }

            int next = -1;
            foreach (int nb in adj[current])
            {
                if (!visited[nb])
                {
                    next = nb;
                    break;
                }
            }

            if (next < 0)
            {
                Point3d currCenter = items[current].Box.Center;
                double bestDist = double.MaxValue;
                for (int i = 0; i < n; i++)
                {
                    if (visited[i])
                        continue;
                    double d = items[i].Box.Center.DistanceTo(currCenter);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        next = i;
                    }
                }
            }

            if (next < 0)
                break;
            current = next;
        }

        return ordered;
    }

    private static bool[] ComputeUnifiedNormalFlags(
        List<(FilletFaceRef Ref, Brep Brep, bool OwnsBrep, BrepFace Face, bool IsSingleFace, BoundingBox Box)> items,
        List<int> orderedIndices,
        bool globalFlip)
    {
        int n = orderedIndices.Count;
        var flags = new bool[n];
        flags[0] = globalFlip;

        for (int k = 1; k < n; k++)
        {
            var prev = items[orderedIndices[k - 1]];
            var curr = items[orderedIndices[k]];
            bool prevRev = flags[k - 1];

            Vector3d nPrev = EvaluateFaceCenterNormal(prev.Face, prevRev);
            Vector3d nCurrSame = EvaluateFaceCenterNormal(curr.Face, globalFlip);

            // Check normal agreement at closest boundary point between prev and curr.
            Point3d currCenter = curr.Box.Center;
            if (prev.Face.ClosestPoint(currCenter, out double uP, out double vP))
            {
                Point3d pSeam = prev.Face.PointAt(uP, vP);
                if (curr.Face.ClosestPoint(pSeam, out double uC, out double vC))
                {
                    nPrev = EvaluateFaceNormal(prev.Face, uP, vP, prevRev);
                    nCurrSame = EvaluateFaceNormal(curr.Face, uC, vC, globalFlip);
                }
            }

            flags[k] = Vector3d.Multiply(nPrev, nCurrSame) < 0.0 ? !globalFlip : globalFlip;
        }

        return flags;
    }

    private static Vector3d EvaluateFaceCenterNormal(BrepFace face, bool reverse)
    {
        double u = face.Domain(0).Mid;
        double v = face.Domain(1).Mid;
        return EvaluateFaceNormal(face, u, v, reverse);
    }

    private static Vector3d EvaluateFaceNormal(BrepFace face, double u, double v, bool reverse)
    {
        Vector3d n = face.NormalAt(u, v);
        if (!n.Unitize())
            n = Vector3d.ZAxis;
        if (face.OrientationIsReversed)
            n = -n;
        if (reverse)
            n = -n;
        return n;
    }

    private static bool AreItemsAdjacent(
        (FilletFaceRef Ref, Brep Brep, bool OwnsBrep, BrepFace Face, bool IsSingleFace, BoundingBox Box) a,
        (FilletFaceRef Ref, Brep Brep, bool OwnsBrep, BrepFace Face, bool IsSingleFace, BoundingBox Box) b,
        double tol)
    {
        if (a.Ref.ObjectId == b.Ref.ObjectId)
        {
            foreach (int adjFaceIdx in a.Face.AdjacentFaces())
            {
                if (adjFaceIdx == b.Ref.FaceIndex)
                    return true;
            }
            return false;
        }

        BoundingBox boxA = a.Box;
        boxA.Inflate(tol * 2.0);
        if (!BoundingBoxOverlap(boxA, b.Box))
            return false;

        foreach (int edgeIdx in a.Face.AdjacentEdges())
        {
            if (edgeIdx < 0 || edgeIdx >= a.Brep.Edges.Count)
                continue;
            Point3d mid = a.Brep.Edges[edgeIdx].PointAtNormalizedLength(0.5);
            if (b.Face.ClosestPoint(mid, out double u, out double v) &&
                b.Face.PointAt(u, v).DistanceTo(mid) <= tol)
            {
                return true;
            }
        }

        return false;
    }

    private static bool AreSameBrepFacesG1AcrossEdge(BrepFace faceA, BrepFace faceB, BrepEdge edge, double cosTol)
    {
        double[] fracs = { 0.25, 0.5, 0.75 };
        foreach (double f in fracs)
        {
            if (!edge.NormalizedLengthParameter(f, out double t))
                t = edge.Domain.ParameterAt(f);
            Point3d pt = edge.PointAt(t);
            if (!faceA.ClosestPoint(pt, out double uA, out double vA) ||
                !faceB.ClosestPoint(pt, out double uB, out double vB))
                return false;

            Vector3d nA = EvaluateFaceNormal(faceA, uA, vA, false);
            Vector3d nB = EvaluateFaceNormal(faceB, uB, vB, false);
            if (System.Math.Abs(Vector3d.Multiply(nA, nB)) < cosTol)
                return false;
        }
        return true;
    }

    private static bool AreSeparateFacesG1AlongNakedEdges(
        BrepFace faceA,
        List<BrepEdge> nakedEdgesA,
        BrepFace faceB,
        Brep brepB,
        double gapTol,
        double cosTol)
    {
        foreach (BrepEdge eA in nakedEdgesA)
        {
            Point3d midA = eA.PointAtNormalizedLength(0.5);
            foreach (int eBIdx in faceB.AdjacentEdges())
            {
                if (eBIdx < 0 || eBIdx >= brepB.Edges.Count)
                    continue;
                BrepEdge eB = brepB.Edges[eBIdx];
                if (eB.Valence != EdgeAdjacency.Naked)
                    continue;

                if (!eB.ClosestPoint(midA, out double tB))
                    continue;
                if (eB.PointAt(tB).DistanceTo(midA) > gapTol)
                    continue;

                if (!faceA.ClosestPoint(midA, out double uA, out double vA) ||
                    !faceB.ClosestPoint(midA, out double uB, out double vB))
                    continue;

                Vector3d nA = EvaluateFaceNormal(faceA, uA, vA, false);
                Vector3d nB = EvaluateFaceNormal(faceB, uB, vB, false);
                if (System.Math.Abs(Vector3d.Multiply(nA, nB)) >= cosTol)
                    return true;
            }
        }
        return false;
    }

    private static Point3d ComputeSetCenter(ResolvedFilletFaceSet set, out Vector3d avgNormal)
    {
        Point3d sumP = Point3d.Origin;
        Vector3d sumN = Vector3d.Zero;
        int count = 0;
        foreach (var rf in set.Faces)
        {
            double u = rf.Face.Domain(0).Mid;
            double v = rf.Face.Domain(1).Mid;
            sumP += rf.Face.PointAt(u, v);
            sumN += rf.EvaluateOrientedNormal(u, v, useExtended: false);
            count++;
        }

        if (count == 0)
        {
            avgNormal = Vector3d.ZAxis;
            return Point3d.Origin;
        }

        avgNormal = sumN;
        if (!avgNormal.Unitize())
            avgNormal = Vector3d.ZAxis;
        return sumP / count;
    }

    private static bool TryGetCachedBrep(
        RhinoDoc doc,
        Guid id,
        Dictionary<Guid, (Brep Brep, bool Owns)> cache,
        out Brep? brep)
    {
        if (cache.TryGetValue(id, out var existing))
        {
            brep = existing.Brep;
            return true;
        }

        var obj = doc.Objects.FindId(id);
        if (obj is not null && RhinoEdgeSampler.TryResolveBrep(obj.Geometry, out Brep? b, out bool owns) && b is not null)
        {
            cache[id] = (b, owns);
            brep = b;
            return true;
        }

        brep = null;
        return false;
    }

    private static bool BoundingBoxOverlap(BoundingBox a, BoundingBox b)
    {
        if (!a.IsValid || !b.IsValid)
            return false;
        return a.Min.X <= b.Max.X && a.Max.X >= b.Min.X &&
               a.Min.Y <= b.Max.Y && a.Max.Y >= b.Min.Y &&
               a.Min.Z <= b.Max.Z && a.Max.Z >= b.Min.Z;
    }
}
