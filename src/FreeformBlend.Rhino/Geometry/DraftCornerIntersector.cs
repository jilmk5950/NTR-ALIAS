using System;
using System.Collections.Generic;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Implements Alias-style "Intersect Flanges" trimming for adjacent draft/flange Breps
/// meeting at G0 sharp corners, supporting 3+ segment chains and closed loops where a single
/// flange may be trimmed at both its West and East U-ends.
/// </summary>
public static class DraftCornerIntersector
{
    private readonly record struct CornerHit(
        int IndexA,
        int IndexB,
        IsoStatus EndA,
        IsoStatus EndB,
        Curve IntersectionCurve);

    /// <summary>
    /// Computes corner intersections for all adjacent G0 corner pairs, extends each affected Brep
    /// once along its required U-end(s) (West and/or East), splits it with all of its corner
    /// intersection curves, and retains the face containing the original unextended midpoint.
    /// Any degenerate or non-intersecting corner safely falls back to the original unextended Brep(s).
    /// </summary>
    public static void IntersectAdjacentCorners(
        List<Brep> breps,
        IReadOnlyList<(int IndexA, int IndexB, Point3d CornerPoint)> cornerPairs,
        double draftLength,
        double tolerance,
        out int successCount,
        out int fallbackCount)
    {
        ArgumentNullException.ThrowIfNull(breps);
        ArgumentNullException.ThrowIfNull(cornerPairs);

        successCount = 0;
        fallbackCount = 0;

        if (breps.Count < 2 || cornerPairs.Count == 0)
            return;

        double tol = tolerance > 1e-9 ? tolerance : 1e-3;
        double safeDraftLen = Math.Max(draftLength, 1e-3);
        double maxExt = Math.Max(1.0, safeDraftLen * 3.0);
        double extLen = Math.Clamp(safeDraftLen * 1.5, 1.0, maxExt);

        var hits = new List<CornerHit>(cornerPairs.Count);

        try
        {
            // Pass 1: Compute the closest intersection curve for each valid corner pair.
            foreach (var (indexA, indexB, cornerPoint) in cornerPairs)
            {
                if (indexA < 0 || indexA >= breps.Count ||
                    indexB < 0 || indexB >= breps.Count ||
                    indexA == indexB)
                {
                    fallbackCount++;
                    continue;
                }

                Brep? brepA = breps[indexA];
                Brep? brepB = breps[indexB];
                if (brepA is null || brepB is null ||
                    brepA.Faces.Count == 0 || brepB.Faces.Count == 0)
                {
                    fallbackCount++;
                    continue;
                }

                if (TryComputeCornerIntersection(
                        brepA, brepB, cornerPoint, extLen, tol,
                        out IsoStatus endA, out IsoStatus endB, out Curve? bestCurve))
                {
                    hits.Add(new CornerHit(indexA, indexB, endA, endB, bestCurve!));
                }
                else
                {
                    fallbackCount++;
                }
            }

            if (hits.Count == 0)
                return;

            // Aggregate required U-end extensions and split curves per Brep index.
            var extendWest = new bool[breps.Count];
            var extendEast = new bool[breps.Count];
            var curvesPerBrep = new List<Curve>?[breps.Count];

            foreach (CornerHit hit in hits)
            {
                RegisterCornerForBrep(hit.IndexA, hit.EndA, hit.IntersectionCurve, extendWest, extendEast, curvesPerBrep);
                RegisterCornerForBrep(hit.IndexB, hit.EndB, hit.IntersectionCurve, extendWest, extendEast, curvesPerBrep);
            }

            // Pass 2: Extend each affected Brep once along its required U-end(s) and split with all its corner curves.
            var trimmedCandidates = new Brep?[breps.Count];
            for (int i = 0; i < breps.Count; i++)
            {
                List<Curve>? splitCurves = curvesPerBrep[i];
                if (splitCurves is null || splitCurves.Count == 0)
                    continue;

                trimmedCandidates[i] = ExtendAndSplitBrep(
                    breps[i], extendWest[i], extendEast[i], extLen, splitCurves, tol);
            }

            // Pass 3: Replace Breps whose multi-corner split succeeded and tally corner outcomes.
            for (int i = 0; i < breps.Count; i++)
            {
                Brep? candidate = trimmedCandidates[i];
                if (candidate is null)
                    continue;

                Brep oldBrep = breps[i];
                breps[i] = candidate;
                oldBrep.Dispose();
            }

            foreach (CornerHit hit in hits)
            {
                if (trimmedCandidates[hit.IndexA] is not null && trimmedCandidates[hit.IndexB] is not null)
                    successCount++;
                else
                    fallbackCount++;
            }
        }
        finally
        {
            foreach (CornerHit hit in hits)
                hit.IntersectionCurve.Dispose();
        }
    }

    private static void RegisterCornerForBrep(
        int index,
        IsoStatus end,
        Curve curve,
        bool[] extendWest,
        bool[] extendEast,
        List<Curve>?[] curvesPerBrep)
    {
        if (end == IsoStatus.West)
            extendWest[index] = true;
        else if (end == IsoStatus.East)
            extendEast[index] = true;

        curvesPerBrep[index] ??= new List<Curve>(2);
        curvesPerBrep[index]!.Add(curve);
    }

    private static bool TryComputeCornerIntersection(
        Brep brepA,
        Brep brepB,
        Point3d cornerPoint,
        double extLen,
        double tol,
        out IsoStatus endA,
        out IsoStatus endB,
        out Curve? bestCurve)
    {
        endA = IsoStatus.None;
        endB = IsoStatus.None;
        bestCurve = null;

        Surface? baseSrfA = brepA.Faces[0].UnderlyingSurface();
        Surface? baseSrfB = brepB.Faces[0].UnderlyingSurface();
        if (baseSrfA is null || baseSrfB is null)
            return false;

        endA = FindNearestUEnd(baseSrfA, cornerPoint);
        endB = FindNearestUEnd(baseSrfB, cornerPoint);

        Surface? extSrfA = null;
        Surface? extSrfB = null;
        Curve[]? intCurves = null;

        try
        {
            extSrfA = baseSrfA.Extend(endA, extLen, smooth: false);
            extSrfB = baseSrfB.Extend(endB, extLen, smooth: false);
            if (extSrfA is null || extSrfB is null)
                return false;

            if (!Intersection.SurfaceSurface(extSrfA, extSrfB, tol, out intCurves, out _) ||
                intCurves is null || intCurves.Length == 0)
            {
                return false;
            }

            Curve? selected = SelectClosestCurve(intCurves, cornerPoint);
            if (selected is null || selected.GetLength() <= tol)
                return false;

            bestCurve = selected.DuplicateCurve();
            return bestCurve is not null;
        }
        finally
        {
            extSrfA?.Dispose();
            extSrfB?.Dispose();

            if (intCurves is not null)
            {
                foreach (Curve? c in intCurves)
                    c?.Dispose();
            }
        }
    }

    private static Brep? ExtendAndSplitBrep(
        Brep originalBrep,
        bool extendWest,
        bool extendEast,
        double extLen,
        IReadOnlyList<Curve> splitCurves,
        double tol)
    {
        Surface? baseSrf = originalBrep.Faces[0].UnderlyingSurface();
        if (baseSrf is null)
            return null;

        Interval uDom = baseSrf.Domain(0);
        Interval vDom = baseSrf.Domain(1);
        Point3d keepPoint = baseSrf.PointAt(uDom.Mid, vDom.Mid);

        Surface? currentSrf = null;
        Brep? extBrep = null;

        try
        {
            if (extendWest)
            {
                currentSrf = baseSrf.Extend(IsoStatus.West, extLen, smooth: false);
                if (currentSrf is null)
                    return null;
            }

            if (extendEast)
            {
                Surface source = currentSrf ?? baseSrf;
                Surface? nextSrf = source.Extend(IsoStatus.East, extLen, smooth: false);
                currentSrf?.Dispose();
                currentSrf = nextSrf;
                if (currentSrf is null)
                    return null;
            }

            Surface targetSrf = currentSrf ?? baseSrf;
            extBrep = Brep.CreateFromSurface(targetSrf);
            if (extBrep is null || extBrep.Faces.Count == 0)
                return null;

            return SplitAndKeepHalf(extBrep, splitCurves, keepPoint, tol);
        }
        finally
        {
            extBrep?.Dispose();
            currentSrf?.Dispose();
        }
    }

    private static IsoStatus FindNearestUEnd(Surface surface, Point3d cornerPoint)
    {
        Interval uDom = surface.Domain(0);
        Interval vDom = surface.Domain(1);

        double dWest = Math.Min(
            surface.PointAt(uDom.Min, vDom.Min).DistanceTo(cornerPoint),
            surface.PointAt(uDom.Min, vDom.Mid).DistanceTo(cornerPoint));

        double dEast = Math.Min(
            surface.PointAt(uDom.Max, vDom.Min).DistanceTo(cornerPoint),
            surface.PointAt(uDom.Max, vDom.Mid).DistanceTo(cornerPoint));

        return dWest <= dEast ? IsoStatus.West : IsoStatus.East;
    }

    private static Curve? SelectClosestCurve(Curve[] curves, Point3d cornerPoint)
    {
        Curve? best = null;
        double bestDist = double.MaxValue;

        foreach (Curve? curve in curves)
        {
            if (curve is null || !curve.ClosestPoint(cornerPoint, out double t))
                continue;

            double dist = curve.PointAt(t).DistanceTo(cornerPoint);
            if (dist < bestDist)
            {
                bestDist = dist;
                best = curve;
            }
        }

        return best;
    }

    private static Brep? SplitAndKeepHalf(
        Brep extendedBrep,
        IReadOnlyList<Curve> splitCurves,
        Point3d keepPoint,
        double tol)
    {
        using Brep? splitResult = extendedBrep.Faces[0].Split(splitCurves, tol);
        if (splitResult is null || splitResult.Faces.Count < 2)
            return null;

        BrepFace? bestFace = null;
        double bestDist = double.MaxValue;

        foreach (BrepFace face in splitResult.Faces)
        {
            if (!face.ClosestPoint(keepPoint, out double u, out double v))
                continue;

            PointFaceRelation rel = face.IsPointOnFace(u, v);
            if (rel == PointFaceRelation.Exterior)
                continue;

            double dist = face.PointAt(u, v).DistanceTo(keepPoint);
            if (dist < bestDist)
            {
                bestDist = dist;
                bestFace = face;
            }
        }

        if (bestFace is null)
            return null;

        Brep? kept = bestFace.DuplicateFace(duplicateMeshes: false);
        if (kept is null || !kept.IsValid)
        {
            kept?.Dispose();
            return null;
        }

        return kept;
    }
}
