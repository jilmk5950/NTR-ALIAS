using System;
using System.Collections.Generic;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Implements Alias-style "Intersect Flanges" trimming for adjacent draft/flange Breps
/// meeting at G0 sharp corners, plus optional "Trim Convert" reconstruction into clean
/// untrimmed 4-sided non-rational B-Spline surfaces (including with Crown).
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
        IntersectAdjacentCorners(
            breps,
            cornerPairs,
            draftLength,
            tolerance,
            out successCount,
            out fallbackCount,
            trimConvert: false,
            sourceSurfaces: null,
            convertedSurfacesOut: null,
            out _,
            out _);
    }

    /// <summary>
    /// Computes corner intersections and optionally converts each trimmed Brep into a clean
    /// untrimmed 4-sided non-rational B-Spline surface (compatible with Crown).
    /// </summary>
    public static void IntersectAdjacentCorners(
        List<Brep> breps,
        IReadOnlyList<(int IndexA, int IndexB, Point3d CornerPoint)> cornerPairs,
        double draftLength,
        double tolerance,
        out int successCount,
        out int fallbackCount,
        bool trimConvert,
        IReadOnlyList<BSplineSurfaceData>? sourceSurfaces,
        BSplineSurfaceData?[]? convertedSurfacesOut,
        out int trimConvertSuccessCount,
        out int trimConvertFallbackCount,
        bool explicitControl = false,
        int explicitMaxUSpans = 0,
        bool bezierSurfaces = false)
    {
        ArgumentNullException.ThrowIfNull(breps);
        ArgumentNullException.ThrowIfNull(cornerPairs);

        successCount = 0;
        fallbackCount = 0;
        trimConvertSuccessCount = 0;
        trimConvertFallbackCount = 0;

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

            // Aggregate required U-end extensions, split curves, and explicit West/East curves per Brep index.
            var extendWest = new bool[breps.Count];
            var extendEast = new bool[breps.Count];
            var curvesPerBrep = new List<Curve>?[breps.Count];
            var westCurvePerBrep = new Curve?[breps.Count];
            var eastCurvePerBrep = new Curve?[breps.Count];

            foreach (CornerHit hit in hits)
            {
                RegisterCornerForBrep(hit.IndexA, hit.EndA, hit.IntersectionCurve, extendWest, extendEast, curvesPerBrep, westCurvePerBrep, eastCurvePerBrep);
                RegisterCornerForBrep(hit.IndexB, hit.EndB, hit.IntersectionCurve, extendWest, extendEast, curvesPerBrep, westCurvePerBrep, eastCurvePerBrep);
            }

            // Pass 2: Extend each affected Brep once along its required U-end(s), split, and optionally Trim Convert.
            var trimmedCandidates = new Brep?[breps.Count];
            for (int i = 0; i < breps.Count; i++)
            {
                List<Curve>? splitCurves = curvesPerBrep[i];
                if (splitCurves is null || splitCurves.Count == 0)
                    continue;

                BSplineSurfaceData? srcData = (sourceSurfaces is not null && i < sourceSurfaces.Count)
                    ? sourceSurfaces[i]
                    : null;

                Brep? resultBrep = ExtendAndSplitBrep(
                    breps[i],
                    extendWest[i],
                    extendEast[i],
                    extLen,
                    splitCurves,
                    westCurvePerBrep[i],
                    eastCurvePerBrep[i],
                    trimConvert,
                    srcData,
                    tol,
                    explicitControl,
                    explicitMaxUSpans,
                    bezierSurfaces,
                    out BSplineSurfaceData? convertedData,
                    out bool didConvert,
                    out bool convertFailed);

                trimmedCandidates[i] = resultBrep;
                if (didConvert)
                {
                    trimConvertSuccessCount++;
                    if (convertedSurfacesOut is not null && i < convertedSurfacesOut.Length)
                        convertedSurfacesOut[i] = convertedData;
                }
                else if (convertFailed)
                {
                    trimConvertFallbackCount++;
                }
            }

            // Pass 3: Replace Breps whose multi-corner split (or Trim Convert) succeeded and tally corner outcomes.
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
        List<Curve>?[] curvesPerBrep,
        Curve?[] westCurvePerBrep,
        Curve?[] eastCurvePerBrep)
    {
        if (end == IsoStatus.West)
        {
            extendWest[index] = true;
            westCurvePerBrep[index] ??= curve;
        }
        else if (end == IsoStatus.East)
        {
            extendEast[index] = true;
            eastCurvePerBrep[index] ??= curve;
        }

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
        Curve? westCurve,
        Curve? eastCurve,
        bool trimConvert,
        BSplineSurfaceData? sourceData,
        double tol,
        bool explicitControl,
        int explicitMaxUSpans,
        bool bezierSurfaces,
        out BSplineSurfaceData? convertedData,
        out bool didConvert,
        out bool convertFailed)
    {
        convertedData = null;
        didConvert = false;
        convertFailed = false;

        Surface? baseSrf = originalBrep.Faces[0].UnderlyingSurface();
        if (baseSrf is null)
            return null;

        Interval origUDom = baseSrf.Domain(0);
        Interval origVDom = baseSrf.Domain(1);
        Point3d keepPoint = baseSrf.PointAt(origUDom.Mid, origVDom.Mid);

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

            Brep? trimmed = SplitAndKeepHalf(extBrep, splitCurves, keepPoint, tol);
            if (trimmed is null || !trimConvert)
                return trimmed;

            // Attempt Trim Convert: reconstruct a clean untrimmed 4-sided non-rational B-Spline surface.
            if (TryConvertTrimmedPatch(
                    targetSrf,
                    origUDom,
                    origVDom,
                    westCurve,
                    eastCurve,
                    sourceData,
                    tol,
                    explicitControl,
                    explicitMaxUSpans,
                    bezierSurfaces,
                    out BSplineSurfaceData? fitData,
                    out Brep? convertedBrep) &&
                fitData is not null &&
                convertedBrep is not null)
            {
                trimmed.Dispose();
                convertedData = fitData;
                didConvert = true;
                return convertedBrep;
            }

            convertFailed = true;
            return trimmed;
        }
        finally
        {
            extBrep?.Dispose();
            currentSrf?.Dispose();
        }
    }

    private static bool TryConvertTrimmedPatch(
        Surface targetSrf,
        Interval origUDom,
        Interval origVDom,
        Curve? westCurve,
        Curve? eastCurve,
        BSplineSurfaceData? sourceData,
        double tol,
        bool explicitControl,
        int explicitMaxUSpans,
        bool bezierSurfaces,
        out BSplineSurfaceData? convertedData,
        out Brep? convertedBrep)
    {
        convertedData = null;
        convertedBrep = null;

        int nv = 25;
        int nu = sourceData is not null ? Math.Max(25, sourceData.UCount * 3) : 25;
        Interval extUDom = targetSrf.Domain(0);
        Interval extVDom = targetSrf.Domain(1);
        double vSpan = Math.Max(origVDom.Length, 1e-9);

        if (!TrySampleBoundaryUV(targetSrf, westCurve, isWest: true, origUDom, origVDom, extUDom, vSpan, nv, out double[] uW, out double[] vW))
            return false;
        if (!TrySampleBoundaryUV(targetSrf, eastCurve, isWest: false, origUDom, origVDom, extUDom, vSpan, nv, out double[] uE, out double[] vE))
            return false;

        // Verify West and East boundaries never cross or invert along V.
        for (int j = 0; j < nv; j++)
        {
            if (uE[j] - uW[j] <= 1e-6)
                return false;
        }

        var grid = new Vec3[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            double s = (double)i / (nu - 1);
            for (int j = 0; j < nv; j++)
            {
                double u = Math.Clamp((1.0 - s) * uW[j] + s * uE[j], extUDom.Min, extUDom.Max);
                double v = Math.Clamp((1.0 - s) * vW[j] + s * vE[j], extVDom.Min, extVDom.Max);
                Point3d pt = targetSrf.PointAt(u, v);
                if (!pt.IsValid)
                    return false;
                grid[i, j] = new Vec3(pt.X, pt.Y, pt.Z);
            }
        }

        int prefUDeg = sourceData?.UDegree ?? 3;
        int prefUSpans = sourceData?.USpans ?? 1;
        int prefVDeg = sourceData?.VDegree ?? 1;
        int? maxUSpansLimit = explicitControl ? Math.Max(1, explicitMaxUSpans) : null;
        bool lockUDegree = explicitControl;
        bool singleSpanVOnly = bezierSurfaces;

        TrimConvertResult fit = DraftTrimConvertSolver.FitUntrimmedPatch(
            grid, prefUDeg, prefUSpans, prefVDeg, tol, maxUSpansLimit, lockUDegree, singleSpanVOnly);

        double maxAllowedDev = explicitControl
            ? Math.Max(tol * 100.0, 0.25)
            : Math.Max(tol * 25.0, 0.05);
        if (!double.IsFinite(fit.MaxDeviation) || fit.MaxDeviation > maxAllowedDev)
            return false;

        Brep? candidate = null;
        try
        {
            candidate = RhinoSurfaceBuilder.ToBrep(fit.Surface);
            if (candidate is null || !candidate.IsValid || candidate.Faces.Count != 1)
            {
                candidate?.Dispose();
                return false;
            }

            convertedData = fit.Surface;
            convertedBrep = candidate;
            return true;
        }
        catch
        {
            candidate?.Dispose();
            return false;
        }
    }

    private static bool TrySampleBoundaryUV(
        Surface targetSrf,
        Curve? cornerCurve,
        bool isWest,
        Interval origUDom,
        Interval origVDom,
        Interval extUDom,
        double vSpan,
        int nv,
        out double[] uOut,
        out double[] vOut)
    {
        uOut = new double[nv];
        vOut = new double[nv];

        if (cornerCurve is null)
        {
            double uConst = isWest ? origUDom.Min : origUDom.Max;
            for (int j = 0; j < nv; j++)
            {
                double w = (double)j / (nv - 1);
                uOut[j] = uConst;
                vOut[j] = origVDom.Min + w * vSpan;
            }
            return true;
        }

        if (!targetSrf.ClosestPoint(cornerCurve.PointAtStart, out _, out double vStart) ||
            !targetSrf.ClosestPoint(cornerCurve.PointAtEnd, out _, out double vEnd))
        {
            return false;
        }

        bool reverse = vStart > vEnd;
        double vLow = Math.Min(vStart, vEnd);
        double vHigh = Math.Max(vStart, vEnd);
        double vTol = vSpan * 0.08;
        if (vLow > origVDom.Min + vTol || vHigh < origVDom.Max - vTol)
            return false;

        double uTol = Math.Max(extUDom.Length * 0.02, 1e-3);
        Interval cDom = cornerCurve.Domain;

        for (int j = 0; j < nv; j++)
        {
            double w = (double)j / (nv - 1);
            double frac = reverse ? 1.0 - w : w;
            if (!cornerCurve.NormalizedLengthParameter(frac, out double t))
                t = cDom.ParameterAt(frac);

            Point3d pt = cornerCurve.PointAt(t);
            if (!targetSrf.ClosestPoint(pt, out double u, out double v))
                return false;

            if (u < extUDom.Min - uTol || u > extUDom.Max + uTol)
                return false;

            uOut[j] = Math.Clamp(u, extUDom.Min, extUDom.Max);
            vOut[j] = Math.Clamp(v, origVDom.Min, origVDom.Max);
        }

        return true;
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
