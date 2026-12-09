using System;
using System.Collections.Generic;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.ApplicationSettings;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Builds and evaluates parametric ShortPath geodesic Curve-on-Surface (COS) boundaries
/// stored as (SupportObjectId, SupportFaceIndex, StartUV, EndUV), plus screen-accurate
/// on-surface ray projection with boundary Osnap snapping for interactive endpoint dragging.
/// </summary>
public static class ShortPathCosResolver
{
    public const double MaxMidAlongOffset = 0.22;

    public static double Clamp01(double value) => System.Math.Clamp(value, 0.0, 1.0);

    public static bool TryComputeNormalizedChordFrame(
        Point2d startNorm,
        Point2d endNorm,
        out Vector2d alongDir,
        out Vector2d acrossDir,
        out double chordLen)
    {
        Vector2d d = endNorm - startNorm;
        chordLen = d.Length;
        if (!double.IsFinite(chordLen) || chordLen <= 1e-8)
        {
            alongDir = Vector2d.Unset;
            acrossDir = Vector2d.Unset;
            return false;
        }

        alongDir = new Vector2d(d.X / chordLen, d.Y / chordLen);
        acrossDir = new Vector2d(-alongDir.Y, alongDir.X);
        return true;
    }

    public static bool TryComputeRelativeMidOffset(
        Point2d startNorm,
        Point2d endNorm,
        Point2d baseMidNorm,
        Point2d targetMidNorm,
        out double midAlong,
        out double midAcross)
    {
        midAlong = 0.0;
        midAcross = 0.0;

        if (!TryComputeNormalizedChordFrame(startNorm, endNorm, out Vector2d alongDir, out Vector2d acrossDir, out double chordLen))
            return false;

        Vector2d delta = targetMidNorm - baseMidNorm;
        midAlong = System.Math.Clamp(Vector2d.Multiply(delta, alongDir) / chordLen, -MaxMidAlongOffset, MaxMidAlongOffset);
        midAcross = Vector2d.Multiply(delta, acrossDir) / chordLen;
        return double.IsFinite(midAlong) && double.IsFinite(midAcross);
    }

    public static Point2d ToNormalizedUv(Surface srf, double u, double v)
    {
        Interval uDom = srf.Domain(0);
        Interval vDom = srf.Domain(1);
        double nu = uDom.Length > 1e-12 ? Clamp01(uDom.NormalizedParameterAt(u)) : 0.5;
        double nv = vDom.Length > 1e-12 ? Clamp01(vDom.NormalizedParameterAt(v)) : 0.5;
        return new Point2d(nu, nv);
    }

    public static Point2d FromNormalizedUv(Surface srf, double normU, double normV)
    {
        Interval uDom = srf.Domain(0);
        Interval vDom = srf.Domain(1);
        double u = uDom.ParameterAt(Clamp01(normU));
        double v = vDom.ParameterAt(Clamp01(normV));
        return new Point2d(u, v);
    }

    /// <summary>
    /// Computes the geodesic Curve-on-Surface between two domain-space (u, v) points on face,
    /// guaranteed to start near startUv and end near endUv.
    /// </summary>
    public static Curve? TryBuildShortPathCurveOnFace(
        BrepFace face,
        Point2d startUv,
        Point2d endUv,
        double tolerance)
    {
        Surface? srf = face.UnderlyingSurface();
        if (srf is null)
            return null;

        Interval uDom = srf.Domain(0);
        Interval vDom = srf.Domain(1);
        Point2d sUv = new(System.Math.Clamp(startUv.X, uDom.T0, uDom.T1), System.Math.Clamp(startUv.Y, vDom.T0, vDom.T1));
        Point2d eUv = new(System.Math.Clamp(endUv.X, uDom.T0, uDom.T1), System.Math.Clamp(endUv.Y, vDom.T0, vDom.T1));

        Point3d pStart = srf.PointAt(sUv.X, sUv.Y);
        Point3d pEnd = srf.PointAt(eUv.X, eUv.Y);
        if (!pStart.IsValid || !pEnd.IsValid)
            return null;

        double tol = System.Math.Clamp(tolerance, 1e-4, 0.05);
        if (pStart.DistanceTo(pEnd) <= System.Math.Max(tol * 2.0, 1e-4))
            return null;

        Curve? crv = null;
        try
        {
            crv = srf.ShortPath(sUv, eUv, tol);
            if (crv is not null && (!crv.IsValid || crv.GetLength() <= tol))
            {
                crv.Dispose();
                crv = null;
            }
        }
        catch
        {
            crv?.Dispose();
            crv = null;
        }

        // Fallback 1: 2D UV line pushed onto face.
        if (crv is null)
        {
            try
            {
                using var uvLine = new LineCurve(sUv, eUv);
                Curve? pushed = face.Pushup(uvLine, tol);
                if (pushed is not null && pushed.IsValid && pushed.GetLength() > tol)
                    crv = pushed;
                else
                    pushed?.Dispose();
            }
            catch
            {
                crv = null;
            }
        }

        // Fallback 2: 3D chord pulled onto BrepFace.
        if (crv is null)
        {
            try
            {
                using var chord = new LineCurve(pStart, pEnd);
                Curve[]? pulled = Curve.PullToBrepFace(chord, face, tol);
                if (pulled is { Length: > 0 })
                {
                    Curve? best = null;
                    double bestLen = tol;
                    for (int i = 0; i < pulled.Length; i++)
                    {
                        var piece = pulled[i];
                        if (piece is not null && piece.IsValid)
                        {
                            double len = piece.GetLength();
                            if (len > bestLen)
                            {
                                best?.Dispose();
                                best = piece;
                                bestLen = len;
                            }
                            else
                            {
                                piece.Dispose();
                            }
                        }
                        else
                        {
                            piece?.Dispose();
                        }
                    }
                    crv = best;
                }
            }
            catch
            {
                crv = null;
            }
        }

        if (crv is null)
            return null;

        // Guarantee Start -> End matches sUv -> eUv.
        double startToStart = crv.PointAtStart.DistanceTo(pStart) + crv.PointAtEnd.DistanceTo(pEnd);
        double endToStart = crv.PointAtEnd.DistanceTo(pStart) + crv.PointAtStart.DistanceTo(pEnd);
        if (endToStart + 1e-9 < startToStart)
            crv.Reverse();

        return crv;
    }

    /// <summary>
    /// Builds a C2 smooth COS curve anchored at startNorm/endNorm by applying a parabolic
    /// bow deformation w(t) = 4t(1-t) on top of the true geodesic curve, scaled relative to the
    /// normalized chord frame so endpoint drags follow cleanly without kinks or jumps.
    /// </summary>
    public static Curve? TryBuildBowedShortPathCurveOnFace(
        BrepFace face,
        Point2d startNorm,
        Point2d endNorm,
        double midAlong,
        double midAcross,
        double tolerance,
        out Point2d resolvedMidNorm,
        out Point3d baseGeodesicMidPoint,
        out Point2d baseGeodesicMidNorm)
    {
        resolvedMidNorm = Point2d.Unset;
        baseGeodesicMidPoint = Point3d.Unset;
        baseGeodesicMidNorm = Point2d.Unset;

        Surface? srf = face.UnderlyingSurface();
        if (srf is null)
            return null;

        Point2d cleanStart = new(Clamp01(startNorm.X), Clamp01(startNorm.Y));
        Point2d cleanEnd = new(Clamp01(endNorm.X), Clamp01(endNorm.Y));
        Point2d sUv = FromNormalizedUv(srf, cleanStart.X, cleanStart.Y);
        Point2d eUv = FromNormalizedUv(srf, cleanEnd.X, cleanEnd.Y);

        Curve? baseCrv = TryBuildShortPathCurveOnFace(face, sUv, eUv, tolerance);
        if (baseCrv is null)
            return null;

        double tBaseMid = baseCrv.NormalizedLengthParameter(0.5, out double tLenMid) ? tLenMid : baseCrv.Domain.Mid;
        baseGeodesicMidPoint = baseCrv.PointAt(tBaseMid);
        if (!baseGeodesicMidPoint.IsValid || !srf.ClosestPoint(baseGeodesicMidPoint, out double bmu, out double bmv))
        {
            baseGeodesicMidNorm = new Point2d(0.5 * (cleanStart.X + cleanEnd.X), 0.5 * (cleanStart.Y + cleanEnd.Y));
            Point2d midUvFallback = FromNormalizedUv(srf, baseGeodesicMidNorm.X, baseGeodesicMidNorm.Y);
            baseGeodesicMidPoint = srf.PointAt(midUvFallback.X, midUvFallback.Y);
        }
        else
        {
            baseGeodesicMidNorm = ToNormalizedUv(srf, bmu, bmv);
        }

        bool hasBow = double.IsFinite(midAlong) && double.IsFinite(midAcross) &&
            (System.Math.Abs(midAlong) > 1e-6 || System.Math.Abs(midAcross) > 1e-6);

        if (!hasBow || !TryComputeNormalizedChordFrame(cleanStart, cleanEnd, out Vector2d alongDir, out Vector2d acrossDir, out double chordLen))
        {
            resolvedMidNorm = baseGeodesicMidNorm;
            return baseCrv;
        }

        double clampedAlong = System.Math.Clamp(midAlong, -MaxMidAlongOffset, MaxMidAlongOffset);
        Vector2d deltaNorm = (alongDir * (clampedAlong * chordLen)) + (acrossDir * (midAcross * chordLen));
        resolvedMidNorm = new Point2d(
            Clamp01(baseGeodesicMidNorm.X + deltaNorm.X),
            Clamp01(baseGeodesicMidNorm.Y + deltaNorm.Y));

        const int sampleCount = 21;
        var domainUvPts = new Point2d[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double t = (double)k / (sampleCount - 1);
            Point2d baseNormK;
            if (k == 0)
            {
                baseNormK = cleanStart;
            }
            else if (k == sampleCount - 1)
            {
                baseNormK = cleanEnd;
            }
            else
            {
                double tCurve = baseCrv.NormalizedLengthParameter(t, out double tPar) ? tPar : baseCrv.Domain.ParameterAt(t);
                Point3d ptK = baseCrv.PointAt(tCurve);
                if (ptK.IsValid && srf.ClosestPoint(ptK, out double uk, out double vk))
                    baseNormK = ToNormalizedUv(srf, uk, vk);
                else
                    baseNormK = new Point2d(cleanStart.X + (cleanEnd.X - cleanStart.X) * t, cleanStart.Y + (cleanEnd.Y - cleanStart.Y) * t);
            }

            double w = 4.0 * t * (1.0 - t);
            double nu = Clamp01(baseNormK.X + w * deltaNorm.X);
            double nv = Clamp01(baseNormK.Y + w * deltaNorm.Y);
            domainUvPts[k] = FromNormalizedUv(srf, nu, nv);
        }

        double tol = System.Math.Clamp(tolerance, 1e-4, 0.05);
        Curve? bowed = CreateOrientedCurveOnSurfaceFromUv(face, srf, domainUvPts, sUv, eUv, tol);
        if (bowed is null)
        {
            resolvedMidNorm = baseGeodesicMidNorm;
            return baseCrv;
        }

        baseCrv.Dispose();
        return bowed;
    }

    private static Curve? CreateOrientedCurveOnSurfaceFromUv(
        BrepFace face,
        Surface srf,
        Point2d[] domainUvPts,
        Point2d startUv,
        Point2d endUv,
        double tolerance)
    {
        double tol = System.Math.Clamp(tolerance, 1e-4, 0.05);
        Curve? crv = null;
        try
        {
            crv = srf.InterpolatedCurveOnSurfaceUV(domainUvPts, tol, closed: false, closedSurfaceHandling: 0);
            if (crv is not null && (!crv.IsValid || crv.GetLength() <= tol))
            {
                crv.Dispose();
                crv = null;
            }
        }
        catch
        {
            crv?.Dispose();
            crv = null;
        }

        if (crv is null)
        {
            try
            {
                var uv3dPts = new Point3d[domainUvPts.Length];
                for (int k = 0; k < domainUvPts.Length; k++)
                    uv3dPts[k] = new Point3d(domainUvPts[k].X, domainUvPts[k].Y, 0.0);
                using Curve? uvCrv = Curve.CreateInterpolatedCurve(uv3dPts, 3);
                if (uvCrv is not null)
                {
                    Curve? pushed = face.Pushup(uvCrv, tol);
                    if (pushed is not null && pushed.IsValid && pushed.GetLength() > tol)
                        crv = pushed;
                    else
                        pushed?.Dispose();
                }
            }
            catch
            {
                crv = null;
            }
        }

        if (crv is null)
            return null;

        Point3d pStart = srf.PointAt(startUv.X, startUv.Y);
        Point3d pEnd = srf.PointAt(endUv.X, endUv.Y);
        double startToStart = crv.PointAtStart.DistanceTo(pStart) + crv.PointAtEnd.DistanceTo(pEnd);
        double endToStart = crv.PointAtEnd.DistanceTo(pStart) + crv.PointAtStart.DistanceTo(pEnd);
        if (endToStart + 1e-9 < startToStart)
            crv.Reverse();

        return crv;
    }

    /// <summary>
    /// Warps an open regular Curve-on-Surface on its support face by preserving its metric UV shape under
    /// endpoint similarity transform + optional parabolic mid-bow deformation, returning null if unsupported (e.g. closed).
    /// </summary>
    public static Curve? TryBuildWarpedRegularCosCurveOnFace(
        Curve origCurve,
        BrepFace face,
        Point2d? targetStartNorm,
        Point2d? targetEndNorm,
        double midAlong,
        double midAcross,
        double tolerance,
        out Point2d resolvedStartNorm,
        out Point2d resolvedEndNorm,
        out Point2d resolvedMidNorm,
        out Point3d baseWarpedMidPoint,
        out Point2d baseWarpedMidNorm)
    {
        resolvedStartNorm = Point2d.Unset;
        resolvedEndNorm = Point2d.Unset;
        resolvedMidNorm = Point2d.Unset;
        baseWarpedMidPoint = Point3d.Unset;
        baseWarpedMidNorm = Point2d.Unset;

        if (origCurve is null || !origCurve.IsValid || origCurve.IsClosed)
            return null;

        Surface? srf = face.UnderlyingSurface();
        if (srf is null)
            return null;

        Point3d origStartPt = origCurve.PointAtStart;
        Point3d origEndPt = origCurve.PointAtEnd;
        if (!origStartPt.IsValid || !origEndPt.IsValid ||
            !srf.ClosestPoint(origStartPt, out double osu, out double osv) ||
            !srf.ClosestPoint(origEndPt, out double oeu, out double oev))
        {
            return null;
        }

        Point2d origStartNorm = ToNormalizedUv(srf, osu, osv);
        Point2d origEndNorm = ToNormalizedUv(srf, oeu, oev);
        resolvedStartNorm = targetStartNorm.HasValue
            ? new Point2d(Clamp01(targetStartNorm.Value.X), Clamp01(targetStartNorm.Value.Y))
            : origStartNorm;
        resolvedEndNorm = targetEndNorm.HasValue
            ? new Point2d(Clamp01(targetEndNorm.Value.X), Clamp01(targetEndNorm.Value.Y))
            : origEndNorm;

        bool hasEndpointWarp = targetStartNorm.HasValue || targetEndNorm.HasValue;
        bool hasBow = double.IsFinite(midAlong) && double.IsFinite(midAcross) &&
            (System.Math.Abs(midAlong) > 1e-6 || System.Math.Abs(midAcross) > 1e-6);

        if (!hasEndpointWarp && !hasBow)
        {
            double tMidOrig = origCurve.NormalizedLengthParameter(0.5, out double tLenOrig)
                ? tLenOrig
                : origCurve.Domain.Mid;
            Point3d midOrig = origCurve.PointAt(tMidOrig);
            if (midOrig.IsValid && srf.ClosestPoint(midOrig, out double omu, out double omv))
            {
                baseWarpedMidPoint = midOrig;
                baseWarpedMidNorm = ToNormalizedUv(srf, omu, omv);
                resolvedMidNorm = baseWarpedMidNorm;
            }
            return origCurve.DuplicateCurve();
        }

        double scaleU = 1.0;
        double scaleV = 1.0;
        if (srf.GetSurfaceSize(out double widthU, out double heightV))
        {
            if (double.IsFinite(widthU) && widthU > 1e-4) scaleU = widthU;
            if (double.IsFinite(heightV) && heightV > 1e-4) scaleV = heightV;
        }

        Point2d s0 = new(origStartNorm.X * scaleU, origStartNorm.Y * scaleV);
        Point2d e0 = new(origEndNorm.X * scaleU, origEndNorm.Y * scaleV);
        Vector2d d0 = e0 - s0;
        double len0 = d0.Length;

        Point2d s1 = new(resolvedStartNorm.X * scaleU, resolvedStartNorm.Y * scaleV);
        Point2d e1 = new(resolvedEndNorm.X * scaleU, resolvedEndNorm.Y * scaleV);
        Vector2d d1 = e1 - s1;
        double len1 = d1.Length;
        if (!double.IsFinite(len0) || len0 <= 1e-8 || !double.IsFinite(len1) || len1 <= 1e-8)
            return null;

        Vector2d a0 = new(d0.X / len0, d0.Y / len0);
        Vector2d b0 = new(-a0.Y, a0.X);
        Vector2d a1 = new(d1.X / len1, d1.Y / len1);
        Vector2d b1 = new(-a1.Y, a1.X);

        const int sampleCount = 41;
        var baseNorms = new Point2d[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            if (k == 0)
            {
                baseNorms[k] = resolvedStartNorm;
                continue;
            }
            if (k == sampleCount - 1)
            {
                baseNorms[k] = resolvedEndNorm;
                continue;
            }

            if (!hasEndpointWarp)
            {
                double frac = (double)k / (sampleCount - 1);
                double tCurve = origCurve.NormalizedLengthParameter(frac, out double tPar)
                    ? tPar
                    : origCurve.Domain.ParameterAt(frac);
                Point3d ptK = origCurve.PointAt(tCurve);
                baseNorms[k] = ptK.IsValid && srf.ClosestPoint(ptK, out double uk, out double vk)
                    ? ToNormalizedUv(srf, uk, vk)
                    : new Point2d(
                        origStartNorm.X + (origEndNorm.X - origStartNorm.X) * frac,
                        origStartNorm.Y + (origEndNorm.Y - origStartNorm.Y) * frac);
            }
            else
            {
                double frac = (double)k / (sampleCount - 1);
                double tCurve = origCurve.NormalizedLengthParameter(frac, out double tPar)
                    ? tPar
                    : origCurve.Domain.ParameterAt(frac);
                Point3d ptK = origCurve.PointAt(tCurve);
                Point2d normK = ptK.IsValid && srf.ClosestPoint(ptK, out double uk, out double vk)
                    ? ToNormalizedUv(srf, uk, vk)
                    : new Point2d(
                        origStartNorm.X + (origEndNorm.X - origStartNorm.X) * frac,
                        origStartNorm.Y + (origEndNorm.Y - origStartNorm.Y) * frac);

                Vector2d delta0 = new(normK.X * scaleU - s0.X, normK.Y * scaleV - s0.Y);
                double alpha = Vector2d.Multiply(delta0, a0) / len0;
                double beta = Vector2d.Multiply(delta0, b0) / len0;

                double tx = s1.X + (a1.X * alpha + b1.X * beta) * len1;
                double ty = s1.Y + (a1.Y * alpha + b1.Y * beta) * len1;
                baseNorms[k] = new Point2d(Clamp01(tx / scaleU), Clamp01(ty / scaleV));
            }
        }

        baseWarpedMidNorm = baseNorms[sampleCount / 2];
        Point2d baseMidDom = FromNormalizedUv(srf, baseWarpedMidNorm.X, baseWarpedMidNorm.Y);
        baseWarpedMidPoint = srf.PointAt(baseMidDom.X, baseMidDom.Y);

        Vector2d bowDeltaNorm = Vector2d.Zero;
        if (hasBow && TryComputeNormalizedChordFrame(resolvedStartNorm, resolvedEndNorm, out Vector2d alongDir, out Vector2d acrossDir, out double chordLen))
        {
            double clampedAlong = System.Math.Clamp(midAlong, -MaxMidAlongOffset, MaxMidAlongOffset);
            bowDeltaNorm = (alongDir * (clampedAlong * chordLen)) + (acrossDir * (midAcross * chordLen));
            resolvedMidNorm = new Point2d(
                Clamp01(baseWarpedMidNorm.X + bowDeltaNorm.X),
                Clamp01(baseWarpedMidNorm.Y + bowDeltaNorm.Y));
        }
        else
        {
            resolvedMidNorm = baseWarpedMidNorm;
        }

        var domainUvPts = new Point2d[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double t = (double)k / (sampleCount - 1);
            double w = 4.0 * t * (1.0 - t);
            double nu = Clamp01(baseNorms[k].X + w * bowDeltaNorm.X);
            double nv = Clamp01(baseNorms[k].Y + w * bowDeltaNorm.Y);
            domainUvPts[k] = FromNormalizedUv(srf, nu, nv);
        }

        Point2d startUv = FromNormalizedUv(srf, resolvedStartNorm.X, resolvedStartNorm.Y);
        Point2d endUv = FromNormalizedUv(srf, resolvedEndNorm.X, resolvedEndNorm.Y);
        return CreateOrientedCurveOnSurfaceFromUv(face, srf, domainUvPts, startUv, endUv, tolerance);
    }

    public static bool IsOpenDraggableCos(RhinoDoc doc, BoundarySegmentRef seg)
    {
        if (seg.IsShortPathCos)
            return true;
        if (!seg.IsRegularCos)
            return false;

        var obj = doc.Objects.FindId(seg.ObjectId);
        return obj?.Geometry is Curve c && c.IsValid && !c.IsClosed;
    }

    public static Curve? TryBuildDraggableCosCurve(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides,
        out Brep? resolvedBrep,
        out bool ownsBrep,
        out int safeFaceIndex)
    {
        if (seg.IsShortPathCos)
        {
            return TryBuildShortPathCurve(doc, seg, out resolvedBrep, out ownsBrep, out safeFaceIndex, parentBrepOverrides);
        }

        resolvedBrep = null;
        ownsBrep = false;
        safeFaceIndex = -1;

        if (!seg.IsRegularCos)
            return null;

        var curveObj = doc.Objects.FindId(seg.ObjectId);
        if (curveObj?.Geometry is not Curve origCurve || !origCurve.IsValid)
            return null;

        Guid supportId = seg.SupportObjectId;
        if (!RhinoEdgeSampler.TryResolveSupportBrep(doc, supportId, parentBrepOverrides, out Brep? brep, out bool owns) ||
            brep is null ||
            brep.Faces.Count == 0)
        {
            return null;
        }

        safeFaceIndex = System.Math.Clamp(seg.SupportFaceIndex, 0, brep.Faces.Count - 1);
        BrepFace face = brep.Faces[safeFaceIndex];

        if (!seg.HasCosWarp)
        {
            Curve? dup = origCurve.DuplicateCurve();
            if (dup is null)
            {
                if (owns) brep.Dispose();
                return null;
            }
            resolvedBrep = brep;
            ownsBrep = owns;
            return dup;
        }

        Point2d? targetStart = seg.HasCosWarpEndpoints ? new Point2d(seg.ShortPathStartU, seg.ShortPathStartV) : null;
        Point2d? targetEnd = seg.HasCosWarpEndpoints ? new Point2d(seg.ShortPathEndU, seg.ShortPathEndV) : null;
        double tol = System.Math.Max(doc.ModelAbsoluteTolerance * 0.5, 1e-4);

        Curve? warped = TryBuildWarpedRegularCosCurveOnFace(
            origCurve, face, targetStart, targetEnd,
            seg.HasCosWarpMid ? seg.ShortPathMidAlong : 0.0,
            seg.HasCosWarpMid ? seg.ShortPathMidAcross : 0.0,
            tol,
            out _, out _, out _, out _, out _);

        if (warped is null)
        {
            if (owns) brep.Dispose();
            return null;
        }

        resolvedBrep = brep;
        ownsBrep = owns;
        return warped;
    }

    public static bool TryEvaluateDraggableCosAnchors(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides,
        out Point3d startPt,
        out Point3d endPt,
        out Point3d midPt,
        out Point3d baseMidPt,
        out Point2d baseMidNorm,
        out Point2d startNorm,
        out Point2d endNorm)
    {
        startPt = Point3d.Unset;
        endPt = Point3d.Unset;
        midPt = Point3d.Unset;
        baseMidPt = Point3d.Unset;
        baseMidNorm = Point2d.Unset;
        startNorm = Point2d.Unset;
        endNorm = Point2d.Unset;

        if (seg.IsShortPathCos)
        {
            startNorm = new Point2d(Clamp01(seg.ShortPathStartU), Clamp01(seg.ShortPathStartV));
            endNorm = new Point2d(Clamp01(seg.ShortPathEndU), Clamp01(seg.ShortPathEndV));
            return TryEvaluateEndpoint3d(doc, seg, isEnd: false, out startPt, parentBrepOverrides) &&
                   TryEvaluateEndpoint3d(doc, seg, isEnd: true, out endPt, parentBrepOverrides) &&
                   TryEvaluateMidpoint3d(doc, seg, out midPt, out baseMidPt, out baseMidNorm, parentBrepOverrides);
        }

        if (!seg.IsRegularCos)
            return false;

        var curveObj = doc.Objects.FindId(seg.ObjectId);
        if (curveObj?.Geometry is not Curve origCurve || !origCurve.IsValid || origCurve.IsClosed)
            return false;

        if (!RhinoEdgeSampler.TryResolveSupportBrep(doc, seg.SupportObjectId, parentBrepOverrides, out Brep? brep, out bool owns) ||
            brep is null ||
            brep.Faces.Count == 0)
        {
            return false;
        }

        try
        {
            int fIdx = System.Math.Clamp(seg.SupportFaceIndex, 0, brep.Faces.Count - 1);
            BrepFace face = brep.Faces[fIdx];
            Surface srf = face.UnderlyingSurface();
            double tol = System.Math.Max(doc.ModelAbsoluteTolerance * 0.5, 1e-4);

            Point2d? targetStart = seg.HasCosWarpEndpoints ? new Point2d(seg.ShortPathStartU, seg.ShortPathStartV) : null;
            Point2d? targetEnd = seg.HasCosWarpEndpoints ? new Point2d(seg.ShortPathEndU, seg.ShortPathEndV) : null;
            double midAlong = seg.HasCosWarpMid ? seg.ShortPathMidAlong : 0.0;
            double midAcross = seg.HasCosWarpMid ? seg.ShortPathMidAcross : 0.0;

            using Curve? crv = TryBuildWarpedRegularCosCurveOnFace(
                origCurve, face, targetStart, targetEnd, midAlong, midAcross, tol,
                out startNorm, out endNorm, out Point2d resolvedMidNorm,
                out baseMidPt, out baseMidNorm);

            if (crv is null)
                return false;

            if (!seg.HasCosWarp)
            {
                startPt = origCurve.PointAtStart;
                endPt = origCurve.PointAtEnd;
                midPt = baseMidPt.IsValid ? baseMidPt : origCurve.PointAt(origCurve.Domain.Mid);
            }
            else
            {
                Point2d sUv = FromNormalizedUv(srf, startNorm.X, startNorm.Y);
                Point2d eUv = FromNormalizedUv(srf, endNorm.X, endNorm.Y);
                startPt = srf.PointAt(sUv.X, sUv.Y);
                endPt = srf.PointAt(eUv.X, eUv.Y);
                if (resolvedMidNorm.IsValid)
                {
                    Point2d mUv = FromNormalizedUv(srf, resolvedMidNorm.X, resolvedMidNorm.Y);
                    midPt = srf.PointAt(mUv.X, mUv.Y);
                }
                if (!midPt.IsValid)
                {
                    double tMid = crv.NormalizedLengthParameter(0.5, out double tl) ? tl : crv.Domain.Mid;
                    midPt = crv.PointAt(tMid);
                }
            }

            return startPt.IsValid && endPt.IsValid && midPt.IsValid;
        }
        finally
        {
            if (owns)
                brep.Dispose();
        }
    }

    public static Curve? TryBuildShortPathCurve(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        out Brep? resolvedBrep,
        out bool ownsBrep,
        out int safeFaceIndex,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        resolvedBrep = null;
        ownsBrep = false;
        safeFaceIndex = -1;

        if (!seg.IsShortPathCos)
            return null;

        Guid supportId = seg.SupportObjectId != Guid.Empty ? seg.SupportObjectId : seg.ObjectId;
        if (!RhinoEdgeSampler.TryResolveSupportBrep(doc, supportId, parentBrepOverrides, out Brep? brep, out bool owns) || brep is null || brep.Faces.Count == 0)
            return null;

        safeFaceIndex = System.Math.Clamp(seg.SupportFaceIndex, 0, brep.Faces.Count - 1);
        BrepFace face = brep.Faces[safeFaceIndex];
        double tol = System.Math.Max(doc.ModelAbsoluteTolerance * 0.5, 1e-4);
        Curve? crv = TryBuildBowedShortPathCurveOnFace(
            face,
            new Point2d(seg.ShortPathStartU, seg.ShortPathStartV),
            new Point2d(seg.ShortPathEndU, seg.ShortPathEndV),
            seg.ShortPathMidAlong,
            seg.ShortPathMidAcross,
            tol,
            out _,
            out _,
            out _);

        if (crv is null)
        {
            if (owns) brep.Dispose();
            return null;
        }

        resolvedBrep = brep;
        ownsBrep = owns;
        return crv;
    }

    public static Curve? TryBuildShortPathCurve(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        Curve? crv = TryBuildShortPathCurve(doc, seg, out Brep? brep, out bool ownsBrep, out _, parentBrepOverrides);
        if (ownsBrep)
            brep?.Dispose();
        return crv;
    }

    public static bool TryEvaluateMidpoint3d(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        out Point3d midPoint,
        out Point3d baseGeodesicMidPoint,
        out Point2d baseGeodesicMidNorm,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        midPoint = Point3d.Unset;
        baseGeodesicMidPoint = Point3d.Unset;
        baseGeodesicMidNorm = Point2d.Unset;

        if (!seg.IsShortPathCos)
            return false;

        Guid supportId = seg.SupportObjectId != Guid.Empty ? seg.SupportObjectId : seg.ObjectId;
        if (!RhinoEdgeSampler.TryResolveSupportBrep(doc, supportId, parentBrepOverrides, out Brep? brep, out bool owns) || brep is null || brep.Faces.Count == 0)
            return false;

        try
        {
            int fIdx = System.Math.Clamp(seg.SupportFaceIndex, 0, brep.Faces.Count - 1);
            BrepFace face = brep.Faces[fIdx];
            Surface srf = face.UnderlyingSurface();
            double tol = System.Math.Max(doc.ModelAbsoluteTolerance * 0.5, 1e-4);

            using Curve? crv = TryBuildBowedShortPathCurveOnFace(
                face,
                new Point2d(seg.ShortPathStartU, seg.ShortPathStartV),
                new Point2d(seg.ShortPathEndU, seg.ShortPathEndV),
                seg.ShortPathMidAlong,
                seg.ShortPathMidAcross,
                tol,
                out Point2d resolvedMidNorm,
                out baseGeodesicMidPoint,
                out baseGeodesicMidNorm);

            if (crv is null)
                return false;

            if (resolvedMidNorm.IsValid)
            {
                Point2d domUv = FromNormalizedUv(srf, resolvedMidNorm.X, resolvedMidNorm.Y);
                midPoint = srf.PointAt(domUv.X, domUv.Y);
            }
            if (!midPoint.IsValid)
            {
                double tMid = crv.NormalizedLengthParameter(0.5, out double tl) ? tl : crv.Domain.Mid;
                midPoint = crv.PointAt(tMid);
            }
            return midPoint.IsValid;
        }
        finally
        {
            if (owns)
                brep.Dispose();
        }
    }

    public static bool TryEvaluateEndpoint3d(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        bool isEnd,
        out Point3d point,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        point = Point3d.Unset;
        if (!seg.IsShortPathCos)
            return false;

        Guid supportId = seg.SupportObjectId != Guid.Empty ? seg.SupportObjectId : seg.ObjectId;
        if (!RhinoEdgeSampler.TryResolveSupportBrep(doc, supportId, parentBrepOverrides, out Brep? brep, out bool owns) || brep is null || brep.Faces.Count == 0)
            return false;

        try
        {
            int fIdx = System.Math.Clamp(seg.SupportFaceIndex, 0, brep.Faces.Count - 1);
            Surface srf = brep.Faces[fIdx].UnderlyingSurface();
            Point2d uv = FromNormalizedUv(
                srf,
                isEnd ? seg.ShortPathEndU : seg.ShortPathStartU,
                isEnd ? seg.ShortPathEndV : seg.ShortPathStartV);
            point = srf.PointAt(uv.X, uv.Y);
            return point.IsValid;
        }
        finally
        {
            if (owns)
                brep.Dispose();
        }
    }
}

/// <summary>
/// Reusable per-drag surface context holding a resolved BrepFace and pre-extracted boundary curves/points
/// for fast, zero-allocation ray-to-surface sliding and boundary Osnap snapping.
/// </summary>
public sealed class ShortPathDragSurfaceContext : IDisposable
{
    private readonly Brep _brep;
    private readonly bool _ownsBrep;
    private readonly BrepFace _face;
    private readonly Surface _surface;
    private readonly double _tolerance;
    private readonly BoundingBox _faceBbox;
    private readonly List<Curve> _boundaryEdges = new();
    private readonly List<(Point3d Point, OsnapModes Mode, string Label)> _boundaryPoints = new();
    private Point3d _lastHitPoint = Point3d.Unset;

    private ShortPathDragSurfaceContext(
        Brep brep,
        bool ownsBrep,
        int faceIndex,
        double tolerance,
        Point3d initialPoint)
    {
        _brep = brep;
        _ownsBrep = ownsBrep;
        _face = brep.Faces[faceIndex];
        _surface = _face.UnderlyingSurface();
        _tolerance = System.Math.Max(tolerance, 1e-4);
        _faceBbox = _face.GetBoundingBox(false);
        _lastHitPoint = initialPoint;

        var seenVerts = new HashSet<int>();
        foreach (var loop in _face.Loops)
        {
            foreach (var trim in loop.Trims)
            {
                if (trim.TrimType == BrepTrimType.Seam)
                    continue;
                BrepEdge? edge = trim.Edge;
                if (edge is null)
                    continue;

                Curve? dup = edge.DuplicateCurve();
                if (dup is not null && dup.IsValid)
                {
                    _boundaryEdges.Add(dup);
                    if (edge.StartVertex is { } sv && seenVerts.Add(sv.VertexIndex))
                        _boundaryPoints.Add((sv.Location, OsnapModes.End, "End"));
                    if (edge.EndVertex is { } ev && seenVerts.Add(ev.VertexIndex))
                        _boundaryPoints.Add((ev.Location, OsnapModes.End, "End"));

                    if (dup.NormalizedLengthParameter(0.5, out double tMid))
                        _boundaryPoints.Add((dup.PointAt(tMid), OsnapModes.Midpoint, "Mid"));
                }
                else
                {
                    dup?.Dispose();
                }
            }
        }
    }

    public static ShortPathDragSurfaceContext? Create(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        Point3d initialPoint,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        Guid supportId = seg.SupportObjectId != Guid.Empty ? seg.SupportObjectId : seg.ObjectId;
        if (supportId == Guid.Empty)
            return null;

        if (!RhinoEdgeSampler.TryResolveSupportBrep(doc, supportId, parentBrepOverrides, out Brep? brep, out bool owns) || brep is null || brep.Faces.Count == 0)
            return null;

        int fIdx = System.Math.Clamp(seg.SupportFaceIndex, 0, brep.Faces.Count - 1);
        return new ShortPathDragSurfaceContext(brep, owns, fIdx, doc.ModelAbsoluteTolerance, initialPoint);
    }

    public bool TryProjectRayWithSnap(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Line mouseRay,
        out Point3d worldPt,
        out double normU,
        out double normV,
        out CurveOsnapHit? osnapHit)
    {
        worldPt = Point3d.Unset;
        normU = 0.0;
        normV = 0.0;
        osnapHit = null;

        bool osnapOn = ModelAidSettings.Osnap && !CurveDragOsnapHelper.IsAltKeyDown();
        OsnapModes activeModes = osnapOn ? ModelAidSettings.OsnapModes : OsnapModes.None;

        Point3d candidateWorld = Point3d.Unset;

        // 1. Check boundary End / Mid Osnap vertices first (14px radius).
        if (activeModes != OsnapModes.None && _boundaryPoints.Count > 0)
        {
            double bestPtDist = 14.0;
            int bestIdx = -1;
            for (int i = 0; i < _boundaryPoints.Count; i++)
            {
                var bp = _boundaryPoints[i];
                if ((activeModes & bp.Mode) == OsnapModes.None)
                    continue;
                Point2d c = viewport.WorldToClient(bp.Point);
                if (!c.IsValid) continue;
                double d = System.Math.Sqrt((c.X - screenX) * (c.X - screenX) + (c.Y - screenY) * (c.Y - screenY));
                if (d <= bestPtDist)
                {
                    bestPtDist = d;
                    bestIdx = i;
                }
            }

            if (bestIdx >= 0)
            {
                var bp = _boundaryPoints[bestIdx];
                candidateWorld = bp.Point;
                osnapHit = new CurveOsnapHit(bp.Mode, 0.0, bp.Point, bp.Label);
            }
        }

        // 2. Check boundary edge curves when Near / End / Intersection is enabled (12px screen radius).
        bool wantEdgeSnap = (activeModes & (OsnapModes.Near | OsnapModes.End | OsnapModes.Intersection)) != OsnapModes.None;
        if (!candidateWorld.IsValid && wantEdgeSnap && _boundaryEdges.Count > 0)
        {
            double bestEdgePx = 12.0;
            Point3d bestEdgePt = Point3d.Unset;
            for (int i = 0; i < _boundaryEdges.Count; i++)
            {
                if (TryHitEdgeInScreenSpace(viewport, screenX, screenY, _boundaryEdges[i], out Point3d edgePt, out double pxDist) &&
                    pxDist < bestEdgePx)
                {
                    bestEdgePx = pxDist;
                    bestEdgePt = edgePt;
                }
            }

            if (bestEdgePt.IsValid)
            {
                candidateWorld = bestEdgePt;
                osnapHit = new CurveOsnapHit(OsnapModes.Near, 0.0, bestEdgePt, "Edge");
            }
        }

        // 3. Free-on-surface intersection along mouseRay against the BrepFace.
        if (!candidateWorld.IsValid)
            TryIntersectMouseRayWithFace(mouseRay, out candidateWorld);

        if (!candidateWorld.IsValid)
            return false;

        // Convert to surface UV domain; clamp onto surface bounds cleanly.
        if (!_surface.ClosestPoint(candidateWorld, out double u, out double v))
            return false;

        Interval uDom = _surface.Domain(0);
        Interval vDom = _surface.Domain(1);
        u = System.Math.Clamp(u, uDom.T0, uDom.T1);
        v = System.Math.Clamp(v, vDom.T0, vDom.T1);

        // If cursor slid off a trimmed interior hole/outer trim during free-surface drag, snap to nearest active trim point on face.
        if (!osnapHit.HasValue && _face.IsPointOnFace(u, v) == PointFaceRelation.Exterior)
        {
            Point3d onSrf = _surface.PointAt(u, v);
            Point3d bestEdgePt = Point3d.Unset;
            double bestDist = double.MaxValue;
            for (int i = 0; i < _boundaryEdges.Count; i++)
            {
                Curve edge = _boundaryEdges[i];
                if (edge.ClosestPoint(onSrf, out double te))
                {
                    Point3d pe = edge.PointAt(te);
                    double d = pe.DistanceTo(onSrf);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        bestEdgePt = pe;
                    }
                }
            }

            if (bestEdgePt.IsValid && _surface.ClosestPoint(bestEdgePt, out double eu, out double ev))
            {
                u = System.Math.Clamp(eu, uDom.T0, uDom.T1);
                v = System.Math.Clamp(ev, vDom.T0, vDom.T1);
            }
        }

        Point2d norm = ShortPathCosResolver.ToNormalizedUv(_surface, u, v);
        normU = norm.X;
        normV = norm.Y;
        worldPt = _surface.PointAt(u, v);
        if (worldPt.IsValid)
            _lastHitPoint = worldPt;

        return worldPt.IsValid;
    }

    private bool TryIntersectMouseRayWithFace(Line mouseRay, out Point3d hitPoint)
    {
        hitPoint = Point3d.Unset;
        Vector3d dir = mouseRay.Direction;
        if (!dir.Unitize())
            return false;

        double diag = _faceBbox.IsValid ? System.Math.Max(_faceBbox.Diagonal.Length, 10.0) : 1000.0;
        Point3d center = _faceBbox.IsValid ? _faceBbox.Center : mouseRay.From;
        double along = Vector3d.Multiply(center - mouseRay.From, dir);
        double tMin = along - diag * 4.0;
        double tMax = along + diag * 4.0;

        using var rayCurve = new LineCurve(mouseRay.From + dir * tMin, mouseRay.From + dir * tMax);
        if (Intersection.CurveBrepFace(rayCurve, _face, _tolerance, out Curve[]? overlapCurves, out Point3d[]? pts))
        {
            if (overlapCurves is not null)
            {
                for (int i = 0; i < overlapCurves.Length; i++)
                    overlapCurves[i]?.Dispose();
            }

            if (pts is { Length: > 0 })
            {
                double bestRefDist = double.MaxValue;
                Point3d refPt = _lastHitPoint.IsValid ? _lastHitPoint : mouseRay.From;
                for (int i = 0; i < pts.Length; i++)
                {
                    double d = pts[i].DistanceTo(refPt);
                    if (d < bestRefDist)
                    {
                        bestRefDist = d;
                        hitPoint = pts[i];
                    }
                }
                if (hitPoint.IsValid)
                    return true;
            }
        }

        // Grazing fallback: project onto local tangent plane at last valid point and ClosestPoint onto underlying surface.
        Point3d fallbackRef = _lastHitPoint.IsValid ? _lastHitPoint : center;
        if (_surface.ClosestPoint(fallbackRef, out double u0, out double v0))
        {
            Vector3d normal = _surface.NormalAt(u0, v0);
            if (normal.Unitize())
            {
                Plane plane = new(fallbackRef, normal);
                if (Intersection.LinePlane(mouseRay, plane, out double lp) && double.IsFinite(lp))
                {
                    hitPoint = mouseRay.PointAt(lp);
                    return hitPoint.IsValid;
                }
            }
        }

        return false;
    }

    private static bool TryHitEdgeInScreenSpace(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Curve edge,
        out Point3d closestPt,
        out double pixelDist)
    {
        closestPt = Point3d.Unset;
        pixelDist = double.MaxValue;

        Interval dom = edge.Domain;
        if (!dom.IsValid)
            return false;

        const int samples = 32;
        double bestT = dom.T0;
        for (int i = 0; i <= samples; i++)
        {
            double t = dom.ParameterAt((double)i / samples);
            Point3d p = edge.PointAt(t);
            Point2d c = viewport.WorldToClient(p);
            if (!c.IsValid) continue;
            double d = System.Math.Sqrt((c.X - screenX) * (c.X - screenX) + (c.Y - screenY) * (c.Y - screenY));
            if (d < pixelDist)
            {
                pixelDist = d;
                bestT = t;
                closestPt = p;
            }
        }

        // Golden-section local refinement around bestT in screen space for pixel-accurate edge snap.
        double step = dom.Length / samples;
        double a = System.Math.Max(dom.T0, bestT - step);
        double b = System.Math.Min(dom.T1, bestT + step);
        for (int iter = 0; iter < 12; iter++)
        {
            double m1 = a + (b - a) * 0.38196601125;
            double m2 = b - (b - a) * 0.38196601125;

            Point2d c1 = viewport.WorldToClient(edge.PointAt(m1));
            Point2d c2 = viewport.WorldToClient(edge.PointAt(m2));
            double d1 = c1.IsValid ? System.Math.Sqrt((c1.X - screenX) * (c1.X - screenX) + (c1.Y - screenY) * (c1.Y - screenY)) : double.MaxValue;
            double d2 = c2.IsValid ? System.Math.Sqrt((c2.X - screenX) * (c2.X - screenX) + (c2.Y - screenY) * (c2.Y - screenY)) : double.MaxValue;

            if (d1 < d2)
            {
                b = m2;
                if (d1 < pixelDist)
                {
                    pixelDist = d1;
                    closestPt = edge.PointAt(m1);
                }
            }
            else
            {
                a = m1;
                if (d2 < pixelDist)
                {
                    pixelDist = d2;
                    closestPt = edge.PointAt(m2);
                }
            }
        }

        return closestPt.IsValid;
    }

    public void Dispose()
    {
        for (int i = 0; i < _boundaryEdges.Count; i++)
            _boundaryEdges[i].Dispose();
        _boundaryEdges.Clear();
        if (_ownsBrep)
            _brep.Dispose();
    }
}
