using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Evaluated 1D endpoint constraint and owned anchor curve copy for one side of a Freeform Curve Blend.
/// Callers must dispose this instance when done.
/// </summary>
public sealed class SampledCurveEndpoint : IDisposable
{
    public required CurveEndpointConstraint Constraint { get; init; }

    /// <summary>Owned 3D curve along which the blend point slides (for highlight and ray-projection dragging).</summary>
    public required Curve AnchorCurve { get; init; }

    /// <summary>Normalized anchor reference actually used for sampling.</summary>
    public required CurveAnchorRef ResolvedAnchor { get; init; }

    /// <summary>True when Alias Rebuild was applied to smooth the curve differential evaluation.</summary>
    public bool WasRebuilt { get; init; }

    public Point3d Point => RhinoEdgeSampler.ToPoint3d(Constraint.Position);
    public Vector3d CurveTangent => RhinoEdgeSampler.ToVector3d(Constraint.CurveTangent);
    public bool HasSurface => Constraint.HasSurface;

    public void Dispose()
    {
        AnchorCurve.Dispose();
    }
}

/// <summary>
/// Samples Rhino curve-like anchors (FreeCurve, NaturalSurfaceEdge, TrimmedEdgeOrCos, SurfaceIsoparm)
/// into pure-C# CurveEndpointConstraint instances with exact 3rd-order curve and surface differentials
/// (zero Rhino geometry closures).
/// </summary>
public static class RhinoCurveEndpointSampler
{
    private const int RebuildDegree = 5;
    private const int MinRebuildPoints = 12;
    private const int MaxInitialRebuildPoints = 32;
    private const int MaxRebuildPoints = 64;

    public static double ParameterToNormalizedFraction(Interval domain, double parameter)
    {
        double f = domain.NormalizedParameterAt(parameter);
        if (!double.IsFinite(f))
            return 0.5;
        return System.Math.Clamp(f, 0.0, 1.0);
    }

    public static double NormalizedFractionToParameter(Interval domain, double normalizedFraction)
    {
        double f = Clamp01(normalizedFraction);
        return domain.ParameterAt(f);
    }

    public static SampledCurveEndpoint SampleFromDoc(
        RhinoDoc doc,
        CurveAnchorRef anchor,
        bool rebuild = false,
        Point3d? oppositeHintPoint = null)
    {
        ArgumentNullException.ThrowIfNull(doc);

        var obj = doc.Objects.FindId(anchor.ObjectId)
            ?? throw new InvalidOperationException($"Referenced object {anchor.ObjectId} was not found in document.");

        double modelTol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
        return SampleFromGeometry(obj.Geometry, anchor, modelTol, rebuild, oppositeHintPoint);
    }

    public static SampledCurveEndpoint SampleFromGeometry(
        GeometryBase geometry,
        CurveAnchorRef anchor,
        double modelTolerance = 1e-3,
        bool rebuild = false,
        Point3d? oppositeHintPoint = null)
    {
        ArgumentNullException.ThrowIfNull(geometry);

        double tol = double.IsFinite(modelTolerance) && modelTolerance > 0.0 ? modelTolerance : 1e-3;
        var clampedAnchor = anchor with
        {
            IsoDirection = anchor.IsoDirection == 1 ? 1 : 0,
            IsoParam = Clamp01(anchor.IsoParam),
            CurveParamT = Clamp01(anchor.CurveParamT)
        };

        return clampedAnchor.Kind switch
        {
            CurveAnchorKind.FreeCurve => SampleFreeCurveEndpoint(geometry, clampedAnchor),
            CurveAnchorKind.NaturalSurfaceEdge or CurveAnchorKind.TrimmedEdgeOrCos =>
                SampleBrepEdgeEndpoint(geometry, clampedAnchor, tol, rebuild),
            CurveAnchorKind.SurfaceIsoparm =>
                SampleSurfaceIsoparmEndpoint(geometry, clampedAnchor, tol, rebuild, oppositeHintPoint),
            _ => throw new InvalidOperationException($"Unsupported curve anchor kind: {clampedAnchor.Kind}.")
        };
    }

    /// <summary>
    /// Extracts a newly owned 3D Curve for viewport highlighting, closest-point lock, or ray-projection dragging.
    /// Callers MUST dispose the returned Curve when this method returns true.
    /// </summary>
    public static bool TryResolveCurveForSampling(RhinoDoc doc, CurveAnchorRef anchor, out Curve? curve)
    {
        curve = null;
        if (doc is null || !anchor.IsValid)
            return false;

        var obj = doc.Objects.FindId(anchor.ObjectId);
        if (obj is null)
            return false;

        return TryResolveCurveFromGeometry(obj.Geometry, anchor, out curve);
    }

    /// <summary>
    /// Extracts a newly owned 3D Curve from a Rhino GeometryBase matching the given anchor.
    /// Callers MUST dispose the returned Curve when this method returns true.
    /// </summary>
    public static bool TryResolveCurveFromGeometry(GeometryBase? geometry, CurveAnchorRef anchor, out Curve? curve)
    {
        curve = null;
        if (geometry is null)
            return false;

        switch (anchor.Kind)
        {
            case CurveAnchorKind.FreeCurve:
                if (geometry is Curve freeCurve)
                {
                    curve = freeCurve.DuplicateCurve();
                    return curve is not null;
                }
                return false;

            case CurveAnchorKind.NaturalSurfaceEdge:
            case CurveAnchorKind.TrimmedEdgeOrCos:
                if (anchor.EdgeIndex >= 0 &&
                    RhinoEdgeSampler.TryResolveBrep(geometry, out Brep? edgeBrep, out bool ownsEdgeBrep) &&
                    edgeBrep is not null)
                {
                    try
                    {
                        if (anchor.EdgeIndex < edgeBrep.Edges.Count)
                        {
                            curve = edgeBrep.Edges[anchor.EdgeIndex].DuplicateCurve();
                            return curve is not null;
                        }
                    }
                    finally
                    {
                        if (ownsEdgeBrep)
                            edgeBrep.Dispose();
                    }
                }

                if (geometry is Curve fallbackCurve)
                {
                    curve = fallbackCurve.DuplicateCurve();
                    return curve is not null;
                }
                return false;

            case CurveAnchorKind.SurfaceIsoparm:
                if (RhinoEdgeSampler.TryResolveBrep(geometry, out Brep? isoBrep, out bool ownsIsoBrep) &&
                    isoBrep is not null)
                {
                    try
                    {
                        BrepFace? face = ResolveFace(isoBrep, anchor.FaceIndex);
                        if (face is null)
                            return false;

                        int isoDir = anchor.IsoDirection == 1 ? 1 : 0;
                        double constParam = NormalizedFractionToParameter(face.Domain(1 - isoDir), anchor.IsoParam);
                        curve = face.IsoCurve(isoDir, constParam);
                        return curve is not null;
                    }
                    finally
                    {
                        if (ownsIsoBrep)
                            isoBrep.Dispose();
                    }
                }
                return false;

            default:
                return false;
        }
    }

    /// <summary>
    /// Lightweight 3D point evaluation of an anchor at its normalized CurveParamT.
    /// </summary>
    public static bool TryEvaluateAnchorPoint(RhinoDoc doc, CurveAnchorRef anchor, out Point3d point)
    {
        point = Point3d.Unset;
        if (!TryResolveCurveForSampling(doc, anchor, out Curve? curve) || curve is null)
            return false;

        using (curve)
        {
            double t = NormalizedFractionToParameter(curve.Domain, anchor.CurveParamT);
            point = curve.PointAt(t);
            return point.IsValid;
        }
    }

    /// <summary>
    /// Computes the normalized [0, 1] curve parameter fraction on targetAnchor closest to fromPoint
    /// (used for Alias Closest Point lock).
    /// </summary>
    public static bool TryComputeClosestPointFraction(
        RhinoDoc doc,
        CurveAnchorRef targetAnchor,
        Point3d fromPoint,
        out double normalizedFraction)
    {
        normalizedFraction = Clamp01(targetAnchor.CurveParamT);
        if (!fromPoint.IsValid || !TryResolveCurveForSampling(doc, targetAnchor, out Curve? curve) || curve is null)
            return false;

        using (curve)
        {
            return TryComputeClosestPointFraction(curve, fromPoint, out normalizedFraction);
        }
    }

    /// <summary>
    /// Computes the normalized [0, 1] domain fraction on a curve closest to fromPoint.
    /// </summary>
    public static bool TryComputeClosestPointFraction(
        Curve curve,
        Point3d fromPoint,
        out double normalizedFraction)
    {
        normalizedFraction = 0.5;
        if (curve is null || !fromPoint.IsValid)
            return false;

        if (!curve.ClosestPoint(fromPoint, out double t))
            return false;

        normalizedFraction = ParameterToNormalizedFraction(curve.Domain, t);
        return true;
    }

    private static SampledCurveEndpoint SampleFreeCurveEndpoint(GeometryBase geometry, CurveAnchorRef anchor)
    {
        if (geometry is not Curve sourceCurve)
            throw new InvalidOperationException("Referenced FreeCurve geometry is not a valid Curve.");

        Curve anchorCurve = sourceCurve.DuplicateCurve()
            ?? throw new InvalidOperationException("Failed to duplicate input curve.");

        try
        {
            double t = NormalizedFractionToParameter(anchorCurve.Domain, anchor.CurveParamT);
            EvaluateCurveDerivatives(anchorCurve, t, out Point3d pt, out Vec3 d1, out Vec3 d2, out Vec3 d3);

            var constraint = CurveEndpointConstraint.FromCurveDerivatives(
                RhinoEdgeSampler.ToVec3(pt),
                d1, d2, d3,
                surface: null,
                flipTangent: anchor.FlipTangent);

            return new SampledCurveEndpoint
            {
                Constraint = constraint,
                AnchorCurve = anchorCurve,
                ResolvedAnchor = anchor,
                WasRebuilt = false
            };
        }
        catch
        {
            anchorCurve.Dispose();
            throw;
        }
    }

    private static SampledCurveEndpoint SampleBrepEdgeEndpoint(
        GeometryBase geometry,
        CurveAnchorRef anchor,
        double modelTolerance,
        bool rebuild)
    {
        if (!RhinoEdgeSampler.TryResolveBrep(geometry, out Brep? brep, out bool ownsBrep) || brep is null)
        {
            if (geometry is Curve fallbackCurve)
                return SampleFreeCurveEndpoint(fallbackCurve, anchor with { Kind = CurveAnchorKind.FreeCurve });

            throw new InvalidOperationException("Referenced surface edge geometry is not a valid Brep or Extrusion.");
        }

        Curve? anchorCurve = null;
        try
        {
            if (anchor.EdgeIndex < 0 || anchor.EdgeIndex >= brep.Edges.Count)
                throw new InvalidOperationException($"Edge index {anchor.EdgeIndex} is out of range for Brep ({brep.Edges.Count} edges).");

            BrepEdge edge = brep.Edges[anchor.EdgeIndex];
            anchorCurve = edge.DuplicateCurve()
                ?? throw new InvalidOperationException("Failed to duplicate BrepEdge curve.");

            BrepTrim? trim = RhinoEdgeSampler.ResolveTrim(brep, edge, anchor.FaceIndex);
            bool isTrimmedOrCos = anchor.Kind == CurveAnchorKind.TrimmedEdgeOrCos ||
                                  (trim is not null && trim.IsoStatus == IsoStatus.None);
            bool allowRebuild = rebuild && isTrimmedOrCos;

            EvaluateCurveWithOptionalRebuild(
                anchorCurve,
                anchor.CurveParamT,
                allowRebuild,
                modelTolerance,
                out Point3d pt,
                out Vec3 d1,
                out Vec3 d2,
                out Vec3 d3,
                out bool wasRebuilt);

            SurfaceDifferentialFrame? surfaceFrame = null;
            if (trim?.Face is BrepFace face)
            {
                if (!TryFindSurfaceUvOnFace(face, pt, trim, anchor.CurveParamT, out double uSrf, out double vSrf))
                    throw new InvalidOperationException("Failed to project blend point onto parent BrepFace.");

                bool? alongIsU = trim.IsoStatus switch
                {
                    IsoStatus.South or IsoStatus.North => true,
                    IsoStatus.West or IsoStatus.East => false,
                    _ => null
                };

                double curveLen = System.Math.Max(anchorCurve.GetLength(), 1e-3);
                double probeEps = System.Math.Clamp(curveLen * 1e-3, 1e-4, 0.05);

                surfaceFrame = BuildSurfaceDifferentialFrame(
                    face,
                    uSrf,
                    vSrf,
                    pt,
                    RhinoEdgeSampler.ToVector3d(d1),
                    alongIsU,
                    (su, sv, crossCand) => ResolveEdgeOutwardHint(brep, edge, trim, face, uSrf, vSrf, pt, su, sv, crossCand, probeEps),
                    probeEps);
            }

            var constraint = CurveEndpointConstraint.FromCurveDerivatives(
                RhinoEdgeSampler.ToVec3(pt),
                d1, d2, d3,
                surface: surfaceFrame,
                flipTangent: anchor.FlipTangent);

            Curve ownedCurve = anchorCurve;
            anchorCurve = null;
            return new SampledCurveEndpoint
            {
                Constraint = constraint,
                AnchorCurve = ownedCurve,
                ResolvedAnchor = anchor,
                WasRebuilt = wasRebuilt
            };
        }
        finally
        {
            anchorCurve?.Dispose();
            if (ownsBrep)
                brep.Dispose();
        }
    }

    private static SampledCurveEndpoint SampleSurfaceIsoparmEndpoint(
        GeometryBase geometry,
        CurveAnchorRef anchor,
        double modelTolerance,
        bool rebuild,
        Point3d? oppositeHintPoint)
    {
        if (!RhinoEdgeSampler.TryResolveBrep(geometry, out Brep? brep, out bool ownsBrep) || brep is null)
            throw new InvalidOperationException("Referenced SurfaceIsoparm geometry is not a valid Brep or Extrusion.");

        Curve? anchorCurve = null;
        try
        {
            BrepFace face = ResolveFace(brep, anchor.FaceIndex)
                ?? throw new InvalidOperationException($"Face index {anchor.FaceIndex} is out of range for Brep ({brep.Faces.Count} faces).");

            // RhinoCommon Surface.IsoCurve(direction, constantParameter):
            // direction 0 = U-curve with constant V from Domain(1);
            // direction 1 = V-curve with constant U from Domain(0).
            int isoDir = anchor.IsoDirection == 1 ? 1 : 0;
            double clampedIsoParam = Clamp01(anchor.IsoParam);
            double constParam = NormalizedFractionToParameter(face.Domain(1 - isoDir), clampedIsoParam);

            anchorCurve = face.IsoCurve(isoDir, constParam)
                ?? throw new InvalidOperationException("Failed to extract SurfaceIsoparm curve from BrepFace.");

            bool allowRebuild = rebuild && anchor.SupportsRebuild;
            EvaluateCurveWithOptionalRebuild(
                anchorCurve,
                anchor.CurveParamT,
                allowRebuild,
                modelTolerance,
                out Point3d pt,
                out Vec3 d1,
                out Vec3 d2,
                out Vec3 d3,
                out bool wasRebuilt);

            double alongParam = NormalizedFractionToParameter(face.Domain(isoDir), anchor.CurveParamT);
            double uSrf = isoDir == 0 ? alongParam : constParam;
            double vSrf = isoDir == 0 ? constParam : alongParam;

            double uvMatchTol = System.Math.Max(modelTolerance * 10.0, 1e-4);
            if (wasRebuilt || face.PointAt(uSrf, vSrf).DistanceTo(pt) > uvMatchTol)
            {
                if (face.ClosestPoint(pt, out double uClosest, out double vClosest))
                {
                    uSrf = uClosest;
                    vSrf = vClosest;
                }
            }

            bool alongIsU = isoDir == 0;
            double curveLen = System.Math.Max(anchorCurve.GetLength(), 1e-3);
            double probeEps = System.Math.Clamp(curveLen * 1e-3, 1e-4, 0.05);

            var surfaceFrame = BuildSurfaceDifferentialFrame(
                face,
                uSrf,
                vSrf,
                pt,
                RhinoEdgeSampler.ToVector3d(d1),
                alongIsU,
                (su, sv, crossCand) => ResolveIsoparmOutwardHint(
                    alongIsU, clampedIsoParam, pt, su, sv, crossCand, oppositeHintPoint),
                probeEps);

            var constraint = CurveEndpointConstraint.FromCurveDerivatives(
                RhinoEdgeSampler.ToVec3(pt),
                d1, d2, d3,
                surface: surfaceFrame,
                flipTangent: anchor.FlipTangent);

            Curve ownedCurve = anchorCurve;
            anchorCurve = null;
            return new SampledCurveEndpoint
            {
                Constraint = constraint,
                AnchorCurve = ownedCurve,
                ResolvedAnchor = anchor,
                WasRebuilt = wasRebuilt
            };
        }
        finally
        {
            anchorCurve?.Dispose();
            if (ownsBrep)
                brep.Dispose();
        }
    }

    private static SurfaceDifferentialFrame BuildSurfaceDifferentialFrame(
        BrepFace face,
        double uSrf,
        double vSrf,
        Point3d evalPoint,
        Vector3d rawEdgeTangent,
        bool? alongIsU,
        Func<Vector3d, Vector3d, Vector3d, Vector3d> resolveOutwardHint,
        double probeEps)
    {
        Surface evalSurface = face;

        if (evalSurface.Evaluate(uSrf, vSrf, 3, out _, out Vector3d[] ders3) && ders3.Length >= 9)
        {
            Vector3d su = ders3[0];
            Vector3d sv = ders3[1];
            Vector3d suu = ders3[2];
            Vector3d suv = ders3[3];
            Vector3d svv = ders3[4];
            Vector3d suuu = ders3[5];
            Vector3d suuv = ders3[6];
            Vector3d suvv = ders3[7];
            Vector3d svvv = ders3[8];

            Vector3d faceNormal = ComputeOrientedFaceNormal(evalSurface, face.OrientationIsReversed, uSrf, vSrf, su, sv);
            Vector3d e1 = ComputeTangentInPlane(rawEdgeTangent, faceNormal, su, sv);
            Vector3d crossCand = Vector3d.CrossProduct(faceNormal, e1);
            if (!crossCand.Unitize())
                crossCand = ComputeFallbackOrthogonal(faceNormal, e1);

            Vector3d outwardHint = resolveOutwardHint(su, sv, crossCand);
            Vector3d e2 = Vector3d.Multiply(crossCand, outwardHint) >= 0.0 ? crossCand : -crossCand;

            ComputeCrossingIsoDifferential(
                su, sv, suu, svv, suuu, svvv,
                faceNormal, e2, alongIsU,
                out Vec3 isoDir,
                out Vec3 isoCurv,
                out Vec3 isoDeriv,
                out bool usedGrazingFallback);

            var frame = SurfaceDifferentialFrame.FromPartials(
                RhinoEdgeSampler.ToVec3(su),
                RhinoEdgeSampler.ToVec3(sv),
                RhinoEdgeSampler.ToVec3(suu),
                RhinoEdgeSampler.ToVec3(suv),
                RhinoEdgeSampler.ToVec3(svv),
                RhinoEdgeSampler.ToVec3(suuu),
                RhinoEdgeSampler.ToVec3(suuv),
                RhinoEdgeSampler.ToVec3(suvv),
                RhinoEdgeSampler.ToVec3(svvv),
                RhinoEdgeSampler.ToVec3(e1),
                RhinoEdgeSampler.ToVec3(e2),
                orientedNormal: RhinoEdgeSampler.ToVec3(faceNormal),
                isoDirection: isoDir,
                isoCurvature: isoCurv,
                isoCurvatureDerivPerp: isoDeriv);

            if (usedGrazingFallback)
            {
                Vec3 nVec = frame.SurfaceNormal;
                return new SurfaceDifferentialFrame
                {
                    SurfaceNormal = frame.SurfaceNormal,
                    EdgeTangent = frame.EdgeTangent,
                    OutwardCrossTangent = frame.OutwardCrossTangent,
                    IsoDirection = frame.OutwardCrossTangent,
                    IsoCurvature = nVec * frame.KappaCC,
                    IsoCurvatureDerivPerp = nVec * frame.FallbackCrossCurvatureRate,
                    KappaEE = frame.KappaEE,
                    KappaEC = frame.KappaEC,
                    KappaCC = frame.KappaCC,
                    FallbackCrossCurvatureRate = frame.FallbackCrossCurvatureRate,
                    HasThirdOrderPartials = frame.HasThirdOrderPartials,
                    Su = frame.Su,
                    Sv = frame.Sv,
                    Suu = frame.Suu,
                    Suv = frame.Suv,
                    Svv = frame.Svv,
                    Suuu = frame.Suuu,
                    Suuv = frame.Suuv,
                    Suvv = frame.Suvv,
                    Svvv = frame.Svvv
                };
            }

            return frame;
        }

        // Graceful fallback when 3rd-order surface evaluation is unavailable.
        if (!evalSurface.Evaluate(uSrf, vSrf, 2, out _, out Vector3d[] ders2) || ders2.Length < 5)
            throw new InvalidOperationException("Failed to evaluate surface derivatives on parent BrepFace.");

        Vector3d su2 = ders2[0];
        Vector3d sv2 = ders2[1];
        Vector3d suu2 = ders2[2];
        Vector3d suv2 = ders2[3];
        Vector3d svv2 = ders2[4];

        Vector3d normal2 = ComputeOrientedFaceNormal(evalSurface, face.OrientationIsReversed, uSrf, vSrf, su2, sv2);
        Vector3d e1Fallback = ComputeTangentInPlane(rawEdgeTangent, normal2, su2, sv2);
        Vector3d crossCand2 = Vector3d.CrossProduct(normal2, e1Fallback);
        if (!crossCand2.Unitize())
            crossCand2 = ComputeFallbackOrthogonal(normal2, e1Fallback);

        Vector3d hint2 = resolveOutwardHint(su2, sv2, crossCand2);
        Vector3d e2Fallback = Vector3d.Multiply(crossCand2, hint2) >= 0.0 ? crossCand2 : -crossCand2;

        RhinoEdgeSampler.ComputeSecondFundamentalFormPublic(
            su2, sv2, suu2, suv2, svv2, normal2, e1Fallback, e2Fallback,
            out double kappaEE, out double kappaEC, out double kappaCC);

        double fallbackRate = RhinoEdgeSampler.EstimateCrossCurvatureRatePublic(
            evalSurface, normal2, evalPoint, e2Fallback, kappaCC, probeEps);

        Vector3d isoFallback = RhinoEdgeSampler.ComputeOutwardIsoDirection(su2, sv2, normal2, e2Fallback, alongIsU);
        Vec3 normalVec2 = RhinoEdgeSampler.ToVec3(normal2);

        return new SurfaceDifferentialFrame
        {
            SurfaceNormal = normalVec2,
            EdgeTangent = RhinoEdgeSampler.ToVec3(e1Fallback),
            OutwardCrossTangent = RhinoEdgeSampler.ToVec3(e2Fallback),
            IsoDirection = RhinoEdgeSampler.ToVec3(isoFallback),
            IsoCurvature = normalVec2 * kappaCC,
            IsoCurvatureDerivPerp = normalVec2 * fallbackRate,
            KappaEE = kappaEE,
            KappaEC = kappaEC,
            KappaCC = kappaCC,
            FallbackCrossCurvatureRate = fallbackRate,
            HasThirdOrderPartials = false
        };
    }

    private static void ComputeCrossingIsoDifferential(
        Vector3d su,
        Vector3d sv,
        Vector3d suu,
        Vector3d svv,
        Vector3d suuu,
        Vector3d svvv,
        Vector3d faceNormal,
        Vector3d outwardE2,
        bool? alongIsU,
        out Vec3 isoDir,
        out Vec3 isoCurv,
        out Vec3 isoDeriv,
        out bool usedGrazingFallback)
    {
        Vector3d chosenIso = RhinoEdgeSampler.ComputeOutwardIsoDirection(su, sv, faceNormal, outwardE2, alongIsU);

        Vector3d uProj = su - faceNormal * Vector3d.Multiply(su, faceNormal);
        Vector3d vProj = sv - faceNormal * Vector3d.Multiply(sv, faceNormal);
        bool hasU = uProj.Unitize();
        bool hasV = vProj.Unitize();

        bool matchU = hasU && alongIsU != true && System.Math.Abs(Vector3d.Multiply(chosenIso, uProj)) > 0.999;
        bool matchV = hasV && alongIsU != false && System.Math.Abs(Vector3d.Multiply(chosenIso, vProj)) > 0.999;

        if (matchU && (!matchV || alongIsU == false))
        {
            double sign = Vector3d.Multiply(su, chosenIso) < 0.0 ? -1.0 : 1.0;
            CurveEndpointConstraint.ComputeCurveDifferential(
                RhinoEdgeSampler.ToVec3(su) * sign,
                RhinoEdgeSampler.ToVec3(suu),
                RhinoEdgeSampler.ToVec3(suuu) * sign,
                out isoDir, out isoCurv, out isoDeriv);
            usedGrazingFallback = false;
            return;
        }

        if (matchV)
        {
            double sign = Vector3d.Multiply(sv, chosenIso) < 0.0 ? -1.0 : 1.0;
            CurveEndpointConstraint.ComputeCurveDifferential(
                RhinoEdgeSampler.ToVec3(sv) * sign,
                RhinoEdgeSampler.ToVec3(svv),
                RhinoEdgeSampler.ToVec3(svvv) * sign,
                out isoDir, out isoCurv, out isoDeriv);
            usedGrazingFallback = false;
            return;
        }

        // Grazing fallback (< 15 deg from edge): surface perpendicular geodesic replaces degenerate iso.
        isoDir = RhinoEdgeSampler.ToVec3(outwardE2);
        isoCurv = Vec3.Zero;
        isoDeriv = Vec3.Zero;
        usedGrazingFallback = true;
    }

    private static Vector3d ResolveEdgeOutwardHint(
        Brep brep,
        BrepEdge edge,
        BrepTrim trim,
        BrepFace face,
        double uSrf,
        double vSrf,
        Point3d pt,
        Vector3d su,
        Vector3d sv,
        Vector3d crossCand,
        double probeEps)
    {
        if (RhinoEdgeSampler.TryResolveTrimOutwardDirection(brep, edge, face, uSrf, vSrf, su, sv, out Vector3d trimOut))
            return trimOut;

        switch (trim.IsoStatus)
        {
            case IsoStatus.West:
                return -su;
            case IsoStatus.East:
                return su;
            case IsoStatus.South:
                return -sv;
            case IsoStatus.North:
                return sv;
            default:
                return RhinoEdgeSampler.ResolveOutwardCrossTangentPublic(face, pt, crossCand, probeEps);
        }
    }

    private static Vector3d ResolveIsoparmOutwardHint(
        bool alongIsU,
        double clampedIsoParam,
        Point3d pt,
        Vector3d su,
        Vector3d sv,
        Vector3d crossCand,
        Point3d? oppositeHintPoint)
    {
        Vector3d crossIso = alongIsU ? sv : su;

        // Physical surface boundaries always depart outward away from the face interior.
        if (clampedIsoParam <= 1e-4)
            return -crossIso;
        if (clampedIsoParam >= 1.0 - 1e-4)
            return crossIso;

        // Strictly interior isoparms have face on both sides; orient toward the opposite blend anchor when available.
        if (oppositeHintPoint.HasValue && oppositeHintPoint.Value.IsValid)
        {
            Vector3d toOpposite = oppositeHintPoint.Value - pt;
            double dot = Vector3d.Multiply(crossCand, toOpposite);
            if (System.Math.Abs(dot) > 1e-9)
                return dot >= 0.0 ? crossCand : -crossCand;
        }

        return crossIso;
    }

    private static void EvaluateCurveWithOptionalRebuild(
        Curve baseCurve,
        double normalizedParamT,
        bool allowRebuild,
        double modelTolerance,
        out Point3d point,
        out Vec3 d1,
        out Vec3 d2,
        out Vec3 d3,
        out bool wasRebuilt)
    {
        double tBase = NormalizedFractionToParameter(baseCurve.Domain, normalizedParamT);
        Point3d origPt = baseCurve.PointAt(tBase);

        if (allowRebuild && TryRebuildCurveForSampling(baseCurve, modelTolerance, out NurbsCurve? rebuilt) && rebuilt is not null)
        {
            using (rebuilt)
            {
                double tEval = rebuilt.ClosestPoint(origPt, out double tNear)
                    ? tNear
                    : NormalizedFractionToParameter(rebuilt.Domain, normalizedParamT);

                EvaluateCurveDerivatives(rebuilt, tEval, out point, out d1, out d2, out d3);
                wasRebuilt = true;
                return;
            }
        }

        EvaluateCurveDerivatives(baseCurve, tBase, out point, out d1, out d2, out d3);
        wasRebuilt = false;
    }

    /// <summary>
    /// Implements Alias 2026 Rebuild for TrimmedEdgeOrCos and SurfaceIsoparm inputs:
    /// rebuilds to degree 5 with preserveTangents=true, escalating CV count up to 64 until deviation
    /// stays within 2 * modelTolerance; falls back (returns false) if tolerance cannot be met.
    /// </summary>
    private static bool TryRebuildCurveForSampling(
        Curve baseCurve,
        double modelTolerance,
        out NurbsCurve? rebuiltCurve)
    {
        rebuiltCurve = null;

        int spanCount = System.Math.Max(baseCurve.SpanCount, 1);
        int initialCount = System.Math.Clamp(System.Math.Max(MinRebuildPoints, spanCount * 2), MinRebuildPoints, MaxInitialRebuildPoints);
        int midCount = System.Math.Min(MaxRebuildPoints, System.Math.Max(initialCount * 2, MaxInitialRebuildPoints));
        double maxAllowedDev = System.Math.Max(2.0 * modelTolerance, 1e-4);

        Span<int> counts = stackalloc int[3] { initialCount, midCount, MaxRebuildPoints };
        int lastTried = -1;

        for (int i = 0; i < counts.Length; i++)
        {
            int ptCount = counts[i];
            if (ptCount == lastTried)
                continue;
            lastTried = ptCount;

            NurbsCurve? candidate = baseCurve.Rebuild(ptCount, RebuildDegree, preserveTangents: true);
            if (candidate is null)
                continue;

            if (!candidate.IsValid)
            {
                candidate.Dispose();
                continue;
            }

            double maxDev = ComputeMaxCurveDeviation(baseCurve, candidate, modelTolerance);
            if (double.IsFinite(maxDev) && maxDev <= maxAllowedDev)
            {
                rebuiltCurve = candidate;
                return true;
            }

            candidate.Dispose();
        }

        return false;
    }

    private static double ComputeMaxCurveDeviation(Curve curveA, Curve curveB, double modelTolerance)
    {
        if (Curve.GetDistancesBetweenCurves(
            curveA, curveB, modelTolerance,
            out double maxDist, out _, out _, out _, out _, out _))
        {
            return maxDist;
        }

        // Lightweight sample-based fallback if Rhino distance query fails.
        const int samples = 25;
        double worst = 0.0;
        Interval dom = curveA.Domain;
        for (int i = 0; i < samples; i++)
        {
            double f = (double)i / (samples - 1);
            Point3d pA = curveA.PointAt(dom.ParameterAt(f));
            if (!curveB.ClosestPoint(pA, out double tB))
                return double.PositiveInfinity;
            double d = pA.DistanceTo(curveB.PointAt(tB));
            if (d > worst)
                worst = d;
        }
        return worst;
    }

    private static void EvaluateCurveDerivatives(
        Curve curve,
        double t,
        out Point3d point,
        out Vec3 d1,
        out Vec3 d2,
        out Vec3 d3)
    {
        Interval dom = curve.Domain;
        double tClamped = System.Math.Clamp(double.IsFinite(t) ? t : dom.Mid, dom.T0, dom.T1);
        point = curve.PointAt(tClamped);

        double eps = System.Math.Max(dom.Length * 1e-9, 1e-12);
        CurveEvaluationSide side = tClamped <= dom.T0 + eps
            ? CurveEvaluationSide.Above
            : (tClamped >= dom.T1 - eps ? CurveEvaluationSide.Below : CurveEvaluationSide.Default);

        // RhinoCommon Curve.DerivativeAt(t, 3, side) returns [P(t), C'(t), C''(t), C'''(t)].
        Vector3d[]? ders = curve.DerivativeAt(tClamped, 3, side);
        if (TryExtractDerivatives(ders, out d1, out d2, out d3))
            return;

        // Nudge slightly inward if the exact endpoint has a zero-velocity singularity.
        double step = System.Math.Max(dom.Length * 1e-5, 1e-7);
        double tNudge = tClamped <= dom.Mid
            ? System.Math.Min(dom.T1, tClamped + step)
            : System.Math.Max(dom.T0, tClamped - step);

        ders = curve.DerivativeAt(tNudge, 3, CurveEvaluationSide.Default);
        if (TryExtractDerivatives(ders, out d1, out d2, out d3))
            return;

        Vector3d tan = curve.TangentAt(tClamped);
        d1 = tan.IsValid ? RhinoEdgeSampler.ToVec3(tan) : Vec3.XAxis;
        d2 = Vec3.Zero;
        d3 = Vec3.Zero;
    }

    private static bool TryExtractDerivatives(
        Vector3d[]? ders,
        out Vec3 d1,
        out Vec3 d2,
        out Vec3 d3)
    {
        if (ders is not null && ders.Length >= 2 && ders[1].IsValid && ders[1].Length > 1e-12)
        {
            d1 = RhinoEdgeSampler.ToVec3(ders[1]);
            d2 = ders.Length >= 3 && ders[2].IsValid ? RhinoEdgeSampler.ToVec3(ders[2]) : Vec3.Zero;
            d3 = ders.Length >= 4 && ders[3].IsValid ? RhinoEdgeSampler.ToVec3(ders[3]) : Vec3.Zero;
            return true;
        }

        d1 = Vec3.Zero;
        d2 = Vec3.Zero;
        d3 = Vec3.Zero;
        return false;
    }

    private static bool TryFindSurfaceUvOnFace(
        BrepFace face,
        Point3d point,
        BrepTrim trim,
        double normalizedParamT,
        out double u,
        out double v)
    {
        if (face.ClosestPoint(point, out u, out v))
            return true;

        double tTrim = NormalizedFractionToParameter(trim.Domain, normalizedParamT);
        Point3d uvPt = trim.PointAt(tTrim);
        if (uvPt.IsValid)
        {
            u = uvPt.X;
            v = uvPt.Y;
            return true;
        }

        u = 0.0;
        v = 0.0;
        return false;
    }

    private static Vector3d ComputeOrientedFaceNormal(
        Surface evalSurface,
        bool orientationIsReversed,
        double u,
        double v,
        Vector3d su,
        Vector3d sv)
    {
        Vector3d rawNormal = Vector3d.CrossProduct(su, sv);
        if (!rawNormal.Unitize())
        {
            rawNormal = evalSurface.NormalAt(u, v);
            if (!rawNormal.Unitize())
                rawNormal = Vector3d.ZAxis;
        }

        return orientationIsReversed ? -rawNormal : rawNormal;
    }

    private static Vector3d ComputeTangentInPlane(
        Vector3d rawTangent,
        Vector3d unitNormal,
        Vector3d su,
        Vector3d sv)
    {
        Vector3d e1 = rawTangent - unitNormal * Vector3d.Multiply(rawTangent, unitNormal);
        if (e1.Unitize())
            return e1;

        Vector3d uProj = su - unitNormal * Vector3d.Multiply(su, unitNormal);
        if (uProj.Unitize())
            return uProj;

        Vector3d vProj = sv - unitNormal * Vector3d.Multiply(sv, unitNormal);
        if (vProj.Unitize())
            return vProj;

        return ComputeFallbackOrthogonal(unitNormal, Vector3d.XAxis);
    }

    private static Vector3d ComputeFallbackOrthogonal(Vector3d unitNormal, Vector3d avoid)
    {
        Vector3d axis = System.Math.Abs(Vector3d.Multiply(unitNormal, Vector3d.ZAxis)) < 0.9
            ? Vector3d.ZAxis
            : Vector3d.XAxis;
        Vector3d cand = Vector3d.CrossProduct(unitNormal, axis);
        if (cand.Unitize())
            return cand;

        cand = Vector3d.CrossProduct(unitNormal, avoid);
        return cand.Unitize() ? cand : Vector3d.YAxis;
    }

    private static BrepFace? ResolveFace(Brep brep, int faceIndex)
    {
        if (brep.Faces.Count == 0)
            return null;

        if (faceIndex >= 0 && faceIndex < brep.Faces.Count)
            return brep.Faces[faceIndex];

        return brep.Faces.Count == 1 ? brep.Faces[0] : null;
    }

    private static double Clamp01(double value)
    {
        if (!double.IsFinite(value))
            return 0.5;
        return System.Math.Clamp(value, 0.0, 1.0);
    }
}
