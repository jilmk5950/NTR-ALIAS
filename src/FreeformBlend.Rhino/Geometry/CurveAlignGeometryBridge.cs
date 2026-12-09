using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Owned Rhino and pure-Core snapshot of the input (slave) curve selected for Curve Align.
/// Original document geometry is never mutated during interactive preview.
/// </summary>
public sealed class CurveAlignInputInfo : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required bool AlignAtEnd { get; init; }
    public required NurbsCurve OriginalNurbs { get; init; }
    public required BSplineCurveData CoreCurve { get; init; }
    public required Point3d[] OriginalControlPoints { get; init; }

    public void Dispose()
    {
        OriginalNurbs.Dispose();
    }
}

/// <summary>
/// Unified specification for a Curve Align master target:
/// standalone Curve, Surface Edge / Curve-on-Surface / Isoparm, or Surface Interior point (U, V).
/// </summary>
public sealed class CurveAlignMasterSpec
{
    public required CurveAlignMasterKind Kind { get; init; }
    public BoundarySegmentRef? Segment { get; init; }
    public AlignMasterIsoparmSpec? Isoparm { get; init; }
    public Guid SurfaceObjectId { get; init; }
    public int SurfaceFaceIndex { get; init; } = -1;
    public double InitialNormalizedU { get; init; } = 0.5;
    public double InitialNormalizedV { get; init; } = 0.5;
    public bool IsIsoparm => Isoparm.HasValue;

    public IReadOnlyList<Guid> GetParentObjectIds()
    {
        var ids = new List<Guid>(2);
        if (Isoparm.HasValue && Isoparm.Value.SurfaceObjectId != Guid.Empty)
            ids.Add(Isoparm.Value.SurfaceObjectId);

        if (SurfaceObjectId != Guid.Empty && !ids.Contains(SurfaceObjectId))
            ids.Add(SurfaceObjectId);

        if (Segment.HasValue)
        {
            if (Segment.Value.ObjectId != Guid.Empty && !ids.Contains(Segment.Value.ObjectId))
                ids.Add(Segment.Value.ObjectId);
            if (Segment.Value.SupportObjectId != Guid.Empty && !ids.Contains(Segment.Value.SupportObjectId))
                ids.Add(Segment.Value.SupportObjectId);
        }

        return ids;
    }

    public static CurveAlignMasterSpec FromObjRef(ObjRef masterRef, Point3d? pickPoint = null)
    {
        ArgumentNullException.ThrowIfNull(masterRef);
        Guid objId = masterRef.ObjectId;

        var edge = masterRef.Edge();
        if (edge is not null)
        {
            var face = masterRef.Face();
            int[] adj = edge.AdjacentFaces();
            // Leave faceIdx = -1 on shared polysurface edges when no explicit face was picked,
            // so bridge resolution selects the face oriented toward the input curve.
            int faceIdx = face?.FaceIndex ?? (adj.Length == 1 ? adj[0] : -1);
            return new CurveAlignMasterSpec
            {
                Kind = CurveAlignMasterKind.SurfaceEdgeOrIsoparm,
                Segment = new BoundarySegmentRef(objId, edge.EdgeIndex, faceIdx),
                SurfaceObjectId = objId,
                SurfaceFaceIndex = faceIdx
            };
        }

        var trim = masterRef.Trim();
        if (trim?.Edge is not null)
        {
            int faceIdx = trim.Face?.FaceIndex ?? -1;
            return new CurveAlignMasterSpec
            {
                Kind = CurveAlignMasterKind.SurfaceEdgeOrIsoparm,
                Segment = new BoundarySegmentRef(objId, trim.Edge.EdgeIndex, faceIdx),
                SurfaceObjectId = objId,
                SurfaceFaceIndex = faceIdx
            };
        }

        var pickedFace = masterRef.Face();
        var pickedSurface = pickedFace?.UnderlyingSurface() ?? masterRef.Surface();
        if (pickedSurface is not null)
        {
            double normU = 0.5;
            double normV = 0.5;
            Interval uDom = pickedSurface.Domain(0);
            Interval vDom = pickedSurface.Domain(1);

            Point3d probe = pickPoint ?? masterRef.SelectionPoint();
            if (probe.IsValid && pickedSurface.ClosestPoint(probe, out double u, out double v))
            {
                normU = NormalizeInInterval(uDom, u);
                normV = NormalizeInInterval(vDom, v);
            }
            else if (masterRef.SurfaceParameter(out double su, out double sv) is not null)
            {
                normU = NormalizeInInterval(uDom, su);
                normV = NormalizeInInterval(vDom, sv);
            }

            return new CurveAlignMasterSpec
            {
                Kind = CurveAlignMasterKind.SurfaceInterior,
                SurfaceObjectId = objId,
                SurfaceFaceIndex = pickedFace?.FaceIndex ?? 0,
                InitialNormalizedU = normU,
                InitialNormalizedV = normV
            };
        }

        return new CurveAlignMasterSpec
        {
            Kind = CurveAlignMasterKind.Curve,
            Segment = new BoundarySegmentRef(objId, -1, -1)
        };
    }

    public static CurveAlignMasterSpec FromSegment(BoundarySegmentRef segment)
    {
        bool isSurfaceEdge = segment.EdgeIndex >= 0 || segment.SupportObjectId != Guid.Empty;
        return new CurveAlignMasterSpec
        {
            Kind = isSurfaceEdge ? CurveAlignMasterKind.SurfaceEdgeOrIsoparm : CurveAlignMasterKind.Curve,
            Segment = segment,
            SurfaceObjectId = segment.SupportObjectId != Guid.Empty
                ? segment.SupportObjectId
                : (segment.EdgeIndex >= 0 ? segment.ObjectId : Guid.Empty),
            SurfaceFaceIndex = segment.SupportObjectId != Guid.Empty
                ? segment.SupportFaceIndex
                : segment.FaceIndex
        };
    }

    public static CurveAlignMasterSpec FromIsoparm(
        Guid surfaceObjectId,
        int faceIndex,
        int isoDirection,
        double normalizedConstantParam,
        bool reverseDirection = false)
    {
        return new CurveAlignMasterSpec
        {
            Kind = CurveAlignMasterKind.SurfaceEdgeOrIsoparm,
            Isoparm = new AlignMasterIsoparmSpec(
                surfaceObjectId,
                faceIndex,
                isoDirection == 1 ? 1 : 0,
                System.Math.Clamp(normalizedConstantParam, 0.0, 1.0),
                reverseDirection),
            SurfaceObjectId = surfaceObjectId,
            SurfaceFaceIndex = faceIndex
        };
    }

    public static CurveAlignMasterSpec FromSurfaceInterior(
        Guid surfaceObjectId,
        int faceIndex,
        double normalizedU,
        double normalizedV)
    {
        return new CurveAlignMasterSpec
        {
            Kind = CurveAlignMasterKind.SurfaceInterior,
            SurfaceObjectId = surfaceObjectId,
            SurfaceFaceIndex = faceIndex,
            InitialNormalizedU = System.Math.Clamp(normalizedU, 0.0, 1.0),
            InitialNormalizedV = System.Math.Clamp(normalizedV, 0.0, 1.0)
        };
    }

    internal static double NormalizeInInterval(Interval dom, double value)
    {
        double len = dom.Length;
        if (System.Math.Abs(len) <= 1e-14)
            return 0.5;
        return System.Math.Clamp((value - dom.T0) / len, 0.0, 1.0);
    }
}

/// <summary>
/// Resolved master curve and/or surface context ready for interactive Curve Align evaluation
/// and viewport Attach / Surface-UV dragging.
/// </summary>
public sealed class CurveAlignMasterContext : IDisposable
{
    public required CurveAlignMasterKind Kind { get; init; }
    public Curve? FullMasterCurve { get; init; }
    public Brep? MasterBrep { get; init; }
    public int MasterFaceIndex { get; init; } = -1;
    public bool UseArcLengthAttach { get; init; }
    public double SuggestedAttachPoint { get; init; }
    public double SuggestedSurfaceU { get; init; } = 0.5;
    public double SuggestedSurfaceV { get; init; } = 0.5;
    public bool HasSurface { get; init; }

    /// <summary>
    /// Projects a 3D world point onto the master surface and returns normalized (U, V) in [0, 1]
    /// and the closest point on the surface.
    /// </summary>
    public bool TryProjectPointToSurfaceUV(
        Point3d worldPoint,
        out double normU,
        out double normV,
        out Point3d surfacePoint)
    {
        normU = SuggestedSurfaceU;
        normV = SuggestedSurfaceV;
        surfacePoint = Point3d.Unset;

        if (!HasSurface || MasterBrep is null || MasterFaceIndex < 0 || MasterFaceIndex >= MasterBrep.Faces.Count)
            return false;

        if (!worldPoint.IsValid)
            return false;

        BrepFace face = MasterBrep.Faces[MasterFaceIndex];
        Surface surf = face.UnderlyingSurface();
        if (!surf.ClosestPoint(worldPoint, out double u, out double v))
            return false;

        Interval uDom = surf.Domain(0);
        Interval vDom = surf.Domain(1);
        u = System.Math.Clamp(u, uDom.Min, uDom.Max);
        v = System.Math.Clamp(v, vDom.Min, vDom.Max);

        normU = CurveAlignMasterSpec.NormalizeInInterval(uDom, u);
        normV = CurveAlignMasterSpec.NormalizeInInterval(vDom, v);
        surfacePoint = surf.PointAt(u, v);
        return surfacePoint.IsValid;
    }

    internal bool TryEvaluateTargetAt(
        double attachPoint,
        double surfaceU,
        double surfaceV,
        Vec3 inputApproachTangent,
        Vec3? resolvedProjectionVector,
        out CurveAlignMasterTarget? target,
        out string error)
    {
        target = null;
        error = string.Empty;

        if (Kind == CurveAlignMasterKind.SurfaceInterior)
        {
            if (MasterBrep is null || MasterFaceIndex < 0 || MasterFaceIndex >= MasterBrep.Faces.Count)
            {
                error = "Master surface face is unavailable.";
                return false;
            }

            BrepFace face = MasterBrep.Faces[MasterFaceIndex];
            Surface surf = face.UnderlyingSurface();
            Interval uDom = surf.Domain(0);
            Interval vDom = surf.Domain(1);
            double u = uDom.ParameterAt(System.Math.Clamp(surfaceU, 0.0, 1.0));
            double v = vDom.ParameterAt(System.Math.Clamp(surfaceV, 0.0, 1.0));

            if (!TryBuildSurfaceFrame(surf, face.OrientationIsReversed, u, v, inputApproachTangent, null, out Point3d pt, out SurfaceDifferentialFrame? frame))
            {
                error = "Failed to evaluate 3rd-order derivatives on the master surface.";
                return false;
            }

            target = new CurveAlignMasterTarget
            {
                Kind = CurveAlignMasterKind.SurfaceInterior,
                Position = RhinoEdgeSampler.ToVec3(pt),
                CurveTangent = frame!.OutwardCrossTangent,
                SurfaceFrame = frame,
                ResolvedProjectionVector = resolvedProjectionVector
            };
            return true;
        }

        if (FullMasterCurve is null || !FullMasterCurve.IsValid)
        {
            error = "Master curve is unavailable.";
            return false;
        }

        double attach = System.Math.Clamp(attachPoint, 0.0, 1.0);
        double t = ResolveCurveParameter(FullMasterCurve, attach, UseArcLengthAttach);
        CurveEvaluationSide evalSide = attach <= 1e-6
            ? CurveEvaluationSide.Above
            : (attach >= 1.0 - 1e-6 ? CurveEvaluationSide.Below : CurveEvaluationSide.Default);

        Vector3d[]? ders = FullMasterCurve.DerivativeAt(t, 3, evalSide);
        if (ders is null || ders.Length < 2)
        {
            // Nudge slightly inward on degenerate endpoints.
            Interval dom = FullMasterCurve.Domain;
            double eps = dom.Length * 1e-6;
            double tNudge = attach <= 0.5 ? dom.Min + eps : dom.Max - eps;
            ders = FullMasterCurve.DerivativeAt(tNudge, 3, CurveEvaluationSide.Default);
        }

        if (ders is null || ders.Length < 2)
        {
            error = "Failed to evaluate derivatives on the master curve.";
            return false;
        }

        Point3d curvePt = new(ders[0].X, ders[0].Y, ders[0].Z);
        Vec3 d1 = RhinoEdgeSampler.ToVec3(ders[1]);
        Vec3 d2 = ders.Length >= 3 ? RhinoEdgeSampler.ToVec3(ders[2]) : Vec3.Zero;
        Vec3 d3 = ders.Length >= 4 ? RhinoEdgeSampler.ToVec3(ders[3]) : Vec3.Zero;

        CurveEndpointConstraint.ComputeCurveDifferential(d1, d2, d3, out Vec3 cTan, out Vec3 cCurv, out Vec3 cDerivPerp);

        // Align natural continuation tangent with input curve departure hemisphere so Attach sliding never flips 180 deg.
        if (inputApproachTangent.LengthSquared > 1e-12 && Vec3.Dot(cTan, inputApproachTangent) < 0.0)
        {
            cTan = -cTan;
            cDerivPerp = -cDerivPerp;
        }

        SurfaceDifferentialFrame? surfaceFrame = null;
        if (HasSurface && MasterBrep is not null && MasterFaceIndex >= 0 && MasterFaceIndex < MasterBrep.Faces.Count)
        {
            BrepFace face = MasterBrep.Faces[MasterFaceIndex];
            Surface surf = face.UnderlyingSurface();
            if (surf.ClosestPoint(curvePt, out double u, out double v))
            {
                Interval uDom = surf.Domain(0);
                Interval vDom = surf.Domain(1);
                u = System.Math.Clamp(u, uDom.Min, uDom.Max);
                v = System.Math.Clamp(v, vDom.Min, vDom.Max);
                TryBuildSurfaceFrame(surf, face.OrientationIsReversed, u, v, inputApproachTangent, cTan, out _, out surfaceFrame);
            }
        }

        target = new CurveAlignMasterTarget
        {
            Kind = Kind,
            Position = RhinoEdgeSampler.ToVec3(curvePt),
            CurveTangent = cTan,
            CurveCurvature = cCurv,
            CurveCurvatureDerivPerp = cDerivPerp,
            SurfaceFrame = surfaceFrame,
            ResolvedProjectionVector = resolvedProjectionVector
        };
        return true;
    }

    internal bool TryEvaluateAttachDisplayFrame(
        double attachPoint,
        double surfaceU,
        double surfaceV,
        out Point3d point,
        out Vector3d tangentOrNormal)
    {
        point = Point3d.Unset;
        tangentOrNormal = Vector3d.ZAxis;

        if (Kind == CurveAlignMasterKind.SurfaceInterior)
        {
            if (MasterBrep is null || MasterFaceIndex < 0 || MasterFaceIndex >= MasterBrep.Faces.Count)
                return false;

            BrepFace face = MasterBrep.Faces[MasterFaceIndex];
            Surface surf = face.UnderlyingSurface();
            double u = surf.Domain(0).ParameterAt(System.Math.Clamp(surfaceU, 0.0, 1.0));
            double v = surf.Domain(1).ParameterAt(System.Math.Clamp(surfaceV, 0.0, 1.0));
            point = surf.PointAt(u, v);
            Vector3d n = surf.NormalAt(u, v);
            if (!n.Unitize()) n = Vector3d.ZAxis;
            if (face.OrientationIsReversed) n.Reverse();
            tangentOrNormal = n;
            return point.IsValid;
        }

        if (FullMasterCurve is null || !FullMasterCurve.IsValid)
            return false;

        double attach = System.Math.Clamp(attachPoint, 0.0, 1.0);
        double t = ResolveCurveParameter(FullMasterCurve, attach, UseArcLengthAttach);
        point = FullMasterCurve.PointAt(t);
        Vector3d tan = FullMasterCurve.TangentAt(t);
        if (!tan.Unitize()) tan = Vector3d.XAxis;
        tangentOrNormal = tan;
        return point.IsValid;
    }

    internal static double ResolveCurveParameter(Curve curve, double normalizedAttach, bool useArcLength)
    {
        double s = System.Math.Clamp(normalizedAttach, 0.0, 1.0);
        if (s <= 1e-6)
            return curve.Domain.Min;
        if (s >= 1.0 - 1e-6)
            return curve.Domain.Max;

        if (useArcLength && curve.NormalizedLengthParameter(s, out double tLen))
            return tLen;

        return curve.Domain.ParameterAt(s);
    }

    private static bool TryBuildSurfaceFrame(
        Surface surf,
        bool faceOrientationReversed,
        double u,
        double v,
        Vec3 inputApproachTangent,
        Vec3? edgeTangentHint,
        out Point3d point,
        out SurfaceDifferentialFrame? frame)
    {
        point = Point3d.Unset;
        frame = null;

        if (!surf.Evaluate(u, v, 3, out point, out Vector3d[] ders) || ders.Length < 5)
            return false;

        Vec3 su = RhinoEdgeSampler.ToVec3(ders[0]);
        Vec3 sv = RhinoEdgeSampler.ToVec3(ders[1]);
        Vec3 suu = RhinoEdgeSampler.ToVec3(ders[2]);
        Vec3 suv = RhinoEdgeSampler.ToVec3(ders[3]);
        Vec3 svv = RhinoEdgeSampler.ToVec3(ders[4]);
        Vec3 suuu = ders.Length >= 9 ? RhinoEdgeSampler.ToVec3(ders[5]) : Vec3.Zero;
        Vec3 suuv = ders.Length >= 9 ? RhinoEdgeSampler.ToVec3(ders[6]) : Vec3.Zero;
        Vec3 suvv = ders.Length >= 9 ? RhinoEdgeSampler.ToVec3(ders[7]) : Vec3.Zero;
        Vec3 svvv = ders.Length >= 9 ? RhinoEdgeSampler.ToVec3(ders[8]) : Vec3.Zero;

        Vec3 normal = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);
        if (faceOrientationReversed)
            normal = -normal;

        Vec3 edgeTan = edgeTangentHint.HasValue && edgeTangentHint.Value.LengthSquared > 1e-12
            ? edgeTangentHint.Value
            : su.UnitizeOrDefault(sv.UnitizeOrDefault(Vec3.XAxis));

        Vec3 outwardCross = inputApproachTangent.ProjectOntoPlane(normal);
        if (!outwardCross.TryUnitize(out outwardCross))
        {
            outwardCross = Vec3.Cross(normal, edgeTan).UnitizeOrDefault(Vec3.YAxis);
        }

        frame = SurfaceDifferentialFrame.FromPartials(
            su, sv, suu, suv, svv, suuu, suuv, suvv, svvv,
            edgeTan, outwardCross, orientedNormal: normal);
        return true;
    }

    public void Dispose()
    {
        FullMasterCurve?.Dispose();
        MasterBrep?.Dispose();
    }
}

/// <summary>
/// Translates Rhino document curves, Brep edges, isoparms, and surface interiors to/from
/// pure-Core Curve Align representations without mutating document geometry.
/// </summary>
public static class CurveAlignGeometryBridge
{
    private const double EndpointSnapTolerance = 1e-3;

    public static Point3d[] ExtractControlPointArray(BSplineCurveData data)
    {
        ArgumentNullException.ThrowIfNull(data);
        var pts = new Point3d[data.Count];
        for (int i = 0; i < data.Count; i++)
            pts[i] = RhinoEdgeSampler.ToPoint3d(data.ControlPoints[i]);
        return pts;
    }

    public static bool TryResolveInputCurve(
        RhinoDoc doc,
        ObjRef inputRef,
        out CurveAlignInputInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (doc is null)
        {
            error = "Active Rhino document is null.";
            return false;
        }

        if (inputRef is null)
        {
            error = "Input curve reference is null.";
            return false;
        }

        if (inputRef.Edge() is not null || inputRef.Trim() is not null)
        {
            error = "Input must be a standalone curve, not a Brep edge. To align a surface edge, use Surface Align.";
            return false;
        }

        var rhObj = doc.Objects.FindId(inputRef.ObjectId);
        if (rhObj is null || rhObj.IsDeleted || rhObj.Geometry is not Curve curve)
        {
            error = "Selected input object is not a valid curve.";
            return false;
        }

        if (curve.IsClosed)
        {
            error = "Closed curves cannot be aligned by endpoint. Open or split the curve first.";
            return false;
        }

        bool alignAtEnd = DetermineAlignAtEnd(curve, inputRef);
        return TryResolveInputCurve(doc, inputRef.ObjectId, alignAtEnd, out info, out error);
    }

    public static bool TryResolveInputCurve(
        RhinoDoc doc,
        Guid objectId,
        bool alignAtEnd,
        out CurveAlignInputInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (doc is null)
        {
            error = "Active Rhino document is null.";
            return false;
        }

        var rhObj = doc.Objects.FindId(objectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Input curve object could not be found in the document.";
            return false;
        }

        if (rhObj.Geometry is not Curve curve || !curve.IsValid)
        {
            error = "Input object is not a valid curve.";
            return false;
        }

        if (curve.IsClosed)
        {
            error = "Closed curves cannot be aligned by endpoint. Open or split the curve first.";
            return false;
        }

        NurbsCurve? nurbs = curve.ToNurbsCurve();
        if (nurbs is null || !nurbs.IsValid)
        {
            nurbs?.Dispose();
            error = "Failed to convert input curve to NURBS representation.";
            return false;
        }

        try
        {
            BSplineCurveData coreCurve = RhinoCurveBuilder.FromNurbsCurve(nurbs);
            Point3d[] origCps = ExtractControlPointArray(coreCurve);

            info = new CurveAlignInputInfo
            {
                ObjectId = objectId,
                AlignAtEnd = alignAtEnd,
                OriginalNurbs = nurbs,
                CoreCurve = coreCurve,
                OriginalControlPoints = origCps
            };
            nurbs = null; // Ownership transferred.
            return true;
        }
        catch (Exception ex)
        {
            error = $"Failed to extract NURBS curve data: {ex.Message}";
            return false;
        }
        finally
        {
            nurbs?.Dispose();
        }
    }

    public static bool TryResolveInputFromSnapshot(
        Guid objectId,
        bool alignAtEnd,
        BSplineCurveData baseCoreSnapshot,
        out CurveAlignInputInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (baseCoreSnapshot is null)
        {
            error = "Base curve snapshot cannot be null.";
            return false;
        }

        NurbsCurve? nurbs = null;
        try
        {
            nurbs = RhinoCurveBuilder.ToNurbsCurve(baseCoreSnapshot);
            if (!nurbs.IsValid)
            {
                error = "Failed to reconstruct NURBS curve from base snapshot.";
                return false;
            }

            BSplineCurveData clonedCore = new()
            {
                Degree = baseCoreSnapshot.Degree,
                Knots = (double[])baseCoreSnapshot.Knots.Clone(),
                ControlPoints = (Vec3[])baseCoreSnapshot.ControlPoints.Clone(),
                Weights = baseCoreSnapshot.Weights is not null ? (double[])baseCoreSnapshot.Weights.Clone() : null
            };

            info = new CurveAlignInputInfo
            {
                ObjectId = objectId,
                AlignAtEnd = alignAtEnd,
                OriginalNurbs = nurbs,
                CoreCurve = clonedCore,
                OriginalControlPoints = ExtractControlPointArray(clonedCore)
            };
            nurbs = null; // Ownership transferred.
            return true;
        }
        catch (Exception ex)
        {
            error = $"Failed to restore input curve from snapshot: {ex.Message}";
            return false;
        }
        finally
        {
            nurbs?.Dispose();
        }
    }

    public static bool TryBuildMasterContext(
        RhinoDoc doc,
        CurveAlignMasterSpec masterSpec,
        CurveAlignInputInfo inputInfo,
        out CurveAlignMasterContext? masterContext,
        out string error)
    {
        masterContext = null;
        error = string.Empty;

        if (doc is null)
        {
            error = "Active Rhino document is null.";
            return false;
        }

        if (masterSpec is null)
        {
            error = "Master specification cannot be null.";
            return false;
        }

        if (inputInfo is null)
        {
            error = "Input curve info cannot be null.";
            return false;
        }

        Point3d inputEndpoint = inputInfo.AlignAtEnd
            ? inputInfo.OriginalNurbs.PointAtEnd
            : inputInfo.OriginalNurbs.PointAtStart;

        Vector3d inputDepartureTan = EvaluateInputDepartureTangent(inputInfo);

        if (masterSpec.Kind == CurveAlignMasterKind.SurfaceInterior)
            return TryBuildSurfaceInteriorContext(doc, masterSpec, inputEndpoint, out masterContext, out error);

        if (masterSpec.IsIsoparm && masterSpec.Isoparm.HasValue)
            return TryBuildIsoparmContext(doc, masterSpec.Isoparm.Value, inputEndpoint, out masterContext, out error);

        if (!masterSpec.Segment.HasValue)
        {
            error = "Master specification has no curve, edge, isoparm, or surface reference.";
            return false;
        }

        return TryBuildSegmentContext(doc, masterSpec.Segment.Value, inputEndpoint, inputDepartureTan, out masterContext, out error);
    }

    private static bool TryBuildSurfaceInteriorContext(
        RhinoDoc doc,
        CurveAlignMasterSpec masterSpec,
        Point3d inputEndpoint,
        out CurveAlignMasterContext? masterContext,
        out string error)
    {
        masterContext = null;
        error = string.Empty;

        Guid surfId = masterSpec.SurfaceObjectId != Guid.Empty
            ? masterSpec.SurfaceObjectId
            : (masterSpec.Segment?.ObjectId ?? Guid.Empty);

        var rhObj = doc.Objects.FindId(surfId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Master surface object could not be found in the document.";
            return false;
        }

        if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? rawBrep, out bool ownsRaw) || rawBrep is null)
        {
            error = "Master surface target must be a surface or Brep.";
            return false;
        }

        Brep? ownedBrep = ownsRaw ? rawBrep : rawBrep.DuplicateBrep();
        if (ownedBrep is null || ownedBrep.Faces.Count == 0)
        {
            ownedBrep?.Dispose();
            error = "Master surface Brep has no valid faces.";
            return false;
        }

        try
        {
            int faceIdx = masterSpec.SurfaceFaceIndex >= 0 && masterSpec.SurfaceFaceIndex < ownedBrep.Faces.Count
                ? masterSpec.SurfaceFaceIndex
                : 0;

            double sugU = System.Math.Clamp(masterSpec.InitialNormalizedU, 0.0, 1.0);
            double sugV = System.Math.Clamp(masterSpec.InitialNormalizedV, 0.0, 1.0);

            // If spec kept default (0.5, 0.5) and input endpoint projects cleanly onto the surface,
            // keep spec's initial pick if explicitly set; otherwise project only when uninitialized.
            BrepFace face = ownedBrep.Faces[faceIdx];
            Surface surf = face.UnderlyingSurface();
            if (!double.IsFinite(sugU) || !double.IsFinite(sugV))
            {
                if (surf.ClosestPoint(inputEndpoint, out double u, out double v))
                {
                    sugU = CurveAlignMasterSpec.NormalizeInInterval(surf.Domain(0), u);
                    sugV = CurveAlignMasterSpec.NormalizeInInterval(surf.Domain(1), v);
                }
                else
                {
                    sugU = 0.5;
                    sugV = 0.5;
                }
            }

            masterContext = new CurveAlignMasterContext
            {
                Kind = CurveAlignMasterKind.SurfaceInterior,
                FullMasterCurve = null,
                MasterBrep = ownedBrep,
                MasterFaceIndex = faceIdx,
                UseArcLengthAttach = false,
                SuggestedAttachPoint = 0.0,
                SuggestedSurfaceU = sugU,
                SuggestedSurfaceV = sugV,
                HasSurface = true
            };
            ownedBrep = null; // Ownership transferred.
            return true;
        }
        finally
        {
            ownedBrep?.Dispose();
        }
    }

    private static bool TryBuildIsoparmContext(
        RhinoDoc doc,
        AlignMasterIsoparmSpec isoSpec,
        Point3d inputEndpoint,
        out CurveAlignMasterContext? masterContext,
        out string error)
    {
        masterContext = null;
        error = string.Empty;

        var rhObj = doc.Objects.FindId(isoSpec.SurfaceObjectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Master isoparm surface object could not be found in the document.";
            return false;
        }

        if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? rawBrep, out bool ownsRaw) || rawBrep is null)
        {
            error = "Master isoparm target must be a surface or Brep.";
            return false;
        }

        Brep? ownedBrep = ownsRaw ? rawBrep : rawBrep.DuplicateBrep();
        Curve? isoCurve = null;
        try
        {
            if (ownedBrep is null || ownedBrep.Faces.Count == 0)
            {
                error = "Master surface Brep has no valid faces.";
                return false;
            }

            int faceIdx = System.Math.Clamp(isoSpec.FaceIndex, 0, ownedBrep.Faces.Count - 1);
            Surface surf = ownedBrep.Faces[faceIdx].UnderlyingSurface();
            int isoDir = isoSpec.IsoDirection == 1 ? 1 : 0;
            Interval constDom = surf.Domain(1 - isoDir);
            double constParam = constDom.ParameterAt(System.Math.Clamp(isoSpec.NormalizedConstantParam, 0.0, 1.0));

            isoCurve = surf.IsoCurve(isoDir, constParam);
            if (isoCurve is null || !isoCurve.IsValid || isoCurve.GetLength() <= 1e-7)
            {
                error = "Failed to extract a non-degenerate isoparm curve on the master surface.";
                return false;
            }

            if (isoSpec.ReverseDirection)
                isoCurve.Reverse();
            isoCurve.Domain = new Interval(0.0, 1.0);

            double suggestedAttach = ComputeSuggestedAttachPoint(isoCurve, inputEndpoint, useArcLength: false);
            double sugU = 0.5, sugV = 0.5;
            Point3d attachPt = isoCurve.PointAt(CurveAlignMasterContext.ResolveCurveParameter(isoCurve, suggestedAttach, false));
            if (surf.ClosestPoint(attachPt, out double u, out double v))
            {
                sugU = CurveAlignMasterSpec.NormalizeInInterval(surf.Domain(0), u);
                sugV = CurveAlignMasterSpec.NormalizeInInterval(surf.Domain(1), v);
            }

            masterContext = new CurveAlignMasterContext
            {
                Kind = CurveAlignMasterKind.SurfaceEdgeOrIsoparm,
                FullMasterCurve = isoCurve,
                MasterBrep = ownedBrep,
                MasterFaceIndex = faceIdx,
                UseArcLengthAttach = false,
                SuggestedAttachPoint = suggestedAttach,
                SuggestedSurfaceU = sugU,
                SuggestedSurfaceV = sugV,
                HasSurface = true
            };
            isoCurve = null;
            ownedBrep = null;
            return true;
        }
        finally
        {
            isoCurve?.Dispose();
            ownedBrep?.Dispose();
        }
    }

    private static bool TryBuildSegmentContext(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        Point3d inputEndpoint,
        Vector3d inputDepartureTan,
        out CurveAlignMasterContext? masterContext,
        out string error)
    {
        masterContext = null;
        error = string.Empty;

        var rhObj = doc.Objects.FindId(seg.ObjectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Master object could not be found in the document.";
            return false;
        }

        // Case 1: Brep Edge on a Surface / Polysurface.
        if (seg.EdgeIndex >= 0 && RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? rawBrep, out bool ownsRaw) && rawBrep is not null)
        {
            Brep? ownedBrep = ownsRaw ? rawBrep : rawBrep.DuplicateBrep();
            Curve? edgeCurve = null;
            try
            {
                if (ownedBrep is null || seg.EdgeIndex >= ownedBrep.Edges.Count)
                {
                    error = $"Master edge index {seg.EdgeIndex} is out of range.";
                    return false;
                }

                BrepEdge edge = ownedBrep.Edges[seg.EdgeIndex];
                edgeCurve = edge.DuplicateCurve();
                if (edgeCurve is null || !edgeCurve.IsValid || edgeCurve.GetLength() <= 1e-7)
                {
                    error = "Master edge curve is degenerate.";
                    return false;
                }

                bool useArcLen = edgeCurve is PolyCurve;
                edgeCurve.Domain = new Interval(0.0, 1.0);

                double suggestedAttach = ComputeSuggestedAttachPoint(edgeCurve, inputEndpoint, useArcLen);
                Point3d attachPt = edgeCurve.PointAt(CurveAlignMasterContext.ResolveCurveParameter(edgeCurve, suggestedAttach, useArcLen));

                int faceIdx = ResolveMasterEdgeFaceIndex(ownedBrep, edge, seg.FaceIndex, attachPt, inputDepartureTan);
                bool hasSurf = faceIdx >= 0 && faceIdx < ownedBrep.Faces.Count;
                double sugU = 0.5, sugV = 0.5;
                if (hasSurf)
                {
                    Surface surf = ownedBrep.Faces[faceIdx].UnderlyingSurface();
                    if (surf.ClosestPoint(attachPt, out double u, out double v))
                    {
                        sugU = CurveAlignMasterSpec.NormalizeInInterval(surf.Domain(0), u);
                        sugV = CurveAlignMasterSpec.NormalizeInInterval(surf.Domain(1), v);
                    }
                }

                masterContext = new CurveAlignMasterContext
                {
                    Kind = CurveAlignMasterKind.SurfaceEdgeOrIsoparm,
                    FullMasterCurve = edgeCurve,
                    MasterBrep = hasSurf ? ownedBrep : null,
                    MasterFaceIndex = hasSurf ? faceIdx : -1,
                    UseArcLengthAttach = useArcLen,
                    SuggestedAttachPoint = suggestedAttach,
                    SuggestedSurfaceU = sugU,
                    SuggestedSurfaceV = sugV,
                    HasSurface = hasSurf
                };
                edgeCurve = null;
                if (hasSurf) ownedBrep = null;
                return true;
            }
            finally
            {
                edgeCurve?.Dispose();
                ownedBrep?.Dispose();
            }
        }

        // Case 2: Standalone Curve (or Curve-on-Surface when SupportObjectId is provided).
        if (rhObj.Geometry is Curve srcCurve && srcCurve.IsValid)
        {
            Curve? masterCurve = srcCurve.DuplicateCurve();
            Brep? supportBrep = null;
            try
            {
                if (masterCurve is null || masterCurve.GetLength() <= 1e-7)
                {
                    error = "Master curve is degenerate.";
                    return false;
                }

                bool useArcLen = masterCurve is PolyCurve;
                masterCurve.Domain = new Interval(0.0, 1.0);
                double suggestedAttach = ComputeSuggestedAttachPoint(masterCurve, inputEndpoint, useArcLen);

                int supportFaceIdx = -1;
                bool hasSupportSurf = false;
                double sugU = 0.5, sugV = 0.5;

                if (seg.SupportObjectId != Guid.Empty)
                {
                    var supObj = doc.Objects.FindId(seg.SupportObjectId);
                    if (supObj is not null && !supObj.IsDeleted &&
                        RhinoEdgeSampler.TryResolveBrep(supObj.Geometry, out Brep? rawSup, out bool ownsSup) && rawSup is not null)
                    {
                        supportBrep = ownsSup ? rawSup : rawSup.DuplicateBrep();
                        if (supportBrep is not null && supportBrep.Faces.Count > 0)
                        {
                            supportFaceIdx = seg.SupportFaceIndex >= 0 && seg.SupportFaceIndex < supportBrep.Faces.Count
                                ? seg.SupportFaceIndex
                                : 0;
                            hasSupportSurf = true;
                            Point3d attachPt = masterCurve.PointAt(CurveAlignMasterContext.ResolveCurveParameter(masterCurve, suggestedAttach, useArcLen));
                            Surface surf = supportBrep.Faces[supportFaceIdx].UnderlyingSurface();
                            if (surf.ClosestPoint(attachPt, out double u, out double v))
                            {
                                sugU = CurveAlignMasterSpec.NormalizeInInterval(surf.Domain(0), u);
                                sugV = CurveAlignMasterSpec.NormalizeInInterval(surf.Domain(1), v);
                            }
                        }
                    }
                }

                masterContext = new CurveAlignMasterContext
                {
                    Kind = hasSupportSurf ? CurveAlignMasterKind.SurfaceEdgeOrIsoparm : CurveAlignMasterKind.Curve,
                    FullMasterCurve = masterCurve,
                    MasterBrep = hasSupportSurf ? supportBrep : null,
                    MasterFaceIndex = hasSupportSurf ? supportFaceIdx : -1,
                    UseArcLengthAttach = useArcLen,
                    SuggestedAttachPoint = suggestedAttach,
                    SuggestedSurfaceU = sugU,
                    SuggestedSurfaceV = sugV,
                    HasSurface = hasSupportSurf
                };
                masterCurve = null;
                if (hasSupportSurf) supportBrep = null;
                return true;
            }
            finally
            {
                masterCurve?.Dispose();
                supportBrep?.Dispose();
            }
        }

        error = "Master target must be a valid curve, surface edge, isoparm, or surface.";
        return false;
    }

    private static bool DetermineAlignAtEnd(Curve curve, ObjRef inputRef)
    {
        Point3d selPt = inputRef.SelectionPoint();
        if (selPt.IsValid)
        {
            double dStart = selPt.DistanceTo(curve.PointAtStart);
            double dEnd = selPt.DistanceTo(curve.PointAtEnd);
            return dEnd < dStart;
        }

        if (inputRef.CurveParameter(out double t) is not null)
        {
            Interval dom = curve.Domain;
            double norm = CurveAlignMasterSpec.NormalizeInInterval(dom, t);
            return norm >= 0.5;
        }

        return false;
    }

    private static Vector3d EvaluateInputDepartureTangent(CurveAlignInputInfo inputInfo)
    {
        NurbsCurve nc = inputInfo.OriginalNurbs;
        if (inputInfo.AlignAtEnd)
        {
            Vector3d tEnd = nc.TangentAtEnd;
            if (tEnd.Unitize())
                return -tEnd; // Departing inward from the End endpoint.
        }
        else
        {
            Vector3d tStart = nc.TangentAtStart;
            if (tStart.Unitize())
                return tStart;
        }

        return Vector3d.XAxis;
    }

    private static double ComputeSuggestedAttachPoint(Curve masterCurve, Point3d inputEndpoint, bool useArcLength)
    {
        if (!inputEndpoint.IsValid)
            return 0.0;

        double len = masterCurve.GetLength();
        double snapDist = System.Math.Max(len * EndpointSnapTolerance, 1e-4);

        double dStart = inputEndpoint.DistanceTo(masterCurve.PointAtStart);
        double dEnd = inputEndpoint.DistanceTo(masterCurve.PointAtEnd);

        if (dStart <= snapDist && dStart <= dEnd)
            return 0.0;
        if (dEnd <= snapDist)
            return 1.0;

        if (!masterCurve.ClosestPoint(inputEndpoint, out double t))
            return dEnd < dStart ? 1.0 : 0.0;

        double norm;
        if (useArcLength && len > 1e-9)
        {
            double subLen = masterCurve.GetLength(new Interval(masterCurve.Domain.Min, t));
            norm = System.Math.Clamp(subLen / len, 0.0, 1.0);
        }
        else
        {
            norm = CurveAlignMasterSpec.NormalizeInInterval(masterCurve.Domain, t);
        }

        if (norm <= EndpointSnapTolerance)
            return 0.0;
        if (norm >= 1.0 - EndpointSnapTolerance)
            return 1.0;
        return norm;
    }

    private static int ResolveMasterEdgeFaceIndex(
        Brep brep,
        BrepEdge edge,
        int preferredFaceIndex,
        Point3d attachPt,
        Vector3d inputDepartureTan)
    {
        if (preferredFaceIndex >= 0 && preferredFaceIndex < brep.Faces.Count)
            return preferredFaceIndex;

        int[] adj = edge.AdjacentFaces();
        if (adj.Length == 0)
            return -1;
        if (adj.Length == 1)
            return adj[0];

        int bestFace = adj[0];
        double bestScore = double.NegativeInfinity;

        foreach (int fIdx in adj)
        {
            if (fIdx < 0 || fIdx >= brep.Faces.Count)
                continue;

            BrepFace face = brep.Faces[fIdx];
            Surface surf = face.UnderlyingSurface();
            if (!surf.ClosestPoint(attachPt, out double u, out double v))
                continue;

            Vector3d n = surf.NormalAt(u, v);
            if (!n.Unitize()) continue;
            if (face.OrientationIsReversed) n.Reverse();

            // Prefer the face whose tangent plane aligns best with the input curve's departure tangent.
            Vector3d proj = inputDepartureTan - n * Vector3d.Multiply(inputDepartureTan, n);
            double score = proj.Length;
            if (score > bestScore)
            {
                bestScore = score;
                bestFace = fIdx;
            }
        }

        return bestFace;
    }
}
