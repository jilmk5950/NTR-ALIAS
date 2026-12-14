using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// 3D viewport manipulator anchor frames computed from a solved Symmetry Align result
/// (supports both Surface 3/6/9-handle mode and Curve 1/2/3-handle mode).
/// </summary>
public sealed class SymmetryHandleAnchors
{
    public Point3d ContinuityPillPoint { get; init; }
    public Vector3d ContinuityPillOutwardDir { get; init; }
    public double ActiveEdgeLength { get; init; }

    public SymmetryPlaneSpec ResolvedPlane { get; init; } = SymmetryPlaneSpec.WorldXZ;
    public Vector3d OrientedNormal { get; init; } = Vector3d.YAxis;
    public Point3d PlaneCenter { get; init; }
    public double PlaneHalfExtent { get; init; } = 10.0;

    public AlignScaleArrowAnchor StartTangentArrow { get; init; }
    public AlignScaleArrowAnchor CenterTangentArrow { get; init; }
    public AlignScaleArrowAnchor EndTangentArrow { get; init; }

    public AlignScaleArrowAnchor StartCurvatureArrow { get; init; }
    public AlignScaleArrowAnchor CenterCurvatureArrow { get; init; }
    public AlignScaleArrowAnchor EndCurvatureArrow { get; init; }

    public AlignScaleArrowAnchor StartG3Arrow { get; init; }
    public AlignScaleArrowAnchor CenterG3Arrow { get; init; }
    public AlignScaleArrowAnchor EndG3Arrow { get; init; }

    public Point3d[] AlignedBoundaryPolyline { get; init; } = Array.Empty<Point3d>();
}

/// <summary>
/// Caller-owned output produced by <see cref="SymmetryAlignSolveService.TrySolve"/>,
/// bundling preview and mirrored Rhino geometry, diagnostics, deviation combs, and handle anchors.
/// </summary>
public sealed class SymmetryAlignSolveOutput : IDisposable
{
    public required bool Success { get; init; }
    public required bool IsCurve { get; init; }
    public string? ErrorMessage { get; init; }

    public SymmetrySurfaceSolveResult? SurfaceResult { get; init; }
    public SymmetryCurveSolveResult? CurveResult { get; init; }

    public NurbsSurface? PreviewSurface { get; init; }
    public Brep? PreviewBrep { get; init; }
    public Brep? MirroredBrep { get; init; }

    public NurbsCurve? PreviewCurve { get; init; }
    public NurbsCurve? MirroredCurve { get; init; }

    public DeviationCombStation[] G0CombStations { get; init; } = Array.Empty<DeviationCombStation>();
    public DeviationCombStation[] G1CombStations { get; init; } = Array.Empty<DeviationCombStation>();
    public DeviationCombStation[] G2CombStations { get; init; } = Array.Empty<DeviationCombStation>();
    public DeviationCombStation[] G3CombStations { get; init; } = Array.Empty<DeviationCombStation>();

    public SymmetryHandleAnchors? HandleAnchors { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();

    public DeviationCombStation[] GetActiveCombStations(AlignContinuityCheckType checkType, ContinuityOrder activeContinuity)
    {
        AlignContinuityCheckType resolved = checkType == AlignContinuityCheckType.ToolDefined
            ? activeContinuity switch
            {
                ContinuityOrder.G0 => AlignContinuityCheckType.G0,
                ContinuityOrder.G1 => AlignContinuityCheckType.G1,
                ContinuityOrder.G2 => AlignContinuityCheckType.G2,
                ContinuityOrder.G3 => AlignContinuityCheckType.G3,
                _ => AlignContinuityCheckType.G2
            }
            : checkType;

        return resolved switch
        {
            AlignContinuityCheckType.G0 => G0CombStations,
            AlignContinuityCheckType.G1 => G1CombStations,
            AlignContinuityCheckType.G2 => G2CombStations,
            AlignContinuityCheckType.G3 => G3CombStations,
            _ => G0CombStations
        };
    }

    public void Dispose()
    {
        PreviewSurface?.Dispose();
        PreviewBrep?.Dispose();
        MirroredBrep?.Dispose();
        PreviewCurve?.Dispose();
        MirroredCurve?.Dispose();
    }
}

/// <summary>
/// Stateful Rhino-layer solve service for Symmetry Plane Align (Surface and Curve).
/// Resolves symmetry planes (World XZ/YZ/XY, CPlane, or live PickedPlane document surfaces),
/// runs <see cref="SymmetryAlignSolver"/>, builds preview/mirror/commit geometry, and extracts
/// Plan A scale handle anchors and cross-symmetry deviation combs.
/// </summary>
public sealed class SymmetryAlignSolveService : IDisposable
{
    private const double DefaultG2AliasTolerance = 0.05;
    private const double DefaultG3RateTolerance = 0.02;

    public bool IsCurve { get; private set; }
    public AlignInputSurfaceInfo? SurfaceInputInfo { get; private set; }
    public CurveAlignInputInfo? CurveInputInfo { get; private set; }
    public double ModelAbsoluteTolerance { get; private set; } = 0.001;
    public double ModelAngleToleranceDeg { get; private set; } = 0.1;

    public bool InitializeSurface(RhinoDoc doc, ObjRef inputEdgeRef, out string error)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(inputEdgeRef);

        DisposeInputs();
        IsCurve = false;
        ModelAbsoluteTolerance = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
        ModelAngleToleranceDeg = System.Math.Max(doc.ModelAngleToleranceDegrees, 0.1);

        if (!AlignGeometryBridge.TryResolveInputEdge(doc, inputEdgeRef, out var info, out error) || info is null)
            return false;

        SurfaceInputInfo = info;
        return true;
    }

    public bool InitializeSurfaceFromSnapshot(
        RhinoDoc doc,
        Guid inputObjectId,
        SurfaceBoundarySide side,
        BSplineSurfaceData baseSurface,
        out string error,
        Brep? baseBrepSnapshot = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(baseSurface);

        DisposeInputs();
        IsCurve = false;
        ModelAbsoluteTolerance = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
        ModelAngleToleranceDeg = System.Math.Max(doc.ModelAngleToleranceDegrees, 0.1);

        if (!AlignGeometryBridge.TryResolveInputFromSnapshot(
                doc, inputObjectId, side, baseSurface, baseBrepSnapshot, out var info, out error) || info is null)
        {
            return false;
        }

        SurfaceInputInfo = info;
        return true;
    }

    public bool InitializeCurve(RhinoDoc doc, ObjRef inputCurveRef, out string error)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(inputCurveRef);

        DisposeInputs();
        IsCurve = true;
        ModelAbsoluteTolerance = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
        ModelAngleToleranceDeg = System.Math.Max(doc.ModelAngleToleranceDegrees, 0.1);

        if (!CurveAlignGeometryBridge.TryResolveInputCurve(doc, inputCurveRef, out var info, out error) || info is null)
            return false;

        CurveInputInfo = info;
        return true;
    }

    public bool InitializeCurveFromSnapshot(
        Guid inputObjectId,
        bool alignAtEnd,
        BSplineCurveData baseCurve,
        out string error,
        double modelAbsoluteTolerance = 0.001,
        double modelAngleToleranceDeg = 0.1)
    {
        ArgumentNullException.ThrowIfNull(baseCurve);

        DisposeInputs();
        IsCurve = true;
        ModelAbsoluteTolerance = System.Math.Max(modelAbsoluteTolerance, 1e-6);
        ModelAngleToleranceDeg = System.Math.Max(modelAngleToleranceDeg, 0.1);

        if (!CurveAlignGeometryBridge.TryResolveInputFromSnapshot(
                inputObjectId, alignAtEnd, baseCurve, out var info, out error) || info is null)
        {
            return false;
        }

        CurveInputInfo = info;
        return true;
    }

    /// <summary>
    /// Converts a Rhino <see cref="Plane"/> into a core <see cref="SymmetryPlaneSpec"/>.
    /// </summary>
    public static SymmetryPlaneSpec FromRhinoPlane(Plane plane)
    {
        if (!plane.IsValid)
            return SymmetryPlaneSpec.WorldXZ;

        Vector3d n = plane.ZAxis;
        Vector3d x = plane.XAxis;
        Vector3d y = plane.YAxis;
        if (!n.Unitize() || !x.Unitize() || !y.Unitize())
            return SymmetryPlaneSpec.WorldXZ;

        return new SymmetryPlaneSpec(
            new Vec3(plane.Origin.X, plane.Origin.Y, plane.Origin.Z),
            new Vec3(n.X, n.Y, n.Z),
            new Vec3(x.X, x.Y, x.Z),
            new Vec3(y.X, y.Y, y.Z));
    }

    /// <summary>
    /// Attempts to extract a planar <see cref="SymmetryPlaneSpec"/> from a document Brep face or Surface.
    /// </summary>
    public static bool TryExtractPlaneFromDocumentObject(
        RhinoDoc doc,
        Guid objectId,
        int faceIndex,
        out SymmetryPlaneSpec spec)
    {
        spec = SymmetryPlaneSpec.WorldXZ;
        if (doc is null || objectId == Guid.Empty)
            return false;

        RhinoObject? obj = doc.Objects.FindId(objectId);
        if (obj is null)
            return false;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance * 10.0, 1e-4);

        if (RhinoEdgeSampler.TryResolveBrep(obj.Geometry, out Brep? brep, out bool ownsBrep) && brep is not null)
        {
            try
            {
                if (brep.Faces.Count > 0)
                {
                    int idx = System.Math.Clamp(faceIndex, 0, brep.Faces.Count - 1);
                    if (brep.Faces[idx].TryGetPlane(out Plane facePlane, tol) && facePlane.IsValid)
                    {
                        spec = FromRhinoPlane(facePlane);
                        return true;
                    }
                }
            }
            finally
            {
                if (ownsBrep)
                    brep.Dispose();
            }
        }

        if (obj.Geometry is Surface srf && srf.TryGetPlane(out Plane srfPlane, tol) && srfPlane.IsValid)
        {
            spec = FromRhinoPlane(srfPlane);
            return true;
        }

        return false;
    }

    /// <summary>
    /// Resolves the active <see cref="SymmetryPlaneSpec"/> from the selected <see cref="SymmetryPlaneSource"/>
    /// (live-reading CPlane or picked document plane geometry when applicable).
    /// </summary>
    public static SymmetryPlaneSpec ResolveSymmetryPlane(
        RhinoDoc doc,
        SymmetryAlignParameters parameters,
        Guid planeObjectId,
        int planeFaceIndex)
    {
        return parameters.PlaneSource switch
        {
            SymmetryPlaneSource.WorldXZ => SymmetryPlaneSpec.WorldXZ,
            SymmetryPlaneSource.WorldYZ => SymmetryPlaneSpec.WorldYZ,
            SymmetryPlaneSource.WorldXY => SymmetryPlaneSpec.WorldXY,
            SymmetryPlaneSource.CPlane =>
                doc?.Views?.ActiveView?.ActiveViewport is { } vp && vp.ConstructionPlane().IsValid
                    ? FromRhinoPlane(vp.ConstructionPlane())
                    : parameters.CustomPlane,
            SymmetryPlaneSource.PickedPlane =>
                planeObjectId != Guid.Empty && TryExtractPlaneFromDocumentObject(doc, planeObjectId, planeFaceIndex, out var livePlane)
                    ? livePlane
                    : parameters.CustomPlane,
            _ => SymmetryPlaneSpec.WorldXZ
        };
    }

    public bool TrySolve(
        RhinoDoc doc,
        SymmetryAlignParameters parameters,
        Guid planeObjectId,
        int planeFaceIndex,
        out SymmetryAlignSolveOutput? output)
    {
        output = null;
        if (doc is not null)
        {
            ModelAbsoluteTolerance = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
            ModelAngleToleranceDeg = System.Math.Max(doc.ModelAngleToleranceDegrees, 0.1);
        }

        SymmetryPlaneSpec resolvedPlane = ResolveSymmetryPlane(doc!, parameters, planeObjectId, planeFaceIndex);
        return IsCurve
            ? TrySolveCurve(parameters, resolvedPlane, out output)
            : TrySolveSurface(parameters, resolvedPlane, out output);
    }

    public Brep? BuildCommitBrep(SymmetryAlignSolveOutput output, out string? trimWarning)
    {
        trimWarning = null;
        if (output.SurfaceResult?.Surface is null || SurfaceInputInfo is null)
            return null;

        return AlignGeometryBridge.BuildAlignedBrep(
            output.SurfaceResult.Surface,
            SurfaceInputInfo,
            ModelAbsoluteTolerance,
            out trimWarning);
    }

    public NurbsCurve? BuildCommitCurve(SymmetryAlignSolveOutput output)
    {
        if (output.CurveResult?.Curve is null)
            return null;

        return RhinoCurveBuilder.ToNurbsCurve(output.CurveResult.Curve);
    }

    private bool TrySolveSurface(
        SymmetryAlignParameters parameters,
        SymmetryPlaneSpec resolvedPlane,
        out SymmetryAlignSolveOutput? output)
    {
        output = null;
        if (SurfaceInputInfo is null)
            return false;

        var coreRes = SymmetryAlignSolver.SolveSurface(
            SurfaceInputInfo.CoreSurface,
            SurfaceInputInfo.BoundarySide,
            resolvedPlane,
            parameters);

        if (!coreRes.Success || coreRes.Surface is null)
        {
            output = new SymmetryAlignSolveOutput
            {
                Success = false,
                IsCurve = false,
                ErrorMessage = coreRes.ErrorMessage ?? "Symmetry surface solve failed.",
                SurfaceResult = coreRes,
                Warnings = coreRes.Warnings
            };
            return false;
        }

        NurbsSurface? previewSurface = null;
        Brep? previewBrep = null;
        Brep? mirroredBrep = null;
        try
        {
            previewSurface = AlignGeometryBridge.ToRhinoNurbsSurface(coreRes.Surface);
            previewBrep = AlignGeometryBridge.BuildAlignedBrep(
                coreRes.Surface, SurfaceInputInfo, ModelAbsoluteTolerance, out string? trimWarning);

            if (coreRes.MirroredSurface is not null)
            {
                using NurbsSurface? mirNs = AlignGeometryBridge.ToRhinoNurbsSurface(coreRes.MirroredSurface);
                if (mirNs is not null)
                    mirroredBrep = mirNs.ToBrep();
            }

            var warnings = new List<string>(coreRes.Warnings);
            if (!string.IsNullOrEmpty(trimWarning))
                warnings.Add(trimWarning!);

            DeviationCombStation[] g0 = Array.Empty<DeviationCombStation>();
            DeviationCombStation[] g1 = Array.Empty<DeviationCombStation>();
            DeviationCombStation[] g2 = Array.Empty<DeviationCombStation>();
            DeviationCombStation[] g3 = Array.Empty<DeviationCombStation>();
            if (coreRes.Diagnostics is not null)
            {
                BuildDeviationCombs(
                    coreRes.Diagnostics,
                    ModelAbsoluteTolerance,
                    ModelAngleToleranceDeg,
                    DefaultG2AliasTolerance,
                    DefaultG3RateTolerance,
                    out g0, out g1, out g2, out g3);
            }

            var anchors = BuildSurfaceHandleAnchors(
                coreRes.Surface,
                SurfaceInputInfo.BoundarySide,
                resolvedPlane,
                coreRes.OrientedPlaneNormal,
                parameters,
                coreRes.BaseArmLengths);

            output = new SymmetryAlignSolveOutput
            {
                Success = true,
                IsCurve = false,
                SurfaceResult = coreRes,
                PreviewSurface = previewSurface,
                PreviewBrep = previewBrep,
                MirroredBrep = mirroredBrep,
                G0CombStations = g0,
                G1CombStations = g1,
                G2CombStations = g2,
                G3CombStations = g3,
                HandleAnchors = anchors,
                Warnings = warnings
            };
            return true;
        }
        catch (Exception ex)
        {
            previewSurface?.Dispose();
            previewBrep?.Dispose();
            mirroredBrep?.Dispose();
            output = new SymmetryAlignSolveOutput
            {
                Success = false,
                IsCurve = false,
                ErrorMessage = $"Failed to construct preview surface: {ex.Message}",
                SurfaceResult = coreRes,
                Warnings = coreRes.Warnings
            };
            return false;
        }
    }

    private bool TrySolveCurve(
        SymmetryAlignParameters parameters,
        SymmetryPlaneSpec resolvedPlane,
        out SymmetryAlignSolveOutput? output)
    {
        output = null;
        if (CurveInputInfo is null)
            return false;

        var coreRes = SymmetryAlignSolver.SolveCurve(
            CurveInputInfo.CoreCurve,
            CurveInputInfo.AlignAtEnd,
            resolvedPlane,
            parameters);

        if (!coreRes.Success || coreRes.Curve is null)
        {
            output = new SymmetryAlignSolveOutput
            {
                Success = false,
                IsCurve = true,
                ErrorMessage = coreRes.ErrorMessage ?? "Symmetry curve solve failed.",
                CurveResult = coreRes,
                Warnings = coreRes.Warnings
            };
            return false;
        }

        NurbsCurve? previewCurve = null;
        NurbsCurve? mirroredCurve = null;
        try
        {
            previewCurve = RhinoCurveBuilder.ToNurbsCurve(coreRes.Curve);
            if (coreRes.MirroredCurve is not null)
                mirroredCurve = RhinoCurveBuilder.ToNurbsCurve(coreRes.MirroredCurve);

            var anchors = BuildCurveHandleAnchors(
                coreRes.Curve,
                CurveInputInfo.AlignAtEnd,
                resolvedPlane,
                coreRes.OrientedPlaneNormal,
                parameters,
                coreRes.BaseArmLengths);

            output = new SymmetryAlignSolveOutput
            {
                Success = true,
                IsCurve = true,
                CurveResult = coreRes,
                PreviewCurve = previewCurve,
                MirroredCurve = mirroredCurve,
                HandleAnchors = anchors,
                Warnings = coreRes.Warnings
            };
            return true;
        }
        catch (Exception ex)
        {
            previewCurve?.Dispose();
            mirroredCurve?.Dispose();
            output = new SymmetryAlignSolveOutput
            {
                Success = false,
                IsCurve = true,
                ErrorMessage = $"Failed to construct preview curve: {ex.Message}",
                CurveResult = coreRes,
                Warnings = coreRes.Warnings
            };
            return false;
        }
    }

    private static SymmetryHandleAnchors BuildSurfaceHandleAnchors(
        BSplineSurfaceData srf,
        SurfaceBoundarySide side,
        SymmetryPlaneSpec plane,
        Vec3 orientedNormalCore,
        SymmetryAlignParameters p,
        AlignBaseArmLengths baseArms)
    {
        // Map surface control points into canonical (u=along, v=cross) indexing where v=0 is the aligned edge.
        int nU = side is SurfaceBoundarySide.SouthVMin or SurfaceBoundarySide.NorthVMax ? srf.UCount : srf.VCount;
        int nV = side is SurfaceBoundarySide.SouthVMin or SurfaceBoundarySide.NorthVMax ? srf.VCount : srf.UCount;

        Point3d GetCv(int u, int v)
        {
            Vec3 cp = side switch
            {
                SurfaceBoundarySide.SouthVMin => srf.ControlPoints[u, v],
                SurfaceBoundarySide.NorthVMax => srf.ControlPoints[u, srf.VCount - 1 - v],
                SurfaceBoundarySide.WestUMin => srf.ControlPoints[v, u],
                SurfaceBoundarySide.EastUMax => srf.ControlPoints[srf.UCount - 1 - v, u],
                _ => srf.ControlPoints[u, v]
            };
            return new Point3d(cp.X, cp.Y, cp.Z);
        }

        // Compute boundary polyline & length + bounding box for plane grid centering.
        var boundaryPts = new Point3d[nU];
        double edgeLen = 0.0;
        BoundingBox bbox = BoundingBox.Empty;
        for (int u = 0; u < nU; u++)
        {
            boundaryPts[u] = GetCv(u, 0);
            if (u > 0)
                edgeLen += boundaryPts[u - 1].DistanceTo(boundaryPts[u]);
            for (int v = 0; v < nV; v++)
                bbox.Union(GetCv(u, v));
        }

        if (edgeLen <= 1e-6)
            edgeLen = System.Math.Max(bbox.Diagonal.Length * 0.5, 1.0);

        Vector3d orientedNormal = new(orientedNormalCore.X, orientedNormalCore.Y, orientedNormalCore.Z);
        if (!orientedNormal.Unitize())
            orientedNormal = Vector3d.YAxis;

        Point3d midBoundary = boundaryPts[nU / 2];
        Vec3 projCenter = plane.ProjectPoint(new Vec3(bbox.Center.X, bbox.Center.Y, bbox.Center.Z));
        Point3d planeCenter = new(projCenter.X, projCenter.Y, projCenter.Z);
        double planeHalfExtent = System.Math.Max(bbox.Diagonal.Length * 0.65, edgeLen * 0.75);

        int midU = nU / 2;
        int lastU = nU - 1;

        AlignScaleArrowAnchor MakeRowAnchor(int colU, int rowV, double baseArm, double scale)
        {
            if (rowV >= nV)
                return default;

            Point3d origin = GetCv(colU, rowV - 1);
            Point3d handlePos = GetCv(colU, rowV);
            double arm = System.Math.Max(baseArm, 1e-4);
            return new AlignScaleArrowAnchor(
                HandlePosition: handlePos,
                BaseOrigin: origin,
                ReferenceAxis: orientedNormal,
                BaseArmLength: arm,
                CurrentScale: scale,
                CurrentLength: scale * arm);
        }

        double sTan = p.StartTangentScale;
        double eTan = p.EffectiveEndTangentScale;
        double cTan = 0.5 * (sTan + eTan);

        double sCurv = p.StartCurvatureScale;
        double eCurv = p.EffectiveEndCurvatureScale;
        double cCurv = 0.5 * (sCurv + eCurv);

        double sG3 = p.StartG3Scale;
        double eG3 = p.EffectiveEndG3Scale;
        double cG3 = 0.5 * (sG3 + eG3);

        double midArm01 = 0.5 * (baseArms.StartArm01 + baseArms.EndArm01);
        double midArm12 = 0.5 * (baseArms.StartArm12 + baseArms.EndArm12);
        double midArm23 = 0.5 * (baseArms.StartArm23 + baseArms.EndArm23);

        return new SymmetryHandleAnchors
        {
            ContinuityPillPoint = midBoundary,
            ContinuityPillOutwardDir = -orientedNormal,
            ActiveEdgeLength = edgeLen,
            ResolvedPlane = plane,
            OrientedNormal = orientedNormal,
            PlaneCenter = planeCenter,
            PlaneHalfExtent = planeHalfExtent,
            StartTangentArrow = MakeRowAnchor(0, 1, baseArms.StartArm01, sTan),
            CenterTangentArrow = MakeRowAnchor(midU, 1, midArm01, cTan),
            EndTangentArrow = MakeRowAnchor(lastU, 1, baseArms.EndArm01, eTan),
            StartCurvatureArrow = MakeRowAnchor(0, 2, baseArms.StartArm12, sCurv),
            CenterCurvatureArrow = MakeRowAnchor(midU, 2, midArm12, cCurv),
            EndCurvatureArrow = MakeRowAnchor(lastU, 2, baseArms.EndArm12, eCurv),
            StartG3Arrow = MakeRowAnchor(0, 3, baseArms.StartArm23, sG3),
            CenterG3Arrow = MakeRowAnchor(midU, 3, midArm23, cG3),
            EndG3Arrow = MakeRowAnchor(lastU, 3, baseArms.EndArm23, eG3),
            AlignedBoundaryPolyline = boundaryPts
        };
    }

    private static SymmetryHandleAnchors BuildCurveHandleAnchors(
        BSplineCurveData crv,
        bool alignAtEnd,
        SymmetryPlaneSpec plane,
        Vec3 orientedNormalCore,
        SymmetryAlignParameters p,
        CurveAlignBaseArmLengths baseArms)
    {
        int n = crv.ControlPoints.Length;
        Point3d GetCv(int idx)
        {
            int k = alignAtEnd ? (n - 1 - idx) : idx;
            Vec3 cp = crv.ControlPoints[k];
            return new Point3d(cp.X, cp.Y, cp.Z);
        }

        BoundingBox bbox = BoundingBox.Empty;
        double approxLen = 0.0;
        for (int i = 0; i < n; i++)
        {
            Point3d pt = GetCv(i);
            bbox.Union(pt);
            if (i > 0)
                approxLen += GetCv(i - 1).DistanceTo(pt);
        }
        if (approxLen <= 1e-6)
            approxLen = 10.0;

        Vector3d orientedNormal = new(orientedNormalCore.X, orientedNormalCore.Y, orientedNormalCore.Z);
        if (!orientedNormal.Unitize())
            orientedNormal = Vector3d.YAxis;

        Point3d p0 = GetCv(0);
        Vec3 projCenter = plane.ProjectPoint(new Vec3(bbox.Center.X, bbox.Center.Y, bbox.Center.Z));
        Point3d planeCenter = new(projCenter.X, projCenter.Y, projCenter.Z);
        double planeHalfExtent = System.Math.Max(bbox.Diagonal.Length * 0.65, approxLen * 0.45);

        AlignScaleArrowAnchor MakeCurveAnchor(int cvIdx, double baseArm, double scale)
        {
            if (cvIdx >= n)
                return default;

            Point3d origin = GetCv(cvIdx - 1);
            Point3d handlePos = GetCv(cvIdx);
            double arm = System.Math.Max(baseArm, 1e-4);
            return new AlignScaleArrowAnchor(
                HandlePosition: handlePos,
                BaseOrigin: origin,
                ReferenceAxis: orientedNormal,
                BaseArmLength: arm,
                CurrentScale: scale,
                CurrentLength: scale * arm);
        }

        return new SymmetryHandleAnchors
        {
            ContinuityPillPoint = p0,
            ContinuityPillOutwardDir = -orientedNormal,
            ActiveEdgeLength = approxLen,
            ResolvedPlane = plane,
            OrientedNormal = orientedNormal,
            PlaneCenter = planeCenter,
            PlaneHalfExtent = planeHalfExtent,
            StartTangentArrow = MakeCurveAnchor(1, baseArms.Arm01, p.StartTangentScale),
            StartCurvatureArrow = MakeCurveAnchor(2, baseArms.Arm12, p.StartCurvatureScale),
            StartG3Arrow = MakeCurveAnchor(3, baseArms.Arm23, p.StartG3Scale),
            AlignedBoundaryPolyline = [p0]
        };
    }

    private static void BuildDeviationCombs(
        AlignDiagnosticsResult diag,
        double g0Tol,
        double g1TolDeg,
        double g2AliasTol,
        double g3RateTol,
        out DeviationCombStation[] g0,
        out DeviationCombStation[] g1,
        out DeviationCombStation[] g2,
        out DeviationCombStation[] g3)
    {
        var stations = diag.Stations;
        int n = stations.Length;
        g0 = new DeviationCombStation[n];
        g1 = new DeviationCombStation[n];
        g2 = new DeviationCombStation[n];
        g3 = new DeviationCombStation[n];

        for (int i = 0; i < n; i++)
        {
            var st = stations[i];
            var pos = new Point3d(st.Position.X, st.Position.Y, st.Position.Z);
            var dir = new Vector3d(st.SurfaceNormal.X, st.SurfaceNormal.Y, st.SurfaceNormal.Z);
            if (!dir.Unitize())
                dir = Vector3d.ZAxis;

            g0[i] = new DeviationCombStation(pos, dir, st.PositionError, g0Tol, $"G0: {st.PositionError:F4}");
            g1[i] = new DeviationCombStation(pos, dir, st.TangentAngleDeg, g1TolDeg, $"G1: {st.TangentAngleDeg:F2}°");
            g2[i] = new DeviationCombStation(pos, dir, st.CurvatureAliasError, g2AliasTol, $"G2: {st.CurvatureAliasError:F3}");
            g3[i] = new DeviationCombStation(pos, dir, st.CurvatureRateAbsError, g3RateTol, $"G3: {st.CurvatureRateAbsError:F3}");
        }
    }

    private void DisposeInputs()
    {
        SurfaceInputInfo?.Dispose();
        SurfaceInputInfo = null;
        CurveInputInfo?.Dispose();
        CurveInputInfo = null;
    }

    public void Dispose()
    {
        DisposeInputs();
    }
}
