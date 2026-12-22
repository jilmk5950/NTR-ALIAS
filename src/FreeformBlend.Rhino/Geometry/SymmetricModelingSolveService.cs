using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.SymmetricModeling;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Represents one validated target curve or single-face surface in a Symmetric Modeling session.
/// </summary>
public sealed class SymmetricTargetItem : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required bool IsCurve { get; init; }
    public int FaceIndex { get; init; }
    public BSplineCurveData? OriginalCurve { get; init; }
    public BSplineSurfaceData? OriginalSurface { get; init; }
    public Brep? OriginalBrep { get; init; }

    public void Dispose()
    {
        OriginalBrep?.Dispose();
    }
}

/// <summary>
/// Solved output for a single target curve or surface.
/// </summary>
public sealed class SymmetricSolvedItem : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required bool IsCurve { get; init; }
    public int FaceIndex { get; init; }
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }

    public BSplineCurveData? OriginalCurve { get; init; }
    public BSplineSurfaceData? OriginalSurface { get; init; }
    public BSplineCurveData? SolvedCurve { get; init; }
    public BSplineSurfaceData? SolvedSurface { get; init; }
    public SymmetryAxisDirection ResolvedAxis { get; init; } = SymmetryAxisDirection.U;

    public NurbsCurve? PreviewCurve { get; init; }
    public Brep? PreviewBrep { get; init; }
    public double MaxCvDeviation { get; init; }
    public bool IsAlreadySymmetric { get; init; }
    public bool TrimDropped { get; init; }

    public void Dispose()
    {
        PreviewCurve?.Dispose();
        PreviewBrep?.Dispose();
    }
}

/// <summary>
/// Aggregate batch output for a Symmetric Modeling session (one or more curves/surfaces).
/// </summary>
public sealed class SymmetricModelingBatchOutput : IDisposable
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public SymmetryPlaneSpec ResolvedPlane { get; init; } = SymmetryPlaneSpec.WorldXZ;
    public Point3d PlaneCenter { get; init; } = Point3d.Origin;
    public double PlaneHalfExtent { get; init; } = 10.0;
    public Point3d PillAnchorPoint { get; init; } = Point3d.Unset;
    public double MaxCvDeviation { get; init; }
    public bool AllAlreadySymmetric { get; init; }
    public bool HasAnySurface { get; init; }
    public bool AnyTrimDropped { get; init; }
    public List<SymmetricSolvedItem> Items { get; } = new();

    public void Dispose()
    {
        foreach (var item in Items)
            item.Dispose();
        Items.Clear();
    }
}

/// <summary>
/// Rhino-layer geometry bridge and batch solve service for <c>FreeformSymmetricModeling</c>.
/// Handles multi-object curve/single-face surface extraction, trimmed-surface preservation,
/// symmetry plane resolution, and pre-selected CV grip Master Side detection.
/// </summary>
public sealed class SymmetricModelingSolveService : IDisposable
{
    private readonly List<SymmetricTargetItem> _targets = new();

    public IReadOnlyList<SymmetricTargetItem> Targets => _targets;
    public bool HasAnySurface { get; private set; }
    public double ModelAbsoluteTolerance { get; private set; } = 0.001;

    public bool InitializeTargets(RhinoDoc doc, IEnumerable<Guid> objectIds, out string error)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(objectIds);

        ClearTargets();
        ModelAbsoluteTolerance = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);

        var seen = new HashSet<Guid>();
        var skippedReasons = new List<string>();

        foreach (Guid id in objectIds)
        {
            if (id == Guid.Empty || !seen.Add(id))
                continue;

            var rhObj = doc.Objects.FindId(id);
            if (rhObj is null)
                continue;

            if (rhObj.Geometry is Curve)
            {
                if (TryExtractCurveData(rhObj, out BSplineCurveData? crvData, out string crvErr) && crvData is not null)
                {
                    _targets.Add(new SymmetricTargetItem
                    {
                        ObjectId = id,
                        IsCurve = true,
                        OriginalCurve = crvData
                    });
                }
                else if (!string.IsNullOrWhiteSpace(crvErr))
                {
                    skippedReasons.Add(crvErr);
                }
            }
            else if (rhObj.Geometry is Brep or Surface)
            {
                if (TryExtractSurfaceData(rhObj, 0, out BSplineSurfaceData? srfData, out Brep? sourceBrep, out string srfErr) && srfData is not null)
                {
                    _targets.Add(new SymmetricTargetItem
                    {
                        ObjectId = id,
                        IsCurve = false,
                        FaceIndex = 0,
                        OriginalSurface = srfData,
                        OriginalBrep = sourceBrep
                    });
                    HasAnySurface = true;
                }
                else
                {
                    sourceBrep?.Dispose();
                    if (!string.IsNullOrWhiteSpace(srfErr))
                        skippedReasons.Add(srfErr);
                }
            }
        }

        if (_targets.Count == 0)
        {
            error = skippedReasons.Count > 0
                ? skippedReasons[0]
                : "Select at least one open curve or single-face NURBS surface.";
            return false;
        }

        error = string.Empty;
        return true;
    }

    public bool TrySolveAll(
        RhinoDoc doc,
        SymmetricModelingParameters parameters,
        Guid planeObjectId,
        int planeFaceIndex,
        out SymmetricModelingBatchOutput? output)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(parameters);

        output = null;
        if (_targets.Count == 0)
            return false;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
        ModelAbsoluteTolerance = tol;

        SymmetryPlaneSpec resolvedPlane = ResolvePlane(doc, parameters, planeObjectId, planeFaceIndex);

        var batch = new SymmetricModelingBatchOutput
        {
            Success = true,
            ResolvedPlane = resolvedPlane,
            HasAnySurface = HasAnySurface
        };

        var bbox = BoundingBox.Empty;
        double maxDev = 0.0;
        bool allSymmetric = true;
        bool anyTrimDropped = false;
        int succeeded = 0;

        foreach (var target in _targets)
        {
            if (target.IsCurve && target.OriginalCurve is not null)
            {
                var res = SymmetricModelingSolver.SolveInitialCurve(
                    target.OriginalCurve, resolvedPlane, parameters.MasterSide, tol);

                if (!res.Success || res.Curve is null)
                {
                    batch.Items.Add(new SymmetricSolvedItem
                    {
                        ObjectId = target.ObjectId,
                        IsCurve = true,
                        Success = false,
                        ErrorMessage = res.ErrorMessage
                    });
                    continue;
                }

                NurbsCurve? previewCrv = RhinoCurveBuilder.ToNurbsCurve(res.Curve);
                if (previewCrv is null || !previewCrv.IsValid)
                {
                    previewCrv?.Dispose();
                    batch.Items.Add(new SymmetricSolvedItem
                    {
                        ObjectId = target.ObjectId,
                        IsCurve = true,
                        Success = false,
                        ErrorMessage = "Failed to construct valid symmetric NURBS curve."
                    });
                    continue;
                }

                bbox.Union(previewCrv.GetBoundingBox(true));
                maxDev = System.Math.Max(maxDev, res.MaxCvDeviation);
                if (!res.IsAlreadySymmetric)
                    allSymmetric = false;
                succeeded++;

                batch.Items.Add(new SymmetricSolvedItem
                {
                    ObjectId = target.ObjectId,
                    IsCurve = true,
                    Success = true,
                    OriginalCurve = target.OriginalCurve,
                    SolvedCurve = res.Curve,
                    PreviewCurve = previewCrv,
                    MaxCvDeviation = res.MaxCvDeviation,
                    IsAlreadySymmetric = res.IsAlreadySymmetric
                });
            }
            else if (!target.IsCurve && target.OriginalSurface is not null)
            {
                var res = SymmetricModelingSolver.SolveInitialSurface(
                    target.OriginalSurface, resolvedPlane, parameters.SurfaceAxis, parameters.MasterSide, tol);

                if (!res.Success || res.Surface is null)
                {
                    batch.Items.Add(new SymmetricSolvedItem
                    {
                        ObjectId = target.ObjectId,
                        IsCurve = false,
                        FaceIndex = target.FaceIndex,
                        Success = false,
                        ErrorMessage = res.ErrorMessage
                    });
                    continue;
                }

                Brep? previewBrep = BuildCommitBrep(res.Surface, target.OriginalBrep, target.FaceIndex, tol, out bool trimDropped);
                if (previewBrep is null || !previewBrep.IsValid)
                {
                    previewBrep?.Dispose();
                    batch.Items.Add(new SymmetricSolvedItem
                    {
                        ObjectId = target.ObjectId,
                        IsCurve = false,
                        FaceIndex = target.FaceIndex,
                        Success = false,
                        ErrorMessage = "Failed to construct valid symmetric NURBS surface."
                    });
                    continue;
                }

                bbox.Union(previewBrep.GetBoundingBox(true));
                maxDev = System.Math.Max(maxDev, res.MaxCvDeviation);
                if (!res.IsAlreadySymmetric)
                    allSymmetric = false;
                if (trimDropped)
                    anyTrimDropped = true;
                succeeded++;

                batch.Items.Add(new SymmetricSolvedItem
                {
                    ObjectId = target.ObjectId,
                    IsCurve = false,
                    FaceIndex = target.FaceIndex,
                    Success = true,
                    OriginalSurface = target.OriginalSurface,
                    SolvedSurface = res.Surface,
                    ResolvedAxis = res.ResolvedAxis,
                    PreviewBrep = previewBrep,
                    MaxCvDeviation = res.MaxCvDeviation,
                    IsAlreadySymmetric = res.IsAlreadySymmetric,
                    TrimDropped = trimDropped
                });
            }
        }

        if (succeeded == 0)
        {
            batch.Dispose();
            return false;
        }

        Point3d center = bbox.IsValid ? bbox.Center : ToPoint3d(resolvedPlane.Origin);
        Vec3 projCenter = resolvedPlane.ProjectPoint(ToVec3(center));
        double diag = bbox.IsValid ? bbox.Diagonal.Length : 20.0;
        double halfExtent = System.Math.Max(diag * 0.65, 5.0);

        if (parameters.HasAxisPoints)
        {
            double axisLen = (parameters.AxisPoint2 - parameters.AxisPoint1).Length;
            halfExtent = System.Math.Max(halfExtent, axisLen * 0.65);
        }

        Point3d pillAnchor = ToPoint3d(projCenter);
        if (bbox.IsValid)
        {
            // Place pill slightly above the top-center of the bounding box projected onto the plane.
            var topPt = new Vec3(bbox.Center.X, bbox.Center.Y, bbox.Max.Z);
            pillAnchor = ToPoint3d(resolvedPlane.ProjectPoint(topPt));
        }

        output = new SymmetricModelingBatchOutput
        {
            Success = true,
            ResolvedPlane = resolvedPlane,
            PlaneCenter = ToPoint3d(projCenter),
            PlaneHalfExtent = halfExtent,
            PillAnchorPoint = pillAnchor,
            MaxCvDeviation = maxDev,
            AllAlreadySymmetric = allSymmetric,
            HasAnySurface = HasAnySurface,
            AnyTrimDropped = anyTrimDropped
        };
        output.Items.AddRange(batch.Items);
        batch.Items.Clear();
        batch.Dispose();

        return true;
    }

    /// <summary>
    /// Resolves the active <see cref="SymmetryPlaneSpec"/> from parameters and document state.
    /// </summary>
    public static SymmetryPlaneSpec ResolvePlane(
        RhinoDoc doc,
        SymmetricModelingParameters parameters,
        Guid planeObjectId,
        int planeFaceIndex)
    {
        switch (parameters.PlaneMode)
        {
            case SymmetricPlaneMode.WorldXZ:
                return SymmetryPlaneSpec.WorldXZ;
            case SymmetricPlaneMode.WorldYZ:
                return SymmetryPlaneSpec.WorldYZ;
            case SymmetricPlaneMode.WorldXY:
                return SymmetryPlaneSpec.WorldXY;
            case SymmetricPlaneMode.CPlane:
            {
                var view = doc.Views.ActiveView;
                if (view?.ActiveViewport is not null)
                    return SymmetryAlignSolveService.FromRhinoPlane(view.ActiveViewport.ConstructionPlane());
                return parameters.CustomPlane;
            }
            case SymmetricPlaneMode.PickedPlane:
            {
                if (planeObjectId != Guid.Empty &&
                    SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(doc, planeObjectId, planeFaceIndex, out SymmetryPlaneSpec livePlane))
                {
                    return livePlane;
                }
                return parameters.CustomPlane;
            }
            case SymmetricPlaneMode.TwoPoints:
            case SymmetricPlaneMode.ThreePoints:
            default:
                return parameters.CustomPlane;
        }
    }

    /// <summary>
    /// Extracts an open NURBS curve into <see cref="BSplineCurveData"/>.
    /// Rejects closed/periodic curves with a clear error message.
    /// </summary>
    public static bool TryExtractCurveData(RhinoObject rhObj, out BSplineCurveData? data, out string error)
    {
        data = null;
        error = string.Empty;

        if (rhObj?.Geometry is not Curve crv)
        {
            error = "Selected object is not a curve.";
            return false;
        }

        if (crv.IsClosed)
        {
            error = "Closed curves are not supported; select an open NURBS curve.";
            return false;
        }

        using NurbsCurve? nc = crv.ToNurbsCurve();
        if (nc is null || !nc.IsValid || nc.Points.Count < 2)
        {
            error = "Failed to convert curve to a valid NURBS curve.";
            return false;
        }

        data = RhinoCurveBuilder.FromNurbsCurve(nc);
        if (data is null)
        {
            error = "Failed to extract NURBS curve control points.";
            return false;
        }

        return true;
    }

    /// <summary>
    /// Extracts a single-face Brep or Surface into <see cref="BSplineSurfaceData"/>.
    /// Supports both untrimmed and trimmed single-face surfaces; rejects multi-face polysurfaces.
    /// </summary>
    public static bool TryExtractSurfaceData(
        RhinoObject rhObj,
        int faceIndex,
        out BSplineSurfaceData? data,
        out Brep? sourceBrep,
        out string error)
    {
        data = null;
        sourceBrep = null;
        error = string.Empty;

        if (rhObj is null || !RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
        {
            error = "Selected object is not a valid surface.";
            return false;
        }

        try
        {
            if (brep.Faces.Count != 1)
            {
                error = "Polysurfaces are not supported; select single-face NURBS surfaces.";
                if (ownsBrep)
                    brep.Dispose();
                return false;
            }

            int idx = System.Math.Clamp(faceIndex, 0, brep.Faces.Count - 1);
            using NurbsSurface? ns = brep.Faces[idx].UnderlyingSurface()?.ToNurbsSurface();
            if (ns is null || !ns.IsValid || ns.Points.CountU < 2 || ns.Points.CountV < 2)
            {
                error = "Failed to extract underlying NURBS surface.";
                if (ownsBrep)
                    brep.Dispose();
                return false;
            }

            data = AlignGeometryBridge.ToCoreSurface(ns);
            sourceBrep = ownsBrep ? brep : brep.DuplicateBrep();
            return true;
        }
        catch (Exception ex)
        {
            if (ownsBrep)
                brep.Dispose();
            error = ex.Message;
            return false;
        }
    }

    /// <summary>
    /// Builds a commit-ready <see cref="Brep"/> from <paramref name="solved"/>, preserving trim loops
    /// on single-face trimmed Breps via <c>BrepFace.ChangeSurface</c> + <c>RebuildEdges</c>,
    /// falling back to an untrimmed Brep if the trimmed result becomes invalid.
    /// </summary>
    public static Brep? BuildCommitBrep(
        BSplineSurfaceData solved,
        Brep? sourceBrep,
        int faceIndex,
        double tolerance,
        out bool trimDropped)
    {
        trimDropped = false;
        using NurbsSurface? ns = RhinoSurfaceBuilder.ToNurbsSurface(solved);
        if (ns is null || !ns.IsValid)
            return null;

        if (sourceBrep is not null && sourceBrep.Faces.Count == 1)
        {
            int idx = System.Math.Clamp(faceIndex, 0, sourceBrep.Faces.Count - 1);
            if (!sourceBrep.Faces[idx].IsSurface)
            {
                Brep? dup = sourceBrep.DuplicateBrep();
                if (dup is not null)
                {
                    int surfIdx = dup.AddSurface(ns.Duplicate() as Surface ?? ns);
                    if (surfIdx >= 0 && dup.Faces[idx].ChangeSurface(surfIdx))
                    {
                        dup.Faces[idx].RebuildEdges(System.Math.Max(tolerance, 1e-4), true, true);
                        dup.Compact();
                        if (dup.IsValid)
                            return dup;
                    }
                    dup.Dispose();
                    trimDropped = true;
                }
            }
        }

        return Brep.CreateFromSurface(ns);
    }

    /// <summary>
    /// Detects if the user pre-selected a CV grip on <paramref name="rhObj"/> before launching the tool,
    /// returning the corresponding <see cref="SymmetryMasterSide"/> (matching Alias's pre-picked CV master-side rule).
    /// </summary>
    public static bool TryDetectMasterSideFromSelectedGrips(
        RhinoDoc doc,
        RhinoObject rhObj,
        SymmetryPlaneSpec plane,
        out SymmetryMasterSide masterSide)
    {
        masterSide = SymmetryMasterSide.Start;
        if (doc is null || rhObj is null)
            return false;

        foreach (var sel in doc.Objects.GetSelectedObjects(includeLights: false, includeGrips: true))
        {
            if (sel is not GripObject grip || grip.OwnerId != rhObj.Id)
                continue;

            int gripIdx = grip.Index;
            if (rhObj.Geometry is Curve crv)
            {
                using NurbsCurve? nc = crv.ToNurbsCurve();
                if (nc is not null && nc.Points.Count >= 2 && gripIdx >= 0 && gripIdx < nc.Points.Count)
                {
                    int half = nc.Points.Count / 2;
                    if (gripIdx < half)
                    {
                        masterSide = SymmetryMasterSide.Start;
                        return true;
                    }
                    if (gripIdx >= nc.Points.Count - half)
                    {
                        masterSide = SymmetryMasterSide.End;
                        return true;
                    }
                }
            }
            else if (TryExtractSurfaceData(rhObj, 0, out BSplineSurfaceData? srf, out Brep? tmpBrep, out _) && srf is not null)
            {
                tmpBrep?.Dispose();
                var axis = SymmetricModelingSolver.DetectSurfaceSymmetryAxis(srf, plane);
                int nu = srf.UCount;
                int nv = srf.VCount;
                if (gripIdx >= 0 && gripIdx < nu * nv)
                {
                    int uIdx = gripIdx % nu;
                    int vIdx = gripIdx / nu;
                    int coord = axis == SymmetryAxisDirection.U ? uIdx : vIdx;
                    int count = axis == SymmetryAxisDirection.U ? nu : nv;
                    int half = count / 2;
                    if (coord < half)
                    {
                        masterSide = SymmetryMasterSide.Start;
                        return true;
                    }
                    if (coord >= count - half)
                    {
                        masterSide = SymmetryMasterSide.End;
                        return true;
                    }
                }
            }
        }

        return false;
    }

    public void ClearTargets()
    {
        foreach (var t in _targets)
            t.Dispose();
        _targets.Clear();
        HasAnySurface = false;
    }

    public void Dispose() => ClearTargets();

    public static Point3d ToPoint3d(Vec3 v) => new(v.X, v.Y, v.Z);
    public static Vec3 ToVec3(Point3d p) => new(p.X, p.Y, p.Z);
    public static Vec3 ToVec3(Vector3d v) => new(v.X, v.Y, v.Z);
}
