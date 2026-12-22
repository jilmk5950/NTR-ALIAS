using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.SymmetricModeling;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// <see cref="IFeatureHistoryHandler"/> for <c>FreeformSymmetricModeling</c>.
/// Maintains always-on bidirectional CV mirroring when the user edits a symmetric curve or surface
/// via Rhino's native tools (PointsOn, Gumball, Move, Scale, Rebuild, ChangeDegree), transforms the
/// object's unique symmetry plane on whole-object rigid motion when <c>PlaneFollowsObject</c> is enabled,
/// tracks picked reference planes via parent-change cascades, and cleans up on <c>_HistoryPurge</c>.
/// </summary>
public sealed class SymmetricModelingHistoryHandler : IFeatureHistoryHandler
{
    public string DictionaryKey => SymmetricModelingDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface | ObjectType.Curve;

    public bool HandlesObject(RhinoObject obj) =>
        SymmetricModelingDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) => false;

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!SymmetricModelingDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!SymmetricModelingDefinition.TryReadFromObject(obj, out var def) || def is null)
        {
            parentIds = Array.Empty<Guid>();
            return false;
        }

        parentIds = def.CollectParentIds();
        return parentIds.Count > 0;
    }

    public bool TryUpdateForSelfEdit(RhinoDoc doc, RhinoObject obj)
    {
        if (!SymmetricModelingDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);

        // Refresh picked reference plane if applicable.
        SymmetryPlaneSpec plane = ResolveActivePlane(doc, def);
        bool planeFollows = def.Parameters.PlaneFollowsObject && def.Parameters.PlaneMode != SymmetricPlaneMode.PickedPlane;

        if (def.IsCurve)
        {
            if (!SymmetricModelingSolveService.TryExtractCurveData(obj, out BSplineCurveData? currCrv, out _) || currCrv is null)
            {
                PurgeMetadata(doc, obj);
                RhinoApp.WriteLine("FreeformSymmetricModeling: Topology change broke symmetry history on 1 curve.");
                return false;
            }

            long currHash = CurveAlignDefinition.ComputeCurveHash(currCrv);
            if (def.LastCommittedGeometryHash != 0 && currHash == def.LastCommittedGeometryHash)
                return false;

            var res = SymmetricModelingSolver.SolveIncrementalCurveEdit(
                def.LastCommittedCurveSnapshot,
                currCrv,
                plane,
                def.Parameters.MasterSide,
                planeFollows,
                tol);

            if (!res.Success || res.Curve is null)
                return false;

            if (res.PlaneTransformedByRigidMove)
            {
                def.Parameters = def.Parameters with
                {
                    CustomPlane = res.ResolvedPlane,
                    HasAxisPoints = false
                };
            }

            // If already symmetric after rigid move or symmetric edit, update snapshot & metadata without replacing geometry.
            if (res.IsAlreadySymmetric)
            {
                UpdateMetadataOnly(doc, obj, def, res.Curve, null, currHash);
                return false;
            }

            return ReplaceCurveInPlace(doc, obj, def, res.Curve);
        }
        else
        {
            if (!SymmetricModelingSolveService.TryExtractSurfaceData(obj, def.FaceIndex, out BSplineSurfaceData? currSrf, out Brep? sourceBrep, out _) || currSrf is null)
            {
                sourceBrep?.Dispose();
                PurgeMetadata(doc, obj);
                RhinoApp.WriteLine("FreeformSymmetricModeling: Topology change broke symmetry history on 1 surface.");
                return false;
            }

            using (sourceBrep)
            {
                long currHash = AlignDefinition.ComputeSurfaceHash(currSrf);
                if (def.LastCommittedGeometryHash != 0 && currHash == def.LastCommittedGeometryHash)
                    return false;

                var res = SymmetricModelingSolver.SolveIncrementalSurfaceEdit(
                    def.LastCommittedSurfaceSnapshot,
                    currSrf,
                    plane,
                    def.ResolvedAxis,
                    def.Parameters.MasterSide,
                    planeFollows,
                    tol);

                if (!res.Success || res.Surface is null)
                    return false;

                def.ResolvedAxis = res.ResolvedAxis;
                if (res.PlaneTransformedByRigidMove)
                {
                    def.Parameters = def.Parameters with
                    {
                        CustomPlane = res.ResolvedPlane,
                        HasAxisPoints = false
                    };
                }

                if (res.IsAlreadySymmetric)
                {
                    UpdateMetadataOnly(doc, obj, def, null, res.Surface, currHash);
                    return false;
                }

                return ReplaceSurfaceInPlace(doc, obj, def, res.Surface, sourceBrep, tol);
            }
        }
    }

    public bool TryUpdateForParentChange(RhinoDoc doc, RhinoObject childObj, HashSet<Guid> changedParentIds)
    {
        if (!SymmetricModelingDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        if (def.Parameters.PlaneMode != SymmetricPlaneMode.PickedPlane ||
            def.PlaneObjectId == Guid.Empty ||
            !changedParentIds.Contains(def.PlaneObjectId))
        {
            return false;
        }

        if (!SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(doc, def.PlaneObjectId, def.PlaneFaceIndex, out SymmetryPlaneSpec livePlane))
            return false;

        def.Parameters = def.Parameters with { CustomPlane = livePlane };
        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);

        if (def.IsCurve)
        {
            if (!SymmetricModelingSolveService.TryExtractCurveData(childObj, out BSplineCurveData? currCrv, out _) || currCrv is null)
                return false;

            var res = SymmetricModelingSolver.SolveInitialCurve(currCrv, livePlane, def.Parameters.MasterSide, tol);
            if (!res.Success || res.Curve is null)
                return false;

            return ReplaceCurveInPlace(doc, childObj, def, res.Curve);
        }
        else
        {
            if (!SymmetricModelingSolveService.TryExtractSurfaceData(childObj, def.FaceIndex, out BSplineSurfaceData? currSrf, out Brep? sourceBrep, out _) || currSrf is null)
            {
                sourceBrep?.Dispose();
                return false;
            }

            using (sourceBrep)
            {
                var axisMode = def.Parameters.SurfaceAxis == SymmetryAxisDirection.Auto
                    ? def.ResolvedAxis
                    : def.Parameters.SurfaceAxis;
                var res = SymmetricModelingSolver.SolveInitialSurface(currSrf, livePlane, axisMode, def.Parameters.MasterSide, tol);
                if (!res.Success || res.Surface is null)
                    return false;

                def.ResolvedAxis = res.ResolvedAxis;
                return ReplaceSurfaceInPlace(doc, childObj, def, res.Surface, sourceBrep, tol);
            }
        }
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        SymmetricModelingDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    private static SymmetryPlaneSpec ResolveActivePlane(RhinoDoc doc, SymmetricModelingDefinition def)
    {
        if (def.Parameters.PlaneMode == SymmetricPlaneMode.PickedPlane &&
            def.PlaneObjectId != Guid.Empty &&
            SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(doc, def.PlaneObjectId, def.PlaneFaceIndex, out SymmetryPlaneSpec livePlane))
        {
            def.Parameters = def.Parameters with { CustomPlane = livePlane };
            return livePlane;
        }

        return def.Parameters.CustomPlane;
    }

    private static void UpdateMetadataOnly(
        RhinoDoc doc,
        RhinoObject obj,
        SymmetricModelingDefinition def,
        BSplineCurveData? curveSnap,
        BSplineSurfaceData? surfaceSnap,
        long hash)
    {
        def.LastCommittedCurveSnapshot = curveSnap is not null ? CurveAlignDefinition.CloneCurveData(curveSnap) : def.LastCommittedCurveSnapshot;
        def.LastCommittedSurfaceSnapshot = surfaceSnap is not null ? AlignDefinition.CloneSurfaceData(surfaceSnap) : def.LastCommittedSurfaceSnapshot;
        def.LastCommittedGeometryHash = hash;

        using var attrs = obj.Attributes.Duplicate();
        def.WriteToAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    private static bool ReplaceCurveInPlace(
        RhinoDoc doc,
        RhinoObject obj,
        SymmetricModelingDefinition def,
        BSplineCurveData solvedCurve)
    {
        using NurbsCurve? nc = RhinoCurveBuilder.ToNurbsCurve(solvedCurve);
        if (nc is null || !nc.IsValid)
            return false;

        Guid objId = obj.Id;
        bool hadGripsOn = obj.GripsOn;
        var preservedModes = obj.GetActiveVisualAnalysisModes();

        def.OwnerObjectId = objId;
        def.LastCommittedCurveSnapshot = CurveAlignDefinition.CloneCurveData(solvedCurve);
        def.LastCommittedGeometryHash = CurveAlignDefinition.ComputeCurveHash(solvedCurve);

        using var attrs = obj.Attributes.Duplicate();
        def.WriteToAttributes(attrs);

        using var objRef = new ObjRef(doc, objId);
        if (!doc.Objects.Replace(objRef, nc))
            return false;

        var replaced = doc.Objects.FindId(objId);
        if (replaced is not null)
        {
            doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
            if (preservedModes is { Length: > 0 })
                LivePreviewObjectHelper.ApplyAnalysisModes(doc, objId, preservedModes);
            if (hadGripsOn)
                replaced.GripsOn = true;
        }

        return true;
    }

    private static bool ReplaceSurfaceInPlace(
        RhinoDoc doc,
        RhinoObject obj,
        SymmetricModelingDefinition def,
        BSplineSurfaceData solvedSurface,
        Brep? sourceBrep,
        double tolerance)
    {
        using Brep? updatedBrep = SymmetricModelingSolveService.BuildCommitBrep(solvedSurface, sourceBrep, def.FaceIndex, tolerance, out _);
        if (updatedBrep is null || !updatedBrep.IsValid)
            return false;

        Guid objId = obj.Id;
        bool hadGripsOn = obj.GripsOn;
        var preservedModes = obj.GetActiveVisualAnalysisModes();

        def.OwnerObjectId = objId;
        def.LastCommittedSurfaceSnapshot = AlignDefinition.CloneSurfaceData(solvedSurface);
        def.LastCommittedGeometryHash = AlignDefinition.ComputeSurfaceHash(solvedSurface);

        using var attrs = obj.Attributes.Duplicate();
        def.WriteToAttributes(attrs);

        using var objRef = new ObjRef(doc, objId);
        if (!doc.Objects.Replace(objRef, updatedBrep))
            return false;

        var replaced = doc.Objects.FindId(objId);
        if (replaced is not null)
        {
            doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
            if (preservedModes is { Length: > 0 })
                LivePreviewObjectHelper.ApplyAnalysisModes(doc, objId, preservedModes);
            if (hadGripsOn)
                replaced.GripsOn = true;
        }

        return true;
    }
}
