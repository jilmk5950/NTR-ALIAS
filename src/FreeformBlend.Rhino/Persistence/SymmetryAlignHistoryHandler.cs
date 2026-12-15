using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Commands;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// <see cref="IFeatureHistoryHandler"/> implementation for Symmetry Plane Align (Surface and Curve).
/// Reuses the unified history-break detection, native <see cref="HistoryRecord"/> replay,
/// and managed replace lifecycle shared across Freeform Blend / Align tools.
/// </summary>
public sealed class SymmetryAlignHistoryHandler : IFeatureHistoryHandler
{
    public string DictionaryKey => SymmetryAlignDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface | ObjectType.Curve;

    public bool HandlesObject(RhinoObject obj) =>
        SymmetryAlignDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        SymmetryAlignDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool HasBrokenNonNativeHistory(RhinoObject obj)
    {
        if (!SymmetryAlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory || def.UsesNativeHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return def.IsCurve
            ? !CurveAlignHistoryHandler.TryExtractIntactCurveBase(obj, out _)
            : !AlignHistoryHandler.TryExtractIntactSurfaceBase(obj, def.InputSide, out _);
    }

    /// <summary>
    /// Returns true if <paramref name="obj"/> still has intact Symmetry Align construction history
    /// eligible for Query Edit.
    /// </summary>
    public static bool CanEdit(RhinoObject obj, SymmetryAlignDefinition def)
    {
        if (obj is null || def is null)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        if (def.UsesNativeHistory)
            return obj.HasHistoryRecord();

        bool intact = def.IsCurve
            ? CurveAlignHistoryHandler.TryExtractIntactCurveBase(obj, out _)
            : AlignHistoryHandler.TryExtractIntactSurfaceBase(obj, def.InputSide, out _);
        if (!intact)
            return false;

        if (!def.CreateHistory)
            return !HasDirectGeometryEdit(obj, def);

        return true;
    }

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!SymmetryAlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!SymmetryAlignDefinition.TryReadFromObject(obj, out var def) || def is null)
        {
            parentIds = Array.Empty<Guid>();
            return false;
        }

        parentIds = def.CollectParentIds();
        return parentIds.Count > 0;
    }

    public bool TryUpdateForSelfEdit(RhinoDoc doc, RhinoObject obj)
    {
        if (!SymmetryAlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory || def.UsesNativeHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        if (!HasDirectGeometryEdit(obj, def))
            return false;

        var p = def.Parameters with
        {
            StartTangentScale = 1.0,
            EndTangentScale = 1.0,
            StartCurvatureScale = 1.0,
            EndCurvatureScale = 1.0,
            StartG3Scale = 1.0,
            EndG3Scale = 1.0
        };

        if (def.IsCurve)
        {
            if (!CurveAlignHistoryHandler.TryExtractIntactCurveBase(obj, out BSplineCurveData? newBase) || newBase is null)
            {
                PurgeMetadata(doc, obj);
                RhinoApp.WriteLine("FreeformSymmetryAlign: Topology change broke Symmetry Align history on 1 curve.");
                return false;
            }

            bool structureChanged = def.BaseCurveSnapshot is null
                || def.BaseCurveSnapshot.Degree != newBase.Degree
                || def.BaseCurveSnapshot.Spans != newBase.Spans;

            if (p.ExplicitControl && structureChanged)
            {
                p = p with
                {
                    ExplicitUDegree = newBase.Degree,
                    ExplicitUSpans = newBase.Spans
                };
            }

            def.Parameters = p;
            def.BaseCurveSnapshot = newBase;
            return TryUpdateCurveChild(doc, obj, def);
        }
        else
        {
            if (!AlignHistoryHandler.TryExtractIntactSurfaceBase(obj, def.InputSide, out BSplineSurfaceData? newBase) || newBase is null)
            {
                PurgeMetadata(doc, obj);
                RhinoApp.WriteLine("FreeformSymmetryAlign: Topology change broke Symmetry Align history on 1 surface.");
                return false;
            }

            bool structureChanged = def.BaseSurfaceSnapshot is null
                || def.BaseSurfaceSnapshot.UDegree != newBase.UDegree
                || def.BaseSurfaceSnapshot.VDegree != newBase.VDegree
                || def.BaseSurfaceSnapshot.USpans != newBase.USpans
                || def.BaseSurfaceSnapshot.VSpans != newBase.VSpans;

            if (p.ExplicitControl && structureChanged)
            {
                p = p with
                {
                    ExplicitUDegree = newBase.UDegree,
                    ExplicitVDegree = newBase.VDegree,
                    ExplicitUSpans = newBase.USpans,
                    ExplicitVSpans = newBase.VSpans
                };
            }

            def.Parameters = p;
            def.BaseSurfaceSnapshot = newBase;
            return TryUpdateSurfaceChild(doc, obj, def);
        }
    }

    public bool TryUpdateForParentChange(RhinoDoc doc, RhinoObject childObj, HashSet<Guid> changedParentIds)
    {
        if (!SymmetryAlignDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        if (!def.UsesNativeHistory)
        {
            bool intact = def.IsCurve
                ? CurveAlignHistoryHandler.TryExtractIntactCurveBase(childObj, out _)
                : AlignHistoryHandler.TryExtractIntactSurfaceBase(childObj, def.InputSide, out _);
            if (!intact)
                return false;
        }

        if (def.IsCurve)
            return TryUpdateCurveChild(doc, childObj, def);

        return TryUpdateSurfaceChild(doc, childObj, def);
    }

    private static bool TryUpdateSurfaceChild(RhinoDoc doc, RhinoObject childObj, SymmetryAlignDefinition def)
    {
        if (!TrySolveSurfaceForHistory(doc, def, childObj, out Brep? updatedBrep, out long newHash) || updatedBrep is null)
            return false;

        using (updatedBrep)
        {
            Guid childId = childObj.Id;
            bool hadGripsOn = childObj.GripsOn;
            var preservedModes = childObj.GetActiveVisualAnalysisModes();
            using var attrs = childObj.Attributes.Duplicate();
            def.LastCommittedGeometryHash = newHash;
            def.WriteToAttributes(attrs);

            bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(childObj, keepNativeHistory: def.UsesNativeHistory);
            using var objRef = new ObjRef(doc, childId);
            if (!doc.Objects.Replace(objRef, updatedBrep))
            {
                BlendHistoryManager.RevertPreparedReplace(childObj, preparedCopy);
                return false;
            }

            var replaced = doc.Objects.FindId(childId);
            if (replaced is not null)
            {
                doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                using var h = def.UsesNativeHistory ? BuildNativeHistoryRecord(doc, def) : null;
                BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, h);

                if (preservedModes is { Length: > 0 })
                    LivePreviewObjectHelper.ApplyAnalysisModes(doc, childId, preservedModes);

                if (hadGripsOn)
                    replaced.GripsOn = true;
            }

            return true;
        }
    }

    private static bool TryUpdateCurveChild(RhinoDoc doc, RhinoObject childObj, SymmetryAlignDefinition def)
    {
        if (!TrySolveCurveForHistory(doc, def, childObj, out NurbsCurve? updatedCurve, out long newHash) || updatedCurve is null)
            return false;

        using (updatedCurve)
        {
            Guid childId = childObj.Id;
            bool hadGripsOn = childObj.GripsOn;
            var preservedModes = childObj.GetActiveVisualAnalysisModes();
            using var attrs = childObj.Attributes.Duplicate();
            def.LastCommittedGeometryHash = newHash;
            def.WriteToAttributes(attrs);

            bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(childObj, keepNativeHistory: def.UsesNativeHistory);
            using var objRef = new ObjRef(doc, childId);
            if (!doc.Objects.Replace(objRef, updatedCurve))
            {
                BlendHistoryManager.RevertPreparedReplace(childObj, preparedCopy);
                return false;
            }

            var replaced = doc.Objects.FindId(childId);
            if (replaced is not null)
            {
                doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                using var h = def.UsesNativeHistory ? BuildNativeHistoryRecord(doc, def) : null;
                BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, h);

                if (preservedModes is { Length: > 0 })
                    LivePreviewObjectHelper.ApplyAnalysisModes(doc, childId, preservedModes);

                if (hadGripsOn)
                    replaced.GripsOn = true;
            }

            return true;
        }
    }

    /// <summary>
    /// Detects direct manual edits to an In-Place symmetry-aligned surface or curve by comparing
    /// its current quantized CV/weight fingerprint against <see cref="SymmetryAlignDefinition.LastCommittedGeometryHash"/>.
    /// </summary>
    public static bool HasDirectGeometryEdit(RhinoObject rhObj, SymmetryAlignDefinition def)
    {
        if (def.UsesNativeHistory || def.LastCommittedGeometryHash == 0)
            return false;

        if (def.IsCurve)
        {
            return TryComputeRhinoObjectCurveHash(rhObj, out long curveHash)
                && curveHash != def.LastCommittedGeometryHash;
        }

        return TryComputeRhinoObjectSurfaceHash(rhObj, def.InputFaceIndex, out long srfHash)
            && srfHash != def.LastCommittedGeometryHash;
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        SymmetryAlignDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    /// <summary>
    /// Handles Rhino's native <see cref="Rhino.Commands.Command.ReplayHistory"/> callback
    /// for KeepOriginal Symmetry Align outputs (both Surface and Curve).
    /// </summary>
    public static bool TryReplayHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (!SymmetryAlignDefinition.TryReadFromObject(existing, out var def) || def is null)
            return false;

        if (existing.Id == ActiveSessionManager.ActiveEditedObjectId)
        {
            using var keepAttrs = existing.Attributes.Duplicate();
            if (def.IsCurve && existing.Geometry is Curve keepCrv)
            {
                using var copy = keepCrv.DuplicateCurve();
                if (copy is not null && result.UpdateToCurve(copy, keepAttrs))
                    return true;
            }
            else if (!def.IsCurve && existing.Geometry is Brep keepBrep)
            {
                using var copy = keepBrep.DuplicateBrep();
                if (copy is not null && result.UpdateToBrep(copy, keepAttrs))
                    return true;
            }
            return false;
        }

        if (!def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        if (def.IsCurve)
        {
            if (!TrySolveCurveForHistory(replay.Document, def, existing, out NurbsCurve? updatedCurve, out long newHash) || updatedCurve is null)
                return false;

            using (updatedCurve)
            {
                using var attrs = existing.Attributes.Duplicate();
                def.LastCommittedGeometryHash = newHash;
                def.WriteToAttributes(attrs);
                if (!result.UpdateToCurve(updatedCurve, attrs))
                    return false;

                BlendHistoryManager.MarkReplayedByRhino(replay.Document.RuntimeSerialNumber, existing.Id);
                return true;
            }
        }
        else
        {
            if (!TrySolveSurfaceForHistory(replay.Document, def, existing, out Brep? updatedBrep, out long newHash) || updatedBrep is null)
                return false;

            using (updatedBrep)
            {
                using var attrs = existing.Attributes.Duplicate();
                def.LastCommittedGeometryHash = newHash;
                def.WriteToAttributes(attrs);
                if (!result.UpdateToBrep(updatedBrep, attrs))
                    return false;

                BlendHistoryManager.MarkReplayedByRhino(replay.Document.RuntimeSerialNumber, existing.Id);
                return true;
            }
        }
    }

    /// <summary>
    /// Builds a native Rhino <see cref="HistoryRecord"/> for KeepOriginal Symmetry Align outputs
    /// (linking original Input and optional picked document reference Plane).
    /// Returns null for InPlace mode because Rhino's History DAG forbids self-referential records.
    /// </summary>
    public static HistoryRecord? BuildNativeHistoryRecord(RhinoDoc doc, SymmetryAlignDefinition def)
    {
        if (!def.CreateHistory ||
            def.Parameters.ModifyMode != AlignModifyMode.KeepOriginal ||
            FreeformSymmetryAlignCommand.Instance is null)
        {
            return null;
        }

        var parentIds = def.CollectParentIds();
        if (parentIds.Count == 0)
            return null;

        return BlendHistoryManager.BuildHistoryRecordCore(
            doc,
            FreeformSymmetryAlignCommand.Instance,
            SymmetryAlignDefinition.HistoryVersion,
            parentIds);
    }

    private static bool TrySolveSurfaceForHistory(
        RhinoDoc doc,
        SymmetryAlignDefinition def,
        RhinoObject childObj,
        out Brep? updatedBrep,
        out long newHash)
    {
        updatedBrep = null;
        newHash = 0;

        using var service = new SymmetryAlignSolveService();
        bool initialized = false;

        if (def.Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
            def.InputObjectId != Guid.Empty &&
            def.InputObjectId != childObj.Id &&
            def.InputEdgeIndex >= 0 &&
            doc.Objects.FindId(def.InputObjectId) is not null &&
            AlignGeometryBridge.TryResolveInputEdge(doc, def.InputObjectId, def.InputEdgeIndex, def.InputFaceIndex, out var liveInput, out _) &&
            liveInput is not null)
        {
            using (liveInput)
            {
                initialized = service.InitializeSurfaceFromSnapshot(
                    doc,
                    def.InputObjectId,
                    liveInput.BoundarySide,
                    liveInput.CoreSurface,
                    out _,
                    baseBrepSnapshot: liveInput.SourceBrep);
            }
        }
        else if (def.BaseSurfaceSnapshot is not null)
        {
            initialized = service.InitializeSurfaceFromSnapshot(
                doc,
                def.InputObjectId != Guid.Empty ? def.InputObjectId : childObj.Id,
                def.InputSide,
                def.BaseSurfaceSnapshot,
                out _,
                baseBrepSnapshot: childObj.Geometry as Brep);
        }

        if (!initialized)
            return false;

        // Refresh picked document plane if it moved or rotated.
        var parameters = def.Parameters;
        if (parameters.PlaneSource == SymmetryPlaneSource.PickedPlane &&
            def.PlaneObjectId != Guid.Empty &&
            SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(doc, def.PlaneObjectId, def.PlaneFaceIndex, out SymmetryPlaneSpec livePlane))
        {
            parameters = parameters with { CustomPlane = livePlane };
            def.Parameters = parameters;
        }

        if (!service.TrySolve(doc, parameters, def.PlaneObjectId, def.PlaneFaceIndex, out var output) || output is null || !output.Success)
        {
            output?.Dispose();
            return false;
        }

        using (output)
        {
            updatedBrep = service.BuildCommitBrep(output, out _);
            if (updatedBrep is null || output.SurfaceResult?.Surface is null)
                return false;

            newHash = AlignDefinition.ComputeSurfaceHash(output.SurfaceResult.Surface);
            return true;
        }
    }

    private static bool TrySolveCurveForHistory(
        RhinoDoc doc,
        SymmetryAlignDefinition def,
        RhinoObject childObj,
        out NurbsCurve? updatedCurve,
        out long newHash)
    {
        updatedCurve = null;
        newHash = 0;

        using var service = new SymmetryAlignSolveService();
        bool initialized = false;

        if (def.Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
            def.InputObjectId != Guid.Empty &&
            def.InputObjectId != childObj.Id &&
            doc.Objects.FindId(def.InputObjectId) is not null &&
            CurveAlignGeometryBridge.TryResolveInputCurve(doc, def.InputObjectId, def.AlignAtEnd, out var liveInput, out _) &&
            liveInput is not null)
        {
            using (liveInput)
            {
                initialized = service.InitializeCurveFromSnapshot(
                    def.InputObjectId,
                    def.AlignAtEnd,
                    liveInput.CoreCurve,
                    out _);
            }
        }
        else if (def.BaseCurveSnapshot is not null)
        {
            initialized = service.InitializeCurveFromSnapshot(
                def.InputObjectId != Guid.Empty ? def.InputObjectId : childObj.Id,
                def.AlignAtEnd,
                def.BaseCurveSnapshot,
                out _);
        }

        if (!initialized)
            return false;

        var parameters = def.Parameters;
        if (parameters.PlaneSource == SymmetryPlaneSource.PickedPlane &&
            def.PlaneObjectId != Guid.Empty &&
            SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(doc, def.PlaneObjectId, def.PlaneFaceIndex, out SymmetryPlaneSpec livePlane))
        {
            parameters = parameters with { CustomPlane = livePlane };
            def.Parameters = parameters;
        }

        if (!service.TrySolve(doc, parameters, def.PlaneObjectId, def.PlaneFaceIndex, out var output) || output is null || !output.Success)
        {
            output?.Dispose();
            return false;
        }

        using (output)
        {
            updatedCurve = service.BuildCommitCurve(output);
            if (updatedCurve is null || output.CurveResult?.Curve is null)
                return false;

            newHash = CurveAlignDefinition.ComputeCurveHash(output.CurveResult.Curve);
            return true;
        }
    }

    private static bool TryComputeRhinoObjectSurfaceHash(RhinoObject rhObj, int faceIndex, out long hash)
    {
        hash = 0;
        if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
            return false;

        try
        {
            if (brep.Faces.Count == 0)
                return false;

            int idx = System.Math.Clamp(faceIndex, 0, brep.Faces.Count - 1);
            using NurbsSurface? ns = brep.Faces[idx].UnderlyingSurface()?.ToNurbsSurface();
            if (ns is null)
                return false;

            BSplineSurfaceData data = AlignGeometryBridge.ToCoreSurface(ns);
            hash = AlignDefinition.ComputeSurfaceHash(data);
            return hash != 0;
        }
        catch
        {
            return false;
        }
        finally
        {
            if (ownsBrep)
                brep.Dispose();
        }
    }

    private static bool TryComputeRhinoObjectCurveHash(RhinoObject rhObj, out long hash)
    {
        hash = 0;
        if (rhObj.Geometry is not Curve crv)
            return false;

        using NurbsCurve? nc = crv.ToNurbsCurve();
        if (nc is null)
            return false;

        BSplineCurveData? data = RhinoCurveBuilder.FromNurbsCurve(nc);
        if (data is null)
            return false;

        hash = CurveAlignDefinition.ComputeCurveHash(data);
        return hash != 0;
    }
}
