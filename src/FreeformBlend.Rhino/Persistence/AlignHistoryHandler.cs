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
/// <see cref="IFeatureHistoryHandler"/> implementation for Alias-style Surface Edge Align.
/// Supports both In-Place history (re-solving from the stored pre-align base CV snapshot when Master changes,
/// and breaking/purging history if the user manually edits the aligned surface directly) and KeepOriginal
/// native Rhino <see cref="HistoryRecord"/> replay.
/// </summary>
public sealed class AlignHistoryHandler : IFeatureHistoryHandler
{
    public string DictionaryKey => AlignDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface;

    public bool HandlesObject(RhinoObject obj) =>
        AlignDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        AlignDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool HasBrokenNonNativeHistory(RhinoObject obj)
    {
        if (!AlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory || def.UsesNativeHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return !TryExtractIntactSurfaceBase(obj, def.InputSide, out _);
    }

    /// <summary>
    /// Returns true if <paramref name="obj"/> still has intact Align construction history
    /// eligible for <c>FreeformAlignEdit</c>.
    /// </summary>
    public static bool CanEdit(RhinoObject obj, AlignDefinition def)
    {
        if (obj is null || def is null)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        if (def.UsesNativeHistory)
            return obj.HasHistoryRecord();

        if (!TryExtractIntactSurfaceBase(obj, def.InputSide, out _))
            return false;

        // If user explicitly disabled history, disallow re-edit after direct manual edits so geometry never jumps back.
        if (!def.CreateHistory)
            return !HasDirectGeometryEdit(obj, def);

        return true;
    }

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!AlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory)
            return false;

        // Ignore copied/mirrored/pasted duplicates so they never snap back to the original Master.
        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!AlignDefinition.TryReadFromObject(obj, out var def) || def is null)
        {
            parentIds = Array.Empty<Guid>();
            return false;
        }

        parentIds = def.CollectParentIds();
        return parentIds.Count > 0;
    }

    public bool TryUpdateForSelfEdit(RhinoDoc doc, RhinoObject obj)
    {
        if (!AlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory || def.UsesNativeHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        if (!HasDirectGeometryEdit(obj, def))
            return false;

        if (!TryExtractIntactSurfaceBase(obj, def.InputSide, out BSplineSurfaceData? newBase) || newBase is null)
        {
            PurgeMetadata(doc, obj);
            RhinoApp.WriteLine("FreeformAlign: Topology change broke Align history on 1 surface.");
            return false;
        }

        // Sync Explicit Control structure if user ran Rebuild / ChangeDegree / InsertKnot.
        var p = def.Parameters;
        bool structureChanged = def.BaseSurfaceSnapshot is null
            || def.BaseSurfaceSnapshot.UDegree != newBase.UDegree
            || def.BaseSurfaceSnapshot.VDegree != newBase.VDegree
            || def.BaseSurfaceSnapshot.USpans != newBase.USpans
            || def.BaseSurfaceSnapshot.VSpans != newBase.VSpans;

        // Reset scales to 1.0 and clear CustomCvOffsets because the edited surface already embodies them;
        // otherwise re-solving would multiply existing arm lengths a second time.
        p = p with
        {
            StartTangentScale = 1.0,
            EndTangentScale = 1.0,
            StartCurvatureScale = 1.0,
            EndCurvatureScale = 1.0,
            StartG3Scale = 1.0,
            EndG3Scale = 1.0,
            CustomCvOffsets = null,
            CustomCvGridUCount = 0,
            CustomCvGridVCount = 0
        };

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
        return ReplaceSurfaceChild(doc, obj, def);
    }

    public bool TryUpdateForParentChange(RhinoDoc doc, RhinoObject childObj, HashSet<Guid> changedParentIds)
    {
        if (!AlignDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        if (!def.UsesNativeHistory && !TryExtractIntactSurfaceBase(childObj, def.InputSide, out _))
            return false;

        return ReplaceSurfaceChild(doc, childObj, def);
    }

    private static bool ReplaceSurfaceChild(RhinoDoc doc, RhinoObject childObj, AlignDefinition def)
    {
        if (!TrySolveForHistory(doc, def, childObj, out Brep? updatedBrep, out long newHash) || updatedBrep is null)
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

    /// <summary>
    /// Verifies that <paramref name="rhObj"/> is still a single-face surface whose aligned boundary
    /// (<paramref name="expectedSide"/>) remains an intact natural isoparametric edge (not destroyed by Trim/Split/Join),
    /// and extracts its current underlying NURBS control grid as a new <see cref="BSplineSurfaceData"/>.
    /// </summary>
    internal static bool TryExtractIntactSurfaceBase(
        RhinoObject rhObj,
        SurfaceBoundarySide expectedSide,
        out BSplineSurfaceData? surfaceData)
    {
        surfaceData = null;
        if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
            return false;

        try
        {
            if (brep.Faces.Count != 1)
                return false;

            BrepFace face = brep.Faces[0];
            IsoStatus expectedIso = expectedSide switch
            {
                SurfaceBoundarySide.SouthVMin => IsoStatus.South,
                SurfaceBoundarySide.NorthVMax => IsoStatus.North,
                SurfaceBoundarySide.WestUMin => IsoStatus.West,
                SurfaceBoundarySide.EastUMax => IsoStatus.East,
                _ => IsoStatus.None
            };

            BrepLoop? outerLoop = face.OuterLoop;
            if (outerLoop is null || expectedIso == IsoStatus.None)
                return false;

            int matchingTrimCount = 0;
            foreach (BrepTrim trim in outerLoop.Trims)
            {
                if (trim.IsoStatus == expectedIso && trim.Edge is not null)
                    matchingTrimCount++;
            }

            if (matchingTrimCount != 1)
                return false;

            using NurbsSurface? nurbs = face.UnderlyingSurface()?.ToNurbsSurface();
            if (nurbs is null)
                return false;

            surfaceData = AlignGeometryBridge.ToCoreSurface(nurbs);
            return true;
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

    /// <summary>
    /// Returns true if an In-Place aligned surface has been modified directly outside of Align
    /// (e.g., manual CV sculpting or Rebuild), detected by comparing its current CV fingerprint against
    /// <see cref="AlignDefinition.LastCommittedGeometryHash"/>.
    /// </summary>
    public static bool HasDirectGeometryEdit(RhinoObject rhObj, AlignDefinition def)
    {
        if (def.UsesNativeHistory || def.LastCommittedGeometryHash == 0)
            return false;

        return TryComputeRhinoObjectSurfaceHash(rhObj, def.InputFaceIndex, out long currentHash)
            && currentHash != def.LastCommittedGeometryHash;
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        AlignDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    /// <summary>
    /// Handles Rhino's native <see cref="Rhino.Commands.Command.ReplayHistory"/> callback for KeepOriginal aligned surfaces.
    /// </summary>
    public static bool TryReplayHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (existing.Id == ActiveSessionManager.ActiveEditedObjectId)
        {
            // Never return true without updating result — Rhino deletes un-updated replay results.
            if (existing.Geometry is Brep keepBrep)
            {
                using var copy = keepBrep.DuplicateBrep();
                using var keepAttrs = existing.Attributes.Duplicate();
                if (copy is not null && result.UpdateToBrep(copy, keepAttrs))
                    return true;
            }
            return false;
        }

        if (!AlignDefinition.TryReadFromObject(existing, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        if (!TrySolveForHistory(replay.Document, def, existing, out Brep? updatedBrep, out long newHash) || updatedBrep is null)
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

    /// <summary>
    /// Builds a native Rhino <see cref="HistoryRecord"/> for KeepOriginal Align outputs
    /// (linking both original Input and Master parent IDs). Returns null for InPlace mode because
    /// Rhino's History DAG forbids self-referential parent/child records.
    /// </summary>
    public static HistoryRecord? BuildNativeHistoryRecord(RhinoDoc doc, AlignDefinition def)
    {
        if (!def.CreateHistory ||
            def.Parameters.ModifyMode != AlignModifyMode.KeepOriginal ||
            FreeformAlignCommand.Instance is null)
        {
            return null;
        }

        return BlendHistoryManager.BuildHistoryRecordCore(
            doc,
            FreeformAlignCommand.Instance,
            AlignDefinition.HistoryVersion,
            def.CollectParentIds());
    }

    /// <summary>Converts persisted <see cref="AlignDefinition.MasterSegments"/> into an <see cref="AlignMasterSpec"/>.</summary>
    public static AlignMasterSpec? BuildMasterSpec(AlignDefinition def)
    {
        if (def is null || def.MasterSegments.Count == 0)
            return null;

        var first = def.MasterSegments[0];
        if (first.Kind == AlignMasterKind.ProjectedSurface)
        {
            var targetIds = new List<Guid>(def.MasterSegments.Count);
            var seen = new HashSet<Guid>();
            foreach (var m in def.MasterSegments)
            {
                if (m.ObjectId != Guid.Empty && seen.Add(m.ObjectId))
                    targetIds.Add(m.ObjectId);
            }
            return targetIds.Count > 0 ? AlignMasterSpec.FromProjectedTargets(targetIds) : null;
        }

        if (first.Kind == AlignMasterKind.SurfaceIsoparm)
        {
            return AlignMasterSpec.FromIsoparm(
                first.ObjectId,
                System.Math.Max(0, first.FaceIndex),
                first.IsoDirection == 1 ? 1 : 0,
                first.IsoParam);
        }

        var segments = new List<BoundarySegmentRef>(def.MasterSegments.Count);
        foreach (var m in def.MasterSegments)
        {
            segments.Add(new BoundarySegmentRef(
                m.ObjectId,
                m.EdgeIndex,
                m.FaceIndex,
                m.SupportObjectId,
                m.SupportFaceIndex));
        }

        return AlignMasterSpec.FromSegments(segments, def.CosSupportObjectIds);
    }

    private static bool TrySolveForHistory(
        RhinoDoc doc,
        AlignDefinition def,
        RhinoObject childObj,
        out Brep? updatedBrep,
        out long newHash)
    {
        updatedBrep = null;
        newHash = 0;

        var masterSpec = BuildMasterSpec(def);
        if (masterSpec is null)
            return false;

        using var service = new AlignSolveService();

        bool initialized;
        if (def.Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
            def.InputObjectId != Guid.Empty &&
            def.InputObjectId != childObj.Id &&
            def.InputEdgeIndex >= 0 &&
            doc.Objects.FindId(def.InputObjectId) is not null &&
            AlignGeometryBridge.TryResolveInputEdge(doc, def.InputObjectId, def.InputEdgeIndex, def.InputFaceIndex, out var liveInputInfo, out _) &&
            liveInputInfo is not null)
        {
            using (liveInputInfo)
            {
                initialized = service.InitializeFromSnapshot(
                    doc,
                    def.InputObjectId,
                    liveInputInfo.BoundarySide,
                    liveInputInfo.CoreSurface,
                    masterSpec,
                    out _,
                    baseBrepSnapshot: liveInputInfo.SourceBrep);
            }
        }
        else if (def.BaseSurfaceSnapshot is not null)
        {
            Brep? baseBrep = childObj.Geometry as Brep;
            initialized = service.InitializeFromSnapshot(
                doc,
                def.InputObjectId != Guid.Empty ? def.InputObjectId : childObj.Id,
                def.InputSide,
                def.BaseSurfaceSnapshot,
                masterSpec,
                out _,
                baseBrepSnapshot: baseBrep);
        }
        else
        {
            return false;
        }

        if (!initialized)
            return false;

        Vector3d? resolvedVec = null;
        if (def.Parameters.AlignmentType == SurfaceAlignmentType.Project ||
            (def.Parameters.AlignmentType == SurfaceAlignmentType.Edge && def.Parameters.VectorConstraint))
        {
            if (AlignVectorHelper.TryResolveVector(doc, null, def.Parameters.VectorSpec, out Vector3d vec, preferSavedViewDirection: true))
                resolvedVec = vec;
        }

        if (!service.TrySolve(def.Parameters, resolvedVec, out var output) || output is null || !output.Success)
        {
            output?.Dispose();
            return false;
        }

        using (output)
        {
            updatedBrep = service.BuildCommitGeometry(output, out _);
            if (updatedBrep is null)
                return false;

            newHash = AlignDefinition.ComputeSurfaceHash(output.CoreResult.Surface);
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
            using var nurbs = brep.Faces[idx].UnderlyingSurface().ToNurbsSurface();
            if (nurbs is null)
                return false;

            var core = AlignGeometryBridge.ToCoreSurface(nurbs);
            hash = AlignDefinition.ComputeSurfaceHash(core);
            return true;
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
}
