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
/// <see cref="IFeatureHistoryHandler"/> implementation for Alias-style Curve Align (Curve -> Curve &amp; Curve -> Surface).
/// Supports In-Place history (re-solving from <see cref="CurveAlignDefinition.BaseCurveSnapshot"/> on Master changes
/// while breaking/purging history if the user directly edits the aligned curve) and KeepOriginal native Rhino
/// <see cref="HistoryRecord"/> replay.
/// </summary>
public sealed class CurveAlignHistoryHandler : IFeatureHistoryHandler
{
    public string DictionaryKey => CurveAlignDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Curve;

    public bool HandlesObject(RhinoObject obj) =>
        CurveAlignDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        CurveAlignDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool HasBrokenNonNativeHistory(RhinoObject obj)
    {
        if (!CurveAlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory || def.UsesNativeHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return !TryExtractIntactCurveBase(obj, out _);
    }

    /// <summary>
    /// Returns true if <paramref name="obj"/> still has intact Curve Align construction history
    /// eligible for <c>FreeformAlignEdit</c>.
    /// </summary>
    public static bool CanEdit(RhinoObject obj, CurveAlignDefinition def)
    {
        if (obj is null || def is null)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        if (def.UsesNativeHistory)
            return obj.HasHistoryRecord();

        if (!TryExtractIntactCurveBase(obj, out _))
            return false;

        if (!def.CreateHistory)
            return !HasDirectGeometryEdit(obj, def);

        return true;
    }

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!CurveAlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!CurveAlignDefinition.TryReadFromObject(obj, out var def) || def is null)
        {
            parentIds = Array.Empty<Guid>();
            return false;
        }

        parentIds = def.CollectParentIds();
        return parentIds.Count > 0;
    }

    public bool TryUpdateForSelfEdit(RhinoDoc doc, RhinoObject obj)
    {
        if (!CurveAlignDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory || def.UsesNativeHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        if (!HasDirectGeometryEdit(obj, def))
            return false;

        if (!TryExtractIntactCurveBase(obj, out BSplineCurveData? newBase) || newBase is null)
        {
            PurgeMetadata(doc, obj);
            RhinoApp.WriteLine("FreeformAlign: Topology change broke Align history on 1 curve.");
            return false;
        }

        var p = def.Parameters;
        bool structureChanged = def.BaseCurveSnapshot is null
            || def.BaseCurveSnapshot.Degree != newBase.Degree
            || def.BaseCurveSnapshot.Spans != newBase.Spans;

        p = p with
        {
            TangentScale = 1.0,
            CurvatureScale = 1.0,
            G3Scale = 1.0
        };

        if (p.ExplicitControl && structureChanged)
        {
            p = p with
            {
                ExplicitDegree = newBase.Degree,
                ExplicitSpans = newBase.Spans
            };
        }

        def.Parameters = p;
        def.BaseCurveSnapshot = newBase;
        return ReplaceCurveChild(doc, obj, def);
    }

    public bool TryUpdateForParentChange(RhinoDoc doc, RhinoObject childObj, HashSet<Guid> changedParentIds)
    {
        if (!CurveAlignDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        if (!def.UsesNativeHistory && !TryExtractIntactCurveBase(childObj, out _))
            return false;

        return ReplaceCurveChild(doc, childObj, def);
    }

    private static bool ReplaceCurveChild(RhinoDoc doc, RhinoObject childObj, CurveAlignDefinition def)
    {
        if (!TrySolveForHistory(doc, def, childObj, out NurbsCurve? updatedCurve, out long newHash) || updatedCurve is null)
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
    /// Verifies that <paramref name="rhObj"/> is still a valid open curve and extracts its current
    /// NURBS control polygon as a new <see cref="BSplineCurveData"/>.
    /// </summary>
    internal static bool TryExtractIntactCurveBase(RhinoObject rhObj, out BSplineCurveData? curveData)
    {
        curveData = null;
        if (rhObj.Geometry is not Curve crv || crv.IsClosed || crv.GetLength() <= 1e-6)
            return false;

        using NurbsCurve? nurbs = crv.ToNurbsCurve();
        if (nurbs is null)
            return false;

        curveData = RhinoCurveBuilder.FromNurbsCurve(nurbs);
        return curveData is not null;
    }

    /// <summary>
    /// Returns true if an In-Place aligned curve was manually edited outside of FreeformAlign,
    /// detected by comparing its current quantized CV/weight fingerprint against
    /// <see cref="CurveAlignDefinition.LastCommittedGeometryHash"/>.
    /// </summary>
    public static bool HasDirectGeometryEdit(RhinoObject rhObj, CurveAlignDefinition def)
    {
        if (def.UsesNativeHistory || def.LastCommittedGeometryHash == 0)
            return false;

        return TryComputeRhinoObjectCurveHash(rhObj, out long currentHash)
            && currentHash != def.LastCommittedGeometryHash;
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        CurveAlignDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    /// <summary>
    /// Handles Rhino's native <see cref="Rhino.Commands.Command.ReplayHistory"/> callback for KeepOriginal aligned curves.
    /// </summary>
    public static bool TryReplayHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (!CurveAlignDefinition.TryReadFromObject(existing, out var def) || def is null)
            return false;

        if (existing.Id == ActiveSessionManager.ActiveEditedObjectId)
        {
            if (existing.Geometry is Curve keepCrv)
            {
                using var copy = keepCrv.DuplicateCurve();
                using var keepAttrs = existing.Attributes.Duplicate();
                if (copy is not null && result.UpdateToCurve(copy, keepAttrs))
                    return true;
            }
            return false;
        }

        if (!def.CreateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        if (!TrySolveForHistory(replay.Document, def, existing, out NurbsCurve? updatedCurve, out long newHash) || updatedCurve is null)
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

    /// <summary>
    /// Builds a native Rhino <see cref="HistoryRecord"/> for KeepOriginal Curve Align outputs.
    /// Returns null for InPlace mode because Rhino's History DAG forbids self-referential parent/child records.
    /// </summary>
    public static HistoryRecord? BuildNativeHistoryRecord(RhinoDoc doc, CurveAlignDefinition def)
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
            CurveAlignDefinition.HistoryVersion,
            def.CollectParentIds());
    }

    /// <summary>Converts persisted Master reference fields into a <see cref="CurveAlignMasterSpec"/>.</summary>
    public static CurveAlignMasterSpec? BuildMasterSpec(CurveAlignDefinition def)
    {
        if (def is null || def.MasterObjectId == Guid.Empty)
            return null;

        if (def.MasterIsIsoparm)
        {
            return CurveAlignMasterSpec.FromIsoparm(
                def.MasterObjectId,
                System.Math.Max(0, def.MasterFaceIndex),
                def.MasterIsoDirection == 1 ? 1 : 0,
                def.MasterIsoParam);
        }

        if (def.MasterKind == CurveAlignMasterKind.SurfaceInterior)
        {
            return CurveAlignMasterSpec.FromSurfaceInterior(
                def.MasterObjectId,
                System.Math.Max(0, def.MasterFaceIndex),
                def.Parameters.SurfaceAttachU,
                def.Parameters.SurfaceAttachV);
        }

        var seg = new BoundarySegmentRef(
            def.MasterObjectId,
            def.MasterEdgeIndex,
            def.MasterFaceIndex,
            def.MasterSupportObjectId,
            def.MasterSupportFaceIndex);
        return CurveAlignMasterSpec.FromSegment(seg);
    }

    private static bool TrySolveForHistory(
        RhinoDoc doc,
        CurveAlignDefinition def,
        RhinoObject childObj,
        out NurbsCurve? updatedCurve,
        out long newHash)
    {
        updatedCurve = null;
        newHash = 0;

        var masterSpec = BuildMasterSpec(def);
        if (masterSpec is null)
            return false;

        using var service = new CurveAlignSolveService();

        bool initialized;
        if (def.Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
            def.InputObjectId != Guid.Empty &&
            def.InputObjectId != childObj.Id &&
            doc.Objects.FindId(def.InputObjectId) is not null &&
            CurveAlignGeometryBridge.TryResolveInputCurve(doc, def.InputObjectId, def.AlignAtEnd, out var liveInput, out _) &&
            liveInput is not null)
        {
            using (liveInput)
            {
                initialized = service.InitializeFromSnapshot(
                    doc,
                    def.InputObjectId,
                    def.AlignAtEnd,
                    liveInput.CoreCurve,
                    masterSpec,
                    out _);
            }
        }
        else if (def.BaseCurveSnapshot is not null)
        {
            initialized = service.InitializeFromSnapshot(
                doc,
                def.InputObjectId,
                def.AlignAtEnd,
                def.BaseCurveSnapshot,
                masterSpec,
                out _);
        }
        else
        {
            return false;
        }

        if (!initialized)
            return false;

        Vector3d? resolvedVec = null;
        if (def.HasMasterSurface && def.Parameters.SurfaceAlignMode == CurveSurfaceAlignMode.Vector &&
            AlignVectorHelper.TryResolveVector(doc, null, def.Parameters.VectorSpec, out Vector3d vec, preferSavedViewDirection: true))
        {
            resolvedVec = vec;
        }

        if (!service.TrySolve(def.Parameters, resolvedVec, out var output) || output is null)
            return false;

        using (output)
        {
            if (!output.Success || output.CoreResult.Curve is null)
                return false;

            updatedCurve = service.BuildCommitGeometry(output);
            if (updatedCurve is null)
                return false;

            newHash = CurveAlignDefinition.ComputeCurveHash(output.CoreResult.Curve);
            return true;
        }
    }

    private static bool TryComputeRhinoObjectCurveHash(RhinoObject rhObj, out long hash)
    {
        hash = 0;
        if (rhObj.Geometry is not Curve crv)
            return false;

        using NurbsCurve? nurbs = crv.ToNurbsCurve();
        if (nurbs is null)
            return false;

        var coreData = RhinoCurveBuilder.FromNurbsCurve(nurbs);
        if (coreData is null)
            return false;

        hash = CurveAlignDefinition.ComputeCurveHash(coreData);
        return true;
    }
}
