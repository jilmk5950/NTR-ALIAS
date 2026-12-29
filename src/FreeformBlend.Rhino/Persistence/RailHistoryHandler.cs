using System;
using System.Collections.Generic;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// <see cref="IFeatureHistoryHandler"/> implementation for Alias-style Rail surfaces.
/// Integrates with Rhino's native <see cref="HistoryRecord"/> (<c>ReplayHistory</c>),
/// <see cref="BlendHistoryManager"/> parent-change cascades, and <c>_HistoryPurge</c> cleanup.
/// </summary>
public sealed class RailHistoryHandler : IFeatureHistoryHandler
{
    /// <summary>Command instance owning native Rail <see cref="HistoryRecord"/> entries.</summary>
    public static Command? RailCommandInstance { get; set; }

    /// <summary>
    /// Runtime ID of the Rail surface currently being live-edited, preventing History replay
    /// from overwriting or deleting active live previews.
    /// </summary>
    public static Guid ActiveEditedRailId { get; set; } = Guid.Empty;

    public string DictionaryKey => RailDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface;

    public bool HandlesObject(RhinoObject obj) =>
        RailDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        RailDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!RailDefinition.TryReadFromObject(obj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!RailDefinition.TryReadFromObject(obj, out var def) || def is null)
        {
            parentIds = Array.Empty<Guid>();
            return false;
        }

        var ids = def.GetDistinctParentIds();
        parentIds = ids;
        return ids.Count > 0;
    }

    public bool TryUpdateForParentChange(RhinoDoc doc, RhinoObject childObj, HashSet<Guid> changedParentIds)
    {
        if (!RailDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        RailSampledInputCache? noCache = null;
        try
        {
            if (!RailSolveService.TrySolve(doc, def, out var output, out _, ref noCache, isHistoryReplay: true) || output is null)
                return false;

            using (output)
            {
                Guid railId = childObj.Id;
                var preservedModes = childObj.GetActiveVisualAnalysisModes();
                using var attrs = childObj.Attributes.Duplicate();
                def.WriteToAttributes(attrs);

                bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                    childObj, keepNativeHistory: def.UsesNativeHistory);

                using var objRef = new ObjRef(doc, railId);
                if (!doc.Objects.Replace(objRef, output.Brep))
                {
                    BlendHistoryManager.RevertPreparedReplace(childObj, preparedCopy);
                    return false;
                }

                var replaced = doc.Objects.FindId(railId);
                if (replaced is not null)
                {
                    doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                    using var history = def.UsesNativeHistory ? BuildRailHistoryRecord(doc, def) : null;
                    BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, history);

                    if (preservedModes is { Length: > 0 })
                        LivePreviewObjectHelper.ApplyAnalysisModes(doc, railId, preservedModes);
                }

                return true;
            }
        }
        finally
        {
            noCache?.Dispose();
        }
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        RailDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    public static HistoryRecord? BuildRailHistoryRecord(
        RhinoDoc doc,
        RailDefinition def,
        Command? command = null)
    {
        if (doc is null || def is null || !def.AutoUpdateHistory)
            return null;

        Command? cmd = command ?? RailCommandInstance;
        if (cmd is null)
            return null;

        return BlendHistoryManager.BuildHistoryRecordCore(
            doc,
            cmd,
            RailDefinition.HistoryVersion,
            def.GetDistinctParentIds());
    }

    public static bool TryReplayRailHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (existing.Id == ActiveSessionManager.ActiveEditedObjectId ||
            (ActiveEditedRailId != Guid.Empty && existing.Id == ActiveEditedRailId))
        {
            if (existing.Geometry is Brep keepBrep)
            {
                using var copy = keepBrep.DuplicateBrep();
                using var keepAttrs = existing.Attributes.Duplicate();
                if (copy is not null && result.UpdateToBrep(copy, keepAttrs))
                    return true;
            }
            return false;
        }

        if (!RailDefinition.TryReadFromObject(existing, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        RailSampledInputCache? noCache = null;
        try
        {
            if (!RailSolveService.TrySolve(replay.Document, def, out var output, out _, ref noCache, isHistoryReplay: true) || output is null)
                return false;

            using (output)
            {
                using var attrs = existing.Attributes.Duplicate();
                def.WriteToAttributes(attrs);
                if (!result.UpdateToBrep(output.Brep, attrs))
                    return false;

                BlendHistoryManager.MarkReplayedByRhino(replay.Document.RuntimeSerialNumber, existing.Id);
                return true;
            }
        }
        finally
        {
            noCache?.Dispose();
        }
    }
}
