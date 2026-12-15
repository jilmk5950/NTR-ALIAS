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
/// <see cref="IFeatureHistoryHandler"/> implementation for Alias-style 4-sided Square surfaces.
/// Integrates with Rhino's native <see cref="HistoryRecord"/> (<c>ReplayHistory</c>),
/// <see cref="BlendHistoryManager"/> parent-change cascades, and <c>_HistoryPurge</c> cleanup.
/// </summary>
public sealed class SquareHistoryHandler : IFeatureHistoryHandler
{
    /// <summary>
    /// Command instance owning native Square <see cref="HistoryRecord"/> entries
    /// (assigned by <c>FreeformSquareCommand</c> on construction).
    /// </summary>
    public static Command? SquareCommandInstance { get; set; }

    /// <summary>
    /// Optional runtime ID of the Square surface currently being live-edited in an interactive session,
    /// preventing <see cref="TryReplaySquareHistory"/> from overwriting or deleting active live previews.
    /// </summary>
    public static Guid ActiveEditedSquareId { get; set; } = Guid.Empty;

    public string DictionaryKey => SquareDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface;

    public bool HandlesObject(RhinoObject obj) =>
        SquareDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        SquareDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!SquareDefinition.TryReadFromObject(obj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        // Ignore copied/mirrored/pasted duplicates so they never snap back to the original parents.
        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!SquareDefinition.TryReadFromObject(obj, out var def) || def is null)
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
        if (!SquareDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        if (!SquareSolveService.TrySolve(doc, def, out var output, out _) || output is null)
            return false;

        using (output)
        {
            Guid squareId = childObj.Id;
            var preservedModes = childObj.GetActiveVisualAnalysisModes();
            using var attrs = childObj.Attributes.Duplicate();
            def.WriteToAttributes(attrs);

            bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                childObj, keepNativeHistory: def.UsesNativeHistory);

            using var objRef = new ObjRef(doc, squareId);
            if (!doc.Objects.Replace(objRef, output.Brep))
            {
                BlendHistoryManager.RevertPreparedReplace(childObj, preparedCopy);
                return false;
            }

            var replaced = doc.Objects.FindId(squareId);
            if (replaced is not null)
            {
                doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                using var history = def.UsesNativeHistory ? BuildSquareHistoryRecord(doc, def) : null;
                BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, history);

                if (preservedModes is { Length: > 0 })
                    LivePreviewObjectHelper.ApplyAnalysisModes(doc, squareId, preservedModes);
            }

            return true;
        }
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        SquareDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    /// <summary>
    /// Builds a native Rhino <see cref="HistoryRecord"/> linking a committed Square surface to all
    /// distinct parent objects across its 4 boundaries.
    /// </summary>
    public static HistoryRecord? BuildSquareHistoryRecord(
        RhinoDoc doc,
        SquareDefinition def,
        Command? command = null)
    {
        if (doc is null || def is null || !def.AutoUpdateHistory)
            return null;

        Command? cmd = command ?? SquareCommandInstance;
        if (cmd is null)
            return null;

        return BlendHistoryManager.BuildHistoryRecordCore(
            doc,
            cmd,
            SquareDefinition.HistoryVersion,
            def.GetDistinctParentIds());
    }

    /// <summary>
    /// Handles Rhino's native <see cref="Command.ReplayHistory"/> callback for Square surfaces.
    /// </summary>
    public static bool TryReplaySquareHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (existing.Id == ActiveSessionManager.ActiveEditedObjectId ||
            (ActiveEditedSquareId != Guid.Empty && existing.Id == ActiveEditedSquareId))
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

        if (!SquareDefinition.TryReadFromObject(existing, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        if (!SquareSolveService.TrySolve(replay.Document, def, out var output, out _) || output is null)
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
}
