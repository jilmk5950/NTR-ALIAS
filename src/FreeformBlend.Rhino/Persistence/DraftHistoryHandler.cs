using System;
using System.Collections.Generic;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// <see cref="IFeatureHistoryHandler"/> implementation for Alias-style Multi-Surface Draft features.
/// Deduplicates parent-change updates by <see cref="DraftDefinition.GroupFeatureId"/> so all sibling
/// surfaces in a multi-surface Draft group are re-solved and updated atomically once per update pass.
/// </summary>
public sealed class DraftHistoryHandler : IFeatureHistoryHandler
{
    /// <summary>
    /// Command instance owning native Draft <see cref="HistoryRecord"/> entries
    /// (assigned by <c>FreeformDraftCommand</c> on construction).
    /// </summary>
    public static Command? DraftCommandInstance { get; set; }

    /// <summary>
    /// Shared <see cref="DraftDefinition.GroupFeatureId"/> currently being live-edited in an interactive session,
    /// preventing History replay from overwriting or deleting active live previews.
    /// </summary>
    public static Guid ActiveEditedGroupFeatureId { get; set; } = Guid.Empty;

    private HashSet<Guid>? _lastPassParentSet;
    private readonly HashSet<Guid> _updatedGroupsInPass = new();

    public string DictionaryKey => DraftDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface;

    public bool HandlesObject(RhinoObject obj) =>
        DraftDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        DraftDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!DraftDefinition.TryReadFromObject(obj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!DraftDefinition.TryReadFromObject(obj, out var def) || def is null)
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
        if (!DraftDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        if (ActiveEditedGroupFeatureId != Guid.Empty && def.GroupFeatureId == ActiveEditedGroupFeatureId)
            return false;

        // Deduplicate updates by GroupFeatureId within the same BlendHistoryManager update pass.
        if (!ReferenceEquals(_lastPassParentSet, changedParentIds))
        {
            _lastPassParentSet = changedParentIds;
            _updatedGroupsInPass.Clear();
        }

        if (def.GroupFeatureId != Guid.Empty && !_updatedGroupsInPass.Add(def.GroupFeatureId))
            return false;

        if (!DraftSolveService.TrySolve(doc, def, out var output, out _, preferSavedViewDirection: true) ||
            output is null || output.Breps.Count == 0)
        {
            output?.Dispose();
            return false;
        }

        using (output)
        {
            return UpdateGroupObjects(doc, childObj, def, output);
        }
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        DraftDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    /// <summary>
    /// Builds a native Rhino <see cref="HistoryRecord"/> linking a committed Draft surface to all
    /// distinct parent objects referenced by its input chain.
    /// </summary>
    public static HistoryRecord? BuildDraftHistoryRecord(
        RhinoDoc doc,
        DraftDefinition def,
        Command? command = null)
    {
        if (doc is null || def is null || !def.AutoUpdateHistory)
            return null;

        Command? cmd = command ?? DraftCommandInstance;
        if (cmd is null)
            return null;

        return BlendHistoryManager.BuildHistoryRecordCore(
            doc,
            cmd,
            DraftDefinition.HistoryVersion,
            def.GetDistinctParentIds());
    }

    /// <summary>
    /// Handles Rhino's native <see cref="Command.ReplayHistory"/> callback for Draft surfaces.
    /// </summary>
    public static bool TryReplayDraftHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (!DraftDefinition.TryReadFromObject(existing, out var def) || def is null)
            return false;

        if (existing.Id == ActiveSessionManager.ActiveEditedObjectId ||
            (ActiveEditedGroupFeatureId != Guid.Empty && def.GroupFeatureId == ActiveEditedGroupFeatureId))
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

        if (!DraftSolveService.TrySolve(replay.Document, def, out var output, out _, preferSavedViewDirection: true) ||
            output is null || output.Breps.Count == 0)
        {
            output?.Dispose();
            return false;
        }

        using (output)
        {
            int idx = System.Math.Clamp(def.MemberIndex, 0, output.Breps.Count - 1);
            using var attrs = existing.Attributes.Duplicate();
            def.OwnerObjectId = existing.Id;
            def.WriteToAttributes(attrs);
            return result.UpdateToBrep(output.Breps[idx], attrs);
        }
    }

    private static bool UpdateGroupObjects(
        RhinoDoc doc,
        RhinoObject triggerObj,
        DraftDefinition baseDef,
        RhinoDraftOutput output)
    {
        var existingSiblings = CollectExistingSiblings(doc, triggerObj, baseDef);
        if (existingSiblings.Count == 0)
            return false;

        int newCount = output.Breps.Count;
        int groupIndex = ResolveRhinoGroupIndex(doc, existingSiblings, baseDef.RhinoGroupIndex, newCount > 1);

        var updatedIds = new List<Guid>(newCount);
        var preservedModesPerSlot = new List<VisualAnalysisMode[]?>(newCount);
        var templateObj = existingSiblings[0];
        var fallbackModes = templateObj.GetActiveVisualAnalysisModes();

        // Replace existing siblings in-place up to min(existing, new).
        int replaceCount = System.Math.Min(existingSiblings.Count, newCount);
        for (int i = 0; i < replaceCount; i++)
        {
            RhinoObject sibling = existingSiblings[i];
            Guid sibId = sibling.Id;
            var modes = sibling.GetActiveVisualAnalysisModes();
            preservedModesPerSlot.Add(modes is { Length: > 0 } ? modes : fallbackModes);

            bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                sibling, keepNativeHistory: baseDef.UsesNativeHistory);

            using var objRef = new ObjRef(doc, sibId);
            if (!doc.Objects.Replace(objRef, output.Breps[i]))
            {
                BlendHistoryManager.RevertPreparedReplace(sibling, preparedCopy);
                updatedIds.Add(sibId);
                continue;
            }

            updatedIds.Add(sibId);
        }

        // Add new siblings if patch count increased.
        for (int i = existingSiblings.Count; i < newCount; i++)
        {
            using var attrs = templateObj.Attributes.Duplicate();
            attrs.ObjectId = Guid.Empty;
            attrs.UserDictionary.Clear();
            attrs.RemoveFromAllGroups();
            if (groupIndex >= 0)
                attrs.AddToGroup(groupIndex);

            using var history = baseDef.UsesNativeHistory ? BuildDraftHistoryRecord(doc, baseDef) : null;
            Guid addedId = history is not null
                ? doc.Objects.AddBrep(output.Breps[i], attrs, history, reference: false)
                : doc.Objects.AddBrep(output.Breps[i], attrs);

            if (addedId != Guid.Empty)
            {
                updatedIds.Add(addedId);
                preservedModesPerSlot.Add(fallbackModes);
            }
        }

        // Delete surplus siblings if patch count decreased.
        for (int i = newCount; i < existingSiblings.Count; i++)
        {
            var surplus = doc.Objects.FindId(existingSiblings[i].Id);
            if (surplus is not null)
                doc.Objects.Delete(surplus, quiet: true);
        }

        // Write synchronized MemberObjectIds, MemberIndex, RhinoGroupIndex, and HistoryRecord to all siblings.
        for (int i = 0; i < updatedIds.Count; i++)
        {
            Guid memberId = updatedIds[i];
            RhinoObject? rhObj = doc.Objects.FindId(memberId);
            if (rhObj is null)
                continue;

            var memberDef = baseDef.Clone();
            memberDef.OwnerObjectId = memberId;
            memberDef.MemberIndex = i;
            memberDef.MemberObjectIds = new List<Guid>(updatedIds);
            memberDef.RhinoGroupIndex = groupIndex;
            memberDef.IsClosedLoop = output.IsClosedLoop;

            using var attrs = rhObj.Attributes.Duplicate();
            if (groupIndex >= 0 && !attrs.GetGroupList().AsSpan().Contains(groupIndex))
                attrs.AddToGroup(groupIndex);
            memberDef.WriteToAttributes(attrs);
            doc.Objects.ModifyAttributes(rhObj, attrs, quiet: true);

            if (i < replaceCount)
            {
                using var history = memberDef.UsesNativeHistory ? BuildDraftHistoryRecord(doc, memberDef) : null;
                BlendHistoryManager.FinalizeManagedReplaceHistory(rhObj, history);
            }

            var modes = i < preservedModesPerSlot.Count ? preservedModesPerSlot[i] : null;
            if (modes is { Length: > 0 })
                LivePreviewObjectHelper.ApplyAnalysisModes(doc, memberId, modes);
        }

        return updatedIds.Count > 0;
    }

    private static List<RhinoObject> CollectExistingSiblings(
        RhinoDoc doc,
        RhinoObject triggerObj,
        DraftDefinition def)
    {
        var result = new List<RhinoObject>();
        var seen = new HashSet<Guid>();

        foreach (Guid id in def.MemberObjectIds)
        {
            if (id == Guid.Empty || !seen.Add(id))
                continue;
            var obj = doc.Objects.FindId(id);
            if (obj is not null && !obj.IsDeleted)
                result.Add(obj);
        }

        if (seen.Add(triggerObj.Id) && !triggerObj.IsDeleted)
            result.Add(triggerObj);

        return result;
    }

    private static int ResolveRhinoGroupIndex(
        RhinoDoc doc,
        IReadOnlyList<RhinoObject> existingSiblings,
        int savedGroupIndex,
        bool needsGroup)
    {
        if (savedGroupIndex >= 0 && savedGroupIndex < doc.Groups.Count)
            return savedGroupIndex;

        foreach (var obj in existingSiblings)
        {
            int[] groups = obj.Attributes.GetGroupList();
            if (groups is { Length: > 0 })
                return groups[0];
        }

        return needsGroup ? doc.Groups.Add() : -1;
    }
}
