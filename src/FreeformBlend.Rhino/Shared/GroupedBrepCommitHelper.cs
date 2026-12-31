using System;
using System.Collections.Generic;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Shared helper for committing and history-updating grouped unjoined single-face Brep features
/// across the Ribbon Surface Family (FreeformBlend, FreeformFillet, FreeformAcceleratedSurface, FreeformDraft).
/// </summary>
public static class GroupedBrepCommitHelper
{
    /// <summary>
    /// Collects all live non-deleted sibling object IDs for a feature group, preserving slot order.
    /// </summary>
    public static List<Guid> CollectLiveMemberIds(
        RhinoDoc doc,
        Guid primaryObjectId,
        IReadOnlyList<Guid>? storedMemberIds)
    {
        var result = new List<Guid>();
        var seen = new HashSet<Guid>();

        if (storedMemberIds is not null)
        {
            foreach (Guid id in storedMemberIds)
            {
                if (id == Guid.Empty || !seen.Add(id))
                    continue;
                var obj = doc.Objects.FindId(id);
                if (obj is not null && !obj.IsDeleted)
                    result.Add(id);
            }
        }

        if (primaryObjectId != Guid.Empty && seen.Add(primaryObjectId))
        {
            var primary = doc.Objects.FindId(primaryObjectId);
            if (primary is not null && !primary.IsDeleted)
                result.Add(primaryObjectId);
        }

        return result;
    }

    /// <summary>
    /// Resolves the Rhino group index for committing or updating <paramref name="needsGroup"/> (count &gt; 1) Breps.
    /// Reuses an existing group when present, creates one when <paramref name="needsGroup"/> is true,
    /// or returns -1 for an ungrouped single surface.
    /// </summary>
    public static int ResolveGroupIndex(
        RhinoDoc doc,
        IReadOnlyList<Guid> existingMemberIds,
        int storedGroupIndex,
        bool needsGroup)
    {
        if (!needsGroup)
            return -1;

        if (storedGroupIndex >= 0 && storedGroupIndex < doc.Groups.Count)
            return storedGroupIndex;

        foreach (Guid id in existingMemberIds)
        {
            var obj = doc.Objects.FindId(id);
            int[]? groups = obj?.Attributes.GetGroupList();
            if (groups is { Length: > 0 })
                return groups[0];
        }

        return doc.Groups.Add();
    }

    /// <summary>
    /// Replaces existing member Breps in-place up to min(existing, new), adds new ones, deletes surplus ones,
    /// attaches per-member attributes and native history records, and preserves VisualAnalysisModes.
    /// </summary>
    public static List<Guid> CommitOrUpdateGroup(
        RhinoDoc doc,
        IReadOnlyList<Brep> breps,
        IReadOnlyList<Guid> existingMemberIds,
        int groupIndex,
        bool keepNativeHistory,
        Func<HistoryRecord?> buildHistoryRecord,
        Action<RhinoObject, ObjectAttributes, int, List<Guid>, int, bool> applyMemberAttributes,
        IReadOnlyList<VisualAnalysisMode>? overrideAnalysisModes = null)
    {
        int newCount = breps.Count;
        var committedIds = new List<Guid>(newCount);
        if (newCount == 0)
            return committedIds;

        RhinoObject? templateObj = existingMemberIds.Count > 0 ? doc.Objects.FindId(existingMemberIds[0]) : null;
        VisualAnalysisMode[]? fallbackModes = templateObj?.GetActiveVisualAnalysisModes();
        var perSlotModes = new List<IReadOnlyList<VisualAnalysisMode>?>(newCount);

        int replaceCount = System.Math.Min(existingMemberIds.Count, newCount);
        for (int i = 0; i < replaceCount; i++)
        {
            Guid existingId = existingMemberIds[i];
            var existingObj = doc.Objects.FindId(existingId);
            if (existingObj is null || existingObj.IsDeleted)
            {
                Guid added = AddMemberBrep(doc, breps[i], templateObj, groupIndex, keepNativeHistory, buildHistoryRecord);
                if (added != Guid.Empty)
                {
                    committedIds.Add(added);
                    perSlotModes.Add(overrideAnalysisModes ?? (IReadOnlyList<VisualAnalysisMode>?)fallbackModes);
                }
                continue;
            }

            var slotModes = overrideAnalysisModes is { Count: > 0 }
                ? overrideAnalysisModes
                : (existingObj.GetActiveVisualAnalysisModes() is { Length: > 0 } sm ? sm : fallbackModes);

            bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                existingObj, keepNativeHistory: keepNativeHistory);
            using var objRef = new ObjRef(doc, existingId);
            using var dupBrep = breps[i].DuplicateBrep();
            if (dupBrep is not null && doc.Objects.Replace(objRef, dupBrep))
            {
                committedIds.Add(existingId);
                perSlotModes.Add(slotModes);
            }
            else
            {
                BlendHistoryManager.RevertPreparedReplace(existingObj, preparedCopy);
                Guid added = AddMemberBrep(doc, breps[i], templateObj, groupIndex, keepNativeHistory, buildHistoryRecord);
                if (added != Guid.Empty)
                {
                    committedIds.Add(added);
                    perSlotModes.Add(slotModes);
                }
            }
        }

        for (int i = replaceCount; i < newCount; i++)
        {
            Guid added = AddMemberBrep(doc, breps[i], templateObj, groupIndex, keepNativeHistory, buildHistoryRecord);
            if (added != Guid.Empty)
            {
                committedIds.Add(added);
                perSlotModes.Add(overrideAnalysisModes ?? (IReadOnlyList<VisualAnalysisMode>?)fallbackModes);
            }
        }

        for (int i = newCount; i < existingMemberIds.Count; i++)
        {
            var surplus = doc.Objects.FindId(existingMemberIds[i]);
            if (surplus is not null && !surplus.IsDeleted)
                doc.Objects.Delete(surplus, quiet: true);
        }

        for (int i = 0; i < committedIds.Count; i++)
        {
            Guid memberId = committedIds[i];
            var rhObj = doc.Objects.FindId(memberId);
            if (rhObj is null)
                continue;

            using var history = keepNativeHistory ? buildHistoryRecord() : null;
            using var attrs = rhObj.Attributes.Duplicate();
            attrs.Visible = true;
            if (groupIndex >= 0)
            {
                if (!attrs.GetGroupList().AsSpan().Contains(groupIndex))
                    attrs.AddToGroup(groupIndex);
            }
            else if (attrs.GroupCount > 0 && existingMemberIds.Count > 1)
            {
                attrs.RemoveFromAllGroups();
            }

            applyMemberAttributes(rhObj, attrs, i, committedIds, groupIndex, history is not null);
            doc.Objects.ModifyAttributes(rhObj, attrs, quiet: true);

            BlendHistoryManager.FinalizeManagedReplaceHistory(rhObj, history);

            var modes = i < perSlotModes.Count ? perSlotModes[i] : null;
            if (modes is { Count: > 0 })
                LivePreviewObjectHelper.ApplyAnalysisModes(doc, memberId, modes);
        }

        return committedIds;
    }

    private static Guid AddMemberBrep(
        RhinoDoc doc,
        Brep brep,
        RhinoObject? templateObj,
        int groupIndex,
        bool keepNativeHistory,
        Func<HistoryRecord?> buildHistoryRecord)
    {
        using ObjectAttributes attrs = templateObj is not null
            ? CreateClonedNewAttributes(templateObj)
            : doc.CreateDefaultAttributes();
        attrs.Visible = true;
        if (groupIndex >= 0)
            attrs.AddToGroup(groupIndex);

        using var dupBrep = brep.DuplicateBrep();
        if (dupBrep is null)
            return Guid.Empty;

        using var history = keepNativeHistory ? buildHistoryRecord() : null;
        return history is not null
            ? doc.Objects.AddBrep(dupBrep, attrs, history, reference: false)
            : doc.Objects.AddBrep(dupBrep, attrs);
    }

    private static ObjectAttributes CreateClonedNewAttributes(RhinoObject templateObj)
    {
        var attrs = templateObj.Attributes.Duplicate();
        attrs.ObjectId = Guid.Empty;
        attrs.UserDictionary.Clear();
        attrs.RemoveFromAllGroups();
        attrs.Visible = true;
        return attrs;
    }
}
