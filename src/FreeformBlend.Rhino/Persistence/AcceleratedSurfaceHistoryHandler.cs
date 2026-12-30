using System;
using System.Collections.Generic;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// <see cref="IFeatureHistoryHandler"/> implementation for Alias 2026.1-style Accelerated Surface features.
/// Deduplicates parent-change updates by <see cref="AcceleratedSurfaceDefinition.GroupFeatureId"/> so all
/// sibling surfaces in a multi-surface group are re-solved and updated atomically once per update pass.
/// </summary>
public sealed class AcceleratedSurfaceHistoryHandler : IFeatureHistoryHandler
{
    /// <summary>
    /// Command instance owning native Accelerated Surface <see cref="HistoryRecord"/> entries
    /// (assigned by <c>FreeformAcceleratedSurfaceCommand</c> on construction).
    /// </summary>
    public static Command? AcceleratedSurfaceCommandInstance { get; set; }

    /// <summary>
    /// Shared <see cref="AcceleratedSurfaceDefinition.GroupFeatureId"/> currently being live-edited
    /// in an interactive session, preventing History replay from overwriting active live previews.
    /// </summary>
    public static Guid ActiveEditedGroupFeatureId { get; set; } = Guid.Empty;

    private static readonly object PostReplayLock = new();
    private static readonly Dictionary<uint, HashSet<Guid>> PendingPostReplaySync = new();
    private static readonly Dictionary<Guid, uint> SelfWrittenParentSerials = new();
    private static bool _postReplayIdleHooked;
    private static bool _isSyncingPostReplay;

    private HashSet<Guid>? _lastPassParentSet;
    private readonly HashSet<Guid> _updatedGroupsInPass = new();

    public string DictionaryKey => AcceleratedSurfaceDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface;

    public bool HandlesObject(RhinoObject obj) =>
        AcceleratedSurfaceDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        AcceleratedSurfaceDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!AcceleratedSurfaceDefinition.TryReadFromObject(obj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!AcceleratedSurfaceDefinition.TryReadFromObject(obj, out var def) || def is null)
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
        if (!AcceleratedSurfaceDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        if (ActiveEditedGroupFeatureId != Guid.Empty && def.GroupFeatureId == ActiveEditedGroupFeatureId)
            return false;

        if (_isSyncingPostReplay)
            return false;

        // Deduplicate updates by GroupFeatureId within the same BlendHistoryManager update pass.
        if (!ReferenceEquals(_lastPassParentSet, changedParentIds))
        {
            _lastPassParentSet = changedParentIds;
            _updatedGroupsInPass.Clear();
        }

        if (def.GroupFeatureId != Guid.Empty && !_updatedGroupsInPass.Add(def.GroupFeatureId))
            return false;

        Dictionary<Guid, Brep> overrides = def.GetParentBrepOverrides(doc, allowUntrimmedFallback: true);
        try
        {
            if (!AcceleratedSurfaceSolveService.TrySolve(doc, def, out var output, out _, overrides) ||
                output is null || output.Breps.Count == 0)
            {
                output?.Dispose();
                return false;
            }

            using (output)
            {
                if (def.TrimType != AcceleratedTrimType.Off)
                {
                    RunWithNativeHistoryUpdatePaused(() =>
                    {
                        AcceleratedSurfaceSolveService.ApplyParentTrims(
                            doc, def, output, out var newPreTrims, out var newCosIds, overrides);
                        def.ParentPreTrims = newPreTrims;
                        def.CreatedCosCurveIds = newCosIds;
                        RecordParentSerials(doc, def);
                    });
                }

                return UpdateGroupObjects(doc, childObj, def, output);
            }
        }
        finally
        {
            foreach (var b in overrides.Values)
                b.Dispose();
        }
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        AcceleratedSurfaceDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    /// <summary>
    /// Builds a native Rhino <see cref="HistoryRecord"/> linking a committed Accelerated Surface
    /// to all distinct parent objects referenced by its input chain.
    /// </summary>
    public static HistoryRecord? BuildHistoryRecord(
        RhinoDoc doc,
        AcceleratedSurfaceDefinition def,
        Command? command = null)
    {
        if (doc is null || def is null || !def.AutoUpdateHistory)
            return null;

        Command? cmd = command ?? AcceleratedSurfaceCommandInstance;
        if (cmd is null)
            return null;

        return BlendHistoryManager.BuildHistoryRecordCore(
            doc,
            cmd,
            AcceleratedSurfaceDefinition.HistoryVersion,
            def.GetDistinctParentIds());
    }

    /// <summary>
    /// Handles Rhino's native <see cref="Command.ReplayHistory"/> callback for Accelerated Surfaces.
    /// </summary>
    public static bool TryReplayHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (!AcceleratedSurfaceDefinition.TryReadFromObject(existing, out var def) || def is null)
            return false;

        if (!def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        if (existing.Id == ActiveSessionManager.ActiveEditedObjectId ||
            (ActiveEditedGroupFeatureId != Guid.Empty && def.GroupFeatureId == ActiveEditedGroupFeatureId))
        {
            return PreserveExistingReplayBrep(existing, result);
        }

        // Layer 1 anti-recursion: if all parents still carry the exact serial written by our own
        // post-replay re-trim, preserve the existing Brep without re-solving.
        if (IsSelfTriggeredParentReplay(replay.Document, def))
            return PreserveExistingReplayBrep(existing, result);

        Dictionary<Guid, Brep> overrides = def.GetParentBrepOverrides(replay.Document, allowUntrimmedFallback: true);
        try
        {
            if (!AcceleratedSurfaceSolveService.TrySolve(replay.Document, def, out var output, out _, overrides) ||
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
                if (!result.UpdateToBrep(output.Breps[idx], attrs))
                    return false;

                BlendHistoryManager.MarkReplayedByRhino(replay.Document.RuntimeSerialNumber, existing.Id);

                // Layer 3 anti-recursion: defer parent re-trim & COS sync to RhinoApp.Idle.
                if (def.TrimType != AcceleratedTrimType.Off)
                    SchedulePostReplaySync(replay.Document.RuntimeSerialNumber, existing.Id);

                return true;
            }
        }
        finally
        {
            foreach (var b in overrides.Values)
                b.Dispose();
        }
    }

    /// <summary>
    /// Layer 2 anti-recursion guard: pauses Rhino native History update &amp; broken-record warnings
    /// while plugin code updates parent trim geometry.
    /// </summary>
    public static void RunWithNativeHistoryUpdatePaused(Action action)
    {
        bool prevSync = _isSyncingPostReplay;
        bool prevUpdate = global::Rhino.ApplicationSettings.HistorySettings.UpdateEnabled;
        bool prevWarning = global::Rhino.ApplicationSettings.HistorySettings.BrokenRecordWarningEnabled;
        _isSyncingPostReplay = true;
        global::Rhino.ApplicationSettings.HistorySettings.UpdateEnabled = false;
        global::Rhino.ApplicationSettings.HistorySettings.BrokenRecordWarningEnabled = false;
        try
        {
            action();
        }
        finally
        {
            global::Rhino.ApplicationSettings.HistorySettings.UpdateEnabled = prevUpdate;
            global::Rhino.ApplicationSettings.HistorySettings.BrokenRecordWarningEnabled = prevWarning;
            _isSyncingPostReplay = prevSync;
        }
    }

    private static bool PreserveExistingReplayBrep(RhinoObject existing, ReplayHistoryResult result)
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

    private static bool IsSelfTriggeredParentReplay(RhinoDoc doc, AcceleratedSurfaceDefinition def)
    {
        var parentIds = def.GetDistinctParentIds();
        if (parentIds.Count == 0)
            return false;

        lock (PostReplayLock)
        {
            bool anyTracked = false;
            foreach (Guid pid in parentIds)
            {
                if (!SelfWrittenParentSerials.TryGetValue(pid, out uint recordedSerial))
                    continue;
                anyTracked = true;

                var obj = doc.Objects.FindId(pid);
                if (obj is null || obj.RuntimeSerialNumber != recordedSerial)
                {
                    foreach (Guid clearId in parentIds)
                        SelfWrittenParentSerials.Remove(clearId);
                    return false;
                }
            }
            return anyTracked;
        }
    }

    private static void RecordParentSerials(RhinoDoc doc, AcceleratedSurfaceDefinition def)
    {
        lock (PostReplayLock)
        {
            foreach (Guid pid in def.GetDistinctParentIds())
            {
                var obj = doc.Objects.FindId(pid);
                if (obj is not null)
                    SelfWrittenParentSerials[pid] = obj.RuntimeSerialNumber;
            }
        }
    }

    private static void SchedulePostReplaySync(uint docSerial, Guid memberId)
    {
        lock (PostReplayLock)
        {
            if (!PendingPostReplaySync.TryGetValue(docSerial, out var set))
            {
                set = new HashSet<Guid>();
                PendingPostReplaySync[docSerial] = set;
            }
            set.Add(memberId);

            if (!_postReplayIdleHooked)
            {
                _postReplayIdleHooked = true;
                RhinoApp.Idle += OnPostReplayIdle;
            }
        }
    }

    private static void OnPostReplayIdle(object? sender, EventArgs e)
    {
        if (Command.InCommand())
            return;

        Dictionary<uint, HashSet<Guid>> batch;
        lock (PostReplayLock)
        {
            if (_postReplayIdleHooked)
            {
                RhinoApp.Idle -= OnPostReplayIdle;
                _postReplayIdleHooked = false;
            }
            batch = new Dictionary<uint, HashSet<Guid>>(PendingPostReplaySync);
            PendingPostReplaySync.Clear();
        }

        foreach (var (docSerial, memberIds) in batch)
        {
            var doc = RhinoDoc.FromRuntimeSerialNumber(docSerial);
            if (doc is null)
                continue;

            BlendHistoryManager.RunWithoutDirtyTracking(() =>
            {
                RunWithNativeHistoryUpdatePaused(() =>
                {
                    var syncedGroups = new HashSet<Guid>();
                    bool anyChanged = false;
                    uint undoSerial = 0;

                    try
                    {
                        foreach (Guid memberId in memberIds)
                        {
                            var rhObj = doc.Objects.FindId(memberId);
                            if (rhObj is null || !AcceleratedSurfaceDefinition.TryReadFromObject(rhObj, out var def) || def is null)
                                continue;
                            if (!def.AutoUpdateHistory || def.TrimType == AcceleratedTrimType.Off)
                                continue;
                            if (ActiveEditedGroupFeatureId != Guid.Empty && def.GroupFeatureId == ActiveEditedGroupFeatureId)
                                continue;
                            if (def.GroupFeatureId != Guid.Empty && !syncedGroups.Add(def.GroupFeatureId))
                                continue;

                            var overrides = def.GetParentBrepOverrides(doc, allowUntrimmedFallback: true);
                            try
                            {
                                if (!AcceleratedSurfaceSolveService.TrySolve(doc, def, out var output, out _, overrides) || output is null)
                                    continue;

                                using (output)
                                {
                                    if (undoSerial == 0)
                                        undoSerial = doc.BeginUndoRecord("Update Accelerated Surface Trim / COS History");

                                    AcceleratedSurfaceSolveService.ApplyParentTrims(
                                        doc, def, output, out var newPreTrims, out var newCosIds, overrides);
                                    def.ParentPreTrims = newPreTrims;
                                    def.CreatedCosCurveIds = newCosIds;
                                    RecordParentSerials(doc, def);

                                    // Write updated snapshots & COS IDs back to every sibling in the group.
                                    var siblings = CollectExistingSiblings(doc, rhObj, def);
                                    foreach (var sib in siblings)
                                    {
                                        if (!AcceleratedSurfaceDefinition.TryReadFromObject(sib, out var sibDef) || sibDef is null)
                                            continue;
                                        sibDef.ParentPreTrims = new List<PreTrimParentSnapshot>(newPreTrims.Count);
                                        foreach (var s in newPreTrims)
                                            sibDef.ParentPreTrims.Add(s.Clone());
                                        sibDef.CreatedCosCurveIds = new List<Guid>(newCosIds);

                                        using var attrs = sib.Attributes.Duplicate();
                                        sibDef.WriteToAttributes(attrs);
                                        doc.Objects.ModifyAttributes(sib, attrs, quiet: true);
                                    }

                                    anyChanged = true;
                                }
                            }
                            finally
                            {
                                foreach (var b in overrides.Values)
                                    b.Dispose();
                            }
                        }
                    }
                    finally
                    {
                        if (undoSerial != 0)
                            doc.EndUndoRecord(undoSerial);
                    }

                    if (anyChanged)
                        doc.Views.Redraw();
                });
            });
        }
    }

    private static bool UpdateGroupObjects(
        RhinoDoc doc,
        RhinoObject triggerObj,
        AcceleratedSurfaceDefinition baseDef,
        RhinoAcceleratedSurfaceOutput output)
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

        for (int i = existingSiblings.Count; i < newCount; i++)
        {
            using var attrs = templateObj.Attributes.Duplicate();
            attrs.ObjectId = Guid.Empty;
            attrs.UserDictionary.Clear();
            attrs.RemoveFromAllGroups();
            if (groupIndex >= 0)
                attrs.AddToGroup(groupIndex);

            using var history = baseDef.UsesNativeHistory ? BuildHistoryRecord(doc, baseDef) : null;
            Guid addedId = history is not null
                ? doc.Objects.AddBrep(output.Breps[i], attrs, history, reference: false)
                : doc.Objects.AddBrep(output.Breps[i], attrs);

            if (addedId != Guid.Empty)
            {
                updatedIds.Add(addedId);
                preservedModesPerSlot.Add(fallbackModes);
            }
        }

        for (int i = newCount; i < existingSiblings.Count; i++)
        {
            var surplus = doc.Objects.FindId(existingSiblings[i].Id);
            if (surplus is not null)
                doc.Objects.Delete(surplus, quiet: true);
        }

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
            memberDef.CanFlipLengthSide = output.CanFlipLengthSide;

            using var attrs = rhObj.Attributes.Duplicate();
            if (groupIndex >= 0 && !attrs.GetGroupList().AsSpan().Contains(groupIndex))
                attrs.AddToGroup(groupIndex);
            memberDef.WriteToAttributes(attrs);
            doc.Objects.ModifyAttributes(rhObj, attrs, quiet: true);

            if (i < replaceCount)
            {
                using var history = memberDef.UsesNativeHistory ? BuildHistoryRecord(doc, memberDef) : null;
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
        AcceleratedSurfaceDefinition def)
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
