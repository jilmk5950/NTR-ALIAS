using System;
using System.Collections.Generic;
using FreeformBlend.Rhino.Commands;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Always-on Alias-style construction history watcher integrated with Rhino's native HistoryRecord.
/// Supports Rhino's _HistoryPurge (pre-select, interactive pick, and All), _SelParents/_SelChildren,
/// native ReplayHistory, and automatic live/committed updates across all registered
/// <see cref="IFeatureHistoryHandler"/> features (Surface Blend, Curve Blend, Align, and future tools).
/// </summary>
public static class BlendHistoryManager
{
    private const int MaxCascadeDepth = 5;

    private static readonly object SyncLock = new();
    private static readonly List<IFeatureHistoryHandler> RegisteredHandlers = new();
    private static readonly Dictionary<uint, HashSet<Guid>> DirtyParentsByDoc = new();
    private static readonly Dictionary<uint, HashSet<Guid>> UndoDirtyParentsByDoc = new();
    private static readonly Dictionary<uint, HashSet<Guid>> ReplayedByRhinoByDoc = new();
    private static readonly Dictionary<uint, HashSet<Guid>> PreSelectedLegacyPurgeByDoc = new();

    private static bool _builtInHandlersRegistered;
    private static bool _started;
    private static bool _idleHooked;
    private static bool _isUpdating;
    private static int _undoRedoDepth;

    /// <summary>
    /// Registers a feature history handler for automatic parent tracking, cascade rebuilds,
    /// and <c>_HistoryPurge</c> metadata cleanup. Duplicate registrations for the same
    /// <see cref="IFeatureHistoryHandler.DictionaryKey"/> are ignored.
    /// </summary>
    public static void RegisterHandler(IFeatureHistoryHandler handler)
    {
        ArgumentNullException.ThrowIfNull(handler);
        lock (SyncLock)
        {
            for (int i = 0; i < RegisteredHandlers.Count; i++)
            {
                if (string.Equals(RegisteredHandlers[i].DictionaryKey, handler.DictionaryKey, StringComparison.Ordinal))
                    return;
            }
            RegisteredHandlers.Add(handler);
        }
    }

    private static void EnsureBuiltInHandlersRegistered()
    {
        lock (SyncLock)
        {
            if (_builtInHandlersRegistered)
                return;
            _builtInHandlersRegistered = true;
        }

        RegisterHandler(new SurfaceBlendHistoryHandler());
        RegisterHandler(new CurveBlendHistoryHandler());
    }

    private static IFeatureHistoryHandler[] SnapshotHandlers()
    {
        EnsureBuiltInHandlersRegistered();
        lock (SyncLock)
        {
            return RegisteredHandlers.ToArray();
        }
    }

    public static void Start()
    {
        EnsureBuiltInHandlersRegistered();
        if (_started) return;
        _started = true;

        RhinoDoc.ReplaceRhinoObject += OnReplaceRhinoObject;
        RhinoDoc.UndeleteRhinoObject += OnUndeleteRhinoObject;
        RhinoDoc.AddRhinoObject += OnAddRhinoObject;
        Command.UndoRedo += OnUndoRedo;
        Command.BeginCommand += OnBeginCommand;
        Command.EndCommand += OnEndCommand;
    }

    public static void Stop()
    {
        if (!_started) return;
        _started = false;

        RhinoDoc.ReplaceRhinoObject -= OnReplaceRhinoObject;
        RhinoDoc.UndeleteRhinoObject -= OnUndeleteRhinoObject;
        RhinoDoc.AddRhinoObject -= OnAddRhinoObject;
        Command.UndoRedo -= OnUndoRedo;
        Command.BeginCommand -= OnBeginCommand;
        Command.EndCommand -= OnEndCommand;

        if (_idleHooked)
        {
            RhinoApp.Idle -= OnRhinoIdle;
            _idleHooked = false;
        }

        lock (SyncLock)
        {
            DirtyParentsByDoc.Clear();
            UndoDirtyParentsByDoc.Clear();
            ReplayedByRhinoByDoc.Clear();
            PreSelectedLegacyPurgeByDoc.Clear();
        }
    }

    /// <summary>
    /// Builds a native Rhino HistoryRecord linking a committed FreeformBlend surface to all distinct
    /// parent objects so Rhino commands (_HistoryPurge, _SelChildren, _SelParents, ReplayHistory) recognize it.
    /// </summary>
    public static HistoryRecord? BuildSurfaceHistoryRecord(RhinoDoc doc, BlendDefinition def)
    {
        if (!def.AutoUpdateHistory || FreeformBlendCommand.Instance is null)
            return null;

        var parentIds = new HashSet<Guid>();
        foreach (var seg in def.Side1Segments)
        {
            if (seg.ObjectId != Guid.Empty) parentIds.Add(seg.ObjectId);
            if (seg.SupportObjectId != Guid.Empty) parentIds.Add(seg.SupportObjectId);
        }
        foreach (var seg in def.Side2Segments)
        {
            if (seg.ObjectId != Guid.Empty) parentIds.Add(seg.ObjectId);
            if (seg.SupportObjectId != Guid.Empty) parentIds.Add(seg.SupportObjectId);
        }

        return BuildHistoryRecordCore(doc, FreeformBlendCommand.Instance, BlendDefinition.HistoryVersion, parentIds);
    }

    /// <summary>
    /// Builds a native Rhino HistoryRecord linking a committed FreeformCurveBlend curve to its parent objects.
    /// </summary>
    public static HistoryRecord? BuildCurveHistoryRecord(RhinoDoc doc, CurveBlendDefinition def)
    {
        if (!def.CreateHistory || FreeformCurveBlendCommand.Instance is null)
            return null;

        var parentIds = new HashSet<Guid>();
        if (def.Side1Anchor.ObjectId != Guid.Empty) parentIds.Add(def.Side1Anchor.ObjectId);
        if (def.Side2Anchor.ObjectId != Guid.Empty) parentIds.Add(def.Side2Anchor.ObjectId);

        return BuildHistoryRecordCore(doc, FreeformCurveBlendCommand.Instance, CurveBlendDefinition.HistoryVersion, parentIds);
    }

    /// <summary>
    /// Shared helper building a native Rhino <see cref="HistoryRecord"/> for any command and set of parent IDs.
    /// </summary>
    public static HistoryRecord? BuildHistoryRecordCore(
        RhinoDoc doc,
        Command command,
        int historyVersion,
        IEnumerable<Guid> parentIds)
    {
        if (doc is null || command is null || parentIds is null)
            return null;

        var distinct = new HashSet<Guid>();
        foreach (Guid id in parentIds)
        {
            if (id != Guid.Empty && doc.Objects.FindId(id) is not null)
                distinct.Add(id);
        }

        if (distinct.Count == 0)
            return null;

        var history = new HistoryRecord(command, historyVersion)
        {
            CopyOnReplaceObject = false
        };

        int slot = 0;
        foreach (Guid parentId in distinct)
        {
            using var objRef = new ObjRef(doc, parentId);
            if (history.SetObjRef(slot, objRef))
                slot++;
        }

        if (slot == 0)
        {
            history.Dispose();
            return null;
        }

        return history;
    }

    /// <summary>
    /// Prepares an existing <see cref="RhinoObject"/> before the plugin itself calls
    /// <c>doc.Objects.Replace</c> so Rhino's native Broken History warning is never triggered
    /// by legitimate plugin Edit commits or history cascade updates.
    /// </summary>
    public static bool PrepareObjectForManagedReplace(RhinoObject targetObj, bool keepNativeHistory)
    {
        if (targetObj is null || !targetObj.HasHistoryRecord())
            return false;

        if (keepNativeHistory)
        {
            targetObj.SetCopyHistoryOnReplace(true);
            return true;
        }

        targetObj.DeleteHistoryRecord();
        return false;
    }

    /// <summary>
    /// Restores or updates the native <see cref="HistoryRecord"/> on a replaced object after
    /// a managed plugin replace, ensuring <c>CopyOnReplaceObject</c> returns to <c>false</c>.
    /// </summary>
    public static void FinalizeManagedReplaceHistory(RhinoObject replacedObj, HistoryRecord? nativeHistory)
    {
        if (replacedObj is null)
            return;

        if (nativeHistory is not null)
        {
            replacedObj.SetHistory(nativeHistory);
        }
        else if (replacedObj.HasHistoryRecord())
        {
            replacedObj.DeleteHistoryRecord();
        }
    }

    /// <summary>
    /// Restores <c>CopyOnReplaceObject = false</c> if a managed replace failed after
    /// <see cref="PrepareObjectForManagedReplace"/> temporarily enabled it.
    /// </summary>
    public static void RevertPreparedReplace(RhinoObject targetObj, bool enabledCopyOnReplace)
    {
        if (enabledCopyOnReplace && targetObj is not null && targetObj.HasHistoryRecord())
            targetObj.SetCopyHistoryOnReplace(false);
    }

    /// <summary>
    /// Handles Rhino's native ReplayHistory callback for FreeformBlend surfaces.
    /// </summary>
    public static bool TryReplaySurfaceHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (existing.Id == BlendEditSession.ActiveEditedBlendId || existing.Id == ActiveSessionManager.ActiveEditedObjectId)
        {
            // Never return true without updating result — Rhino deletes un-updated replay results.
            if (existing.Geometry is global::Rhino.Geometry.Brep keepBrep)
            {
                using var copy = keepBrep.DuplicateBrep();
                if (copy is not null && result.UpdateToBrep(copy, existing.Attributes.Duplicate()))
                    return true;
            }
            return false;
        }

        if (!BlendDefinition.TryReadFromObject(existing, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        if (def.GroupFeatureId != Guid.Empty && def.GroupFeatureId == BlendEditSession.ActiveEditedBlendGroupId)
        {
            if (existing.Geometry is global::Rhino.Geometry.Brep keepGroupBrep)
            {
                using var copy = keepGroupBrep.DuplicateBrep();
                if (copy is not null && result.UpdateToBrep(copy, existing.Attributes.Duplicate()))
                    return true;
            }
            return false;
        }

        var overrides = BlendDefinition.BuildValidatedPreTrimOverrides(replay.Document, def);
        try
        {
            if (!BlendSolveService.TrySolve(replay.Document, def, out var output, out _, parentBrepOverrides: overrides) ||
                output is null || output.Breps.Count == 0)
            {
                return false;
            }

            using (output)
            {
                int idx = System.Math.Clamp(def.MemberIndex, 0, output.Breps.Count - 1);
                var attrs = existing.Attributes.Duplicate();
                def.OwnerObjectId = existing.Id;
                def.WriteToAttributes(attrs);
                if (!result.UpdateToBrep(output.Breps[idx], attrs))
                    return false;

                MarkReplayedByRhino(replay.Document.RuntimeSerialNumber, existing.Id);
                return true;
            }
        }
        finally
        {
            foreach (var ov in overrides.Values)
                ov.Dispose();
        }
    }

    /// <summary>
    /// Handles Rhino's native ReplayHistory callback for FreeformCurveBlend curves.
    /// </summary>
    public static bool TryReplayCurveHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (existing.Id == CurveBlendSession.ActiveEditedCurveId || existing.Id == ActiveSessionManager.ActiveEditedObjectId)
        {
            // Never return true without updating result — Rhino deletes un-updated replay results.
            if (existing.Geometry is global::Rhino.Geometry.Curve keepCurve)
            {
                using var copy = keepCurve.DuplicateCurve();
                if (copy is not null && result.UpdateToCurve(copy, existing.Attributes.Duplicate()))
                    return true;
            }
            return false;
        }

        if (!CurveBlendDefinition.TryReadFromObject(existing, out var curveDef) || curveDef is null || !curveDef.CreateHistory)
            return false;

        if (curveDef.OwnerObjectId != Guid.Empty && existing.Id != curveDef.OwnerObjectId)
            return false;

        if (!CurveBlendSolveService.TrySolve(replay.Document, curveDef, out var curveOutput, out _) || curveOutput is null)
            return false;

        using (curveOutput)
        {
            var attrs = existing.Attributes.Duplicate();
            if (curveDef.Parameters.ClosestPoint)
                curveDef.Side2Anchor = curveOutput.ResolvedSide2Anchor;
            curveDef.WriteToAttributes(attrs);
            if (!result.UpdateToCurve(curveOutput.Curve, attrs))
                return false;

            MarkReplayedByRhino(replay.Document.RuntimeSerialNumber, existing.Id);
            return true;
        }
    }

    /// <summary>
    /// Executes <paramref name="action"/> while suppressing parent-dirty tracking so managed
    /// post-replay COS/trim updates never trigger recursive history cascades.
    /// </summary>
    public static void RunWithoutDirtyTracking(Action action)
    {
        ArgumentNullException.ThrowIfNull(action);
        bool prev = _isUpdating;
        _isUpdating = true;
        try
        {
            action();
        }
        finally
        {
            _isUpdating = prev;
        }
    }

    /// <summary>
    /// Marks <paramref name="objectId"/> as already updated natively by Rhino's ReplayHistory during this turn
    /// so the idle cascade watcher will not redundantly re-solve it.
    /// </summary>
    public static void MarkReplayedByRhino(uint docSerial, Guid objectId)
    {
        lock (SyncLock)
        {
            if (!ReplayedByRhinoByDoc.TryGetValue(docSerial, out var set))
            {
                set = new HashSet<Guid>();
                ReplayedByRhinoByDoc[docSerial] = set;
            }
            set.Add(objectId);
        }
    }

    private static bool IsAnyLiveSessionMutating() =>
        ActiveSessionManager.IsAnySessionMutatingLiveObject
        || BlendEditSession.IsMutatingLiveObject
        || CurveBlendSession.IsMutatingLiveObject;

    private static void OnBeginCommand(object? sender, CommandEventArgs e)
    {
        try
        {
            if (e.Document is null || !e.CommandEnglishName.Equals("HistoryPurge", StringComparison.OrdinalIgnoreCase))
                return;

            var handlers = SnapshotHandlers();
            var legacySelected = new HashSet<Guid>();
            foreach (var rhObj in e.Document.Objects.GetSelectedObjects(includeLights: false, includeGrips: false))
            {
                foreach (var h in handlers)
                {
                    try
                    {
                        if (h.HandlesObject(rhObj) && !h.UsesNativeHistory(rhObj))
                        {
                            legacySelected.Add(rhObj.Id);
                            break;
                        }
                    }
                    catch
                    {
                        // Isolate failing handlers so other history handlers keep functioning.
                    }
                }
            }

            lock (SyncLock)
            {
                PreSelectedLegacyPurgeByDoc[e.Document.RuntimeSerialNumber] = legacySelected;
            }
        }
        catch
        {
            // Never throw out of Rhino Command.BeginCommand.
        }
    }

    private static void OnEndCommand(object? sender, CommandEventArgs e)
    {
        try
        {
            if (e.Document is null || !e.CommandEnglishName.Equals("HistoryPurge", StringComparison.OrdinalIgnoreCase))
                return;

            HashSet<Guid>? preSelectedLegacy;
            lock (SyncLock)
            {
                PreSelectedLegacyPurgeByDoc.Remove(e.Document.RuntimeSerialNumber, out preSelectedLegacy);
            }

            if (e.CommandResult == Result.Cancel)
                return;

            PurgeMetadataForHistoryPurgedObjects(e.Document, preSelectedLegacy);
        }
        catch
        {
            // Never throw out of Rhino Command.EndCommand.
        }
    }

    private static void PurgeMetadataForHistoryPurgedObjects(RhinoDoc doc, HashSet<Guid>? preSelectedLegacy)
    {
        var handlers = SnapshotHandlers();
        ObjectType combinedFilter = ObjectType.None;
        foreach (var h in handlers)
            combinedFilter |= h.ObjectTypeFilter;
        if (combinedFilter == ObjectType.None)
            return;

        var toPurge = new List<(RhinoObject Obj, IFeatureHistoryHandler Handler)>();

        foreach (var rhObj in doc.Objects.GetObjectList(new ObjectEnumeratorSettings
        {
            NormalObjects = true,
            LockedObjects = false,
            HiddenObjects = true,
            DeletedObjects = false,
            ObjectTypeFilter = combinedFilter
        }))
        {
            foreach (var h in handlers)
            {
                if (!h.HandlesObject(rhObj))
                    continue;

                bool usesNative = h.UsesNativeHistory(rhObj);
                bool nativePurged = usesNative && !rhObj.HasHistoryRecord();
                bool legacyPreSelected = !usesNative && preSelectedLegacy is not null && preSelectedLegacy.Contains(rhObj.Id);
                if (nativePurged || legacyPreSelected)
                    toPurge.Add((rhObj, h));
            }
        }

        if (toPurge.Count == 0)
            return;

        uint undoSerial = doc.BeginUndoRecord("Purge FreeformBlend History");
        _isUpdating = true;
        try
        {
            foreach (var (rhObj, handler) in toPurge)
            {
                try
                {
                    handler.PurgeMetadata(doc, rhObj);
                }
                catch
                {
                    // Isolate failing handlers during metadata purge.
                }
            }
        }
        finally
        {
            _isUpdating = false;
            doc.EndUndoRecord(undoSerial);
        }

        RhinoApp.WriteLine($"FreeformBlend: Purged history metadata from {toPurge.Count} object(s).");
    }

    private static void OnUndoRedo(object? sender, UndoRedoEventArgs e)
    {
        if (e.IsBeginUndo || e.IsBeginRedo)
            _undoRedoDepth++;
        else if (e.IsEndUndo || e.IsEndRedo)
            _undoRedoDepth = System.Math.Max(0, _undoRedoDepth - 1);
    }

    private static void OnReplaceRhinoObject(object? sender, RhinoReplaceObjectEventArgs e)
    {
        if (_isUpdating || IsAnyLiveSessionMutating() || e.Document is null || e.ObjectId == Guid.Empty)
            return;

        MarkParentDirty(e.Document.RuntimeSerialNumber, e.ObjectId, _undoRedoDepth > 0);
    }

    private static void OnUndeleteRhinoObject(object? sender, RhinoObjectEventArgs e)
    {
        if (_isUpdating || IsAnyLiveSessionMutating() || e.TheObject?.Document is null || e.ObjectId == Guid.Empty)
            return;

        MarkParentDirty(e.TheObject.Document.RuntimeSerialNumber, e.ObjectId, _undoRedoDepth > 0);
    }

    private static void OnAddRhinoObject(object? sender, RhinoObjectEventArgs e)
    {
        if (_isUpdating || IsAnyLiveSessionMutating() || e.TheObject?.Document is null || e.ObjectId == Guid.Empty)
            return;

        MarkParentDirty(e.TheObject.Document.RuntimeSerialNumber, e.ObjectId, _undoRedoDepth > 0);
    }

    private static void MarkParentDirty(uint docSerial, Guid objectId, bool fromUndoRedo)
    {
        lock (SyncLock)
        {
            var targetMap = fromUndoRedo ? UndoDirtyParentsByDoc : DirtyParentsByDoc;
            if (!targetMap.TryGetValue(docSerial, out var set))
            {
                set = new HashSet<Guid>();
                targetMap[docSerial] = set;
            }
            set.Add(objectId);

            if (!_idleHooked)
            {
                _idleHooked = true;
                RhinoApp.Idle += OnRhinoIdle;
            }
        }
    }

    private static void OnRhinoIdle(object? sender, EventArgs e)
    {
        try
        {
            Dictionary<uint, HashSet<Guid>> normalBatch;
            Dictionary<uint, HashSet<Guid>> undoBatch;
            Dictionary<uint, HashSet<Guid>> replayedBatch;

            lock (SyncLock)
            {
                if (_idleHooked)
                {
                    RhinoApp.Idle -= OnRhinoIdle;
                    _idleHooked = false;
                }

                normalBatch = new Dictionary<uint, HashSet<Guid>>(DirtyParentsByDoc);
                undoBatch = new Dictionary<uint, HashSet<Guid>>(UndoDirtyParentsByDoc);
                replayedBatch = new Dictionary<uint, HashSet<Guid>>(ReplayedByRhinoByDoc);
                DirtyParentsByDoc.Clear();
                UndoDirtyParentsByDoc.Clear();
                ReplayedByRhinoByDoc.Clear();
            }

            // 1. Always refresh any open live creation / Query Edit preview session (even after Undo/Redo).
            foreach (var (docSerial, ids) in undoBatch)
            {
                try { ActiveSessionManager.NotifyParentsChanged(docSerial, ids); }
                catch { /* Keep processing remaining documents. */ }
            }

            foreach (var (docSerial, ids) in normalBatch)
            {
                try { ActiveSessionManager.NotifyParentsChanged(docSerial, ids); }
                catch { /* Keep processing remaining documents. */ }
            }

            // 2. Auto-update committed feature objects for non-undo edits
            // (skipping any object already updated natively by Rhino's ReplayHistory in this turn).
            foreach (var (docSerial, changedParents) in normalBatch)
            {
                var doc = RhinoDoc.FromRuntimeSerialNumber(docSerial);
                if (doc is null)
                    continue;

                replayedBatch.TryGetValue(docSerial, out var alreadyReplayed);
                try { UpdateCommittedFeatures(doc, changedParents, alreadyReplayed); }
                catch { /* Never crash RhinoApp.Idle if a single document update throws. */ }
            }
        }
        catch
        {
            // Never allow unhandled exceptions to escape RhinoApp.Idle.
        }
    }

    private static void UpdateCommittedFeatures(
        RhinoDoc doc,
        HashSet<Guid> initialChangedParents,
        HashSet<Guid>? alreadyReplayed)
    {
        if (initialChangedParents.Count == 0)
            return;

        var handlers = SnapshotHandlers();
        ObjectType combinedFilter = ObjectType.None;
        foreach (var h in handlers)
            combinedFilter |= h.ObjectTypeFilter;
        if (combinedFilter == ObjectType.None)
            return;

        Guid activeEditedId = ActiveSessionManager.ActiveEditedObjectId;
        Guid activeEditedBlendId = BlendEditSession.ActiveEditedBlendId;
        Guid activeEditedCurveId = CurveBlendSession.ActiveEditedCurveId;

        var trackedEntries = new List<(Guid ChildId, IFeatureHistoryHandler Handler, IReadOnlyList<Guid> ParentIds)>();

        foreach (var rhObj in doc.Objects.GetObjectList(new ObjectEnumeratorSettings
        {
            NormalObjects = true,
            LockedObjects = false,
            HiddenObjects = false,
            DeletedObjects = false,
            ObjectTypeFilter = combinedFilter
        }))
        {
            Guid id = rhObj.Id;
            if (id == activeEditedId || id == activeEditedBlendId || id == activeEditedCurveId || rhObj.IsLocked)
                continue;

            var layer = doc.Layers.FindIndex(rhObj.Attributes.LayerIndex);
            if (layer is { IsLocked: true })
                continue;

            foreach (var h in handlers)
            {
                if (!h.IsAutoUpdateEnabled(rhObj))
                    continue;

                if (h.UsesNativeHistory(rhObj) && !rhObj.HasHistoryRecord())
                    continue;

                if (h.TryGetParentIds(rhObj, out var parentIds) && parentIds.Count > 0)
                    trackedEntries.Add((id, h, parentIds));
            }
        }

        var frontier = new HashSet<Guid>(initialChangedParents);
        var updatedIds = alreadyReplayed is not null
            ? new HashSet<Guid>(alreadyReplayed)
            : new HashSet<Guid>();
        int actuallyUpdatedCount = 0;
        uint undoSerial = 0;

        _isUpdating = true;
        try
        {
            // Phase 0: Live In-Place self-edit re-alignment (Alias-style Sculpt with Live Align).
            // Handles Move/Gumball, PointsOn, Rebuild, ChangeDegree on In-Place Align / Symmetry Align objects
            // (including objects with zero document parents such as World XZ Symmetry Align).
            foreach (Guid editedId in initialChangedParents)
            {
                if (editedId == Guid.Empty ||
                    editedId == activeEditedId ||
                    editedId == activeEditedBlendId ||
                    editedId == activeEditedCurveId ||
                    updatedIds.Contains(editedId))
                {
                    continue;
                }

                var editedObj = doc.Objects.FindId(editedId);
                if (editedObj is null || editedObj.IsLocked)
                    continue;

                var editedLayer = doc.Layers.FindIndex(editedObj.Attributes.LayerIndex);
                if (editedLayer is { IsLocked: true })
                    continue;

                foreach (var h in handlers)
                {
                    if (!h.IsAutoUpdateEnabled(editedObj) || h.UsesNativeHistory(editedObj))
                        continue;

                    if (undoSerial == 0)
                        undoSerial = doc.BeginUndoRecord("Update FreeformBlend History");

                    bool selfUpdated = false;
                    try
                    {
                        selfUpdated = h.TryUpdateForSelfEdit(doc, editedObj);
                    }
                    catch
                    {
                        // Isolate failing handlers so remaining updates still run cleanly.
                    }

                    if (selfUpdated)
                    {
                        updatedIds.Add(editedId);
                        actuallyUpdatedCount++;
                        frontier.Add(editedId);
                        break;
                    }
                }
            }

            for (int depth = 0; trackedEntries.Count > 0 && depth < MaxCascadeDepth && frontier.Count > 0; depth++)
            {
                var nextFrontier = new HashSet<Guid>();

                foreach (var (childId, handler, parentIds) in trackedEntries)
                {
                    if (updatedIds.Contains(childId))
                        continue;

                    if (!ReferencesAny(parentIds, frontier))
                        continue;

                    var existing = doc.Objects.FindId(childId);
                    if (existing is null || existing.IsLocked)
                        continue;

                    var existingLayer = doc.Layers.FindIndex(existing.Attributes.LayerIndex);
                    if (existingLayer is { IsLocked: true })
                        continue;

                    if (undoSerial == 0)
                        undoSerial = doc.BeginUndoRecord("Update FreeformBlend History");

                    bool updated = false;
                    try
                    {
                        updated = handler.TryUpdateForParentChange(doc, existing, frontier);
                    }
                    catch
                    {
                        // Isolate failing handlers so remaining features in the cascade still update cleanly.
                    }

                    if (updated)
                    {
                        updatedIds.Add(childId);
                        actuallyUpdatedCount++;
                        nextFrontier.Add(childId);
                    }
                }

                frontier = nextFrontier;
            }
        }
        finally
        {
            if (undoSerial != 0)
                doc.EndUndoRecord(undoSerial);

            _isUpdating = false;
        }

        if (actuallyUpdatedCount > 0)
            doc.Views.Redraw();
    }

    private static bool ReferencesAny(IReadOnlyList<Guid> parentIds, HashSet<Guid> frontier)
    {
        for (int i = 0; i < parentIds.Count; i++)
        {
            Guid pid = parentIds[i];
            if (pid != Guid.Empty && frontier.Contains(pid))
                return true;
        }
        return false;
    }

    // --- Built-in handlers preserving 100% of existing Surface Blend & Curve Blend behavior ---

    private sealed class SurfaceBlendHistoryHandler : IFeatureHistoryHandler
    {
        private HashSet<Guid>? _lastPassParentSet;
        private readonly HashSet<Guid> _updatedGroupsInPass = new();

        public string DictionaryKey => BlendDefinition.DictionaryKey;
        public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface;

        public bool HandlesObject(RhinoObject obj) =>
            BlendDefinition.TryReadFromObject(obj, out var def) && def is not null;

        public bool UsesNativeHistory(RhinoObject obj) =>
            BlendDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

        public bool IsAutoUpdateEnabled(RhinoObject obj)
        {
            if (!BlendDefinition.TryReadFromObject(obj, out var def) || def is null || !def.AutoUpdateHistory)
                return false;

            if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
                return false;

            return true;
        }

        public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
        {
            if (!BlendDefinition.TryReadFromObject(obj, out var def) || def is null)
            {
                parentIds = Array.Empty<Guid>();
                return false;
            }

            var ids = new List<Guid>(def.Side1Segments.Count + def.Side2Segments.Count);
            foreach (var s in def.Side1Segments)
            {
                if (s.ObjectId != Guid.Empty) ids.Add(s.ObjectId);
                if (s.SupportObjectId != Guid.Empty) ids.Add(s.SupportObjectId);
            }
            foreach (var s in def.Side2Segments)
            {
                if (s.ObjectId != Guid.Empty) ids.Add(s.ObjectId);
                if (s.SupportObjectId != Guid.Empty) ids.Add(s.SupportObjectId);
            }

            parentIds = ids;
            return ids.Count > 0;
        }

        public bool TryUpdateForParentChange(RhinoDoc doc, RhinoObject childObj, HashSet<Guid> changedParentIds)
        {
            if (!BlendDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.AutoUpdateHistory)
                return false;

            if (def.GroupFeatureId != Guid.Empty && def.GroupFeatureId == BlendEditSession.ActiveEditedBlendGroupId)
                return false;

            if (!ReferenceEquals(_lastPassParentSet, changedParentIds))
            {
                _lastPassParentSet = changedParentIds;
                _updatedGroupsInPass.Clear();
            }

            if (def.GroupFeatureId != Guid.Empty && !_updatedGroupsInPass.Add(def.GroupFeatureId))
                return false;

            var overrides = BlendDefinition.BuildValidatedPreTrimOverrides(doc, def);
            try
            {
                if (!BlendSolveService.TrySolve(doc, def, out var output, out _, parentBrepOverrides: overrides) ||
                    output is null || output.Breps.Count == 0)
                {
                    return false;
                }

                using (output)
                {
                    var existingMembers = GroupedBrepCommitHelper.CollectLiveMemberIds(doc, childObj.Id, def.MemberObjectIds);
                    if (existingMembers.Count == 0)
                        return false;

                    int groupIndex = GroupedBrepCommitHelper.ResolveGroupIndex(
                        doc, existingMembers, def.RhinoGroupIndex, needsGroup: output.Breps.Count > 1);

                    var updatedIds = GroupedBrepCommitHelper.CommitOrUpdateGroup(
                        doc,
                        output.Breps,
                        existingMembers,
                        groupIndex,
                        keepNativeHistory: def.UsesNativeHistory,
                        buildHistoryRecord: () => BuildSurfaceHistoryRecord(doc, def),
                        applyMemberAttributes: (rhObj, attrs, memberIdx, allMemberIds, grpIdx, hasNativeHistory) =>
                        {
                            var memberDef = def.Clone();
                            memberDef.OwnerObjectId = rhObj.Id;
                            memberDef.MemberIndex = memberIdx;
                            memberDef.MemberObjectIds = new List<Guid>(allMemberIds);
                            memberDef.RhinoGroupIndex = grpIdx;
                            memberDef.UsesNativeHistory = hasNativeHistory;
                            memberDef.WriteToAttributes(attrs);
                        });

                    return updatedIds.Count > 0;
                }
            }
            finally
            {
                foreach (var ov in overrides.Values)
                    ov.Dispose();
            }
        }

        public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
        {
            var attrs = obj.Attributes.Duplicate();
            BlendDefinition.RemoveFromAttributes(attrs);
            doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
        }
    }

    private sealed class CurveBlendHistoryHandler : IFeatureHistoryHandler
    {
        public string DictionaryKey => CurveBlendDefinition.DictionaryKey;
        public ObjectType ObjectTypeFilter => ObjectType.Curve;

        public bool HandlesObject(RhinoObject obj) =>
            CurveBlendDefinition.TryReadFromObject(obj, out var def) && def is not null;

        public bool UsesNativeHistory(RhinoObject obj) =>
            CurveBlendDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

        public bool IsAutoUpdateEnabled(RhinoObject obj)
        {
            if (!CurveBlendDefinition.TryReadFromObject(obj, out var def) || def is null || !def.CreateHistory)
                return false;

            if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
                return false;

            return true;
        }

        public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
        {
            if (!CurveBlendDefinition.TryReadFromObject(obj, out var def) || def is null)
            {
                parentIds = Array.Empty<Guid>();
                return false;
            }

            var ids = new List<Guid>(2);
            if (def.Side1Anchor.ObjectId != Guid.Empty) ids.Add(def.Side1Anchor.ObjectId);
            if (def.Side2Anchor.ObjectId != Guid.Empty) ids.Add(def.Side2Anchor.ObjectId);

            parentIds = ids;
            return ids.Count > 0;
        }

        public bool TryUpdateForParentChange(RhinoDoc doc, RhinoObject childObj, HashSet<Guid> changedParentIds)
        {
            if (!CurveBlendDefinition.TryReadFromObject(childObj, out var curveDef) || curveDef is null || !curveDef.CreateHistory)
                return false;

            if (!CurveBlendSolveService.TrySolve(doc, curveDef, out var curveOutput, out _) || curveOutput is null)
                return false;

            using (curveOutput)
            {
                Guid curveId = childObj.Id;
                var preservedModes = childObj.GetActiveVisualAnalysisModes();
                var attrs = childObj.Attributes.Duplicate();
                if (curveDef.Parameters.ClosestPoint)
                    curveDef.Side2Anchor = curveOutput.ResolvedSide2Anchor;
                curveDef.WriteToAttributes(attrs);

                bool preparedCopy = PrepareObjectForManagedReplace(childObj, keepNativeHistory: curveDef.UsesNativeHistory);
                using var objRef = new ObjRef(doc, curveId);
                if (!doc.Objects.Replace(objRef, curveOutput.Curve))
                {
                    RevertPreparedReplace(childObj, preparedCopy);
                    return false;
                }

                var replaced = doc.Objects.FindId(curveId);
                if (replaced is not null)
                {
                    doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                    using var h = curveDef.UsesNativeHistory ? BuildCurveHistoryRecord(doc, curveDef) : null;
                    FinalizeManagedReplaceHistory(replaced, h);
                    if (preservedModes is { Length: > 0 })
                    {
                        foreach (var mode in preservedModes)
                        {
                            if (mode is not null && !replaced.InVisualAnalysisMode(mode))
                                replaced.EnableVisualAnalysisMode(mode, true);
                        }
                    }
                }

                return true;
            }
        }

        public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
        {
            var attrs = obj.Attributes.Duplicate();
            CurveBlendDefinition.RemoveFromAttributes(attrs);
            doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
        }
    }
}
