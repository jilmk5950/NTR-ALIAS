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
/// <see cref="IFeatureHistoryHandler"/> implementation for Alias-style Freeform Curve Fillets.
/// Integrates with Rhino's native <see cref="HistoryRecord"/> (<c>ReplayHistory</c>),
/// <see cref="BlendHistoryManager"/> parent-change cascades, non-destructive free-curve
/// re-trimming/restoration, and <c>_HistoryPurge</c> cleanup without self-triggered replay loops.
/// </summary>
public sealed class CurveFilletHistoryHandler : IFeatureHistoryHandler
{
    private static readonly object PostReplayLock = new();
    private static readonly Dictionary<uint, HashSet<Guid>> PendingPostReplaySync = new();
    private static readonly Dictionary<Guid, uint> SelfWrittenParentSerials = new();
    private static bool _postReplayIdleHooked;
    private static bool _isSyncingPostReplay;

    /// <summary>
    /// Command instance owning native Curve Fillet <see cref="HistoryRecord"/> entries
    /// (assigned by <c>FreeformCurveFilletCommand</c> on construction).
    /// </summary>
    public static Command? CurveFilletCommandInstance { get; set; }

    /// <summary>
    /// Optional runtime ID of the Curve Fillet currently being live-edited in an interactive session,
    /// preventing <see cref="TryReplayCurveFilletHistory"/> from overwriting or deleting active previews.
    /// </summary>
    public static Guid ActiveEditedFilletId { get; set; } = Guid.Empty;

    public string DictionaryKey => CurveFilletDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Curve;

    public bool HandlesObject(RhinoObject obj) =>
        CurveFilletDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        CurveFilletDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!CurveFilletDefinition.TryReadFromObject(obj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        // Ignore copied/mirrored/pasted duplicates so they never snap back to the original parents.
        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!CurveFilletDefinition.TryReadFromObject(obj, out var def) || def is null)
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
        if (!CurveFilletDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        var preTrimOverrides = CurveFilletDefinition.BuildValidatedPreTrimOverrides(doc, def);
        try
        {
            if (!CurveFilletSolveService.TrySolve(
                    doc, def, out var output, out _,
                    parentCurveOverrides: preTrimOverrides,
                    viewport: null,
                    preferSavedViewDirection: true) || output is null)
            {
                return false;
            }

            using (output)
            {
                if (HasActiveFreeCurveTrim(def))
                {
                    RunWithNativeHistoryUpdatePaused(() =>
                        SyncParentTrimsForHistory(doc, def, output, preTrimOverrides));
                }

                Guid filletId = childObj.Id;
                using var attrs = childObj.Attributes.Duplicate();
                def.WriteToAttributes(attrs);

                bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                    childObj, keepNativeHistory: def.UsesNativeHistory);

                using var objRef = new ObjRef(doc, filletId);
                if (!doc.Objects.Replace(objRef, output.Curve))
                {
                    BlendHistoryManager.RevertPreparedReplace(childObj, preparedCopy);
                    return false;
                }

                var replaced = doc.Objects.FindId(filletId);
                if (replaced is not null)
                {
                    doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                    using var history = def.UsesNativeHistory ? BuildCurveFilletHistoryRecord(doc, def) : null;
                    BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, history);
                }

                return true;
            }
        }
        finally
        {
            foreach (var c in preTrimOverrides.Values)
                c.Dispose();
        }
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        CurveFilletDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    /// <summary>
    /// Builds a native Rhino <see cref="HistoryRecord"/> linking a committed Curve Fillet to its
    /// distinct parent curve/Brep objects.
    /// </summary>
    public static HistoryRecord? BuildCurveFilletHistoryRecord(
        RhinoDoc doc,
        CurveFilletDefinition def,
        Command? command = null)
    {
        if (doc is null || def is null || !def.AutoUpdateHistory)
            return null;

        Command? cmd = command ?? CurveFilletCommandInstance;
        if (cmd is null)
            return null;

        return BlendHistoryManager.BuildHistoryRecordCore(
            doc,
            cmd,
            CurveFilletDefinition.HistoryVersion,
            def.GetDistinctParentIds());
    }

    /// <summary>
    /// Handles Rhino's native <see cref="Command.ReplayHistory"/> callback for Freeform Curve Fillets.
    /// </summary>
    public static bool TryReplayCurveFilletHistory(ReplayHistoryData replay)
    {
        if (replay?.Document is null || replay.Results is null || replay.Results.Length == 0)
            return false;

        var result = replay.Results[0];
        RhinoObject? existing = result.ExistingObject;
        if (existing is null)
            return false;

        if (existing.Id == ActiveSessionManager.ActiveEditedObjectId ||
            (ActiveEditedFilletId != Guid.Empty && existing.Id == ActiveEditedFilletId) ||
            _isSyncingPostReplay)
        {
            // Never return true without updating result -- Rhino deletes un-updated replay results.
            return PreserveExistingReplayCurve(existing, result);
        }

        if (!CurveFilletDefinition.TryReadFromObject(existing, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        if (IsSelfTriggeredParentReplay(replay.Document, def))
            return PreserveExistingReplayCurve(existing, result);

        var preTrimOverrides = CurveFilletDefinition.BuildValidatedPreTrimOverrides(replay.Document, def);
        try
        {
            if (!CurveFilletSolveService.TrySolve(
                    replay.Document, def, out var output, out _,
                    parentCurveOverrides: preTrimOverrides,
                    viewport: null,
                    preferSavedViewDirection: true) || output is null)
            {
                return false;
            }

            using (output)
            {
                using var attrs = existing.Attributes.Duplicate();
                def.WriteToAttributes(attrs);
                if (!result.UpdateToCurve(output.Curve, attrs))
                    return false;

                BlendHistoryManager.MarkReplayedByRhino(replay.Document.RuntimeSerialNumber, existing.Id);

                if (HasActiveFreeCurveTrim(def))
                    SchedulePostReplaySync(replay.Document.RuntimeSerialNumber, existing.Id);

                return true;
            }
        }
        finally
        {
            foreach (var c in preTrimOverrides.Values)
                c.Dispose();
        }
    }

    /// <summary>
    /// Applies non-destructive trimming/extension to enabled FreeCurve parents and updates
    /// <see cref="CurveFilletDefinition.Side1PreTrim"/> / <see cref="CurveFilletDefinition.Side2PreTrim"/>.
    /// Safe to call from both commit flows and history replay.
    /// </summary>
    public static bool SyncParentTrimsForHistory(
        RhinoDoc doc,
        CurveFilletDefinition def,
        RhinoCurveFilletOutput output,
        IReadOnlyDictionary<Guid, Curve>? preTrimOverrides = null)
    {
        bool changed = false;
        var trimmedIds = new HashSet<Guid>();

        if (def.TrimSide1 && def.CanTrimSide1 && output.Side1TrimmedPreview is not null && output.Side1TrimmedPreview.IsValid)
        {
            if (TryTrimOrExtendParentCurve(
                    doc, def.Side1Anchor.ObjectId, output.Side1TrimmedPreview,
                    preTrimOverrides, out PreTrimCurveSnapshot? snap1))
            {
                def.Side1PreTrim?.Dispose();
                def.Side1PreTrim = snap1;
                trimmedIds.Add(def.Side1Anchor.ObjectId);
                changed = true;
            }
        }

        if (def.TrimSide2 && def.CanTrimSide2 && output.Side2TrimmedPreview is not null && output.Side2TrimmedPreview.IsValid)
        {
            if (!trimmedIds.Contains(def.Side2Anchor.ObjectId) &&
                TryTrimOrExtendParentCurve(
                    doc, def.Side2Anchor.ObjectId, output.Side2TrimmedPreview,
                    preTrimOverrides, out PreTrimCurveSnapshot? snap2))
            {
                def.Side2PreTrim?.Dispose();
                def.Side2PreTrim = snap2;
                changed = true;
            }
        }

        if (changed)
            RecordParentSerialSnapshot(doc, def);

        return changed;
    }

    /// <summary>
    /// Restores a previously trimmed FreeCurve parent back to its pre-trim geometry when
    /// the user unchecks Trim during Query Edit (validated against the post-trim fingerprint).
    /// </summary>
    public static bool TryRestorePreTrimParent(RhinoDoc doc, PreTrimCurveSnapshot? snapshot)
    {
        if (doc is null || snapshot is null || snapshot.ParentObjectId == Guid.Empty)
            return false;

        var parentObj = doc.Objects.FindId(snapshot.ParentObjectId);
        if (parentObj?.Geometry is not Curve curCurve || !curCurve.IsValid)
            return false;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
        if (!snapshot.MatchesCurrentParent(curCurve, tol))
            return false;

        bool restored = false;
        BlendHistoryManager.RunWithoutDirtyTracking(() =>
        {
            RunWithNativeHistoryUpdatePaused(() =>
            {
                using var objRef = new ObjRef(doc, snapshot.ParentObjectId);
                if (doc.Objects.Replace(objRef, snapshot.PreTrimCurve))
                {
                    var updated = doc.Objects.FindId(snapshot.ParentObjectId);
                    if (updated is not null)
                    {
                        lock (PostReplayLock)
                        {
                            SelfWrittenParentSerials[snapshot.ParentObjectId] = updated.RuntimeSerialNumber;
                        }
                    }
                    restored = true;
                }
            });
        });

        return restored;
    }

    /// <summary>
    /// Records the current parent <c>RuntimeSerialNumber</c>s after an interactive session commits
    /// parent curve trims so Rhino's native <c>ReplayHistory</c> does not loop on self-written parents.
    /// </summary>
    public static void RecordSelfWrittenParents(RhinoDoc doc, CurveFilletDefinition def)
    {
        if (doc is null || def is null)
            return;

        RecordParentSerialSnapshot(doc, def);
    }

    /// <summary>
    /// Executes <paramref name="action"/> with Rhino's native history auto-update temporarily paused.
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

    private static bool HasActiveFreeCurveTrim(CurveFilletDefinition def) =>
        (def.TrimSide1 && def.CanTrimSide1) || (def.TrimSide2 && def.CanTrimSide2);

    private static bool TryTrimOrExtendParentCurve(
        RhinoDoc doc,
        Guid parentId,
        Curve trimmedCurve,
        IReadOnlyDictionary<Guid, Curve>? preTrimOverrides,
        out PreTrimCurveSnapshot? snapshot)
    {
        snapshot = null;
        var parentObj = doc.Objects.FindId(parentId);
        if (parentObj?.Geometry is not Curve currentDocCurve || !currentDocCurve.IsValid)
            return false;

        Curve sourcePreTrim = preTrimOverrides is not null &&
                              preTrimOverrides.TryGetValue(parentId, out Curve? ov) &&
                              ov is not null && ov.IsValid
            ? ov
            : currentDocCurve;

        using var objRef = new ObjRef(doc, parentId);
        if (!doc.Objects.Replace(objRef, trimmedCurve))
            return false;

        snapshot = PreTrimCurveSnapshot.Create(parentId, sourcePreTrim, trimmedCurve);
        return true;
    }

    private static void SchedulePostReplaySync(uint docSerial, Guid filletId)
    {
        lock (PostReplayLock)
        {
            if (!PendingPostReplaySync.TryGetValue(docSerial, out var set))
            {
                set = new HashSet<Guid>();
                PendingPostReplaySync[docSerial] = set;
            }
            set.Add(filletId);

            if (!_postReplayIdleHooked)
            {
                _postReplayIdleHooked = true;
                RhinoApp.Idle += OnPostReplayIdle;
            }
        }
    }

    private static void OnPostReplayIdle(object? sender, EventArgs e)
    {
        try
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

            foreach (var (docSerial, filletIds) in batch)
            {
                var doc = RhinoDoc.FromRuntimeSerialNumber(docSerial);
                if (doc is null)
                    continue;

                BlendHistoryManager.RunWithoutDirtyTracking(() =>
                {
                    RunWithNativeHistoryUpdatePaused(() =>
                    {
                        bool anyChanged = false;
                        uint undoSerial = 0;
                        try
                        {
                            foreach (Guid filletId in filletIds)
                            {
                                if (filletId == ActiveEditedFilletId || filletId == ActiveSessionManager.ActiveEditedObjectId)
                                    continue;

                                var filletObj = doc.Objects.FindId(filletId);
                                if (filletObj is null || !CurveFilletDefinition.TryReadFromObject(filletObj, out var def) || def is null)
                                    continue;
                                if (!def.AutoUpdateHistory || !HasActiveFreeCurveTrim(def))
                                    continue;

                                var preTrimOverrides = CurveFilletDefinition.BuildValidatedPreTrimOverrides(doc, def);
                                try
                                {
                                    if (!CurveFilletSolveService.TrySolve(
                                            doc, def, out var output, out _,
                                            parentCurveOverrides: preTrimOverrides,
                                            viewport: null,
                                            preferSavedViewDirection: true) || output is null)
                                    {
                                        continue;
                                    }

                                    using (output)
                                    {
                                        if (undoSerial == 0)
                                            undoSerial = doc.BeginUndoRecord("Update Curve Fillet Trim History");

                                        if (SyncParentTrimsForHistory(doc, def, output, preTrimOverrides))
                                        {
                                            var latestFillet = doc.Objects.FindId(filletId);
                                            if (latestFillet is not null)
                                            {
                                                using var attrs = latestFillet.Attributes.Duplicate();
                                                def.WriteToAttributes(attrs);
                                                doc.Objects.ModifyAttributes(latestFillet, attrs, quiet: true);
                                            }
                                            anyChanged = true;
                                        }
                                    }
                                }
                                finally
                                {
                                    foreach (var c in preTrimOverrides.Values)
                                        c.Dispose();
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
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's Idle loop.
        }
    }

    private static bool PreserveExistingReplayCurve(RhinoObject existing, ReplayHistoryResult result)
    {
        if (existing.Geometry is Curve keepCurve)
        {
            using var copy = keepCurve.DuplicateCurve();
            using var keepAttrs = existing.Attributes.Duplicate();
            if (copy is not null && result.UpdateToCurve(copy, keepAttrs))
                return true;
        }
        return false;
    }

    private static bool IsSelfTriggeredParentReplay(RhinoDoc doc, CurveFilletDefinition def)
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

    private static void RecordParentSerialSnapshot(RhinoDoc doc, CurveFilletDefinition def)
    {
        var parentIds = def.GetDistinctParentIds();
        lock (PostReplayLock)
        {
            foreach (Guid pid in parentIds)
            {
                var obj = doc.Objects.FindId(pid);
                if (obj is not null)
                    SelfWrittenParentSerials[pid] = obj.RuntimeSerialNumber;
            }
        }
    }
}
