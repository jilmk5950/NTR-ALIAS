using System;
using System.Collections.Generic;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// <see cref="IFeatureHistoryHandler"/> implementation for Alias-style Surface Fillets.
/// Integrates with Rhino's native <see cref="HistoryRecord"/> (<c>ReplayHistory</c>),
/// <see cref="BlendHistoryManager"/> parent-change cascades, live COS / trimmed-parent synchronization,
/// and <c>_HistoryPurge</c> cleanup.
/// </summary>
public sealed class FilletHistoryHandler : IFeatureHistoryHandler
{
    private static readonly object PostReplayLock = new();
    private static readonly Dictionary<uint, HashSet<Guid>> PendingPostReplaySync = new();
    private static readonly Dictionary<Guid, uint> SelfWrittenParentSerials = new();
    private static bool _postReplayIdleHooked;
    private static bool _isSyncingPostReplay;

    /// <summary>
    /// Command instance owning native Surface Fillet <see cref="HistoryRecord"/> entries
    /// (assigned by <c>FreeformFilletCommand</c> on construction).
    /// </summary>
    public static Command? FilletCommandInstance { get; set; }

    /// <summary>
    /// Optional runtime ID of the Surface Fillet currently being live-edited in an interactive session,
    /// preventing <see cref="TryReplayFilletHistory"/> from overwriting or deleting active live previews.
    /// </summary>
    public static Guid ActiveEditedFilletId { get; set; } = Guid.Empty;

    public string DictionaryKey => FilletDefinition.DictionaryKey;
    public ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface;

    public bool HandlesObject(RhinoObject obj) =>
        FilletDefinition.TryReadFromObject(obj, out var def) && def is not null;

    public bool UsesNativeHistory(RhinoObject obj) =>
        FilletDefinition.TryReadFromObject(obj, out var def) && def is { UsesNativeHistory: true };

    public bool IsAutoUpdateEnabled(RhinoObject obj)
    {
        if (!FilletDefinition.TryReadFromObject(obj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        // Ignore copied/mirrored/pasted duplicates so they never snap back to the original parents.
        if (def.OwnerObjectId != Guid.Empty && obj.Id != def.OwnerObjectId)
            return false;

        return true;
    }

    public bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds)
    {
        if (!FilletDefinition.TryReadFromObject(obj, out var def) || def is null)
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
        if (!FilletDefinition.TryReadFromObject(childObj, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && childObj.Id != def.OwnerObjectId)
            return false;

        var preTrimOverrides = FilletDefinition.BuildHistoryUntrimmedParentOverrides(doc, def);
        try
        {
            if (!FilletSolveService.TrySolve(doc, def, out var output, out _, preTrimOverrides) || output is null)
                return false;

            using (output)
            {
                // Synchronize COS curves and re-trim single-face parents from their untrimmed surfaces
                // with native Rhino history updates temporarily paused so re-trimming a parent never
                // triggers a recursive ReplayHistory loop.
                if (def.TrimType != FilletTrimType.Off)
                {
                    RunWithNativeHistoryUpdatePaused(() =>
                        SyncCosAndParentTrimsForHistory(doc, def, output, preTrimOverrides));
                }

                Guid filletId = childObj.Id;
                var preservedModes = childObj.GetActiveVisualAnalysisModes();
                using var attrs = childObj.Attributes.Duplicate();
                def.WriteToAttributes(attrs);

                bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                    childObj, keepNativeHistory: def.UsesNativeHistory);

                using var objRef = new ObjRef(doc, filletId);
                if (!doc.Objects.Replace(objRef, output.Brep))
                {
                    BlendHistoryManager.RevertPreparedReplace(childObj, preparedCopy);
                    return false;
                }

                var replaced = doc.Objects.FindId(filletId);
                if (replaced is not null)
                {
                    doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                    using var history = def.UsesNativeHistory ? BuildFilletHistoryRecord(doc, def) : null;
                    BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, history);

                    if (preservedModes is { Length: > 0 })
                        LivePreviewObjectHelper.ApplyAnalysisModes(doc, filletId, preservedModes);
                }

                return true;
            }
        }
        finally
        {
            foreach (var b in preTrimOverrides.Values)
                b.Dispose();
        }
    }

    public void PurgeMetadata(RhinoDoc doc, RhinoObject obj)
    {
        using var attrs = obj.Attributes.Duplicate();
        FilletDefinition.RemoveFromAttributes(attrs);
        doc.Objects.ModifyAttributes(obj, attrs, quiet: true);
    }

    /// <summary>
    /// Builds a native Rhino <see cref="HistoryRecord"/> linking a committed Surface Fillet to all
    /// distinct parent objects across Set 1 and Set 2.
    /// </summary>
    public static HistoryRecord? BuildFilletHistoryRecord(
        RhinoDoc doc,
        FilletDefinition def,
        Command? command = null)
    {
        if (doc is null || def is null || !def.AutoUpdateHistory)
            return null;

        Command? cmd = command ?? FilletCommandInstance;
        if (cmd is null)
            return null;

        return BlendHistoryManager.BuildHistoryRecordCore(
            doc,
            cmd,
            FilletDefinition.HistoryVersion,
            def.GetDistinctParentIds());
    }

    /// <summary>
    /// Handles Rhino's native <see cref="Command.ReplayHistory"/> callback for Surface Fillets.
    /// </summary>
    public static bool TryReplayFilletHistory(ReplayHistoryData replay)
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
            return PreserveExistingReplayBrep(existing, result);
        }

        if (!FilletDefinition.TryReadFromObject(existing, out var def) || def is null || !def.AutoUpdateHistory)
            return false;

        if (def.OwnerObjectId != Guid.Empty && existing.Id != def.OwnerObjectId)
            return false;

        // If all parent objects still have the exact RuntimeSerialNumber written by our own
        // post-replay re-trim, this replay was self-triggered: preserve the fillet without looping.
        if (IsSelfTriggeredParentReplay(replay.Document, def))
            return PreserveExistingReplayBrep(existing, result);

        var preTrimOverrides = FilletDefinition.BuildHistoryUntrimmedParentOverrides(replay.Document, def);
        try
        {
            if (!FilletSolveService.TrySolve(replay.Document, def, out var output, out _, preTrimOverrides) || output is null)
                return false;

            using (output)
            {
                using var attrs = existing.Attributes.Duplicate();
                def.WriteToAttributes(attrs);
                if (!result.UpdateToBrep(output.Brep, attrs))
                    return false;

                BlendHistoryManager.MarkReplayedByRhino(replay.Document.RuntimeSerialNumber, existing.Id);

                // Schedule deferred idle sync for COS curves and single-face parent re-trimming
                // (never mutate other document objects synchronously inside ReplayHistory).
                if (def.TrimType != FilletTrimType.Off)
                    SchedulePostReplaySync(replay.Document.RuntimeSerialNumber, existing.Id);

                return true;
            }
        }
        finally
        {
            foreach (var b in preTrimOverrides.Values)
                b.Dispose();
        }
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
                            if (filletObj is null || !FilletDefinition.TryReadFromObject(filletObj, out var def) || def is null)
                                continue;
                            if (!def.AutoUpdateHistory || def.TrimType == FilletTrimType.Off)
                                continue;

                            var untrimmedOverrides = FilletDefinition.BuildHistoryUntrimmedParentOverrides(doc, def);
                            try
                            {
                                if (!FilletSolveService.TrySolve(doc, def, out var output, out _, untrimmedOverrides) || output is null)
                                    continue;

                                using (output)
                                {
                                    if (undoSerial == 0)
                                        undoSerial = doc.BeginUndoRecord("Update Fillet Trim / COS History");

                                    if (SyncCosAndParentTrimsForHistory(doc, def, output, untrimmedOverrides))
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
                                foreach (var b in untrimmedOverrides.Values)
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

    private static void RunWithNativeHistoryUpdatePaused(Action action)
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

    private static bool IsSelfTriggeredParentReplay(RhinoDoc doc, FilletDefinition def)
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
                    // A real user edit happened on this parent; clear stale markers and allow replay.
                    foreach (Guid clearId in parentIds)
                        SelfWrittenParentSerials.Remove(clearId);
                    return false;
                }
            }
            return anyTracked;
        }
    }

    /// <summary>
    /// Updates tracked COS curves and re-trims single-face parent Breps from their untrimmed surfaces
    /// during history updates without breaking parent IDs.
    /// </summary>
    public static bool SyncCosAndParentTrimsForHistory(
        RhinoDoc doc,
        FilletDefinition def,
        RhinoFilletOutput output,
        IReadOnlyDictionary<Guid, Brep> untrimmedParents)
    {
        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
        bool changed = false;

        if (def.TrimType == FilletTrimType.CurvesOnSurface)
        {
            if (def.TrimSide1)
                changed |= ReplaceCosCurveSet(doc, output.Side1TrimEntries, def.Side1CosObjectIds);
            if (def.TrimSide2)
                changed |= ReplaceCosCurveSet(doc, output.Side2TrimEntries, def.Side2CosObjectIds);
            return changed;
        }

        if (def.TrimType == FilletTrimType.Trim)
        {
            var newS1PreTrims = new List<PreTrimParentSnapshot>();
            var newS2PreTrims = new List<PreTrimParentSnapshot>();
            var allTrimEntries = new List<(FilletParentTrimEntry Entry, bool IsSide1)>();

            if (def.TrimSide1)
            {
                foreach (var e in output.Side1TrimEntries)
                    allTrimEntries.Add((e, true));
            }
            if (def.TrimSide2)
            {
                foreach (var e in output.Side2TrimEntries)
                    allTrimEntries.Add((e, false));
            }

            var fallbackS1 = new List<FilletParentTrimEntry>();
            var fallbackS2 = new List<FilletParentTrimEntry>();
            changed |= ReTrimGroupedParentsForHistory(
                doc, allTrimEntries, untrimmedParents, newS1PreTrims, newS2PreTrims, fallbackS1, fallbackS2, tol);

            if (fallbackS1.Count > 0)
                changed |= ReplaceCosCurveSet(doc, fallbackS1, def.Side1CosObjectIds);
            if (fallbackS2.Count > 0)
                changed |= ReplaceCosCurveSet(doc, fallbackS2, def.Side2CosObjectIds);

            if (newS1PreTrims.Count > 0)
                def.Side1PreTrims = newS1PreTrims;
            if (newS2PreTrims.Count > 0)
                def.Side2PreTrims = newS2PreTrims;

            if (changed)
                RecordParentSerialSnapshot(doc, def);
        }

        return changed;
    }

    private static void RecordParentSerialSnapshot(RhinoDoc doc, FilletDefinition def)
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

    private static bool ReTrimGroupedParentsForHistory(
        RhinoDoc doc,
        IReadOnlyList<(FilletParentTrimEntry Entry, bool IsSide1)> entries,
        IReadOnlyDictionary<Guid, Brep> untrimmedParents,
        List<PreTrimParentSnapshot> s1PreTrimsOut,
        List<PreTrimParentSnapshot> s2PreTrimsOut,
        List<FilletParentTrimEntry> fallbackS1,
        List<FilletParentTrimEntry> fallbackS2,
        double tol)
    {
        bool changed = false;

        // Group trim entries by parent ObjectId so a polysurface sharing multiple trimmed sub-faces
        // (even across Side 1 and Side 2) is trimmed atomically in one pass.
        var grouped = new Dictionary<Guid, List<(FilletParentTrimEntry Entry, bool IsSide1)>>();
        foreach (var item in entries)
        {
            if (item.Entry.ContactCurve is null || !item.Entry.ContactCurve.IsValid)
                continue;
            if (!grouped.TryGetValue(item.Entry.ObjectId, out var list))
            {
                list = new List<(FilletParentTrimEntry, bool)>();
                grouped[item.Entry.ObjectId] = list;
            }
            list.Add(item);
        }

        foreach (var (parentId, group) in grouped)
        {
            Brep? sourceBrep = null;
            bool ownsSource = false;
            try
            {
                if (untrimmedParents.TryGetValue(parentId, out var ov) && ov.IsValid)
                {
                    sourceBrep = ov;
                }
                else
                {
                    var parentObj = doc.Objects.FindId(parentId);
                    if (parentObj?.Geometry is Brep curBrep && curBrep.IsValid)
                    {
                        if (curBrep.Faces.Count == 1)
                        {
                            Surface? dupSrf = curBrep.Faces[0].UnderlyingSurface()?.Duplicate() as Surface;
                            if (dupSrf is not null)
                            {
                                sourceBrep = Brep.CreateFromSurface(dupSrf);
                                dupSrf.Dispose();
                                if (sourceBrep is not null)
                                {
                                    ownsSource = true;
                                    if (curBrep.Faces[0].OrientationIsReversed)
                                        sourceBrep.Flip();
                                }
                            }
                        }
                        else
                        {
                            sourceBrep = curBrep.DuplicateBrep();
                            ownsSource = sourceBrep is not null;
                        }
                    }
                }

                if (sourceBrep is null)
                    continue;

                var entryList = new List<FilletParentTrimEntry>(group.Count);
                foreach (var g in group) entryList.Add(g.Entry);

                using Brep? trimmedBrep = sourceBrep.Faces.Count == 1
                    ? TrySplitSingleFaceBrepKeepInterior(sourceBrep, entryList[0].ContactCurve!, entryList[0].KeepInteriorPoint, tol)
                    : TryTrimPolysurfaceFacesKeepInterior(sourceBrep, entryList, tol);

                if (trimmedBrep is null)
                {
                    foreach (var g in group)
                    {
                        if (g.IsSide1) fallbackS1.Add(g.Entry);
                        else fallbackS2.Add(g.Entry);
                    }
                    continue;
                }

                var parentObjLive = doc.Objects.FindId(parentId);
                if (parentObjLive is null)
                    continue;

                var parentModes = LivePreviewObjectHelper.CaptureActiveAnalysisModes(doc, parentId);
                using var objRef = new ObjRef(doc, parentId);
                if (doc.Objects.Replace(objRef, trimmedBrep))
                {
                    if (parentModes.Count > 0)
                        LivePreviewObjectHelper.ApplyAnalysisModes(doc, parentId, parentModes);

                    var snap = PreTrimParentSnapshot.Create(parentId, sourceBrep, trimmedBrep);
                    if (snap is not null)
                    {
                        if (group[0].IsSide1) s1PreTrimsOut.Add(snap);
                        else s2PreTrimsOut.Add(snap);
                    }
                    changed = true;
                }
            }
            finally
            {
                if (ownsSource)
                    sourceBrep?.Dispose();
            }
        }

        return changed;
    }

    /// <summary>
    /// Trims only the targeted sub-face(s) of a polysurface using their COS contact curves while preserving
    /// all untouched sub-faces and re-joining into a valid Brep. Returns null if trimming fails or fragments
    /// topology so callers can safely fall back to COS output.
    /// </summary>
    public static Brep? TryTrimPolysurfaceFacesKeepInterior(
        Brep sourcePolysurface,
        IReadOnlyList<FilletParentTrimEntry> entriesForBrep,
        double tol)
    {
        if (sourcePolysurface is null || !sourcePolysurface.IsValid || sourcePolysurface.Faces.Count < 2 || entriesForBrep.Count == 0)
            return null;

        var entriesByFace = new Dictionary<int, List<FilletParentTrimEntry>>();
        foreach (var e in entriesForBrep)
        {
            if (e.FaceIndex < 0 || e.FaceIndex >= sourcePolysurface.Faces.Count)
                continue;
            if (e.ContactCurve is null || !e.ContactCurve.IsValid)
                continue;
            if (!entriesByFace.TryGetValue(e.FaceIndex, out var list))
            {
                list = new List<FilletParentTrimEntry>();
                entriesByFace[e.FaceIndex] = list;
            }
            list.Add(e);
        }

        if (entriesByFace.Count == 0)
            return null;

        var pieces = new List<Brep>(sourcePolysurface.Faces.Count);
        bool anyTrimmed = false;
        try
        {
            for (int fIdx = 0; fIdx < sourcePolysurface.Faces.Count; fIdx++)
            {
                Brep? facePiece = sourcePolysurface.Faces[fIdx].DuplicateFace(duplicateMeshes: false);
                if (facePiece is null || !facePiece.IsValid)
                    return null;

                if (entriesByFace.TryGetValue(fIdx, out var faceEntries))
                {
                    Brep current = facePiece;
                    foreach (var entry in faceEntries)
                    {
                        Brep? trimmed = TrySplitSingleFaceBrepKeepInterior(
                            current, entry.ContactCurve!, entry.KeepInteriorPoint, tol);
                        if (trimmed is null || !trimmed.IsValid)
                        {
                            current.Dispose();
                            return null;
                        }
                        current.Dispose();
                        current = trimmed;
                        anyTrimmed = true;
                    }
                    pieces.Add(current);
                }
                else
                {
                    pieces.Add(facePiece);
                }
            }

            if (!anyTrimmed)
                return null;

            double joinTol = System.Math.Max(tol * 2.1, 1e-4);
            Brep[]? joined = Brep.JoinBreps(pieces, joinTol);
            if (joined is null || joined.Length != 1 || !joined[0].IsValid)
            {
                if (joined is not null)
                {
                    foreach (var j in joined) j.Dispose();
                }
                return null;
            }

            return joined[0];
        }
        finally
        {
            foreach (var p in pieces)
                p.Dispose();
        }
    }

    public static bool ReplaceCosCurveSet(
        RhinoDoc doc,
        IReadOnlyList<FilletParentTrimEntry> entries,
        List<Guid> trackedIds)
    {
        var curves = new List<Curve>(entries.Count);
        foreach (var entry in entries)
        {
            if (entry.ContactCurve is not null && entry.ContactCurve.IsValid)
                curves.Add(entry.ContactCurve);
        }

        bool changed = false;
        var updatedIds = new List<Guid>(curves.Count);

        for (int i = 0; i < curves.Count; i++)
        {
            Guid existingId = i < trackedIds.Count ? trackedIds[i] : Guid.Empty;
            if (existingId != Guid.Empty && doc.Objects.FindId(existingId) is not null)
            {
                using var objRef = new ObjRef(doc, existingId);
                if (doc.Objects.Replace(objRef, curves[i]))
                {
                    updatedIds.Add(existingId);
                    changed = true;
                    continue;
                }
            }

            Guid addedId = doc.Objects.AddCurve(curves[i]);
            if (addedId != Guid.Empty)
            {
                updatedIds.Add(addedId);
                changed = true;
            }
        }

        // Remove any surplus COS curves if face count decreased.
        for (int i = curves.Count; i < trackedIds.Count; i++)
        {
            var stale = doc.Objects.FindId(trackedIds[i]);
            if (stale is not null)
            {
                doc.Objects.Delete(stale, quiet: true);
                changed = true;
            }
        }

        trackedIds.Clear();
        trackedIds.AddRange(updatedIds);
        return changed;
    }

    public static Brep? TrySplitSingleFaceBrepKeepInterior(
        Brep singleFaceBrep,
        Curve splitCurve,
        Point3d keepInteriorPoint,
        double tol)
    {
        if (singleFaceBrep.Faces.Count != 1)
            return null;

        BrepFace face = singleFaceBrep.Faces[0];
        Brep? splitResult = face.Split(new[] { splitCurve }, tol);
        try
        {
            if (splitResult is null || splitResult.Faces.Count < 2)
            {
                splitResult?.Dispose();
                splitResult = null;

                using Curve? extendedOnSrf = TryExtendCurveOnFaceToBoundary(splitCurve, face);
                if (extendedOnSrf is not null)
                    splitResult = face.Split(new[] { extendedOnSrf }, tol);
            }

            if (splitResult is null || splitResult.Faces.Count < 2)
            {
                splitResult?.Dispose();
                splitResult = null;

                Curve[]? pulled = Curve.PullToBrepFace(splitCurve, face, System.Math.Max(tol, 1e-4));
                if (pulled is { Length: > 0 })
                {
                    try
                    {
                        var extList = new List<Curve>(pulled.Length);
                        try
                        {
                            foreach (var pc in pulled)
                            {
                                Curve? ext = TryExtendCurveOnFaceToBoundary(pc, face);
                                extList.Add(ext ?? pc.DuplicateCurve());
                            }
                            splitResult = face.Split(extList, tol);
                        }
                        finally
                        {
                            foreach (var c in extList) c.Dispose();
                        }
                    }
                    finally
                    {
                        foreach (var pc in pulled) pc.Dispose();
                    }
                }
            }

            if (splitResult is null || splitResult.Faces.Count < 2)
                return null;

            int keepIdx = -1;
            double bestDist = double.MaxValue;
            for (int i = 0; i < splitResult.Faces.Count; i++)
            {
                BrepFace f = splitResult.Faces[i];
                if (keepInteriorPoint.IsValid && f.ClosestPoint(keepInteriorPoint, out double u, out double v))
                {
                    var rel = f.IsPointOnFace(u, v);
                    double d = f.PointAt(u, v).DistanceTo(keepInteriorPoint);
                    if (rel == PointFaceRelation.Interior && d <= tol * 10.0)
                    {
                        keepIdx = i;
                        break;
                    }
                    if (d < bestDist)
                    {
                        bestDist = d;
                        keepIdx = i;
                    }
                }
            }

            return keepIdx >= 0 ? splitResult.Faces[keepIdx].DuplicateFace(duplicateMeshes: false) : null;
        }
        finally
        {
            splitResult?.Dispose();
        }
    }

    private static Curve? TryExtendCurveOnFaceToBoundary(Curve curve, BrepFace face)
    {
        Curve? current = curve.DuplicateCurve();
        if (current is null)
            return null;

        try
        {
            double curLen = current.GetLength();
            Curve? extStart = current.ExtendOnSurface(CurveEnd.Start, face);
            if (extStart is not null && extStart.IsValid && extStart.GetLength() > curLen)
            {
                current.Dispose();
                current = extStart;
                curLen = current.GetLength();
            }
            else
            {
                extStart?.Dispose();
            }

            Curve? extEnd = current.ExtendOnSurface(CurveEnd.End, face);
            if (extEnd is not null && extEnd.IsValid && extEnd.GetLength() > curLen)
            {
                current.Dispose();
                current = extEnd;
            }
            else
            {
                extEnd?.Dispose();
            }

            return current;
        }
        catch
        {
            current.Dispose();
            return null;
        }
    }
}
