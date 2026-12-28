using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Manages multiple temporary live preview Brep RhinoObjects inside <see cref="RhinoDoc.Objects"/>
/// without polluting Rhino's Undo stack, preserving and inheriting native <see cref="VisualAnalysisMode"/>s
/// (Zebra, EMap, CurvatureAnalysis, EdgeContinuity, CurvatureGraph) across live updates and commit.
/// </summary>
public sealed class MultiLivePreviewHelper
{
    private readonly List<Guid> _livePreviewIds = new();

    public IReadOnlyList<Guid> LivePreviewIds => _livePreviewIds;
    public bool IsMutating { get; private set; }

    /// <summary>
    /// Synchronizes the temporary live preview Breps with Undo recording disabled:
    /// replaces existing preview objects in-place up to min(old, new), adds new ones,
    /// and silently deletes surplus ones while preserving or inheriting visual analysis modes.
    /// </summary>
    public bool SyncBreps(
        RhinoDoc doc,
        IReadOnlyList<Brep> breps,
        IReadOnlyList<Guid>? originalObjectIds = null,
        IEnumerable<Guid>? inheritParentIds = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(breps);

        if (breps.Count == 0)
        {
            Remove(doc);
            return true;
        }

        bool prevUndo = doc.UndoRecordingEnabled;
        IsMutating = true;
        doc.UndoRecordingEnabled = false;
        try
        {
            var sharedLiveModes = CaptureUnionAnalysisModes(doc, _livePreviewIds);
            var updatedIds = new List<Guid>(breps.Count);
            bool allSucceeded = true;

            for (int i = 0; i < breps.Count; i++)
            {
                Brep brep = breps[i];
                if (brep is null)
                {
                    allSucceeded = false;
                    continue;
                }

                // Attempt in-place replacement when an existing preview object is available at this slot.
                if (i < _livePreviewIds.Count &&
                    _livePreviewIds[i] != Guid.Empty &&
                    doc.Objects.FindId(_livePreviewIds[i]) is not null)
                {
                    Guid existingId = _livePreviewIds[i];
                    var slotModes = LivePreviewObjectHelper.CaptureActiveAnalysisModes(doc, existingId);
                    using var liveRef = new ObjRef(doc, existingId);
                    if (doc.Objects.Replace(liveRef, brep))
                    {
                        var modesToApply = slotModes.Count > 0 ? slotModes : sharedLiveModes;
                        if (modesToApply.Count > 0)
                            LivePreviewObjectHelper.ApplyAnalysisModes(doc, existingId, modesToApply);

                        updatedIds.Add(existingId);
                        continue;
                    }

                    // Replace failed — delete the stale preview object before adding a fresh one.
                    var staleObj = doc.Objects.FindId(existingId);
                    if (staleObj is not null)
                        doc.Objects.Delete(staleObj, quiet: true, ignoreModes: true);
                }

                Guid origId = (originalObjectIds is not null && i < originalObjectIds.Count)
                    ? originalObjectIds[i]
                    : Guid.Empty;

                using ObjectAttributes attrs =
                    (origId != Guid.Empty && doc.Objects.FindId(origId) is { } origObj)
                        ? CreateClonedPreviewAttributes(origObj)
                        : doc.CreateDefaultAttributes();

                Guid newId = doc.Objects.AddBrep(brep, attrs);
                if (newId == Guid.Empty)
                {
                    allSucceeded = false;
                    continue;
                }

                updatedIds.Add(newId);

                if (sharedLiveModes.Count > 0)
                {
                    LivePreviewObjectHelper.ApplyAnalysisModes(doc, newId, sharedLiveModes);
                }
                else if (origId != Guid.Empty)
                {
                    var origModes = LivePreviewObjectHelper.CaptureActiveAnalysisModes(doc, origId);
                    if (origModes.Count > 0)
                        LivePreviewObjectHelper.ApplyAnalysisModes(doc, newId, origModes);
                    else if (inheritParentIds is not null)
                        LivePreviewObjectHelper.InheritParentAnalysisModes(doc, newId, inheritParentIds);
                }
                else if (inheritParentIds is not null)
                {
                    LivePreviewObjectHelper.InheritParentAnalysisModes(doc, newId, inheritParentIds);
                }
            }

            // Silently delete any surplus preview objects beyond the new count.
            for (int i = breps.Count; i < _livePreviewIds.Count; i++)
            {
                Guid surplusId = _livePreviewIds[i];
                if (surplusId == Guid.Empty)
                    continue;

                var surplusObj = doc.Objects.FindId(surplusId);
                if (surplusObj is not null)
                    doc.Objects.Delete(surplusObj, quiet: true, ignoreModes: true);
            }

            _livePreviewIds.Clear();
            _livePreviewIds.AddRange(updatedIds);
            return allSucceeded;
        }
        finally
        {
            doc.UndoRecordingEnabled = prevUndo;
            IsMutating = false;
        }
    }

    /// <summary>
    /// Captures the union of active visual analysis modes across all temporary live preview objects
    /// and removes them silently (without calling Purge so Rhino's Undo stack stays intact).
    /// </summary>
    public List<VisualAnalysisMode> CaptureModesAndRemove(RhinoDoc doc)
    {
        ArgumentNullException.ThrowIfNull(doc);
        var modes = CaptureUnionAnalysisModes(doc, _livePreviewIds);
        Remove(doc);
        return modes;
    }

    /// <summary>
    /// Silently removes all temporary live preview objects with Undo recording disabled and without Purge.
    /// </summary>
    public void Remove(RhinoDoc doc)
    {
        ArgumentNullException.ThrowIfNull(doc);
        if (_livePreviewIds.Count == 0)
            return;

        bool prevUndo = doc.UndoRecordingEnabled;
        IsMutating = true;
        doc.UndoRecordingEnabled = false;
        try
        {
            foreach (Guid liveId in _livePreviewIds)
            {
                if (liveId == Guid.Empty)
                    continue;

                var liveObj = doc.Objects.FindId(liveId);
                if (liveObj is not null)
                    doc.Objects.Delete(liveObj, quiet: true, ignoreModes: true);
            }
        }
        finally
        {
            doc.UndoRecordingEnabled = prevUndo;
            IsMutating = false;
            _livePreviewIds.Clear();
        }
    }

    /// <summary>Clears all tracked preview IDs when the preview objects were externally deleted.</summary>
    public void ClearTrackedIds()
    {
        _livePreviewIds.Clear();
    }

    private static ObjectAttributes CreateClonedPreviewAttributes(RhinoObject origObj)
    {
        var attrs = origObj.Attributes.Duplicate();
        attrs.ObjectId = Guid.Empty;
        attrs.UserDictionary.Clear();
        attrs.Visible = true;
        return attrs;
    }

    private static List<VisualAnalysisMode> CaptureUnionAnalysisModes(RhinoDoc doc, IReadOnlyList<Guid> objectIds)
    {
        var result = new List<VisualAnalysisMode>();
        var seenModes = new HashSet<Guid>();

        foreach (Guid id in objectIds)
        {
            if (id == Guid.Empty)
                continue;

            var rhObj = doc.Objects.FindId(id);
            var modes = rhObj?.GetActiveVisualAnalysisModes();
            if (modes is null)
                continue;

            foreach (var mode in modes)
            {
                if (mode is not null && seenModes.Add(mode.Id))
                    result.Add(mode);
            }
        }

        return result;
    }
}
