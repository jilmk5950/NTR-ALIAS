using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Manages a temporary live preview RhinoObject inside <see cref="RhinoDoc.Objects"/> without polluting
/// Rhino's Undo stack, preserving and inheriting native <see cref="VisualAnalysisMode"/>s
/// (Zebra, EMap, CurvatureAnalysis, EdgeContinuity, CurvatureGraph) across live updates and commit.
/// </summary>
public sealed class LivePreviewObjectHelper
{
    public Guid LivePreviewId { get; private set; } = Guid.Empty;
    public bool IsMutating { get; private set; }

    /// <summary>
    /// Adds or replaces the temporary live preview Brep with Undo recording disabled.
    /// </summary>
    public bool SyncBrep(
        RhinoDoc doc,
        Brep brep,
        Guid originalObjectId = default,
        IEnumerable<Guid>? inheritParentIds = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(brep);

        return SyncGeometryCore(
            doc,
            originalObjectId,
            inheritParentIds,
            liveRef => doc.Objects.Replace(liveRef, brep),
            attrs => doc.Objects.AddBrep(brep, attrs));
    }

    /// <summary>
    /// Adds or replaces the temporary live preview Curve with Undo recording disabled.
    /// </summary>
    public bool SyncCurve(
        RhinoDoc doc,
        Curve curve,
        Guid originalObjectId = default,
        IEnumerable<Guid>? inheritParentIds = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(curve);

        return SyncGeometryCore(
            doc,
            originalObjectId,
            inheritParentIds,
            liveRef => doc.Objects.Replace(liveRef, curve),
            attrs => doc.Objects.AddCurve(curve, attrs));
    }

    /// <summary>
    /// Captures active visual analysis modes from the temporary live preview object and removes it
    /// silently (without calling Purge so Rhino's Undo stack stays 100% intact).
    /// </summary>
    public List<VisualAnalysisMode> CaptureModesAndRemove(RhinoDoc doc)
    {
        ArgumentNullException.ThrowIfNull(doc);
        var modes = CaptureActiveAnalysisModes(doc, LivePreviewId);
        Remove(doc);
        return modes;
    }

    /// <summary>
    /// Silently removes the temporary live preview object with Undo recording disabled and without Purge.
    /// </summary>
    public void Remove(RhinoDoc doc)
    {
        ArgumentNullException.ThrowIfNull(doc);
        if (LivePreviewId == Guid.Empty)
            return;

        bool prevUndo = doc.UndoRecordingEnabled;
        IsMutating = true;
        doc.UndoRecordingEnabled = false;
        try
        {
            var liveObj = doc.Objects.FindId(LivePreviewId);
            if (liveObj is not null)
                doc.Objects.Delete(liveObj, quiet: true, ignoreModes: true);
        }
        finally
        {
            doc.UndoRecordingEnabled = prevUndo;
            IsMutating = false;
            LivePreviewId = Guid.Empty;
        }
    }

    /// <summary>Clears the tracked ID when the preview object was externally deleted.</summary>
    public void ClearTrackedId()
    {
        LivePreviewId = Guid.Empty;
    }

    private bool SyncGeometryCore(
        RhinoDoc doc,
        Guid originalObjectId,
        IEnumerable<Guid>? inheritParentIds,
        Func<ObjRef, bool> replaceAction,
        Func<ObjectAttributes, Guid> addAction)
    {
        bool prevUndo = doc.UndoRecordingEnabled;
        IsMutating = true;
        doc.UndoRecordingEnabled = false;
        try
        {
            if (LivePreviewId != Guid.Empty && doc.Objects.FindId(LivePreviewId) is not null)
            {
                var activeModes = CaptureActiveAnalysisModes(doc, LivePreviewId);
                using var liveRef = new ObjRef(doc, LivePreviewId);
                if (replaceAction(liveRef))
                {
                    if (activeModes.Count > 0)
                        ApplyAnalysisModes(doc, LivePreviewId, activeModes);
                    return true;
                }

                // Replace failed — delete the stale preview before adding a fresh one so it is never orphaned.
                var staleObj = doc.Objects.FindId(LivePreviewId);
                if (staleObj is not null)
                    doc.Objects.Delete(staleObj, quiet: true, ignoreModes: true);
                LivePreviewId = Guid.Empty;
            }

            using ObjectAttributes attrs =
                (originalObjectId != Guid.Empty && doc.Objects.FindId(originalObjectId) is { } origObj)
                    ? CreateClonedPreviewAttributes(origObj)
                    : doc.CreateDefaultAttributes();

            Guid newId = addAction(attrs);
            if (newId == Guid.Empty)
                return false;

            LivePreviewId = newId;

            if (originalObjectId != Guid.Empty)
            {
                var origModes = CaptureActiveAnalysisModes(doc, originalObjectId);
                if (origModes.Count > 0)
                    ApplyAnalysisModes(doc, LivePreviewId, origModes);
                else if (inheritParentIds is not null)
                    InheritParentAnalysisModes(doc, LivePreviewId, inheritParentIds);
            }
            else if (inheritParentIds is not null)
            {
                InheritParentAnalysisModes(doc, LivePreviewId, inheritParentIds);
            }

            return true;
        }
        finally
        {
            doc.UndoRecordingEnabled = prevUndo;
            IsMutating = false;
        }
    }

    private static ObjectAttributes CreateClonedPreviewAttributes(RhinoObject origObj)
    {
        var attrs = origObj.Attributes.Duplicate();
        attrs.ObjectId = Guid.Empty;
        attrs.UserDictionary.Clear();
        attrs.Visible = true;
        return attrs;
    }

    public static List<VisualAnalysisMode> CaptureActiveAnalysisModes(RhinoDoc doc, Guid objectId)
    {
        var result = new List<VisualAnalysisMode>();
        if (objectId == Guid.Empty)
            return result;

        var rhObj = doc.Objects.FindId(objectId);
        var modes = rhObj?.GetActiveVisualAnalysisModes();
        if (modes is not null)
            result.AddRange(modes);

        return result;
    }

    public static void ApplyAnalysisModes(RhinoDoc doc, Guid objectId, IReadOnlyList<VisualAnalysisMode> modes)
    {
        if (objectId == Guid.Empty || modes.Count == 0)
            return;

        var rhObj = doc.Objects.FindId(objectId);
        if (rhObj is null)
            return;

        foreach (var mode in modes)
        {
            if (mode is not null && !rhObj.InVisualAnalysisMode(mode))
                rhObj.EnableVisualAnalysisMode(mode, true);
        }
    }

    public static void InheritParentAnalysisModes(RhinoDoc doc, Guid targetId, IEnumerable<Guid> parentIds)
    {
        if (targetId == Guid.Empty)
            return;

        var parentModes = new List<VisualAnalysisMode>();
        var seenModes = new HashSet<Guid>();
        var visitedParents = new HashSet<Guid>();

        foreach (Guid parentId in parentIds)
        {
            if (parentId == Guid.Empty || !visitedParents.Add(parentId))
                continue;

            var pObj = doc.Objects.FindId(parentId);
            var modes = pObj?.GetActiveVisualAnalysisModes();
            if (modes is null)
                continue;

            foreach (var mode in modes)
            {
                if (mode is not null && seenModes.Add(mode.Id))
                    parentModes.Add(mode);
            }
        }

        if (parentModes.Count > 0)
            ApplyAnalysisModes(doc, targetId, parentModes);
    }
}

/// <summary>
/// Watches <see cref="RhinoDoc.DeleteRhinoObject"/> and coalesces existence checks onto <see cref="RhinoApp.Idle"/>.
/// Necessary because Rhino's <see cref="Rhino.DocObjects.Tables.ObjectTable.Replace"/> synchronously fires
/// DeleteRhinoObject for the old object before adding its replacement.
/// </summary>
public sealed class DeferredObjectDeleteWatcher : IDisposable
{
    private readonly uint _docSerial;
    private readonly Func<bool> _shouldIgnore;
    private readonly Func<Guid, bool> _isRelevantObject;
    private readonly Action _onDeferredCheck;

    private bool _started;
    private bool _pendingIdleCheck;
    private bool _disposed;

    public DeferredObjectDeleteWatcher(
        RhinoDoc doc,
        Func<bool> shouldIgnore,
        Func<Guid, bool> isRelevantObject,
        Action onDeferredCheck)
    {
        ArgumentNullException.ThrowIfNull(doc);
        _docSerial = doc.RuntimeSerialNumber;
        _shouldIgnore = shouldIgnore ?? throw new ArgumentNullException(nameof(shouldIgnore));
        _isRelevantObject = isRelevantObject ?? throw new ArgumentNullException(nameof(isRelevantObject));
        _onDeferredCheck = onDeferredCheck ?? throw new ArgumentNullException(nameof(onDeferredCheck));
    }

    public void Start()
    {
        if (_disposed || _started)
            return;
        _started = true;
        RhinoDoc.DeleteRhinoObject += OnDeleteRhinoObject;
    }

    public void Stop()
    {
        if (_started)
        {
            RhinoDoc.DeleteRhinoObject -= OnDeleteRhinoObject;
            _started = false;
        }

        if (_pendingIdleCheck)
        {
            RhinoApp.Idle -= OnRhinoIdle;
            _pendingIdleCheck = false;
        }
    }

    private void OnDeleteRhinoObject(object? sender, RhinoObjectEventArgs e)
    {
        try
        {
            if (_disposed || _shouldIgnore() || e.TheObject?.Document?.RuntimeSerialNumber != _docSerial)
                return;

            if (!_isRelevantObject(e.ObjectId))
                return;

            if (!_pendingIdleCheck)
            {
                _pendingIdleCheck = true;
                RhinoApp.Idle += OnRhinoIdle;
            }
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's native DeleteRhinoObject callback.
        }
    }

    private void OnRhinoIdle(object? sender, EventArgs e)
    {
        RhinoApp.Idle -= OnRhinoIdle;
        _pendingIdleCheck = false;

        try
        {
            if (_disposed || _shouldIgnore())
                return;

            _onDeferredCheck();
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's native Idle callback.
        }
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;
        Stop();
    }
}
