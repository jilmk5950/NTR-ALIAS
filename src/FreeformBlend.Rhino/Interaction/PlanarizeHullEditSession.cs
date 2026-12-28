using System;
using System.Collections.Generic;
using Eto.Forms;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Alias 2026-style Planarize Hull (In-Place) session:
/// - Displays original green Proxy CV hull and active orange CV hull via <see cref="PlanarizeHullDisplayConduit"/>
/// - Enables direct viewport hull-line clicking (and Shift+Click multi-surface coplanar selection)
/// - Maintains one <see cref="LivePreviewObjectHelper"/> per modified surface for live Zebra/EMap preview
/// - Provides 64-step in-session Undo/Redo for both parameters and hull row selections
/// - Commits all modified surfaces In-Place inside a single atomic Rhino <c>BeginUndoRecord("FreeformPlanarizeHull")</c>
/// </summary>
public sealed class PlanarizeHullEditSession : IInteractiveToolSession, IDisposable
{
    private sealed record SessionSnapshot(
        PlanarizeHullParameters Parameters,
        PlanarizeHullRowRef[] SelectedRows);

    private sealed class SnapshotComparer : IEqualityComparer<SessionSnapshot>
    {
        public static readonly SnapshotComparer Instance = new();

        public bool Equals(SessionSnapshot? x, SessionSnapshot? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x is null || y is null) return false;
            if (!Equals(x.Parameters, y.Parameters)) return false;
            if (x.SelectedRows.Length != y.SelectedRows.Length) return false;
            for (int i = 0; i < x.SelectedRows.Length; i++)
            {
                if (x.SelectedRows[i] != y.SelectedRows[i])
                    return false;
            }
            return true;
        }

        public int GetHashCode(SessionSnapshot obj) =>
            HashCode.Combine(obj.Parameters, obj.SelectedRows.Length);
    }

    private readonly RhinoDoc _doc;
    private readonly PlanarizeHullSolveService _solveService;
    private readonly PlanarizeHullDisplayConduit _conduit;
    private readonly PlanarizeHullMouseCallback _mouseCallback;
    private readonly FreeformPlanarizeHullDialog _dialog;
    private readonly Dictionary<Guid, LivePreviewObjectHelper> _previewHelpers = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<SessionSnapshot> _undoStack = new(64, SnapshotComparer.Instance);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;

    private PlanarizeHullParameters _parameters;
    private readonly List<PlanarizeHullRowRef> _selectedRows = new();
    private Vec3 _activeViewDirection = Vec3.ZAxis;
    private PlanarizeHullSolveOutput? _currentOutput;
    private bool _isCommitting;
    private bool _documentClosing;
    private bool _closed;

    private PlanarizeHullEditSession(
        RhinoDoc doc,
        PlanarizeHullSolveService solveService,
        PlanarizeHullParameters initialParameters,
        FreeformPlanarizeHullDialog? existingDialog = null)
    {
        _doc = doc;
        _solveService = solveService;
        _parameters = initialParameters;
        _activeViewDirection = CaptureActiveViewDirection(doc.Views.ActiveView);

        _conduit = new PlanarizeHullDisplayConduit
        {
            OriginalTargets = _solveService.Targets,
            Parameters = _parameters,
            SelectedRows = _selectedRows
        };

        _mouseCallback = new PlanarizeHullMouseCallback(
            _conduit,
            () => _parameters,
            GetHitTestSurfaces,
            OnHullRowClicked,
            OnShiftPickAdditionalSurface,
            CommitAndClose,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
        }
        else
        {
            _dialog = new FreeformPlanarizeHullDialog(_parameters);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.GoRequested += CommitAndClose;
        _dialog.Closed += (_, _) => Cleanup();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting || IsAnyPreviewMutating(),
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && IsAnyPreviewMutating();
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting && _solveService.Targets.Count > 0
            ? _solveService.Targets[0].ObjectId
            : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        // Planarize Hull is an In-Place tool without construction history.
    }

    public static void Start(
        RhinoDoc doc,
        PlanarizeHullSolveService solveService,
        PlanarizeHullParameters initialParameters,
        FreeformPlanarizeHullDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(solveService);
        ArgumentNullException.ThrowIfNull(initialParameters);

        ActiveSessionManager.CancelActiveSession();

        var session = new PlanarizeHullEditSession(doc, solveService, initialParameters, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
    }

    private void Begin()
    {
        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;

        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;
        _deleteWatcher.Start();

        _undoStack.Reset(CaptureSnapshot());
        Recompute();
        if (!_dialog.Visible)
            _dialog.Show();
    }

    private SessionSnapshot CaptureSnapshot() =>
        new(_parameters, _selectedRows.ToArray());

    private IReadOnlyList<BSplineSurfaceData> GetHitTestSurfaces()
    {
        if (_currentOutput is { Success: true } outp && outp.Targets.Count == _solveService.Targets.Count)
        {
            var list = new BSplineSurfaceData[outp.Targets.Count];
            for (int i = 0; i < outp.Targets.Count; i++)
                list[i] = outp.Targets[i].CoreResult.Surface;
            return list;
        }

        return _solveService.GetOriginalCoreSurfaces();
    }

    private void OnHullRowClicked(PlanarizeHullRowRef hitRow, bool shiftDown, RhinoView view)
    {
        if (_closed || _isCommitting)
            return;

        _activeViewDirection = CaptureActiveViewDirection(view);

        if (shiftDown)
        {
            int existingIdx = _selectedRows.IndexOf(hitRow);
            if (existingIdx >= 0)
                _selectedRows.RemoveAt(existingIdx);
            else
                _selectedRows.Add(hitRow);
        }
        else
        {
            _selectedRows.Clear();
            _selectedRows.Add(hitRow);
        }

        _undoStack.Push(CaptureSnapshot());
        Recompute();
    }

    private bool OnShiftPickAdditionalSurface(RhinoView view, System.Drawing.Point viewportPoint, bool pickHullRow)
    {
        if (_closed || _isCommitting)
            return false;

        var excluded = new HashSet<Guid>();
        for (int i = 0; i < _solveService.Targets.Count; i++)
            excluded.Add(_solveService.Targets[i].ObjectId);
        foreach (var helper in _previewHelpers.Values)
        {
            if (helper.LivePreviewId != Guid.Empty)
                excluded.Add(helper.LivePreviewId);
        }

        if (!PlanarizeHullGeometryBridge.TryPickDocumentSingleSurfaceAtPoint(
                _doc, view, viewportPoint, excluded, out Guid pickedId))
        {
            return false;
        }

        if (!_solveService.TryAddTargetSurface(_doc, pickedId, out int newSrfIdx, out string err))
        {
            if (!string.IsNullOrEmpty(err))
                RhinoApp.WriteLine($"FreeformPlanarizeHull: {err}");
            return false;
        }

        _conduit.OriginalTargets = _solveService.Targets;
        _activeViewDirection = CaptureActiveViewDirection(view);

        if (pickHullRow)
        {
            var newSrf = _solveService.Targets[newSrfIdx].OriginalCoreSurface;
            if (PlanarizeHullGeometryBridge.TryHitTestHullRow(
                    view.ActiveViewport,
                    viewportPoint.X,
                    viewportPoint.Y,
                    [newSrf],
                    out PlanarizeHullRowRef localHit,
                    pixelTolerance: 48.0))
            {
                var rowRef = new PlanarizeHullRowRef(newSrfIdx, localHit.Direction, localHit.RowIndex);
                if (!_selectedRows.Contains(rowRef))
                    _selectedRows.Add(rowRef);
            }
        }

        _undoStack.Push(CaptureSnapshot());
        Recompute();
        return true;
    }

    private void OnDialogParametersChanged(PlanarizeHullParameters nextParams)
    {
        if (_closed || _isCommitting)
            return;

        if (nextParams.PlaneMode == PlanarizePlaneMode.ViewBased)
            _activeViewDirection = CaptureActiveViewDirection(_doc.Views.ActiveView);

        _parameters = nextParams;
        _undoStack.Push(CaptureSnapshot());
        Recompute();
    }

    private void OnSessionUndoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryUndo(out var prev) || prev is null)
            return;

        RestoreSnapshot(prev);
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryRedo(out var next) || next is null)
            return;

        RestoreSnapshot(next);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        _parameters = PlanarizeHullParameters.Default;
        _selectedRows.Clear();
        _activeViewDirection = CaptureActiveViewDirection(_doc.Views.ActiveView);
        _undoStack.Push(CaptureSnapshot());
        Recompute();
    }

    private void RestoreSnapshot(SessionSnapshot snapshot)
    {
        _parameters = snapshot.Parameters;
        _selectedRows.Clear();
        _selectedRows.AddRange(snapshot.SelectedRows);
        Recompute();
    }

    private void Recompute()
    {
        if (_closed)
            return;

        _currentOutput?.Dispose();
        _currentOutput = null;

        _solveService.TrySolve(
            _parameters,
            _selectedRows,
            _activeViewDirection,
            _doc.ModelAbsoluteTolerance,
            out _currentOutput,
            buildPreviewBreps: true);

        _conduit.OriginalTargets = _solveService.Targets;
        _conduit.Parameters = _parameters;
        _conduit.SelectedRows = _selectedRows;
        _conduit.CurrentOutput = _currentOutput;
        if (_parameters.Type != PlanarizeHullType.Single)
            _conduit.HoveredRow = null;

        SyncLivePreviews();

        _dialog.SyncState(
            _parameters,
            _solveService.Targets.Count,
            _selectedRows.Count,
            _currentOutput,
            _undoStack.CanUndo,
            _undoStack.CanRedo);

        _doc.Views.Redraw();
    }

    private void SyncLivePreviews()
    {
        _conduit.HiddenOriginalObjectIds.Clear();

        if (_currentOutput is not { Success: true })
        {
            RemoveAllPreviewHelpers();
            return;
        }

        var modifiedIds = new HashSet<Guid>();
        for (int i = 0; i < _currentOutput.Targets.Count; i++)
        {
            var tOut = _currentOutput.Targets[i];
            Guid origId = tOut.Target.ObjectId;

            if (tOut.CoreResult.WasModified && tOut.PreviewBrep is not null)
            {
                modifiedIds.Add(origId);
                _conduit.HiddenOriginalObjectIds.Add(origId);

                if (!_previewHelpers.TryGetValue(origId, out var helper))
                {
                    helper = new LivePreviewObjectHelper();
                    _previewHelpers[origId] = helper;
                }

                helper.SyncBrep(_doc, tOut.PreviewBrep, originalObjectId: origId);
            }
        }

        // Remove preview objects for surfaces that are currently unmodified.
        var toRemove = new List<Guid>();
        foreach (var kvp in _previewHelpers)
        {
            if (!modifiedIds.Contains(kvp.Key))
                toRemove.Add(kvp.Key);
        }

        for (int i = 0; i < toRemove.Count; i++)
        {
            Guid id = toRemove[i];
            if (_previewHelpers.TryGetValue(id, out var helper))
            {
                if (!_documentClosing)
                {
                    try { helper.Remove(_doc); }
                    catch { /* Ignore during document teardown. */ }
                }
                else
                {
                    helper.ClearTrackedId();
                }
                _previewHelpers.Remove(id);
            }
        }
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

        _isCommitting = true;
        try
        {
            FreeformBlendPlugin.Instance?.SavePlanarizeHullPreferences(_parameters);

            var output = _currentOutput;
            if (output is { Success: true })
            {
                bool anyModified = false;
                for (int i = 0; i < output.Targets.Count; i++)
                {
                    if (output.Targets[i].CoreResult.WasModified)
                    {
                        anyModified = true;
                        break;
                    }
                }

                if (anyModified)
                {
                    // Capture active analysis modes from live previews before removing them.
                    var capturedModes = new Dictionary<Guid, List<VisualAnalysisMode>>();
                    foreach (var kvp in _previewHelpers)
                        capturedModes[kvp.Key] = kvp.Value.CaptureModesAndRemove(_doc);
                    _previewHelpers.Clear();

                    _conduit.HiddenOriginalObjectIds.Clear();

                    uint undoSerial = _doc.BeginUndoRecord("FreeformPlanarizeHull");
                    int committedCount = 0;
                    try
                    {
                        for (int i = 0; i < output.Targets.Count; i++)
                        {
                            var tOut = output.Targets[i];
                            if (!tOut.CoreResult.WasModified)
                                continue;

                            Guid origId = tOut.Target.ObjectId;
                            var rhObj = _doc.Objects.FindId(origId);
                            if (rhObj is null || rhObj.IsDeleted)
                                continue;

                            using Brep finalBrep = PlanarizeHullGeometryBridge.BuildPlanarizedBrep(
                                tOut.CoreResult.Surface,
                                tOut.Target,
                                _doc.ModelAbsoluteTolerance,
                                out string? trimWarn);

                            if (!string.IsNullOrEmpty(trimWarn))
                                RhinoApp.WriteLine($"FreeformPlanarizeHull: {trimWarn}");

                            using var objRef = new ObjRef(_doc, origId);
                            if (_doc.Objects.Replace(objRef, finalBrep))
                            {
                                committedCount++;
                                if (capturedModes.TryGetValue(origId, out var modes) && modes.Count > 0)
                                    LivePreviewObjectHelper.ApplyAnalysisModes(_doc, origId, modes);
                            }
                        }
                    }
                    finally
                    {
                        if (undoSerial > 0)
                            _doc.EndUndoRecord(undoSerial);
                    }

                    if (committedCount > 0)
                    {
                        RhinoApp.WriteLine(
                            $"FreeformPlanarizeHull: Planarized {committedCount} surface(s) (Max CV move: {output.CoreResult?.MaxCvDisplacement:F4}).");
                    }
                }
            }
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformPlanarizeHull commit error: {ex.Message}");
        }
        finally
        {
            Cleanup();
            _doc.Views.Redraw();
        }
    }

    private void CancelAndClose()
    {
        if (_closed)
            return;

        Cleanup();
        _doc.Views.Redraw();
    }

    private void Cleanup()
    {
        if (_closed)
            return;
        _closed = true;

        ActiveSessionManager.Unregister(this);

        RhinoDoc.CloseDocument -= OnDocumentClosed;
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;
        _deleteWatcher.Dispose();

        _mouseCallback.Enabled = false;
        _conduit.Enabled = false;
        _conduit.HiddenOriginalObjectIds.Clear();

        RemoveAllPreviewHelpers();

        _currentOutput?.Dispose();
        _currentOutput = null;

        try
        {
            if (_dialog.Visible)
                _dialog.Close();
            _dialog.Dispose();
        }
        catch
        {
            // Ignore disposal race during window closing.
        }

        _solveService.Dispose();
    }

    private void RemoveAllPreviewHelpers()
    {
        foreach (var helper in _previewHelpers.Values)
        {
            if (!_documentClosing)
            {
                try { helper.Remove(_doc); }
                catch { /* Ignore during document teardown. */ }
            }
            else
            {
                helper.ClearTrackedId();
            }
        }
        _previewHelpers.Clear();
    }

    private bool IsAnyPreviewMutating()
    {
        foreach (var helper in _previewHelpers.Values)
        {
            if (helper.IsMutating)
                return true;
        }
        return false;
    }

    private bool IsRelevantWatchedObject(Guid id)
    {
        if (_solveService.FindTargetIndex(id) >= 0)
            return true;

        foreach (var helper in _previewHelpers.Values)
        {
            if (helper.LivePreviewId == id)
                return true;
        }
        return false;
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _documentClosing)
            return;

        for (int i = 0; i < _solveService.Targets.Count; i++)
        {
            var rhObj = _doc.Objects.FindId(_solveService.Targets[i].ObjectId);
            if (rhObj is null || rhObj.IsDeleted)
            {
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDocumentClosed(object? sender, DocumentEventArgs e)
    {
        if (e.DocumentSerialNumber == _doc.RuntimeSerialNumber)
        {
            _documentClosing = true;
            Cleanup();
        }
    }

    private void OnRhinoEscapeKeyPressed(object? sender, EventArgs e)
    {
        try
        {
            if (_closed || _isCommitting || global::Rhino.Commands.Command.InCommand())
                return;

            _inputGuard.ResetCommandTyping();
            Application.Instance.AsyncInvoke(CancelAndClose);
        }
        catch
        {
            // Never throw out of RhinoApp.EscapeKeyPressed.
        }
    }

    private void OnRhinoKeyboardEvent(int key)
    {
        try
        {
            if (_inputGuard.ShouldHandleViewportConfirmKey(key, _dialog.IsWindowFocused, _closed || _isCommitting))
                Application.Instance.AsyncInvoke(CommitAndClose);
        }
        catch
        {
            // Never throw out of RhinoApp.KeyboardEvent.
        }
    }

    private static Vec3 CaptureActiveViewDirection(RhinoView? view)
    {
        if (view?.ActiveViewport is { } vp)
        {
            Vector3d dir = vp.CameraDirection;
            if (dir.IsValid && dir.Unitize())
                return new Vec3(dir.X, dir.Y, dir.Z);
        }
        return Vec3.ZAxis;
    }

    public void Dispose() => Cleanup();
}
