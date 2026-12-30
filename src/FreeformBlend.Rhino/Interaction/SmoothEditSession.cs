using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Smooth;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Freeform Smooth session:
/// - Deterministic recomputation from unmodified originals for the current step count
/// - All smoothing and boundary parameters remain editable at all times
/// - Supports mixed standalone curves and single-face surfaces (Conduit for curves, LivePreviewObjectHelper for surfaces)
/// - 64-step in-session Undo/Redo for parameters, step count, and hull row selection
/// - Atomic commit inside a single Rhino BeginUndoRecord("FreeformSmooth") with KeepOriginals support
/// </summary>
public sealed class SmoothEditSession : IInteractiveToolSession, IDisposable
{
    private sealed record SessionSnapshot(
        SmoothParameters Parameters,
        int StepCount,
        SmoothHullRowRef[] SelectedHullRows);

    private sealed class SnapshotComparer : IEqualityComparer<SessionSnapshot>
    {
        public static readonly SnapshotComparer Instance = new();

        public bool Equals(SessionSnapshot? x, SessionSnapshot? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x is null || y is null) return false;
            if (x.StepCount != y.StepCount) return false;
            if (!Equals(x.Parameters, y.Parameters)) return false;
            if (x.SelectedHullRows.Length != y.SelectedHullRows.Length) return false;
            for (int i = 0; i < x.SelectedHullRows.Length; i++)
            {
                if (x.SelectedHullRows[i] != y.SelectedHullRows[i])
                    return false;
            }
            return true;
        }

        public int GetHashCode(SessionSnapshot obj) =>
            HashCode.Combine(obj.Parameters, obj.StepCount, obj.SelectedHullRows.Length);
    }

    private const long FastDragThrottleMs = 28;

    private readonly RhinoDoc _doc;
    private readonly SmoothSolveService _solveService;
    private readonly SmoothDisplayConduit _conduit;
    private readonly SmoothMouseCallback _mouseCallback;
    private readonly FreeformSmoothDialog _dialog;
    private readonly Dictionary<Guid, LivePreviewObjectHelper> _surfacePreviewHelpers = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<SessionSnapshot> _undoStack = new(64, SnapshotComparer.Instance);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private SmoothParameters _parameters;
    private int _stepCount;
    private readonly List<SmoothHullRowRef> _selectedHullRows = new();
    private SmoothSolveOutput? _currentOutput;
    private bool _isInInteractiveDrag;
    private bool _pendingReleaseRecompute;
    private bool _isCommitting;
    private bool _documentClosing;
    private bool _closed;

    private SmoothEditSession(
        RhinoDoc doc,
        SmoothSolveService solveService,
        SmoothParameters initialParameters,
        FreeformSmoothDialog? existingDialog = null)
    {
        _doc = doc;
        _solveService = solveService;
        _parameters = initialParameters;
        _stepCount = 0;

        _conduit = new SmoothDisplayConduit
        {
            OriginalCurves = _solveService.Curves,
            OriginalSurfaces = _solveService.Surfaces,
            Parameters = _parameters,
            SelectedHullRows = _selectedHullRows
        };

        _mouseCallback = new SmoothMouseCallback(
            _conduit,
            () => _parameters,
            GetHitTestSurfaces,
            OnHullRowClicked,
            CommitAndClose,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
        }
        else
        {
            _dialog = new FreeformSmoothDialog(_parameters);
        }

        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.DragCompleted += OnDragCompleted;
        _dialog.SmoothStepRequested += OnSmoothStepRequested;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.GoRequested += CommitAndClose;
        _dialog.Closed += (_, _) => CancelAndClose();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting || IsAnyPreviewMutating(),
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && IsAnyPreviewMutating();
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting
            ? (_solveService.Surfaces.Count > 0
                ? _solveService.Surfaces[0].ObjectId
                : (_solveService.Curves.Count > 0 ? _solveService.Curves[0].ObjectId : Guid.Empty))
            : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        // Freeform Smooth is an In-Place / KeepOriginals tool without construction history.
    }

    public static void Start(
        RhinoDoc doc,
        SmoothSolveService solveService,
        SmoothParameters initialParameters,
        FreeformSmoothDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(solveService);
        ArgumentNullException.ThrowIfNull(initialParameters);

        ActiveSessionManager.CancelActiveSession();

        var session = new SmoothEditSession(doc, solveService, initialParameters, existingDialog);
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
        new(_parameters, _stepCount, _selectedHullRows.ToArray());

    private IReadOnlyList<BSplineSurfaceData> GetHitTestSurfaces()
    {
        if (_currentOutput is { Success: true } outp && outp.Surfaces.Count == _solveService.Surfaces.Count)
        {
            var list = new BSplineSurfaceData[outp.Surfaces.Count];
            for (int i = 0; i < outp.Surfaces.Count; i++)
                list[i] = outp.Surfaces[i].CoreResult.Surface;
            return list;
        }

        return _solveService.GetOriginalCoreSurfaces();
    }

    private void OnHullRowClicked(SmoothHullRowRef hitRow, bool shiftDown)
    {
        if (_closed || _isCommitting)
            return;

        if (shiftDown)
        {
            int existingIdx = _selectedHullRows.IndexOf(hitRow);
            if (existingIdx >= 0)
                _selectedHullRows.RemoveAt(existingIdx);
            else
                _selectedHullRows.Add(hitRow);
        }
        else
        {
            _selectedHullRows.Clear();
            _selectedHullRows.Add(hitRow);
        }

        _undoStack.Push(CaptureSnapshot());
        Recompute();
    }

    private void OnSmoothStepRequested()
    {
        if (_closed || _isCommitting || _stepCount >= SmoothParameters.MaxSteps)
            return;

        _stepCount = Math.Min(_stepCount + 1, SmoothParameters.MaxSteps);
        if (_parameters.EffectiveUndo < 1.0)
            _parameters = _parameters with { Undo = SmoothParameters.DefaultUndo };

        _undoStack.Push(CaptureSnapshot());
        Recompute();
    }

    private void OnDialogParametersChanged(SmoothParameters nextParams, bool isDragging)
    {
        if (_closed || _isCommitting)
            return;

        _parameters = nextParams;

        if (isDragging)
        {
            if (_dragThrottle.ElapsedMilliseconds < FastDragThrottleMs)
            {
                _pendingReleaseRecompute = true;
                return;
            }

            _dragThrottle.Restart();
            _isInInteractiveDrag = true;
            _pendingReleaseRecompute = true;
            Recompute(syncLiveDocument: false, syncDialogControls: false);
        }
        else
        {
            _isInInteractiveDrag = false;
            _pendingReleaseRecompute = false;
            _undoStack.Push(CaptureSnapshot());
            Recompute(syncLiveDocument: true, syncDialogControls: true);
        }
    }

    private void OnDragCompleted()
    {
        if (_closed || _isCommitting)
            return;

        bool wasDragging = _isInInteractiveDrag;
        _isInInteractiveDrag = false;
        _undoStack.Push(CaptureSnapshot());

        if (_pendingReleaseRecompute || wasDragging)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true, syncDialogControls: true);
        }
        else
        {
            _doc.Views.Redraw();
        }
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

        _stepCount = 0;
        _parameters = _parameters with { Undo = SmoothParameters.DefaultUndo };
        _undoStack.Push(CaptureSnapshot());
        Recompute();
    }

    private void RestoreSnapshot(SessionSnapshot snapshot)
    {
        _parameters = snapshot.Parameters;
        _stepCount = snapshot.StepCount;
        _selectedHullRows.Clear();
        _selectedHullRows.AddRange(snapshot.SelectedHullRows);
        Recompute();
    }

    private void Recompute(bool syncLiveDocument = true, bool syncDialogControls = true)
    {
        if (_closed)
            return;

        _currentOutput?.Dispose();
        _currentOutput = null;

        _solveService.TrySolve(
            _parameters,
            _stepCount,
            _selectedHullRows,
            _doc.ModelAbsoluteTolerance,
            out _currentOutput,
            buildPreviewGeometry: true);

        _conduit.OriginalCurves = _solveService.Curves;
        _conduit.OriginalSurfaces = _solveService.Surfaces;
        _conduit.Parameters = _parameters;
        _conduit.SelectedHullRows = _selectedHullRows;
        _conduit.CurrentOutput = _currentOutput;
        if (_parameters.TargetScope != SmoothTargetScope.HullRows)
            _conduit.HoveredHullRow = null;

        SyncLivePreviews(syncLiveDocument);

        if (syncDialogControls)
        {
            _dialog.SyncState(
                _parameters,
                _solveService.Curves.Count,
                _solveService.Surfaces.Count,
                _selectedHullRows.Count,
                _stepCount,
                _currentOutput,
                _undoStack.CanUndo,
                _undoStack.CanRedo);
        }
        else
        {
            _dialog.UpdateDiagnosticsOnly(
                _parameters,
                _solveService.Curves.Count,
                _solveService.Surfaces.Count,
                _selectedHullRows.Count,
                _stepCount,
                _currentOutput);
        }

        _doc.Views.Redraw();
    }

    private void SyncLivePreviews(bool syncLiveDocument)
    {
        _conduit.HiddenOriginalObjectIds.Clear();

        if (!syncLiveDocument)
        {
            // During fast slider drags, avoid doc.Objects.Replace / mesh rebuild stalls:
            // hide original modified objects and any existing live preview Breps, and let
            // SmoothDisplayConduit draw the lightweight shaded preview directly.
            _conduit.HasLiveDocumentObjects = false;
            if (_currentOutput is { Success: true })
            {
                if (!_parameters.KeepOriginals)
                {
                    for (int i = 0; i < _currentOutput.Curves.Count; i++)
                    {
                        var cOut = _currentOutput.Curves[i];
                        if (cOut.CoreResult.WasModified)
                            _conduit.HiddenOriginalObjectIds.Add(cOut.Target.ObjectId);
                    }

                    for (int i = 0; i < _currentOutput.Surfaces.Count; i++)
                    {
                        var sOut = _currentOutput.Surfaces[i];
                        if (sOut.CoreResult.WasModified)
                            _conduit.HiddenOriginalObjectIds.Add(sOut.Target.ObjectId);
                    }
                }
            }

            foreach (var helper in _surfacePreviewHelpers.Values)
            {
                if (helper.LivePreviewId != Guid.Empty)
                    _conduit.HiddenOriginalObjectIds.Add(helper.LivePreviewId);
            }
            return;
        }

        _conduit.HasLiveDocumentObjects = true;

        if (_currentOutput is not { Success: true })
        {
            RemoveAllPreviewHelpers();
            return;
        }

        // Hide original modified curves when KeepOriginals is false (preview curve is drawn by conduit).
        if (!_parameters.KeepOriginals)
        {
            for (int i = 0; i < _currentOutput.Curves.Count; i++)
            {
                var cOut = _currentOutput.Curves[i];
                if (cOut.CoreResult.WasModified)
                    _conduit.HiddenOriginalObjectIds.Add(cOut.Target.ObjectId);
            }
        }

        // Manage LivePreviewObjectHelper instances for modified surfaces.
        var modifiedSurfaceIds = new HashSet<Guid>();
        for (int i = 0; i < _currentOutput.Surfaces.Count; i++)
        {
            var sOut = _currentOutput.Surfaces[i];
            Guid origId = sOut.Target.ObjectId;

            if (sOut.CoreResult.WasModified && sOut.PreviewBrep is not null)
            {
                modifiedSurfaceIds.Add(origId);
                if (!_parameters.KeepOriginals)
                    _conduit.HiddenOriginalObjectIds.Add(origId);

                if (!_surfacePreviewHelpers.TryGetValue(origId, out var helper))
                {
                    helper = new LivePreviewObjectHelper();
                    _surfacePreviewHelpers[origId] = helper;
                }

                helper.SyncBrep(_doc, sOut.PreviewBrep, originalObjectId: origId);
            }
        }

        var toRemove = new List<Guid>();
        foreach (var kvp in _surfacePreviewHelpers)
        {
            if (!modifiedSurfaceIds.Contains(kvp.Key))
                toRemove.Add(kvp.Key);
        }

        for (int i = 0; i < toRemove.Count; i++)
        {
            Guid id = toRemove[i];
            if (_surfacePreviewHelpers.TryGetValue(id, out var helper))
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
                _surfacePreviewHelpers.Remove(id);
            }
        }
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

        _dialog.FlushPendingEdits();
        _isCommitting = true;
        try
        {
            FreeformBlendPlugin.Instance?.SaveSmoothPreferences(_parameters);

            var output = _currentOutput;
            if (output is { Success: true })
            {
                bool anyModified = false;
                for (int i = 0; i < output.Curves.Count; i++)
                {
                    if (output.Curves[i].CoreResult.WasModified)
                    {
                        anyModified = true;
                        break;
                    }
                }
                if (!anyModified)
                {
                    for (int i = 0; i < output.Surfaces.Count; i++)
                    {
                        if (output.Surfaces[i].CoreResult.WasModified)
                        {
                            anyModified = true;
                            break;
                        }
                    }
                }

                if (anyModified)
                {
                    var capturedModes = new Dictionary<Guid, List<VisualAnalysisMode>>();
                    foreach (var kvp in _surfacePreviewHelpers)
                        capturedModes[kvp.Key] = kvp.Value.CaptureModesAndRemove(_doc);
                    _surfacePreviewHelpers.Clear();

                    _conduit.HiddenOriginalObjectIds.Clear();

                    uint undoSerial = _doc.BeginUndoRecord("FreeformSmooth");
                    int committedCurves = 0;
                    int committedSurfaces = 0;
                    try
                    {
                        for (int i = 0; i < output.Curves.Count; i++)
                        {
                            var cOut = output.Curves[i];
                            if (!cOut.CoreResult.WasModified)
                                continue;

                            using NurbsCurve finalCurve = SmoothGeometryBridge.BuildSmoothedCurve(cOut.CoreResult.Curve);
                            if (_parameters.KeepOriginals)
                            {
                                Guid newId = _doc.Objects.AddCurve(finalCurve, cOut.Target.SourceAttributes);
                                if (newId != Guid.Empty)
                                    committedCurves++;
                            }
                            else
                            {
                                Guid origId = cOut.Target.ObjectId;
                                var rhObj = _doc.Objects.FindId(origId);
                                if (rhObj is null || rhObj.IsDeleted)
                                    continue;

                                using var objRef = new ObjRef(_doc, origId);
                                if (_doc.Objects.Replace(objRef, finalCurve))
                                    committedCurves++;
                            }
                        }

                        for (int i = 0; i < output.Surfaces.Count; i++)
                        {
                            var sOut = output.Surfaces[i];
                            if (!sOut.CoreResult.WasModified)
                                continue;

                            Guid origId = sOut.Target.ObjectId;
                            using Brep finalBrep = SmoothGeometryBridge.BuildSmoothedBrep(
                                sOut.CoreResult.Surface,
                                sOut.Target,
                                _doc.ModelAbsoluteTolerance,
                                out string? trimWarn);

                            if (!string.IsNullOrEmpty(trimWarn))
                                RhinoApp.WriteLine($"FreeformSmooth: {trimWarn}");

                            if (_parameters.KeepOriginals)
                            {
                                Guid newId = _doc.Objects.AddBrep(finalBrep, sOut.Target.SourceAttributes);
                                if (newId != Guid.Empty)
                                {
                                    committedSurfaces++;
                                    if (capturedModes.TryGetValue(origId, out var modes) && modes.Count > 0)
                                        LivePreviewObjectHelper.ApplyAnalysisModes(_doc, newId, modes);
                                }
                            }
                            else
                            {
                                var rhObj = _doc.Objects.FindId(origId);
                                if (rhObj is null || rhObj.IsDeleted)
                                    continue;

                                using var objRef = new ObjRef(_doc, origId);
                                if (_doc.Objects.Replace(objRef, finalBrep))
                                {
                                    committedSurfaces++;
                                    if (capturedModes.TryGetValue(origId, out var modes) && modes.Count > 0)
                                        LivePreviewObjectHelper.ApplyAnalysisModes(_doc, origId, modes);
                                }
                            }
                        }
                    }
                    finally
                    {
                        if (undoSerial > 0)
                            _doc.EndUndoRecord(undoSerial);
                    }

                    if (committedCurves > 0 || committedSurfaces > 0)
                    {
                        RhinoApp.WriteLine(
                            $"FreeformSmooth: Smoothed {committedCurves} curve(s) and {committedSurfaces} surface(s) ({_stepCount} step(s), Max CV move: {output.CoreResult?.MaxCvDisplacement:F4}).");
                    }
                }
            }
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformSmooth commit error: {ex.Message}");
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
        _conduit.Dispose();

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
        foreach (var helper in _surfacePreviewHelpers.Values)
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
        _surfacePreviewHelpers.Clear();
    }

    private bool IsAnyPreviewMutating()
    {
        foreach (var helper in _surfacePreviewHelpers.Values)
        {
            if (helper.IsMutating)
                return true;
        }
        return false;
    }

    private bool IsRelevantWatchedObject(Guid id)
    {
        if (_solveService.ContainsObjectId(id))
            return true;

        foreach (var helper in _surfacePreviewHelpers.Values)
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

        for (int i = 0; i < _solveService.Curves.Count; i++)
        {
            var rhObj = _doc.Objects.FindId(_solveService.Curves[i].ObjectId);
            if (rhObj is null || rhObj.IsDeleted)
            {
                CancelAndClose();
                return;
            }
        }

        for (int i = 0; i < _solveService.Surfaces.Count; i++)
        {
            var rhObj = _doc.Objects.FindId(_solveService.Surfaces[i].ObjectId);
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

    public void Dispose() => Cleanup();
}
