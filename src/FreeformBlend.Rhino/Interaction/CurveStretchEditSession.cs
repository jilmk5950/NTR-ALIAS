using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Stretch;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Autodesk Alias 2026-style Curve Edit > Stretch session:
/// - Hides the original curve while previewing in-place (unless Keep Originals is enabled)
/// - Renders 60fps Conduit previews during active drag and syncs <see cref="LivePreviewObjectHelper"/> on release
/// - Hosts <see cref="FreeformCurveStretchDialog"/>, <see cref="CurveStretchDisplayConduit"/>,
///   <see cref="CurveStretchMouseCallback"/>, and <see cref="StretchSceneSnapHelper"/>
/// - Provides 64-step in-session Undo/Redo and atomic Rhino <c>BeginUndoRecord("FreeformCurveStretch")</c> commit
/// </summary>
public sealed class CurveStretchEditSession : IInteractiveToolSession, IDisposable
{
    private const long FastDragThrottleMs = 16;

    private sealed class CurveStretchStateComparer : IEqualityComparer<CurveStretchState>
    {
        public static readonly CurveStretchStateComparer Instance = new();
        public bool Equals(CurveStretchState? x, CurveStretchState? y) =>
            x is null ? y is null : x.NearlyEquals(y);
        public int GetHashCode(CurveStretchState obj) =>
            HashCode.Combine(obj.ParameterMode, obj.ActiveHandleIndex, obj.Handles.Count);
    }

    private readonly RhinoDoc _doc;
    private readonly CurveStretchSolveService _solveService;
    private readonly StretchSceneSnapHelper _snapHelper = new();
    private readonly CurveStretchDisplayConduit _conduit;
    private readonly CurveStretchMouseCallback _mouseCallback;
    private readonly FreeformCurveStretchDialog _dialog;
    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<CurveStretchState> _undoStack = new(64, CurveStretchStateComparer.Instance);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private CurveStretchState _state;
    private CurveStretchPreferences _prefs;
    private CurveStretchRhinoOutput? _currentOutput;
    private BSplineCurveData? _activeDragBaseCurve;
    private int _lastPriorityHandleIndex = -1;
    private bool _lastPriorityIsTangent;
    private bool _isInInteractiveDrag;
    private bool _pendingReleaseRecompute;
    private bool _isCommitting;
    private bool _documentClosing;
    private bool _closed;

    private CurveStretchEditSession(
        RhinoDoc doc,
        CurveStretchSolveService solveService,
        CurveStretchPreferences initialPrefs,
        FreeformCurveStretchDialog? existingDialog = null)
    {
        _doc = doc;
        _solveService = solveService;
        _prefs = initialPrefs;

        var prepared = _solveService.Prepared
            ?? throw new InvalidOperationException("CurveStretchSolveService was not initialized.");

        _state = CurveStretchSolver.CreateInitialState(prepared, _prefs.ParameterMode);

        _conduit = new CurveStretchDisplayConduit
        {
            State = _state,
            OriginalCurve = _solveService.OriginalNurbs,
            OriginalControlPoints = _solveService.OriginalControlPoints,
            CharacteristicLength = _solveService.OriginalCharacteristicLength,
            ShowControlPolygon = _prefs.ShowControlPolygon,
            ProxyDisplay = _prefs.ProxyDisplay,
            ShowCurvatureComb = _prefs.ShowCurvatureComb,
            CombScale = _prefs.CombScale
        };

        _mouseCallback = new CurveStretchMouseCallback(
            _doc,
            _conduit,
            _snapHelper,
            () => _state,
            () => _solveService.Prepared,
            () => _currentOutput?.CoreResult?.Curve ?? _solveService.Prepared?.OriginalCurve,
            () => _currentOutput?.PreviewCurve ?? _solveService.OriginalNurbs,
            () => _solveService.TargetObjectId,
            () => _previewHelper.LivePreviewId,
            () => _prefs.DragSensitivity,
            OnViewportStateEdited,
            OnDragCompleted,
            CommitAndClose,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.UpdateMaxHandles(prepared.MaxHandles);
        }
        else
        {
            _dialog = new FreeformCurveStretchDialog(_state, _prefs, prepared.MaxHandles);
        }
        _dialog.ParameterModeChanged += OnParameterModeChanged;
        _dialog.AddHandleRequested += OnAddHandleRequested;
        _dialog.RemoveHandleRequested += OnRemoveHandleRequested;
        _dialog.ActiveHandleSelected += OnActiveHandleSelected;
        _dialog.ActiveHandleParamChanged += OnActiveHandleParamChanged;
        _dialog.ToggleActiveTangentRequested += OnToggleActiveTangentRequested;
        _dialog.ResetActiveTangentRequested += OnResetActiveTangentRequested;
        _dialog.TangentScaleChanged += OnDialogTangentScaleChanged;
        _dialog.OrientTangentAxisRequested += OnOrientTangentAxisRequested;
        _dialog.FlipTangentRequested += OnFlipTangentRequested;
        _dialog.DisplayOptionsChanged += OnDisplayOptionsChanged;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.GoRequested += CommitAndClose;
        _dialog.Closed += (_, _) => Cleanup();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting || _previewHelper.IsMutating,
            isRelevantObject: id =>
                id != Guid.Empty &&
                (id == _solveService.TargetObjectId || id == _previewHelper.LivePreviewId),
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && _previewHelper.IsMutating;
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting ? _solveService.TargetObjectId : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        // Curve Stretch is a history-free In-Place / Copy tool.
    }

    public static void Start(
        RhinoDoc doc,
        CurveStretchSolveService solveService,
        CurveStretchPreferences initialPrefs,
        FreeformCurveStretchDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(solveService);
        ArgumentNullException.ThrowIfNull(initialPrefs);

        ActiveSessionManager.CancelActiveSession();

        var session = new CurveStretchEditSession(doc, solveService, initialPrefs, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
    }

    private void Begin()
    {
        SyncHiddenIds(hideLivePreview: false);
        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;

        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;
        _deleteWatcher.Start();

        _undoStack.Reset(_state);
        Recompute(syncLiveDocument: true);
        SyncFullDialogState();
        if (!_dialog.Visible)
            _dialog.Show();
    }

    private void SyncHiddenIds(bool hideLivePreview)
    {
        _conduit.HiddenOriginalObjectId = _prefs.KeepOriginals ? Guid.Empty : _solveService.TargetObjectId;
        _conduit.HiddenLivePreviewId = hideLivePreview ? _previewHelper.LivePreviewId : Guid.Empty;
    }

    private void OnParameterModeChanged(CurveStretchParameterMode mode)
    {
        if (_closed || _isCommitting || _state.ParameterMode == mode)
            return;

        _state = _state with { ParameterMode = mode };
        _prefs = _prefs with { ParameterMode = mode };
        _conduit.State = _state;
        _undoStack.Push(_state);
        SyncFullDialogState();
        _doc.Views.Redraw();
    }

    private void OnAddHandleRequested()
    {
        if (_closed || _isCommitting || _solveService.Prepared is null)
            return;

        if (!CurveStretchSolver.TryAddHandle(_solveService.Prepared, _state, out var next))
            return;

        _state = next;
        _activeDragBaseCurve = null;
        _undoStack.Push(_state);
        Recompute(syncLiveDocument: true, baseCurve: _state.CurrentCurve);
        SyncFullDialogState();
    }

    private void OnRemoveHandleRequested()
    {
        if (_closed || _isCommitting || _solveService.Prepared is null)
            return;

        if (!CurveStretchSolver.TryRemoveHandle(_solveService.Prepared, _state, out var next))
            return;

        _state = next;
        _activeDragBaseCurve = null;
        _undoStack.Push(_state);
        Recompute(syncLiveDocument: true, baseCurve: _state.CurrentCurve);
        SyncFullDialogState();
    }

    private void OnActiveHandleSelected(int handleIndex)
    {
        if (_closed || _isCommitting || handleIndex < 0 || handleIndex >= _state.Handles.Count)
            return;

        _state = _state with { ActiveHandleIndex = handleIndex };
        _conduit.State = _state;
        SyncFullDialogState();
        _doc.Views.Redraw();
    }

    private void OnActiveHandleParamChanged(double targetU)
    {
        if (_closed || _isCommitting || _solveService.Prepared is null)
            return;

        _state = CurveStretchSolver.SlideHandleParameter(
            _solveService.Prepared,
            _state,
            _state.ActiveHandleIndex,
            targetU);

        _activeDragBaseCurve = null;
        _undoStack.Push(_state);
        Recompute(syncLiveDocument: true, baseCurve: _state.CurrentCurve);
        SyncFullDialogState();
    }

    private void OnToggleActiveTangentRequested()
    {
        if (_closed || _isCommitting || _solveService.Prepared is null || _state.ActiveHandle is null)
            return;

        bool nextEnabled = !_state.ActiveHandle.TangentEnabled;
        _state = CurveStretchSolver.SetHandleTangentEnabled(
            _solveService.Prepared,
            _state,
            _state.ActiveHandleIndex,
            nextEnabled);

        _activeDragBaseCurve = null;
        _undoStack.Push(_state);
        Recompute(syncLiveDocument: true, baseCurve: _state.CurrentCurve);
        SyncFullDialogState();
    }

    private void OnResetActiveTangentRequested()
    {
        if (_closed || _isCommitting || _solveService.Prepared is null || _state.ActiveHandle is not { TangentEnabled: true } active)
            return;

        _solveService.Prepared.EvaluateOriginal(active.Parameter, out _, out Vec3 origTan, out _);
        if (origTan.Length <= 1e-9)
            return;

        var list = new CurveStretchHandle[_state.Handles.Count];
        for (int i = 0; i < _state.Handles.Count; i++)
        {
            list[i] = i == _state.ActiveHandleIndex
                ? active with { TangentVector = origTan, BaseTangentLength = origTan.Length }
                : _state.Handles[i];
        }

        _state = _state with { Handles = list };
        _lastPriorityHandleIndex = _state.ActiveHandleIndex;
        _lastPriorityIsTangent = true;
        SolveAndCommitDiscreteEdit();
    }

    private void OnDialogTangentScaleChanged(double scale, bool isDragging)
    {
        if (_closed || _isCommitting || _state.ActiveHandle is not { TangentEnabled: true })
            return;

        if (isDragging && !_isInInteractiveDrag)
            _activeDragBaseCurve = _state.CurrentCurve;

        _state = CurveStretchSolver.WithHandleTangentScale(_state, _state.ActiveHandleIndex, scale);
        _lastPriorityHandleIndex = _state.ActiveHandleIndex;
        _lastPriorityIsTangent = true;
        _conduit.State = _state;

        if (isDragging)
        {
            ApplyThrottledDragUpdate(fromViewport: false);
        }
        else
        {
            _isInInteractiveDrag = false;
            _pendingReleaseRecompute = false;
            SyncHiddenIds(hideLivePreview: false);
            SolveAndCommitDiscreteEdit();
        }
    }

    private void OnOrientTangentAxisRequested(Vec3 axis)
    {
        if (_closed || _isCommitting || _state.ActiveHandle is not { TangentEnabled: true } active)
            return;

        Vec3 aligned = CurveStretchSolver.OrientTangentAlongAxis(active.TangentVector, axis, flipIfAligned: true);
        _state = CurveStretchSolver.WithHandleTangent(_state, _state.ActiveHandleIndex, aligned);
        _lastPriorityHandleIndex = _state.ActiveHandleIndex;
        _lastPriorityIsTangent = true;
        SolveAndCommitDiscreteEdit();
    }

    private void OnFlipTangentRequested()
    {
        if (_closed || _isCommitting || _state.ActiveHandle is not { TangentEnabled: true } active)
            return;

        _state = CurveStretchSolver.WithHandleTangent(_state, _state.ActiveHandleIndex, -active.TangentVector);
        _lastPriorityHandleIndex = _state.ActiveHandleIndex;
        _lastPriorityIsTangent = true;
        SolveAndCommitDiscreteEdit();
    }

    private void SolveAndCommitDiscreteEdit()
    {
        var baseCurve = _state.CurrentCurve;
        _activeDragBaseCurve = null;
        Recompute(syncLiveDocument: true, baseCurve: baseCurve);
        if (_solveService.Prepared is not null && _currentOutput?.CoreResult is { Success: true } cr)
        {
            _state = CurveStretchSolver.CommitSolvedCurve(_solveService.Prepared, _state, cr);
            _conduit.State = _state;
        }
        _undoStack.Push(_state);
        SyncFullDialogState();
    }

    private void OnDisplayOptionsChanged(CurveStretchPreferences nextPrefs)
    {
        if (_closed || _isCommitting)
            return;

        bool combJustEnabled = !_prefs.ShowCurvatureComb && nextPrefs.ShowCurvatureComb;
        bool keepChanged = _prefs.KeepOriginals != nextPrefs.KeepOriginals;
        _prefs = nextPrefs with { ParameterMode = _state.ParameterMode };

        _conduit.ShowControlPolygon = _prefs.ShowControlPolygon;
        _conduit.ProxyDisplay = _prefs.ProxyDisplay;
        _conduit.ShowCurvatureComb = _prefs.ShowCurvatureComb;
        _conduit.CombScale = _prefs.CombScale;
        SyncHiddenIds(hideLivePreview: _isInInteractiveDrag);

        if (combJustEnabled)
        {
            Recompute(syncLiveDocument: false);
            SyncFullDialogState();
        }
        else
        {
            if (keepChanged)
                SyncFullDialogState();
            _doc.Views.Redraw();
        }
    }

    private void OnViewportStateEdited(
        CurveStretchState updated,
        BSplineCurveData? dragBaseCurve,
        bool isDragging,
        int priorityHandleIdx,
        bool priorityIsTan)
    {
        if (_closed || _isCommitting)
            return;

        _state = updated;
        _activeDragBaseCurve = dragBaseCurve ?? updated.CurrentCurve;
        _lastPriorityHandleIndex = priorityHandleIdx;
        _lastPriorityIsTangent = priorityIsTan;
        _conduit.State = _state;

        if (isDragging)
        {
            ApplyThrottledDragUpdate(fromViewport: true);
        }
        else
        {
            SyncFullDialogState();
            _doc.Views.Redraw();
        }
    }

    private void ApplyThrottledDragUpdate(bool fromViewport)
    {
        if (_dragThrottle.ElapsedMilliseconds < FastDragThrottleMs)
        {
            _pendingReleaseRecompute = true;
            return;
        }

        _dragThrottle.Restart();
        _isInInteractiveDrag = true;
        _pendingReleaseRecompute = true;

        SyncHiddenIds(hideLivePreview: true);
        Recompute(syncLiveDocument: false, baseCurve: _activeDragBaseCurve ?? _state.CurrentCurve);

        if (fromViewport)
            _dialog.SyncDragValuesOnly(_state, _currentOutput);
    }

    private void OnDragCompleted()
    {
        if (_closed || _isCommitting)
            return;

        bool wasDragging = _isInInteractiveDrag;
        var baseCurve = _activeDragBaseCurve ?? _state.CurrentCurve;
        _isInInteractiveDrag = false;
        _activeDragBaseCurve = null;
        SyncHiddenIds(hideLivePreview: false);

        if (_pendingReleaseRecompute || wasDragging || baseCurve is not null)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true, baseCurve: baseCurve);
        }

        // Commit solved curve and Floating interior parameters onto live state.
        if (_solveService.Prepared is not null && _currentOutput?.CoreResult is { Success: true } cr)
        {
            _state = CurveStretchSolver.CommitSolvedCurve(_solveService.Prepared, _state, cr);
            _conduit.State = _state;
        }

        _undoStack.Push(_state);
        SyncFullDialogState();
        _doc.Views.Redraw();
    }

    private void OnSessionUndoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryUndo(out var prev) || prev is null)
            return;

        _pendingReleaseRecompute = false;
        _activeDragBaseCurve = null;
        _state = prev;
        _prefs = _prefs with { ParameterMode = _state.ParameterMode };
        _conduit.State = _state;
        Recompute(syncLiveDocument: true, baseCurve: _state.CurrentCurve);
        SyncFullDialogState();
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryRedo(out var next) || next is null)
            return;

        _pendingReleaseRecompute = false;
        _activeDragBaseCurve = null;
        _state = next;
        _prefs = _prefs with { ParameterMode = _state.ParameterMode };
        _conduit.State = _state;
        Recompute(syncLiveDocument: true, baseCurve: _state.CurrentCurve);
        SyncFullDialogState();
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting || _solveService.Prepared is null)
            return;

        _pendingReleaseRecompute = false;
        _activeDragBaseCurve = null;
        _state = CurveStretchSolver.CreateInitialState(_solveService.Prepared, _state.ParameterMode);
        _lastPriorityHandleIndex = -1;
        _lastPriorityIsTangent = false;
        _conduit.State = _state;
        _undoStack.Push(_state);
        Recompute(syncLiveDocument: true, baseCurve: _state.CurrentCurve);
        SyncFullDialogState();
    }

    private void SyncFullDialogState()
    {
        int maxHandles = _solveService.Prepared?.MaxHandles ?? 2;
        _dialog.SyncState(_state, _prefs, maxHandles, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
    }

    private void Recompute(bool syncLiveDocument, BSplineCurveData? baseCurve = null)
    {
        _currentOutput?.Dispose();
        _currentOutput = null;

        bool solved = _solveService.TrySolve(
            _state,
            baseCurve ?? _state.CurrentCurve,
            computeComb: _prefs.ShowCurvatureComb,
            combDensity: _prefs.CombDensity,
            priorityHandleIndex: _lastPriorityHandleIndex,
            priorityIsTangent: _lastPriorityIsTangent,
            out var output,
            buildPreviewCurve: true) && output is not null;

        if (solved && output is not null && output.Success)
        {
            _currentOutput = output;
            bool synced = false;
            if (syncLiveDocument && output.PreviewCurve is not null)
            {
                synced = _previewHelper.SyncCurve(_doc, output.PreviewCurve, originalObjectId: _solveService.TargetObjectId);
                SyncHiddenIds(hideLivePreview: false);
            }

            _conduit.HasLiveDocumentObject = syncLiveDocument && synced;
            _conduit.State = _state;
            _conduit.Output = output;
        }
        else
        {
            string err = output?.ErrorMessage ?? "Curve Stretch solver failed.";
            output?.Dispose();
            _conduit.Output = new CurveStretchRhinoOutput { Success = false, ErrorMessage = err };
            _conduit.HasLiveDocumentObject = false;
        }

        _doc.Views.Redraw();
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

        if (_pendingReleaseRecompute)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true);
        }

        if (_currentOutput is null || !_currentOutput.Success || _currentOutput.CoreResult is null)
        {
            RhinoApp.WriteLine("FreeformCurveStretch: Cannot commit because stretch failed to solve.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        // Capture visual analysis modes and clean up live preview BEFORE BeginUndoRecord.
        var previewModes = _previewHelper.CaptureModesAndRemove(_doc);
        _conduit.HiddenOriginalObjectId = Guid.Empty;
        _conduit.HiddenLivePreviewId = Guid.Empty;

        try
        {
            FreeformBlendPlugin.Instance?.SaveCurveStretchPreferences(_prefs with { ParameterMode = _state.ParameterMode });

            var core = _currentOutput.CoreResult;
            if (core.WasModified)
            {
                using NurbsCurve? finalCurve = _solveService.BuildCommitCurve(_currentOutput);
                if (finalCurve is not null)
                {
                    uint undoSerial = _doc.BeginUndoRecord("FreeformCurveStretch");
                    try
                    {
                        if (_prefs.KeepOriginals)
                        {
                            Guid newId = _doc.Objects.AddCurve(finalCurve, _solveService.SourceAttributes);
                            if (newId != Guid.Empty && previewModes.Count > 0)
                                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, newId, previewModes);

                            if (newId != Guid.Empty)
                                RhinoApp.WriteLine($"FreeformCurveStretch [Keep Originals]: Created stretched curve (Max Dev: {core.MaxCurveDeviation:F4}).");
                        }
                        else
                        {
                            var origObj = _doc.Objects.FindId(_solveService.TargetObjectId);
                            if (origObj is not null && !origObj.IsDeleted)
                            {
                                bool gripsWereOn = origObj.GripsOn;
                                var origModes = LivePreviewObjectHelper.CaptureActiveAnalysisModes(_doc, _solveService.TargetObjectId);
                                using var attrs = origObj.Attributes.Duplicate();
                                attrs.Visible = true;

                                using var targetRef = new ObjRef(_doc, _solveService.TargetObjectId);
                                if (_doc.Objects.Replace(targetRef, finalCurve))
                                {
                                    var replaced = _doc.Objects.FindId(_solveService.TargetObjectId);
                                    if (replaced is not null)
                                    {
                                        _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                                        if (previewModes.Count > 0)
                                            LivePreviewObjectHelper.ApplyAnalysisModes(_doc, _solveService.TargetObjectId, previewModes);
                                        else if (origModes.Count > 0)
                                            LivePreviewObjectHelper.ApplyAnalysisModes(_doc, _solveService.TargetObjectId, origModes);

                                        if (gripsWereOn)
                                            replaced.GripsOn = true;
                                    }

                                    RhinoApp.WriteLine($"FreeformCurveStretch [In-Place]: Updated curve (Max Dev: {core.MaxCurveDeviation:F4}).");
                                }
                            }
                        }
                    }
                    finally
                    {
                        if (undoSerial > 0)
                            _doc.EndUndoRecord(undoSerial);
                    }
                }
            }
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformCurveStretch commit error: {ex.Message}");
        }
        finally
        {
            Cleanup();
            _dialog.Close();
        }
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _previewHelper.IsMutating)
            return;

        if (_previewHelper.LivePreviewId != Guid.Empty && _doc.Objects.FindId(_previewHelper.LivePreviewId) is null)
        {
            _previewHelper.ClearTrackedId();
            RhinoApp.WriteLine("FreeformCurveStretch: Active preview curve was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_doc.Objects.FindId(_solveService.TargetObjectId) is null)
        {
            RhinoApp.WriteLine("FreeformCurveStretch: Target curve was deleted; session closed.");
            CancelAndClose();
        }
    }

    private void OnDocumentClosed(object? sender, DocumentEventArgs e)
    {
        try
        {
            if (e.DocumentSerialNumber == _doc.RuntimeSerialNumber)
            {
                _documentClosing = true;
                CancelAndClose();
            }
        }
        catch
        {
            // Never throw out of RhinoDoc.CloseDocument.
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

    public void CancelAndClose()
    {
        if (_closed)
            return;
        Cleanup();
        _dialog.Close();
    }

    private void Cleanup()
    {
        if (_closed)
            return;
        _closed = true;

        RhinoDoc.CloseDocument -= OnDocumentClosed;
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;
        _deleteWatcher.Dispose();

        _mouseCallback.Enabled = false;
        _conduit.Enabled = false;
        _conduit.Output = null;
        _conduit.HasLiveDocumentObject = false;
        _conduit.HiddenOriginalObjectId = Guid.Empty;
        _conduit.HiddenLivePreviewId = Guid.Empty;
        _conduit.Dispose();

        if (!_documentClosing)
        {
            try { _previewHelper.Remove(_doc); }
            catch { /* Ignore during document teardown. */ }
        }
        else
        {
            _previewHelper.ClearTrackedId();
        }

        _snapHelper.Dispose();
        _currentOutput?.Dispose();
        _currentOutput = null;
        _solveService.Dispose();
        ActiveSessionManager.Unregister(this);

        if (!_documentClosing)
        {
            try { _doc.Views.Redraw(); }
            catch { /* Ignore during shutdown. */ }
        }
    }

    public void Dispose() => Cleanup();
}
