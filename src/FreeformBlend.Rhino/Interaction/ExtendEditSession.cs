using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Extend;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Alias 2026-style Surface Extend (Along Edge, In-Place) session:
/// - Hides original target surface(s) via <see cref="ExtendDisplayConduit.HiddenOriginalObjectIds"/> until Go
/// - Maintains one <see cref="LivePreviewObjectHelper"/> per target surface for live Zebra/EMap analysis
/// - Hosts <see cref="FreeformExtendDialog"/>, <see cref="ExtendDisplayConduit"/>, and <see cref="ExtendMouseCallback"/>
/// - Provides 64-step in-session Undo/Redo and safe Enter/Space/Esc/right-click handling
/// - Commits all target surfaces In-Place inside a single atomic Rhino <c>BeginUndoRecord("FreeformExtend")</c>
/// </summary>
public sealed class ExtendEditSession : IInteractiveToolSession, IDisposable
{
    private const long FastDragThrottleMs = 16;
    private const long AnalysisDragThrottleMs = 55;

    private sealed class ExtendParametersComparer : IEqualityComparer<ExtendParameters>
    {
        public static readonly ExtendParametersComparer Instance = new();
        public bool Equals(ExtendParameters? x, ExtendParameters? y) =>
            x is null ? y is null : x.NearlyEquals(y);
        public int GetHashCode(ExtendParameters obj) =>
            HashCode.Combine(obj.Measurement, obj.ChainSelect, obj.InterContinuityCheck, obj.ActiveHandle);
    }

    private readonly RhinoDoc _doc;
    private readonly ExtendSolveService _solveService;
    private readonly ExtendDisplayConduit _conduit;
    private readonly ExtendMouseCallback _mouseCallback;
    private readonly FreeformExtendDialog _dialog;
    private readonly Dictionary<Guid, LivePreviewObjectHelper> _previewHelpers = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<ExtendParameters> _undoStack = new(64, ExtendParametersComparer.Instance);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private ExtendParameters _parameters;
    private bool _showControlPolygon;
    private double _dragSensitivity;
    private ExtendSolveOutput? _currentOutput;
    private bool _isCommitting;
    private bool _isInInteractiveDrag;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private ExtendEditSession(
        RhinoDoc doc,
        ExtendSolveService solveService,
        ExtendParameters initialParameters,
        bool showControlPolygon,
        double dragSensitivity)
    {
        _doc = doc;
        _solveService = solveService;
        _parameters = initialParameters;
        _showControlPolygon = showControlPolygon;
        _dragSensitivity = dragSensitivity;

        _conduit = new ExtendDisplayConduit
        {
            Parameters = _parameters,
            ShowControlPolygon = _showControlPolygon
        };

        _mouseCallback = new ExtendMouseCallback(
            _conduit,
            () => _parameters,
            () => _dragSensitivity,
            OnViewportParametersEdited,
            OnDragCompleted,
            CommitAndClose,
            () => _doc.Views.Redraw());

        var primary = _solveService.Targets[0];
        _dialog = new FreeformExtendDialog(
            _parameters,
            _showControlPolygon,
            _dragSensitivity,
            _solveService.CharacteristicSideLength,
            primary.StartSideArcLength,
            primary.EndSideArcLength,
            _solveService.IsMultiTarget,
            _solveService.AllowOuterCornerHandles);

        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.ChainSelectToggled += OnChainSelectToggled;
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
        // Extend is an In-Place tool with no history; ignore unrelated parent notifications.
    }

    /// <summary>
    /// Starts a new singleton interactive Extend session, cancelling any previously active modeless tool session.
    /// Takes ownership of <paramref name="solveService"/> and disposes it when the session closes.
    /// </summary>
    public static void Start(
        RhinoDoc doc,
        ExtendSolveService solveService,
        ExtendParameters initialParameters,
        bool showControlPolygon,
        double dragSensitivity)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(solveService);
        ArgumentNullException.ThrowIfNull(initialParameters);

        ActiveSessionManager.CancelActiveSession();

        var session = new ExtendEditSession(doc, solveService, initialParameters, showControlPolygon, dragSensitivity);
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
    }

    private void Begin()
    {
        SyncHiddenOriginalIds();
        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;

        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;
        _deleteWatcher.Start();

        _undoStack.Reset(_parameters);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
        _dialog.Show();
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

    private void SyncHiddenOriginalIds(bool alsoHideLivePreviews = false)
    {
        _conduit.HiddenOriginalObjectIds.Clear();
        for (int i = 0; i < _solveService.Targets.Count; i++)
            _conduit.HiddenOriginalObjectIds.Add(_solveService.Targets[i].ObjectId);

        if (alsoHideLivePreviews)
        {
            foreach (var helper in _previewHelpers.Values)
            {
                if (helper.LivePreviewId != Guid.Empty)
                    _conduit.HiddenOriginalObjectIds.Add(helper.LivePreviewId);
            }
        }
    }

    private bool HasAnyActiveVisualAnalysisMode()
    {
        foreach (var helper in _previewHelpers.Values)
        {
            if (helper.LivePreviewId != Guid.Empty &&
                LivePreviewObjectHelper.CaptureActiveAnalysisModes(_doc, helper.LivePreviewId).Count > 0)
            {
                return true;
            }
        }

        for (int i = 0; i < _solveService.Targets.Count; i++)
        {
            if (LivePreviewObjectHelper.CaptureActiveAnalysisModes(_doc, _solveService.Targets[i].ObjectId).Count > 0)
                return true;
        }

        return false;
    }

    private void RemoveStalePreviewHelpers()
    {
        var activeIds = new HashSet<Guid>();
        for (int i = 0; i < _solveService.Targets.Count; i++)
            activeIds.Add(_solveService.Targets[i].ObjectId);

        var staleIds = new List<Guid>();
        foreach (var kvp in _previewHelpers)
        {
            if (!activeIds.Contains(kvp.Key))
                staleIds.Add(kvp.Key);
        }

        foreach (Guid id in staleIds)
        {
            if (_previewHelpers.TryGetValue(id, out var helper))
            {
                if (!_documentClosing)
                {
                    try { helper.Remove(_doc); }
                    catch { /* Ignore if document is tearing down. */ }
                }
                else
                {
                    helper.ClearTrackedId();
                }
                _previewHelpers.Remove(id);
            }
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

    private bool IsRelevantWatchedObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        for (int i = 0; i < _solveService.Targets.Count; i++)
        {
            if (_solveService.Targets[i].ObjectId == objectId)
                return true;
        }

        foreach (var helper in _previewHelpers.Values)
        {
            if (helper.LivePreviewId == objectId)
                return true;
        }

        return false;
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || IsAnyPreviewMutating())
            return;

        foreach (var kvp in _previewHelpers)
        {
            if (kvp.Value.LivePreviewId != Guid.Empty && _doc.Objects.FindId(kvp.Value.LivePreviewId) is null)
            {
                kvp.Value.ClearTrackedId();
                RhinoApp.WriteLine("FreeformExtend: Active preview object was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }

        for (int i = 0; i < _solveService.Targets.Count; i++)
        {
            if (_doc.Objects.FindId(_solveService.Targets[i].ObjectId) is null)
            {
                RhinoApp.WriteLine("FreeformExtend: Target surface was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDialogParametersChanged(ExtendParameters updated, bool isDragging)
    {
        if (_closed || _isCommitting)
            return;

        _parameters = updated;
        _conduit.Parameters = _parameters;

        if (isDragging)
        {
            ApplyThrottledDragUpdate(fromViewport: false);
        }
        else
        {
            _isInInteractiveDrag = false;
            _pendingReleaseRecompute = false;
            SyncHiddenOriginalIds(alsoHideLivePreviews: false);
            _undoStack.Push(_parameters);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
        }
    }

    private void OnViewportParametersEdited(ExtendParameters updated, bool isDragging)
    {
        if (_closed || _isCommitting)
            return;

        _parameters = updated;
        _conduit.Parameters = _parameters;

        if (isDragging)
        {
            // Throttle both recomputation and lightweight WPF numeric sync to avoid choking the UI thread.
            ApplyThrottledDragUpdate(fromViewport: true);
        }
        else
        {
            SyncDialogState();
            _doc.Views.Redraw();
        }
    }

    private void OnChainSelectToggled(bool chainSelect)
    {
        if (_closed || _isCommitting)
            return;

        if (!_solveService.SetChainSelect(_doc, chainSelect, out string err))
        {
            RhinoApp.WriteLine($"FreeformExtend: {err}");
            SyncDialogState();
            return;
        }

        RemoveStalePreviewHelpers();
        SyncHiddenOriginalIds();

        _parameters = _parameters with
        {
            ChainSelect = chainSelect,
            ActiveHandle = _solveService.AllowOuterCornerHandles ? _parameters.ActiveHandle : ExtendActiveHandle.Middle
        };
        _conduit.Parameters = _parameters;
        SyncDialogState();

        _undoStack.Push(_parameters);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnDisplayOptionsChanged(bool showControlPolygon, double dragSensitivity)
    {
        if (_closed || _isCommitting)
            return;

        _showControlPolygon = showControlPolygon;
        _dragSensitivity = System.Math.Clamp(dragSensitivity, 0.0, 100.0);
        _conduit.ShowControlPolygon = _showControlPolygon;
        _doc.Views.Redraw();
    }

    private void ApplyThrottledDragUpdate(bool fromViewport)
    {
        bool needsLiveAnalysis = HasAnyActiveVisualAnalysisMode();
        long throttleMs = needsLiveAnalysis ? AnalysisDragThrottleMs : FastDragThrottleMs;
        if (_dragThrottle.ElapsedMilliseconds < throttleMs)
        {
            _pendingReleaseRecompute = true;
            return;
        }

        _dragThrottle.Restart();
        _isInInteractiveDrag = true;
        _pendingReleaseRecompute = !needsLiveAnalysis;

        if (fromViewport)
            _dialog.SyncDragValuesOnly(_parameters);

        // When no Zebra/EMap/Curvature analysis mode is active, hide the stale live preview Brep
        // during drag and render the 60fps Conduit shaded mesh instead (zero doc.Objects.Replace overhead).
        SyncHiddenOriginalIds(alsoHideLivePreviews: !needsLiveAnalysis);
        Recompute(syncLiveDocument: needsLiveAnalysis);
    }

    private void OnDragCompleted()
    {
        if (_closed || _isCommitting)
            return;

        bool wasDragging = _isInInteractiveDrag;
        _isInInteractiveDrag = false;
        SyncHiddenOriginalIds(alsoHideLivePreviews: false);
        SyncDialogState();

        _undoStack.Push(_parameters);
        UpdateUndoRedoButtons();

        if (_pendingReleaseRecompute || wasDragging)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true);
        }
        else
        {
            _doc.Views.Redraw();
        }
    }

    private void OnSessionUndoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryUndo(out var prev))
            return;

        ApplyHistoryParameters(prev);
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryRedo(out var next))
            return;

        ApplyHistoryParameters(next);
    }

    private void ApplyHistoryParameters(ExtendParameters target)
    {
        _pendingReleaseRecompute = false;
        if (target.ChainSelect != _parameters.ChainSelect)
        {
            _solveService.SetChainSelect(_doc, target.ChainSelect, out _);
            RemoveStalePreviewHelpers();
            SyncHiddenOriginalIds();
        }

        _parameters = target;
        _conduit.Parameters = _parameters;
        SyncDialogState();
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        _parameters = _parameters with
        {
            StartDistance = 0.0,
            EndDistance = 0.0,
            StartPercentage = 0.0,
            EndPercentage = 0.0,
            ActiveHandle = ExtendActiveHandle.Middle
        };
        _conduit.Parameters = _parameters;
        SyncDialogState();
        _undoStack.Push(_parameters);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void SyncDialogState()
    {
        if (_solveService.Targets.Count == 0)
            return;

        var primary = _solveService.Targets[0];
        _dialog.SyncState(
            _parameters,
            _showControlPolygon,
            _dragSensitivity,
            _solveService.CharacteristicSideLength,
            primary.StartSideArcLength,
            primary.EndSideArcLength,
            _solveService.IsMultiTarget,
            _solveService.AllowOuterCornerHandles);
    }

    private void UpdateUndoRedoButtons()
    {
        _dialog.UpdateUndoRedoState(_undoStack.CanUndo, _undoStack.CanRedo);
    }

    private void Recompute(bool syncLiveDocument)
    {
        _currentOutput?.Dispose();
        _currentOutput = null;

        bool solved = _solveService.TrySolve(
            _parameters,
            _doc.ModelAbsoluteTolerance,
            out var output,
            buildPreviewBrep: syncLiveDocument) && output is not null;
        if (solved && output is not null && output.Success)
        {
            _currentOutput = output;
            bool allSynced = true;

            if (syncLiveDocument)
            {
                for (int i = 0; i < output.Targets.Count; i++)
                {
                    var item = output.Targets[i];
                    if (item.PreviewBrep is null)
                    {
                        allSynced = false;
                        continue;
                    }

                    Guid targetId = item.Target.ObjectId;
                    if (!_previewHelpers.TryGetValue(targetId, out var helper))
                    {
                        helper = new LivePreviewObjectHelper();
                        _previewHelpers[targetId] = helper;
                    }

                    if (!helper.SyncBrep(_doc, item.PreviewBrep, originalObjectId: targetId))
                        allSynced = false;
                }
            }

            _conduit.HasLiveDocumentObjects = syncLiveDocument && allSynced && output.Targets.Count > 0;
            _conduit.Parameters = _parameters;
            _conduit.Output = output;
            _dialog.UpdateDiagnostics(output, _parameters);
        }
        else
        {
            string err = output?.ErrorMessage ?? "Extend solver failed.";
            output?.Dispose();
            _conduit.Output = null;
            _conduit.HasLiveDocumentObjects = false;
            _dialog.UpdateDiagnostics(
                new ExtendSolveOutput { Success = false, ErrorMessage = err },
                _parameters);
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

        if (_currentOutput is null || !_currentOutput.Success || _currentOutput.Targets.Count == 0)
        {
            RhinoApp.WriteLine("FreeformExtend: Cannot commit because extension failed to solve.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        // Capture visual analysis modes from live preview objects and remove temporary previews BEFORE BeginUndoRecord.
        var preservedModesByTarget = new Dictionary<Guid, List<VisualAnalysisMode>>();
        foreach (var kvp in _previewHelpers)
        {
            preservedModesByTarget[kvp.Key] = kvp.Value.CaptureModesAndRemove(_doc);
        }
        _previewHelpers.Clear();

        List<(Guid ObjectId, Brep Brep)>? commitBreps = null;
        try
        {
            commitBreps = _solveService.BuildCommitBreps(_currentOutput);
            if (commitBreps.Count == 0)
            {
                _isCommitting = false;
                RhinoApp.WriteLine("FreeformExtend: Failed to build output surface geometry.");
                CancelAndClose();
                return;
            }

            uint undoSerial = _doc.BeginUndoRecord("FreeformExtend");
            int committedCount = 0;
            try
            {
                foreach (var (targetId, brep) in commitBreps)
                {
                    var targetObj = _doc.Objects.FindId(targetId);
                    if (targetObj is null || targetObj.IsDeleted)
                        continue;

                    bool gripsWereOn = targetObj.GripsOn;
                    var origModes = LivePreviewObjectHelper.CaptureActiveAnalysisModes(_doc, targetId);
                    using var attrs = targetObj.Attributes.Duplicate();
                    attrs.Visible = true;

                    using var targetRef = new ObjRef(_doc, targetId);
                    if (_doc.Objects.Replace(targetRef, brep))
                    {
                        var replaced = _doc.Objects.FindId(targetId);
                        if (replaced is not null)
                        {
                            _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);

                            if (preservedModesByTarget.TryGetValue(targetId, out var previewModes) && previewModes.Count > 0)
                                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, targetId, previewModes);
                            else if (origModes.Count > 0)
                                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, targetId, origModes);

                            if (gripsWereOn)
                                replaced.GripsOn = true;
                        }

                        committedCount++;
                    }
                }
            }
            finally
            {
                _doc.EndUndoRecord(undoSerial);
            }

            WriteCommitSummary(committedCount);
        }
        finally
        {
            if (commitBreps is not null)
            {
                foreach (var entry in commitBreps)
                    entry.Brep.Dispose();
            }
        }

        FreeformBlendPlugin.Instance?.SaveExtendPreferences(
            _parameters.Measurement,
            _parameters.ChainSelect,
            _parameters.InterContinuityCheck,
            _showControlPolygon,
            _dragSensitivity);

        Cleanup();
        _dialog.Close();
    }

    private void WriteCommitSummary(int committedCount)
    {
        if (_currentOutput is null || _currentOutput.Targets.Count == 0)
            return;

        var primary = _currentOutput.Targets[0].CoreResult;
        string deltaText = _parameters.Measurement == ExtendMeasurementMode.Percentage
            ? $"P0={primary.AppliedStartPercentage:+0.00;-0.00;0.00}%, P1={primary.AppliedEndPercentage:+0.00;-0.00;0.00}%"
            : $"L0={primary.AppliedStartDistance:+0.000;-0.000;0.000}, L1={primary.AppliedEndDistance:+0.000;-0.000;0.000}";

        RhinoApp.WriteLine($"FreeformExtend [Along Edge, In-Place]: Updated {committedCount} surface(s) ({deltaText}).");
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
        _conduit.HasLiveDocumentObjects = false;
        _conduit.HiddenOriginalObjectIds.Clear();
        _conduit.Dispose();

        if (!_documentClosing)
        {
            foreach (var helper in _previewHelpers.Values)
            {
                try { helper.Remove(_doc); }
                catch { /* Document may already be tearing down. */ }
            }
        }
        else
        {
            foreach (var helper in _previewHelpers.Values)
                helper.ClearTrackedId();
        }
        _previewHelpers.Clear();

        _currentOutput?.Dispose();
        _currentOutput = null;

        _solveService.Dispose();
        ActiveSessionManager.Unregister(this);

        if (!_documentClosing)
        {
            try { _doc.Views.Redraw(); }
            catch { /* Document views may no longer be available during shutdown. */ }
        }
    }

    public void Dispose() => Cleanup();
}
