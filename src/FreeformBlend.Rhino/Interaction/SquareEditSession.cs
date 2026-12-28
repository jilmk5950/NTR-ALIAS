using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Square;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Alias-style 4-sided Square session
/// (both initial creation and <c>FreeformSquareEdit</c> Query Edit):
/// - Hides the edited Square surface via <see cref="SquareDisplayConduit.HiddenOriginalObjectId"/>
/// - Maintains a live preview Brep via <see cref="LivePreviewObjectHelper"/> so Zebra/EMap work live
/// - Hosts <see cref="FreeformSquareDialog"/>, <see cref="SquareDisplayConduit"/>, and <see cref="SquareMouseCallback"/>
/// - Provides 64-step in-session Undo/Redo (<see cref="SessionUndoStack{T}"/>), live parent-change refresh,
///   safe Enter/Space/Esc/right-click handling, and single-UndoRecord commit with native HistoryRecord.
/// </summary>
public sealed class SquareEditSession : IInteractiveToolSession, IDisposable
{
    private const long DragThrottleMs = 24;

    private sealed class SquareDefinitionUndoComparer : IEqualityComparer<SquareDefinition>
    {
        public static readonly SquareDefinitionUndoComparer Instance = new();

        public bool Equals(SquareDefinition? x, SquareDefinition? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x is null || y is null) return false;
            return x.Parameters == y.Parameters;
        }

        public int GetHashCode(SquareDefinition obj) => obj.Parameters.GetHashCode();
    }

    private readonly RhinoDoc _doc;
    private readonly Guid _existingSquareId;
    private readonly SquareDefinition _initialDefinition;
    private readonly SquareDisplayConduit _conduit;
    private readonly SquareMouseCallback _mouseCallback;
    private readonly FreeformSquareDialog _dialog;
    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<SquareDefinition> _undoStack =
        new(64, SquareDefinitionUndoComparer.Instance, static d => d.Clone());
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private SquareDefinition _definition;
    private SquareSolveOutput? _currentOutput;
    private bool[] _edgeHasSurface = new bool[4];
    private bool _isCommitting;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private SquareEditSession(
        RhinoDoc doc,
        SquareDefinition initialDefinition,
        Guid existingSquareId,
        FreeformSquareDialog? existingDialog = null)
    {
        _doc = doc;
        _existingSquareId = existingSquareId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();

        for (int i = 0; i < 4; i++)
            _edgeHasSurface[i] = _definition.EdgeHasSupportSurface(i);

        _conduit = new SquareDisplayConduit
        {
            Definition = _definition,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance,
            HiddenOriginalObjectId = existingSquareId
        };

        _mouseCallback = new SquareMouseCallback(
            _conduit,
            () => _definition.Clone(),
            OnViewportPillEdited,
            CommitAndClose,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.UpdateEdgeCapabilities(_edgeHasSurface);
            _dialog.SyncFromDefinition(_definition);
        }
        else
        {
            _dialog = new FreeformSquareDialog(_definition, _edgeHasSurface, isEditMode: existingSquareId != Guid.Empty);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.CommitRequested += CommitAndClose;
        _dialog.Closed += (_, _) => Cleanup();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting || _previewHelper.IsMutating,
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && _previewHelper.IsMutating;
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting ? _existingSquareId : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        if (_closed || _isCommitting || _doc.RuntimeSerialNumber != docSerial)
            return;

        if (_definition.ReferencesAny(changedIds))
            Recompute(syncLiveDocument: true);
    }

    /// <summary>
    /// Starts a new singleton interactive Square session (cancelling any previously active modeless session).
    /// </summary>
    public static void Start(
        RhinoDoc doc,
        SquareDefinition initialDefinition,
        Guid existingSquareId = default,
        FreeformSquareDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);

        ActiveSessionManager.CancelActiveSession();

        var session = new SquareEditSession(doc, initialDefinition, existingSquareId, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        SquareHistoryHandler.ActiveEditedSquareId = existingSquareId;
        session.Begin();
    }

    private void Begin()
    {
        BlendHistoryManager.Start();

        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;

        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;
        _deleteWatcher.Start();

        _undoStack.Reset(_definition);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
        if (!_dialog.Visible)
            _dialog.Show();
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

        return (_previewHelper.LivePreviewId != Guid.Empty && objectId == _previewHelper.LivePreviewId)
            || (_existingSquareId != Guid.Empty && objectId == _existingSquareId)
            || _definition.ReferencesObject(objectId);
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _previewHelper.IsMutating)
            return;

        if (_previewHelper.LivePreviewId != Guid.Empty && _doc.Objects.FindId(_previewHelper.LivePreviewId) is null)
        {
            _previewHelper.ClearTrackedId();
            RhinoApp.WriteLine("FreeformSquare: Active preview was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingSquareId != Guid.Empty && _doc.Objects.FindId(_existingSquareId) is null)
        {
            RhinoApp.WriteLine("FreeformSquare: Original Square surface was deleted; session closed.");
            CancelAndClose();
            return;
        }

        foreach (Guid parentId in _definition.GetDistinctParentIds())
        {
            if (_doc.Objects.FindId(parentId) is null)
            {
                RhinoApp.WriteLine("FreeformSquare: Referenced parent boundary was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDialogParametersChanged(SquareDefinition updated)
    {
        bool geometryChanged = HasGeometryParameterChange(_definition.Parameters, updated.Parameters);
        bool combOrVisualChanged =
            _definition.Parameters.ContinuityCheck != updated.Parameters.ContinuityCheck ||
            _definition.ShowControlPolygon != updated.ShowControlPolygon ||
            _definition.ShowContinuityLabels != updated.ShowContinuityLabels ||
            _definition.ShowDeviationComb != updated.ShowDeviationComb ||
            System.Math.Abs(_definition.CombScale - updated.CombScale) > 1e-9 ||
            _definition.G2Metric != updated.G2Metric;

        _definition = updated;
        _conduit.Definition = _definition;

        if (geometryChanged)
        {
            _undoStack.Push(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

        if (combOrVisualChanged)
        {
            _conduit.InvalidateCombCache();
            _dialog.UpdateDiagnostics(
                _currentOutput?.SolveResult,
                null,
                _edgeHasSurface,
                _doc.ModelAbsoluteTolerance);
            _doc.Views.Redraw();
        }
    }

    private void OnDialogSliderDragging(SquareDefinition updated)
    {
        bool geometryChanged = HasGeometryParameterChange(_definition.Parameters, updated.Parameters);
        _definition = updated;
        _conduit.Definition = _definition;

        if (!geometryChanged)
        {
            _doc.Views.Redraw();
            return;
        }

        ApplyThrottledDragUpdate();
    }

    private void OnViewportPillEdited(SquareDefinition updated)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _edgeHasSurface);
        _undoStack.Push(_definition);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void ApplyThrottledDragUpdate()
    {
        switch (_definition.DragUpdate)
        {
            case DragUpdateMode.OnRelease:
                _pendingReleaseRecompute = true;
                _doc.Views.Redraw();
                break;

            case DragUpdateMode.WireframeOnDrag:
                _pendingReleaseRecompute = true;
                if (_dragThrottle.ElapsedMilliseconds < DragThrottleMs)
                    return;
                _dragThrottle.Restart();
                _conduit.IsDraggingWireframe = true;
                Recompute(syncLiveDocument: false);
                break;

            default: // Live
                if (_dragThrottle.ElapsedMilliseconds < DragThrottleMs)
                {
                    _pendingReleaseRecompute = true;
                    return;
                }
                _dragThrottle.Restart();
                _conduit.IsDraggingWireframe = false;
                _pendingReleaseRecompute = false;
                Recompute(syncLiveDocument: true);
                break;
        }
    }

    private void OnDragCompleted()
    {
        _conduit.IsDraggingWireframe = false;
        _undoStack.Push(_definition);
        UpdateUndoRedoButtons();

        if (_pendingReleaseRecompute)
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

        ApplyHistoryDefinition(prev);
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryRedo(out var next))
            return;

        ApplyHistoryDefinition(next);
    }

    private void ApplyHistoryDefinition(SquareDefinition target)
    {
        _pendingReleaseRecompute = false;
        _conduit.IsDraggingWireframe = false;
        _definition.Parameters = target.Parameters;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _edgeHasSurface);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        FreeformBlendPlugin.Instance?.ResetSquareUserPreferences();

        var p = new SquareParameters
        {
            Edge1 = new SquareEdgeSettings { Continuity = _edgeHasSurface[0] ? SquareEdgeContinuity.G2 : SquareEdgeContinuity.G0 },
            Edge2 = new SquareEdgeSettings { Continuity = _edgeHasSurface[1] ? SquareEdgeContinuity.G2 : SquareEdgeContinuity.G0 },
            Edge3 = new SquareEdgeSettings { Continuity = _edgeHasSurface[2] ? SquareEdgeContinuity.G2 : SquareEdgeContinuity.G0 },
            Edge4 = new SquareEdgeSettings { Continuity = _edgeHasSurface[3] ? SquareEdgeContinuity.G2 : SquareEdgeContinuity.G0 },
            BlendType = SquareBlendType.Linear,
            Blend13 = 0.50,
            Blend24 = 0.50,
            Influence13 = 1.0,
            Influence24 = 1.0,
            ExplicitControl = false,
            UDegree = _initialDefinition.Parameters.UDegree,
            USpans = _initialDefinition.Parameters.USpans,
            VDegree = _initialDefinition.Parameters.VDegree,
            VSpans = _initialDefinition.Parameters.VSpans,
            MaxNewSpans = 10,
            InsertAtMidpoint = true,
            FairingWeight = 0.0,
            ContinuityCheck = AlignContinuityCheckType.ToolDefined
        };

        _definition.Parameters = p;
        _definition.ShowControlPolygon = true;
        _definition.ShowContinuityLabels = true;
        _definition.ShowDeviationComb = true;
        _definition.CombScale = 0.0;
        _definition.G2Metric = G2MetricMode.AliasNormalized;
        _definition.AutoUpdateHistory = true;

        _conduit.Definition = _definition;
        _conduit.InvalidateCombCache();
        _dialog.SyncFromDefinition(_definition, _edgeHasSurface);
        _undoStack.Push(_definition);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void UpdateUndoRedoButtons()
    {
        _dialog.UpdateUndoRedoState(_undoStack.CanUndo, _undoStack.CanRedo);
    }

    private void Recompute(bool syncLiveDocument)
    {
        _currentOutput?.Dispose();
        _currentOutput = null;

        bool solved = SquareSolveService.TrySolve(_doc, _definition, out var output, out string? error)
            && output is not null
            && output.SolveResult.Success;

        if (solved && output is not null)
        {
            _currentOutput = output;
            for (int i = 0; i < 4; i++)
                _edgeHasSurface[i] = output.EdgeHasSurface[i];

            if (syncLiveDocument)
            {
                bool liveSynced = _previewHelper.SyncBrep(
                    _doc,
                    output.Brep,
                    originalObjectId: _existingSquareId,
                    inheritParentIds: _definition.GetDistinctParentIds());
                _conduit.HasLiveDocumentObject = liveSynced;
            }

            _conduit.Definition = _definition;
            _conduit.Output = output;
            _conduit.InvalidateCombCache();
            _dialog.UpdateDiagnostics(output.SolveResult, null, _edgeHasSurface, _doc.ModelAbsoluteTolerance);
        }
        else
        {
            output?.Dispose();
            _conduit.Output = null;
            _conduit.InvalidateCombCache();
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObject = false;
            }
            _dialog.UpdateDiagnostics(null, error ?? "Square solver failed to evaluate.", _edgeHasSurface, _doc.ModelAbsoluteTolerance);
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

        if (_currentOutput is null || !_currentOutput.SolveResult.Success || _currentOutput.Brep is null)
        {
            RhinoApp.WriteLine("FreeformSquare: Cannot commit because the Square surface failed to solve.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);

        bool isEditMode = _existingSquareId != Guid.Empty;
        string undoLabel = isEditMode ? "FreeformSquareEdit" : "FreeformSquare";
        uint undoSerial = _doc.BeginUndoRecord(undoLabel);

        try
        {
            using var commitBrep = _currentOutput.Brep.DuplicateBrep();
            using var nativeHistory = _definition.AutoUpdateHistory
                ? SquareHistoryHandler.BuildSquareHistoryRecord(_doc, _definition)
                : null;
            _definition.UsesNativeHistory = nativeHistory is not null;

            Guid committedId = Guid.Empty;

            if (isEditMode)
            {
                var targetObj = _doc.Objects.FindId(_existingSquareId);
                if (targetObj is not null)
                {
                    _definition.OwnerObjectId = _existingSquareId;
                    using var attrs = targetObj.Attributes.Duplicate();
                    attrs.Visible = true;
                    _definition.WriteToAttributes(attrs);

                    bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                        targetObj,
                        keepNativeHistory: nativeHistory is not null);

                    using var targetRef = new ObjRef(_doc, _existingSquareId);
                    if (_doc.Objects.Replace(targetRef, commitBrep))
                    {
                        var replaced = _doc.Objects.FindId(_existingSquareId);
                        if (replaced is not null)
                        {
                            _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                            BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, nativeHistory);
                        }
                        committedId = _existingSquareId;
                    }
                    else
                    {
                        BlendHistoryManager.RevertPreparedReplace(targetObj, preparedCopy);
                    }
                }
            }
            else
            {
                using var attrs = _doc.CreateDefaultAttributes();
                attrs.Visible = true;
                _definition.WriteToAttributes(attrs);

                committedId = nativeHistory is not null
                    ? _doc.Objects.AddBrep(commitBrep, attrs, nativeHistory, reference: false)
                    : _doc.Objects.AddBrep(commitBrep, attrs);

                if (committedId != Guid.Empty)
                {
                    _definition.OwnerObjectId = committedId;
                    var addedObj = _doc.Objects.FindId(committedId);
                    if (addedObj is not null)
                    {
                        using var updatedAttrs = addedObj.Attributes.Duplicate();
                        _definition.WriteToAttributes(updatedAttrs);
                        _doc.Objects.ModifyAttributes(addedObj, updatedAttrs, quiet: true);
                        if (nativeHistory is not null && !addedObj.HasHistoryRecord())
                            addedObj.SetHistory(nativeHistory);
                    }
                }
            }

            if (committedId != Guid.Empty && preservedModes.Count > 0)
                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, committedId, preservedModes);

            WriteCommitSummary();
        }
        finally
        {
            _doc.EndUndoRecord(undoSerial);
        }

        if (isEditMode)
            FreeformBlendPlugin.Instance?.SaveSquareControlOptionsPreferences(_definition);
        else
            FreeformBlendPlugin.Instance?.SaveSquareUserPreferences(_definition, markToolOptionsSaved: true, _edgeHasSurface);

        Cleanup();
        _dialog.Close();
    }

    private void WriteCommitSummary()
    {
        if (_currentOutput?.SolveResult is not { Success: true, Surface: { } srf } res)
            return;

        double maxG0 = 0.0;
        double maxG1 = 0.0;
        double maxG2Alias = 0.0;
        double maxG2Rel = 0.0;

        for (int i = 0; i < 4; i++)
        {
            var eff = SquareParameters.ResolveEffectiveContinuity(_definition.Parameters.GetEdge(i).Continuity, _edgeHasSurface[i]);
            if (eff == SquareEdgeContinuity.Free)
                continue;

            var m = res.GetEdgeMetrics(i);
            maxG0 = System.Math.Max(maxG0, m.MaxPositionError);
            if (eff >= SquareEdgeContinuity.G1 && _edgeHasSurface[i])
                maxG1 = System.Math.Max(maxG1, m.MaxTangentAngleDeg);
            if (eff >= SquareEdgeContinuity.G2 && _edgeHasSurface[i])
            {
                maxG2Alias = System.Math.Max(maxG2Alias, m.MaxCurvatureAliasError);
                maxG2Rel = System.Math.Max(maxG2Rel, m.MaxCurvatureRelativeError);
            }
        }

        string g2Text = _definition.G2Metric == G2MetricMode.RelativePercent
            ? $"{maxG2Rel * 100.0:F2}%"
            : $"{maxG2Alias:F3}";
        string modeTag = _definition.Parameters.ExplicitControl ? "Explicit" : "Auto";

        RhinoApp.WriteLine(
            $"FreeformSquare [{modeTag}] U(deg={srf.UDegree},sp={srf.USpans}) V(deg={srf.VDegree},sp={srf.VSpans}) | " +
            $"G0={maxG0:F4}, G1={maxG1:F3}°, G2={g2Text}");

        foreach (string w in res.Warnings)
            RhinoApp.WriteLine($"FreeformSquare Warning: {w}");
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
        _conduit.IsDraggingWireframe = false;
        _conduit.HiddenOriginalObjectId = Guid.Empty;
        _conduit.Dispose();

        if (!_documentClosing)
        {
            try { _previewHelper.Remove(_doc); }
            catch { /* Document may already be tearing down. */ }
        }
        else
        {
            _previewHelper.ClearTrackedId();
        }

        _currentOutput?.Dispose();
        _currentOutput = null;

        if (SquareHistoryHandler.ActiveEditedSquareId == _existingSquareId)
            SquareHistoryHandler.ActiveEditedSquareId = Guid.Empty;
        ActiveSessionManager.Unregister(this);

        if (!_documentClosing)
        {
            try { _doc.Views.Redraw(); }
            catch { /* Document views may no longer be available during shutdown. */ }
        }
    }

    private static bool HasGeometryParameterChange(SquareParameters a, SquareParameters b) =>
        a.Edge1 != b.Edge1 ||
        a.Edge2 != b.Edge2 ||
        a.Edge3 != b.Edge3 ||
        a.Edge4 != b.Edge4 ||
        a.BlendType != b.BlendType ||
        System.Math.Abs(a.Blend13 - b.Blend13) > 1e-9 ||
        System.Math.Abs(a.Blend24 - b.Blend24) > 1e-9 ||
        System.Math.Abs(a.Influence13 - b.Influence13) > 1e-9 ||
        System.Math.Abs(a.Influence24 - b.Influence24) > 1e-9 ||
        a.ExplicitControl != b.ExplicitControl ||
        a.UDegree != b.UDegree ||
        a.USpans != b.USpans ||
        a.VDegree != b.VDegree ||
        a.VSpans != b.VSpans ||
        a.MaxNewSpans != b.MaxNewSpans ||
        a.InsertAtMidpoint != b.InsertAtMidpoint ||
        System.Math.Abs(a.FairingWeight - b.FairingWeight) > 1e-9;

    public void Dispose() => Cleanup();
}
