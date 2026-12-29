using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Rail;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Alias-style Rail session
/// (both initial creation and <c>FreeformRailEdit</c> Query Edit):
/// - Hides the edited Rail surface via <see cref="RailDisplayConduit.HiddenOriginalObjectId"/>
/// - Maintains a live preview Brep via <see cref="LivePreviewObjectHelper"/> preserving Zebra/EMap
/// - Hosts <see cref="FreeformRailDialog"/>, <see cref="RailDisplayConduit"/>, and <see cref="RailMouseCallback"/>
/// - Provides 64-step in-session Undo/Redo, live parent-change refresh, safe Enter/Space/Esc/right-click handling,
///   and single-UndoRecord commit with native HistoryRecord.
/// </summary>
public sealed class RailEditSession : IInteractiveToolSession, IDisposable
{
    private const long DragThrottleMs = 24;

    private sealed class RailDefinitionUndoComparer : IEqualityComparer<RailDefinition>
    {
        public static readonly RailDefinitionUndoComparer Instance = new();

        public bool Equals(RailDefinition? x, RailDefinition? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x is null || y is null) return false;
            return x.Parameters == y.Parameters;
        }

        public int GetHashCode(RailDefinition obj) => obj.Parameters.GetHashCode();
    }

    private readonly RhinoDoc _doc;
    private readonly Guid _existingRailId;
    private readonly RailDefinition _initialDefinition;
    private readonly RailDisplayConduit _conduit;
    private readonly RailMouseCallback _mouseCallback;
    private readonly FreeformRailDialog _dialog;
    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<RailDefinition> _undoStack =
        new(64, RailDefinitionUndoComparer.Instance, static d => d.Clone());
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private RailDefinition _definition;
    private RailSolveOutput? _currentOutput;
    private RailSampledInputCache? _sampleCache;
    private bool[] _boundaryActive = new bool[4];
    private bool[] _boundaryHasSurface = new bool[4];
    private bool _isCommitting;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private RailEditSession(
        RhinoDoc doc,
        RailDefinition initialDefinition,
        Guid existingRailId,
        FreeformRailDialog? existingDialog = null)
    {
        _doc = doc;
        _existingRailId = existingRailId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();

        for (int i = 0; i < 4; i++)
        {
            _boundaryActive[i] = _definition.Parameters.IsBoundaryActive(i);
            _boundaryHasSurface[i] = _definition.BoundaryHasSupportSurface(i);
        }

        _conduit = new RailDisplayConduit
        {
            Definition = _definition,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance,
            HiddenOriginalObjectId = existingRailId
        };

        _mouseCallback = new RailMouseCallback(
            _doc,
            _conduit,
            () => _definition.Clone(),
            OnViewportEdited,
            OnDragCompleted,
            CommitAndClose,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.UpdateBoundaryCapabilities(_boundaryHasSurface);
            _dialog.SyncFromDefinition(_definition);
        }
        else
        {
            _dialog = new FreeformRailDialog(_definition, _boundaryHasSurface, isEditMode: existingRailId != Guid.Empty);
            _dialog.SetPreSelectionMode(false);
        }

        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.CommitRequested += CommitAndClose;
        // Mandatory: closing window via title-bar X must remove temporary live preview cleanly.
        _dialog.Closed += (_, _) => CancelAndClose();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting || _previewHelper.IsMutating,
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && _previewHelper.IsMutating;
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting ? _existingRailId : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        if (_closed || _isCommitting || _doc.RuntimeSerialNumber != docSerial)
            return;

        if (_definition.ReferencesAny(changedIds))
        {
            _sampleCache?.Dispose();
            _sampleCache = null;
            Recompute(syncLiveDocument: true);
        }
    }

    public static void Start(
        RhinoDoc doc,
        RailDefinition initialDefinition,
        Guid existingRailId = default,
        FreeformRailDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);

        ActiveSessionManager.CancelActiveSession();

        var session = new RailEditSession(doc, initialDefinition, existingRailId, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        RailHistoryHandler.ActiveEditedRailId = existingRailId;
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
            || (_existingRailId != Guid.Empty && objectId == _existingRailId)
            || _definition.ReferencesObject(objectId);
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _previewHelper.IsMutating)
            return;

        if (_previewHelper.LivePreviewId != Guid.Empty && _doc.Objects.FindId(_previewHelper.LivePreviewId) is null)
        {
            _previewHelper.ClearTrackedId();
            RhinoApp.WriteLine("FreeformRail: Active preview was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingRailId != Guid.Empty && _doc.Objects.FindId(_existingRailId) is null)
        {
            RhinoApp.WriteLine("FreeformRail: Original Rail surface was deleted; session closed.");
            CancelAndClose();
            return;
        }

        foreach (Guid parentId in _definition.GetDistinctParentIds())
        {
            if (_doc.Objects.FindId(parentId) is null)
            {
                RhinoApp.WriteLine("FreeformRail: Referenced parent boundary was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDialogParametersChanged(RailDefinition updated)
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
                _boundaryActive,
                _boundaryHasSurface,
                _doc.ModelAbsoluteTolerance,
                _currentOutput?.ResolvedTopology.CornerWarnings.Length ?? 0);
            _doc.Views.Redraw();
        }
    }

    private void OnDialogSliderDragging(RailDefinition updated)
    {
        bool geometryChanged = HasGeometryParameterChange(_definition.Parameters, updated.Parameters);
        _definition = updated;
        _conduit.Definition = _definition;

        if (!geometryChanged)
            return;

        if (_definition.DragUpdate == DragUpdateMode.OnRelease)
        {
            _pendingReleaseRecompute = true;
            return;
        }

        if (_dragThrottle.ElapsedMilliseconds < DragThrottleMs)
        {
            _pendingReleaseRecompute = true;
            return;
        }
        _dragThrottle.Restart();

        bool syncDoc = _definition.DragUpdate == DragUpdateMode.Live;
        _conduit.IsDraggingWireframe = !syncDoc;
        _pendingReleaseRecompute = !syncDoc;
        Recompute(syncLiveDocument: syncDoc);
    }

    private void OnDragCompleted()
    {
        if (_closed || _isCommitting)
            return;

        _conduit.IsDraggingWireframe = false;
        _undoStack.Push(_definition);
        UpdateUndoRedoButtons();

        if (_pendingReleaseRecompute)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true);
        }
    }

    private void OnViewportEdited(RailDefinition updated, bool isDragging)
    {
        if (isDragging)
        {
            _dialog.SyncDragRangesOnly(updated.Parameters);
            OnDialogSliderDragging(updated);
            return;
        }

        _definition = updated;
        _conduit.Definition = _definition;
        _undoStack.Push(_definition);
        UpdateUndoRedoButtons();
        _dialog.SyncFromDefinition(_definition);
        Recompute(syncLiveDocument: true);
    }

    private void OnSessionUndoRequested()
    {
        if (_undoStack.TryUndo(out var prev) && prev is not null)
        {
            _definition = prev;
            _conduit.Definition = _definition;
            _dialog.SyncFromDefinition(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
        }
    }

    private void OnSessionRedoRequested()
    {
        if (_undoStack.TryRedo(out var next) && next is not null)
        {
            _definition = next;
            _conduit.Definition = _definition;
            _dialog.SyncFromDefinition(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
        }
    }

    private void OnResetRequested()
    {
        // Preserve bound topology (GenCount / RailCount & picked segments) while resetting tool parameters.
        var defaults = new RailParameters
        {
            GenerationCount = _definition.Parameters.EffectiveGenerationCount,
            RailCount = _definition.Parameters.EffectiveRailCount
        };
        for (int i = 0; i < 4; i++)
        {
            var eff = RailParameters.ResolveEffectiveContinuity(
                defaults.GetBoundary(i).Continuity,
                defaults.IsBoundaryActive(i),
                _boundaryHasSurface[i]);
            defaults = defaults.WithBoundary(i, defaults.GetBoundary(i) with { Continuity = eff });
        }

        _definition.Parameters = defaults;
        _conduit.Definition = _definition;
        _undoStack.Push(_definition);
        UpdateUndoRedoButtons();
        _dialog.SyncFromDefinition(_definition);
        Recompute(syncLiveDocument: true);
    }

    private void UpdateUndoRedoButtons() =>
        _dialog.SetUndoRedoState(_undoStack.CanUndo, _undoStack.CanRedo);

    private void Recompute(bool syncLiveDocument)
    {
        if (_closed)
            return;

        _currentOutput?.Dispose();
        _currentOutput = null;

        if (RailSolveService.TrySolve(_doc, _definition, out var output, out string? error, ref _sampleCache) && output is not null)
        {
            _currentOutput = output;
            _boundaryActive = output.BoundaryActive;
            _boundaryHasSurface = output.BoundaryHasSurface;
            _conduit.Output = output;
            _conduit.InvalidateCombCache();

            if (syncLiveDocument)
            {
                bool synced = _previewHelper.SyncBrep(
                    _doc,
                    output.Brep,
                    originalObjectId: _existingRailId,
                    inheritParentIds: _definition.GetDistinctParentIds());
                _conduit.HasLiveDocumentObject = synced;
            }

            _dialog.UpdateDiagnostics(
                output.SolveResult,
                null,
                _boundaryActive,
                _boundaryHasSurface,
                _doc.ModelAbsoluteTolerance,
                output.ResolvedTopology.CornerWarnings.Length);
        }
        else
        {
            _conduit.Output = null;
            _conduit.InvalidateCombCache();
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObject = false;
            }
            _dialog.UpdateDiagnostics(
                null,
                error ?? "Rail solver failed to evaluate.",
                _boundaryActive,
                _boundaryHasSurface,
                _doc.ModelAbsoluteTolerance);
        }

        _doc.Views.Redraw();
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

        _dialog.FlushPendingEdits();

        if (_pendingReleaseRecompute)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true);
        }

        if (_currentOutput is null || !_currentOutput.SolveResult.Success || _currentOutput.Brep is null)
        {
            RhinoApp.WriteLine("FreeformRail: Cannot commit because the Rail surface failed to solve.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);

        bool isEditMode = _existingRailId != Guid.Empty;
        string undoLabel = isEditMode ? "FreeformRailEdit" : "FreeformRail";
        uint undoSerial = _doc.BeginUndoRecord(undoLabel);

        try
        {
            using var commitBrep = _currentOutput.Brep.DuplicateBrep();
            using var nativeHistory = _definition.AutoUpdateHistory
                ? RailHistoryHandler.BuildRailHistoryRecord(_doc, _definition)
                : null;
            _definition.UsesNativeHistory = nativeHistory is not null;

            Guid committedId = Guid.Empty;

            if (isEditMode)
            {
                var targetObj = _doc.Objects.FindId(_existingRailId);
                if (targetObj is not null)
                {
                    _definition.OwnerObjectId = _existingRailId;
                    using var attrs = targetObj.Attributes.Duplicate();
                    attrs.Visible = true;
                    _definition.WriteToAttributes(attrs);

                    bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                        targetObj,
                        keepNativeHistory: nativeHistory is not null);

                    using var targetRef = new ObjRef(_doc, _existingRailId);
                    if (_doc.Objects.Replace(targetRef, commitBrep))
                    {
                        var replaced = _doc.Objects.FindId(_existingRailId);
                        if (replaced is not null)
                        {
                            _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                            BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, nativeHistory);
                        }
                        committedId = _existingRailId;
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
            FreeformBlendPlugin.Instance?.SaveRailControlOptionsPreferences(_definition);
        else
            FreeformBlendPlugin.Instance?.SaveRailUserPreferences(_definition, markToolOptionsSaved: true, _boundaryHasSurface);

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
            if (!_boundaryActive[i])
                continue;
            var eff = RailParameters.ResolveEffectiveContinuity(
                _definition.Parameters.GetBoundary(i).Continuity, isActive: true, _boundaryHasSurface[i]);
            if (eff == RailEdgeContinuity.Free)
                continue;

            var m = res.GetBoundaryMetrics(i);
            maxG0 = System.Math.Max(maxG0, m.MaxPositionError);
            if (eff >= RailEdgeContinuity.G1 && _boundaryHasSurface[i])
                maxG1 = System.Math.Max(maxG1, m.MaxTangentAngleDeg);
            if (eff >= RailEdgeContinuity.G2 && _boundaryHasSurface[i])
            {
                maxG2Alias = System.Math.Max(maxG2Alias, m.MaxCurvatureAliasError);
                maxG2Rel = System.Math.Max(maxG2Rel, m.MaxCurvatureRelativeError);
            }
        }

        string g2Text = _definition.G2Metric == G2MetricMode.RelativePercent
            ? $"{maxG2Rel * 100.0:F2}%"
            : $"{maxG2Alias:F3}";
        string modeTag = $"{_definition.Parameters.EffectiveGenerationCount}G×{_definition.Parameters.EffectiveRailCount}R";
        string structTag = _definition.Parameters.ExplicitControl ? "Explicit" : "Auto";

        string intSummary = _definition.Parameters.HasMultiGen
            ? $", IntG0={res.MaxInteriorGenError:F4}"
            : string.Empty;
        string rangeSummary = _definition.Parameters.HasEffectiveCurveSegments
            ? $" | Range R1[{_definition.Parameters.EffectiveRail1RangeStart:F2}..{_definition.Parameters.EffectiveRail1RangeEnd:F2}]"
              + (_definition.Parameters.IsBiRail
                  ? $" R2[{_definition.Parameters.EffectiveRail2RangeStart:F2}..{_definition.Parameters.EffectiveRail2RangeEnd:F2}]"
                  : $" G1[{_definition.Parameters.EffectiveGen1RangeStart:F2}..{_definition.Parameters.EffectiveGen1RangeEnd:F2}]")
            : string.Empty;

        RhinoApp.WriteLine(
            $"FreeformRail [{modeTag} {structTag}] U(deg={srf.UDegree},sp={srf.USpans}) V(deg={srf.VDegree},sp={srf.VSpans}) | " +
            $"G0={maxG0:F4}, G1={maxG1:F3}°, G2={g2Text}{intSummary}{rangeSummary}");

        foreach (string w in res.Warnings)
            RhinoApp.WriteLine($"FreeformRail Warning: {w}");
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
        _sampleCache?.Dispose();
        _sampleCache = null;

        if (RailHistoryHandler.ActiveEditedRailId == _existingRailId)
            RailHistoryHandler.ActiveEditedRailId = Guid.Empty;
        ActiveSessionManager.Unregister(this);

        if (!_documentClosing)
        {
            try { _doc.Views.Redraw(); }
            catch { /* Document views may no longer be available during shutdown. */ }
        }
    }

    private static bool HasGeometryParameterChange(RailParameters a, RailParameters b) =>
        a.Gen1 != b.Gen1 ||
        a.Gen2 != b.Gen2 ||
        a.Rail1 != b.Rail1 ||
        a.Rail2 != b.Rail2 ||
        a.MonoSweepMode != b.MonoSweepMode ||
        a.SweepPivot != b.SweepPivot ||
        a.FixedCurve != b.FixedCurve ||
        System.Math.Abs(a.RotateXformDeg - b.RotateXformDeg) > 1e-9 ||
        System.Math.Abs(a.ScaleXform - b.ScaleXform) > 1e-9 ||
        a.BiSweepMode != b.BiSweepMode ||
        a.TransformControl != b.TransformControl ||
        a.RebuildInteriorGens != b.RebuildInteriorGens ||
        a.CurveSegments != b.CurveSegments ||
        System.Math.Abs(a.Rail1RangeStart - b.Rail1RangeStart) > 1e-6 ||
        System.Math.Abs(a.Rail1RangeEnd - b.Rail1RangeEnd) > 1e-6 ||
        System.Math.Abs(a.Rail2RangeStart - b.Rail2RangeStart) > 1e-6 ||
        System.Math.Abs(a.Rail2RangeEnd - b.Rail2RangeEnd) > 1e-6 ||
        System.Math.Abs(a.Gen1RangeStart - b.Gen1RangeStart) > 1e-6 ||
        System.Math.Abs(a.Gen1RangeEnd - b.Gen1RangeEnd) > 1e-6 ||
        System.Math.Abs(a.GenBlendValue - b.GenBlendValue) > 1e-9 ||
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
