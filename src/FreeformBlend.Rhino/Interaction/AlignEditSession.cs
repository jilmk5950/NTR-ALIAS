using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Alias-style Surface Edge Align session
/// (both initial creation and <c>FreeformAlignEdit</c> Query Edit):
/// - Hides the original surface via <see cref="AlignDisplayConduit.HiddenOriginalObjectId"/> (zero mutation until Apply)
/// - Maintains a live preview Brep via <see cref="LivePreviewObjectHelper"/> so Zebra/EMap/CurvatureAnalysis work live
/// - Hosts <see cref="FreeformAlignDialog"/>, <see cref="AlignDisplayConduit"/>, and <see cref="AlignMouseCallback"/>
/// - Provides 64-step in-session Undo/Redo (<see cref="SessionUndoStack{T}"/>) and safe Enter/Space/Esc/right-click handling
/// - Commits inside a single Rhino <c>BeginUndoRecord</c> (In-Place <c>Replace</c> or KeepOriginal <c>AddBrep</c> + HistoryRecord).
/// </summary>
public sealed class AlignEditSession : IInteractiveToolSession, IDisposable
{
    private const long DragThrottleMs = 24;

    private readonly RhinoDoc _doc;
    private readonly Guid _existingAlignedId;
    private readonly AlignDefinition _initialDefinition;
    private readonly AlignSolveService _solveService;
    private readonly AlignDisplayConduit _conduit;
    private readonly AlignMouseCallback _mouseCallback;
    private readonly FreeformAlignDialog _dialog;
    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<AlignParameters> _undoStack = new(64);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private AlignDefinition _definition;
    private AlignSolveOutput? _currentOutput;
    private bool _isCommitting;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private AlignEditSession(
        RhinoDoc doc,
        AlignDefinition initialDefinition,
        AlignSolveService solveService,
        Guid existingAlignedId)
    {
        _doc = doc;
        _existingAlignedId = existingAlignedId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();
        _solveService = solveService;

        _conduit = new AlignDisplayConduit
        {
            Definition = _definition,
            OriginalCoreSurface = _solveService.InputInfo?.CoreSurface ?? _definition.BaseSurfaceSnapshot,
            FallbackBoundaryCurve = _solveService.InputInfo?.InputEdgeCurve,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance
        };

        _mouseCallback = new AlignMouseCallback(
            _doc,
            _conduit,
            () => _definition.Clone(),
            () => _solveService.MasterContext?.FullMasterCurve,
            ShouldUseArcLengthPartial,
            GetExcludedOsnapObjectIds,
            OnViewportHandleEdited,
            OnDragCompleted,
            CommitAndClose,
            () => _doc.Views.Redraw());

        _dialog = new FreeformAlignDialog(_definition, isEditMode: existingAlignedId != Guid.Empty);
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.RevertRequested += CancelAndClose;
        _dialog.ApplyRequested += CommitAndClose;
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
        !_closed && !_isCommitting
            ? (_existingAlignedId != Guid.Empty ? _existingAlignedId : _definition.InputObjectId)
            : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        if (_closed || _isCommitting || _doc.RuntimeSerialNumber != docSerial)
            return;

        if (_definition.ReferencesAnyParent(changedIds))
        {
            if (_solveService.RefreshMaster(_doc, out _))
                Recompute(syncLiveDocument: true);
        }
    }

    /// <summary>
    /// Starts a new singleton interactive Align session (cancelling any previously active modeless tool session).
    /// Takes ownership of <paramref name="solveService"/> and disposes it when the session closes.
    /// </summary>
    public static void Start(
        RhinoDoc doc,
        AlignDefinition initialDefinition,
        AlignSolveService solveService,
        Guid existingAlignedId = default)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);
        ArgumentNullException.ThrowIfNull(solveService);

        ActiveSessionManager.CancelActiveSession();

        var session = new AlignEditSession(doc, initialDefinition, solveService, existingAlignedId);
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
    }

    /// <summary>Applies persisted Align tool preferences from <see cref="FreeformBlendPlugin.Settings"/>.</summary>
    public static void ApplyUserPreferences(AlignDefinition def, bool masterHasSurface)
    {
        var settings = FreeformBlendPlugin.Instance?.Settings;
        if (settings is null)
            return;

        def.ShowControlPolygon = settings.GetBool("AlignPref.ShowControlPolygon", def.ShowControlPolygon);
        def.EnableProxyDisplay = settings.GetBool("AlignPref.EnableProxyDisplayV2", def.EnableProxyDisplay);
        def.ShowDeviationComb = settings.GetBool("AlignPref.ShowDeviationComb", def.ShowDeviationComb);
        def.CombScale = System.Math.Clamp(settings.GetDouble("AlignPref.CombScale", def.CombScale), 0.0, 10.0);
        def.G2Metric = (G2MetricMode)System.Math.Clamp(settings.GetInteger("AlignPref.G2Metric", (int)def.G2Metric), 0, 1);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(settings.GetInteger("AlignPref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(settings.GetDouble("AlignPref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);
        def.CreateHistory = settings.GetBool("AlignPref.CreateHistory", def.CreateHistory);

        if (!settings.GetBool("AlignPref.HasSavedOptions", false))
            return;

        var savedCont = (ContinuityOrder)System.Math.Clamp(settings.GetInteger("AlignPref.Continuity", (int)def.Parameters.Continuity), 0, 3);
        var p = def.Parameters;
        def.Parameters = p with
        {
            Continuity = masterHasSurface ? savedCont : ContinuityOrder.G0,
            ExplicitControl = settings.GetBool("AlignPref.ExplicitControlV2", false),
            PositionInfluence = System.Math.Clamp(settings.GetDouble("AlignPref.PositionInfluence", p.PositionInfluence), 0.0, 1.0),
            ModifyMode = (AlignModifyMode)System.Math.Clamp(settings.GetInteger("AlignPref.ModifyMode", (int)p.ModifyMode), 0, 1),
            ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(settings.GetInteger("AlignPref.ContinuityCheck", (int)p.ContinuityCheck), 0, 4),
            MakeNonRational = settings.GetBool("AlignPref.MakeNonRational", p.MakeNonRational)
        };
    }

    private static void SaveUserPreferences(AlignDefinition def, bool isEditMode)
    {
        var settings = FreeformBlendPlugin.Instance?.Settings;
        if (settings is null)
            return;

        settings.SetBool("AlignPref.ShowControlPolygon", def.ShowControlPolygon);
        settings.SetBool("AlignPref.EnableProxyDisplayV2", def.EnableProxyDisplay);
        settings.SetBool("AlignPref.ShowDeviationComb", def.ShowDeviationComb);
        settings.SetDouble("AlignPref.CombScale", def.CombScale);
        settings.SetInteger("AlignPref.G2Metric", (int)def.G2Metric);
        settings.SetInteger("AlignPref.DragUpdate", (int)def.DragUpdate);
        settings.SetDouble("AlignPref.DragSensitivity", def.DragSensitivity);
        settings.SetBool("AlignPref.CreateHistory", def.CreateHistory);

        if (isEditMode)
            return;

        settings.SetBool("AlignPref.HasSavedOptions", true);
        if (def.HasMasterSurface)
            settings.SetInteger("AlignPref.Continuity", (int)def.Parameters.Continuity);
        settings.SetBool("AlignPref.ExplicitControlV2", def.Parameters.ExplicitControl);
        settings.SetDouble("AlignPref.PositionInfluence", def.Parameters.PositionInfluence);
        settings.SetInteger("AlignPref.ModifyMode", (int)def.Parameters.ModifyMode);
        settings.SetInteger("AlignPref.ContinuityCheck", (int)def.Parameters.ContinuityCheck);
        settings.SetBool("AlignPref.MakeNonRational", def.Parameters.MakeNonRational);
    }

    private void Begin()
    {
        BlendHistoryManager.Start();

        UpdateHiddenOriginalObjectId();
        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;

        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;
        _deleteWatcher.Start();

        _undoStack.Reset(_definition.Parameters);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
        _dialog.Show();
    }

    private void UpdateHiddenOriginalObjectId()
    {
        if (_existingAlignedId != Guid.Empty)
        {
            _conduit.HiddenOriginalObjectId = _existingAlignedId;
        }
        else if (_definition.Parameters.ModifyMode == AlignModifyMode.InPlace)
        {
            _conduit.HiddenOriginalObjectId = _definition.InputObjectId;
        }
        else
        {
            _conduit.HiddenOriginalObjectId = Guid.Empty;
        }
    }

    private bool ShouldUseArcLengthPartial()
    {
        return _solveService.MasterContext?.UseArcLengthPartial ?? false;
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
            || (_existingAlignedId != Guid.Empty && objectId == _existingAlignedId)
            || (_definition.InputObjectId != Guid.Empty && objectId == _definition.InputObjectId)
            || _definition.ReferencesMasterObject(objectId);
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _previewHelper.IsMutating)
            return;

        if (_previewHelper.LivePreviewId != Guid.Empty && _doc.Objects.FindId(_previewHelper.LivePreviewId) is null)
        {
            _previewHelper.ClearTrackedId();
            RhinoApp.WriteLine("FreeformAlign: Active align preview was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingAlignedId != Guid.Empty && _doc.Objects.FindId(_existingAlignedId) is null)
        {
            RhinoApp.WriteLine("FreeformAlign: Original aligned surface was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingAlignedId == Guid.Empty && _definition.InputObjectId != Guid.Empty &&
            _doc.Objects.FindId(_definition.InputObjectId) is null)
        {
            RhinoApp.WriteLine("FreeformAlign: Input surface was deleted; session closed.");
            CancelAndClose();
            return;
        }

        foreach (var seg in _definition.MasterSegments)
        {
            if (_doc.Objects.FindId(seg.ObjectId) is null)
            {
                RhinoApp.WriteLine("FreeformAlign: Referenced master geometry was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDialogParametersChanged(AlignDefinition updated)
    {
        bool geometryChanged = _definition.Parameters != updated.Parameters;
        bool visualOverlayChanged = _definition.ShowControlPolygon != updated.ShowControlPolygon
            || _definition.EnableProxyDisplay != updated.EnableProxyDisplay
            || _definition.ShowDeviationComb != updated.ShowDeviationComb
            || System.Math.Abs(_definition.CombScale - updated.CombScale) > 1e-9
            || _definition.G2Metric != updated.G2Metric;

        _definition = updated;
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();

        if (geometryChanged)
        {
            _undoStack.Push(_definition.Parameters);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

        if (visualOverlayChanged)
        {
            _dialog.UpdateDiagnostics(_currentOutput?.CoreResult, _currentOutput?.ErrorMessage, _doc.ModelAbsoluteTolerance, _definition.HasMasterSurface);
            _doc.Views.Redraw();
        }
    }

    private void OnDialogSliderDragging(AlignDefinition updated)
    {
        bool geometryChanged = _definition.Parameters != updated.Parameters;
        _definition = updated;
        _conduit.Definition = _definition;

        if (!geometryChanged)
        {
            // Pure visual option sliders (CombScale, DragSensitivity) never re-solve geometry.
            _doc.Views.Redraw();
            return;
        }

        ApplyThrottledDragUpdate();
    }

    private void OnViewportHandleEdited(AlignDefinition updated)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths);
        ApplyThrottledDragUpdate();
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

            default: // DragUpdateMode.Live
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
        _undoStack.Push(_definition.Parameters);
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

        ApplyHistoryParameters(prev);
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryRedo(out var next))
            return;

        ApplyHistoryParameters(next);
    }

    private void ApplyHistoryParameters(AlignParameters target)
    {
        _pendingReleaseRecompute = false;
        _conduit.IsDraggingWireframe = false;
        _definition.Parameters = target with { };
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        var masterCtx = _solveService.MasterContext;
        bool masterHasSurface = _definition.HasMasterSurface;

        var resetParams = new AlignParameters
        {
            Continuity = masterHasSurface ? ContinuityOrder.G2 : ContinuityOrder.G0,
            ExplicitControl = false,
            ExplicitUDegree = null,
            ExplicitVDegree = null,
            ExplicitUSpans = null,
            ExplicitVSpans = null,
            PartialStart = masterCtx?.SuggestedPartialStart ?? 0.0,
            PartialEnd = masterCtx?.SuggestedPartialEnd ?? 1.0,
            FlipMasterDirection = false,
            FlipMasterNormal = false,
            ModifyMode = _initialDefinition.Parameters.ModifyMode
        };

        _definition.Parameters = resetParams;
        _definition.ShowControlPolygon = true;
        _definition.EnableProxyDisplay = false;
        _definition.ShowDeviationComb = true;
        _definition.CombScale = 0.0;
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths);
        _undoStack.Push(_definition.Parameters);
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

        bool solved = _solveService.TrySolve(_definition.Parameters, out var output) && output is not null;
        if (solved && output is not null)
        {
            _currentOutput = output;
            if (syncLiveDocument && output.Success && output.PreviewBrep is not null)
            {
                Guid styleSourceId = _existingAlignedId != Guid.Empty ? _existingAlignedId : _definition.InputObjectId;
                bool liveSynced = _previewHelper.SyncBrep(
                    _doc,
                    output.PreviewBrep,
                    originalObjectId: styleSourceId,
                    inheritParentIds: _definition.CollectParentIds());
                _conduit.HasLiveDocumentObject = liveSynced;
            }

            _conduit.Definition = _definition;
            _conduit.Output = output;
            _dialog.UpdateDiagnostics(output.CoreResult, output.ErrorMessage, _doc.ModelAbsoluteTolerance, _definition.HasMasterSurface);
        }
        else
        {
            output?.Dispose();
            _conduit.Output = null;
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObject = false;
            }
            _dialog.UpdateDiagnostics(null, "Align solver failed to evaluate.", _doc.ModelAbsoluteTolerance, _definition.HasMasterSurface);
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

        if (_currentOutput is null || !_currentOutput.Success || _currentOutput.CoreResult.Surface is null)
        {
            RhinoApp.WriteLine("FreeformAlign: Cannot commit because alignment failed to solve.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);

        using Brep? commitBrep = _solveService.BuildCommitGeometry(_currentOutput, out string? trimWarning);
        if (commitBrep is null)
        {
            _isCommitting = false;
            RhinoApp.WriteLine("FreeformAlign: Failed to construct output Brep geometry.");
            CancelAndClose();
            return;
        }

        bool isEditMode = _existingAlignedId != Guid.Empty;
        string undoLabel = isEditMode ? "FreeformAlignEdit" : "FreeformAlign";
        uint undoSerial = _doc.BeginUndoRecord(undoLabel);

        try
        {
            _definition.LastCommittedGeometryHash = AlignDefinition.ComputeSurfaceHash(_currentOutput.CoreResult.Surface);
            if (_definition.BaseSurfaceSnapshot is null && _solveService.InputInfo is not null)
                _definition.BaseSurfaceSnapshot = AlignDefinition.CloneSurfaceData(_solveService.InputInfo.CoreSurface);

            Guid committedId = Guid.Empty;
            bool replaceTarget = isEditMode || _definition.Parameters.ModifyMode == AlignModifyMode.InPlace;

            if (replaceTarget)
            {
                Guid targetId = isEditMode ? _existingAlignedId : _definition.InputObjectId;
                var targetObj = _doc.Objects.FindId(targetId);
                if (targetObj is not null)
                {
                    using var nativeHistory = _definition.Parameters.ModifyMode == AlignModifyMode.KeepOriginal
                        ? AlignHistoryHandler.BuildNativeHistoryRecord(_doc, _definition)
                        : null;
                    _definition.UsesNativeHistory = nativeHistory is not null;
                    _definition.OwnerObjectId = targetId;

                    using var attrs = targetObj.Attributes.Duplicate();
                    attrs.Visible = true;
                    _definition.WriteToAttributes(attrs);

                    bool hadNativeHistory = targetObj.CopyHistoryOnReplace();
                    using var targetRef = new ObjRef(_doc, targetId);
                    if (_doc.Objects.Replace(targetRef, commitBrep))
                    {
                        var replaced = _doc.Objects.FindId(targetId);
                        if (replaced is not null)
                        {
                            _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                            if (nativeHistory is not null)
                            {
                                if (!hadNativeHistory || !replaced.CopyHistoryOnReplace())
                                    replaced.SetHistory(nativeHistory);
                            }
                            else if (hadNativeHistory || replaced.CopyHistoryOnReplace())
                            {
                                replaced.DeleteHistoryRecord();
                            }
                        }
                        committedId = targetId;
                    }
                }
            }
            else
            {
                // KeepOriginal mode: preserve original Input surface and add aligned copy with native HistoryRecord.
                using var nativeHistory = AlignHistoryHandler.BuildNativeHistoryRecord(_doc, _definition);
                _definition.UsesNativeHistory = nativeHistory is not null;

                var srcObj = _doc.Objects.FindId(_definition.InputObjectId);
                using var attrs = srcObj is not null ? srcObj.Attributes.Duplicate() : _doc.CreateDefaultAttributes();
                attrs.ObjectId = Guid.Empty;
                attrs.UserDictionary.Clear();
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
                        if (nativeHistory is not null && !addedObj.CopyHistoryOnReplace())
                            addedObj.SetHistory(nativeHistory);
                    }
                }
            }

            if (committedId != Guid.Empty && preservedModes.Count > 0)
                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, committedId, preservedModes);

            WriteCommitSummary(trimWarning);
        }
        finally
        {
            _doc.EndUndoRecord(undoSerial);
        }

        SaveUserPreferences(_definition, isEditMode);
        Cleanup();
        _dialog.Close();
    }

    private void WriteCommitSummary(string? trimWarning)
    {
        if (_currentOutput is null || _currentOutput.CoreResult.Surface is null)
            return;

        var srf = _currentOutput.CoreResult.Surface;
        string modeTag = _definition.Parameters.ModifyMode == AlignModifyMode.InPlace ? "In-Place" : "KeepOriginal";
        string regimeTag = _currentOutput.CoreResult.UsedExactRegimeA ? "Exact" : "Explicit";

        if (_currentOutput.Diagnostics is { } diag)
        {
            var m = diag.Metrics;
            string g2Text = _definition.G2Metric == G2MetricMode.RelativePercent
                ? $"{m.MaxCurvatureRelativeError * 100.0:F2}%"
                : $"{m.MaxCurvatureAliasError:F3}";

            RhinoApp.WriteLine(
                $"FreeformAlign [{modeTag}/{regimeTag}] U(deg={srf.UDegree},sp={srf.USpans}) V(deg={srf.VDegree},sp={srf.VSpans}) | " +
                $"G0={m.MaxPositionError:F4}, G1={m.MaxTangentAngleDeg:F3}°, G2={g2Text}, G3={m.MaxCurvatureRateError:F3}");
        }

        if (!string.IsNullOrEmpty(trimWarning))
            RhinoApp.WriteLine($"FreeformAlign Warning: {trimWarning}");

        foreach (string w in _currentOutput.Warnings)
            RhinoApp.WriteLine($"FreeformAlign Warning: {w}");
    }

    public void CancelAndClose()
    {
        if (_closed)
            return;
        Cleanup();
        _dialog.Close();
    }

    private IReadOnlyCollection<Guid> GetExcludedOsnapObjectIds()
    {
        var list = new List<Guid>(3);
        if (_previewHelper.LivePreviewId != Guid.Empty) list.Add(_previewHelper.LivePreviewId);
        if (_existingAlignedId != Guid.Empty) list.Add(_existingAlignedId);
        if (_definition.InputObjectId != Guid.Empty) list.Add(_definition.InputObjectId);
        return list;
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
        _conduit.OriginalCoreSurface = null;
        _conduit.FallbackBoundaryCurve = null;
        _conduit.ActiveOsnapHit = null;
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
