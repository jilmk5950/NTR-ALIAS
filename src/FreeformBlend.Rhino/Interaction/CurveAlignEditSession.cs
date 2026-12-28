using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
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
/// Non-blocking interactive editing session for Alias-style Curve Align (Curve -> Curve &amp; Curve -> Surface).
/// Coordinates <see cref="CurveAlignSolveService"/>, <see cref="CurveAlignDisplayConduit"/>,
/// <see cref="CurveAlignMouseCallback"/>, <see cref="FreeformCurveAlignDialog"/>,
/// <see cref="LivePreviewObjectHelper"/> (preserving CurvatureGraph), <see cref="SessionUndoStack{T}"/>,
/// <see cref="ViewportInputGuard"/>, and single-UndoRecord commit with In-Place or KeepOriginal history.
/// </summary>
public sealed class CurveAlignEditSession : IInteractiveToolSession
{
    private const long DragThrottleMs = 28;

    private readonly RhinoDoc _doc;
    private readonly Guid _existingAlignedId;
    private readonly CurveAlignDefinition _initialDefinition;
    private readonly CurveAlignSolveService _solveService;
    private readonly CurveAlignDisplayConduit _conduit;
    private readonly CurveAlignMouseCallback _mouseCallback;
    private readonly FreeformCurveAlignDialog _dialog;
    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<CurveAlignParameters> _undoStack;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private CurveAlignDefinition _definition;
    private CurveAlignSolveOutput? _currentOutput;
    private bool _pendingReleaseRecompute;
    private bool _isCommitting;
    private bool _isPickingVector;
    private bool _documentClosing;
    private bool _closed;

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

    private CurveAlignEditSession(
        RhinoDoc doc,
        CurveAlignDefinition initialDefinition,
        CurveAlignSolveService solveService,
        Guid existingAlignedId,
        FreeformCurveAlignDialog? existingDialog = null)
    {
        _doc = doc;
        _existingAlignedId = existingAlignedId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();
        _solveService = solveService;

        // Capture initial active view vector if Vector+View mode has no saved vector yet.
        EnsureSavedViewDirectionIfNeeded(_definition);

        _undoStack = new SessionUndoStack<CurveAlignParameters>(cloner: static p => p with { });
        _undoStack.Push(_definition.Parameters);

        _conduit = new CurveAlignDisplayConduit
        {
            Definition = _definition,
            OriginalControlPoints = solveService.InputInfo?.OriginalControlPoints,
            FallbackInputCurve = solveService.InputInfo?.OriginalNurbs,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance
        };

        _mouseCallback = new CurveAlignMouseCallback(
            doc,
            _conduit,
            getDefinition: () => _definition.Clone(),
            getMasterContext: () => _solveService.MasterContext,
            getExcludedOsnapObjectIds: CollectExcludedOsnapIds,
            onDefinitionEdited: OnViewportHandleEdited,
            onDragCompleted: OnDragCompleted,
            onConfirmRequested: CommitAndClose,
            onRedrawRequested: () => _doc.Views.Redraw());

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            doc,
            shouldIgnore: () => _closed || _isCommitting || _previewHelper.IsMutating,
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);

        bool isEditMode = existingAlignedId != Guid.Empty;
        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.UpdateMasterHasSurface(_definition.HasMasterSurface);
            _dialog.SyncFromDefinition(_definition);
        }
        else
        {
            _dialog = new FreeformCurveAlignDialog(_definition, isEditMode);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.RefreshViewVectorRequested += OnRefreshViewVectorRequested;
        _dialog.PickVectorRequested += OnPickVectorRequested;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.RevertRequested += CancelAndClose;
        _dialog.ApplyRequested += CommitAndClose;
        _dialog.Closed += (_, _) =>
        {
            if (!_closed && !_isCommitting)
                CancelAndClose();
        };
    }

    public static void Start(
        RhinoDoc doc,
        CurveAlignDefinition initialDefinition,
        CurveAlignSolveService solveService,
        Guid existingAlignedId = default,
        FreeformCurveAlignDialog? existingDialog = null)
    {
        ActiveSessionManager.CancelActiveSession();

        var session = new CurveAlignEditSession(doc, initialDefinition, solveService, existingAlignedId, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
    }

    /// <summary>Applies persisted Curve Align preferences from <see cref="FreeformBlendPlugin.Settings"/>.</summary>
    public static void ApplyUserPreferences(CurveAlignDefinition def)
    {
        var settings = FreeformBlendPlugin.Instance?.Settings;
        if (settings is null)
            return;

        def.ShowControlPolygon = settings.GetBool("CurveAlignPref.ShowControlPolygon", def.ShowControlPolygon);
        def.EnableProxyDisplay = settings.GetBool("CurveAlignPref.EnableProxyDisplay", def.EnableProxyDisplay);
        def.G2Metric = (G2MetricMode)System.Math.Clamp(settings.GetInteger("CurveAlignPref.G2Metric", (int)def.G2Metric), 0, 1);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(settings.GetInteger("CurveAlignPref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(settings.GetDouble("CurveAlignPref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);
        def.CreateHistory = settings.GetBool("CurveAlignPref.CreateHistory", def.CreateHistory);

        if (!settings.GetBool("CurveAlignPref.HasSavedOptions", false))
            return;

        var savedCont = (ContinuityOrder)System.Math.Clamp(settings.GetInteger("CurveAlignPref.Continuity", (int)def.Parameters.Continuity), 0, 3);
        var p = def.Parameters;
        def.Parameters = p with
        {
            Continuity = savedCont,
            ExplicitControl = settings.GetBool("CurveAlignPref.ExplicitControl", false),
            ModifyMode = (AlignModifyMode)System.Math.Clamp(settings.GetInteger("CurveAlignPref.ModifyMode", (int)p.ModifyMode), 0, 1),
            MakeNonRational = settings.GetBool("CurveAlignPref.MakeNonRational", p.MakeNonRational),
            SurfaceAlignMode = (CurveSurfaceAlignMode)System.Math.Clamp(settings.GetInteger("CurveAlignPref.SurfaceAlignMode", (int)p.SurfaceAlignMode), 0, 1),
            SurfaceUvDirection = (CurveSurfaceUvDirection)System.Math.Clamp(settings.GetInteger("CurveAlignPref.SurfaceUvDirection", (int)p.SurfaceUvDirection), 0, 2)
        };
    }

    private static void SaveUserPreferences(CurveAlignDefinition def, bool isEditMode)
    {
        var settings = FreeformBlendPlugin.Instance?.Settings;
        if (settings is null)
            return;

        settings.SetBool("CurveAlignPref.ShowControlPolygon", def.ShowControlPolygon);
        settings.SetBool("CurveAlignPref.EnableProxyDisplay", def.EnableProxyDisplay);
        settings.SetInteger("CurveAlignPref.G2Metric", (int)def.G2Metric);
        settings.SetInteger("CurveAlignPref.DragUpdate", (int)def.DragUpdate);
        settings.SetDouble("CurveAlignPref.DragSensitivity", def.DragSensitivity);
        settings.SetBool("CurveAlignPref.CreateHistory", def.CreateHistory);

        if (isEditMode)
            return;

        settings.SetBool("CurveAlignPref.HasSavedOptions", true);
        settings.SetInteger("CurveAlignPref.Continuity", (int)def.Parameters.Continuity);
        settings.SetBool("CurveAlignPref.ExplicitControl", def.Parameters.ExplicitControl);
        settings.SetInteger("CurveAlignPref.ModifyMode", (int)def.Parameters.ModifyMode);
        settings.SetBool("CurveAlignPref.MakeNonRational", def.Parameters.MakeNonRational);
        settings.SetInteger("CurveAlignPref.SurfaceAlignMode", (int)def.Parameters.SurfaceAlignMode);
        settings.SetInteger("CurveAlignPref.SurfaceUvDirection", (int)def.Parameters.SurfaceUvDirection);
    }

    private void Begin()
    {
        BlendHistoryManager.Start();

        UpdateHiddenOriginalObjectId();
        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;

        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        _deleteWatcher.Start();

        Recompute(syncLiveDocument: true);
        if (!_dialog.Visible)
            _dialog.Show();
    }

    private void UpdateHiddenOriginalObjectId()
    {
        if (_existingAlignedId != Guid.Empty)
            _conduit.HiddenOriginalObjectId = _existingAlignedId;
        else if (_definition.Parameters.ModifyMode == AlignModifyMode.InPlace)
            _conduit.HiddenOriginalObjectId = _definition.InputObjectId;
        else
            _conduit.HiddenOriginalObjectId = Guid.Empty;
    }

    private Vector3d? ResolveActiveProjectionVector()
    {
        if (!_definition.HasMasterSurface || _definition.Parameters.SurfaceAlignMode != CurveSurfaceAlignMode.Vector)
            return null;

        if (AlignVectorHelper.TryResolveVector(
                _doc,
                _doc.Views.ActiveView?.ActiveViewport,
                _definition.Parameters.VectorSpec,
                out Vector3d dir,
                preferSavedViewDirection: true))
        {
            return dir;
        }

        return null;
    }

    private Vector3d? ResolveProjectionVectorForDisplay()
    {
        if (!_definition.HasMasterSurface || _definition.Parameters.SurfaceAlignMode != CurveSurfaceAlignMode.Vector)
            return null;

        if (_definition.Parameters.VectorSpec.Mode == AlignVectorMode.Normal)
        {
            return _currentOutput?.HandleAnchors is { HasVectorGuide: true, VectorGuideDirection.IsValid: true } a
                ? a.VectorGuideDirection
                : null;
        }

        return ResolveActiveProjectionVector();
    }

    private bool EnsureSavedViewDirectionIfNeeded(CurveAlignDefinition def, bool forceRecapture = false)
    {
        if (!def.HasMasterSurface || def.Parameters.SurfaceAlignMode != CurveSurfaceAlignMode.Vector)
            return false;

        var vs = def.Parameters.VectorSpec;
        if (vs.Mode == AlignVectorMode.View && (forceRecapture || vs.SavedViewDirection.Length < 1e-6) &&
            AlignVectorHelper.TryCaptureActiveViewDirection(_doc, out Vec3 viewDir))
        {
            def.Parameters = def.Parameters with { VectorSpec = vs with { SavedViewDirection = viewDir } };
            return true;
        }

        return false;
    }

    private void OnRhinoEscapeKeyPressed(object? sender, EventArgs e)
    {
        try
        {
            if (_closed || _isCommitting || _isPickingVector || global::Rhino.Commands.Command.InCommand())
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
            if (_isPickingVector)
                return;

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
            RhinoApp.WriteLine("FreeformAlign: Active curve align preview was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingAlignedId != Guid.Empty && _doc.Objects.FindId(_existingAlignedId) is null)
        {
            RhinoApp.WriteLine("FreeformAlign: Original aligned curve was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingAlignedId == Guid.Empty && _definition.InputObjectId != Guid.Empty &&
            _doc.Objects.FindId(_definition.InputObjectId) is null)
        {
            RhinoApp.WriteLine("FreeformAlign: Input curve was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_definition.MasterObjectId != Guid.Empty && _doc.Objects.FindId(_definition.MasterObjectId) is null)
        {
            RhinoApp.WriteLine("FreeformAlign: Referenced master geometry was deleted; session closed.");
            CancelAndClose();
        }
    }

    private void OnDialogParametersChanged(CurveAlignDefinition updated)
    {
        bool switchedToViewMode = updated.Parameters.VectorSpec.Mode == AlignVectorMode.View
            && (_definition.Parameters.VectorSpec.Mode != AlignVectorMode.View
                || _definition.Parameters.SurfaceAlignMode != CurveSurfaceAlignMode.Vector);
        bool capturedViewDir = EnsureSavedViewDirectionIfNeeded(updated, forceRecapture: switchedToViewMode);

        bool vectorSettingChanged = _definition.Parameters.VectorSpec != updated.Parameters.VectorSpec
            || _definition.Parameters.SurfaceAlignMode != updated.Parameters.SurfaceAlignMode;
        bool geometryChanged = _definition.Parameters != updated.Parameters;
        bool visualOverlayChanged = _definition.ShowControlPolygon != updated.ShowControlPolygon
            || _definition.EnableProxyDisplay != updated.EnableProxyDisplay
            || _definition.G2Metric != updated.G2Metric;

        _definition = updated;
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();

        if (capturedViewDir || vectorSettingChanged)
            _dialog.SyncFromDefinition(_definition, ResolveProjectionVectorForDisplay());

        if (geometryChanged)
        {
            _undoStack.Push(_definition.Parameters);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

        if (visualOverlayChanged)
        {
            _dialog.UpdateDiagnostics(_currentOutput?.CoreResult, _currentOutput?.ErrorMessage, _doc.ModelAbsoluteTolerance);
            _doc.Views.Redraw();
        }
    }

    private void OnDialogSliderDragging(CurveAlignDefinition updated)
    {
        bool geometryChanged = _definition.Parameters != updated.Parameters;
        _definition = updated;
        _conduit.Definition = _definition;

        if (!geometryChanged)
        {
            _doc.Views.Redraw();
            return;
        }

        ApplyThrottledDragUpdate();
    }

    private void OnViewportHandleEdited(CurveAlignDefinition updated)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, ResolveProjectionVectorForDisplay());
        ApplyThrottledDragUpdate();
    }

    private void OnRefreshViewVectorRequested()
    {
        if (_closed || _isCommitting)
            return;

        if (!AlignVectorHelper.TryCaptureActiveViewDirection(_doc, out Vec3 viewDir))
        {
            RhinoApp.WriteLine("FreeformAlign: Could not read active viewport camera direction.");
            return;
        }

        _definition.Parameters = _definition.Parameters with
        {
            SurfaceAlignMode = CurveSurfaceAlignMode.Vector,
            VectorSpec = _definition.Parameters.VectorSpec with
            {
                Mode = AlignVectorMode.View,
                SavedViewDirection = viewDir
            }
        };
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, new Vector3d(viewDir.X, viewDir.Y, viewDir.Z));
        _undoStack.Push(_definition.Parameters);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnPickVectorRequested()
    {
        if (_closed || _isCommitting || _isPickingVector)
            return;

        _isPickingVector = true;
        _mouseCallback.Enabled = false;
        try
        {
            if (AlignVectorHelper.TryPickDirectionInteractive(_doc, out Vector3d picked))
            {
                _definition.Parameters = _definition.Parameters with
                {
                    SurfaceAlignMode = CurveSurfaceAlignMode.Vector,
                    VectorSpec = _definition.Parameters.VectorSpec with
                    {
                        Mode = AlignVectorMode.Picked,
                        CustomDirection = new Vec3(picked.X, picked.Y, picked.Z)
                    }
                };
                _conduit.Definition = _definition;
                _dialog.SyncFromDefinition(_definition, picked);
                _undoStack.Push(_definition.Parameters);
                UpdateUndoRedoButtons();
                Recompute(syncLiveDocument: true);
            }
        }
        finally
        {
            _isPickingVector = false;
            if (!_closed)
                _mouseCallback.Enabled = true;
        }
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

    private void ApplyHistoryParameters(CurveAlignParameters target)
    {
        _pendingReleaseRecompute = false;
        _conduit.IsDraggingWireframe = false;
        _definition.Parameters = target with { };
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();
        _dialog.SyncFromDefinition(_definition, ResolveProjectionVectorForDisplay());
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        var masterCtx = _solveService.MasterContext;
        var resetParams = new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            ExplicitControl = false,
            ExplicitDegree = null,
            ExplicitSpans = null,
            AttachPoint = masterCtx?.SuggestedAttachPoint ?? _initialDefinition.Parameters.AttachPoint,
            SurfaceAttachU = masterCtx?.SuggestedSurfaceU ?? _initialDefinition.Parameters.SurfaceAttachU,
            SurfaceAttachV = masterCtx?.SuggestedSurfaceV ?? _initialDefinition.Parameters.SurfaceAttachV,
            ModifyMode = _initialDefinition.Parameters.ModifyMode
        };

        _definition.Parameters = resetParams;
        _definition.ShowControlPolygon = true;
        _definition.EnableProxyDisplay = false;
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();
        _dialog.SyncFromDefinition(_definition, ResolveProjectionVectorForDisplay());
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

        Vector3d? resolvedVec = ResolveActiveProjectionVector();

        bool solved = _solveService.TrySolve(_definition.Parameters, resolvedVec, out var output) && output is not null;
        if (solved && output is not null)
        {
            _currentOutput = output;
            if (syncLiveDocument && output.Success && output.PreviewCurve is not null)
            {
                Guid styleSourceId = _existingAlignedId != Guid.Empty ? _existingAlignedId : _definition.InputObjectId;
                bool liveSynced = _previewHelper.SyncCurve(
                    _doc,
                    output.PreviewCurve,
                    originalObjectId: styleSourceId,
                    inheritParentIds: _definition.CollectParentIds());
                _conduit.HasLiveDocumentObject = liveSynced;
            }

            _conduit.Definition = _definition;
            _conduit.Output = output;
            _dialog.UpdateVectorReadout(ResolveProjectionVectorForDisplay());
            _dialog.UpdateDiagnostics(output.CoreResult, output.ErrorMessage, _doc.ModelAbsoluteTolerance);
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
            _dialog.UpdateVectorReadout(ResolveProjectionVectorForDisplay());
            _dialog.UpdateDiagnostics(null, "Curve Align solver failed to evaluate.", _doc.ModelAbsoluteTolerance);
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

        if (_currentOutput is null || !_currentOutput.Success || _currentOutput.CoreResult.Curve is null)
        {
            RhinoApp.WriteLine("FreeformAlign: Cannot commit because curve alignment failed to solve.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);

        using NurbsCurve? commitCurve = _solveService.BuildCommitGeometry(_currentOutput);
        if (commitCurve is null)
        {
            _isCommitting = false;
            RhinoApp.WriteLine("FreeformAlign: Failed to construct output curve geometry.");
            CancelAndClose();
            return;
        }

        bool isEditMode = _existingAlignedId != Guid.Empty;
        string undoLabel = isEditMode ? "FreeformAlignEdit" : "FreeformAlign";
        uint undoSerial = _doc.BeginUndoRecord(undoLabel);

        try
        {
            _definition.LastCommittedGeometryHash = CurveAlignDefinition.ComputeCurveHash(_currentOutput.CoreResult.Curve);
            if (_definition.BaseCurveSnapshot is null && _solveService.InputInfo is not null)
                _definition.BaseCurveSnapshot = CurveAlignDefinition.CloneCurveData(_solveService.InputInfo.CoreCurve);

            Guid committedId = Guid.Empty;
            bool replaceTarget = isEditMode || _definition.Parameters.ModifyMode == AlignModifyMode.InPlace;

            if (replaceTarget)
            {
                Guid targetId = isEditMode ? _existingAlignedId : _definition.InputObjectId;
                var targetObj = _doc.Objects.FindId(targetId);
                if (targetObj is not null)
                {
                    using var nativeHistory = _definition.Parameters.ModifyMode == AlignModifyMode.KeepOriginal
                        ? CurveAlignHistoryHandler.BuildNativeHistoryRecord(_doc, _definition)
                        : null;
                    _definition.OwnerObjectId = targetId;
                    _definition.UsesNativeHistory = nativeHistory is not null;

                    using var attrs = targetObj.Attributes.Duplicate();
                    _definition.WriteToAttributes(attrs);

                    bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(targetObj, keepNativeHistory: nativeHistory is not null);
                    using var objRef = new ObjRef(_doc, targetId);
                    if (_doc.Objects.Replace(objRef, commitCurve))
                    {
                        var replaced = _doc.Objects.FindId(targetId);
                        if (replaced is not null)
                        {
                            _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                            BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, nativeHistory);
                        }
                        committedId = targetId;
                    }
                    else
                    {
                        BlendHistoryManager.RevertPreparedReplace(targetObj, preparedCopy);
                    }
                }
            }
            else
            {
                var inputObj = _doc.Objects.FindId(_definition.InputObjectId);
                using var attrs = inputObj is not null
                    ? inputObj.Attributes.Duplicate()
                    : _doc.CreateDefaultAttributes();
                CurveAlignDefinition.RemoveFromAttributes(attrs);

                using var nativeHistory = CurveAlignHistoryHandler.BuildNativeHistoryRecord(_doc, _definition);
                _definition.OwnerObjectId = Guid.Empty;
                _definition.UsesNativeHistory = nativeHistory is not null;
                _definition.WriteToAttributes(attrs);

                committedId = nativeHistory is not null
                    ? _doc.Objects.AddCurve(commitCurve, attrs, nativeHistory, reference: false)
                    : _doc.Objects.AddCurve(commitCurve, attrs);

                if (committedId != Guid.Empty)
                {
                    var added = _doc.Objects.FindId(committedId);
                    if (added is not null)
                    {
                        _definition.OwnerObjectId = committedId;
                        using var updatedAttrs = added.Attributes.Duplicate();
                        _definition.WriteToAttributes(updatedAttrs);
                        _doc.Objects.ModifyAttributes(added, updatedAttrs, quiet: true);
                        if (nativeHistory is not null && !added.HasHistoryRecord())
                            added.SetHistory(nativeHistory);
                    }
                }
            }

            if (committedId != Guid.Empty)
            {
                if (preservedModes.Count > 0)
                    LivePreviewObjectHelper.ApplyAnalysisModes(_doc, committedId, preservedModes);

                SaveUserPreferences(_definition, isEditMode);
                LogCommitSummary(isEditMode);
            }
            else
            {
                RhinoApp.WriteLine("FreeformAlign: Failed to commit aligned curve to Rhino document.");
            }
        }
        finally
        {
            if (undoSerial > 0)
                _doc.EndUndoRecord(undoSerial);
        }

        CloseCore();
    }

    private void LogCommitSummary(bool isEditMode)
    {
        if (_currentOutput?.Diagnostics is not { } m)
            return;

        string action = isEditMode ? "Updated" : "Committed";
        string modeTag = _definition.Parameters.ModifyMode == AlignModifyMode.InPlace ? "In-Place" : "KeepOriginal";
        var p = _definition.Parameters;
        RhinoApp.WriteLine(
            $"FreeformAlign: {action} Curve Align ({modeTag}, {p.Continuity}) — " +
            $"G0={m.PositionError:F4}, G1={m.TangentAngleDeg:F3}°, G2={m.CurvatureAliasError:F3}, G3={m.CurvatureRateError:F3}");
    }

    private void CancelAndClose()
    {
        if (_closed)
            return;

        CloseCore();
    }

    private void CloseCore()
    {
        if (_closed)
            return;

        _closed = true;
        ActiveSessionManager.Unregister(this);

        _deleteWatcher.Stop();
        RhinoDoc.CloseDocument -= OnDocumentClosed;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;

        _mouseCallback.Enabled = false;
        _conduit.Enabled = false;

        if (!_documentClosing)
            _previewHelper.Remove(_doc);

        _currentOutput?.Dispose();
        _currentOutput = null;

        _conduit.Output = null;
        _conduit.Dispose();
        _solveService.Dispose();

        try
        {
            if (_dialog.Visible)
                _dialog.Close();
            _dialog.Dispose();
        }
        catch
        {
            // Ignore disposal errors during Rhino shutdown.
        }

        if (!_documentClosing)
            _doc.Views.Redraw();
    }

    private IReadOnlyCollection<Guid> CollectExcludedOsnapIds()
    {
        var list = new List<Guid>(3);
        if (_previewHelper.LivePreviewId != Guid.Empty)
            list.Add(_previewHelper.LivePreviewId);
        if (_existingAlignedId != Guid.Empty)
            list.Add(_existingAlignedId);
        if (_definition.InputObjectId != Guid.Empty)
            list.Add(_definition.InputObjectId);
        return list;
    }
}
