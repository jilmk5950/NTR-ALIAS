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
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking interactive Symmetry Plane Align session (Surface and Curve):
/// - Supports both initial creation and Query Edit (<c>FreeformSymmetryAlignEdit</c> / <c>FreeformAlignEdit</c>)
/// - Hosts <see cref="FreeformSymmetryAlignDialog"/>, <see cref="SymmetryAlignDisplayConduit"/>, and <see cref="SymmetryAlignMouseCallback"/>
/// - Supports interactive <c>Pick Plane...</c> (document planar surface or 3-point plane), 64-step Undo/Redo,
///   live document preview via <see cref="LivePreviewObjectHelper"/>, and single-UndoRecord commit with history.
/// </summary>
public sealed class SymmetryAlignEditSession : IInteractiveToolSession, IDisposable
{
    private const long DragThrottleMs = 24;

    private readonly RhinoDoc _doc;
    private readonly Guid _existingAlignedId;
    private readonly SymmetryAlignDefinition _initialDefinition;
    private readonly SymmetryAlignSolveService _solveService;
    private readonly SymmetryAlignDisplayConduit _conduit;
    private readonly SymmetryAlignMouseCallback _mouseCallback;
    private readonly FreeformSymmetryAlignDialog _dialog;
    private readonly record struct UndoSnapshot(
        SymmetryAlignParameters Parameters,
        Guid PlaneObjectId,
        int PlaneFaceIndex);

    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<UndoSnapshot> _undoStack = new(64);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private SymmetryAlignDefinition _definition;
    private SymmetryAlignSolveOutput? _currentOutput;
    private bool _isCommitting;
    private bool _isPickingPlane;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private SymmetryAlignEditSession(
        RhinoDoc doc,
        SymmetryAlignDefinition initialDefinition,
        SymmetryAlignSolveService solveService,
        Guid existingAlignedId,
        FreeformSymmetryAlignDialog? existingDialog = null)
    {
        _doc = doc;
        _existingAlignedId = existingAlignedId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();
        _solveService = solveService;

        _conduit = new SymmetryAlignDisplayConduit
        {
            Definition = _definition,
            OriginalCoreSurface = _solveService.SurfaceInputInfo?.CoreSurface ?? _definition.BaseSurfaceSnapshot,
            OriginalCoreCurve = _solveService.CurveInputInfo?.CoreCurve ?? _definition.BaseCurveSnapshot,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance
        };

        _mouseCallback = new SymmetryAlignMouseCallback(
            _conduit,
            () => _definition.Clone(),
            OnViewportHandleEdited,
            OnDragCompleted,
            CommitAndClose,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.SyncFromDefinition(_definition);
        }
        else
        {
            _dialog = new FreeformSymmetryAlignDialog(_definition, isEditMode: existingAlignedId != Guid.Empty);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.PickPlaneRequested += OnPickPlaneRequested;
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
            // Refresh picked plane if the reference plane object moved or rotated.
            if (_definition.Parameters.PlaneSource == SymmetryPlaneSource.PickedPlane &&
                _definition.PlaneObjectId != Guid.Empty &&
                SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(_doc, _definition.PlaneObjectId, _definition.PlaneFaceIndex, out var livePlane))
            {
                _definition.Parameters = _definition.Parameters with { CustomPlane = livePlane };
                _dialog.SyncFromDefinition(_definition, livePlane);
            }
            Recompute(syncLiveDocument: true);
        }
    }

    public static void Start(
        RhinoDoc doc,
        SymmetryAlignDefinition initialDefinition,
        SymmetryAlignSolveService solveService,
        Guid existingAlignedId = default,
        FreeformSymmetryAlignDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);
        ArgumentNullException.ThrowIfNull(solveService);

        ActiveSessionManager.CancelActiveSession();

        var session = new SymmetryAlignEditSession(doc, initialDefinition, solveService, existingAlignedId, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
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

        _undoStack.Reset(CaptureUndoSnapshot());
        UpdateUndoRedoButtons();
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

    private void OnRhinoEscapeKeyPressed(object? sender, EventArgs e)
    {
        try
        {
            if (_closed || _isCommitting || _isPickingPlane || global::Rhino.Commands.Command.InCommand())
                return;

            _inputGuard.ResetCommandTyping();
            Application.Instance.AsyncInvoke(CancelAndClose);
        }
        catch { }
    }

    private void OnRhinoKeyboardEvent(int key)
    {
        try
        {
            if (_isPickingPlane)
                return;

            if (_inputGuard.ShouldHandleViewportConfirmKey(key, _dialog.IsWindowFocused, _closed || _isCommitting))
                Application.Instance.AsyncInvoke(CommitAndClose);
        }
        catch { }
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
        catch { }
    }

    private bool IsRelevantWatchedObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        return (_previewHelper.LivePreviewId != Guid.Empty && objectId == _previewHelper.LivePreviewId)
            || (_existingAlignedId != Guid.Empty && objectId == _existingAlignedId)
            || (_definition.InputObjectId != Guid.Empty && objectId == _definition.InputObjectId);
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _previewHelper.IsMutating)
            return;

        if (_previewHelper.LivePreviewId != Guid.Empty && _doc.Objects.FindId(_previewHelper.LivePreviewId) is null)
        {
            _previewHelper.ClearTrackedId();
            RhinoApp.WriteLine("FreeformSymmetryAlign: Active preview was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingAlignedId != Guid.Empty && _doc.Objects.FindId(_existingAlignedId) is null)
        {
            RhinoApp.WriteLine("FreeformSymmetryAlign: Original aligned object was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingAlignedId == Guid.Empty && _definition.InputObjectId != Guid.Empty &&
            _doc.Objects.FindId(_definition.InputObjectId) is null)
        {
            RhinoApp.WriteLine("FreeformSymmetryAlign: Input object was deleted; session closed.");
            CancelAndClose();
        }
    }

    private void OnDialogParametersChanged(SymmetryAlignDefinition updated)
    {
        bool geometryChanged = _definition.Parameters != updated.Parameters;
        bool visualChanged = _definition.ShowSymmetryPlane != updated.ShowSymmetryPlane
            || _definition.MirrorPreview != updated.MirrorPreview
            || _definition.ShowControlPolygon != updated.ShowControlPolygon
            || _definition.EnableProxyDisplay != updated.EnableProxyDisplay
            || _definition.ShowDeviationComb != updated.ShowDeviationComb
            || System.Math.Abs(_definition.CombScale - updated.CombScale) > 1e-9
            || _definition.G2Metric != updated.G2Metric;

        // If user switched to CPlane, snapshot active CPlane into CustomPlane as well so it persists cleanly.
        if (updated.Parameters.PlaneSource == SymmetryPlaneSource.CPlane &&
            _doc.Views.ActiveView?.ActiveViewport is { } vp && vp.ConstructionPlane().IsValid)
        {
            updated.Parameters = updated.Parameters with
            {
                CustomPlane = SymmetryAlignSolveService.FromRhinoPlane(vp.ConstructionPlane())
            };
        }

        _definition = updated;
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();

        if (geometryChanged)
        {
            _undoStack.Push(CaptureUndoSnapshot());
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

        if (visualChanged)
        {
            _dialog.UpdateDiagnostics(_currentOutput, _doc.ModelAbsoluteTolerance);
            _doc.Views.Redraw();
        }
    }

    private void OnDialogSliderDragging(SymmetryAlignDefinition updated)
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

    private void OnViewportHandleEdited(SymmetryAlignDefinition updated)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _currentOutput?.HandleAnchors?.ResolvedPlane);
        ApplyThrottledDragUpdate();
    }

    private void OnPickPlaneRequested()
    {
        if (_closed || _isCommitting || _isPickingPlane)
            return;

        _isPickingPlane = true;
        _mouseCallback.Enabled = false;
        _dialog.Visible = false;
        try
        {
            if (TryPickPlaneInteractive(_doc, out SymmetryPlaneSpec pickedPlane, out Guid planeObjId, out int planeFaceIdx))
            {
                _definition.PlaneObjectId = planeObjId;
                _definition.PlaneFaceIndex = planeFaceIdx;
                _definition.Parameters = _definition.Parameters with
                {
                    PlaneSource = SymmetryPlaneSource.PickedPlane,
                    CustomPlane = pickedPlane
                };
                _conduit.Definition = _definition;
                _dialog.SyncFromDefinition(_definition, pickedPlane);
                _undoStack.Push(CaptureUndoSnapshot());
                UpdateUndoRedoButtons();
                Recompute(syncLiveDocument: true);
            }
        }
        finally
        {
            _isPickingPlane = false;
            if (!_closed)
            {
                _dialog.Visible = true;
                _mouseCallback.Enabled = true;
            }
        }
    }

    private bool TryPickPlaneInteractive(
        RhinoDoc doc,
        out SymmetryPlaneSpec pickedPlane,
        out Guid planeObjId,
        out int planeFaceIdx)
    {
        pickedPlane = SymmetryPlaneSpec.WorldXZ;
        planeObjId = Guid.Empty;
        planeFaceIdx = 0;

        while (true)
        {
            using var go = new GetObject();
            go.SetCommandPrompt("Select a planar surface for symmetry plane (or click 3Points)");
            go.GeometryFilter = ObjectType.Surface | ObjectType.PolysrfFilter;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            int threePtsIdx = go.AddOption("3Points");

            GetResult res = go.Get();
            if (res == GetResult.Option && go.OptionIndex() == threePtsIdx)
            {
                return TryPickThreePointPlane(out pickedPlane);
            }

            if (res != GetResult.Object || go.ObjectCount == 0)
                return false;

            using ObjRef objRef = go.Object(0);
            doc.Objects.UnselectAll();

            Guid objId = objRef.ObjectId;
            if (objId == _definition.InputObjectId ||
                objId == _previewHelper.LivePreviewId ||
                (_existingAlignedId != Guid.Empty && objId == _existingAlignedId))
            {
                RhinoApp.WriteLine("FreeformSymmetryAlign: Cannot use the aligned object itself as its symmetry plane.");
                continue;
            }

            int faceIdx = objRef.Face()?.FaceIndex ?? 0;
            if (SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(doc, objId, faceIdx, out pickedPlane))
            {
                planeObjId = objId;
                planeFaceIdx = faceIdx;
                return true;
            }

            RhinoApp.WriteLine("FreeformSymmetryAlign: Selected surface is not planar. Please select a planar surface or click 3Points.");
        }
    }

    private static bool TryPickThreePointPlane(out SymmetryPlaneSpec pickedPlane)
    {
        pickedPlane = SymmetryPlaneSpec.WorldXZ;

        using var gp0 = new GetPoint();
        gp0.SetCommandPrompt("Pick symmetry plane origin (point 1 of 3)");
        if (gp0.Get() != GetResult.Point)
            return false;
        Point3d p0 = gp0.Point();

        using var gp1 = new GetPoint();
        gp1.SetCommandPrompt("Pick X-axis direction on symmetry plane (point 2 of 3)");
        gp1.SetBasePoint(p0, true);
        gp1.DrawLineFromPoint(p0, true);
        if (gp1.Get() != GetResult.Point)
            return false;
        Point3d p1 = gp1.Point();

        using var gp2 = new GetPoint();
        gp2.SetCommandPrompt("Pick third point on symmetry plane (point 3 of 3)");
        gp2.SetBasePoint(p0, true);
        gp2.DrawLineFromPoint(p0, true);
        if (gp2.Get() != GetResult.Point)
            return false;
        Point3d p2 = gp2.Point();

        var plane = new Plane(p0, p1, p2);
        if (!plane.IsValid)
        {
            RhinoApp.WriteLine("FreeformSymmetryAlign: Selected points are collinear; could not form a plane.");
            return false;
        }

        pickedPlane = SymmetryAlignSolveService.FromRhinoPlane(plane);
        return true;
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

            default:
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
        _undoStack.Push(CaptureUndoSnapshot());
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

    private UndoSnapshot CaptureUndoSnapshot() =>
        new(_definition.Parameters with { }, _definition.PlaneObjectId, _definition.PlaneFaceIndex);

    private void ApplyHistoryParameters(UndoSnapshot target)
    {
        _pendingReleaseRecompute = false;
        _conduit.IsDraggingWireframe = false;
        _definition.Parameters = target.Parameters with { };
        _definition.PlaneObjectId = target.PlaneObjectId;
        _definition.PlaneFaceIndex = target.PlaneFaceIndex;
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();
        _dialog.SyncFromDefinition(_definition);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        _definition.PlaneObjectId = Guid.Empty;
        _definition.PlaneFaceIndex = 0;
        _definition.Parameters = new SymmetryAlignParameters
        {
            ModifyMode = _initialDefinition.Parameters.ModifyMode
        };
        _definition.ShowSymmetryPlane = true;
        _definition.MirrorPreview = true;
        _definition.ShowControlPolygon = true;
        _definition.EnableProxyDisplay = false;
        _definition.ShowDeviationComb = true;
        _definition.CombScale = 0.0;
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();
        _dialog.SyncFromDefinition(_definition);
        _undoStack.Push(CaptureUndoSnapshot());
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

        bool solved = _solveService.TrySolve(
            _doc,
            _definition.Parameters,
            _definition.PlaneObjectId,
            _definition.PlaneFaceIndex,
            out var output) && output is not null;

        if (solved && output is not null)
        {
            _currentOutput = output;
            if (syncLiveDocument && output.Success)
            {
                Guid styleSourceId = _existingAlignedId != Guid.Empty ? _existingAlignedId : _definition.InputObjectId;
                bool liveSynced = false;
                if (_definition.IsCurve && output.PreviewCurve is not null)
                {
                    liveSynced = _previewHelper.SyncCurve(
                        _doc, output.PreviewCurve,
                        originalObjectId: styleSourceId,
                        inheritParentIds: _definition.CollectParentIds());
                }
                else if (!_definition.IsCurve && output.PreviewBrep is not null)
                {
                    liveSynced = _previewHelper.SyncBrep(
                        _doc, output.PreviewBrep,
                        originalObjectId: styleSourceId,
                        inheritParentIds: _definition.CollectParentIds());
                }
                _conduit.HasLiveDocumentObject = liveSynced;
            }

            _conduit.Definition = _definition;
            _conduit.Output = output;
            _dialog.UpdateDiagnostics(output, _doc.ModelAbsoluteTolerance);
        }
        else
        {
            _conduit.Output = null;
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObject = false;
            }
            _dialog.UpdateDiagnostics(output, _doc.ModelAbsoluteTolerance);
            output?.Dispose();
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

        if (_currentOutput is null || !_currentOutput.Success)
        {
            RhinoApp.WriteLine("FreeformSymmetryAlign: Cannot commit because symmetry solve failed.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);
        bool isEditMode = _existingAlignedId != Guid.Empty;
        string undoLabel = isEditMode ? "FreeformSymmetryAlignEdit" : "FreeformSymmetryAlign";

        using Brep? commitBrep = _definition.IsCurve ? null : _solveService.BuildCommitBrep(_currentOutput, out string? trimWarning);
        using NurbsCurve? commitCurve = _definition.IsCurve ? _solveService.BuildCommitCurve(_currentOutput) : null;
        if ((!_definition.IsCurve && commitBrep is null) || (_definition.IsCurve && commitCurve is null))
        {
            _isCommitting = false;
            RhinoApp.WriteLine("FreeformSymmetryAlign: Failed to construct output geometry.");
            CancelAndClose();
            return;
        }

        // Snapshot resolved CPlane into CustomPlane on commit so saved history stays deterministic.
        if (_currentOutput.HandleAnchors is { } anchors && _definition.Parameters.PlaneSource == SymmetryPlaneSource.CPlane)
        {
            _definition.Parameters = _definition.Parameters with { CustomPlane = anchors.ResolvedPlane };
        }

        uint undoSerial = _doc.BeginUndoRecord(undoLabel);
        try
        {
            if (_definition.IsCurve)
            {
                _definition.LastCommittedGeometryHash = CurveAlignDefinition.ComputeCurveHash(_currentOutput.CurveResult?.Curve);
                if (_definition.BaseCurveSnapshot is null && _solveService.CurveInputInfo is not null)
                    _definition.BaseCurveSnapshot = CurveAlignDefinition.CloneCurveData(_solveService.CurveInputInfo.CoreCurve);
            }
            else
            {
                _definition.LastCommittedGeometryHash = AlignDefinition.ComputeSurfaceHash(_currentOutput.SurfaceResult?.Surface);
                if (_definition.BaseSurfaceSnapshot is null && _solveService.SurfaceInputInfo is not null)
                    _definition.BaseSurfaceSnapshot = AlignDefinition.CloneSurfaceData(_solveService.SurfaceInputInfo.CoreSurface);
            }

            Guid committedId = Guid.Empty;
            bool replaceTarget = isEditMode || _definition.Parameters.ModifyMode == AlignModifyMode.InPlace;

            if (replaceTarget)
            {
                Guid targetId = isEditMode ? _existingAlignedId : _definition.InputObjectId;
                var targetObj = _doc.Objects.FindId(targetId);
                if (targetObj is not null)
                {
                    using var nativeHistory = _definition.Parameters.ModifyMode == AlignModifyMode.KeepOriginal
                        ? SymmetryAlignHistoryHandler.BuildNativeHistoryRecord(_doc, _definition)
                        : null;
                    _definition.UsesNativeHistory = nativeHistory is not null;
                    _definition.OwnerObjectId = targetId;

                    using var attrs = targetObj.Attributes.Duplicate();
                    attrs.Visible = true;
                    _definition.WriteToAttributes(attrs);

                    bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(targetObj, keepNativeHistory: nativeHistory is not null);
                    using var targetRef = new ObjRef(_doc, targetId);
                    bool replacedOk = _definition.IsCurve
                        ? _doc.Objects.Replace(targetRef, commitCurve!)
                        : _doc.Objects.Replace(targetRef, commitBrep!);

                    if (replacedOk)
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
                using var nativeHistory = SymmetryAlignHistoryHandler.BuildNativeHistoryRecord(_doc, _definition);
                _definition.UsesNativeHistory = nativeHistory is not null;

                var srcObj = _doc.Objects.FindId(_definition.InputObjectId);
                using var attrs = srcObj is not null ? srcObj.Attributes.Duplicate() : _doc.CreateDefaultAttributes();
                attrs.ObjectId = Guid.Empty;
                attrs.UserDictionary.Clear();
                attrs.Visible = true;
                _definition.WriteToAttributes(attrs);

                if (_definition.IsCurve)
                {
                    committedId = nativeHistory is not null
                        ? _doc.Objects.AddCurve(commitCurve!, attrs, nativeHistory, reference: false)
                        : _doc.Objects.AddCurve(commitCurve!, attrs);
                }
                else
                {
                    committedId = nativeHistory is not null
                        ? _doc.Objects.AddBrep(commitBrep!, attrs, nativeHistory, reference: false)
                        : _doc.Objects.AddBrep(commitBrep!, attrs);
                }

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

            RhinoApp.WriteLine($"FreeformSymmetryAlign: Committed {(_definition.IsCurve ? "curve" : "surface")} symmetry alignment ({_definition.Parameters.Continuity}).");
        }
        finally
        {
            _doc.EndUndoRecord(undoSerial);
        }

        FreeformBlendPlugin.Instance?.SaveSymmetryAlignUserPreferences(_definition, isEditMode);
        Cleanup();
        _dialog.Close();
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
        _conduit.OriginalCoreSurface = null;
        _conduit.OriginalCoreCurve = null;
        _conduit.HasLiveDocumentObject = false;
        _conduit.IsDraggingWireframe = false;
        _conduit.HiddenOriginalObjectId = Guid.Empty;
        _conduit.Dispose();

        if (!_documentClosing)
        {
            try { _previewHelper.Remove(_doc); }
            catch { }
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
            catch { }
        }
    }

    public void Dispose() => Cleanup();
}
