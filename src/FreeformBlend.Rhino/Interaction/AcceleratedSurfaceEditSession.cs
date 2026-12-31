using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.AcceleratedSurface;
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
/// Coordinates a non-blocking live interactive Alias 2026.1-style Accelerated Surface session
/// (both initial creation and <c>FreeformAcceleratedSurfaceEdit</c> Query Edit):
/// - Maintains multi-Brep live preview via <see cref="MultiLivePreviewHelper"/> (preserving Zebra/EMap)
/// - Hosts <see cref="FreeformAcceleratedSurfaceDialog"/>, <see cref="AcceleratedSurfaceDisplayConduit"/>,
///   and <see cref="AcceleratedSurfaceMouseCallback"/>
/// - Provides 60fps throttled drag preview + <see cref="FreeformAcceleratedSurfaceDialog.SyncDragValuesOnly"/>
/// - Commits Option A independent surfaces + auto Rhino Group + optional parent trimming in one UndoRecord
/// </summary>
public sealed class AcceleratedSurfaceEditSession : IInteractiveToolSession, IDisposable
{
    private const long DragThrottleMs = 20;

    private sealed class DefinitionUndoComparer : IEqualityComparer<AcceleratedSurfaceDefinition>
    {
        public static readonly DefinitionUndoComparer Instance = new();

        public bool Equals(AcceleratedSurfaceDefinition? x, AcceleratedSurfaceDefinition? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x is null || y is null) return false;
            return x.Parameters.Equals(y.Parameters) && x.TrimType == y.TrimType;
        }

        public int GetHashCode(AcceleratedSurfaceDefinition obj) =>
            HashCode.Combine(obj.Parameters.GetHashCode(), (int)obj.TrimType);
    }

    private readonly RhinoDoc _doc;
    private readonly List<Guid> _existingMemberIds;
    private readonly bool _isEditMode;
    private readonly AcceleratedSurfaceDisplayConduit _conduit;
    private readonly AcceleratedSurfaceMouseCallback _mouseCallback;
    private readonly FreeformAcceleratedSurfaceDialog _dialog;
    private readonly MultiLivePreviewHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<AcceleratedSurfaceDefinition> _undoStack =
        new(64, DefinitionUndoComparer.Instance, static d => d.Clone());
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Dictionary<Guid, Brep> _activePreTrimParents = new();
    private readonly Dictionary<Guid, Guid> _trimPreviewIdsByParent = new();
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private AcceleratedSurfaceDefinition _definition;
    private RhinoAcceleratedSurfaceOutput? _currentOutput;
    private bool _canFlipLengthSide;
    private bool _isCommitting;
    private bool _isMutatingTrimPreview;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private AcceleratedSurfaceEditSession(
        RhinoDoc doc,
        AcceleratedSurfaceDefinition initialDefinition,
        IReadOnlyList<Guid>? existingMemberIds,
        bool canFlipLengthSide,
        FreeformAcceleratedSurfaceDialog? existingDialog = null)
    {
        _doc = doc;
        _existingMemberIds = existingMemberIds is { Count: > 0 }
            ? new List<Guid>(existingMemberIds)
            : new List<Guid>();
        _isEditMode = _existingMemberIds.Count > 0;
        _canFlipLengthSide = canFlipLengthSide;
        _definition = initialDefinition.Clone();
        _definition.CanFlipLengthSide = canFlipLengthSide;

        if (_isEditMode)
        {
            var loaded = _definition.GetParentBrepOverrides(_doc, allowUntrimmedFallback: true);
            foreach (var (parentId, brep) in loaded)
                _activePreTrimParents[parentId] = brep;
        }

        _conduit = new AcceleratedSurfaceDisplayConduit
        {
            Definition = _definition,
            ModelTolerance = _doc.ModelAbsoluteTolerance
        };
        foreach (Guid id in _existingMemberIds)
        {
            if (id != Guid.Empty)
                _conduit.HiddenOriginalObjectIds.Add(id);
        }

        _mouseCallback = new AcceleratedSurfaceMouseCallback(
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
            _dialog.SyncFromDefinition(_definition, _canFlipLengthSide, _definition.IsClosedLoop);
        }
        else
        {
            _dialog = new FreeformAcceleratedSurfaceDialog(_definition, _canFlipLengthSide, _isEditMode);
        }

        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.CommitRequested += CommitAndClose;
        _dialog.Closed += (_, _) => CancelAndClose();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting || _isMutatingTrimPreview || _previewHelper.IsMutating,
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && (_previewHelper.IsMutating || _isMutatingTrimPreview);
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting && _existingMemberIds.Count > 0 ? _existingMemberIds[0] : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        if (_closed || _isCommitting || _doc.RuntimeSerialNumber != docSerial)
            return;

        var idSet = changedIds is HashSet<Guid> hs ? hs : new HashSet<Guid>(changedIds);
        if (_definition.ReferencesAny(idSet))
            Recompute(syncLiveDocument: true);
    }

    /// <summary>
    /// Starts a new singleton interactive Accelerated Surface session (cancelling any previously active session).
    /// </summary>
    public static void Start(
        RhinoDoc doc,
        AcceleratedSurfaceDefinition initialDefinition,
        IReadOnlyList<Guid>? existingMemberIds = null,
        bool canFlipLengthSide = false,
        FreeformAcceleratedSurfaceDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);

        ActiveSessionManager.CancelActiveSession();

        var session = new AcceleratedSurfaceEditSession(doc, initialDefinition, existingMemberIds, canFlipLengthSide, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        AcceleratedSurfaceHistoryHandler.ActiveEditedGroupFeatureId = existingMemberIds is { Count: > 0 }
            ? initialDefinition.GroupFeatureId
            : Guid.Empty;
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

        foreach (Guid liveId in _previewHelper.LivePreviewIds)
        {
            if (liveId == objectId)
                return true;
        }

        if (_existingMemberIds.Contains(objectId))
            return true;

        return _definition.ReferencesObject(objectId);
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _previewHelper.IsMutating)
            return;

        foreach (Guid liveId in _previewHelper.LivePreviewIds)
        {
            if (_doc.Objects.FindId(liveId) is null)
            {
                _previewHelper.ClearTrackedIds();
                RhinoApp.WriteLine("FreeformAcceleratedSurface: Active preview was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }

        foreach (Guid parentId in _definition.GetDistinctParentIds())
        {
            if (_doc.Objects.FindId(parentId) is null)
            {
                RhinoApp.WriteLine("FreeformAcceleratedSurface: Referenced parent curve or surface was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDialogParametersChanged(AcceleratedSurfaceDefinition updated)
    {
        bool geomChanged = !DefinitionUndoComparer.Instance.Equals(_definition, updated);
        _definition = updated;
        _conduit.Definition = _definition;

        if (geomChanged)
        {
            _undoStack.Push(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

        _doc.Views.Redraw();
    }

    private void OnDialogSliderDragging(AcceleratedSurfaceDefinition updated)
    {
        bool geomChanged = !DefinitionUndoComparer.Instance.Equals(_definition, updated);
        _definition = updated;
        _conduit.Definition = _definition;

        if (!geomChanged)
        {
            _doc.Views.Redraw();
            return;
        }

        ApplyThrottledDragUpdate();
    }

    private void OnViewportHandleEdited(AcceleratedSurfaceDefinition updated, bool isDrag)
    {
        _definition = updated;
        _conduit.Definition = _definition;

        if (!isDrag)
        {
            _dialog.SyncFromDefinition(_definition, _canFlipLengthSide, _definition.IsClosedLoop);
            _undoStack.Push(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

        _dialog.SyncDragValuesOnly(_definition);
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

    private void ApplyHistoryDefinition(AcceleratedSurfaceDefinition target)
    {
        _pendingReleaseRecompute = false;
        _conduit.IsDraggingWireframe = false;
        _definition.Parameters = target.Parameters;
        _definition.TrimType = target.TrimType;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _canFlipLengthSide, _definition.IsClosedLoop);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        _definition.Parameters = new AcceleratedSurfaceParameters();
        _definition.TrimType = AcceleratedTrimType.Off;
        _definition.ShowControlPolygon = true;
        _definition.DragUpdate = DragUpdateMode.WireframeOnDrag;
        _definition.DragSensitivity = 0.0;
        _definition.AutoUpdateHistory = true;

        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _canFlipLengthSide, _definition.IsClosedLoop);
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
        var focusedStepper = _dialog.GetFocusedNumericStepper();

        _currentOutput?.Dispose();
        _currentOutput = null;

        var overrides = _activePreTrimParents.Count > 0 ? _activePreTrimParents : null;
        bool solved = AcceleratedSurfaceSolveService.TrySolve(
            _doc,
            _definition,
            out var output,
            out string? error,
            overrides)
            && output is not null;

        if (solved && output is not null)
        {
            _currentOutput = output;
            _canFlipLengthSide = output.CanFlipLengthSide;
            _definition.CanFlipLengthSide = output.CanFlipLengthSide;
            _definition.IsClosedLoop = output.IsClosedLoop;

            if (!output.CanFlipLengthSide && _definition.Parameters.Length < 0.0)
                _definition.Parameters = _definition.Parameters with { Length = System.Math.Abs(_definition.Parameters.Length) };

            _dialog.UpdateCapabilities(output.CanFlipLengthSide, output.IsClosedLoop, _definition.Parameters.Length);

            if (syncLiveDocument)
            {
                bool liveSynced = _previewHelper.SyncBreps(
                    _doc,
                    output.Breps,
                    originalObjectIds: _existingMemberIds,
                    inheritParentIds: _definition.GetDistinctParentIds());
                _conduit.HasLiveDocumentObjects = liveSynced;
                SyncLiveTrimPreviews();
            }

            _conduit.Definition = _definition;
            _conduit.Output = output;
            _conduit.ModelTolerance = _doc.ModelAbsoluteTolerance;
            _dialog.UpdateDiagnostics(output, null, _doc.ModelAbsoluteTolerance);
        }
        else
        {
            output?.Dispose();
            _conduit.Output = null;
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObjects = false;
                RemoveAllTrimPreviews();
            }
            _dialog.UpdateDiagnostics(null, error ?? "Accelerated Surface solver failed.", _doc.ModelAbsoluteTolerance);
        }

        _doc.Views.Redraw();
        if (focusedStepper is not null)
            _dialog.RestoreNumericStepperFocus(focusedStepper);
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

        _dialog.FlushPendingEdits();
        _isCommitting = true;
        try
        {
            if (_pendingReleaseRecompute || _currentOutput is null)
            {
                _pendingReleaseRecompute = false;
                Recompute(syncLiveDocument: false);
            }

            if (_currentOutput is null || _currentOutput.Breps.Count == 0)
            {
                RhinoApp.WriteLine("FreeformAcceleratedSurface: Cannot commit because no valid surface was solved.");
                _isCommitting = false;
                return;
            }

            RemoveAllTrimPreviews();
            var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);
            _conduit.HasLiveDocumentObjects = false;

            if (_definition.GroupFeatureId == Guid.Empty)
                _definition.GroupFeatureId = Guid.NewGuid();

            uint undoSerial = _doc.BeginUndoRecord(_isEditMode ? "FreeformAcceleratedSurfaceEdit" : "FreeformAcceleratedSurface");
            try
            {
                AcceleratedSurfaceSolveService.ApplyParentTrims(
                    _doc,
                    _definition,
                    _currentOutput,
                    out var updatedPreTrims,
                    out var createdCosIds,
                    _activePreTrimParents.Count > 0 ? _activePreTrimParents : null);

                _definition.ParentPreTrims = updatedPreTrims;
                _definition.CreatedCosCurveIds = createdCosIds;

                int newCount = _currentOutput.Breps.Count;
                int groupIndex = ResolveCommitGroupIndex(newCount > 1);
                var committedIds = new List<Guid>(newCount);

                int replaceCount = System.Math.Min(_existingMemberIds.Count, newCount);
                for (int i = 0; i < replaceCount; i++)
                {
                    Guid existingId = _existingMemberIds[i];
                    var existingObj = _doc.Objects.FindId(existingId);
                    if (existingObj is null || existingObj.IsDeleted)
                    {
                        Guid added = AddNewBrep(_currentOutput.Breps[i], groupIndex);
                        if (added != Guid.Empty)
                            committedIds.Add(added);
                        continue;
                    }

                    BlendHistoryManager.PrepareObjectForManagedReplace(existingObj, keepNativeHistory: _definition.AutoUpdateHistory);
                    using var objRef = new ObjRef(_doc, existingId);
                    if (_doc.Objects.Replace(objRef, _currentOutput.Breps[i]))
                    {
                        committedIds.Add(existingId);
                    }
                    else
                    {
                        Guid added = AddNewBrep(_currentOutput.Breps[i], groupIndex);
                        if (added != Guid.Empty)
                            committedIds.Add(added);
                    }
                }

                for (int i = replaceCount; i < newCount; i++)
                {
                    Guid added = AddNewBrep(_currentOutput.Breps[i], groupIndex);
                    if (added != Guid.Empty)
                        committedIds.Add(added);
                }

                for (int i = newCount; i < _existingMemberIds.Count; i++)
                {
                    var surplus = _doc.Objects.FindId(_existingMemberIds[i]);
                    if (surplus is not null && !surplus.IsDeleted)
                        _doc.Objects.Delete(surplus, quiet: true);
                }

                for (int i = 0; i < committedIds.Count; i++)
                {
                    Guid memberId = committedIds[i];
                    var rhObj = _doc.Objects.FindId(memberId);
                    if (rhObj is null)
                        continue;

                    var memberDef = _definition.Clone();
                    memberDef.OwnerObjectId = memberId;
                    memberDef.MemberIndex = i;
                    memberDef.MemberObjectIds = new List<Guid>(committedIds);
                    memberDef.RhinoGroupIndex = groupIndex;
                    memberDef.IsClosedLoop = _currentOutput.IsClosedLoop;
                    memberDef.CanFlipLengthSide = _currentOutput.CanFlipLengthSide;

                    using var history = memberDef.AutoUpdateHistory
                        ? AcceleratedSurfaceHistoryHandler.BuildHistoryRecord(_doc, memberDef)
                        : null;
                    memberDef.UsesNativeHistory = history is not null;

                    using var attrs = rhObj.Attributes.Duplicate();
                    if (groupIndex >= 0 && !attrs.GetGroupList().AsSpan().Contains(groupIndex))
                        attrs.AddToGroup(groupIndex);
                    memberDef.WriteToAttributes(attrs);
                    _doc.Objects.ModifyAttributes(rhObj, attrs, quiet: true);

                    // Call unconditionally so unchecking Create History deletes any existing native HistoryRecord.
                    BlendHistoryManager.FinalizeManagedReplaceHistory(rhObj, history);

                    if (preservedModes.Count > 0)
                        LivePreviewObjectHelper.ApplyAnalysisModes(_doc, memberId, preservedModes);
                }

                if (!_isEditMode)
                    FreeformBlendPlugin.Instance?.SaveAcceleratedSurfaceUserPreferences(_definition);
            }
            finally
            {
                if (undoSerial > 0)
                    _doc.EndUndoRecord(undoSerial);
            }

            CloseSession();
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformAcceleratedSurface: Commit failed — {ex.Message}");
            _isCommitting = false;
        }
    }

    private Guid AddNewBrep(Brep brep, int groupIndex)
    {
        using var attrs = _doc.CreateDefaultAttributes();
        if (groupIndex >= 0)
            attrs.AddToGroup(groupIndex);

        using var history = _definition.AutoUpdateHistory
            ? AcceleratedSurfaceHistoryHandler.BuildHistoryRecord(_doc, _definition)
            : null;

        return history is not null
            ? _doc.Objects.AddBrep(brep, attrs, history, reference: false)
            : _doc.Objects.AddBrep(brep, attrs);
    }

    private int ResolveCommitGroupIndex(bool needsGroup)
    {
        if (_definition.RhinoGroupIndex >= 0 && _definition.RhinoGroupIndex < _doc.Groups.Count)
            return _definition.RhinoGroupIndex;

        foreach (Guid id in _existingMemberIds)
        {
            var obj = _doc.Objects.FindId(id);
            int[]? groups = obj?.Attributes.GetGroupList();
            if (groups is { Length: > 0 })
                return groups[0];
        }

        return needsGroup ? _doc.Groups.Add() : -1;
    }

    private void SyncLiveTrimPreviews()
    {
        if (_closed || _isCommitting)
            return;

        Dictionary<Guid, Brep> desiredPreviews = new();
        try
        {
            if (_currentOutput is not null)
            {
                var overrides = _activePreTrimParents.Count > 0 ? _activePreTrimParents : null;
                AcceleratedSurfaceSolveService.TryBuildTrimPreviewBreps(
                    _doc,
                    _definition,
                    _currentOutput,
                    overrides,
                    out desiredPreviews);
            }

            bool prevUndo = _doc.UndoRecordingEnabled;
            _isMutatingTrimPreview = true;
            _doc.UndoRecordingEnabled = false;
            try
            {
                // Remove stale trim previews no longer needed.
                var toRemove = new List<Guid>();
                foreach (var kv in _trimPreviewIdsByParent)
                {
                    if (!desiredPreviews.ContainsKey(kv.Key))
                    {
                        var obj = _doc.Objects.FindId(kv.Value);
                        if (obj is not null)
                            _doc.Objects.Delete(obj, quiet: true, ignoreModes: true);
                        _conduit.HiddenTrimParentIds.Remove(kv.Key);
                        toRemove.Add(kv.Key);
                    }
                }
                foreach (var id in toRemove)
                    _trimPreviewIdsByParent.Remove(id);

                // Add or replace active trim previews.
                foreach (var (parentId, previewBrep) in desiredPreviews)
                {
                    var parentObj = _doc.Objects.FindId(parentId);
                    if (parentObj is null)
                        continue;

                    if (_trimPreviewIdsByParent.TryGetValue(parentId, out Guid existingPreviewId) &&
                        _doc.Objects.FindId(existingPreviewId) is not null)
                    {
                        var activeModes = LivePreviewObjectHelper.CaptureActiveAnalysisModes(_doc, existingPreviewId);
                        using var prevRef = new ObjRef(_doc, existingPreviewId);
                        if (_doc.Objects.Replace(prevRef, previewBrep))
                        {
                            if (activeModes.Count > 0)
                                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, existingPreviewId, activeModes);
                            _conduit.HiddenTrimParentIds.Add(parentId);
                            continue;
                        }
                    }

                    using var attrs = parentObj.Attributes.Duplicate();
                    attrs.ObjectId = Guid.Empty;
                    attrs.UserDictionary.Clear();
                    attrs.Visible = true;

                    Guid newId = _doc.Objects.AddBrep(previewBrep, attrs);
                    if (newId != Guid.Empty)
                    {
                        _trimPreviewIdsByParent[parentId] = newId;
                        _conduit.HiddenTrimParentIds.Add(parentId);
                        var parentModes = LivePreviewObjectHelper.CaptureActiveAnalysisModes(_doc, parentId);
                        if (parentModes.Count > 0)
                            LivePreviewObjectHelper.ApplyAnalysisModes(_doc, newId, parentModes);
                    }
                }
            }
            finally
            {
                _doc.UndoRecordingEnabled = prevUndo;
                _isMutatingTrimPreview = false;
            }
        }
        finally
        {
            foreach (var b in desiredPreviews.Values)
                b.Dispose();
        }
    }

    private void RemoveAllTrimPreviews()
    {
        _conduit.HiddenTrimParentIds.Clear();
        if (_trimPreviewIdsByParent.Count == 0)
            return;

        bool prevUndo = _doc.UndoRecordingEnabled;
        _isMutatingTrimPreview = true;
        _doc.UndoRecordingEnabled = false;
        try
        {
            foreach (Guid previewId in _trimPreviewIdsByParent.Values)
            {
                var obj = _doc.Objects.FindId(previewId);
                if (obj is not null)
                    _doc.Objects.Delete(obj, quiet: true, ignoreModes: true);
            }
            _trimPreviewIdsByParent.Clear();
        }
        finally
        {
            _doc.UndoRecordingEnabled = prevUndo;
            _isMutatingTrimPreview = false;
        }
    }

    private void CancelAndClose()
    {
        if (_closed)
            return;

        if (!_documentClosing)
        {
            RemoveAllTrimPreviews();
            _previewHelper.Remove(_doc);
        }

        CloseSession();
    }

    private void CloseSession()
    {
        if (_closed)
            return;

        Cleanup();
        if (_dialog.Visible)
            _dialog.Close();
    }

    private void Cleanup()
    {
        if (_closed)
            return;

        _closed = true;
        _mouseCallback.Enabled = false;
        _conduit.Enabled = false;

        RhinoDoc.CloseDocument -= OnDocumentClosed;
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;
        _deleteWatcher.Dispose();

        if (!_documentClosing)
        {
            RemoveAllTrimPreviews();
            _previewHelper.Remove(_doc);
        }

        foreach (var brep in _activePreTrimParents.Values)
            brep.Dispose();
        _activePreTrimParents.Clear();

        AcceleratedSurfaceHistoryHandler.ActiveEditedGroupFeatureId = Guid.Empty;
        ActiveSessionManager.Unregister(this);

        _currentOutput?.Dispose();
        _currentOutput = null;

        _conduit.Dispose();

        if (!_documentClosing)
            _doc.Views.Redraw();
    }

    public void Dispose()
    {
        Cleanup();
    }
}
