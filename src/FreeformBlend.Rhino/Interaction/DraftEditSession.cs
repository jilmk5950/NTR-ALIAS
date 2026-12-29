using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Alias 2026-style Multi-Surface Draft session
/// (both initial creation and <c>FreeformDraftEdit</c> Query Edit):
/// - Maintains multi-Brep live preview via <see cref="MultiLivePreviewHelper"/> (preserving Zebra/EMap)
/// - Hosts <see cref="FreeformDraftDialog"/>, <see cref="DraftDisplayConduit"/>, and <see cref="DraftMouseCallback"/>
/// - Provides 60fps throttled drag preview + <see cref="FreeformDraftDialog.SyncDragValuesOnly"/>
/// - Commits Option A independent surfaces + auto Rhino Group atomically inside a single UndoRecord
/// </summary>
public sealed class DraftEditSession : IInteractiveToolSession, IDisposable
{
    private const long DragThrottleMs = 20;

    private sealed class DraftDefinitionUndoComparer : IEqualityComparer<DraftDefinition>
    {
        public static readonly DraftDefinitionUndoComparer Instance = new();

        public bool Equals(DraftDefinition? x, DraftDefinition? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x is null || y is null) return false;
            if (!(x.Parameters with { VariableStations = null, FlippedChainIndices = null })
                .Equals(y.Parameters with { VariableStations = null, FlippedChainIndices = null }))
                return false;

            var s1 = x.Parameters.VariableStations;
            var s2 = y.Parameters.VariableStations;
            int c1 = s1?.Count ?? 0;
            int c2 = s2?.Count ?? 0;
            if (c1 != c2) return false;
            for (int i = 0; i < c1; i++)
            {
                if (System.Math.Abs(s1![i].ParamU - s2![i].ParamU) > 1e-6 ||
                    System.Math.Abs(s1[i].Length - s2[i].Length) > 1e-6 ||
                    System.Math.Abs(s1[i].AngleDegrees - s2[i].AngleDegrees) > 1e-6)
                {
                    return false;
                }
            }

            var f1 = x.Parameters.FlippedChainIndices;
            var f2 = y.Parameters.FlippedChainIndices;
            int fc1 = f1?.Count ?? 0;
            int fc2 = f2?.Count ?? 0;
            if (fc1 != fc2) return false;
            for (int i = 0; i < fc1; i++)
            {
                if (f1![i] != f2![i])
                    return false;
            }
            return true;
        }

        public int GetHashCode(DraftDefinition obj) =>
            HashCode.Combine(
                (obj.Parameters with { VariableStations = null, FlippedChainIndices = null }).GetHashCode(),
                obj.Parameters.VariableStations?.Count ?? 0,
                obj.Parameters.FlippedChainIndices?.Count ?? 0);
    }

    private readonly RhinoDoc _doc;
    private readonly List<Guid> _existingMemberIds;
    private readonly bool _isEditMode;
    private readonly DraftDefinition _initialDefinition;
    private readonly DraftDisplayConduit _conduit;
    private readonly DraftMouseCallback _mouseCallback;
    private readonly FreeformDraftDialog _dialog;
    private readonly MultiLivePreviewHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<DraftDefinition> _undoStack =
        new(64, DraftDefinitionUndoComparer.Instance, static d => d.Clone());
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();
    private readonly List<Curve> _inputHighlightCurves = new();

    private DraftDefinition _definition;
    private RhinoDraftOutput? _currentOutput;
    private bool _allHaveSupportSurface;
    private bool _isMultiSegmentInput;
    private bool _isCommitting;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private DraftEditSession(
        RhinoDoc doc,
        DraftDefinition initialDefinition,
        IReadOnlyList<Guid>? existingMemberIds,
        bool allHaveSupportSurface,
        FreeformDraftDialog? existingDialog = null,
        bool isMultiSegmentInput = false,
        int chainCount = 1)
    {
        _doc = doc;
        _existingMemberIds = existingMemberIds is { Count: > 0 }
            ? new List<Guid>(existingMemberIds)
            : new List<Guid>();
        _isEditMode = _existingMemberIds.Count > 0;
        _allHaveSupportSurface = allHaveSupportSurface;
        _isMultiSegmentInput = isMultiSegmentInput;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();

        BuildInputHighlightCurves();

        _conduit = new DraftDisplayConduit
        {
            Definition = _definition,
            InputChainCurves = _inputHighlightCurves
        };
        foreach (Guid id in _existingMemberIds)
        {
            if (id != Guid.Empty)
                _conduit.HiddenOriginalObjectIds.Add(id);
        }

        _mouseCallback = new DraftMouseCallback(
            _doc,
            _conduit,
            () => _definition.Clone(),
            OnViewportHandleEdited,
            OnDragCompleted,
            CommitAndClose,
            () => _doc.Views.Redraw(),
            OnViewportStationSelected);

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.SyncFromDefinition(_definition, _allHaveSupportSurface, chainCount: chainCount, isClosedLoop: _definition.IsClosedLoop);
        }
        else
        {
            _dialog = new FreeformDraftDialog(_definition, _allHaveSupportSurface, _isEditMode);
            _dialog.SetTopologyState(chainCount, _definition.IsClosedLoop);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.SelectedStationChanged += OnDialogSelectedStationChanged;
        _dialog.RefreshViewRequested += OnRefreshViewRequested;
        _dialog.PickVectorRequested += OnPickVectorRequested;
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
        !_closed && !_isCommitting && _existingMemberIds.Count > 0 ? _existingMemberIds[0] : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        if (_closed || _isCommitting || _doc.RuntimeSerialNumber != docSerial)
            return;

        var idSet = changedIds is HashSet<Guid> hs ? hs : new HashSet<Guid>(changedIds);
        if (_definition.ReferencesAny(idSet))
        {
            BuildInputHighlightCurves();
            Recompute(syncLiveDocument: true);
        }
    }

    /// <summary>
    /// Starts a new singleton interactive Multi-Surface Draft session (cancelling any previously active session).
    /// </summary>
    public static void Start(
        RhinoDoc doc,
        DraftDefinition initialDefinition,
        IReadOnlyList<Guid>? existingMemberIds = null,
        bool allHaveSupportSurface = true,
        FreeformDraftDialog? existingDialog = null,
        bool isMultiSegmentInput = false,
        int chainCount = 1)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);

        ActiveSessionManager.CancelActiveSession();

        var session = new DraftEditSession(doc, initialDefinition, existingMemberIds, allHaveSupportSurface, existingDialog, isMultiSegmentInput, chainCount);
        ActiveSessionManager.RegisterActive(session);
        DraftHistoryHandler.ActiveEditedGroupFeatureId = existingMemberIds is { Count: > 0 }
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

    private void BuildInputHighlightCurves()
    {
        foreach (var c in _inputHighlightCurves)
            c.Dispose();
        _inputHighlightCurves.Clear();

        foreach (var seg in _definition.InputSegments)
        {
            Curve? crv = BoundaryChainSampler.ExtractCurveFromSegment(_doc, seg);
            if (crv is not null && crv.IsValid)
                _inputHighlightCurves.Add(crv);
            else
                crv?.Dispose();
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
                RhinoApp.WriteLine("FreeformDraft: Active preview was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }

        foreach (Guid parentId in _definition.GetDistinctParentIds())
        {
            if (_doc.Objects.FindId(parentId) is null)
            {
                RhinoApp.WriteLine("FreeformDraft: Referenced parent curve or surface was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDialogParametersChanged(DraftDefinition updated)
    {
        bool geomChanged = !DraftDefinitionUndoComparer.Instance.Equals(_definition, updated);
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

    private void OnDialogSliderDragging(DraftDefinition updated)
    {
        bool geomChanged = !DraftDefinitionUndoComparer.Instance.Equals(_definition, updated);
        _definition = updated;
        _conduit.Definition = _definition;

        if (!geomChanged)
        {
            _doc.Views.Redraw();
            return;
        }

        ApplyThrottledDragUpdate();
    }

    private void OnDialogSelectedStationChanged(int index)
    {
        _conduit.SelectedStationIndex = index;
        _doc.Views.Redraw();
    }

    private void OnViewportStationSelected(int index)
    {
        _conduit.SelectedStationIndex = index;
        _dialog.SelectStation(index);
    }

    private void OnViewportHandleEdited(DraftDefinition updated, bool isDrag)
    {
        _definition = updated;
        _conduit.Definition = _definition;

        if (!isDrag)
        {
            _dialog.SyncFromDefinition(_definition, _allHaveSupportSurface, _currentOutput?.ResolvedPullVector);
            _undoStack.Push(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

        _dialog.SyncDragValuesOnly(_definition);
        ApplyThrottledDragUpdate();
    }

    private void OnRefreshViewRequested()
    {
        if (_closed || _isCommitting)
            return;

        if (AlignVectorHelper.TryCaptureActiveViewDirection(_doc, out Vec3 viewDir))
        {
            _definition.Parameters = _definition.Parameters with
            {
                PullVector = _definition.Parameters.PullVector with
                {
                    Mode = AlignVectorMode.View,
                    SavedViewDirection = viewDir
                }
            };
            _conduit.Definition = _definition;
            _dialog.SyncFromDefinition(_definition, _allHaveSupportSurface);
            _undoStack.Push(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
        }
    }

    private void OnPickVectorRequested()
    {
        if (_closed || _isCommitting)
            return;

        _mouseCallback.Enabled = false;
        try
        {
            if (AlignVectorHelper.TryPickDirectionInteractive(_doc, out Vector3d picked))
            {
                _definition.Parameters = _definition.Parameters with
                {
                    PullVector = _definition.Parameters.PullVector with
                    {
                        Mode = AlignVectorMode.Picked,
                        CustomDirection = new Vec3(picked.X, picked.Y, picked.Z)
                    }
                };
                _conduit.Definition = _definition;
                _dialog.SyncFromDefinition(_definition, _allHaveSupportSurface, picked);
                _undoStack.Push(_definition);
                UpdateUndoRedoButtons();
                Recompute(syncLiveDocument: true);
            }
        }
        finally
        {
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

    private void ApplyHistoryDefinition(DraftDefinition target)
    {
        _pendingReleaseRecompute = false;
        _conduit.IsDraggingWireframe = false;
        _definition.Parameters = target.Clone().Parameters;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _allHaveSupportSurface);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        FreeformBlendPlugin.Instance?.ResetDraftUserPreferences();

        _definition.Parameters = new DraftParameters
        {
            Type = _allHaveSupportSurface ? DraftType.Draft : DraftType.Draft
        };
        _definition.ShowControlPolygon = true;
        _definition.ShowPullVector = true;
        _definition.DragUpdate = DragUpdateMode.WireframeOnDrag;
        _definition.DragSensitivity = 0.0;
        _definition.AutoUpdateHistory = true;

        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _allHaveSupportSurface);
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

        bool solved = DraftSolveService.TrySolve(
            _doc,
            _definition,
            out var output,
            out string? error)
            && output is not null;

        if (solved && output is not null)
        {
            _currentOutput = output;
            _allHaveSupportSurface = output.AllHaveSupportSurface;
            _definition.IsClosedLoop = output.IsClosedLoop;

            if (syncLiveDocument)
            {
                bool liveSynced = _previewHelper.SyncBreps(
                    _doc,
                    output.Breps,
                    originalObjectIds: _existingMemberIds,
                    inheritParentIds: _definition.GetDistinctParentIds());
                _conduit.HasLiveDocumentObjects = liveSynced;
            }

            _conduit.Definition = _definition;
            _conduit.Output = output;
            _dialog.SetTopologyState(output.ChainCount, output.IsClosedLoop);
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
            }
            _dialog.UpdateDiagnostics(null, error ?? "Multi-Surface Draft solver failed.", _doc.ModelAbsoluteTolerance);
        }

        _doc.Views.Redraw();
        if (focusedStepper is not null)
            _dialog.RestoreNumericStepperFocus(focusedStepper);
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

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
                RhinoApp.WriteLine("FreeformDraft: Cannot commit because no valid draft surface was solved.");
                _isCommitting = false;
                return;
            }

            // Capture View pull direction at commit time for deterministic History replay.
            if (_definition.Parameters.PullVector.Mode == AlignVectorMode.View &&
                AlignVectorHelper.TryCaptureActiveViewDirection(_doc, out Vec3 viewDir))
            {
                _definition.Parameters = _definition.Parameters with
                {
                    PullVector = _definition.Parameters.PullVector with { SavedViewDirection = viewDir }
                };
            }

            var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);
            _conduit.HasLiveDocumentObjects = false;

            if (_definition.GroupFeatureId == Guid.Empty)
                _definition.GroupFeatureId = Guid.NewGuid();

            uint undoSerial = _doc.BeginUndoRecord(_isEditMode ? "FreeformDraftEdit" : "FreeformDraft");
            try
            {
                int newCount = _currentOutput.Breps.Count;
                int groupIndex = ResolveCommitGroupIndex(newCount > 1);
                var committedIds = new List<Guid>(newCount);

                // Replace surviving existing siblings in-place up to min(existing, new).
                int replaceCount = System.Math.Min(_existingMemberIds.Count, newCount);
                for (int i = 0; i < replaceCount; i++)
                {
                    Guid existingId = _existingMemberIds[i];
                    var existingObj = _doc.Objects.FindId(existingId);
                    if (existingObj is null || existingObj.IsDeleted)
                    {
                        Guid added = AddNewDraftBrep(_currentOutput.Breps[i], groupIndex);
                        if (added != Guid.Empty)
                            committedIds.Add(added);
                        continue;
                    }

                    using var objRef = new ObjRef(_doc, existingId);
                    if (_doc.Objects.Replace(objRef, _currentOutput.Breps[i]))
                    {
                        committedIds.Add(existingId);
                    }
                    else
                    {
                        Guid added = AddNewDraftBrep(_currentOutput.Breps[i], groupIndex);
                        if (added != Guid.Empty)
                            committedIds.Add(added);
                    }
                }

                // Add new surfaces for any additional patches.
                for (int i = replaceCount; i < newCount; i++)
                {
                    Guid added = AddNewDraftBrep(_currentOutput.Breps[i], groupIndex);
                    if (added != Guid.Empty)
                        committedIds.Add(added);
                }

                // Delete surplus siblings if patch count decreased during edit.
                for (int i = newCount; i < _existingMemberIds.Count; i++)
                {
                    var surplus = _doc.Objects.FindId(_existingMemberIds[i]);
                    if (surplus is not null && !surplus.IsDeleted)
                        _doc.Objects.Delete(surplus, quiet: true);
                }

                // Write synchronized DraftDefinition + native HistoryRecord + group membership + analysis modes.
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

                    using var history = memberDef.AutoUpdateHistory
                        ? DraftHistoryHandler.BuildDraftHistoryRecord(_doc, memberDef)
                        : null;
                    memberDef.UsesNativeHistory = history is not null;

                    using var attrs = rhObj.Attributes.Duplicate();
                    if (groupIndex >= 0 && !attrs.GetGroupList().AsSpan().Contains(groupIndex))
                        attrs.AddToGroup(groupIndex);
                    memberDef.WriteToAttributes(attrs);
                    _doc.Objects.ModifyAttributes(rhObj, attrs, quiet: true);

                    if (history is not null)
                        BlendHistoryManager.FinalizeManagedReplaceHistory(rhObj, history);

                    if (preservedModes.Count > 0)
                        LivePreviewObjectHelper.ApplyAnalysisModes(_doc, memberId, preservedModes);
                }

                if (_isEditMode)
                {
                    FreeformBlendPlugin.Instance?.SaveDraftControlOptionsPreferences(_definition);
                }
                else
                {
                    FreeformBlendPlugin.Instance?.SaveDraftUserPreferences(
                        _definition,
                        markToolOptionsSaved: true,
                        allHaveSupportSurface: _allHaveSupportSurface,
                        isMultiSegmentInput: _isMultiSegmentInput);
                }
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
            RhinoApp.WriteLine($"FreeformDraft: Commit failed — {ex.Message}");
            _isCommitting = false;
        }
    }

    private Guid AddNewDraftBrep(Brep brep, int groupIndex)
    {
        using var attrs = _doc.CreateDefaultAttributes();
        if (groupIndex >= 0)
            attrs.AddToGroup(groupIndex);

        using var history = _definition.AutoUpdateHistory
            ? DraftHistoryHandler.BuildDraftHistoryRecord(_doc, _definition)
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

    private void CancelAndClose()
    {
        if (_closed)
            return;

        if (!_documentClosing)
            _previewHelper.Remove(_doc);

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
            _previewHelper.Remove(_doc);

        DraftHistoryHandler.ActiveEditedGroupFeatureId = Guid.Empty;
        ActiveSessionManager.Unregister(this);

        _currentOutput?.Dispose();
        _currentOutput = null;

        foreach (var c in _inputHighlightCurves)
            c.Dispose();
        _inputHighlightCurves.Clear();

        _conduit.Dispose();

        if (!_documentClosing)
            _doc.Views.Redraw();
    }

    public void Dispose()
    {
        Cleanup();
    }
}
