using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Fillet;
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
/// Coordinates a non-blocking live interactive Alias 2026-style Surface Fillet session
/// (both initial creation and <c>FreeformFilletEdit</c> Query Edit):
/// - Maintains live preview Brep via <see cref="LivePreviewObjectHelper"/> (preserving Zebra/EMap)
/// - Supports non-destructive live trim preview and single-UndoRecord commit for single-face Breps
///   with <see cref="PreTrimParentSnapshot"/> backup/restore, COS output, and safe polysurface fallback
/// - Hosts <see cref="FreeformFilletDialog"/>, <see cref="FilletDisplayConduit"/>, and <see cref="FilletMouseCallback"/>
/// - Provides 64-step in-session Undo/Redo, live parent-change refresh, and safe Enter/Space/Esc/right-click handling
/// </summary>
public sealed class FilletEditSession : IInteractiveToolSession, IDisposable
{
    private const long DragThrottleMs = 28;

    private sealed class FilletDefinitionUndoComparer : IEqualityComparer<FilletDefinition>
    {
        public static readonly FilletDefinitionUndoComparer Instance = new();

        public bool Equals(FilletDefinition? x, FilletDefinition? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x is null || y is null) return false;
            return AreParametersEqual(x.Parameters, y.Parameters)
                && x.TrimType == y.TrimType
                && x.TrimSide1 == y.TrimSide1
                && x.TrimSide2 == y.TrimSide2;
        }

        public int GetHashCode(FilletDefinition obj) =>
            HashCode.Combine(obj.Parameters.ConstructionType, obj.Parameters.SectionType, obj.Parameters.Size, obj.TrimType);
    }

    private readonly RhinoDoc _doc;
    private readonly Guid _existingFilletId;
    private readonly FilletDefinition _initialDefinition;
    private readonly FilletDisplayConduit _conduit;
    private readonly FilletMouseCallback _mouseCallback;
    private readonly FreeformFilletDialog _dialog;
    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<FilletDefinition> _undoStack =
        new(64, FilletDefinitionUndoComparer.Instance, static d => d.Clone());
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    // Validated untrimmed parent snapshots restored during Query Edit.
    private readonly Dictionary<Guid, Brep> _activePreTrimParents = new();
    // Temporary non-destructive live trim preview objects keyed by parent ObjectId.
    private readonly Dictionary<Guid, Guid> _trimPreviewIdsByParent = new();
    private readonly List<Curve> _set1HighlightCurves = new();
    private readonly List<Curve> _set2HighlightCurves = new();

    private FilletDefinition _definition;
    private RhinoFilletOutput? _currentOutput;
    private bool _isMutatingTrimPreview;
    private bool _isCommitting;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private FilletEditSession(
        RhinoDoc doc,
        FilletDefinition initialDefinition,
        Guid existingFilletId,
        FreeformFilletDialog? existingDialog = null)
    {
        _doc = doc;
        _existingFilletId = existingFilletId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();

        // In Query Edit mode, validate and load stored pre-trim parent snapshots so edits stay non-destructive.
        if (existingFilletId != Guid.Empty)
        {
            var overrides = FilletDefinition.BuildValidatedPreTrimOverrides(doc, _definition);
            foreach (var kv in overrides)
                _activePreTrimParents[kv.Key] = kv.Value;
        }

        BuildParentBoundaryHighlights();

        _conduit = new FilletDisplayConduit
        {
            Definition = _definition,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance,
            HiddenOriginalObjectId = existingFilletId,
            Set1BoundaryCurves = _set1HighlightCurves,
            Set2BoundaryCurves = _set2HighlightCurves
        };

        _mouseCallback = new FilletMouseCallback(
            _conduit,
            () => _definition.Clone(),
            OnViewportHandleEdited,
            OnDragCompleted,
            CommitAndClose,
            () => _doc.Views.Redraw(),
            OnInlineSizeEditRequested);

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.SyncFromDefinition(_definition);
        }
        else
        {
            _dialog = new FreeformFilletDialog(_definition, isEditMode: existingFilletId != Guid.Empty);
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
            shouldIgnore: () => _closed || _isCommitting || _previewHelper.IsMutating || _isMutatingTrimPreview,
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && (_previewHelper.IsMutating || _isMutatingTrimPreview);
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting ? _existingFilletId : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        if (_closed || _isCommitting || _doc.RuntimeSerialNumber != docSerial)
            return;

        if (_definition.ReferencesAny(changedIds))
        {
            // Drop pre-trim overrides for any parent that was manually modified outside this session.
            foreach (Guid id in changedIds)
            {
                if (_activePreTrimParents.TryGetValue(id, out var oldBrep))
                {
                    oldBrep.Dispose();
                    _activePreTrimParents.Remove(id);
                }
            }

            BuildParentBoundaryHighlights();
            Recompute(syncLiveDocument: true);
        }
    }

    /// <summary>
    /// Starts a new singleton interactive Surface Fillet session (cancelling any previously active session).
    /// </summary>
    public static void Start(
        RhinoDoc doc,
        FilletDefinition initialDefinition,
        Guid existingFilletId = default,
        FreeformFilletDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);

        ActiveSessionManager.CancelActiveSession();

        var session = new FilletEditSession(doc, initialDefinition, existingFilletId, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        FilletHistoryHandler.ActiveEditedFilletId = existingFilletId;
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

    private void BuildParentBoundaryHighlights()
    {
        DisposeHighlightCurves();
        ExtractSetBoundaryCurves(_definition.Side1Faces, _set1HighlightCurves);
        ExtractSetBoundaryCurves(_definition.Side2Faces, _set2HighlightCurves);
    }

    private void ExtractSetBoundaryCurves(IReadOnlyList<FilletFaceRef> faceRefs, List<Curve> target)
    {
        foreach (var fRef in faceRefs)
        {
            Brep? brep = null;
            bool ownsBrep = false;
            try
            {
                if (_activePreTrimParents.TryGetValue(fRef.ObjectId, out var overrideBrep))
                {
                    brep = overrideBrep;
                }
                else
                {
                    var obj = _doc.Objects.FindId(fRef.ObjectId);
                    if (obj?.Geometry is Brep b)
                        brep = b;
                    else if (obj?.Geometry is Extrusion ext)
                    {
                        brep = ext.ToBrep();
                        ownsBrep = brep is not null;
                    }
                }

                if (brep is null || fRef.FaceIndex < 0 || fRef.FaceIndex >= brep.Faces.Count)
                    continue;

                BrepFace face = brep.Faces[fRef.FaceIndex];
                foreach (int edgeIdx in face.AdjacentEdges())
                {
                    if (edgeIdx < 0 || edgeIdx >= brep.Edges.Count)
                        continue;
                    Curve? dup = brep.Edges[edgeIdx].DuplicateCurve();
                    if (dup is not null && dup.IsValid)
                        target.Add(dup);
                    else
                        dup?.Dispose();
                }
            }
            finally
            {
                if (ownsBrep)
                    brep?.Dispose();
            }
        }
    }

    private void DisposeHighlightCurves()
    {
        foreach (var c in _set1HighlightCurves)
            c.Dispose();
        _set1HighlightCurves.Clear();

        foreach (var c in _set2HighlightCurves)
            c.Dispose();
        _set2HighlightCurves.Clear();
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

        if (_previewHelper.LivePreviewId != Guid.Empty && objectId == _previewHelper.LivePreviewId)
            return true;
        if (_existingFilletId != Guid.Empty && objectId == _existingFilletId)
            return true;
        if (_trimPreviewIdsByParent.ContainsValue(objectId))
            return true;

        return _definition.ReferencesObject(objectId);
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _previewHelper.IsMutating || _isMutatingTrimPreview)
            return;

        if (_previewHelper.LivePreviewId != Guid.Empty && _doc.Objects.FindId(_previewHelper.LivePreviewId) is null)
        {
            _previewHelper.ClearTrackedId();
            RhinoApp.WriteLine("FreeformFillet: Active preview was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingFilletId != Guid.Empty && _doc.Objects.FindId(_existingFilletId) is null)
        {
            RhinoApp.WriteLine("FreeformFillet: Original fillet surface was deleted; session closed.");
            CancelAndClose();
            return;
        }

        foreach (Guid parentId in _definition.GetDistinctParentIds())
        {
            if (_doc.Objects.FindId(parentId) is null)
            {
                RhinoApp.WriteLine("FreeformFillet: Referenced parent surface was deleted; session closed.");
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDialogParametersChanged(FilletDefinition updated)
    {
        bool geomChanged = !AreParametersEqual(_definition.Parameters, updated.Parameters);
        bool combSampleChanged = _definition.ShowCurvatureComb != updated.ShowCurvatureComb
            || _definition.CombCount != updated.CombCount
            || _definition.CombDensity != updated.CombDensity
            || System.Math.Abs(_definition.CombPositionU - updated.CombPositionU) > 1e-6;
        bool trimChanged = _definition.TrimType != updated.TrimType
            || _definition.TrimSide1 != updated.TrimSide1
            || _definition.TrimSide2 != updated.TrimSide2;

        _definition = updated;
        _conduit.Definition = _definition;

        if (geomChanged || trimChanged)
        {
            _undoStack.Push(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

        if (combSampleChanged)
        {
            Recompute(syncLiveDocument: false);
            return;
        }

        _dialog.UpdateDiagnostics(_currentOutput, null, _doc.ModelAbsoluteTolerance);
        _doc.Views.Redraw();
    }

    private void OnDialogSliderDragging(FilletDefinition updated)
    {
        bool geomChanged = !AreParametersEqual(_definition.Parameters, updated.Parameters);
        bool combPosChanged = System.Math.Abs(_definition.CombPositionU - updated.CombPositionU) > 1e-6;

        _definition = updated;
        _conduit.Definition = _definition;

        if (!geomChanged && !combPosChanged)
        {
            _doc.Views.Redraw();
            return;
        }

        ApplyThrottledDragUpdate();
    }

    private void OnInlineSizeEditRequested(FilletHandleHit hit, System.Drawing.Point viewportPt)
    {
        if (_closed || _isCommitting)
            return;

        bool isStation = hit.Kind == FilletHandleKind.VariableStationSize;
        double currentValue = _definition.Parameters.Size;
        string title = "Fillet Size";

        List<VariableFilletStation>? stations = null;
        int stIdx = hit.StationIndex;
        if (isStation)
        {
            stations = _definition.Parameters.VariableStations is { Count: >= 2 } list
                ? new List<VariableFilletStation>(list)
                : new List<VariableFilletStation> { new(0.0, _definition.Parameters.Size), new(1.0, _definition.Parameters.Size) };
            stations.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));
            if (stIdx < 0 || stIdx >= stations.Count)
                return;
            currentValue = stations[stIdx].Size;
            title = $"Station #{stIdx + 1} (U={stations[stIdx].ParamU:F2}) Size";
        }

        double? edited = ShowInlineNumericPopup(title, currentValue);
        if (!edited.HasValue || _closed || _isCommitting)
            return;

        double clamped = System.Math.Clamp(edited.Value, 0.01, 100000.0);
        if (isStation && stations is not null)
        {
            stations[stIdx] = stations[stIdx] with { Size = clamped };
            _definition.Parameters = _definition.Parameters with { VariableStations = stations };
        }
        else
        {
            _definition.Parameters = _definition.Parameters with { Size = clamped };
        }

        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);
        _undoStack.Push(_definition);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private double? ShowInlineNumericPopup(string title, double initialValue)
    {
        double? result = null;
        var textBox = new TextBox
        {
            Text = initialValue.ToString("F3", System.Globalization.CultureInfo.InvariantCulture),
            Font = ControlWindowPrimitives.UiFont,
            Width = 110
        };

        var okBtn = ControlWindowPrimitives.CreateButton("OK", 46);
        var cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 52);

        using var popup = new Dialog
        {
            Title = title,
            Owner = _dialog,
            Resizable = false,
            ShowInTaskbar = false,
            Padding = new Eto.Drawing.Padding(8, 6, 8, 6),
            Content = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                VerticalContentAlignment = VerticalAlignment.Center,
                Spacing = 5,
                Items = { textBox, okBtn, cancelBtn }
            }
        };

        void TryCommit()
        {
            if (double.TryParse(textBox.Text?.Trim(), System.Globalization.NumberStyles.Float,
                    System.Globalization.CultureInfo.InvariantCulture, out double v) &&
                double.IsFinite(v) && v > 0.0)
            {
                result = v;
                popup.Close();
            }
        }

        okBtn.Click += (_, _) => TryCommit();
        cancelBtn.Click += (_, _) => popup.Close();
        textBox.KeyDown += (_, e) =>
        {
            if (e.Key == Keys.Enter)
            {
                e.Handled = true;
                TryCommit();
            }
            else if (e.Key == Keys.Escape)
            {
                e.Handled = true;
                popup.Close();
            }
        };

        popup.Shown += (_, _) =>
        {
            var mousePos = Mouse.Position;
            popup.Location = new Eto.Drawing.Point((int)mousePos.X + 12, (int)mousePos.Y - 18);
            textBox.Focus();
            textBox.SelectAll();
        };

        popup.ShowModal();
        return result;
    }

    private void OnViewportHandleEdited(FilletDefinition updated, bool isDrag)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);

        if (!isDrag)
        {
            _undoStack.Push(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
            return;
        }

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

    private void ApplyHistoryDefinition(FilletDefinition target)
    {
        _pendingReleaseRecompute = false;
        _conduit.IsDraggingWireframe = false;
        _definition.Parameters = target.Parameters with
        {
            VariableStations = target.Parameters.VariableStations is { Count: > 0 }
                ? new List<VariableFilletStation>(target.Parameters.VariableStations)
                : null
        };
        _definition.TrimType = target.TrimType;
        _definition.TrimSide1 = target.TrimSide1;
        _definition.TrimSide2 = target.TrimSide2;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        FreeformBlendPlugin.Instance?.ResetFilletUserPreferences();

        _definition.Parameters = new FilletParameters
        {
            FlipSide1Normal = _initialDefinition.Parameters.FlipSide1Normal,
            FlipSide2Normal = _initialDefinition.Parameters.FlipSide2Normal
        };
        _definition.TrimType = FilletTrimType.Off;
        _definition.TrimSide1 = true;
        _definition.TrimSide2 = true;
        _definition.ShowControlPolygon = true;
        _definition.ShowContinuityLabels = true;
        _definition.ShowCurvatureComb = false;
        _definition.CombCount = 1;
        _definition.CombDensity = 32;
        _definition.CombScale = 1.0;
        _definition.CombPositionU = 0.5;
        _definition.G2Metric = G2MetricMode.AliasNormalized;
        _definition.AutoUpdateHistory = true;

        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);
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
        // Preserve keyboard focus inside any NumericStepper across RhinoDoc object sync and viewport Redraw
        // so multi-digit typing never leaks 2nd+ digits into Rhino's command prompt.
        var focusedStepper = _dialog.GetFocusedNumericStepper();

        _currentOutput?.Dispose();
        _currentOutput = null;

        bool solved = FilletSolveService.TrySolve(
            _doc,
            _definition,
            out var output,
            out string? error,
            parentBrepOverrides: _activePreTrimParents.Count > 0 ? _activePreTrimParents : null)
            && output is not null;

        if (solved && output is not null)
        {
            _currentOutput = output;

            if (syncLiveDocument)
            {
                bool liveSynced = _previewHelper.SyncBrep(
                    _doc,
                    output.Brep,
                    originalObjectId: _existingFilletId,
                    inheritParentIds: _definition.GetDistinctParentIds());
                _conduit.HasLiveDocumentObject = liveSynced;
                SyncTrimPreviewObjects();
            }

            _conduit.Definition = _definition;
            _conduit.Output = output;
            _dialog.UpdateDiagnostics(output, null, _doc.ModelAbsoluteTolerance);
        }
        else
        {
            output?.Dispose();
            _conduit.Output = null;
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObject = false;
                RemoveAllTrimPreviews();
            }
            _dialog.UpdateDiagnostics(null, error ?? "Surface Fillet solver failed to evaluate.", _doc.ModelAbsoluteTolerance);
        }

        _doc.Views.Redraw();
        if (focusedStepper is not null)
            _dialog.RestoreNumericStepperFocus(focusedStepper);
    }

    private void SyncTrimPreviewObjects()
    {
        var desiredPreviews = new Dictionary<Guid, Brep>();
        try
        {
            bool wantTrim = _definition.TrimType == FilletTrimType.Trim && _currentOutput is not null;
            double tol = System.Math.Max(_doc.ModelAbsoluteTolerance, 1e-4);

            if (wantTrim && _currentOutput is not null)
            {
                var allEntries = new List<FilletParentTrimEntry>();
                if (_definition.TrimSide1)
                    allEntries.AddRange(_currentOutput.Side1TrimEntries);
                if (_definition.TrimSide2)
                    allEntries.AddRange(_currentOutput.Side2TrimEntries);
                BuildGroupedTrimPreviews(allEntries, desiredPreviews, tol);
            }

            // For any Query Edit parent that was previously trimmed but is not currently trimmed,
            // show its untrimmed PreTrimParentSnapshot so the user previews full restoration.
            foreach (var (parentId, preTrimBrep) in _activePreTrimParents)
            {
                if (!desiredPreviews.ContainsKey(parentId))
                    desiredPreviews[parentId] = preTrimBrep.DuplicateBrep();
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

    private void BuildGroupedTrimPreviews(
        IReadOnlyList<FilletParentTrimEntry> entries,
        Dictionary<Guid, Brep> desiredPreviews,
        double tol)
    {
        var grouped = new Dictionary<Guid, List<FilletParentTrimEntry>>();
        foreach (var entry in entries)
        {
            if (entry.ContactCurve is null || !entry.ContactCurve.IsValid)
                continue;
            if (!grouped.TryGetValue(entry.ObjectId, out var list))
            {
                list = new List<FilletParentTrimEntry>();
                grouped[entry.ObjectId] = list;
            }
            list.Add(entry);
        }

        foreach (var (parentId, group) in grouped)
        {
            if (desiredPreviews.ContainsKey(parentId))
                continue;

            Brep? sourceBrep = TryGetUntrimmedParentBrep(parentId, out bool ownsSource);
            if (sourceBrep is null)
                continue;

            try
            {
                Brep? trimmed = sourceBrep.Faces.Count == 1
                    ? FilletHistoryHandler.TrySplitSingleFaceBrepKeepInterior(sourceBrep, group, tol)
                    : FilletHistoryHandler.TryTrimPolysurfaceFacesKeepInterior(sourceBrep, group, tol);
                if (trimmed is not null)
                    desiredPreviews[parentId] = trimmed;
            }
            finally
            {
                if (ownsSource)
                    sourceBrep.Dispose();
            }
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

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

        if (_pendingReleaseRecompute)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true);
        }

        if (_currentOutput is null || _currentOutput.Brep is null)
        {
            RhinoApp.WriteLine("FreeformFillet: Cannot commit because the Surface Fillet failed to solve.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);
        RemoveAllTrimPreviews();

        bool isEditMode = _existingFilletId != Guid.Empty;
        string undoLabel = isEditMode ? "FreeformFilletEdit" : "FreeformFillet";
        uint undoSerial = _doc.BeginUndoRecord(undoLabel);

        try
        {
            // Pause both Rhino native History replay and BlendHistoryManager dirty tracking while
            // committing parent trims + fillet output so upstream fillets (e.g. Step 1/Step 2 fillets
            // sharing parents with Step 3) never replay and shred the newly trimmed geometry.
            BlendHistoryManager.RunWithoutDirtyTracking(() =>
            {
                FilletHistoryHandler.RunWithNativeHistoryUpdatePaused(() =>
                {
                    // 1. Apply trimming / COS / untrim restoration inside the single UndoRecord.
                    ApplyParentTrimAndCosOnCommit();

                    // 2. Commit the fillet surface / Brep and metadata.
                    using var commitBrep = _currentOutput.Brep.DuplicateBrep();
                    using var nativeHistory = _definition.AutoUpdateHistory
                        ? FilletHistoryHandler.BuildFilletHistoryRecord(_doc, _definition)
                        : null;
                    _definition.UsesNativeHistory = nativeHistory is not null;

                    Guid committedId = Guid.Empty;

                    if (isEditMode)
                    {
                        var targetObj = _doc.Objects.FindId(_existingFilletId);
                        if (targetObj is not null)
                        {
                            _definition.OwnerObjectId = _existingFilletId;
                            using var attrs = targetObj.Attributes.Duplicate();
                            attrs.Visible = true;
                            _definition.WriteToAttributes(attrs);

                            bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(
                                targetObj,
                                keepNativeHistory: nativeHistory is not null);

                            using var targetRef = new ObjRef(_doc, _existingFilletId);
                            if (_doc.Objects.Replace(targetRef, commitBrep))
                            {
                                var replaced = _doc.Objects.FindId(_existingFilletId);
                                if (replaced is not null)
                                {
                                    _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                                    BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, nativeHistory);
                                }
                                committedId = _existingFilletId;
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
                });
            });

            WriteCommitSummary();
        }
        finally
        {
            if (undoSerial > 0)
                _doc.EndUndoRecord(undoSerial);
        }

        if (isEditMode)
            FreeformBlendPlugin.Instance?.SaveFilletControlOptionsPreferences(_definition);
        else
            FreeformBlendPlugin.Instance?.SaveFilletUserPreferences(_definition, markToolOptionsSaved: true);

        Cleanup();
        _dialog.Close();
    }

    private void ApplyParentTrimAndCosOnCommit()
    {
        if (_currentOutput is null)
            return;

        double tol = System.Math.Max(_doc.ModelAbsoluteTolerance, 1e-4);
        var newSide1PreTrims = new List<PreTrimParentSnapshot>();
        var newSide2PreTrims = new List<PreTrimParentSnapshot>();
        var trimmedParentIds = new HashSet<Guid>();
        int polysurfaceFallbacks = 0;

        if (_definition.TrimType == FilletTrimType.Trim)
        {
            var allEntries = new List<(FilletParentTrimEntry Entry, bool IsSide1)>();
            if (_definition.TrimSide1)
            {
                foreach (var e in _currentOutput.Side1TrimEntries)
                    allEntries.Add((e, true));
            }
            else
            {
                DeleteTrackedCosCurves(_definition.Side1CosObjectIds);
            }

            if (_definition.TrimSide2)
            {
                foreach (var e in _currentOutput.Side2TrimEntries)
                    allEntries.Add((e, false));
            }
            else
            {
                DeleteTrackedCosCurves(_definition.Side2CosObjectIds);
            }

            var fallbackS1 = new List<FilletParentTrimEntry>();
            var fallbackS2 = new List<FilletParentTrimEntry>();
            TrimGroupedParentsOnCommit(
                allEntries, newSide1PreTrims, newSide2PreTrims, fallbackS1, fallbackS2,
                trimmedParentIds, ref polysurfaceFallbacks, tol);

            if (_definition.TrimSide1)
            {
                if (fallbackS1.Count > 0)
                    FilletHistoryHandler.ReplaceCosCurveSet(_doc, fallbackS1, _definition.Side1CosObjectIds);
                else
                    DeleteTrackedCosCurves(_definition.Side1CosObjectIds);
            }

            if (_definition.TrimSide2)
            {
                if (fallbackS2.Count > 0)
                    FilletHistoryHandler.ReplaceCosCurveSet(_doc, fallbackS2, _definition.Side2CosObjectIds);
                else
                    DeleteTrackedCosCurves(_definition.Side2CosObjectIds);
            }

            if (polysurfaceFallbacks > 0)
            {
                RhinoApp.WriteLine(
                    $"FreeformFillet: {polysurfaceFallbacks} polysurface sub-face(s) fell back to Curves-on-Surface " +
                    "because local trimming could not preserve a single joined Brep.");
            }
        }
        else if (_definition.TrimType == FilletTrimType.CurvesOnSurface)
        {
            if (_definition.TrimSide1)
                FilletHistoryHandler.ReplaceCosCurveSet(_doc, _currentOutput.Side1TrimEntries, _definition.Side1CosObjectIds);
            else
                DeleteTrackedCosCurves(_definition.Side1CosObjectIds);

            if (_definition.TrimSide2)
                FilletHistoryHandler.ReplaceCosCurveSet(_doc, _currentOutput.Side2TrimEntries, _definition.Side2CosObjectIds);
            else
                DeleteTrackedCosCurves(_definition.Side2CosObjectIds);
        }
        else
        {
            DeleteTrackedCosCurves(_definition.Side1CosObjectIds);
            DeleteTrackedCosCurves(_definition.Side2CosObjectIds);
        }

        // Restore any previously auto-trimmed parent whose trimming was disabled or switched to Off/COS.
        foreach (var (parentId, untrimmedBrep) in _activePreTrimParents)
        {
            if (trimmedParentIds.Contains(parentId))
                continue;

            var parentObj = _doc.Objects.FindId(parentId);
            if (parentObj is null)
                continue;

            using var objRef = new ObjRef(_doc, parentId);
            _doc.Objects.Replace(objRef, untrimmedBrep);
        }

        _definition.Side1PreTrims = newSide1PreTrims;
        _definition.Side2PreTrims = newSide2PreTrims;

        if (trimmedParentIds.Count > 0)
            FilletHistoryHandler.RecordParentSerialSnapshot(_doc, trimmedParentIds);
    }

    private void TrimGroupedParentsOnCommit(
        IReadOnlyList<(FilletParentTrimEntry Entry, bool IsSide1)> entries,
        List<PreTrimParentSnapshot> s1PreTrimsOut,
        List<PreTrimParentSnapshot> s2PreTrimsOut,
        List<FilletParentTrimEntry> fallbackS1,
        List<FilletParentTrimEntry> fallbackS2,
        HashSet<Guid> trimmedParentIds,
        ref int polysurfaceFallbacks,
        double tol)
    {
        var grouped = new Dictionary<Guid, List<(FilletParentTrimEntry Entry, bool IsSide1)>>();
        foreach (var item in entries)
        {
            if (item.Entry.ContactCurve is null || !item.Entry.ContactCurve.IsValid)
                continue;
            if (!grouped.TryGetValue(item.Entry.ObjectId, out var list))
            {
                list = new List<(FilletParentTrimEntry, bool)>();
                grouped[item.Entry.ObjectId] = list;
            }
            list.Add(item);
        }

        foreach (var (parentId, group) in grouped)
        {
            if (trimmedParentIds.Contains(parentId))
                continue;

            Brep? preTrimSource = TryGetUntrimmedParentBrep(parentId, out bool ownsSource);
            if (preTrimSource is null)
                continue;

            try
            {
                var entryList = new List<FilletParentTrimEntry>(group.Count);
                foreach (var g in group) entryList.Add(g.Entry);

                using Brep? trimmedBrep = preTrimSource.Faces.Count == 1
                    ? FilletHistoryHandler.TrySplitSingleFaceBrepKeepInterior(preTrimSource, entryList, tol)
                    : FilletHistoryHandler.TryTrimPolysurfaceFacesKeepInterior(preTrimSource, entryList, tol);

                if (trimmedBrep is null)
                {
                    // Safe fallback: leave parent untouched and emit tracked COS curves.
                    if (preTrimSource.Faces.Count > 1)
                        polysurfaceFallbacks += group.Count;
                    foreach (var g in group)
                    {
                        if (g.IsSide1) fallbackS1.Add(g.Entry);
                        else fallbackS2.Add(g.Entry);
                    }
                    continue;
                }

                var parentObj = _doc.Objects.FindId(parentId);
                if (parentObj is null)
                    continue;

                // Detach upstream auto-history on a trimmed parent (e.g. a previous fillet trimmed by a later fillet)
                // so upstream replays never overwrite this downstream trim or pop a broken-history warning.
                FilletHistoryHandler.DetachUpstreamHistoryOnTrimmedParent(_doc, parentObj);

                var parentModes = LivePreviewObjectHelper.CaptureActiveAnalysisModes(_doc, parentId);
                using var objRef = new ObjRef(_doc, parentId);
                if (_doc.Objects.Replace(objRef, trimmedBrep))
                {
                    if (parentModes.Count > 0)
                        LivePreviewObjectHelper.ApplyAnalysisModes(_doc, parentId, parentModes);

                    var snapshot = PreTrimParentSnapshot.Create(parentId, preTrimSource, trimmedBrep);
                    if (snapshot is not null)
                    {
                        if (group[0].IsSide1) s1PreTrimsOut.Add(snapshot);
                        else s2PreTrimsOut.Add(snapshot);
                    }
                    trimmedParentIds.Add(parentId);
                }
            }
            finally
            {
                if (ownsSource)
                    preTrimSource.Dispose();
            }
        }
    }

    private void DeleteTrackedCosCurves(List<Guid> trackedCosIds)
    {
        foreach (Guid id in trackedCosIds)
        {
            var obj = _doc.Objects.FindId(id);
            if (obj is not null)
                _doc.Objects.Delete(obj, quiet: true);
        }
        trackedCosIds.Clear();
    }

    private Brep? TryGetUntrimmedParentBrep(Guid parentId, out bool ownsBrep)
    {
        ownsBrep = false;
        if (_activePreTrimParents.TryGetValue(parentId, out var preTrim) && preTrim.IsValid)
            return preTrim;

        var obj = _doc.Objects.FindId(parentId);
        if (obj?.Geometry is Brep b && b.IsValid)
            return b;

        if (obj?.Geometry is Extrusion ext)
        {
            Brep? converted = ext.ToBrep();
            if (converted is not null && converted.IsValid)
            {
                ownsBrep = true;
                return converted;
            }
            converted?.Dispose();
        }

        return null;
    }

    private void WriteCommitSummary()
    {
        if (_currentOutput?.SolveResult is not { } res)
            return;

        var p = _definition.Parameters;
        RhinoApp.WriteLine(
            $"FreeformFillet [{p.ConstructionType} / {p.SectionType} / {p.ResolveEffectiveSpecify()}] " +
            $"U({res.EffectiveUDegree},{res.EffectiveUSpans}sp) V({res.EffectiveVDegree},{res.EffectiveVSpans}sp) | " +
            $"MinR={res.MeasuredMinRadius:F3} | " +
            $"S1(G0={res.Side1Metrics.MaxPositionError:F4}, G1={res.Side1Metrics.MaxTangentAngleDeg:F3}°) " +
            $"S2(G0={res.Side2Metrics.MaxPositionError:F4}, G1={res.Side2Metrics.MaxTangentAngleDeg:F3}°)");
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
        _conduit.Set1BoundaryCurves = null;
        _conduit.Set2BoundaryCurves = null;
        _conduit.HasLiveDocumentObject = false;
        _conduit.IsDraggingWireframe = false;
        _conduit.HiddenOriginalObjectId = Guid.Empty;
        _conduit.HiddenTrimParentIds.Clear();
        _conduit.Dispose();

        if (!_documentClosing)
        {
            try
            {
                _previewHelper.Remove(_doc);
                RemoveAllTrimPreviews();
            }
            catch
            {
                // Document may already be tearing down.
            }
        }
        else
        {
            _previewHelper.ClearTrackedId();
            _trimPreviewIdsByParent.Clear();
        }

        _currentOutput?.Dispose();
        _currentOutput = null;

        DisposeHighlightCurves();

        foreach (var b in _activePreTrimParents.Values)
            b.Dispose();
        _activePreTrimParents.Clear();

        if (FilletHistoryHandler.ActiveEditedFilletId == _existingFilletId)
            FilletHistoryHandler.ActiveEditedFilletId = Guid.Empty;
        ActiveSessionManager.Unregister(this);

        if (!_documentClosing)
        {
            try { _doc.Views.Redraw(); }
            catch { /* Document views may no longer be available during shutdown. */ }
        }
    }

    private static bool AreParametersEqual(FilletParameters a, FilletParameters b)
    {
        if (ReferenceEquals(a, b))
            return true;

        if (a with { VariableStations = null } != b with { VariableStations = null })
            return false;

        return AreListsEqual(a.VariableStations, b.VariableStations);
    }

    private static bool AreListsEqual<T>(IReadOnlyList<T>? a, IReadOnlyList<T>? b) where T : struct
    {
        if (ReferenceEquals(a, b)) return true;
        if (a is null || b is null || a.Count != b.Count) return false;
        var cmp = EqualityComparer<T>.Default;
        for (int i = 0; i < a.Count; i++)
        {
            if (!cmp.Equals(a[i], b[i]))
                return false;
        }
        return true;
    }

    public void Dispose() => Cleanup();
}
