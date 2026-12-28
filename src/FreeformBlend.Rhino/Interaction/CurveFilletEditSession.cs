using System;
using System.Collections.Generic;
using System.Diagnostics;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Fillet;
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
/// Coordinates a non-blocking live interactive Alias 2026.1-style Curve Fillet session
/// (both initial creation and <c>FreeformCurveFilletEdit</c> Query Edit):
/// - Maintains live preview NurbsCurve via <see cref="LivePreviewObjectHelper.SyncCurve"/> (preserving CurvatureGraph)
/// - Supports live non-destructive free-curve trim/extend preview via conduit parent hiding
///   and single-UndoRecord commit with <see cref="PreTrimCurveSnapshot"/> backup/restore
/// - Hosts <see cref="FreeformCurveFilletDialog"/>, <see cref="CurveFilletDisplayConduit"/>, and <see cref="CurveFilletMouseCallback"/>
/// - Provides 64-step <see cref="SessionUndoStack{T}"/>, <see cref="ViewportInputGuard"/>,
///   <see cref="DeferredObjectDeleteWatcher"/>, and live parent-change refresh
/// </summary>
public sealed class CurveFilletEditSession : IInteractiveToolSession, IDisposable
{
    private const long DragThrottleMs = 20;

    private sealed class CurveFilletUndoComparer : IEqualityComparer<CurveFilletDefinition>
    {
        public static readonly CurveFilletUndoComparer Instance = new();

        public bool Equals(CurveFilletDefinition? x, CurveFilletDefinition? y)
        {
            if (ReferenceEquals(x, y)) return true;
            if (x is null || y is null) return false;
            return AreParametersEqual(x.Parameters, y.Parameters)
                && System.Math.Abs(x.Side1PickParamT - y.Side1PickParamT) <= 1e-6
                && System.Math.Abs(x.Side2PickParamT - y.Side2PickParamT) <= 1e-6
                && x.TrimSide1 == y.TrimSide1
                && x.TrimSide2 == y.TrimSide2;
        }

        public int GetHashCode(CurveFilletDefinition obj)
        {
            var p = obj.Parameters;
            var hc = new HashCode();
            hc.Add(p.ConstructionType);
            hc.Add(p.SectionType);
            hc.Add(p.Radius);
            hc.Add(p.Bias);
            hc.Add(p.Lead);
            hc.Add(p.Spans);
            hc.Add(p.UseMinimumRadius);
            hc.Add(p.MinimumRadius);
            hc.Add(obj.TrimSide1);
            hc.Add(obj.TrimSide2);
            return hc.ToHashCode();
        }

        private static bool AreParametersEqual(CurveFilletParameters a, CurveFilletParameters b)
        {
            if (ReferenceEquals(a, b))
                return true;

            return a == b
                && System.Math.Abs(a.Bias - b.Bias) <= 1e-9
                && System.Math.Abs(a.Lead - b.Lead) <= 1e-9
                && a.Spans == b.Spans
                && a.UseMinimumRadius == b.UseMinimumRadius
                && System.Math.Abs(a.MinimumRadius - b.MinimumRadius) <= 1e-9;
        }
    }

    private readonly RhinoDoc _doc;
    private readonly Guid _existingFilletId;
    private readonly CurveFilletDefinition _initialDefinition;
    private readonly CurveFilletDisplayConduit _conduit;
    private readonly CurveFilletMouseCallback _mouseCallback;
    private readonly FreeformCurveFilletDialog _dialog;
    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<CurveFilletDefinition> _undoStack =
        new(64, CurveFilletUndoComparer.Instance, static d => d.Clone());
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    // Validated untrimmed parent curve snapshots restored during Query Edit.
    private readonly Dictionary<Guid, Curve> _activePreTrimParents = new();

    private CurveFilletDefinition _definition;
    private RhinoCurveFilletOutput? _currentOutput;
    private bool _isCommitting;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private CurveFilletEditSession(
        RhinoDoc doc,
        CurveFilletDefinition initialDefinition,
        Guid existingFilletId,
        FreeformCurveFilletDialog? existingDialog = null)
    {
        _doc = doc;
        _existingFilletId = existingFilletId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();

        // In Query Edit mode, validate and load stored pre-trim curve snapshots so edits remain non-destructive.
        if (existingFilletId != Guid.Empty)
        {
            var overrides = CurveFilletDefinition.BuildValidatedPreTrimOverrides(doc, _definition);
            foreach (var kv in overrides)
                _activePreTrimParents[kv.Key] = kv.Value;
        }

        _conduit = new CurveFilletDisplayConduit
        {
            Definition = _definition,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance,
            HiddenOriginalObjectId = existingFilletId
        };

        _mouseCallback = new CurveFilletMouseCallback(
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
            _dialog = new FreeformCurveFilletDialog(_definition, isEditMode: existingFilletId != Guid.Empty);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.RefreshViewVectorRequested += OnRefreshViewVectorRequested;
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
                if (_activePreTrimParents.TryGetValue(id, out var oldCurve))
                {
                    oldCurve.Dispose();
                    _activePreTrimParents.Remove(id);
                }
            }

            Recompute(syncLiveDocument: true);
        }
    }

    /// <summary>
    /// Starts a new singleton interactive Curve Fillet session (cancelling any previously active session).
    /// </summary>
    public static void Start(
        RhinoDoc doc,
        CurveFilletDefinition initialDefinition,
        Guid existingFilletId = default,
        FreeformCurveFilletDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);

        ActiveSessionManager.CancelActiveSession();

        var session = new CurveFilletEditSession(doc, initialDefinition, existingFilletId, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        CurveFilletHistoryHandler.ActiveEditedFilletId = existingFilletId;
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

        if (_previewHelper.LivePreviewId != Guid.Empty && objectId == _previewHelper.LivePreviewId)
            return true;
        if (_existingFilletId != Guid.Empty && objectId == _existingFilletId)
            return true;

        return _definition.ReferencesObject(objectId);
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting || _previewHelper.IsMutating)
            return;

        if (_previewHelper.LivePreviewId != Guid.Empty && _doc.Objects.FindId(_previewHelper.LivePreviewId) is null)
        {
            _previewHelper.ClearTrackedId();
            RhinoApp.WriteLine("FreeformCurveFillet: Active preview was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (_existingFilletId != Guid.Empty && _doc.Objects.FindId(_existingFilletId) is null)
        {
            RhinoApp.WriteLine("FreeformCurveFillet: Original fillet curve was deleted; session closed.");
            CancelAndClose();
            return;
        }

        if (!CurveFilletSolveService.CanSolve(_doc, _definition, out string? missingReason))
        {
            RhinoApp.WriteLine($"FreeformCurveFillet: {missingReason ?? "Referenced parent curve was deleted"}; session closed.");
            CancelAndClose();
        }
    }

    private void OnDialogParametersChanged(CurveFilletDefinition updated)
    {
        bool geomChanged = _definition.Parameters != updated.Parameters;
        bool combChanged = _definition.ShowCurvatureComb != updated.ShowCurvatureComb
            || _definition.CombDensity != updated.CombDensity;
        bool trimChanged = _definition.TrimSide1 != updated.TrimSide1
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

        if (combChanged)
        {
            Recompute(syncLiveDocument: false);
            return;
        }

        _dialog.UpdateDiagnostics(_currentOutput, null, _doc.ModelAbsoluteTolerance);
        _doc.Views.Redraw();
    }

    private void OnDialogSliderDragging(CurveFilletDefinition updated)
    {
        bool geomChanged = _definition.Parameters != updated.Parameters;

        _definition = updated;
        _conduit.Definition = _definition;

        if (!geomChanged)
        {
            _doc.Views.Redraw();
            return;
        }

        ApplyThrottledDragUpdate();
    }

    private void OnRefreshViewVectorRequested()
    {
        if (_closed || _isCommitting)
            return;

        if (!AlignVectorHelper.TryCaptureActiveViewDirection(_doc, out Vec3 viewDir))
            return;

        _definition.Parameters = _definition.Parameters with
        {
            PlaneMode = CurveFilletPlaneMode.Specify,
            PlaneVector = _definition.Parameters.PlaneVector with
            {
                Mode = AlignVectorMode.View,
                SavedViewDirection = viewDir
            },
            IsManipVector = false
        };

        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, new Vector3d(viewDir.X, viewDir.Y, viewDir.Z));
        _undoStack.Push(_definition);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnPickVectorRequested()
    {
        if (_closed || _isCommitting)
            return;

        _mouseCallback.Enabled = false;
        try
        {
            if (!AlignVectorHelper.TryPickDirectionInteractive(_doc, out Vector3d pickedDir))
                return;

            _definition.Parameters = _definition.Parameters with
            {
                PlaneMode = CurveFilletPlaneMode.Specify,
                PlaneVector = _definition.Parameters.PlaneVector with
                {
                    Mode = AlignVectorMode.Picked,
                    CustomDirection = new Vec3(pickedDir.X, pickedDir.Y, pickedDir.Z)
                },
                IsManipVector = false
            };

            _conduit.Definition = _definition;
            _dialog.SyncFromDefinition(_definition, pickedDir);
            _undoStack.Push(_definition);
            UpdateUndoRedoButtons();
            Recompute(syncLiveDocument: true);
        }
        finally
        {
            if (!_closed && !_isCommitting)
                _mouseCallback.Enabled = true;
        }
    }

    private void OnInlineSizeEditRequested(System.Drawing.Point viewportPt)
    {
        if (_closed || _isCommitting)
            return;

        double currentValue = CurveFilletMouseCallback.GetPrimarySizeValue(_definition.Parameters);
        string title = "Curve Fillet Size";

        double? edited = ShowInlineNumericPopup(title, currentValue);
        if (!edited.HasValue || _closed || _isCommitting)
            return;

        _definition.Parameters = CurveFilletMouseCallback.SetPrimarySizeValue(_definition.Parameters, edited.Value);
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _currentOutput?.FilletPlaneNormal);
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

    private void OnViewportHandleEdited(CurveFilletDefinition updated, bool isDrag)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _currentOutput?.FilletPlaneNormal);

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
        if (_dragThrottle.ElapsedMilliseconds < DragThrottleMs)
        {
            _pendingReleaseRecompute = true;
            return;
        }

        _dragThrottle.Restart();
        _pendingReleaseRecompute = false;
        Recompute(syncLiveDocument: true);
    }

    private void OnDragCompleted()
    {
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

    private void ApplyHistoryDefinition(CurveFilletDefinition target)
    {
        _pendingReleaseRecompute = false;
        _definition.Parameters = target.Parameters with { };
        _definition.Side1PickParamT = target.Side1PickParamT;
        _definition.Side2PickParamT = target.Side2PickParamT;
        _definition.TrimSide1 = target.TrimSide1;
        _definition.TrimSide2 = target.TrimSide2;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _currentOutput?.FilletPlaneNormal);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        FreeformBlendPlugin.Instance?.ResetCurveFilletUserPreferences();

        _definition.Parameters = new CurveFilletParameters();
        _definition.Side1PickParamT = _initialDefinition.Side1PickParamT;
        _definition.Side2PickParamT = _initialDefinition.Side2PickParamT;
        _definition.TrimSide1 = false;
        _definition.TrimSide2 = false;
        _definition.ShowCurvatureComb = false;
        _definition.CombDensity = 32;
        _definition.CombScale = 1.0;
        _definition.ShowControlPolygon = true;
        _definition.ShowContinuityLabels = true;
        _definition.G2Metric = G2MetricMode.AliasNormalized;
        _definition.DragSensitivity = 0.0;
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
        var focusedStepper = _dialog.GetFocusedNumericStepper();

        _currentOutput?.Dispose();
        _currentOutput = null;

        bool solved = CurveFilletSolveService.TrySolve(
            _doc,
            _definition,
            out var output,
            out string? error,
            parentCurveOverrides: _activePreTrimParents.Count > 0 ? _activePreTrimParents : null,
            viewport: _doc.Views.ActiveView?.ActiveViewport,
            preferSavedViewDirection: false)
            && output is not null;

        if (solved && output is not null)
        {
            _currentOutput = output;

            if (syncLiveDocument)
            {
                bool liveSynced = _previewHelper.SyncCurve(
                    _doc,
                    output.Curve,
                    originalObjectId: _existingFilletId,
                    inheritParentIds: _definition.GetDistinctParentIds());
                _conduit.HasLiveDocumentObject = liveSynced;
            }

            SyncHiddenTrimParents(output);
            _conduit.Definition = _definition;
            _conduit.Output = output;
            _dialog.UpdateDiagnostics(output, null, _doc.ModelAbsoluteTolerance);
        }
        else
        {
            output?.Dispose();
            _conduit.Output = null;
            _conduit.HiddenTrimParentIds.Clear();
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObject = false;
            }
            _dialog.UpdateDiagnostics(null, error ?? "Curve Fillet solver failed to evaluate.", _doc.ModelAbsoluteTolerance);
        }

        _doc.Views.Redraw();
        if (focusedStepper is not null)
            _dialog.RestoreNumericStepperFocus(focusedStepper);
    }

    private void SyncHiddenTrimParents(RhinoCurveFilletOutput output)
    {
        _conduit.HiddenTrimParentIds.Clear();

        // Hide original parent curve in the viewport when live trim preview is active,
        // or when Query Edit has a restored pre-trim snapshot (so the conduit shows the untrimmed curve).
        if (_definition.CanTrimSide1 &&
            ((_definition.TrimSide1 && output.Side1TrimmedPreview is not null) ||
             _activePreTrimParents.ContainsKey(_definition.Side1Anchor.ObjectId)))
        {
            _conduit.HiddenTrimParentIds.Add(_definition.Side1Anchor.ObjectId);
        }

        if (_definition.CanTrimSide2 &&
            ((_definition.TrimSide2 && output.Side2TrimmedPreview is not null) ||
             _activePreTrimParents.ContainsKey(_definition.Side2Anchor.ObjectId)))
        {
            _conduit.HiddenTrimParentIds.Add(_definition.Side2Anchor.ObjectId);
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

        if (_currentOutput is null || _currentOutput.Curve is null)
        {
            RhinoApp.WriteLine("FreeformCurveFillet: Cannot commit because the Curve Fillet failed to solve.");
            return;
        }

        _isCommitting = true;
        _deleteWatcher.Stop();
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;

        // Capture active camera view direction when PlaneMode == Specify & View so History replay is deterministic.
        if (_definition.Parameters.PlaneMode == CurveFilletPlaneMode.Specify &&
            _definition.Parameters.PlaneVector.Mode == AlignVectorMode.View &&
            !_definition.Parameters.IsManipVector &&
            AlignVectorHelper.TryCaptureActiveViewDirection(_doc, out Vec3 viewDir))
        {
            _definition.Parameters = _definition.Parameters with
            {
                PlaneVector = _definition.Parameters.PlaneVector with { SavedViewDirection = viewDir }
            };
        }

        var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);
        _conduit.HiddenTrimParentIds.Clear();

        bool isEditMode = _existingFilletId != Guid.Empty;
        string undoLabel = isEditMode ? "FreeformCurveFilletEdit" : "FreeformCurveFillet";
        uint undoSerial = _doc.BeginUndoRecord(undoLabel);

        try
        {
            // 1. Apply non-destructive free-curve trimming or pre-trim restoration inside the single UndoRecord.
            ApplyParentCurveTrimAndRestoreOnCommit();

            // 2. Commit the fillet curve and metadata.
            using var commitCurve = _currentOutput.Curve.DuplicateCurve();
            using var nativeHistory = _definition.AutoUpdateHistory
                ? CurveFilletHistoryHandler.BuildCurveFilletHistoryRecord(_doc, _definition)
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
                    if (_doc.Objects.Replace(targetRef, commitCurve))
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
                    ? _doc.Objects.AddCurve(commitCurve, attrs, nativeHistory, reference: false)
                    : _doc.Objects.AddCurve(commitCurve, attrs);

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

            CurveFilletHistoryHandler.RecordSelfWrittenParents(_doc, _definition);
            WriteCommitSummary();
        }
        finally
        {
            if (undoSerial > 0)
                _doc.EndUndoRecord(undoSerial);
        }

        if (isEditMode)
            FreeformBlendPlugin.Instance?.SaveCurveFilletControlOptionsPreferences(_definition);
        else
            FreeformBlendPlugin.Instance?.SaveCurveFilletUserPreferences(_definition, markToolOptionsSaved: true);

        Cleanup();
        _dialog.Close();
    }

    private void ApplyParentCurveTrimAndRestoreOnCommit()
    {
        if (_currentOutput is null)
            return;

        // First, restore any previously trimmed side that the user unchecked in Query Edit.
        if (!_definition.TrimSide1 && _definition.Side1PreTrim is not null)
        {
            CurveFilletHistoryHandler.TryRestorePreTrimParent(_doc, _definition.Side1PreTrim);
            _definition.Side1PreTrim.Dispose();
            _definition.Side1PreTrim = null;
        }

        if (!_definition.TrimSide2 && _definition.Side2PreTrim is not null)
        {
            CurveFilletHistoryHandler.TryRestorePreTrimParent(_doc, _definition.Side2PreTrim);
            _definition.Side2PreTrim.Dispose();
            _definition.Side2PreTrim = null;
        }

        // Next, apply active free-curve trims/extensions and update PreTrimCurveSnapshots.
        if ((_definition.TrimSide1 && _definition.CanTrimSide1) ||
            (_definition.TrimSide2 && _definition.CanTrimSide2))
        {
            BlendHistoryManager.RunWithoutDirtyTracking(() =>
                CurveFilletHistoryHandler.RunWithNativeHistoryUpdatePaused(() =>
                    CurveFilletHistoryHandler.SyncParentTrimsForHistory(
                        _doc,
                        _definition,
                        _currentOutput,
                        preTrimOverrides: _activePreTrimParents.Count > 0 ? _activePreTrimParents : null)));
        }
    }

    private void WriteCommitSummary()
    {
        if (_currentOutput is not { } outp)
            return;

        var p = _definition.Parameters;
        int spans = System.Math.Max(1, outp.EffectiveSpans);
        string spanLabel = spans > 1 ? $"{spans}-Span" : "Single-Span";
        int cvCount = outp.ControlPoints.Length > 0 ? outp.ControlPoints.Length : (outp.EffectiveDegree + 1);
        string centerR = double.IsFinite(outp.MeasuredCenterRadius) && outp.MeasuredCenterRadius < 1e7
            ? $"{outp.MeasuredCenterRadius:F3}"
            : "inf";
        string minR = double.IsFinite(outp.MeasuredMinRadius) && outp.MeasuredMinRadius > 0.0 && outp.MeasuredMinRadius < 1e7
            ? $"{outp.MeasuredMinRadius:F3}"
            : "inf";
        RhinoApp.WriteLine(
            $"FreeformCurveFillet [{p.ConstructionType} / {p.SectionType}] " +
            $"{spanLabel} Deg {outp.EffectiveDegree} ({cvCount} CVs) | " +
            $"CenterR={centerR} | MinR={minR} | FF={outp.EffectiveFormFactor:F2} | " +
            $"S1(G0={outp.Metrics.Side1.PositionError:F4}, G1={outp.Metrics.Side1.TangentAngleDeg:F3}°) " +
            $"S2(G0={outp.Metrics.Side2.PositionError:F4}, G1={outp.Metrics.Side2.TangentAngleDeg:F3}°)");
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
        _conduit.HiddenTrimParentIds.Clear();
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

        foreach (var c in _activePreTrimParents.Values)
            c.Dispose();
        _activePreTrimParents.Clear();

        if (CurveFilletHistoryHandler.ActiveEditedFilletId == _existingFilletId)
            CurveFilletHistoryHandler.ActiveEditedFilletId = Guid.Empty;
        ActiveSessionManager.Unregister(this);

        if (!_documentClosing)
        {
            try { _doc.Views.Redraw(); }
            catch { /* Document views may no longer be available during shutdown. */ }
        }
    }

    public void Dispose() => Cleanup();
}
