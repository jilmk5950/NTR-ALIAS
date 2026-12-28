using System;
using System.Collections.Generic;
using Eto.Forms;
using FreeformBlend.Core.TrimConvert;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a lightweight, non-history live interactive Alias 2026-style Trim Convert session:
/// - Displays real Rhino Brep previews via <see cref="MultiLivePreviewHelper"/> (inheriting Zebra/EMap)
/// - Hosts <see cref="FreeformTrimConvertDialog"/> and <see cref="TrimConvertDisplayConduit"/>
/// - Provides 64-step in-session Undo/Redo for parameters
/// - Commits atomically inside a single Rhino <c>BeginUndoRecord("FreeformTrimConvert")</c>
/// </summary>
public sealed class TrimConvertEditSession : IInteractiveToolSession, IDisposable
{
    private readonly RhinoDoc _doc;
    private readonly TrimConvertSolveService _solveService;
    private readonly TrimConvertDisplayConduit _conduit;
    private readonly TrimConvertMouseCallback _mouseCallback;
    private readonly FreeformTrimConvertDialog _dialog;
    private readonly MultiLivePreviewHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<TrimConvertParameters> _undoStack = new(64);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;

    private TrimConvertParameters _parameters;
    private TrimConvertSolveOutput? _currentOutput;
    private bool _isCommitting;
    private bool _documentClosing;
    private bool _closed;

    private TrimConvertEditSession(
        RhinoDoc doc,
        TrimConvertSolveService solveService,
        TrimConvertParameters initialParameters,
        FreeformTrimConvertDialog? existingDialog = null)
    {
        _doc = doc;
        _solveService = solveService;
        _parameters = initialParameters;

        _conduit = new TrimConvertDisplayConduit
        {
            Parameters = _parameters,
            DocTolerance = _doc.ModelAbsoluteTolerance
        };
        _mouseCallback = new TrimConvertMouseCallback(CommitAndClose);

        for (int i = 0; i < _solveService.Targets.Count; i++)
        {
            ResolvedTrimFaceTarget t = _solveService.Targets[i];
            if (!t.IsPolysurfaceSubFace && t.ObjectId != Guid.Empty)
                _conduit.HiddenOriginalObjectIds.Add(t.ObjectId);
        }

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
        }
        else
        {
            _dialog = new FreeformTrimConvertDialog(_parameters);
        }

        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.AutoFitRequested += OnAutoFitRequested;
        _dialog.SwitchUvRequested += OnSwitchUvRequested;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.GoRequested += CommitAndClose;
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
        !_closed && !_isCommitting && _solveService.Targets.Count > 0
            ? _solveService.Targets[0].ObjectId
            : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        // Trim Convert is a lightweight history-free tool.
    }

    public static void Start(
        RhinoDoc doc,
        TrimConvertSolveService solveService,
        TrimConvertParameters initialParameters,
        FreeformTrimConvertDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(solveService);
        ArgumentNullException.ThrowIfNull(initialParameters);

        ActiveSessionManager.CancelActiveSession();

        var session = new TrimConvertEditSession(doc, solveService, initialParameters, existingDialog);
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
    }

    private void Begin()
    {
        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;

        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;
        _deleteWatcher.Start();

        _undoStack.Reset(_parameters);
        Recompute(syncLiveDocument: true);
        if (!_dialog.Visible)
            _dialog.Show();
    }

    private void OnDialogParametersChanged(TrimConvertParameters nextParams)
    {
        if (_closed || _isCommitting)
            return;

        bool geometryChanged =
            nextParams.EffectiveUDegree != _parameters.EffectiveUDegree ||
            nextParams.EffectiveVDegree != _parameters.EffectiveVDegree ||
            nextParams.EffectiveUSpans != _parameters.EffectiveUSpans ||
            nextParams.EffectiveVSpans != _parameters.EffectiveVSpans ||
            nextParams.SwitchUV != _parameters.SwitchUV ||
            nextParams.HullMode != _parameters.HullMode;

        _parameters = nextParams;
        _conduit.Parameters = _parameters;

        if (geometryChanged)
        {
            _undoStack.Push(_parameters);
            Recompute(syncLiveDocument: true);
            return;
        }

        _dialog.SyncState(
            _parameters,
            _solveService.Targets.Count,
            _currentOutput,
            _doc.ModelAbsoluteTolerance,
            _undoStack.CanUndo,
            _undoStack.CanRedo);
        _doc.Views.Redraw();
    }

    private void OnAutoFitRequested()
    {
        if (_closed || _isCommitting)
            return;

        var (uDeg, uSp, vDeg, vSp) = _solveService.ComputeAutoFit(_doc.ModelAbsoluteTolerance, _parameters.SwitchUV, _parameters.HullMode);
        _parameters = _parameters with
        {
            UDegree = uDeg,
            USpans = uSp,
            VDegree = vDeg,
            VSpans = vSp
        };
        _undoStack.Push(_parameters);
        Recompute(syncLiveDocument: true);
    }

    private void OnSwitchUvRequested()
    {
        if (_closed || _isCommitting)
            return;

        _parameters = _parameters with
        {
            SwitchUV = !_parameters.SwitchUV,
            UDegree = _parameters.EffectiveVDegree,
            VDegree = _parameters.EffectiveUDegree,
            USpans = _parameters.EffectiveVSpans,
            VSpans = _parameters.EffectiveUSpans
        };
        _undoStack.Push(_parameters);
        Recompute(syncLiveDocument: true);
    }

    private void OnSessionUndoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryUndo(out TrimConvertParameters? prev) || prev is null)
            return;

        _parameters = prev;
        Recompute(syncLiveDocument: true);
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryRedo(out TrimConvertParameters? next) || next is null)
            return;

        _parameters = next;
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        var (uDeg, uSp, vDeg, vSp) = _solveService.ComputeAutoFit(_doc.ModelAbsoluteTolerance, switchUV: false, TrimConvertHullMode.Smooth);
        _parameters = TrimConvertParameters.Default with
        {
            UDegree = uDeg,
            USpans = uSp,
            VDegree = vDeg,
            VSpans = vSp,
            SwitchUV = false
        };
        _undoStack.Push(_parameters);
        Recompute(syncLiveDocument: true);
    }

    private void Recompute(bool syncLiveDocument)
    {
        if (_closed)
            return;

        var focusedStepper = _dialog.GetFocusedNumericStepper();

        _currentOutput?.Dispose();
        _currentOutput = null;

        bool ok = _solveService.TrySolve(_parameters, _doc.ModelAbsoluteTolerance, out TrimConvertSolveOutput? output, out string error)
                  && output is not null;

        if (ok && output is not null)
        {
            _currentOutput = output;

            if (syncLiveDocument)
            {
                var breps = new List<Brep>(output.Targets.Count);
                var origIds = new List<Guid>(output.Targets.Count);
                for (int i = 0; i < output.Targets.Count; i++)
                {
                    breps.Add(output.Targets[i].ConvertedBrep);
                    origIds.Add(output.Targets[i].Target.ObjectId);
                }

                bool synced = _previewHelper.SyncBreps(_doc, breps, originalObjectIds: origIds);
                _conduit.HasLiveDocumentObjects = synced;
            }

            _conduit.Parameters = _parameters;
            _conduit.CurrentOutput = output;
            _conduit.DocTolerance = _doc.ModelAbsoluteTolerance;
            _dialog.SyncState(_parameters, _solveService.Targets.Count, output, _doc.ModelAbsoluteTolerance, _undoStack.CanUndo, _undoStack.CanRedo);
        }
        else
        {
            output?.Dispose();
            _conduit.CurrentOutput = null;
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObjects = false;
            }

            using var failOut = new TrimConvertSolveOutput
            {
                Targets = new List<TrimConvertTargetOutput>(),
                Success = false,
                ErrorMessage = error,
                AllPolysurfaceSubFaces = _solveService.AllPolysurfaceSubFaces,
                AnyPolysurfaceSubFace = _solveService.AnyPolysurfaceSubFace
            };
            _dialog.SyncState(_parameters, _solveService.Targets.Count, failOut, _doc.ModelAbsoluteTolerance, _undoStack.CanUndo, _undoStack.CanRedo);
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
            if (_currentOutput is not { Success: true } || _currentOutput.Targets.Count == 0)
            {
                RhinoApp.WriteLine("FreeformTrimConvert: Cannot commit because no valid converted surface was solved.");
                _isCommitting = false;
                return;
            }

            var preservedModes = _previewHelper.CaptureModesAndRemove(_doc);
            _conduit.HasLiveDocumentObjects = false;
            _conduit.HiddenOriginalObjectIds.Clear();

            FreeformBlendPlugin.Instance?.SaveTrimConvertPreferences(_parameters);

            uint undoSerial = _doc.BeginUndoRecord("FreeformTrimConvert");
            int replacedCount = 0;
            int createdCount = 0;
            try
            {
                for (int i = 0; i < _currentOutput.Targets.Count; i++)
                {
                    TrimConvertTargetOutput tOut = _currentOutput.Targets[i];
                    ResolvedTrimFaceTarget target = tOut.Target;
                    bool createNew = target.IsPolysurfaceSubFace || _parameters.KeepOriginals;

                    if (createNew)
                    {
                        using ObjectAttributes attrs = target.SourceAttributes.Duplicate();
                        attrs.ObjectId = Guid.Empty;
                        attrs.UserDictionary.Clear();
                        attrs.Visible = true;

                        Guid newId = _doc.Objects.AddBrep(tOut.ConvertedBrep, attrs);
                        if (newId != Guid.Empty)
                        {
                            createdCount++;
                            if (preservedModes.Count > 0)
                                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, newId, preservedModes);
                        }
                    }
                    else
                    {
                        RhinoObject? rhObj = _doc.Objects.FindId(target.ObjectId);
                        if (rhObj is null || rhObj.IsDeleted)
                            continue;

                        using var objRef = new ObjRef(_doc, target.ObjectId);
                        if (_doc.Objects.Replace(objRef, tOut.ConvertedBrep))
                        {
                            replacedCount++;
                            if (preservedModes.Count > 0)
                                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, target.ObjectId, preservedModes);
                        }
                    }
                }
            }
            finally
            {
                if (undoSerial > 0)
                    _doc.EndUndoRecord(undoSerial);
            }

            if (replacedCount > 0 || createdCount > 0)
            {
                RhinoApp.WriteLine(
                    $"FreeformTrimConvert: Replaced {replacedCount}, created {createdCount} surface(s) " +
                    $"(Srf Max: {_currentOutput.OverallMaxSurfaceDeviation:F4}, Edge Max: {_currentOutput.OverallMaxEdgeDeviation:F4}).");
            }
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformTrimConvert commit error: {ex.Message}");
        }
        finally
        {
            Cleanup();
            _doc.Views.Redraw();
        }
    }

    private void CancelAndClose()
    {
        if (_closed)
            return;

        if (!_documentClosing)
            _previewHelper.Remove(_doc);

        Cleanup();
        _doc.Views.Redraw();
    }

    private void Cleanup()
    {
        if (_closed)
            return;
        _closed = true;

        ActiveSessionManager.Unregister(this);

        RhinoDoc.CloseDocument -= OnDocumentClosed;
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;
        _deleteWatcher.Dispose();

        _conduit.Enabled = false;
        _mouseCallback.Enabled = false;
        _conduit.HiddenOriginalObjectIds.Clear();

        if (!_documentClosing)
            _previewHelper.Remove(_doc);

        _currentOutput?.Dispose();
        _currentOutput = null;

        try
        {
            if (_dialog.Visible)
                _dialog.Close();
            _dialog.Dispose();
        }
        catch
        {
            // Ignore disposal race during window closing.
        }

        _solveService.Dispose();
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

        return _solveService.ContainsObjectId(objectId);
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
                CancelAndClose();
                return;
            }
        }

        for (int i = 0; i < _solveService.Targets.Count; i++)
        {
            RhinoObject? rhObj = _doc.Objects.FindId(_solveService.Targets[i].ObjectId);
            if (rhObj is null || rhObj.IsDeleted)
            {
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDocumentClosed(object? sender, DocumentEventArgs e)
    {
        if (e.DocumentSerialNumber == _doc.RuntimeSerialNumber)
        {
            _documentClosing = true;
            Cleanup();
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

    public void Dispose() => Cleanup();
}
