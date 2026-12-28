using System;
using System.Collections.Generic;
using Eto.Forms;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.PlanarizeCurve;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Alias 2026-style Curve Planarize session:
/// - Displays green Proxy original curves/hulls and cyan/orange live planarized previews
/// - Supports Best (with optional Lock Ends), View, and active Rhino CPlane modes
/// - Provides 64-step in-session Undo/Redo for parameters
/// - Commits all curves atomically inside a single Rhino <c>BeginUndoRecord("FreeformCurvePlanarize")</c>
/// </summary>
public sealed class CurvePlanarizeEditSession : IInteractiveToolSession, IDisposable
{
    private readonly RhinoDoc _doc;
    private readonly CurvePlanarizeSolveService _solveService;
    private readonly CurvePlanarizeDisplayConduit _conduit;
    private readonly CurvePlanarizeMouseCallback _mouseCallback;
    private readonly FreeformCurvePlanarizeDialog _dialog;
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<CurvePlanarizeParameters> _undoStack = new(64);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;

    private CurvePlanarizeParameters _parameters;
    private Vec3 _activeViewDirection = Vec3.ZAxis;
    private PlanarizePlane _activeCPlane = new(Vec3.Zero, Vec3.ZAxis);
    private CurvePlanarizeSolveOutput? _currentOutput;
    private bool _isCommitting;
    private bool _closed;

    private CurvePlanarizeEditSession(
        RhinoDoc doc,
        CurvePlanarizeSolveService solveService,
        CurvePlanarizeParameters initialParameters,
        FreeformCurvePlanarizeDialog? existingDialog = null)
    {
        _doc = doc;
        _solveService = solveService;
        _parameters = initialParameters;

        CaptureActiveViewportState(doc.Views.ActiveView);

        _conduit = new CurvePlanarizeDisplayConduit
        {
            OriginalTargets = _solveService.Targets,
            Parameters = _parameters
        };

        _mouseCallback = new CurvePlanarizeMouseCallback(CommitAndClose);

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
        }
        else
        {
            _dialog = new FreeformCurvePlanarizeDialog(_parameters);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.GoRequested += CommitAndClose;
        _dialog.Closed += (_, _) => Cleanup();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting,
            isRelevantObject: id => _solveService.ContainsObjectId(id),
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => false;
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting && _solveService.Targets.Count > 0
            ? _solveService.Targets[0].ObjectId
            : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        // Curve Planarize is a history-free In-Place / Copy tool.
    }

    public static void Start(
        RhinoDoc doc,
        CurvePlanarizeSolveService solveService,
        CurvePlanarizeParameters initialParameters,
        FreeformCurvePlanarizeDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(solveService);
        ArgumentNullException.ThrowIfNull(initialParameters);

        ActiveSessionManager.CancelActiveSession();

        var session = new CurvePlanarizeEditSession(doc, solveService, initialParameters, existingDialog);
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
        Recompute();
        if (!_dialog.Visible)
            _dialog.Show();
    }

    private void OnDialogParametersChanged(CurvePlanarizeParameters nextParams)
    {
        if (_closed || _isCommitting)
            return;

        if (nextParams.PlaneMode is CurvePlanarizePlaneMode.View or CurvePlanarizePlaneMode.CPlane)
            CaptureActiveViewportState(_doc.Views.ActiveView);

        _parameters = nextParams;
        _undoStack.Push(_parameters);
        Recompute();
    }

    private void OnSessionUndoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryUndo(out var prev) || prev is null)
            return;

        _parameters = prev;
        Recompute();
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || !_undoStack.TryRedo(out var next) || next is null)
            return;

        _parameters = next;
        Recompute();
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        _parameters = CurvePlanarizeParameters.Default;
        CaptureActiveViewportState(_doc.Views.ActiveView);
        _undoStack.Push(_parameters);
        Recompute();
    }

    private void Recompute()
    {
        if (_closed)
            return;

        _currentOutput?.Dispose();
        _currentOutput = null;

        _solveService.TrySolve(
            _parameters,
            _activeViewDirection,
            _activeCPlane,
            out _currentOutput,
            buildPreviewCurves: true);

        _conduit.OriginalTargets = _solveService.Targets;
        _conduit.Parameters = _parameters;
        _conduit.CurrentOutput = _currentOutput;
        UpdateHiddenOriginals();

        _dialog.SyncState(
            _parameters,
            _solveService.Targets.Count,
            _currentOutput,
            _undoStack.CanUndo,
            _undoStack.CanRedo);

        _doc.Views.Redraw();
    }

    private void UpdateHiddenOriginals()
    {
        _conduit.HiddenOriginalObjectIds.Clear();

        if (_parameters.KeepOriginals || _currentOutput is not { Success: true })
            return;

        for (int i = 0; i < _currentOutput.Targets.Count; i++)
        {
            var tOut = _currentOutput.Targets[i];
            if (!tOut.Target.IsSurfaceEdge && tOut.CoreResult.WasModified)
                _conduit.HiddenOriginalObjectIds.Add(tOut.Target.ObjectId);
        }
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

        _isCommitting = true;
        try
        {
            FreeformBlendPlugin.Instance?.SaveCurvePlanarizePreferences(_parameters);

            var output = _currentOutput;
            if (output is { Success: true })
            {
                _conduit.HiddenOriginalObjectIds.Clear();

                uint undoSerial = _doc.BeginUndoRecord("FreeformCurvePlanarize");
                int replacedCount = 0;
                int createdCount = 0;
                try
                {
                    for (int i = 0; i < output.Targets.Count; i++)
                    {
                        var tOut = output.Targets[i];
                        var target = tOut.Target;
                        bool createNew = target.IsSurfaceEdge || _parameters.KeepOriginals;

                        if (!createNew && !tOut.CoreResult.WasModified)
                            continue;

                        if (createNew && !target.IsSurfaceEdge && !tOut.CoreResult.WasModified)
                            continue;

                        using NurbsCurve finalCurve = CurvePlanarizeGeometryBridge.BuildPlanarizedCurve(tOut.CoreResult.Curve);

                        if (createNew)
                        {
                            Guid newId = _doc.Objects.AddCurve(finalCurve, target.SourceAttributes);
                            if (newId != Guid.Empty)
                                createdCount++;
                        }
                        else
                        {
                            var rhObj = _doc.Objects.FindId(target.ObjectId);
                            if (rhObj is null || rhObj.IsDeleted)
                                continue;

                            using var objRef = new ObjRef(_doc, target.ObjectId);
                            if (_doc.Objects.Replace(objRef, finalCurve))
                                replacedCount++;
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
                        $"FreeformCurvePlanarize: Replaced {replacedCount}, created {createdCount} curve(s) (Max CV move: {output.CoreResult?.MaxCvDisplacement:F4}).");
                }
            }
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformCurvePlanarize commit error: {ex.Message}");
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

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _isCommitting)
            return;

        for (int i = 0; i < _solveService.Targets.Count; i++)
        {
            var rhObj = _doc.Objects.FindId(_solveService.Targets[i].ObjectId);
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
            Cleanup();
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

    private void CaptureActiveViewportState(RhinoView? view)
    {
        if (view?.ActiveViewport is not { } vp)
            return;

        Vector3d dir = vp.CameraDirection;
        if (dir.IsValid && dir.Unitize())
            _activeViewDirection = new Vec3(dir.X, dir.Y, dir.Z);

        Plane cp = vp.ConstructionPlane();
        if (cp.IsValid)
        {
            Vector3d zAxis = cp.ZAxis;
            if (zAxis.IsValid && zAxis.Unitize())
            {
                _activeCPlane = new PlanarizePlane(
                    new Vec3(cp.OriginX, cp.OriginY, cp.OriginZ),
                    new Vec3(zAxis.X, zAxis.Y, zAxis.Z));
            }
        }
    }

    public void Dispose() => Cleanup();
}
