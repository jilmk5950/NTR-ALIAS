using System;
using System.Collections.Generic;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.SymmetricModeling;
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
/// Coordinates a non-blocking interactive <c>FreeformSymmetricModeling</c> / <c>FreeformSymmetricModelingEdit</c>
/// session for one or more open NURBS curves and/or single-face NURBS surfaces:
/// - Supports World XZ/YZ/XY, CPlane, interactive 2-Point Axis (with live rubber-band plane preview),
///   interactive 3-Point Plane, and Picked Existing Planar Surface (with live parent tracking)
/// - Multi-object live preview via <see cref="LivePreviewObjectHelper"/>
/// - 64-step Undo/Redo, single-UndoRecord atomic commit, and Remove Symmetry in Edit mode.
/// </summary>
public sealed class SymmetricModelingSession : IInteractiveToolSession, IDisposable
{
    private readonly record struct UndoSnapshot(
        SymmetricModelingParameters Parameters,
        Guid PlaneObjectId,
        int PlaneFaceIndex);

    private readonly RhinoDoc _doc;
    private readonly bool _isEditMode;
    private readonly SymmetricModelingDefinition _initialDefinition;
    private readonly SymmetricModelingSolveService _solveService;
    private readonly SymmetricModelingDisplayConduit _conduit;
    private readonly SymmetricModelingMouseCallback _mouseCallback;
    private readonly FreeformSymmetricModelingDialog _dialog;
    private readonly Dictionary<Guid, LivePreviewObjectHelper> _previewHelpers = new();
    private readonly SessionUndoStack<UndoSnapshot> _undoStack = new(64);
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;

    private SymmetricModelingDefinition _definition;
    private SymmetricModelingBatchOutput? _currentOutput;
    private bool _isCommitting;
    private bool _isPickingPlane;
    private bool _documentClosing;
    private bool _closed;

    private SymmetricModelingSession(
        RhinoDoc doc,
        SymmetricModelingDefinition initialDefinition,
        SymmetricModelingSolveService solveService,
        bool isEditMode,
        FreeformSymmetricModelingDialog? existingDialog = null)
    {
        _doc = doc;
        _isEditMode = isEditMode;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();
        _solveService = solveService;

        _conduit = new SymmetricModelingDisplayConduit
        {
            Parameters = _definition.Parameters,
            ShowSymmetryPlane = _definition.ShowSymmetryPlane,
            ShowControlHull = _definition.ShowControlHull,
            ShowOriginalGhost = _definition.ShowOriginalGhost
        };

        foreach (var target in _solveService.Targets)
        {
            _previewHelpers[target.ObjectId] = new LivePreviewObjectHelper();
            _conduit.HiddenOriginalObjectIds.Add(target.ObjectId);
        }

        _mouseCallback = new SymmetricModelingMouseCallback(
            _conduit,
            OnFlipMasterSideRequested,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.UpdateHasAnySurface(_solveService.HasAnySurface);
        }
        else
        {
            _dialog = new FreeformSymmetricModelingDialog(
                _definition,
                hasAnySurface: _solveService.HasAnySurface,
                isEditMode: _isEditMode);
        }

        _dialog.OptionsChanged += OnDialogOptionsChanged;
        _dialog.PickTwoPointsRequested += OnPickTwoPointsRequested;
        _dialog.PickThreePointsRequested += OnPickThreePointsRequested;
        _dialog.PickPlaneRequested += OnPickExistingPlaneRequested;
        _dialog.FlipMasterSideRequested += OnFlipMasterSideRequested;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.RemoveSymmetryRequested += RemoveSymmetryAndClose;
        _dialog.RevertRequested += CancelAndClose;
        _dialog.ApplyRequested += CommitAndClose;
        _dialog.Closed += (_, _) => Cleanup();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting || IsAnyPreviewMutating(),
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && IsAnyPreviewMutating();
    Guid IInteractiveToolSession.ActiveEditedObjectId =>
        !_closed && !_isCommitting && _solveService.Targets.Count == 1
            ? _solveService.Targets[0].ObjectId
            : Guid.Empty;

    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();

    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        if (_closed || _isCommitting || _doc.RuntimeSerialNumber != docSerial)
            return;

        if (_definition.ReferencesAnyParent(changedIds))
        {
            if (SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(_doc, _definition.PlaneObjectId, _definition.PlaneFaceIndex, out var livePlane))
            {
                _definition.Parameters = _definition.Parameters with { CustomPlane = livePlane };
            }
            Recompute();
        }
    }

    public static void Start(
        RhinoDoc doc,
        SymmetricModelingDefinition initialDefinition,
        SymmetricModelingSolveService solveService,
        bool isEditMode = false,
        FreeformSymmetricModelingDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);
        ArgumentNullException.ThrowIfNull(solveService);

        ActiveSessionManager.CancelActiveSession();

        var session = new SymmetricModelingSession(doc, initialDefinition, solveService, isEditMode, existingDialog);
        ActiveSessionManager.RegisterActive(session);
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

        Recompute();
        PushUndoSnapshot();
        _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
        if (!_dialog.Visible)
            _dialog.Show();
    }

    private void Recompute()
    {
        if (_closed)
            return;

        _currentOutput?.Dispose();
        _currentOutput = null;

        if (!_solveService.TrySolveAll(_doc, _definition.Parameters, _definition.PlaneObjectId, _definition.PlaneFaceIndex, out var output) || output is null)
        {
            _conduit.Output = null;
            _dialog.SyncFromState(_definition, null, _undoStack.CanUndo, _undoStack.CanRedo);
            _doc.Views.Redraw();
            return;
        }

        _currentOutput = output;
        _definition.Parameters = _definition.Parameters with { CustomPlane = output.ResolvedPlane };

        _conduit.Parameters = _definition.Parameters;
        _conduit.Output = output;
        _conduit.ShowSymmetryPlane = _definition.ShowSymmetryPlane;
        _conduit.ShowControlHull = _definition.ShowControlHull;
        _conduit.ShowOriginalGhost = _definition.ShowOriginalGhost;

        foreach (var item in output.Items)
        {
            if (!item.Success || !_previewHelpers.TryGetValue(item.ObjectId, out var helper))
                continue;

            if (item.IsCurve && item.PreviewCurve is not null)
                helper.SyncCurve(_doc, item.PreviewCurve, originalObjectId: item.ObjectId);
            else if (!item.IsCurve && item.PreviewBrep is not null)
                helper.SyncBrep(_doc, item.PreviewBrep, originalObjectId: item.ObjectId);
        }

        _dialog.SyncFromState(_definition, output, _undoStack.CanUndo, _undoStack.CanRedo);
        _doc.Views.Redraw();
    }

    private void PushUndoSnapshot()
    {
        _undoStack.Push(new UndoSnapshot(
            _definition.Parameters with { },
            _definition.PlaneObjectId,
            _definition.PlaneFaceIndex));
    }

    private void OnDialogOptionsChanged(
        SymmetricModelingParameters newParams,
        bool createHistory,
        bool showPlane,
        bool showHull,
        bool showGhost)
    {
        if (_closed) return;

        bool paramsChanged = !Equals(_definition.Parameters, newParams);

        _definition.Parameters = newParams;
        if (newParams.PlaneMode != SymmetricPlaneMode.PickedPlane)
        {
            _definition.PlaneObjectId = Guid.Empty;
            _definition.PlaneFaceIndex = 0;
        }
        _definition.CreateHistory = createHistory;
        _definition.ShowSymmetryPlane = showPlane;
        _definition.ShowControlHull = showHull;
        _definition.ShowOriginalGhost = showGhost;

        if (paramsChanged)
            PushUndoSnapshot();

        Recompute();
    }

    private void OnFlipMasterSideRequested()
    {
        if (_closed) return;

        var nextSide = _definition.Parameters.MasterSide == SymmetryMasterSide.Start
            ? SymmetryMasterSide.End
            : SymmetryMasterSide.Start;
        _definition.Parameters = _definition.Parameters with { MasterSide = nextSide };
        PushUndoSnapshot();
        Recompute();
    }

    private void OnPickTwoPointsRequested()
    {
        if (_closed || _isPickingPlane)
            return;

        _isPickingPlane = true;
        try
        {
            _dialog.Visible = false;
            _conduit.HasLivePickPreview = false;
            _conduit.LivePickPoint1 = Point3d.Unset;
            _conduit.LivePickPoint2 = Point3d.Unset;
            _conduit.LivePickPoint3 = Point3d.Unset;

            using var gp1 = new GetPoint();
            gp1.SetCommandPrompt("Start of symmetry axis");
            gp1.AcceptNothing(false);
            if (gp1.Get() != GetResult.Point)
            {
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }

            Point3d p1 = gp1.Point();
            Plane cplane = gp1.View()?.ActiveViewport.ConstructionPlane()
                           ?? _doc.Views.ActiveView?.ActiveViewport.ConstructionPlane()
                           ?? Plane.WorldXY;

            using var gp2 = new GetPoint();
            gp2.SetCommandPrompt("End of symmetry axis");
            gp2.SetBasePoint(p1, showDistanceInStatusBar: true);
            gp2.DrawLineFromPoint(p1, showDistanceInStatusBar: true);
            gp2.DynamicDraw += (_, e) =>
            {
                Plane activeCp = e.Viewport.ConstructionPlane();
                if (SymmetricModelingSolver.TryCreatePlaneFromTwoPoints(
                        SymmetricModelingSolveService.ToVec3(p1),
                        SymmetricModelingSolveService.ToVec3(e.CurrentPoint),
                        SymmetricModelingSolveService.ToVec3(activeCp.ZAxis),
                        SymmetricModelingSolveService.ToVec3(activeCp.XAxis),
                        SymmetricModelingSolveService.ToVec3(activeCp.YAxis),
                        out var livePlane))
                {
                    _conduit.LivePickPlane = livePlane;
                    _conduit.LivePickPoint1 = p1;
                    _conduit.LivePickPoint2 = e.CurrentPoint;
                    _conduit.HasLivePickPreview = true;
                }
            };

            if (gp2.Get() != GetResult.Point)
            {
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }

            Point3d p2 = gp2.Point();
            Plane finalCp = gp2.View()?.ActiveViewport.ConstructionPlane() ?? cplane;
            if (!SymmetricModelingSolver.TryCreatePlaneFromTwoPoints(
                    SymmetricModelingSolveService.ToVec3(p1),
                    SymmetricModelingSolveService.ToVec3(p2),
                    SymmetricModelingSolveService.ToVec3(finalCp.ZAxis),
                    SymmetricModelingSolveService.ToVec3(finalCp.XAxis),
                    SymmetricModelingSolveService.ToVec3(finalCp.YAxis),
                    out var pickedPlane))
            {
                RhinoApp.WriteLine("FreeformSymmetricModeling: The two points are too close to define a symmetry axis.");
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }

            _definition.PlaneObjectId = Guid.Empty;
            _definition.PlaneFaceIndex = 0;
            _definition.Parameters = _definition.Parameters with
            {
                PlaneMode = SymmetricPlaneMode.TwoPoints,
                CustomPlane = pickedPlane,
                HasAxisPoints = true,
                AxisPoint1 = SymmetricModelingSolveService.ToVec3(p1),
                AxisPoint2 = SymmetricModelingSolveService.ToVec3(p2)
            };

            PushUndoSnapshot();
            Recompute();
        }
        finally
        {
            _conduit.HasLivePickPreview = false;
            _conduit.LivePickPoint1 = Point3d.Unset;
            _conduit.LivePickPoint2 = Point3d.Unset;
            _conduit.LivePickPoint3 = Point3d.Unset;
            _isPickingPlane = false;
            if (!_closed)
            {
                _dialog.Visible = true;
                _doc.Views.Redraw();
            }
        }
    }

    private void OnPickThreePointsRequested()
    {
        if (_closed || _isPickingPlane)
            return;

        _isPickingPlane = true;
        try
        {
            _dialog.Visible = false;
            _conduit.HasLivePickPreview = false;

            using var gp1 = new GetPoint();
            gp1.SetCommandPrompt("First point on symmetry plane");
            if (gp1.Get() != GetResult.Point)
            {
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }
            Point3d p1 = gp1.Point();

            using var gp2 = new GetPoint();
            gp2.SetCommandPrompt("Second point on symmetry plane");
            gp2.SetBasePoint(p1, true);
            gp2.DrawLineFromPoint(p1, true);
            if (gp2.Get() != GetResult.Point)
            {
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }
            Point3d p2 = gp2.Point();

            using var gp3 = new GetPoint();
            gp3.SetCommandPrompt("Third point on symmetry plane");
            gp3.SetBasePoint(p1, true);
            gp3.DrawLineFromPoint(p1, true);
            gp3.DynamicDraw += (_, e) =>
            {
                if (SymmetricModelingSolver.TryCreatePlaneFromThreePoints(
                        SymmetricModelingSolveService.ToVec3(p1),
                        SymmetricModelingSolveService.ToVec3(p2),
                        SymmetricModelingSolveService.ToVec3(e.CurrentPoint),
                        out var livePlane))
                {
                    _conduit.LivePickPlane = livePlane;
                    _conduit.LivePickPoint1 = p1;
                    _conduit.LivePickPoint2 = p2;
                    _conduit.LivePickPoint3 = e.CurrentPoint;
                    _conduit.HasLivePickPreview = true;
                }
            };

            if (gp3.Get() != GetResult.Point)
            {
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }
            Point3d p3 = gp3.Point();

            if (!SymmetricModelingSolver.TryCreatePlaneFromThreePoints(
                    SymmetricModelingSolveService.ToVec3(p1),
                    SymmetricModelingSolveService.ToVec3(p2),
                    SymmetricModelingSolveService.ToVec3(p3),
                    out var pickedPlane))
            {
                RhinoApp.WriteLine("FreeformSymmetricModeling: Selected 3 points are collinear.");
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }

            _definition.PlaneObjectId = Guid.Empty;
            _definition.PlaneFaceIndex = 0;
            _definition.Parameters = _definition.Parameters with
            {
                PlaneMode = SymmetricPlaneMode.ThreePoints,
                CustomPlane = pickedPlane,
                HasAxisPoints = false
            };

            PushUndoSnapshot();
            Recompute();
        }
        finally
        {
            _conduit.HasLivePickPreview = false;
            _conduit.LivePickPoint1 = Point3d.Unset;
            _conduit.LivePickPoint2 = Point3d.Unset;
            _conduit.LivePickPoint3 = Point3d.Unset;
            _isPickingPlane = false;
            if (!_closed)
            {
                _dialog.Visible = true;
                _doc.Views.Redraw();
            }
        }
    }

    private void OnPickExistingPlaneRequested()
    {
        if (_closed || _isPickingPlane)
            return;

        _isPickingPlane = true;
        try
        {
            _dialog.Visible = false;

            using var go = new GetObject();
            go.SetCommandPrompt("Select an existing planar surface or Brep face as symmetry plane");
            go.GeometryFilter = ObjectType.Surface | ObjectType.Brep;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);

            if (go.Get() != GetResult.Object || go.ObjectCount == 0)
            {
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }

            using ObjRef pickedRef = go.Object(0);
            Guid planeId = pickedRef.ObjectId;
            int faceIdx = pickedRef.Face()?.FaceIndex ?? 0;

            if (!SymmetryAlignSolveService.TryExtractPlaneFromDocumentObject(_doc, planeId, faceIdx, out SymmetryPlaneSpec spec))
            {
                RhinoApp.WriteLine("FreeformSymmetricModeling: Selected surface is not planar.");
                _dialog.SyncFromState(_definition, _currentOutput, _undoStack.CanUndo, _undoStack.CanRedo);
                return;
            }

            _definition.PlaneObjectId = planeId;
            _definition.PlaneFaceIndex = faceIdx;
            _definition.Parameters = _definition.Parameters with
            {
                PlaneMode = SymmetricPlaneMode.PickedPlane,
                CustomPlane = spec,
                HasAxisPoints = false
            };

            PushUndoSnapshot();
            Recompute();
        }
        finally
        {
            _isPickingPlane = false;
            if (!_closed)
            {
                _dialog.Visible = true;
                _doc.Views.Redraw();
            }
        }
    }

    private void OnSessionUndoRequested()
    {
        if (_closed || !_undoStack.CanUndo) return;
        if (_undoStack.TryUndo(out var restored))
        {
            _definition.Parameters = restored.Parameters;
            _definition.PlaneObjectId = restored.PlaneObjectId;
            _definition.PlaneFaceIndex = restored.PlaneFaceIndex;
            Recompute();
        }
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || !_undoStack.CanRedo) return;
        if (_undoStack.TryRedo(out var restored))
        {
            _definition.Parameters = restored.Parameters;
            _definition.PlaneObjectId = restored.PlaneObjectId;
            _definition.PlaneFaceIndex = restored.PlaneFaceIndex;
            Recompute();
        }
    }

    private void OnResetRequested()
    {
        if (_closed) return;
        _definition.Parameters = new SymmetricModelingParameters();
        _definition.PlaneObjectId = Guid.Empty;
        _definition.PlaneFaceIndex = 0;
        _definition.CreateHistory = true;
        _definition.ShowSymmetryPlane = true;
        _definition.ShowControlHull = true;
        _definition.ShowOriginalGhost = true;
        PushUndoSnapshot();
        Recompute();
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting)
            return;

        if (_currentOutput is null || !_currentOutput.Success)
        {
            CancelAndClose();
            return;
        }

        _isCommitting = true;
        try
        {
            var capturedModes = new Dictionary<Guid, List<global::Rhino.Display.VisualAnalysisMode>>();
            foreach (var (objId, helper) in _previewHelpers)
                capturedModes[objId] = helper.CaptureModesAndRemove(_doc);

            _conduit.HiddenOriginalObjectIds.Clear();
            _conduit.Enabled = false;

            uint undoSerial = _doc.BeginUndoRecord("FreeformSymmetricModeling");
            int committedCount = 0;
            try
            {
                BlendHistoryManager.RunWithoutDirtyTracking(() =>
                {
                    foreach (var item in _currentOutput.Items)
                    {
                        if (!item.Success)
                            continue;

                        var targetObj = _doc.Objects.FindId(item.ObjectId);
                        if (targetObj is null)
                            continue;

                        var objDef = _definition.Clone();
                        objDef.IsCurve = item.IsCurve;
                        objDef.OwnerObjectId = item.ObjectId;
                        objDef.FaceIndex = item.FaceIndex;
                        objDef.ResolvedAxis = item.ResolvedAxis;
                        objDef.Parameters = objDef.Parameters with { CustomPlane = _currentOutput.ResolvedPlane };

                        bool replacedOk = false;
                        if (item.IsCurve && item.PreviewCurve is not null && item.SolvedCurve is not null)
                        {
                            objDef.LastCommittedCurveSnapshot = CurveAlignDefinition.CloneCurveData(item.SolvedCurve);
                            objDef.LastCommittedSurfaceSnapshot = null;
                            objDef.LastCommittedGeometryHash = CurveAlignDefinition.ComputeCurveHash(item.SolvedCurve);

                            using var objRef = new ObjRef(_doc, item.ObjectId);
                            replacedOk = _doc.Objects.Replace(objRef, item.PreviewCurve);
                        }
                        else if (!item.IsCurve && item.PreviewBrep is not null && item.SolvedSurface is not null)
                        {
                            objDef.LastCommittedSurfaceSnapshot = AlignDefinition.CloneSurfaceData(item.SolvedSurface);
                            objDef.LastCommittedCurveSnapshot = null;
                            objDef.LastCommittedGeometryHash = AlignDefinition.ComputeSurfaceHash(item.SolvedSurface);

                            using var objRef = new ObjRef(_doc, item.ObjectId);
                            replacedOk = _doc.Objects.Replace(objRef, item.PreviewBrep);
                        }

                        if (!replacedOk)
                            continue;

                        var replacedObj = _doc.Objects.FindId(item.ObjectId);
                        if (replacedObj is not null)
                        {
                            using var attrs = replacedObj.Attributes.Duplicate();
                            if (objDef.CreateHistory)
                                objDef.WriteToAttributes(attrs);
                            else
                                SymmetricModelingDefinition.RemoveFromAttributes(attrs);
                            _doc.Objects.ModifyAttributes(replacedObj, attrs, quiet: true);

                            if (capturedModes.TryGetValue(item.ObjectId, out var modes) && modes.Count > 0)
                                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, item.ObjectId, modes);
                        }

                        committedCount++;
                    }
                });
            }
            finally
            {
                _doc.EndUndoRecord(undoSerial);
            }

            FreeformBlendPlugin.Instance?.SaveSymmetricModelingUserPreferences(_definition, _isEditMode);
            RhinoApp.WriteLine($"FreeformSymmetricModeling: Applied symmetric modeling to {committedCount} object(s).");
        }
        finally
        {
            _isCommitting = false;
            Cleanup();
            _doc.Views.Redraw();
        }
    }

    private void RemoveSymmetryAndClose()
    {
        if (_closed || _isCommitting)
            return;

        _isCommitting = true;
        try
        {
            foreach (var helper in _previewHelpers.Values)
                helper.Remove(_doc);

            _conduit.HiddenOriginalObjectIds.Clear();
            _conduit.Enabled = false;

            uint undoSerial = _doc.BeginUndoRecord("Remove Symmetric Modeling");
            int removedCount = 0;
            try
            {
                BlendHistoryManager.RunWithoutDirtyTracking(() =>
                {
                    foreach (var target in _solveService.Targets)
                    {
                        var rhObj = _doc.Objects.FindId(target.ObjectId);
                        if (rhObj is null)
                            continue;

                        using var attrs = rhObj.Attributes.Duplicate();
                        if (SymmetricModelingDefinition.RemoveFromAttributes(attrs))
                        {
                            _doc.Objects.ModifyAttributes(rhObj, attrs, quiet: true);
                            removedCount++;
                        }
                    }
                });
            }
            finally
            {
                _doc.EndUndoRecord(undoSerial);
            }

            RhinoApp.WriteLine($"FreeformSymmetricModeling: Removed symmetry constraint from {removedCount} object(s).");
        }
        finally
        {
            _isCommitting = false;
            Cleanup();
            _doc.Views.Redraw();
        }
    }

    private void CancelAndClose()
    {
        if (_closed)
            return;

        Cleanup();
        if (!_documentClosing)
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

        _mouseCallback.Enabled = false;
        _conduit.HiddenOriginalObjectIds.Clear();
        _conduit.Enabled = false;
        _conduit.Dispose();

        if (!_documentClosing)
        {
            foreach (var helper in _previewHelpers.Values)
                helper.Remove(_doc);
        }
        _previewHelpers.Clear();

        _currentOutput?.Dispose();
        _currentOutput = null;
        _solveService.Dispose();

        try
        {
            if (!_dialog.IsDisposed && _dialog.Visible)
                _dialog.Close();
            if (!_dialog.IsDisposed)
                _dialog.Dispose();
        }
        catch
        {
            // Ignore shutdown UI disposal races.
        }
    }

    private bool IsAnyPreviewMutating()
    {
        foreach (var helper in _previewHelpers.Values)
        {
            if (helper.IsMutating)
                return true;
        }
        return false;
    }

    private bool IsRelevantWatchedObject(Guid id)
    {
        if (_previewHelpers.ContainsKey(id))
            return true;
        foreach (var helper in _previewHelpers.Values)
        {
            if (helper.LivePreviewId == id)
                return true;
        }
        return _definition.PlaneObjectId != Guid.Empty && id == _definition.PlaneObjectId;
    }

    private void OnDeferredDeleteCheck()
    {
        if (_closed || _documentClosing)
            return;

        foreach (var target in _solveService.Targets)
        {
            if (_doc.Objects.FindId(target.ObjectId) is null)
            {
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDocumentClosed(object? sender, DocumentEventArgs e)
    {
        if (e.Document?.RuntimeSerialNumber == _doc.RuntimeSerialNumber)
        {
            _documentClosing = true;
            CancelAndClose();
        }
    }

    private void OnRhinoEscapeKeyPressed(object? sender, EventArgs e)
    {
        if (_closed || _isPickingPlane)
            return;

        Application.Instance.AsyncInvoke(CancelAndClose);
    }

    private void OnRhinoKeyboardEvent(int key)
    {
        if (_closed || _isPickingPlane || _dialog.IsWindowFocused)
            return;

        if (_inputGuard.ShouldHandleViewportConfirmKey(key, _dialog.IsWindowFocused, _isPickingPlane))
            Application.Instance.AsyncInvoke(CommitAndClose);
    }

    public void Dispose() => Cleanup();
}
