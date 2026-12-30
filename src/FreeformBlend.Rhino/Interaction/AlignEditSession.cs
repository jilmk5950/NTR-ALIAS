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
    private sealed class AlignParametersValueComparer : IEqualityComparer<AlignParameters>
    {
        public static readonly AlignParametersValueComparer Instance = new();
        public bool Equals(AlignParameters? x, AlignParameters? y) => AlignParameters.AreEqualByValue(x, y);
        public int GetHashCode(AlignParameters obj) => HashCode.Combine(obj.Continuity, obj.CustomCvEnabled, obj.CustomCvOffsets?.Count ?? 0);
    }

    private static AlignParameters CloneParameters(AlignParameters p) =>
        p with { CustomCvOffsets = p.CustomCvOffsets is { Count: > 0 } list ? new List<CvOffsetEntry>(list) : null };

    private readonly LivePreviewObjectHelper _previewHelper = new();
    private readonly ViewportInputGuard _inputGuard = new();
    private readonly SessionUndoStack<AlignParameters> _undoStack = new(64, AlignParametersValueComparer.Instance, CloneParameters);
    private readonly DeferredObjectDeleteWatcher _deleteWatcher;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();

    private AlignDefinition _definition;
    private AlignSolveOutput? _currentOutput;
    private int _lastCanonicalU;
    private int _lastCanonicalV;
    private Guid _sessionTempCosId = Guid.Empty;
    private Curve? _sessionTempCosCurve;
    private bool _isMutatingTempCos;
    private bool _isCommitting;
    private bool _isPickingVector;
    private bool _pendingReleaseRecompute;
    private bool _documentClosing;
    private bool _closed;

    private AlignEditSession(
        RhinoDoc doc,
        AlignDefinition initialDefinition,
        AlignSolveService solveService,
        Guid existingAlignedId,
        FreeformAlignDialog? existingDialog = null)
    {
        _doc = doc;
        _existingAlignedId = existingAlignedId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();
        _solveService = solveService;

        EnsureSavedViewDirectionIfNeeded(_definition);

        _conduit = new AlignDisplayConduit
        {
            Definition = _definition,
            MasterBoundary = _solveService.MasterContext?.MasterBoundary,
            OriginalCoreSurface = _solveService.InputInfo?.CoreSurface ?? _definition.BaseSurfaceSnapshot,
            FallbackBoundaryCurve = _solveService.InputInfo?.InputEdgeCurve,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance
        };

        _mouseCallback = new AlignMouseCallback(
            _doc,
            _conduit,
            () => _definition.Clone(),
            () => _solveService.MasterContext?.MasterBoundary,
            () => _solveService.MasterContext?.FullMasterCurve,
            ShouldUseArcLengthPartial,
            GetExcludedOsnapObjectIds,
            OnViewportHandleEdited,
            OnDragCompleted,
            SyncCvStatusToDialog,
            CommitAndClose,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.UpdateMasterHasSurface(_definition.HasMasterSurface);
            _dialog.SyncFromDefinition(_definition);
        }
        else
        {
            _dialog = new FreeformAlignDialog(_definition, isEditMode: existingAlignedId != Guid.Empty);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.RefreshViewVectorRequested += OnRefreshViewVectorRequested;
        _dialog.PickVectorRequested += OnPickVectorRequested;
        _dialog.UseCosRequested += OnUseCosRequested;
        _dialog.SmoothCvsRequested += OnSmoothCvsRequested;
        _dialog.ResetCvsRequested += OnResetCvsRequested;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetRequested += OnResetRequested;
        _dialog.RevertRequested += CancelAndClose;
        _dialog.ApplyRequested += CommitAndClose;
        _dialog.Closed += (_, _) => Cleanup();

        _deleteWatcher = new DeferredObjectDeleteWatcher(
            _doc,
            shouldIgnore: () => _closed || _isCommitting || _previewHelper.IsMutating || _isMutatingTempCos,
            isRelevantObject: IsRelevantWatchedObject,
            onDeferredCheck: OnDeferredDeleteCheck);
    }

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && (_previewHelper.IsMutating || _isMutatingTempCos);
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
        Guid existingAlignedId = default,
        FreeformAlignDialog? existingDialog = null)
    {
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(initialDefinition);
        ArgumentNullException.ThrowIfNull(solveService);

        ActiveSessionManager.CancelActiveSession();

        var session = new AlignEditSession(doc, initialDefinition, solveService, existingAlignedId, existingDialog);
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
        def.Parameters = def.Parameters with
        {
            NoCos = settings.GetBool("AlignPref.NoCosV2", false),
            ExtendCos = settings.GetBool("AlignPref.ExtendCos", true)
        };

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
            MakeNonRational = settings.GetBool("AlignPref.MakeNonRational", p.MakeNonRational),
            ShrinkToFit = settings.GetBool("AlignPref.ShrinkToFit", p.ShrinkToFit),
            NoCos = settings.GetBool("AlignPref.NoCosV2", false),
            ExtendCos = settings.GetBool("AlignPref.ExtendCos", true)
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
        settings.SetBool("AlignPref.ShrinkToFit", def.Parameters.ShrinkToFit);
        settings.SetBool("AlignPref.NoCosV2", def.Parameters.NoCos);
        settings.SetBool("AlignPref.ExtendCos", def.Parameters.ExtendCos);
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
        if (!_dialog.Visible)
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

    private bool IsVectorModeActive(AlignDefinition def) =>
        def.HasMasterSurface &&
        (def.Parameters.AlignmentType == SurfaceAlignmentType.Project ||
         (def.Parameters.AlignmentType == SurfaceAlignmentType.Edge && def.Parameters.VectorConstraint));

    private Vector3d? ResolveActiveProjectionVector()
    {
        if (!IsVectorModeActive(_definition))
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
        if (!IsVectorModeActive(_definition))
            return null;

        if (_definition.Parameters.VectorSpec.Mode == AlignVectorMode.Normal)
        {
            return _currentOutput?.HandleAnchors is { ShowVectorGuide: true, VectorGuideDirection.IsValid: true } a
                ? a.VectorGuideDirection
                : null;
        }

        return ResolveActiveProjectionVector();
    }

    private bool EnsureSavedViewDirectionIfNeeded(AlignDefinition def, bool forceRecapture = false)
    {
        if (!IsVectorModeActive(def))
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
        bool switchedIntoViewVector = IsVectorModeActive(updated)
            && updated.Parameters.VectorSpec.Mode == AlignVectorMode.View
            && (!IsVectorModeActive(_definition) || _definition.Parameters.VectorSpec.Mode != AlignVectorMode.View);
        bool capturedViewDir = EnsureSavedViewDirectionIfNeeded(updated, forceRecapture: switchedIntoViewVector);

        // Zero-jump EdgeAlign -> Skew transition: seed newly switched Skew endpoint(s) from the
        // current solved surface's measured corner departure angle(s) instead of snapping to 0.0 deg.
        bool skewSeeded = false;
        if (_currentOutput is { Success: true })
        {
            bool startSwitchedToSkew =
                _definition.Parameters.StartOuterEdge != AlignOuterEdgeMode.Skew &&
                updated.Parameters.StartOuterEdge == AlignOuterEdgeMode.Skew;
            bool endSwitchedToSkew =
                _definition.Parameters.EffectiveEndOuterEdge != AlignOuterEdgeMode.Skew &&
                updated.Parameters.EffectiveEndOuterEdge == AlignOuterEdgeMode.Skew;

            if (startSwitchedToSkew || endSwitchedToSkew)
            {
                double nextStartSkew = startSwitchedToSkew
                    ? _currentOutput.CurrentStartSkewDeg
                    : updated.Parameters.StartSkewAngleDeg;
                double nextEndSkew = updated.Parameters.AlignStartEndTogether
                    ? nextStartSkew
                    : (endSwitchedToSkew ? _currentOutput.CurrentEndSkewDeg : updated.Parameters.EndSkewAngleDeg);

                updated.Parameters = updated.Parameters with
                {
                    StartSkewAngleDeg = nextStartSkew,
                    EndSkewAngleDeg = nextEndSkew
                };
                skewSeeded = true;
            }
        }

        bool vectorSettingChanged = _definition.Parameters.VectorSpec != updated.Parameters.VectorSpec
            || _definition.Parameters.AlignmentType != updated.Parameters.AlignmentType
            || _definition.Parameters.VectorConstraint != updated.Parameters.VectorConstraint;
        bool customCvDisabled = _definition.Parameters.CustomCvEnabled && !updated.Parameters.CustomCvEnabled;
        bool geometryChanged = !AlignParameters.AreEqualByValue(_definition.Parameters, updated.Parameters);
        bool visualOverlayChanged = _definition.ShowControlPolygon != updated.ShowControlPolygon
            || _definition.EnableProxyDisplay != updated.EnableProxyDisplay
            || _definition.ShowDeviationComb != updated.ShowDeviationComb
            || System.Math.Abs(_definition.CombScale - updated.CombScale) > 1e-9
            || _definition.G2Metric != updated.G2Metric;

        _definition = updated;
        _conduit.Definition = _definition;
        if (customCvDisabled)
        {
            _conduit.ClearSelectedCvs();
            SyncCvStatusToDialog();
        }
        UpdateHiddenOriginalObjectId();

        if (capturedViewDir || vectorSettingChanged || skewSeeded)
            _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths, ResolveProjectionVectorForDisplay());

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
        bool geometryChanged = !AlignParameters.AreEqualByValue(_definition.Parameters, updated.Parameters);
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
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths, ResolveProjectionVectorForDisplay());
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
            VectorSpec = _definition.Parameters.VectorSpec with
            {
                Mode = AlignVectorMode.View,
                SavedViewDirection = viewDir
            }
        };
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths, new Vector3d(viewDir.X, viewDir.Y, viewDir.Z));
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
                    VectorSpec = _definition.Parameters.VectorSpec with
                    {
                        Mode = AlignVectorMode.Picked,
                        CustomDirection = new Vec3(picked.X, picked.Y, picked.Z)
                    }
                };
                _conduit.Definition = _definition;
                _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths, picked);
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

    private void OnUseCosRequested()
    {
        if (_closed || _isCommitting || _currentOutput is not { Success: true } ||
            _definition.Parameters.AlignmentType != SurfaceAlignmentType.Project)
        {
            return;
        }

        using Curve? cosCurve = _solveService.BuildProjectedCosCurve(
            _doc,
            _currentOutput,
            _definition.Parameters.ExtendCos,
            out Guid supportObjId,
            out int supportFaceIdx,
            out double pStart,
            out double pEnd);
        if (cosCurve is null)
        {
            RhinoApp.WriteLine("FreeformAlign: Unable to construct projected COS curve from current solution.");
            return;
        }

        DeleteSessionTempCos();

        Guid tempCosId = AddTempCosWithoutUndo(cosCurve);
        if (tempCosId == Guid.Empty)
        {
            RhinoApp.WriteLine("FreeformAlign: Failed to create temporary COS curve in document.");
            return;
        }

        _sessionTempCosId = tempCosId;
        _sessionTempCosCurve = cosCurve.DuplicateCurve();

        var cosSupportIds = new List<Guid>();
        if (_solveService.MasterSpec is not null)
        {
            foreach (var id in _solveService.MasterSpec.GetParentObjectIds())
            {
                if (id != Guid.Empty && !cosSupportIds.Contains(id))
                    cosSupportIds.Add(id);
            }
        }
        if (supportObjId != Guid.Empty && !cosSupportIds.Contains(supportObjId))
            cosSupportIds.Add(supportObjId);

        var masterRef = new AlignMasterRef(
            AlignMasterKind.FreeCurve,
            tempCosId,
            EdgeIndex: -1,
            FaceIndex: -1,
            SupportObjectId: supportObjId,
            SupportFaceIndex: supportFaceIdx);
        var seg = new BoundarySegmentRef(tempCosId, -1, -1, supportObjId, supportFaceIdx);
        var newMasterSpec = AlignMasterSpec.FromSegments([seg], cosSupportIds);

        BSplineSurfaceData? prevSolvedSurface = _currentOutput.CoreResult.Surface;
        Vec3? prevMidNormal = TryGetMidpointNormal(_solveService.MasterContext);
        Vec3? prevMidCross = TryGetMidpointCross(_solveService.MasterContext, _definition.Parameters.FlipTangent);
        if (!_solveService.SwitchMasterSpec(_doc, newMasterSpec, out string err))
        {
            DeleteSessionTempCos();
            RhinoApp.WriteLine($"FreeformAlign: Could not switch to COS Edge mode ({err}).");
            return;
        }

        // Map [pStart, pEnd] if SwitchMasterSpec's new MasterContext auto-flipped direction vs cosCurve,
        // and preserve normal hemisphere by comparing actual resolved midpoint normals so Project -> Edge (COS)
        // produces zero shape jump.
        if (_solveService.MasterContext is { AutoFlippedDirection: true })
        {
            double mappedStart = 1.0 - pEnd;
            double mappedEnd = 1.0 - pStart;
            pStart = System.Math.Clamp(mappedStart, 0.0, 0.99);
            pEnd = System.Math.Clamp(mappedEnd, System.Math.Min(1.0, pStart + 0.01), 1.0);
        }

        bool usePartial = pStart > 1e-3 || pEnd < 1.0 - 1e-3;
        double effectiveStart = usePartial ? pStart : 0.0;
        double effectiveEnd = usePartial ? pEnd : 1.0;

        Vec3? newMidNormal = null;
        Vec3? newMidCross = null;
        if (_solveService.MasterContext?.MasterBoundary is { Samples.Length: > 0 } newBoundary)
        {
            double tMid = 0.5 * (effectiveStart + effectiveEnd);
            EdgeSample midSample = newBoundary.EvaluateAt(tMid, flipDirection: false, flipNormal: false, flipTangent: false);
            if (midSample.HasSurface)
            {
                if (midSample.SurfaceNormal.Length > 1e-9)
                    newMidNormal = midSample.SurfaceNormal;
                if (midSample.CrossTangent.Length > 1e-9)
                    newMidCross = midSample.CrossTangent;
            }
        }

        bool nextFlipMasterNormal = prevMidNormal.HasValue && newMidNormal.HasValue &&
            Vec3.Dot(prevMidNormal.Value, newMidNormal.Value) < 0.0
            ? !_definition.Parameters.FlipMasterNormal
            : _definition.Parameters.FlipMasterNormal;

        bool nextFlipTangent = prevMidCross.HasValue && newMidCross.HasValue &&
            Vec3.Dot(prevMidCross.Value, newMidCross.Value) < 0.0;

        // Measure the current Project surface's corner departure angles in the new COS frame so
        // Edge (COS) opens directly in Skew mode with exact pre-filled angles and zero visible jump.
        double startSkewDeg = 0.0;
        double endSkewDeg = 0.0;
        _solveService.TryComputeCornerSkewAnglesForCurrentMaster(
            prevSolvedSurface,
            effectiveStart,
            effectiveEnd,
            _definition.Parameters.FlipMasterDirection,
            nextFlipMasterNormal,
            out startSkewDeg,
            out endSkewDeg,
            flipTangent: nextFlipTangent);

        _definition.MasterSegments = [masterRef];
        _definition.CosSupportObjectIds = cosSupportIds;
        _conduit.ClearSelectedCvs();
        _definition.Parameters = _definition.Parameters with
        {
            AlignmentType = SurfaceAlignmentType.Edge,
            VectorConstraint = false,
            AlignStartEndTogether = false,
            StartOuterEdge = AlignOuterEdgeMode.Skew,
            EndOuterEdge = AlignOuterEdgeMode.Skew,
            StartSkewAngleDeg = startSkewDeg,
            EndSkewAngleDeg = endSkewDeg,
            FlipMasterNormal = nextFlipMasterNormal,
            FlipTangent = nextFlipTangent,
            Partial = usePartial,
            PartialStart = effectiveStart,
            PartialEnd = effectiveEnd,
            CustomCvOffsets = null,
            CustomCvGridUCount = 0,
            CustomCvGridVCount = 0
        };

        _conduit.Definition = _definition;
        // Reset Undo baseline at the Project -> Edge (COS) promotion boundary so Undo cannot revert
        // AlignmentType to Project against the replaced COS MasterSpec.
        _undoStack.Reset(_definition.Parameters);
        UpdateUndoRedoButtons();
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths, ResolveProjectionVectorForDisplay());
        Recompute(syncLiveDocument: true);
        RhinoApp.WriteLine("FreeformAlign: Switched to Edge (COS) mode with full Edge/Skew/Position Influence controls.");
    }

    private static Vec3? TryGetMidpointCross(AlignMasterContext? ctx, bool flipTangent)
    {
        var samples = ctx?.MasterBoundary.Samples;
        if (samples is null || samples.Length == 0)
            return null;

        var mid = samples[samples.Length / 2];
        if (!mid.HasSurface || mid.CrossTangent.Length <= 1e-9)
            return null;

        return flipTangent ? -mid.CrossTangent : mid.CrossTangent;
    }

    private static Vec3? TryGetMidpointNormal(AlignMasterContext? ctx)
    {
        var samples = ctx?.MasterBoundary.Samples;
        if (samples is null || samples.Length == 0)
            return null;

        var mid = samples[samples.Length / 2];
        if (!mid.HasSurface || mid.SurfaceNormal.Length <= 1e-9)
            return null;

        return mid.SurfaceNormal;
    }

    private Guid AddTempCosWithoutUndo(Curve cosCurve)
    {
        bool prevUndo = _doc.UndoRecordingEnabled;
        _isMutatingTempCos = true;
        _doc.UndoRecordingEnabled = false;
        try
        {
            using var attrs = _doc.CreateDefaultAttributes();
            return _doc.Objects.AddCurve(cosCurve, attrs);
        }
        finally
        {
            _doc.UndoRecordingEnabled = prevUndo;
            _isMutatingTempCos = false;
        }
    }

    private void DeleteSessionTempCos(bool keepCurveCopy = false)
    {
        if (_sessionTempCosId != Guid.Empty && !_documentClosing)
        {
            bool prevUndo = _doc.UndoRecordingEnabled;
            _isMutatingTempCos = true;
            _doc.UndoRecordingEnabled = false;
            try
            {
                var tempObj = _doc.Objects.FindId(_sessionTempCosId);
                if (tempObj is not null)
                    _doc.Objects.Delete(tempObj, quiet: true, ignoreModes: true);
            }
            catch
            {
                // Ignore if document is already tearing down.
            }
            finally
            {
                _doc.UndoRecordingEnabled = prevUndo;
                _isMutatingTempCos = false;
            }
        }

        _sessionTempCosId = Guid.Empty;
        if (!keepCurveCopy)
        {
            _sessionTempCosCurve?.Dispose();
            _sessionTempCosCurve = null;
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
            SyncCvStatusToDialog();
            _doc.Views.Redraw();
        }
    }

    private void OnSmoothCvsRequested()
    {
        if (_closed || _isCommitting || !_definition.Parameters.CustomCvEnabled)
            return;

        if (_currentOutput?.CoreResult is not { CanonicalBaseControlPoints: { } baseCps, CanonicalSolvedControlPoints: { } currCps } coreRes ||
            _solveService.MasterContext?.MasterBoundary is not { } master)
        {
            return;
        }

        var smoothed = AlignSolver.SmoothCustomCvNet(
            baseCps,
            currCps,
            master,
            _definition.Parameters,
            coreRes.CanonicalColumnMasterT);

        _definition.Parameters = _definition.Parameters with
        {
            CustomCvOffsets = smoothed.Count > 0 ? new List<CvOffsetEntry>(smoothed) : null,
            CustomCvGridUCount = baseCps.GetLength(0),
            CustomCvGridVCount = baseCps.GetLength(1)
        };
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _currentOutput.BaseArmLengths, ResolveProjectionVectorForDisplay());
        _undoStack.Push(_definition.Parameters);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetCvsRequested()
    {
        if (_closed || _isCommitting)
            return;

        _conduit.ClearSelectedCvs();
        _definition.Parameters = _definition.Parameters with
        {
            CustomCvOffsets = null,
            CustomCvGridUCount = 0,
            CustomCvGridVCount = 0
        };
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths, ResolveProjectionVectorForDisplay());
        _undoStack.Push(_definition.Parameters);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void SyncCvStatusToDialog()
    {
        if (_closed)
            return;

        _dialog.UpdateCvStatus(_conduit.GetActiveCvStatusText());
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
        _definition.Parameters = CloneParameters(target);
        if (!_definition.Parameters.CustomCvEnabled)
            _conduit.ClearSelectedCvs();
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths, ResolveProjectionVectorForDisplay());
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void OnResetRequested()
    {
        if (_closed || _isCommitting)
            return;

        var masterCtx = _solveService.MasterContext;
        bool masterHasSurface = _definition.HasMasterSurface;

        AlignVectorSpec resetVecSpec = (_sessionTempCosId == Guid.Empty &&
            _initialDefinition.Parameters.AlignmentType == SurfaceAlignmentType.Project)
            ? _initialDefinition.Parameters.VectorSpec with { Mode = AlignVectorMode.Normal, RespectCPlane = false }
            : _initialDefinition.Parameters.VectorSpec;

        var resetParams = new AlignParameters
        {
            Continuity = masterHasSurface ? ContinuityOrder.G2 : ContinuityOrder.G0,
            AlignmentType = _sessionTempCosId != Guid.Empty
                ? SurfaceAlignmentType.Edge
                : _initialDefinition.Parameters.AlignmentType,
            VectorConstraint = false,
            VectorSpec = resetVecSpec,
            ShrinkToFit = false,
            ExtendCos = true,
            NoCos = false,
            ExplicitControl = false,
            OptimizeCvLayout = false,
            ExplicitUDegree = null,
            ExplicitVDegree = null,
            ExplicitUSpans = null,
            ExplicitVSpans = null,
            PartialStart = masterCtx?.SuggestedPartialStart ?? 0.0,
            PartialEnd = masterCtx?.SuggestedPartialEnd ?? 1.0,
            FlipMasterDirection = false,
            FlipMasterNormal = false,
            FlipTangent = false,
            ModifyMode = _initialDefinition.Parameters.ModifyMode
        };

        _conduit.ClearSelectedCvs();
        _definition.Parameters = resetParams;
        _definition.ShowControlPolygon = true;
        _definition.EnableProxyDisplay = false;
        _definition.ShowDeviationComb = true;
        _definition.CombScale = 0.0;
        _conduit.Definition = _definition;
        UpdateHiddenOriginalObjectId();
        _dialog.SyncFromDefinition(_definition, _currentOutput?.BaseArmLengths, ResolveProjectionVectorForDisplay());
        _undoStack.Push(_definition.Parameters);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private void UpdateUndoRedoButtons()
    {
        _dialog.UpdateUndoRedoState(_undoStack.CanUndo, _undoStack.CanRedo);
    }

    private void Recompute(bool syncLiveDocument, bool allowGridRemap = true)
    {
        _currentOutput?.Dispose();
        _currentOutput = null;

        Vector3d? resolvedVec = ResolveActiveProjectionVector();
        bool solved = _solveService.TrySolve(_definition.Parameters, resolvedVec, out var output) && output is not null;
        if (solved && output is not null)
        {
            if (output.Success && output.CoreResult.CanonicalSolvedControlPoints is { } solvedCps)
            {
                int newU = solvedCps.GetLength(0);
                int newV = solvedCps.GetLength(1);
                if (newU != _lastCanonicalU || newV != _lastCanonicalV)
                {
                    _lastCanonicalU = newU;
                    _lastCanonicalV = newV;
                    _conduit.ClearSelectedCvs();
                }

                var p = _definition.Parameters;
                if (allowGridRemap &&
                    p.CustomCvOffsets is { Count: > 0 } oldOffsets &&
                    p.CustomCvGridUCount > 0 && p.CustomCvGridVCount > 0 &&
                    (p.CustomCvGridUCount != newU || p.CustomCvGridVCount != newV) &&
                    output.CoreResult.Surface is { } srf)
                {
                    bool alongIsU = _definition.InputSide is SurfaceBoundarySide.SouthVMin or SurfaceBoundarySide.NorthVMax;
                    int alongDeg = alongIsU ? srf.UDegree : srf.VDegree;
                    int alongSpans = alongIsU ? srf.USpans : srf.VSpans;
                    int crossDeg = alongIsU ? srf.VDegree : srf.UDegree;
                    int crossSpans = alongIsU ? srf.VSpans : srf.USpans;

                    var remapped = AlignSolver.RemapCustomCvOffsets(
                        oldOffsets,
                        p.CustomCvGridUCount,
                        p.CustomCvGridVCount,
                        newU,
                        newV,
                        alongDeg,
                        alongSpans,
                        crossDeg,
                        crossSpans,
                        p.OppositeEdgeLock);

                    _definition.Parameters = p with
                    {
                        CustomCvOffsets = remapped is { Count: > 0 } ? new List<CvOffsetEntry>(remapped) : null,
                        CustomCvGridUCount = newU,
                        CustomCvGridVCount = newV
                    };
                    _conduit.Definition = _definition;
                    _dialog.SyncFromDefinition(_definition, output.BaseArmLengths, ResolveProjectionVectorForDisplay());
                    output.Dispose();
                    Recompute(syncLiveDocument, allowGridRemap: false);
                    return;
                }
            }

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
            _conduit.MasterBoundary = _solveService.MasterContext?.MasterBoundary;
            _conduit.Output = output;
            _dialog.UpdateVectorReadout(ResolveProjectionVectorForDisplay());
            _dialog.UpdateDiagnostics(output.CoreResult, output.ErrorMessage, _doc.ModelAbsoluteTolerance, _definition.HasMasterSurface);
        }
        else
        {
            string? solveErr = output?.ErrorMessage;
            output?.Dispose();
            _conduit.MasterBoundary = null;
            _conduit.Output = null;
            if (syncLiveDocument)
            {
                _previewHelper.Remove(_doc);
                _conduit.HasLiveDocumentObject = false;
            }
            _dialog.UpdateVectorReadout(ResolveProjectionVectorForDisplay());
            _dialog.UpdateDiagnostics(null, solveErr ?? "Align solver failed to evaluate.", _doc.ModelAbsoluteTolerance, _definition.HasMasterSurface);
        }

        SyncCvStatusToDialog();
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

        // If user clicked "Use COS" during this session, delete the non-undo temporary COS curve BEFORE
        // BeginUndoRecord, then re-add it inside the single BeginUndoRecord so Ctrl+Z undoes both surface & COS.
        Guid oldTempCosId = _sessionTempCosId;
        Curve? pendingCommittedCosCurve = _sessionTempCosCurve;
        if (oldTempCosId != Guid.Empty)
            DeleteSessionTempCos(keepCurveCopy: true);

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
            // Re-add Use-COS curve inside the single UndoRecord and update MasterSegments before saving AlignDefinition/History.
            if (pendingCommittedCosCurve is not null)
            {
                using var cosAttrs = _doc.CreateDefaultAttributes();
                Guid committedCosId = _doc.Objects.AddCurve(pendingCommittedCosCurve, cosAttrs);
                if (committedCosId != Guid.Empty)
                {
                    for (int i = 0; i < _definition.MasterSegments.Count; i++)
                    {
                        var seg = _definition.MasterSegments[i];
                        if (seg.ObjectId == oldTempCosId)
                            _definition.MasterSegments[i] = seg with { ObjectId = committedCosId };
                    }
                    RhinoApp.WriteLine("FreeformAlign: Committed COS curve with surface alignment.");
                }
            }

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

                    bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(targetObj, keepNativeHistory: nativeHistory is not null);
                    using var targetRef = new ObjRef(_doc, targetId);
                    if (_doc.Objects.Replace(targetRef, commitBrep))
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
                        if (nativeHistory is not null && !addedObj.HasHistoryRecord())
                            addedObj.SetHistory(nativeHistory);
                    }
                }
            }

            if (committedId != Guid.Empty && preservedModes.Count > 0)
                LivePreviewObjectHelper.ApplyAnalysisModes(_doc, committedId, preservedModes);

            // In Project mode with NoCos == false (when Use COS was not already used), add the projected COS curve
            // inside the same single UndoRecord so Ctrl+Z undoes both surface alignment and COS creation in 1 step.
            if (committedId != Guid.Empty &&
                pendingCommittedCosCurve is null &&
                _definition.Parameters.AlignmentType == SurfaceAlignmentType.Project &&
                !_definition.Parameters.NoCos)
            {
                using Curve? cosCurve = _solveService.BuildProjectedCosCurve(
                    _doc,
                    _currentOutput,
                    _definition.Parameters.ExtendCos,
                    out _,
                    out _,
                    out _,
                    out _);
                if (cosCurve is not null)
                {
                    using var cosAttrs = _doc.CreateDefaultAttributes();
                    if (_doc.Objects.AddCurve(cosCurve, cosAttrs) != Guid.Empty)
                        RhinoApp.WriteLine("FreeformAlign: Created projected COS curve.");
                }
            }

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
        _conduit.MasterBoundary = null;
        _conduit.ClearSelectedCvs();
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
            DeleteSessionTempCos();
        }
        else
        {
            _previewHelper.ClearTrackedId();
            _sessionTempCosId = Guid.Empty;
            _sessionTempCosCurve?.Dispose();
            _sessionTempCosCurve = null;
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
