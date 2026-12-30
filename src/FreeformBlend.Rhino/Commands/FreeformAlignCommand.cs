using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Alias 2026-style Align command supporting both Surface Edge Align (P0) and Curve Align (P1-C: Curve -> Curve
/// and Curve -> Surface with U/V or silhouette-preserving Vector projection), with G0–G3 continuity,
/// Blending, Explicit Control, live viewport manipulators, and non-blocking Control Window.
/// </summary>
public sealed class FreeformAlignCommand : Command
{
    public static FreeformAlignCommand? Instance { get; private set; }

    private ContinuityOrder _lastContinuity = ContinuityOrder.G2;
    private bool _continuityChosenLastRun;
    private bool _chainMasterEnabled;
    private bool _autoCosEnabled = true;
    private int _lastIsoDirection;

    public FreeformAlignCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformAlign";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        AlignHistoryHandler.TryReplayHistory(replay)
        || CurveAlignHistoryHandler.TryReplayHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        // Cancel any open modeless session before picking so temporary live preview objects are never pickable.
        ActiveSessionManager.CancelActiveSession();

        var draftSurfDef = new AlignDefinition();
        AlignEditSession.ApplyUserPreferences(draftSurfDef, masterHasSurface: true);
        if (AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 initViewDir))
        {
            draftSurfDef.Parameters = draftSurfDef.Parameters with
            {
                VectorSpec = draftSurfDef.Parameters.VectorSpec with { SavedViewDirection = initViewDir }
            };
        }

        bool userEditedPartial = false;
        bool userEditedSurfDialog = false;
        bool inSurfaceMasterPickStep = false;
        var surfDialog = new FreeformAlignDialog(draftSurfDef, isEditMode: false);
        surfDialog.SetPreSelectionMode(true, "Step 1/2: Select input surface edge or curve end");

        using var host = new PreSelectionHost(doc, surfDialog);

        void OnSurfParamsChanged(AlignDefinition updated)
        {
            userEditedSurfDialog = true;
            bool alignTypeChanged = updated.Parameters.AlignmentType != draftSurfDef.Parameters.AlignmentType;
            if (updated.Parameters.Partial != draftSurfDef.Parameters.Partial)
                userEditedPartial = true;
            if (updated.Parameters.Continuity != draftSurfDef.Parameters.Continuity)
                _lastContinuity = updated.Parameters.Continuity;
            draftSurfDef = updated;
            if (inSurfaceMasterPickStep && alignTypeChanged)
                host.RequestPickerRestart();
        }
        void OnSurfSliderDragging(AlignDefinition updated)
        {
            userEditedSurfDialog = true;
            draftSurfDef = updated;
        }
        void OnSurfRefreshView()
        {
            if (AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 v))
            {
                draftSurfDef.Parameters = draftSurfDef.Parameters with
                {
                    VectorSpec = draftSurfDef.Parameters.VectorSpec with { SavedViewDirection = v }
                };
                surfDialog.SyncFromDefinition(draftSurfDef, null, new Vector3d(v.X, v.Y, v.Z));
            }
        }
        void OnSurfReset()
        {
            userEditedSurfDialog = true;
            bool alignTypeChanged = draftSurfDef.Parameters.AlignmentType != SurfaceAlignmentType.Edge;
            draftSurfDef = new AlignDefinition();
            userEditedPartial = false;
            surfDialog.SyncFromDefinition(draftSurfDef);
            if (inSurfaceMasterPickStep && alignTypeChanged)
                host.RequestPickerRestart();
        }
        void SetSurfacePreSelectionAlignType(SurfaceAlignmentType nextType)
        {
            if (draftSurfDef.Parameters.AlignmentType == nextType)
                return;
            draftSurfDef.Parameters = draftSurfDef.Parameters with { AlignmentType = nextType };
            surfDialog.SyncFromDefinition(draftSurfDef);
        }
        void OnCancel() => host.RequestCancel();

        void DetachSurfHandlers()
        {
            surfDialog.ParametersChanged -= OnSurfParamsChanged;
            surfDialog.SliderDragging -= OnSurfSliderDragging;
            surfDialog.RefreshViewVectorRequested -= OnSurfRefreshView;
            surfDialog.ResetRequested -= OnSurfReset;
            surfDialog.RevertRequested -= OnCancel;
        }

        surfDialog.ParametersChanged += OnSurfParamsChanged;
        surfDialog.SliderDragging += OnSurfSliderDragging;
        surfDialog.RefreshViewVectorRequested += OnSurfRefreshView;
        surfDialog.ResetRequested += OnSurfReset;
        surfDialog.RevertRequested += OnCancel;

        FreeformCurveAlignDialog? curveDialog = null;
        CurveAlignDefinition? draftCurveDef = null;
        Action<CurveAlignDefinition>? onCurveParamsChanged = null;
        Action<CurveAlignDefinition>? onCurveSliderDragging = null;
        Action? onCurveRefreshView = null;
        Action? onCurveReset = null;

        void DetachCurveHandlers()
        {
            if (curveDialog is null)
                return;
            if (onCurveParamsChanged is not null) curveDialog.ParametersChanged -= onCurveParamsChanged;
            if (onCurveSliderDragging is not null) curveDialog.SliderDragging -= onCurveSliderDragging;
            if (onCurveRefreshView is not null) curveDialog.RefreshViewVectorRequested -= onCurveRefreshView;
            if (onCurveReset is not null) curveDialog.ResetRequested -= onCurveReset;
            curveDialog.RevertRequested -= OnCancel;
        }

        ObjRef? inputObjRef = null;
        AlignInputSurfaceInfo? validatedSurfaceInput = null;
        CurveAlignInputInfo? validatedCurveInput = null;

        try
        {
            using var previewConduit = new AlignPickPreviewConduit { Enabled = true };
            bool continuityChosenOnCommandLine;

            try
            {
                // Step 1: Pick Input surface edge OR input curve end.
                if (!TryPickInputEdgeOrCurve(
                        doc,
                        ref _lastContinuity,
                        ref _chainMasterEnabled,
                        out inputObjRef,
                        out validatedSurfaceInput,
                        out validatedCurveInput,
                        out continuityChosenOnCommandLine)
                    || host.CancelledByDialog)
                {
                    return Result.Cancel;
                }

                _continuityChosenLastRun = continuityChosenOnCommandLine;
                draftSurfDef = surfDialog.GetCurrentDefinitionSnapshot();

                if (validatedCurveInput is not null)
                {
                    DetachSurfHandlers();

                    draftCurveDef = new CurveAlignDefinition();
                    CurveAlignEditSession.ApplyUserPreferences(draftCurveDef);
                    if (userEditedSurfDialog)
                    {
                        draftCurveDef.ShowControlPolygon = draftSurfDef.ShowControlPolygon;
                        draftCurveDef.EnableProxyDisplay = draftSurfDef.EnableProxyDisplay;
                        draftCurveDef.G2Metric = draftSurfDef.G2Metric;
                        draftCurveDef.DragUpdate = draftSurfDef.DragUpdate;
                        draftCurveDef.DragSensitivity = draftSurfDef.DragSensitivity;
                        draftCurveDef.CreateHistory = draftSurfDef.CreateHistory;
                        draftCurveDef.Parameters = draftCurveDef.Parameters with
                        {
                            Continuity = continuityChosenOnCommandLine ? _lastContinuity : draftSurfDef.Parameters.Continuity,
                            LockPositionCv = draftSurfDef.Parameters.LockPositionRow,
                            Blending = draftSurfDef.Parameters.Blending,
                            ExtraCvs = draftSurfDef.Parameters.ExtraCvRows,
                            BlendFactor = draftSurfDef.Parameters.BlendFactor,
                            OppositeEndLock = draftSurfDef.Parameters.OppositeEdgeLock,
                            ExplicitControl = draftSurfDef.Parameters.ExplicitControl,
                            ModifyMode = draftSurfDef.Parameters.ModifyMode,
                            ContinuityCheck = draftSurfDef.Parameters.ContinuityCheck,
                            MakeNonRational = draftSurfDef.Parameters.MakeNonRational
                        };
                    }
                    else if (continuityChosenOnCommandLine)
                    {
                        draftCurveDef.Parameters = draftCurveDef.Parameters with
                        {
                            Continuity = _lastContinuity
                        };
                    }

                    curveDialog = new FreeformCurveAlignDialog(draftCurveDef, isEditMode: false);
                    curveDialog.SetPreSelectionMode(true, "Step 2/2: Select master curve or edge");
                    curveDialog.SetPreSelectionPrompt(
                        "Step 2/2: Select master curve or edge",
                        "Choose Surface or Isoparm on the command line for surface-interior targets.");
                    host.SwapDialog(curveDialog, preserveLocation: true);

                    onCurveParamsChanged = updated =>
                    {
                        if (updated.Parameters.Continuity != draftCurveDef.Parameters.Continuity)
                            _lastContinuity = updated.Parameters.Continuity;
                        draftCurveDef = updated;
                    };
                    onCurveSliderDragging = updated => draftCurveDef = updated;
                    onCurveRefreshView = () =>
                    {
                        if (AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 v))
                        {
                            draftCurveDef.Parameters = draftCurveDef.Parameters with
                            {
                                VectorSpec = draftCurveDef.Parameters.VectorSpec with { SavedViewDirection = v }
                            };
                            curveDialog.SyncFromDefinition(draftCurveDef, new Vector3d(v.X, v.Y, v.Z));
                        }
                    };
                    onCurveReset = () =>
                    {
                        draftCurveDef = new CurveAlignDefinition();
                        curveDialog.SyncFromDefinition(draftCurveDef);
                    };

                    curveDialog.ParametersChanged += onCurveParamsChanged;
                    curveDialog.SliderDragging += onCurveSliderDragging;
                    curveDialog.RefreshViewVectorRequested += onCurveRefreshView;
                    curveDialog.ResetRequested += onCurveReset;
                    curveDialog.RevertRequested += OnCancel;

                    Point3d activeEndPt = validatedCurveInput.AlignAtEnd
                        ? validatedCurveInput.OriginalNurbs.PointAtEnd
                        : validatedCurveInput.OriginalNurbs.PointAtStart;
                    previewConduit.SetLockedInput(validatedCurveInput.OriginalNurbs, activeEndPt);
                    doc.Views.Redraw();

                    if (!TryPickCurveMasterTarget(
                            doc,
                            validatedCurveInput.ObjectId,
                            ref _autoCosEnabled,
                            ref _lastIsoDirection,
                            curveDialog,
                            host,
                            out CurveAlignMasterSpec? curveMasterSpec,
                            out CurveAlignDefinition? masterDefTemplate)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }

                    previewConduit.Enabled = false;
                    doc.Objects.UnselectAll();
                    doc.Views.Redraw();

                    draftCurveDef = curveDialog.GetCurrentDefinitionSnapshot();
                    DetachCurveHandlers();
                    host.MarkHandedOff();
                    return LaunchCurveAlignSession(doc, inputObjRef!, curveMasterSpec!, masterDefTemplate!, draftCurveDef, curveDialog);
                }

                // Surface Align path (P0)
                previewConduit.SetLockedInputSurface(
                    validatedSurfaceInput!.InputEdgeCurve,
                    validatedSurfaceInput.SourceBrep,
                    validatedSurfaceInput.FaceIndex);
                doc.Views.Redraw();

                AlignMasterSpec? masterSpec;
                List<AlignMasterRef> masterRefs;
                inSurfaceMasterPickStep = true;
                try
                {
                    if (!TryPickMasterTarget(
                            doc,
                            validatedSurfaceInput.ObjectId,
                            validatedSurfaceInput.EdgeIndex,
                            ref _chainMasterEnabled,
                            ref _autoCosEnabled,
                            ref _lastIsoDirection,
                            previewConduit,
                            host,
                            surfDialog,
                            () => draftSurfDef.Parameters.AlignmentType,
                            SetSurfacePreSelectionAlignType,
                            out masterSpec,
                            out masterRefs)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }
                }
                finally
                {
                    inSurfaceMasterPickStep = false;
                }

                previewConduit.Enabled = false;
                doc.Objects.UnselectAll();
                doc.Views.Redraw();

                draftSurfDef = surfDialog.GetCurrentDefinitionSnapshot();
                DetachSurfHandlers();
                host.MarkHandedOff();
                return LaunchSurfaceAlignSession(doc, inputObjRef!, masterSpec!, masterRefs, draftSurfDef, userEditedPartial, surfDialog);
            }
            finally
            {
                previewConduit.Enabled = false;
                doc.Objects.UnselectAll();
                doc.Views.Redraw();
            }
        }
        finally
        {
            DetachSurfHandlers();
            DetachCurveHandlers();
            validatedSurfaceInput?.Dispose();
            validatedCurveInput?.Dispose();
            inputObjRef?.Dispose();
        }
    }

    private Result LaunchSurfaceAlignSession(
        RhinoDoc doc,
        ObjRef inputObjRef,
        AlignMasterSpec masterSpec,
        List<AlignMasterRef> masterRefs,
        AlignDefinition preConfig,
        bool userEditedPartial,
        FreeformAlignDialog existingDialog)
    {
        var solveService = new AlignSolveService();
        try
        {
            if (!solveService.Initialize(doc, inputObjRef, masterSpec, out string initError))
            {
                RhinoApp.WriteLine($"FreeformAlign: {initError}");
                solveService.Dispose();
                return Result.Failure;
            }

            var inputInfo = solveService.InputInfo!;
            var masterCtx = solveService.MasterContext;
            bool isProjectedMaster = masterSpec.IsProjectedTarget;
            bool hasMasterSurface = solveService.HasMasterSurface;
            var baseSrf = inputInfo.CoreSurface;

            double suggStart = masterCtx?.SuggestedPartialStart ?? 0.0;
            double suggEnd = masterCtx?.SuggestedPartialEnd ?? 1.0;
            bool suggestPartial = !isProjectedMaster && (suggStart > 1e-3 || suggEnd < 1.0 - 1e-3);

            AlignVectorSpec vecSpec = preConfig.Parameters.VectorSpec;
            if (isProjectedMaster && vecSpec.SavedViewDirection.Length < 1e-6 &&
                AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 viewDir))
            {
                vecSpec = vecSpec with { SavedViewDirection = viewDir };
            }

            var definition = preConfig.Clone();
            definition.InputObjectId = inputInfo.ObjectId;
            definition.InputEdgeIndex = inputInfo.EdgeIndex;
            definition.InputFaceIndex = inputInfo.FaceIndex;
            definition.InputSide = inputInfo.BoundarySide;
            definition.MasterSegments = masterRefs;
            definition.CosSupportObjectIds = new List<Guid>(masterSpec.CosSupportObjectIds);
            definition.BaseSurfaceSnapshot = AlignDefinition.CloneSurfaceData(baseSrf);

            var p = definition.Parameters;
            definition.Parameters = p with
            {
                Continuity = hasMasterSurface
                    ? (_continuityChosenLastRun ? _lastContinuity : p.Continuity)
                    : ContinuityOrder.G0,
                AlignmentType = isProjectedMaster ? SurfaceAlignmentType.Project : SurfaceAlignmentType.Edge,
                VectorSpec = vecSpec,
                Partial = userEditedPartial ? p.Partial : suggestPartial,
                PartialStart = userEditedPartial ? p.PartialStart : suggStart,
                PartialEnd = userEditedPartial ? p.PartialEnd : suggEnd
            };

            AlignEditSession.Start(doc, definition, solveService, existingDialog: existingDialog);
            return Result.Success;
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformAlign: {ex.Message}");
            solveService.Dispose();
            return Result.Failure;
        }
    }

    private Result LaunchCurveAlignSession(
        RhinoDoc doc,
        ObjRef inputObjRef,
        CurveAlignMasterSpec masterSpec,
        CurveAlignDefinition masterDefTemplate,
        CurveAlignDefinition preConfig,
        FreeformCurveAlignDialog existingDialog)
    {
        var solveService = new CurveAlignSolveService();
        try
        {
            if (!solveService.Initialize(doc, inputObjRef, masterSpec, out string initError))
            {
                RhinoApp.WriteLine($"FreeformAlign: {initError}");
                solveService.Dispose();
                return Result.Failure;
            }

            var inputInfo = solveService.InputInfo!;
            var masterCtx = solveService.MasterContext!;

            var definition = masterDefTemplate.Clone();
            definition.InputObjectId = inputInfo.ObjectId;
            definition.AlignAtEnd = inputInfo.AlignAtEnd;
            definition.MasterKind = masterCtx.Kind;
            definition.BaseCurveSnapshot = CurveAlignDefinition.CloneCurveData(inputInfo.CoreCurve);
            definition.ShowControlPolygon = preConfig.ShowControlPolygon;
            definition.EnableProxyDisplay = preConfig.EnableProxyDisplay;
            definition.G2Metric = preConfig.G2Metric;
            definition.DragUpdate = preConfig.DragUpdate;
            definition.DragSensitivity = preConfig.DragSensitivity;
            definition.CreateHistory = preConfig.CreateHistory;
            definition.Parameters = preConfig.Parameters with
            {
                AttachPoint = masterCtx.SuggestedAttachPoint,
                SurfaceAttachU = masterCtx.SuggestedSurfaceU,
                SurfaceAttachV = masterCtx.SuggestedSurfaceV
            };

            CurveAlignEditSession.Start(doc, definition, solveService, existingDialog: existingDialog);
            return Result.Success;
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformAlign: {ex.Message}");
            solveService.Dispose();
            return Result.Failure;
        }
    }

    private static bool TryPickInputEdgeOrCurve(
        RhinoDoc doc,
        ref ContinuityOrder continuity,
        ref bool chainMaster,
        out ObjRef pickedRef,
        out AlignInputSurfaceInfo? resolvedSurfaceInput,
        out CurveAlignInputInfo? resolvedCurveInput,
        out bool continuityChosen)
    {
        pickedRef = null!;
        resolvedSurfaceInput = null;
        resolvedCurveInput = null;
        continuityChosen = false;
        string[] contNames = ["G0", "G1", "G2", "G3"];

        while (true)
        {
            using var go = new GetObject();
            go.SetCommandPrompt("Select input surface edge or curve end to align");
            go.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;

            int optContIdx = go.AddOptionList("Continuity", contNames, (int)continuity);
            var optChain = new OptionToggle(chainMaster, "No", "Yes");
            go.AddOptionToggle("ChainMaster", ref optChain);

            GetResult res = go.Get();
            if (res == GetResult.Option)
            {
                if (go.OptionIndex() == optContIdx && go.Option() is { } opt)
                {
                    continuity = (ContinuityOrder)System.Math.Clamp(opt.CurrentListOptionIndex, 0, 3);
                    continuityChosen = true;
                }
                chainMaster = optChain.CurrentValue;
                continue;
            }

            if (res != GetResult.Object || go.ObjectCount == 0)
                return false;

            chainMaster = optChain.CurrentValue;
            ObjRef candidate = go.Object(0);
            doc.Objects.UnselectAll();

            // Surface edge -> Surface Align flow
            if (candidate.Edge() is not null)
            {
                if (AlignGeometryBridge.TryResolveInputEdge(doc, candidate, out var surfInfo, out string surfErr) && surfInfo is not null)
                {
                    pickedRef = candidate;
                    resolvedSurfaceInput = surfInfo;
                    return true;
                }

                candidate.Dispose();
                RhinoApp.WriteLine($"FreeformAlign: {surfErr}");
                continue;
            }

            // Standalone curve -> Curve Align flow
            if (candidate.Curve() is not null)
            {
                if (CurveAlignGeometryBridge.TryResolveInputCurve(doc, candidate, out var crvInfo, out string crvErr) && crvInfo is not null)
                {
                    pickedRef = candidate;
                    resolvedCurveInput = crvInfo;
                    return true;
                }

                candidate.Dispose();
                RhinoApp.WriteLine($"FreeformAlign: {crvErr}");
                continue;
            }

            candidate.Dispose();
            RhinoApp.WriteLine("FreeformAlign: Please select a surface boundary edge or a curve.");
        }
    }

    private static bool TryPickCurveMasterTarget(
        RhinoDoc doc,
        Guid inputCurveId,
        ref bool autoCos,
        ref int lastIsoDirection,
        FreeformCurveAlignDialog curveDialog,
        PreSelectionHost host,
        out CurveAlignMasterSpec? masterSpec,
        out CurveAlignDefinition? masterDefTemplate)
    {
        masterSpec = null;
        masterDefTemplate = null;

        while (true)
        {
            if (host.CancelledByDialog)
                return false;

            curveDialog.SetPreSelectionPrompt(
                "Step 2/2: Select master curve or edge",
                "Choose Surface or Isoparm on the command line for surface-interior targets.");

            using var go = new GetObject();
            go.SetCommandPrompt("Select master curve or surface edge (or choose Surface / Isoparm)");
            go.GeometryFilter = ObjectType.Curve | ObjectType.EdgeFilter;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            go.SetCustomGeometryFilter((rhObj, _, _) => rhObj is not null && rhObj.Id != inputCurveId);

            var optCos = new OptionToggle(autoCos, "No", "Yes");
            go.AddOptionToggle("AutoCOS", ref optCos);
            int optSurf = go.AddOption("Surface");
            int optIso = go.AddOption("Isoparm");

            GetResult res = go.Get();
            if (host.CancelledByDialog)
                return false;

            if (res == GetResult.Option)
            {
                autoCos = optCos.CurrentValue;
                if (go.OptionIndex() == optSurf)
                {
                    curveDialog.SetPreSelectionPrompt(
                        "Step 2/2 [Surface]: Click a target surface near the attach point",
                        "Press Esc to return to curve/edge selection.");
                    if (TryPickCurveMasterSurfaceInterior(doc, inputCurveId, host, out masterSpec, out masterDefTemplate))
                        return true;
                    if (host.CancelledByDialog)
                        return false;
                }
                else if (go.OptionIndex() == optIso)
                {
                    curveDialog.SetPreSelectionPrompt(
                        "Step 2/2 [Isoparm]: Select master surface, then pick isoparm",
                        "Press Esc to return to curve/edge selection.");
                    if (TryPickMasterIsoparm(doc, inputCurveId, ref lastIsoDirection, host, out var surfIsoSpec, out var isoRefs) &&
                        surfIsoSpec?.Isoparm is { } iso && isoRefs.Count > 0)
                    {
                        masterSpec = CurveAlignMasterSpec.FromIsoparm(
                            iso.SurfaceObjectId,
                            iso.FaceIndex,
                            iso.IsoDirection,
                            iso.NormalizedConstantParam,
                            iso.ReverseDirection);
                        masterDefTemplate = new CurveAlignDefinition
                        {
                            MasterKind = CurveAlignMasterKind.SurfaceEdgeOrIsoparm,
                            MasterObjectId = iso.SurfaceObjectId,
                            MasterFaceIndex = iso.FaceIndex,
                            MasterIsIsoparm = true,
                            MasterIsoDirection = iso.IsoDirection,
                            MasterIsoParam = iso.NormalizedConstantParam
                        };
                        return true;
                    }
                    if (host.CancelledByDialog)
                        return false;
                }
                continue;
            }

            if (res != GetResult.Object || go.ObjectCount == 0)
                return false;

            autoCos = optCos.CurrentValue;
            using ObjRef masterRef = go.Object(0);
            doc.Objects.UnselectAll();

            if (masterRef.ObjectId == inputCurveId)
            {
                const string msg = "Master geometry cannot be the same curve as the input curve.";
                RhinoApp.WriteLine($"FreeformAlign: {msg}");
                curveDialog.SetPreSelectionPrompt("Step 2/2: Select master curve or edge", msg, isWarning: true);
                continue;
            }

            // Case 1: Brep Edge
            if (masterRef.Edge() is not null)
            {
                var seg = ExtractSegmentRef(masterRef);
                masterSpec = CurveAlignMasterSpec.FromSegment(seg);
                masterDefTemplate = new CurveAlignDefinition
                {
                    MasterKind = CurveAlignMasterKind.SurfaceEdgeOrIsoparm,
                    MasterObjectId = seg.ObjectId,
                    MasterEdgeIndex = seg.EdgeIndex,
                    MasterFaceIndex = seg.FaceIndex
                };
                return true;
            }

            // Case 2: Standalone Curve (with optional Curve-on-Surface auto-detection)
            if (masterRef.Curve() is not null)
            {
                var seg = new BoundarySegmentRef(masterRef.ObjectId, -1, -1);
                if (autoCos)
                {
                    var resolved = CosSupportResolver.ResolveCosSupportsInteractive(
                        doc, [seg], "Master", autoCos: true, forcePickSupport: false, out int cosCount);
                    if (resolved.Count > 0)
                        seg = resolved[0];
                    if (cosCount > 0)
                    {
                        RhinoApp.WriteLine("FreeformAlign: Detected Curve-on-Surface (COS) master -> Surface U/V & Vector modes enabled.");
                    }
                    else if (!seg.IsCurveOnSurface && masterRef.Curve() is { } masterCrv &&
                        CosSupportResolver.TryFindMultiSurfaceSupports(
                            doc,
                            masterCrv,
                            CosSupportResolver.GetDefaultCosTolerance(doc),
                            inputCurveId,
                            out _,
                            out Guid primarySupId,
                            out int primaryFaceIdx,
                            out int distinctFaces))
                    {
                        seg = seg with { SupportObjectId = primarySupId, SupportFaceIndex = primaryFaceIdx };
                        RhinoApp.WriteLine($"FreeformAlign: Detected multi-surface Curve-on-Surface (COS) master ({distinctFaces} face(s)) -> Surface U/V & Vector modes enabled.");
                    }
                }

                masterSpec = CurveAlignMasterSpec.FromSegment(seg);
                masterDefTemplate = new CurveAlignDefinition
                {
                    MasterKind = CurveAlignMasterKind.Curve,
                    MasterObjectId = seg.ObjectId,
                    MasterEdgeIndex = -1,
                    MasterFaceIndex = -1,
                    MasterSupportObjectId = seg.SupportObjectId,
                    MasterSupportFaceIndex = seg.SupportFaceIndex
                };
                return true;
            }

            const string errMsg = "Could not resolve master curve or surface edge.";
            RhinoApp.WriteLine($"FreeformAlign: {errMsg}");
            curveDialog.SetPreSelectionPrompt("Step 2/2: Select master curve or edge", errMsg, isWarning: true);
        }
    }

    private static bool TryPickCurveMasterSurfaceInterior(
        RhinoDoc doc,
        Guid inputCurveId,
        PreSelectionHost host,
        out CurveAlignMasterSpec? masterSpec,
        out CurveAlignDefinition? masterDefTemplate)
    {
        masterSpec = null;
        masterDefTemplate = null;

        while (true)
        {
            if (host.CancelledByDialog)
                return false;

            using var go = new GetObject();
            go.SetCommandPrompt("Select target surface near the desired attach point");
            go.GeometryFilter = ObjectType.Surface;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            go.SetCustomGeometryFilter((rhObj, _, _) => rhObj is not null && rhObj.Id != inputCurveId);

            GetResult res = go.Get();
            if (host.CancelledByDialog || res != GetResult.Object || go.ObjectCount == 0)
                return false;

            using ObjRef faceRef = go.Object(0);
            doc.Objects.UnselectAll();

            if (faceRef.ObjectId == inputCurveId)
                continue;

            if (TryBuildSurfaceInteriorMaster(faceRef, out masterSpec, out masterDefTemplate))
                return true;

            RhinoApp.WriteLine("FreeformAlign: Could not resolve the selected surface.");
        }
    }

    private static bool TryBuildSurfaceInteriorMaster(
        ObjRef faceRef,
        out CurveAlignMasterSpec? masterSpec,
        out CurveAlignDefinition? masterDefTemplate)
    {
        masterSpec = null;
        masterDefTemplate = null;

        BrepFace? face = faceRef.Face();
        Brep? tempBrep = null;
        bool ownsBrep = false;
        int faceIdx = face?.FaceIndex ?? 0;

        try
        {
            if (face is null &&
                RhinoEdgeSampler.TryResolveBrep(faceRef.Object()?.Geometry, out tempBrep, out ownsBrep) &&
                tempBrep is not null && tempBrep.Faces.Count > 0)
            {
                faceIdx = System.Math.Clamp(faceRef.GeometryComponentIndex.Index, 0, tempBrep.Faces.Count - 1);
                face = tempBrep.Faces[faceIdx];
            }

            if (face is null)
                return false;

            Surface surf = face.UnderlyingSurface();
            double normU = 0.5;
            double normV = 0.5;
            Point3d pickPt = faceRef.SelectionPoint();
            if (pickPt.IsValid && surf.ClosestPoint(pickPt, out double u, out double v))
            {
                Interval du = surf.Domain(0);
                Interval dv = surf.Domain(1);
                if (du.Length > 1e-12)
                    normU = System.Math.Clamp(du.NormalizedParameterAt(u), 0.0, 1.0);
                if (dv.Length > 1e-12)
                    normV = System.Math.Clamp(dv.NormalizedParameterAt(v), 0.0, 1.0);
            }

            masterSpec = CurveAlignMasterSpec.FromSurfaceInterior(faceRef.ObjectId, faceIdx, normU, normV);
            masterDefTemplate = new CurveAlignDefinition
            {
                MasterKind = CurveAlignMasterKind.SurfaceInterior,
                MasterObjectId = faceRef.ObjectId,
                MasterFaceIndex = faceIdx
            };
            return true;
        }
        finally
        {
            if (ownsBrep)
                tempBrep?.Dispose();
        }
    }

    private enum ProjectPickOutcome
    {
        Picked,
        SwitchToEdge,
        SwitchToIsoparm,
        RestartRequested,
        Cancelled
    }

    private static bool TryPickMasterTarget(
        RhinoDoc doc,
        Guid inputObjectId,
        int inputEdgeIndex,
        ref bool chainMaster,
        ref bool autoCos,
        ref int lastIsoDirection,
        AlignPickPreviewConduit previewConduit,
        PreSelectionHost host,
        FreeformAlignDialog surfDialog,
        Func<SurfaceAlignmentType> getAlignmentType,
        Action<SurfaceAlignmentType> setAlignmentType,
        out AlignMasterSpec? masterSpec,
        out List<AlignMasterRef> masterRefs)
    {
        masterSpec = null;
        masterRefs = new List<AlignMasterRef>();
        double gapTol = System.Math.Max(doc.ModelAbsoluteTolerance * 20.0, 0.05);
        string? pendingWarning = null;

        while (true)
        {
            if (host.CancelledByDialog)
                return false;

            SurfaceAlignmentType activeAlignType = getAlignmentType();
            if (activeAlignType == SurfaceAlignmentType.Project)
            {
                pendingWarning = null;
                surfDialog.SetPreSelectionPrompt(
                    "Step 2/2 [Project]: Select target surface(s), then Enter",
                    "Switch Align Type to Edge to pick a master edge or curve, or choose Edge / Isoparm.");

                var outcome = TryPickProjectTargetSurfaces(doc, inputObjectId, host, out masterSpec, out masterRefs);
                switch (outcome)
                {
                    case ProjectPickOutcome.Picked:
                        return true;
                    case ProjectPickOutcome.RestartRequested:
                        continue;
                    case ProjectPickOutcome.SwitchToEdge:
                        setAlignmentType(SurfaceAlignmentType.Edge);
                        continue;
                    case ProjectPickOutcome.SwitchToIsoparm:
                        surfDialog.SetPreSelectionPrompt(
                            "Step 2/2 [Isoparm]: Select master surface, then pick isoparm",
                            "Press Esc to return to Step 2 selection.");
                        if (TryPickMasterIsoparm(doc, inputObjectId, ref lastIsoDirection, host, out masterSpec, out masterRefs))
                        {
                            setAlignmentType(SurfaceAlignmentType.Edge);
                            return true;
                        }
                        if (host.CancelledByDialog)
                            return false;
                        host.ConsumePickerRestart();
                        RhinoApp.SetFocusToMainWindow(doc);
                        continue;
                    default:
                        return false;
                }
            }

            if (pendingWarning is not null)
            {
                surfDialog.SetPreSelectionPrompt("Step 2/2 [Edge]: Click a master edge or curve", pendingWarning, isWarning: true);
                pendingWarning = null;
            }
            else
            {
                surfDialog.SetPreSelectionPrompt(
                    "Step 2/2 [Edge]: Click a master edge or curve",
                    "Switch Align Type to Project to pick target surface(s), or choose Isoparm / Project.");
            }

            using var go = new GetObject();
            go.SetCommandPrompt(chainMaster
                ? "Select master surface edge to chain, or curve"
                : "Select master surface edge or curve");
            go.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            // Exclude only the exact input edge sub-object so Rhino still descends into Breps for SubObjectSelect.
            go.SetCustomGeometryFilter((rhObj, geometry, ci) =>
            {
                if (rhObj is null)
                    return false;

                if (rhObj.Id == inputObjectId &&
                    ((ci.ComponentIndexType == ComponentIndexType.BrepEdge && ci.Index == inputEdgeIndex) ||
                     (geometry is BrepEdge edge && edge.EdgeIndex == inputEdgeIndex)))
                {
                    return false;
                }

                return true;
            });

            var optChain = new OptionToggle(chainMaster, "No", "Yes");
            var optAutoCos = new OptionToggle(autoCos, "No", "Yes");
            go.AddOptionToggle("ChainMaster", ref optChain);
            go.AddOptionToggle("AutoCOS", ref optAutoCos);
            int optIsoIdx = go.AddOption("Isoparm");
            int optProjectIdx = go.AddOption("Project");

            GetResult res = go.Get();
            if (host.CancelledByDialog)
                return false;
            if (host.ConsumePickerRestart())
            {
                RhinoApp.SetFocusToMainWindow(doc);
                continue;
            }

            if (res == GetResult.Option)
            {
                chainMaster = optChain.CurrentValue;
                autoCos = optAutoCos.CurrentValue;
                if (go.OptionIndex() == optIsoIdx)
                {
                    surfDialog.SetPreSelectionPrompt(
                        "Step 2/2 [Isoparm]: Select master surface, then pick isoparm",
                        "Press Esc to return to Step 2 selection.");
                    if (TryPickMasterIsoparm(doc, inputObjectId, ref lastIsoDirection, host, out masterSpec, out masterRefs))
                        return true;
                    if (host.CancelledByDialog)
                        return false;
                    host.ConsumePickerRestart();
                    RhinoApp.SetFocusToMainWindow(doc);
                }
                else if (go.OptionIndex() == optProjectIdx)
                {
                    setAlignmentType(SurfaceAlignmentType.Project);
                }
                continue;
            }

            if (res != GetResult.Object || go.ObjectCount == 0)
                return false;

            chainMaster = optChain.CurrentValue;
            autoCos = optAutoCos.CurrentValue;
            using ObjRef picked = go.Object(0);
            doc.Objects.UnselectAll();

            var seed = ExtractSegmentRef(picked);
            if (seed.ObjectId == inputObjectId && seed.EdgeIndex == inputEdgeIndex)
            {
                pendingWarning = "Cannot align an edge onto itself — pick another surface edge or curve.";
                RhinoApp.WriteLine($"FreeformAlign: {pendingWarning}");
                continue;
            }

            List<BoundarySegmentRef> segs;
            if (chainMaster && seed.EdgeIndex >= 0)
            {
                var forbidden = new HashSet<(Guid, int)> { (inputObjectId, inputEdgeIndex) };
                var chained = BoundaryChainSampler.AutoChainTangentEdges(doc, seed, gapTol, angleToleranceDeg: 18.0);
                segs = new List<BoundarySegmentRef>(chained.Count);
                foreach (var s in chained)
                {
                    if (!forbidden.Contains((s.ObjectId, s.EdgeIndex)))
                        segs.Add(s);
                }

                if (segs.Count == 0)
                    segs.Add(seed);

                previewConduit.SetMasterChain(doc, segs);
                doc.Views.Redraw();
                RhinoApp.WriteLine($"FreeformAlign: Auto-chained {segs.Count} master segment(s). Press Enter to confirm or click another edge to repick.");

                using var goConfirm = new GetOption();
                goConfirm.SetCommandPrompt($"Press Enter to accept master chain ({segs.Count} segs), or choose Repick");
                goConfirm.AcceptNothing(true);
                int optRepick = goConfirm.AddOption("Repick");
                GetResult cRes = goConfirm.Get();
                if (host.CancelledByDialog)
                    return false;
                if (host.ConsumePickerRestart())
                {
                    previewConduit.SetMasterChain(doc, Array.Empty<BoundarySegmentRef>());
                    doc.Views.Redraw();
                    RhinoApp.SetFocusToMainWindow(doc);
                    continue;
                }
                if (cRes == GetResult.Cancel)
                    return false;
                if (cRes == GetResult.Option && goConfirm.OptionIndex() == optRepick)
                {
                    previewConduit.SetMasterChain(doc, Array.Empty<BoundarySegmentRef>());
                    doc.Views.Redraw();
                    continue;
                }
            }
            else
            {
                segs = new List<BoundarySegmentRef> { seed };
            }

            // Automatically detect Curve-on-Surface support faces (single or multi-surface) for standalone master curves.
            List<Guid>? cosSupportIds = null;
            if (autoCos)
            {
                segs = CosSupportResolver.ResolveCosSupportsInteractive(
                    doc, segs, "Master", autoCos: true, forcePickSupport: false, out int cosCount);
                if (cosCount > 0)
                {
                    RhinoApp.WriteLine($"FreeformAlign: Detected {cosCount} Curve-on-Surface (COS) master segment(s) -> G0–G3 enabled.");
                }
                else if (segs.Count == 1 && segs[0].EdgeIndex < 0 && !segs[0].IsCurveOnSurface)
                {
                    var crvObj = doc.Objects.FindId(segs[0].ObjectId);
                    if (crvObj?.Geometry is Curve masterCurve &&
                        CosSupportResolver.TryFindMultiSurfaceSupports(
                            doc,
                            masterCurve,
                            CosSupportResolver.GetDefaultCosTolerance(doc),
                            inputObjectId,
                            out List<Guid> multiSupports,
                            out Guid primarySupId,
                            out int primaryFaceIdx,
                            out int distinctFaces))
                    {
                        segs[0] = segs[0] with { SupportObjectId = primarySupId, SupportFaceIndex = primaryFaceIdx };
                        cosSupportIds = multiSupports;
                        RhinoApp.WriteLine($"FreeformAlign: Detected multi-surface Curve-on-Surface (COS) master across {multiSupports.Count} surface(s) ({distinctFaces} face(s)) -> G0–G3 enabled.");
                    }
                }
            }

            bool isChain = segs.Count > 1;
            masterRefs = new List<AlignMasterRef>(segs.Count);
            foreach (var s in segs)
            {
                var kind = isChain
                    ? AlignMasterKind.EdgeChain
                    : (s.EdgeIndex >= 0 ? AlignMasterKind.SurfaceEdge : AlignMasterKind.FreeCurve);
                masterRefs.Add(new AlignMasterRef(kind, s.ObjectId, s.EdgeIndex, s.FaceIndex, 0, 0.5, s.SupportObjectId, s.SupportFaceIndex));
            }

            masterSpec = AlignMasterSpec.FromSegments(segs, cosSupportIds);
            return true;
        }
    }

    private static ProjectPickOutcome TryPickProjectTargetSurfaces(
        RhinoDoc doc,
        Guid inputObjectId,
        PreSelectionHost host,
        out AlignMasterSpec? masterSpec,
        out List<AlignMasterRef> masterRefs)
    {
        masterSpec = null;
        masterRefs = new List<AlignMasterRef>();

        while (true)
        {
            if (host.CancelledByDialog)
                return ProjectPickOutcome.Cancelled;

            using var go = new GetObject();
            go.SetCommandPrompt("Select target surface(s) to project onto, then press Enter");
            go.GeometryFilter = ObjectType.Surface | ObjectType.Brep | ObjectType.Extrusion;
            go.SubObjectSelect = false;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            go.SetCustomGeometryFilter((rhObj, _, _) => rhObj is not null && rhObj.Id != inputObjectId);

            int optEdgeIdx = go.AddOption("Edge");
            int optIsoIdx = go.AddOption("Isoparm");

            GetResult res = go.GetMultiple(1, 0);
            doc.Objects.UnselectAll();

            if (host.CancelledByDialog)
                return ProjectPickOutcome.Cancelled;
            if (host.ConsumePickerRestart())
            {
                RhinoApp.SetFocusToMainWindow(doc);
                return ProjectPickOutcome.RestartRequested;
            }

            if (res == GetResult.Option)
            {
                if (go.OptionIndex() == optEdgeIdx)
                    return ProjectPickOutcome.SwitchToEdge;
                if (go.OptionIndex() == optIsoIdx)
                    return ProjectPickOutcome.SwitchToIsoparm;
                continue;
            }

            if (res != GetResult.Object || go.ObjectCount == 0)
                return ProjectPickOutcome.Cancelled;

            var targetIds = new List<Guid>(go.ObjectCount);
            var seen = new HashSet<Guid>();
            for (int i = 0; i < go.ObjectCount; i++)
            {
                using ObjRef objRef = go.Object(i);
                if (objRef.ObjectId != Guid.Empty && objRef.ObjectId != inputObjectId && seen.Add(objRef.ObjectId))
                {
                    targetIds.Add(objRef.ObjectId);
                    masterRefs.Add(new AlignMasterRef(AlignMasterKind.ProjectedSurface, objRef.ObjectId));
                }
            }

            if (targetIds.Count == 0)
                return ProjectPickOutcome.Cancelled;

            masterSpec = AlignMasterSpec.FromProjectedTargets(targetIds);
            return ProjectPickOutcome.Picked;
        }
    }

    private static bool TryPickMasterIsoparm(
        RhinoDoc doc,
        Guid inputObjectId,
        ref int lastIsoDirection,
        PreSelectionHost? host,
        out AlignMasterSpec? masterSpec,
        out List<AlignMasterRef> masterRefs)
    {
        masterSpec = null;
        masterRefs = new List<AlignMasterRef>();

        using var goFace = new GetObject();
        goFace.SetCommandPrompt("Select master surface for isoparm alignment");
        goFace.GeometryFilter = ObjectType.Surface;
        goFace.SubObjectSelect = true;
        goFace.EnablePreSelect(false, true);
        goFace.DeselectAllBeforePostSelect = true;
        goFace.SetCustomGeometryFilter((rhObj, _, _) => rhObj is not null && rhObj.Id != inputObjectId);

        GetResult fRes = goFace.Get();
        if (host?.CancelledByDialog == true || fRes != GetResult.Object || goFace.ObjectCount == 0)
            return false;

        ObjRef faceRef = goFace.Object(0);
        Guid surfId = faceRef.ObjectId;
        doc.Objects.UnselectAll();

        if (surfId == inputObjectId)
        {
            RhinoApp.WriteLine("FreeformAlign: Master isoparm surface cannot be the same object as the input surface.");
            return false;
        }

        BrepFace? face = faceRef.Face();
        Brep? tempBrep = null;
        bool ownsBrep = false;
        int faceIdx = face?.FaceIndex ?? 0;

        try
        {
            if (face is null &&
                RhinoEdgeSampler.TryResolveBrep(faceRef.Object()?.Geometry, out tempBrep, out ownsBrep) &&
                tempBrep is not null && tempBrep.Faces.Count > 0)
            {
                faceIdx = System.Math.Clamp(faceRef.GeometryComponentIndex.Index, 0, tempBrep.Faces.Count - 1);
                face = tempBrep.Faces[faceIdx];
            }

            if (face is null)
            {
                RhinoApp.WriteLine("FreeformAlign: Could not resolve a surface face for isoparm selection.");
                return false;
            }

            using var gp = new MasterIsoparmGetPoint(face) { IsoDirection = lastIsoDirection == 1 ? 1 : 0 };
            gp.SetCommandPrompt("Pick master isoparm location on surface");
            gp.Constrain(face, allowPickingPointOffObject: false);
            var dirToggle = new OptionToggle(gp.IsoDirection == 1, "U", "V");
            gp.AddOptionToggle("Direction", ref dirToggle);

            while (true)
            {
                GetResult pRes = gp.Get();
                if (host?.CancelledByDialog == true)
                    return false;
                if (pRes == GetResult.Option)
                {
                    gp.IsoDirection = dirToggle.CurrentValue ? 1 : 0;
                    lastIsoDirection = gp.IsoDirection;
                    continue;
                }

                if (pRes != GetResult.Point)
                    return false;

                Point3d pt = gp.Point();
                Surface surf = face.UnderlyingSurface();
                if (!surf.ClosestPoint(pt, out double u, out double v))
                    return false;

                int isoDir = gp.IsoDirection == 1 ? 1 : 0;
                lastIsoDirection = isoDir;
                double constParam = isoDir == 0 ? v : u;
                double normConst = RhinoCurveEndpointSampler.ParameterToNormalizedFraction(surf.Domain(1 - isoDir), constParam);

                masterSpec = AlignMasterSpec.FromIsoparm(surfId, faceIdx, isoDir, normConst);
                masterRefs = new List<AlignMasterRef>
                {
                    new(AlignMasterKind.SurfaceIsoparm, surfId, -1, faceIdx, isoDir, normConst)
                };
                return true;
            }
        }
        finally
        {
            if (ownsBrep)
                tempBrep?.Dispose();
        }
    }

    private static BoundarySegmentRef ExtractSegmentRef(ObjRef objRef)
    {
        var edge = objRef.Edge();
        int edgeIdx = edge?.EdgeIndex ?? -1;
        int faceIdx = -1;

        if (edge is not null)
        {
            var brep = objRef.Brep() ?? edge.Brep;
            bool ownsBrep = false;
            if (brep is null &&
                RhinoEdgeSampler.TryResolveBrep(objRef.Object()?.Geometry, out var resolvedBrep, out ownsBrep))
            {
                brep = resolvedBrep;
            }

            try
            {
                if (brep is not null && edgeIdx >= 0 && edgeIdx < brep.Edges.Count)
                {
                    var resolvedEdge = brep.Edges[edgeIdx];
                    int[] adjFaces = resolvedEdge.AdjacentFaces();
                    // Only pin faceIdx for naked/single-face edges; leave -1 for shared polysurface edges
                    // so AlignGeometryBridge.ResolveBestMasterFaceIndex selects the approach-aligned face.
                    if (adjFaces is { Length: 1 })
                        faceIdx = adjFaces[0];
                }
            }
            finally
            {
                if (ownsBrep)
                    brep?.Dispose();
            }
        }

        return new BoundarySegmentRef(objRef.ObjectId, edgeIdx, faceIdx);
    }

    private sealed class MasterIsoparmGetPoint : GetPoint
    {
        private readonly BrepFace _face;
        public int IsoDirection { get; set; }

        public MasterIsoparmGetPoint(BrepFace face) => _face = face;

        protected override void OnDynamicDraw(GetPointDrawEventArgs e)
        {
            base.OnDynamicDraw(e);
            if (!_face.ClosestPoint(e.CurrentPoint, out double u, out double v))
                return;

            int isoDir = IsoDirection == 1 ? 1 : 0;
            double constParam = isoDir == 0 ? v : u;
            using Curve? isoCurve = _face.IsoCurve(isoDir, constParam);
            if (isoCurve is not null)
                e.Display.DrawCurve(isoCurve, System.Drawing.Color.Yellow, 3);
            e.Display.DrawPoint(e.CurrentPoint, PointStyle.RoundControlPoint, 6, System.Drawing.Color.Yellow);
        }
    }

    private sealed class AlignPickPreviewConduit : DisplayConduit, IDisposable
    {
        private Curve? _lockedInputCurve;
        private Brep? _lockedInputBrep;
        private Point3d _lockedInputEndMarker = Point3d.Unset;
        private Point3d _lockedInputLabelPoint = Point3d.Unset;
        private readonly DisplayMaterial _inputSurfaceMaterial = new()
        {
            Diffuse = Color.FromArgb(40, 170, 255),
            BackDiffuse = Color.FromArgb(40, 170, 255),
            Emission = Color.FromArgb(15, 90, 160),
            BackEmission = Color.FromArgb(15, 90, 160),
            Transparency = 0.78,
            BackTransparency = 0.78,
            Specular = Color.Black,
            BackSpecular = Color.Black,
            Shine = 0.0,
            IsTwoSided = true
        };
        private readonly List<Curve> _masterChainCurves = new();

        public void SetLockedInput(Curve inputCurve, Point3d? activeEndMarker = null)
        {
            _lockedInputCurve?.Dispose();
            _lockedInputBrep?.Dispose();
            _lockedInputBrep = null;
            _lockedInputCurve = inputCurve.DuplicateCurve();
            _lockedInputEndMarker = activeEndMarker ?? Point3d.Unset;
            _lockedInputLabelPoint = activeEndMarker ?? inputCurve.PointAtNormalizedLength(0.5);
        }

        public void SetLockedInputSurface(Curve inputEdgeCurve, Brep sourceBrep, int faceIndex)
        {
            _lockedInputCurve?.Dispose();
            _lockedInputBrep?.Dispose();
            _lockedInputCurve = inputEdgeCurve.DuplicateCurve();
            _lockedInputBrep = sourceBrep.DuplicateBrep();
            _lockedInputEndMarker = Point3d.Unset;

            Point3d edgeMid = inputEdgeCurve.PointAtNormalizedLength(0.5);
            Point3d labelPt = edgeMid;
            if (sourceBrep.Faces.Count > 0)
            {
                int clampedFaceIdx = System.Math.Clamp(faceIndex, 0, sourceBrep.Faces.Count - 1);
                BrepFace face = sourceBrep.Faces[clampedFaceIdx];
                Interval du = face.Domain(0);
                Interval dv = face.Domain(1);
                Point3d faceCenter = face.PointAt(du.Mid, dv.Mid);
                if (edgeMid.IsValid && faceCenter.IsValid)
                {
                    Point3d shifted = edgeMid + (faceCenter - edgeMid) * 0.30;
                    if (face.ClosestPoint(shifted, out double cu, out double cv))
                    {
                        Point3d onFace = face.PointAt(cu, cv);
                        if (onFace.IsValid)
                            labelPt = onFace;
                    }
                    else
                    {
                        labelPt = shifted;
                    }
                }
            }

            _lockedInputLabelPoint = labelPt;
        }

        public void SetMasterChain(RhinoDoc doc, IReadOnlyList<BoundarySegmentRef> segs)
        {
            foreach (var c in _masterChainCurves) c.Dispose();
            _masterChainCurves.Clear();

            foreach (var seg in segs)
            {
                var obj = doc.Objects.FindId(seg.ObjectId);
                if (obj is null) continue;
                var crv = BoundaryChainSampler.ExtractCurvePublic(obj.Geometry, seg.EdgeIndex);
                if (crv is not null)
                    _masterChainCurves.Add(crv);
            }
        }

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            base.CalculateBoundingBox(e);
            if (_lockedInputCurve is not null)
                e.IncludeBoundingBox(_lockedInputCurve.GetBoundingBox(false));
            if (_lockedInputBrep is not null)
                e.IncludeBoundingBox(_lockedInputBrep.GetBoundingBox(false));
            if (_lockedInputEndMarker.IsValid)
                e.IncludeBoundingBox(new BoundingBox(_lockedInputEndMarker, _lockedInputEndMarker));
            if (_lockedInputLabelPoint.IsValid)
                e.IncludeBoundingBox(new BoundingBox(_lockedInputLabelPoint, _lockedInputLabelPoint));
            foreach (var c in _masterChainCurves)
                e.IncludeBoundingBox(c.GetBoundingBox(false));
        }

        protected override void PostDrawObjects(DrawEventArgs e)
        {
            if (_lockedInputBrep is null)
                return;

            e.Display.DrawBrepShaded(_lockedInputBrep, _inputSurfaceMaterial);
            e.Display.DrawBrepWires(_lockedInputBrep, Color.FromArgb(140, 50, 185, 255), 0);
        }

        protected override void DrawOverlay(DrawEventArgs e)
        {
            if (_lockedInputCurve is not null)
                e.Display.DrawCurve(_lockedInputCurve, Color.DeepSkyBlue, 4);
            if (_lockedInputEndMarker.IsValid)
                e.Display.DrawPoint(_lockedInputEndMarker, PointStyle.RoundControlPoint, 8, Color.Yellow);
            if (_lockedInputLabelPoint.IsValid &&
                ConduitPrimitives.IsPointInFrontOfNearPlane(e.Display.Viewport, _lockedInputLabelPoint))
            {
                e.Display.DrawDot(_lockedInputLabelPoint, "Input", Color.FromArgb(20, 130, 215), Color.White);
            }

            foreach (var c in _masterChainCurves)
                e.Display.DrawCurve(c, Color.Yellow, 4);
        }

        public void Dispose()
        {
            Enabled = false;
            _lockedInputCurve?.Dispose();
            _lockedInputCurve = null;
            _lockedInputBrep?.Dispose();
            _lockedInputBrep = null;
            _lockedInputEndMarker = Point3d.Unset;
            _lockedInputLabelPoint = Point3d.Unset;
            _inputSurfaceMaterial.Dispose();
            foreach (var c in _masterChainCurves) c.Dispose();
            _masterChainCurves.Clear();
        }
    }
}
