using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Symmetry Plane Align command supporting both Surface natural boundary edges and Curve endpoints,
/// aligning G0–G3 across World XZ (Y=0 default), World YZ, World XY, CPlane, or a Picked Plane,
/// with live Mirror Preview, Plan A scale handles, and native/In-Place construction history.
/// </summary>
public sealed class FreeformSymmetryAlignCommand : Command
{
    public static FreeformSymmetryAlignCommand? Instance { get; private set; }

    public FreeformSymmetryAlignCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformSymmetryAlign";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        SymmetryAlignHistoryHandler.TryReplayHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        var draftDef = new SymmetryAlignDefinition { IsCurve = false };
        FreeformBlendPlugin.Instance?.ApplySymmetryAlignUserPreferences(draftDef);

        var dialog = new FreeformSymmetryAlignDialog(draftDef, isEditMode: false);
        dialog.SetPreSelectionMode(true, "Select surface natural edge or curve end");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(SymmetryAlignDefinition updated) => draftDef = updated;
        void OnSliderDragging(SymmetryAlignDefinition updated) => draftDef = updated;
        void OnReset()
        {
            draftDef = new SymmetryAlignDefinition { IsCurve = false };
            dialog.SyncFromDefinition(draftDef);
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.SliderDragging -= OnSliderDragging;
            dialog.ResetRequested -= OnReset;
            dialog.RevertRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.SliderDragging += OnSliderDragging;
        dialog.ResetRequested += OnReset;
        dialog.RevertRequested += OnCancel;

        try
        {
            while (true)
            {
                if (host.CancelledByDialog)
                    return Result.Cancel;

                using var go = new GetObject();
                go.SetCommandPrompt("Select a surface natural edge or curve end to align to symmetry plane");
                go.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
                go.SubObjectSelect = true;
                go.EnablePreSelect(false, true);
                go.DeselectAllBeforePostSelect = true;

                GetResult res = go.Get();
                if (host.CancelledByDialog || res != GetResult.Object || go.ObjectCount == 0)
                    return Result.Cancel;

                using ObjRef pickedRef = go.Object(0);
                doc.Objects.UnselectAll();

                bool isEdge = pickedRef.Edge() is not null || pickedRef.Trim()?.Edge is not null;
                var solveService = new SymmetryAlignSolveService();
                try
                {
                    if (isEdge)
                    {
                        if (!solveService.InitializeSurface(doc, pickedRef, out string err) || solveService.SurfaceInputInfo is null)
                        {
                            RhinoApp.WriteLine($"FreeformSymmetryAlign: {err}");
                            solveService.Dispose();
                            continue;
                        }

                        var info = solveService.SurfaceInputInfo;
                        var def = dialog.GetCurrentDefinitionSnapshot();
                        def.IsCurve = false;
                        def.InputObjectId = info.ObjectId;
                        def.InputEdgeIndex = info.EdgeIndex;
                        def.InputFaceIndex = info.FaceIndex;
                        def.InputSide = info.BoundarySide;
                        def.BaseSurfaceSnapshot = AlignDefinition.CloneSurfaceData(info.CoreSurface);

                        doc.Views.Redraw();
                        DetachHandlers();
                        host.MarkHandedOff();
                        SymmetryAlignEditSession.Start(doc, def, solveService, existingDialog: dialog);
                        return Result.Success;
                    }

                    if (pickedRef.Curve() is not null)
                    {
                        if (!solveService.InitializeCurve(doc, pickedRef, out string err) || solveService.CurveInputInfo is null)
                        {
                            RhinoApp.WriteLine($"FreeformSymmetryAlign: {err}");
                            solveService.Dispose();
                            continue;
                        }

                        var info = solveService.CurveInputInfo;
                        var def = dialog.GetCurrentDefinitionSnapshot();
                        def.IsCurve = true;
                        def.InputObjectId = info.ObjectId;
                        def.AlignAtEnd = info.AlignAtEnd;
                        def.BaseCurveSnapshot = CurveAlignDefinition.CloneCurveData(info.CoreCurve);

                        doc.Views.Redraw();
                        DetachHandlers();
                        var curveDialog = new FreeformSymmetryAlignDialog(def, isEditMode: false);
                        host.SwapDialog(curveDialog, preserveLocation: true);
                        host.MarkHandedOff();
                        SymmetryAlignEditSession.Start(doc, def, solveService, existingDialog: curveDialog);
                        return Result.Success;
                    }

                    solveService.Dispose();
                    RhinoApp.WriteLine("FreeformSymmetryAlign: Please select a surface natural boundary edge or an open curve.");
                }
                catch (Exception ex)
                {
                    RhinoApp.WriteLine($"FreeformSymmetryAlign: {ex.Message}");
                    solveService.Dispose();
                    return Result.Failure;
                }
            }
        }
        finally
        {
            DetachHandlers();
        }
    }
}
