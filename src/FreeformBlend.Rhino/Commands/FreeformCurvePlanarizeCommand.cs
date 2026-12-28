using System;
using System.Collections.Generic;
using FreeformBlend.Core.PlanarizeCurve;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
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
/// Autodesk Alias 2026-style Curve Edit > Curve Planarize command for Rhino 9.
/// Accepts one or more standalone curves or surface edges, supports Best (with Lock Ends),
/// View, and active CPlane projection modes, Keep Originals toggle, green Proxy Display,
/// Check Deviation, Show Plane, and atomic Rhino Undo commit.
/// </summary>
public sealed class FreeformCurvePlanarizeCommand : Command
{
    public static FreeformCurvePlanarizeCommand? Instance { get; private set; }

    public FreeformCurvePlanarizeCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformCurvePlanarize";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        CurvePlanarizeParameters initialParams =
            FreeformBlendPlugin.Instance?.ReadCurvePlanarizePreferences()
            ?? CurvePlanarizeParameters.Default;

        if (TryCollectPreSelectedCurves(doc, out List<ObjRef> preSelectedRefs))
        {
            var preSolve = new CurvePlanarizeSolveService();
            try
            {
                if (!preSolve.Initialize(doc, preSelectedRefs, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformCurvePlanarize: {initErr}");
                    preSolve.Dispose();
                    return Result.Failure;
                }

                CurvePlanarizeEditSession.Start(doc, preSolve, initialParams);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformCurvePlanarize: {ex.Message}");
                preSolve.Dispose();
                return Result.Failure;
            }
            finally
            {
                for (int i = 0; i < preSelectedRefs.Count; i++)
                    preSelectedRefs[i].Dispose();
            }
        }

        var dialog = new FreeformCurvePlanarizeDialog(initialParams);
        dialog.SetPreSelectionMode(true, "Select curve(s) or surface edge(s), Enter to continue");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(CurvePlanarizeParameters p) => initialParams = p;
        void OnReset()
        {
            initialParams = CurvePlanarizeParameters.Default;
            dialog.SyncState(initialParams, 0, null, canUndo: false, canRedo: false);
            dialog.SetPreSelectionPrompt("Select curve(s) or surface edge(s), Enter to continue");
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.ResetRequested -= OnReset;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.ResetRequested += OnReset;
        dialog.CancelRequested += OnCancel;

        try
        {
            if (!TryPickCurvesOrEdges(doc, out List<ObjRef> pickedRefs) || host.CancelledByDialog)
                return Result.Cancel;

            var solveService = new CurvePlanarizeSolveService();
            try
            {
                if (!solveService.Initialize(doc, pickedRefs, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformCurvePlanarize: {initErr}");
                    solveService.Dispose();
                    return Result.Failure;
                }

                DetachHandlers();
                host.MarkHandedOff();
                CurvePlanarizeEditSession.Start(doc, solveService, initialParams, existingDialog: dialog);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformCurvePlanarize: {ex.Message}");
                solveService.Dispose();
                return Result.Failure;
            }
            finally
            {
                for (int i = 0; i < pickedRefs.Count; i++)
                    pickedRefs[i].Dispose();
            }
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool TryCollectPreSelectedCurves(RhinoDoc doc, out List<ObjRef> pickedRefs)
    {
        pickedRefs = new List<ObjRef>();
        foreach (var rhObj in doc.Objects.GetSelectedObjects(includeLights: false, includeGrips: false))
        {
            if (rhObj?.Geometry is Curve && rhObj.Id != Guid.Empty)
                pickedRefs.Add(new ObjRef(doc, rhObj.Id));
        }

        if (pickedRefs.Count > 0)
        {
            doc.Objects.UnselectAll();
            doc.Views.Redraw();
            return true;
        }
        return false;
    }

    private static bool TryPickCurvesOrEdges(RhinoDoc doc, out List<ObjRef> pickedRefs)
    {
        pickedRefs = new List<ObjRef>();

        using var go = new GetObject();
        go.SetCommandPrompt("Select curve(s) or surface edge(s) to planarize");
        go.GeometryFilter = ObjectType.Curve | ObjectType.EdgeFilter;
        go.SubObjectSelect = true;
        go.GroupSelect = false;
        go.EnablePreSelect(true, true);
        go.DeselectAllBeforePostSelect = true;
        go.SetCustomGeometryFilter((rhObj, geometry, _) =>
        {
            if (rhObj is null || geometry is null)
                return false;

            return geometry is Curve;
        });

        GetResult res = go.GetMultiple(1, 0);
        if (res != GetResult.Object || go.ObjectCount == 0)
            return false;

        for (int i = 0; i < go.ObjectCount; i++)
        {
            ObjRef objRef = go.Object(i);
            if (objRef is not null && objRef.ObjectId != Guid.Empty)
                pickedRefs.Add(objRef);
            else
                objRef?.Dispose();
        }

        doc.Objects.UnselectAll();
        doc.Views.Redraw();
        return pickedRefs.Count > 0;
    }
}
