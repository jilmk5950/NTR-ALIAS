using System;
using System.Collections.Generic;
using FreeformBlend.Core.Smooth;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Interactive Alias-style Freeform Smooth command for Rhino 9.
/// Accepts a mixed selection of standalone curves and single-face NURBS surfaces
/// (rejecting multi-face polysurfaces), performs deterministic step-based smoothing
/// with editable boundary protection (G0/G1/G2) and Edge Influence, and commits atomically.
/// </summary>
public sealed class FreeformSmoothCommand : Command
{
    public static FreeformSmoothCommand? Instance { get; private set; }

    public FreeformSmoothCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformSmooth";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        SmoothParameters initialParams =
            FreeformBlendPlugin.Instance?.ReadSmoothPreferences()
            ?? SmoothParameters.Default;

        if (TryCollectPreSelectedTargets(doc, out List<Guid> preSelectedIds))
        {
            var preSolve = new SmoothSolveService();
            try
            {
                if (!preSolve.Initialize(doc, preSelectedIds, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformSmooth: {initErr}");
                    preSolve.Dispose();
                    return Result.Failure;
                }

                SmoothEditSession.Start(doc, preSolve, initialParams);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformSmooth: {ex.Message}");
                preSolve.Dispose();
                return Result.Failure;
            }
        }

        var dialog = new FreeformSmoothDialog(initialParams);
        dialog.SetPreSelectionMode(true, "Select curve(s) or single-face surface(s), Enter to continue");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(SmoothParameters p, bool _) => initialParams = p;
        void OnReset()
        {
            initialParams = SmoothParameters.Default;
            dialog.SyncState(initialParams, 0, 0, 0, 0, null, canUndo: false, canRedo: false);
            dialog.SetPreSelectionPrompt("Select curve(s) or single-face surface(s), Enter to continue");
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
            if (!TryPickTargets(doc, out List<Guid> selectedIds) || host.CancelledByDialog)
                return Result.Cancel;

            dialog.FlushPendingEdits();

            var solveService = new SmoothSolveService();
            try
            {
                if (!solveService.Initialize(doc, selectedIds, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformSmooth: {initErr}");
                    solveService.Dispose();
                    return Result.Failure;
                }

                DetachHandlers();
                host.MarkHandedOff();
                SmoothEditSession.Start(doc, solveService, initialParams, existingDialog: dialog);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformSmooth: {ex.Message}");
                solveService.Dispose();
                return Result.Failure;
            }
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool TryCollectPreSelectedTargets(RhinoDoc doc, out List<Guid> selectedIds)
    {
        selectedIds = new List<Guid>();
        var seen = new HashSet<Guid>();
        foreach (var rhObj in doc.Objects.GetSelectedObjects(includeLights: false, includeGrips: false))
        {
            if (rhObj is null || !IsSupportedSmoothObject(rhObj))
                continue;
            if (rhObj.Id != Guid.Empty && seen.Add(rhObj.Id))
                selectedIds.Add(rhObj.Id);
        }

        if (selectedIds.Count > 0)
        {
            doc.Objects.UnselectAll();
            doc.Views.Redraw();
            return true;
        }

        return false;
    }

    private static bool IsSupportedSmoothObject(RhinoObject rhObj)
    {
        var docGeom = rhObj.Geometry;
        if (docGeom is null)
            return false;
        if (docGeom is global::Rhino.Geometry.Curve)
            return docGeom.IsValid;
        if (docGeom is global::Rhino.Geometry.Surface)
            return true;
        if (!RhinoEdgeSampler.TryResolveBrep(docGeom, out var brep, out bool owns) || brep is null)
            return false;
        try
        {
            return brep.Faces.Count == 1;
        }
        finally
        {
            if (owns)
                brep.Dispose();
        }
    }

    private static bool TryPickTargets(RhinoDoc doc, out List<Guid> selectedIds)
    {
        selectedIds = new List<Guid>();

        using var go = new GetObject();
        go.SetCommandPrompt("Select curve(s) or single-face surface(s) to smooth");
        go.GeometryFilter = ObjectType.Curve | ObjectType.Surface | ObjectType.Brep | ObjectType.Extrusion;
        go.SubObjectSelect = false;
        go.GroupSelect = false;
        go.EnablePreSelect(true, true);
        go.DeselectAllBeforePostSelect = true;
        go.SetCustomGeometryFilter((rhObj, geometry, _) =>
        {
            if (rhObj is null)
                return false;

            var docGeom = rhObj.Geometry ?? geometry;
            if (docGeom is null)
                return false;
            if (docGeom is global::Rhino.Geometry.Curve)
                return docGeom.IsValid;
            if (docGeom is global::Rhino.Geometry.Surface)
                return true;
            if (!RhinoEdgeSampler.TryResolveBrep(docGeom, out var brep, out bool owns) || brep is null)
                return false;
            try
            {
                return brep.Faces.Count == 1;
            }
            finally
            {
                if (owns)
                    brep.Dispose();
            }
        });

        GetResult res = go.GetMultiple(1, 0);
        if (res != GetResult.Object || go.ObjectCount == 0)
            return false;

        var seen = new HashSet<Guid>();
        for (int i = 0; i < go.ObjectCount; i++)
        {
            using ObjRef objRef = go.Object(i);
            Guid id = objRef.ObjectId;
            if (id != Guid.Empty && seen.Add(id))
                selectedIds.Add(id);
        }

        doc.Objects.UnselectAll();
        doc.Views.Redraw();
        return selectedIds.Count > 0;
    }
}
