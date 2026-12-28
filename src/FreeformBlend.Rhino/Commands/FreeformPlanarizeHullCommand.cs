using System;
using System.Collections.Generic;
using FreeformBlend.Core.PlanarizeHull;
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
/// Autodesk Alias 2026-style Surface Edit > Planarize Hull command for Rhino 9.
/// Accepts one or more single-face NURBS surfaces (untrimmed or trimmed; rejects polysurfaces),
/// supports Single (with Shift+Click multi-surface coplanar selection), All U, All V, and U and V modes,
/// View based (default) and Best fit planes, Adaptive / Closest point / Closest boundary projection vectors,
/// green Proxy Display, Check Deviation, and atomic In-Place commit.
/// </summary>
public sealed class FreeformPlanarizeHullCommand : Command
{
    public static FreeformPlanarizeHullCommand? Instance { get; private set; }

    public FreeformPlanarizeHullCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformPlanarizeHull";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        PlanarizeHullParameters initialParams =
            FreeformBlendPlugin.Instance?.ReadPlanarizeHullPreferences()
            ?? PlanarizeHullParameters.Default;

        if (TryCollectPreSelectedSingleFaceSurfaces(doc, out List<Guid> preSelectedIds))
        {
            var preSolve = new PlanarizeHullSolveService();
            try
            {
                if (!preSolve.Initialize(doc, preSelectedIds, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformPlanarizeHull: {initErr}");
                    preSolve.Dispose();
                    return Result.Failure;
                }

                PlanarizeHullEditSession.Start(doc, preSolve, initialParams);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformPlanarizeHull: {ex.Message}");
                preSolve.Dispose();
                return Result.Failure;
            }
        }

        var dialog = new FreeformPlanarizeHullDialog(initialParams);
        dialog.SetPreSelectionMode(true, "Select single-face surface(s), Enter to continue");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(PlanarizeHullParameters p) => initialParams = p;
        void OnReset()
        {
            initialParams = PlanarizeHullParameters.Default;
            dialog.SyncState(initialParams, 0, 0, null, canUndo: false, canRedo: false);
            dialog.SetPreSelectionPrompt("Select single-face surface(s), Enter to continue");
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
            if (!TryPickSingleFaceSurfaces(doc, out List<Guid> selectedIds) || host.CancelledByDialog)
                return Result.Cancel;

            var solveService = new PlanarizeHullSolveService();
            try
            {
                if (!solveService.Initialize(doc, selectedIds, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformPlanarizeHull: {initErr}");
                    solveService.Dispose();
                    return Result.Failure;
                }

                DetachHandlers();
                host.MarkHandedOff();
                PlanarizeHullEditSession.Start(doc, solveService, initialParams, existingDialog: dialog);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformPlanarizeHull: {ex.Message}");
                solveService.Dispose();
                return Result.Failure;
            }
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool TryCollectPreSelectedSingleFaceSurfaces(RhinoDoc doc, out List<Guid> selectedIds)
    {
        selectedIds = new List<Guid>();
        var seen = new HashSet<Guid>();
        foreach (var rhObj in doc.Objects.GetSelectedObjects(includeLights: false, includeGrips: false))
        {
            if (rhObj is null || !IsSingleFaceSurfaceObject(rhObj))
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

    private static bool IsSingleFaceSurfaceObject(RhinoObject rhObj)
    {
        var docGeom = rhObj.Geometry;
        if (docGeom is null)
            return false;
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

    private static bool TryPickSingleFaceSurfaces(RhinoDoc doc, out List<Guid> selectedIds)
    {
        selectedIds = new List<Guid>();

        using var go = new GetObject();
        go.SetCommandPrompt("Select single-face surface(s) to planarize CV hulls");
        go.GeometryFilter = ObjectType.Surface | ObjectType.Brep | ObjectType.Extrusion;
        go.SubObjectSelect = false;
        go.GroupSelect = false;
        go.EnablePreSelect(true, true);
        go.DeselectAllBeforePostSelect = true;
        go.SetCustomGeometryFilter((rhObj, geometry, _) =>
        {
            if (rhObj is null)
                return false;

            // Use rhObj.Geometry because Rhino passes a BrepFace (Surface) as `geometry` when ObjectType.Surface is active.
            var docGeom = rhObj.Geometry ?? geometry;
            if (docGeom is null)
                return false;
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
