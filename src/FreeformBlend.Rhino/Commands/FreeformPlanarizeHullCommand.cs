using System;
using System.Collections.Generic;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Shared;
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

        if (!TryPickSingleFaceSurfaces(doc, out List<Guid> selectedIds))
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

            PlanarizeHullParameters initialParams =
                FreeformBlendPlugin.Instance?.ReadPlanarizeHullPreferences()
                ?? PlanarizeHullParameters.Default;

            PlanarizeHullEditSession.Start(doc, solveService, initialParams);
            return Result.Success;
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformPlanarizeHull: {ex.Message}");
            solveService.Dispose();
            return Result.Failure;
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
