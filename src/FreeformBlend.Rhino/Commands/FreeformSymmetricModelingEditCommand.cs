using System;
using System.Collections.Generic;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Query Edit command for <c>FreeformSymmetricModeling</c>:
/// re-opens the interactive Control Window on one or more symmetric-modeled curves/surfaces
/// to change the symmetry plane, flip master side, adjust options, or remove the symmetry constraint.
/// </summary>
public sealed class FreeformSymmetricModelingEditCommand : Command
{
    public override string EnglishName => "FreeformSymmetricModelingEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select Symmetric Modeling curve(s) or surface(s) to edit");
        go.GeometryFilter = ObjectType.Curve | ObjectType.Surface | ObjectType.Brep;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) =>
            SymmetricModelingDefinition.TryReadFromObject(rhObj, out var def) && def is not null);

        GetResult res = go.GetMultiple(1, 0);
        if (res != GetResult.Object || go.ObjectCount == 0)
            return Result.Cancel;

        var selectedIds = new List<Guid>();
        var seen = new HashSet<Guid>();
        SymmetricModelingDefinition? primaryDef = null;

        for (int i = 0; i < go.ObjectCount; i++)
        {
            using ObjRef objRef = go.Object(i);
            var rhObj = objRef.Object();
            if (rhObj is null || !seen.Add(rhObj.Id))
                continue;

            if (primaryDef is null && SymmetricModelingDefinition.TryReadFromObject(rhObj, out var def) && def is not null)
                primaryDef = def.Clone();

            selectedIds.Add(rhObj.Id);
        }

        doc.Objects.UnselectAll();

        if (primaryDef is null || selectedIds.Count == 0)
        {
            RhinoApp.WriteLine("FreeformSymmetricModelingEdit: Selected object does not contain Symmetric Modeling metadata.");
            return Result.Failure;
        }

        var solveService = new SymmetricModelingSolveService();
        try
        {
            if (!solveService.InitializeTargets(doc, selectedIds, out string err))
            {
                RhinoApp.WriteLine($"FreeformSymmetricModelingEdit: {err}");
                solveService.Dispose();
                return Result.Failure;
            }

            doc.Views.Redraw();
            SymmetricModelingSession.Start(doc, primaryDef, solveService, isEditMode: true);
            return Result.Success;
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformSymmetricModelingEdit: {ex.Message}");
            solveService.Dispose();
            return Result.Failure;
        }
    }
}
