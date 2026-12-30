using System;
using System.Collections.Generic;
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
/// Alias-style Query Edit command for Accelerated Surface: selects any committed
/// <c>FreeformAcceleratedSurface</c> surface, collects all surviving sibling members sharing its
/// <see cref="AcceleratedSurfaceDefinition.GroupFeatureId"/>, validates parent references,
/// and opens <see cref="AcceleratedSurfaceEditSession"/> in Query Edit mode.
/// </summary>
public sealed class FreeformAcceleratedSurfaceEditCommand : Command
{
    public override string EnglishName => "FreeformAcceleratedSurfaceEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Accelerated Surface to edit");
        go.GeometryFilter = ObjectType.Brep | ObjectType.Surface;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditObject(rhObj));

        var res = go.Get();
        if (res != GetResult.Object)
            return Result.Cancel;

        var rhObj = go.Object(0).Object();
        if (rhObj is null || !AcceleratedSurfaceDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformAcceleratedSurfaceEdit: Selected object does not contain Accelerated Surface metadata.");
            return Result.Failure;
        }

        if (definition.InputSegments.Count == 0)
        {
            RhinoApp.WriteLine("FreeformAcceleratedSurfaceEdit: Definition is missing input curve/edge references.");
            return Result.Failure;
        }

        foreach (Guid parentId in definition.GetDistinctParentIds())
        {
            if (doc.Objects.FindId(parentId) is null)
            {
                RhinoApp.WriteLine("FreeformAcceleratedSurfaceEdit: One or more parent curves or surfaces no longer exist in the document.");
                return Result.Failure;
            }
        }

        var existingMemberIds = CollectSurvivingGroupMembers(doc, rhObj, definition);
        AcceleratedSurfaceEditSession.Start(doc, definition, existingMemberIds, definition.CanFlipLengthSide);
        return Result.Success;
    }

    private static bool CanEditObject(RhinoObject rhObj) =>
        AcceleratedSurfaceDefinition.TryReadFromObject(rhObj, out var def) && def is not null;

    private static List<Guid> CollectSurvivingGroupMembers(
        RhinoDoc doc,
        RhinoObject pickedObj,
        AcceleratedSurfaceDefinition def)
    {
        var result = new List<Guid>();
        var seen = new HashSet<Guid>();

        foreach (Guid id in def.MemberObjectIds)
        {
            if (id == Guid.Empty || !seen.Add(id))
                continue;
            var obj = doc.Objects.FindId(id);
            if (obj is not null && !obj.IsDeleted &&
                AcceleratedSurfaceDefinition.TryReadFromObject(obj, out var sibDef) &&
                sibDef is not null &&
                sibDef.GroupFeatureId == def.GroupFeatureId)
            {
                result.Add(id);
            }
        }

        if (seen.Add(pickedObj.Id) && !pickedObj.IsDeleted)
            result.Add(pickedObj.Id);

        return result;
    }
}
