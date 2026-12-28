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
/// Alias-style Query Edit command for Multi-Surface Draft: selects any committed
/// <c>FreeformDraft</c> surface, collects all surviving sibling members sharing its
/// <see cref="DraftDefinition.GroupFeatureId"/>, validates parent curves/surfaces,
/// and opens <see cref="DraftEditSession"/> in Query Edit mode.
/// </summary>
public sealed class FreeformDraftEditCommand : Command
{
    public override string EnglishName => "FreeformDraftEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Multi-Surface Draft to edit");
        go.GeometryFilter = ObjectType.Brep | ObjectType.Surface;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditDraftObject(rhObj));

        var res = go.Get();
        if (res != GetResult.Object)
            return Result.Cancel;

        var rhObj = go.Object(0).Object();
        if (rhObj is null || !DraftDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformDraftEdit: Selected object does not contain Freeform Multi-Surface Draft metadata.");
            return Result.Failure;
        }

        if (definition.InputSegments.Count == 0)
        {
            RhinoApp.WriteLine("FreeformDraftEdit: Draft definition is missing input curve/edge references.");
            return Result.Failure;
        }

        foreach (Guid parentId in definition.GetDistinctParentIds())
        {
            if (doc.Objects.FindId(parentId) is null)
            {
                RhinoApp.WriteLine("FreeformDraftEdit: One or more parent curves or surfaces no longer exist in the document.");
                return Result.Failure;
            }
        }

        var existingMemberIds = CollectSurvivingGroupMembers(doc, rhObj, definition);

        bool allHaveSupport = DraftChainResolver.TryResolve(doc, definition.InputSegments, out var resolved, out _)
            && resolved is { AllHaveSupportSurface: true };

        DraftEditSession.Start(doc, definition, existingMemberIds, allHaveSupport, chainCount: resolved?.ChainCount ?? 1);
        return Result.Success;
    }

    private static bool CanEditDraftObject(RhinoObject rhObj) =>
        DraftDefinition.TryReadFromObject(rhObj, out var def) && def is not null;

    private static List<Guid> CollectSurvivingGroupMembers(
        RhinoDoc doc,
        RhinoObject pickedObj,
        DraftDefinition def)
    {
        var result = new List<Guid>();
        var seen = new HashSet<Guid>();

        foreach (Guid id in def.MemberObjectIds)
        {
            if (id == Guid.Empty || !seen.Add(id))
                continue;
            var obj = doc.Objects.FindId(id);
            if (obj is not null && !obj.IsDeleted &&
                DraftDefinition.TryReadFromObject(obj, out var sibDef) &&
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
