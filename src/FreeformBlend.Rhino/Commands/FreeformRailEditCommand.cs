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
/// Alias-style Query Edit command for Freeform Rail: selects an existing Freeform Rail surface,
/// restores all saved parameters from UserDictionary, and re-activates live preview,
/// continuity pills, deviation combs, corner Warning Arrows, and the Rail Control Window.
/// </summary>
public sealed class FreeformRailEditCommand : Command
{
    public override string EnglishName => "FreeformRailEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Rail surface to edit");
        go.GeometryFilter = ObjectType.Brep | ObjectType.Surface;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditRailObject(rhObj));

        var res = go.Get();
        if (res != GetResult.Object)
            return Result.Cancel;

        var objRef = go.Object(0);
        var rhObj = objRef.Object();
        if (rhObj is null || !RailDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformRailEdit: Selected object does not contain Freeform Rail history metadata.");
            return Result.Failure;
        }

        if (definition.UsesNativeHistory && !rhObj.HasHistoryRecord())
        {
            RhinoApp.WriteLine("FreeformRailEdit: Construction history on this surface has been broken or purged.");
            return Result.Failure;
        }

        string[] slotNames = ["Gen 1", "Gen 2", "Rail 1", "Rail 2"];
        for (int i = 0; i < 4; i++)
        {
            if (!definition.Parameters.IsBoundaryActive(i))
                continue;

            foreach (var seg in definition.GetBoundarySegments(i))
            {
                if (doc.Objects.FindId(seg.ObjectId) is null)
                {
                    RhinoApp.WriteLine($"FreeformRailEdit: One or more {slotNames[i]} parent boundaries no longer exist in the document.");
                    return Result.Failure;
                }

                if (seg.SupportObjectId != System.Guid.Empty && doc.Objects.FindId(seg.SupportObjectId) is null)
                {
                    RhinoApp.WriteLine($"FreeformRailEdit: A {slotNames[i]} COS support surface no longer exists in the document.");
                    return Result.Failure;
                }
            }
        }

        for (int m = 0; m < definition.InteriorGenSegments.Count; m++)
        {
            foreach (var seg in definition.InteriorGenSegments[m])
            {
                if (doc.Objects.FindId(seg.ObjectId) is null)
                {
                    RhinoApp.WriteLine($"FreeformRailEdit: Interior Gen {m + 2} parent boundary no longer exists in the document.");
                    return Result.Failure;
                }

                if (seg.SupportObjectId != System.Guid.Empty && doc.Objects.FindId(seg.SupportObjectId) is null)
                {
                    RhinoApp.WriteLine($"FreeformRailEdit: Interior Gen {m + 2} COS support surface no longer exists in the document.");
                    return Result.Failure;
                }
            }
        }

        RailEditSession.Start(doc, definition, existingRailId: rhObj.Id);
        return Result.Success;
    }

    private static bool CanEditRailObject(RhinoObject rhObj) =>
        RailDefinition.TryReadFromObject(rhObj, out var def)
        && def is not null
        && (!def.UsesNativeHistory || rhObj.HasHistoryRecord());
}
