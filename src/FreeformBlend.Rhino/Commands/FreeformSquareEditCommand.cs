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
/// Alias-style Query Edit command for Freeform Square: selects an existing Freeform Square surface,
/// restores all saved 4-edge parameters from UserDictionary, and re-activates live preview,
/// continuity pills, deviation combs, and the Square Control Window.
/// </summary>
public sealed class FreeformSquareEditCommand : Command
{
    public override string EnglishName => "FreeformSquareEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Square surface to edit");
        go.GeometryFilter = ObjectType.Brep | ObjectType.Surface;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditSquareObject(rhObj));

        var res = go.Get();
        if (res != GetResult.Object)
            return Result.Cancel;

        var objRef = go.Object(0);
        var rhObj = objRef.Object();
        if (rhObj is null || !SquareDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformSquareEdit: Selected object does not contain Freeform Square history metadata.");
            return Result.Failure;
        }

        if (definition.UsesNativeHistory && !rhObj.HasHistoryRecord())
        {
            RhinoApp.WriteLine("FreeformSquareEdit: Construction history on this surface has been broken or purged.");
            return Result.Failure;
        }

        for (int i = 0; i < 4; i++)
        {
            foreach (var seg in definition.GetEdgeSegments(i))
            {
                if (doc.Objects.FindId(seg.ObjectId) is null)
                {
                    RhinoApp.WriteLine($"FreeformSquareEdit: One or more Edge {i + 1} parent boundaries no longer exist in the document.");
                    return Result.Failure;
                }

                if (seg.SupportObjectId != System.Guid.Empty && doc.Objects.FindId(seg.SupportObjectId) is null)
                {
                    RhinoApp.WriteLine($"FreeformSquareEdit: An Edge {i + 1} COS support surface no longer exists in the document.");
                    return Result.Failure;
                }
            }
        }

        SquareEditSession.Start(doc, definition, existingSquareId: rhObj.Id);
        return Result.Success;
    }

    private static bool CanEditSquareObject(RhinoObject rhObj) =>
        SquareDefinition.TryReadFromObject(rhObj, out var def)
        && def is not null
        && (!def.UsesNativeHistory || rhObj.HasHistoryRecord());
}
