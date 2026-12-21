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
/// Alias-style Query Edit command for Freeform Surface Fillet: selects an existing committed
/// <c>FreeformFillet</c> Brep carrying <see cref="FilletDefinition"/> metadata and opens
/// <see cref="FilletEditSession"/> in Query Edit mode (restoring pre-trim snapshots so radius,
/// section type, quadrant normals, variable stations, and trimming can be edited non-destructively).
/// </summary>
public sealed class FreeformFilletEditCommand : Command
{
    public override string EnglishName => "FreeformFilletEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Surface Fillet to edit");
        go.GeometryFilter = ObjectType.Brep | ObjectType.Surface;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditFilletObject(rhObj));

        var res = go.Get();
        if (res != GetResult.Object)
            return Result.Cancel;

        var objRef = go.Object(0);
        var rhObj = objRef.Object();
        if (rhObj is null || !FilletDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformFilletEdit: Selected object does not contain Freeform Surface Fillet metadata.");
            return Result.Failure;
        }

        if (definition.UsesNativeHistory && !rhObj.HasHistoryRecord())
        {
            RhinoApp.WriteLine("FreeformFilletEdit: Construction history on this fillet has been broken or purged.");
            return Result.Failure;
        }

        if (definition.Side1Faces.Count == 0 || definition.Side2Faces.Count == 0)
        {
            RhinoApp.WriteLine("FreeformFilletEdit: Fillet definition is missing parent face references.");
            return Result.Failure;
        }

        foreach (var parentId in definition.GetDistinctParentIds())
        {
            if (doc.Objects.FindId(parentId) is null)
            {
                RhinoApp.WriteLine("FreeformFilletEdit: One or more parent surfaces no longer exist in the document.");
                return Result.Failure;
            }
        }

        FilletEditSession.Start(doc, definition, existingFilletId: rhObj.Id);
        return Result.Success;
    }

    private static bool CanEditFilletObject(RhinoObject rhObj) =>
        FilletDefinition.TryReadFromObject(rhObj, out var def)
        && def is not null
        && (!def.UsesNativeHistory || rhObj.HasHistoryRecord());
}
