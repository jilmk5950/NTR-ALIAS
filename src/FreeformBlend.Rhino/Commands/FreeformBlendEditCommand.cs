using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Alias-style Query Edit command: selects an existing Freeform Blend surface,
/// restores all saved parameters (including multi-edge chains) from UserDictionary,
/// and re-activates 3D viewport handles and UI.
/// </summary>
public sealed class FreeformBlendEditCommand : Command
{
    public override string EnglishName => "FreeformBlendEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (BlendEditSession.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Blend surface to edit");
        go.GeometryFilter = ObjectType.Brep | ObjectType.Surface;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditBlendObject(rhObj));

        var res = go.Get();
        if (res != GetResult.Object)
            return Result.Cancel;

        var objRef = go.Object(0);
        var rhObj = objRef.Object();
        if (rhObj is null || !BlendDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformBlendEdit: Selected object does not contain Freeform Blend history metadata.");
            return Result.Failure;
        }

        if (definition.UsesNativeHistory && !rhObj.HasHistoryRecord())
        {
            RhinoApp.WriteLine("FreeformBlendEdit: Construction history on this surface has been broken or purged.");
            return Result.Failure;
        }

        foreach (var seg in definition.Side1Segments)
        {
            if (doc.Objects.FindId(seg.ObjectId) is null)
            {
                RhinoApp.WriteLine("FreeformBlendEdit: One or more Side 1 parent surfaces no longer exist in the document.");
                return Result.Failure;
            }
        }

        foreach (var seg in definition.Side2Segments)
        {
            if (doc.Objects.FindId(seg.ObjectId) is null)
            {
                RhinoApp.WriteLine("FreeformBlendEdit: One or more Side 2 parent surfaces no longer exist in the document.");
                return Result.Failure;
            }
        }

        BlendEditSession.Start(doc, definition, existingBlendId: rhObj.Id);
        return Result.Success;
    }

    private static bool CanEditBlendObject(RhinoObject rhObj) =>
        BlendDefinition.TryReadFromObject(rhObj, out var def)
        && def is not null
        && (!def.UsesNativeHistory || rhObj.HasHistoryRecord());
}
