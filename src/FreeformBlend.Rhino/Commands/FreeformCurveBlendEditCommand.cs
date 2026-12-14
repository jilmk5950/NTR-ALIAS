using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Alias-style Query Edit command: selects an existing Freeform Curve Blend curve,
/// restores all saved parameters and anchors from UserDictionary, and re-activates
/// interactive viewport handles and the control window.
/// </summary>
public sealed class FreeformCurveBlendEditCommand : Command
{
    public override string EnglishName => "FreeformCurveBlendEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (CurveBlendSession.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Curve Blend curve to edit");
        go.GeometryFilter = ObjectType.Curve;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditCurveBlendObject(rhObj));

        GetResult res = go.Get();
        if (res != GetResult.Object)
            return Result.Cancel;

        ObjRef objRef = go.Object(0);
        RhinoObject? rhObj = objRef.Object();
        if (rhObj is null || !CurveBlendDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformCurveBlendEdit: Selected curve does not contain Freeform Curve Blend metadata.");
            return Result.Failure;
        }

        if (definition.UsesNativeHistory && !rhObj.HasHistoryRecord())
        {
            RhinoApp.WriteLine("FreeformCurveBlendEdit: Construction history on this curve has been broken or purged.");
            return Result.Failure;
        }

        if (!CurveBlendSolveService.CanSolve(doc, definition, out string? missingReason))
        {
            RhinoApp.WriteLine($"FreeformCurveBlendEdit: {missingReason ?? "Referenced parent geometry no longer exists."}");
            return Result.Failure;
        }

        CurveBlendSession.Start(doc, definition, existingCurveId: rhObj.Id);
        return Result.Success;
    }

    private static bool CanEditCurveBlendObject(RhinoObject rhObj) =>
        CurveBlendDefinition.TryReadFromObject(rhObj, out var def)
        && def is not null
        && (!def.UsesNativeHistory || rhObj.HasHistoryRecord());
}
