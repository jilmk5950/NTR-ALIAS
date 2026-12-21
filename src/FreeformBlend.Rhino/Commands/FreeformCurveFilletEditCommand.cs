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
/// Alias-style Query Edit command for Freeform Curve Fillet: selects an existing committed
/// <c>FreeformCurveFillet</c> curve carrying <see cref="CurveFilletDefinition"/> metadata and opens
/// <see cref="CurveFilletEditSession"/> in Query Edit mode (restoring pre-trim free-curve snapshots
/// so radius, section type, quadrant dots, plane normal, and trimming can be edited non-destructively).
/// </summary>
public sealed class FreeformCurveFilletEditCommand : Command
{
    public override string EnglishName => "FreeformCurveFilletEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Curve Fillet to edit");
        go.GeometryFilter = ObjectType.Curve;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditCurveFilletObject(rhObj));

        GetResult res = go.Get();
        if (res != GetResult.Object)
            return Result.Cancel;

        ObjRef objRef = go.Object(0);
        RhinoObject? rhObj = objRef.Object();
        if (rhObj is null || !CurveFilletDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformCurveFilletEdit: Selected curve does not contain Freeform Curve Fillet metadata.");
            return Result.Failure;
        }

        if (definition.UsesNativeHistory && !rhObj.HasHistoryRecord())
        {
            RhinoApp.WriteLine("FreeformCurveFilletEdit: Construction history on this curve fillet has been broken or purged.");
            return Result.Failure;
        }

        if (!CurveFilletSolveService.CanSolve(doc, definition, out string? missingReason))
        {
            RhinoApp.WriteLine($"FreeformCurveFilletEdit: {missingReason ?? "Referenced parent geometry no longer exists."}");
            return Result.Failure;
        }

        CurveFilletEditSession.Start(doc, definition, existingFilletId: rhObj.Id);
        return Result.Success;
    }

    private static bool CanEditCurveFilletObject(RhinoObject rhObj) =>
        CurveFilletDefinition.TryReadFromObject(rhObj, out var def)
        && def is not null
        && (!def.UsesNativeHistory || rhObj.HasHistoryRecord());
}
