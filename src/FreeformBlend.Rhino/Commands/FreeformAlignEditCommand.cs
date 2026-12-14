using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Alias-style Query Edit command for Surface Edge Align:
/// selects a previously aligned surface, restores its saved <see cref="AlignDefinition"/>
/// (including pre-align base snapshot and Master references), and re-opens interactive
/// viewport manipulators and the floating Control Window.
/// </summary>
public sealed class FreeformAlignEditCommand : Command
{
    public override string EnglishName => "FreeformAlignEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        // Cancel any open modeless session before picking so temporary preview objects cannot be picked.
        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Align surface or curve to edit");
        go.GeometryFilter = ObjectType.Brep | ObjectType.Surface | ObjectType.Curve;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) => CanEditAlignObject(rhObj));

        GetResult res = go.Get();
        if (res != GetResult.Object || go.ObjectCount == 0)
            return Result.Cancel;

        using ObjRef pickedRef = go.Object(0);
        RhinoObject? rhObj = pickedRef.Object();
        if (rhObj is null)
            return Result.Failure;

        // Symmetry Align Query Edit
        if (SymmetryAlignDefinition.TryReadFromObject(rhObj, out var symDef) && symDef is not null)
            return FreeformSymmetryAlignEditCommand.RunEdit(doc, rhObj, symDef);

        // Curve Align Query Edit
        if (CurveAlignDefinition.TryReadFromObject(rhObj, out var curveDef) && curveDef is not null)
            return RunCurveAlignEdit(doc, rhObj, curveDef);

        // Surface Edge Align Query Edit
        if (!AlignDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformAlignEdit: Selected object does not contain Freeform Align metadata.");
            return Result.Failure;
        }

        if (!AlignHistoryHandler.CanEdit(rhObj, definition))
        {
            RhinoApp.WriteLine("FreeformAlignEdit: Construction history on this surface has been broken or purged.");
            return Result.Failure;
        }

        foreach (var seg in definition.MasterSegments)
        {
            if (doc.Objects.FindId(seg.ObjectId) is null)
            {
                RhinoApp.WriteLine("FreeformAlignEdit: One or more referenced master objects no longer exist in the document.");
                return Result.Failure;
            }
        }

        var masterSpec = AlignHistoryHandler.BuildMasterSpec(definition);
        if (masterSpec is null)
        {
            RhinoApp.WriteLine("FreeformAlignEdit: Saved master references are invalid.");
            return Result.Failure;
        }

        var solveService = new AlignSolveService();
        try
        {
            bool initialized = false;
            string initError = string.Empty;

            if (definition.Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
                definition.InputObjectId != Guid.Empty &&
                definition.InputObjectId != rhObj.Id &&
                definition.InputEdgeIndex >= 0 &&
                doc.Objects.FindId(definition.InputObjectId) is not null &&
                AlignGeometryBridge.TryResolveInputEdge(doc, definition.InputObjectId, definition.InputEdgeIndex, definition.InputFaceIndex, out var liveInput, out _) &&
                liveInput is not null)
            {
                using (liveInput)
                {
                    initialized = solveService.InitializeFromSnapshot(
                        doc,
                        definition.InputObjectId,
                        liveInput.BoundarySide,
                        liveInput.CoreSurface,
                        masterSpec,
                        out initError,
                        baseBrepSnapshot: liveInput.SourceBrep);
                }
            }
            else if (definition.BaseSurfaceSnapshot is not null)
            {
                Brep? baseBrep = rhObj.Geometry as Brep;
                initialized = solveService.InitializeFromSnapshot(
                    doc,
                    definition.InputObjectId != Guid.Empty ? definition.InputObjectId : rhObj.Id,
                    definition.InputSide,
                    definition.BaseSurfaceSnapshot,
                    masterSpec,
                    out initError,
                    baseBrepSnapshot: baseBrep);
            }
            else
            {
                initError = "Saved pre-align surface snapshot is missing.";
            }

            if (!initialized)
            {
                RhinoApp.WriteLine($"FreeformAlignEdit: {initError}");
                solveService.Dispose();
                return Result.Failure;
            }

            AlignEditSession.Start(doc, definition, solveService, existingAlignedId: rhObj.Id);
            return Result.Success;
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformAlignEdit: {ex.Message}");
            solveService.Dispose();
            return Result.Failure;
        }
    }

    private static Result RunCurveAlignEdit(RhinoDoc doc, RhinoObject rhObj, CurveAlignDefinition definition)
    {
        if (!CurveAlignHistoryHandler.CanEdit(rhObj, definition))
        {
            RhinoApp.WriteLine("FreeformAlignEdit: Construction history on this curve has been broken or purged.");
            return Result.Failure;
        }

        if (definition.MasterObjectId == Guid.Empty || doc.Objects.FindId(definition.MasterObjectId) is null)
        {
            RhinoApp.WriteLine("FreeformAlignEdit: Referenced master object no longer exists in the document.");
            return Result.Failure;
        }

        var masterSpec = CurveAlignHistoryHandler.BuildMasterSpec(definition);
        if (masterSpec is null)
        {
            RhinoApp.WriteLine("FreeformAlignEdit: Saved master reference is invalid.");
            return Result.Failure;
        }

        var solveService = new CurveAlignSolveService();
        try
        {
            bool initialized = false;
            string initError = string.Empty;

            if (definition.Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
                definition.InputObjectId != Guid.Empty &&
                definition.InputObjectId != rhObj.Id &&
                doc.Objects.FindId(definition.InputObjectId) is not null &&
                CurveAlignGeometryBridge.TryResolveInputCurve(doc, definition.InputObjectId, definition.AlignAtEnd, out var liveInput, out _) &&
                liveInput is not null)
            {
                using (liveInput)
                {
                    initialized = solveService.InitializeFromSnapshot(
                        doc,
                        definition.InputObjectId,
                        definition.AlignAtEnd,
                        liveInput.CoreCurve,
                        masterSpec,
                        out initError);
                }
            }
            else if (definition.BaseCurveSnapshot is not null)
            {
                initialized = solveService.InitializeFromSnapshot(
                    doc,
                    definition.InputObjectId != Guid.Empty ? definition.InputObjectId : rhObj.Id,
                    definition.AlignAtEnd,
                    definition.BaseCurveSnapshot,
                    masterSpec,
                    out initError);
            }
            else
            {
                initError = "Saved pre-align curve snapshot is missing.";
            }

            if (!initialized)
            {
                RhinoApp.WriteLine($"FreeformAlignEdit: {initError}");
                solveService.Dispose();
                return Result.Failure;
            }

            CurveAlignEditSession.Start(doc, definition, solveService, existingAlignedId: rhObj.Id);
            return Result.Success;
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformAlignEdit: {ex.Message}");
            solveService.Dispose();
            return Result.Failure;
        }
    }

    private static bool CanEditAlignObject(RhinoObject rhObj)
    {
        if (SymmetryAlignDefinition.TryReadFromObject(rhObj, out var symDef) && symDef is not null)
            return SymmetryAlignHistoryHandler.CanEdit(rhObj, symDef);

        if (CurveAlignDefinition.TryReadFromObject(rhObj, out var curveDef) && curveDef is not null)
            return CurveAlignHistoryHandler.CanEdit(rhObj, curveDef);

        if (AlignDefinition.TryReadFromObject(rhObj, out var srfDef) && srfDef is not null)
            return AlignHistoryHandler.CanEdit(rhObj, srfDef);

        return false;
    }
}
