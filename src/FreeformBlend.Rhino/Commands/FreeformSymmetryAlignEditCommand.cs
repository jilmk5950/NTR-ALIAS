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
/// Query Edit command for Symmetry Plane Align (<c>FreeformSymmetryAlignEdit</c>):
/// re-opens interactive symmetry plane, mirror preview, and scale handle editing on
/// any surface or curve with intact <see cref="SymmetryAlignDefinition"/> construction history.
/// </summary>
public sealed class FreeformSymmetryAlignEditCommand : Command
{
    public override string EnglishName => "FreeformSymmetryAlignEdit";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        using var go = new GetObject();
        go.SetCommandPrompt("Select a Freeform Symmetry Align surface or curve to edit");
        go.GeometryFilter = ObjectType.Brep | ObjectType.Surface | ObjectType.Curve;
        go.SubObjectSelect = false;
        go.SetCustomGeometryFilter((rhObj, _, _) =>
            SymmetryAlignDefinition.TryReadFromObject(rhObj, out var def)
            && def is not null
            && SymmetryAlignHistoryHandler.CanEdit(rhObj, def));

        GetResult res = go.Get();
        if (res != GetResult.Object || go.ObjectCount == 0)
            return Result.Cancel;

        using ObjRef pickedRef = go.Object(0);
        RhinoObject? rhObj = pickedRef.Object();
        if (rhObj is null)
            return Result.Failure;

        if (!SymmetryAlignDefinition.TryReadFromObject(rhObj, out var definition) || definition is null)
        {
            RhinoApp.WriteLine("FreeformSymmetryAlignEdit: Selected object does not contain Symmetry Align metadata.");
            return Result.Failure;
        }

        return RunEdit(doc, rhObj, definition);
    }

    /// <summary>
    /// Shared Query Edit launcher used by both <c>FreeformSymmetryAlignEdit</c> and <c>FreeformAlignEdit</c>.
    /// </summary>
    public static Result RunEdit(RhinoDoc doc, RhinoObject rhObj, SymmetryAlignDefinition definition)
    {
        if (!SymmetryAlignHistoryHandler.CanEdit(rhObj, definition))
        {
            RhinoApp.WriteLine("FreeformSymmetryAlignEdit: Construction history on this object has been broken or purged.");
            return Result.Failure;
        }

        var solveService = new SymmetryAlignSolveService();
        try
        {
            bool initialized = false;
            string initError = string.Empty;

            if (definition.IsCurve)
            {
                if (definition.Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
                    definition.InputObjectId != Guid.Empty &&
                    definition.InputObjectId != rhObj.Id &&
                    doc.Objects.FindId(definition.InputObjectId) is not null &&
                    CurveAlignGeometryBridge.TryResolveInputCurve(doc, definition.InputObjectId, definition.AlignAtEnd, out var liveCurve, out _) &&
                    liveCurve is not null)
                {
                    using (liveCurve)
                    {
                        initialized = solveService.InitializeCurveFromSnapshot(
                            definition.InputObjectId,
                            definition.AlignAtEnd,
                            liveCurve.CoreCurve,
                            out initError,
                            doc.ModelAbsoluteTolerance,
                            doc.ModelAngleToleranceDegrees);
                    }
                }
                else if (definition.BaseCurveSnapshot is not null)
                {
                    initialized = solveService.InitializeCurveFromSnapshot(
                        definition.InputObjectId != Guid.Empty ? definition.InputObjectId : rhObj.Id,
                        definition.AlignAtEnd,
                        definition.BaseCurveSnapshot,
                        out initError,
                        doc.ModelAbsoluteTolerance,
                        doc.ModelAngleToleranceDegrees);
                }
                else
                {
                    initError = "Saved pre-align curve snapshot is missing.";
                }
            }
            else
            {
                if (definition.Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
                    definition.InputObjectId != Guid.Empty &&
                    definition.InputObjectId != rhObj.Id &&
                    definition.InputEdgeIndex >= 0 &&
                    doc.Objects.FindId(definition.InputObjectId) is not null &&
                    AlignGeometryBridge.TryResolveInputEdge(doc, definition.InputObjectId, definition.InputEdgeIndex, definition.InputFaceIndex, out var liveSurface, out _) &&
                    liveSurface is not null)
                {
                    using (liveSurface)
                    {
                        initialized = solveService.InitializeSurfaceFromSnapshot(
                            doc,
                            definition.InputObjectId,
                            liveSurface.BoundarySide,
                            liveSurface.CoreSurface,
                            out initError,
                            baseBrepSnapshot: liveSurface.SourceBrep);
                    }
                }
                else if (definition.BaseSurfaceSnapshot is not null)
                {
                    initialized = solveService.InitializeSurfaceFromSnapshot(
                        doc,
                        definition.InputObjectId != Guid.Empty ? definition.InputObjectId : rhObj.Id,
                        definition.InputSide,
                        definition.BaseSurfaceSnapshot,
                        out initError,
                        baseBrepSnapshot: rhObj.Geometry as Brep);
                }
                else
                {
                    initError = "Saved pre-align surface snapshot is missing.";
                }
            }

            if (!initialized)
            {
                RhinoApp.WriteLine($"FreeformSymmetryAlignEdit: {initError}");
                solveService.Dispose();
                return Result.Failure;
            }

            SymmetryAlignEditSession.Start(doc, definition, solveService, existingAlignedId: rhObj.Id);
            return Result.Success;
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformSymmetryAlignEdit: {ex.Message}");
            solveService.Dispose();
            return Result.Failure;
        }
    }
}
