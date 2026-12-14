using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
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
/// Symmetry Plane Align command supporting both Surface natural boundary edges and Curve endpoints,
/// aligning G0–G3 across World XZ (Y=0 default), World YZ, World XY, CPlane, or a Picked Plane,
/// with live Mirror Preview, Plan A scale handles, and native/In-Place construction history.
/// </summary>
public sealed class FreeformSymmetryAlignCommand : Command
{
    public static FreeformSymmetryAlignCommand? Instance { get; private set; }

    public FreeformSymmetryAlignCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformSymmetryAlign";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        SymmetryAlignHistoryHandler.TryReplayHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        while (true)
        {
            using var go = new GetObject();
            go.SetCommandPrompt("Select a surface natural edge or curve end to align to symmetry plane");
            go.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;

            GetResult res = go.Get();
            if (res != GetResult.Object || go.ObjectCount == 0)
                return Result.Cancel;

            using ObjRef pickedRef = go.Object(0);
            doc.Objects.UnselectAll();

            bool isEdge = pickedRef.Edge() is not null || pickedRef.Trim()?.Edge is not null;
            var solveService = new SymmetryAlignSolveService();
            try
            {
                if (isEdge)
                {
                    if (!solveService.InitializeSurface(doc, pickedRef, out string err) || solveService.SurfaceInputInfo is null)
                    {
                        RhinoApp.WriteLine($"FreeformSymmetryAlign: {err}");
                        solveService.Dispose();
                        continue;
                    }

                    var info = solveService.SurfaceInputInfo;
                    var def = new SymmetryAlignDefinition
                    {
                        IsCurve = false,
                        InputObjectId = info.ObjectId,
                        InputEdgeIndex = info.EdgeIndex,
                        InputFaceIndex = info.FaceIndex,
                        InputSide = info.BoundarySide,
                        BaseSurfaceSnapshot = AlignDefinition.CloneSurfaceData(info.CoreSurface)
                    };

                    FreeformBlendPlugin.Instance?.ApplySymmetryAlignUserPreferences(def);
                    doc.Views.Redraw();
                    SymmetryAlignEditSession.Start(doc, def, solveService);
                    return Result.Success;
                }

                if (pickedRef.Curve() is not null)
                {
                    if (!solveService.InitializeCurve(doc, pickedRef, out string err) || solveService.CurveInputInfo is null)
                    {
                        RhinoApp.WriteLine($"FreeformSymmetryAlign: {err}");
                        solveService.Dispose();
                        continue;
                    }

                    var info = solveService.CurveInputInfo;
                    var def = new SymmetryAlignDefinition
                    {
                        IsCurve = true,
                        InputObjectId = info.ObjectId,
                        AlignAtEnd = info.AlignAtEnd,
                        BaseCurveSnapshot = CurveAlignDefinition.CloneCurveData(info.CoreCurve)
                    };

                    FreeformBlendPlugin.Instance?.ApplySymmetryAlignUserPreferences(def);
                    doc.Views.Redraw();
                    SymmetryAlignEditSession.Start(doc, def, solveService);
                    return Result.Success;
                }

                solveService.Dispose();
                RhinoApp.WriteLine("FreeformSymmetryAlign: Please select a surface natural boundary edge or an open curve.");
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformSymmetryAlign: {ex.Message}");
                solveService.Dispose();
                return Result.Failure;
            }
        }
    }
}
