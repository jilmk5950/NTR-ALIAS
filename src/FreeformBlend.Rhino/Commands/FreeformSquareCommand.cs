using System;
using FreeformBlend.Core.Square;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Creates an Alias-style 4-sided Square surface from 4 boundary edges/curves (or edge chains),
/// with per-edge Free/G0/G1/G2 continuity, Collinear &amp; Rebuild options, 1-3 &amp; 2-4 Boundary Blend,
/// Explicit/Auto surface structure, live deviation combs, clickable continuity pills, and native History.
/// </summary>
public sealed class FreeformSquareCommand : Command
{
    public static FreeformSquareCommand? Instance { get; private set; }

    private bool _chainEdgesEnabled;
    private bool _autoCosEnabled = true;

    public FreeformSquareCommand()
    {
        Instance = this;
        SquareHistoryHandler.SquareCommandInstance = this;
    }

    public override string EnglishName => "FreeformSquare";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        SquareHistoryHandler.TryReplaySquareHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        // Cancel any active modeless session so temporary preview objects are not pickable.
        ActiveSessionManager.CancelActiveSession();

        if (!BoundaryPickerHelper.TryPickFourBoundaries(
                doc,
                "FreeformSquare",
                ref _chainEdgesEnabled,
                ref _autoCosEnabled,
                out var pickedBoundaries))
        {
            return Result.Cancel;
        }

        if (!SquareBoundaryResolver.TryOrderPickedBoundaries(
                doc,
                pickedBoundaries,
                out var orderedBoundaries,
                out var resolvedLoop,
                out string? loopError) || resolvedLoop is null)
        {
            RhinoApp.WriteLine($"FreeformSquare: {loopError ?? "Could not order the 4 picked boundaries into a closed loop."}");
            return Result.Failure;
        }

        SquareBoundaryResolver.ProbeInitialStructure(
            doc,
            resolvedLoop,
            out int initialUDeg,
            out int initialUSpans,
            out int initialVDeg,
            out int initialVSpans);

        var edgeHasSurface = new bool[4];
        for (int i = 0; i < 4; i++)
            edgeHasSurface[i] = orderedBoundaries[i].Exists(s => s.HasSupportSurface);

        var baseParams = new SquareParameters
        {
            Edge1 = new SquareEdgeSettings { Continuity = edgeHasSurface[0] ? SquareEdgeContinuity.G2 : SquareEdgeContinuity.G0 },
            Edge2 = new SquareEdgeSettings { Continuity = edgeHasSurface[1] ? SquareEdgeContinuity.G2 : SquareEdgeContinuity.G0 },
            Edge3 = new SquareEdgeSettings { Continuity = edgeHasSurface[2] ? SquareEdgeContinuity.G2 : SquareEdgeContinuity.G0 },
            Edge4 = new SquareEdgeSettings { Continuity = edgeHasSurface[3] ? SquareEdgeContinuity.G2 : SquareEdgeContinuity.G0 },
            ExplicitControl = false,
            UDegree = initialUDeg,
            USpans = initialUSpans,
            VDegree = initialVDeg,
            VSpans = initialVSpans
        };

        var definition = new SquareDefinition
        {
            Edge1Segments = orderedBoundaries[0],
            Edge2Segments = orderedBoundaries[1],
            Edge3Segments = orderedBoundaries[2],
            Edge4Segments = orderedBoundaries[3],
            Parameters = baseParams
        };

        FreeformBlendPlugin.Instance?.ApplySquareUserPreferences(definition, edgeHasSurface);

        // Ensure explicit U/V degrees meet the minimum required by the resolved edge continuities.
        int minU = definition.Parameters.MinimumUDegree(edgeHasSurface[3], edgeHasSurface[1]);
        int minV = definition.Parameters.MinimumVDegree(edgeHasSurface[0], edgeHasSurface[2]);
        definition.Parameters = definition.Parameters with
        {
            UDegree = System.Math.Clamp(System.Math.Max(definition.Parameters.UDegree, minU), 1, 9),
            VDegree = System.Math.Clamp(System.Math.Max(definition.Parameters.VDegree, minV), 1, 9)
        };

        if (resolvedLoop.MaxCornerGap > doc.ModelAbsoluteTolerance * 10.0)
        {
            RhinoApp.WriteLine(
                $"FreeformSquare: Resolved 4-boundary loop (max corner gap: {resolvedLoop.MaxCornerGap:F4}).");
        }

        SquareEditSession.Start(doc, definition);
        return Result.Success;
    }
}
