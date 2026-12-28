using System;
using FreeformBlend.Core.Square;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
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

        bool[] allCapable = [true, true, true, true];
        var draftDef = new SquareDefinition();
        FreeformBlendPlugin.Instance?.ApplySquareUserPreferences(draftDef, allCapable);

        bool userEditedExplicitStructure = false;
        var dialog = new FreeformSquareDialog(draftDef, allCapable, isEditMode: false);
        dialog.SetPreSelectionMode(true, "Step 1/4: Select Boundary 1 edge(s) or curve(s)");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(SquareDefinition updated)
        {
            if (updated.Parameters.ExplicitControl != draftDef.Parameters.ExplicitControl ||
                updated.Parameters.UDegree != draftDef.Parameters.UDegree ||
                updated.Parameters.USpans != draftDef.Parameters.USpans ||
                updated.Parameters.VDegree != draftDef.Parameters.VDegree ||
                updated.Parameters.VSpans != draftDef.Parameters.VSpans)
            {
                userEditedExplicitStructure = true;
            }
            draftDef = updated;
        }

        void OnSliderDragging(SquareDefinition updated) => draftDef = updated;
        void OnReset()
        {
            draftDef = new SquareDefinition();
            userEditedExplicitStructure = false;
            dialog.SyncFromDefinition(draftDef);
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.SliderDragging -= OnSliderDragging;
            dialog.ResetRequested -= OnReset;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.SliderDragging += OnSliderDragging;
        dialog.ResetRequested += OnReset;
        dialog.CancelRequested += OnCancel;

        try
        {
            if (!BoundaryPickerHelper.TryPickFourBoundaries(
                    doc,
                    "FreeformSquare",
                    ref _chainEdgesEnabled,
                    ref _autoCosEnabled,
                    out var pickedBoundaries,
                    onPromptChanged: dialog.SetPreSelectionPrompt,
                    isCancelled: () => host.CancelledByDialog)
                || host.CancelledByDialog)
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

            var definition = dialog.GetCurrentDefinitionSnapshot();
            definition.Edge1Segments = orderedBoundaries[0];
            definition.Edge2Segments = orderedBoundaries[1];
            definition.Edge3Segments = orderedBoundaries[2];
            definition.Edge4Segments = orderedBoundaries[3];

            var p = definition.Parameters;
            for (int i = 0; i < 4; i++)
            {
                var edge = p.GetEdge(i);
                var effCont = SquareParameters.ResolveEffectiveContinuity(edge.Continuity, edgeHasSurface[i]);
                p = p.WithEdge(i, edge with { Continuity = effCont });
            }

            if (!userEditedExplicitStructure)
            {
                p = p with
                {
                    UDegree = initialUDeg,
                    USpans = initialUSpans,
                    VDegree = initialVDeg,
                    VSpans = initialVSpans
                };
            }

            int minU = p.MinimumUDegree(edgeHasSurface[3], edgeHasSurface[1]);
            int minV = p.MinimumVDegree(edgeHasSurface[0], edgeHasSurface[2]);
            definition.Parameters = p with
            {
                UDegree = System.Math.Clamp(System.Math.Max(p.UDegree, minU), 1, 9),
                VDegree = System.Math.Clamp(System.Math.Max(p.VDegree, minV), 1, 9)
            };

            if (resolvedLoop.MaxCornerGap > doc.ModelAbsoluteTolerance * 10.0)
            {
                RhinoApp.WriteLine(
                    $"FreeformSquare: Resolved 4-boundary loop (max corner gap: {resolvedLoop.MaxCornerGap:F4}).");
            }

            DetachHandlers();
            host.MarkHandedOff();
            SquareEditSession.Start(doc, definition, existingDialog: dialog);
            return Result.Success;
        }
        finally
        {
            DetachHandlers();
        }
    }
}
