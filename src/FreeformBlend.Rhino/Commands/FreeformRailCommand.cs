using System;
using System.Collections.Generic;
using FreeformBlend.Core.Rail;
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
/// Creates an Alias-style Mono-Rail or Bi-Rail swept surface (Phase 1: 1/2 Gen x 1/2 Rail),
/// with per-boundary Free/G0/G1/G2 continuity, Collinear &amp; Rebuild options, Mono-Rail Natural/Parallel
/// + Rotate/Scale Xform, Bi-Rail Scale/Non-Prop Scale + Proportional, 2-Gen Blend Control,
/// Explicit/Auto surface structure, live deviation combs, corner Warning Arrows, and native History.
/// </summary>
public sealed class FreeformRailCommand : Command
{
    public static FreeformRailCommand? Instance { get; private set; }

    private bool _chainEdgesEnabled;
    private bool _autoCosEnabled = true;

    public FreeformRailCommand()
    {
        Instance = this;
        RailHistoryHandler.RailCommandInstance = this;
    }

    public override string EnglishName => "FreeformRail";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        RailHistoryHandler.TryReplayRailHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        bool[] allCapable = [true, true, true, true];
        var draftDef = new RailDefinition();
        FreeformBlendPlugin.Instance?.ApplyRailUserPreferences(draftDef, allCapable);

        bool userEditedExplicitStructure = false;
        var dialog = new FreeformRailDialog(draftDef, allCapable, isEditMode: false);
        dialog.SetPreSelectionMode(true, BuildStepPrompt(1, draftDef.Parameters.EffectiveGenerationCount, draftDef.Parameters.EffectiveRailCount, "Gen 1"));

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(RailDefinition updated)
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

        void OnSliderDragging(RailDefinition updated) => draftDef = updated;
        void OnReset()
        {
            draftDef = new RailDefinition();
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
            var pickedSlots = new List<BoundarySegmentRef>[4];
            for (int i = 0; i < 4; i++)
                pickedSlots[i] = new List<BoundarySegmentRef>();

            var forbiddenKeys = new HashSet<(Guid, int)>();
            using var conduit = new MultiBoundaryPreviewConduit { Enabled = true };

            try
            {
                int stepCounter = 1;

                // Pick Gen 1 (always required)
                if (!PickOneSlot(doc, ref _chainEdgesEnabled, ref _autoCosEnabled, conduit, forbiddenKeys,
                        slotIndex: 0, label: "Gen 1", shortBadge: "G1",
                        stepCounter++, () => draftDef.Parameters.EffectiveGenerationCount, () => draftDef.Parameters.EffectiveRailCount,
                        dialog, host, out pickedSlots[0]))
                {
                    return Result.Cancel;
                }

                // Pick Gen 2 if GenerationCount == 2 (re-read live from dialog so user can toggle before picking)
                if (draftDef.Parameters.EffectiveGenerationCount >= 2)
                {
                    if (!PickOneSlot(doc, ref _chainEdgesEnabled, ref _autoCosEnabled, conduit, forbiddenKeys,
                            slotIndex: 1, label: "Gen 2", shortBadge: "G2",
                            stepCounter++, () => draftDef.Parameters.EffectiveGenerationCount, () => draftDef.Parameters.EffectiveRailCount,
                            dialog, host, out pickedSlots[1]))
                    {
                        return Result.Cancel;
                    }
                }

                // Pick Rail 1 (always required)
                if (!PickOneSlot(doc, ref _chainEdgesEnabled, ref _autoCosEnabled, conduit, forbiddenKeys,
                        slotIndex: 2, label: "Rail 1", shortBadge: "R1",
                        stepCounter++, () => draftDef.Parameters.EffectiveGenerationCount, () => draftDef.Parameters.EffectiveRailCount,
                        dialog, host, out pickedSlots[2]))
                {
                    return Result.Cancel;
                }

                // Pick Rail 2 if RailCount == 2
                if (draftDef.Parameters.EffectiveRailCount >= 2)
                {
                    if (!PickOneSlot(doc, ref _chainEdgesEnabled, ref _autoCosEnabled, conduit, forbiddenKeys,
                            slotIndex: 3, label: "Rail 2", shortBadge: "R2",
                            stepCounter++, () => draftDef.Parameters.EffectiveGenerationCount, () => draftDef.Parameters.EffectiveRailCount,
                            dialog, host, out pickedSlots[3]))
                    {
                        return Result.Cancel;
                    }
                }
            }
            finally
            {
                conduit.Enabled = false;
                doc.Objects.UnselectAll();
                doc.Views.Redraw();
            }

            if (host.CancelledByDialog)
                return Result.Cancel;

            var definition = dialog.GetCurrentDefinitionSnapshot();
            definition.Gen1Segments = pickedSlots[0];
            definition.Gen2Segments = pickedSlots[1];
            definition.Rail1Segments = pickedSlots[2];
            definition.Rail2Segments = pickedSlots[3];

            // Ensure GenerationCount / RailCount strictly match what was actually picked.
            int finalGenCount = pickedSlots[1].Count > 0 ? 2 : 1;
            int finalRailCount = pickedSlots[3].Count > 0 ? 2 : 1;
            definition.Parameters = definition.Parameters with
            {
                GenerationCount = finalGenCount,
                RailCount = finalRailCount
            };

            if (!RailBoundaryResolver.TryResolveTopology(doc, definition, out var topology, out string? topoErr) || topology is null)
            {
                RhinoApp.WriteLine($"FreeformRail: {topoErr ?? "Could not resolve Rail boundary topology."}");
                return Result.Failure;
            }

            RailBoundaryResolver.ProbeInitialStructure(
                doc,
                topology,
                out int initialUDeg,
                out int initialUSpans,
                out int initialVDeg,
                out int initialVSpans);

            var slotHasSurface = new bool[4];
            for (int i = 0; i < 4; i++)
                slotHasSurface[i] = definition.BoundaryHasSupportSurface(i);

            var p = definition.Parameters;
            for (int i = 0; i < 4; i++)
            {
                var b = p.GetBoundary(i);
                var eff = RailParameters.ResolveEffectiveContinuity(b.Continuity, p.IsBoundaryActive(i), slotHasSurface[i]);
                p = p.WithBoundary(i, b with { Continuity = eff });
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

            int minU = p.MinimumUDegree(slotHasSurface[0], slotHasSurface[1]);
            int minV = p.MinimumVDegree(slotHasSurface[2], slotHasSurface[3]);
            definition.Parameters = p with
            {
                UDegree = System.Math.Clamp(System.Math.Max(p.UDegree, minU), 1, 9),
                VDegree = System.Math.Clamp(System.Math.Max(p.VDegree, minV), 1, 9)
            };

            DetachHandlers();
            host.MarkHandedOff();
            RailEditSession.Start(doc, definition, existingRailId: Guid.Empty, existingDialog: dialog);
            return Result.Success;
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool PickOneSlot(
        RhinoDoc doc,
        ref bool chainEdges,
        ref bool autoCos,
        MultiBoundaryPreviewConduit conduit,
        HashSet<(Guid, int)> forbiddenKeys,
        int slotIndex,
        string label,
        string shortBadge,
        int stepNum,
        Func<int> getGenCount,
        Func<int> getRailCount,
        FreeformRailDialog dialog,
        PreSelectionHost host,
        out List<BoundarySegmentRef> picked)
    {
        picked = new List<BoundarySegmentRef>();
        if (host.CancelledByDialog)
            return false;

        dialog.SetPreSelectionPrompt(BuildStepPrompt(stepNum, getGenCount(), getRailCount(), label));

        if (!BoundaryPickerHelper.TryPickBoundaryChain(
                doc,
                "FreeformRail",
                label,
                ref chainEdges,
                ref autoCos,
                conduit,
                forbiddenKeys,
                out var segs,
                out bool forcePickSupport) || host.CancelledByDialog)
        {
            return false;
        }

        segs = CosSupportResolver.ResolveCosSupportsInteractive(
            doc, segs, label, autoCos, forcePickSupport, out int cosCount);

        if (segs.Count > 1)
            RhinoApp.WriteLine($"FreeformRail: {label} chained {segs.Count} continuous segments.");
        if (cosCount > 0)
            RhinoApp.WriteLine($"FreeformRail: {label} detected {cosCount} Curve-on-Surface (COS) segment(s).");

        foreach (var s in segs)
        {
            if (!s.IsShortPathCos)
                forbiddenKeys.Add((s.ObjectId, s.EdgeIndex));
        }

        picked = segs;
        conduit.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
        conduit.SetLockedBoundary(doc, slotIndex, segs, label: shortBadge);
        doc.Views.Redraw();
        return true;
    }

    private static string BuildStepPrompt(int stepNum, int genCount, int railCount, string label)
    {
        int total = genCount + railCount;
        return $"Step {stepNum}/{total}: Select {label} curve or surface edge(s)";
    }
}
