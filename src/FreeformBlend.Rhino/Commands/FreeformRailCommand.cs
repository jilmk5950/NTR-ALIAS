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
            var pickedGens = new List<List<BoundarySegmentRef>>();
            var pickedGenKeys = new List<HashSet<(Guid, int)>>();
            var allGenKeys = new HashSet<(Guid, int)>();
            var railSlots = new List<BoundarySegmentRef>[2];
            railSlots[0] = new List<BoundarySegmentRef>();
            railSlots[1] = new List<BoundarySegmentRef>();

            var forbiddenKeys = new HashSet<(Guid, int)>();
            using var conduit = new MultiBoundaryPreviewConduit { Enabled = true };

            void RefreshGenConduit()
            {
                for (int k = 0; k < RailParameters.MaxGenerationCount; k++)
                    conduit.ClearLockedBoundary(100 + k);
                conduit.ClearLockedBoundary(0);
                conduit.ClearLockedBoundary(1);

                for (int k = 0; k < pickedGens.Count; k++)
                {
                    var color = k == 0
                        ? MultiBoundaryPreviewConduit.DefaultBoundaryColors[0]
                        : k == pickedGens.Count - 1 && pickedGens.Count >= 2
                            ? MultiBoundaryPreviewConduit.DefaultBoundaryColors[1]
                            : System.Drawing.Color.FromArgb(135, 200, 245);
                    conduit.SetLockedBoundary(doc, 100 + k, pickedGens[k], label: $"G{k + 1}", color: color);
                }
                doc.Views.Redraw();
            }

            void AddGen(List<BoundarySegmentRef> segs)
            {
                var ks = new HashSet<(Guid, int)>();
                foreach (var s in segs)
                {
                    if (!s.IsShortPathCos)
                    {
                        var key = (s.ObjectId, s.EdgeIndex);
                        ks.Add(key);
                        forbiddenKeys.Add(key);
                        allGenKeys.Add(key);
                    }
                }
                pickedGens.Add(segs);
                pickedGenKeys.Add(ks);
            }

            void RemoveGenAt(int idx)
            {
                if (idx < 0 || idx >= pickedGens.Count)
                    return;
                foreach (var key in pickedGenKeys[idx])
                {
                    forbiddenKeys.Remove(key);
                    allGenKeys.Remove(key);
                }
                pickedGens.RemoveAt(idx);
                pickedGenKeys.RemoveAt(idx);
            }

            try
            {
                int stepCounter = 1;

                // Pick Gen 1 (always required)
                if (!PickOneSlot(doc, ref _chainEdgesEnabled, ref _autoCosEnabled, conduit, forbiddenKeys,
                        slotIndex: 0, label: "Gen 1", shortBadge: "G1",
                        stepCounter++, () => draftDef.Parameters.EffectiveGenerationCount, () => draftDef.Parameters.EffectiveRailCount,
                        dialog, host, out var g1Segs))
                {
                    return Result.Cancel;
                }
                AddGen(g1Segs);

                int chosenGenMode = draftDef.Parameters.EffectiveGenerationCount;
                if (chosenGenMode == 2)
                {
                    // Exact 2-Gen workflow
                    if (!PickOneSlot(doc, ref _chainEdgesEnabled, ref _autoCosEnabled, conduit, forbiddenKeys,
                            slotIndex: 1, label: "Gen 2", shortBadge: "G2",
                            stepCounter++, () => draftDef.Parameters.EffectiveGenerationCount, () => draftDef.Parameters.EffectiveRailCount,
                            dialog, host, out var g2Segs))
                    {
                        return Result.Cancel;
                    }
                    AddGen(g2Segs);
                }
                else if (chosenGenMode >= 3)
                {
                    // 2+ Multi-Gen sequential picking workflow with Undo and click-to-deselect
                    RefreshGenConduit();
                    while (pickedGens.Count < RailParameters.MaxGenerationCount)
                    {
                        if (host.CancelledByDialog)
                            return Result.Cancel;

                        bool allowFinish = pickedGens.Count >= 2;
                        bool allowUndo = pickedGens.Count > 1;
                        int nextNum = pickedGens.Count + 1;
                        string nextLabel = $"Gen {nextNum}";

                        dialog.SetPreSelectionPrompt(allowFinish
                            ? $"Pick {nextLabel} ({pickedGens.Count} picked — Enter/Go for Rail 1, click existing to deselect)"
                            : $"Pick {nextLabel} ({pickedGens.Count} picked — select at least 2 generations)");

                        var pickRes = BoundaryPickerHelper.TryPickOptionalBoundaryChain(
                            doc,
                            "FreeformRail",
                            nextLabel,
                            ref _chainEdgesEnabled,
                            ref _autoCosEnabled,
                            conduit,
                            forbiddenKeys,
                            toggleableKeys: allGenKeys,
                            allowFinish: allowFinish,
                            allowUndo: allowUndo,
                            out var segs,
                            out bool forcePickSupport,
                            out var toggledKey);

                        if (host.CancelledByDialog || pickRes == BoundaryPickerHelper.OptionalBoundaryPickResult.Cancelled)
                            return Result.Cancel;

                        if (pickRes == BoundaryPickerHelper.OptionalBoundaryPickResult.Finished)
                            break;

                        if (pickRes == BoundaryPickerHelper.OptionalBoundaryPickResult.Undo)
                        {
                            if (pickedGens.Count > 1)
                            {
                                RemoveGenAt(pickedGens.Count - 1);
                                RefreshGenConduit();
                            }
                            continue;
                        }

                        if (pickRes == BoundaryPickerHelper.OptionalBoundaryPickResult.DeselectExisting)
                        {
                            if (pickedGens.Count <= 1)
                            {
                                RhinoApp.WriteLine("FreeformRail: At least one generation curve must remain selected.");
                                continue;
                            }
                            int removeIdx = pickedGenKeys.FindIndex(ks => ks.Contains(toggledKey));
                            if (removeIdx >= 0)
                            {
                                RemoveGenAt(removeIdx);
                                RefreshGenConduit();
                                RhinoApp.WriteLine($"FreeformRail: Removed generation curve ({pickedGens.Count} remaining).");
                            }
                            continue;
                        }

                        segs = CosSupportResolver.ResolveCosSupportsInteractive(
                            doc, segs, nextLabel, _autoCosEnabled, forcePickSupport, out int cosCount);
                        if (cosCount > 0)
                            RhinoApp.WriteLine($"FreeformRail: {nextLabel} detected {cosCount} Curve-on-Surface (COS) segment(s).");

                        AddGen(segs);
                        RefreshGenConduit();
                    }

                    stepCounter = pickedGens.Count + 1;
                }

                // Pick Rail 1 (always required)
                if (!PickOneSlot(doc, ref _chainEdgesEnabled, ref _autoCosEnabled, conduit, forbiddenKeys,
                        slotIndex: 2, label: "Rail 1", shortBadge: "R1",
                        stepCounter++, () => System.Math.Max(pickedGens.Count, 1), () => draftDef.Parameters.EffectiveRailCount,
                        dialog, host, out railSlots[0]))
                {
                    return Result.Cancel;
                }

                // Pick Rail 2 if RailCount == 2
                if (draftDef.Parameters.EffectiveRailCount >= 2)
                {
                    if (!PickOneSlot(doc, ref _chainEdgesEnabled, ref _autoCosEnabled, conduit, forbiddenKeys,
                            slotIndex: 3, label: "Rail 2", shortBadge: "R2",
                            stepCounter++, () => System.Math.Max(pickedGens.Count, 1), () => draftDef.Parameters.EffectiveRailCount,
                            dialog, host, out railSlots[1]))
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
            definition.Gen1Segments = pickedGens[0];
            definition.InteriorGenSegments = new List<List<BoundarySegmentRef>>();
            definition.Gen2Segments = new List<BoundarySegmentRef>();
            if (pickedGens.Count >= 2)
            {
                definition.Gen2Segments = pickedGens[^1];
                for (int k = 1; k < pickedGens.Count - 1; k++)
                    definition.InteriorGenSegments.Add(pickedGens[k]);
            }
            definition.Rail1Segments = railSlots[0];
            definition.Rail2Segments = railSlots[1];

            // Ensure GenerationCount / RailCount strictly match what was actually picked.
            int finalGenCount = pickedGens.Count;
            int finalRailCount = railSlots[1].Count > 0 ? 2 : 1;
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

            // Persist generation curves in canonical rail-sorted order when 2+ mode reordered user picks.
            if (topology.InteriorGens.Length > 0)
            {
                definition.Gen1Segments = topology.Gen1.Segments;
                definition.Gen2Segments = topology.Gen2!.Value.Segments;
                definition.InteriorGenSegments.Clear();
                for (int m = 0; m < topology.InteriorGens.Length; m++)
                    definition.InteriorGenSegments.Add(topology.InteriorGens[m].Edge.Segments);

                if (topology.WasReordered)
                    RhinoApp.WriteLine($"FreeformRail: Automatically sorted {finalGenCount} generation curves along the rail.");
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
        if (genCount >= 3)
            return $"Step {stepNum}: Select {label} curve or surface edge(s)";
        int total = genCount + railCount;
        return $"Step {stepNum}/{total}: Select {label} curve or surface edge(s)";
    }
}
