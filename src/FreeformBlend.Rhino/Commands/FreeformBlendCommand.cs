using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Creates an Alias 2026-style Freeform Blend surface between two single edges or multi-segment
/// continuous edge chains, with optional ChainEdges auto-chaining, G0-G3 continuity,
/// Exact CV-to-CV single-span control, Modify Parameter, 3D Crown handle, Flow Control, and live history.
/// </summary>
public sealed class FreeformBlendCommand : Command
{
    public static FreeformBlendCommand? Instance { get; private set; }
    private bool _chainEdgesEnabled;
    private bool _autoCosEnabled = true;

    public FreeformBlendCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformBlend";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        BlendHistoryManager.TryReplaySurfaceHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (BlendEditSession.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        var draftDef = new BlendDefinition
        {
            Parameters = new BlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G2,
                ExplicitControl = false,
                SurfaceStructure = BlendSurfaceStructure.SingleSpanBezier,
                OutputType = BlendOutputType.SingleSurface,
                BezierSurfaces = false,
                InteriorFlow = InteriorFlowMode.Free,
                UDegree = 5,
                USpans = 1,
                VSpans = 1
            }
        };
        FreeformBlendPlugin.Instance?.ApplyUserPreferences(draftDef, side1HasSurface: true, side2HasSurface: true);

        bool userEditedExplicitStructure = false;
        bool userEditedOutputType = false;

        var dialog = new FreeformBlendDialog(draftDef, isEditMode: false);
        dialog.SetPreSelectionMode(true, "Step 1/2: Select Side 1 edge(s) or curve(s)");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(BlendDefinition updated)
        {
            if (updated.Parameters.ExplicitControl != draftDef.Parameters.ExplicitControl ||
                updated.Parameters.UDegree != draftDef.Parameters.UDegree ||
                updated.Parameters.USpans != draftDef.Parameters.USpans ||
                updated.Parameters.VDegree != draftDef.Parameters.VDegree ||
                updated.Parameters.VSpans != draftDef.Parameters.VSpans)
            {
                userEditedExplicitStructure = true;
            }
            if (updated.Parameters.OutputType != draftDef.Parameters.OutputType)
                userEditedOutputType = true;
            draftDef = updated;
        }

        void OnSliderDragging(BlendDefinition updated) => draftDef = updated;

        void OnResetDefaults()
        {
            draftDef = new BlendDefinition();
            userEditedExplicitStructure = false;
            userEditedOutputType = false;
            dialog.SyncFromDefinition(draftDef);
            dialog.SetPreSelectionPrompt(dialog.IsPreSelectionMode ? "Step 1/2: Select Side 1 edge(s) or curve(s)" : string.Empty);
        }

        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.SliderDragging -= OnSliderDragging;
            dialog.ResetDefaultsRequested -= OnResetDefaults;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.SliderDragging += OnSliderDragging;
        dialog.ResetDefaultsRequested += OnResetDefaults;
        dialog.CancelRequested += OnCancel;

        try
        {
            List<BoundarySegmentRef> side1Segs;
            List<BoundarySegmentRef> side2Segs;
            HashSet<(Guid, int)> side1Keys;

            using (var previewConduit = new ChainPreviewConduit { Enabled = true })
            {
                try
                {
                    if (!TryPickBoundaryChain(doc, "Side 1", ref _chainEdgesEnabled, ref _autoCosEnabled, previewConduit, forbiddenKeys: null, out side1Segs, out bool forceSup1)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }

                    side1Segs = CosSupportResolver.ResolveCosSupportsInteractive(doc, side1Segs, "Side 1", _autoCosEnabled, forceSup1, out int cos1Count);
                    if (host.CancelledByDialog)
                        return Result.Cancel;
                    if (side1Segs.Count > 1)
                        RhinoApp.WriteLine($"FreeformBlend: Side 1 chained {side1Segs.Count} continuous segments.");
                    if (cos1Count > 0)
                        RhinoApp.WriteLine($"FreeformBlend: Side 1 detected {cos1Count} Curve-on-Surface (COS) segment(s) -> G0-G3 enabled.");

                    previewConduit.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                    previewConduit.SetLockedSide1(doc, side1Segs);
                    doc.Views.Redraw();

                    side1Keys = new HashSet<(Guid, int)>();
                    foreach (var s in side1Segs)
                    {
                        if (!s.IsShortPathCos)
                            side1Keys.Add((s.ObjectId, s.EdgeIndex));
                    }

                    dialog.SetPreSelectionPrompt("Step 2/2: Select Side 2 edge(s) or curve(s)");

                    if (!TryPickBoundaryChain(doc, "Side 2", ref _chainEdgesEnabled, ref _autoCosEnabled, previewConduit, side1Keys, out side2Segs, out bool forceSup2)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }

                    side2Segs = CosSupportResolver.ResolveCosSupportsInteractive(doc, side2Segs, "Side 2", _autoCosEnabled, forceSup2, out int cos2Count);
                    if (host.CancelledByDialog)
                        return Result.Cancel;
                    if (side2Segs.Count > 1)
                        RhinoApp.WriteLine($"FreeformBlend: Side 2 chained {side2Segs.Count} continuous segments.");
                    if (cos2Count > 0)
                        RhinoApp.WriteLine($"FreeformBlend: Side 2 detected {cos2Count} Curve-on-Surface (COS) segment(s) -> G0-G3 enabled.");
                }
                finally
                {
                    previewConduit.Enabled = false;
                    doc.Objects.UnselectAll();
                    doc.Views.Redraw();
                }
            }

            foreach (var s in side2Segs)
            {
                if (!s.IsShortPathCos && side1Keys.Contains((s.ObjectId, s.EdgeIndex)))
                {
                    RhinoApp.WriteLine("FreeformBlend: Side 1 and Side 2 cannot share the same edge or curve.");
                    return Result.Cancel;
                }
            }

            bool autoFlip2 = BoundaryChainSampler.ShouldAutoFlipSide2(doc, side1Segs, side2Segs);
            bool side1HasSurface = side1Segs.Exists(s => s.HasSupportSurface);
            bool side2HasSurface = side2Segs.Exists(s => s.HasSupportSurface);
            bool isMultiChain = side1Segs.Count > 1 || side2Segs.Count > 1;

            ProbeInitialUStructure(doc, side1Segs, side2Segs, autoFlip2, out int initialUDegree, out int initialUSpans, out var initialStructure);

            var definition = dialog.GetCurrentDefinitionSnapshot();
            definition.Side1Segments = side1Segs;
            definition.Side2Segments = side2Segs;

            var p = definition.Parameters;
            var effCont1 = side1HasSurface ? p.Side1Continuity : ContinuityOrder.G0;
            var effCont2 = side2HasSurface ? p.Side2Continuity : ContinuityOrder.G0;
            var effOutput = (!userEditedOutputType && isMultiChain) ? BlendOutputType.MultipleSurfaces : p.OutputType;
            int effUDeg = userEditedExplicitStructure ? p.UDegree : initialUDegree;
            int effUSpans = userEditedExplicitStructure ? p.USpans : initialUSpans;
            var effStructure = userEditedExplicitStructure ? p.SurfaceStructure : initialStructure;
            bool effExplicit = userEditedExplicitStructure ? p.ExplicitControl : (isMultiChain ? false : p.ExplicitControl);

            var merged = p with
            {
                Side1Continuity = effCont1,
                Side2Continuity = effCont2,
                ExplicitControl = effExplicit,
                SurfaceStructure = effStructure,
                OutputType = effOutput,
                UDegree = effUDeg,
                USpans = effUSpans,
                FlipSide2Direction = autoFlip2
            };
            int minVDeg = merged.MinimumVDegree(side1HasSurface, side2HasSurface);
            definition.Parameters = merged with
            {
                VDegree = System.Math.Clamp(userEditedExplicitStructure ? System.Math.Max(merged.VDegree, minVDeg) : minVDeg, 1, 9)
            };

            DetachHandlers();
            host.MarkHandedOff();
            BlendEditSession.Start(doc, definition, existingDialog: dialog);
            return Result.Success;
        }
        finally
        {
            DetachHandlers();
        }
    }

    /// <summary>
    /// Probes selected parent edges/curves (both untrimmed surfaces and free curves) to initialize
    /// U-degree to the highest input degree and U-spans to the natural span count.
    /// </summary>
    internal static void ProbeInitialUStructure(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> side1Segs,
        IReadOnlyList<BoundarySegmentRef> side2Segs,
        bool flipSide2,
        out int initialUDegree,
        out int initialUSpans,
        out BlendSurfaceStructure initialStructure)
    {
        initialUDegree = 5;
        initialUSpans = 1;
        initialStructure = BlendSurfaceStructure.SingleSpanBezier;

        bool isMultiChain = side1Segs.Count > 1 || side2Segs.Count > 1;
        if (!isMultiChain && side1Segs.Count == 1 && side2Segs.Count == 1)
        {
            try
            {
                var s1 = side1Segs[0];
                var s2 = side2Segs[0];
                using var s1Ctx = RhinoEdgeSampler.SampleContextFromSegment(doc, s1, 0.0, 1.0, false, sampleCount: 3);
                using var s2Ctx = RhinoEdgeSampler.SampleContextFromSegment(doc, s2, 0.0, 1.0, flipSide2, sampleCount: 3);

                bool has1 = SingleSpanBlendSolver.TryGetBoundaryStructure(s1Ctx.BoundaryInput, out int deg1, out int spans1, out _);
                bool has2 = SingleSpanBlendSolver.TryGetBoundaryStructure(s2Ctx.BoundaryInput, out int deg2, out int spans2, out _);

                if (has1 && has2)
                {
                    initialUDegree = System.Math.Clamp(System.Math.Max(deg1, deg2), 1, 9);
                    initialUSpans = System.Math.Clamp(System.Math.Max(spans1, spans2), 1, SingleSpanBlendSolver.MaxExplicitSpans);
                    initialStructure = initialUSpans > 1
                        ? BlendSurfaceStructure.ExplicitMultiSpan
                        : BlendSurfaceStructure.SingleSpanBezier;
                }
                else if (has1 || has2)
                {
                    int knownDeg = has1 ? deg1 : deg2;
                    int knownSpans = has1 ? spans1 : spans2;
                    initialUDegree = System.Math.Clamp(System.Math.Max(5, knownDeg), 1, 9);
                    initialUSpans = System.Math.Clamp(knownSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
                    initialStructure = initialUSpans > 1
                        ? BlendSurfaceStructure.ExplicitMultiSpan
                        : BlendSurfaceStructure.SingleSpanBezier;
                }
            }
            catch
            {
                // Keep defaults if probing fails.
            }
            return;
        }

        if (isMultiChain)
        {
            initialUSpans = System.Math.Clamp(System.Math.Max(side1Segs.Count, side2Segs.Count), 1, SingleSpanBlendSolver.MaxExplicitSpans);
            initialStructure = BlendSurfaceStructure.ExplicitMultiSpan;

            int maxSegDeg = 0;
            bool allResolved = true;
            try
            {
                foreach (var seg in side1Segs)
                {
                    using var probeCtx = RhinoEdgeSampler.SampleContextFromSegment(doc, seg, 0.0, 1.0, false, sampleCount: 3);
                    if (SingleSpanBlendSolver.TryGetBoundaryStructure(probeCtx.BoundaryInput, out int d, out _, out _))
                        maxSegDeg = System.Math.Max(maxSegDeg, d);
                    else
                        allResolved = false;
                }
                foreach (var seg in side2Segs)
                {
                    using var probeCtx = RhinoEdgeSampler.SampleContextFromSegment(doc, seg, 0.0, 1.0, false, sampleCount: 3);
                    if (SingleSpanBlendSolver.TryGetBoundaryStructure(probeCtx.BoundaryInput, out int d, out _, out _))
                        maxSegDeg = System.Math.Max(maxSegDeg, d);
                    else
                        allResolved = false;
                }

                if (maxSegDeg > 0)
                    initialUDegree = System.Math.Clamp(allResolved ? maxSegDeg : System.Math.Max(5, maxSegDeg), 1, 9);
            }
            catch
            {
                // Keep default degree 5 if probing fails.
            }
        }
    }

    private static bool TryPickBoundaryChain(
        RhinoDoc doc,
        string sideLabel,
        ref bool chainEdges,
        ref bool autoCos,
        ChainPreviewConduit previewConduit,
        HashSet<(Guid, int)>? forbiddenKeys,
        out List<BoundarySegmentRef> segments,
        out bool forcePickSupport)
    {
        segments = new List<BoundarySegmentRef>();
        forcePickSupport = false;
        double gapTol = System.Math.Max(doc.ModelAbsoluteTolerance * 20.0, 0.05);

        while (true)
        {
            if (chainEdges)
            {
                // Stage 1: Single-click seed pick with immediate auto-chain & viewport highlight.
                using var goSeed = new GetObject();
                goSeed.SetCommandPrompt($"Select {sideLabel} edge or curve to chain");
                goSeed.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
                goSeed.SubObjectSelect = true;
                goSeed.EnablePreSelect(false, true);
                goSeed.DeselectAllBeforePostSelect = true;
                var optSeedChain = new OptionToggle(chainEdges, "No", "Yes");
                var optSeedAutoCos = new OptionToggle(autoCos, "No", "Yes");
                var optSeedPickSup = new OptionToggle(forcePickSupport, "No", "Yes");
                goSeed.AddOptionToggle("ChainEdges", ref optSeedChain);
                goSeed.AddOptionToggle("AutoCOS", ref optSeedAutoCos);
                goSeed.AddOptionToggle("PickSupport", ref optSeedPickSup);
                int optSeedShortPathIdx = goSeed.AddOption("ShortPath");

                bool switchedToManual = false;
                bool pickedShortPath = false;
                BoundarySegmentRef? seedOpt = null;
                while (true)
                {
                    var res = goSeed.Get();
                    if (res == GetResult.Option)
                    {
                        chainEdges = optSeedChain.CurrentValue;
                        autoCos = optSeedAutoCos.CurrentValue;
                        forcePickSupport = optSeedPickSup.CurrentValue;
                        if (goSeed.OptionIndex() == optSeedShortPathIdx)
                        {
                            if (TryPickShortPathOnSurface(doc, sideLabel, out BoundarySegmentRef spSeg))
                            {
                                segments = new List<BoundarySegmentRef> { spSeg };
                                return true;
                            }
                            pickedShortPath = true;
                            break;
                        }
                        if (!chainEdges)
                        {
                            switchedToManual = true;
                            break;
                        }
                        continue;
                    }

                    if (res != GetResult.Object || goSeed.ObjectCount == 0)
                        return false;

                    chainEdges = optSeedChain.CurrentValue;
                    autoCos = optSeedAutoCos.CurrentValue;
                    forcePickSupport = optSeedPickSup.CurrentValue;
                    seedOpt = ExtractSegmentRef(goSeed.Object(0));
                    doc.Objects.UnselectAll();
                    break;
                }

                if (switchedToManual || pickedShortPath || !seedOpt.HasValue)
                    continue;

                var seed = seedOpt.Value;
                if (forbiddenKeys is not null && forbiddenKeys.Contains((seed.ObjectId, seed.EdgeIndex)))
                {
                    RhinoApp.WriteLine("FreeformBlend: Side 1 and Side 2 cannot share the same edge or curve.");
                    doc.Views.Redraw();
                    continue;
                }

                var autoSegs = FilterForbidden(
                    BoundaryChainSampler.AutoChainTangentEdges(doc, seed, gapTol, angleToleranceDeg: 18.0),
                    forbiddenKeys);

                if (!TryOrderAndValidateChain(doc, autoSegs, out var currentChain, out _, out _, out string err))
                {
                    RhinoApp.WriteLine($"FreeformBlend: {err}");
                    doc.Views.Redraw();
                    continue;
                }

                previewConduit.SetActiveChain(doc, currentChain);
                doc.Views.Redraw();
                RhinoApp.WriteLine(
                    $"FreeformBlend: {sideLabel} auto-chained {currentChain.Count} segment(s). Press Enter to accept, or click an adjacent edge to add / an end edge to remove.");

                // Stage 2: Confirmation & refinement loop keeping the full chain highlighted in yellow.
                bool restartSeed = false;
                while (true)
                {
                    using var goEdit = new GetObject();
                    goEdit.SetCommandPrompt($"Press Enter to accept {sideLabel} ({currentChain.Count} seg), or pick adjacent edge to add/remove");
                    goEdit.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
                    goEdit.SubObjectSelect = true;
                    goEdit.EnablePreSelect(false, true);
                    goEdit.DeselectAllBeforePostSelect = true;
                    goEdit.AcceptNothing(true);

                    var optEditChain = new OptionToggle(chainEdges, "No", "Yes");
                    goEdit.AddOptionToggle("ChainEdges", ref optEditChain);
                    int optClearIdx = goEdit.AddOption("Clear");

                    var editRes = goEdit.Get();
                    if (editRes == GetResult.Cancel)
                        return false;

                    if (editRes == GetResult.Nothing)
                    {
                        if (TryOrderAndValidateChain(doc, currentChain, out var confirmed, out _, out _, out string confirmErr))
                        {
                            segments = confirmed;
                            previewConduit.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                            doc.Views.Redraw();
                            return segments.Count > 0;
                        }

                        RhinoApp.WriteLine($"FreeformBlend: {confirmErr}");
                        continue;
                    }

                    if (editRes == GetResult.Option)
                    {
                        if (goEdit.OptionIndex() == optClearIdx)
                        {
                            previewConduit.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                            doc.Views.Redraw();
                            restartSeed = true;
                            break;
                        }

                        chainEdges = optEditChain.CurrentValue;
                        if (!chainEdges)
                        {
                            previewConduit.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                            doc.Views.Redraw();
                            restartSeed = true;
                            break;
                        }
                        continue;
                    }

                    if (editRes != GetResult.Object || goEdit.ObjectCount == 0)
                        return false;

                    var extra = ExtractSegmentRef(goEdit.Object(0));
                    doc.Objects.UnselectAll();

                    if (forbiddenKeys is not null && forbiddenKeys.Contains((extra.ObjectId, extra.EdgeIndex)))
                    {
                        RhinoApp.WriteLine("FreeformBlend: Side 1 and Side 2 cannot share the same edge or curve.");
                        continue;
                    }

                    int existingIdx = currentChain.FindIndex(s => s.ObjectId == extra.ObjectId && s.EdgeIndex == extra.EdgeIndex);
                    if (existingIdx >= 0)
                    {
                        if (currentChain.Count == 1)
                        {
                            previewConduit.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                            doc.Views.Redraw();
                            restartSeed = true;
                            break;
                        }

                        var reduced = new List<BoundarySegmentRef>(currentChain.Count - 1);
                        for (int k = 0; k < currentChain.Count; k++)
                        {
                            if (k != existingIdx)
                                reduced.Add(currentChain[k]);
                        }

                        if (TryOrderAndValidateChain(doc, reduced, out var reducedOrdered, out _, out _, out _))
                        {
                            currentChain = reducedOrdered;
                            previewConduit.SetActiveChain(doc, currentChain);
                            doc.Views.Redraw();
                            RhinoApp.WriteLine($"FreeformBlend: {sideLabel} updated to {currentChain.Count} segment(s).");
                        }
                        else
                        {
                            RhinoApp.WriteLine("FreeformBlend: Removing an interior segment would break the chain. Pick an end segment or use Clear.");
                        }
                        continue;
                    }

                    var extraAuto = BoundaryChainSampler.AutoChainTangentEdges(doc, extra, gapTol, angleToleranceDeg: 18.0);
                    var merged = MergeDistinctSegments(currentChain, extraAuto, forbiddenKeys);

                    if (TryOrderAndValidateChain(doc, merged, out var mergedOrdered, out double maxGap, out double maxAllowed, out string mergeErr))
                    {
                        currentChain = mergedOrdered;
                        previewConduit.SetActiveChain(doc, currentChain);
                        doc.Views.Redraw();
                        RhinoApp.WriteLine($"FreeformBlend: {sideLabel} chained {currentChain.Count} segment(s).");
                    }
                    else
                    {
                        if (maxGap > maxAllowed && maxAllowed > 0.0)
                        {
                            RhinoApp.WriteLine(
                                $"FreeformBlend: Selected segment is not connected to the current {sideLabel} chain (gap {maxGap:F4}, max allowed {maxAllowed:F4}). Press Enter to confirm {sideLabel} first, then select the next side.");
                        }
                        else
                        {
                            RhinoApp.WriteLine($"FreeformBlend: {mergeErr}");
                        }
                        doc.Views.Redraw();
                    }
                }

                if (restartSeed)
                    continue;
            }
            else
            {
                // Manual multi-pick branch (ChainEdges = No) with retry-on-validation-error.
                using var go = new GetObject();
                go.SetCommandPrompt($"Select {sideLabel} surface edge(s) or curve(s)");
                go.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
                go.SubObjectSelect = true;
                go.EnablePreSelect(false, true);
                go.DeselectAllBeforePostSelect = true;

                var optChain = new OptionToggle(chainEdges, "No", "Yes");
                var optAutoCos = new OptionToggle(autoCos, "No", "Yes");
                var optPickSup = new OptionToggle(forcePickSupport, "No", "Yes");
                go.AddOptionToggle("ChainEdges", ref optChain);
                go.AddOptionToggle("AutoCOS", ref optAutoCos);
                go.AddOptionToggle("PickSupport", ref optPickSup);
                int optShortPathIdx = go.AddOption("ShortPath");

                bool switchedToChain = false;
                while (true)
                {
                    var res = go.GetMultiple(1, 0);
                    if (res == GetResult.Option)
                    {
                        chainEdges = optChain.CurrentValue;
                        autoCos = optAutoCos.CurrentValue;
                        forcePickSupport = optPickSup.CurrentValue;
                        if (go.OptionIndex() == optShortPathIdx)
                        {
                            if (TryPickShortPathOnSurface(doc, sideLabel, out BoundarySegmentRef spSeg))
                            {
                                segments = new List<BoundarySegmentRef> { spSeg };
                                return true;
                            }
                            break;
                        }
                        if (chainEdges)
                        {
                            switchedToChain = true;
                            break;
                        }
                        continue;
                    }

                    if (res != GetResult.Object || go.ObjectCount == 0)
                        return false;

                    chainEdges = optChain.CurrentValue;
                    autoCos = optAutoCos.CurrentValue;
                    forcePickSupport = optPickSup.CurrentValue;

                    var picked = new List<BoundarySegmentRef>();
                    var seen = new HashSet<(Guid, int)>();
                    bool hasForbidden = false;

                    for (int i = 0; i < go.ObjectCount; i++)
                    {
                        var seg = ExtractSegmentRef(go.Object(i));
                        if (forbiddenKeys is not null && forbiddenKeys.Contains((seg.ObjectId, seg.EdgeIndex)))
                            hasForbidden = true;
                        if (seen.Add((seg.ObjectId, seg.EdgeIndex)))
                            picked.Add(seg);
                    }

                    doc.Objects.UnselectAll();

                    if (hasForbidden)
                    {
                        RhinoApp.WriteLine("FreeformBlend: Side 1 and Side 2 cannot share the same edge or curve.");
                        doc.Views.Redraw();
                        break;
                    }

                    // If user toggled ChainEdges=Yes before Enter and picked a single edge/curve, auto-chain it too.
                    if (chainEdges && picked.Count == 1)
                    {
                        picked = FilterForbidden(
                            BoundaryChainSampler.AutoChainTangentEdges(doc, picked[0], gapTol, angleToleranceDeg: 18.0),
                            forbiddenKeys);
                    }

                    if (TryOrderAndValidateChain(doc, picked, out var orderedRefs, out _, out _, out string manualErr))
                    {
                        segments = orderedRefs;
                        return segments.Count > 0;
                    }

                    RhinoApp.WriteLine($"FreeformBlend: {manualErr}");
                    doc.Views.Redraw();
                    break;
                }

                if (switchedToChain)
                    continue;
            }
        }
    }

    private static List<BoundarySegmentRef> FilterForbidden(
        IReadOnlyList<BoundarySegmentRef> segs,
        HashSet<(Guid, int)>? forbiddenKeys)
    {
        var list = new List<BoundarySegmentRef>(segs.Count);
        var seen = new HashSet<(Guid, int)>();
        foreach (var s in segs)
        {
            var key = (s.ObjectId, s.EdgeIndex);
            if (forbiddenKeys is not null && forbiddenKeys.Contains(key))
                continue;
            if (seen.Add(key))
                list.Add(s);
        }
        return list;
    }

    private static List<BoundarySegmentRef> MergeDistinctSegments(
        IReadOnlyList<BoundarySegmentRef> current,
        IReadOnlyList<BoundarySegmentRef> extra,
        HashSet<(Guid, int)>? forbiddenKeys)
    {
        var merged = new List<BoundarySegmentRef>(current.Count + extra.Count);
        var seen = new HashSet<(Guid, int)>();
        foreach (var s in current)
        {
            if (seen.Add((s.ObjectId, s.EdgeIndex)))
                merged.Add(s);
        }
        foreach (var s in extra)
        {
            var key = (s.ObjectId, s.EdgeIndex);
            if (forbiddenKeys is not null && forbiddenKeys.Contains(key))
                continue;
            if (seen.Add(key))
                merged.Add(s);
        }
        return merged;
    }

    private static bool TryOrderAndValidateChain(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> raw,
        out List<BoundarySegmentRef> orderedRefs,
        out double maxGap,
        out double maxAllowed,
        out string errorMessage)
    {
        orderedRefs = new List<BoundarySegmentRef>();
        maxGap = 0.0;
        maxAllowed = 0.0;
        errorMessage = string.Empty;

        if (raw.Count == 0)
        {
            errorMessage = "No valid edge or curve selected.";
            return false;
        }

        if (raw.Count > 1 && ContainsClosedSegment(doc, raw))
        {
            errorMessage = "Closed edges or curves cannot be combined into a multi-segment chain.";
            return false;
        }

        var ordered = BoundaryChainSampler.OrderSegments(doc, raw, out var joined);
        joined?.Dispose();

        if (ordered.Count != raw.Count)
        {
            errorMessage = "One or more selected segments could not be joined into a valid chain.";
            return false;
        }

        if (ordered.Count > 1 && !ValidateAdjacentChainGaps(doc, ordered, out maxGap, out maxAllowed))
        {
            errorMessage = $"Selected segments have an endpoint gap of {maxGap:F4} (max allowed {maxAllowed:F4}). Please select connected continuous edges/curves.";
            return false;
        }

        foreach (var item in ordered)
            orderedRefs.Add(item.Ref);

        return orderedRefs.Count > 0;
    }

    private sealed class ChainPreviewConduit : DisplayConduit, IDisposable
    {
        private readonly List<Curve> _lockedSide1Curves = new();
        private readonly List<Curve> _activeChainCurves = new();

        public void SetLockedSide1(RhinoDoc doc, IReadOnlyList<BoundarySegmentRef> segs)
            => ReplaceCurves(doc, _lockedSide1Curves, segs);

        public void SetActiveChain(RhinoDoc doc, IReadOnlyList<BoundarySegmentRef> segs)
            => ReplaceCurves(doc, _activeChainCurves, segs);

        private static void ReplaceCurves(RhinoDoc doc, List<Curve> target, IReadOnlyList<BoundarySegmentRef> segs)
        {
            DisposeCurves(target);
            foreach (var seg in segs)
            {
                var crv = BoundaryChainSampler.ExtractCurveFromSegment(doc, seg);
                if (crv is not null)
                    target.Add(crv);
            }
        }

        private static void DisposeCurves(List<Curve> curves)
        {
            foreach (var c in curves)
                c.Dispose();
            curves.Clear();
        }

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            base.CalculateBoundingBox(e);
            foreach (var c in _lockedSide1Curves)
                e.IncludeBoundingBox(c.GetBoundingBox(false));
            foreach (var c in _activeChainCurves)
                e.IncludeBoundingBox(c.GetBoundingBox(false));
        }

        protected override void DrawOverlay(DrawEventArgs e)
        {
            foreach (var c in _lockedSide1Curves)
                e.Display.DrawCurve(c, Color.DeepSkyBlue, 3);

            foreach (var c in _activeChainCurves)
            {
                e.Display.DrawCurve(c, Color.Yellow, 4);
                e.Display.DrawPoint(c.PointAtStart, PointStyle.RoundSimple, 4, Color.Yellow);
                e.Display.DrawPoint(c.PointAtEnd, PointStyle.RoundSimple, 4, Color.Yellow);
            }
        }

        public void Dispose()
        {
            Enabled = false;
            DisposeCurves(_lockedSide1Curves);
            DisposeCurves(_activeChainCurves);
        }
    }

    private static bool ContainsClosedSegment(RhinoDoc doc, IReadOnlyList<BoundarySegmentRef> picked)
    {
        foreach (var seg in picked)
        {
            var obj = doc.Objects.FindId(seg.ObjectId);
            if (obj is null) continue;
            using var crv = BoundaryChainSampler.ExtractCurvePublic(obj.Geometry, seg.EdgeIndex);
            if (crv is null) continue;
            double len = System.Math.Max(crv.GetLength(), 1e-6);
            double closedTol = System.Math.Max(1e-4, len * 1e-4);
            if (crv.IsClosed || crv.PointAtStart.DistanceTo(crv.PointAtEnd) <= closedTol)
                return true;
        }
        return false;
    }

    private static bool ValidateAdjacentChainGaps(
        RhinoDoc doc,
        IReadOnlyList<BoundaryChainSampler.OrderedSegment> ordered,
        out double maxGap,
        out double maxAllowed)
    {
        maxGap = 0.0;
        double minSegLen = double.MaxValue;
        var curves = new global::Rhino.Geometry.Curve?[ordered.Count];

        try
        {
            for (int i = 0; i < ordered.Count; i++)
            {
                var seg = ordered[i];
                var crv = BoundaryChainSampler.ExtractCurvePublic(seg.Geometry, seg.Ref.EdgeIndex);
                if (crv is null)
                {
                    maxAllowed = 0.0;
                    return false;
                }
                if (seg.Reversed)
                    crv.Reverse();
                curves[i] = crv;
                double len = crv.GetLength();
                if (len < minSegLen)
                    minSegLen = len;
            }

            double baseTol = System.Math.Max(doc.ModelAbsoluteTolerance * 50.0, 0.05);
            double lengthCap = System.Math.Max(minSegLen * 0.25, doc.ModelAbsoluteTolerance * 10.0);
            maxAllowed = System.Math.Min(baseTol, lengthCap);

            for (int i = 0; i < curves.Length - 1; i++)
            {
                double gap = curves[i]!.PointAtEnd.DistanceTo(curves[i + 1]!.PointAtStart);
                if (gap > maxGap)
                    maxGap = gap;
            }

            return maxGap <= maxAllowed;
        }
        finally
        {
            for (int i = 0; i < curves.Length; i++)
                curves[i]?.Dispose();
        }
    }

    private static BoundarySegmentRef ExtractSegmentRef(ObjRef objRef)
    {
        var edge = objRef.Edge();
        int edgeIdx = edge?.EdgeIndex ?? -1;
        int faceIdx = -1;

        if (edge is not null)
        {
            var brep = objRef.Brep() ?? edge.Brep;
            bool ownsBrep = false;
            if (brep is null &&
                RhinoEdgeSampler.TryResolveBrep(objRef.Object()?.Geometry, out var resolvedBrep, out ownsBrep))
            {
                brep = resolvedBrep;
            }

            try
            {
                if (brep is not null && edgeIdx >= 0 && edgeIdx < brep.Edges.Count)
                {
                    var resolvedEdge = brep.Edges[edgeIdx];
                    foreach (int tIdx in resolvedEdge.TrimIndices())
                    {
                        var trim = brep.Trims[tIdx];
                        if (trim.Face is not null && trim.TrimType != global::Rhino.Geometry.BrepTrimType.Seam)
                        {
                            faceIdx = trim.Face.FaceIndex;
                            break;
                        }
                    }
                }
            }
            finally
            {
                if (ownsBrep)
                    brep?.Dispose();
            }
        }

        return new BoundarySegmentRef(objRef.ObjectId, edgeIdx, faceIdx);
    }

    private static bool TryPickShortPathOnSurface(
        RhinoDoc doc,
        string sideLabel,
        out BoundarySegmentRef segment)
    {
        segment = default;

        using var goSurf = new GetObject();
        goSurf.SetCommandPrompt($"Select {sideLabel} surface for ShortPath COS");
        goSurf.GeometryFilter = ObjectType.Surface;
        goSurf.SubObjectSelect = true;
        goSurf.EnablePreSelect(false, true);
        goSurf.DeselectAllBeforePostSelect = true;

        if (goSurf.Get() != GetResult.Object || goSurf.ObjectCount == 0)
            return false;

        ObjRef picked = goSurf.Object(0);
        Guid objId = picked.ObjectId;
        int faceIdx = picked.GeometryComponentIndex.ComponentIndexType == ComponentIndexType.BrepFace
            ? picked.GeometryComponentIndex.Index
            : 0;
        doc.Objects.UnselectAll();

        var rhObj = doc.Objects.FindId(objId);
        if (rhObj is null || !RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null || brep.Faces.Count == 0)
            return false;

        try
        {
            faceIdx = System.Math.Clamp(faceIdx, 0, brep.Faces.Count - 1);
            BrepFace face = brep.Faces[faceIdx];
            Surface srf = face.UnderlyingSurface();
            double tol = System.Math.Max(doc.ModelAbsoluteTolerance * 0.5, 1e-4);

            using var gp1 = new GetPoint();
            gp1.SetCommandPrompt($"Pick start point on {sideLabel} surface");
            gp1.Constrain(face, allowPickingPointOffObject: false);
            if (gp1.Get() != GetResult.Point)
                return false;

            Point3d p1 = gp1.Point();
            if (gp1.PointOnSurface(out double u1, out double v1) is null &&
                !srf.ClosestPoint(p1, out u1, out v1))
            {
                return false;
            }
            Point2d norm1 = ShortPathCosResolver.ToNormalizedUv(srf, u1, v1);
            Point2d startUv = ShortPathCosResolver.FromNormalizedUv(srf, norm1.X, norm1.Y);
            Point3d startPt = srf.PointAt(startUv.X, startUv.Y);

            while (true)
            {
                using var gp2 = new ShortPathEndGetPoint(face, srf, startPt, startUv, tol);
                gp2.SetCommandPrompt($"Pick end point on {sideLabel} surface");
                gp2.Constrain(face, allowPickingPointOffObject: false);
                if (gp2.Get() != GetResult.Point)
                    return false;

                Point3d p2 = gp2.Point();
                if (gp2.PointOnSurface(out double u2, out double v2) is null &&
                    !srf.ClosestPoint(p2, out u2, out v2))
                {
                    continue;
                }

                Point2d norm2 = ShortPathCosResolver.ToNormalizedUv(srf, u2, v2);
                Point2d endUv = ShortPathCosResolver.FromNormalizedUv(srf, norm2.X, norm2.Y);

                using Curve? verify = ShortPathCosResolver.TryBuildShortPathCurveOnFace(face, startUv, endUv, tol);
                if (verify is null)
                {
                    RhinoApp.WriteLine("FreeformBlend: Pick two distinct points on the surface to build a ShortPath COS.");
                    continue;
                }

                segment = new BoundarySegmentRef(
                    ObjectId: objId,
                    EdgeIndex: -1,
                    FaceIndex: faceIdx,
                    SupportObjectId: objId,
                    SupportFaceIndex: faceIdx,
                    ShortPathStartU: norm1.X,
                    ShortPathStartV: norm1.Y,
                    ShortPathEndU: norm2.X,
                    ShortPathEndV: norm2.Y);
                return true;
            }
        }
        finally
        {
            if (ownsBrep)
                brep.Dispose();
        }
    }

    private sealed class ShortPathEndGetPoint : GetPoint
    {
        private readonly BrepFace _face;
        private readonly Surface _srf;
        private readonly Point3d _startPt;
        private readonly global::Rhino.Geometry.Point2d _startUv;
        private readonly double _tolerance;
        private readonly Stopwatch _throttle = Stopwatch.StartNew();
        private global::Rhino.Geometry.Point2d _lastUv = global::Rhino.Geometry.Point2d.Unset;
        private Curve? _previewCurve;

        public ShortPathEndGetPoint(BrepFace face, Surface srf, Point3d startPt, global::Rhino.Geometry.Point2d startUv, double tolerance)
        {
            _face = face;
            _srf = srf;
            _startPt = startPt;
            _startUv = startUv;
            _tolerance = tolerance;
        }

        protected override void OnMouseMove(GetPointMouseEventArgs e)
        {
            base.OnMouseMove(e);
            if (!e.Point.IsValid || _throttle.ElapsedMilliseconds < 18)
                return;

            double u, v;
            if (PointOnSurface(out u, out v) is null && !_srf.ClosestPoint(e.Point, out u, out v))
                return;

            var curUv = new global::Rhino.Geometry.Point2d(u, v);
            if (_lastUv.IsValid && curUv.DistanceTo(_lastUv) < 1e-6)
                return;

            _throttle.Restart();
            _lastUv = curUv;

            _previewCurve?.Dispose();
            _previewCurve = ShortPathCosResolver.TryBuildShortPathCurveOnFace(_face, _startUv, curUv, _tolerance);
        }

        protected override void OnDynamicDraw(GetPointDrawEventArgs e)
        {
            base.OnDynamicDraw(e);
            var orange = global::System.Drawing.Color.FromArgb(245, 145, 30);

            if (_previewCurve is not null)
                e.Display.DrawCurve(_previewCurve, orange, 2);
            else if (_startPt.IsValid && e.CurrentPoint.IsValid)
                e.Display.DrawLine(_startPt, e.CurrentPoint, orange, 2);

            if (_startPt.IsValid)
                e.Display.DrawPoint(_startPt, PointStyle.RoundControlPoint, 6, orange);
            if (e.CurrentPoint.IsValid)
                e.Display.DrawPoint(e.CurrentPoint, PointStyle.RoundControlPoint, 6, orange);
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing)
            {
                _previewCurve?.Dispose();
                _previewCurve = null;
            }
            base.Dispose(disposing);
        }
    }
}
