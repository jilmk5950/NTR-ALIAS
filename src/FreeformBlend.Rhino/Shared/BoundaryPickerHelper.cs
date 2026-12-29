using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Color-coded viewport conduit showing previously locked boundaries with numbered badges
/// (e.g. 1 / 2 / 3 / 4) and the currently active boundary chain highlighted in yellow.
/// </summary>
public sealed class MultiBoundaryPreviewConduit : DisplayConduit, IDisposable
{
    public static readonly Color[] DefaultBoundaryColors =
    {
        Color.DeepSkyBlue,
        Color.FromArgb(255, 145, 35),
        Color.FromArgb(60, 210, 110),
        Color.FromArgb(215, 90, 235)
    };

    private sealed class LockedBoundaryEntry : IDisposable
    {
        public List<Curve> Curves { get; } = new();
        public Color Color { get; set; }
        public string Label { get; set; } = string.Empty;
        public Point3d LabelPoint { get; set; } = Point3d.Unset;

        public void Dispose()
        {
            foreach (var c in Curves)
                c.Dispose();
            Curves.Clear();
        }
    }

    private readonly Dictionary<int, LockedBoundaryEntry> _lockedBoundaries = new();
    private readonly List<Curve> _activeChainCurves = new();

    /// <summary>
    /// Stores and highlights a locked boundary slot (0-based index) with a color and midpoint badge.
    /// </summary>
    public void SetLockedBoundary(
        RhinoDoc doc,
        int boundaryIndex,
        IReadOnlyList<BoundarySegmentRef> segments,
        string? label = null,
        Color? color = null)
    {
        if (_lockedBoundaries.TryGetValue(boundaryIndex, out var existing))
        {
            existing.Dispose();
            _lockedBoundaries.Remove(boundaryIndex);
        }

        if (segments is null || segments.Count == 0)
            return;

        var entry = new LockedBoundaryEntry
        {
            Color = color ?? DefaultBoundaryColors[((boundaryIndex % DefaultBoundaryColors.Length) + DefaultBoundaryColors.Length) % DefaultBoundaryColors.Length],
            Label = string.IsNullOrEmpty(label) ? (boundaryIndex + 1).ToString() : label!
        };

        try
        {
            foreach (var seg in segments)
            {
                Curve? crv = BoundaryChainSampler.ExtractCurveFromSegment(doc, seg);
                if (crv is not null)
                    entry.Curves.Add(crv);
            }

            entry.LabelPoint = ComputeMidpoint(doc, segments, entry.Curves);
            _lockedBoundaries[boundaryIndex] = entry;
        }
        catch
        {
            entry.Dispose();
            throw;
        }
    }

    /// <summary>Removes and disposes a previously locked boundary slot.</summary>
    public void ClearLockedBoundary(int boundaryIndex)
    {
        if (_lockedBoundaries.TryGetValue(boundaryIndex, out var entry))
        {
            entry.Dispose();
            _lockedBoundaries.Remove(boundaryIndex);
        }
    }

    /// <summary>Updates the currently active (yellow) chain preview curves.</summary>
    public void SetActiveChain(RhinoDoc doc, IReadOnlyList<BoundarySegmentRef> segments)
    {
        DisposeCurves(_activeChainCurves);
        if (segments is null || segments.Count == 0)
            return;

        foreach (var seg in segments)
        {
            Curve? crv = BoundaryChainSampler.ExtractCurveFromSegment(doc, seg);
            if (crv is not null)
                _activeChainCurves.Add(crv);
        }
    }

    private static Point3d ComputeMidpoint(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> segments,
        List<Curve> fallbackCurves)
    {
        Point3d? mid = CosSupportResolver.TryGetBoundaryMidpoint(doc, segments);
        if (mid.HasValue && mid.Value.IsValid)
            return mid.Value;

        if (fallbackCurves.Count > 0)
        {
            Curve c = fallbackCurves[fallbackCurves.Count / 2];
            if (!c.NormalizedLengthParameter(0.5, out double tMid))
                tMid = c.Domain.Mid;
            Point3d pt = c.PointAt(tMid);
            if (pt.IsValid)
                return pt;
        }

        return Point3d.Unset;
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
        foreach (var entry in _lockedBoundaries.Values)
        {
            foreach (var c in entry.Curves)
                e.IncludeBoundingBox(c.GetBoundingBox(false));
            if (entry.LabelPoint.IsValid)
                e.IncludeBoundingBox(new BoundingBox(entry.LabelPoint, entry.LabelPoint));
        }

        foreach (var c in _activeChainCurves)
            e.IncludeBoundingBox(c.GetBoundingBox(false));
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        foreach (var entry in _lockedBoundaries.Values)
        {
            foreach (var c in entry.Curves)
                e.Display.DrawCurve(c, entry.Color, 3);

            if (entry.LabelPoint.IsValid &&
                !string.IsNullOrEmpty(entry.Label) &&
                ConduitPrimitives.IsPointInFrontOfNearPlane(e.Viewport, entry.LabelPoint))
            {
                e.Display.DrawDot(entry.LabelPoint, entry.Label, entry.Color, Color.Black);
            }
        }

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
        foreach (var entry in _lockedBoundaries.Values)
            entry.Dispose();
        _lockedBoundaries.Clear();
        DisposeCurves(_activeChainCurves);
    }
}

/// <summary>
/// Reusable interactive single/chain boundary picker supporting ChainEdges, AutoCOS, PickSupport,
/// duplicate-edge prevention across sides, and numbered color-coded viewport feedback.
/// </summary>
public static class BoundaryPickerHelper
{
    /// <summary>
    /// Interactively picks 4 distinct boundary chains (e.g. for Alias-style Square), displaying
    /// previously locked boundaries with color-coded 1 / 2 / 3 / 4 badges and active chain highlight in yellow.
    /// </summary>
    public static bool TryPickFourBoundaries(
        RhinoDoc doc,
        string commandName,
        ref bool chainEdges,
        ref bool autoCos,
        out List<BoundarySegmentRef>[] boundaries,
        Action<string>? onPromptChanged = null,
        Func<bool>? isCancelled = null)
    {
        boundaries = new List<BoundarySegmentRef>[4];
        var forbiddenKeys = new HashSet<(Guid, int)>();

        using var conduit = new MultiBoundaryPreviewConduit { Enabled = true };
        try
        {
            for (int sideIdx = 0; sideIdx < 4; sideIdx++)
            {
                if (isCancelled?.Invoke() == true)
                    return false;

                string sideLabel = $"Boundary {sideIdx + 1}";
                onPromptChanged?.Invoke($"Step {sideIdx + 1}/4: Select {sideLabel} edge(s) or curve(s)");

                if (!TryPickBoundaryChain(
                        doc,
                        commandName,
                        sideLabel,
                        ref chainEdges,
                        ref autoCos,
                        conduit,
                        forbiddenKeys,
                        out var segs,
                        out bool forcePickSupport))
                {
                    return false;
                }

                if (isCancelled?.Invoke() == true)
                    return false;

                segs = CosSupportResolver.ResolveCosSupportsInteractive(
                    doc, segs, sideLabel, autoCos, forcePickSupport, out int cosCount);

                if (segs.Count > 1)
                    RhinoApp.WriteLine($"{commandName}: {sideLabel} chained {segs.Count} continuous segments.");
                if (cosCount > 0)
                    RhinoApp.WriteLine($"{commandName}: {sideLabel} detected {cosCount} Curve-on-Surface (COS) segment(s).");

                foreach (var s in segs)
                {
                    if (!s.IsShortPathCos)
                        forbiddenKeys.Add((s.ObjectId, s.EdgeIndex));
                }

                boundaries[sideIdx] = segs;
                conduit.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                conduit.SetLockedBoundary(doc, sideIdx, segs, label: (sideIdx + 1).ToString());
                doc.Views.Redraw();
            }

            return true;
        }
        finally
        {
            conduit.Enabled = false;
            doc.Objects.UnselectAll();
            doc.Views.Redraw();
        }
    }

    /// <summary>
    /// Interactively picks one boundary (single edge/curve or continuous chain) with ChainEdges,
    /// AutoCOS, and PickSupport command-line toggles, rejecting any edge already present in
    /// <paramref name="forbiddenKeys"/>.
    /// </summary>
    public static bool TryPickBoundaryChain(
        RhinoDoc doc,
        string commandName,
        string sideLabel,
        ref bool chainEdges,
        ref bool autoCos,
        MultiBoundaryPreviewConduit? previewConduit,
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

                bool switchedToManual = false;
                BoundarySegmentRef? seedOpt = null;
                while (true)
                {
                    var res = goSeed.Get();
                    if (res == GetResult.Option)
                    {
                        chainEdges = optSeedChain.CurrentValue;
                        autoCos = optSeedAutoCos.CurrentValue;
                        forcePickSupport = optSeedPickSup.CurrentValue;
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

                if (switchedToManual || !seedOpt.HasValue)
                    continue;

                var seed = seedOpt.Value;
                if (forbiddenKeys is not null && forbiddenKeys.Contains((seed.ObjectId, seed.EdgeIndex)))
                {
                    RhinoApp.WriteLine($"{commandName}: Boundaries cannot share the same edge or curve.");
                    doc.Views.Redraw();
                    continue;
                }

                var autoSegs = FilterForbidden(
                    BoundaryChainSampler.AutoChainTangentEdges(doc, seed, gapTol, angleToleranceDeg: 18.0),
                    forbiddenKeys);

                if (!TryOrderAndValidateChain(doc, autoSegs, out var currentChain, out _, out _, out string err))
                {
                    RhinoApp.WriteLine($"{commandName}: {err}");
                    doc.Views.Redraw();
                    continue;
                }

                previewConduit?.SetActiveChain(doc, currentChain);
                doc.Views.Redraw();
                RhinoApp.WriteLine(
                    $"{commandName}: {sideLabel} auto-chained {currentChain.Count} segment(s). Press Enter to accept, or click an adjacent edge to add / an end edge to remove.");

                // Stage 2: Confirmation & refinement loop keeping the active chain highlighted in yellow.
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
                    var optEditAutoCos = new OptionToggle(autoCos, "No", "Yes");
                    var optEditPickSup = new OptionToggle(forcePickSupport, "No", "Yes");
                    goEdit.AddOptionToggle("ChainEdges", ref optEditChain);
                    goEdit.AddOptionToggle("AutoCOS", ref optEditAutoCos);
                    goEdit.AddOptionToggle("PickSupport", ref optEditPickSup);
                    int optClearIdx = goEdit.AddOption("Clear");

                    var editRes = goEdit.Get();
                    if (editRes == GetResult.Cancel)
                        return false;

                    if (editRes == GetResult.Nothing)
                    {
                        if (TryOrderAndValidateChain(doc, currentChain, out var confirmed, out _, out _, out string confirmErr))
                        {
                            segments = confirmed;
                            previewConduit?.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                            doc.Views.Redraw();
                            return segments.Count > 0;
                        }

                        RhinoApp.WriteLine($"{commandName}: {confirmErr}");
                        continue;
                    }

                    if (editRes == GetResult.Option)
                    {
                        autoCos = optEditAutoCos.CurrentValue;
                        forcePickSupport = optEditPickSup.CurrentValue;

                        if (goEdit.OptionIndex() == optClearIdx)
                        {
                            previewConduit?.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                            doc.Views.Redraw();
                            restartSeed = true;
                            break;
                        }

                        chainEdges = optEditChain.CurrentValue;
                        if (!chainEdges)
                        {
                            previewConduit?.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
                            doc.Views.Redraw();
                            restartSeed = true;
                            break;
                        }
                        continue;
                    }

                    if (editRes != GetResult.Object || goEdit.ObjectCount == 0)
                        return false;

                    autoCos = optEditAutoCos.CurrentValue;
                    forcePickSupport = optEditPickSup.CurrentValue;

                    var extra = ExtractSegmentRef(goEdit.Object(0));
                    doc.Objects.UnselectAll();

                    if (forbiddenKeys is not null && forbiddenKeys.Contains((extra.ObjectId, extra.EdgeIndex)))
                    {
                        RhinoApp.WriteLine($"{commandName}: Boundaries cannot share the same edge or curve.");
                        continue;
                    }

                    int existingIdx = currentChain.FindIndex(s => s.ObjectId == extra.ObjectId && s.EdgeIndex == extra.EdgeIndex);
                    if (existingIdx >= 0)
                    {
                        if (currentChain.Count == 1)
                        {
                            previewConduit?.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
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
                            previewConduit?.SetActiveChain(doc, currentChain);
                            doc.Views.Redraw();
                            RhinoApp.WriteLine($"{commandName}: {sideLabel} updated to {currentChain.Count} segment(s).");
                        }
                        else
                        {
                            RhinoApp.WriteLine($"{commandName}: Removing an interior segment would break the chain. Pick an end segment or use Clear.");
                        }
                        continue;
                    }

                    var extraAuto = BoundaryChainSampler.AutoChainTangentEdges(doc, extra, gapTol, angleToleranceDeg: 18.0);
                    var merged = MergeDistinctSegments(currentChain, extraAuto, forbiddenKeys);

                    if (TryOrderAndValidateChain(doc, merged, out var mergedOrdered, out double maxGap, out double maxAllowed, out string mergeErr))
                    {
                        currentChain = mergedOrdered;
                        previewConduit?.SetActiveChain(doc, currentChain);
                        doc.Views.Redraw();
                        RhinoApp.WriteLine($"{commandName}: {sideLabel} chained {currentChain.Count} segment(s).");
                    }
                    else
                    {
                        if (maxGap > maxAllowed && maxAllowed > 0.0)
                        {
                            RhinoApp.WriteLine(
                                $"{commandName}: Selected segment is not connected to the current {sideLabel} chain (gap {maxGap:F4}, max allowed {maxAllowed:F4}). Press Enter to confirm {sideLabel} first, then select the next boundary.");
                        }
                        else
                        {
                            RhinoApp.WriteLine($"{commandName}: {mergeErr}");
                        }
                        doc.Views.Redraw();
                    }
                }

                if (restartSeed)
                    continue;
            }
            else
            {
                // Manual pick branch (ChainEdges = No): single or multi-pick with retry on validation failure.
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

                bool switchedToChain = false;
                while (true)
                {
                    var res = go.GetMultiple(1, 0);
                    if (res == GetResult.Option)
                    {
                        chainEdges = optChain.CurrentValue;
                        autoCos = optAutoCos.CurrentValue;
                        forcePickSupport = optPickSup.CurrentValue;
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
                        RhinoApp.WriteLine($"{commandName}: Boundaries cannot share the same edge or curve.");
                        doc.Views.Redraw();
                        break;
                    }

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

                    RhinoApp.WriteLine($"{commandName}: {manualErr}");
                    doc.Views.Redraw();
                    break;
                }

                if (switchedToChain)
                    continue;
            }
        }
    }

    /// <summary>Result code for optional multi-boundary sequential picking.</summary>
    public enum OptionalBoundaryPickResult
    {
        Cancelled = 0,
        Picked = 1,
        Finished = 2,
        Undo = 3,
        DeselectExisting = 4
    }

    /// <summary>
    /// Interactively picks one optional boundary (single edge/curve or continuous chain) for multi-section
    /// commands (e.g. FreeformRail 2+ mode), supporting Go/Enter finish, Undo, and click-to-deselect existing keys.
    /// </summary>
    public static OptionalBoundaryPickResult TryPickOptionalBoundaryChain(
        RhinoDoc doc,
        string commandName,
        string sideLabel,
        ref bool chainEdges,
        ref bool autoCos,
        MultiBoundaryPreviewConduit? previewConduit,
        HashSet<(Guid, int)>? forbiddenKeys,
        HashSet<(Guid, int)>? toggleableKeys,
        bool allowFinish,
        bool allowUndo,
        out List<BoundarySegmentRef> segments,
        out bool forcePickSupport,
        out (Guid, int) toggledKey)
    {
        segments = new List<BoundarySegmentRef>();
        forcePickSupport = false;
        toggledKey = (Guid.Empty, -1);
        double gapTol = System.Math.Max(doc.ModelAbsoluteTolerance * 20.0, 0.05);

        while (true)
        {
            using var goSeed = new GetObject();
            goSeed.SetCommandPrompt(allowFinish
                ? $"Select {sideLabel} edge or curve (Enter/Go to continue)"
                : $"Select {sideLabel} edge or curve");
            goSeed.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
            goSeed.SubObjectSelect = true;
            goSeed.EnablePreSelect(false, true);
            goSeed.DeselectAllBeforePostSelect = true;
            goSeed.AcceptNothing(allowFinish);

            var optChain = new OptionToggle(chainEdges, "No", "Yes");
            var optAutoCos = new OptionToggle(autoCos, "No", "Yes");
            var optPickSup = new OptionToggle(forcePickSupport, "No", "Yes");
            goSeed.AddOptionToggle("ChainEdges", ref optChain);
            goSeed.AddOptionToggle("AutoCOS", ref optAutoCos);
            goSeed.AddOptionToggle("PickSupport", ref optPickSup);
            int optGoIdx = allowFinish ? goSeed.AddOption("Go") : -1;
            int optUndoIdx = allowUndo ? goSeed.AddOption("Undo") : -1;

            var res = goSeed.Get();
            if (res == GetResult.Cancel)
                return OptionalBoundaryPickResult.Cancelled;

            if (res == GetResult.Nothing)
                return allowFinish ? OptionalBoundaryPickResult.Finished : OptionalBoundaryPickResult.Cancelled;

            if (res == GetResult.Option)
            {
                chainEdges = optChain.CurrentValue;
                autoCos = optAutoCos.CurrentValue;
                forcePickSupport = optPickSup.CurrentValue;
                int optIdx = goSeed.OptionIndex();
                if (optIdx == optGoIdx)
                    return OptionalBoundaryPickResult.Finished;
                if (optIdx == optUndoIdx)
                    return OptionalBoundaryPickResult.Undo;
                continue;
            }

            if (res != GetResult.Object || goSeed.ObjectCount == 0)
                return OptionalBoundaryPickResult.Cancelled;

            chainEdges = optChain.CurrentValue;
            autoCos = optAutoCos.CurrentValue;
            forcePickSupport = optPickSup.CurrentValue;
            var seed = ExtractSegmentRef(goSeed.Object(0));
            doc.Objects.UnselectAll();

            var key = (seed.ObjectId, seed.EdgeIndex);
            if (toggleableKeys is not null && toggleableKeys.Contains(key))
            {
                toggledKey = key;
                return OptionalBoundaryPickResult.DeselectExisting;
            }

            if (forbiddenKeys is not null && forbiddenKeys.Contains(key))
            {
                RhinoApp.WriteLine($"{commandName}: Boundaries cannot share the same edge or curve.");
                doc.Views.Redraw();
                continue;
            }

            var initialSegs = chainEdges
                ? FilterForbidden(BoundaryChainSampler.AutoChainTangentEdges(doc, seed, gapTol, angleToleranceDeg: 18.0), forbiddenKeys)
                : new List<BoundarySegmentRef> { seed };

            if (!TryOrderAndValidateChain(doc, initialSegs, out var currentChain, out _, out _, out string err))
            {
                RhinoApp.WriteLine($"{commandName}: {err}");
                doc.Views.Redraw();
                continue;
            }

            if (!chainEdges || currentChain.Count == 1)
            {
                segments = currentChain;
                return OptionalBoundaryPickResult.Picked;
            }

            // Preview multi-segment chain for confirmation.
            previewConduit?.SetActiveChain(doc, currentChain);
            doc.Views.Redraw();
            RhinoApp.WriteLine($"{commandName}: {sideLabel} auto-chained {currentChain.Count} segment(s). Press Enter to accept.");

            using var goConfirm = new GetObject();
            goConfirm.SetCommandPrompt($"Press Enter to accept {sideLabel} ({currentChain.Count} seg)");
            goConfirm.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
            goConfirm.SubObjectSelect = true;
            goConfirm.EnablePreSelect(false, true);
            goConfirm.DeselectAllBeforePostSelect = true;
            goConfirm.AcceptNothing(true);
            int optClear = goConfirm.AddOption("Clear");

            var cRes = goConfirm.Get();
            previewConduit?.SetActiveChain(doc, Array.Empty<BoundarySegmentRef>());
            doc.Views.Redraw();

            if (cRes == GetResult.Cancel)
                return OptionalBoundaryPickResult.Cancelled;
            if (cRes == GetResult.Option && goConfirm.OptionIndex() == optClear)
                continue;

            segments = currentChain;
            return OptionalBoundaryPickResult.Picked;
        }
    }

    /// <summary>
    /// Extracts a <see cref="BoundarySegmentRef"/> from a Rhino <see cref="ObjRef"/> (surface edge, extrusion edge, or curve).
    /// </summary>
    public static BoundarySegmentRef ExtractSegmentRef(ObjRef objRef)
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
                        if (trim.Face is not null && trim.TrimType != BrepTrimType.Seam)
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
        var curves = new Curve?[ordered.Count];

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
}
