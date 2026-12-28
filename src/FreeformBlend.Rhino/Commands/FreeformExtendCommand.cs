using System;
using System.Collections.Generic;
using FreeformBlend.Core.Extend;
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
/// Autodesk Alias 2026-style Surface Extend (Along Edge, In-Place) command for Rhino 9.
/// Accepts single-face untrimmed natural isoparametric surface edges, with optional G1 tangent Chain Select,
/// live 3D double-arrow manipulators, negative shrink support, and non-blocking Control Window.
/// </summary>
public sealed class FreeformExtendCommand : Command
{
    public static FreeformExtendCommand? Instance { get; private set; }

    public FreeformExtendCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformExtend";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        // Cancel any open modeless session before picking so temporary live preview objects are never pickable.
        ActiveSessionManager.CancelActiveSession();

        ExtendMeasurementMode prefMeasurement = ExtendMeasurementMode.Distance;
        bool chainSelect = false;
        bool prefInterCont = false;
        bool prefShowHull = false;
        double prefDragSens = 0.0;

        FreeformBlendPlugin.Instance?.ReadExtendPreferences(
            out prefMeasurement,
            out chainSelect,
            out prefInterCont,
            out prefShowHull,
            out prefDragSens);

        var draftParams = new ExtendParameters
        {
            Measurement = prefMeasurement,
            ChainSelect = chainSelect,
            InterContinuityCheck = prefInterCont,
            ActiveHandle = ExtendActiveHandle.Middle
        };

        var dialog = new FreeformExtendDialog(
            draftParams,
            prefShowHull,
            prefDragSens,
            characteristicSideLen: 10.0,
            startSideLen: 10.0,
            endSideLen: 10.0,
            isMultiTarget: false,
            allowOuterCorners: false);
        dialog.SetPreSelectionMode(true, "Select natural untrimmed surface edge to extend");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(ExtendParameters p, bool _) => draftParams = p;
        void OnChainSelectToggled(bool enabled)
        {
            chainSelect = enabled;
            draftParams = draftParams with { ChainSelect = enabled };
            GetBaseClass.PostCustomMessage("ChainSelect");
        }
        void OnDisplayOptionsChanged(bool showHull, double dragSens)
        {
            prefShowHull = showHull;
            prefDragSens = dragSens;
        }
        void OnReset()
        {
            draftParams = new ExtendParameters
            {
                Measurement = ExtendMeasurementMode.Distance,
                ChainSelect = chainSelect,
                InterContinuityCheck = false,
                ActiveHandle = ExtendActiveHandle.Middle
            };
            dialog.SyncState(draftParams, prefShowHull, prefDragSens, 10.0, 10.0, 10.0, false, false);
            dialog.SetPreSelectionPrompt("Select natural untrimmed surface edge to extend");
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.ChainSelectToggled -= OnChainSelectToggled;
            dialog.DisplayOptionsChanged -= OnDisplayOptionsChanged;
            dialog.ResetRequested -= OnReset;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.ChainSelectToggled += OnChainSelectToggled;
        dialog.DisplayOptionsChanged += OnDisplayOptionsChanged;
        dialog.ResetRequested += OnReset;
        dialog.CancelRequested += OnCancel;

        try
        {
            if (!TryPickExtendEdges(doc, ref chainSelect, dialog, () => host.CancelledByDialog, out BoundarySegmentRef seed, out List<BoundarySegmentRef> selectedSegments)
                || host.CancelledByDialog)
            {
                return Result.Cancel;
            }

            var solveService = new ExtendSolveService();
            try
            {
                if (!solveService.Initialize(doc, seed, selectedSegments, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformExtend: {initErr}");
                    solveService.Dispose();
                    return Result.Failure;
                }

                var initialParams = draftParams with { ChainSelect = chainSelect };
                DetachHandlers();
                host.MarkHandedOff();
                ExtendEditSession.Start(doc, solveService, initialParams, prefShowHull, prefDragSens, existingDialog: dialog);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformExtend: {ex.Message}");
                solveService.Dispose();
                return Result.Failure;
            }
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool TryPickExtendEdges(
        RhinoDoc doc,
        ref bool chainSelect,
        FreeformExtendDialog dialog,
        Func<bool> isCancelled,
        out BoundarySegmentRef seed,
        out List<BoundarySegmentRef> segments)
    {
        seed = default;
        segments = new List<BoundarySegmentRef>();
        double gapTol = System.Math.Max(doc.ModelAbsoluteTolerance * 20.0, 0.05);

        using var previewConduit = new ExtendPickPreviewConduit { Enabled = true };

        try
        {
            while (true)
            {
                if (isCancelled())
                    return false;

                using var go = new GetObject();
                go.SetCommandPrompt(chainSelect
                    ? "Select natural untrimmed surface edge to chain-extend"
                    : "Select natural untrimmed surface edge to extend");
                go.GeometryFilter = ObjectType.EdgeFilter;
                go.SubObjectSelect = true;
                go.EnablePreSelect(false, true);
                go.DeselectAllBeforePostSelect = true;
                go.AcceptCustomMessage(true);

                var optChain = new OptionToggle(chainSelect, "No", "Yes");
                go.AddOptionToggle("ChainSelect", ref optChain);

                GetResult res = go.Get();
                if (isCancelled())
                    return false;
                if (res == GetResult.CustomMessage)
                    continue;
                if (res == GetResult.Option)
                {
                    chainSelect = optChain.CurrentValue;
                    dialog.SetChainSelectSilent(chainSelect);
                    continue;
                }

                if (res != GetResult.Object || go.ObjectCount == 0)
                    return false;

                chainSelect = optChain.CurrentValue;
                dialog.SetChainSelectSilent(chainSelect);
                using ObjRef pickedRef = go.Object(0);
                doc.Objects.UnselectAll();

                if (!ExtendGeometryBridge.TryResolveTargetEdge(doc, pickedRef, out var resolvedInfo, out string err) ||
                    resolvedInfo is null)
                {
                    RhinoApp.WriteLine($"FreeformExtend: {err}");
                    continue;
                }

                seed = resolvedInfo.ToSegmentRef();
                resolvedInfo.Dispose();

                // Single-click immediate launch when ChainSelect=No.
                if (!chainSelect)
                {
                    segments = [seed];
                    return true;
                }

                // ChainSelect=Yes: auto-chain G1 tangent-continuous natural untrimmed edges and highlight in bright green.
                var currentChain = ExtendGeometryBridge.ResolveChainedTargetSegments(doc, seed, gapTol, angleToleranceDeg: 18.0);
                previewConduit.SetHighlightedSegments(doc, currentChain);
                doc.Views.Redraw();
                RhinoApp.WriteLine(
                    $"FreeformExtend: Auto-chained {currentChain.Count} natural surface edge(s). Press Enter to accept, or click an adjacent/end edge to refine.");

                bool restartSeed = false;
                while (true)
                {
                    if (isCancelled())
                        return false;

                    using var goConfirm = new GetObject();
                    goConfirm.SetCommandPrompt($"Press Enter to extend chain ({currentChain.Count} edge(s)), or click adjacent/end edge to add/remove");
                    goConfirm.GeometryFilter = ObjectType.EdgeFilter;
                    goConfirm.SubObjectSelect = true;
                    goConfirm.EnablePreSelect(false, true);
                    goConfirm.DeselectAllBeforePostSelect = true;
                    goConfirm.AcceptNothing(true);
                    goConfirm.AcceptCustomMessage(true);

                    var optConfirmChain = new OptionToggle(chainSelect, "No", "Yes");
                    goConfirm.AddOptionToggle("ChainSelect", ref optConfirmChain);
                    int optClearIdx = goConfirm.AddOption("Clear");

                    GetResult cRes = goConfirm.Get();
                    if (isCancelled() || cRes == GetResult.Cancel)
                        return false;

                    if (cRes == GetResult.CustomMessage)
                    {
                        if (!chainSelect)
                        {
                            segments = [seed];
                            return true;
                        }
                        continue;
                    }

                    if (cRes == GetResult.Nothing)
                    {
                        segments = currentChain;
                        return segments.Count > 0;
                    }

                    if (cRes == GetResult.Option)
                    {
                        if (goConfirm.OptionIndex() == optClearIdx)
                        {
                            previewConduit.Clear();
                            doc.Views.Redraw();
                            restartSeed = true;
                            break;
                        }

                        chainSelect = optConfirmChain.CurrentValue;
                        dialog.SetChainSelectSilent(chainSelect);
                        if (!chainSelect)
                        {
                            // Collapse to seed and immediately enter interactive session.
                            segments = [seed];
                            return true;
                        }
                        continue;
                    }

                    if (cRes != GetResult.Object || goConfirm.ObjectCount == 0)
                        return false;

                    using ObjRef extraRef = goConfirm.Object(0);
                    doc.Objects.UnselectAll();

                    if (!ExtendGeometryBridge.TryResolveTargetEdge(doc, extraRef, out var extraInfo, out string extraErr) ||
                        extraInfo is null)
                    {
                        RhinoApp.WriteLine($"FreeformExtend: {extraErr}");
                        continue;
                    }

                    var extraSeg = extraInfo.ToSegmentRef();
                    extraInfo.Dispose();

                    int existingIdx = currentChain.FindIndex(s => s.ObjectId == extraSeg.ObjectId);
                    if (existingIdx >= 0)
                    {
                        if (currentChain.Count == 1)
                        {
                            previewConduit.Clear();
                            doc.Views.Redraw();
                            restartSeed = true;
                            break;
                        }

                        currentChain.RemoveAt(existingIdx);
                        if (extraSeg.ObjectId == seed.ObjectId && currentChain.Count > 0)
                            seed = currentChain[0];

                        previewConduit.SetHighlightedSegments(doc, currentChain);
                        doc.Views.Redraw();
                        RhinoApp.WriteLine($"FreeformExtend: Chain updated to {currentChain.Count} edge(s).");
                        continue;
                    }

                    var extraChain = ExtendGeometryBridge.ResolveChainedTargetSegments(doc, extraSeg, gapTol, angleToleranceDeg: 18.0);
                    var seenObjs = new HashSet<Guid>();
                    foreach (var s in currentChain)
                        seenObjs.Add(s.ObjectId);

                    int addedCount = 0;
                    foreach (var s in extraChain)
                    {
                        if (seenObjs.Add(s.ObjectId))
                        {
                            currentChain.Add(s);
                            addedCount++;
                        }
                    }

                    if (addedCount > 0)
                    {
                        previewConduit.SetHighlightedSegments(doc, currentChain);
                        doc.Views.Redraw();
                        RhinoApp.WriteLine($"FreeformExtend: Chain updated to {currentChain.Count} edge(s).");
                    }
                }

                if (restartSeed)
                    continue;
            }
        }
        finally
        {
            previewConduit.Enabled = false;
            doc.Objects.UnselectAll();
            doc.Views.Redraw();
        }
    }

    /// <summary>
    /// Temporary pick-stage conduit highlighting chained natural surface edges in bright green.
    /// </summary>
    private sealed class ExtendPickPreviewConduit : DisplayConduit, IDisposable
    {
        private readonly List<Curve> _curves = new();

        public void SetHighlightedSegments(RhinoDoc doc, IReadOnlyList<BoundarySegmentRef> segments)
        {
            Clear();
            foreach (var seg in segments)
            {
                Curve? crv = BoundaryChainSampler.ExtractCurveFromSegment(doc, seg);
                if (crv is not null)
                    _curves.Add(crv);
            }
        }

        public void Clear()
        {
            for (int i = 0; i < _curves.Count; i++)
                _curves[i].Dispose();
            _curves.Clear();
        }

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            base.CalculateBoundingBox(e);
            for (int i = 0; i < _curves.Count; i++)
                e.IncludeBoundingBox(_curves[i].GetBoundingBox(false));
        }

        protected override void DrawOverlay(DrawEventArgs e)
        {
            for (int i = 0; i < _curves.Count; i++)
            {
                var crv = _curves[i];
                e.Display.DrawCurve(crv, ExtendDisplayConduit.SelectedEdgeGreen, 4);
                e.Display.DrawPoint(crv.PointAtStart, PointStyle.RoundSimple, 4, ExtendDisplayConduit.SelectedEdgeGreen);
                e.Display.DrawPoint(crv.PointAtEnd, PointStyle.RoundSimple, 4, ExtendDisplayConduit.SelectedEdgeGreen);
            }
        }

        public void Dispose()
        {
            Enabled = false;
            Clear();
        }
    }
}
