using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Math;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Creates an Alias 2026-style Multi-Surface Draft (FreeformDraft) from one or more picked
/// surface edges, free curves, or Curves-on-Surface (COS), supporting G1 chains, G0 sharp-corner
/// chains, and closed loops.
/// </summary>
public sealed class FreeformDraftCommand : Command
{
    public static FreeformDraftCommand? Instance { get; private set; }

    private bool _chainEdges = true;
    private bool _allowG0Corners = true;
    private bool _autoCos = true;
    private bool _multiChain = false;

    public FreeformDraftCommand()
    {
        Instance = this;
        DraftHistoryHandler.DraftCommandInstance = this;
    }

    public override string EnglishName => "FreeformDraft";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        DraftHistoryHandler.TryReplayDraftHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        var draftDef = new DraftDefinition
        {
            GroupFeatureId = Guid.NewGuid(),
            Parameters = new DraftParameters
            {
                Type = DraftType.Draft
            }
        };
        FreeformBlendPlugin.Instance?.ApplyDraftUserPreferences(draftDef, allHaveSupportSurface: true);
        if (draftDef.Parameters.PullVector.Mode == AlignVectorMode.View &&
            AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 viewDir))
        {
            draftDef.Parameters = draftDef.Parameters with
            {
                PullVector = draftDef.Parameters.PullVector with { SavedViewDirection = viewDir }
            };
        }

        var dialog = new FreeformDraftDialog(draftDef, allHaveSupportSurface: true, isEditMode: false);
        dialog.SetPreSelectionMode(true, "Select edge(s) or curve(s) for Multi-Surface Draft");

        using var host = new PreSelectionHost(doc, dialog);

        bool userChangedOutputType = false;

        void OnParamsChanged(DraftDefinition updated)
        {
            if (updated.Parameters.OutputType != draftDef.Parameters.OutputType)
                userChangedOutputType = true;
            draftDef = updated;
        }
        void OnSliderDragging(DraftDefinition updated) => draftDef = updated;
        void OnRefreshView()
        {
            if (AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 v))
            {
                draftDef.Parameters = draftDef.Parameters with
                {
                    PullVector = draftDef.Parameters.PullVector with { SavedViewDirection = v }
                };
                dialog.SyncFromDefinition(draftDef, allHaveSupportSurface: true, resolvedPullVector: new Vector3d(v.X, v.Y, v.Z));
            }
        }
        void OnReset()
        {
            draftDef = new DraftDefinition { GroupFeatureId = Guid.NewGuid() };
            dialog.SyncFromDefinition(draftDef, allHaveSupportSurface: true);
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.SliderDragging -= OnSliderDragging;
            dialog.RefreshViewRequested -= OnRefreshView;
            dialog.ResetRequested -= OnReset;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.SliderDragging += OnSliderDragging;
        dialog.RefreshViewRequested += OnRefreshView;
        dialog.ResetRequested += OnReset;
        dialog.CancelRequested += OnCancel;

        try
        {
            List<BoundarySegmentRef> pickedSegments;
            bool forcePickSupport;

            using (var conduit = new MultiBoundaryPreviewConduit { Enabled = true })
            {
                try
                {
                    if (!TryPickDraftInput(doc, conduit, out pickedSegments, out forcePickSupport)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }

                    pickedSegments = CosSupportResolver.ResolveCosSupportsInteractive(
                        doc,
                        pickedSegments,
                        "Draft Input",
                        _autoCos,
                        forcePickSupport,
                        out int cosCount);

                    if (host.CancelledByDialog)
                        return Result.Cancel;

                    if (cosCount > 0)
                        RhinoApp.WriteLine($"FreeformDraft: Detected {cosCount} Curve-on-Surface (COS) segment(s).");
                }
                finally
                {
                    conduit.Enabled = false;
                    doc.Objects.UnselectAll();
                    doc.Views.Redraw();
                }
            }

            if (!DraftChainResolver.TryResolve(doc, pickedSegments, out var resolved, out string? error) || resolved is null)
            {
                RhinoApp.WriteLine($"FreeformDraft: {error ?? "Unable to resolve input curve chain."}");
                return Result.Failure;
            }

            var definition = dialog.GetCurrentDefinitionSnapshot();
            definition.GroupFeatureId = Guid.NewGuid();
            definition.InputSegments = pickedSegments;
            definition.IsClosedLoop = resolved.IsClosedLoop;
            if (!resolved.AllHaveSupportSurface && definition.Parameters.Type == DraftType.Normal)
                definition.Parameters = definition.Parameters with { Type = DraftType.Draft };
            if (resolved.HasDisjointChains && definition.Parameters.VariableDraft)
                definition.Parameters = definition.Parameters with { VariableDraft = false };
            if ((resolved.HasDisjointChains || resolved.IsClosedLoop) && definition.Parameters.ModifyRange)
                definition.Parameters = definition.Parameters with { ModifyRange = false };

            // Default multi-segment chains and compound PolyCurves/PolylineCurves to Multiple Surfaces
            // unless the user explicitly changed Surface Type during pre-selection, avoiding single-surface distortion.
            bool isMultiSegment = resolved.IsMultiSegmentInput;
            if (!userChangedOutputType && isMultiSegment)
            {
                definition.Parameters = definition.Parameters with
                {
                    OutputType = FreeformBlend.Core.Models.BlendOutputType.MultipleSurfaces
                };
            }

            dialog.SyncFromDefinition(definition, allHaveSupportSurface: resolved.AllHaveSupportSurface, chainCount: resolved.ChainCount, isClosedLoop: resolved.IsClosedLoop);

            DetachHandlers();
            host.MarkHandedOff();
            DraftEditSession.Start(
                doc,
                definition,
                existingMemberIds: null,
                allHaveSupportSurface: resolved.AllHaveSupportSurface,
                existingDialog: dialog,
                isMultiSegmentInput: isMultiSegment,
                chainCount: resolved.ChainCount);
            return Result.Success;
        }
        finally
        {
            DetachHandlers();
        }
    }

    private bool TryPickDraftInput(
        RhinoDoc doc,
        MultiBoundaryPreviewConduit conduit,
        out List<BoundarySegmentRef> segments,
        out bool forcePickSupport)
    {
        segments = new List<BoundarySegmentRef>();
        forcePickSupport = false;
        var seenKeys = new HashSet<(Guid, int)>();
        double gapTol = System.Math.Max(doc.ModelAbsoluteTolerance * 20.0, 0.05);

        while (true)
        {
            using var go = new GetObject();
            go.SetCommandPrompt(segments.Count == 0
                ? (_multiChain
                    ? "Select edges or curves for Multi-Surface Draft (MultiChain — Enter when done)"
                    : "Select edges or curves for Multi-Surface Draft")
                : $"Select more edges or curves ({segments.Count} selected — Enter to continue)");
            go.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            go.AcceptNothing(segments.Count > 0);

            var chainOpt = new OptionToggle(_chainEdges, "No", "Yes");
            var g0Opt = new OptionToggle(_allowG0Corners, "No", "Yes");
            var cosOpt = new OptionToggle(_autoCos, "No", "Yes");
            var multiOpt = new OptionToggle(_multiChain, "No", "Yes");
            int chainIdx = go.AddOptionToggle("ChainEdges", ref chainOpt);
            int g0Idx = go.AddOptionToggle("AllowG0Corners", ref g0Opt);
            int cosIdx = go.AddOptionToggle("AutoCOS", ref cosOpt);
            int multiIdx = go.AddOptionToggle("MultiChain", ref multiOpt);
            int pickSupIdx = go.AddOption("PickSupport");
            int clearIdx = segments.Count > 0 ? go.AddOption("Clear") : -1;

            go.SetCustomGeometryFilter((rhObj, geom, ci) =>
            {
                if (!TryBuildSegmentRef(rhObj, geom, ci, out var seg))
                    return false;
                return !seenKeys.Contains((seg.ObjectId, seg.EdgeIndex));
            });

            GetResult res = (!_multiChain && _chainEdges && segments.Count == 0)
                ? go.Get()
                : go.GetMultiple(1, 0);
            if (res == GetResult.Option)
            {
                int idx = go.OptionIndex();
                if (idx == chainIdx) _chainEdges = chainOpt.CurrentValue;
                else if (idx == g0Idx) _allowG0Corners = g0Opt.CurrentValue;
                else if (idx == cosIdx) _autoCos = cosOpt.CurrentValue;
                else if (idx == multiIdx) _multiChain = multiOpt.CurrentValue;
                else if (idx == pickSupIdx)
                {
                    forcePickSupport = true;
                    RhinoApp.WriteLine("FreeformDraft: Will prompt to pick support surface after curve selection.");
                }
                else if (clearIdx >= 0 && idx == clearIdx)
                {
                    segments.Clear();
                    seenKeys.Clear();
                    conduit.SetActiveChain(doc, segments);
                    doc.Views.Redraw();
                }
                continue;
            }

            if (res == GetResult.Nothing)
                return segments.Count > 0;

            if (res != GetResult.Object)
                return false;

            int beforeCount = segments.Count;
            for (int i = 0; i < go.ObjectCount; i++)
            {
                var objRef = go.Object(i);
                var rhObj = objRef.Object();
                if (rhObj is null)
                    continue;

                if (!TryBuildSegmentRef(rhObj, objRef.Geometry(), objRef.GeometryComponentIndex, out var seed))
                    continue;

                if (_chainEdges)
                {
                    double angleTol = _allowG0Corners ? 180.0 : 18.0;
                    var chained = BoundaryChainSampler.AutoChainTangentEdges(doc, seed, gapTol, angleToleranceDeg: angleTol);
                    foreach (var s in chained)
                    {
                        if (seenKeys.Add((s.ObjectId, s.EdgeIndex)))
                            segments.Add(s);
                    }
                }
                else if (seenKeys.Add((seed.ObjectId, seed.EdgeIndex)))
                {
                    segments.Add(seed);
                }
            }

            conduit.SetActiveChain(doc, segments);
            doc.Objects.UnselectAll();
            doc.Views.Redraw();

            // In MultiChain mode, always stay in the pick loop until Enter / Right-Click so disjoint chains can be accumulated.
            if (_multiChain)
            {
                if (beforeCount == 0 && segments.Count > 0)
                {
                    RhinoApp.WriteLine(
                        $"FreeformDraft: MultiChain active ({segments.Count} segment(s) selected). Pick more chains, press Enter to accept, or use Clear.");
                }
                continue;
            }

            // When ChainEdges auto-chained 2+ segments, stay in the pick loop with yellow highlight visible
            // so the user can inspect the chained selection and press Enter / Right-Click to confirm (or add/Clear).
            if (_chainEdges && beforeCount == 0 && segments.Count > 1)
            {
                RhinoApp.WriteLine(
                    $"FreeformDraft: Auto-chained {segments.Count} segment(s). Press Enter to accept, pick more to add, or use Clear.");
                continue;
            }

            if (segments.Count > 0)
                return true;
        }
    }

    private static bool TryBuildSegmentRef(
        RhinoObject? rhObj,
        GeometryBase? geom,
        ComponentIndex ci,
        out BoundarySegmentRef seg)
    {
        seg = default;
        if (rhObj is null || rhObj.Id == Guid.Empty)
            return false;

        if (geom is BrepEdge edge && edge.EdgeIndex >= 0)
        {
            int faceIdx = edge.AdjacentFaces().Length > 0 ? edge.AdjacentFaces()[0] : -1;
            seg = new BoundarySegmentRef(rhObj.Id, edge.EdgeIndex, faceIdx);
            return true;
        }

        if (ci.ComponentIndexType == ComponentIndexType.BrepEdge && ci.Index >= 0 && rhObj.Geometry is Brep brep)
        {
            if (ci.Index < brep.Edges.Count)
            {
                var e = brep.Edges[ci.Index];
                int faceIdx = e.AdjacentFaces().Length > 0 ? e.AdjacentFaces()[0] : -1;
                seg = new BoundarySegmentRef(rhObj.Id, ci.Index, faceIdx);
                return true;
            }
        }

        if (geom is Curve)
        {
            seg = new BoundarySegmentRef(rhObj.Id, -1, -1);
            return true;
        }

        return false;
    }
}
