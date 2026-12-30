using System;
using System.Collections.Generic;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Models;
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
/// Creates an Alias 2026.1-style Accelerated Surface (<c>FreeformAcceleratedSurface</c>) from a
/// surface edge or Curve-on-Surface (COS) chain using panel-first pre-selection.
/// </summary>
public sealed class FreeformAcceleratedSurfaceCommand : Command
{
    public static FreeformAcceleratedSurfaceCommand? Instance { get; private set; }

    private bool _chainEdges = true;
    private bool _autoCos = true;

    public FreeformAcceleratedSurfaceCommand()
    {
        Instance = this;
        AcceleratedSurfaceHistoryHandler.AcceleratedSurfaceCommandInstance = this;
    }

    public override string EnglishName => "FreeformAcceleratedSurface";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        AcceleratedSurfaceHistoryHandler.TryReplayHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        var def = new AcceleratedSurfaceDefinition
        {
            GroupFeatureId = Guid.NewGuid(),
            Parameters = new AcceleratedSurfaceParameters(),
            TrimType = AcceleratedTrimType.Off
        };
        FreeformBlendPlugin.Instance?.ApplyAcceleratedSurfaceUserPreferences(def, canFlipLengthSide: true);

        var dialog = new FreeformAcceleratedSurfaceDialog(def, canFlipLengthSide: true, isEditMode: false);
        dialog.SetPreSelectionMode(true, "Select surface edge(s) or curve-on-surface for Accelerated Surface");

        using var host = new PreSelectionHost(doc, dialog);

        bool userChangedOutputType = false;

        void OnParamsChanged(AcceleratedSurfaceDefinition updated)
        {
            if (updated.Parameters.OutputType != def.Parameters.OutputType)
                userChangedOutputType = true;
            def = updated;
        }
        void OnSliderDragging(AcceleratedSurfaceDefinition updated) => def = updated;
        void OnReset()
        {
            def = new AcceleratedSurfaceDefinition
            {
                GroupFeatureId = Guid.NewGuid(),
                Parameters = new AcceleratedSurfaceParameters(),
                TrimType = AcceleratedTrimType.Off
            };
            dialog.SyncFromDefinition(def, canFlipLengthSide: true);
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
            List<BoundarySegmentRef> pickedSegments;
            bool forcePickSupport;

            using (var conduit = new MultiBoundaryPreviewConduit { Enabled = true })
            {
                try
                {
                    if (!BoundaryPickerHelper.TryPickBoundaryChain(
                            doc,
                            EnglishName,
                            "Accelerated Surface Input",
                            ref _chainEdges,
                            ref _autoCos,
                            conduit,
                            forbiddenKeys: null,
                            out pickedSegments,
                            out forcePickSupport)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }

                    pickedSegments = CosSupportResolver.ResolveCosSupportsInteractive(
                        doc,
                        pickedSegments,
                        "Accelerated Surface Input",
                        _autoCos,
                        forcePickSupport,
                        out int cosCount);

                    if (host.CancelledByDialog)
                        return Result.Cancel;

                    if (cosCount > 0)
                        RhinoApp.WriteLine($"FreeformAcceleratedSurface: Detected {cosCount} Curve-on-Surface (COS) segment(s).");
                }
                finally
                {
                    conduit.Enabled = false;
                    doc.Objects.UnselectAll();
                    doc.Views.Redraw();
                }
            }

            if (pickedSegments.Count == 0)
                return Result.Cancel;

            // Reject supportless free curves with a clear error message.
            foreach (var seg in pickedSegments)
            {
                if (!seg.HasSupportSurface)
                {
                    RhinoApp.WriteLine("FreeformAcceleratedSurface: Selected curve has no supporting surface. Select a surface edge or Curve-on-Surface (COS).");
                    return Result.Failure;
                }
            }

            var definition = dialog.GetCurrentDefinitionSnapshot();
            definition.GroupFeatureId = Guid.NewGuid();
            definition.InputSegments = pickedSegments;

            if (!userChangedOutputType && pickedSegments.Count > 1)
            {
                definition.Parameters = definition.Parameters with
                {
                    OutputType = BlendOutputType.MultipleSurfaces
                };
            }

            DetachHandlers();
            host.MarkHandedOff();
            AcceleratedSurfaceEditSession.Start(
                doc,
                definition,
                existingMemberIds: null,
                canFlipLengthSide: true,
                existingDialog: dialog);
            return Result.Success;
        }
        finally
        {
            DetachHandlers();
        }
    }
}
