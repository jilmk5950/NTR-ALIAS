using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.SymmetricModeling;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Alias 2026-style <c>Object Edit &gt; Symmetric Modeling</c> command enhanced with Rhino-native
/// custom symmetry plane definitions (World XZ/YZ/XY, CPlane, 2-Point Axis, 3-Point Plane, Picked Plane),
/// multi-object selection, pre-selected CV grip Master Side detection, and live bidirectional CV mirroring.
/// </summary>
public sealed class FreeformSymmetricModelingCommand : Command
{
    public static FreeformSymmetricModelingCommand? Instance { get; private set; }

    public FreeformSymmetricModelingCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformSymmetricModeling";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        var selectedIds = new List<Guid>();
        var seen = new HashSet<Guid>();
        SymmetryMasterSide? detectedGripMasterSide = null;

        // 1. Check pre-selected CV grips first (Alias behavior: pre-picked CV designates Master Side).
        var def = new SymmetricModelingDefinition();
        FreeformBlendPlugin.Instance?.ApplySymmetricModelingUserPreferences(def);
        SymmetryPlaneSpec defaultPlane = SymmetricModelingSolveService.ResolvePlane(doc, def.Parameters, Guid.Empty, 0);

        foreach (var obj in doc.Objects.GetSelectedObjects(includeLights: false, includeGrips: true))
        {
            if (obj is GripObject grip && grip.OwnerId != Guid.Empty)
            {
                var owner = doc.Objects.FindId(grip.OwnerId);
                if (owner is not null && seen.Add(owner.Id))
                {
                    selectedIds.Add(owner.Id);
                    if (detectedGripMasterSide is null &&
                        SymmetricModelingSolveService.TryDetectMasterSideFromSelectedGrips(doc, owner, defaultPlane, out var side))
                    {
                        detectedGripMasterSide = side;
                    }
                }
            }
            else if (obj is not null && (obj.Geometry is global::Rhino.Geometry.Curve or global::Rhino.Geometry.Brep or global::Rhino.Geometry.Surface))
            {
                if (seen.Add(obj.Id))
                    selectedIds.Add(obj.Id);
            }
        }

        // 2. If nothing usable was pre-selected, open the panel immediately while prompting for objects.
        if (selectedIds.Count == 0)
        {
            var dialog = new FreeformSymmetricModelingDialog(def, hasAnySurface: true, isEditMode: false);
            dialog.SetPreSelectionMode(true, "Select open curve(s) or single-face surface(s), Enter to continue");

            using var host = new PreSelectionHost(doc, dialog);

            void OnOptionsChanged(SymmetricModelingParameters p, bool createHistory, bool showPlane, bool showHull, bool showGhost)
            {
                def.Parameters = p;
                def.CreateHistory = createHistory;
                def.ShowSymmetryPlane = showPlane;
                def.ShowControlHull = showHull;
                def.ShowOriginalGhost = showGhost;
            }
            void OnFlipMasterSide()
            {
                var nextSide = def.Parameters.MasterSide == SymmetryMasterSide.Start
                    ? SymmetryMasterSide.End
                    : SymmetryMasterSide.Start;
                def.Parameters = def.Parameters with { MasterSide = nextSide };
                dialog.SyncFromState(def, null, canUndo: false, canRedo: false);
                dialog.SetPreSelectionPrompt("Select open curve(s) or single-face surface(s), Enter to continue");
            }
            void OnReset()
            {
                def = new SymmetricModelingDefinition();
                dialog.SyncFromState(def, null, canUndo: false, canRedo: false);
                dialog.SetPreSelectionPrompt("Select open curve(s) or single-face surface(s), Enter to continue");
            }
            void OnCancel() => host.RequestCancel();

            void DetachHandlers()
            {
                dialog.OptionsChanged -= OnOptionsChanged;
                dialog.FlipMasterSideRequested -= OnFlipMasterSide;
                dialog.ResetRequested -= OnReset;
                dialog.RevertRequested -= OnCancel;
            }

            dialog.OptionsChanged += OnOptionsChanged;
            dialog.FlipMasterSideRequested += OnFlipMasterSide;
            dialog.ResetRequested += OnReset;
            dialog.RevertRequested += OnCancel;

            try
            {
                using var go = new GetObject();
                go.SetCommandPrompt("Select open curves or single-face surfaces for Symmetric Modeling");
                go.GeometryFilter = ObjectType.Curve | ObjectType.Surface | ObjectType.Brep;
                go.SubObjectSelect = false;
                go.EnablePreSelect(false, true);
                go.DeselectAllBeforePostSelect = true;

                GetResult res = go.GetMultiple(1, 0);
                if (host.CancelledByDialog || res != GetResult.Object || go.ObjectCount == 0)
                    return Result.Cancel;

                for (int i = 0; i < go.ObjectCount; i++)
                {
                    using ObjRef objRef = go.Object(i);
                    if (objRef.ObjectId != Guid.Empty && seen.Add(objRef.ObjectId))
                        selectedIds.Add(objRef.ObjectId);
                }

                doc.Objects.UnselectAll();

                var solveServicePicked = new SymmetricModelingSolveService();
                try
                {
                    if (!solveServicePicked.InitializeTargets(doc, selectedIds, out string err))
                    {
                        RhinoApp.WriteLine($"FreeformSymmetricModeling: {err}");
                        solveServicePicked.Dispose();
                        return Result.Failure;
                    }

                    doc.Views.Redraw();
                    DetachHandlers();
                    host.MarkHandedOff();
                    SymmetricModelingSession.Start(doc, def, solveServicePicked, isEditMode: false, existingDialog: dialog);
                    return Result.Success;
                }
                catch (Exception ex)
                {
                    RhinoApp.WriteLine($"FreeformSymmetricModeling: {ex.Message}");
                    solveServicePicked.Dispose();
                    return Result.Failure;
                }
            }
            finally
            {
                DetachHandlers();
            }
        }

        doc.Objects.UnselectAll();

        var solveService = new SymmetricModelingSolveService();
        try
        {
            if (!solveService.InitializeTargets(doc, selectedIds, out string err))
            {
                RhinoApp.WriteLine($"FreeformSymmetricModeling: {err}");
                solveService.Dispose();
                return Result.Failure;
            }

            if (detectedGripMasterSide.HasValue)
                def.Parameters = def.Parameters with { MasterSide = detectedGripMasterSide.Value };

            doc.Views.Redraw();
            SymmetricModelingSession.Start(doc, def, solveService, isEditMode: false);
            return Result.Success;
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"FreeformSymmetricModeling: {ex.Message}");
            solveService.Dispose();
            return Result.Failure;
        }
    }
}
