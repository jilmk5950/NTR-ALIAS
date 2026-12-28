using System;
using FreeformBlend.Core.Stretch;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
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
/// Autodesk Alias 2026-style Curve Edit > Stretch command for Rhino 9.
/// Accepts a single standalone open curve, provides interactive control handles (+ / - up to Degree + 1),
/// purple slide triangles, per-handle persistent Tangent Manipulators (Arrow Head, Scale Square,
/// X/Y/Z Dotted Rotation Arcs, X/Y/Z Axis Orientation Lines), Locked/Floating parameter modes,
/// Rhino OSnap + Alias Ctrl+Alt curve snapping, Keep Originals, green Proxy Display, Curvature Comb,
/// and atomic Rhino Undo commit.
/// </summary>
public sealed class FreeformCurveStretchCommand : Command
{
    public static FreeformCurveStretchCommand? Instance { get; private set; }

    public FreeformCurveStretchCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformCurveStretch";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        // Cancel any open modeless session before picking so temporary live preview objects are never pickable.
        ActiveSessionManager.CancelActiveSession();

        CurveStretchPreferences prefs =
            FreeformBlendPlugin.Instance?.ReadCurveStretchPreferences()
            ?? CurveStretchPreferences.Default;

        if (TryCollectPreSelectedOpenCurve(doc, out ObjRef? preSelectedRef) && preSelectedRef is not null)
        {
            var preSolve = new CurveStretchSolveService();
            try
            {
                if (!preSolve.Initialize(doc, preSelectedRef, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformCurveStretch: {initErr}");
                    preSolve.Dispose();
                    return Result.Failure;
                }

                CurveStretchEditSession.Start(doc, preSolve, prefs);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformCurveStretch: {ex.Message}");
                preSolve.Dispose();
                return Result.Failure;
            }
            finally
            {
                preSelectedRef.Dispose();
            }
        }

        var placeholderState = new CurveStretchState
        {
            ParameterMode = prefs.ParameterMode
        };
        var dialog = new FreeformCurveStretchDialog(placeholderState, prefs, maxHandles: 2);
        dialog.SetPreSelectionMode(true, "Select an open curve to stretch");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamModeChanged(CurveStretchParameterMode m) => prefs = prefs with { ParameterMode = m };
        void OnDisplayOptionsChanged(CurveStretchPreferences p) => prefs = p;
        void OnReset()
        {
            prefs = CurveStretchPreferences.Default;
            placeholderState = new CurveStretchState { ParameterMode = prefs.ParameterMode };
            dialog.SyncState(placeholderState, prefs, maxHandles: 2, output: null, canUndo: false, canRedo: false);
            dialog.SetPreSelectionPrompt("Select an open curve to stretch");
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParameterModeChanged -= OnParamModeChanged;
            dialog.DisplayOptionsChanged -= OnDisplayOptionsChanged;
            dialog.ResetRequested -= OnReset;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParameterModeChanged += OnParamModeChanged;
        dialog.DisplayOptionsChanged += OnDisplayOptionsChanged;
        dialog.ResetRequested += OnReset;
        dialog.CancelRequested += OnCancel;

        try
        {
            if (!TryPickOpenCurve(doc, out ObjRef? pickedRef) || pickedRef is null || host.CancelledByDialog)
                return Result.Cancel;

            var solveService = new CurveStretchSolveService();
            try
            {
                if (!solveService.Initialize(doc, pickedRef, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformCurveStretch: {initErr}");
                    solveService.Dispose();
                    return Result.Failure;
                }

                DetachHandlers();
                host.MarkHandedOff();
                CurveStretchEditSession.Start(doc, solveService, prefs, existingDialog: dialog);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformCurveStretch: {ex.Message}");
                solveService.Dispose();
                return Result.Failure;
            }
            finally
            {
                pickedRef.Dispose();
            }
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool TryCollectPreSelectedOpenCurve(RhinoDoc doc, out ObjRef? pickedRef)
    {
        pickedRef = null;
        foreach (var rhObj in doc.Objects.GetSelectedObjects(includeLights: false, includeGrips: false))
        {
            if (rhObj?.Geometry is Curve crv && crv.IsValid && !crv.IsClosed && !crv.IsPeriodic && rhObj.Id != Guid.Empty)
            {
                pickedRef = new ObjRef(doc, rhObj.Id);
                doc.Objects.UnselectAll();
                doc.Views.Redraw();
                return true;
            }
        }
        return false;
    }

    private static bool TryPickOpenCurve(RhinoDoc doc, out ObjRef? pickedRef)
    {
        pickedRef = null;

        using var go = new GetObject();
        go.SetCommandPrompt("Select open curve to stretch");
        go.GeometryFilter = ObjectType.Curve;
        go.SubObjectSelect = false;
        go.GroupSelect = false;
        go.EnablePreSelect(true, true);
        go.DeselectAllBeforePostSelect = true;
        go.SetCustomGeometryFilter((rhObj, geometry, componentIndex) =>
        {
            if (rhObj is null || geometry is not Curve crv)
                return false;
            if (componentIndex.ComponentIndexType != ComponentIndexType.InvalidType)
                return false;
            return crv.IsValid && !crv.IsClosed && !crv.IsPeriodic;
        });

        GetResult res = go.Get();
        if (res != GetResult.Object || go.ObjectCount == 0)
            return false;

        pickedRef = go.Object(0);
        doc.Objects.UnselectAll();
        doc.Views.Redraw();
        return pickedRef is not null && pickedRef.ObjectId != Guid.Empty;
    }
}
