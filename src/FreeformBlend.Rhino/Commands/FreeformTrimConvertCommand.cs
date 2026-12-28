using System;
using System.Collections.Generic;
using FreeformBlend.Core.TrimConvert;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Standalone Alias 2026-style Surface Edit > Trim Convert command for Rhino 9.
/// Converts 4-sided trimmed surfaces (standalone single-face or polysurface sub-faces) into
/// clean untrimmed strictly non-rational B-Spline surfaces with live preview and deviation badges.
/// </summary>
public sealed class FreeformTrimConvertCommand : Command
{
    public static FreeformTrimConvertCommand? Instance { get; private set; }

    public FreeformTrimConvertCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformTrimConvert";

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        TrimConvertParameters prefParams =
            FreeformBlendPlugin.Instance?.ReadTrimConvertPreferences()
            ?? TrimConvertParameters.Default;

        if (TryCollectPreSelectedFaces(doc, out List<ObjRef> preSelectedRefs))
        {
            var preSolve = new TrimConvertSolveService();
            try
            {
                if (!preSolve.Initialize(doc, preSelectedRefs, prefParams, out TrimConvertParameters initialParams, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformTrimConvert: {initErr}");
                    preSolve.Dispose();
                    return Result.Failure;
                }

                TrimConvertEditSession.Start(doc, preSolve, initialParams);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformTrimConvert: {ex.Message}");
                preSolve.Dispose();
                return Result.Failure;
            }
            finally
            {
                DisposeRefs(preSelectedRefs);
            }
        }

        var dialog = new FreeformTrimConvertDialog(prefParams);
        dialog.SetPreSelectionMode(true, "Select 4-sided trimmed surface to convert");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(TrimConvertParameters p) => prefParams = p;
        void OnReset()
        {
            prefParams = TrimConvertParameters.Default;
            dialog.SyncState(prefParams, 0, null, doc.ModelAbsoluteTolerance, canUndo: false, canRedo: false);
            dialog.SetPreSelectionPrompt("Select 4-sided trimmed surface to convert");
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.ResetRequested -= OnReset;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.ResetRequested += OnReset;
        dialog.CancelRequested += OnCancel;

        try
        {
            if (!TryPickTrimmedFaces(doc, dialog, () => host.CancelledByDialog, out List<ObjRef> pickedRefs)
                || host.CancelledByDialog)
            {
                return Result.Cancel;
            }

            dialog.FlushPendingEdits();

            var solveService = new TrimConvertSolveService();
            try
            {
                if (!solveService.Initialize(doc, pickedRefs, prefParams, out TrimConvertParameters initialParams, out string initErr))
                {
                    RhinoApp.WriteLine($"FreeformTrimConvert: {initErr}");
                    solveService.Dispose();
                    return Result.Failure;
                }

                DetachHandlers();
                host.MarkHandedOff();
                TrimConvertEditSession.Start(doc, solveService, initialParams, existingDialog: dialog);
                return Result.Success;
            }
            catch (Exception ex)
            {
                RhinoApp.WriteLine($"FreeformTrimConvert: {ex.Message}");
                solveService.Dispose();
                return Result.Failure;
            }
            finally
            {
                DisposeRefs(pickedRefs);
            }
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool TryCollectPreSelectedFaces(RhinoDoc doc, out List<ObjRef> pickedRefs)
    {
        pickedRefs = new List<ObjRef>();
        foreach (RhinoObject rhObj in doc.Objects.GetSelectedObjects(includeLights: false, includeGrips: false))
        {
            if (rhObj?.Geometry is null || rhObj.Id == Guid.Empty)
                continue;

            // Reject raw untrimmed surfaces; Trim Convert only accepts trimmed faces.
            if (rhObj.Geometry is global::Rhino.Geometry.Surface)
                continue;

            if (RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out var brep, out bool owns) && brep is not null)
            {
                bool isTrimmedSingleFace = brep.Faces.Count == 1 && !brep.Faces[0].IsSurface;
                if (owns)
                    brep.Dispose();
                if (isTrimmedSingleFace)
                    pickedRefs.Add(new ObjRef(doc, rhObj.Id));
            }
        }

        if (pickedRefs.Count == 0)
            return false;

        doc.Objects.UnselectAll();
        doc.Views.Redraw();
        return true;
    }

    private static bool TryPickTrimmedFaces(
        RhinoDoc doc,
        FreeformTrimConvertDialog dialog,
        Func<bool> isCancelled,
        out List<ObjRef> pickedRefs)
    {
        pickedRefs = new List<ObjRef>();
        bool multiple = false;

        while (true)
        {
            if (isCancelled())
                return false;

            using var go = new GetObject();
            go.SetCommandPrompt(multiple
                ? "Select 4-sided trimmed surfaces (Enter to continue)"
                : "Select 4-sided trimmed surface to convert");
            go.GeometryFilter = ObjectType.Surface | ObjectType.Brep | ObjectType.Extrusion;
            go.SubObjectSelect = true;
            go.GroupSelect = false;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            go.SetCustomGeometryFilter((rhObj, geometry, _) =>
            {
                if (rhObj is null)
                    return false;

                if (geometry is global::Rhino.Geometry.BrepFace bf)
                    return !bf.IsSurface;

                var docGeom = rhObj.Geometry ?? geometry;
                if (docGeom is null || docGeom is global::Rhino.Geometry.Surface)
                    return false;

                if (!RhinoEdgeSampler.TryResolveBrep(docGeom, out var brep, out bool owns) || brep is null)
                    return false;

                try
                {
                    if (brep.Faces.Count == 1)
                        return !brep.Faces[0].IsSurface;

                    for (int f = 0; f < brep.Faces.Count; f++)
                    {
                        if (!brep.Faces[f].IsSurface)
                            return true;
                    }
                    return false;
                }
                finally
                {
                    if (owns)
                        brep.Dispose();
                }
            });

            var optMultiple = new OptionToggle(multiple, "No", "Yes");
            go.AddOptionToggle("Multiple", ref optMultiple);

            GetResult res = multiple ? go.GetMultiple(1, 0) : go.Get();
            if (isCancelled())
                return false;

            if (res == GetResult.Option)
            {
                multiple = optMultiple.CurrentValue;
                dialog.SetPreSelectionPrompt(multiple
                    ? "Select 4-sided trimmed surfaces (Enter to continue)"
                    : "Select 4-sided trimmed surface to convert");
                continue;
            }

            if (res != GetResult.Object || go.ObjectCount == 0)
                return false;

            multiple = optMultiple.CurrentValue;

            var candidates = new List<ObjRef>(go.ObjectCount);
            var valid = new List<ObjRef>(go.ObjectCount);
            string? firstError = null;

            for (int i = 0; i < go.ObjectCount; i++)
            {
                ObjRef objRef = go.Object(i);
                candidates.Add(objRef);
                if (TrimConvertTopologyResolver.TryResolve(doc, objRef, out ResolvedTrimFaceTarget? testTarget, out string err)
                    && testTarget is not null)
                {
                    testTarget.Dispose();
                    valid.Add(objRef);
                }
                else
                {
                    firstError ??= err;
                }
            }

            doc.Objects.UnselectAll();

            if (valid.Count > 0)
            {
                // Dispose only rejected ObjRefs.
                foreach (ObjRef c in candidates)
                {
                    if (!valid.Contains(c))
                        c.Dispose();
                }

                if (!string.IsNullOrEmpty(firstError) && valid.Count < candidates.Count)
                    RhinoApp.WriteLine($"FreeformTrimConvert: Skipped invalid face(s) — {firstError}");

                pickedRefs = valid;
                doc.Views.Redraw();
                return true;
            }

            DisposeRefs(candidates);
            if (!string.IsNullOrEmpty(firstError))
                RhinoApp.WriteLine($"FreeformTrimConvert: {firstError}");
        }
    }

    private static void DisposeRefs(List<ObjRef> refs)
    {
        for (int i = 0; i < refs.Count; i++)
            refs[i].Dispose();
        refs.Clear();
    }
}
