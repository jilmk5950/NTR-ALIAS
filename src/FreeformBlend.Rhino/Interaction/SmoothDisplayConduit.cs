using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Smooth;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// DisplayConduit for interactive Freeform Smooth:
/// - Hides original modified curves and surfaces when KeepOriginals is false
/// - Draws green Proxy curve / CV hull of original geometry when ProxyDisplay is enabled
/// - Draws active orange CV hulls and cyan preview curves for smoothed geometry
/// - Highlights selected hull rows (cyan) and hovered hull row (gold) in HullRows scope
/// - Draws peak deviation callout segments and dots when CheckDeviation is enabled
/// </summary>
public sealed class SmoothDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly Color PreviewCurveColor = Color.FromArgb(40, 225, 255);
    private static readonly Color SelectedHullColor = Color.FromArgb(40, 225, 255);
    private static readonly Color HoveredHullColor = ConduitPrimitives.HighlightGoldColor;
    private static readonly Color DeviationLineColor = Color.FromArgb(245, 72, 66);

    private readonly DisplayMaterial _fallbackPreviewMaterial;
    private readonly Dictionary<int, DisplayMaterial> _materialByArgb = new();
    private bool _disposed;

    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();
    public IReadOnlyList<SmoothTargetCurveInfo> OriginalCurves { get; set; } = Array.Empty<SmoothTargetCurveInfo>();
    public IReadOnlyList<SmoothTargetSurfaceInfo> OriginalSurfaces { get; set; } = Array.Empty<SmoothTargetSurfaceInfo>();
    public SmoothSolveOutput? CurrentOutput { get; set; }
    public SmoothParameters Parameters { get; set; } = SmoothParameters.Default;
    public IReadOnlyList<SmoothHullRowRef> SelectedHullRows { get; set; } = Array.Empty<SmoothHullRowRef>();
    public SmoothHullRowRef? HoveredHullRow { get; set; }
    public bool HasLiveDocumentObjects { get; set; } = true;

    public SmoothDisplayConduit()
    {
        _fallbackPreviewMaterial = new DisplayMaterial(Color.FromArgb(65, 165, 225), transparency: 0.0)
        {
            Specular = Color.FromArgb(180, 180, 180),
            Shine = 0.35,
            IsTwoSided = true
        };
    }

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        Enabled = false;
        HiddenOriginalObjectIds.Clear();
        _fallbackPreviewMaterial.Dispose();
        foreach (var mat in _materialByArgb.Values)
            mat.Dispose();
        _materialByArgb.Clear();
    }

    private DisplayMaterial GetOrCreateTargetMaterial(Color color)
    {
        if (color.IsEmpty || color.A == 0)
            return _fallbackPreviewMaterial;

        int key = color.ToArgb();
        if (_materialByArgb.TryGetValue(key, out var existing))
            return existing;

        var mat = new DisplayMaterial(color, transparency: 0.0)
        {
            Specular = Color.FromArgb(180, 180, 180),
            Shine = 0.35,
            IsTwoSided = true
        };
        _materialByArgb[key] = mat;
        return mat;
    }

    protected override void ObjectCulling(CullObjectEventArgs e)
    {
        try
        {
            base.ObjectCulling(e);
            if (e.RhinoObject is not null && HiddenOriginalObjectIds.Contains(e.RhinoObject.Id))
                e.CullObject = true;
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.ObjectCulling callback.
        }
    }

    protected override void PreDrawObject(DrawObjectEventArgs e)
    {
        if (e.RhinoObject is not null && HiddenOriginalObjectIds.Contains(e.RhinoObject.Id))
            e.DrawObject = false;
    }

    protected override void PostDrawObjects(DrawEventArgs e)
    {
        try
        {
            base.PostDrawObjects(e);
            if (HasLiveDocumentObjects || CurrentOutput is not { Success: true } output)
                return;

            for (int i = 0; i < output.Surfaces.Count; i++)
            {
                var sOut = output.Surfaces[i];
                if (!sOut.CoreResult.WasModified || sOut.PreviewBrep is null)
                    continue;

                var mat = GetOrCreateTargetMaterial(sOut.Target.DisplayColor);
                e.Display.DrawBrepShaded(sOut.PreviewBrep, mat);
                e.Display.DrawBrepWires(sOut.PreviewBrep, Color.FromArgb(40, 60, 80), 1);
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.PostDrawObjects callback.
        }
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        base.CalculateBoundingBox(e);

        for (int i = 0; i < OriginalCurves.Count; i++)
        {
            var bbox = OriginalCurves[i].OriginalNurbs.GetBoundingBox(false);
            if (bbox.IsValid)
                e.IncludeBoundingBox(bbox);
        }

        for (int i = 0; i < OriginalSurfaces.Count; i++)
        {
            var bbox = OriginalSurfaces[i].SourceBrep.GetBoundingBox(false);
            if (bbox.IsValid)
                e.IncludeBoundingBox(bbox);
        }

        if (CurrentOutput is { Success: true } outp)
        {
            for (int i = 0; i < outp.Curves.Count; i++)
            {
                var crv = outp.Curves[i].PreviewCurve;
                if (crv is not null)
                {
                    var bbox = crv.GetBoundingBox(false);
                    if (bbox.IsValid)
                        e.IncludeBoundingBox(bbox);
                }
            }
        }
    }

    protected override void DrawForeground(DrawEventArgs e)
    {
        if (OriginalCurves.Count == 0 && OriginalSurfaces.Count == 0)
            return;

        var display = e.Display;
        var output = CurrentOutput;
        var parameters = Parameters;

        // 1. Draw green Proxy curves and CV hulls for original unmodified geometry when ProxyDisplay is enabled.
        if (parameters.ProxyDisplay)
        {
            for (int i = 0; i < OriginalCurves.Count; i++)
            {
                bool showProxy = output is null
                    || i >= output.Curves.Count
                    || output.Curves[i].CoreResult.WasModified;

                if (!showProxy)
                    continue;

                display.DrawCurve(OriginalCurves[i].OriginalNurbs, ConduitPrimitives.ProxyHullColor, 1);
                DrawCurveControlHull(
                    display,
                    OriginalCurves[i].OriginalCoreCurve,
                    ConduitPrimitives.ProxyHullColor,
                    ConduitPrimitives.ProxyCvColor,
                    lineThickness: 1,
                    cvPixelSize: 3);
            }

            for (int i = 0; i < OriginalSurfaces.Count; i++)
            {
                bool showProxy = output is null
                    || i >= output.Surfaces.Count
                    || output.Surfaces[i].CoreResult.WasModified;

                if (!showProxy)
                    continue;

                ConduitPrimitives.DrawControlHull(
                    display,
                    OriginalSurfaces[i].OriginalCoreSurface,
                    ConduitPrimitives.ProxyHullColor,
                    ConduitPrimitives.ProxyCvColor,
                    lineThickness: 1,
                    cvPixelSize: 3,
                    drawCvs: true);
            }
        }

        // 2. Draw active preview curves and orange CV hulls for curves.
        for (int i = 0; i < OriginalCurves.Count; i++)
        {
            bool hasSolved = output is { Success: true } && i < output.Curves.Count;
            BSplineCurveData activeCrv = hasSolved
                ? output!.Curves[i].CoreResult.Curve
                : OriginalCurves[i].OriginalCoreCurve;

            if (hasSolved && output!.Curves[i].PreviewCurve is { } previewCrv)
                display.DrawCurve(previewCrv, PreviewCurveColor, 2);

            DrawCurveControlHull(
                display,
                activeCrv,
                ConduitPrimitives.DefaultHullColor,
                ConduitPrimitives.DefaultCvColor,
                lineThickness: 1,
                cvPixelSize: 4);
        }

        // 3. Draw active orange CV hulls for surfaces.
        for (int i = 0; i < OriginalSurfaces.Count; i++)
        {
            BSplineSurfaceData activeSrf = output is { Success: true } && i < output.Surfaces.Count
                ? output.Surfaces[i].CoreResult.Surface
                : OriginalSurfaces[i].OriginalCoreSurface;

            ConduitPrimitives.DrawControlHull(
                display,
                activeSrf,
                ConduitPrimitives.DefaultHullColor,
                ConduitPrimitives.DefaultCvColor,
                lineThickness: 1,
                cvPixelSize: 4,
                drawCvs: true);
        }

        // 4. Highlight selected and hovered hull rows in HullRows scope.
        if (parameters.TargetScope == SmoothTargetScope.HullRows)
        {
            for (int i = 0; i < SelectedHullRows.Count; i++)
            {
                var row = SelectedHullRows[i];
                if (row.SurfaceIndex < 0 || row.SurfaceIndex >= OriginalSurfaces.Count)
                    continue;

                BSplineSurfaceData activeSrf = output is { Success: true } && row.SurfaceIndex < output.Surfaces.Count
                    ? output.Surfaces[row.SurfaceIndex].CoreResult.Surface
                    : OriginalSurfaces[row.SurfaceIndex].OriginalCoreSurface;

                DrawHighlightedHullRow(display, activeSrf, row.Direction, row.RowIndex, SelectedHullColor, thickness: 3, cvSize: 6);
            }

            if (HoveredHullRow.HasValue)
            {
                var h = HoveredHullRow.Value;
                if (h.SurfaceIndex >= 0 && h.SurfaceIndex < OriginalSurfaces.Count)
                {
                    BSplineSurfaceData activeSrf = output is { Success: true } && h.SurfaceIndex < output.Surfaces.Count
                        ? output.Surfaces[h.SurfaceIndex].CoreResult.Surface
                        : OriginalSurfaces[h.SurfaceIndex].OriginalCoreSurface;

                    DrawHighlightedHullRow(display, activeSrf, h.Direction, h.RowIndex, HoveredHullColor, thickness: 3, cvSize: 5);
                }
            }
        }

        // 5. Draw Check Deviation peak callout markers for modified curves and surfaces.
        if (parameters.CheckDeviation && output is { Success: true })
        {
            for (int i = 0; i < output.Curves.Count; i++)
            {
                var cr = output.Curves[i].CoreResult;
                if (!cr.WasModified || cr.MaxCurveDeviation <= 1e-12)
                    continue;

                DrawDeviationMarker(
                    display,
                    cr.MaxDeviationOriginalPoint,
                    cr.MaxDeviationMovedPoint,
                    cr.MaxCurveDeviation);
            }

            for (int i = 0; i < output.Surfaces.Count; i++)
            {
                var sr = output.Surfaces[i].CoreResult;
                if (!sr.WasModified || sr.MaxSurfaceDeviation <= 1e-12)
                    continue;

                DrawDeviationMarker(
                    display,
                    sr.MaxDeviationOriginalPoint,
                    sr.MaxDeviationMovedPoint,
                    sr.MaxSurfaceDeviation);
            }
        }
    }

    private static void DrawDeviationMarker(
        DisplayPipeline display,
        Vec3 origPt,
        Vec3 movedPt,
        double deviation)
    {
        var p0 = new Point3d(origPt.X, origPt.Y, origPt.Z);
        var p1 = new Point3d(movedPt.X, movedPt.Y, movedPt.Z);
        if (!p0.IsValid || !p1.IsValid)
            return;

        if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, p1))
        {
            display.DrawLine(p0, p1, DeviationLineColor, 2);
            display.DrawPoint(p1, PointStyle.RoundSimple, 5, DeviationLineColor);
            display.DrawDot(p1, $"Dev: {deviation:F4}", DeviationLineColor, Color.White);
        }
    }

    private static void DrawCurveControlHull(
        DisplayPipeline display,
        BSplineCurveData curve,
        Color hullColor,
        Color cvColor,
        int lineThickness,
        int cvPixelSize)
    {
        var cps = curve.ControlPoints;
        if (cps.Length < 2)
            return;

        var pts = new Point3d[cps.Length];
        for (int i = 0; i < cps.Length; i++)
            pts[i] = new Point3d(cps[i].X, cps[i].Y, cps[i].Z);

        display.DrawPolyline(pts, hullColor, lineThickness);
        for (int i = 0; i < pts.Length; i++)
        {
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, pts[i]))
                display.DrawPoint(pts[i], PointStyle.RoundSimple, cvPixelSize, cvColor);
        }
    }

    private static void DrawHighlightedHullRow(
        DisplayPipeline display,
        BSplineSurfaceData surface,
        SmoothHullDirection direction,
        int rowIndex,
        Color color,
        int thickness,
        int cvSize)
    {
        var cps = surface.ControlPoints;
        int uCount = surface.UCount;
        int vCount = surface.VCount;

        int len = direction == SmoothHullDirection.U ? uCount : vCount;
        if (rowIndex < 0
            || (direction == SmoothHullDirection.U && rowIndex >= vCount)
            || (direction == SmoothHullDirection.V && rowIndex >= uCount)
            || len < 2)
        {
            return;
        }

        var pts = new List<Point3d>(len);
        for (int k = 0; k < len; k++)
        {
            Vec3 cp = direction == SmoothHullDirection.U ? cps[k, rowIndex] : cps[rowIndex, k];
            pts.Add(new Point3d(cp.X, cp.Y, cp.Z));
        }

        display.DrawPolyline(pts, color, thickness);
        for (int i = 0; i < pts.Count; i++)
        {
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, pts[i]))
                display.DrawPoint(pts[i], PointStyle.RoundSimple, cvSize, color);
        }
    }
}
