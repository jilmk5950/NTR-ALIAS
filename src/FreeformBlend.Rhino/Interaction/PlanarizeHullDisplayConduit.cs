using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// DisplayConduit for interactive Planarize Hull:
/// - Hides original modified surfaces while live previews are active
/// - Draws green Proxy CV hull of original surfaces when ProxyDisplay is enabled
/// - Draws orange/yellow active CV hull of planarized surfaces
/// - Highlights selected hull row(s) in cyan and hovered hull row in gold
/// - Optionally draws target projection plane wireframe reference(s) and Check Deviation callout markers
/// </summary>
public sealed class PlanarizeHullDisplayConduit : DisplayConduit
{
    private static readonly Color SelectedHullColor = Color.FromArgb(40, 225, 255);
    private static readonly Color HoveredHullColor = ConduitPrimitives.HighlightGoldColor;
    private static readonly Color PlaneFrameColor = Color.FromArgb(95, 195, 255);
    private static readonly Color DeviationLineColor = Color.FromArgb(245, 72, 66);

    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();
    public IReadOnlyList<PlanarizeHullTargetSurfaceInfo> OriginalTargets { get; set; } = Array.Empty<PlanarizeHullTargetSurfaceInfo>();
    public PlanarizeHullSolveOutput? CurrentOutput { get; set; }
    public PlanarizeHullParameters Parameters { get; set; } = PlanarizeHullParameters.Default;
    public IReadOnlyList<PlanarizeHullRowRef> SelectedRows { get; set; } = Array.Empty<PlanarizeHullRowRef>();
    public PlanarizeHullRowRef? HoveredRow { get; set; }

    protected override void PreDrawObject(DrawObjectEventArgs e)
    {
        if (e.RhinoObject is not null && HiddenOriginalObjectIds.Contains(e.RhinoObject.Id))
            e.DrawObject = false;
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        base.CalculateBoundingBox(e);
        for (int i = 0; i < OriginalTargets.Count; i++)
        {
            var bbox = OriginalTargets[i].SourceBrep.GetBoundingBox(false);
            if (bbox.IsValid)
                e.IncludeBoundingBox(bbox);
        }
    }

    protected override void DrawForeground(DrawEventArgs e)
    {
        if (OriginalTargets.Count == 0)
            return;

        var display = e.Display;
        var output = CurrentOutput;
        var parameters = Parameters;

        // 1. Draw green Proxy CV hull (original unmodified surfaces) when ProxyDisplay is enabled.
        if (parameters.ProxyDisplay)
        {
            for (int i = 0; i < OriginalTargets.Count; i++)
            {
                bool showProxy = output is null
                    || i >= output.Targets.Count
                    || output.Targets[i].CoreResult.WasModified;

                if (showProxy)
                {
                    ConduitPrimitives.DrawControlHull(
                        display,
                        OriginalTargets[i].OriginalCoreSurface,
                        ConduitPrimitives.ProxyHullColor,
                        ConduitPrimitives.ProxyCvColor,
                        lineThickness: 1,
                        cvPixelSize: 3,
                        drawCvs: true);
                }
            }
        }

        // 2. Draw active CV hull (solved surfaces, or original surfaces before any hull row is picked).
        for (int i = 0; i < OriginalTargets.Count; i++)
        {
            BSplineSurfaceData activeSrf = output is not null && i < output.Targets.Count
                ? output.Targets[i].CoreResult.Surface
                : OriginalTargets[i].OriginalCoreSurface;

            ConduitPrimitives.DrawControlHull(
                display,
                activeSrf,
                ConduitPrimitives.DefaultHullColor,
                ConduitPrimitives.DefaultCvColor,
                lineThickness: 1,
                cvPixelSize: 4,
                drawCvs: true);
        }

        // 3. Highlight selected hull rows in Single mode (or affected rows preview).
        if (parameters.Type == PlanarizeHullType.Single && SelectedRows.Count > 0)
        {
            for (int i = 0; i < SelectedRows.Count; i++)
            {
                var row = SelectedRows[i];
                if (row.SurfaceIndex < 0 || row.SurfaceIndex >= OriginalTargets.Count)
                    continue;

                BSplineSurfaceData activeSrf = output is not null && row.SurfaceIndex < output.Targets.Count
                    ? output.Targets[row.SurfaceIndex].CoreResult.Surface
                    : OriginalTargets[row.SurfaceIndex].OriginalCoreSurface;

                DrawHighlightedHullRow(display, activeSrf, row.Direction, row.RowIndex, SelectedHullColor, thickness: 3, cvSize: 6);
            }
        }

        // 4. Highlight hovered hull row under cursor (Single mode).
        if (parameters.Type == PlanarizeHullType.Single && HoveredRow.HasValue)
        {
            var h = HoveredRow.Value;
            if (h.SurfaceIndex >= 0 && h.SurfaceIndex < OriginalTargets.Count)
            {
                BSplineSurfaceData activeSrf = output is not null && h.SurfaceIndex < output.Targets.Count
                    ? output.Targets[h.SurfaceIndex].CoreResult.Surface
                    : OriginalTargets[h.SurfaceIndex].OriginalCoreSurface;

                DrawHighlightedHullRow(display, activeSrf, h.Direction, h.RowIndex, HoveredHullColor, thickness: 3, cvSize: 5);
            }
        }

        // 5. Optional target projection plane reference frame(s).
        if (parameters.ShowPlane && output?.CoreResult is { Success: true } coreRes && coreRes.RowResults.Count > 0)
        {
            // In Single mode draw every selected row's own plane; in batch modes cap to keep dense grids legible.
            int step = parameters.Type == PlanarizeHullType.Single
                ? 1
                : System.Math.Max(1, coreRes.RowResults.Count / 12);
            for (int i = 0; i < coreRes.RowResults.Count; i += step)
            {
                var rr = coreRes.RowResults[i];
                DrawPlaneFrameForRows(display, rr.Plane, [rr.Row], output);
            }
        }

        // 6. Check Deviation peak callout markers.
        if (parameters.CheckDeviation && output?.CoreResult is { Success: true })
        {
            for (int i = 0; i < output.Targets.Count; i++)
            {
                var sr = output.Targets[i].CoreResult;
                if (!sr.WasModified || sr.MaxSurfaceDeviation <= 1e-12)
                    continue;

                var p0 = new Point3d(sr.MaxDeviationOriginalPoint.X, sr.MaxDeviationOriginalPoint.Y, sr.MaxDeviationOriginalPoint.Z);
                var p1 = new Point3d(sr.MaxDeviationMovedPoint.X, sr.MaxDeviationMovedPoint.Y, sr.MaxDeviationMovedPoint.Z);
                if (!p0.IsValid || !p1.IsValid)
                    continue;

                if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, p1))
                {
                    display.DrawLine(p0, p1, DeviationLineColor, 2);
                    display.DrawPoint(p1, PointStyle.RoundSimple, 5, DeviationLineColor);
                    display.DrawDot(p1, $"Dev: {sr.MaxSurfaceDeviation:F4}", DeviationLineColor, Color.White);
                }
            }
        }
    }

    private static void DrawHighlightedHullRow(
        DisplayPipeline display,
        BSplineSurfaceData surface,
        PlanarizeHullDirection direction,
        int rowIndex,
        Color color,
        int thickness,
        int cvSize)
    {
        var cps = surface.ControlPoints;
        int uCount = surface.UCount;
        int vCount = surface.VCount;

        int len = direction == PlanarizeHullDirection.U ? uCount : vCount;
        if (rowIndex < 0 || (direction == PlanarizeHullDirection.U && rowIndex >= vCount) ||
            (direction == PlanarizeHullDirection.V && rowIndex >= uCount) || len < 2)
        {
            return;
        }

        var pts = new List<Point3d>(len);
        for (int k = 0; k < len; k++)
        {
            Vec3 cp = direction == PlanarizeHullDirection.U ? cps[k, rowIndex] : cps[rowIndex, k];
            pts.Add(new Point3d(cp.X, cp.Y, cp.Z));
        }

        display.DrawPolyline(pts, color, thickness);
        for (int i = 0; i < pts.Count; i++)
        {
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, pts[i]))
                display.DrawPoint(pts[i], PointStyle.RoundSimple, cvSize, color);
        }
    }

    private void DrawPlaneFrameForRows(
        DisplayPipeline display,
        PlanarizePlane plane,
        IReadOnlyList<PlanarizeHullRowRef> rows,
        PlanarizeHullSolveOutput output)
    {
        if (!plane.IsValid || rows.Count == 0)
            return;

        Vec3 n = plane.Normal;
        Vec3 refVec = System.Math.Abs(n.X) < 0.85 ? Vec3.XAxis : Vec3.YAxis;
        Vec3 axX = Vec3.Cross(n, refVec).UnitizeOrDefault(Vec3.ZAxis);
        Vec3 axY = Vec3.Cross(n, axX).UnitizeOrDefault(Vec3.YAxis);

        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;

        for (int r = 0; r < rows.Count; r++)
        {
            var row = rows[r];
            if (row.SurfaceIndex < 0 || row.SurfaceIndex >= output.Targets.Count)
                continue;

            var srf = output.Targets[row.SurfaceIndex].CoreResult.Surface;
            int len = row.Direction == PlanarizeHullDirection.U ? srf.UCount : srf.VCount;
            for (int k = 0; k < len; k++)
            {
                Vec3 cp = row.Direction == PlanarizeHullDirection.U
                    ? srf.ControlPoints[k, row.RowIndex]
                    : srf.ControlPoints[row.RowIndex, k];
                Vec3 rel = cp - plane.Origin;
                double lx = Vec3.Dot(rel, axX);
                double ly = Vec3.Dot(rel, axY);
                if (lx < minX) minX = lx;
                if (lx > maxX) maxX = lx;
                if (ly < minY) minY = ly;
                if (ly > maxY) maxY = ly;
            }
        }

        if (!double.IsFinite(minX) || !double.IsFinite(maxX))
            return;

        double span = System.Math.Max(maxX - minX, maxY - minY);
        double pad = System.Math.Max(span * 0.15, 0.25);
        minX -= pad; maxX += pad;
        minY -= pad; maxY += pad;

        Point3d ToWorld(double lx, double ly)
        {
            Vec3 p = plane.Origin + axX * lx + axY * ly;
            return new Point3d(p.X, p.Y, p.Z);
        }

        var corners = new[]
        {
            ToWorld(minX, minY),
            ToWorld(maxX, minY),
            ToWorld(maxX, maxY),
            ToWorld(minX, maxY),
            ToWorld(minX, minY)
        };

        display.DrawPolyline(corners, PlaneFrameColor, 1);

        // Draw short plane normal indicator at frame center.
        Point3d center = ToWorld(0.5 * (minX + maxX), 0.5 * (minY + maxY));
        double normalLen = System.Math.Max(span * 0.15, 0.35);
        Point3d tip = center + new Vector3d(n.X, n.Y, n.Z) * normalLen;
        display.DrawArrow(new Line(center, tip), PlaneFrameColor, 10.0, 0.0);
    }
}
