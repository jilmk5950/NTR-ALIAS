using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeCurve;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// DisplayConduit for interactive Curve Planarize:
/// - Hides original standalone curves when KeepOriginals is false and modified
/// - Draws green Proxy curve and CV hull of original curves when ProxyDisplay is enabled
/// - Draws highlighted planarized preview curves and orange CV hull
/// - Optionally draws target projection plane wireframe reference(s) and Check Deviation callouts
/// </summary>
public sealed class CurvePlanarizeDisplayConduit : DisplayConduit
{
    private static readonly Color PreviewCurveColor = Color.FromArgb(40, 225, 255);
    private static readonly Color PlaneFrameColor = Color.FromArgb(95, 195, 255);
    private static readonly Color DeviationLineColor = Color.FromArgb(245, 72, 66);

    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();
    public IReadOnlyList<CurvePlanarizeTargetInfo> OriginalTargets { get; set; } = Array.Empty<CurvePlanarizeTargetInfo>();
    public CurvePlanarizeSolveOutput? CurrentOutput { get; set; }
    public CurvePlanarizeParameters Parameters { get; set; } = CurvePlanarizeParameters.Default;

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
            var bbox = OriginalTargets[i].OriginalNurbs.GetBoundingBox(false);
            if (bbox.IsValid)
                e.IncludeBoundingBox(bbox);
        }

        if (CurrentOutput is { Success: true })
        {
            for (int i = 0; i < CurrentOutput.Targets.Count; i++)
            {
                var crv = CurrentOutput.Targets[i].PreviewCurve;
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
        if (OriginalTargets.Count == 0)
            return;

        var display = e.Display;
        var output = CurrentOutput;
        var parameters = Parameters;

        // 1. Draw green Proxy original curve + CV hull when ProxyDisplay is enabled.
        if (parameters.ProxyDisplay)
        {
            for (int i = 0; i < OriginalTargets.Count; i++)
            {
                var target = OriginalTargets[i];
                bool showProxy = output is null
                    || i >= output.Targets.Count
                    || output.Targets[i].CoreResult.WasModified;

                if (!showProxy)
                    continue;

                display.DrawCurve(target.OriginalNurbs, ConduitPrimitives.ProxyHullColor, 1);
                DrawCurveControlHull(
                    display,
                    target.OriginalCoreCurve,
                    ConduitPrimitives.ProxyHullColor,
                    ConduitPrimitives.ProxyCvColor,
                    lineThickness: 1,
                    cvPixelSize: 3);
            }
        }

        // 2. Draw planarized preview curves and active orange CV hulls.
        if (output is { Success: true })
        {
            for (int i = 0; i < output.Targets.Count; i++)
            {
                var tOut = output.Targets[i];
                if (tOut.PreviewCurve is not null)
                    display.DrawCurve(tOut.PreviewCurve, PreviewCurveColor, 2);

                DrawCurveControlHull(
                    display,
                    tOut.CoreResult.Curve,
                    ConduitPrimitives.DefaultHullColor,
                    ConduitPrimitives.DefaultCvColor,
                    lineThickness: 1,
                    cvPixelSize: 4);
            }

            // 3. Optional target projection plane wireframe reference(s).
            if (parameters.ShowPlane)
            {
                for (int i = 0; i < output.Targets.Count; i++)
                {
                    var item = output.Targets[i].CoreResult;
                    if (item.Plane.IsValid)
                        DrawPlaneFrameForCurve(display, item.Plane, item.Curve);
                }
            }

            // 4. Optional Check Deviation peak callout markers.
            if (parameters.CheckDeviation)
            {
                for (int i = 0; i < output.Targets.Count; i++)
                {
                    var item = output.Targets[i].CoreResult;
                    if (!item.WasModified || item.MaxCurveDeviation <= 1e-12)
                        continue;

                    var p0 = new Point3d(
                        item.MaxDeviationOriginalPoint.X,
                        item.MaxDeviationOriginalPoint.Y,
                        item.MaxDeviationOriginalPoint.Z);
                    var p1 = new Point3d(
                        item.MaxDeviationMovedPoint.X,
                        item.MaxDeviationMovedPoint.Y,
                        item.MaxDeviationMovedPoint.Z);

                    if (!p0.IsValid || !p1.IsValid)
                        continue;

                    if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, p1))
                    {
                        display.DrawLine(p0, p1, DeviationLineColor, 2);
                        display.DrawPoint(p1, PointStyle.RoundSimple, 5, DeviationLineColor);
                        display.DrawDot(p1, $"Dev: {item.MaxCurveDeviation:F4}", DeviationLineColor, Color.White);
                    }
                }
            }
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

    private static void DrawPlaneFrameForCurve(
        DisplayPipeline display,
        PlanarizePlane plane,
        BSplineCurveData curve)
    {
        if (!plane.IsValid || curve.Count == 0)
            return;

        Vec3 n = plane.Normal;
        Vec3 refVec = System.Math.Abs(n.X) < 0.85 ? Vec3.XAxis : Vec3.YAxis;
        Vec3 axX = Vec3.Cross(n, refVec).UnitizeOrDefault(Vec3.ZAxis);
        Vec3 axY = Vec3.Cross(n, axX).UnitizeOrDefault(Vec3.YAxis);

        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;

        for (int i = 0; i < curve.Count; i++)
        {
            Vec3 rel = curve.ControlPoints[i] - plane.Origin;
            double lx = Vec3.Dot(rel, axX);
            double ly = Vec3.Dot(rel, axY);
            if (lx < minX) minX = lx;
            if (lx > maxX) maxX = lx;
            if (ly < minY) minY = ly;
            if (ly > maxY) maxY = ly;
        }

        if (!double.IsFinite(minX) || !double.IsFinite(maxX))
            return;

        double span = System.Math.Max(maxX - minX, maxY - minY);
        double pad = System.Math.Max(span * 0.18, 0.35);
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

        // Subtle center cross and normal tick on the reference plane.
        double cx = 0.5 * (minX + maxX);
        double cy = 0.5 * (minY + maxY);
        Point3d center = ToWorld(cx, cy);
        double normalLen = System.Math.Max(span * 0.15, 0.3);
        Point3d normalTip = new(
            center.X + n.X * normalLen,
            center.Y + n.Y * normalLen,
            center.Z + n.Z * normalLen);
        display.DrawArrow(new Line(center, normalTip), PlaneFrameColor, 10, 0);
    }
}
