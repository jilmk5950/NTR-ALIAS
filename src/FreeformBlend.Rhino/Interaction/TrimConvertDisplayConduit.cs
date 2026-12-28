using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.TrimConvert;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Renders live Trim Convert viewport diagnostics:
/// - Original 4-side trimmed boundary reference &amp; corner dots
/// - Active orange CV control hull and warm yellow control points
/// - Center U (red) / V (green) directional arrows
/// - Maximum 3D surface deviation needle &amp; HUD badge
/// - Maximum 3D boundary edge deviation markers &amp; E1..E4 HUD badges
/// </summary>
public sealed class TrimConvertDisplayConduit : DisplayConduit
{
    private static readonly Color OrigBoundaryColor = Color.FromArgb(145, 70, 200, 215);
    private static readonly Color CornerDotColor = Color.FromArgb(230, 90, 220, 235);
    private static readonly Color UArrowColor = Color.FromArgb(235, 65, 55);
    private static readonly Color VArrowColor = Color.FromArgb(55, 205, 95);
    private static readonly Color DevLinePassColor = Color.FromArgb(55, 205, 110);
    private static readonly Color DevLineFailColor = Color.FromArgb(235, 85, 60);

    public TrimConvertParameters Parameters { get; set; } = TrimConvertParameters.Default;
    public TrimConvertSolveOutput? CurrentOutput { get; set; }
    public double DocTolerance { get; set; } = 0.001;
    public bool HasLiveDocumentObjects { get; set; }
    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();

    protected override void PreDrawObject(DrawObjectEventArgs e)
    {
        if (!HasLiveDocumentObjects || Parameters.KeepOriginals || HiddenOriginalObjectIds.Count == 0)
            return;

        if (e.RhinoObject is not null && HiddenOriginalObjectIds.Contains(e.RhinoObject.Id))
            e.DrawObject = false;
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        base.CalculateBoundingBox(e);
        if (CurrentOutput is not { Success: true })
            return;

        BoundingBox bbox = BoundingBox.Empty;
        for (int i = 0; i < CurrentOutput.Targets.Count; i++)
        {
            TrimConvertTargetOutput tOut = CurrentOutput.Targets[i];
            ConduitPrimitives.UnionControlPoints(ref bbox, tOut.SurfaceData);
            for (int c = 0; c < tOut.Target.Corners.Length; c++)
                bbox.Union(tOut.Target.Corners[c]);
        }

        if (bbox.IsValid)
            e.IncludeBoundingBox(bbox);
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        if (CurrentOutput is not { Success: true })
            return;

        double tol = Math.Max(DocTolerance, 1e-5);
        DisplayPipeline display = e.Display;
        RhinoViewport vp = display.Viewport;

        for (int i = 0; i < CurrentOutput.Targets.Count; i++)
        {
            TrimConvertTargetOutput tOut = CurrentOutput.Targets[i];

            // Subtle reference of original 4 logical trimmed boundaries + corners.
            Curve[] sides = tOut.Target.Side3dCurves;
            for (int s = 0; s < sides.Length; s++)
            {
                if (sides[s] is not null)
                    display.DrawCurve(sides[s], OrigBoundaryColor, 1);
            }
            for (int c = 0; c < tOut.Target.Corners.Length; c++)
            {
                Point3d corner = tOut.Target.Corners[c];
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, corner))
                    display.DrawPoint(corner, PointStyle.RoundSimple, 4, CornerDotColor);
            }

            // Active orange CV control polygon and warm yellow control points.
            if (Parameters.ShowControlPolygon)
            {
                ConduitPrimitives.DrawControlHull(
                    display,
                    tOut.SurfaceData,
                    ConduitPrimitives.DefaultHullColor,
                    ConduitPrimitives.DefaultCvColor,
                    lineThickness: 1,
                    cvPixelSize: 4,
                    drawCvs: true);
            }

            // Center U (red) / V (green) directional arrows.
            if (Parameters.ShowUVDirection && tOut.UvOrigin.IsValid && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, tOut.UvOrigin))
            {
                double wpp = ConduitPrimitives.EstimateWorldUnitsPerPixel(vp, tOut.UvOrigin, tOut.Target.CharacteristicSize);
                double arrowLen = Math.Max(wpp * 42.0, tOut.Target.CharacteristicSize * 0.08);
                DrawLabeledAxisArrow(display, tOut.UvOrigin, tOut.UDir, arrowLen, UArrowColor, "U");
                DrawLabeledAxisArrow(display, tOut.UvOrigin, tOut.VDir, arrowLen, VArrowColor, "V");
            }

            // Maximum 3D surface deviation marker + HUD pill.
            if (Parameters.ShowSurfaceDeviation && tOut.SurfaceDevNewPt.IsValid && tOut.SurfaceDevOrigPt.IsValid)
            {
                bool passed = tOut.MaxSurfaceDeviation <= tol;
                Color lineCol = passed ? DevLinePassColor : DevLineFailColor;

                if (tOut.MaxSurfaceDeviation > 1e-6)
                    display.DrawLine(tOut.SurfaceDevOrigPt, tOut.SurfaceDevNewPt, lineCol, 2);

                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, tOut.SurfaceDevNewPt))
                    display.DrawPoint(tOut.SurfaceDevNewPt, PointStyle.RoundControlPoint, 6, lineCol);

                string label = $"Srf: {tOut.MaxSurfaceDeviation:F4}";
                ConduitPrimitives.DrawContinuityPillTag(
                    display,
                    tOut.SurfaceDevNewPt,
                    screenOffsetX: 0f,
                    screenOffsetY: -22f,
                    labelText: label,
                    accentColor: Color.FromArgb(235, 160, 45),
                    passed: passed,
                    highlighted: false,
                    out _,
                    minWidth: 74f,
                    height: 20f);
            }

            // Maximum 3D deviation markers along all 4 edges.
            if (Parameters.ShowEdgeDeviations)
            {
                for (int eIdx = 0; eIdx < tOut.EdgeDeviations.Count; eIdx++)
                {
                    TrimConvertEdgeDeviation ed = tOut.EdgeDeviations[eIdx];
                    if (!ed.PointOnNew.IsValid)
                        continue;

                    bool passed = ed.MaxDeviation <= tol;
                    Color lineCol = passed ? DevLinePassColor : DevLineFailColor;

                    if (ed.MaxDeviation > 1e-6 && ed.PointOnOrig.IsValid)
                        display.DrawLine(ed.PointOnOrig, ed.PointOnNew, lineCol, 2);

                    if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, ed.PointOnNew))
                        display.DrawPoint(ed.PointOnNew, PointStyle.RoundSimple, 5, lineCol);

                    string label = $"E{ed.EdgeIndex}: {ed.MaxDeviation:F4}";
                    ConduitPrimitives.DrawContinuityPillTag(
                        display,
                        ed.PointOnNew,
                        screenOffsetX: 0f,
                        screenOffsetY: 18f,
                        labelText: label,
                        accentColor: Color.FromArgb(75, 195, 225),
                        passed: passed,
                        highlighted: false,
                        out _,
                        minWidth: 68f,
                        height: 18f);
                }
            }
        }
    }

    private static void DrawLabeledAxisArrow(
        DisplayPipeline display,
        Point3d origin,
        Vector3d unitDir,
        double length,
        Color color,
        string axisLabel)
    {
        if (!unitDir.IsValid || !unitDir.Unitize() || length <= 1e-6)
            return;

        Point3d tip = origin + unitDir * length;
        display.DrawLine(origin, tip, color, 2);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, tip))
            display.DrawArrowHead(tip, unitDir, color, 13.0, 0.0);

        Point3d labelPt = tip + unitDir * (length * 0.25);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, labelPt))
        {
            Point2d screenPt = display.Viewport.WorldToClient(labelPt);
            if (screenPt.IsValid)
                display.Draw2dText(axisLabel, color, screenPt, middleJustified: true, height: 12);
        }
    }
}
