using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Shared DisplayConduit rendering primitives for Alias-style surfacing tools in Rhino 9:
/// camera eye-plane clipping, screen-space sizing, configurable CV control hulls (active orange &amp; proxy green),
/// 2D HUD markers &amp; clickable continuity pills, Alias blue single/double-ended arrows, red flip arrows,
/// and tangent-plane protractor discs.
/// </summary>
public static class ConduitPrimitives
{
    public static readonly Color DefaultHullColor = Color.FromArgb(235, 145, 35);
    public static readonly Color DefaultCvColor = Color.FromArgb(255, 220, 90);
    public static readonly Color ProxyHullColor = Color.FromArgb(65, 210, 115);
    public static readonly Color ProxyCvColor = Color.FromArgb(135, 245, 165);
    public static readonly Color AliasBlueArrowColor = Color.FromArgb(18, 82, 235);
    public static readonly Color AliasBlueShaftColor = Color.FromArgb(15, 25, 45);
    public static readonly Color FlipRedArrowColor = Color.FromArgb(228, 46, 44);
    public static readonly Color HighlightGoldColor = Color.FromArgb(255, 210, 45);
    public static readonly Color PassGreenColor = Color.FromArgb(45, 195, 95);
    public static readonly Color FailRedColor = Color.FromArgb(220, 60, 50);

    /// <summary>
    /// Computes the camera eye-plane origin and unit forward direction for perspective viewports.
    /// Uses CameraLocation rather than Rhino's dynamically pushed GetFrustumNearPlane so close-up
    /// foreground overlays are never clipped away.
    /// </summary>
    public static bool TryGetNearPlaneClip(RhinoViewport viewport, out Point3d eyeOrigin, out Vector3d camDir)
    {
        if (!viewport.IsPerspectiveProjection)
        {
            eyeOrigin = Point3d.Unset;
            camDir = Vector3d.Unset;
            return false;
        }

        camDir = viewport.CameraDirection;
        if (!camDir.Unitize())
        {
            eyeOrigin = Point3d.Unset;
            return false;
        }

        eyeOrigin = viewport.CameraLocation;
        return eyeOrigin.IsValid;
    }

    /// <summary>Returns true when <paramref name="pt"/> is valid and in front of the perspective eye plane.</summary>
    public static bool IsPointInFrontOfNearPlane(RhinoViewport viewport, Point3d pt)
    {
        if (!pt.IsValid)
            return false;
        if (!TryGetNearPlaneClip(viewport, out Point3d eyeOrigin, out Vector3d camDir))
            return true;
        return Vector3d.Multiply(pt - eyeOrigin, camDir) > 1e-3;
    }

    /// <summary>
    /// Estimates world units per screen pixel at <paramref name="worldPt"/> so 3D viewport manipulators
    /// maintain consistent on-screen pixel size across camera zoom levels.
    /// </summary>
    public static double EstimateWorldUnitsPerPixel(
        RhinoViewport viewport,
        Point3d worldPt,
        double fallbackReferenceLength = 10.0)
    {
        if (worldPt.IsValid &&
            viewport.GetWorldToScreenScale(worldPt, out double pixelsPerUnit) &&
            double.IsFinite(pixelsPerUnit) && pixelsPerUnit > 1e-6)
        {
            return 1.0 / pixelsPerUnit;
        }

        if (worldPt.IsValid)
        {
            Vector3d camX = viewport.CameraX;
            if (!camX.Unitize())
                camX = Vector3d.XAxis;
            Point2d c0 = viewport.WorldToClient(worldPt);
            Point2d c1 = viewport.WorldToClient(worldPt + camX);
            double dx = c1.X - c0.X;
            double dy = c1.Y - c0.Y;
            double px = System.Math.Sqrt(dx * dx + dy * dy);
            if (px > 1e-4 && double.IsFinite(px))
                return 1.0 / px;
        }

        return System.Math.Max(fallbackReferenceLength * 0.004, 1e-3);
    }

    /// <summary>
    /// Draws a surface CV control polygon and control points with configurable colors
    /// (e.g., orange/yellow for active surface, green for original Proxy hull in Align).
    /// </summary>
    public static void DrawControlHull(
        DisplayPipeline display,
        BSplineSurfaceData surface,
        Color hullColor,
        Color cvColor,
        int lineThickness = 1,
        int cvPixelSize = 4,
        bool drawCvs = true)
    {
        if (surface is null || surface.UCount == 0 || surface.VCount == 0)
            return;

        int uCount = surface.UCount;
        int vCount = surface.VCount;
        var lines = new List<Line>(uCount * vCount * 2);
        var points = drawCvs ? new List<Point3d>(uCount * vCount) : null;
        bool hasEyeClip = TryGetNearPlaneClip(display.Viewport, out Point3d eyeOrigin, out Vector3d camDir);

        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                Point3d pt = RhinoEdgeSampler.ToPoint3d(surface.ControlPoints[i, j]);
                if (!pt.IsValid)
                    continue;

                if (i + 1 < uCount)
                {
                    Point3d nextU = RhinoEdgeSampler.ToPoint3d(surface.ControlPoints[i + 1, j]);
                    if (nextU.IsValid)
                        lines.Add(new Line(pt, nextU));
                }

                if (j + 1 < vCount)
                {
                    Point3d nextV = RhinoEdgeSampler.ToPoint3d(surface.ControlPoints[i, j + 1]);
                    if (nextV.IsValid)
                        lines.Add(new Line(pt, nextV));
                }

                if (points is not null && (!hasEyeClip || Vector3d.Multiply(pt - eyeOrigin, camDir) > 1e-3))
                    points.Add(pt);
            }
        }

        if (lines.Count > 0)
            display.DrawLines(lines, hullColor, lineThickness);
        if (points is { Count: > 0 })
            display.DrawPoints(points, PointStyle.ControlPoint, cvPixelSize, cvColor);
    }

    /// <summary>Draws a 1D curve control polygon and control points with configurable colors.</summary>
    public static void DrawControlHull(
        DisplayPipeline display,
        IReadOnlyList<Point3d> controlPoints,
        Color hullColor,
        Color cvColor,
        int lineThickness = 1,
        int cvPixelSize = 4,
        bool drawCvs = true)
    {
        if (controlPoints.Count == 0)
            return;

        for (int i = 0; i < controlPoints.Count - 1; i++)
        {
            if (controlPoints[i].IsValid && controlPoints[i + 1].IsValid)
                display.DrawLine(controlPoints[i], controlPoints[i + 1], hullColor, lineThickness);
        }

        if (!drawCvs)
            return;

        bool hasEyeClip = TryGetNearPlaneClip(display.Viewport, out Point3d eyeOrigin, out Vector3d camDir);
        var pts = new List<Point3d>(controlPoints.Count);
        for (int i = 0; i < controlPoints.Count; i++)
        {
            Point3d pt = controlPoints[i];
            if (pt.IsValid && (!hasEyeClip || Vector3d.Multiply(pt - eyeOrigin, camDir) > 1e-3))
                pts.Add(pt);
        }

        if (pts.Count > 0)
            display.DrawPoints(pts, PointStyle.ControlPoint, cvPixelSize, cvColor);
    }

    /// <summary>Includes all control points of a BSplineSurfaceData into a bounding box.</summary>
    public static void UnionControlPoints(ref BoundingBox bbox, BSplineSurfaceData? surface)
    {
        if (surface is null)
            return;

        for (int i = 0; i < surface.UCount; i++)
        {
            for (int j = 0; j < surface.VCount; j++)
            {
                Point3d pt = RhinoEdgeSampler.ToPoint3d(surface.ControlPoints[i, j]);
                if (pt.IsValid)
                    bbox.Union(pt);
            }
        }
    }

    /// <summary>Draws a crisp 2D screen-space square outline centered at (cx, cy).</summary>
    public static void Draw2dSquare(DisplayPipeline display, int cx, int cy, int radiusPx, Color color, float thickness)
    {
        var tl = new System.Drawing.Point(cx - radiusPx, cy - radiusPx);
        var tr = new System.Drawing.Point(cx + radiusPx, cy - radiusPx);
        var br = new System.Drawing.Point(cx + radiusPx, cy + radiusPx);
        var bl = new System.Drawing.Point(cx - radiusPx, cy + radiusPx);
        display.Draw2dLine(tl, tr, color, thickness);
        display.Draw2dLine(tr, br, color, thickness);
        display.Draw2dLine(br, bl, color, thickness);
        display.Draw2dLine(bl, tl, color, thickness);
    }

    /// <summary>Draws a crisp 2D screen-space octagon ring centered at (cx, cy).</summary>
    public static void Draw2dOctagonRing(DisplayPipeline display, int cx, int cy, int radiusPx, Color color, float thickness)
    {
        int d = (int)System.Math.Round(radiusPx * 0.7071);
        ReadOnlySpan<System.Drawing.Point> pts =
        [
            new System.Drawing.Point(cx + radiusPx, cy),
            new System.Drawing.Point(cx + d, cy + d),
            new System.Drawing.Point(cx, cy + radiusPx),
            new System.Drawing.Point(cx - d, cy + d),
            new System.Drawing.Point(cx - radiusPx, cy),
            new System.Drawing.Point(cx - d, cy - d),
            new System.Drawing.Point(cx, cy - radiusPx),
            new System.Drawing.Point(cx + d, cy - d)
        ];
        for (int i = 0; i < pts.Length; i++)
            display.Draw2dLine(pts[i], pts[(i + 1) % pts.Length], color, thickness);
    }

    /// <summary>
    /// Computes the screen-space hit rectangle for a 2D HUD continuity pill anchored at <paramref name="worldAnchor"/>.
    /// Shared by drawing and mouse hit-testing so clicks match rendered pills pixel-for-pixel.
    /// </summary>
    public static bool TryComputeContinuityPillRect(
        RhinoViewport viewport,
        Point3d worldAnchor,
        float screenOffsetX,
        float screenOffsetY,
        string labelText,
        out RectangleF rect,
        out Point2d anchorScreenPt,
        float minWidth = 72f,
        float height = 22f)
    {
        rect = RectangleF.Empty;
        anchorScreenPt = Point2d.Unset;

        if (!IsPointInFrontOfNearPlane(viewport, worldAnchor))
            return false;

        Point2d screenPt = viewport.WorldToClient(worldAnchor);
        if (!screenPt.IsValid)
            return false;

        float width = System.Math.Max(minWidth, labelText.Length * 7.2f + 26f);
        float cx = (float)screenPt.X + screenOffsetX;
        float cy = (float)screenPt.Y + screenOffsetY;

        rect = new RectangleF(cx - width * 0.5f, cy - height * 0.5f, width, height);
        anchorScreenPt = screenPt;
        return true;
    }

    /// <summary>
    /// Draws a clickable 2D HUD continuity pill with a leader line, side-color accent square,
    /// pass/fail status bar, and centered label, returning the screen-space hit rectangle.
    /// </summary>
    public static bool DrawContinuityPillTag(
        DisplayPipeline display,
        Point3d worldAnchor,
        float screenOffsetX,
        float screenOffsetY,
        string labelText,
        Color accentColor,
        bool passed,
        bool highlighted,
        out RectangleF hitRect,
        float minWidth = 72f,
        float height = 22f)
    {
        if (!TryComputeContinuityPillRect(
                display.Viewport,
                worldAnchor,
                screenOffsetX,
                screenOffsetY,
                labelText,
                out hitRect,
                out Point2d anchorPt,
                minWidth,
                height))
        {
            return false;
        }

        Color statusColor = passed ? PassGreenColor : FailRedColor;
        Color bgColor = highlighted ? Color.FromArgb(232, 52, 60, 74) : Color.FromArgb(208, 30, 34, 42);
        Color borderColor = highlighted ? HighlightGoldColor : statusColor;

        var boxAnchor = new System.Drawing.Point(
            (int)System.Math.Round(System.Math.Clamp(anchorPt.X, hitRect.Left, hitRect.Right)),
            (int)System.Math.Round(System.Math.Clamp(anchorPt.Y, hitRect.Top, hitRect.Bottom)));
        display.Draw2dLine(
            new System.Drawing.Point((int)System.Math.Round(anchorPt.X), (int)System.Math.Round(anchorPt.Y)),
            boxAnchor,
            Color.FromArgb(145, accentColor),
            1.0f);

        Rectangle intRect = Rectangle.Round(hitRect);
        display.Draw2dRectangle(intRect, borderColor, highlighted ? 2 : 1, bgColor);

        int dotX = intRect.Left + 8;
        int dotY = intRect.Top + intRect.Height / 2;
        Draw2dSquare(display, dotX, dotY, 3, accentColor, 2.0f);

        int barX = intRect.Right - 6;
        display.Draw2dLine(
            new System.Drawing.Point(barX, intRect.Top + 4),
            new System.Drawing.Point(barX, intRect.Bottom - 4),
            statusColor,
            3.0f);

        Point2d textPos = new(intRect.Left + 14.0 + (intRect.Width - 22.0) * 0.5, intRect.Top + intRect.Height * 0.5);
        display.Draw2dText(
            labelText,
            highlighted ? Color.White : Color.FromArgb(240, 244, 248),
            textPos,
            middleJustified: true,
            height: 11);

        return true;
    }

    /// <summary>
    /// Draws an Alias-style blue directional arrow handle supporting both bidirectional double-arrows
    /// and single-ended arrows (e.g., Alias Partial snapped endpoints where movement is inward-only).
    /// </summary>
    public static void DrawAliasBlueDoubleArrow(
        DisplayPipeline display,
        Point3d center,
        Vector3d unitAxis,
        double halfLen,
        bool highlighted,
        bool drawPositiveArrow = true,
        bool drawNegativeArrow = true,
        bool drawCenterDot = false,
        string? hoverTag = null)
    {
        DrawAliasDoubleArrow(
            display,
            center,
            unitAxis,
            halfLen,
            highlighted,
            AliasBlueArrowColor,
            AliasBlueShaftColor,
            Color.Yellow,
            Color.FromArgb(200, 170, 0),
            Color.FromArgb(55, 215, 145),
            drawPositiveArrow,
            drawNegativeArrow,
            drawCenterDot,
            hoverTag);
    }

    /// <summary>
    /// Draws a color-parameterized Alias-style fixed-size directional double-arrow (or single-ended arrow)
    /// centered at <paramref name="center"/> along <paramref name="unitAxis"/> with optional center dot and hover badge.
    /// </summary>
    public static void DrawAliasDoubleArrow(
        DisplayPipeline display,
        Point3d center,
        Vector3d unitAxis,
        double halfLen,
        bool highlighted,
        Color arrowColor,
        Color shaftColor,
        Color? highlightArrowColor = null,
        Color? highlightShaftColor = null,
        Color? centerDotColor = null,
        bool drawPositiveArrow = true,
        bool drawNegativeArrow = true,
        bool drawCenterDot = false,
        string? hoverTag = null,
        double headPxNormal = 13.5,
        double headPxHighlight = 16.0,
        int shaftThicknessNormal = 2,
        int shaftThicknessHighlight = 3)
    {
        if (!center.IsValid || !unitAxis.Unitize() || halfLen <= 1e-6)
            return;

        Point3d pPos = drawPositiveArrow ? center + unitAxis * halfLen : center;
        Point3d pNeg = drawNegativeArrow ? center - unitAxis * halfLen : center;

        Color effArrowColor = highlighted ? (highlightArrowColor ?? HighlightGoldColor) : arrowColor;
        Color effShaftColor = highlighted ? (highlightShaftColor ?? Color.FromArgb(200, 170, 0)) : shaftColor;
        double headPx = highlighted ? headPxHighlight : headPxNormal;

        display.DrawLine(pNeg, pPos, effShaftColor, highlighted ? shaftThicknessHighlight : shaftThicknessNormal);
        if (drawPositiveArrow && IsPointInFrontOfNearPlane(display.Viewport, pPos))
            display.DrawArrowHead(pPos, unitAxis, effArrowColor, headPx, 0.0);
        if (drawNegativeArrow && IsPointInFrontOfNearPlane(display.Viewport, pNeg))
            display.DrawArrowHead(pNeg, -unitAxis, effArrowColor, headPx, 0.0);

        if (drawCenterDot && IsPointInFrontOfNearPlane(display.Viewport, center))
        {
            display.DrawPoint(
                center,
                PointStyle.RoundControlPoint,
                highlighted ? 7 : 5,
                highlighted ? Color.White : (centerDotColor ?? arrowColor));
        }

        if (highlighted && !string.IsNullOrEmpty(hoverTag) && IsPointInFrontOfNearPlane(display.Viewport, center))
        {
            Vector3d labelDir = drawPositiveArrow ? unitAxis : -unitAxis;
            Point3d labelPt = center + labelDir * (halfLen * 1.55);
            if (IsPointInFrontOfNearPlane(display.Viewport, labelPt))
                display.DrawDot(labelPt, hoverTag, HighlightGoldColor, Color.Black);
        }
    }

    /// <summary>Draws a clickable red 3D direction-flip arrow with optional hover badge.</summary>
    public static void DrawFlipArrow(
        DisplayPipeline display,
        Point3d origin,
        Vector3d unitDir,
        double length,
        bool highlighted,
        string? hoverTag = null)
    {
        if (!origin.IsValid || !unitDir.Unitize() || length <= 1e-6)
            return;

        Point3d tip = origin + unitDir * length;
        Color arrowColor = highlighted ? HighlightGoldColor : FlipRedArrowColor;
        int thickness = highlighted ? 3 : 2;
        double headPx = highlighted ? 15.0 : 12.5;

        display.DrawLine(origin, tip, arrowColor, thickness);
        if (IsPointInFrontOfNearPlane(display.Viewport, tip))
            display.DrawArrowHead(tip, unitDir, arrowColor, headPx, 0.0);
        if (IsPointInFrontOfNearPlane(display.Viewport, origin))
            display.DrawPoint(origin, PointStyle.RoundControlPoint, highlighted ? 6 : 4, arrowColor);

        if (highlighted && !string.IsNullOrEmpty(hoverTag))
        {
            Point3d labelPt = tip + unitDir * System.Math.Max(length * 0.25, 0.12);
            if (IsPointInFrontOfNearPlane(display.Viewport, labelPt))
                display.DrawDot(labelPt, hoverTag, Color.Gold, Color.Black);
        }
    }

    /// <summary>
    /// Draws a translucent tangent-plane protractor disc and active angular sweep sector
    /// (used for VSR tangent rotation and Align OuterEdge Skew handles).
    /// </summary>
    public static void DrawProtractorDisc(
        DisplayPipeline display,
        Point3d origin,
        Vector3d uAxis,
        Vector3d vAxis,
        double radius,
        double sweepRadians,
        DisplayMaterial discMaterial,
        DisplayMaterial sectorMaterial,
        bool drawRimCircle = true)
    {
        if (!origin.IsValid || radius <= 1e-6 || !uAxis.Unitize() || !vAxis.Unitize())
            return;

        using var discMesh = BuildFanMesh(origin, uAxis, vAxis, radius, 0.0, System.Math.PI * 2.0, 28);
        display.DrawMeshShaded(discMesh, discMaterial);

        if (System.Math.Abs(sweepRadians) > 1e-4)
        {
            using var sectorMesh = BuildFanMesh(origin, uAxis, vAxis, radius, 0.0, sweepRadians, 18);
            display.DrawMeshShaded(sectorMesh, sectorMaterial);
        }

        if (drawRimCircle)
        {
            var dialPlane = new Plane(origin, uAxis, vAxis);
            display.DrawCircle(new Circle(dialPlane, radius), Color.LimeGreen, 2);
        }
    }

    /// <summary>Creates a planar triangle-fan mesh for a circular disc or angular sector.</summary>
    public static Mesh BuildFanMesh(
        Point3d center,
        Vector3d uAxis,
        Vector3d vAxis,
        double radius,
        double startRad,
        double endRad,
        int segments)
    {
        int segs = System.Math.Max(3, segments);
        var mesh = new Mesh();
        mesh.Vertices.Add(center);
        for (int k = 0; k <= segs; k++)
        {
            double ang = startRad + (endRad - startRad) * k / segs;
            Point3d pt = center + (uAxis * System.Math.Cos(ang) + vAxis * System.Math.Sin(ang)) * radius;
            mesh.Vertices.Add(pt);
        }

        for (int k = 0; k < segs; k++)
            mesh.Faces.AddFace(0, k + 1, k + 2);

        mesh.Normals.ComputeNormals();
        return mesh;
    }

    /// <summary>
    /// Draws a VSR / ICEM Surf style bidirectional 1D axis arrow with end dots centered at <paramref name="origin"/>.
    /// Shared across Blend and Align Custom CV axis gizmos.
    /// </summary>
    public static void DrawBidirectionalAxisArrow(
        DisplayPipeline display,
        Point3d origin,
        Vector3d unitAxis,
        double halfLen,
        Color color,
        bool highlighted)
    {
        if (!origin.IsValid || !unitAxis.Unitize() || halfLen <= 1e-6)
            return;

        Point3d pPos = origin + unitAxis * halfLen;
        Point3d pNeg = origin - unitAxis * halfLen;
        int thickness = highlighted ? 3 : 2;
        double headSize = highlighted ? 10.5 : 8.5;

        display.DrawLine(pNeg, pPos, color, thickness);
        if (IsPointInFrontOfNearPlane(display.Viewport, pPos))
        {
            display.DrawArrowHead(pPos, unitAxis, color, headSize, 0.0);
            display.DrawPoint(pPos, PointStyle.RoundControlPoint, highlighted ? 5 : 4, color);
        }
        if (IsPointInFrontOfNearPlane(display.Viewport, pNeg))
        {
            display.DrawArrowHead(pNeg, -unitAxis, color, headSize, 0.0);
            display.DrawPoint(pNeg, PointStyle.RoundControlPoint, highlighted ? 5 : 4, color);
        }
    }

    /// <summary>
    /// Draws a VSR / ICEM Surf style 1D CV axis gizmo: Red (V-hull), Green (U-hull), and optional Blue (Normal)
    /// when <paramref name="normalLocked"/> is false.
    /// </summary>
    public static void DrawCvAxisGizmo(
        DisplayPipeline display,
        Point3d origin,
        Vector3d vAxis,
        Vector3d uAxis,
        Vector3d nAxis,
        bool normalLocked,
        double halfLen,
        bool vHighlighted,
        bool uHighlighted,
        bool nHighlighted)
    {
        if (!origin.IsValid || halfLen <= 1e-6)
            return;

        DrawBidirectionalAxisArrow(display, origin, vAxis, halfLen, vHighlighted ? Color.Yellow : Color.FromArgb(235, 50, 45), vHighlighted);
        DrawBidirectionalAxisArrow(display, origin, uAxis, halfLen, uHighlighted ? Color.Yellow : Color.FromArgb(40, 205, 85), uHighlighted);
        if (!normalLocked)
            DrawBidirectionalAxisArrow(display, origin, nAxis, halfLen * 0.9, nHighlighted ? Color.Yellow : Color.FromArgb(45, 130, 255), nHighlighted);

        if (IsPointInFrontOfNearPlane(display.Viewport, origin))
            display.DrawPoint(origin, PointStyle.RoundControlPoint, 6, Color.White);
    }
}
