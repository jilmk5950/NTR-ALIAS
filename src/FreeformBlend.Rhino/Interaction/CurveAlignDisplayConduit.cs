using System;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Interactive 3D/2D viewport handle identifiers for Alias-style Curve Align.
/// </summary>
public enum CurveAlignHandleId
{
    None = 0,
    ContinuityPill = 1,
    AttachPoint = 2,
    TangentScale = 3,
    CurvatureScale = 4,
    G3Scale = 5
}

/// <summary>
/// DisplayConduit for Alias-style Curve Align (Curve -> Curve &amp; Curve -> Surface):
/// draws orange aligned CV hull + optional green original Proxy hull, clickable camera-aware
/// continuity pill, Alias blue Attach Point handle (with single-ended snap at endpoints or
/// surface interior attach ring) + live Osnap reticle, fixed-screen-size bidirectional G1/G2/G3
/// scale arrows on CV 1/2/3, subtle projection-vector guide arrow, and dashed warning curve.
/// </summary>
public sealed class CurveAlignDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly Color TangentArrowColor = Color.FromArgb(30, 210, 145);
    private static readonly Color TangentShaftColor = Color.FromArgb(14, 95, 68);
    private static readonly Color CurvatureArrowColor = Color.FromArgb(45, 175, 248);
    private static readonly Color CurvatureShaftColor = Color.FromArgb(18, 68, 120);
    private static readonly Color G3ArrowColor = Color.FromArgb(195, 110, 245);
    private static readonly Color G3ShaftColor = Color.FromArgb(78, 35, 115);
    private static readonly Color HighlightShaftColor = Color.FromArgb(205, 165, 20);
    private static readonly Color VectorGuideColor = Color.FromArgb(245, 110, 210);
    private static readonly Color FailCurveColor = Color.FromArgb(235, 65, 50);
    private static readonly Color WarnCurveColor = Color.FromArgb(245, 165, 35);
    private static readonly Color EdgeAccentColor = Color.FromArgb(65, 195, 255);
    private static readonly Color PreviewWireColor = Color.FromArgb(40, 175, 255);

    private bool _disposed;

    public CurveAlignDefinition? Definition { get; set; }
    public CurveAlignSolveOutput? Output { get; set; }
    public Point3d[]? OriginalControlPoints { get; set; }
    public Curve? FallbackInputCurve { get; set; }
    public bool HasLiveDocumentObject { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalObjectId { get; set; } = Guid.Empty;
    public CurveAlignHandleId HoveredHandle { get; set; } = CurveAlignHandleId.None;
    public CurveAlignHandleId ActiveHandle { get; set; } = CurveAlignHandleId.None;
    public CurveOsnapHit? ActiveOsnapHit { get; set; }

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        Enabled = false;
    }

    // --- Shared geometry helpers consumed by both DrawOverlay and CurveAlignMouseCallback ---

    public bool TryGetContinuityPillHitRect(
        RhinoViewport viewport,
        out RectangleF rect,
        out string labelText,
        out bool passed)
    {
        return TryComputeContinuityPillLayout(viewport, out rect, out _, out _, out labelText, out passed);
    }

    public bool TryGetAttachArrowGeometry(
        RhinoViewport viewport,
        out Point3d center,
        out Vector3d axis,
        out double halfLen,
        out bool drawPositive,
        out bool drawNegative)
    {
        center = Point3d.Unset;
        axis = Vector3d.Unset;
        halfLen = 0.0;
        drawPositive = true;
        drawNegative = true;

        if (Definition is null || Output?.HandleAnchors is not { } anchors)
            return false;

        if (anchors.IsSurfaceInteriorAttach)
            return false;

        Point3d rawPt = anchors.AttachPoint;
        Vector3d rawTan = anchors.AttachTangent;
        if (!rawPt.IsValid || !rawTan.Unitize())
            return false;

        double refLen = EstimateReferenceLength();
        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, rawPt, refLen);
        halfLen = System.Math.Min(18.0 * worldPerPx, System.Math.Max(refLen * 0.16, 1e-3));
        if (halfLen <= 1e-6)
            return false;

        center = rawPt;
        axis = rawTan;

        if (anchors.AttachSnappedToEnd)
        {
            // FullMasterCurve is never reversed by FlipMasterDirection (AttachPoint 0 = Start, 1 = End).
            bool nearStart = Definition.Parameters.AttachPoint <= 0.5;
            drawPositive = nearStart;
            drawNegative = !nearStart;
        }
        else
        {
            drawPositive = true;
            drawNegative = true;
        }

        return true;
    }

    public bool TryGetSurfaceAttachPoint(out Point3d point, out Vector3d normal)
    {
        point = Point3d.Unset;
        normal = Vector3d.ZAxis;

        if (Output?.HandleAnchors is not { IsSurfaceInteriorAttach: true } anchors)
            return false;

        if (!anchors.SurfaceAttachPoint.IsValid)
            return false;

        point = anchors.SurfaceAttachPoint;
        normal = anchors.SurfaceAttachNormal;
        if (!normal.IsValid || !normal.Unitize())
            normal = Vector3d.ZAxis;
        return true;
    }

    public bool TryGetScaleArrowAnchor(CurveAlignHandleId id, out AlignScaleArrowAnchor anchor)
    {
        anchor = default;

        if (Definition is null || Output?.HandleAnchors is not { } a)
            return false;

        var cont = Definition.Parameters.Continuity;
        switch (id)
        {
            case CurveAlignHandleId.TangentScale when cont >= ContinuityOrder.G1:
                anchor = a.TangentArrow;
                break;
            case CurveAlignHandleId.CurvatureScale when cont >= ContinuityOrder.G2:
                anchor = a.CurvatureArrow;
                break;
            case CurveAlignHandleId.G3Scale when cont >= ContinuityOrder.G3:
                anchor = a.G3Arrow;
                break;
            default:
                return false;
        }

        return anchor.IsValid;
    }

    /// <summary>
    /// Computes the fixed-screen-pixel-size bidirectional arrow segment centered on
    /// <see cref="AlignScaleArrowAnchor.HandlePosition"/> along the fixed outward
    /// <see cref="AlignScaleArrowAnchor.ReferenceAxis"/>. Shared by both drawing and hit-testing.
    /// </summary>
    public bool TryGetScaleArrowSegment(
        RhinoViewport viewport,
        CurveAlignHandleId id,
        out Point3d segA,
        out Point3d segB,
        out AlignScaleArrowAnchor anchor)
    {
        segA = Point3d.Unset;
        segB = Point3d.Unset;

        if (!TryGetScaleArrowAnchor(id, out anchor))
            return false;

        Vector3d axis = anchor.ReferenceAxis;
        if (!axis.Unitize())
            return false;

        double refLen = EstimateReferenceLength();
        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, anchor.HandlePosition, refLen);
        double halfLen = System.Math.Min(17.0 * worldPerPx, System.Math.Max(refLen * 0.18, anchor.BaseArmLength * 0.35));
        if (halfLen <= 1e-6)
            halfLen = System.Math.Max(anchor.BaseArmLength * 0.15, 1e-4);

        segA = anchor.HandlePosition - axis * halfLen;
        segB = anchor.HandlePosition + axis * halfLen;
        return segA.IsValid && segB.IsValid;
    }

    // --- DisplayConduit overrides ---

    protected override void ObjectCulling(CullObjectEventArgs e)
    {
        try
        {
            base.ObjectCulling(e);
            if (HiddenOriginalObjectId != Guid.Empty && e.RhinoObject?.Id == HiddenOriginalObjectId)
                e.CullObject = true;
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.ObjectCulling callback.
        }
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        try
        {
            base.CalculateBoundingBox(e);

            BoundingBox bbox = BoundingBox.Empty;
            if (Output?.PreviewCurve is { } crv)
                bbox.Union(crv.GetBoundingBox(false));

            UnionPoints(ref bbox, OriginalControlPoints);
            UnionPoints(ref bbox, Output?.NewControlPoints);

            if (Output?.HandleAnchors is { } anchors)
            {
                UnionValidPoint(ref bbox, anchors.ContinuityPillPoint);
                UnionValidPoint(ref bbox, anchors.AttachPoint);
                UnionValidPoint(ref bbox, anchors.SurfaceAttachPoint);
                UnionScaleHandle(ref bbox, CurveAlignHandleId.TangentScale);
                UnionScaleHandle(ref bbox, CurveAlignHandleId.CurvatureScale);
                UnionScaleHandle(ref bbox, CurveAlignHandleId.G3Scale);
                if (anchors.HasVectorGuide && anchors.VectorGuideOrigin.IsValid)
                    bbox.Union(anchors.VectorGuideOrigin);
            }

            if (FallbackInputCurve is not null)
                bbox.Union(FallbackInputCurve.GetBoundingBox(false));

            if (ActiveOsnapHit is { Point.IsValid: true } osnapHit)
                bbox.Union(osnapHit.Point);

            if (bbox.IsValid)
                e.IncludeBoundingBox(bbox);
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.CalculateBoundingBox callback.
        }
    }

    protected override void PostDrawObjects(DrawEventArgs e)
    {
        try
        {
            base.PostDrawObjects(e);
            if (Output?.PreviewCurve is null)
                return;

            if (HasLiveDocumentObject)
            {
                if (IsDraggingWireframe)
                    e.Display.DrawCurve(Output.PreviewCurve, PreviewWireColor, 2);
                return;
            }

            e.Display.DrawCurve(Output.PreviewCurve, PreviewWireColor, 2);
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.PostDrawObjects callback.
        }
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        try
        {
            base.DrawOverlay(e);
            if (Definition is null)
                return;

            DrawOverlayCore(e);
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.DrawOverlay callback.
        }
    }

    private void DrawOverlayCore(DrawEventArgs e)
    {
        if (Definition is null)
            return;

        DisplayPipeline display = e.Display;
        RhinoViewport viewport = display.Viewport;
        var p = Definition.Parameters;

        // 1. Original unaligned green Proxy control hull (default OFF)
        if (Definition.EnableProxyDisplay && OriginalControlPoints is { Length: >= 2 })
        {
            ConduitPrimitives.DrawControlHull(
                display,
                OriginalControlPoints,
                ConduitPrimitives.ProxyHullColor,
                ConduitPrimitives.ProxyCvColor,
                lineThickness: 1,
                cvPixelSize: 3,
                drawCvs: false);
        }

        // 2. Failed solve dashed curve warning
        if (Output is null || !Output.Success)
        {
            DrawDashedFailureCurve(display);
            return;
        }

        // 3. New aligned orange CV control hull + yellow CVs
        if (Definition.ShowControlPolygon && Output.NewControlPoints is { Length: >= 2 })
        {
            ConduitPrimitives.DrawControlHull(
                display,
                Output.NewControlPoints,
                ConduitPrimitives.DefaultHullColor,
                ConduitPrimitives.DefaultCvColor,
                lineThickness: 1,
                cvPixelSize: 5,
                drawCvs: true);
        }

        // 4. Dashed warning overlay if solver reported warnings
        if (Output.Warnings.Count > 0 && Output.HandleAnchors is { AlignedCurvePolyline.Length: >= 2 } warnAnchors)
            DrawDottedPolyline(display, warnAnchors.AlignedCurvePolyline, WarnCurveColor);

        // 5. Projection vector guide arrow when Surface Vector mode is active
        DrawVectorGuide(display, viewport);

        // 6. Fixed-screen-size bidirectional G1 / G2 / G3 scale arrows on CV 1/2/3
        if (p.Continuity >= ContinuityOrder.G1)
        {
            DrawScaleArrow(display, viewport, CurveAlignHandleId.TangentScale, TangentArrowColor, TangentShaftColor, "Tan Scale");
            if (p.Continuity >= ContinuityOrder.G2)
                DrawScaleArrow(display, viewport, CurveAlignHandleId.CurvatureScale, CurvatureArrowColor, CurvatureShaftColor, "G2 Scale");
            if (p.Continuity >= ContinuityOrder.G3)
                DrawScaleArrow(display, viewport, CurveAlignHandleId.G3Scale, G3ArrowColor, G3ShaftColor, "G3 Scale");
        }

        // 7. Attach point handle (Alias blue double arrow on curve/edge/isoparm, or surface interior ring)
        DrawAttachHandle(display, viewport);

        // 8. Clickable 2D Continuity pill
        DrawContinuityPill(display, viewport);

        // 9. Live Rhino Osnap reticle while dragging Attach Point
        CurveDragOsnapHelper.DrawOsnapIndicator(display, ActiveOsnapHit);
    }

    private void DrawVectorGuide(DisplayPipeline display, RhinoViewport viewport)
    {
        if (Output?.HandleAnchors is not { HasVectorGuide: true } anchors)
            return;

        Point3d origin = anchors.VectorGuideOrigin;
        Vector3d dir = anchors.VectorGuideDirection;
        if (!origin.IsValid || !dir.IsValid || !dir.Unitize())
            return;

        double refLen = EstimateReferenceLength();
        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, origin, refLen);
        double arrowLen = System.Math.Min(42.0 * worldPerPx, System.Math.Max(refLen * 0.35, 1e-2));
        if (arrowLen <= 1e-6)
            return;

        Point3d tip = origin + dir * arrowLen;
        display.DrawDottedLine(origin, tip, VectorGuideColor);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, tip))
            display.DrawArrowHead(tip, dir, VectorGuideColor, 11.0, 0.0);
    }

    private void DrawAttachHandle(DisplayPipeline display, RhinoViewport viewport)
    {
        if (Definition is null)
            return;

        bool highlighted = ActiveHandle == CurveAlignHandleId.AttachPoint || HoveredHandle == CurveAlignHandleId.AttachPoint;

        if (TryGetSurfaceAttachPoint(out Point3d srfPt, out _))
        {
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, srfPt))
            {
                Point2d screenPt = viewport.WorldToClient(srfPt);
                if (screenPt.IsValid)
                {
                    int cx = (int)System.Math.Round(screenPt.X);
                    int cy = (int)System.Math.Round(screenPt.Y);
                    Color ringColor = highlighted ? ConduitPrimitives.HighlightGoldColor : ConduitPrimitives.AliasBlueArrowColor;
                    ConduitPrimitives.Draw2dOctagonRing(display, cx, cy, highlighted ? 10 : 8, ringColor, highlighted ? 2.5f : 2.0f);
                }

                display.DrawPoint(
                    srfPt,
                    PointStyle.RoundControlPoint,
                    highlighted ? 8 : 6,
                    highlighted ? Color.Yellow : EdgeAccentColor);

                if (highlighted)
                {
                    string uvTag = $"Attach UV ({Definition.Parameters.SurfaceAttachU:F2}, {Definition.Parameters.SurfaceAttachV:F2})";
                    display.DrawDot(srfPt, uvTag, ConduitPrimitives.HighlightGoldColor, Color.Black);
                }
            }
            return;
        }

        if (!TryGetAttachArrowGeometry(
                viewport,
                out Point3d center,
                out Vector3d axis,
                out double halfLen,
                out bool drawPos,
                out bool drawNeg))
        {
            return;
        }

        string tag = $"Attach: {Definition.Parameters.AttachPoint:F3}";
        ConduitPrimitives.DrawAliasBlueDoubleArrow(
            display,
            center,
            axis,
            halfLen,
            highlighted,
            drawPositiveArrow: drawPos,
            drawNegativeArrow: drawNeg,
            drawCenterDot: true,
            hoverTag: tag);
    }

    private void DrawScaleArrow(
        DisplayPipeline display,
        RhinoViewport viewport,
        CurveAlignHandleId id,
        Color arrowColor,
        Color shaftColor,
        string prefix)
    {
        if (!TryGetScaleArrowSegment(viewport, id, out Point3d segA, out Point3d segB, out AlignScaleArrowAnchor anchor))
            return;

        Vector3d axis = anchor.ReferenceAxis;
        if (!axis.Unitize())
            return;

        double halfLen = 0.5 * segA.DistanceTo(segB);
        if (halfLen <= 1e-6)
            return;

        bool highlighted = ActiveHandle == id || HoveredHandle == id;
        if (highlighted && anchor.BaseOrigin.IsValid && anchor.HandlePosition.IsValid &&
            anchor.BaseOrigin.DistanceToSquared(anchor.HandlePosition) > 1e-10)
        {
            display.DrawDottedLine(anchor.BaseOrigin, anchor.HandlePosition, ConduitPrimitives.HighlightGoldColor);
        }

        string hoverTag = $"{prefix}: {anchor.CurrentScale:F2}x";
        ConduitPrimitives.DrawAliasDoubleArrow(
            display,
            anchor.HandlePosition,
            axis,
            halfLen,
            highlighted,
            arrowColor,
            shaftColor,
            ConduitPrimitives.HighlightGoldColor,
            HighlightShaftColor,
            arrowColor,
            drawPositiveArrow: true,
            drawNegativeArrow: true,
            drawCenterDot: true,
            hoverTag: hoverTag,
            headPxNormal: 12.5,
            headPxHighlight: 16.0,
            shaftThicknessNormal: 2,
            shaftThicknessHighlight: 4);
    }

    private void DrawContinuityPill(DisplayPipeline display, RhinoViewport viewport)
    {
        if (Output?.HandleAnchors is not { } anchors)
            return;

        if (!TryComputeContinuityPillLayout(viewport, out _, out float offsetX, out float offsetY, out string labelText, out bool passed))
            return;

        bool highlighted = ActiveHandle == CurveAlignHandleId.ContinuityPill || HoveredHandle == CurveAlignHandleId.ContinuityPill;
        ConduitPrimitives.DrawContinuityPillTag(
            display,
            anchors.ContinuityPillPoint,
            offsetX,
            offsetY,
            labelText,
            EdgeAccentColor,
            passed,
            highlighted,
            out _,
            minWidth: 84f,
            height: 22f);
    }

    private bool TryComputeContinuityPillLayout(
        RhinoViewport viewport,
        out RectangleF rect,
        out float offsetX,
        out float offsetY,
        out string labelText,
        out bool passed)
    {
        rect = RectangleF.Empty;
        offsetX = 0f;
        offsetY = 0f;
        labelText = string.Empty;
        passed = true;

        if (Definition is null || Output?.HandleAnchors is not { } anchors)
            return false;

        Point3d anchorPt = anchors.ContinuityPillPoint;
        if (!anchorPt.IsValid)
            return false;

        var cont = Definition.Parameters.Continuity;
        passed = EvaluateContinuityPass(cont);
        labelText = FormatContinuityPillLabel(cont);

        // Push pill opposite the outward tangent axis (away from CV 1/2/3 scale handles) with normal fallback.
        Vector3d outward3d = Vector3d.Unset;
        if (anchors.TangentArrow.IsValid)
            outward3d = -anchors.TangentArrow.ReferenceAxis;
        else if (anchors.ContinuityPillNormal.IsValid && anchors.ContinuityPillNormal.Length > 1e-6)
            outward3d = anchors.ContinuityPillNormal;

        double refLen = EstimateReferenceLength();
        (float nx, float ny) = ProjectOutwardScreenDir(viewport, anchorPt, outward3d, fallbackX: 0f, fallbackY: -1f, refLen);

        const float minWidth = 84f;
        const float height = 22f;
        float estWidth = System.Math.Max(minWidth, labelText.Length * 7.2f + 26f);
        float halfExtent = 0.5f * (System.Math.Abs(nx) * estWidth + System.Math.Abs(ny) * height);
        float pushDist = 36f + halfExtent * 0.65f;

        offsetX = nx * pushDist;
        offsetY = ny * pushDist;

        return ConduitPrimitives.TryComputeContinuityPillRect(
            viewport,
            anchorPt,
            offsetX,
            offsetY,
            labelText,
            out rect,
            out _,
            minWidth: minWidth,
            height: height);
    }

    private static (float X, float Y) ProjectOutwardScreenDir(
        RhinoViewport viewport,
        Point3d origin,
        Vector3d dir3d,
        float fallbackX,
        float fallbackY,
        double refLen)
    {
        if (origin.IsValid && dir3d.IsValid && dir3d.Unitize())
        {
            Point2d o2d = viewport.WorldToClient(origin);
            double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, origin, refLen);
            double step = System.Math.Max(worldPerPx * 24.0, 1e-3);
            Point2d p2d = viewport.WorldToClient(origin + dir3d * step);
            if (o2d.IsValid && p2d.IsValid)
            {
                double dx = p2d.X - o2d.X;
                double dy = p2d.Y - o2d.Y;
                double len = System.Math.Sqrt(dx * dx + dy * dy);
                if (len > 1e-2 && double.IsFinite(len))
                    return ((float)(dx / len), (float)(dy / len));
            }
        }

        float fbLen = MathF.Sqrt(fallbackX * fallbackX + fallbackY * fallbackY);
        return fbLen > 1e-4f ? (fallbackX / fbLen, fallbackY / fbLen) : (0f, -1f);
    }

    private bool EvaluateContinuityPass(ContinuityOrder target)
    {
        if (Output?.Diagnostics is not { } m)
            return false;

        double g0Tol = System.Math.Max(ModelAbsoluteTolerance, 1e-6);
        bool g0Ok = m.PositionError <= g0Tol;
        bool g1Ok = target < ContinuityOrder.G1 || m.TangentAngleDeg <= 0.1;
        bool g2Ok = target < ContinuityOrder.G2
            || m.CurvatureAbsoluteError <= 1e-3
            || (Definition?.G2Metric == G2MetricMode.RelativePercent
                ? m.CurvatureRelativeError <= 0.02
                : m.CurvatureAliasError <= 0.05);
        bool g3Ok = target < ContinuityOrder.G3 || m.CurvatureRateError <= 0.02;
        return g0Ok && g1Ok && g2Ok && g3Ok;
    }

    private string FormatContinuityPillLabel(ContinuityOrder cont)
    {
        if (Output?.Diagnostics is not { } m)
            return $"G{(int)cont}";

        return cont switch
        {
            ContinuityOrder.G0 => $"G0 · {m.PositionError:F4}",
            ContinuityOrder.G1 => $"G1 · {m.TangentAngleDeg:F2}°",
            ContinuityOrder.G2 => Definition?.G2Metric == G2MetricMode.RelativePercent
                ? $"G2 · {m.CurvatureRelativeError * 100.0:F1}%"
                : $"G2 · {m.CurvatureAliasError:F3}",
            _ => $"G3 · {m.CurvatureRateError:F3}"
        };
    }

    private void DrawDashedFailureCurve(DisplayPipeline display)
    {
        if (Output?.HandleAnchors is { AlignedCurvePolyline.Length: >= 2 } anchors)
        {
            DrawDottedPolyline(display, anchors.AlignedCurvePolyline, FailCurveColor);
            return;
        }

        if (FallbackInputCurve is null)
            return;

        const int segs = 32;
        var pts = new Point3d[segs + 1];
        for (int i = 0; i <= segs; i++)
        {
            double frac = (double)i / segs;
            pts[i] = FallbackInputCurve.PointAt(FallbackInputCurve.Domain.ParameterAt(frac));
        }
        DrawDottedPolyline(display, pts, FailCurveColor);
    }

    private static void DrawDottedPolyline(DisplayPipeline display, Point3d[] pts, Color color)
    {
        for (int i = 0; i < pts.Length - 1; i++)
        {
            if (pts[i].IsValid && pts[i + 1].IsValid)
                display.DrawDottedLine(pts[i], pts[i + 1], color);
        }
    }

    private double EstimateReferenceLength()
    {
        if (Output?.PreviewCurve is { } crv)
        {
            double len = crv.GetLength();
            if (double.IsFinite(len) && len > 1e-4)
                return len;
        }

        if (Output?.BaseArmLengths is { Arm01: > 1e-4 } arms)
            return arms.Arm01 * 4.0;

        return 10.0;
    }

    private void UnionScaleHandle(ref BoundingBox bbox, CurveAlignHandleId id)
    {
        if (!TryGetScaleArrowAnchor(id, out var anchor))
            return;

        UnionValidPoint(ref bbox, anchor.BaseOrigin);
        UnionValidPoint(ref bbox, anchor.HandlePosition);
    }

    private static void UnionPoints(ref BoundingBox bbox, Point3d[]? pts)
    {
        if (pts is null)
            return;

        for (int i = 0; i < pts.Length; i++)
            UnionValidPoint(ref bbox, pts[i]);
    }

    private static void UnionValidPoint(ref BoundingBox bbox, Point3d pt)
    {
        if (pt.IsValid)
            bbox.Union(pt);
    }
}
