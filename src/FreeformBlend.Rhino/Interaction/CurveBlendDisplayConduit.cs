using System;
using System.Drawing;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Identifiers for interactive 3D/2D viewport handles in Freeform Curve Blend.
/// </summary>
public enum CurveBlendHandleId
{
    None = 0,
    Side1ContinuityTag = 1,
    Side2ContinuityTag = 2,
    Side1BlendPoint = 3,
    Side2BlendPoint = 4,
    Side1ShapeHandle = 5,
    Side2ShapeHandle = 6,
    Side1FlipTangent = 7,
    Side2FlipTangent = 8
}

/// <summary>
/// Custom DisplayConduit for Alias-style Freeform Curve Blend:
/// renders Side 1 (cyan/mint) &amp; Side 2 (yellow) input highlights, light-green blend curve preview,
/// Surface-Blend-consistent CV control polygon (orange hull + yellow control points, toggled via ShowControlPolygon),
/// clickable in-canvas continuity tags with pass/fail indicators, non-overlapping offset blue double-arrow
/// blend-point slide handles (with Closest Point lock ring on Side 2), 60%-positioned green Shape/FormFactor arrows,
/// clickable red tangent-flip arrows, and live Rhino-style Osnap indicators during anchor dragging.
/// </summary>
public sealed class CurveBlendDisplayConduit : DisplayConduit, IDisposable
{
    public const double ShapeHandleDisplayRatio = 0.60;

    private static readonly Color Side1HighlightColor = Color.FromArgb(80, 235, 220);
    private static readonly Color Side2HighlightColor = Color.FromArgb(245, 230, 70);
    private static readonly Color BlendPreviewColor = Color.FromArgb(120, 235, 115);
    private static readonly Color HullColor = Color.FromArgb(235, 145, 35);
    private static readonly Color CvColor = Color.FromArgb(255, 220, 90);
    private static readonly Color ShapeArrowGreenColor = Color.FromArgb(40, 220, 140);
    private static readonly Color BlendPointBlueColor = Color.FromArgb(45, 130, 255);
    private static readonly Color BlendPointLockedColor = Color.FromArgb(115, 145, 195);
    private static readonly Color HighlightGoldColor = Color.FromArgb(255, 210, 45);
    private static readonly Color FlipArrowRedColor = Color.FromArgb(228, 52, 48);
    private static readonly Color PassGreenColor = Color.FromArgb(45, 195, 95);
    private static readonly Color FailRedColor = Color.FromArgb(220, 60, 50);

    private bool _disposed;

    public CurveBlendDefinition? Definition { get; set; }
    public RhinoCurveBlendOutput? Output { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalCurveId { get; set; } = Guid.Empty;
    public CurveBlendHandleId HoveredHandle { get; set; } = CurveBlendHandleId.None;
    public CurveBlendHandleId ActiveHandle { get; set; } = CurveBlendHandleId.None;
    public CurveOsnapHit? ActiveOsnapHit { get; set; }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        Enabled = false;
    }

    public Point3d GetBlendPointWorld(bool isSide1)
    {
        if (Output is null)
            return Point3d.Unset;
        return isSide1 ? Output.Side1Point : Output.Side2Point;
    }

    /// <summary>
    /// Computes the non-overlapping offset 3D center, tangent axis, and half-length of the Alias-style
    /// blue double-arrow slide handle so CV 0 / CV d remain completely uncovered.
    /// </summary>
    public bool TryGetBlendPointHandleGeometry(
        RhinoViewport viewport,
        bool isSide1,
        out Point3d anchorPt,
        out Point3d handleCenter,
        out Vector3d curveTangent,
        out double halfArrowLen,
        out double openCenterGap)
    {
        anchorPt = Point3d.Unset;
        handleCenter = Point3d.Unset;
        curveTangent = Vector3d.Unset;
        halfArrowLen = 0.0;
        openCenterGap = 0.0;

        if (Output is null)
            return false;

        anchorPt = isSide1 ? Output.Side1Point : Output.Side2Point;
        curveTangent = isSide1 ? Output.Side1CurveTangent : Output.Side2CurveTangent;
        Vector3d departTan = isSide1 ? Output.Side1DepartureTangent : Output.Side2DepartureTangent;

        if (!anchorPt.IsValid || !curveTangent.Unitize())
            return false;

        double worldPerPx = EstimateWorldUnitsPerPixel(viewport, anchorPt, Output.ChordLength);
        if (worldPerPx <= 1e-9)
            return false;

        // Compute a screen-plane normal perpendicular to the projected curve tangent and orient it
        // away from the blend curve departure direction so the double-arrow never touches CV 0 or CV 1.
        Vector3d camX = viewport.CameraX;
        Vector3d camY = viewport.CameraY;
        if (!camX.Unitize() || !camY.Unitize())
            return false;

        double tx = Vector3d.Multiply(curveTangent, camX);
        double ty = Vector3d.Multiply(curveTangent, camY);
        double tLen = System.Math.Sqrt(tx * tx + ty * ty);

        Vector3d lateralDir;
        if (tLen > 1e-4)
        {
            double nx = -ty / tLen;
            double ny = tx / tLen;
            lateralDir = camX * nx + camY * ny;
        }
        else
        {
            lateralDir = camY;
        }

        if (!lateralDir.Unitize())
            lateralDir = camY;

        if (departTan.IsValid && departTan.Unitize())
        {
            double dot = Vector3d.Multiply(lateralDir, departTan);
            if (dot > 0.05)
                lateralDir = -lateralDir;
            else if (System.Math.Abs(dot) <= 0.05 && Vector3d.Multiply(lateralDir, camY) < 0.0)
                lateralDir = -lateralDir;
        }

        double maxOffset = System.Math.Max(Output.ChordLength * 0.25, worldPerPx * 12.0);
        double offsetWorld = System.Math.Min(worldPerPx * 12.0, maxOffset);
        handleCenter = anchorPt + lateralDir * offsetWorld;
        halfArrowLen = worldPerPx * 15.0;
        openCenterGap = worldPerPx * 4.0;
        return handleCenter.IsValid;
    }

    /// <summary>
    /// Places the Shape/FormFactor arrow tip cleanly at 60% along CV 0 -> CV 1 (or CV d -> CV d-1),
    /// ensuring zero overlap with either endpoint CV or the first interior CV.
    /// </summary>
    public Point3d GetShapeHandleWorldPoint(bool isSide1)
    {
        if (Output is null || Definition is null)
            return Point3d.Unset;

        var p = Definition.Parameters;
        ContinuityOrder cont = isSide1 ? p.Side1Continuity : p.Side2Continuity;
        if (cont < ContinuityOrder.G1 || Output.ControlPoints.Length < 2)
            return Point3d.Unset;

        Point3d origin = isSide1 ? Output.Side1Point : Output.Side2Point;
        Point3d cv1 = isSide1 ? Output.ControlPoints[1] : Output.ControlPoints[^2];
        if (!origin.IsValid || !cv1.IsValid)
            return Point3d.Unset;

        return origin + (cv1 - origin) * ShapeHandleDisplayRatio;
    }

    public bool TryGetFlipArrowWorldSegment(
        RhinoViewport viewport,
        bool isSide1,
        out Point3d startPt,
        out Point3d endPt,
        out Vector3d dir)
    {
        startPt = Point3d.Unset;
        endPt = Point3d.Unset;
        dir = Vector3d.Unset;

        if (Output is null || Definition is null)
            return false;

        var p = Definition.Parameters;
        ContinuityOrder cont = isSide1 ? p.Side1Continuity : p.Side2Continuity;
        if (cont < ContinuityOrder.G1)
            return false;

        Point3d origin = isSide1 ? Output.Side1Point : Output.Side2Point;
        Vector3d departTan = isSide1 ? Output.Side1DepartureTangent : Output.Side2DepartureTangent;
        if (!origin.IsValid || !departTan.Unitize())
            return false;

        double worldPerPixel = EstimateWorldUnitsPerPixel(viewport, origin, Output.ChordLength);
        double maxLen = System.Math.Max(Output.ChordLength * 0.35, 1e-3);
        double offsetStart = System.Math.Min(worldPerPixel * 12.0, maxLen * 0.4);
        double arrowLen = System.Math.Min(worldPerPixel * 22.0, maxLen * 0.75);
        if (arrowLen <= 1e-6)
            return false;

        dir = -departTan;
        startPt = origin + dir * offsetStart;
        endPt = startPt + dir * arrowLen;
        return true;
    }

    public bool TryGetContinuityTagHitRect(
        RhinoViewport viewport,
        bool isSide1,
        out RectangleF rect,
        out Point2d anchorScreenPt,
        out string labelText)
    {
        rect = RectangleF.Empty;
        anchorScreenPt = Point2d.Unset;
        labelText = string.Empty;

        if (Output is null || Definition is null)
            return false;

        Point3d p1 = Output.Side1Point;
        Point3d p2 = Output.Side2Point;
        Point3d worldPt = isSide1 ? p1 : p2;
        Point3d otherPt = isSide1 ? p2 : p1;

        if (!IsPointInFrontOfNearPlane(viewport, worldPt))
            return false;

        Point2d screenPt = viewport.WorldToClient(worldPt);
        if (!screenPt.IsValid)
            return false;

        double dirX = isSide1 ? -1.0 : 1.0;
        double dirY = -1.0;
        if (IsPointInFrontOfNearPlane(viewport, otherPt))
        {
            Point2d otherScreen = viewport.WorldToClient(otherPt);
            double dx = screenPt.X - otherScreen.X;
            double dy = screenPt.Y - otherScreen.Y;
            double len = System.Math.Sqrt(dx * dx + dy * dy);
            if (len > 4.0)
            {
                dirX = dx / len;
                dirY = dy / len;
            }
        }

        ContinuityOrder cont = isSide1 ? Definition.Parameters.Side1Continuity : Definition.Parameters.Side2Continuity;
        labelText = isSide1
            ? $"Side 1 Continuity [G{(int)cont}]"
            : $"Side 2 Continuity [G{(int)cont}]";

        const float tagWidth = 152f;
        const float tagHeight = 22f;

        float offsetX = (float)(dirX * 42.0);
        float offsetY = (float)(dirY * 30.0 - 18.0);
        float cx = (float)screenPt.X + offsetX;
        float cy = (float)screenPt.Y + offsetY;

        if (dirX < -0.25)
            cx = (float)screenPt.X - tagWidth * 0.5f - 22f;
        else if (dirX > 0.25)
            cx = (float)screenPt.X + tagWidth * 0.5f + 22f;

        rect = new RectangleF(cx - tagWidth * 0.5f, cy - tagHeight * 0.5f, tagWidth, tagHeight);
        anchorScreenPt = screenPt;
        return true;
    }

    protected override void ObjectCulling(CullObjectEventArgs e)
    {
        base.ObjectCulling(e);
        if (HiddenOriginalCurveId != Guid.Empty && e.RhinoObject?.Id == HiddenOriginalCurveId)
            e.CullObject = true;
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        base.CalculateBoundingBox(e);
        if (Output is null)
            return;

        BoundingBox bbox = BoundingBox.Empty;
        UnionCurve(ref bbox, Output.Curve);
        UnionCurve(ref bbox, Output.Side1InputCurve);
        UnionCurve(ref bbox, Output.Side2InputCurve);

        foreach (Point3d cp in Output.ControlPoints)
        {
            if (cp.IsValid)
                bbox.Union(cp);
        }

        if (Output.Side1Point.IsValid)
            bbox.Union(Output.Side1Point);
        if (Output.Side2Point.IsValid)
            bbox.Union(Output.Side2Point);
        if (ActiveOsnapHit is { Point.IsValid: true } hit)
            bbox.Union(hit.Point);

        double pad = System.Math.Max(Output.ChordLength * 0.2, 0.5);
        if (bbox.IsValid)
        {
            bbox.Inflate(pad);
            e.IncludeBoundingBox(bbox);
        }
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        base.DrawOverlay(e);
        if (Output is null || Definition is null)
            return;

        DisplayPipeline display = e.Display;
        RhinoViewport viewport = display.Viewport;
        var p = Definition.Parameters;

        // 1. Input curve highlights: Side 1 cyan/mint-green, Side 2 yellow (2px).
        display.DrawCurve(Output.Side1InputCurve, Side1HighlightColor, 2);
        display.DrawCurve(Output.Side2InputCurve, Side2HighlightColor, 2);

        // 2. Blend curve preview in light green (2px).
        display.DrawCurve(Output.Curve, BlendPreviewColor, 2);

        // 3. Control polygon & CVs matching Surface Blend (orange hull + yellow control points).
        if (Definition.ShowControlPolygon)
            DrawControlPolygonAndCvs(display, viewport, Output.ControlPoints);

        // 4. Non-overlapping green Shape / FormFactor tangent arrows positioned at 60% of first hull leg.
        if (p.Side1Continuity >= ContinuityOrder.G1 && Output.ControlPoints.Length >= 2)
            DrawShapeHandle(display, viewport, isSide1: true);
        if (p.Side2Continuity >= ContinuityOrder.G1 && Output.ControlPoints.Length >= 2)
            DrawShapeHandle(display, viewport, isSide1: false);

        // 5. Clickable red tangent-flip indicators behind each endpoint.
        if (p.Side1Continuity >= ContinuityOrder.G1)
            DrawFlipArrow(display, viewport, isSide1: true);
        if (p.Side2Continuity >= ContinuityOrder.G1)
            DrawFlipArrow(display, viewport, isSide1: false);

        // 6. Offset Alias-style blue double-arrow blend-point slide handles (leaving CV 0 / CV d uncovered).
        DrawBlendPointHandle(display, viewport, isSide1: true, isLocked: false);
        DrawBlendPointHandle(display, viewport, isSide1: false, isLocked: p.ClosestPoint);

        // 7. Clickable in-canvas continuity tags with cyan/yellow side dot and pass/fail color.
        DrawContinuityTag(display, viewport, isSide1: true);
        DrawContinuityTag(display, viewport, isSide1: false);

        // 8. Live Rhino-style Osnap indicator while dragging an anchor handle.
        CurveDragOsnapHelper.DrawOsnapIndicator(display, ActiveOsnapHit);
    }

    private static void DrawControlPolygonAndCvs(DisplayPipeline display, RhinoViewport viewport, Point3d[] cps)
    {
        if (cps.Length == 0)
            return;

        for (int i = 0; i < cps.Length - 1; i++)
        {
            if (cps[i].IsValid && cps[i + 1].IsValid)
                display.DrawLine(cps[i], cps[i + 1], HullColor, 1);
        }

        bool hasNearClip = TryGetNearPlaneClip(viewport, out Point3d nearOrigin, out Vector3d camDir);
        for (int i = 0; i < cps.Length; i++)
        {
            Point3d pt = cps[i];
            if (!pt.IsValid)
                continue;
            if (hasNearClip && Vector3d.Multiply(pt - nearOrigin, camDir) <= 1e-6)
                continue;

            display.DrawPoint(pt, PointStyle.ControlPoint, 4, CvColor);
        }
    }

    private void DrawBlendPointHandle(DisplayPipeline display, RhinoViewport viewport, bool isSide1, bool isLocked)
    {
        if (!TryGetBlendPointHandleGeometry(
                viewport,
                isSide1,
                out Point3d anchorPt,
                out Point3d centerPt,
                out Vector3d curveTan,
                out double halfLen,
                out double openGap))
        {
            return;
        }

        CurveBlendHandleId id = isSide1 ? CurveBlendHandleId.Side1BlendPoint : CurveBlendHandleId.Side2BlendPoint;
        bool isHighlighted = !isLocked && (ActiveHandle == id || HoveredHandle == id);

        Color mainColor = isLocked
            ? BlendPointLockedColor
            : (isHighlighted ? HighlightGoldColor : BlendPointBlueColor);
        int thickness = isHighlighted ? 3 : 2;
        double headPx = isHighlighted ? 11.0 : 9.0;

        // Two opposing blue arrows with an open center offset laterally from CV 0 / CV d.
        Point3d posStart = centerPt + curveTan * openGap;
        Point3d posTip = centerPt + curveTan * halfLen;
        Point3d negStart = centerPt - curveTan * openGap;
        Point3d negTip = centerPt - curveTan * halfLen;

        display.DrawLine(posStart, posTip, mainColor, thickness);
        display.DrawLine(negStart, negTip, mainColor, thickness);

        if (IsPointInFrontOfNearPlane(viewport, posTip))
            display.DrawArrowHead(posTip, curveTan, mainColor, headPx, 0.0);
        if (IsPointInFrontOfNearPlane(viewport, negTip))
            display.DrawArrowHead(negTip, -curveTan, mainColor, headPx, 0.0);

        // Subtle dotted connector to the exact blend point without covering CV 0 / CV d.
        display.DrawDottedLine(anchorPt, centerPt, Color.FromArgb(140, mainColor));

        if (!IsPointInFrontOfNearPlane(viewport, centerPt))
            return;

        Point2d c = viewport.WorldToClient(centerPt);
        if (!c.IsValid)
            return;

        int cx = (int)System.Math.Round(c.X);
        int cy = (int)System.Math.Round(c.Y);

        if (isLocked)
        {
            Draw2dOctagonRing(display, cx, cy, 5, Side2HighlightColor, 1.5f);
            Draw2dOctagonRing(display, cx, cy, 7, Color.FromArgb(40, 45, 55), 1.0f);
        }
        else
        {
            // Open center ring visually connecting the opposing slide arrows.
            Draw2dOctagonRing(display, cx, cy, isHighlighted ? 5 : 4, mainColor, isHighlighted ? 2.0f : 1.5f);
        }
    }

    private void DrawShapeHandle(DisplayPipeline display, RhinoViewport viewport, bool isSide1)
    {
        if (Output is null || Definition is null)
            return;

        Point3d origin = isSide1 ? Output.Side1Point : Output.Side2Point;
        Point3d tip = GetShapeHandleWorldPoint(isSide1);
        Vector3d departTan = isSide1 ? Output.Side1DepartureTangent : Output.Side2DepartureTangent;
        if (!origin.IsValid || !tip.IsValid || !departTan.Unitize())
            return;

        CurveBlendHandleId id = isSide1 ? CurveBlendHandleId.Side1ShapeHandle : CurveBlendHandleId.Side2ShapeHandle;
        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;

        // Match Surface Blend's signature green FormFactor/Shape arrow, with a short start clearance
        // so the shaft never paints over the CV 0 / CV d control point square.
        Color arrowColor = isHighlighted ? Color.Yellow : ShapeArrowGreenColor;
        double legLen = origin.DistanceTo(tip);
        double worldPerPx = EstimateWorldUnitsPerPixel(viewport, origin, Output.ChordLength);
        double startGap = System.Math.Min(worldPerPx * 5.0, legLen * 0.22);
        Point3d shaftStart = legLen > 1e-6 ? origin + departTan * startGap : origin;

        display.DrawLine(shaftStart, tip, arrowColor, isHighlighted ? 4 : 3);
        if (IsPointInFrontOfNearPlane(viewport, tip))
        {
            display.DrawArrowHead(tip, departTan, arrowColor, isHighlighted ? 14.0 : 12.0, 0.0);
            display.DrawPoint(tip, PointStyle.RoundControlPoint, isHighlighted ? 8 : 6, arrowColor);
        }

        if (isHighlighted)
        {
            var p = Definition.Parameters;
            bool lockActive = p.LockShapeControls &&
                              p.Side1Continuity >= ContinuityOrder.G1 &&
                              p.Side2Continuity >= ContinuityOrder.G1;
            string tag = Output.EffectiveBlendControl == CurveBlendControlMode.FormFactor
                ? $"FF: {p.FormFactor:F3}"
                : (isSide1
                    ? $"S1: {p.Side1Shape:F3}"
                    : $"S2: {(lockActive ? p.Side1Shape : p.Side2Shape):F3}");

            double labelWorldPerPx = EstimateWorldUnitsPerPixel(viewport, tip, Output.ChordLength);
            Point3d labelPt = tip + departTan * System.Math.Max(labelWorldPerPx * 18.0, 1e-3);
            if (IsPointInFrontOfNearPlane(viewport, labelPt))
                display.DrawDot(labelPt, tag, HighlightGoldColor, Color.Black);
        }
    }

    private void DrawFlipArrow(DisplayPipeline display, RhinoViewport viewport, bool isSide1)
    {
        if (!TryGetFlipArrowWorldSegment(viewport, isSide1, out Point3d startPt, out Point3d endPt, out Vector3d dir))
            return;

        CurveBlendHandleId id = isSide1 ? CurveBlendHandleId.Side1FlipTangent : CurveBlendHandleId.Side2FlipTangent;
        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;

        Color arrowColor = isHighlighted ? HighlightGoldColor : FlipArrowRedColor;
        display.DrawLine(startPt, endPt, arrowColor, isHighlighted ? 3 : 2);
        if (IsPointInFrontOfNearPlane(viewport, endPt))
            display.DrawArrowHead(endPt, dir, arrowColor, isHighlighted ? 13.0 : 10.0, 0.0);
        if (IsPointInFrontOfNearPlane(viewport, startPt))
            display.DrawPoint(startPt, PointStyle.RoundControlPoint, isHighlighted ? 5 : 3, arrowColor);

        if (isHighlighted && Output is not null)
        {
            double worldPerPx = EstimateWorldUnitsPerPixel(viewport, endPt, Output.ChordLength);
            Point3d labelPt = endPt + dir * System.Math.Max(worldPerPx * 16.0, 1e-3);
            if (IsPointInFrontOfNearPlane(viewport, labelPt))
                display.DrawDot(labelPt, isSide1 ? "Flip S1" : "Flip S2", HighlightGoldColor, Color.Black);
        }
    }

    private void DrawContinuityTag(DisplayPipeline display, RhinoViewport viewport, bool isSide1)
    {
        if (Output is null || Definition is null)
            return;

        if (!TryGetContinuityTagHitRect(viewport, isSide1, out RectangleF rect, out Point2d anchorPt, out string labelText))
            return;

        CurveBlendHandleId id = isSide1 ? CurveBlendHandleId.Side1ContinuityTag : CurveBlendHandleId.Side2ContinuityTag;
        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;

        ContinuityOrder target = isSide1 ? Definition.Parameters.Side1Continuity : Definition.Parameters.Side2Continuity;
        CurveSideContinuityMetrics metrics = isSide1 ? Output.Metrics.Side1 : Output.Metrics.Side2;
        bool passed = EvaluateSideContinuityPass(target, metrics, ModelAbsoluteTolerance);

        Color sideColor = isSide1 ? Side1HighlightColor : Side2HighlightColor;
        Color statusColor = passed ? PassGreenColor : FailRedColor;
        Color bgColor = isHighlighted ? Color.FromArgb(230, 52, 60, 74) : Color.FromArgb(205, 30, 34, 42);
        Color borderColor = isHighlighted ? HighlightGoldColor : statusColor;

        var boxAnchor = new System.Drawing.Point(
            (int)System.Math.Round(System.Math.Clamp(anchorPt.X, rect.Left, rect.Right)),
            (int)System.Math.Round(System.Math.Clamp(anchorPt.Y, rect.Top, rect.Bottom)));
        display.Draw2dLine(
            new System.Drawing.Point((int)System.Math.Round(anchorPt.X), (int)System.Math.Round(anchorPt.Y)),
            boxAnchor,
            Color.FromArgb(145, sideColor),
            1.0f);

        Rectangle intRect = Rectangle.Round(rect);
        display.Draw2dRectangle(intRect, borderColor, isHighlighted ? 2 : 1, bgColor);

        int dotX = intRect.Left + 8;
        int dotY = intRect.Top + intRect.Height / 2;
        Draw2dSquare(display, dotX, dotY, 3, sideColor, 2.0f);

        int barX = intRect.Right - 6;
        display.Draw2dLine(
            new System.Drawing.Point(barX, intRect.Top + 4),
            new System.Drawing.Point(barX, intRect.Bottom - 4),
            statusColor,
            3.0f);

        Point2d textPos = new(intRect.Left + 14.0 + (intRect.Width - 22.0) * 0.5, intRect.Top + intRect.Height * 0.5);
        display.Draw2dText(
            labelText,
            isHighlighted ? Color.White : Color.FromArgb(240, 244, 248),
            textPos,
            middleJustified: true,
            height: 11);
    }

    public static bool EvaluateSideContinuityPass(
        ContinuityOrder target,
        CurveSideContinuityMetrics m,
        double modelAbsoluteTolerance)
    {
        bool g0Ok = m.PositionError <= System.Math.Max(modelAbsoluteTolerance, 1e-6);
        bool g1Ok = target < ContinuityOrder.G1 || m.TangentAngleDeg <= 0.1;
        bool g2Ok = target < ContinuityOrder.G2
            || m.CurvatureAbsoluteError <= 1e-3
            || m.CurvatureAliasError <= 0.05;
        bool g3Ok = target < ContinuityOrder.G3 || m.CurvatureRateError <= 0.02;
        return g0Ok && g1Ok && g2Ok && g3Ok;
    }

    private static void Draw2dSquare(DisplayPipeline display, int cx, int cy, int r, Color color, float thickness)
    {
        var tl = new System.Drawing.Point(cx - r, cy - r);
        var tr = new System.Drawing.Point(cx + r, cy - r);
        var br = new System.Drawing.Point(cx + r, cy + r);
        var bl = new System.Drawing.Point(cx - r, cy + r);
        display.Draw2dLine(tl, tr, color, thickness);
        display.Draw2dLine(tr, br, color, thickness);
        display.Draw2dLine(br, bl, color, thickness);
        display.Draw2dLine(bl, tl, color, thickness);
    }

    private static void Draw2dOctagonRing(DisplayPipeline display, int cx, int cy, int r, Color color, float thickness)
    {
        int d = (int)System.Math.Round(r * 0.7071);
        ReadOnlySpan<System.Drawing.Point> pts =
        [
            new System.Drawing.Point(cx + r, cy),
            new System.Drawing.Point(cx + d, cy + d),
            new System.Drawing.Point(cx, cy + r),
            new System.Drawing.Point(cx - d, cy + d),
            new System.Drawing.Point(cx - r, cy),
            new System.Drawing.Point(cx - d, cy - d),
            new System.Drawing.Point(cx, cy - r),
            new System.Drawing.Point(cx + d, cy - d)
        ];
        for (int i = 0; i < pts.Length; i++)
            display.Draw2dLine(pts[i], pts[(i + 1) % pts.Length], color, thickness);
    }

    private static double EstimateWorldUnitsPerPixel(RhinoViewport viewport, Point3d worldPt, double fallbackChord)
    {
        if (viewport.GetWorldToScreenScale(worldPt, out double pixelsPerUnit) &&
            double.IsFinite(pixelsPerUnit) && pixelsPerUnit > 1e-6)
        {
            return 1.0 / pixelsPerUnit;
        }

        return System.Math.Max(fallbackChord * 0.004, 1e-3);
    }

    private static void UnionCurve(ref BoundingBox bbox, Curve? curve)
    {
        if (curve is null)
            return;
        BoundingBox cb = curve.GetBoundingBox(false);
        if (cb.IsValid)
            bbox.Union(cb);
    }

    private static bool TryGetNearPlaneClip(RhinoViewport viewport, out Point3d eyeOrigin, out Vector3d camDir)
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

        // Use CameraLocation (true eye plane) rather than Rhino's dynamically pushed GetFrustumNearPlane.
        eyeOrigin = viewport.CameraLocation;
        return eyeOrigin.IsValid;
    }

    internal static bool IsPointInFrontOfNearPlane(RhinoViewport viewport, Point3d pt)
    {
        if (!pt.IsValid)
            return false;
        if (!TryGetNearPlaneClip(viewport, out Point3d eyeOrigin, out Vector3d camDir))
            return true;
        return Vector3d.Multiply(pt - eyeOrigin, camDir) > 1e-3;
    }
}
