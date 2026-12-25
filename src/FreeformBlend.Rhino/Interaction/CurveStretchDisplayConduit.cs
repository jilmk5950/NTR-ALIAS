using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Stretch;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Interactive 3D/2D handle categories rendered by <see cref="CurveStretchDisplayConduit"/>
/// and hit-tested by <see cref="CurveStretchMouseCallback"/>.
/// </summary>
public enum CurveStretchHitKind
{
    None = 0,
    HandlePoint = 1,
    HandleSlideTriangle = 2,
    TangentArrow = 3,
    TangentScaleSquare = 4,
    TangentArcX = 5,
    TangentArcY = 6,
    TangentArcZ = 7,
    TangentAxisX = 8,
    TangentAxisY = 9,
    TangentAxisZ = 10
}

public readonly record struct CurveStretchHitTarget(CurveStretchHitKind Kind, int HandleIndex)
{
    public static readonly CurveStretchHitTarget None = new(CurveStretchHitKind.None, -1);
    public bool IsHit => Kind != CurveStretchHitKind.None;
}

/// <summary>
/// DisplayConduit for Autodesk Alias 2026-style Curve Edit > Stretch:
/// - Optional green Proxy Display of original curve (and green original CV hull when CV hull enabled)
/// - Crisp live stretched curve preview during drag (and live RhinoDoc object syncing on release)
/// - Optional orange/yellow live CV Control Hull and outward cyan Curvature Comb
/// - Alias-style handle rings with X-crosses (white active, yellow/gold inactive/hovered)
/// - Purple triangle slide manipulators attached to each handle for sliding along the curve
/// - Full 3D Tangent Manipulator on the active handle when Tangent On (Arrow Head, Scale Square,
///   X/Y/Z Dotted Rotation Arcs, X/Y/Z Axis Orientation Lines) plus compact lock indicators on other tangent-locked handles
/// - Rhino-style OSnap / Curve Snap reticle and badge during handle dragging
/// </summary>
public sealed class CurveStretchDisplayConduit : DisplayConduit
{
    public static readonly Color PreviewCurveColor = Color.FromArgb(48, 215, 250);
    public static readonly Color ProxyCurveColor = Color.FromArgb(72, 208, 122);
    public static readonly Color HandleInactiveColor = Color.FromArgb(245, 210, 62);
    public static readonly Color HandleActiveColor = Color.White;
    public static readonly Color SlideTriangleColor = Color.FromArgb(204, 86, 240);
    public static readonly Color LockedTangentStubColor = Color.FromArgb(65, 210, 195);
    public static readonly Color TangentArrowColor = Color.FromArgb(28, 130, 255);
    public static readonly Color TangentScaleColor = Color.FromArgb(75, 232, 150);
    public static readonly Color AxisXColor = Color.FromArgb(235, 68, 62);
    public static readonly Color AxisYColor = Color.FromArgb(62, 212, 92);
    public static readonly Color AxisZColor = Color.FromArgb(68, 145, 255);
    public static readonly Color CombSpikeColor = Color.FromArgb(40, 220, 245);
    public static readonly Color CombEnvelopeColor = Color.FromArgb(155, 244, 255);

    private const double TangentShaftPixels = 72.0;
    private const double TangentScaleSquarePixels = 44.0;
    private const double TangentArcRadiusPixels = 46.0;
    private const double TangentAxisStubPixels = 34.0;
    private const double SlideTriangleOffsetPixels = 16.0;
    private const double SlideTriangleSizePixels = 9.0;

    public CurveStretchState? State { get; set; }
    public CurveStretchRhinoOutput? Output { get; set; }
    public NurbsCurve? OriginalCurve { get; set; }
    public Point3d[] OriginalControlPoints { get; set; } = Array.Empty<Point3d>();
    public double CharacteristicLength { get; set; } = 10.0;

    public Guid HiddenOriginalObjectId { get; set; } = Guid.Empty;
    public Guid HiddenLivePreviewId { get; set; } = Guid.Empty;
    public bool HasLiveDocumentObject { get; set; }

    public bool ShowControlPolygon { get; set; }
    public bool ProxyDisplay { get; set; } = true;
    public bool ShowCurvatureComb { get; set; }
    public double CombScale { get; set; } = 1.0;

    public CurveStretchHitTarget HoveredTarget { get; set; } = CurveStretchHitTarget.None;
    public CurveStretchHitTarget ActiveDragTarget { get; set; } = CurveStretchHitTarget.None;
    public string ActiveDragBadgeText { get; set; } = string.Empty;
    public StretchSnapHit? CurrentSnapHit { get; set; }

    /// <summary>
    /// Computes the screen-space triangle vertices (tip pointing toward handle, plus two outer base vertices)
    /// for handle <paramref name="handleIndex"/>'s purple slide manipulator. Shared by drawing and hit-testing.
    /// </summary>
    public bool TryGetSlideTriangleScreenGeometry(
        RhinoViewport viewport,
        int handleIndex,
        out Point2d handleScreenPt,
        out Point2d triTip,
        out Point2d triBaseA,
        out Point2d triBaseB,
        out Point2d triCenter)
    {
        handleScreenPt = Point2d.Unset;
        triTip = Point2d.Unset;
        triBaseA = Point2d.Unset;
        triBaseB = Point2d.Unset;
        triCenter = Point2d.Unset;

        if (!TryGetHandleWorldPose(handleIndex, out Point3d pos, out Vector3d unitTan))
            return false;

        if (!ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, pos))
            return false;

        handleScreenPt = viewport.WorldToClient(pos);
        if (!handleScreenPt.IsValid)
            return false;

        double wpp = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, pos, CharacteristicLength);
        Point2d tanPt = viewport.WorldToClient(pos + unitTan * System.Math.Max(wpp * 20.0, 1e-3));

        double tx = 1.0, ty = 0.0;
        if (tanPt.IsValid)
        {
            double dx = tanPt.X - handleScreenPt.X;
            double dy = tanPt.Y - handleScreenPt.Y;
            double len = System.Math.Sqrt(dx * dx + dy * dy);
            if (len > 1e-3)
            {
                tx = dx / len;
                ty = dy / len;
            }
        }

        // Screen-space outward normal perpendicular to projected curve tangent.
        double nx = -ty;
        double ny = tx;
        // Prefer pointing slightly upward on screen (negative screen Y) for visual clarity.
        if (ny > 0.35)
        {
            nx = -nx;
            ny = -ny;
        }

        triTip = new Point2d(
            handleScreenPt.X + nx * (SlideTriangleOffsetPixels - SlideTriangleSizePixels * 0.55),
            handleScreenPt.Y + ny * (SlideTriangleOffsetPixels - SlideTriangleSizePixels * 0.55));

        double baseDist = SlideTriangleOffsetPixels + SlideTriangleSizePixels * 0.65;
        double halfBase = SlideTriangleSizePixels * 0.62;
        Point2d baseMid = new(handleScreenPt.X + nx * baseDist, handleScreenPt.Y + ny * baseDist);

        triBaseA = new Point2d(baseMid.X + tx * halfBase, baseMid.Y + ty * halfBase);
        triBaseB = new Point2d(baseMid.X - tx * halfBase, baseMid.Y - ty * halfBase);
        triCenter = new Point2d(
            (triTip.X + triBaseA.X + triBaseB.X) / 3.0,
            (triTip.Y + triBaseA.Y + triBaseB.Y) / 3.0);
        return true;
    }

    /// <summary>
    /// Returns the world-space pose of handle <paramref name="handleIndex"/> using the latest solved output
    /// (falling back to the handle's target position/tangent if output is unavailable).
    /// </summary>
    public bool TryGetHandleWorldPose(int handleIndex, out Point3d position, out Vector3d unitTangent)
    {
        position = Point3d.Unset;
        unitTangent = Vector3d.XAxis;

        if (State is not { } state || handleIndex < 0 || handleIndex >= state.Handles.Count)
            return false;

        var core = Output?.CoreResult;
        if (core is { Success: true } &&
            handleIndex < core.EvaluatedPositions.Length &&
            handleIndex < core.EvaluatedTangents.Length)
        {
            position = RhinoEdgeSampler.ToPoint3d(core.EvaluatedPositions[handleIndex]);
            Vector3d t = RhinoEdgeSampler.ToVector3d(core.EvaluatedTangents[handleIndex]);
            if (t.IsValid && t.Unitize())
                unitTangent = t;
            else if (TryUnitize(state.Handles[handleIndex].TangentVector, out Vector3d fallbackT))
                unitTangent = fallbackT;
            return position.IsValid;
        }

        var h = state.Handles[handleIndex];
        position = RhinoEdgeSampler.ToPoint3d(h.Position);
        if (TryUnitize(h.TangentVector, out Vector3d ht))
            unitTangent = ht;
        return position.IsValid;
    }

    /// <summary>
    /// Computes the shared 3D geometry of the active handle's Tangent Manipulator for both rendering and mouse hit-testing.
    /// </summary>
    public bool TryGetActiveTangentManipulatorGeometry(
        RhinoViewport viewport,
        out int activeHandleIndex,
        out Point3d origin,
        out Vector3d unitTangent,
        out Point3d scaleSquarePt,
        out Point3d arrowTipPt,
        out double arcRadius,
        out double axisStubLen)
    {
        activeHandleIndex = -1;
        origin = Point3d.Unset;
        unitTangent = Vector3d.XAxis;
        scaleSquarePt = Point3d.Unset;
        arrowTipPt = Point3d.Unset;
        arcRadius = 1.0;
        axisStubLen = 1.0;

        if (State is not { } state || state.ActiveHandle is not { TangentEnabled: true } active)
            return false;

        activeHandleIndex = state.ActiveHandleIndex;
        if (!TryGetHandleWorldPose(activeHandleIndex, out origin, out unitTangent))
            return false;

        if (TryUnitize(active.TangentVector, out Vector3d targetTan))
            unitTangent = targetTan;

        double wpp = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, origin, CharacteristicLength);
        if (!double.IsFinite(wpp) || wpp <= 1e-8)
            wpp = System.Math.Max(CharacteristicLength * 0.005, 1e-3);

        scaleSquarePt = origin + unitTangent * (wpp * TangentScaleSquarePixels);
        arrowTipPt = origin + unitTangent * (wpp * TangentShaftPixels);
        arcRadius = wpp * TangentArcRadiusPixels;
        axisStubLen = wpp * TangentAxisStubPixels;
        return origin.IsValid && arrowTipPt.IsValid;
    }

    protected override void ObjectCulling(CullObjectEventArgs e)
    {
        try
        {
            base.ObjectCulling(e);
            if (e.RhinoObject is null)
                return;

            Guid id = e.RhinoObject.Id;
            if ((HiddenOriginalObjectId != Guid.Empty && id == HiddenOriginalObjectId) ||
                (HiddenLivePreviewId != Guid.Empty && id == HiddenLivePreviewId))
            {
                e.CullObject = true;
            }
        }
        catch
        {
            // Never throw out of Rhino's native ObjectCulling callback.
        }
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        try
        {
            base.CalculateBoundingBox(e);
            BoundingBox bbox = BoundingBox.Empty;

            if (OriginalCurve is not null)
                bbox.Union(OriginalCurve.GetBoundingBox(false));

            if (Output is { PreviewCurve: not null })
                bbox.Union(Output.PreviewCurve.GetBoundingBox(false));

            if (Output is { ControlPoints: not null })
            {
                for (int i = 0; i < Output.ControlPoints.Length; i++)
                {
                    if (Output.ControlPoints[i].IsValid)
                        bbox.Union(Output.ControlPoints[i]);
                }
            }

            if (ShowCurvatureComb && Output?.CoreResult is { CurvatureComb.Count: > 0 } core)
            {
                double maxH = ComputeCombMaxHeight();
                double scale = ResolveCombScale(core.CurvatureComb);
                if (scale > 0.0)
                {
                    for (int i = 0; i < core.CurvatureComb.Count; i++)
                    {
                        var pt = core.CurvatureComb[i];
                        Point3d pos = RhinoEdgeSampler.ToPoint3d(pt.Position);
                        Vector3d nrm = RhinoEdgeSampler.ToVector3d(pt.Normal);
                        if (pos.IsValid && nrm.Unitize())
                        {
                            double h = System.Math.Min(System.Math.Abs(pt.Curvature) * scale, maxH);
                            bbox.Union(pos + nrm * h);
                        }
                    }
                }
            }

            if (bbox.IsValid)
            {
                bbox.Inflate(System.Math.Max(bbox.Diagonal.Length * 0.15, 1.0));
                e.IncludeBoundingBox(bbox);
            }
        }
        catch
        {
            // Never throw out of Rhino's native CalculateBoundingBox callback.
        }
    }

    protected override void PostDrawObjects(DrawEventArgs e)
    {
        try
        {
            base.PostDrawObjects(e);
            var display = e.Display;

            // 1. Original Proxy Display (green reference curve + optional green original CV hull).
            if (ProxyDisplay && OriginalCurve is not null)
            {
                display.DrawCurve(OriginalCurve, ProxyCurveColor, 2);
                if (ShowControlPolygon && OriginalControlPoints.Length > 0)
                {
                    ConduitPrimitives.DrawControlHull(
                        display,
                        OriginalControlPoints,
                        ConduitPrimitives.ProxyHullColor,
                        ConduitPrimitives.ProxyCvColor,
                        lineThickness: 1,
                        cvPixelSize: 3,
                        drawCvs: true);
                }
            }

            // 2. Live stretched curve (rendered in Conduit during fast drag or when live doc object is hidden).
            if (Output is { Success: true } output)
            {
                if ((!HasLiveDocumentObject || HiddenLivePreviewId != Guid.Empty) && output.PreviewCurve is not null)
                    display.DrawCurve(output.PreviewCurve, PreviewCurveColor, 2);

                // 3. Curvature Comb.
                if (ShowCurvatureComb && output.CoreResult is { CurvatureComb.Count: > 1 } core)
                    DrawCurvatureComb(display, core.CurvatureComb);
            }
        }
        catch
        {
            // Never throw out of Rhino's native PostDrawObjects callback.
        }
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        try
        {
            base.DrawOverlay(e);
            var display = e.Display;
            var viewport = e.Viewport;

            // 1. Live orange/yellow CV Control Hull (on top for crisp readability).
            if (ShowControlPolygon && Output is { Success: true, ControlPoints.Length: > 0 } output)
            {
                ConduitPrimitives.DrawControlHull(
                    display,
                    output.ControlPoints,
                    ConduitPrimitives.DefaultHullColor,
                    ConduitPrimitives.DefaultCvColor,
                    lineThickness: 1,
                    cvPixelSize: 4,
                    drawCvs: true);
            }

            if (State is not { Handles.Count: > 0 } state)
                return;

            // 2. Active handle 3D Tangent Manipulator (drawn behind handle markers so the center dot stays crisp).
            if (TryGetActiveTangentManipulatorGeometry(
                    viewport,
                    out int activeTanIdx,
                    out Point3d tanOrigin,
                    out Vector3d unitTan,
                    out Point3d scaleSqPt,
                    out Point3d arrowTipPt,
                    out double arcRadius,
                    out double axisStubLen))
            {
                DrawTangentManipulator(
                    display,
                    viewport,
                    activeTanIdx,
                    tanOrigin,
                    unitTan,
                    scaleSqPt,
                    arrowTipPt,
                    arcRadius,
                    axisStubLen);
            }

            // 3. All control handles + purple slide triangles + inactive tangent-lock indicators.
            for (int i = 0; i < state.Handles.Count; i++)
            {
                bool isActive = i == state.ActiveHandleIndex;
                var h = state.Handles[i];

                if (!TryGetHandleWorldPose(i, out Point3d pos, out Vector3d handleTan))
                    continue;

                // Subtle tangent-lock indicator on non-active handles with TangentEnabled (Option A).
                if (!isActive && h.TangentEnabled && ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, pos))
                {
                    if (TryUnitize(h.TangentVector, out Vector3d lockDir))
                        handleTan = lockDir;

                    double wpp = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, pos, CharacteristicLength);
                    Point3d stubTip = pos + handleTan * (wpp * 30.0);
                    display.DrawLine(pos, stubTip, LockedTangentStubColor, 2);
                    if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, stubTip))
                        display.DrawArrowHead(stubTip, handleTan, LockedTangentStubColor, 9.0, 0.0);
                }

                // Purple slide triangle manipulator.
                if (TryGetSlideTriangleScreenGeometry(
                        viewport,
                        i,
                        out Point2d handle2d,
                        out Point2d triTip,
                        out Point2d triBaseA,
                        out Point2d triBaseB,
                        out Point2d triCenter))
                {
                    bool triHighlighted = IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.HandleSlideTriangle, i));
                    DrawSlideTriangle(display, triTip, triBaseA, triBaseB, triHighlighted);

                    // Handle ring with X-cross (Alias Stretch1crvs.png style).
                    bool ptHighlighted = IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.HandlePoint, i));
                    DrawHandleMarker(display, handle2d, isActive, ptHighlighted, h.TangentEnabled);

                    if (ptHighlighted || triHighlighted)
                    {
                        double effU = (Output?.CoreResult is { Success: true } cr && i < cr.EffectiveParameters.Length)
                            ? cr.EffectiveParameters[i]
                            : h.Parameter;
                        string tag = triHighlighted
                            ? $"Slide H{i + 1} (t={effU:F2})"
                            : (h.TangentEnabled ? $"H{i + 1} [T] (t={effU:F2})" : $"H{i + 1} (t={effU:F2})");
                        DrawCompactTag(display, (int)System.Math.Round(handle2d.X) + 12, (int)System.Math.Round(handle2d.Y) - 24, tag, ConduitPrimitives.HighlightGoldColor);
                    }
                    else if (isActive && !string.IsNullOrEmpty(ActiveDragBadgeText))
                    {
                        DrawCompactTag(display, (int)System.Math.Round(triCenter.X) + 12, (int)System.Math.Round(triCenter.Y) - 18, ActiveDragBadgeText, ConduitPrimitives.HighlightGoldColor);
                    }
                }
            }

            // 4. Snap reticle & tag during drag.
            if (CurrentSnapHit is { } snap && snap.Point.IsValid && ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, snap.Point))
            {
                DrawSnapIndicator(display, viewport.WorldToClient(snap.Point), snap.Label, snap.IsCurveSlide);
            }
        }
        catch
        {
            // Never throw out of Rhino's native DrawOverlay callback.
        }
    }

    private void DrawTangentManipulator(
        DisplayPipeline display,
        RhinoViewport viewport,
        int handleIndex,
        Point3d origin,
        Vector3d unitTan,
        Point3d scaleSquarePt,
        Point3d arrowTipPt,
        double arcRadius,
        double axisStubLen)
    {
        // A. X / Y / Z Dotted Rotation Arcs (orthogonal planes around World X, Y, Z).
        DrawDottedRotationArc(
            display, origin, Vector3d.XAxis, Vector3d.YAxis, Vector3d.ZAxis, arcRadius,
            AxisXColor, IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.TangentArcX, handleIndex)));
        DrawDottedRotationArc(
            display, origin, Vector3d.YAxis, Vector3d.ZAxis, Vector3d.XAxis, arcRadius,
            AxisYColor, IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.TangentArcY, handleIndex)));
        DrawDottedRotationArc(
            display, origin, Vector3d.ZAxis, Vector3d.XAxis, Vector3d.YAxis, arcRadius,
            AxisZColor, IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.TangentArcZ, handleIndex)));

        // B. X / Y / Z Axis Orientation Lines (click to align tangent along world axis).
        DrawOrientationAxisStub(
            display, viewport, origin, Vector3d.XAxis, axisStubLen, "X", AxisXColor,
            IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.TangentAxisX, handleIndex)));
        DrawOrientationAxisStub(
            display, viewport, origin, Vector3d.YAxis, axisStubLen, "Y", AxisYColor,
            IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.TangentAxisY, handleIndex)));
        DrawOrientationAxisStub(
            display, viewport, origin, Vector3d.ZAxis, axisStubLen, "Z", AxisZColor,
            IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.TangentAxisZ, handleIndex)));

        // C. Tangent Shaft + Arrow Head (slide handle position along tangent).
        bool arrowHi = IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.TangentArrow, handleIndex));
        bool scaleHi = IsHighlighted(new CurveStretchHitTarget(CurveStretchHitKind.TangentScaleSquare, handleIndex));

        Color shaftColor = arrowHi ? ConduitPrimitives.HighlightGoldColor : TangentArrowColor;
        display.DrawLine(origin, arrowTipPt, shaftColor, arrowHi ? 3 : 2);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, arrowTipPt))
        {
            display.DrawArrowHead(
                arrowTipPt,
                unitTan,
                arrowHi ? ConduitPrimitives.HighlightGoldColor : TangentArrowColor,
                arrowHi ? 16.5 : 13.5,
                0.0);
        }

        // D. Scale Square (drag to scale tangent magnitude).
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, scaleSquarePt))
        {
            Point2d sq2d = viewport.WorldToClient(scaleSquarePt);
            if (sq2d.IsValid)
            {
                int sx = (int)System.Math.Round(sq2d.X);
                int sy = (int)System.Math.Round(sq2d.Y);
                int half = scaleHi ? 6 : 5;
                Color sqBorder = scaleHi ? ConduitPrimitives.HighlightGoldColor : TangentScaleColor;
                Color sqFill = scaleHi ? Color.FromArgb(235, 255, 225, 95) : Color.FromArgb(220, 42, 165, 108);
                display.Draw2dRectangle(new Rectangle(sx - half, sy - half, half * 2, half * 2), sqBorder, 2, sqFill);
            }
        }

        // E. Active hover/drag hint badge for tangent manipulator.
        if (!string.IsNullOrEmpty(ActiveDragBadgeText) && ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, arrowTipPt))
        {
            Point2d tip2d = viewport.WorldToClient(arrowTipPt);
            if (tip2d.IsValid)
                DrawCompactTag(display, (int)System.Math.Round(tip2d.X) + 12, (int)System.Math.Round(tip2d.Y) - 20, ActiveDragBadgeText, ConduitPrimitives.HighlightGoldColor);
        }
        else if (arrowHi && ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, arrowTipPt))
        {
            Point2d tip2d = viewport.WorldToClient(arrowTipPt);
            if (tip2d.IsValid)
                DrawCompactTag(display, (int)System.Math.Round(tip2d.X) + 12, (int)System.Math.Round(tip2d.Y) - 20, "Slide Along Tangent", ConduitPrimitives.HighlightGoldColor);
        }
        else if (scaleHi && ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, scaleSquarePt))
        {
            Point2d sq2d = viewport.WorldToClient(scaleSquarePt);
            if (sq2d.IsValid)
            {
                double curScale = State?.ActiveHandle?.TangentScale ?? 1.0;
                DrawCompactTag(display, (int)System.Math.Round(sq2d.X) + 12, (int)System.Math.Round(sq2d.Y) - 20, $"Scale Tangent ({curScale:F2}x)", ConduitPrimitives.HighlightGoldColor);
            }
        }
    }

    private static void DrawDottedRotationArc(
        DisplayPipeline display,
        Point3d origin,
        Vector3d rotAxis,
        Vector3d uAxis,
        Vector3d vAxis,
        double radius,
        Color baseColor,
        bool highlighted)
    {
        _ = rotAxis;
        Color color = highlighted ? ConduitPrimitives.HighlightGoldColor : Color.FromArgb(195, baseColor);
        int thickness = highlighted ? 3 : 2;
        const int dashCount = 24;
        double step = (2.0 * System.Math.PI) / dashCount;

        for (int i = 0; i < dashCount; i++)
        {
            double a0 = i * step;
            double a1 = a0 + step * 0.52;
            Point3d p0 = origin + (uAxis * System.Math.Cos(a0) + vAxis * System.Math.Sin(a0)) * radius;
            Point3d p1 = origin + (uAxis * System.Math.Cos(a1) + vAxis * System.Math.Sin(a1)) * radius;
            display.DrawLine(p0, p1, color, thickness);
        }
    }

    private static void DrawOrientationAxisStub(
        DisplayPipeline display,
        RhinoViewport viewport,
        Point3d origin,
        Vector3d axis,
        double length,
        string label,
        Color baseColor,
        bool highlighted)
    {
        Point3d tip = origin + axis * length;
        Color color = highlighted ? ConduitPrimitives.HighlightGoldColor : baseColor;
        display.DrawLine(origin, tip, color, highlighted ? 3 : 2);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, tip))
        {
            display.DrawPoint(tip, PointStyle.RoundSimple, highlighted ? 5 : 3, color);
            Point2d tip2d = viewport.WorldToClient(tip);
            if (tip2d.IsValid)
            {
                display.Draw2dText(
                    label,
                    highlighted ? Color.White : color,
                    new Point2d(tip2d.X + 7.0, tip2d.Y - 7.0),
                    middleJustified: true,
                    height: highlighted ? 12 : 10);
            }
        }
    }

    private static void DrawHandleMarker(
        DisplayPipeline display,
        Point2d center,
        bool isActive,
        bool highlighted,
        bool tangentLocked)
    {
        int cx = (int)System.Math.Round(center.X);
        int cy = (int)System.Math.Round(center.Y);
        int r = isActive || highlighted ? 7 : 6;

        Color ringColor = highlighted
            ? ConduitPrimitives.HighlightGoldColor
            : (isActive ? HandleActiveColor : HandleInactiveColor);

        // Dark outer contrast halo + crisp ring + X cross (Alias Stretch style).
        ConduitPrimitives.Draw2dOctagonRing(display, cx, cy, r + 1, Color.FromArgb(200, 18, 22, 28), 2.5f);
        ConduitPrimitives.Draw2dOctagonRing(display, cx, cy, r, ringColor, isActive || highlighted ? 2.2f : 1.7f);

        int cross = r - 2;
        display.Draw2dLine(new System.Drawing.Point(cx - cross, cy - cross), new System.Drawing.Point(cx + cross, cy + cross), ringColor, 1.5f);
        display.Draw2dLine(new System.Drawing.Point(cx - cross, cy + cross), new System.Drawing.Point(cx + cross, cy - cross), ringColor, 1.5f);

        if (tangentLocked)
        {
            ConduitPrimitives.Draw2dSquare(display, cx, cy, 2, LockedTangentStubColor, 1.6f);
        }
    }

    private static void DrawSlideTriangle(
        DisplayPipeline display,
        Point2d tip,
        Point2d baseA,
        Point2d baseB,
        bool highlighted)
    {
        var pTip = new System.Drawing.Point((int)System.Math.Round(tip.X), (int)System.Math.Round(tip.Y));
        var pA = new System.Drawing.Point((int)System.Math.Round(baseA.X), (int)System.Math.Round(baseA.Y));
        var pB = new System.Drawing.Point((int)System.Math.Round(baseB.X), (int)System.Math.Round(baseB.Y));

        Color c = highlighted ? ConduitPrimitives.HighlightGoldColor : SlideTriangleColor;
        float w = highlighted ? 2.5f : 1.8f;

        display.Draw2dLine(pTip, pA, Color.FromArgb(190, 20, 16, 28), w + 1.4f);
        display.Draw2dLine(pA, pB, Color.FromArgb(190, 20, 16, 28), w + 1.4f);
        display.Draw2dLine(pB, pTip, Color.FromArgb(190, 20, 16, 28), w + 1.4f);

        display.Draw2dLine(pTip, pA, c, w);
        display.Draw2dLine(pA, pB, c, w);
        display.Draw2dLine(pB, pTip, c, w);
    }

    private static void DrawSnapIndicator(DisplayPipeline display, Point2d pt, string label, bool isCurveSlide)
    {
        if (!pt.IsValid)
            return;

        int cx = (int)System.Math.Round(pt.X);
        int cy = (int)System.Math.Round(pt.Y);

        Color accent = isCurveSlide ? Color.FromArgb(75, 235, 255) : Color.FromArgb(255, 225, 65);
        ConduitPrimitives.Draw2dSquare(display, cx, cy, 7, Color.FromArgb(220, 18, 20, 26), 2.5f);
        ConduitPrimitives.Draw2dSquare(display, cx, cy, 6, Color.White, 1.5f);
        display.Draw2dLine(new System.Drawing.Point(cx - 3, cy), new System.Drawing.Point(cx + 3, cy), accent, 1.5f);
        display.Draw2dLine(new System.Drawing.Point(cx, cy - 3), new System.Drawing.Point(cx, cy + 3), accent, 1.5f);

        DrawCompactTag(display, cx + 11, cy - 22, label, accent);
    }

    private static void DrawCompactTag(DisplayPipeline display, int x, int y, string text, Color borderColor)
    {
        if (string.IsNullOrEmpty(text))
            return;

        int w = System.Math.Max(34, text.Length * 7 + 12);
        const int h = 18;
        var rect = new Rectangle(x, y, w, h);
        display.Draw2dRectangle(rect, borderColor, 1, Color.FromArgb(232, 24, 28, 36));
        display.Draw2dText(
            text,
            Color.White,
            new Point2d(rect.Left + rect.Width * 0.5, rect.Top + rect.Height * 0.5),
            middleJustified: true,
            height: 11);
    }

    private void DrawCurvatureComb(DisplayPipeline display, IReadOnlyList<CurveStretchCombPoint> points)
    {
        double maxHeight = ComputeCombMaxHeight();
        double scale = ResolveCombScale(points);
        if (scale <= 0.0)
            return;

        var spikes = new List<Line>(points.Count);
        var envelope = new List<Point3d>(points.Count);

        for (int i = 0; i < points.Count; i++)
        {
            var pt = points[i];
            Point3d pos = RhinoEdgeSampler.ToPoint3d(pt.Position);
            if (!pos.IsValid)
                continue;

            Vector3d nrm = RhinoEdgeSampler.ToVector3d(pt.Normal);
            double height = (nrm.Unitize() && double.IsFinite(pt.Curvature))
                ? System.Math.Min(System.Math.Abs(pt.Curvature) * scale, maxHeight)
                : 0.0;

            Point3d tip = height > 1e-6 ? (pos + nrm * height) : pos;
            envelope.Add(tip);
            if (height > 1e-6)
                spikes.Add(new Line(pos, tip));
        }

        if (spikes.Count > 0)
            display.DrawLines(spikes, CombSpikeColor, 1);
        if (envelope.Count >= 2)
            display.DrawPolyline(envelope, CombEnvelopeColor, 2);
    }

    private double ComputeCombMaxHeight()
    {
        double baseSize = System.Math.Max(CharacteristicLength * 0.35, 0.5);
        double userScale = System.Math.Clamp(CombScale, 0.05, 20.0);
        return System.Math.Max(baseSize * 1.1 * userScale, 0.25);
    }

    private double ResolveCombScale(IReadOnlyList<CurveStretchCombPoint> points)
    {
        double maxKappa = 0.0;
        for (int i = 0; i < points.Count; i++)
        {
            double k = System.Math.Abs(points[i].Curvature);
            if (double.IsFinite(k) && k > maxKappa)
                maxKappa = k;
        }

        if (maxKappa <= 1e-9 || !double.IsFinite(maxKappa))
            return 0.0;

        double baseSize = System.Math.Max(CharacteristicLength * 0.22, 0.4);
        double userScale = System.Math.Clamp(CombScale, 0.05, 20.0);
        return (baseSize * userScale) / maxKappa;
    }

    private bool IsHighlighted(CurveStretchHitTarget target)
    {
        if (ActiveDragTarget.IsHit)
            return ActiveDragTarget == target;
        return HoveredTarget == target;
    }

    private static bool TryUnitize(Vec3 v, out Vector3d unit)
    {
        unit = RhinoEdgeSampler.ToVector3d(v);
        return unit.IsValid && unit.Unitize();
    }
}
