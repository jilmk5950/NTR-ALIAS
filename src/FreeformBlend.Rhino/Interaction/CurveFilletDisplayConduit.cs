using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Interactive 3D/2D handle categories rendered by <see cref="CurveFilletDisplayConduit"/>
/// and hit-tested by <see cref="CurveFilletMouseCallback"/>.
/// </summary>
public enum CurveFilletHandleKind
{
    None = 0,
    Side1QuadrantDot = 1,
    Side2QuadrantDot = 2,
    MainSizeArrow = 3,
    MainSizeBadge = 4,
    Side1ContinuityPill = 5,
    Side2ContinuityPill = 6,
    PlaneNormalArrow = 7
}

/// <summary>
/// DisplayConduit for Alias 2026.1-style Freeform Curve Fillet:
/// - Pink Side 1 and Yellow Side 2 input curve highlights (with live non-destructive trim preview)
/// - Draggable Pink &amp; Yellow quadrant dots riding along the input curves to flip/select corners
/// - Main size arrow (from theoretical corner to arc midpoint) + clickable 2D size badge
/// - Clickable S1 / S2 G0–G3 continuity pills
/// - 3D Fillet Plane normal manipulator (translucent frame + draggable normal arrow) in Specify mode
/// - Optional CV control hull and dual-color curvature comb (cyan fillet + orange parent extensions)
/// </summary>
public sealed class CurveFilletDisplayConduit : DisplayConduit, IDisposable
{
    public static readonly Color Side1PinkColor = Color.FromArgb(240, 82, 172);
    public static readonly Color Side1PinkMutedColor = Color.FromArgb(145, 75, 115);
    public static readonly Color Side2YellowColor = Color.FromArgb(245, 205, 38);
    public static readonly Color Side2YellowMutedColor = Color.FromArgb(165, 145, 55);
    public static readonly Color FilletPreviewColor = Color.FromArgb(65, 210, 245);
    public static readonly Color ConstructionLineColor = Color.FromArgb(140, 155, 175);
    public static readonly Color PlaneFrameEdgeColor = Color.FromArgb(85, 185, 255);
    public static readonly Color PlaneNormalColor = Color.FromArgb(60, 210, 130);
    public static readonly Color CombFilletColor = Color.FromArgb(40, 220, 245);
    public static readonly Color CombFilletEnvelopeColor = Color.FromArgb(150, 242, 255);
    public static readonly Color CombParentColor = Color.FromArgb(245, 165, 45);
    public static readonly Color CombParentEnvelopeColor = Color.FromArgb(255, 210, 120);

    private readonly DisplayMaterial _planeFrameMaterial;
    private bool _disposed;

    public CurveFilletDefinition? Definition { get; set; }
    public RhinoCurveFilletOutput? Output { get; set; }
    public bool HasLiveDocumentObject { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalObjectId { get; set; } = Guid.Empty;
    public HashSet<Guid> HiddenTrimParentIds { get; } = new();

    public CurveFilletHandleKind HoveredHandle { get; set; } = CurveFilletHandleKind.None;
    public CurveFilletHandleKind ActiveHandle { get; set; } = CurveFilletHandleKind.None;

    public CurveFilletDisplayConduit()
    {
        _planeFrameMaterial = new DisplayMaterial(Color.FromArgb(72, 168, 228), transparency: 0.78)
        {
            Specular = Color.White,
            Shine = 0.2,
            IsTwoSided = true
        };
    }

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        Enabled = false;
        _planeFrameMaterial.Dispose();
    }

    /// <summary>
    /// Computes a consistent world-space arrow length targeting <paramref name="targetPixels"/> on screen,
    /// shared by both drawing and mouse hit-testing.
    /// </summary>
    public static double ComputeHandleWorldLength(
        RhinoViewport viewport,
        Point3d origin,
        double worldHint,
        double targetPixels = 44.0)
    {
        double wpp = ConduitPrimitives.EstimateWorldUnitsPerPixel(
            viewport,
            origin,
            fallbackReferenceLength: System.Math.Max(worldHint, 1.0));
        double screenLen = wpp * targetPixels;
        if (!double.IsFinite(screenLen) || screenLen <= 1e-6)
            return System.Math.Max(worldHint, 0.5);
        return screenLen;
    }

    /// <summary>
    /// Computes the screen-space hit rectangle for the clickable main size badge near the arc midpoint.
    /// Shared by <see cref="DrawOverlay"/> and <see cref="CurveFilletMouseCallback"/>.
    /// </summary>
    public bool TryGetSizeBadgeRect(
        RhinoViewport viewport,
        out RectangleF rect,
        out Point3d anchor,
        out float offsetX,
        out float offsetY,
        out string labelText)
    {
        rect = RectangleF.Empty;
        anchor = Point3d.Unset;
        offsetX = 0f;
        offsetY = 0f;
        labelText = string.Empty;

        if (Definition is not { } def || Output is not { } output || !output.ArcMidPoint.IsValid)
            return false;

        anchor = output.ArcMidPoint;
        labelText = FormatSizeBadgeLabel(def.Parameters);

        Vector3d outward = output.MainSizeHandleDir.IsValid ? output.MainSizeHandleDir : Vector3d.Unset;
        (float nx, float ny) = ProjectOutwardScreenDir(
            viewport,
            anchor,
            outward,
            fallbackX: 0f,
            fallbackY: -1f,
            refLen: System.Math.Max(output.MainSizeHandleLength, 1.0));

        offsetX = nx * 54f;
        offsetY = ny * 38f;

        return ConduitPrimitives.TryComputeContinuityPillRect(
            viewport,
            anchor,
            offsetX,
            offsetY,
            labelText,
            out rect,
            out _,
            minWidth: 68f,
            height: 20f);
    }

    /// <summary>
    /// Computes the screen-space hit rectangle for Side 1 (Pink) or Side 2 (Yellow) continuity pill.
    /// Shared by <see cref="DrawOverlay"/> and <see cref="CurveFilletMouseCallback"/>.
    /// </summary>
    public bool TryGetContinuityPillRect(
        RhinoViewport viewport,
        bool isSide1,
        out RectangleF rect,
        out string labelText,
        out bool passed)
    {
        return TryComputeContinuityPillLayout(
            viewport,
            isSide1,
            out rect,
            out _,
            out _,
            out labelText,
            out passed);
    }

    /// <summary>
    /// Computes the 3D origin and tip of the Fillet Plane normal manipulator arrow when <c>PlaneMode == Specify</c>.
    /// </summary>
    public bool TryGetPlaneNormalArrowSegment(
        RhinoViewport viewport,
        out Point3d origin,
        out Point3d tip,
        out Vector3d unitNormal)
    {
        origin = Point3d.Unset;
        tip = Point3d.Unset;
        unitNormal = Vector3d.Unset;

        if (Definition is not { Parameters.PlaneMode: CurveFilletPlaneMode.Specify } ||
            Output is not { } output ||
            !output.FilletPlane.IsValid)
        {
            return false;
        }

        origin = output.TheoreticalCorner.IsValid ? output.TheoreticalCorner : output.ArcMidPoint;
        if (!origin.IsValid)
            return false;

        unitNormal = output.FilletPlaneNormal;
        if (!unitNormal.IsValid || !unitNormal.Unitize())
            return false;

        double len = ComputeHandleWorldLength(viewport, origin, System.Math.Max(output.MainSizeHandleLength, 1.0), 54.0);
        tip = origin + unitNormal * len;
        return tip.IsValid;
    }

    public static bool EvaluateContinuityPass(
        ContinuityOrder continuity,
        CurveSideContinuityMetrics metrics,
        G2MetricMode g2Metric,
        double modelAbsoluteTolerance)
    {
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);
        if (metrics.PositionError > g0Tol * 2.0)
            return false;

        if (continuity >= ContinuityOrder.G1 && metrics.TangentAngleDeg > 0.1)
            return false;

        if (continuity >= ContinuityOrder.G2)
        {
            bool g2Ok = metrics.CurvatureAbsoluteError <= 1e-4 ||
                        (g2Metric == G2MetricMode.AliasNormalized
                            ? metrics.CurvatureAliasError <= 0.05
                            : metrics.CurvatureRelativeError <= 0.02);
            if (!g2Ok)
                return false;
        }

        if (continuity >= ContinuityOrder.G3 && metrics.CurvatureRateError > 0.05)
            return false;

        return true;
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
                HiddenTrimParentIds.Contains(id))
            {
                e.CullObject = true;
            }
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

            if (Output is not { } output)
                return;

            BoundingBox bbox = BoundingBox.Empty;

            if (output.Curve is not null)
                bbox.Union(output.Curve.GetBoundingBox(false));
            if (output.Side1InputCurve is not null)
                bbox.Union(output.Side1InputCurve.GetBoundingBox(false));
            if (output.Side2InputCurve is not null)
                bbox.Union(output.Side2InputCurve.GetBoundingBox(false));
            if (output.Side1TrimmedPreview is not null)
                bbox.Union(output.Side1TrimmedPreview.GetBoundingBox(false));
            if (output.Side2TrimmedPreview is not null)
                bbox.Union(output.Side2TrimmedPreview.GetBoundingBox(false));

            foreach (var cp in output.ControlPoints)
            {
                if (cp.IsValid)
                    bbox.Union(cp);
            }

            if (output.TheoreticalCorner.IsValid) bbox.Union(output.TheoreticalCorner);
            if (output.ContactPoint1.IsValid) bbox.Union(output.ContactPoint1);
            if (output.ContactPoint2.IsValid) bbox.Union(output.ContactPoint2);
            if (output.ArcMidPoint.IsValid) bbox.Union(output.ArcMidPoint);
            if (output.Side1QuadrantDot.IsValid) bbox.Union(output.Side1QuadrantDot);
            if (output.Side2QuadrantDot.IsValid) bbox.Union(output.Side2QuadrantDot);

            if (Definition is { ShowCurvatureComb: true } def)
            {
                double maxH = ComputeCombMaxHeight(def, output);
                double scale = ResolveCombScale(def, output);
                UnionCombPoints(ref bbox, output.FilletCombPoints, scale, maxH);
                UnionCombPoints(ref bbox, output.Side1CombExtension, scale, maxH);
                UnionCombPoints(ref bbox, output.Side2CombExtension, scale, maxH);
            }

            if (output.MeasuredMinRadiusPoint is { IsValid: true } minPt)
                bbox.Union(minPt);

            if (bbox.IsValid)
            {
                bbox.Inflate(System.Math.Max(bbox.Diagonal.Length * 0.12, 1.0));
                e.IncludeBoundingBox(bbox);
            }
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
            if (Output is not { } output || Definition is not { } def)
                return;

            // 1. Highlight Side 1 (Pink) and Side 2 (Yellow), showing live non-destructive trimmed preview when active.
            DrawParentCurveHighlight(
                e.Display,
                output.Side1InputCurve,
                output.Side1TrimmedPreview,
                isTrimActive: def.TrimSide1 && def.CanTrimSide1 && output.Side1TrimmedPreview is not null,
                primaryColor: Side1PinkColor,
                mutedColor: Side1PinkMutedColor);

            DrawParentCurveHighlight(
                e.Display,
                output.Side2InputCurve,
                output.Side2TrimmedPreview,
                isTrimActive: def.TrimSide2 && def.CanTrimSide2 && output.Side2TrimmedPreview is not null,
                primaryColor: Side2YellowColor,
                mutedColor: Side2YellowMutedColor);

            // 2. Fallback fillet curve preview when live document curve is absent.
            if (!HasLiveDocumentObject && output.Curve is not null)
                e.Display.DrawCurve(output.Curve, FilletPreviewColor, 3);

            // 3. Subtle construction lines from TheoreticalCorner to ContactPoint1 / ContactPoint2.
            if (output.TheoreticalCorner.IsValid)
            {
                if (output.ContactPoint1.IsValid)
                    e.Display.DrawPatternedLine(output.TheoreticalCorner, output.ContactPoint1, ConstructionLineColor, 0x0000F0F0, 1);
                if (output.ContactPoint2.IsValid)
                    e.Display.DrawPatternedLine(output.TheoreticalCorner, output.ContactPoint2, ConstructionLineColor, 0x0000F0F0, 1);
            }

            // 4. Optional CV control hull.
            if (def.ShowControlPolygon && output.ControlPoints.Length > 0)
            {
                ConduitPrimitives.DrawControlHull(
                    e.Display,
                    output.ControlPoints,
                    ConduitPrimitives.DefaultHullColor,
                    ConduitPrimitives.DefaultCvColor);
            }

            // 5. Optional dual-color curvature comb (cyan fillet + orange parent extensions).
            if (def.ShowCurvatureComb)
                DrawCurvatureComb(e.Display, def, output);
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.PostDrawObjects callback.
        }
    }

    protected override void DrawForeground(DrawEventArgs e)
    {
        try
        {
            base.DrawForeground(e);
            if (Output is not { } output || Definition is not { } def)
                return;

            var vp = e.Viewport;

            // 1. Draggable Pink (Side 1) & Yellow (Side 2) Quadrant Dots on the input curves.
            DrawQuadrantDot(
                e.Display,
                vp,
                output.Side1QuadrantDot,
                Side1PinkColor,
                IsHandleHighlighted(CurveFilletHandleKind.Side1QuadrantDot),
                "Side 1 Quadrant (Drag)");

            DrawQuadrantDot(
                e.Display,
                vp,
                output.Side2QuadrantDot,
                Side2YellowColor,
                IsHandleHighlighted(CurveFilletHandleKind.Side2QuadrantDot),
                "Side 2 Quadrant (Drag)");

            // 2. Main Size Handle (arrow from theoretical corner to arc midpoint).
            DrawMainSizeArrow(e.Display, vp, def, output);

            // 3. Fillet Plane 3D Normal Manipulator when PlaneMode == Specify.
            if (def.Parameters.PlaneMode == CurveFilletPlaneMode.Specify)
                DrawFilletPlaneManipulator(e.Display, vp, def, output);

            // 4. Global Minimum Radius highlight marker (when Curvature Comb is visible or Use Minimum Radius alerts).
            var p = def.Parameters;
            bool showMinRAlert = p.SupportsMinimumRadius && p.UseMinimumRadius && (!output.MinRadiusAchieved || output.MinRadiusAdjusted);
            if ((def.ShowCurvatureComb || showMinRAlert) &&
                output.MeasuredMinRadiusPoint is { IsValid: true } minPt &&
                double.IsFinite(output.MeasuredMinRadius) &&
                output.MeasuredMinRadius < 1e7)
            {
                DrawMinRadiusHighlight(e.Display, vp, def, output, minPt);
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.DrawForeground callback.
        }
    }

    private static void DrawMinRadiusHighlight(
        DisplayPipeline display,
        RhinoViewport vp,
        CurveFilletDefinition def,
        RhinoCurveFilletOutput output,
        Point3d minPt)
    {
        if (!minPt.IsValid || !ConduitPrimitives.IsPointInFrontOfNearPlane(vp, minPt))
            return;

        var p = def.Parameters;
        bool failedTarget = p.SupportsMinimumRadius && p.UseMinimumRadius && !output.MinRadiusAchieved;
        bool adjustedTarget = p.SupportsMinimumRadius && p.UseMinimumRadius && output.MinRadiusAdjusted && output.MinRadiusAchieved;

        Color accent = failedTarget
            ? Color.FromArgb(235, 55, 55)
            : (adjustedTarget ? Color.FromArgb(255, 155, 30) : Color.FromArgb(255, 205, 45));
        Color textColor = failedTarget ? Color.White : Color.Black;

        display.DrawPoint(minPt, PointStyle.RoundControlPoint, 9, accent);

        Point3d labelPt = minPt;
        if (output.MeasuredMinRadiusNormal is { IsValid: true } rawNrm)
        {
            Vector3d nrm = rawNrm;
            if (nrm.Unitize())
            {
                double vecLen = ComputeHandleWorldLength(vp, minPt, System.Math.Max(output.MeasuredMinRadius * 0.25, 0.5), 32.0);
                Point3d tip = minPt + nrm * vecLen;
                display.DrawLine(minPt, tip, accent, 3);
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, tip))
                    display.DrawArrowHead(tip, nrm, accent, 12.0, 0.0);
                labelPt = tip + nrm * (vecLen * 0.18);
            }
        }

        string tag = failedTarget
            ? $"MinR={output.MeasuredMinRadius:F2} < {p.MinimumRadius:F2} ✗"
            : (adjustedTarget
                ? $"MinR={output.MeasuredMinRadius:F2} ✓ (Auto FF)"
                : $"MinR={output.MeasuredMinRadius:F2} (t={output.MeasuredMinRadiusT:F2})");

        if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, labelPt))
            display.DrawDot(labelPt, tag, accent, textColor);
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        try
        {
            base.DrawOverlay(e);
            if (Definition is not { } def || Output is not { } output)
                return;

            // 1. Clickable Size Badge for inline numeric entry.
            DrawSizeBadge(e.Display);

            // 2. Clickable S1 / S2 Continuity Pills.
            if (def.ShowContinuityLabels)
            {
                DrawSideContinuityPill(e.Display, isSide1: true);
                DrawSideContinuityPill(e.Display, isSide1: false);
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.DrawOverlay callback.
        }
    }

    private static void DrawParentCurveHighlight(
        DisplayPipeline display,
        Curve inputCurve,
        Curve? trimmedPreview,
        bool isTrimActive,
        Color primaryColor,
        Color mutedColor)
    {
        if (isTrimActive && trimmedPreview is not null && trimmedPreview.IsValid)
        {
            // Show original curve faintly so quadrant dot dragging remains visually grounded,
            // and render the kept/extended trimmed curve boldly.
            if (inputCurve is not null && inputCurve.IsValid)
                display.DrawCurve(inputCurve, mutedColor, 1);
            display.DrawCurve(trimmedPreview, primaryColor, 3);
        }
        else if (inputCurve is not null && inputCurve.IsValid)
        {
            display.DrawCurve(inputCurve, primaryColor, 2);
        }
    }

    private static void DrawQuadrantDot(
        DisplayPipeline display,
        RhinoViewport viewport,
        Point3d dotPt,
        Color baseColor,
        bool isHighlighted,
        string hoverTag)
    {
        if (!dotPt.IsValid || !ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, dotPt))
            return;

        Color fill = isHighlighted ? ConduitPrimitives.HighlightGoldColor : baseColor;
        display.DrawPoint(dotPt, PointStyle.RoundControlPoint, isHighlighted ? 10 : 8, fill);

        if (isHighlighted)
            display.DrawDot(dotPt, hoverTag, ConduitPrimitives.HighlightGoldColor, Color.Black);
    }

    private void DrawMainSizeArrow(
        DisplayPipeline display,
        RhinoViewport viewport,
        CurveFilletDefinition def,
        RhinoCurveFilletOutput output)
    {
        if (!output.ArcMidPoint.IsValid || !output.MainSizeHandleDir.IsValid)
            return;

        Vector3d dir = output.MainSizeHandleDir;
        if (!dir.Unitize())
            return;

        bool hi = IsHandleHighlighted(CurveFilletHandleKind.MainSizeArrow) ||
                  IsHandleHighlighted(CurveFilletHandleKind.MainSizeBadge);

        if (output.TheoreticalCorner.IsValid && output.TheoreticalCorner.DistanceTo(output.ArcMidPoint) > 1e-6)
        {
            Color shaftColor = hi ? ConduitPrimitives.HighlightGoldColor : ConduitPrimitives.AliasBlueArrowColor;
            display.DrawLine(output.TheoreticalCorner, output.ArcMidPoint, shaftColor, hi ? 3 : 2);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, output.TheoreticalCorner))
                display.DrawPoint(output.TheoreticalCorner, PointStyle.Simple, 5, ConstructionLineColor);
        }

        double halfLen = ComputeHandleWorldLength(viewport, output.ArcMidPoint, output.MainSizeHandleLength, 24.0);
        ConduitPrimitives.DrawAliasBlueDoubleArrow(
            display,
            output.ArcMidPoint,
            dir,
            halfLen,
            highlighted: hi,
            drawPositiveArrow: true,
            drawNegativeArrow: true,
            drawCenterDot: true,
            hoverTag: null);
    }

    private void DrawFilletPlaneManipulator(
        DisplayPipeline display,
        RhinoViewport viewport,
        CurveFilletDefinition def,
        RhinoCurveFilletOutput output)
    {
        if (!TryGetPlaneNormalArrowSegment(viewport, out Point3d origin, out Point3d tip, out Vector3d normal))
            return;

        Plane plane = output.FilletPlane;
        double frameHalf = ComputeHandleWorldLength(viewport, origin, System.Math.Max(output.MainSizeHandleLength, 1.0), 34.0);

        Point3d p0 = origin - plane.XAxis * frameHalf - plane.YAxis * frameHalf;
        Point3d p1 = origin + plane.XAxis * frameHalf - plane.YAxis * frameHalf;
        Point3d p2 = origin + plane.XAxis * frameHalf + plane.YAxis * frameHalf;
        Point3d p3 = origin - plane.XAxis * frameHalf + plane.YAxis * frameHalf;

        using var mesh = new Mesh();
        mesh.Vertices.Add(p0);
        mesh.Vertices.Add(p1);
        mesh.Vertices.Add(p2);
        mesh.Vertices.Add(p3);
        mesh.Faces.AddFace(0, 1, 2, 3);
        mesh.Normals.ComputeNormals();
        display.DrawMeshShaded(mesh, _planeFrameMaterial);

        display.DrawPolyline(new[] { p0, p1, p2, p3, p0 }, PlaneFrameEdgeColor, 1);

        bool hi = IsHandleHighlighted(CurveFilletHandleKind.PlaneNormalArrow);
        Color arrowColor = hi ? ConduitPrimitives.HighlightGoldColor : PlaneNormalColor;
        display.DrawLine(origin, tip, arrowColor, hi ? 4 : 3);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, tip))
            display.DrawArrowHead(tip, normal, arrowColor, hi ? 17.0 : 14.0, 0.0);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, origin))
            display.DrawPoint(origin, PointStyle.RoundControlPoint, hi ? 7 : 5, arrowColor);

        if (hi && ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, tip))
        {
            string tag = def.Parameters.IsManipVector ? "Plane Normal [Manip] (Drag)" : "Plane Normal (Drag)";
            display.DrawDot(tip, tag, ConduitPrimitives.HighlightGoldColor, Color.Black);
        }
    }

    private void DrawSizeBadge(DisplayPipeline display)
    {
        if (!TryGetSizeBadgeRect(
                display.Viewport,
                out _,
                out Point3d anchor,
                out float offsetX,
                out float offsetY,
                out string labelText))
        {
            return;
        }

        bool hi = IsHandleHighlighted(CurveFilletHandleKind.MainSizeBadge) ||
                  IsHandleHighlighted(CurveFilletHandleKind.MainSizeArrow);

        ConduitPrimitives.DrawContinuityPillTag(
            display,
            anchor,
            offsetX,
            offsetY,
            labelText,
            accentColor: ConduitPrimitives.AliasBlueArrowColor,
            passed: true,
            highlighted: hi,
            out _,
            minWidth: 68f,
            height: 20f);
    }

    private void DrawSideContinuityPill(DisplayPipeline display, bool isSide1)
    {
        if (!TryComputeContinuityPillLayout(
                display.Viewport,
                isSide1,
                out _,
                out float offsetX,
                out float offsetY,
                out string labelText,
                out bool passed))
        {
            return;
        }

        Point3d anchor = isSide1 ? Output!.ContinuityLabel1Anchor : Output!.ContinuityLabel2Anchor;
        CurveFilletHandleKind kind = isSide1 ? CurveFilletHandleKind.Side1ContinuityPill : CurveFilletHandleKind.Side2ContinuityPill;
        bool highlighted = IsHandleHighlighted(kind);

        ConduitPrimitives.DrawContinuityPillTag(
            display,
            anchor,
            offsetX,
            offsetY,
            labelText,
            accentColor: isSide1 ? Side1PinkColor : Side2YellowColor,
            passed: passed,
            highlighted: highlighted,
            out _,
            minWidth: 74f,
            height: 22f);
    }

    private bool TryComputeContinuityPillLayout(
        RhinoViewport viewport,
        bool isSide1,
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

        if (Definition is not { ShowContinuityLabels: true } def || Output is not { } output)
            return false;

        Point3d anchor = isSide1 ? output.ContinuityLabel1Anchor : output.ContinuityLabel2Anchor;
        if (!anchor.IsValid)
            return false;

        var (c1, c2) = def.Parameters.ResolveSideContinuities();
        ContinuityOrder cont = isSide1 ? c1 : c2;
        CurveSideContinuityMetrics metrics = isSide1 ? output.Metrics.Side1 : output.Metrics.Side2;
        passed = EvaluateContinuityPass(cont, metrics, def.G2Metric, ModelAbsoluteTolerance);

        string sideTag = isSide1 ? "S1" : "S2";
        string mark = passed ? "✓" : "✗";
        labelText = $"{sideTag}: {cont} {mark}";

        Point3d otherAnchor = isSide1 ? output.ContinuityLabel2Anchor : output.ContinuityLabel1Anchor;
        Vector3d outward = otherAnchor.IsValid ? (anchor - otherAnchor) : Vector3d.Unset;
        (float nx, float ny) = ProjectOutwardScreenDir(
            viewport,
            anchor,
            outward,
            fallbackX: isSide1 ? -0.7f : 0.7f,
            fallbackY: -0.7f,
            refLen: System.Math.Max(output.EffectiveOffsetRadius, 1.0));

        offsetX = nx * 46f;
        offsetY = ny * 34f;

        return ConduitPrimitives.TryComputeContinuityPillRect(
            viewport,
            anchor,
            offsetX,
            offsetY,
            labelText,
            out rect,
            out _,
            minWidth: 74f,
            height: 22f);
    }

    private static string FormatSizeBadgeLabel(CurveFilletParameters p)
    {
        if (p.ConstructionType == CurveFilletConstructionType.Chord)
        {
            return p.ChordalType == CurveFilletChordalType.TangentLength
                ? $"TL={p.ChordLength:F2}"
                : $"Ch={p.ChordLength:F2}";
        }

        if (p.SectionType == FilletSectionType.G1Circular)
            return $"R={p.Radius:F2}";
        if (p.SectionType == FilletSectionType.G0Chamfer)
            return $"Off={p.Radius:F2}";

        return p.ResolveEffectiveSpecify() switch
        {
            CurveFilletSpecifyMode.CenterRadius => $"CR={p.CenterRadius:F2}",
            CurveFilletSpecifyMode.Both => $"Off={p.Radius:F2} / CR={p.CenterRadius:F2}",
            _ => $"Off={p.Radius:F2}"
        };
    }

    private static void DrawCurvatureComb(
        DisplayPipeline display,
        CurveFilletDefinition def,
        RhinoCurveFilletOutput output)
    {
        double maxHeight = ComputeCombMaxHeight(def, output);
        double scale = ResolveCombScale(def, output);
        if (scale <= 0.0)
            return;

        DrawCombSegment(display, output.Side1CombExtension, scale, maxHeight, CombParentColor, CombParentEnvelopeColor);
        DrawCombSegment(display, output.FilletCombPoints, scale, maxHeight, CombFilletColor, CombFilletEnvelopeColor);
        DrawCombSegment(display, output.Side2CombExtension, scale, maxHeight, CombParentColor, CombParentEnvelopeColor);
    }

    private static void DrawCombSegment(
        DisplayPipeline display,
        IReadOnlyList<FilletCurvatureCombPoint> points,
        double scale,
        double maxHeight,
        Color spikeColor,
        Color envelopeColor)
    {
        if (points is null || points.Count == 0)
            return;

        var spikes = new List<Line>(points.Count);
        var baseLine = new List<Point3d>(points.Count);
        var envelope = new List<Point3d>(points.Count);

        for (int i = 0; i < points.Count; i++)
        {
            var pt = points[i];
            Point3d pos = RhinoEdgeSampler.ToPoint3d(pt.Position);
            Vector3d nrm = RhinoEdgeSampler.ToVector3d(pt.Normal);
            if (!pos.IsValid || !nrm.Unitize() || !double.IsFinite(pt.Curvature))
                continue;

            double height = System.Math.Min(System.Math.Abs(pt.Curvature) * scale, maxHeight);
            Point3d tip = pos + nrm * height;

            baseLine.Add(pos);
            envelope.Add(tip);
            if (height > 1e-6)
                spikes.Add(new Line(pos, tip));
        }

        if (baseLine.Count >= 2)
            display.DrawPolyline(baseLine, spikeColor, 2);
        if (spikes.Count > 0)
            display.DrawLines(spikes, spikeColor, 1);
        if (envelope.Count >= 2)
            display.DrawPolyline(envelope, envelopeColor, 2);
    }

    private static double ComputeCombMaxHeight(CurveFilletDefinition def, RhinoCurveFilletOutput output)
    {
        double baseSize = System.Math.Max(output.EffectiveOffsetRadius, 0.5);
        double userScale = System.Math.Clamp(def.CombScale, 0.05, 20.0);
        return System.Math.Max(baseSize * 1.15 * userScale, 0.25);
    }

    private static double ResolveCombScale(CurveFilletDefinition def, RhinoCurveFilletOutput output)
    {
        double maxKappa = 0.0;
        ScanMaxKappa(output.FilletCombPoints, ref maxKappa);
        ScanMaxKappa(output.Side1CombExtension, ref maxKappa);
        ScanMaxKappa(output.Side2CombExtension, ref maxKappa);

        if (maxKappa <= 1e-9 || !double.IsFinite(maxKappa))
            return 0.0;

        double baseSize = System.Math.Max(output.EffectiveOffsetRadius, 0.5);
        double userScale = System.Math.Clamp(def.CombScale, 0.05, 20.0);
        return (baseSize * 0.45 * userScale) / maxKappa;
    }

    private static void ScanMaxKappa(IReadOnlyList<FilletCurvatureCombPoint>? points, ref double maxKappa)
    {
        if (points is null)
            return;

        for (int i = 0; i < points.Count; i++)
        {
            double k = System.Math.Abs(points[i].Curvature);
            if (double.IsFinite(k) && k > maxKappa)
                maxKappa = k;
        }
    }

    private static void UnionCombPoints(
        ref BoundingBox bbox,
        IReadOnlyList<FilletCurvatureCombPoint>? points,
        double scale,
        double maxHeight)
    {
        if (points is null || scale <= 0.0)
            return;

        for (int i = 0; i < points.Count; i++)
        {
            Point3d pos = RhinoEdgeSampler.ToPoint3d(points[i].Position);
            Vector3d nrm = RhinoEdgeSampler.ToVector3d(points[i].Normal);
            if (!pos.IsValid || !nrm.Unitize() || !double.IsFinite(points[i].Curvature))
                continue;

            bbox.Union(pos);
            double height = System.Math.Min(System.Math.Abs(points[i].Curvature) * scale, maxHeight);
            Point3d tip = pos + nrm * height;
            if (tip.IsValid)
                bbox.Union(tip);
        }
    }

    private bool IsHandleHighlighted(CurveFilletHandleKind kind)
    {
        if (ActiveHandle != CurveFilletHandleKind.None)
            return ActiveHandle == kind;
        return HoveredHandle == kind;
    }

    private static (float Nx, float Ny) ProjectOutwardScreenDir(
        RhinoViewport viewport,
        Point3d anchorPt,
        Vector3d outward3d,
        float fallbackX,
        float fallbackY,
        double refLen)
    {
        if (outward3d.IsValid && outward3d.Unitize())
        {
            Point2d p0 = viewport.WorldToClient(anchorPt);
            Point2d p1 = viewport.WorldToClient(anchorPt + outward3d * System.Math.Max(refLen * 0.2, 0.25));
            if (p0.IsValid && p1.IsValid)
            {
                float dx = (float)(p1.X - p0.X);
                float dy = (float)(p1.Y - p0.Y);
                float len = (float)System.Math.Sqrt(dx * dx + dy * dy);
                if (len > 2.0f)
                    return (dx / len, dy / len);
            }
        }

        float fbLen = (float)System.Math.Sqrt(fallbackX * fallbackX + fallbackY * fallbackY);
        return fbLen > 1e-4f ? (fallbackX / fbLen, fallbackY / fbLen) : (0f, -1f);
    }
}
