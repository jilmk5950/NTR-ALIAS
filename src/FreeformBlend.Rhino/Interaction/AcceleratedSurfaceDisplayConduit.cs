using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Interactive 3D and 2D HUD handle categories rendered by <see cref="AcceleratedSurfaceDisplayConduit"/>
/// and hit-tested by <see cref="AcceleratedSurfaceMouseCallback"/>.
/// </summary>
public enum AcceleratedSurfaceHandleKind
{
    None = 0,
    ContinuityPill = 1,
    StartFlowBadge = 2,
    EndFlowBadge = 3,
    LengthArrow = 4,
    NormalDistanceArrow = 5,
    FormFactorHandle = 6
}

/// <summary>
/// DisplayConduit for Alias 2026.1-style Accelerated Surface:
/// - Input curve highlight (pink/red 2px) and offset boundary curve (green/cyan 2px)
/// - Yellow self-intersection indicator curve (4px) whenever offset self-intersection is detected
/// - Orange/yellow CV control hull via <see cref="ConduitPrimitives.DrawControlHull"/>
/// - Length arrow (blue Alias arrow, double-ended across 0 when side is flippable)
/// - Normal Distance arrow (green/cyan signed arrow from input midpoint to free edge midpoint)
/// - Form Factor gold slider marker (tooltip shown ONLY on hover/drag)
/// - Clickable Continuity pill (G1/G2/G3) and Start/End Flow badges (hidden on closed loops &amp; drag)
/// </summary>
public sealed class AcceleratedSurfaceDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly Color InputCurveColor = Color.FromArgb(245, 90, 125);
    private static readonly Color OffsetCurveColor = Color.FromArgb(40, 210, 175);
    private static readonly Color SelfIntersectionColor = Color.Yellow;
    private static readonly Color NormalArrowColor = Color.FromArgb(45, 210, 145);
    private static readonly Color FormFactorColor = Color.FromArgb(255, 195, 45);
    private static readonly Color ContinuityAccentColor = Color.FromArgb(40, 185, 255);
    private static readonly Color FlowAccentColor = Color.FromArgb(190, 115, 255);

    private readonly DisplayMaterial _previewMaterial;
    private bool _disposed;

    public AcceleratedSurfaceDefinition? Definition { get; set; }
    public RhinoAcceleratedSurfaceOutput? Output { get; set; }
    public double ModelTolerance { get; set; } = 0.001;
    public bool HasLiveDocumentObjects { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();
    public HashSet<Guid> HiddenTrimParentIds { get; } = new();

    public AcceleratedSurfaceHandleKind HoveredHandle { get; set; } = AcceleratedSurfaceHandleKind.None;
    public AcceleratedSurfaceHandleKind ActiveHandle { get; set; } = AcceleratedSurfaceHandleKind.None;

    public AcceleratedSurfaceDisplayConduit()
    {
        _previewMaterial = new DisplayMaterial(Color.FromArgb(72, 168, 228), transparency: 0.22)
        {
            Specular = Color.White,
            Shine = 0.6,
            IsTwoSided = true
        };
    }

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        Enabled = false;
        _previewMaterial.Dispose();
    }

    public bool TryGetLengthHandleGeometry(
        RhinoViewport viewport,
        out Point3d origin,
        out Vector3d dir,
        out Point3d tip,
        out double arrowLen,
        out bool canFlip)
    {
        origin = Point3d.Unset;
        dir = Vector3d.Unset;
        tip = Point3d.Unset;
        arrowLen = 0.0;
        canFlip = false;

        if (Definition is not { } def || Output is not { } output)
            return false;

        origin = output.InputMidPoint;
        dir = output.OffsetMidDir;
        if (!origin.IsValid || !dir.IsValid || !dir.Unitize())
            return false;

        canFlip = output.CanFlipLengthSide;
        double mag = System.Math.Max(System.Math.Abs(def.Parameters.Length), 0.1);
        double minPxLen = EstimateWorldLengthForPixels(viewport, origin, mag, 34.0);
        arrowLen = System.Math.Max(mag, minPxLen);
        tip = origin + dir * arrowLen;
        return true;
    }

    public bool TryGetNormalDistanceHandleGeometry(
        RhinoViewport viewport,
        out Point3d origin,
        out Vector3d normalDir,
        out Point3d tip,
        out double signedDist)
    {
        origin = Point3d.Unset;
        normalDir = Vector3d.Unset;
        tip = Point3d.Unset;
        signedDist = 0.0;

        if (Definition is not { } def || Output is not { } output)
            return false;

        origin = output.InputMidPoint;
        normalDir = output.InputMidNormal;
        if (!origin.IsValid || !normalDir.IsValid || !normalDir.Unitize())
            return false;

        signedDist = def.Parameters.NormalDistance;
        if (output.FreeEdgeMidPoint.IsValid && output.FreeEdgeMidPoint.DistanceTo(origin) > 1e-4)
        {
            tip = output.FreeEdgeMidPoint;
        }
        else
        {
            double displayOffset = System.Math.Abs(signedDist) > 1e-4
                ? signedDist
                : EstimateWorldLengthForPixels(viewport, origin, 5.0, 28.0);
            tip = origin + normalDir * displayOffset;
        }

        return true;
    }

    public bool TryGetFormFactorHandleGeometry(
        out Point3d trackStart,
        out Point3d trackEnd,
        out Vector3d axis,
        out double spanLength,
        out Point3d markerPt)
    {
        trackStart = Point3d.Unset;
        trackEnd = Point3d.Unset;
        axis = Vector3d.Unset;
        spanLength = 0.0;
        markerPt = Point3d.Unset;

        if (Definition is not { } def || Output is not { } output)
            return false;

        axis = output.FormFactorAxis;
        spanLength = output.FormFactorSpanLength;
        if (!output.FormFactorAnchorOrigin.IsValid || !axis.IsValid || !axis.Unitize() || spanLength <= 1e-4)
            return false;

        trackStart = output.FormFactorAnchorOrigin;
        trackEnd = trackStart + axis * spanLength;
        double frac = (def.Parameters.EffectiveFormFactor - 0.1) / 1.9;
        markerPt = trackStart + axis * (System.Math.Clamp(frac, 0.0, 1.0) * spanLength);
        return true;
    }

    public bool TryGetContinuityPillRect(RhinoViewport viewport, out RectangleF rect, out string label, out bool passed)
    {
        rect = RectangleF.Empty;
        label = string.Empty;
        passed = false;

        if (Definition is not { } def || Output is not { } output || !output.ContinuityPillAnchor.IsValid)
            return false;

        var target = def.Parameters.Continuity;
        label = target.ToString();
        passed = UI.FreeformAcceleratedSurfaceDialog.CheckContinuityPass(
            target, output.CoreResult.WorstContinuityMetrics, ModelTolerance);

        return ConduitPrimitives.TryComputeContinuityPillRect(
            viewport, output.ContinuityPillAnchor, 0f, -26f, label, out rect, out _);
    }

    public bool TryGetFlowBadgeRect(
        RhinoViewport viewport,
        bool isStart,
        out RectangleF rect,
        out string label,
        out Point3d anchor)
    {
        rect = RectangleF.Empty;
        label = string.Empty;
        anchor = Point3d.Unset;

        if (Definition is not { } def || Output is not { } output || output.IsClosedLoop)
            return false;

        anchor = isStart ? output.StartFlowAnchor : output.EndFlowAnchor;
        if (!anchor.IsValid)
            return false;

        var mode = isStart ? def.Parameters.StartFlow : def.Parameters.EndFlow;
        string prefix = isStart ? "S" : "E";
        string shortMode = mode switch
        {
            AcceleratedFlowMode.EdgeAlign => "Align",
            AcceleratedFlowMode.Perpendicular => "Perp",
            _ => "Def"
        };
        label = $"{prefix}: {shortMode}";

        float offsetX = isStart ? -36f : 36f;
        return ConduitPrimitives.TryComputeContinuityPillRect(
            viewport, anchor, offsetX, 24f, label, out rect, out _, minWidth: 66f, height: 20f);
    }

    private static double EstimateWorldLengthForPixels(
        RhinoViewport viewport,
        Point3d origin,
        double worldHint,
        double targetPixels)
    {
        double wpp = ConduitPrimitives.EstimateWorldUnitsPerPixel(
            viewport,
            origin,
            fallbackReferenceLength: System.Math.Max(worldHint, 1.0));
        double len = wpp * targetPixels;
        if (!double.IsFinite(len) || len <= 1e-6)
            return System.Math.Max(worldHint, 0.5);
        return len;
    }

    protected override void ObjectCulling(CullObjectEventArgs e)
    {
        try
        {
            base.ObjectCulling(e);
            if (e.RhinoObject is not null &&
                (HiddenOriginalObjectIds.Contains(e.RhinoObject.Id) || HiddenTrimParentIds.Contains(e.RhinoObject.Id)))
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
            BoundingBox bbox = BoundingBox.Empty;

            if (Output is { } output)
            {
                foreach (var c in output.InputCurves)
                {
                    if (c is not null) bbox.Union(c.GetBoundingBox(false));
                }
                foreach (var c in output.OffsetBoundaryCurves)
                {
                    if (c is not null) bbox.Union(c.GetBoundingBox(false));
                }
                foreach (var c in output.SelfIntersectionCurves)
                {
                    if (c is not null) bbox.Union(c.GetBoundingBox(false));
                }
                foreach (var brep in output.Breps)
                {
                    if (brep is not null) bbox.Union(brep.GetBoundingBox(false));
                }
                foreach (var surf in output.DisplaySurfaces)
                    ConduitPrimitives.UnionControlPoints(ref bbox, surf);

                if (output.InputMidPoint.IsValid) bbox.Union(output.InputMidPoint);
                if (output.FreeEdgeMidPoint.IsValid) bbox.Union(output.FreeEdgeMidPoint);
                if (output.OffsetMidPoint.IsValid) bbox.Union(output.OffsetMidPoint);
                if (output.ContinuityPillAnchor.IsValid) bbox.Union(output.ContinuityPillAnchor);
            }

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

            // 1. Input curve (pink/red 2px) and Offset boundary curve (green/cyan 2px)
            foreach (var c in output.InputCurves)
            {
                if (c is not null && c.IsValid)
                    e.Display.DrawCurve(c, InputCurveColor, 2);
            }

            foreach (var c in output.OffsetBoundaryCurves)
            {
                if (c is not null && c.IsValid)
                    e.Display.DrawCurve(c, OffsetCurveColor, 2);
            }

            // 2. Preview Breps when live document objects are absent or during wireframe drag
            if (IsDraggingWireframe)
            {
                foreach (var brep in output.Breps)
                {
                    if (brep is not null)
                        e.Display.DrawBrepWires(brep, Color.FromArgb(65, 195, 255), 1);
                }
            }
            else if (!HasLiveDocumentObjects)
            {
                foreach (var brep in output.Breps)
                {
                    if (brep is null) continue;
                    e.Display.DrawBrepShaded(brep, _previewMaterial);
                    e.Display.DrawBrepWires(brep, Color.FromArgb(40, 110, 165), 1);
                }
            }

            // 3. Orange/yellow CV control hull
            if (def.ShowControlPolygon)
            {
                foreach (var surf in output.DisplaySurfaces)
                    ConduitPrimitives.DrawControlHull(e.Display, surf, ConduitPrimitives.DefaultHullColor, ConduitPrimitives.DefaultCvColor);
            }

            // 4. Yellow Self-Intersection Indicator Curve (4px) when detected
            if (output.HasSelfIntersection)
            {
                foreach (var c in output.SelfIntersectionCurves)
                {
                    if (c is not null && c.IsValid)
                        e.Display.DrawCurve(c, SelfIntersectionColor, 4);
                }
            }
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
            if (Definition is not { } def || Output is not { } output)
                return;

            var vp = e.Viewport;
            var p = def.Parameters;
            bool isDraggingAny = ActiveHandle != AcceleratedSurfaceHandleKind.None || IsDraggingWireframe;

            // 1. Length arrow (Alias blue; double-ended when side can flip across 0)
            if (TryGetLengthHandleGeometry(vp, out Point3d lenOrigin, out Vector3d lenDir, out Point3d lenTip, out double lenArrowWorld, out bool canFlip))
            {
                bool lenHi = HoveredHandle == AcceleratedSurfaceHandleKind.LengthArrow || ActiveHandle == AcceleratedSurfaceHandleKind.LengthArrow;
                if (canFlip)
                {
                    double half = System.Math.Max(lenArrowWorld * 0.5, EstimateWorldLengthForPixels(vp, lenOrigin, 5.0, 22.0));
                    Point3d center = lenOrigin + lenDir * (half * 0.2);
                    ConduitPrimitives.DrawAliasBlueDoubleArrow(
                        e.Display,
                        center,
                        lenDir,
                        half,
                        highlighted: lenHi,
                        drawPositiveArrow: true,
                        drawNegativeArrow: true,
                        drawCenterDot: true,
                        hoverTag: $"L={p.Length:F2}");
                }
                else
                {
                    Color color = lenHi ? ConduitPrimitives.HighlightGoldColor : ConduitPrimitives.AliasBlueArrowColor;
                    e.Display.DrawLine(lenOrigin, lenTip, color, lenHi ? 3 : 2);
                    if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, lenTip))
                        e.Display.DrawArrowHead(lenTip, lenDir, color, lenHi ? 16.0 : 13.0, 0.0);
                    if (lenHi && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, lenTip))
                        e.Display.DrawDot(lenTip, $"L={p.Length:F2}", ConduitPrimitives.HighlightGoldColor, Color.Black);
                }
            }

            // 2. Normal Distance arrow (green/cyan signed arrow from input midpoint to free edge midpoint)
            if (TryGetNormalDistanceHandleGeometry(vp, out Point3d nOrig, out Vector3d nDir, out Point3d nTip, out double nDist))
            {
                bool nHi = HoveredHandle == AcceleratedSurfaceHandleKind.NormalDistanceArrow || ActiveHandle == AcceleratedSurfaceHandleKind.NormalDistanceArrow;
                Color nColor = nHi ? ConduitPrimitives.HighlightGoldColor : NormalArrowColor;
                e.Display.DrawLine(nOrig, nTip, nColor, nHi ? 3 : 2);
                Vector3d headDir = nDist >= 0.0 ? nDir : -nDir;
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, nTip))
                    e.Display.DrawArrowHead(nTip, headDir, nColor, nHi ? 15.0 : 12.5, 0.0);
                if (nHi && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, nTip))
                    e.Display.DrawDot(nTip, $"N={p.NormalDistance:F2}", ConduitPrimitives.HighlightGoldColor, Color.Black);
            }

            // 3. Form Factor gold slider marker (tooltip shown ONLY on hover/drag)
            if (TryGetFormFactorHandleGeometry(out Point3d ffStart, out Point3d ffEnd, out _, out _, out Point3d ffMarker))
            {
                bool ffHi = HoveredHandle == AcceleratedSurfaceHandleKind.FormFactorHandle || ActiveHandle == AcceleratedSurfaceHandleKind.FormFactorHandle;
                Color ffColor = ffHi ? ConduitPrimitives.HighlightGoldColor : FormFactorColor;
                e.Display.DrawLine(ffStart, ffEnd, Color.FromArgb(160, ffColor), ffHi ? 3 : 2);
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, ffMarker))
                {
                    e.Display.DrawPoint(ffMarker, PointStyle.RoundControlPoint, ffHi ? 9 : 7, ffColor);
                    if (ffHi)
                        e.Display.DrawDot(ffMarker, $"FF={p.EffectiveFormFactor:F2}", ConduitPrimitives.HighlightGoldColor, Color.Black);
                }
            }

            // 4. Clickable Continuity pill (G1/G2/G3) with pass/fail status bar
            if (TryGetContinuityPillRect(vp, out _, out string contLabel, out bool contPassed))
            {
                bool cHi = HoveredHandle == AcceleratedSurfaceHandleKind.ContinuityPill || ActiveHandle == AcceleratedSurfaceHandleKind.ContinuityPill;
                ConduitPrimitives.DrawContinuityPillTag(
                    e.Display,
                    output.ContinuityPillAnchor,
                    0f,
                    -26f,
                    contLabel,
                    ContinuityAccentColor,
                    contPassed,
                    cHi,
                    out _);
            }

            // 5. Clickable Start/End Flow badges (hidden on closed loops and during active drag)
            if (!output.IsClosedLoop && !isDraggingAny)
            {
                if (TryGetFlowBadgeRect(vp, isStart: true, out _, out string sLabel, out Point3d sAnchor))
                {
                    bool sHi = HoveredHandle == AcceleratedSurfaceHandleKind.StartFlowBadge;
                    ConduitPrimitives.DrawContinuityPillTag(
                        e.Display, sAnchor, -36f, 24f, sLabel, FlowAccentColor, passed: true, sHi, out _, minWidth: 66f, height: 20f);
                }

                if (TryGetFlowBadgeRect(vp, isStart: false, out _, out string eLabel, out Point3d eAnchor))
                {
                    bool eHi = HoveredHandle == AcceleratedSurfaceHandleKind.EndFlowBadge;
                    ConduitPrimitives.DrawContinuityPillTag(
                        e.Display, eAnchor, 36f, 24f, eLabel, FlowAccentColor, passed: true, eHi, out _, minWidth: 66f, height: 20f);
                }
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.DrawForeground callback.
        }
    }
}
