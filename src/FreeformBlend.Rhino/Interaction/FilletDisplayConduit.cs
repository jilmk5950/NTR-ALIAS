using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Interactive 3D/2D handle categories rendered by <see cref="FilletDisplayConduit"/>
/// and hit-tested by <see cref="FilletMouseCallback"/>.
/// </summary>
public enum FilletHandleKind
{
    None = 0,
    Side1QuadrantArrow = 1,
    Side2QuadrantArrow = 2,
    MainSizeArrow = 3,
    RangeStartArrow = 4,
    RangeEndArrow = 5,
    CombPositionDot = 6,
    VariableStationDot = 7,
    VariableStationSize = 8,
    Side1ContinuityPill = 9,
    Side2ContinuityPill = 10,
    StartFlowBadge = 11,
    EndFlowBadge = 12
}

/// <summary>
/// Identifies a specific viewport handle (and 0-based station index for Variable Fillet handles).
/// </summary>
public readonly record struct FilletHandleHit(FilletHandleKind Kind, int StationIndex = -1)
{
    public static readonly FilletHandleHit None = new(FilletHandleKind.None, -1);
    public bool IsNone => Kind == FilletHandleKind.None;
}

/// <summary>
/// DisplayConduit for Alias 2026-style Surface Fillet:
/// - Pink Set 1 and Yellow Set 2 face boundary &amp; contact rail highlights
/// - Clickable Pink / Yellow 3D quadrant normal flip arrows (live in Create &amp; Query Edit)
/// - Midpoint main size handle (constant fillet) or blue spine + per-station dots &amp; size handles (Variable Fillets)
/// - Modify Range Start / End blue arrows along the spine
/// - Optional CV control hull, clickable G0–G3 continuity pills, and Alias 2025.1 Cross-Section Curvature Comb
/// </summary>
public sealed class FilletDisplayConduit : DisplayConduit, IDisposable
{
    public static readonly Color Side1PinkColor = Color.FromArgb(240, 82, 172);
    public static readonly Color Side1PinkDarkColor = Color.FromArgb(180, 42, 120);
    public static readonly Color Side2YellowColor = Color.FromArgb(245, 205, 38);
    public static readonly Color Side2YellowDarkColor = Color.FromArgb(180, 145, 16);
    public static readonly Color SpineBlueColor = Color.FromArgb(28, 128, 255);
    public static readonly Color SpineMutedColor = Color.FromArgb(95, 140, 195);
    public static readonly Color CombFilletColor = Color.FromArgb(40, 220, 245);
    public static readonly Color CombFilletEnvelopeColor = Color.FromArgb(150, 242, 255);
    public static readonly Color CombParentColor = Color.FromArgb(245, 165, 45);
    public static readonly Color CombParentEnvelopeColor = Color.FromArgb(255, 210, 120);

    private readonly DisplayMaterial _previewMaterial;
    private bool _disposed;

    public FilletDefinition? Definition { get; set; }
    public RhinoFilletOutput? Output { get; set; }
    public bool HasLiveDocumentObject { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalObjectId { get; set; } = Guid.Empty;
    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();
    public HashSet<Guid> HiddenTrimParentIds { get; } = new();

    public IReadOnlyList<Curve>? Set1BoundaryCurves { get; set; }
    public IReadOnlyList<Curve>? Set2BoundaryCurves { get; set; }

    public FilletHandleHit HoveredHandle { get; set; } = FilletHandleHit.None;
    public FilletHandleHit ActiveHandle { get; set; } = FilletHandleHit.None;

    /// <summary>Optional preview point shown when hovering the blue spine in Variable Fillets mode.</summary>
    public Point3d? HoverSpinePreviewPoint { get; set; }

    public FilletDisplayConduit()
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

    /// <summary>
    /// Computes a consistent world-space arrow length targeting <paramref name="targetPixels"/> on screen,
    /// shared by both drawing and mouse hit-testing so clicks match rendered handles.
    /// </summary>
    public static double ComputeHandleWorldLength(
        RhinoViewport viewport,
        Point3d origin,
        double worldHint,
        double targetPixels = 42.0)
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
    /// Computes the screen-space hit rectangle for a clickable 3D Flow Control badge
    /// (Start, End, or User Defined interior junction). Shared by <see cref="DrawOverlay"/>
    /// and <see cref="FilletMouseCallback"/>.
    /// </summary>
    public bool TryGetFlowBadgeRect(
        RhinoViewport viewport,
        FilletHandleKind kind,
        int junctionIndex,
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

        if (Definition is not { } def || Output is not { } output || output.IsClosedLoop)
            return false;

        var p = def.Parameters;
        Vector3d outward = Vector3d.Unset;
        float fallbackX = 0f;
        float fallbackY = -0.85f;

        if (kind == FilletHandleKind.StartFlowBadge)
        {
            anchor = output.StartFlowAnchor;
            outward = output.RangeStartInwardDir.IsValid ? -output.RangeStartInwardDir : Vector3d.Unset;
            labelText = $"Start: {FormatFlowModeShort(p.StartFlow)}";
            fallbackX = -0.65f;
        }
        else if (kind == FilletHandleKind.EndFlowBadge)
        {
            anchor = output.EndFlowAnchor;
            outward = output.RangeEndInwardDir.IsValid ? -output.RangeEndInwardDir : Vector3d.Unset;
            labelText = $"End: {FormatFlowModeShort(p.EndFlow)}";
            fallbackX = 0.65f;
        }
        else
        {
            return false;
        }

        if (!anchor.IsValid)
            return false;

        (float nx, float ny) = ProjectOutwardScreenDir(
            viewport,
            anchor,
            outward,
            fallbackX: fallbackX,
            fallbackY: fallbackY,
            refLen: System.Math.Max(p.Size, 1.0));

        offsetX = nx * 44f;
        offsetY = ny * 30f;

        return ConduitPrimitives.TryComputeContinuityPillRect(
            viewport,
            anchor,
            offsetX,
            offsetY,
            labelText,
            out rect,
            out _,
            minWidth: 82f,
            height: 20f);
    }

    /// <summary>
    /// Computes the shared 3D geometry of a Variable Fillet station's radius/size double-arrow handle
    /// (offset slightly outward along <see cref="VariableStationAnchor.SizeDirection"/> so it stays
    /// visually and physically separated from the blue U-slider dot on the spine).
    /// Shared by <see cref="DrawForeground"/>, <see cref="DrawOverlay"/>, and <see cref="FilletMouseCallback"/>.
    /// </summary>
    public static bool TryGetVariableSizeHandleSegment(
        RhinoViewport vp,
        VariableStationAnchor st,
        out Point3d handleCenter,
        out Point3d pNeg,
        out Point3d pPos,
        out Vector3d unitDir,
        out double halfLen)
    {
        handleCenter = Point3d.Unset;
        pNeg = Point3d.Unset;
        pPos = Point3d.Unset;
        unitDir = Vector3d.Unset;
        halfLen = 0.0;

        if (!st.ArcMidPoint.IsValid || !st.SizeDirection.IsValid)
            return false;

        unitDir = st.SizeDirection;
        if (!unitDir.Unitize())
            return false;

        halfLen = ComputeHandleWorldLength(vp, st.ArcMidPoint, st.Size * 0.35, 20.0);
        // Lift the double-arrow cleanly off the spine/arc midpoint so the U-slider dot and radius handle never collide.
        handleCenter = st.ArcMidPoint + unitDir * (halfLen * 1.25);
        pNeg = handleCenter - unitDir * halfLen;
        pPos = handleCenter + unitDir * halfLen;
        return true;
    }

    private readonly record struct VariableStationPillLayout(
        int StationIndex,
        Point3d WorldAnchor,
        float OffsetX,
        float OffsetY,
        RectangleF Rect,
        string LabelText);

    /// <summary>
    /// Hit-tests the 2D HUD pills of Variable Fillet stations so clicking a pill opens inline size entry
    /// and right-clicking removes an interior station.
    /// </summary>
    public bool TryHitTestVariableStationPill(RhinoViewport viewport, double screenX, double screenY, out int stationIndex)
    {
        stationIndex = -1;
        if (!TryComputeVariableStationPillLayouts(viewport, out var layouts))
            return false;

        for (int i = 0; i < layouts.Count; i++)
        {
            if (layouts[i].Rect.Contains((float)screenX, (float)screenY))
            {
                stationIndex = layouts[i].StationIndex;
                return true;
            }
        }

        return false;
    }

    private bool TryComputeVariableStationPillLayouts(
        RhinoViewport viewport,
        out List<VariableStationPillLayout> layouts)
    {
        layouts = new List<VariableStationPillLayout>();
        if (Definition is not { Parameters.VariableFillets: true } def ||
            Output is not { VariableStationAnchors.Count: > 0 } output)
        {
            return false;
        }

        // Seed occupied 2D regions with Flow Control badges and Continuity pills so variable station
        // pills (especially U=0.00 and U=1.00) automatically dodge Start/End badges and never overlap.
        var occupied = new List<RectangleF>(8 + output.VariableStationAnchors.Count);
        if (!output.IsClosedLoop)
        {
            if (TryGetFlowBadgeRect(viewport, FilletHandleKind.StartFlowBadge, -1, out RectangleF rs, out _, out _, out _, out _))
                occupied.Add(rs);
            if (TryGetFlowBadgeRect(viewport, FilletHandleKind.EndFlowBadge, -1, out RectangleF re, out _, out _, out _, out _))
                occupied.Add(re);
        }
        if (def.ShowContinuityLabels)
        {
            if (TryGetContinuityPillRect(viewport, isSide1: true, out RectangleF rc1, out _, out _))
                occupied.Add(rc1);
            if (TryGetContinuityPillRect(viewport, isSide1: false, out RectangleF rc2, out _, out _))
                occupied.Add(rc2);
        }

        string sizePrefix = def.Parameters.ConstructionType == FilletConstructionType.Radius ? "R " : "Sz ";
        const float pillHeight = 20f;
        const float pillMinWidth = 86f;
        const float pad = 5f;

        static bool OverlapsAny(RectangleF candidate, List<RectangleF> rects, float margin)
        {
            RectangleF inflated = RectangleF.Inflate(candidate, margin, margin);
            for (int i = 0; i < rects.Count; i++)
            {
                if (inflated.IntersectsWith(rects[i]))
                    return true;
            }
            return false;
        }

        // Also keep pills clear of the spine station dots themselves in 2D screen space.
        foreach (var st in output.VariableStationAnchors)
        {
            if (st.SpinePoint.IsValid && ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, st.SpinePoint))
            {
                Point2d sp = viewport.WorldToClient(st.SpinePoint);
                if (sp.IsValid)
                    occupied.Add(new RectangleF((float)sp.X - 10f, (float)sp.Y - 10f, 20f, 20f));
            }
        }

        foreach (var st in output.VariableStationAnchors)
        {
            bool hasHandle = TryGetVariableSizeHandleSegment(viewport, st, out Point3d handleCenter, out _, out Point3d pPos, out Vector3d unitDir, out _);
            Point3d anchor = hasHandle ? pPos : (st.ArcMidPoint.IsValid ? st.ArcMidPoint : st.SpinePoint);
            if (!anchor.IsValid || !ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, anchor))
                continue;

            bool highlighted = IsHandleHighlighted(FilletHandleKind.VariableStationDot, st.StationIndex) ||
                               IsHandleHighlighted(FilletHandleKind.VariableStationSize, st.StationIndex);
            string sizeFmt = st.Size < 10.0 || highlighted ? $"{st.Size:F2}" : $"{st.Size:F1}";
            string label = $"U={st.ParamU:F2} | {sizePrefix}{sizeFmt}";

            (float nx, float ny) = ProjectOutwardScreenDir(
                viewport,
                anchor,
                hasHandle ? unitDir : st.SizeDirection,
                fallbackX: 0f,
                fallbackY: -1f,
                refLen: System.Math.Max(st.Size * 0.5, 1.0));

            // Perpendicular screen vector for dodging Start/End badges or tight neighboring stations.
            float px = -ny;
            float py = nx;

            (float ox, float oy)[] candidates =
            {
                (nx * 30f, ny * 24f),
                (nx * 36f + px * 32f, ny * 28f + py * 24f),
                (nx * 36f - px * 32f, ny * 28f - py * 24f),
                (nx * 56f, ny * 46f),
                (-nx * 34f, -ny * 28f),
                (px * 52f, py * 34f),
                (-px * 52f, -py * 34f),
                (0f, -44f),
                (0f, 44f),
                (nx * 46f + px * 58f, ny * 38f + py * 44f),
                (nx * 46f - px * 58f, ny * 38f - py * 44f),
                (0f, -70f),
                (0f, 70f)
            };

            RectangleF chosenRect = RectangleF.Empty;
            float chosenOx = candidates[0].ox;
            float chosenOy = candidates[0].oy;
            bool found = false;

            for (int c = 0; c < candidates.Length; c++)
            {
                if (!ConduitPrimitives.TryComputeContinuityPillRect(
                        viewport,
                        anchor,
                        candidates[c].ox,
                        candidates[c].oy,
                        label,
                        out RectangleF candRect,
                        out _,
                        minWidth: pillMinWidth,
                        height: pillHeight))
                {
                    continue;
                }

                if (!found)
                {
                    chosenRect = candRect;
                    chosenOx = candidates[c].ox;
                    chosenOy = candidates[c].oy;
                }

                if (!OverlapsAny(candRect, occupied, pad))
                {
                    chosenRect = candRect;
                    chosenOx = candidates[c].ox;
                    chosenOy = candidates[c].oy;
                    found = true;
                    break;
                }
            }

            if (chosenRect.IsEmpty)
                continue;

            occupied.Add(chosenRect);
            layouts.Add(new VariableStationPillLayout(
                st.StationIndex,
                anchor,
                chosenOx,
                chosenOy,
                chosenRect,
                label));
        }

        return layouts.Count > 0;
    }

    private static string FormatFlowModeShort(EdgeAlignMode mode) => mode switch
    {
        EdgeAlignMode.Default => "Default",
        EdgeAlignMode.Edge => "Edge Align",
        EdgeAlignMode.ConnectEnds => "Connect",
        EdgeAlignMode.Extend => "Extend",
        EdgeAlignMode.Perpendicular => "Perpendicular",
        _ => "Default"
    };

    /// <summary>
    /// Computes the screen-space hit rectangle for Side 1 (Pink) or Side 2 (Yellow) continuity pill.
    /// Shared by <see cref="DrawOverlay"/> and <see cref="FilletMouseCallback"/>.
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

        if (Definition is not { ShowContinuityLabels: true } def ||
            Output is not { SolveResult: { } res } output)
        {
            return false;
        }

        Point3d anchor = isSide1 ? output.ContinuityLabel1Anchor : output.ContinuityLabel2Anchor;
        if (!anchor.IsValid)
            return false;

        var (c1, c2) = def.Parameters.ResolveSideContinuities();
        ContinuityOrder cont = isSide1 ? c1 : c2;
        BoundaryContinuityMetrics metrics = isSide1 ? res.Side1Metrics : res.Side2Metrics;
        passed = EvaluateContinuityPass(cont, metrics, def.G2Metric, ModelAbsoluteTolerance);

        string sideTag = isSide1 ? "S1" : "S2";
        string mark = passed ? "✓" : "✗";
        labelText = $"{sideTag}: {cont} {mark}";

        // Push pill slightly outward in screen space away from the opposite rail so the two pills stay clear.
        Point3d otherAnchor = isSide1 ? output.ContinuityLabel2Anchor : output.ContinuityLabel1Anchor;
        Vector3d outward = otherAnchor.IsValid ? (anchor - otherAnchor) : Vector3d.Unset;
        (float nx, float ny) = ProjectOutwardScreenDir(
            viewport,
            anchor,
            outward,
            fallbackX: isSide1 ? -0.7f : 0.7f,
            fallbackY: -0.7f,
            refLen: System.Math.Max(def.Parameters.Size, 1.0));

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

    public static bool EvaluateContinuityPass(
        ContinuityOrder continuity,
        BoundaryContinuityMetrics metrics,
        G2MetricMode g2Metric,
        double modelAbsoluteTolerance)
    {
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);
        if (metrics.MaxPositionError > g0Tol * 2.0)
            return false;

        if (continuity >= ContinuityOrder.G1 && metrics.MaxTangentAngleDeg > 0.1)
            return false;

        if (continuity >= ContinuityOrder.G2)
        {
            bool g2Ok = metrics.MaxCurvatureAbsoluteError <= 1e-4 ||
                        (g2Metric == G2MetricMode.AliasNormalized
                            ? metrics.MaxCurvatureAliasError <= 0.05
                            : metrics.MaxCurvatureRelativeError <= 0.02);
            if (!g2Ok)
                return false;
        }

        if (continuity >= ContinuityOrder.G3 && metrics.MaxCurvatureRateError > 0.05)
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
                HiddenOriginalObjectIds.Contains(id) ||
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

            BoundingBox bbox = BoundingBox.Empty;

            if (Set1BoundaryCurves is not null)
            {
                foreach (var crv in Set1BoundaryCurves)
                {
                    if (crv is not null)
                        bbox.Union(crv.GetBoundingBox(false));
                }
            }

            if (Set2BoundaryCurves is not null)
            {
                foreach (var crv in Set2BoundaryCurves)
                {
                    if (crv is not null)
                        bbox.Union(crv.GetBoundingBox(false));
                }
            }

            if (Output is { } output)
            {
                foreach (var b in output.Breps)
                {
                    if (b is not null)
                        bbox.Union(b.GetBoundingBox(false));
                }

                ConduitPrimitives.UnionControlPoints(ref bbox, output.SolveResult.Surface);

                if (output.SpineCurve is not null)
                    bbox.Union(output.SpineCurve.GetBoundingBox(false));
                if (output.FullSpineCurve is not null)
                    bbox.Union(output.FullSpineCurve.GetBoundingBox(false));
                if (output.ContactCurve1 is not null)
                    bbox.Union(output.ContactCurve1.GetBoundingBox(false));
                if (output.ContactCurve2 is not null)
                    bbox.Union(output.ContactCurve2.GetBoundingBox(false));

                UnionArrowPoint(ref bbox, output.Side1ArrowOrigin, output.Side1ArrowDir, output.Side1ArrowLength);
                UnionArrowPoint(ref bbox, output.Side2ArrowOrigin, output.Side2ArrowDir, output.Side2ArrowLength);
                UnionArrowPoint(ref bbox, output.MainSizeHandleOrigin, output.MainSizeHandleDir, output.MainSizeHandleLength);

                if (output.RangeStartPoint.IsValid)
                    bbox.Union(output.RangeStartPoint);
                if (output.RangeEndPoint.IsValid)
                    bbox.Union(output.RangeEndPoint);
                if (output.CombPositionPoint.IsValid)
                    bbox.Union(output.CombPositionPoint);

                foreach (var st in output.VariableStationAnchors)
                {
                    if (st.SpinePoint.IsValid) bbox.Union(st.SpinePoint);
                    if (st.ArcMidPoint.IsValid) bbox.Union(st.ArcMidPoint);
                    UnionArrowPoint(ref bbox, st.ArcMidPoint, st.SizeDirection, System.Math.Max(st.Size * 0.9, 2.0));
                }

                if (Definition is { ShowCurvatureComb: true } def)
                {
                    double refHeight = ComputeCombMaxHeight(def, output);
                    double scale = ResolveCombScale(def, output, refHeight);
                    foreach (var comb in output.CrossSectionCombs)
                    {
                        UnionCombPoints(ref bbox, comb.FilletPoints, scale, refHeight);
                        UnionCombPoints(ref bbox, comb.Side1Extension, scale, refHeight);
                        UnionCombPoints(ref bbox, comb.Side2Extension, scale, refHeight);
                    }
                }

                if (output.SolveResult.MeasuredMinRadiusPoint is { } minPtVec)
                    bbox.Union(RhinoEdgeSampler.ToPoint3d(minPtVec));
            }

            if (bbox.IsValid)
            {
                bbox.Inflate(System.Math.Max(bbox.Diagonal.Length * 0.08, 1.0));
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

            // 1. Highlight Set 1 (Pink) and Set 2 (Yellow) face boundaries.
            if (Set1BoundaryCurves is not null)
            {
                foreach (var crv in Set1BoundaryCurves)
                {
                    if (crv is not null)
                        e.Display.DrawCurve(crv, Side1PinkColor, 2);
                }
            }

            if (Set2BoundaryCurves is not null)
            {
                foreach (var crv in Set2BoundaryCurves)
                {
                    if (crv is not null)
                        e.Display.DrawCurve(crv, Side2YellowColor, 2);
                }
            }

            if (Output is not { } output || Definition is not { } def)
                return;

            // 2. Fallback shaded/wireframe fillet preview when live document object is absent or wireframe-dragging.
            if (output.Breps.Count > 0)
            {
                if (IsDraggingWireframe)
                {
                    foreach (var b in output.Breps)
                        e.Display.DrawBrepWires(b, Color.FromArgb(65, 195, 255), 1);
                }
                else if (!HasLiveDocumentObject)
                {
                    foreach (var b in output.Breps)
                    {
                        e.Display.DrawBrepShaded(b, _previewMaterial);
                        e.Display.DrawBrepWires(b, Color.FromArgb(40, 110, 165), 1);
                    }
                }
            }

            // 3. Highlight contact rails in Set 1 Pink and Set 2 Yellow.
            if (output.ContactCurve1 is not null)
                e.Display.DrawCurve(output.ContactCurve1, Side1PinkColor, 3);
            if (output.ContactCurve2 is not null)
                e.Display.DrawCurve(output.ContactCurve2, Side2YellowColor, 3);

            // 4. Optional CV control hull (opaque pass with depth testing for unoccluded front CVs;
            //    a translucent X-ray pass is drawn in DrawOverlay so occluded CVs remain cleanly visible).
            if (def.ShowControlPolygon)
            {
                DrawFilletControlHull(
                    e.Display,
                    output,
                    ConduitPrimitives.DefaultHullColor,
                    ConduitPrimitives.DefaultCvColor);
            }

            // 5. Alias 2025.1 Cross-Section Curvature Comb (fillet + parent surface extensions).
            if (def.ShowCurvatureComb)
                DrawCrossSectionCurvatureComb(e.Display, def, output);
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
            var p = def.Parameters;

            // 1. Clickable Pink (Side 1) and Yellow (Side 2) 3D quadrant normal flip arrows.
            DrawQuadrantArrow(
                e.Display,
                vp,
                output.Side1ArrowOrigin,
                output.Side1ArrowDir,
                output.Side1ArrowLength,
                Side1PinkColor,
                isHighlighted: IsHandleHighlighted(FilletHandleKind.Side1QuadrantArrow),
                hoverTag: "Flip Side 1 Normal");

            DrawQuadrantArrow(
                e.Display,
                vp,
                output.Side2ArrowOrigin,
                output.Side2ArrowDir,
                output.Side2ArrowLength,
                Side2YellowColor,
                isHighlighted: IsHandleHighlighted(FilletHandleKind.Side2QuadrantArrow),
                hoverTag: "Flip Side 2 Normal");

            // 2. Spine & size handles (Variable Fillets vs Constant Fillet).
            if (p.VariableFillets)
            {
                if (output.FullSpineCurve is not null && p.ModifyRange)
                    e.Display.DrawCurve(output.FullSpineCurve, SpineMutedColor, 1);
                if (output.SpineCurve is not null)
                    e.Display.DrawCurve(output.SpineCurve, SpineBlueColor, 3);

                if (HoverSpinePreviewPoint is { IsValid: true } hoverPt &&
                    ConduitPrimitives.IsPointInFrontOfNearPlane(vp, hoverPt))
                {
                    e.Display.DrawPoint(hoverPt, PointStyle.RoundControlPoint, 7, Color.FromArgb(110, 225, 255));
                    e.Display.DrawDot(hoverPt, "+ Add Station", SpineBlueColor, Color.White);
                }

                foreach (var st in output.VariableStationAnchors)
                {
                    bool dotHi = IsHandleHighlighted(FilletHandleKind.VariableStationDot, st.StationIndex);
                    bool sizeHi = IsHandleHighlighted(FilletHandleKind.VariableStationSize, st.StationIndex);
                    bool anyHi = dotHi || sizeHi;

                    // Subtle cross-section ribbon tying Contact1 <-> ArcMidPoint <-> Contact2 at this station.
                    if (st.Contact1Point.IsValid && st.ArcMidPoint.IsValid && st.Contact2Point.IsValid)
                    {
                        Color secColor = anyHi ? ConduitPrimitives.HighlightGoldColor : Color.FromArgb(145, 195, 255);
                        int secWidth = anyHi ? 2 : 1;
                        e.Display.DrawLine(st.Contact1Point, st.ArcMidPoint, secColor, secWidth);
                        e.Display.DrawLine(st.ArcMidPoint, st.Contact2Point, secColor, secWidth);
                    }

                    if (st.SpinePoint.IsValid && st.ArcMidPoint.IsValid &&
                        st.SpinePoint.DistanceTo(st.ArcMidPoint) > 1e-4)
                    {
                        Color linkColor = anyHi ? ConduitPrimitives.HighlightGoldColor : Color.FromArgb(120, 175, 255);
                        e.Display.DrawLine(st.SpinePoint, st.ArcMidPoint, linkColor, anyHi ? 2 : 1);
                    }

                    // Station U-slider dot on the blue spine (text labels are rendered collision-free in DrawOverlay).
                    if (st.SpinePoint.IsValid && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, st.SpinePoint))
                    {
                        e.Display.DrawPoint(
                            st.SpinePoint,
                            PointStyle.RoundControlPoint,
                            dotHi ? 8 : 6,
                            dotHi ? ConduitPrimitives.HighlightGoldColor : SpineBlueColor);
                    }

                    // Offset radius/size double-arrow handle connected via a crisp stem to ArcMidPoint.
                    if (TryGetVariableSizeHandleSegment(vp, st, out Point3d handleCenter, out Point3d pNeg, out _, out Vector3d dir, out double halfLen))
                    {
                        Color stemColor = sizeHi ? ConduitPrimitives.HighlightGoldColor : Color.FromArgb(150, SpineBlueColor);
                        e.Display.DrawLine(st.ArcMidPoint, pNeg, stemColor, sizeHi ? 2 : 1);

                        ConduitPrimitives.DrawAliasDoubleArrow(
                            e.Display,
                            handleCenter,
                            dir,
                            halfLen,
                            highlighted: sizeHi,
                            arrowColor: SpineBlueColor,
                            shaftColor: ConduitPrimitives.AliasBlueShaftColor,
                            drawPositiveArrow: true,
                            drawNegativeArrow: true,
                            drawCenterDot: true,
                            hoverTag: null);
                    }
                }
            }
            else
            {
                if (p.ModifyRange && output.FullSpineCurve is not null)
                    e.Display.DrawCurve(output.FullSpineCurve, SpineMutedColor, 1);

                if (output.MainSizeHandleOrigin.IsValid && output.MainSizeHandleDir.IsValid)
                {
                    Vector3d dir = output.MainSizeHandleDir;
                    if (dir.Unitize())
                    {
                        bool hi = IsHandleHighlighted(FilletHandleKind.MainSizeArrow);
                        double halfLen = ComputeHandleWorldLength(vp, output.MainSizeHandleOrigin, output.MainSizeHandleLength, 26.0);
                        ConduitPrimitives.DrawAliasBlueDoubleArrow(
                            e.Display,
                            output.MainSizeHandleOrigin,
                            dir,
                            halfLen,
                            highlighted: hi,
                            drawPositiveArrow: true,
                            drawNegativeArrow: true,
                            drawCenterDot: true,
                            hoverTag: $"Size {p.Size:F2}");
                    }
                }
            }

            // 3. Modify Range Start / End blue arrows (hidden on closed periodic loops).
            if (p.ModifyRange && !output.IsClosedLoop)
            {
                if (output.RangeStartPoint.IsValid && output.RangeStartInwardDir.IsValid)
                {
                    bool hi = IsHandleHighlighted(FilletHandleKind.RangeStartArrow);
                    double len = ComputeHandleWorldLength(vp, output.RangeStartPoint, output.SpineLength * 0.1, 28.0);
                    ConduitPrimitives.DrawAliasBlueDoubleArrow(
                        e.Display,
                        output.RangeStartPoint,
                        output.RangeStartInwardDir,
                        len,
                        highlighted: hi,
                        drawPositiveArrow: true,
                        drawNegativeArrow: p.RangeStart > 0.005,
                        drawCenterDot: true,
                        hoverTag: $"Start {p.RangeStart:F2}");
                }

                if (output.RangeEndPoint.IsValid && output.RangeEndInwardDir.IsValid)
                {
                    bool hi = IsHandleHighlighted(FilletHandleKind.RangeEndArrow);
                    double len = ComputeHandleWorldLength(vp, output.RangeEndPoint, output.SpineLength * 0.1, 28.0);
                    ConduitPrimitives.DrawAliasBlueDoubleArrow(
                        e.Display,
                        output.RangeEndPoint,
                        output.RangeEndInwardDir,
                        len,
                        highlighted: hi,
                        drawPositiveArrow: true,
                        drawNegativeArrow: p.RangeEnd < 0.995,
                        drawCenterDot: true,
                        hoverTag: $"End {p.RangeEnd:F2}");
                }
            }

            // 4. Draggable Curvature Comb U-position dot along the spine (when displaying single comb).
            if (def.ShowCurvatureComb &&
                def.CombCount <= 1 &&
                output.CombPositionPoint.IsValid &&
                ConduitPrimitives.IsPointInFrontOfNearPlane(vp, output.CombPositionPoint))
            {
                bool hi = IsHandleHighlighted(FilletHandleKind.CombPositionDot);
                e.Display.DrawPoint(
                    output.CombPositionPoint,
                    PointStyle.RoundControlPoint,
                    hi ? 9 : 7,
                    hi ? ConduitPrimitives.HighlightGoldColor : CombFilletColor);
                if (hi)
                {
                    e.Display.DrawDot(
                        output.CombPositionPoint,
                        $"Comb U={def.CombPositionU:F2}",
                        ConduitPrimitives.HighlightGoldColor,
                        Color.Black);
                }
            }

            // 5. Global Minimum Radius highlight marker (when Curvature Comb is visible or Use Minimum Radius alerts).
            bool showMinRAlert = p.SupportsMinimumRadius && p.UseMinimumRadius && (!output.SolveResult.MinRadiusAchieved || output.SolveResult.MinRadiusAdjusted);
            if ((def.ShowCurvatureComb || showMinRAlert) &&
                output.SolveResult.MeasuredMinRadiusPoint is { } minRVec &&
                double.IsFinite(output.SolveResult.MeasuredMinRadius) &&
                output.SolveResult.MeasuredMinRadius < 1e7)
            {
                DrawMinRadiusHighlight(e.Display, vp, def, output, minRVec);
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
        FilletDefinition def,
        RhinoFilletOutput output,
        FreeformBlend.Core.Math.Vec3 minRVec)
    {
        var res = output.SolveResult;
        var p = def.Parameters;
        Point3d minPt = RhinoEdgeSampler.ToPoint3d(minRVec);
        if (!minPt.IsValid || !ConduitPrimitives.IsPointInFrontOfNearPlane(vp, minPt))
            return;

        bool failedTarget = p.SupportsMinimumRadius && p.UseMinimumRadius && !res.MinRadiusAchieved;
        bool adjustedTarget = p.SupportsMinimumRadius && p.UseMinimumRadius && res.MinRadiusAdjusted && res.MinRadiusAchieved;

        Color accent = failedTarget
            ? Color.FromArgb(235, 55, 55)
            : (adjustedTarget ? Color.FromArgb(255, 155, 30) : Color.FromArgb(255, 205, 45));
        Color textColor = failedTarget ? Color.White : Color.Black;

        display.DrawPoint(minPt, PointStyle.RoundControlPoint, 9, accent);

        Point3d labelPt = minPt;
        if (res.MeasuredMinRadiusNormal is { } nrmVec)
        {
            Vector3d nrm = RhinoEdgeSampler.ToVector3d(nrmVec);
            if (nrm.Unitize())
            {
                double vecLen = ComputeHandleWorldLength(vp, minPt, System.Math.Max(res.MeasuredMinRadius * 0.25, 0.5), 32.0);
                Point3d tip = minPt + nrm * vecLen;
                display.DrawLine(minPt, tip, accent, 3);
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, tip))
                    display.DrawArrowHead(tip, nrm, accent, 12.0, 0.0);
                labelPt = tip + nrm * (vecLen * 0.18);
            }
        }

        string tag = failedTarget
            ? $"MinR={res.MeasuredMinRadius:F2} < {p.MinimumRadius:F2} ✗"
            : (adjustedTarget
                ? $"MinR={res.MeasuredMinRadius:F2} ✓ (Auto FF)"
                : $"MinR={res.MeasuredMinRadius:F2} (U={res.MeasuredMinRadiusU:F2})");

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

            // Translucent X-ray CV control hull pass drawn above shaded surfaces so occluded CVs
            // stay visible with clear front/back depth distinction, while remaining beneath 2D HUD pills.
            if (def.ShowControlPolygon)
            {
                e.Display.EnableDepthTesting(false);
                try
                {
                    DrawFilletControlHull(
                        e.Display,
                        output,
                        Color.FromArgb(115, ConduitPrimitives.DefaultHullColor),
                        Color.FromArgb(145, ConduitPrimitives.DefaultCvColor));
                }
                finally
                {
                    e.Display.EnableDepthTesting(true);
                }
            }

            if (def.ShowContinuityLabels)
            {
                DrawPerPatchContinuityLocators(e.Display, def, output, ModelAbsoluteTolerance);
                DrawOutOfToleranceErrorPins(e.Display, def, output, ModelAbsoluteTolerance);
                DrawSideContinuityPill(e.Display, isSide1: true);
                DrawSideContinuityPill(e.Display, isSide1: false);
            }

            // Show clickable 3D Flow Control badges at Start & End for open fillets (hidden for closed periodic loops).
            if (!output.IsClosedLoop)
            {
                DrawFlowControlBadge(e.Display, FilletHandleKind.StartFlowBadge, -1);
                DrawFlowControlBadge(e.Display, FilletHandleKind.EndFlowBadge, -1);
            }

            // Show collision-free 2D HUD pills for Variable Fillet stations (U + Radius/Size).
            if (def.Parameters.VariableFillets && TryComputeVariableStationPillLayouts(e.Viewport, out var varLayouts))
            {
                foreach (var layout in varLayouts)
                {
                    bool hi = IsHandleHighlighted(FilletHandleKind.VariableStationDot, layout.StationIndex) ||
                              IsHandleHighlighted(FilletHandleKind.VariableStationSize, layout.StationIndex);
                    ConduitPrimitives.DrawContinuityPillTag(
                        e.Display,
                        layout.WorldAnchor,
                        layout.OffsetX,
                        layout.OffsetY,
                        layout.LabelText,
                        accentColor: SpineBlueColor,
                        passed: true,
                        highlighted: hi,
                        out _,
                        minWidth: 86f,
                        height: 20f);
                }
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.DrawOverlay callback.
        }
    }

    private static void DrawFilletControlHull(
        DisplayPipeline display,
        RhinoFilletOutput output,
        Color hullColor,
        Color cvColor)
    {
        if (output.SolveResult.PatchSurfaces is { Count: > 1 } patches)
        {
            foreach (var patch in patches)
                ConduitPrimitives.DrawControlHull(display, patch, hullColor, cvColor);
        }
        else
        {
            ConduitPrimitives.DrawControlHull(display, output.SolveResult.Surface, hullColor, cvColor);
        }
    }

    private void DrawFlowControlBadge(DisplayPipeline display, FilletHandleKind kind, int junctionIndex)
    {
        if (!TryGetFlowBadgeRect(
                display.Viewport,
                kind,
                junctionIndex,
                out _,
                out Point3d anchor,
                out float offsetX,
                out float offsetY,
                out string labelText))
        {
            return;
        }

        bool highlighted = IsHandleHighlighted(kind, junctionIndex);
        Color accent = SpineBlueColor;

        ConduitPrimitives.DrawContinuityPillTag(
            display,
            anchor,
            offsetX,
            offsetY,
            labelText,
            accentColor: accent,
            passed: true,
            highlighted: highlighted,
            out _,
            minWidth: 82f,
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
        FilletHandleKind kind = isSide1 ? FilletHandleKind.Side1ContinuityPill : FilletHandleKind.Side2ContinuityPill;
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

    /// <summary>
    /// Renders Alias-style per-patch continuity status badges (P/T/C in Green / Amber / Red) along Side 1 and Side 2
    /// so users can immediately see which patch meets or misses target continuity.
    /// </summary>
    private static void DrawPerPatchContinuityLocators(
        DisplayPipeline display,
        FilletDefinition def,
        RhinoFilletOutput output,
        double modelAbsoluteTolerance)
    {
        var res = output.SolveResult;
        var patches = res.PatchSurfaces;
        if (patches is null || patches.Count <= 1)
            return;

        var vp = display.Viewport;
        var (c1, c2) = def.Parameters.ResolveSideContinuities();
        var pm1 = res.PatchSide1Metrics;
        var pm2 = res.PatchSide2Metrics;
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-4);

        static (string Glyph, Color Bg, Color Fg, bool IsFail) ClassifyBadge(
            BoundaryContinuityMetrics m,
            ContinuityOrder target,
            double tol,
            G2MetricMode g2Metric)
        {
            bool g0Ok = m.MaxPositionError <= tol * 1.05;
            bool g1Ok = target < ContinuityOrder.G1 || m.MaxTangentAngleDeg <= 0.12;
            bool g2Ok = target < ContinuityOrder.G2 ||
                        m.MaxCurvatureAbsoluteError <= 3e-4 ||
                        (g2Metric == G2MetricMode.AliasNormalized
                            ? m.MaxCurvatureAliasError <= 0.055
                            : m.MaxCurvatureRelativeError <= 0.055);
            if (!g0Ok)
                return ("P", Color.FromArgb(220, 48, 48), Color.White, true);
            if (!g1Ok)
                return ("T", Color.FromArgb(235, 130, 25), Color.Black, true);
            if (!g2Ok)
                return ("C", Color.FromArgb(245, 200, 35), Color.Black, true);
            string passGlyph = target >= ContinuityOrder.G2 ? "C" : (target == ContinuityOrder.G1 ? "T" : "P");
            return (passGlyph, Color.FromArgb(42, 185, 95), Color.White, false);
        }

        // Collect all candidate badges, then draw failing badges first so they are never hidden by
        // nearby passing dots when Bezier decomposition produces many compact patches.
        var badges = new List<(Point3d Pt, Point2d Screen, string Glyph, Color Bg, Color Fg, bool IsFail)>(patches.Count * 2);
        for (int k = 0; k < patches.Count; k++)
        {
            var patch = patches[k];
            double uMin = patch.UKnots[patch.UDegree];
            double uMax = patch.UKnots[patch.UCount];
            double uMid = 0.5 * (uMin + uMax);
            double vMin = patch.VKnots[patch.VDegree];
            double vMax = patch.VKnots[patch.VCount];

            if (pm1 is not null && k < pm1.Count)
            {
                BSplineBasis.EvaluateSurfaceRational(patch, uMid, vMin, out var p1Vec, out _, out _, out _, out _, out _);
                Point3d pt1 = RhinoEdgeSampler.ToPoint3d(p1Vec);
                if (pt1.IsValid && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, pt1))
                {
                    var (glyph, bg, fg, isFail) = ClassifyBadge(pm1[k], c1, g0Tol, def.G2Metric);
                    badges.Add((pt1, vp.WorldToClient(pt1), glyph, bg, fg, isFail));
                }
            }

            if (pm2 is not null && k < pm2.Count)
            {
                BSplineBasis.EvaluateSurfaceRational(patch, uMid, vMax, out var p2Vec, out _, out _, out _, out _, out _);
                Point3d pt2 = RhinoEdgeSampler.ToPoint3d(p2Vec);
                if (pt2.IsValid && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, pt2))
                {
                    var (glyph, bg, fg, isFail) = ClassifyBadge(pm2[k], c2, g0Tol, def.G2Metric);
                    badges.Add((pt2, vp.WorldToClient(pt2), glyph, bg, fg, isFail));
                }
            }
        }

        var drawnScreen = new List<Point2d>(badges.Count);
        const double minPassSpacingSq = 16.0 * 16.0;
        const double minFailSpacingSq = 10.0 * 10.0;

        for (int pass = 0; pass < 2; pass++)
        {
            bool wantFail = pass == 0;
            double spacingSq = wantFail ? minFailSpacingSq : minPassSpacingSq;
            for (int i = 0; i < badges.Count; i++)
            {
                var b = badges[i];
                if (b.IsFail != wantFail) continue;

                bool crowded = false;
                for (int j = 0; j < drawnScreen.Count; j++)
                {
                    double dx = b.Screen.X - drawnScreen[j].X;
                    double dy = b.Screen.Y - drawnScreen[j].Y;
                    if (dx * dx + dy * dy < spacingSq)
                    {
                        crowded = true;
                        break;
                    }
                }
                if (crowded) continue;

                drawnScreen.Add(b.Screen);
                display.DrawDot(b.Pt, b.Glyph, b.Bg, b.Fg);
            }
        }
    }

    /// <summary>
    /// Draws exact 3D error-locator pins (prioritized G0 -> G1 -> G2) at the exact 3D coordinates where
    /// Side 1, Side 2, or Inter-Patch continuity exceeds tolerance.
    /// </summary>
    private static void DrawOutOfToleranceErrorPins(
        DisplayPipeline display,
        FilletDefinition def,
        RhinoFilletOutput output,
        double modelAbsoluteTolerance)
    {
        var vp = display.Viewport;
        var res = output.SolveResult;
        var (c1, c2) = def.Parameters.ResolveSideContinuities();
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-4);

        void DrawSideErrorPin(BoundaryContinuityMetrics m, ContinuityOrder target, string sidePrefix, double offsetSign)
        {
            bool g0Fail = m.MaxPositionError > g0Tol * 1.05;
            bool g1Fail = target >= ContinuityOrder.G1 && m.MaxTangentAngleDeg > 0.12;
            bool g2Fail = target >= ContinuityOrder.G2 &&
                          m.MaxCurvatureAbsoluteError > 3e-4 &&
                          (def.G2Metric == G2MetricMode.AliasNormalized
                              ? m.MaxCurvatureAliasError > 0.055
                              : m.MaxCurvatureRelativeError > 0.055);
            if (!g0Fail && !g1Fail && !g2Fail)
                return;

            Point3d errPt;
            string tag;
            Color bg;
            Color fg;
            if (g0Fail)
            {
                errPt = RhinoEdgeSampler.ToPoint3d(m.MaxPositionErrorPoint);
                tag = $"{sidePrefix} P {m.MaxPositionError:F4} ✗";
                bg = Color.FromArgb(220, 42, 42);
                fg = Color.White;
            }
            else if (g1Fail)
            {
                errPt = RhinoEdgeSampler.ToPoint3d(m.MaxTangentErrorPoint);
                tag = $"{sidePrefix} T {m.MaxTangentAngleDeg:F2}° ✗";
                bg = Color.FromArgb(235, 125, 20);
                fg = Color.Black;
            }
            else
            {
                errPt = RhinoEdgeSampler.ToPoint3d(m.MaxCurvatureErrorPoint);
                string g2Val = def.G2Metric == G2MetricMode.AliasNormalized
                    ? $"{m.MaxCurvatureAliasError:F3}"
                    : $"{m.MaxCurvatureRelativeError * 100.0:F1}%";
                tag = $"{sidePrefix} C {g2Val} ✗";
                bg = Color.FromArgb(245, 195, 30);
                fg = Color.Black;
            }

            if (!errPt.IsValid || !ConduitPrimitives.IsPointInFrontOfNearPlane(vp, errPt))
                return;

            // Draw target marker directly on the exact 3D failure location + short stem to readable callout dot.
            display.DrawPoint(errPt, PointStyle.RoundControlPoint, 9, bg);
            Vector3d stemDir = vp.CameraY * (0.75 * offsetSign) + vp.CameraX * (0.45 * offsetSign);
            if (!stemDir.Unitize())
                stemDir = Vector3d.ZAxis;
            double stemLen = ComputeHandleWorldLength(vp, errPt, System.Math.Max(def.Parameters.Size * 0.4, 0.5), 28.0);
            Point3d labelPt = errPt + stemDir * stemLen;
            display.DrawLine(errPt, labelPt, bg, 2);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, labelPt))
                display.DrawDot(labelPt, tag, bg, fg);
        }

        DrawSideErrorPin(res.Side1Metrics, c1, "S1", +1.0);
        DrawSideErrorPin(res.Side2Metrics, c2, "S2", -1.0);

        if (res.InterPatchMetrics is { } im)
        {
            bool interFail = im.MaxPositionError > g0Tol * 1.05 || im.MaxTangentAngleDeg > 0.12;
            if (interFail)
            {
                Point3d pt = im.MaxPositionError > g0Tol * 1.05
                    ? RhinoEdgeSampler.ToPoint3d(im.MaxPositionErrorPoint)
                    : RhinoEdgeSampler.ToPoint3d(im.MaxTangentErrorPoint);
                string tag = im.MaxPositionError > g0Tol * 1.05
                    ? $"Seam P {im.MaxPositionError:F4} ✗"
                    : $"Seam T {im.MaxTangentAngleDeg:F2}° ✗";
                if (pt.IsValid && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, pt))
                {
                    Color c = Color.FromArgb(215, 45, 110);
                    display.DrawPoint(pt, PointStyle.RoundControlPoint, 8, c);
                    Vector3d seamStem = vp.CameraY;
                    if (!seamStem.Unitize()) seamStem = Vector3d.ZAxis;
                    double seamLen = ComputeHandleWorldLength(vp, pt, System.Math.Max(def.Parameters.Size * 0.35, 0.4), 24.0);
                    Point3d seamLabelPt = pt + seamStem * seamLen;
                    display.DrawLine(pt, seamLabelPt, c, 2);
                    if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, seamLabelPt))
                        display.DrawDot(seamLabelPt, tag, c, Color.White);
                }
            }
        }
    }

    private static void DrawQuadrantArrow(
        DisplayPipeline display,
        RhinoViewport viewport,
        Point3d origin,
        Vector3d unitDir,
        double worldHint,
        Color baseColor,
        bool isHighlighted,
        string hoverTag)
    {
        if (!origin.IsValid || !unitDir.Unitize())
            return;

        double len = ComputeHandleWorldLength(viewport, origin, worldHint, 46.0);
        Point3d tip = origin + unitDir * len;
        Color color = isHighlighted ? ConduitPrimitives.HighlightGoldColor : baseColor;
        int thickness = isHighlighted ? 4 : 3;
        double headPx = isHighlighted ? 17.0 : 14.0;

        display.DrawLine(origin, tip, color, thickness);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, tip))
            display.DrawArrowHead(tip, unitDir, color, headPx, 0.0);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, origin))
            display.DrawPoint(origin, PointStyle.RoundControlPoint, isHighlighted ? 7 : 5, color);

        if (isHighlighted)
        {
            Point3d labelPt = tip + unitDir * (len * 0.22);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, labelPt))
                display.DrawDot(labelPt, hoverTag, ConduitPrimitives.HighlightGoldColor, Color.Black);
        }
    }

    private static void DrawCrossSectionCurvatureComb(
        DisplayPipeline display,
        FilletDefinition def,
        RhinoFilletOutput output)
    {
        double maxHeight = ComputeCombMaxHeight(def, output);
        double scale = ResolveCombScale(def, output, maxHeight);
        if (scale <= 0.0)
            return;

        foreach (var comb in output.CrossSectionCombs)
        {
            DrawCombSegment(display, comb.Side1Extension, scale, maxHeight, CombParentColor, CombParentEnvelopeColor);
            DrawCombSegment(display, comb.FilletPoints, scale, maxHeight, CombFilletColor, CombFilletEnvelopeColor);
            DrawCombSegment(display, comb.Side2Extension, scale, maxHeight, CombParentColor, CombParentEnvelopeColor);
        }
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

    private static double ComputeCombMaxHeight(FilletDefinition def, RhinoFilletOutput output)
    {
        double baseSize = System.Math.Max(def.Parameters.Size, 0.5);
        double userScale = System.Math.Clamp(def.CombScale, 0.05, 20.0);
        return System.Math.Max(baseSize * 1.15 * userScale, 0.25);
    }

    private static double ResolveCombScale(FilletDefinition def, RhinoFilletOutput output, double maxHeight)
    {
        double maxKappa = 0.0;
        foreach (var comb in output.CrossSectionCombs)
        {
            ScanMaxKappa(comb.FilletPoints, ref maxKappa);
            ScanMaxKappa(comb.Side1Extension, ref maxKappa);
            ScanMaxKappa(comb.Side2Extension, ref maxKappa);
        }

        if (maxKappa <= 1e-9 || !double.IsFinite(maxKappa))
            return 0.0;

        double baseSize = System.Math.Max(def.Parameters.Size, 0.5);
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

    private static void UnionArrowPoint(ref BoundingBox bbox, Point3d origin, Vector3d dir, double len)
    {
        if (!origin.IsValid)
            return;

        bbox.Union(origin);
        if (dir.IsValid && dir.Unitize() && double.IsFinite(len) && len > 0.0)
        {
            Point3d tip = origin + dir * len;
            if (tip.IsValid)
                bbox.Union(tip);
        }
    }

    private bool IsHandleHighlighted(FilletHandleKind kind, int stationIndex = -1)
    {
        if (!ActiveHandle.IsNone)
            return ActiveHandle.Kind == kind && ActiveHandle.StationIndex == stationIndex;
        return HoveredHandle.Kind == kind && HoveredHandle.StationIndex == stationIndex;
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
