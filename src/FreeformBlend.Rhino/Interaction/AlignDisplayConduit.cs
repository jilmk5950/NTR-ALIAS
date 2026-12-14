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
/// Interactive 3D/2D viewport handle identifiers for Alias-style Surface Edge Align.
/// </summary>
public enum AlignHandleId
{
    None = 0,
    ContinuityPill = 1,
    PartialStart = 2,
    PartialEnd = 3,
    StartTangentScale = 4,
    CenterTangentScale = 5,
    EndTangentScale = 6,
    StartCurvatureScale = 7,
    CenterCurvatureScale = 8,
    EndCurvatureScale = 9,
    StartG3Scale = 10,
    CenterG3Scale = 11,
    EndG3Scale = 12,
    StartOuterEdgeTag = 13,
    EndOuterEdgeTag = 14,
    StartSkewGrip = 15,
    EndSkewGrip = 16
}

/// <summary>
/// DisplayConduit for Alias-style Surface Edge Align:
/// draws orange aligned CV hull + green original Proxy hull, live G0–G3 deviation comb,
/// clickable 2D continuity pill, Partial blue arrows (single-ended when snapped to Master ends),
/// Start/Center/End tangent/curvature/G3 scale arrows, clickable Edge/Skew corner labels + protractor disc,
/// dashed boundary warning on solve failure, and live Rhino Osnap indicators.
/// </summary>
public sealed class AlignDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly Color TangentArrowColor = Color.FromArgb(30, 210, 145);
    private static readonly Color TangentShaftColor = Color.FromArgb(14, 95, 68);
    private static readonly Color CurvatureArrowColor = Color.FromArgb(45, 175, 248);
    private static readonly Color CurvatureShaftColor = Color.FromArgb(18, 68, 120);
    private static readonly Color G3ArrowColor = Color.FromArgb(195, 110, 245);
    private static readonly Color G3ShaftColor = Color.FromArgb(78, 35, 115);
    private static readonly Color HighlightShaftColor = Color.FromArgb(205, 165, 20);
    private static readonly Color VectorGuideColor = Color.FromArgb(40, 215, 240);
    private static readonly Color SkewRedColor = Color.FromArgb(230, 50, 50);
    private static readonly Color FailBoundaryColor = Color.FromArgb(235, 65, 50);
    private static readonly Color EdgeAccentColor = Color.FromArgb(65, 195, 255);

    private readonly DisplayMaterial _previewMaterial;
    private readonly DisplayMaterial _protractorDiscMaterial;
    private readonly DisplayMaterial _protractorSectorMaterial;
    private bool _disposed;

    public AlignDefinition? Definition { get; set; }
    public AlignSolveOutput? Output { get; set; }
    public BSplineSurfaceData? OriginalCoreSurface { get; set; }
    public Curve? FallbackBoundaryCurve { get; set; }
    public bool HasLiveDocumentObject { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalObjectId { get; set; } = Guid.Empty;
    public AlignHandleId HoveredHandle { get; set; } = AlignHandleId.None;
    public AlignHandleId ActiveHandle { get; set; } = AlignHandleId.None;
    public CurveOsnapHit? ActiveOsnapHit { get; set; }

    public AlignDisplayConduit()
    {
        _previewMaterial = new DisplayMaterial(Color.FromArgb(65, 165, 225), transparency: 0.25)
        {
            Specular = Color.White,
            Shine = 0.6,
            IsTwoSided = true
        };
        _protractorDiscMaterial = new DisplayMaterial(Color.FromArgb(40, 190, 95), transparency: 0.72)
        {
            Emission = Color.FromArgb(30, 165, 85),
            IsTwoSided = true
        };
        _protractorSectorMaterial = new DisplayMaterial(Color.FromArgb(20, 185, 80), transparency: 0.42)
        {
            Emission = Color.FromArgb(20, 185, 80),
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
        _protractorDiscMaterial.Dispose();
        _protractorSectorMaterial.Dispose();
    }

    // --- Shared geometry helpers consumed by both DrawOverlay and AlignMouseCallback ---

    public bool TryGetContinuityPillHitRect(
        RhinoViewport viewport,
        out RectangleF rect,
        out string labelText,
        out bool passed)
    {
        return TryComputeContinuityPillLayout(viewport, out rect, out _, out _, out labelText, out passed);
    }

    public bool TryGetOuterEdgeTagHitRect(
        RhinoViewport viewport,
        bool isStart,
        out RectangleF rect,
        out string labelText,
        out AlignCornerSkewAnchor corner)
    {
        return TryComputeOuterEdgeTagLayout(viewport, isStart, out rect, out _, out _, out labelText, out corner);
    }

    private bool TryComputeOuterEdgeTagLayout(
        RhinoViewport viewport,
        bool isStart,
        out RectangleF rect,
        out float offsetX,
        out float offsetY,
        out string labelText,
        out AlignCornerSkewAnchor corner)
    {
        rect = RectangleF.Empty;
        offsetX = 0f;
        offsetY = 0f;
        labelText = string.Empty;
        corner = default;

        if (Definition is null || Output?.HandleAnchors is not { } anchors)
            return false;

        if (!Definition.HasMasterSurface || Definition.Parameters.Continuity < ContinuityOrder.G1)
            return false;

        if (Definition.Parameters.AlignmentType == SurfaceAlignmentType.Project ||
            Definition.Parameters.VectorConstraint)
        {
            return false;
        }

        var p = Definition.Parameters;
        corner = isStart ? anchors.StartCornerSkew : anchors.EndCornerSkew;
        if (!corner.Origin.IsValid)
            return false;

        var mode = isStart ? p.StartOuterEdge : p.EffectiveEndOuterEdge;
        double skewDeg = isStart ? p.StartSkewAngleDeg : p.EffectiveEndSkewAngleDeg;
        string prefix = isStart ? "Start" : "End";
        labelText = mode == AlignOuterEdgeMode.Skew
            ? $"{prefix}: Skew {skewDeg:+0.0;-0.0;0.0}°"
            : $"{prefix}: Edge";

        Vector3d edgeDir = corner.EdgeDir;
        Vector3d crossDir = corner.CrossDir;
        bool hasEdge = edgeDir.IsValid && edgeDir.Unitize();
        bool hasCross = crossDir.IsValid && crossDir.Unitize();

        Vector3d outward3d = Vector3d.Zero;
        if (hasEdge)
            outward3d += (isStart ? -edgeDir : edgeDir) * 0.85;
        if (hasCross)
            outward3d -= crossDir * 0.52;

        double refLen = System.Math.Max(anchors.ActiveEdgeLength, 1e-3);
        (float nx, float ny) = ProjectOutwardScreenDir(
            viewport,
            corner.Origin,
            outward3d,
            fallbackX: isStart ? -1.0f : 1.0f,
            fallbackY: 0.4f,
            refLen);

        const float minWidth = 74f;
        const float height = 20f;
        float estWidth = System.Math.Max(minWidth, labelText.Length * 7.2f + 26f);
        float halfExtent = 0.5f * (System.Math.Abs(nx) * estWidth + System.Math.Abs(ny) * height);
        float pushDist = 42f + halfExtent;

        offsetX = nx * pushDist;
        offsetY = ny * pushDist;

        return ConduitPrimitives.TryComputeContinuityPillRect(
            viewport,
            corner.Origin,
            offsetX,
            offsetY,
            labelText,
            out rect,
            out _,
            minWidth: minWidth,
            height: height);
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

        bool hasSurface = Definition.HasMasterSurface;
        var effCont = hasSurface ? Definition.Parameters.Continuity : ContinuityOrder.G0;
        passed = EvaluateContinuityPass(effCont, hasSurface);
        labelText = FormatContinuityPillLabel(effCont, hasSurface);

        // Push away from the Input surface toward the Master/empty side along -midCrossDir.
        Vector3d midCrossDir = Vector3d.Unset;
        if (anchors.CenterTangentArrow.IsValid)
        {
            midCrossDir = anchors.CenterTangentArrow.ReferenceAxis;
        }
        else
        {
            Vector3d sum = Vector3d.Zero;
            if (anchors.StartCornerSkew.CrossDir.IsValid) sum += anchors.StartCornerSkew.CrossDir;
            if (anchors.EndCornerSkew.CrossDir.IsValid) sum += anchors.EndCornerSkew.CrossDir;
            if (sum.Unitize())
                midCrossDir = sum;
        }

        Vector3d outward3d = midCrossDir.IsValid ? -midCrossDir : Vector3d.Unset;
        double refLen = System.Math.Max(anchors.ActiveEdgeLength, 1e-3);
        (float nx, float ny) = ProjectOutwardScreenDir(
            viewport,
            anchorPt,
            outward3d,
            fallbackX: 0f,
            fallbackY: -1f,
            refLen);

        const float minWidth = 84f;
        const float height = 22f;
        float estWidth = System.Math.Max(minWidth, labelText.Length * 7.2f + 26f);
        float halfExtent = 0.5f * (System.Math.Abs(nx) * estWidth + System.Math.Abs(ny) * height);
        float basePush = 34f + halfExtent * 0.5f;

        offsetX = nx * basePush;
        offsetY = ny * basePush;

        if (!ConduitPrimitives.TryComputeContinuityPillRect(
                viewport, anchorPt, offsetX, offsetY, labelText, out rect, out _, minWidth, height))
        {
            return false;
        }

        // Prevent overlap against Start/End Outer Edge tags (e.g. when zoomed far out).
        bool hasStart = TryComputeOuterEdgeTagLayout(viewport, isStart: true, out RectangleF startRect, out _, out _, out _, out _);
        bool hasEnd = TryComputeOuterEdgeTagLayout(viewport, isStart: false, out RectangleF endRect, out _, out _, out _, out _);
        if (!hasStart && !hasEnd)
            return true;

        RectangleF startPad = hasStart ? RectangleF.Inflate(startRect, 4f, 4f) : RectangleF.Empty;
        RectangleF endPad = hasEnd ? RectangleF.Inflate(endRect, 4f, 4f) : RectangleF.Empty;

        bool Overlaps(RectangleF candidate) =>
            (hasStart && candidate.IntersectsWith(startPad)) ||
            (hasEnd && candidate.IntersectsWith(endPad));

        if (!Overlaps(rect))
            return true;

        for (int step = 1; step <= 6; step++)
        {
            float tryX = offsetX + nx * (18f * step);
            float tryY = offsetY + ny * (18f * step);
            if (ConduitPrimitives.TryComputeContinuityPillRect(
                    viewport, anchorPt, tryX, tryY, labelText, out RectangleF tryRect, out _, minWidth, height) &&
                !Overlaps(tryRect))
            {
                offsetX = tryX;
                offsetY = tryY;
                rect = tryRect;
                return true;
            }
        }

        // Fallback perpendicular nudge if collinear with both corner tags.
        float perpX = -ny;
        float perpY = nx;
        ReadOnlySpan<float> perpSteps = [28f, -28f, 52f, -52f];
        foreach (float ps in perpSteps)
        {
            float tryX = offsetX + perpX * ps;
            float tryY = offsetY + perpY * ps;
            if (ConduitPrimitives.TryComputeContinuityPillRect(
                    viewport, anchorPt, tryX, tryY, labelText, out RectangleF tryRect, out _, minWidth, height) &&
                !Overlaps(tryRect))
            {
                offsetX = tryX;
                offsetY = tryY;
                rect = tryRect;
                return true;
            }
        }

        return true;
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

    public bool TryGetPartialArrowGeometry(
        RhinoViewport viewport,
        bool isStart,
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

        Point3d rawPt = isStart ? anchors.PartialStartPoint : anchors.PartialEndPoint;
        Vector3d rawTan = isStart ? anchors.PartialStartTangent : anchors.PartialEndTangent;
        bool snapped = isStart ? anchors.PartialStartSnappedToEnd : anchors.PartialEndSnappedToEnd;
        double activeLen = System.Math.Max(anchors.ActiveEdgeLength, 1e-3);

        if (!rawPt.IsValid || !rawTan.Unitize())
            return false;

        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, rawPt, activeLen);
        halfLen = System.Math.Min(18.0 * worldPerPx, activeLen * 0.14);
        if (halfLen <= 1e-6)
            return false;

        // Slight inward offset along edge so Partial arrows stay visually distinct from corner Skew/Scale handles.
        Vector3d inwardDir = isStart ? rawTan : -rawTan;
        double inset = System.Math.Min(14.0 * worldPerPx, activeLen * 0.08);
        center = rawPt + inwardDir * inset;
        axis = rawTan;

        // Alias Partial convention: when snapped to a master endpoint, draw only the single inward arrow.
        if (snapped)
        {
            drawPositive = isStart;
            drawNegative = !isStart;
        }
        else
        {
            drawPositive = true;
            drawNegative = true;
        }

        return true;
    }

    public bool TryGetScaleArrowAnchor(AlignHandleId id, out AlignScaleArrowAnchor anchor)
    {
        anchor = default;

        if (Definition is null || Output?.HandleAnchors is not { } a || !Definition.HasMasterSurface)
            return false;

        var cont = Definition.Parameters.Continuity;
        switch (id)
        {
            case AlignHandleId.StartTangentScale when cont >= ContinuityOrder.G1:
                anchor = a.StartTangentArrow;
                break;
            case AlignHandleId.CenterTangentScale when cont >= ContinuityOrder.G1:
                anchor = a.CenterTangentArrow;
                break;
            case AlignHandleId.EndTangentScale when cont >= ContinuityOrder.G1:
                anchor = a.EndTangentArrow;
                break;

            case AlignHandleId.StartCurvatureScale when cont >= ContinuityOrder.G2:
                anchor = a.StartCurvatureArrow;
                break;
            case AlignHandleId.CenterCurvatureScale when cont >= ContinuityOrder.G2:
                anchor = a.CenterCurvatureArrow;
                break;
            case AlignHandleId.EndCurvatureScale when cont >= ContinuityOrder.G2:
                anchor = a.EndCurvatureArrow;
                break;

            case AlignHandleId.StartG3Scale when cont >= ContinuityOrder.G3:
                anchor = a.StartG3Arrow;
                break;
            case AlignHandleId.CenterG3Scale when cont >= ContinuityOrder.G3:
                anchor = a.CenterG3Arrow;
                break;
            case AlignHandleId.EndG3Scale when cont >= ContinuityOrder.G3:
                anchor = a.EndG3Arrow;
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
        AlignHandleId id,
        out Point3d segA,
        out Point3d segB,
        out AlignScaleArrowAnchor anchor)
    {
        segA = Point3d.Unset;
        segB = Point3d.Unset;

        if (!TryGetScaleArrowAnchor(id, out anchor) || Output?.HandleAnchors is not { } anchors)
            return false;

        Vector3d axis = anchor.ReferenceAxis;
        if (!axis.Unitize())
            return false;

        double activeLen = System.Math.Max(anchors.ActiveEdgeLength, 1e-3);
        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, anchor.HandlePosition, activeLen);
        bool isCenter = id is AlignHandleId.CenterTangentScale
            or AlignHandleId.CenterCurvatureScale
            or AlignHandleId.CenterG3Scale;

        double halfPx = isCenter ? 19.0 : 15.5;
        double halfLen = System.Math.Min(halfPx * worldPerPx, activeLen * 0.16);
        if (halfLen <= 1e-6)
            halfLen = System.Math.Max(anchor.BaseArmLength * 0.15, 1e-4);

        segA = anchor.HandlePosition - axis * halfLen;
        segB = anchor.HandlePosition + axis * halfLen;
        return segA.IsValid && segB.IsValid;
    }

    public bool TryGetSkewCorner(bool isStart, out AlignCornerSkewAnchor corner)
    {
        corner = default;
        if (Definition is null || Output?.HandleAnchors is not { } anchors || !Definition.HasMasterSurface)
            return false;

        var p = Definition.Parameters;
        if (p.Continuity < ContinuityOrder.G1 ||
            p.AlignmentType == SurfaceAlignmentType.Project ||
            p.VectorConstraint)
        {
            return false;
        }

        var mode = isStart ? p.StartOuterEdge : p.EffectiveEndOuterEdge;
        if (mode != AlignOuterEdgeMode.Skew)
            return false;

        corner = isStart ? anchors.StartCornerSkew : anchors.EndCornerSkew;
        return corner.Origin.IsValid && corner.DialRadius > 1e-6;
    }

    public Point3d GetSkewGripWorldPoint(bool isStart)
    {
        if (!TryGetSkewCorner(isStart, out var corner))
            return Point3d.Unset;

        Vector3d dir = corner.CurrentDir;
        if (!dir.Unitize())
            dir = corner.CrossDir;
        if (!dir.Unitize())
            return Point3d.Unset;

        return corner.Origin + dir * corner.DialRadius;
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
            if (Output?.PreviewBrep is { } brep)
                bbox.Union(brep.GetBoundingBox(false));

            ConduitPrimitives.UnionControlPoints(ref bbox, OriginalCoreSurface);
            ConduitPrimitives.UnionControlPoints(ref bbox, Output?.CoreResult.Surface);

            if (Definition is not null && Output is { Success: true })
            {
                if (Definition.ShowDeviationComb)
                {
                    var effCont = Definition.HasMasterSurface ? Definition.Parameters.Continuity : ContinuityOrder.G0;
                    var stations = Output.GetActiveCombStations(Definition.Parameters.ContinuityCheck, effCont);
                    DeviationCombRenderer.IncludeInBoundingBox(ref bbox, stations, BuildCombOptions(Definition, Output));
                }

                if (Output.HandleAnchors is { } anchors)
                {
                    UnionValidPoint(ref bbox, anchors.ContinuityPillPoint);
                    UnionValidPoint(ref bbox, anchors.PartialStartPoint);
                    UnionValidPoint(ref bbox, anchors.PartialEndPoint);
                    UnionScaleHandle(ref bbox, AlignHandleId.StartTangentScale);
                    UnionScaleHandle(ref bbox, AlignHandleId.CenterTangentScale);
                    UnionScaleHandle(ref bbox, AlignHandleId.EndTangentScale);
                    UnionScaleHandle(ref bbox, AlignHandleId.StartCurvatureScale);
                    UnionScaleHandle(ref bbox, AlignHandleId.CenterCurvatureScale);
                    UnionScaleHandle(ref bbox, AlignHandleId.EndCurvatureScale);
                    UnionScaleHandle(ref bbox, AlignHandleId.StartG3Scale);
                    UnionScaleHandle(ref bbox, AlignHandleId.CenterG3Scale);
                    UnionScaleHandle(ref bbox, AlignHandleId.EndG3Scale);
                    UnionValidPoint(ref bbox, GetSkewGripWorldPoint(isStart: true));
                    UnionValidPoint(ref bbox, GetSkewGripWorldPoint(isStart: false));
                    if (anchors.ShowVectorGuide && anchors.VectorGuideOrigin.IsValid)
                        bbox.Union(anchors.VectorGuideOrigin);
                }
            }

            if (FallbackBoundaryCurve is not null)
                bbox.Union(FallbackBoundaryCurve.GetBoundingBox(false));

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
            if (Output?.PreviewBrep is null)
                return;

            if (HasLiveDocumentObject)
            {
                if (IsDraggingWireframe)
                    e.Display.DrawBrepWires(Output.PreviewBrep, Color.FromArgb(40, 175, 255), 1);
                return;
            }

            e.Display.DrawBrepShaded(Output.PreviewBrep, _previewMaterial);
            e.Display.DrawBrepWires(Output.PreviewBrep, Color.FromArgb(20, 120, 200), 1);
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

        // 1. Original unaligned green Proxy control hull (Alias Enable Proxy Display)
        if (Definition.EnableProxyDisplay && OriginalCoreSurface is not null)
        {
            ConduitPrimitives.DrawControlHull(
                display,
                OriginalCoreSurface,
                ConduitPrimitives.ProxyHullColor,
                ConduitPrimitives.ProxyCvColor,
                lineThickness: 1,
                cvPixelSize: 3,
                drawCvs: false);
        }

        // 2. Failed solve dashed boundary warning
        if (Output is null || !Output.Success)
        {
            DrawDashedFailureBoundary(display);
            return;
        }

        // 3. New aligned orange CV control hull + yellow CVs
        if (Definition.ShowControlPolygon && Output.CoreResult.Surface is not null)
        {
            ConduitPrimitives.DrawControlHull(
                display,
                Output.CoreResult.Surface,
                ConduitPrimitives.DefaultHullColor,
                ConduitPrimitives.DefaultCvColor,
                lineThickness: 1,
                cvPixelSize: 4,
                drawCvs: true);
        }

        // 4. Dashed warning overlay on aligned boundary if solver reported warnings
        if (Output.Warnings.Count > 0 && Output.HandleAnchors is { AlignedBoundaryPolyline.Length: >= 2 } warnAnchors)
        {
            DrawDottedPolyline(display, warnAnchors.AlignedBoundaryPolyline, Color.FromArgb(245, 165, 35));
        }

        // 5. Real-time G0/G1/G2/G3 deviation comb
        bool hasSurface = Definition.HasMasterSurface;
        var effCont = hasSurface ? p.Continuity : ContinuityOrder.G0;
        if (Definition.ShowDeviationComb)
        {
            var combStations = Output.GetActiveCombStations(p.ContinuityCheck, effCont);
            if (combStations.Length > 0)
            {
                var combOpts = BuildCombOptions(Definition, Output);
                DeviationCombRenderer.DrawComb(display, combStations, combOpts);
            }
        }

        // 5b. Projection / Vector Constraint direction guide arrow (Project or Edge + Vector mode)
        DrawVectorGuide(display, viewport);

        // 6. Fixed-screen-size bidirectional scale arrows (G1 Tangent, G2 Curvature, G3)
        if (hasSurface && effCont >= ContinuityOrder.G1)
        {
            DrawScaleArrow(display, viewport, AlignHandleId.StartTangentScale, TangentArrowColor, TangentShaftColor, "Start Tan", "Tan Scale");
            DrawScaleArrow(display, viewport, AlignHandleId.CenterTangentScale, TangentArrowColor, TangentShaftColor, "Mid Tan", "Tan Scale");
            DrawScaleArrow(display, viewport, AlignHandleId.EndTangentScale, TangentArrowColor, TangentShaftColor, "End Tan", "Tan Scale");

            if (effCont >= ContinuityOrder.G2)
            {
                DrawScaleArrow(display, viewport, AlignHandleId.StartCurvatureScale, CurvatureArrowColor, CurvatureShaftColor, "Start G2", "G2 Scale");
                DrawScaleArrow(display, viewport, AlignHandleId.CenterCurvatureScale, CurvatureArrowColor, CurvatureShaftColor, "Mid G2", "G2 Scale");
                DrawScaleArrow(display, viewport, AlignHandleId.EndCurvatureScale, CurvatureArrowColor, CurvatureShaftColor, "End G2", "G2 Scale");
            }

            if (effCont >= ContinuityOrder.G3)
            {
                DrawScaleArrow(display, viewport, AlignHandleId.StartG3Scale, G3ArrowColor, G3ShaftColor, "Start G3", "G3 Scale");
                DrawScaleArrow(display, viewport, AlignHandleId.CenterG3Scale, G3ArrowColor, G3ShaftColor, "Mid G3", "G3 Scale");
                DrawScaleArrow(display, viewport, AlignHandleId.EndG3Scale, G3ArrowColor, G3ShaftColor, "End G3", "G3 Scale");
            }
        }

        // 7. Outer Edge Skew protractor dials & rim rotation grips
        DrawCornerSkewGizmo(display, isStart: true);
        DrawCornerSkewGizmo(display, isStart: false);

        // 8. Partial blue arrows along Master ends (single inward arrow when snapped to end)
        DrawPartialArrow(display, viewport, isStart: true);
        DrawPartialArrow(display, viewport, isStart: false);

        // 9. Clickable 2D HUD pills (Continuity cycle pill & Start/End Edge/Skew toggles)
        DrawContinuityPill(display, viewport);
        DrawOuterEdgeTag(display, viewport, isStart: true);
        DrawOuterEdgeTag(display, viewport, isStart: false);

        // 10. Live Rhino Osnap reticle while dragging Partial handles
        CurveDragOsnapHelper.DrawOsnapIndicator(display, ActiveOsnapHit);
    }

    private void DrawVectorGuide(DisplayPipeline display, RhinoViewport viewport)
    {
        if (Output?.HandleAnchors is not { ShowVectorGuide: true } anchors)
            return;

        Point3d origin = anchors.VectorGuideOrigin;
        Vector3d dir = anchors.VectorGuideDirection;
        if (!origin.IsValid || !dir.IsValid || !dir.Unitize())
            return;

        double activeLen = System.Math.Max(anchors.ActiveEdgeLength, 1e-3);
        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, origin, activeLen);
        double arrowLen = System.Math.Min(42.0 * worldPerPx, System.Math.Max(activeLen * 0.30, 1e-2));
        if (arrowLen <= 1e-6)
            return;

        Point3d tip = origin + dir * arrowLen;
        display.DrawDottedLine(origin, tip, VectorGuideColor);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, tip))
            display.DrawArrowHead(tip, dir, VectorGuideColor, 12.0, 0.0);
    }

    private void DrawDashedFailureBoundary(DisplayPipeline display)
    {
        if (Output?.HandleAnchors is { AlignedBoundaryPolyline.Length: >= 2 } anchors)
        {
            DrawDottedPolyline(display, anchors.AlignedBoundaryPolyline, FailBoundaryColor);
            return;
        }

        if (FallbackBoundaryCurve is null)
            return;

        const int segs = 32;
        var pts = new Point3d[segs + 1];
        for (int i = 0; i <= segs; i++)
        {
            double frac = (double)i / segs;
            pts[i] = FallbackBoundaryCurve.PointAt(FallbackBoundaryCurve.Domain.ParameterAt(frac));
        }
        DrawDottedPolyline(display, pts, FailBoundaryColor);
    }

    private static void DrawDottedPolyline(DisplayPipeline display, Point3d[] pts, Color color)
    {
        for (int i = 0; i < pts.Length - 1; i++)
        {
            if (pts[i].IsValid && pts[i + 1].IsValid)
                display.DrawDottedLine(pts[i], pts[i + 1], color);
        }
    }

    private void DrawPartialArrow(DisplayPipeline display, RhinoViewport viewport, bool isStart)
    {
        if (Definition is null)
            return;

        if (!TryGetPartialArrowGeometry(
                viewport, isStart,
                out Point3d center, out Vector3d axis, out double halfLen,
                out bool drawPos, out bool drawNeg))
        {
            return;
        }

        var id = isStart ? AlignHandleId.PartialStart : AlignHandleId.PartialEnd;
        bool highlighted = ActiveHandle == id || HoveredHandle == id;
        double val = isStart ? Definition.Parameters.PartialStart : Definition.Parameters.PartialEnd;
        string tag = isStart ? $"Start: {val:F3}" : $"End: {val:F3}";

        ConduitPrimitives.DrawAliasBlueDoubleArrow(
            display,
            center,
            axis,
            halfLen,
            highlighted,
            drawPositiveArrow: drawPos,
            drawNegativeArrow: drawNeg,
            drawCenterDot: false,
            hoverTag: tag);
    }

    private void DrawScaleArrow(
        DisplayPipeline display,
        RhinoViewport viewport,
        AlignHandleId id,
        Color arrowColor,
        Color shaftColor,
        string lengthPrefix,
        string ratioPrefix)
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
        bool isCenter = id is AlignHandleId.CenterTangentScale
            or AlignHandleId.CenterCurvatureScale
            or AlignHandleId.CenterG3Scale;

        // Draw subtle arm guide from BaseOrigin to HandlePosition while hovered/active so negative flips are unmistakable.
        if (highlighted && anchor.BaseOrigin.IsValid && anchor.HandlePosition.IsValid &&
            anchor.BaseOrigin.DistanceToSquared(anchor.HandlePosition) > 1e-10)
        {
            display.DrawDottedLine(anchor.BaseOrigin, anchor.HandlePosition, ConduitPrimitives.HighlightGoldColor);
        }

        bool isRatioMode = Definition?.Parameters.TangentBalance == true;
        string hoverTag = isRatioMode
            ? $"{ratioPrefix}: {anchor.CurrentScale:F2}x"
            : $"{lengthPrefix}: {anchor.CurrentLength:F2}";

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
            headPxNormal: isCenter ? 13.5 : 11.5,
            headPxHighlight: 16.0,
            shaftThicknessNormal: isCenter ? 3 : 2,
            shaftThicknessHighlight: 4);
    }

    private void DrawCornerSkewGizmo(DisplayPipeline display, bool isStart)
    {
        if (!TryGetSkewCorner(isStart, out var corner))
            return;

        var id = isStart ? AlignHandleId.StartSkewGrip : AlignHandleId.EndSkewGrip;
        bool highlighted = ActiveHandle == id || HoveredHandle == id;
        Point3d gripPt = GetSkewGripWorldPoint(isStart);
        if (!gripPt.IsValid)
            return;

        Vector3d uAxis = corner.CrossDir;
        if (!uAxis.Unitize())
            return;
        Vector3d vAxis = Vector3d.CrossProduct(corner.SurfaceNormal, uAxis);
        if (!vAxis.Unitize())
            return;
        if (Vector3d.Multiply(vAxis, corner.EdgeDir) < 0.0)
            vAxis = -vAxis;

        double r = corner.DialRadius;
        double skewRad = corner.CurrentSkewDeg * (System.Math.PI / 180.0);

        if (highlighted)
        {
            ConduitPrimitives.DrawProtractorDisc(
                display,
                corner.Origin,
                uAxis,
                vAxis,
                r,
                skewRad,
                _protractorDiscMaterial,
                _protractorSectorMaterial,
                drawRimCircle: true);
        }

        // Subtle dotted pivot-to-grip radius line so rotation pivot & radius are immediately readable
        display.DrawDottedLine(
            corner.Origin,
            gripPt,
            highlighted ? Color.Gold : Color.FromArgb(190, SkewRedColor));

        // Red curved rim rotation handle & grip
        var dialPlane = new Plane(corner.Origin, uAxis, vAxis);
        double gripTheta = System.Math.Atan2(
            Vector3d.Multiply(gripPt - corner.Origin, vAxis),
            Vector3d.Multiply(gripPt - corner.Origin, uAxis));
        const double arcSpan = 0.42;
        var redArc = new Arc(new Circle(dialPlane, r * 1.03), new Interval(gripTheta - arcSpan, gripTheta + arcSpan));
        Color redColor = highlighted ? Color.Yellow : SkewRedColor;

        double endAng = gripTheta + arcSpan;
        Vector3d endTan = -uAxis * System.Math.Sin(endAng) + vAxis * System.Math.Cos(endAng);
        display.DrawArc(redArc, redColor, highlighted ? 3 : 2);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, redArc.EndPoint))
            display.DrawArrowHead(redArc.EndPoint, endTan, redColor, highlighted ? 14.0 : 12.0, 0.0);
        if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, gripPt))
            display.DrawPoint(gripPt, PointStyle.RoundControlPoint, highlighted ? 9 : 7, redColor);

        if (highlighted)
        {
            Point3d labelPt = corner.Origin + (gripPt - corner.Origin) * 1.28;
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, labelPt))
                display.DrawDot(labelPt, $"{corner.CurrentSkewDeg:+0.0;-0.0;0.0}°", Color.Gold, Color.Black);
        }
    }

    private void DrawContinuityPill(DisplayPipeline display, RhinoViewport viewport)
    {
        if (Output?.HandleAnchors is not { } anchors)
            return;

        if (!TryComputeContinuityPillLayout(viewport, out _, out float offsetX, out float offsetY, out string labelText, out bool passed))
            return;

        bool highlighted = ActiveHandle == AlignHandleId.ContinuityPill || HoveredHandle == AlignHandleId.ContinuityPill;
        ConduitPrimitives.DrawContinuityPillTag(
            display,
            anchors.ContinuityPillPoint,
            screenOffsetX: offsetX,
            screenOffsetY: offsetY,
            labelText,
            EdgeAccentColor,
            passed,
            highlighted,
            out _,
            minWidth: 84f,
            height: 22f);
    }

    private void DrawOuterEdgeTag(DisplayPipeline display, RhinoViewport viewport, bool isStart)
    {
        if (!TryComputeOuterEdgeTagLayout(viewport, isStart, out _, out float offsetX, out float offsetY, out string labelText, out var corner))
            return;

        var id = isStart ? AlignHandleId.StartOuterEdgeTag : AlignHandleId.EndOuterEdgeTag;
        bool highlighted = ActiveHandle == id || HoveredHandle == id;
        bool isSkew = Definition is not null &&
            (isStart ? Definition.Parameters.StartOuterEdge : Definition.Parameters.EffectiveEndOuterEdge) == AlignOuterEdgeMode.Skew;

        ConduitPrimitives.DrawContinuityPillTag(
            display,
            corner.Origin,
            offsetX,
            offsetY,
            labelText,
            isSkew ? SkewRedColor : EdgeAccentColor,
            passed: true,
            highlighted,
            out _,
            minWidth: 74f,
            height: 20f);
    }

    private bool EvaluateContinuityPass(ContinuityOrder target, bool hasSurface)
    {
        if (Output?.Diagnostics is not { } diag)
            return false;

        var m = diag.Metrics;
        double g0Tol = System.Math.Max(ModelAbsoluteTolerance, 1e-6);
        bool g0Ok = m.MaxPositionError <= g0Tol;
        if (!hasSurface)
            return g0Ok;

        bool g1Ok = target < ContinuityOrder.G1 || m.MaxTangentAngleDeg <= 0.1;
        bool g2Ok = target < ContinuityOrder.G2
            || m.MaxCurvatureAbsoluteError <= 1e-3
            || (Definition?.G2Metric == G2MetricMode.RelativePercent
                ? m.MaxCurvatureRelativeError <= 0.02
                : m.MaxCurvatureAliasError <= 0.05);
        bool g3Ok = target < ContinuityOrder.G3 || m.MaxCurvatureRateError <= 0.02;
        return g0Ok && g1Ok && g2Ok && g3Ok;
    }

    private string FormatContinuityPillLabel(ContinuityOrder cont, bool hasSurface)
    {
        if (Output?.Diagnostics is not { } diag)
            return $"G{(int)cont}";

        var m = diag.Metrics;
        if (!hasSurface || cont == ContinuityOrder.G0)
            return $"G0 · {m.MaxPositionError:F4}";

        return cont switch
        {
            ContinuityOrder.G1 => $"G1 · {m.MaxTangentAngleDeg:F2}°",
            ContinuityOrder.G2 => Definition?.G2Metric == G2MetricMode.RelativePercent
                ? $"G2 · {m.MaxCurvatureRelativeError * 100.0:F1}%"
                : $"G2 · {m.MaxCurvatureAliasError:F3}",
            _ => $"G3 · {m.MaxCurvatureRateError:F3}"
        };
    }

    private static DeviationCombOptions BuildCombOptions(AlignDefinition def, AlignSolveOutput output)
    {
        double activeLen = System.Math.Max(output.HandleAnchors?.ActiveEdgeLength ?? 10.0, 1.0);
        double maxHeight = System.Math.Clamp(activeLen * 0.18, 1.0, 50.0);
        double scale = def.CombScale > 0.0 ? def.CombScale * (maxHeight * 0.25) : 0.0;

        return new DeviationCombOptions
        {
            ScaleFactor = scale,
            MaxDisplayHeight = maxHeight,
            DrawEnvelope = true,
            DrawPeakTag = true,
            OnlyDrawPeakBadgeWhenExceedingTolerance = true
        };
    }

    private void UnionScaleHandle(ref BoundingBox bbox, AlignHandleId id)
    {
        if (!TryGetScaleArrowAnchor(id, out var anchor))
            return;

        UnionValidPoint(ref bbox, anchor.BaseOrigin);
        UnionValidPoint(ref bbox, anchor.HandlePosition);
    }

    private static void UnionValidPoint(ref BoundingBox bbox, Point3d pt)
    {
        if (pt.IsValid)
            bbox.Union(pt);
    }
}
