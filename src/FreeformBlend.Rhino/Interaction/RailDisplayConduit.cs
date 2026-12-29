using System;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Rail;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Viewport handle identifier for Curve Segments partial-range sliding arrows (1-Gen mode).
/// </summary>
public enum RailRangeHandleKind
{
    None = 0,
    Rail1Start = 1,
    Rail1End = 2,
    Rail2Start = 3,
    Rail2End = 4,
    Gen1Start = 5,
    Gen1End = 6
}

/// <summary>
/// DisplayConduit for Alias-style Rail surfacing:
/// draws optional CV control hull, active color-coded boundary highlight curves (Gen 1/2, Rail 1/2),
/// clickable midpoint continuity pill tags, real-time boundary deviation combs,
/// Curve Segments blue bidirectional sliding arrows (1-Gen mode),
/// and Alias-style corner Warning Arrows (10x tighter internal G0 check).
/// </summary>
public sealed class RailDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly SurfaceBoundarySide[] SlotSides =
    [
        SurfaceBoundarySide.WestUMin,  // Slot 0: Gen 1  (u = 0)
        SurfaceBoundarySide.EastUMax,  // Slot 1: Gen 2  (u = 1)
        SurfaceBoundarySide.SouthVMin, // Slot 2: Rail 1 (v = 0)
        SurfaceBoundarySide.NorthVMax  // Slot 3: Rail 2 (v = 1)
    ];

    private static readonly string[] SlotShortNames = ["G1", "G2", "R1", "R2"];

    private readonly DisplayMaterial _previewMaterial;
    private readonly DeviationCombStation[][] _cachedCombs = new DeviationCombStation[4][];
    private RailSolveOutput? _combCacheOutput;
    private AlignContinuityCheckType _combCacheCheck;
    private G2MetricMode _combCacheG2Metric;
    private double _combCachePosTol;
    private RailEdgeContinuity _combCacheCont0;
    private RailEdgeContinuity _combCacheCont1;
    private RailEdgeContinuity _combCacheCont2;
    private RailEdgeContinuity _combCacheCont3;
    private bool _combCacheValid;
    private bool _disposed;

    public RailDefinition? Definition { get; set; }
    public RailSolveOutput? Output { get; set; }
    public bool HasLiveDocumentObject { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalObjectId { get; set; } = Guid.Empty;

    /// <summary>0-based hovered boundary slot index (0=Gen1..3=Rail2), or -1 when none.</summary>
    public int HoveredSlotIndex { get; set; } = -1;

    /// <summary>0-based hovered corner Warning Arrow index, or -1 when none.</summary>
    public int HoveredWarningIndex { get; set; } = -1;

    /// <summary>0-based corner Warning Arrow index currently showing an expanded gap bubble, or -1.</summary>
    public int InspectedWarningIndex { get; set; } = -1;

    /// <summary>Currently hovered Curve Segments sliding arrow handle.</summary>
    public RailRangeHandleKind HoveredRangeHandle { get; set; } = RailRangeHandleKind.None;

    /// <summary>Currently dragged Curve Segments sliding arrow handle.</summary>
    public RailRangeHandleKind ActiveRangeHandle { get; set; } = RailRangeHandleKind.None;

    /// <summary>Active Rhino Osnap hit shown while dragging a Curve Segments sliding arrow.</summary>
    public CurveOsnapHit? ActiveOsnapHit { get; set; }

    public RailDisplayConduit()
    {
        _previewMaterial = new DisplayMaterial(Color.FromArgb(65, 165, 225), transparency: 0.25)
        {
            Specular = Color.White,
            Shine = 0.6,
            IsTwoSided = true
        };
        for (int i = 0; i < 4; i++)
            _cachedCombs[i] = Array.Empty<DeviationCombStation>();
    }

    public void InvalidateCombCache() => _combCacheValid = false;

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        Enabled = false;
        _previewMaterial.Dispose();
    }

    /// <summary>
    /// Computes the screen-space hit rectangle for the specified 0-based boundary continuity pill (0=Gen1..3=Rail2).
    /// </summary>
    public bool TryGetBoundaryPillHitRect(
        RhinoViewport viewport,
        int slotIndex,
        out RectangleF rect,
        out string labelText,
        out bool passed)
    {
        return TryComputeBoundaryPillLayout(viewport, slotIndex, out rect, out _, out _, out labelText, out passed);
    }

    /// <summary>
    /// Computes shared 3D/2D geometry for a corner Warning Arrow so rendering and hit-testing always match.
    /// </summary>
    private static bool TryGetWarningArrowGeometry(
        RhinoViewport viewport,
        RailCornerWarning warning,
        double refLen,
        out Point3d tip3d,
        out Point3d tail3d,
        out Point2d sTip,
        out Point2d sTail)
    {
        tip3d = warning.Position;
        tail3d = Point3d.Unset;
        sTip = Point2d.Unset;
        sTail = Point2d.Unset;

        if (!tip3d.IsValid || !ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, tip3d))
            return false;

        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, tip3d, refLen);
        Vector3d up = viewport.CameraUp;
        if (!up.Unitize())
            up = Vector3d.ZAxis;

        tail3d = tip3d + up * (worldPerPx * 24.0);
        sTip = viewport.WorldToClient(tip3d);
        sTail = viewport.WorldToClient(tail3d);
        return sTip.IsValid && sTail.IsValid;
    }

    /// <summary>
    /// Hit-tests Alias-style corner Warning Arrows in screen space (checks both the "!" badge at the tail
    /// and the full 2D arrow shaft segment so right-clicking anywhere on the indicator reliably inspects gap).
    /// </summary>
    public bool TryHitTestWarningArrow(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        out int warningIndex,
        out RailCornerWarning warning)
    {
        warningIndex = -1;
        warning = default;
        if (Output?.ResolvedTopology?.CornerWarnings is not { Length: > 0 } warnings)
            return false;

        double refLen = EstimateReferenceLength(Output);
        const double badgeRadiusPx = 18.0;
        const double shaftRadiusPx = 14.0;
        double bestDist = double.MaxValue;

        for (int i = 0; i < warnings.Length; i++)
        {
            if (!TryGetWarningArrowGeometry(viewport, warnings[i], refLen, out _, out _, out Point2d sTip, out Point2d sTail))
                continue;

            double badgeDist = MouseDragPrimitives.Dist2D(screenX - sTail.X, screenY - sTail.Y);
            double shaftDist = MouseDragPrimitives.DistanceToSegment2D(screenX, screenY, sTip.X, sTip.Y, sTail.X, sTail.Y);

            bool hitBadge = badgeDist <= badgeRadiusPx;
            bool hitShaft = shaftDist <= shaftRadiusPx;
            if (!hitBadge && !hitShaft)
                continue;

            double scoreDist = hitBadge ? badgeDist : shaftDist;
            if (scoreDist < bestDist)
            {
                bestDist = scoreDist;
                warningIndex = i;
                warning = warnings[i];
            }
        }

        return warningIndex >= 0;
    }

    private bool TryComputeBoundaryPillLayout(
        RhinoViewport viewport,
        int slotIndex,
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

        if (slotIndex < 0 || slotIndex > 3 ||
            Definition is not { ShowContinuityLabels: true } def ||
            Output is not { SolveResult.Success: true } output ||
            !output.BoundaryActive[slotIndex])
        {
            return false;
        }

        Point3d anchorPt = output.BoundaryMidpoints[slotIndex];
        if (!anchorPt.IsValid)
            return false;

        bool hasSurface = output.BoundaryHasSurface[slotIndex];
        var effCont = ResolveEffectiveSlotContinuity(output, def, slotIndex, hasSurface);
        var metrics = output.SolveResult.GetBoundaryMetrics(slotIndex);

        passed = EvaluateBoundaryPassForCheck(
            def.Parameters.ContinuityCheck,
            effCont,
            hasSurface,
            metrics,
            def.G2Metric,
            ModelAbsoluteTolerance);
        labelText = FormatBoundaryPillLabel(slotIndex, effCont, passed);

        Point3d centroid = output.ResolvedTopology.Centroid;
        Vector3d outward3d = centroid.IsValid ? (anchorPt - centroid) : Vector3d.Unset;
        double refLen = EstimateReferenceLength(output);

        (float fallbackX, float fallbackY) = slotIndex switch
        {
            0 => (-1f, 0f),  // Gen 1 (West)
            1 => (1f, 0f),   // Gen 2 (East)
            2 => (0f, 1f),   // Rail 1 (South)
            _ => (0f, -1f)   // Rail 2 (North)
        };

        (float nx, float ny) = ProjectOutwardScreenDir(viewport, anchorPt, outward3d, fallbackX, fallbackY, refLen);

        const float minWidth = 76f;
        const float height = 22f;
        float estWidth = System.Math.Max(minWidth, labelText.Length * 7.2f + 26f);
        float halfExtent = 0.5f * (System.Math.Abs(nx) * estWidth + System.Math.Abs(ny) * height);
        float pushDist = 26f + halfExtent * 0.5f;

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

    public static RailEdgeContinuity ResolveEffectiveSlotContinuity(
        RailSolveOutput? output,
        RailDefinition def,
        int slotIndex,
        bool hasSurface)
    {
        if (output?.SolveResult?.EffectiveContinuities is { Length: >= 4 } effArr)
            return effArr[slotIndex];

        var reqCont = def.Parameters.GetBoundary(slotIndex).Continuity;
        return RailParameters.ResolveEffectiveContinuity(reqCont, def.Parameters.IsBoundaryActive(slotIndex), hasSurface);
    }

    /// <summary>
    /// Shared single-source-of-truth check order resolver used by both Deviation Comb rendering
    /// and the Control Window diagnostic badges. In ToolDefined mode, if a higher target order passes
    /// while a lower order fails (e.g. planar G2=0.000 but G1/G0 out of tolerance), falls back to the
    /// highest failing order so a failing boundary never draws an all-green comb.
    /// </summary>
    public static void ResolveCheckOrderForDisplay(
        AlignContinuityCheckType checkType,
        RailEdgeContinuity effectiveCont,
        bool hasSurface,
        BoundaryContinuityMetrics metrics,
        G2MetricMode g2Metric,
        double modelAbsoluteTolerance,
        out int displayOrder,
        out bool shouldEvaluate)
    {
        shouldEvaluate = true;
        switch (checkType)
        {
            case AlignContinuityCheckType.G0:
                displayOrder = 0;
                return;
            case AlignContinuityCheckType.G1:
                displayOrder = hasSurface ? 1 : 0;
                return;
            case AlignContinuityCheckType.G2:
            case AlignContinuityCheckType.G3:
                displayOrder = hasSurface ? 2 : 0;
                return;
            default:
                if (effectiveCont == RailEdgeContinuity.Free)
                {
                    displayOrder = 0;
                    shouldEvaluate = false;
                    return;
                }

                double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);
                bool g0Ok = metrics.MaxPositionError <= g0Tol;
                bool g1Ok = !hasSurface || effectiveCont < RailEdgeContinuity.G1 || metrics.MaxTangentAngleDeg <= 0.1;
                bool g2Ok = !hasSurface || effectiveCont < RailEdgeContinuity.G2 || IsG2WithinTolerance(metrics, g2Metric);

                int targetOrder = effectiveCont switch
                {
                    RailEdgeContinuity.G0 => 0,
                    RailEdgeContinuity.G1 => hasSurface ? 1 : 0,
                    RailEdgeContinuity.G2 => hasSurface ? 2 : 0,
                    _ => 0
                };

                if (targetOrder == 2 && g2Ok && !g1Ok)
                    displayOrder = 1;
                else if (targetOrder >= 1 && g1Ok && !g0Ok)
                    displayOrder = 0;
                else
                    displayOrder = targetOrder;
                return;
        }
    }

    public static bool EvaluateBoundaryPassForCheck(
        AlignContinuityCheckType checkType,
        RailEdgeContinuity effectiveContinuity,
        bool hasSurface,
        BoundaryContinuityMetrics metrics,
        G2MetricMode g2Metric,
        double modelAbsoluteTolerance)
    {
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);
        switch (checkType)
        {
            case AlignContinuityCheckType.G0:
                return metrics.MaxPositionError <= g0Tol;
            case AlignContinuityCheckType.G1:
                return metrics.MaxPositionError <= g0Tol && (!hasSurface || metrics.MaxTangentAngleDeg <= 0.1);
            case AlignContinuityCheckType.G2:
            case AlignContinuityCheckType.G3:
                return metrics.MaxPositionError <= g0Tol
                    && (!hasSurface || (metrics.MaxTangentAngleDeg <= 0.1 && IsG2WithinTolerance(metrics, g2Metric)));
            default:
                return EvaluateBoundaryPass(effectiveContinuity, hasSurface, metrics, g2Metric, modelAbsoluteTolerance);
        }
    }

    public static bool IsG2WithinTolerance(BoundaryContinuityMetrics metrics, G2MetricMode g2Metric) =>
        metrics.MaxCurvatureAbsoluteError <= 1e-5
        || (g2Metric == G2MetricMode.AliasNormalized
            ? metrics.MaxCurvatureAliasError <= 0.05
            : metrics.MaxCurvatureRelativeError <= 0.02);

    public static bool EvaluateBoundaryPass(
        RailEdgeContinuity effectiveContinuity,
        bool hasSurface,
        BoundaryContinuityMetrics metrics,
        G2MetricMode g2Metric,
        double modelAbsoluteTolerance)
    {
        if (effectiveContinuity == RailEdgeContinuity.Free)
            return true;

        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);
        if (metrics.MaxPositionError > g0Tol)
            return false;

        if (effectiveContinuity >= RailEdgeContinuity.G1 && hasSurface)
        {
            if (metrics.MaxTangentAngleDeg > 0.1)
                return false;
        }

        if (effectiveContinuity >= RailEdgeContinuity.G2 && hasSurface)
        {
            if (!IsG2WithinTolerance(metrics, g2Metric))
                return false;
        }

        return true;
    }

    private string FormatBoundaryPillLabel(int slotIndex, RailEdgeContinuity effCont, bool passed)
    {
        string prefix = (slotIndex == 1 && Definition?.Parameters.HasMultiGen == true)
            ? $"G{Definition.Parameters.EffectiveGenerationCount}"
            : SlotShortNames[slotIndex];
        if (effCont == RailEdgeContinuity.Free)
            return $"{prefix}: Free";

        string contText = effCont switch
        {
            RailEdgeContinuity.G0 => "G0",
            RailEdgeContinuity.G1 => "G1",
            RailEdgeContinuity.G2 => "G2",
            _ => "Free"
        };
        string mark = passed ? "✓" : "✗";
        return $"{prefix}: {contText} {mark}";
    }

    /// <summary>
    /// Computes viewport geometry for one Curve Segments sliding double arrow in 1-Gen mode.
    /// </summary>
    public bool TryGetRangeArrowGeometry(
        RhinoViewport viewport,
        RailRangeHandleKind handle,
        out Point3d anchorPt,
        out Vector3d inwardDir,
        out double halfLen,
        out bool drawNegative,
        out string hoverTag,
        out int slotIndex)
    {
        anchorPt = Point3d.Unset;
        inwardDir = Vector3d.Unset;
        halfLen = 0.0;
        drawNegative = false;
        hoverTag = string.Empty;
        slotIndex = -1;

        if (Definition is not { Parameters.HasEffectiveCurveSegments: true } def ||
            Output is not { SolveResult.Success: true } output)
        {
            return false;
        }

        var p = def.Parameters;
        bool isStart;
        double frac;
        string prefix;

        switch (handle)
        {
            case RailRangeHandleKind.Rail1Start:
                slotIndex = 2; isStart = true; frac = p.EffectiveRail1RangeStart; prefix = "R1 Start"; break;
            case RailRangeHandleKind.Rail1End:
                slotIndex = 2; isStart = false; frac = p.EffectiveRail1RangeEnd; prefix = "R1 End"; break;
            case RailRangeHandleKind.Rail2Start when p.IsBiRail:
                slotIndex = 3; isStart = true; frac = p.EffectiveRail2RangeStart; prefix = "R2 Start"; break;
            case RailRangeHandleKind.Rail2End when p.IsBiRail:
                slotIndex = 3; isStart = false; frac = p.EffectiveRail2RangeEnd; prefix = "R2 End"; break;
            case RailRangeHandleKind.Gen1Start when p.IsMonoRail:
                slotIndex = 0; isStart = true; frac = p.EffectiveGen1RangeStart; prefix = "G1 Start"; break;
            case RailRangeHandleKind.Gen1End when p.IsMonoRail:
                slotIndex = 0; isStart = false; frac = p.EffectiveGen1RangeEnd; prefix = "G1 End"; break;
            default:
                return false;
        }

        Curve? fullCrv = output.FullRangeCurves.Length > slotIndex ? output.FullRangeCurves[slotIndex] : null;
        if (fullCrv is null || !fullCrv.IsValid)
            return false;

        double totalLen = fullCrv.GetLength();
        if (totalLen <= 1e-6)
            return false;

        if (!fullCrv.NormalizedLengthParameter(frac, out double t))
            t = fullCrv.Domain.ParameterAt(frac);

        anchorPt = fullCrv.PointAt(t);
        inwardDir = fullCrv.TangentAt(t);
        if (!anchorPt.IsValid || !inwardDir.IsValid || !inwardDir.Unitize())
            return false;

        if (!isStart)
            inwardDir.Reverse();

        drawNegative = isStart ? frac > 0.005 : frac < 0.995;
        hoverTag = $"{prefix} {frac:F2}";
        double refWorldLen = System.Math.Max(totalLen * 0.1, 1.0);
        if (viewport.GetWorldToScreenScale(anchorPt, out double pxPerUnit) && pxPerUnit > 1e-6)
            halfLen = 26.0 / pxPerUnit;
        else
            halfLen = refWorldLen;

        return true;
    }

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
            if (Output is { } output)
            {
                if (output.Brep is not null)
                    bbox.Union(output.Brep.GetBoundingBox(false));

                ConduitPrimitives.UnionControlPoints(ref bbox, output.SolveResult.Surface);

                for (int i = 0; i < 4; i++)
                {
                    if (!output.BoundaryActive[i])
                        continue;

                    Curve? crv = output.BoundaryCurves[i];
                    if (crv is not null)
                        bbox.Union(crv.GetBoundingBox(false));

                    Point3d mid = output.BoundaryMidpoints[i];
                    if (mid.IsValid)
                        bbox.Union(mid);
                }

                for (int m = 0; m < output.InteriorGenCurves.Length; m++)
                {
                    Curve? ic = output.InteriorGenCurves[m];
                    if (ic is not null)
                        bbox.Union(ic.GetBoundingBox(false));
                }

                if (Definition is { Parameters.HasEffectiveCurveSegments: true })
                {
                    for (int i = 0; i < output.FullRangeCurves.Length; i++)
                    {
                        Curve? fc = output.FullRangeCurves[i];
                        if (fc is not null)
                            bbox.Union(fc.GetBoundingBox(false));
                    }
                }

                if (output.ResolvedTopology?.CornerWarnings is { Length: > 0 } warnings)
                {
                    for (int i = 0; i < warnings.Length; i++)
                    {
                        if (warnings[i].Position.IsValid)
                            bbox.Union(warnings[i].Position);
                    }
                }

                if (Definition is { ShowDeviationComb: true } def)
                {
                    EnsureCombCache(def, output);
                    var combOpts = BuildCombOptions(def, output);
                    for (int i = 0; i < 4; i++)
                        DeviationCombRenderer.IncludeInBoundingBox(ref bbox, _cachedCombs[i], combOpts);
                }
            }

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
            if (Output?.Brep is null)
                return;

            if (HasLiveDocumentObject)
            {
                if (IsDraggingWireframe)
                    e.Display.DrawBrepWires(Output.Brep, Color.FromArgb(40, 175, 255), 1);
                return;
            }

            e.Display.DrawBrepShaded(Output.Brep, _previewMaterial);
            e.Display.DrawBrepWires(Output.Brep, Color.FromArgb(20, 120, 200), 1);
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
            if (Definition is null || Output is null || !Output.SolveResult.Success)
                return;

            DrawOverlayCore(e.Display, Definition, Output);
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.DrawOverlay callback.
        }
    }

    private void DrawOverlayCore(DisplayPipeline display, RailDefinition def, RailSolveOutput output)
    {
        // 1. Optional CV Control Hull
        if (def.ShowControlPolygon && output.SolveResult.Surface is not null)
        {
            ConduitPrimitives.DrawControlHull(
                display,
                output.SolveResult.Surface,
                ConduitPrimitives.DefaultHullColor,
                ConduitPrimitives.DefaultCvColor,
                lineThickness: 1,
                cvPixelSize: 4,
                drawCvs: true);
        }

        // 2. Active color-coded boundary highlight curves
        var colors = MultiBoundaryPreviewConduit.DefaultBoundaryColors;
        for (int i = 0; i < 4; i++)
        {
            if (!output.BoundaryActive[i])
                continue;

            Curve? crv = output.BoundaryCurves[i];
            if (crv is null)
                continue;

            bool isHovered = HoveredSlotIndex == i;
            Color col = colors[i % colors.Length];
            display.DrawCurve(crv, col, isHovered ? 4 : 2);
        }

        // 2b. Interior generation curves (2+ multi-gen mode)
        if (output.InteriorGenCurves.Length > 0)
        {
            Color intCol = Color.FromArgb(135, 200, 245);
            for (int m = 0; m < output.InteriorGenCurves.Length; m++)
            {
                Curve? ic = output.InteriorGenCurves[m];
                if (ic is not null)
                    display.DrawCurve(ic, intCol, 2);
            }
        }

        // 2c. Curve Segments full guide curves + blue bidirectional sliding arrows (1-Gen mode)
        if (def.Parameters.HasEffectiveCurveSegments)
        {
            Color guideCol = Color.FromArgb(110, 140, 175);
            for (int i = 0; i < output.FullRangeCurves.Length; i++)
            {
                Curve? fc = output.FullRangeCurves[i];
                if (fc is not null)
                    display.DrawCurve(fc, guideCol, 1);
            }

            RailRangeHandleKind[] activeHandles = def.Parameters.IsBiRail
                ? [RailRangeHandleKind.Rail1Start, RailRangeHandleKind.Rail1End, RailRangeHandleKind.Rail2Start, RailRangeHandleKind.Rail2End]
                : [RailRangeHandleKind.Rail1Start, RailRangeHandleKind.Rail1End, RailRangeHandleKind.Gen1Start, RailRangeHandleKind.Gen1End];

            foreach (var hKind in activeHandles)
            {
                if (!TryGetRangeArrowGeometry(
                        display.Viewport, hKind,
                        out Point3d pt, out Vector3d dir, out double halfLen, out bool drawNeg, out string hoverTag, out _))
                {
                    continue;
                }

                bool hi = HoveredRangeHandle == hKind || ActiveRangeHandle == hKind;
                ConduitPrimitives.DrawAliasBlueDoubleArrow(
                    display, pt, dir, halfLen,
                    highlighted: hi,
                    drawPositiveArrow: true,
                    drawNegativeArrow: drawNeg,
                    drawCenterDot: true,
                    hoverTag: hoverTag);
            }

            CurveDragOsnapHelper.DrawOsnapIndicator(display, ActiveOsnapHit);
        }

        // 3. Deviation combs
        if (def.ShowDeviationComb)
        {
            EnsureCombCache(def, output);
            var combOpts = BuildCombOptions(def, output);
            for (int i = 0; i < 4; i++)
            {
                if (_cachedCombs[i].Length > 0)
                    DeviationCombRenderer.DrawComb(display, _cachedCombs[i], combOpts);
            }
        }

        // 4. Alias-style Corner Warning Arrows (10x tighter internal G0 warning)
        if (output.ResolvedTopology?.CornerWarnings is { Length: > 0 } warnings)
        {
            double refLen = EstimateReferenceLength(output);
            Color baseWarnCol = Color.FromArgb(245, 185, 35);
            Color hoverWarnCol = Color.FromArgb(255, 232, 95);
            for (int i = 0; i < warnings.Length; i++)
            {
                if (!TryGetWarningArrowGeometry(
                        display.Viewport,
                        warnings[i],
                        refLen,
                        out Point3d tip3d,
                        out Point3d tail3d,
                        out _,
                        out _))
                {
                    continue;
                }

                bool hovered = HoveredWarningIndex == i;
                bool inspected = InspectedWarningIndex == i;
                Color warnCol = (hovered || inspected) ? hoverWarnCol : baseWarnCol;
                double arrowSize = (hovered || inspected) ? 14.0 : 12.0;

                display.DrawArrow(new Line(tail3d, tip3d), warnCol, screenSize: arrowSize, relativeSize: 0.0);
                string dotText = inspected
                    ? $"{warnings[i].Label}: {warnings[i].Gap:F5}"
                    : "!";
                display.DrawDot(tail3d, dotText, warnCol, Color.Black);
            }
        }

        // 5. Boundary midpoint continuity pill tags
        if (def.ShowContinuityLabels)
        {
            for (int i = 0; i < 4; i++)
            {
                if (!TryComputeBoundaryPillLayout(
                        display.Viewport,
                        i,
                        out _,
                        out float offX,
                        out float offY,
                        out string labelText,
                        out bool passed))
                {
                    continue;
                }

                Color accent = colors[i % colors.Length];
                bool highlighted = HoveredSlotIndex == i;
                ConduitPrimitives.DrawContinuityPillTag(
                    display,
                    output.BoundaryMidpoints[i],
                    offX,
                    offY,
                    labelText,
                    accent,
                    passed,
                    highlighted,
                    out _,
                    minWidth: 76f,
                    height: 22f);
            }
        }
    }

    private void EnsureCombCache(RailDefinition def, RailSolveOutput output)
    {
        double posTol = System.Math.Max(ModelAbsoluteTolerance, 1e-6);
        var check = def.Parameters.ContinuityCheck;
        var g2Metric = def.G2Metric;
        var c0 = ResolveEffectiveSlotContinuity(output, def, 0, output.BoundaryHasSurface[0]);
        var c1 = ResolveEffectiveSlotContinuity(output, def, 1, output.BoundaryHasSurface[1]);
        var c2 = ResolveEffectiveSlotContinuity(output, def, 2, output.BoundaryHasSurface[2]);
        var c3 = ResolveEffectiveSlotContinuity(output, def, 3, output.BoundaryHasSurface[3]);

        if (_combCacheValid &&
            ReferenceEquals(_combCacheOutput, output) &&
            _combCacheCheck == check &&
            _combCacheG2Metric == g2Metric &&
            _combCacheCont0 == c0 &&
            _combCacheCont1 == c1 &&
            _combCacheCont2 == c2 &&
            _combCacheCont3 == c3 &&
            System.Math.Abs(_combCachePosTol - posTol) <= 1e-12)
        {
            return;
        }

        _combCacheOutput = output;
        _combCacheCheck = check;
        _combCacheG2Metric = g2Metric;
        _combCachePosTol = posTol;
        _combCacheCont0 = c0;
        _combCacheCont1 = c1;
        _combCacheCont2 = c2;
        _combCacheCont3 = c3;
        _combCacheValid = true;

        var surface = output.SolveResult.Surface;
        if (surface is null)
        {
            for (int i = 0; i < 4; i++)
                _cachedCombs[i] = Array.Empty<DeviationCombStation>();
            return;
        }

        for (int i = 0; i < 4; i++)
        {
            if (!output.BoundaryActive[i])
            {
                _cachedCombs[i] = Array.Empty<DeviationCombStation>();
                continue;
            }

            var boundary = output.BoundaryInput.GetBoundary(i);
            if (boundary is null || boundary.Samples.Length == 0)
            {
                _cachedCombs[i] = Array.Empty<DeviationCombStation>();
                continue;
            }

            bool hasSurface = output.BoundaryHasSurface[i];
            var effCont = ResolveEffectiveSlotContinuity(output, def, i, hasSurface);
            var metrics = output.SolveResult.GetBoundaryMetrics(i);

            _cachedCombs[i] = BuildBoundaryCombStations(
                surface,
                SlotSides[i],
                boundary.Samples,
                effCont,
                hasSurface,
                metrics,
                check,
                g2Metric,
                posTol);
        }
    }

    private static DeviationCombStation[] BuildBoundaryCombStations(
        BSplineSurfaceData surface,
        SurfaceBoundarySide side,
        EdgeSample[] samples,
        RailEdgeContinuity effCont,
        bool hasSurface,
        BoundaryContinuityMetrics metrics,
        AlignContinuityCheckType checkType,
        G2MetricMode g2Metric,
        double posTol)
    {
        if (samples.Length == 0)
            return Array.Empty<DeviationCombStation>();

        ResolveCheckOrderForDisplay(
            checkType, effCont, hasSurface, metrics, g2Metric, posTol,
            out int targetOrder, out bool shouldEvaluate);
        if (!shouldEvaluate)
            return Array.Empty<DeviationCombStation>();

        var canonical = AlignCanonicalizer.ToCanonical(surface, side, out _);
        var stations = new DeviationCombStation[samples.Length];

        for (int k = 0; k < samples.Length; k++)
        {
            var sample = samples[k];
            BSplineBasis.EvaluateSurface(
                canonical,
                sample.NormalizedU,
                0.0,
                out Vec3 p,
                out Vec3 su,
                out Vec3 sv,
                out _,
                out _,
                out Vec3 svv);

            Point3d pos = RhinoEdgeSampler.ToPoint3d(p);
            Vector3d spikeDir = sample.HasSurface && sample.SurfaceNormal.Length > 1e-9
                ? RhinoEdgeSampler.ToVector3d(sample.SurfaceNormal)
                : Vector3d.ZAxis;

            if (targetOrder == 0)
            {
                Vec3 diff = p - sample.Position;
                double err = diff.Length;
                if (err > 1e-9)
                    spikeDir = RhinoEdgeSampler.ToVector3d(diff / err);

                stations[k] = new DeviationCombStation(pos, spikeDir, err, posTol, $"{err:F4}");
            }
            else if (targetOrder == 1)
            {
                double tanAngleDeg = ComputeTangentAngleDeg(su, sv, sample);
                stations[k] = new DeviationCombStation(pos, spikeDir, tanAngleDeg, 0.1, $"{tanAngleDeg:F3}°");
            }
            else
            {
                ComputeCurvatureError(sv, svv, sample, g2Metric, out double val, out double tol, out string peakLabel);
                stations[k] = new DeviationCombStation(pos, spikeDir, val, tol, peakLabel);
            }
        }

        return stations;
    }

    private static double ComputeTangentAngleDeg(Vec3 su, Vec3 sv, EdgeSample sample)
    {
        if (!sample.HasSurface)
            return 0.0;

        double tanAngleDeg = 0.0;
        if (sv.TryUnitize(out var unitDep))
        {
            double sinAngle = System.Math.Clamp(System.Math.Abs(Vec3.Dot(unitDep, sample.SurfaceNormal)), 0.0, 1.0);
            tanAngleDeg = System.Math.Asin(sinAngle) * (180.0 / System.Math.PI);
            if (Vec3.Dot(unitDep, sample.CrossTangent) < 0.0)
                tanAngleDeg = 180.0 - tanAngleDeg;

            Vec3 blendNormal = Vec3.Cross(su, sv);
            if (blendNormal.TryUnitize(out var bn))
            {
                if (Vec3.Dot(bn, sample.SurfaceNormal) < 0.0 && Vec3.Dot(unitDep, sample.CrossTangent) >= 0.0)
                    bn = -bn;
                double normalAngleDeg = Vec3.AngleDegrees(bn, sample.SurfaceNormal);
                tanAngleDeg = System.Math.Max(tanAngleDeg, normalAngleDeg);
            }
        }

        return tanAngleDeg;
    }

    private static void ComputeCurvatureError(
        Vec3 sv,
        Vec3 svv,
        EdgeSample sample,
        G2MetricMode g2Metric,
        out double value,
        out double tolerance,
        out string peakLabel)
    {
        value = 0.0;
        tolerance = g2Metric == G2MetricMode.AliasNormalized ? 0.05 : 0.02;
        peakLabel = g2Metric == G2MetricMode.AliasNormalized ? "0.000" : "0.0%";

        if (!sample.HasSurface)
            return;

        double svLenSq = sv.LengthSquared;
        if (svLenSq <= 1e-12 || !sv.ProjectOntoPlane(sample.SurfaceNormal).TryUnitize(out var tanDir))
            return;

        double blendKappaN = Vec3.Dot(svv, sample.SurfaceNormal) / svLenSq;
        double parentKappaN = sample.NormalCurvatureAlong(tanDir);
        ContinuityAnalyzer.ComputeCurvatureErrors(blendKappaN, parentKappaN, out _, out double aliasErr, out double relErr);

        if (g2Metric == G2MetricMode.AliasNormalized)
        {
            value = aliasErr;
            peakLabel = $"{value:F3}";
        }
        else
        {
            value = relErr;
            peakLabel = $"{value * 100.0:F1}%";
        }
    }

    private static DeviationCombOptions BuildCombOptions(RailDefinition def, RailSolveOutput output)
    {
        double refLen = EstimateReferenceLength(output);
        double maxHeight = System.Math.Clamp(refLen * 0.14, 0.25, 40.0);
        double scale = def.CombScale > 0.0 ? def.CombScale * maxHeight * 0.35 : 0.0;

        return new DeviationCombOptions
        {
            ScaleFactor = scale,
            MaxDisplayHeight = maxHeight,
            DrawEnvelope = true,
            DrawPeakTag = true,
            OnlyDrawPeakBadgeWhenExceedingTolerance = true
        };
    }

    private static double EstimateReferenceLength(RailSolveOutput output)
    {
        BoundingBox bb = output.Brep.GetBoundingBox(false);
        if (bb.IsValid && bb.Diagonal.Length > 1e-4)
            return bb.Diagonal.Length;
        return 10.0;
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
}
