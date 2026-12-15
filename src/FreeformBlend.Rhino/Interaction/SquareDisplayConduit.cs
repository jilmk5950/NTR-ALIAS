using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Square;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// DisplayConduit for Alias-style 4-sided Square surfacing:
/// draws optional CV control hull, 4 color-coded boundary highlight curves,
/// 4 clickable midpoint continuity pill tags with hover highlight, and
/// real-time 4-edge deviation combs (ToolDefined / G0 / G1 / G2).
/// </summary>
public sealed class SquareDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly SurfaceBoundarySide[] EdgeSides =
    [
        SurfaceBoundarySide.SouthVMin, // Edge 1 (S, v = 0)
        SurfaceBoundarySide.EastUMax,  // Edge 2 (E, u = 1)
        SurfaceBoundarySide.NorthVMax, // Edge 3 (N, v = 1)
        SurfaceBoundarySide.WestUMin   // Edge 4 (W, u = 0)
    ];

    private readonly DisplayMaterial _previewMaterial;
    private readonly DeviationCombStation[][] _cachedCombs = new DeviationCombStation[4][];
    private SquareSolveOutput? _combCacheOutput;
    private AlignContinuityCheckType _combCacheCheck;
    private G2MetricMode _combCacheG2Metric;
    private double _combCachePosTol;
    private bool _combCacheValid;
    private bool _disposed;

    public SquareDefinition? Definition { get; set; }
    public SquareSolveOutput? Output { get; set; }
    public bool HasLiveDocumentObject { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalObjectId { get; set; } = Guid.Empty;

    /// <summary>0-based hovered edge continuity pill index (0..3), or -1 when none.</summary>
    public int HoveredEdgeIndex { get; set; } = -1;

    public SquareDisplayConduit()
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

    public void InvalidateCombCache()
    {
        _combCacheValid = false;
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
    /// Computes the screen-space hit rectangle for the specified 0-based edge continuity pill (0..3).
    /// Shared by both <see cref="DrawOverlay"/> and <see cref="SquareMouseCallback"/> so clicks match pixels.
    /// </summary>
    public bool TryGetEdgePillHitRect(
        RhinoViewport viewport,
        int edgeIndex,
        out RectangleF rect,
        out string labelText,
        out bool passed)
    {
        return TryComputeEdgePillLayout(viewport, edgeIndex, out rect, out _, out _, out labelText, out passed);
    }

    private bool TryComputeEdgePillLayout(
        RhinoViewport viewport,
        int edgeIndex,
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

        if (edgeIndex < 0 || edgeIndex > 3 ||
            Definition is not { ShowContinuityLabels: true } def ||
            Output is not { SolveResult.Success: true } output)
        {
            return false;
        }

        Point3d anchorPt = output.EdgeMidpoints[edgeIndex];
        if (!anchorPt.IsValid)
            return false;

        bool hasSurface = output.EdgeHasSurface[edgeIndex];
        var reqCont = def.Parameters.GetEdge(edgeIndex).Continuity;
        var effCont = SquareParameters.ResolveEffectiveContinuity(reqCont, hasSurface);
        var metrics = output.SolveResult.GetEdgeMetrics(edgeIndex);

        passed = EvaluateEdgePass(effCont, hasSurface, metrics, def.G2Metric, ModelAbsoluteTolerance);
        labelText = FormatEdgePillLabel(edgeIndex, effCont, passed);

        // Push pill outward away from the patch centroid in screen space so the 4 pills stay uncluttered.
        Point3d centroid = output.ResolvedLoop.Centroid;
        Vector3d outward3d = centroid.IsValid ? (anchorPt - centroid) : Vector3d.Unset;
        double refLen = EstimateLoopReferenceLength(output);

        (float fallbackX, float fallbackY) = edgeIndex switch
        {
            0 => (0f, 1f),   // South
            1 => (1f, 0f),   // East
            2 => (0f, -1f),  // North
            _ => (-1f, 0f)   // West
        };

        (float nx, float ny) = ProjectOutwardScreenDir(viewport, anchorPt, outward3d, fallbackX, fallbackY, refLen);

        const float minWidth = 72f;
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

    public static bool EvaluateEdgePass(
        SquareEdgeContinuity effectiveContinuity,
        bool hasSurface,
        BoundaryContinuityMetrics metrics,
        G2MetricMode g2Metric,
        double modelAbsoluteTolerance)
    {
        if (effectiveContinuity == SquareEdgeContinuity.Free)
            return true;

        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);
        if (metrics.MaxPositionError > g0Tol)
            return false;

        if (effectiveContinuity >= SquareEdgeContinuity.G1 && hasSurface)
        {
            if (metrics.MaxTangentAngleDeg > 0.1)
                return false;
        }

        if (effectiveContinuity >= SquareEdgeContinuity.G2 && hasSurface)
        {
            bool g2Ok = metrics.MaxCurvatureAbsoluteError <= 1e-5 ||
                        (g2Metric == G2MetricMode.AliasNormalized
                            ? metrics.MaxCurvatureAliasError <= 0.05
                            : metrics.MaxCurvatureRelativeError <= 0.02);
            if (!g2Ok)
                return false;
        }

        return true;
    }

    private static string FormatEdgePillLabel(int edgeIndex, SquareEdgeContinuity effCont, bool passed)
    {
        int num = edgeIndex + 1;
        if (effCont == SquareEdgeContinuity.Free)
            return $"{num}: Free";

        string contText = effCont switch
        {
            SquareEdgeContinuity.G0 => "G0",
            SquareEdgeContinuity.G1 => "G1",
            SquareEdgeContinuity.G2 => "G2",
            _ => "Free"
        };
        string mark = passed ? "✓" : "✗";
        return $"{num}: {contText} {mark}";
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
                    Curve? crv = output.GetEdgeCurve(i);
                    if (crv is not null)
                        bbox.Union(crv.GetBoundingBox(false));

                    Point3d mid = output.EdgeMidpoints[i];
                    if (mid.IsValid)
                        bbox.Union(mid);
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

    private void DrawOverlayCore(DisplayPipeline display, SquareDefinition def, SquareSolveOutput output)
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

        // 2. 4 color-coded boundary highlight curves
        var colors = MultiBoundaryPreviewConduit.DefaultBoundaryColors;
        for (int i = 0; i < 4; i++)
        {
            Curve? crv = output.GetEdgeCurve(i);
            if (crv is null)
                continue;

            bool isHovered = HoveredEdgeIndex == i;
            Color col = colors[i % colors.Length];
            int thickness = isHovered ? 4 : 2;
            display.DrawCurve(crv, col, thickness);
        }

        // 3. 4-edge deviation combs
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

        // 4. 4 edge midpoint continuity pill tags
        if (def.ShowContinuityLabels)
        {
            for (int i = 0; i < 4; i++)
            {
                if (!TryComputeEdgePillLayout(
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
                bool highlighted = HoveredEdgeIndex == i;
                ConduitPrimitives.DrawContinuityPillTag(
                    display,
                    output.EdgeMidpoints[i],
                    offX,
                    offY,
                    labelText,
                    accent,
                    passed,
                    highlighted,
                    out _,
                    minWidth: 72f,
                    height: 22f);
            }
        }
    }

    private void EnsureCombCache(SquareDefinition def, SquareSolveOutput output)
    {
        double posTol = System.Math.Max(ModelAbsoluteTolerance, 1e-6);
        var check = def.Parameters.ContinuityCheck;
        var g2Metric = def.G2Metric;

        if (_combCacheValid &&
            ReferenceEquals(_combCacheOutput, output) &&
            _combCacheCheck == check &&
            _combCacheG2Metric == g2Metric &&
            System.Math.Abs(_combCachePosTol - posTol) <= 1e-12)
        {
            return;
        }

        _combCacheOutput = output;
        _combCacheCheck = check;
        _combCacheG2Metric = g2Metric;
        _combCachePosTol = posTol;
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
            bool hasSurface = output.EdgeHasSurface[i];
            var reqCont = def.Parameters.GetEdge(i).Continuity;
            var effCont = SquareParameters.ResolveEffectiveContinuity(reqCont, hasSurface);
            var samples = output.BoundaryInput.GetEdge(i).Samples;

            _cachedCombs[i] = BuildEdgeCombStations(
                surface,
                EdgeSides[i],
                samples,
                effCont,
                hasSurface,
                check,
                g2Metric,
                posTol);
        }
    }

    private static DeviationCombStation[] BuildEdgeCombStations(
        BSplineSurfaceData surface,
        SurfaceBoundarySide side,
        EdgeSample[] samples,
        SquareEdgeContinuity effCont,
        bool hasSurface,
        AlignContinuityCheckType checkType,
        G2MetricMode g2Metric,
        double posTol)
    {
        if (samples.Length == 0)
            return Array.Empty<DeviationCombStation>();

        // Determine which continuity order to visualize on this edge.
        int targetOrder;
        switch (checkType)
        {
            case AlignContinuityCheckType.G0:
                targetOrder = 0;
                break;
            case AlignContinuityCheckType.G1:
                targetOrder = hasSurface ? 1 : 0;
                break;
            case AlignContinuityCheckType.G2:
            case AlignContinuityCheckType.G3:
                targetOrder = hasSurface ? 2 : 0;
                break;
            default: // ToolDefined
                if (effCont == SquareEdgeContinuity.Free)
                    return Array.Empty<DeviationCombStation>();
                targetOrder = effCont switch
                {
                    SquareEdgeContinuity.G0 => 0,
                    SquareEdgeContinuity.G1 => hasSurface ? 1 : 0,
                    SquareEdgeContinuity.G2 => hasSurface ? 2 : 0,
                    _ => 0
                };
                break;
        }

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
        double absErr = System.Math.Abs(blendKappaN - parentKappaN);

        if (absErr <= 1e-5)
        {
            value = 0.0;
            return;
        }

        if (g2Metric == G2MetricMode.AliasNormalized)
        {
            double sumMag = System.Math.Abs(blendKappaN) + System.Math.Abs(parentKappaN);
            value = sumMag > 1e-6 ? System.Math.Clamp(absErr / sumMag, 0.0, 1.0) : 0.0;
            peakLabel = $"{value:F3}";
        }
        else
        {
            double denom = System.Math.Max(System.Math.Abs(parentKappaN), 1e-4);
            value = absErr / denom;
            peakLabel = $"{value * 100.0:F1}%";
        }
    }

    private static DeviationCombOptions BuildCombOptions(SquareDefinition def, SquareSolveOutput output)
    {
        double refLen = EstimateLoopReferenceLength(output);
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

    private static double EstimateLoopReferenceLength(SquareSolveOutput output)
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
