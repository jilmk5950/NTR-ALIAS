using System;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Interactive 3D/2D viewport handle identifiers for Symmetry Plane Align.
/// </summary>
public enum SymmetryAlignHandleId
{
    None = 0,
    ContinuityPill = 1,
    StartTangentScale = 2,
    CenterTangentScale = 3,
    EndTangentScale = 4,
    StartCurvatureScale = 5,
    CenterCurvatureScale = 6,
    EndCurvatureScale = 7,
    StartG3Scale = 8,
    CenterG3Scale = 9,
    EndG3Scale = 10
}

/// <summary>
/// DisplayConduit for Symmetry Plane Align (Surface and Curve):
/// draws translucent symmetry reference plane grid, optional Mirror Preview (shaded surface or curve),
/// aligned CV hull and optional green Proxy hull, cross-symmetry deviation comb, clickable 2D continuity pill,
/// and Plan A G1/G2/G3 bidirectional scale arrows (3/6/9 for Surface, 1/2/3 for Curve).
/// </summary>
public sealed class SymmetryAlignDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly Color TangentArrowColor = Color.FromArgb(30, 210, 145);
    private static readonly Color TangentShaftColor = Color.FromArgb(14, 95, 68);
    private static readonly Color CurvatureArrowColor = Color.FromArgb(45, 175, 248);
    private static readonly Color CurvatureShaftColor = Color.FromArgb(18, 68, 120);
    private static readonly Color G3ArrowColor = Color.FromArgb(195, 110, 245);
    private static readonly Color G3ShaftColor = Color.FromArgb(78, 35, 115);
    private static readonly Color HighlightShaftColor = Color.FromArgb(205, 165, 20);
    private static readonly Color PlaneBorderColor = Color.FromArgb(150, 95, 190, 240);
    private static readonly Color MirrorWireColor = Color.FromArgb(70, 180, 230);
    private static readonly Color MirrorCurveColor = Color.FromArgb(80, 205, 245);
    private static readonly Color EdgeAccentColor = Color.FromArgb(65, 195, 255);

    private readonly DisplayMaterial _previewMaterial;
    private readonly DisplayMaterial _mirrorMaterial;
    private readonly DisplayMaterial _planeMaterial;
    private bool _disposed;

    public SymmetryAlignDefinition? Definition { get; set; }
    public SymmetryAlignSolveOutput? Output { get; set; }
    public BSplineSurfaceData? OriginalCoreSurface { get; set; }
    public BSplineCurveData? OriginalCoreCurve { get; set; }
    public bool HasLiveDocumentObject { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalObjectId { get; set; } = Guid.Empty;
    public SymmetryAlignHandleId HoveredHandle { get; set; } = SymmetryAlignHandleId.None;
    public SymmetryAlignHandleId ActiveHandle { get; set; } = SymmetryAlignHandleId.None;

    public SymmetryAlignDisplayConduit()
    {
        _previewMaterial = new DisplayMaterial(Color.FromArgb(65, 165, 225), transparency: 0.25)
        {
            Specular = Color.White,
            Shine = 0.6,
            IsTwoSided = true
        };
        _mirrorMaterial = new DisplayMaterial(Color.FromArgb(85, 175, 220), transparency: 0.48)
        {
            BackDiffuse = Color.FromArgb(85, 175, 220),
            BackTransparency = 0.48,
            Specular = Color.FromArgb(220, 240, 255),
            Shine = 0.45,
            IsTwoSided = true
        };
        _planeMaterial = new DisplayMaterial(Color.FromArgb(140, 205, 245), transparency: 0.90)
        {
            BackDiffuse = Color.FromArgb(140, 205, 245),
            BackTransparency = 0.90,
            Emission = Color.FromArgb(110, 185, 235),
            BackEmission = Color.FromArgb(110, 185, 235),
            Specular = Color.Black,
            BackSpecular = Color.Black,
            Shine = 0.0,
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
        _mirrorMaterial.Dispose();
        _planeMaterial.Dispose();
    }

    public bool TryGetContinuityPillHitRect(
        RhinoViewport viewport,
        out RectangleF rect,
        out string labelText,
        out bool passed)
    {
        return TryComputeContinuityPillLayout(viewport, out rect, out _, out _, out labelText, out passed);
    }

    public bool TryGetScaleArrowAnchor(SymmetryAlignHandleId id, out AlignScaleArrowAnchor anchor)
    {
        anchor = default;
        if (Definition is null || Output?.HandleAnchors is not { } a)
            return false;

        var cont = Definition.Parameters.Continuity;
        bool isCurve = Definition.IsCurve;

        switch (id)
        {
            case SymmetryAlignHandleId.StartTangentScale when cont >= ContinuityOrder.G1:
                anchor = a.StartTangentArrow;
                break;
            case SymmetryAlignHandleId.CenterTangentScale when !isCurve && cont >= ContinuityOrder.G1:
                anchor = a.CenterTangentArrow;
                break;
            case SymmetryAlignHandleId.EndTangentScale when !isCurve && cont >= ContinuityOrder.G1:
                anchor = a.EndTangentArrow;
                break;

            case SymmetryAlignHandleId.StartCurvatureScale when cont >= ContinuityOrder.G2:
                anchor = a.StartCurvatureArrow;
                break;
            case SymmetryAlignHandleId.CenterCurvatureScale when !isCurve && cont >= ContinuityOrder.G2:
                anchor = a.CenterCurvatureArrow;
                break;
            case SymmetryAlignHandleId.EndCurvatureScale when !isCurve && cont >= ContinuityOrder.G2:
                anchor = a.EndCurvatureArrow;
                break;

            case SymmetryAlignHandleId.StartG3Scale when cont >= ContinuityOrder.G3:
                anchor = a.StartG3Arrow;
                break;
            case SymmetryAlignHandleId.CenterG3Scale when !isCurve && cont >= ContinuityOrder.G3:
                anchor = a.CenterG3Arrow;
                break;
            case SymmetryAlignHandleId.EndG3Scale when !isCurve && cont >= ContinuityOrder.G3:
                anchor = a.EndG3Arrow;
                break;

            default:
                return false;
        }

        return anchor.IsValid;
    }

    public bool TryGetScaleArrowSegment(
        RhinoViewport viewport,
        SymmetryAlignHandleId id,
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
        bool isCenter = id is SymmetryAlignHandleId.CenterTangentScale
            or SymmetryAlignHandleId.CenterCurvatureScale
            or SymmetryAlignHandleId.CenterG3Scale;

        double halfPx = isCenter ? 19.0 : 15.5;
        double halfLen = System.Math.Min(halfPx * worldPerPx, activeLen * 0.16);
        if (halfLen <= 1e-6)
            halfLen = System.Math.Max(anchor.BaseArmLength * 0.15, 1e-4);

        segA = anchor.HandlePosition - axis * halfLen;
        segB = anchor.HandlePosition + axis * halfLen;
        return segA.IsValid && segB.IsValid;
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
            // Never throw out of Rhino's native DisplayConduit callback.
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
            if (Definition?.MirrorPreview == true && Output?.MirroredBrep is { } mirBrep)
                bbox.Union(mirBrep.GetBoundingBox(false));
            if (Output?.PreviewCurve is { } crv)
                bbox.Union(crv.GetBoundingBox(false));
            if (Definition?.MirrorPreview == true && Output?.MirroredCurve is { } mirCrv)
                bbox.Union(mirCrv.GetBoundingBox(false));

            ConduitPrimitives.UnionControlPoints(ref bbox, OriginalCoreSurface);
            ConduitPrimitives.UnionControlPoints(ref bbox, Output?.SurfaceResult?.Surface);

            if (Output?.HandleAnchors is { } anchors)
            {
                if (Definition?.ShowSymmetryPlane == true && anchors.PlaneCenter.IsValid && anchors.PlaneHalfExtent > 0.0)
                {
                    Vector3d x = new(anchors.ResolvedPlane.XAxis.X, anchors.ResolvedPlane.XAxis.Y, anchors.ResolvedPlane.XAxis.Z);
                    Vector3d y = new(anchors.ResolvedPlane.YAxis.X, anchors.ResolvedPlane.YAxis.Y, anchors.ResolvedPlane.YAxis.Z);
                    if (x.Unitize() && y.Unitize())
                    {
                        double h = anchors.PlaneHalfExtent;
                        bbox.Union(anchors.PlaneCenter + x * h + y * h);
                        bbox.Union(anchors.PlaneCenter - x * h - y * h);
                    }
                }

                if (anchors.ContinuityPillPoint.IsValid)
                    bbox.Union(anchors.ContinuityPillPoint);
            }

            if (Definition is { IsCurve: false, ShowDeviationComb: true } && Output is { Success: true })
            {
                var stations = Output.GetActiveCombStations(Definition.Parameters.ContinuityCheck, Definition.Parameters.Continuity);
                DeviationCombRenderer.IncludeInBoundingBox(ref bbox, stations, BuildCombOptions(Definition, Output));
            }

            if (bbox.IsValid)
                e.IncludeBoundingBox(bbox);
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit callback.
        }
    }

    protected override void PostDrawObjects(DrawEventArgs e)
    {
        try
        {
            base.PostDrawObjects(e);
            if (Definition is null || Output is null || !Output.Success)
                return;

            // 1. Subtle translucent symmetry plane fill (optional)
            if (Definition.ShowSymmetryPlane && Output.HandleAnchors is { } anchors)
                DrawSymmetryPlaneQuad(e.Display, anchors);

            // 2. Main preview geometry (when no live document object is active or during wireframe drag)
            if (Definition.IsCurve)
            {
                if (Output.PreviewCurve is not null && (!HasLiveDocumentObject || IsDraggingWireframe))
                    e.Display.DrawCurve(Output.PreviewCurve, Color.FromArgb(40, 175, 255), 2);

                if (Definition.MirrorPreview && Output.MirroredCurve is not null)
                    e.Display.DrawCurve(Output.MirroredCurve, MirrorCurveColor, 2);
            }
            else
            {
                if (Output.PreviewBrep is not null)
                {
                    if (!HasLiveDocumentObject)
                    {
                        e.Display.DrawBrepShaded(Output.PreviewBrep, _previewMaterial);
                        e.Display.DrawBrepWires(Output.PreviewBrep, Color.FromArgb(20, 120, 200), 1);
                    }
                    else if (IsDraggingWireframe)
                    {
                        e.Display.DrawBrepWires(Output.PreviewBrep, Color.FromArgb(40, 175, 255), 1);
                    }
                }

                if (Definition.MirrorPreview && Output.MirroredBrep is not null)
                {
                    e.Display.DrawBrepShaded(Output.MirroredBrep, _mirrorMaterial);
                    e.Display.DrawBrepWires(Output.MirroredBrep, MirrorWireColor, 1);
                }
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit callback.
        }
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        try
        {
            base.DrawOverlay(e);
            if (Definition is null || Output is null || !Output.Success)
                return;

            DisplayPipeline display = e.Display;
            RhinoViewport viewport = display.Viewport;
            var p = Definition.Parameters;

            // 1. Symmetry reference plane outer border (optional)
            if (Definition.ShowSymmetryPlane && Output.HandleAnchors is { } anchors)
                DrawSymmetryPlaneBorder(display, anchors);

            // 2. Optional original Proxy hull
            if (Definition.EnableProxyDisplay)
            {
                if (!Definition.IsCurve && OriginalCoreSurface is not null)
                {
                    ConduitPrimitives.DrawControlHull(
                        display, OriginalCoreSurface,
                        ConduitPrimitives.ProxyHullColor, ConduitPrimitives.ProxyCvColor,
                        lineThickness: 1, cvPixelSize: 3, drawCvs: false);
                }
                else if (Definition.IsCurve && OriginalCoreCurve is not null)
                {
                    DrawCurveControlHull(display, OriginalCoreCurve, ConduitPrimitives.ProxyHullColor, ConduitPrimitives.ProxyCvColor, drawCvs: false);
                }
            }

            // 3. Aligned CV control hull
            if (Definition.ShowControlPolygon)
            {
                if (!Definition.IsCurve && Output.SurfaceResult?.Surface is not null)
                {
                    ConduitPrimitives.DrawControlHull(
                        display, Output.SurfaceResult.Surface,
                        ConduitPrimitives.DefaultHullColor, ConduitPrimitives.DefaultCvColor,
                        lineThickness: 1, cvPixelSize: 4, drawCvs: true);
                }
                else if (Definition.IsCurve && Output.CurveResult?.Curve is not null)
                {
                    DrawCurveControlHull(display, Output.CurveResult.Curve, ConduitPrimitives.DefaultHullColor, ConduitPrimitives.DefaultCvColor, drawCvs: true);
                }
            }

            // 4. Cross-symmetry-plane deviation comb (Surface)
            if (!Definition.IsCurve && Definition.ShowDeviationComb)
            {
                var stations = Output.GetActiveCombStations(p.ContinuityCheck, p.Continuity);
                if (stations.Length > 0)
                    DeviationCombRenderer.DrawComb(display, stations, BuildCombOptions(Definition, Output));
            }

            // 5. Plan A G1/G2/G3 bidirectional scale arrows
            if (p.Continuity >= ContinuityOrder.G1)
            {
                DrawScaleArrow(display, viewport, SymmetryAlignHandleId.StartTangentScale, TangentArrowColor, TangentShaftColor, Definition.IsCurve ? "Tan" : "Start Tan");
                if (!Definition.IsCurve)
                {
                    DrawScaleArrow(display, viewport, SymmetryAlignHandleId.CenterTangentScale, TangentArrowColor, TangentShaftColor, "Mid Tan");
                    DrawScaleArrow(display, viewport, SymmetryAlignHandleId.EndTangentScale, TangentArrowColor, TangentShaftColor, "End Tan");
                }
            }

            if (p.Continuity >= ContinuityOrder.G2)
            {
                DrawScaleArrow(display, viewport, SymmetryAlignHandleId.StartCurvatureScale, CurvatureArrowColor, CurvatureShaftColor, Definition.IsCurve ? "G2" : "Start G2");
                if (!Definition.IsCurve)
                {
                    DrawScaleArrow(display, viewport, SymmetryAlignHandleId.CenterCurvatureScale, CurvatureArrowColor, CurvatureShaftColor, "Mid G2");
                    DrawScaleArrow(display, viewport, SymmetryAlignHandleId.EndCurvatureScale, CurvatureArrowColor, CurvatureShaftColor, "End G2");
                }
            }

            if (p.Continuity >= ContinuityOrder.G3)
            {
                DrawScaleArrow(display, viewport, SymmetryAlignHandleId.StartG3Scale, G3ArrowColor, G3ShaftColor, Definition.IsCurve ? "G3" : "Start G3");
                if (!Definition.IsCurve)
                {
                    DrawScaleArrow(display, viewport, SymmetryAlignHandleId.CenterG3Scale, G3ArrowColor, G3ShaftColor, "Mid G3");
                    DrawScaleArrow(display, viewport, SymmetryAlignHandleId.EndG3Scale, G3ArrowColor, G3ShaftColor, "End G3");
                }
            }

            // 6. Clickable 2D continuity pill
            DrawContinuityPill(display, viewport);
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit callback.
        }
    }

    private void DrawSymmetryPlaneQuad(DisplayPipeline display, SymmetryHandleAnchors anchors)
    {
        if (!TryGetPlaneFrame(anchors, out Point3d c, out Vector3d x, out Vector3d y, out double h))
            return;

        using var quad = new Mesh();
        quad.Vertices.Add(c - x * h - y * h);
        quad.Vertices.Add(c + x * h - y * h);
        quad.Vertices.Add(c + x * h + y * h);
        quad.Vertices.Add(c - x * h + y * h);
        quad.Faces.AddFace(0, 1, 2, 3);
        quad.Normals.ComputeNormals();
        display.DrawMeshShaded(quad, _planeMaterial);
    }

    private static void DrawSymmetryPlaneBorder(DisplayPipeline display, SymmetryHandleAnchors anchors)
    {
        if (!TryGetPlaneFrame(anchors, out Point3d c, out Vector3d x, out Vector3d y, out double h))
            return;

        Point3d p00 = c - x * h - y * h;
        Point3d p10 = c + x * h - y * h;
        Point3d p11 = c + x * h + y * h;
        Point3d p01 = c - x * h + y * h;

        display.DrawPolyline([p00, p10, p11, p01, p00], PlaneBorderColor, 1);
    }

    private static bool TryGetPlaneFrame(
        SymmetryHandleAnchors anchors,
        out Point3d center,
        out Vector3d xAxis,
        out Vector3d yAxis,
        out double halfExtent)
    {
        center = anchors.PlaneCenter;
        halfExtent = anchors.PlaneHalfExtent;
        xAxis = new Vector3d(anchors.ResolvedPlane.XAxis.X, anchors.ResolvedPlane.XAxis.Y, anchors.ResolvedPlane.XAxis.Z);
        yAxis = new Vector3d(anchors.ResolvedPlane.YAxis.X, anchors.ResolvedPlane.YAxis.Y, anchors.ResolvedPlane.YAxis.Z);

        return center.IsValid && halfExtent > 1e-6 && xAxis.Unitize() && yAxis.Unitize();
    }

    private static void DrawCurveControlHull(
        DisplayPipeline display,
        BSplineCurveData curve,
        Color hullColor,
        Color cvColor,
        bool drawCvs)
    {
        int n = curve.ControlPoints.Length;
        if (n < 2)
            return;

        var pts = new Point3d[n];
        for (int i = 0; i < n; i++)
        {
            Vec3 cp = curve.ControlPoints[i];
            pts[i] = new Point3d(cp.X, cp.Y, cp.Z);
        }

        display.DrawPolyline(pts, hullColor, 1);
        if (drawCvs)
        {
            for (int i = 0; i < n; i++)
            {
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, pts[i]))
                    display.DrawPoint(pts[i], PointStyle.ControlPoint, 4, cvColor);
            }
        }
    }

    private void DrawScaleArrow(
        DisplayPipeline display,
        RhinoViewport viewport,
        SymmetryAlignHandleId id,
        Color arrowColor,
        Color shaftColor,
        string lengthPrefix)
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
        bool isCenter = id is SymmetryAlignHandleId.CenterTangentScale
            or SymmetryAlignHandleId.CenterCurvatureScale
            or SymmetryAlignHandleId.CenterG3Scale;

        if (highlighted && anchor.BaseOrigin.IsValid && anchor.HandlePosition.IsValid &&
            anchor.BaseOrigin.DistanceToSquared(anchor.HandlePosition) > 1e-10)
        {
            display.DrawDottedLine(anchor.BaseOrigin, anchor.HandlePosition, ConduitPrimitives.HighlightGoldColor);
        }

        string hoverTag = $"{lengthPrefix}: {anchor.CurrentLength:F2}";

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

    private void DrawContinuityPill(DisplayPipeline display, RhinoViewport viewport)
    {
        if (Output?.HandleAnchors is not { } anchors)
            return;

        if (!TryComputeContinuityPillLayout(viewport, out _, out float offsetX, out float offsetY, out string labelText, out bool passed))
            return;

        bool highlighted = ActiveHandle == SymmetryAlignHandleId.ContinuityPill || HoveredHandle == SymmetryAlignHandleId.ContinuityPill;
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
        offsetY = -36f;
        labelText = string.Empty;
        passed = true;

        if (Definition is null || Output?.HandleAnchors is not { } anchors || !anchors.ContinuityPillPoint.IsValid)
            return false;

        var cont = Definition.Parameters.Continuity;
        passed = EvaluateContinuityPass(cont);
        labelText = FormatContinuityPillLabel(cont);

        Point2d o2d = viewport.WorldToClient(anchors.ContinuityPillPoint);
        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, anchors.ContinuityPillPoint, System.Math.Max(anchors.ActiveEdgeLength, 1e-3));
        Vector3d outDir = anchors.ContinuityPillOutwardDir;
        if (outDir.IsValid && outDir.Unitize())
        {
            Point2d p2d = viewport.WorldToClient(anchors.ContinuityPillPoint + outDir * System.Math.Max(worldPerPx * 24.0, 1e-3));
            if (o2d.IsValid && p2d.IsValid)
            {
                double dx = p2d.X - o2d.X;
                double dy = p2d.Y - o2d.Y;
                double len = System.Math.Sqrt(dx * dx + dy * dy);
                if (len > 1e-2 && double.IsFinite(len))
                {
                    offsetX = (float)(dx / len * 42.0);
                    offsetY = (float)(dy / len * 42.0);
                }
            }
        }

        return ConduitPrimitives.TryComputeContinuityPillRect(
            viewport, anchors.ContinuityPillPoint, offsetX, offsetY, labelText, out rect, out _, minWidth: 84f, height: 22f);
    }

    private bool EvaluateContinuityPass(ContinuityOrder target)
    {
        double g0Tol = System.Math.Max(ModelAbsoluteTolerance, 1e-6);

        if (Definition?.IsCurve == true && Output?.CurveResult?.Diagnostics is { } cd)
        {
            bool g0Ok = cd.PositionError <= g0Tol;
            bool g1Ok = target < ContinuityOrder.G1 || cd.TangentAngleDeg <= 0.1;
            bool g2Ok = target < ContinuityOrder.G2
                || cd.CurvatureAbsoluteError <= 1e-3
                || (Definition.G2Metric == G2MetricMode.RelativePercent
                    ? cd.CurvatureRelativeError <= 0.02
                    : cd.CurvatureAliasError <= 0.05);
            bool g3Ok = target < ContinuityOrder.G3 || cd.CurvatureRateError <= 0.02;
            return g0Ok && g1Ok && g2Ok && g3Ok;
        }

        if (Output?.SurfaceResult?.Diagnostics is { } sd)
        {
            var m = sd.Metrics;
            bool g0Ok = m.MaxPositionError <= g0Tol;
            bool g1Ok = target < ContinuityOrder.G1 || m.MaxTangentAngleDeg <= 0.1;
            bool g2Ok = target < ContinuityOrder.G2
                || m.MaxCurvatureAbsoluteError <= 1e-3
                || (Definition?.G2Metric == G2MetricMode.RelativePercent
                    ? m.MaxCurvatureRelativeError <= 0.02
                    : m.MaxCurvatureAliasError <= 0.05);
            bool g3Ok = target < ContinuityOrder.G3 || m.MaxCurvatureRateError <= 0.02;
            return g0Ok && g1Ok && g2Ok && g3Ok;
        }

        return true;
    }

    private string FormatContinuityPillLabel(ContinuityOrder cont)
    {
        if (Definition?.IsCurve == true && Output?.CurveResult?.Diagnostics is { } cd)
        {
            return cont switch
            {
                ContinuityOrder.G0 => $"Sym G0 · {cd.PositionError:F4}",
                ContinuityOrder.G1 => $"Sym G1 · {cd.TangentAngleDeg:F2}°",
                ContinuityOrder.G2 => Definition.G2Metric == G2MetricMode.RelativePercent
                    ? $"Sym G2 · {cd.CurvatureRelativeError * 100.0:F1}%"
                    : $"Sym G2 · {cd.CurvatureAliasError:F3}",
                _ => $"Sym G3 · {cd.CurvatureRateError:F3}"
            };
        }

        if (Output?.SurfaceResult?.Diagnostics is { } sd)
        {
            var m = sd.Metrics;
            return cont switch
            {
                ContinuityOrder.G0 => $"Sym G0 · {m.MaxPositionError:F4}",
                ContinuityOrder.G1 => $"Sym G1 · {m.MaxTangentAngleDeg:F2}°",
                ContinuityOrder.G2 => Definition?.G2Metric == G2MetricMode.RelativePercent
                    ? $"Sym G2 · {m.MaxCurvatureRelativeError * 100.0:F1}%"
                    : $"Sym G2 · {m.MaxCurvatureAliasError:F3}",
                _ => $"Sym G3 · {m.MaxCurvatureRateError:F3}"
            };
        }

        return $"Sym G{(int)cont}";
    }

    private static DeviationCombOptions BuildCombOptions(SymmetryAlignDefinition def, SymmetryAlignSolveOutput output)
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
}
