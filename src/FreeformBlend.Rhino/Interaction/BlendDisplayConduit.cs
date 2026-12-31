using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Identifiers for interactive 3D viewport handles.
/// </summary>
public enum BlendHandleId
{
    None = 0,
    FormFactor1 = 1,
    FormFactor2 = 2,
    Side1RangeStart = 3,
    Side1RangeEnd = 4,
    Side2RangeStart = 5,
    Side2RangeEnd = 6,
    Side1ParamStart = 7,
    Side2ParamStart = 8,
    Crown = 9,
    CustomAngleS1Start = 10,
    CustomAngleS1End = 11,
    CustomAngleS2Start = 12,
    CustomAngleS2End = 13,
    CustomScaleS1Start = 14,
    CustomScaleS1Mid = 15,
    CustomScaleS1End = 16,
    CustomScaleS2Start = 17,
    CustomScaleS2Mid = 18,
    CustomScaleS2End = 19,
    CustomCv = 20,
    CustomCvAxisV = 21,
    CustomCvAxisU = 22,
    CustomCvAxisN = 23,
    FlipSide1Tangent = 24,
    FlipSide2Tangent = 25,
    Side1ParamEnd = 26,
    Side2ParamEnd = 27,
    ShortPathS1Start = 28,
    ShortPathS1End = 29,
    ShortPathS2Start = 30,
    ShortPathS2End = 31,
    ShortPathS1Mid = 32,
    ShortPathS2Mid = 33,
    Side1ContinuityPill = 34,
    Side2ContinuityPill = 35,
    StartFlowBadge = 36,
    EndFlowBadge = 37
}

/// <summary>
/// Custom DisplayConduit drawing live shaded preview, CV control hull, 3D Shape/FormFactor arrows,
/// Custom (VSR) corner angle protractors / 6 station arrows / draggable CVs,
/// Modify Range grips, Modify Parameter contact-line sliders, and G0/G1/G2/G3 continuity badges.
/// </summary>
public sealed class BlendDisplayConduit : DisplayConduit, IDisposable
{
    public const double CustomScaleArrowDisplayRatio = 0.62;
    public const double FlipArrowTargetPixels = 46.0;

    public static readonly Color Side1PinkColor = Color.FromArgb(240, 82, 172);
    public static readonly Color Side2YellowColor = Color.FromArgb(245, 205, 38);
    public static readonly Color FlowBlueColor = Color.FromArgb(28, 128, 255);

    private static readonly BlendHandleId[] AllHandleIds = Enum.GetValues<BlendHandleId>();

    private readonly DisplayMaterial _previewMaterial;
    private readonly DisplayMaterial _protractorDiscMaterial;
    private readonly DisplayMaterial _protractorSectorMaterial;
    private readonly List<Line> _hullLinesBuffer = new();
    private readonly List<Point3d> _editableCvPointsBuffer = new();
    private readonly List<Point3d> _boundaryCvPointsBuffer = new();

    private struct RangeArrowCacheEntry
    {
        public RhinoBlendOutput? Output;
        public double InsetWorld;
        public Point3d Center;
        public Vector3d Axis;
    }

    private readonly RangeArrowCacheEntry[] _rangeArrowCache = new RangeArrowCacheEntry[4];
    private bool _disposed;

    public BlendDefinition? Definition { get; set; }
    public RhinoBlendOutput? Output { get; set; }
    public bool HasLiveDocumentObject { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public double ModelAbsoluteTolerance { get; set; } = 0.001;
    public Guid HiddenOriginalBlendId { get; set; } = Guid.Empty;
    public HashSet<Guid> HiddenOriginalBlendIds { get; } = new();
    public HashSet<Guid> HiddenTrimParentIds { get; } = new();
    public BlendHandleId HoveredHandle { get; set; } = BlendHandleId.None;
    public BlendHandleId ActiveHandle { get; set; } = BlendHandleId.None;
    public CurveOsnapHit? ActiveOsnapHit { get; set; }

    // Active / hovered / selected CV indices when BlendControl == Custom.
    public int HoveredCvU { get; set; } = -1;
    public int HoveredCvV { get; set; } = -1;
    public int SelectedCvU { get; set; } = -1;
    public int SelectedCvV { get; set; } = -1;
    public HashSet<(int U, int V)> SelectedCvs { get; } = new();
    public int ActiveCvU { get; set; } = -1;
    public int ActiveCvV { get; set; } = -1;

    public void ClearSelectedCvs()
    {
        SelectedCvs.Clear();
        SelectedCvU = -1;
        SelectedCvV = -1;
    }

    public BlendDisplayConduit()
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
        if (_disposed) return;
        _disposed = true;
        Enabled = false;
        _previewMaterial.Dispose();
        _protractorDiscMaterial.Dispose();
        _protractorSectorMaterial.Dispose();
    }

    public bool TryGetActiveCvGizmoAxes(
        out int uIdx, out int vIdx,
        out Point3d origin,
        out Vector3d vAxis,
        out Vector3d uAxis,
        out Vector3d nAxis,
        out bool normalLocked,
        out double arrowLen)
    {
        uIdx = -1;
        vIdx = -1;
        origin = Point3d.Unset;
        vAxis = Vector3d.Unset;
        uAxis = Vector3d.Unset;
        nAxis = Vector3d.Unset;
        normalLocked = true;
        arrowLen = 0.0;

        if (Output is null || Definition is null || Definition.Parameters.BlendControl != BlendControlMode.Custom)
            return false;

        if (Output.SolveResult.PatchSurfaces is { Count: > 1 })
            return false;

        var surf = Output.SolveResult.Surface;
        // Prefer SelectedCv (persists after click); fall back to HoveredCv for hover preview.
        int i = SelectedCvU >= 0 ? SelectedCvU : HoveredCvU;
        int j = SelectedCvU >= 0 ? SelectedCvV : HoveredCvV;
        if (i < 0 || i >= surf.UCount || j <= 0 || j >= surf.VCount - 1)
            return false;

        SingleSpanBlendSolver.GetCvHullAxes(
            Output.Side1Input, Output.Side2Input, surf, Definition.Parameters,
            i, j,
            out Vec3 vDir, out Vec3 uDir, out Vec3 nDir, out normalLocked);

        uIdx = i;
        vIdx = j;
        origin = RhinoEdgeSampler.ToPoint3d(surf.ControlPoints[i, j]);
        vAxis = RhinoEdgeSampler.ToVector3d(vDir);
        uAxis = RhinoEdgeSampler.ToVector3d(uDir);
        nAxis = RhinoEdgeSampler.ToVector3d(nDir);
        arrowLen = System.Math.Max(Output.CrownMidChord * 0.048, 0.12);
        return true;
    }

    public CustomAngleHandleAnchor GetCustomAngleAnchor(BlendHandleId id)
    {
        if (Output is null) return default;
        return id switch
        {
            BlendHandleId.CustomAngleS1Start => Output.CustomAngleS1Start,
            BlendHandleId.CustomAngleS1End => Output.CustomAngleS1End,
            BlendHandleId.CustomAngleS2Start => Output.CustomAngleS2Start,
            BlendHandleId.CustomAngleS2End => Output.CustomAngleS2End,
            _ => default
        };
    }

    public CustomStationArrowAnchor GetCustomArrowAnchor(BlendHandleId id)
    {
        if (Output is null) return default;
        return id switch
        {
            BlendHandleId.CustomScaleS1Start => Output.CustomArrowS1Start,
            BlendHandleId.CustomScaleS1Mid => Output.CustomArrowS1Mid,
            BlendHandleId.CustomScaleS1End => Output.CustomArrowS1End,
            BlendHandleId.CustomScaleS2Start => Output.CustomArrowS2Start,
            BlendHandleId.CustomScaleS2Mid => Output.CustomArrowS2Mid,
            BlendHandleId.CustomScaleS2End => Output.CustomArrowS2End,
            _ => default
        };
    }

    public Point3d GetCustomAngleGripPoint(BlendHandleId id)
    {
        var a = GetCustomAngleAnchor(id);
        if (!a.Origin.IsValid || a.DialRadius <= 1e-6)
            return Point3d.Unset;
        // Place the draggable red rotation grip at the outer rim of the protractor dial,
        // swung cleanly outside the yellow scale arrow & corner CV so both handles never overlap!
        Vector3d gripDir = a.CurrentDir * System.Math.Cos(0.38) - a.InwardEdgeDir * System.Math.Sin(0.38);
        if (!gripDir.Unitize())
            gripDir = a.CurrentDir;
        return a.Origin + gripDir * a.DialRadius;
    }

    public Point3d GetHandleWorldPoint(BlendHandleId handleId)
    {
        if (Output is null || Definition is null)
            return Point3d.Unset;

        var p = Definition.Parameters;
        bool isCustom = p.BlendControl == BlendControlMode.Custom;

        double len1 = p.BlendControl == BlendControlMode.FormFactor
            ? Output.FormHandle1SolvedLength
            : Output.FormHandle1BaseLength * p.FormFactor1;
        double shape2 = p.SymmetricFormFactor ? p.FormFactor1 : p.FormFactor2;
        double len2 = p.BlendControl == BlendControlMode.FormFactor
            ? Output.FormHandle2SolvedLength
            : Output.FormHandle2BaseLength * shape2;

        return handleId switch
        {
            BlendHandleId.FormFactor1 => !isCustom ? Output.FormHandle1Origin + Output.FormHandle1Axis * len1 : Point3d.Unset,
            BlendHandleId.FormFactor2 => !isCustom ? Output.FormHandle2Origin + Output.FormHandle2Axis * len2 : Point3d.Unset,
            BlendHandleId.Side1RangeStart => p.ModifyRange ? Output.Side1StartPoint : Point3d.Unset,
            BlendHandleId.Side1RangeEnd => p.ModifyRange ? Output.Side1EndPoint : Point3d.Unset,
            BlendHandleId.Side2RangeStart => p.ModifyRange ? Output.Side2StartPoint : Point3d.Unset,
            BlendHandleId.Side2RangeEnd => p.ModifyRange ? Output.Side2EndPoint : Point3d.Unset,
            BlendHandleId.Side1ParamStart => p.ModifyParameter && Output.ParamSlideCurve1 is not null ? Output.Side1ParamStartPoint : Point3d.Unset,
            BlendHandleId.Side1ParamEnd => p.ModifyParameter && Output.ParamSlideCurve1 is not null ? Output.Side1ParamEndPoint : Point3d.Unset,
            BlendHandleId.Side2ParamStart => p.ModifyParameter && Output.ParamSlideCurve2 is not null ? Output.Side2ParamStartPoint : Point3d.Unset,
            BlendHandleId.Side2ParamEnd => p.ModifyParameter && Output.ParamSlideCurve2 is not null ? Output.Side2ParamEndPoint : Point3d.Unset,
            BlendHandleId.Crown => p.CrownMode != CrownMode.Off ? GetCrownArrowTip() : Point3d.Unset,
            BlendHandleId.CustomAngleS1Start => isCustom && p.Side1Continuity >= ContinuityOrder.G1 ? GetCustomAngleGripPoint(handleId) : Point3d.Unset,
            BlendHandleId.CustomAngleS1End => isCustom && p.Side1Continuity >= ContinuityOrder.G1 ? GetCustomAngleGripPoint(handleId) : Point3d.Unset,
            BlendHandleId.CustomAngleS2Start => isCustom && p.Side2Continuity >= ContinuityOrder.G1 ? GetCustomAngleGripPoint(handleId) : Point3d.Unset,
            BlendHandleId.CustomAngleS2End => isCustom && p.Side2Continuity >= ContinuityOrder.G1 ? GetCustomAngleGripPoint(handleId) : Point3d.Unset,
            BlendHandleId.CustomScaleS1Start => isCustom && p.Side1Continuity >= ContinuityOrder.G1 ? Output.CustomArrowS1Start.Origin + Output.CustomArrowS1Start.Axis * (Output.CustomArrowS1Start.SolvedLength * CustomScaleArrowDisplayRatio) : Point3d.Unset,
            BlendHandleId.CustomScaleS1Mid => isCustom && p.Side1Continuity >= ContinuityOrder.G1 ? Output.CustomArrowS1Mid.Origin + Output.CustomArrowS1Mid.Axis * (Output.CustomArrowS1Mid.SolvedLength * CustomScaleArrowDisplayRatio) : Point3d.Unset,
            BlendHandleId.CustomScaleS1End => isCustom && p.Side1Continuity >= ContinuityOrder.G1 ? Output.CustomArrowS1End.Origin + Output.CustomArrowS1End.Axis * (Output.CustomArrowS1End.SolvedLength * CustomScaleArrowDisplayRatio) : Point3d.Unset,
            BlendHandleId.CustomScaleS2Start => isCustom && p.Side2Continuity >= ContinuityOrder.G1 ? Output.CustomArrowS2Start.Origin + Output.CustomArrowS2Start.Axis * (Output.CustomArrowS2Start.SolvedLength * CustomScaleArrowDisplayRatio) : Point3d.Unset,
            BlendHandleId.CustomScaleS2Mid => isCustom && p.Side2Continuity >= ContinuityOrder.G1 ? Output.CustomArrowS2Mid.Origin + Output.CustomArrowS2Mid.Axis * (Output.CustomArrowS2Mid.SolvedLength * CustomScaleArrowDisplayRatio) : Point3d.Unset,
            BlendHandleId.CustomScaleS2End => isCustom && p.Side2Continuity >= ContinuityOrder.G1 ? Output.CustomArrowS2End.Origin + Output.CustomArrowS2End.Axis * (Output.CustomArrowS2End.SolvedLength * CustomScaleArrowDisplayRatio) : Point3d.Unset,
            BlendHandleId.FlipSide1Tangent => HasAnySurface(Output.Side1Input) && p.Side1Continuity >= ContinuityOrder.G1
                ? Output.FlipTan1Origin + Output.FlipTan1Direction * (Output.FlipTan1Length * 0.65)
                : Point3d.Unset,
            BlendHandleId.FlipSide2Tangent => HasAnySurface(Output.Side2Input) && p.Side2Continuity >= ContinuityOrder.G1
                ? Output.FlipTan2Origin + Output.FlipTan2Direction * (Output.FlipTan2Length * 0.65)
                : Point3d.Unset,
            BlendHandleId.ShortPathS1Start => Output.Side1IsShortPathCos ? Output.ShortPathS1StartPoint : Point3d.Unset,
            BlendHandleId.ShortPathS1End => Output.Side1IsShortPathCos ? Output.ShortPathS1EndPoint : Point3d.Unset,
            BlendHandleId.ShortPathS1Mid => Output.Side1IsShortPathCos ? Output.ShortPathS1MidPoint : Point3d.Unset,
            BlendHandleId.ShortPathS2Start => Output.Side2IsShortPathCos ? Output.ShortPathS2StartPoint : Point3d.Unset,
            BlendHandleId.ShortPathS2End => Output.Side2IsShortPathCos ? Output.ShortPathS2EndPoint : Point3d.Unset,
            BlendHandleId.ShortPathS2Mid => Output.Side2IsShortPathCos ? Output.ShortPathS2MidPoint : Point3d.Unset,
            _ => Point3d.Unset
        };
    }

    public Point3d GetCrownArrowTip()
    {
        if (Output is null || Definition is null)
            return Point3d.Unset;

        double arrowLen = System.Math.Max(Output.CrownMidChord * 0.16, 0.2);
        Vector3d dir = Definition.Parameters.FlipCrown ? -Output.CrownAxis : Output.CrownAxis;
        return Output.CrownSurfacePoint + dir * arrowLen;
    }

    /// <summary>
    /// Computes a consistent world-space arrow length targeting <paramref name="targetPixels"/> on screen,
    /// matching FilletDisplayConduit so clicks match rendered handles across zoom levels.
    /// </summary>
    public static double ComputeHandleWorldLength(
        RhinoViewport viewport,
        Point3d origin,
        double worldHint,
        double targetPixels = FlipArrowTargetPixels)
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
    /// Computes the screen-space hit rectangle for Side 1 (Pink) or Side 2 (Yellow) continuity pill.
    /// Shared by DrawOverlay and BlendHandleMouseCallback so clicks match rendered pills pixel-for-pixel.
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
            out _,
            out labelText,
            out passed);
    }

    /// <summary>
    /// Computes the screen-space hit rectangle for clickable Start / End Flow Control pills
    /// matching FilletDisplayConduit's HUD style. Hidden on closed loops or during ShortPath mid drags.
    /// </summary>
    public bool TryGetFlowBadgeRect(
        RhinoViewport viewport,
        BlendHandleId id,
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

        if (Definition is not { } def || Output is not { } output)
            return false;

        if (ActiveHandle is BlendHandleId.ShortPathS1Mid or BlendHandleId.ShortPathS2Mid)
            return false;

        if (!TryEvaluateStartEndFlowAnchors(output, ModelAbsoluteTolerance,
                out Point3d startPt, out Vector3d startOutward,
                out Point3d endPt, out Vector3d endOutward))
        {
            return false;
        }

        var p = def.Parameters;
        Vector3d outward;
        float fallbackX;
        const float fallbackY = -0.85f;

        if (id == BlendHandleId.StartFlowBadge)
        {
            anchor = startPt;
            outward = startOutward;
            labelText = $"Start: {FormatFlowModeShort(p.StartAlign)}";
            fallbackX = -0.65f;
        }
        else if (id == BlendHandleId.EndFlowBadge)
        {
            anchor = endPt;
            outward = endOutward;
            labelText = $"End: {FormatFlowModeShort(p.EndAlign)}";
            fallbackX = 0.65f;
        }
        else
        {
            return false;
        }

        if (!anchor.IsValid)
            return false;

        double refLen = System.Math.Max(output.CrownMidChord, 1.0);
        (float nx, float ny) = ProjectOutwardScreenDir(
            viewport,
            anchor,
            outward,
            fallbackX: fallbackX,
            fallbackY: fallbackY,
            refLen: refLen);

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

    private bool TryComputeContinuityPillLayout(
        RhinoViewport viewport,
        bool isSide1,
        out RectangleF rect,
        out Point3d anchor,
        out float offsetX,
        out float offsetY,
        out string labelText,
        out bool passed)
    {
        rect = RectangleF.Empty;
        anchor = Point3d.Unset;
        offsetX = 0f;
        offsetY = 0f;
        labelText = string.Empty;
        passed = true;

        if (Definition is not { ShowContinuityLabels: true } def ||
            Output is not { } output)
        {
            return false;
        }

        if (ActiveHandle is BlendHandleId.ShortPathS1Mid or BlendHandleId.ShortPathS2Mid)
            return false;

        Point3d anchor1 = output.ContinuityLabel1Anchor.IsValid ? output.ContinuityLabel1Anchor : output.FormHandle1Origin;
        Point3d anchor2 = output.ContinuityLabel2Anchor.IsValid ? output.ContinuityLabel2Anchor : output.FormHandle2Origin;
        anchor = isSide1 ? anchor1 : anchor2;
        Point3d otherAnchor = isSide1 ? anchor2 : anchor1;
        if (!anchor.IsValid)
            return false;

        bool hasSurface = isSide1 ? HasAnySurface(output.Side1Input) : HasAnySurface(output.Side2Input);
        ContinuityOrder rawCont = isSide1 ? def.Parameters.Side1Continuity : def.Parameters.Side2Continuity;
        ContinuityOrder effectiveCont = hasSurface ? rawCont : ContinuityOrder.G0;
        BoundaryContinuityMetrics metrics = isSide1 ? output.SolveResult.Side1Metrics : output.SolveResult.Side2Metrics;
        passed = EvaluateContinuityPass(effectiveCont, metrics, def.G2Metric, ModelAbsoluteTolerance);

        string sideTag = isSide1 ? "S1" : "S2";
        string mark = passed ? "✓" : "✗";
        labelText = $"{sideTag}: {effectiveCont} {mark}";

        // Push pill outward away from the opposite rail (and away from the inward FormFactor arrow)
        // so S1/S2 pills never collide with the green FormFactor arrows or each other.
        Vector3d outward = otherAnchor.IsValid ? (anchor - otherAnchor) : Vector3d.Unset;
        (float nx, float ny) = ProjectOutwardScreenDir(
            viewport,
            anchor,
            outward,
            fallbackX: isSide1 ? -0.7f : 0.7f,
            fallbackY: -0.7f,
            refLen: System.Math.Max(output.CrownMidChord, 1.0));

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

    private static bool TryEvaluateStartEndFlowAnchors(
        RhinoBlendOutput output,
        double modelTol,
        out Point3d startPt,
        out Vector3d startOutward,
        out Point3d endPt,
        out Vector3d endOutward)
    {
        startPt = Point3d.Unset;
        startOutward = Vector3d.Unset;
        endPt = Point3d.Unset;
        endOutward = Vector3d.Unset;

        BSplineSurfaceData startSurf;
        BSplineSurfaceData endSurf;
        if (output.SolveResult.PatchSurfaces is { Count: > 1 } patches)
        {
            startSurf = patches[0];
            endSurf = patches[^1];
        }
        else
        {
            startSurf = output.SolveResult.Surface;
            endSurf = output.SolveResult.Surface;
        }

        if (startSurf is null || endSurf is null)
            return false;

        double sUMin = startSurf.UKnots[startSurf.UDegree];
        double sVMid = 0.5 * (startSurf.VKnots[startSurf.VDegree] + startSurf.VKnots[startSurf.VCount]);
        BSplineBasis.EvaluateSurface(startSurf, sUMin, sVMid, out Vec3 pStartVec, out Vec3 dUStartVec, out _, out _, out _, out _);

        double eUMax = endSurf.UKnots[endSurf.UCount];
        double eVMid = 0.5 * (endSurf.VKnots[endSurf.VDegree] + endSurf.VKnots[endSurf.VCount]);
        BSplineBasis.EvaluateSurface(endSurf, eUMax, eVMid, out Vec3 pEndVec, out Vec3 dUEndVec, out _, out _, out _, out _);

        startPt = RhinoEdgeSampler.ToPoint3d(pStartVec);
        endPt = RhinoEdgeSampler.ToPoint3d(pEndVec);
        if (!startPt.IsValid || !endPt.IsValid)
            return false;

        // Hide Start/End Flow badges on closed periodic blends where Start and End coincide.
        double closedTol = System.Math.Max(modelTol * 5.0, 1e-3);
        if (startPt.DistanceTo(endPt) <= closedTol)
            return false;

        startOutward = -RhinoEdgeSampler.ToVector3d(dUStartVec);
        endOutward = RhinoEdgeSampler.ToVector3d(dUEndVec);
        return true;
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

    public static bool EvaluateContinuityPass(
        ContinuityOrder effectiveTarget,
        BoundaryContinuityMetrics m,
        G2MetricMode g2Metric,
        double modelAbsoluteTolerance)
    {
        bool g0Ok = m.MaxPositionError <= System.Math.Max(modelAbsoluteTolerance, 1e-6);
        bool g1Ok = effectiveTarget < ContinuityOrder.G1 || m.MaxTangentAngleDeg <= 0.1;
        bool g2Ok = effectiveTarget < ContinuityOrder.G2
            || m.MaxCurvatureAbsoluteError <= 1e-3
            || (g2Metric == G2MetricMode.AliasNormalized
                ? m.MaxCurvatureAliasError <= 0.05
                : m.MaxCurvatureRelativeError <= 0.02);
        bool g3Ok = effectiveTarget < ContinuityOrder.G3 || m.MaxCurvatureRateError <= 0.02;
        return g0Ok && g1Ok && g2Ok && g3Ok;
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

    protected override void ObjectCulling(CullObjectEventArgs e)
    {
        base.ObjectCulling(e);
        if (e.RhinoObject is null)
            return;
        Guid id = e.RhinoObject.Id;
        if ((HiddenOriginalBlendId != Guid.Empty && id == HiddenOriginalBlendId) ||
            HiddenOriginalBlendIds.Contains(id) ||
            HiddenTrimParentIds.Contains(id))
        {
            e.CullObject = true;
        }
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        base.CalculateBoundingBox(e);
        if (Output is null)
            return;

        var bbox = BoundingBox.Empty;
        foreach (var b in Output.Breps)
        {
            if (b is not null)
                bbox.Union(b.GetBoundingBox(false));
        }
        foreach (BlendHandleId id in AllHandleIds)
        {
            if (id == BlendHandleId.None) continue;
            var pt = GetHandleWorldPoint(id);
            if (pt.IsValid)
                bbox.Union(pt);
        }

        // Include CV control hull points so close-up cameras never clip control polygons or CVs.
        if (Output.SolveResult.PatchSurfaces is { Count: > 1 } patches)
        {
            foreach (var patch in patches)
                UnionControlPoints(ref bbox, patch);
        }
        else
        {
            UnionControlPoints(ref bbox, Output.SolveResult.Surface);
        }

        // Include 1D Custom CV axis gizmo arrow tips when a CV is hovered or selected.
        if (TryGetActiveCvGizmoAxes(
                out _, out _, out Point3d gOrigin,
                out Vector3d gV, out Vector3d gU, out Vector3d gN,
                out bool gNormalLocked, out double gLen))
        {
            UnionValidPoint(ref bbox, gOrigin + gV * gLen);
            UnionValidPoint(ref bbox, gOrigin - gV * gLen);
            UnionValidPoint(ref bbox, gOrigin + gU * gLen);
            UnionValidPoint(ref bbox, gOrigin - gU * gLen);
            if (!gNormalLocked)
            {
                UnionValidPoint(ref bbox, gOrigin + gN * (gLen * 0.9));
                UnionValidPoint(ref bbox, gOrigin - gN * (gLen * 0.9));
            }
            UnionValidPoint(ref bbox, gOrigin + gN * (gLen * 0.65));
        }

        // Include Crown dashed guide axis endpoints when Crown is active.
        if (Definition?.Parameters.CrownMode != CrownMode.Off && Output.CrownSurfacePoint.IsValid)
        {
            double guideLen = System.Math.Max(Output.CrownMidChord * 0.22, 0.25);
            UnionValidPoint(ref bbox, Output.CrownSurfacePoint + Output.CrownAxis * guideLen);
            UnionValidPoint(ref bbox, Output.CrownSurfacePoint - Output.CrownAxis * guideLen);
        }

        // Include Modify Parameter slide and contact curve bounding boxes.
        if (Definition is null || Definition.Parameters.ModifyParameter)
        {
            UnionCurveBoundingBox(ref bbox, Output.ParamSlideCurve1);
            UnionCurveBoundingBox(ref bbox, Output.ParamSlideCurve1Start);
            UnionCurveBoundingBox(ref bbox, Output.ParamSlideCurve1End);
            UnionCurveBoundingBox(ref bbox, Output.ParamSlideCurve2);
            UnionCurveBoundingBox(ref bbox, Output.ParamSlideCurve2Start);
            UnionCurveBoundingBox(ref bbox, Output.ParamSlideCurve2End);
            UnionCurveBoundingBox(ref bbox, Output.ShiftedContactCurve1);
            UnionCurveBoundingBox(ref bbox, Output.ShiftedContactCurve2);
        }

        // Include clickable 3D red cross-tangent flip arrows.
        if (Definition is not null)
        {
            var p = Definition.Parameters;
            if (HasAnySurface(Output.Side1Input) && p.Side1Continuity >= ContinuityOrder.G1 && Output.FlipTan1Origin.IsValid)
            {
                UnionValidPoint(ref bbox, Output.FlipTan1Origin);
                UnionValidPoint(ref bbox, Output.FlipTan1Origin + Output.FlipTan1Direction * Output.FlipTan1Length);
            }
            if (HasAnySurface(Output.Side2Input) && p.Side2Continuity >= ContinuityOrder.G1 && Output.FlipTan2Origin.IsValid)
            {
                UnionValidPoint(ref bbox, Output.FlipTan2Origin);
                UnionValidPoint(ref bbox, Output.FlipTan2Origin + Output.FlipTan2Direction * Output.FlipTan2Length);
            }
        }

        if (ActiveOsnapHit is { Point.IsValid: true } osnapHit)
            bbox.Union(osnapHit.Point);

        UnionCurveBoundingBox(ref bbox, Output.FullEdgeCurve1);
        UnionCurveBoundingBox(ref bbox, Output.FullEdgeCurve2);

        if (bbox.IsValid)
            e.IncludeBoundingBox(bbox);
    }

    private static void UnionControlPoints(ref BoundingBox bbox, BSplineSurfaceData surf)
    {
        var cps = surf.ControlPoints;
        int uCount = surf.UCount;
        int vCount = surf.VCount;
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                Point3d pt = RhinoEdgeSampler.ToPoint3d(cps[i, j]);
                if (pt.IsValid)
                    bbox.Union(pt);
            }
        }
    }

    private static void UnionValidPoint(ref BoundingBox bbox, Point3d pt)
    {
        if (pt.IsValid)
            bbox.Union(pt);
    }

    private static void UnionCurveBoundingBox(ref BoundingBox bbox, Curve? curve)
    {
        if (curve is null)
            return;
        var curveBbox = curve.GetBoundingBox(false);
        if (curveBbox.IsValid)
            bbox.Union(curveBbox);
    }

    protected override void PostDrawObjects(DrawEventArgs e)
    {
        base.PostDrawObjects(e);
        if (Output is null)
            return;

        if (HasLiveDocumentObject)
        {
            // During WireframeOnDrag, draw crisp live wireframe while skipping heavy Rhino analysis-mesh rebuilds.
            if (IsDraggingWireframe)
            {
                foreach (var b in Output.Breps)
                    e.Display.DrawBrepWires(b, Color.FromArgb(40, 175, 255), 1);
            }
        }
        else
        {
            foreach (var b in Output.Breps)
            {
                e.Display.DrawBrepShaded(b, _previewMaterial);
                e.Display.DrawBrepWires(b, Color.FromArgb(20, 120, 200), 1);
            }
        }

        // Highlight Side 1 (Pink) and Side 2 (Yellow) parent edges & active contact rails matching FilletDisplayConduit.
        if (!Output.Side1IsShortPathCos && Output.FullEdgeCurve1 is not null)
            e.Display.DrawCurve(Output.FullEdgeCurve1, Side1PinkColor, 2);
        if (!Output.Side2IsShortPathCos && Output.FullEdgeCurve2 is not null)
            e.Display.DrawCurve(Output.FullEdgeCurve2, Side2YellowColor, 2);

        DrawContactRailHighlights(e.Display, Output);
    }

    private static void DrawContactRailHighlights(DisplayPipeline display, RhinoBlendOutput output)
    {
        if (output.SolveResult.PatchSurfaces is { Count: > 1 } patches)
        {
            foreach (var patch in patches)
                DrawSurfaceContactRails(display, patch);
        }
        else
        {
            DrawSurfaceContactRails(display, output.SolveResult.Surface);
        }
    }

    private static void DrawSurfaceContactRails(DisplayPipeline display, BSplineSurfaceData surf)
    {
        const int steps = 32;
        var s1Pts = new Point3d[steps + 1];
        var s2Pts = new Point3d[steps + 1];

        double uMin = surf.UKnots[surf.UDegree];
        double uMax = surf.UKnots[surf.UCount];
        double vMin = surf.VKnots[surf.VDegree];
        double vMax = surf.VKnots[surf.VCount];

        for (int k = 0; k <= steps; k++)
        {
            double u = uMin + (uMax - uMin) * k / steps;
            BSplineBasis.EvaluateSurface(surf, u, vMin, out Vec3 p1, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(surf, u, vMax, out Vec3 p2, out _, out _, out _, out _, out _);
            s1Pts[k] = RhinoEdgeSampler.ToPoint3d(p1);
            s2Pts[k] = RhinoEdgeSampler.ToPoint3d(p2);
        }

        display.DrawPolyline(s1Pts, Side1PinkColor, 3);
        display.DrawPolyline(s2Pts, Side2YellowColor, 3);
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        base.DrawOverlay(e);
        if (Output is null || Definition is null)
            return;

        var p = Definition.Parameters;
        bool isCustom = p.BlendControl == BlendControlMode.Custom;

        // 1. Optional CV Control Polygon & multi-patch internal seams
        if (Output.SolveResult.PatchSurfaces is { Count: > 1 } multiPatches)
        {
            DrawMultiPatchSeams(e.Display, multiPatches);
            if (Definition.ShowControlPolygon || isCustom)
            {
                foreach (var patch in multiPatches)
                    DrawControlPolygon(e.Display, patch, p, isCustom: false);
            }
        }
        else if (Definition.ShowControlPolygon || isCustom)
        {
            DrawControlPolygon(e.Display, Output.SolveResult.Surface, p, isCustom);
        }

        // 2. Shape / Form Factor 3D arrow handles OR Custom (VSR) 4 corner protractors + 6 yellow station arrows
        if (isCustom)
        {
            if (p.Side1Continuity >= ContinuityOrder.G1)
            {
                DrawCustomAngleProtractor(e.Display, BlendHandleId.CustomAngleS1Start, Output.CustomAngleS1Start);
                DrawCustomAngleProtractor(e.Display, BlendHandleId.CustomAngleS1End, Output.CustomAngleS1End);
                DrawCustomStationArrow(e.Display, BlendHandleId.CustomScaleS1Start, Output.CustomArrowS1Start);
                DrawCustomStationArrow(e.Display, BlendHandleId.CustomScaleS1Mid, Output.CustomArrowS1Mid);
                DrawCustomStationArrow(e.Display, BlendHandleId.CustomScaleS1End, Output.CustomArrowS1End);
            }

            if (p.Side2Continuity >= ContinuityOrder.G1)
            {
                DrawCustomAngleProtractor(e.Display, BlendHandleId.CustomAngleS2Start, Output.CustomAngleS2Start);
                DrawCustomAngleProtractor(e.Display, BlendHandleId.CustomAngleS2End, Output.CustomAngleS2End);
                DrawCustomStationArrow(e.Display, BlendHandleId.CustomScaleS2Start, Output.CustomArrowS2Start);
                DrawCustomStationArrow(e.Display, BlendHandleId.CustomScaleS2Mid, Output.CustomArrowS2Mid);
                DrawCustomStationArrow(e.Display, BlendHandleId.CustomScaleS2End, Output.CustomArrowS2End);
            }
        }
        else
        {
            double ff1 = p.BlendControl == BlendControlMode.FormFactor ? p.UnifiedFormFactor : p.FormFactor1;
            double ff2 = p.BlendControl == BlendControlMode.FormFactor
                ? p.UnifiedFormFactor
                : (p.SymmetricFormFactor ? p.FormFactor1 : p.FormFactor2);
            string tag1 = p.BlendControl == BlendControlMode.FormFactor ? $"FF: {ff1:F2}" : $"S1: {ff1:F2}";
            string tag2 = p.BlendControl == BlendControlMode.FormFactor ? $"FF: {ff2:F2}" : $"S2: {ff2:F2}";

            if (p.Side1Continuity >= ContinuityOrder.G1)
            {
                DrawFormFactorHandle(e.Display, BlendHandleId.FormFactor1,
                    Output.FormHandle1Origin, GetHandleWorldPoint(BlendHandleId.FormFactor1), tag1);
            }

            if (p.Side2Continuity >= ContinuityOrder.G1)
            {
                DrawFormFactorHandle(e.Display, BlendHandleId.FormFactor2,
                    Output.FormHandle2Origin, GetHandleWorldPoint(BlendHandleId.FormFactor2), tag2);
            }
        }

        // 3. Modify Parameter Alias-style blue cross-iso double-arrow handles at both ends
        //    (contact rails are highlighted in Side 1 Pink and Side 2 Yellow in PostDrawObjects)
        if (p.ModifyParameter)
        {
            if (Output.ParamSlideCurve1 is not null)
            {
                if (ActiveHandle == BlendHandleId.Side1ParamStart || HoveredHandle == BlendHandleId.Side1ParamStart)
                {
                    Curve? guide = Output.ParamSlideCurve1Start ?? Output.ParamSlideCurve1;
                    if (guide is not null) e.Display.DrawCurve(guide, Color.FromArgb(70, 195, 255), 1);
                }
                else if (ActiveHandle == BlendHandleId.Side1ParamEnd || HoveredHandle == BlendHandleId.Side1ParamEnd)
                {
                    Curve? guide = Output.ParamSlideCurve1End ?? Output.ParamSlideCurve1;
                    if (guide is not null) e.Display.DrawCurve(guide, Color.FromArgb(70, 195, 255), 1);
                }

                DrawAliasBlueDoubleArrow(e.Display, BlendHandleId.Side1ParamStart, isParamHandle: true, $"S1 Param: {p.Side1Parameter:F2}");
                DrawAliasBlueDoubleArrow(e.Display, BlendHandleId.Side1ParamEnd, isParamHandle: true, $"S1 Param: {p.Side1Parameter:F2}");
            }

            if (Output.ParamSlideCurve2 is not null)
            {
                if (ActiveHandle == BlendHandleId.Side2ParamStart || HoveredHandle == BlendHandleId.Side2ParamStart)
                {
                    Curve? guide = Output.ParamSlideCurve2Start ?? Output.ParamSlideCurve2;
                    if (guide is not null) e.Display.DrawCurve(guide, Color.FromArgb(70, 195, 255), 1);
                }
                else if (ActiveHandle == BlendHandleId.Side2ParamEnd || HoveredHandle == BlendHandleId.Side2ParamEnd)
                {
                    Curve? guide = Output.ParamSlideCurve2End ?? Output.ParamSlideCurve2;
                    if (guide is not null) e.Display.DrawCurve(guide, Color.FromArgb(70, 195, 255), 1);
                }

                DrawAliasBlueDoubleArrow(e.Display, BlendHandleId.Side2ParamStart, isParamHandle: true, $"S2 Param: {p.Side2Parameter:F2}");
                DrawAliasBlueDoubleArrow(e.Display, BlendHandleId.Side2ParamEnd, isParamHandle: true, $"S2 Param: {p.Side2Parameter:F2}");
            }
        }

        // 4. Modify Range Alias-style blue along-edge double-arrow handles (inset along edge so they never collide with corner Param arrows)
        if (p.ModifyRange)
        {
            DrawAliasBlueDoubleArrow(e.Display, BlendHandleId.Side1RangeStart, isParamHandle: false, $"S1 Start: {Output.ResolvedSide1RangeStart:F2}");
            DrawAliasBlueDoubleArrow(e.Display, BlendHandleId.Side1RangeEnd, isParamHandle: false, $"S1 End: {Output.ResolvedSide1RangeEnd:F2}");
            DrawAliasBlueDoubleArrow(e.Display, BlendHandleId.Side2RangeStart, isParamHandle: false, $"S2 Start: {Output.ResolvedSide2RangeStart:F2}");
            DrawAliasBlueDoubleArrow(e.Display, BlendHandleId.Side2RangeEnd, isParamHandle: false, $"S2 End: {Output.ResolvedSide2RangeEnd:F2}");
        }

        // 4b. Parametric ShortPath / draggable COS guide curves, 4 colored endpoint handles & 2 cyan mid-bow handles
        if (Output.Side1IsShortPathCos)
        {
            if (Output.FullEdgeCurve1 is not null)
                e.Display.DrawCurve(Output.FullEdgeCurve1, Color.FromArgb(245, 145, 30), 2);
            string s1TagSuffix = Output.Side1IsRegularCos ? " (Ctrl+Click reset)" : string.Empty;
            DrawShortPathEndpointHandle(e.Display, BlendHandleId.ShortPathS1Start, Output.ShortPathS1StartPoint, Color.FromArgb(30, 120, 255), "S1 Start" + s1TagSuffix);
            DrawShortPathEndpointHandle(e.Display, BlendHandleId.ShortPathS1End, Output.ShortPathS1EndPoint, Color.FromArgb(235, 55, 50), "S1 End" + s1TagSuffix);
            DrawShortPathMidHandle(e.Display, BlendHandleId.ShortPathS1Mid, Output.ShortPathS1MidPoint, "S1 Mid (Ctrl+Click reset)");
        }
        if (Output.Side2IsShortPathCos)
        {
            if (Output.FullEdgeCurve2 is not null)
                e.Display.DrawCurve(Output.FullEdgeCurve2, Color.FromArgb(245, 145, 30), 2);
            string s2TagSuffix = Output.Side2IsRegularCos ? " (Ctrl+Click reset)" : string.Empty;
            DrawShortPathEndpointHandle(e.Display, BlendHandleId.ShortPathS2Start, Output.ShortPathS2StartPoint, Color.FromArgb(30, 175, 75), "S2 Start" + s2TagSuffix);
            DrawShortPathEndpointHandle(e.Display, BlendHandleId.ShortPathS2End, Output.ShortPathS2EndPoint, Color.FromArgb(250, 200, 35), "S2 End" + s2TagSuffix);
            DrawShortPathMidHandle(e.Display, BlendHandleId.ShortPathS2Mid, Output.ShortPathS2MidPoint, "S2 Mid (Ctrl+Click reset)");
        }

        // 5. Alias-style 3D Crown manipulator (blue disk + dashed normal axis + blue 3D arrow + badge)
        if (p.CrownMode != CrownMode.Off)
        {
            DrawCrownHandle(e.Display, p);
        }

        // 5b. Clickable Side 1 (Pink) & Side 2 (Yellow) cross-tangent flip arrows matching Fillet's edge arrows
        bool side1HasSurface = HasAnySurface(Output.Side1Input);
        bool side2HasSurface = HasAnySurface(Output.Side2Input);
        if (side1HasSurface && p.Side1Continuity >= ContinuityOrder.G1)
        {
            DrawFlipTangentArrow(e.Display, BlendHandleId.FlipSide1Tangent,
                Output.FlipTan1Origin, Output.FlipTan1Direction, Output.FlipTan1Length,
                Side1PinkColor, "Flip Side 1 Tangent");
        }
        if (side2HasSurface && p.Side2Continuity >= ContinuityOrder.G1)
        {
            DrawFlipTangentArrow(e.Display, BlendHandleId.FlipSide2Tangent,
                Output.FlipTan2Origin, Output.FlipTan2Direction, Output.FlipTan2Length,
                Side2YellowColor, "Flip Side 2 Tangent");
        }

        // 6. Clickable Fillet-style dark HUD Continuity Pills (S1 Pink / S2 Yellow) & Start/End Flow Pills (Blue)
        bool hideBadgesForMidDrag = ActiveHandle is BlendHandleId.ShortPathS1Mid or BlendHandleId.ShortPathS2Mid;
        if (!hideBadgesForMidDrag)
        {
            if (Definition.ShowContinuityLabels)
            {
                DrawSideContinuityPill(e.Display, isSide1: true);
                DrawSideContinuityPill(e.Display, isSide1: false);
            }

            DrawFlowControlBadge(e.Display, BlendHandleId.StartFlowBadge);
            DrawFlowControlBadge(e.Display, BlendHandleId.EndFlowBadge);
        }

        // 7. Live Rhino-style Osnap indicator while dragging Modify Range or ShortPath handles
        CurveDragOsnapHelper.DrawOsnapIndicator(e.Display, ActiveOsnapHit);
    }

    private void DrawShortPathEndpointHandle(
        DisplayPipeline display,
        BlendHandleId id,
        Point3d anchor,
        Color fillColor,
        string tag)
    {
        if (!anchor.IsValid || !IsPointInFrontOfNearPlane(display.Viewport, anchor))
            return;

        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;
        if (isHighlighted)
            display.DrawPoint(anchor, PointStyle.RoundControlPoint, 10, Color.White);
        display.DrawPoint(anchor, PointStyle.RoundControlPoint, isHighlighted ? 7 : 6, fillColor);

        if (isHighlighted)
            display.DrawDot(anchor, tag, Color.Gold, Color.Black);
    }

    private void DrawShortPathMidHandle(
        DisplayPipeline display,
        BlendHandleId id,
        Point3d anchor,
        string tag)
    {
        if (!anchor.IsValid || !IsPointInFrontOfNearPlane(display.Viewport, anchor))
            return;

        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;
        // High-contrast cyan circle with crisp white outer ring so it reads unmistakably over orange curves and green FormFactor stems.
        display.DrawPoint(anchor, PointStyle.RoundControlPoint, isHighlighted ? 11 : 8, Color.White);
        display.DrawPoint(anchor, PointStyle.RoundControlPoint, isHighlighted ? 8 : 6, Color.FromArgb(25, 215, 235));

        if (isHighlighted && ActiveHandle != id)
            display.DrawDot(anchor, tag, Color.Gold, Color.Black);
    }

    private void DrawCrownHandle(DisplayPipeline display, BlendParameters p)
    {
        if (Output is null) return;

        bool isHighlighted = ActiveHandle == BlendHandleId.Crown || HoveredHandle == BlendHandleId.Crown;
        Point3d anchor = Output.CrownSurfacePoint;
        Point3d tip = GetCrownArrowTip();
        Vector3d axis = Output.CrownAxis;
        double guideLen = System.Math.Max(Output.CrownMidChord * 0.22, 0.25);

        // Bidirectional dashed axis line (matching Alias Crown widget)
        display.DrawDottedLine(anchor - axis * guideLen, anchor + axis * guideLen,
            isHighlighted ? Color.Gold : Color.FromArgb(40, 40, 40));

        // Blue anchor disk on the blend surface
        Color mainColor = isHighlighted ? Color.Yellow : Color.FromArgb(25, 95, 255);
        if (IsPointInFrontOfNearPlane(display.Viewport, anchor))
            display.DrawPoint(anchor, PointStyle.RoundControlPoint, isHighlighted ? 9 : 7, mainColor);

        // 3D arrow along crown direction
        Vector3d arrowVec = tip - anchor;
        display.DrawLine(anchor, tip, mainColor, isHighlighted ? 4 : 3);
        if (IsPointInFrontOfNearPlane(display.Viewport, tip))
            display.DrawArrowHead(tip, arrowVec, mainColor, 14.0, 0.0);

        string modeTag = p.CrownMode == CrownMode.Proportional ? "Prop" : "Abs";
        double signedVal = p.FlipCrown ? -p.Crown : p.Crown;
        string fmt = p.CrownMode == CrownMode.Proportional ? $"{signedVal:F3}" : $"{signedVal:F2}";
        Point3d labelPt = arrowVec.Unitize() ? tip + arrowVec * (guideLen * 0.28) : tip;
        if (IsPointInFrontOfNearPlane(display.Viewport, labelPt))
        {
            display.DrawDot(
                labelPt,
                $"Crown [{modeTag}]: {fmt}",
                isHighlighted ? Color.Gold : Color.FromArgb(30, 85, 210),
                isHighlighted ? Color.Black : Color.White);
        }
    }

    private static void DrawMultiPatchSeams(DisplayPipeline display, IReadOnlyList<BSplineSurfaceData> patches)
    {
        Color seamColor = Color.FromArgb(110, 235, 165);
        const int steps = 20;
        var pts = new Point3d[steps + 1];

        for (int p = 0; p < patches.Count - 1; p++)
        {
            var patch = patches[p];
            for (int k = 0; k <= steps; k++)
            {
                double v = (double)k / steps;
                BSplineBasis.EvaluateSurface(patch, 1.0, v, out Vec3 pos, out _, out _, out _, out _, out _);
                pts[k] = RhinoEdgeSampler.ToPoint3d(pos);
            }

            display.DrawPolyline(pts, seamColor, 2);
        }
    }

    private void DrawControlPolygon(DisplayPipeline display, BSplineSurfaceData surf, BlendParameters p, bool isCustom)
    {
        Color hullColor = Color.FromArgb(235, 145, 35);
        Color cvColor = Color.FromArgb(255, 220, 90);
        Color customModifiedColor = Color.FromArgb(80, 235, 255);

        HashSet<(int, int)>? modifiedCvs = null;
        if (isCustom && p.CustomCvOffsets is { Count: > 0 })
        {
            modifiedCvs = new HashSet<(int, int)>();
            foreach (var o in p.CustomCvOffsets)
                modifiedCvs.Add((o.UIndex, o.VIndex));
        }

        int lastV = surf.VCount - 1;
        if (SelectedCvs.Count > 0)
        {
            SelectedCvs.RemoveWhere(kv => kv.U < 0 || kv.U >= surf.UCount || kv.V <= 0 || kv.V >= lastV);
            if (SelectedCvU >= 0 && !SelectedCvs.Contains((SelectedCvU, SelectedCvV)))
            {
                SelectedCvU = -1;
                SelectedCvV = -1;
            }
        }

        bool hasEyeClip = TryGetNearPlaneClip(display.Viewport, out Point3d eyeOrigin, out Vector3d camDir);
        _hullLinesBuffer.Clear();
        _editableCvPointsBuffer.Clear();
        _boundaryCvPointsBuffer.Clear();

        for (int i = 0; i < surf.UCount; i++)
        {
            for (int j = 0; j < surf.VCount; j++)
            {
                Point3d pt = RhinoEdgeSampler.ToPoint3d(surf.ControlPoints[i, j]);
                if (i + 1 < surf.UCount)
                {
                    Point3d nextU = RhinoEdgeSampler.ToPoint3d(surf.ControlPoints[i + 1, j]);
                    _hullLinesBuffer.Add(new Line(pt, nextU));
                }
                if (j + 1 < surf.VCount)
                {
                    Point3d nextV = RhinoEdgeSampler.ToPoint3d(surf.ControlPoints[i, j + 1]);
                    _hullLinesBuffer.Add(new Line(pt, nextV));
                }

                // Clip DrawPoint only against the camera eye plane so behind-camera CVs never project
                // across the viewport, while never slicing foreground CVs with Rhino's dynamic frustum near plane.
                if (hasEyeClip && Vector3d.Multiply(pt - eyeOrigin, camDir) <= 1e-3)
                    continue;

                bool editable = isCustom && j > 0 && j < lastV;
                bool isPrimarySelected = editable && SelectedCvU == i && SelectedCvV == j;
                bool isMultiSelected = editable && SelectedCvs.Contains((i, j));
                bool isHoveredCv = editable && HoveredHandle == BlendHandleId.CustomCv && HoveredCvU == i && HoveredCvV == j;
                bool isModified = modifiedCvs is not null && modifiedCvs.Contains((i, j));

                if (!isPrimarySelected && !isMultiSelected && !isHoveredCv && !isModified)
                {
                    if (editable)
                        _editableCvPointsBuffer.Add(pt);
                    else
                        _boundaryCvPointsBuffer.Add(pt);
                }
            }
        }

        if (_hullLinesBuffer.Count > 0)
            display.DrawLines(_hullLinesBuffer, hullColor, 1);
        if (_boundaryCvPointsBuffer.Count > 0)
            display.DrawPoints(_boundaryCvPointsBuffer, PointStyle.ControlPoint, 4, cvColor);
        if (_editableCvPointsBuffer.Count > 0)
            display.DrawPoints(_editableCvPointsBuffer, PointStyle.ControlPoint, 5, cvColor);

        // Draw highlighted (modified / hovered / selected) CVs on top of the batched baseline points.
        if (isCustom && (modifiedCvs is not null || SelectedCvs.Count > 0 || SelectedCvU >= 0 || HoveredHandle == BlendHandleId.CustomCv))
        {
            for (int i = 0; i < surf.UCount; i++)
            {
                for (int j = 1; j < lastV; j++)
                {
                    bool isPrimarySelected = SelectedCvU == i && SelectedCvV == j;
                    bool isMultiSelected = SelectedCvs.Contains((i, j));
                    bool isHoveredCv = HoveredHandle == BlendHandleId.CustomCv && HoveredCvU == i && HoveredCvV == j;
                    bool isModified = modifiedCvs is not null && modifiedCvs.Contains((i, j));
                    if (!isPrimarySelected && !isMultiSelected && !isHoveredCv && !isModified)
                        continue;

                    Point3d pt = RhinoEdgeSampler.ToPoint3d(surf.ControlPoints[i, j]);
                    if (hasEyeClip && Vector3d.Multiply(pt - eyeOrigin, camDir) <= 1e-3)
                        continue;

                    if (isPrimarySelected)
                        display.DrawPoint(pt, PointStyle.RoundControlPoint, 8, Color.White);
                    else if (isMultiSelected)
                        display.DrawPoint(pt, PointStyle.RoundControlPoint, 7, Color.FromArgb(255, 240, 110));
                    else if (isHoveredCv)
                        display.DrawPoint(pt, PointStyle.RoundControlPoint, 7, Color.Yellow);
                    else
                        display.DrawPoint(pt, PointStyle.RoundControlPoint, 6, customModifiedColor);
                }
            }
        }

        // Draw VSR / ICEM Surf style Red (V-hull) / Green (U-hull) / [Blue (N)] 1D axis gizmo
        // ONLY on the currently selected (or hovered) CV so the viewport stays crisp and uncluttered.
        if (isCustom && TryGetActiveCvGizmoAxes(
                out int gi, out int gj, out Point3d gOrigin,
                out Vector3d gV, out Vector3d gU, out Vector3d gN,
                out bool gNormalLocked, out double gLen))
        {
            DrawCvAxisGizmo(display, gi, gj, gOrigin, gV, gU, gN, gNormalLocked, gLen);
        }
    }

    private void DrawCvAxisGizmo(
        DisplayPipeline display,
        int i, int j,
        Point3d origin,
        Vector3d vAxis,
        Vector3d uAxis,
        Vector3d nAxis,
        bool normalLocked,
        double len)
    {
        bool vHi = ActiveHandle == BlendHandleId.CustomCvAxisV || HoveredHandle == BlendHandleId.CustomCvAxisV;
        bool uHi = ActiveHandle == BlendHandleId.CustomCvAxisU || HoveredHandle == BlendHandleId.CustomCvAxisU;
        bool nHi = ActiveHandle == BlendHandleId.CustomCvAxisN || HoveredHandle == BlendHandleId.CustomCvAxisN;

        // Red = V-Hull control polygon direction (Slide along V)
        DrawBidirectionalAxisArrow(display, origin, vAxis, len, vHi ? Color.Yellow : Color.FromArgb(235, 50, 45), vHi);
        // Green = U-Hull control polygon direction (Slide along U)
        DrawBidirectionalAxisArrow(display, origin, uAxis, len, uHi ? Color.Yellow : Color.FromArgb(40, 205, 85), uHi);
        // Blue = Surface Normal direction (shown only on free interior rows or Free 3D mode)
        if (!normalLocked)
            DrawBidirectionalAxisArrow(display, origin, nAxis, len * 0.9, nHi ? Color.Yellow : Color.FromArgb(45, 130, 255), nHi);

        if (IsPointInFrontOfNearPlane(display.Viewport, origin))
            display.DrawPoint(origin, PointStyle.RoundControlPoint, 6, Color.White);
    }

    /// <summary>
    /// Returns the compact Custom (VSR) CV selection status string for display in the dialog footer
    /// (replacing the 3D dot label so CVs and axis arrows are never occluded in the viewport).
    /// </summary>
    public string GetActiveCvStatusText()
    {
        if (!TryGetActiveCvGizmoAxes(
                out int i, out int j, out _,
                out _, out _, out _,
                out bool normalLocked, out _))
        {
            return string.Empty;
        }

        string activeAxisTag = ActiveHandle switch
        {
            BlendHandleId.CustomCvAxisV => " [V-Hull]",
            BlendHandleId.CustomCvAxisU => " [U-Hull]",
            BlendHandleId.CustomCvAxisN => " [Normal]",
            _ => normalLocked ? " (V/U Re-Match)" : " (V/U/N Free)"
        };

        return SelectedCvs.Count > 1
            ? $"{SelectedCvs.Count} CVs{activeAxisTag}"
            : $"CV[{i},{j}]{activeAxisTag}";
    }

    private static void DrawBidirectionalAxisArrow(
        DisplayPipeline display,
        Point3d origin,
        Vector3d unitAxis,
        double halfLen,
        Color color,
        bool highlighted)
    {
        Point3d pPos = origin + unitAxis * halfLen;
        Point3d pNeg = origin - unitAxis * halfLen;
        int thickness = highlighted ? 3 : 2;
        double headSize = highlighted ? 9.0 : 7.0;

        display.DrawLine(pNeg, pPos, color, thickness);
        if (IsPointInFrontOfNearPlane(display.Viewport, pPos))
        {
            display.DrawArrowHead(pPos, unitAxis, color, headSize, 0.0);
            display.DrawPoint(pPos, PointStyle.RoundControlPoint, highlighted ? 5 : 4, color);
        }
        if (IsPointInFrontOfNearPlane(display.Viewport, pNeg))
        {
            display.DrawArrowHead(pNeg, -unitAxis, color, headSize, 0.0);
            display.DrawPoint(pNeg, PointStyle.RoundControlPoint, highlighted ? 5 : 4, color);
        }
    }

    private void DrawCustomAngleProtractor(DisplayPipeline display, BlendHandleId id, CustomAngleHandleAnchor a)
    {
        if (!a.Origin.IsValid || a.DialRadius <= 1e-6)
            return;

        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;
        bool isNonZero = System.Math.Abs(a.AngleOffsetDeg) >= 0.1;
        Point3d gripPt = GetCustomAngleGripPoint(id);
        double r = a.DialRadius;

        // Build tangent-plane basis for circular protractor arc.
        Vector3d uAxis = a.InwardEdgeDir;
        if (!uAxis.Unitize()) return;
        Vector3d vAxis = Vector3d.CrossProduct(a.Normal, uAxis);
        if (!vAxis.Unitize()) return;
        if (Vector3d.Multiply(vAxis, a.CurrentDir) < 0.0)
            vAxis = -vAxis;

        Plane dialPlane = new(a.Origin, uAxis, vAxis);

        // Expand translucent emissive green protractor disc ONLY when hovered or actively rotating
        // so the viewport stays clean when idle and never renders dark gray backfaces.
        if (isHighlighted)
        {
            using var discMesh = BuildFanMesh(a.Origin, uAxis, vAxis, r, 0.0, System.Math.PI * 2.0, 28);
            display.DrawMeshShaded(discMesh, _protractorDiscMaterial);

            double sweepRad = a.DisplayAngleDeg * (System.Math.PI / 180.0);
            using var sectorMesh = BuildFanMesh(a.Origin, uAxis, vAxis, r, 0.0, sweepRad, 18);
            display.DrawMeshShaded(sectorMesh, _protractorSectorMaterial);

            Circle dialCircle = new(dialPlane, r);
            display.DrawCircle(dialCircle, Color.LimeGreen, 2);
        }

        // Red curved rotation arc + arrowhead at the outer rim (matching VSR red curved handle!).
        double gripTheta = System.Math.Atan2(
            Vector3d.Multiply(gripPt - a.Origin, vAxis),
            Vector3d.Multiply(gripPt - a.Origin, uAxis));
        double arcSpan = 0.35;
        Arc redArc = new(new Circle(dialPlane, r * 1.04), new Interval(gripTheta - arcSpan, gripTheta + arcSpan));
        Color redColor = isHighlighted ? Color.Yellow : Color.FromArgb(230, 45, 45);
        double endAng = gripTheta + arcSpan;
        Vector3d endTan = -uAxis * System.Math.Sin(endAng) + vAxis * System.Math.Cos(endAng);
        display.DrawArc(redArc, redColor, isHighlighted ? 3 : 2);
        if (IsPointInFrontOfNearPlane(display.Viewport, redArc.EndPoint))
            display.DrawArrowHead(redArc.EndPoint, endTan, redColor, 10.0, 0.0);
        if (IsPointInFrontOfNearPlane(display.Viewport, gripPt))
            display.DrawPoint(gripPt, PointStyle.RoundControlPoint, isHighlighted ? 8 : 6, redColor);

        // Angle pill badge (e.g. "125.7°") shown whenever hovered, dragged, or angled.
        if (isHighlighted || isNonZero)
        {
            Point3d labelPt = a.Origin + (gripPt - a.Origin) * 1.32;
            if (IsPointInFrontOfNearPlane(display.Viewport, labelPt))
            {
                display.DrawDot(
                    labelPt,
                    $"{a.DisplayAngleDeg:F1}°",
                    isHighlighted ? Color.White : Color.FromArgb(245, 245, 245),
                    Color.Black);
            }
        }
    }

    private static Mesh BuildFanMesh(Point3d center, Vector3d uAxis, Vector3d vAxis, double radius, double startRad, double endRad, int segments)
    {
        var mesh = new Mesh();
        mesh.Vertices.Add(center);
        for (int k = 0; k <= segments; k++)
        {
            double ang = startRad + (endRad - startRad) * k / segments;
            Point3d pt = center + (uAxis * System.Math.Cos(ang) + vAxis * System.Math.Sin(ang)) * radius;
            mesh.Vertices.Add(pt);
        }

        for (int k = 0; k < segments; k++)
            mesh.Faces.AddFace(0, k + 1, k + 2);

        mesh.Normals.ComputeNormals();
        return mesh;
    }

    private void DrawCustomStationArrow(DisplayPipeline display, BlendHandleId id, CustomStationArrowAnchor a)
    {
        if (!a.Origin.IsValid || a.SolvedLength <= 1e-6)
            return;

        double displayLen = a.SolvedLength * CustomScaleArrowDisplayRatio;
        Point3d tip = a.Origin + a.Axis * displayLen;
        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;

        Color arrowColor = isHighlighted ? Color.White : Color.FromArgb(245, 200, 25);
        display.DrawLine(a.Origin, tip, arrowColor, isHighlighted ? 4 : 3);
        if (IsPointInFrontOfNearPlane(display.Viewport, tip))
        {
            display.DrawArrowHead(tip, a.Axis, arrowColor, isHighlighted ? 14.0 : 11.0, 0.0);
            display.DrawPoint(tip, PointStyle.RoundControlPoint, isHighlighted ? 8 : 5, arrowColor);
        }

        if (isHighlighted || System.Math.Abs(a.CurrentScale - 1.0) >= 0.01)
        {
            Point3d labelPt = tip + a.Axis * System.Math.Max(displayLen * 0.25, 0.12);
            if (IsPointInFrontOfNearPlane(display.Viewport, labelPt))
            {
                display.DrawDot(
                    labelPt,
                    $"{a.CurrentScale:F2}x",
                    isHighlighted ? Color.Gold : Color.FromArgb(185, 145, 15),
                    Color.Black);
            }
        }
    }

    private void DrawFormFactorHandle(
        DisplayPipeline display,
        BlendHandleId id,
        Point3d origin,
        Point3d tip,
        string label)
    {
        if (!tip.IsValid) return;

        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;
        Color arrowColor = isHighlighted ? Color.Yellow : Color.FromArgb(40, 220, 140);

        display.DrawLine(origin, tip, arrowColor, isHighlighted ? 4 : 3);
        if (IsPointInFrontOfNearPlane(display.Viewport, tip))
        {
            display.DrawArrowHead(tip, tip - origin, arrowColor, 14.0, 0.0);
            display.DrawPoint(tip, PointStyle.RoundControlPoint, isHighlighted ? 8 : 6, arrowColor);
        }

        // Keep viewport uncluttered at rest (matching Fillet's Size handle); show numeric badge on hover/drag.
        if (isHighlighted)
        {
            Vector3d dir = tip - origin;
            Point3d labelPt = dir.Unitize() ? tip + dir * (origin.DistanceTo(tip) * 0.18) : tip;
            if (IsPointInFrontOfNearPlane(display.Viewport, labelPt))
                display.DrawDot(labelPt, label, ConduitPrimitives.HighlightGoldColor, Color.Black);
        }
    }

    /// <summary>
    /// Computes screen-consistent world-space center, unit axis, and half-length for an Alias-style
    /// blue bidirectional arrow handle (Modify Range inset along edge, or Modify Parameter cross-iso at corner).
    /// Shared by rendering and mouse hit-testing so picking matches screen visuals pixel-for-pixel.
    /// </summary>
    public bool TryGetBlueArrowGeometry(
        RhinoViewport viewport,
        BlendHandleId id,
        out Point3d center,
        out Vector3d axis,
        out double halfLen)
    {
        center = Point3d.Unset;
        axis = Vector3d.Unset;
        halfLen = 0.0;

        if (Output is null || Definition is null)
            return false;

        var p = Definition.Parameters;

        bool isRange = id is BlendHandleId.Side1RangeStart or BlendHandleId.Side1RangeEnd
            or BlendHandleId.Side2RangeStart or BlendHandleId.Side2RangeEnd;
        bool isParam = id is BlendHandleId.Side1ParamStart or BlendHandleId.Side1ParamEnd
            or BlendHandleId.Side2ParamStart or BlendHandleId.Side2ParamEnd;

        if (isRange)
        {
            if (!p.ModifyRange)
                return false;

            Point3d rawAnchor;
            Vector3d inwardDir;
            double activeLen;
            Curve? edgeCrv;
            int cacheSlot;
            switch (id)
            {
                case BlendHandleId.Side1RangeStart:
                    rawAnchor = Output.Side1StartPoint;
                    inwardDir = Output.Side1StartInwardDir;
                    activeLen = Output.Side1ActiveEdgeLength;
                    edgeCrv = Output.FullEdgeCurve1;
                    cacheSlot = 0;
                    break;
                case BlendHandleId.Side1RangeEnd:
                    rawAnchor = Output.Side1EndPoint;
                    inwardDir = Output.Side1EndInwardDir;
                    activeLen = Output.Side1ActiveEdgeLength;
                    edgeCrv = Output.FullEdgeCurve1;
                    cacheSlot = 1;
                    break;
                case BlendHandleId.Side2RangeStart:
                    rawAnchor = Output.Side2StartPoint;
                    inwardDir = Output.Side2StartInwardDir;
                    activeLen = Output.Side2ActiveEdgeLength;
                    edgeCrv = Output.FullEdgeCurve2;
                    cacheSlot = 2;
                    break;
                default:
                    rawAnchor = Output.Side2EndPoint;
                    inwardDir = Output.Side2EndInwardDir;
                    activeLen = Output.Side2ActiveEdgeLength;
                    edgeCrv = Output.FullEdgeCurve2;
                    cacheSlot = 3;
                    break;
            }

            if (!rawAnchor.IsValid || !inwardDir.Unitize() || activeLen <= 1e-6)
                return false;

            double worldPerPx = ComputeWorldUnitsPerPixel(viewport, rawAnchor);
            double insetWorld = System.Math.Min(46.0 * worldPerPx, activeLen * 0.22);
            double hLen = System.Math.Min(17.0 * worldPerPx, activeLen * 0.12);
            if (hLen <= 1e-6)
                return false;

            ref var cached = ref _rangeArrowCache[cacheSlot];
            if (ReferenceEquals(cached.Output, Output) &&
                System.Math.Abs(cached.InsetWorld - insetWorld) <= System.Math.Max(insetWorld * 0.015, 1e-5))
            {
                center = cached.Center;
                axis = cached.Axis;
                halfLen = hLen;
                return true;
            }

            Point3d approxCenter = rawAnchor + inwardDir * insetWorld;
            Vector3d finalAxis = inwardDir;
            if (edgeCrv is not null && edgeCrv.ClosestPoint(approxCenter, out double tNear))
            {
                Point3d snapped = edgeCrv.PointAt(tNear);
                if (snapped.DistanceTo(approxCenter) <= System.Math.Max(insetWorld * 0.75, 1e-3))
                {
                    approxCenter = snapped;
                    Vector3d crvTan = edgeCrv.TangentAt(tNear);
                    if (crvTan.Unitize())
                        finalAxis = crvTan;
                }
            }

            cached.Output = Output;
            cached.InsetWorld = insetWorld;
            cached.Center = approxCenter;
            cached.Axis = finalAxis;

            center = approxCenter;
            axis = finalAxis;
            halfLen = hLen;
            return true;
        }

        if (isParam)
        {
            if (!p.ModifyParameter)
                return false;

            Point3d rawAnchor;
            Vector3d slideAxis;
            switch (id)
            {
                case BlendHandleId.Side1ParamStart:
                    if (Output.ParamSlideCurve1 is null) return false;
                    rawAnchor = Output.Side1ParamStartPoint;
                    slideAxis = Output.Side1ParamStartAxis;
                    break;
                case BlendHandleId.Side1ParamEnd:
                    if (Output.ParamSlideCurve1 is null) return false;
                    rawAnchor = Output.Side1ParamEndPoint;
                    slideAxis = Output.Side1ParamEndAxis;
                    break;
                case BlendHandleId.Side2ParamStart:
                    if (Output.ParamSlideCurve2 is null) return false;
                    rawAnchor = Output.Side2ParamStartPoint;
                    slideAxis = Output.Side2ParamStartAxis;
                    break;
                default:
                    if (Output.ParamSlideCurve2 is null) return false;
                    rawAnchor = Output.Side2ParamEndPoint;
                    slideAxis = Output.Side2ParamEndAxis;
                    break;
            }

            if (!rawAnchor.IsValid || !slideAxis.Unitize())
                return false;

            double worldPerPx = ComputeWorldUnitsPerPixel(viewport, rawAnchor);
            double hLen = 18.0 * worldPerPx;
            if (hLen <= 1e-6)
                return false;

            center = rawAnchor;
            axis = slideAxis;
            halfLen = hLen;
            return true;
        }

        return false;
    }

    private static double ComputeWorldUnitsPerPixel(RhinoViewport viewport, Point3d worldPt)
    {
        if (!worldPt.IsValid)
            return 0.05;
        Vector3d camX = viewport.CameraX;
        if (!camX.Unitize())
            camX = Vector3d.XAxis;
        Point2d c0 = viewport.WorldToClient(worldPt);
        Point2d c1 = viewport.WorldToClient(worldPt + camX);
        double dx = c1.X - c0.X;
        double dy = c1.Y - c0.Y;
        double pxPerUnit = System.Math.Sqrt(dx * dx + dy * dy);
        if (pxPerUnit > 1e-4 && double.IsFinite(pxPerUnit))
            return 1.0 / pxPerUnit;
        return 0.05;
    }

    private void DrawAliasBlueDoubleArrow(DisplayPipeline display, BlendHandleId id, bool isParamHandle, string hoverTag)
    {
        if (!TryGetBlueArrowGeometry(display.Viewport, id, out Point3d center, out Vector3d axis, out double halfLen))
            return;

        Point3d pPos = center + axis * halfLen;
        Point3d pNeg = center - axis * halfLen;
        bool isHighlighted = ActiveHandle == id || HoveredHandle == id;

        Color arrowColor = isHighlighted ? Color.Yellow : Color.FromArgb(18, 82, 235);
        Color shaftColor = isHighlighted ? Color.FromArgb(200, 170, 0) : Color.FromArgb(15, 25, 45);
        double headPx = isHighlighted ? 16.0 : 13.5;

        display.DrawLine(pNeg, pPos, shaftColor, isHighlighted ? 3 : 2);
        if (IsPointInFrontOfNearPlane(display.Viewport, pPos))
            display.DrawArrowHead(pPos, axis, arrowColor, headPx, 0.0);
        if (IsPointInFrontOfNearPlane(display.Viewport, pNeg))
            display.DrawArrowHead(pNeg, -axis, arrowColor, headPx, 0.0);

        if (isParamHandle && IsPointInFrontOfNearPlane(display.Viewport, center))
        {
            display.DrawPoint(center, PointStyle.RoundControlPoint, isHighlighted ? 7 : 5,
                isHighlighted ? Color.White : Color.FromArgb(55, 215, 145));
        }

        if (isHighlighted && IsPointInFrontOfNearPlane(display.Viewport, center))
        {
            Point3d labelPt = center + axis * (halfLen * 1.55);
            if (IsPointInFrontOfNearPlane(display.Viewport, labelPt))
                display.DrawDot(labelPt, hoverTag, Color.Gold, Color.Black);
        }
    }

    private void DrawFlipTangentArrow(
        DisplayPipeline display,
        BlendHandleId id,
        Point3d origin,
        Vector3d dir,
        double worldHint,
        Color baseColor,
        string hoverTag)
    {
        if (!origin.IsValid || !dir.Unitize())
            return;

        double len = ComputeHandleWorldLength(display.Viewport, origin, worldHint, FlipArrowTargetPixels);
        Point3d tip = origin + dir * len;
        bool isHighlighted = HoveredHandle == id || ActiveHandle == id;
        Color arrowColor = isHighlighted ? ConduitPrimitives.HighlightGoldColor : baseColor;
        int thickness = isHighlighted ? 4 : 3;
        double headPx = isHighlighted ? 17.0 : 14.0;

        display.DrawLine(origin, tip, arrowColor, thickness);
        if (IsPointInFrontOfNearPlane(display.Viewport, tip))
            display.DrawArrowHead(tip, dir, arrowColor, headPx, 0.0);
        if (IsPointInFrontOfNearPlane(display.Viewport, origin))
            display.DrawPoint(origin, PointStyle.RoundControlPoint, isHighlighted ? 7 : 5, arrowColor);

        if (isHighlighted)
        {
            Point3d labelPt = tip + dir * (len * 0.22);
            if (IsPointInFrontOfNearPlane(display.Viewport, labelPt))
                display.DrawDot(labelPt, hoverTag, ConduitPrimitives.HighlightGoldColor, Color.Black);
        }
    }

    private void DrawSideContinuityPill(DisplayPipeline display, bool isSide1)
    {
        if (!TryComputeContinuityPillLayout(
                display.Viewport,
                isSide1,
                out _,
                out Point3d anchor,
                out float offsetX,
                out float offsetY,
                out string labelText,
                out bool passed))
        {
            return;
        }

        BlendHandleId id = isSide1 ? BlendHandleId.Side1ContinuityPill : BlendHandleId.Side2ContinuityPill;
        bool highlighted = ActiveHandle == id || HoveredHandle == id;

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

    private void DrawFlowControlBadge(DisplayPipeline display, BlendHandleId id)
    {
        if (!TryGetFlowBadgeRect(
                display.Viewport,
                id,
                out _,
                out Point3d anchor,
                out float offsetX,
                out float offsetY,
                out string labelText))
        {
            return;
        }

        bool highlighted = ActiveHandle == id || HoveredHandle == id;

        ConduitPrimitives.DrawContinuityPillTag(
            display,
            anchor,
            offsetX,
            offsetY,
            labelText,
            accentColor: FlowBlueColor,
            passed: true,
            highlighted: highlighted,
            out _,
            minWidth: 82f,
            height: 20f);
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

        // Use CameraLocation (true eye plane) rather than Rhino's dynamically pushed GetFrustumNearPlane,
        // which can slice diagonally across close-up foreground surfaces and drop DrawPoint / DrawArrowHead overlays.
        eyeOrigin = viewport.CameraLocation;
        return eyeOrigin.IsValid;
    }

    private static bool IsPointInFrontOfNearPlane(RhinoViewport viewport, Point3d pt)
    {
        if (!pt.IsValid)
            return false;
        if (!TryGetNearPlaneClip(viewport, out Point3d eyeOrigin, out Vector3d camDir))
            return true;
        return Vector3d.Multiply(pt - eyeOrigin, camDir) > 1e-3;
    }

    private static bool HasAnySurface(EdgeBoundaryInput input)
    {
        foreach (var s in input.Samples)
        {
            if (s.HasSurface)
                return true;
        }
        return false;
    }
}
