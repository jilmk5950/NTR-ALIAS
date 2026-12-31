using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Anchor geometry for one VSR-style corner tangent-angle protractor dial in the parent tangent plane.
/// </summary>
public readonly record struct CustomAngleHandleAnchor(
    Point3d Origin,
    Vector3d BaseDir,
    Vector3d BaseOrthoDir,
    Vector3d InwardEdgeDir,
    Vector3d CurrentDir,
    Vector3d Normal,
    double AngleOffsetDeg,
    double DisplayAngleDeg,
    double DialRadius);

/// <summary>
/// Anchor geometry for one VSR-style per-station (Start / Mid / End) yellow scale arrow.
/// </summary>
public readonly record struct CustomStationArrowAnchor(
    Point3d Origin,
    Vector3d Axis,
    double SolvedLength,
    double BaseLengthAtScale1,
    double CurrentScale);

/// <summary>
/// Evaluated blend result ready for viewport rendering, 3D handle anchoring (including Crown & Custom VSR),
/// Trim Type actions, or committing to RhinoDoc.
/// </summary>
public sealed class RhinoBlendOutput : IDisposable
{
    public required BlendSolveResult SolveResult { get; init; }
    public required NurbsSurface Surface { get; init; }
    public required IReadOnlyList<Brep> Breps { get; init; }
    public Brep Brep => Breps[0];
    public required EdgeBoundaryInput Side1Input { get; init; }
    public required EdgeBoundaryInput Side2Input { get; init; }

    public Curve? FullEdgeCurve1 { get; init; }
    public Curve? FullEdgeCurve2 { get; init; }

    public Curve? ParamSlideCurve1 { get; init; }
    public Curve? ParamSlideCurve1Start { get; init; }
    public Curve? ParamSlideCurve1End { get; init; }
    public Curve? ParamSlideCurve2 { get; init; }
    public Curve? ParamSlideCurve2Start { get; init; }
    public Curve? ParamSlideCurve2End { get; init; }

    public Curve? ShiftedContactCurve1 { get; init; }
    public Curve? ShiftedContactCurve2 { get; init; }
    public Surface? TrimmedParentSurface1 { get; init; }
    public Surface? TrimmedParentSurface2 { get; init; }
    public IReadOnlyList<ParentTrimEntry>? Side1ParentTrims { get; init; }
    public IReadOnlyList<ParentTrimEntry>? Side2ParentTrims { get; init; }

    public double ResolvedSide1RangeStart { get; init; }
    public double ResolvedSide1RangeEnd { get; init; } = 1.0;
    public double ResolvedSide2RangeStart { get; init; }
    public double ResolvedSide2RangeEnd { get; init; } = 1.0;

    public Point3d FormHandle1Origin { get; init; }
    public Vector3d FormHandle1Axis { get; init; }
    public double FormHandle1BaseLength { get; init; }
    public double FormHandle1SolvedLength { get; init; }

    public Point3d FormHandle2Origin { get; init; }
    public Vector3d FormHandle2Axis { get; init; }
    public double FormHandle2BaseLength { get; init; }
    public double FormHandle2SolvedLength { get; init; }

    public Point3d Side1StartPoint { get; init; }
    public Vector3d Side1StartInwardDir { get; init; }
    public Point3d Side1EndPoint { get; init; }
    public Vector3d Side1EndInwardDir { get; init; }
    public double Side1ActiveEdgeLength { get; init; }
    public Point3d Side2StartPoint { get; init; }
    public Vector3d Side2StartInwardDir { get; init; }
    public Point3d Side2EndPoint { get; init; }
    public Vector3d Side2EndInwardDir { get; init; }
    public double Side2ActiveEdgeLength { get; init; }

    public Point3d Side1ParamPoint { get; init; }
    public Point3d Side1ParamStartPoint { get; init; }
    public Vector3d Side1ParamStartAxis { get; init; }
    public Point3d Side1ParamEndPoint { get; init; }
    public Vector3d Side1ParamEndAxis { get; init; }
    public Point3d Side2ParamPoint { get; init; }
    public Point3d Side2ParamStartPoint { get; init; }
    public Vector3d Side2ParamStartAxis { get; init; }
    public Point3d Side2ParamEndPoint { get; init; }
    public Vector3d Side2ParamEndAxis { get; init; }

    // 3D Crown manipulator anchor on the blend surface's mid-crown profile.
    public Point3d CrownSurfacePoint { get; init; }
    public Point3d CrownBaseOrigin { get; init; }
    public Vector3d CrownAxis { get; init; }
    public double CrownMidChord { get; init; }
    public double CrownSignedHeight { get; init; }

    // Custom (VSR) 4 corner angle protractor anchors & 6 yellow station scale arrows.
    public CustomAngleHandleAnchor CustomAngleS1Start { get; init; }
    public CustomAngleHandleAnchor CustomAngleS1End { get; init; }
    public CustomAngleHandleAnchor CustomAngleS2Start { get; init; }
    public CustomAngleHandleAnchor CustomAngleS2End { get; init; }

    public CustomStationArrowAnchor CustomArrowS1Start { get; init; }
    public CustomStationArrowAnchor CustomArrowS1Mid { get; init; }
    public CustomStationArrowAnchor CustomArrowS1End { get; init; }
    public CustomStationArrowAnchor CustomArrowS2Start { get; init; }
    public CustomStationArrowAnchor CustomArrowS2Mid { get; init; }
    public CustomStationArrowAnchor CustomArrowS2End { get; init; }

    // Clickable 3D viewport red flip arrows for reversing Side 1 / Side 2 cross-tangent 180°.
    public Point3d FlipTan1Origin { get; init; }
    public Vector3d FlipTan1Direction { get; init; }
    public double FlipTan1Length { get; init; }
    public Point3d FlipTan2Origin { get; init; }
    public Vector3d FlipTan2Direction { get; init; }
    public double FlipTan2Length { get; init; }

    // ShortPath / draggable COS endpoint & midpoint anchors and anti-occlusion Continuity Check label anchors.
    public bool Side1IsShortPathCos { get; init; }
    public bool Side2IsShortPathCos { get; init; }
    public bool Side1IsRegularCos { get; init; }
    public bool Side2IsRegularCos { get; init; }
    public Point3d ShortPathS1StartPoint { get; init; } = Point3d.Unset;
    public Point3d ShortPathS1EndPoint { get; init; } = Point3d.Unset;
    public Point3d ShortPathS1MidPoint { get; init; } = Point3d.Unset;
    public Point3d ShortPathS2StartPoint { get; init; } = Point3d.Unset;
    public Point3d ShortPathS2EndPoint { get; init; } = Point3d.Unset;
    public Point3d ShortPathS2MidPoint { get; init; } = Point3d.Unset;
    public Point3d ContinuityLabel1Anchor { get; init; } = Point3d.Unset;
    public Point3d ContinuityLabel2Anchor { get; init; } = Point3d.Unset;

    public void Dispose()
    {
        Surface.Dispose();
        foreach (var b in Breps)
            b.Dispose();
        FullEdgeCurve1?.Dispose();
        FullEdgeCurve2?.Dispose();
        ParamSlideCurve1?.Dispose();
        ParamSlideCurve1Start?.Dispose();
        ParamSlideCurve1End?.Dispose();
        ParamSlideCurve2?.Dispose();
        ParamSlideCurve2Start?.Dispose();
        ParamSlideCurve2End?.Dispose();
        ShiftedContactCurve1?.Dispose();
        ShiftedContactCurve2?.Dispose();
        TrimmedParentSurface1?.Dispose();
        TrimmedParentSurface2?.Dispose();
        if (Side1ParentTrims is not null)
        {
            foreach (var t in Side1ParentTrims) t.Dispose();
        }
        if (Side2ParentTrims is not null)
        {
            foreach (var t in Side2ParentTrims) t.Dispose();
        }
    }
}

/// <summary>
/// Session-scoped cache for sampled parent boundary geometry and multi-patch split stations.
/// Dramatically accelerates interactive dragging (FormFactor, Shape, Crown, Custom CV/Angle/Scale, Degree)
/// by skipping redundant Rhino ClosestPoint / curvature sampling whenever parent edges and ranges are unchanged.
/// </summary>
public sealed class BlendBoundaryCache : IDisposable
{
    internal readonly record struct CacheKey(
        bool ModifyRange,
        bool RangeStartManual,
        bool RangeEndManual,
        double R1s, double R1e, double R2s, double R2e,
        bool ModifyParameter,
        double P1, double P2,
        bool Flip1, bool Flip2,
        bool FlipTan1, bool FlipTan2,
        EdgeAlignMode StartAlign, EdgeAlignMode EndAlign,
        BlendOutputType OutputType,
        bool BezierSurfaces,
        double ShortEdgeTol,
        InteriorFlowMode InteriorFlow,
        int TargetSamples,
        bool ExplicitControl,
        bool HasParentOverrides,
        bool S1HasCosGeom, bool S1HasEnd,
        double S1SpSU, double S1SpSV, double S1SpEU, double S1SpEV,
        bool S1HasSpMid, double S1SpMA, double S1SpMB,
        bool S2HasCosGeom, bool S2HasEnd,
        double S2SpSU, double S2SpSV, double S2SpEU, double S2SpEV,
        bool S2HasSpMid, double S2SpMA, double S2SpMB);

    private CacheKey? _key;
    internal SampledBoundaryContext? Ctx1 { get; private set; }
    internal SampledBoundaryContext? Ctx2 { get; private set; }
    internal double ResolvedR1s { get; private set; }
    internal double ResolvedR1e { get; private set; }
    internal double ResolvedR2s { get; private set; }
    internal double ResolvedR2e { get; private set; }
    internal List<MultiPatchStation>? MergedStations { get; private set; }
    internal List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? PerPatchInputs { get; private set; }

    internal bool Matches(CacheKey key) => _key.HasValue && _key.Value == key && Ctx1 is not null && Ctx2 is not null;

    internal void Store(
        CacheKey key,
        SampledBoundaryContext ctx1,
        SampledBoundaryContext ctx2,
        double r1s, double r1e, double r2s, double r2e,
        List<MultiPatchStation>? mergedStations,
        List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs)
    {
        Invalidate();
        _key = key;
        Ctx1 = ctx1;
        Ctx2 = ctx2;
        ResolvedR1s = r1s;
        ResolvedR1e = r1e;
        ResolvedR2s = r2s;
        ResolvedR2e = r2e;
        MergedStations = mergedStations;
        PerPatchInputs = perPatchInputs;
    }

    public void Invalidate()
    {
        _key = null;
        Ctx1?.Dispose();
        Ctx2?.Dispose();
        Ctx1 = null;
        Ctx2 = null;
        MergedStations = null;
        PerPatchInputs = null;
    }

    public void Dispose() => Invalidate();
}

/// <summary>
/// Central service evaluating a BlendDefinition (single-edge or multi-edge chain) into a RhinoBlendOutput.
/// </summary>
public static class BlendSolveService
{
    public static bool TrySolve(
        RhinoDoc doc,
        BlendDefinition def,
        out RhinoBlendOutput? output,
        out string? error,
        BlendBoundaryCache? boundaryCache = null,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        output = null;
        error = null;

        if (def.Side1Segments.Count == 0 || def.Side2Segments.Count == 0)
        {
            error = "Missing boundary segments for Side 1 or Side 2.";
            return false;
        }

        SampledBoundaryContext? ctx1 = null;
        SampledBoundaryContext? ctx2 = null;
        bool ownContexts = false;
        NurbsSurface? nurbs = null;
        List<Brep>? breps = null;
        Curve? fullCrv1 = null;
        Curve? fullCrv2 = null;
        Curve? slideCrv1 = null;
        Curve? slideCrv1Start = null;
        Curve? slideCrv1End = null;
        Curve? slideCrv2 = null;
        Curve? slideCrv2Start = null;
        Curve? slideCrv2End = null;
        Curve? shiftCrv1 = null;
        Curve? shiftCrv2 = null;
        Surface? trimSrf1 = null;
        Surface? trimSrf2 = null;
        List<ParentTrimEntry>? parentTrims1 = null;
        List<ParentTrimEntry>? parentTrims2 = null;
        bool transferredToOutput = false;

        try
        {
            var p = def.Parameters;
            bool side1IsChain = def.Side1Segments.Count > 1;
            bool side2IsChain = def.Side2Segments.Count > 1;

            double p1Shift = p.ModifyParameter ? p.Side1Parameter : 0.0;
            double p2Shift = p.ModifyParameter ? p.Side2Parameter : 0.0;

            int segMax = System.Math.Max(def.Side1Segments.Count, def.Side2Segments.Count);
            bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(p.OutputType, p.BezierSurfaces);
            int clampedUDeg = System.Math.Clamp(p.UDegree, 1, 9);
            int clampedUSpans = System.Math.Clamp(p.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
            int explicitUCount = (effectiveBezier && clampedUSpans > 1 && clampedUDeg >= 4)
                ? clampedUDeg + 1 + (clampedUSpans - 1) * System.Math.Max(1, clampedUDeg - 2)
                : clampedUDeg + clampedUSpans;
            int targetSamples = !p.ExplicitControl
                ? System.Math.Clamp(System.Math.Max(97, segMax * 25), 97, 161)
                : System.Math.Clamp(System.Math.Max(33, System.Math.Max(segMax * 17, explicitUCount * 3 + 1)), 33, 193);
            int subSamples = !p.ExplicitControl
                ? 81
                : System.Math.Clamp(System.Math.Max(25, explicitUCount * 3 + 1), 25, 161);

            var s1PrimarySeg = def.Side1Segments[0];
            var s2PrimarySeg = def.Side2Segments[0];
            bool s1IsDraggableCos = !side1IsChain && ShortPathCosResolver.IsOpenDraggableCos(doc, s1PrimarySeg);
            bool s2IsDraggableCos = !side2IsChain && ShortPathCosResolver.IsOpenDraggableCos(doc, s2PrimarySeg);
            bool s1HasCosGeom = !side1IsChain && (s1PrimarySeg.IsShortPathCos || s1PrimarySeg.HasCosWarp);
            bool s2HasCosGeom = !side2IsChain && (s2PrimarySeg.IsShortPathCos || s2PrimarySeg.HasCosWarp);
            bool s1HasEnd = s1PrimarySeg.IsShortPathCos || s1PrimarySeg.HasCosWarpEndpoints;
            bool s2HasEnd = s2PrimarySeg.IsShortPathCos || s2PrimarySeg.HasCosWarpEndpoints;
            bool s1HasSpMid = s1PrimarySeg.HasShortPathMid || s1PrimarySeg.HasCosWarpMid;
            bool s2HasSpMid = s2PrimarySeg.HasShortPathMid || s2PrimarySeg.HasCosWarpMid;
            bool hasOverrides = parentBrepOverrides is { Count: > 0 };

            var cacheKey = new BlendBoundaryCache.CacheKey(
                p.ModifyRange,
                p.RangeStartManual,
                p.RangeEndManual,
                p.ModifyRange ? p.Side1RangeStart : 0.0,
                p.ModifyRange ? p.Side1RangeEnd : 1.0,
                p.ModifyRange ? p.Side2RangeStart : 0.0,
                p.ModifyRange ? p.Side2RangeEnd : 1.0,
                p.ModifyParameter,
                p1Shift,
                p2Shift,
                p.FlipSide1Direction,
                p.FlipSide2Direction,
                p.FlipSide1Tangent,
                p.FlipSide2Tangent,
                p.StartAlign,
                p.EndAlign,
                p.OutputType,
                effectiveBezier,
                p.ShortEdgeTolerance,
                p.InteriorFlow,
                targetSamples,
                p.ExplicitControl,
                hasOverrides,
                s1HasCosGeom, s1HasEnd,
                s1HasEnd ? s1PrimarySeg.ShortPathStartU : 0.0,
                s1HasEnd ? s1PrimarySeg.ShortPathStartV : 0.0,
                s1HasEnd ? s1PrimarySeg.ShortPathEndU : 0.0,
                s1HasEnd ? s1PrimarySeg.ShortPathEndV : 0.0,
                s1HasSpMid,
                s1HasSpMid ? s1PrimarySeg.ShortPathMidAlong : 0.0,
                s1HasSpMid ? s1PrimarySeg.ShortPathMidAcross : 0.0,
                s2HasCosGeom, s2HasEnd,
                s2HasEnd ? s2PrimarySeg.ShortPathStartU : 0.0,
                s2HasEnd ? s2PrimarySeg.ShortPathStartV : 0.0,
                s2HasEnd ? s2PrimarySeg.ShortPathEndU : 0.0,
                s2HasEnd ? s2PrimarySeg.ShortPathEndV : 0.0,
                s2HasSpMid,
                s2HasSpMid ? s2PrimarySeg.ShortPathMidAlong : 0.0,
                s2HasSpMid ? s2PrimarySeg.ShortPathMidAcross : 0.0);

            double r1s, r1e, r2s, r2e;
            List<MultiPatchStation>? mergedStations = null;
            List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs = null;

            if (boundaryCache is not null && boundaryCache.Matches(cacheKey))
            {
                ctx1 = boundaryCache.Ctx1!;
                ctx2 = boundaryCache.Ctx2!;
                r1s = boundaryCache.ResolvedR1s;
                r1e = boundaryCache.ResolvedR1e;
                r2s = boundaryCache.ResolvedR2s;
                r2e = boundaryCache.ResolvedR2e;
                mergedStations = boundaryCache.MergedStations;
                perPatchInputs = boundaryCache.PerPatchInputs;
            }
            else
            {
                var (flow1, flow2) = FlowControlResolver.Resolve(
                    doc,
                    def.Side1Segments, p.FlipSide1Direction, p1Shift,
                    def.Side2Segments, p.FlipSide2Direction, p2Shift,
                    p,
                    parentBrepOverrides);

                r1s = flow1.RangeStart;
                r1e = flow1.RangeEnd;
                r2s = flow2.RangeStart;
                r2e = flow2.RangeEnd;

                ownContexts = true;
                bool side1HasCos = def.Side1Segments.Exists(s => s.IsCurveOnSurface);
                bool side2HasCos = def.Side2Segments.Exists(s => s.IsCurveOnSurface);
                Point3d? oppMidForSide1 = side1HasCos ? CosSupportResolver.TryGetBoundaryMidpoint(doc, def.Side2Segments, parentBrepOverrides) : null;
                Point3d? oppMidForSide2 = side2HasCos ? CosSupportResolver.TryGetBoundaryMidpoint(doc, def.Side1Segments, parentBrepOverrides) : null;
                var s1Primary = def.Side1Segments[0];
                var s2Primary = def.Side2Segments[0];

                ctx1 = side1IsChain
                    ? BoundaryChainSampler.SampleMultiSegmentContext(
                        doc, def.Side1Segments, r1s, r1e, p.FlipSide1Direction, targetSamples,
                        flow1.ExtendStartTarget, flow1.ExtendEndTarget,
                        flipTangent: p.FlipSide1Tangent, parameterOffset: p1Shift, oppositeMidPoint: oppMidForSide1,
                        parentBrepOverrides: parentBrepOverrides)
                    : RhinoEdgeSampler.SampleContextFromSegment(
                        doc, s1Primary, r1s, r1e, p.FlipSide1Direction, targetSamples, p1Shift,
                        flow1.ExtendStartTarget, flow1.ExtendEndTarget,
                        flipTangent: p.FlipSide1Tangent, oppositeMidPoint: oppMidForSide1,
                        parentBrepOverrides: parentBrepOverrides);

                ctx2 = side2IsChain
                    ? BoundaryChainSampler.SampleMultiSegmentContext(
                        doc, def.Side2Segments, r2s, r2e, p.FlipSide2Direction, targetSamples,
                        flow2.ExtendStartTarget, flow2.ExtendEndTarget,
                        flipTangent: p.FlipSide2Tangent, parameterOffset: p2Shift, oppositeMidPoint: oppMidForSide2,
                        parentBrepOverrides: parentBrepOverrides)
                    : RhinoEdgeSampler.SampleContextFromSegment(
                        doc, s2Primary, r2s, r2e, p.FlipSide2Direction, targetSamples, p2Shift,
                        flow2.ExtendStartTarget, flow2.ExtendEndTarget,
                        flipTangent: p.FlipSide2Tangent, oppositeMidPoint: oppMidForSide2,
                        parentBrepOverrides: parentBrepOverrides);

                if (p.OutputType == BlendOutputType.MultipleSurfaces)
                {
                    mergedStations = ResolveMergedMultiPatchStations(
                        ctx1, r1s, r1e, p.FlipSide1Direction,
                        ctx2, r2s, r2e, p.FlipSide2Direction,
                        p.ShortEdgeTolerance,
                        p.InteriorFlow);

                    if (p.InteriorFlow != InteriorFlowMode.Free && mergedStations.Count > 2)
                    {
                        perPatchInputs = SampleSubPatchInputs(
                            doc, def,
                            ctx1.BoundaryInput, ctx2.BoundaryInput,
                            r1s, r1e, p.FlipSide1Direction, p.FlipSide1Tangent, p1Shift, flow1.ExtendStartTarget, flow1.ExtendEndTarget,
                            r2s, r2e, p.FlipSide2Direction, p.FlipSide2Tangent, p2Shift, flow2.ExtendStartTarget, flow2.ExtendEndTarget,
                            mergedStations, subSamples, parentBrepOverrides);
                    }
                }

                if (boundaryCache is not null)
                {
                    boundaryCache.Store(cacheKey, ctx1, ctx2, r1s, r1e, r2s, r2e, mergedStations, perPatchInputs);
                    ownContexts = false;
                }
            }

            var side1 = ctx1.BoundaryInput;
            var side2 = ctx2.BoundaryInput;

            // Ensure equal sample count between both sides.
            if (side1.Samples.Length != side2.Samples.Length)
                throw new InvalidOperationException("Side 1 and Side 2 sample counts mismatched.");

            double posTol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
            BlendSolveResult solved = p.OutputType == BlendOutputType.MultipleSurfaces && mergedStations is not null
                ? MultiSurfaceBlendSolver.SolveMultiple(side1, side2, mergedStations, perPatchInputs, p, positionTolerance: posTol)
                : SingleSpanBlendSolver.Solve(side1, side2, p, positionTolerance: posTol);

            nurbs = RhinoSurfaceBuilder.ToNurbsSurface(solved.Surface);
            breps = BuildOutputBreps(solved, nurbs);

            int mid = side1.Samples.Length / 2;
            var s1Mid = side1.Samples[mid];
            var s2Mid = side2.Samples[mid];

            var baseDirs1 = EdgeAligner.ComputeDepartureDirections(side1, side2, p.StartAlign, p.EndAlign, p.ProjectPlaneNormal);
            var baseDirs2 = EdgeAligner.ComputeDepartureDirections(side2, side1, p.StartAlign, p.EndAlign, p.ProjectPlaneNormal);

            bool isCustom = p.BlendControl == BlendControlMode.Custom;
            var activeDirs1 = isCustom
                ? EdgeAligner.ComputeDepartureDirections(side1, side2, p.StartAlign, p.EndAlign, p.ProjectPlaneNormal, p.CustomSide1StartAngleDeg, p.CustomSide1EndAngleDeg)
                : baseDirs1;
            var activeDirs2 = isCustom
                ? EdgeAligner.ComputeDepartureDirections(side2, side1, p.StartAlign, p.EndAlign, p.ProjectPlaneNormal, p.CustomSide2StartAngleDeg, p.CustomSide2EndAngleDeg)
                : baseDirs2;

            var dir1 = activeDirs1[mid];
            var dir2 = activeDirs2[mid];

            double midChord = System.Math.Max((s2Mid.Position - s1Mid.Position).Length, 1e-3);
            double startChord = System.Math.Max((side2.Samples[0].Position - side1.Samples[0].Position).Length, 1e-3);
            double endChord = System.Math.Max((side2.Samples[^1].Position - side1.Samples[^1].Position).Length, 1e-3);
            double baseLen = midChord * 0.25;

            // Actual solved boundary hull lengths at Start, Mid (at global u = 0.5), and End (multi-patch aware).
            BSplineSurfaceData firstPatch = solved.PatchSurfaces is { Count: > 1 } multiPatches ? multiPatches[0] : solved.Surface;
            BSplineSurfaceData lastPatch = solved.PatchSurfaces is { Count: > 1 } multiPatchesLast ? multiPatchesLast[^1] : solved.Surface;
            ResolveMidPatchLocation(solved, mergedStations, out BSplineSurfaceData midPatch, out double midPatchU);

            int firstVLast = firstPatch.VCount - 1;
            int midUMid = System.Math.Clamp((int)System.Math.Round(midPatchU * (midPatch.UCount - 1)), 0, midPatch.UCount - 1);
            int midVLast = midPatch.VCount - 1;
            int lastULast = lastPatch.UCount - 1;
            int lastVLast = lastPatch.VCount - 1;

            double solvedHullLen1 = midVLast >= 1
                ? Vec3.Distance(midPatch.ControlPoints[midUMid, 0], midPatch.ControlPoints[midUMid, 1])
                : baseLen;
            double solvedHullLen2 = midVLast >= 1
                ? Vec3.Distance(midPatch.ControlPoints[midUMid, midVLast], midPatch.ControlPoints[midUMid, midVLast - 1])
                : baseLen;

            double s1StartLen = firstVLast >= 1
                ? Vec3.Distance(firstPatch.ControlPoints[0, 0], firstPatch.ControlPoints[0, 1])
                : startChord * 0.25;
            double s1EndLen = lastVLast >= 1
                ? Vec3.Distance(lastPatch.ControlPoints[lastULast, 0], lastPatch.ControlPoints[lastULast, 1])
                : endChord * 0.25;
            double s2StartLen = firstVLast >= 1
                ? Vec3.Distance(firstPatch.ControlPoints[0, firstVLast], firstPatch.ControlPoints[0, firstVLast - 1])
                : startChord * 0.25;
            double s2EndLen = lastVLast >= 1
                ? Vec3.Distance(lastPatch.ControlPoints[lastULast, lastVLast], lastPatch.ControlPoints[lastULast, lastVLast - 1])
                : endChord * 0.25;

            // Evaluate exact midpoint surface tangent lengths when UCount is even, curved, or multi-patch.
            BSplineBasis.EvaluateSurface(midPatch, midPatchU, 0.0, out _, out _, out Vec3 bvS1Mid, out _, out _, out _);
            BSplineBasis.EvaluateSurface(midPatch, midPatchU, 1.0, out _, out _, out Vec3 bvS2Mid, out _, out _, out _);
            double vDegScale = System.Math.Max(midPatch.VDegree, 1);
            double s1MidArrowLen = System.Math.Max(bvS1Mid.Length / vDegScale, midChord * 0.04);
            double s2MidArrowLen = System.Math.Max(bvS2Mid.Length / vDegScale, midChord * 0.04);

            var angS1Start = BuildAngleAnchor(side1.Samples[0], baseDirs1[0], activeDirs1[0], isEnd: false, p.CustomSide1StartAngleDeg, startChord);
            var angS1End = BuildAngleAnchor(side1.Samples[^1], baseDirs1[^1], activeDirs1[^1], isEnd: true, p.CustomSide1EndAngleDeg, endChord);
            var angS2Start = BuildAngleAnchor(side2.Samples[0], baseDirs2[0], activeDirs2[0], isEnd: false, p.CustomSide2StartAngleDeg, startChord);
            var angS2End = BuildAngleAnchor(side2.Samples[^1], baseDirs2[^1], activeDirs2[^1], isEnd: true, p.CustomSide2EndAngleDeg, endChord);

            var arrS1Start = BuildStationArrow(side1.Samples[0].Position, activeDirs1[0], s1StartLen, p.CustomSide1StartScale, startChord);
            var arrS1Mid = BuildStationArrow(s1Mid.Position, activeDirs1[mid], s1MidArrowLen, p.CustomSide1MidScale, midChord);
            var arrS1End = BuildStationArrow(side1.Samples[^1].Position, activeDirs1[^1], s1EndLen, p.CustomSide1EndScale, endChord);
            var arrS2Start = BuildStationArrow(side2.Samples[0].Position, activeDirs2[0], s2StartLen, p.CustomSide2StartScale, startChord);
            var arrS2Mid = BuildStationArrow(s2Mid.Position, activeDirs2[mid], s2MidArrowLen, p.CustomSide2MidScale, midChord);
            var arrS2End = BuildStationArrow(side2.Samples[^1].Position, activeDirs2[^1], s2EndLen, p.CustomSide2EndScale, endChord);

            ResolveRangeHandleAnchors(
                ctx1, side1, r1s, r1e, p.FlipSide1Direction,
                out Point3d s1StartPt, out Vector3d s1StartInward,
                out Point3d s1EndPt, out Vector3d s1EndInward, out double s1ActiveLen);
            ResolveRangeHandleAnchors(
                ctx2, side2, r2s, r2e, p.FlipSide2Direction,
                out Point3d s2StartPt, out Vector3d s2StartInward,
                out Point3d s2EndPt, out Vector3d s2EndInward, out double s2ActiveLen);

            Point3d s1ParamPt = EvalCurveAtParamFraction(ctx1.ParamSlideCurve, p1Shift, RhinoEdgeSampler.ToPoint3d(s1Mid.Position));
            Point3d s2ParamPt = EvalCurveAtParamFraction(ctx2.ParamSlideCurve, p2Shift, RhinoEdgeSampler.ToPoint3d(s2Mid.Position));

            ResolveParamHandleAnchor(ctx1.ParamSlideCurveStart ?? ctx1.ParamSlideCurve, side1.Samples[0], out Point3d s1ParamStartPt, out Vector3d s1ParamStartAxis);
            ResolveParamHandleAnchor(ctx1.ParamSlideCurveEnd ?? ctx1.ParamSlideCurve, side1.Samples[^1], out Point3d s1ParamEndPt, out Vector3d s1ParamEndAxis);
            ResolveParamHandleAnchor(ctx2.ParamSlideCurveStart ?? ctx2.ParamSlideCurve, side2.Samples[0], out Point3d s2ParamStartPt, out Vector3d s2ParamStartAxis);
            ResolveParamHandleAnchor(ctx2.ParamSlideCurveEnd ?? ctx2.ParamSlideCurve, side2.Samples[^1], out Point3d s2ParamEndPt, out Vector3d s2ParamEndAxis);

            // Compute 3D Crown manipulator anchor at the exact analytical crown apex (global u = 0.5, v = 0.5).
            BSplineBasis.EvaluateSurface(midPatch, midPatchU, 0.5, out Vec3 crownSrfVec, out _, out _, out _, out _, out _);
            Point3d crownSrfPt = RhinoEdgeSampler.ToPoint3d(crownSrfVec);

            Vec3 crownAxisVec = ComputePositiveCrownAxis(s1Mid, s2Mid);
            Vector3d crownAxis = RhinoEdgeSampler.ToVector3d(crownAxisVec);
            double signedCrownH = ComputeSignedCrownHeight(p, midChord);
            Point3d crownBaseOrigin = crownSrfPt - crownAxis * signedCrownH;

            fullCrv1 = ctx1.FullContactCurve?.DuplicateCurve();
            fullCrv2 = ctx2.FullContactCurve?.DuplicateCurve();
            slideCrv1 = ctx1.ParamSlideCurve?.DuplicateCurve();
            slideCrv1Start = ctx1.ParamSlideCurveStart?.DuplicateCurve();
            slideCrv1End = ctx1.ParamSlideCurveEnd?.DuplicateCurve();
            slideCrv2 = ctx2.ParamSlideCurve?.DuplicateCurve();
            slideCrv2Start = ctx2.ParamSlideCurveStart?.DuplicateCurve();
            slideCrv2End = ctx2.ParamSlideCurveEnd?.DuplicateCurve();
            shiftCrv1 = ctx1.ShiftedContactCurve?.DuplicateCurve();
            shiftCrv2 = ctx2.ShiftedContactCurve?.DuplicateCurve();
            trimSrf1 = ctx1.TrimmedParentSurface?.Duplicate() as Surface;
            trimSrf2 = ctx2.TrimmedParentSurface?.Duplicate() as Surface;
            parentTrims1 = DuplicateParentTrims(ctx1.ParentTrims);
            parentTrims2 = DuplicateParentTrims(ctx2.ParentTrims);

            double s1LenTotal = Vec3.Distance(side1.Samples[0].Position, side1.Samples[^1].Position);
            double s2LenTotal = Vec3.Distance(side2.Samples[0].Position, side2.Samples[^1].Position);
            double flipArrowLen = System.Math.Clamp(midChord * 0.22, 0.5, System.Math.Max(midChord * 0.35, 0.5));
            double flipEdgeShift1 = System.Math.Clamp(System.Math.Max(s1LenTotal, midChord) * 0.14, midChord * 0.08, midChord * 0.30);
            double flipEdgeShift2 = System.Math.Clamp(System.Math.Max(s2LenTotal, midChord) * 0.14, midChord * 0.08, midChord * 0.30);

            Vector3d fAxis1 = RhinoEdgeSampler.ToVector3d(dir1);
            Vector3d fEdge1 = RhinoEdgeSampler.ToVector3d(s1Mid.EdgeTangent);
            Point3d fOrigin1 = RhinoEdgeSampler.ToPoint3d(s1Mid.Position) + fEdge1 * flipEdgeShift1 + fAxis1 * (midChord * 0.06);

            Vector3d fAxis2 = RhinoEdgeSampler.ToVector3d(dir2);
            Vector3d fEdge2 = RhinoEdgeSampler.ToVector3d(s2Mid.EdgeTangent);
            Point3d fOrigin2 = RhinoEdgeSampler.ToPoint3d(s2Mid.Position) + fEdge2 * flipEdgeShift2 + fAxis2 * (midChord * 0.06);

            Point3d spS1Start = Point3d.Unset, spS1End = Point3d.Unset, spS1Mid = Point3d.Unset;
            Point3d spS2Start = Point3d.Unset, spS2End = Point3d.Unset, spS2Mid = Point3d.Unset;
            if (s1IsDraggableCos)
            {
                ShortPathCosResolver.TryEvaluateDraggableCosAnchors(
                    doc, s1PrimarySeg, parentBrepOverrides,
                    out spS1Start, out spS1End, out spS1Mid, out _, out _, out _, out _);
            }
            if (s2IsDraggableCos)
            {
                ShortPathCosResolver.TryEvaluateDraggableCosAnchors(
                    doc, s2PrimarySeg, parentBrepOverrides,
                    out spS2Start, out spS2End, out spS2Mid, out _, out _, out _, out _);
            }

            // Offset Continuity Check label to u ≈ 0.30 on draggable COS sides so it never occludes the mid handle at u = 0.50
            // (red flip arrow is symmetrically offset in the opposite direction around u ≈ 0.64).
            int idx30S1 = System.Math.Clamp((int)System.Math.Round((side1.Samples.Length - 1) * 0.30), 0, side1.Samples.Length - 1);
            int idx30S2 = System.Math.Clamp((int)System.Math.Round((side2.Samples.Length - 1) * 0.30), 0, side2.Samples.Length - 1);
            Point3d labelAnchor1 = RhinoEdgeSampler.ToPoint3d(s1IsDraggableCos ? side1.Samples[idx30S1].Position : s1Mid.Position);
            Point3d labelAnchor2 = RhinoEdgeSampler.ToPoint3d(s2IsDraggableCos ? side2.Samples[idx30S2].Position : s2Mid.Position);

            output = new RhinoBlendOutput
            {
                SolveResult = solved,
                Surface = nurbs,
                Breps = breps,
                Side1Input = side1,
                Side2Input = side2,
                FullEdgeCurve1 = fullCrv1,
                FullEdgeCurve2 = fullCrv2,
                ParamSlideCurve1 = slideCrv1,
                ParamSlideCurve1Start = slideCrv1Start,
                ParamSlideCurve1End = slideCrv1End,
                ParamSlideCurve2 = slideCrv2,
                ParamSlideCurve2Start = slideCrv2Start,
                ParamSlideCurve2End = slideCrv2End,
                ShiftedContactCurve1 = shiftCrv1,
                ShiftedContactCurve2 = shiftCrv2,
                TrimmedParentSurface1 = trimSrf1,
                TrimmedParentSurface2 = trimSrf2,
                Side1ParentTrims = parentTrims1,
                Side2ParentTrims = parentTrims2,
                ResolvedSide1RangeStart = r1s,
                ResolvedSide1RangeEnd = r1e,
                ResolvedSide2RangeStart = r2s,
                ResolvedSide2RangeEnd = r2e,
                FormHandle1Origin = RhinoEdgeSampler.ToPoint3d(s1Mid.Position),
                FormHandle1Axis = fAxis1,
                FormHandle1BaseLength = baseLen,
                FormHandle1SolvedLength = System.Math.Max(solvedHullLen1, midChord * 0.04),
                FormHandle2Origin = RhinoEdgeSampler.ToPoint3d(s2Mid.Position),
                FormHandle2Axis = fAxis2,
                FormHandle2BaseLength = baseLen,
                FormHandle2SolvedLength = System.Math.Max(solvedHullLen2, midChord * 0.04),
                Side1StartPoint = s1StartPt,
                Side1StartInwardDir = s1StartInward,
                Side1EndPoint = s1EndPt,
                Side1EndInwardDir = s1EndInward,
                Side1ActiveEdgeLength = s1ActiveLen,
                Side2StartPoint = s2StartPt,
                Side2StartInwardDir = s2StartInward,
                Side2EndPoint = s2EndPt,
                Side2EndInwardDir = s2EndInward,
                Side2ActiveEdgeLength = s2ActiveLen,
                Side1ParamPoint = s1ParamPt,
                Side1ParamStartPoint = s1ParamStartPt,
                Side1ParamStartAxis = s1ParamStartAxis,
                Side1ParamEndPoint = s1ParamEndPt,
                Side1ParamEndAxis = s1ParamEndAxis,
                Side2ParamPoint = s2ParamPt,
                Side2ParamStartPoint = s2ParamStartPt,
                Side2ParamStartAxis = s2ParamStartAxis,
                Side2ParamEndPoint = s2ParamEndPt,
                Side2ParamEndAxis = s2ParamEndAxis,
                CrownSurfacePoint = crownSrfPt,
                CrownBaseOrigin = crownBaseOrigin,
                CrownAxis = crownAxis,
                CrownMidChord = midChord,
                CrownSignedHeight = signedCrownH,
                CustomAngleS1Start = angS1Start,
                CustomAngleS1End = angS1End,
                CustomAngleS2Start = angS2Start,
                CustomAngleS2End = angS2End,
                CustomArrowS1Start = arrS1Start,
                CustomArrowS1Mid = arrS1Mid,
                CustomArrowS1End = arrS1End,
                CustomArrowS2Start = arrS2Start,
                CustomArrowS2Mid = arrS2Mid,
                CustomArrowS2End = arrS2End,
                FlipTan1Origin = fOrigin1,
                FlipTan1Direction = -fAxis1,
                FlipTan1Length = flipArrowLen,
                FlipTan2Origin = fOrigin2,
                FlipTan2Direction = -fAxis2,
                FlipTan2Length = flipArrowLen,
                Side1IsShortPathCos = s1IsDraggableCos,
                Side2IsShortPathCos = s2IsDraggableCos,
                Side1IsRegularCos = s1IsDraggableCos && s1PrimarySeg.IsRegularCos,
                Side2IsRegularCos = s2IsDraggableCos && s2PrimarySeg.IsRegularCos,
                ShortPathS1StartPoint = spS1Start,
                ShortPathS1EndPoint = spS1End,
                ShortPathS1MidPoint = spS1Mid,
                ShortPathS2StartPoint = spS2Start,
                ShortPathS2EndPoint = spS2End,
                ShortPathS2MidPoint = spS2Mid,
                ContinuityLabel1Anchor = labelAnchor1,
                ContinuityLabel2Anchor = labelAnchor2
            };

            transferredToOutput = true;
            return true;
        }
        catch (Exception ex)
        {
            error = ex.Message;
            return false;
        }
        finally
        {
            if (!transferredToOutput)
            {
                nurbs?.Dispose();
                if (breps is not null) { foreach (var b in breps) b.Dispose(); }
                fullCrv1?.Dispose();
                fullCrv2?.Dispose();
                slideCrv1?.Dispose();
                slideCrv1Start?.Dispose();
                slideCrv1End?.Dispose();
                slideCrv2?.Dispose();
                slideCrv2Start?.Dispose();
                slideCrv2End?.Dispose();
                shiftCrv1?.Dispose();
                shiftCrv2?.Dispose();
                trimSrf1?.Dispose();
                trimSrf2?.Dispose();
                if (parentTrims1 is not null) { foreach (var t in parentTrims1) t.Dispose(); }
                if (parentTrims2 is not null) { foreach (var t in parentTrims2) t.Dispose(); }
            }

            if (ownContexts)
            {
                ctx1?.Dispose();
                ctx2?.Dispose();
            }
        }
    }

    private static void ResolveMidPatchLocation(
        BlendSolveResult solved,
        List<MultiPatchStation>? mergedStations,
        out BSplineSurfaceData midPatch,
        out double midPatchU)
    {
        if (solved.PatchSurfaces is not { Count: > 1 } patches)
        {
            midPatch = solved.Surface;
            midPatchU = 0.5;
            return;
        }

        // Exact station mapping when each patch corresponds 1:1 with mergedStations intervals.
        if (mergedStations is not null && mergedStations.Count == patches.Count + 1)
        {
            for (int k = 0; k < patches.Count; k++)
            {
                double uStart = 0.5 * (mergedStations[k].U1 + mergedStations[k].U2);
                double uEnd = 0.5 * (mergedStations[k + 1].U1 + mergedStations[k + 1].U2);
                if (0.5 <= uEnd + 1e-9 || k == patches.Count - 1)
                {
                    double span = System.Math.Max(uEnd - uStart, 1e-9);
                    midPatch = patches[k];
                    midPatchU = System.Math.Clamp((0.5 - uStart) / span, 0.0, 1.0);
                    return;
                }
            }
        }

        // Geometric centerline length fallback when Bezier decomposition creates more patches than stations.
        var patchLens = new double[patches.Count];
        double totalLen = 0.0;
        for (int k = 0; k < patches.Count; k++)
        {
            BSplineBasis.EvaluateSurface(patches[k], 0.0, 0.5, out Vec3 p0, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(patches[k], 0.5, 0.5, out Vec3 pm, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(patches[k], 1.0, 0.5, out Vec3 p1, out _, out _, out _, out _, out _);
            double len = Vec3.Distance(p0, pm) + Vec3.Distance(pm, p1);
            patchLens[k] = len;
            totalLen += len;
        }

        if (totalLen > 1e-9)
        {
            double halfLen = 0.5 * totalLen;
            double cum = 0.0;
            for (int k = 0; k < patches.Count; k++)
            {
                double nextCum = cum + patchLens[k];
                if (halfLen <= nextCum + 1e-9 || k == patches.Count - 1)
                {
                    midPatch = patches[k];
                    midPatchU = patchLens[k] > 1e-9
                        ? System.Math.Clamp((halfLen - cum) / patchLens[k], 0.0, 1.0)
                        : 0.5;
                    return;
                }
                cum = nextCum;
            }
        }

        midPatch = patches[patches.Count / 2];
        midPatchU = patches.Count % 2 == 0 ? 0.0 : 0.5;
    }

    private static List<Brep> BuildOutputBreps(BlendSolveResult solved, NurbsSurface primaryNurbs)
    {
        var patches = solved.PatchSurfaces;
        if (patches is null || patches.Count <= 1)
        {
            var single = primaryNurbs.ToBrep() ?? throw new InvalidOperationException("Failed to convert NurbsSurface to Brep.");
            return new List<Brep> { single };
        }

        // ADR-0003: Multiple Surfaces emit separate unjoined single-face Brep objects (grouped on commit).
        var patchBreps = new List<Brep>(patches.Count);
        try
        {
            foreach (var patch in patches)
            {
                using var srf = RhinoSurfaceBuilder.ToNurbsSurface(patch);
                var b = srf.ToBrep();
                if (b is not null)
                    patchBreps.Add(b);
            }

            if (patchBreps.Count == 0)
            {
                var fallback = primaryNurbs.ToBrep() ?? throw new InvalidOperationException("Failed to build patch Breps.");
                patchBreps.Add(fallback);
            }

            return patchBreps;
        }
        catch
        {
            foreach (var b in patchBreps)
                b.Dispose();
            throw;
        }
    }

    private static List<MultiPatchStation> ResolveMergedMultiPatchStations(
        SampledBoundaryContext ctx1, double r1s, double r1e, bool flip1,
        SampledBoundaryContext ctx2, double r2s, double r2e, bool flip2,
        double shortEdgeTolerance,
        InteriorFlowMode interiorFlow)
    {
        var raw = new List<MultiPatchStation>();

        // Pre-oriented curves (from Flow Control Extend) already cover [0, 1] along blend U.
        bool effFlip1 = ctx1.IsFullCurvePreOriented ? false : flip1;
        double effR1s = ctx1.IsFullCurvePreOriented ? 0.0 : r1s;
        double effR1e = ctx1.IsFullCurvePreOriented ? 1.0 : r1e;

        bool effFlip2 = ctx2.IsFullCurvePreOriented ? false : flip2;
        double effR2s = ctx2.IsFullCurvePreOriented ? 0.0 : r2s;
        double effR2e = ctx2.IsFullCurvePreOriented ? 1.0 : r2e;

        double len1 = ctx1.FullContactCurve is not null ? ctx1.FullContactCurve.GetLength() * (effR1e - effR1s) : 1.0;
        double len2 = ctx2.FullContactCurve is not null ? ctx2.FullContactCurve.GetLength() * (effR2e - effR2s) : 1.0;
        double snapTol = System.Math.Max(shortEdgeTolerance, 1e-4);

        var breaks1 = ctx1.SegmentBreakFractions;
        var breaks2 = ctx2.SegmentBreakFractions;
        var usedBreak1 = breaks1 is not null ? new bool[breaks1.Count] : null;
        var usedBreak2 = breaks2 is not null ? new bool[breaks2.Count] : null;
        var break1RawIndex = breaks1 is not null ? new int[breaks1.Count] : null;
        if (break1RawIndex is not null)
            Array.Fill(break1RawIndex, -1);

        // Project every Side 1 interior segment junction across onto Side 2, snapping to a nearby
        // real opposite seam on Side 2 before creating an extra sliver station.
        if (breaks1 is { Count: > 0 } && ctx1.FullContactCurve is not null && ctx2.FullContactCurve is not null)
        {
            for (int i = 0; i < breaks1.Count; i++)
            {
                double u1 = breaks1[i];
                Point3d pt1 = EvalOrientedSubFraction(ctx1.FullContactCurve, effR1s, effR1e, effFlip1, u1);
                if (!TryProjectPointToOrientedSubFraction(ctx2.FullContactCurve, effR2s, effR2e, effFlip2, pt1, out double u2Proj))
                    continue;

                int snappedJ = -1;
                double bestDist = snapTol;
                if (breaks2 is not null && usedBreak2 is not null)
                {
                    for (int j = 0; j < breaks2.Count; j++)
                    {
                        if (usedBreak2[j]) continue;
                        double d = System.Math.Abs(breaks2[j] - u2Proj) * len2;
                        if (d <= bestDist)
                        {
                            bestDist = d;
                            snappedJ = j;
                        }
                    }
                }

                if (snappedJ >= 0)
                {
                    usedBreak1![i] = true;
                    usedBreak2![snappedJ] = true;
                    break1RawIndex![i] = raw.Count;
                    raw.Add(new MultiPatchStation(u1, breaks2![snappedJ]));
                }
                else
                {
                    break1RawIndex![i] = raw.Count;
                    // Under Interior = Free, keep single-sided seams exact at u1 so 0.5*(U1+U2) never drifts on skewed ends.
                    raw.Add(new MultiPatchStation(u1, interiorFlow == InteriorFlowMode.Free ? u1 : u2Proj));
                }
            }
        }

        // Project every remaining unpaired Side 2 interior segment junction across onto Side 1,
        // snapping to a nearby unpaired Side 1 real seam if skewed projection missed in the reverse pass.
        if (breaks2 is { Count: > 0 } && ctx1.FullContactCurve is not null && ctx2.FullContactCurve is not null)
        {
            for (int j = 0; j < breaks2.Count; j++)
            {
                if (usedBreak2![j]) continue;

                double u2 = breaks2[j];
                Point3d pt2 = EvalOrientedSubFraction(ctx2.FullContactCurve, effR2s, effR2e, effFlip2, u2);
                if (!TryProjectPointToOrientedSubFraction(ctx1.FullContactCurve, effR1s, effR1e, effFlip1, pt2, out double u1Proj))
                    continue;

                int snappedI = -1;
                double bestDist = snapTol;
                if (breaks1 is not null && usedBreak1 is not null)
                {
                    for (int i = 0; i < breaks1.Count; i++)
                    {
                        if (usedBreak1[i]) continue;
                        double d = System.Math.Abs(breaks1[i] - u1Proj) * len1;
                        if (d <= bestDist)
                        {
                            bestDist = d;
                            snappedI = i;
                        }
                    }
                }

                if (snappedI >= 0)
                {
                    usedBreak1![snappedI] = true;
                    usedBreak2[j] = true;
                    int existingIdx = break1RawIndex![snappedI];
                    if (existingIdx >= 0)
                        raw[existingIdx] = new MultiPatchStation(breaks1![snappedI], u2);
                    else
                        raw.Add(new MultiPatchStation(breaks1![snappedI], u2));
                }
                else
                {
                    // Under Interior = Free, keep single-sided seams exact at u2 so 0.5*(U1+U2) never drifts on skewed ends.
                    raw.Add(new MultiPatchStation(interiorFlow == InteriorFlowMode.Free ? u2 : u1Proj, u2));
                }
            }
        }

        return MultiSurfaceBlendSolver.MergeShortSplitStations(raw, len1, len2, shortEdgeTolerance);
    }

    private static List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)> SampleSubPatchInputs(
        RhinoDoc doc,
        BlendDefinition def,
        EdgeBoundaryInput fullSide1,
        EdgeBoundaryInput fullSide2,
        double r1s, double r1e, bool flip1, bool flipTan1, double p1Shift, Point3d? ext1Start, Point3d? ext1End,
        double r2s, double r2e, bool flip2, bool flipTan2, double p2Shift, Point3d? ext2Start, Point3d? ext2End,
        List<MultiPatchStation> stations,
        int subSamples = 25,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        var list = new List<(EdgeBoundaryInput, EdgeBoundaryInput)>(stations.Count - 1);
        bool side1IsChain = def.Side1Segments.Count > 1;
        bool side2IsChain = def.Side2Segments.Count > 1;
        bool side1HasExt = ext1Start.HasValue || ext1End.HasValue;
        bool side2HasExt = ext2Start.HasValue || ext2End.HasValue;

        static (double subStart, double subEnd) MapSubRange(double r0, double r1, bool flip, double uA, double uB)
        {
            double span = r1 - r0;
            if (!flip)
                return (r0 + uA * span, r0 + uB * span);
            return (r1 - uB * span, r1 - uA * span);
        }

        for (int k = 0; k < stations.Count - 1; k++)
        {
            // When a side was extended, stations[].U is parameterized on the pre-oriented extended curve [0, 1],
            // so pass extension targets with applyRangeAfterExtend=true to keep every sub-patch aligned with the seams.
            var (s1a, s1b) = side1HasExt
                ? (stations[k].U1, stations[k + 1].U1)
                : MapSubRange(r1s, r1e, flip1, stations[k].U1, stations[k + 1].U1);
            var (s2a, s2b) = side2HasExt
                ? (stations[k].U2, stations[k + 1].U2)
                : MapSubRange(r2s, r2e, flip2, stations[k].U2, stations[k + 1].U2);

            var s1Prim = def.Side1Segments[0];
            var s2Prim = def.Side2Segments[0];
            Point3d? subOpp1 = def.Side1Segments.Exists(s => s.IsCurveOnSurface) ? CosSupportResolver.TryGetBoundaryMidpoint(doc, def.Side2Segments, parentBrepOverrides) : null;
            Point3d? subOpp2 = def.Side2Segments.Exists(s => s.IsCurveOnSurface) ? CosSupportResolver.TryGetBoundaryMidpoint(doc, def.Side1Segments, parentBrepOverrides) : null;

            using var subCtx1 = side1IsChain
                ? BoundaryChainSampler.SampleMultiSegmentContext(
                    doc, def.Side1Segments, s1a, s1b, flip1, subSamples, ext1Start, ext1End,
                    exactSampleCount: true, applyRangeAfterExtend: side1HasExt, flipTangent: flipTan1, parameterOffset: p1Shift, oppositeMidPoint: subOpp1,
                    parentBrepOverrides: parentBrepOverrides)
                : RhinoEdgeSampler.SampleContextFromSegment(
                    doc, s1Prim, s1a, s1b, flip1, subSamples, p1Shift,
                    ext1Start, ext1End, applyRangeAfterExtend: side1HasExt, flipTangent: flipTan1, oppositeMidPoint: subOpp1,
                    parentBrepOverrides: parentBrepOverrides);

            using var subCtx2 = side2IsChain
                ? BoundaryChainSampler.SampleMultiSegmentContext(
                    doc, def.Side2Segments, s2a, s2b, flip2, subSamples, ext2Start, ext2End,
                    exactSampleCount: true, applyRangeAfterExtend: side2HasExt, flipTangent: flipTan2, parameterOffset: p2Shift, oppositeMidPoint: subOpp2,
                    parentBrepOverrides: parentBrepOverrides)
                : RhinoEdgeSampler.SampleContextFromSegment(
                    doc, s2Prim, s2a, s2b, flip2, subSamples, p2Shift,
                    ext2Start, ext2End, applyRangeAfterExtend: side2HasExt, flipTangent: flipTan2, oppositeMidPoint: subOpp2,
                    parentBrepOverrides: parentBrepOverrides);

            double u1Mid = 0.5 * (stations[k].U1 + stations[k + 1].U1);
            double u2Mid = 0.5 * (stations[k].U2 + stations[k + 1].U2);
            var alignedSub1 = AlignSubPatchToFullChain(subCtx1.BoundaryInput, fullSide1, u1Mid);
            var alignedSub2 = AlignSubPatchToFullChain(subCtx2.BoundaryInput, fullSide2, u2Mid);
            list.Add((alignedSub1, alignedSub2));
        }

        return list;
    }

    private static EdgeBoundaryInput AlignSubPatchToFullChain(
        EdgeBoundaryInput sub,
        EdgeBoundaryInput fullChain,
        double uMid)
    {
        static bool TryPickSurfaceSample(EdgeSample[] samples, int centerIdx, out EdgeSample found)
        {
            int n = samples.Length;
            for (int off = 0; off < n; off++)
            {
                int hi = centerIdx + off;
                if (hi >= 0 && hi < n && samples[hi].HasSurface)
                {
                    found = samples[hi];
                    return true;
                }
                int lo = centerIdx - off;
                if (lo >= 0 && lo < n && samples[lo].HasSurface)
                {
                    found = samples[lo];
                    return true;
                }
            }
            found = default;
            return false;
        }

        int fullCenter = System.Math.Clamp((int)System.Math.Round(uMid * (fullChain.Samples.Length - 1)), 0, System.Math.Max(0, fullChain.Samples.Length - 1));
        int subCenter = sub.Samples.Length / 2;

        if (!TryPickSurfaceSample(fullChain.Samples, fullCenter, out EdgeSample refSample) ||
            !TryPickSurfaceSample(sub.Samples, subCenter, out EdgeSample subMid))
        {
            return sub;
        }

        bool flipNormal = Vec3.Dot(subMid.SurfaceNormal, refSample.SurfaceNormal) < 0.0;
        bool flipCross = Vec3.Dot(subMid.CrossTangent, refSample.CrossTangent) < 0.0;
        if (!flipNormal && !flipCross)
            return sub;

        double nSign = flipNormal ? -1.0 : 1.0;
        double cSign = flipCross ? -1.0 : 1.0;
        double ncSign = nSign * cSign;

        var alignedSamples = new EdgeSample[sub.Samples.Length];
        for (int i = 0; i < sub.Samples.Length; i++)
        {
            var s = sub.Samples[i];
            if (!s.HasSurface)
            {
                alignedSamples[i] = s;
                continue;
            }

            alignedSamples[i] = s with
            {
                CrossTangent = s.CrossTangent * cSign,
                SurfaceNormal = s.SurfaceNormal * nSign,
                KappaEE = s.KappaEE * nSign,
                KappaEC = s.KappaEC * ncSign,
                KappaCC = s.KappaCC * nSign,
                CrossCurvatureRate = s.CrossCurvatureRate * ncSign,
                IsoCrossDirection = s.IsoCrossDirection.HasValue ? s.IsoCrossDirection.Value * cSign : null
            };
        }

        UntrimmedIsoStrip? strip = sub.UntrimmedStrip;
        if (flipCross && strip is not null)
        {
            strip = new UntrimmedIsoStrip
            {
                AlongDegree = strip.AlongDegree,
                AlongSpans = strip.AlongSpans,
                IsAlongUniform = strip.IsAlongUniform,
                CrossC11 = strip.CrossC11,
                CrossC21 = strip.CrossC21,
                CrossC22 = strip.CrossC22,
                CrossC31 = strip.CrossC31,
                CrossC32 = strip.CrossC32,
                CrossC33 = strip.CrossC33,
                Row0 = strip.Row0,
                Row1 = strip.Row1,
                Row2 = strip.Row2,
                Row3 = strip.Row3,
                FlipCrossDirection = !strip.FlipCrossDirection
            };
        }

        return new EdgeBoundaryInput
        {
            Samples = alignedSamples,
            UntrimmedStrip = strip,
            ExactCurve = sub.ExactCurve,
            AdjacentStartTangent = (flipCross && sub.AdjacentStartTangent.HasValue) ? -sub.AdjacentStartTangent.Value : sub.AdjacentStartTangent,
            AdjacentEndTangent = (flipCross && sub.AdjacentEndTangent.HasValue) ? -sub.AdjacentEndTangent.Value : sub.AdjacentEndTangent
        };
    }

    private static Point3d EvalOrientedSubFraction(Curve fullCurve, double r0, double r1, bool flip, double uNorm)
    {
        double frac = flip ? r1 - uNorm * (r1 - r0) : r0 + uNorm * (r1 - r0);
        return EvalCurveAtFraction(fullCurve, frac, fullCurve.PointAtStart);
    }

    private static bool TryProjectPointToOrientedSubFraction(
        Curve fullCurve, double r0, double r1, bool flip, Point3d pt, out double uNorm)
    {
        uNorm = 0.0;
        double span = r1 - r0;
        if (span <= 1e-6 || !fullCurve.ClosestPoint(pt, out double t))
            return false;

        double total = fullCurve.GetLength();
        if (total <= 1e-6) return false;
        double sub = fullCurve.GetLength(new Interval(fullCurve.Domain.T0, t));
        double rawFrac = System.Math.Clamp(sub / total, 0.0, 1.0);
        double mapped = flip ? (r1 - rawFrac) / span : (rawFrac - r0) / span;
        if (mapped <= 1e-4 || mapped >= 1.0 - 1e-4)
            return false;

        uNorm = mapped;
        return true;
    }

    private static CustomAngleHandleAnchor BuildAngleAnchor(
        EdgeSample sample,
        Vec3 baseDir,
        Vec3 currentDir,
        bool isEnd,
        double angleOffsetDeg,
        double localChord)
    {
        Vec3 norm = sample.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 bDir = baseDir.UnitizeOrDefault(sample.CrossTangent);
        // Orthogonal tangent axis matching EdgeAligner's +theta direction (from CrossTangent toward +EdgeTangent).
        Vec3 orthoRaw = sample.EdgeTangent - bDir * Vec3.Dot(sample.EdgeTangent, bDir);
        Vec3 bOrtho = orthoRaw.TryUnitize(out var uo)
            ? uo
            : Vec3.Cross(norm, bDir).UnitizeOrDefault(sample.EdgeTangent);
        // Ensure positive dot with EdgeTangent when baseDir is near CrossTangent.
        if (Vec3.Dot(bDir, sample.CrossTangent) > 0.0 && Vec3.Dot(bOrtho, sample.EdgeTangent) < 0.0)
            bOrtho = -bOrtho;

        Vec3 inwardEdge = isEnd ? -sample.EdgeTangent : sample.EdgeTangent;
        Vec3 cDir = currentDir.UnitizeOrDefault(bDir);
        double displayAngle = Vec3.AngleRadians(inwardEdge, cDir) * (180.0 / System.Math.PI);
        double dialRadius = System.Math.Max(localChord * 0.13, 0.22);

        return new CustomAngleHandleAnchor(
            RhinoEdgeSampler.ToPoint3d(sample.Position),
            RhinoEdgeSampler.ToVector3d(bDir),
            RhinoEdgeSampler.ToVector3d(bOrtho),
            RhinoEdgeSampler.ToVector3d(inwardEdge),
            RhinoEdgeSampler.ToVector3d(cDir),
            RhinoEdgeSampler.ToVector3d(norm),
            angleOffsetDeg,
            displayAngle,
            dialRadius);
    }

    private static CustomStationArrowAnchor BuildStationArrow(
        Vec3 origin,
        Vec3 dir,
        double solvedLen,
        double currentScale,
        double localChord)
    {
        double safeScale = System.Math.Clamp(currentScale, 0.10, 4.00);
        double clampedLen = System.Math.Max(solvedLen, localChord * 0.04);
        double baseAt1 = System.Math.Max(clampedLen / safeScale, localChord * 0.04);

        return new CustomStationArrowAnchor(
            RhinoEdgeSampler.ToPoint3d(origin),
            RhinoEdgeSampler.ToVector3d(dir),
            clampedLen,
            baseAt1,
            safeScale);
    }

    private static Vec3 ComputePositiveCrownAxis(EdgeSample e1, EdgeSample e2) =>
        SingleSpanBlendSolver.ComputeCrownDirection(e1, e2, e2.Position - e1.Position);

    private static double ComputeSignedCrownHeight(BlendParameters p, double midChord)
    {
        if (p.CrownMode == CrownMode.Off)
            return 0.0;
        double sign = p.FlipCrown ? -1.0 : 1.0;
        return p.CrownMode == CrownMode.Proportional
            ? sign * p.Crown * midChord
            : sign * p.Crown;
    }

    private static Point3d EvalCurveAtFraction(Curve? curve, double frac, Point3d fallback)
    {
        if (curve is null) return fallback;
        double f = System.Math.Clamp(frac, 0.0, 1.0);
        if (curve.NormalizedLengthParameter(f, out double t))
            return curve.PointAt(t);
        return curve.PointAt(curve.Domain.ParameterAt(f));
    }

    private static Point3d EvalCurveAtParamFraction(Curve? curve, double frac, Point3d fallback)
    {
        if (curve is null) return fallback;
        double f = System.Math.Clamp(frac, 0.0, 1.0);
        return curve.PointAt(curve.Domain.ParameterAt(f));
    }

    private static void ResolveRangeHandleAnchors(
        SampledBoundaryContext ctx,
        EdgeBoundaryInput input,
        double rStart,
        double rEnd,
        bool flipDirection,
        out Point3d startPt,
        out Vector3d startInwardDir,
        out Point3d endPt,
        out Vector3d endInwardDir,
        out double activeEdgeLen)
    {
        EdgeSample s0 = input.Samples[0];
        EdgeSample s1 = input.Samples[^1];
        Point3d pU0 = RhinoEdgeSampler.ToPoint3d(s0.Position);
        Point3d pU1 = RhinoEdgeSampler.ToPoint3d(s1.Position);
        Vector3d tanU0 = RhinoEdgeSampler.ToVector3d(s0.EdgeTangent);
        Vector3d tanU1 = -RhinoEdgeSampler.ToVector3d(s1.EdgeTangent);
        if (!tanU0.Unitize()) tanU0 = Vector3d.XAxis;
        if (!tanU1.Unitize()) tanU1 = -Vector3d.XAxis;

        // Raw Side*RangeStart maps to blend u=0 when unflipped, or blend u=1 when flipped.
        startPt = flipDirection ? pU1 : pU0;
        startInwardDir = flipDirection ? tanU1 : tanU0;
        endPt = flipDirection ? pU0 : pU1;
        endInwardDir = flipDirection ? tanU0 : tanU1;

        double fullLen = ctx.FullContactCurve?.GetLength() ?? pU0.DistanceTo(pU1);
        activeEdgeLen = ctx.IsFullCurvePreOriented
            ? System.Math.Max(fullLen, 1e-4)
            : System.Math.Max(fullLen * System.Math.Max(rEnd - rStart, 0.02), 1e-4);
    }

    private static void ResolveParamHandleAnchor(
        Curve? slideCurve,
        EdgeSample endpointSample,
        out Point3d anchorPt,
        out Vector3d slideAxis)
    {
        anchorPt = RhinoEdgeSampler.ToPoint3d(endpointSample.Position);
        slideAxis = RhinoEdgeSampler.ToVector3d(endpointSample.IsoCrossDirection ?? endpointSample.CrossTangent);
        if (slideCurve is not null && slideCurve.ClosestPoint(anchorPt, out double t))
        {
            Vector3d crvTan = slideCurve.TangentAt(t);
            if (crvTan.Unitize())
                slideAxis = crvTan;
        }
        if (!slideAxis.Unitize())
            slideAxis = Vector3d.YAxis;
    }

    private static List<ParentTrimEntry>? DuplicateParentTrims(IReadOnlyList<ParentTrimEntry>? source)
    {
        if (source is null || source.Count == 0)
            return null;
        var list = new List<ParentTrimEntry>(source.Count);
        foreach (var entry in source)
            list.Add(entry.Duplicate());
        return list;
    }
}
