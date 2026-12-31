using System;
using System.Collections.Generic;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Viewport anchor and local direction frame for one variable draft station.
/// </summary>
public readonly record struct DraftStationAnchor(
    int StationIndex,
    double ParamU,
    double Length,
    double AngleDegrees,
    Point3d Origin,
    Vector3d Tangent,
    Vector3d FlangeDir,
    Vector3d TiltAxis);

/// <summary>
/// Viewport anchor and local direction frame for a per-chain flip arrow in batch disjoint-chain mode.
/// </summary>
public readonly record struct DraftChainFlipAnchor(
    int ChainIndex,
    Point3d Origin,
    Vector3d Tangent,
    Vector3d FlangeDir,
    Vector3d SideOffset,
    bool IsFlipped);

/// <summary>
/// Disposable Rhino-level solve output for Multi-Surface Draft.
/// </summary>
public sealed class RhinoDraftOutput : IDisposable
{
    public required List<Brep> Breps { get; init; }
    public required DraftSolveResult CoreResult { get; init; }
    public required IReadOnlyList<BSplineSurfaceData> DisplaySurfaces { get; init; }
    public IReadOnlyList<DraftStationAnchor> StationAnchors { get; init; } = Array.Empty<DraftStationAnchor>();
    public IReadOnlyList<DraftChainFlipAnchor> ChainFlipAnchors { get; init; } = Array.Empty<DraftChainFlipAnchor>();
    public int ChainCount { get; init; } = 1;
    public bool HasDisjointChains => ChainCount > 1;
    public Curve? SpineCurve { get; init; }
    public Curve? FullSpineCurve { get; init; }
    public double FullSpineLength { get; init; }
    public Point3d RangeStartPoint { get; init; } = Point3d.Unset;
    public Vector3d RangeStartInwardDir { get; init; } = Vector3d.Unset;
    public Point3d RangeEndPoint { get; init; } = Point3d.Unset;
    public Vector3d RangeEndInwardDir { get; init; } = Vector3d.Unset;
    public Vector3d ResolvedPullVector { get; init; }
    public bool IsClosedLoop { get; init; }
    public bool AllHaveSupportSurface { get; init; }
    public int CornerTrimSuccessCount { get; init; }
    public int CornerTrimFallbackCount { get; init; }
    public int TrimConvertSuccessCount { get; init; }
    public int TrimConvertFallbackCount { get; init; }
    public string? WarningMessage { get; init; }
    public DraftManipulatorAnchor Anchor { get; init; }

    public void Dispose()
    {
        foreach (Brep? brep in Breps)
            brep?.Dispose();
        Breps.Clear();
        SpineCurve?.Dispose();
        if (FullSpineCurve is not null && !ReferenceEquals(FullSpineCurve, SpineCurve))
            FullSpineCurve.Dispose();
    }
}

/// <summary>
/// Orchestrates Rhino-side Multi-Surface Draft solving: chain resolution, pull-vector resolution,
/// Core B-Spline surface solving, Brep conversion, and G0 corner flange intersection trimming.
/// </summary>
public static class DraftSolveService
{
    public static bool TrySolve(
        RhinoDoc doc,
        DraftDefinition def,
        out RhinoDraftOutput? output,
        out string? errorMessage,
        RhinoViewport? viewport = null,
        bool preferSavedViewDirection = false)
    {
        output = null;
        errorMessage = null;

        if (doc is null || def is null)
        {
            errorMessage = "Document and DraftDefinition are required.";
            return false;
        }

        double r0 = def.Parameters.EffectiveRangeStart;
        double r1 = def.Parameters.EffectiveRangeEnd;
        bool isBezierDraft = def.Parameters.OutputType == BlendOutputType.MultipleSurfaces && def.Parameters.BezierSurfaces;
        int draftSampleCount = 33;
        if (isBezierDraft)
        {
            int expCtrl = def.Parameters.ExplicitControl
                ? def.Parameters.EffectiveUDegree + 1 + (def.Parameters.EffectiveUSpans - 1) * System.Math.Max(1, def.Parameters.EffectiveUDegree - 2)
                : 32;
            draftSampleCount = System.Math.Clamp(System.Math.Max(65, expCtrl * 2 + 17), 65, 161);
        }
        if (!DraftChainResolver.TryResolve(doc, def.InputSegments, out ResolvedDraftChain? chain, out errorMessage, sampleCount: draftSampleCount, rangeStart: r0, rangeEnd: r1) ||
            chain is null)
        {
            return false;
        }

        // Resolve pull vector in Rhino space (falling back to Core spec resolution if needed).
        Vector3d pullDir;
        if (!AlignVectorHelper.TryResolveVector(doc, viewport, def.Parameters.PullVector, out pullDir, preferSavedViewDirection))
        {
            Vec3 corePull = DraftFrameBuilder.ResolvePullVector(def.Parameters.PullVector);
            pullDir = new Vector3d(corePull.X, corePull.Y, corePull.Z);
            if (!pullDir.Unitize())
                pullDir = Vector3d.ZAxis;
        }

        DraftParameters effectiveParams = def.Parameters;
        if (!chain.AllHaveSupportSurface && effectiveParams.Type == DraftType.Normal)
            effectiveParams = effectiveParams with { Type = DraftType.Draft };
        if (chain.HasDisjointChains && effectiveParams.VariableDraft)
            effectiveParams = effectiveParams with { VariableDraft = false };
        if ((chain.HasDisjointChains || chain.IsClosedLoop) && effectiveParams.ModifyRange)
            effectiveParams = effectiveParams with { ModifyRange = false };

        DraftSolveResult coreResult;
        try
        {
            coreResult = DraftSurfaceSolver.Solve(
                chain.SubChains,
                effectiveParams,
                new Vec3(pullDir.X, pullDir.Y, pullDir.Z),
                doc.ModelAbsoluteTolerance);
        }
        catch (Exception ex)
        {
            errorMessage = ex.Message;
            return false;
        }

        var breps = new List<Brep>(coreResult.Patches.Count);
        try
        {
            foreach (DraftPatchResult patch in coreResult.Patches)
            {
                Brep brep = RhinoSurfaceBuilder.ToBrep(patch.Surface);
                breps.Add(brep);
            }

            int trimSuccess = 0;
            int trimFallback = 0;
            int convertSuccess = 0;
            int convertFallback = 0;

            var sourceSurfaces = new BSplineSurfaceData[coreResult.Patches.Count];
            for (int i = 0; i < coreResult.Patches.Count; i++)
                sourceSurfaces[i] = coreResult.Patches[i].Surface;
            var convertedSurfaces = new BSplineSurfaceData?[coreResult.Patches.Count];

            bool bezierMode = effectiveParams.OutputType == BlendOutputType.MultipleSurfaces && effectiveParams.BezierSurfaces;
            if (effectiveParams.IntersectFlanges && chain.CornerJunctions.Count > 0 && breps.Count >= 2)
            {
                var cornerPairs = BuildCornerPatchPairs(coreResult.Patches, chain.CornerJunctions, effectiveParams);
                if (cornerPairs.Count > 0)
                {
                    DraftCornerIntersector.IntersectAdjacentCorners(
                        breps,
                        cornerPairs,
                        effectiveParams.EffectiveLength,
                        doc.ModelAbsoluteTolerance,
                        out trimSuccess,
                        out trimFallback,
                        effectiveParams.TrimConvert,
                        sourceSurfaces,
                        convertedSurfaces,
                        out convertSuccess,
                        out convertFallback,
                        explicitControl: effectiveParams.ExplicitControl,
                        explicitMaxUSpans: effectiveParams.EffectiveMaxSpans,
                        bezierSurfaces: bezierMode);
                }
            }

            var displaySurfaces = new List<BSplineSurfaceData>(sourceSurfaces.Length);
            var finalBreps = new List<Brep>(breps.Count);
            for (int i = 0; i < sourceSurfaces.Length; i++)
            {
                if (bezierMode && convertedSurfaces[i] is { } convSurf && (convSurf.USpans > 1 || convSurf.VSpans > 1))
                {
                    // Losslessly split any multi-span converted surface into strict 1x1 single-span Bezier patches.
                    List<BSplineSurfaceData> bezPatches = BSplineBasis.DecomposeSurfaceUVToBezier(convSurf);
                    breps[i].Dispose();
                    foreach (BSplineSurfaceData bez in bezPatches)
                    {
                        finalBreps.Add(RhinoSurfaceBuilder.ToBrep(bez));
                        displaySurfaces.Add(bez);
                    }
                }
                else
                {
                    finalBreps.Add(breps[i]);
                    displaySurfaces.Add(convertedSurfaces[i] ?? sourceSurfaces[i]);
                }
            }
            breps = finalBreps;

            var warnings = new List<string>(3);
            if (coreResult.HasSteepSlopeWarning)
                warnings.Add("Steep curve slope relative to pull vector was clamped for True Mold Draft.");
            if (trimFallback > 0)
                warnings.Add($"{trimFallback} corner intersection(s) fell back to untrimmed flanges.");
            if (convertFallback > 0)
                warnings.Add($"{convertFallback} Trim Convert surface(s) kept as trimmed Breps.");
            string? warning = warnings.Count > 0 ? string.Join(" ", warnings) : null;

            Curve? spineCurve = null;
            Curve? fullSpineCurve = null;
            double fullSpineLen = chain.TotalLength;
            Point3d rangeStartPt = Point3d.Unset;
            Vector3d rangeStartDir = Vector3d.Unset;
            Point3d rangeEndPt = Point3d.Unset;
            Vector3d rangeEndDir = Vector3d.Unset;
            IReadOnlyList<DraftStationAnchor> stationAnchors = Array.Empty<DraftStationAnchor>();
            IReadOnlyList<DraftChainFlipAnchor> chainFlipAnchors = Array.Empty<DraftChainFlipAnchor>();

            if (!chain.HasDisjointChains)
            {
                DraftChainResolver.BuildGlobalSpineCurve(doc, def.InputSegments, out fullSpineCurve);
                if (fullSpineCurve is not null && fullSpineCurve.IsValid)
                    fullSpineLen = System.Math.Max(fullSpineCurve.GetLength(), 1e-4);

                if (effectiveParams.ModifyRange && !chain.IsClosedLoop && fullSpineCurve is not null && (r0 > 1e-4 || r1 < 1.0 - 1e-4))
                    spineCurve = DraftChainResolver.TrimCurveByNormalizedArcLength(fullSpineCurve, r0, r1);
                else
                    spineCurve = fullSpineCurve;

                if (effectiveParams.ModifyRange && !chain.IsClosedLoop && spineCurve is not null && spineCurve.IsValid)
                {
                    rangeStartPt = spineCurve.PointAtStart;
                    rangeStartDir = spineCurve.TangentAtStart;
                    if (!rangeStartDir.Unitize()) rangeStartDir = Vector3d.XAxis;

                    rangeEndPt = spineCurve.PointAtEnd;
                    rangeEndDir = -spineCurve.TangentAtEnd;
                    if (!rangeEndDir.Unitize()) rangeEndDir = -Vector3d.XAxis;
                }

                stationAnchors = BuildStationAnchors(chain, effectiveParams, pullDir);
            }
            else
            {
                chainFlipAnchors = BuildChainFlipAnchors(chain, coreResult, displaySurfaces, effectiveParams, pullDir);
            }

            output = new RhinoDraftOutput
            {
                Breps = breps,
                CoreResult = coreResult,
                DisplaySurfaces = displaySurfaces,
                StationAnchors = stationAnchors,
                ChainFlipAnchors = chainFlipAnchors,
                ChainCount = chain.ChainCount,
                SpineCurve = spineCurve,
                FullSpineCurve = fullSpineCurve,
                FullSpineLength = fullSpineLen,
                RangeStartPoint = rangeStartPt,
                RangeStartInwardDir = rangeStartDir,
                RangeEndPoint = rangeEndPt,
                RangeEndInwardDir = rangeEndDir,
                ResolvedPullVector = pullDir,
                IsClosedLoop = chain.IsClosedLoop,
                AllHaveSupportSurface = chain.AllHaveSupportSurface,
                CornerTrimSuccessCount = trimSuccess,
                CornerTrimFallbackCount = trimFallback,
                TrimConvertSuccessCount = convertSuccess,
                TrimConvertFallbackCount = convertFallback,
                WarningMessage = warning,
                Anchor = chain.Anchor
            };
            return true;
        }
        catch (Exception ex)
        {
            foreach (Brep b in breps)
                b.Dispose();
            errorMessage = ex.Message;
            return false;
        }
    }

    private static List<(int IndexA, int IndexB, Point3d CornerPoint)> BuildCornerPatchPairs(
        IReadOnlyList<DraftPatchResult> patches,
        IReadOnlyList<DraftCornerJunction> junctions,
        DraftParameters parameters)
    {
        var pairs = new List<(int IndexA, int IndexB, Point3d CornerPoint)>();
        bool splitSides = parameters.DoubleSided && !parameters.DoubleSidedSingleSurface;

        AddSidePairs(patches, junctions, secondSide: false, pairs);
        if (splitSides)
            AddSidePairs(patches, junctions, secondSide: true, pairs);

        return pairs;
    }

    private static List<DraftChainFlipAnchor> BuildChainFlipAnchors(
        ResolvedDraftChain chain,
        DraftSolveResult coreResult,
        IReadOnlyList<BSplineSurfaceData> displaySurfaces,
        DraftParameters parameters,
        Vector3d pullDir)
    {
        var anchors = new List<DraftChainFlipAnchor>(chain.Components.Count);
        foreach (ResolvedDraftComponent comp in chain.Components)
        {
            Vector3d flangeDir = Vector3d.Unset;
            for (int pIdx = 0; pIdx < coreResult.Patches.Count && pIdx < displaySurfaces.Count; pIdx++)
            {
                if (coreResult.Patches[pIdx].ChainIndex == comp.ChainIndex)
                {
                    var srf = displaySurfaces[pIdx];
                    int uMid = srf.UCount / 2;
                    var p0 = srf.ControlPoints[uMid, 0];
                    var p1 = srf.ControlPoints[uMid, srf.VCount - 1];
                    var v = new Vector3d(p1.X - p0.X, p1.Y - p0.Y, p1.Z - p0.Z);
                    if (v.IsValid && v.Unitize())
                        flangeDir = v;
                    break;
                }
            }

            if (!flangeDir.IsValid || !flangeDir.Unitize())
            {
                flangeDir = parameters.Type == DraftType.Normal && comp.Anchor.Normal.IsValid
                    ? comp.Anchor.Normal
                    : pullDir;
                if (!flangeDir.IsValid || !flangeDir.Unitize())
                    flangeDir = Vector3d.ZAxis;
                if (parameters.FlipDirection)
                    flangeDir.Reverse();
            }

            Vector3d tangent = comp.Anchor.Tangent;
            if (!tangent.IsValid || !tangent.Unitize())
                tangent = Vector3d.XAxis;

            Vector3d sideOffset = Vector3d.CrossProduct(flangeDir, tangent);
            if (!sideOffset.IsValid || !sideOffset.Unitize())
            {
                sideOffset = comp.Anchor.Cross;
                if (!sideOffset.IsValid || !sideOffset.Unitize())
                    sideOffset = Vector3d.XAxis;
            }

            anchors.Add(new DraftChainFlipAnchor(
                ChainIndex: comp.ChainIndex,
                Origin: comp.Anchor.Origin,
                Tangent: tangent,
                FlangeDir: flangeDir,
                SideOffset: sideOffset,
                IsFlipped: parameters.IsChainFlipped(comp.ChainIndex)));
        }
        return anchors;
    }

    private static List<DraftStationAnchor> BuildStationAnchors(
        ResolvedDraftChain chain,
        DraftParameters parameters,
        Vector3d pullDir)
    {
        if (!parameters.VariableDraft)
            return new List<DraftStationAnchor>();

        var stations = DraftVariableEvaluator.EnsureDefaultStations(parameters);
        var anchors = new List<DraftStationAnchor>(stations.Count);
        var pullVec = new Vec3(pullDir.X, pullDir.Y, pullDir.Z);

        for (int i = 0; i < stations.Count; i++)
        {
            var st = stations[i];
            DraftSubChainInput target = chain.SubChains[0];
            for (int c = 0; c < chain.SubChains.Count; c++)
            {
                var sc = chain.SubChains[c];
                if (st.ParamU >= sc.GlobalUStart - 1e-6 && st.ParamU <= sc.GlobalUEnd + 1e-6)
                {
                    target = sc;
                    break;
                }
            }

            double gSpan = System.Math.Max(target.GlobalUEnd - target.GlobalUStart, 1e-9);
            double localU = System.Math.Clamp((st.ParamU - target.GlobalUStart) / gSpan, 0.0, 1.0);
            EdgeSample sample = InterpolateSampleAtLocalU(target.Samples, localU);

            Vec3[] dirArr = DraftFrameBuilder.ComputeDirections(
                new[] { sample }, parameters, pullVec, secondSide: false, new[] { st.AngleDegrees }, out _);
            Vec3 dVec = dirArr[0];

            var origin = new Point3d(sample.Position.X, sample.Position.Y, sample.Position.Z);
            var tangent = new Vector3d(sample.EdgeTangent.X, sample.EdgeTangent.Y, sample.EdgeTangent.Z);
            if (!tangent.Unitize()) tangent = Vector3d.XAxis;
            var flangeDir = new Vector3d(dVec.X, dVec.Y, dVec.Z);
            if (!flangeDir.Unitize()) flangeDir = Vector3d.ZAxis;
            var tiltAxis = Vector3d.CrossProduct(flangeDir, tangent);
            if (!tiltAxis.Unitize()) tiltAxis = Vector3d.YAxis;

            anchors.Add(new DraftStationAnchor(
                StationIndex: i,
                ParamU: st.ParamU,
                Length: st.Length,
                AngleDegrees: st.AngleDegrees,
                Origin: origin,
                Tangent: tangent,
                FlangeDir: flangeDir,
                TiltAxis: tiltAxis));
        }

        return anchors;
    }

    private static EdgeSample InterpolateSampleAtLocalU(EdgeSample[] samples, double localU)
    {
        if (samples.Length == 1)
            return samples[0];

        double u = System.Math.Clamp(localU, 0.0, 1.0);
        int idx = samples.Length - 2;
        for (int i = 0; i < samples.Length - 1; i++)
        {
            if (u <= samples[i + 1].NormalizedU)
            {
                idx = i;
                break;
            }
        }

        EdgeSample a = samples[idx];
        EdgeSample b = samples[idx + 1];
        double denom = System.Math.Max(b.NormalizedU - a.NormalizedU, 1e-12);
        double t = System.Math.Clamp((u - a.NormalizedU) / denom, 0.0, 1.0);

        Vec3 pos = a.Position * (1.0 - t) + b.Position * t;
        Vec3 tan = (a.EdgeTangent * (1.0 - t) + b.EdgeTangent * t).UnitizeOrDefault(a.EdgeTangent);
        Vec3 cross = (a.CrossTangent * (1.0 - t) + b.CrossTangent * t).UnitizeOrDefault(a.CrossTangent);
        Vec3 nrm = (a.SurfaceNormal * (1.0 - t) + b.SurfaceNormal * t).UnitizeOrDefault(a.SurfaceNormal);

        return new EdgeSample(u, pos, tan, cross, nrm, 0.0, 0.0, 0.0, a.HasSurface && b.HasSurface);
    }

    private static void AddSidePairs(
        IReadOnlyList<DraftPatchResult> patches,
        IReadOnlyList<DraftCornerJunction> junctions,
        bool secondSide,
        List<(int IndexA, int IndexB, Point3d CornerPoint)> pairs)
    {
        foreach (var junction in junctions)
        {
            int lastOfA = -1;
            int maxSegA = int.MinValue;
            int firstOfB = -1;
            int minSegB = int.MaxValue;

            for (int i = 0; i < patches.Count; i++)
            {
                DraftPatchResult p = patches[i];
                if (p.IsSecondSide != secondSide)
                    continue;

                if (p.SubChainIndex == junction.SubChainA && p.SegmentIndex >= maxSegA)
                {
                    maxSegA = p.SegmentIndex;
                    lastOfA = i;
                }

                if (p.SubChainIndex == junction.SubChainB && p.SegmentIndex < minSegB)
                {
                    minSegB = p.SegmentIndex;
                    firstOfB = i;
                }
            }

            if (lastOfA >= 0 && firstOfB >= 0 && lastOfA != firstOfB)
                pairs.Add((lastOfA, firstOfB, junction.CornerPoint));
        }
    }
}
