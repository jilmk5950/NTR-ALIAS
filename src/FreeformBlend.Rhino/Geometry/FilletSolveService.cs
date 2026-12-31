using System;
using System.Collections.Generic;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// 3D viewport anchor geometry for one Variable Fillet size-control station along the spine.
/// </summary>
public readonly record struct VariableStationAnchor(
    int StationIndex,
    double ParamU,
    double Size,
    Point3d SpinePoint,
    Point3d ArcMidPoint,
    Vector3d SizeDirection,
    Point3d Contact1Point,
    Point3d Contact2Point);

/// <summary>
/// One evaluated cross-section curvature comb (fillet cross-section + short parent extensions) at normalized U.
/// </summary>
public readonly record struct FilletCrossSectionComb(
    double ParamU,
    IReadOnlyList<FilletCurvatureCombPoint> FilletPoints,
    IReadOnlyList<FilletCurvatureCombPoint> Side1Extension,
    IReadOnlyList<FilletCurvatureCombPoint> Side2Extension);

/// <summary>
/// Evaluated Surface Fillet result ready for viewport rendering, 3D handle anchoring,
/// cross-section curvature comb display, parent trimming / COS output, or committing to RhinoDoc.
/// </summary>
public sealed class RhinoFilletOutput : IDisposable
{
    public required FilletSolveResult SolveResult { get; init; }
    public required NurbsSurface Surface { get; init; }
    public required IReadOnlyList<Brep> Breps { get; init; }
    public Brep Brep => Breps[0];

    public Curve? SpineCurve { get; init; }
    public Curve? FullSpineCurve { get; init; }
    public Curve? ContactCurve1 { get; init; }
    public Curve? ContactCurve2 { get; init; }

    public required FilletRailStation[] RailStations { get; init; }

    // Alias 2025.1 Cross-Section Curvature Comb (1 or more cross-sections + short parent surface extensions)
    public required IReadOnlyList<FilletCrossSectionComb> CrossSectionCombs { get; init; }
    public required IReadOnlyList<FilletCurvatureCombPoint> CrossSectionCombPoints { get; init; }
    public required IReadOnlyList<FilletCurvatureCombPoint> Side1CombExtension { get; init; }
    public required IReadOnlyList<FilletCurvatureCombPoint> Side2CombExtension { get; init; }

    // Flow Control 3D anchors
    public Point3d StartFlowAnchor { get; init; }
    public Point3d EndFlowAnchor { get; init; }

    // Clickable Pink / Yellow 3D quadrant normal flip arrows
    public Point3d Side1ArrowOrigin { get; init; }
    public Vector3d Side1ArrowDir { get; init; }
    public double Side1ArrowLength { get; init; }
    public Point3d Side2ArrowOrigin { get; init; }
    public Vector3d Side2ArrowDir { get; init; }
    public double Side2ArrowLength { get; init; }

    // Main midpoint size arrow handle (used when VariableFillets is off)
    public Point3d MainSizeHandleOrigin { get; init; }
    public Vector3d MainSizeHandleDir { get; init; }
    public double MainSizeHandleLength { get; init; }
    public Point3d MainSizeArcMidPoint { get; init; }

    // Modify Range Start / End handle anchors along the spine
    public Point3d RangeStartPoint { get; init; }
    public Vector3d RangeStartInwardDir { get; init; }
    public Point3d RangeEndPoint { get; init; }
    public Vector3d RangeEndInwardDir { get; init; }
    public double SpineLength { get; init; }

    // Curvature Comb draggable U-position anchor along the spine
    public Point3d CombPositionPoint { get; init; }
    public Vector3d CombPositionTangent { get; init; }

    // Variable Fillet per-station 3D anchors
    public required IReadOnlyList<VariableStationAnchor> VariableStationAnchors { get; init; }

    // Per-face non-destructive trim & COS instructions
    public required IReadOnlyList<FilletParentTrimEntry> Side1TrimEntries { get; init; }
    public required IReadOnlyList<FilletParentTrimEntry> Side2TrimEntries { get; init; }
    public bool Side1IsAllSingleFaceBreps { get; init; }
    public bool Side2IsAllSingleFaceBreps { get; init; }

    // Continuity pill label anchors on Side 1 & Side 2 contact rails
    public Point3d ContinuityLabel1Anchor { get; init; }
    public Point3d ContinuityLabel2Anchor { get; init; }

    /// <summary>True when the solved fillet forms a closed C2 loop along U.</summary>
    public bool IsClosedLoop { get; init; }

    public void Dispose()
    {
        Surface.Dispose();
        foreach (var b in Breps)
            b.Dispose();
        SpineCurve?.Dispose();
        FullSpineCurve?.Dispose();
        ContactCurve1?.Dispose();
        ContactCurve2?.Dispose();
        foreach (var e in Side1TrimEntries)
            e.Dispose();
        foreach (var e in Side2TrimEntries)
            e.Dispose();
    }
}

/// <summary>
/// Central Rhino service evaluating a <see cref="FilletDefinition"/> into a <see cref="RhinoFilletOutput"/>.
/// </summary>
public static class FilletSolveService
{
    public static bool TrySolve(
        RhinoDoc doc,
        FilletDefinition def,
        out RhinoFilletOutput? output,
        out string? error,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        output = null;
        error = null;

        if (doc is null || def is null)
        {
            error = "Invalid document or fillet definition.";
            return false;
        }

        if (def.Side1Faces.Count == 0 || def.Side2Faces.Count == 0)
        {
            error = "Both Set 1 (Pink) and Set 2 (Yellow) must contain at least one face.";
            return false;
        }

        ResolvedFilletFaceSet? set1 = null;
        ResolvedFilletFaceSet? set2 = null;
        FilletRailSolveOutput? railOut = null;
        NurbsSurface? nurbs = null;
        List<Brep>? breps = null;
        Curve? spineCurve = null;
        Curve? fullSpineCurve = null;
        Curve? contact1 = null;
        Curve? contact2 = null;
        List<FilletParentTrimEntry>? trims1 = null;
        List<FilletParentTrimEntry>? trims2 = null;
        bool transferred = false;

        try
        {
            var p = def.Parameters;
            double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-5);

            set1 = FilletSurfaceSetResolver.Resolve(doc, def.Side1Faces, p.FlipSide1Normal, parentBrepOverrides);
            set2 = FilletSurfaceSetResolver.Resolve(doc, def.Side2Faces, p.FlipSide2Normal, parentBrepOverrides);

            int maxFaces = System.Math.Max(set1.Faces.Count, set2.Faces.Count);
            int totalFaces = set1.Faces.Count + set2.Faces.Count;
            bool effectiveBezier = RibbonStructureEngine.EffectiveBezierSurfaces(p.OutputType, p.BezierSurfaces);
            int explicitBezierStations = (p.ExplicitControl && effectiveBezier && p.USpans > 1)
                ? (p.UDegree + 1 + (p.USpans - 1) * System.Math.Max(1, p.UDegree - 2)) * 2 + 17
                : 65;
            int multiFaceStations = totalFaces >= 4 ? System.Math.Max(145, totalFaces * 25) : System.Math.Max(97, maxFaces * 33);
            int stationCount = System.Math.Clamp(
                System.Math.Max(97, System.Math.Max(multiFaceStations, explicitBezierStations)),
                97, 193);

            Func<double, double> varSizeEval = u =>
                FilletSectionSolver.EvaluateVariableSize(p.VariableStations, p.Size, u);

            Func<FilletRailStation, double, double>? centerRadEval = null;
            if (p.ConstructionType == FilletConstructionType.Radius &&
                p.ResolveEffectiveSpecify() == FilletSpecifyMode.CenterRadius &&
                p.SupportsFormFactor)
            {
                centerRadEval = (st, ff) =>
                    FilletSectionSolver.EstimateCenterRadius(new[] { st }, p with { FormFactor = ff }, 0);
            }

            if (!FilletRailSolver.TrySolveRails(
                    set1, set2, p, tol,
                    out railOut, out error,
                    variableSizeEvaluator: varSizeEval,
                    centerRadiusEvaluator: centerRadEval,
                    stationCount: stationCount) || railOut is null)
            {
                return false;
            }

            // Build MultiPatchStation list (applying ShortEdgeTolerance) whenever parent seams exist so both
            // MultipleSurfaces and minimal-patch SingleSurface fallback can leverage true parent seam locations.
            List<MultiPatchStation>? mergedStations = null;
            List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>? perPatchInputs = null;
            if (railOut.SeamBreaks.Count > 0 || railOut.SeamBreakFractions.Count > 0)
            {
                var rawInterior = new List<MultiPatchStation>(
                    railOut.SeamBreaks.Count > 0 ? railOut.SeamBreaks.Count : railOut.SeamBreakFractions.Count);
                if (railOut.SeamBreaks.Count > 0)
                {
                    foreach (var sb in railOut.SeamBreaks)
                        rawInterior.Add(new MultiPatchStation(sb.U1, sb.U2));
                }
                else
                {
                    foreach (double uBreak in railOut.SeamBreakFractions)
                        rawInterior.Add(new MultiPatchStation(uBreak, uBreak));
                }

                double len1 = System.Math.Max(railOut.ContactCurve1.GetLength(), 1e-4);
                double len2 = System.Math.Max(railOut.ContactCurve2.GetLength(), 1e-4);
                mergedStations = MultiSurfaceBlendSolver.MergeShortSplitStations(
                    rawInterior, len1, len2, p.ShortEdgeTolerance);

                if (p.OutputType == BlendOutputType.MultipleSurfaces &&
                    mergedStations.Count > 2 && !railOut.HasDiscontinuousSeams)
                {
                    perPatchInputs = BuildPerPatchBoundaryInputs(
                        railOut.Stations, mergedStations,
                        railOut.Side1AdjacentStartTangent, railOut.Side1AdjacentEndTangent,
                        railOut.Side2AdjacentStartTangent, railOut.Side2AdjacentEndTangent,
                        railOut.SeamBreaks);
                }
            }

            FilletSolveResult solved = FilletSectionSolver.Solve(
                railOut.Stations,
                p,
                mergedStations: mergedStations,
                perPatchInputs: perPatchInputs,
                positionTolerance: tol,
                side1AdjStart: railOut.Side1AdjacentStartTangent,
                side1AdjEnd: railOut.Side1AdjacentEndTangent,
                side2AdjStart: railOut.Side2AdjacentStartTangent,
                side2AdjEnd: railOut.Side2AdjacentEndTangent,
                isClosedLoop: railOut.IsClosedLoop,
                hasDiscontinuousSeams: railOut.HasDiscontinuousSeams,
                perSegmentStations: railOut.PerSegmentStations);

            def.IsClosedLoop = railOut.IsClosedLoop;

            nurbs = RhinoSurfaceBuilder.ToNurbsSurface(solved.Surface);
            breps = BuildOutputBreps(solved, nurbs);

            // Sample 1..15 cross-section curvature combs + short parent extensions.
            double combU = System.Math.Clamp(def.CombPositionU, 0.0, 1.0);
            int combDensity = System.Math.Clamp(def.CombDensity, 8, 128);
            int combCount = System.Math.Clamp(def.CombCount, 1, 15);
            var combs = BuildCrossSectionCombs(solved, set1, set2, railOut.Stations, combU, combDensity, combCount);
            var primaryComb = combs.Count > 0
                ? combs[combs.Count / 2]
                : new FilletCrossSectionComb(combU, Array.Empty<FilletCurvatureCombPoint>(), Array.Empty<FilletCurvatureCombPoint>(), Array.Empty<FilletCurvatureCombPoint>());

            // Compute midpoint main size handle & quadrant arrow sizes using the full multi-patch centerline.
            var stations = railOut.Stations;
            int midIdx = stations.Length / 2;
            var midSt = stations[midIdx];
            double midEffR = System.Math.Max(midSt.EffectiveRadius, 1e-3);
            double arrowLen = System.Math.Clamp(midEffR * 0.65, 0.5, System.Math.Max(midEffR * 1.1, 2.0));

            using Curve? centerlineCurve = BuildFilletCenterlineCurve(solved, tol);
            Point3d mainOrigin = RhinoEdgeSampler.ToPoint3d(midSt.TheoreticalCorner);
            Point3d mainChordMid = 0.5 * (
                RhinoEdgeSampler.ToPoint3d(midSt.Side1Sample.Position) +
                RhinoEdgeSampler.ToPoint3d(midSt.Side2Sample.Position));
            Point3d mainArcMid = EvaluateFilletCenterlinePoint(solved, centerlineCurve, mainChordMid, 0.5);
            Vector3d mainSpineTan = railOut.SpineCurve.NormalizedLengthParameter(0.5, out double tMidSpine)
                ? railOut.SpineCurve.TangentAt(tMidSpine)
                : railOut.SpineCurve.TangentAt(railOut.SpineCurve.Domain.Mid);
            Vector3d mainDir = ComputeOutwardCrossSectionDirection(
                mainOrigin,
                mainArcMid,
                RhinoEdgeSampler.ToVector3d(midSt.Side1Sample.SurfaceNormal + midSt.Side2Sample.SurfaceNormal),
                mainSpineTan);
            double mainHandleLen = System.Math.Max(mainArcMid.DistanceTo(mainOrigin), midEffR * 0.4);

            // Compute Modify Range Start / End handle anchors along active spine.
            double spineLen = System.Math.Max(railOut.SpineCurve.GetLength(), 1e-4);
            Point3d rangeStartPt = railOut.SpineCurve.PointAtStart;
            Vector3d rangeStartTan = railOut.SpineCurve.TangentAtStart;
            if (!rangeStartTan.Unitize()) rangeStartTan = Vector3d.XAxis;

            Point3d rangeEndPt = railOut.SpineCurve.PointAtEnd;
            Vector3d rangeEndTan = -railOut.SpineCurve.TangentAtEnd;
            if (!rangeEndTan.Unitize()) rangeEndTan = -Vector3d.XAxis;

            // Compute Comb position anchor along active spine.
            if (!railOut.SpineCurve.NormalizedLengthParameter(combU, out double tComb))
                tComb = railOut.SpineCurve.Domain.ParameterAt(combU);
            Point3d combPosPt = railOut.SpineCurve.PointAt(tComb);
            Vector3d combPosTan = railOut.SpineCurve.TangentAt(tComb);
            if (!combPosTan.Unitize()) combPosTan = Vector3d.XAxis;

            // Compute Variable Fillet station 3D anchors continuously along active spine across all patches.
            var varAnchors = BuildVariableStationAnchors(solved, centerlineCurve, railOut.SpineCurve, stations, p);

            // Continuity pill anchors at u = 0.35 on Side 1 & Side 2 contact rails to avoid overlapping midpoint handles.
            int lblIdx = System.Math.Clamp((int)System.Math.Round((stations.Length - 1) * 0.35), 0, stations.Length - 1);
            Point3d lbl1 = RhinoEdgeSampler.ToPoint3d(stations[lblIdx].Side1Sample.Position);
            Point3d lbl2 = RhinoEdgeSampler.ToPoint3d(stations[lblIdx].Side2Sample.Position);

            spineCurve = railOut.SpineCurve.DuplicateCurve();
            fullSpineCurve = railOut.FullSpineCurve.DuplicateCurve();

            // Extract exact Side 1 (v=0) and Side 2 (v=1) boundary curves from the final solved fillet surface(s)
            // so parent face trimming and COS curves match the solved fillet Brep with zero gap.
            var boundaryCurves1 = ExtractBoundaryCurves(solved, nurbs, isSide1: true, tol);
            var boundaryCurves2 = ExtractBoundaryCurves(solved, nurbs, isSide1: false, tol);
            try
            {
                contact1 = SelectLongestDuplicateOrNull(boundaryCurves1) ?? railOut.ContactCurve1.DuplicateCurve();
                contact2 = SelectLongestDuplicateOrNull(boundaryCurves2) ?? railOut.ContactCurve2.DuplicateCurve();
                trims1 = BuildExactParentTrimEntries(set1, boundaryCurves1, railOut.Side1TrimEntries, railOut.Stations, isSide1: true, tol);
                trims2 = BuildExactParentTrimEntries(set2, boundaryCurves2, railOut.Side2TrimEntries, railOut.Stations, isSide1: false, tol);
            }
            finally
            {
                foreach (var c in boundaryCurves1) c.Dispose();
                foreach (var c in boundaryCurves2) c.Dispose();
            }

            output = new RhinoFilletOutput
            {
                SolveResult = solved,
                Surface = nurbs,
                Breps = breps,
                SpineCurve = spineCurve,
                FullSpineCurve = fullSpineCurve,
                ContactCurve1 = contact1,
                ContactCurve2 = contact2,
                RailStations = stations,
                CrossSectionCombs = combs,
                CrossSectionCombPoints = primaryComb.FilletPoints,
                Side1CombExtension = primaryComb.Side1Extension,
                Side2CombExtension = primaryComb.Side2Extension,
                StartFlowAnchor = railOut.StartFlowAnchor,
                EndFlowAnchor = railOut.EndFlowAnchor,
                Side1ArrowOrigin = railOut.Side1ArrowOrigin,
                Side1ArrowDir = railOut.Side1ArrowDir,
                Side1ArrowLength = arrowLen,
                Side2ArrowOrigin = railOut.Side2ArrowOrigin,
                Side2ArrowDir = railOut.Side2ArrowDir,
                Side2ArrowLength = arrowLen,
                MainSizeHandleOrigin = mainOrigin,
                MainSizeHandleDir = mainDir,
                MainSizeHandleLength = mainHandleLen,
                MainSizeArcMidPoint = mainArcMid,
                RangeStartPoint = rangeStartPt,
                RangeStartInwardDir = rangeStartTan,
                RangeEndPoint = rangeEndPt,
                RangeEndInwardDir = rangeEndTan,
                SpineLength = spineLen,
                CombPositionPoint = combPosPt,
                CombPositionTangent = combPosTan,
                VariableStationAnchors = varAnchors,
                Side1TrimEntries = trims1,
                Side2TrimEntries = trims2,
                Side1IsAllSingleFaceBreps = set1.IsAllSingleFaceBreps,
                Side2IsAllSingleFaceBreps = set2.IsAllSingleFaceBreps,
                ContinuityLabel1Anchor = lbl1,
                ContinuityLabel2Anchor = lbl2,
                IsClosedLoop = railOut.IsClosedLoop
            };

            transferred = true;
            return true;
        }
        catch (Exception ex)
        {
            error = ex.Message;
            return false;
        }
        finally
        {
            set1?.Dispose();
            set2?.Dispose();
            railOut?.Dispose();

            if (!transferred)
            {
                nurbs?.Dispose();
                if (breps is not null) { foreach (var b in breps) b.Dispose(); }
                spineCurve?.Dispose();
                fullSpineCurve?.Dispose();
                contact1?.Dispose();
                contact2?.Dispose();
                if (trims1 is not null) { foreach (var t in trims1) t.Dispose(); }
                if (trims2 is not null) { foreach (var t in trims2) t.Dispose(); }
            }
        }
    }

    private static List<Brep> BuildOutputBreps(FilletSolveResult solved, NurbsSurface primaryNurbs)
    {
        var patches = solved.PatchSurfaces;
        if (patches is null || patches.Count <= 1)
        {
            var single = primaryNurbs.ToBrep() ?? throw new InvalidOperationException("Failed to convert fillet NurbsSurface to Brep.");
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
                var fallback = primaryNurbs.ToBrep() ?? throw new InvalidOperationException("Failed to build fillet patch Breps.");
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

    private static List<FilletCurvatureCombPoint> SampleParentCombExtension(
        ResolvedFilletFaceSet set,
        FilletRailStation[] stations,
        bool isSide1,
        double combU,
        int sampleCount)
    {
        var result = new List<FilletCurvatureCombPoint>(sampleCount);
        if (stations.Length == 0 || sampleCount < 2)
            return result;

        int idx = System.Math.Clamp((int)System.Math.Round(combU * (stations.Length - 1)), 0, stations.Length - 1);
        var st = stations[idx];
        var edgeSample = isSide1 ? st.Side1Sample : st.Side2Sample;

        Point3d startPt = RhinoEdgeSampler.ToPoint3d(edgeSample.Position);
        Vector3d outwardDir = -RhinoEdgeSampler.ToVector3d(edgeSample.CrossTangent);
        if (!outwardDir.Unitize())
            return result;

        double extLen = System.Math.Max(st.EffectiveRadius * 0.45, 0.25);

        if (!set.TryFindClosestFace(startPt, useExtended: false, out var rf, out _, out _, out _, out _) || rf is null)
            return result;

        for (int i = 0; i < sampleCount; i++)
        {
            double frac = (double)i / (sampleCount - 1);
            Point3d probe = startPt + outwardDir * (extLen * frac);
            if (!rf.UnderlyingSurface.ClosestPoint(probe, out double u, out double v))
                continue;

            if (!rf.TryEvaluate(u, v, useExtended: false,
                    out Point3d srfPt, out Vector3d su, out Vector3d sv,
                    out Vector3d suu, out Vector3d suv, out Vector3d svv, out Vector3d n))
                continue;

            Vector3d e2 = outwardDir - n * Vector3d.Multiply(outwardDir, n);
            if (!e2.Unitize()) continue;
            Vector3d e1 = Vector3d.CrossProduct(n, e2);
            if (!e1.Unitize()) continue;

            RhinoEdgeSampler.ComputeSecondFundamentalFormPublic(
                su, sv, suu, suv, svv, n, e1, e2,
                out _, out _, out double kappaCC);

            // Match fillet comb orientation: outward away from center of curvature (-sign(kappaCC) * n).
            Vector3d combDir = kappaCC >= 0.0 ? -n : n;
            result.Add(new FilletCurvatureCombPoint(
                RhinoEdgeSampler.ToVec3(srfPt),
                RhinoEdgeSampler.ToVec3(combDir),
                System.Math.Abs(kappaCC),
                IsParentExtension: true));
        }

        return result;
    }

    private static Curve? BuildFilletCenterlineCurve(FilletSolveResult solved, double tol)
    {
        var patches = solved.PatchSurfaces is { Count: > 0 } ps ? ps : new[] { solved.Surface };
        var segs = new List<Curve>(patches.Count);
        try
        {
            foreach (var patch in patches)
            {
                using var srf = RhinoSurfaceBuilder.ToNurbsSurface(patch);
                double vMid = srf.Domain(1).Mid;
                Curve? iso = srf.IsoCurve(0, vMid);
                if (iso is not null && iso.IsValid)
                    segs.Add(iso);
                else
                    iso?.Dispose();
            }

            if (segs.Count == 0)
                return null;
            if (segs.Count == 1)
                return segs[0].DuplicateCurve();

            Curve[]? joined = Curve.JoinCurves(segs, System.Math.Max(tol * 25.0, 0.05));
            if (joined is { Length: > 0 })
            {
                Curve? longest = SelectLongestDuplicateOrNull(joined);
                foreach (var c in joined)
                    c.Dispose();
                if (longest is not null)
                    return longest;
            }

            // Fallback: build a polyline through evenly sampled patch midpoints so every patch is covered.
            var pts = new List<Point3d>(patches.Count * 8 + 1);
            for (int k = 0; k < patches.Count; k++)
            {
                var patch = patches[k];
                double u0 = patch.UKnots[patch.UDegree];
                double u1 = patch.UKnots[patch.UCount];
                double vMid = 0.5 * (patch.VKnots[patch.VDegree] + patch.VKnots[patch.VCount]);
                int startSample = k == 0 ? 0 : 1;
                for (int s = startSample; s <= 8; s++)
                {
                    double u = u0 + (u1 - u0) * (s / 8.0);
                    BSplineBasis.EvaluateSurfaceRational(patch, u, vMid, out Vec3 pt, out _, out _, out _, out _, out _);
                    pts.Add(RhinoEdgeSampler.ToPoint3d(pt));
                }
            }
            return pts.Count >= 2 ? new PolylineCurve(pts) : null;
        }
        finally
        {
            foreach (var s in segs)
                s.Dispose();
        }
    }

    private static Point3d EvaluateFilletCenterlinePoint(
        FilletSolveResult solved,
        Curve? centerlineCurve,
        Point3d crossSectionHint,
        double uFrac)
    {
        double f = System.Math.Clamp(uFrac, 0.0, 1.0);
        if (centerlineCurve is not null && centerlineCurve.IsValid)
        {
            if (crossSectionHint.IsValid && centerlineCurve.ClosestPoint(crossSectionHint, out double tNear))
                return centerlineCurve.PointAt(tNear);

            if (centerlineCurve.NormalizedLengthParameter(f, out double tLen))
                return centerlineCurve.PointAt(tLen);

            return centerlineCurve.PointAt(centerlineCurve.Domain.ParameterAt(f));
        }

        // Single-surface fallback.
        var srf = solved.Surface;
        double uMin = srf.UKnots[srf.UDegree];
        double uMax = srf.UKnots[srf.UCount];
        double vMid = 0.5 * (srf.VKnots[srf.VDegree] + srf.VKnots[srf.VCount]);
        BSplineBasis.EvaluateSurfaceRational(srf, uMin + f * (uMax - uMin), vMid, out Vec3 midVec, out _, out _, out _, out _, out _);
        return RhinoEdgeSampler.ToPoint3d(midVec);
    }

    private static Vector3d ComputeOutwardCrossSectionDirection(
        Point3d spinePt,
        Point3d arcMidPt,
        Vector3d normalBisector,
        Vector3d spineTangent)
    {
        bool hasTan = spineTangent.IsValid && spineTangent.Unitize();

        Vector3d bis = normalBisector;
        if (hasTan && bis.IsValid)
            bis -= spineTangent * Vector3d.Multiply(bis, spineTangent);
        bool hasBis = bis.IsValid && bis.Unitize();

        Vector3d radial = (arcMidPt.IsValid && spinePt.IsValid) ? (arcMidPt - spinePt) : Vector3d.Zero;
        if (hasTan)
            radial -= spineTangent * Vector3d.Multiply(radial, spineTangent);

        // Prefer the true transverse radial direction from spine to arc midpoint when well-conditioned,
        // and fall back to the orthogonalized normal bisector on shallow corners where spinePt ~= arcMidPt.
        if (radial.Length > 1e-2 && radial.Unitize())
        {
            if (hasBis && Vector3d.Multiply(radial, bis) < 0.0)
                radial = -radial;
            return radial;
        }

        if (hasBis)
            return bis;

        return Vector3d.ZAxis;
    }

    private static List<VariableStationAnchor> BuildVariableStationAnchors(
        FilletSolveResult solved,
        Curve? centerlineCurve,
        Curve? spineCurve,
        FilletRailStation[] stations,
        FilletParameters p)
    {
        var list = new List<VariableStationAnchor>();
        if (!p.VariableFillets || p.VariableStations is null || p.VariableStations.Count == 0 || stations.Length == 0)
            return list;

        for (int i = 0; i < p.VariableStations.Count; i++)
        {
            var vs = p.VariableStations[i];
            double uFrac = System.Math.Clamp(vs.ParamU, 0.0, 1.0);

            // Continuously interpolate station samples so dragging ParamU glides smoothly without snapping to discrete stations.
            InterpolateRailEdgeSamples(stations, uFrac, uFrac, out var s1Interp, out var s2Interp);

            Point3d contact1Pt = RhinoEdgeSampler.ToPoint3d(s1Interp.Position);
            Point3d contact2Pt = RhinoEdgeSampler.ToPoint3d(s2Interp.Position);
            Point3d chordMid = 0.5 * (contact1Pt + contact2Pt);

            Point3d spinePt;
            Vector3d spineTan = Vector3d.Unset;
            if (spineCurve is not null && spineCurve.IsValid)
            {
                if (!spineCurve.NormalizedLengthParameter(uFrac, out double tSpine))
                    tSpine = spineCurve.Domain.ParameterAt(uFrac);
                spinePt = spineCurve.PointAt(tSpine);
                spineTan = spineCurve.TangentAt(tSpine);
            }
            else
            {
                int stIdx = System.Math.Clamp((int)System.Math.Round(uFrac * (stations.Length - 1)), 0, stations.Length - 1);
                spinePt = RhinoEdgeSampler.ToPoint3d(stations[stIdx].TheoreticalCorner);
                spineTan = RhinoEdgeSampler.ToVector3d(s1Interp.EdgeTangent + s2Interp.EdgeTangent);
            }

            Point3d arcMidPt = EvaluateFilletCenterlinePoint(solved, centerlineCurve, chordMid, uFrac);
            Vector3d dir = ComputeOutwardCrossSectionDirection(
                spinePt,
                arcMidPt,
                RhinoEdgeSampler.ToVector3d(s1Interp.SurfaceNormal + s2Interp.SurfaceNormal),
                spineTan);

            list.Add(new VariableStationAnchor(
                StationIndex: i,
                ParamU: uFrac,
                Size: vs.Size,
                SpinePoint: spinePt,
                ArcMidPoint: arcMidPt,
                SizeDirection: dir,
                Contact1Point: contact1Pt,
                Contact2Point: contact2Pt));
        }

        return list;
    }

    private static List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)> BuildPerPatchBoundaryInputs(
        FilletRailStation[] stations,
        IReadOnlyList<MultiPatchStation> mergedStations,
        Vec3? side1AdjStart,
        Vec3? side1AdjEnd,
        Vec3? side2AdjStart,
        Vec3? side2AdjEnd,
        IReadOnlyList<FilletSeamBreak>? seamBreaks = null)
    {
        int patchCount = mergedStations.Count - 1;
        var list = new List<(EdgeBoundaryInput, EdgeBoundaryInput)>(patchCount);
        int subSamples = System.Math.Clamp(System.Math.Max(49, stations.Length / System.Math.Max(patchCount, 1) + 17), 49, 97);

        static FilletSeamBreak? FindClosestSeamBreak(IReadOnlyList<FilletSeamBreak>? seams, MultiPatchStation st)
        {
            if (seams is null || seams.Count == 0)
                return null;
            FilletSeamBreak? best = null;
            double bestDist = 0.05;
            for (int i = 0; i < seams.Count; i++)
            {
                double d = System.Math.Abs(seams[i].U1 - st.U1) + System.Math.Abs(seams[i].U2 - st.U2);
                if (d < bestDist)
                {
                    bestDist = d;
                    best = seams[i];
                }
            }
            return best;
        }

        for (int k = 0; k < patchCount; k++)
        {
            double u1a = mergedStations[k].U1;
            double u1b = mergedStations[k + 1].U1;
            double u2a = mergedStations[k].U2;
            double u2b = mergedStations[k + 1].U2;
            double span1 = System.Math.Max(u1b - u1a, 1e-6);
            double span2 = System.Math.Max(u2b - u2a, 1e-6);

            var s1 = new EdgeSample[subSamples];
            var s2 = new EdgeSample[subSamples];
            for (int i = 0; i < subSamples; i++)
            {
                double localU = (double)i / (subSamples - 1);
                double g1 = System.Math.Clamp(u1a + localU * span1, 0.0, 1.0);
                double g2 = System.Math.Clamp(u2a + localU * span2, 0.0, 1.0);
                s1[i] = InterpolateSingleSideSample(stations, g1, localU, isSide1: true);
                s2[i] = InterpolateSingleSideSample(stations, g2, localU, isSide1: false);
            }

            FilletSeamBreak? startSeam = k > 0 ? FindClosestSeamBreak(seamBreaks, mergedStations[k]) : null;
            FilletSeamBreak? endSeam = k < patchCount - 1 ? FindClosestSeamBreak(seamBreaks, mergedStations[k + 1]) : null;

            list.Add((
                new EdgeBoundaryInput
                {
                    Samples = s1,
                    AdjacentStartTangent = k == 0 ? side1AdjStart : startSeam?.Side1SeamTangent,
                    AdjacentEndTangent = k == patchCount - 1 ? side1AdjEnd : endSeam?.Side1SeamTangent
                },
                new EdgeBoundaryInput
                {
                    Samples = s2,
                    AdjacentStartTangent = k == 0 ? side2AdjStart : startSeam?.Side2SeamTangent,
                    AdjacentEndTangent = k == patchCount - 1 ? side2AdjEnd : endSeam?.Side2SeamTangent
                }));
        }

        return list;
    }

    private static EdgeSample InterpolateSingleSideSample(
        FilletRailStation[] stations,
        double globalU,
        double localU,
        bool isSide1)
    {
        int n = stations.Length;
        if (globalU <= stations[0].NormalizedU)
            return (isSide1 ? stations[0].Side1Sample : stations[0].Side2Sample) with { NormalizedU = localU };
        if (globalU >= stations[n - 1].NormalizedU)
            return (isSide1 ? stations[n - 1].Side1Sample : stations[n - 1].Side2Sample) with { NormalizedU = localU };

        int hi = 1;
        while (hi < n - 1 && stations[hi].NormalizedU < globalU)
            hi++;
        int lo = hi - 1;
        double denom = System.Math.Max(stations[hi].NormalizedU - stations[lo].NormalizedU, 1e-9);
        double t = System.Math.Clamp((globalU - stations[lo].NormalizedU) / denom, 0.0, 1.0);

        return LerpSample(
            isSide1 ? stations[lo].Side1Sample : stations[lo].Side2Sample,
            isSide1 ? stations[hi].Side1Sample : stations[hi].Side2Sample,
            t, localU);
    }

    private static void InterpolateRailEdgeSamples(
        FilletRailStation[] stations,
        double globalU,
        double localU,
        out EdgeSample side1,
        out EdgeSample side2)
    {
        int n = stations.Length;
        if (globalU <= stations[0].NormalizedU)
        {
            side1 = stations[0].Side1Sample with { NormalizedU = localU };
            side2 = stations[0].Side2Sample with { NormalizedU = localU };
            return;
        }
        if (globalU >= stations[n - 1].NormalizedU)
        {
            side1 = stations[n - 1].Side1Sample with { NormalizedU = localU };
            side2 = stations[n - 1].Side2Sample with { NormalizedU = localU };
            return;
        }

        int hi = 1;
        while (hi < n - 1 && stations[hi].NormalizedU < globalU)
            hi++;
        int lo = hi - 1;
        double denom = System.Math.Max(stations[hi].NormalizedU - stations[lo].NormalizedU, 1e-9);
        double t = System.Math.Clamp((globalU - stations[lo].NormalizedU) / denom, 0.0, 1.0);

        side1 = LerpSample(stations[lo].Side1Sample, stations[hi].Side1Sample, t, localU);
        side2 = LerpSample(stations[lo].Side2Sample, stations[hi].Side2Sample, t, localU);
    }

    private static EdgeSample LerpSample(EdgeSample a, EdgeSample b, double t, double localU) =>
        new(
            NormalizedU: localU,
            Position: Vec3.Lerp(a.Position, b.Position, t),
            EdgeTangent: Vec3.Lerp(a.EdgeTangent, b.EdgeTangent, t).UnitizeOrDefault(a.EdgeTangent),
            CrossTangent: Vec3.Lerp(a.CrossTangent, b.CrossTangent, t).UnitizeOrDefault(a.CrossTangent),
            SurfaceNormal: Vec3.Lerp(a.SurfaceNormal, b.SurfaceNormal, t).UnitizeOrDefault(a.SurfaceNormal),
            KappaEE: a.KappaEE + (b.KappaEE - a.KappaEE) * t,
            KappaEC: a.KappaEC + (b.KappaEC - a.KappaEC) * t,
            KappaCC: a.KappaCC + (b.KappaCC - a.KappaCC) * t,
            HasSurface: a.HasSurface && b.HasSurface,
            CrossCurvatureRate: a.CrossCurvatureRate + (b.CrossCurvatureRate - a.CrossCurvatureRate) * t);

    private static List<FilletCrossSectionComb> BuildCrossSectionCombs(
        FilletSolveResult solved,
        ResolvedFilletFaceSet set1,
        ResolvedFilletFaceSet set2,
        FilletRailStation[] stations,
        double singleCombU,
        int combDensity,
        int combCount)
    {
        var list = new List<FilletCrossSectionComb>(combCount);
        var patches = solved.PatchSurfaces is { Count: > 0 } ps ? ps : new[] { solved.Surface };
        int extDensity = System.Math.Max(8, combDensity / 3);

        for (int i = 0; i < combCount; i++)
        {
            double u = combCount == 1
                ? singleCombU
                : (combCount == 2 ? (i == 0 ? 0.15 : 0.85) : 0.05 + 0.90 * i / (combCount - 1));

            double scaled = u * patches.Count;
            int patchIdx = System.Math.Clamp((int)System.Math.Floor(scaled), 0, patches.Count - 1);
            double localU = System.Math.Clamp(scaled - patchIdx, 0.0, 1.0);

            var filletComb = FilletSectionSolver.SampleCrossSectionComb(patches[patchIdx], localU, combDensity);
            var side1Ext = SampleParentCombExtension(set1, stations, isSide1: true, u, extDensity);
            var side2Ext = SampleParentCombExtension(set2, stations, isSide1: false, u, extDensity);
            list.Add(new FilletCrossSectionComb(u, filletComb, side1Ext, side2Ext));
        }

        return list;
    }

    private static List<Curve> ExtractBoundaryCurves(
        FilletSolveResult solved,
        NurbsSurface primaryNurbs,
        bool isSide1,
        double tol)
    {
        var result = new List<Curve>();
        var patches = solved.PatchSurfaces;
        if (patches is null || patches.Count <= 1)
        {
            double vParam = isSide1 ? primaryNurbs.Domain(1).T0 : primaryNurbs.Domain(1).T1;
            Curve? iso = primaryNurbs.IsoCurve(0, vParam);
            if (iso is not null && iso.IsValid)
                result.Add(iso);
            else
                iso?.Dispose();
            return result;
        }

        var segs = new List<Curve>(patches.Count);
        try
        {
            foreach (var patch in patches)
            {
                using var srf = RhinoSurfaceBuilder.ToNurbsSurface(patch);
                double vParam = isSide1 ? srf.Domain(1).T0 : srf.Domain(1).T1;
                Curve? iso = srf.IsoCurve(0, vParam);
                if (iso is not null && iso.IsValid)
                    segs.Add(iso);
                else
                    iso?.Dispose();
            }

            if (segs.Count == 0)
                return result;

            Curve[]? joined = Curve.JoinCurves(segs, System.Math.Max(tol * 10.0, 1e-2));
            if (joined is { Length: > 0 })
            {
                foreach (var c in joined)
                {
                    if (c is not null && c.IsValid)
                        result.Add(c);
                    else
                        c?.Dispose();
                }
            }
            return result;
        }
        finally
        {
            foreach (var s in segs)
                s.Dispose();
        }
    }

    private static Curve? SelectLongestDuplicateOrNull(IReadOnlyList<Curve> curves)
    {
        Curve? best = null;
        double bestLen = 0.0;
        foreach (var c in curves)
        {
            double len = c.GetLength();
            if (len > bestLen)
            {
                bestLen = len;
                best = c;
            }
        }
        return best?.DuplicateCurve();
    }

    private static List<FilletParentTrimEntry> BuildExactParentTrimEntries(
        ResolvedFilletFaceSet set,
        IReadOnlyList<Curve> finalBoundaryCurves,
        IReadOnlyList<FilletParentTrimEntry> railFallbacks,
        FilletRailStation[] stations,
        bool isSide1,
        double tol)
    {
        if (finalBoundaryCurves.Count == 0)
            return DuplicateTrimEntries(railFallbacks);

        var result = new List<FilletParentTrimEntry>(set.Faces.Count);
        double pullTol = System.Math.Max(tol, 1e-4);

        foreach (var rf in set.Faces)
        {
            FilletParentTrimEntry? fallback = null;
            foreach (var fb in railFallbacks)
            {
                if (fb.ObjectId == rf.Ref.ObjectId && fb.FaceIndex == rf.Ref.FaceIndex)
                {
                    fallback = fb;
                    break;
                }
            }

            var faceCurves = new List<Curve>();
            var allPulled = new List<Curve>();
            try
            {
                foreach (var bnd in finalBoundaryCurves)
                {
                    if (!bnd.IsValid)
                        continue;
                    Curve[]? pulled = Curve.PullToBrepFace(bnd, rf.Face, pullTol);
                    if (pulled is { Length: > 0 })
                    {
                        foreach (var pc in pulled)
                        {
                            if (pc is not null && pc.IsValid && pc.GetLength() > tol * 2.0)
                                allPulled.Add(pc);
                            else
                                pc?.Dispose();
                        }
                    }
                }

                if (allPulled.Count == 1)
                {
                    faceCurves.Add(allPulled[0].DuplicateCurve());
                }
                else if (allPulled.Count > 1)
                {
                    // Join touching segments (e.g. across a closed-loop seam), while keeping ALL
                    // genuinely disjoint cuts on the same face (e.g. a bridge fillet cut on both ends).
                    Curve[]? joined = Curve.JoinCurves(allPulled, System.Math.Max(tol * 10.0, 1e-2));
                    if (joined is { Length: > 0 })
                    {
                        foreach (var jc in joined)
                        {
                            if (jc is not null && jc.IsValid && jc.GetLength() > tol * 2.0)
                                faceCurves.Add(jc);
                            else
                                jc?.Dispose();
                        }
                    }
                }
            }
            finally
            {
                foreach (var p in allPulled)
                    p.Dispose();
            }

            if (faceCurves.Count == 0 && fallback?.ContactCurve is { IsValid: true } fbCrv && fbCrv.GetLength() > tol * 2.0)
                faceCurves.Add(fbCrv.DuplicateCurve());

            foreach (var pulledCurve in faceCurves)
            {
                // Compute reliable KeepInteriorPoint / DiscardSidePoint on rf.Face across the pulled cut.
                Point3d keepPt = fallback?.KeepInteriorPoint ?? Point3d.Unset;
                Point3d discardPt = fallback?.DiscardSidePoint ?? Point3d.Unset;

                Point3d midOnCurve = pulledCurve.PointAtNormalizedLength(0.5);
                if (midOnCurve.IsValid && stations.Length > 0)
                {
                    int bestIdx = 0;
                    double bestD = double.MaxValue;
                    for (int i = 0; i < stations.Length; i++)
                    {
                        Point3d sp = RhinoEdgeSampler.ToPoint3d(isSide1 ? stations[i].Side1Sample.Position : stations[i].Side2Sample.Position);
                        double d = sp.DistanceToSquared(midOnCurve);
                        if (d < bestD) { bestD = d; bestIdx = i; }
                    }

                    Vector3d crossTan = RhinoEdgeSampler.ToVector3d(isSide1 ? stations[bestIdx].Side1Sample.CrossTangent : stations[bestIdx].Side2Sample.CrossTangent);
                    if (crossTan.Unitize())
                    {
                        double baseStep = System.Math.Clamp(stations[bestIdx].EffectiveRadius * 0.35, 0.05, 5.0);
                        // Shrink probe step if needed so KeepInteriorPoint lands strictly interior on narrow faces.
                        double[] stepScales = { 1.0, 0.4, 0.15, 0.05 };
                        foreach (double sc in stepScales)
                        {
                            double step = System.Math.Max(baseStep * sc, tol * 5.0);
                            Point3d probeKeep = midOnCurve - crossTan * step;
                            if (rf.UnderlyingSurface.ClosestPoint(probeKeep, out double ku, out double kv))
                            {
                                Interval uDom = rf.Face.Domain(0);
                                Interval vDom = rf.Face.Domain(1);
                                ku = System.Math.Clamp(ku, uDom.T0, uDom.T1);
                                kv = System.Math.Clamp(kv, vDom.T0, vDom.T1);
                                var rel = rf.Face.IsPointOnFace(ku, kv);
                                if (rel == PointFaceRelation.Interior)
                                {
                                    keepPt = rf.UnderlyingSurface.PointAt(ku, kv);
                                    break;
                                }
                                if (rel == PointFaceRelation.Boundary && sc == stepScales[^1])
                                    keepPt = rf.UnderlyingSurface.PointAt(ku, kv);
                            }
                        }

                        foreach (double sc in stepScales)
                        {
                            double step = System.Math.Max(baseStep * sc, tol * 5.0);
                            Point3d probeDiscard = midOnCurve + crossTan * step;
                            if (rf.UnderlyingSurface.ClosestPoint(probeDiscard, out double du, out double dv))
                            {
                                Interval uDom = rf.Face.Domain(0);
                                Interval vDom = rf.Face.Domain(1);
                                du = System.Math.Clamp(du, uDom.T0, uDom.T1);
                                dv = System.Math.Clamp(dv, vDom.T0, vDom.T1);
                                var rel = rf.Face.IsPointOnFace(du, dv);
                                if (rel == PointFaceRelation.Interior || sc == stepScales[^1])
                                {
                                    discardPt = rf.UnderlyingSurface.PointAt(du, dv);
                                    if (rel == PointFaceRelation.Interior)
                                        break;
                                }
                            }
                        }
                    }
                }

                result.Add(new FilletParentTrimEntry
                {
                    ObjectId = rf.Ref.ObjectId,
                    FaceIndex = rf.Ref.FaceIndex,
                    IsSingleFaceBrep = rf.IsSingleFaceBrep,
                    ContactCurve = pulledCurve,
                    KeepInteriorPoint = keepPt,
                    DiscardSidePoint = discardPt
                });
            }
        }

        return result.Count > 0 ? result : DuplicateTrimEntries(railFallbacks);
    }

    private static List<FilletParentTrimEntry> DuplicateTrimEntries(IReadOnlyList<FilletParentTrimEntry> source)
    {
        var list = new List<FilletParentTrimEntry>(source.Count);
        foreach (var e in source)
            list.Add(e.Duplicate());
        return list;
    }
}
