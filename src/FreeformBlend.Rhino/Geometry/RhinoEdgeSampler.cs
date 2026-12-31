using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Per-parent-face trim instruction produced when Modify Parameter shifts a contact line inward
/// (for both single faces—untrimmed or iso-trimmed—and multi-segment chains).
/// </summary>
public sealed class ParentTrimEntry : IDisposable
{
    public Guid ObjectId { get; init; }
    public int SegmentIndex { get; init; }
    public int OriginalEdgeIndex { get; init; } = -1;
    public int FaceIndex { get; init; }
    public bool IsFullUntrimmedBoundary { get; init; }
    public bool IsCosTrim { get; init; }
    public Surface? UntrimmedReplacementSurface { get; init; }
    public Curve? SegmentContactCurve { get; init; }
    public Point3d KeepInteriorPoint { get; init; } = Point3d.Unset;

    public ParentTrimEntry Duplicate() => new()
    {
        ObjectId = ObjectId,
        SegmentIndex = SegmentIndex,
        OriginalEdgeIndex = OriginalEdgeIndex,
        FaceIndex = FaceIndex,
        IsFullUntrimmedBoundary = IsFullUntrimmedBoundary,
        IsCosTrim = IsCosTrim,
        UntrimmedReplacementSurface = UntrimmedReplacementSurface?.Duplicate() as Surface,
        SegmentContactCurve = SegmentContactCurve?.DuplicateCurve(),
        KeepInteriorPoint = KeepInteriorPoint
    };

    public void Dispose()
    {
        UntrimmedReplacementSurface?.Dispose();
        SegmentContactCurve?.Dispose();
    }
}

/// <summary>
/// Auxiliary curves/surfaces produced when sampling a parent boundary (for Modify Range,
/// Modify Parameter viewport handles, and Alias Trim Type: Curves-on-Surface / Automatic).
/// </summary>
public sealed class SampledBoundaryContext : IDisposable
{
    public required EdgeBoundaryInput BoundaryInput { get; init; }
    public Curve? FullContactCurve { get; init; }
    public Curve? ParamSlideCurve { get; init; }
    public Curve? ParamSlideCurveStart { get; init; }
    public Curve? ParamSlideCurveEnd { get; init; }
    public Curve? ShiftedContactCurve { get; init; }
    public Surface? TrimmedParentSurface { get; init; }
    public IReadOnlyList<ParentTrimEntry>? ParentTrims { get; init; }

    /// <summary>
    /// Normalized interior segment junction fractions in (0, 1) along the oriented active contact curve
    /// (populated for multi-segment boundary chains so Multiple Surfaces mode can split at parent seams).
    /// </summary>
    public IReadOnlyList<double>? SegmentBreakFractions { get; init; }

    /// <summary>
    /// True when FullContactCurve has already been oriented along blend U and covers [0, 1]
    /// (e.g., after Flow Control Extend), so downstream evaluators must not apply flipDirection or [r0, r1] again.
    /// </summary>
    public bool IsFullCurvePreOriented { get; init; }

    public void Dispose()
    {
        FullContactCurve?.Dispose();
        ParamSlideCurve?.Dispose();
        ParamSlideCurveStart?.Dispose();
        ParamSlideCurveEnd?.Dispose();
        ShiftedContactCurve?.Dispose();
        TrimmedParentSurface?.Dispose();
        if (ParentTrims is not null)
        {
            foreach (var entry in ParentTrims)
                entry.Dispose();
        }
    }
}

/// <summary>
/// Extracts exact differential geometry samples (G0/G1/G2/G3), untrimmed isoparametric CV strips
/// (including Row3 for Exact CV-to-CV G3), and Modify Parameter iso-shifted contact lines.
/// </summary>
public static class RhinoEdgeSampler
{
    public static EdgeBoundaryInput SampleFromDoc(
        RhinoDoc doc,
        Guid objectId,
        int edgeIndex,
        int faceIndex,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        int sampleCount = 33,
        double parameterOffset = 0.0,
        bool flipTangent = false,
        Guid supportObjectId = default,
        int supportFaceIndex = -1,
        Point3d? oppositeMidPoint = null)
    {
        using var ctx = SampleContextFromDoc(
            doc, objectId, edgeIndex, faceIndex, rangeStart, rangeEnd, flipDirection, sampleCount, parameterOffset,
            flipTangent: flipTangent,
            supportObjectId: supportObjectId,
            supportFaceIndex: supportFaceIndex,
            oppositeMidPoint: oppositeMidPoint);
        return ctx.BoundaryInput;
    }

    /// <summary>
    /// Resolves a Rhino GeometryBase to a Brep, converting lightweight Extrusion objects via ToBrep(false)
    /// when necessary. Callers MUST dispose the returned Brep if ownsBrep is true.
    /// </summary>
    internal static bool TryResolveBrep(GeometryBase? geometry, out Brep? brep, out bool ownsBrep)
    {
        if (geometry is Brep existing)
        {
            brep = existing;
            ownsBrep = false;
            return true;
        }

        if (geometry is Extrusion extrusion)
        {
            Brep? converted = extrusion.ToBrep(splitKinkyFaces: false);
            if (converted is not null)
            {
                brep = converted;
                ownsBrep = true;
                return true;
            }
        }

        brep = null;
        ownsBrep = false;
        return false;
    }

    internal static bool TryResolveSupportBrep(
        RhinoDoc doc,
        Guid objectId,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides,
        out Brep? brep,
        out bool ownsBrep)
    {
        if (parentBrepOverrides is not null &&
            objectId != Guid.Empty &&
            parentBrepOverrides.TryGetValue(objectId, out Brep? overrideBrep) &&
            overrideBrep is { IsValid: true, Faces.Count: > 0 })
        {
            brep = overrideBrep;
            ownsBrep = false;
            return true;
        }

        var obj = doc.Objects.FindId(objectId);
        if (obj is not null && TryResolveBrep(obj.Geometry, out brep, out ownsBrep))
            return true;

        brep = null;
        ownsBrep = false;
        return false;
    }

    public static SampledBoundaryContext SampleContextFromSegment(
        RhinoDoc doc,
        Persistence.BoundarySegmentRef seg,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        int sampleCount = 33,
        double parameterOffset = 0.0,
        Point3d? extendStartTarget = null,
        Point3d? extendEndTarget = null,
        bool applyRangeAfterExtend = false,
        bool flipTangent = false,
        Point3d? oppositeMidPoint = null,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        if (seg.IsShortPathCos || seg.HasCosWarp)
        {
            using Curve cosCurve = ShortPathCosResolver.TryBuildDraggableCosCurve(
                doc, seg, parentBrepOverrides, out Brep? supBrep, out bool ownsSupBrep, out int safeFaceIdx)
                ?? throw new InvalidOperationException("Failed to build Curve-on-Surface on parent face.");

            try
            {
                if (supBrep is null)
                    throw new InvalidOperationException("COS support surface was not resolved.");

                Guid supportId = seg.SupportObjectId != Guid.Empty ? seg.SupportObjectId : seg.ObjectId;
                return SampleCosCurveContext(
                    cosCurve, supBrep, safeFaceIdx, supportId,
                    rangeStart, rangeEnd, flipDirection, sampleCount, parameterOffset,
                    extendStartTarget, extendEndTarget, applyRangeAfterExtend, flipTangent, oppositeMidPoint,
                    suppressExactCurveStructure: true);
            }
            finally
            {
                if (ownsSupBrep)
                    supBrep?.Dispose();
            }
        }

        return SampleContextFromDoc(
            doc, seg.ObjectId, seg.EdgeIndex, seg.FaceIndex,
            rangeStart, rangeEnd, flipDirection, sampleCount, parameterOffset,
            extendStartTarget, extendEndTarget, applyRangeAfterExtend, flipTangent,
            seg.SupportObjectId, seg.SupportFaceIndex, oppositeMidPoint, parentBrepOverrides);
    }

    public static SampledBoundaryContext SampleContextFromDoc(
        RhinoDoc doc,
        Guid objectId,
        int edgeIndex,
        int faceIndex,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        int sampleCount = 33,
        double parameterOffset = 0.0,
        Point3d? extendStartTarget = null,
        Point3d? extendEndTarget = null,
        bool applyRangeAfterExtend = false,
        bool flipTangent = false,
        Guid supportObjectId = default,
        int supportFaceIndex = -1,
        Point3d? oppositeMidPoint = null,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        var obj = doc.Objects.FindId(objectId)
            ?? throw new InvalidOperationException($"Referenced object {objectId} was not found in document.");

        // Curve-on-Surface (COS): standalone 3D curve anchored to a supporting BrepFace.
        if (edgeIndex < 0 && obj.Geometry is Curve cosCurve && supportObjectId != Guid.Empty && supportFaceIndex >= 0)
        {
            if (TryResolveSupportBrep(doc, supportObjectId, parentBrepOverrides, out Brep? supBrep, out bool ownsSupBrep) &&
                supBrep is not null &&
                supBrep.Faces.Count > 0)
            {
                try
                {
                    int safeFaceIdx = System.Math.Clamp(supportFaceIndex, 0, supBrep.Faces.Count - 1);
                    return SampleCosCurveContext(
                        cosCurve, supBrep, safeFaceIdx, supportObjectId,
                        rangeStart, rangeEnd, flipDirection, sampleCount, parameterOffset,
                        extendStartTarget, extendEndTarget, applyRangeAfterExtend, flipTangent, oppositeMidPoint);
                }
                finally
                {
                    if (ownsSupBrep)
                        supBrep.Dispose();
                }
            }
        }

        return SampleContextFromGeometry(
            obj.Geometry, edgeIndex, faceIndex, rangeStart, rangeEnd, flipDirection, sampleCount,
            parameterOffset, extendStartTarget, extendEndTarget, applyRangeAfterExtend, flipTangent, objectId);
    }

    public static SampledBoundaryContext SampleContextFromGeometry(
        GeometryBase geometry,
        int edgeIndex,
        int faceIndex,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        int sampleCount = 33,
        double parameterOffset = 0.0,
        Point3d? extendStartTarget = null,
        Point3d? extendEndTarget = null,
        bool applyRangeAfterExtend = false,
        bool flipTangent = false,
        Guid sourceObjectId = default)
    {
        if (edgeIndex >= 0 && TryResolveBrep(geometry, out Brep? brep, out bool ownsBrep) && brep is not null)
        {
            try
            {
                if (edgeIndex < brep.Edges.Count)
                {
                    return SampleBrepEdgeContext(
                        brep, edgeIndex, faceIndex, rangeStart, rangeEnd, flipDirection, sampleCount,
                        parameterOffset, extendStartTarget, extendEndTarget, applyRangeAfterExtend, flipTangent, sourceObjectId);
                }
            }
            finally
            {
                if (ownsBrep)
                    brep.Dispose();
            }
        }

        if (geometry is Curve curve)
        {
            bool extended = extendStartTarget.HasValue || extendEndTarget.HasValue;
            Curve workCurve = BuildExtendedOrientedCurve(curve, flipDirection, extendStartTarget, extendEndTarget);
            try
            {
                double effStart = extended && !applyRangeAfterExtend ? 0.0 : rangeStart;
                double effEnd = extended && !applyRangeAfterExtend ? 1.0 : rangeEnd;
                bool effFlip = extended ? false : flipDirection;

                return new SampledBoundaryContext
                {
                    BoundaryInput = SampleFreeCurve(workCurve, effStart, effEnd, effFlip, sampleCount),
                    FullContactCurve = workCurve,
                    IsFullCurvePreOriented = extended
                };
            }
            catch
            {
                workCurve.Dispose();
                throw;
            }
        }

        throw new InvalidOperationException("Referenced geometry is neither a valid Brep/Extrusion edge nor a Curve.");
    }

    /// <summary>
    /// Samples a standalone 3D Curve-on-Surface (COS) evaluated against its supporting BrepFace,
    /// unlocking full G0/G1/G2/G3 continuity, iso-COS Modify Parameter sliding, Flip Tangent, and Auto Trim.
    /// </summary>
    internal static SampledBoundaryContext SampleCosCurveContext(
        Curve cosCurve,
        Brep supportBrep,
        int supportFaceIndex,
        Guid supportObjectId,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        int sampleCount,
        double parameterOffset,
        Point3d? extendStartTarget,
        Point3d? extendEndTarget,
        bool applyRangeAfterExtend,
        bool flipTangent,
        Point3d? oppositeMidPoint,
        bool suppressExactCurveStructure = false)
    {
        var face = supportBrep.Faces[supportFaceIndex];
        double r0 = System.Math.Clamp(rangeStart, 0.0, 1.0 - 1e-5);
        double r1 = System.Math.Clamp(rangeEnd, r0 + 1e-5, 1.0);
        double paramShift = System.Math.Clamp(parameterOffset, 0.0, 0.90);
        bool hasExtension = extendStartTarget.HasValue || extendEndTarget.HasValue;

        Curve? paramSlideCurve = null;
        Curve? paramSlideCurveStart = null;
        Curve? paramSlideCurveEnd = null;
        Curve? shiftedContactCurve = null;
        ParentTrimEntry? parentTrimEntry = null;
        Curve? activeCurve = null;
        NurbsCurve? naturalSampleCurve = null;

        bool hasIsoCos = false;
        bool isoAlongIsU = false;
        bool isoCrossAtStart = true;

        try
        {
            // Check whether this COS curve lies along a constant U or V isoparm of the support surface
            // (e.g. ExtractIsocurve / iso-projection) so Modify Parameter can slide it seamlessly.
            using (var baseNurbs = face.UnderlyingSurface().ToNurbsSurface())
            {
                if (baseNurbs is not null && TryAnalyzeCosIso(
                        cosCurve, face, baseNurbs, flipDirection, r0, r1, paramShift, oppositeMidPoint,
                        out isoAlongIsU, out isoCrossAtStart,
                        out paramSlideCurve, out paramSlideCurveStart, out paramSlideCurveEnd,
                        out shiftedContactCurve))
                {
                    hasIsoCos = true;
                }
            }

            activeCurve = shiftedContactCurve?.DuplicateCurve()
                ?? cosCurve.DuplicateCurve()
                ?? throw new InvalidOperationException("Failed to duplicate COS curve.");

            bool activeCurveAlreadyOriented = false;
            if (hasExtension)
            {
                Curve extCurve = BuildExtendedOrientedCurve(activeCurve, flipDirection, extendStartTarget, extendEndTarget);
                activeCurve.Dispose();
                activeCurve = extCurve;
                activeCurveAlreadyOriented = true;
                if (!applyRangeAfterExtend)
                {
                    r0 = 0.0;
                    r1 = 1.0;
                }
            }

            bool effectiveFlip = activeCurveAlreadyOriented ? false : flipDirection;
            ExactBoundaryCurve? exactCurve = suppressExactCurveStructure
                ? null
                : TryExtractExactBoundaryCurve(activeCurve, r0, r1, effectiveFlip, out naturalSampleCurve);

            Surface evalSurface = face.UnderlyingSurface();
            double totalLength = System.Math.Max(activeCurve.GetLength(), 1e-6);
            double probeEps = System.Math.Clamp(totalLength * 1e-3, 1e-4, 0.05);

            var rawPts = new Point3d[sampleCount];
            var rawE1 = new Vector3d[sampleCount];
            var rawNorm = new Vector3d[sampleCount];
            var rawCrossCand = new Vector3d[sampleCount];
            var rawSu = new Vector3d[sampleCount];
            var rawSv = new Vector3d[sampleCount];
            var rawSuu = new Vector3d[sampleCount];
            var rawSuv = new Vector3d[sampleCount];
            var rawSvv = new Vector3d[sampleCount];

            for (int i = 0; i < sampleCount; i++)
            {
                double uNorm = (double)i / (sampleCount - 1);
                Point3d pt;
                Vector3d edgeTan;

                if (naturalSampleCurve is not null)
                {
                    double tNat = naturalSampleCurve.Domain.ParameterAt(uNorm);
                    pt = naturalSampleCurve.PointAt(tNat);
                    edgeTan = naturalSampleCurve.TangentAt(tNat);
                    edgeTan.Unitize();
                }
                else
                {
                    double edgeFrac = effectiveFlip
                        ? r1 - uNorm * (r1 - r0)
                        : r0 + uNorm * (r1 - r0);
                    if (!activeCurve.NormalizedLengthParameter(edgeFrac, out double tEdge))
                        tEdge = activeCurve.Domain.ParameterAt(edgeFrac);
                    pt = activeCurve.PointAt(tEdge);
                    edgeTan = activeCurve.TangentAt(tEdge);
                    if (effectiveFlip) edgeTan.Reverse();
                    edgeTan.Unitize();
                }

                if (!evalSurface.ClosestPoint(pt, out double uSrf, out double vSrf))
                    throw new InvalidOperationException("Failed to project COS point onto support surface.");

                if (!evalSurface.Evaluate(uSrf, vSrf, 2, out Point3d srfPt, out Vector3d[] ders) || ders.Length < 5)
                    throw new InvalidOperationException("Failed to evaluate 2nd order derivatives on COS support surface.");

                // Snap sampled position tightly onto the support surface so G0/G1/G2 match the surface cleanly.
                pt = srfPt;
                Vector3d su = ders[0];
                Vector3d sv = ders[1];

                Vector3d rawNormal = Vector3d.CrossProduct(su, sv);
                if (!rawNormal.Unitize())
                {
                    rawNormal = evalSurface.NormalAt(uSrf, vSrf);
                    rawNormal.Unitize();
                }

                Vector3d faceNormal = face.OrientationIsReversed ? -rawNormal : rawNormal;
                Vector3d e1 = edgeTan - faceNormal * Vector3d.Multiply(edgeTan, faceNormal);
                if (!e1.Unitize())
                    e1 = edgeTan;

                Vector3d crossCand = Vector3d.CrossProduct(faceNormal, e1);
                crossCand.Unitize();

                rawPts[i] = pt;
                rawE1[i] = e1;
                rawNorm[i] = faceNormal;
                rawCrossCand[i] = crossCand;
                rawSu[i] = su;
                rawSv[i] = sv;
                rawSuu[i] = ders[2];
                rawSuv[i] = ders[3];
                rawSvv[i] = ders[4];
            }

            // Resolve ONE consistent outward sign across the entire COS curve:
            // - If iso-COS: align with the resolved isoCrossAtStart (departing away from the kept parent half).
            // - If COS lies on a face boundary (one side Interior, one side Exterior): point strictly outward.
            // - If true interior COS (both sides Interior): point toward oppositeMidPoint so default departure heads toward the opposite side.
            double edgeOutwardSign = 1.0;
            bool? consistentAlongIsU = hasIsoCos ? isoAlongIsU : null;
            int midIdx = sampleCount / 2;

            if (hasIsoCos)
            {
                Vector3d crossDeriv = isoAlongIsU ? rawSv[midIdx] : rawSu[midIdx];
                Vector3d outwardHint = isoCrossAtStart ? -crossDeriv : crossDeriv;
                edgeOutwardSign = Vector3d.Multiply(rawCrossCand[midIdx], outwardHint) >= 0.0 ? 1.0 : -1.0;
            }
            else
            {
                int iLo = System.Math.Max(1, sampleCount / 6);
                int iHi = System.Math.Min(sampleCount - 2, sampleCount - 1 - sampleCount / 6);
                if (iLo > iHi) { iLo = 0; iHi = sampleCount - 1; }

                int boundaryVotesPos = 0, boundaryVotesNeg = 0;
                for (int i = iLo; i <= iHi; i++)
                {
                    bool plusInside = IsOffsetInsideFace(face, rawPts[i] + rawCrossCand[i] * probeEps);
                    bool minusInside = IsOffsetInsideFace(face, rawPts[i] - rawCrossCand[i] * probeEps);
                    if (plusInside != minusInside)
                    {
                        if (!plusInside) boundaryVotesPos++;
                        else boundaryVotesNeg++;
                    }
                }

                if (boundaryVotesPos != boundaryVotesNeg)
                {
                    edgeOutwardSign = boundaryVotesPos > boundaryVotesNeg ? 1.0 : -1.0;
                }
                else if (oppositeMidPoint.HasValue)
                {
                    double dotSum = 0.0;
                    for (int i = iLo; i <= iHi; i++)
                        dotSum += Vector3d.Multiply(rawCrossCand[i], oppositeMidPoint.Value - rawPts[i]);
                    edgeOutwardSign = dotSum >= 0.0 ? 1.0 : -1.0;
                }

                double sumDotU = 0.0, sumDotV = 0.0;
                for (int i = iLo; i <= iHi; i++)
                {
                    Vector3d e2i = rawCrossCand[i] * edgeOutwardSign;
                    Vector3d uProj = rawSu[i] - rawNorm[i] * Vector3d.Multiply(rawSu[i], rawNorm[i]);
                    Vector3d vProj = rawSv[i] - rawNorm[i] * Vector3d.Multiply(rawSv[i], rawNorm[i]);
                    if (uProj.Unitize()) sumDotU += System.Math.Abs(Vector3d.Multiply(uProj, e2i));
                    if (vProj.Unitize()) sumDotV += System.Math.Abs(Vector3d.Multiply(vProj, e2i));
                }
                consistentAlongIsU = sumDotV >= sumDotU;
            }

            if (flipTangent)
                edgeOutwardSign = -edgeOutwardSign;

            var samples = new EdgeSample[sampleCount];
            for (int i = 0; i < sampleCount; i++)
            {
                double uNorm = (double)i / (sampleCount - 1);
                Vector3d e2 = rawCrossCand[i] * edgeOutwardSign;
                Vector3d isoCross = ComputeOutwardIsoDirection(rawSu[i], rawSv[i], rawNorm[i], e2, consistentAlongIsU);

                ComputeSecondFundamentalForm(
                    rawSu[i], rawSv[i], rawSuu[i], rawSuv[i], rawSvv[i],
                    rawNorm[i], rawE1[i], e2,
                    out double kappaEE, out double kappaEC, out double kappaCC);

                double dKappaDs = EstimateCrossCurvatureRate(evalSurface, face.OrientationIsReversed, rawPts[i], e2, kappaCC, probeEps);

                samples[i] = new EdgeSample(
                    NormalizedU: uNorm,
                    Position: ToVec3(rawPts[i]),
                    EdgeTangent: ToVec3(rawE1[i]),
                    CrossTangent: ToVec3(e2),
                    SurfaceNormal: ToVec3(rawNorm[i]),
                    KappaEE: kappaEE,
                    KappaEC: kappaEC,
                    KappaCC: kappaCC,
                    HasSurface: true,
                    CrossCurvatureRate: dKappaDs,
                    IsoCrossDirection: ToVec3(isoCross));
            }

            // Prepare COS Auto Trim entry: keep the parent half behind the blend (opposite to final departure cross-tangent).
            Vector3d finalMidE2 = rawCrossCand[midIdx] * edgeOutwardSign;
            double keepStep = System.Math.Max(probeEps * 4.0, totalLength * 0.02);
            Point3d keepProbe = rawPts[midIdx] - finalMidE2 * keepStep;
            Point3d keepInteriorPt = evalSurface.ClosestPoint(keepProbe, out double ku, out double kv)
                ? evalSurface.PointAt(ku, kv)
                : keepProbe;

            parentTrimEntry = new ParentTrimEntry
            {
                ObjectId = supportObjectId,
                SegmentIndex = 0,
                OriginalEdgeIndex = -1,
                FaceIndex = face.FaceIndex,
                IsFullUntrimmedBoundary = false,
                IsCosTrim = true,
                UntrimmedReplacementSurface = null,
                SegmentContactCurve = activeCurve.DuplicateCurve(),
                KeepInteriorPoint = keepInteriorPt
            };

            // Gently filter G1/C0 seam spikes on interior COS curves while keeping Positions and endpoints exact.
            samples = SmoothNonIsoEdgeSamples(samples, iterations: 2);

            return new SampledBoundaryContext
            {
                BoundaryInput = new EdgeBoundaryInput
                {
                    Samples = samples,
                    UntrimmedStrip = null,
                    ExactCurve = exactCurve,
                    AdjacentStartTangent = FindCosEndpointAdjacentBoundaryTangent(face, samples[0], totalLength),
                    AdjacentEndTangent = FindCosEndpointAdjacentBoundaryTangent(face, samples[^1], totalLength)
                },
                FullContactCurve = activeCurve,
                ParamSlideCurve = paramSlideCurve,
                ParamSlideCurveStart = paramSlideCurveStart,
                ParamSlideCurveEnd = paramSlideCurveEnd,
                ShiftedContactCurve = shiftedContactCurve,
                TrimmedParentSurface = null,
                ParentTrims = new[] { parentTrimEntry },
                IsFullCurvePreOriented = activeCurveAlreadyOriented
            };
        }
        catch
        {
            activeCurve?.Dispose();
            paramSlideCurve?.Dispose();
            paramSlideCurveStart?.Dispose();
            paramSlideCurveEnd?.Dispose();
            shiftedContactCurve?.Dispose();
            parentTrimEntry?.Dispose();
            throw;
        }
        finally
        {
            naturalSampleCurve?.Dispose();
        }
    }

    private static bool IsOffsetInsideFace(BrepFace face, Point3d testPt)
    {
        if (!face.ClosestPoint(testPt, out double u, out double v))
            return false;
        return face.IsPointOnFace(u, v) == PointFaceRelation.Interior;
    }

    private static bool TryAnalyzeCosIso(
        Curve cosCurve,
        BrepFace face,
        NurbsSurface baseNurbs,
        bool flipDirection,
        double rangeStart,
        double rangeEnd,
        double parameterOffset,
        Point3d? oppositeMidPoint,
        out bool alongIsU,
        out bool crossAtStart,
        out Curve? paramSlideCurve,
        out Curve? paramSlideCurveStart,
        out Curve? paramSlideCurveEnd,
        out Curve? shiftedContactCurve)
    {
        alongIsU = false;
        crossAtStart = true;
        paramSlideCurve = null;
        paramSlideCurveStart = null;
        paramSlideCurveEnd = null;
        shiftedContactCurve = null;

        Interval uDomain = baseNurbs.Domain(0);
        Interval vDomain = baseNurbs.Domain(1);
        if (uDomain.Length <= 1e-12 || vDomain.Length <= 1e-12)
            return false;

        const int probes = 9;
        double uMin = double.MaxValue, uMax = double.MinValue;
        double vMin = double.MaxValue, vMax = double.MinValue;
        double uSum = 0.0, vSum = 0.0;
        for (int k = 0; k < probes; k++)
        {
            double frac = (double)k / (probes - 1);
            if (!cosCurve.NormalizedLengthParameter(frac, out double t))
                t = cosCurve.Domain.ParameterAt(frac);
            Point3d pt = cosCurve.PointAt(t);
            if (!baseNurbs.ClosestPoint(pt, out double u, out double v))
                return false;
            if (u < uMin) uMin = u;
            if (u > uMax) uMax = u;
            if (v < vMin) vMin = v;
            if (v > vMax) vMax = v;
            uSum += u;
            vSum += v;
        }

        double du = uMax - uMin;
        double dv = vMax - vMin;
        bool constV = dv <= vDomain.Length * 1e-4 && du > uDomain.Length * 1e-4;
        bool constU = du <= uDomain.Length * 1e-4 && dv > vDomain.Length * 1e-4;
        if (constV == constU)
            return false;

        alongIsU = constV;
        int alongDir = alongIsU ? 0 : 1;
        int crossDir = alongIsU ? 1 : 0;
        Interval alongDomain = baseNurbs.Domain(alongDir);
        Interval crossDomain = baseNurbs.Domain(crossDir);

        double baseCrossParam = alongIsU ? (vSum / probes) : (uSum / probes);
        double edgeAlongMin = System.Math.Clamp(alongIsU ? uMin : vMin, alongDomain.T0, alongDomain.T1);
        double edgeAlongMax = System.Math.Clamp(alongIsU ? uMax : vMax, alongDomain.T0, alongDomain.T1);
        if (edgeAlongMax - edgeAlongMin <= alongDomain.Length * 1e-5)
            return false;

        Point3d desiredStart = flipDirection ? cosCurve.PointAtEnd : cosCurve.PointAtStart;
        Point3d desiredEnd = flipDirection ? cosCurve.PointAtStart : cosCurve.PointAtEnd;
        Point3d isoPtMin = baseNurbs.PointAt(alongIsU ? edgeAlongMin : baseCrossParam, alongIsU ? baseCrossParam : edgeAlongMin);
        Point3d isoPtMax = baseNurbs.PointAt(alongIsU ? edgeAlongMax : baseCrossParam, alongIsU ? baseCrossParam : edgeAlongMax);
        double tol = System.Math.Max(1e-2, cosCurve.GetLength() * 1e-3);

        bool increasingAlong;
        if (desiredStart.DistanceTo(isoPtMin) <= tol && desiredEnd.DistanceTo(isoPtMax) <= tol)
            increasingAlong = true;
        else if (desiredStart.DistanceTo(isoPtMax) <= tol && desiredEnd.DistanceTo(isoPtMin) <= tol)
            increasingAlong = false;
        else
            return false;

        // Determine which side of baseCrossParam is the kept parent half (crossAtStart == true => +cross is kept).
        double midAlong = 0.5 * (edgeAlongMin + edgeAlongMax);
        double crossEndTol = crossDomain.Length * 1e-5;
        bool atCrossMin = System.Math.Abs(baseCrossParam - crossDomain.T0) <= crossEndTol;
        bool atCrossMax = System.Math.Abs(baseCrossParam - crossDomain.T1) <= crossEndTol;
        if (atCrossMin)
        {
            crossAtStart = true;
        }
        else if (atCrossMax)
        {
            crossAtStart = false;
        }
        else
        {
            double eps = crossDomain.Length * 1e-3;
            double cPlus = System.Math.Min(crossDomain.T1, baseCrossParam + eps);
            double cMinus = System.Math.Max(crossDomain.T0, baseCrossParam - eps);
            bool plusInside = face.IsPointOnFace(alongIsU ? midAlong : cPlus, alongIsU ? cPlus : midAlong) == PointFaceRelation.Interior;
            bool minusInside = face.IsPointOnFace(alongIsU ? midAlong : cMinus, alongIsU ? cMinus : midAlong) == PointFaceRelation.Interior;

            if (plusInside != minusInside)
            {
                crossAtStart = plusInside;
            }
            else if (oppositeMidPoint.HasValue &&
                     baseNurbs.Evaluate(alongIsU ? midAlong : baseCrossParam, alongIsU ? baseCrossParam : midAlong, 1, out Point3d midPt, out Vector3d[] d1) &&
                     d1.Length >= 2)
            {
                Vector3d crossDeriv = alongIsU ? d1[1] : d1[0];
                // Blend departs toward oppositeMidPoint, so kept parent surface lies in the opposite direction.
                crossAtStart = Vector3d.Multiply(crossDeriv, oppositeMidPoint.Value - midPt) < 0.0;
            }
            else
            {
                crossAtStart = true;
            }
        }

        double crossLimit = crossAtStart ? crossDomain.T1 : crossDomain.T0;
        if (!face.IsSurface)
        {
            double bestSpan = System.Math.Abs(crossLimit - baseCrossParam);
            double[] probeFracs = { 0.15, 0.50, 0.85 };
            foreach (double pf in probeFracs)
            {
                double aProbe = edgeAlongMin + pf * (edgeAlongMax - edgeAlongMin);
                double lim = ComputeTrimmedCrossLimit(face, alongIsU, aProbe, baseCrossParam, crossDomain, crossAtStart);
                double span = System.Math.Abs(lim - baseCrossParam);
                if (span > crossDomain.Length * 1e-4 && span < bestSpan)
                {
                    bestSpan = span;
                    crossLimit = lim;
                }
            }
        }

        if (System.Math.Abs(crossLimit - baseCrossParam) <= crossDomain.Length * 1e-5)
            return false;

        double contactCrossParam = baseCrossParam + parameterOffset * (crossLimit - baseCrossParam);
        double activeAlongMin = edgeAlongMin;
        double activeAlongMax = edgeAlongMax;

        if (parameterOffset > 1e-5)
        {
            if (!face.IsSurface && TryComputeTrimmedAlongExtent(face, alongIsU, contactCrossParam, alongDomain, edgeAlongMin, edgeAlongMax, out double tMin, out double tMax))
            {
                activeAlongMin = tMin;
                activeAlongMax = tMax;
            }

            Curve? rawIso = baseNurbs.IsoCurve(alongDir, contactCrossParam);
            if (rawIso is not null)
            {
                Interval isoDom = rawIso.Domain;
                double trimTol = isoDom.Length * 1e-5;
                Curve isoCrv = rawIso;
                if (activeAlongMin > isoDom.T0 + trimTol || activeAlongMax < isoDom.T1 - trimTol)
                {
                    Curve? trimmed = rawIso.Trim(activeAlongMin, activeAlongMax);
                    if (trimmed is not null)
                    {
                        rawIso.Dispose();
                        isoCrv = trimmed;
                    }
                }
                if (increasingAlong == flipDirection)
                    isoCrv.Reverse();
                shiftedContactCurve = isoCrv;
            }
        }

        double subAlongMin = activeAlongMin;
        double subAlongMax = activeAlongMax;
        if (rangeStart > 1e-6 || rangeEnd < 1.0 - 1e-6)
        {
            Curve refCrv = shiftedContactCurve ?? cosCurve;
            double fracS = flipDirection ? rangeEnd : rangeStart;
            double fracE = flipDirection ? rangeStart : rangeEnd;
            if (!refCrv.NormalizedLengthParameter(fracS, out double tS)) tS = refCrv.Domain.ParameterAt(fracS);
            if (!refCrv.NormalizedLengthParameter(fracE, out double tE)) tE = refCrv.Domain.ParameterAt(fracE);
            using Curve? isoRef = baseNurbs.IsoCurve(alongDir, contactCrossParam);
            if (isoRef is not null && isoRef.ClosestPoint(refCrv.PointAt(tS), out double pS) && isoRef.ClosestPoint(refCrv.PointAt(tE), out double pE))
            {
                pS = System.Math.Clamp(pS, activeAlongMin, activeAlongMax);
                pE = System.Math.Clamp(pE, activeAlongMin, activeAlongMax);
                double lo = System.Math.Min(pS, pE);
                double hi = System.Math.Max(pS, pE);
                if (hi - lo > alongDomain.Length * 1e-6)
                {
                    subAlongMin = lo;
                    subAlongMax = hi;
                }
            }
        }

        double u0Along = increasingAlong ? subAlongMin : subAlongMax;
        double u1Along = increasingAlong ? subAlongMax : subAlongMin;
        paramSlideCurve = ExtractTrimmedSlideCurve(baseNurbs, crossDir, 0.5 * (subAlongMin + subAlongMax), baseCrossParam, crossLimit);
        paramSlideCurveStart = ExtractTrimmedSlideCurve(baseNurbs, crossDir, u0Along, baseCrossParam, crossLimit);
        paramSlideCurveEnd = ExtractTrimmedSlideCurve(baseNurbs, crossDir, u1Along, baseCrossParam, crossLimit);
        return paramSlideCurve is not null;
    }

    private static SampledBoundaryContext SampleBrepEdgeContext(
        Brep brep,
        int edgeIndex,
        int preferredFaceIndex,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        int sampleCount,
        double parameterOffset,
        Point3d? extendStartTarget,
        Point3d? extendEndTarget,
        bool applyRangeAfterExtend,
        bool flipTangent,
        Guid sourceObjectId)
    {
        var edge = brep.Edges[edgeIndex];
        BrepTrim? trim = ResolveTrim(brep, edge, preferredFaceIndex);
        if (trim?.Face is null)
        {
            bool ext = extendStartTarget.HasValue || extendEndTarget.HasValue;
            Curve workCurve = BuildExtendedOrientedCurve(edge, flipDirection, extendStartTarget, extendEndTarget);
            try
            {
                double effStart = ext && !applyRangeAfterExtend ? 0.0 : rangeStart;
                double effEnd = ext && !applyRangeAfterExtend ? 1.0 : rangeEnd;
                bool effFlip = ext ? false : flipDirection;

                return new SampledBoundaryContext
                {
                    BoundaryInput = SampleFreeCurve(workCurve, effStart, effEnd, effFlip, sampleCount),
                    FullContactCurve = workCurve,
                    IsFullCurvePreOriented = ext
                };
            }
            catch
            {
                workCurve.Dispose();
                throw;
            }
        }

        var face = trim.Face;
        double r0 = System.Math.Clamp(rangeStart, 0.0, 1.0 - 1e-5);
        double r1 = System.Math.Clamp(rangeEnd, r0 + 1e-5, 1.0);
        double paramShift = System.Math.Clamp(parameterOffset, 0.0, 0.90);
        bool hasExtension = extendStartTarget.HasValue || extendEndTarget.HasValue;

        // Extract isoparametric surface info (supports untrimmed full edges, trimmed iso sub-edges,
        // and Modify Range sub-intervals via exact Boehm/De Casteljau surface splitting for non-rational parents).
        UntrimmedIsoStrip? isoStrip = null;
        IsoSamplingInfo? isoInfo = null;
        Curve? paramSlideCurve = null;
        Curve? paramSlideCurveStart = null;
        Curve? paramSlideCurveEnd = null;
        Curve? shiftedContactCurve = null;
        Surface? trimmedParentSurface = null;
        ParentTrimEntry? parentTrimEntry = null;
        Curve? activeCurve = null;
        Surface? extendedSurface = null;
        NurbsCurve? naturalSampleCurve = null;

        try
        {
            bool hasIso = TryAnalyzeIsoBoundary(
                face, trim, edge, sourceObjectId, flipDirection, r0, r1, !hasExtension, paramShift,
                out isoStrip, out isoInfo,
                out paramSlideCurve, out paramSlideCurveStart, out paramSlideCurveEnd,
                out shiftedContactCurve, out trimmedParentSurface, out parentTrimEntry);

            // Choose active contact curve (shifted iso-curve when Modify Parameter > 0, else the BrepEdge).
            activeCurve = shiftedContactCurve?.DuplicateCurve()
                ?? edge.DuplicateCurve()
                ?? throw new InvalidOperationException("Failed to duplicate contact edge curve.");

            // Optional Alias Flow Control "Extend": smoothly extend the shorter parent surface & contact curve
            // out to the 90-degree closest-point projection of the longer boundary's endpoint(s).
            bool activeCurveAlreadyOriented = false;
            if (hasExtension)
            {
                TryBuildExtendedSurfaceAndCurve(
                    face, hasIso ? isoInfo : null, activeCurve, flipDirection,
                    extendStartTarget, extendEndTarget,
                    out extendedSurface, out Curve? extendedCurve);

                if (extendedCurve is not null)
                {
                    activeCurve.Dispose();
                    activeCurve = extendedCurve;
                    activeCurveAlreadyOriented = true;
                    if (!applyRangeAfterExtend)
                    {
                        r0 = 0.0;
                        r1 = 1.0;
                    }
                    isoStrip = null;
                }
            }

            // For non-iso / extended edges, attempt to extract an exact non-rational boundary curve for layered G0 locking.
            ExactBoundaryCurve? exactCurve = null;
            bool useIsoNaturalSampling = !hasExtension && hasIso && isoInfo is not null;
            if (!useIsoNaturalSampling)
            {
                bool effectiveFlip = activeCurveAlreadyOriented ? false : flipDirection;
                exactCurve = TryExtractExactBoundaryCurve(activeCurve, r0, r1, effectiveFlip, out naturalSampleCurve);
            }

            Surface evalSurface = extendedSurface ?? (Surface)face;
            double totalLength = activeCurve.GetLength();
            double probeEps = System.Math.Clamp(totalLength * 1e-3, 1e-4, 0.05);

            var rawPts = new Point3d[sampleCount];
            var rawE1 = new Vector3d[sampleCount];
            var rawNorm = new Vector3d[sampleCount];
            var rawCrossCand = new Vector3d[sampleCount];
            var rawU = new double[sampleCount];
            var rawV = new double[sampleCount];
            var rawSu = new Vector3d[sampleCount];
            var rawSv = new Vector3d[sampleCount];
            var rawSuu = new Vector3d[sampleCount];
            var rawSuv = new Vector3d[sampleCount];
            var rawSvv = new Vector3d[sampleCount];

            for (int i = 0; i < sampleCount; i++)
            {
                double uNorm = (double)i / (sampleCount - 1);

                Point3d pt;
                Vector3d edgeTan;
                double uSrf;
                double vSrf;

                if (useIsoNaturalSampling && isoInfo is not null)
                {
                    var iso = isoInfo.Value;
                    double alongParam = iso.IncreasingAlong
                        ? iso.AlongMin + uNorm * (iso.AlongMax - iso.AlongMin)
                        : iso.AlongMax - uNorm * (iso.AlongMax - iso.AlongMin);

                    uSrf = iso.AlongIsU ? alongParam : iso.FixedCrossParam;
                    vSrf = iso.AlongIsU ? iso.FixedCrossParam : alongParam;

                    if (!evalSurface.Evaluate(uSrf, vSrf, 1, out pt, out Vector3d[] d1) || d1.Length < 2)
                        throw new InvalidOperationException("Failed to evaluate untrimmed iso contact line.");

                    edgeTan = iso.AlongIsU ? d1[0] : d1[1];
                    if (!iso.IncreasingAlong)
                        edgeTan.Reverse();
                    edgeTan.Unitize();
                }
                else if (naturalSampleCurve is not null)
                {
                    double tNat = naturalSampleCurve.Domain.ParameterAt(uNorm);
                    pt = naturalSampleCurve.PointAt(tNat);
                    edgeTan = naturalSampleCurve.TangentAt(tNat);
                    edgeTan.Unitize();

                    if (!evalSurface.ClosestPoint(pt, out uSrf, out vSrf))
                        throw new InvalidOperationException("Failed to evaluate closest surface point on parent surface.");
                }
                else
                {
                    bool effectiveFlip = activeCurveAlreadyOriented ? false : flipDirection;
                    double edgeFrac = effectiveFlip
                        ? r1 - uNorm * (r1 - r0)
                        : r0 + uNorm * (r1 - r0);

                    if (!activeCurve.NormalizedLengthParameter(edgeFrac, out double tEdge))
                        tEdge = activeCurve.Domain.ParameterAt(edgeFrac);

                    pt = activeCurve.PointAt(tEdge);
                    edgeTan = activeCurve.TangentAt(tEdge);
                    if (effectiveFlip)
                        edgeTan.Reverse();
                    edgeTan.Unitize();

                    if (!evalSurface.ClosestPoint(pt, out uSrf, out vSrf))
                        throw new InvalidOperationException("Failed to evaluate closest surface point on parent surface.");
                }

                if (!evalSurface.Evaluate(uSrf, vSrf, 2, out _, out Vector3d[] ders) || ders.Length < 5)
                    throw new InvalidOperationException("Failed to evaluate 2nd order surface derivatives.");

                Vector3d su = ders[0];
                Vector3d sv = ders[1];

                Vector3d rawNormal = Vector3d.CrossProduct(su, sv);
                if (!rawNormal.Unitize())
                {
                    rawNormal = evalSurface.NormalAt(uSrf, vSrf);
                    rawNormal.Unitize();
                }

                Vector3d faceNormal = face.OrientationIsReversed ? -rawNormal : rawNormal;

                Vector3d e1 = edgeTan - faceNormal * Vector3d.Multiply(edgeTan, faceNormal);
                if (!e1.Unitize())
                    e1 = edgeTan;

                Vector3d crossCand = Vector3d.CrossProduct(faceNormal, e1);
                crossCand.Unitize();

                rawPts[i] = pt;
                rawE1[i] = e1;
                rawNorm[i] = faceNormal;
                rawCrossCand[i] = crossCand;
                rawU[i] = uSrf;
                rawV[i] = vSrf;
                rawSu[i] = su;
                rawSv[i] = sv;
                rawSuu[i] = ders[2];
                rawSuv[i] = ders[3];
                rawSvv[i] = ders[4];
            }

            // Resolve ONE consistent outward sign (+1 or -1 relative to crossCand = faceNormal x e1)
            // across the entire edge using interior samples (first via exact 2D BrepTrim topology,
            // falling back to 3D IsPointOnFace probes only if needed).
            double edgeOutwardSign = 1.0;
            bool? consistentAlongIsU = (hasIso && isoInfo is not null) ? isoInfo.Value.AlongIsU : null;

            if (hasIso && isoInfo is not null)
            {
                int midIdx = sampleCount / 2;
                Vector3d crossDeriv = isoInfo.Value.AlongIsU ? rawSv[midIdx] : rawSu[midIdx];
                Vector3d outwardHint = isoInfo.Value.CrossAtStart ? -crossDeriv : crossDeriv;
                edgeOutwardSign = Vector3d.Multiply(rawCrossCand[midIdx], outwardHint) >= 0.0 ? 1.0 : -1.0;
            }
            else
            {
                int iLo = System.Math.Max(1, sampleCount / 6);
                int iHi = System.Math.Min(sampleCount - 2, sampleCount - 1 - sampleCount / 6);
                if (iLo > iHi) { iLo = 0; iHi = sampleCount - 1; }

                int trimPos = 0, trimNeg = 0;
                for (int i = iLo; i <= iHi; i++)
                {
                    if (TryResolveTrimOutwardDirection(brep, edge, face, rawU[i], rawV[i], rawSu[i], rawSv[i], out Vector3d trimOut))
                    {
                        if (Vector3d.Multiply(rawCrossCand[i], trimOut) >= 0.0)
                            trimPos++;
                        else
                            trimNeg++;
                    }
                }

                edgeOutwardSign = (trimPos != trimNeg)
                    ? (trimPos > trimNeg ? 1.0 : -1.0)
                    : ResolveConsistentOutwardSign(face, rawPts, rawCrossCand, probeEps);

                // Pick ONE dominant crossing UV iso (su vs sv) for the entire trimmed edge so curved trims
                // never abruptly switch between U-iso and V-iso midway along the boundary.
                double sumDotU = 0.0, sumDotV = 0.0;
                for (int i = iLo; i <= iHi; i++)
                {
                    Vector3d e2i = rawCrossCand[i] * edgeOutwardSign;
                    Vector3d uProj = rawSu[i] - rawNorm[i] * Vector3d.Multiply(rawSu[i], rawNorm[i]);
                    Vector3d vProj = rawSv[i] - rawNorm[i] * Vector3d.Multiply(rawSv[i], rawNorm[i]);
                    if (uProj.Unitize()) sumDotU += System.Math.Abs(Vector3d.Multiply(uProj, e2i));
                    if (vProj.Unitize()) sumDotV += System.Math.Abs(Vector3d.Multiply(vProj, e2i));
                }
                // alongIsU == true means crossing iso is sv; alongIsU == false means crossing iso is su.
                consistentAlongIsU = sumDotV >= sumDotU;
            }

            var samples = new EdgeSample[sampleCount];
            for (int i = 0; i < sampleCount; i++)
            {
                double uNorm = (double)i / (sampleCount - 1);
                Vector3d physE2 = rawCrossCand[i] * edgeOutwardSign;
                Vector3d e2 = flipTangent ? -physE2 : physE2;
                Vector3d isoCross = ComputeOutwardIsoDirection(rawSu[i], rawSv[i], rawNorm[i], e2, consistentAlongIsU);

                ComputeSecondFundamentalForm(
                    rawSu[i], rawSv[i], rawSuu[i], rawSuv[i], rawSvv[i],
                    rawNorm[i], rawE1[i], e2,
                    out double kappaEE, out double kappaEC, out double kappaCC);

                // Always probe inward onto the physical parent surface (-physE2), then negate curvature rate when flipped.
                double curvRate = EstimateCrossCurvatureRate(
                    evalSurface, face.OrientationIsReversed, rawPts[i], physE2, kappaCC, probeEps);
                if (flipTangent)
                    curvRate = -curvRate;

                samples[i] = new EdgeSample(
                    NormalizedU: uNorm,
                    Position: ToVec3(rawPts[i]),
                    EdgeTangent: ToVec3(rawE1[i]),
                    CrossTangent: ToVec3(e2),
                    SurfaceNormal: ToVec3(rawNorm[i]),
                    KappaEE: kappaEE,
                    KappaEC: kappaEC,
                    KappaCC: kappaCC,
                    HasSurface: true,
                    CrossCurvatureRate: curvRate,
                    IsoCrossDirection: ToVec3(isoCross));
            }

            if (flipTangent && isoStrip is not null)
            {
                isoStrip = new UntrimmedIsoStrip
                {
                    AlongDegree = isoStrip.AlongDegree,
                    AlongSpans = isoStrip.AlongSpans,
                    IsAlongUniform = isoStrip.IsAlongUniform,
                    CrossC11 = isoStrip.CrossC11,
                    CrossC21 = isoStrip.CrossC21,
                    CrossC22 = isoStrip.CrossC22,
                    CrossC31 = isoStrip.CrossC31,
                    CrossC32 = isoStrip.CrossC32,
                    CrossC33 = isoStrip.CrossC33,
                    Row0 = isoStrip.Row0,
                    Row1 = isoStrip.Row1,
                    Row2 = isoStrip.Row2,
                    Row3 = isoStrip.Row3,
                    FlipCrossDirection = true
                };
            }

            var startVertex = flipDirection ? edge.EndVertex : edge.StartVertex;
            var endVertex = flipDirection ? edge.StartVertex : edge.EndVertex;
            bool atEdgeStart = activeCurveAlreadyOriented
                ? (r0 <= 1e-3 && !extendStartTarget.HasValue)
                : (flipDirection ? r1 >= 1.0 - 1e-3 : r0 <= 1e-3);
            bool atEdgeEnd = activeCurveAlreadyOriented
                ? (r1 >= 1.0 - 1e-3 && !extendEndTarget.HasValue)
                : (flipDirection ? r0 <= 1e-3 : r1 >= 1.0 - 1e-3);

            Vec3? adjStart = atEdgeStart ? FindAdjacentSideEdgeOutwardTangent(brep, face, edgeIndex, startVertex) : null;
            Vec3? adjEnd = atEdgeEnd ? FindAdjacentSideEdgeOutwardTangent(brep, face, edgeIndex, endVertex) : null;
            if (flipTangent)
            {
                if (adjStart.HasValue) adjStart = -adjStart.Value;
                if (adjEnd.HasValue) adjEnd = -adjEnd.Value;
            }

            // Gently filter G1/C0 seam spikes on non-exact (trimmed / shifted / polycurve) edges
            // without touching true untrimmed natural edges (isoStrip != null), Positions, or endpoints.
            if (isoStrip is null)
                samples = SmoothNonIsoEdgeSamples(samples, iterations: 2);

            return new SampledBoundaryContext
            {
                BoundaryInput = new EdgeBoundaryInput
                {
                    Samples = samples,
                    UntrimmedStrip = isoStrip,
                    ExactCurve = exactCurve,
                    AdjacentStartTangent = adjStart,
                    AdjacentEndTangent = adjEnd
                },
                FullContactCurve = activeCurve,
                ParamSlideCurve = paramSlideCurve,
                ParamSlideCurveStart = paramSlideCurveStart,
                ParamSlideCurveEnd = paramSlideCurveEnd,
                ShiftedContactCurve = shiftedContactCurve,
                TrimmedParentSurface = trimmedParentSurface,
                ParentTrims = parentTrimEntry is not null ? new[] { parentTrimEntry } : null,
                IsFullCurvePreOriented = activeCurveAlreadyOriented
            };
        }
        catch
        {
            activeCurve?.Dispose();
            paramSlideCurve?.Dispose();
            paramSlideCurveStart?.Dispose();
            paramSlideCurveEnd?.Dispose();
            shiftedContactCurve?.Dispose();
            trimmedParentSurface?.Dispose();
            parentTrimEntry?.Dispose();
            throw;
        }
        finally
        {
            extendedSurface?.Dispose();
            naturalSampleCurve?.Dispose();
        }
    }

    /// <summary>
    /// Computes the outward crossing parent surface structure-line (UV isoparm) unit direction in the tangent plane.
    /// When `alongIsU` is known (untrimmed natural boundary), uses the exact crossing iso (`sv` or `su`);
    /// on trimmed/diagonal edges, picks whichever of `su`/`sv` crosses the edge most cleanly, with a smooth
    /// fallback to `outwardCross90` if the iso is nearly parallel to the edge (&lt; 15 deg).
    /// </summary>
    public static Vector3d ComputeOutwardIsoDirection(
        Vector3d su,
        Vector3d sv,
        Vector3d faceNormal,
        Vector3d outwardCross90,
        bool? alongIsU)
    {
        static bool TryProjectUnit(Vector3d v, Vector3d n, out Vector3d unit)
        {
            unit = v - n * Vector3d.Multiply(v, n);
            return unit.Unitize();
        }

        Vector3d chosen;
        if (alongIsU.HasValue)
        {
            Vector3d raw = alongIsU.Value ? sv : su;
            if (!TryProjectUnit(raw, faceNormal, out chosen))
                return outwardCross90;
        }
        else
        {
            bool hasU = TryProjectUnit(su, faceNormal, out Vector3d uDir);
            bool hasV = TryProjectUnit(sv, faceNormal, out Vector3d vDir);
            if (!hasU && !hasV) return outwardCross90;
            if (hasU && !hasV) chosen = uDir;
            else if (!hasU && hasV) chosen = vDir;
            else
            {
                double dotU = System.Math.Abs(Vector3d.Multiply(uDir, outwardCross90));
                double dotV = System.Math.Abs(Vector3d.Multiply(vDir, outwardCross90));
                chosen = dotU >= dotV ? uDir : vDir;
            }
        }

        if (Vector3d.Multiply(chosen, outwardCross90) < 0.0)
            chosen.Reverse();

        // Guard against near-parallel grazing iso (< 15 deg from edge, cos(75 deg) ~ 0.2588).
        double cosTilt = Vector3d.Multiply(chosen, outwardCross90);
        if (cosTilt < 0.2588)
            return outwardCross90;

        return chosen;
    }

    private static double ComputeTangentialExtensionLength(
        Point3d origEnd,
        Point3d target,
        Vector3d endTan,
        double baseLen)
    {
        double chordDist = origEnd.DistanceTo(target);
        Vector3d unitTan = endTan;
        double overhang = unitTan.Unitize()
            ? System.Math.Abs(Vector3d.Multiply(target - origEnd, unitTan))
            : chordDist;

        // Bound tangential overhang extension so wide cross-gap chords never over-extend curved parents.
        double minExt = System.Math.Max(baseLen * 0.05, 1e-3);
        double maxExt = System.Math.Max(chordDist * 1.5, minExt);
        return System.Math.Clamp(System.Math.Max(overhang * 1.5, minExt), minExt, maxExt);
    }

    private static Curve BuildExtendedOrientedCurve(
        Curve source,
        bool flipDirection,
        Point3d? extendStartTarget,
        Point3d? extendEndTarget)
    {
        Curve work = source.DuplicateCurve();

        // Keep raw unflipped orientation when not extending so FullContactCurve matches Brep edge convention
        // and SampleFreeCurve applies flipDirection exactly once.
        if (!extendStartTarget.HasValue && !extendEndTarget.HasValue)
            return work;

        try
        {
            if (flipDirection)
                work.Reverse();

            Point3d origStart = work.PointAtStart;
            Point3d origEnd = work.PointAtEnd;
            double baseLen = System.Math.Max(work.GetLength(), 1e-3);

            if (extendStartTarget.HasValue)
            {
                double extLen = ComputeTangentialExtensionLength(origStart, extendStartTarget.Value, -work.TangentAtStart, baseLen);
                Curve? extended = work.Extend(CurveEnd.Start, extLen, CurveExtensionStyle.Smooth)
                    ?? work.Extend(CurveEnd.Start, extLen, CurveExtensionStyle.Line);
                if (extended is not null)
                {
                    work.Dispose();
                    work = extended;
                }
            }

            if (extendEndTarget.HasValue)
            {
                double extLen = ComputeTangentialExtensionLength(origEnd, extendEndTarget.Value, work.TangentAtEnd, baseLen);
                Curve? extended = work.Extend(CurveEnd.End, extLen, CurveExtensionStyle.Smooth)
                    ?? work.Extend(CurveEnd.End, extLen, CurveExtensionStyle.Line);
                if (extended is not null)
                {
                    work.Dispose();
                    work = extended;
                }
            }

            double t0 = work.Domain.T0;
            double t1 = work.Domain.T1;
            if (extendStartTarget.HasValue && work.ClosestPoint(extendStartTarget.Value, out double ts))
                t0 = ts;
            else if (work.ClosestPoint(origStart, out double tOrig0))
                t0 = tOrig0;

            if (extendEndTarget.HasValue && work.ClosestPoint(extendEndTarget.Value, out double te))
                t1 = te;
            else if (work.ClosestPoint(origEnd, out double tOrig1))
                t1 = tOrig1;

            if (t1 > t0 + 1e-7)
            {
                var trimmed = work.Trim(t0, t1);
                if (trimmed is not null)
                {
                    work.Dispose();
                    return trimmed;
                }
            }

            return work;
        }
        catch
        {
            work.Dispose();
            throw;
        }
    }

    private static void TryBuildExtendedSurfaceAndCurve(
        BrepFace face,
        IsoSamplingInfo? isoInfo,
        Curve baseCurve,
        bool flipDirection,
        Point3d? extendStartTarget,
        Point3d? extendEndTarget,
        out Surface? extendedSurface,
        out Curve? extendedCurve)
    {
        extendedSurface = null;
        extendedCurve = null;

        Surface? workSrf = face.UnderlyingSurface().Duplicate() as Surface;
        if (workSrf is null)
            return;

        Curve? extIsoCrv = null;
        try
        {
            using Curve orientedOrig = baseCurve.DuplicateCurve();
            if (flipDirection)
                orientedOrig.Reverse();

            Point3d origStart = orientedOrig.PointAtStart;
            Point3d origEnd = orientedOrig.PointAtEnd;
            Vector3d origStartTan = orientedOrig.TangentAtStart;
            Vector3d origEndTan = orientedOrig.TangentAtEnd;
            double baseLen = System.Math.Max(orientedOrig.GetLength(), 1e-3);

            if (isoInfo is not null)
            {
                var iso = isoInfo.Value;

                if (extendStartTarget.HasValue)
                {
                    double extLen = ComputeTangentialExtensionLength(origStart, extendStartTarget.Value, -origStartTan, baseLen);
                    IsoStatus startIso = iso.IncreasingAlong
                        ? (iso.AlongIsU ? IsoStatus.West : IsoStatus.South)
                        : (iso.AlongIsU ? IsoStatus.East : IsoStatus.North);
                    var ext = workSrf.Extend(startIso, extLen, smooth: true);
                    if (ext is not null) { workSrf.Dispose(); workSrf = ext; }
                }

                if (extendEndTarget.HasValue)
                {
                    double extLen = ComputeTangentialExtensionLength(origEnd, extendEndTarget.Value, origEndTan, baseLen);
                    IsoStatus endIso = iso.IncreasingAlong
                        ? (iso.AlongIsU ? IsoStatus.East : IsoStatus.North)
                        : (iso.AlongIsU ? IsoStatus.West : IsoStatus.South);
                    var ext = workSrf.Extend(endIso, extLen, smooth: true);
                    if (ext is not null) { workSrf.Dispose(); workSrf = ext; }
                }

                extIsoCrv = workSrf.IsoCurve(iso.AlongIsU ? 0 : 1, iso.FixedCrossParam);
                if (extIsoCrv is not null)
                {
                    if (!iso.IncreasingAlong)
                        extIsoCrv.Reverse();

                    double t0 = extIsoCrv.Domain.T0;
                    double t1 = extIsoCrv.Domain.T1;

                    if (extendStartTarget.HasValue && extIsoCrv.ClosestPoint(extendStartTarget.Value, out double ts))
                        t0 = ts;
                    else if (extIsoCrv.ClosestPoint(origStart, out double tOrig0))
                        t0 = tOrig0;

                    if (extendEndTarget.HasValue && extIsoCrv.ClosestPoint(extendEndTarget.Value, out double te))
                        t1 = te;
                    else if (extIsoCrv.ClosestPoint(origEnd, out double tOrig1))
                        t1 = tOrig1;

                    if (t1 > t0 + 1e-7)
                    {
                        var trimmed = extIsoCrv.Trim(t0, t1);
                        if (trimmed is not null)
                        {
                            extIsoCrv.Dispose();
                            extendedCurve = trimmed;
                        }
                        else
                        {
                            extendedCurve = extIsoCrv;
                        }
                    }
                    else
                    {
                        extendedCurve = extIsoCrv;
                    }

                    extIsoCrv = null;
                    extendedSurface = workSrf;
                    workSrf = null;
                    return;
                }
            }

            // Trimmed / non-iso fallback: extend underlying surface on all 4 sides using tangential overhang.
            double maxExt = 0.0;
            if (extendStartTarget.HasValue)
                maxExt = System.Math.Max(maxExt, ComputeTangentialExtensionLength(origStart, extendStartTarget.Value, -origStartTan, baseLen));
            if (extendEndTarget.HasValue)
                maxExt = System.Math.Max(maxExt, ComputeTangentialExtensionLength(origEnd, extendEndTarget.Value, origEndTan, baseLen));
            maxExt = System.Math.Max(maxExt, baseLen * 0.05);

            foreach (var isoEdge in new[] { IsoStatus.West, IsoStatus.East, IsoStatus.South, IsoStatus.North })
            {
                var ext = workSrf.Extend(isoEdge, maxExt, smooth: true);
                if (ext is not null) { workSrf.Dispose(); workSrf = ext; }
            }

            extendedCurve = BuildExtendedOrientedCurve(baseCurve, flipDirection, extendStartTarget, extendEndTarget);
            extendedSurface = workSrf;
            workSrf = null;
        }
        catch
        {
            extIsoCrv?.Dispose();
            workSrf?.Dispose();
            extendedCurve?.Dispose();
            extendedCurve = null;
            extendedSurface = null;
            throw;
        }
    }

    private readonly record struct IsoSamplingInfo(
        bool AlongIsU,
        bool CrossAtStart,
        bool IncreasingAlong,
        double AlongMin,
        double AlongMax,
        double FixedCrossParam);

    internal readonly record struct SegmentIsoMeta(
        bool AlongIsU,
        int AlongDir,
        int CrossDir,
        Interval AlongDomain,
        Interval CrossDomain,
        double EdgeAlongMin,
        double EdgeAlongMax,
        double BaseCrossParam,
        double CrossLimit,
        bool CrossAtStart,
        bool IncreasingAlong,
        bool AtCrossMin,
        bool AtCrossMax,
        bool IsFullUntrimmedBoundary);

    /// <summary>
    /// Detects whether a BrepTrim lies along a constant U or V isoparametric line of its underlying NURBS surface
    /// (supporting untrimmed boundaries, unshrunk iso trims, and interior iso-trimmed faces) and resolves its
    /// valid inward cross-parameter reach [BaseCrossParam, CrossLimit].
    /// </summary>
    internal static bool TryAnalyzeSegmentIso(
        BrepFace face,
        BrepTrim trim,
        BrepEdge edge,
        NurbsSurface baseNurbs,
        bool flipDirection,
        out SegmentIsoMeta meta)
    {
        meta = default;

        Interval uDomain = baseNurbs.Domain(0);
        Interval vDomain = baseNurbs.Domain(1);
        if (uDomain.Length <= 1e-12 || vDomain.Length <= 1e-12)
            return false;

        BoundingBox uvBox = trim.GetBoundingBox(true);
        if (!uvBox.IsValid)
            return false;

        bool alongIsU;
        double baseCrossParam;
        IsoStatus isoStatus = trim.IsoStatus;

        if (isoStatus == IsoStatus.South || isoStatus == IsoStatus.North)
        {
            alongIsU = true;
            baseCrossParam = isoStatus == IsoStatus.South ? vDomain.T0 : vDomain.T1;
        }
        else if (isoStatus == IsoStatus.West || isoStatus == IsoStatus.East)
        {
            alongIsU = false;
            baseCrossParam = isoStatus == IsoStatus.West ? uDomain.T0 : uDomain.T1;
        }
        else
        {
            double du = uvBox.Max.X - uvBox.Min.X;
            double dv = uvBox.Max.Y - uvBox.Min.Y;
            bool constV = dv <= vDomain.Length * 1e-6 && du > uDomain.Length * 1e-5;
            bool constU = du <= uDomain.Length * 1e-6 && dv > vDomain.Length * 1e-5;
            if (constV && !constU)
            {
                alongIsU = true;
                baseCrossParam = 0.5 * (uvBox.Min.Y + uvBox.Max.Y);
            }
            else if (constU && !constV)
            {
                alongIsU = false;
                baseCrossParam = 0.5 * (uvBox.Min.X + uvBox.Max.X);
            }
            else
            {
                return false;
            }
        }

        int alongDir = alongIsU ? 0 : 1;
        int crossDir = alongIsU ? 1 : 0;
        Interval alongDomain = baseNurbs.Domain(alongDir);
        Interval crossDomain = baseNurbs.Domain(crossDir);

        double edgeAlongMin = System.Math.Clamp(alongIsU ? uvBox.Min.X : uvBox.Min.Y, alongDomain.T0, alongDomain.T1);
        double edgeAlongMax = System.Math.Clamp(alongIsU ? uvBox.Max.X : uvBox.Max.Y, alongDomain.T0, alongDomain.T1);
        if (edgeAlongMax - edgeAlongMin <= alongDomain.Length * 1e-6)
            return false;

        Point3d desiredStart = flipDirection ? edge.PointAtEnd : edge.PointAtStart;
        Point3d desiredEnd = flipDirection ? edge.PointAtStart : edge.PointAtEnd;

        Point3d isoPtMin = baseNurbs.PointAt(alongIsU ? edgeAlongMin : baseCrossParam, alongIsU ? baseCrossParam : edgeAlongMin);
        Point3d isoPtMax = baseNurbs.PointAt(alongIsU ? edgeAlongMax : baseCrossParam, alongIsU ? baseCrossParam : edgeAlongMax);

        double tol = System.Math.Max(1e-4, edge.GetLength() * 1e-4);
        bool increasingAlong;
        bool isClosedIso = isoPtMin.DistanceTo(isoPtMax) <= tol;
        if (isClosedIso)
        {
            if (desiredStart.DistanceTo(isoPtMin) > tol || desiredEnd.DistanceTo(isoPtMin) > tol)
                return false;

            double qFrac = flipDirection ? 0.75 : 0.25;
            if (!edge.NormalizedLengthParameter(qFrac, out double tEdgeQ))
                tEdgeQ = edge.Domain.ParameterAt(qFrac);
            Point3d desiredQ = edge.PointAt(tEdgeQ);

            double alongQ25 = edgeAlongMin + 0.25 * (edgeAlongMax - edgeAlongMin);
            double alongQ75 = edgeAlongMin + 0.75 * (edgeAlongMax - edgeAlongMin);
            Point3d isoQ25 = baseNurbs.PointAt(alongIsU ? alongQ25 : baseCrossParam, alongIsU ? baseCrossParam : alongQ25);
            Point3d isoQ75 = baseNurbs.PointAt(alongIsU ? alongQ75 : baseCrossParam, alongIsU ? baseCrossParam : alongQ75);

            double dInc = desiredQ.DistanceTo(isoQ25);
            double dDec = desiredQ.DistanceTo(isoQ75);
            if (System.Math.Abs(dInc - dDec) > tol)
            {
                increasingAlong = dInc < dDec;
            }
            else
            {
                Vector3d desiredTan = flipDirection ? -edge.TangentAtEnd : edge.TangentAtStart;
                desiredTan.Unitize();
                if (!baseNurbs.Evaluate(
                        alongIsU ? edgeAlongMin : baseCrossParam,
                        alongIsU ? baseCrossParam : edgeAlongMin,
                        1, out _, out Vector3d[] dIso) || dIso.Length < 2)
                    return false;
                Vector3d isoTan = alongIsU ? dIso[0] : dIso[1];
                isoTan.Unitize();
                increasingAlong = Vector3d.Multiply(desiredTan, isoTan) >= 0.0;
            }
        }
        else if (desiredStart.DistanceTo(isoPtMin) <= tol && desiredEnd.DistanceTo(isoPtMax) <= tol)
        {
            increasingAlong = true;
        }
        else if (desiredStart.DistanceTo(isoPtMax) <= tol && desiredEnd.DistanceTo(isoPtMin) <= tol)
        {
            increasingAlong = false;
        }
        else
        {
            return false;
        }

        double crossEndTol = crossDomain.Length * 1e-6;
        bool atCrossMin = System.Math.Abs(baseCrossParam - crossDomain.T0) <= crossEndTol;
        bool atCrossMax = System.Math.Abs(baseCrossParam - crossDomain.T1) <= crossEndTol;
        bool crossAtStart;
        if (atCrossMin)
        {
            crossAtStart = true;
        }
        else if (atCrossMax)
        {
            crossAtStart = false;
        }
        else
        {
            double midAlong = 0.5 * (edgeAlongMin + edgeAlongMax);
            double eps = crossDomain.Length * 1e-3;
            double cPlus = System.Math.Min(crossDomain.T1, baseCrossParam + eps);
            double cMinus = System.Math.Max(crossDomain.T0, baseCrossParam - eps);

            bool plusInside = face.IsPointOnFace(alongIsU ? midAlong : cPlus, alongIsU ? cPlus : midAlong) == PointFaceRelation.Interior;
            bool minusInside = face.IsPointOnFace(alongIsU ? midAlong : cMinus, alongIsU ? cMinus : midAlong) == PointFaceRelation.Interior;
            if (plusInside == minusInside)
                return false;

            crossAtStart = plusInside;
        }

        bool coversFullAlong = System.Math.Abs(edgeAlongMin - alongDomain.T0) <= alongDomain.Length * 1e-5
                            && System.Math.Abs(edgeAlongMax - alongDomain.T1) <= alongDomain.Length * 1e-5;
        bool isFullUntrimmedBoundary = face.IsSurface && coversFullAlong && (atCrossMin || atCrossMax);

        // Compute the maximum safe cross-parameter reach inside the face (for trimmed faces, intersect the
        // outer trim loop at 3 interior along stations so shifted iso-curves never exit a slanted opposite trim).
        double crossLimit = crossAtStart ? crossDomain.T1 : crossDomain.T0;
        if (!face.IsSurface)
        {
            double bestSpan = System.Math.Abs(crossLimit - baseCrossParam);
            double[] probeFracs = { 0.15, 0.50, 0.85 };
            foreach (double pf in probeFracs)
            {
                double aProbe = edgeAlongMin + pf * (edgeAlongMax - edgeAlongMin);
                double lim = ComputeTrimmedCrossLimit(face, alongIsU, aProbe, baseCrossParam, crossDomain, crossAtStart);
                double span = System.Math.Abs(lim - baseCrossParam);
                if (span > crossDomain.Length * 1e-4 && span < bestSpan)
                {
                    bestSpan = span;
                    crossLimit = lim;
                }
            }
        }

        if (System.Math.Abs(crossLimit - baseCrossParam) <= crossDomain.Length * 1e-5)
            return false;

        meta = new SegmentIsoMeta(
            AlongIsU: alongIsU,
            AlongDir: alongDir,
            CrossDir: crossDir,
            AlongDomain: alongDomain,
            CrossDomain: crossDomain,
            EdgeAlongMin: edgeAlongMin,
            EdgeAlongMax: edgeAlongMax,
            BaseCrossParam: baseCrossParam,
            CrossLimit: crossLimit,
            CrossAtStart: crossAtStart,
            IncreasingAlong: increasingAlong,
            AtCrossMin: atCrossMin,
            AtCrossMax: atCrossMax,
            IsFullUntrimmedBoundary: isFullUntrimmedBoundary);
        return true;
    }

    internal static double ComputeTrimmedCrossLimit(
        BrepFace face,
        bool alongIsU,
        double alongParam,
        double baseCrossParam,
        Interval crossDomain,
        bool crossAtStart)
    {
        double rawLimit = crossAtStart ? crossDomain.T1 : crossDomain.T0;
        if (face.IsSurface || face.OuterLoop is null)
            return rawLimit;

        Point3d uvStart = alongIsU ? new Point3d(alongParam, baseCrossParam, 0.0) : new Point3d(baseCrossParam, alongParam, 0.0);
        Point3d uvEnd = alongIsU ? new Point3d(alongParam, rawLimit, 0.0) : new Point3d(rawLimit, alongParam, 0.0);
        if (uvStart.DistanceTo(uvEnd) <= 1e-10)
            return rawLimit;

        using var ray2d = new LineCurve(uvStart, uvEnd);
        double minDelta = System.Math.Abs(rawLimit - baseCrossParam);
        double bestLimit = rawLimit;
        double startIgnoreTol = crossDomain.Length * 1e-4;

        foreach (BrepTrim outerTrim in face.OuterLoop.Trims)
        {
            var ccx = Intersection.CurveCurve(ray2d, outerTrim, 1e-6, 1e-6);
            if (ccx is null) continue;
            for (int i = 0; i < ccx.Count; i++)
            {
                Point3d hit = ray2d.PointAt(ccx[i].ParameterA);
                double cHit = alongIsU ? hit.Y : hit.X;
                double delta = crossAtStart ? (cHit - baseCrossParam) : (baseCrossParam - cHit);
                if (delta > startIgnoreTol && delta < minDelta)
                {
                    minDelta = delta;
                    bestLimit = cHit;
                }
            }
        }

        return bestLimit;
    }

    internal static bool TryComputeTrimmedAlongExtent(
        BrepFace face,
        bool alongIsU,
        double crossParam,
        Interval alongDomain,
        double fallbackMin,
        double fallbackMax,
        out double alongMin,
        out double alongMax)
    {
        alongMin = fallbackMin;
        alongMax = fallbackMax;
        if (face.IsSurface || face.OuterLoop is null)
            return true;

        double pad = alongDomain.Length * 1e-3;
        double a0 = alongDomain.T0 - pad;
        double a1 = alongDomain.T1 + pad;
        Point3d uvStart = alongIsU ? new Point3d(a0, crossParam, 0.0) : new Point3d(crossParam, a0, 0.0);
        Point3d uvEnd = alongIsU ? new Point3d(a1, crossParam, 0.0) : new Point3d(crossParam, a1, 0.0);

        var cuts = new List<double> { alongDomain.T0, alongDomain.T1 };
        using (var line2d = new LineCurve(uvStart, uvEnd))
        {
            foreach (BrepTrim outerTrim in face.OuterLoop.Trims)
            {
                var ccx = Intersection.CurveCurve(line2d, outerTrim, 1e-6, 1e-6);
                if (ccx is null) continue;
                for (int i = 0; i < ccx.Count; i++)
                {
                    Point3d hit = line2d.PointAt(ccx[i].ParameterA);
                    double aHit = System.Math.Clamp(alongIsU ? hit.X : hit.Y, alongDomain.T0, alongDomain.T1);
                    cuts.Add(aHit);
                }
            }
        }

        cuts.Sort();
        double mergeTol = alongDomain.Length * 1e-5;
        var unique = new List<double>(cuts.Count);
        foreach (double c in cuts)
        {
            if (unique.Count == 0 || c - unique[^1] > mergeTol)
                unique.Add(c);
        }

        double bestScore = -1.0;
        double bestMin = fallbackMin;
        double bestMax = fallbackMax;
        bool found = false;
        double refMid = 0.5 * (fallbackMin + fallbackMax);

        for (int i = 0; i < unique.Count - 1; i++)
        {
            double lo = unique[i];
            double hi = unique[i + 1];
            if (hi - lo <= mergeTol)
                continue;

            double mid = 0.5 * (lo + hi);
            var rel = face.IsPointOnFace(alongIsU ? mid : crossParam, alongIsU ? crossParam : mid);
            if (rel != PointFaceRelation.Interior)
                continue;

            double overlap = System.Math.Max(0.0, System.Math.Min(hi, fallbackMax) - System.Math.Max(lo, fallbackMin));
            double score = overlap > 0.0
                ? overlap + 1.0
                : 1.0 / (1.0 + System.Math.Abs(mid - refMid));
            if (score > bestScore)
            {
                bestScore = score;
                bestMin = lo;
                bestMax = hi;
                found = true;
            }
        }

        if (!found)
            return false;

        alongMin = bestMin;
        alongMax = bestMax;
        return true;
    }

    internal static Curve? ExtractTrimmedSlideCurve(
        NurbsSurface baseNurbs,
        int crossDir,
        double alongParam,
        double baseCross,
        double crossLimit)
    {
        Curve? raw = baseNurbs.IsoCurve(crossDir, alongParam);
        if (raw is null)
            return null;

        double lo = System.Math.Min(baseCross, crossLimit);
        double hi = System.Math.Max(baseCross, crossLimit);
        Interval dom = raw.Domain;
        double tol = dom.Length * 1e-5;

        Curve result = raw;
        if (lo > dom.T0 + tol || hi < dom.T1 - tol)
        {
            Curve? trimmed = raw.Trim(lo, hi);
            if (trimmed is not null)
            {
                raw.Dispose();
                result = trimmed;
            }
        }

        // Always orient slide curve starting at baseCross (param = 0) and ending at crossLimit (param = 1).
        if (crossLimit < baseCross)
            result.Reverse();

        return result;
    }

    private static bool TryAnalyzeIsoBoundary(
        BrepFace face,
        BrepTrim trim,
        BrepEdge edge,
        Guid sourceObjectId,
        bool flipDirection,
        double rangeStart,
        double rangeEnd,
        bool allowExactStrip,
        double parameterOffset,
        out UntrimmedIsoStrip? strip,
        out IsoSamplingInfo? isoInfo,
        out Curve? paramSlideCurve,
        out Curve? paramSlideCurveStart,
        out Curve? paramSlideCurveEnd,
        out Curve? shiftedContactCurve,
        out Surface? trimmedParentSurface,
        out ParentTrimEntry? parentTrimEntry)
    {
        strip = null;
        isoInfo = null;
        paramSlideCurve = null;
        paramSlideCurveStart = null;
        paramSlideCurveEnd = null;
        shiftedContactCurve = null;
        trimmedParentSurface = null;
        parentTrimEntry = null;

        using var baseNurbs = face.UnderlyingSurface().ToNurbsSurface();
        if (baseNurbs is null)
            return false;

        if (!TryAnalyzeSegmentIso(face, trim, edge, baseNurbs, flipDirection, out SegmentIsoMeta meta))
            return false;

        bool alongIsU = meta.AlongIsU;
        int alongDir = meta.AlongDir;
        int crossDir = meta.CrossDir;
        Interval alongDomain = meta.AlongDomain;
        double edgeAlongMin = meta.EdgeAlongMin;
        double edgeAlongMax = meta.EdgeAlongMax;
        double baseCrossParam = meta.BaseCrossParam;
        double crossLimit = meta.CrossLimit;
        bool crossAtStart = meta.CrossAtStart;
        bool increasingAlong = meta.IncreasingAlong;
        bool isFullUntrimmedBoundary = meta.IsFullUntrimmedBoundary;

        double contactCrossParam = baseCrossParam + parameterOffset * (crossLimit - baseCrossParam);
        double activeAlongMin = edgeAlongMin;
        double activeAlongMax = edgeAlongMax;

        if (parameterOffset > 1e-5 && !isFullUntrimmedBoundary)
        {
            if (TryComputeTrimmedAlongExtent(face, alongIsU, contactCrossParam, alongDomain, edgeAlongMin, edgeAlongMax, out double tMin, out double tMax))
            {
                activeAlongMin = tMin;
                activeAlongMax = tMax;
            }
        }

        NurbsSurface? activeNurbs = null;
        bool disposeActiveNurbs = false;

        // Build shifted contact curve & parent trim data whenever Modify Parameter > 0 (for BOTH untrimmed and iso-trimmed faces).
        if (parameterOffset > 1e-5)
        {
            Curve? rawIso = baseNurbs.IsoCurve(alongDir, contactCrossParam);
            if (rawIso is not null)
            {
                Interval isoDom = rawIso.Domain;
                double trimTol = isoDom.Length * 1e-5;
                Curve isoCrv = rawIso;
                if (activeAlongMin > isoDom.T0 + trimTol || activeAlongMax < isoDom.T1 - trimTol)
                {
                    Curve? trimmedIso = rawIso.Trim(activeAlongMin, activeAlongMax);
                    if (trimmedIso is not null)
                    {
                        rawIso.Dispose();
                        isoCrv = trimmedIso;
                    }
                }

                if (increasingAlong == flipDirection)
                    isoCrv.Reverse();
                shiftedContactCurve = isoCrv;
            }

            NurbsSurface? splitCross = SplitNurbsKeepHalf(baseNurbs, crossDir, contactCrossParam, keepUpper: crossAtStart);
            if (splitCross is not null)
            {
                if (isFullUntrimmedBoundary)
                    trimmedParentSurface = splitCross.Duplicate() as Surface;
                activeNurbs = splitCross;
                disposeActiveNurbs = true;
            }

            double keepCross = contactCrossParam + 0.5 * (crossLimit - contactCrossParam);
            double keepAlong = 0.5 * (activeAlongMin + activeAlongMax);
            Point3d keepInteriorPt = baseNurbs.PointAt(alongIsU ? keepAlong : keepCross, alongIsU ? keepCross : keepAlong);

            parentTrimEntry = new ParentTrimEntry
            {
                ObjectId = sourceObjectId,
                SegmentIndex = 0,
                OriginalEdgeIndex = edge.EdgeIndex,
                FaceIndex = face.FaceIndex,
                IsFullUntrimmedBoundary = isFullUntrimmedBoundary,
                UntrimmedReplacementSurface = trimmedParentSurface?.Duplicate() as Surface,
                SegmentContactCurve = shiftedContactCurve?.DuplicateCurve(),
                KeepInteriorPoint = keepInteriorPt
            };
        }
        else if (!meta.AtCrossMin && !meta.AtCrossMax)
        {
            // Interior iso trim on an unshrunk trimmed face: split away the trimmed-off cross portion
            // so the boundary becomes a true edge of the active sub-surface.
            NurbsSurface? splitCross = SplitNurbsKeepHalf(baseNurbs, crossDir, baseCrossParam, keepUpper: crossAtStart);
            if (splitCross is not null)
            {
                activeNurbs = splitCross;
                disposeActiveNurbs = true;
            }
        }

        // Resolve the active along-edge sub-interval (combining trimmed iso extent and Modify Range [r0, r1]).
        double subAlongMin = activeAlongMin;
        double subAlongMax = activeAlongMax;
        bool hasSubRange = rangeStart > 1e-6 || rangeEnd < 1.0 - 1e-6;
        if (hasSubRange)
        {
            Curve refCurve = shiftedContactCurve ?? edge;
            double fracStart = flipDirection ? rangeEnd : rangeStart;
            double fracEnd = flipDirection ? rangeStart : rangeEnd;

            if (!refCurve.NormalizedLengthParameter(fracStart, out double tS))
                tS = refCurve.Domain.ParameterAt(fracStart);
            if (!refCurve.NormalizedLengthParameter(fracEnd, out double tE))
                tE = refCurve.Domain.ParameterAt(fracEnd);

            Point3d ptS = refCurve.PointAt(tS);
            Point3d ptE = refCurve.PointAt(tE);

            using Curve? isoRef = baseNurbs.IsoCurve(alongDir, contactCrossParam);
            if (isoRef is not null
                && isoRef.ClosestPoint(ptS, out double pS)
                && isoRef.ClosestPoint(ptE, out double pE))
            {
                pS = System.Math.Clamp(pS, activeAlongMin, activeAlongMax);
                pE = System.Math.Clamp(pE, activeAlongMin, activeAlongMax);
                double lo = System.Math.Min(pS, pE);
                double hi = System.Math.Max(pS, pE);
                if (hi - lo > alongDomain.Length * 1e-6)
                {
                    subAlongMin = lo;
                    subAlongMax = hi;
                }
            }
        }

        // Extract Modify Parameter slide curves (mid + Start + End along the active range) for both untrimmed and iso-trimmed faces.
        double midAlongSlide = 0.5 * (subAlongMin + subAlongMax);
        double u0Along = increasingAlong ? subAlongMin : subAlongMax;
        double u1Along = increasingAlong ? subAlongMax : subAlongMin;
        paramSlideCurve = ExtractTrimmedSlideCurve(baseNurbs, crossDir, midAlongSlide, baseCrossParam, crossLimit);
        paramSlideCurveStart = ExtractTrimmedSlideCurve(baseNurbs, crossDir, u0Along, baseCrossParam, crossLimit);
        paramSlideCurveEnd = ExtractTrimmedSlideCurve(baseNurbs, crossDir, u1Along, baseCrossParam, crossLimit);

        try
        {
            isoInfo = new IsoSamplingInfo(
                AlongIsU: alongIsU,
                CrossAtStart: crossAtStart,
                IncreasingAlong: increasingAlong,
                AlongMin: subAlongMin,
                AlongMax: subAlongMax,
                FixedCrossParam: contactCrossParam);

            // Class-A Exact CV-to-CV strip applies strictly to non-rational surfaces (degrees 1..9).
            if (!allowExactStrip || baseNurbs.IsRational)
            {
                if (disposeActiveNurbs)
                    activeNurbs?.Dispose();
                return true;
            }

            // Exact Boehm/De Casteljau split along the active along-edge sub-interval [subAlongMin, subAlongMax]
            // so trimmed iso sub-edges, unshrunk trims, and Modify Range produce an exact full-domain sub-surface.
            NurbsSurface workNurbs = activeNurbs ?? baseNurbs;
            bool ownsWork = disposeActiveNurbs;
            disposeActiveNurbs = false;

            try
            {
                Interval curAlong = workNurbs.Domain(alongDir);
                double splitTol = curAlong.Length * 1e-6;

                if (subAlongMin > curAlong.T0 + splitTol)
                {
                    NurbsSurface? upper = SplitNurbsKeepHalf(workNurbs, alongDir, subAlongMin, keepUpper: true);
                    if (upper is null)
                        return true;
                    if (ownsWork) workNurbs.Dispose();
                    workNurbs = upper;
                    ownsWork = true;
                }

                curAlong = workNurbs.Domain(alongDir);
                splitTol = curAlong.Length * 1e-6;
                if (subAlongMax < curAlong.T1 - splitTol)
                {
                    NurbsSurface? lower = SplitNurbsKeepHalf(workNurbs, alongDir, subAlongMax, keepUpper: false);
                    if (lower is null)
                        return true;
                    if (ownsWork) workNurbs.Dispose();
                    workNurbs = lower;
                    ownsWork = true;
                }

                if (workNurbs.IsRational)
                    return true;

                int alongCount = alongIsU ? workNurbs.Points.CountU : workNurbs.Points.CountV;
                int crossCount = alongIsU ? workNurbs.Points.CountV : workNurbs.Points.CountU;
                int alongDegree = alongIsU ? workNurbs.Degree(0) : workNurbs.Degree(1);
                int crossDegree = alongIsU ? workNurbs.Degree(1) : workNurbs.Degree(0);
                int alongSpans = alongCount - alongDegree;

                if (alongCount < 2 || crossCount < 2 || alongDegree < 1 || crossDegree < 1)
                    return true;

                var alongKnots = alongIsU ? workNurbs.KnotsU : workNurbs.KnotsV;
                var crossKnotsList = alongIsU ? workNurbs.KnotsV : workNurbs.KnotsU;

                // Reject unclamped/periodic NURBS directions before extracting clamped Exact CV rows.
                if (!IsClampedKnotVector(alongKnots, alongDegree, alongCount)
                    || !IsClampedKnotVector(crossKnotsList, crossDegree, crossCount))
                    return true;

                bool isAlongUniform = IsUniformClampedKnotVector(alongKnots, alongDegree, alongCount);
                double[] fullCrossKnots = BuildNormalizedClampedKnots(crossKnotsList, reverse: !crossAtStart);

                BSplineBasis.EvaluateStartDerivativeCoefficients(
                    crossCount, crossDegree, fullCrossKnots,
                    out double c11, out double c21, out double c22,
                    out double c31, out double c32, out double c33);

                var row0 = new Vec3[alongCount];
                var row1 = new Vec3[alongCount];
                Vec3[]? row2 = crossCount >= 3 ? new Vec3[alongCount] : null;
                Vec3[]? row3 = crossCount >= 4 ? new Vec3[alongCount] : null;

                int c0 = crossAtStart ? 0 : crossCount - 1;
                int c1 = crossAtStart ? 1 : crossCount - 2;
                int c2 = crossAtStart ? 2 : crossCount - 3;
                int c3 = crossAtStart ? 3 : crossCount - 4;

                for (int i = 0; i < alongCount; i++)
                {
                    int srcIdx = increasingAlong ? i : (alongCount - 1 - i);
                    row0[i] = ToVec3(GetControlPoint(workNurbs, alongIsU, srcIdx, c0));
                    row1[i] = ToVec3(GetControlPoint(workNurbs, alongIsU, srcIdx, c1));
                    if (row2 is not null)
                        row2[i] = ToVec3(GetControlPoint(workNurbs, alongIsU, srcIdx, c2));
                    if (row3 is not null)
                        row3[i] = ToVec3(GetControlPoint(workNurbs, alongIsU, srcIdx, c3));
                }

                strip = new UntrimmedIsoStrip
                {
                    AlongDegree = alongDegree,
                    AlongSpans = alongSpans,
                    IsAlongUniform = isAlongUniform,
                    CrossC11 = c11,
                    CrossC21 = c21,
                    CrossC22 = c22,
                    CrossC31 = c31,
                    CrossC32 = c32,
                    CrossC33 = c33,
                    Row0 = row0,
                    Row1 = row1,
                    Row2 = row2,
                    Row3 = row3
                };

                return true;
            }
            finally
            {
                if (ownsWork)
                    workNurbs.Dispose();
            }
        }
        catch
        {
            if (disposeActiveNurbs)
                activeNurbs?.Dispose();
            paramSlideCurve?.Dispose();
            paramSlideCurve = null;
            shiftedContactCurve?.Dispose();
            shiftedContactCurve = null;
            trimmedParentSurface?.Dispose();
            trimmedParentSurface = null;
            throw;
        }
    }

    internal static NurbsSurface? SplitNurbsKeepHalf(NurbsSurface source, int direction, double param, bool keepUpper)
    {
        Surface[]? pieces = source.Split(direction, param);
        if (pieces is null || pieces.Length < 2)
        {
            if (pieces is not null)
            {
                foreach (var piece in pieces)
                    piece?.Dispose();
            }
            return null;
        }

        Surface? chosen = null;
        foreach (var piece in pieces)
        {
            if (piece is null) continue;
            double mid = piece.Domain(direction).Mid;
            bool isUpper = mid >= param;
            if (chosen is null && isUpper == keepUpper)
                chosen = piece;
            else
                piece.Dispose();
        }

        if (chosen is null)
            return null;

        NurbsSurface? nurbs = chosen as NurbsSurface ?? chosen.ToNurbsSurface();
        if (!ReferenceEquals(nurbs, chosen))
            chosen.Dispose();
        return nurbs;
    }

    private static ExactBoundaryCurve? TryExtractExactBoundaryCurve(
        Curve activeCurve,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        out NurbsCurve? orientedNaturalCurve)
    {
        orientedNaturalCurve = null;

        Curve? subCurve = null;
        bool disposeSub = false;
        try
        {
            bool hasSubRange = rangeStart > 1e-6 || rangeEnd < 1.0 - 1e-6;
            if (hasSubRange)
            {
                if (!activeCurve.NormalizedLengthParameter(rangeStart, out double t0))
                    t0 = activeCurve.Domain.ParameterAt(rangeStart);
                if (!activeCurve.NormalizedLengthParameter(rangeEnd, out double t1))
                    t1 = activeCurve.Domain.ParameterAt(rangeEnd);

                if (t1 <= t0 + 1e-7)
                    return null;

                subCurve = activeCurve.Trim(t0, t1);
                if (subCurve is null)
                    return null;
                disposeSub = true;
            }
            else
            {
                subCurve = activeCurve;
            }

            NurbsCurve? nurbs = subCurve.ToNurbsCurve();
            if (nurbs is null)
                return null;

            if (nurbs.IsRational || nurbs.Degree < 1 || nurbs.Points.Count < 2)
            {
                nurbs.Dispose();
                return null;
            }

            if (flipDirection)
                nurbs.Reverse();

            int degree = nurbs.Degree;
            int count = nurbs.Points.Count;
            int spans = count - degree;
            bool isUniform = IsUniformClampedCurveKnotVector(nurbs.Knots, degree, count);

            if (!isUniform || spans < 1)
            {
                nurbs.Dispose();
                return null;
            }

            var cps = new Vec3[count];
            for (int i = 0; i < count; i++)
                cps[i] = ToVec3(nurbs.Points[i].Location);

            // Use natural curve parameterization when sampling single-span or uniform non-rational curves
            // so polynomial boundaries match Row0 without arc-length reparameterization distortion.
            orientedNaturalCurve = nurbs;

            return new ExactBoundaryCurve
            {
                Degree = degree,
                Spans = spans,
                IsUniform = true,
                ControlPoints = cps
            };
        }
        finally
        {
            if (disposeSub)
                subCurve?.Dispose();
        }
    }

    private static bool IsUniformClampedCurveKnotVector(
        global::Rhino.Geometry.Collections.NurbsCurveKnotList knots,
        int degree,
        int ctrlCount)
    {
        if (degree < 1 || ctrlCount < degree + 1 || knots.Count < ctrlCount + degree - 1)
            return false;

        double tMin = knots[degree - 1];
        double tMax = knots[ctrlCount - 1];
        double range = tMax - tMin;
        if (range <= 1e-12)
            return false;

        // Strictly verify full end-knot multiplicity (reject unclamped/periodic curves even for single-span).
        double clampTol = range * 1e-6;
        if (System.Math.Abs(knots[0] - tMin) > clampTol
            || System.Math.Abs(knots[knots.Count - 1] - tMax) > clampTol)
            return false;

        int spans = ctrlCount - degree;
        if (spans <= 1)
            return true;

        double expectedStep = range / spans;
        double tol = expectedStep * 1e-4;
        for (int s = 1; s < spans; s++)
        {
            double actual = knots[degree - 1 + s];
            double expected = tMin + s * expectedStep;
            if (System.Math.Abs(actual - expected) > tol)
                return false;
        }

        return true;
    }

    private static double EstimateCrossCurvatureRate(
        Surface surface,
        bool orientationReversed,
        Point3d edgePt,
        Vector3d outwardE2,
        double kappaAtEdge,
        double stepEps)
    {
        // Step slightly INWARD (-outwardE2) onto the parent surface to estimate dKappa/ds moving outward.
        Point3d inwardPt = edgePt - outwardE2 * stepEps;
        if (!surface.ClosestPoint(inwardPt, out double uIn, out double vIn))
            return 0.0;

        if (!surface.Evaluate(uIn, vIn, 2, out Point3d pIn, out Vector3d[] dIn) || dIn.Length < 5)
            return 0.0;

        double dist = pIn.DistanceTo(edgePt);
        if (dist < 1e-7)
            return 0.0;

        Vector3d nrm = Vector3d.CrossProduct(dIn[0], dIn[1]);
        if (!nrm.Unitize()) return 0.0;
        if (orientationReversed) nrm.Reverse();

        Vector3d e2In = outwardE2 - nrm * Vector3d.Multiply(outwardE2, nrm);
        if (!e2In.Unitize()) return 0.0;
        Vector3d e1In = Vector3d.CrossProduct(e2In, nrm);
        if (!e1In.Unitize()) return 0.0;

        ComputeSecondFundamentalForm(dIn[0], dIn[1], dIn[2], dIn[3], dIn[4], nrm, e1In, e2In,
            out _, out _, out double kappaIn);

        return (kappaAtEdge - kappaIn) / dist;
    }

    private static Point3d GetControlPoint(NurbsSurface srf, bool alongIsU, int alongIdx, int crossIdx)
    {
        return alongIsU
            ? srf.Points.GetControlPoint(alongIdx, crossIdx).Location
            : srf.Points.GetControlPoint(crossIdx, alongIdx).Location;
    }

    private static bool IsClampedKnotVector(
        global::Rhino.Geometry.Collections.NurbsSurfaceKnotList knots,
        int degree,
        int ctrlCount)
    {
        if (degree < 1 || ctrlCount < degree + 1 || knots.Count < ctrlCount + degree - 1)
            return false;

        double tMin = knots[degree - 1];
        double tMax = knots[ctrlCount - 1];
        double range = tMax - tMin;
        if (range <= 1e-12)
            return false;

        double clampTol = range * 1e-6;
        return System.Math.Abs(knots[0] - tMin) <= clampTol
            && System.Math.Abs(knots[knots.Count - 1] - tMax) <= clampTol;
    }

    private static bool IsUniformClampedKnotVector(
        global::Rhino.Geometry.Collections.NurbsSurfaceKnotList knots,
        int degree,
        int ctrlCount)
    {
        if (!IsClampedKnotVector(knots, degree, ctrlCount))
            return false;

        int spans = ctrlCount - degree;
        if (spans <= 1)
            return true;

        double tMin = knots[degree - 1];
        double tMax = knots[ctrlCount - 1];
        double range = tMax - tMin;
        double expectedStep = range / spans;
        double tol = expectedStep * 1e-4;
        for (int s = 1; s < spans; s++)
        {
            double actual = knots[degree - 1 + s];
            double expected = tMin + s * expectedStep;
            if (System.Math.Abs(actual - expected) > tol)
                return false;
        }

        return true;
    }

    private static double[] BuildNormalizedClampedKnots(
        global::Rhino.Geometry.Collections.NurbsSurfaceKnotList openNurbsKnots,
        bool reverse)
    {
        int n = openNurbsKnots.Count;
        var full = new double[n + 2];
        full[0] = openNurbsKnots[0];
        for (int i = 0; i < n; i++)
            full[i + 1] = openNurbsKnots[i];
        full[n + 1] = openNurbsKnots[n - 1];

        double tMin = full[0];
        double tMax = full[^1];
        double invRange = (tMax - tMin) > 1e-14 ? 1.0 / (tMax - tMin) : 1.0;

        var norm = new double[full.Length];
        if (!reverse)
        {
            for (int i = 0; i < full.Length; i++)
                norm[i] = (full[i] - tMin) * invRange;
        }
        else
        {
            for (int i = 0; i < full.Length; i++)
                norm[i] = 1.0 - (full[full.Length - 1 - i] - tMin) * invRange;
        }

        return norm;
    }

    public static EdgeBoundaryInput SampleFreeCurve(
        Curve curve,
        double rangeStart,
        double rangeEnd,
        bool flipDirection,
        int sampleCount = 33)
    {
        double r0 = System.Math.Clamp(rangeStart, 0.0, 1.0 - 1e-5);
        double r1 = System.Math.Clamp(rangeEnd, r0 + 1e-5, 1.0);

        ExactBoundaryCurve? exactCurve = TryExtractExactBoundaryCurve(curve, r0, r1, flipDirection, out NurbsCurve? naturalCurve);
        try
        {
            var samples = new EdgeSample[sampleCount];
            for (int i = 0; i < sampleCount; i++)
            {
                double uNorm = (double)i / (sampleCount - 1);
                Point3d pt;
                Vector3d tan;

                if (naturalCurve is not null)
                {
                    double tNat = naturalCurve.Domain.ParameterAt(uNorm);
                    pt = naturalCurve.PointAt(tNat);
                    tan = naturalCurve.TangentAt(tNat);
                    tan.Unitize();
                }
                else
                {
                    double frac = flipDirection
                        ? r1 - uNorm * (r1 - r0)
                        : r0 + uNorm * (r1 - r0);

                    if (!curve.NormalizedLengthParameter(frac, out double t))
                        t = curve.Domain.ParameterAt(frac);

                    pt = curve.PointAt(t);
                    tan = curve.TangentAt(t);
                    if (flipDirection) tan.Reverse();
                    tan.Unitize();
                }

                samples[i] = new EdgeSample(
                    NormalizedU: uNorm,
                    Position: ToVec3(pt),
                    EdgeTangent: ToVec3(tan),
                    CrossTangent: Vec3.YAxis,
                    SurfaceNormal: Vec3.ZAxis,
                    KappaEE: 0.0,
                    KappaEC: 0.0,
                    KappaCC: 0.0,
                    HasSurface: false);
            }

            samples = SmoothNonIsoEdgeSamples(samples, iterations: 2);

            return new EdgeBoundaryInput
            {
                Samples = samples,
                ExactCurve = exactCurve
            };
        }
        finally
        {
            naturalCurve?.Dispose();
        }
    }

    public static bool ShouldAutoFlipSide2(
        RhinoDoc doc,
        Guid obj1Id, int edge1Index,
        Guid obj2Id, int edge2Index)
    {
        using Curve? c1 = ExtractEdgeCurve(doc, obj1Id, edge1Index);
        using Curve? c2 = ExtractEdgeCurve(doc, obj2Id, edge2Index);
        if (c1 is null || c2 is null)
            return false;

        return ShouldAutoFlipCurves(c1, c2);
    }

    internal static bool ShouldAutoFlipCurves(Curve c1, Curve c2)
    {
        double len1 = System.Math.Max(c1.GetLength(), 1e-6);
        double len2 = System.Math.Max(c2.GetLength(), 1e-6);
        double tol1 = System.Math.Max(1e-4, len1 * 1e-4);
        double tol2 = System.Math.Max(1e-4, len2 * 1e-4);

        bool closed1 = c1.IsClosed || c1.PointAtStart.DistanceTo(c1.PointAtEnd) <= tol1;
        bool closed2 = c2.IsClosed || c2.PointAtStart.DistanceTo(c2.PointAtEnd) <= tol2;

        if (closed1 || closed2)
        {
            // For closed curves, Start == End so endpoint distances are equal; align via start tangents.
            Vector3d t1;
            Vector3d t2;
            if (closed1 && !closed2)
            {
                t2 = c2.TangentAtStart;
                t1 = c1.ClosestPoint(c2.PointAtStart, out double tNear1)
                    ? c1.TangentAt(tNear1)
                    : c1.TangentAtStart;
            }
            else
            {
                t1 = c1.TangentAtStart;
                t2 = c2.ClosestPoint(c1.PointAtStart, out double tNear2)
                    ? c2.TangentAt(tNear2)
                    : c2.TangentAtStart;
            }

            if (t1.Unitize() && t2.Unitize())
                return Vector3d.Multiply(t1, t2) < 0.0;

            return false;
        }

        double directDist = c1.PointAtStart.DistanceTo(c2.PointAtStart) + c1.PointAtEnd.DistanceTo(c2.PointAtEnd);
        double flippedDist = c1.PointAtStart.DistanceTo(c2.PointAtEnd) + c1.PointAtEnd.DistanceTo(c2.PointAtStart);
        return flippedDist < directDist;
    }

    private static Curve? ExtractEdgeCurve(RhinoDoc doc, Guid objId, int edgeIndex)
    {
        var obj = doc.Objects.FindId(objId);
        if (obj is null) return null;

        if (edgeIndex >= 0 && TryResolveBrep(obj.Geometry, out Brep? brep, out bool ownsBrep) && brep is not null)
        {
            try
            {
                if (edgeIndex < brep.Edges.Count)
                    return brep.Edges[edgeIndex].DuplicateCurve();
            }
            finally
            {
                if (ownsBrep)
                    brep.Dispose();
            }
        }

        if (obj.Geometry is Curve c)
            return c.DuplicateCurve();

        return null;
    }

    internal static BrepTrim? ResolveTrim(Brep brep, BrepEdge edge, int preferredFaceIndex)
    {
        BrepTrim? fallback = null;
        foreach (int trimIdx in edge.TrimIndices())
        {
            var trim = brep.Trims[trimIdx];
            if (trim.Face is null || trim.TrimType == BrepTrimType.Seam)
                continue;

            if (preferredFaceIndex >= 0 && trim.Face.FaceIndex == preferredFaceIndex)
                return trim;

            fallback ??= trim;
        }
        return fallback;
    }

    /// <summary>
    /// Determines ONE consistent outward sign (+1 or -1 relative to crossCand = faceNormal x e1)
    /// across the entire edge by voting over strictly interior samples far away from trimmed corner vertices.
    /// Prevents acute trimmed corners from flipping e2 by 180 deg at u=0 or u=1!
    /// </summary>
    private static double ResolveConsistentOutwardSign(
        BrepFace face,
        Point3d[] pts,
        Vector3d[] crossCands,
        double probeEps)
    {
        int n = pts.Length;
        int iLo = System.Math.Max(1, n / 6);
        int iHi = System.Math.Min(n - 2, n - 1 - n / 6);
        if (iLo > iHi)
        {
            iLo = 0;
            iHi = n - 1;
        }

        int posVotes = 0;
        int negVotes = 0;

        for (int i = iLo; i <= iHi; i++)
        {
            Point3d posProbe = pts[i] + crossCands[i] * probeEps;
            Point3d negProbe = pts[i] - crossCands[i] * probeEps;

            bool posInterior = face.ClosestPoint(posProbe, out double uPos, out double vPos)
                && face.IsPointOnFace(uPos, vPos) == PointFaceRelation.Interior;
            bool negInterior = face.ClosestPoint(negProbe, out double uNeg, out double vNeg)
                && face.IsPointOnFace(uNeg, vNeg) == PointFaceRelation.Interior;

            if (negInterior && !posInterior)
                posVotes++;
            else if (posInterior && !negInterior)
                negVotes++;
        }

        if (posVotes != negVotes)
            return posVotes > negVotes ? 1.0 : -1.0;

        // Fallback at edge midpoint if probes were completely symmetric.
        int mid = n / 2;
        Point3d faceCenter = face.GetBoundingBox(true).Center;
        Vector3d awayFromCenter = pts[mid] - faceCenter;
        return Vector3d.Multiply(crossCands[mid], awayFromCenter) >= 0.0 ? 1.0 : -1.0;
    }

    private static Vector3d ResolveOutwardCrossTangent(
        BrepFace face,
        Point3d edgePoint,
        Vector3d candidate,
        double probeEps)
    {
        Point3d posProbe = edgePoint + candidate * probeEps;
        Point3d negProbe = edgePoint - candidate * probeEps;

        bool posInterior = face.ClosestPoint(posProbe, out double uPos, out double vPos)
            && face.IsPointOnFace(uPos, vPos) == PointFaceRelation.Interior;
        bool negInterior = face.ClosestPoint(negProbe, out double uNeg, out double vNeg)
            && face.IsPointOnFace(uNeg, vNeg) == PointFaceRelation.Interior;

        if (negInterior && !posInterior)
            return candidate;
        if (posInterior && !negInterior)
            return -candidate;

        Point3d faceCenter = face.GetBoundingBox(true).Center;
        Vector3d awayFromCenter = edgePoint - faceCenter;
        return Vector3d.Multiply(candidate, awayFromCenter) >= 0.0 ? candidate : -candidate;
    }

    private static void ComputeSecondFundamentalForm(
        Vector3d su, Vector3d sv,
        Vector3d suu, Vector3d suv, Vector3d svv,
        Vector3d unitNormal,
        Vector3d e1, Vector3d e2,
        out double kappaEE,
        out double kappaEC,
        out double kappaCC)
    {
        double E = Vector3d.Multiply(su, su);
        double F = Vector3d.Multiply(su, sv);
        double G = Vector3d.Multiply(sv, sv);
        double det = E * G - F * F;

        if (System.Math.Abs(det) < 1e-14)
        {
            kappaEE = 0.0;
            kappaEC = 0.0;
            kappaCC = 0.0;
            return;
        }

        double invDet = 1.0 / det;

        double e1Su = Vector3d.Multiply(e1, su);
        double e1Sv = Vector3d.Multiply(e1, sv);
        double a1 = (G * e1Su - F * e1Sv) * invDet;
        double b1 = (E * e1Sv - F * e1Su) * invDet;

        double e2Su = Vector3d.Multiply(e2, su);
        double e2Sv = Vector3d.Multiply(e2, sv);
        double a2 = (G * e2Su - F * e2Sv) * invDet;
        double b2 = (E * e2Sv - F * e2Su) * invDet;

        double L = Vector3d.Multiply(suu, unitNormal);
        double M = Vector3d.Multiply(suv, unitNormal);
        double N = Vector3d.Multiply(svv, unitNormal);

        kappaEE = L * a1 * a1 + 2.0 * M * a1 * b1 + N * b1 * b1;
        kappaEC = L * a1 * a2 + M * (a1 * b2 + a2 * b1) + N * b1 * b2;
        kappaCC = L * a2 * a2 + 2.0 * M * a2 * b2 + N * b2 * b2;
    }

    private static Vec3? FindAdjacentSideEdgeOutwardTangent(
        Brep brep,
        BrepFace face,
        int currentEdgeIndex,
        BrepVertex? vertex)
    {
        if (vertex is null || currentEdgeIndex < 0 || currentEdgeIndex >= brep.Edges.Count)
            return null;

        var currentEdge = brep.Edges[currentEdgeIndex];
        Vector3d currentEdgeTan;
        if (currentEdge.StartVertex?.VertexIndex == vertex.VertexIndex)
            currentEdgeTan = currentEdge.TangentAtStart;
        else if (currentEdge.EndVertex?.VertexIndex == vertex.VertexIndex)
            currentEdgeTan = currentEdge.TangentAtEnd;
        else
            return null;

        if (!currentEdgeTan.Unitize())
            return null;

        // Require any candidate side/seam edge to cross the boundary edge by at least 25 degrees
        // (sin(25 deg) ~= 0.4226). This rejects split/continuous collinear boundary edges on trimmed
        // surfaces so Edge Align never shoots sideways along the boundary and cleanly falls back to Default (Iso).
        const double minCrossSin = 0.42261826174069944;
        double bestCrossSin = minCrossSin;
        Vector3d? bestTan = null;

        foreach (int adjEdgeIdx in vertex.EdgeIndices())
        {
            if (adjEdgeIdx == currentEdgeIndex)
                continue;

            var adjEdge = brep.Edges[adjEdgeIdx];
            bool belongsToFace = false;
            foreach (int tIdx in adjEdge.TrimIndices())
            {
                if (brep.Trims[tIdx].Face?.FaceIndex == face.FaceIndex)
                {
                    belongsToFace = true;
                    break;
                }
            }
            if (!belongsToFace)
                continue;

            Vector3d tan;
            if (adjEdge.StartVertex?.VertexIndex == vertex.VertexIndex)
                tan = -adjEdge.TangentAtStart;
            else if (adjEdge.EndVertex?.VertexIndex == vertex.VertexIndex)
                tan = adjEdge.TangentAtEnd;
            else
                continue;

            if (!tan.Unitize())
                continue;

            double crossSin = Vector3d.CrossProduct(currentEdgeTan, tan).Length;
            if (crossSin >= bestCrossSin)
            {
                bestCrossSin = crossSin;
                bestTan = tan;
            }
        }

        return bestTan.HasValue ? ToVec3(bestTan.Value) : null;
    }

    internal static Vec3? FindCosEndpointAdjacentBoundaryTangent(
        BrepFace face,
        EdgeSample endpointSample,
        double totalLength)
    {
        Point3d pt = ToPoint3d(endpointSample.Position);
        Vector3d crossTan = ToVector3d(endpointSample.CrossTangent);
        Vector3d normal = ToVector3d(endpointSample.SurfaceNormal);
        if (!pt.IsValid || !crossTan.Unitize() || !normal.Unitize())
            return null;

        // Require crossing angle >= 15 deg against the COS edge direction (cos >= sin(15 deg) = 0.2588),
        // matching EdgeAligner.MaxTiltRadians = 75 deg.
        const double minCrossCos = 0.25881904510252074;
        double snapTol = System.Math.Clamp(totalLength * 0.005, 2e-3, 0.05);
        double vertexTieTol = System.Math.Max(1e-3, snapTol * 0.1);

        var seenEdges = new HashSet<int>();
        var candidates = new List<(double Dist, double CrossCos, Vector3d Tan)>();

        foreach (BrepLoop loop in face.Loops)
        {
            foreach (BrepTrim trim in loop.Trims)
            {
                if (trim.TrimType == BrepTrimType.Seam || trim.TrimType == BrepTrimType.Singular)
                    continue;

                BrepEdge? edge = trim.Edge;
                if (edge is null || !seenEdges.Add(edge.EdgeIndex))
                    continue;

                if (!edge.ClosestPoint(pt, out double t))
                    continue;

                Point3d edgePt = edge.PointAt(t);
                double dist = edgePt.DistanceTo(pt);
                if (dist > snapTol)
                    continue;

                Vector3d tan = edge.TangentAt(t);
                tan -= normal * Vector3d.Multiply(tan, normal);
                if (!tan.Unitize())
                    continue;

                if (Vector3d.Multiply(tan, crossTan) < 0.0)
                    tan = -tan;

                double crossCos = Vector3d.Multiply(tan, crossTan);
                if (crossCos < minCrossCos)
                    continue;

                candidates.Add((dist, crossCos, tan));
            }
        }

        if (candidates.Count == 0)
            return null;

        double minDist = double.MaxValue;
        for (int i = 0; i < candidates.Count; i++)
        {
            if (candidates[i].Dist < minDist)
                minDist = candidates[i].Dist;
        }

        double bestCrossCos = -1.0;
        Vector3d bestTan = Vector3d.Unset;
        for (int i = 0; i < candidates.Count; i++)
        {
            var c = candidates[i];
            if (c.Dist <= minDist + vertexTieTol && c.CrossCos > bestCrossCos)
            {
                bestCrossCos = c.CrossCos;
                bestTan = c.Tan;
            }
        }

        return bestTan.IsValid ? ToVec3(bestTan) : null;
    }

    internal static Curve BuildExtendedOrientedCurvePublic(
        Curve source,
        bool flipDirection,
        Point3d? extendStartTarget,
        Point3d? extendEndTarget)
        => BuildExtendedOrientedCurve(source, flipDirection, extendStartTarget, extendEndTarget);

    internal static bool TryResolveTrimOutwardDirection(
        Brep brep,
        BrepEdge edge,
        BrepFace face,
        double uSrf,
        double vSrf,
        Vector3d su,
        Vector3d sv,
        out Vector3d outward3D)
    {
        outward3D = Vector3d.Unset;
        var uvPt = new Point3d(uSrf, vSrf, 0.0);
        BrepTrim? bestTrim = null;
        double bestParam = 0.0;
        double bestDist = double.MaxValue;

        foreach (int tIdx in edge.TrimIndices())
        {
            if (tIdx < 0 || tIdx >= brep.Trims.Count)
                continue;
            var trim = brep.Trims[tIdx];
            if (trim.Face is null || trim.Face.FaceIndex != face.FaceIndex)
                continue;
            if (trim.TrimType == BrepTrimType.Seam || trim.TrimType == BrepTrimType.Singular)
                continue;
            if (!trim.ClosestPoint(uvPt, out double t))
                continue;

            double d = trim.PointAt(t).DistanceTo(uvPt);
            if (d < bestDist)
            {
                bestDist = d;
                bestTrim = trim;
                bestParam = t;
            }
        }

        if (bestTrim is null)
            return false;

        Vector3d uvTan = bestTrim.TangentAt(bestParam);
        if (uvTan.Length <= 1e-12)
            return false;

        // OpenNURBS UV loops keep the active face interior on the left (-dv, +du),
        // so outward across the boundary is (+dv, -du) -> su * dv - sv * du regardless of OrientationIsReversed.
        Vector3d cand = su * uvTan.Y - sv * uvTan.X;
        if (!cand.Unitize())
            return false;

        outward3D = cand;
        return true;
    }

    internal static Vector3d ResolveOutwardCrossTangentPublic(
        BrepFace face, Point3d edgePoint, Vector3d candidate, double probeEps)
        => ResolveOutwardCrossTangent(face, edgePoint, candidate, probeEps);

    internal static void ComputeSecondFundamentalFormPublic(
        Vector3d su, Vector3d sv, Vector3d suu, Vector3d suv, Vector3d svv,
        Vector3d unitNormal, Vector3d e1, Vector3d e2,
        out double kappaEE, out double kappaEC, out double kappaCC)
        => ComputeSecondFundamentalForm(su, sv, suu, suv, svv, unitNormal, e1, e2, out kappaEE, out kappaEC, out kappaCC);

    internal static double EstimateCrossCurvatureRatePublic(
        Surface surface, Vector3d orientedNormal, Point3d edgePt, Vector3d outwardE2, double kappaAtEdge, double stepEps)
    {
        Point3d inwardPt = edgePt - outwardE2 * stepEps;
        if (!surface.ClosestPoint(inwardPt, out double uIn, out double vIn))
            return 0.0;
        if (!surface.Evaluate(uIn, vIn, 2, out Point3d pIn, out Vector3d[] dIn) || dIn.Length < 5)
            return 0.0;

        double dist = pIn.DistanceTo(edgePt);
        if (dist < 1e-7) return 0.0;

        Vector3d nrm = Vector3d.CrossProduct(dIn[0], dIn[1]);
        if (!nrm.Unitize()) return 0.0;
        if (Vector3d.Multiply(nrm, orientedNormal) < 0.0) nrm.Reverse();

        Vector3d e2In = outwardE2 - nrm * Vector3d.Multiply(outwardE2, nrm);
        if (!e2In.Unitize()) return 0.0;
        Vector3d e1In = Vector3d.CrossProduct(e2In, nrm);
        if (!e1In.Unitize()) return 0.0;

        ComputeSecondFundamentalForm(dIn[0], dIn[1], dIn[2], dIn[3], dIn[4], nrm, e1In, e2In,
            out _, out _, out double kappaIn);
        return (kappaAtEdge - kappaIn) / dist;
    }

    internal static Vec3? FindAdjacentTangentAtEnd(GeometryBase geom, int edgeIndex, int faceIndex, bool useEdgeEndVertex)
    {
        if (edgeIndex < 0 || !TryResolveBrep(geom, out Brep? brep, out bool ownsBrep) || brep is null)
            return null;

        try
        {
            if (edgeIndex >= brep.Edges.Count)
                return null;

            var edge = brep.Edges[edgeIndex];
            var trim = ResolveTrim(brep, edge, faceIndex);
            if (trim?.Face is null) return null;

            var vertex = useEdgeEndVertex ? edge.EndVertex : edge.StartVertex;
            return FindAdjacentSideEdgeOutwardTangent(brep, trim.Face, edgeIndex, vertex);
        }
        finally
        {
            if (ownsBrep)
                brep.Dispose();
        }
    }

    /// <summary>
    /// Applies endpoint-preserving (0.25, 0.50, 0.25) differential-field smoothing to non-iso
    /// boundary samples (COS, trimmed edges, polycurves) to damp G1/C0 seam spikes before solving
    /// while keeping <see cref="EdgeSample.Position"/> and endpoints exact.
    /// </summary>
    internal static EdgeSample[] SmoothNonIsoEdgeSamples(EdgeSample[] samples, int iterations = 2)
    {
        int n = samples.Length;
        if (n < 3 || iterations <= 0)
            return samples;

        var curr = (EdgeSample[])samples.Clone();
        var next = new EdgeSample[n];

        for (int iter = 0; iter < iterations; iter++)
        {
            next[0] = curr[0];
            next[n - 1] = curr[n - 1];

            for (int i = 1; i < n - 1; i++)
            {
                EdgeSample prevS = curr[i - 1];
                EdgeSample midS = curr[i];
                EdgeSample nextS = curr[i + 1];

                Vec3 etRaw = prevS.EdgeTangent * 0.25 + midS.EdgeTangent * 0.50 + nextS.EdgeTangent * 0.25;

                if (midS.HasSurface && prevS.HasSurface && nextS.HasSurface)
                {
                    Vec3 nRaw = prevS.SurfaceNormal * 0.25 + midS.SurfaceNormal * 0.50 + nextS.SurfaceNormal * 0.25;
                    Vec3 nUnit = NormalizeOrFallback(nRaw, midS.SurfaceNormal);

                    Vec3 etProj = etRaw - nUnit * Vec3.Dot(etRaw, nUnit);
                    Vec3 etUnit = NormalizeOrFallback(etProj, midS.EdgeTangent);

                    Vec3 ctRaw = prevS.CrossTangent * 0.25 + midS.CrossTangent * 0.50 + nextS.CrossTangent * 0.25;
                    Vec3 ctProj = ctRaw - nUnit * Vec3.Dot(ctRaw, nUnit);
                    Vec3 ctOrtho = ctProj - etUnit * Vec3.Dot(ctProj, etUnit);
                    Vec3 ctUnit = ctOrtho.Length > 1e-9
                        ? ctOrtho / ctOrtho.Length
                        : NormalizeOrFallback(ctProj, midS.CrossTangent);
                    if (Vec3.Dot(ctUnit, midS.CrossTangent) < 0.0)
                        ctUnit = -ctUnit;

                    double kEE = 0.25 * prevS.KappaEE + 0.50 * midS.KappaEE + 0.25 * nextS.KappaEE;
                    double kEC = 0.25 * prevS.KappaEC + 0.50 * midS.KappaEC + 0.25 * nextS.KappaEC;
                    double kCC = 0.25 * prevS.KappaCC + 0.50 * midS.KappaCC + 0.25 * nextS.KappaCC;
                    double kRate = 0.25 * prevS.CrossCurvatureRate + 0.50 * midS.CrossCurvatureRate + 0.25 * nextS.CrossCurvatureRate;

                    next[i] = midS with
                    {
                        EdgeTangent = etUnit,
                        CrossTangent = ctUnit,
                        SurfaceNormal = nUnit,
                        KappaEE = kEE,
                        KappaEC = kEC,
                        KappaCC = kCC,
                        CrossCurvatureRate = kRate
                    };
                }
                else
                {
                    Vec3 etUnit = NormalizeOrFallback(etRaw, midS.EdgeTangent);
                    next[i] = midS with { EdgeTangent = etUnit };
                }
            }

            (curr, next) = (next, curr);
        }

        return curr;
    }

    private static Vec3 NormalizeOrFallback(Vec3 v, Vec3 fallback)
    {
        double len = v.Length;
        return len > 1e-9 && double.IsFinite(len) ? v / len : fallback;
    }

    public static Vec3 ToVec3(Point3d p) => new(p.X, p.Y, p.Z);
    public static Vec3 ToVec3(Vector3d v) => new(v.X, v.Y, v.Z);
    public static Point3d ToPoint3d(Vec3 v) => new(v.X, v.Y, v.Z);
    public static Vector3d ToVector3d(Vec3 v) => new(v.X, v.Y, v.Z);
}
