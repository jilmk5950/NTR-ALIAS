using System;
using System.Collections.Generic;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Result of offsetting a curve across its supporting <see cref="BrepFace"/> to build
/// the Accelerated Surface offset boundary curve, 1-to-1 differential geometry stations, self-intersection
/// diagnostics, and parent face trim metadata.
/// </summary>
public sealed class SurfaceOffsetResult : IDisposable
{
    public required Curve OffsetCurve { get; init; }
    public required EdgeSample[] OffsetSamples { get; init; }
    public required EdgeSample[] InputSamples { get; init; }
    public required Point2d[] OffsetUVPoints { get; init; }
    public bool CanFlipLengthSide { get; init; }
    public bool HasSelfIntersection { get; init; }
    public Curve? SelfIntersectionIndicatorCurve { get; init; }
    public bool HasFaceBoundaryOverflow { get; init; }
    public Vec3? StartAlignedDirection { get; init; }
    public Vec3? EndAlignedDirection { get; init; }
    public ParentTrimEntry? ParentTrim { get; init; }

    public void Dispose()
    {
        OffsetCurve?.Dispose();
        SelfIntersectionIndicatorCurve?.Dispose();
        ParentTrim?.Dispose();
    }
}

/// <summary>
/// Computes smooth offset curves on a parent <see cref="BrepFace"/> using RhinoCommon native
/// <see cref="Curve.OffsetOnSurface(Surface, double, double)"/> with a pure geodesic marching
/// fallback, curve-level EdgeAlign intersection trimming, and uniform arc-length re-sampling.
/// </summary>
public static class SurfaceOffsetCurveSolver
{
    public static bool TryComputeOffset(
        Brep brep,
        BrepFace face,
        Guid parentObjectId,
        int segmentIndex,
        int originalEdgeIndex,
        Curve inputCurve,
        double length,
        AcceleratedFlowMode startFlow,
        AcceleratedFlowMode endFlow,
        int sampleCount,
        bool isClosedLoop,
        out SurfaceOffsetResult? result,
        out string? errorMessage,
        bool flipSideHint = false,
        bool allowStartEdgeAlign = true,
        bool allowEndEdgeAlign = true,
        Vector3d? referenceMarchDir = null)
    {
        result = null;
        errorMessage = null;

        if (brep is null || face is null || inputCurve is null)
        {
            errorMessage = "Parent Brep, BrepFace, and input curve are required.";
            return false;
        }

        double curveLen = inputCurve.GetLength();
        if (!double.IsFinite(curveLen) || curveLen <= 1e-6)
        {
            errorMessage = "Input curve length is too small to compute a surface offset.";
            return false;
        }

        int n = System.Math.Max(sampleCount, isClosedLoop ? 25 : 17);
        Surface evalSurface = face.UnderlyingSurface();
        if (evalSurface is null)
        {
            errorMessage = "Supporting face has no valid underlying surface.";
            return false;
        }

        // 0. Sample input curve stations on the supporting surface.
        var inPts = new Point3d[n];
        var inUVs = new Point2d[n];
        var inE1 = new Vector3d[n];
        var inNorm = new Vector3d[n];
        var inCrossCand = new Vector3d[n];
        var inSu = new Vector3d[n];
        var inSv = new Vector3d[n];
        var inSuu = new Vector3d[n];
        var inSuv = new Vector3d[n];
        var inSvv = new Vector3d[n];

        for (int i = 0; i < n; i++)
        {
            double uNorm = (double)i / (n - 1);
            if (!inputCurve.NormalizedLengthParameter(uNorm, out double tCrv))
                tCrv = inputCurve.Domain.ParameterAt(uNorm);

            Point3d rawPt = inputCurve.PointAt(tCrv);
            Vector3d rawTan = inputCurve.TangentAt(tCrv);
            if (!rawTan.Unitize())
                rawTan = Vector3d.XAxis;

            if (!evalSurface.ClosestPoint(rawPt, out double uSrf, out double vSrf) ||
                !evalSurface.Evaluate(uSrf, vSrf, 2, out Point3d srfPt, out Vector3d[] ders) ||
                ders.Length < 5)
            {
                errorMessage = "Failed to evaluate supporting surface along the input curve.";
                return false;
            }

            Vector3d su = ders[0];
            Vector3d sv = ders[1];
            Vector3d nrm = Vector3d.CrossProduct(su, sv);
            if (!nrm.Unitize())
            {
                nrm = evalSurface.NormalAt(uSrf, vSrf);
                if (!nrm.Unitize())
                    nrm = Vector3d.ZAxis;
            }

            if (face.OrientationIsReversed)
                nrm.Reverse();

            Vector3d e1 = rawTan - nrm * Vector3d.Multiply(rawTan, nrm);
            if (!e1.Unitize())
                e1 = rawTan;

            Vector3d crossCand = Vector3d.CrossProduct(nrm, e1);
            if (!crossCand.Unitize())
                crossCand = Vector3d.YAxis;

            inPts[i] = srfPt;
            inUVs[i] = new Point2d(uSrf, vSrf);
            inE1[i] = e1;
            inNorm[i] = nrm;
            inCrossCand[i] = crossCand;
            inSu[i] = su;
            inSv[i] = sv;
            inSuu[i] = ders[2];
            inSuv[i] = ders[3];
            inSvv[i] = ders[4];
        }

        // Enforce consistent normal and cross-candidate orientation across stations.
        for (int i = 1; i < n; i++)
        {
            if (Vector3d.Multiply(inNorm[i], inNorm[i - 1]) < 0.0)
                inNorm[i].Reverse();
            if (Vector3d.Multiply(inCrossCand[i], inCrossCand[i - 1]) < 0.0)
                inCrossCand[i].Reverse();
        }

        // Determine whether Length can flip sides (probe small epsilon on both sides at midpoint).
        double probeEps = System.Math.Min(0.01 * curveLen, 0.05);
        if (probeEps < 1e-4)
            probeEps = System.Math.Max(curveLen * 0.01, 1e-5);

        int midIdx = n / 2;
        bool plusInterior = IsPointInteriorOnFace(face, inPts[midIdx] + inCrossCand[midIdx] * probeEps);
        bool minusInterior = IsPointInteriorOnFace(face, inPts[midIdx] - inCrossCand[midIdx] * probeEps);

        bool hasRefDir = referenceMarchDir.HasValue && referenceMarchDir.Value.IsValid && referenceMarchDir.Value.SquareLength > 1e-12;
        bool canFlipLengthSide;
        double baseSideSign;
        if (plusInterior && minusInterior)
        {
            // Interior COS or isoparm: allow flipping side when Length < 0.
            canFlipLengthSide = true;
            if (hasRefDir)
                baseSideSign = Vector3d.Multiply(inCrossCand[0], referenceMarchDir!.Value) >= 0.0 ? 1.0 : -1.0;
            else
                baseSideSign = flipSideHint ? -1.0 : 1.0;
        }
        else if (plusInterior != minusInterior)
        {
            // Outer boundary edge or boundary COS: lock march strictly inward.
            canFlipLengthSide = false;
            baseSideSign = plusInterior ? 1.0 : -1.0;
        }
        else
        {
            // Fallback for narrow/degenerate trims: march toward face bounding-box center.
            canFlipLengthSide = false;
            if (hasRefDir)
            {
                baseSideSign = Vector3d.Multiply(inCrossCand[0], referenceMarchDir!.Value) >= 0.0 ? 1.0 : -1.0;
            }
            else
            {
                Point3d faceCenter = face.GetBoundingBox(true).Center;
                baseSideSign = Vector3d.Multiply(inCrossCand[midIdx], faceCenter - inPts[midIdx]) >= 0.0 ? 1.0 : -1.0;
            }
        }

        double lengthSign = canFlipLengthSide && length < 0.0 ? -1.0 : 1.0;
        double marchSign = baseSideSign * lengthSign;
        double absLength = System.Math.Max(System.Math.Abs(length), 1e-4);

        var marchDir = new Vector3d[n];
        for (int i = 0; i < n; i++)
        {
            marchDir[i] = inCrossCand[i] * marchSign;
            marchDir[i].Unitize();
        }

        // Step 1: Smooth Base Offset Curve on underlying untrimmed Surface (native-first, face fallback, geodesic last resort).
        bool hasOverflow = false;
        Curve? baseOffsetCurve = ComputeBaseOffsetCurve(
            inputCurve, evalSurface, face, inPts, inUVs, inE1, marchDir,
            absLength, curveLen, isClosedLoop, out bool fallbackOverflow);
        if (fallbackOverflow)
            hasOverflow = true;

        if (baseOffsetCurve is null)
        {
            errorMessage = "Failed to compute base offset curve on the supporting surface.";
            return false;
        }

        // Step 2: Clean curve-level StartFlow / EndFlow handling against the parent face's outer boundary loop.
        // - Default (Connect): extend/trim offset curve to outer boundary loop, leave aligned dir null (straight chord connection).
        // - EdgeAlign: extend/trim offset curve to outer boundary loop AND align departure direction only when hitting the directly adjacent edge.
        // - Perpendicular: leave baseOffsetCurve untouched (strict 90-deg departure in Core solver).
        Curve finalOffsetCurve = baseOffsetCurve;
        Vec3? startAligned = null;
        Vec3? endAligned = null;

        if (!isClosedLoop)
        {
            double snapTol = System.Math.Clamp(curveLen * 0.005, 2e-3, 0.05);
            double extLen = System.Math.Max(absLength * 2.5, curveLen * 0.75);
            double intersectTol = System.Math.Max(curveLen * 1e-3, 0.05);

            if (startFlow != AcceleratedFlowMode.Perpendicular && allowStartEdgeAlign)
            {
                bool hasDirectStartAdj = TryFindAdjacentOuterEdge(
                    face, originalEdgeIndex, inPts[0], marchDir[0], inNorm[0], snapTol,
                    out BrepEdge? directStartAdjEdge, out _, out Vector3d sAdjTan,
                    requireNaturalIso: false);

                Curve? trimmed = TryExtendOrTrimToOuterBoundary(
                    finalOffsetCurve, evalSurface, face, originalEdgeIndex, isStart: true,
                    extLen, snapTol, intersectTol,
                    out BrepEdge? hitEdge, out double hitEdgeT, out bool hitOk);

                if (hitOk && trimmed is not null)
                {
                    finalOffsetCurve.Dispose();
                    finalOffsetCurve = trimmed;
                    if (startFlow == AcceleratedFlowMode.EdgeAlign &&
                        hasDirectStartAdj && directStartAdjEdge is not null &&
                        hitEdge is not null && hitEdge.EdgeIndex == directStartAdjEdge.EdgeIndex)
                    {
                        Vector3d adjTanAtOffset = EvaluateEdgeDirAtParam(hitEdge, hitEdgeT, sAdjTan, inNorm[0]);
                        Vector3d back = -adjTanAtOffset;
                        if (back.Unitize())
                            startAligned = RhinoEdgeSampler.ToVec3(back);
                    }
                }
                else
                {
                    trimmed?.Dispose();
                }
            }

            if (endFlow != AcceleratedFlowMode.Perpendicular && allowEndEdgeAlign)
            {
                bool hasDirectEndAdj = TryFindAdjacentOuterEdge(
                    face, originalEdgeIndex, inPts[n - 1], marchDir[n - 1], inNorm[n - 1], snapTol,
                    out BrepEdge? directEndAdjEdge, out _, out Vector3d eAdjTan,
                    requireNaturalIso: false);

                Curve? trimmed = TryExtendOrTrimToOuterBoundary(
                    finalOffsetCurve, evalSurface, face, originalEdgeIndex, isStart: false,
                    extLen, snapTol, intersectTol,
                    out BrepEdge? hitEdge, out double hitEdgeT, out bool hitOk);

                if (hitOk && trimmed is not null)
                {
                    finalOffsetCurve.Dispose();
                    finalOffsetCurve = trimmed;
                    if (endFlow == AcceleratedFlowMode.EdgeAlign &&
                        hasDirectEndAdj && directEndAdjEdge is not null &&
                        hitEdge is not null && hitEdge.EdgeIndex == directEndAdjEdge.EdgeIndex)
                    {
                        Vector3d adjTanAtOffset = EvaluateEdgeDirAtParam(hitEdge, hitEdgeT, eAdjTan, inNorm[n - 1]);
                        Vector3d back = -adjTanAtOffset;
                        if (back.Unitize())
                            endAligned = RhinoEdgeSampler.ToVec3(back);
                    }
                }
                else
                {
                    trimmed?.Dispose();
                }
            }
        }

        // Step 3: Uniform arc-length re-sampling along finalOffsetCurve with exact TangentAt(tCrvOff).
        var offPts = new Point3d[n];
        var offUVs = new Point2d[n];
        var offSu = new Vector3d[n];
        var offSv = new Vector3d[n];
        var offSuu = new Vector3d[n];
        var offSuv = new Vector3d[n];
        var offSvv = new Vector3d[n];
        var offNorm = new Vector3d[n];
        var offE1 = new Vector3d[n];
        var offE2 = new Vector3d[n];

        double offLen = finalOffsetCurve.GetLength();
        for (int i = 0; i < n; i++)
        {
            double uNorm = (double)i / (n - 1);
            if (!finalOffsetCurve.NormalizedLengthParameter(uNorm, out double tCrvOff))
                tCrvOff = finalOffsetCurve.Domain.ParameterAt(uNorm);

            Point3d rawOffPt = finalOffsetCurve.PointAt(tCrvOff);
            Vector3d rawOffTan = finalOffsetCurve.TangentAt(tCrvOff);

            if (!evalSurface.ClosestPoint(rawOffPt, out double ou, out double ov) ||
                !evalSurface.Evaluate(ou, ov, 2, out Point3d oSrfPt, out Vector3d[] oDers) ||
                oDers.Length < 5)
            {
                finalOffsetCurve.Dispose();
                errorMessage = "Failed to evaluate supporting surface along the offset curve.";
                return false;
            }

            if (i > 0 && i < n - 1)
            {
                if (face.IsPointOnFace(ou, ov) == PointFaceRelation.Exterior)
                    hasOverflow = true;
            }
            else if (face.IsPointOnFace(ou, ov) == PointFaceRelation.Exterior)
            {
                // Allow tiny numerical slop at trimmed endpoints sitting on outer edges.
                double endTol = System.Math.Max(offLen * 1e-3, 1e-2);
                if (rawOffPt.DistanceTo(oSrfPt) > endTol)
                    hasOverflow = true;
            }

            offPts[i] = oSrfPt;
            offUVs[i] = new Point2d(ou, ov);
            offSu[i] = oDers[0];
            offSv[i] = oDers[1];
            offSuu[i] = oDers[2];
            offSuv[i] = oDers[3];
            offSvv[i] = oDers[4];

            Vector3d oNorm = Vector3d.CrossProduct(offSu[i], offSv[i]);
            if (!oNorm.Unitize())
            {
                oNorm = evalSurface.NormalAt(ou, ov);
                if (!oNorm.Unitize())
                    oNorm = inNorm[i];
            }
            if (face.OrientationIsReversed)
                oNorm.Reverse();
            if (i > 0 && Vector3d.Multiply(oNorm, offNorm[i - 1]) < 0.0)
                oNorm.Reverse();
            else if (i == 0 && Vector3d.Multiply(oNorm, inNorm[0]) < 0.0)
                oNorm.Reverse();
            offNorm[i] = oNorm;

            Vector3d oTan = rawOffTan - oNorm * Vector3d.Multiply(rawOffTan, oNorm);
            if (!oTan.Unitize())
                oTan = inE1[i];
            offE1[i] = oTan;
        }

        // Enforce consistent tangent orientation along the offset curve, seeded at midpoint.
        if (Vector3d.Multiply(offE1[midIdx], inE1[midIdx]) < 0.0)
            offE1[midIdx].Reverse();
        for (int i = midIdx - 1; i >= 0; i--)
        {
            if (Vector3d.Multiply(offE1[i], offE1[i + 1]) < 0.0)
                offE1[i].Reverse();
        }
        for (int i = midIdx + 1; i < n; i++)
        {
            if (Vector3d.Multiply(offE1[i], offE1[i - 1]) < 0.0)
                offE1[i].Reverse();
        }

        // Compute offset cross-tangent pointing BACK toward the input curve.
        double inSumDotU = 0.0, inSumDotV = 0.0;
        double offSumDotU = 0.0, offSumDotV = 0.0;

        for (int i = 0; i < n; i++)
        {
            Vector3d inUProj = inSu[i] - inNorm[i] * Vector3d.Multiply(inSu[i], inNorm[i]);
            Vector3d inVProj = inSv[i] - inNorm[i] * Vector3d.Multiply(inSv[i], inNorm[i]);
            if (inUProj.Unitize()) inSumDotU += System.Math.Abs(Vector3d.Multiply(inUProj, marchDir[i]));
            if (inVProj.Unitize()) inSumDotV += System.Math.Abs(Vector3d.Multiply(inVProj, marchDir[i]));

            Vector3d backVec = inPts[i] - offPts[i];
            backVec -= offNorm[i] * Vector3d.Multiply(backVec, offNorm[i]);
            bool hasBack = backVec.Unitize();

            Vector3d oCross = Vector3d.CrossProduct(offNorm[i], offE1[i]);
            if (!oCross.Unitize())
                oCross = hasBack ? backVec : -marchDir[i];
            else if (hasBack)
            {
                if (Vector3d.Multiply(oCross, backVec) < 0.0)
                    oCross.Reverse();
                // If nearly parallel to tangent / degenerate cross product, fall back to backVec.
                if (Vector3d.Multiply(oCross, backVec) < 0.1)
                    oCross = backVec;
            }
            else if (Vector3d.Multiply(oCross, -marchDir[i]) < 0.0)
            {
                oCross.Reverse();
            }

            offE2[i] = oCross;

            Vector3d oUProj = offSu[i] - offNorm[i] * Vector3d.Multiply(offSu[i], offNorm[i]);
            Vector3d oVProj = offSv[i] - offNorm[i] * Vector3d.Multiply(offSv[i], offNorm[i]);
            if (oUProj.Unitize()) offSumDotU += System.Math.Abs(Vector3d.Multiply(oUProj, oCross));
            if (oVProj.Unitize()) offSumDotV += System.Math.Abs(Vector3d.Multiply(oVProj, oCross));
        }

        // Step 4: Robust self-intersection & swallowtail G1 cusp detection.
        bool hasSelfIntersection = DetectSelfIntersectionAndCusps(
            finalOffsetCurve, inPts, offPts, offUVs, isClosedLoop, curveLen, out Curve? indicatorCurve);

        // Step 5: Exact differential geometry EdgeSample[] for both input and offset stations.
        double curDiffEps = System.Math.Clamp(curveLen * 1e-3, 1e-4, 0.05);
        var inputSamples = new EdgeSample[n];
        var offsetSamples = new EdgeSample[n];
        bool inAlongIsU = inSumDotV >= inSumDotU;
        bool offAlongIsU = offSumDotV >= offSumDotU;

        for (int i = 0; i < n; i++)
        {
            double uNorm = (double)i / (n - 1);

            Vector3d inIso = RhinoEdgeSampler.ComputeOutwardIsoDirection(
                inSu[i], inSv[i], inNorm[i], marchDir[i], inAlongIsU);
            RhinoEdgeSampler.ComputeSecondFundamentalFormPublic(
                inSu[i], inSv[i], inSuu[i], inSuv[i], inSvv[i],
                inNorm[i], inE1[i], marchDir[i],
                out double inKEE, out double inKEC, out double inKCC);
            double inRate = RhinoEdgeSampler.EstimateCrossCurvatureRatePublic(
                evalSurface, inNorm[i], inPts[i], marchDir[i], inKCC, curDiffEps);

            inputSamples[i] = new EdgeSample(
                NormalizedU: uNorm,
                Position: RhinoEdgeSampler.ToVec3(inPts[i]),
                EdgeTangent: RhinoEdgeSampler.ToVec3(inE1[i]),
                CrossTangent: RhinoEdgeSampler.ToVec3(marchDir[i]),
                SurfaceNormal: RhinoEdgeSampler.ToVec3(inNorm[i]),
                KappaEE: inKEE,
                KappaEC: inKEC,
                KappaCC: inKCC,
                HasSurface: true,
                CrossCurvatureRate: inRate,
                IsoCrossDirection: RhinoEdgeSampler.ToVec3(inIso));

            Vector3d offIso = RhinoEdgeSampler.ComputeOutwardIsoDirection(
                offSu[i], offSv[i], offNorm[i], offE2[i], offAlongIsU);
            RhinoEdgeSampler.ComputeSecondFundamentalFormPublic(
                offSu[i], offSv[i], offSuu[i], offSuv[i], offSvv[i],
                offNorm[i], offE1[i], offE2[i],
                out double offKEE, out double offKEC, out double offKCC);
            double offRate = RhinoEdgeSampler.EstimateCrossCurvatureRatePublic(
                evalSurface, offNorm[i], offPts[i], offE2[i], offKCC, curDiffEps);

            offsetSamples[i] = new EdgeSample(
                NormalizedU: uNorm,
                Position: RhinoEdgeSampler.ToVec3(offPts[i]),
                EdgeTangent: RhinoEdgeSampler.ToVec3(offE1[i]),
                CrossTangent: RhinoEdgeSampler.ToVec3(offE2[i]),
                SurfaceNormal: RhinoEdgeSampler.ToVec3(offNorm[i]),
                KappaEE: offKEE,
                KappaEC: offKEC,
                KappaCC: offKCC,
                HasSurface: true,
                CrossCurvatureRate: offRate,
                IsoCrossDirection: RhinoEdgeSampler.ToVec3(offIso));
        }

        // Step 6: Build ParentTrimEntry with SegmentContactCurve pulled to face and KeepInteriorPoint past offset.
        Curve trimContactCurve = BuildPulledContactCurve(finalOffsetCurve, face);
        double keepStep = System.Math.Max(probeEps * 4.0, System.Math.Min(absLength * 0.25, curveLen * 0.05));
        Point3d keepProbe = offPts[midIdx] - offE2[midIdx] * keepStep;
        Point3d keepInteriorPt = evalSurface.ClosestPoint(keepProbe, out double ku, out double kv)
            ? evalSurface.PointAt(ku, kv)
            : keepProbe;

        var parentTrim = new ParentTrimEntry
        {
            ObjectId = parentObjectId,
            SegmentIndex = segmentIndex,
            OriginalEdgeIndex = originalEdgeIndex,
            FaceIndex = face.FaceIndex,
            IsFullUntrimmedBoundary = false,
            IsCosTrim = true,
            UntrimmedReplacementSurface = null,
            SegmentContactCurve = trimContactCurve,
            KeepInteriorPoint = keepInteriorPt
        };

        result = new SurfaceOffsetResult
        {
            OffsetCurve = finalOffsetCurve,
            OffsetSamples = offsetSamples,
            InputSamples = inputSamples,
            OffsetUVPoints = offUVs,
            CanFlipLengthSide = canFlipLengthSide,
            HasSelfIntersection = hasSelfIntersection,
            SelfIntersectionIndicatorCurve = indicatorCurve,
            HasFaceBoundaryOverflow = hasOverflow,
            StartAlignedDirection = startAligned,
            EndAlignedDirection = endAligned,
            ParentTrim = parentTrim
        };

        return true;
    }

    private static Curve? ComputeBaseOffsetCurve(
        Curve inputCurve,
        Surface evalSurface,
        BrepFace face,
        Point3d[] inPts,
        Point2d[] inUVs,
        Vector3d[] inE1,
        Vector3d[] marchDir,
        double absLength,
        double curveLen,
        bool isClosedLoop,
        out bool fallbackOverflow)
    {
        fallbackOverflow = false;
        int midIdx = inPts.Length / 2;
        double fittingTol = System.Math.Clamp(curveLen * 1e-5, 1e-4, 1e-3);

        // Compute expected OffsetOnSurface sign from unreversed underlying surface normal.
        Vector3d rawMidNormal = evalSurface.NormalAt(inUVs[midIdx].X, inUVs[midIdx].Y);
        if (!rawMidNormal.Unitize())
            rawMidNormal = Vector3d.ZAxis;
        Vector3d nativeLeft = Vector3d.CrossProduct(rawMidNormal, inE1[midIdx]);
        double expectedSign = Vector3d.Multiply(nativeLeft, marchDir[midIdx]) >= 0.0 ? 1.0 : -1.0;

        // 1. Try native OffsetOnSurface on the underlying untrimmed Surface first (unconstrained by trim edges).
        Curve? native = TryNativeOffsetOnSurface(
            inputCurve, evalSurface, face: null, expectedSign * absLength, fittingTol,
            inPts[midIdx], inE1[midIdx], marchDir[midIdx], curveLen);

        if (native is null)
        {
            native = TryNativeOffsetOnSurface(
                inputCurve, evalSurface, face: null, -expectedSign * absLength, fittingTol,
                inPts[midIdx], inE1[midIdx], marchDir[midIdx], curveLen);
        }

        // 2. Try native OffsetOnSurface on the BrepFace (matches Rhino's OffsetCrvOnSrf command).
        if (native is null)
        {
            native = TryNativeOffsetOnSurface(
                inputCurve, evalSurface, face, expectedSign * absLength, fittingTol,
                inPts[midIdx], inE1[midIdx], marchDir[midIdx], curveLen);
        }

        if (native is null)
        {
            native = TryNativeOffsetOnSurface(
                inputCurve, evalSurface, face, -expectedSign * absLength, fittingTol,
                inPts[midIdx], inE1[midIdx], marchDir[midIdx], curveLen);
        }

        // 3. If the raw edge/COS curve had loose tolerance relative to evalSurface, pull/push it and retry.
        if (native is null)
        {
            double pullTol = System.Math.Max(fittingTol, 1e-3);
            using Curve? uvIn = evalSurface.Pullback(inputCurve, pullTol);
            if (uvIn is not null && uvIn.IsValid)
            {
                using Curve? onSrfIn = evalSurface.Pushup(uvIn, pullTol);
                if (onSrfIn is not null && onSrfIn.IsValid)
                {
                    native = TryNativeOffsetOnSurface(
                        onSrfIn, evalSurface, face: null, expectedSign * absLength, fittingTol,
                        inPts[midIdx], inE1[midIdx], marchDir[midIdx], curveLen);
                    if (native is null)
                    {
                        native = TryNativeOffsetOnSurface(
                            onSrfIn, evalSurface, face: null, -expectedSign * absLength, fittingTol,
                            inPts[midIdx], inE1[midIdx], marchDir[midIdx], curveLen);
                    }
                    if (native is null)
                    {
                        native = TryNativeOffsetOnSurface(
                            onSrfIn, evalSurface, face, expectedSign * absLength, fittingTol,
                            inPts[midIdx], inE1[midIdx], marchDir[midIdx], curveLen);
                    }
                }
            }
        }

        if (native is not null)
            return native;

        // 4. Fallback: pure orthogonal geodesic marching (NO endpoint edge-sliding mixed in) + CV pullback.
        return ComputeGeodesicFallbackCurve(
            evalSurface, face, inPts, inUVs, marchDir, absLength, isClosedLoop, out fallbackOverflow);
    }

    private static Curve? TryNativeOffsetOnSurface(
        Curve inputCurve,
        Surface evalSurface,
        BrepFace? face,
        double signedDist,
        double fittingTol,
        Point3d inMidPt,
        Vector3d inMidTan,
        Vector3d expectedMidDir,
        double inputLen)
    {
        Curve[]? raw;
        try
        {
            raw = face is not null
                ? inputCurve.OffsetOnSurface(face, signedDist, fittingTol)
                : inputCurve.OffsetOnSurface(evalSurface, signedDist, fittingTol);
        }
        catch
        {
            return null;
        }

        if (raw is null || raw.Length == 0)
            return null;

        Curve? candidate = null;
        if (raw.Length == 1)
        {
            candidate = raw[0];
        }
        else
        {
            Curve[]? joined = Curve.JoinCurves(raw, System.Math.Max(fittingTol * 10.0, 1e-2));
            foreach (var r in raw)
                r?.Dispose();

            if (joined is { Length: 1 })
            {
                candidate = joined[0];
            }
            else if (joined is { Length: > 1 })
            {
                // Pick the longest valid joined curve lying on the expected side of the input midpoint.
                double bestLen = -1.0;
                foreach (var j in joined)
                {
                    if (j is null || !j.IsValid)
                    {
                        j?.Dispose();
                        continue;
                    }

                    double len = j.GetLength();
                    if (!j.NormalizedLengthParameter(0.5, out double tJMid))
                        tJMid = j.Domain.Mid;
                    Point3d jMid = j.PointAt(tJMid);
                    bool rightSide = Vector3d.Multiply(jMid - inMidPt, expectedMidDir) > 0.0;
                    if (rightSide && len > bestLen)
                    {
                        candidate?.Dispose();
                        candidate = j;
                        bestLen = len;
                    }
                    else
                    {
                        j.Dispose();
                    }
                }
            }
        }

        if (candidate is null || !candidate.IsValid)
        {
            candidate?.Dispose();
            return null;
        }

        double candLen = candidate.GetLength();
        if (!double.IsFinite(candLen) || candLen < 0.1 * inputLen)
        {
            candidate.Dispose();
            return null;
        }

        // Verify midpoint lies on the expected marchDir side of the input midpoint.
        if (!candidate.NormalizedLengthParameter(0.5, out double tMid))
            tMid = candidate.Domain.Mid;
        Point3d midOff = candidate.PointAt(tMid);
        if (Vector3d.Multiply(midOff - inMidPt, expectedMidDir) <= 0.0)
        {
            candidate.Dispose();
            return null;
        }

        // Orient offset curve to match input curve direction.
        Vector3d offMidTan = candidate.TangentAt(tMid);
        if (Vector3d.Multiply(offMidTan, inMidTan) < 0.0)
            candidate.Reverse();

        return candidate;
    }

    private static Curve? ComputeGeodesicFallbackCurve(
        Surface evalSurface,
        BrepFace face,
        Point3d[] inPts,
        Point2d[] inUVs,
        Vector3d[] marchDir,
        double absLength,
        bool isClosedLoop,
        out bool hasOverflow)
    {
        hasOverflow = false;
        int n = inPts.Length;

        Interval uDom = evalSurface.Domain(0);
        Interval vDom = evalSurface.Domain(1);
        double uEps = System.Math.Max(uDom.Length * 1e-4, 1e-7);
        double vEps = System.Math.Max(vDom.Length * 1e-4, 1e-7);

        double maxStep = System.Math.Max(absLength / 16.0, 0.5);
        int steps = System.Math.Clamp((int)System.Math.Ceiling(absLength / maxStep), 12, 64);
        double ds = absLength / steps;

        var marchPts = new Point3d[n];
        for (int i = 0; i < n; i++)
        {
            if (isClosedLoop && i == n - 1)
            {
                marchPts[i] = marchPts[0];
                continue;
            }

            Point3d curPt = inPts[i];
            double curU = inUVs[i].X;
            double curV = inUVs[i].Y;
            Vector3d curDir = marchDir[i];

            for (int s = 0; s < steps; s++)
            {
                Point3d nextGuess = curPt + curDir * ds;
                if (!evalSurface.ClosestPoint(nextGuess, out double nextU, out double nextV))
                {
                    hasOverflow = true;
                    break;
                }

                Point3d pulled = evalSurface.PointAt(nextU, nextV);
                Vector3d stepVec = pulled - curPt;
                curPt = pulled;
                curU = nextU;
                curV = nextV;

                bool atDomainEdge =
                    System.Math.Abs(curU - uDom.T0) <= uEps ||
                    System.Math.Abs(curU - uDom.T1) <= uEps ||
                    System.Math.Abs(curV - vDom.T0) <= vEps ||
                    System.Math.Abs(curV - vDom.T1) <= vEps;

                if (atDomainEdge && stepVec.Length < 0.5 * ds)
                {
                    hasOverflow = true;
                    break;
                }

                if (evalSurface.Evaluate(curU, curV, 1, out _, out Vector3d[] d1) && d1.Length >= 2)
                {
                    Vector3d nLocal = Vector3d.CrossProduct(d1[0], d1[1]);
                    if (nLocal.Unitize())
                    {
                        Vector3d transported = stepVec.Length > 1e-9 ? stepVec : curDir;
                        transported -= nLocal * Vector3d.Multiply(transported, nLocal);
                        if (transported.Unitize())
                            curDir = transported;
                    }
                }
            }

            if (face.IsPointOnFace(curU, curV) == PointFaceRelation.Exterior)
                hasOverflow = true;

            marchPts[i] = curPt;
        }

        Curve? crv = BuildSmoothCurve(marchPts, isClosedLoop);
        if (crv is not null)
            PullCurveControlPointsToSurface(crv, evalSurface);
        return crv;
    }

    private static Curve? TryExtendOrTrimToOuterBoundary(
        Curve baseOffsetCurve,
        Surface evalSurface,
        BrepFace face,
        int excludeEdgeIndex,
        bool isStart,
        double extLen,
        double snapTol,
        double intersectTol,
        out BrepEdge? hitEdge,
        out double hitEdgeT,
        out bool hitOk)
    {
        hitEdge = null;
        hitEdgeT = 0.0;
        hitOk = false;

        double origLen = baseOffsetCurve.GetLength();
        Point3d origOffEnd = isStart ? baseOffsetCurve.PointAtStart : baseOffsetCurve.PointAtEnd;
        Vector3d origOutwardTan = isStart ? -baseOffsetCurve.TangentAtStart : baseOffsetCurve.TangentAtEnd;
        if (!origOutwardTan.Unitize())
            origOutwardTan = Vector3d.XAxis;

        // 1. If the endpoint already sits on an outer loop edge, keep it as-is.
        if (FindOuterLoopEdgeAtPoint(face, excludeEdgeIndex, origOffEnd, snapTol, out BrepEdge? onEdge, out double onEdgeT))
        {
            hitEdge = onEdge;
            hitEdgeT = onEdgeT;
            hitOk = true;
            return baseOffsetCurve.DuplicateCurve();
        }

        // Determine whether origOffEnd lies inside the parent face (undershoot) or outside (overshoot).
        bool endInsideFace = evalSurface.ClosestPoint(origOffEnd, out double ou, out double ov) &&
                             face.IsPointOnFace(ou, ov) != PointFaceRelation.Exterior;

        CurveEnd end = isStart ? CurveEnd.Start : CurveEnd.End;

        // 2. Primary smooth extension on face (undershoot only) with strict straightness guard.
        if (endInsideFace)
        {
            Curve? extFace = null;
            try
            {
                extFace = baseOffsetCurve.ExtendOnSurface(end, face);
            }
            catch
            {
                extFace = null;
            }

            if (extFace is not null && extFace.IsValid && extFace.GetLength() > origLen + 1e-4)
            {
                Point3d newOffEnd = isStart ? extFace.PointAtStart : extFace.PointAtEnd;
                Vector3d tailChord = newOffEnd - origOffEnd;
                double tailLen = tailChord.Length;

                bool straightEnough = tailLen > 1e-4 &&
                                      tailLen <= extLen * 1.5 &&
                                      Vector3d.Multiply(tailChord / tailLen, origOutwardTan) > 0.85;

                if (straightEnough)
                {
                    double tailMidDist = double.MaxValue;
                    if (extFace.ClosestPoint(origOffEnd, out double tSplit))
                    {
                        Interval domExt = extFace.Domain;
                        double tTailMid = isStart ? 0.5 * (domExt.T0 + tSplit) : 0.5 * (tSplit + domExt.T1);
                        Point3d tailMidPt = extFace.PointAt(tTailMid);
                        var chordLine = new Line(origOffEnd, newOffEnd);
                        tailMidDist = chordLine.DistanceTo(tailMidPt, limitToFiniteSegment: true);
                    }

                    if (tailMidDist < 0.15 * tailLen &&
                        FindOuterLoopEdgeAtPoint(face, excludeEdgeIndex, newOffEnd, System.Math.Max(snapTol, intersectTol), out BrepEdge? extHitEdge, out double extHitT))
                    {
                        hitEdge = extHitEdge;
                        hitEdgeT = extHitT;
                        hitOk = true;
                        return extFace;
                    }
                }
            }

            extFace?.Dispose();
        }

        // 3. Fallback: handles both undershoot (Line extension + surface pull) and overshoot (trim-back).
        double pullTol = 1e-4;
        Curve? work;
        if (endInsideFace)
        {
            work = baseOffsetCurve.Extend(end, extLen, CurveExtensionStyle.Line) ?? baseOffsetCurve.DuplicateCurve();
            if (work is null)
                return null;

            using Curve? uvWork = evalSurface.Pullback(work, pullTol);
            if (uvWork is not null && uvWork.IsValid)
            {
                Curve? pushed = evalSurface.Pushup(uvWork, pullTol);
                if (pushed is not null && pushed.IsValid)
                {
                    work.Dispose();
                    work = pushed;
                }
                else
                {
                    pushed?.Dispose();
                    PullCurveControlPointsToSurface(work, evalSurface);
                }
            }
            else
            {
                PullCurveControlPointsToSurface(work, evalSurface);
            }
        }
        else
        {
            work = baseOffsetCurve.DuplicateCurve();
            if (work is null)
                return null;
        }

        // Collect all outer-loop edges excluding the input edge.
        var outerEdges = new List<BrepEdge>();
        var seen = new HashSet<int>();
        BrepLoop? outerLoop = face.OuterLoop;
        if (outerLoop is not null)
        {
            foreach (BrepTrim trim in outerLoop.Trims)
            {
                if (trim.TrimType == BrepTrimType.Seam || trim.TrimType == BrepTrimType.Singular)
                    continue;
                BrepEdge? edge = trim.Edge;
                if (edge is null || edge.EdgeIndex == excludeEdgeIndex || !seen.Add(edge.EdgeIndex))
                    continue;
                outerEdges.Add(edge);
            }
        }

        if (outerEdges.Count == 0)
        {
            work.Dispose();
            return null;
        }

        if (!baseOffsetCurve.NormalizedLengthParameter(0.5, out double tOrigMid))
            tOrigMid = baseOffsetCurve.Domain.Mid;
        Point3d origMidPt = baseOffsetCurve.PointAt(tOrigMid);
        if (!work.ClosestPoint(origMidPt, out double midT))
            midT = work.Domain.Mid;
        if (!work.ClosestPoint(origOffEnd, out double origEndT))
            origEndT = isStart ? work.Domain.T0 : work.Domain.T1;

        double bestScore = double.MaxValue;
        double bestOffT = 0.0;
        double bestAdjT = 0.0;
        BrepEdge? bestEdge = null;
        bool found = false;

        // Primary: 3D CurveCurve intersection against every outer-loop edge.
        foreach (BrepEdge edge in outerEdges)
        {
            using CurveIntersections events = Intersection.CurveCurve(work, edge, intersectTol, intersectTol);
            if (events is null || events.Count == 0)
                continue;

            foreach (IntersectionEvent ev in events)
            {
                if (ev is null || !ev.IsPoint)
                    continue;

                ConsiderHit(ev.PointA, ev.ParameterA, ev.ParameterB, edge);
            }
        }

        // Fallback: 2D UV intersection if 3D found zero valid candidates across all outer edges.
        if (!found)
        {
            using Curve? uvWorkIsect = evalSurface.Pullback(work, pullTol);
            if (uvWorkIsect is not null && uvWorkIsect.IsValid)
            {
                double uvTol = 1e-4;
                foreach (BrepEdge edge in outerEdges)
                {
                    using Curve? uvEdge = evalSurface.Pullback(edge, pullTol);
                    if (uvEdge is null || !uvEdge.IsValid)
                        continue;

                    using CurveIntersections uvEvents = Intersection.CurveCurve(uvWorkIsect, uvEdge, uvTol, uvTol);
                    if (uvEvents is null || uvEvents.Count == 0)
                        continue;

                    foreach (IntersectionEvent ev in uvEvents)
                    {
                        if (ev is null || !ev.IsPoint)
                            continue;

                        Point3d hit3d = evalSurface.PointAt(ev.PointA.X, ev.PointA.Y);
                        if (!work.ClosestPoint(hit3d, out double candOffT) ||
                            !edge.ClosestPoint(hit3d, out double candAdjT))
                        {
                            continue;
                        }

                        ConsiderHit(hit3d, candOffT, candAdjT, edge);
                    }
                }
            }
        }

        if (!found || bestEdge is null)
        {
            work.Dispose();
            return null;
        }

        Interval dom = work.Domain;
        double t0 = isStart ? bestOffT : dom.T0;
        double t1 = isStart ? dom.T1 : bestOffT;
        if (t1 - t0 <= 1e-7)
        {
            work.Dispose();
            return null;
        }

        Curve? trimmed = work.Trim(t0, t1);
        work.Dispose();
        if (trimmed is null || !trimmed.IsValid)
        {
            trimmed?.Dispose();
            return null;
        }

        hitEdge = bestEdge;
        hitEdgeT = bestAdjT;
        hitOk = true;
        return trimmed;

        void ConsiderHit(Point3d hitPt, double candOffT, double candAdjT, BrepEdge edge)
        {
            // Must lie on the right half of the curve.
            if (isStart ? candOffT >= midT : candOffT <= midT)
                return;

            double score;
            if (!endInsideFace)
            {
                // Overshoot trim-back: hit must lie strictly inside original curve range; pick first exit closest to midT.
                if (isStart ? candOffT < origEndT - 1e-5 : candOffT > origEndT + 1e-5)
                    return;
                score = System.Math.Abs(candOffT - midT);
            }
            else
            {
                // Undershoot extension: hit must lie outward from origOffEnd in the forward tangent direction.
                if (isStart ? candOffT > origEndT + 1e-5 : candOffT < origEndT - 1e-5)
                    return;

                Vector3d delta = hitPt - origOffEnd;
                double dist = delta.Length;
                if (dist > 1e-6 && Vector3d.Multiply(delta, origOutwardTan) <= 0.70 * dist)
                    return;

                score = dist;
            }

            if (score < bestScore)
            {
                bestScore = score;
                bestOffT = candOffT;
                bestAdjT = candAdjT;
                bestEdge = edge;
                found = true;
            }
        }
    }

    private static bool FindOuterLoopEdgeAtPoint(
        BrepFace face,
        int excludeEdgeIndex,
        Point3d point,
        double tol,
        out BrepEdge? bestEdge,
        out double bestT)
    {
        bestEdge = null;
        bestT = 0.0;
        double bestDist = double.MaxValue;

        BrepLoop? outerLoop = face.OuterLoop;
        if (outerLoop is null)
            return false;

        var seen = new HashSet<int>();
        foreach (BrepTrim trim in outerLoop.Trims)
        {
            if (trim.TrimType == BrepTrimType.Seam || trim.TrimType == BrepTrimType.Singular)
                continue;

            BrepEdge? edge = trim.Edge;
            if (edge is null || edge.EdgeIndex == excludeEdgeIndex || !seen.Add(edge.EdgeIndex))
                continue;

            if (!edge.ClosestPoint(point, out double t))
                continue;

            double dist = edge.PointAt(t).DistanceTo(point);
            if (dist <= tol && dist < bestDist)
            {
                bestDist = dist;
                bestEdge = edge;
                bestT = t;
            }
        }

        return bestEdge is not null;
    }

    private static void PullCurveControlPointsToSurface(Curve curve, Surface evalSurface)
    {
        if (curve is NurbsCurve nc)
        {
            for (int i = 0; i < nc.Points.Count; i++)
            {
                ControlPoint cp = nc.Points[i];
                if (evalSurface.ClosestPoint(cp.Location, out double u, out double v))
                {
                    Point3d onSrf = evalSurface.PointAt(u, v);
                    nc.Points.SetPoint(i, onSrf, cp.Weight);
                }
            }
        }
    }

    private static bool IsPointInteriorOnFace(BrepFace face, Point3d testPt)
    {
        if (!face.ClosestPoint(testPt, out double u, out double v))
            return false;
        return face.IsPointOnFace(u, v) == PointFaceRelation.Interior;
    }

    private static bool TryFindAdjacentOuterEdge(
        BrepFace face,
        int excludeEdgeIndex,
        Point3d endpoint,
        Vector3d marchDir,
        Vector3d normal,
        double snapTol,
        out BrepEdge? bestEdge,
        out double bestT,
        out Vector3d bestTan,
        bool requireNaturalIso = false)
    {
        bestEdge = null;
        bestT = 0.0;
        bestTan = Vector3d.Unset;

        double minCrossCos = requireNaturalIso ? 0.7071067811865476 : 0.3420201433256687;
        double bestScore = -1.0;
        var seen = new HashSet<int>();

        foreach (BrepLoop loop in face.Loops)
        {
            foreach (BrepTrim trim in loop.Trims)
            {
                if (trim.TrimType == BrepTrimType.Seam || trim.TrimType == BrepTrimType.Singular)
                    continue;

                if (requireNaturalIso && !face.IsSurface && trim.IsoStatus == IsoStatus.None)
                    continue;

                BrepEdge? edge = trim.Edge;
                if (edge is null || edge.EdgeIndex == excludeEdgeIndex || !seen.Add(edge.EdgeIndex))
                    continue;

                if (!edge.ClosestPoint(endpoint, out double t))
                    continue;

                if (edge.PointAt(t).DistanceTo(endpoint) > snapTol)
                    continue;

                Vector3d tan = edge.TangentAt(t);
                tan -= normal * Vector3d.Multiply(tan, normal);
                if (!tan.Unitize())
                    continue;

                if (Vector3d.Multiply(tan, marchDir) < 0.0)
                    tan.Reverse();

                double cos = Vector3d.Multiply(tan, marchDir);
                if (cos < minCrossCos)
                    continue;

                if (cos > bestScore)
                {
                    bestScore = cos;
                    bestEdge = edge;
                    bestT = t;
                    bestTan = tan;
                }
            }
        }

        return bestEdge is not null;
    }

    private static Vector3d EvaluateEdgeDirAtParam(
        BrepEdge edge,
        double t,
        Vector3d referenceForwardDir,
        Vector3d normal)
    {
        Vector3d tan = edge.TangentAt(t);
        tan -= normal * Vector3d.Multiply(tan, normal);
        if (!tan.Unitize())
            return referenceForwardDir;
        if (Vector3d.Multiply(tan, referenceForwardDir) < 0.0)
            tan.Reverse();
        return tan;
    }

    private static bool DetectSelfIntersectionAndCusps(
        Curve finalOffsetCurve,
        Point3d[] inPts,
        Point3d[] offPts,
        Point2d[] offUVs,
        bool isClosedLoop,
        double curveLen,
        out Curve? indicatorCurve)
    {
        indicatorCurve = null;

        // 1. Analytical self-intersection check on finalOffsetCurve.
        double selfTol = System.Math.Max(curveLen * 1e-4, 1e-3);
        using (CurveIntersections selfEvents = Intersection.CurveSelf(finalOffsetCurve, selfTol))
        {
            if (selfEvents is { Count: > 0 })
            {
                IntersectionEvent ev = selfEvents[0];
                double ta = System.Math.Min(ev.ParameterA, ev.ParameterB);
                double tb = System.Math.Max(ev.ParameterA, ev.ParameterB);
                if (tb - ta > 1e-6)
                {
                    indicatorCurve = finalOffsetCurve.Trim(ta, tb) ?? finalOffsetCurve.DuplicateCurve();
                    return true;
                }
            }
        }

        // 2. Internal G1 cusp kink detection (e.g. swallowtail cusps auto-trimmed by OffsetOnSurface).
        double cosKinkLimit = System.Math.Cos(35.0 * System.Math.PI / 180.0);
        var badIndices = new HashSet<int>();

        double tSearch = finalOffsetCurve.Domain.T0;
        double tEnd = finalOffsetCurve.Domain.T1;
        while (finalOffsetCurve.GetNextDiscontinuity(Continuity.G1_continuous, tSearch, tEnd, out double tDisc))
        {
            double eps = System.Math.Max(finalOffsetCurve.Domain.Length * 1e-4, 1e-6);
            Vector3d tMinus = finalOffsetCurve.TangentAt(System.Math.Max(finalOffsetCurve.Domain.T0, tDisc - eps));
            Vector3d tPlus = finalOffsetCurve.TangentAt(System.Math.Min(finalOffsetCurve.Domain.T1, tDisc + eps));
            if (tMinus.Unitize() && tPlus.Unitize() && Vector3d.Multiply(tMinus, tPlus) < cosKinkLimit)
            {
                Point3d cuspPt = finalOffsetCurve.PointAt(tDisc);
                int nearest = FindNearestIndex(offPts, cuspPt);
                if (nearest >= 0)
                {
                    badIndices.Add(System.Math.Max(0, nearest - 1));
                    badIndices.Add(nearest);
                    badIndices.Add(System.Math.Min(offPts.Length - 1, nearest + 1));
                }
            }
            if (tDisc <= tSearch + 1e-9)
                break;
            tSearch = tDisc;
        }

        // 3. Tangent reversal & adjacent sampled tangent angle > 35 deg.
        int n = offPts.Length;
        for (int i = 0; i < n - 1; i++)
        {
            Vector3d dIn = inPts[i + 1] - inPts[i];
            Vector3d dOff = offPts[i + 1] - offPts[i];
            if (dIn.SquareLength > 1e-14 && dOff.SquareLength > 1e-14 && Vector3d.Multiply(dOff, dIn) <= 0.0)
            {
                badIndices.Add(i);
                badIndices.Add(i + 1);
            }

            if (i > 0)
            {
                Vector3d prevSeg = offPts[i] - offPts[i - 1];
                if (prevSeg.Unitize() && dOff.Unitize() && Vector3d.Multiply(prevSeg, dOff) < cosKinkLimit)
                {
                    badIndices.Add(i - 1);
                    badIndices.Add(i);
                    badIndices.Add(i + 1);
                }
            }
        }

        // 4. 2D UV segment-segment intersection on the offset polyline.
        int segCount = n - 1;
        for (int i = 0; i < segCount; i++)
        {
            for (int j = i + 2; j < segCount; j++)
            {
                if (isClosedLoop && i == 0 && j == segCount - 1)
                    continue;

                if (SegmentsIntersect2D(offUVs[i], offUVs[i + 1], offUVs[j], offUVs[j + 1]))
                {
                    badIndices.Add(i);
                    badIndices.Add(i + 1);
                    badIndices.Add(j);
                    badIndices.Add(j + 1);
                }
            }
        }

        if (badIndices.Count == 0)
            return false;

        var sorted = new List<int>(badIndices);
        sorted.Sort();
        var indPts = new List<Point3d>(sorted.Count);
        foreach (int idx in sorted)
            indPts.Add(offPts[idx]);

        indicatorCurve = indPts.Count >= 2 ? new PolylineCurve(indPts) : new PolylineCurve(offPts);
        return true;
    }

    private static int FindNearestIndex(Point3d[] pts, Point3d target)
    {
        int bestIdx = -1;
        double bestDist = double.MaxValue;
        for (int i = 0; i < pts.Length; i++)
        {
            double d = pts[i].DistanceToSquared(target);
            if (d < bestDist)
            {
                bestDist = d;
                bestIdx = i;
            }
        }
        return bestIdx;
    }

    private static bool SegmentsIntersect2D(Point2d a, Point2d b, Point2d c, Point2d d)
    {
        double d1 = Cross2D(c, d, a);
        double d2 = Cross2D(c, d, b);
        double d3 = Cross2D(a, b, c);
        double d4 = Cross2D(a, b, d);

        return ((d1 > 1e-12 && d2 < -1e-12) || (d1 < -1e-12 && d2 > 1e-12)) &&
               ((d3 > 1e-12 && d4 < -1e-12) || (d3 < -1e-12 && d4 > 1e-12));
    }

    private static double Cross2D(Point2d o, Point2d a, Point2d b) =>
        (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);

    private static Curve? BuildSmoothCurve(Point3d[] pts, bool isClosedLoop)
    {
        if (pts.Length < 2)
            return null;

        Curve? crv;
        if (isClosedLoop && pts.Length >= 4)
        {
            var loopPts = new List<Point3d>(pts.Length);
            for (int i = 0; i < pts.Length - 1; i++)
                loopPts.Add(pts[i]);
            loopPts.Add(pts[0]);
            crv = Curve.CreateInterpolatedCurve(loopPts, 3, CurveKnotStyle.UniformPeriodic);
        }
        else
        {
            crv = Curve.CreateInterpolatedCurve(pts, System.Math.Min(3, pts.Length - 1), CurveKnotStyle.Chord);
        }

        return crv ?? new PolylineCurve(pts);
    }

    private static Curve BuildPulledContactCurve(Curve offsetCurve, BrepFace face)
    {
        Curve[]? pulledArr = offsetCurve.PullToBrepFace(face, 1e-4);
        if (pulledArr is { Length: > 0 })
        {
            Curve? best = SelectLongestCurve(pulledArr);
            if (best is not null)
                return best;
        }
        return offsetCurve.DuplicateCurve();
    }

    private static Curve? SelectLongestCurve(Curve[] curves)
    {
        Curve? best = null;
        double bestLen = -1.0;
        for (int i = 0; i < curves.Length; i++)
        {
            double len = curves[i].GetLength();
            if (len > bestLen)
            {
                best?.Dispose();
                best = curves[i];
                bestLen = len;
            }
            else
            {
                curves[i].Dispose();
            }
        }
        return best;
    }
}
