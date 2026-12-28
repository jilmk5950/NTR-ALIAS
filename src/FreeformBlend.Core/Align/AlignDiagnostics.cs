using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Fast pure-C# boundary continuity evaluator for Align, producing both aggregate min/max
/// G0/G1/G2/G3 metrics and per-station deviation comb data suitable for 60fps viewport rendering.
/// Includes geodesic-torsion correction for G3 on skewed doubly-curved flows and supports rational NURBS.
/// </summary>
public static class AlignDiagnostics
{
    /// <summary>
    /// Evaluates boundary continuity along an arbitrary side of a non-canonical surface.
    /// </summary>
    public static AlignDiagnosticsResult EvaluateOnOriginalSurface(
        BSplineSurfaceData surface,
        SurfaceBoundarySide side,
        AlignMasterBoundary master,
        double partialStart = 0.0,
        double partialEnd = 1.0,
        bool flipMasterDirection = false,
        bool flipMasterNormal = false,
        int sampleCount = 65,
        bool allowReversedTangent = false,
        bool flipTangent = false)
    {
        var canonical = AlignCanonicalizer.ToCanonical(surface, side, out _);
        return EvaluateCanonicalBoundary(
            canonical,
            master,
            partialStart,
            partialEnd,
            flipMasterDirection,
            flipMasterNormal,
            stationMasterParams: null,
            sampleCount: sampleCount,
            allowReversedTangent: allowReversedTangent,
            flipTangent: flipTangent);
    }

    /// <summary>
    /// Evaluates boundary continuity along v = 0 of a canonical [0, 1] x [0, 1] surface.
    /// When <paramref name="stationMasterParams"/> is supplied (length == <paramref name="sampleCount"/>),
    /// each uniform station u_k is compared directly against its matched master parameter in [0, 1].
    /// When <paramref name="allowReversedTangent"/> is true (intentional negative TangentScale), G1 measures
    /// tangent-plane coplanarity rather than penalizing reversed cross-tangents as a 180-degree fold-back.
    /// </summary>
    public static AlignDiagnosticsResult EvaluateCanonicalBoundary(
        BSplineSurfaceData canonicalSurface,
        AlignMasterBoundary master,
        double partialStart = 0.0,
        double partialEnd = 1.0,
        bool flipMasterDirection = false,
        bool flipMasterNormal = false,
        double[]? stationMasterParams = null,
        int sampleCount = 65,
        bool allowReversedTangent = false,
        bool flipTangent = false)
    {
        ArgumentNullException.ThrowIfNull(canonicalSurface);
        ArgumentNullException.ThrowIfNull(master);

        int count = stationMasterParams != null ? stationMasterParams.Length : System.Math.Max(2, sampleCount);
        var stations = new AlignDeviationStation[count];

        double t0 = System.Math.Clamp(partialStart, 0.0, 1.0);
        double t1 = System.Math.Clamp(partialEnd, 0.0, 1.0);
        if (t1 < t0) (t0, t1) = (t1, t0);

        double maxPosErr = 0.0, minPosErr = double.PositiveInfinity;
        Vec3 maxPosPt = Vec3.Zero;

        double maxTanErrDeg = 0.0, minTanErrDeg = double.PositiveInfinity;
        Vec3 maxTanPt = Vec3.Zero;

        double maxCurvRelErr = 0.0, maxCurvAbsErr = 0.0, maxCurvAliasErr = 0.0;
        double minCurvAliasErr = double.PositiveInfinity;
        Vec3 maxCurvPt = Vec3.Zero;

        double maxRateErr = 0.0, minRateErr = double.PositiveInfinity;

        double uMin = canonicalSurface.UKnots[canonicalSurface.UDegree];
        double uMax = canonicalSurface.UKnots[canonicalSurface.UCount];
        double vMin = canonicalSurface.VKnots[canonicalSurface.VDegree];
        double uSpan = uMax - uMin;

        for (int k = 0; k < count; k++)
        {
            double frac = count > 1 ? (double)k / (count - 1) : 0.0;
            double uParam = uMin + frac * uSpan;
            double masterT = stationMasterParams != null
                ? stationMasterParams[k]
                : (t0 + frac * (t1 - t0));

            BSplineBasis.EvaluateSurfaceRational(
                canonicalSurface,
                uParam,
                vMin,
                out Vec3 p,
                out Vec3 su,
                out Vec3 sv,
                out _,
                out _,
                out Vec3 svv);

            // Refine masterT locally via closest-point projection onto the active master edge [t0, t1]
            // so G0/G1/G2/G3 measure true geometric boundary deviation rather than tangential parameter slip.
            if (k > 0 && k < count - 1)
            {
                masterT = RefineClosestMasterParameter(master, p, masterT, t0, t1, flipMasterDirection, flipMasterNormal);
            }

            EdgeSample mSample = master.EvaluateAt(masterT, flipMasterDirection, flipMasterNormal, flipTangent);

            Vec3 posErrVec = mSample.Position - p;
            double posErr = posErrVec.Length;
            if (posErr > maxPosErr) { maxPosErr = posErr; maxPosPt = p; }
            if (posErr < minPosErr) minPosErr = posErr;

            double tanAngleDeg = 0.0;
            double curvSignedDiff = 0.0;
            double curvAbsErr = 0.0;
            double curvAliasErr = 0.0;
            double curvRelErr = 0.0;
            double rateSignedDiff = 0.0;
            double rateAbsErr = 0.0;

            Vec3 evalNormal = mSample.HasSurface
                ? mSample.SurfaceNormal
                : Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);

            if (mSample.HasSurface)
            {
                bool isReversedTangent = false;
                if (sv.TryUnitize(out Vec3 unitDep))
                {
                    double sinAngle = System.Math.Clamp(System.Math.Abs(Vec3.Dot(unitDep, mSample.SurfaceNormal)), 0.0, 1.0);
                    tanAngleDeg = System.Math.Asin(sinAngle) * (180.0 / System.Math.PI);

                    isReversedTangent = Vec3.Dot(unitDep, mSample.CrossTangent) < 0.0;
                    // Detect unintentional backward 180-degree fold onto the master surface interior
                    // unless the user intentionally requested a negative/reversed tangent scale.
                    if (isReversedTangent && !allowReversedTangent)
                        tanAngleDeg = 180.0 - tanAngleDeg;

                    Vec3 surfNormal = Vec3.Cross(su, sv);
                    if (surfNormal.TryUnitize(out Vec3 sn))
                    {
                        if (Vec3.Dot(sn, mSample.SurfaceNormal) < 0.0 && (!isReversedTangent || allowReversedTangent))
                            sn = -sn;
                        double normalAngleDeg = Vec3.AngleDegrees(sn, mSample.SurfaceNormal);
                        tanAngleDeg = System.Math.Max(tanAngleDeg, normalAngleDeg);
                    }
                }

                if (tanAngleDeg > maxTanErrDeg) { maxTanErrDeg = tanAngleDeg; maxTanPt = p; }
                if (tanAngleDeg < minTanErrDeg) minTanErrDeg = tanAngleDeg;

                double svLenSq = sv.LengthSquared;
                if (svLenSq > 1e-12 && sv.ProjectOntoPlane(mSample.SurfaceNormal).TryUnitize(out Vec3 tanDir))
                {
                    double slaveKappaN = Vec3.Dot(svv, mSample.SurfaceNormal) / svLenSq;
                    double masterKappaN = mSample.NormalCurvatureAlong(tanDir);

                    curvSignedDiff = slaveKappaN - masterKappaN;
                    curvAbsErr = System.Math.Abs(curvSignedDiff);
                    double denom = System.Math.Max(System.Math.Abs(masterKappaN), 1e-4);
                    curvRelErr = curvAbsErr / denom;
                    double sumMag = System.Math.Abs(slaveKappaN) + System.Math.Abs(masterKappaN);
                    curvAliasErr = sumMag > 1e-6 ? System.Math.Clamp(curvAbsErr / sumMag, 0.0, 1.0) : 0.0;

                    if (curvAbsErr > maxCurvAbsErr) { maxCurvAbsErr = curvAbsErr; maxCurvPt = p; }
                    if (curvRelErr > maxCurvRelErr) maxCurvRelErr = curvRelErr;
                    if (curvAliasErr > maxCurvAliasErr) maxCurvAliasErr = curvAliasErr;
                    if (curvAliasErr < minCurvAliasErr) minCurvAliasErr = curvAliasErr;

                    if (canonicalSurface.VDegree >= 3)
                    {
                        Vec3 svvv = BSplineBasis.EvaluateSurfaceRationalVvv(canonicalSurface, uParam, vMin);
                        double svLen = System.Math.Sqrt(svLenSq);
                        double svLenCube = svLenSq * svLen;
                        double tauG = AlignMasterBoundary.EvaluateGeodesicTorsion(mSample, tanDir);
                        double geodesicTorsionTerm = 3.0 * tauG * Vec3.Dot(svv, Vec3.Cross(mSample.SurfaceNormal, sv));

                        double slaveRate = (Vec3.Dot(svvv, mSample.SurfaceNormal)
                            - 3.0 * slaveKappaN * Vec3.Dot(sv, svv)
                            - geodesicTorsionTerm) / svLenCube;

                        // Reversing departure direction flips intrinsic curvature rate: dKappa_n/ds(-t) = -dKappa_n/ds(t).
                        double dirSign = isReversedTangent ? -1.0 : 1.0;
                        rateSignedDiff = slaveRate - (mSample.CrossCurvatureRate * dirSign);
                        rateAbsErr = System.Math.Abs(rateSignedDiff);
                        if (rateAbsErr > maxRateErr) maxRateErr = rateAbsErr;
                        if (rateAbsErr < minRateErr) minRateErr = rateAbsErr;
                    }
                }
            }

            stations[k] = new AlignDeviationStation(
                NormalizedU: frac,
                Position: p,
                MasterPosition: mSample.Position,
                SurfaceNormal: evalNormal,
                PositionErrorVector: posErrVec,
                PositionError: posErr,
                TangentAngleDeg: tanAngleDeg,
                CurvatureSignedDiff: curvSignedDiff,
                CurvatureAbsError: curvAbsErr,
                CurvatureAliasError: curvAliasErr,
                CurvatureRelativeError: curvRelErr,
                CurvatureRateSignedDiff: rateSignedDiff,
                CurvatureRateAbsError: rateAbsErr);
        }

        return new AlignDiagnosticsResult
        {
            Metrics = new BoundaryContinuityMetrics
            {
                MaxPositionError = maxPosErr,
                MaxPositionErrorPoint = maxPosPt,
                MaxTangentAngleDeg = maxTanErrDeg,
                MaxTangentErrorPoint = maxTanPt,
                MaxCurvatureRelativeError = maxCurvRelErr,
                MaxCurvatureAbsoluteError = maxCurvAbsErr,
                MaxCurvatureAliasError = maxCurvAliasErr,
                MaxCurvatureErrorPoint = maxCurvPt,
                MaxCurvatureRateError = maxRateErr
            },
            MinPositionError = double.IsPositiveInfinity(minPosErr) ? 0.0 : minPosErr,
            MinTangentAngleDeg = double.IsPositiveInfinity(minTanErrDeg) ? 0.0 : minTanErrDeg,
            MinCurvatureAliasError = double.IsPositiveInfinity(minCurvAliasErr) ? 0.0 : minCurvAliasErr,
            MinCurvatureRateError = double.IsPositiveInfinity(minRateErr) ? 0.0 : minRateErr,
            Stations = stations
        };
    }

    /// <summary>
    /// Locally refines master parameter t in [t0, t1] using damped Gauss-Newton steps to find
    /// the closest geometric point on the master edge to <paramref name="queryPoint"/>.
    /// </summary>
    private static double RefineClosestMasterParameter(
        AlignMasterBoundary master,
        Vec3 queryPoint,
        double initialT,
        double t0,
        double t1,
        bool flipMasterDirection,
        bool flipMasterNormal)
    {
        double t = System.Math.Clamp(initialT, t0, t1);
        double range = t1 - t0;
        if (range <= 1e-12)
            return t;

        double eps = System.Math.Max(1e-5 * range, 1e-7);
        for (int iter = 0; iter < 5; iter++)
        {
            Vec3 pCur = master.EvaluateAt(t, flipMasterDirection, flipMasterNormal).Position;
            double tPlus = System.Math.Min(t1, t + eps);
            double tMinus = System.Math.Max(t0, t - eps);
            double denomT = tPlus - tMinus;
            if (denomT <= 1e-14)
                break;

            Vec3 pPlus = master.EvaluateAt(tPlus, flipMasterDirection, flipMasterNormal).Position;
            Vec3 pMinus = master.EvaluateAt(tMinus, flipMasterDirection, flipMasterNormal).Position;
            Vec3 dpDt = (pPlus - pMinus) / denomT;
            double speedSq = dpDt.LengthSquared;
            if (speedSq <= 1e-14)
                break;

            double deltaT = Vec3.Dot(queryPoint - pCur, dpDt) / speedSq;
            if (System.Math.Abs(deltaT) < 1e-9)
                break;

            double nextT = System.Math.Clamp(t + deltaT, t0, t1);
            Vec3 pNext = master.EvaluateAt(nextT, flipMasterDirection, flipMasterNormal).Position;
            if ((queryPoint - pNext).LengthSquared < (queryPoint - pCur).LengthSquared)
            {
                t = nextT;
            }
            else
            {
                // Half-step backtrack once if full step overshot.
                double halfT = System.Math.Clamp(t + 0.5 * deltaT, t0, t1);
                Vec3 pHalf = master.EvaluateAt(halfT, flipMasterDirection, flipMasterNormal).Position;
                if ((queryPoint - pHalf).LengthSquared < (queryPoint - pCur).LengthSquared)
                    t = halfT;
                else
                    break;
            }
        }

        return t;
    }
}
