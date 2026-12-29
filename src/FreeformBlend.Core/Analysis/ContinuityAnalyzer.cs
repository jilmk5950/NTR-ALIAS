using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Analysis;

/// <summary>
/// Evaluates G0 (position), G1 (tangent angle), G2 (normal curvature), and G3 (curvature rate)
/// deviations between a solved blend surface and the sampled parent surface boundaries.
/// </summary>
public static class ContinuityAnalyzer
{
    public static (BoundaryContinuityMetrics Side1, BoundaryContinuityMetrics Side2) Analyze(
        BSplineSurfaceData surface,
        EdgeSample[] side1Samples,
        EdgeSample[] side2Samples)
    {
        var m1 = AnalyzeBoundary(surface, side1Samples, vParam: 0.0, vInwardSign: 1.0);
        var m2 = AnalyzeBoundary(surface, side2Samples, vParam: 1.0, vInwardSign: -1.0);
        return (m1, m2);
    }

    /// <summary>
    /// Evaluates G0/G1/G2/G3 continuity deviations along a single natural boundary of a B-Spline surface.
    /// </summary>
    public static BoundaryContinuityMetrics AnalyzeSingleBoundary(
        BSplineSurfaceData surface,
        EdgeSample[] samples,
        SurfaceBoundarySide side)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(samples);

        if (samples.Length == 0)
            return new BoundaryContinuityMetrics();

        var canonical = AlignCanonicalizer.ToCanonical(surface, side, out _);
        return AnalyzeBoundary(canonical, samples, vParam: 0.0, vInwardSign: 1.0);
    }

    /// <summary>
    /// Computes consistent G2 normal-curvature error metrics between a surface and parent surface,
    /// suppressing sign-flip spikes near flat/inflection regions where |dKappa| &lt;= 1e-5.
    /// </summary>
    public static void ComputeCurvatureErrors(
        double blendKappaN,
        double parentKappaN,
        out double absErr,
        out double aliasErr,
        out double relErr)
    {
        absErr = System.Math.Abs(blendKappaN - parentKappaN);
        double sumMag = System.Math.Abs(blendKappaN) + System.Math.Abs(parentKappaN);
        if (absErr <= 1e-5)
        {
            aliasErr = 0.0;
            relErr = 0.0;
            return;
        }

        double denom = System.Math.Max(System.Math.Abs(parentKappaN), 1e-4);
        relErr = absErr / denom;
        aliasErr = (sumMag > 1e-6 && (absErr > 1e-4 || sumMag > 1e-3))
            ? System.Math.Clamp(absErr / sumMag, 0.0, 1.0)
            : 0.0;
    }

    private static BoundaryContinuityMetrics AnalyzeBoundary(
        BSplineSurfaceData surface,
        EdgeSample[] samples,
        double vParam,
        double vInwardSign)
    {
        if (samples.Length == 0)
            return new BoundaryContinuityMetrics();

        double maxPosErr = 0.0;
        Vec3 maxPosPt = samples[0].Position;

        double maxTanErrDeg = 0.0;
        Vec3 maxTanPt = samples[0].Position;

        double maxCurvRelErr = 0.0;
        double maxCurvAbsErr = 0.0;
        double maxCurvAliasErr = 0.0;
        Vec3 maxCurvPt = samples[0].Position;

        double maxRateErr = 0.0;

        foreach (var sample in samples)
        {
            BSplineBasis.EvaluateSurface(
                surface,
                sample.NormalizedU,
                vParam,
                out var p,
                out var su,
                out var sv,
                out _,
                out _,
                out var svv);

            double posErr = Vec3.Distance(p, sample.Position);
            if (posErr > maxPosErr)
            {
                maxPosErr = posErr;
                maxPosPt = p;
            }

            if (!sample.HasSurface)
                continue;

            Vec3 departure = sv * vInwardSign;
            double tanAngleDeg = 0.0;
            if (departure.TryUnitize(out var unitDep))
            {
                double sinAngle = System.Math.Clamp(System.Math.Abs(Vec3.Dot(unitDep, sample.SurfaceNormal)), 0.0, 1.0);
                tanAngleDeg = System.Math.Asin(sinAngle) * (180.0 / System.Math.PI);

                // Detect backward 180-degree fold onto the parent surface interior (Dot(unitDep, CrossTangent) < 0).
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

            if (tanAngleDeg > maxTanErrDeg)
            {
                maxTanErrDeg = tanAngleDeg;
                maxTanPt = p;
            }

            double svLenSq = sv.LengthSquared;
            if (svLenSq > 1e-12 && departure.ProjectOntoPlane(sample.SurfaceNormal).TryUnitize(out var tanDir))
            {
                double blendKappaN = Vec3.Dot(svv, sample.SurfaceNormal) / svLenSq;
                double parentKappaN = sample.NormalCurvatureAlong(tanDir);

                ComputeCurvatureErrors(blendKappaN, parentKappaN, out double absErr, out double aliasErr, out double relErr);

                if (absErr > maxCurvAbsErr)
                {
                    maxCurvAbsErr = absErr;
                    maxCurvPt = p;
                }
                if (relErr > maxCurvRelErr)
                {
                    maxCurvRelErr = relErr;
                }
                if (aliasErr > maxCurvAliasErr)
                {
                    maxCurvAliasErr = aliasErr;
                }

                // G3 curvature-rate (dKappa/ds) along departure curve.
                if (surface.VDegree >= 3)
                {
                    Vec3 svvv = BSplineBasis.EvaluateSurfaceVvv(surface, sample.NormalizedU, vParam) * vInwardSign;
                    double svLen = System.Math.Sqrt(svLenSq);
                    double svLenCube = svLenSq * svLen;
                    double blendRate = (Vec3.Dot(svvv, sample.SurfaceNormal) - 3.0 * blendKappaN * Vec3.Dot(departure, svv)) / svLenCube;
                    double rateErr = System.Math.Abs(blendRate - sample.CrossCurvatureRate);
                    if (rateErr > maxRateErr)
                        maxRateErr = rateErr;
                }
            }
        }

        return new BoundaryContinuityMetrics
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
        };
    }
}
