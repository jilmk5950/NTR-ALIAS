using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Extend;

/// <summary>
/// Evaluates G0 (position), G1 (tangent angle), and G2 (normal curvature) inter-surface continuity
/// along shared side seams between adjacent extended B-Spline / NURBS surfaces.
/// </summary>
public static class ExtendInterContinuityEvaluator
{
    /// <summary>
    /// Detects adjacent shared side-edge seams among <paramref name="surfaces"/> (extended along
    /// <paramref name="extendedSides"/>) and evaluates G0/G1/G2 continuity along each detected seam.
    /// </summary>
    public static IReadOnlyList<ExtendSeamContinuityResult> Evaluate(
        IReadOnlyList<BSplineSurfaceData> surfaces,
        IReadOnlyList<SurfaceBoundarySide> extendedSides,
        double posTol = 0.01,
        double tanTolDeg = 0.5,
        double curvAliasTol = 0.05,
        int sampleCount = 21)
    {
        ArgumentNullException.ThrowIfNull(surfaces);
        ArgumentNullException.ThrowIfNull(extendedSides);
        if (surfaces.Count != extendedSides.Count)
            throw new ArgumentException("Surfaces and extendedSides must have the same count.");

        int count = surfaces.Count;
        var results = new List<ExtendSeamContinuityResult>();
        if (count < 2)
            return results;

        sampleCount = System.Math.Max(5, sampleCount);

        // Canonicalize each surface so its extended front edge is at v = 0, fixed opposite edge at v = 1,
        // and its two side seams are at u = 0 (StartSide) and u = 1 (EndSide).
        var canonicals = new BSplineSurfaceData[count];
        var sideEndpoints = new (Vec3 Front, Vec3 Back, Vec3 Mid, double Length)[count, 2];

        for (int i = 0; i < count; i++)
        {
            var c = AlignCanonicalizer.ToCanonical(surfaces[i], extendedSides[i], out _);
            canonicals[i] = c;

            for (int sideIdx = 0; sideIdx < 2; sideIdx++)
            {
                double uConst = sideIdx == 0 ? 0.0 : 1.0;
                BSplineBasis.EvaluateSurfaceRational(c, uConst, 0.0, out var p0, out _, out _, out _, out _, out _);
                BSplineBasis.EvaluateSurfaceRational(c, uConst, 0.5, out var pm, out _, out _, out _, out _, out _);
                BSplineBasis.EvaluateSurfaceRational(c, uConst, 1.0, out var p1, out _, out _, out _, out _, out _);
                double len = Vec3.Distance(p0, pm) + Vec3.Distance(pm, p1);
                sideEndpoints[i, sideIdx] = (p0, p1, pm, len);
            }
        }

        for (int i = 0; i < count; i++)
        {
            for (int j = i + 1; j < count; j++)
            {
                if (!TryMatchSharedSideSeam(sideEndpoints, i, j, posTol, out int sideA, out int sideB, out bool reversed))
                    continue;

                var metrics = EvaluateSeamMetrics(
                    canonicals[i], sideA == 0 ? 0.0 : 1.0, sideA == 0 ? 1.0 : -1.0,
                    canonicals[j], sideB == 0 ? 0.0 : 1.0, sideB == 0 ? 1.0 : -1.0,
                    reversed, sampleCount, out var seamMidpoint);

                bool passedG0 = metrics.MaxPositionError <= posTol;
                bool passedG1 = passedG0 && metrics.MaxTangentAngleDeg <= tanTolDeg;
                bool passedG2 = passedG1 && metrics.MaxCurvatureAliasError <= curvAliasTol;

                results.Add(new ExtendSeamContinuityResult
                {
                    FirstSurfaceIndex = i,
                    SecondSurfaceIndex = j,
                    Metrics = metrics,
                    PassedG0 = passedG0,
                    PassedG1 = passedG1,
                    PassedG2 = passedG2,
                    PassedOverall = passedG2,
                    SeamMidpoint = seamMidpoint
                });
            }
        }

        return results;
    }

    private static bool TryMatchSharedSideSeam(
        (Vec3 Front, Vec3 Back, Vec3 Mid, double Length)[,] sideEndpoints,
        int idxA,
        int idxB,
        double posTol,
        out int bestSideA,
        out int bestSideB,
        out bool bestReversed)
    {
        bestSideA = -1;
        bestSideB = -1;
        bestReversed = false;
        double bestScore = double.PositiveInfinity;

        for (int sA = 0; sA < 2; sA++)
        {
            var eA = sideEndpoints[idxA, sA];
            for (int sB = 0; sB < 2; sB++)
            {
                var eB = sideEndpoints[idxB, sB];
                double minLen = System.Math.Min(eA.Length, eB.Length);
                if (minLen <= 1e-9)
                    continue;

                // Generous endpoint/midpoint match thresholds so seams that opened a G0 gap after unequal extend
                // are still detected and reported as failing G0.
                double tightCornerTol = System.Math.Max(0.05, posTol * 5.0);
                double looseEndTol = System.Math.Max(tightCornerTol, minLen * 0.35);
                double midDist = Vec3.Distance(eA.Mid, eB.Mid);

                // Direct orientation: FrontA <-> FrontB, BackA <-> BackB
                double dDirectFront = Vec3.Distance(eA.Front, eB.Front);
                double dDirectBack = Vec3.Distance(eA.Back, eB.Back);
                bool directMatch =
                    (dDirectFront <= looseEndTol && dDirectBack <= looseEndTol && midDist <= looseEndTol) ||
                    (dDirectBack <= tightCornerTol && midDist <= minLen * 0.35);

                if (directMatch)
                {
                    double score = dDirectFront + dDirectBack + midDist;
                    if (score < bestScore)
                    {
                        bestScore = score;
                        bestSideA = sA;
                        bestSideB = sB;
                        bestReversed = false;
                    }
                }

                // Reversed orientation: FrontA <-> BackB, BackA <-> FrontB
                double dRev0 = Vec3.Distance(eA.Front, eB.Back);
                double dRev1 = Vec3.Distance(eA.Back, eB.Front);
                bool revMatch =
                    (dRev0 <= looseEndTol && dRev1 <= looseEndTol && midDist <= looseEndTol) ||
                    (dRev1 <= tightCornerTol && midDist <= minLen * 0.35);

                if (revMatch)
                {
                    double score = dRev0 + dRev1 + midDist;
                    if (score < bestScore)
                    {
                        bestScore = score;
                        bestSideA = sA;
                        bestSideB = sB;
                        bestReversed = true;
                    }
                }
            }
        }

        return bestSideA >= 0;
    }

    private static BoundaryContinuityMetrics EvaluateSeamMetrics(
        BSplineSurfaceData surfA,
        double uA,
        double uInwardSignA,
        BSplineSurfaceData surfB,
        double uB,
        double uInwardSignB,
        bool reversedB,
        int sampleCount,
        out Vec3 seamMidpoint)
    {
        double maxPosErr = 0.0;
        Vec3 maxPosPt = Vec3.Zero;

        double maxTanErrDeg = 0.0;
        Vec3 maxTanPt = Vec3.Zero;

        double maxCurvRelErr = 0.0;
        double maxCurvAbsErr = 0.0;
        double maxCurvAliasErr = 0.0;
        Vec3 maxCurvPt = Vec3.Zero;

        seamMidpoint = Vec3.Zero;

        for (int s = 0; s < sampleCount; s++)
        {
            double vA = (double)s / (sampleCount - 1);
            double vB = reversedB ? 1.0 - vA : vA;
            double vDirSignB = reversedB ? -1.0 : 1.0;

            BSplineBasis.EvaluateSurfaceRational(
                surfA, uA, vA,
                out var pA, out var suA, out var svA, out var suuA, out var suvA, out var svvA);
            BSplineBasis.EvaluateSurfaceRational(
                surfB, uB, vB,
                out var pB, out var suB, out var svB, out var suuB, out var suvB, out var svvB);

            if (s == sampleCount / 2)
                seamMidpoint = (pA + pB) * 0.5;

            double posErr = Vec3.Distance(pA, pB);
            if (posErr > maxPosErr)
            {
                maxPosErr = posErr;
                maxPosPt = (pA + pB) * 0.5;
            }

            // Seam tangent along +vA and inward cross-tangents into surface A and surface B.
            Vec3 seamTanA = svA;
            Vec3 seamTanB = svB * vDirSignB;
            Vec3 inwardA = suA * uInwardSignA;
            Vec3 inwardB = suB * uInwardSignB;

            // Consistent oriented normals: for a smooth join, inwardA and -inwardB point to the same side of the seam,
            // so Cross(seamTanA, inwardA) and Cross(seamTanB, -inwardB) point to the same normal hemisphere.
            bool hasNormA = Vec3.Cross(seamTanA, inwardA).TryUnitize(out var normA);
            bool hasNormB = Vec3.Cross(seamTanB, -inwardB).TryUnitize(out var normB);

            if (hasNormA && hasNormB)
            {
                double tanAngleDeg = Vec3.AngleDegrees(normA, normB);
                if (tanAngleDeg > maxTanErrDeg)
                {
                    maxTanErrDeg = tanAngleDeg;
                    maxTanPt = (pA + pB) * 0.5;
                }

                // Evaluate normal curvature perpendicular to the seam on both surfaces.
                if (seamTanA.TryUnitize(out var tUnitA) && seamTanB.TryUnitize(out var tUnitB))
                {
                    Vec3 perpA = Vec3.Cross(normA, tUnitA);
                    Vec3 perpB = Vec3.Cross(normB, tUnitB);
                    if (perpA.TryUnitize(out var ePerpA) && perpB.TryUnitize(out var ePerpB))
                    {
                        double kA = ComputeNormalCurvature(suA, svA, suuA, suvA, svvA, normA, ePerpA);
                        double kB = ComputeNormalCurvature(suB, svB, suuB, suvB, svvB, normB, ePerpB);

                        double absErr = System.Math.Abs(kA - kB);
                        double denom = System.Math.Max(System.Math.Max(System.Math.Abs(kA), System.Math.Abs(kB)), 1e-4);
                        double relErr = absErr / denom;
                        double sumMag = System.Math.Abs(kA) + System.Math.Abs(kB);
                        double aliasErr = sumMag > 1e-6 ? System.Math.Clamp(absErr / sumMag, 0.0, 1.0) : 0.0;

                        if (absErr > maxCurvAbsErr)
                        {
                            maxCurvAbsErr = absErr;
                            maxCurvPt = (pA + pB) * 0.5;
                        }
                        if (relErr > maxCurvRelErr)
                            maxCurvRelErr = relErr;
                        if (aliasErr > maxCurvAliasErr)
                            maxCurvAliasErr = aliasErr;
                    }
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
            MaxCurvatureRateError = 0.0
        };
    }

    /// <summary>
    /// Evaluates the exact normal curvature of a surface along a unit tangent direction <paramref name="unitDir"/>
    /// via the first and second fundamental forms (I, II).
    /// </summary>
    private static double ComputeNormalCurvature(
        Vec3 su,
        Vec3 sv,
        Vec3 suu,
        Vec3 suv,
        Vec3 svv,
        Vec3 unitNormal,
        Vec3 unitDir)
    {
        double e = Vec3.Dot(su, su);
        double f = Vec3.Dot(su, sv);
        double g = Vec3.Dot(sv, sv);
        double det = e * g - f * f;
        if (det <= 1e-18)
            return 0.0;

        double duDot = Vec3.Dot(unitDir, su);
        double dvDot = Vec3.Dot(unitDir, sv);
        double alpha = (g * duDot - f * dvDot) / det;
        double beta = (-f * duDot + e * dvDot) / det;

        double firstForm = e * alpha * alpha + 2.0 * f * alpha * beta + g * beta * beta;
        if (firstForm <= 1e-18)
            return 0.0;

        double l = Vec3.Dot(suu, unitNormal);
        double m = Vec3.Dot(suv, unitNormal);
        double n = Vec3.Dot(svv, unitNormal);
        double secondForm = l * alpha * alpha + 2.0 * m * alpha * beta + n * beta * beta;

        return secondForm / firstForm;
    }
}
