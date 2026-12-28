using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Draft;

/// <summary>
/// Result of converting a corner-trimmed draft patch into a clean untrimmed 4-sided B-Spline surface.
/// </summary>
public sealed record TrimConvertResult(BSplineSurfaceData Surface, double MaxDeviation);

/// <summary>
/// Pure-C# separable 2D pinned-boundary fitter for Alias 2026 "Trim Convert" (including with Crown).
/// Reconstructs a corner-trimmed patch from a [nu x nv] boundary-aligned sample grid into a strictly
/// non-rational untrimmed 4-sided B-Spline surface with watertight pinned West/East corner curves.
/// </summary>
public static class DraftTrimConvertSolver
{
    /// <summary>
    /// Fits a strictly non-rational untrimmed 4-sided B-Spline surface to a uniformly parameterized
    /// [nu x nv] sample grid where:
    /// - grid[0, *] is the exact West edge (original iso or West corner intersection curve)
    /// - grid[nu-1, *] is the exact East edge (original iso or East corner intersection curve)
    /// - grid[*, 0] is the base curve segment between corners
    /// - grid[*, nv-1] is the top curve segment between corners
    /// </summary>
    public static TrimConvertResult FitUntrimmedPatch(
        Vec3[,] grid,
        int preferredUDegree,
        int preferredUSpans,
        int preferredVDegree,
        double positionTolerance = 1e-3,
        int? maxUSpansLimit = null,
        bool lockUDegree = false,
        bool singleSpanVOnly = false)
    {
        ArgumentNullException.ThrowIfNull(grid);

        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        if (nu < 2 || nv < 2)
            throw new ArgumentException("Sample grid must be at least 2x2.", nameof(grid));

        double targetTol = System.Math.Max(positionTolerance, 1e-4);

        var uParams = CreateUniformParams(nu);
        var vParams = CreateUniformParams(nv);

        int maxAllowedUDeg = System.Math.Max(1, System.Math.Min(9, nu - 2));
        int maxAllowedVDeg = System.Math.Max(1, System.Math.Min(5, nv - 2));

        int baseUDeg = System.Math.Clamp(preferredUDegree, 1, maxAllowedUDeg);
        int safeMaxUSpans = System.Math.Max(1, nu - baseUDeg - 2);
        int maxUSpansCap = maxUSpansLimit.HasValue
            ? System.Math.Clamp(maxUSpansLimit.Value, 1, safeMaxUSpans)
            : safeMaxUSpans;
        int baseUSpans = System.Math.Clamp(preferredUSpans, 1, maxUSpansCap);
        int baseVDeg = System.Math.Clamp(preferredVDegree, 1, maxAllowedVDeg);

        BSplineSurfaceData? bestSurf = null;
        double bestDev = double.MaxValue;

        void TryCandidate(int uDeg, int uSpans, int vDeg, int vSpans)
        {
            uDeg = System.Math.Clamp(uDeg, 1, maxAllowedUDeg);
            vDeg = System.Math.Clamp(vDeg, 1, maxAllowedVDeg);
            int localMaxU = System.Math.Max(1, nu - uDeg - 2);
            if (maxUSpansLimit.HasValue)
                localMaxU = System.Math.Min(localMaxU, System.Math.Max(1, maxUSpansLimit.Value));
            uSpans = System.Math.Clamp(uSpans, 1, localMaxU);
            vSpans = System.Math.Clamp(vSpans, 1, singleSpanVOnly ? 1 : System.Math.Max(1, nv - vDeg - 2));

            double[] uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
            double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);

            BSplineSurfaceData cand = FitTensorGrid(grid, uParams, vParams, uDeg, uKnots, vDeg, vKnots);
            double dev = MeasureGridDeviation(cand, grid, uParams, vParams);
            if (dev < bestDev)
            {
                bestDev = dev;
                bestSurf = cand;
            }
        }

        // Start with the original patch structure (minimal Class-A CV count).
        TryCandidate(baseUDeg, baseUSpans, baseVDeg, 1);

        // Prefer single-span V-Bezier degree elevation before introducing interior V knots.
        if (bestDev > targetTol)
        {
            int vDeg3 = System.Math.Min(System.Math.Max(baseVDeg, 3), maxAllowedVDeg);
            TryCandidate(baseUDeg, baseUSpans, vDeg3, 1);
            if (bestDev > targetTol && maxAllowedVDeg >= 5)
                TryCandidate(baseUDeg, baseUSpans, 5, 1);
        }

        // Only split V into multiple spans when Bezier single-span V mode is not requested.
        if (!singleSpanVOnly && bestDev > targetTol)
        {
            int elevVDeg = System.Math.Min(System.Math.Max(baseVDeg, 3), maxAllowedVDeg);
            TryCandidate(baseUDeg, baseUSpans, elevVDeg, 2);
            if (bestDev > targetTol)
                TryCandidate(baseUDeg, baseUSpans, elevVDeg, 4);
        }

        // U refinement strictly bounded by lockUDegree and maxUSpansCap.
        if (bestDev > targetTol)
        {
            int elevUDeg = lockUDegree ? baseUDeg : System.Math.Min(System.Math.Max(baseUDeg, 3), maxAllowedUDeg);
            int elevVDeg = singleSpanVOnly
                ? System.Math.Min(5, maxAllowedVDeg)
                : System.Math.Min(System.Math.Max(baseVDeg, 3), maxAllowedVDeg);
            int elevVSpans = singleSpanVOnly ? 1 : 2;

            if (!lockUDegree && baseUDeg < 3 && maxAllowedUDeg >= 3)
                TryCandidate(elevUDeg, baseUSpans, elevVDeg, 1);
            if (bestDev > targetTol && baseUSpans * 2 <= maxUSpansCap)
                TryCandidate(elevUDeg, System.Math.Min(baseUSpans * 2, maxUSpansCap), elevVDeg, elevVSpans);
            if (bestDev > targetTol && baseUSpans * 4 <= maxUSpansCap)
                TryCandidate(elevUDeg, System.Math.Min(baseUSpans * 4, maxUSpansCap), elevVDeg, singleSpanVOnly ? 1 : 4);
        }

        return new TrimConvertResult(bestSurf!, bestDev);
    }

    private static BSplineSurfaceData FitTensorGrid(
        Vec3[,] grid,
        double[] uParams,
        double[] vParams,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots)
    {
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        int uCount = uKnots.Length - uDeg - 1;
        int vCount = vKnots.Length - vDeg - 1;

        // Pass 1: Fit each V-row along U with pinned start/end points so West/East edges remain exact.
        var uCtrl = new Vec3[uCount, nv];
        var rowBuf = new Vec3[nu];
        for (int j = 0; j < nv; j++)
        {
            for (int i = 0; i < nu; i++)
                rowBuf[i] = grid[i, j];

            Vec3[] fittedRow = (uDeg == 1 && uCount == 2)
                ? new[] { rowBuf[0], rowBuf[nu - 1] }
                : BSplineBasis.FitCurvePinnedEnds(uParams, rowBuf, uDeg, uKnots);

            for (int i = 0; i < uCount; i++)
                uCtrl[i, j] = fittedRow[i];
        }

        // Pass 2: Fit each U-column along V with pinned start/end points.
        // Because i = 0 and i = uCount-1 fit the exact West/East corner curves in the same (vDeg, vKnots) basis,
        // adjacent converted surfaces sharing a corner intersection curve match watertightly.
        var cps = new Vec3[uCount, vCount];
        var colBuf = new Vec3[nv];
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < nv; j++)
                colBuf[j] = uCtrl[i, j];

            Vec3[] fittedCol = (vDeg == 1 && vCount == 2)
                ? new[] { colBuf[0], colBuf[nv - 1] }
                : BSplineBasis.FitCurvePinnedEnds(vParams, colBuf, vDeg, vKnots);

            for (int j = 0; j < vCount; j++)
                cps[i, j] = fittedCol[j];
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = (double[])uKnots.Clone(),
            VKnots = (double[])vKnots.Clone(),
            ControlPoints = cps,
            Weights = null
        };
    }

    private static double MeasureGridDeviation(
        BSplineSurfaceData surface,
        Vec3[,] grid,
        double[] uParams,
        double[] vParams)
    {
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        double maxErr = 0.0;

        for (int i = 0; i < nu; i++)
        {
            double u = uParams[i];
            for (int j = 0; j < nv; j++)
            {
                BSplineBasis.EvaluateSurface(surface, u, vParams[j], out Vec3 p, out _, out _, out _, out _, out _);
                double err = Vec3.Distance(p, grid[i, j]);
                if (err > maxErr)
                    maxErr = err;
            }
        }

        return maxErr;
    }

    private static double[] CreateUniformParams(int count)
    {
        var p = new double[count];
        for (int i = 0; i < count; i++)
            p[i] = (double)i / (count - 1);
        return p;
    }
}
