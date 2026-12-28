using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.TrimConvert;

/// <summary>
/// Pure-C# general 4-sided Trim Convert solver:
/// - Builds a scale-invariant, fold-free 2D UV grid via bilinear Coons (TFI) + elliptic Laplace/SOR smoothing.
/// - Stage 1: Fits 4 boundaries with zero D2 arc-flattening bias and optional Hoschek tangential CV spacing equalization.
/// - Stage 2: Coupled anisotropic normal-fidelity / tangential-uniformity / soft hull-planarity optimization
///   supporting Off / Smooth / Planar modes.
/// - Provides single-span-first AutoFit prioritizing clean Class-A Bezier topology.
/// </summary>
public static class TrimConvertSolver
{
    private static readonly (int UDeg, int VDeg)[] HighDegreeSingleSpanCandidates =
    [
        (6, 5),
        (5, 6),
        (6, 6),
        (7, 7)
    ];

    /// <summary>
    /// Computes adaptive grid sample counts sufficient to fit the requested degree and span counts
    /// without aliasing while remaining fast for interactive control-window editing.
    /// </summary>
    public static (int Nu, int Nv) ComputeGridSampleCounts(int uDegree, int uSpans, int vDegree, int vSpans)
    {
        int uDeg = System.Math.Clamp(uDegree, TrimConvertParameters.MinDegree, TrimConvertParameters.MaxDegree);
        int vDeg = System.Math.Clamp(vDegree, TrimConvertParameters.MinDegree, TrimConvertParameters.MaxDegree);
        int uSp = System.Math.Clamp(uSpans, TrimConvertParameters.MinSpans, TrimConvertParameters.MaxSpans);
        int vSp = System.Math.Clamp(vSpans, TrimConvertParameters.MinSpans, TrimConvertParameters.MaxSpans);

        int nu = System.Math.Clamp(System.Math.Max(33, (uDeg + uSp) * 4 + 1), 33, 129);
        int nv = System.Math.Clamp(System.Math.Max(33, (vDeg + vSp) * 4 + 1), 33, 129);
        return (nu, nv);
    }

    /// <summary>
    /// Builds a 2D interior UV grid from 4 boundary UV chains using normalized bilinear Coons transfinite
    /// interpolation followed by fixed-boundary elliptic Laplace/SOR smoothing with Jacobian fold checks.
    /// </summary>
    public static UvPoint[,] BuildCoonsUvGrid(
        TrimConvertBoundaryUv boundary,
        int laplaceIterations = 24,
        double omega = 1.25)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        boundary.Validate();

        int nu = boundary.Nu;
        int nv = boundary.Nv;

        ComputeUvBounds(boundary, out double uMin, out double uSpan, out double vMin, out double vSpan);
        TrimConvertBoundaryUv normBoundary = NormalizeBoundary(boundary, uMin, uSpan, vMin, vSpan);

        UvPoint p00 = normBoundary.South[0];
        UvPoint p10 = normBoundary.South[nu - 1];
        UvPoint p01 = normBoundary.North[0];
        UvPoint p11 = normBoundary.North[nu - 1];

        var coons = new UvPoint[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            double s = (double)i / (nu - 1);
            UvPoint southPt = normBoundary.South[i];
            UvPoint northPt = normBoundary.North[i];

            for (int j = 0; j < nv; j++)
            {
                double t = (double)j / (nv - 1);
                UvPoint westPt = normBoundary.West[j];
                UvPoint eastPt = normBoundary.East[j];

                UvPoint loftV = southPt * (1.0 - t) + northPt * t;
                UvPoint loftU = westPt * (1.0 - s) + eastPt * s;
                UvPoint bilinear =
                    p00 * ((1.0 - s) * (1.0 - t)) +
                    p10 * (s * (1.0 - t)) +
                    p01 * ((1.0 - s) * t) +
                    p11 * (s * t);

                coons[i, j] = loftV + loftU - bilinear;
            }
        }

        PinBoundaries(coons, normBoundary);

        UvPoint[,] chosen = coons;
        if (laplaceIterations > 0 && nu >= 3 && nv >= 3)
        {
            bool coonsValid = HasConsistentJacobianSign(coons);
            double safeOmega = double.IsFinite(omega) ? System.Math.Clamp(omega, 0.5, 1.8) : 1.0;

            var sorGrid = (UvPoint[,])coons.Clone();
            RunGaussSeidelSmoothing(sorGrid, laplaceIterations, safeOmega);
            PinBoundaries(sorGrid, normBoundary);

            if (!coonsValid || HasConsistentJacobianSign(sorGrid))
            {
                chosen = sorGrid;
            }
            else
            {
                var jacobiGrid = (UvPoint[,])coons.Clone();
                RunJacobiSmoothing(jacobiGrid, System.Math.Min(laplaceIterations, 16));
                PinBoundaries(jacobiGrid, normBoundary);
                chosen = HasConsistentJacobianSign(jacobiGrid) ? jacobiGrid : coons;
            }
        }

        return DenormalizeAndPinGrid(chosen, boundary, uMin, uSpan, vMin, vSpan);
    }

    /// <summary>
    /// Transposes a [nu, nv] 3D sample grid into [nv, nu] to implement Switch U/V cleanly.
    /// </summary>
    public static Vec3[,] TransposeGrid(Vec3[,] grid)
    {
        ArgumentNullException.ThrowIfNull(grid);
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        var result = new Vec3[nv, nu];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
                result[j, i] = grid[i, j];
        }
        return result;
    }

    /// <summary>
    /// Fits a strictly non-rational untrimmed 4-sided B-Spline surface with explicit degree and span counts
    /// and selectable Class-A CV layout / hull planarity mode.
    /// </summary>
    public static TrimConvertFitResult FitExplicit(
        Vec3[,] grid,
        int uDegree,
        int uSpans,
        int vDegree,
        int vSpans,
        TrimConvertHullMode hullMode = TrimConvertHullMode.Smooth)
    {
        ArgumentNullException.ThrowIfNull(grid);
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        if (nu < 2 || nv < 2)
            throw new ArgumentException("Sample grid must be at least 2x2.", nameof(grid));

        var uParams = new double[nu];
        var vParams = new double[nv];
        FillUniform(uParams);
        FillUniform(vParams);

        int maxAllowedUDeg = System.Math.Max(1, System.Math.Min(TrimConvertParameters.MaxDegree, nu - 2));
        int maxAllowedVDeg = System.Math.Max(1, System.Math.Min(TrimConvertParameters.MaxDegree, nv - 2));

        int clampedUDeg = System.Math.Clamp(uDegree, TrimConvertParameters.MinDegree, maxAllowedUDeg);
        int clampedVDeg = System.Math.Clamp(vDegree, TrimConvertParameters.MinDegree, maxAllowedVDeg);

        int maxAllowedUSpans = System.Math.Max(1, System.Math.Min(TrimConvertParameters.MaxSpans, nu - clampedUDeg - 2));
        int maxAllowedVSpans = System.Math.Max(1, System.Math.Min(TrimConvertParameters.MaxSpans, nv - clampedVDeg - 2));

        int clampedUSpans = System.Math.Clamp(uSpans, TrimConvertParameters.MinSpans, maxAllowedUSpans);
        int clampedVSpans = System.Math.Clamp(vSpans, TrimConvertParameters.MinSpans, maxAllowedVSpans);

        double[] uKnots = BSplineBasis.CreateClampedUniformKnots(clampedUDeg, clampedUSpans);
        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(clampedVDeg, clampedVSpans);

        // Base tensor fit with zero D2 flattening bias so curved boundaries stay faithful.
        BSplineSurfaceData origSurface = FitTensorGrid(grid, uParams, vParams, clampedUDeg, uKnots, clampedVDeg, vKnots);
        double origDev = MeasureGridDeviation(origSurface, grid, uParams, vParams);

        if (hullMode == TrimConvertHullMode.Off)
            return new TrimConvertFitResult(origSurface, origDev, clampedUDeg, clampedUSpans, clampedVDeg, clampedVSpans);

        // Stage 1: Tangentially equalize all 4 boundary curves (preserving curvature, eliminating corner CV bunching).
        double wTanEdge = hullMode == TrimConvertHullMode.Planar ? 0.04 : 0.02;
        BSplineSurfaceData boundaryRefined = ApplyUniformBoundaries(origSurface, grid, clampedUDeg, uKnots, clampedVDeg, vKnots, wTanEdge);

        // Stage 2: Coupled anisotropic normal-fidelity + tangential uniformity + soft hull planarization.
        BSplineSurfaceData finalSurface = (boundaryRefined.UCount >= 3 && boundaryRefined.VCount >= 3)
            ? OptimizeInteriorHullsCoupled(origSurface, boundaryRefined, hullMode)
            : boundaryRefined;

        double dev = origDev + MeasureSurfaceToSurfaceDeviation(finalSurface, origSurface);
        return new TrimConvertFitResult(finalSurface, dev, clampedUDeg, clampedUSpans, clampedVDeg, clampedVSpans);
    }

    /// <summary>
    /// Automatically selects a minimal Class-A single-span Bezier (USpans = 1, VSpans = 1) topology.
    /// Prioritizes smooth single-span surfaces over chasing tight document tolerances; multi-span
    /// conversion remains available explicitly via <see cref="FitExplicit"/>.
    /// </summary>
    public static TrimConvertFitResult AutoFit(
        Vec3[,] grid,
        int preferredUDegree,
        int preferredVDegree,
        double positionTolerance = 1e-3,
        TrimConvertHullMode hullMode = TrimConvertHullMode.Smooth)
    {
        ArgumentNullException.ThrowIfNull(grid);
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        if (nu < 2 || nv < 2)
            throw new ArgumentException("Sample grid must be at least 2x2.", nameof(grid));

        double tol = System.Math.Max(double.IsFinite(positionTolerance) ? positionTolerance : 1e-3, 1e-4);
        double singleSpanTol = System.Math.Max(tol * 10.0, 0.01);
        double highDegTol = System.Math.Max(tol * 50.0, 0.05);

        int u0 = System.Math.Clamp(preferredUDegree, 1, 5);
        int v0 = System.Math.Clamp(preferredVDegree, 1, 5);
        int u3 = System.Math.Max(u0, 3);
        int v3 = System.Math.Max(v0, 3);

        TrimConvertFitResult? best = null;

        bool TrySingleSpan(int uDeg, int vDeg)
        {
            TrimConvertFitResult cand = FitExplicit(grid, uDeg, 1, vDeg, 1, hullMode);
            if (best is null || cand.GridMaxDeviation < best.GridMaxDeviation)
                best = cand;
            return cand.GridMaxDeviation <= singleSpanTol;
        }

        if (TrySingleSpan(u0, v0)) return best!;
        if ((u3 != u0 || v3 != v0) && TrySingleSpan(u3, v3)) return best!;

        (int UDeg, int VDeg)[] midCandidates =
        [
            (4, 3), (3, 4), (4, 4),
            (5, 3), (3, 5), (5, 4), (4, 5), (5, 5)
        ];
        foreach (var (uDeg, vDeg) in midCandidates)
        {
            if (uDeg < u3 || vDeg < v3)
                continue;
            if (TrySingleSpan(uDeg, vDeg))
                return best!;
        }

        if (best!.GridMaxDeviation > highDegTol)
        {
            foreach (var (uDeg, vDeg) in HighDegreeSingleSpanCandidates)
            {
                if (TrySingleSpan(uDeg, vDeg))
                    return best!;
            }
        }

        return best!;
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

        // Zero D2 flattening bias so curved edges and domes keep full accuracy;
        // only apply tiny D3 stabilization for degree >= 6 to prevent numerical Runge ringing.
        double uD3 = uDeg >= 6 ? 2e-5 : 0.0;
        double vD3 = vDeg >= 6 ? 2e-5 : 0.0;

        var uCtrl = new Vec3[uCount, nv];
        var rowBuf = new Vec3[nu];
        for (int j = 0; j < nv; j++)
        {
            for (int i = 0; i < nu; i++)
                rowBuf[i] = grid[i, j];

            Vec3[] fittedRow = (uDeg == 1 && uCount == 2)
                ? [rowBuf[0], rowBuf[nu - 1]]
                : BSplineBasis.FitCurvePinnedEnds(uParams, rowBuf, uDeg, uKnots, 0.0, uD3);

            for (int i = 0; i < uCount; i++)
                uCtrl[i, j] = fittedRow[i];
        }

        var cps = new Vec3[uCount, vCount];
        var colBuf = new Vec3[nv];
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < nv; j++)
                colBuf[j] = uCtrl[i, j];

            Vec3[] fittedCol = (vDeg == 1 && vCount == 2)
                ? [colBuf[0], colBuf[nv - 1]]
                : BSplineBasis.FitCurvePinnedEnds(vParams, colBuf, vDeg, vKnots, 0.0, vD3);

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

    /// <summary>
    /// Refits all 4 outer boundary curves with Hoschek parameter correction and purely tangential CV
    /// spacing equalization (zero normal curvature flattening), pinning the 4 corners exactly.
    /// </summary>
    private static BSplineSurfaceData ApplyUniformBoundaries(
        BSplineSurfaceData origSurface,
        Vec3[,] grid,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots,
        double wTanEdge)
    {
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        int uCount = origSurface.UCount;
        int vCount = origSurface.VCount;

        var southSamples = new Vec3[nu];
        var northSamples = new Vec3[nu];
        for (int i = 0; i < nu; i++)
        {
            southSamples[i] = grid[i, 0];
            northSamples[i] = grid[i, nv - 1];
        }

        var westSamples = new Vec3[nv];
        var eastSamples = new Vec3[nv];
        for (int j = 0; j < nv; j++)
        {
            westSamples[j] = grid[0, j];
            eastSamples[j] = grid[nu - 1, j];
        }

        Vec3[] southCps = FitUniformBoundaryCurve(southSamples, uDeg, uKnots, wTanEdge);
        Vec3[] northCps = FitUniformBoundaryCurve(northSamples, uDeg, uKnots, wTanEdge);
        Vec3[] westCps = FitUniformBoundaryCurve(westSamples, vDeg, vKnots, wTanEdge);
        Vec3[] eastCps = FitUniformBoundaryCurve(eastSamples, vDeg, vKnots, wTanEdge);

        var cps = (Vec3[,])origSurface.ControlPoints.Clone();
        for (int i = 0; i < uCount; i++)
        {
            cps[i, 0] = southCps[i];
            cps[i, vCount - 1] = northCps[i];
        }
        for (int j = 0; j < vCount; j++)
        {
            cps[0, j] = westCps[j];
            cps[uCount - 1, j] = eastCps[j];
        }

        // Pin exact corners.
        cps[0, 0] = grid[0, 0];
        cps[uCount - 1, 0] = grid[nu - 1, 0];
        cps[0, vCount - 1] = grid[0, nv - 1];
        cps[uCount - 1, vCount - 1] = grid[nu - 1, nv - 1];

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

    private static Vec3[] FitUniformBoundaryCurve(Vec3[] samples, int degree, double[] knots, double wTanEdge)
    {
        int m = samples.Length;
        int nCtrl = knots.Length - degree - 1;
        if (degree == 1 && nCtrl == 2)
            return [samples[0], samples[m - 1]];

        var tParams = new double[m];
        FillUniform(tParams);

        double tinyD3 = degree >= 6 ? 1e-5 : 0.0;
        Vec3[] initCtrl = BSplineBasis.FitCurvePinnedEnds(tParams, samples, degree, knots, 0.0, tinyD3);

        // Only apply tangential CV redistribution when nCtrl >= 5 (degree >= 4 or multi-span),
        // where redundant reparameterization DOFs exist without distorting cubic curve shape.
        if (nCtrl < 5 || nCtrl > 16 || wTanEdge <= 0.0)
            return initCtrl;

        int freeCount = nCtrl - 2;
        int dim = 3 * freeCount;
        Vec3[] curCtrl = (Vec3[])initCtrl.Clone();
        var curveData = new BSplineCurveData { Degree = degree, Knots = knots, ControlPoints = curCtrl, Weights = null };

        double curveLen = 0.0;
        for (int k = 1; k < m; k++)
            curveLen += Vec3.Distance(samples[k], samples[k - 1]);
        double maxAllowedCvShift = System.Math.Max(curveLen * 0.35, 1e-3);

        int stride = degree + 1;
        var basisBuf = new double[stride];

        try
        {
            for (int outer = 0; outer < 2; outer++)
            {
                // 1. Hoschek parameter correction for interior samples.
                for (int k = 1; k < m - 1; k++)
                {
                    BSplineBasis.EvaluateCurve(curveData, tParams[k], out Vec3 cPt, out Vec3 cDer, out _, out _);
                    double denom = Vec3.Dot(cDer, cDer);
                    if (denom > 1e-12)
                    {
                        double dt = System.Math.Clamp(Vec3.Dot(samples[k] - cPt, cDer) / denom, -0.05, 0.05);
                        tParams[k] = System.Math.Clamp(tParams[k] + dt, 1e-5, 1.0 - 1e-5);
                    }
                }
                EnforceStrictMonotone(tParams);

                // 2. Assemble 3*freeCount SPD system: normal-to-curve fidelity (1.0) + light tangential anchor (0.05) + tangential CV uniformity.
                var hMat = new double[dim, dim];
                var rhs = new double[dim];

                for (int k = 0; k < m; k++)
                {
                    double tk = System.Math.Clamp(tParams[k], knots[degree], knots[nCtrl]);
                    int span = BSplineBasis.FindSpan(nCtrl, degree, knots, tk);
                    BSplineBasis.EvaluateBasisDerivativesInto(span, tk, degree, knots, 0, basisBuf);
                    int iStart = span - degree;

                    // Local curve tangent for anisotropic normal/tangent decomposition.
                    Vec3 tanDir = k == 0
                        ? samples[1] - samples[0]
                        : (k == m - 1 ? samples[m - 1] - samples[m - 2] : samples[k + 1] - samples[k - 1]);
                    bool hasTan = tanDir.TryUnitize(out Vec3 tHat);

                    // Metric M = (I - tHat*tHat^T) + 0.05*(tHat*tHat^T) = I - 0.95*(tHat*tHat^T).
                    Vec3 y = samples[k];
                    for (int a = 0; a <= degree; a++)
                    {
                        int idx = iStart + a;
                        if (idx == 0) y -= curCtrl[0] * basisBuf[a];
                        else if (idx == nCtrl - 1) y -= curCtrl[nCtrl - 1] * basisBuf[a];
                    }

                    for (int a = 0; a <= degree; a++)
                    {
                        int idxA = iStart + a;
                        if (idxA <= 0 || idxA >= nCtrl - 1) continue;
                        int ka = idxA - 1;
                        double na = basisBuf[a];

                        Vec3 my = hasTan ? (y - tHat * (0.95 * Vec3.Dot(tHat, y))) : y;
                        AddVec3(rhs, ka, my * na);

                        for (int b = a; b <= degree; b++)
                        {
                            int idxB = iStart + b;
                            if (idxB <= 0 || idxB >= nCtrl - 1) continue;
                            int kb = idxB - 1;
                            double w = na * basisBuf[b];

                            if (hasTan)
                                AddSymRank1Metric(hMat, ka, kb, w, -0.95 * w, tHat);
                            else
                                AddSymIdentityMetric(hMat, ka, kb, w);
                        }
                    }
                }

                // Scale tangential uniformity weight relative to actual data-term diagonal scale.
                double dataDiagSum = 0.0;
                for (int d = 0; d < dim; d++) dataDiagSum += hMat[d, d];
                double avgCurveDiag = System.Math.Max(dataDiagSum / dim, 1e-12);
                double scaledWTan = wTanEdge * avgCurveDiag;

                // Purely tangential 2nd-difference spacing uniformity: ((Q_{i-1} - 2 Q_i + Q_{i+1}) . T_i)^2.
                for (int i = 1; i <= nCtrl - 2; i++)
                {
                    Vec3 chord = curCtrl[i + 1] - curCtrl[i - 1];
                    if (!chord.TryUnitize(out Vec3 tHat))
                        continue;

                    AddStencilRank1(hMat, rhs, nCtrl, curCtrl[0], curCtrl[nCtrl - 1],
                        i - 1, 1.0, i, -2.0, i + 1, 1.0, scaledWTan, tHat);
                }

                // Tiny Tikhonov stabilization.
                double diagSum = 0.0;
                for (int d = 0; d < dim; d++) diagSum += hMat[d, d];
                double reg = 1e-9 * System.Math.Max(diagSum / dim, 1e-12);
                for (int d = 0; d < dim; d++) hMat[d, d] += reg;

                double[] sol = DenseLinearSolver.Solve(hMat, rhs);
                for (int k = 0; k < freeCount; k++)
                {
                    Vec3 pt = new(sol[3 * k], sol[3 * k + 1], sol[3 * k + 2]);
                    if (!pt.IsFinite || Vec3.Distance(pt, initCtrl[k + 1]) > maxAllowedCvShift)
                        return initCtrl;
                    curCtrl[k + 1] = pt;
                }
            }

            return curCtrl;
        }
        catch
        {
            return initCtrl;
        }
    }

    /// <summary>
    /// Stage 2: Jointly optimizes all interior CVs in a coupled SPD system combining:
    /// (1) Anisotropic normal-fidelity data term (wNorm = 1.0, tiny wTan freeing tangential motion),
    /// (2) Tangential bilinear Coons control-net uniformity (zero normal flattening bias),
    /// (3) Tangential U/V Laplace spacing smoothness (zero normal flattening bias),
    /// (4) Soft U-row / V-column hull planarization energy, and
    /// (5) Light high-degree D3 anti-Runge stabilization.
    /// </summary>
    private static BSplineSurfaceData OptimizeInteriorHullsCoupled(
        BSplineSurfaceData origSurface,
        BSplineSurfaceData boundaryRefined,
        TrimConvertHullMode hullMode)
    {
        int uCount = boundaryRefined.UCount;
        int vCount = boundaryRefined.VCount;
        int uDeg = boundaryRefined.UDegree;
        int vDeg = boundaryRefined.VDegree;
        double[] uKnots = boundaryRefined.UKnots;
        double[] vKnots = boundaryRefined.VKnots;
        Vec3[,] origCps = boundaryRefined.ControlPoints;

        double[] uGrev = BSplineBasis.ComputeGrevilleAbscissae(uCount, uDeg, uKnots);
        double[] vGrev = BSplineBasis.ComputeGrevilleAbscissae(vCount, vDeg, vKnots);

        // Compute ideal discrete bilinear Coons control net from the 4 uniform boundary CV rows/columns.
        Vec3[,] coonsCps = BuildDiscreteCoonsControlNet(origCps, uGrev, vGrev);

        // Compute bounding diagonal for safety clamping.
        Vec3 minB = origCps[0, 0];
        Vec3 maxB = origCps[0, 0];
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                Vec3 p = origCps[i, j];
                minB = new Vec3(System.Math.Min(minB.X, p.X), System.Math.Min(minB.Y, p.Y), System.Math.Min(minB.Z, p.Z));
                maxB = new Vec3(System.Math.Max(maxB.X, p.X), System.Math.Max(maxB.Y, p.Y), System.Math.Max(maxB.Z, p.Z));
            }
        }
        double maxAllowedMove = System.Math.Max(Vec3.Distance(minB, maxB) * 0.60, 1e-3);

        int intU = uCount - 2;
        int intV = vCount - 2;
        int interiorCount = intU * intV;

        if (interiorCount > 64)
            return OptimizeInteriorHullsDecoupledFallback(origSurface, boundaryRefined, coonsCps, hullMode, maxAllowedMove);

        int dim = 3 * interiorCount;
        int fitN = System.Math.Clamp(System.Math.Max(19, System.Math.Max(uCount, vCount) * 3), 19, 25);
        var fitParams = new double[fitN];
        FillUniform(fitParams);

        double[,] nU = BuildBasisMatrix(fitParams, uCount, uDeg, uKnots);
        double[,] mV = BuildBasisMatrix(fitParams, vCount, vDeg, vKnots);

        int outerPasses = hullMode == TrimConvertHullMode.Planar ? 3 : 2;
        double wTan = hullMode == TrimConvertHullMode.Planar ? 0.001 : 0.002;
        double coonsRatio = hullMode == TrimConvertHullMode.Planar ? 0.20 : 0.10;
        double lapRatio = hullMode == TrimConvertHullMode.Planar ? 0.12 : 0.06;
        double planRatio = hullMode == TrimConvertHullMode.Planar ? 0.90 : 0.15;
        double d3Ratio = (uDeg >= 5 || vDeg >= 5) ? 1e-4 : 0.0;

        var curCps = (Vec3[,])origCps.Clone();
        var phi = new double[interiorCount];

        // Precompute fixed boundary surface contributions at every sample (a, b).
        var bFix = new Vec3[fitN, fitN];
        for (int a = 0; a < fitN; a++)
        {
            for (int b = 0; b < fitN; b++)
            {
                Vec3 sum = Vec3.Zero;
                for (int i = 0; i < uCount; i++)
                {
                    double ni = nU[a, i];
                    if (ni == 0.0) continue;
                    bool iBnd = i == 0 || i == uCount - 1;
                    for (int j = 0; j < vCount; j++)
                    {
                        if (!iBnd && j != 0 && j != vCount - 1)
                            continue;
                        double mj = mV[b, j];
                        if (mj != 0.0)
                            sum += origCps[i, j] * (ni * mj);
                    }
                }
                bFix[a, b] = sum;
            }
        }

        try
        {
            for (int outer = 0; outer < outerPasses; outer++)
            {
                var curSurf = new BSplineSurfaceData
                {
                    UDegree = uDeg,
                    VDegree = vDeg,
                    UKnots = uKnots,
                    VKnots = vKnots,
                    ControlPoints = curCps,
                    Weights = null
                };

                // Evaluate Greville surface normals & section planes on current surface.
                Vec3[,] cvNormals = EvaluateGrevilleNormals(curSurf, uGrev, vGrev);
                ComputeSectionPlanes(curCps, coonsCps, cvNormals,
                    out Vec3[] uPlaneOrigin, out Vec3[] uPlaneNormal, out double[] uPlaneConf,
                    out Vec3[] vPlaneOrigin, out Vec3[] vPlaneNormal, out double[] vPlaneConf);

                var hMat = new double[dim, dim];
                var rhs = new double[dim];

                // 1. Anisotropic surface fidelity term: normal weight = 1.0, tangential weight = wTan.
                for (int a = 0; a < fitN; a++)
                {
                    double ua = fitParams[a];
                    for (int b = 0; b < fitN; b++)
                    {
                        double vb = fitParams[b];
                        BSplineBasis.EvaluateSurface(curSurf, ua, vb, out Vec3 pCur, out _, out _, out _, out _, out _);
                        ProjectPointOntoSurface(origSurface, pCur, ua, vb, out Vec3 pTarget, out Vec3 nUnit);

                        Vec3 y = pTarget - bFix[a, b];
                        double nDotY = Vec3.Dot(nUnit, y);
                        // M * y = wTan * y + (1 - wTan) * (n . y) * n
                        Vec3 mY = y * wTan + nUnit * ((1.0 - wTan) * nDotY);

                        int kIdx = 0;
                        for (int i = 1; i <= uCount - 2; i++)
                        {
                            double ni = nU[a, i];
                            for (int j = 1; j <= vCount - 2; j++)
                            {
                                phi[kIdx++] = ni * mV[b, j];
                            }
                        }

                        double rank1Scale = 1.0 - wTan;
                        for (int k = 0; k < interiorCount; k++)
                        {
                            double pk = phi[k];
                            if (pk == 0.0) continue;
                            AddVec3(rhs, k, mY * pk);

                            for (int l = k; l < interiorCount; l++)
                            {
                                double pl = phi[l];
                                if (pl == 0.0) continue;
                                double prod = pk * pl;
                                AddSymRank1Metric(hMat, k, l, prod * wTan, prod * rank1Scale, nUnit);
                            }
                        }
                    }
                }

                // Normalize regularization weights against the actual data-term diagonal scale
                // so normal fidelity stays dominant across all surface degrees and sample densities.
                double dataDiagSum = 0.0;
                for (int d = 0; d < dim; d++) dataDiagSum += hMat[d, d];
                double avgDataDiag = System.Math.Max(dataDiagSum / dim, 1e-12);
                double wCoons = coonsRatio * avgDataDiag;
                double wLap = lapRatio * avgDataDiag;
                double wPlan = planRatio * avgDataDiag;
                double wD3 = d3Ratio * avgDataDiag;

                // 2. Tangential discrete Coons anchor + soft hull planarization per interior CV.
                for (int i = 1; i <= uCount - 2; i++)
                {
                    for (int j = 1; j <= vCount - 2; j++)
                    {
                        int k = (i - 1) * intV + (j - 1);
                        Vec3 nCv = cvNormals[i, j];

                        // Tangential projection Pt = I - n * n^T onto Coons ideal CV position.
                        AddSymRank1Metric(hMat, k, k, wCoons, -wCoons, nCv);
                        Vec3 qIdeal = coonsCps[i, j];
                        Vec3 ptQ = qIdeal - nCv * Vec3.Dot(nCv, qIdeal);
                        AddVec3(rhs, k, ptQ * wCoons);

                        // Soft U-row section plane penalty (auto-damped if opposing boundaries arch strongly in-plane).
                        if (uPlaneConf[j] > 1e-6)
                        {
                            double wp = wPlan * uPlaneConf[j];
                            Vec3 nuP = uPlaneNormal[j];
                            AddSymRank1Metric(hMat, k, k, 0.0, wp, nuP);
                            AddVec3(rhs, k, nuP * (wp * Vec3.Dot(nuP, uPlaneOrigin[j])));
                        }

                        // Soft V-column section plane penalty (auto-damped if opposing boundaries arch strongly in-plane).
                        if (vPlaneConf[i] > 1e-6)
                        {
                            double wp = wPlan * vPlaneConf[i];
                            Vec3 nvP = vPlaneNormal[i];
                            AddSymRank1Metric(hMat, k, k, 0.0, wp, nvP);
                            AddVec3(rhs, k, nvP * (wp * Vec3.Dot(nvP, vPlaneOrigin[i])));
                        }
                    }
                }

                // 3. Tangential U & V Laplace smoothing of the Coons offset (Q - Q_coons):
                // smooths CV spacing jitter while preserving natural in-plane arch on curved boundaries.
                for (int j = 1; j <= vCount - 2; j++)
                {
                    for (int i = 1; i <= uCount - 2; i++)
                    {
                        Vec3 nCv = cvNormals[i, j];
                        AddInteriorTripleTangential(hMat, rhs, curCps, coonsCps, uCount, vCount, intV,
                            (i - 1, j), 1.0, (i, j), -2.0, (i + 1, j), 1.0, wLap, nCv);
                        AddInteriorTripleTangential(hMat, rhs, curCps, coonsCps, uCount, vCount, intV,
                            (i, j - 1), 1.0, (i, j), -2.0, (i, j + 1), 1.0, wLap, nCv);
                    }
                }

                // 4. Light isotropic D3 anti-Runge for degree >= 5.
                if (wD3 > 0.0)
                {
                    if (uCount >= 4)
                    {
                        for (int j = 1; j <= vCount - 2; j++)
                        {
                            for (int i = 0; i <= uCount - 4; i++)
                            {
                                AddInteriorQuadIsotropic(hMat, rhs, curCps, uCount, vCount, intV,
                                    (i, j), 1.0, (i + 1, j), -3.0, (i + 2, j), 3.0, (i + 3, j), -1.0, wD3);
                            }
                        }
                    }
                    if (vCount >= 4)
                    {
                        for (int i = 1; i <= uCount - 2; i++)
                        {
                            for (int j = 0; j <= vCount - 4; j++)
                            {
                                AddInteriorQuadIsotropic(hMat, rhs, curCps, uCount, vCount, intV,
                                    (i, j), 1.0, (i, j + 1), -3.0, (i, j + 2), 3.0, (i, j + 3), -1.0, wD3);
                            }
                        }
                    }
                }

                // Tiny Tikhonov diagonal stabilization.
                double diagSum = 0.0;
                for (int d = 0; d < dim; d++) diagSum += hMat[d, d];
                double reg = 1e-9 * System.Math.Max(diagSum / dim, 1e-12);
                for (int d = 0; d < dim; d++) hMat[d, d] += reg;

                double[] sol = DenseLinearSolver.Solve(hMat, rhs);

                for (int i = 1; i <= uCount - 2; i++)
                {
                    for (int j = 1; j <= vCount - 2; j++)
                    {
                        int k = (i - 1) * intV + (j - 1);
                        Vec3 cand = new(sol[3 * k], sol[3 * k + 1], sol[3 * k + 2]);
                        if (!cand.IsFinite || Vec3.Distance(cand, coonsCps[i, j]) > maxAllowedMove)
                            return boundaryRefined;
                        curCps[i, j] = cand;
                    }
                }
            }

            return new BSplineSurfaceData
            {
                UDegree = uDeg,
                VDegree = vDeg,
                UKnots = (double[])uKnots.Clone(),
                VKnots = (double[])vKnots.Clone(),
                ControlPoints = curCps,
                Weights = null
            };
        }
        catch
        {
            return boundaryRefined;
        }
    }

    /// <summary>
    /// Fast decoupled fallback for very large multi-span patches (interiorCount > 64, e.g. 9 deg x 20 spans).
    /// Blends tangentially toward the Coons ideal net and section planes while preserving normal heights.
    /// </summary>
    private static BSplineSurfaceData OptimizeInteriorHullsDecoupledFallback(
        BSplineSurfaceData origSurface,
        BSplineSurfaceData boundaryRefined,
        Vec3[,] coonsCps,
        TrimConvertHullMode hullMode,
        double maxAllowedMove)
    {
        int uCount = boundaryRefined.UCount;
        int vCount = boundaryRefined.VCount;
        int uDeg = boundaryRefined.UDegree;
        int vDeg = boundaryRefined.VDegree;
        double[] uKnots = boundaryRefined.UKnots;
        double[] vKnots = boundaryRefined.VKnots;
        Vec3[,] origCps = boundaryRefined.ControlPoints;

        double[] uGrev = BSplineBasis.ComputeGrevilleAbscissae(uCount, uDeg, uKnots);
        double[] vGrev = BSplineBasis.ComputeGrevilleAbscissae(vCount, vDeg, vKnots);

        var curCps = (Vec3[,])origCps.Clone();
        double planAlpha = hullMode == TrimConvertHullMode.Planar ? 0.55 : 0.20;
        double coonsAlpha = hullMode == TrimConvertHullMode.Planar ? 0.12 : 0.08;

        for (int iter = 0; iter < 4; iter++)
        {
            var curSurf = new BSplineSurfaceData
            {
                UDegree = uDeg,
                VDegree = vDeg,
                UKnots = uKnots,
                VKnots = vKnots,
                ControlPoints = curCps,
                Weights = null
            };

            Vec3[,] cvNormals = EvaluateGrevilleNormals(curSurf, uGrev, vGrev);
            ComputeSectionPlanes(curCps, coonsCps, cvNormals,
                out Vec3[] uPlaneOrigin, out Vec3[] uPlaneNormal, out double[] uPlaneConf,
                out Vec3[] vPlaneOrigin, out Vec3[] vPlaneNormal, out double[] vPlaneConf);

            var nextCps = (Vec3[,])curCps.Clone();
            for (int i = 1; i <= uCount - 2; i++)
            {
                for (int j = 1; j <= vCount - 2; j++)
                {
                    Vec3 p = curCps[i, j];
                    Vec3 n = cvNormals[i, j];

                    // Tangential pull toward Laplace + Coons ideal position (zero normal move).
                    Vec3 lapTarget = (curCps[i - 1, j] + curCps[i + 1, j] + curCps[i, j - 1] + curCps[i, j + 1]) * 0.25;
                    Vec3 deltaTan = (lapTarget - p) * 0.15 + (coonsCps[i, j] - p) * coonsAlpha;
                    deltaTan -= n * Vec3.Dot(deltaTan, n);
                    Vec3 cand = p + deltaTan;

                    // Damped soft pull toward U-row and V-column section planes (respecting arch confidence).
                    if (uPlaneConf[j] > 1e-6)
                        cand -= uPlaneNormal[j] * (planAlpha * 0.5 * uPlaneConf[j] * Vec3.Dot(cand - uPlaneOrigin[j], uPlaneNormal[j]));
                    if (vPlaneConf[i] > 1e-6)
                        cand -= vPlaneNormal[i] * (planAlpha * 0.5 * vPlaneConf[i] * Vec3.Dot(cand - vPlaneOrigin[i], vPlaneNormal[i]));

                    if (cand.IsFinite && Vec3.Distance(cand, origCps[i, j]) <= maxAllowedMove)
                        nextCps[i, j] = cand;
                }
            }
            curCps = nextCps;
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = (double[])uKnots.Clone(),
            VKnots = (double[])vKnots.Clone(),
            ControlPoints = curCps,
            Weights = null
        };
    }

    private static Vec3[,] BuildDiscreteCoonsControlNet(Vec3[,] cps, double[] uGrev, double[] vGrev)
    {
        int uCount = cps.GetLength(0);
        int vCount = cps.GetLength(1);
        var res = (Vec3[,])cps.Clone();

        Vec3 p00 = cps[0, 0];
        Vec3 p10 = cps[uCount - 1, 0];
        Vec3 p01 = cps[0, vCount - 1];
        Vec3 p11 = cps[uCount - 1, vCount - 1];

        for (int i = 1; i <= uCount - 2; i++)
        {
            double s = uGrev[i];
            for (int j = 1; j <= vCount - 2; j++)
            {
                double t = vGrev[j];
                Vec3 loftV = cps[i, 0] * (1.0 - t) + cps[i, vCount - 1] * t;
                Vec3 loftU = cps[0, j] * (1.0 - s) + cps[uCount - 1, j] * s;
                Vec3 bilinear =
                    p00 * ((1.0 - s) * (1.0 - t)) +
                    p10 * (s * (1.0 - t)) +
                    p01 * ((1.0 - s) * t) +
                    p11 * (s * t);
                res[i, j] = loftV + loftU - bilinear;
            }
        }

        return res;
    }

    private static Vec3[,] EvaluateGrevilleNormals(BSplineSurfaceData surface, double[] uGrev, double[] vGrev)
    {
        int uCount = surface.UCount;
        int vCount = surface.VCount;
        var normals = new Vec3[uCount, vCount];
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                BSplineBasis.EvaluateSurface(surface, uGrev[i], vGrev[j], out _, out Vec3 su, out Vec3 sv, out _, out _, out _);
                Vec3 n = Vec3.Cross(su, sv);
                normals[i, j] = n.TryUnitize(out Vec3 unitN) ? unitN : Vec3.ZAxis;
            }
        }
        return normals;
    }

    private static void ComputeSectionPlanes(
        Vec3[,] cps,
        Vec3[,] coonsCps,
        Vec3[,] cvNormals,
        out Vec3[] uPlaneOrigin,
        out Vec3[] uPlaneNormal,
        out double[] uPlaneConf,
        out Vec3[] vPlaneOrigin,
        out Vec3[] vPlaneNormal,
        out double[] vPlaneConf)
    {
        int uCount = cps.GetLength(0);
        int vCount = cps.GetLength(1);

        uPlaneOrigin = new Vec3[vCount];
        uPlaneNormal = new Vec3[vCount];
        uPlaneConf = new double[vCount];
        for (int j = 1; j <= vCount - 2; j++)
        {
            Vec3 avgN = Vec3.Zero;
            for (int i = 0; i < uCount; i++) avgN += cvNormals[i, j];
            Vec3 chord = cps[uCount - 1, j] - cps[0, j];
            if (avgN.TryUnitize(out Vec3 nUnit) && chord.TryUnitize(out Vec3 cUnit))
            {
                Vec3 pn = Vec3.Cross(cUnit, nUnit);
                if (pn.TryUnitize(out Vec3 pnUnit, 1e-6))
                {
                    uPlaneOrigin[j] = cps[0, j];
                    uPlaneNormal[j] = pnUnit;

                    // Measure in-plane arch of the ideal Coons row relative to adjacent row spacing:
                    // straight boundaries yield confidence ~1.0; strongly arched boomerang boundaries damp smoothly
                    // so interior rows never collapse onto an arched boundary edge.
                    double maxArch = 0.0;
                    double minSpacing = double.MaxValue;
                    for (int i = 1; i <= uCount - 2; i++)
                    {
                        double arch = System.Math.Abs(Vec3.Dot(coonsCps[i, j] - uPlaneOrigin[j], pnUnit));
                        if (arch > maxArch) maxArch = arch;
                        double dPrev = Vec3.Distance(coonsCps[i, j], coonsCps[i, j - 1]);
                        double dNext = Vec3.Distance(coonsCps[i, j], coonsCps[i, j + 1]);
                        double sp = System.Math.Min(dPrev, dNext);
                        if (sp < minSpacing) minSpacing = sp;
                    }
                    double ratio = minSpacing > 1e-9 ? maxArch / minSpacing : 0.0;
                    uPlaneConf[j] = 1.0 / (1.0 + 25.0 * ratio * ratio);
                }
            }
        }

        vPlaneOrigin = new Vec3[uCount];
        vPlaneNormal = new Vec3[uCount];
        vPlaneConf = new double[uCount];
        for (int i = 1; i <= uCount - 2; i++)
        {
            Vec3 avgN = Vec3.Zero;
            for (int j = 0; j < vCount; j++) avgN += cvNormals[i, j];
            Vec3 chord = cps[i, vCount - 1] - cps[i, 0];
            if (avgN.TryUnitize(out Vec3 nUnit) && chord.TryUnitize(out Vec3 cUnit))
            {
                Vec3 pn = Vec3.Cross(cUnit, nUnit);
                if (pn.TryUnitize(out Vec3 pnUnit, 1e-6))
                {
                    vPlaneOrigin[i] = cps[i, 0];
                    vPlaneNormal[i] = pnUnit;

                    double maxArch = 0.0;
                    double minSpacing = double.MaxValue;
                    for (int j = 1; j <= vCount - 2; j++)
                    {
                        double arch = System.Math.Abs(Vec3.Dot(coonsCps[i, j] - vPlaneOrigin[i], pnUnit));
                        if (arch > maxArch) maxArch = arch;
                        double dPrev = Vec3.Distance(coonsCps[i, j], coonsCps[i - 1, j]);
                        double dNext = Vec3.Distance(coonsCps[i, j], coonsCps[i + 1, j]);
                        double sp = System.Math.Min(dPrev, dNext);
                        if (sp < minSpacing) minSpacing = sp;
                    }
                    double ratio = minSpacing > 1e-9 ? maxArch / minSpacing : 0.0;
                    vPlaneConf[i] = 1.0 / (1.0 + 25.0 * ratio * ratio);
                }
            }
        }
    }

    private static void AddVec3(double[] rhs, int blockIdx, Vec3 v)
    {
        int o = 3 * blockIdx;
        rhs[o] += v.X;
        rhs[o + 1] += v.Y;
        rhs[o + 2] += v.Z;
    }

    private static void AddSymIdentityMetric(double[,] hMat, int ka, int kb, double diagWeight)
    {
        int oa = 3 * ka;
        int ob = 3 * kb;
        hMat[oa, ob] += diagWeight;
        hMat[oa + 1, ob + 1] += diagWeight;
        hMat[oa + 2, ob + 2] += diagWeight;
        if (ka != kb)
        {
            hMat[ob, oa] += diagWeight;
            hMat[ob + 1, oa + 1] += diagWeight;
            hMat[ob + 2, oa + 2] += diagWeight;
        }
    }

    /// <summary>
    /// Adds symmetric 3x3 block (diagWeight * I + rank1Weight * v * v^T) to H[ka, kb] (and H[kb, ka] when ka != kb).
    /// </summary>
    private static void AddSymRank1Metric(double[,] hMat, int ka, int kb, double diagWeight, double rank1Weight, Vec3 v)
    {
        int oa = 3 * ka;
        int ob = 3 * kb;

        double m00 = diagWeight + rank1Weight * v.X * v.X;
        double m01 = rank1Weight * v.X * v.Y;
        double m02 = rank1Weight * v.X * v.Z;
        double m11 = diagWeight + rank1Weight * v.Y * v.Y;
        double m12 = rank1Weight * v.Y * v.Z;
        double m22 = diagWeight + rank1Weight * v.Z * v.Z;

        hMat[oa, ob] += m00;
        hMat[oa, ob + 1] += m01;
        hMat[oa, ob + 2] += m02;
        hMat[oa + 1, ob] += m01;
        hMat[oa + 1, ob + 1] += m11;
        hMat[oa + 1, ob + 2] += m12;
        hMat[oa + 2, ob] += m02;
        hMat[oa + 2, ob + 1] += m12;
        hMat[oa + 2, ob + 2] += m22;

        if (ka != kb)
        {
            hMat[ob, oa] += m00;
            hMat[ob, oa + 1] += m01;
            hMat[ob, oa + 2] += m02;
            hMat[ob + 1, oa] += m01;
            hMat[ob + 1, oa + 1] += m11;
            hMat[ob + 1, oa + 2] += m12;
            hMat[ob + 2, oa] += m02;
            hMat[ob + 2, oa + 1] += m12;
            hMat[ob + 2, oa + 2] += m22;
        }
    }

    private static void AddStencilRank1(
        double[,] hMat,
        double[] rhs,
        int nCtrl,
        Vec3 startPin,
        Vec3 endPin,
        int i0, double c0,
        int i1, double c1,
        int i2, double c2,
        double weight,
        Vec3 unitDir)
    {
        Span<int> idx = [i0, i1, i2];
        Span<double> coef = [c0, c1, c2];

        Vec3 fixedSum = Vec3.Zero;
        for (int t = 0; t < 3; t++)
        {
            if (idx[t] == 0) fixedSum += startPin * coef[t];
            else if (idx[t] == nCtrl - 1) fixedSum += endPin * coef[t];
        }

        double fixedProj = Vec3.Dot(fixedSum, unitDir);
        for (int a = 0; a < 3; a++)
        {
            if (idx[a] <= 0 || idx[a] >= nCtrl - 1) continue;
            int ka = idx[a] - 1;
            double ca = coef[a];
            AddVec3(rhs, ka, unitDir * (-weight * ca * fixedProj));

            for (int b = a; b < 3; b++)
            {
                if (idx[b] <= 0 || idx[b] >= nCtrl - 1) continue;
                int kb = idx[b] - 1;
                AddSymRank1Metric(hMat, ka, kb, 0.0, weight * ca * coef[b], unitDir);
            }
        }
    }

    private static void AddInteriorTripleTangential(
        double[,] hMat,
        double[] rhs,
        Vec3[,] cps,
        Vec3[,] coonsCps,
        int uCount,
        int vCount,
        int intV,
        (int I, int J) p0, double c0,
        (int I, int J) p1, double c1,
        (int I, int J) p2, double c2,
        double weight,
        Vec3 nUnit)
    {
        ReadOnlySpan<(int I, int J)> pts = [p0, p1, p2];
        ReadOnlySpan<double> coef = [c0, c1, c2];

        // Target stencil: c0*Q0 + c1*Q1 + c2*Q2 = c0*Coons0 + c1*Coons1 + c2*Coons2 (projected onto tangent plane).
        Vec3 targetStencil = Vec3.Zero;
        Vec3 fixedSum = Vec3.Zero;
        for (int t = 0; t < 3; t++)
        {
            targetStencil += coonsCps[pts[t].I, pts[t].J] * coef[t];
            if (IsBoundary(pts[t].I, pts[t].J, uCount, vCount))
                fixedSum += cps[pts[t].I, pts[t].J] * coef[t];
        }
        Vec3 diff = targetStencil - fixedSum;
        Vec3 ptRhs = diff - nUnit * Vec3.Dot(nUnit, diff);

        for (int a = 0; a < 3; a++)
        {
            if (IsBoundary(pts[a].I, pts[a].J, uCount, vCount)) continue;
            int ka = (pts[a].I - 1) * intV + (pts[a].J - 1);
            double ca = coef[a];
            AddVec3(rhs, ka, ptRhs * (weight * ca));

            for (int b = a; b < 3; b++)
            {
                if (IsBoundary(pts[b].I, pts[b].J, uCount, vCount)) continue;
                int kb = (pts[b].I - 1) * intV + (pts[b].J - 1);
                double w = weight * ca * coef[b];
                AddSymRank1Metric(hMat, ka, kb, w, -w, nUnit);
            }
        }
    }

    private static void AddInteriorQuadIsotropic(
        double[,] hMat,
        double[] rhs,
        Vec3[,] cps,
        int uCount,
        int vCount,
        int intV,
        (int I, int J) p0, double c0,
        (int I, int J) p1, double c1,
        (int I, int J) p2, double c2,
        (int I, int J) p3, double c3,
        double weight)
    {
        ReadOnlySpan<(int I, int J)> pts = [p0, p1, p2, p3];
        ReadOnlySpan<double> coef = [c0, c1, c2, c3];

        Vec3 fixedSum = Vec3.Zero;
        for (int t = 0; t < 4; t++)
        {
            if (IsBoundary(pts[t].I, pts[t].J, uCount, vCount))
                fixedSum += cps[pts[t].I, pts[t].J] * coef[t];
        }

        for (int a = 0; a < 4; a++)
        {
            if (IsBoundary(pts[a].I, pts[a].J, uCount, vCount)) continue;
            int ka = (pts[a].I - 1) * intV + (pts[a].J - 1);
            double ca = coef[a];
            AddVec3(rhs, ka, fixedSum * (-weight * ca));

            for (int b = a; b < 4; b++)
            {
                if (IsBoundary(pts[b].I, pts[b].J, uCount, vCount)) continue;
                int kb = (pts[b].I - 1) * intV + (pts[b].J - 1);
                AddSymIdentityMetric(hMat, ka, kb, weight * ca * coef[b]);
            }
        }
    }

    private static bool IsBoundary(int i, int j, int uCount, int vCount) =>
        i <= 0 || i >= uCount - 1 || j <= 0 || j >= vCount - 1;

    private static void ProjectPointOntoSurface(
        BSplineSurfaceData surface,
        Vec3 query,
        double startU,
        double startV,
        out Vec3 closestPt,
        out Vec3 unitNormal)
    {
        double u = System.Math.Clamp(startU, 0.0, 1.0);
        double v = System.Math.Clamp(startV, 0.0, 1.0);

        for (int iter = 0; iter < 5; iter++)
        {
            BSplineBasis.EvaluateSurface(surface, u, v, out Vec3 p, out Vec3 su, out Vec3 sv, out _, out _, out _);

            double a00 = Vec3.Dot(su, su);
            double a01 = Vec3.Dot(su, sv);
            double a11 = Vec3.Dot(sv, sv);
            double det = a00 * a11 - a01 * a01;
            if (det <= 1e-16)
                break;

            Vec3 diff = query - p;
            double b0 = Vec3.Dot(diff, su);
            double b1 = Vec3.Dot(diff, sv);
            double du = System.Math.Clamp((a11 * b0 - a01 * b1) / det, -0.25, 0.25);
            double dv = System.Math.Clamp((a00 * b1 - a01 * b0) / det, -0.25, 0.25);

            double nextU = System.Math.Clamp(u + du, 0.0, 1.0);
            double nextV = System.Math.Clamp(v + dv, 0.0, 1.0);
            double moveSq = (nextU - u) * (nextU - u) + (nextV - v) * (nextV - v);
            u = nextU;
            v = nextV;
            if (moveSq < 1e-14)
                break;
        }

        BSplineBasis.EvaluateSurface(surface, u, v, out closestPt, out Vec3 finalSu, out Vec3 finalSv, out _, out _, out _);
        Vec3 n = Vec3.Cross(finalSu, finalSv);
        unitNormal = n.TryUnitize(out Vec3 nHat) ? nHat : Vec3.ZAxis;
    }

    private static double MeasureSurfaceToSurfaceDeviation(BSplineSurfaceData sampleSurface, BSplineSurfaceData targetSurface)
    {
        const int n = 21;
        double maxErr = 0.0;
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            for (int j = 0; j < n; j++)
            {
                double v = (double)j / (n - 1);
                BSplineBasis.EvaluateSurface(sampleSurface, u, v, out Vec3 p, out _, out _, out _, out _, out _);
                ProjectPointOntoSurface(targetSurface, p, u, v, out Vec3 closest, out _);
                double err = Vec3.Distance(p, closest);
                if (err > maxErr)
                    maxErr = err;
            }
        }
        return maxErr;
    }

    private static double[,] BuildBasisMatrix(double[] parameters, int nCtrl, int degree, double[] knots)
    {
        int nSamples = parameters.Length;
        var mat = new double[nSamples, nCtrl];
        int stride = degree + 1;
        Span<double> buf = stride <= 32 ? stackalloc double[stride] : new double[stride];

        for (int s = 0; s < nSamples; s++)
        {
            double t = System.Math.Clamp(parameters[s], knots[degree], knots[nCtrl]);
            int span = BSplineBasis.FindSpan(nCtrl, degree, knots, t);
            BSplineBasis.EvaluateBasisDerivativesInto(span, t, degree, knots, 0, buf);
            int iStart = span - degree;
            for (int k = 0; k <= degree; k++)
                mat[s, iStart + k] = buf[k];
        }

        return mat;
    }

    private static void EnforceStrictMonotone(double[] p)
    {
        p[0] = 0.0;
        p[^1] = 1.0;
        const double minStep = 1e-6;
        for (int i = 1; i < p.Length - 1; i++)
        {
            if (!double.IsFinite(p[i]) || p[i] <= p[i - 1] + minStep)
                p[i] = System.Math.Min(p[i - 1] + minStep, 1.0 - minStep * (p.Length - 1 - i));
        }
    }

    private static void FillUniform(double[] p)
    {
        for (int i = 0; i < p.Length; i++)
            p[i] = (double)i / (p.Length - 1);
    }

    private static void ComputeUvBounds(
        TrimConvertBoundaryUv boundary,
        out double uMin,
        out double uSpan,
        out double vMin,
        out double vSpan)
    {
        double loU = double.MaxValue;
        double hiU = double.MinValue;
        double loV = double.MaxValue;
        double hiV = double.MinValue;

        void Include(UvPoint[] arr)
        {
            for (int i = 0; i < arr.Length; i++)
            {
                UvPoint p = arr[i];
                if (p.U < loU) loU = p.U;
                if (p.U > hiU) hiU = p.U;
                if (p.V < loV) loV = p.V;
                if (p.V > hiV) hiV = p.V;
            }
        }

        Include(boundary.South);
        Include(boundary.North);
        Include(boundary.West);
        Include(boundary.East);

        uMin = loU;
        vMin = loV;
        uSpan = System.Math.Max(hiU - loU, 1e-12);
        vSpan = System.Math.Max(hiV - loV, 1e-12);
    }

    private static TrimConvertBoundaryUv NormalizeBoundary(
        TrimConvertBoundaryUv boundary,
        double uMin,
        double uSpan,
        double vMin,
        double vSpan)
    {
        UvPoint[] Norm(UvPoint[] arr)
        {
            var res = new UvPoint[arr.Length];
            for (int i = 0; i < arr.Length; i++)
                res[i] = new UvPoint((arr[i].U - uMin) / uSpan, (arr[i].V - vMin) / vSpan);
            return res;
        }

        return new TrimConvertBoundaryUv
        {
            South = Norm(boundary.South),
            North = Norm(boundary.North),
            West = Norm(boundary.West),
            East = Norm(boundary.East)
        };
    }

    private static UvPoint[,] DenormalizeAndPinGrid(
        UvPoint[,] normGrid,
        TrimConvertBoundaryUv origBoundary,
        double uMin,
        double uSpan,
        double vMin,
        double vSpan)
    {
        int nu = normGrid.GetLength(0);
        int nv = normGrid.GetLength(1);
        var result = new UvPoint[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                UvPoint p = normGrid[i, j];
                result[i, j] = new UvPoint(uMin + p.U * uSpan, vMin + p.V * vSpan);
            }
        }
        PinBoundaries(result, origBoundary);
        return result;
    }

    private static void PinBoundaries(UvPoint[,] grid, TrimConvertBoundaryUv boundary)
    {
        int nu = boundary.Nu;
        int nv = boundary.Nv;
        for (int i = 0; i < nu; i++)
        {
            grid[i, 0] = boundary.South[i];
            grid[i, nv - 1] = boundary.North[i];
        }
        for (int j = 0; j < nv; j++)
        {
            grid[0, j] = boundary.West[j];
            grid[nu - 1, j] = boundary.East[j];
        }
    }

    private static void RunGaussSeidelSmoothing(UvPoint[,] grid, int iterations, double omega)
    {
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        for (int iter = 0; iter < iterations; iter++)
        {
            for (int i = 1; i < nu - 1; i++)
            {
                for (int j = 1; j < nv - 1; j++)
                {
                    UvPoint avg = (grid[i - 1, j] + grid[i + 1, j] + grid[i, j - 1] + grid[i, j + 1]) * 0.25;
                    UvPoint cur = grid[i, j];
                    grid[i, j] = cur + (avg - cur) * omega;
                }
            }
        }
    }

    private static void RunJacobiSmoothing(UvPoint[,] grid, int iterations)
    {
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        var next = (UvPoint[,])grid.Clone();
        for (int iter = 0; iter < iterations; iter++)
        {
            for (int i = 1; i < nu - 1; i++)
            {
                for (int j = 1; j < nv - 1; j++)
                    next[i, j] = (grid[i - 1, j] + grid[i + 1, j] + grid[i, j - 1] + grid[i, j + 1]) * 0.25;
            }
            Array.Copy(next, grid, next.Length);
        }
    }

    private static bool HasConsistentJacobianSign(UvPoint[,] grid)
    {
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        int expectedSign = 0;

        for (int i = 0; i < nu - 1; i++)
        {
            for (int j = 0; j < nv - 1; j++)
            {
                UvPoint p00 = grid[i, j];
                UvPoint p10 = grid[i + 1, j];
                UvPoint p01 = grid[i, j + 1];
                UvPoint p11 = grid[i + 1, j + 1];

                double detA = Cross2D(p10 - p00, p01 - p00);
                double detB = Cross2D(p11 - p10, p01 - p11);

                if (!CheckSign(detA, ref expectedSign) || !CheckSign(detB, ref expectedSign))
                    return false;
            }
        }

        return expectedSign != 0;
    }

    private static bool CheckSign(double det, ref int expectedSign)
    {
        if (!double.IsFinite(det) || System.Math.Abs(det) <= 1e-14)
            return false;
        int sign = det > 0.0 ? 1 : -1;
        if (expectedSign == 0)
        {
            expectedSign = sign;
            return true;
        }
        return sign == expectedSign;
    }

    private static double Cross2D(UvPoint a, UvPoint b) => a.U * b.V - a.V * b.U;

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
}
