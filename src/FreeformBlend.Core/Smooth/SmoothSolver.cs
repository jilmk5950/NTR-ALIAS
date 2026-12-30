using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Smooth;

/// <summary>
/// Rhino-independent Alias-style curvature-preserving NURBS smoother using Greville-weighted
/// Lagrange interpolation with tangential spacing harmonization and optional discrete Coons-Gordon blending.
/// </summary>
public static class SmoothSolver
{
    private const double SubStepFactorLimit = 0.20;
    private const double StepGain = 0.50;
    private const double TangentialWeight = 0.25;
    private const double LagrangeWeightLimit = 1.5;
    private const double DenomTolerance = 1e-9;
    private const double ModificationTolerance = 1e-12;
    private const int CurveDeviationSamples = 65;
    private const int SurfaceDeviationSamplesPerAxis = 21;

    /// <summary>
    /// Smooths the supplied curves and surfaces without mutating input instances.
    /// Degrees, knot vectors, and rational weights are preserved verbatim.
    /// </summary>
    public static SmoothSolveResult Solve(
        IReadOnlyList<BSplineCurveData>? curves,
        IReadOnlyList<BSplineSurfaceData>? surfaces,
        SmoothParameters parameters,
        int steps,
        IReadOnlyList<SmoothHullRowRef>? selectedHullRows = null)
    {
        parameters ??= SmoothParameters.Default;
        int effectiveSteps = System.Math.Clamp(steps, SmoothParameters.MinSteps, SmoothParameters.MaxSteps);

        int curveCount = curves?.Count ?? 0;
        int surfaceCount = surfaces?.Count ?? 0;

        var curveResults = curveCount > 0 ? new SmoothCurveResult[curveCount] : Array.Empty<SmoothCurveResult>();
        var surfaceResults = surfaceCount > 0 ? new SmoothSurfaceResult[surfaceCount] : Array.Empty<SmoothSurfaceResult>();

        double globalMaxCvDisp = 0.0;
        double globalMaxGeomDev = 0.0;

        double factor = parameters.EffectiveSmoothingFactor;
        int subSteps = System.Math.Max(1, (int)System.Math.Ceiling(factor / SubStepFactorLimit));
        double alphaSub = (StepGain * factor) / subSteps;
        double undo = parameters.EffectiveUndo;

        for (int i = 0; i < curveCount; i++)
        {
            var cr = SolveCurve(curves![i], i, parameters, effectiveSteps, subSteps, alphaSub, undo);
            curveResults[i] = cr;
            if (cr.MaxCvDisplacement > globalMaxCvDisp)
                globalMaxCvDisp = cr.MaxCvDisplacement;
            if (cr.MaxCurveDeviation > globalMaxGeomDev)
                globalMaxGeomDev = cr.MaxCurveDeviation;
        }

        for (int i = 0; i < surfaceCount; i++)
        {
            var sr = SolveSurface(surfaces![i], i, parameters, effectiveSteps, subSteps, alphaSub, undo, selectedHullRows);
            surfaceResults[i] = sr;
            if (sr.MaxCvDisplacement > globalMaxCvDisp)
                globalMaxCvDisp = sr.MaxCvDisplacement;
            if (sr.MaxSurfaceDeviation > globalMaxGeomDev)
                globalMaxGeomDev = sr.MaxSurfaceDeviation;
        }

        return new SmoothSolveResult
        {
            Success = true,
            ErrorMessage = string.Empty,
            StepsApplied = effectiveSteps,
            Curves = curveResults,
            Surfaces = surfaceResults,
            MaxCvDisplacement = globalMaxCvDisp,
            MaxGeometryDeviation = globalMaxGeomDev
        };
    }

    /// <summary>
    /// Computes the discrete Coons-Gordon interior net on Greville abscissae while keeping all four
    /// boundary rows/columns identical to <paramref name="controlPoints"/>.
    /// Matches the discrete Coons construction in SquareSolver.
    /// </summary>
    public static Vec3[,] ComputeCoonsGordonNet(Vec3[,] controlPoints, double[] grevilleU, double[] grevilleV)
    {
        ArgumentNullException.ThrowIfNull(controlPoints);
        ArgumentNullException.ThrowIfNull(grevilleU);
        ArgumentNullException.ThrowIfNull(grevilleV);

        int nU = controlPoints.GetLength(0);
        int nV = controlPoints.GetLength(1);
        if (grevilleU.Length != nU)
            throw new ArgumentException("grevilleU length must match controlPoints U dimension.", nameof(grevilleU));
        if (grevilleV.Length != nV)
            throw new ArgumentException("grevilleV length must match controlPoints V dimension.", nameof(grevilleV));

        var result = (Vec3[,])controlPoints.Clone();
        if (nU < 3 || nV < 3)
            return result;

        double[] uNorm = NormalizeGreville(grevilleU);
        double[] vNorm = NormalizeGreville(grevilleV);

        Vec3 p00 = controlPoints[0, 0];
        Vec3 p10 = controlPoints[nU - 1, 0];
        Vec3 p01 = controlPoints[0, nV - 1];
        Vec3 p11 = controlPoints[nU - 1, nV - 1];

        for (int i = 1; i < nU - 1; i++)
        {
            double a = uNorm[i];
            double oma = 1.0 - a;
            for (int j = 1; j < nV - 1; j++)
            {
                double b = vNorm[j];
                double omb = 1.0 - b;

                Vec3 ruledV = controlPoints[i, 0] * omb + controlPoints[i, nV - 1] * b;
                Vec3 ruledU = controlPoints[0, j] * oma + controlPoints[nU - 1, j] * a;
                Vec3 bilinear = p00 * (oma * omb) + p10 * (a * omb) + p01 * (oma * b) + p11 * (a * b);
                result[i, j] = ruledV + ruledU - bilinear;
            }
        }

        return result;
    }

    private static SmoothCurveResult SolveCurve(
        BSplineCurveData curve,
        int curveIndex,
        SmoothParameters parameters,
        int effectiveSteps,
        int subSteps,
        double alphaSub,
        double undo)
    {
        var orig = curve.ControlPoints;
        int n = orig.Length;

        if (effectiveSteps <= 0 || n < 3)
            return UnmodifiedCurveResult(curveIndex, curve);

        bool isClosed = IsClosedLoop(orig);
        int lockCount = isClosed ? 0 : (parameters.FixedEdges ? parameters.LockedBoundaryRows : 1);
        if (!isClosed && 2 * lockCount >= n)
            return UnmodifiedCurveResult(curveIndex, curve);

        double[] greville = BSplineBasis.ComputeGrevilleAbscissae(n, curve.Degree, curve.Knots);
        var cur = (Vec3[])orig.Clone();
        var next = new Vec3[n];

        int totalSubSteps = effectiveSteps * subSteps;
        for (int s = 0; s < totalSubSteps; s++)
        {
            Array.Copy(cur, next, n);

            if (isClosed)
            {
                int period = n - 1;
                for (int i = 0; i < period; i++)
                {
                    Vec3 target = ComputeChainTarget(cur, greville, i, isClosed: true);
                    next[i] = Vec3.Lerp(cur[i], target, alphaSub);
                }
                next[n - 1] = next[0];
            }
            else
            {
                for (int i = lockCount; i < n - lockCount; i++)
                {
                    Vec3 target = ComputeChainTarget(cur, greville, i, isClosed: false);
                    next[i] = Vec3.Lerp(cur[i], target, alphaSub);
                }
            }

            (cur, next) = (next, cur);
        }

        var finalCps = new Vec3[n];
        double maxDisp = 0.0;
        for (int i = 0; i < n; i++)
        {
            finalCps[i] = Vec3.Lerp(orig[i], cur[i], undo);
            double d = Vec3.Distance(orig[i], finalCps[i]);
            if (d > maxDisp)
                maxDisp = d;
        }

        bool wasModified = maxDisp > ModificationTolerance;
        var outCurve = new BSplineCurveData
        {
            Degree = curve.Degree,
            Knots = (double[])curve.Knots.Clone(),
            ControlPoints = finalCps,
            Weights = curve.Weights != null ? (double[])curve.Weights.Clone() : null
        };

        double maxDev = 0.0;
        Vec3 maxOrigPt = Vec3.Zero;
        Vec3 maxMovedPt = Vec3.Zero;
        if (parameters.CheckDeviation && wasModified)
        {
            EvaluateCurveDeviation(curve, outCurve, out maxDev, out maxOrigPt, out maxMovedPt);
        }

        return new SmoothCurveResult
        {
            CurveIndex = curveIndex,
            Curve = outCurve,
            MaxCvDisplacement = maxDisp,
            MaxCurveDeviation = maxDev,
            MaxDeviationOriginalPoint = maxOrigPt,
            MaxDeviationMovedPoint = maxMovedPt,
            WasModified = wasModified
        };
    }

    private static SmoothSurfaceResult SolveSurface(
        BSplineSurfaceData surface,
        int surfaceIndex,
        SmoothParameters parameters,
        int effectiveSteps,
        int subSteps,
        double alphaSub,
        double undo,
        IReadOnlyList<SmoothHullRowRef>? selectedHullRows)
    {
        var orig = surface.ControlPoints;
        int nU = orig.GetLength(0);
        int nV = orig.GetLength(1);

        if (effectiveSteps <= 0 || nU < 2 || nV < 2)
            return UnmodifiedSurfaceResult(surfaceIndex, surface);

        double[] grevilleU = BSplineBasis.ComputeGrevilleAbscissae(nU, surface.UDegree, surface.UKnots);
        double[] grevilleV = BSplineBasis.ComputeGrevilleAbscissae(nV, surface.VDegree, surface.VKnots);

        bool uClosed = IsSurfaceClosedU(orig);
        bool vClosed = IsSurfaceClosedV(orig);

        var cur = (Vec3[,])orig.Clone();
        var next = new Vec3[nU, nV];
        bool anyMovable = false;

        if (parameters.TargetScope == SmoothTargetScope.HullRows)
        {
            var selectedU = new HashSet<int>();
            var selectedV = new HashSet<int>();
            if (selectedHullRows != null)
            {
                for (int r = 0; r < selectedHullRows.Count; r++)
                {
                    var h = selectedHullRows[r];
                    if (h.SurfaceIndex != surfaceIndex)
                        continue;

                    if (h.Direction == SmoothHullDirection.U)
                    {
                        if (h.RowIndex >= 0 && h.RowIndex < nV && nU >= 3)
                            selectedU.Add(h.RowIndex);
                    }
                    else if (h.Direction == SmoothHullDirection.V)
                    {
                        if (h.RowIndex >= 0 && h.RowIndex < nU && nV >= 3)
                            selectedV.Add(h.RowIndex);
                    }
                }
            }

            if (selectedU.Count == 0 && selectedV.Count == 0)
                return UnmodifiedSurfaceResult(surfaceIndex, surface);

            int lockRow = System.Math.Max(1, parameters.LockedBoundaryRows);
            bool[] movableUIdx = BuildMovableMask(nU, uClosed, lockRow);
            bool[] movableVIdx = BuildMovableMask(nV, vClosed, lockRow);

            var uRowBuf = new Vec3[nU];
            var vRowBuf = new Vec3[nV];

            int totalSubSteps = effectiveSteps * subSteps;
            for (int s = 0; s < totalSubSteps; s++)
            {
                Array.Copy(cur, next, nU * nV);

                // Accumulate targets symmetrically so intersections of selected U and V rows average cleanly.
                var targetSum = new Vec3[nU, nV];
                var targetCount = new int[nU, nV];

                foreach (int j in selectedU)
                {
                    for (int i = 0; i < nU; i++)
                        uRowBuf[i] = cur[i, j];

                    int iEnd = uClosed ? nU - 1 : nU;
                    for (int i = 0; i < iEnd; i++)
                    {
                        if (!movableUIdx[i])
                            continue;
                        targetSum[i, j] += ComputeChainTarget(uRowBuf, grevilleU, i, uClosed);
                        targetCount[i, j]++;
                        anyMovable = true;
                    }
                }

                foreach (int i in selectedV)
                {
                    for (int j = 0; j < nV; j++)
                        vRowBuf[j] = cur[i, j];

                    int jEnd = vClosed ? nV - 1 : nV;
                    for (int j = 0; j < jEnd; j++)
                    {
                        if (!movableVIdx[j])
                            continue;
                        targetSum[i, j] += ComputeChainTarget(vRowBuf, grevilleV, j, vClosed);
                        targetCount[i, j]++;
                        anyMovable = true;
                    }
                }

                for (int i = 0; i < nU; i++)
                {
                    for (int j = 0; j < nV; j++)
                    {
                        int c = targetCount[i, j];
                        if (c == 0)
                            continue;
                        Vec3 target = targetSum[i, j] / c;
                        next[i, j] = Vec3.Lerp(cur[i, j], target, alphaSub);
                    }
                }

                EnforceSurfaceSeamClosure(next, uClosed, vClosed);
                (cur, next) = (next, cur);
            }
        }
        else
        {
            if (!parameters.SmoothU && !parameters.SmoothV)
                return UnmodifiedSurfaceResult(surfaceIndex, surface);

            bool smoothU = parameters.SmoothU && nU >= 3;
            bool smoothV = parameters.SmoothV && nV >= 3;
            if (!smoothU && !smoothV)
                return UnmodifiedSurfaceResult(surfaceIndex, surface);

            double edgeInf = parameters.FixedEdges ? parameters.EffectiveEdgeInfluence : 0.0;
            Vec3[,]? coonsNet = edgeInf > 0.0
                ? ComputeCoonsGordonNet(orig, grevilleU, grevilleV)
                : null;

            int lockCount = parameters.FixedEdges ? parameters.LockedBoundaryRows : 0;
            var uRowBuf = new Vec3[nU];
            var vRowBuf = new Vec3[nV];

            int iLimit = uClosed ? nU - 1 : nU;
            int jLimit = vClosed ? nV - 1 : nV;

            int totalSubSteps = effectiveSteps * subSteps;
            for (int s = 0; s < totalSubSteps; s++)
            {
                Array.Copy(cur, next, nU * nV);

                // Pre-extract rows/columns as targets are computed for maximum cache locality and true Jacobi sync.
                var targetU = smoothU ? new Vec3[nU, nV] : null;
                var targetV = smoothV ? new Vec3[nU, nV] : null;

                if (smoothU)
                {
                    for (int j = 0; j < jLimit; j++)
                    {
                        for (int i = 0; i < nU; i++)
                            uRowBuf[i] = cur[i, j];

                        for (int i = 0; i < iLimit; i++)
                        {
                            if (!uClosed && (i == 0 || i == nU - 1))
                                continue;
                            targetU![i, j] = ComputeChainTarget(uRowBuf, grevilleU, i, uClosed);
                        }
                    }
                }

                if (smoothV)
                {
                    for (int i = 0; i < iLimit; i++)
                    {
                        for (int j = 0; j < nV; j++)
                            vRowBuf[j] = cur[i, j];

                        for (int j = 0; j < jLimit; j++)
                        {
                            if (!vClosed && (j == 0 || j == nV - 1))
                                continue;
                            targetV![i, j] = ComputeChainTarget(vRowBuf, grevilleV, j, vClosed);
                        }
                    }
                }

                for (int i = 0; i < iLimit; i++)
                {
                    bool isOpenUEdge = !uClosed && (i == 0 || i == nU - 1);
                    bool isLockedU = parameters.FixedEdges && !uClosed && (i < lockCount || i >= nU - lockCount);

                    for (int j = 0; j < jLimit; j++)
                    {
                        bool isOpenVEdge = !vClosed && (j == 0 || j == nV - 1);
                        bool isLockedV = parameters.FixedEdges && !vClosed && (j < lockCount || j >= nV - lockCount);

                        if (parameters.FixedEdges)
                        {
                            if (isLockedU || isLockedV)
                                continue;

                            Vec3 targetInt;
                            if (smoothU && smoothV)
                                targetInt = (targetU![i, j] + targetV![i, j]) * 0.5;
                            else if (smoothU)
                                targetInt = targetU![i, j];
                            else
                                targetInt = targetV![i, j];

                            if (coonsNet != null && edgeInf > 0.0)
                                targetInt = Vec3.Lerp(targetInt, coonsNet[i, j], edgeInf);

                            next[i, j] = Vec3.Lerp(cur[i, j], targetInt, alphaSub);
                            anyMovable = true;
                        }
                        else
                        {
                            // Free edges: pin corners on open axes, smooth boundary edges along their own axis.
                            if (isOpenUEdge && isOpenVEdge)
                                continue;

                            bool useU = smoothU && !isOpenUEdge;
                            bool useV = smoothV && !isOpenVEdge;
                            if (!useU && !useV)
                                continue;

                            Vec3 target;
                            if (useU && useV)
                                target = (targetU![i, j] + targetV![i, j]) * 0.5;
                            else if (useU)
                                target = targetU![i, j];
                            else
                                target = targetV![i, j];

                            next[i, j] = Vec3.Lerp(cur[i, j], target, alphaSub);
                            anyMovable = true;
                        }
                    }
                }

                EnforceSurfaceSeamClosure(next, uClosed, vClosed);
                (cur, next) = (next, cur);
            }
        }

        if (!anyMovable)
            return UnmodifiedSurfaceResult(surfaceIndex, surface);

        var finalCps = new Vec3[nU, nV];
        double maxDisp = 0.0;
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                finalCps[i, j] = Vec3.Lerp(orig[i, j], cur[i, j], undo);
                double d = Vec3.Distance(orig[i, j], finalCps[i, j]);
                if (d > maxDisp)
                    maxDisp = d;
            }
        }

        bool wasModified = maxDisp > ModificationTolerance;
        var outSurface = new BSplineSurfaceData
        {
            UDegree = surface.UDegree,
            VDegree = surface.VDegree,
            UKnots = (double[])surface.UKnots.Clone(),
            VKnots = (double[])surface.VKnots.Clone(),
            ControlPoints = finalCps,
            Weights = surface.Weights != null ? (double[,])surface.Weights.Clone() : null
        };

        double maxDev = 0.0;
        Vec3 maxOrigPt = Vec3.Zero;
        Vec3 maxMovedPt = Vec3.Zero;
        if (parameters.CheckDeviation && wasModified)
        {
            EvaluateSurfaceDeviation(surface, outSurface, out maxDev, out maxOrigPt, out maxMovedPt);
        }

        return new SmoothSurfaceResult
        {
            SurfaceIndex = surfaceIndex,
            Surface = outSurface,
            MaxCvDisplacement = maxDisp,
            MaxSurfaceDeviation = maxDev,
            MaxDeviationOriginalPoint = maxOrigPt,
            MaxDeviationMovedPoint = maxMovedPt,
            WasModified = wasModified
        };
    }

    /// <summary>
    /// Computes the curvature-preserving Lagrange target point plus tangential spacing harmonization
    /// for index <paramref name="i"/> of a 1D control-point chain.
    /// </summary>
    private static Vec3 ComputeChainTarget(Vec3[] pts, double[] g, int i, bool isClosed)
    {
        int n = pts.Length;

        if (isClosed)
        {
            int period = n - 1;
            double gSpan = g[period] - g[0];
            if (gSpan <= 1e-12)
                gSpan = 1.0;

            int iM2 = WrapIndex(i - 2, period, out int sM2);
            int iM1 = WrapIndex(i - 1, period, out int sM1);
            int iP1 = WrapIndex(i + 1, period, out int sP1);
            int iP2 = WrapIndex(i + 2, period, out int sP2);

            double tI = g[i];
            double t0 = g[iM2] + sM2 * gSpan;
            double t1 = g[iM1] + sM1 * gSpan;
            double t2 = g[iP1] + sP1 * gSpan;
            double t3 = g[iP2] + sP2 * gSpan;

            return ComputeInteriorCubicTarget(pts[i], pts[iM2], pts[iM1], pts[iP1], pts[iP2], tI, t0, t1, t2, t3);
        }

        if (n == 3)
        {
            // Only interior index i == 1 can be movable.
            double denom = g[2] - g[0];
            double r = System.Math.Abs(denom) > DenomTolerance ? (g[1] - g[0]) / denom : 0.5;
            return Vec3.Lerp(pts[0], pts[2], r);
        }

        if (i == 1)
        {
            // Near-start 3-point Lagrange quadratic through (0, 2, 3) plus tangential spacing toward (0, 2).
            Vec3 pQuad = ComputeLagrange3(
                pts[0], pts[2], pts[3],
                g[1], g[0], g[2], g[3],
                1.0 / 3.0, 1.0, -1.0 / 3.0);
            Vec3 tanDelta = ComputeTangentialDelta(pts[1], pts[0], pts[2], g[1], g[0], g[2]);
            return pQuad + tanDelta * TangentialWeight;
        }

        if (i == n - 2)
        {
            // Near-end 3-point Lagrange quadratic through (n-1, n-3, n-4) plus tangential spacing toward (n-3, n-1).
            Vec3 pQuad = ComputeLagrange3(
                pts[n - 1], pts[n - 3], pts[n - 4],
                g[n - 2], g[n - 1], g[n - 3], g[n - 4],
                1.0 / 3.0, 1.0, -1.0 / 3.0);
            Vec3 tanDelta = ComputeTangentialDelta(pts[n - 2], pts[n - 3], pts[n - 1], g[n - 2], g[n - 3], g[n - 1]);
            return pQuad + tanDelta * TangentialWeight;
        }

        return ComputeInteriorCubicTarget(
            pts[i], pts[i - 2], pts[i - 1], pts[i + 1], pts[i + 2],
            g[i], g[i - 2], g[i - 1], g[i + 1], g[i + 2]);
    }

    private static Vec3 ComputeInteriorCubicTarget(
        Vec3 pCur, Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3,
        double tI, double t0, double t1, double t2, double t3)
    {
        Vec3 pCubic = ComputeLagrange4(
            p0, p1, p2, p3,
            tI, t0, t1, t2, t3,
            -1.0 / 6.0, 2.0 / 3.0, 2.0 / 3.0, -1.0 / 6.0);
        Vec3 tanDelta = ComputeTangentialDelta(pCur, p1, p2, tI, t1, t2);
        return pCubic + tanDelta * TangentialWeight;
    }

    private static Vec3 ComputeLagrange4(
        Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3,
        double tI, double t0, double t1, double t2, double t3,
        double fb0, double fb1, double fb2, double fb3)
    {
        double d01 = t0 - t1, d02 = t0 - t2, d03 = t0 - t3;
        double d12 = t1 - t2, d13 = t1 - t3, d23 = t2 - t3;

        if (System.Math.Abs(d01) < DenomTolerance || System.Math.Abs(d02) < DenomTolerance ||
            System.Math.Abs(d03) < DenomTolerance || System.Math.Abs(d12) < DenomTolerance ||
            System.Math.Abs(d13) < DenomTolerance || System.Math.Abs(d23) < DenomTolerance)
        {
            return p0 * fb0 + p1 * fb1 + p2 * fb2 + p3 * fb3;
        }

        double u0 = tI - t0;
        double u1 = tI - t1;
        double u2 = tI - t2;
        double u3 = tI - t3;

        double w0 = (u1 * u2 * u3) / (d01 * d02 * d03);
        double w1 = (u0 * u2 * u3) / (-d01 * d12 * d13);
        double w2 = (u0 * u1 * u3) / (d02 * d12 * d23);
        double w3 = (u0 * u1 * u2) / (-d03 * d13 * d23);

        if (!double.IsFinite(w0) || !double.IsFinite(w1) || !double.IsFinite(w2) || !double.IsFinite(w3) ||
            System.Math.Abs(w0) > LagrangeWeightLimit || System.Math.Abs(w1) > LagrangeWeightLimit ||
            System.Math.Abs(w2) > LagrangeWeightLimit || System.Math.Abs(w3) > LagrangeWeightLimit)
        {
            return p0 * fb0 + p1 * fb1 + p2 * fb2 + p3 * fb3;
        }

        return p0 * w0 + p1 * w1 + p2 * w2 + p3 * w3;
    }

    private static Vec3 ComputeLagrange3(
        Vec3 p0, Vec3 p1, Vec3 p2,
        double tI, double t0, double t1, double t2,
        double fb0, double fb1, double fb2)
    {
        double d01 = t0 - t1, d02 = t0 - t2, d12 = t1 - t2;
        if (System.Math.Abs(d01) < DenomTolerance ||
            System.Math.Abs(d02) < DenomTolerance ||
            System.Math.Abs(d12) < DenomTolerance)
        {
            return p0 * fb0 + p1 * fb1 + p2 * fb2;
        }

        double u0 = tI - t0;
        double u1 = tI - t1;
        double u2 = tI - t2;

        double w0 = (u1 * u2) / (d01 * d02);
        double w1 = (u0 * u2) / (-d01 * d12);
        double w2 = (u0 * u1) / (d02 * d12);

        if (!double.IsFinite(w0) || !double.IsFinite(w1) || !double.IsFinite(w2) ||
            System.Math.Abs(w0) > LagrangeWeightLimit || System.Math.Abs(w1) > LagrangeWeightLimit ||
            System.Math.Abs(w2) > LagrangeWeightLimit)
        {
            return p0 * fb0 + p1 * fb1 + p2 * fb2;
        }

        return p0 * w0 + p1 * w1 + p2 * w2;
    }

    private static Vec3 ComputeTangentialDelta(Vec3 pCur, Vec3 pPrev, Vec3 pNext, double tI, double tPrev, double tNext)
    {
        double denom = tNext - tPrev;
        double r = System.Math.Abs(denom) > DenomTolerance ? (tI - tPrev) / denom : 0.5;
        Vec3 pLin = Vec3.Lerp(pPrev, pNext, r);
        Vec3 chord = pNext - pPrev;
        if (!chord.TryUnitize(out Vec3 tHat))
            return Vec3.Zero;

        return tHat * Vec3.Dot(pLin - pCur, tHat);
    }

    private static int WrapIndex(int idx, int period, out int shift)
    {
        shift = 0;
        int m = idx;
        while (m < 0)
        {
            m += period;
            shift--;
        }
        while (m >= period)
        {
            m -= period;
            shift++;
        }
        return m;
    }

    private static bool IsClosedLoop(Vec3[] pts)
    {
        int n = pts.Length;
        if (n < 4)
            return false;

        double totalLen = 0.0;
        for (int i = 0; i < n - 1; i++)
            totalLen += Vec3.Distance(pts[i], pts[i + 1]);

        double tol = 1e-6 * System.Math.Max(1.0, totalLen / n);
        return Vec3.Distance(pts[0], pts[n - 1]) <= tol;
    }

    private static bool IsSurfaceClosedU(Vec3[,] cps)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        if (nU < 4)
            return false;

        var row = new Vec3[nU];
        for (int j = 0; j < nV; j++)
        {
            for (int i = 0; i < nU; i++)
                row[i] = cps[i, j];
            if (!IsClosedLoop(row))
                return false;
        }
        return true;
    }

    private static bool IsSurfaceClosedV(Vec3[,] cps)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        if (nV < 4)
            return false;

        var col = new Vec3[nV];
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
                col[j] = cps[i, j];
            if (!IsClosedLoop(col))
                return false;
        }
        return true;
    }

    private static bool[] BuildMovableMask(int n, bool isClosed, int lockCount)
    {
        var mask = new bool[n];
        if (isClosed)
        {
            for (int i = 0; i < n - 1; i++)
                mask[i] = true;
            return mask;
        }

        if (2 * lockCount >= n)
            return mask;

        for (int i = lockCount; i < n - lockCount; i++)
            mask[i] = true;
        return mask;
    }

    private static void EnforceSurfaceSeamClosure(Vec3[,] cps, bool uClosed, bool vClosed)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        if (uClosed)
        {
            for (int j = 0; j < nV; j++)
                cps[nU - 1, j] = cps[0, j];
        }
        if (vClosed)
        {
            for (int i = 0; i < nU; i++)
                cps[i, nV - 1] = cps[i, 0];
        }
    }

    private static double[] NormalizeGreville(double[] g)
    {
        int n = g.Length;
        var norm = new double[n];
        double g0 = g[0];
        double span = g[n - 1] - g0;
        if (span <= 1e-12)
        {
            double inv = n > 1 ? 1.0 / (n - 1) : 1.0;
            for (int i = 0; i < n; i++)
                norm[i] = i * inv;
            return norm;
        }

        if (System.Math.Abs(g0) <= 1e-12 && System.Math.Abs(span - 1.0) <= 1e-12)
        {
            Array.Copy(g, norm, n);
            return norm;
        }

        double invSpan = 1.0 / span;
        for (int i = 0; i < n; i++)
            norm[i] = (g[i] - g0) * invSpan;
        return norm;
    }

    private static void EvaluateCurveDeviation(
        BSplineCurveData original,
        BSplineCurveData smoothed,
        out double maxDeviation,
        out Vec3 maxOrigPoint,
        out Vec3 maxMovedPoint)
    {
        maxDeviation = 0.0;
        maxOrigPoint = Vec3.Zero;
        maxMovedPoint = Vec3.Zero;

        double tMin = original.Knots[original.Degree];
        double tMax = original.Knots[original.Count];
        double span = tMax - tMin;

        for (int s = 0; s < CurveDeviationSamples; s++)
        {
            double frac = (double)s / (CurveDeviationSamples - 1);
            double t = tMin + frac * span;
            BSplineBasis.EvaluateCurveRational(original, t, out Vec3 p0, out _, out _, out _);
            BSplineBasis.EvaluateCurveRational(smoothed, t, out Vec3 p1, out _, out _, out _);
            double d = Vec3.Distance(p0, p1);
            if (d > maxDeviation)
            {
                maxDeviation = d;
                maxOrigPoint = p0;
                maxMovedPoint = p1;
            }
        }
    }

    private static void EvaluateSurfaceDeviation(
        BSplineSurfaceData original,
        BSplineSurfaceData smoothed,
        out double maxDeviation,
        out Vec3 maxOrigPoint,
        out Vec3 maxMovedPoint)
    {
        maxDeviation = 0.0;
        maxOrigPoint = Vec3.Zero;
        maxMovedPoint = Vec3.Zero;

        double uMin = original.UKnots[original.UDegree];
        double uMax = original.UKnots[original.UCount];
        double vMin = original.VKnots[original.VDegree];
        double vMax = original.VKnots[original.VCount];
        double uSpan = uMax - uMin;
        double vSpan = vMax - vMin;

        for (int iu = 0; iu < SurfaceDeviationSamplesPerAxis; iu++)
        {
            double u = uMin + ((double)iu / (SurfaceDeviationSamplesPerAxis - 1)) * uSpan;
            for (int iv = 0; iv < SurfaceDeviationSamplesPerAxis; iv++)
            {
                double v = vMin + ((double)iv / (SurfaceDeviationSamplesPerAxis - 1)) * vSpan;
                BSplineBasis.EvaluateSurfaceRational(original, u, v, out Vec3 p0, out _, out _, out _, out _, out _);
                BSplineBasis.EvaluateSurfaceRational(smoothed, u, v, out Vec3 p1, out _, out _, out _, out _, out _);
                double d = Vec3.Distance(p0, p1);
                if (d > maxDeviation)
                {
                    maxDeviation = d;
                    maxOrigPoint = p0;
                    maxMovedPoint = p1;
                }
            }
        }
    }

    private static SmoothCurveResult UnmodifiedCurveResult(int curveIndex, BSplineCurveData curve) => new()
    {
        CurveIndex = curveIndex,
        Curve = new BSplineCurveData
        {
            Degree = curve.Degree,
            Knots = (double[])curve.Knots.Clone(),
            ControlPoints = (Vec3[])curve.ControlPoints.Clone(),
            Weights = curve.Weights != null ? (double[])curve.Weights.Clone() : null
        },
        MaxCvDisplacement = 0.0,
        MaxCurveDeviation = 0.0,
        MaxDeviationOriginalPoint = Vec3.Zero,
        MaxDeviationMovedPoint = Vec3.Zero,
        WasModified = false
    };

    private static SmoothSurfaceResult UnmodifiedSurfaceResult(int surfaceIndex, BSplineSurfaceData surface) => new()
    {
        SurfaceIndex = surfaceIndex,
        Surface = new BSplineSurfaceData
        {
            UDegree = surface.UDegree,
            VDegree = surface.VDegree,
            UKnots = (double[])surface.UKnots.Clone(),
            VKnots = (double[])surface.VKnots.Clone(),
            ControlPoints = (Vec3[,])surface.ControlPoints.Clone(),
            Weights = surface.Weights != null ? (double[,])surface.Weights.Clone() : null
        },
        MaxCvDisplacement = 0.0,
        MaxSurfaceDeviation = 0.0,
        MaxDeviationOriginalPoint = Vec3.Zero,
        MaxDeviationMovedPoint = Vec3.Zero,
        WasModified = false
    };
}
