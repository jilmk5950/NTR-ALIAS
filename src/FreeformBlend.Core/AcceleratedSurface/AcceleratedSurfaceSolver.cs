using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.AcceleratedSurface;

/// <summary>
/// Pure-C# non-rational B-Spline math kernel for Alias 2026.1 Accelerated Surface.
/// Guarantees strict non-rational output (Weights == null) and zero RhinoCommon dependencies.
/// </summary>
public static class AcceleratedSurfaceSolver
{
    private const double MaxTiltRadians = 75.0 * System.Math.PI / 180.0;
    private const int MaxAutoUSpans = 32;
    private const double MinFirstStation = 0.05;
    private const double MinStationStep = 0.03;

    private static readonly int[] AutoUSpanProbes = { 2, 4, 8, 12, 16, 24 };

    private static int ComputeMaxSafeSpans(int sampleCount, int degree)
    {
        return System.Math.Max(1, System.Math.Min(MaxAutoUSpans, (sampleCount - 1) / (degree + 1)));
    }

    /// <summary>
    /// Computes strictly monotone normalized V station parameters t[0..vCount-1] with t[0] = 0 and t[vCount-1] = 1.
    /// - At formFactor == 1.0: exact uniform spacing t[k] = k / (vCount - 1).
    /// - At formFactor &gt; 1.0: pushes interior stations toward 1.0 (flatter lead-in, tighter acceleration at input edge).
    /// - At formFactor &lt; 1.0: pulls interior stations toward 0.0 (earlier, gentler acceleration).
    /// </summary>
    public static double[] ComputeNormalizedVStations(int vCount, int continuityOrder, double formFactor)
    {
        if (vCount < 2)
            throw new ArgumentOutOfRangeException(nameof(vCount), "vCount must be >= 2.");

        _ = continuityOrder;
        var t = new double[vCount];
        t[0] = 0.0;
        t[vCount - 1] = 1.0;

        if (vCount == 2)
            return t;

        double ff = System.Math.Clamp(formFactor, 0.1, 2.0);
        int intervals = vCount - 1;

        if (System.Math.Abs(ff - 1.0) < 1e-12)
        {
            for (int k = 1; k < intervals; k++)
                t[k] = (double)k / intervals;
            return t;
        }

        // Smooth monotone power warp:
        // ff > 1 => exponent < 1 => u^exponent > u (pushed toward 1.0)
        // ff < 1 => exponent > 1 => u^exponent < u (pulled toward 0.0)
        double exponent = System.Math.Pow(0.55, ff - 1.0);
        for (int k = 1; k < intervals; k++)
        {
            double u = (double)k / intervals;
            t[k] = System.Math.Pow(u, exponent);
        }

        // Enforce safe minimum spacing for numerical G2/G3 stability when feasible.
        double maxFeasibleStep = 0.5 / intervals;
        double minFirst = System.Math.Min(MinFirstStation, maxFeasibleStep);
        double minStep = System.Math.Min(MinStationStep, maxFeasibleStep);

        if (t[1] < minFirst)
            t[1] = minFirst;

        for (int k = 2; k < intervals; k++)
        {
            double lower = t[k - 1] + minStep;
            if (t[k] < lower)
                t[k] = lower;
        }

        for (int k = intervals - 1; k >= 1; k--)
        {
            double upper = t[k + 1] - minStep;
            if (t[k] > upper)
                t[k] = upper;
        }

        return t;
    }

    public static AcceleratedSurfaceSolveResult Solve(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance = 1e-3)
    {
        ArgumentNullException.ThrowIfNull(input);
        ArgumentNullException.ThrowIfNull(parameters);

        if (parameters.OutputType == BlendOutputType.MultipleSurfaces && input.AtomicSegments is { Count: > 0 })
            return Solve(input.AtomicSegments, parameters, positionTolerance);

        var patches = SolveSegmentPatches(input, parameters, positionTolerance);
        return AggregateResult(patches);
    }

    public static AcceleratedSurfaceSolveResult Solve(
        IReadOnlyList<AcceleratedSurfaceSegmentInput> inputs,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance = 1e-3)
    {
        ArgumentNullException.ThrowIfNull(inputs);
        ArgumentNullException.ThrowIfNull(parameters);

        if (inputs.Count == 0)
            throw new ArgumentException("At least one segment input is required.", nameof(inputs));

        var allPatches = new List<AcceleratedSurfacePatchResult>(inputs.Count);
        for (int i = 0; i < inputs.Count; i++)
        {
            var segPatches = SolveSegmentPatches(inputs[i], parameters, positionTolerance);
            allPatches.AddRange(segPatches);
        }

        return AggregateResult(allPatches);
    }

    private static List<AcceleratedSurfacePatchResult> SolveSegmentPatches(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters,
        double positionTolerance)
    {
        ValidateInput(input);

        int continuityOrder = System.Math.Clamp((int)parameters.Continuity, 1, 3);
        double ff = parameters.EffectiveFormFactor;

        int vDegree = parameters.ExplicitControl ? parameters.EffectiveVDegree : parameters.MinimumVDegree;
        int vSpans = parameters.ExplicitControl ? parameters.EffectiveVSpans : 1;
        int vCount = vDegree + vSpans;

        // Build per-station target V-rows once; they are independent of U degree/spans.
        double[] uParams = BuildNormalizedUParameters(input.OffsetBoundarySamples);
        Vec3[,] stationRows = BuildStationRows(input, parameters, continuityOrder, vCount, vDegree, vSpans, ff, out Vec3[] targetLastRow);

        var basePatch = parameters.ExplicitControl
            ? SolveFixedU(
                input, uParams, stationRows, targetLastRow,
                parameters.EffectiveUDegree, parameters.EffectiveUSpans,
                vDegree, vSpans)
            : SolveAutoU(
                input, uParams, stationRows, targetLastRow,
                vDegree, vSpans, continuityOrder, positionTolerance);

        var resultPatches = new List<AcceleratedSurfacePatchResult>();

        // Apply MultipleSurfaces splitting by SegmentBreakFractions if provided.
        var splitSurfaces = (parameters.OutputType == BlendOutputType.MultipleSurfaces &&
                             input.SegmentBreakFractions is { Length: > 0 })
            ? BSplineBasis.SplitSurfaceU(basePatch.Surface, input.SegmentBreakFractions)
            : new List<BSplineSurfaceData> { basePatch.Surface };

        // Apply lossless single-span Bezier decomposition along U if requested.
        var finalSurfaces = new List<BSplineSurfaceData>(splitSurfaces.Count);
        foreach (var surf in splitSurfaces)
        {
            if (parameters.BezierSurfaces && surf.USpans > 1)
                finalSurfaces.AddRange(BSplineBasis.DecomposeSurfaceUToBezier(surf));
            else
                finalSurfaces.Add(surf);
        }

        if (finalSurfaces.Count == 1 && ReferenceEquals(finalSurfaces[0], basePatch.Surface))
        {
            resultPatches.Add(basePatch);
            return resultPatches;
        }

        // Preserve non-rational guarantee and compute per-patch diagnostics.
        // For lossless splits/decompositions, continuity and G0 errors are bounded by the parent patch.
        for (int p = 0; p < finalSurfaces.Count; p++)
        {
            var surf = finalSurfaces[p];
            resultPatches.Add(new AcceleratedSurfacePatchResult
            {
                Surface = EnsureNonRational(surf),
                SegmentIndex = input.SegmentIndex,
                OffsetContinuityMetrics = basePatch.OffsetContinuityMetrics,
                MaxInputEdgeG0Error = basePatch.MaxInputEdgeG0Error,
                HasSelfIntersectionWarning = input.HasSelfIntersection
            });
        }

        return resultPatches;
    }

    private static AcceleratedSurfacePatchResult SolveAutoU(
        AcceleratedSurfaceSegmentInput input,
        double[] uParams,
        Vec3[,] stationRows,
        Vec3[] targetLastRow,
        int vDegree,
        int vSpans,
        int continuityOrder,
        double positionTolerance)
    {
        int sampleCount = uParams.Length;

        // Try single-span U degree 3 first (unless closed C2 seam needs >= 6 CVs), then single-span degree 5.
        bool isClosedC2 = input.IsClosedLoop && input.IsC2ContinuousAtSeam;
        AcceleratedSurfacePatchResult? best = null;
        double bestScore = double.MaxValue;

        if (!isClosedC2 && sampleCount >= 4)
        {
            var cand3 = SolveFixedU(input, uParams, stationRows, targetLastRow, 3, 1, vDegree, vSpans);
            double score3 = ComputeToleranceScore(cand3, continuityOrder, positionTolerance);
            if (score3 <= 1.0)
                return cand3;
            best = cand3;
            bestScore = score3;
        }

        var cand5 = SolveFixedU(input, uParams, stationRows, targetLastRow, 5, 1, vDegree, vSpans);
        double score5 = ComputeToleranceScore(cand5, continuityOrder, positionTolerance);
        if (score5 <= 1.0)
            return cand5;

        if (score5 < bestScore)
        {
            best = cand5;
            bestScore = score5;
        }

        // Try multi-span degree 3 FIRST (lower degree, better Schoenberg-Whitney headroom, less ringing),
        // before falling back to multi-span degree 5.
        int minSpanDeg3 = isClosedC2 ? 3 : 2;
        var pass3 = TryMultiSpanU(
            input, uParams, stationRows, targetLastRow,
            vDegree, vSpans, continuityOrder, positionTolerance,
            multiUDeg: 3, minProbeSpan: minSpanDeg3, sampleCount,
            ref best, ref bestScore);
        if (pass3 != null)
            return pass3;

        var pass5 = TryMultiSpanU(
            input, uParams, stationRows, targetLastRow,
            vDegree, vSpans, continuityOrder, positionTolerance,
            multiUDeg: 5, minProbeSpan: 2, sampleCount,
            ref best, ref bestScore);
        if (pass5 != null)
            return pass5;

        return best!;
    }

    private static AcceleratedSurfacePatchResult? TryMultiSpanU(
        AcceleratedSurfaceSegmentInput input,
        double[] uParams,
        Vec3[,] stationRows,
        Vec3[] targetLastRow,
        int vDegree,
        int vSpans,
        int continuityOrder,
        double positionTolerance,
        int multiUDeg,
        int minProbeSpan,
        int sampleCount,
        ref AcceleratedSurfacePatchResult? best,
        ref double bestScore)
    {
        int maxSpans = ComputeMaxSafeSpans(sampleCount, multiUDeg);
        if (maxSpans < minProbeSpan)
            return null;

        int lastFailSpan = minProbeSpan - 1;
        var probes = new List<int>(AutoUSpanProbes.Length + 1);
        foreach (int p in AutoUSpanProbes)
        {
            if (p >= minProbeSpan && p <= maxSpans)
                probes.Add(p);
        }
        if (probes.Count == 0 || probes[^1] < maxSpans)
            probes.Add(maxSpans);

        foreach (int span in probes)
        {
            var cand = SolveFixedU(input, uParams, stationRows, targetLastRow, multiUDeg, span, vDegree, vSpans);
            double score = ComputeToleranceScore(cand, continuityOrder, positionTolerance);
            if (score < bestScore)
            {
                best = cand;
                bestScore = score;
            }

            if (score <= 1.0)
            {
                // Binary search on (lastFailSpan, span] to pick the fewest U-spans meeting tolerance.
                int lo = lastFailSpan;
                int hi = span;
                AcceleratedSurfacePatchResult minPass = cand;
                for (int iter = 0; iter < 4 && hi - lo > 1; iter++)
                {
                    int mid = (lo + hi) / 2;
                    if (mid < minProbeSpan)
                    {
                        lo = mid;
                        continue;
                    }
                    var midRes = SolveFixedU(input, uParams, stationRows, targetLastRow, multiUDeg, mid, vDegree, vSpans);
                    if (ComputeToleranceScore(midRes, continuityOrder, positionTolerance) <= 1.0)
                    {
                        hi = mid;
                        minPass = midRes;
                    }
                    else
                    {
                        lo = mid;
                    }
                }
                return minPass;
            }

            lastFailSpan = span;
        }

        return null;
    }

    private static AcceleratedSurfacePatchResult SolveFixedU(
        AcceleratedSurfaceSegmentInput input,
        double[] uParams,
        Vec3[,] stationRows,
        Vec3[] targetLastRow,
        int uDegree,
        int uSpans,
        int vDegree,
        int vSpans)
    {
        int sampleCount = uParams.Length;
        int vCount = vDegree + vSpans;

        // Guard against underdetermined / Schoenberg-Whitney-violating U fitting.
        int clampedUDeg = System.Math.Clamp(uDegree, 1, System.Math.Min(9, sampleCount - 1));
        int maxAllowedSpans = ComputeMaxSafeSpans(sampleCount, clampedUDeg);
        int clampedUSpans = System.Math.Clamp(uSpans, 1, maxAllowedSpans);

        double[] uKnots = BSplineBasis.CreateClampedUniformKnots(clampedUDeg, clampedUSpans);
        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDegree, vSpans);
        int uCount = uKnots.Length - clampedUDeg - 1;

        bool useClosedC2 = input.IsClosedLoop && input.IsC2ContinuousAtSeam && clampedUDeg >= 2 && uCount >= 6 && sampleCount >= 4;

        var controlPoints = new Vec3[uCount, vCount];
        var rowSamples = new Vec3[sampleCount];

        for (int j = 0; j < vCount; j++)
        {
            for (int i = 0; i < sampleCount; i++)
                rowSamples[i] = stationRows[i, j];

            Vec3[] fittedRow = useClosedC2
                ? BSplineBasis.FitClosedC2Curve(uParams, rowSamples, clampedUDeg, uKnots)
                : BSplineBasis.FitCurvePinnedEnds(uParams, rowSamples, clampedUDeg, uKnots);

            for (int i = 0; i < uCount; i++)
                controlPoints[i, j] = fittedRow[i];
        }

        var surface = new BSplineSurfaceData
        {
            UDegree = clampedUDeg,
            VDegree = vDegree,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = controlPoints,
            Weights = null
        };

        var metrics = ContinuityAnalyzer.AnalyzeSingleBoundary(
            surface, input.OffsetBoundarySamples, SurfaceBoundarySide.SouthVMin);

        double maxInputG0Err = ComputeMaxInputEdgeG0Error(surface, uParams, targetLastRow);

        return new AcceleratedSurfacePatchResult
        {
            Surface = surface,
            SegmentIndex = input.SegmentIndex,
            OffsetContinuityMetrics = metrics,
            MaxInputEdgeG0Error = maxInputG0Err,
            HasSelfIntersectionWarning = input.HasSelfIntersection
        };
    }

    private static Vec3[,] BuildStationRows(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters,
        int continuityOrder,
        int vCount,
        int vDegree,
        int vSpans,
        double formFactor,
        out Vec3[] targetLastRow)
    {
        var offsetSamples = input.OffsetBoundarySamples;
        var inputSamples = input.InputCurveSamples;
        int sampleCount = offsetSamples.Length;

        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDegree, vSpans);
        BSplineBasis.EvaluateStartDerivativeCoefficients(
            vCount, vDegree, vKnots,
            out double b11, out double b21, out double b22,
            out _, out double b32, out double b33);

        double[] tStations = ComputeNormalizedVStations(vCount, continuityOrder, formFactor);
        Vec3[] departureDirs = ComputeDepartureDirections(input, parameters);

        var rows = new Vec3[sampleCount, vCount];
        targetLastRow = new Vec3[sampleCount];

        int last = vCount - 1;
        int effectiveC = System.Math.Min(continuityOrder, last - 1);

        // Pre-factorize 1D bending-energy SPD system if there are free interior rows (c+1 .. last-1).
        int freeStart = effectiveC + 1;
        int freeEnd = last - 1;
        int freeCount = freeEnd - freeStart + 1;
        double[,]? energyMatrix = null;
        double[,]? energyChol = null;
        if (freeCount > 0)
        {
            energyMatrix = BuildSecondDifferenceMatrix(vCount, freeStart, freeCount);
            if (DenseLinearSolver.TryFactorizeCholesky(energyMatrix, out var lower))
                energyChol = lower;
        }

        for (int i = 0; i < sampleCount; i++)
        {
            var e0 = offsetSamples[i];
            var eIn = inputSamples[i];

            Vec3 q0 = e0.Position;
            Vec3 n0 = e0.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
            Vec3 d = departureDirs[i];

            Vec3 nIn = eIn.SurfaceNormal.UnitizeOrDefault(n0);
            Vec3 qLast = eIn.Position + nIn * parameters.NormalDistance;
            targetLastRow[i] = qLast;

            double chordDist = Vec3.Distance(eIn.Position, q0);
            double minTan = System.Math.Max(chordDist, 1e-4);
            double dTan = System.Math.Max(Vec3.Dot(qLast - q0, d), minTan);
            if (!double.IsFinite(dTan) || dTan < 1e-4)
                dTan = minTan;

            double s1 = tStations[1] * dTan;
            rows[i, 0] = q0;
            rows[i, last] = qLast;

            if (effectiveC >= 1)
            {
                // G1: h_1 = 0 strictly inside parent tangent plane.
                rows[i, 1] = q0 + d * s1;
            }

            double h2 = 0.0;
            double s2 = 0.0;
            double kappaN = e0.HasSurface ? e0.NormalCurvatureAlong(d) : 0.0;
            if (effectiveC >= 2)
            {
                // G2: h_2 = (b11^2 / b22) * kappa_n * s_1^2
                s2 = tStations[2] * dTan;
                double svSpeed = b11 * s1;
                h2 = System.Math.Abs(b22) > 1e-12
                    ? (kappaN * svSpeed * svSpeed) / b22
                    : 0.0;
                rows[i, 2] = q0 + d * s2 + n0 * h2;
            }

            if (effectiveC >= 3)
            {
                // G3: matches SingleSpanBlendSolver's exact G3 derivative equation and ContinuityAnalyzer.
                double s3 = tStations[3] * dTan;
                double svSpeed = b11 * s1;
                double svDotSvv = svSpeed * (b21 * s1 + b22 * s2);
                double rate = e0.HasSurface ? e0.CrossCurvatureRate : 0.0;
                double h3 = System.Math.Abs(b33) > 1e-12
                    ? ((rate * svSpeed * svSpeed * svSpeed + 3.0 * kappaN * svDotSvv) - b32 * h2) / b33
                    : 0.0;
                rows[i, 3] = q0 + d * s3 + n0 * h3;
            }

            // Fill free interior rows (c+1 .. vCount-2) by minimizing 1D second-difference bending energy.
            if (freeCount > 0)
            {
                FillFreeRowsMinimumBending(rows, i, vCount, freeStart, freeCount, energyMatrix!, energyChol);
            }
        }

        return rows;
    }

    private static double[,] BuildSecondDifferenceMatrix(int vCount, int freeStart, int freeCount)
    {
        var ata = new double[freeCount, freeCount];
        for (int j = 1; j < vCount - 1; j++)
        {
            // Stencil: Q_{j-1} - 2*Q_j + Q_{j+1}
            AccumulateStencil(ata, freeStart, freeCount, j - 1, 1.0, j - 1, 1.0);
            AccumulateStencil(ata, freeStart, freeCount, j - 1, 1.0, j, -2.0);
            AccumulateStencil(ata, freeStart, freeCount, j - 1, 1.0, j + 1, 1.0);

            AccumulateStencil(ata, freeStart, freeCount, j, -2.0, j - 1, 1.0);
            AccumulateStencil(ata, freeStart, freeCount, j, -2.0, j, -2.0);
            AccumulateStencil(ata, freeStart, freeCount, j, -2.0, j + 1, 1.0);

            AccumulateStencil(ata, freeStart, freeCount, j + 1, 1.0, j - 1, 1.0);
            AccumulateStencil(ata, freeStart, freeCount, j + 1, 1.0, j, -2.0);
            AccumulateStencil(ata, freeStart, freeCount, j + 1, 1.0, j + 1, 1.0);
        }
        return ata;
    }

    private static void AccumulateStencil(double[,] ata, int freeStart, int freeCount, int idxR, double wR, int idxC, double wC)
    {
        int r = idxR - freeStart;
        int c = idxC - freeStart;
        if ((uint)r < (uint)freeCount && (uint)c < (uint)freeCount)
            ata[r, c] += wR * wC;
    }

    private static void FillFreeRowsMinimumBending(
        Vec3[,] rows,
        int sampleIdx,
        int vCount,
        int freeStart,
        int freeCount,
        double[,] energyMatrix,
        double[,]? energyChol)
    {
        var rhsX = new double[freeCount];
        var rhsY = new double[freeCount];
        var rhsZ = new double[freeCount];

        int freeEnd = freeStart + freeCount - 1;
        for (int j = 1; j < vCount - 1; j++)
        {
            Vec3 fixedSum = Vec3.Zero;
            if (j - 1 < freeStart || j - 1 > freeEnd) fixedSum += rows[sampleIdx, j - 1];
            if (j < freeStart || j > freeEnd) fixedSum -= rows[sampleIdx, j] * 2.0;
            if (j + 1 < freeStart || j + 1 > freeEnd) fixedSum += rows[sampleIdx, j + 1];

            if (fixedSum.LengthSquared == 0.0)
                continue;

            int r0 = (j - 1) - freeStart;
            int r1 = j - freeStart;
            int r2 = (j + 1) - freeStart;

            if ((uint)r0 < (uint)freeCount)
            {
                rhsX[r0] -= fixedSum.X;
                rhsY[r0] -= fixedSum.Y;
                rhsZ[r0] -= fixedSum.Z;
            }
            if ((uint)r1 < (uint)freeCount)
            {
                rhsX[r1] += 2.0 * fixedSum.X;
                rhsY[r1] += 2.0 * fixedSum.Y;
                rhsZ[r1] += 2.0 * fixedSum.Z;
            }
            if ((uint)r2 < (uint)freeCount)
            {
                rhsX[r2] -= fixedSum.X;
                rhsY[r2] -= fixedSum.Y;
                rhsZ[r2] -= fixedSum.Z;
            }
        }

        double[] solX, solY, solZ;
        if (energyChol != null)
        {
            solX = DenseLinearSolver.SolveCholesky(energyChol, rhsX);
            solY = DenseLinearSolver.SolveCholesky(energyChol, rhsY);
            solZ = DenseLinearSolver.SolveCholesky(energyChol, rhsZ);
        }
        else
        {
            solX = DenseLinearSolver.Solve(energyMatrix, rhsX);
            solY = DenseLinearSolver.Solve(energyMatrix, rhsY);
            solZ = DenseLinearSolver.Solve(energyMatrix, rhsZ);
        }

        for (int k = 0; k < freeCount; k++)
            rows[sampleIdx, freeStart + k] = new Vec3(solX[k], solY[k], solZ[k]);
    }

    private static Vec3[] ComputeDepartureDirections(
        AcceleratedSurfaceSegmentInput input,
        AcceleratedSurfaceParameters parameters)
    {
        var offsetSamples = input.OffsetBoundarySamples;
        var inputSamples = input.InputCurveSamples;
        int n = offsetSamples.Length;
        var dirs = new Vec3[n];

        double startDelta = 0.0;
        double endDelta = 0.0;

        Vec3[] baseDirs = new Vec3[n];
        Vec3[] toInputs = new Vec3[n];
        Vec3[] crosses = new Vec3[n];
        Vec3[] edges = new Vec3[n];
        double[] baseAngles = new double[n];

        for (int i = 0; i < n; i++)
        {
            var e0 = offsetSamples[i];
            Vec3 n0 = e0.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
            Vec3 cross = e0.CrossTangent.ProjectOntoPlane(n0).UnitizeOrDefault(e0.CrossTangent);
            Vec3 edge = e0.EdgeTangent.ProjectOntoPlane(n0).ProjectOntoPlane(cross).UnitizeOrDefault(Vec3.Cross(n0, cross));
            crosses[i] = cross;
            edges[i] = edge;

            Vec3 toInput = (inputSamples[i].Position - e0.Position).ProjectOntoPlane(n0);
            toInputs[i] = toInput;

            // Default (Connect) uses the direct tangent-plane chord toward the input curve.
            Vec3 uBase = (toInput.TryUnitize(out var uProj) && Vec3.Dot(uProj, cross) > 1e-4)
                ? uProj
                : cross;

            baseDirs[i] = uBase;
            double cosT = Vec3.Dot(uBase, cross);
            double sinT = Vec3.Dot(uBase, edge);
            baseAngles[i] = System.Math.Clamp(System.Math.Atan2(sinT, cosT), -MaxTiltRadians, MaxTiltRadians);
        }

        // Start flow mode: Default = Connect (delta 0), Perpendicular = strict 90 deg (target 0), EdgeAlign = aligned dir.
        startDelta = parameters.StartFlow switch
        {
            AcceleratedFlowMode.Perpendicular => -baseAngles[0],
            AcceleratedFlowMode.EdgeAlign when input.StartAlignedDirection.HasValue =>
                ComputeAlignedAngleDelta(
                    input.StartAlignedDirection.Value,
                    offsetSamples[0].SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis),
                    crosses[0], edges[0], toInputs[0], baseAngles[0]),
            _ => 0.0
        };

        // End flow mode: Default = Connect (delta 0), Perpendicular = strict 90 deg (target 0), EdgeAlign = aligned dir.
        endDelta = parameters.EndFlow switch
        {
            AcceleratedFlowMode.Perpendicular => -baseAngles[^1],
            AcceleratedFlowMode.EdgeAlign when input.EndAlignedDirection.HasValue =>
                ComputeAlignedAngleDelta(
                    input.EndAlignedDirection.Value,
                    offsetSamples[^1].SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis),
                    crosses[^1], edges[^1], toInputs[^1], baseAngles[^1]),
            _ => 0.0
        };

        for (int i = 0; i < n; i++)
        {
            double u = offsetSamples[i].NormalizedU;
            double theta = System.Math.Clamp(
                baseAngles[i] + (1.0 - u) * startDelta + u * endDelta,
                -MaxTiltRadians, MaxTiltRadians);
            Vec3 d = (crosses[i] * System.Math.Cos(theta) + edges[i] * System.Math.Sin(theta)).UnitizeOrDefault(baseDirs[i]);

            // Hard forward-hemisphere invariant: never depart backwards away from the input curve.
            if (toInputs[i].LengthSquared > 1e-12 && Vec3.Dot(d, toInputs[i]) <= 0.0)
                d = toInputs[i].UnitizeOrDefault(baseDirs[i]);

            dirs[i] = d;
        }

        return dirs;
    }

    private static double ComputeAlignedAngleDelta(
        Vec3 alignedDir, Vec3 normal, Vec3 cross, Vec3 edge, Vec3 toInput, double baseAngle)
    {
        Vec3 proj = alignedDir.ProjectOntoPlane(normal);
        if (!proj.TryUnitize(out var uDir))
            return 0.0;

        // Orient uDir toward the input curve; never flip 180 degrees away from it.
        if (toInput.LengthSquared > 1e-16 && Vec3.Dot(uDir, toInput) < 0.0)
            uDir = -uDir;

        if (Vec3.Dot(uDir, cross) <= 0.15)
            return 0.0;

        double targetAngle = System.Math.Clamp(
            System.Math.Atan2(Vec3.Dot(uDir, edge), Vec3.Dot(uDir, cross)),
            -MaxTiltRadians, MaxTiltRadians);

        return targetAngle - baseAngle;
    }

    private static double[] BuildNormalizedUParameters(EdgeSample[] samples)
    {
        int n = samples.Length;
        var uParams = new double[n];
        bool valid = true;
        for (int i = 0; i < n; i++)
        {
            double u = samples[i].NormalizedU;
            if (!double.IsFinite(u) || u < -1e-9 || u > 1.0 + 1e-9 || (i > 0 && u - uParams[i - 1] <= 1e-6))
            {
                valid = false;
                break;
            }
            uParams[i] = System.Math.Clamp(u, 0.0, 1.0);
        }

        if (valid && (uParams[0] > 1e-4 || uParams[^1] < 1.0 - 1e-4))
            valid = false;

        if (!valid)
        {
            for (int i = 0; i < n; i++)
                uParams[i] = (double)i / (n - 1);
        }

        return uParams;
    }

    private static double ComputeMaxInputEdgeG0Error(
        BSplineSurfaceData surface,
        double[] uParams,
        Vec3[] targetLastRow)
    {
        double maxErr = 0.0;
        for (int i = 0; i < uParams.Length; i++)
        {
            BSplineBasis.EvaluateSurface(surface, uParams[i], 1.0, out var p, out _, out _, out _, out _, out _);
            double err = Vec3.Distance(p, targetLastRow[i]);
            if (err > maxErr)
                maxErr = err;
        }
        return maxErr;
    }

    private static double ComputeToleranceScore(
        AcceleratedSurfacePatchResult patch,
        int continuityOrder,
        double positionTolerance)
    {
        double g0Tol = System.Math.Max(positionTolerance, 1e-6);
        var m = patch.OffsetContinuityMetrics;

        double ratio = System.Math.Max(m.MaxPositionError, patch.MaxInputEdgeG0Error) / g0Tol;
        if (continuityOrder >= 1)
            ratio = System.Math.Max(ratio, m.MaxTangentAngleDeg / 0.05);
        if (continuityOrder >= 2 && m.MaxCurvatureAbsoluteError > 1e-4)
            ratio = System.Math.Max(ratio, m.MaxCurvatureAliasError / 0.01);
        if (continuityOrder >= 3)
            ratio = System.Math.Max(ratio, m.MaxCurvatureRateError / 0.01);

        return ratio;
    }

    private static BSplineSurfaceData EnsureNonRational(BSplineSurfaceData surf)
    {
        if (surf.Weights is null)
            return surf;

        return new BSplineSurfaceData
        {
            UDegree = surf.UDegree,
            VDegree = surf.VDegree,
            UKnots = surf.UKnots,
            VKnots = surf.VKnots,
            ControlPoints = surf.ControlPoints,
            Weights = null
        };
    }

    private static AcceleratedSurfaceSolveResult AggregateResult(List<AcceleratedSurfacePatchResult> patches)
    {
        double maxPos = 0.0;
        Vec3 maxPosPt = default;
        double maxTan = 0.0;
        Vec3 maxTanPt = default;
        double maxCurvRel = 0.0;
        double maxCurvAbs = 0.0;
        double maxCurvAlias = 0.0;
        Vec3 maxCurvPt = default;
        double maxRate = 0.0;
        double maxInputG0 = 0.0;
        bool hasSelfIntersection = false;
        int maxUDeg = 0;
        int maxUSpans = 0;
        int maxVDeg = 0;
        int maxVSpans = 0;

        foreach (var p in patches)
        {
            var m = p.OffsetContinuityMetrics;
            if (m.MaxPositionError >= maxPos) { maxPos = m.MaxPositionError; maxPosPt = m.MaxPositionErrorPoint; }
            if (m.MaxTangentAngleDeg >= maxTan) { maxTan = m.MaxTangentAngleDeg; maxTanPt = m.MaxTangentErrorPoint; }
            if (m.MaxCurvatureRelativeError > maxCurvRel) maxCurvRel = m.MaxCurvatureRelativeError;
            if (m.MaxCurvatureAbsoluteError >= maxCurvAbs) { maxCurvAbs = m.MaxCurvatureAbsoluteError; maxCurvPt = m.MaxCurvatureErrorPoint; }
            if (m.MaxCurvatureAliasError > maxCurvAlias) maxCurvAlias = m.MaxCurvatureAliasError;
            if (m.MaxCurvatureRateError > maxRate) maxRate = m.MaxCurvatureRateError;
            if (p.MaxInputEdgeG0Error > maxInputG0) maxInputG0 = p.MaxInputEdgeG0Error;
            if (p.HasSelfIntersectionWarning) hasSelfIntersection = true;
            if (p.Surface.UDegree > maxUDeg) maxUDeg = p.Surface.UDegree;
            if (p.Surface.USpans > maxUSpans) maxUSpans = p.Surface.USpans;
            if (p.Surface.VDegree > maxVDeg) maxVDeg = p.Surface.VDegree;
            if (p.Surface.VSpans > maxVSpans) maxVSpans = p.Surface.VSpans;
        }

        return new AcceleratedSurfaceSolveResult
        {
            Patches = patches,
            WorstContinuityMetrics = new BoundaryContinuityMetrics
            {
                MaxPositionError = maxPos,
                MaxPositionErrorPoint = maxPosPt,
                MaxTangentAngleDeg = maxTan,
                MaxTangentErrorPoint = maxTanPt,
                MaxCurvatureRelativeError = maxCurvRel,
                MaxCurvatureAbsoluteError = maxCurvAbs,
                MaxCurvatureAliasError = maxCurvAlias,
                MaxCurvatureErrorPoint = maxCurvPt,
                MaxCurvatureRateError = maxRate
            },
            MaxInputEdgeG0Error = maxInputG0,
            HasSelfIntersectionWarning = hasSelfIntersection,
            MaxUDegree = maxUDeg,
            MaxUSpans = maxUSpans,
            MaxVDegree = maxVDeg,
            MaxVSpans = maxVSpans
        };
    }

    private static void ValidateInput(AcceleratedSurfaceSegmentInput input)
    {
        if (input.OffsetBoundarySamples is null || input.OffsetBoundarySamples.Length < 2)
            throw new ArgumentException("OffsetBoundarySamples must contain at least 2 samples.", nameof(input));

        if (input.InputCurveSamples is null || input.InputCurveSamples.Length != input.OffsetBoundarySamples.Length)
            throw new ArgumentException("InputCurveSamples must match OffsetBoundarySamples length.", nameof(input));
    }
}
