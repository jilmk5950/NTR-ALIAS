using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Extend;

/// <summary>
/// Precomputed canonical representation and cached least-squares operators for a target surface edge,
/// eliminating redundant canonicalization, arc-length integration, and basis factorizations during interactive dragging.
/// </summary>
public sealed class ExtendPreparedSurface
{
    internal ExtendPreparedSurface(
        BSplineSurfaceData originalSurface,
        SurfaceBoundarySide side,
        BSplineSurfaceData canonicalSurface,
        CanonicalSurfaceMapping mapping,
        BSplineCurveData side0Curve,
        BSplineCurveData side1Curve,
        double startSideArcLength,
        double endSideArcLength)
    {
        OriginalSurface = originalSurface;
        Side = side;
        CanonicalSurface = canonicalSurface;
        Mapping = mapping;
        Side0Curve = side0Curve;
        Side1Curve = side1Curve;
        StartSideArcLength = startSideArcLength;
        EndSideArcLength = endSideArcLength;
    }

    public BSplineSurfaceData OriginalSurface { get; }
    public SurfaceBoundarySide Side { get; }
    public double StartSideArcLength { get; }
    public double EndSideArcLength { get; }

    internal BSplineSurfaceData CanonicalSurface { get; }
    internal CanonicalSurfaceMapping Mapping { get; }
    internal BSplineCurveData Side0Curve { get; }
    internal BSplineCurveData Side1Curve { get; }

    // Lazy caches for unequal Along Edge solving (populated on first unequal drag).
    internal double[]? CachedUParams;
    internal Vec3[]? CachedOrigFrontPts;
    internal ExtendAlongEdgeSolver.PinnedEndFitOperator? CachedUFitOp;
    internal double[]? CachedSingleSpanVParams;
    internal ExtendAlongEdgeSolver.PinnedEndFitOperator? CachedSingleSpanVFitOp;
}

/// <summary>
/// Pure-C# NURBS geometry solver for Autodesk Alias 2026 Surface Extend (Along Edge, In-Place).
/// Supports single-span Bezier and multi-span B-Spline/NURBS (rational and non-rational) surfaces,
/// proportional and unequal/pivoted extensions and shrinks (including simultaneous positive/negative ends),
/// while preserving exact side-edge geometry, opposite-edge invariance, natural curvature continuation,
/// and true straight-edge geometry.
/// </summary>
public static class ExtendAlongEdgeSolver
{
    internal sealed class PinnedEndFitOperator
    {
        public int CtrlCount { get; }
        public int FreeCount { get; }
        public int SampleCount { get; }
        public double[,] Weights { get; }
        public double[] StartEndCoeff { get; }
        public double[] FinishEndCoeff { get; }

        public PinnedEndFitOperator(
            int ctrlCount,
            int sampleCount,
            double[,] weights,
            double[] startEndCoeff,
            double[] finishEndCoeff)
        {
            CtrlCount = ctrlCount;
            FreeCount = ctrlCount - 2;
            SampleCount = sampleCount;
            Weights = weights;
            StartEndCoeff = startEndCoeff;
            FinishEndCoeff = finishEndCoeff;
        }

        public void FitInto(Vec3[] samples, Vec3[] dest)
        {
            Vec3 p0 = samples[0];
            Vec3 pEnd = samples[SampleCount - 1];
            dest[0] = p0;
            dest[CtrlCount - 1] = pEnd;

            for (int r = 0; r < FreeCount; r++)
            {
                double x = -StartEndCoeff[r] * p0.X - FinishEndCoeff[r] * pEnd.X;
                double y = -StartEndCoeff[r] * p0.Y - FinishEndCoeff[r] * pEnd.Y;
                double z = -StartEndCoeff[r] * p0.Z - FinishEndCoeff[r] * pEnd.Z;
                for (int s = 0; s < SampleCount; s++)
                {
                    double w = Weights[r, s];
                    Vec3 pt = samples[s];
                    x += w * pt.X;
                    y += w * pt.Y;
                    z += w * pt.Z;
                }
                dest[r + 1] = new Vec3(x, y, z);
            }
        }

        public void FitScalarInto(double[] samples, double[] dest)
        {
            double v0 = samples[0];
            double vEnd = samples[SampleCount - 1];
            dest[0] = v0;
            dest[CtrlCount - 1] = vEnd;

            for (int r = 0; r < FreeCount; r++)
            {
                double acc = -StartEndCoeff[r] * v0 - FinishEndCoeff[r] * vEnd;
                for (int s = 0; s < SampleCount; s++)
                    acc += Weights[r, s] * samples[s];
                dest[r + 1] = acc;
            }
        }
    }
    private const double MaxShrinkFraction = 0.95;
    private const double ZeroDeltaTolerance = 1e-12;
    private const double ProportionalParamTolerance = 1e-10;
    private const double RationalWeightFloor = 1e-6;

    // 8-point Gauss-Legendre nodes and weights on [-1, 1] for high-accuracy arc-length integration.
    private static readonly double[] GlNodes =
    {
        -0.96028985649753623, -0.79666647741362674, -0.52553240991632899, -0.18343464249564980,
         0.18343464249564980,  0.52553240991632899,  0.79666647741362674,  0.96028985649753623
    };

    private static readonly double[] GlWeights =
    {
        0.10122853629037626, 0.22238103445337447, 0.31370664587788729, 0.36268378337836198,
        0.36268378337836198, 0.31370664587788729, 0.22238103445337447, 0.10122853629037626
    };

    /// <summary>
    /// Computes the exact arc lengths of the start (u = 0) and end (u = 1) side boundary curves
    /// adjacent to the selected boundary <paramref name="side"/>.
    /// </summary>
    public static (double StartSideArcLength, double EndSideArcLength) ComputeSideArcLengths(
        BSplineSurfaceData surface,
        SurfaceBoundarySide side)
    {
        ArgumentNullException.ThrowIfNull(surface);

        var canonical = AlignCanonicalizer.ToCanonical(surface, side, out _);
        var c0 = ExtractVColumnCurve(canonical, 0);
        var c1 = ExtractVColumnCurve(canonical, canonical.UCount - 1);
        return (ComputeCurveArcLength(c0, 0.0, 1.0), ComputeCurveArcLength(c1, 0.0, 1.0));
    }

    /// <summary>
    /// Precomputes canonical geometry, side curves, and exact side arc lengths for repeated interactive solves.
    /// </summary>
    public static ExtendPreparedSurface Prepare(BSplineSurfaceData surface, SurfaceBoundarySide side)
    {
        ArgumentNullException.ThrowIfNull(surface);

        var canonical = AlignCanonicalizer.ToCanonical(surface, side, out var mapping);
        var c0 = ExtractVColumnCurve(canonical, 0);
        var c1 = ExtractVColumnCurve(canonical, canonical.UCount - 1);
        double s0 = ComputeCurveArcLength(c0, 0.0, 1.0);
        double s1 = ComputeCurveArcLength(c1, 0.0, 1.0);

        return new ExtendPreparedSurface(surface, side, canonical, mapping, c0, c1, s0, s1);
    }

    /// <summary>
    /// Solves an Alias-style Along Edge surface extension or shrink in-place on <paramref name="surface"/>
    /// along the natural boundary <paramref name="side"/>.
    /// </summary>
    public static ExtendSurfaceResult Solve(
        BSplineSurfaceData surface,
        SurfaceBoundarySide side,
        ExtendParameters parameters)
    {
        if (surface is null)
            return ExtendSurfaceResult.Failure("Input surface is null.");
        if (parameters is null)
            return ExtendSurfaceResult.Failure("Extend parameters are null.");
        if (surface.UDegree < 1 || surface.VDegree < 1 ||
            surface.UCount <= surface.UDegree || surface.VCount <= surface.VDegree)
            return ExtendSurfaceResult.Failure("Input surface has invalid degree or control-point count.");

        return Solve(Prepare(surface, side), parameters);
    }

    /// <summary>
    /// Fast path for interactive dragging using a precomputed <see cref="ExtendPreparedSurface"/>.
    /// </summary>
    public static ExtendSurfaceResult Solve(
        ExtendPreparedSurface prepared,
        ExtendParameters parameters)
    {
        if (prepared is null)
            return ExtendSurfaceResult.Failure("Prepared surface is null.");
        if (parameters is null)
            return ExtendSurfaceResult.Failure("Extend parameters are null.");

        var surface = prepared.OriginalSurface;
        if (surface.UDegree < 1 || surface.VDegree < 1 ||
            surface.UCount <= surface.UDegree || surface.VCount <= surface.VDegree)
            return ExtendSurfaceResult.Failure("Input surface has invalid degree or control-point count.");

        var canonical = prepared.CanonicalSurface;
        var mapping = prepared.Mapping;
        var c0 = prepared.Side0Curve;
        var c1 = prepared.Side1Curve;
        double s0 = prepared.StartSideArcLength;
        double s1 = prepared.EndSideArcLength;

        if (s0 <= 1e-12 && s1 <= 1e-12)
            return ExtendSurfaceResult.Failure("Both side boundary edges are degenerate (zero arc length).");

        // Resolve signed target distances (L0, L1) with independent -95% shrink safety clamps.
        ResolveTargetDistances(parameters, s0, s1, out double l0, out double l1);

        double appliedPct0 = s0 > 1e-12 ? (l0 / s0) * 100.0 : 0.0;
        double appliedPct1 = s1 > 1e-12 ? (l1 / s1) * 100.0 : 0.0;

        // Zero-delta lossless fast path.
        if (System.Math.Abs(l0) < ZeroDeltaTolerance && System.Math.Abs(l1) < ZeroDeltaTolerance)
        {
            return new ExtendSurfaceResult
            {
                Surface = CloneSurface(surface),
                Success = true,
                ErrorMessage = string.Empty,
                StartSideArcLength = s0,
                EndSideArcLength = s1,
                AppliedStartDistance = 0.0,
                AppliedEndDistance = 0.0,
                AppliedStartPercentage = 0.0,
                AppliedEndPercentage = 0.0,
                IsProportional = true
            };
        }

        // Solve 1D signed arc-length parameters a0, a1 on C0 and C1.
        if (!TrySolveSignedArcLengthParameter(c0, s0, l0, out double a0, out double achievedL0, out string err0))
            return ExtendSurfaceResult.Failure($"Start side arc-length solve failed: {err0}");

        if (!TrySolveSignedArcLengthParameter(c1, s1, l1, out double a1, out double achievedL1, out string err1))
            return ExtendSurfaceResult.Failure($"End side arc-length solve failed: {err1}");

        appliedPct0 = s0 > 1e-12 ? (achievedL0 / s0) * 100.0 : 0.0;
        appliedPct1 = s1 > 1e-12 ? (achievedL1 / s1) * 100.0 : 0.0;

        bool isProportional = System.Math.Abs(a0 - a1) < ProportionalParamTolerance;

        BSplineSurfaceData solvedCanonical;
        if (isProportional)
        {
            double a = 0.5 * (a0 + a1);
            solvedCanonical = SolveProportional(canonical, a);
        }
        else
        {
            solvedCanonical = SolveUnequalAlongEdge(prepared, a0, a1);
        }

        var restored = AlignCanonicalizer.FromCanonical(solvedCanonical, mapping);

        return new ExtendSurfaceResult
        {
            Surface = restored,
            Success = true,
            ErrorMessage = string.Empty,
            StartSideArcLength = s0,
            EndSideArcLength = s1,
            AppliedStartDistance = achievedL0,
            AppliedEndDistance = achievedL1,
            AppliedStartPercentage = appliedPct0,
            AppliedEndPercentage = appliedPct1,
            IsProportional = isProportional
        };
    }

    /// <summary>
    /// Exact 1D curve extrapolation (<paramref name="a"/> &lt; 0) or shrink (0 &lt; <paramref name="a"/> &lt; 1)
    /// from normalized domain [0, 1] to [a, 1], renormalized back to [0, 1].
    /// Preserves exact polynomial curvature, opposite end v = 1, and rational weights.
    /// </summary>
    public static BSplineCurveData ExtendOrShrinkCurve(BSplineCurveData curve, double a)
    {
        ArgumentNullException.ThrowIfNull(curve);

        if (System.Math.Abs(a) < 1e-14)
        {
            return new BSplineCurveData
            {
                Degree = curve.Degree,
                Knots = (double[])curve.Knots.Clone(),
                ControlPoints = (Vec3[])curve.ControlPoints.Clone(),
                Weights = curve.Weights != null ? (double[])curve.Weights.Clone() : null
            };
        }

        if (curve.IsSingleSpan)
            return ReparameterizeSingleSpanCurve(curve, a);

        if (a < 0.0)
            return ExtendMultiSpanCurveStart(curve, a);

        return ShrinkMultiSpanCurveStart(curve, a);
    }

    // -------------------------------------------------------------------------
    // Target distance resolution & clamping
    // -------------------------------------------------------------------------

    private static void ResolveTargetDistances(
        ExtendParameters parameters,
        double s0,
        double s1,
        out double l0,
        out double l1)
    {
        double raw0, raw1;
        if (parameters.Measurement == ExtendMeasurementMode.Percentage)
        {
            double p0 = double.IsFinite(parameters.StartPercentage) ? parameters.StartPercentage : 0.0;
            double p1 = double.IsFinite(parameters.EndPercentage) ? parameters.EndPercentage : 0.0;
            raw0 = (p0 * 0.01) * s0;
            raw1 = (p1 * 0.01) * s1;
        }
        else
        {
            raw0 = double.IsFinite(parameters.StartDistance) ? parameters.StartDistance : 0.0;
            raw1 = double.IsFinite(parameters.EndDistance) ? parameters.EndDistance : 0.0;
        }

        // Enforce independent negative shrink safety clamps: never shrink past -95% of side arc length.
        // Mixed-sign extensions (one end positive extend, opposite end negative shrink) are fully supported.
        double minL0 = -MaxShrinkFraction * s0;
        double minL1 = -MaxShrinkFraction * s1;
        l0 = System.Math.Max(raw0, minL0);
        l1 = System.Math.Max(raw1, minL1);

        if (s0 <= 1e-12) l0 = 0.0;
        if (s1 <= 1e-12) l1 = 0.0;
    }

    // -------------------------------------------------------------------------
    // Exact 1D curve evaluation (native on [0, 1] and polynomial continuation for v < 0)
    // -------------------------------------------------------------------------

    private static void EvaluateCurveExtended(
        BSplineCurveData curve,
        double v,
        out Vec3 p,
        out Vec3 d1,
        out double weight)
    {
        if (v >= 0.0)
        {
            double vClamped = System.Math.Clamp(v, 0.0, 1.0);
            if (!curve.IsRational)
            {
                BSplineBasis.EvaluateCurve(curve, vClamped, out p, out d1, out _, out _);
                weight = 1.0;
                return;
            }

            EvaluateCurveRationalWithWeight(curve, vClamped, out p, out d1, out weight);
            return;
        }

        // Exact first-span polynomial continuation for v < 0 via generalized de Casteljau blossom.
        int q = curve.Degree;
        var knots = curve.Knots;
        bool isRational = curve.IsRational;
        var wts = curve.Weights;

        Span<Vec3> h = q + 1 <= 16 ? stackalloc Vec3[q + 1] : new Vec3[q + 1];
        Span<double> w = q + 1 <= 16 ? stackalloc double[q + 1] : new double[q + 1];

        for (int i = 0; i <= q; i++)
        {
            double wi = isRational ? wts![i] : 1.0;
            h[i] = curve.ControlPoints[i] * wi;
            w[i] = wi;
        }

        // After q - 1 levels, h[0] and h[1] yield the exact derivative at v;
        // after q levels, h[0] is the exact point at v.
        Vec3 hPrev1 = Vec3.Zero;
        double wPrev1 = 1.0;

        for (int r = 1; r <= q; r++)
        {
            int limit = q - r;
            for (int i = 0; i <= limit; i++)
            {
                double tRight = knots[q + i + 1];
                double alpha = tRight > 1e-14 ? v / tRight : 0.0;
                double oneMinus = 1.0 - alpha;
                h[i] = h[i] * oneMinus + h[i + 1] * alpha;
                w[i] = w[i] * oneMinus + w[i + 1] * alpha;
            }

            if (r == q - 1)
            {
                hPrev1 = h[1];
                wPrev1 = w[1];
            }
        }

        if (q == 1)
        {
            double w1 = isRational ? wts![1] : 1.0;
            hPrev1 = curve.ControlPoints[1] * w1;
            wPrev1 = w1;
        }

        Vec3 h0 = h[0];
        double w0 = w[0];
        weight = w0;

        double k1 = knots[q + 1];
        double denom = k1 - v;
        double derivScale = System.Math.Abs(denom) > 1e-14 ? q / denom : 0.0;
        Vec3 dh = (hPrev1 - h0) * derivScale;
        double dw = (wPrev1 - w0) * derivScale;

        double invW = System.Math.Abs(w0) > 1e-14 ? 1.0 / w0 : 1.0;
        p = h0 * invW;
        d1 = (dh - p * dw) * invW;
    }

    private static void EvaluateCurveRationalWithWeight(
        BSplineCurveData curve,
        double t,
        out Vec3 p,
        out Vec3 d1,
        out double w0)
    {
        int deg = curve.Degree;
        int nCtrl = curve.Count;
        double[] knots = curve.Knots;
        double[] weights = curve.Weights!;

        t = System.Math.Clamp(t, knots[deg], knots[nCtrl]);
        int span = BSplineBasis.FindSpan(nCtrl, deg, knots, t);
        int stride = deg + 1;
        Span<double> ders = 2 * stride <= 64 ? stackalloc double[2 * stride] : new double[2 * stride];
        BSplineBasis.EvaluateBasisDerivativesInto(span, t, deg, knots, 1, ders);

        Vec3 a0 = Vec3.Zero, a1 = Vec3.Zero;
        w0 = 0.0;
        double w1 = 0.0;
        int start = span - deg;

        for (int j = 0; j <= deg; j++)
        {
            double wj = weights[start + j];
            Vec3 hcp = curve.ControlPoints[start + j] * wj;
            double b0 = ders[j];
            double b1 = ders[stride + j];
            a0 += hcp * b0;
            a1 += hcp * b1;
            w0 += wj * b0;
            w1 += wj * b1;
        }

        double invW = System.Math.Abs(w0) > 1e-14 ? 1.0 / w0 : 1.0;
        p = a0 * invW;
        d1 = (a1 - p * w1) * invW;
    }

    // -------------------------------------------------------------------------
    // Gauss-Legendre arc-length integration & 1D safeguarded Newton + bisection
    // -------------------------------------------------------------------------

    private static double IntegrateSpeed(BSplineCurveData curve, double vStart, double vEnd)
    {
        if (System.Math.Abs(vEnd - vStart) < 1e-15)
            return 0.0;

        double sign = 1.0;
        if (vEnd < vStart)
        {
            (vStart, vEnd) = (vEnd, vStart);
            sign = -1.0;
        }

        double total = 0.0;

        // Integrate negative extrapolated region [vStart, min(vEnd, 0)] as a single smooth polynomial segment.
        if (vStart < 0.0)
        {
            double segEnd = System.Math.Min(vEnd, 0.0);
            int subSegs = System.Math.Clamp((int)System.Math.Ceiling((segEnd - vStart) * 2.0), 1, 16);
            double step = (segEnd - vStart) / subSegs;
            for (int s = 0; s < subSegs; s++)
                total += IntegrateSpeedSingleSegment(curve, vStart + s * step, vStart + (s + 1) * step);
        }

        // Integrate positive native region [max(vStart, 0), vEnd] split cleanly at interior knots.
        if (vEnd > 0.0)
        {
            double cur = System.Math.Max(vStart, 0.0);
            int deg = curve.Degree;
            int n = curve.Count;
            var knots = curve.Knots;

            for (int i = deg + 1; i < n; i++)
            {
                double k = knots[i];
                if (k > cur + 1e-14 && k < vEnd - 1e-14)
                {
                    total += IntegrateSpeedSingleSegment(curve, cur, k);
                    cur = k;
                }
            }

            if (vEnd > cur + 1e-15)
                total += IntegrateSpeedSingleSegment(curve, cur, vEnd);
        }

        return sign * total;
    }

    private static double IntegrateSpeedSingleSegment(BSplineCurveData curve, double a, double b)
    {
        double half = 0.5 * (b - a);
        double mid = 0.5 * (a + b);
        double sum = 0.0;
        for (int i = 0; i < GlNodes.Length; i++)
        {
            double v = mid + half * GlNodes[i];
            EvaluateCurveExtended(curve, v, out _, out var d1, out _);
            sum += GlWeights[i] * d1.Length;
        }
        return half * sum;
    }

    private static double ComputeCurveArcLength(BSplineCurveData curve, double v0, double v1)
        => IntegrateSpeed(curve, v0, v1);

    private static bool TrySolveSignedArcLengthParameter(
        BSplineCurveData curve,
        double totalArcLength,
        double targetL,
        out double a,
        out double achievedL,
        out string error)
    {
        error = string.Empty;
        if (System.Math.Abs(targetL) < ZeroDeltaTolerance || totalArcLength <= 1e-12)
        {
            a = 0.0;
            achievedL = 0.0;
            return true;
        }

        double tolL = 1e-12 * System.Math.Max(1.0, System.Math.Abs(targetL));

        if (targetL < 0.0)
        {
            // Shrink: solve integral_0^a ||C'(v)|| dv = -targetL with a in (0, 1).
            double want = -targetL;
            double lo = 0.0;
            double hi = 1.0;
            a = System.Math.Clamp(want / totalArcLength, 1e-6, 0.999);

            for (int iter = 0; iter < 60; iter++)
            {
                double curLen = IntegrateSpeed(curve, 0.0, a);
                double f = curLen - want;
                if (System.Math.Abs(f) <= tolL || (hi - lo) <= 1e-13)
                {
                    achievedL = -curLen;
                    return true;
                }

                if (f < 0.0) lo = a;
                else hi = a;

                EvaluateCurveExtended(curve, a, out _, out var d1, out _);
                double speed = d1.Length;
                double next = speed > 1e-12 ? a - f / speed : 0.5 * (lo + hi);
                if (next <= lo || next >= hi || !double.IsFinite(next))
                    next = 0.5 * (lo + hi);
                a = next;
            }

            achievedL = -IntegrateSpeed(curve, 0.0, a);
            return true;
        }
        else
        {
            // Extend outward: solve integral_a^0 ||C_ext'(v)|| dv = targetL with a < 0.
            EvaluateCurveExtended(curve, 0.0, out _, out var d0, out double w0);
            double initialSpeed = System.Math.Max(d0.Length, totalArcLength);
            if (initialSpeed <= 1e-12)
            {
                a = 0.0;
                achievedL = 0.0;
                error = "Side boundary curve has zero start derivative.";
                return false;
            }

            double minAllowedWeight = curve.IsRational ? RationalWeightFloor * System.Math.Abs(w0) : 0.0;
            double hi = 0.0;
            double lo = -targetL / initialSpeed;
            if (lo > -1e-6) lo = -1e-6;

            // Expand lower bracket until integral_lo^0 >= targetL (guarding against rational weight poles).
            bool hitPole = false;
            for (int expand = 0; expand < 40; expand++)
            {
                if (curve.IsRational && HasRationalWeightDrop(curve, lo, minAllowedWeight))
                {
                    // Binary-search safe lower bound before the rational pole.
                    double safeHi = hi;
                    double unsafeLo = lo;
                    for (int k = 0; k < 30; k++)
                    {
                        double mid = 0.5 * (safeHi + unsafeLo);
                        if (HasRationalWeightDrop(curve, mid, minAllowedWeight))
                            unsafeLo = mid;
                        else
                            safeHi = mid;
                    }
                    lo = safeHi;
                    hitPole = true;
                    break;
                }

                double spanLen = IntegrateSpeed(curve, lo, 0.0);
                if (spanLen >= targetL)
                    break;

                hi = lo;
                lo *= 2.0;
                if (lo < -1e6)
                    break;
            }

            double maxReachable = IntegrateSpeed(curve, lo, 0.0);
            if (hitPole && maxReachable < targetL)
            {
                a = lo;
                achievedL = maxReachable;
                return true;
            }

            if (maxReachable < targetL)
            {
                a = lo;
                achievedL = maxReachable;
                return true;
            }

            // Safeguarded Newton + bisection on [lo, hi] where g(a) = integral_a^0 ||C_ext'(v)|| dv - targetL.
            // Note: g(lo) >= 0, g(hi) <= 0, dg/da = -||C_ext'(a)|| < 0.
            a = 0.5 * (lo + hi);
            for (int iter = 0; iter < 60; iter++)
            {
                double curLen = IntegrateSpeed(curve, a, 0.0);
                double g = curLen - targetL;
                if (System.Math.Abs(g) <= tolL || (hi - lo) <= 1e-13 * System.Math.Max(1.0, System.Math.Abs(a)))
                {
                    achievedL = curLen;
                    return true;
                }

                if (g > 0.0) lo = a;
                else hi = a;

                EvaluateCurveExtended(curve, a, out _, out var d1, out _);
                double speed = d1.Length;
                // Newton step: a_next = a - g / (-speed) = a + g / speed.
                double next = speed > 1e-12 ? a + g / speed : 0.5 * (lo + hi);
                if (next <= lo || next >= hi || !double.IsFinite(next))
                    next = 0.5 * (lo + hi);
                a = next;
            }

            achievedL = IntegrateSpeed(curve, a, 0.0);
            return true;
        }
    }

    private static bool HasRationalWeightDrop(BSplineCurveData curve, double vMin, double minAllowedWeight)
    {
        const int checks = 8;
        for (int i = 1; i <= checks; i++)
        {
            double v = vMin * ((double)i / checks);
            EvaluateCurveExtended(curve, v, out _, out _, out double w);
            if (!double.IsFinite(w) || w <= minAllowedWeight)
                return true;
        }
        return false;
    }

    // -------------------------------------------------------------------------
    // Exact 1D Curve Extrapolation / Shrink Operators
    // -------------------------------------------------------------------------

    /// <summary>
    /// Exact de Casteljau affine reparameterization of a single-span Bezier curve from [0, 1] to [a, 1].
    /// Works identically for a &lt; 0 (extend) and 0 &lt; a &lt; 1 (shrink), rational and non-rational.
    /// </summary>
    private static BSplineCurveData ReparameterizeSingleSpanCurve(BSplineCurveData curve, double a)
    {
        int q = curve.Degree;
        bool isRational = curve.IsRational;
        var srcWeights = curve.Weights;

        var h = new Vec3[q + 1];
        var w = new double[q + 1];
        for (int i = 0; i <= q; i++)
        {
            double wi = isRational ? srcWeights![i] : 1.0;
            h[i] = curve.ControlPoints[i] * wi;
            w[i] = wi;
        }

        var outH = new Vec3[q + 1];
        var outW = new double[q + 1];
        outH[q] = h[q];
        outW[q] = w[q];

        double oneMinus = 1.0 - a;
        for (int r = 1; r <= q; r++)
        {
            int limit = q - r;
            for (int i = 0; i <= limit; i++)
            {
                h[i] = h[i] * oneMinus + h[i + 1] * a;
                w[i] = w[i] * oneMinus + w[i + 1] * a;
            }
            outH[limit] = h[limit];
            outW[limit] = w[limit];
        }

        var outCps = new Vec3[q + 1];
        var outWeights = isRational ? new double[q + 1] : null;
        for (int i = 0; i <= q; i++)
        {
            double wi = outW[i];
            outCps[i] = System.Math.Abs(wi) > 1e-14 ? outH[i] / wi : outH[i];
            if (outWeights != null)
                outWeights[i] = wi;
        }

        return new BSplineCurveData
        {
            Degree = q,
            Knots = BSplineBasis.CreateClampedUniformKnots(q, 1),
            ControlPoints = outCps,
            Weights = outWeights
        };
    }

    /// <summary>
    /// Exact multi-span B-Spline positive extension (a &lt; 0) via first-span blossom continuation.
    /// Moves clamped start knots from 0 to a, updates only the first q control points via generalized
    /// de Casteljau (inverse Boehm), preserves all interior spans and C^{q-1} continuity exactly,
    /// and renormalizes the knot vector [a, 1] -> [0, 1].
    /// </summary>
    private static BSplineCurveData ExtendMultiSpanCurveStart(BSplineCurveData curve, double a)
    {
        int q = curve.Degree;
        int n = curve.Count;
        var knots = curve.Knots;
        bool isRational = curve.IsRational;
        var srcWeights = curve.Weights;

        var h = new Vec3[q + 1];
        var w = new double[q + 1];
        for (int i = 0; i <= q; i++)
        {
            double wi = isRational ? srcWeights![i] : 1.0;
            h[i] = curve.ControlPoints[i] * wi;
            w[i] = wi;
        }

        var outH = new Vec3[q + 1];
        var outW = new double[q + 1];
        outH[q] = h[q];
        outW[q] = w[q];

        for (int r = 1; r <= q; r++)
        {
            int limit = q - r;
            for (int i = 0; i <= limit; i++)
            {
                double tRight = knots[q + i + 1];
                double alpha = tRight > 1e-14 ? a / tRight : 0.0;
                double oneMinus = 1.0 - alpha;
                h[i] = h[i] * oneMinus + h[i + 1] * alpha;
                w[i] = w[i] * oneMinus + w[i + 1] * alpha;
            }
            outH[limit] = h[limit];
            outW[limit] = w[limit];
        }

        var newCps = new Vec3[n];
        var newWeights = isRational ? new double[n] : null;

        for (int i = 0; i <= q; i++)
        {
            double wi = outW[i];
            newCps[i] = System.Math.Abs(wi) > 1e-14 ? outH[i] / wi : outH[i];
            if (newWeights != null)
                newWeights[i] = wi;
        }

        for (int i = q + 1; i < n; i++)
        {
            newCps[i] = curve.ControlPoints[i];
            if (newWeights != null && srcWeights != null)
                newWeights[i] = srcWeights[i];
        }

        // Shift start clamped knots to a and renormalize [a, 1] -> [0, 1].
        var newKnots = new double[knots.Length];
        double invSpan = 1.0 / (1.0 - a);
        for (int i = 0; i <= q; i++)
            newKnots[i] = 0.0;
        for (int i = q + 1; i < n; i++)
            newKnots[i] = System.Math.Clamp((knots[i] - a) * invSpan, 0.0, 1.0);
        for (int i = n; i < knots.Length; i++)
            newKnots[i] = 1.0;

        return new BSplineCurveData
        {
            Degree = q,
            Knots = newKnots,
            ControlPoints = newCps,
            Weights = newWeights
        };
    }

    /// <summary>
    /// Exact multi-span B-Spline negative shrink (0 &lt; a &lt; 1) via Boehm knot insertion at v = a
    /// up to multiplicity q, trimming the prefix &lt; a, and renormalizing [a, 1] -> [0, 1].
    /// </summary>
    private static BSplineCurveData ShrinkMultiSpanCurveStart(BSplineCurveData curve, double a)
    {
        int q = curve.Degree;
        double splitV = System.Math.Clamp(a, 1e-12, 1.0 - 1e-12);

        // Snap to an existing interior knot if within 1e-10 to prevent zero-length sliver spans.
        for (int i = q + 1; i < curve.Count; i++)
        {
            if (System.Math.Abs(curve.Knots[i] - splitV) <= 1e-10)
            {
                splitV = curve.Knots[i];
                break;
            }
        }

        BSplineCurveData work = curve;
        int curMult = CountKnotMultiplicity(work.Knots, splitV, 1e-10);
        for (int r = curMult; r < q; r++)
            work = BSplineBasis.InsertKnotCurve(work, splitV);

        int firstIdx = FindFirstKnotIndex(work.Knots, splitV, 1e-10);
        int ctrlStart = firstIdx - 1;
        int newCount = work.Count - ctrlStart;

        var newCps = new Vec3[newCount];
        var newWeights = work.IsRational ? new double[newCount] : null;
        for (int i = 0; i < newCount; i++)
        {
            newCps[i] = work.ControlPoints[ctrlStart + i];
            if (newWeights != null && work.Weights != null)
                newWeights[i] = work.Weights[ctrlStart + i];
        }

        var newKnots = new double[newCount + q + 1];
        double invSpan = 1.0 / (1.0 - splitV);
        for (int i = 0; i <= q; i++)
            newKnots[i] = 0.0;

        int interiorCount = newCount - q - 1;
        int srcInteriorStart = firstIdx + q;
        for (int i = 0; i < interiorCount; i++)
            newKnots[q + 1 + i] = System.Math.Clamp((work.Knots[srcInteriorStart + i] - splitV) * invSpan, 0.0, 1.0);

        for (int i = newCount; i < newKnots.Length; i++)
            newKnots[i] = 1.0;

        return new BSplineCurveData
        {
            Degree = q,
            Knots = newKnots,
            ControlPoints = newCps,
            Weights = newWeights
        };
    }

    // -------------------------------------------------------------------------
    // Proportional Fast Path (|a0 - a1| < 1e-10)
    // -------------------------------------------------------------------------

    private static BSplineSurfaceData SolveProportional(BSplineSurfaceData canonical, double a)
    {
        int uCount = canonical.UCount;
        bool isRational = canonical.IsRational;

        BSplineCurveData firstCol = ExtendOrShrinkCurve(ExtractVColumnCurve(canonical, 0), a);
        int newVCount = firstCol.Count;
        var newVKnots = firstCol.Knots;
        var newCps = new Vec3[uCount, newVCount];
        var newWeights = isRational ? new double[uCount, newVCount] : null;

        for (int j = 0; j < newVCount; j++)
        {
            newCps[0, j] = firstCol.ControlPoints[j];
            if (newWeights != null && firstCol.Weights != null)
                newWeights[0, j] = firstCol.Weights[j];
        }

        for (int i = 1; i < uCount; i++)
        {
            var col = ExtendOrShrinkCurve(ExtractVColumnCurve(canonical, i), a);
            for (int j = 0; j < newVCount; j++)
            {
                newCps[i, j] = col.ControlPoints[j];
                if (newWeights != null && col.Weights != null)
                    newWeights[i, j] = col.Weights[j];
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = canonical.UDegree,
            VDegree = canonical.VDegree,
            UKnots = (double[])canonical.UKnots.Clone(),
            VKnots = newVKnots,
            ControlPoints = newCps,
            Weights = newWeights
        };
    }

    // -------------------------------------------------------------------------
    // Unequal / Pivoted Along Edge Path (a0 != a1)
    // -------------------------------------------------------------------------

    private static BSplineSurfaceData SolveUnequalAlongEdge(
        ExtendPreparedSurface prepared,
        double a0,
        double a1)
    {
        var canonical = prepared.CanonicalSurface;
        var c0 = prepared.Side0Curve;
        var c1 = prepared.Side1Curve;

        int p = canonical.UDegree;
        int q = canonical.VDegree;
        int uCount = canonical.UCount;
        var uKnots = canonical.UKnots;
        bool isRational = canonical.IsRational;

        // Step 1: Exact transformed side edges tildeC0 and tildeC1.
        var tildeC0 = ExtendOrShrinkCurve(c0, a0);
        var tildeC1 = ExtendOrShrinkCurve(c1, a1);

        // Select common output V knot vector & control count.
        double[] targetVKnots = SelectTargetVKnots(canonical, tildeC0, tildeC1, a0, a1);
        int newVCount = targetVKnots.Length - q - 1;

        // Express tildeC0 and tildeC1 in targetVKnots (exact copy when knots match, e.g., all single-span surfaces).
        (Vec3[] c0Cps, double[]? c0Wts) = AlignCurveToTargetKnots(tildeC0, targetVKnots, q);
        (Vec3[] c1Cps, double[]? c1Wts) = AlignCurveToTargetKnots(tildeC1, targetVKnots, q);

        // If uCount == 2 (linear in U, no interior U-columns), the two exact side edges define the entire surface!
        if (uCount == 2)
        {
            var cps2 = new Vec3[2, newVCount];
            var wts2 = isRational ? new double[2, newVCount] : null;
            for (int j = 0; j < newVCount; j++)
            {
                cps2[0, j] = c0Cps[j];
                cps2[1, j] = c1Cps[j];
                if (wts2 != null && c0Wts != null && c1Wts != null)
                {
                    wts2[0, j] = c0Wts[j];
                    wts2[1, j] = c1Wts[j];
                }
            }

            return new BSplineSurfaceData
            {
                UDegree = p,
                VDegree = q,
                UKnots = (double[])uKnots.Clone(),
                VKnots = targetVKnots,
                ControlPoints = cps2,
                Weights = wts2
            };
        }

        // Step 2 & 3: Prepare cached U sampling grid, original front points, and U pinned-end fit operator.
        EnsurePreparedUCaches(prepared);
        double[] uParams = prepared.CachedUParams!;
        Vec3[] origFrontPts = prepared.CachedOrigFrontPts!;
        PinnedEndFitOperator uFitOp = prepared.CachedUFitOp!;
        int sampleU = uParams.Length;

        double[] vParams;
        PinnedEndFitOperator vFitOp;
        if (canonical.VSpans == 1)
        {
            EnsurePreparedSingleSpanVCache(prepared, targetVKnots);
            vParams = prepared.CachedSingleSpanVParams!;
            vFitOp = prepared.CachedSingleSpanVFitOp!;
        }
        else
        {
            int sampleVCount = System.Math.Clamp(newVCount * 4 + 1, 17, 41);
            vParams = CreateUniformParams(sampleVCount);
            vFitOp = BuildPinnedEndFitOperator(vParams, q, targetVKnots);
        }
        int sampleV = vParams.Length;

        Vec3 origA0 = canonical.ControlPoints[0, 0];
        Vec3 origA1 = canonical.ControlPoints[uCount - 1, 0];
        Vec3 newA0 = c0Cps[0];
        Vec3 newA1 = c1Cps[0];

        Vec3 origChord = origA1 - origA0;
        Vec3 newChord = newA1 - newA0;
        double origChordLen = origChord.Length;
        double newChordLen = newChord.Length;
        double chordScale = origChordLen > 1e-12 ? newChordLen / origChordLen : 1.0;

        var rot = origChord.TryUnitize(out var eOrig) && newChord.TryUnitize(out var eNew)
            ? MinimalRotation.FromTo(eOrig, eNew)
            : MinimalRotation.Identity;

        // Step 4: Project Q_target(u) onto S_ext(u*, v*) via warm-started 2D Gauss-Newton.
        var uFront = new double[sampleU];
        var vFront = new double[sampleU];
        uFront[0] = 0.0;
        vFront[0] = a0;
        uFront[sampleU - 1] = 1.0;
        vFront[sampleU - 1] = a1;

        double vMinBound = System.Math.Min(a0, a1) - System.Math.Max(0.5, System.Math.Abs(a0 - a1));
        double vMaxBound = 0.995;
        double duStep = 1.0 / (sampleU - 1);
        double dvStep = (a1 - a0) / (sampleU - 1);

        for (int k = 1; k < sampleU - 1; k++)
        {
            double u = uParams[k];
            Vec3 origChordPt = Vec3.Lerp(origA0, origA1, u);
            Vec3 dev = origFrontPts[k] - origChordPt;
            Vec3 qTarget = Vec3.Lerp(newA0, newA1, u) + rot.Apply(dev) * chordScale;

            double uGuess = System.Math.Clamp(uFront[k - 1] + duStep, 0.0, 1.0);
            double vGuess = System.Math.Clamp(vFront[k - 1] + dvStep, vMinBound, vMaxBound);
            ProjectPointOntoExtrapolatedSurface(
                canonical, qTarget, uGuess, vGuess, vMinBound, vMaxBound,
                out uFront[k], out vFront[k]);
        }

        // Step 5: Sample X(u, vTilde) = S_ext(u*, v*) and apply precomputed separable 2D pinned least-squares fit
        // with 3 boundaries HARD-PINNED:
        //   - Left side (i = 0)        = c0Cps (and c0Wts)
        //   - Right side (i = uCount-1)= c1Cps (and c1Wts)
        //   - Opposite edge (j = newVCount-1) = canonical.ControlPoints[i, canonical.VCount - 1]
        if (isRational && TryFitUnequalRational(
            canonical, uParams, vParams, uFront, vFront,
            targetVKnots, uFitOp, vFitOp, c0Cps, c0Wts!, c1Cps, c1Wts!,
            out var ratCps, out var ratWts))
        {
            return new BSplineSurfaceData
            {
                UDegree = p,
                VDegree = q,
                UKnots = (double[])uKnots.Clone(),
                VKnots = targetVKnots,
                ControlPoints = ratCps,
                Weights = ratWts
            };
        }

        // Fast non-rational separable 2D pinned least-squares fit using precomputed projection matrices.
        var midCps = new Vec3[uCount, sampleV];
        var rowSamples = new Vec3[sampleU];
        var fittedRow = new Vec3[uCount];

        for (int l = 0; l < sampleV - 1; l++)
        {
            double vt = vParams[l];
            double oneMinusVt = 1.0 - vt;

            EvaluateCurveRationalFast(c0Cps, c0Wts, q, targetVKnots, vt, out rowSamples[0]);
            EvaluateCurveRationalFast(c1Cps, c1Wts, q, targetVKnots, vt, out rowSamples[sampleU - 1]);

            for (int k = 1; k < sampleU - 1; k++)
            {
                double uStar = oneMinusVt * uFront[k] + vt * uParams[k];
                double vStar = oneMinusVt * vFront[k] + vt;
                EvaluateSurfaceExtendedPositionOnly(canonical, uStar, vStar, out rowSamples[k], out _);
            }

            uFitOp.FitInto(rowSamples, fittedRow);
            for (int i = 0; i < uCount; i++)
                midCps[i, l] = fittedRow[i];
        }

        // Pin the opposite edge row (l = sampleV - 1) directly to original opposite-edge CVs.
        int origLastV = canonical.VCount - 1;
        for (int i = 0; i < uCount; i++)
            midCps[i, sampleV - 1] = canonical.ControlPoints[i, origLastV];

        var finalCps = new Vec3[uCount, newVCount];
        for (int j = 0; j < newVCount; j++)
        {
            finalCps[0, j] = c0Cps[j];
            finalCps[uCount - 1, j] = c1Cps[j];
        }

        var colSamples = new Vec3[sampleV];
        var fittedCol = new Vec3[newVCount];
        for (int i = 1; i < uCount - 1; i++)
        {
            for (int l = 0; l < sampleV; l++)
                colSamples[l] = midCps[i, l];

            vFitOp.FitInto(colSamples, fittedCol);
            for (int j = 0; j < newVCount; j++)
                finalCps[i, j] = fittedCol[j];

            // Guarantee exact opposite-edge CV invariance.
            finalCps[i, newVCount - 1] = canonical.ControlPoints[i, origLastV];
        }

        return new BSplineSurfaceData
        {
            UDegree = p,
            VDegree = q,
            UKnots = (double[])uKnots.Clone(),
            VKnots = targetVKnots,
            ControlPoints = finalCps,
            Weights = null
        };
    }

    private static void EnsurePreparedUCaches(ExtendPreparedSurface prepared)
    {
        if (prepared.CachedUFitOp is not null)
            return;

        var canonical = prepared.CanonicalSurface;
        int sampleU = System.Math.Clamp(canonical.UCount * 4 + 1, 17, 41);
        double[] uParams = CreateUniformParams(sampleU);
        var origFront = new Vec3[sampleU];
        for (int k = 0; k < sampleU; k++)
            BSplineBasis.EvaluateSurfaceRational(canonical, uParams[k], 0.0, out origFront[k], out _, out _, out _, out _, out _);

        prepared.CachedUParams = uParams;
        prepared.CachedOrigFrontPts = origFront;
        prepared.CachedUFitOp = BuildPinnedEndFitOperator(uParams, canonical.UDegree, canonical.UKnots);
    }

    private static void EnsurePreparedSingleSpanVCache(ExtendPreparedSurface prepared, double[] targetVKnots)
    {
        if (prepared.CachedSingleSpanVFitOp is not null)
            return;

        int q = prepared.CanonicalSurface.VDegree;
        int newVCount = targetVKnots.Length - q - 1;
        int sampleV = System.Math.Clamp(newVCount * 4 + 1, 17, 41);
        double[] vParams = CreateUniformParams(sampleV);
        prepared.CachedSingleSpanVParams = vParams;
        prepared.CachedSingleSpanVFitOp = BuildPinnedEndFitOperator(vParams, q, targetVKnots);
    }

    private static double[] CreateUniformParams(int count)
    {
        var arr = new double[count];
        for (int i = 0; i < count; i++)
            arr[i] = (double)i / (count - 1);
        return arr;
    }

    private static PinnedEndFitOperator BuildPinnedEndFitOperator(double[] parameters, int degree, double[] knots)
    {
        int nCtrl = knots.Length - degree - 1;
        int sampleCount = parameters.Length;
        int freeCount = nCtrl - 2;
        if (freeCount <= 0)
        {
            return new PinnedEndFitOperator(
                nCtrl, sampleCount, new double[0, sampleCount], Array.Empty<double>(), Array.Empty<double>());
        }

        var ata = new double[freeCount, freeCount];
        var at = new double[freeCount, sampleCount];
        var b0 = new double[sampleCount];
        var bEnd = new double[sampleCount];

        int stride = degree + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];

        for (int s = 0; s < sampleCount; s++)
        {
            double t = System.Math.Clamp(parameters[s], knots[degree], knots[nCtrl]);
            int span = BSplineBasis.FindSpan(nCtrl, degree, knots, t);
            BSplineBasis.EvaluateBasisDerivativesInto(span, t, degree, knots, 0, basis);
            int iStart = span - degree;

            for (int k = 0; k <= degree; k++)
            {
                int idx = iStart + k;
                double val = basis[k];
                if (idx == 0)
                    b0[s] = val;
                else if (idx == nCtrl - 1)
                    bEnd[s] = val;
                else
                    at[idx - 1, s] = val;
            }

            for (int a = 0; a <= degree; a++)
            {
                int idxA = iStart + a;
                if (idxA <= 0 || idxA >= nCtrl - 1) continue;
                int row = idxA - 1;
                double na = basis[a];
                for (int b = 0; b <= degree; b++)
                {
                    int idxB = iStart + b;
                    if (idxB <= 0 || idxB >= nCtrl - 1) continue;
                    ata[row, idxB - 1] += na * basis[b];
                }
            }
        }

        double[,] weights = DenseLinearSolver.SolveMultiRhs(ata, at);
        var startEndCoeff = new double[freeCount];
        var finishEndCoeff = new double[freeCount];
        for (int r = 0; r < freeCount; r++)
        {
            double c0 = 0.0;
            double cEnd = 0.0;
            for (int s = 0; s < sampleCount; s++)
            {
                double w = weights[r, s];
                c0 += w * b0[s];
                cEnd += w * bEnd[s];
            }
            startEndCoeff[r] = c0;
            finishEndCoeff[r] = cEnd;
        }

        return new PinnedEndFitOperator(nCtrl, sampleCount, weights, startEndCoeff, finishEndCoeff);
    }

    private static bool TryFitUnequalRational(
        BSplineSurfaceData canonical,
        double[] uParams,
        double[] vParams,
        double[] uFront,
        double[] vFront,
        double[] targetVKnots,
        PinnedEndFitOperator uFitOp,
        PinnedEndFitOperator vFitOp,
        Vec3[] c0Cps,
        double[] c0Wts,
        Vec3[] c1Cps,
        double[] c1Wts,
        out Vec3[,] outCps,
        out double[,] outWeights)
    {
        int q = canonical.VDegree;
        int uCount = canonical.UCount;
        int newVCount = targetVKnots.Length - q - 1;
        var origWeights = canonical.Weights!;
        int sampleU = uParams.Length;
        int sampleV = vParams.Length;

        var midH = new Vec3[uCount, sampleV];
        var midW = new double[uCount, sampleV];
        var rowH = new Vec3[sampleU];
        var rowW = new double[sampleU];
        var fittedRowH = new Vec3[uCount];
        var fittedRowW = new double[uCount];

        for (int l = 0; l < sampleV - 1; l++)
        {
            double vt = vParams[l];
            double oneMinusVt = 1.0 - vt;

            EvaluateCurveHomogeneous(c0Cps, c0Wts, q, targetVKnots, vt, out rowH[0], out rowW[0]);
            EvaluateCurveHomogeneous(c1Cps, c1Wts, q, targetVKnots, vt, out rowH[sampleU - 1], out rowW[sampleU - 1]);

            for (int k = 1; k < sampleU - 1; k++)
            {
                double uStar = oneMinusVt * uFront[k] + vt * uParams[k];
                double vStar = oneMinusVt * vFront[k] + vt;
                EvaluateSurfaceExtendedPositionOnly(canonical, uStar, vStar, out var pt, out double w);
                rowH[k] = pt * w;
                rowW[k] = w;
            }

            uFitOp.FitInto(rowH, fittedRowH);
            uFitOp.FitScalarInto(rowW, fittedRowW);
            for (int i = 0; i < uCount; i++)
            {
                midH[i, l] = fittedRowH[i];
                midW[i, l] = fittedRowW[i];
            }
        }

        int origLastV = canonical.VCount - 1;
        for (int i = 0; i < uCount; i++)
        {
            double w = origWeights[i, origLastV];
            midH[i, sampleV - 1] = canonical.ControlPoints[i, origLastV] * w;
            midW[i, sampleV - 1] = w;
        }

        outCps = new Vec3[uCount, newVCount];
        outWeights = new double[uCount, newVCount];

        for (int j = 0; j < newVCount; j++)
        {
            outCps[0, j] = c0Cps[j];
            outWeights[0, j] = c0Wts[j];
            outCps[uCount - 1, j] = c1Cps[j];
            outWeights[uCount - 1, j] = c1Wts[j];
        }

        var colH = new Vec3[sampleV];
        var colW = new double[sampleV];
        var fittedColH = new Vec3[newVCount];
        var fittedColW = new double[newVCount];
        for (int i = 1; i < uCount - 1; i++)
        {
            for (int l = 0; l < sampleV; l++)
            {
                colH[l] = midH[i, l];
                colW[l] = midW[i, l];
            }

            vFitOp.FitInto(colH, fittedColH);
            vFitOp.FitScalarInto(colW, fittedColW);

            for (int j = 0; j < newVCount; j++)
            {
                double w = fittedColW[j];
                if (!double.IsFinite(w) || w <= RationalWeightFloor)
                    return false;

                outWeights[i, j] = w;
                outCps[i, j] = fittedColH[j] / w;
            }

            outCps[i, newVCount - 1] = canonical.ControlPoints[i, origLastV];
            outWeights[i, newVCount - 1] = origWeights[i, origLastV];
        }

        return true;
    }

    // -------------------------------------------------------------------------
    // Fast Position-Only Evaluator for Step 5 Grid Sampling (skips all derivatives)
    // -------------------------------------------------------------------------

    private static void EvaluateSurfaceExtendedPositionOnly(
        BSplineSurfaceData canonical,
        double u,
        double v,
        out Vec3 p,
        out double weight)
    {
        int uDeg = canonical.UDegree;
        int vDeg = canonical.VDegree;
        int uCount = canonical.UCount;
        var uKnots = canonical.UKnots;
        var vKnots = canonical.VKnots;
        bool isRational = canonical.IsRational;
        var wts = canonical.Weights;

        u = System.Math.Clamp(u, 0.0, 1.0);
        int spanU = BSplineBasis.FindSpan(uCount, uDeg, uKnots, u);
        Span<double> nu = uDeg + 1 <= 32 ? stackalloc double[uDeg + 1] : new double[uDeg + 1];
        BSplineBasis.EvaluateBasisDerivativesInto(spanU, u, uDeg, uKnots, 0, nu);
        int uStart = spanU - uDeg;

        if (v >= 0.0)
        {
            double vClamped = System.Math.Clamp(v, 0.0, 1.0);
            int spanV = BSplineBasis.FindSpan(canonical.VCount, vDeg, vKnots, vClamped);
            Span<double> nv = vDeg + 1 <= 32 ? stackalloc double[vDeg + 1] : new double[vDeg + 1];
            BSplineBasis.EvaluateBasisDerivativesInto(spanV, vClamped, vDeg, vKnots, 0, nv);
            int vStart = spanV - vDeg;

            if (!isRational)
            {
                Vec3 acc = Vec3.Zero;
                for (int i = 0; i <= uDeg; i++)
                {
                    double u0 = nu[i];
                    int ui = uStart + i;
                    for (int j = 0; j <= vDeg; j++)
                        acc += canonical.ControlPoints[ui, vStart + j] * (u0 * nv[j]);
                }
                p = acc;
                weight = 1.0;
                return;
            }

            Vec3 a = Vec3.Zero;
            double w0 = 0.0;
            for (int i = 0; i <= uDeg; i++)
            {
                double u0 = nu[i];
                int ui = uStart + i;
                for (int j = 0; j <= vDeg; j++)
                {
                    int vj = vStart + j;
                    double bw = u0 * nv[j] * wts![ui, vj];
                    a += canonical.ControlPoints[ui, vj] * bw;
                    w0 += bw;
                }
            }
            weight = w0;
            p = System.Math.Abs(w0) > 1e-14 ? a / w0 : a;
            return;
        }

        // Exact first-V-span polynomial continuation for v < 0 (position only).
        Span<Vec3> h = vDeg + 1 <= 16 ? stackalloc Vec3[vDeg + 1] : new Vec3[vDeg + 1];
        Span<double> w = vDeg + 1 <= 16 ? stackalloc double[vDeg + 1] : new double[vDeg + 1];

        for (int j = 0; j <= vDeg; j++)
        {
            Vec3 hj = Vec3.Zero;
            double wj = 0.0;
            for (int i = 0; i <= uDeg; i++)
            {
                int ui = uStart + i;
                double wij = isRational ? wts![ui, j] : 1.0;
                double bw = nu[i] * wij;
                hj += canonical.ControlPoints[ui, j] * bw;
                wj += bw;
            }
            h[j] = hj;
            w[j] = wj;
        }

        for (int r = 1; r <= vDeg; r++)
        {
            int limit = vDeg - r;
            for (int j = 0; j <= limit; j++)
            {
                double tRight = vKnots[vDeg + j + 1];
                double alpha = tRight > 1e-14 ? v / tRight : 0.0;
                double oneMinus = 1.0 - alpha;
                h[j] = h[j] * oneMinus + h[j + 1] * alpha;
                w[j] = w[j] * oneMinus + w[j + 1] * alpha;
            }
        }

        weight = w[0];
        p = System.Math.Abs(weight) > 1e-14 ? h[0] / weight : h[0];
    }

    // -------------------------------------------------------------------------
    // Exact Extrapolated Surface Evaluator S_ext(u, v) & 2D Gauss-Newton Projection
    // -------------------------------------------------------------------------

    private static void EvaluateSurfaceExtended(
        BSplineSurfaceData canonical,
        double u,
        double v,
        out Vec3 p,
        out Vec3 su,
        out Vec3 sv,
        out double weight)
    {
        int uDeg = canonical.UDegree;
        int vDeg = canonical.VDegree;
        int uCount = canonical.UCount;
        var uKnots = canonical.UKnots;
        var vKnots = canonical.VKnots;

        u = System.Math.Clamp(u, 0.0, 1.0);

        if (v >= 0.0)
        {
            double vClamped = System.Math.Clamp(v, 0.0, 1.0);
            if (!canonical.IsRational)
            {
                BSplineBasis.EvaluateSurface(canonical, u, vClamped, out p, out su, out sv, out _, out _, out _);
                weight = 1.0;
                return;
            }

            EvaluateSurfaceRationalWithWeight(canonical, u, vClamped, out p, out su, out sv, out weight);
            return;
        }

        // Exact first-V-span polynomial continuation for v < 0.
        int spanU = BSplineBasis.FindSpan(uCount, uDeg, uKnots, u);
        int uStride = uDeg + 1;
        Span<double> nu = 2 * uStride <= 64 ? stackalloc double[2 * uStride] : new double[2 * uStride];
        BSplineBasis.EvaluateBasisDerivativesInto(spanU, u, uDeg, uKnots, 1, nu);

        bool isRational = canonical.IsRational;
        var wts = canonical.Weights;
        int uStart = spanU - uDeg;

        Span<Vec3> h = vDeg + 1 <= 16 ? stackalloc Vec3[vDeg + 1] : new Vec3[vDeg + 1];
        Span<double> w = vDeg + 1 <= 16 ? stackalloc double[vDeg + 1] : new double[vDeg + 1];
        Span<Vec3> hu = vDeg + 1 <= 16 ? stackalloc Vec3[vDeg + 1] : new Vec3[vDeg + 1];
        Span<double> wu = vDeg + 1 <= 16 ? stackalloc double[vDeg + 1] : new double[vDeg + 1];

        for (int j = 0; j <= vDeg; j++)
        {
            Vec3 hj = Vec3.Zero;
            Vec3 huj = Vec3.Zero;
            double wj = 0.0;
            double wuj = 0.0;

            for (int i = 0; i <= uDeg; i++)
            {
                int ui = uStart + i;
                double wij = isRational ? wts![ui, j] : 1.0;
                Vec3 hcp = canonical.ControlPoints[ui, j] * wij;
                double b0 = nu[i];
                double b1 = nu[uStride + i];

                hj += hcp * b0;
                huj += hcp * b1;
                wj += wij * b0;
                wuj += wij * b1;
            }

            h[j] = hj;
            w[j] = wj;
            hu[j] = huj;
            wu[j] = wuj;
        }

        Vec3 hPrev1 = Vec3.Zero;
        double wPrev1 = 1.0;
        if (vDeg == 1)
        {
            hPrev1 = h[1];
            wPrev1 = w[1];
        }

        for (int r = 1; r <= vDeg; r++)
        {
            int limit = vDeg - r;
            for (int j = 0; j <= limit; j++)
            {
                double tRight = vKnots[vDeg + j + 1];
                double alpha = tRight > 1e-14 ? v / tRight : 0.0;
                double oneMinus = 1.0 - alpha;

                h[j] = h[j] * oneMinus + h[j + 1] * alpha;
                w[j] = w[j] * oneMinus + w[j + 1] * alpha;
                hu[j] = hu[j] * oneMinus + hu[j + 1] * alpha;
                wu[j] = wu[j] * oneMinus + wu[j + 1] * alpha;
            }

            if (r == vDeg - 1)
            {
                hPrev1 = h[1];
                wPrev1 = w[1];
            }
        }

        Vec3 h0 = h[0];
        double w0 = w[0];
        weight = w0;

        double k1 = vKnots[vDeg + 1];
        double denom = k1 - v;
        double derivScale = System.Math.Abs(denom) > 1e-14 ? vDeg / denom : 0.0;
        Vec3 hv = (hPrev1 - h0) * derivScale;
        double wv = (wPrev1 - w0) * derivScale;

        double invW = System.Math.Abs(w0) > 1e-14 ? 1.0 / w0 : 1.0;
        p = h0 * invW;
        su = (hu[0] - p * wu[0]) * invW;
        sv = (hv - p * wv) * invW;
    }

    private static void EvaluateSurfaceRationalWithWeight(
        BSplineSurfaceData surface,
        double u,
        double v,
        out Vec3 p,
        out Vec3 su,
        out Vec3 sv,
        out double w0)
    {
        var weights = surface.Weights!;
        int uDeg = surface.UDegree;
        int vDeg = surface.VDegree;
        int spanU = BSplineBasis.FindSpan(surface.UCount, uDeg, surface.UKnots, u);
        int spanV = BSplineBasis.FindSpan(surface.VCount, vDeg, surface.VKnots, v);

        int uStride = uDeg + 1;
        int vStride = vDeg + 1;
        Span<double> nu = 2 * uStride <= 64 ? stackalloc double[2 * uStride] : new double[2 * uStride];
        Span<double> nv = 2 * vStride <= 64 ? stackalloc double[2 * vStride] : new double[2 * vStride];
        BSplineBasis.EvaluateBasisDerivativesInto(spanU, u, uDeg, surface.UKnots, 1, nu);
        BSplineBasis.EvaluateBasisDerivativesInto(spanV, v, vDeg, surface.VKnots, 1, nv);

        Vec3 a = Vec3.Zero, au = Vec3.Zero, av = Vec3.Zero;
        w0 = 0.0;
        double wu = 0.0, wv = 0.0;
        int uStart = spanU - uDeg;
        int vStart = spanV - vDeg;

        for (int i = 0; i <= uDeg; i++)
        {
            double u0 = nu[i];
            double u1 = nu[uStride + i];
            for (int j = 0; j <= vDeg; j++)
            {
                double wij = weights[uStart + i, vStart + j];
                Vec3 hcp = surface.ControlPoints[uStart + i, vStart + j] * wij;
                double v0 = nv[j];
                double v1 = nv[vStride + j];

                double b00 = u0 * v0;
                double b10 = u1 * v0;
                double b01 = u0 * v1;

                a += hcp * b00;
                au += hcp * b10;
                av += hcp * b01;
                w0 += wij * b00;
                wu += wij * b10;
                wv += wij * b01;
            }
        }

        double invW = System.Math.Abs(w0) > 1e-14 ? 1.0 / w0 : 1.0;
        p = a * invW;
        su = (au - p * wu) * invW;
        sv = (av - p * wv) * invW;
    }

    private static void ProjectPointOntoExtrapolatedSurface(
        BSplineSurfaceData canonical,
        Vec3 target,
        double uInit,
        double vInit,
        double vMinBound,
        double vMaxBound,
        out double uOut,
        out double vOut)
    {
        double u = System.Math.Clamp(uInit, 0.0, 1.0);
        double v = System.Math.Clamp(vInit, vMinBound, vMaxBound);

        EvaluateSurfaceExtended(canonical, u, v, out var p, out var su, out var sv, out _);
        Vec3 r = p - target;
        double errSq = r.LengthSquared;

        for (int iter = 0; iter < 15; iter++)
        {
            if (errSq < 1e-26)
                break;

            double g11 = Vec3.Dot(su, su);
            double g12 = Vec3.Dot(su, sv);
            double g22 = Vec3.Dot(sv, sv);
            double rhs1 = -Vec3.Dot(su, r);
            double rhs2 = -Vec3.Dot(sv, r);

            double damp = 1e-12 * System.Math.Max(1.0, g11 + g22);
            double a11 = g11 + damp;
            double a22 = g22 + damp;
            double det = a11 * a22 - g12 * g12;
            if (System.Math.Abs(det) < 1e-24)
                break;

            double du = (a22 * rhs1 - g12 * rhs2) / det;
            double dv = (-g12 * rhs1 + a11 * rhs2) / det;

            if (!double.IsFinite(du) || !double.IsFinite(dv))
                break;

            double step = 1.0;
            bool improved = false;
            for (int ls = 0; ls < 8; ls++)
            {
                double uCand = System.Math.Clamp(u + step * du, 0.0, 1.0);
                double vCand = System.Math.Clamp(v + step * dv, vMinBound, vMaxBound);
                EvaluateSurfaceExtended(canonical, uCand, vCand, out var pCand, out var suCand, out var svCand, out _);
                Vec3 rCand = pCand - target;
                double candErrSq = rCand.LengthSquared;

                if (candErrSq < errSq)
                {
                    u = uCand;
                    v = vCand;
                    p = pCand;
                    su = suCand;
                    sv = svCand;
                    r = rCand;
                    errSq = candErrSq;
                    improved = true;
                    break;
                }

                step *= 0.5;
            }

            if (!improved || (System.Math.Abs(step * du) < 1e-12 && System.Math.Abs(step * dv) < 1e-12))
                break;
        }

        uOut = u;
        vOut = v;
    }

    // -------------------------------------------------------------------------
    // Helper utilities
    // -------------------------------------------------------------------------

    private static double[] SelectTargetVKnots(
        BSplineSurfaceData canonical,
        BSplineCurveData tildeC0,
        BSplineCurveData tildeC1,
        double a0,
        double a1)
    {
        if (canonical.VSpans == 1)
            return BSplineBasis.CreateClampedUniformKnots(canonical.VDegree, 1);

        if (a0 <= 0.0 && a1 <= 0.0)
        {
            double aAvg = 0.5 * (a0 + a1);
            int q = canonical.VDegree;
            int n = canonical.VCount;
            var knots = canonical.VKnots;
            var target = new double[knots.Length];
            double invSpan = 1.0 / (1.0 - aAvg);
            for (int i = 0; i <= q; i++) target[i] = 0.0;
            for (int i = q + 1; i < n; i++) target[i] = System.Math.Clamp((knots[i] - aAvg) * invSpan, 0.0, 1.0);
            for (int i = n; i < knots.Length; i++) target[i] = 1.0;
            return target;
        }

        // For multi-span shrink, pick the side with more remaining spans (smaller a) so no interior structure is lost.
        return a0 <= a1 ? (double[])tildeC0.Knots.Clone() : (double[])tildeC1.Knots.Clone();
    }

    private static (Vec3[] Cps, double[]? Weights) AlignCurveToTargetKnots(
        BSplineCurveData curve,
        double[] targetKnots,
        int degree)
    {
        if (KnotsNearlyEqual(curve.Knots, targetKnots, 1e-12))
        {
            return (
                (Vec3[])curve.ControlPoints.Clone(),
                curve.Weights != null ? (double[])curve.Weights.Clone() : null);
        }

        int nTarget = targetKnots.Length - degree - 1;
        int sampleCount = System.Math.Max(33, nTarget * 6);
        var tParams = new double[sampleCount];
        for (int i = 0; i < sampleCount; i++)
            tParams[i] = (double)i / (sampleCount - 1);

        if (curve.IsRational)
        {
            var hSamples = new Vec3[sampleCount];
            var wSamples = new double[sampleCount];
            for (int i = 0; i < sampleCount; i++)
            {
                EvaluateCurveHomogeneous(
                    curve.ControlPoints, curve.Weights!, curve.Degree, curve.Knots,
                    tParams[i], out hSamples[i], out wSamples[i]);
            }

            var fittedH = BSplineBasis.FitCurvePinnedEnds(tParams, hSamples, degree, targetKnots);
            var fittedW = FitScalarPinnedEnds(tParams, wSamples, degree, targetKnots);

            var cps = new Vec3[nTarget];
            for (int i = 0; i < nTarget; i++)
                cps[i] = System.Math.Abs(fittedW[i]) > 1e-14 ? fittedH[i] / fittedW[i] : fittedH[i];

            cps[0] = curve.ControlPoints[0];
            cps[^1] = curve.ControlPoints[^1];
            fittedW[0] = curve.Weights![0];
            fittedW[^1] = curve.Weights![^1];
            return (cps, fittedW);
        }
        else
        {
            var pSamples = new Vec3[sampleCount];
            for (int i = 0; i < sampleCount; i++)
                BSplineBasis.EvaluateCurve(curve, tParams[i], out pSamples[i], out _, out _, out _);

            var fitted = BSplineBasis.FitCurvePinnedEnds(tParams, pSamples, degree, targetKnots);
            fitted[0] = curve.ControlPoints[0];
            fitted[^1] = curve.ControlPoints[^1];
            return (fitted, null);
        }
    }

    private static double[] FitScalarPinnedEnds(double[] parameters, double[] values, int degree, double[] knots)
    {
        var pts = new Vec3[values.Length];
        for (int i = 0; i < values.Length; i++)
            pts[i] = new Vec3(values[i], 0.0, 0.0);

        var fitted = BSplineBasis.FitCurvePinnedEnds(parameters, pts, degree, knots);
        var res = new double[fitted.Length];
        for (int i = 0; i < fitted.Length; i++)
            res[i] = fitted[i].X;
        return res;
    }

    private static void EvaluateCurveRationalFast(
        Vec3[] cps,
        double[]? weights,
        int degree,
        double[] knots,
        double t,
        out Vec3 p)
    {
        int nCtrl = cps.Length;
        t = System.Math.Clamp(t, knots[degree], knots[nCtrl]);
        int span = BSplineBasis.FindSpan(nCtrl, degree, knots, t);
        int stride = degree + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        BSplineBasis.EvaluateBasisDerivativesInto(span, t, degree, knots, 0, basis);

        int start = span - degree;
        if (weights is null)
        {
            p = Vec3.Zero;
            for (int j = 0; j <= degree; j++)
                p += cps[start + j] * basis[j];
            return;
        }

        Vec3 h = Vec3.Zero;
        double w = 0.0;
        for (int j = 0; j <= degree; j++)
        {
            double wj = weights[start + j] * basis[j];
            h += cps[start + j] * wj;
            w += wj;
        }
        p = System.Math.Abs(w) > 1e-14 ? h / w : h;
    }

    private static void EvaluateCurveHomogeneous(
        Vec3[] cps,
        double[] weights,
        int degree,
        double[] knots,
        double t,
        out Vec3 h,
        out double w)
    {
        int nCtrl = cps.Length;
        t = System.Math.Clamp(t, knots[degree], knots[nCtrl]);
        int span = BSplineBasis.FindSpan(nCtrl, degree, knots, t);
        int stride = degree + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        BSplineBasis.EvaluateBasisDerivativesInto(span, t, degree, knots, 0, basis);

        int start = span - degree;
        h = Vec3.Zero;
        w = 0.0;
        for (int j = 0; j <= degree; j++)
        {
            double bw = basis[j] * weights[start + j];
            h += cps[start + j] * bw;
            w += bw;
        }
    }

    private static BSplineCurveData ExtractVColumnCurve(BSplineSurfaceData canonical, int uIndex)
    {
        int vCount = canonical.VCount;
        var cps = new Vec3[vCount];
        var wts = canonical.IsRational ? new double[vCount] : null;
        for (int j = 0; j < vCount; j++)
        {
            cps[j] = canonical.ControlPoints[uIndex, j];
            if (wts != null && canonical.Weights != null)
                wts[j] = canonical.Weights[uIndex, j];
        }

        return new BSplineCurveData
        {
            Degree = canonical.VDegree,
            Knots = (double[])canonical.VKnots.Clone(),
            ControlPoints = cps,
            Weights = wts
        };
    }

    private static BSplineSurfaceData CloneSurface(BSplineSurfaceData surf)
    {
        int uCount = surf.UCount;
        int vCount = surf.VCount;
        var cps = new Vec3[uCount, vCount];
        var wts = surf.IsRational ? new double[uCount, vCount] : null;
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                cps[i, j] = surf.ControlPoints[i, j];
                if (wts != null && surf.Weights != null)
                    wts[i, j] = surf.Weights[i, j];
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = surf.UDegree,
            VDegree = surf.VDegree,
            UKnots = (double[])surf.UKnots.Clone(),
            VKnots = (double[])surf.VKnots.Clone(),
            ControlPoints = cps,
            Weights = wts
        };
    }

    private static bool KnotsNearlyEqual(double[] a, double[] b, double tol)
    {
        if (a.Length != b.Length)
            return false;
        for (int i = 0; i < a.Length; i++)
        {
            if (System.Math.Abs(a[i] - b[i]) > tol)
                return false;
        }
        return true;
    }

    private static int CountKnotMultiplicity(double[] knots, double val, double tol)
    {
        int count = 0;
        for (int i = 0; i < knots.Length; i++)
        {
            if (System.Math.Abs(knots[i] - val) <= tol)
                count++;
        }
        return count;
    }

    private static int FindFirstKnotIndex(double[] knots, double val, double tol)
    {
        for (int i = 0; i < knots.Length; i++)
        {
            if (System.Math.Abs(knots[i] - val) <= tol)
                return i;
        }
        return 0;
    }

    /// <summary>
    /// Minimal-angle 3D rotation mapping unit vector <c>from</c> to unit vector <c>to</c> via Rodrigues' formula.
    /// </summary>
    private readonly struct MinimalRotation
    {
        public static readonly MinimalRotation Identity = new(Vec3.ZAxis, 1.0, 0.0, isIdentity: true);

        private readonly Vec3 _axis;
        private readonly double _cosTheta;
        private readonly double _sinTheta;
        private readonly bool _isIdentity;

        private MinimalRotation(Vec3 axis, double cosTheta, double sinTheta, bool isIdentity)
        {
            _axis = axis;
            _cosTheta = cosTheta;
            _sinTheta = sinTheta;
            _isIdentity = isIdentity;
        }

        public static MinimalRotation FromTo(Vec3 fromUnit, Vec3 toUnit)
        {
            double dot = System.Math.Clamp(Vec3.Dot(fromUnit, toUnit), -1.0, 1.0);
            if (dot >= 1.0 - 1e-14)
                return Identity;

            Vec3 cross = Vec3.Cross(fromUnit, toUnit);
            double sinTheta = cross.Length;
            if (sinTheta > 1e-12)
                return new MinimalRotation(cross / sinTheta, dot, sinTheta, isIdentity: false);

            // 180-degree opposite vectors: pick an arbitrary orthogonal unit axis.
            Vec3 refAxis = System.Math.Abs(fromUnit.X) < 0.9 ? Vec3.XAxis : Vec3.YAxis;
            Vec3 ortho = Vec3.Cross(fromUnit, refAxis);
            ortho.TryUnitize(out var axis);
            return new MinimalRotation(axis, -1.0, 0.0, isIdentity: false);
        }

        public Vec3 Apply(Vec3 v)
        {
            if (_isIdentity)
                return v;

            return v * _cosTheta
                 + Vec3.Cross(_axis, v) * _sinTheta
                 + _axis * (Vec3.Dot(_axis, v) * (1.0 - _cosTheta));
        }
    }
}
