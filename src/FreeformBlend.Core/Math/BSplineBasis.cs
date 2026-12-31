using System;
using System.Collections.Generic;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Math;

/// <summary>
/// Exact clamped B-Spline / single-span Bezier basis evaluation, surface evaluation, and pinned-end fitting.
/// Follows Piegl & Tiller "The NURBS Book" conventions (full knot vector of length n + p + 1).
/// </summary>
public static class BSplineBasis
{
    /// <summary>
    /// Creates a clamped uniform knot vector on [0, 1] with length (degree + spans) + degree + 1.
    /// When spans == 1, this produces a pure single-span Bezier knot vector [0..0, 1..1].
    /// </summary>
    public static double[] CreateClampedUniformKnots(int degree, int spans)
    {
        if (degree < 1) throw new ArgumentOutOfRangeException(nameof(degree));
        if (spans < 1) throw new ArgumentOutOfRangeException(nameof(spans));

        int nCtrl = degree + spans;
        int knotCount = nCtrl + degree + 1;
        var knots = new double[knotCount];

        for (int i = 0; i <= degree; i++)
            knots[i] = 0.0;

        for (int i = 1; i < spans; i++)
            knots[degree + i] = (double)i / spans;

        for (int i = nCtrl; i < knotCount; i++)
            knots[i] = 1.0;

        return knots;
    }

    /// <summary>
    /// Counts distinct strictly-interior knot spans on a clamped knot vector of the given degree.
    /// </summary>
    public static int CountDistinctSpans(double[] knots, int degree)
    {
        ArgumentNullException.ThrowIfNull(knots);
        int nCtrl = knots.Length - degree - 1;
        if (nCtrl <= degree)
            return 1;

        double tMin = knots[degree];
        double tMax = knots[nCtrl];
        int distinctInterior = 0;
        double last = tMin;
        for (int i = degree + 1; i < nCtrl; i++)
        {
            double k = knots[i];
            if (k > tMin + 1e-9 && k < tMax - 1e-9 && k > last + 1e-9)
            {
                distinctInterior++;
                last = k;
            }
        }
        return distinctInterior + 1;
    }

    /// <summary>
    /// Creates a clamped knot vector on [0, 1] with interior knot multiplicity chosen to preserve exact C2
    /// inter-patch continuity (multiplicity = degree - 2 for degree >= 4) when decomposed into <paramref name="spans"/>
    /// single-span Bezier patches, bounded so the total control point count never exceeds <paramref name="maxControlPoints"/>.
    /// </summary>
    public static double[] CreateClampedC2BezierKnots(int degree, int spans, int maxControlPoints)
    {
        if (degree < 1) throw new ArgumentOutOfRangeException(nameof(degree));
        if (spans < 1) throw new ArgumentOutOfRangeException(nameof(spans));

        if (spans <= 1)
            return CreateClampedUniformKnots(degree, 1);

        var breaks = new double[spans - 1];
        for (int s = 1; s < spans; s++)
            breaks[s - 1] = (double)s / spans;

        return CreateClampedC2BezierKnots(degree, breaks, maxControlPoints);
    }

    /// <summary>
    /// Creates a clamped knot vector on [0, 1] at arbitrary sorted strictly-interior break positions with
    /// interior multiplicity chosen to preserve exact C2 inter-patch continuity (multiplicity = degree - 2 for degree >= 4),
    /// bounded so the total control point count never exceeds <paramref name="maxControlPoints"/>.
    /// </summary>
    public static double[] CreateClampedC2BezierKnots(
        int degree,
        IReadOnlyList<double> interiorBreaks,
        int maxControlPoints)
    {
        if (degree < 1) throw new ArgumentOutOfRangeException(nameof(degree));
        ArgumentNullException.ThrowIfNull(interiorBreaks);

        var clean = new List<double>(interiorBreaks.Count);
        for (int i = 0; i < interiorBreaks.Count; i++)
        {
            double b = interiorBreaks[i];
            if (b > 1e-6 && b < 1.0 - 1e-6)
                clean.Add(b);
        }

        if (clean.Count == 0)
            return CreateClampedUniformKnots(degree, 1);

        clean.Sort();
        var unique = new List<double>(clean.Count) { clean[0] };
        for (int i = 1; i < clean.Count; i++)
        {
            if (clean[i] - unique[^1] > 1e-5)
                unique.Add(clean[i]);
        }

        int spans = unique.Count + 1;
        int targetMult = degree <= 3 ? 1 : degree - 2;
        int maxAllowedMult = System.Math.Max(1, (maxControlPoints - degree - 1) / (spans - 1));
        int mult = System.Math.Clamp(targetMult, 1, maxAllowedMult);

        int nCtrl = degree + 1 + (spans - 1) * mult;
        var knots = new double[nCtrl + degree + 1];
        for (int i = 0; i <= degree; i++)
            knots[i] = 0.0;

        int write = degree + 1;
        for (int s = 0; s < unique.Count; s++)
        {
            double val = unique[s];
            for (int m = 0; m < mult; m++)
                knots[write++] = val;
        }

        for (int i = write; i < knots.Length; i++)
            knots[i] = 1.0;

        return knots;
    }

    /// <summary>
    /// Finds the knot span index i such that knots[i] <= u < knots[i+1] (clamped at the upper boundary).
    /// </summary>
    public static int FindSpan(int nCtrl, int degree, double[] knots, double u)
    {
        int n = nCtrl - 1;
        double uMin = knots[degree];
        double uMax = knots[n + 1];
        u = System.Math.Clamp(u, uMin, uMax);

        if (u >= uMax - 1e-15)
            return n;

        int low = degree;
        int high = n + 1;
        int mid = (low + high) / 2;
        while (u < knots[mid] || u >= knots[mid + 1])
        {
            if (u < knots[mid])
                high = mid;
            else
                low = mid;
            mid = (low + high) / 2;
        }
        return mid;
    }

    /// <summary>
    /// Evaluates non-vanishing basis functions and their derivatives up to order maxDeriv (Algorithm A2.3).
    /// Returns array ders[k, j] = d^k N_{span - degree + j}(u) / du^k for k=0..maxDeriv, j=0..degree.
    /// </summary>
    public static double[,] EvaluateBasisDerivatives(int span, double u, int degree, double[] knots, int maxDeriv)
    {
        int stride = degree + 1;
        int total = (maxDeriv + 1) * stride;
        Span<double> flat = total <= 128 ? stackalloc double[total] : new double[total];
        EvaluateBasisDerivativesInto(span, u, degree, knots, maxDeriv, flat);

        var ders = new double[maxDeriv + 1, stride];
        for (int k = 0; k <= maxDeriv; k++)
        {
            int rowOff = k * stride;
            for (int j = 0; j <= degree; j++)
                ders[k, j] = flat[rowOff + j];
        }

        return ders;
    }

    /// <summary>
    /// Zero-allocation basis evaluation writing into a flat buffer of size `(maxDeriv + 1) * (degree + 1)`,
    /// indexed as `dersFlat[k * (degree + 1) + j]`.
    /// </summary>
    public static void EvaluateBasisDerivativesInto(
        int span,
        double u,
        int degree,
        double[] knots,
        int maxDeriv,
        Span<double> dersFlat)
    {
        int stride = degree + 1;
        dersFlat.Slice(0, (maxDeriv + 1) * stride).Clear();

        int kMax = System.Math.Min(maxDeriv, degree);
        int sqSize = stride * stride;
        Span<double> ndu = sqSize <= 256 ? stackalloc double[sqSize] : new double[sqSize];
        Span<double> left = stride <= 32 ? stackalloc double[stride] : new double[stride];
        Span<double> right = stride <= 32 ? stackalloc double[stride] : new double[stride];

        ndu[0] = 1.0;
        for (int j = 1; j <= degree; j++)
        {
            left[j] = u - knots[span + 1 - j];
            right[j] = knots[span + j] - u;
            double saved = 0.0;
            for (int r = 0; r < j; r++)
            {
                double denom = right[r + 1] + left[j - r];
                ndu[j * stride + r] = denom;
                double temp = ndu[r * stride + (j - 1)] / denom;
                ndu[r * stride + j] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            ndu[j * stride + j] = saved;
        }

        for (int j = 0; j <= degree; j++)
            dersFlat[j] = ndu[j * stride + degree];

        if (kMax == 0)
            return;

        int aSize = 2 * stride;
        Span<double> a = aSize <= 64 ? stackalloc double[aSize] : new double[aSize];
        for (int r = 0; r <= degree; r++)
        {
            int s1 = 0;
            int s2 = 1;
            a[0] = 1.0;

            for (int k = 1; k <= kMax; k++)
            {
                double d = 0.0;
                int rk = r - k;
                int pk = degree - k;
                int s1Off = s1 * stride;
                int s2Off = s2 * stride;

                if (r >= k)
                {
                    a[s2Off] = a[s1Off] / ndu[(pk + 1) * stride + rk];
                    d = a[s2Off] * ndu[rk * stride + pk];
                }

                int j1 = rk >= -1 ? 1 : -rk;
                int j2 = (r - 1 <= pk) ? k - 1 : degree - r;

                for (int j = j1; j <= j2; j++)
                {
                    a[s2Off + j] = (a[s1Off + j] - a[s1Off + j - 1]) / ndu[(pk + 1) * stride + (rk + j)];
                    d += a[s2Off + j] * ndu[(rk + j) * stride + pk];
                }

                if (r <= pk)
                {
                    a[s2Off + k] = -a[s1Off + k - 1] / ndu[(pk + 1) * stride + r];
                    d += a[s2Off + k] * ndu[r * stride + pk];
                }

                dersFlat[k * stride + r] = d;
                (s1, s2) = (s2, s1);
            }
        }

        double factor = degree;
        for (int k = 1; k <= kMax; k++)
        {
            int rowOff = k * stride;
            for (int j = 0; j <= degree; j++)
                dersFlat[rowOff + j] *= factor;
            factor *= (degree - k);
        }
    }

    /// <summary>
    /// Evaluates a B-Spline surface point and partial derivatives up to 2nd order at (u, v).
    /// </summary>
    public static void EvaluateSurface(
        BSplineSurfaceData surface,
        double u,
        double v,
        out Vec3 p,
        out Vec3 su,
        out Vec3 sv,
        out Vec3 suu,
        out Vec3 suv,
        out Vec3 svv)
    {
        int uDeg = surface.UDegree;
        int vDeg = surface.VDegree;
        u = System.Math.Clamp(u, surface.UKnots[uDeg], surface.UKnots[surface.UCount]);
        v = System.Math.Clamp(v, surface.VKnots[vDeg], surface.VKnots[surface.VCount]);

        int spanU = FindSpan(surface.UCount, uDeg, surface.UKnots, u);
        int spanV = FindSpan(surface.VCount, vDeg, surface.VKnots, v);

        int uStride = uDeg + 1;
        int vStride = vDeg + 1;
        Span<double> nu = 3 * uStride <= 64 ? stackalloc double[3 * uStride] : new double[3 * uStride];
        Span<double> nv = 3 * vStride <= 64 ? stackalloc double[3 * vStride] : new double[3 * vStride];
        EvaluateBasisDerivativesInto(spanU, u, uDeg, surface.UKnots, 2, nu);
        EvaluateBasisDerivativesInto(spanV, v, vDeg, surface.VKnots, 2, nv);

        p = Vec3.Zero;
        su = Vec3.Zero;
        sv = Vec3.Zero;
        suu = Vec3.Zero;
        suv = Vec3.Zero;
        svv = Vec3.Zero;

        int uStart = spanU - uDeg;
        int vStart = spanV - vDeg;

        for (int i = 0; i <= uDeg; i++)
        {
            double u0 = nu[i];
            double u1 = nu[uStride + i];
            double u2 = nu[2 * uStride + i];

            for (int j = 0; j <= vDeg; j++)
            {
                Vec3 cp = surface.ControlPoints[uStart + i, vStart + j];
                double v0 = nv[j];
                double v1 = nv[vStride + j];
                double v2 = nv[2 * vStride + j];

                p += cp * (u0 * v0);
                su += cp * (u1 * v0);
                sv += cp * (u0 * v1);
                suu += cp * (u2 * v0);
                suv += cp * (u1 * v1);
                svv += cp * (u0 * v2);
            }
        }
    }

    /// <summary>
    /// Evaluates the 3rd partial derivative S_vvv(u, v) along the cross-blend direction V (used for G3 analysis).
    /// </summary>
    public static Vec3 EvaluateSurfaceVvv(BSplineSurfaceData surface, double u, double v)
    {
        if (surface.VDegree < 3)
            return Vec3.Zero;

        int uDeg = surface.UDegree;
        int vDeg = surface.VDegree;
        u = System.Math.Clamp(u, surface.UKnots[uDeg], surface.UKnots[surface.UCount]);
        v = System.Math.Clamp(v, surface.VKnots[vDeg], surface.VKnots[surface.VCount]);

        int spanU = FindSpan(surface.UCount, uDeg, surface.UKnots, u);
        int spanV = FindSpan(surface.VCount, vDeg, surface.VKnots, v);

        int uStride = uDeg + 1;
        int vStride = vDeg + 1;
        Span<double> nu = uStride <= 32 ? stackalloc double[uStride] : new double[uStride];
        Span<double> nv = 4 * vStride <= 64 ? stackalloc double[4 * vStride] : new double[4 * vStride];
        EvaluateBasisDerivativesInto(spanU, u, uDeg, surface.UKnots, 0, nu);
        EvaluateBasisDerivativesInto(spanV, v, vDeg, surface.VKnots, 3, nv);

        Vec3 svvv = Vec3.Zero;
        int uStart = spanU - uDeg;
        int vStart = spanV - vDeg;
        int v3Off = 3 * vStride;

        for (int i = 0; i <= uDeg; i++)
        {
            double u0 = nu[i];
            for (int j = 0; j <= vDeg; j++)
            {
                svvv += surface.ControlPoints[uStart + i, vStart + j] * (u0 * nv[v3Off + j]);
            }
        }

        return svvv;
    }

    /// <summary>
    /// Evaluates a clamped B-Spline / Bezier curve point and derivatives up to 3rd order at parameter t.
    /// Higher derivatives beyond curve.Degree output Vec3.Zero.
    /// </summary>
    public static void EvaluateCurve(
        BSplineCurveData curve,
        double t,
        out Vec3 p,
        out Vec3 d1,
        out Vec3 d2,
        out Vec3 d3)
    {
        ArgumentNullException.ThrowIfNull(curve);

        int deg = curve.Degree;
        int nCtrl = curve.Count;
        double[] knots = curve.Knots;
        if (deg < 1 || nCtrl <= deg || knots.Length < nCtrl + deg + 1)
            throw new ArgumentException("Invalid B-Spline curve definition.", nameof(curve));

        t = System.Math.Clamp(t, knots[deg], knots[nCtrl]);
        int span = FindSpan(nCtrl, deg, knots, t);

        int stride = deg + 1;
        int total = 4 * stride;
        Span<double> ders = total <= 128 ? stackalloc double[total] : new double[total];
        EvaluateBasisDerivativesInto(span, t, deg, knots, 3, ders);

        p = Vec3.Zero;
        d1 = Vec3.Zero;
        d2 = Vec3.Zero;
        d3 = Vec3.Zero;

        int start = span - deg;
        int off1 = stride;
        int off2 = 2 * stride;
        int off3 = 3 * stride;

        for (int j = 0; j <= deg; j++)
        {
            Vec3 cp = curve.ControlPoints[start + j];
            p += cp * ders[j];
            d1 += cp * ders[off1 + j];
            d2 += cp * ders[off2 + j];
            d3 += cp * ders[off3 + j];
        }
    }

    /// <summary>
    /// Evaluates a rational or non-rational clamped B-Spline / NURBS curve point and derivatives
    /// up to 3rd order at parameter t using the exact rational quotient rule.
    /// Fast-paths to <see cref="EvaluateCurve"/> when <paramref name="curve"/> is non-rational.
    /// </summary>
    public static void EvaluateCurveRational(
        BSplineCurveData curve,
        double t,
        out Vec3 p,
        out Vec3 d1,
        out Vec3 d2,
        out Vec3 d3)
    {
        ArgumentNullException.ThrowIfNull(curve);

        if (!curve.IsRational)
        {
            EvaluateCurve(curve, t, out p, out d1, out d2, out d3);
            return;
        }

        int deg = curve.Degree;
        int nCtrl = curve.Count;
        double[] knots = curve.Knots;
        double[] weights = curve.Weights!;
        if (deg < 1 || nCtrl <= deg || knots.Length < nCtrl + deg + 1 || weights.Length != nCtrl)
            throw new ArgumentException("Invalid rational B-Spline curve definition.", nameof(curve));

        t = System.Math.Clamp(t, knots[deg], knots[nCtrl]);
        int span = FindSpan(nCtrl, deg, knots, t);

        int stride = deg + 1;
        int total = 4 * stride;
        Span<double> ders = total <= 128 ? stackalloc double[total] : new double[total];
        EvaluateBasisDerivativesInto(span, t, deg, knots, 3, ders);

        Vec3 a0 = Vec3.Zero, a1 = Vec3.Zero, a2 = Vec3.Zero, a3 = Vec3.Zero;
        double w0 = 0.0, w1 = 0.0, w2 = 0.0, w3 = 0.0;

        int start = span - deg;
        int off1 = stride;
        int off2 = 2 * stride;
        int off3 = 3 * stride;

        for (int j = 0; j <= deg; j++)
        {
            double wj = weights[start + j];
            Vec3 hcp = curve.ControlPoints[start + j] * wj;
            double b0 = ders[j];
            double b1 = ders[off1 + j];
            double b2 = ders[off2 + j];
            double b3 = ders[off3 + j];

            a0 += hcp * b0;
            a1 += hcp * b1;
            a2 += hcp * b2;
            a3 += hcp * b3;

            w0 += wj * b0;
            w1 += wj * b1;
            w2 += wj * b2;
            w3 += wj * b3;
        }

        double invW = System.Math.Abs(w0) > 1e-14 ? 1.0 / w0 : 1.0;
        p = a0 * invW;
        d1 = (a1 - p * w1) * invW;
        d2 = (a2 - d1 * (2.0 * w1) - p * w2) * invW;
        d3 = (a3 - d2 * (3.0 * w1) - d1 * (3.0 * w2) - p * w3) * invW;
    }

    /// <summary>
    /// Evaluates a rational or non-rational clamped B-Spline / NURBS curve point and derivatives
    /// up to 2nd order at parameter t. Fast-paths to <see cref="EvaluateCurve"/> when non-rational.
    /// </summary>
    public static void EvaluateCurveRational(
        BSplineCurveData curve,
        double t,
        out Vec3 p,
        out Vec3 d1,
        out Vec3 d2)
    {
        EvaluateCurveRational(curve, t, out p, out d1, out d2, out _);
    }

    /// <summary>
    /// Exact lossless degree elevation of a single-span Bezier curve (rational or non-rational)
    /// from its current degree up to <paramref name="targetDegree"/>.
    /// </summary>
    public static BSplineCurveData ElevateSingleSpanCurveDegree(BSplineCurveData curve, int targetDegree)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!curve.IsSingleSpan)
            throw new ArgumentException("Curve must be single-span for single-span Bezier degree elevation.", nameof(curve));
        if (targetDegree < curve.Degree)
            throw new ArgumentOutOfRangeException(nameof(targetDegree), "Target degree must be >= current degree.");

        if (targetDegree == curve.Degree)
            return curve;

        ElevateCurveDegree(
            curve.ControlPoints, curve.Weights, curve.Degree, curve.Knots, targetDegree,
            out var elevPts, out var elevWts, out var elevKnots);

        return new BSplineCurveData
        {
            Degree = targetDegree,
            Knots = elevKnots,
            ControlPoints = elevPts,
            Weights = elevWts
        };
    }

    /// <summary>
    /// Exact lossless Boehm knot insertion on a 1D clamped B-Spline / NURBS curve (rational or non-rational).
    /// </summary>
    public static BSplineCurveData InsertKnotCurve(BSplineCurveData curve, double tBar)
    {
        ArgumentNullException.ThrowIfNull(curve);

        int p = curve.Degree;
        int n = curve.Count;
        var knots = curve.Knots;
        bool isRational = curve.IsRational;
        var weights = curve.Weights;

        int k = FindSpan(n, p, knots, tBar);
        var newKnots = new double[knots.Length + 1];
        for (int i = 0; i <= k; i++) newKnots[i] = knots[i];
        newKnots[k + 1] = tBar;
        for (int i = k + 1; i < knots.Length; i++) newKnots[i + 1] = knots[i];

        var newCps = new Vec3[n + 1];
        var newWeights = isRational ? new double[n + 1] : null;

        for (int i = 0; i <= k - p; i++)
        {
            newCps[i] = curve.ControlPoints[i];
            if (newWeights != null && weights != null) newWeights[i] = weights[i];
        }

        for (int i = k - p + 1; i <= k; i++)
        {
            double denom = knots[i + p] - knots[i];
            double alpha = denom > 1e-14 ? (tBar - knots[i]) / denom : 0.0;
            if (newWeights != null && weights != null)
            {
                double w0 = weights[i - 1];
                double w1 = weights[i];
                double wNew = (1.0 - alpha) * w0 + alpha * w1;
                Vec3 hNew = curve.ControlPoints[i - 1] * ((1.0 - alpha) * w0) + curve.ControlPoints[i] * (alpha * w1);
                newWeights[i] = wNew;
                newCps[i] = wNew > 1e-14 ? hNew / wNew : curve.ControlPoints[i - 1] * (1.0 - alpha) + curve.ControlPoints[i] * alpha;
            }
            else
            {
                newCps[i] = curve.ControlPoints[i - 1] * (1.0 - alpha) + curve.ControlPoints[i] * alpha;
            }
        }

        for (int i = k + 1; i <= n; i++)
        {
            newCps[i] = curve.ControlPoints[i - 1];
            if (newWeights != null && weights != null) newWeights[i] = weights[i - 1];
        }

        return new BSplineCurveData
        {
            Degree = p,
            Knots = newKnots,
            ControlPoints = newCps,
            Weights = newWeights
        };
    }

    /// <summary>
    /// Refits a normalized [0, 1] B-Spline / NURBS curve to an explicit (degree, spans) structure.
    /// Uses lossless elevation when spans match and degree increases; otherwise applies pinned-end least-squares fitting.
    /// </summary>
    public static BSplineCurveData RebuildCurveExplicit(BSplineCurveData curve, int targetDegree, int targetSpans)
    {
        ArgumentNullException.ThrowIfNull(curve);

        targetDegree = System.Math.Clamp(targetDegree, 1, 11);
        targetSpans = System.Math.Max(1, targetSpans);

        if (curve.Degree == targetDegree && curve.Spans == targetSpans)
            return curve;

        // Lossless fast path only for single-span Bezier curves (multi-span elevation increases interior knot multiplicity and spans).
        if (curve.Spans == 1 && targetSpans == 1 && targetDegree > curve.Degree)
        {
            ElevateCurveDegree(
                curve.ControlPoints, curve.Weights, curve.Degree, curve.Knots, targetDegree,
                out var elevPts, out var elevWts, out var elevKnots);

            return new BSplineCurveData
            {
                Degree = targetDegree,
                Knots = elevKnots,
                ControlPoints = elevPts,
                Weights = elevWts
            };
        }

        int newCtrlCount = targetDegree + targetSpans;
        var newKnots = CreateClampedUniformKnots(targetDegree, targetSpans);
        int sampleCount = System.Math.Max(33, newCtrlCount * 6);
        var tParams = new double[sampleCount];
        var pts = new Vec3[sampleCount];
        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];

        for (int i = 0; i < sampleCount; i++)
        {
            double frac = (double)i / (sampleCount - 1);
            tParams[i] = frac;
            EvaluateCurveRational(curve, tMin + frac * (tMax - tMin), out pts[i], out _, out _, out _);
        }

        var fitted = FitCurvePinnedEnds(tParams, pts, targetDegree, targetSpans);
        return new BSplineCurveData
        {
            Degree = targetDegree,
            Knots = newKnots,
            ControlPoints = fitted,
            Weights = null
        };
    }

    /// <summary>
    /// Fits a clamped B-Spline curve of explicit (degree, spans) to sampled 3D points,
    /// pinning the first and last control points exactly to targetPoints[0] and targetPoints[^1].
    /// </summary>
    public static Vec3[] FitCurvePinnedEnds(
        double[] parameters,
        Vec3[] targetPoints,
        int degree,
        int spans,
        double fairingWeight = 0.0,
        double autoD3Weight = 0.0)
    {
        var knots = CreateClampedUniformKnots(degree, spans);
        return FitCurvePinnedEnds(parameters, targetPoints, degree, knots, fairingWeight, autoD3Weight);
    }

    /// <summary>
    /// Fits a closed clamped B-Spline curve with exact seam continuity (C0 + C1 + C2 when degree >= 2 and
    /// control count >= 6; otherwise C0) on any clamped knot vector (uniform or non-uniform) so C(0)==C(1),
    /// C'(0)==C'(1), and C''(0)==C''(1) to machine precision.
    /// </summary>
    public static Vec3[] FitClosedC2Curve(
        double[] parameters,
        Vec3[] targetPoints,
        int degree,
        double[] knots)
    {
        ArgumentNullException.ThrowIfNull(knots);
        if (parameters.Length != targetPoints.Length || parameters.Length < 4)
            throw new ArgumentException("Parameters and targetPoints must have identical length >= 4.");
        if (degree < 1)
            throw new ArgumentOutOfRangeException(nameof(degree));

        int nCtrl = knots.Length - degree - 1;
        if (nCtrl <= degree)
            throw new ArgumentException("Invalid knot vector length for the specified degree.", nameof(knots));

        // Exact C0/C1/C2 linear elimination of trailing CVs in terms of leading CVs for arbitrary clamped knots:
        //   Q_{m-1} = Q_0
        //   Q_{m-2} = (1 + r1)*Q_0 - r1*Q_1,               where r1 = s11 / e11
        //   Q_{m-3} = (1 - c1 - c2)*Q_0 + c1*Q_1 + c2*Q_2, where c1 = (s21 + r1*e21)/e22, c2 = s22/e22
        int seamOrder = (degree >= 2 && nCtrl >= 6) ? 2 : (nCtrl >= 4 ? 1 : 0);
        int eliminated = seamOrder + 1; // 3 for C2, 2 for C1, 1 for C0
        int freeCount = nCtrl - eliminated;

        double r1 = 1.0;
        double c1 = -4.0;
        double c2 = 1.0;
        if (seamOrder >= 1)
        {
            EvaluateStartDerivativeCoefficients(nCtrl, degree, knots, out double s11, out double s21, out double s22);
            EvaluateEndDerivativeCoefficients(nCtrl, degree, knots, out double e11, out double e21, out double e22);
            if (System.Math.Abs(e11) > 1e-12)
                r1 = s11 / e11;
            if (seamOrder == 2 && System.Math.Abs(e22) > 1e-12)
            {
                c1 = (s21 + r1 * e21) / e22;
                c2 = s22 / e22;
            }
        }
        double c0 = 1.0 - c1 - c2;

        var ata = new double[freeCount, freeCount];
        var atb = new double[freeCount, 3];
        int stride = degree + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        Span<double> rowW = freeCount <= 64 ? stackalloc double[freeCount] : new double[freeCount];

        for (int s = 0; s < parameters.Length; s++)
        {
            double t = System.Math.Clamp(parameters[s], knots[degree], knots[nCtrl]);
            int span = FindSpan(nCtrl, degree, knots, t);
            EvaluateBasisDerivativesInto(span, t, degree, knots, 0, basis);
            int iStart = span - degree;

            rowW.Clear();
            for (int k = 0; k <= degree; k++)
            {
                int idx = iStart + k;
                double w = basis[k];
                if (w == 0.0) continue;

                if (idx < freeCount)
                {
                    rowW[idx] += w;
                }
                else if (idx == nCtrl - 1)
                {
                    // Q_{m-1} = Q_0
                    rowW[0] += w;
                }
                else if (idx == nCtrl - 2 && seamOrder >= 1)
                {
                    // Q_{m-2} = (1 + r1)*Q_0 - r1*Q_1
                    rowW[0] += (1.0 + r1) * w;
                    rowW[1] -= r1 * w;
                }
                else if (idx == nCtrl - 3 && seamOrder >= 2)
                {
                    // Q_{m-3} = c0*Q_0 + c1*Q_1 + c2*Q_2
                    rowW[0] += c0 * w;
                    rowW[1] += c1 * w;
                    rowW[2] += c2 * w;
                }
            }

            Vec3 pt = targetPoints[s];
            for (int r = 0; r < freeCount; r++)
            {
                double wr = rowW[r];
                if (wr == 0.0) continue;
                atb[r, 0] += wr * pt.X;
                atb[r, 1] += wr * pt.Y;
                atb[r, 2] += wr * pt.Z;
                for (int c = r; c < freeCount; c++)
                {
                    double wc = rowW[c];
                    if (wc != 0.0)
                        ata[r, c] += wr * wc;
                }
            }
        }

        double trace = 0.0;
        for (int r = 0; r < freeCount; r++)
        {
            trace += ata[r, r];
            for (int c = r + 1; c < freeCount; c++)
                ata[c, r] = ata[r, c];
        }
        double reg = System.Math.Max(1e-12, 1e-11 * (trace / System.Math.Max(freeCount, 1)));
        for (int r = 0; r < freeCount; r++)
            ata[r, r] += reg;

        double[,] solved = DenseLinearSolver.SolveMultiRhs(ata, atb);
        var ctrl = new Vec3[nCtrl];
        for (int i = 0; i < freeCount; i++)
            ctrl[i] = new Vec3(solved[i, 0], solved[i, 1], solved[i, 2]);

        ctrl[nCtrl - 1] = ctrl[0];
        if (seamOrder >= 1)
            ctrl[nCtrl - 2] = ctrl[0] * (1.0 + r1) - ctrl[1] * r1;
        if (seamOrder >= 2)
            ctrl[nCtrl - 3] = ctrl[0] * c0 + ctrl[1] * c1 + ctrl[2] * c2;

        return ctrl;
    }

    /// <summary>
    /// Fits a clamped B-Spline curve with an arbitrary clamped knot vector to sampled 3D points,
    /// pinning the first and last control points exactly to targetPoints[0] and targetPoints[^1].
    /// </summary>
    public static Vec3[] FitCurvePinnedEnds(
        double[] parameters,
        Vec3[] targetPoints,
        int degree,
        double[] knots,
        double fairingWeight = 0.0,
        double autoD3Weight = 0.0)
    {
        return FitCurvePinnedEndsWeighted(
            parameters, targetPoints, sampleWeights: null, degree, knots, fairingWeight, autoD3Weight);
    }

    /// <summary>
    /// Fits a clamped B-Spline curve with per-sample non-negative weights (supporting IRLS minimax fitting),
    /// pinning the first and last control points exactly to targetPoints[0] and targetPoints[^1].
    /// </summary>
    public static Vec3[] FitCurvePinnedEndsWeighted(
        double[] parameters,
        Vec3[] targetPoints,
        double[]? sampleWeights,
        int degree,
        double[] knots,
        double fairingWeight = 0.0,
        double autoD3Weight = 0.0)
    {
        ArgumentNullException.ThrowIfNull(knots);
        if (parameters.Length != targetPoints.Length || parameters.Length < 2)
            throw new ArgumentException("Parameters and targetPoints must have identical length >= 2.");
        if (sampleWeights is not null && sampleWeights.Length != parameters.Length)
            throw new ArgumentException("sampleWeights must match parameters length.", nameof(sampleWeights));
        if (degree < 1)
            throw new ArgumentOutOfRangeException(nameof(degree));

        int nCtrl = knots.Length - degree - 1;
        if (nCtrl <= degree)
            throw new ArgumentException("Invalid knot vector length for the specified degree.", nameof(knots));

        var ctrl = new Vec3[nCtrl];
        ctrl[0] = targetPoints[0];
        ctrl[nCtrl - 1] = targetPoints[^1];

        if (nCtrl == 2)
            return ctrl;

        int freeCount = nCtrl - 2;
        var ata = new double[freeCount, freeCount];
        var atb = new double[freeCount, 3];

        int stride = degree + 1;
        Span<double> n = stride <= 32 ? stackalloc double[stride] : new double[stride];
        Span<int> termIdx = stackalloc int[3];
        Span<double> termCoeff = stackalloc double[3];

        // Accumulate weighted least-squares normal equations for interior control points [1 .. nCtrl-2].
        for (int s = 0; s < parameters.Length; s++)
        {
            double sw = sampleWeights is null ? 1.0 : System.Math.Max(sampleWeights[s], 0.0);
            if (sw <= 0.0)
                continue;

            double t = System.Math.Clamp(parameters[s], knots[degree], knots[nCtrl]);
            int span = FindSpan(nCtrl, degree, knots, t);
            EvaluateBasisDerivativesInto(span, t, degree, knots, 0, n);
            int iStart = span - degree;

            // Compute residual RHS after subtracting pinned endpoints.
            Vec3 rhs = targetPoints[s];
            for (int k = 0; k <= degree; k++)
            {
                int idx = iStart + k;
                if (idx == 0)
                    rhs -= ctrl[0] * n[k];
                else if (idx == nCtrl - 1)
                    rhs -= ctrl[nCtrl - 1] * n[k];
            }

            for (int a = 0; a <= degree; a++)
            {
                int idxA = iStart + a;
                if (idxA <= 0 || idxA >= nCtrl - 1) continue;
                int row = idxA - 1;
                double wna = sw * n[a];

                atb[row, 0] += wna * rhs.X;
                atb[row, 1] += wna * rhs.Y;
                atb[row, 2] += wna * rhs.Z;

                for (int b = 0; b <= degree; b++)
                {
                    int idxB = iStart + b;
                    if (idxB <= 0 || idxB >= nCtrl - 1) continue;
                    ata[row, idxB - 1] += wna * n[b];
                }
            }
        }

        // Optional second-difference fairness regularization on control polygon.
        if (fairingWeight > 0.0)
        {
            double w = fairingWeight * parameters.Length;
            termCoeff[0] = 1.0;
            termCoeff[1] = -2.0;
            termCoeff[2] = 1.0;

            for (int i = 1; i <= nCtrl - 2; i++)
            {
                // Second difference: P_{i-1} - 2 P_i + P_{i+1} = 0
                termIdx[0] = i - 1;
                termIdx[1] = i;
                termIdx[2] = i + 1;

                Vec3 fixedContribution = Vec3.Zero;
                for (int t = 0; t < 3; t++)
                {
                    int idx = termIdx[t];
                    if (idx == 0) fixedContribution += ctrl[0] * termCoeff[t];
                    else if (idx == nCtrl - 1) fixedContribution += ctrl[nCtrl - 1] * termCoeff[t];
                }

                Vec3 rhs = -fixedContribution;
                for (int ta = 0; ta < 3; ta++)
                {
                    int idxA = termIdx[ta];
                    if (idxA <= 0 || idxA >= nCtrl - 1) continue;
                    int row = idxA - 1;
                    double ca = termCoeff[ta];
                    atb[row, 0] += w * ca * rhs.X;
                    atb[row, 1] += w * ca * rhs.Y;
                    atb[row, 2] += w * ca * rhs.Z;

                    for (int tb = 0; tb < 3; tb++)
                    {
                        int idxB = termIdx[tb];
                        if (idxB <= 0 || idxB >= nCtrl - 1) continue;
                        ata[row, idxB - 1] += w * ca * termCoeff[tb];
                    }
                }
            }
        }

        // Optional 3rd-difference (D3 = [1, -3, 3, -1]) anti-Runge regularization on interior CVs:
        // zero bias on lines, parabolas, and cubics while suppressing high-degree (Deg >= 6) CV oscillations.
        if (autoD3Weight > 0.0 && nCtrl >= 4)
        {
            double w3 = autoD3Weight * parameters.Length;
            Span<int> idx3 = stackalloc int[4];
            Span<double> c3 = stackalloc double[4] { 1.0, -3.0, 3.0, -1.0 };

            for (int i = 0; i <= nCtrl - 4; i++)
            {
                idx3[0] = i;
                idx3[1] = i + 1;
                idx3[2] = i + 2;
                idx3[3] = i + 3;

                Vec3 fixedContribution = Vec3.Zero;
                for (int t = 0; t < 4; t++)
                {
                    if (idx3[t] == 0) fixedContribution += ctrl[0] * c3[t];
                    else if (idx3[t] == nCtrl - 1) fixedContribution += ctrl[nCtrl - 1] * c3[t];
                }

                Vec3 rhs = -fixedContribution;
                for (int ta = 0; ta < 4; ta++)
                {
                    int idxA = idx3[ta];
                    if (idxA <= 0 || idxA >= nCtrl - 1) continue;
                    int row = idxA - 1;
                    double ca = c3[ta];
                    atb[row, 0] += w3 * ca * rhs.X;
                    atb[row, 1] += w3 * ca * rhs.Y;
                    atb[row, 2] += w3 * ca * rhs.Z;

                    for (int tb = 0; tb < 4; tb++)
                    {
                        int idxB = idx3[tb];
                        if (idxB <= 0 || idxB >= nCtrl - 1) continue;
                        ata[row, idxB - 1] += w3 * ca * c3[tb];
                    }
                }
            }
        }

        // Tiny diagonal Tikhonov stabilization for degenerate cases (e.g. too few samples vs high degree).
        for (int i = 0; i < freeCount; i++)
            ata[i, i] += 1e-12;

        var solved = DenseLinearSolver.SolveMultiRhs(ata, atb);
        for (int i = 0; i < freeCount; i++)
        {
            ctrl[i + 1] = new Vec3(solved[i, 0], solved[i, 1], solved[i, 2]);
        }

        return ctrl;
    }

    /// <summary>
    /// Fits a clamped B-Spline curve pinning endpoints exactly AND constraining the first/last interior
    /// control points (Q_1 and Q_{m-2}) to lie strictly within the optional surface tangent planes at u = 0 / 1
    /// so C'(0) . startSurfaceNormal == 0 and C'(1) . endSurfaceNormal == 0 to machine precision.
    /// </summary>
    public static Vec3[] FitCurvePinnedEndsWithTangentPlanes(
        double[] parameters,
        Vec3[] targetPoints,
        int degree,
        double[] knots,
        Vec3? startSurfaceNormal,
        Vec3? endSurfaceNormal,
        double autoD3Weight = 0.0)
    {
        return FitCurvePinnedEndsWithTangentPlanesWeighted(
            parameters, targetPoints, sampleWeights: null, degree, knots,
            startSurfaceNormal, endSurfaceNormal, autoD3Weight);
    }

    /// <summary>
    /// Weighted variant of <see cref="FitCurvePinnedEndsWithTangentPlanes"/> supporting IRLS minimax fitting.
    /// </summary>
    public static Vec3[] FitCurvePinnedEndsWithTangentPlanesWeighted(
        double[] parameters,
        Vec3[] targetPoints,
        double[]? sampleWeights,
        int degree,
        double[] knots,
        Vec3? startSurfaceNormal,
        Vec3? endSurfaceNormal,
        double autoD3Weight = 0.0)
    {
        int nCtrl = knots.Length - degree - 1;
        if (nCtrl < 4 || (!startSurfaceNormal.HasValue && !endSurfaceNormal.HasValue))
            return FitCurvePinnedEndsWeighted(parameters, targetPoints, sampleWeights, degree, knots, fairingWeight: 0.0, autoD3Weight: autoD3Weight);

        Vec3 nStart = Vec3.ZAxis;
        Vec3 nEnd = Vec3.ZAxis;
        bool lockStart = startSurfaceNormal.HasValue && startSurfaceNormal.Value.TryUnitize(out nStart);
        bool lockEnd = endSurfaceNormal.HasValue && endSurfaceNormal.Value.TryUnitize(out nEnd);
        if (!lockStart && !lockEnd)
            return FitCurvePinnedEndsWeighted(parameters, targetPoints, sampleWeights, degree, knots, fairingWeight: 0.0, autoD3Weight: autoD3Weight);

        static void BuildTangentBasis(Vec3 nrm, out Vec3 t1, out Vec3 t2)
        {
            Vec3 refAxis = System.Math.Abs(nrm.Z) < 0.9 ? Vec3.ZAxis : Vec3.XAxis;
            t1 = Vec3.Cross(nrm, refAxis).UnitizeOrDefault(Vec3.XAxis);
            t2 = Vec3.Cross(nrm, t1).UnitizeOrDefault(Vec3.YAxis);
        }

        Vec3 sU = Vec3.XAxis, sV = Vec3.YAxis;
        Vec3 eU = Vec3.XAxis, eV = Vec3.YAxis;
        if (lockStart) BuildTangentBasis(nStart, out sU, out sV);
        if (lockEnd) BuildTangentBasis(nEnd, out eU, out eV);

        Vec3 q0 = targetPoints[0];
        Vec3 qLast = targetPoints[^1];

        // Variable layout for interior CVs i = 1 .. nCtrl - 2:
        // - If i == 1 && lockStart: 2 vars (a, b) with Q_1 = q0 + a*sU + b*sV
        // - If i == nCtrl - 2 && lockEnd: 2 vars (a, b) with Q_{m-2} = qLast + a*eU + b*eV
        // - Otherwise: 3 vars (x, y, z)
        int freeCvCount = nCtrl - 2;
        var varOffset = new int[freeCvCount];
        var varDim = new int[freeCvCount];
        int totalVars = 0;
        for (int k = 0; k < freeCvCount; k++)
        {
            varOffset[k] = totalVars;
            int cvIdx = k + 1;
            int dim = (cvIdx == 1 && lockStart) || (cvIdx == nCtrl - 2 && lockEnd) ? 2 : 3;
            varDim[k] = dim;
            totalVars += dim;
        }

        var ata = new double[totalVars, totalVars];
        var atb = new double[totalVars];

        int stride = degree + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        var cx = new double[totalVars];
        var cy = new double[totalVars];
        var cz = new double[totalVars];

        for (int s = 0; s < parameters.Length; s++)
        {
            double sw = sampleWeights is null ? 1.0 : System.Math.Max(sampleWeights[s], 0.0);
            if (sw <= 0.0)
                continue;

            double t = System.Math.Clamp(parameters[s], knots[degree], knots[nCtrl]);
            int span = FindSpan(nCtrl, degree, knots, t);
            EvaluateBasisDerivativesInto(span, t, degree, knots, 0, basis);
            int iStart = span - degree;

            Array.Clear(cx, 0, totalVars);
            Array.Clear(cy, 0, totalVars);
            Array.Clear(cz, 0, totalVars);
            Vec3 rhs = targetPoints[s];

            var activeCols = new List<int>(stride * 3);
            for (int r = 0; r <= degree; r++)
            {
                int idx = iStart + r;
                double w = basis[r];
                if (w == 0.0) continue;

                if (idx == 0)
                {
                    rhs -= q0 * w;
                }
                else if (idx == nCtrl - 1)
                {
                    rhs -= qLast * w;
                }
                else
                {
                    int k = idx - 1;
                    int off = varOffset[k];
                    if (idx == 1 && lockStart)
                    {
                        rhs -= q0 * w;
                        cx[off] += w * sU.X; cy[off] += w * sU.Y; cz[off] += w * sU.Z;
                        cx[off + 1] += w * sV.X; cy[off + 1] += w * sV.Y; cz[off + 1] += w * sV.Z;
                        activeCols.Add(off);
                        activeCols.Add(off + 1);
                    }
                    else if (idx == nCtrl - 2 && lockEnd)
                    {
                        rhs -= qLast * w;
                        cx[off] += w * eU.X; cy[off] += w * eU.Y; cz[off] += w * eU.Z;
                        cx[off + 1] += w * eV.X; cy[off + 1] += w * eV.Y; cz[off + 1] += w * eV.Z;
                        activeCols.Add(off);
                        activeCols.Add(off + 1);
                    }
                    else
                    {
                        cx[off] += w;
                        cy[off + 1] += w;
                        cz[off + 2] += w;
                        activeCols.Add(off);
                        activeCols.Add(off + 1);
                        activeCols.Add(off + 2);
                    }
                }
            }

            for (int a = 0; a < activeCols.Count; a++)
            {
                int ca = activeCols[a];
                double ax = cx[ca], ay = cy[ca], az = cz[ca];
                atb[ca] += sw * (ax * rhs.X + ay * rhs.Y + az * rhs.Z);
                for (int b = a; b < activeCols.Count; b++)
                {
                    int cb = activeCols[b];
                    double val = sw * (ax * cx[cb] + ay * cy[cb] + az * cz[cb]);
                    if (ca <= cb) ata[ca, cb] += val;
                    else ata[cb, ca] += val;
                }
            }
        }

        // Optional D3 anti-Runge regularization on high-degree single-span curves.
        if (autoD3Weight > 0.0 && nCtrl >= 4)
        {
            double w3 = autoD3Weight * parameters.Length;
            ReadOnlySpan<double> c3 = stackalloc double[] { 1.0, -3.0, 3.0, -1.0 };
            for (int i = 0; i <= nCtrl - 4; i++)
            {
                Array.Clear(cx, 0, totalVars);
                Array.Clear(cy, 0, totalVars);
                Array.Clear(cz, 0, totalVars);
                Vec3 fixedTerm = Vec3.Zero;
                var cols = new List<int>(12);

                for (int t = 0; t < 4; t++)
                {
                    int idx = i + t;
                    double ct = c3[t];
                    if (idx == 0) fixedTerm += q0 * ct;
                    else if (idx == nCtrl - 1) fixedTerm += qLast * ct;
                    else
                    {
                        int k = idx - 1;
                        int off = varOffset[k];
                        if (idx == 1 && lockStart)
                        {
                            fixedTerm += q0 * ct;
                            cx[off] += ct * sU.X; cy[off] += ct * sU.Y; cz[off] += ct * sU.Z;
                            cx[off + 1] += ct * sV.X; cy[off + 1] += ct * sV.Y; cz[off + 1] += ct * sV.Z;
                            cols.Add(off); cols.Add(off + 1);
                        }
                        else if (idx == nCtrl - 2 && lockEnd)
                        {
                            fixedTerm += qLast * ct;
                            cx[off] += ct * eU.X; cy[off] += ct * eU.Y; cz[off] += ct * eU.Z;
                            cx[off + 1] += ct * eV.X; cy[off + 1] += ct * eV.Y; cz[off + 1] += ct * eV.Z;
                            cols.Add(off); cols.Add(off + 1);
                        }
                        else
                        {
                            cx[off] += ct; cy[off + 1] += ct; cz[off + 2] += ct;
                            cols.Add(off); cols.Add(off + 1); cols.Add(off + 2);
                        }
                    }
                }

                Vec3 rhs = -fixedTerm;
                for (int a = 0; a < cols.Count; a++)
                {
                    int ca = cols[a];
                    double ax = cx[ca], ay = cy[ca], az = cz[ca];
                    atb[ca] += w3 * (ax * rhs.X + ay * rhs.Y + az * rhs.Z);
                    for (int b = a; b < cols.Count; b++)
                    {
                        int cb = cols[b];
                        double val = w3 * (ax * cx[cb] + ay * cy[cb] + az * cz[cb]);
                        if (ca <= cb) ata[ca, cb] += val;
                        else ata[cb, ca] += val;
                    }
                }
            }
        }

        double trace = 0.0;
        for (int r = 0; r < totalVars; r++)
        {
            trace += ata[r, r];
            for (int c = r + 1; c < totalVars; c++)
                ata[c, r] = ata[r, c];
        }

        double[] sol;
        if (DenseLinearSolver.TryFactorizeCholesky(ata, out var lower))
        {
            sol = DenseLinearSolver.SolveCholesky(lower, atb);
        }
        else
        {
            double reg = System.Math.Max(1e-12, 1e-11 * (trace / System.Math.Max(totalVars, 1)));
            for (int r = 0; r < totalVars; r++)
                ata[r, r] += reg;
            sol = DenseLinearSolver.TryFactorizeCholesky(ata, out lower)
                ? DenseLinearSolver.SolveCholesky(lower, atb)
                : DenseLinearSolver.Solve(ata, atb);
        }

        var ctrl = new Vec3[nCtrl];
        ctrl[0] = q0;
        ctrl[nCtrl - 1] = qLast;
        for (int k = 0; k < freeCvCount; k++)
        {
            int idx = k + 1;
            int off = varOffset[k];
            if (idx == 1 && lockStart)
                ctrl[idx] = q0 + sU * sol[off] + sV * sol[off + 1];
            else if (idx == nCtrl - 2 && lockEnd)
                ctrl[idx] = qLast + eU * sol[off] + eV * sol[off + 1];
            else
                ctrl[idx] = new Vec3(sol[off], sol[off + 1], sol[off + 2]);
        }

        return ctrl;
    }

    /// <summary>
    /// Exact lossless degree elevation of a single-span Bezier control polygon from its current degree
    /// (points.Length - 1) up to targetDegree.
    /// </summary>
    public static Vec3[] ElevateBezierDegree(Vec3[] points, int targetDegree)
    {
        int currentDegree = points.Length - 1;
        if (targetDegree < currentDegree)
            throw new ArgumentOutOfRangeException(nameof(targetDegree), "Target degree must be >= current degree.");

        var current = (Vec3[])points.Clone();
        for (int p = currentDegree; p < targetDegree; p++)
        {
            var next = new Vec3[p + 2];
            next[0] = current[0];
            next[p + 1] = current[p];
            double invP1 = 1.0 / (p + 1);
            for (int i = 1; i <= p; i++)
            {
                double alpha = i * invP1;
                next[i] = current[i - 1] * alpha + current[i] * (1.0 - alpha);
            }
            current = next;
        }

        return current;
    }

    /// <summary>
    /// Evaluates normalized boundary basis derivative coefficients at u = 0 up to 3rd order for a clamped knot vector:
    ///   C'(0)   = c11 * (P1 - P0)
    ///   C''(0)  = c21 * (P1 - P0) + c22 * (P2 - P0)
    ///   C'''(0) = c31 * (P1 - P0) + c32 * (P2 - P0) + c33 * (P3 - P0)
    /// </summary>
    public static void EvaluateStartDerivativeCoefficients(
        int controlPointCount,
        int degree,
        double[] clampedKnots,
        out double c11,
        out double c21,
        out double c22)
    {
        EvaluateStartDerivativeCoefficients(controlPointCount, degree, clampedKnots,
            out c11, out c21, out c22, out _, out _, out _);
    }

    public static void EvaluateStartDerivativeCoefficients(
        int controlPointCount,
        int degree,
        double[] clampedKnots,
        out double c11,
        out double c21,
        out double c22,
        out double c31,
        out double c32,
        out double c33)
    {
        int span0 = FindSpan(controlPointCount, degree, clampedKnots, clampedKnots[degree]);
        var ders = EvaluateBasisDerivatives(span0, clampedKnots[degree], degree, clampedKnots, 3);
        c11 = degree >= 1 ? ders[1, 1] : 0.0;
        c21 = degree >= 2 ? ders[2, 1] : 0.0;
        c22 = degree >= 2 ? ders[2, 2] : 0.0;
        c31 = degree >= 3 ? ders[3, 1] : 0.0;
        c32 = degree >= 3 ? ders[3, 2] : 0.0;
        c33 = degree >= 3 ? ders[3, 3] : 0.0;
    }

    /// <summary>
    /// Evaluates normalized inward boundary basis derivative coefficients at the upper boundary u = clampedKnots[nCtrl]
    /// up to 2nd order for an arbitrary clamped knot vector:
    ///   -C'(1)  = c11 * (P_{n-2} - P_{n-1})
    ///    C''(1) = c21 * (P_{n-2} - P_{n-1}) + c22 * (P_{n-3} - P_{n-1})
    /// Matching the exact inward sign conventions of <see cref="EvaluateStartDerivativeCoefficients"/>.
    /// </summary>
    public static void EvaluateEndDerivativeCoefficients(
        int controlPointCount,
        int degree,
        double[] clampedKnots,
        out double c11,
        out double c21,
        out double c22)
    {
        int spanEnd = FindSpan(controlPointCount, degree, clampedKnots, clampedKnots[controlPointCount]);
        var ders = EvaluateBasisDerivatives(spanEnd, clampedKnots[controlPointCount], degree, clampedKnots, 2);
        c11 = degree >= 1 ? -ders[1, degree - 1] : 0.0;
        c21 = degree >= 2 ? ders[2, degree - 1] : 0.0;
        c22 = degree >= 2 ? ders[2, degree - 2] : 0.0;
    }

    /// <summary>
    /// Exact lossless Boehm knot insertion along U (Algorithm A5.1), inserting knot `uBar` once
    /// across every V-row without altering the surface geometry. Supports both rational and non-rational surfaces.
    /// </summary>
    public static BSplineSurfaceData InsertKnotU(BSplineSurfaceData surf, double uBar)
    {
        int p = surf.UDegree;
        int n = surf.UCount;
        int vCount = surf.VCount;
        var uKnots = surf.UKnots;
        bool isRational = surf.IsRational;
        var weights = surf.Weights;

        int k = FindSpan(n, p, uKnots, uBar);
        var newKnots = new double[uKnots.Length + 1];
        for (int i = 0; i <= k; i++) newKnots[i] = uKnots[i];
        newKnots[k + 1] = uBar;
        for (int i = k + 1; i < uKnots.Length; i++) newKnots[i + 1] = uKnots[i];

        var newCps = new Vec3[n + 1, vCount];
        var newWeights = isRational ? new double[n + 1, vCount] : null;

        for (int j = 0; j < vCount; j++)
        {
            for (int i = 0; i <= k - p; i++)
            {
                newCps[i, j] = surf.ControlPoints[i, j];
                if (newWeights != null && weights != null)
                    newWeights[i, j] = weights[i, j];
            }

            for (int i = k - p + 1; i <= k; i++)
            {
                double denom = uKnots[i + p] - uKnots[i];
                double alpha = denom > 1e-14 ? (uBar - uKnots[i]) / denom : 0.0;
                if (newWeights != null && weights != null)
                {
                    double w0 = weights[i - 1, j];
                    double w1 = weights[i, j];
                    double wNew = (1.0 - alpha) * w0 + alpha * w1;
                    Vec3 hNew = surf.ControlPoints[i - 1, j] * ((1.0 - alpha) * w0) + surf.ControlPoints[i, j] * (alpha * w1);
                    newWeights[i, j] = wNew;
                    newCps[i, j] = wNew > 1e-14 ? hNew / wNew : surf.ControlPoints[i - 1, j] * (1.0 - alpha) + surf.ControlPoints[i, j] * alpha;
                }
                else
                {
                    newCps[i, j] = surf.ControlPoints[i - 1, j] * (1.0 - alpha) + surf.ControlPoints[i, j] * alpha;
                }
            }

            for (int i = k + 1; i <= n; i++)
            {
                newCps[i, j] = surf.ControlPoints[i - 1, j];
                if (newWeights != null && weights != null)
                    newWeights[i, j] = weights[i - 1, j];
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = p,
            VDegree = surf.VDegree,
            UKnots = newKnots,
            VKnots = (double[])surf.VKnots.Clone(),
            ControlPoints = newCps,
            Weights = newWeights
        };
    }

    /// <summary>
    /// Exact lossless Boehm knot insertion along V (Algorithm A5.1), inserting knot `vBar` once
    /// across every U-column without altering the surface geometry. Supports both rational and non-rational surfaces.
    /// </summary>
    public static BSplineSurfaceData InsertKnotV(BSplineSurfaceData surf, double vBar)
    {
        int q = surf.VDegree;
        int uCount = surf.UCount;
        int m = surf.VCount;
        var vKnots = surf.VKnots;
        bool isRational = surf.IsRational;
        var weights = surf.Weights;

        int k = FindSpan(m, q, vKnots, vBar);
        var newKnots = new double[vKnots.Length + 1];
        for (int j = 0; j <= k; j++) newKnots[j] = vKnots[j];
        newKnots[k + 1] = vBar;
        for (int j = k + 1; j < vKnots.Length; j++) newKnots[j + 1] = vKnots[j];

        var newCps = new Vec3[uCount, m + 1];
        var newWeights = isRational ? new double[uCount, m + 1] : null;

        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j <= k - q; j++)
            {
                newCps[i, j] = surf.ControlPoints[i, j];
                if (newWeights != null && weights != null)
                    newWeights[i, j] = weights[i, j];
            }

            for (int j = k - q + 1; j <= k; j++)
            {
                double denom = vKnots[j + q] - vKnots[j];
                double alpha = denom > 1e-14 ? (vBar - vKnots[j]) / denom : 0.0;
                if (newWeights != null && weights != null)
                {
                    double w0 = weights[i, j - 1];
                    double w1 = weights[i, j];
                    double wNew = (1.0 - alpha) * w0 + alpha * w1;
                    Vec3 hNew = surf.ControlPoints[i, j - 1] * ((1.0 - alpha) * w0) + surf.ControlPoints[i, j] * (alpha * w1);
                    newWeights[i, j] = wNew;
                    newCps[i, j] = wNew > 1e-14 ? hNew / wNew : surf.ControlPoints[i, j - 1] * (1.0 - alpha) + surf.ControlPoints[i, j] * alpha;
                }
                else
                {
                    newCps[i, j] = surf.ControlPoints[i, j - 1] * (1.0 - alpha) + surf.ControlPoints[i, j] * alpha;
                }
            }

            for (int j = k + 1; j <= m; j++)
            {
                newCps[i, j] = surf.ControlPoints[i, j - 1];
                if (newWeights != null && weights != null)
                    newWeights[i, j] = weights[i, j - 1];
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = surf.UDegree,
            VDegree = q,
            UKnots = (double[])surf.UKnots.Clone(),
            VKnots = newKnots,
            ControlPoints = newCps,
            Weights = newWeights
        };
    }

    /// <summary>
    /// Evaluates a rational or non-rational B-Spline surface point and partial derivatives up to 2nd order at (u, v).
    /// Fast-paths to <see cref="EvaluateSurface"/> when <paramref name="surface"/> is non-rational.
    /// </summary>
    public static void EvaluateSurfaceRational(
        BSplineSurfaceData surface,
        double u,
        double v,
        out Vec3 p,
        out Vec3 su,
        out Vec3 sv,
        out Vec3 suu,
        out Vec3 suv,
        out Vec3 svv)
    {
        if (!surface.IsRational)
        {
            EvaluateSurface(surface, u, v, out p, out su, out sv, out suu, out suv, out svv);
            return;
        }

        var weights = surface.Weights!;
        int uDeg = surface.UDegree;
        int vDeg = surface.VDegree;
        u = System.Math.Clamp(u, surface.UKnots[uDeg], surface.UKnots[surface.UCount]);
        v = System.Math.Clamp(v, surface.VKnots[vDeg], surface.VKnots[surface.VCount]);

        int spanU = FindSpan(surface.UCount, uDeg, surface.UKnots, u);
        int spanV = FindSpan(surface.VCount, vDeg, surface.VKnots, v);

        int uStride = uDeg + 1;
        int vStride = vDeg + 1;
        Span<double> nu = 3 * uStride <= 64 ? stackalloc double[3 * uStride] : new double[3 * uStride];
        Span<double> nv = 3 * vStride <= 64 ? stackalloc double[3 * vStride] : new double[3 * vStride];
        EvaluateBasisDerivativesInto(spanU, u, uDeg, surface.UKnots, 2, nu);
        EvaluateBasisDerivativesInto(spanV, v, vDeg, surface.VKnots, 2, nv);

        Vec3 a = Vec3.Zero, au = Vec3.Zero, av = Vec3.Zero, auu = Vec3.Zero, auv = Vec3.Zero, avv = Vec3.Zero;
        double w = 0.0, wu = 0.0, wv = 0.0, wuu = 0.0, wuv = 0.0, wvv = 0.0;

        int uStart = spanU - uDeg;
        int vStart = spanV - vDeg;

        for (int i = 0; i <= uDeg; i++)
        {
            double u0 = nu[i];
            double u1 = nu[uStride + i];
            double u2 = nu[2 * uStride + i];

            for (int j = 0; j <= vDeg; j++)
            {
                double wij = weights[uStart + i, vStart + j];
                Vec3 hcp = surface.ControlPoints[uStart + i, vStart + j] * wij;
                double v0 = nv[j];
                double v1 = nv[vStride + j];
                double v2 = nv[2 * vStride + j];

                double b00 = u0 * v0;
                double b10 = u1 * v0;
                double b01 = u0 * v1;
                double b20 = u2 * v0;
                double b11 = u1 * v1;
                double b02 = u0 * v2;

                a += hcp * b00;
                au += hcp * b10;
                av += hcp * b01;
                auu += hcp * b20;
                auv += hcp * b11;
                avv += hcp * b02;

                w += wij * b00;
                wu += wij * b10;
                wv += wij * b01;
                wuu += wij * b20;
                wuv += wij * b11;
                wvv += wij * b02;
            }
        }

        double invW = System.Math.Abs(w) > 1e-14 ? 1.0 / w : 1.0;
        p = a * invW;
        su = (au - p * wu) * invW;
        sv = (av - p * wv) * invW;
        suu = (auu - su * (2.0 * wu) - p * wuu) * invW;
        suv = (auv - sv * wu - su * wv - p * wuv) * invW;
        svv = (avv - sv * (2.0 * wv) - p * wvv) * invW;
    }

    /// <summary>
    /// Evaluates the 3rd partial derivative S_vvv(u, v) along V for both rational and non-rational surfaces.
    /// </summary>
    public static Vec3 EvaluateSurfaceRationalVvv(BSplineSurfaceData surface, double u, double v)
    {
        if (!surface.IsRational)
            return EvaluateSurfaceVvv(surface, u, v);

        if (surface.VDegree < 1)
            return Vec3.Zero;

        var weights = surface.Weights!;
        int uDeg = surface.UDegree;
        int vDeg = surface.VDegree;
        u = System.Math.Clamp(u, surface.UKnots[uDeg], surface.UKnots[surface.UCount]);
        v = System.Math.Clamp(v, surface.VKnots[vDeg], surface.VKnots[surface.VCount]);

        int spanU = FindSpan(surface.UCount, uDeg, surface.UKnots, u);
        int spanV = FindSpan(surface.VCount, vDeg, surface.VKnots, v);

        int uStride = uDeg + 1;
        int vStride = vDeg + 1;
        Span<double> nu = uStride <= 32 ? stackalloc double[uStride] : new double[uStride];
        Span<double> nv = 4 * vStride <= 64 ? stackalloc double[4 * vStride] : new double[4 * vStride];
        EvaluateBasisDerivativesInto(spanU, u, uDeg, surface.UKnots, 0, nu);
        EvaluateBasisDerivativesInto(spanV, v, vDeg, surface.VKnots, 3, nv);

        Vec3 a0 = Vec3.Zero, a1 = Vec3.Zero, a2 = Vec3.Zero, a3 = Vec3.Zero;
        double w0 = 0.0, w1 = 0.0, w2 = 0.0, w3 = 0.0;

        int uStart = spanU - uDeg;
        int vStart = spanV - vDeg;
        int v1Off = vStride;
        int v2Off = 2 * vStride;
        int v3Off = 3 * vStride;

        for (int i = 0; i <= uDeg; i++)
        {
            double u0 = nu[i];
            for (int j = 0; j <= vDeg; j++)
            {
                double wij = weights[uStart + i, vStart + j];
                Vec3 hcp = surface.ControlPoints[uStart + i, vStart + j] * wij;
                double b0 = u0 * nv[j];
                double b1 = u0 * nv[v1Off + j];
                double b2 = u0 * nv[v2Off + j];
                double b3 = u0 * nv[v3Off + j];

                a0 += hcp * b0;
                a1 += hcp * b1;
                a2 += hcp * b2;
                a3 += hcp * b3;

                w0 += wij * b0;
                w1 += wij * b1;
                w2 += wij * b2;
                w3 += wij * b3;
            }
        }

        double invW = System.Math.Abs(w0) > 1e-14 ? 1.0 / w0 : 1.0;
        Vec3 s0 = a0 * invW;
        Vec3 s1 = (a1 - s0 * w1) * invW;
        Vec3 s2 = (a2 - s1 * (2.0 * w1) - s0 * w2) * invW;
        return (a3 - s2 * (3.0 * w1) - s1 * (3.0 * w2) - s0 * w3) * invW;
    }

    /// <summary>
    /// Normalizes a clamped knot vector linearly to [0, 1] and outputs the original active domain [origMin, origMax].
    /// </summary>
    public static double[] NormalizeKnots(double[] knots, int degree, int ctrlCount, out double origMin, out double origMax)
    {
        origMin = knots[degree];
        origMax = knots[ctrlCount];
        double span = origMax - origMin;
        var norm = new double[knots.Length];
        if (span <= 1e-14)
        {
            for (int i = 0; i < knots.Length; i++)
                norm[i] = i <= degree ? 0.0 : 1.0;
            return norm;
        }

        double invSpan = 1.0 / span;
        for (int i = 0; i < knots.Length; i++)
        {
            if (i <= degree) norm[i] = 0.0;
            else if (i >= ctrlCount) norm[i] = 1.0;
            else norm[i] = System.Math.Clamp((knots[i] - origMin) * invSpan, 0.0, 1.0);
        }
        return norm;
    }

    /// <summary>
    /// Remaps a normalized [0, 1] knot vector back to [targetMin, targetMax].
    /// </summary>
    public static double[] RemapKnots(double[] normalizedKnots, double targetMin, double targetMax)
    {
        double span = targetMax - targetMin;
        var mapped = new double[normalizedKnots.Length];
        for (int i = 0; i < normalizedKnots.Length; i++)
            mapped[i] = targetMin + normalizedKnots[i] * span;
        return mapped;
    }

    /// <summary>
    /// Reverses a normalized clamped [0, 1] knot vector so that parameter u maps to 1 - u.
    /// </summary>
    public static double[] ReverseNormalizedKnots(double[] normalizedKnots)
    {
        int len = normalizedKnots.Length;
        var reversed = new double[len];
        for (int i = 0; i < len; i++)
            reversed[i] = System.Math.Clamp(1.0 - normalizedKnots[len - 1 - i], 0.0, 1.0);
        return reversed;
    }

    /// <summary>
    /// Computes Greville abscissae (knot averages) for a clamped B-Spline basis:
    /// g_i = (1 / p) * sum_{r=1..p} knots[i + r].
    /// </summary>
    public static double[] ComputeGrevilleAbscissae(int ctrlCount, int degree, double[] knots)
    {
        var greville = new double[ctrlCount];
        if (degree <= 0)
            return greville;

        double invDeg = 1.0 / degree;
        for (int i = 0; i < ctrlCount; i++)
        {
            double sum = 0.0;
            for (int r = 1; r <= degree; r++)
                sum += knots[i + r];
            greville[i] = sum * invDeg;
        }
        return greville;
    }

    /// <summary>
    /// Losslessly refines a surface along U by inserting any interior knots from <paramref name="targetNormalizedKnots"/>
    /// missing in <paramref name="surf"/> (up to matching multiplicity, snapping within <paramref name="snapTolerance"/>).
    /// Both knot vectors must be normalized to [0, 1].
    /// </summary>
    public static BSplineSurfaceData RefineKnotsU(
        BSplineSurfaceData surf,
        double[] targetNormalizedKnots,
        int targetDegree,
        int targetCtrlCount,
        double snapTolerance = 1e-5)
    {
        var targetInterior = ExtractDistinctInteriorKnots(targetNormalizedKnots, targetDegree, targetCtrlCount, snapTolerance);
        BSplineSurfaceData work = surf;

        foreach (var (kVal, targetMult) in targetInterior)
        {
            double u = SnapToExistingInteriorKnot(work.UKnots, work.UDegree, work.UCount, kVal, snapTolerance);
            int curMult = CountKnotMultiplicity(work.UKnots, u, snapTolerance);
            int needed = System.Math.Min(targetMult, work.UDegree) - curMult;
            for (int r = 0; r < needed; r++)
                work = InsertKnotU(work, u);
        }

        return work;
    }

    /// <summary>
    /// Exact lossless degree elevation for an arbitrary clamped (single- or multi-span, rational or non-rational)
    /// 1D B-Spline curve via Bezier decomposition, Bezier elevation, and exact A5.8 knot removal.
    /// </summary>
    public static void ElevateCurveDegree(
        Vec3[] points,
        double[]? weights,
        int degree,
        double[] knots,
        int targetDegree,
        out Vec3[] elevatedPoints,
        out double[]? elevatedWeights,
        out double[] elevatedKnots)
        => ElevateCurveDegreeCore(
            points, weights, degree, knots, targetDegree, allowKnotRemoval: true,
            out elevatedPoints, out elevatedWeights, out elevatedKnots);

    private static void ElevateCurveDegreeCore(
        Vec3[] points,
        double[]? weights,
        int degree,
        double[] knots,
        int targetDegree,
        bool allowKnotRemoval,
        out Vec3[] elevatedPoints,
        out double[]? elevatedWeights,
        out double[] elevatedKnots)
    {
        if (targetDegree < degree)
            throw new ArgumentOutOfRangeException(nameof(targetDegree), "Target degree must be >= current degree.");

        if (targetDegree == degree)
        {
            elevatedPoints = (Vec3[])points.Clone();
            elevatedWeights = weights != null ? (double[])weights.Clone() : null;
            elevatedKnots = (double[])knots.Clone();
            return;
        }

        int t = targetDegree - degree;
        int n = points.Length;
        bool isRational = weights != null;

        // Convert to homogeneous 4D (hx, hy, hz, w) for unified rational/non-rational elevation.
        var workPts = new (Vec3 H, double W)[n];
        for (int i = 0; i < n; i++)
        {
            double w = isRational ? weights![i] : 1.0;
            workPts[i] = (points[i] * w, w);
        }
        var workKnots = (double[])knots.Clone();

        // Record original distinct interior knots and their multiplicities.
        var origInterior = ExtractDistinctInteriorKnots(workKnots, degree, n, 1e-7);

        // Step 1: Insert every interior knot until its multiplicity equals `degree` (piecewise Bezier).
        foreach (var (uVal, mult) in origInterior)
        {
            for (int r = mult; r < degree; r++)
                InsertKnot1DHomogeneous(ref workPts, ref workKnots, degree, uVal);
        }

        // Step 2: Elevate each Bezier segment from `degree` to `targetDegree`, sharing junction endpoints.
        int segCount = origInterior.Count + 1;
        int elevCount = segCount * targetDegree + 1;
        var elevHom = new (Vec3 H, double W)[elevCount];

        var segIn = new (Vec3 H, double W)[degree + 1];
        for (int seg = 0; seg < segCount; seg++)
        {
            int srcStart = seg * degree;
            for (int j = 0; j <= degree; j++)
                segIn[j] = workPts[srcStart + j];

            var segOut = ElevateBezierHomogeneous(segIn, targetDegree);
            int dstStart = seg * targetDegree;
            for (int j = 0; j <= targetDegree; j++)
                elevHom[dstStart + j] = segOut[j];
        }

        // Assemble clamped knot vector with multiplicity `targetDegree` at each interior knot.
        double uMin = knots[degree];
        double uMax = knots[n];
        var elevKnotsList = new List<double>(elevCount + targetDegree + 1);
        for (int i = 0; i <= targetDegree; i++) elevKnotsList.Add(uMin);
        foreach (var (uVal, _) in origInterior)
        {
            for (int r = 0; r < targetDegree; r++)
                elevKnotsList.Add(uVal);
        }
        for (int i = 0; i <= targetDegree; i++) elevKnotsList.Add(uMax);
        var curKnots = elevKnotsList.ToArray();

        // Step 3: Remove (degree - origMult) copies of each interior knot so multiplicity becomes origMult + t
        // (preserving exact original C^{degree - origMult} continuity, identical to Piegl & Tiller A5.9).
        if (allowKnotRemoval)
        {
            double scaleTol = ComputeHomogeneousScaleTolerance(elevHom);
            foreach (var (uVal, origMult) in origInterior)
            {
                int removals = degree - origMult;
                for (int r = 0; r < removals; r++)
                {
                    if (!TryRemoveKnot1DHomogeneous(ref elevHom, ref curKnots, targetDegree, uVal, scaleTol))
                        break;
                }
            }
        }

        elevatedKnots = curKnots;
        elevatedPoints = new Vec3[elevHom.Length];
        elevatedWeights = isRational ? new double[elevHom.Length] : null;
        for (int i = 0; i < elevHom.Length; i++)
        {
            double w = elevHom[i].W;
            elevatedPoints[i] = System.Math.Abs(w) > 1e-14 ? elevHom[i].H / w : elevHom[i].H;
            if (elevatedWeights != null)
                elevatedWeights[i] = w;
        }
    }

    /// <summary>
    /// Exact lossless degree elevation along U for an arbitrary clamped (single- or multi-span, rational or non-rational) surface.
    /// </summary>
    public static BSplineSurfaceData ElevateSurfaceDegreeU(BSplineSurfaceData surf, int targetUDegree)
    {
        if (targetUDegree < surf.UDegree)
            throw new ArgumentOutOfRangeException(nameof(targetUDegree), "Target U degree must be >= current U degree.");
        if (targetUDegree == surf.UDegree)
            return surf;

        int uCount = surf.UCount;
        int vCount = surf.VCount;
        bool isRational = surf.IsRational;

        var rowPts = new Vec3[uCount];
        var rowWts = isRational ? new double[uCount] : null;

        for (int attempt = 0; attempt < 2; attempt++)
        {
            bool allowRemoval = attempt == 0;
            Vec3[,]? newCps = null;
            double[,]? newWeights = null;
            double[]? newUKnots = null;
            bool lengthMismatch = false;

            for (int j = 0; j < vCount; j++)
            {
                for (int i = 0; i < uCount; i++)
                {
                    rowPts[i] = surf.ControlPoints[i, j];
                    if (rowWts != null && surf.Weights != null)
                        rowWts[i] = surf.Weights[i, j];
                }

                ElevateCurveDegreeCore(
                    rowPts, rowWts, surf.UDegree, surf.UKnots, targetUDegree, allowRemoval,
                    out var elevPts, out var elevWts, out var elevKnots);

                if (newCps == null)
                {
                    newUKnots = elevKnots;
                    newCps = new Vec3[elevPts.Length, vCount];
                    newWeights = isRational ? new double[elevPts.Length, vCount] : null;
                }
                else if (elevPts.Length != newCps.GetLength(0) || elevKnots.Length != newUKnots!.Length)
                {
                    lengthMismatch = true;
                    break;
                }

                for (int i = 0; i < elevPts.Length; i++)
                {
                    newCps[i, j] = elevPts[i];
                    if (newWeights != null && elevWts != null)
                        newWeights[i, j] = elevWts[i];
                }
            }

            if (!lengthMismatch)
            {
                return new BSplineSurfaceData
                {
                    UDegree = targetUDegree,
                    VDegree = surf.VDegree,
                    UKnots = newUKnots!,
                    VKnots = (double[])surf.VKnots.Clone(),
                    ControlPoints = newCps!,
                    Weights = newWeights
                };
            }
        }

        return surf;
    }

    /// <summary>
    /// Exact lossless degree elevation along V for an arbitrary clamped (single- or multi-span, rational or non-rational) surface.
    /// </summary>
    public static BSplineSurfaceData ElevateSurfaceDegreeV(BSplineSurfaceData surf, int targetVDegree)
    {
        if (targetVDegree < surf.VDegree)
            throw new ArgumentOutOfRangeException(nameof(targetVDegree), "Target V degree must be >= current V degree.");
        if (targetVDegree == surf.VDegree)
            return surf;

        int uCount = surf.UCount;
        int vCount = surf.VCount;
        bool isRational = surf.IsRational;

        var colPts = new Vec3[vCount];
        var colWts = isRational ? new double[vCount] : null;

        for (int attempt = 0; attempt < 2; attempt++)
        {
            bool allowRemoval = attempt == 0;
            Vec3[,]? newCps = null;
            double[,]? newWeights = null;
            double[]? newVKnots = null;
            bool lengthMismatch = false;

            for (int i = 0; i < uCount; i++)
            {
                for (int j = 0; j < vCount; j++)
                {
                    colPts[j] = surf.ControlPoints[i, j];
                    if (colWts != null && surf.Weights != null)
                        colWts[j] = surf.Weights[i, j];
                }

                ElevateCurveDegreeCore(
                    colPts, colWts, surf.VDegree, surf.VKnots, targetVDegree, allowRemoval,
                    out var elevPts, out var elevWts, out var elevKnots);

                if (newCps == null)
                {
                    newVKnots = elevKnots;
                    newCps = new Vec3[uCount, elevPts.Length];
                    newWeights = isRational ? new double[uCount, elevPts.Length] : null;
                }
                else if (elevPts.Length != newCps.GetLength(1) || elevKnots.Length != newVKnots!.Length)
                {
                    lengthMismatch = true;
                    break;
                }

                for (int j = 0; j < elevPts.Length; j++)
                {
                    newCps[i, j] = elevPts[j];
                    if (newWeights != null && elevWts != null)
                        newWeights[i, j] = elevWts[j];
                }
            }

            if (!lengthMismatch)
            {
                return new BSplineSurfaceData
                {
                    UDegree = surf.UDegree,
                    VDegree = targetVDegree,
                    UKnots = (double[])surf.UKnots.Clone(),
                    VKnots = newVKnots!,
                    ControlPoints = newCps!,
                    Weights = newWeights
                };
            }
        }

        return surf;
    }

    /// <summary>
    /// Losslessly extracts the sub-curve on [t0, t1] (in normalized [0, 1] coordinates) of a 1D clamped B-Spline curve,
    /// returning control points and normalized clamped knot vector on [0, 1].
    /// </summary>
    public static void ExtractCurveSubDomain(
        Vec3[] points,
        int degree,
        double[] normalizedKnots,
        double t0,
        double t1,
        out Vec3[] subPoints,
        out double[] subKnots)
    {
        t0 = System.Math.Clamp(t0, 0.0, 1.0);
        t1 = System.Math.Clamp(t1, 0.0, 1.0);
        if (t0 <= 1e-7 && t1 >= 1.0 - 1e-7)
        {
            subPoints = (Vec3[])points.Clone();
            subKnots = (double[])normalizedKnots.Clone();
            return;
        }

        // Reuse 1-row surface split for guaranteed identical knot-insertion semantics.
        var rowSurf = new BSplineSurfaceData
        {
            UDegree = degree,
            VDegree = 1,
            UKnots = (double[])normalizedKnots.Clone(),
            VKnots = CreateClampedUniformKnots(1, 1),
            ControlPoints = new Vec3[points.Length, 2]
        };
        for (int i = 0; i < points.Length; i++)
        {
            rowSurf.ControlPoints[i, 0] = points[i];
            rowSurf.ControlPoints[i, 1] = points[i];
        }

        var splits = new List<double>(2);
        if (t0 > 1e-6) splits.Add(t0);
        if (t1 < 1.0 - 1e-6) splits.Add(t1);

        var patches = SplitSurfaceU(rowSurf, splits);
        // Select patch covering the midpoint (t0 + t1) / 2.
        int targetIdx = t0 > 1e-6 ? 1 : 0;
        if (targetIdx >= patches.Count) targetIdx = patches.Count - 1;
        var patch = patches[targetIdx];

        subPoints = new Vec3[patch.UCount];
        for (int i = 0; i < patch.UCount; i++)
            subPoints[i] = patch.ControlPoints[i, 0];
        subKnots = (double[])patch.UKnots.Clone();
    }

    /// <summary>
    /// Refits a normalized [0, 1]x[0, 1] B-Spline surface to an explicit (uDeg, uSpans, vDeg, vSpans) structure.
    /// Uses lossless elevation when target is a strict degree elevation with matching spans; otherwise applies
    /// corner- and boundary-preserving tensor-product least-squares fitting.
    /// </summary>
    public static BSplineSurfaceData RebuildSurfaceExplicit(
        BSplineSurfaceData surf,
        int targetUDegree,
        int targetUSpans,
        int targetVDegree,
        int targetVSpans)
    {
        targetUDegree = System.Math.Clamp(targetUDegree, 1, 11);
        targetVDegree = System.Math.Clamp(targetVDegree, 1, 11);
        targetUSpans = System.Math.Max(1, targetUSpans);
        targetVSpans = System.Math.Max(1, targetVSpans);

        if (surf.UDegree == targetUDegree && surf.USpans == targetUSpans &&
            surf.VDegree == targetVDegree && surf.VSpans == targetVSpans)
        {
            return surf;
        }

        // Lossless fast-path when spans stay identical and degrees only increase.
        if (surf.USpans == targetUSpans && surf.VSpans == targetVSpans &&
            targetUDegree >= surf.UDegree && targetVDegree >= surf.VDegree)
        {
            var work = surf;
            if (targetUDegree > work.UDegree) work = ElevateSurfaceDegreeU(work, targetUDegree);
            if (targetVDegree > work.VDegree) work = ElevateSurfaceDegreeV(work, targetVDegree);
            return work;
        }

        int newUCount = targetUDegree + targetUSpans;
        int newVCount = targetVDegree + targetVSpans;
        var newUKnots = CreateClampedUniformKnots(targetUDegree, targetUSpans);
        var newVKnots = CreateClampedUniformKnots(targetVDegree, targetVSpans);

        // Dense separable tensor-product fitting: first fit along U at dense V samples, then along V.
        int sampleU = System.Math.Max(25, newUCount * 4);
        int sampleV = System.Math.Max(25, newVCount * 4);
        var uParams = new double[sampleU];
        var vParams = new double[sampleV];
        for (int i = 0; i < sampleU; i++) uParams[i] = (double)i / (sampleU - 1);
        for (int j = 0; j < sampleV; j++) vParams[j] = (double)j / (sampleV - 1);

        // Pass 1: Fit each V-sample curve along U.
        var midCps = new Vec3[newUCount, sampleV];
        var rowSamples = new Vec3[sampleU];
        for (int j = 0; j < sampleV; j++)
        {
            double v = vParams[j];
            for (int i = 0; i < sampleU; i++)
            {
                EvaluateSurfaceRational(surf, uParams[i], v, out rowSamples[i], out _, out _, out _, out _, out _);
            }

            var fittedU = FitCurvePinnedEnds(uParams, rowSamples, targetUDegree, targetUSpans);
            for (int i = 0; i < newUCount; i++)
                midCps[i, j] = fittedU[i];
        }

        // Pass 2: Fit each U-control column along V.
        var finalCps = new Vec3[newUCount, newVCount];
        var colSamples = new Vec3[sampleV];
        for (int i = 0; i < newUCount; i++)
        {
            for (int j = 0; j < sampleV; j++)
                colSamples[j] = midCps[i, j];

            var fittedV = FitCurvePinnedEnds(vParams, colSamples, targetVDegree, targetVSpans);
            for (int j = 0; j < newVCount; j++)
                finalCps[i, j] = fittedV[j];
        }

        return new BSplineSurfaceData
        {
            UDegree = targetUDegree,
            VDegree = targetVDegree,
            UKnots = newUKnots,
            VKnots = newVKnots,
            ControlPoints = finalCps,
            Weights = null
        };
    }

    private static List<(double Value, int Multiplicity)> ExtractDistinctInteriorKnots(
        double[] knots, int degree, int ctrlCount, double tol)
    {
        var result = new List<(double Value, int Multiplicity)>();
        double kMin = knots[degree];
        double kMax = knots[ctrlCount];

        for (int i = degree + 1; i < ctrlCount; i++)
        {
            double k = knots[i];
            if (k <= kMin + tol || k >= kMax - tol)
                continue;

            if (result.Count > 0 && System.Math.Abs(k - result[^1].Value) <= tol)
            {
                var last = result[^1];
                result[^1] = (last.Value, last.Multiplicity + 1);
            }
            else
            {
                result.Add((k, 1));
            }
        }
        return result;
    }

    private static double SnapToExistingInteriorKnot(double[] knots, int degree, int ctrlCount, double value, double tol)
    {
        for (int i = degree + 1; i < ctrlCount; i++)
        {
            if (System.Math.Abs(knots[i] - value) <= tol)
                return knots[i];
        }
        return value;
    }

    private static void InsertKnot1DHomogeneous(
        ref (Vec3 H, double W)[] pts,
        ref double[] knots,
        int degree,
        double uBar)
    {
        int n = pts.Length;
        int k = FindSpan(n, degree, knots, uBar);

        var newKnots = new double[knots.Length + 1];
        for (int i = 0; i <= k; i++) newKnots[i] = knots[i];
        newKnots[k + 1] = uBar;
        for (int i = k + 1; i < knots.Length; i++) newKnots[i + 1] = knots[i];

        var newPts = new (Vec3 H, double W)[n + 1];
        for (int i = 0; i <= k - degree; i++)
            newPts[i] = pts[i];

        for (int i = k - degree + 1; i <= k; i++)
        {
            double denom = knots[i + degree] - knots[i];
            double alpha = denom > 1e-14 ? (uBar - knots[i]) / denom : 0.0;
            double oneMinus = 1.0 - alpha;
            newPts[i] = (
                pts[i - 1].H * oneMinus + pts[i].H * alpha,
                pts[i - 1].W * oneMinus + pts[i].W * alpha);
        }

        for (int i = k + 1; i <= n; i++)
            newPts[i] = pts[i - 1];

        pts = newPts;
        knots = newKnots;
    }

    private static (Vec3 H, double W)[] ElevateBezierHomogeneous((Vec3 H, double W)[] pts, int targetDegree)
    {
        int curDeg = pts.Length - 1;
        var cur = ((Vec3 H, double W)[])pts.Clone();
        for (int p = curDeg; p < targetDegree; p++)
        {
            var next = new (Vec3 H, double W)[p + 2];
            next[0] = cur[0];
            next[p + 1] = cur[p];
            double invP1 = 1.0 / (p + 1);
            for (int i = 1; i <= p; i++)
            {
                double alpha = i * invP1;
                double oneMinus = 1.0 - alpha;
                next[i] = (
                    cur[i - 1].H * alpha + cur[i].H * oneMinus,
                    cur[i - 1].W * alpha + cur[i].W * oneMinus);
            }
            cur = next;
        }
        return cur;
    }

    private static bool TryRemoveKnot1DHomogeneous(
        ref (Vec3 H, double W)[] pts,
        ref double[] knots,
        int degree,
        double uVal,
        double tol)
    {
        int n = pts.Length;
        int r = -1;
        int s = 0;
        for (int idx = degree + 1; idx < n; idx++)
        {
            if (System.Math.Abs(knots[idx] - uVal) <= 1e-9)
            {
                r = idx;
                s++;
            }
        }
        if (r < 0 || s == 0)
            return false;

        int first = r - degree;
        int last = r - s;
        int off = first - 1;
        int tempLen = last - first + 3;
        var temp = new (Vec3 H, double W)[tempLen];
        temp[0] = pts[off];
        temp[last + 1 - off] = pts[last + 1];

        int i = first;
        int j = last;
        int ii = 1;
        int jj = last - off;

        while (j - i > 0)
        {
            double denomI = knots[i + degree + 1] - knots[i];
            double denomJ = knots[j + degree + 1] - knots[j];
            if (denomI <= 1e-14 || denomJ <= 1e-14)
                return false;

            double alfi = (uVal - knots[i]) / denomI;
            double alfj = (uVal - knots[j]) / denomJ;
            if (System.Math.Abs(alfi) <= 1e-14 || System.Math.Abs(1.0 - alfj) <= 1e-14)
                return false;

            temp[ii] = (
                (pts[i].H - temp[ii - 1].H * (1.0 - alfi)) / alfi,
                (pts[i].W - temp[ii - 1].W * (1.0 - alfi)) / alfi);
            temp[jj] = (
                (pts[j].H - temp[jj + 1].H * alfj) / (1.0 - alfj),
                (pts[j].W - temp[jj + 1].W * alfj) / (1.0 - alfj));

            i++;
            j--;
            ii++;
            jj--;
        }

        double err;
        if (j < i)
        {
            err = HomogeneousDistance(temp[ii - 1], temp[jj + 1]);
        }
        else
        {
            double denomI = knots[i + degree + 1] - knots[i];
            if (denomI <= 1e-14)
                return false;
            double alfi = (uVal - knots[i]) / denomI;
            var interp = (
                temp[ii + 1].H * alfi + temp[ii - 1].H * (1.0 - alfi),
                temp[ii + 1].W * alfi + temp[ii - 1].W * (1.0 - alfi));
            err = HomogeneousDistance(pts[i], interp);
        }

        if (err > tol)
            return false;

        // Build new control-point array (n - 1 points) replacing pts[first..last] with (last - first) CVs.
        var newPts = new (Vec3 H, double W)[n - 1];
        for (int idx = 0; idx < first; idx++)
            newPts[idx] = pts[idx];

        int writeIdx = first;
        if (j < i)
        {
            for (int k = 1; k < ii - 1; k++)
                newPts[writeIdx++] = temp[k];
            // Average the two coinciding middle points for optimal symmetry.
            newPts[writeIdx++] = (
                (temp[ii - 1].H + temp[jj + 1].H) * 0.5,
                (temp[ii - 1].W + temp[jj + 1].W) * 0.5);
            for (int k = jj + 2; k <= last - off; k++)
                newPts[writeIdx++] = temp[k];
        }
        else
        {
            for (int k = 1; k <= ii - 1; k++)
                newPts[writeIdx++] = temp[k];
            for (int k = jj + 1; k <= last - off; k++)
                newPts[writeIdx++] = temp[k];
        }

        for (int idx = last + 1; idx < n; idx++)
            newPts[writeIdx++] = pts[idx];

        // Remove one copy of knot at index r.
        var newKnots = new double[knots.Length - 1];
        for (int idx = 0; idx < r; idx++) newKnots[idx] = knots[idx];
        for (int idx = r + 1; idx < knots.Length; idx++) newKnots[idx - 1] = knots[idx];

        pts = newPts;
        knots = newKnots;
        return true;
    }

    private static double HomogeneousDistance((Vec3 H, double W) a, (Vec3 H, double W) b)
    {
        double dh = Vec3.Distance(a.H, b.H);
        double dw = System.Math.Abs(a.W - b.W);
        return System.Math.Sqrt(dh * dh + dw * dw);
    }

    private static double ComputeHomogeneousScaleTolerance((Vec3 H, double W)[] pts)
    {
        double maxMag = 1.0;
        for (int i = 0; i < pts.Length; i++)
        {
            double mag = pts[i].H.Length + System.Math.Abs(pts[i].W);
            if (mag > maxMag) maxMag = mag;
        }
        return maxMag * 1e-7;
    }

    private static int CountKnotMultiplicity(double[] knots, double uBar, double tol)
    {
        int count = 0;
        for (int i = 0; i < knots.Length; i++)
        {
            if (System.Math.Abs(knots[i] - uBar) <= tol)
                count++;
        }
        return count;
    }

    /// <summary>
    /// Splits a B-Spline surface losslessly along U at the sorted strictly-interior parameters `splitParams`,
    /// re-normalizing each sub-surface's U knot vector to [0, 1].
    /// </summary>
    public static List<BSplineSurfaceData> SplitSurfaceU(BSplineSurfaceData surf, IReadOnlyList<double> splitParams)
    {
        var valid = new List<double>();
        double uMin = surf.UKnots[surf.UDegree];
        double uMax = surf.UKnots[surf.UCount];
        foreach (double rawU in splitParams)
        {
            // Snap near-knot split parameters to existing interior knots within 1e-5 to prevent
            // multiplicity mismatch or microscopic sliver spans.
            double u = rawU;
            for (int ki = surf.UDegree + 1; ki < surf.UCount; ki++)
            {
                if (System.Math.Abs(surf.UKnots[ki] - u) <= 1e-5)
                {
                    u = surf.UKnots[ki];
                    break;
                }
            }

            if (u > uMin + 1e-6 && u < uMax - 1e-6)
                valid.Add(u);
        }
        valid.Sort();

        if (valid.Count == 0)
            return new List<BSplineSurfaceData> { surf };

        // Deduplicate near-identical split parameters.
        var unique = new List<double> { valid[0] };
        for (int i = 1; i < valid.Count; i++)
        {
            if (valid[i] - unique[^1] > 1e-5)
                unique.Add(valid[i]);
        }

        // Insert each split knot until its multiplicity reaches UDegree.
        BSplineSurfaceData work = surf;
        int p = work.UDegree;
        foreach (double uBar in unique)
        {
            int mult = CountKnotMultiplicity(work.UKnots, uBar);
            for (int r = mult; r < p; r++)
                work = InsertKnotU(work, uBar);
        }

        // Extract sub-surfaces between consecutive split boundaries [0, u1], [u1, u2], ..., [um, 1].
        var boundaries = new List<double> { uMin };
        boundaries.AddRange(unique);
        boundaries.Add(uMax);

        var patches = new List<BSplineSurfaceData>(boundaries.Count - 1);
        int vCount = work.VCount;

        for (int seg = 0; seg < boundaries.Count - 1; seg++)
        {
            double t0 = boundaries[seg];
            double t1 = boundaries[seg + 1];
            double spanLen = t1 - t0;
            if (spanLen <= 1e-9) continue;

            // Find first knot index equal to t0 (for seg==0 this is 0; for seg>0 it's mStart0 so ctrlStart = mStart0 - 1).
            int ctrlStart = seg == 0 ? 0 : FirstKnotIndex(work.UKnots, t0) - 1;
            int ctrlEnd = seg == boundaries.Count - 2
                ? work.UCount - 1
                : FirstKnotIndex(work.UKnots, t1) - 1;

            int subCount = ctrlEnd - ctrlStart + 1;
            if (subCount <= p) continue;

            var subCps = new Vec3[subCount, vCount];
            var subWeights = work.IsRational ? new double[subCount, vCount] : null;
            for (int i = 0; i < subCount; i++)
                for (int j = 0; j < vCount; j++)
                {
                    subCps[i, j] = work.ControlPoints[ctrlStart + i, j];
                    if (subWeights != null && work.Weights != null)
                        subWeights[i, j] = work.Weights[ctrlStart + i, j];
                }

            // Build normalized clamped knot vector on [0, 1] for this sub-patch.
            var subKnots = new double[subCount + p + 1];
            for (int i = 0; i <= p; i++) subKnots[i] = 0.0;

            int interiorCount = subCount - p - 1;
            int knotStartIdx = seg == 0 ? p + 1 : FirstKnotIndex(work.UKnots, t0) + p;
            for (int i = 0; i < interiorCount; i++)
            {
                double rawK = work.UKnots[knotStartIdx + i];
                subKnots[p + 1 + i] = System.Math.Clamp((rawK - t0) / spanLen, 0.0, 1.0);
            }

            for (int i = subCount; i < subKnots.Length; i++) subKnots[i] = 1.0;

            patches.Add(new BSplineSurfaceData
            {
                UDegree = p,
                VDegree = work.VDegree,
                UKnots = subKnots,
                VKnots = (double[])work.VKnots.Clone(),
                ControlPoints = subCps,
                Weights = subWeights
            });
        }

        return patches.Count > 0 ? patches : new List<BSplineSurfaceData> { surf };
    }

    /// <summary>
    /// Losslessly decomposes a multi-span B-Spline surface along U into single-span Bezier patches.
    /// </summary>
    public static List<BSplineSurfaceData> DecomposeSurfaceUToBezier(BSplineSurfaceData surf)
    {
        if (surf.USpans <= 1)
            return new List<BSplineSurfaceData> { surf };

        var interiorKnots = new List<double>();
        double uMin = surf.UKnots[surf.UDegree];
        double uMax = surf.UKnots[surf.UCount];
        for (int i = surf.UDegree + 1; i < surf.UCount; i++)
        {
            double k = surf.UKnots[i];
            if (k > uMin + 1e-6 && k < uMax - 1e-6 &&
                (interiorKnots.Count == 0 || System.Math.Abs(k - interiorKnots[^1]) > 1e-6))
            {
                interiorKnots.Add(k);
            }
        }

        return SplitSurfaceU(surf, interiorKnots);
    }

    /// <summary>
    /// Splits a B-Spline surface losslessly along V at the sorted strictly-interior parameters `splitParams`,
    /// re-normalizing each sub-surface's V knot vector to [0, 1].
    /// </summary>
    public static List<BSplineSurfaceData> SplitSurfaceV(BSplineSurfaceData surf, IReadOnlyList<double> splitParams)
    {
        var valid = new List<double>();
        double vMin = surf.VKnots[surf.VDegree];
        double vMax = surf.VKnots[surf.VCount];
        foreach (double rawV in splitParams)
        {
            double v = rawV;
            for (int ki = surf.VDegree + 1; ki < surf.VCount; ki++)
            {
                if (System.Math.Abs(surf.VKnots[ki] - v) <= 1e-5)
                {
                    v = surf.VKnots[ki];
                    break;
                }
            }

            if (v > vMin + 1e-6 && v < vMax - 1e-6)
                valid.Add(v);
        }
        valid.Sort();

        if (valid.Count == 0)
            return new List<BSplineSurfaceData> { surf };

        var unique = new List<double> { valid[0] };
        for (int i = 1; i < valid.Count; i++)
        {
            if (valid[i] - unique[^1] > 1e-5)
                unique.Add(valid[i]);
        }

        BSplineSurfaceData work = surf;
        int q = work.VDegree;
        foreach (double vBar in unique)
        {
            int mult = CountKnotMultiplicity(work.VKnots, vBar);
            for (int r = mult; r < q; r++)
                work = InsertKnotV(work, vBar);
        }

        var boundaries = new List<double> { vMin };
        boundaries.AddRange(unique);
        boundaries.Add(vMax);

        var patches = new List<BSplineSurfaceData>(boundaries.Count - 1);
        int uCount = work.UCount;

        for (int seg = 0; seg < boundaries.Count - 1; seg++)
        {
            double t0 = boundaries[seg];
            double t1 = boundaries[seg + 1];
            double spanLen = t1 - t0;
            if (spanLen <= 1e-9) continue;

            int ctrlStart = seg == 0 ? 0 : FirstKnotIndex(work.VKnots, t0) - 1;
            int ctrlEnd = seg == boundaries.Count - 2
                ? work.VCount - 1
                : FirstKnotIndex(work.VKnots, t1) - 1;

            int subCount = ctrlEnd - ctrlStart + 1;
            if (subCount <= q) continue;

            var subCps = new Vec3[uCount, subCount];
            var subWeights = work.IsRational ? new double[uCount, subCount] : null;
            for (int i = 0; i < uCount; i++)
                for (int j = 0; j < subCount; j++)
                {
                    subCps[i, j] = work.ControlPoints[i, ctrlStart + j];
                    if (subWeights != null && work.Weights != null)
                        subWeights[i, j] = work.Weights[i, ctrlStart + j];
                }

            var subKnots = new double[subCount + q + 1];
            for (int j = 0; j <= q; j++) subKnots[j] = 0.0;

            int interiorCount = subCount - q - 1;
            int knotStartIdx = seg == 0 ? q + 1 : FirstKnotIndex(work.VKnots, t0) + q;
            for (int j = 0; j < interiorCount; j++)
            {
                double rawK = work.VKnots[knotStartIdx + j];
                subKnots[q + 1 + j] = System.Math.Clamp((rawK - t0) / spanLen, 0.0, 1.0);
            }

            for (int j = subCount; j < subKnots.Length; j++) subKnots[j] = 1.0;

            patches.Add(new BSplineSurfaceData
            {
                UDegree = work.UDegree,
                VDegree = q,
                UKnots = (double[])work.UKnots.Clone(),
                VKnots = subKnots,
                ControlPoints = subCps,
                Weights = subWeights
            });
        }

        return patches.Count > 0 ? patches : new List<BSplineSurfaceData> { surf };
    }

    /// <summary>
    /// Losslessly decomposes a multi-span B-Spline surface along V into single-span V Bezier patches.
    /// </summary>
    public static List<BSplineSurfaceData> DecomposeSurfaceVToBezier(BSplineSurfaceData surf)
    {
        if (surf.VSpans <= 1)
            return new List<BSplineSurfaceData> { surf };

        var interiorKnots = new List<double>();
        double vMin = surf.VKnots[surf.VDegree];
        double vMax = surf.VKnots[surf.VCount];
        for (int j = surf.VDegree + 1; j < surf.VCount; j++)
        {
            double k = surf.VKnots[j];
            if (k > vMin + 1e-6 && k < vMax - 1e-6 &&
                (interiorKnots.Count == 0 || System.Math.Abs(k - interiorKnots[^1]) > 1e-6))
            {
                interiorKnots.Add(k);
            }
        }

        return SplitSurfaceV(surf, interiorKnots);
    }

    /// <summary>
    /// Losslessly decomposes a B-Spline surface along both U and V into strict 1x1 single-span Bezier patches.
    /// Has zero V overhead when <see cref="BSplineSurfaceData.VSpans"/> is already 1.
    /// </summary>
    public static List<BSplineSurfaceData> DecomposeSurfaceUVToBezier(BSplineSurfaceData surf)
    {
        var uPatches = DecomposeSurfaceUToBezier(surf);
        if (surf.VSpans <= 1)
            return uPatches;

        var result = new List<BSplineSurfaceData>(uPatches.Count * surf.VSpans);
        foreach (var uPatch in uPatches)
            result.AddRange(DecomposeSurfaceVToBezier(uPatch));
        return result;
    }

    /// <summary>
    /// Fits a pinned-end clamped B-Spline curve using Iteratively Reweighted Least Squares (IRLS)
    /// to minimize peak Euclidean (L-infinity) deviation while monotonically guarding against any degradation.
    /// </summary>
    public static Vec3[] FitCurvePinnedEndsIrls(
        double[] parameters,
        Vec3[] targetPoints,
        int degree,
        double[] knots,
        double fairingWeight = 0.0,
        double autoD3Weight = 0.0,
        Vec3? startSurfaceNormal = null,
        Vec3? endSurfaceNormal = null,
        int maxIterations = 4)
    {
        bool useTangentPlanes = fairingWeight == 0.0 && (startSurfaceNormal.HasValue || endSurfaceNormal.HasValue);

        Vec3[] SolveWeighted(double[]? weights) => useTangentPlanes
            ? FitCurvePinnedEndsWithTangentPlanesWeighted(
                parameters, targetPoints, weights, degree, knots, startSurfaceNormal, endSurfaceNormal, autoD3Weight)
            : FitCurvePinnedEndsWeighted(
                parameters, targetPoints, weights, degree, knots, fairingWeight, autoD3Weight);

        Vec3[] bestCtrl = SolveWeighted(null);
        int nCtrl = knots.Length - degree - 1;
        int n = parameters.Length;
        if (maxIterations <= 0 || nCtrl <= 2 || n <= nCtrl)
            return bestCtrl;

        var errs = new double[n];
        double EvaluateMaxError(Vec3[] ctrl)
        {
            var curve = new BSplineCurveData { Degree = degree, Knots = knots, ControlPoints = ctrl };
            double maxE = 0.0;
            for (int s = 0; s < n; s++)
            {
                EvaluateCurve(curve, parameters[s], out Vec3 p, out _, out _, out _);
                double e = Vec3.Distance(p, targetPoints[s]);
                errs[s] = e;
                if (e > maxE) maxE = e;
            }
            return maxE;
        }

        double bestMaxErr = EvaluateMaxError(bestCtrl);
        if (bestMaxErr <= 1e-6)
            return bestCtrl;

        var weights = new double[n];
        for (int s = 0; s < n; s++)
            weights[s] = 1.0;

        const double alpha = 0.75;
        const double maxWeightRatio = 50.0;

        for (int iter = 0; iter < maxIterations; iter++)
        {
            double minW = double.MaxValue;
            double invMax = 1.0 / System.Math.Max(bestMaxErr, 1e-12);
            for (int s = 0; s < n; s++)
            {
                double ratio = System.Math.Max(errs[s] * invMax, 0.05);
                weights[s] *= System.Math.Pow(ratio, alpha);
                if (weights[s] < minW) minW = weights[s];
            }

            // Clamp dynamic range to [1, 50] for numerical conditioning, then normalize mean weight to 1.0.
            double invMin = 1.0 / System.Math.Max(minW, 1e-12);
            double sumW = 0.0;
            for (int s = 0; s < n; s++)
            {
                double w = System.Math.Clamp(weights[s] * invMin, 1.0, maxWeightRatio);
                weights[s] = w;
                sumW += w;
            }
            double meanScale = n / System.Math.Max(sumW, 1e-12);
            for (int s = 0; s < n; s++)
                weights[s] *= meanScale;

            Vec3[] candCtrl = SolveWeighted(weights);
            double candMaxErr = EvaluateMaxError(candCtrl);

            if (candMaxErr < bestMaxErr * (1.0 - 1e-4))
            {
                bestMaxErr = candMaxErr;
                bestCtrl = candCtrl;
                if (bestMaxErr <= 1e-6)
                    break;
            }
            else
            {
                // Re-populate errs from bestCtrl before next damping step or stop early.
                break;
            }
        }

        return bestCtrl;
    }

    private static int CountKnotMultiplicity(double[] knots, double uBar)
    {
        int count = 0;
        for (int i = 0; i < knots.Length; i++)
        {
            if (System.Math.Abs(knots[i] - uBar) <= 1e-7)
                count++;
        }
        return count;
    }

    private static int FirstKnotIndex(double[] knots, double uBar)
    {
        for (int i = 0; i < knots.Length; i++)
        {
            if (System.Math.Abs(knots[i] - uBar) <= 1e-7)
                return i;
        }
        return 0;
    }
}
