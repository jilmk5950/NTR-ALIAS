using System;
using System.Collections.Generic;

namespace FreeformBlend.Core.Draft;

/// <summary>
/// Evaluates variable multi-station Draft Length and Angle profiles along global normalized arc-length u in [0, 1]
/// using Fritsch-Carlson monotone-preserving cubic Hermite (PCHIP) interpolation to prevent overshoot.
/// </summary>
public static class DraftVariableEvaluator
{
    public const double MinPositiveLength = 1e-4;

    /// <summary>
    /// Evaluates a scalar PCHIP profile from unsorted station pairs (U, Value).
    /// Flat-extends beyond the first/last station U and guarantees monotonicity on every interval.
    /// </summary>
    public static double EvaluateScalarPchip(
        IReadOnlyList<(double U, double Value)> rawPoints,
        double fallbackValue,
        double u)
    {
        if (rawPoints is null || rawPoints.Count == 0)
            return fallbackValue;

        double t = System.Math.Clamp(u, 0.0, 1.0);
        var sorted = new List<(double U, double Value)>(rawPoints.Count);
        for (int i = 0; i < rawPoints.Count; i++)
        {
            var pt = rawPoints[i];
            if (!double.IsFinite(pt.U) || !double.IsFinite(pt.Value))
                continue;
            sorted.Add((System.Math.Clamp(pt.U, 0.0, 1.0), pt.Value));
        }

        if (sorted.Count == 0)
            return fallbackValue;

        sorted.Sort(static (a, b) => a.U.CompareTo(b.U));

        // Deduplicate nearly coincident U parameters by averaging their values.
        var unique = new List<(double U, double Value)>(sorted.Count);
        int idx = 0;
        while (idx < sorted.Count)
        {
            double uSum = sorted[idx].U;
            double vSum = sorted[idx].Value;
            int cnt = 1;
            idx++;
            while (idx < sorted.Count && sorted[idx].U - (uSum / cnt) <= 1e-6)
            {
                uSum += sorted[idx].U;
                vSum += sorted[idx].Value;
                cnt++;
                idx++;
            }
            unique.Add((uSum / cnt, vSum / cnt));
        }

        int n = unique.Count;
        if (n == 1)
            return unique[0].Value;
        if (t <= unique[0].U)
            return unique[0].Value;
        if (t >= unique[n - 1].U)
            return unique[n - 1].Value;

        if (n == 2)
        {
            double frac = (t - unique[0].U) / System.Math.Max(unique[1].U - unique[0].U, 1e-12);
            return unique[0].Value + frac * (unique[1].Value - unique[0].Value);
        }

        var x = new double[n];
        var y = new double[n];
        for (int i = 0; i < n; i++)
        {
            x[i] = unique[i].U;
            y[i] = unique[i].Value;
        }

        var h = new double[n - 1];
        var delta = new double[n - 1];
        for (int i = 0; i < n - 1; i++)
        {
            h[i] = System.Math.Max(x[i + 1] - x[i], 1e-12);
            delta[i] = (y[i + 1] - y[i]) / h[i];
        }

        var m = new double[n];
        for (int i = 1; i < n - 1; i++)
        {
            if (delta[i - 1] * delta[i] <= 0.0)
            {
                m[i] = 0.0;
            }
            else
            {
                double w1 = 2.0 * h[i] + h[i - 1];
                double w2 = h[i] + 2.0 * h[i - 1];
                m[i] = (w1 + w2) / (w1 / delta[i - 1] + w2 / delta[i]);
            }
        }

        m[0] = ComputeEndpointSlope(h[0], h[1], delta[0], delta[1]);
        m[n - 1] = ComputeEndpointSlope(h[n - 2], h[n - 3], delta[n - 2], delta[n - 3]);

        int seg = n - 2;
        for (int k = 0; k < n - 1; k++)
        {
            if (t <= x[k + 1])
            {
                seg = k;
                break;
            }
        }

        double hSeg = h[seg];
        double s = (t - x[seg]) / hSeg;
        double s2 = s * s;
        double s3 = s2 * s;
        double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
        double h10 = s3 - 2.0 * s2 + s;
        double h01 = -2.0 * s3 + 3.0 * s2;
        double h11 = s3 - s2;

        return h00 * y[seg] + h10 * hSeg * m[seg] + h01 * y[seg + 1] + h11 * hSeg * m[seg + 1];
    }

    /// <summary>
    /// Evaluates draft length and angle (degrees) at global normalized parameter u in [0, 1].
    /// Returns the constant parameters when VariableDraft is off or has no stations.
    /// </summary>
    public static void EvaluateAtGlobalU(
        DraftParameters parameters,
        double globalU,
        out double length,
        out double angleDegrees)
    {
        ArgumentNullException.ThrowIfNull(parameters);

        if (!parameters.HasActiveVariableStations)
        {
            length = parameters.EffectiveLength;
            angleDegrees = parameters.EffectiveAngleDegrees;
            return;
        }

        var stations = parameters.VariableStations!;
        var lenPts = new (double U, double Value)[stations.Count];
        var angPts = new (double U, double Value)[stations.Count];
        for (int i = 0; i < stations.Count; i++)
        {
            lenPts[i] = (stations[i].ParamU, stations[i].Length);
            angPts[i] = (stations[i].ParamU, stations[i].AngleDegrees);
        }

        double rawLen = EvaluateScalarPchip(lenPts, parameters.EffectiveLength, globalU);
        double rawAng = EvaluateScalarPchip(angPts, parameters.EffectiveAngleDegrees, globalU);
        double maxDeg = parameters.MaxAngleDegrees;

        length = System.Math.Max(MinPositiveLength, rawLen);
        angleDegrees = System.Math.Clamp(rawAng, -maxDeg, maxDeg);
    }

    /// <summary>
    /// Returns a sanitized, U-sorted copy of VariableStations, seeding default [0.0, 1.0] endpoints when empty.
    /// </summary>
    public static List<VariableDraftStation> EnsureDefaultStations(DraftParameters parameters)
    {
        ArgumentNullException.ThrowIfNull(parameters);

        double baseLen = parameters.EffectiveLength;
        double baseAng = parameters.EffectiveAngleDegrees;
        double maxDeg = parameters.MaxAngleDegrees;

        var list = new List<VariableDraftStation>();
        if (parameters.VariableStations is { Count: > 0 } existing)
        {
            foreach (var st in existing)
            {
                if (!double.IsFinite(st.ParamU) || !double.IsFinite(st.Length) || !double.IsFinite(st.AngleDegrees))
                    continue;

                list.Add(new VariableDraftStation(
                    System.Math.Clamp(st.ParamU, 0.0, 1.0),
                    System.Math.Max(MinPositiveLength, st.Length),
                    System.Math.Clamp(st.AngleDegrees, -maxDeg, maxDeg)));
            }
        }

        if (list.Count == 0)
        {
            list.Add(new VariableDraftStation(0.0, baseLen, baseAng));
            list.Add(new VariableDraftStation(1.0, baseLen, baseAng));
        }
        else if (list.Count == 1)
        {
            var only = list[0];
            if (only.ParamU <= 0.5)
                list.Add(new VariableDraftStation(1.0, only.Length, only.AngleDegrees));
            else
                list.Insert(0, new VariableDraftStation(0.0, only.Length, only.AngleDegrees));
        }

        list.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));
        return list;
    }

    private static double ComputeEndpointSlope(double h0, double h1, double d0, double d1)
    {
        double m = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
        if (System.Math.Sign(m) != System.Math.Sign(d0))
            return 0.0;
        if (System.Math.Sign(d0) != System.Math.Sign(d1) && System.Math.Abs(m) > 3.0 * System.Math.Abs(d0))
            return 3.0 * d0;
        return m;
    }
}
