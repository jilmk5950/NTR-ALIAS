using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Bidirectional converter between pure-C# <see cref="BSplineCurveData"/> and Rhino <see cref="NurbsCurve"/>,
/// properly mapping NURBS Book (n + p + 1) &lt;-&gt; openNURBS (n + p - 1) knot conventions,
/// clamping periodic/unclamped curves, and preserving rational weights.
/// </summary>
public static class RhinoCurveBuilder
{
    public static NurbsCurve ToNurbsCurve(BSplineCurveData data)
    {
        ArgumentNullException.ThrowIfNull(data);

        if (data.Degree < 1)
            throw new ArgumentOutOfRangeException(nameof(data), "Curve degree must be at least 1.");

        if (data.Count < data.Degree + 1)
            throw new ArgumentException("Control point count must be at least Degree + 1.", nameof(data));

        int expectedKnotCount = data.Count + data.Degree + 1;
        if (data.Knots.Length != expectedKnotCount)
            throw new ArgumentException(
                $"Expected NURBS Book knot vector length {expectedKnotCount}, got {data.Knots.Length}.",
                nameof(data));

        bool isRational = data.IsRational && data.Weights is not null && data.Weights.Length == data.Count;
        int order = data.Degree + 1;
        var curve = new NurbsCurve(
            dimension: 3,
            rational: isRational,
            order: order,
            pointCount: data.Count);

        try
        {
            // openNURBS omits the first and last superfluous knots from the standard (n + p + 1) vector.
            for (int i = 0; i < curve.Knots.Count; i++)
                curve.Knots[i] = data.Knots[i + 1];

            var weights = data.Weights;
            for (int i = 0; i < data.Count; i++)
            {
                var cp = data.ControlPoints[i];
                if (isRational && weights is not null)
                {
                    double w = weights[i] > 1e-12 ? weights[i] : 1.0;
                    // Euclidean (x, y, z) + weight overload multiplies to homogeneous internally.
                    curve.Points.SetPoint(i, cp.X, cp.Y, cp.Z, w);
                }
                else
                {
                    curve.Points.SetPoint(i, cp.X, cp.Y, cp.Z);
                }
            }

            if (!curve.IsValid)
                throw new InvalidOperationException("Constructed Rhino NurbsCurve is invalid.");

            return curve;
        }
        catch
        {
            curve.Dispose();
            throw;
        }
    }

    /// <summary>
    /// Converts a Rhino <see cref="NurbsCurve"/> (rational or non-rational, open or periodic) into a clamped
    /// pure-Core <see cref="BSplineCurveData"/> with full NURBS Book (n + p + 1) knot vector.
    /// </summary>
    public static BSplineCurveData FromNurbsCurve(NurbsCurve curve)
    {
        ArgumentNullException.ThrowIfNull(curve);

        NurbsCurve work = curve.DuplicateCurve() as NurbsCurve
            ?? throw new InvalidOperationException("Failed to duplicate Rhino NurbsCurve.");

        try
        {
            if (work.IsPeriodic || !work.Knots.IsClampedStart || !work.Knots.IsClampedEnd)
            {
                work.Knots.ClampEnd(CurveEnd.Both);
                if (!work.Knots.IsClampedStart || !work.Knots.IsClampedEnd)
                {
                    using Curve? trimmed = work.Trim(work.Domain);
                    NurbsCurve? clampedNurbs = trimmed?.ToNurbsCurve();
                    if (clampedNurbs is not null)
                    {
                        work.Dispose();
                        work = clampedNurbs;
                    }
                }
            }

            int deg = work.Degree;
            int nCtrl = work.Points.Count;
            int fullKnotLen = nCtrl + deg + 1;
            double[] knots;
            if (work.Knots.Count == fullKnotLen - 2)
            {
                knots = new double[fullKnotLen];
                knots[0] = work.Knots[0];
                for (int i = 0; i < work.Knots.Count; i++)
                    knots[i + 1] = work.Knots[i];
                knots[fullKnotLen - 1] = work.Knots[work.Knots.Count - 1];
            }
            else
            {
                knots = BSplineBasis.CreateClampedUniformKnots(deg, System.Math.Max(1, nCtrl - deg));
            }

            bool isRational = work.IsRational;
            var cps = new Vec3[nCtrl];
            double[]? weights = isRational ? new double[nCtrl] : null;

            for (int i = 0; i < nCtrl; i++)
            {
                if (!work.Points.GetPoint(i, out Point3d pt))
                    pt = work.Points[i].Location;
                cps[i] = new Vec3(pt.X, pt.Y, pt.Z);

                if (weights is not null)
                {
                    double w = work.Points.GetWeight(i);
                    weights[i] = w > 1e-12 ? w : 1.0;
                }
            }

            return new BSplineCurveData
            {
                Degree = deg,
                Knots = knots,
                ControlPoints = cps,
                Weights = weights
            };
        }
        finally
        {
            work.Dispose();
        }
    }
}
