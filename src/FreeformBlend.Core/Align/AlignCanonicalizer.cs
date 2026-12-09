using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Metadata recording how an input surface was canonicalized so it can be restored
/// losslessly to its original boundary orientation and knot domains after solving.
/// </summary>
public sealed record CanonicalSurfaceMapping(
    SurfaceBoundarySide BoundarySide,
    bool TransposedUV,
    bool ReversedCross,
    double OriginalUKnotMin,
    double OriginalUKnotMax,
    double OriginalVKnotMin,
    double OriginalVKnotMax);

/// <summary>
/// Transforms any of the four natural boundaries of a clamped B-Spline / NURBS surface into a
/// canonical [0, 1] x [0, 1] surface whose aligned edge sits at v = 0 (u along edge, +v inward),
/// and restores the solved canonical surface back to the original orientation and knot domains.
/// </summary>
public static class AlignCanonicalizer
{
    /// <summary>
    /// Converts <paramref name="input"/> into canonical form with the selected <paramref name="side"/> at v = 0.
    /// Preserves non-uniform knots and optional rational weights losslessly.
    /// </summary>
    public static BSplineSurfaceData ToCanonical(
        BSplineSurfaceData input,
        SurfaceBoundarySide side,
        out CanonicalSurfaceMapping mapping)
    {
        ArgumentNullException.ThrowIfNull(input);

        var normU = BSplineBasis.NormalizeKnots(input.UKnots, input.UDegree, input.UCount, out double origUMin, out double origUMax);
        var normV = BSplineBasis.NormalizeKnots(input.VKnots, input.VDegree, input.VCount, out double origVMin, out double origVMax);

        bool transposed = side == SurfaceBoundarySide.WestUMin || side == SurfaceBoundarySide.EastUMax;
        bool reversedCross = side == SurfaceBoundarySide.NorthVMax || side == SurfaceBoundarySide.EastUMax;

        mapping = new CanonicalSurfaceMapping(
            BoundarySide: side,
            TransposedUV: transposed,
            ReversedCross: reversedCross,
            OriginalUKnotMin: origUMin,
            OriginalUKnotMax: origUMax,
            OriginalVKnotMin: origVMin,
            OriginalVKnotMax: origVMax);

        int alongDeg = transposed ? input.VDegree : input.UDegree;
        int crossDeg = transposed ? input.UDegree : input.VDegree;
        int alongCount = transposed ? input.VCount : input.UCount;
        int crossCount = transposed ? input.UCount : input.VCount;

        double[] alongKnots = transposed ? normV : normU;
        double[] crossKnots = transposed ? normU : normV;
        if (reversedCross)
            crossKnots = BSplineBasis.ReverseNormalizedKnots(crossKnots);

        var cps = new Vec3[alongCount, crossCount];
        var weights = input.IsRational ? new double[alongCount, crossCount] : null;
        var srcWeights = input.Weights;

        for (int a = 0; a < alongCount; a++)
        {
            for (int c = 0; c < crossCount; c++)
            {
                int srcCross = reversedCross ? (crossCount - 1 - c) : c;
                int srcU = transposed ? srcCross : a;
                int srcV = transposed ? a : srcCross;

                cps[a, c] = input.ControlPoints[srcU, srcV];
                if (weights != null && srcWeights != null)
                    weights[a, c] = srcWeights[srcU, srcV];
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = alongDeg,
            VDegree = crossDeg,
            UKnots = alongKnots,
            VKnots = crossKnots,
            ControlPoints = cps,
            Weights = weights
        };
    }

    /// <summary>
    /// Restores a solved canonical surface back to the original (u, v) axis orientation and knot domains.
    /// </summary>
    public static BSplineSurfaceData FromCanonical(
        BSplineSurfaceData canonical,
        CanonicalSurfaceMapping mapping)
    {
        ArgumentNullException.ThrowIfNull(canonical);
        ArgumentNullException.ThrowIfNull(mapping);

        // Normalize first in case solver produced knots with slightly different bounds.
        var alongNorm = BSplineBasis.NormalizeKnots(canonical.UKnots, canonical.UDegree, canonical.UCount, out _, out _);
        var crossNorm = BSplineBasis.NormalizeKnots(canonical.VKnots, canonical.VDegree, canonical.VCount, out _, out _);

        if (mapping.ReversedCross)
            crossNorm = BSplineBasis.ReverseNormalizedKnots(crossNorm);

        int alongCount = canonical.UCount;
        int crossCount = canonical.VCount;
        int outUCount = mapping.TransposedUV ? crossCount : alongCount;
        int outVCount = mapping.TransposedUV ? alongCount : crossCount;
        int outUDeg = mapping.TransposedUV ? canonical.VDegree : canonical.UDegree;
        int outVDeg = mapping.TransposedUV ? canonical.UDegree : canonical.VDegree;

        var outUKnots = BSplineBasis.RemapKnots(
            mapping.TransposedUV ? crossNorm : alongNorm,
            mapping.OriginalUKnotMin,
            mapping.OriginalUKnotMax);
        var outVKnots = BSplineBasis.RemapKnots(
            mapping.TransposedUV ? alongNorm : crossNorm,
            mapping.OriginalVKnotMin,
            mapping.OriginalVKnotMax);

        var outCps = new Vec3[outUCount, outVCount];
        var outWeights = canonical.IsRational ? new double[outUCount, outVCount] : null;
        var srcWeights = canonical.Weights;

        for (int a = 0; a < alongCount; a++)
        {
            for (int c = 0; c < crossCount; c++)
            {
                int dstCross = mapping.ReversedCross ? (crossCount - 1 - c) : c;
                int dstU = mapping.TransposedUV ? dstCross : a;
                int dstV = mapping.TransposedUV ? a : dstCross;

                outCps[dstU, dstV] = canonical.ControlPoints[a, c];
                if (outWeights != null && srcWeights != null)
                    outWeights[dstU, dstV] = srcWeights[a, c];
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = outUDeg,
            VDegree = outVDeg,
            UKnots = outUKnots,
            VKnots = outVKnots,
            ControlPoints = outCps,
            Weights = outWeights
        };
    }
}
