using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Draft;

/// <summary>
/// Computes unit ruling directions along a sampled edge/curve for Normal and Draft modes.
/// </summary>
public static class DraftFrameBuilder
{
    private const double DegToRad = System.Math.PI / 180.0;

    /// <summary>
    /// Resolves an <see cref="AlignVectorSpec"/> into a unit 3D pull direction.
    /// </summary>
    public static Vec3 ResolvePullVector(AlignVectorSpec spec)
    {
        return spec.Mode switch
        {
            AlignVectorMode.X => Vec3.XAxis,
            AlignVectorMode.Y => Vec3.YAxis,
            AlignVectorMode.Z => Vec3.ZAxis,
            AlignVectorMode.Picked => spec.CustomDirection.UnitizeOrDefault(Vec3.ZAxis),
            AlignVectorMode.View => spec.SavedViewDirection.TryUnitize(out var viewDir)
                ? viewDir
                : spec.CustomDirection.UnitizeOrDefault(Vec3.ZAxis),
            AlignVectorMode.Normal => spec.CustomDirection.UnitizeOrDefault(Vec3.ZAxis),
            _ => Vec3.ZAxis
        };
    }

    /// <summary>
    /// Computes unit ruling directions d_i for every sample along a sub-chain.
    /// </summary>
    /// <param name="samples">Ordered curve/edge samples along U in [0, 1].</param>
    /// <param name="parameters">Draft parameters (type, angle mode, angle, flip flags).</param>
    /// <param name="resolvedPullVector">Unit pull vector used in Draft mode (and as fallback).</param>
    /// <param name="secondSide">When true, generates the opposite side for DoubleSided flanges.</param>
    /// <param name="hasSteepSlopeWarning">Set true when TrueMoldDraft encounters a slope steeper than 90° - |angle|.</param>
    public static Vec3[] ComputeDirections(
        IReadOnlyList<EdgeSample> samples,
        DraftParameters parameters,
        Vec3 resolvedPullVector,
        bool secondSide,
        out bool hasSteepSlopeWarning)
    {
        return ComputeDirections(samples, parameters, resolvedPullVector, secondSide, null, out hasSteepSlopeWarning);
    }

    /// <summary>
    /// Computes unit ruling directions d_i with optional per-sample angle overrides (degrees) for variable draft.
    /// </summary>
    public static Vec3[] ComputeDirections(
        IReadOnlyList<EdgeSample> samples,
        DraftParameters parameters,
        Vec3 resolvedPullVector,
        bool secondSide,
        IReadOnlyList<double>? perSampleAngleDegrees,
        out bool hasSteepSlopeWarning)
    {
        ArgumentNullException.ThrowIfNull(samples);
        ArgumentNullException.ThrowIfNull(parameters);

        hasSteepSlopeWarning = false;
        int count = samples.Count;
        var directions = new Vec3[count];
        if (count == 0)
            return directions;

        Vec3 unitPull = resolvedPullVector.UnitizeOrDefault(Vec3.ZAxis);
        double defaultThetaRad = parameters.EffectiveAngleDegrees * DegToRad;
        double maxDeg = parameters.MaxAngleDegrees;

        if (parameters.Type == DraftType.Normal)
        {
            ComputeNormalDirections(samples, parameters, unitPull, defaultThetaRad, maxDeg, perSampleAngleDegrees, directions);
        }
        else
        {
            ComputeDraftDirections(samples, parameters, unitPull, defaultThetaRad, maxDeg, perSampleAngleDegrees, directions, out hasSteepSlopeWarning);
        }

        // Double-sided flanges extend strictly collinearly in the opposite direction (-d) so both sides
        // share the exact same draft/flange plane with zero V-kink across the base curve.
        if (secondSide)
        {
            for (int i = 0; i < count; i++)
                directions[i] = -directions[i];
        }

        return directions;
    }

    private static void ComputeNormalDirections(
        IReadOnlyList<EdgeSample> samples,
        DraftParameters parameters,
        Vec3 fallbackNormal,
        double defaultThetaRad,
        double maxDeg,
        IReadOnlyList<double>? perSampleAngleDegrees,
        Vec3[] directions)
    {
        double angleSign = parameters.FlipAngle ? -1.0 : 1.0;

        Vec3 prevNormal = fallbackNormal;
        Vec3 prevCross = Vec3.Zero;
        bool hasPrevCross = false;

        for (int i = 0; i < samples.Count; i++)
        {
            double thetaRad = (perSampleAngleDegrees is not null && i < perSampleAngleDegrees.Count)
                ? System.Math.Clamp(perSampleAngleDegrees[i], -maxDeg, maxDeg) * DegToRad
                : defaultThetaRad;
            double cosTheta = System.Math.Cos(thetaRad);
            double sinTheta = System.Math.Sin(thetaRad);

            EdgeSample s = samples[i];
            Vec3 nBase;
            if (s.HasSurface && s.SurfaceNormal.TryUnitize(out var sn))
            {
                nBase = parameters.FlipDirection ? -sn : sn;
                prevNormal = nBase;
            }
            else
            {
                nBase = prevNormal;
            }

            Vec3 t = s.EdgeTangent.UnitizeOrDefault(Vec3.XAxis);
            Vec3 rawCross = Vec3.Cross(t, nBase);
            Vec3 c;
            if (rawCross.TryUnitize(out var unitCross, 1e-8))
            {
                c = unitCross * angleSign;
            }
            else if (hasPrevCross)
            {
                c = prevCross;
            }
            else
            {
                c = ArbitraryPerpendicular(nBase) * angleSign;
            }

            if (hasPrevCross && Vec3.Dot(c, prevCross) < 0.0)
                c = -c;

            prevCross = c;
            hasPrevCross = true;

            directions[i] = (nBase * cosTheta + c * sinTheta).UnitizeOrDefault(nBase);
        }
    }

    private static void ComputeDraftDirections(
        IReadOnlyList<EdgeSample> samples,
        DraftParameters parameters,
        Vec3 unitPull,
        double defaultThetaRad,
        double maxDeg,
        IReadOnlyList<double>? perSampleAngleDegrees,
        Vec3[] directions,
        out bool hasSteepSlopeWarning)
    {
        hasSteepSlopeWarning = false;

        Vec3 pBase = parameters.FlipDirection ? -unitPull : unitPull;
        double angleSign = parameters.FlipAngle ? -1.0 : 1.0;

        Vec3 prevE2 = Vec3.Zero;
        bool hasPrevE2 = false;

        for (int i = 0; i < samples.Count; i++)
        {
            double thetaRad = (perSampleAngleDegrees is not null && i < perSampleAngleDegrees.Count)
                ? System.Math.Clamp(perSampleAngleDegrees[i], -maxDeg, maxDeg) * DegToRad
                : defaultThetaRad;
            double signedTheta = thetaRad * angleSign;
            double absTheta = System.Math.Abs(signedTheta);
            double sideSign = signedTheta >= 0.0 ? 1.0 : -1.0;
            double cosAbs = System.Math.Cos(absTheta);
            double sinAbs = System.Math.Sin(absTheta);
            double tanAbs = absTheta < 89.999 * DegToRad ? System.Math.Tan(absTheta) : double.PositiveInfinity;

            if (absTheta < 1e-12)
            {
                directions[i] = pBase;
                continue;
            }

            Vec3 t = samples[i].EdgeTangent.UnitizeOrDefault(Vec3.XAxis);
            double cosAlpha = Vec3.Dot(t, pBase);
            Vec3 tHoriz = t - pBase * cosAlpha;
            double sinAlpha = tHoriz.Length;

            if (sinAlpha < 1e-8)
            {
                // Curve tangent is nearly parallel to pull vector: clamp and reuse previous lateral direction.
                hasSteepSlopeWarning = true;
                Vec3 fallbackE2 = hasPrevE2 ? prevE2 : ArbitraryPerpendicular(pBase);
                directions[i] = (pBase * cosAbs + fallbackE2 * (sideSign * sinAbs)).UnitizeOrDefault(pBase);
                continue;
            }

            // Orthonormal horizontal frame (e1, e2) perpendicular to pBase.
            // e2 = e1 x pBase = (t x pBase) / sinAlpha is naturally continuous around closed loops.
            Vec3 e1 = tHoriz / sinAlpha;
            Vec3 e2 = Vec3.Cross(e1, pBase).UnitizeOrDefault(ArbitraryPerpendicular(pBase));
            prevE2 = e2;
            hasPrevE2 = true;

            if (parameters.AngleMode == DraftAngleMode.VectorTilt)
            {
                directions[i] = (pBase * cosAbs + e2 * (sideSign * sinAbs)).UnitizeOrDefault(pBase);
            }
            else
            {
                // Exact developable constant-draft cone envelope:
                //   d_cone = cos(|theta|)*pBase + sin(|theta|)*(cosPhi*e1 + sideSign*sinPhi*e2)
                // where cosPhi = tan(|theta|) * cot(alpha) guarantees |n_s(u,v) . pBase| == sin(|theta|)
                // for ALL v in [0, 1] (zero twist, zero undercut at any extrusion length).
                double cotAlpha = cosAlpha / sinAlpha;
                double rawCosPhi = tanAbs * cotAlpha;

                double cosPhi;
                if (!double.IsFinite(rawCosPhi) || System.Math.Abs(rawCosPhi) >= 0.999)
                {
                    hasSteepSlopeWarning = true;
                    cosPhi = double.IsFinite(rawCosPhi)
                        ? System.Math.Clamp(rawCosPhi, -0.999, 0.999)
                        : System.Math.CopySign(0.999, cotAlpha);
                }
                else
                {
                    cosPhi = rawCosPhi;
                }

                double sinPhi = System.Math.Sqrt(System.Math.Max(0.0, 1.0 - cosPhi * cosPhi));
                Vec3 h = e1 * cosPhi + e2 * (sideSign * sinPhi);
                directions[i] = (pBase * cosAbs + h * sinAbs).UnitizeOrDefault(pBase);
            }
        }
    }

    /// <summary>
    /// Computes unit Crown arch normals perpendicular to both edge tangent and ruling direction (t_i x d_i),
    /// maintaining continuous orientation along smooth curves and closed loops.
    /// </summary>
    public static Vec3[] ComputeCrownNormals(
        IReadOnlyList<EdgeSample> samples,
        IReadOnlyList<Vec3> directions,
        bool flipCrown)
    {
        int count = System.Math.Min(samples.Count, directions.Count);
        var normals = new Vec3[count];
        double sign = flipCrown ? -1.0 : 1.0;
        Vec3 prevNormal = Vec3.ZAxis;
        bool hasPrev = false;

        for (int i = 0; i < count; i++)
        {
            Vec3 t = samples[i].EdgeTangent.UnitizeOrDefault(Vec3.XAxis);
            Vec3 d = directions[i].UnitizeOrDefault(Vec3.ZAxis);
            Vec3 raw = Vec3.Cross(t, d);
            Vec3 n;
            if (raw.TryUnitize(out var unitRaw, 1e-8))
            {
                n = unitRaw * sign;
            }
            else if (hasPrev)
            {
                n = prevNormal;
            }
            else
            {
                n = ArbitraryPerpendicular(d) * sign;
            }

            prevNormal = n;
            hasPrev = true;
            normals[i] = n;
        }

        return normals;
    }

    private static Vec3 ArbitraryPerpendicular(Vec3 unitAxis)
    {
        Vec3 refAxis = System.Math.Abs(unitAxis.X) < 0.9 ? Vec3.XAxis : Vec3.YAxis;
        return Vec3.Cross(unitAxis, refAxis).UnitizeOrDefault(Vec3.ZAxis);
    }
}
