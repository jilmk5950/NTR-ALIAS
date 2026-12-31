using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Solver;

/// <summary>
/// Computes per-sample cross-boundary departure directions honoring Alias-style Edge Align modes
/// while remaining strictly inside each parent surface's tangent plane.
/// </summary>
public static class EdgeAligner
{
    private const double MaxTiltRadians = 75.0 * System.Math.PI / 180.0;

    /// <summary>
    /// Computes an array of unit departure directions (one per sample) for one side of the blend,
    /// with optional per-corner angular offsets (in degrees) inside the parent surface tangent plane.
    /// </summary>
    public static Vec3[] ComputeDepartureDirections(
        EdgeBoundaryInput side,
        EdgeBoundaryInput oppositeSide,
        EdgeAlignMode startAlign,
        EdgeAlignMode endAlign,
        Vec3 projectPlaneNormal,
        double startExtraAngleDeg = 0.0,
        double endExtraAngleDeg = 0.0)
    {
        var samples = side.Samples;
        var oppSamples = oppositeSide.Samples;
        int count = samples.Length;
        var dirs = new Vec3[count];

        // Restrict surface UV iso-flow tracking to true untrimmed natural surface edges (UntrimmedStrip != null)
        // across ALL Control modes so interior COS / trimmed curves never leak unrelated surface UV isos.
        bool hasIsoFlow = side.UntrimmedStrip != null
            && samples[0].IsoCrossDirection.HasValue
            && samples[^1].IsoCrossDirection.HasValue;

        double startAngle = ComputeEndTiltAngle(
            samples[0],
            oppSamples[0],
            side.AdjacentStartTangent,
            startAlign,
            projectPlaneNormal,
            allowIsoFlow: hasIsoFlow);

        double endAngle = ComputeEndTiltAngle(
            samples[^1],
            oppSamples[^1],
            side.AdjacentEndTangent,
            endAlign,
            projectPlaneNormal,
            allowIsoFlow: hasIsoFlow);

        double startExtraRad = startExtraAngleDeg * System.Math.PI / 180.0;
        double endExtraRad = endExtraAngleDeg * System.Math.PI / 180.0;

        bool anyDefaultIso = hasIsoFlow && (startAlign == EdgeAlignMode.Default || endAlign == EdgeAlignMode.Default);
        bool bothPerpendicular = startAlign == EdgeAlignMode.Perpendicular && endAlign == EdgeAlignMode.Perpendicular;
        double startIsoRef = hasIsoFlow ? ComputeIsoTiltAngle(samples[0]) : 0.0;
        double endIsoRef = hasIsoFlow ? ComputeIsoTiltAngle(samples[^1]) : 0.0;
        double startChordRef = ComputeChordTiltAngle(samples[0], oppSamples[0]);
        double endChordRef = ComputeChordTiltAngle(samples[^1], oppSamples[^1]);

        for (int i = 0; i < count; i++)
        {
            var s = samples[i];
            if (!s.HasSurface)
            {
                Vec3 chord = oppSamples[i].Position - s.Position;
                dirs[i] = chord.UnitizeOrDefault(s.CrossTangent);
                continue;
            }

            double u = s.NormalizedU;
            double baseTheta;
            if (anyDefaultIso && s.IsoCrossDirection.HasValue)
            {
                // Follow the parent surface's local UV structure line (iso) and smoothly blend any endpoint delta
                // when only one end overrides Default (so the Default end still tracks parent iso cleanly).
                double localIso = ComputeIsoTiltAngle(s);
                double dStart = startAngle - startIsoRef;
                double dEnd = endAngle - endIsoRef;
                baseTheta = localIso + (1.0 - u) * dStart + u * dEnd;
            }
            else if (!bothPerpendicular)
            {
                // All non-iso / non-Default Flow Control modes (Connect, EdgeAlign, Project, COS Default, etc.):
                // follow natural tangent-plane projected chord fan across interior stations and smoothly blend
                // endpoint angle deltas so interior columns never kink on curved edges.
                double localChord = ComputeChordTiltAngle(s, oppSamples[i]);
                double dStart = startAngle - startChordRef;
                double dEnd = endAngle - endChordRef;
                baseTheta = localChord + (1.0 - u) * dStart + u * dEnd;
            }
            else
            {
                // Both ends Perpendicular: strict 90-degree departure (0 deg relative to CrossTangent).
                baseTheta = (1.0 - u) * startAngle + u * endAngle;
            }

            double extraTheta = (1.0 - u) * startExtraRad + u * endExtraRad;
            double theta = System.Math.Clamp(baseTheta + extraTheta, -MaxTiltRadians, MaxTiltRadians);
            Vec3 d = s.CrossTangent * System.Math.Cos(theta) + s.EdgeTangent * System.Math.Sin(theta);
            dirs[i] = d.UnitizeOrDefault(s.CrossTangent);
        }

        return dirs;
    }

    private static double ComputeIsoTiltAngle(EdgeSample sample)
    {
        if (!sample.HasSurface || !sample.IsoCrossDirection.HasValue)
            return 0.0;

        Vec3 proj = sample.IsoCrossDirection.Value.ProjectOntoPlane(sample.SurfaceNormal);
        if (!proj.TryUnitize(out var uIso))
            return 0.0;

        if (Vec3.Dot(uIso, sample.CrossTangent) < 0.0)
            uIso = -uIso;

        double cosT = Vec3.Dot(uIso, sample.CrossTangent);
        double sinT = Vec3.Dot(uIso, sample.EdgeTangent);
        return System.Math.Clamp(System.Math.Atan2(sinT, cosT), -MaxTiltRadians, MaxTiltRadians);
    }

    private static double ComputeChordTiltAngle(EdgeSample sample, EdgeSample oppositeSample)
    {
        if (!sample.HasSurface)
            return 0.0;

        Vec3 chord = oppositeSample.Position - sample.Position;
        Vec3 proj = chord.ProjectOntoPlane(sample.SurfaceNormal);
        if (!proj.TryUnitize(out var uProj) || Vec3.Dot(uProj, sample.CrossTangent) <= 1e-4)
            return 0.0;

        double cosT = Vec3.Dot(uProj, sample.CrossTangent);
        double sinT = Vec3.Dot(uProj, sample.EdgeTangent);
        return System.Math.Clamp(System.Math.Atan2(sinT, cosT), -MaxTiltRadians, MaxTiltRadians);
    }

    /// <summary>
    /// Computes the canonical unit normal of the Connect end plane containing both endpoint positions
    /// (P1 and P2) and aligned with the consistently oriented mean surface normal (falling back to the
    /// sum of outward cross tangents for near-180° U-turn configurations).
    /// Strictly symmetric in (sampleA, sampleB) up to sign.
    /// </summary>
    public static bool TryComputeConnectPlaneNormal(
        EdgeSample sampleA,
        EdgeSample sampleB,
        out Vec3 planeNormal)
    {
        planeNormal = default;
        Vec3 chord = sampleB.Position - sampleA.Position;
        if (!chord.TryUnitize(out var cHat))
            return false;

        if (sampleA.HasSurface && sampleB.HasSurface)
        {
            Vec3 nA = sampleA.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
            Vec3 nB = sampleB.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);

            // Orient both surface normals consistently across the gap/corner (symmetric in A and B).
            double dA = Vec3.Dot(nA, cHat);
            double dB = Vec3.Dot(nB, -cHat);
            if (System.Math.Abs(dA) > 0.15 && System.Math.Abs(dB) > 0.15)
            {
                if (dA * dB < 0.0)
                    nB = -nB;
            }
            else if (Vec3.Dot(nA, nB) < 0.0)
            {
                nB = -nB;
            }

            Vec3 crossNorm = Vec3.Cross(cHat, nA + nB);
            double lenNorm = crossNorm.Length;
            if (lenNorm > 0.15)
            {
                planeNormal = crossNorm / lenNorm;
                return true;
            }

            // Near-180° U-turn fallback where surface normals cancel or align with chord.
            Vec3 crossTan = Vec3.Cross(cHat, sampleA.CrossTangent + sampleB.CrossTangent);
            if (crossTan.TryUnitize(out planeNormal))
                return true;

            if (lenNorm > 1e-6)
            {
                planeNormal = crossNorm / lenNorm;
                return true;
            }

            return false;
        }

        if (sampleA.HasSurface)
            return Vec3.Cross(cHat, sampleA.SurfaceNormal).TryUnitize(out planeNormal);

        if (sampleB.HasSurface)
            return Vec3.Cross(cHat, sampleB.SurfaceNormal).TryUnitize(out planeNormal);

        return false;
    }

    /// <summary>
    /// Resolves an end-cap plane normal for planar Flow Control modes so G2/G3 CVs stay strictly coplanar
    /// with the parent boundary plane rather than bowing inward/outward along the surface normal:
    /// - <see cref="EdgeAlignMode.ConnectEnds"/>: canonical Connect plane containing both endpoints and mean normal.
    /// - <see cref="EdgeAlignMode.Edge"/>: common plane containing both endpoints and adjacent parent outer-edge tangents
    ///   (active whenever the parent outer edges are coplanar within ~5 deg; gracefully returns false on skew edges).
    /// - <see cref="EdgeAlignMode.ProjectX"/> / <c>Y</c> / <c>Z</c> / <c>ProjectVector</c>: exact projection plane normal.
    /// </summary>
    public static bool TryResolveEndPlaneNormal(
        EdgeAlignMode mode,
        EdgeSample sampleA,
        EdgeSample sampleB,
        Vec3? adjacentTangentA,
        Vec3? adjacentTangentB,
        Vec3 customPlaneNormal,
        out Vec3 planeNormal)
    {
        planeNormal = default;
        switch (mode)
        {
            case EdgeAlignMode.ConnectEnds:
                return TryComputeConnectPlaneNormal(sampleA, sampleB, out planeNormal);

            case EdgeAlignMode.Edge:
            {
                Vec3 chord = sampleB.Position - sampleA.Position;
                if (!chord.TryUnitize(out var cHat))
                    return false;

                Vec3 dA = default;
                Vec3 dB = default;
                bool hasA = adjacentTangentA.HasValue && adjacentTangentA.Value.TryUnitize(out dA);
                bool hasB = adjacentTangentB.HasValue && adjacentTangentB.Value.TryUnitize(out dB);
                if (!hasA && !hasB)
                    return false;

                if (hasA && hasB)
                {
                    Vec3 crossA = Vec3.Cross(cHat, dA);
                    Vec3 crossB = Vec3.Cross(cHat, dB);
                    double lenA = crossA.Length;
                    double lenB = crossB.Length;
                    if (lenA <= 0.08 && lenB <= 0.08)
                        return false;

                    Vec3 nCand = lenA >= lenB ? (crossA / lenA) : (crossB / lenB);
                    // Require both parent outer-edge tangents to lie in the same plane within ~5 deg
                    // so skew non-coplanar outer edges keep their natural 3D surface-normal curvature lift.
                    if (System.Math.Abs(Vec3.Dot(nCand, dA)) > 0.09 ||
                        System.Math.Abs(Vec3.Dot(nCand, dB)) > 0.09)
                    {
                        return false;
                    }

                    // Average consistently oriented plane normals for exact A/B symmetry.
                    if (lenA > 0.08 && lenB > 0.08)
                    {
                        Vec3 uA = crossA / lenA;
                        Vec3 uB = crossB / lenB;
                        if (Vec3.Dot(uA, uB) < 0.0) uB = -uB;
                        if ((uA + uB).TryUnitize(out var avgN))
                            nCand = avgN;
                    }

                    planeNormal = nCand;
                    return true;
                }

                // Single-sided surface (e.g. AcceleratedSurface or Surface-to-Curve Blend):
                // align G2/G3 CVs inside the plane spanned by the endpoint chord and the parent outer edge.
                Vec3 dOnly = hasA ? dA : dB;
                Vec3 crossOnly = Vec3.Cross(cHat, dOnly);
                if (crossOnly.Length <= 0.08)
                    return false;

                planeNormal = crossOnly.UnitizeOrDefault(Vec3.ZAxis);
                return true;
            }

            case EdgeAlignMode.ProjectX:
                planeNormal = Vec3.XAxis;
                return true;

            case EdgeAlignMode.ProjectY:
                planeNormal = Vec3.YAxis;
                return true;

            case EdgeAlignMode.ProjectZ:
                planeNormal = Vec3.ZAxis;
                return true;

            case EdgeAlignMode.ProjectVector:
                return customPlaneNormal.TryUnitize(out planeNormal);

            default:
                return false;
        }
    }

    /// <summary>
    /// Computes an in-plane curvature lift vector per unit parent-surface normal height for planar Connect ends:
    /// lies strictly inside the plane defined by <paramref name="planeNormal"/>, is orthogonal to
    /// <paramref name="departureDir"/>, and satisfies <c>Dot(lift, surfaceNormal) == 1</c> so G2/G3 normal
    /// height stays machine-exact while keeping every CV strictly coplanar.
    /// </summary>
    public static bool TryComputePlanarLiftVector(
        Vec3 planeNormal,
        Vec3 departureDir,
        Vec3 surfaceNormal,
        out Vec3 liftPerUnitNormalHeight)
    {
        liftPerUnitNormalHeight = default;

        // Only apply planar lift when departureDir actually lies in the Connect plane (not clamped by MaxTiltRadians).
        if (System.Math.Abs(Vec3.Dot(planeNormal, departureDir)) > 1e-3)
            return false;

        Vec3 uPlane = Vec3.Cross(planeNormal, departureDir);
        if (!uPlane.TryUnitize(out uPlane))
            return false;

        double denom = Vec3.Dot(uPlane, surfaceNormal);
        if (System.Math.Abs(denom) < 0.25)
            return false;

        liftPerUnitNormalHeight = uPlane / denom;
        return true;
    }

    private static double ComputeEndTiltAngle(
        EdgeSample sample,
        EdgeSample oppositeSample,
        Vec3? adjacentSideTangent,
        EdgeAlignMode mode,
        Vec3 customPlaneNormal,
        bool allowIsoFlow = true)
    {
        if (!sample.HasSurface || mode == EdgeAlignMode.Perpendicular)
            return 0.0;

        if (mode == EdgeAlignMode.Default)
            return allowIsoFlow ? ComputeIsoTiltAngle(sample) : ComputeChordTiltAngle(sample, oppositeSample);

        Vec3 rawDir;
        switch (mode)
        {
            case EdgeAlignMode.Edge:
                if (adjacentSideTangent is null || !adjacentSideTangent.Value.TryUnitize(out rawDir))
                    return allowIsoFlow ? ComputeIsoTiltAngle(sample) : ComputeChordTiltAngle(sample, oppositeSample);
                break;

            case EdgeAlignMode.ConnectEnds:
                if (TryComputeConnectPlaneNormal(sample, oppositeSample, out var connectPlaneN) &&
                    TryPlaneIntersectionDirection(connectPlaneN, sample.SurfaceNormal, sample.CrossTangent, out rawDir))
                {
                    break;
                }
                if (!(oppositeSample.Position - sample.Position).TryUnitize(out rawDir))
                    return 0.0;
                break;

            case EdgeAlignMode.Extend:
                // Extend reaches the longer boundary at a clean 90-degree departure angle.
                return 0.0;

            case EdgeAlignMode.ProjectX:
                if (!TryPlaneIntersectionDirection(Vec3.XAxis, sample.SurfaceNormal, sample.CrossTangent, out rawDir))
                    return 0.0;
                break;

            case EdgeAlignMode.ProjectY:
                if (!TryPlaneIntersectionDirection(Vec3.YAxis, sample.SurfaceNormal, sample.CrossTangent, out rawDir))
                    return 0.0;
                break;

            case EdgeAlignMode.ProjectZ:
                if (!TryPlaneIntersectionDirection(Vec3.ZAxis, sample.SurfaceNormal, sample.CrossTangent, out rawDir))
                    return 0.0;
                break;

            case EdgeAlignMode.ProjectVector:
                if (!customPlaneNormal.TryUnitize(out var planeN) ||
                    !TryPlaneIntersectionDirection(planeN, sample.SurfaceNormal, sample.CrossTangent, out rawDir))
                    return 0.0;
                break;

            default:
                return 0.0;
        }

        // Project onto the parent surface tangent plane so G1/G2 continuity is never violated.
        Vec3 projected = rawDir.ProjectOntoPlane(sample.SurfaceNormal);
        if (!projected.TryUnitize(out var unitProj))
            return 0.0;

        // Ensure the aligned direction points outward across the edge (same hemisphere as CrossTangent).
        if (Vec3.Dot(unitProj, sample.CrossTangent) < 0.0)
            unitProj = -unitProj;

        double cosT = Vec3.Dot(unitProj, sample.CrossTangent);
        double sinT = Vec3.Dot(unitProj, sample.EdgeTangent);

        // Reject nearly-collinear adjacent boundary edges (< 15 deg crossing angle, matching MaxTiltRadians = 75 deg)
        // in Edge Align mode, falling back cleanly to Default (Iso or natural chord) instead of shooting CVs sideways.
        if (mode == EdgeAlignMode.Edge && cosT < 0.25881904510252074)
            return allowIsoFlow ? ComputeIsoTiltAngle(sample) : ComputeChordTiltAngle(sample, oppositeSample);

        double angle = System.Math.Atan2(sinT, cosT);

        return System.Math.Clamp(angle, -MaxTiltRadians, MaxTiltRadians);
    }

    private static bool TryPlaneIntersectionDirection(
        Vec3 planeNormal,
        Vec3 surfaceNormal,
        Vec3 referenceOutward,
        out Vec3 direction)
    {
        Vec3 cross = Vec3.Cross(planeNormal, surfaceNormal);
        if (!cross.TryUnitize(out direction))
            return false;

        if (Vec3.Dot(direction, referenceOutward) < 0.0)
            direction = -direction;

        return true;
    }
}
