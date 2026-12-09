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

        double startAngle = ComputeEndTiltAngle(
            samples[0],
            oppSamples[0],
            side.AdjacentStartTangent,
            startAlign,
            projectPlaneNormal);

        double endAngle = ComputeEndTiltAngle(
            samples[^1],
            oppSamples[^1],
            side.AdjacentEndTangent,
            endAlign,
            projectPlaneNormal);

        double startExtraRad = startExtraAngleDeg * System.Math.PI / 180.0;
        double endExtraRad = endExtraAngleDeg * System.Math.PI / 180.0;

        bool anyDefaultIso = startAlign == EdgeAlignMode.Default || endAlign == EdgeAlignMode.Default;
        double startIsoRef = ComputeIsoTiltAngle(samples[0]);
        double endIsoRef = ComputeIsoTiltAngle(samples[^1]);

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
            else
            {
                // Linear blend of tilt angle from start to end avoids S-shaped CV oscillations.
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

    private static double ComputeEndTiltAngle(
        EdgeSample sample,
        EdgeSample oppositeSample,
        Vec3? adjacentSideTangent,
        EdgeAlignMode mode,
        Vec3 customPlaneNormal)
    {
        if (!sample.HasSurface || mode == EdgeAlignMode.Perpendicular)
            return 0.0;

        if (mode == EdgeAlignMode.Default)
            return ComputeIsoTiltAngle(sample);

        Vec3 rawDir;
        switch (mode)
        {
            case EdgeAlignMode.Edge:
                if (adjacentSideTangent is null || !adjacentSideTangent.Value.TryUnitize(out rawDir))
                    return ComputeIsoTiltAngle(sample);
                break;

            case EdgeAlignMode.ConnectEnds:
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

        // Reject nearly-collinear adjacent boundary edges (< 25 deg crossing angle) in Edge Align mode,
        // falling back cleanly to Default (Iso) instead of shooting CVs sideways at +/-75 deg.
        if (mode == EdgeAlignMode.Edge && cosT < 0.42261826174069944)
            return ComputeIsoTiltAngle(sample);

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
