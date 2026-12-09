using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;

namespace FreeformBlend.Core.Analysis;

/// <summary>
/// Evaluates 1D endpoint continuity diagnostics (G0 position, G1 tangent/tangent-plane angle,
/// G2 3D curvature vector / surface normal curvature with Alias normalized metric,
/// G3 singularity-free curvature derivative / surface normal rate, and planarity deviation)
/// for a Freeform Curve Blend.
/// </summary>
public static class CurveContinuityAnalyzer
{
    /// <summary>
    /// Analyzes a solved blend curve against its endpoint constraints and blend parameters.
    /// </summary>
    public static CurveContinuityMetrics Analyze(
        BSplineCurveData curve,
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        CurveBlendParameters parameters,
        Vec3? planarNormal = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(side1);
        ArgumentNullException.ThrowIfNull(side2);
        ArgumentNullException.ThrowIfNull(parameters);

        var raw1 = CurveBlendSolver.ResolveEndpointTarget(side1, side2.Position, parameters.Side1Alignment);
        var raw2 = CurveBlendSolver.ResolveEndpointTarget(side2, side1.Position, parameters.Side2Alignment);

        var effective1 = raw1;
        var effective2 = raw2;
        Vec3? resolvedPlane = planarNormal;
        if (parameters.Planar)
        {
            if (!resolvedPlane.HasValue)
            {
                resolvedPlane = CurveBlendSolver.ComputePlanarNormal(
                    side1, side2, raw1, raw2,
                    (int)parameters.Side1Continuity,
                    (int)parameters.Side2Continuity);
            }

            bool unusedGrazing = false;
            if ((int)parameters.Side1Continuity >= 1)
            {
                effective1 = CurveBlendSolver.ProjectTargetOntoPlane(
                    side1, raw1, side2.Position, resolvedPlane.Value,
                    (int)parameters.Side1Continuity, ref unusedGrazing);
            }
            if ((int)parameters.Side2Continuity >= 1)
            {
                effective2 = CurveBlendSolver.ProjectTargetOntoPlane(
                    side2, raw2, side1.Position, resolvedPlane.Value,
                    (int)parameters.Side2Continuity, ref unusedGrazing);
            }
        }

        return Analyze(curve, side1, side2, parameters, raw1, raw2, effective1, effective2, resolvedPlane);
    }

    internal static CurveContinuityMetrics Analyze(
        BSplineCurveData curve,
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        CurveBlendParameters parameters,
        CurveBlendSolver.ResolvedEndpointTarget raw1,
        CurveBlendSolver.ResolvedEndpointTarget raw2,
        CurveBlendSolver.ResolvedEndpointTarget effective1,
        CurveBlendSolver.ResolvedEndpointTarget effective2,
        Vec3? planarNormal)
    {
        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];

        var m1 = AnalyzeSide(curve, tMin, outwardSign: 1.0, side1, raw1, effective1, parameters.Planar);
        var m2 = AnalyzeSide(curve, tMax, outwardSign: -1.0, side2, raw2, effective2, parameters.Planar);

        double maxPlanarDev = 0.0;
        if (planarNormal.HasValue && planarNormal.Value.TryUnitize(out var nPi) && curve.Count > 0)
        {
            Vec3 origin = curve.ControlPoints[0];
            for (int i = 1; i < curve.Count; i++)
            {
                double dev = System.Math.Abs(Vec3.Dot(curve.ControlPoints[i] - origin, nPi));
                if (dev > maxPlanarDev)
                    maxPlanarDev = dev;
            }
        }

        return new CurveContinuityMetrics
        {
            Side1 = m1,
            Side2 = m2,
            MaxPlanarityDeviation = maxPlanarDev
        };
    }

    private static CurveSideContinuityMetrics AnalyzeSide(
        BSplineCurveData curve,
        double tParam,
        double outwardSign,
        CurveEndpointConstraint side,
        CurveBlendSolver.ResolvedEndpointTarget rawTarget,
        CurveBlendSolver.ResolvedEndpointTarget effectiveTarget,
        bool isPlanar)
    {
        BSplineBasis.EvaluateCurve(curve, tParam, out var p, out var d1, out var d2, out var d3);

        double posErr = Vec3.Distance(p, side.Position);
        Vec3 d1Out = d1 * outwardSign;
        Vec3 d2Out = d2;
        Vec3 d3Out = d3 * outwardSign;

        double tanAngleDeg = 0.0;
        double curvAbsErr = 0.0;
        double curvRelErr = 0.0;
        double curvAliasErr = 0.0;
        double rateErr = 0.0;

        bool isSurfaceBound = rawTarget.IsSurfaceBound && side.HasSurface;

        if (d1Out.TryUnitize(out var unitDep))
        {
            CurveEndpointConstraint.ComputeCurveDifferential(
                d1Out, d2Out, d3Out,
                out _, out var kappaBlend, out var g3Blend);

            if (isSurfaceBound)
            {
                var surf = side.Surface!;
                Vec3 surfN = surf.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);

                // G1: angle to surface tangent plane with 180-degree backward-fold detection.
                double sinAngle = System.Math.Clamp(System.Math.Abs(Vec3.Dot(unitDep, surfN)), 0.0, 1.0);
                tanAngleDeg = System.Math.Asin(sinAngle) * (180.0 / System.Math.PI);
                if (Vec3.Dot(unitDep, effectiveTarget.Tangent) < 0.0)
                    tanAngleDeg = 180.0 - tanAngleDeg;

                // G2: surface normal curvature along projected departure tangent.
                Vec3 tanProj = d1Out.ProjectOntoPlane(surfN).UnitizeOrDefault(effectiveTarget.Tangent);
                double blendKn = Vec3.Dot(kappaBlend, surfN);
                double targetKn = surf.NormalCurvatureAlong(tanProj);

                curvAbsErr = System.Math.Abs(blendKn - targetKn);
                curvRelErr = curvAbsErr / System.Math.Max(System.Math.Abs(targetKn), 1e-4);
                double sumMag = System.Math.Abs(blendKn) + System.Math.Abs(targetKn);
                curvAliasErr = sumMag > 1e-6 ? System.Math.Clamp(curvAbsErr / sumMag, 0.0, 1.0) : 0.0;

                // G3: normal component of singularity-free curvature derivative vs surface normal 3rd derivative.
                if (curve.Degree >= 3)
                {
                    double blendRateN = Vec3.Dot(g3Blend, surfN);
                    double targetRateN = isPlanar && surf.HasThirdOrderPartials
                        ? surf.EvaluateNormalThirdDerivative(tanProj, kappaBlend)
                        : surf.NormalCurvatureRateAlong(tanProj);
                    rateErr = System.Math.Abs(blendRateN - targetRateN);
                }
            }
            else
            {
                // Curve-bound or SurfaceFlow (isoparm-bound): compare full 3D vectors.
                tanAngleDeg = Vec3.AngleDegrees(unitDep, rawTarget.Tangent);

                curvAbsErr = (kappaBlend - rawTarget.Curvature).Length;
                double targetMag = rawTarget.Curvature.Length;
                curvRelErr = curvAbsErr / System.Math.Max(targetMag, 1e-4);
                double sumMag = kappaBlend.Length + targetMag;
                curvAliasErr = sumMag > 1e-6 ? System.Math.Clamp(curvAbsErr / sumMag, 0.0, 1.0) : 0.0;

                if (curve.Degree >= 3)
                {
                    rateErr = (g3Blend - rawTarget.CurvatureDerivPerp).Length;
                }
            }
        }

        return new CurveSideContinuityMetrics
        {
            PositionError = posErr,
            TangentAngleDeg = tanAngleDeg,
            CurvatureAbsoluteError = curvAbsErr,
            CurvatureRelativeError = curvRelErr,
            CurvatureAliasError = curvAliasErr,
            CurvatureRateError = rateErr,
            IsSurfaceBound = isSurfaceBound
        };
    }
}
