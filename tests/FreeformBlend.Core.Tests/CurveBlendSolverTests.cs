using System;
using System.Collections.Generic;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class CurveBlendSolverTests
{
    #region Analytical Surface & Curve Helpers

    /// <summary>
    /// Evaluates a right circular cylinder S(u, v) = center + R*cos(u)*ax + R*sin(u)*ay + v*az
    /// with outward normal pointing toward the cylinder axis (positive curvature +1/R) when inwardNormal is true.
    /// </summary>
    private static (Vec3 Pos, SurfaceDifferentialFrame Frame) EvaluateCylinder(
        Vec3 center, Vec3 ax, Vec3 ay, Vec3 az,
        double radius, double u, double v,
        Vec3 edgeTangent, Vec3 outwardCross, bool inwardNormal = true)
    {
        double c = System.Math.Cos(u);
        double s = System.Math.Sin(u);

        Vec3 pos = center + ax * (radius * c) + ay * (radius * s) + az * v;
        Vec3 su = ax * (-radius * s) + ay * (radius * c);
        Vec3 sv = az;
        Vec3 suu = ax * (-radius * c) + ay * (-radius * s);
        Vec3 suv = Vec3.Zero;
        Vec3 svv = Vec3.Zero;
        Vec3 suuu = ax * (radius * s) + ay * (-radius * c);
        Vec3 suuv = Vec3.Zero;
        Vec3 suvv = Vec3.Zero;
        Vec3 svvv = Vec3.Zero;

        Vec3 radialOut = ax * c + ay * s;
        Vec3 orientedN = inwardNormal ? -radialOut : radialOut;

        var frame = SurfaceDifferentialFrame.FromPartials(
            su, sv, suu, suv, svv, suuu, suuv, suvv, svvv,
            edgeTangent, outwardCross, orientedN);

        return (pos, frame);
    }

    /// <summary>
    /// Evaluates a 45-degree right circular cone S(u, v) = (v*cos(u), v*sin(u), v), v > 0,
    /// with inward-pointing normal (-cos(u), -sin(u), 1)/sqrt(2).
    /// </summary>
    private static (Vec3 Pos, SurfaceDifferentialFrame Frame) EvaluateCone(
        double u, double v, Vec3 edgeTangent, Vec3 outwardCross)
    {
        double c = System.Math.Cos(u);
        double s = System.Math.Sin(u);

        Vec3 pos = new(v * c, v * s, v);
        Vec3 su = new(-v * s, v * c, 0.0);
        Vec3 sv = new(c, s, 1.0);
        Vec3 suu = new(-v * c, -v * s, 0.0);
        Vec3 suv = new(-s, c, 0.0);
        Vec3 svv = Vec3.Zero;
        Vec3 suuu = new(v * s, -v * c, 0.0);
        Vec3 suuv = new(-c, -s, 0.0);
        Vec3 suvv = Vec3.Zero;
        Vec3 svvv = Vec3.Zero;

        Vec3 orientedN = new Vec3(-c, -s, 1.0).UnitizeOrDefault(Vec3.ZAxis);
        var frame = SurfaceDifferentialFrame.FromPartials(
            su, sv, suu, suv, svv, suuu, suuv, suvv, svvv,
            edgeTangent, outwardCross, orientedN);

        return (pos, frame);
    }

    /// <summary>
    /// Evaluates a cubic-perturbed saddle surface S(u, v) = (u, v, a*u^2 - b*v^2 + c*u^3 + d*u*v^2)
    /// with non-zero principal curvatures of opposite sign and non-zero 3rd-order derivatives.
    /// </summary>
    private static (Vec3 Pos, SurfaceDifferentialFrame Frame) EvaluateCubicSaddle(
        double u, double v, double a, double b, double c, double d,
        Vec3 edgeTangent, Vec3 outwardCross)
    {
        double z = a * u * u - b * v * v + c * u * u * u + d * u * v * v;
        double zu = 2.0 * a * u + 3.0 * c * u * u + d * v * v;
        double zv = -2.0 * b * v + 2.0 * d * u * v;
        double zuu = 2.0 * a + 6.0 * c * u;
        double zuv = 2.0 * d * v;
        double zvv = -2.0 * b + 2.0 * d * u;
        double zuuu = 6.0 * c;
        double zuuv = 0.0;
        double zuvv = 2.0 * d;
        double zvvv = 0.0;

        Vec3 pos = new(u, v, z);
        Vec3 su = new(1.0, 0.0, zu);
        Vec3 sv = new(0.0, 1.0, zv);
        Vec3 suu = new(0.0, 0.0, zuu);
        Vec3 suv = new(0.0, 0.0, zuv);
        Vec3 svv = new(0.0, 0.0, zvv);
        Vec3 suuu = new(0.0, 0.0, zuuu);
        Vec3 suuv = new(0.0, 0.0, zuuv);
        Vec3 suvv = new(0.0, 0.0, zuvv);
        Vec3 svvv = new(0.0, 0.0, zvvv);

        var frame = SurfaceDifferentialFrame.FromPartials(
            su, sv, suu, suv, svv, suuu, suuv, suvv, svvv,
            edgeTangent, outwardCross, orientedNormal: Vec3.ZAxis);

        return (pos, frame);
    }

    private static CurveEndpointConstraint EvaluateHelix(double radius, double pitch, double t, bool flipTangent = false)
    {
        double c = System.Math.Cos(t);
        double s = System.Math.Sin(t);
        Vec3 pos = new(radius * c, radius * s, pitch * t);
        Vec3 d1 = new(-radius * s, radius * c, pitch);
        Vec3 d2 = new(-radius * c, -radius * s, 0.0);
        Vec3 d3 = new(radius * s, -radius * c, 0.0);
        return CurveEndpointConstraint.FromCurveDerivatives(pos, d1, d2, d3, flipTangent: flipTangent);
    }

    private static CurveEndpointConstraint EvaluateTwistedCubic(double t, bool flipTangent = false)
    {
        Vec3 pos = new(t, 0.25 * t * t, 0.08 * t * t * t);
        Vec3 d1 = new(1.0, 0.5 * t, 0.24 * t * t);
        Vec3 d2 = new(0.0, 0.5, 0.48 * t);
        Vec3 d3 = new(0.0, 0.0, 0.48);
        return CurveEndpointConstraint.FromCurveDerivatives(pos, d1, d2, d3, flipTangent: flipTangent);
    }

    private static void AssertAllControlPointsFinite(BSplineCurveData curve)
    {
        Assert.NotNull(curve);
        Assert.NotEmpty(curve.ControlPoints);
        foreach (var cp in curve.ControlPoints)
        {
            Assert.True(cp.IsFinite, $"Non-finite control point encountered: {cp}");
        }
    }

    #endregion

    #region 1. BSplineBasis.EvaluateCurve

    [Fact]
    public void EvaluateCurve_CubicBezier_MatchesExactAnalyticalDerivativesUpToThirdOrder()
    {
        var p0 = new Vec3(0.0, 0.0, 0.0);
        var p1 = new Vec3(1.0, 2.5, -0.5);
        var p2 = new Vec3(3.5, 1.0, 2.0);
        var p3 = new Vec3(5.0, -1.5, 1.0);

        var curve = new BSplineCurveData
        {
            Degree = 3,
            Knots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            ControlPoints = new[] { p0, p1, p2, p3 }
        };

        foreach (double t in new[] { 0.0, 0.37, 0.75, 1.0 })
        {
            double u = 1.0 - t;
            Vec3 expectedP = p0 * (u * u * u) + p1 * (3.0 * u * u * t) + p2 * (3.0 * u * t * t) + p3 * (t * t * t);
            Vec3 expectedD1 = (p1 - p0) * (3.0 * u * u) + (p2 - p1) * (6.0 * u * t) + (p3 - p2) * (3.0 * t * t);
            Vec3 expectedD2 = (p2 - p1 * 2.0 + p0) * (6.0 * u) + (p3 - p2 * 2.0 + p1) * (6.0 * t);
            Vec3 expectedD3 = (p3 - p2 * 3.0 + p1 * 3.0 - p0) * 6.0;

            BSplineBasis.EvaluateCurve(curve, t, out var p, out var d1, out var d2, out var d3);

            Assert.True(Vec3.Distance(p, expectedP) < 1e-12);
            Assert.True(Vec3.Distance(d1, expectedD1) < 1e-12);
            Assert.True(Vec3.Distance(d2, expectedD2) < 1e-12);
            Assert.True(Vec3.Distance(d3, expectedD3) < 1e-12);
        }
    }

    [Fact]
    public void EvaluateCurve_LowDegreeCurves_ReturnZeroForHigherDerivatives()
    {
        var line = new BSplineCurveData
        {
            Degree = 1,
            Knots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            ControlPoints = new[] { new Vec3(1, 2, 3), new Vec3(4, 6, 3) }
        };
        BSplineBasis.EvaluateCurve(line, 0.5, out var p, out var d1, out var d2, out var d3);
        Assert.True(Vec3.Distance(p, new Vec3(2.5, 4.0, 3.0)) < 1e-12);
        Assert.True(Vec3.Distance(d1, new Vec3(3.0, 4.0, 0.0)) < 1e-12);
        Assert.Equal(Vec3.Zero, d2);
        Assert.Equal(Vec3.Zero, d3);

        var quad = new BSplineCurveData
        {
            Degree = 2,
            Knots = BSplineBasis.CreateClampedUniformKnots(2, 1),
            ControlPoints = new[] { Vec3.Zero, new Vec3(1, 2, 0), new Vec3(3, 0, 1) }
        };
        BSplineBasis.EvaluateCurve(quad, 0.4, out _, out _, out var qd2, out var qd3);
        Assert.True(qd2.Length > 1e-3);
        Assert.Equal(Vec3.Zero, qd3);
    }

    #endregion

    #region 2. All 16 (k1, k2) Combinations Matrix

    public static IEnumerable<object[]> AllContinuityCombinations()
    {
        for (int k1 = 0; k1 <= 3; k1++)
        {
            for (int k2 = 0; k2 <= 3; k2++)
            {
                yield return new object[] { (ContinuityOrder)k1, (ContinuityOrder)k2 };
            }
        }
    }

    [Theory]
    [MemberData(nameof(AllContinuityCombinations))]
    public void AllSixteenContinuityCombinations_ExactDegreeCvCountAndEndpointContinuity(
        ContinuityOrder c1, ContinuityOrder c2)
    {
        var side1 = EvaluateTwistedCubic(t: 0.5);
        var side2 = EvaluateTwistedCubic(t: 5.5);

        var parameters = new CurveBlendParameters
        {
            Side1Continuity = c1,
            Side2Continuity = c2,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow,
            BlendControl = CurveBlendControlMode.FormFactor,
            FormFactor = 1.0
        };

        var result = CurveBlendSolver.Solve(side1, side2, parameters);

        int expectedDegree = System.Math.Max(1, (int)c1 + (int)c2 + 1);
        Assert.Equal(expectedDegree, result.EffectiveDegree);
        Assert.Equal(expectedDegree, result.Curve.Degree);
        Assert.Equal(expectedDegree + 1, result.Curve.Count);
        Assert.True(result.Curve.IsSingleSpan);
        Assert.Equal(result.Curve.Count + result.Curve.Degree + 1, result.Curve.Knots.Length);
        AssertAllControlPointsFinite(result.Curve);

        bool expectFormFactor = c1 == c2 && c1 >= ContinuityOrder.G1;
        Assert.Equal(
            expectFormFactor ? CurveBlendControlMode.FormFactor : CurveBlendControlMode.Shape,
            result.EffectiveBlendControl);

        // Verify Side 1 exact continuity up to c1.
        Assert.True(result.Metrics.Side1.PositionError < 1e-12);
        if (c1 >= ContinuityOrder.G1)
            Assert.True(result.Metrics.Side1.TangentAngleDeg < 1e-10, $"S1 G1={result.Metrics.Side1.TangentAngleDeg}");
        if (c1 >= ContinuityOrder.G2)
            Assert.True(result.Metrics.Side1.CurvatureAbsoluteError < 1e-9, $"S1 G2={result.Metrics.Side1.CurvatureAbsoluteError}");
        if (c1 >= ContinuityOrder.G3)
            Assert.True(result.Metrics.Side1.CurvatureRateError < 1e-7, $"S1 G3={result.Metrics.Side1.CurvatureRateError}");

        // Verify Side 2 exact continuity up to c2.
        Assert.True(result.Metrics.Side2.PositionError < 1e-12);
        if (c2 >= ContinuityOrder.G1)
            Assert.True(result.Metrics.Side2.TangentAngleDeg < 1e-10, $"S2 G1={result.Metrics.Side2.TangentAngleDeg}");
        if (c2 >= ContinuityOrder.G2)
            Assert.True(result.Metrics.Side2.CurvatureAbsoluteError < 1e-9, $"S2 G2={result.Metrics.Side2.CurvatureAbsoluteError}");
        if (c2 >= ContinuityOrder.G3)
            Assert.True(result.Metrics.Side2.CurvatureRateError < 1e-7, $"S2 G3={result.Metrics.Side2.CurvatureRateError}");
    }

    #endregion

    #region 3. 3D Curve-to-Curve G0-G3 (Arcs, Helix, Inflection, FlipTangent)

    [Fact]
    public void CurveToCurve_3DCircularArcs_G3AchievesMachinePrecision()
    {
        // Two tilted 3D circular arcs of radii R1 = 8 and R2 = 12 in distinct planes.
        const double r1 = 8.0;
        const double r2 = 12.0;

        Vec3 u1 = new Vec3(1.0, 0.2, 0.1).UnitizeOrDefault(Vec3.XAxis);
        Vec3 v1 = Vec3.Cross(new Vec3(0.0, 0.0, 1.0), u1).UnitizeOrDefault(Vec3.YAxis);
        double a1 = 0.3;
        Vec3 p1 = u1 * (r1 * System.Math.Cos(a1)) + v1 * (r1 * System.Math.Sin(a1));
        Vec3 d11 = u1 * (-r1 * System.Math.Sin(a1)) + v1 * (r1 * System.Math.Cos(a1));
        Vec3 d12 = u1 * (-r1 * System.Math.Cos(a1)) + v1 * (-r1 * System.Math.Sin(a1));
        Vec3 d13 = u1 * (r1 * System.Math.Sin(a1)) + v1 * (-r1 * System.Math.Cos(a1));

        Vec3 u2 = new Vec3(0.1, 1.0, 0.3).UnitizeOrDefault(Vec3.YAxis);
        Vec3 v2 = Vec3.Cross(new Vec3(1.0, 0.0, 0.0), u2).UnitizeOrDefault(Vec3.ZAxis);
        double a2 = 1.1;
        Vec3 offset2 = new(14.0, 6.0, 4.0);
        Vec3 p2 = offset2 + u2 * (r2 * System.Math.Cos(a2)) + v2 * (r2 * System.Math.Sin(a2));
        Vec3 d21 = u2 * (-r2 * System.Math.Sin(a2)) + v2 * (r2 * System.Math.Cos(a2));
        Vec3 d22 = u2 * (-r2 * System.Math.Cos(a2)) + v2 * (-r2 * System.Math.Sin(a2));
        Vec3 d23 = u2 * (r2 * System.Math.Sin(a2)) + v2 * (-r2 * System.Math.Cos(a2));

        var side1 = CurveEndpointConstraint.FromCurveDerivatives(p1, d11, d12, d13);
        var side2 = CurveEndpointConstraint.FromCurveDerivatives(p2, d21, d22, d23);

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow
        });

        Assert.Equal(7, result.EffectiveDegree);
        Assert.True(result.Metrics.Side1.PositionError < 1e-12);
        Assert.True(result.Metrics.Side1.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side1.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side1.CurvatureRateError < 1e-7);

        Assert.True(result.Metrics.Side2.PositionError < 1e-12);
        Assert.True(result.Metrics.Side2.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side2.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side2.CurvatureRateError < 1e-7);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void CurveToCurve_3DHelixWithNonZeroTorsion_G3ExactForForwardAndFlippedTangents(
        bool flip1, bool flip2)
    {
        var side1 = EvaluateHelix(radius: 6.0, pitch: 2.0, t: 0.2, flipTangent: flip1);
        var side2 = EvaluateHelix(radius: 6.0, pitch: 2.0, t: 1.6, flipTangent: flip2);

        // Confirm non-zero torsion component in CurveCurvatureDerivPerp:
        // for a helix, curvature magnitude is constant so dot(d_kappa_perp, n) == 0, while kappa*tau*b != 0.
        Assert.True(side1.CurveCurvatureDerivPerp.Length > 1e-3);

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow
        });

        AssertAllControlPointsFinite(result.Curve);
        Assert.True(result.Metrics.Side1.PositionError < 1e-12);
        Assert.True(result.Metrics.Side1.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side1.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side1.CurvatureRateError < 1e-7);

        Assert.True(result.Metrics.Side2.PositionError < 1e-12);
        Assert.True(result.Metrics.Side2.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side2.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side2.CurvatureRateError < 1e-7);
    }

    [Fact]
    public void CurveToCurve_InflectionPointZeroCurvatureNonZeroRate_G3IsSingularityFree()
    {
        // C1(t) = (t, t^3, 0.5*t^3) at t=0: kappa == 0, d(kappa)/ds_perp == (0, 6, 3) != 0!
        var side1 = CurveEndpointConstraint.FromCurveDerivatives(
            position: Vec3.Zero,
            d1: new Vec3(1.0, 0.0, 0.0),
            d2: Vec3.Zero,
            d3: new Vec3(0.0, 6.0, 3.0));

        // C2(t) = (10 + t, 4 + 0.5*t^3, -t^3) at t=0: another inflection point.
        var side2 = CurveEndpointConstraint.FromCurveDerivatives(
            position: new Vec3(10.0, 4.0, 0.0),
            d1: new Vec3(1.0, 0.0, 0.0),
            d2: Vec3.Zero,
            d3: new Vec3(0.0, 3.0, -6.0));

        Assert.Equal(0.0, side1.CurveCurvature.Length, 12);
        Assert.True(side1.CurveCurvatureDerivPerp.Length > 6.0);

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow
        });

        AssertAllControlPointsFinite(result.Curve);
        Assert.True(result.Metrics.Side1.PositionError < 1e-12);
        Assert.True(result.Metrics.Side1.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side1.CurvatureAbsoluteError < 1e-10);
        Assert.True(result.Metrics.Side1.CurvatureRateError < 1e-7);

        Assert.True(result.Metrics.Side2.PositionError < 1e-12);
        Assert.True(result.Metrics.Side2.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side2.CurvatureAbsoluteError < 1e-10);
        Assert.True(result.Metrics.Side2.CurvatureRateError < 1e-7);
    }

    #endregion

    #region 4. Surface Alignments (Perpendicular, SurfaceFlow, Connect) & Analytical Cone/Cylinder/Saddle

    [Fact]
    public void AnalyticalCone_GeodesicNormalCurvatureAndG3Sign_MatchExactFormulaAndInwardFiniteDifference()
    {
        // Cone S(u, v) = (v cos u, v sin u, v) at u = 0, v = R0 = 5.0.
        const double r0 = 5.0;
        Vec3 eU = new(0.0, 1.0, 0.0);
        Vec3 eV = new Vec3(1.0, 0.0, 1.0).UnitizeOrDefault(Vec3.XAxis);
        // Edge tangent along eU - eV; outward cross at 45 deg: T = (eU + eV)/sqrt(2).
        Vec3 tDiag = (eU + eV).UnitizeOrDefault(Vec3.XAxis);
        Vec3 edgeTan = (eU - eV).UnitizeOrDefault(Vec3.YAxis);

        var (pos, frame) = EvaluateCone(0.0, r0, edgeTan, tDiag);

        // Analytical geodesic values on cone (unrolled plane straight geodesic):
        // kappa_n(0) = 1 / (2 * sqrt(2) * R0)
        // d(kappa_n)/ds (+T, moving away from apex) = -3 / (4 * sqrt(2) * R0^2)
        double expectedKn = 1.0 / (2.0 * System.Math.Sqrt(2.0) * r0);
        double expectedRateOutward = -3.0 / (4.0 * System.Math.Sqrt(2.0) * r0 * r0);

        double actualKn = frame.NormalCurvatureAlong(tDiag);
        double actualRateOutward = frame.NormalCurvatureRateAlong(tDiag);
        double actualRateTowardApex = frame.NormalCurvatureRateAlong(-tDiag);

        Assert.True(System.Math.Abs(actualKn - expectedKn) < 1e-12, $"kn={actualKn}, exp={expectedKn}");
        Assert.True(System.Math.Abs(actualRateOutward - expectedRateOutward) < 1e-12, $"rate={actualRateOutward}, exp={expectedRateOutward}");
        Assert.True(System.Math.Abs(actualRateTowardApex + expectedRateOutward) < 1e-12);

        // Independently verify sign convention against inward geodesic finite difference:
        // lim_{eps->0+} (kappa_n(P) - kappa_n(P - eps*T)) / eps.
        // On unrolled cone plane: rho0 = sqrt(2)*R0, moving inward by -eps along 45 deg line:
        double eps = 1e-5;
        double rho0 = System.Math.Sqrt(2.0) * r0;
        double rhoIn = System.Math.Sqrt((rho0 - eps / System.Math.Sqrt(2.0)) * (rho0 - eps / System.Math.Sqrt(2.0))
                                        + (eps / System.Math.Sqrt(2.0)) * (eps / System.Math.Sqrt(2.0)));
        double knIn = (rho0 * rho0) / (2.0 * rhoIn * rhoIn * rhoIn);
        double fdRate = (actualKn - knIn) / eps;
        Assert.True(System.Math.Abs(actualRateOutward - fdRate) < 1e-6, $"analytic={actualRateOutward}, fd={fdRate}");

        // Now solve a G3 Perpendicular blend from this cone point to a second point along +tDiag.
        var side1 = new CurveEndpointConstraint
        {
            Position = pos,
            CurveTangent = edgeTan,
            Surface = frame
        };
        var side2 = new CurveEndpointConstraint
        {
            Position = pos + tDiag * 8.0 + frame.SurfaceNormal * 1.5,
            CurveTangent = -tDiag
        };

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G1,
            Side1Alignment = CurveAlignMode.Perpendicular,
            Side2Alignment = CurveAlignMode.CurveFlow
        });

        Assert.True(result.Metrics.Side1.IsSurfaceBound);
        Assert.True(result.Metrics.Side1.PositionError < 1e-12);
        Assert.True(result.Metrics.Side1.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side1.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side1.CurvatureRateError < 1e-7);

        // Explicitly confirm the solved blend curve's actual G3 normal derivative has the exact NEGATIVE sign.
        BSplineBasis.EvaluateCurve(result.Curve, 0.0, out _, out var bd1, out var bd2, out var bd3);
        CurveEndpointConstraint.ComputeCurveDifferential(bd1, bd2, bd3, out _, out _, out var bg3);
        double blendNormalRate = Vec3.Dot(bg3, frame.SurfaceNormal);
        Assert.True(blendNormalRate < 0.0, $"Expected negative outward G3 rate on cone, got {blendNormalRate}");
        Assert.True(System.Math.Abs(blendNormalRate - expectedRateOutward) < 1e-8);
    }

    [Theory]
    [InlineData(CurveAlignMode.Perpendicular)]
    [InlineData(CurveAlignMode.SurfaceFlow)]
    [InlineData(CurveAlignMode.Connect)]
    public void SurfaceAlignments_CylinderAndCubicSaddle_AchieveExactG0G1G2G3(CurveAlignMode mode)
    {
        // Side 1 on a cylinder of radius 6; Side 2 on a cubic saddle surface with non-zero 3rd derivatives.
        var (p1, frame1) = EvaluateCylinder(
            center: Vec3.Zero, ax: Vec3.XAxis, ay: Vec3.YAxis, az: Vec3.ZAxis,
            radius: 6.0, u: 0.2, v: 0.0,
            edgeTangent: Vec3.ZAxis,
            outwardCross: new Vec3(-System.Math.Sin(0.2), System.Math.Cos(0.2), 0.0));

        var (p2, frame2) = EvaluateCubicSaddle(
            u: 1.5, v: 0.8, a: 0.06, b: 0.04, c: 0.015, d: -0.02,
            edgeTangent: Vec3.YAxis,
            outwardCross: -Vec3.XAxis);

        // Shift saddle point cleanly into 3D space across a 10-unit gap.
        Vec3 shift = new(8.0, 9.0, 3.0);
        var side1 = new CurveEndpointConstraint
        {
            Position = p1,
            CurveTangent = frame1.EdgeTangent,
            Surface = frame1
        };
        var side2 = new CurveEndpointConstraint
        {
            Position = p2 + shift,
            CurveTangent = frame2.EdgeTangent,
            Surface = frame2
        };

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            Side1Alignment = mode,
            Side2Alignment = mode
        });

        AssertAllControlPointsFinite(result.Curve);
        Assert.Equal(mode != CurveAlignMode.SurfaceFlow, result.Metrics.Side1.IsSurfaceBound);
        Assert.Equal(mode != CurveAlignMode.SurfaceFlow, result.Metrics.Side2.IsSurfaceBound);

        Assert.True(result.Metrics.Side1.PositionError < 1e-12);
        Assert.True(result.Metrics.Side1.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side1.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side1.CurvatureRateError < 1e-7);

        Assert.True(result.Metrics.Side2.PositionError < 1e-12);
        Assert.True(result.Metrics.Side2.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side2.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side2.CurvatureRateError < 1e-7);
    }

    [Fact]
    public void FreeCurve_SurfaceFlowFallsBackToCurveFlow_PerpendicularAndConnectWorkCleanly()
    {
        var side1 = EvaluateTwistedCubic(0.5);
        var side2 = EvaluateTwistedCubic(4.5);

        // SurfaceFlow on free curve -> exact match to CurveFlow.
        var resSurfFlow = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Alignment = CurveAlignMode.SurfaceFlow,
            Side2Alignment = CurveAlignMode.SurfaceFlow
        });
        var resCurveFlow = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow
        });
        for (int i = 0; i < resCurveFlow.Curve.Count; i++)
            Assert.True(Vec3.Distance(resSurfFlow.Curve.ControlPoints[i], resCurveFlow.Curve.ControlPoints[i]) < 1e-12);

        // Free-curve Perpendicular departs orthogonal to CurveTangent.
        var resPerp = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Alignment = CurveAlignMode.Perpendicular,
            Side2Alignment = CurveAlignMode.Perpendicular
        });
        Assert.True(System.Math.Abs(Vec3.Dot(resPerp.Side1DepartureTangent, side1.CurveTangent)) < 1e-12);
        Assert.True(System.Math.Abs(Vec3.Dot(resPerp.Side2DepartureTangent, side2.CurveTangent)) < 1e-12);

        // Free-curve Connect departs along chord.
        var resConn = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Alignment = CurveAlignMode.Connect,
            Side2Alignment = CurveAlignMode.Connect
        });
        Vec3 chordDir = (side2.Position - side1.Position).UnitizeOrDefault(Vec3.XAxis);
        Assert.True(Vec3.AngleDegrees(resConn.Side1DepartureTangent, chordDir) < 1e-10);
        Assert.True(Vec3.AngleDegrees(resConn.Side2DepartureTangent, -chordDir) < 1e-10);
    }

    #endregion

    #region 5. FormFactor Hull Ratios, Shape Opposite Sign Sense & Asymmetric Continuities

    [Theory]
    [InlineData(ContinuityOrder.G1, 0.25)]
    [InlineData(ContinuityOrder.G1, 1.0)]
    [InlineData(ContinuityOrder.G1, 1.8)]
    [InlineData(ContinuityOrder.G2, 0.2)]
    [InlineData(ContinuityOrder.G2, 0.6)]
    [InlineData(ContinuityOrder.G2, 1.0)]
    [InlineData(ContinuityOrder.G2, 1.5)]
    [InlineData(ContinuityOrder.G2, 2.0)]
    [InlineData(ContinuityOrder.G3, 0.3)]
    [InlineData(ContinuityOrder.G3, 1.0)]
    [InlineData(ContinuityOrder.G3, 1.7)]
    public void FormFactor_90DegCorner_MatchesExactAliasLinearHullRatios(ContinuityOrder order, double ff)
    {
        var side1 = new CurveEndpointConstraint { Position = new Vec3(0, 0, 0), CurveTangent = Vec3.XAxis };
        var side2 = new CurveEndpointConstraint { Position = new Vec3(10, 10, 0), CurveTangent = -Vec3.YAxis };

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = order,
            Side2Continuity = order,
            BlendControl = CurveBlendControlMode.FormFactor,
            FormFactor = ff
        });

        var cps = result.Curve.ControlPoints;
        int hullCount = cps.Length - 1;
        double[] expectedWeights = SingleSpanBlendSolver.ComputeFormFactorHullWeights(hullCount, ff);
        double baseLen = Vec3.Distance(cps[0], cps[1]);
        Assert.True(baseLen > 1e-3);

        for (int k = 0; k < hullCount; k++)
        {
            double actualRatio = Vec3.Distance(cps[k], cps[k + 1]) / baseLen;
            Assert.True(
                System.Math.Abs(actualRatio - expectedWeights[k]) < 1e-9,
                $"Order {order}, FF={ff}, hull[{k}]: ratio={actualRatio:F8}, expected={expectedWeights[k]:F8}");
        }
    }

    [Theory]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void ShapeOneEqualsFormFactorOne_AndSignSenseIsOpposite(ContinuityOrder order)
    {
        var side1 = new CurveEndpointConstraint { Position = new Vec3(0, 0, 0), CurveTangent = Vec3.XAxis };
        var side2 = new CurveEndpointConstraint { Position = new Vec3(10, 10, 0), CurveTangent = -Vec3.YAxis };
        Vec3 virtualCorner = new(10, 0, 0);

        var ff1 = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = order,
            Side2Continuity = order,
            BlendControl = CurveBlendControlMode.FormFactor,
            FormFactor = 1.0
        });
        var shape1 = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = order,
            Side2Continuity = order,
            BlendControl = CurveBlendControlMode.Shape,
            Side1Shape = 1.0,
            Side2Shape = 1.0
        });

        // Exact equivalence at 1.0.
        for (int i = 0; i < ff1.Curve.Count; i++)
            Assert.True(Vec3.Distance(ff1.Curve.ControlPoints[i], shape1.Curve.ControlPoints[i]) < 1e-12);

        // Opposite sign sense:
        // FormFactor < 1 => sharper (midpoint closer to virtual corner); FormFactor > 1 => rounder (farther from corner).
        // Shape > 1 => tighter to corner (midpoint closer to virtual corner); Shape < 1 => rounder (farther from corner).
        var ffSharp = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = order,
            Side2Continuity = order,
            BlendControl = CurveBlendControlMode.FormFactor,
            FormFactor = 0.5
        });
        var ffRound = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = order,
            Side2Continuity = order,
            BlendControl = CurveBlendControlMode.FormFactor,
            FormFactor = 1.6
        });
        var shapeTight = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = order,
            Side2Continuity = order,
            BlendControl = CurveBlendControlMode.Shape,
            Side1Shape = 1.4,
            Side2Shape = 1.4
        });
        var shapeRound = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = order,
            Side2Continuity = order,
            BlendControl = CurveBlendControlMode.Shape,
            Side1Shape = 0.6,
            Side2Shape = 0.6
        });

        double DistToCorner(BSplineCurveData c)
        {
            BSplineBasis.EvaluateCurve(c, 0.5, out var mid, out _, out _, out _);
            return Vec3.Distance(mid, virtualCorner);
        }

        double dNeutral = DistToCorner(ff1.Curve);
        Assert.True(DistToCorner(ffSharp.Curve) < dNeutral, "FormFactor < 1 must pull midpoint tighter toward corner");
        Assert.True(DistToCorner(ffRound.Curve) > dNeutral, "FormFactor > 1 must make curve rounder/flatter");
        Assert.True(DistToCorner(shapeTight.Curve) < dNeutral, "Shape > 1 must pull midpoint tighter toward corner");
        Assert.True(DistToCorner(shapeRound.Curve) > dNeutral, "Shape < 1 must make curve rounder/flatter");
    }

    [Fact]
    public void ShapeControls_LockVsUnlock_AndAsymmetricContinuitiesWorkCleanly()
    {
        var side1 = EvaluateTwistedCubic(0.5);
        var side2 = EvaluateTwistedCubic(5.0);

        // Unlocked independent scaling on G2-G1.
        var resBase = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G1,
            BlendControl = CurveBlendControlMode.Shape,
            LockShapeControls = false,
            Side1Shape = 1.0,
            Side2Shape = 1.0
        });
        var resScaled = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G1,
            BlendControl = CurveBlendControlMode.Shape,
            LockShapeControls = false,
            Side1Shape = 1.5,
            Side2Shape = 0.7
        });

        double arm1Ratio = Vec3.Distance(resScaled.Curve.ControlPoints[0], resScaled.Curve.ControlPoints[1])
                         / Vec3.Distance(resBase.Curve.ControlPoints[0], resBase.Curve.ControlPoints[1]);
        double arm2Ratio = Vec3.Distance(resScaled.Curve.ControlPoints[^1], resScaled.Curve.ControlPoints[^2])
                         / Vec3.Distance(resBase.Curve.ControlPoints[^1], resBase.Curve.ControlPoints[^2]);

        Assert.True(System.Math.Abs(arm1Ratio - 1.5) < 1e-12);
        Assert.True(System.Math.Abs(arm2Ratio - 0.7) < 1e-12);
        Assert.True(resScaled.Metrics.Side1.CurvatureAbsoluteError < 1e-9);
        Assert.True(resScaled.Metrics.Side2.TangentAngleDeg < 1e-10);

        // Asymmetric G3-G0 on a 90-degree corner: CVs stay strictly before virtual corner (10, 0, 0).
        var c1 = new CurveEndpointConstraint { Position = new Vec3(0, 0, 0), CurveTangent = Vec3.XAxis };
        var c2 = new CurveEndpointConstraint { Position = new Vec3(10, 10, 0), CurveTangent = -Vec3.YAxis };
        var resG3G0 = CurveBlendSolver.Solve(c1, c2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G0,
            BlendControl = CurveBlendControlMode.Shape,
            Side1Shape = 1.0
        });
        Assert.Equal(4, resG3G0.EffectiveDegree);
        Assert.True(resG3G0.Curve.ControlPoints[3].X < 10.0, $"P3 overshot corner: {resG3G0.Curve.ControlPoints[3]}");
        Assert.Equal(c2.Position, resG3G0.Curve.ControlPoints[4]);

        // G0-G2 with LockShapeControls=true (default): Side2Shape must still take effect!
        var resG0G2Default = CurveBlendSolver.Solve(c1, c2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G2,
            LockShapeControls = true,
            Side1Shape = 1.0,
            Side2Shape = 1.0
        });
        var resG0G2Stretched = CurveBlendSolver.Solve(c1, c2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G2,
            LockShapeControls = true,
            Side1Shape = 1.0,
            Side2Shape = 1.6
        });
        double ratioG0G2 = Vec3.Distance(resG0G2Stretched.Curve.ControlPoints[^1], resG0G2Stretched.Curve.ControlPoints[^2])
                         / Vec3.Distance(resG0G2Default.Curve.ControlPoints[^1], resG0G2Default.Curve.ControlPoints[^2]);
        Assert.True(System.Math.Abs(ratioG0G2 - 1.6) < 1e-12);
    }

    #endregion

    #region 6. Planar Constraint, Meusnier Curvature, Cylinder-Ellipse G3, G0-G2 Anchor & Grazing Clamp

    [Fact]
    public void Planar_SkewedSurfaceEdges_SatisfiesStrictPlanarityAndExactSurfaceG1G2G3ViaMeusnier()
    {
        // Two skewed cylinders in 3D space whose normal planes are NOT coplanar.
        var (p1, frame1) = EvaluateCylinder(
            center: new Vec3(0, 0, 0), ax: Vec3.XAxis, ay: Vec3.YAxis, az: Vec3.ZAxis,
            radius: 8.0, u: 0.0, v: 0.0,
            edgeTangent: Vec3.ZAxis, outwardCross: Vec3.YAxis);

        Vec3 ax2 = new Vec3(0.8, 0.2, 0.565685424949238).UnitizeOrDefault(Vec3.XAxis);
        Vec3 az2 = new Vec3(-0.3, 0.9, 0.316227766016838).ProjectOntoPlane(ax2).UnitizeOrDefault(Vec3.YAxis);
        Vec3 ay2 = Vec3.Cross(az2, ax2).UnitizeOrDefault(Vec3.ZAxis);
        var (p2, frame2) = EvaluateCylinder(
            center: new Vec3(12.0, 12.0, 4.0), ax: ax2, ay: ay2, az: az2,
            radius: 10.0, u: 0.4, v: 0.0,
            edgeTangent: az2, outwardCross: -ay2);

        var side1 = new CurveEndpointConstraint { Position = p1, CurveTangent = frame1.EdgeTangent, Surface = frame1 };
        var side2 = new CurveEndpointConstraint { Position = p2, CurveTangent = frame2.EdgeTangent, Surface = frame2 };

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            Side1Alignment = CurveAlignMode.Perpendicular,
            Side2Alignment = CurveAlignMode.Perpendicular,
            Planar = true
        });

        Assert.False(result.PlanarGrazingWarning);
        Assert.NotNull(result.PlanarNormal);
        AssertAllControlPointsFinite(result.Curve);

        // Every CV strictly on plane Pi (< 1e-12).
        Assert.True(result.Metrics.MaxPlanarityDeviation < 1e-12, $"Planar dev={result.Metrics.MaxPlanarityDeviation}");

        // Both sides preserve exact surface G1, Meusnier G2, and analytical planar-section G3!
        Assert.True(result.Metrics.Side1.PositionError < 1e-12);
        Assert.True(result.Metrics.Side1.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side1.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side1.CurvatureRateError < 1e-7);

        Assert.True(result.Metrics.Side2.PositionError < 1e-12);
        Assert.True(result.Metrics.Side2.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side2.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Metrics.Side2.CurvatureRateError < 1e-7);
    }

    [Fact]
    public void Planar_CylinderTiltedPlaneEllipseSection_MatchesExactAnalyticalEllipseG2AndG3()
    {
        // Cylinder x^2 + y^2 = R^2 cut by tilted plane z = m * x -> exact ellipse C(u) = (R cos u, R sin u, m R cos u).
        const double r = 6.0;
        const double m = 0.6;
        const double u0 = System.Math.PI / 4.0;
        double c = System.Math.Cos(u0);
        double s = System.Math.Sin(u0);

        // Analytical ellipse derivatives at u0.
        Vec3 ePos = new(r * c, r * s, m * r * c);
        Vec3 eD1 = new(-r * s, r * c, -m * r * s);
        Vec3 eD2 = new(-r * c, -r * s, -m * r * c);
        Vec3 eD3 = new(r * s, -r * c, m * r * s);
        CurveEndpointConstraint.ComputeCurveDifferential(eD1, eD2, eD3, out var eTan, out var eKappa, out var eG3);
        Assert.True(eG3.Length > 1e-3, "Ellipse at pi/4 must have non-zero curvature rate");

        // Evaluate cylinder frame at the same point (u0, v0 = m*r*c).
        var (cylPos, cylFrame) = EvaluateCylinder(
            Vec3.Zero, Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis,
            r, u0, m * r * c,
            edgeTangent: Vec3.ZAxis, outwardCross: new Vec3(-s, c, 0.0));
        Assert.True(Vec3.Distance(cylPos, ePos) < 1e-12);

        // Place Side 1 on the tilted plane z = m*x with Side 1 departure tangent inside z = m*x,
        // so the Planar solver constructs the exact cutting plane z = m*x!
        Vec3 p1 = new(0.0, 12.0, 0.0); // Lies on z = m*x (0 = 0).
        Vec3 t1 = new Vec3(1.0, 0.0, m).UnitizeOrDefault(Vec3.XAxis); // Lies in z = m*x.
        var side1 = new CurveEndpointConstraint { Position = p1, CurveTangent = t1 };
        var side2 = new CurveEndpointConstraint
        {
            Position = cylPos,
            CurveTangent = cylFrame.EdgeTangent,
            Surface = cylFrame,
            // Orient Side 2 along -eTan (pointing toward p1 at (0, 12, 0)).
            FlipTangent = false
        };

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G1,
            Side2Continuity = ContinuityOrder.G3,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.Perpendicular,
            Planar = true
        });

        Assert.False(result.PlanarGrazingWarning);
        Assert.True(result.Metrics.MaxPlanarityDeviation < 1e-12);

        // Evaluate solved curve at t = 1 (Side 2) and compare 3D curvature & G3 directly against the exact ellipse!
        BSplineBasis.EvaluateCurve(result.Curve, 1.0, out _, out var bd1, out var bd2, out var bd3);
        CurveEndpointConstraint.ComputeCurveDifferential(-bd1, bd2, -bd3, out var bTan, out var bKappa, out var bG3);

        double sign = Vec3.Dot(bTan, eTan) >= 0.0 ? 1.0 : -1.0;
        Assert.True(Vec3.AngleDegrees(bTan, eTan * sign) < 1e-10);
        Assert.True((bKappa - eKappa).Length < 1e-9, $"Ellipse G2 diff={(bKappa - eKappa).Length}");
        Assert.True((bG3 - eG3 * sign).Length < 1e-7, $"Ellipse G3 diff={(bG3 - eG3 * sign).Length}");
    }

    [Fact]
    public void Planar_G0Side1WithG2Side2_AnchorsPlaneAtSide2Tangent()
    {
        // Side 1 is G0 with an intentionally skew unused tangent; Side 2 is G2 on a 3D circular arc.
        var side1 = new CurveEndpointConstraint
        {
            Position = new Vec3(0.0, 0.0, 5.0),
            CurveTangent = new Vec3(0.0, 0.0, 1.0) // Skew to P2 and T2; unused because Side 1 is G0!
        };
        var side2 = CurveEndpointConstraint.FromCurveDerivatives(
            position: new Vec3(10.0, 0.0, 0.0),
            d1: new Vec3(0.0, 10.0, 0.0),
            d2: new Vec3(-10.0, 0.0, 0.0),
            d3: Vec3.Zero);

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G2,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow,
            Planar = true
        });

        Assert.NotNull(result.PlanarNormal);
        Assert.True(result.Metrics.MaxPlanarityDeviation < 1e-12);
        // Plane must contain Side 2's tangent -> Side 2 retains exact G1!
        Assert.True(System.Math.Abs(Vec3.Dot(result.PlanarNormal!.Value, side2.CurveTangent)) < 1e-12);
        Assert.True(result.Metrics.Side2.TangentAngleDeg < 1e-10);
    }

    [Theory]
    [InlineData(0.03)]
    [InlineData(-0.03)]
    public void Planar_GrazingMeusnierClamp_SetsWarningPreventsExplosionAndPreservesSign(double sinTilt)
    {
        // Cylinder along Z at u = 0: P2 = (10, 0, 0), N2 = (-1, 0, 0), T_out = (0, 1, 0), kappa_n = +0.1.
        var (p2, frame2) = EvaluateCylinder(
            Vec3.Zero, Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis,
            radius: 10.0, u: 0.0, v: 0.0,
            edgeTangent: Vec3.ZAxis, outwardCross: Vec3.YAxis, inwardNormal: true);

        // Choose Side 1 and T1 so plane Pi is nearly tangent to cylinder at P2 (|N2 . e_Pi| == |sinTilt| < 0.15).
        // Plane contains P2=(10,0,0), moves along Y by -10 and along X by 10*sinTilt (grazing tangent plane x=10).
        double cosTilt = System.Math.Sqrt(1.0 - sinTilt * sinTilt);
        Vec3 p1 = p2 + new Vec3(sinTilt * 10.0, -cosTilt * 10.0, 0.0);
        // T1 along Z so Pi = span(Z, P2 - P1) has normal perpendicular to Z and P2-P1,
        // meaning in-plane normal e_Pi has N2 . e_Pi = +/- sinTilt!
        Vec3 t1 = new Vec3(0.0, 0.0, 1.0);

        var side1 = new CurveEndpointConstraint { Position = p1, CurveTangent = t1 };
        var side2 = new CurveEndpointConstraint
        {
            Position = p2,
            CurveTangent = frame2.EdgeTangent,
            Surface = frame2
        };

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G1,
            Side2Continuity = ContinuityOrder.G2,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.Perpendicular,
            Planar = true
        });

        Assert.True(result.PlanarGrazingWarning, "Expected PlanarGrazingWarning for |N . e_Pi| < 0.15");
        AssertAllControlPointsFinite(result.Curve);
        Assert.True(result.Metrics.MaxPlanarityDeviation < 1e-12);

        // Verify curvature did NOT explode and preserved the exact positive sign of normal curvature!
        BSplineBasis.EvaluateCurve(result.Curve, 1.0, out _, out var bd1, out var bd2, out var bd3);
        CurveEndpointConstraint.ComputeCurveDifferential(-bd1, bd2, -bd3, out _, out var bKappa, out _);
        Assert.True(bKappa.Length < 10.0, $"Curvature exploded: {bKappa.Length}");
        double actualKn = Vec3.Dot(bKappa, frame2.SurfaceNormal);
        Assert.True(actualKn >= -1e-12, $"Sign-preserving grazing clamp inverted curvature sign: kn={actualKn}");
    }

    #endregion

    #region 7. Degenerate Inputs, NaN/Inf Guards & Public ContinuityAnalyzer Verification

    [Theory]
    [InlineData(0.0)]
    [InlineData(1e-12)]
    public void Degenerate_CoincidentOrNearCoincidentEndpoints_ProducesValidFiniteCurve(double eps)
    {
        var side1 = new CurveEndpointConstraint
        {
            Position = new Vec3(1.0, 2.0, 3.0),
            CurveTangent = Vec3.XAxis,
            CurveCurvature = new Vec3(0, 0.2, 0)
        };
        var side2 = new CurveEndpointConstraint
        {
            Position = new Vec3(1.0 + eps, 2.0, 3.0),
            CurveTangent = Vec3.YAxis,
            CurveCurvature = new Vec3(0, 0, -0.3)
        };

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G2,
            Planar = true
        });

        Assert.Equal(6, result.EffectiveDegree);
        Assert.Equal(7, result.Curve.Count);
        AssertAllControlPointsFinite(result.Curve);
        Assert.True(result.Metrics.Side1.PositionError < 1e-11);
        Assert.True(result.Metrics.Side2.PositionError < 1e-11);
    }

    [Fact]
    public void Degenerate_SHookParallelAndFlippedTangents_StayBoundedAndExact()
    {
        var side1 = new CurveEndpointConstraint
        {
            Position = new Vec3(0, 0, 0),
            CurveTangent = Vec3.XAxis,
            FlipTangent = true // Points away from Side 2 (S-hook!)
        };
        var side2 = new CurveEndpointConstraint
        {
            Position = new Vec3(10, 4, 0),
            CurveTangent = Vec3.XAxis,
            FlipTangent = true
        };

        var result = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = CurveBlendControlMode.FormFactor,
            FormFactor = 0.8
        });

        AssertAllControlPointsFinite(result.Curve);
        Assert.True(result.Metrics.Side1.PositionError < 1e-12);
        Assert.True(result.Metrics.Side1.TangentAngleDeg < 1e-10);
        Assert.True(result.Metrics.Side2.PositionError < 1e-12);
        Assert.True(result.Metrics.Side2.TangentAngleDeg < 1e-10);
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(double.NegativeInfinity)]
    public void NonFiniteGuards_RejectNonFinitePositionsAndSanitizeParameters(double bad)
    {
        var good1 = new CurveEndpointConstraint { Position = Vec3.Zero, CurveTangent = Vec3.XAxis };
        var good2 = new CurveEndpointConstraint { Position = new Vec3(10, 0, 0), CurveTangent = -Vec3.XAxis };

        var badPos = new CurveEndpointConstraint { Position = new Vec3(bad, 0, 0), CurveTangent = Vec3.XAxis };
        Assert.Throws<ArgumentException>(() => CurveBlendSolver.Solve(badPos, good2, new CurveBlendParameters()));
        Assert.Throws<ArgumentException>(() => CurveBlendSolver.Solve(good1, badPos, new CurveBlendParameters()));

        // Non-finite scalar parameters and curvature vectors are sanitized cleanly.
        var dirty1 = new CurveEndpointConstraint
        {
            Position = Vec3.Zero,
            CurveTangent = Vec3.XAxis,
            CurveCurvature = new Vec3(0, bad, 0),
            CurveCurvatureDerivPerp = new Vec3(0, 0, bad)
        };
        var result = CurveBlendSolver.Solve(dirty1, good2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            BlendControl = CurveBlendControlMode.FormFactor,
            FormFactor = bad,
            Side1Shape = bad,
            Side2Shape = bad
        });

        AssertAllControlPointsFinite(result.Curve);
    }

    [Fact]
    public void ContinuityAnalyzer_PublicOverloadMatchesSolverMetricsAndDetectsAliasG2AndBackwardFold()
    {
        var side1 = EvaluateHelix(5.0, 1.5, 0.3);
        var side2 = EvaluateHelix(5.0, 1.5, 1.4);
        var parameters = new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2
        };

        var result = CurveBlendSolver.Solve(side1, side2, parameters);
        var reanalyzed = CurveContinuityAnalyzer.Analyze(result.Curve, side1, side2, parameters);

        Assert.Equal(result.Metrics.Side1.PositionError, reanalyzed.Side1.PositionError, 12);
        Assert.Equal(result.Metrics.Side1.TangentAngleDeg, reanalyzed.Side1.TangentAngleDeg, 12);
        Assert.Equal(result.Metrics.Side1.CurvatureAbsoluteError, reanalyzed.Side1.CurvatureAbsoluteError, 12);
        Assert.Equal(result.Metrics.Side1.CurvatureAliasError, reanalyzed.Side1.CurvatureAliasError, 12);

        // Verify Alias normalized G2 metric: if we solve G1-G1 between curved arcs, kappa_b = 0 -> Alias error ~ 1.0 (or > 0).
        var g1Res = CurveBlendSolver.Solve(side1, side2, new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G1,
            Side2Continuity = ContinuityOrder.G1
        });
        Assert.InRange(g1Res.Metrics.Side1.CurvatureAliasError, 0.0, 1.0);
        Assert.True(g1Res.Metrics.Side1.CurvatureAbsoluteError > 1e-3);

        // Verify 180-degree backward-fold detection on surface-bound endpoint.
        var (p1, frame1) = EvaluateCylinder(
            Vec3.Zero, Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis,
            8.0, 0.0, 0.0, Vec3.ZAxis, Vec3.YAxis);
        var surfSide1 = new CurveEndpointConstraint { Position = p1, CurveTangent = Vec3.ZAxis, Surface = frame1 };
        var surfSide2 = new CurveEndpointConstraint { Position = p1 + Vec3.YAxis * 10.0, CurveTangent = Vec3.ZAxis };
        var backwardCurve = new BSplineCurveData
        {
            Degree = 1,
            Knots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            ControlPoints = new[] { p1, p1 - Vec3.YAxis * 5.0 } // Departs 180 deg backward!
        };
        var foldMetrics = CurveContinuityAnalyzer.Analyze(backwardCurve, surfSide1, surfSide2, new CurveBlendParameters
        {
            Side1Alignment = CurveAlignMode.Perpendicular,
            Side2Alignment = CurveAlignMode.CurveFlow
        });
        Assert.True(foldMetrics.Side1.TangentAngleDeg > 179.9, $"Expected ~180 deg fold, got {foldMetrics.Side1.TangentAngleDeg}");
    }

    #endregion
}
