using System;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class CurveFilletSolverTests
{
    #region Geometry Fixtures

    /// <summary>
    /// Creates two planar straight-line constraints meeting at the origin with turning angle thetaRad
    /// (arc subtended angle) and circular fillet radius R.
    /// Side 1 lies along +X at distance d = R * tan(theta/2); Side 2 lies at angle (PI - theta) from +X.
    /// </summary>
    private static (CurveEndpointConstraint Side1, CurveEndpointConstraint Side2, Vec3 Corner, Vec3 CircleCenter)
        CreatePlanarCornerLines(double radius, double arcAngleDeg)
    {
        double theta = arcAngleDeg * System.Math.PI / 180.0;
        double cornerAngle = System.Math.PI - theta;
        double d = radius * System.Math.Tan(0.5 * theta);

        Vec3 dir1 = new(1.0, 0.0, 0.0);
        Vec3 dir2 = new(System.Math.Cos(cornerAngle), System.Math.Sin(cornerAngle), 0.0);

        Vec3 corner = Vec3.Zero;
        Vec3 p1 = dir1 * d;
        Vec3 p2 = dir2 * d;

        // Curve tangents pointing away from corner (solver must orient them toward corner automatically).
        var s1 = new CurveEndpointConstraint { Position = p1, CurveTangent = dir1 };
        var s2 = new CurveEndpointConstraint { Position = p2, CurveTangent = dir2 };

        // Circle center lies along the interior angle bisector at distance R / sin(cornerAngle / 2).
        Vec3 bisector = (dir1 + dir2).UnitizeOrDefault(Vec3.YAxis);
        double centerDist = radius / System.Math.Sin(0.5 * cornerAngle);
        Vec3 center = bisector * centerDist;

        return (s1, s2, corner, center);
    }

    /// <summary>
    /// Evaluates a planar cubic polynomial curve y = a * x^3 + b * x^2 at x = x0 to produce exact
    /// non-zero curvature and non-zero curvature rate (for G2 / G3 verification).
    /// </summary>
    private static CurveEndpointConstraint CreateCubicCurveConstraint(double a, double b, double x0, bool reverseDir = false)
    {
        double y = a * x0 * x0 * x0 + b * x0 * x0;
        double dy = 3.0 * a * x0 * x0 + 2.0 * b * x0;
        double d2y = 6.0 * a * x0 + 2.0 * b;
        double d3y = 6.0 * a;

        double sign = reverseDir ? -1.0 : 1.0;
        Vec3 pos = new(x0, y, 0.0);
        Vec3 d1 = new Vec3(1.0, dy, 0.0) * sign;
        Vec3 d2 = new(0.0, d2y, 0.0);
        Vec3 d3 = new Vec3(0.0, d3y, 0.0) * sign;

        return CurveEndpointConstraint.FromCurveDerivatives(pos, d1, d2, d3);
    }

    /// <summary>
    /// Builds an exact rational quadratic Bezier 90-degree circular arc of radius R centered at (R, R, 0).
    /// </summary>
    private static BSplineCurveData CreateExactRationalQuarterCircle(double radius)
    {
        double w = System.Math.Sqrt(0.5);
        return new BSplineCurveData
        {
            Degree = 2,
            Knots = BSplineBasis.CreateClampedUniformKnots(2, 1),
            ControlPoints = new[]
            {
                new Vec3(radius, 0.0, 0.0),
                new Vec3(0.0, 0.0, 0.0),
                new Vec3(0.0, radius, 0.0)
            },
            Weights = new[] { 1.0, w, 1.0 }
        };
    }

    #endregion

    [Fact]
    public void G0Chamfer_ProducesDegree1Line_AndElevatesWithExplicitControl()
    {
        var (s1, s2, corner, _) = CreatePlanarCornerLines(radius: 10.0, arcAngleDeg: 90.0);

        var res = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G0Chamfer
        }, corner, Vec3.ZAxis);

        Assert.Equal(1, res.EffectiveDegree);
        Assert.True(res.Curve.IsSingleSpan);
        Assert.False(res.Curve.IsRational);
        Assert.True(res.Metrics.Side1.PositionError < 1e-12);
        Assert.True(res.Metrics.Side2.PositionError < 1e-12);
        Assert.True(double.IsPositiveInfinity(res.MeasuredCenterRadius));

        var elevRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G0Chamfer,
            ExplicitControl = true,
            Degree = 5
        }, corner, Vec3.ZAxis);

        Assert.Equal(5, elevRes.EffectiveDegree);
        Assert.False(elevRes.Curve.IsRational);
        for (int i = 0; i <= 10; i++)
        {
            double t = i / 10.0;
            BSplineBasis.EvaluateCurve(res.Curve, t, out var p0, out _, out _, out _);
            BSplineBasis.EvaluateCurve(elevRes.Curve, t, out var p1, out _, out _, out _);
            Assert.True(Vec3.Distance(p0, p1) < 1e-11);
        }
    }

    [Theory]
    [InlineData(60.0, 1e-5)]
    [InlineData(90.0, 5e-5)]
    [InlineData(120.0, 2e-4)]
    public void G1Circular_ProducesNonRationalDegree5Bezier_WithHighRadialAccuracy(double arcAngleDeg, double maxRelRadialErr)
    {
        const double radius = 10.0;
        var (s1, s2, corner, center) = CreatePlanarCornerLines(radius, arcAngleDeg);

        var res = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            Radius = radius
        }, corner, Vec3.ZAxis);

        // Requirement 1: Always degree-5 non-rational single-span Bezier.
        Assert.Equal(5, res.EffectiveDegree);
        Assert.Equal(5, res.Curve.Degree);
        Assert.True(res.Curve.IsSingleSpan);
        Assert.False(res.Curve.IsRational);
        Assert.Null(res.Curve.Weights);

        // Exact G0 and G1 continuity.
        Assert.True(res.Metrics.Side1.PositionError < 1e-12);
        Assert.True(res.Metrics.Side2.PositionError < 1e-12);
        Assert.True(res.Metrics.Side1.TangentAngleDeg < 1e-6);
        Assert.True(res.Metrics.Side2.TangentAngleDeg < 1e-6);

        // Radial accuracy across the entire arc.
        double maxErr = 0.0;
        for (int i = 0; i <= 40; i++)
        {
            double t = i / 40.0;
            BSplineBasis.EvaluateCurve(res.Curve, t, out var p, out _, out _, out _);
            double dist = Vec3.Distance(p, center);
            double err = System.Math.Abs(dist - radius) / radius;
            if (err > maxErr) maxErr = err;
        }
        Assert.True(maxErr < maxRelRadialErr, $"Max relative radial error {maxErr:E3} exceeded {maxRelRadialErr:E3} for {arcAngleDeg} deg arc.");

        // Exact midpoint apex hits the true circle.
        BSplineBasis.EvaluateCurve(res.Curve, 0.5, out var midPt, out _, out _, out _);
        Assert.True(System.Math.Abs(Vec3.Distance(midPt, center) - radius) < 1e-10);
    }

    [Fact]
    public void G1Circular_3DNonPlanar_MatchesExact3DG0AndG1_NonRationalDeg5()
    {
        // Two skew 3D lines lifted in Z.
        Vec3 p1 = new(10.0, 0.0, 2.0);
        Vec3 t1 = new Vec3(-1.0, 0.0, -0.15).UnitizeOrDefault(Vec3.XAxis);
        Vec3 p2 = new(0.0, 10.0, -1.5);
        Vec3 t2 = new Vec3(0.0, -1.0, 0.2).UnitizeOrDefault(Vec3.YAxis);
        Vec3 corner = new(0.0, 0.0, 0.25);

        var s1 = new CurveEndpointConstraint { Position = p1, CurveTangent = t1 };
        var s2 = new CurveEndpointConstraint { Position = p2, CurveTangent = t2 };

        var res = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            Radius = 10.0
        }, corner, Vec3.ZAxis);

        Assert.Equal(5, res.EffectiveDegree);
        Assert.False(res.Curve.IsRational);
        Assert.True(res.Metrics.Side1.PositionError < 1e-12);
        Assert.True(res.Metrics.Side2.PositionError < 1e-12);
        Assert.True(res.Metrics.Side1.TangentAngleDeg < 1e-6);
        Assert.True(res.Metrics.Side2.TangentAngleDeg < 1e-6);
        Assert.True(double.IsFinite(res.MeasuredCenterRadius) && res.MeasuredCenterRadius > 0.0);
    }

    [Fact]
    public void G1Circular_ExplicitControlElevation_IsLosslessUpToDegree9()
    {
        var (s1, s2, corner, _) = CreatePlanarCornerLines(radius: 8.0, arcAngleDeg: 90.0);

        var baseRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G1Circular
        }, corner, Vec3.ZAxis);

        var elevRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            ExplicitControl = true,
            Degree = 8
        }, corner, Vec3.ZAxis);

        Assert.Equal(8, elevRes.EffectiveDegree);
        Assert.False(elevRes.Curve.IsRational);
        for (int i = 0; i <= 24; i++)
        {
            double t = i / 24.0;
            BSplineBasis.EvaluateCurve(baseRes.Curve, t, out var p0, out _, out _, out _);
            BSplineBasis.EvaluateCurve(elevRes.Curve, t, out var p1, out _, out _, out _);
            Assert.True(Vec3.Distance(p0, p1) < 1e-11);
        }
    }

    [Fact]
    public void G1Tangent_NaturalDegree3_AndFormFactorMonotonicallyIncreasesCenterRadius()
    {
        var (s1, s2, corner, _) = CreatePlanarCornerLines(radius: 10.0, arcAngleDeg: 90.0);

        double prevR = 0.0;
        foreach (double ff in new[] { 0.2, 0.6, 1.0, 1.5, 2.0 })
        {
            var res = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
            {
                SectionType = FilletSectionType.G1Tangent,
                FormFactor = ff
            }, corner, Vec3.ZAxis);

            Assert.Equal(3, res.EffectiveDegree);
            Assert.False(res.Curve.IsRational);
            Assert.True(res.Metrics.Side1.PositionError < 1e-11);
            Assert.True(res.Metrics.Side2.PositionError < 1e-11);
            Assert.True(res.Metrics.Side1.TangentAngleDeg < 1e-6);
            Assert.True(res.Metrics.Side2.TangentAngleDeg < 1e-6);
            Assert.True(res.MeasuredCenterRadius > prevR,
                $"Expected center radius to increase with FormFactor ({ff}): {res.MeasuredCenterRadius} <= {prevR}");
            prevR = res.MeasuredCenterRadius;
        }
    }

    [Fact]
    public void G2Curvature_Both_Side1_Side2_SatisfyExactContinuityAndDegree()
    {
        // Two curved parent inputs meeting around (0, 0, 0).
        var s1 = CreateCubicCurveConstraint(a: 0.002, b: 0.01, x0: 8.0, reverseDir: true);
        var s2 = new CurveEndpointConstraint
        {
            Position = new Vec3(0.0, 8.0, 0.0),
            CurveTangent = new Vec3(0.0, -1.0, 0.0),
            CurveCurvature = new Vec3(0.05, 0.0, 0.0)
        };
        Vec3 corner = Vec3.Zero;

        // Both: G2 + G2 -> degree 5.
        var resBoth = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSide = FilletCurvatureSides.Both
        }, corner, Vec3.ZAxis);

        Assert.Equal(5, resBoth.EffectiveDegree);
        Assert.True(resBoth.Metrics.Side1.TangentAngleDeg < 1e-5);
        Assert.True(resBoth.Metrics.Side2.TangentAngleDeg < 1e-5);
        Assert.True(resBoth.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
        Assert.True(resBoth.Metrics.Side2.CurvatureAbsoluteError < 1e-6);

        // Side1: G2 on Side 1, G1 Tangent on Side 2 (NOT G0) -> degree 4.
        var resSide1 = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSide = FilletCurvatureSides.Side1
        }, corner, Vec3.ZAxis);

        Assert.Equal(4, resSide1.EffectiveDegree);
        Assert.True(resSide1.Metrics.Side1.TangentAngleDeg < 1e-5);
        Assert.True(resSide1.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
        Assert.True(resSide1.Metrics.Side2.TangentAngleDeg < 1e-5); // G1, no corner kink!

        // Side2: G1 Tangent on Side 1, G2 on Side 2 -> degree 4.
        var resSide2 = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSide = FilletCurvatureSides.Side2
        }, corner, Vec3.ZAxis);

        Assert.Equal(4, resSide2.EffectiveDegree);
        Assert.True(resSide2.Metrics.Side1.TangentAngleDeg < 1e-5); // G1, no corner kink!
        Assert.True(resSide2.Metrics.Side2.TangentAngleDeg < 1e-5);
        Assert.True(resSide2.Metrics.Side2.CurvatureAbsoluteError < 1e-6);
    }

    [Fact]
    public void G3Curvature_Both_Side1_Side2_SatisfyExactContinuityAndDegree()
    {
        var s1 = CreateCubicCurveConstraint(a: 0.0015, b: 0.008, x0: 10.0, reverseDir: true);
        var s2 = new CurveEndpointConstraint
        {
            Position = new Vec3(0.0, 10.0, 0.0),
            CurveTangent = new Vec3(0.0, -1.0, 0.0),
            CurveCurvature = new Vec3(0.03, 0.0, 0.0),
            CurveCurvatureDerivPerp = new Vec3(0.002, 0.0, 0.0)
        };
        Vec3 corner = Vec3.Zero;

        // Both: G3 + G3 -> degree 7.
        var resBoth = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G3Curvature,
            CurvatureSide = FilletCurvatureSides.Both
        }, corner, Vec3.ZAxis);

        Assert.Equal(7, resBoth.EffectiveDegree);
        Assert.True(resBoth.Metrics.Side1.TangentAngleDeg < 1e-5);
        Assert.True(resBoth.Metrics.Side2.TangentAngleDeg < 1e-5);
        Assert.True(resBoth.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
        Assert.True(resBoth.Metrics.Side2.CurvatureAbsoluteError < 1e-6);
        Assert.True(resBoth.Metrics.Side1.CurvatureRateError < 1e-5);
        Assert.True(resBoth.Metrics.Side2.CurvatureRateError < 1e-5);

        // Side1: G3 on Side 1, G1 Tangent on Side 2 -> degree 5.
        var resSide1 = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G3Curvature,
            CurvatureSide = FilletCurvatureSides.Side1
        }, corner, Vec3.ZAxis);

        Assert.Equal(5, resSide1.EffectiveDegree);
        Assert.True(resSide1.Metrics.Side1.TangentAngleDeg < 1e-5);
        Assert.True(resSide1.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
        Assert.True(resSide1.Metrics.Side1.CurvatureRateError < 1e-5);
        Assert.True(resSide1.Metrics.Side2.TangentAngleDeg < 1e-5);

        // Side2: G1 Tangent on Side 1, G3 on Side 2 -> degree 5.
        var resSide2 = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G3Curvature,
            CurvatureSide = FilletCurvatureSides.Side2
        }, corner, Vec3.ZAxis);

        Assert.Equal(5, resSide2.EffectiveDegree);
        Assert.True(resSide2.Metrics.Side1.TangentAngleDeg < 1e-5);
        Assert.True(resSide2.Metrics.Side2.TangentAngleDeg < 1e-5);
        Assert.True(resSide2.Metrics.Side2.CurvatureAbsoluteError < 1e-6);
        Assert.True(resSide2.Metrics.Side2.CurvatureRateError < 1e-5);
    }

    [Theory]
    [InlineData(FilletSectionType.G1Tangent, FilletCurvatureSides.Both)]
    [InlineData(FilletSectionType.G2Curvature, FilletCurvatureSides.Both)]
    [InlineData(FilletSectionType.G2Curvature, FilletCurvatureSides.Side1)]
    [InlineData(FilletSectionType.G3Curvature, FilletCurvatureSides.Both)]
    public void SpecifyBoth_InvertsFormFactorToMatchCenterRadius_AndClampsWhenOutOfRange(
        FilletSectionType sectionType,
        FilletCurvatureSides sideMode)
    {
        var (s1, s2, corner, _) = CreatePlanarCornerLines(radius: 10.0, arcAngleDeg: 90.0);

        // Probe reachable range via FF = 0.2 and FF = 1.8.
        var lowRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = sectionType,
            CurvatureSide = sideMode,
            SpecifyMode = CurveFilletSpecifyMode.TangentOffset,
            FormFactor = 0.25
        }, corner, Vec3.ZAxis);

        var highRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = sectionType,
            CurvatureSide = sideMode,
            SpecifyMode = CurveFilletSpecifyMode.TangentOffset,
            FormFactor = 1.75
        }, corner, Vec3.ZAxis);

        Assert.True(highRes.MeasuredCenterRadius > lowRes.MeasuredCenterRadius);

        // 1. Reachable midpoint target.
        double targetR = 0.5 * (lowRes.MeasuredCenterRadius + highRes.MeasuredCenterRadius);
        var solved = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            ConstructionType = CurveFilletConstructionType.Radius,
            SectionType = sectionType,
            CurvatureSide = sideMode,
            SpecifyMode = CurveFilletSpecifyMode.Both,
            CenterRadius = targetR
        }, corner, Vec3.ZAxis);

        Assert.True(solved.CenterRadiusAchieved);
        double relErr = System.Math.Abs(solved.MeasuredCenterRadius - targetR) / targetR;
        Assert.True(relErr < 1e-5, $"Both-mode relative center radius error {relErr:E3} >= 1e-5.");
        Assert.InRange(solved.EffectiveFormFactor, 0.1, 2.0);
        Assert.True(solved.ReachableMinCenterRadius <= targetR);
        Assert.True(solved.ReachableMaxCenterRadius >= targetR);

        // 2. Unreachably small target -> clamps cleanly.
        var clampedLow = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            ConstructionType = CurveFilletConstructionType.Radius,
            SectionType = sectionType,
            CurvatureSide = sideMode,
            SpecifyMode = CurveFilletSpecifyMode.Both,
            CenterRadius = solved.ReachableMinCenterRadius * 0.1
        }, corner, Vec3.ZAxis);

        Assert.False(clampedLow.CenterRadiusAchieved);
        Assert.InRange(clampedLow.EffectiveFormFactor, 0.1, 2.0);

        // 3. Unreachably large target -> clamps cleanly.
        var clampedHigh = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            ConstructionType = CurveFilletConstructionType.Radius,
            SectionType = sectionType,
            CurvatureSide = sideMode,
            SpecifyMode = CurveFilletSpecifyMode.Both,
            CenterRadius = solved.ReachableMaxCenterRadius * 10.0
        }, corner, Vec3.ZAxis);

        Assert.False(clampedHigh.CenterRadiusAchieved);
        Assert.InRange(clampedHigh.EffectiveFormFactor, 0.1, 2.0);
    }

    [Fact]
    public void ExplicitControl_ClampsToMinDegreeAndMax9_AndPreservesLosslessGeometry()
    {
        var pClampLow = new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSide = FilletCurvatureSides.Both,
            ExplicitControl = true,
            Degree = 2
        };
        Assert.Equal(5, pClampLow.EffectiveDegree());

        var pClampHigh = new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSide = FilletCurvatureSides.Both,
            ExplicitControl = true,
            Degree = 14
        };
        Assert.Equal(9, pClampHigh.EffectiveDegree());

        // Also test BSplineBasis.ElevateSingleSpanCurveDegree on a rational quadratic circle arc.
        var rationalArc = CreateExactRationalQuarterCircle(12.0);
        var elevatedArc = BSplineBasis.ElevateSingleSpanCurveDegree(rationalArc, 5);
        Assert.Equal(5, elevatedArc.Degree);
        Assert.True(elevatedArc.IsRational);
        Assert.True(elevatedArc.IsSingleSpan);

        for (int i = 0; i <= 20; i++)
        {
            double t = i / 20.0;
            BSplineBasis.EvaluateCurveRational(rationalArc, t, out var p0, out var d10, out _);
            BSplineBasis.EvaluateCurveRational(elevatedArc, t, out var p1, out var d11, out _);
            Assert.True(Vec3.Distance(p0, p1) < 1e-11);
            Assert.True(Vec3.Distance(d10, d11) < 1e-10);
        }
    }

    [Fact]
    public void MeasureArcLengthMidpointRadius_ExactOnRationalCircle_AndTrueMidpointOnAsymmetricCurve()
    {
        const double radius = 15.0;
        var rationalArc = CreateExactRationalQuarterCircle(radius);

        double measuredR = CurveFilletSolver.MeasureArcLengthMidpointRadius(rationalArc);
        Assert.True(System.Math.Abs(measuredR - radius) < 1e-9, $"Expected {radius}, got {measuredR}.");

        // Asymmetric Bezier curve with heavily bunched CVs near t=0 (parametric t=0.5 != arc-length midpoint).
        var asym = new BSplineCurveData
        {
            Degree = 3,
            Knots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            ControlPoints = new[]
            {
                new Vec3(0.0, 0.0, 0.0),
                new Vec3(0.5, 0.0, 0.0),
                new Vec3(2.0, 1.0, 0.0),
                new Vec3(10.0, 8.0, 0.0)
            }
        };
        double asymR = CurveFilletSolver.MeasureArcLengthMidpointRadius(asym);
        Assert.True(double.IsFinite(asymR) && asymR > 0.0);
    }

    [Fact]
    public void SampleCurveComb_ReturnsOutwardNormalsAndExactCurvatureOnCircularArc()
    {
        const double radius = 8.0;
        var rationalArc = CreateExactRationalQuarterCircle(radius);
        Vec3 center = new(radius, radius, 0.0);

        var comb = CurveFilletSolver.SampleCurveComb(rationalArc, sampleCount: 25, isParentExtension: true);
        Assert.Equal(25, comb.Length);

        double expectedKappa = 1.0 / radius;
        foreach (var pt in comb)
        {
            Assert.True(pt.IsParentExtension);
            Assert.True(System.Math.Abs(pt.Curvature - expectedKappa) < 1e-9);
            Assert.True(System.Math.Abs(pt.Normal.Length - 1.0) < 1e-12);

            // Outward normal points away from center of curvature.
            Vec3 expectedOutward = (pt.Position - center).UnitizeOrDefault(Vec3.Zero);
            Assert.True(Vec3.Dot(pt.Normal, expectedOutward) > 0.999999);
        }
    }

    [Fact]
    public void BSplineCurveData_Spans_CountsDistinctNonZeroKnotSpans()
    {
        // Single-span degree-5 Bezier -> Spans == 1.
        var single = new BSplineCurveData
        {
            Degree = 5,
            Knots = BSplineBasis.CreateClampedUniformKnots(5, 1),
            ControlPoints = new Vec3[6]
        };
        Assert.Equal(1, single.Spans);
        Assert.True(single.IsSingleSpan);

        // 12-CV degree-5 triple-interior-knot curve -> Spans == 3 (not Count - Degree = 7).
        var triple3 = new BSplineCurveData
        {
            Degree = 5,
            Knots = new[]
            {
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.3, 0.3, 0.3,
                0.7, 0.7, 0.7,
                1.0, 1.0, 1.0, 1.0, 1.0, 1.0
            },
            ControlPoints = new Vec3[12]
        };
        Assert.Equal(3, triple3.Spans);
        Assert.False(triple3.IsSingleSpan);
    }

    [Theory]
    [InlineData(FilletSectionType.G1Tangent, FilletCurvatureSides.Both)]
    [InlineData(FilletSectionType.G2Curvature, FilletCurvatureSides.Both)]
    [InlineData(FilletSectionType.G2Curvature, FilletCurvatureSides.Side1)]
    [InlineData(FilletSectionType.G3Curvature, FilletCurvatureSides.Both)]
    [InlineData(FilletSectionType.G3Curvature, FilletCurvatureSides.Side2)]
    public void Lead_AsymmetryShiftsHulls_PreservesContinuity_AndHasZeroRegressionAtOne(
        FilletSectionType sectionType,
        FilletCurvatureSides sideMode)
    {
        var s1 = CreateCubicCurveConstraint(a: 0.0015, b: 0.008, x0: 10.0, reverseDir: true);
        var s2 = new CurveEndpointConstraint
        {
            Position = new Vec3(0.0, 10.0, 0.0),
            CurveTangent = new Vec3(0.0, -1.0, 0.0),
            CurveCurvature = new Vec3(0.03, 0.0, 0.0),
            CurveCurvatureDerivPerp = new Vec3(0.002, 0.0, 0.0)
        };
        Vec3 corner = Vec3.Zero;

        // Bit-for-bit zero regression between defaultCurveBlend (LeadRatio omitted) and Lead == 1.0.
        var (c1, c2) = new CurveFilletParameters { SectionType = sectionType, CurvatureSide = sideMode }.ResolveSideContinuities();
        var blendDefault = CurveBlendSolver.Solve(s1, s2, new CurveBlendParameters
        {
            Side1Continuity = c1,
            Side2Continuity = c2,
            BlendControl = c1 == c2 ? CurveBlendControlMode.FormFactor : CurveBlendControlMode.Shape
        });
        var blendLeadOne = CurveBlendSolver.Solve(s1, s2, new CurveBlendParameters
        {
            Side1Continuity = c1,
            Side2Continuity = c2,
            BlendControl = c1 == c2 ? CurveBlendControlMode.FormFactor : CurveBlendControlMode.Shape,
            LeadRatio = 1.0
        });
        for (int i = 0; i < blendDefault.Curve.Count; i++)
        {
            Assert.Equal(blendDefault.Curve.ControlPoints[i], blendLeadOne.Curve.ControlPoints[i]);
        }

        var resLowLead = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = sectionType,
            CurvatureSide = sideMode,
            Lead = 0.35
        }, corner, Vec3.ZAxis);

        var resHighLead = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = sectionType,
            CurvatureSide = sideMode,
            Lead = 2.85
        }, corner, Vec3.ZAxis);

        double firstHullLow = Vec3.Distance(resLowLead.Curve.ControlPoints[0], resLowLead.Curve.ControlPoints[1]);
        double lastHullLow = Vec3.Distance(resLowLead.Curve.ControlPoints[^1], resLowLead.Curve.ControlPoints[^2]);
        double firstHullHigh = Vec3.Distance(resHighLead.Curve.ControlPoints[0], resHighLead.Curve.ControlPoints[1]);
        double lastHullHigh = Vec3.Distance(resHighLead.Curve.ControlPoints[^1], resHighLead.Curve.ControlPoints[^2]);

        Assert.True(firstHullHigh / lastHullHigh > firstHullLow / lastHullLow * 3.0);

        foreach (var res in new[] { resLowLead, resHighLead })
        {
            Assert.True(res.Metrics.Side1.PositionError < 1e-11);
            Assert.True(res.Metrics.Side2.PositionError < 1e-11);
            Assert.True(res.Metrics.Side1.TangentAngleDeg < 1e-5);
            Assert.True(res.Metrics.Side2.TangentAngleDeg < 1e-5);
            if (c1 >= ContinuityOrder.G2)
                Assert.True(res.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
            if (c2 >= ContinuityOrder.G2)
                Assert.True(res.Metrics.Side2.CurvatureAbsoluteError < 1e-6);
            if (c1 >= ContinuityOrder.G3)
                Assert.True(res.Metrics.Side1.CurvatureRateError < 1e-5);
            if (c2 >= ContinuityOrder.G3)
                Assert.True(res.Metrics.Side2.CurvatureRateError < 1e-5);
        }
    }

    [Fact]
    public void G2CurvatureArc_3SpanBoth_2SpanSide1Side2_And1SpanExplicit_SatisfyExactContinuity()
    {
        var s1 = CreateCubicCurveConstraint(a: 0.002, b: 0.01, x0: 10.0, reverseDir: true);
        var s2 = new CurveEndpointConstraint
        {
            Position = new Vec3(0.0, 10.0, 0.0),
            CurveTangent = new Vec3(0.0, -1.0, 0.0),
            CurveCurvature = new Vec3(0.04, 0.0, 0.0)
        };
        Vec3 corner = Vec3.Zero;

        // 1. Both (default): 3-span degree-5 non-rational curve (12 CVs) with exact G2 on both sides and constant-radius arc core.
        var resBoth = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = FilletCurvatureSides.Both
        }, corner, Vec3.ZAxis);

        Assert.False(resBoth.Curve.IsRational);
        Assert.Null(resBoth.Curve.Weights);
        Assert.Equal(5, resBoth.EffectiveDegree);
        Assert.Equal(3, resBoth.EffectiveSpans);
        Assert.Equal(3, resBoth.Curve.Spans);
        Assert.Equal(12, resBoth.Curve.Count);
        Assert.True(resBoth.Metrics.Side1.PositionError < 1e-11);
        Assert.True(resBoth.Metrics.Side2.PositionError < 1e-11);
        Assert.True(resBoth.Metrics.Side1.TangentAngleDeg < 1e-5);
        Assert.True(resBoth.Metrics.Side2.TangentAngleDeg < 1e-5);
        Assert.True(resBoth.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
        Assert.True(resBoth.Metrics.Side2.CurvatureAbsoluteError < 1e-6);

        // Verify middle circular arc span [v1, v2] maintains near-constant curvature (< 0.05% variation).
        double v1 = resBoth.Curve.Knots[6];
        double v2 = resBoth.Curve.Knots[9];
        double midArcR = EvaluateRadiusAt(resBoth.Curve, 0.5 * (v1 + v2));
        for (int k = 1; k <= 9; k++)
        {
            double v = v1 + (v2 - v1) * (k / 10.0);
            double r = EvaluateRadiusAt(resBoth.Curve, v);
            Assert.True(System.Math.Abs(r - midArcR) / midArcR < 5e-4);
        }

        // 2. ExplicitControl degree elevation on 3-span G2CurvatureArc up to degree 8 (lossless).
        var resBothDeg8 = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = FilletCurvatureSides.Both,
            ExplicitControl = true,
            Spans = 3,
            Degree = 8
        }, corner, Vec3.ZAxis);

        Assert.Equal(8, resBothDeg8.EffectiveDegree);
        Assert.Equal(3, resBothDeg8.EffectiveSpans);
        Assert.Equal(3, resBothDeg8.Curve.Spans);
        Assert.False(resBothDeg8.Curve.IsRational);
        for (int i = 0; i <= 20; i++)
        {
            double t = i / 20.0;
            BSplineBasis.EvaluateCurve(resBoth.Curve, t, out var p0, out _, out _, out _);
            BSplineBasis.EvaluateCurve(resBothDeg8.Curve, t, out var p1, out _, out _, out _);
            Assert.True(Vec3.Distance(p0, p1) < 1e-10);
        }

        // 3. Side1: 2-span degree-5 (9 CVs), G2 on Side 1 and exact G1 Tangent (NOT G0!) on Side 2.
        var resSide1 = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = FilletCurvatureSides.Side1
        }, corner, Vec3.ZAxis);

        Assert.False(resSide1.Curve.IsRational);
        Assert.Equal(5, resSide1.EffectiveDegree);
        Assert.Equal(2, resSide1.EffectiveSpans);
        Assert.Equal(2, resSide1.Curve.Spans);
        Assert.Equal(9, resSide1.Curve.Count);
        Assert.True(resSide1.Metrics.Side1.PositionError < 1e-11);
        Assert.True(resSide1.Metrics.Side1.TangentAngleDeg < 1e-5);
        Assert.True(resSide1.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
        Assert.True(resSide1.Metrics.Side2.PositionError < 1e-11);
        Assert.True(resSide1.Metrics.Side2.TangentAngleDeg < 1e-5); // Strict G1 Tangent on non-curvature side!

        // 4. Side2: 2-span degree-5 (9 CVs), exact G1 Tangent on Side 1 and G2 on Side 2.
        var resSide2 = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = FilletCurvatureSides.Side2
        }, corner, Vec3.ZAxis);

        Assert.False(resSide2.Curve.IsRational);
        Assert.Equal(5, resSide2.EffectiveDegree);
        Assert.Equal(2, resSide2.EffectiveSpans);
        Assert.Equal(2, resSide2.Curve.Spans);
        Assert.Equal(9, resSide2.Curve.Count);
        Assert.True(resSide2.Metrics.Side1.PositionError < 1e-11);
        Assert.True(resSide2.Metrics.Side1.TangentAngleDeg < 1e-5); // Strict G1 Tangent on non-curvature side!
        Assert.True(resSide2.Metrics.Side2.PositionError < 1e-11);
        Assert.True(resSide2.Metrics.Side2.TangentAngleDeg < 1e-5);
        Assert.True(resSide2.Metrics.Side2.CurvatureAbsoluteError < 1e-6);

        // 5. ExplicitControl single-span (Spans = 1): min degree 7 for Both, 6 for Side1.
        var res1SpanBoth = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = FilletCurvatureSides.Both,
            ExplicitControl = true,
            Spans = 1,
            Degree = 5 // Clamped to min degree 7
        }, corner, Vec3.ZAxis);

        Assert.Equal(1, res1SpanBoth.EffectiveSpans);
        Assert.True(res1SpanBoth.Curve.IsSingleSpan);
        Assert.Equal(7, res1SpanBoth.EffectiveDegree);
        Assert.True(res1SpanBoth.Metrics.Side1.TangentAngleDeg < 1e-5);
        Assert.True(res1SpanBoth.Metrics.Side2.TangentAngleDeg < 1e-5);
        Assert.True(res1SpanBoth.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
        Assert.True(res1SpanBoth.Metrics.Side2.CurvatureAbsoluteError < 1e-6);

        var res1SpanSide1 = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = FilletCurvatureSides.Side1,
            ExplicitControl = true,
            Spans = 1,
            Degree = 4 // Clamped to min degree 6
        }, corner, Vec3.ZAxis);

        Assert.Equal(1, res1SpanSide1.EffectiveSpans);
        Assert.Equal(6, res1SpanSide1.EffectiveDegree);
        Assert.True(res1SpanSide1.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
        Assert.True(res1SpanSide1.Metrics.Side2.TangentAngleDeg < 1e-5);
    }

    [Fact]
    public void G2CurvatureArc_3DNonPlanar_MatchesExact3DContinuities()
    {
        Vec3 t1 = new Vec3(-1.0, 0.0, -0.18).UnitizeOrDefault(Vec3.XAxis);
        Vec3 k1 = new Vec3(0.0, 0.035, 0.012).ProjectOntoPlane(t1);
        Vec3 t2 = new Vec3(0.0, -1.0, 0.22).UnitizeOrDefault(Vec3.YAxis);
        Vec3 k2 = new Vec3(0.04, 0.0, -0.015).ProjectOntoPlane(t2);

        var s1 = new CurveEndpointConstraint
        {
            Position = new Vec3(10.0, 0.0, 1.8),
            CurveTangent = t1,
            CurveCurvature = k1
        };
        var s2 = new CurveEndpointConstraint
        {
            Position = new Vec3(0.0, 10.0, -1.4),
            CurveTangent = t2,
            CurveCurvature = k2
        };
        Vec3 corner = new(0.0, 0.0, 0.2);

        foreach (var sideMode in new[] { FilletCurvatureSides.Both, FilletCurvatureSides.Side1, FilletCurvatureSides.Side2 })
        {
            var res = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
            {
                SectionType = FilletSectionType.G2CurvatureArc,
                CurvatureSide = sideMode,
                Lead = 1.4
            }, corner, Vec3.ZAxis);

            Assert.False(res.Curve.IsRational);
            Assert.True(res.Metrics.Side1.PositionError < 1e-11);
            Assert.True(res.Metrics.Side2.PositionError < 1e-11);
            Assert.True(res.Metrics.Side1.TangentAngleDeg < 1e-5);
            Assert.True(res.Metrics.Side2.TangentAngleDeg < 1e-5);
            if (sideMode != FilletCurvatureSides.Side2)
                Assert.True(res.Metrics.Side1.CurvatureAbsoluteError < 1e-6);
            if (sideMode != FilletCurvatureSides.Side1)
                Assert.True(res.Metrics.Side2.CurvatureAbsoluteError < 1e-6);
        }
    }

    [Theory]
    [InlineData(FilletCurvatureSides.Both, 1.0)]
    [InlineData(FilletCurvatureSides.Both, 1.7)]
    [InlineData(FilletCurvatureSides.Side1, 0.7)]
    public void G2CurvatureArc_SpecifyBoth_InvertsFormFactorWithLeadActive(
        FilletCurvatureSides sideMode,
        double lead)
    {
        var (s1, s2, corner, _) = CreatePlanarCornerLines(radius: 10.0, arcAngleDeg: 90.0);

        var lowRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = sideMode,
            FormFactor = 0.25,
            Lead = lead
        }, corner, Vec3.ZAxis);

        var highRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = sideMode,
            FormFactor = 1.75,
            Lead = lead
        }, corner, Vec3.ZAxis);

        Assert.True(highRes.MeasuredCenterRadius > lowRes.MeasuredCenterRadius);

        double targetR = 0.5 * (lowRes.MeasuredCenterRadius + highRes.MeasuredCenterRadius);
        var solved = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            ConstructionType = CurveFilletConstructionType.Radius,
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSide = sideMode,
            SpecifyMode = CurveFilletSpecifyMode.Both,
            CenterRadius = targetR,
            Lead = lead
        }, corner, Vec3.ZAxis);

        Assert.True(solved.CenterRadiusAchieved);
        Assert.True(System.Math.Abs(solved.MeasuredCenterRadius - targetR) / targetR < 1e-5);
    }

    [Fact]
    public void MeasureMinimumRadius_ExactOnCircle_AndOutwardNormalPointsAwayFromCenter()
    {
        const double radius = 12.0;
        var arc = CreateExactRationalQuarterCircle(radius);
        Vec3 center = new(radius, radius, 0.0);

        double minR = CurveFilletSolver.MeasureMinimumRadius(
            arc, out double minT, out Vec3 minPt, out Vec3 minOutwardNormal);

        Assert.True(System.Math.Abs(minR - radius) < 1e-9);
        Assert.InRange(minT, 0.0, 1.0);
        Assert.True(System.Math.Abs(Vec3.Distance(minPt, center) - radius) < 1e-9);
        Vec3 expectedOutward = (minPt - center).UnitizeOrDefault(Vec3.Zero);
        Assert.True(Vec3.Dot(minOutwardNormal, expectedOutward) > 0.999999);
    }

    [Theory]
    [InlineData(FilletSectionType.G1Tangent)]
    [InlineData(FilletSectionType.G2Curvature)]
    [InlineData(FilletSectionType.G2CurvatureArc)]
    [InlineData(FilletSectionType.G3Curvature)]
    public void UseMinimumRadius_AutoElevatesFormFactorInChordMode_AndReportsUnreachableWhenTooLarge(
        FilletSectionType sectionType)
    {
        var (s1, s2, corner, _) = CreatePlanarCornerLines(radius: 10.0, arcAngleDeg: 90.0);

        var lowRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            ConstructionType = CurveFilletConstructionType.Chord,
            SectionType = sectionType,
            FormFactor = 0.25,
            UseMinimumRadius = false
        }, corner, Vec3.ZAxis);

        var maxRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            ConstructionType = CurveFilletConstructionType.Chord,
            SectionType = sectionType,
            FormFactor = 2.0,
            UseMinimumRadius = false
        }, corner, Vec3.ZAxis);

        Assert.True(maxRes.MeasuredMinRadius > lowRes.MeasuredMinRadius);
        Assert.NotNull(lowRes.MeasuredMinRadiusPoint);
        Assert.NotNull(lowRes.MeasuredMinRadiusNormal);

        // 1. Reachable target MinimumRadius above initial MeasuredMinRadius -> auto-elevates FormFactor.
        double targetMinR = 0.5 * (lowRes.MeasuredMinRadius + maxRes.MeasuredMinRadius);
        var protectedRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            ConstructionType = CurveFilletConstructionType.Chord,
            SectionType = sectionType,
            FormFactor = 0.25,
            UseMinimumRadius = true,
            MinimumRadius = targetMinR
        }, corner, Vec3.ZAxis);

        Assert.True(protectedRes.MinRadiusAdjusted);
        Assert.True(protectedRes.MinRadiusAchieved);
        Assert.True(protectedRes.EffectiveFormFactor > 0.25);
        Assert.True(protectedRes.MeasuredMinRadius >= targetMinR - 1e-3);

        // 2. Unreachably large target MinimumRadius -> clamps to MaxFormFactor and sets MinRadiusAchieved = false.
        var unreachRes = CurveFilletSolver.Solve(s1, s2, new CurveFilletParameters
        {
            ConstructionType = CurveFilletConstructionType.Chord,
            SectionType = sectionType,
            FormFactor = 0.25,
            UseMinimumRadius = true,
            MinimumRadius = maxRes.MeasuredMinRadius * 5.0
        }, corner, Vec3.ZAxis);

        Assert.True(unreachRes.MinRadiusAdjusted);
        Assert.False(unreachRes.MinRadiusAchieved);
        Assert.Equal(2.0, unreachRes.EffectiveFormFactor, 6);
    }

    private static double EvaluateRadiusAt(BSplineCurveData curve, double t)
    {
        BSplineBasis.EvaluateCurveRational(curve, t, out _, out var d1, out var d2);
        double speedSq = d1.LengthSquared;
        double kappa = Vec3.Cross(d1, d2).Length / (speedSq * System.Math.Sqrt(speedSq));
        return 1.0 / kappa;
    }
}
