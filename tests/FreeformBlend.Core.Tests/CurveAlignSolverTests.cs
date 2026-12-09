using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class CurveAlignSolverTests
{
    // -------------------------------------------------------------------------
    // Geometry & Target Factories
    // -------------------------------------------------------------------------

    private static BSplineCurveData CreateTestCurve(
        int degree = 5,
        int spans = 1,
        double x0 = 0.0,
        double x1 = 10.0,
        double yOffset = 0.0,
        double zOffset = 0.0,
        double[]? customKnots = null,
        double[]? weights = null,
        Func<double, Vec3>? pointFunc = null)
    {
        int count = degree + spans;
        double[] knots = customKnots ?? BSplineBasis.CreateClampedUniformKnots(degree, spans);
        double[] normKnots = BSplineBasis.NormalizeKnots(knots, degree, count, out _, out _);
        double[] greville = BSplineBasis.ComputeGrevilleAbscissae(count, degree, normKnots);

        var cps = new Vec3[count];
        for (int i = 0; i < count; i++)
        {
            double s = greville[i];
            cps[i] = pointFunc != null
                ? pointFunc(s)
                : new Vec3(x0 + (x1 - x0) * s, yOffset + 0.4 * System.Math.Sin(s * System.Math.PI), zOffset + 0.2 * s * s);
        }

        return new BSplineCurveData
        {
            Degree = degree,
            Knots = knots,
            ControlPoints = cps,
            Weights = weights
        };
    }

    /// <summary>
    /// Analytic twisted 3D space curve target:
    /// C(s) = (s, 0.04 * s^2 + 0.005 * s^3, 0.02 * s^2 - 0.006 * s^3) evaluated at s = s0.
    /// Non-zero curvature and non-zero torsion (3D curvature derivative).
    /// </summary>
    private static CurveAlignMasterTarget CreateTwistedSpaceCurveTarget(double s0 = 0.0, Vec3? positionShift = null)
    {
        Vec3 pos = new Vec3(
            s0,
            0.04 * s0 * s0 + 0.005 * s0 * s0 * s0,
            0.02 * s0 * s0 - 0.006 * s0 * s0 * s0) + (positionShift ?? Vec3.Zero);

        Vec3 d1 = new(1.0, 0.08 * s0 + 0.015 * s0 * s0, 0.04 * s0 - 0.018 * s0 * s0);
        Vec3 d2 = new(0.0, 0.08 + 0.030 * s0, 0.04 - 0.036 * s0);
        Vec3 d3 = new(0.0, 0.030, -0.036);

        CurveEndpointConstraint.ComputeCurveDifferential(d1, d2, d3, out Vec3 tan, out Vec3 curv, out Vec3 derivPerp);
        return new CurveAlignMasterTarget
        {
            Kind = CurveAlignMasterKind.Curve,
            Position = pos,
            CurveTangent = tan,
            CurveCurvature = curv,
            CurveCurvatureDerivPerp = derivPerp
        };
    }

    /// <summary>
    /// Analytic doubly-curved polynomial surface with non-zero 2nd &amp; 3rd partials:
    /// S(u, v) = (u, v, a*u^2 + b*u*v + c*v^2 + d*u^3 + e*u^2*v + f*u*v^2 + g*v^3).
    /// </summary>
    private static CurveAlignMasterTarget CreatePolynomialSurfaceTarget(
        double u,
        double v,
        CurveAlignMasterKind kind = CurveAlignMasterKind.SurfaceInterior,
        Vec3? resolvedProjectionVector = null)
    {
        const double a = 0.035;
        const double b = -0.022;
        const double c = 0.028;
        const double d = 0.0045;
        const double e = -0.0030;
        const double f = 0.0025;
        const double g = -0.0038;

        double z = a * u * u + b * u * v + c * v * v
                 + d * u * u * u + e * u * u * v + f * u * v * v + g * v * v * v;
        double zu = 2 * a * u + b * v + 3 * d * u * u + 2 * e * u * v + f * v * v;
        double zv = b * u + 2 * c * v + e * u * u + 2 * f * u * v + 3 * g * v * v;
        double zuu = 2 * a + 6 * d * u + 2 * e * v;
        double zuv = b + 2 * e * u + 2 * f * v;
        double zvv = 2 * c + 2 * f * u + 6 * g * v;
        double zuuu = 6 * d;
        double zuuv = 2 * e;
        double zuvv = 2 * f;
        double zvvv = 6 * g;

        Vec3 pt = new(u, v, z);
        Vec3 su = new(1.0, 0.0, zu);
        Vec3 sv = new(0.0, 1.0, zv);
        Vec3 suu = new(0.0, 0.0, zuu);
        Vec3 suv = new(0.0, 0.0, zuv);
        Vec3 svv = new(0.0, 0.0, zvv);
        Vec3 suuu = new(0.0, 0.0, zuuu);
        Vec3 suuv = new(0.0, 0.0, zuuv);
        Vec3 suvv = new(0.0, 0.0, zuvv);
        Vec3 svvv = new(0.0, 0.0, zvvv);

        var sf = SurfaceDifferentialFrame.FromPartials(
            su, sv, suu, suv, svv, suuu, suuv, suvv, svvv,
            edgeTangent: sv.UnitizeOrDefault(Vec3.YAxis),
            outwardCrossTangent: su.UnitizeOrDefault(Vec3.XAxis));

        CurveEndpointConstraint.ComputeCurveDifferential(sv, svv, svvv, out Vec3 eTan, out Vec3 eCurv, out Vec3 eDeriv);

        return new CurveAlignMasterTarget
        {
            Kind = kind,
            Position = pt,
            CurveTangent = eTan,
            CurveCurvature = eCurv,
            CurveCurvatureDerivPerp = eDeriv,
            SurfaceFrame = sf,
            ResolvedProjectionVector = resolvedProjectionVector
        };
    }

    /// <summary>
    /// Analytic right circular cylinder S(u, v) = (R*sin(u), v, R*(cos(u) - 1)) with radius R.
    /// Exact normal curvature along U is -1/R, along V is 0.
    /// </summary>
    private static CurveAlignMasterTarget CreateCylinderSurfaceTarget(
        double u,
        double v,
        double radius = 15.0,
        Vec3? resolvedProjectionVector = null)
    {
        double su_s = System.Math.Sin(u);
        double cu_c = System.Math.Cos(u);

        Vec3 pt = new(radius * su_s, v, radius * (cu_c - 1.0));
        Vec3 su = new(radius * cu_c, 0.0, -radius * su_s);
        Vec3 sv = new(0.0, 1.0, 0.0);
        Vec3 suu = new(-radius * su_s, 0.0, -radius * cu_c);
        Vec3 suv = Vec3.Zero;
        Vec3 svv = Vec3.Zero;
        Vec3 suuu = new(-radius * cu_c, 0.0, radius * su_s);
        Vec3 suuv = Vec3.Zero;
        Vec3 suvv = Vec3.Zero;
        Vec3 svvv = Vec3.Zero;

        var sf = SurfaceDifferentialFrame.FromPartials(
            su, sv, suu, suv, svv, suuu, suuv, suvv, svvv,
            edgeTangent: sv,
            outwardCrossTangent: su.UnitizeOrDefault(Vec3.XAxis));

        return new CurveAlignMasterTarget
        {
            Kind = CurveAlignMasterKind.SurfaceInterior,
            Position = pt,
            CurveTangent = su.UnitizeOrDefault(Vec3.XAxis),
            SurfaceFrame = sf,
            ResolvedProjectionVector = resolvedProjectionVector
        };
    }

    private static void EvaluateSolvedEndpoint(
        BSplineCurveData curve,
        bool alignAtEnd,
        out Vec3 pos,
        out Vec3 tan,
        out Vec3 curv,
        out Vec3 curvDerivPerp)
    {
        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];
        double t = alignAtEnd ? tMax : tMin;
        BSplineBasis.EvaluateCurveRational(curve, t, out pos, out Vec3 d1, out Vec3 d2, out Vec3 d3);
        if (alignAtEnd)
        {
            d1 = -d1;
            d3 = -d3;
        }
        CurveEndpointConstraint.ComputeCurveDifferential(d1, d2, d3, out tan, out curv, out curvDerivPerp);
    }

    // -------------------------------------------------------------------------
    // 1. Curve -> Curve G0 / G1 / G2 / G3 (Start & End, 3D Twisted Space Curve)
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CurveToCurve_G0_MatchesPositionExactly(bool alignAtEnd)
    {
        var input = alignAtEnd
            ? CreateTestCurve(degree: 3, spans: 1, x0: -10.0, x1: 0.5, yOffset: 1.5, zOffset: -0.7)
            : CreateTestCurve(degree: 3, spans: 1, x0: 0.5, x1: 10.5, yOffset: 1.5, zOffset: -0.7);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.0, positionShift: new Vec3(0.0, 0.2, 0.3));

        var result = CurveAlignSolver.Solve(input, alignAtEnd, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G0
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Curve);
        Assert.NotNull(result.Diagnostics);
        Assert.True(result.Diagnostics!.PositionError < 1e-10);

        EvaluateSolvedEndpoint(result.Curve!, alignAtEnd, out Vec3 p, out _, out _, out _);
        Assert.True(Vec3.Distance(p, target.Position) < 1e-10);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CurveToCurve_G1_MatchesPositionAndTangent(bool alignAtEnd)
    {
        var input = alignAtEnd
            ? CreateTestCurve(degree: 3, spans: 2, x0: -10.0, x1: -0.2, yOffset: 1.2)
            : CreateTestCurve(degree: 3, spans: 2, x0: 0.2, x1: 10.0, yOffset: 1.2);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.5);

        var result = CurveAlignSolver.Solve(input, alignAtEnd, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G1
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);

        EvaluateSolvedEndpoint(result.Curve!, alignAtEnd, out Vec3 p, out Vec3 tEval, out _, out _);
        Assert.True(Vec3.Distance(p, target.Position) < 1e-10);
        Assert.True(Vec3.AngleDegrees(tEval, target.CurveTangent) < 1e-8);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CurveToCurve_G2_MatchesPositionTangentAnd3DCurvature(bool alignAtEnd)
    {
        var input = alignAtEnd
            ? CreateTestCurve(degree: 4, spans: 2, x0: -12.0, x1: 0.0, yOffset: 0.8, zOffset: 0.5)
            : CreateTestCurve(degree: 4, spans: 2, x0: 0.0, x1: 12.0, yOffset: 0.8, zOffset: 0.5);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.2);

        var result = CurveAlignSolver.Solve(input, alignAtEnd, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureAliasError < 1e-8);

        EvaluateSolvedEndpoint(result.Curve!, alignAtEnd, out _, out _, out Vec3 kEval, out _);
        Assert.True(Vec3.Distance(kEval, target.CurveCurvature) < 1e-9);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CurveToCurve_G3_TwistedSpaceCurve_MatchesTorsionAndCurvatureRate(bool alignAtEnd)
    {
        var input = alignAtEnd
            ? CreateTestCurve(degree: 5, spans: 2, x0: -15.0, x1: 0.0, yOffset: 1.0, zOffset: -0.4)
            : CreateTestCurve(degree: 5, spans: 2, x0: 0.0, x1: 15.0, yOffset: 1.0, zOffset: -0.4);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.8);

        var result = CurveAlignSolver.Solve(input, alignAtEnd, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);

        EvaluateSolvedEndpoint(result.Curve!, alignAtEnd, out _, out Vec3 tEval, out Vec3 kEval, out Vec3 kDerivEval);
        Assert.True(Vec3.AngleDegrees(tEval, target.CurveTangent) < 1e-8);
        Assert.True(Vec3.Distance(kEval, target.CurveCurvature) < 1e-9);
        Assert.True(Vec3.Distance(kDerivEval, target.CurveCurvatureDerivPerp) < 1e-8);
    }

    [Fact]
    public void UnnormalizedLargeKnotDomain_PreservedExactlyOnStartAndEnd()
    {
        double[] bigKnots = BSplineBasis.CreateClampedUniformKnots(5, 2);
        for (int i = 0; i < bigKnots.Length; i++)
            bigKnots[i] = 100.0 + bigKnots[i] * 5000.0;

        var input = CreateTestCurve(degree: 5, spans: 2, x0: 0.0, x1: 20.0, customKnots: bigKnots);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.0);

        foreach (bool alignAtEnd in new[] { false, true })
        {
            var result = CurveAlignSolver.Solve(input, alignAtEnd, target, new CurveAlignParameters
            {
                Continuity = ContinuityOrder.G3
            });

            Assert.True(result.Success, result.ErrorMessage);
            var outCurve = result.Curve!;
            Assert.Equal(100.0, outCurve.Knots[outCurve.Degree], 8);
            Assert.Equal(5100.0, outCurve.Knots[outCurve.Count], 8);
            Assert.True(result.Diagnostics!.CurvatureRateError < 1e-8);
        }
    }

    // -------------------------------------------------------------------------
    // 2. Curve -> Surface UV Mode (Auto / U / V) & Surface Edge
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(CurveSurfaceUvDirection.Auto)]
    [InlineData(CurveSurfaceUvDirection.U)]
    [InlineData(CurveSurfaceUvDirection.V)]
    public void CurveToSurface_UVMode_G3_MatchesExactIsoparmDifferential(CurveSurfaceUvDirection uvDir)
    {
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 1.0, x1: 12.0, yOffset: 0.5, zOffset: 0.2);
        var target = CreatePolynomialSurfaceTarget(u: 1.0, v: 0.5);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            SurfaceAlignMode = CurveSurfaceAlignMode.UV,
            SurfaceUvDirection = uvDir
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.IsSurfaceTarget);
        Assert.True(result.Diagnostics.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);

        EvaluateSolvedEndpoint(result.Curve!, false, out _, out Vec3 tEval, out Vec3 kEval, out Vec3 kDerivEval);
        var sf = target.SurfaceFrame!;
        double kSlaveN = Vec3.Dot(kEval, sf.SurfaceNormal);
        double kMasterN = sf.NormalCurvatureAlong(tEval);
        Assert.True(System.Math.Abs(kSlaveN - kMasterN) < 1e-9);

        double rateSlaveN = Vec3.Dot(kDerivEval, sf.SurfaceNormal);
        double rateMasterN = sf.EvaluateNormalThirdDerivative(tEval, kEval);
        Assert.True(System.Math.Abs(rateSlaveN - rateMasterN) < 1e-8);

        if (uvDir == CurveSurfaceUvDirection.U)
            Assert.True(System.Math.Abs(Vec3.Dot(tEval, sf.Su.UnitizeOrDefault(Vec3.XAxis))) > 0.999999);
        if (uvDir == CurveSurfaceUvDirection.V)
            Assert.True(System.Math.Abs(Vec3.Dot(tEval, sf.Sv.UnitizeOrDefault(Vec3.YAxis))) > 0.999999);
    }

    [Fact]
    public void CurveToSurfaceEdge_UVAuto_CrossingApproachSelectsCrossingIsoparm()
    {
        // Surface edge runs along V (Y axis); curve departs along +X (U direction).
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 1.0, x1: 11.0, yOffset: 0.5);
        var target = CreatePolynomialSurfaceTarget(u: 1.0, v: 0.5, kind: CurveAlignMasterKind.SurfaceEdgeOrIsoparm);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            SurfaceAlignMode = CurveSurfaceAlignMode.UV,
            SurfaceUvDirection = CurveSurfaceUvDirection.Auto
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.IsSurfaceTarget);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);

        // Must have selected the U isoparm (crossing the V edge), not the V edge tangent!
        Vec3 uHat = target.SurfaceFrame!.Su.UnitizeOrDefault(Vec3.XAxis);
        Assert.True(Vec3.Dot(result.ResolvedReferenceAxis, uHat) > 0.999999);
    }

    [Fact]
    public void CurveToCylinder_UVMode_G2_MatchesExactNormalCurvature()
    {
        double radius = 20.0;
        var input = CreateTestCurve(degree: 4, spans: 1, x0: 0.0, x1: 12.0);
        var target = CreateCylinderSurfaceTarget(u: 0.25, v: 2.0, radius: radius);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            SurfaceAlignMode = CurveSurfaceAlignMode.UV,
            SurfaceUvDirection = CurveSurfaceUvDirection.U
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.CurvatureAbsoluteError < 1e-9);

        EvaluateSolvedEndpoint(result.Curve!, false, out _, out _, out Vec3 kEval, out _);
        double kn = Vec3.Dot(kEval, target.SurfaceFrame!.SurfaceNormal);
        Assert.Equal(-1.0 / radius, kn, 8);
    }

    // -------------------------------------------------------------------------
    // 3. Curve -> Surface Vector Mode (Alias 2026 Silhouette Preservation)
    // -------------------------------------------------------------------------

    [Fact]
    public void CurveToSurface_VectorMode_G3_Preserves2DSilhouetteAndMatchesSurface()
    {
        // Input curve approaches at an oblique 35-degree angle in XY, viewed along +Z (Top view projection).
        double angle = 35.0 * System.Math.PI / 180.0;
        Vec3 dir = new(System.Math.Cos(angle), System.Math.Sin(angle), 0.15);
        var input = CreateTestCurve(
            degree: 5,
            spans: 1,
            pointFunc: s => new Vec3(1.0, 0.5, 0.2) + dir * (10.0 * s));

        Vec3 viewProj = Vec3.ZAxis;
        var target = CreatePolynomialSurfaceTarget(u: 1.0, v: 0.5, resolvedProjectionVector: viewProj);

        // Compute the silhouette plane normal N_sil = unit(d_vec x t_in).
        BSplineBasis.EvaluateCurveRational(input, 0.0, out _, out Vec3 d1Orig, out _, out _);
        Vec3 tIn = d1Orig.UnitizeOrDefault(Vec3.XAxis);
        Vec3 nSil = Vec3.Cross(viewProj, tIn).UnitizeOrDefault(Vec3.YAxis);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            SurfaceAlignMode = CurveSurfaceAlignMode.Vector
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.IsSurfaceTarget);
        Assert.True(result.Diagnostics.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-8);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-7);

        // CRITICAL Alias 2026 invariant: CVs 0..3 MUST lie strictly in the silhouette plane
        // so the curve's 2D silhouette when viewed along viewProj does not shift!
        var cps = result.Curve!.ControlPoints;
        for (int j = 1; j <= 3; j++)
        {
            double outOfSilhouettePlane = System.Math.Abs(Vec3.Dot(cps[j] - cps[0], nSil));
            Assert.True(outOfSilhouettePlane < 1e-9, $"CV {j} drifted {outOfSilhouettePlane} out of silhouette plane.");
        }

        // Also independently verify exact surface G2 normal curvature & G3 normal rate.
        EvaluateSolvedEndpoint(result.Curve!, false, out _, out Vec3 tEval, out Vec3 kEval, out Vec3 kDerivEval);
        var sf = target.SurfaceFrame!;
        Assert.True(System.Math.Abs(Vec3.Dot(tEval, sf.SurfaceNormal)) < 1e-10);
        Assert.True(System.Math.Abs(Vec3.Dot(kEval, sf.SurfaceNormal) - sf.NormalCurvatureAlong(tEval)) < 1e-8);
        Assert.True(System.Math.Abs(Vec3.Dot(kDerivEval, sf.SurfaceNormal) - sf.EvaluateNormalThirdDerivative(tEval, kEval)) < 1e-7);
    }

    [Fact]
    public void CurveToSurface_VectorMode_ParallelToInputTangent_EmitsWarningAndFallsBackSafely()
    {
        var input = CreateTestCurve(degree: 5, spans: 1, pointFunc: s => new Vec3(1.0 + 10.0 * s, 0.5, 0.0));
        // Projection vector strictly parallel to input departure tangent (+X).
        var target = CreatePolynomialSurfaceTarget(u: 1.0, v: 0.5, resolvedProjectionVector: Vec3.XAxis);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            SurfaceAlignMode = CurveSurfaceAlignMode.Vector
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Contains(result.Warnings, w => w.Contains("parallel", StringComparison.OrdinalIgnoreCase));
        Assert.True(result.Diagnostics!.CurvatureAbsoluteError < 1e-8);
    }

    [Fact]
    public void CurveToSurface_VectorMode_GrazingSilhouettePlane_ClampsDenominatorAndWarns()
    {
        // Input curve goes nearly along +X; surface normal is nearly +Z;
        // projection vector is nearly +Y so silhouette plane (span of +X and +Y) is nearly coplanar with tangent plane!
        var input = CreateTestCurve(degree: 5, spans: 1, pointFunc: s => new Vec3(0.0 + 10.0 * s, 0.0, 0.0));
        Vec3 nearlyInTangentPlane = new Vec3(0.0, 0.998, 0.05).UnitizeOrDefault(Vec3.YAxis);
        var target = CreateCylinderSurfaceTarget(u: 0.0, v: 0.0, radius: 15.0, resolvedProjectionVector: nearlyInTangentPlane);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            SurfaceAlignMode = CurveSurfaceAlignMode.Vector
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Contains(result.Warnings, w => w.Contains("grazing", StringComparison.OrdinalIgnoreCase));
        foreach (var cp in result.Curve!.ControlPoints)
            Assert.True(cp.IsFinite);
    }

    [Fact]
    public void CurveToSurface_VectorNormal_G3_ProjectsOrthogonallyAndMatchesNormalSectionWithZeroGeodesicTwist()
    {
        // Oblique 3D approach onto doubly-curved surface using Vector = Normal (no external projection vector passed).
        double angle = 42.0 * System.Math.PI / 180.0;
        Vec3 dir = new(System.Math.Cos(angle), System.Math.Sin(angle), 0.35);
        var input = CreateTestCurve(
            degree: 5,
            spans: 1,
            pointFunc: s => new Vec3(1.0, 0.5, 0.2) + dir * (10.0 * s));

        var target = CreatePolynomialSurfaceTarget(u: 1.0, v: 0.5, resolvedProjectionVector: null);
        var sf = target.SurfaceFrame!;
        Vec3 surfN = sf.SurfaceNormal;

        BSplineBasis.EvaluateCurveRational(input, 0.0, out _, out Vec3 d1Orig, out _, out _);
        Vec3 tIn = d1Orig.UnitizeOrDefault(Vec3.XAxis);
        Vec3 expectedTan = tIn.ProjectOntoPlane(surfN).UnitizeOrDefault(Vec3.XAxis);
        Vec3 normalPlaneNormal = Vec3.Cross(surfN, expectedTan).UnitizeOrDefault(Vec3.YAxis);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            SurfaceAlignMode = CurveSurfaceAlignMode.Vector,
            VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Normal)
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Empty(result.Warnings);
        Assert.True(result.Diagnostics!.IsSurfaceTarget);
        Assert.True(result.Diagnostics.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-8);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-7);

        // G1 tangent matches exact orthogonal projection onto surface tangent plane.
        Assert.True(Vec3.Distance(result.ResolvedReferenceAxis, expectedTan) < 1e-10);

        // G2 & G3 match exact normal section with zero geodesic curvature and zero geodesic twist.
        EvaluateSolvedEndpoint(result.Curve!, false, out _, out Vec3 tEval, out Vec3 kEval, out Vec3 kDerivEval);
        double kappaN = sf.NormalCurvatureAlong(tEval);
        double rateN = sf.EvaluateNormalThirdDerivative(tEval, kEval);
        Assert.True(Vec3.Distance(kEval, surfN * kappaN) < 1e-8);
        Assert.True(System.Math.Abs(Vec3.Dot(kEval, normalPlaneNormal)) < 1e-9);
        Assert.True(Vec3.Distance(kDerivEval, surfN * rateN) < 1e-7);
        Assert.True(System.Math.Abs(Vec3.Dot(kDerivEval, normalPlaneNormal)) < 1e-8);

        // CVs 0..3 stay strictly in the normal plane spanned by (expectedTan, surfN).
        var cps = result.Curve!.ControlPoints;
        for (int j = 1; j <= 3; j++)
            Assert.True(System.Math.Abs(Vec3.Dot(cps[j] - cps[0], normalPlaneNormal)) < 1e-9);
    }

    [Fact]
    public void CurveToSurface_VectorNormal_PerpendicularApproach_EmitsWarningAndFallsBackSafely()
    {
        var target = CreatePolynomialSurfaceTarget(u: 1.0, v: 0.5, resolvedProjectionVector: null);
        Vec3 surfN = target.SurfaceFrame!.SurfaceNormal;

        // Curve departs directly along the surface normal (perpendicular to the surface).
        var input = CreateTestCurve(
            degree: 5,
            spans: 1,
            pointFunc: s => target.Position + surfN * (10.0 * s));

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            SurfaceAlignMode = CurveSurfaceAlignMode.Vector,
            VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Normal)
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Contains(result.Warnings, w => w.Contains("perpendicular", StringComparison.OrdinalIgnoreCase));
        Assert.True(result.Diagnostics!.CurvatureAbsoluteError < 1e-8);
        foreach (var cp in result.Curve!.ControlPoints)
            Assert.True(cp.IsFinite);
    }

    [Fact]
    public void CurveToSurface_VectorPicked_UnsetDirection_EmitsPickWarning()
    {
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 1.0, x1: 11.0, yOffset: 0.5);
        var target = CreatePolynomialSurfaceTarget(u: 1.0, v: 0.5, resolvedProjectionVector: null);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            SurfaceAlignMode = CurveSurfaceAlignMode.Vector,
            VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Picked)
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Contains(result.Warnings, w => w.Contains("No picked vector set yet", StringComparison.OrdinalIgnoreCase));
    }

    // -------------------------------------------------------------------------
    // 4. Signed Scales (Negative G1 / Zero & Negative G2 / Negative G3) & AutoScale
    // -------------------------------------------------------------------------

    [Fact]
    public void SignedNegativeTangentScale_ReversesDepartureSmoothlyAndPreservesG2G3()
    {
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 0.0, x1: 10.0);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.0);

        var posRes = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            TangentScale = 1.0
        });
        var negRes = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            TangentScale = -1.0
        });

        Assert.True(posRes.Success && negRes.Success);
        // Fixed reference axis stays identical regardless of TangentScale sign!
        Assert.True(Vec3.Distance(posRes.ResolvedReferenceAxis, negRes.ResolvedReferenceAxis) < 1e-12);

        // CV 1 flips to negative side of fixed reference axis.
        double dotPos = Vec3.Dot(posRes.Curve!.ControlPoints[1] - posRes.Curve.ControlPoints[0], posRes.ResolvedReferenceAxis);
        double dotNeg = Vec3.Dot(negRes.Curve!.ControlPoints[1] - negRes.Curve.ControlPoints[0], negRes.ResolvedReferenceAxis);
        Assert.True(dotPos > 0.0);
        Assert.True(dotNeg < 0.0);
        Assert.Equal(dotPos, -dotNeg, 8);

        // G1 (coplanar 180 deg allowed when TangentScale < 0), G2, and G3 errors remain machine-zero!
        Assert.True(negRes.Diagnostics!.TangentAngleDeg < 1e-8);
        Assert.True(negRes.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(negRes.Diagnostics.CurvatureRateError < 1e-8);
    }

    [Fact]
    public void TinyTangentScaleNearZero_ClampedToSafeMinimumMagnitude()
    {
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 0.0, x1: 10.0);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.0);

        var resNegTiny = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            TangentScale = -0.001
        });
        var resPosZero = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            TangentScale = 0.0
        });

        Assert.True(resNegTiny.Success && resPosZero.Success);
        double arm01 = resNegTiny.BaseArmLengths.Arm01;
        double dNeg = Vec3.Dot(resNegTiny.Curve!.ControlPoints[1] - resNegTiny.Curve.ControlPoints[0], resNegTiny.ResolvedReferenceAxis);
        double dPos = Vec3.Dot(resPosZero.Curve!.ControlPoints[1] - resPosZero.Curve.ControlPoints[0], resPosZero.ResolvedReferenceAxis);
        Assert.Equal(-0.02 * arm01, dNeg, 8);
        Assert.Equal(0.02 * arm01, dPos, 8);
        Assert.True(resNegTiny.Diagnostics!.CurvatureAbsoluteError < 1e-8);
        Assert.True(resPosZero.Diagnostics!.CurvatureAbsoluteError < 1e-8);
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(-0.75)]
    [InlineData(2.2)]
    public void SignedCurvatureAndG3Scales_PreserveExactG2AndG3(double scale)
    {
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 0.0, x1: 10.0);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.2);

        var result = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            TangentScale = 1.3,
            CurvatureScale = scale,
            G3Scale = -scale
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);

        // Verify exact CV2 tangential spacing = Arm12 * CurvatureScale.
        var cps = result.Curve!.ControlPoints;
        double tan12 = Vec3.Dot(cps[2] - cps[1], result.ResolvedReferenceAxis);
        Assert.Equal(result.BaseArmLengths.Arm12 * scale, tan12, 8);
    }

    [Fact]
    public void AutoScaleG2_And_AutoScaleG3_PropagateProportionallyAndRespectMutualExclusion()
    {
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 0.0, x1: 10.0);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.5);

        // AutoScaleG2: effS2 = s2 * |s1|, effS3 = s3 * |s1|.
        var pG2 = new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            TangentScale = 2.0,
            CurvatureScale = 1.5,
            G3Scale = 1.2,
            AutoScaleG2 = true,
            AutoScaleG3 = false
        };
        Assert.True(pG2.EffectiveAutoScaleG2);
        Assert.False(pG2.EffectiveAutoScaleG3);

        var rG2 = CurveAlignSolver.Solve(input, false, target, pG2);
        Assert.True(rG2.Success);
        Assert.Equal(rG2.BaseArmLengths.Arm12 * (1.5 * 2.0), Vec3.Dot(rG2.Curve!.ControlPoints[2] - rG2.Curve.ControlPoints[1], rG2.ResolvedReferenceAxis), 8);
        Assert.Equal(rG2.BaseArmLengths.Arm23 * (1.2 * 2.0), Vec3.Dot(rG2.Curve.ControlPoints[3] - rG2.Curve.ControlPoints[2], rG2.ResolvedReferenceAxis), 8);

        // AutoScaleG3 takes precedence when both booleans are true: effS2 = s2, effS3 = s3 * |s1| * |s2|.
        var pG3 = pG2 with { AutoScaleG3 = true };
        Assert.True(pG3.EffectiveAutoScaleG3);
        Assert.False(pG3.EffectiveAutoScaleG2);

        var rG3 = CurveAlignSolver.Solve(input, false, target, pG3);
        Assert.True(rG3.Success);
        Assert.Equal(rG3.BaseArmLengths.Arm12 * 1.5, Vec3.Dot(rG3.Curve!.ControlPoints[2] - rG3.Curve.ControlPoints[1], rG3.ResolvedReferenceAxis), 8);
        Assert.Equal(rG3.BaseArmLengths.Arm23 * (1.2 * 2.0 * 1.5), Vec3.Dot(rG3.Curve.ControlPoints[3] - rG3.Curve.ControlPoints[2], rG3.ResolvedReferenceAxis), 8);
    }

    // -------------------------------------------------------------------------
    // 5. LockPositionCv & FlipMasterDirection
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void LockPositionCv_LeavesEndpointBitwiseUnchangedWhileMatchingG1G2G3(bool alignAtEnd)
    {
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 2.0, x1: 12.0, yOffset: 3.0, zOffset: -1.5);
        Vec3 originalEndPt = alignAtEnd ? input.ControlPoints[^1] : input.ControlPoints[0];
        var target = CreateTwistedSpaceCurveTarget(s0: 0.0);

        var result = CurveAlignSolver.Solve(input, alignAtEnd, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            LockPositionCv = true
        });

        Assert.True(result.Success, result.ErrorMessage);
        Vec3 newEndPt = alignAtEnd ? result.Curve!.ControlPoints[^1] : result.Curve!.ControlPoints[0];
        Assert.Equal(originalEndPt.X, newEndPt.X);
        Assert.Equal(originalEndPt.Y, newEndPt.Y);
        Assert.Equal(originalEndPt.Z, newEndPt.Z);

        // Position error is intentionally non-zero, while G1/G2/G3 derivatives match target!
        Assert.True(result.Diagnostics!.PositionError > 1.0);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);
    }

    [Fact]
    public void FlipMasterDirection_FlipsTangent180DegAndPreservesG2G3()
    {
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 0.0, x1: 10.0);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.0);

        var rNormal = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            FlipMasterDirection = false
        });
        var rFlipped = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            FlipMasterDirection = true
        });

        Assert.True(rNormal.Success && rFlipped.Success);
        Assert.True(Vec3.Dot(rNormal.ResolvedReferenceAxis, rFlipped.ResolvedReferenceAxis) < -0.999999);
        Assert.True(rFlipped.Diagnostics!.TangentAngleDeg < 1e-8);
        Assert.True(rFlipped.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(rFlipped.Diagnostics.CurvatureRateError < 1e-8);
    }

    // -------------------------------------------------------------------------
    // 6. Rational Weighted NURBS Curves & MakeNonRational
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RationalWeightedCurve_PreservesWeightsAndMatchesExactG3(bool alignAtEnd)
    {
        double[] weights = { 1.0, 0.72, 1.45, 0.85, 1.30, 1.0 };
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 0.0, x1: 12.0, weights: weights);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.4);

        var result = CurveAlignSolver.Solve(input, alignAtEnd, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            TangentScale = 1.15,
            CurvatureScale = 0.9,
            G3Scale = 1.05
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Curve!.IsRational);
        Assert.Equal(weights.Length, result.Curve.Weights!.Length);
        for (int i = 0; i < weights.Length; i++)
            Assert.Equal(weights[i], result.Curve.Weights[i], 12);

        // Verify exact rational G0/G1/G2/G3 via independent rational evaluator!
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);

        EvaluateSolvedEndpoint(result.Curve, alignAtEnd, out Vec3 p, out Vec3 tEval, out Vec3 kEval, out Vec3 kDerivEval);
        Assert.True(Vec3.Distance(p, target.Position) < 1e-10);
        Assert.True(Vec3.AngleDegrees(tEval, target.CurveTangent) < 1e-8);
        Assert.True(Vec3.Distance(kEval, target.CurveCurvature) < 1e-9);
        Assert.True(Vec3.Distance(kDerivEval, target.CurveCurvatureDerivPerp) < 1e-8);
    }

    [Fact]
    public void RationalWeightedCurve_VectorModeSurfaceG3_PreservesWeightsAndSilhouette()
    {
        double[] weights = { 1.0, 0.8, 1.35, 0.9, 1.2, 1.0 };
        double angle = 28.0 * System.Math.PI / 180.0;
        Vec3 dir = new(System.Math.Cos(angle), System.Math.Sin(angle), 0.1);
        var input = CreateTestCurve(
            degree: 5,
            spans: 1,
            weights: weights,
            pointFunc: s => new Vec3(0.5, 0.5, 0.1) + dir * (10.0 * s));

        Vec3 viewProj = Vec3.ZAxis;
        var target = CreatePolynomialSurfaceTarget(u: 0.5, v: 0.5, resolvedProjectionVector: viewProj);

        BSplineBasis.EvaluateCurveRational(input, 0.0, out _, out Vec3 d1Orig, out _, out _);
        Vec3 nSil = Vec3.Cross(viewProj, d1Orig.UnitizeOrDefault(Vec3.XAxis)).UnitizeOrDefault(Vec3.YAxis);

        var result = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            SurfaceAlignMode = CurveSurfaceAlignMode.Vector
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Curve!.IsRational);
        Assert.True(result.Diagnostics!.CurvatureAbsoluteError < 1e-8);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-7);

        for (int j = 1; j <= 3; j++)
            Assert.True(System.Math.Abs(Vec3.Dot(result.Curve.ControlPoints[j] - result.Curve.ControlPoints[0], nSil)) < 1e-9);
    }

    [Fact]
    public void MakeNonRational_StripsWeightsAndMatchesG3()
    {
        double[] weights = { 1.0, 0.7, 1.5, 0.85, 1.2, 1.0 };
        var input = CreateTestCurve(degree: 5, spans: 1, x0: 0.0, x1: 10.0, weights: weights);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.0);

        var result = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            MakeNonRational = true
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.False(result.Curve!.IsRational);
        Assert.Null(result.Curve.Weights);
        Assert.True(result.Diagnostics!.CurvatureRateError < 1e-8);
    }

    // -------------------------------------------------------------------------
    // 7. Blending (Extra CVs + Blend Factor) & Opposite End Lock
    // -------------------------------------------------------------------------

    [Fact]
    public void Blending_BlendFactorIsStrictlyMonotonicOnInteriorCvs()
    {
        // 8 CVs (deg 3, 5 spans) shifted significantly at start so interior CVs respond to Blending.
        var input = CreateTestCurve(degree: 3, spans: 5, x0: 0.0, x1: 10.0, yOffset: 3.0, zOffset: 1.5);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.0);

        var rNeg = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G1,
            Blending = true,
            ExtraCvs = 4,
            BlendFactor = -0.8,
            OppositeEndLock = 0
        });
        var rZero = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G1,
            Blending = true,
            ExtraCvs = 4,
            BlendFactor = 0.0,
            OppositeEndLock = 0
        });
        var rPos = CurveAlignSolver.Solve(input, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G1,
            Blending = true,
            ExtraCvs = 4,
            BlendFactor = 0.8,
            OppositeEndLock = 0
        });

        Assert.True(rNeg.Success && rZero.Success && rPos.Success);

        // Interior CV index 3: BlendFactor < 0 retains MORE displacement than 0, which retains MORE than +0.8.
        double dNeg = Vec3.Distance(rNeg.Curve!.ControlPoints[3], input.ControlPoints[3]);
        double dZero = Vec3.Distance(rZero.Curve!.ControlPoints[3], input.ControlPoints[3]);
        double dPos = Vec3.Distance(rPos.Curve!.ControlPoints[3], input.ControlPoints[3]);

        Assert.True(dNeg > dZero && dZero > dPos && dPos > 0.0,
            $"Expected monotonic interior displacement dNeg({dNeg}) > dZero({dZero}) > dPos({dPos}) > 0.");

        // Opposite endpoint (index 7) stays bitwise locked (OppositeEndLock = 0).
        Assert.Equal(input.ControlPoints[^1], rNeg.Curve.ControlPoints[^1]);
        Assert.Equal(input.ControlPoints[^1], rZero.Curve.ControlPoints[^1]);
        Assert.Equal(input.ControlPoints[^1], rPos.Curve.ControlPoints[^1]);
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(1, 2)]
    [InlineData(2, 3)]
    public void OppositeEndLock_LeavesLockedOppositeCvsBitwiseUnchanged(int oppLock, int expectedLockedCount)
    {
        // 9 CVs (deg 3, 6 spans) so G2 (3 CVs) + Blending + oppLock (up to 3 CVs) fit cleanly.
        var input = CreateTestCurve(degree: 3, spans: 6, x0: 0.0, x1: 12.0, yOffset: 2.5);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.0);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            Blending = true,
            ExtraCvs = 5,
            BlendFactor = -0.3,
            OppositeEndLock = oppLock
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.CurvatureAbsoluteError < 1e-9);

        int n = input.Count;
        for (int k = 0; k < expectedLockedCount; k++)
        {
            int idx = n - 1 - k;
            Assert.Equal(input.ControlPoints[idx], result.Curve!.ControlPoints[idx]);
        }
    }

    [Fact]
    public void OverConstrainedExplicitControl_EmitsWarningAndPrioritizesAlignedEnd()
    {
        // Degree 3, 1 span (4 CVs total), ExplicitControl = true, requesting G3 (4 CVs) + OppositeEndLock = 1 (2 CVs).
        // Matches Surface AlignSolver.ResolveEffectiveContinuity: emits over-constrained warning and prioritizes aligned end.
        var input = CreateTestCurve(degree: 3, spans: 1, x0: 0.0, x1: 10.0, yOffset: 2.0);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.0);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true,
            ExplicitDegree = 3,
            ExplicitSpans = 1,
            OppositeEndLock = 1
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Contains(result.Warnings, w => w.Contains("Over-constrained", StringComparison.OrdinalIgnoreCase));
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);
    }

    [Fact]
    public void LowDegreeExplicitControl_ReducesContinuityWithWarning()
    {
        // Degree 2, 1 span (3 CVs total) cannot represent G3 (needs 4 CVs); ExplicitControl = true reduces to G2 with warning.
        var input = CreateTestCurve(degree: 2, spans: 1, x0: 0.0, x1: 10.0, yOffset: 1.5);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.5);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true,
            ExplicitDegree = 2,
            ExplicitSpans = 1
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Contains(result.Warnings, w => w.Contains("reduced from G3 to G2", StringComparison.OrdinalIgnoreCase));
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
    }

    // -------------------------------------------------------------------------
    // 8. Explicit Control OFF (Auto Elevation) vs ON (Explicit Rebuild)
    // -------------------------------------------------------------------------

    [Fact]
    public void ExplicitControlOff_AutoElevatesDegreeToSatisfyG3AndOppositeEndLock()
    {
        // Input is a degree-2 quadratic (3 CVs), requesting G3 (4 CVs) + OppositeEndLock = 1 (2 CVs) => needs 6 CVs!
        var input = CreateTestCurve(degree: 2, spans: 1, x0: 0.0, x1: 10.0, yOffset: 1.0);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.8);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = false,
            OppositeEndLock = 1
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Curve!.Count >= 6);
        Assert.True(result.EffectiveDegree >= 5);
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);
    }

    [Fact]
    public void ExplicitControlOn_RebuildsToRequestedDegreeAndSpans()
    {
        var input = CreateTestCurve(degree: 3, spans: 1, x0: 0.0, x1: 10.0, yOffset: 0.5);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.5);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true,
            ExplicitDegree = 5,
            ExplicitSpans = 3
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Equal(5, result.EffectiveDegree);
        Assert.Equal(3, result.EffectiveSpans);
        Assert.Equal(8, result.Curve!.Count);
        Assert.True(result.Diagnostics!.CurvatureRateError < 1e-8);
    }

    [Fact]
    public void ExplicitControlOff_MultiSpanDegree2_G3_AutoElevatesDegreeAndMatchesG3()
    {
        // Multi-span degree-2 rational curve with 6 CVs (already >= 4 CVs, but degree 2 < 3).
        double[] weights = { 1.0, 0.8, 1.1, 0.9, 1.2, 1.0 };
        var input = CreateTestCurve(degree: 2, spans: 4, x0: 0.0, x1: 12.0, yOffset: 1.0, weights: weights);
        var target = CreateTwistedSpaceCurveTarget(s0: 1.0);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = false
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.EffectiveDegree >= 3);
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
        Assert.True(result.Diagnostics.CurvatureRateError < 1e-8);
    }

    [Fact]
    public void ExplicitControlOff_MultiSpanDegree1Polyline_G2_AutoElevatesDegreeAndMatchesG2()
    {
        // Multi-span degree-1 polyline with 5 CVs (already >= 3 CVs, but degree 1 < 2).
        var input = CreateTestCurve(degree: 1, spans: 4, x0: 0.0, x1: 10.0, yOffset: 0.5);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.7);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            ExplicitControl = false
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.EffectiveDegree >= 2);
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
    }

    [Fact]
    public void ExplicitControlOn_MultiSpanLowDegree_CapsContinuityWithWarning()
    {
        // Multi-span degree-2 curve (6 CVs) forced to stay degree 2 via ExplicitControl = true while requesting G3.
        var input = CreateTestCurve(degree: 2, spans: 4, x0: 0.0, x1: 12.0, yOffset: 0.5);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.8);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true,
            ExplicitDegree = 2,
            ExplicitSpans = 4
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Equal(2, result.EffectiveDegree);
        Assert.Contains(result.Warnings, w => w.Contains("reduced from G3 to G2", StringComparison.OrdinalIgnoreCase));
        Assert.True(result.Diagnostics!.PositionError < 1e-10);
        Assert.True(result.Diagnostics.TangentAngleDeg < 1e-8);
        Assert.True(result.Diagnostics.CurvatureAbsoluteError < 1e-9);
    }

    [Fact]
    public void ExplicitControlOn_MultiSpanDegreeIncrease_HonorsExactTargetSpansAndCount()
    {
        // Multi-span degree 3 / 3 spans -> explicit degree 5 / 3 spans must output Degree == 5, Spans == 3, Count == 8.
        var input = CreateTestCurve(degree: 3, spans: 3, x0: 0.0, x1: 12.0, yOffset: 0.5);
        var target = CreateTwistedSpaceCurveTarget(s0: 0.9);

        var rebuilt = BSplineBasis.RebuildCurveExplicit(input, targetDegree: 5, targetSpans: 3);
        Assert.Equal(5, rebuilt.Degree);
        Assert.Equal(3, rebuilt.Spans);
        Assert.Equal(8, rebuilt.Count);

        var result = CurveAlignSolver.Solve(input, alignAtEnd: false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true,
            ExplicitDegree = 5,
            ExplicitSpans = 3
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Equal(5, result.EffectiveDegree);
        Assert.Equal(3, result.EffectiveSpans);
        Assert.Equal(8, result.Curve!.Count);
        Assert.True(result.Diagnostics!.CurvatureRateError < 1e-8);
    }

    // -------------------------------------------------------------------------
    // 9. BSplineBasis 1D Rational Evaluation, Knot Insertion & Degenerate Guards
    // -------------------------------------------------------------------------

    [Fact]
    public void BSplineBasis_InsertKnotCurve_PreservesRationalCurveGeometryExactly()
    {
        double[] weights = { 1.0, 0.7071067811865476, 1.0, 0.85, 1.2, 1.0 };
        var curve = CreateTestCurve(degree: 3, spans: 3, x0: 0.0, x1: 10.0, weights: weights);
        var refined = BSplineBasis.InsertKnotCurve(curve, 0.5);

        Assert.Equal(curve.Count + 1, refined.Count);
        Assert.True(refined.IsRational);

        for (int i = 0; i <= 20; i++)
        {
            double t = i / 20.0;
            BSplineBasis.EvaluateCurveRational(curve, t, out Vec3 p0, out Vec3 d10, out Vec3 d20, out Vec3 d30);
            BSplineBasis.EvaluateCurveRational(refined, t, out Vec3 p1, out Vec3 d11, out Vec3 d21, out Vec3 d31);
            Assert.True(Vec3.Distance(p0, p1) < 1e-11);
            Assert.True(Vec3.Distance(d10, d11) < 1e-10);
            Assert.True(Vec3.Distance(d20, d21) < 1e-9);
            Assert.True(Vec3.Distance(d30, d31) < 1e-8);
        }
    }

    [Fact]
    public void DegenerateZeroLengthCurve_ReturnsFailureGracefully()
    {
        var collapsed = CreateTestCurve(degree: 3, spans: 1, pointFunc: _ => new Vec3(5.0, 5.0, 5.0));
        var target = CreateTwistedSpaceCurveTarget(s0: 0.0);

        var result = CurveAlignSolver.Solve(collapsed, false, target, new CurveAlignParameters
        {
            Continuity = ContinuityOrder.G2
        });

        Assert.False(result.Success);
        Assert.False(string.IsNullOrWhiteSpace(result.ErrorMessage));
    }
}
