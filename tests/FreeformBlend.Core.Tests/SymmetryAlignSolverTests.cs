using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class SymmetryAlignSolverTests
{
    // -------------------------------------------------------------------------
    // Geometry Factories
    // -------------------------------------------------------------------------

    private static BSplineSurfaceData CreateSurface(
        int uDeg,
        int uSpans,
        int vDeg,
        int vSpans,
        Func<double, double, Vec3> posFunc,
        double[]? customUKnots = null,
        double[]? customVKnots = null,
        Func<int, int, double>? weightFunc = null)
    {
        int nU = uDeg + uSpans;
        int nV = vDeg + vSpans;
        var uKnots = customUKnots ?? BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
        var vKnots = customVKnots ?? BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);
        var gU = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, BSplineBasis.NormalizeKnots(uKnots, uDeg, nU, out _, out _));
        var gV = BSplineBasis.ComputeGrevilleAbscissae(nV, vDeg, BSplineBasis.NormalizeKnots(vKnots, vDeg, nV, out _, out _));

        var cps = new Vec3[nU, nV];
        double[,]? weights = weightFunc != null ? new double[nU, nV] : null;
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                cps[i, j] = posFunc(gU[i], gV[j]);
                if (weights != null && weightFunc != null)
                    weights[i, j] = weightFunc(i, j);
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps,
            Weights = weights
        };
    }

    private static BSplineCurveData CreateCurve(
        int degree,
        int spans,
        Func<double, Vec3> posFunc,
        double[]? customKnots = null,
        Func<int, double>? weightFunc = null)
    {
        int n = degree + spans;
        var knots = customKnots ?? BSplineBasis.CreateClampedUniformKnots(degree, spans);
        var g = BSplineBasis.ComputeGrevilleAbscissae(n, degree, BSplineBasis.NormalizeKnots(knots, degree, n, out _, out _));

        var cps = new Vec3[n];
        double[]? weights = weightFunc != null ? new double[n] : null;
        for (int i = 0; i < n; i++)
        {
            cps[i] = posFunc(g[i]);
            if (weights != null && weightFunc != null)
                weights[i] = weightFunc(i);
        }

        return new BSplineCurveData
        {
            Degree = degree,
            Knots = knots,
            ControlPoints = cps,
            Weights = weights
        };
    }

    // -------------------------------------------------------------------------
    // 1. SymmetryPlaneSpec Primitives
    // -------------------------------------------------------------------------

    [Fact]
    public void SymmetryPlaneSpec_GeometryPrimitives_WorkForWorldAndTiltedPlanes()
    {
        var xz = SymmetryPlaneSpec.WorldXZ;
        Assert.Equal(Vec3.YAxis, xz.UnitNormal());
        Assert.InRange(System.Math.Abs(xz.SignedDistance(new Vec3(5, 3, -2)) - 3.0), 0.0, 1e-12);
        Assert.True(Vec3.Distance(xz.ProjectPoint(new Vec3(5, 3, -2)), new Vec3(5, 0, -2)) < 1e-12);
        Assert.True(Vec3.Distance(xz.MirrorPoint(new Vec3(5, 3, -2)), new Vec3(5, -3, -2)) < 1e-12);
        Assert.True(Vec3.Distance(xz.MirrorVector(new Vec3(1, 2, 3)), new Vec3(1, -2, 3)) < 1e-12);

        // Arbitrary offset tilted plane.
        Vec3 n = new Vec3(1.0, 2.0, -1.0).UnitizeOrDefault(Vec3.YAxis);
        Vec3 x = Vec3.Cross(n, Vec3.ZAxis).UnitizeOrDefault(Vec3.XAxis);
        Vec3 y = Vec3.Cross(n, x).UnitizeOrDefault(Vec3.ZAxis);
        var tilted = new SymmetryPlaneSpec(new Vec3(2.0, -1.0, 4.0), n * 3.5, x, y);

        var pt = new Vec3(7.0, 4.0, -3.0);
        Vec3 proj = tilted.ProjectPoint(pt);
        Vec3 mir = tilted.MirrorPoint(pt);
        Assert.InRange(System.Math.Abs(tilted.SignedDistance(proj)), 0.0, 1e-12);
        Assert.InRange(System.Math.Abs(tilted.SignedDistance(mir) + tilted.SignedDistance(pt)), 0.0, 1e-12);
        Assert.True(Vec3.Distance(tilted.MirrorPoint(mir), pt) < 1e-12);
    }

    // -------------------------------------------------------------------------
    // 2. Surface Tests: All Four Sides, Auto-Orientation, Tilted Plane
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(SurfaceBoundarySide.SouthVMin)]
    [InlineData(SurfaceBoundarySide.NorthVMax)]
    [InlineData(SurfaceBoundarySide.WestUMin)]
    [InlineData(SurfaceBoundarySide.EastUMax)]
    public void SolveSurface_AllFourSides_AchieveExactG2AndAutoOrientNormal(SurfaceBoundarySide side)
    {
        // Build a curved hood-like surface whose specified side lies near Y = 0 and extends into -Y
        // (opposite to WorldXZ +Y normal) to verify automatic OrientedPlaneNormal flipping on all 4 sides!
        BSplineSurfaceData surf = side switch
        {
            SurfaceBoundarySide.SouthVMin => CreateSurface(3, 1, 3, 1, (u, v) =>
                new Vec3(20.0 * u, -0.4 - 15.0 * v, 1.5 * u * (1.0 - u) - 2.5 * v - 3.0 * v * v)),
            SurfaceBoundarySide.NorthVMax => CreateSurface(3, 1, 3, 1, (u, v) =>
                new Vec3(20.0 * u, -0.4 - 15.0 * (1.0 - v), 1.5 * u * (1.0 - u) - 2.5 * (1.0 - v) - 3.0 * (1.0 - v) * (1.0 - v))),
            SurfaceBoundarySide.WestUMin => CreateSurface(3, 1, 3, 1, (u, v) =>
                new Vec3(20.0 * v, -0.4 - 15.0 * u, 1.5 * v * (1.0 - v) - 2.5 * u - 3.0 * u * u)),
            SurfaceBoundarySide.EastUMax => CreateSurface(3, 1, 3, 1, (u, v) =>
                new Vec3(20.0 * v, -0.4 - 15.0 * (1.0 - u), 1.5 * v * (1.0 - v) - 2.5 * (1.0 - u) - 3.0 * (1.0 - u) * (1.0 - u))),
            _ => throw new ArgumentOutOfRangeException(nameof(side))
        };

        var p = new SymmetryAlignParameters { Continuity = ContinuityOrder.G2 };
        var res = SymmetryAlignSolver.SolveSurface(surf, side, SymmetryPlaneSpec.WorldXZ, p);

        Assert.True(res.Success, res.ErrorMessage);
        Assert.NotNull(res.Surface);
        Assert.NotNull(res.MirroredSurface);
        Assert.NotNull(res.Diagnostics);

        // Oriented normal must point into -Y (toward surface interior).
        Assert.True(Vec3.Dot(res.OrientedPlaneNormal, -Vec3.YAxis) > 0.999999);

        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-10, $"G0={res.Diagnostics.Metrics.MaxPositionError:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6, $"G1={res.Diagnostics.Metrics.MaxTangentAngleDeg:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-6, $"G2={res.Diagnostics.Metrics.MaxCurvatureAliasError:E3}");

        // Verify MirroredSurface control points match plane reflection of Surface.
        for (int i = 0; i < res.Surface!.UCount; i++)
            for (int j = 0; j < res.Surface.VCount; j++)
                Assert.True(Vec3.Distance(
                    SymmetryPlaneSpec.WorldXZ.MirrorPoint(res.Surface.ControlPoints[i, j]),
                    res.MirroredSurface!.ControlPoints[i, j]) < 1e-12);
    }

    [Fact]
    public void SolveSurface_TiltedCustomPlane_G0G1G2G3ProgressionAndAutoElevation()
    {
        // Tilted 35-degree symmetry plane with non-zero origin.
        double rad = 35.0 * System.Math.PI / 180.0;
        Vec3 n = new Vec3(0.0, System.Math.Cos(rad), System.Math.Sin(rad));
        Vec3 x = Vec3.XAxis;
        Vec3 y = Vec3.Cross(n, x).UnitizeOrDefault(Vec3.ZAxis);
        var plane = new SymmetryPlaneSpec(new Vec3(0.0, 2.0, -1.0), n, x, y);

        // Start from a degree-1 cross surface (only 2 cross CVs) to test automatic elevation G1>=2, G2>=3, G3>=4,
        // and also test a rich cubic surface with strong slope + curvature + cubic jerk.
        var ruledInput = CreateSurface(3, 1, 1, 1, (u, v) =>
            plane.Origin + x * (20.0 * u) + n * (0.8 + 12.0 * v) + y * (1.2 * u * (1.0 - u) - 4.0 * v));

        var g1Auto = SymmetryAlignSolver.SolveSurface(ruledInput, SurfaceBoundarySide.SouthVMin, plane,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G1 });
        var g2Auto = SymmetryAlignSolver.SolveSurface(ruledInput, SurfaceBoundarySide.SouthVMin, plane,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G2 });
        var g3Auto = SymmetryAlignSolver.SolveSurface(ruledInput, SurfaceBoundarySide.SouthVMin, plane,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G3 });

        Assert.True(g1Auto.Success && g2Auto.Success && g3Auto.Success);
        Assert.True(g1Auto.EffectiveCrossDegree >= 2);
        Assert.True(g2Auto.EffectiveCrossDegree >= 3);
        Assert.True(g3Auto.EffectiveCrossDegree >= 4);

        // Rich curved surface with non-zero slope, curvature, and cubic curvature-rate term across plane.
        var hoodInput = CreateSurface(3, 1, 3, 1, (u, v) =>
            plane.Origin
            + x * (20.0 * u)
            + n * (0.6 + 14.0 * v)
            + y * (1.5 * System.Math.Sin(u * System.Math.PI) - 3.0 * v - 4.0 * v * v + 3.5 * v * v * v));

        var resG0 = SymmetryAlignSolver.SolveSurface(hoodInput, SurfaceBoundarySide.SouthVMin, plane,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G0 });
        var resG2 = SymmetryAlignSolver.SolveSurface(hoodInput, SurfaceBoundarySide.SouthVMin, plane,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G2 });
        var resG3 = SymmetryAlignSolver.SolveSurface(hoodInput, SurfaceBoundarySide.SouthVMin, plane,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G3 });

        Assert.True(resG0.Success && resG2.Success && resG3.Success);

        // G0 closes position gap but leaves tangent kink across symmetry plane.
        Assert.True(resG0.Diagnostics!.Metrics.MaxPositionError < 1e-10);
        Assert.True(resG0.Diagnostics.Metrics.MaxTangentAngleDeg > 10.0);

        // G2 achieves exact G0/G1/G2 (< 1e-6), while cubic jerk produces a detectable G3 jump.
        Assert.True(resG2.Diagnostics!.Metrics.MaxPositionError < 1e-10);
        Assert.True(resG2.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        Assert.True(resG2.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-6);
        Assert.True(resG2.Diagnostics.Metrics.MaxCurvatureRateError > 1e-3);

        // G3 eliminates the centerline curvature-rate jump (cat's-eye highlight) to < 1e-6!
        Assert.True(resG3.Diagnostics!.Metrics.MaxPositionError < 1e-10);
        Assert.True(resG3.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        Assert.True(resG3.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-6);
        Assert.True(resG3.Diagnostics.Metrics.MaxCurvatureRateError < 1e-6, $"G3={resG3.Diagnostics.Metrics.MaxCurvatureRateError:E3}");
    }

    // -------------------------------------------------------------------------
    // 3. Non-Uniform Knots & Varying Rational Weights (Surface G3)
    // -------------------------------------------------------------------------

    [Fact]
    public void SolveSurface_NonUniformKnotsAndRationalWeights_AchievesExactG0G1G2G3()
    {
        // Multi-span non-uniform knots along U (deg 3, 2 spans) and V (deg 3, 2 spans).
        double[] uKnots = { 0, 0, 0, 0, 0.35, 1, 1, 1, 1 };
        double[] vKnots = { 0, 0, 0, 0, 0.42, 1, 1, 1, 1 };

        // 1. Standard CAD tensor-product rational NURBS (w[i,j] = wU[i] * wV[j]) with non-uniform knots:
        //    must achieve machine-exact G0/G1/G2/G3 (< 1e-6).
        double[] wU = { 1.0, 1.35, 0.8, 1.25, 1.0 };
        double[] wV = { 1.0, 1.45, 0.75, 1.3, 1.0 };
        var ratSurf = CreateSurface(
            uDeg: 3, uSpans: 2, vDeg: 3, vSpans: 2,
            posFunc: (u, v) => new Vec3(
                24.0 * u,
                0.5 + 16.0 * v,
                3.0 * System.Math.Sin(u * System.Math.PI) - 2.2 * v - 4.5 * v * v + 2.8 * v * v * v),
            customUKnots: uKnots,
            customVKnots: vKnots,
            weightFunc: (i, j) => wU[i] * wV[j]);

        var p = new SymmetryAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true,
            MakeNonRational = false
        };

        var res = SymmetryAlignSolver.SolveSurface(ratSurf, SurfaceBoundarySide.SouthVMin, SymmetryPlaneSpec.WorldXZ, p);
        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.Surface!.IsRational);
        Assert.True(res.MirroredSurface!.IsRational);

        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-10, $"Rational G0={res.Diagnostics.Metrics.MaxPositionError:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6, $"Rational G1={res.Diagnostics.Metrics.MaxTangentAngleDeg:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-6, $"Rational G2={res.Diagnostics.Metrics.MaxCurvatureAliasError:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureRateError < 1e-6, $"Rational G3={res.Diagnostics.Metrics.MaxCurvatureRateError:E3}");

        // 2. Non-separable perturbed rational weights (varying w[i,1]/w[i,0] across U):
        //    coupled 2D in-plane compensation keeps fixed-weight G1 tight (< 0.35 deg) on a curved arch.
        var nonSepSurf = CreateSurface(
            uDeg: 3, uSpans: 2, vDeg: 3, vSpans: 2,
            posFunc: (u, v) => new Vec3(
                24.0 * u,
                0.5 + 16.0 * v,
                3.0 * System.Math.Sin(u * System.Math.PI) - 2.2 * v - 4.5 * v * v + 2.8 * v * v * v),
            customUKnots: uKnots,
            customVKnots: vKnots,
            weightFunc: (i, j) => wU[i] * wV[j] * (j == 1 && i == 2 ? 1.25 : 1.0));

        var resNonSep = SymmetryAlignSolver.SolveSurface(nonSepSurf, SurfaceBoundarySide.SouthVMin, SymmetryPlaneSpec.WorldXZ, p);
        Assert.True(resNonSep.Success);
        Assert.True(resNonSep.Diagnostics!.Metrics.MaxPositionError < 1e-10);
        Assert.True(resNonSep.Diagnostics.Metrics.MaxTangentAngleDeg < 0.35, $"Non-sep Rational G1={resNonSep.Diagnostics.Metrics.MaxTangentAngleDeg:F4} deg");

        // 3. Verify MakeNonRational strips weights cleanly.
        var resNonRat = SymmetryAlignSolver.SolveSurface(ratSurf, SurfaceBoundarySide.SouthVMin, SymmetryPlaneSpec.WorldXZ,
            p with { MakeNonRational = true });
        Assert.True(resNonRat.Success);
        Assert.False(resNonRat.Surface!.IsRational);
        Assert.True(resNonRat.Diagnostics!.Metrics.MaxCurvatureRateError < 1e-6);
    }

    // -------------------------------------------------------------------------
    // 4. Plan A Signed Scales, Independent Start/End & AutoScale G2/G3
    // -------------------------------------------------------------------------

    [Fact]
    public void SolveSurface_PlanASignedScalesAndIndependentStartEnd_PreservesExactG3()
    {
        var surf = CreateSurface(4, 1, 4, 1, (u, v) =>
            new Vec3(20.0 * u, 16.0 * v, 2.0 * u * (1.0 - u) - 3.5 * v * v + 2.0 * v * v * v));

        // Independent Start != End scales with AutoScaleG3.
        var pTaper = new SymmetryAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            AlignStartEndTogether = false,
            StartTangentScale = 1.6,
            EndTangentScale = 0.7,
            StartCurvatureScale = 1.3,
            EndCurvatureScale = 0.8,
            StartG3Scale = 1.1,
            EndG3Scale = 0.9,
            AutoScaleG3 = true
        };

        var resTaper = SymmetryAlignSolver.SolveSurface(surf, SurfaceBoundarySide.SouthVMin, SymmetryPlaneSpec.WorldXZ, pTaper);
        Assert.True(resTaper.Success, resTaper.ErrorMessage);
        Assert.True(resTaper.Diagnostics!.Metrics.MaxPositionError < 1e-10);
        Assert.True(resTaper.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        Assert.True(resTaper.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-6);
        Assert.True(resTaper.Diagnostics.Metrics.MaxCurvatureRateError < 1e-5, $"Tapered G3={resTaper.Diagnostics.Metrics.MaxCurvatureRateError:E3}");

        // Plan A negative TangentScale (reverses departure across the symmetry plane) & negative CurvatureScale.
        var pNeg = new SymmetryAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            AlignStartEndTogether = true,
            StartTangentScale = -1.25,
            StartCurvatureScale = -0.8,
            StartG3Scale = 1.0,
            AutoScaleG2 = true
        };

        var resNeg = SymmetryAlignSolver.SolveSurface(surf, SurfaceBoundarySide.SouthVMin, SymmetryPlaneSpec.WorldXZ, pNeg);
        Assert.True(resNeg.Success, resNeg.ErrorMessage);
        // Row 1 must have folded to -Y side (negative signed distance).
        Assert.True(resNeg.Surface!.ControlPoints[0, 1].Y < -1.0);
        Assert.True(resNeg.Diagnostics!.Metrics.MaxPositionError < 1e-10);
        Assert.True(resNeg.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        Assert.True(resNeg.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-6);
        Assert.True(resNeg.Diagnostics.Metrics.MaxCurvatureRateError < 1e-6);
    }

    // -------------------------------------------------------------------------
    // 5. ProjectForPosition = false & LockPositionRow = true
    // -------------------------------------------------------------------------

    [Fact]
    public void SolveSurface_ProjectForPositionFalseAndLockPositionRow_ReportTrueGap()
    {
        const double offsetY = 2.5;
        var surf = CreateSurface(3, 1, 3, 1, (u, v) =>
            new Vec3(20.0 * u, offsetY + 12.0 * v, -2.0 * v - 3.0 * v * v));

        var resNoProj = SymmetryAlignSolver.SolveSurface(surf, SurfaceBoundarySide.SouthVMin, SymmetryPlaneSpec.WorldXZ,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G2, ProjectForPosition = false });
        var resLocked = SymmetryAlignSolver.SolveSurface(surf, SurfaceBoundarySide.SouthVMin, SymmetryPlaneSpec.WorldXZ,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G2, ProjectForPosition = true, LockPositionRow = true });

        Assert.True(resNoProj.Success && resLocked.Success);

        // Both keep Row 0 at Y = 2.5, so mirror gap is exactly 2 * 2.5 = 5.0 while tangent is perpendicular (G1 = 0).
        foreach (var res in new[] { resNoProj, resLocked })
        {
            Assert.InRange(res.Diagnostics!.Metrics.MaxPositionError, 2.0 * offsetY - 1e-9, 2.0 * offsetY + 1e-9);
            Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
            for (int i = 0; i < surf.UCount; i++)
                Assert.True(Vec3.Distance(res.Surface!.ControlPoints[i, 0], surf.ControlPoints[i, 0]) < 1e-12);
        }
    }

    // -------------------------------------------------------------------------
    // 6. Blending + OppositeEdgeLock & ExplicitControl + FairingWeight
    // -------------------------------------------------------------------------

    [Fact]
    public void SolveSurface_BlendingAndOppositeEdgeLock_SmoothFalloffAndProtectsOppositeEdge()
    {
        // 6 cross rows (vDeg = 3, vSpans = 3) so rows 0..2 are G2, row 3 blends, rows 4..5 are OppositeEdgeLock = 1.
        var surf = CreateSurface(3, 1, 3, 3, (u, v) =>
            new Vec3(20.0 * u, 2.0 + 18.0 * v, -3.0 * v - 2.0 * v * v));

        var p = new SymmetryAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            Blending = true,
            ExtraCvRows = 3,
            BlendFactor = 0.2,
            OppositeEdgeLock = 1 // protects last 2 rows (j = 4 and j = 5)
        };

        var res = SymmetryAlignSolver.SolveSurface(surf, SurfaceBoundarySide.SouthVMin, SymmetryPlaneSpec.WorldXZ, p);
        Assert.True(res.Success, res.ErrorMessage);

        // Aligned boundary achieves exact G0/G1/G2.
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-10);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-6);

        // Interior row j = 3 moved smoothly via Blending; opposite rows j = 4, 5 are strictly unchanged!
        double row3Moved = Vec3.Distance(res.Surface!.ControlPoints[1, 3], surf.ControlPoints[1, 3]);
        Assert.True(row3Moved > 0.1, $"Expected blending row 3 to move, row3Moved={row3Moved:F4}");
        for (int i = 0; i < surf.UCount; i++)
        {
            Assert.True(Vec3.Distance(res.Surface.ControlPoints[i, 4], surf.ControlPoints[i, 4]) < 1e-12);
            Assert.True(Vec3.Distance(res.Surface.ControlPoints[i, 5], surf.ControlPoints[i, 5]) < 1e-12);
        }
    }

    [Fact]
    public void SolveSurface_ExplicitControlAndFairing_PreservesExactBoundaryContinuity()
    {
        // Single-span input rebuilt via ExplicitControl to Deg 4 x 2 spans on EastUMax (transposed U <-> V).
        var surf = CreateSurface(3, 1, 3, 1, (u, v) =>
            new Vec3(0.3 + 15.0 * (1.0 - u), 2.0 * v * (1.0 - v) - 3.0 * (1.0 - u) * (1.0 - u), 20.0 * v));
        // Add a small interior bump along the aligned edge (u = max) and interior row.
        surf.ControlPoints[3, 1] += new Vec3(0.0, 0.0, 1.5);
        surf.ControlPoints[1, 2] += new Vec3(0.0, 0.0, 2.0);

        var p = new SymmetryAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true,
            ExplicitUDegree = 4, // original U -> canonical cross (EastUMax transposes U<->V)
            ExplicitUSpans = 2,
            ExplicitVDegree = 4, // original V -> canonical along
            ExplicitVSpans = 2,
            FairingWeight = 0.5
        };

        var res = SymmetryAlignSolver.SolveSurface(surf, SurfaceBoundarySide.EastUMax, SymmetryPlaneSpec.WorldYZ, p);
        Assert.True(res.Success, res.ErrorMessage);
        Assert.Equal(4, res.EffectiveAlongDegree);
        Assert.Equal(2, res.EffectiveAlongSpans);
        Assert.Equal(4, res.EffectiveCrossDegree);
        Assert.Equal(2, res.EffectiveCrossSpans);

        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-10);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-6);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureRateError < 1e-5);
    }

    // -------------------------------------------------------------------------
    // 7. Curve Tests: Start/End, G0..G3, Rational, ExplicitControl, Blending
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SolveCurve_StartAndEnd_G0G1G2G3_AchievesExactContinuityAndAutoElevation(bool alignAtEnd)
    {
        // Curve near WorldYZ (X = 0) with strong slope, curvature, and cubic jerk.
        var curve = CreateCurve(3, 1, t =>
        {
            double s = alignAtEnd ? (1.0 - t) : t;
            return new Vec3(0.8 + 12.0 * s, 2.0 * s - 3.5 * s * s + 2.4 * s * s * s, 1.5 * s + 1.8 * s * s - 1.5 * s * s * s);
        });

        var resG0 = SymmetryAlignSolver.SolveCurve(curve, alignAtEnd, SymmetryPlaneSpec.WorldYZ,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G0 });
        var resG2 = SymmetryAlignSolver.SolveCurve(curve, alignAtEnd, SymmetryPlaneSpec.WorldYZ,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G2 });
        var resG3 = SymmetryAlignSolver.SolveCurve(curve, alignAtEnd, SymmetryPlaneSpec.WorldYZ,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G3 });

        Assert.True(resG0.Success && resG2.Success && resG3.Success);
        Assert.True(resG3.EffectiveDegree >= 4); // auto-elevated from Deg 3 -> Deg 4 for G3

        Assert.True(resG0.Diagnostics!.PositionError < 1e-10);
        Assert.True(resG0.Diagnostics.TangentAngleDeg > 10.0);

        Assert.True(resG2.Diagnostics!.PositionError < 1e-10);
        Assert.True(resG2.Diagnostics.TangentAngleDeg < 1e-6);
        Assert.True(resG2.Diagnostics.CurvatureAliasError < 1e-6);
        Assert.True(resG2.Diagnostics.CurvatureRateError > 1e-3);

        Assert.True(resG3.Diagnostics!.PositionError < 1e-10);
        Assert.True(resG3.Diagnostics.TangentAngleDeg < 1e-6);
        Assert.True(resG3.Diagnostics.CurvatureAliasError < 1e-6);
        Assert.True(resG3.Diagnostics.CurvatureRateError < 1e-6, $"Curve G3={resG3.Diagnostics.CurvatureRateError:E3}");

        // Verify MirroredCurve mirrors Curve control points identically.
        for (int i = 0; i < resG3.Curve!.Count; i++)
            Assert.True(Vec3.Distance(
                SymmetryPlaneSpec.WorldYZ.MirrorPoint(resG3.Curve.ControlPoints[i]),
                resG3.MirroredCurve!.ControlPoints[i]) < 1e-12);
    }

    [Fact]
    public void SolveCurve_RationalNonUniformAndPlanANegativeScale_AchievesExactG3()
    {
        double[] knots = { 0, 0, 0, 0, 0.3, 0.72, 1, 1, 1, 1 }; // deg 3, 3 spans -> 6 CVs
        double[] wts = { 1.0, 1.7, 0.65, 1.4, 0.9, 1.15 };

        var ratCurve = CreateCurve(
            degree: 3, spans: 3,
            posFunc: t => new Vec3(1.5 * t - 2.0 * t * t, 0.4 + 15.0 * t, -2.5 * t - 4.0 * t * t + 3.0 * t * t * t),
            customKnots: knots,
            weightFunc: i => wts[i]);

        var p = new SymmetryAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true, // preserve exact non-uniform rational structure
            StartTangentScale = -1.3,
            StartCurvatureScale = 1.2,
            StartG3Scale = 0.85,
            AutoScaleG3 = true
        };

        var res = SymmetryAlignSolver.SolveCurve(ratCurve, alignAtEnd: false, SymmetryPlaneSpec.WorldXZ, p);
        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.Curve!.IsRational);
        Assert.True(res.Curve.ControlPoints[1].Y < -1.0); // Plan A negative tangent scale flipped to -Y
        Assert.True(res.Diagnostics!.PositionError < 1e-10);
        Assert.True(res.Diagnostics.TangentAngleDeg < 1e-6);
        Assert.True(res.Diagnostics.CurvatureAliasError < 1e-6);
        Assert.True(res.Diagnostics.CurvatureRateError < 1e-6, $"Rational Curve G3={res.Diagnostics.CurvatureRateError:E3}");
    }

    [Fact]
    public void SolveCurve_ProjectForPositionFalse_ExplicitControl_BlendingAndOppositeLock()
    {
        const double offsetZ = 3.2;
        var curve = CreateCurve(3, 3, t =>
            new Vec3(10.0 * t + 2.0 * t * t, 4.0 * t * t, offsetZ + 18.0 * t)); // 6 CVs

        // 1. ProjectForPosition = false reports exact 2 * offsetZ mirror gap.
        var resNoProj = SymmetryAlignSolver.SolveCurve(curve, alignAtEnd: false, SymmetryPlaneSpec.WorldXY,
            new SymmetryAlignParameters { Continuity = ContinuityOrder.G2, ProjectForPosition = false });
        Assert.True(resNoProj.Success);
        Assert.InRange(resNoProj.Diagnostics!.PositionError, 2.0 * offsetZ - 1e-9, 2.0 * offsetZ + 1e-9);
        Assert.True(resNoProj.Diagnostics.TangentAngleDeg < 1e-6);

        // 2. Blending + OppositeEdgeLock = 1 (locks last 2 CVs: indices 4 and 5) + FairingWeight.
        var pBlend = new SymmetryAlignParameters
        {
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            Blending = true,
            ExtraCvRows = 3,
            BlendFactor = 0.0,
            OppositeEdgeLock = 1,
            FairingWeight = 0.4
        };
        var resBlend = SymmetryAlignSolver.SolveCurve(curve, alignAtEnd: false, SymmetryPlaneSpec.WorldXY, pBlend);
        Assert.True(resBlend.Success);
        Assert.True(resBlend.Diagnostics!.PositionError < 1e-10);
        Assert.True(resBlend.Diagnostics.TangentAngleDeg < 1e-6);
        Assert.True(resBlend.Diagnostics.CurvatureAliasError < 1e-6);

        // Interior CV 3 moved by blending/fairing; opposite CVs 4 & 5 strictly protected!
        Assert.True(Vec3.Distance(resBlend.Curve!.ControlPoints[3], curve.ControlPoints[3]) > 0.1);
        Assert.True(Vec3.Distance(resBlend.Curve.ControlPoints[4], curve.ControlPoints[4]) < 1e-12);
        Assert.True(Vec3.Distance(resBlend.Curve.ControlPoints[5], curve.ControlPoints[5]) < 1e-12);

        // 3. ExplicitControl degree/span rebuild on Curve.
        var pExplicit = new SymmetryAlignParameters
        {
            Continuity = ContinuityOrder.G3,
            ExplicitControl = true,
            ExplicitUDegree = 5,
            ExplicitUSpans = 2,
            FairingWeight = 0.3
        };
        var resExp = SymmetryAlignSolver.SolveCurve(curve, alignAtEnd: false, SymmetryPlaneSpec.WorldXY, pExplicit);
        Assert.True(resExp.Success);
        Assert.Equal(5, resExp.EffectiveDegree);
        Assert.Equal(2, resExp.EffectiveSpans);
        Assert.True(resExp.Diagnostics!.PositionError < 1e-10);
        Assert.True(resExp.Diagnostics.TangentAngleDeg < 1e-6);
        Assert.True(resExp.Diagnostics.CurvatureAliasError < 1e-6);
        Assert.True(resExp.Diagnostics.CurvatureRateError < 1e-6);
    }
}
