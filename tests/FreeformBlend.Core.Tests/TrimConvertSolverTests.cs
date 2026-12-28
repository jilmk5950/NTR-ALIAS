using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.TrimConvert;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class TrimConvertSolverTests
{
    private static Vec3 EvalBicubicTestSurface(double u, double v)
    {
        double x = u * 10.0 - 5.0;
        double y = v * 8.0 - 4.0;
        double z = 0.12 * (x * x) - 0.08 * (y * y) + 0.05 * x * y + 0.015 * x * x * y;
        return new Vec3(x, y, z);
    }

    private static Vec3 EvalWavyTestSurface(double u, double v)
    {
        double x = u * 12.0;
        double y = v * 12.0;
        double z = System.Math.Sin(u * System.Math.PI * 2.5) * System.Math.Cos(v * System.Math.PI * 2.0) * 1.5;
        return new Vec3(x, y, z);
    }

    private static TrimConvertBoundaryUv CreateRectangularBoundary(int nu, int nv, double u0, double u1, double v0, double v1)
    {
        var south = new UvPoint[nu];
        var north = new UvPoint[nu];
        var west = new UvPoint[nv];
        var east = new UvPoint[nv];

        for (int i = 0; i < nu; i++)
        {
            double s = (double)i / (nu - 1);
            double u = u0 + s * (u1 - u0);
            south[i] = new UvPoint(u, v0);
            north[i] = new UvPoint(u, v1);
        }

        for (int j = 0; j < nv; j++)
        {
            double t = (double)j / (nv - 1);
            double v = v0 + t * (v1 - v0);
            west[j] = new UvPoint(u0, v);
            east[j] = new UvPoint(u1, v);
        }

        return new TrimConvertBoundaryUv { South = south, North = north, West = west, East = east };
    }

    private static TrimConvertBoundaryUv CreateRotatedTrapezoidBoundary(int nu, int nv)
    {
        var sw = new UvPoint(0.18, 0.22);
        var se = new UvPoint(0.86, 0.14);
        var ne = new UvPoint(0.76, 0.85);
        var nw = new UvPoint(0.12, 0.72);

        return new TrimConvertBoundaryUv
        {
            South = SampleLine(sw, se, nu),
            North = SampleLine(nw, ne, nu),
            West = SampleLine(sw, nw, nv),
            East = SampleLine(se, ne, nv)
        };
    }

    private static TrimConvertBoundaryUv CreateCurvedBoomerangBoundary(int nu, int nv)
    {
        var south = new UvPoint[nu];
        var north = new UvPoint[nu];
        var west = new UvPoint[nv];
        var east = new UvPoint[nv];

        for (int i = 0; i < nu; i++)
        {
            double s = (double)i / (nu - 1);
            double u = 0.1 + 0.8 * s;
            double arch = 0.16 * System.Math.Sin(s * System.Math.PI);
            south[i] = new UvPoint(u, 0.18 + arch);
            north[i] = new UvPoint(u, 0.68 + arch);
        }

        for (int j = 0; j < nv; j++)
        {
            double t = (double)j / (nv - 1);
            west[j] = new UvPoint(0.1, 0.18 + 0.50 * t);
            east[j] = new UvPoint(0.9, 0.18 + 0.50 * t);
        }

        return new TrimConvertBoundaryUv { South = south, North = north, West = west, East = east };
    }

    private static UvPoint[] SampleLine(UvPoint a, UvPoint b, int count)
    {
        var arr = new UvPoint[count];
        for (int i = 0; i < count; i++)
        {
            double t = (double)i / (count - 1);
            arr[i] = a * (1.0 - t) + b * t;
        }
        return arr;
    }

    private static Vec3[,] SampleSurface(UvPoint[,] uvGrid, Func<double, double, Vec3> eval)
    {
        int nu = uvGrid.GetLength(0);
        int nv = uvGrid.GetLength(1);
        var pts = new Vec3[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                UvPoint uv = uvGrid[i, j];
                pts[i, j] = eval(uv.U, uv.V);
            }
        }
        return pts;
    }

    [Theory]
    [InlineData("rect")]
    [InlineData("trapezoid")]
    [InlineData("boomerang")]
    public void BuildCoonsUvGrid_PreservesExactBoundariesAndIsFoldFree(string kind)
    {
        int nu = 33;
        int nv = 33;
        TrimConvertBoundaryUv boundary = kind switch
        {
            "rect" => CreateRectangularBoundary(nu, nv, 0.1, 0.9, 0.2, 0.8),
            "trapezoid" => CreateRotatedTrapezoidBoundary(nu, nv),
            _ => CreateCurvedBoomerangBoundary(nu, nv)
        };

        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(boundary, laplaceIterations: 24, omega: 1.25);

        for (int i = 0; i < nu; i++)
        {
            Assert.Equal(boundary.South[i].U, uvGrid[i, 0].U, 12);
            Assert.Equal(boundary.South[i].V, uvGrid[i, 0].V, 12);
            Assert.Equal(boundary.North[i].U, uvGrid[i, nv - 1].U, 12);
            Assert.Equal(boundary.North[i].V, uvGrid[i, nv - 1].V, 12);
        }

        for (int j = 0; j < nv; j++)
        {
            Assert.Equal(boundary.West[j].U, uvGrid[0, j].U, 12);
            Assert.Equal(boundary.West[j].V, uvGrid[0, j].V, 12);
            Assert.Equal(boundary.East[j].U, uvGrid[nu - 1, j].U, 12);
            Assert.Equal(boundary.East[j].V, uvGrid[nu - 1, j].V, 12);
        }

        int expectedSign = 0;
        for (int i = 0; i < nu - 1; i++)
        {
            for (int j = 0; j < nv - 1; j++)
            {
                UvPoint du = uvGrid[i + 1, j] - uvGrid[i, j];
                UvPoint dv = uvGrid[i, j + 1] - uvGrid[i, j];
                double det = du.U * dv.V - du.V * dv.U;
                Assert.True(System.Math.Abs(det) > 1e-12, $"Degenerate Jacobian at ({i},{j})");
                int sign = det > 0 ? 1 : -1;
                if (expectedSign == 0) expectedSign = sign;
                Assert.Equal(expectedSign, sign);
            }
        }
    }

    [Fact]
    public void FitExplicit_RotatedTrapezoidOnBicubicSurface_PinsCornersAndIsNonRational()
    {
        var boundary = CreateRotatedTrapezoidBoundary(33, 33);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(boundary);
        Vec3[,] pts = SampleSurface(uvGrid, EvalBicubicTestSurface);

        TrimConvertFitResult result = TrimConvertSolver.FitExplicit(pts, uDegree: 3, uSpans: 1, vDegree: 3, vSpans: 1);

        Assert.Null(result.Surface.Weights);
        Assert.Equal(3, result.Surface.UDegree);
        Assert.Equal(3, result.Surface.VDegree);
        Assert.Equal(1, result.Surface.USpans);
        Assert.Equal(1, result.Surface.VSpans);
        Assert.True(result.GridMaxDeviation < 0.02, $"Unexpected deviation: {result.GridMaxDeviation}");

        BSplineBasis.EvaluateSurface(result.Surface, 0.0, 0.0, out Vec3 c00, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(result.Surface, 1.0, 0.0, out Vec3 c10, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(result.Surface, 0.0, 1.0, out Vec3 c01, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(result.Surface, 1.0, 1.0, out Vec3 c11, out _, out _, out _, out _, out _);

        Assert.True(Vec3.Distance(c00, pts[0, 0]) < 1e-10);
        Assert.True(Vec3.Distance(c10, pts[32, 0]) < 1e-10);
        Assert.True(Vec3.Distance(c01, pts[0, 32]) < 1e-10);
        Assert.True(Vec3.Distance(c11, pts[32, 32]) < 1e-10);
    }

    [Fact]
    public void FitExplicit_RespectsExplicitDegreeAndSpans()
    {
        var boundary = CreateCurvedBoomerangBoundary(49, 49);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(boundary);
        Vec3[,] pts = SampleSurface(uvGrid, EvalWavyTestSurface);

        TrimConvertFitResult result = TrimConvertSolver.FitExplicit(pts, uDegree: 5, uSpans: 2, vDegree: 4, vSpans: 3);

        Assert.Null(result.Surface.Weights);
        Assert.Equal(5, result.UDegree);
        Assert.Equal(2, result.USpans);
        Assert.Equal(4, result.VDegree);
        Assert.Equal(3, result.VSpans);
        Assert.Equal(7, result.Surface.UCount);
        Assert.Equal(7, result.Surface.VCount);
    }

    [Fact]
    public void TransposeGrid_SwitchUV_SwapsParameterizationWithSameGeometry()
    {
        var boundary = CreateRotatedTrapezoidBoundary(33, 33);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(boundary);
        Vec3[,] pts = SampleSurface(uvGrid, EvalBicubicTestSurface);
        Vec3[,] ptsSwapped = TrimConvertSolver.TransposeGrid(pts);

        TrimConvertFitResult fitA = TrimConvertSolver.FitExplicit(pts, 3, 1, 4, 2);
        TrimConvertFitResult fitB = TrimConvertSolver.FitExplicit(ptsSwapped, 4, 2, 3, 1);

        Assert.Equal(4, fitB.UDegree);
        Assert.Equal(2, fitB.USpans);
        Assert.Equal(3, fitB.VDegree);
        Assert.Equal(1, fitB.VSpans);

        BSplineBasis.EvaluateSurface(fitA.Surface, 0.25, 0.70, out Vec3 pA, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(fitB.Surface, 0.70, 0.25, out Vec3 pB, out _, out _, out _, out _, out _);
        Assert.True(Vec3.Distance(pA, pB) < 1e-6, $"Transposed evaluation mismatch: {Vec3.Distance(pA, pB)}");
    }

    [Fact]
    public void AutoFit_PrioritizesSingleSpanBezierEvenForWavySurface()
    {
        var rect = CreateRectangularBoundary(49, 49, 0.1, 0.9, 0.15, 0.85);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(rect);

        Vec3[,] polyPts = SampleSurface(uvGrid, EvalBicubicTestSurface);
        TrimConvertFitResult polyFit = TrimConvertSolver.AutoFit(polyPts, 3, 3, positionTolerance: 1e-3);
        Assert.Equal(1, polyFit.USpans);
        Assert.Equal(1, polyFit.VSpans);
        Assert.True(polyFit.GridMaxDeviation <= 0.01);

        Vec3[,] wavyPts = SampleSurface(uvGrid, EvalWavyTestSurface);
        TrimConvertFitResult wavyFit = TrimConvertSolver.AutoFit(wavyPts, 3, 3, positionTolerance: 1e-3);
        Assert.Null(wavyFit.Surface.Weights);
        Assert.Equal(1, wavyFit.USpans);
        Assert.Equal(1, wavyFit.VSpans);
        Assert.True(wavyFit.UDegree >= 5 || wavyFit.VDegree >= 5);
    }

    [Fact]
    public void BuildCoonsUvGrid_AnisotropicUvDomain_IsScaleInvariantAndFoldFree()
    {
        int nu = 25;
        int nv = 25;
        var sw = new UvPoint(100.0, 0.10);
        var se = new UvPoint(900.0, 0.15);
        var ne = new UvPoint(820.0, 0.88);
        var nw = new UvPoint(150.0, 0.78);

        var boundary = new TrimConvertBoundaryUv
        {
            South = SampleLine(sw, se, nu),
            North = SampleLine(nw, ne, nu),
            West = SampleLine(sw, nw, nv),
            East = SampleLine(se, ne, nv)
        };

        UvPoint[,] grid = TrimConvertSolver.BuildCoonsUvGrid(boundary, laplaceIterations: 24, omega: 1.25);

        int expectedSign = 0;
        for (int i = 0; i < nu - 1; i++)
        {
            for (int j = 0; j < nv - 1; j++)
            {
                UvPoint du = grid[i + 1, j] - grid[i, j];
                UvPoint dv = grid[i, j + 1] - grid[i, j];
                double det = du.U * dv.V - du.V * dv.U;
                Assert.True(System.Math.Abs(det) > 1e-9);
                int sign = det > 0 ? 1 : -1;
                if (expectedSign == 0) expectedSign = sign;
                Assert.Equal(expectedSign, sign);
            }
        }
    }

    [Fact]
    public void FitExplicit_Degree5CurvedPatch_ProducesSmoothMonotoneCvLayoutWithoutJumping()
    {
        var boundary = CreateRotatedTrapezoidBoundary(49, 49);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(boundary, laplaceIterations: 24, omega: 1.25);
        Vec3[,] pts = SampleSurface(uvGrid, EvalBicubicTestSurface);

        // Apply subtle non-uniform speed jitter along interior rows to mimic real CAD trim noise.
        var perturbed = (Vec3[,])pts.Clone();
        for (int i = 1; i < 48; i++)
        {
            for (int j = 1; j < 48; j++)
            {
                double eps = 1e-3 * System.Math.Sin(i * 1.7 + j * 2.3);
                perturbed[i, j] = perturbed[i, j] + new Vec3(0.0, 0.0, eps);
            }
        }

        TrimConvertFitResult fit = TrimConvertSolver.FitExplicit(perturbed, uDegree: 5, uSpans: 1, vDegree: 5, vSpans: 1);
        Assert.Null(fit.Surface.Weights);
        Assert.Equal(6, fit.Surface.UCount);
        Assert.Equal(6, fit.Surface.VCount);

        // Every CV row along U should advance smoothly with strictly positive chord dot product.
        for (int j = 0; j < fit.Surface.VCount; j++)
        {
            Vec3 endDir = (fit.Surface.ControlPoints[5, j] - fit.Surface.ControlPoints[0, j]).UnitizeOrDefault(Vec3.XAxis);
            for (int i = 1; i < fit.Surface.UCount; i++)
            {
                Vec3 seg = fit.Surface.ControlPoints[i, j] - fit.Surface.ControlPoints[i - 1, j];
                Assert.True(Vec3.Dot(seg, endDir) > 0.0, $"CV jumped backward at row j={j}, i={i}");
            }
        }
    }

    [Fact]
    public void FitExplicit_HighDegreeAndMaxSpans_SucceedsWithFiniteControlPoints()
    {
        var (nu, nv) = TrimConvertSolver.ComputeGridSampleCounts(9, 20, 9, 20);
        Assert.True(nu >= 117 && nv >= 117);

        var rect = CreateRectangularBoundary(nu, nv, 0.0, 1.0, 0.0, 1.0);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(rect, laplaceIterations: 0);
        Vec3[,] pts = SampleSurface(uvGrid, EvalWavyTestSurface);

        TrimConvertFitResult fit = TrimConvertSolver.FitExplicit(pts, 9, 20, 9, 20);
        Assert.Equal(9, fit.UDegree);
        Assert.Equal(20, fit.USpans);
        Assert.Equal(9, fit.VDegree);
        Assert.Equal(20, fit.VSpans);
        Assert.Null(fit.Surface.Weights);

        for (int i = 0; i < fit.Surface.UCount; i++)
        {
            for (int j = 0; j < fit.Surface.VCount; j++)
            {
                Vec3 cv = fit.Surface.ControlPoints[i, j];
                Assert.True(double.IsFinite(cv.X) && double.IsFinite(cv.Y) && double.IsFinite(cv.Z));
            }
        }
    }

    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    public void FitExplicit_HullModes_ImproveUniformityAndPlanarityWhilePreservingSurfaceAccuracy(int degree)
    {
        var boundary = CreateRotatedTrapezoidBoundary(49, 49);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(boundary, laplaceIterations: 24, omega: 1.25);
        Vec3[,] pts = SampleSurface(uvGrid, EvalBicubicTestSurface);

        TrimConvertFitResult fitOff = TrimConvertSolver.FitExplicit(pts, degree, 1, degree, 1, TrimConvertHullMode.Off);
        TrimConvertFitResult fitSmooth = TrimConvertSolver.FitExplicit(pts, degree, 1, degree, 1, TrimConvertHullMode.Smooth);
        TrimConvertFitResult fitPlanar = TrimConvertSolver.FitExplicit(pts, degree, 1, degree, 1, TrimConvertHullMode.Planar);

        Assert.Null(fitSmooth.Surface.Weights);
        Assert.Null(fitPlanar.Surface.Weights);

        double maxAnalyticErr = degree <= 3 ? 0.015 : 5e-3;
        foreach (TrimConvertFitResult fit in new[] { fitSmooth, fitPlanar })
        {
            Assert.True(fit.GridMaxDeviation < maxAnalyticErr, $"Deviation too large ({fit.GridMaxDeviation})");

            // Exact 4 corners pinned.
            BSplineBasis.EvaluateSurface(fit.Surface, 0, 0, out Vec3 c00, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(fit.Surface, 1, 0, out Vec3 c10, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(fit.Surface, 0, 1, out Vec3 c01, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(fit.Surface, 1, 1, out Vec3 c11, out _, out _, out _, out _, out _);
            Assert.True(Vec3.Distance(c00, pts[0, 0]) < 1e-10);
            Assert.True(Vec3.Distance(c10, pts[48, 0]) < 1e-10);
            Assert.True(Vec3.Distance(c01, pts[0, 48]) < 1e-10);
            Assert.True(Vec3.Distance(c11, pts[48, 48]) < 1e-10);

            // True 3D analytic surface fidelity across 21x21 samples.
            for (int i = 0; i <= 20; i++)
            {
                double u = i / 20.0;
                for (int j = 0; j <= 20; j++)
                {
                    double v = j / 20.0;
                    BSplineBasis.EvaluateSurface(fit.Surface, u, v, out Vec3 p, out _, out _, out _, out _, out _);
                    double expectedZ = 0.12 * (p.X * p.X) - 0.08 * (p.Y * p.Y) + 0.05 * p.X * p.Y + 0.015 * p.X * p.X * p.Y;
                    Assert.True(System.Math.Abs(p.Z - expectedZ) < maxAnalyticErr,
                        $"Analytic surface error too large at ({u},{v}): {System.Math.Abs(p.Z - expectedZ)}");
                }
            }

            // CV step spacing uniformity across every U-row and V-column (no squeezed/bunched columns).
            double maxRatio = ComputeMaxCvSpacingRatio(fit.Surface.ControlPoints);
            Assert.True(maxRatio < 2.2, $"CV spacing ratio too uneven: {maxRatio}");
        }

        // 1. Curved boomerang patch: arch-aware Planar mode must preserve uniform CV spacing (never collapse
        //    arched U-rows onto the boundary) while keeping straight-sided V-columns cleanly planar.
        var boomerang = CreateCurvedBoomerangBoundary(49, 49);
        UvPoint[,] boomUv = TrimConvertSolver.BuildCoonsUvGrid(boomerang, laplaceIterations: 24, omega: 1.25);
        Vec3[,] boomPts = SampleSurface(boomUv, EvalBicubicTestSurface);

        TrimConvertFitResult boomOff = TrimConvertSolver.FitExplicit(boomPts, degree, 1, degree, 1, TrimConvertHullMode.Off);
        TrimConvertFitResult boomPlanar = TrimConvertSolver.FitExplicit(boomPts, degree, 1, degree, 1, TrimConvertHullMode.Planar);

        double boomRatioOff = ComputeMaxCvSpacingRatio(boomOff.Surface.ControlPoints);
        double boomRatioPlanar = ComputeMaxCvSpacingRatio(boomPlanar.Surface.ControlPoints);
        Assert.True(boomRatioPlanar <= System.Math.Max(boomRatioOff * 1.25, 2.2),
            $"Planar mode degraded boomerang CV spacing ratio (Off={boomRatioOff:F2}, Planar={boomRatioPlanar:F2})");

        // 2. Skewed interior parameterization on a rotated trapezoid: Planar mode must dramatically
        //    flatten interior hull lines compared to Off while keeping tight analytic surface accuracy.
        var skewedUv = (UvPoint[,])uvGrid.Clone();
        for (int i = 1; i < 48; i++)
        {
            double s = i / 48.0;
            for (int j = 1; j < 48; j++)
            {
                double t = j / 48.0;
                double bump = System.Math.Sin(s * System.Math.PI) * System.Math.Sin(t * System.Math.PI);
                double du = 0.045 * bump * System.Math.Sin(t * System.Math.PI * 2.0);
                double dv = 0.045 * bump * System.Math.Sin(s * System.Math.PI * 2.0);
                skewedUv[i, j] = new UvPoint(skewedUv[i, j].U + du, skewedUv[i, j].V + dv);
            }
        }
        Vec3[,] skewedPts = SampleSurface(skewedUv, EvalBicubicTestSurface);
        TrimConvertFitResult skewOff = TrimConvertSolver.FitExplicit(skewedPts, degree, 1, degree, 1, TrimConvertHullMode.Off);
        TrimConvertFitResult skewPlanar = TrimConvertSolver.FitExplicit(skewedPts, degree, 1, degree, 1, TrimConvertHullMode.Planar);

        double skewResOff = ComputeMaxInteriorPlanarityResidual(skewOff.Surface.ControlPoints);
        double skewResPlanar = ComputeMaxInteriorPlanarityResidual(skewPlanar.Surface.ControlPoints);
        Assert.True(skewResPlanar < skewResOff * 0.45,
            $"Planar mode did not significantly flatten skewed hulls (Off={skewResOff:F4}, Planar={skewResPlanar:F4})");
        Assert.True(ComputeMaxCvSpacingRatio(skewPlanar.Surface.ControlPoints) < 2.2);
    }

    [Fact]
    public void FitExplicit_HighDegreeAndMaxSpans_PlanarFallbackSucceeds()
    {
        var (nu, nv) = TrimConvertSolver.ComputeGridSampleCounts(9, 20, 9, 20);
        var rect = CreateRectangularBoundary(nu, nv, 0.0, 1.0, 0.0, 1.0);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(rect, laplaceIterations: 0);
        Vec3[,] pts = SampleSurface(uvGrid, EvalWavyTestSurface);

        TrimConvertFitResult fit = TrimConvertSolver.FitExplicit(pts, 9, 20, 9, 20, TrimConvertHullMode.Planar);
        Assert.Null(fit.Surface.Weights);
        Assert.Equal(9, fit.UDegree);
        Assert.Equal(20, fit.USpans);
        for (int i = 0; i < fit.Surface.UCount; i++)
        {
            for (int j = 0; j < fit.Surface.VCount; j++)
            {
                Vec3 cv = fit.Surface.ControlPoints[i, j];
                Assert.True(double.IsFinite(cv.X) && double.IsFinite(cv.Y) && double.IsFinite(cv.Z));
            }
        }
    }

    private static double ComputeMaxCvSpacingRatio(Vec3[,] cps)
    {
        int uCount = cps.GetLength(0);
        int vCount = cps.GetLength(1);
        double worst = 1.0;

        for (int j = 0; j < vCount; j++)
        {
            double minD = double.MaxValue;
            double maxD = 0.0;
            for (int i = 1; i < uCount; i++)
            {
                double d = Vec3.Distance(cps[i, j], cps[i - 1, j]);
                if (d < minD) minD = d;
                if (d > maxD) maxD = d;
            }
            if (minD > 1e-9)
                worst = System.Math.Max(worst, maxD / minD);
        }

        for (int i = 0; i < uCount; i++)
        {
            double minD = double.MaxValue;
            double maxD = 0.0;
            for (int j = 1; j < vCount; j++)
            {
                double d = Vec3.Distance(cps[i, j], cps[i, j - 1]);
                if (d < minD) minD = d;
                if (d > maxD) maxD = d;
            }
            if (minD > 1e-9)
                worst = System.Math.Max(worst, maxD / minD);
        }

        return worst;
    }

    private static double ComputeMaxInteriorPlanarityResidual(Vec3[,] cps)
    {
        int uCount = cps.GetLength(0);
        int vCount = cps.GetLength(1);
        double maxRes = 0.0;

        for (int j = 1; j < vCount - 1; j++)
        {
            var row = new Vec3[uCount];
            for (int i = 0; i < uCount; i++) row[i] = cps[i, j];
            maxRes = System.Math.Max(maxRes, ComputeLineAnchoredPlanarityResidual(row));
        }

        for (int i = 1; i < uCount - 1; i++)
        {
            var col = new Vec3[vCount];
            for (int j = 0; j < vCount; j++) col[j] = cps[i, j];
            maxRes = System.Math.Max(maxRes, ComputeLineAnchoredPlanarityResidual(col));
        }

        return maxRes;
    }

    private static double ComputeLineAnchoredPlanarityResidual(Vec3[] row)
    {
        Vec3 p0 = row[0];
        Vec3 chord = (row[^1] - p0).UnitizeOrDefault(Vec3.XAxis);

        Vec3 bestNormal = Vec3.Zero;
        double bestLen = 0.0;
        for (int i = 1; i < row.Length - 1; i++)
        {
            Vec3 n = Vec3.Cross(chord, row[i] - p0);
            if (n.Length > bestLen)
            {
                bestLen = n.Length;
                bestNormal = n;
            }
        }

        if (!bestNormal.TryUnitize(out Vec3 unitNormal))
            return 0.0;

        double maxDist = 0.0;
        for (int i = 0; i < row.Length; i++)
        {
            double d = System.Math.Abs(Vec3.Dot(row[i] - p0, unitNormal));
            if (d > maxDist)
                maxDist = d;
        }
        return maxDist;
    }
}
