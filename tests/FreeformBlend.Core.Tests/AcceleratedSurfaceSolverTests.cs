using System;
using System.Linq;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class AcceleratedSurfaceSolverTests
{
    private static AcceleratedSurfaceSegmentInput CreateFlatPlaneInput(
        int sampleCount = 25,
        double width = 40.0,
        double length = 10.0,
        bool flipOffsetSide = false)
    {
        double sign = flipOffsetSide ? -1.0 : 1.0;
        var offset = new EdgeSample[sampleCount];
        var input = new EdgeSample[sampleCount];

        for (int i = 0; i < sampleCount; i++)
        {
            double u = (double)i / (sampleCount - 1);
            double x = u * width;
            var n = Vec3.ZAxis;
            var edge = Vec3.XAxis;
            // CrossTangent points from OffsetBoundary toward InputCurve.
            var cross = new Vec3(0.0, sign, 0.0);

            offset[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, -sign * length, 0.0),
                EdgeTangent: edge,
                CrossTangent: cross,
                SurfaceNormal: n,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true,
                CrossCurvatureRate: 0.0);

            input[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, 0.0, 0.0),
                EdgeTangent: edge,
                CrossTangent: cross,
                SurfaceNormal: n,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true,
                CrossCurvatureRate: 0.0);
        }

        return new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = offset,
            InputCurveSamples = input
        };
    }

    private static AcceleratedSurfaceSegmentInput CreateCylinderInput(
        int sampleCount = 33,
        double radius = 25.0,
        double width = 40.0,
        double arcLength = 10.0)
    {
        // Cylinder centered along X-axis: y(theta) = R * sin(theta), z(theta) = R * cos(theta).
        // Outward normal n = (0, sin(theta), cos(theta)), normal curvature along cross direction = -1/R.
        double thetaInput = 0.0;
        double thetaOffset = -arcLength / radius;
        double kappa = -1.0 / radius;

        var offset = new EdgeSample[sampleCount];
        var input = new EdgeSample[sampleCount];

        for (int i = 0; i < sampleCount; i++)
        {
            double u = (double)i / (sampleCount - 1);
            double x = u * width;

            double s0 = System.Math.Sin(thetaOffset);
            double c0 = System.Math.Cos(thetaOffset);
            var p0 = new Vec3(x, radius * s0, radius * c0);
            var n0 = new Vec3(0.0, s0, c0);
            var edge0 = Vec3.XAxis;
            var cross0 = new Vec3(0.0, c0, -s0);

            offset[i] = new EdgeSample(
                NormalizedU: u,
                Position: p0,
                EdgeTangent: edge0,
                CrossTangent: cross0,
                SurfaceNormal: n0,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: kappa,
                HasSurface: true,
                CrossCurvatureRate: 0.0);

            double sIn = System.Math.Sin(thetaInput);
            double cIn = System.Math.Cos(thetaInput);
            input[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, radius * sIn, radius * cIn),
                EdgeTangent: Vec3.XAxis,
                CrossTangent: new Vec3(0.0, cIn, -sIn),
                SurfaceNormal: new Vec3(0.0, sIn, cIn),
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: kappa,
                HasSurface: true,
                CrossCurvatureRate: 0.0);
        }

        return new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = offset,
            InputCurveSamples = input
        };
    }

    private static AcceleratedSurfaceSegmentInput CreateDoubleCurvatureInput(
        int sampleCount = 41,
        double width = 36.0,
        double length = 10.0)
    {
        // Smooth doubly-curved heightfield z(x, y) = 0.008 * x^2 + 0.015 * y^2 + 0.002 * x * y + 0.0002 * y^3
        // Evaluated with exact analytical first/second/third derivatives along the cross (Y) direction.
        static void EvalSurface(double x, double y, out Vec3 p, out Vec3 n, out Vec3 ex, out Vec3 ey,
            out double kEE, out double kEC, out double kCC, out double rateY)
        {
            double z = 0.008 * x * x + 0.015 * y * y + 0.002 * x * y + 0.0002 * y * y * y;
            double zx = 0.016 * x + 0.002 * y;
            double zy = 0.030 * y + 0.002 * x + 0.0006 * y * y;
            double zxx = 0.016;
            double zxy = 0.002;
            double zyy = 0.030 + 0.0012 * y;
            double zyyy = 0.0012;

            p = new Vec3(x, y, z);
            var rx = new Vec3(1.0, 0.0, zx);
            var ry = new Vec3(0.0, 1.0, zy);
            var rxx = new Vec3(0.0, 0.0, zxx);
            var rxy = new Vec3(0.0, 0.0, zxy);
            var ryy = new Vec3(0.0, 0.0, zyy);
            var ryyy = new Vec3(0.0, 0.0, zyyy);

            n = Vec3.Cross(rx, ry).UnitizeOrDefault(Vec3.ZAxis);
            ey = ry.UnitizeOrDefault(Vec3.YAxis);
            ex = Vec3.Cross(ey, n).UnitizeOrDefault(Vec3.XAxis);

            // Second fundamental form in local orthonormal basis (ex, ey) via directional derivatives.
            double a = Vec3.Dot(ex, rx);
            double b = Vec3.Dot(ex, ry);
            // Express unit vector in (rx, ry) coordinates using 2x2 metric.
            double g11 = Vec3.Dot(rx, rx);
            double g12 = Vec3.Dot(rx, ry);
            double g22 = Vec3.Dot(ry, ry);
            double det = g11 * g22 - g12 * g12;

            double ax = (g22 * a - g12 * b) / det;
            double ay = (-g12 * a + g11 * b) / det;
            double bx = 0.0;
            double by = 1.0 / ry.Length;

            double L = Vec3.Dot(rxx, n);
            double M = Vec3.Dot(rxy, n);
            double N = Vec3.Dot(ryy, n);

            kEE = L * ax * ax + 2.0 * M * ax * ay + N * ay * ay;
            kEC = L * ax * bx + M * (ax * by + ay * bx) + N * ay * by;
            kCC = L * bx * bx + 2.0 * M * bx * by + N * by * by;

            // Exact curvature rate d(kappa_n)/ds along ry:
            double s1 = ry.Length;
            double s1Cubed = s1 * s1 * s1;
            rateY = (Vec3.Dot(ryyy, n) - 3.0 * kCC * Vec3.Dot(ry, ryy)) / s1Cubed;
        }

        var offset = new EdgeSample[sampleCount];
        var input = new EdgeSample[sampleCount];

        for (int i = 0; i < sampleCount; i++)
        {
            double u = (double)i / (sampleCount - 1);
            double x = (u - 0.5) * width;
            double yOff = -length;
            double yIn = 0.0;

            EvalSurface(x, yOff, out var p0, out var n0, out var ex0, out var ey0,
                out double kEE0, out double kEC0, out double kCC0, out double rate0);
            offset[i] = new EdgeSample(
                NormalizedU: u,
                Position: p0,
                EdgeTangent: ex0,
                CrossTangent: ey0,
                SurfaceNormal: n0,
                KappaEE: kEE0,
                KappaEC: kEC0,
                KappaCC: kCC0,
                HasSurface: true,
                CrossCurvatureRate: rate0);

            EvalSurface(x, yIn, out var pIn, out var nIn, out var exIn, out var eyIn,
                out double kEEIn, out double kECIn, out double kCCIn, out double rateIn);
            input[i] = new EdgeSample(
                NormalizedU: u,
                Position: pIn,
                EdgeTangent: exIn,
                CrossTangent: eyIn,
                SurfaceNormal: nIn,
                KappaEE: kEEIn,
                KappaEC: kECIn,
                KappaCC: kCCIn,
                HasSurface: true,
                CrossCurvatureRate: rateIn);
        }

        return new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = offset,
            InputCurveSamples = input
        };
    }

    [Theory]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void FlatPlane_ExactContinuity_AndCoplanarRows(ContinuityOrder continuity)
    {
        var input = CreateFlatPlaneInput();
        var parameters = new AcceleratedSurfaceParameters
        {
            Continuity = continuity,
            NormalDistance = 5.0,
            Length = 10.0,
            FormFactor = 1.0
        };

        var result = AcceleratedSurfaceSolver.Solve(input, parameters);
        Assert.Single(result.Patches);
        var surf = result.Patches[0].Surface;
        Assert.Null(surf.Weights);

        int c = (int)continuity;
        for (int i = 0; i < surf.UCount; i++)
        {
            for (int j = 0; j <= c; j++)
            {
                Assert.True(System.Math.Abs(surf.ControlPoints[i, j].Z) < 1e-10,
                    $"Row {j} col {i} expected Z=0, got {surf.ControlPoints[i, j].Z}");
            }

            double lastZ = surf.ControlPoints[i, surf.VCount - 1].Z;
            Assert.True(System.Math.Abs(lastZ - 5.0) < 1e-9,
                $"Last row col {i} expected Z=5.0, got {lastZ}");
        }

        Assert.True(result.WorstContinuityMetrics.MaxPositionError < 1e-4);
        Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05);
        if (continuity >= ContinuityOrder.G2)
            Assert.True(result.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01);
        if (continuity >= ContinuityOrder.G3)
            Assert.True(result.WorstContinuityMetrics.MaxCurvatureRateError < 0.01);
        Assert.True(result.MaxInputEdgeG0Error < 1e-4);
    }

    [Theory]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void Cylinder_MeetsContinuityAndG0Tolerances(ContinuityOrder continuity)
    {
        var input = CreateCylinderInput();
        var parameters = new AcceleratedSurfaceParameters
        {
            Continuity = continuity,
            NormalDistance = 5.0,
            Length = 10.0,
            FormFactor = 1.0
        };

        var result = AcceleratedSurfaceSolver.Solve(input, parameters);
        Assert.All(result.Patches, p => Assert.Null(p.Surface.Weights));

        Assert.True(result.WorstContinuityMetrics.MaxPositionError < 1e-4);
        Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05);
        if (continuity >= ContinuityOrder.G2)
            Assert.True(result.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01);
        if (continuity >= ContinuityOrder.G3)
            Assert.True(result.WorstContinuityMetrics.MaxCurvatureRateError < 0.01);
        Assert.True(result.MaxInputEdgeG0Error < 1e-4);
    }

    [Theory]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void DoubleCurvatureSurface_MeetsContinuityAndG0Tolerances(ContinuityOrder continuity)
    {
        var input = CreateDoubleCurvatureInput();
        var parameters = new AcceleratedSurfaceParameters
        {
            Continuity = continuity,
            NormalDistance = 4.0,
            Length = 10.0,
            FormFactor = 1.0
        };

        var result = AcceleratedSurfaceSolver.Solve(input, parameters);
        Assert.All(result.Patches, p => Assert.Null(p.Surface.Weights));

        Assert.True(result.WorstContinuityMetrics.MaxPositionError < 1e-4,
            $"G0 error too high: {result.WorstContinuityMetrics.MaxPositionError}");
        Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05,
            $"G1 error too high: {result.WorstContinuityMetrics.MaxTangentAngleDeg}");
        if (continuity >= ContinuityOrder.G2)
            Assert.True(result.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01,
                $"G2 alias error too high: {result.WorstContinuityMetrics.MaxCurvatureAliasError}");
        if (continuity >= ContinuityOrder.G3)
            Assert.True(result.WorstContinuityMetrics.MaxCurvatureRateError < 0.01,
                $"G3 rate error too high: {result.WorstContinuityMetrics.MaxCurvatureRateError}");
        Assert.True(result.MaxInputEdgeG0Error < 1e-4,
            $"Input G0 error too high: {result.MaxInputEdgeG0Error}");
    }

    [Fact]
    public void NegativeNormalDistance_AndFlippedOffsetSide_WorkCorrectly()
    {
        var input = CreateFlatPlaneInput(flipOffsetSide: true);
        var parameters = new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            NormalDistance = -6.0,
            Length = 10.0
        };

        var result = AcceleratedSurfaceSolver.Solve(input, parameters);
        Assert.All(result.Patches, p => Assert.Null(p.Surface.Weights));

        var surf = result.Patches[0].Surface;
        for (int i = 0; i < surf.UCount; i++)
        {
            Assert.True(System.Math.Abs(surf.ControlPoints[i, 0].Z) < 1e-10);
            Assert.True(System.Math.Abs(surf.ControlPoints[i, 1].Z) < 1e-10);
            Assert.True(System.Math.Abs(surf.ControlPoints[i, 2].Z) < 1e-10);
            Assert.True(System.Math.Abs(surf.ControlPoints[i, surf.VCount - 1].Z - (-6.0)) < 1e-9);
        }

        Assert.True(result.WorstContinuityMetrics.MaxPositionError < 1e-4);
        Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01);
        Assert.True(result.MaxInputEdgeG0Error < 1e-4);
    }

    [Fact]
    public void FormFactorSweep_StationsMonotone_UniformAtOne_AndG2Preserved()
    {
        double[] factors = { 0.1, 0.5, 1.0, 1.5, 2.0 };
        var cylinder = CreateCylinderInput();

        double[] uniform = AcceleratedSurfaceSolver.ComputeNormalizedVStations(5, 2, 1.0);
        Assert.Equal(0.0, uniform[0], 12);
        Assert.Equal(0.25, uniform[1], 12);
        Assert.Equal(0.50, uniform[2], 12);
        Assert.Equal(0.75, uniform[3], 12);
        Assert.Equal(1.0, uniform[4], 12);

        double[] low = AcceleratedSurfaceSolver.ComputeNormalizedVStations(5, 2, 0.5);
        double[] high = AcceleratedSurfaceSolver.ComputeNormalizedVStations(5, 2, 1.5);
        for (int k = 1; k < 4; k++)
        {
            Assert.True(low[k] < uniform[k], $"Expected FF=0.5 station[{k}] ({low[k]}) < uniform ({uniform[k]})");
            Assert.True(high[k] > uniform[k], $"Expected FF=1.5 station[{k}] ({high[k]}) > uniform ({uniform[k]})");
        }

        foreach (double ff in factors)
        {
            double[] stations = AcceleratedSurfaceSolver.ComputeNormalizedVStations(5, 2, ff);
            Assert.Equal(0.0, stations[0], 12);
            Assert.Equal(1.0, stations[^1], 12);
            for (int k = 0; k < stations.Length - 1; k++)
                Assert.True(stations[k + 1] > stations[k], $"Stations not strictly monotone for FF={ff}");

            var result = AcceleratedSurfaceSolver.Solve(cylinder, new AcceleratedSurfaceParameters
            {
                Continuity = ContinuityOrder.G2,
                FormFactor = ff,
                NormalDistance = 5.0,
                Length = 10.0
            });

            Assert.All(result.Patches, p => Assert.Null(p.Surface.Weights));
            Assert.True(result.WorstContinuityMetrics.MaxPositionError < 1e-4, $"FF={ff} G0 failed");
            Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05, $"FF={ff} G1 failed");
            Assert.True(result.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01, $"FF={ff} G2 failed");
            Assert.True(result.MaxInputEdgeG0Error < 1e-4, $"FF={ff} input G0 failed");
        }
    }

    [Fact]
    public void ExplicitControl_HighVDegree_MultiSpan_AndBezierDecomposition()
    {
        var cylinder = CreateCylinderInput(sampleCount: 41);

        // 1. V-degree 5 and 6 with G2 continuity.
        foreach (int vDeg in new[] { 5, 6 })
        {
            var res = AcceleratedSurfaceSolver.Solve(cylinder, new AcceleratedSurfaceParameters
            {
                Continuity = ContinuityOrder.G2,
                ExplicitControl = true,
                UDegree = 5,
                USpans = 1,
                VDegree = vDeg,
                VSpans = 1,
                NormalDistance = 5.0
            });

            Assert.Single(res.Patches);
            var surf = res.Patches[0].Surface;
            Assert.Null(surf.Weights);
            Assert.Equal(5, surf.UDegree);
            Assert.Equal(vDeg, surf.VDegree);
            Assert.Equal(1, surf.USpans);
            Assert.Equal(1, surf.VSpans);
            Assert.True(res.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05);
            Assert.True(res.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01);
            Assert.True(res.MaxInputEdgeG0Error < 1e-4);
        }

        // 2. Multi-span U/V.
        var multi = AcceleratedSurfaceSolver.Solve(cylinder, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 4,
            VDegree = 3,
            VSpans = 2,
            BezierSurfaces = false,
            NormalDistance = 5.0
        });

        Assert.Single(multi.Patches);
        Assert.Null(multi.Patches[0].Surface.Weights);
        Assert.Equal(3, multi.MaxUDegree);
        Assert.Equal(4, multi.MaxUSpans);
        Assert.Equal(3, multi.MaxVDegree);
        Assert.Equal(2, multi.MaxVSpans);
        Assert.True(multi.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05);
        Assert.True(multi.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01);

        // 3. Single Surface hard invariant: BezierSurfaces is ignored when OutputType == SingleSurface.
        var singleIgnoredBezier = AcceleratedSurfaceSolver.Solve(cylinder, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.SingleSurface,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 4,
            VDegree = 3,
            VSpans = 2,
            BezierSurfaces = true,
            NormalDistance = 5.0
        });
        Assert.Single(singleIgnoredBezier.Patches);

        // 4. MultipleSurfaces + BezierSurfaces decomposes BOTH U and V into strict 1x1 Bezier patches (4 x 2 = 8).
        var bezier = AcceleratedSurfaceSolver.Solve(cylinder, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.MultipleSurfaces,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 4,
            VDegree = 3,
            VSpans = 2,
            BezierSurfaces = true,
            NormalDistance = 5.0
        });

        Assert.Equal(8, bezier.Patches.Count);
        Assert.All(bezier.Patches, p =>
        {
            Assert.Null(p.Surface.Weights);
            Assert.Equal(1, p.Surface.USpans);
            Assert.Equal(1, p.Surface.VSpans);
            Assert.Equal(3, p.Surface.UDegree);
            Assert.Equal(3, p.Surface.VDegree);
        });
    }

    [Theory]
    [InlineData(33)]
    [InlineData(65)]
    public void CurvedInput_RespectsSchoenbergWhitney_AndNoEndpointCvExplosion(int sampleCount)
    {
        // High-curvature double-curved strip that triggers multi-span auto U refinement.
        var offset = new EdgeSample[sampleCount];
        var input = new EdgeSample[sampleCount];
        double length = 10.0;
        double maxChord = 0.0;

        for (int i = 0; i < sampleCount; i++)
        {
            double u = (double)i / (sampleCount - 1);
            double x = u * 40.0;
            // Smooth S-curve with minimum radius of curvature > length (no artificial offset cusp).
            double yWave = 2.0 * System.Math.Sin(u * System.Math.PI * 2.0);
            double dy = 2.0 * System.Math.PI * 2.0 / 40.0 * System.Math.Cos(u * System.Math.PI * 2.0);
            double zWave = 1.5 * System.Math.Cos(u * System.Math.PI * 2.0);

            var edge = new Vec3(1.0, dy, 0.0).UnitizeOrDefault(Vec3.XAxis);
            var n = Vec3.ZAxis;
            var cross = Vec3.Cross(n, edge).UnitizeOrDefault(Vec3.YAxis);
            if (cross.Y < 0.0) cross = -cross;

            var pIn = new Vec3(x, yWave, zWave);
            var p0 = pIn - cross * length;
            maxChord = System.Math.Max(maxChord, Vec3.Distance(p0, pIn));

            offset[i] = new EdgeSample(
                NormalizedU: u,
                Position: p0,
                EdgeTangent: edge,
                CrossTangent: cross,
                SurfaceNormal: n,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: -0.02,
                HasSurface: true,
                CrossCurvatureRate: 0.0);

            input[i] = new EdgeSample(
                NormalizedU: u,
                Position: pIn,
                EdgeTangent: edge,
                CrossTangent: cross,
                SurfaceNormal: n,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: -0.02,
                HasSurface: true,
                CrossCurvatureRate: 0.0);
        }

        var segInput = new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = offset,
            InputCurveSamples = input
        };

        var result = AcceleratedSurfaceSolver.Solve(segInput, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            NormalDistance = 4.0,
            Length = length,
            FormFactor = 1.0
        });

        var surf = result.Patches[0].Surface;
        Assert.Null(surf.Weights);

        int maxSafeSpans = System.Math.Max(1, (sampleCount - 1) / 2 - surf.UDegree);
        Assert.True(surf.USpans <= maxSafeSpans,
            $"USpans={surf.USpans} exceeds SingleSpanBlendSolver safe limit {maxSafeSpans} for UDeg={surf.UDegree}, samples={sampleCount}");

        double bound = 2.0 * System.Math.Max(maxChord, length);
        for (int i = 0; i < surf.UCount; i++)
        {
            Vec3 basePt = surf.ControlPoints[i, 0];
            for (int j = 1; j < surf.VCount; j++)
            {
                double dist = Vec3.Distance(surf.ControlPoints[i, j], basePt);
                Assert.True(dist <= bound,
                    $"CV[{i},{j}] overshot at distance {dist:F3} > {bound:F3} (samples={sampleCount}, UDeg={surf.UDegree}, USpans={surf.USpans})");
            }
        }
    }

    [Fact]
    public void SkewedAlignedDirections_AlignEndpointRowsStrictly()
    {
        const double angleDeg = 40.0;
        double rad = angleDeg * System.Math.PI / 180.0;
        var startAligned = new Vec3(System.Math.Sin(rad), System.Math.Cos(rad), 0.0);
        var endAligned = new Vec3(-System.Math.Sin(rad), System.Math.Cos(rad), 0.0);

        var flat = CreateFlatPlaneInput(sampleCount: 33, width: 40.0, length: 10.0);
        var input = new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = flat.OffsetBoundarySamples,
            InputCurveSamples = flat.InputCurveSamples,
            StartAlignedDirection = startAligned,
            EndAlignedDirection = endAligned
        };

        var result = AcceleratedSurfaceSolver.Solve(input, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            NormalDistance = 5.0,
            Length = 10.0,
            StartFlow = AcceleratedFlowMode.EdgeAlign,
            EndFlow = AcceleratedFlowMode.EdgeAlign
        });

        var surf = result.Patches[0].Surface;
        Assert.Null(surf.Weights);
        int lastU = surf.UCount - 1;

        for (int j = 1; j <= 2; j++)
        {
            Vec3 vStart = surf.ControlPoints[0, j] - surf.ControlPoints[0, 0];
            Vec3 vEnd = surf.ControlPoints[lastU, j] - surf.ControlPoints[lastU, 0];

            double angStart = Vec3.AngleDegrees(vStart.UnitizeOrDefault(Vec3.YAxis), startAligned);
            double angEnd = Vec3.AngleDegrees(vEnd.UnitizeOrDefault(Vec3.YAxis), endAligned);

            Assert.True(angStart < 0.1, $"Start row {j} misaligned by {angStart:F4} deg");
            Assert.True(angEnd < 0.1, $"End row {j} misaligned by {angEnd:F4} deg");
        }
    }

    [Fact]
    public void KinkedCrossTangent_WithStartAlignedDirection_NeverFlips180Degrees()
    {
        // Simulate rotated cross tangent past 90 degrees relative to an angled StartAlignedDirection.
        var flat = CreateFlatPlaneInput(sampleCount: 33, width: 40.0, length: 10.0);
        var offset = (EdgeSample[])flat.OffsetBoundarySamples.Clone();
        var s0 = offset[0];
        // Rotate CrossTangent by +70 degrees toward +X while StartAlignedDirection points (-0.6, +0.8, 0) toward Input.
        var kinkedCross = new Vec3(System.Math.Sin(70.0 * System.Math.PI / 180.0), System.Math.Cos(70.0 * System.Math.PI / 180.0), 0.0);
        var kinkedEdge = Vec3.Cross(Vec3.ZAxis, kinkedCross).UnitizeOrDefault(Vec3.XAxis);
        offset[0] = s0 with { CrossTangent = kinkedCross, EdgeTangent = kinkedEdge };

        // Dot(startAligned, kinkedCross) < 0, which previously triggered a 180-degree flip!
        var startAligned = new Vec3(-0.6, 0.8, 0.0).UnitizeOrDefault(Vec3.YAxis);
        Assert.True(Vec3.Dot(startAligned, kinkedCross) < 0.0);

        var input = new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = offset,
            InputCurveSamples = flat.InputCurveSamples,
            StartAlignedDirection = startAligned
        };

        var result = AcceleratedSurfaceSolver.Solve(input, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            NormalDistance = 5.0,
            Length = 10.0,
            StartFlow = AcceleratedFlowMode.EdgeAlign,
            EndFlow = AcceleratedFlowMode.Default
        });

        var surf = result.Patches[0].Surface;
        Assert.Null(surf.Weights);

        Vec3 dep = surf.ControlPoints[0, 1] - surf.ControlPoints[0, 0];
        Vec3 toInput = flat.InputCurveSamples[0].Position - offset[0].Position;
        Assert.True(Vec3.Dot(dep, toInput) > 0.0, $"Departure flipped backwards: dep={dep}, toInput={toInput}");
        Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 1.0,
            $"G1 error too high: {result.WorstContinuityMetrics.MaxTangentAngleDeg:F3} deg");
    }

    [Fact]
    public void FlowModes_DefaultEdgeAlignPerpendicular_ProduceDistinctEndAngles()
    {
        // Trapezoidal / skewed boundary: Input edge runs from x=8 to x=32, Offset boundary runs from x=0 to x=40.
        // So at u=0: Default(Connect) leans +X (~38.7 deg), Perpendicular = 0 deg (+Y), EdgeAlign = +20 deg.
        const int n = 33;
        var offset = new EdgeSample[n];
        var input = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double x0 = u * 40.0;
            double xIn = 8.0 + u * 24.0;

            offset[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x0, -10.0, 0.0),
                EdgeTangent: Vec3.XAxis,
                CrossTangent: Vec3.YAxis,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0, KappaEC: 0.0, KappaCC: 0.0,
                HasSurface: true);

            input[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(xIn, 0.0, 0.0),
                EdgeTangent: Vec3.XAxis,
                CrossTangent: Vec3.YAxis,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0, KappaEC: 0.0, KappaCC: 0.0,
                HasSurface: true);
        }

        double alignRad = 20.0 * System.Math.PI / 180.0;
        var segInput = new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = offset,
            InputCurveSamples = input,
            StartAlignedDirection = new Vec3(System.Math.Sin(alignRad), System.Math.Cos(alignRad), 0.0),
            EndAlignedDirection = new Vec3(-System.Math.Sin(alignRad), System.Math.Cos(alignRad), 0.0)
        };

        double MeasureStartAngleDeg(AcceleratedFlowMode mode)
        {
            var res = AcceleratedSurfaceSolver.Solve(segInput, new AcceleratedSurfaceParameters
            {
                Continuity = ContinuityOrder.G2,
                NormalDistance = 5.0,
                Length = 10.0,
                StartFlow = mode,
                EndFlow = mode
            });
            var surf = res.Patches[0].Surface;
            Vec3 d = (surf.ControlPoints[0, 1] - surf.ControlPoints[0, 0]).UnitizeOrDefault(Vec3.YAxis);
            return System.Math.Atan2(d.X, d.Y) * (180.0 / System.Math.PI);
        }

        double angDefault = MeasureStartAngleDeg(AcceleratedFlowMode.Default);
        double angEdgeAlign = MeasureStartAngleDeg(AcceleratedFlowMode.EdgeAlign);
        double angPerp = MeasureStartAngleDeg(AcceleratedFlowMode.Perpendicular);

        Assert.True(System.Math.Abs(angPerp) < 0.5, $"Expected Perpendicular ~0 deg, got {angPerp:F3}");
        Assert.True(System.Math.Abs(angEdgeAlign - 20.0) < 0.5, $"Expected EdgeAlign ~20 deg, got {angEdgeAlign:F3}");
        Assert.True(angDefault > 30.0, $"Expected Default (Connect) > 30 deg, got {angDefault:F3}");
    }

    [Fact]
    public void DefaultConnectFlow_ProducesStrictlyPlanarEndColumns()
    {
        const int n = 33;
        const double radius = 25.0;
        const double arcLength = 10.0;
        double thetaOffset = -arcLength / radius;
        double kappa = -1.0 / radius;

        var offset = new EdgeSample[n];
        var input = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double x0 = u * 40.0;
            double xIn = 6.0 + u * 28.0;

            double s0 = System.Math.Sin(thetaOffset);
            double c0 = System.Math.Cos(thetaOffset);
            offset[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x0, radius * s0, radius * c0),
                EdgeTangent: Vec3.XAxis,
                CrossTangent: new Vec3(0.0, c0, -s0),
                SurfaceNormal: new Vec3(0.0, s0, c0),
                KappaEE: 0.0, KappaEC: 0.0, KappaCC: kappa,
                HasSurface: true);

            input[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(xIn, 0.0, radius),
                EdgeTangent: Vec3.XAxis,
                CrossTangent: Vec3.YAxis,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0, KappaEC: 0.0, KappaCC: kappa,
                HasSurface: true);
        }

        var result = AcceleratedSurfaceSolver.Solve(new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = offset,
            InputCurveSamples = input
        }, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            NormalDistance = 5.0,
            Length = arcLength,
            StartFlow = AcceleratedFlowMode.Default,
            EndFlow = AcceleratedFlowMode.Default
        });

        var surf = result.Patches[0].Surface;
        Assert.Null(surf.Weights);
        Assert.True(result.WorstContinuityMetrics.MaxPositionError < 1e-4);
        Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01);

        static void AssertColumnCoplanar(BSplineSurfaceData s, int colIdx)
        {
            Vec3 p0 = s.ControlPoints[colIdx, 0];
            Vec3 pLast = s.ControlPoints[colIdx, s.VCount - 1];
            Vec3 p1 = s.ControlPoints[colIdx, 1];
            Vec3 planeN = Vec3.Cross(pLast - p0, p1 - p0).UnitizeOrDefault(Vec3.XAxis);
            for (int j = 0; j < s.VCount; j++)
            {
                double dist = System.Math.Abs(Vec3.Dot(s.ControlPoints[colIdx, j] - p0, planeN));
                Assert.True(dist < 1e-6, $"Column {colIdx} CV[{j}] deviated from Connect plane by {dist:E3}");
            }
        }

        AssertColumnCoplanar(surf, 0);
        AssertColumnCoplanar(surf, surf.UCount - 1);
    }

    [Fact]
    public void MultiSegment_MultipleSurfaces_CouplesAdjacentSeamsAndRemainsNonRational()
    {
        static AcceleratedSurfaceSegmentInput MakeSeg(int idx, double xStart, double xEnd)
        {
            const int n = 25;
            var offset = new EdgeSample[n];
            var input = new EdgeSample[n];
            for (int i = 0; i < n; i++)
            {
                double u = (double)i / (n - 1);
                double x = xStart + u * (xEnd - xStart);
                offset[i] = new EdgeSample(
                    NormalizedU: u,
                    Position: new Vec3(x, -10.0, 0.0),
                    EdgeTangent: Vec3.XAxis,
                    CrossTangent: Vec3.YAxis,
                    SurfaceNormal: Vec3.ZAxis,
                    KappaEE: 0.0, KappaEC: 0.0, KappaCC: 0.0,
                    HasSurface: true);
                input[i] = new EdgeSample(
                    NormalizedU: u,
                    Position: new Vec3(x, 0.0, 0.0),
                    EdgeTangent: Vec3.XAxis,
                    CrossTangent: Vec3.YAxis,
                    SurfaceNormal: Vec3.ZAxis,
                    KappaEE: 0.0, KappaEC: 0.0, KappaCC: 0.0,
                    HasSurface: true);
            }

            return new AcceleratedSurfaceSegmentInput
            {
                SegmentIndex = idx,
                OffsetBoundarySamples = offset,
                InputCurveSamples = input
            };
        }

        var inputs = new[] { MakeSeg(0, 0.0, 20.0), MakeSeg(1, 20.0, 40.0) };
        var result = AcceleratedSurfaceSolver.Solve(inputs, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            NormalDistance = 5.0,
            Length = 10.0,
            OutputType = BlendOutputType.MultipleSurfaces
        });

        Assert.Equal(2, result.Patches.Count);
        Assert.All(result.Patches, p => Assert.Null(p.Surface.Weights));

        var s0 = result.Patches[0].Surface;
        var s1 = result.Patches[1].Surface;
        for (int j = 0; j < System.Math.Min(s0.VCount, s1.VCount); j++)
        {
            double gap = Vec3.Distance(s0.ControlPoints[s0.UCount - 1, j], s1.ControlPoints[0, j]);
            Assert.True(gap < 1e-6, $"Seam gap at row {j} was {gap:E3}");
        }

        Assert.True(result.WorstContinuityMetrics.MaxPositionError < 1e-4);
        Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01);
        Assert.True(result.MaxInputEdgeG0Error < 1e-4);
    }

    [Fact]
    public void RoundedRectangleClosedChain_StraightEdgesStayDegree1_NoCvJumpAndG2Pass()
    {
        const double halfW = 30.0;
        const double halfH = 20.0;
        const double filletR = 6.0;
        const double offsetLen = 3.0;
        const int n = 25;

        static AcceleratedSurfaceSegmentInput MakeLineSeg(int idx, Vec3 p0, Vec3 p1, Vec3 inward)
        {
            var offset = new EdgeSample[n];
            var input = new EdgeSample[n];
            Vec3 tan = (p1 - p0).UnitizeOrDefault(Vec3.XAxis);
            for (int i = 0; i < n; i++)
            {
                double u = (double)i / (n - 1);
                Vec3 pIn = p0 + (p1 - p0) * u;
                Vec3 pOff = pIn + inward * offsetLen;
                offset[i] = new EdgeSample(u, pOff, tan, -inward, Vec3.ZAxis, 0.0, 0.0, 0.0, HasSurface: true);
                input[i] = new EdgeSample(u, pIn, tan, -inward, Vec3.ZAxis, 0.0, 0.0, 0.0, HasSurface: true);
            }
            return new AcceleratedSurfaceSegmentInput { SegmentIndex = idx, OffsetBoundarySamples = offset, InputCurveSamples = input };
        }

        static AcceleratedSurfaceSegmentInput MakeArcSeg(int idx, Vec3 center, double r, double a0Deg, double a1Deg)
        {
            var offset = new EdgeSample[n];
            var input = new EdgeSample[n];
            double rOff = r - offsetLen;
            for (int i = 0; i < n; i++)
            {
                double u = (double)i / (n - 1);
                double a = (a0Deg + u * (a1Deg - a0Deg)) * System.Math.PI / 180.0;
                double ca = System.Math.Cos(a);
                double sa = System.Math.Sin(a);
                Vec3 radialOut = new Vec3(ca, sa, 0.0);
                Vec3 tan = new Vec3(-sa, ca, 0.0);
                Vec3 pIn = center + radialOut * r;
                Vec3 pOff = center + radialOut * rOff;
                offset[i] = new EdgeSample(u, pOff, tan, radialOut, Vec3.ZAxis, 0.0, 0.0, 0.0, HasSurface: true);
                input[i] = new EdgeSample(u, pIn, tan, radialOut, Vec3.ZAxis, 0.0, 0.0, 0.0, HasSurface: true);
            }
            return new AcceleratedSurfaceSegmentInput { SegmentIndex = idx, OffsetBoundarySamples = offset, InputCurveSamples = input };
        }

        double xL = -halfW + filletR;
        double xR = halfW - filletR;
        double yB = -halfH + filletR;
        double yT = halfH - filletR;

        var segments = new[]
        {
            MakeLineSeg(0, new Vec3(xL, -halfH, 0.0), new Vec3(xR, -halfH, 0.0), Vec3.YAxis),
            MakeArcSeg(1, new Vec3(xR, yB, 0.0), filletR, -90.0, 0.0),
            MakeLineSeg(2, new Vec3(halfW, yB, 0.0), new Vec3(halfW, yT, 0.0), -Vec3.XAxis),
            MakeArcSeg(3, new Vec3(xR, yT, 0.0), filletR, 0.0, 90.0),
            MakeLineSeg(4, new Vec3(xR, halfH, 0.0), new Vec3(xL, halfH, 0.0), -Vec3.YAxis),
            MakeArcSeg(5, new Vec3(xL, yT, 0.0), filletR, 90.0, 180.0),
            MakeLineSeg(6, new Vec3(-halfW, yT, 0.0), new Vec3(-halfW, yB, 0.0), Vec3.XAxis),
            MakeArcSeg(7, new Vec3(xL, yB, 0.0), filletR, 180.0, 270.0)
        };

        var result = AcceleratedSurfaceSolver.Solve(segments, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            NormalDistance = 2.0,
            Length = offsetLen,
            OutputType = BlendOutputType.MultipleSurfaces
        });

        Assert.Equal(8, result.Patches.Count);
        Assert.All(result.Patches, p => Assert.Null(p.Surface.Weights));

        // Straight segments (even indices) must remain exact degree-1 single-span (no spurious interior U CVs).
        for (int k = 0; k < 8; k += 2)
        {
            var s = result.Patches[k].Surface;
            Assert.Equal(1, s.UDegree);
            Assert.Equal(1, s.USpans);
        }

        // All 8 seams including closed wrap-around seam (7 -> 0) must match strictly in G0.
        for (int k = 0; k < 8; k++)
        {
            var left = result.Patches[k].Surface;
            var right = result.Patches[(k + 1) % 8].Surface;
            for (int j = 0; j < left.VCount; j++)
            {
                double gap = Vec3.Distance(left.ControlPoints[left.UCount - 1, j], right.ControlPoints[0, j]);
                Assert.True(gap < 1e-6, $"Seam {k}->{(k + 1) % 8} row {j} gap was {gap:E3}");
            }
        }

        Assert.True(result.WorstContinuityMetrics.MaxPositionError < 1e-4,
            $"G0 error too high: {result.WorstContinuityMetrics.MaxPositionError}");
        Assert.True(result.WorstContinuityMetrics.MaxTangentAngleDeg < 0.05,
            $"G1 error too high: {result.WorstContinuityMetrics.MaxTangentAngleDeg}");
        Assert.True(result.WorstContinuityMetrics.MaxCurvatureAliasError < 0.01,
            $"G2 error too high: {result.WorstContinuityMetrics.MaxCurvatureAliasError}");
        Assert.True(result.MaxInputEdgeG0Error < 1e-4,
            $"Input G0 error too high: {result.MaxInputEdgeG0Error}");
    }
}
