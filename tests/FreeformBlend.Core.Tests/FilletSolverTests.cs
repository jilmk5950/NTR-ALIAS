using System;
using System.Collections.Generic;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class FilletSolverTests
{
    /// <summary>
    /// Builds exact rolling-ball rail stations along a straight corner between two planes
    /// meeting at opening angle <paramref name="openingAngleDeg"/> (angle between surface normals).
    /// Plane 1 lies along +Y (normal N1), Plane 2 is rotated around X by openingAngleDeg (normal N2).
    /// Rolling-ball center lies along X at (x, 0, R / cos(theta/2)) when bisector is +Z.
    /// </summary>
    private static List<FilletRailStation> BuildPlanarCornerStations(
        double length,
        Func<double, double> radiusFunc,
        double openingAngleDeg = 90.0,
        int stationCount = 25,
        double side1KappaCC = 0.0,
        double side2KappaCC = 0.0)
    {
        double theta = openingAngleDeg * (System.Math.PI / 180.0);
        double half = 0.5 * theta;
        double cosHalf = System.Math.Cos(half);
        double sinHalf = System.Math.Sin(half);

        // Symmetric V-corner with theoretical corner along the X-axis (y=0, z=0) and bisector along +Z.
        // Plane 1 goes into (-Y, +Z) with normal pointing (+Y, +Z) toward the rolling-ball center.
        Vec3 n1 = new Vec3(0.0, sinHalf, cosHalf).UnitizeOrDefault(Vec3.ZAxis);
        Vec3 n2 = new Vec3(0.0, -sinHalf, cosHalf).UnitizeOrDefault(Vec3.ZAxis);

        // Tangent along Plane 1 pointing toward theoretical corner (into fillet):
        Vec3 t1 = new Vec3(0.0, cosHalf, -sinHalf).UnitizeOrDefault(Vec3.YAxis);
        // Tangent along Plane 2 pointing toward theoretical corner (into fillet):
        Vec3 t2 = new Vec3(0.0, -cosHalf, -sinHalf).UnitizeOrDefault(-Vec3.YAxis);

        var stations = new List<FilletRailStation>(stationCount);
        for (int i = 0; i < stationCount; i++)
        {
            double u = (double)i / (stationCount - 1);
            double x = u * length;
            double r = radiusFunc(u);
            double tangentLen = r * System.Math.Tan(half);

            Vec3 corner = new Vec3(x, 0.0, 0.0);
            Vec3 center = new Vec3(x, 0.0, r / cosHalf);

            // Contact points lie at distance tangentLen away from the corner along -t1 and -t2.
            Vec3 p1 = corner - t1 * tangentLen;
            Vec3 p2 = corner - t2 * tangentLen;

            var s1 = new EdgeSample(
                NormalizedU: u,
                Position: p1,
                EdgeTangent: Vec3.XAxis,
                CrossTangent: t1,
                SurfaceNormal: n1,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: side1KappaCC,
                HasSurface: true);

            var s2 = new EdgeSample(
                NormalizedU: u,
                Position: p2,
                EdgeTangent: Vec3.XAxis,
                CrossTangent: t2,
                SurfaceNormal: n2,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: side2KappaCC,
                HasSurface: true);

            stations.Add(new FilletRailStation(
                NormalizedU: u,
                SpinePoint: corner,
                CenterPoint: center,
                TheoreticalCorner: corner,
                TargetSize: r,
                EffectiveRadius: r,
                OpeningAngleRad: theta,
                Side1Sample: s1,
                Side2Sample: s2));
        }

        return stations;
    }

    [Fact]
    public void EvaluateVariableSize_Pchip_IsMonotoneAndNeverOvershootsOrGoesNegative()
    {
        // Step-like profile that causes classical cubic splines to oscillate and overshoot below 0.
        var stations = new[]
        {
            new VariableFilletStation(0.0, 0.5),
            new VariableFilletStation(0.25, 0.5),
            new VariableFilletStation(0.5, 10.0),
            new VariableFilletStation(0.75, 10.0),
            new VariableFilletStation(1.0, 0.5)
        };

        // Exact interpolation at every station.
        foreach (var st in stations)
        {
            double val = FilletSectionSolver.EvaluateVariableSize(stations, baseSize: 5.0, st.ParamU);
            Assert.Equal(st.Size, val, precision: 10);
        }

        // Flat intervals [0, 0.25] and [0.5, 0.75] must stay strictly flat (no ringing).
        for (int i = 0; i <= 20; i++)
        {
            double uFlatLow = 0.25 * i / 20.0;
            Assert.Equal(0.5, FilletSectionSolver.EvaluateVariableSize(stations, 5.0, uFlatLow), precision: 10);

            double uFlatHigh = 0.5 + 0.25 * i / 20.0;
            Assert.Equal(10.0, FilletSectionSolver.EvaluateVariableSize(stations, 5.0, uFlatHigh), precision: 10);
        }

        // Rising interval [0.25, 0.5] must be monotonically non-decreasing in [0.5, 10.0].
        double prev = 0.5;
        for (int i = 0; i <= 40; i++)
        {
            double u = 0.25 + 0.25 * i / 40.0;
            double v = FilletSectionSolver.EvaluateVariableSize(stations, 5.0, u);
            Assert.True(v >= prev - 1e-12, $"Overshoot/non-monotone on rising interval at u={u}: {v} < {prev}");
            Assert.InRange(v, 0.5 - 1e-12, 10.0 + 1e-12);
            prev = v;
        }

        // Falling interval [0.75, 1.0] must be monotonically non-increasing and strictly positive.
        prev = 10.0;
        for (int i = 0; i <= 40; i++)
        {
            double u = 0.75 + 0.25 * i / 40.0;
            double v = FilletSectionSolver.EvaluateVariableSize(stations, 5.0, u);
            Assert.True(v <= prev + 1e-12, $"Non-monotone on falling interval at u={u}: {v} > {prev}");
            Assert.True(v > 0.0);
            prev = v;
        }
    }

    [Fact]
    public void EvaluateVariableSize_HandlesNullSingleAndTwoStations()
    {
        Assert.Equal(4.2, FilletSectionSolver.EvaluateVariableSize(null, 4.2, 0.5), precision: 10);
        Assert.Equal(3.0, FilletSectionSolver.EvaluateVariableSize(new[] { new VariableFilletStation(0.4, 3.0) }, 5.0, 0.9), precision: 10);

        var two = new[] { new VariableFilletStation(1.0, 8.0), new VariableFilletStation(0.0, 2.0) }; // intentionally unsorted
        Assert.Equal(5.0, FilletSectionSolver.EvaluateVariableSize(two, 1.0, 0.5), precision: 10);
    }

    [Fact]
    public void G0Chamfer_FlatAndWithCrown_MatchesBoundariesAndLiftsCenter()
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 5.0, openingAngleDeg: 90.0);

        var flatParams = new FilletParameters
        {
            SectionType = FilletSectionType.G0Chamfer,
            CrownMode = CrownMode.Off,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        };
        var flatRes = FilletSectionSolver.Solve(stations, flatParams);

        Assert.False(flatRes.Surface.IsRational);
        Assert.True(flatRes.Side1Metrics.MaxPositionError < 1e-8);
        Assert.True(flatRes.Side2Metrics.MaxPositionError < 1e-8);

        BSplineBasis.EvaluateSurfaceRational(flatRes.Surface, 0.5, 0.5, out var flatMid, out _, out _, out _, out _, out _);

        var crownParams = flatParams with
        {
            CrownMode = CrownMode.Proportional,
            Crown = 0.15,
            VDegree = 3
        };
        var crownRes = FilletSectionSolver.Solve(stations, crownParams);

        Assert.True(crownRes.Side1Metrics.MaxPositionError < 1e-8);
        Assert.True(crownRes.Side2Metrics.MaxPositionError < 1e-8);

        BSplineBasis.EvaluateSurfaceRational(crownRes.Surface, 0.5, 0.5, out var crownMid, out _, out _, out _, out _, out _);
        Assert.True(Vec3.Distance(crownMid, flatMid) > 0.2, "Crown should visibly lift the chamfer midpoint.");
    }

    [Theory]
    [InlineData(60.0, 5.0)]
    [InlineData(90.0, 5.0)]
    [InlineData(120.0, 4.0)]
    public void G1Circular_Degree5NonRational_ProducesHighAccuracyCircularArc(double angleDeg, double radius)
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => radius, openingAngleDeg: angleDeg);
        var parameters = new FilletParameters
        {
            ConstructionType = FilletConstructionType.Radius,
            SectionType = FilletSectionType.G1Circular,
            SpecifyMode = FilletSpecifyMode.Radius,
            Size = radius,
            ExplicitControl = false
        };

        var result = FilletSectionSolver.Solve(stations, parameters);

        Assert.False(result.Surface.IsRational);
        Assert.Equal(5, result.EffectiveVDegree);
        Assert.Equal(1, result.EffectiveVSpans);

        Assert.True(result.Side1Metrics.MaxPositionError < 1e-8, $"G0 S1={result.Side1Metrics.MaxPositionError}");
        Assert.True(result.Side2Metrics.MaxPositionError < 1e-8, $"G0 S2={result.Side2Metrics.MaxPositionError}");
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-6, $"G1 S1={result.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 1e-6, $"G1 S2={result.Side2Metrics.MaxTangentAngleDeg}");

        // Degree-5 non-rational Bezier arc matches the exact circle to < 1e-4 * R across all V samples.
        Vec3 centerMid = stations[stations.Count / 2].CenterPoint;
        for (int k = 0; k <= 20; k++)
        {
            double v = k / 20.0;
            BSplineBasis.EvaluateSurfaceRational(result.Surface, 0.5, v, out var pt, out _, out _, out _, out _, out _);
            double err = System.Math.Abs(Vec3.Distance(pt, centerMid) - radius);
            Assert.True(err < 5e-4 * radius, $"Radial deviation too large at angle={angleDeg}, v={v}: {err}");
        }

        Assert.True(System.Math.Abs(result.MeasuredMinRadius - radius) < 0.02 * radius,
            $"MinRadius={result.MeasuredMinRadius} vs R={radius}");
    }

    [Fact]
    public void G1Circular_Degree5_RespectsExplicitElevationAndEdgeAlignFlow()
    {
        const double radius = 5.0;
        var stations = BuildPlanarCornerStations(length: 20.0, _ => radius, openingAngleDeg: 90.0);

        var baseRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 5
        });

        BSplineBasis.EvaluateSurfaceRational(baseRes.Surface, 0.5, 0.5, out var baseMid, out _, out _, out _, out _, out _);

        // Verify explicit VDegree elevation > 5 stays non-rational and preserves midpoint.
        var elevRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 7
        });
        Assert.False(elevRes.Surface.IsRational);
        Assert.Equal(7, elevRes.EffectiveVDegree);
        BSplineBasis.EvaluateSurfaceRational(elevRes.Surface, 0.5, 0.5, out var elevMid, out _, out _, out _, out _, out _);
        Assert.True(Vec3.Distance(elevMid, baseMid) < 1e-8);

        // Verify Edge Align flow uses AdjacentStartTangent to tilt the start departure direction cleanly.
        Vec3 tiltedStart1 = (stations[0].Side1Sample.CrossTangent + stations[0].Side1Sample.EdgeTangent * 0.4).UnitizeOrDefault(stations[0].Side1Sample.CrossTangent);
        Vec3 tiltedStart2 = (stations[0].Side2Sample.CrossTangent + stations[0].Side2Sample.EdgeTangent * 0.4).UnitizeOrDefault(stations[0].Side2Sample.CrossTangent);

        var alignedRes = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = FilletSectionType.G1Circular,
                StartFlow = EdgeAlignMode.Edge,
                EndFlow = EdgeAlignMode.Default
            },
            side1AdjStart: tiltedStart1,
            side2AdjStart: tiltedStart2);

        BSplineBasis.EvaluateSurface(alignedRes.Surface, 0.0, 0.0, out _, out _, out var svStart, out _, out _, out _);
        Vec3 depStart = svStart.UnitizeOrDefault(Vec3.ZAxis);
        Assert.True(Vec3.AngleDegrees(depStart, tiltedStart1) < 1.0,
            $"Start departure should align with AdjacentStartTangent (angle={Vec3.AngleDegrees(depStart, tiltedStart1):F2}°).");
    }

    [Fact]
    public void G1Tangent_G2Curvature_G3Curvature_AllSidesOptions_AchieveTargetContinuity()
    {
        var stations = BuildPlanarCornerStations(
            length: 20.0,
            _ => 6.0,
            openingAngleDeg: 90.0,
            side1KappaCC: -0.05,
            side2KappaCC: -0.04);

        // G1 Tangent
        var g1Res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G1Tangent,
            FormFactor = 1.0,
            ExplicitControl = false
        });
        Assert.False(g1Res.Surface.IsRational);
        Assert.True(g1Res.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(g1Res.Side1Metrics.MaxTangentAngleDeg < 1e-4);
        Assert.True(g1Res.Side2Metrics.MaxTangentAngleDeg < 1e-4);

        // G2 Both
        var g2Both = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSides = FilletCurvatureSides.Both,
            FormFactor = 1.0,
            ExplicitControl = false
        });
        Assert.True(g2Both.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(g2Both.Side1Metrics.MaxTangentAngleDeg < 1e-4);
        Assert.True(g2Both.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(g2Both.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);

        // G2 Side1 only (Side1=G2, Side2=G0 per user specification)
        var g2Side1 = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSides = FilletCurvatureSides.Side1,
            FormFactor = 1.0,
            ExplicitControl = false
        });
        Assert.Equal((ContinuityOrder.G2, ContinuityOrder.G0), new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSides = FilletCurvatureSides.Side1
        }.ResolveSideContinuities());
        Assert.True(g2Side1.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(g2Side1.Side2Metrics.MaxPositionError < 1e-6);

        // G2 Side2 only (Side1=G0, Side2=G2 per user specification)
        var g2Side2 = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSides = FilletCurvatureSides.Side2,
            FormFactor = 1.0,
            ExplicitControl = false
        });
        Assert.Equal((ContinuityOrder.G0, ContinuityOrder.G2), new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            CurvatureSides = FilletCurvatureSides.Side2
        }.ResolveSideContinuities());
        Assert.True(g2Side2.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(g2Side2.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);

        // G3 Side1 / Side2 also set opposite side to G0
        Assert.Equal((ContinuityOrder.G3, ContinuityOrder.G0), new FilletParameters
        {
            SectionType = FilletSectionType.G3Curvature,
            CurvatureSides = FilletCurvatureSides.Side1
        }.ResolveSideContinuities());
        Assert.Equal((ContinuityOrder.G0, ContinuityOrder.G3), new FilletParameters
        {
            SectionType = FilletSectionType.G3Curvature,
            CurvatureSides = FilletCurvatureSides.Side2
        }.ResolveSideContinuities());

        // G3 Both
        var g3Both = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G3Curvature,
            CurvatureSides = FilletCurvatureSides.Both,
            FormFactor = 1.0,
            ExplicitControl = false
        });
        Assert.True(g3Both.EffectiveVDegree >= 7);
        Assert.True(g3Both.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(g3Both.Side1Metrics.MaxTangentAngleDeg < 1e-4);
        Assert.True(g3Both.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(g3Both.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(g3Both.Side1Metrics.MaxCurvatureRateError < 1e-3);
        Assert.True(g3Both.Side2Metrics.MaxCurvatureRateError < 1e-3);
    }

    [Fact]
    public void FormFactor_And_EstimateCenterRadius_ControlCenterSharpness()
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 5.0, openingAngleDeg: 90.0);

        var sharpParams = new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            FormFactor = 0.4,
            ExplicitControl = false
        };
        var flatParams = sharpParams with { FormFactor = 1.6 };

        var sharpRes = FilletSectionSolver.Solve(stations, sharpParams);
        var flatRes = FilletSectionSolver.Solve(stations, flatParams);

        Assert.True(
            sharpRes.MeasuredMinRadius < flatRes.MeasuredMinRadius,
            $"Lower FormFactor should produce tighter min radius: sharp={sharpRes.MeasuredMinRadius}, flat={flatRes.MeasuredMinRadius}");

        double estSharp = FilletSectionSolver.EstimateCenterRadius(stations, sharpParams, stations.Count / 2);
        double estFlat = FilletSectionSolver.EstimateCenterRadius(stations, flatParams, stations.Count / 2);
        Assert.True(estSharp < estFlat, $"EstimateCenterRadius should increase with FormFactor: {estSharp} vs {estFlat}");
        Assert.Equal(sharpRes.MeasuredMinRadius, estSharp, precision: 2);
    }

    [Fact]
    public void UseMinimumRadius_AutoAdjustsFormFactorViaBisection()
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 5.0, openingAngleDeg: 90.0);

        // Measure baseline at FormFactor 0.35 and maximum at FormFactor 2.0.
        var baseParams = new FilletParameters
        {
            ConstructionType = FilletConstructionType.ArcChord,
            SectionType = FilletSectionType.G2Curvature,
            SpecifyMode = FilletSpecifyMode.ChordalLength,
            FormFactor = 0.35,
            UseMinimumRadius = false
        };
        var lowRes = FilletSectionSolver.Solve(stations, baseParams);
        var highRes = FilletSectionSolver.Solve(stations, baseParams with { FormFactor = 2.0 });
        Assert.True(highRes.MeasuredMinRadius > lowRes.MeasuredMinRadius * 1.1);

        // Target a MinimumRadius strictly between lowRes and highRes.
        double targetMinR = 0.5 * (lowRes.MeasuredMinRadius + highRes.MeasuredMinRadius);
        var protectedRes = FilletSectionSolver.Solve(stations, baseParams with
        {
            UseMinimumRadius = true,
            MinimumRadius = targetMinR
        });

        Assert.True(protectedRes.MinRadiusAdjusted);
        Assert.True(protectedRes.MinRadiusAchieved);
        Assert.True(protectedRes.EffectiveFormFactor > 0.35);
        Assert.True(protectedRes.EffectiveFormFactor <= 2.0);
        Assert.True(protectedRes.MeasuredMinRadius >= targetMinR - 1e-4,
            $"MeasuredMinRadius={protectedRes.MeasuredMinRadius} < target={targetMinR}");

        // Already satisfied target -> no adjustment.
        var easyRes = FilletSectionSolver.Solve(stations, baseParams with
        {
            UseMinimumRadius = true,
            MinimumRadius = lowRes.MeasuredMinRadius * 0.5
        });
        Assert.False(easyRes.MinRadiusAdjusted);
        Assert.True(easyRes.MinRadiusAchieved);
        Assert.Equal(0.35, easyRes.EffectiveFormFactor, precision: 6);

        // Unachievably large MinimumRadius -> MinRadiusAchieved == false.
        var impossibleRes = FilletSectionSolver.Solve(stations, baseParams with
        {
            UseMinimumRadius = true,
            MinimumRadius = highRes.MeasuredMinRadius * 5.0
        });
        Assert.False(impossibleRes.MinRadiusAchieved);
    }

    [Fact]
    public void MultiPatch_And_BezierDecomposition_WorksForCircularAndBlendFillets()
    {
        // Variable radius along U so multiple spans/patches are exercised meaningfully.
        var stations = BuildPlanarCornerStations(
            length: 30.0,
            u => 3.0 + 4.0 * u,
            openingAngleDeg: 90.0,
            stationCount: 33);

        var merged = new[]
        {
            new MultiPatchStation(0.0, 0.0),
            new MultiPatchStation(0.5, 0.5),
            new MultiPatchStation(1.0, 1.0)
        };

        // 1. Degree-5 Non-Rational G1Circular MultipleSurfaces + BezierSurfaces
        var circRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 2
        }, mergedStations: merged);

        Assert.NotNull(circRes.PatchSurfaces);
        Assert.True(circRes.PatchSurfaces!.Count >= 2);
        foreach (var patch in circRes.PatchSurfaces)
        {
            Assert.False(patch.IsRational);
            Assert.Equal(5, patch.VDegree);
            Assert.Equal(1, patch.USpans);
        }
        Assert.NotNull(circRes.InterPatchMetrics);
        Assert.True(circRes.InterPatchMetrics!.MaxPositionError < 1e-8);
        Assert.True(circRes.InterPatchMetrics!.MaxTangentAngleDeg < 1e-5);

        // 2. G2Curvature MultipleSurfaces + BezierSurfaces
        var g2Res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 2
        }, mergedStations: merged);

        Assert.NotNull(g2Res.PatchSurfaces);
        Assert.True(g2Res.PatchSurfaces!.Count >= 2);
        foreach (var patch in g2Res.PatchSurfaces)
        {
            Assert.Equal(1, patch.USpans);
        }
        Assert.NotNull(g2Res.InterPatchMetrics);
        Assert.True(g2Res.InterPatchMetrics!.MaxPositionError < 1e-8);
        Assert.True(g2Res.InterPatchMetrics!.MaxTangentAngleDeg < 1e-5);
    }

    [Fact]
    public void SampleCrossSectionComb_OnDegree5CircularArc_ReturnsNearConstantCurvature()
    {
        const double radius = 5.0;
        var stations = BuildPlanarCornerStations(length: 20.0, _ => radius, openingAngleDeg: 90.0);

        var result = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G1Circular
        });

        var comb = FilletSectionSolver.SampleCrossSectionComb(result.Surface, u: 0.5, sampleCount: 33);
        Assert.Equal(33, comb.Length);

        double expectedKappa = 1.0 / radius;
        foreach (var pt in comb)
        {
            Assert.False(pt.IsParentExtension);
            Assert.Equal(1.0, pt.Normal.Length, precision: 6);
            Assert.True(System.Math.Abs(pt.Curvature - expectedKappa) < 0.005,
                $"Curvature {pt.Curvature} deviated from {expectedKappa}");
        }
    }

    [Fact]
    public void MultiPatch_WithPerPatchInputs_AndBezier_ProducesExactCleanPatchCount()
    {
        var stations = BuildPlanarCornerStations(length: 40.0, _ => 5.0, openingAngleDeg: 90.0, stationCount: 33);
        var merged = new[]
        {
            new MultiPatchStation(0.0, 0.0),
            new MultiPatchStation(0.5, 0.5),
            new MultiPatchStation(1.0, 1.0)
        };

        // Build two per-patch boundary inputs (simulating a 2-face G1 chain).
        var sub1S1 = new EdgeSample[17];
        var sub1S2 = new EdgeSample[17];
        var sub2S1 = new EdgeSample[17];
        var sub2S2 = new EdgeSample[17];
        for (int i = 0; i < 17; i++)
        {
            double localU = i / 16.0;
            sub1S1[i] = stations[i].Side1Sample with { NormalizedU = localU };
            sub1S2[i] = stations[i].Side2Sample with { NormalizedU = localU };
            sub2S1[i] = stations[16 + i].Side1Sample with { NormalizedU = localU };
            sub2S2[i] = stations[16 + i].Side2Sample with { NormalizedU = localU };
        }

        var perPatchInputs = new List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>
        {
            (new EdgeBoundaryInput { Samples = sub1S1 }, new EdgeBoundaryInput { Samples = sub1S2 }),
            (new EdgeBoundaryInput { Samples = sub2S1 }, new EdgeBoundaryInput { Samples = sub2S2 })
        };

        var g2Res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            ExplicitControl = false,
            InteriorFlow = InteriorFlowMode.Default
        }, mergedStations: merged, perPatchInputs: perPatchInputs);

        Assert.NotNull(g2Res.PatchSurfaces);
        Assert.Equal(2, g2Res.PatchSurfaces!.Count);
        foreach (var p in g2Res.PatchSurfaces)
            Assert.Equal(1, p.USpans);
        Assert.True(g2Res.Side1Metrics.MaxPositionError < 1e-5);
        Assert.True(g2Res.Side2Metrics.MaxPositionError < 1e-5);

        // Verify circular multi-patch also yields exactly 2 clean non-rational degree-5 Bezier patches.
        var circRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            ExplicitControl = false
        }, mergedStations: merged);

        Assert.NotNull(circRes.PatchSurfaces);
        Assert.Equal(2, circRes.PatchSurfaces!.Count);
        foreach (var p in circRes.PatchSurfaces)
        {
            Assert.False(p.IsRational);
            Assert.Equal(5, p.VDegree);
            Assert.Equal(1, p.USpans);
        }
    }

    [Fact]
    public void FlowControl_AlignedWithBlendModes_SolvesCleanly()
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 5.0, openingAngleDeg: 90.0);
        EdgeAlignMode[] modes =
        [
            EdgeAlignMode.Default,
            EdgeAlignMode.Edge,
            EdgeAlignMode.ConnectEnds,
            EdgeAlignMode.Extend,
            EdgeAlignMode.Perpendicular
        ];

        foreach (var m in modes)
        {
            var res = FilletSectionSolver.Solve(stations, new FilletParameters
            {
                SectionType = FilletSectionType.G2Curvature,
                StartFlow = m,
                EndFlow = m
            });
            Assert.True(res.Side1Metrics.MaxPositionError < 1e-5, $"Mode {m} G0 S1={res.Side1Metrics.MaxPositionError}");
            Assert.True(res.Side2Metrics.MaxPositionError < 1e-5, $"Mode {m} G0 S2={res.Side2Metrics.MaxPositionError}");
        }

        Assert.Equal(InteriorFlowMode.Free, new FilletParameters().InteriorFlow);
    }

    /// <summary>
    /// Builds staggered 90° corner rail stations (Side 1 vertical curved wall extends further at Start,
    /// Side 2 horizontal floor starts at x=0) matching the real-world staggered Connect test case.
    /// </summary>
    private static List<FilletRailStation> BuildStaggered90CornerStations(
        double side1StartX = -10.0,
        double side1EndX = 50.0,
        double side2StartX = 0.0,
        double side2EndX = 50.0,
        double offset = 15.0,
        double wallKappaCC = 0.015,
        int stationCount = 25)
    {
        Vec3 n1 = Vec3.YAxis;
        Vec3 n2 = Vec3.ZAxis;
        Vec3 t1 = -Vec3.ZAxis;
        Vec3 t2 = -Vec3.YAxis;

        var stations = new List<FilletRailStation>(stationCount);
        for (int i = 0; i < stationCount; i++)
        {
            double u = (double)i / (stationCount - 1);
            double x1 = side1StartX + u * (side1EndX - side1StartX);
            double x2 = side2StartX + u * (side2EndX - side2StartX);

            Vec3 p1 = new(x1, 0.0, offset);
            Vec3 p2 = new(x2, offset, 0.0);
            Vec3 corner = new(0.5 * (x1 + x2), 0.0, 0.0);
            Vec3 center = new(0.5 * (x1 + x2), offset, offset);

            var s1 = new EdgeSample(
                NormalizedU: u,
                Position: p1,
                EdgeTangent: Vec3.XAxis,
                CrossTangent: t1,
                SurfaceNormal: n1,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: wallKappaCC,
                HasSurface: true);

            var s2 = new EdgeSample(
                NormalizedU: u,
                Position: p2,
                EdgeTangent: Vec3.XAxis,
                CrossTangent: t2,
                SurfaceNormal: n2,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true);

            stations.Add(new FilletRailStation(
                NormalizedU: u,
                SpinePoint: corner,
                CenterPoint: center,
                TheoreticalCorner: corner,
                TargetSize: offset,
                EffectiveRadius: offset,
                OpeningAngleRad: 0.5 * System.Math.PI,
                Side1Sample: s1,
                Side2Sample: s2));
        }

        return stations;
    }

    private static double MaxEndColumnPlaneDeviation(BSplineSurfaceData surface, int uCol, Vec3 planeOrigin, Vec3 planeNormal)
    {
        double maxDev = 0.0;
        for (int j = 0; j < surface.VCount; j++)
        {
            double dev = System.Math.Abs(Vec3.Dot(surface.ControlPoints[uCol, j] - planeOrigin, planeNormal));
            if (dev > maxDev)
                maxDev = dev;
        }
        return maxDev;
    }

    [Fact]
    public void Connect_StaggeredCurvedFillet_AllEndCvsLieInSinglePlaneWithExactContinuity()
    {
        var stations = BuildStaggered90CornerStations(wallKappaCC: 0.02);
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(stations[0].Side1Sample, stations[0].Side2Sample, out var startPlane));
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(stations[^1].Side1Sample, stations[^1].Side2Sample, out var endPlane));

        // 1. G2 Curvature Fillet
        var g2Res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            StartFlow = EdgeAlignMode.ConnectEnds,
            EndFlow = EdgeAlignMode.ConnectEnds,
            FormFactor = 1.0
        });

        double g2StartDev = MaxEndColumnPlaneDeviation(g2Res.Surface, 0, stations[0].Side1Sample.Position, startPlane);
        double g2EndDev = MaxEndColumnPlaneDeviation(g2Res.Surface, g2Res.Surface.UCount - 1, stations[^1].Side1Sample.Position, endPlane);
        Assert.True(g2StartDev < 1e-10, $"G2 Connect Start CVs deviated from Connect plane by {g2StartDev}");
        Assert.True(g2EndDev < 1e-10, $"G2 Connect End CVs deviated from Connect plane by {g2EndDev}");
        Assert.True(g2Res.Side1Metrics.MaxPositionError < 1e-4);
        Assert.True(g2Res.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(g2Res.Side1Metrics.MaxCurvatureAliasError < 0.02);
        Assert.True(g2Res.Side2Metrics.MaxTangentAngleDeg < 0.05);

        // 2. G3 Curvature Fillet
        var g3Res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G3Curvature,
            StartFlow = EdgeAlignMode.ConnectEnds,
            EndFlow = EdgeAlignMode.ConnectEnds,
            FormFactor = 1.0
        });

        double g3StartDev = MaxEndColumnPlaneDeviation(g3Res.Surface, 0, stations[0].Side1Sample.Position, startPlane);
        Assert.True(g3StartDev < 1e-10, $"G3 Connect Start CVs deviated from Connect plane by {g3StartDev}");
        Assert.True(g3Res.Side1Metrics.MaxTangentAngleDeg < 0.05);

        // 3. G1 Circular Degree-5 Fillet
        var circRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            StartFlow = EdgeAlignMode.ConnectEnds,
            EndFlow = EdgeAlignMode.ConnectEnds
        });

        double circStartDev = MaxEndColumnPlaneDeviation(circRes.Surface, 0, stations[0].Side1Sample.Position, startPlane);
        Assert.True(circStartDev < 1e-10, $"G1Circular Connect Start CVs deviated from Connect plane by {circStartDev}");
        Assert.True(circRes.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(circRes.Side2Metrics.MaxTangentAngleDeg < 0.05);
    }

    [Fact]
    public void Connect_StaggeredCurvedBlend_ShapeFormFactorAndExactG0_StayStrictlyPlanar()
    {
        var stations = BuildStaggered90CornerStations(wallKappaCC: 0.02);
        var s1Samples = new EdgeSample[stations.Count];
        var s2Samples = new EdgeSample[stations.Count];
        for (int i = 0; i < stations.Count; i++)
        {
            s1Samples[i] = stations[i].Side1Sample;
            s2Samples[i] = stations[i].Side2Sample;
        }

        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(s1Samples[0], s2Samples[0], out var startPlane));
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(s1Samples[^1], s2Samples[^1], out var endPlane));

        var side1 = new EdgeBoundaryInput
        {
            Samples = s1Samples,
            ExactCurve = new ExactBoundaryCurve
            {
                Degree = 1,
                Spans = 1,
                IsUniform = true,
                ControlPoints = new[] { s1Samples[0].Position, s1Samples[^1].Position }
            }
        };
        var side2 = new EdgeBoundaryInput
        {
            Samples = s2Samples,
            ExactCurve = new ExactBoundaryCurve
            {
                Degree = 1,
                Spans = 1,
                IsUniform = true,
                ControlPoints = new[] { s2Samples[0].Position, s2Samples[^1].Position }
            }
        };

        foreach (var ctrl in new[] { BlendControlMode.FormFactor, BlendControlMode.Shape })
        {
            foreach (bool exactCv in new[] { false, true })
            {
                var blendRes = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
                {
                    Side1Continuity = ContinuityOrder.G2,
                    Side2Continuity = ContinuityOrder.G2,
                    BlendControl = ctrl,
                    UseExactCvToCv = exactCv,
                    ExplicitControl = true,
                    UDegree = 5,
                    USpans = 1,
                    VDegree = 5,
                    VSpans = 1,
                    StartAlign = EdgeAlignMode.ConnectEnds,
                    EndAlign = EdgeAlignMode.ConnectEnds
                });

                double devStart = MaxEndColumnPlaneDeviation(blendRes.Surface, 0, s1Samples[0].Position, startPlane);
                double devEnd = MaxEndColumnPlaneDeviation(blendRes.Surface, blendRes.Surface.UCount - 1, s1Samples[^1].Position, endPlane);
                Assert.True(devStart < 1e-10, $"Blend ({ctrl}, exact={exactCv}) Start plane dev={devStart}");
                Assert.True(devEnd < 1e-10, $"Blend ({ctrl}, exact={exactCv}) End plane dev={devEnd}");
                Assert.True(blendRes.Side1Metrics.MaxTangentAngleDeg < 0.05);
                Assert.True(blendRes.Side1Metrics.MaxCurvatureAliasError < 0.02);
            }
        }
    }

    [Fact]
    public void ConnectPlaneNormal_IsSymmetricAndHandlesCoplanarFlippedAndUTurnCases()
    {
        // 1. Staggered 90° corner symmetry: (A, B) vs (B, A) define the exact same plane.
        var a90 = new EdgeSample(0, new Vec3(-10, 0, 15), Vec3.XAxis, -Vec3.ZAxis, Vec3.YAxis, 0, 0, 0, true);
        var b90 = new EdgeSample(0, new Vec3(0, 15, 0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true);
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(a90, b90, out var mAB));
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(b90, a90, out var mBA));
        Assert.True(System.Math.Abs(Vec3.Dot(mAB, mBA)) > 1.0 - 1e-12);
        Assert.True(System.Math.Abs(Vec3.Dot(mAB, b90.Position - a90.Position)) < 1e-12);

        // 2. Staggered coplanar plates with flipped parent normal (N1 = +Z, N2 = -Z) must not cancel out.
        var aFlat = new EdgeSample(0, new Vec3(-10, 0, 0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true);
        var bFlatFlipped = new EdgeSample(0, new Vec3(0, 15, 0), Vec3.XAxis, -Vec3.YAxis, -Vec3.ZAxis, 0, 0, 0, true);
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(aFlat, bFlatFlipped, out var mFlat));
        Assert.True(System.Math.Abs(Vec3.Dot(mFlat, Vec3.ZAxis)) < 1e-12);
        Assert.True(System.Math.Abs(Vec3.Dot(mFlat, bFlatFlipped.Position - aFlat.Position)) < 1e-12);

        // 3. 180° U-turn fallback (N1 = -Z, N2 = +Z, Cross1 = Cross2 = +Y).
        var aU = new EdgeSample(0, new Vec3(0, 0, 10), Vec3.XAxis, Vec3.YAxis, -Vec3.ZAxis, 0, 0, 0, true);
        var bU = new EdgeSample(0, new Vec3(0, 0, 0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true);
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(aU, bU, out var mU));
        Assert.True(System.Math.Abs(Vec3.Dot(mU, Vec3.XAxis)) > 1.0 - 1e-12);
    }

    /// <summary>
    /// Builds asymmetric (biased) 90° corner stations where Side 1 sits at distance <paramref name="d1"/>
    /// and Side 2 sits at distance <paramref name="d2"/> from the theoretical corner along the X-axis.
    /// </summary>
    private static List<FilletRailStation> BuildBiased90CornerStations(
        double length,
        double d1,
        double d2,
        double side1StartX = 0.0,
        double side2StartX = 0.0,
        int stationCount = 25)
    {
        Vec3 n1 = Vec3.YAxis;
        Vec3 n2 = Vec3.ZAxis;
        Vec3 t1 = -Vec3.ZAxis;
        Vec3 t2 = -Vec3.YAxis;

        var stations = new List<FilletRailStation>(stationCount);
        for (int i = 0; i < stationCount; i++)
        {
            double u = (double)i / (stationCount - 1);
            double x1 = side1StartX + u * (length - side1StartX);
            double x2 = side2StartX + u * (length - side2StartX);

            Vec3 p1 = new(x1, 0.0, d1);
            Vec3 p2 = new(x2, d2, 0.0);
            Vec3 corner = new(0.5 * (x1 + x2), 0.0, 0.0);
            double effR = 0.5 * (d1 + d2);
            Vec3 center = new(0.5 * (x1 + x2), d2, d1);

            var s1 = new EdgeSample(
                NormalizedU: u,
                Position: p1,
                EdgeTangent: Vec3.XAxis,
                CrossTangent: t1,
                SurfaceNormal: n1,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true);

            var s2 = new EdgeSample(
                NormalizedU: u,
                Position: p2,
                EdgeTangent: Vec3.XAxis,
                CrossTangent: t2,
                SurfaceNormal: n2,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true);

            stations.Add(new FilletRailStation(
                NormalizedU: u,
                SpinePoint: corner,
                CenterPoint: center,
                TheoreticalCorner: corner,
                TargetSize: effR,
                EffectiveRadius: effR,
                OpeningAngleRad: 0.5 * System.Math.PI,
                Side1Sample: s1,
                Side2Sample: s2));
        }

        return stations;
    }

    [Fact]
    public void ComputeFormFactorHullWeights_LeadRatio_MatchesSymmetricAtOneAndPreservesRatioAndCenter()
    {
        // Verify FilletParameters default Bias/Lead contract and SupportsLead gating.
        var defaults = new FilletParameters();
        Assert.Equal(1.0, defaults.Bias);
        Assert.Equal(1.0, defaults.Lead);
        Assert.True((defaults with { SectionType = FilletSectionType.G1Tangent }).SupportsLead);
        Assert.True((defaults with { SectionType = FilletSectionType.G2Curvature }).SupportsLead);
        Assert.True((defaults with { SectionType = FilletSectionType.G3Curvature }).SupportsLead);
        Assert.False((defaults with { SectionType = FilletSectionType.G0Chamfer }).SupportsLead);
        Assert.False((defaults with { SectionType = FilletSectionType.G1Circular }).SupportsLead);

        double[] formFactors = { 0.4, 1.0, 1.6 };
        for (int hullCount = 1; hullCount <= 7; hullCount++)
        {
            foreach (double ff in formFactors)
            {
                double[] symDefault = SingleSpanBlendSolver.ComputeFormFactorHullWeights(hullCount, ff);
                double[] symExplicit = SingleSpanBlendSolver.ComputeFormFactorHullWeights(hullCount, ff, 1.0);
                Assert.Equal(symDefault, symExplicit);

                double[] lead2 = SingleSpanBlendSolver.ComputeFormFactorHullWeights(hullCount, ff, 2.0);
                Assert.Equal(hullCount, lead2.Length);

                if (hullCount == 1)
                {
                    Assert.Equal(1.0, lead2[0], precision: 12);
                    continue;
                }

                Assert.Equal(2.0, lead2[0] / lead2[^1], precision: 10);
                Assert.Equal(System.Math.Sqrt(2.0), lead2[0], precision: 12);
                Assert.Equal(1.0 / System.Math.Sqrt(2.0), lead2[^1], precision: 12);

                if (hullCount >= 3)
                {
                    int maxDist = (hullCount - 1) / 2;
                    for (int k = maxDist; k <= hullCount - 1 - maxDist; k++)
                        Assert.Equal(ff, lead2[k], precision: 12);
                }
            }
        }

        // Verify clamping to [0.20, 5.00].
        double[] clampedLow = SingleSpanBlendSolver.ComputeFormFactorHullWeights(5, 1.0, 0.05);
        double[] clampedHigh = SingleSpanBlendSolver.ComputeFormFactorHullWeights(5, 1.0, 10.0);
        Assert.Equal(0.20, clampedLow[0] / clampedLow[^1], precision: 10);
        Assert.Equal(5.00, clampedHigh[0] / clampedHigh[^1], precision: 10);
    }

    [Theory]
    [InlineData(FilletSectionType.G1Tangent)]
    [InlineData(FilletSectionType.G2Curvature)]
    [InlineData(FilletSectionType.G3Curvature)]
    public void Lead_ShiftsSide1AndSide2BoundaryHullsWhilePreservingContinuity(FilletSectionType sectionType)
    {
        var stations = BuildPlanarCornerStations(
            length: 20.0,
            _ => 6.0,
            openingAngleDeg: 90.0,
            side1KappaCC: -0.05,
            side2KappaCC: -0.04);

        var leadHigh = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = sectionType,
            FormFactor = 1.0,
            Lead = 2.0,
            ExplicitControl = false
        });

        var leadLow = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = sectionType,
            FormFactor = 1.0,
            Lead = 0.5,
            ExplicitControl = false
        });

        static (double Side1Hull, double Side2Hull) MeasureMidBoundaryHulls(BSplineSurfaceData s)
        {
            int midU = s.UCount / 2;
            int lastV = s.VCount - 1;
            double h1 = Vec3.Distance(s.ControlPoints[midU, 1], s.ControlPoints[midU, 0]);
            double h2 = Vec3.Distance(s.ControlPoints[midU, lastV - 1], s.ControlPoints[midU, lastV]);
            return (h1, h2);
        }

        var (highH1, highH2) = MeasureMidBoundaryHulls(leadHigh.Surface);
        var (lowH1, lowH2) = MeasureMidBoundaryHulls(leadLow.Surface);

        Assert.True(highH1 > highH2 * 1.5, $"{sectionType} Lead=2.0 expected Side1 hull > Side2 hull: {highH1} vs {highH2}");
        Assert.True(lowH2 > lowH1 * 1.5, $"{sectionType} Lead=0.5 expected Side2 hull > Side1 hull: {lowH2} vs {lowH1}");

        foreach (var res in new[] { leadHigh, leadLow })
        {
            Assert.True(res.Side1Metrics.MaxPositionError < 1e-4, $"{sectionType} G0 S1={res.Side1Metrics.MaxPositionError}");
            Assert.True(res.Side2Metrics.MaxPositionError < 1e-4, $"{sectionType} G0 S2={res.Side2Metrics.MaxPositionError}");
            Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 0.05, $"{sectionType} G1 S1={res.Side1Metrics.MaxTangentAngleDeg}");
            Assert.True(res.Side2Metrics.MaxTangentAngleDeg < 0.05, $"{sectionType} G1 S2={res.Side2Metrics.MaxTangentAngleDeg}");

            if (sectionType >= FilletSectionType.G2Curvature)
            {
                Assert.True(res.Side1Metrics.MaxCurvatureAliasError < 0.02, $"{sectionType} G2 S1={res.Side1Metrics.MaxCurvatureAliasError}");
                Assert.True(res.Side2Metrics.MaxCurvatureAliasError < 0.02, $"{sectionType} G2 S2={res.Side2Metrics.MaxCurvatureAliasError}");
            }

            if (sectionType == FilletSectionType.G3Curvature)
            {
                Assert.True(res.Side1Metrics.MaxCurvatureRateError < 1e-2, $"G3 S1={res.Side1Metrics.MaxCurvatureRateError}");
                Assert.True(res.Side2Metrics.MaxCurvatureRateError < 1e-2, $"G3 S2={res.Side2Metrics.MaxCurvatureRateError}");
            }
        }
    }

    [Fact]
    public void Lead_G2Curvature_WithStaggeredConnectEnds_StaysStrictlyPlanarWithExactContinuity()
    {
        var stations = BuildStaggered90CornerStations(wallKappaCC: 0.02);
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(stations[0].Side1Sample, stations[0].Side2Sample, out var startPlane));
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(stations[^1].Side1Sample, stations[^1].Side2Sample, out var endPlane));

        var res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            StartFlow = EdgeAlignMode.ConnectEnds,
            EndFlow = EdgeAlignMode.ConnectEnds,
            FormFactor = 1.0,
            Lead = 2.0
        });

        double startDev = MaxEndColumnPlaneDeviation(res.Surface, 0, stations[0].Side1Sample.Position, startPlane);
        double endDev = MaxEndColumnPlaneDeviation(res.Surface, res.Surface.UCount - 1, stations[^1].Side1Sample.Position, endPlane);

        Assert.True(startDev < 1e-10, $"G2 Lead=2.0 Connect Start CVs deviated from Connect plane by {startDev}");
        Assert.True(endDev < 1e-10, $"G2 Lead=2.0 Connect End CVs deviated from Connect plane by {endDev}");
        Assert.True(res.Side1Metrics.MaxPositionError < 1e-4);
        Assert.True(res.Side2Metrics.MaxPositionError < 1e-4);
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Side1Metrics.MaxCurvatureAliasError < 0.02);

        int midU = res.Surface.UCount / 2;
        int lastV = res.Surface.VCount - 1;
        double h1 = Vec3.Distance(res.Surface.ControlPoints[midU, 1], res.Surface.ControlPoints[midU, 0]);
        double h2 = Vec3.Distance(res.Surface.ControlPoints[midU, lastV - 1], res.Surface.ControlPoints[midU, lastV]);
        Assert.True(h1 > h2 * 1.5, $"Expected Side1 boundary hull > Side2 boundary hull at Lead=2.0: {h1} vs {h2}");
    }

    [Theory]
    [InlineData(10.0, 5.0)]
    [InlineData(25.0, 5.0)]
    public void G1Circular_AsymmetricBiasedStations_ProducesSmoothNonInvertedDegree5Arc(double d1, double d2)
    {
        var stations = BuildBiased90CornerStations(length: 20.0, d1: d1, d2: d2);

        var res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            ConstructionType = FilletConstructionType.Radius,
            SectionType = FilletSectionType.G1Circular,
            Bias = d1 / d2,
            ExplicitControl = false
        });

        Assert.False(res.Surface.IsRational);
        Assert.Equal(5, res.EffectiveVDegree);
        Assert.Equal(1, res.EffectiveVSpans);
        Assert.True(res.Side1Metrics.MaxPositionError < 1e-6, $"G0 S1={res.Side1Metrics.MaxPositionError}");
        Assert.True(res.Side2Metrics.MaxPositionError < 1e-6, $"G0 S2={res.Side2Metrics.MaxPositionError}");
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 0.05, $"G1 S1={res.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg < 0.05, $"G1 S2={res.Side2Metrics.MaxTangentAngleDeg}");

        int midU = res.Surface.UCount / 2;
        var cps = res.Surface.ControlPoints;
        Vec3 chord = cps[midU, 5] - cps[midU, 0];

        // Every hull step must advance monotonically along the chord (no CV inversion or loop).
        for (int j = 0; j < 5; j++)
        {
            Vec3 hull = cps[midU, j + 1] - cps[midU, j];
            Assert.True(Vec3.Dot(hull, chord) > 0.0, $"CV hull {j} inverted along chord at Bias={d1 / d2}.");
        }

        // Consecutive hull segments must turn consistently in the same convex direction around +X.
        for (int j = 0; j < 4; j++)
        {
            Vec3 vA = cps[midU, j + 1] - cps[midU, j];
            Vec3 vB = cps[midU, j + 2] - cps[midU, j + 1];
            double turn = Vec3.Dot(Vec3.Cross(vA, vB), Vec3.XAxis);
            Assert.True(turn > 0.0, $"Non-convex hull turn at segment {j} for Bias={d1 / d2}: turn={turn}");
        }

        // Longer Side 1 leg must produce a longer Side 1 boundary hull than Side 2.
        double leg1 = Vec3.Distance(cps[midU, 1], cps[midU, 0]);
        double leg2 = Vec3.Distance(cps[midU, 4], cps[midU, 5]);
        Assert.True(leg1 > leg2 * 1.4, $"Expected longer Side 1 hull for d1={d1} > d2={d2}: leg1={leg1}, leg2={leg2}");

        // Verify staggered Connect end stays strictly planar on biased G1Circular as well.
        var staggeredBiased = BuildBiased90CornerStations(length: 40.0, d1: d1, d2: d2, side1StartX: -8.0, side2StartX: 0.0);
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(staggeredBiased[0].Side1Sample, staggeredBiased[0].Side2Sample, out var startPlane));
        var connRes = FilletSectionSolver.Solve(staggeredBiased, new FilletParameters
        {
            SectionType = FilletSectionType.G1Circular,
            Bias = d1 / d2,
            StartFlow = EdgeAlignMode.ConnectEnds,
            EndFlow = EdgeAlignMode.ConnectEnds
        });
        double startDev = MaxEndColumnPlaneDeviation(connRes.Surface, 0, staggeredBiased[0].Side1Sample.Position, startPlane);
        Assert.True(startDev < 1e-10, $"Biased G1Circular Connect start CVs deviated by {startDev}");
    }

    [Theory]
    [InlineData(2.0)]
    [InlineData(0.5)]
    public void UseMinimumRadius_WithAsymmetricLead_ConvergesCleanly(double lead)
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 5.0, openingAngleDeg: 90.0);

        var baseParams = new FilletParameters
        {
            ConstructionType = FilletConstructionType.ArcChord,
            SectionType = FilletSectionType.G2Curvature,
            SpecifyMode = FilletSpecifyMode.ChordalLength,
            FormFactor = 0.35,
            Lead = lead,
            UseMinimumRadius = false
        };

        var lowRes = FilletSectionSolver.Solve(stations, baseParams);
        var highRes = FilletSectionSolver.Solve(stations, baseParams with { FormFactor = 2.0 });
        Assert.True(highRes.MeasuredMinRadius > lowRes.MeasuredMinRadius * 1.05,
            $"Expected FormFactor to increase min radius at Lead={lead}: low={lowRes.MeasuredMinRadius}, high={highRes.MeasuredMinRadius}");

        double targetMinR = 0.5 * (lowRes.MeasuredMinRadius + highRes.MeasuredMinRadius);
        var protectedRes = FilletSectionSolver.Solve(stations, baseParams with
        {
            UseMinimumRadius = true,
            MinimumRadius = targetMinR
        });

        Assert.True(protectedRes.MinRadiusAdjusted);
        Assert.True(protectedRes.MinRadiusAchieved);
        Assert.True(protectedRes.EffectiveFormFactor > 0.35);
        Assert.True(protectedRes.EffectiveFormFactor <= 2.0);
        Assert.True(protectedRes.MeasuredMinRadius >= targetMinR - 1e-4,
            $"Lead={lead}: MeasuredMinRadius={protectedRes.MeasuredMinRadius} < target={targetMinR}");
        Assert.True(protectedRes.Side1Metrics.MaxPositionError < 1e-4);
        Assert.True(protectedRes.Side2Metrics.MaxPositionError < 1e-4);
        Assert.True(protectedRes.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(protectedRes.Side2Metrics.MaxTangentAngleDeg < 0.05);
    }
}
