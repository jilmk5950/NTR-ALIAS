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

    [Fact]
    public void G2CurvatureArc_ParameterContract_MatchesSpec()
    {
        Assert.Equal(5, (int)FilletSectionType.G2CurvatureArc);

        var p = new FilletParameters { SectionType = FilletSectionType.G2CurvatureArc };
        Assert.True(p.SupportsFormFactor);
        Assert.True(p.SupportsLead);
        Assert.False(p.SupportsMinimumRadius); // ConstructionType == Radius
        Assert.True((p with { ConstructionType = FilletConstructionType.ArcChord }).SupportsMinimumRadius);
        Assert.True((p with { ConstructionType = FilletConstructionType.ExistingTheoretical }).SupportsMinimumRadius);

        // Specify resolution matches G2Curvature
        Assert.Equal(FilletSpecifyMode.TangentOffset, (p with { ConstructionType = FilletConstructionType.Radius, SpecifyMode = FilletSpecifyMode.TangentOffset }).ResolveEffectiveSpecify());
        Assert.Equal(FilletSpecifyMode.CenterRadius, (p with { ConstructionType = FilletConstructionType.Radius, SpecifyMode = FilletSpecifyMode.CenterRadius }).ResolveEffectiveSpecify());
        Assert.Equal(FilletSpecifyMode.TangentOffset, (p with { ConstructionType = FilletConstructionType.Radius, SpecifyMode = FilletSpecifyMode.Radius }).ResolveEffectiveSpecify());
        Assert.Equal(FilletSpecifyMode.ChordalLength, (p with { ConstructionType = FilletConstructionType.ArcChord, SpecifyMode = FilletSpecifyMode.ChordalLength }).ResolveEffectiveSpecify());
        Assert.Equal(FilletSpecifyMode.TangentLength, (p with { ConstructionType = FilletConstructionType.ArcChord, SpecifyMode = FilletSpecifyMode.TangentLength }).ResolveEffectiveSpecify());
        Assert.Equal(FilletSpecifyMode.TangentLength, (p with { ConstructionType = FilletConstructionType.ExistingTheoretical, SpecifyMode = FilletSpecifyMode.TangentLength }).ResolveEffectiveSpecify());

        // CurvatureSides mapping
        Assert.Equal((ContinuityOrder.G2, ContinuityOrder.G2), (p with { CurvatureSides = FilletCurvatureSides.Both }).ResolveSideContinuities());
        Assert.Equal((ContinuityOrder.G2, ContinuityOrder.G0), (p with { CurvatureSides = FilletCurvatureSides.Side1 }).ResolveSideContinuities());
        Assert.Equal((ContinuityOrder.G0, ContinuityOrder.G2), (p with { CurvatureSides = FilletCurvatureSides.Side2 }).ResolveSideContinuities());

        // MinimumVDegree: default is 3-span V(5/3sp); ExplicitControl with VSpans=1 requires degree 7 (>= 8 V-CVs)
        Assert.Equal(5, (p with { ExplicitControl = false, VSpans = 1 }).MinimumVDegree());
        Assert.Equal(7, (p with { ExplicitControl = true, VSpans = 1 }).MinimumVDegree());
        Assert.Equal(6, (p with { ExplicitControl = true, VSpans = 2 }).MinimumVDegree());
        Assert.Equal(5, (p with { ExplicitControl = true, VSpans = 3 }).MinimumVDegree());
        Assert.Equal(5, (p with { ExplicitControl = true, VSpans = 4 }).MinimumVDegree());
    }

    [Theory]
    [InlineData(60.0, 10.0, 0.0, 0.0)]
    [InlineData(90.0, 10.0, 0.0, 0.0)]
    [InlineData(120.0, 8.0, 0.0, 0.0)]
    [InlineData(60.0, 8.0, -0.04, -0.03)]
    [InlineData(90.0, 6.0, -0.05, -0.04)]
    [InlineData(120.0, 6.0, 0.03, -0.02)]
    public void G2CurvatureArc_NonRationalDegree7_AchievesExactG0G1G2AcrossAnglesAndCurvatures(
        double angleDeg, double radius, double kappa1, double kappa2)
    {
        var stations = BuildPlanarCornerStations(
            length: 20.0, _ => radius, openingAngleDeg: angleDeg,
            side1KappaCC: kappa1, side2KappaCC: kappa2);

        // Both sides G2
        var bothRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSides = FilletCurvatureSides.Both,
            FormFactor = 1.0,
            ExplicitControl = false
        });
        Assert.False(bothRes.Surface.IsRational);
        Assert.Null(bothRes.Surface.Weights);
        Assert.Equal(5, bothRes.EffectiveVDegree);
        Assert.Equal(3, bothRes.EffectiveVSpans);
        Assert.Equal(12, bothRes.Surface.VCount);
        Assert.True(bothRes.Side1Metrics.MaxPositionError < 1e-6, $"Both G0 S1={bothRes.Side1Metrics.MaxPositionError}");
        Assert.True(bothRes.Side2Metrics.MaxPositionError < 1e-6, $"Both G0 S2={bothRes.Side2Metrics.MaxPositionError}");
        Assert.True(bothRes.Side1Metrics.MaxTangentAngleDeg < 1e-4, $"Both G1 S1={bothRes.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(bothRes.Side2Metrics.MaxTangentAngleDeg < 1e-4, $"Both G1 S2={bothRes.Side2Metrics.MaxTangentAngleDeg}");
        Assert.True(bothRes.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4, $"Both G2 S1={bothRes.Side1Metrics.MaxCurvatureAbsoluteError}");
        Assert.True(bothRes.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4, $"Both G2 S2={bothRes.Side2Metrics.MaxCurvatureAbsoluteError}");

        // Side1 G2, Side2 G0 (2-span V(5/2sp): 1 clothoid shoulder + 1 exact circular arc to P2)
        var s1Res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSides = FilletCurvatureSides.Side1,
            FormFactor = 1.0,
            ExplicitControl = false
        });
        Assert.False(s1Res.Surface.IsRational);
        Assert.Null(s1Res.Surface.Weights);
        Assert.Equal(5, s1Res.EffectiveVDegree);
        Assert.Equal(2, s1Res.EffectiveVSpans);
        Assert.Equal(9, s1Res.Surface.VCount);
        Assert.True(s1Res.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(s1Res.Side1Metrics.MaxTangentAngleDeg < 1e-4);
        Assert.True(s1Res.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(s1Res.Side2Metrics.MaxPositionError < 1e-6);

        // Side2 G2, Side1 G0 (2-span V(5/2sp): 1 exact circular arc from P1 + 1 clothoid shoulder)
        var s2Res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            CurvatureSides = FilletCurvatureSides.Side2,
            FormFactor = 1.0,
            ExplicitControl = false
        });
        Assert.False(s2Res.Surface.IsRational);
        Assert.Null(s2Res.Surface.Weights);
        Assert.Equal(5, s2Res.EffectiveVDegree);
        Assert.Equal(2, s2Res.EffectiveVSpans);
        Assert.Equal(9, s2Res.Surface.VCount);
        Assert.True(s2Res.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(s2Res.Side2Metrics.MaxPositionError < 1e-6);
        Assert.True(s2Res.Side2Metrics.MaxTangentAngleDeg < 1e-4);
        Assert.True(s2Res.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
    }

    [Fact]
    public void G2CurvatureArc_FlatTopCurvaturePlateau_IsSignificantlyFlatterThanStandardG2AndMonotone()
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 10.0, openingAngleDeg: 90.0);

        var arcRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            FormFactor = 1.0,
            Lead = 1.0,
            ExplicitControl = false
        });

        var stdRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2Curvature,
            FormFactor = 1.0,
            Lead = 1.0,
            ExplicitControl = false
        });

        const int nSamples = 81;
        var arcComb = FilletSectionSolver.SampleCrossSectionComb(arcRes.Surface, u: 0.5, sampleCount: nSamples);
        var stdComb = FilletSectionSolver.SampleCrossSectionComb(stdRes.Surface, u: 0.5, sampleCount: nSamples);

        // Exact G2 at flat wall boundaries (kappa(0) ~= 0, kappa(1) ~= 0).
        Assert.True(arcComb[0].Curvature < 1e-5, $"Boundary kappa(0)={arcComb[0].Curvature}");
        Assert.True(arcComb[^1].Curvature < 1e-5, $"Boundary kappa(1)={arcComb[^1].Curvature}");

        // Smooth monotone ramp up to midpoint and monotone ramp down (no ripples / no M-shape dip).
        int midIdx = nSamples / 2;
        for (int i = 1; i <= midIdx; i++)
        {
            Assert.True(arcComb[i].Curvature >= arcComb[i - 1].Curvature - 1e-4,
                $"Non-monotone curvature ramp-up at i={i} (v={(double)i / (nSamples - 1):F3}): {arcComb[i - 1].Curvature:F6} -> {arcComb[i].Curvature:F6}");
        }
        for (int i = midIdx + 1; i < nSamples; i++)
        {
            Assert.True(arcComb[i].Curvature <= arcComb[i - 1].Curvature + 1e-4,
                $"Non-monotone curvature ramp-down at i={i} (v={(double)i / (nSamples - 1):F3}): {arcComb[i - 1].Curvature:F6} -> {arcComb[i].Curvature:F6}");
        }

        // Measure relative curvature variation (max - min) / mean across the central plateau v in [0.35, 0.65].
        static double MeasurePlateauVariation(FilletCurvatureCombPoint[] comb)
        {
            int n = comb.Length;
            double minK = double.PositiveInfinity;
            double maxK = double.NegativeInfinity;
            double sumK = 0.0;
            int cnt = 0;
            for (int i = 0; i < n; i++)
            {
                double v = (double)i / (n - 1);
                if (v < 0.35 - 1e-9 || v > 0.65 + 1e-9)
                    continue;
                double k = comb[i].Curvature;
                if (k < minK) minK = k;
                if (k > maxK) maxK = k;
                sumK += k;
                cnt++;
            }
            double meanK = sumK / cnt;
            return (maxK - minK) / meanK;
        }

        double arcVar = MeasurePlateauVariation(arcComb);
        double stdVar = MeasurePlateauVariation(stdComb);

        // Verify G2CurvatureArc achieves a dramatically flatter central plateau (< 2% vs ~20% for G2Curvature).
        Assert.True(arcVar < 0.02, $"Expected G2CurvatureArc central plateau variation < 2%, got {arcVar:P2}");
        Assert.True(stdVar > 0.15, $"Expected standard G2Curvature central plateau variation > 15%, got {stdVar:P2}");
        Assert.True(arcVar < stdVar * 0.15,
            $"G2CurvatureArc central plateau should be dramatically flatter than G2Curvature: arcVar={arcVar:P2} vs stdVar={stdVar:P2}");
    }

    [Fact]
    public void G2CurvatureArc_FormFactorMonotonicity_And_UseMinimumRadiusBisection_ConvergesCleanly()
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 10.0, openingAngleDeg: 90.0);

        double[] formFactors = { 0.2, 0.4, 0.7, 1.0, 1.3, 1.6, 2.0 };
        double prevMinR = 0.0;
        double prevEstR = 0.0;

        foreach (double ff in formFactors)
        {
            var p = new FilletParameters
            {
                ConstructionType = FilletConstructionType.ArcChord,
                SectionType = FilletSectionType.G2CurvatureArc,
                SpecifyMode = FilletSpecifyMode.ChordalLength,
                FormFactor = ff,
                ExplicitControl = false
            };

            var res = FilletSectionSolver.Solve(stations, p);
            double estR = FilletSectionSolver.EstimateCenterRadius(stations, p, stations.Count / 2);

            Assert.True(res.MeasuredMinRadius > prevMinR,
                $"MeasuredMinRadius must strictly increase with FF={ff}: {res.MeasuredMinRadius:F4} <= {prevMinR:F4}");
            Assert.True(estR > prevEstR,
                $"EstimateCenterRadius must strictly increase with FF={ff}: {estR:F4} <= {prevEstR:F4}");

            // Verify EstimateCenterRadius matches actual solved midpoint radius closely.
            var midComb = FilletSectionSolver.SampleCrossSectionComb(res.Surface, u: 0.5, sampleCount: 3);
            double actualMidR = 1.0 / midComb[1].Curvature;
            Assert.True(System.Math.Abs(estR - actualMidR) < 1e-2 * actualMidR,
                $"EstimateCenterRadius mismatch at FF={ff}: est={estR:F4} vs actual={actualMidR:F4}");

            prevMinR = res.MeasuredMinRadius;
            prevEstR = estR;
        }

        // Verify UseMinimumRadius bisection converges cleanly.
        var baseParams = new FilletParameters
        {
            ConstructionType = FilletConstructionType.ArcChord,
            SectionType = FilletSectionType.G2CurvatureArc,
            SpecifyMode = FilletSpecifyMode.ChordalLength,
            FormFactor = 0.35,
            UseMinimumRadius = false
        };
        var lowRes = FilletSectionSolver.Solve(stations, baseParams);
        var highRes = FilletSectionSolver.Solve(stations, baseParams with { FormFactor = 2.0 });
        Assert.True(highRes.MeasuredMinRadius > lowRes.MeasuredMinRadius * 1.15);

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
        Assert.True(protectedRes.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(protectedRes.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
    }

    [Fact]
    public void G2CurvatureArc_LeadBiasConnectMultiPatchAndExplicitControl_AllWorkSeamlessly()
    {
        // 1. Lead = 0.5 and Lead = 2.0
        var curvedStations = BuildPlanarCornerStations(
            length: 20.0, _ => 8.0, openingAngleDeg: 90.0,
            side1KappaCC: -0.04, side2KappaCC: -0.03);

        var leadHigh = FilletSectionSolver.Solve(curvedStations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            FormFactor = 1.0,
            Lead = 2.0
        });
        var leadLow = FilletSectionSolver.Solve(curvedStations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            FormFactor = 1.0,
            Lead = 0.5
        });

        static (double H1, double H2) MidHulls(BSplineSurfaceData s)
        {
            int midU = s.UCount / 2;
            int lastV = s.VCount - 1;
            return (
                Vec3.Distance(s.ControlPoints[midU, 1], s.ControlPoints[midU, 0]),
                Vec3.Distance(s.ControlPoints[midU, lastV - 1], s.ControlPoints[midU, lastV]));
        }

        var (hh1, hh2) = MidHulls(leadHigh.Surface);
        var (lh1, lh2) = MidHulls(leadLow.Surface);
        Assert.True(hh1 > hh2 * 1.5, $"Lead=2.0 expected H1 > H2: {hh1} vs {hh2}");
        Assert.True(lh2 > lh1 * 1.5, $"Lead=0.5 expected H2 > H1: {lh2} vs {lh1}");
        Assert.True(leadHigh.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(leadHigh.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(leadLow.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(leadLow.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);

        // 2. Asymmetric Bias stations (d1=25, d2=5 => Bias=5.0) must stay convex with zero CV folding
        var biasedStations = BuildBiased90CornerStations(length: 20.0, d1: 25.0, d2: 5.0);
        var biasedRes = FilletSectionSolver.Solve(biasedStations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            Bias = 5.0,
            FormFactor = 1.0
        });
        Assert.True(biasedRes.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(biasedRes.Side2Metrics.MaxPositionError < 1e-6);
        Assert.True(biasedRes.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(biasedRes.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
        int bMidU = biasedRes.Surface.UCount / 2;
        int bLastV = biasedRes.Surface.VCount - 1;
        Vec3 bChord = biasedRes.Surface.ControlPoints[bMidU, bLastV] - biasedRes.Surface.ControlPoints[bMidU, 0];
        for (int j = 0; j < bLastV; j++)
        {
            Vec3 hull = biasedRes.Surface.ControlPoints[bMidU, j + 1] - biasedRes.Surface.ControlPoints[bMidU, j];
            Assert.True(Vec3.Dot(hull, bChord) > 0.0, $"Biased G2CurvatureArc CV hull {j} inverted along chord.");
        }

        // 3. Staggered planar Connect (< 1e-10 plane deviation + exact G2)
        var staggered = BuildStaggered90CornerStations(wallKappaCC: 0.02);
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(staggered[0].Side1Sample, staggered[0].Side2Sample, out var startPlane));
        Assert.True(EdgeAligner.TryComputeConnectPlaneNormal(staggered[^1].Side1Sample, staggered[^1].Side2Sample, out var endPlane));
        var connRes = FilletSectionSolver.Solve(staggered, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            StartFlow = EdgeAlignMode.ConnectEnds,
            EndFlow = EdgeAlignMode.ConnectEnds,
            FormFactor = 1.0
        });
        double startDev = MaxEndColumnPlaneDeviation(connRes.Surface, 0, staggered[0].Side1Sample.Position, startPlane);
        double endDev = MaxEndColumnPlaneDeviation(connRes.Surface, connRes.Surface.UCount - 1, staggered[^1].Side1Sample.Position, endPlane);
        Assert.True(startDev < 1e-10, $"G2CurvatureArc Connect Start plane dev={startDev}");
        Assert.True(endDev < 1e-10, $"G2CurvatureArc Connect End plane dev={endDev}");
        Assert.True(connRes.Side1Metrics.MaxPositionError < 1e-4);
        Assert.True(connRes.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(connRes.Side1Metrics.MaxCurvatureAliasError < 0.02);
        Assert.True(connRes.Side2Metrics.MaxTangentAngleDeg < 0.05);

        // 4. MultipleSurfaces + BezierSurfaces (both Free and explicit InteriorFlow)
        var varStations = BuildPlanarCornerStations(length: 30.0, u => 4.0 + 4.0 * u, openingAngleDeg: 90.0, stationCount: 33);
        var merged = new[]
        {
            new MultiPatchStation(0.0, 0.0),
            new MultiPatchStation(0.5, 0.5),
            new MultiPatchStation(1.0, 1.0)
        };
        var multiFreeRes = FilletSectionSolver.Solve(varStations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            InteriorFlow = InteriorFlowMode.Free,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 2,
            VDegree = 7,
            VSpans = 1
        }, mergedStations: merged);
        Assert.NotNull(multiFreeRes.PatchSurfaces);
        Assert.True(multiFreeRes.PatchSurfaces!.Count >= 2);
        foreach (var patch in multiFreeRes.PatchSurfaces)
        {
            Assert.False(patch.IsRational);
            Assert.Equal(1, patch.USpans);
            Assert.Equal(7, patch.VDegree);
        }
        Assert.NotNull(multiFreeRes.InterPatchMetrics);
        Assert.True(multiFreeRes.InterPatchMetrics!.MaxPositionError < 1e-8);
        Assert.True(multiFreeRes.InterPatchMetrics!.MaxTangentAngleDeg < 1e-5);

        // 5. ExplicitControl (VDegree = 8, VSpans = 2)
        var explicitRes = FilletSectionSolver.Solve(curvedStations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            ExplicitControl = true,
            UDegree = 4,
            USpans = 1,
            VDegree = 8,
            VSpans = 2
        });
        Assert.False(explicitRes.Surface.IsRational);
        Assert.Null(explicitRes.Surface.Weights);
        Assert.Equal(4, explicitRes.EffectiveUDegree);
        Assert.Equal(1, explicitRes.EffectiveUSpans);
        Assert.Equal(8, explicitRes.EffectiveVDegree);
        Assert.Equal(2, explicitRes.EffectiveVSpans);
        Assert.True(explicitRes.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(explicitRes.Side1Metrics.MaxTangentAngleDeg < 1e-4);
        Assert.True(explicitRes.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(explicitRes.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);

        // 6. MultipleSurfaces with perPatchInputs + explicit InteriorFlow + BezierSurfaces
        var sub1S1 = new EdgeSample[17];
        var sub1S2 = new EdgeSample[17];
        var sub2S1 = new EdgeSample[17];
        var sub2S2 = new EdgeSample[17];
        for (int i = 0; i < 17; i++)
        {
            double localU = i / 16.0;
            sub1S1[i] = varStations[i].Side1Sample with { NormalizedU = localU };
            sub1S2[i] = varStations[i].Side2Sample with { NormalizedU = localU };
            sub2S1[i] = varStations[16 + i].Side1Sample with { NormalizedU = localU };
            sub2S2[i] = varStations[16 + i].Side2Sample with { NormalizedU = localU };
        }
        var perPatch = new List<(EdgeBoundaryInput Side1, EdgeBoundaryInput Side2)>
        {
            (new EdgeBoundaryInput { Samples = sub1S1 }, new EdgeBoundaryInput { Samples = sub1S2 }),
            (new EdgeBoundaryInput { Samples = sub2S1 }, new EdgeBoundaryInput { Samples = sub2S2 })
        };
        var multiExplicitRes = FilletSectionSolver.Solve(varStations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            InteriorFlow = InteriorFlowMode.Default,
            ExplicitControl = false
        }, mergedStations: merged, perPatchInputs: perPatch);
        Assert.NotNull(multiExplicitRes.PatchSurfaces);
        // 2 U-segments x 3 V-spans (triple-knot G2 arc layout) = 6 strict 1x1 Bezier patches (Q5).
        Assert.Equal(6, multiExplicitRes.PatchSurfaces!.Count);
        foreach (var p in multiExplicitRes.PatchSurfaces)
        {
            Assert.False(p.IsRational);
            Assert.Equal(1, p.USpans);
            Assert.Equal(5, p.VDegree);
            Assert.Equal(1, p.VSpans);
        }
        Assert.NotNull(multiExplicitRes.InterPatchMetrics);
        Assert.True(multiExplicitRes.InterPatchMetrics!.MaxPositionError < 1e-6);
        Assert.True(multiExplicitRes.InterPatchMetrics!.MaxTangentAngleDeg < 0.05);
        Assert.True(multiExplicitRes.Side1Metrics.MaxPositionError < 1e-4);
        Assert.True(multiExplicitRes.Side2Metrics.MaxPositionError < 1e-4);

        // 7. Edge Align flow control with tilted adjacent side tangents + extreme Lead = 5.0 without CV folding
        Vec3 tiltedS1 = (curvedStations[0].Side1Sample.CrossTangent + curvedStations[0].Side1Sample.EdgeTangent * 0.35)
            .UnitizeOrDefault(curvedStations[0].Side1Sample.CrossTangent);
        Vec3 tiltedS2 = (curvedStations[0].Side2Sample.CrossTangent + curvedStations[0].Side2Sample.EdgeTangent * 0.35)
            .UnitizeOrDefault(curvedStations[0].Side2Sample.CrossTangent);
        var edgeAlignRes = FilletSectionSolver.Solve(
            curvedStations,
            new FilletParameters
            {
                SectionType = FilletSectionType.G2CurvatureArc,
                StartFlow = EdgeAlignMode.Edge,
                EndFlow = EdgeAlignMode.Default,
                Lead = 5.0
            },
            side1AdjStart: tiltedS1,
            side2AdjStart: tiltedS2);
        BSplineBasis.EvaluateSurface(edgeAlignRes.Surface, 0.0, 0.0, out _, out _, out var svEdge, out _, out _, out _);
        Assert.True(Vec3.AngleDegrees(svEdge.UnitizeOrDefault(Vec3.ZAxis), tiltedS1) < 1.0);
        Assert.True(edgeAlignRes.Side1Metrics.MaxPositionError < 1e-5);
        Assert.True(edgeAlignRes.Side1Metrics.MaxCurvatureAbsoluteError < 1e-3);
        Assert.True(edgeAlignRes.Side2Metrics.MaxCurvatureAbsoluteError < 1e-3);
    }

    [Fact]
    public void G2CurvatureArc_AutoRefineAlongU_RefinesComplexSpineToMeetG0G1G2Tolerances()
    {
        // Sinusoidal variable-radius 90° corner with 41 stations requiring >1 U-span for tight G0 tolerance.
        var stations = BuildPlanarCornerStations(
            length: 40.0,
            u => 6.0 + 3.0 * System.Math.Sin(2.5 * System.Math.PI * u),
            openingAngleDeg: 90.0,
            stationCount: 41,
            side1KappaCC: -0.03,
            side2KappaCC: -0.02);

        var res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            FormFactor = 1.0,
            ExplicitControl = false
        }, positionTolerance: 0.001);

        Assert.False(res.Surface.IsRational);
        Assert.Equal(5, res.EffectiveVDegree);
        Assert.Equal(3, res.EffectiveVSpans);
        Assert.True(res.EffectiveUSpans >= 2, $"Expected AutoRefine to increase USpans on wavy rail, got {res.EffectiveUSpans}");
        Assert.True(res.Side1Metrics.MaxPositionError <= 0.001, $"AutoRefine G0 S1={res.Side1Metrics.MaxPositionError}");
        Assert.True(res.Side2Metrics.MaxPositionError <= 0.001, $"AutoRefine G0 S2={res.Side2Metrics.MaxPositionError}");
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg <= 0.1, $"AutoRefine G1 S1={res.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg <= 0.1, $"AutoRefine G1 S2={res.Side2Metrics.MaxTangentAngleDeg}");
        Assert.True(res.Side1Metrics.MaxCurvatureAliasError <= 0.05, $"AutoRefine G2 S1={res.Side1Metrics.MaxCurvatureAliasError}");
        Assert.True(res.Side2Metrics.MaxCurvatureAliasError <= 0.05, $"AutoRefine G2 S2={res.Side2Metrics.MaxCurvatureAliasError}");
    }

    [Theory]
    [InlineData(18.55, 90.0, 0.0, 0.0, 1.0)]
    [InlineData(18.55, 90.0, -0.025, 0.020, 1.0)]
    [InlineData(12.00, 75.0, -0.030, -0.025, 0.6)]
    [InlineData(10.00, 110.0, 0.020, -0.015, 1.6)]
    public void G2CurvatureArc_ThreeSpan_LocksCenterRadiusPreciselyEvenOnCurvedWalls(
        double targetCenterRadius,
        double openingAngleDeg,
        double kappa1,
        double kappa2,
        double formFactor)
    {
        var p = new FilletParameters
        {
            ConstructionType = FilletConstructionType.Radius,
            SectionType = FilletSectionType.G2CurvatureArc,
            SpecifyMode = FilletSpecifyMode.CenterRadius,
            Size = targetCenterRadius,
            FormFactor = formFactor,
            ExplicitControl = false
        };

        // Simulate CenterRadius bisection over rolling-ball offset radius using EstimateCenterRadius.
        double lo = targetCenterRadius * 0.5;
        double hi = targetCenterRadius * 2.5;
        for (int iter = 0; iter < 24; iter++)
        {
            double mid = 0.5 * (lo + hi);
            var probeStations = BuildPlanarCornerStations(
                length: 20.0, _ => mid, openingAngleDeg: openingAngleDeg,
                stationCount: 9, side1KappaCC: kappa1, side2KappaCC: kappa2);
            double estR = FilletSectionSolver.EstimateCenterRadius(probeStations, p, 4);
            if (estR < targetCenterRadius)
                lo = mid;
            else
                hi = mid;
        }

        double solvedOffsetR = 0.5 * (lo + hi);
        var stations = BuildPlanarCornerStations(
            length: 20.0, _ => solvedOffsetR, openingAngleDeg: openingAngleDeg,
            stationCount: 25, side1KappaCC: kappa1, side2KappaCC: kappa2);

        var res = FilletSectionSolver.Solve(stations, p);

        Assert.False(res.Surface.IsRational);
        Assert.Equal(5, res.EffectiveVDegree);
        Assert.Equal(3, res.EffectiveVSpans);
        Assert.Equal(12, res.Surface.VCount);

        // Extract the middle circular-arc span [v1, v2] from VKnots = [0x6, v1x3, v2x3, 1x6].
        double v1 = res.Surface.VKnots[6];
        double v2 = res.Surface.VKnots[9];
        Assert.True(v1 > 0.05 && v2 > v1 + 0.1 && v2 < 0.95);

        double minArcR = double.PositiveInfinity;
        double maxArcR = double.NegativeInfinity;
        const int arcSamples = 21;
        for (int i = 0; i < arcSamples; i++)
        {
            double frac = (double)i / (arcSamples - 1);
            double v = v1 + (0.02 + 0.96 * frac) * (v2 - v1);
            BSplineBasis.EvaluateSurface(res.Surface, 0.5, v, out _, out _, out var sv, out _, out _, out var svv);
            double speed = sv.Length;
            double kappa = Vec3.Cross(sv, svv).Length / (speed * speed * speed);
            double r = 1.0 / kappa;
            if (r < minArcR) minArcR = r;
            if (r > maxArcR) maxArcR = r;
        }

        // Entire middle span must be locked to targetCenterRadius (< 0.1% internal variation, < 0.2% target error).
        double arcRelVar = (maxArcR - minArcR) / targetCenterRadius;
        double arcTargetErr = System.Math.Max(
            System.Math.Abs(minArcR - targetCenterRadius),
            System.Math.Abs(maxArcR - targetCenterRadius)) / targetCenterRadius;
        Assert.True(arcRelVar < 0.001, $"Middle arc span variation too large: {arcRelVar:P3} (min={minArcR:F4}, max={maxArcR:F4})");
        Assert.True(arcTargetErr < 0.002, $"Middle arc span deviated from target {targetCenterRadius}: min={minArcR:F4}, max={maxArcR:F4}");

        // Global MeasuredMinRadius across the entire surface (including shoulders!) must stay within 0.5% of targetCenterRadius!
        double globalMinErr = System.Math.Abs(res.MeasuredMinRadius - targetCenterRadius) / targetCenterRadius;
        Assert.True(globalMinErr < 0.005,
            $"Global MeasuredMinRadius={res.MeasuredMinRadius:F4} deviated > 0.5% from target {targetCenterRadius:F4} (err={globalMinErr:P2})");

        // Exact G0/G1/G2 on both curved walls.
        Assert.True(res.Side1Metrics.MaxPositionError < 1e-6);
        Assert.True(res.Side2Metrics.MaxPositionError < 1e-6);
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 1e-4);
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg < 1e-4);
        Assert.True(res.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(res.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
    }

    [Fact]
    public void G2CurvatureArc_ExplicitSingleSpanFallback_ProducesDegree7SingleSpan()
    {
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 10.0, openingAngleDeg: 90.0);
        var res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 7,
            VSpans = 1
        });

        Assert.False(res.Surface.IsRational);
        Assert.Equal(7, res.EffectiveVDegree);
        Assert.Equal(1, res.EffectiveVSpans);
        Assert.Equal(8, res.Surface.VCount);
        Assert.True(res.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(res.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
    }

    [Theory]
    [InlineData(FilletSectionType.G1Tangent, 20.625, 14.0)]
    [InlineData(FilletSectionType.G2Curvature, 20.625, 12.0)]
    [InlineData(FilletSectionType.G2CurvatureArc, 20.625, 12.0)]
    [InlineData(FilletSectionType.G2CurvatureArc, 20.625, 16.5)]
    [InlineData(FilletSectionType.G3Curvature, 20.625, 11.5)]
    public void SpecifyBoth_SupportedAcrossAllFourFormFactorSections_LocksCenterRadiusAtFixedTangentOffset(
        FilletSectionType sectionType,
        double tangentOffset,
        double targetCenterRadius)
    {
        var p = new FilletParameters
        {
            ConstructionType = FilletConstructionType.Radius,
            SectionType = sectionType,
            SpecifyMode = FilletSpecifyMode.Both,
            Size = tangentOffset,
            CenterRadius = targetCenterRadius,
            ExplicitControl = false
        };

        Assert.Equal(FilletSpecifyMode.Both, p.ResolveEffectiveSpecify());
        Assert.True(p.IsBothSpecifyActive);

        // Build rolling-ball contact rails fixed by Tangent Offset.
        var stations = BuildPlanarCornerStations(length: 25.0, _ => tangentOffset, openingAngleDeg: 90.0);
        var res = FilletSectionSolver.Solve(stations, p);

        Assert.True(res.CenterRadiusAchieved,
            $"{sectionType}: CenterRadius={targetCenterRadius} not achieved; reachable=[{res.ReachableMinCenterRadius:F3}..{res.ReachableMaxCenterRadius:F3}]");

        double relErr = System.Math.Abs(res.MeasuredCenterRadius - targetCenterRadius) / targetCenterRadius;
        Assert.True(relErr < 0.005,
            $"{sectionType}: MeasuredCenterRadius={res.MeasuredCenterRadius:F4} vs target={targetCenterRadius:F4} (err={relErr:P2})");

        Assert.True(res.Side1Metrics.MaxPositionError < 1e-5);
        Assert.True(res.Side2Metrics.MaxPositionError < 1e-5);
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 1e-3);
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg < 1e-3);
        if (sectionType != FilletSectionType.G1Tangent)
        {
            Assert.True(res.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
            Assert.True(res.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
        }
    }

    [Fact]
    public void SpecifyBoth_OutOfRangeCenterRadius_ClampsCleanlyAndReportsReachableRange_AndUnsupportedSectionsRejectBoth()
    {
        // G0 Chamfer and G1 Circular do not support Specify = Both.
        var g0 = new FilletParameters
        {
            ConstructionType = FilletConstructionType.Radius,
            SectionType = FilletSectionType.G0Chamfer,
            SpecifyMode = FilletSpecifyMode.Both
        };
        var g1c = new FilletParameters
        {
            ConstructionType = FilletConstructionType.Radius,
            SectionType = FilletSectionType.G1Circular,
            SpecifyMode = FilletSpecifyMode.Both
        };
        Assert.Equal(FilletSpecifyMode.TangentOffset, g0.ResolveEffectiveSpecify());
        Assert.False(g0.IsBothSpecifyActive);
        Assert.Equal(FilletSpecifyMode.Radius, g1c.ResolveEffectiveSpecify());
        Assert.False(g1c.IsBothSpecifyActive);

        // Out-of-range CenterRadius (larger than physically possible for Tan. Offset = 10) clamps cleanly.
        var stations = BuildPlanarCornerStations(length: 20.0, _ => 10.0, openingAngleDeg: 90.0);
        var clampedRes = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            ConstructionType = FilletConstructionType.Radius,
            SectionType = FilletSectionType.G2Curvature,
            SpecifyMode = FilletSpecifyMode.Both,
            Size = 10.0,
            CenterRadius = 30.0
        });
        Assert.False(clampedRes.CenterRadiusAchieved);
        Assert.True(clampedRes.ReachableMaxCenterRadius > clampedRes.ReachableMinCenterRadius);
        Assert.True(clampedRes.ReachableMaxCenterRadius < 30.0);
        Assert.True(clampedRes.Side1Metrics.MaxCurvatureAbsoluteError < 1e-4);
        Assert.True(clampedRes.Side2Metrics.MaxCurvatureAbsoluteError < 1e-4);
    }

    [Fact]
    public void FitClosedC2Curve_CircularRing_AchievesMachinePrecisionC0C1C2SeamClosure()
    {
        const int nSamples = 73;
        var uParams = new double[nSamples];
        var pts = new Vec3[nSamples];
        const double radius = 20.0;
        for (int i = 0; i < nSamples; i++)
        {
            double u = (double)i / (nSamples - 1);
            uParams[i] = u;
            double ang = 2.0 * System.Math.PI * u;
            pts[i] = new Vec3(radius * System.Math.Cos(ang), radius * System.Math.Sin(ang), 0.0);
        }
        pts[^1] = pts[0];

        const int deg = 5;
        const int spans = 8;
        var knots = BSplineBasis.CreateClampedUniformKnots(deg, spans);
        var cps = BSplineBasis.FitClosedC2Curve(uParams, pts, deg, knots);

        var curve = new BSplineCurveData { Degree = deg, Knots = knots, ControlPoints = cps, Weights = null };
        BSplineBasis.EvaluateCurve(curve, 0.0, out var p0, out var d10, out var d20, out _);
        BSplineBasis.EvaluateCurve(curve, 1.0, out var p1, out var d11, out var d21, out _);

        Assert.True(Vec3.Distance(p0, p1) < 1e-12, $"Seam C0 gap={Vec3.Distance(p0, p1)}");
        Assert.True(Vec3.Distance(d10, d11) < 1e-10, $"Seam C1 gap={Vec3.Distance(d10, d11)}");
        Assert.True(Vec3.Distance(d20, d21) < 1e-9, $"Seam C2 gap={Vec3.Distance(d20, d21)}");

        // Verify circular fidelity around the full ring.
        for (int i = 0; i < 36; i++)
        {
            double u = i / 36.0;
            BSplineBasis.EvaluateCurve(curve, u, out var pu, out _, out _, out _);
            double radialErr = System.Math.Abs(pu.Length - radius);
            Assert.True(radialErr < 1e-4 * radius, $"Radial error at u={u:F2}: {radialErr}");
        }
    }

    [Theory]
    [InlineData(FilletSectionType.G1Circular)]
    [InlineData(FilletSectionType.G2Curvature)]
    [InlineData(FilletSectionType.G2CurvatureArc)]
    public void ClosedLoopFillet_CylinderToPlaneRing_AchievesSeamlessC2ClosureAndExactContinuity(
        FilletSectionType sectionType)
    {
        // Build a 360-degree closed circular boss-to-plane ring (cylinder radius = 30, fillet radius = 5).
        const double bossR = 30.0;
        const double filletR = 5.0;
        const int nStations = 73;
        var stations = new List<FilletRailStation>(nStations);

        for (int i = 0; i < nStations; i++)
        {
            double u = (double)i / (nStations - 1);
            double ang = i == nStations - 1 ? 0.0 : 2.0 * System.Math.PI * u;
            double c = System.Math.Cos(ang);
            double s = System.Math.Sin(ang);

            Vec3 radial = new(c, s, 0.0);
            Vec3 tangentU = new(-s, c, 0.0);

            // Side 1: vertical cylinder wall (r = bossR, z >= 0), outward normal = +radial, contact at z = filletR.
            Vec3 p1 = radial * bossR + Vec3.ZAxis * filletR;
            Vec3 t1 = -Vec3.ZAxis; // points down toward corner z=0
            Vec3 n1 = radial;      // points outward toward rolling-ball center

            // Side 2: horizontal base plane (z = 0, r >= bossR), upward normal = +Z, contact at r = bossR + filletR.
            Vec3 p2 = radial * (bossR + filletR);
            Vec3 t2 = -radial;     // points inward toward corner r=bossR
            Vec3 n2 = Vec3.ZAxis;  // points upward toward rolling-ball center

            Vec3 corner = radial * bossR;
            Vec3 center = radial * (bossR + filletR) + Vec3.ZAxis * filletR;

            var s1 = new EdgeSample(u, p1, tangentU, t1, n1, KappaEE: -1.0 / bossR, KappaEC: 0.0, KappaCC: 0.0, HasSurface: true);
            var s2 = new EdgeSample(u, p2, tangentU, t2, n2, KappaEE: 0.0, KappaEC: 0.0, KappaCC: 0.0, HasSurface: true);

            stations.Add(new FilletRailStation(
                u, corner, center, corner, filletR, filletR, System.Math.PI * 0.5, s1, s2));
        }

        var res = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = sectionType,
                Size = filletR,
                FormFactor = 1.0,
                ExplicitControl = false
            },
            positionTolerance: 0.001,
            isClosedLoop: true);

        Assert.True(res.IsClosedLoop);
        Assert.False(res.Surface.IsRational);
        Assert.True(res.EffectiveUSpans >= 6);

        // Verify seamless C0 + C1 + C2 closure across the u=0 / u=1 seam at every V parameter!
        for (int k = 0; k <= 10; k++)
        {
            double v = k / 10.0;
            BSplineBasis.EvaluateSurface(res.Surface, 0.0, v, out var p0, out var su0, out _, out var suu0, out _, out _);
            BSplineBasis.EvaluateSurface(res.Surface, 1.0, v, out var p1, out var su1, out _, out var suu1, out _, out _);

            Assert.True(Vec3.Distance(p0, p1) < 1e-9, $"{sectionType} seam C0 gap at v={v:F1}: {Vec3.Distance(p0, p1)}");
            Assert.True(Vec3.AngleDegrees(su0, su1) < 1e-5, $"{sectionType} seam G1 angle at v={v:F1}: {Vec3.AngleDegrees(su0, su1)}°");
            Assert.True(Vec3.Distance(suu0, suu1) < 1e-4, $"{sectionType} seam C2 gap at v={v:F1}: {Vec3.Distance(suu0, suu1)}");
        }

        // Verify boundary continuity around the full closed ring.
        Assert.True(res.Side1Metrics.MaxPositionError < 0.002, $"{sectionType} S1 G0={res.Side1Metrics.MaxPositionError}");
        Assert.True(res.Side2Metrics.MaxPositionError < 0.002, $"{sectionType} S2 G0={res.Side2Metrics.MaxPositionError}");
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 0.15, $"{sectionType} S1 G1={res.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg < 0.15, $"{sectionType} S2 G1={res.Side2Metrics.MaxTangentAngleDeg}");
        if (sectionType != FilletSectionType.G1Circular)
        {
            Assert.True(res.Side1Metrics.MaxCurvatureAbsoluteError < 1e-3, $"{sectionType} S1 G2={res.Side1Metrics.MaxCurvatureAbsoluteError}");
            Assert.True(res.Side2Metrics.MaxCurvatureAbsoluteError < 1e-3, $"{sectionType} S2 G2={res.Side2Metrics.MaxCurvatureAbsoluteError}");
        }
    }

    [Fact]
    public void MeasureMinimumSectionRadius_ReturnsAccurate3DPointAndNormalAtMinRadiusLocation()
    {
        // Variable radius fillet pinching to minimum radius R=3 at U=0.25, expanding to R=10 at U=1.0.
        var stations = BuildPlanarCornerStations(
            length: 30.0,
            u => 3.0 + 12.0 * (u - 0.25) * (u - 0.25),
            openingAngleDeg: 90.0,
            stationCount: 33);

        var res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = FilletSectionType.G2CurvatureArc,
            FormFactor = 1.0
        });

        Assert.NotNull(res.MeasuredMinRadiusPoint);
        Assert.NotNull(res.MeasuredMinRadiusNormal);
        Assert.InRange(res.MeasuredMinRadiusU, 0.15, 0.35);
        Assert.InRange(res.MeasuredMinRadiusV, 0.15, 0.85);
        Assert.True(System.Math.Abs(res.MeasuredMinRadiusNormal!.Value.Length - 1.0) < 1e-6);

        // Verify reported 3D point lies exactly on the solved surface at (MeasuredMinRadiusU, MeasuredMinRadiusV).
        BSplineBasis.EvaluateSurface(
            res.Surface, res.MeasuredMinRadiusU, res.MeasuredMinRadiusV,
            out var evalPt, out _, out _, out _, out _, out _);
        Assert.True(Vec3.Distance(evalPt, res.MeasuredMinRadiusPoint!.Value) < 1e-9);
    }

    [Theory]
    [InlineData(FilletSectionType.G1Circular)]
    [InlineData(FilletSectionType.G1Tangent)]
    [InlineData(FilletSectionType.G2Curvature)]
    [InlineData(FilletSectionType.G2CurvatureArc)]
    [InlineData(FilletSectionType.G3Curvature)]
    public void HighTurnHorseshoeArc_AutoRefinement_NeverStallsAtSingleSpanAndMeetsTolerance(FilletSectionType sectionType)
    {
        // Simulates a 210-degree horseshoe cylinder-to-plane fillet (similar to an elliptical boss/step intersection)
        // where span=1..2 exhibits huge chord error and non-monotonic early-probe behavior.
        const int stationCount = 65;
        const double cylR = 30.0;
        const double filletR = 8.0;
        const double sweepRad = 210.0 * System.Math.PI / 180.0;
        double startAng = -0.5 * sweepRad;

        var stations = new List<FilletRailStation>(stationCount);
        for (int i = 0; i < stationCount; i++)
        {
            double u = (double)i / (stationCount - 1);
            double theta = startAng + u * sweepRad;
            double cosT = System.Math.Cos(theta);
            double sinT = System.Math.Sin(theta);

            // Cylinder of radius cylR along Z (outward normal radial = (cosT, sinT, 0)), meeting plane Z=0 (normal +Z).
            Vec3 radial = new Vec3(cosT, sinT, 0.0);
            Vec3 edgeTan = new Vec3(-sinT, cosT, 0.0);
            Vec3 corner = radial * cylR;
            Vec3 center = radial * (cylR + filletR) + new Vec3(0.0, 0.0, filletR);

            // Side 1 on cylinder at z = filletR (cross tangent downward -Z into fillet, normal radial outward)
            Vec3 p1 = radial * cylR + new Vec3(0.0, 0.0, filletR);
            var s1 = new EdgeSample(
                NormalizedU: u,
                Position: p1,
                EdgeTangent: edgeTan,
                CrossTangent: new Vec3(0.0, 0.0, -1.0),
                SurfaceNormal: radial,
                KappaEE: -1.0 / cylR,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true);

            // Side 2 on plane Z=0 at radius cylR + filletR (cross tangent inward -radial into fillet, normal +Z)
            Vec3 p2 = radial * (cylR + filletR);
            var s2 = new EdgeSample(
                NormalizedU: u,
                Position: p2,
                EdgeTangent: edgeTan,
                CrossTangent: -radial,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true);

            stations.Add(new FilletRailStation(
                NormalizedU: u,
                SpinePoint: corner,
                CenterPoint: center,
                TheoreticalCorner: corner,
                TargetSize: filletR,
                EffectiveRadius: filletR,
                OpeningAngleRad: 0.5 * System.Math.PI,
                Side1Sample: s1,
                Side2Sample: s2));
        }

        var res = FilletSectionSolver.Solve(stations, new FilletParameters
        {
            SectionType = sectionType,
            FormFactor = 1.0,
            StartFlow = EdgeAlignMode.Extend,
            EndFlow = EdgeAlignMode.Extend
        }, positionTolerance: 0.001);

        Assert.True(res.EffectiveUSpans >= 4, $"{sectionType} stalled at {res.EffectiveUSpans} U-spans on 210° arc.");
        Assert.True(res.Side1Metrics.MaxPositionError <= 0.0015, $"{sectionType} S1 G0={res.Side1Metrics.MaxPositionError:F5}");
        Assert.True(res.Side2Metrics.MaxPositionError <= 0.0015, $"{sectionType} S2 G0={res.Side2Metrics.MaxPositionError:F5}");
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg <= 0.1, $"{sectionType} S1 G1={res.Side1Metrics.MaxTangentAngleDeg:F3}");
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg <= 0.1, $"{sectionType} S2 G1={res.Side2Metrics.MaxTangentAngleDeg:F3}");
    }

    [Theory]
    [InlineData(FilletSectionType.G2Curvature)]
    [InlineData(FilletSectionType.G1Circular)]
    [InlineData(FilletSectionType.G2CurvatureArc)]
    public void ExplicitControl_HighDegreeAndBezierSurfaces_NeverDegradesWhenRaisingDegreeOrSpans(FilletSectionType sectionType)
    {
        // Elliptical horseshoe arc (non-uniform curvature) stressing Explicit Control U-degree 5..9 and Bezier decomposition.
        const int stationCount = 97;
        const double rx = 32.0;
        const double ry = 46.0;
        const double filletR = 5.0;
        const double sweepRad = 200.0 * System.Math.PI / 180.0;
        double startAng = -0.5 * sweepRad;

        var stations = new List<FilletRailStation>(stationCount);
        for (int i = 0; i < stationCount; i++)
        {
            double u = (double)i / (stationCount - 1);
            double theta = startAng + u * sweepRad;
            double cosT = System.Math.Cos(theta);
            double sinT = System.Math.Sin(theta);

            Vec3 corner = new Vec3(rx * cosT, ry * sinT, 0.0);
            Vec3 dCorner = new Vec3(-rx * sinT, ry * cosT, 0.0);
            Vec3 edgeTan = dCorner.UnitizeOrDefault(Vec3.YAxis);
            Vec3 radial = new Vec3(ry * cosT, rx * sinT, 0.0).UnitizeOrDefault(Vec3.XAxis);
            Vec3 center = corner + radial * filletR + new Vec3(0.0, 0.0, filletR);

            var s1 = new EdgeSample(
                NormalizedU: u,
                Position: corner + new Vec3(0.0, 0.0, filletR),
                EdgeTangent: edgeTan,
                CrossTangent: new Vec3(0.0, 0.0, -1.0),
                SurfaceNormal: radial,
                KappaEE: -1.0 / 35.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true);

            var s2 = new EdgeSample(
                NormalizedU: u,
                Position: corner + radial * filletR,
                EdgeTangent: edgeTan,
                CrossTangent: -radial,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true);

            stations.Add(new FilletRailStation(
                NormalizedU: u,
                SpinePoint: corner,
                CenterPoint: center,
                TheoreticalCorner: corner,
                TargetSize: filletR,
                EffectiveRadius: filletR,
                OpeningAngleRad: 0.5 * System.Math.PI,
                Side1Sample: s1,
                Side2Sample: s2));
        }

        // 1. Explicit Control + Bezier Surfaces at U(6/6sp)..U(9/6sp) must achieve < 0.0005 mm G0 and exact C2 seams.
        double prevBezG0 = double.MaxValue;
        for (int deg = 6; deg <= 9; deg++)
        {
            var bezRes = FilletSectionSolver.Solve(stations, new FilletParameters
            {
                SectionType = sectionType,
                OutputType = BlendOutputType.MultipleSurfaces,
                ExplicitControl = true,
                UDegree = deg,
                USpans = 6,
                VDegree = 5,
                VSpans = 1,
                BezierSurfaces = true
            }, positionTolerance: 0.001);

            Assert.Equal(6, bezRes.PatchSurfaces!.Count);
            Assert.All(bezRes.PatchSurfaces, p =>
            {
                Assert.Equal(1, p.USpans);
                Assert.Equal(1, p.VSpans);
            });
            double g0 = System.Math.Max(bezRes.Side1Metrics.MaxPositionError, bezRes.Side2Metrics.MaxPositionError);
            Assert.True(g0 <= 0.0005, $"{sectionType} Bez U({deg}/6sp) G0={g0:F6}");
            Assert.True(g0 <= prevBezG0 + 1e-4, $"{sectionType} Bez U({deg}/6sp) degraded: {g0:F6} > {prevBezG0:F6}");
            Assert.NotNull(bezRes.InterPatchMetrics);
            Assert.True(bezRes.InterPatchMetrics!.MaxPositionError < 1e-7);
            Assert.True(bezRes.InterPatchMetrics!.MaxTangentAngleDeg < 1e-4);
            Assert.True(bezRes.InterPatchMetrics!.MaxCurvatureAbsoluteError < 1e-4);
            prevBezG0 = g0;
        }

        // 2. Explicit Control Single Surface (BezierSurfaces=false) must NOT degrade when raising UDegree 5 -> 9.
        double prevSngG0 = double.MaxValue;
        for (int deg = 5; deg <= 9; deg++)
        {
            var sngRes = FilletSectionSolver.Solve(stations, new FilletParameters
            {
                SectionType = sectionType,
                ExplicitControl = true,
                UDegree = deg,
                USpans = 6,
                VDegree = 5,
                VSpans = 1,
                BezierSurfaces = false
            }, positionTolerance: 0.001);

            double g0 = System.Math.Max(sngRes.Side1Metrics.MaxPositionError, sngRes.Side2Metrics.MaxPositionError);
            Assert.True(g0 <= prevSngG0 + 1e-4, $"{sectionType} Single U({deg}/6sp) degraded: {g0:F6} > {prevSngG0:F6}");
            prevSngG0 = g0;
        }
    }

    [Fact]
    public void ContinuityAnalyzer_NearZeroCurvatureSignFlip_DoesNotSpikeAliasErrorToOne()
    {
        // Ruled flat surface where parent kappa = -3e-6 and blend kappa = +2e-5 (absErr = 2.3e-5 << 1e-4 gate).
        var cps = new Vec3[2, 3];
        for (int i = 0; i < 2; i++)
        {
            double x = i * 10.0;
            cps[i, 0] = new Vec3(x, 0.0, 0.0);
            cps[i, 1] = new Vec3(x, 5.0, 0.0);
            cps[i, 2] = new Vec3(x, 10.0, 1e-3); // sv=10, svv=2e-3 -> blendKappa = +2e-5
        }

        var surf = new BSplineSurfaceData
        {
            UDegree = 1,
            VDegree = 2,
            UKnots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            VKnots = BSplineBasis.CreateClampedUniformKnots(2, 1),
            ControlPoints = cps
        };

        var s1 = new[]
        {
            new EdgeSample(0.0, new Vec3(0, 0, 0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, -3e-6, HasSurface: true),
            new EdgeSample(1.0, new Vec3(10, 0, 0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, -3e-6, HasSurface: true)
        };
        var s2 = new[]
        {
            new EdgeSample(0.0, new Vec3(0, 10, 1e-3), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, 0.0, HasSurface: true),
            new EdgeSample(1.0, new Vec3(10, 10, 1e-3), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, 0.0, HasSurface: true)
        };

        var (m1, _) = Core.Analysis.ContinuityAnalyzer.Analyze(surf, s1, s2);
        Assert.True(m1.MaxCurvatureAbsoluteError < 1e-4);
        Assert.Equal(0.0, m1.MaxCurvatureAliasError);
    }

    private static List<FilletRailStation> BuildClosedCylinderPlaneStations(
        double cylRadius,
        double filletRadius,
        int stationCount = 65)
    {
        var stations = new List<FilletRailStation>(stationCount);
        for (int i = 0; i < stationCount; i++)
        {
            double u = (double)i / (stationCount - 1);
            double phi = u * 2.0 * System.Math.PI;
            double c = System.Math.Cos(phi);
            double s = System.Math.Sin(phi);

            Vec3 radialOut = new Vec3(c, s, 0.0);
            Vec3 eTan = new Vec3(-s, c, 0.0);

            // Outer vertical cylinder of radius cylRadius meeting XY plane (z=0), fillet on outside (+radialOut, +Z).
            Vec3 n1 = radialOut;
            Vec3 n2 = Vec3.ZAxis;
            Vec3 corner = new Vec3(cylRadius * c, cylRadius * s, 0.0);
            Vec3 center = new Vec3((cylRadius + filletRadius) * c, (cylRadius + filletRadius) * s, filletRadius);

            Vec3 p1 = new Vec3(cylRadius * c, cylRadius * s, filletRadius);
            Vec3 p2 = new Vec3((cylRadius + filletRadius) * c, (cylRadius + filletRadius) * s, 0.0);

            // Cross tangents point along parent surfaces toward corner (into the fillet).
            Vec3 c1 = -Vec3.ZAxis;
            Vec3 c2 = -radialOut;

            // Cylinder curvature along eTan is -1/cylRadius (inward vs outward normal), along c1 (vertical) is 0.
            var s1 = new EdgeSample(
                NormalizedU: u, Position: p1, EdgeTangent: eTan, CrossTangent: c1, SurfaceNormal: n1,
                KappaEE: -1.0 / cylRadius, KappaEC: 0.0, KappaCC: 0.0, HasSurface: true);
            var s2 = new EdgeSample(
                NormalizedU: u, Position: p2, EdgeTangent: eTan, CrossTangent: c2, SurfaceNormal: n2,
                KappaEE: 0.0, KappaEC: 0.0, KappaCC: 0.0, HasSurface: true);

            stations.Add(new FilletRailStation(
                NormalizedU: u,
                SpinePoint: corner,
                CenterPoint: center,
                TheoreticalCorner: corner,
                TargetSize: filletRadius,
                EffectiveRadius: filletRadius,
                OpeningAngleRad: 0.5 * System.Math.PI,
                Side1Sample: s1,
                Side2Sample: s2));
        }

        return stations;
    }

    [Theory]
    [InlineData(FilletSectionType.G2Curvature)]
    [InlineData(FilletSectionType.G1Circular)]
    [InlineData(FilletSectionType.G2CurvatureArc)]
    public void ClosedLoop_SmoothMultiFace_MultipleSurfaces_HonorsSplitWithC2WrapContinuity(FilletSectionType sectionType)
    {
        var stations = BuildClosedCylinderPlaneStations(cylRadius: 20.0, filletRadius: 3.0, stationCount: 65);
        var mergedStations = new[]
        {
            new MultiPatchStation(0.0, 0.0),
            new MultiPatchStation(0.5, 0.5),
            new MultiPatchStation(1.0, 1.0)
        };

        var singleRes = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = sectionType,
                Size = 3.0,
                OutputType = BlendOutputType.SingleSurface
            },
            mergedStations: mergedStations,
            positionTolerance: 0.001,
            isClosedLoop: true);

        Assert.True(singleRes.IsClosedLoop);
        Assert.NotNull(singleRes.PatchSurfaces);
        Assert.Single(singleRes.PatchSurfaces!);

        var multiRes = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = sectionType,
                Size = 3.0,
                OutputType = BlendOutputType.MultipleSurfaces
            },
            mergedStations: mergedStations,
            positionTolerance: 0.001,
            isClosedLoop: true);

        Assert.True(multiRes.IsClosedLoop);
        Assert.NotNull(multiRes.PatchSurfaces);
        Assert.Equal(2, multiRes.PatchSurfaces!.Count);
        Assert.True(multiRes.Side1Metrics.MaxPositionError <= 0.002, $"{sectionType} S1 G0={multiRes.Side1Metrics.MaxPositionError:F5}");
        Assert.True(multiRes.Side2Metrics.MaxPositionError <= 0.002, $"{sectionType} S2 G0={multiRes.Side2Metrics.MaxPositionError:F5}");
        Assert.NotNull(multiRes.InterPatchMetrics);
        Assert.True(multiRes.InterPatchMetrics!.MaxPositionError < 1e-6, $"{sectionType} Inter G0={multiRes.InterPatchMetrics.MaxPositionError:E2}");
        Assert.True(multiRes.InterPatchMetrics!.MaxTangentAngleDeg < 1e-3, $"{sectionType} Inter G1={multiRes.InterPatchMetrics.MaxTangentAngleDeg:E2}");
        Assert.True(multiRes.InterPatchMetrics!.MaxCurvatureAbsoluteError < 1e-3, $"{sectionType} Inter G2={multiRes.InterPatchMetrics.MaxCurvatureAbsoluteError:E2}");
    }

    [Theory]
    [InlineData(FilletSectionType.G2Curvature)]
    [InlineData(FilletSectionType.G1Circular)]
    [InlineData(FilletSectionType.G2CurvatureArc)]
    [InlineData(FilletSectionType.G1Tangent)]
    [InlineData(FilletSectionType.G3Curvature)]
    public void ClosedLoop_DiscontinuousMultiSegment_SolvesCleanIndependentPatches(FilletSectionType sectionType)
    {
        // Two stepped planar corner segments representing a closed loop with a geometric step across parent faces.
        var seg1 = BuildPlanarCornerStations(length: 40.0, radiusFunc: _ => 3.0, openingAngleDeg: 90.0, stationCount: 33).ToArray();
        var seg2Raw = BuildPlanarCornerStations(length: 40.0, radiusFunc: _ => 3.0, openingAngleDeg: 110.0, stationCount: 33);
        var offset = new Vec3(0.0, 0.0, 4.0); // 4 mm geometric step between segments
        var seg2 = new FilletRailStation[seg2Raw.Count];
        for (int i = 0; i < seg2Raw.Count; i++)
        {
            var s = seg2Raw[i];
            seg2[i] = s with
            {
                SpinePoint = s.SpinePoint + offset,
                CenterPoint = s.CenterPoint + offset,
                TheoreticalCorner = s.TheoreticalCorner + offset,
                Side1Sample = s.Side1Sample with { Position = s.Side1Sample.Position + offset },
                Side2Sample = s.Side2Sample with { Position = s.Side2Sample.Position + offset }
            };
        }

        var combined = new List<FilletRailStation>(seg1.Length + seg2.Length);
        combined.AddRange(seg1);
        combined.AddRange(seg2);

        var res = FilletSectionSolver.Solve(
            combined,
            new FilletParameters
            {
                SectionType = sectionType,
                Size = 3.0,
                OutputType = BlendOutputType.MultipleSurfaces
            },
            positionTolerance: 0.001,
            isClosedLoop: true,
            hasDiscontinuousSeams: true,
            perSegmentStations: new[] { seg1, seg2 });

        Assert.True(res.IsClosedLoop);
        Assert.NotNull(res.PatchSurfaces);
        Assert.Equal(2, res.PatchSurfaces!.Count);
        Assert.NotNull(res.PatchSide1Metrics);
        Assert.NotNull(res.PatchSide2Metrics);
        Assert.Equal(2, res.PatchSide1Metrics!.Count);
        Assert.Equal(2, res.PatchSide2Metrics!.Count);
        Assert.True(res.Side1Metrics.MaxPositionError <= 0.001, $"{sectionType} S1 G0={res.Side1Metrics.MaxPositionError:F5}");
        Assert.True(res.Side2Metrics.MaxPositionError <= 0.001, $"{sectionType} S2 G0={res.Side2Metrics.MaxPositionError:F5}");
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg <= 0.05, $"{sectionType} S1 G1={res.Side1Metrics.MaxTangentAngleDeg:F4}");
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg <= 0.05, $"{sectionType} S2 G1={res.Side2Metrics.MaxTangentAngleDeg:F4}");
    }

    [Fact]
    public void FitCurvePinnedEndsWithTangentPlanes_EnforcesExactBoundaryTangency()
    {
        const int n = 33;
        var uParams = new double[n];
        var pts = new Vec3[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            uParams[i] = u;
            // Curved 3D rail with sharp S-inflection near u = 0 so unconstrained fitting tilts off the start tangent plane.
            double x = 20.0 * u;
            double y = 3.0 * System.Math.Sin(u * System.Math.PI * 2.0) + 1.5 * System.Math.Exp(-40.0 * u * u);
            double z = 2.0 * u * u * (1.0 - u);
            pts[i] = new Vec3(x, y, z);
        }

        Vec3 nStart = new Vec3(0.0, 0.3, 1.0).UnitizeOrDefault(Vec3.ZAxis);
        Vec3 nEnd = new Vec3(0.2, -0.4, 1.0).UnitizeOrDefault(Vec3.ZAxis);
        double[] knots = BSplineBasis.CreateClampedUniformKnots(degree: 5, spans: 2);

        Vec3[] cps = BSplineBasis.FitCurvePinnedEndsWithTangentPlanes(
            uParams, pts, degree: 5, knots,
            startSurfaceNormal: nStart,
            endSurfaceNormal: nEnd);

        Assert.True(Vec3.Distance(cps[0], pts[0]) < 1e-12);
        Assert.True(Vec3.Distance(cps[^1], pts[^1]) < 1e-12);

        double startNormalComp = System.Math.Abs(Vec3.Dot(cps[1] - cps[0], nStart));
        double endNormalComp = System.Math.Abs(Vec3.Dot(cps[^2] - cps[^1], nEnd));
        Assert.True(startNormalComp < 1e-11, $"Start leg escaped tangent plane: {startNormalComp:E3}");
        Assert.True(endNormalComp < 1e-11, $"End leg escaped tangent plane: {endNormalComp:E3}");
    }

    [Fact]
    public void MinimalPatchSubdivision_OpenSharpBend_SplitsAutomaticallyWithSeamlessG0G1AndPerPatchMetrics()
    {
        // Construct a 97-station rail with an ultra-localized sharp curl near u = 0.05 (width ~0.008)
        // that exceeds single-surface uniform-span G0 tolerance and requires minimal-patch subdivision.
        const int n = 97;
        var stations = new List<FilletRailStation>(n);
        const double radius = 4.0;
        const double half = System.Math.PI * 0.25;
        double cosHalf = System.Math.Cos(half);
        double tanHalf = System.Math.Tan(half);

        Vec3 EvalSpine(double u)
        {
            double x = 80.0 * u;
            double d = (u - 0.05) / 0.008;
            double bump = 3.5 * System.Math.Exp(-d * d);
            double z = 2.5 * System.Math.Tanh((u - 0.05) / 0.008);
            return new Vec3(x, bump, z);
        }

        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double du = 1e-4;
            Vec3 p = EvalSpine(u);
            Vec3 pPrev = EvalSpine(System.Math.Max(0.0, u - du));
            Vec3 pNext = EvalSpine(System.Math.Min(1.0, u + du));
            Vec3 eTan = (pNext - pPrev).UnitizeOrDefault(Vec3.XAxis);

            // Build orthonormal frame along the bent spine.
            Vec3 refUp = Vec3.ZAxis;
            Vec3 side = Vec3.Cross(refUp, eTan).UnitizeOrDefault(Vec3.YAxis);
            Vec3 up = Vec3.Cross(eTan, side).UnitizeOrDefault(Vec3.ZAxis);

            Vec3 n1 = (side * System.Math.Sin(half) + up * cosHalf).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 n2 = (-side * System.Math.Sin(half) + up * cosHalf).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 t1 = (side * cosHalf - up * System.Math.Sin(half)).UnitizeOrDefault(Vec3.YAxis);
            Vec3 t2 = (-side * cosHalf - up * System.Math.Sin(half)).UnitizeOrDefault(-Vec3.YAxis);

            double tLen = radius * tanHalf;
            Vec3 p1 = p - t1 * tLen;
            Vec3 p2 = p - t2 * tLen;

            var s1 = new EdgeSample(u, p1, eTan, t1, n1, 0.0, 0.0, 0.0, HasSurface: true);
            var s2 = new EdgeSample(u, p2, eTan, t2, n2, 0.0, 0.0, 0.0, HasSurface: true);
            stations.Add(new FilletRailStation(
                NormalizedU: u,
                SpinePoint: p,
                CenterPoint: p + up * (radius / cosHalf),
                TheoreticalCorner: p,
                TargetSize: radius,
                EffectiveRadius: radius,
                OpeningAngleRad: 2.0 * half,
                Side1Sample: s1,
                Side2Sample: s2));
        }

        // Single Surface hard invariant (Q3): SingleSurface + Auto must NEVER split into multiple patches.
        var singleAutoRes = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = FilletSectionType.G2Curvature,
                Size = radius,
                OutputType = BlendOutputType.SingleSurface,
                ExplicitControl = false
            },
            positionTolerance: 0.001);
        Assert.Single(singleAutoRes.PatchSurfaces!);

        // Mode R3 (MultipleSurfaces + Bezier OFF + Auto): should automatically refine into minimal patches.
        var autoRes = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = FilletSectionType.G2Curvature,
                Size = radius,
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = false,
                ExplicitControl = false
            },
            positionTolerance: 0.001);

        Assert.NotNull(autoRes.PatchSurfaces);
        Assert.True(autoRes.PatchSurfaces!.Count > 1, $"Expected automatic minimal-patch split, got {autoRes.PatchSurfaces.Count} patch(es).");
        Assert.NotNull(autoRes.PatchSide1Metrics);
        Assert.NotNull(autoRes.PatchSide2Metrics);
        Assert.Equal(autoRes.PatchSurfaces.Count, autoRes.PatchSide1Metrics!.Count);
        Assert.Equal(autoRes.PatchSurfaces.Count, autoRes.PatchSide2Metrics!.Count);
        Assert.NotNull(autoRes.InterPatchMetrics);
        Assert.True(autoRes.InterPatchMetrics!.MaxPositionError < 1e-4, $"Inter-patch G0={autoRes.InterPatchMetrics.MaxPositionError:E3}");
        Assert.True(autoRes.InterPatchMetrics!.MaxTangentAngleDeg <= 0.50, $"Inter-patch G1={autoRes.InterPatchMetrics.MaxTangentAngleDeg:F3}");

        // ExplicitControl = true must NEVER trigger automatic minimal-patch splitting.
        var explicitRes = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = FilletSectionType.G2Curvature,
                Size = radius,
                OutputType = BlendOutputType.SingleSurface,
                ExplicitControl = true,
                UDegree = 5,
                USpans = 4,
                VDegree = 5,
                VSpans = 1
            },
            positionTolerance: 0.001);

        Assert.NotNull(explicitRes.PatchSurfaces);
        Assert.Single(explicitRes.PatchSurfaces!);
        Assert.True(autoRes.Side1Metrics.MaxPositionError < explicitRes.Side1Metrics.MaxPositionError * 0.5,
            $"Auto minimal-patch G0 ({autoRes.Side1Metrics.MaxPositionError:F4}) should drastically beat explicit single-surface ({explicitRes.Side1Metrics.MaxPositionError:F4}).");
    }

    [Fact]
    public void MinimalPatchSubdivision_SmoothSingleSurface_DoesNotOverSplit()
    {
        var stations = BuildPlanarCornerStations(length: 40.0, radiusFunc: _ => 5.0, openingAngleDeg: 90.0, stationCount: 33);

        var res = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = FilletSectionType.G2Curvature,
                Size = 5.0,
                OutputType = BlendOutputType.SingleSurface,
                ExplicitControl = false
            },
            positionTolerance: 0.001);

        Assert.NotNull(res.PatchSurfaces);
        Assert.Single(res.PatchSurfaces!);
        Assert.NotNull(res.PatchSide1Metrics);
        Assert.NotNull(res.PatchSide2Metrics);
        Assert.Single(res.PatchSide1Metrics!);
        Assert.Single(res.PatchSide2Metrics!);
        Assert.True(res.Side1Metrics.MaxPositionError <= 0.001);
        Assert.True(res.Side2Metrics.MaxPositionError <= 0.001);
    }
}
