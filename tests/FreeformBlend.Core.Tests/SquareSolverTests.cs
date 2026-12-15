using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Square;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class SquareSolverTests
{
    /// <summary>
    /// Samples the four boundaries of an analytic smooth surface S(u, v) = (x(u,v), y(u,v), z(u,v))
    /// with exact first and second fundamental form curvatures so all 4 sides are strictly G2-compatible.
    /// </summary>
    private static SquareBoundaryInput SampleAnalyticSurfaceBoundaries(
        Func<double, double, Vec3> evalPos,
        int sampleCount = 33,
        bool hasSurface1 = true,
        bool hasSurface2 = true,
        bool hasSurface3 = true,
        bool hasSurface4 = true)
    {
        EdgeBoundaryInput SampleEdge(int edgeIdx, bool hasSurf)
        {
            var samples = new EdgeSample[sampleCount];
            const double h = 1e-5;

            for (int k = 0; k < sampleCount; k++)
            {
                double t = (double)k / (sampleCount - 1);
                double u, v;
                switch (edgeIdx)
                {
                    case 0: u = t; v = 0.0; break; // South v=0, u:0->1, inward +v
                    case 1: u = 1.0; v = t; break; // East  u=1, v:0->1, inward -u
                    case 2: u = t; v = 1.0; break; // North v=1, u:0->1, inward -v
                    case 3: u = 0.0; v = t; break; // West  u=0, v:0->1, inward +u
                    default: throw new ArgumentOutOfRangeException(nameof(edgeIdx));
                }

                Vec3 p = evalPos(u, v);

                // Central finite differences in parametric space (extended analytically beyond [0, 1]).
                Vec3 su = (evalPos(u + h, v) - evalPos(u - h, v)) / (2.0 * h);
                Vec3 sv = (evalPos(u, v + h) - evalPos(u, v - h)) / (2.0 * h);
                Vec3 suu = (evalPos(u + h, v) - p * 2.0 + evalPos(u - h, v)) / (h * h);
                Vec3 svv = (evalPos(u, v + h) - p * 2.0 + evalPos(u, v - h)) / (h * h);
                Vec3 suv = (evalPos(u + h, v + h) - evalPos(u + h, v - h) - evalPos(u - h, v + h) + evalPos(u - h, v - h)) / (4.0 * h * h);

                Vec3 normal = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);

                // Along-edge and inward-cross parametric directions.
                Vec3 alongVec, crossVec;
                Vec3 along2, cross2, mixed;
                switch (edgeIdx)
                {
                    case 0: // South: along +u, inward +v
                        alongVec = su; crossVec = sv;
                        along2 = suu; cross2 = svv; mixed = suv;
                        break;
                    case 1: // East: along +v, inward -u
                        alongVec = sv; crossVec = -su;
                        along2 = svv; cross2 = suu; mixed = -suv;
                        break;
                    case 2: // North: along +u, inward -v
                        alongVec = su; crossVec = -sv;
                        along2 = suu; cross2 = svv; mixed = -suv;
                        break;
                    case 3: // West: along +v, inward +u
                        alongVec = sv; crossVec = su;
                        along2 = svv; cross2 = suu; mixed = suv;
                        break;
                    default:
                        throw new ArgumentOutOfRangeException(nameof(edgeIdx));
                }

                Vec3 eHat = alongVec.ProjectOntoPlane(normal).UnitizeOrDefault(Vec3.XAxis);
                Vec3 cHat = Vec3.Cross(normal, eHat).UnitizeOrDefault(Vec3.YAxis);
                if (Vec3.Dot(cHat, crossVec) < 0.0)
                    cHat = -cHat;

                // Express (eHat, cHat) in the (alongVec, crossVec) basis to compute exact II(eHat, cHat).
                double g11 = Vec3.Dot(alongVec, alongVec);
                double g12 = Vec3.Dot(alongVec, crossVec);
                double g22 = Vec3.Dot(crossVec, crossVec);
                double detG = g11 * g22 - g12 * g12;

                double L = Vec3.Dot(along2, normal);
                double M = Vec3.Dot(mixed, normal);
                double N = Vec3.Dot(cross2, normal);

                double EvalKappa(Vec3 d1, Vec3 d2)
                {
                    double r1 = Vec3.Dot(d1, alongVec);
                    double r2 = Vec3.Dot(d1, crossVec);
                    double a1 = (g22 * r1 - g12 * r2) / detG;
                    double b1 = (-g12 * r1 + g11 * r2) / detG;

                    double q1 = Vec3.Dot(d2, alongVec);
                    double q2 = Vec3.Dot(d2, crossVec);
                    double a2 = (g22 * q1 - g12 * q2) / detG;
                    double b2 = (-g12 * q1 + g11 * q2) / detG;

                    return L * a1 * a2 + M * (a1 * b2 + b1 * a2) + N * b1 * b2;
                }

                double kappaEE = EvalKappa(eHat, eHat);
                double kappaEC = EvalKappa(eHat, cHat);
                double kappaCC = EvalKappa(cHat, cHat);

                Vec3 isoCross = crossVec.ProjectOntoPlane(normal).UnitizeOrDefault(cHat);

                samples[k] = new EdgeSample(
                    NormalizedU: t,
                    Position: p,
                    EdgeTangent: eHat,
                    CrossTangent: cHat,
                    SurfaceNormal: normal,
                    KappaEE: kappaEE,
                    KappaEC: kappaEC,
                    KappaCC: kappaCC,
                    HasSurface: hasSurf,
                    CrossCurvatureRate: 0.0,
                    IsoCrossDirection: isoCross);
            }

            return new EdgeBoundaryInput { Samples = samples };
        }

        return new SquareBoundaryInput
        {
            Edge1 = SampleEdge(0, hasSurface1),
            Edge2 = SampleEdge(1, hasSurface2),
            Edge3 = SampleEdge(2, hasSurface3),
            Edge4 = SampleEdge(3, hasSurface4)
        };
    }

    private static Vec3 SmoothDomeSurface(double u, double v)
    {
        // Smooth doubly-curved saddle/dome surface on [0, 10] x [0, 10]
        double x = 10.0 * u;
        double y = 10.0 * v;
        double uu = u - 0.5;
        double vv = v - 0.5;
        double z = 2.0 * (1.0 - uu * uu - 0.7 * vv * vv) + 0.6 * uu * vv + 0.25 * uu * uu * uu;
        return new Vec3(x, y, z);
    }

    [Fact]
    public void FourSideG0_CoonsPatch_MatchesAllFourBoundariesExactly()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0 };
        var parameters = new SquareParameters
        {
            Edge1 = g0,
            Edge2 = g0,
            Edge3 = g0,
            Edge4 = g0,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        };

        var result = SquareSolver.Solve(input, parameters);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);
        Assert.Equal(3, result.EffectiveUDegree);
        Assert.Equal(3, result.EffectiveVDegree);

        for (int e = 0; e < 4; e++)
        {
            Assert.True(result.GetEdgeMetrics(e).MaxPositionError < 1e-4,
                $"Edge {e + 1} G0 error too high: {result.GetEdgeMetrics(e).MaxPositionError}");
        }
    }

    [Fact]
    public void FourSideG1_CompatibleCurvedSurface_AchievesClassAG1OnAllFourEdges()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var g1 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G1 };
        var parameters = new SquareParameters
        {
            Edge1 = g1,
            Edge2 = g1,
            Edge3 = g1,
            Edge4 = g1,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var result = SquareSolver.Solve(input, parameters);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        for (int e = 0; e < 4; e++)
        {
            var m = result.GetEdgeMetrics(e);
            Assert.True(m.MaxPositionError < 1e-4, $"Edge {e + 1} G0={m.MaxPositionError}");
            Assert.True(m.MaxTangentAngleDeg < 0.05, $"Edge {e + 1} G1={m.MaxTangentAngleDeg} deg");
        }
    }

    [Fact]
    public void FourSideG2_CompatibleCurvedSurface_AchievesClassAG2OnAllFourEdges()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var parameters = new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var result = SquareSolver.Solve(input, parameters);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        for (int e = 0; e < 4; e++)
        {
            var m = result.GetEdgeMetrics(e);
            Assert.True(m.MaxPositionError < 1e-4, $"Edge {e + 1} G0={m.MaxPositionError}");
            Assert.True(m.MaxTangentAngleDeg < 0.02, $"Edge {e + 1} G1={m.MaxTangentAngleDeg} deg");
            Assert.True(m.MaxCurvatureAliasError < 0.01, $"Edge {e + 1} G2 alias={m.MaxCurvatureAliasError}");
        }
    }

    [Fact]
    public void OneSideFree_ThreeSidesG2_SatisfiesAllThreeActiveBoundaries()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var free = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.Free };
        var parameters = new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = free,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var result = SquareSolver.Solve(input, parameters);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        foreach (int e in new[] { 0, 1, 3 })
        {
            var m = result.GetEdgeMetrics(e);
            Assert.True(m.MaxPositionError < 1e-4, $"Edge {e + 1} G0={m.MaxPositionError}");
            Assert.True(m.MaxTangentAngleDeg < 0.05, $"Edge {e + 1} G1={m.MaxTangentAngleDeg} deg");
            Assert.True(m.MaxCurvatureAliasError < 0.02, $"Edge {e + 1} G2 alias={m.MaxCurvatureAliasError}");
        }

        // Free edge metrics should be zeroed (no target enforced).
        Assert.Equal(0.0, result.Edge3Metrics.MaxPositionError);
    }

    [Fact]
    public void OppositeSidesFree_TwoSidesG2_SatisfiesBothActiveBoundaries()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var free = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.Free };
        var parameters = new SquareParameters
        {
            Edge1 = g2,
            Edge2 = free,
            Edge3 = g2,
            Edge4 = free,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var result = SquareSolver.Solve(input, parameters);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        foreach (int e in new[] { 0, 2 })
        {
            var m = result.GetEdgeMetrics(e);
            Assert.True(m.MaxPositionError < 1e-4, $"Edge {e + 1} G0={m.MaxPositionError}");
            Assert.True(m.MaxTangentAngleDeg < 0.05, $"Edge {e + 1} G1={m.MaxTangentAngleDeg} deg");
            Assert.True(m.MaxCurvatureAliasError < 0.02, $"Edge {e + 1} G2 alias={m.MaxCurvatureAliasError}");
        }
    }

    [Fact]
    public void Collinear_AlignsInteriorCvRowsAlongParentIsoFlowWithoutDegradingG2()
    {
        // Build a skewed planar parallelogram surface so isoparm cross direction is 25 deg off perpendicular.
        static Vec3 SkewedPlane(double u, double v)
        {
            double x = 10.0 * u + 4.0 * v;
            double y = 10.0 * v;
            double z = 0.0;
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(SkewedPlane, sampleCount: 25);

        var baseParams = new SquareParameters
        {
            Edge1 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Collinear = false },
            Edge2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Collinear = false },
            Edge3 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Collinear = false },
            Edge4 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Collinear = false },
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var colParams = baseParams with
        {
            Edge1 = baseParams.Edge1 with { Collinear = true },
            Edge3 = baseParams.Edge3 with { Collinear = true }
        };

        var resCol = SquareSolver.Solve(input, colParams);
        Assert.True(resCol.Success, resCol.ErrorMessage);
        Assert.NotNull(resCol.Surface);

        // Expected isoparm direction along +v is (4, 10, 0) unitized.
        var expectedIso = new Vec3(4.0, 10.0, 0.0).UnitizeOrDefault(Vec3.YAxis);
        var cps = resCol.Surface!.ControlPoints;

        for (int i = 1; i < resCol.Surface.UCount - 1; i++)
        {
            Vec3 arm1 = (cps[i, 1] - cps[i, 0]).UnitizeOrDefault(Vec3.YAxis);
            double angleDeg = Vec3.AngleDegrees(arm1, expectedIso);
            Assert.True(angleDeg < 1.0, $"Interior column {i} row 0->1 deviated from collinear iso by {angleDeg:F2} deg");
        }

        Assert.True(resCol.Edge1Metrics.MaxTangentAngleDeg < 0.01);
        Assert.True(resCol.Edge3Metrics.MaxTangentAngleDeg < 0.01);
    }

    [Fact]
    public void Blend13AndBlend24_ShiftInteriorControlPointsPredictably()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var baseParams = new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var low13 = SquareSolver.Solve(input, baseParams with { Blend13 = 0.25 });
        var high13 = SquareSolver.Solve(input, baseParams with { Blend13 = 0.75 });
        Assert.True(low13.Success && high13.Success);

        // Edge1 is at y=0 (v=0), Edge3 is at y=10 (v=1).
        // Blend13 < 0.5 biases interior CVs toward Edge1 (smaller Y); Blend13 > 0.5 biases toward Edge3 (larger Y).
        double midYLow13 = 0.5 * (low13.Surface!.ControlPoints[2, 2].Y + low13.Surface.ControlPoints[3, 2].Y);
        double midYHigh13 = 0.5 * (high13.Surface!.ControlPoints[2, 2].Y + high13.Surface.ControlPoints[3, 2].Y);
        Assert.True(midYLow13 < midYHigh13 - 0.5,
            $"Expected Blend13=0.25 Y ({midYLow13:F3}) < Blend13=0.75 Y ({midYHigh13:F3})");

        var low24 = SquareSolver.Solve(input, baseParams with { Blend24 = 0.25 });
        var high24 = SquareSolver.Solve(input, baseParams with { Blend24 = 0.75 });
        Assert.True(low24.Success && high24.Success);

        // Edge2 is at x=10 (u=1), Edge4 is at x=0 (u=0).
        // Blend24 < 0.5 biases interior CVs toward Edge2 (larger X); Blend24 > 0.5 biases toward Edge4 (smaller X).
        double midXLow24 = 0.5 * (low24.Surface!.ControlPoints[2, 2].X + low24.Surface.ControlPoints[2, 3].X);
        double midXHigh24 = 0.5 * (high24.Surface!.ControlPoints[2, 2].X + high24.Surface.ControlPoints[2, 3].X);
        Assert.True(midXLow24 > midXHigh24 + 0.3,
            $"Expected Blend24=0.25 X ({midXLow24:F3}) > Blend24=0.75 X ({midXHigh24:F3}) + 0.3");

        // All four biased solves must still satisfy Class-A G2!
        foreach (var (name, res) in new[] { ("low13", low13), ("high13", high13), ("low24", low24), ("high24", high24) })
        {
            for (int e = 0; e < 4; e++)
            {
                var m = res.GetEdgeMetrics(e);
                Assert.True(m.MaxTangentAngleDeg < 0.10, $"{name} Edge {e + 1} G1={m.MaxTangentAngleDeg:F4} deg");
                Assert.True(m.MaxCurvatureAliasError < 0.05, $"{name} Edge {e + 1} G2 alias={m.MaxCurvatureAliasError:F4} (abs={m.MaxCurvatureAbsoluteError:F5})");
            }
        }
    }

    [Fact]
    public void ExplicitControl_RaisesDegreeWithWarningWhenBelowContinuityMinimum()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 25);
        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var parameters = new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 3, // Too low for single-span G2+G2 (needs 5)
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        };

        var result = SquareSolver.Solve(input, parameters);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Equal(5, result.EffectiveUDegree);
        Assert.Equal(5, result.EffectiveVDegree);
        Assert.True(result.Warnings.Count >= 2);
    }

    [Fact]
    public void AutoMode_RefinesSpansOnHighFrequencyBoundaryToMeetTolerance()
    {
        // High-frequency wavy surface along U that cannot be matched to 0.001 with a single span.
        static Vec3 WavySurface(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 0.5 * System.Math.Sin(2.5 * System.Math.PI * u) * (1.0 - 0.3 * v);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(WavySurface, sampleCount: 49);
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0, Rebuild = false };
        var parameters = new SquareParameters
        {
            Edge1 = g0,
            Edge2 = g0,
            Edge3 = g0,
            Edge4 = g0,
            ExplicitControl = false
        };

        var result = SquareSolver.Solve(input, parameters, positionTolerance: 0.001);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.EffectiveUSpans >= 2, $"Expected Auto mode to refine U spans, got {result.EffectiveUSpans}");
        Assert.True(result.Edge1Metrics.MaxPositionError <= 0.002,
            $"Expected tight G0 after Auto refinement, got {result.Edge1Metrics.MaxPositionError}");
    }

    [Fact]
    public void SlightlyIncompatibleCorners_RemainsStableAndFinite()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);

        // Perturb Edge1 corner and normals slightly so adjacent boundaries are mildly incompatible.
        var perturbed1 = (EdgeSample[])input.Edge1.Samples.Clone();
        for (int i = 0; i < perturbed1.Length; i++)
        {
            var s = perturbed1[i];
            Vec3 n = (s.SurfaceNormal + new Vec3(0.03, -0.02, 0.0)).UnitizeOrDefault(s.SurfaceNormal);
            Vec3 pos = i == 0 ? s.Position + new Vec3(0.0, 0.0, 0.02) : s.Position;
            perturbed1[i] = s with { Position = pos, SurfaceNormal = n };
        }

        var badInput = new SquareBoundaryInput
        {
            Edge1 = new EdgeBoundaryInput { Samples = perturbed1 },
            Edge2 = input.Edge2,
            Edge3 = input.Edge3,
            Edge4 = input.Edge4
        };

        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var parameters = new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1,
            FairingWeight = 0.01
        };

        var result = SquareSolver.Solve(badInput, parameters);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        // Verify all control points are finite and stay bounded near the [0..10] patch box.
        var cps = result.Surface!.ControlPoints;
        for (int i = 0; i < result.Surface.UCount; i++)
        {
            for (int j = 0; j < result.Surface.VCount; j++)
            {
                var p = cps[i, j];
                Assert.True(double.IsFinite(p.X) && double.IsFinite(p.Y) && double.IsFinite(p.Z));
                Assert.InRange(p.X, -5.0, 15.0);
                Assert.InRange(p.Y, -5.0, 15.0);
                Assert.InRange(p.Z, -5.0, 10.0);
            }
        }
    }

    [Fact]
    public void FreeCurveWithoutSupportSurface_DowngradesG2ToG0Cleanly()
    {
        var input = SampleAnalyticSurfaceBoundaries(
            SmoothDomeSurface,
            sampleCount: 25,
            hasSurface1: true,
            hasSurface2: false,
            hasSurface3: true,
            hasSurface4: false);

        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var parameters = new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 3, // Should NOT be forced to 5 since Edge2/Edge4 have no support surface (G0+G0 -> min 1)
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        Assert.Equal(1, parameters.MinimumUDegree(edge4HasSurf: false, edge2HasSurf: false));
        Assert.Equal(5, parameters.MinimumVDegree(edge1HasSurf: true, edge3HasSurf: true));

        var result = SquareSolver.Solve(input, parameters);
        Assert.True(result.Success, result.ErrorMessage);
        Assert.Equal(3, result.EffectiveUDegree);
        Assert.True(result.Edge1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.Edge3Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.Edge2Metrics.MaxPositionError < 1e-4);
        Assert.True(result.Edge4Metrics.MaxPositionError < 1e-4);
    }

    [Fact]
    public void FewerThanTwoActiveBoundaries_ReturnsFailureGracefully()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 17);
        var free = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.Free };
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0 };

        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g0,
            Edge2 = free,
            Edge3 = free,
            Edge4 = free
        });

        Assert.False(result.Success);
        Assert.False(string.IsNullOrWhiteSpace(result.ErrorMessage));
    }

    [Fact]
    public void AutoMode_ProbesExactBoundaryStructureWhenRebuildIsFalse()
    {
        var baseInput = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);

        // Attach an exact degree-4, 2-span uniform curve structure to Edge1 and Edge3.
        static ExactBoundaryCurve FitExact(EdgeBoundaryInput edge, int deg, int spans)
        {
            var t = new double[edge.Samples.Length];
            var p = new Vec3[edge.Samples.Length];
            for (int i = 0; i < edge.Samples.Length; i++)
            {
                t[i] = edge.Samples[i].NormalizedU;
                p[i] = edge.Samples[i].Position;
            }
            var ctrl = BSplineBasis.FitCurvePinnedEnds(t, p, deg, spans);
            return new ExactBoundaryCurve { Degree = deg, Spans = spans, IsUniform = true, ControlPoints = ctrl };
        }

        var exactInput = new SquareBoundaryInput
        {
            Edge1 = new EdgeBoundaryInput { Samples = baseInput.Edge1.Samples, ExactCurve = FitExact(baseInput.Edge1, 4, 2) },
            Edge2 = new EdgeBoundaryInput { Samples = baseInput.Edge2.Samples, ExactCurve = FitExact(baseInput.Edge2, 3, 1) },
            Edge3 = new EdgeBoundaryInput { Samples = baseInput.Edge3.Samples, ExactCurve = FitExact(baseInput.Edge3, 4, 2) },
            Edge4 = new EdgeBoundaryInput { Samples = baseInput.Edge4.Samples, ExactCurve = FitExact(baseInput.Edge4, 3, 1) }
        };

        var g0Keep = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0, Rebuild = false };
        var resKeep = SquareSolver.Solve(exactInput, new SquareParameters
        {
            Edge1 = g0Keep,
            Edge2 = g0Keep,
            Edge3 = g0Keep,
            Edge4 = g0Keep,
            ExplicitControl = false
        });

        Assert.True(resKeep.Success, resKeep.ErrorMessage);
        Assert.Equal(4, resKeep.EffectiveUDegree);
        Assert.Equal(2, resKeep.EffectiveUSpans);
        Assert.Equal(3, resKeep.EffectiveVDegree);
        Assert.Equal(1, resKeep.EffectiveVSpans);

        // With Rebuild = true on all edges, Auto mode ignores input multi-span structure and starts single-span.
        var g0Rebuild = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0, Rebuild = true };
        var resRebuild = SquareSolver.Solve(exactInput, new SquareParameters
        {
            Edge1 = g0Rebuild,
            Edge2 = g0Rebuild,
            Edge3 = g0Rebuild,
            Edge4 = g0Rebuild,
            ExplicitControl = false
        });

        Assert.True(resRebuild.Success, resRebuild.ErrorMessage);
        Assert.Equal(1, resRebuild.EffectiveUSpans);
        Assert.Equal(1, resRebuild.EffectiveVSpans);
    }

    [Fact]
    public void FreeEdgeWithEmptySamples_SucceedsWithoutIndexingError()
    {
        var baseInput = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var input = new SquareBoundaryInput
        {
            Edge1 = baseInput.Edge1,
            Edge2 = baseInput.Edge2,
            Edge3 = new EdgeBoundaryInput { Samples = Array.Empty<EdgeSample>() },
            Edge4 = baseInput.Edge4
        };

        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var free = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.Free };
        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = free,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);
        foreach (int e in new[] { 0, 1, 3 })
        {
            var m = result.GetEdgeMetrics(e);
            Assert.True(m.MaxPositionError < 1e-4, $"Edge {e + 1} G0={m.MaxPositionError}");
            Assert.True(m.MaxTangentAngleDeg < 0.05, $"Edge {e + 1} G1={m.MaxTangentAngleDeg} deg");
        }
        Assert.Equal(0.0, result.Edge3Metrics.MaxPositionError);
    }

    [Fact]
    public void FourSideG0_PreservesFullCoonsBulgeWithoutInteriorCollapse()
    {
        // High-arch dome: z(u, v) = 4 * sin(pi*u) + 4 * sin(pi*v) -> corners at z=0, edge midpoints at z=4, Coons center at z=8.
        static Vec3 ArchedDome(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 4.0 * System.Math.Sin(System.Math.PI * u) + 4.0 * System.Math.Sin(System.Math.PI * v);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(ArchedDome, sampleCount: 33);
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0 };
        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g0,
            Edge2 = g0,
            Edge3 = g0,
            Edge4 = g0,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1,
            FairingWeight = 0.0
        });

        Assert.True(result.Success, result.ErrorMessage);
        BSplineBasis.EvaluateSurface(result.Surface!, 0.5, 0.5, out var center, out _, out _, out _, out _, out _);

        // Exact Coons center height is 8.0 (collapsed harmonic plane would drop to ~4.0).
        Assert.True(center.Z > 7.5, $"Expected G0 Coons dome center Z > 7.5 (no interior collapse), got {center.Z:F3}");
    }

    [Fact]
    public void MixedTwoSurfacesAndTwoFreeCurves_SteepCurvedG2_NoExplosionOr180Flip()
    {
        // Steep curved automotive-scale (100mm) patch: 2 opposite G2 support surfaces + 2 free curves.
        static Vec3 SteepHood(double u, double v)
        {
            double x = 100.0 * u;
            double y = 100.0 * v;
            double uu = u - 0.5;
            double vv = v - 0.5;
            double z = 25.0 * (1.0 - 1.4 * uu * uu - 1.2 * vv * vv) + 8.0 * uu * vv;
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(
            SteepHood,
            sampleCount: 33,
            hasSurface1: true,
            hasSurface2: false,
            hasSurface3: true,
            hasSurface4: false);

        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Rebuild = true };
        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = false
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        // Must never fold 180 deg or explode CVs.
        Assert.True(result.Edge1Metrics.MaxTangentAngleDeg < 0.2, $"Edge1 G1={result.Edge1Metrics.MaxTangentAngleDeg:F3} deg");
        Assert.True(result.Edge3Metrics.MaxTangentAngleDeg < 0.2, $"Edge3 G1={result.Edge3Metrics.MaxTangentAngleDeg:F3} deg");
        Assert.True(result.Edge1Metrics.MaxCurvatureAliasError < 0.05, $"Edge1 G2={result.Edge1Metrics.MaxCurvatureAliasError:F4}");
        Assert.True(result.Edge3Metrics.MaxCurvatureAliasError < 0.05, $"Edge3 G2={result.Edge3Metrics.MaxCurvatureAliasError:F4}");

        var cps = result.Surface!.ControlPoints;
        for (int i = 0; i < result.Surface.UCount; i++)
        {
            for (int j = 0; j < result.Surface.VCount; j++)
            {
                var p = cps[i, j];
                Assert.True(double.IsFinite(p.X) && double.IsFinite(p.Y) && double.IsFinite(p.Z));
                Assert.InRange(p.X, -30.0, 130.0);
                Assert.InRange(p.Y, -30.0, 130.0);
                Assert.InRange(p.Z, -40.0, 80.0);
            }
        }
    }

    [Fact]
    public void Collinear_StrictlyInwardCvHulls_NeverSlidesBackwards()
    {
        static Vec3 SkewedDome(double u, double v)
        {
            double x = 10.0 * u + 3.5 * v;
            double y = 10.0 * v;
            double uu = u - 0.5;
            double vv = v - 0.5;
            double z = 2.0 * (1.0 - uu * uu - 0.8 * vv * vv);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(SkewedDome, sampleCount: 33);
        var g2Col = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Collinear = true };
        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Collinear = false };

        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g2Col,
            Edge2 = g2,
            Edge3 = g2Col,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        var cps = result.Surface!.ControlPoints;
        int nV = result.Surface.VCount;

        // Every column's 1st and 2nd hull steps from Edge1 (+v) and Edge3 (-v) must advance strictly inward (positive Y / negative Y).
        for (int i = 1; i < result.Surface.UCount - 1; i++)
        {
            Assert.True(cps[i, 1].Y - cps[i, 0].Y > 0.5, $"Col {i} Edge1 row0->1 slid backwards: dY={cps[i, 1].Y - cps[i, 0].Y:F3}");
            Assert.True(cps[i, 2].Y - cps[i, 1].Y > 0.3, $"Col {i} Edge1 row1->2 slid backwards: dY={cps[i, 2].Y - cps[i, 1].Y:F3}");
            Assert.True(cps[i, nV - 1].Y - cps[i, nV - 2].Y > 0.5, $"Col {i} Edge3 row0->1 slid backwards");
            Assert.True(cps[i, nV - 2].Y - cps[i, nV - 3].Y > 0.3, $"Col {i} Edge3 row1->2 slid backwards");
        }

        Assert.True(result.Edge1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.Edge3Metrics.MaxTangentAngleDeg < 0.05);
    }

    [Fact]
    public void FreeEdgeWithSamples_HugsOriginalCurveInsteadOfFlattening()
    {
        // Edge3 (v=1) arches upward by +3.0 at u=0.5 while corners sit at z=0.
        static Vec3 ArchedNorthSurface(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 3.0 * v * System.Math.Sin(System.Math.PI * u);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(ArchedNorthSurface, sampleCount: 33);
        var g1 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G1 };
        var free = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.Free };

        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g1,
            Edge2 = g1,
            Edge3 = free,
            Edge4 = g1,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        });

        Assert.True(result.Success, result.ErrorMessage);
        BSplineBasis.EvaluateSurface(result.Surface!, 0.5, 1.0, out var freeMid, out _, out _, out _, out _, out _);

        // Free edge midpoint should hug the arched input curve (z=3.0) rather than collapsing to z=0.
        Assert.True(freeMid.Z > 2.2, $"Expected Free edge midpoint Z > 2.2 hugging input curve, got {freeMid.Z:F3}");
        Assert.True(result.Edge1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.Edge2Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.Edge4Metrics.MaxTangentAngleDeg < 0.05);
    }

    [Fact]
    public void DefaultExplicitControlIsFalse_AndFullBlendFairingRangesAreStable()
    {
        var defaults = new SquareParameters();
        Assert.False(defaults.ExplicitControl);

        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var g1 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G1 };
        var baseParams = new SquareParameters
        {
            Edge1 = g1,
            Edge2 = g1,
            Edge3 = g1,
            Edge4 = g1,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        // Extreme Blend [0.0, 1.0] must never divide by zero or produce non-finite CVs.
        foreach (double b in new[] { 0.0, 1.0 })
        {
            var r13 = SquareSolver.Solve(input, baseParams with { Blend13 = b });
            var r24 = SquareSolver.Solve(input, baseParams with { Blend24 = b });
            Assert.True(r13.Success, r13.ErrorMessage);
            Assert.True(r24.Success, r24.ErrorMessage);
        }

        // Fairing [0.0 .. 1.0] progressively reduces interior 2nd-difference curvature energy on a G0 patch.
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0 };
        var g0Params = baseParams with { Edge1 = g0, Edge2 = g0, Edge3 = g0, Edge4 = g0 };
        var f0 = SquareSolver.Solve(input, g0Params with { FairingWeight = 0.0 });
        var f1 = SquareSolver.Solve(input, g0Params with { FairingWeight = 1.0 });
        Assert.True(f0.Success && f1.Success);

        static double InteriorD2Energy(BSplineSurfaceData s)
        {
            double sum = 0.0;
            for (int i = 1; i < s.UCount - 1; i++)
                for (int j = 1; j < s.VCount - 1; j++)
                {
                    Vec3 du2 = s.ControlPoints[i - 1, j] - s.ControlPoints[i, j] * 2.0 + s.ControlPoints[i + 1, j];
                    Vec3 dv2 = s.ControlPoints[i, j - 1] - s.ControlPoints[i, j] * 2.0 + s.ControlPoints[i, j + 1];
                    sum += du2.LengthSquared + dv2.LengthSquared;
                }
            return sum;
        }

        Assert.True(InteriorD2Energy(f1.Surface!) < InteriorD2Energy(f0.Surface!),
            "Expected FairingWeight=1.0 to reduce interior bending energy compared to FairingWeight=0.0.");
    }

    [Fact]
    public void SmallMmScaleCurvature_Above1e5_EnforcesG2Accuracy()
    {
        // Automotive mm-scale shallow dome: 1000mm x 1000mm with radius ~1250mm (kappa ~ 0.0008, < 1e-3 but > 1e-5).
        static Vec3 LargeRadiusFillet(double u, double v)
        {
            double x = 1000.0 * u;
            double y = 1000.0 * v;
            double uu = u - 0.5;
            double vv = v - 0.5;
            double z = -400.0 * (uu * uu + vv * vv); // d2z/dx2 = -800 / 1e6 = -0.0008
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(LargeRadiusFillet, sampleCount: 33);
        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = false
        }, positionTolerance: 0.01);

        Assert.True(result.Success, result.ErrorMessage);
        for (int e = 0; e < 4; e++)
        {
            var m = result.GetEdgeMetrics(e);
            Assert.True(m.MaxTangentAngleDeg < 0.05, $"Edge {e + 1} G1={m.MaxTangentAngleDeg:F4} deg");
            Assert.True(m.MaxCurvatureAliasError < 0.02, $"Edge {e + 1} G2 alias={m.MaxCurvatureAliasError:F4}");
        }
    }

    [Fact]
    public void ExplicitFiveDegTwoSpans_IncompatibleCorners_NoCvJumpingOr180Flip()
    {
        // Curved 100mm patch with deliberately mismatched corner normals/tangents on Edge1 & Edge2,
        // solved with Explicit 5-deg 2-span (7x7 CVs) — must not jump CVs or flip G1 to 180 deg.
        static Vec3 CurvedPanel(double u, double v)
        {
            double x = 100.0 * u;
            double y = 100.0 * v;
            double z = 12.0 * System.Math.Sin(System.Math.PI * u) + 8.0 * System.Math.Sin(System.Math.PI * v);
            return new Vec3(x, y, z);
        }

        var baseInput = SampleAnalyticSurfaceBoundaries(CurvedPanel, sampleCount: 33);

        // Tilt Edge1 normals by ~12 degrees so locked adjacent corners are G1/G2 incompatible.
        var tilted1 = (EdgeSample[])baseInput.Edge1.Samples.Clone();
        for (int i = 0; i < tilted1.Length; i++)
        {
            var s = tilted1[i];
            Vec3 n = (s.SurfaceNormal + new Vec3(0.0, 0.22, 0.0)).UnitizeOrDefault(s.SurfaceNormal);
            Vec3 c = Vec3.Cross(n, s.EdgeTangent).UnitizeOrDefault(s.CrossTangent);
            if (Vec3.Dot(c, s.CrossTangent) < 0.0) c = -c;
            tilted1[i] = s with { SurfaceNormal = n, CrossTangent = c };
        }

        var input = new SquareBoundaryInput
        {
            Edge1 = new EdgeBoundaryInput { Samples = tilted1 },
            Edge2 = baseInput.Edge2,
            Edge3 = baseInput.Edge3,
            Edge4 = baseInput.Edge4
        };

        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 2,
            VDegree = 5,
            VSpans = 2
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        // Verify zero 180-deg flip on any edge and all 7x7 CVs stay tightly bounded (no spikes/jumping).
        for (int e = 0; e < 4; e++)
        {
            Assert.True(result.GetEdgeMetrics(e).MaxTangentAngleDeg < 45.0,
                $"Edge {e + 1} flipped or blew up: G1={result.GetEdgeMetrics(e).MaxTangentAngleDeg:F2} deg");
        }

        var cps = result.Surface!.ControlPoints;
        for (int i = 0; i < result.Surface.UCount; i++)
        {
            for (int j = 0; j < result.Surface.VCount; j++)
            {
                var p = cps[i, j];
                Assert.True(double.IsFinite(p.X) && double.IsFinite(p.Y) && double.IsFinite(p.Z));
                Assert.InRange(p.X, -20.0, 120.0);
                Assert.InRange(p.Y, -20.0, 120.0);
                Assert.InRange(p.Z, -30.0, 60.0);
            }
        }
    }

    [Fact]
    public void MixedTwoG2SurfacesAndTwoIncompatibleG0FreeCurves_FiveDegOneSpan_SmoothNoCornerSpikes()
    {
        // 2 curved G2 surfaces (Edge1, Edge3) + 2 G0 free curves (Edge2, Edge4) whose endpoint tangents
        // do NOT lie in the Edge1/Edge3 tangent planes (common real-world 2-surf + 2-curve Square).
        var baseInput = SampleAnalyticSurfaceBoundaries(
            SmoothDomeSurface,
            sampleCount: 33,
            hasSurface1: true,
            hasSurface2: false,
            hasSurface3: true,
            hasSurface4: false);

        // Bow Edge2 and Edge4 upward in Z so their corner tangents are G1/G2 incompatible with Edge1/Edge3.
        static EdgeBoundaryInput BowFreeCurve(EdgeBoundaryInput edge, double amp)
        {
            var bowed = (EdgeSample[])edge.Samples.Clone();
            for (int i = 0; i < bowed.Length; i++)
            {
                double t = bowed[i].NormalizedU;
                double dz = amp * System.Math.Sin(System.Math.PI * t);
                bowed[i] = bowed[i] with { Position = bowed[i].Position + new Vec3(0.0, 0.0, dz) };
            }
            return new EdgeBoundaryInput { Samples = bowed };
        }

        var input = new SquareBoundaryInput
        {
            Edge1 = baseInput.Edge1,
            Edge2 = BowFreeCurve(baseInput.Edge2, 1.8),
            Edge3 = baseInput.Edge3,
            Edge4 = BowFreeCurve(baseInput.Edge4, 1.8)
        };

        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2 };
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0 };
        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g0,
            Edge3 = g2,
            Edge4 = g0,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        // No 180-deg flip and interior CVs remain smooth & bounded without corner spikes.
        Assert.True(result.Edge1Metrics.MaxTangentAngleDeg < 45.0, $"Edge1 G1={result.Edge1Metrics.MaxTangentAngleDeg:F2}");
        Assert.True(result.Edge3Metrics.MaxTangentAngleDeg < 45.0, $"Edge3 G1={result.Edge3Metrics.MaxTangentAngleDeg:F2}");

        var cps = result.Surface!.ControlPoints;
        for (int i = 0; i < result.Surface.UCount; i++)
        {
            for (int j = 0; j < result.Surface.VCount; j++)
            {
                var p = cps[i, j];
                Assert.True(double.IsFinite(p.X) && double.IsFinite(p.Y) && double.IsFinite(p.Z));
                Assert.InRange(p.X, -2.0, 12.0);
                Assert.InRange(p.Y, -2.0, 12.0);
                Assert.InRange(p.Z, -5.0, 10.0);
            }
        }
    }

    [Fact]
    public void Collinear_HeavilySkewedTrimmedSurfaceIso_FansCleanlyInsideAdjacentBoundaries()
    {
        // Rectangular 10x10 patch whose Edge2 (East) has a 60-deg skewed parent UV IsoCrossDirection.
        // Alias-style Collinear must ignore the >45 deg skewed parent iso and fan cleanly along AdjacentStart/End tangents.
        var baseInput = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);

        var skewedEdge2Samples = (EdgeSample[])baseInput.Edge2.Samples.Clone();
        // Skew IsoCrossDirection 60 deg away from inward (-X) toward +Y.
        var skewedIso = new Vec3(-0.5, 0.8660254, 0.0).UnitizeOrDefault(new Vec3(-1, 0, 0));
        for (int i = 0; i < skewedEdge2Samples.Length; i++)
            skewedEdge2Samples[i] = skewedEdge2Samples[i] with { IsoCrossDirection = skewedIso };

        var input = new SquareBoundaryInput
        {
            Edge1 = baseInput.Edge1,
            Edge2 = new EdgeBoundaryInput
            {
                Samples = skewedEdge2Samples,
                AdjacentStartTangent = new Vec3(-1.0, 0.0, 0.0), // South edge inward from SE
                AdjacentEndTangent = new Vec3(-1.0, 0.0, 0.0)    // North edge inward from NE
            },
            Edge3 = baseInput.Edge3,
            Edge4 = baseInput.Edge4
        };

        var g2 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Collinear = false };
        var g2Col = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G2, Collinear = true };
        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g2,
            Edge2 = g2Col,
            Edge3 = g2,
            Edge4 = g2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);

        // Every interior CV on Edge2's first row (u = nU - 2) must stay strictly inside [0, 10] in Y
        // and advance strictly inward (-X) without being dragged outside the patch by the 60-deg skewed iso.
        var cps = result.Surface!.ControlPoints;
        int nU = result.Surface.UCount;
        for (int j = 1; j < result.Surface.VCount - 1; j++)
        {
            Assert.True(cps[nU - 2, j].X < cps[nU - 1, j].X - 0.5, $"Row {j} did not step inward from Edge2");
            Assert.InRange(cps[nU - 2, j].Y, 0.0, 10.0);
        }

        Assert.True(result.Edge2Metrics.MaxTangentAngleDeg < 0.05);
    }

    [Fact]
    public void AutoMode_RebuildTrue_ProducesCleanLowSpanSurfaceComparedToRebuildFalse()
    {
        // High-frequency wavy boundary along U that forces Auto mode without Rebuild into >= 4 spans,
        // while Rebuild = true keeps U clean at <= 2 spans.
        static Vec3 WavyTrimmed(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 0.6 * System.Math.Sin(5.0 * System.Math.PI * u) * (1.0 - 0.2 * v);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(WavyTrimmed, sampleCount: 65);
        var g0NoRebuild = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0, Rebuild = false };
        var g0Rebuild = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0, Rebuild = true };

        var resNoRebuild = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g0NoRebuild,
            Edge2 = g0NoRebuild,
            Edge3 = g0NoRebuild,
            Edge4 = g0NoRebuild,
            ExplicitControl = false
        }, positionTolerance: 0.001);

        var resRebuild = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g0Rebuild,
            Edge2 = g0NoRebuild,
            Edge3 = g0Rebuild,
            Edge4 = g0NoRebuild,
            ExplicitControl = false,
            MaxNewSpans = 1
        }, positionTolerance: 0.001);

        Assert.True(resNoRebuild.Success, resNoRebuild.ErrorMessage);
        Assert.True(resRebuild.Success, resRebuild.ErrorMessage);
        Assert.True(resNoRebuild.EffectiveUSpans >= 4, $"Expected Rebuild=false to refine U spans >= 4, got {resNoRebuild.EffectiveUSpans}");
        Assert.True(resRebuild.EffectiveUSpans <= 2, $"Expected Rebuild=true with MaxNewSpans=1 to cap U spans <= 2, got {resRebuild.EffectiveUSpans}");
    }

    [Fact]
    public void EvaluateEndDerivativeCoefficients_MatchesFiniteDifferencesOnAsymmetricNonUniformKnots()
    {
        // Asymmetric clamped non-uniform cubic knot vector with 4 spans (7 control points).
        int deg = 3;
        double[] knots = { 0.0, 0.0, 0.0, 0.0, 0.15, 0.42, 0.83, 1.0, 1.0, 1.0, 1.0 };
        var cps = new[]
        {
            new Vec3(0.0, 0.0, 0.0),
            new Vec3(1.2, 0.8, 0.4),
            new Vec3(2.9, 2.1, -0.3),
            new Vec3(4.5, 1.5, 1.1),
            new Vec3(6.4, -0.6, 1.8),
            new Vec3(8.3, 0.9, 0.7),
            new Vec3(10.0, 2.5, -0.2)
        };
        int n = cps.Length;

        BSplineBasis.EvaluateEndDerivativeCoefficients(n, deg, knots, out double c11, out double c21, out double c22);

        Vec3 analyticalInwardD1 = (cps[n - 2] - cps[n - 1]) * c11;
        Vec3 analyticalD2 = (cps[n - 2] - cps[n - 1]) * c21 + (cps[n - 3] - cps[n - 1]) * c22;

        // Compare against exact B-Spline curve evaluation and backward finite differences at u = 1.0.
        var curve = new BSplineCurveData { Degree = deg, Knots = knots, ControlPoints = cps };
        BSplineBasis.EvaluateCurve(curve, 1.0, out var p1, out var exactD1, out var exactD2, out _);

        Assert.True(c11 > 0.0);
        Assert.True(Vec3.Distance(analyticalInwardD1, -exactD1) < 1e-10,
            $"Inward D1 mismatch: {analyticalInwardD1} vs {-exactD1}");
        Assert.True(Vec3.Distance(analyticalD2, exactD2) < 1e-10,
            $"D2 mismatch: {analyticalD2} vs {exactD2}");

        const double h = 1e-5;
        BSplineBasis.EvaluateCurve(curve, 1.0 - h, out var pm1, out _, out _, out _);
        BSplineBasis.EvaluateCurve(curve, 1.0 - 2.0 * h, out var pm2, out _, out _, out _);
        Vec3 fdInwardD1 = (pm1 - p1) / h;
        Vec3 fdD2 = (p1 - pm1 * 2.0 + pm2) / (h * h);

        Assert.True(Vec3.Distance(analyticalInwardD1, fdInwardD1) < 1e-2);
        Assert.True(Vec3.Distance(analyticalD2, fdD2) < 1e-1);
    }

    [Fact]
    public void AutoMode_MaxNewSpansZero_PreventsSpanInsertionAndEmitsWarning()
    {
        static Vec3 WavySurface(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 0.6 * System.Math.Sin(3.0 * System.Math.PI * u) * (1.0 - 0.2 * v);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(WavySurface, sampleCount: 65);
        var g0Rebuild = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0, Rebuild = true };

        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g0Rebuild,
            Edge2 = g0Rebuild,
            Edge3 = g0Rebuild,
            Edge4 = g0Rebuild,
            ExplicitControl = false,
            MaxNewSpans = 0
        }, positionTolerance: 0.001);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Equal(1, result.EffectiveUSpans);
        Assert.Equal(1, result.EffectiveVSpans);
        Assert.Contains(result.Warnings, w => w.Contains("Max. New Spans (0)", StringComparison.Ordinal));
    }

    [Fact]
    public void AutoMode_MaxNewSpansTwo_CapsInsertedSpansPerAxis()
    {
        static Vec3 WavyBothAxes(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 0.6 * System.Math.Sin(3.0 * System.Math.PI * u) + 0.6 * System.Math.Sin(3.0 * System.Math.PI * v);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(WavyBothAxes, sampleCount: 65);
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0, Rebuild = false };

        var result = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g0,
            Edge2 = g0,
            Edge3 = g0,
            Edge4 = g0,
            ExplicitControl = false,
            MaxNewSpans = 2
        }, positionTolerance: 0.0005);

        Assert.True(result.Success, result.ErrorMessage);
        // Starts at 1 span per axis; MaxNewSpans = 2 caps final spans to <= 1 + 2 = 3.
        Assert.InRange(result.EffectiveUSpans, 1, 3);
        Assert.InRange(result.EffectiveVSpans, 1, 3);
    }

    [Fact]
    public void AutoMode_InsertAtMidpointTrueVsFalse_ProducesSymmetricVsLocalizedKnots()
    {
        // Localized bump centered at u = 0.22 (well away from midpoint 0.50).
        static Vec3 LocalizedBump(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double d = (u - 0.22) / 0.07;
            double z = 0.8 * System.Math.Exp(-d * d);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(LocalizedBump, sampleCount: 65);
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0, Rebuild = false };

        var resMid = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g0,
            Edge2 = g0,
            Edge3 = g0,
            Edge4 = g0,
            ExplicitControl = false,
            MaxNewSpans = 1,
            InsertAtMidpoint = true
        }, positionTolerance: 0.001);

        var resLocal = SquareSolver.Solve(input, new SquareParameters
        {
            Edge1 = g0,
            Edge2 = g0,
            Edge3 = g0,
            Edge4 = g0,
            ExplicitControl = false,
            MaxNewSpans = 1,
            InsertAtMidpoint = false
        }, positionTolerance: 0.001);

        Assert.True(resMid.Success && resLocal.Success);
        Assert.Equal(2, resMid.EffectiveUSpans);
        Assert.Equal(2, resLocal.EffectiveUSpans);

        // Single interior knot sits at index UDegree + 1.
        double midKnot = resMid.Surface!.UKnots[resMid.EffectiveUDegree + 1];
        double localKnot = resLocal.Surface!.UKnots[resLocal.EffectiveUDegree + 1];

        Assert.InRange(midKnot, 0.499, 0.501);
        Assert.True(localKnot < 0.35, $"Expected InsertAtMidpoint=false knot localized near u=0.22, got {localKnot:F4}");
    }

    [Fact]
    public void BlendType_LinearVsCubic_ProducesDistinctSmoothInteriorWhileMeetingContinuity()
    {
        // Default BlendType must remain Linear.
        Assert.Equal(SquareBlendType.Linear, new SquareParameters().BlendType);

        // Polynomial arched pillow (z=0 on all 4 edges, center z=1.0) where Cubic Coons-Hermite differs clearly from Linear Coons-Gordon.
        static Vec3 SteepArch(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 16.0 * u * (1.0 - u) * v * (1.0 - v);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(SteepArch, sampleCount: 33);
        var g1 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G1 };
        var baseParams = new SquareParameters
        {
            Edge1 = g1,
            Edge2 = g1,
            Edge3 = g1,
            Edge4 = g1,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var resLin = SquareSolver.Solve(input, baseParams with { BlendType = SquareBlendType.Linear });
        var resCub = SquareSolver.Solve(input, baseParams with { BlendType = SquareBlendType.Cubic });

        Assert.True(resLin.Success, resLin.ErrorMessage);
        Assert.True(resCub.Success, resCub.ErrorMessage);

        // Both must satisfy Class-A G0/G1 on all 4 boundaries.
        for (int e = 0; e < 4; e++)
        {
            Assert.True(resLin.GetEdgeMetrics(e).MaxPositionError < 1e-4);
            Assert.True(resLin.GetEdgeMetrics(e).MaxTangentAngleDeg < 0.10,
                $"Linear Edge {e + 1} G1={resLin.GetEdgeMetrics(e).MaxTangentAngleDeg:F4} deg");
            Assert.True(resCub.GetEdgeMetrics(e).MaxPositionError < 1e-4);
            Assert.True(resCub.GetEdgeMetrics(e).MaxTangentAngleDeg < 0.10,
                $"Cubic Edge {e + 1} G1={resCub.GetEdgeMetrics(e).MaxTangentAngleDeg:F4} deg");
        }

        // Measure interior CV difference: Cubic Coons-Hermite must produce a measurably fuller interior than Linear.
        BSplineBasis.EvaluateSurface(resLin.Surface!, 0.5, 0.5, out var centerLin, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(resCub.Surface!, 0.5, 0.5, out var centerCub, out _, out _, out _, out _, out _);
        double diff = Vec3.Distance(centerLin, centerCub);
        Assert.True(diff > 0.05, $"Expected Cubic vs Linear center to differ measurably (> 0.05), got {diff:F4}");
        Assert.True(centerCub.Z > centerLin.Z, $"Expected Cubic center Z ({centerCub.Z:F3}) > Linear center Z ({centerLin.Z:F3})");
    }

    [Fact]
    public void CubicInfluence13And24_DominateRespectiveBoundaryPairsWhilePreservingContinuity()
    {
        // 1. Asymmetric saddle (Edges 1 & 3 arch UP +1.0, Edges 2 & 4 arch DOWN -1.0):
        //    In Cubic mode, Influence13=1,24=0 follows Edges 1&3 (+Z) while Influence13=0,24=1 follows Edges 2&4 (-Z).
        static Vec3 AsymmetricSaddle(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 4.0 * u * (1.0 - u) - 4.0 * v * (1.0 - v);
            return new Vec3(x, y, z);
        }

        var saddleInput = SampleAnalyticSurfaceBoundaries(AsymmetricSaddle, sampleCount: 33);
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0 };
        var g0Params = new SquareParameters
        {
            Edge1 = g0,
            Edge2 = g0,
            Edge3 = g0,
            Edge4 = g0,
            BlendType = SquareBlendType.Cubic,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var g0Only13 = SquareSolver.Solve(saddleInput, g0Params with { Influence13 = 1.0, Influence24 = 0.0 });
        var g0Only24 = SquareSolver.Solve(saddleInput, g0Params with { Influence13 = 0.0, Influence24 = 1.0 });
        Assert.True(g0Only13.Success && g0Only24.Success);

        BSplineBasis.EvaluateSurface(g0Only13.Surface!, 0.5, 0.5, out var s13, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(g0Only24.Surface!, 0.5, 0.5, out var s24, out _, out _, out _, out _, out _);
        Assert.True(s13.Z > 0.4, $"Expected Cubic G0 Influence13=1,24=0 center Z > 0.4, got {s13.Z:F3}");
        Assert.True(s24.Z < -0.4, $"Expected Cubic G0 Influence13=0,24=1 center Z < -0.4, got {s24.Z:F3}");

        // 2. 4-side G1 arched pillow: varying Influence13/24 preserves Class-A G0/G1 on all 4 sides
        //    while measurably changing interior fullness between full (1,1) and single-pair (1,0)/(0,1).
        static Vec3 ArchedPillow(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 16.0 * u * (1.0 - u) * v * (1.0 - v);
            return new Vec3(x, y, z);
        }

        var pillowInput = SampleAnalyticSurfaceBoundaries(ArchedPillow, sampleCount: 33);
        var g1 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G1 };
        var g1Params = g0Params with { Edge1 = g1, Edge2 = g1, Edge3 = g1, Edge4 = g1 };

        var g1Full = SquareSolver.Solve(pillowInput, g1Params with { Influence13 = 1.0, Influence24 = 1.0 });
        var g1Only13 = SquareSolver.Solve(pillowInput, g1Params with { Influence13 = 1.0, Influence24 = 0.0 });
        var g1Only24 = SquareSolver.Solve(pillowInput, g1Params with { Influence13 = 0.0, Influence24 = 1.0 });

        Assert.True(g1Full.Success && g1Only13.Success && g1Only24.Success);

        foreach (var res in new[] { g1Full, g1Only13, g1Only24 })
        {
            for (int e = 0; e < 4; e++)
            {
                Assert.True(res.GetEdgeMetrics(e).MaxPositionError < 1e-4);
                Assert.True(res.GetEdgeMetrics(e).MaxTangentAngleDeg < 0.10,
                    $"Edge {e + 1} G1={res.GetEdgeMetrics(e).MaxTangentAngleDeg:F4}");
            }
        }

        BSplineBasis.EvaluateSurface(g1Full.Surface!, 0.5, 0.5, out var cFull, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(g1Only13.Surface!, 0.5, 0.5, out var c13, out _, out _, out _, out _, out _);
        Assert.True(cFull.Z > c13.Z + 0.02,
            $"Expected full Cubic (1,1) center Z ({cFull.Z:F3}) > single-pair (1,0) center Z ({c13.Z:F3}) + 0.02");
    }

    [Fact]
    public void LinearBlendType_IgnoresInfluence13AndInfluence24()
    {
        var input = SampleAnalyticSurfaceBoundaries(SmoothDomeSurface, sampleCount: 33);
        var g1 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G1 };
        var baseParams = new SquareParameters
        {
            Edge1 = g1,
            Edge2 = g1,
            Edge3 = g1,
            Edge4 = g1,
            BlendType = SquareBlendType.Linear,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var resFull = SquareSolver.Solve(input, baseParams with { Influence13 = 1.0, Influence24 = 1.0 });
        var resZero = SquareSolver.Solve(input, baseParams with { Influence13 = 0.0, Influence24 = 0.0 });

        Assert.True(resFull.Success && resZero.Success);

        for (int i = 0; i < resFull.Surface!.UCount; i++)
        {
            for (int j = 0; j < resFull.Surface.VCount; j++)
            {
                Assert.True(Vec3.Distance(resFull.Surface.ControlPoints[i, j], resZero.Surface!.ControlPoints[i, j]) < 1e-12);
            }
        }
    }

    [Fact]
    public void CubicInfluence_ProtectsSecondCvRingAndActsOnlyOnRow3AndDeeper()
    {
        static Vec3 AsymmetricSaddle(double u, double v)
        {
            double x = 10.0 * u;
            double y = 10.0 * v;
            double z = 4.0 * u * (1.0 - u) - 4.0 * v * (1.0 - v);
            return new Vec3(x, y, z);
        }

        var input = SampleAnalyticSurfaceBoundaries(AsymmetricSaddle, sampleCount: 33);

        // 1. G0 6x6 patch: 2nd CV ring (i==1, i==4, j==1, j==4) must stay strictly unchanged (< 1e-9),
        //    while Row 3+ CVs (2..3, 2..3) respond strongly to Influence13/Influence24.
        var g0 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G0 };
        var g0Params = new SquareParameters
        {
            Edge1 = g0,
            Edge2 = g0,
            Edge3 = g0,
            Edge4 = g0,
            BlendType = SquareBlendType.Cubic,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var g0Base = SquareSolver.Solve(input, g0Params with { Influence13 = 1.0, Influence24 = 1.0 });
        var g0Only13 = SquareSolver.Solve(input, g0Params with { Influence13 = 1.0, Influence24 = 0.0 });
        Assert.True(g0Base.Success && g0Only13.Success);

        var cpBase = g0Base.Surface!.ControlPoints;
        var cp13 = g0Only13.Surface!.ControlPoints;
        int nU = g0Base.Surface.UCount;
        int nV = g0Base.Surface.VCount;

        double maxRing2Delta = 0.0;
        double maxDeepDelta = 0.0;
        for (int i = 1; i < nU - 1; i++)
        {
            for (int j = 1; j < nV - 1; j++)
            {
                double d = Vec3.Distance(cpBase[i, j], cp13[i, j]);
                bool isRing2 = i == 1 || i == nU - 2 || j == 1 || j == nV - 2;
                if (isRing2) maxRing2Delta = System.Math.Max(maxRing2Delta, d);
                else maxDeepDelta = System.Math.Max(maxDeepDelta, d);
            }
        }

        Assert.True(maxRing2Delta < 1e-6, $"Expected G0 2nd CV ring untouched (< 1e-6), got {maxRing2Delta:E3}");
        Assert.True(maxDeepDelta > 0.5, $"Expected G0 Row 3+ CVs to respond strongly (> 0.5), got {maxDeepDelta:F3}");

        // 2. G1 6x6 patch: 2nd CV ring moves negligibly while Row 3+ CVs respond cleanly and G1 stays Class-A.
        var g1 = new SquareEdgeSettings { Continuity = SquareEdgeContinuity.G1 };
        var g1Params = g0Params with { Edge1 = g1, Edge2 = g1, Edge3 = g1, Edge4 = g1 };
        var g1Base = SquareSolver.Solve(input, g1Params with { Influence13 = 1.0, Influence24 = 1.0 });
        var g1Only13 = SquareSolver.Solve(input, g1Params with { Influence13 = 1.0, Influence24 = 0.0 });
        Assert.True(g1Base.Success && g1Only13.Success);

        double g1Ring2Max = 0.0;
        double g1DeepMax = 0.0;
        for (int i = 1; i < nU - 1; i++)
        {
            for (int j = 1; j < nV - 1; j++)
            {
                double d = Vec3.Distance(g1Base.Surface!.ControlPoints[i, j], g1Only13.Surface!.ControlPoints[i, j]);
                bool isRing2 = i == 1 || i == nU - 2 || j == 1 || j == nV - 2;
                if (isRing2) g1Ring2Max = System.Math.Max(g1Ring2Max, d);
                else g1DeepMax = System.Math.Max(g1DeepMax, d);
            }
        }

        Assert.True(g1Ring2Max < 0.05, $"Expected G1 2nd CV ring delta < 0.05, got {g1Ring2Max:F4}");
        Assert.True(g1DeepMax > 0.25, $"Expected G1 Row 3+ delta > 0.25, got {g1DeepMax:F4}");
        for (int e = 0; e < 4; e++)
            Assert.True(g1Only13.GetEdgeMetrics(e).MaxTangentAngleDeg < 0.10);

        // 3. Degree 3 single-span (4x4 CVs — no Row 3 exists): Influence13/24 must leave all CVs untouched.
        var deg3Params = g0Params with { UDegree = 3, VDegree = 3 };
        var d3Full = SquareSolver.Solve(input, deg3Params with { Influence13 = 1.0, Influence24 = 1.0 });
        var d3Zero = SquareSolver.Solve(input, deg3Params with { Influence13 = 0.0, Influence24 = 0.0 });
        Assert.True(d3Full.Success && d3Zero.Success);
        for (int i = 0; i < d3Full.Surface!.UCount; i++)
            for (int j = 0; j < d3Full.Surface.VCount; j++)
                Assert.True(Vec3.Distance(d3Full.Surface.ControlPoints[i, j], d3Zero.Surface!.ControlPoints[i, j]) < 1e-12);
    }
}
