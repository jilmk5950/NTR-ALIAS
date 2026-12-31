using System;
using System.Collections.Generic;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class SingleSpanBlendSolverTests
{
    private static EdgeBoundaryInput BuildPlanarStraightEdge(
        Vec3 start,
        Vec3 end,
        Vec3 crossOutward,
        Vec3 surfaceNormal,
        double kappaCC = 0.0,
        double kappaEE = 0.0,
        double kappaEC = 0.0,
        int sampleCount = 25,
        Vec3? adjacentStart = null,
        Vec3? adjacentEnd = null)
    {
        var samples = new EdgeSample[sampleCount];
        Vec3 edgeDir = (end - start).UnitizeOrDefault(Vec3.XAxis);
        Vec3 normal = surfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 cross = crossOutward.ProjectOntoPlane(normal).UnitizeOrDefault(Vec3.YAxis);

        for (int i = 0; i < sampleCount; i++)
        {
            double u = (double)i / (sampleCount - 1);
            samples[i] = new EdgeSample(
                NormalizedU: u,
                Position: Vec3.Lerp(start, end, u),
                EdgeTangent: edgeDir,
                CrossTangent: cross,
                SurfaceNormal: normal,
                KappaEE: kappaEE,
                KappaEC: kappaEC,
                KappaCC: kappaCC,
                HasSurface: true);
        }

        return new EdgeBoundaryInput
        {
            Samples = samples,
            AdjacentStartTangent = adjacentStart,
            AdjacentEndTangent = adjacentEnd
        };
    }

    private static EdgeBoundaryInput BuildCurvedCubicEdge(
        double yOffset,
        double zOffset,
        double archHeight,
        Vec3 crossOutward,
        double kappaCC,
        int sampleCount = 33)
    {
        // Edge curve: P(u) = (10*u, yOffset, zOffset + archHeight * 4*u*(1-u))
        // Quadratic in Z, linear in X -> exact representation for any UDegree >= 2.
        var samples = new EdgeSample[sampleCount];
        for (int i = 0; i < sampleCount; i++)
        {
            double u = (double)i / (sampleCount - 1);
            double x = 10.0 * u;
            double z = zOffset + archHeight * 4.0 * u * (1.0 - u);
            double dzdu = archHeight * 4.0 * (1.0 - 2.0 * u);

            Vec3 edgeTan = new Vec3(10.0, 0.0, dzdu).UnitizeOrDefault(Vec3.XAxis);
            Vec3 cross = crossOutward.UnitizeOrDefault(Vec3.YAxis);
            Vec3 normal = Vec3.Cross(edgeTan, cross).UnitizeOrDefault(Vec3.ZAxis);
            if (normal.Z < 0.0) normal = -normal;

            // Exact curvature of parabola z(x) in XZ plane: d2z/dx2 = -8*archHeight / 100
            double dzdx = dzdu / 10.0;
            double d2zdx2 = -8.0 * archHeight / 100.0;
            double kappaEE = d2zdx2 / System.Math.Pow(1.0 + dzdx * dzdx, 1.5);

            samples[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, yOffset, z),
                EdgeTangent: edgeTan,
                CrossTangent: cross,
                SurfaceNormal: normal,
                KappaEE: kappaEE,
                KappaEC: 0.0,
                KappaCC: kappaCC,
                HasSurface: true);
        }

        return new EdgeBoundaryInput { Samples = samples };
    }

    [Fact]
    public void FlatCoplanarG2SingleSpan_ProducesExactZeroDeviationsAndUniformCVs()
    {
        var side1 = BuildPlanarStraightEdge(
            new Vec3(0, 0, 0), new Vec3(10, 0, 0),
            crossOutward: Vec3.YAxis, surfaceNormal: Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(
            new Vec3(0, 10, 0), new Vec3(10, 10, 0),
            crossOutward: -Vec3.YAxis, surfaceNormal: Vec3.ZAxis);

        var parameters = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 5,
            VSpans = 1,
            FormFactor1 = 1.0,
            FormFactor2 = 1.0
        };

        var result = SingleSpanBlendSolver.Solve(side1, side2, parameters);

        Assert.True(result.Surface.IsSingleSpan);
        Assert.Equal(3, result.EffectiveUDegree);
        Assert.Equal(5, result.EffectiveVDegree);
        Assert.Equal(4, result.Surface.UCount);
        Assert.Equal(6, result.Surface.VCount);

        Assert.True(result.Side1Metrics.MaxPositionError < 1e-10);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-8);
        Assert.True(result.Side1Metrics.MaxCurvatureAbsoluteError < 1e-10);

        Assert.True(result.Side2Metrics.MaxPositionError < 1e-10);
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 1e-8);
        Assert.True(result.Side2Metrics.MaxCurvatureAbsoluteError < 1e-10);

        // Uniform Greville spacing along Y: 0, 2, 4, 6, 8, 10
        for (int j = 0; j < 6; j++)
        {
            Assert.Equal(j * 2.0, result.Surface.ControlPoints[0, j].Y, precision: 6);
            Assert.Equal(0.0, result.Surface.ControlPoints[0, j].Z, precision: 8);
        }
    }

    [Fact]
    public void CurvedCylindricalEdges_G2SingleSpan_MatchesExactNormalCurvature()
    {
        // Two parallel cylindrical edges bending downward (kappa = -0.1, radius = 10)
        var side1 = BuildPlanarStraightEdge(
            new Vec3(0, 0, 0), new Vec3(20, 0, 0),
            crossOutward: new Vec3(0, 1, 0.3), surfaceNormal: new Vec3(0, -0.3, 1),
            kappaCC: -0.1);
        var side2 = BuildPlanarStraightEdge(
            new Vec3(0, 12, 0), new Vec3(20, 12, 0),
            crossOutward: new Vec3(0, -1, 0.3), surfaceNormal: new Vec3(0, 0.3, 1),
            kappaCC: -0.05);

        var parameters = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1,
            FormFactor1 = 1.15,
            FormFactor2 = 0.9
        };

        var result = SingleSpanBlendSolver.Solve(side1, side2, parameters);

        Assert.True(result.Surface.IsSingleSpan);
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-10, $"Side1 G0={result.Side1Metrics.MaxPositionError}");
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-7, $"Side1 G1={result.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(result.Side1Metrics.MaxCurvatureAbsoluteError < 1e-7, $"Side1 G2={result.Side1Metrics.MaxCurvatureAbsoluteError}");

        Assert.True(result.Side2Metrics.MaxPositionError < 1e-10, $"Side2 G0={result.Side2Metrics.MaxPositionError}");
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 1e-7, $"Side2 G1={result.Side2Metrics.MaxTangentAngleDeg}");
        Assert.True(result.Side2Metrics.MaxCurvatureAbsoluteError < 1e-7, $"Side2 G2={result.Side2Metrics.MaxCurvatureAbsoluteError}");
    }

    [Fact]
    public void HigherVDegreeWithCrown_PreservesExactG2AndLiftsCenter()
    {
        var side1 = BuildCurvedCubicEdge(yOffset: 0.0, zOffset: 0.0, archHeight: 1.2, crossOutward: Vec3.YAxis, kappaCC: -0.08);
        var side2 = BuildCurvedCubicEdge(yOffset: 10.0, zOffset: 0.5, archHeight: 0.8, crossOutward: -Vec3.YAxis, kappaCC: -0.06);

        var noCrown = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 5,
            USpans = 1,
            VDegree = 7, // 8 rows -> 2 free interior rows
            VSpans = 1,
            CrownMode = CrownMode.Off,
            Crown = 0.0
        });

        var withCrown = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 5,
            USpans = 1,
            VDegree = 7,
            VSpans = 1,
            CrownMode = CrownMode.Proportional,
            Crown = 0.1
        });

        Assert.Equal(7, withCrown.EffectiveVDegree);
        Assert.True(withCrown.Side1Metrics.MaxPositionError < 1e-3);
        Assert.True(withCrown.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(withCrown.Side1Metrics.MaxCurvatureAbsoluteError < 1e-3);

        BSplineBasis.EvaluateSurface(noCrown.Surface, 0.5, 0.5, out var pFlat, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(withCrown.Surface, 0.5, 0.5, out var pCrown, out _, out _, out _, out _, out _);
        Assert.True(pCrown.Z > pFlat.Z + 0.2, $"Expected crown lift: flat={pFlat.Z}, crown={pCrown.Z}");
    }

    [Fact]
    public void EdgeAlign_EdgeMode_AlignsEndControlRowsWithAdjacentSideEdge()
    {
        // Adjacent side edge at u=0 tilts 30 deg in XY plane
        double rad = 30.0 * System.Math.PI / 180.0;
        Vec3 adjStart = new(System.Math.Sin(rad), System.Math.Cos(rad), 0.0);

        var side1 = BuildPlanarStraightEdge(
            new Vec3(0, 0, 0), new Vec3(10, 0, 0),
            crossOutward: Vec3.YAxis, surfaceNormal: Vec3.ZAxis,
            adjacentStart: adjStart);
        var side2 = BuildPlanarStraightEdge(
            new Vec3(0, 10, 0), new Vec3(10, 10, 0),
            crossOutward: -Vec3.YAxis, surfaceNormal: Vec3.ZAxis);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 3,
            VDegree = 5,
            StartAlign = EdgeAlignMode.Edge,
            EndAlign = EdgeAlignMode.Default
        });

        Vec3 cp0 = result.Surface.ControlPoints[0, 0];
        Vec3 cp1 = result.Surface.ControlPoints[0, 1];
        Vec3 cp2 = result.Surface.ControlPoints[0, 2];

        double angle1 = Vec3.AngleDegrees(cp1 - cp0, adjStart);
        double angle2 = Vec3.AngleDegrees(cp2 - cp0, adjStart);

        Assert.True(angle1 < 1e-6, $"Row 1 tilt mismatch: {angle1} deg");
        Assert.True(angle2 < 1e-6, $"Row 2 tilt mismatch: {angle2} deg");
    }

    [Fact]
    public void EdgeAlign_ProjectX_KeepsStartSymmetryBoundaryPlanarAtXZero()
    {
        // Tilted edge crossing symmetry plane X = 0 while surface normal lies in YZ plane (normal perpendicular to XAxis)
        var side1 = BuildPlanarStraightEdge(
            new Vec3(0, 0, 0), new Vec3(10, 2, 0),
            crossOutward: new Vec3(-0.2, 1.0, 0.0),
            surfaceNormal: Vec3.ZAxis,
            kappaCC: -0.05);
        var side2 = BuildPlanarStraightEdge(
            new Vec3(0, 10, 1), new Vec3(10, 12, 1),
            crossOutward: new Vec3(0.2, -1.0, 0.0),
            surfaceNormal: Vec3.ZAxis,
            kappaCC: -0.05);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 3,
            VDegree = 5,
            StartAlign = EdgeAlignMode.ProjectX,
            EndAlign = EdgeAlignMode.Default
        });

        // Every CV on the start boundary uIndex == 0 must stay strictly on X = 0.
        for (int j = 0; j < result.Surface.VCount; j++)
        {
            Assert.Equal(0.0, result.Surface.ControlPoints[0, j].X, precision: 8);
        }
    }

    [Fact]
    public void MultiSpanExplicitV_MaintainsExactG2Continuity()
    {
        var side1 = BuildPlanarStraightEdge(
            new Vec3(0, 0, 0), new Vec3(10, 0, 0),
            crossOutward: Vec3.YAxis, surfaceNormal: Vec3.ZAxis, kappaCC: 0.12);
        var side2 = BuildPlanarStraightEdge(
            new Vec3(0, 10, 0), new Vec3(10, 10, 0),
            crossOutward: -Vec3.YAxis, surfaceNormal: Vec3.ZAxis, kappaCC: -0.08);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            SurfaceStructure = BlendSurfaceStructure.ExplicitMultiSpan,
            UDegree = 3,
            USpans = 2,
            VDegree = 5,
            VSpans = 2
        });

        Assert.False(result.Surface.IsSingleSpan);
        Assert.Equal(2, result.Surface.USpans);
        Assert.Equal(2, result.Surface.VSpans);
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-10);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-8);
        Assert.True(result.Side1Metrics.MaxCurvatureAbsoluteError < 1e-7);
        Assert.True(result.Side2Metrics.MaxCurvatureAbsoluteError < 1e-7);
    }

    [Fact]
    public void MinimumVDegree_AutoRaisesWhenRequestedTooLowForContinuity()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(5, 0, 0), Vec3.YAxis, Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 5, 0), new Vec3(5, 5, 0), -Vec3.YAxis, Vec3.ZAxis);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            VDegree = 3, // Too low for single-span G2-G2 (requires 5)
            VSpans = 1
        });

        Assert.Equal(5, result.EffectiveVDegree);
    }

    [Fact]
    public void EdgeAlign_ConnectEnds_PointsEndCVsTowardOppositeCorner()
    {
        // Staggered edges: side1 runs X in [0..10] at Y=0; side2 runs X in [4..14] at Y=10
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(new Vec3(4, 10, 0), new Vec3(14, 10, 0), -Vec3.YAxis, Vec3.ZAxis);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 3,
            VDegree = 5,
            StartAlign = EdgeAlignMode.ConnectEnds,
            EndAlign = EdgeAlignMode.ConnectEnds
        });

        Vec3 expectedStartDir = (new Vec3(4, 10, 0) - new Vec3(0, 0, 0));
        Vec3 actualStartDir = result.Surface.ControlPoints[0, 1] - result.Surface.ControlPoints[0, 0];
        Assert.True(Vec3.AngleDegrees(actualStartDir, expectedStartDir) < 1e-6);

        Vec3 expectedEndDir = (new Vec3(14, 10, 0) - new Vec3(10, 0, 0));
        Vec3 actualEndDir = result.Surface.ControlPoints[3, 1] - result.Surface.ControlPoints[3, 0];
        Assert.True(Vec3.AngleDegrees(actualEndDir, expectedEndDir) < 1e-6);
    }

    private static EdgeBoundaryInput BuildUntrimmedBezierParentBoundary(
        Vec3[,] parentCps,
        int uDeg,
        int wDeg,
        int sampleCount = 33,
        bool flipTangent = false)
    {
        var uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, 1);
        var wKnots = BSplineBasis.CreateClampedUniformKnots(wDeg, 1);
        var parentSurf = new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = wDeg,
            UKnots = uKnots,
            VKnots = wKnots,
            ControlPoints = parentCps
        };

        BSplineBasis.EvaluateStartDerivativeCoefficients(wDeg + 1, wDeg, wKnots,
            out double c11, out double c21, out double c22,
            out double c31, out double c32, out double c33);

        int uCount = uDeg + 1;
        var row0 = new Vec3[uCount];
        var row1 = new Vec3[uCount];
        var row2 = new Vec3[uCount];
        Vec3[]? row3 = wDeg >= 3 ? new Vec3[uCount] : null;
        for (int i = 0; i < uCount; i++)
        {
            row0[i] = parentCps[i, 0];
            row1[i] = parentCps[i, 1];
            row2[i] = parentCps[i, 2];
            if (row3 is not null)
                row3[i] = parentCps[i, 3];
        }

        // Sample parent surface at exact uniform u along w = 0.
        var samples = new EdgeSample[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            BSplineBasis.EvaluateSurface(parentSurf, u, 0.0,
                out var p, out var su, out var sw, out var suu, out var suw, out var sww);

            Vec3 normal = Vec3.Cross(su, -sw).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 e1 = su.UnitizeOrDefault(Vec3.XAxis);
            Vec3 depTarget = flipTangent ? sw : -sw;
            Vec3 e2 = Vec3.Cross(normal, e1).UnitizeOrDefault(Vec3.YAxis);
            if (Vec3.Dot(e2, depTarget) < 0.0)
                e2 = -e2;
            Vec3 isoDir = depTarget.ProjectOntoPlane(normal).UnitizeOrDefault(e2);

            // First & second fundamental form in (su, sw) projected to (e1, e2)
            double E = Vec3.Dot(su, su);
            double F = Vec3.Dot(su, sw);
            double G = Vec3.Dot(sw, sw);
            double invDet = 1.0 / (E * G - F * F);

            double a1 = (G * Vec3.Dot(e1, su) - F * Vec3.Dot(e1, sw)) * invDet;
            double b1 = (E * Vec3.Dot(e1, sw) - F * Vec3.Dot(e1, su)) * invDet;
            double a2 = (G * Vec3.Dot(e2, su) - F * Vec3.Dot(e2, sw)) * invDet;
            double b2 = (E * Vec3.Dot(e2, sw) - F * Vec3.Dot(e2, su)) * invDet;

            double L = Vec3.Dot(suu, normal);
            double M = Vec3.Dot(suw, normal);
            double N = Vec3.Dot(sww, normal);

            // Exact outward curvature rate dKappa/ds along r' = -sw, r'' = sww, r''' = -swww
            double rate = 0.0;
            if (wDeg >= 3 && G > 1e-12)
            {
                Vec3 swww = BSplineBasis.EvaluateSurfaceVvv(parentSurf, u, 0.0);
                double swLen = System.Math.Sqrt(G);
                double kappaW = Vec3.Dot(sww, normal) / G;
                rate = (Vec3.Dot(-swww, normal) - 3.0 * kappaW * Vec3.Dot(-sw, sww)) / (G * swLen);
                if (flipTangent)
                    rate = -rate;
            }

            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: p,
                EdgeTangent: e1,
                CrossTangent: e2,
                SurfaceNormal: normal,
                KappaEE: L * a1 * a1 + 2.0 * M * a1 * b1 + N * b1 * b1,
                KappaEC: L * a1 * a2 + M * (a1 * b2 + a2 * b1) + N * b1 * b2,
                KappaCC: L * a2 * a2 + 2.0 * M * a2 * b2 + N * b2 * b2,
                HasSurface: true,
                CrossCurvatureRate: rate,
                IsoCrossDirection: flipTangent ? isoDir : null);
        }

        return new EdgeBoundaryInput
        {
            Samples = samples,
            UntrimmedStrip = new UntrimmedIsoStrip
            {
                AlongDegree = uDeg,
                AlongSpans = 1,
                IsAlongUniform = true,
                CrossC11 = c11,
                CrossC21 = c21,
                CrossC22 = c22,
                CrossC31 = c31,
                CrossC32 = c32,
                CrossC33 = c33,
                Row0 = row0,
                Row1 = row1,
                Row2 = row2,
                Row3 = row3,
                FlipCrossDirection = flipTangent
            }
        };
    }

    [Fact]
    public void ExactCvToCv_DoublyCurvedTwistedUntrimmedSurfaces_AchievesMachineZeroG0G1G2()
    {
        // Construct two twisted, non-uniformly parameterized doubly-curved degree-3x3 Bezier parent surfaces!
        var cps1 = new Vec3[4, 4];
        var cps2 = new Vec3[4, 4];
        double[] uCoords = { 0.0, 2.2, 6.8, 10.0 }; // Deliberately non-uniform CV spacing along U!

        for (int i = 0; i < 4; i++)
        {
            double x = uCoords[i];
            double twist = 0.08 * (x - 5.0);
            for (int j = 0; j < 4; j++)
            {
                // Side 1 steps into -Y as j increases (so outward into blend is +Y)
                double y1 = -2.5 * j + 0.25 * i * j;
                double z1 = 0.04 * (x - 5.0) * (x - 5.0) - 0.12 * j * j + twist * j;
                cps1[i, j] = new Vec3(x, y1, z1);

                // Side 2 starts at Y = 12 and steps into +Y as j increases (outward into blend is -Y)
                double y2 = 12.0 + 2.0 * j - 0.15 * i * j;
                double z2 = 1.5 - 0.03 * (x - 4.0) * (x - 4.0) - 0.15 * j * j - 0.5 * twist * j;
                cps2[i, j] = new Vec3(x + 0.5, y2, z2);
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 3, wDeg: 3);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 3, wDeg: 3);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 3,
            USpans = 1,
            VDegree = 5,
            VSpans = 1,
            FormFactor1 = 1.25,
            FormFactor2 = 0.85,
            StartAlign = EdgeAlignMode.Edge,
            EndAlign = EdgeAlignMode.Edge,
            CrownMode = CrownMode.Proportional,
            Crown = 0.05,
            UseExactCvToCv = true
        });

        Assert.True(result.UsedExactCvSide1);
        Assert.True(result.UsedExactCvSide2);
        Assert.True(result.Surface.IsSingleSpan);

        // Machine-zero algebraic continuity across the ENTIRE twisted edge!
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-12, $"S1 G0={result.Side1Metrics.MaxPositionError:E3}");
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-10, $"S1 G1={result.Side1Metrics.MaxTangentAngleDeg:E3}");
        Assert.True(result.Side1Metrics.MaxCurvatureAbsoluteError < 1e-10, $"S1 G2={result.Side1Metrics.MaxCurvatureAbsoluteError:E3}");

        Assert.True(result.Side2Metrics.MaxPositionError < 1e-12, $"S2 G0={result.Side2Metrics.MaxPositionError:E3}");
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 1e-10, $"S2 G1={result.Side2Metrics.MaxTangentAngleDeg:E3}");
        Assert.True(result.Side2Metrics.MaxCurvatureAbsoluteError < 1e-10, $"S2 G2={result.Side2Metrics.MaxCurvatureAbsoluteError:E3}");
    }

    [Fact]
    public void ExactCvToCv_LosslessDegreeElevation_Deg3AndDeg5ParentsToDeg5Blend_AchievesMachineZero()
    {
        var cps1 = new Vec3[4, 4]; // Deg 3 in U
        for (int i = 0; i < 4; i++)
        {
            double x = i * 3.0;
            for (int j = 0; j < 4; j++)
                cps1[i, j] = new Vec3(x, -2.0 * j, 0.3 * System.Math.Sin(i) - 0.1 * j * j);
        }

        var cps2 = new Vec3[6, 4]; // Deg 5 in U
        for (int i = 0; i < 6; i++)
        {
            double x = i * 1.8;
            for (int j = 0; j < 4; j++)
                cps2[i, j] = new Vec3(x, 10.0 + 2.0 * j, 0.5 + 0.2 * System.Math.Cos(i) - 0.12 * j * j);
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 3, wDeg: 3);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 5, wDeg: 3);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 5, // Elevates side1 losslessly from 3 -> 5, matches side2 1:1!
            USpans = 1,
            VDegree = 7, // Extra free interior rows solved smoothly
            VSpans = 1,
            Crown = 0.25,
            UseExactCvToCv = true
        });

        Assert.True(result.UsedExactCvSide1);
        Assert.True(result.UsedExactCvSide2);
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-10);
        Assert.True(result.Side1Metrics.MaxCurvatureAbsoluteError < 1e-10);
        Assert.True(result.Side2Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 1e-10);
        Assert.True(result.Side2Metrics.MaxCurvatureAbsoluteError < 1e-10);
    }

    [Fact]
    public void ExactCvToCv_FallsBackCleanlyWhenConnectEndsAlignIsRequested()
    {
        var cps1 = new Vec3[4, 4];
        var cps2 = new Vec3[4, 4];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                cps1[i, j] = new Vec3(i * 3.0, -2.0 * j, 0.0);
                cps2[i, j] = new Vec3(i * 3.0 + 2.0, 10.0 + 2.0 * j, 0.0);
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 3, wDeg: 3);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 3, wDeg: 3);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            UDegree = 3,
            VDegree = 5,
            StartAlign = EdgeAlignMode.ConnectEnds
        });

        Assert.False(result.UsedExactCvSide1);
        Assert.False(result.UsedExactCvSide2);
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-10);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-8);
    }

    [Fact]
    public void ExactCvToCv_G3Continuity_AchievesMachineZeroCurvatureRateAndAutoDegree7()
    {
        var cps1 = new Vec3[4, 4];
        var cps2 = new Vec3[4, 4];
        for (int i = 0; i < 4; i++)
        {
            double x = i * 3.0;
            for (int j = 0; j < 4; j++)
            {
                // Cubic cross-profile z(j) so 3rd derivative (G3 torsion) is non-zero!
                cps1[i, j] = new Vec3(x, -2.0 * j, 0.2 * System.Math.Sin(i) - 0.1 * j * j - 0.05 * j * j * j);
                cps2[i, j] = new Vec3(x, 12.0 + 2.0 * j, 0.4 + 0.15 * System.Math.Cos(i) - 0.08 * j * j + 0.04 * j * j * j);
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 3, wDeg: 3);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 3, wDeg: 3);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            ExplicitControl = false, // Auto degree should choose U=3, V=7 single-span!
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = 1.1,
            UseExactCvToCv = true
        });

        Assert.True(result.UsedExactCvSide1);
        Assert.True(result.UsedExactCvSide2);
        Assert.Equal(3, result.EffectiveUDegree);
        Assert.Equal(7, result.EffectiveVDegree);
        Assert.True(result.Surface.IsSingleSpan);

        Assert.True(result.Side1Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-10);
        Assert.True(result.Side1Metrics.MaxCurvatureAbsoluteError < 1e-10);
        Assert.True(result.Side1Metrics.MaxCurvatureRateError < 1e-9, $"S1 G3={result.Side1Metrics.MaxCurvatureRateError:E3}");

        Assert.True(result.Side2Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 1e-10);
        Assert.True(result.Side2Metrics.MaxCurvatureAbsoluteError < 1e-10);
        Assert.True(result.Side2Metrics.MaxCurvatureRateError < 1e-9, $"S2 G3={result.Side2Metrics.MaxCurvatureRateError:E3}");
    }

    [Fact]
    public void G0G0_AbsoluteAndProportionalCrown_ReachesExactHeightAndFlips()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), -Vec3.YAxis, Vec3.ZAxis);

        var absCrown = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = false,
            CrownMode = CrownMode.Absolute,
            Crown = 2.5,
            FlipCrown = false
        });

        // Alias G0+G0 with Crown uses V degree 3 (4 CVs, 2 free interior CVs) for Crown Shape & Position control.
        Assert.Equal(3, absCrown.EffectiveVDegree);
        BSplineBasis.EvaluateSurface(absCrown.Surface, 0.5, 0.5, out var pMid, out _, out _, out _, out _, out _);
        Assert.Equal(2.5, pMid.Z, precision: 6);

        var flippedProp = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = false,
            CrownMode = CrownMode.Proportional,
            Crown = 0.1, // 10% of chord length 10 = 1.0, flipped = -1.0
            FlipCrown = true
        });

        BSplineBasis.EvaluateSurface(flippedProp.Surface, 0.5, 0.5, out var pFlip, out _, out _, out _, out _, out _);
        Assert.Equal(-1.0, pFlip.Z, precision: 6);

        // Verify Crown Shape visibly sculpts shoulder fullness on V degree 3 (G0+G0):
        // CrownShape = 1.8 (full/broad roof) widens interior CV spacing; CrownShape = 0.3 pulls them together.
        var sharpCrown = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = false,
            CrownMode = CrownMode.Absolute,
            Crown = 2.0,
            CrownShape = 0.3,
            CrownPosition = 0.0
        });
        var fullCrown = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = false,
            CrownMode = CrownMode.Absolute,
            Crown = 2.0,
            CrownShape = 1.8,
            CrownPosition = 0.0
        });

        // Compare Y spread of interior CVs Q[mid, 1] and Q[mid, 2]: fullCrown pushes them outward toward 0 & 10, sharpCrown pulls them toward 5.
        double sharpSpanY = sharpCrown.Surface.ControlPoints[2, 2].Y - sharpCrown.Surface.ControlPoints[2, 1].Y;
        double fullSpanY = fullCrown.Surface.ControlPoints[2, 2].Y - fullCrown.Surface.ControlPoints[2, 1].Y;
        Assert.True(fullSpanY > sharpSpanY + 4.0, $"Expected full CrownShape to widen CV shoulders substantially: sharp={sharpSpanY:F2}, full={fullSpanY:F2}");

        // Verify Crown Position (-1..+1, 0=center) performs pure parallel translation of the level interior CV bar!
        var posS1 = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = false,
            CrownMode = CrownMode.Absolute,
            Crown = 2.0,
            CrownShape = 1.0,
            CrownPosition = -0.85
        });
        var posS2 = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = false,
            CrownMode = CrownMode.Absolute,
            Crown = 2.0,
            CrownShape = 1.0,
            CrownPosition = 0.85
        });

        // Interior CV rows must stay strictly level (equal normal Z height, matching Alias parallel roof!).
        Assert.Equal(posS1.Surface.ControlPoints[2, 1].Z, posS1.Surface.ControlPoints[2, 2].Z, precision: 8);
        Assert.Equal(posS2.Surface.ControlPoints[2, 1].Z, posS2.Surface.ControlPoints[2, 2].Z, precision: 8);

        // Peak height at v=0.5 must remain exact (2.0) regardless of CrownPosition or CrownShape.
        BSplineBasis.EvaluateSurface(posS1.Surface, 0.5, 0.5, out var pPeak1, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(posS2.Surface, 0.5, 0.5, out var pPeak2, out _, out _, out _, out _, out _);
        Assert.Equal(2.0, pPeak1.Z, precision: 6);
        Assert.Equal(2.0, pPeak2.Z, precision: 6);
        Assert.True(pPeak1.Y < 3.5, $"Expected CrownPosition=-0.85 to shift peak near Side 1 (Y<3.5), got Y={pPeak1.Y:F2}");
        Assert.True(pPeak2.Y > 6.5, $"Expected CrownPosition=+0.85 to shift peak near Side 2 (Y>6.5), got Y={pPeak2.Y:F2}");
    }

    [Theory]
    [InlineData(0.3)]
    [InlineData(1.0)]
    [InlineData(2.0)]
    public void FormFactor_90DegCorner_G2G2_MatchesExactAliasLinearHullRatios(double ff)
    {
        // Exact 90-degree corner matching Autodesk Alias Form Factor diagram:
        // Side 1 runs along X at (Y=0, Z=0), leaving vertically in +Y toward corner (Y=10, Z=0);
        // Side 2 runs along X at (Y=10, Z=10), leaving horizontally in -Z? Let's put corner in YZ plane:
        //   Side 1 edge at (x, y=0, z=0), tangent in +Y (vertical upward), normal in +Z
        //   Side 2 edge at (x, y=10, z=10), tangent in -Z (leftward), normal in -Y
        // Virtual corner is at (x, y=10, z=0) -> exact 90 deg right angle!
        var side1 = BuildPlanarStraightEdge(
            new Vec3(0, 0, 0), new Vec3(10, 0, 0),
            crossOutward: Vec3.YAxis, surfaceNormal: Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(
            new Vec3(0, 10, 10), new Vec3(10, 10, 10),
            crossOutward: -Vec3.ZAxis, surfaceNormal: -Vec3.YAxis);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            UDegree = 3,
            VDegree = 5
        });

        // Verify all 5 hulls h0..h4 match exact Alias ratio: 1 : (1+FF)/2 : FF : (1+FF)/2 : 1
        double h0 = Vec3.Distance(result.Surface.ControlPoints[0, 0], result.Surface.ControlPoints[0, 1]);
        double h1 = Vec3.Distance(result.Surface.ControlPoints[0, 1], result.Surface.ControlPoints[0, 2]);
        double h2 = Vec3.Distance(result.Surface.ControlPoints[0, 2], result.Surface.ControlPoints[0, 3]);
        double h3 = Vec3.Distance(result.Surface.ControlPoints[0, 3], result.Surface.ControlPoints[0, 4]);
        double h4 = Vec3.Distance(result.Surface.ControlPoints[0, 4], result.Surface.ControlPoints[0, 5]);

        Assert.True(h0 > 0.1);
        Assert.Equal(1.0, h4 / h0, precision: 6);
        Assert.Equal(0.5 * (1.0 + ff), h1 / h0, precision: 6);
        Assert.Equal(0.5 * (1.0 + ff), h3 / h0, precision: 6);
        Assert.Equal(ff, h2 / h0, precision: 6);
    }

    [Theory]
    [InlineData(0.3)]
    [InlineData(1.0)]
    [InlineData(2.0)]
    public void FormFactor_90DegCorner_G1G1_MatchesExactAliasHullRatios(double ff)
    {
        var side1 = BuildPlanarStraightEdge(
            new Vec3(0, 0, 0), new Vec3(10, 0, 0),
            crossOutward: Vec3.YAxis, surfaceNormal: Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(
            new Vec3(0, 10, 10), new Vec3(10, 10, 10),
            crossOutward: -Vec3.ZAxis, surfaceNormal: -Vec3.YAxis);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G1,
            Side2Continuity = ContinuityOrder.G1,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            UDegree = 3,
            VDegree = 3
        });

        double h0 = Vec3.Distance(result.Surface.ControlPoints[0, 0], result.Surface.ControlPoints[0, 1]);
        double h1 = Vec3.Distance(result.Surface.ControlPoints[0, 1], result.Surface.ControlPoints[0, 2]);
        double h2 = Vec3.Distance(result.Surface.ControlPoints[0, 2], result.Surface.ControlPoints[0, 3]);

        Assert.Equal(1.0, h2 / h0, precision: 6);
        Assert.Equal(ff, h1 / h0, precision: 6);
    }

    [Theory]
    [InlineData(0.3)]
    [InlineData(1.0)]
    [InlineData(2.0)]
    public void FormFactor_90DegCorner_ExactCvToCv_G2AndG3_AchievesMachineZeroAndExactHullRatios(double ff)
    {
        // Two untrimmed orthogonal 90-degree flat planes (exact CV-to-CV eligible).
        var cps1 = new Vec3[4, 4];
        var cps2 = new Vec3[4, 4];
        for (int i = 0; i < 4; i++)
        {
            double x = i * 3.0;
            for (int j = 0; j < 4; j++)
            {
                // Side 1 lies on Z=0, stepping into -Y as j grows (outward into blend is +Y)
                cps1[i, j] = new Vec3(x, -2.0 * j, 0.0);
                // Side 2 lies on Y=10, stepping into +Z as j grows (outward into blend is -Z)
                cps2[i, j] = new Vec3(x, 10.0, 10.0 + 2.0 * j);
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 3, wDeg: 3);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 3, wDeg: 3);

        // Verify G2-G2 deg 5
        var g2 = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            ExplicitControl = false,
            UseExactCvToCv = true
        });

        Assert.True(g2.UsedExactCvSide1 && g2.UsedExactCvSide2);
        Assert.True(g2.Side1Metrics.MaxPositionError < 1e-12);
        Assert.True(g2.Side1Metrics.MaxTangentAngleDeg < 1e-10);
        Assert.True(g2.Side1Metrics.MaxCurvatureAbsoluteError < 1e-10);

        double a = Vec3.Distance(g2.Surface.ControlPoints[0, 0], g2.Surface.ControlPoints[0, 1]);
        double m1 = Vec3.Distance(g2.Surface.ControlPoints[0, 1], g2.Surface.ControlPoints[0, 2]);
        double ctr = Vec3.Distance(g2.Surface.ControlPoints[0, 2], g2.Surface.ControlPoints[0, 3]);
        Assert.Equal(0.5 * (1.0 + ff), m1 / a, precision: 6);
        Assert.Equal(ff, ctr / a, precision: 6);

        // Verify G3-G3 deg 7
        var g3 = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            ExplicitControl = false,
            UseExactCvToCv = true
        });

        Assert.True(g3.UsedExactCvSide1 && g3.UsedExactCvSide2);
        Assert.Equal(7, g3.EffectiveVDegree);
        Assert.True(g3.Side1Metrics.MaxCurvatureRateError < 1e-9);

        double g3h0 = Vec3.Distance(g3.Surface.ControlPoints[0, 0], g3.Surface.ControlPoints[0, 1]);
        double g3h1 = Vec3.Distance(g3.Surface.ControlPoints[0, 1], g3.Surface.ControlPoints[0, 2]);
        double g3h2 = Vec3.Distance(g3.Surface.ControlPoints[0, 2], g3.Surface.ControlPoints[0, 3]);
        double g3h3 = Vec3.Distance(g3.Surface.ControlPoints[0, 3], g3.Surface.ControlPoints[0, 4]);
        Assert.Equal((2.0 + ff) / 3.0, g3h1 / g3h0, precision: 6);
        Assert.Equal((1.0 + 2.0 * ff) / 3.0, g3h2 / g3h0, precision: 6);
        Assert.Equal(ff, g3h3 / g3h0, precision: 6);
    }

    [Theory]
    [InlineData(0.3)]
    [InlineData(1.0)]
    [InlineData(2.0)]
    public void FormFactor_180DegParallelEdges_G2G2_MatchesExactAliasHullRatios(double ff)
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), -Vec3.YAxis, Vec3.ZAxis);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            UDegree = 3,
            VDegree = 5
        });

        double h0 = Vec3.Distance(result.Surface.ControlPoints[0, 0], result.Surface.ControlPoints[0, 1]);
        double h1 = Vec3.Distance(result.Surface.ControlPoints[0, 1], result.Surface.ControlPoints[0, 2]);
        double h2 = Vec3.Distance(result.Surface.ControlPoints[0, 2], result.Surface.ControlPoints[0, 3]);

        Assert.Equal(0.5 * (1.0 + ff), h1 / h0, precision: 6);
        Assert.Equal(ff, h2 / h0, precision: 6);
    }

    [Theory]
    [InlineData(0.1)]
    [InlineData(0.3)]
    [InlineData(0.81)]
    [InlineData(1.0)]
    [InlineData(2.0)]
    public void FormFactor_StronglySkewedCurvedSurfaces_NeverExplodes(double ff)
    {
        // Reproduces Screenshot 1 stress scenario: two curved surfaces separated in 3D with strong skew & curvature.
        Vec3 e1Start = new(0, 0, 0), e1End = new(10, 1.5, 2.0);
        Vec3 c1Out = new(0.1, 1.0, 0.4);
        Vec3 n1 = Vec3.Cross(e1End - e1Start, c1Out);

        Vec3 e2Start = new(1.0, 9.0, -4.5), e2End = new(9.5, 7.0, -2.5);
        Vec3 c2Out = new(-0.2, -0.8, 0.5);
        Vec3 n2 = Vec3.Cross(c2Out, e2End - e2Start);

        var side1 = BuildPlanarStraightEdge(e1Start, e1End, crossOutward: c1Out, surfaceNormal: n1, kappaCC: -0.15);
        var side2 = BuildPlanarStraightEdge(e2Start, e2End, crossOutward: c2Out, surfaceNormal: n2, kappaCC: -0.18);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            ExplicitControl = false,
            StartAlign = EdgeAlignMode.Default,
            EndAlign = EdgeAlignMode.Default
        });

        // Verify all CVs remain well-bounded and G0/G1/G2 never blow up.
        double maxSpan = 30.0;
        for (int i = 0; i < result.Surface.UCount; i++)
        {
            for (int j = 0; j < result.Surface.VCount; j++)
            {
                var cp = result.Surface.ControlPoints[i, j];
                Assert.True(cp.IsFinite);
                Assert.True(cp.Length < maxSpan, $"Exploded CV at [{i},{j}]: {cp}");
            }
        }

        Assert.True(result.Side1Metrics.MaxPositionError < 1e-4, $"S1 G0={result.Side1Metrics.MaxPositionError}");
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 0.5, $"S1 G1={result.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(result.Side1Metrics.MaxCurvatureRelativeError < 0.1, $"S1 G2={result.Side1Metrics.MaxCurvatureRelativeError}");

        Assert.True(result.Side2Metrics.MaxPositionError < 1e-4, $"S2 G0={result.Side2Metrics.MaxPositionError}");
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 0.5, $"S2 G1={result.Side2Metrics.MaxTangentAngleDeg}");
        Assert.True(result.Side2Metrics.MaxCurvatureRelativeError < 0.1, $"S2 G2={result.Side2Metrics.MaxCurvatureRelativeError}");
    }

    [Fact]
    public void ExactCvToCv_TaperedStepped3x6Parents_KeepsExact3x6AndPreventsEndOvershoot()
    {
        // Reproduces Screenshots 2 & 3: two Degree-2 untrimmed curved surfaces forming a stepped S-bend
        // with narrower End gap and tapered parent steps.
        var cps1 = new Vec3[3, 3];
        var cps2 = new Vec3[3, 3];
        double[] xVals = { 0.0, 5.0, 10.0 };
        double[] s1Step = { 2.0, 3.0, 4.5 }; // Side 1 wider at End (i=2)
        double[] s2Step = { 3.5, 2.5, 1.5 }; // Side 2 narrower at End (i=2)
        double[] gapY = { 12.0, 9.0, 6.0 };  // Gap narrows from 12 at Start to 6 at End

        for (int i = 0; i < 3; i++)
        {
            double zArch = i == 1 ? 1.5 : 0.0;
            for (int j = 0; j < 3; j++)
            {
                cps1[i, j] = new Vec3(xVals[i], -s1Step[i] * j, zArch - 0.15 * j * j);
                cps2[i, j] = new Vec3(xVals[i], gapY[i] + s2Step[i] * j, zArch - 4.0 - 0.12 * j * j); // 4.0 Z-step S-bend!
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 2, wDeg: 2);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 2, wDeg: 2);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = 1.0,
            ExplicitControl = false,
            StartAlign = EdgeAlignMode.Edge,
            EndAlign = EdgeAlignMode.Edge,
            UseExactCvToCv = true
        });

        // Matches Alias Screenshot 3: stays exact 3x6 CVs (U=2, V=5) with machine-zero G0/G1/G2!
        Assert.Equal(2, result.EffectiveUDegree);
        Assert.Equal(5, result.EffectiveVDegree);
        Assert.True(result.UsedExactCvSide1 && result.UsedExactCvSide2);
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-10);
        Assert.True(result.Side1Metrics.MaxCurvatureAbsoluteError < 1e-10);
        Assert.True(result.Side2Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 1e-10);
        Assert.True(result.Side2Metrics.MaxCurvatureAbsoluteError < 1e-10);

        // Verify Q2 NEVER crosses past Q3 along Y at the tight End (i=2) or Start (i=0)!
        Assert.True(result.Surface.ControlPoints[2, 2].Y < result.Surface.ControlPoints[2, 3].Y,
            $"End Q2 crossed past Q3: Q2.Y={result.Surface.ControlPoints[2, 2].Y:F2}, Q3.Y={result.Surface.ControlPoints[2, 3].Y:F2}");
        Assert.True(result.Surface.ControlPoints[0, 2].Y < result.Surface.ControlPoints[0, 3].Y,
            $"Start Q2 crossed past Q3: Q2.Y={result.Surface.ControlPoints[0, 2].Y:F2}, Q3.Y={result.Surface.ControlPoints[0, 3].Y:F2}");
    }

    [Theory]
    [InlineData(0.3)]
    [InlineData(1.0)]
    [InlineData(2.0)]
    public void ExactCvToCv_ArchedCylindrical3x6_FormFactorAchievesEqualHullsOnEveryColumn(double ff)
    {
        // Two curved Degree-2 arched cylindrical surfaces where the middle CV chord is ~1.5x wider
        // than the surface-edge midpoint chord (exact cause of the oversized middle hull in Screenshot 1!).
        var cps1 = new Vec3[3, 3];
        var cps2 = new Vec3[3, 3];

        // Side 1 edge bows INWARD (+Y) so its middle CV sits further LEFT (-Y) -> wider middle CV chord!
        Vec3[] edge1 = { new(0, 0, 0), new(5, -3.0, 2.0), new(10, 0, 0) };
        Vec3[] edge2 = { new(0, 10, 0), new(5, 13.0, 2.0), new(10, 10, 0) };

        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                cps1[i, j] = edge1[i] + new Vec3(0, -2.5 * j, 0);
                cps2[i, j] = edge2[i] + new Vec3(0, +2.5 * j, 0);
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 2, wDeg: 2);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 2, wDeg: 2);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            ExplicitControl = false,
            StartAlign = EdgeAlignMode.Edge,
            EndAlign = EdgeAlignMode.Edge,
            UseExactCvToCv = true
        });

        Assert.Equal(2, result.EffectiveUDegree);
        Assert.Equal(5, result.EffectiveVDegree);
        Assert.True(result.UsedExactCvSide1 && result.UsedExactCvSide2);
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-8);
        Assert.True(result.Side1Metrics.MaxCurvatureAbsoluteError < 1e-8);

        // Verify ALL 3 CV columns (Start i=0, Mid i=1, End i=2) satisfy exact Alias ratio 1 : (1+FF)/2 : FF!
        for (int col = 0; col < 3; col++)
        {
            double h0 = Vec3.Distance(result.Surface.ControlPoints[col, 0], result.Surface.ControlPoints[col, 1]);
            double h1 = Vec3.Distance(result.Surface.ControlPoints[col, 1], result.Surface.ControlPoints[col, 2]);
            double h2 = Vec3.Distance(result.Surface.ControlPoints[col, 2], result.Surface.ControlPoints[col, 3]);
            double h3 = Vec3.Distance(result.Surface.ControlPoints[col, 3], result.Surface.ControlPoints[col, 4]);
            double h4 = Vec3.Distance(result.Surface.ControlPoints[col, 4], result.Surface.ControlPoints[col, 5]);

            Assert.Equal(1.0, h4 / h0, precision: 5);
            Assert.Equal(0.5 * (1.0 + ff), h1 / h0, precision: 5);
            Assert.Equal(0.5 * (1.0 + ff), h3 / h0, precision: 5);
            Assert.Equal(ff, h2 / h0, precision: 5);
        }
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(2.0)]
    public void ExactCvToCv_ArchedAsymmetricElevation3x6_KeepsEqualLeftRightArms(double ff)
    {
        // Reproduces user's side-view arched extruded surfaces where Start has Side 1 lower than Side 2
        // (t1 > t2) while Mid has Side 1 arch higher than Side 2 (t1 < t2).
        // Ensures strictly equal boundary arms (h0 == h4) and exact 1 : (1+FF)/2 : FF ratios on every column!
        var cps1 = new Vec3[3, 3];
        var cps2 = new Vec3[3, 3];

        Vec3[] edge1 = { new(0, 0, 0.0), new(5, -0.5, 4.5), new(10, 1.0, 2.5) };
        Vec3[] edge2 = { new(0, 10, 2.0), new(5, 11.5, 3.5), new(10, 9.0, 2.5) };
        Vec3 dir1 = new Vec3(0, 0.74, 0.67).UnitizeOrDefault(Vec3.YAxis);
        Vec3 dir2 = new Vec3(0, -0.82, 0.57).UnitizeOrDefault(-Vec3.YAxis);

        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                cps1[i, j] = edge1[i] - dir1 * (2.5 * j);
                cps2[i, j] = edge2[i] - dir2 * (2.5 * j);
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 2, wDeg: 2);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 2, wDeg: 2);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            ExplicitControl = false,
            StartAlign = EdgeAlignMode.Edge,
            EndAlign = EdgeAlignMode.Edge,
            UseExactCvToCv = true
        });

        Assert.Equal(2, result.EffectiveUDegree);
        Assert.Equal(5, result.EffectiveVDegree);
        Assert.True(result.UsedExactCvSide1 && result.UsedExactCvSide2);
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-8);
        Assert.True(result.Side2Metrics.MaxPositionError < 1e-12);
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 1e-8);

        for (int col = 0; col < 3; col++)
        {
            double h0 = Vec3.Distance(result.Surface.ControlPoints[col, 0], result.Surface.ControlPoints[col, 1]);
            double h1 = Vec3.Distance(result.Surface.ControlPoints[col, 1], result.Surface.ControlPoints[col, 2]);
            double h2 = Vec3.Distance(result.Surface.ControlPoints[col, 2], result.Surface.ControlPoints[col, 3]);
            double h3 = Vec3.Distance(result.Surface.ControlPoints[col, 3], result.Surface.ControlPoints[col, 4]);
            double h4 = Vec3.Distance(result.Surface.ControlPoints[col, 4], result.Surface.ControlPoints[col, 5]);

            Assert.Equal(1.0, h4 / h0, precision: 5);
            Assert.Equal(0.5 * (1.0 + ff), h1 / h0, precision: 5);
            Assert.Equal(0.5 * (1.0 + ff), h3 / h0, precision: 5);

            // Exact equality when dPerp == 0 (col 2 has equal Z=2.5); on skewed/offset elevations
            // h2 = sqrt((ff*h0)^2 + dPerp^2) stays strictly smooth and close to ff*h0.
            Assert.True(h2 / h0 >= ff - 1e-4 && h2 / h0 <= ff + 0.25,
                $"Column {col}: expected h2/h0 near {ff:F2}, got {h2 / h0:F4}");
        }
    }

    [Fact]
    public void FormFactor_Sweep010To200_HasZeroJumpsOnSkewed3DExactAndDifferentialBlends()
    {
        // Reproduces the 1.14 -> 1.15 jump where skewed 3D tangent rays crossed the quadratic root threshold.
        // Sweeps FF from 0.10 to 2.00 in 0.01 increments (191 steps) on BOTH Exact CV-to-CV and Differential paths
        // and verifies every single control point moves smoothly with zero sudden jumps.
        var cps1 = new Vec3[3, 3];
        var cps2 = new Vec3[3, 3];

        // Column i=2 has strong 3D skew (S-step) so dPerp > 0 crosses W*aClosest right around FF ~ 1.15!
        Vec3[] edge1 = { new(0, 0, 0.0), new(5, -0.5, 4.5), new(10, 1.0, 2.5) };
        Vec3[] edge2 = { new(0, 10, 2.0), new(5, 11.5, 3.5), new(10, 9.0, -3.5) };
        Vec3 dir1 = new Vec3(0, 0.74, 0.67).UnitizeOrDefault(Vec3.YAxis);
        Vec3 dir2 = new Vec3(0, -0.82, 0.57).UnitizeOrDefault(-Vec3.YAxis);

        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                cps1[i, j] = edge1[i] - dir1 * (2.5 * j);
                cps2[i, j] = edge2[i] - dir2 * (2.5 * j);
            }
        }

        var exactSide1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 2, wDeg: 2);
        var exactSide2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 2, wDeg: 2);

        // Also build a curved skewed differential blend (Default mode).
        var diffSide1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 1.5, 2.0), new Vec3(0.1, 1.0, 0.4), new Vec3(0, -0.4, 1.0), kappaCC: -0.10);
        var diffSide2 = BuildPlanarStraightEdge(new Vec3(1, 9, -4.0), new Vec3(9.5, 7.0, -2.5), new Vec3(-0.2, -0.8, 0.5), new Vec3(0, 0.5, 0.8), kappaCC: -0.12);

        static void AssertSmoothSweep(EdgeBoundaryInput s1, EdgeBoundaryInput s2, EdgeAlignMode align, bool useExact)
        {
            Vec3[,]? prev = null;
            double prevHull0 = double.MaxValue;

            for (int step = 10; step <= 200; step++)
            {
                double ff = step * 0.01;
                var res = SingleSpanBlendSolver.Solve(s1, s2, new BlendParameters
                {
                    Side1Continuity = ContinuityOrder.G2,
                    Side2Continuity = ContinuityOrder.G2,
                    BlendControl = BlendControlMode.FormFactor,
                    UnifiedFormFactor = ff,
                    ExplicitControl = false,
                    StartAlign = align,
                    EndAlign = align,
                    UseExactCvToCv = useExact
                });

                var cps = res.Surface.ControlPoints;
                if (prev is not null)
                {
                    double maxJump = 0.0;
                    for (int i = 0; i < cps.GetLength(0); i++)
                    {
                        for (int j = 0; j < cps.GetLength(1); j++)
                        {
                            double d = Vec3.Distance(prev[i, j], cps[i, j]);
                            if (d > maxJump) maxJump = d;
                        }
                    }

                    // Per 0.01 FF step on a ~10-unit gap, smooth CV movement is < 0.05; a branch jump would be > 0.5!
                    Assert.True(maxJump < 0.25,
                        $"Sudden CV jump of {maxJump:F4} at FF={ff:F2} (align={align})");
                }

                // Boundary hull length should decrease monotonically (within tiny numerical tolerance) as FF increases.
                double hull0 = Vec3.Distance(cps[0, 0], cps[0, 1]);
                Assert.True(hull0 <= prevHull0 + 1e-4,
                    $"Non-monotonic boundary hull increase at FF={ff:F2}: {prevHull0:F4} -> {hull0:F4}");

                prevHull0 = hull0;
                prev = cps;
            }
        }

        AssertSmoothSweep(exactSide1, exactSide2, EdgeAlignMode.Edge, useExact: true);
        AssertSmoothSweep(diffSide1, diffSide2, EdgeAlignMode.Default, useExact: false);
    }

    [Fact]
    public void CustomVsr_CornerAnglesAndPerStationScales_PreserveG0G1G2AndScaleStations()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(12, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(12, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);

        var baseline = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            UnifiedFormFactor = 1.0,
            ExplicitControl = true,
            UDegree = 5,
            VDegree = 5
        });

        var custom = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            UnifiedFormFactor = 1.0,
            CustomSide1StartAngleDeg = 25.0,
            CustomSide1EndAngleDeg = -20.0,
            CustomSide2StartAngleDeg = -15.0,
            CustomSide2EndAngleDeg = 18.0,
            CustomSide1StartScale = 1.4,
            CustomSide1MidScale = 0.75,
            CustomSide1EndScale = 1.25,
            CustomSide2StartScale = 0.8,
            CustomSide2MidScale = 1.35,
            CustomSide2EndScale = 0.9,
            ExplicitControl = true,
            UDegree = 5,
            VDegree = 5
        });

        // G0/G1/G2 must stay tightly satisfied even with rotated corners and independent Start/Mid/End scales!
        Assert.True(custom.Side1Metrics.MaxPositionError < 1e-8, $"S1 G0={custom.Side1Metrics.MaxPositionError}");
        Assert.True(custom.Side1Metrics.MaxTangentAngleDeg < 0.05, $"S1 G1={custom.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(custom.Side1Metrics.MaxCurvatureRelativeError < 0.01, $"S1 G2={custom.Side1Metrics.MaxCurvatureRelativeError}");
        Assert.True(custom.Side2Metrics.MaxPositionError < 1e-8, $"S2 G0={custom.Side2Metrics.MaxPositionError}");
        Assert.True(custom.Side2Metrics.MaxTangentAngleDeg < 0.05, $"S2 G1={custom.Side2Metrics.MaxTangentAngleDeg}");
        Assert.True(custom.Side2Metrics.MaxCurvatureRelativeError < 0.01, $"S2 G2={custom.Side2Metrics.MaxCurvatureRelativeError}");

        // Verify Side 1 Start corner rotated by exact +25 degrees in the XY tangent plane.
        Vec3 s1StartDir = (custom.Surface.ControlPoints[0, 1] - custom.Surface.ControlPoints[0, 0]).UnitizeOrDefault(Vec3.YAxis);
        double measuredDeg = System.Math.Atan2(s1StartDir.X, s1StartDir.Y) * (180.0 / System.Math.PI);
        Assert.Equal(25.0, measuredDeg, precision: 2);

        // Verify Start scale > Baseline Start length and Side 2 Start scale < Baseline Start length.
        double baseS1StartLen = Vec3.Distance(baseline.Surface.ControlPoints[0, 0], baseline.Surface.ControlPoints[0, 1]);
        double customS1StartLen = Vec3.Distance(custom.Surface.ControlPoints[0, 0], custom.Surface.ControlPoints[0, 1]);
        Assert.True(customS1StartLen > baseS1StartLen * 1.25);

        double baseS2StartLen = Vec3.Distance(baseline.Surface.ControlPoints[0, 5], baseline.Surface.ControlPoints[0, 4]);
        double customS2StartLen = Vec3.Distance(custom.Surface.ControlPoints[0, 5], custom.Surface.ControlPoints[0, 4]);
        Assert.True(customS2StartLen < baseS2StartLen * 0.90);
    }

    [Fact]
    public void CustomVsr_ContinuityConstrainedCvDrag_LocksNormalAndRelocksG2Curvature()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.08);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.06);

        // Drag all U columns' G1 row (j=1) outward by +0.8 in CrossTangent AND try an illegal DeltaNormal = 5.0!
        // In constrained mode (CustomFree3DCvDrag = false), DeltaNormal must be ignored AND j=2 must auto-relock its normal height for G2!
        var offsets = new System.Collections.Generic.List<CvOffsetEntry>();
        for (int i = 0; i < 6; i++)
            offsets.Add(new CvOffsetEntry(i, 1, DeltaCross: 0.8, DeltaEdge: 0.15, DeltaNormal: 5.0));

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            UnifiedFormFactor = 1.0,
            CustomFree3DCvDrag = false,
            CustomCvOffsets = offsets,
            ExplicitControl = true,
            UDegree = 5,
            VDegree = 5
        });

        Assert.NotNull(result.BaseControlPoints);
        // DeltaNormal=5.0 must be completely blocked on j=1 (stays at Z=0)!
        Assert.Equal(0.0, result.Surface.ControlPoints[2, 1].Z, precision: 6);
        // Q[2,1] must have actually moved +0.8 in Y and +0.15 in X!
        Assert.Equal(result.BaseControlPoints![2, 1].Y + 0.8, result.Surface.ControlPoints[2, 1].Y, precision: 5);
        Assert.Equal(result.BaseControlPoints![2, 1].X + 0.15, result.Surface.ControlPoints[2, 1].X, precision: 5);
        // Q[2,2] normal height (Z) must have shifted deeper to match the longer G1 tangent speed, keeping G2 exact!
        Assert.True(result.Surface.ControlPoints[2, 2].Z < result.BaseControlPoints![2, 2].Z - 0.05);

        Assert.True(result.Side1Metrics.MaxPositionError < 1e-10);
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 1e-6, $"S1 G1={result.Side1Metrics.MaxTangentAngleDeg}");
        Assert.True(result.Side1Metrics.MaxCurvatureRelativeError < 1e-4, $"S1 G2={result.Side1Metrics.MaxCurvatureRelativeError}");
    }

    [Fact]
    public void CustomVsr_Free3DCvDrag_AppliesNormalOffsetAndPreservesBaseControlPoints()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), -Vec3.YAxis, Vec3.ZAxis);

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            CustomFree3DCvDrag = true,
            CustomCvOffsets = new[] { new CvOffsetEntry(2, 2, DeltaCross: 0.4, DeltaEdge: -0.2, DeltaNormal: 1.5) },
            ExplicitControl = true,
            UDegree = 5,
            VDegree = 5
        });

        Assert.NotNull(result.BaseControlPoints);
        Assert.Equal(0.0, result.BaseControlPoints![2, 2].Z, precision: 6);
        Assert.Equal(1.5, result.Surface.ControlPoints[2, 2].Z, precision: 6);
        Assert.Equal(result.BaseControlPoints![2, 2].Y + 0.4, result.Surface.ControlPoints[2, 2].Y, precision: 6);
    }

    [Fact]
    public void CustomVsr_SingleCvDragOnCurvedArchedParent_LiveReMatchPreservesClassAG1AndG2()
    {
        // Reproduces Screenshot 1 where dragging individual interior CVs on a strongly curved arched 6x6 surface
        // (normal rotating ~50 deg along U!) previously broke G1 to 0.30 deg and exploded G2 to 861%!
        // Build two strongly arched cylindrical/curved parents with rotating normal along U AND cross curvature along W.
        var cps1 = new Vec3[3, 3];
        var cps2 = new Vec3[3, 3];
        for (int i = 0; i < 3; i++)
        {
            double x = i * 6.0;
            double zArch = i == 1 ? 4.5 : 0.0; // Strong arch -> normal rotates ~50 degrees along U!
            for (int j = 0; j < 3; j++)
            {
                cps1[i, j] = new Vec3(x, -2.5 * j, zArch - 0.18 * j * j);
                cps2[i, j] = new Vec3(x, 12.0 + 2.5 * j, zArch - 1.2 - 0.15 * j * j);
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 2, wDeg: 2);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 2, wDeg: 2);

        // Drag individual interior CVs on Row 1, Row 2 (Side 1) and Row 3, Row 4 (Side 2) by large offsets!
        var offsets = new[]
        {
            new CvOffsetEntry(2, 1, DeltaCross: 1.1, DeltaEdge: 0.35, DeltaNormal: 0.0),
            new CvOffsetEntry(3, 2, DeltaCross: 0.9, DeltaEdge: -0.4, DeltaNormal: 0.0),
            new CvOffsetEntry(2, 3, DeltaCross: -0.8, DeltaEdge: 0.3, DeltaNormal: 0.0),
            new CvOffsetEntry(3, 4, DeltaCross: -1.0, DeltaEdge: -0.25, DeltaNormal: 0.0)
        };

        var result = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            UnifiedFormFactor = 1.0,
            CustomFree3DCvDrag = false,
            CustomCvOffsets = offsets,
            ExplicitControl = true,
            UDegree = 5,
            VDegree = 5
        });

        // Verify the dragged CVs actually moved noticeably from BaseControlPoints!
        Assert.NotNull(result.BaseControlPoints);
        Assert.True(Vec3.Distance(result.Surface.ControlPoints[2, 1], result.BaseControlPoints![2, 1]) > 0.5);
        Assert.True(Vec3.Distance(result.Surface.ControlPoints[3, 2], result.BaseControlPoints![3, 2]) > 0.4);

        // Live global Re-Match must keep BOTH sides strictly green Class-A G0/G1/G2!
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-4, $"S1 G0={result.Side1Metrics.MaxPositionError}");
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 0.05, $"S1 G1={result.Side1Metrics.MaxTangentAngleDeg:F4}");
        Assert.True(result.Side1Metrics.MaxCurvatureRelativeError < 0.02, $"S1 G2={result.Side1Metrics.MaxCurvatureRelativeError:P2}");

        Assert.True(result.Side2Metrics.MaxPositionError < 1e-4, $"S2 G0={result.Side2Metrics.MaxPositionError}");
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 0.05, $"S2 G1={result.Side2Metrics.MaxTangentAngleDeg:F4}");
        Assert.True(result.Side2Metrics.MaxCurvatureRelativeError < 0.02, $"S2 G2={result.Side2Metrics.MaxCurvatureRelativeError:P2}");
    }

    [Fact]
    public void FlowControl_DefaultFollowsParentIsoDirection_WhilePerpendicularStaysStrict90Deg()
    {
        // Build a skewed planar boundary where the parent's UV structure line (iso) is tilted +30 deg from the 90-deg normal.
        Vec3 isoDir1 = new Vec3(System.Math.Sin(System.Math.PI / 6.0), System.Math.Cos(System.Math.PI / 6.0), 0.0);
        Vec3 isoDir2 = new Vec3(System.Math.Sin(System.Math.PI / 6.0), -System.Math.Cos(System.Math.PI / 6.0), 0.0);

        const int count = 17;
        var s1Samples = new EdgeSample[count];
        var s2Samples = new EdgeSample[count];
        for (int i = 0; i < count; i++)
        {
            double u = (double)i / (count - 1);
            s1Samples[i] = new EdgeSample(u, new Vec3(u * 10.0, 0.0, 0.0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true, 0.0, isoDir1);
            s2Samples[i] = new EdgeSample(u, new Vec3(u * 10.0, 10.0, 0.0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true, 0.0, isoDir2);
        }

        // Attach minimal mock UntrimmedStrip so EdgeAligner treats these synthetic parent boundaries as true
        // untrimmed natural surface edges (as opposed to interior COS / trimmed curves).
        var mockStrip1 = new UntrimmedIsoStrip
        {
            AlongDegree = 1,
            AlongSpans = 1,
            IsAlongUniform = true,
            Row0 = new[] { new Vec3(0, 0, 0), new Vec3(10, 0, 0) },
            Row1 = new[] { new Vec3(0, 0, 0) - isoDir1, new Vec3(10, 0, 0) - isoDir1 },
            Row2 = new[] { new Vec3(0, 0, 0) - isoDir1 * 2.0, new Vec3(10, 0, 0) - isoDir1 * 2.0 },
            CrossC11 = 2.0,
            CrossC21 = -4.0,
            CrossC22 = 2.0
        };
        var mockStrip2 = new UntrimmedIsoStrip
        {
            AlongDegree = 1,
            AlongSpans = 1,
            IsAlongUniform = true,
            Row0 = new[] { new Vec3(0, 10, 0), new Vec3(10, 10, 0) },
            Row1 = new[] { new Vec3(0, 10, 0) - isoDir2, new Vec3(10, 10, 0) - isoDir2 },
            Row2 = new[] { new Vec3(0, 10, 0) - isoDir2 * 2.0, new Vec3(10, 10, 0) - isoDir2 * 2.0 },
            CrossC11 = 2.0,
            CrossC21 = -4.0,
            CrossC22 = 2.0
        };
        var side1 = new EdgeBoundaryInput { Samples = s1Samples, UntrimmedStrip = mockStrip1 };
        var side2 = new EdgeBoundaryInput { Samples = s2Samples, UntrimmedStrip = mockStrip2 };

        // 1. Default (Iso) must depart along the +30 deg parent UV iso direction!
        var isoRes = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            StartAlign = EdgeAlignMode.Default,
            EndAlign = EdgeAlignMode.Default
        });

        Vec3 isoDep = (isoRes.Surface.ControlPoints[0, 1] - isoRes.Surface.ControlPoints[0, 0]).UnitizeOrDefault(Vec3.YAxis);
        double isoDeg = System.Math.Atan2(isoDep.X, isoDep.Y) * (180.0 / System.Math.PI);
        Assert.Equal(30.0, isoDeg, precision: 2);
        Assert.True(isoRes.Side1Metrics.MaxTangentAngleDeg < 1e-8);

        // 2. Perpendicular (90 deg) must ignore the +30 deg iso tilt and depart strictly at 0 deg (90 deg to edge)!
        var perpRes = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            StartAlign = EdgeAlignMode.Perpendicular,
            EndAlign = EdgeAlignMode.Perpendicular
        });

        Vec3 perpDep = (perpRes.Surface.ControlPoints[0, 1] - perpRes.Surface.ControlPoints[0, 0]).UnitizeOrDefault(Vec3.YAxis);
        double perpDeg = System.Math.Atan2(perpDep.X, perpDep.Y) * (180.0 / System.Math.PI);
        Assert.Equal(0.0, perpDeg, precision: 2);
        Assert.True(perpRes.Side1Metrics.MaxTangentAngleDeg < 1e-8);
    }

    [Fact]
    public void ContinuityAnalyzer_AliasG2Metric_MatchesNormalizedFormulaInZeroToOne()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.10);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.10);

        // Exact G2 -> Alias G2 metric must be ~0.000.
        var exactG2 = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor
        });
        Assert.True(exactG2.Side1Metrics.MaxCurvatureAliasError < 1e-8);
        Assert.True(exactG2.Side2Metrics.MaxCurvatureAliasError < 1e-8);

        // G1-only on curved parents -> blend has non-matching curvature, Alias metric stays bounded in (0, 1].
        var g1Only = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G1,
            Side2Continuity = ContinuityOrder.G1,
            BlendControl = BlendControlMode.FormFactor
        });
        Assert.InRange(g1Only.Side1Metrics.MaxCurvatureAliasError, 0.01, 1.0);
    }

    [Fact]
    public void CustomVsr_DegreeElevationAndReduction_SmoothlyRemapsCvOffsetsAndPreservesG1G2()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(12, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(12, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);

        // Author manual CV offsets on a 5x5 (6x6 CVs) grid: Side 1 G1 row (j=1) & Side 2 G1 row (j=4).
        var offsets5x5 = new[]
        {
            new CvOffsetEntry(2, 1, DeltaCross: 0.9, DeltaEdge: 0.2, DeltaNormal: 0.0),
            new CvOffsetEntry(3, 4, DeltaCross: -0.8, DeltaEdge: -0.15, DeltaNormal: 0.0)
        };

        // 1. Elevate to 7x6 (8x7 CVs): offsets must spread evenly across new CVs and preserve Class-A G1/G2!
        var elevated = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            CustomCvGridUCount = 6,
            CustomCvGridVCount = 6,
            CustomCvOffsets = offsets5x5,
            ExplicitControl = true,
            UDegree = 7,
            VDegree = 6
        });

        Assert.Equal(8, elevated.Surface.UCount);
        Assert.Equal(7, elevated.Surface.VCount);
        Assert.True(elevated.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(elevated.Side1Metrics.MaxCurvatureAliasError < 0.02);
        Assert.True(elevated.Side2Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(elevated.Side2Metrics.MaxCurvatureAliasError < 0.02);

        // Verify Side 2 offset was smoothly elevated onto the new Side 2 rows (not dropped or mis-indexed).
        double movedS2 = Vec3.Distance(elevated.Surface.ControlPoints[4, 5], elevated.BaseControlPoints![4, 5]);
        Assert.True(movedS2 > 0.1, $"Expected elevated Side 2 CV movement > 0.1, got {movedS2:F4}");

        // 2. Reduce to 3x5 (4x6 CVs): least-squares remap keeps smooth distribution and Class-A G1/G2!
        var reduced = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            CustomCvGridUCount = 6,
            CustomCvGridVCount = 6,
            CustomCvOffsets = offsets5x5,
            ExplicitControl = true,
            UDegree = 3,
            VDegree = 5
        });

        Assert.Equal(4, reduced.Surface.UCount);
        Assert.Equal(6, reduced.Surface.VCount);
        Assert.True(reduced.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(reduced.Side1Metrics.MaxCurvatureAliasError < 0.02);
        Assert.True(reduced.Side2Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(reduced.Side2Metrics.MaxCurvatureAliasError < 0.02);
    }

    [Fact]
    public void EdgeAligner_CollinearAdjacentBoundaryEdge_FallsBackToDefaultIsoInsteadOfShootingSideways()
    {
        var baseSide1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0);

        // Simulate a split collinear boundary edge at Start (nearly parallel to X-axis) and a real 70 deg side edge at End.
        var side1 = new EdgeBoundaryInput
        {
            Samples = baseSide1.Samples,
            AdjacentStartTangent = new Vec3(0.999, 0.04, 0.0).UnitizeOrDefault(Vec3.XAxis),
            AdjacentEndTangent = new Vec3(-0.342, 0.940, 0.0).UnitizeOrDefault(Vec3.YAxis)
        };

        var dirs = EdgeAligner.ComputeDepartureDirections(side1, side2, EdgeAlignMode.Edge, EdgeAlignMode.Edge, Vec3.ZAxis);

        // Start collinear edge must fall back to Default (Iso = +Y), NOT shoot sideways at 75 deg!
        Assert.True(Vec3.AngleDegrees(dirs[0], Vec3.YAxis) < 1.0, $"Expected Start fallback to +Y, got {Vec3.AngleDegrees(dirs[0], Vec3.YAxis):F2} deg");
        // End real transverse edge (~20 deg from +Y) must still align accurately!
        Assert.True(Vec3.AngleDegrees(dirs[^1], side1.AdjacentEndTangent!.Value) < 1.0,
            $"Expected End to align to real transverse edge, got {Vec3.AngleDegrees(dirs[^1], side1.AdjacentEndTangent!.Value):F2} deg");
    }

    [Fact]
    public void CustomVsr_SmoothCustomCvNet_ReducesJaggednessWhilePreservingG1G2()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(12, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(12, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);

        var jaggedOffsets = new[]
        {
            new CvOffsetEntry(1, 1, DeltaCross: 1.0, DeltaEdge: 0.0, DeltaNormal: 0.0),
            new CvOffsetEntry(2, 1, DeltaCross: -0.8, DeltaEdge: 0.0, DeltaNormal: 0.0),
            new CvOffsetEntry(3, 1, DeltaCross: 1.0, DeltaEdge: 0.0, DeltaNormal: 0.0),
            new CvOffsetEntry(4, 1, DeltaCross: -0.8, DeltaEdge: 0.0, DeltaNormal: 0.0)
        };

        var p = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            CustomCvGridUCount = 6,
            CustomCvGridVCount = 6,
            CustomCvOffsets = jaggedOffsets,
            ExplicitControl = true,
            UDegree = 5,
            VDegree = 5
        };

        var before = SingleSpanBlendSolver.Solve(side1, side2, p);
        double jaggedEnergyBefore = ComputeRowBendingEnergy(before.Surface.ControlPoints, rowJ: 1);

        var smoothedOffsets = SingleSpanBlendSolver.SmoothCustomCvNet(side1, side2, p, before, relaxFactor: 0.5);
        var after = SingleSpanBlendSolver.Solve(side1, side2, p with { CustomCvOffsets = smoothedOffsets });
        double jaggedEnergyAfter = ComputeRowBendingEnergy(after.Surface.ControlPoints, rowJ: 1);

        Assert.True(jaggedEnergyAfter < jaggedEnergyBefore * 0.5,
            $"Expected SmoothCustomCvNet to reduce jagged energy by >50%: before={jaggedEnergyBefore:F3}, after={jaggedEnergyAfter:F3}");
        Assert.True(after.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(after.Side1Metrics.MaxCurvatureAliasError < 0.02);
        Assert.True(after.Side2Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(after.Side2Metrics.MaxCurvatureAliasError < 0.02);
    }

    [Fact]
    public void BSplineBasis_SplitSurfaceUAndBezierDecompose_PreservesExactGeometryAndMachineZeroSeamContinuity()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(18, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 12, 2), new Vec3(18, 12, -1), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05);

        var solved = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            SurfaceStructure = BlendSurfaceStructure.ExplicitMultiSpan,
            UDegree = 5,
            USpans = 3,
            VDegree = 5,
            VSpans = 1
        });

        // 1. Split at arbitrary interior fractions [0.3, 0.72] -> 3 patches matching original surface to < 1e-11.
        double[] fracs = [0.3, 0.72];
        var splitPatches = BSplineBasis.SplitSurfaceU(solved.Surface, fracs);
        Assert.Equal(3, splitPatches.Count);

        double[] bounds = [0.0, 0.3, 0.72, 1.0];
        double maxPosDiff = 0.0;
        for (int pIdx = 0; pIdx < splitPatches.Count; pIdx++)
        {
            for (int iu = 0; iu <= 6; iu++)
            {
                double uLocal = iu / 6.0;
                double uGlobal = bounds[pIdx] + (bounds[pIdx + 1] - bounds[pIdx]) * uLocal;
                for (int iv = 0; iv <= 6; iv++)
                {
                    double v = iv / 6.0;
                    BSplineBasis.EvaluateSurface(solved.Surface, uGlobal, v, out Vec3 pOrig, out _, out _, out _, out _, out _);
                    BSplineBasis.EvaluateSurface(splitPatches[pIdx], uLocal, v, out Vec3 pSub, out _, out _, out _, out _, out _);
                    maxPosDiff = System.Math.Max(maxPosDiff, Vec3.Distance(pOrig, pSub));
                }
            }
        }
        Assert.True(maxPosDiff < 1e-10, $"Expected exact SplitSurfaceU preservation (<1e-10), got {maxPosDiff:E3}");

        var splitSeamMetrics = MultiSurfaceBlendSolver.MeasureInterPatchContinuity(splitPatches);
        Assert.True(splitSeamMetrics.MaxPositionError < 1e-10, $"Seam G0: {splitSeamMetrics.MaxPositionError:E3}");
        Assert.True(splitSeamMetrics.MaxTangentAngleDeg < 1e-7, $"Seam G1: {splitSeamMetrics.MaxTangentAngleDeg:E3}");
        Assert.True(splitSeamMetrics.MaxCurvatureAliasError < 1e-6, $"Seam G2: {splitSeamMetrics.MaxCurvatureAliasError:E3}");

        // 2. Decompose into pure single-span Bezier patches -> 3 single-span patches with exact geometry.
        var bezierPatches = BSplineBasis.DecomposeSurfaceUToBezier(solved.Surface);
        Assert.Equal(3, bezierPatches.Count);
        foreach (var bp in bezierPatches)
            Assert.True(bp.IsSingleSpan, $"Expected single-span Bezier patch, got {bp.USpans}x{bp.VSpans}");

        var bezierSeamMetrics = MultiSurfaceBlendSolver.MeasureInterPatchContinuity(bezierPatches);
        Assert.True(bezierSeamMetrics.MaxPositionError < 1e-10);
        Assert.True(bezierSeamMetrics.MaxTangentAngleDeg < 1e-7);
        Assert.True(bezierSeamMetrics.MaxCurvatureAliasError < 1e-6);
    }

    [Fact]
    public void MultiSurfaceBlendSolver_MergeShortSplitStations_EliminatesSliversBelowShortEdgeTolerance()
    {
        // Replicate Autodesk Alias Short Edge Tolerance example:
        // Two parent breaks separated by 0.0179 mm on a 10 mm edge -> fraction delta = 0.00179.
        var raw = new[]
        {
            new MultiPatchStation(0.50000, 0.50000),
            new MultiPatchStation(0.50179, 0.50179)
        };

        // Short Edge Tolerance = 0.0100 < 0.0179 -> both breaks survive (3 patches).
        var kept = MultiSurfaceBlendSolver.MergeShortSplitStations(raw, side1Length: 10.0, side2Length: 10.0, shortEdgeTolerance: 0.0100);
        Assert.Equal(4, kept.Count);

        // Short Edge Tolerance = 0.0200 > 0.0179 -> tiny sliver is merged into one midpoint seam (2 patches)!
        var merged = MultiSurfaceBlendSolver.MergeShortSplitStations(raw, side1Length: 10.0, side2Length: 10.0, shortEdgeTolerance: 0.0200);
        Assert.Equal(3, merged.Count);
        Assert.InRange(merged[1].U1, 0.5008, 0.5010);
        Assert.InRange(merged[1].U2, 0.5008, 0.5010);
    }

    [Fact]
    public void MultiSurfaceBlendSolver_FreeAndAlignedInterior_ProducesJoinedPatchesWithClassAContinuity()
    {
        var fullS1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(20, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);
        var fullS2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(20, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);

        var stations = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(0.5, 0.5),
            new(1.0, 1.0)
        };

        // Case 1: Interior = Free + BezierSurfaces = true (U Spans = 2) -> pure single-span Bezier patches with machine-zero inter-patch G0/G1/G2.
        var freeParams = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            InteriorFlow = InteriorFlowMode.Free,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 2,
            VDegree = 5,
            VSpans = 1
        };

        var freeResult = MultiSurfaceBlendSolver.SolveMultiple(fullS1, fullS2, stations, perPatchInputs: null, freeParams);
        Assert.NotNull(freeResult.PatchSurfaces);
        Assert.Equal(2, freeResult.PatchSurfaces!.Count);
        Assert.All(freeResult.PatchSurfaces, p => Assert.True(p.IsSingleSpan));
        Assert.NotNull(freeResult.InterPatchMetrics);
        Assert.True(freeResult.InterPatchMetrics!.MaxPositionError < 1e-9);
        Assert.True(freeResult.InterPatchMetrics!.MaxTangentAngleDeg < 1e-6);
        Assert.True(freeResult.InterPatchMetrics!.MaxCurvatureAliasError < 1e-5);
        Assert.True(freeResult.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(freeResult.Side2Metrics.MaxTangentAngleDeg < 0.05);

        // Case 2: Interior = Default (Iso) with explicit per-patch inputs -> coupled seam G0/G1 + parent G2 preserved.
        var subInputs = new List<(EdgeBoundaryInput, EdgeBoundaryInput)>
        {
            (
                BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04),
                BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(10, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04)
            ),
            (
                BuildPlanarStraightEdge(new Vec3(10, 0, 0), new Vec3(20, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04),
                BuildPlanarStraightEdge(new Vec3(10, 12, 0), new Vec3(20, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04)
            )
        };

        var alignedResult = MultiSurfaceBlendSolver.SolveMultiple(
            fullS1, fullS2, stations, subInputs,
            freeParams with { InteriorFlow = InteriorFlowMode.Default });

        Assert.NotNull(alignedResult.PatchSurfaces);
        Assert.Equal(2, alignedResult.PatchSurfaces!.Count);
        Assert.NotNull(alignedResult.InterPatchMetrics);
        Assert.True(alignedResult.InterPatchMetrics!.MaxPositionError < 1e-6, $"Aligned seam G0: {alignedResult.InterPatchMetrics.MaxPositionError:E3}");
        Assert.True(alignedResult.InterPatchMetrics!.MaxTangentAngleDeg < 0.05, $"Aligned seam G1: {alignedResult.InterPatchMetrics.MaxTangentAngleDeg:F3}");
        Assert.True(alignedResult.Side1Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(alignedResult.Side2Metrics.MaxTangentAngleDeg < 0.05);

        // Case 3: Narrow sliver sub-patch (< 1% of total length) across all non-Free Interior modes must never fold or jump.
        var sliverStations = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(0.498, 0.498),
            new(0.502, 0.502),
            new(1.0, 1.0)
        };
        var sliverSubInputs = new List<(EdgeBoundaryInput, EdgeBoundaryInput)>
        {
            (
                BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(9.96, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04),
                BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(9.96, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04)
            ),
            (
                BuildPlanarStraightEdge(new Vec3(9.96, 0, 0), new Vec3(10.04, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04),
                BuildPlanarStraightEdge(new Vec3(9.96, 12, 0), new Vec3(10.04, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04)
            ),
            (
                BuildPlanarStraightEdge(new Vec3(10.04, 0, 0), new Vec3(20, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04),
                BuildPlanarStraightEdge(new Vec3(10.04, 12, 0), new Vec3(20, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04)
            )
        };

        foreach (var mode in new[] { InteriorFlowMode.Default, InteriorFlowMode.Perpendicular, InteriorFlowMode.Edge, InteriorFlowMode.Connect })
        {
            var res = MultiSurfaceBlendSolver.SolveMultiple(
                fullS1, fullS2, sliverStations, sliverSubInputs,
                freeParams with { InteriorFlow = mode });

            Assert.Equal(3, res.PatchSurfaces!.Count);
            Assert.True(res.Side1Metrics.MaxPositionError < 1e-4, $"{mode} S1 G0: {res.Side1Metrics.MaxPositionError:E3}");
            Assert.True(res.Side2Metrics.MaxPositionError < 1e-4, $"{mode} S2 G0: {res.Side2Metrics.MaxPositionError:E3}");
            Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 0.05, $"{mode} S1 G1: {res.Side1Metrics.MaxTangentAngleDeg:F3}");
            Assert.True(res.Side2Metrics.MaxTangentAngleDeg < 0.05, $"{mode} S2 G1: {res.Side2Metrics.MaxTangentAngleDeg:F3}");
            Assert.True(res.InterPatchMetrics!.MaxPositionError < 1e-6, $"{mode} Seam G0: {res.InterPatchMetrics.MaxPositionError:E3}");
            Assert.True(res.InterPatchMetrics!.MaxTangentAngleDeg < 0.05, $"{mode} Seam G1: {res.InterPatchMetrics.MaxTangentAngleDeg:F3}");
        }

        // Case 4: Tapered multi-patch blend with Proportional Crown uses global meanChord so adjacent patches match across the seam.
        var taperedFullS1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(20, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0);
        var taperedFullS2 = BuildPlanarStraightEdge(new Vec3(0, 8, 0), new Vec3(20, 16, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0);
        var taperedSubs = new List<(EdgeBoundaryInput, EdgeBoundaryInput)>
        {
            (
                BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0),
                BuildPlanarStraightEdge(new Vec3(0, 8, 0), new Vec3(10, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0)
            ),
            (
                BuildPlanarStraightEdge(new Vec3(10, 0, 0), new Vec3(20, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0),
                BuildPlanarStraightEdge(new Vec3(10, 12, 0), new Vec3(20, 16, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0)
            )
        };
        var crownRes = MultiSurfaceBlendSolver.SolveMultiple(
            taperedFullS1, taperedFullS2, stations, taperedSubs,
            freeParams with
            {
                InteriorFlow = InteriorFlowMode.Default,
                CrownMode = CrownMode.Proportional,
                Crown = 0.08
            });
        Assert.Equal(2, crownRes.PatchSurfaces!.Count);
        Assert.True(crownRes.InterPatchMetrics!.MaxPositionError < 1e-6, $"Tapered crown seam G0: {crownRes.InterPatchMetrics.MaxPositionError:E3}");
        Assert.True(crownRes.InterPatchMetrics!.MaxTangentAngleDeg < 0.1, $"Tapered crown seam G1: {crownRes.InterPatchMetrics.MaxTangentAngleDeg:F3}");
    }

    [Theory]
    [InlineData(2, 2)]
    [InlineData(2, 5)]
    [InlineData(3, 3)]
    [InlineData(5, 5)]
    [InlineData(9, 9)]
    public void LayeredExactG0_Degrees2To9_LocksRow0ExactlyInCustomVsrAndConnectFlow(int curveDegree, int targetUDegree)
    {
        // Build a curved non-rational degree-p Bezier boundary along X with strong Y/Z arch
        // (arc-length parameterization would strongly distort a degree-2/3 fit, whereas layered Exact G0 must hit 0).
        int count = curveDegree + 1;
        var row0S1 = new Vec3[count];
        var row0S2 = new Vec3[count];
        for (int i = 0; i < count; i++)
        {
            double t = (double)i / curveDegree;
            double arch = System.Math.Sin(t * System.Math.PI);
            // Non-uniform X spacing makes natural parameterization strongly different from arc-length.
            double x = 10.0 * (0.25 * t + 0.75 * t * t);
            row0S1[i] = new Vec3(x, 2.2 * arch, 1.5 * arch);
            row0S2[i] = new Vec3(x, 12.0 - 1.4 * arch, 0.8 * arch);
        }

        EdgeBoundaryInput BuildCurveSide(Vec3[] cps, Vec3 outwardCross)
        {
            var knots = BSplineBasis.CreateClampedUniformKnots(curveDegree, 1);
            const int n = 33;
            var samples = new EdgeSample[n];
            for (int s = 0; s < n; s++)
            {
                double u = (double)s / (n - 1);
                int span = BSplineBasis.FindSpan(cps.Length, curveDegree, knots, u);
                var basis = BSplineBasis.EvaluateBasisDerivatives(span, u, curveDegree, knots, 1);
                int iStart = span - curveDegree;
                Vec3 pt = Vec3.Zero;
                Vec3 du = Vec3.Zero;
                for (int k = 0; k <= curveDegree; k++)
                {
                    pt += cps[iStart + k] * basis[0, k];
                    du += cps[iStart + k] * basis[1, k];
                }

                Vec3 e1 = du.UnitizeOrDefault(Vec3.XAxis);
                Vec3 e2 = outwardCross;
                Vec3 nrm = Vec3.Cross(e1, e2).UnitizeOrDefault(Vec3.ZAxis);
                samples[s] = new EdgeSample(u, pt, e1, e2, nrm, 0.0, 0.0, -0.02, HasSurface: true, IsoCrossDirection: e2);
            }

            return new EdgeBoundaryInput
            {
                Samples = samples,
                ExactCurve = new ExactBoundaryCurve
                {
                    Degree = curveDegree,
                    Spans = 1,
                    IsUniform = true,
                    ControlPoints = cps
                }
            };
        }

        var side1 = BuildCurveSide(row0S1, Vec3.YAxis);
        var side2 = BuildCurveSide(row0S2, -Vec3.YAxis);

        // Test both Custom (VSR) mode and Connect Flow mode (neither uses full Exact G1/G2, both must lock Row0 to 0.000).
        foreach (var testParams in new[]
        {
            new BlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G2,
                BlendControl = BlendControlMode.Custom,
                ExplicitControl = true,
                UDegree = targetUDegree,
                VDegree = 5,
                UseExactCvToCv = true
            },
            new BlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G2,
                BlendControl = BlendControlMode.Shape,
                StartAlign = EdgeAlignMode.ConnectEnds,
                EndAlign = EdgeAlignMode.ConnectEnds,
                ExplicitControl = true,
                UDegree = targetUDegree,
                VDegree = 5,
                UseExactCvToCv = true
            }
        })
        {
            var res = SingleSpanBlendSolver.Solve(side1, side2, testParams);
            Assert.True(res.Side1Metrics.MaxPositionError < 1e-10,
                $"Deg {curveDegree}->{targetUDegree} ({testParams.BlendControl}/{testParams.StartAlign}) S1 G0={res.Side1Metrics.MaxPositionError:E3}");
            Assert.True(res.Side2Metrics.MaxPositionError < 1e-10,
                $"Deg {curveDegree}->{targetUDegree} ({testParams.BlendControl}/{testParams.StartAlign}) S2 G0={res.Side2Metrics.MaxPositionError:E3}");
        }
    }

    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(9)]
    public void ExactCvSubRange_Degrees2To9_DeCasteljauSubStripAchievesZeroG0G1G2(int degree)
    {
        // Construct a curved non-rational degree-(p x 2) parent surface strip, then apply exact De Casteljau
        // subdivision to extract the sub-range [0.18, 0.82] (mirroring RhinoEdgeSampler's NurbsSurface.Split).
        int count = degree + 1;
        var fullR0 = new Vec3[count];
        var fullR1 = new Vec3[count];
        var fullR2 = new Vec3[count];
        for (int i = 0; i < count; i++)
        {
            double t = (double)i / degree;
            double arch = System.Math.Sin(t * System.Math.PI);
            double x = 12.0 * (0.3 * t + 0.7 * t * t);
            fullR0[i] = new Vec3(x, 1.5 * arch, 1.2 * arch);
            fullR1[i] = new Vec3(x, 1.5 * arch - 2.0, 1.2 * arch - 0.15);
            fullR2[i] = new Vec3(x, 1.5 * arch - 4.0, 1.2 * arch - 0.55);
        }

        static Vec3[] SubdivideBezier(Vec3[] cps, double t0, double t1)
        {
            static Vec3[] SplitAt(Vec3[] pts, double t, bool keepRight)
            {
                int n = pts.Length;
                var work = (Vec3[])pts.Clone();
                var res = new Vec3[n];
                for (int r = 0; r < n; r++)
                {
                    res[r] = keepRight ? work[n - 1 - r] : work[0];
                    for (int i = 0; i < n - 1 - r; i++)
                        work[i] = work[i] * (1.0 - t) + work[i + 1] * t;
                }
                if (keepRight) Array.Reverse(res);
                return res;
            }

            var right = SplitAt(cps, t0, keepRight: true);
            double t1Rel = (t1 - t0) / (1.0 - t0);
            return SplitAt(right, t1Rel, keepRight: false);
        }

        var subR0 = SubdivideBezier(fullR0, 0.18, 0.82);
        var subR1 = SubdivideBezier(fullR1, 0.18, 0.82);
        var subR2 = SubdivideBezier(fullR2, 0.18, 0.82);

        // Cross degree 2 uniform Bezier: c11 = 2, c21 = -4, c22 = 2.
        var strip1 = new UntrimmedIsoStrip
        {
            AlongDegree = degree,
            AlongSpans = 1,
            IsAlongUniform = true,
            CrossC11 = 2.0,
            CrossC21 = -4.0,
            CrossC22 = 2.0,
            Row0 = subR0,
            Row1 = subR1,
            Row2 = subR2
        };

        var side2 = BuildPlanarStraightEdge(new Vec3(subR0[0].X, 12.0, 0.0), new Vec3(subR0[^1].X, 12.0, 0.0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.02);

        var uKnots = BSplineBasis.CreateClampedUniformKnots(degree, 1);
        int nSamples = side2.Samples.Length;
        var s1Samples = new EdgeSample[nSamples];
        for (int s = 0; s < nSamples; s++)
        {
            double u = (double)s / (nSamples - 1);
            int span = BSplineBasis.FindSpan(count, degree, uKnots, u);
            var b = BSplineBasis.EvaluateBasisDerivatives(span, u, degree, uKnots, 2);
            int i0 = span - degree;

            Vec3 p0 = Vec3.Zero, p1 = Vec3.Zero, p2 = Vec3.Zero;
            Vec3 du0 = Vec3.Zero, duu0 = Vec3.Zero, du1 = Vec3.Zero;
            for (int k = 0; k <= degree; k++)
            {
                p0 += subR0[i0 + k] * b[0, k];
                p1 += subR1[i0 + k] * b[0, k];
                p2 += subR2[i0 + k] * b[0, k];
                du0 += subR0[i0 + k] * b[1, k];
                du1 += subR1[i0 + k] * b[1, k];
                duu0 += subR0[i0 + k] * b[2, k];
            }

            // Parent cross derivatives pointing INWARD are A_w = 2*(p1-p0), A_ww = 2*(p2-2*p1+p0).
            // Outward cross derivative is -A_w.
            Vec3 su = du0;
            Vec3 sv = (p0 - p1) * 2.0; // outward
            Vec3 suv = (du0 - du1) * 2.0;
            Vec3 svv = (p2 - p1 * 2.0 + p0) * 2.0;
            Vec3 nrm = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 e1 = su.UnitizeOrDefault(Vec3.XAxis);
            Vec3 e2 = Vec3.Cross(nrm, e1).UnitizeOrDefault(Vec3.YAxis);

            double eDotE1 = Vec3.Dot(su, e1);
            double eDotE2 = Vec3.Dot(sv, e1);
            double fDotE2 = Vec3.Dot(sv, e2);
            double det = eDotE1 * fDotE2;
            double a = 1.0 / eDotE1;
            double bCoeff = -eDotE2 / det;
            double cCoeff = 1.0 / fDotE2;

            double L = Vec3.Dot(duu0, nrm);
            double M = Vec3.Dot(suv, nrm);
            double N = Vec3.Dot(svv, nrm);
            double kappaEE = L * a * a;
            double kappaEC = L * a * bCoeff + M * a * cCoeff;
            double kappaCC = L * bCoeff * bCoeff + 2.0 * M * bCoeff * cCoeff + N * cCoeff * cCoeff;
            Vec3 isoCross = sv.UnitizeOrDefault(e2);

            s1Samples[s] = new EdgeSample(u, p0, e1, e2, nrm, kappaEE, kappaEC, kappaCC, HasSurface: true, IsoCrossDirection: isoCross);
        }

        var side1 = new EdgeBoundaryInput { Samples = s1Samples, UntrimmedStrip = strip1 };

        var res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Shape,
            ExplicitControl = true,
            UDegree = degree,
            VDegree = 5,
            UseExactCvToCv = true
        });

        Assert.True(res.UsedExactCvSide1, $"Expected Exact CV on Side 1 for degree {degree} sub-range strip");
        Assert.True(res.Side1Metrics.MaxPositionError < 1e-10, $"Deg {degree} sub-range S1 G0={res.Side1Metrics.MaxPositionError:E3}");
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 1e-6, $"Deg {degree} sub-range S1 G1={res.Side1Metrics.MaxTangentAngleDeg:E3}");
        Assert.True(res.Side1Metrics.MaxCurvatureAliasError < 1e-6, $"Deg {degree} sub-range S1 G2={res.Side1Metrics.MaxCurvatureAliasError:E3}");
    }

    [Theory]
    [InlineData(ContinuityOrder.G1, ContinuityOrder.G0, 2, 2)]
    [InlineData(ContinuityOrder.G2, ContinuityOrder.G0, 3, 3)]
    [InlineData(ContinuityOrder.G2, ContinuityOrder.G2, 4, 3)]
    [InlineData(ContinuityOrder.G3, ContinuityOrder.G0, 3, 4)]
    [InlineData(ContinuityOrder.G3, ContinuityOrder.G3, 4, 4)]
    [InlineData(ContinuityOrder.G3, ContinuityOrder.G3, 5, 4)]
    public void MinimumVDegree_MultiSpanV_PreventsDegreeAtOrBelowMaxContinuity(
        ContinuityOrder c1, ContinuityOrder c2, int vSpans, int expectedMinVDegree)
    {
        var p = new BlendParameters
        {
            Side1Continuity = c1,
            Side2Continuity = c2,
            ExplicitControl = true,
            SurfaceStructure = BlendSurfaceStructure.ExplicitMultiSpan,
            VSpans = vSpans
        };

        int minDeg = p.MinimumVDegree(side1HasSurface: true, side2HasSurface: true);
        int maxC = System.Math.Max((int)c1, (int)c2);
        Assert.True(minDeg > maxC, $"Multi-span V (spans={vSpans}) must enforce VDegree > max(c1,c2)={maxC}, got {minDeg}");
        Assert.Equal(expectedMinVDegree, minDeg);

        // Also verify solving with an under-specified VDegree=2 raises EffectiveVDegree safely with no collapse to origin.
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 20, 0), new Vec3(10, 20, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);

        var res = SingleSpanBlendSolver.Solve(side1, side2, p with { VDegree = 2 });
        Assert.Equal(expectedMinVDegree, res.EffectiveVDegree);
        Assert.Equal(vSpans, res.EffectiveVSpans);

        for (int i = 0; i < res.Surface.UCount; i++)
        {
            for (int j = 0; j < res.Surface.VCount; j++)
            {
                Vec3 cp = res.Surface.ControlPoints[i, j];
                Assert.True(cp.IsFinite, $"Non-finite CV at [{i},{j}]");
                Assert.True(cp.Y >= 9.9 && cp.Y <= 20.1, $"CV collapsed/escaped Y bounds at [{i},{j}]: {cp}");
            }
        }
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(1.0)]
    [InlineData(1.8)]
    public void MultiSpanV_FormFactorG2AndG3_UsesExactB21WithoutFolding(double ff)
    {
        // 1. Differential curved cylindrical parents with VSpans = 2 (where b21 != -2 * b22).
        var diffS1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(12, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.08);
        var diffS2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(12, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.06);

        var diffG2 = SingleSpanBlendSolver.Solve(diffS1, diffS2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            ExplicitControl = true,
            SurfaceStructure = BlendSurfaceStructure.ExplicitMultiSpan,
            UDegree = 3,
            USpans = 1,
            VDegree = 5,
            VSpans = 2
        });

        Assert.Equal(2, diffG2.Surface.VSpans);
        Assert.True(diffG2.Side1Metrics.MaxPositionError < 1e-10);
        Assert.True(diffG2.Side1Metrics.MaxTangentAngleDeg < 1e-7);
        Assert.True(diffG2.Side1Metrics.MaxCurvatureAbsoluteError < 1e-7);
        Assert.True(diffG2.Side2Metrics.MaxCurvatureAbsoluteError < 1e-7);

        for (int i = 0; i < diffG2.Surface.UCount; i++)
        {
            for (int j = 0; j < diffG2.Surface.VCount - 1; j++)
            {
                Assert.True(diffG2.Surface.ControlPoints[i, j].Y < diffG2.Surface.ControlPoints[i, j + 1].Y,
                    $"Differential G2 VSpans=2 (FF={ff}) folded at col {i}, row {j}->{j + 1}");
            }
        }

        // 2. Exact CV-to-CV cubic cross-profile parents with G3+G3, FormFactor, and VSpans = 2.
        var cps1 = new Vec3[4, 4];
        var cps2 = new Vec3[4, 4];
        for (int i = 0; i < 4; i++)
        {
            double x = i * 4.0;
            for (int j = 0; j < 4; j++)
            {
                cps1[i, j] = new Vec3(x, -2.0 * j, -0.08 * j * j - 0.02 * j * j * j);
                cps2[i, j] = new Vec3(x, 12.0 + 2.0 * j, -0.06 * j * j + 0.015 * j * j * j);
            }
        }

        var exactS1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 3, wDeg: 3);
        var exactS2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 3, wDeg: 3);

        var exactG3 = SingleSpanBlendSolver.Solve(exactS1, exactS2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = ff,
            ExplicitControl = true,
            SurfaceStructure = BlendSurfaceStructure.ExplicitMultiSpan,
            UDegree = 3,
            USpans = 1,
            VDegree = 7,
            VSpans = 2,
            UseExactCvToCv = true
        });

        Assert.Equal(2, exactG3.Surface.VSpans);
        Assert.True(exactG3.UsedExactCvSide1 && exactG3.UsedExactCvSide2);
        Assert.True(exactG3.Side1Metrics.MaxPositionError < 1e-12);
        Assert.True(exactG3.Side1Metrics.MaxTangentAngleDeg < 1e-9);
        Assert.True(exactG3.Side1Metrics.MaxCurvatureAbsoluteError < 1e-9);
        Assert.True(exactG3.Side1Metrics.MaxCurvatureRateError < 1e-7, $"S1 G3={exactG3.Side1Metrics.MaxCurvatureRateError:E3}");
        Assert.True(exactG3.Side2Metrics.MaxPositionError < 1e-12);
        Assert.True(exactG3.Side2Metrics.MaxTangentAngleDeg < 1e-9);
        Assert.True(exactG3.Side2Metrics.MaxCurvatureAbsoluteError < 1e-9);
        Assert.True(exactG3.Side2Metrics.MaxCurvatureRateError < 1e-7, $"S2 G3={exactG3.Side2Metrics.MaxCurvatureRateError:E3}");

        for (int i = 0; i < exactG3.Surface.UCount; i++)
        {
            for (int j = 0; j < exactG3.Surface.VCount - 1; j++)
            {
                Assert.True(exactG3.Surface.ControlPoints[i, j].Y < exactG3.Surface.ControlPoints[i, j + 1].Y,
                    $"Exact G3 VSpans=2 (FF={ff}) folded at col {i}, row {j}->{j + 1}: {exactG3.Surface.ControlPoints[i, j].Y:F3} >= {exactG3.Surface.ControlPoints[i, j + 1].Y:F3}");
            }
        }
    }

    [Fact]
    public void FairingWeight_CurvedNonExactBoundaries_PreservesRow0G0AndClassAG1G2()
    {
        // Curved boundaries without ExactCurve/UntrimmedStrip force differential least-squares fitting.
        var side1 = BuildCurvedCubicEdge(yOffset: 0.0, zOffset: 0.0, archHeight: 2.2, crossOutward: Vec3.YAxis, kappaCC: -0.08);
        var side2 = BuildCurvedCubicEdge(yOffset: 12.0, zOffset: 0.4, archHeight: 1.6, crossOutward: -Vec3.YAxis, kappaCC: -0.06);

        var baseParams = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1,
            FairingWeight = 0.0
        };

        var unfaired = SingleSpanBlendSolver.Solve(side1, side2, baseParams);
        var faired = SingleSpanBlendSolver.Solve(side1, side2, baseParams with { FairingWeight = 0.05 });

        Assert.False(faired.UsedExactCvSide1);
        Assert.False(faired.UsedExactCvSide2);

        // Row 0 and Row last must stay pinned to the unfaired G0 boundary fit (zero shrinkage toward chord).
        int lastV = faired.Surface.VCount - 1;
        for (int i = 0; i < faired.Surface.UCount; i++)
        {
            Assert.True(Vec3.Distance(unfaired.Surface.ControlPoints[i, 0], faired.Surface.ControlPoints[i, 0]) < 1e-12,
                $"Fairing altered G0 Row 0 at uIndex={i}");
            Assert.True(Vec3.Distance(unfaired.Surface.ControlPoints[i, lastV], faired.Surface.ControlPoints[i, lastV]) < 1e-12,
                $"Fairing altered G0 Row last at uIndex={i}");
        }

        // G0, G1, and G2 must all stay tightly within Class-A tolerances on both sides.
        Assert.True(faired.Side1Metrics.MaxPositionError < 1e-6, $"S1 G0={faired.Side1Metrics.MaxPositionError:E3}");
        Assert.True(faired.Side1Metrics.MaxTangentAngleDeg < 0.05, $"S1 G1={faired.Side1Metrics.MaxTangentAngleDeg:F4}");
        Assert.True(faired.Side1Metrics.MaxCurvatureAliasError < 0.02, $"S1 G2={faired.Side1Metrics.MaxCurvatureAliasError:F4}");

        Assert.True(faired.Side2Metrics.MaxPositionError < 1e-6, $"S2 G0={faired.Side2Metrics.MaxPositionError:E3}");
        Assert.True(faired.Side2Metrics.MaxTangentAngleDeg < 0.05, $"S2 G1={faired.Side2Metrics.MaxTangentAngleDeg:F4}");
        Assert.True(faired.Side2Metrics.MaxCurvatureAliasError < 0.02, $"S2 G2={faired.Side2Metrics.MaxCurvatureAliasError:F4}");
    }

    [Theory]
    [InlineData(1, 0.25, -1.0)]
    [InlineData(1, 2.0, -1.0)]
    [InlineData(1, 2.0, 1.0)]
    [InlineData(2, 1.8, -0.95)]
    [InlineData(2, 2.0, 1.0)]
    public void Crown_AsymmetricG3G0AndMultiSpanV_RemainsBoundedAndNeverFoldsPastFixedRows(
        int vSpans, double crownShape, double crownPosition)
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: 0.0);

        const double crownHeight = 1.5;
        var res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = true,
            SurfaceStructure = vSpans > 1 ? BlendSurfaceStructure.ExplicitMultiSpan : BlendSurfaceStructure.SingleSpanBezier,
            UDegree = 3,
            USpans = 1,
            VDegree = 7,
            VSpans = vSpans,
            CrownMode = CrownMode.Absolute,
            Crown = crownHeight,
            CrownShape = crownShape,
            CrownPosition = crownPosition
        });

        // Side 1 fixes rows 0..3; Side 2 fixes row last. Free rows are 4 .. last-1.
        int lastV = res.Surface.VCount - 1;
        Assert.True(lastV > 4, "Expected at least one free interior row.");

        // normFactor is clamped to <= 6.0, so CV Z must remain cleanly bounded without exploding.
        double maxAllowedZ = crownHeight * 6.0 + 2.0;
        for (int i = 0; i < res.Surface.UCount; i++)
        {
            double fixedLeftY = res.Surface.ControlPoints[i, 3].Y;
            double fixedRightY = res.Surface.ControlPoints[i, lastV].Y;

            for (int j = 4; j < lastV; j++)
            {
                Vec3 cp = res.Surface.ControlPoints[i, j];
                Assert.True(cp.IsFinite);
                Assert.True(System.Math.Abs(cp.Z) <= maxAllowedZ,
                    $"Unbounded Crown lift at [{i},{j}]: Z={cp.Z:F3} (maxAllowed={maxAllowedZ:F3})");
                Assert.True(cp.Y > fixedLeftY && cp.Y < fixedRightY,
                    $"Free Crown CV [{i},{j}] folded past fixed anchors: Y={cp.Y:F3} outside ({fixedLeftY:F3}, {fixedRightY:F3})");
            }
        }

        Assert.True(res.Side1Metrics.MaxPositionError < 1e-10);
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 1e-7);
        Assert.True(res.Side1Metrics.MaxCurvatureAbsoluteError < 1e-7);
        Assert.True(res.Side1Metrics.MaxCurvatureRateError < 1e-6);
        Assert.True(res.Side2Metrics.MaxPositionError < 1e-10);
    }

    [Fact]
    public void Crown_AutoG3G3_AllocatesFreeInteriorCvsAtDegree9AndLiftsCenter()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(10, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);

        var pOff = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G3,
            Side2Continuity = ContinuityOrder.G3,
            ExplicitControl = false,
            CrownMode = CrownMode.Off
        };

        var pCrown = pOff with
        {
            CrownMode = CrownMode.Absolute,
            Crown = 2.0,
            CrownShape = 1.6,
            CrownPosition = 0.5
        };

        Assert.Equal(7, pOff.MinimumVDegree(true, true));
        Assert.Equal(9, pCrown.MinimumVDegree(true, true));

        var flatRes = SingleSpanBlendSolver.Solve(side1, side2, pOff);
        var crownRes = SingleSpanBlendSolver.Solve(side1, side2, pCrown);

        Assert.Equal(9, crownRes.EffectiveVDegree);
        Assert.Equal(10, crownRes.Surface.VCount); // Rows 0..3 fixed (S1), rows 4..5 free, rows 6..9 fixed (S2)

        BSplineBasis.EvaluateSurface(flatRes.Surface, 0.5, 0.5, out var pFlat, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(crownRes.Surface, 0.5, 0.5, out var pMid, out _, out _, out _, out _, out _);
        Assert.True(pMid.Z > pFlat.Z + 1.0, $"Expected Auto G3+G3 Crown lift: flat={pFlat.Z:F3}, crown={pMid.Z:F3}");

        // Interior free rows 4..5 must remain strictly between fixed anchor rows 3 and 6.
        for (int i = 0; i < crownRes.Surface.UCount; i++)
        {
            double yLeft = crownRes.Surface.ControlPoints[i, 3].Y;
            double yRight = crownRes.Surface.ControlPoints[i, 6].Y;
            Assert.True(crownRes.Surface.ControlPoints[i, 4].Y > yLeft && crownRes.Surface.ControlPoints[i, 4].Y < yRight);
            Assert.True(crownRes.Surface.ControlPoints[i, 5].Y > yLeft && crownRes.Surface.ControlPoints[i, 5].Y < yRight);
        }

        Assert.True(crownRes.Side1Metrics.MaxPositionError < 1e-10);
        Assert.True(crownRes.Side1Metrics.MaxTangentAngleDeg < 1e-7);
        Assert.True(crownRes.Side1Metrics.MaxCurvatureAbsoluteError < 1e-7);
        Assert.True(crownRes.Side1Metrics.MaxCurvatureRateError < 1e-6);
        Assert.True(crownRes.Side2Metrics.MaxCurvatureRateError < 1e-6);
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(double.NegativeInfinity)]
    public void DenseLinearSolver_RejectsNaNAndInfinityInSolveAndSolveMultiRhs(double badValue)
    {
        // Bad entry on the diagonal (col 0, row 0).
        double[,] badDiag =
        {
            { badValue, 1.0 },
            { 1.0, 2.0 }
        };
        double[] rhs = [1.0, 2.0];
        double[,] multiRhs =
        {
            { 1.0, 3.0 },
            { 2.0, 4.0 }
        };

        Assert.Throws<InvalidOperationException>(() => DenseLinearSolver.Solve(badDiag, rhs));
        Assert.Throws<InvalidOperationException>(() => DenseLinearSolver.SolveMultiRhs(badDiag, multiRhs));

        // Bad entry below the diagonal (row 1, col 0) during pivot search.
        double[,] badOffDiag =
        {
            { 2.0, 1.0 },
            { badValue, 3.0 }
        };

        Assert.Throws<InvalidOperationException>(() => DenseLinearSolver.Solve(badOffDiag, rhs));
        Assert.Throws<InvalidOperationException>(() => DenseLinearSolver.SolveMultiRhs(badOffDiag, multiRhs));
    }

    [Fact]
    public void ContinuityAnalyzer_Detects180DegreeBackwardFoldAndGuardsEmptySamples()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 10, 0), new Vec3(10, 10, 0), -Vec3.YAxis, Vec3.ZAxis);

        // Build a flat Z=0 Bezier surface whose Row 1 steps BACKWARD to Y=-2.5 (180 deg opposite CrossTangent=+Y)
        // and whose Row 2 steps BACKWARD past Side 2 to Y=12.5 (180 deg opposite CrossTangent=-Y).
        var cps = new Vec3[2, 4];
        for (int i = 0; i < 2; i++)
        {
            double x = i * 10.0;
            cps[i, 0] = new Vec3(x, 0.0, 0.0);
            cps[i, 1] = new Vec3(x, -2.5, 0.0);
            cps[i, 2] = new Vec3(x, 12.5, 0.0);
            cps[i, 3] = new Vec3(x, 10.0, 0.0);
        }

        var foldedSurface = new BSplineSurfaceData
        {
            UDegree = 1,
            VDegree = 3,
            UKnots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            VKnots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            ControlPoints = cps
        };

        var (m1, m2) = ContinuityAnalyzer.Analyze(foldedSurface, side1.Samples, side2.Samples);
        Assert.True(m1.MaxTangentAngleDeg > 90.0, $"Expected Side 1 backward fold > 90 deg, got {m1.MaxTangentAngleDeg:F2}");
        Assert.True(m2.MaxTangentAngleDeg > 90.0, $"Expected Side 2 backward fold > 90 deg, got {m2.MaxTangentAngleDeg:F2}");
        Assert.Equal(180.0, m1.MaxTangentAngleDeg, precision: 6);
        Assert.Equal(180.0, m2.MaxTangentAngleDeg, precision: 6);

        // Empty sample arrays must return clean zeroed metrics without throwing IndexOutOfRangeException.
        var (empty1, empty2) = ContinuityAnalyzer.Analyze(foldedSurface, Array.Empty<EdgeSample>(), Array.Empty<EdgeSample>());
        Assert.Equal(0.0, empty1.MaxPositionError);
        Assert.Equal(0.0, empty1.MaxTangentAngleDeg);
        Assert.Equal(0.0, empty2.MaxPositionError);
        Assert.Equal(0.0, empty2.MaxTangentAngleDeg);
    }

    [Fact]
    public void SmoothCustomCvNet_ZeroManualEdits_ProducesZeroOffsetsAndPreservesCrownAndFormFactor()
    {
        var side1 = BuildCurvedCubicEdge(yOffset: 0.0, zOffset: 0.0, archHeight: 2.0, crossOutward: Vec3.YAxis, kappaCC: -0.06);
        var side2 = BuildCurvedCubicEdge(yOffset: 12.0, zOffset: 0.5, archHeight: 1.5, crossOutward: -Vec3.YAxis, kappaCC: -0.05);

        var p = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            UnifiedFormFactor = 1.6,
            CrownMode = CrownMode.Absolute,
            Crown = 2.5,
            CrownShape = 1.4,
            ExplicitControl = true,
            UDegree = 5,
            VDegree = 7,
            CustomCvOffsets = null
        };

        var before = SingleSpanBlendSolver.Solve(side1, side2, p);
        BSplineBasis.EvaluateSurface(before.Surface, 0.5, 0.5, out var midBefore, out _, out _, out _, out _, out _);
        Assert.True(midBefore.Z > 3.5, $"Expected strong arch + crown height before smoothing, got Z={midBefore.Z:F3}");

        var smoothedOffsets = SingleSpanBlendSolver.SmoothCustomCvNet(side1, side2, p, before, relaxFactor: 0.6);
        Assert.Empty(smoothedOffsets);

        var after = SingleSpanBlendSolver.Solve(side1, side2, p with { CustomCvOffsets = smoothedOffsets });
        for (int i = 0; i < before.Surface.UCount; i++)
        {
            for (int j = 0; j < before.Surface.VCount; j++)
            {
                double diff = Vec3.Distance(before.Surface.ControlPoints[i, j], after.Surface.ControlPoints[i, j]);
                Assert.True(diff < 1e-12, $"Unedited CV [{i},{j}] drifted by {diff:E3} after SmoothCustomCvNet");
            }
        }
    }

    [Fact]
    public void MultiSurfaceBlendSolver_PathBCustomVsr_MapsAnglesScalesSmoothlyAndPreservesParentG1G2()
    {
        var fullS1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(30, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.06);
        var fullS2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(30, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05);

        var stations = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(1.0 / 3.0, 1.0 / 3.0),
            new(2.0 / 3.0, 2.0 / 3.0),
            new(1.0, 1.0)
        };

        var subInputs = new List<(EdgeBoundaryInput, EdgeBoundaryInput)>
        {
            (
                BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(10, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.06),
                BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(10, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05)
            ),
            (
                BuildPlanarStraightEdge(new Vec3(10, 0, 0), new Vec3(20, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.06),
                BuildPlanarStraightEdge(new Vec3(10, 12, 0), new Vec3(20, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05)
            ),
            (
                BuildPlanarStraightEdge(new Vec3(20, 0, 0), new Vec3(30, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.06),
                BuildPlanarStraightEdge(new Vec3(20, 12, 0), new Vec3(30, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05)
            )
        };

        var parameters = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.MultipleSurfaces,
            InteriorFlow = InteriorFlowMode.Default,
            BlendControl = BlendControlMode.Custom,
            UnifiedFormFactor = 1.0,
            CustomSide1StartAngleDeg = 20.0,
            CustomSide1EndAngleDeg = -16.0,
            CustomSide2StartAngleDeg = -12.0,
            CustomSide2EndAngleDeg = 18.0,
            CustomSide1StartScale = 1.5,
            CustomSide1MidScale = 0.7,
            CustomSide1EndScale = 1.3,
            CustomSide2StartScale = 0.8,
            CustomSide2MidScale = 1.4,
            CustomSide2EndScale = 0.9,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        };

        var result = MultiSurfaceBlendSolver.SolveMultiple(fullS1, fullS2, stations, subInputs, parameters);

        Assert.NotNull(result.PatchSurfaces);
        Assert.Equal(3, result.PatchSurfaces!.Count);
        Assert.NotNull(result.InterPatchMetrics);

        // Smooth inter-patch seams with zero sawtooth jump.
        Assert.True(result.InterPatchMetrics!.MaxPositionError < 1e-6, $"Seam G0={result.InterPatchMetrics.MaxPositionError:E3}");
        Assert.True(result.InterPatchMetrics!.MaxTangentAngleDeg < 0.1, $"Seam G1={result.InterPatchMetrics.MaxTangentAngleDeg:F4}");

        // Verify global scale profile mapped smoothly across patches (Start arm > interior seam arm, matching 1.5 -> 0.7 -> 1.3).
        var p0 = result.PatchSurfaces[0];
        var p1 = result.PatchSurfaces[1];
        var p2 = result.PatchSurfaces[2];

        double s1StartArm = Vec3.Distance(p0.ControlPoints[0, 0], p0.ControlPoints[0, 1]);
        double s1Seam0LeftArm = Vec3.Distance(p0.ControlPoints[p0.UCount - 1, 0], p0.ControlPoints[p0.UCount - 1, 1]);
        double s1Seam0RightArm = Vec3.Distance(p1.ControlPoints[0, 0], p1.ControlPoints[0, 1]);
        double s1EndArm = Vec3.Distance(p2.ControlPoints[p2.UCount - 1, 0], p2.ControlPoints[p2.UCount - 1, 1]);

        Assert.Equal(s1Seam0LeftArm, s1Seam0RightArm, precision: 6);
        Assert.True(s1StartArm > s1Seam0LeftArm * 1.2,
            $"Expected mapped Side 1 Start scale (1.5) > seam scale (~0.8): start={s1StartArm:F3}, seam={s1Seam0LeftArm:F3}");
        Assert.True(s1EndArm > s1Seam0LeftArm * 1.1,
            $"Expected mapped Side 1 End scale (1.3) > seam scale: end={s1EndArm:F3}, seam={s1Seam0LeftArm:F3}");

        // Verify Side 1 Start corner angle follows global +20 deg (not overwritten) and End follows -16 deg.
        Vec3 s1StartDep = (p0.ControlPoints[0, 1] - p0.ControlPoints[0, 0]).UnitizeOrDefault(Vec3.YAxis);
        double startDeg = System.Math.Atan2(s1StartDep.X, s1StartDep.Y) * (180.0 / System.Math.PI);
        Assert.Equal(20.0, startDeg, precision: 1);

        Vec3 s1EndDep = (p2.ControlPoints[p2.UCount - 1, 1] - p2.ControlPoints[p2.UCount - 1, 0]).UnitizeOrDefault(Vec3.YAxis);
        double endDeg = System.Math.Atan2(s1EndDep.X, s1EndDep.Y) * (180.0 / System.Math.PI);
        Assert.Equal(-16.0, endDeg, precision: 1);

        // Parent G0/G1/G2 continuity must remain Class-A across all coupled patches.
        Assert.True(result.Side1Metrics.MaxPositionError < 1e-6, $"S1 G0={result.Side1Metrics.MaxPositionError:E3}");
        Assert.True(result.Side1Metrics.MaxTangentAngleDeg < 0.05, $"S1 G1={result.Side1Metrics.MaxTangentAngleDeg:F4}");
        Assert.True(result.Side1Metrics.MaxCurvatureAliasError < 0.02, $"S1 G2={result.Side1Metrics.MaxCurvatureAliasError:F4}");
        Assert.True(result.Side2Metrics.MaxPositionError < 1e-6, $"S2 G0={result.Side2Metrics.MaxPositionError:E3}");
        Assert.True(result.Side2Metrics.MaxTangentAngleDeg < 0.05, $"S2 G1={result.Side2Metrics.MaxTangentAngleDeg:F4}");
        Assert.True(result.Side2Metrics.MaxCurvatureAliasError < 0.02, $"S2 G2={result.Side2Metrics.MaxCurvatureAliasError:F4}");
    }

    [Fact]
    public void BSplineBasis_SplitSurfaceU_NearExistingKnotSnapsWithoutDegenerateSlivers()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(18, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.04);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 12, 1), new Vec3(18, 12, -1), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.05);

        // 3 uniform spans along U -> interior knots at 1/3 and 2/3.
        var solved = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            SurfaceStructure = BlendSurfaceStructure.ExplicitMultiSpan,
            UDegree = 3,
            USpans = 3,
            VDegree = 5,
            VSpans = 1
        });

        // Request splits within 5e-6 of existing interior knots 1/3 and 2/3.
        double[] nearKnotSplits = [1.0 / 3.0 + 5e-6, 2.0 / 3.0 - 4e-6];
        var patches = BSplineBasis.SplitSurfaceU(solved.Surface, nearKnotSplits);

        // Snapping must yield exactly 3 clean single-span patches with zero microscopic slivers.
        Assert.Equal(3, patches.Count);
        foreach (var patch in patches)
        {
            Assert.True(patch.IsSingleSpan, $"Expected snapped single-span patch, got {patch.USpans}x{patch.VSpans}");
            double patchWidth = Vec3.Distance(patch.ControlPoints[0, 0], patch.ControlPoints[patch.UCount - 1, 0]);
            Assert.True(patchWidth > 5.0, $"Degenerate sliver patch detected with width {patchWidth:E3}");
        }

        // Verify exact geometric preservation and machine-zero seam continuity.
        double[] snappedBounds = [0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0];
        double maxPosDiff = 0.0;
        for (int pIdx = 0; pIdx < patches.Count; pIdx++)
        {
            for (int iu = 0; iu <= 5; iu++)
            {
                double uLocal = iu / 5.0;
                double uGlobal = snappedBounds[pIdx] + (snappedBounds[pIdx + 1] - snappedBounds[pIdx]) * uLocal;
                BSplineBasis.EvaluateSurface(solved.Surface, uGlobal, 0.5, out Vec3 pOrig, out _, out _, out _, out _, out _);
                BSplineBasis.EvaluateSurface(patches[pIdx], uLocal, 0.5, out Vec3 pSub, out _, out _, out _, out _, out _);
                maxPosDiff = System.Math.Max(maxPosDiff, Vec3.Distance(pOrig, pSub));
            }
        }
        Assert.True(maxPosDiff < 1e-10, $"Expected exact geometry after near-knot snap, got diff={maxPosDiff:E3}");

        var seamMetrics = MultiSurfaceBlendSolver.MeasureInterPatchContinuity(patches);
        Assert.True(seamMetrics.MaxPositionError < 1e-10);
        Assert.True(seamMetrics.MaxTangentAngleDeg < 1e-7);
        Assert.True(seamMetrics.MaxCurvatureAliasError < 1e-6);
    }

    [Fact]
    public void EdgeAligner_SingleEndDefaultWithOppositePerpendicular_FollowsLocalParentIsoSmoothlyNearDefaultEnd()
    {
        // Construct a boundary whose local parent iso angle varies nonlinearly along U:
        // theta_iso(u) = 30 deg at u=0, peaks/bows to +42 deg at u=0.25, +24 deg at u=0.5, +12 deg at u=1.0.
        const int count = 17;
        var s1Samples = new EdgeSample[count];
        var s2Samples = new EdgeSample[count];
        static double LocalIsoDeg(double u) => 30.0 - 18.0 * u + 22.0 * System.Math.Sin(System.Math.PI * u);

        for (int i = 0; i < count; i++)
        {
            double u = (double)i / (count - 1);
            double rad = LocalIsoDeg(u) * (System.Math.PI / 180.0);
            Vec3 iso1 = new(System.Math.Sin(rad), System.Math.Cos(rad), 0.0);
            s1Samples[i] = new EdgeSample(u, new Vec3(u * 10.0, 0.0, 0.0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true, 0.0, iso1);
            s2Samples[i] = new EdgeSample(u, new Vec3(u * 10.0, 10.0, 0.0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true, 0.0, -Vec3.YAxis);
        }

        // Attach minimal mock UntrimmedStrip so EdgeAligner treats this synthetic parent boundary as a true untrimmed edge.
        var mockStrip1 = new UntrimmedIsoStrip
        {
            AlongDegree = 1,
            AlongSpans = 1,
            IsAlongUniform = true,
            Row0 = new[] { new Vec3(0, 0, 0), new Vec3(10, 0, 0) },
            Row1 = new[] { new Vec3(0, -1, 0), new Vec3(10, -1, 0) },
            CrossC11 = 1.0,
            CrossC21 = 0.0,
            CrossC22 = 0.0
        };
        var side1 = new EdgeBoundaryInput { Samples = s1Samples, UntrimmedStrip = mockStrip1 };
        var side2 = new EdgeBoundaryInput { Samples = s2Samples };

        var dirs = EdgeAligner.ComputeDepartureDirections(
            side1, side2,
            startAlign: EdgeAlignMode.Default,
            endAlign: EdgeAlignMode.Perpendicular,
            projectPlaneNormal: Vec3.ZAxis);

        double endIsoDeg = LocalIsoDeg(1.0);
        for (int i = 0; i < count; i++)
        {
            double u = (double)i / (count - 1);
            double actualDeg = System.Math.Atan2(dirs[i].X, dirs[i].Y) * (180.0 / System.Math.PI);
            // Smooth delta formulation: localIso(u) + (1 - u) * 0 + u * (0 - endIsoDeg).
            double expectedDeg = LocalIsoDeg(u) - u * endIsoDeg;
            Assert.Equal(expectedDeg, actualDeg, precision: 5);
        }

        // Near Start (u = 0.25), direction tracks the local curved parent iso (around +38 deg),
        // rather than ignoring iso variation with a naive linear ramp from +30 deg to 0 deg (+22.5 deg).
        int idxQuarter = count / 4;
        double quarterDeg = System.Math.Atan2(dirs[idxQuarter].X, dirs[idxQuarter].Y) * (180.0 / System.Math.PI);
        Assert.True(quarterDeg > 35.0, $"Expected u=0.25 to track local parent iso (>35 deg), got {quarterDeg:F2} deg");
    }

    [Theory]
    [InlineData(BlendControlMode.Shape, ContinuityOrder.G1)]
    [InlineData(BlendControlMode.Shape, ContinuityOrder.G2)]
    [InlineData(BlendControlMode.Shape, ContinuityOrder.G3)]
    [InlineData(BlendControlMode.FormFactor, ContinuityOrder.G1)]
    [InlineData(BlendControlMode.FormFactor, ContinuityOrder.G2)]
    [InlineData(BlendControlMode.FormFactor, ContinuityOrder.G3)]
    public void ExactCv_FlipCrossDirection_ReversesDeparture180WithZeroG0G1G2G3(
        BlendControlMode controlMode,
        ContinuityOrder continuity)
    {
        // Curved non-rational degree-(3 x 3) parent strip lying at y <= 0 whose cross-derivative A_w
        // moves into -Y (with quadratic/cubic curvature along W).
        const int uDeg = 3;
        const int vCrossDeg = 3;
        int uCount = uDeg + 1;
        var row0 = new Vec3[uCount];
        var row1 = new Vec3[uCount];
        var row2 = new Vec3[uCount];
        var row3 = new Vec3[uCount];

        for (int i = 0; i < uCount; i++)
        {
            double t = (double)i / uDeg;
            double x = i * 4.0;
            double zArch = 0.8 * System.Math.Sin(t * System.Math.PI);
            row0[i] = new Vec3(x, 0.0, zArch);
            row1[i] = new Vec3(x, -2.0, zArch - 0.12);
            row2[i] = new Vec3(x, -4.0, zArch - 0.52);
            row3[i] = new Vec3(x, -6.0, zArch - 1.25);
        }

        var crossKnots = BSplineBasis.CreateClampedUniformKnots(vCrossDeg, 1);
        BSplineBasis.EvaluateStartDerivativeCoefficients(
            vCrossDeg + 1, vCrossDeg, crossKnots,
            out double c11, out double c21, out double c22,
            out double c31, out double c32, out double c33);

        var flippedStrip1 = new UntrimmedIsoStrip
        {
            AlongDegree = uDeg,
            AlongSpans = 1,
            IsAlongUniform = true,
            CrossC11 = c11,
            CrossC21 = c21,
            CrossC22 = c22,
            CrossC31 = c31,
            CrossC32 = c32,
            CrossC33 = c33,
            Row0 = row0,
            Row1 = row1,
            Row2 = row2,
            Row3 = row3,
            FlipCrossDirection = true
        };

        var side2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(12, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.02);
        int nSamples = side2.Samples.Length;
        var s1Samples = new EdgeSample[nSamples];
        var uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, 1);

        Span<double> bu = stackalloc double[3 * (uDeg + 1)];
        for (int s = 0; s < nSamples; s++)
        {
            double u = (double)s / (nSamples - 1);
            int span = BSplineBasis.FindSpan(uCount, uDeg, uKnots, u);
            int stride = uDeg + 1;
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, uDeg, uKnots, 2, bu);
            int i0 = span - uDeg;

            Vec3 a0 = Vec3.Zero, a1 = Vec3.Zero, a2 = Vec3.Zero, a3 = Vec3.Zero;
            Vec3 a0u = Vec3.Zero, a1u = Vec3.Zero, a0uu = Vec3.Zero;
            for (int k = 0; k <= uDeg; k++)
            {
                double b0 = bu[k];
                double b1 = bu[stride + k];
                double b2 = bu[2 * stride + k];
                a0 += row0[i0 + k] * b0;
                a1 += row1[i0 + k] * b0;
                a2 += row2[i0 + k] * b0;
                a3 += row3[i0 + k] * b0;
                a0u += row0[i0 + k] * b1;
                a1u += row1[i0 + k] * b1;
                a0uu += row0[i0 + k] * b2;
            }

            Vec3 d1 = a1 - a0;
            Vec3 d2 = a2 - a0;
            Vec3 d3 = a3 - a0;
            Vec3 aw = d1 * c11;
            Vec3 aww = d1 * c21 + d2 * c22;
            Vec3 awww = d1 * c31 + d2 * c32 + d3 * c33;
            Vec3 auw = (a1u - a0u) * c11;

            // Physical outward (-Y) normal requires Su = +X, Sv_out = -aw = +Y -> n = Su x (-aw) = +Z.
            Vec3 su = a0u;
            Vec3 svPhysOut = -aw;
            Vec3 nrm = Vec3.Cross(su, svPhysOut).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 e1 = su.UnitizeOrDefault(Vec3.XAxis);

            // Reversed cross-tangent points along +aw (180 degrees opposite to svPhysOut).
            Vec3 svFlipped = aw;
            Vec3 isoDirFlipped = svFlipped.ProjectOntoPlane(nrm).UnitizeOrDefault(-Vec3.YAxis);
            Vec3 e2Flipped = Vec3.Cross(nrm, e1).UnitizeOrDefault(-Vec3.YAxis);
            if (Vec3.Dot(e2Flipped, isoDirFlipped) < 0.0)
                e2Flipped = -e2Flipped;

            // Second fundamental form in orthonormal (e1, e2Flipped) and exact curvature rate along +aw (moving into parent).
            double eDotE1 = Vec3.Dot(su, e1);
            double eDotE2 = Vec3.Dot(svFlipped, e1);
            double fDotE2 = Vec3.Dot(svFlipped, e2Flipped);
            double det = eDotE1 * fDotE2;
            double a = 1.0 / eDotE1;
            double bCoeff = -eDotE2 / det;
            double cCoeff = 1.0 / fDotE2;

            double L = Vec3.Dot(a0uu, nrm);
            double M = Vec3.Dot(auw, nrm);
            double N = Vec3.Dot(aww, nrm);
            double kappaEE = L * a * a;
            double kappaEC = L * a * bCoeff + M * a * cCoeff;
            double kappaCC = L * bCoeff * bCoeff + 2.0 * M * bCoeff * cCoeff + N * cCoeff * cCoeff;

            double awLenSq = aw.LengthSquared;
            double awLen = System.Math.Sqrt(awLenSq);
            double awLenCube = awLenSq * awLen;
            double kappaW = Vec3.Dot(aww, nrm) / awLenSq;
            double dKappaDsFlipped = (Vec3.Dot(awww, nrm) - 3.0 * kappaW * Vec3.Dot(aw, aww)) / awLenCube;

            s1Samples[s] = new EdgeSample(
                u, a0, e1, e2Flipped, nrm, kappaEE, kappaEC, kappaCC,
                HasSurface: true, CrossCurvatureRate: dKappaDsFlipped, IsoCrossDirection: isoDirFlipped);
        }

        var side1 = new EdgeBoundaryInput { Samples = s1Samples, UntrimmedStrip = flippedStrip1 };

        // Baseline unflipped direction points toward +Y; flipped Exact CV departure must point toward -Y!
        var res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = continuity,
            Side2Continuity = continuity,
            BlendControl = controlMode,
            ExplicitControl = true,
            UDegree = 3,
            VDegree = 7,
            FlipSide1Tangent = true,
            UseExactCvToCv = true
        });

        Assert.True(res.UsedExactCvSide1, $"Expected Exact CV on flipped Side 1 ({controlMode}, {continuity})");

        Vec3 depMid = (res.Surface.ControlPoints[1, 1] - res.Surface.ControlPoints[1, 0]).UnitizeOrDefault(Vec3.Zero);
        double dotWithFlipped = Vec3.Dot(depMid, -Vec3.YAxis);
        Assert.True(dotWithFlipped > 0.98, $"Expected 180-deg reversed departure along -Y, got dep=({depMid.X:F3},{depMid.Y:F3},{depMid.Z:F3})");

        double midChord = Vec3.Distance(res.Surface.ControlPoints[1, 0], res.Surface.ControlPoints[1, res.Surface.VCount - 1]);
        double hull1Len = Vec3.Distance(res.Surface.ControlPoints[1, 0], res.Surface.ControlPoints[1, 1]);
        Assert.True(hull1Len >= 0.08 * midChord, $"Flipped S1 boundary hull collapsed: {hull1Len:F4} vs chord {midChord:F4}");

        Assert.True(res.Side1Metrics.MaxPositionError < 1e-10, $"Flipped S1 G0={res.Side1Metrics.MaxPositionError:E3}");
        if (continuity >= ContinuityOrder.G1)
            Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 1e-6, $"Flipped S1 G1={res.Side1Metrics.MaxTangentAngleDeg:E3}");
        if (continuity >= ContinuityOrder.G2)
            Assert.True(res.Side1Metrics.MaxCurvatureAliasError < 1e-6, $"Flipped S1 G2={res.Side1Metrics.MaxCurvatureAliasError:E3}");
        if (continuity >= ContinuityOrder.G3)
            Assert.True(res.Side1Metrics.MaxCurvatureRateError < 1e-4, $"Flipped S1 G3={res.Side1Metrics.MaxCurvatureRateError:E3}");
    }

    [Fact]
    public void ExactCv_DualSide_FormFactor_FlipSide2Tangent_DoesNotCollapseHullsAndStaysSmooth()
    {
        // Reproduces user screenshot: two arched 2x2 parents, G2-G2, FormFactor, FlipSide2Tangent = true.
        // Slight angle tilt makes cDotV slightly negative while dir1 and flipped dir2 point nearly the same way.
        var cps1 = new Vec3[3, 3];
        var cps2 = new Vec3[3, 3];
        double[] xVals = { 0.0, 5.0, 10.0 };
        Vec3 dir1 = new Vec3(0.0, 0.96, 0.28).UnitizeOrDefault(Vec3.YAxis);
        // Unflipped S2 outward would point -Y (toward S1), tilted slightly in Z so flipped S2 points +Y with small angle diff to dir1.
        Vec3 unflippedS2Out = new Vec3(0.0, -0.94, -0.34).UnitizeOrDefault(-Vec3.YAxis);

        for (int i = 0; i < 3; i++)
        {
            double zArch = i == 1 ? 1.2 : 0.0;
            Vec3 p1 = new Vec3(xVals[i], 0.0, zArch);
            Vec3 p2 = new Vec3(xVals[i], 10.0, zArch - 2.0);
            for (int j = 0; j < 3; j++)
            {
                cps1[i, j] = p1 - dir1 * (2.5 * j) - Vec3.ZAxis * (0.08 * j * j);
                cps2[i, j] = p2 - unflippedS2Out * (2.5 * j) - Vec3.ZAxis * (0.08 * j * j);
            }
        }

        var side1 = BuildUntrimmedBezierParentBoundary(cps1, uDeg: 2, wDeg: 2, flipTangent: false);
        var side2 = BuildUntrimmedBezierParentBoundary(cps2, uDeg: 2, wDeg: 2, flipTangent: true);

        foreach (bool useExact in new[] { true, false })
        {
            var res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G2,
                BlendControl = BlendControlMode.FormFactor,
                UnifiedFormFactor = 1.0,
                ExplicitControl = false,
                FlipSide2Tangent = true,
                UseExactCvToCv = useExact
            });

            if (useExact)
                Assert.True(res.UsedExactCvSide1 && res.UsedExactCvSide2);

            double g1Tol = useExact ? 1e-6 : 0.05;
            double g2Tol = useExact ? 1e-5 : 1e-3;
            Assert.True(res.Side1Metrics.MaxPositionError < 1e-10, $"useExact={useExact} S1 G0={res.Side1Metrics.MaxPositionError:E3}");
            Assert.True(res.Side1Metrics.MaxTangentAngleDeg < g1Tol, $"useExact={useExact} S1 G1={res.Side1Metrics.MaxTangentAngleDeg:E3}");
            Assert.True(res.Side1Metrics.MaxCurvatureAliasError < g2Tol, $"useExact={useExact} S1 G2={res.Side1Metrics.MaxCurvatureAliasError:E3}");

            Assert.True(res.Side2Metrics.MaxPositionError < 1e-10, $"useExact={useExact} S2 G0={res.Side2Metrics.MaxPositionError:E3}");
            Assert.True(res.Side2Metrics.MaxTangentAngleDeg < g1Tol, $"useExact={useExact} S2 G1={res.Side2Metrics.MaxTangentAngleDeg:E3}");
            Assert.True(res.Side2Metrics.MaxCurvatureAliasError < g2Tol, $"useExact={useExact} S2 G2={res.Side2Metrics.MaxCurvatureAliasError:E3}");

            int lastV = res.Surface.VCount - 1;
            Vec3 dep1 = (res.Surface.ControlPoints[1, 1] - res.Surface.ControlPoints[1, 0]).UnitizeOrDefault(Vec3.Zero);
            Vec3 dep2 = (res.Surface.ControlPoints[1, lastV - 1] - res.Surface.ControlPoints[1, lastV]).UnitizeOrDefault(Vec3.Zero);
            Assert.True(Vec3.Dot(dep2, dir1) > 0.85, $"Expected flipped S2 departure in same general +Y direction as S1, dot={Vec3.Dot(dep2, dir1):F3}");
            Assert.True(Vec3.Dot(dep1, dir1) > 0.99);

            double chord = Vec3.Distance(res.Surface.ControlPoints[1, 0], res.Surface.ControlPoints[1, lastV]);
            double h1 = Vec3.Distance(res.Surface.ControlPoints[1, 0], res.Surface.ControlPoints[1, 1]);
            double h2 = Vec3.Distance(res.Surface.ControlPoints[1, lastV], res.Surface.ControlPoints[1, lastV - 1]);
            Assert.InRange(h1, 0.14 * chord, 0.30 * chord);
            Assert.InRange(h2, 0.14 * chord, 0.30 * chord);

            double prevH1 = double.MaxValue;
            double prevH2 = double.MaxValue;
            Vec3 prevMid = default;
            for (int step = 1; step <= 20; step++)
            {
                double ff = step * 0.10;
                var sweepRes = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
                {
                    Side1Continuity = ContinuityOrder.G2,
                    Side2Continuity = ContinuityOrder.G2,
                    BlendControl = BlendControlMode.FormFactor,
                    UnifiedFormFactor = ff,
                    ExplicitControl = false,
                    FlipSide2Tangent = true,
                    UseExactCvToCv = useExact
                });

                double sh1 = Vec3.Distance(sweepRes.Surface.ControlPoints[1, 0], sweepRes.Surface.ControlPoints[1, 1]);
                double sh2 = Vec3.Distance(sweepRes.Surface.ControlPoints[1, lastV], sweepRes.Surface.ControlPoints[1, lastV - 1]);
                Assert.True(sh1 >= 0.08 * chord, $"FF={ff:F2} useExact={useExact} S1 hull collapsed: {sh1:F4}");
                Assert.True(sh2 >= 0.08 * chord, $"FF={ff:F2} useExact={useExact} S2 hull collapsed: {sh2:F4}");
                Assert.True(sh1 <= prevH1 + 1e-4, $"FF={ff:F2} non-monotone S1 hull: {prevH1:F4} -> {sh1:F4}");
                Assert.True(sh2 <= prevH2 + 1e-4, $"FF={ff:F2} non-monotone S2 hull: {prevH2:F4} -> {sh2:F4}");

                Vec3 midPt = sweepRes.Surface.ControlPoints[1, 2];
                if (step > 1)
                {
                    double jump = Vec3.Distance(prevMid, midPt);
                    Assert.True(jump < 1.5, $"FF={ff:F2} jump detected: {jump:F4}");
                }

                prevH1 = sh1;
                prevH2 = sh2;
                prevMid = midPt;
            }
        }
    }

    private static double ComputeRowBendingEnergy(Vec3[,] cps, int rowJ)
    {
        double e = 0.0;
        for (int i = 1; i < cps.GetLength(0) - 1; i++)
        {
            Vec3 d2 = cps[i - 1, rowJ] - cps[i, rowJ] * 2.0 + cps[i + 1, rowJ];
            e += d2.LengthSquared;
        }
        return e;
    }

    [Fact]
    public void CustomVsr_OppositeParentNormals_InteriorNormalAxisRemainsPerpendicularToSurface()
    {
        var side1 = BuildPlanarStraightEdge(new Vec3(0, 0, 0), new Vec3(14, 0, 0), Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.02);
        var side2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(14, 12, 0), -Vec3.YAxis, -Vec3.ZAxis, kappaCC: 0.02);

        var baseParams = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            UnifiedFormFactor = 1.0,
            ExplicitControl = true,
            UDegree = 7,
            VDegree = 7
        };

        var baseRes = SingleSpanBlendSolver.Solve(side1, side2, baseParams);
        SingleSpanBlendSolver.GetCvHullAxes(
            side1, side2, baseRes.Surface, baseParams,
            uIdx: 4, vIdx: 3,
            out Vec3 vHull, out Vec3 uHull, out Vec3 nHull, out bool isLocked);

        Assert.False(isLocked);
        Assert.True(System.Math.Abs(Vec3.Dot(nHull, vHull)) < 1e-6, $"nHull not perpendicular to vHull: dot={Vec3.Dot(nHull, vHull):E3}");
        Assert.True(System.Math.Abs(Vec3.Dot(nHull, uHull)) < 1e-6, $"nHull not perpendicular to uHull: dot={Vec3.Dot(nHull, uHull):E3}");
        Assert.True(System.Math.Abs(nHull.Z) > 0.90, $"Expected vertical surface normal axis, got n=({nHull.X:F3},{nHull.Y:F3},{nHull.Z:F3})");

        // Multi-CV local-normal drag (+1.0 along DeltaNormal across 3 adjacent interior CVs) must lift all 3 cleanly!
        SingleSpanBlendSolver.GetCvLocalFrame(
            side1, side2, baseRes.Surface, baseParams,
            uIdx: 4, vIdx: 3,
            out _, out _, out Vec3 localFrameN, out _);
        double signZ = localFrameN.Z >= 0.0 ? 1.0 : -1.0;

        var multiOffsets = new[]
        {
            new CvOffsetEntry(2, 3, 0.0, 0.0, signZ * 1.0),
            new CvOffsetEntry(3, 3, 0.0, 0.0, signZ * 1.0),
            new CvOffsetEntry(4, 3, 0.0, 0.0, signZ * 1.0)
        };

        var liftedRes = SingleSpanBlendSolver.Solve(side1, side2, baseParams with
        {
            CustomCvGridUCount = baseRes.Surface.UCount,
            CustomCvGridVCount = baseRes.Surface.VCount,
            CustomCvOffsets = multiOffsets
        });

        for (int i = 2; i <= 4; i++)
        {
            double dz = liftedRes.Surface.ControlPoints[i, 3].Z - baseRes.Surface.ControlPoints[i, 3].Z;
            Assert.True(dz > 0.85, $"Expected CV[{i},3] to lift cleanly along +Z, got dz={dz:F3}");
        }
    }

    private static EdgeBoundaryInput BuildWavyCurveEdge(double yPos, Vec3 crossOut, int sampleCount = 97)
    {
        var samples = new EdgeSample[sampleCount];
        for (int i = 0; i < sampleCount; i++)
        {
            double u = (double)i / (sampleCount - 1);
            double x = 30.0 * u;
            double z = 1.8 * System.Math.Sin(3.0 * System.Math.PI * u);
            double dz = 1.8 * 3.0 * System.Math.PI * System.Math.Cos(3.0 * System.Math.PI * u);
            double ddz = -1.8 * 9.0 * System.Math.PI * System.Math.PI * System.Math.Sin(3.0 * System.Math.PI * u);

            var r1 = new Vec3(30.0, 0.0, dz);
            var r2 = new Vec3(0.0, 0.0, ddz);
            Vec3 e1 = r1.UnitizeOrDefault(Vec3.XAxis);
            Vec3 nrm = Vec3.Cross(e1, crossOut).UnitizeOrDefault(Vec3.ZAxis);
            double kappaEE = Vec3.Dot(r2, nrm) / System.Math.Max(r1.LengthSquared, 1e-12);

            samples[i] = new EdgeSample(
                u, new Vec3(x, yPos, z), e1, crossOut.UnitizeOrDefault(Vec3.YAxis), nrm,
                kappaEE, 0.0, 0.0, HasSurface: true);
        }

        return new EdgeBoundaryInput { Samples = samples };
    }

    [Fact]
    public void AutoRefinement_ExplicitOff_RefinesUSpansToMeetModelPositionTolerance()
    {
        var side1 = BuildWavyCurveEdge(yPos: 0.0, Vec3.YAxis, sampleCount: 97);
        var side2 = BuildWavyCurveEdge(yPos: 12.0, -Vec3.YAxis, sampleCount: 97);

        var singleSpanRes = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        }, positionTolerance: 0.001);
        Assert.True(singleSpanRes.Side1Metrics.MaxPositionError > 0.001);

        var autoRes = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            ExplicitControl = false
        }, positionTolerance: 0.001);

        Assert.True(autoRes.EffectiveUSpans > 1 && autoRes.EffectiveUSpans <= SingleSpanBlendSolver.MaxExplicitSpans,
            $"Expected refined U-spans in (1, 32], got {autoRes.EffectiveUSpans}");
        Assert.True(autoRes.Side1Metrics.MaxPositionError <= 0.001,
            $"Expected auto-refined G0 <= 0.001, got {autoRes.Side1Metrics.MaxPositionError:E3}");
        Assert.True(autoRes.Side2Metrics.MaxPositionError <= 0.001,
            $"Expected auto-refined S2 G0 <= 0.001, got {autoRes.Side2Metrics.MaxPositionError:E3}");

        var explicit24Res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 24,
            VDegree = 5,
            VSpans = 1
        }, positionTolerance: 0.001);

        Assert.Equal(24, explicit24Res.EffectiveUSpans);
        Assert.True(explicit24Res.Side1Metrics.MaxPositionError <= 0.001);
    }

    [Fact]
    public void MultiSurface_ExplicitOff_WithoutBezier_ProducesToleranceCompliantMultiSpanPatches()
    {
        var fullS1 = BuildWavyCurveEdge(yPos: 0.0, Vec3.YAxis, sampleCount: 97);
        var fullS2 = BuildWavyCurveEdge(yPos: 12.0, -Vec3.YAxis, sampleCount: 97);
        var stations = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(0.5, 0.5),
            new(1.0, 1.0)
        };

        var multiNoBezier = MultiSurfaceBlendSolver.SolveMultiple(fullS1, fullS2, stations, perPatchInputs: null, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = false,
            InteriorFlow = InteriorFlowMode.Free,
            ExplicitControl = false
        }, positionTolerance: 0.001);

        Assert.NotNull(multiNoBezier.PatchSurfaces);
        Assert.Equal(2, multiNoBezier.PatchSurfaces!.Count);
        int totalUSpans = 0;
        foreach (var patch in multiNoBezier.PatchSurfaces)
            totalUSpans += patch.USpans;
        Assert.True(totalUSpans > 2, $"Expected auto-refined multi-span patches (>2 total U-spans), got {totalUSpans}");
        Assert.True(multiNoBezier.Side1Metrics.MaxPositionError <= 0.001,
            $"Expected Multi-Span S1 G0 <= 0.001, got {multiNoBezier.Side1Metrics.MaxPositionError:E3}");

        var multiBezier = MultiSurfaceBlendSolver.SolveMultiple(fullS1, fullS2, stations, perPatchInputs: null, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            InteriorFlow = InteriorFlowMode.Free,
            ExplicitControl = false
        }, positionTolerance: 0.001);

        Assert.NotNull(multiBezier.PatchSurfaces);
        Assert.All(multiBezier.PatchSurfaces!, p => Assert.True(p.IsSingleSpan));
        Assert.True(multiBezier.PatchSurfaces!.Count >= 2 && multiBezier.PatchSurfaces!.Count <= totalUSpans,
            $"Expected native Mode R5 C2 Bezier ({multiBezier.PatchSurfaces!.Count}) to use <= simple-knot spans ({totalUSpans}).");
        Assert.True(multiBezier.Side1Metrics.MaxPositionError <= 0.001,
            $"Expected Bezier decomposed S1 G0 <= 0.001, got {multiBezier.Side1Metrics.MaxPositionError:E3}");
    }

    [Fact]
    public void MultiSurface_PathB_FlipSide1Tangent_MaintainsConsistentDepartureAndZeroBowtieAtSeam()
    {
        // Reproduces multi-segment FormFactor + FlipSide1Tangent with aligned sub-patch inputs.
        static EdgeBoundaryInput BuildFlipSide1Seg(double x0, double x1, int sampleCount = 33)
        {
            var s = BuildPlanarStraightEdge(
                new Vec3(x0, 0, 0), new Vec3(x1, 0, 0),
                crossOutward: -Vec3.YAxis, surfaceNormal: Vec3.ZAxis, kappaCC: -0.02, sampleCount: sampleCount);
            var flippedSamples = new EdgeSample[s.Samples.Length];
            for (int i = 0; i < s.Samples.Length; i++)
            {
                // Keep CrossTangent consistently reversed (-Y) with negated EC/rate just like FlipSide1Tangent.
                flippedSamples[i] = s.Samples[i];
            }
            return new EdgeBoundaryInput { Samples = flippedSamples };
        }

        var fullS1 = BuildFlipSide1Seg(0, 20, 33);
        var fullS2 = BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(20, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.02, sampleCount: 33);

        var stations = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(0.5, 0.5),
            new(1.0, 1.0)
        };

        var perPatch = new List<(EdgeBoundaryInput, EdgeBoundaryInput)>
        {
            (
                BuildFlipSide1Seg(0, 10, 25),
                BuildPlanarStraightEdge(new Vec3(0, 12, 0), new Vec3(10, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.02, sampleCount: 25)
            ),
            (
                BuildFlipSide1Seg(10, 20, 25),
                BuildPlanarStraightEdge(new Vec3(10, 12, 0), new Vec3(20, 12, 0), -Vec3.YAxis, Vec3.ZAxis, kappaCC: -0.02, sampleCount: 25)
            )
        };

        var res = MultiSurfaceBlendSolver.SolveMultiple(fullS1, fullS2, stations, perPatch, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = 1.0,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            InteriorFlow = InteriorFlowMode.Default,
            ExplicitControl = true,
            UDegree = 6,
            VDegree = 5,
            FlipSide1Tangent = true
        });

        Assert.NotNull(res.PatchSurfaces);
        Assert.Equal(2, res.PatchSurfaces!.Count);
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 0.1, $"Expected consistent flipped S1 G1 < 0.1, got {res.Side1Metrics.MaxTangentAngleDeg:F3}");
        Assert.True(res.Side2Metrics.MaxTangentAngleDeg < 0.1, $"Expected S2 G1 < 0.1, got {res.Side2Metrics.MaxTangentAngleDeg:F3}");
        Assert.NotNull(res.InterPatchMetrics);
        Assert.True(res.InterPatchMetrics!.MaxPositionError < 1e-6);
        Assert.True(res.InterPatchMetrics!.MaxTangentAngleDeg < 1.0);

        foreach (var patch in res.PatchSurfaces)
        {
            // Verify Side 1 departure points toward -Y everywhere (zero 180-deg flip or bowtie at seam).
            for (int i = 0; i < patch.UCount; i++)
            {
                Vec3 dep = (patch.ControlPoints[i, 1] - patch.ControlPoints[i, 0]).UnitizeOrDefault(Vec3.Zero);
                Assert.True(Vec3.Dot(dep, -Vec3.YAxis) > 0.90, $"Patch CV[{i},1] flipped unexpectedly: dep.Y={dep.Y:F3}");
            }
        }
    }

    [Theory]
    [InlineData(2, 2, 2)]
    [InlineData(3, 3, 3)]
    [InlineData(2, 4, 4)]
    [InlineData(6, 3, 6)]
    public void AutoDegree_CurveToCurve_UsesHighestCurveDegreeInsteadOfForcingDegree5(int deg1, int deg2, int expectedUDeg)
    {
        static EdgeBoundaryInput BuildFreeCurve(int deg, double yOffset, double zArch)
        {
            int count = deg + 1;
            var cps = new Vec3[count];
            for (int i = 0; i < count; i++)
            {
                double t = (double)i / deg;
                cps[i] = new Vec3(t * 10.0, yOffset, zArch * System.Math.Sin(t * System.Math.PI));
            }

            var knots = BSplineBasis.CreateClampedUniformKnots(deg, 1);
            const int nSamples = 33;
            var samples = new EdgeSample[nSamples];
            Span<double> bu = stackalloc double[2 * (deg + 1)];
            for (int s = 0; s < nSamples; s++)
            {
                double u = (double)s / (nSamples - 1);
                int span = BSplineBasis.FindSpan(count, deg, knots, u);
                BSplineBasis.EvaluateBasisDerivativesInto(span, u, deg, knots, 1, bu);
                int i0 = span - deg;
                Vec3 p = Vec3.Zero, pu = Vec3.Zero;
                for (int k = 0; k <= deg; k++)
                {
                    p += cps[i0 + k] * bu[k];
                    pu += cps[i0 + k] * bu[(deg + 1) + k];
                }
                samples[s] = new EdgeSample(u, p, pu.UnitizeOrDefault(Vec3.XAxis), Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, HasSurface: false);
            }

            return new EdgeBoundaryInput
            {
                Samples = samples,
                ExactCurve = new ExactBoundaryCurve { Degree = deg, Spans = 1, IsUniform = true, ControlPoints = cps }
            };
        }

        var side1 = BuildFreeCurve(deg1, 0.0, 0.8);
        var side2 = BuildFreeCurve(deg2, 10.0, -0.5);

        var res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = false
        });

        Assert.Equal(expectedUDeg, res.EffectiveUDegree);
        Assert.Equal(1, res.EffectiveUSpans);
        Assert.Equal(1, res.EffectiveVDegree);
        Assert.True(res.Side1Metrics.MaxPositionError < 1e-6, $"S1 G0={res.Side1Metrics.MaxPositionError:E3}");
        Assert.True(res.Side2Metrics.MaxPositionError < 1e-6, $"S2 G0={res.Side2Metrics.MaxPositionError:E3}");
    }

    [Theory]
    [InlineData(3, 2, 3)]
    [InlineData(3, 3, 3)]
    [InlineData(3, 6, 6)]
    public void AutoDegree_SurfaceToCurve_UsesHighestDegreeAcrossSurfaceAndCurve(int srfDeg, int crvDeg, int expectedUDeg)
    {
        var srfCps = new Vec3[srfDeg + 1, 3];
        for (int i = 0; i <= srfDeg; i++)
        {
            double t = (double)i / srfDeg;
            double z = 0.6 * System.Math.Sin(t * System.Math.PI);
            for (int j = 0; j < 3; j++)
                srfCps[i, j] = new Vec3(t * 10.0, -2.0 * j, z - 0.05 * j * j);
        }
        var side1 = BuildUntrimmedBezierParentBoundary(srfCps, uDeg: srfDeg, wDeg: 2, flipTangent: false);

        var crvCps = new Vec3[crvDeg + 1];
        for (int i = 0; i <= crvDeg; i++)
        {
            double t = (double)i / crvDeg;
            crvCps[i] = new Vec3(t * 10.0, 10.0, -0.4 * System.Math.Sin(t * System.Math.PI));
        }
        var crvKnots = BSplineBasis.CreateClampedUniformKnots(crvDeg, 1);
        int nSamples = side1.Samples.Length;
        var crvSamples = new EdgeSample[nSamples];
        Span<double> bu = stackalloc double[2 * (crvDeg + 1)];
        for (int s = 0; s < nSamples; s++)
        {
            double u = (double)s / (nSamples - 1);
            int span = BSplineBasis.FindSpan(crvDeg + 1, crvDeg, crvKnots, u);
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, crvDeg, crvKnots, 1, bu);
            int i0 = span - crvDeg;
            Vec3 p = Vec3.Zero, pu = Vec3.Zero;
            for (int k = 0; k <= crvDeg; k++)
            {
                p += crvCps[i0 + k] * bu[k];
                pu += crvCps[i0 + k] * bu[(crvDeg + 1) + k];
            }
            crvSamples[s] = new EdgeSample(u, p, pu.UnitizeOrDefault(Vec3.XAxis), -Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, HasSurface: false);
        }
        var side2 = new EdgeBoundaryInput
        {
            Samples = crvSamples,
            ExactCurve = new ExactBoundaryCurve { Degree = crvDeg, Spans = 1, IsUniform = true, ControlPoints = crvCps }
        };

        var res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G0,
            ExplicitControl = false
        });

        Assert.Equal(expectedUDeg, res.EffectiveUDegree);
        Assert.Equal(1, res.EffectiveUSpans);
        Assert.Equal(3, res.EffectiveVDegree);
        Assert.True(res.Side1Metrics.MaxPositionError < 1e-6, $"S1 G0={res.Side1Metrics.MaxPositionError:E3}");
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg < 0.05, $"S1 G1={res.Side1Metrics.MaxTangentAngleDeg:F4}");
        Assert.True(res.Side1Metrics.MaxCurvatureAliasError < 0.01, $"S1 G2={res.Side1Metrics.MaxCurvatureAliasError:F4}");
        Assert.True(res.Side2Metrics.MaxPositionError < 1e-6, $"S2 G0={res.Side2Metrics.MaxPositionError:E3}");
    }

    [Fact]
    public void Crown_G0WithSteepOpposingCosWalls_LiftsStrictlyPerpendicularToBlendPlane()
    {
        // Reproduces user screenshot: two edges/COS curves anchored on steep angled walls (32 deg and 70 deg,
        // with opposing wall normals across the gap) blended at G0-G0 with Absolute Crown.
        const int n = 33;
        var s1Samples = new EdgeSample[n];
        var s2Samples = new EdgeSample[n];
        Vec3 wallN1 = new Vec3(0.0, 0.53, 0.85).UnitizeOrDefault(Vec3.ZAxis);
        Vec3 wallN2 = new Vec3(0.0, 0.94, -0.34).UnitizeOrDefault(Vec3.YAxis);

        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            s1Samples[i] = new EdgeSample(u, new Vec3(u * 20.0, 0.0, 0.0), Vec3.XAxis, Vec3.YAxis, wallN1, 0, 0, 0, HasSurface: true);
            s2Samples[i] = new EdgeSample(u, new Vec3(u * 20.0, 10.0, 0.0), Vec3.XAxis, -Vec3.YAxis, wallN2, 0, 0, 0, HasSurface: true);
        }

        var side1 = new EdgeBoundaryInput { Samples = s1Samples };
        var side2 = new EdgeBoundaryInput { Samples = s2Samples };

        var res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            CrownMode = CrownMode.Absolute,
            Crown = 3.0,
            FlipCrown = false,
            ExplicitControl = false
        });

        // Blend lies in XY plane (edge +X, chord +Y), so Crown lift MUST be strictly along +Z with zero Y-shear!
        BSplineBasis.EvaluateSurface(res.Surface, 0.5, 0.5, out Vec3 midPt, out _, out _, out _, out _, out _);
        Assert.Equal(5.0, midPt.Y, precision: 3);
        Assert.Equal(3.0, System.Math.Abs(midPt.Z), precision: 2);

        Vec3 crownAxis = SingleSpanBlendSolver.ComputeCrownDirection(s1Samples[n / 2], s2Samples[n / 2], s2Samples[n / 2].Position - s1Samples[n / 2].Position);
        Assert.True(System.Math.Abs(crownAxis.Y) < 1e-6, $"Crown axis leaked sideways into chord (Y={crownAxis.Y:F4})");
        Assert.True(System.Math.Abs(crownAxis.Z) > 0.999, $"Crown axis not perpendicular to blend plane (Z={crownAxis.Z:F4})");
    }

    [Fact]
    public void CustomVsr_Degree8x3_G0CurveToG2CurvedCos_SmoothMonotoneCvsNoIsoLeakageAndClassA()
    {
        // Reproduces user's exact scenario: Custom (VSR), Single-Span 8x3,
        // Side 1 = G0 free curve, Side 2 = G2 curved COS (UntrimmedStrip == null with skewed 45-deg IsoCrossDirection).
        const int n = 65;
        var s1Samples = new EdgeSample[n];
        var s2Samples = new EdgeSample[n];
        var s2WithoutIso = new EdgeSample[n];

        double rad45 = 45.0 * System.Math.PI / 180.0;
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double x = 20.0 * u;

            // Side 1: smooth G0 free curve at y = 0, gently arched in Z.
            Vec3 p1 = new(x, 0.0, 0.6 * System.Math.Sin(System.Math.PI * u));
            Vec3 t1 = new Vec3(20.0, 0.0, 0.6 * System.Math.PI * System.Math.Cos(System.Math.PI * u)).UnitizeOrDefault(Vec3.XAxis);
            s1Samples[i] = new EdgeSample(u, p1, t1, Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, 0.0, HasSurface: false, 0.0);

            // Side 2: curved COS on a gently domed surface (z = 0.008*x^2 - 0.012*(y-12)^2) at y(u) = 12 + 2.0*sin(pi*u).
            double y2 = 12.0 + 2.0 * System.Math.Sin(System.Math.PI * u);
            double dy2 = 2.0 * System.Math.PI * System.Math.Cos(System.Math.PI * u);
            double z2 = 0.005 * (x - 10.0) * (x - 10.0) - 0.01 * (y2 - 12.0) * (y2 - 12.0) + 1.5;
            double zx = 0.01 * (x - 10.0);
            double zy = -0.02 * (y2 - 12.0);
            double dz2 = 20.0 * zx + dy2 * zy;

            Vec3 normal = new Vec3(-zx, -zy, 1.0).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 eTan = new Vec3(20.0, dy2, dz2).ProjectOntoPlane(normal).UnitizeOrDefault(Vec3.XAxis);
            Vec3 cross = Vec3.Cross(normal, eTan).UnitizeOrDefault(-Vec3.YAxis);
            if (Vec3.Dot(cross, p1 - new Vec3(x, y2, z2)) < 0.0)
                cross = -cross;

            // Populate a deliberately skewed 45-deg surface UV IsoCrossDirection that must NOT leak in Custom COS mode!
            Vec3 skewedIso = (cross * System.Math.Cos(rad45) + eTan * System.Math.Sin(rad45)).UnitizeOrDefault(cross);

            s2Samples[i] = new EdgeSample(u, new Vec3(x, y2, z2), eTan, cross, normal,
                KappaEE: 0.01, KappaEC: 0.0, KappaCC: -0.02, HasSurface: true, CrossCurvatureRate: 0.0, IsoCrossDirection: skewedIso);
            s2WithoutIso[i] = s2Samples[i] with { IsoCrossDirection = null };
        }

        var side1 = new EdgeBoundaryInput { Samples = s1Samples };
        var side2WithIso = new EdgeBoundaryInput { Samples = s2Samples, UntrimmedStrip = null };
        var side2NoIso = new EdgeBoundaryInput { Samples = s2WithoutIso, UntrimmedStrip = null };

        var p = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.Custom,
            UnifiedFormFactor = 1.0,
            StartAlign = EdgeAlignMode.Default,
            EndAlign = EdgeAlignMode.Default,
            CustomSide2StartAngleDeg = -18.0,
            CustomSide2EndAngleDeg = 8.0,
            ExplicitControl = true,
            UDegree = 8,
            USpans = 1,
            VDegree = 3,
            VSpans = 1,
            FairingWeight = 0.0
        };

        var resWithIso = SingleSpanBlendSolver.Solve(side1, side2WithIso, p);
        var resNoIso = SingleSpanBlendSolver.Solve(side1, side2NoIso, p);

        // 1. Zero COS UV-iso leakage: skewed IsoCrossDirection on UntrimmedStrip == null must have zero effect!
        int uCount = resWithIso.Surface.UCount;
        int vCount = resWithIso.Surface.VCount;
        Assert.Equal(9, uCount);
        Assert.Equal(4, vCount);
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                double diff = Vec3.Distance(resWithIso.Surface.ControlPoints[i, j], resNoIso.Surface.ControlPoints[i, j]);
                Assert.True(diff < 1e-12, $"Skewed COS IsoCrossDirection leaked at CV ({i},{j}): diff={diff}");
            }
        }

        // 2. Monotone X progression & smooth CV spacing across S2 Row 0 (v=3), Row 1 (v=2), Row 2 (v=1) — zero lateral zigzag!
        var cps = resWithIso.Surface.ControlPoints;
        for (int row = 1; row <= 3; row++)
        {
            double minDx = double.PositiveInfinity;
            double maxDx = 0.0;
            for (int i = 1; i < uCount; i++)
            {
                double dx = cps[i, row].X - cps[i - 1, row].X;
                Assert.True(dx > 0.5, $"Row {row} CV {i - 1}->{i} zigzagged/bunched: dx={dx:F4}");
                if (dx < minDx) minDx = dx;
                if (dx > maxDx) maxDx = dx;
            }
            Assert.True(minDx / maxDx > 0.35, $"Row {row} uneven spacing: minDx={minDx:F3}, maxDx={maxDx:F3}");
        }

        // 3. Class-A G0/G1/G2 continuity on Side 2 (and G0 on Side 1).
        Assert.True(resWithIso.Side1Metrics.MaxPositionError < 0.01, $"S1 G0={resWithIso.Side1Metrics.MaxPositionError}");
        Assert.True(resWithIso.Side2Metrics.MaxPositionError < 0.01, $"S2 G0={resWithIso.Side2Metrics.MaxPositionError}");
        Assert.True(resWithIso.Side2Metrics.MaxTangentAngleDeg < 0.1, $"S2 G1={resWithIso.Side2Metrics.MaxTangentAngleDeg}");
        Assert.True(resWithIso.Side2Metrics.MaxCurvatureAliasError < 0.05, $"S2 G2={resWithIso.Side2Metrics.MaxCurvatureAliasError}");
    }

    [Fact]
    public void FormFactor_Connect_Degree5x3_G0CurveToG2CurvedCos_SmoothInteriorColumnsWithoutKink()
    {
        // Matches user screenshot: FormFactor = 1.0, Start = Connect, End = Connect, Single-Span 5x3,
        // Side 1 = G0 free curve, Side 2 = G2 curved COS with skewed parent IsoCrossDirection.
        const int n = 65;
        var s1Samples = new EdgeSample[n];
        var s2Samples = new EdgeSample[n];
        var s2WithoutIso = new EdgeSample[n];

        double rad50 = 50.0 * System.Math.PI / 180.0;
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double x1 = 16.0 * u;
            Vec3 p1 = new(x1, 0.0, 0.4 * System.Math.Sin(System.Math.PI * u));
            Vec3 t1 = new Vec3(16.0, 0.0, 0.4 * System.Math.PI * System.Math.Cos(System.Math.PI * u)).UnitizeOrDefault(Vec3.XAxis);
            s1Samples[i] = new EdgeSample(u, p1, t1, Vec3.YAxis, Vec3.ZAxis, 0.0, 0.0, 0.0, HasSurface: false, 0.0);

            // Smooth parabolic COS bow on a domed surface: y2(u) = 10 + 10 * u * (1 - u),
            // x2 shifted slightly to test oblique Connect ends.
            double x2 = -1.5 + 19.0 * u;
            double y2 = 10.0 + 10.0 * u * (1.0 - u);
            double dy2 = 10.0 * (1.0 - 2.0 * u);
            double z2 = 0.004 * (x2 - 8.0) * (x2 - 8.0) - 0.008 * (y2 - 10.0) * (y2 - 10.0) + 1.0;
            double zx = 0.008 * (x2 - 8.0);
            double zy = -0.016 * (y2 - 10.0);
            double dz2 = 19.0 * zx + dy2 * zy;

            Vec3 normal = new Vec3(-zx, -zy, 1.0).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 eTan = new Vec3(19.0, dy2, dz2).ProjectOntoPlane(normal).UnitizeOrDefault(Vec3.XAxis);
            Vec3 cross = Vec3.Cross(normal, eTan).UnitizeOrDefault(-Vec3.YAxis);
            if (Vec3.Dot(cross, p1 - new Vec3(x2, y2, z2)) < 0.0)
                cross = -cross;

            Vec3 skewedIso = (cross * System.Math.Cos(rad50) + eTan * System.Math.Sin(rad50)).UnitizeOrDefault(cross);

            s2Samples[i] = new EdgeSample(u, new Vec3(x2, y2, z2), eTan, cross, normal,
                KappaEE: 0.008, KappaEC: 0.0, KappaCC: -0.016, HasSurface: true, CrossCurvatureRate: 0.0, IsoCrossDirection: skewedIso);
            s2WithoutIso[i] = s2Samples[i] with { IsoCrossDirection = null };
        }

        var side1 = new EdgeBoundaryInput { Samples = s1Samples };
        var side2WithIso = new EdgeBoundaryInput { Samples = s2Samples, UntrimmedStrip = null };
        var side2NoIso = new EdgeBoundaryInput { Samples = s2WithoutIso, UntrimmedStrip = null };

        var p = new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G2,
            BlendControl = BlendControlMode.FormFactor,
            UnifiedFormFactor = 1.0,
            StartAlign = EdgeAlignMode.ConnectEnds,
            EndAlign = EdgeAlignMode.ConnectEnds,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 3,
            VSpans = 1,
            FairingWeight = 0.0
        };

        var resWithIso = SingleSpanBlendSolver.Solve(side1, side2WithIso, p);
        var resNoIso = SingleSpanBlendSolver.Solve(side1, side2NoIso, p);

        // 1. Zero COS UV-iso leakage in FormFactor + Connect mode.
        int uCount = resWithIso.Surface.UCount;
        int vCount = resWithIso.Surface.VCount;
        Assert.Equal(6, uCount);
        Assert.Equal(4, vCount);
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                double diff = Vec3.Distance(resWithIso.Surface.ControlPoints[i, j], resNoIso.Surface.ControlPoints[i, j]);
                Assert.True(diff < 1e-12, $"IsoCrossDirection leaked in FormFactor+Connect at ({i},{j}): diff={diff}");
            }
        }

        // 2. Smooth radiating interior columns without kink or zigzag across S2 Row 0 (v=3), Row 1 (v=2), Row 2 (v=1).
        var cps = resWithIso.Surface.ControlPoints;
        for (int row = 1; row <= 3; row++)
        {
            double minDx = double.PositiveInfinity;
            double maxDx = 0.0;
            for (int i = 1; i < uCount; i++)
            {
                double dx = cps[i, row].X - cps[i - 1, row].X;
                Assert.True(dx > 1.0, $"Row {row} CV {i - 1}->{i} kinked/bunched: dx={dx:F4}");
                if (dx < minDx) minDx = dx;
                if (dx > maxDx) maxDx = dx;
            }
            Assert.True(minDx / maxDx > 0.5, $"Row {row} uneven spacing: minDx={minDx:F3}, maxDx={maxDx:F3}");
        }

        // Verify straight radiating columns between S2 Row 0->1 and Row 1->2 (no interior column bend/kink).
        for (int i = 0; i < uCount; i++)
        {
            Vec3 leg01 = (cps[i, 2] - cps[i, 3]).UnitizeOrDefault(-Vec3.YAxis);
            Vec3 leg12 = (cps[i, 1] - cps[i, 2]).UnitizeOrDefault(-Vec3.YAxis);
            double colAngleDeg = Vec3.AngleDegrees(leg01, leg12);
            Assert.True(colAngleDeg < 12.0, $"Column {i} kinked between S2 Row0->1 and Row1->2: {colAngleDeg:F2} deg");
        }

        // 3. Class-A G0/G1/G2 continuity.
        Assert.True(resWithIso.Side1Metrics.MaxPositionError < 0.01, $"S1 G0={resWithIso.Side1Metrics.MaxPositionError}");
        Assert.True(resWithIso.Side2Metrics.MaxPositionError < 0.01, $"S2 G0={resWithIso.Side2Metrics.MaxPositionError}");
        Assert.True(resWithIso.Side2Metrics.MaxTangentAngleDeg < 0.05, $"S2 G1={resWithIso.Side2Metrics.MaxTangentAngleDeg}");
        Assert.True(resWithIso.Side2Metrics.MaxCurvatureAliasError < 0.02, $"S2 G2={resWithIso.Side2Metrics.MaxCurvatureAliasError}");
    }
}
