using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeCurve;
using FreeformBlend.Core.PlanarizeHull;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class CurvePlanarizeSolverTests
{
    private static BSplineCurveData CreateNonPlanarCurve(
        int degree = 3,
        int spans = 1,
        double offsetY = 0.0,
        bool rational = false)
    {
        int count = degree + spans;
        var cps = new Vec3[count];
        double[]? weights = rational ? new double[count] : null;

        for (int i = 0; i < count; i++)
        {
            double t = (double)i / (count - 1);
            double x = t * 10.0;
            double y = offsetY + 2.0 * System.Math.Sin(t * System.Math.PI);
            double z = (i % 2 == 0 ? 0.6 : -0.6) * System.Math.Sin(t * System.Math.PI) + 0.3 * t;
            cps[i] = new Vec3(x, y, z);

            if (weights is not null)
                weights[i] = (i == 1) ? 1.5 : 1.0;
        }

        return new BSplineCurveData
        {
            Degree = degree,
            Knots = BSplineBasis.CreateClampedUniformKnots(degree, spans),
            ControlPoints = cps,
            Weights = weights
        };
    }

    [Fact]
    public void Best_UnlockedEnds_Uses3DPcaAndFlattensAllCvs()
    {
        var curve = CreateNonPlanarCurve(degree: 4, spans: 1);
        var parameters = new CurvePlanarizeParameters
        {
            PlaneMode = CurvePlanarizePlaneMode.Best,
            LockEnds = false,
            CheckDeviation = true
        };

        var result = CurvePlanarizeSolver.Solve(
            [curve],
            parameters,
            Vec3.ZAxis,
            new PlanarizePlane(Vec3.Zero, Vec3.ZAxis));

        Assert.True(result.Success);
        Assert.Single(result.Curves);
        var item = result.Curves[0];
        Assert.True(item.WasModified);
        Assert.True(item.Plane.IsValid);
        Assert.True(item.MaxPlanarityResidual < 1e-12);
        Assert.True(item.MaxCvDisplacement > 0.05);
        Assert.True(item.MaxCurveDeviation > 0.01);

        // Verify all solved CVs lie on the reported plane.
        for (int i = 0; i < item.Curve.Count; i++)
        {
            Assert.True(System.Math.Abs(item.Plane.SignedDistanceTo(item.Curve.ControlPoints[i])) < 1e-12);
        }
    }

    [Fact]
    public void Best_LockEnds_AnchorsEndpointsStrictlyAndFlattensExactly()
    {
        var curve = CreateNonPlanarCurve(degree: 4, spans: 1);
        var parameters = new CurvePlanarizeParameters
        {
            PlaneMode = CurvePlanarizePlaneMode.Best,
            LockEnds = true,
            CheckDeviation = true
        };

        var result = CurvePlanarizeSolver.Solve(
            [curve],
            parameters,
            Vec3.ZAxis,
            new PlanarizePlane(Vec3.Zero, Vec3.ZAxis));

        Assert.True(result.Success);
        var item = result.Curves[0];
        Assert.True(item.WasModified);
        Assert.True(item.MaxPlanarityResidual < 1e-12);

        // Endpoints must be strictly unchanged.
        Assert.Equal(0.0, Vec3.Distance(curve.ControlPoints[0], item.Curve.ControlPoints[0]), 12);
        Assert.Equal(0.0, Vec3.Distance(curve.ControlPoints[^1], item.Curve.ControlPoints[^1]), 12);
    }

    [Fact]
    public void View_PlaneContainsViewDirectionAndAnchorsEndpoints()
    {
        var curve = CreateNonPlanarCurve(degree: 4, spans: 1);
        var viewDir = new Vec3(0.0, 0.2, -1.0).UnitizeOrDefault(Vec3.ZAxis);
        var parameters = new CurvePlanarizeParameters
        {
            PlaneMode = CurvePlanarizePlaneMode.View,
            CheckDeviation = true
        };

        var result = CurvePlanarizeSolver.Solve(
            [curve],
            parameters,
            viewDir,
            new PlanarizePlane(Vec3.Zero, Vec3.ZAxis));

        Assert.True(result.Success);
        Assert.Equal(0, result.ViewFallbackCount);
        var item = result.Curves[0];
        Assert.True(item.WasModified);
        Assert.True(item.MaxPlanarityResidual < 1e-12);

        // Plane normal must be perpendicular to viewDirection.
        Assert.True(System.Math.Abs(Vec3.Dot(item.Plane.Normal, viewDir)) < 1e-10);

        // Endpoints must remain anchored.
        Assert.Equal(0.0, Vec3.Distance(curve.ControlPoints[0], item.Curve.ControlPoints[0]), 12);
        Assert.Equal(0.0, Vec3.Distance(curve.ControlPoints[^1], item.Curve.ControlPoints[^1]), 12);
    }

    [Fact]
    public void View_CollinearWithChord_FallsBackToBestFit()
    {
        var curve = CreateNonPlanarCurve(degree: 3, spans: 1);
        Vec3 chordDir = (curve.ControlPoints[^1] - curve.ControlPoints[0]).UnitizeOrDefault(Vec3.XAxis);

        var result = CurvePlanarizeSolver.Solve(
            [curve],
            new CurvePlanarizeParameters { PlaneMode = CurvePlanarizePlaneMode.View },
            chordDir,
            new PlanarizePlane(Vec3.Zero, Vec3.ZAxis));

        Assert.True(result.Success);
        Assert.Equal(1, result.ViewFallbackCount);
        Assert.True(result.Curves[0].ViewFellBackToBestFit);
        Assert.True(result.Curves[0].MaxPlanarityResidual < 1e-12);
    }

    [Fact]
    public void CPlane_ProjectsAllCvsIncludingTwoPointLineOntoConstructionPlane()
    {
        var line = new BSplineCurveData
        {
            Degree = 1,
            Knots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            ControlPoints = [new Vec3(1.0, 2.0, 5.0), new Vec3(6.0, 4.0, -3.0)]
        };

        var cplane = new PlanarizePlane(new Vec3(0.0, 0.0, 2.0), Vec3.ZAxis);
        var result = CurvePlanarizeSolver.Solve(
            [line],
            new CurvePlanarizeParameters { PlaneMode = CurvePlanarizePlaneMode.CPlane, CheckDeviation = true },
            Vec3.ZAxis,
            cplane);

        Assert.True(result.Success);
        var item = result.Curves[0];
        Assert.True(item.WasModified);
        Assert.True(item.MaxPlanarityResidual < 1e-12);
        Assert.Equal(2.0, item.Curve.ControlPoints[0].Z, 12);
        Assert.Equal(2.0, item.Curve.ControlPoints[1].Z, 12);
        Assert.Equal(5.0, item.MaxCvDisplacement, 12);
        Assert.Equal(5.0, item.MaxCurveDeviation, 10);
    }

    [Fact]
    public void CPlane_InvalidPlane_ReturnsFailure()
    {
        var curve = CreateNonPlanarCurve();
        var result = CurvePlanarizeSolver.Solve(
            [curve],
            new CurvePlanarizeParameters { PlaneMode = CurvePlanarizePlaneMode.CPlane },
            Vec3.ZAxis,
            default);

        Assert.False(result.Success);
    }

    [Fact]
    public void MultipleCurves_EachComputesOwnIndependentPlane()
    {
        var c1 = CreateNonPlanarCurve(degree: 3, spans: 1, offsetY: 0.0);
        // Second curve rotated 90 degrees around X so its best-fit plane is orthogonal to c1's plane.
        var c2Cps = new Vec3[c1.Count];
        for (int i = 0; i < c1.Count; i++)
        {
            var p = c1.ControlPoints[i];
            c2Cps[i] = new Vec3(p.X, p.Z, p.Y + 10.0);
        }

        var c2 = new BSplineCurveData
        {
            Degree = c1.Degree,
            Knots = (double[])c1.Knots.Clone(),
            ControlPoints = c2Cps
        };

        var result = CurvePlanarizeSolver.Solve(
            [c1, c2],
            new CurvePlanarizeParameters { PlaneMode = CurvePlanarizePlaneMode.Best, LockEnds = true },
            Vec3.ZAxis,
            new PlanarizePlane(Vec3.Zero, Vec3.ZAxis));

        Assert.True(result.Success);
        Assert.Equal(2, result.Curves.Count);
        Assert.True(result.Curves[0].MaxPlanarityResidual < 1e-12);
        Assert.True(result.Curves[1].MaxPlanarityResidual < 1e-12);

        // Normals of the two independently fitted planes should differ significantly.
        double dot = System.Math.Abs(Vec3.Dot(result.Curves[0].Plane.Normal, result.Curves[1].Plane.Normal));
        Assert.True(dot < 0.7, $"Expected independent planes, got |n1.n2| = {dot}");
    }

    [Fact]
    public void RationalCurve_PreservesDegreeKnotsAndWeights()
    {
        var curve = CreateNonPlanarCurve(degree: 3, spans: 2, rational: true);
        var result = CurvePlanarizeSolver.Solve(
            [curve],
            new CurvePlanarizeParameters
            {
                PlaneMode = CurvePlanarizePlaneMode.Best,
                LockEnds = false,
                CheckDeviation = true
            },
            Vec3.ZAxis,
            new PlanarizePlane(Vec3.Zero, Vec3.ZAxis));

        Assert.True(result.Success);
        var solved = result.Curves[0].Curve;
        Assert.Equal(curve.Degree, solved.Degree);
        Assert.Equal(curve.Spans, solved.Spans);
        Assert.Equal(curve.Knots, solved.Knots);
        Assert.NotNull(solved.Weights);
        Assert.Equal(curve.Weights, solved.Weights);
        Assert.True(result.Curves[0].MaxCurveDeviation > 0.01);
    }

    [Fact]
    public void ClosedCurve_BestLockEnds_FlattensWithoutCrash()
    {
        var cps = new[]
        {
            new Vec3(0.0, 0.0, 0.0),
            new Vec3(3.0, 2.0, 0.8),
            new Vec3(6.0, 0.0, -0.5),
            new Vec3(3.0, -2.0, 0.4),
            new Vec3(0.0, 0.0, 0.0)
        };
        var closedCurve = new BSplineCurveData
        {
            Degree = 3,
            Knots = BSplineBasis.CreateClampedUniformKnots(3, 2),
            ControlPoints = cps
        };

        var result = CurvePlanarizeSolver.Solve(
            [closedCurve],
            new CurvePlanarizeParameters { PlaneMode = CurvePlanarizePlaneMode.Best, LockEnds = true },
            Vec3.ZAxis,
            new PlanarizePlane(Vec3.Zero, Vec3.ZAxis));

        Assert.True(result.Success);
        Assert.True(result.Curves[0].MaxPlanarityResidual < 1e-12);
        Assert.Equal(0.0, Vec3.Distance(cps[0], result.Curves[0].Curve.ControlPoints[0]), 12);
        Assert.Equal(0.0, Vec3.Distance(cps[^1], result.Curves[0].Curve.ControlPoints[^1]), 12);
    }
}
