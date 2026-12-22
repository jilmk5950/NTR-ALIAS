using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class PlanarizeHullSolverTests
{
    private static BSplineSurfaceData CreateSampleSurface(
        int uDegree = 3,
        int vDegree = 3,
        int uSpans = 1,
        int vSpans = 1,
        bool addTwistedInterior = true,
        bool rational = false)
    {
        int uCount = uDegree + uSpans;
        int vCount = vDegree + vSpans;
        var cps = new Vec3[uCount, vCount];
        double[,]? weights = rational ? new double[uCount, vCount] : null;

        for (int i = 0; i < uCount; i++)
        {
            double u = (double)i / (uCount - 1);
            for (int j = 0; j < vCount; j++)
            {
                double v = (double)j / (vCount - 1);
                double x = u * 10.0;
                double y = v * 10.0;
                double z = 2.0 * System.Math.Sin(u * System.Math.PI) * System.Math.Sin(v * System.Math.PI);

                if (addTwistedInterior && i > 0 && i < uCount - 1)
                {
                    // Deliberate out-of-plane wobble along Y/Z so each hull row is non-planar.
                    double sign = (i % 2 == 0) ? 1.0 : -1.0;
                    y += 0.35 * sign * (1.0 + 0.25 * j);
                    z += 0.20 * sign;
                }

                cps[i, j] = new Vec3(x, y, z);
                if (weights is not null)
                    weights[i, j] = (i == 1 && j == 1) ? 1.4 : 1.0;
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = uDegree,
            VDegree = vDegree,
            UKnots = BSplineBasis.CreateClampedUniformKnots(uDegree, uSpans),
            VKnots = BSplineBasis.CreateClampedUniformKnots(vDegree, vSpans),
            ControlPoints = cps,
            Weights = weights
        };
    }

    [Fact]
    public void SingleRow_BestFit_LocksEndpointsAndFlattensExactly()
    {
        var surface = CreateSampleSurface(uDegree: 4, vDegree: 3);
        var parameters = new PlanarizeHullParameters
        {
            Type = PlanarizeHullType.Single,
            PlaneMode = PlanarizePlaneMode.BestFit,
            ProjectVector = PlanarizeProjectVector.ClosestPoint,
            CheckDeviation = true
        };

        var row = new PlanarizeHullRowRef(0, PlanarizeHullDirection.U, 1);
        var result = PlanarizeHullSolver.Solve([surface], parameters, [row], Vec3.ZAxis);

        Assert.True(result.Success);
        Assert.Single(result.Surfaces);
        Assert.True(result.Surfaces[0].WasModified);
        Assert.True(result.MaxPlanarityResidual < 1e-12);
        Assert.True(result.MaxCvDisplacement > 0.05);
        Assert.True(result.MaxSurfaceDeviation > 0.01);

        var orig = surface.ControlPoints;
        var solved = result.Surfaces[0].Surface.ControlPoints;

        // Endpoints of row 1 must be strictly anchored.
        Assert.Equal(0.0, Vec3.Distance(orig[0, 1], solved[0, 1]), 12);
        Assert.Equal(0.0, Vec3.Distance(orig[surface.UCount - 1, 1], solved[surface.UCount - 1, 1]), 12);

        // Other rows must remain completely untouched.
        for (int i = 0; i < surface.UCount; i++)
        {
            Assert.Equal(0.0, Vec3.Distance(orig[i, 0], solved[i, 0]), 12);
            Assert.Equal(0.0, Vec3.Distance(orig[i, 2], solved[i, 2]), 12);
            Assert.Equal(0.0, Vec3.Distance(orig[i, 3], solved[i, 3]), 12);
        }
    }

    [Fact]
    public void SingleRow_ViewBased_PlaneIsParallelToViewVector()
    {
        var surface = CreateSampleSurface(uDegree: 4, vDegree: 3);
        var viewDir = new Vec3(0.0, 0.2, -1.0);
        var parameters = new PlanarizeHullParameters
        {
            Type = PlanarizeHullType.Single,
            PlaneMode = PlanarizePlaneMode.ViewBased,
            ProjectVector = PlanarizeProjectVector.ClosestPoint
        };

        var row = new PlanarizeHullRowRef(0, PlanarizeHullDirection.U, 2);
        var result = PlanarizeHullSolver.Solve([surface], parameters, [row], viewDir);

        Assert.True(result.Success);
        Assert.NotNull(result.SharedPlane);
        Assert.Equal(0, result.ViewFallbackCount);
        Assert.True(result.MaxPlanarityResidual < 1e-12);

        // Plane normal must be orthogonal to view direction and to the row chord.
        viewDir.TryUnitize(out Vec3 vUnit);
        Assert.True(System.Math.Abs(Vec3.Dot(result.SharedPlane!.Value.Normal, vUnit)) < 1e-12);

        var orig = surface.ControlPoints;
        Vec3 chord = (orig[surface.UCount - 1, 2] - orig[0, 2]).UnitizeOrDefault(Vec3.XAxis);
        Assert.True(System.Math.Abs(Vec3.Dot(result.SharedPlane!.Value.Normal, chord)) < 1e-12);
    }

    [Fact]
    public void SingleRow_ViewBased_CollinearViewFallsBackToBestFit()
    {
        var surface = CreateSampleSurface(uDegree: 4, vDegree: 3);
        var orig = surface.ControlPoints;
        Vec3 collinearView = orig[surface.UCount - 1, 1] - orig[0, 1];

        var parameters = new PlanarizeHullParameters
        {
            Type = PlanarizeHullType.Single,
            PlaneMode = PlanarizePlaneMode.ViewBased,
            ProjectVector = PlanarizeProjectVector.ClosestPoint
        };

        var row = new PlanarizeHullRowRef(0, PlanarizeHullDirection.U, 1);
        var result = PlanarizeHullSolver.Solve([surface], parameters, [row], collinearView);

        Assert.True(result.Success);
        Assert.Equal(1, result.ViewFallbackCount);
        Assert.True(result.MaxPlanarityResidual < 1e-12);
    }

    [Theory]
    [InlineData(PlanarizeProjectVector.ClosestPoint)]
    [InlineData(PlanarizeProjectVector.Adaptive)]
    [InlineData(PlanarizeProjectVector.ClosestBoundary)]
    public void SingleRow_AllProjectVectors_FlattenCleanlyWithoutBlowUp(PlanarizeProjectVector projMode)
    {
        var surface = CreateSampleSurface(uDegree: 4, vDegree: 4);
        var parameters = new PlanarizeHullParameters
        {
            Type = PlanarizeHullType.Single,
            PlaneMode = PlanarizePlaneMode.ViewBased,
            ProjectVector = projMode
        };

        var row = new PlanarizeHullRowRef(0, PlanarizeHullDirection.U, 1);
        var result = PlanarizeHullSolver.Solve([surface], parameters, [row], Vec3.ZAxis);

        Assert.True(result.Success);
        Assert.True(result.MaxPlanarityResidual < 1e-11);
        Assert.True(result.MaxCvDisplacement < 2.0);

        if (projMode is PlanarizeProjectVector.Adaptive or PlanarizeProjectVector.ClosestBoundary)
        {
            // Verify interior CVs actually slid along one of the adjacent cross-hull segments.
            var orig = surface.ControlPoints;
            var solved = result.Surfaces[0].Surface.ControlPoints;
            Vec3 prevDir = (orig[2, 0] - orig[2, 1]).UnitizeOrDefault(Vec3.YAxis);
            Vec3 nextDir = (orig[2, 2] - orig[2, 1]).UnitizeOrDefault(Vec3.YAxis);
            Vec3 move = (solved[2, 1] - orig[2, 1]).UnitizeOrDefault(Vec3.Zero);
            if (move.LengthSquared > 0.5)
            {
                double alignment = projMode == PlanarizeProjectVector.ClosestBoundary
                    ? System.Math.Abs(Vec3.Dot(prevDir, move))
                    : System.Math.Max(System.Math.Abs(Vec3.Dot(prevDir, move)), System.Math.Abs(Vec3.Dot(nextDir, move)));
                Assert.True(alignment > 0.999, $"Expected CV to slide along cross-hull direction, alignment={alignment}");
            }
        }
    }

    [Fact]
    public void AllU_IncludeEdgesFalse_ProtectsOuterBoundaryRows()
    {
        var surface = CreateSampleSurface(uDegree: 4, vDegree: 3);
        // Twist boundary row 0 in two orthogonal directions so it is genuinely non-planar.
        surface.ControlPoints[1, 0] += new Vec3(0, 1.0, 0.0);
        surface.ControlPoints[2, 0] += new Vec3(0, 0.0, 1.0);

        var withoutEdges = PlanarizeHullSolver.Solve(
            [surface],
            new PlanarizeHullParameters
            {
                Type = PlanarizeHullType.AllU,
                PlaneMode = PlanarizePlaneMode.BestFit,
                IncludeEdges = false
            },
            null,
            Vec3.ZAxis);

        var withEdges = PlanarizeHullSolver.Solve(
            [surface],
            new PlanarizeHullParameters
            {
                Type = PlanarizeHullType.AllU,
                PlaneMode = PlanarizePlaneMode.BestFit,
                IncludeEdges = true
            },
            null,
            Vec3.ZAxis);

        Assert.True(withoutEdges.Success);
        Assert.True(withEdges.Success);

        // Row 0 must be completely unchanged when IncludeEdges == false, and genuinely moved when IncludeEdges == true.
        double maxRow0MoveWithout = 0.0;
        double maxRow0MoveWith = 0.0;
        for (int i = 0; i < surface.UCount; i++)
        {
            maxRow0MoveWithout = System.Math.Max(maxRow0MoveWithout,
                Vec3.Distance(surface.ControlPoints[i, 0], withoutEdges.Surfaces[0].Surface.ControlPoints[i, 0]));
            maxRow0MoveWith = System.Math.Max(maxRow0MoveWith,
                Vec3.Distance(surface.ControlPoints[i, 0], withEdges.Surfaces[0].Surface.ControlPoints[i, 0]));
        }

        Assert.Equal(0.0, maxRow0MoveWithout, 12);
        Assert.True(maxRow0MoveWith > 0.1, $"Expected row 0 to move when IncludeEdges=true, actual={maxRow0MoveWith}");
        Assert.True(withEdges.MaxPlanarityResidual < 1e-12);
    }

    [Fact]
    public void UAndV_Iterations_ConvergesMonotonically()
    {
        var surface = CreateSampleSurface(uDegree: 4, vDegree: 4);

        var res1 = PlanarizeHullSolver.Solve(
            [surface],
            new PlanarizeHullParameters
            {
                Type = PlanarizeHullType.UAndV,
                PlaneMode = PlanarizePlaneMode.ViewBased,
                ProjectVector = PlanarizeProjectVector.ClosestPoint,
                Iterations = 1
            },
            null,
            Vec3.ZAxis);

        var res15 = PlanarizeHullSolver.Solve(
            [surface],
            new PlanarizeHullParameters
            {
                Type = PlanarizeHullType.UAndV,
                PlaneMode = PlanarizePlaneMode.ViewBased,
                ProjectVector = PlanarizeProjectVector.ClosestPoint,
                Iterations = 15
            },
            null,
            Vec3.ZAxis);

        Assert.True(res1.Success);
        Assert.True(res15.Success);
        Assert.True(res15.MaxPlanarityResidual <= res1.MaxPlanarityResidual + 1e-12);
    }

    [Fact]
    public void SingleMode_MultiSurfaceShift_FlattensEachRowOntoItsOwnPlane()
    {
        var srfA = CreateSampleSurface(uDegree: 3, vDegree: 3);
        var srfB = CreateSampleSurface(uDegree: 3, vDegree: 3);
        // Shift and rotate srfB into a distinctly different plane orientation.
        for (int i = 0; i < srfB.UCount; i++)
        {
            for (int j = 0; j < srfB.VCount; j++)
            {
                Vec3 p = srfB.ControlPoints[i, j];
                srfB.ControlPoints[i, j] = new Vec3(p.X + 15.0, p.Y + 4.0 + 0.3 * p.X, p.Z + 3.0);
            }
        }

        var rows = new[]
        {
            new PlanarizeHullRowRef(0, PlanarizeHullDirection.U, 1),
            new PlanarizeHullRowRef(1, PlanarizeHullDirection.U, 1)
        };

        var result = PlanarizeHullSolver.Solve(
            [srfA, srfB],
            new PlanarizeHullParameters
            {
                Type = PlanarizeHullType.Single,
                PlaneMode = PlanarizePlaneMode.ViewBased,
                ProjectVector = PlanarizeProjectVector.ClosestPoint,
                CheckDeviation = true
            },
            rows,
            Vec3.ZAxis);

        Assert.True(result.Success);
        Assert.Equal(2, result.Surfaces.Count);
        Assert.Equal(2, result.RowResults.Count);
        Assert.True(result.MaxPlanarityResidual < 1e-12);

        // Each selected row must lie on its OWN plane and keep its own endpoints anchored.
        for (int s = 0; s < 2; s++)
        {
            var orig = (s == 0 ? srfA : srfB).ControlPoints;
            var grid = result.Surfaces[s].Surface.ControlPoints;
            var ownPlane = result.RowResults[s].Plane;

            Assert.Equal(0.0, Vec3.Distance(orig[0, 1], grid[0, 1]), 12);
            Assert.Equal(0.0, Vec3.Distance(orig[grid.GetLength(0) - 1, 1], grid[grid.GetLength(0) - 1, 1]), 12);

            for (int i = 0; i < grid.GetLength(0); i++)
            {
                Assert.True(System.Math.Abs(ownPlane.SignedDistanceTo(grid[i, 1])) < 1e-12);
            }
        }

        // The two rows have distinct chord directions, so their ViewBased planes must be distinct.
        double normalDot = System.Math.Abs(Vec3.Dot(result.RowResults[0].Plane.Normal, result.RowResults[1].Plane.Normal));
        Assert.True(normalDot < 0.99, $"Expected distinct per-row planes, got |dot|={normalDot}");
    }

    [Fact]
    public void RationalSurface_PreservesWeightsAndKnots()
    {
        var surface = CreateSampleSurface(uDegree: 3, vDegree: 3, uSpans: 2, vSpans: 2, rational: true);
        var result = PlanarizeHullSolver.Solve(
            [surface],
            new PlanarizeHullParameters
            {
                Type = PlanarizeHullType.AllU,
                PlaneMode = PlanarizePlaneMode.BestFit,
                CheckDeviation = true
            },
            null,
            Vec3.ZAxis);

        Assert.True(result.Success);
        var solved = result.Surfaces[0].Surface;
        Assert.True(solved.IsRational);
        Assert.NotNull(solved.Weights);
        Assert.Equal(1.4, solved.Weights![1, 1], 12);
        Assert.Equal(surface.UKnots, solved.UKnots);
        Assert.Equal(surface.VKnots, solved.VKnots);
        Assert.True(result.MaxPlanarityResidual < 1e-12);
    }
}
