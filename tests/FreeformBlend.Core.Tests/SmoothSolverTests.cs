using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Smooth;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class SmoothSolverTests
{
    private static BSplineCurveData CreateUniformCurve(int degree, Vec3[] cps, double[]? weights = null)
    {
        int spans = cps.Length - degree;
        return new BSplineCurveData
        {
            Degree = degree,
            Knots = BSplineBasis.CreateClampedUniformKnots(degree, spans),
            ControlPoints = cps,
            Weights = weights
        };
    }

    private static BSplineSurfaceData CreateUniformSurface(int uDeg, int vDeg, Vec3[,] cps, double[,]? weights = null)
    {
        int uSpans = cps.GetLength(0) - uDeg;
        int vSpans = cps.GetLength(1) - vDeg;
        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans),
            VKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans),
            ControlPoints = cps,
            Weights = weights
        };
    }

    private static double ComputeSecondDiffEnergy(Vec3[] pts)
    {
        double e = 0.0;
        for (int i = 1; i < pts.Length - 1; i++)
        {
            Vec3 d2 = pts[i + 1] - pts[i] * 2.0 + pts[i - 1];
            e += d2.LengthSquared;
        }
        return e;
    }

    [Fact]
    public void StepsZero_ReturnsUnmodifiedClonesWithoutMutatingInput()
    {
        var origCps = new[]
        {
            new Vec3(0, 0, 0), new Vec3(1, 1, 0), new Vec3(2, -1, 0),
            new Vec3(3, 1, 0), new Vec3(4, 0, 0)
        };
        var curve = CreateUniformCurve(3, (Vec3[])origCps.Clone());

        var res = SmoothSolver.Solve(new[] { curve }, null, SmoothParameters.Default, steps: 0);

        Assert.True(res.Success);
        Assert.Equal(0, res.StepsApplied);
        Assert.False(res.Curves[0].WasModified);
        Assert.Equal(0.0, res.MaxCvDisplacement);
        Assert.NotSame(curve.ControlPoints, res.Curves[0].Curve.ControlPoints);
        for (int i = 0; i < origCps.Length; i++)
            Assert.Equal(origCps[i], res.Curves[0].Curve.ControlPoints[i]);
    }

    [Fact]
    public void Curve_JaggedNoiseDecaysMonotonically()
    {
        int n = 9;
        var cps = new Vec3[n];
        for (int i = 0; i < n; i++)
        {
            double noise = (i == 0 || i == n - 1) ? 0.0 : (i % 2 == 0 ? 0.8 : -0.8);
            cps[i] = new Vec3(i, noise, 0);
        }
        var curve = CreateUniformCurve(3, cps);
        double initialEnergy = ComputeSecondDiffEnergy(cps);

        var p = new SmoothParameters { SmoothingFactor = 0.25, FixedEdges = true, BoundaryProtection = SmoothBoundaryProtection.G0 };
        var res5 = SmoothSolver.Solve(new[] { curve }, null, p, steps: 5);
        var res25 = SmoothSolver.Solve(new[] { curve }, null, p, steps: 25);

        double e5 = ComputeSecondDiffEnergy(res5.Curves[0].Curve.ControlPoints);
        double e25 = ComputeSecondDiffEnergy(res25.Curves[0].Curve.ControlPoints);

        Assert.True(e5 < initialEnergy * 0.5, $"Expected energy after 5 steps ({e5}) < half initial ({initialEnergy})");
        Assert.True(e25 < e5 * 0.5, $"Expected energy after 25 steps ({e25}) < half after 5 ({e5})");
        // Original input untouched
        Assert.Equal(0.8, curve.ControlPoints[2].Y);
    }

    [Fact]
    public void Curve_PreservesParabolicArc()
    {
        // Create exact Greville-sampled parabolic control points so discrete Lagrange cubic reproduces them.
        int degree = 3;
        int n = 9;
        double[] knots = BSplineBasis.CreateClampedUniformKnots(degree, n - degree);
        double[] g = BSplineBasis.ComputeGrevilleAbscissae(n, degree, knots);

        var cps = new Vec3[n];
        for (int i = 0; i < n; i++)
        {
            double x = g[i] * 10.0;
            cps[i] = new Vec3(x, 0.2 * x * x, 0.0);
        }
        var curve = new BSplineCurveData { Degree = degree, Knots = knots, ControlPoints = cps };

        var p = new SmoothParameters { SmoothingFactor = 0.5, FixedEdges = true, BoundaryProtection = SmoothBoundaryProtection.G0 };
        var res = SmoothSolver.Solve(new[] { curve }, null, p, steps: 20);

        // Quadratic curve shape y = 0.2 * x^2 should be preserved closely despite slight tangential sliding at Greville end knots.
        double maxCurveErr = 0.0;
        for (int i = 0; i < n; i++)
        {
            Vec3 pt = res.Curves[0].Curve.ControlPoints[i];
            double errY = System.Math.Abs(pt.Y - 0.2 * pt.X * pt.X);
            maxCurveErr = System.Math.Max(maxCurveErr, errY);
        }
        Assert.True(maxCurveErr < 0.05, $"Parabola shape drifted too far: maxCurveErr={maxCurveErr}");
    }

    [Fact]
    public void Curve_PreservesCircularArcSignificantlyWithoutCollapse()
    {
        int degree = 3;
        int n = 11;
        double[] knots = BSplineBasis.CreateClampedUniformKnots(degree, n - degree);
        double[] g = BSplineBasis.ComputeGrevilleAbscissae(n, degree, knots);
        double radius = 10.0;

        var cps = new Vec3[n];
        for (int i = 0; i < n; i++)
        {
            double theta = g[i] * (System.Math.PI * 0.5);
            cps[i] = new Vec3(radius * System.Math.Cos(theta), radius * System.Math.Sin(theta), 0.0);
        }
        var curve = new BSplineCurveData { Degree = degree, Knots = knots, ControlPoints = cps };

        var p = new SmoothParameters { SmoothingFactor = 0.3, FixedEdges = true, BoundaryProtection = SmoothBoundaryProtection.G0 };
        var res = SmoothSolver.Solve(new[] { curve }, null, p, steps: 15);

        double maxRadialDrift = 0.0;
        for (int i = 0; i < n; i++)
        {
            double r = res.Curves[0].Curve.ControlPoints[i].Length;
            maxRadialDrift = System.Math.Max(maxRadialDrift, System.Math.Abs(r - radius));
        }

        Assert.True(maxRadialDrift < 0.05, $"Circular arc collapsed too much: maxRadialDrift={maxRadialDrift}");
    }

    [Theory]
    [InlineData(SmoothBoundaryProtection.G0, 1)]
    [InlineData(SmoothBoundaryProtection.G1, 2)]
    [InlineData(SmoothBoundaryProtection.G2, 3)]
    public void Curve_BoundaryProtectionLocksExactWidth(SmoothBoundaryProtection protection, int lockWidth)
    {
        int n = 10;
        var cps = new Vec3[n];
        for (int i = 0; i < n; i++)
            cps[i] = new Vec3(i, (i % 2 == 0 ? 1.0 : -1.0), 0.0);
        var curve = CreateUniformCurve(3, cps);

        var p = new SmoothParameters
        {
            SmoothingFactor = 0.4,
            FixedEdges = true,
            BoundaryProtection = protection
        };
        var res = SmoothSolver.Solve(new[] { curve }, null, p, steps: 10);
        var outCps = res.Curves[0].Curve.ControlPoints;

        for (int i = 0; i < lockWidth; i++)
        {
            Assert.Equal(cps[i], outCps[i]);
            Assert.Equal(cps[n - 1 - i], outCps[n - 1 - i]);
        }

        // At least one interior CV must have moved.
        Assert.True(Vec3.Distance(cps[lockWidth], outCps[lockWidth]) > 1e-4);
    }

    [Fact]
    public void Surface_SmoothUOnlyVsSmoothVOnly_AreIsolated()
    {
        int nU = 7, nV = 7;
        var cps = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
            for (int j = 0; j < nV; j++)
                cps[i, j] = new Vec3(i, j, ((i + j) % 2 == 0 ? 0.5 : -0.5));

        var surf = CreateUniformSurface(3, 3, cps);

        var resU = SmoothSolver.Solve(null, new[] { surf }, new SmoothParameters { SmoothU = true, SmoothV = false, SmoothingFactor = 0.3 }, steps: 5);
        var resV = SmoothSolver.Solve(null, new[] { surf }, new SmoothParameters { SmoothU = false, SmoothV = true, SmoothingFactor = 0.3 }, steps: 5);
        var resNone = SmoothSolver.Solve(null, new[] { surf }, new SmoothParameters { SmoothU = false, SmoothV = false, SmoothingFactor = 0.3 }, steps: 5);

        Assert.False(resNone.Surfaces[0].WasModified);
        Assert.True(resU.Surfaces[0].WasModified);
        Assert.True(resV.Surfaces[0].WasModified);

        // Ridge constant along ALL V (including boundary j=0 and j=nV-1), sharp spike along U only.
        var bump = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
            for (int j = 0; j < nV; j++)
                bump[i, j] = new Vec3(i, j, i == 3 ? 2.0 : 0.0);

        var surfBump = CreateUniformSurface(3, 3, bump);
        var uOnly = SmoothSolver.Solve(null, new[] { surfBump }, new SmoothParameters { SmoothU = true, SmoothV = false, SmoothingFactor = 0.4 }, steps: 5);
        var vOnly = SmoothSolver.Solve(null, new[] { surfBump }, new SmoothParameters { SmoothU = false, SmoothV = true, SmoothingFactor = 0.4 }, steps: 5);

        // Along the constant-V ridge (i=3, j=3), V-only must leave Z strictly unchanged while U-only lowers it.
        double uDrop = System.Math.Abs(uOnly.Surfaces[0].Surface.ControlPoints[3, 3].Z - 2.0);
        double vDrop = System.Math.Abs(vOnly.Surfaces[0].Surface.ControlPoints[3, 3].Z - 2.0);
        Assert.True(uDrop > 0.2, $"Expected SmoothU to lower ridge significantly, drop={uDrop}");
        Assert.True(vDrop < 1e-10, $"Expected SmoothV to keep constant-V ridge unchanged, drop={vDrop}");
    }

    [Theory]
    [InlineData(SmoothBoundaryProtection.G0, 1)]
    [InlineData(SmoothBoundaryProtection.G1, 2)]
    [InlineData(SmoothBoundaryProtection.G2, 3)]
    public void Surface_FixedEdges_ZeroBoundaryDisplacement(SmoothBoundaryProtection protection, int lockWidth)
    {
        int nU = 9, nV = 9;
        var cps = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
            for (int j = 0; j < nV; j++)
                cps[i, j] = new Vec3(i, j, ((i + j) % 2 == 0 ? 1.0 : -1.0));

        var surf = CreateUniformSurface(3, 3, cps);
        var res = SmoothSolver.Solve(
            null,
            new[] { surf },
            new SmoothParameters { FixedEdges = true, BoundaryProtection = protection, SmoothingFactor = 0.4 },
            steps: 10);

        var outCps = res.Surfaces[0].Surface.ControlPoints;
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                bool onBoundaryBand = i < lockWidth || i >= nU - lockWidth || j < lockWidth || j >= nV - lockWidth;
                if (onBoundaryBand)
                    Assert.Equal(cps[i, j], outCps[i, j]);
            }
        }

        Assert.True(Vec3.Distance(cps[lockWidth, lockWidth], outCps[lockWidth, lockWidth]) > 1e-4);
    }

    [Fact]
    public void Surface_FixedEdgesFalse_PinsCornersAndSmoothsEdges()
    {
        int nU = 7, nV = 7;
        var cps = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                double z = 0.0;
                if (i == 3 && j == 0) z = 2.0; // bump on V=0 edge
                if (i == 0 && j == 3) z = -2.0; // bump on U=0 edge
                cps[i, j] = new Vec3(i, j, z);
            }
        }

        var surf = CreateUniformSurface(3, 3, cps);
        var res = SmoothSolver.Solve(
            null,
            new[] { surf },
            new SmoothParameters { FixedEdges = false, SmoothingFactor = 0.5 },
            steps: 10);

        var outCps = res.Surfaces[0].Surface.ControlPoints;

        // Four corners strictly pinned.
        Assert.Equal(cps[0, 0], outCps[0, 0]);
        Assert.Equal(cps[nU - 1, 0], outCps[nU - 1, 0]);
        Assert.Equal(cps[0, nV - 1], outCps[0, nV - 1]);
        Assert.Equal(cps[nU - 1, nV - 1], outCps[nU - 1, nV - 1]);

        // Non-corner boundary bumps smoothed significantly.
        Assert.True(System.Math.Abs(outCps[3, 0].Z) < 1.5);
        Assert.True(System.Math.Abs(outCps[0, 3].Z) < 1.5);
    }

    [Fact]
    public void Surface_EdgeInfluenceOne_ConvergesToCoonsGordonNet()
    {
        int nU = 7, nV = 7;
        var cps = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                double z = (i == 0 || i == nU - 1 || j == 0 || j == nV - 1)
                    ? 0.5 * System.Math.Sin(System.Math.PI * i / (nU - 1))
                    : 3.0; // strong interior spike
                cps[i, j] = new Vec3(i, j, z);
            }
        }

        var surf = CreateUniformSurface(3, 3, cps);
        double[] gU = BSplineBasis.ComputeGrevilleAbscissae(nU, surf.UDegree, surf.UKnots);
        double[] gV = BSplineBasis.ComputeGrevilleAbscissae(nV, surf.VDegree, surf.VKnots);
        var coons = SmoothSolver.ComputeCoonsGordonNet(cps, gU, gV);

        var resInf0 = SmoothSolver.Solve(null, new[] { surf },
            new SmoothParameters { FixedEdges = true, BoundaryProtection = SmoothBoundaryProtection.G0, EdgeInfluence = 0.0, SmoothingFactor = 1.0 },
            steps: 30);
        var resInf1 = SmoothSolver.Solve(null, new[] { surf },
            new SmoothParameters { FixedEdges = true, BoundaryProtection = SmoothBoundaryProtection.G0, EdgeInfluence = 1.0, SmoothingFactor = 1.0 },
            steps: 30);

        double maxErrInf1 = 0.0;
        double maxErrInf0 = 0.0;
        for (int i = 1; i < nU - 1; i++)
        {
            for (int j = 1; j < nV - 1; j++)
            {
                maxErrInf1 = System.Math.Max(maxErrInf1, Vec3.Distance(resInf1.Surfaces[0].Surface.ControlPoints[i, j], coons[i, j]));
                maxErrInf0 = System.Math.Max(maxErrInf0, Vec3.Distance(resInf0.Surfaces[0].Surface.ControlPoints[i, j], coons[i, j]));
            }
        }

        Assert.True(maxErrInf1 < 1e-4, $"Expected EdgeInfluence=1.0 to converge to Coons net, maxErr={maxErrInf1}");
        Assert.True(maxErrInf1 < maxErrInf0, $"Expected EdgeInfluence=1.0 ({maxErrInf1}) closer to Coons net than 0.0 ({maxErrInf0})");
    }

    [Fact]
    public void Undo_InterpolatesLinearlyBetweenOriginalAndSmoothed()
    {
        var cps = new[]
        {
            new Vec3(0, 0, 0), new Vec3(1, 0.5, 0), new Vec3(2, -1.2, 0),
            new Vec3(3, 1.1, 0), new Vec3(4, -0.4, 0), new Vec3(5, 0, 0)
        };
        var curve = CreateUniformCurve(3, cps);

        var r0 = SmoothSolver.Solve(new[] { curve }, null, new SmoothParameters { Undo = 0.0, SmoothingFactor = 0.5 }, steps: 10);
        var rHalf = SmoothSolver.Solve(new[] { curve }, null, new SmoothParameters { Undo = 0.5, SmoothingFactor = 0.5 }, steps: 10);
        var r1 = SmoothSolver.Solve(new[] { curve }, null, new SmoothParameters { Undo = 1.0, SmoothingFactor = 0.5 }, steps: 10);

        Assert.False(r0.Curves[0].WasModified);
        Assert.True(rHalf.Curves[0].WasModified);
        Assert.True(r1.Curves[0].WasModified);

        for (int i = 0; i < cps.Length; i++)
        {
            Vec3 expected = Vec3.Lerp(cps[i], r1.Curves[0].Curve.ControlPoints[i], 0.5);
            Assert.True(Vec3.Distance(expected, rHalf.Curves[0].Curve.ControlPoints[i]) < 1e-12);
        }
    }

    [Fact]
    public void Surface_TargetScopeHullRows_ModifiesOnlySelectedRow()
    {
        int nU = 7, nV = 7;
        var cps = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
            for (int j = 0; j < nV; j++)
                cps[i, j] = new Vec3(i, j, ((i + j) % 2 == 0 ? 1.0 : -1.0));

        var surf = CreateUniformSurface(3, 3, cps);
        var selected = new[] { new SmoothHullRowRef(0, SmoothHullDirection.U, 3) };

        var res = SmoothSolver.Solve(
            null,
            new[] { surf },
            new SmoothParameters { TargetScope = SmoothTargetScope.HullRows, SmoothingFactor = 0.5, FixedEdges = true, BoundaryProtection = SmoothBoundaryProtection.G0 },
            steps: 10,
            selectedHullRows: selected);

        var outCps = res.Surfaces[0].Surface.ControlPoints;
        bool selectedMoved = false;
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                if (j != 3)
                {
                    Assert.Equal(cps[i, j], outCps[i, j]);
                }
                else if (i > 0 && i < nU - 1 && Vec3.Distance(cps[i, j], outCps[i, j]) > 1e-4)
                {
                    selectedMoved = true;
                }
            }
        }
        Assert.True(selectedMoved);

        // Empty selection leaves surface unmodified.
        var resEmpty = SmoothSolver.Solve(
            null,
            new[] { surf },
            new SmoothParameters { TargetScope = SmoothTargetScope.HullRows },
            steps: 10,
            selectedHullRows: Array.Empty<SmoothHullRowRef>());
        Assert.False(resEmpty.Surfaces[0].WasModified);
    }

    [Fact]
    public void ClosedCurveAndClosedUSurface_MaintainSeamClosure()
    {
        int m = 12;
        var ring = new Vec3[m + 1];
        for (int i = 0; i < m; i++)
        {
            double a = 2.0 * System.Math.PI * i / m;
            double r = 5.0 + (i % 2 == 0 ? 0.4 : -0.4);
            ring[i] = new Vec3(r * System.Math.Cos(a), r * System.Math.Sin(a), 0.0);
        }
        ring[m] = ring[0];
        var closedCurve = CreateUniformCurve(3, ring);

        int nV = 5;
        var cyl = new Vec3[m + 1, nV];
        for (int i = 0; i <= m; i++)
            for (int j = 0; j < nV; j++)
                cyl[i, j] = new Vec3(ring[i].X, ring[i].Y, j * 2.0);
        var closedSurf = CreateUniformSurface(3, 3, cyl);

        var p = new SmoothParameters { SmoothingFactor = 0.6, FixedEdges = true, BoundaryProtection = SmoothBoundaryProtection.G0 };
        var res = SmoothSolver.Solve(new[] { closedCurve }, new[] { closedSurf }, p, steps: 15);

        var outCurve = res.Curves[0].Curve.ControlPoints;
        Assert.Equal(outCurve[0], outCurve[m]);
        Assert.True(Vec3.Distance(ring[0], outCurve[0]) > 1e-3, "Closed curve seam should be free to smooth cyclically.");

        var outSurf = res.Surfaces[0].Surface.ControlPoints;
        for (int j = 0; j < nV; j++)
            Assert.Equal(outSurf[0, j], outSurf[m, j]);
    }

    [Fact]
    public void RationalWeightsAndKnots_ArePreservedVerbatim()
    {
        var cps = new[]
        {
            new Vec3(0, 0, 0), new Vec3(1, 2, 0), new Vec3(2, -1, 0),
            new Vec3(3, 2, 0), new Vec3(4, 0, 0)
        };
        var weights = new[] { 1.0, 2.5, 0.7, 3.0, 1.0 };
        var curve = CreateUniformCurve(3, cps, weights);

        var res = SmoothSolver.Solve(new[] { curve }, null, new SmoothParameters { SmoothingFactor = 0.4 }, steps: 10);
        Assert.NotNull(res.Curves[0].Curve.Weights);
        Assert.Equal(weights, res.Curves[0].Curve.Weights);
        Assert.Equal(curve.Knots, res.Curves[0].Curve.Knots);
        Assert.Equal(curve.Degree, res.Curves[0].Curve.Degree);
    }

    [Fact]
    public void MaxSmoothingFactor_IsStableOver50Steps()
    {
        int n = 11;
        var cps = new Vec3[n];
        for (int i = 0; i < n; i++)
            cps[i] = new Vec3(i, (i % 2 == 0 ? 1.5 : -1.5), System.Math.Sin(i * 0.5));
        var curve = CreateUniformCurve(3, cps);

        var res = SmoothSolver.Solve(
            new[] { curve },
            null,
            new SmoothParameters { SmoothingFactor = SmoothParameters.MaxSmoothingFactor, FixedEdges = true },
            steps: 50);

        Assert.True(res.Success);
        foreach (var pt in res.Curves[0].Curve.ControlPoints)
        {
            Assert.True(pt.IsFinite);
            Assert.True(System.Math.Abs(pt.Y) < 2.0, $"Unexpected blow-up: Y={pt.Y}");
        }
    }

    [Fact]
    public void CheckDeviation_ComputesExactSampledDisplacement()
    {
        var cps = new[]
        {
            new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(2, 2, 0),
            new Vec3(3, 0, 0), new Vec3(4, 0, 0)
        };
        var curve = CreateUniformCurve(3, cps);

        var resOff = SmoothSolver.Solve(new[] { curve }, null,
            new SmoothParameters { CheckDeviation = false, SmoothingFactor = 0.5 }, steps: 10);
        var resOn = SmoothSolver.Solve(new[] { curve }, null,
            new SmoothParameters { CheckDeviation = true, SmoothingFactor = 0.5 }, steps: 10);

        Assert.Equal(0.0, resOff.Curves[0].MaxCurveDeviation);
        Assert.True(resOn.Curves[0].MaxCurveDeviation > 0.0);
        Assert.True(resOn.Curves[0].MaxCurveDeviation <= resOn.Curves[0].MaxCvDisplacement + 1e-9);
        Assert.Equal(resOn.Curves[0].MaxCurveDeviation,
            Vec3.Distance(resOn.Curves[0].MaxDeviationOriginalPoint, resOn.Curves[0].MaxDeviationMovedPoint),
            precision: 9);
    }
}
