using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.SymmetricModeling;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class SymmetricModelingSolverTests
{
    private static BSplineCurveData CreateOpenCubicCurve(Vec3[] cps, double[]? knots = null, double[]? weights = null)
    {
        int n = cps.Length;
        int deg = System.Math.Min(3, n - 1);
        knots ??= BuildClampedUniformKnots(n, deg);
        return new BSplineCurveData
        {
            Degree = deg,
            ControlPoints = cps,
            Knots = knots,
            Weights = weights
        };
    }

    private static double[] BuildClampedUniformKnots(int cvCount, int degree)
    {
        int m = cvCount + degree + 1;
        var knots = new double[m];
        int interior = m - 2 * (degree + 1);
        for (int i = 0; i <= degree; i++)
            knots[i] = 0.0;
        for (int i = 1; i <= interior; i++)
            knots[degree + i] = (double)i / (interior + 1);
        for (int i = m - degree - 1; i < m; i++)
            knots[i] = 1.0;
        return knots;
    }

    private static BSplineSurfaceData CreateSurface(Vec3[,] cps, int uDeg = 3, int vDeg = 3, double[,]? weights = null)
    {
        int nu = cps.GetLength(0);
        int nv = cps.GetLength(1);
        uDeg = System.Math.Min(uDeg, nu - 1);
        vDeg = System.Math.Min(vDeg, nv - 1);
        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = BuildClampedUniformKnots(nu, uDeg),
            VKnots = BuildClampedUniformKnots(nv, vDeg),
            ControlPoints = cps,
            Weights = weights
        };
    }

    [Fact]
    public void SolveInitialCurve_EvenCvs_MirrorsMasterSideToSlaveSide()
    {
        var input = CreateOpenCubicCurve(new[]
        {
            new Vec3(0.0, 10.0, 2.0),
            new Vec3(1.0, 4.0, 5.0),
            new Vec3(1.5, -3.0, 4.0),   // Asymmetric
            new Vec3(0.5, -12.0, 1.0)   // Asymmetric
        });

        var startRes = SymmetricModelingSolver.SolveInitialCurve(input, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start);
        Assert.True(startRes.Success);
        Assert.NotNull(startRes.Curve);
        Assert.False(startRes.IsAlreadySymmetric);
        Assert.Equal(input.ControlPoints[0], startRes.Curve!.ControlPoints[0]);
        Assert.Equal(input.ControlPoints[1], startRes.Curve.ControlPoints[1]);
        Assert.True((startRes.Curve.ControlPoints[2] - new Vec3(1.0, -4.0, 5.0)).Length < 1e-9);
        Assert.True((startRes.Curve.ControlPoints[3] - new Vec3(0.0, -10.0, 2.0)).Length < 1e-9);

        // Flip master side -> End drives Start
        var endRes = SymmetricModelingSolver.SolveInitialCurve(input, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.End);
        Assert.True(endRes.Success);
        Assert.Equal(input.ControlPoints[3], endRes.Curve!.ControlPoints[3]);
        Assert.Equal(input.ControlPoints[2], endRes.Curve.ControlPoints[2]);
        Assert.True((endRes.Curve.ControlPoints[0] - new Vec3(0.5, 12.0, 1.0)).Length < 1e-9);
        Assert.True((endRes.Curve.ControlPoints[1] - new Vec3(1.5, 3.0, 4.0)).Length < 1e-9);
    }

    [Fact]
    public void SolveInitialCurve_OddCvs_ProjectsCenterCvOntoPlane_AndMirrorsWeights()
    {
        var input = CreateOpenCubicCurve(
            new[]
            {
                new Vec3(0.0, 10.0, 1.0),
                new Vec3(0.0, 5.0, 4.0),
                new Vec3(0.0, 1.7, 6.0),  // Off-plane center CV
                new Vec3(0.0, -4.0, 3.0),
                new Vec3(0.0, -9.0, 2.0)
            },
            weights: new[] { 1.0, 2.5, 1.5, 0.8, 1.0 });

        var res = SymmetricModelingSolver.SolveInitialCurve(input, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start);
        Assert.True(res.Success);
        Assert.NotNull(res.Curve);
        // Center CV projected onto Y=0
        Assert.True((res.Curve!.ControlPoints[2] - new Vec3(0.0, 0.0, 6.0)).Length < 1e-9);
        // Weight mirrored from index 1 -> index 3
        Assert.Equal(2.5, res.Curve.Weights![3], 9);
        Assert.Equal(1.5, res.Curve.Weights[2], 9);

        // Re-running on already symmetric output yields IsAlreadySymmetric = true
        var second = SymmetricModelingSolver.SolveInitialCurve(res.Curve, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start);
        Assert.True(second.IsAlreadySymmetric);
        Assert.True(second.MaxCvDeviation < 1e-9);
    }

    [Fact]
    public void SolveInitialCurve_AsymmetricInteriorKnots_SymmetrizesKnots()
    {
        var input = CreateOpenCubicCurve(
            new[]
            {
                new Vec3(0.0, 10.0, 0.0),
                new Vec3(0.0, 6.0, 2.0),
                new Vec3(0.0, 2.0, 3.0),
                new Vec3(0.0, -2.0, 3.0),
                new Vec3(0.0, -6.0, 2.0),
                new Vec3(0.0, -10.0, 0.0)
            },
            knots: new[] { 0.0, 0.0, 0.0, 0.0, 0.2, 0.7, 1.0, 1.0, 1.0, 1.0 });

        var res = SymmetricModelingSolver.SolveInitialCurve(input, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start);
        Assert.True(res.Success);
        Assert.True(res.KnotsModified);
        Assert.Equal(0.2, res.Curve!.Knots[4], 9);
        Assert.Equal(0.8, res.Curve.Knots[5], 9);
    }

    [Fact]
    public void CreatePlaneFromTwoPoints_MatchesRhinoMirrorPerpendicularToCPlane()
    {
        // 45-degree axis in XY plane (CPlane normal = +Z)
        bool ok = SymmetricModelingSolver.TryCreatePlaneFromTwoPoints(
            new Vec3(0.0, 0.0, 0.0),
            new Vec3(10.0, 10.0, 0.0),
            Vec3.ZAxis,
            Vec3.XAxis,
            Vec3.YAxis,
            out SymmetryPlaneSpec plane);

        Assert.True(ok);
        // Point (10, 0, 5) mirrored across y = x should become (0, 10, 5)
        Vec3 mirrored = plane.MirrorPoint(new Vec3(10.0, 0.0, 5.0));
        Assert.True((mirrored - new Vec3(0.0, 10.0, 5.0)).Length < 1e-9);
    }

    [Fact]
    public void CreatePlaneFromThreePoints_ArbitraryTiltedPlane()
    {
        bool ok = SymmetricModelingSolver.TryCreatePlaneFromThreePoints(
            new Vec3(2.0, 0.0, 0.0),
            new Vec3(2.0, 10.0, 0.0),
            new Vec3(2.0, 0.0, 10.0),
            out SymmetryPlaneSpec plane);

        Assert.True(ok);
        // Plane x = 2: mirroring (5, 3, 7) gives (-1, 3, 7)
        Vec3 mirrored = plane.MirrorPoint(new Vec3(5.0, 3.0, 7.0));
        Assert.True((mirrored - new Vec3(-1.0, 3.0, 7.0)).Length < 1e-9);
    }

    [Fact]
    public void SolveInitialSurface_AutoDetectsUOrVAxis()
    {
        // Surface straddling Y=0 along V (U runs along X, V runs from +10 to -10)
        var cps = new Vec3[4, 5];
        for (int i = 0; i < 4; i++)
        {
            double x = i * 5.0;
            cps[i, 0] = new Vec3(x, 10.0, 1.0);
            cps[i, 1] = new Vec3(x, 5.0, 3.0);
            cps[i, 2] = new Vec3(x, 0.5, 4.0);   // slightly off Y=0
            cps[i, 3] = new Vec3(x, -4.0, 2.5);  // asymmetric
            cps[i, 4] = new Vec3(x, -9.0, 0.5);  // asymmetric
        }

        var srf = CreateSurface(cps);
        var res = SymmetricModelingSolver.SolveInitialSurface(
            srf, SymmetryPlaneSpec.WorldXZ, SymmetryAxisDirection.Auto, SymmetryMasterSide.Start);

        Assert.True(res.Success);
        Assert.Equal(SymmetryAxisDirection.V, res.ResolvedAxis);
        for (int i = 0; i < 4; i++)
        {
            Assert.True(System.Math.Abs(res.Surface!.ControlPoints[i, 2].Y) < 1e-9);
            Assert.True((res.Surface.ControlPoints[i, 3] - new Vec3(i * 5.0, -5.0, 3.0)).Length < 1e-9);
            Assert.True((res.Surface.ControlPoints[i, 4] - new Vec3(i * 5.0, -10.0, 1.0)).Length < 1e-9);
        }
    }

    [Fact]
    public void SolveIncrementalCurveEdit_BidirectionalCvSculpting()
    {
        var initial = CreateOpenCubicCurve(new[]
        {
            new Vec3(0.0, 10.0, 0.0),
            new Vec3(0.0, 5.0, 3.0),
            new Vec3(0.0, 0.0, 5.0),
            new Vec3(0.0, -5.0, 3.0),
            new Vec3(0.0, -10.0, 0.0)
        });

        // Edit 1: Move CV[1] (Start side) -> CV[3] (End side) must mirror automatically
        var edit1Cps = (Vec3[])initial.ControlPoints.Clone();
        edit1Cps[1] = new Vec3(1.0, 6.0, 7.0);
        var edit1 = CreateOpenCubicCurve(edit1Cps, initial.Knots, initial.Weights);

        var res1 = SymmetricModelingSolver.SolveIncrementalCurveEdit(
            initial, edit1, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start, planeFollowsObject: true);
        Assert.True(res1.Success);
        Assert.False(res1.PlaneTransformedByRigidMove);
        Assert.True((res1.Curve!.ControlPoints[1] - new Vec3(1.0, 6.0, 7.0)).Length < 1e-9);
        Assert.True((res1.Curve.ControlPoints[3] - new Vec3(1.0, -6.0, 7.0)).Length < 1e-9);

        // Edit 2: Now move CV[4] (End side) -> CV[0] (Start side) must mirror automatically!
        var edit2Cps = (Vec3[])res1.Curve.ControlPoints.Clone();
        edit2Cps[4] = new Vec3(-2.0, -14.0, 4.0);
        var edit2 = CreateOpenCubicCurve(edit2Cps, res1.Curve.Knots, res1.Curve.Weights);

        var res2 = SymmetricModelingSolver.SolveIncrementalCurveEdit(
            res1.Curve, edit2, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start, planeFollowsObject: true);
        Assert.True(res2.Success);
        Assert.False(res2.PlaneTransformedByRigidMove);
        Assert.True((res2.Curve!.ControlPoints[4] - new Vec3(-2.0, -14.0, 4.0)).Length < 1e-9);
        Assert.True((res2.Curve.ControlPoints[0] - new Vec3(-2.0, 14.0, 4.0)).Length < 1e-9);

        // Edit 3: Move center CV[2] off-plane -> snapped back onto Y=0, keeping X and Z
        var edit3Cps = (Vec3[])res2.Curve.ControlPoints.Clone();
        edit3Cps[2] = new Vec3(3.0, 2.5, 9.0);
        var edit3 = CreateOpenCubicCurve(edit3Cps, res2.Curve.Knots, res2.Curve.Weights);

        var res3 = SymmetricModelingSolver.SolveIncrementalCurveEdit(
            res2.Curve, edit3, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start, planeFollowsObject: true);
        Assert.True(res3.Success);
        Assert.True((res3.Curve!.ControlPoints[2] - new Vec3(3.0, 0.0, 9.0)).Length < 1e-9);
    }

    [Fact]
    public void SolveIncrementalCurveEdit_WholeObjectTranslationAndRotation_TransformsPlaneWhenEnabled()
    {
        var initial = CreateOpenCubicCurve(new[]
        {
            new Vec3(0.0, 10.0, 0.0),
            new Vec3(2.0, 5.0, 4.0),
            new Vec3(2.0, -5.0, 4.0),
            new Vec3(0.0, -10.0, 0.0)
        });

        // Translate entire curve by (0, +25, 10)
        var movedCps = new Vec3[4];
        for (int i = 0; i < 4; i++)
            movedCps[i] = initial.ControlPoints[i] + new Vec3(0.0, 25.0, 10.0);
        var moved = CreateOpenCubicCurve(movedCps, initial.Knots, initial.Weights);

        var followRes = SymmetricModelingSolver.SolveIncrementalCurveEdit(
            initial, moved, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start, planeFollowsObject: true);
        Assert.True(followRes.Success);
        Assert.True(followRes.PlaneTransformedByRigidMove);
        Assert.Equal(25.0, followRes.ResolvedPlane.Origin.Y, 6);
        Assert.True(followRes.MaxCvDeviation < 1e-6);

        // Rotate entire curve 90 deg around Z axis: (x, y, z) -> (-y, x, z), so Y=0 plane becomes X=0 plane!
        var rotCps = new Vec3[4];
        for (int i = 0; i < 4; i++)
        {
            Vec3 p = initial.ControlPoints[i];
            rotCps[i] = new Vec3(-p.Y, p.X, p.Z);
        }
        var rotated = CreateOpenCubicCurve(rotCps, initial.Knots, initial.Weights);

        var rotRes = SymmetricModelingSolver.SolveIncrementalCurveEdit(
            initial, rotated, SymmetryPlaneSpec.WorldXZ, SymmetryMasterSide.Start, planeFollowsObject: true);
        Assert.True(rotRes.Success);
        Assert.True(rotRes.PlaneTransformedByRigidMove);
        Assert.True(System.Math.Abs(System.Math.Abs(rotRes.ResolvedPlane.UnitNormal().X) - 1.0) < 1e-6);
        Assert.True(rotRes.MaxCvDeviation < 1e-6);
    }

    [Fact]
    public void SolveIncrementalSurfaceEdit_BidirectionalCvSculpting()
    {
        var cps = new Vec3[4, 4];
        for (int i = 0; i < 4; i++)
        {
            double x = i * 5.0;
            cps[i, 0] = new Vec3(x, 10.0, 0.0);
            cps[i, 1] = new Vec3(x, 3.0, 2.0);
            cps[i, 2] = new Vec3(x, -3.0, 2.0);
            cps[i, 3] = new Vec3(x, -10.0, 0.0);
        }
        var initial = CreateSurface(cps);

        // Drag single CV on End side (i=2, j=3)
        var editedCps = (Vec3[,])cps.Clone();
        editedCps[2, 3] = new Vec3(10.0, -13.0, 5.0);
        var edited = CreateSurface(editedCps, initial.UDegree, initial.VDegree, initial.Weights);

        var res = SymmetricModelingSolver.SolveIncrementalSurfaceEdit(
            initial, edited, SymmetryPlaneSpec.WorldXZ, SymmetryAxisDirection.V, SymmetryMasterSide.Start, planeFollowsObject: true);

        Assert.True(res.Success);
        Assert.False(res.PlaneTransformedByRigidMove);
        Assert.True((res.Surface!.ControlPoints[2, 0] - new Vec3(10.0, 13.0, 5.0)).Length < 1e-9);
        Assert.True((res.Surface.ControlPoints[2, 3] - new Vec3(10.0, -13.0, 5.0)).Length < 1e-9);
    }
}
