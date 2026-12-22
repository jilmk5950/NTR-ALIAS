using System;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Extend;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Xunit;

namespace FreeformBlend.Core.Tests;

public class ExtendAlongEdgeSolverTests
{
    // -------------------------------------------------------------------------
    // Helpers
    // -------------------------------------------------------------------------

    /// <summary>
    /// Creates a degree 3x3 single-span doubly-curved Class-A arch surface.
    /// </summary>
    private static BSplineSurfaceData CreateDoublyCurvedArch(
        double uMin = 0.0, double uMax = 1.0,
        double vMin = 0.0, double vMax = 1.0,
        bool symmetricSides = false)
    {
        int deg = 3;
        var uKnots = BSplineBasis.RemapKnots(BSplineBasis.CreateClampedUniformKnots(deg, 1), uMin, uMax);
        var vKnots = BSplineBasis.RemapKnots(BSplineBasis.CreateClampedUniformKnots(deg, 1), vMin, vMax);
        var cps = new Vec3[4, 4];

        for (int i = 0; i < 4; i++)
        {
            double u = i / 3.0;
            for (int j = 0; j < 4; j++)
            {
                double v = j / 3.0;
                double x = u * 40.0;
                double y = v * 30.0;
                // Smooth crown in both U and V directions.
                double taper = symmetricSides ? 1.0 : (1.0 - 0.3 * v);
                double z = 5.0 * System.Math.Sin(System.Math.PI * u) * taper
                         + 4.0 * v * (1.0 - v);
                cps[i, j] = new Vec3(x, y, z);
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = deg,
            VDegree = deg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps
        };
    }

    /// <summary>
    /// Creates a multi-span cubic B-Spline surface (3 non-uniform V spans, 1 U span) with curved V-profile.
    /// </summary>
    private static BSplineSurfaceData CreateMultiSpanSurface()
    {
        int uDeg = 3;
        int vDeg = 3;
        var uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, 1);
        // 3 non-uniform V spans: knots at 0.3 and 0.7 -> 6 V control points.
        var vKnots = new double[] { 0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 1.0, 1.0, 1.0, 1.0 };
        int uCount = 4;
        int vCount = 6;
        var grevV = BSplineBasis.ComputeGrevilleAbscissae(vCount, vDeg, vKnots);
        var cps = new Vec3[uCount, vCount];

        for (int i = 0; i < uCount; i++)
        {
            double u = i / 3.0;
            for (int j = 0; j < vCount; j++)
            {
                double v = grevV[j];
                double x = u * 30.0;
                double y = v * 40.0;
                double z = 3.0 * v * v + 1.5 * System.Math.Sin(System.Math.PI * u);
                cps[i, j] = new Vec3(x, y, z);
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps
        };
    }

    /// <summary>
    /// Creates an exact rational quarter-cylinder NURBS surface (radius R = 20 along V, width 30 along U).
    /// </summary>
    private static BSplineSurfaceData CreateRationalQuarterCylinder(double radius = 20.0)
    {
        int uDeg = 1;
        int vDeg = 2;
        var uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, 1);
        var vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, 1);
        double wMid = System.Math.Sqrt(0.5);

        var cps = new Vec3[2, 3];
        var weights = new double[2, 3];

        for (int i = 0; i < 2; i++)
        {
            double x = i * 30.0;
            cps[i, 0] = new Vec3(x, radius, 0.0);
            cps[i, 1] = new Vec3(x, radius, radius);
            cps[i, 2] = new Vec3(x, 0.0, radius);

            weights[i, 0] = 1.0;
            weights[i, 1] = wMid;
            weights[i, 2] = 1.0;
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps,
            Weights = weights
        };
    }

    /// <summary>
    /// Creates a planar degree 3x3 tapered trapezoid in the XY plane (Z = 0) with 4 exact straight edges
    /// and unequal side edge lengths (S0 != S1).
    /// Corners:
    ///   (0, 0, 0) at (u=0, v=0)
    ///   (40, 0, 0) at (u=1, v=0)
    ///   (8, 20, 0) at (u=0, v=1)
    ///   (36, 35, 0) at (u=1, v=1)
    /// </summary>
    private static BSplineSurfaceData CreateTaperedTrapezoid(int degree = 3)
    {
        Vec3 p00 = new(0.0, 0.0, 0.0);
        Vec3 p10 = new(40.0, 0.0, 0.0);
        Vec3 p01 = new(8.0, 20.0, 0.0);
        Vec3 p11 = new(36.0, 35.0, 0.0);

        int n = degree + 1;
        var uKnots = BSplineBasis.CreateClampedUniformKnots(degree, 1);
        var vKnots = BSplineBasis.CreateClampedUniformKnots(degree, 1);
        var cps = new Vec3[n, n];

        for (int i = 0; i < n; i++)
        {
            double u = (double)i / degree;
            Vec3 bottom = Vec3.Lerp(p00, p10, u);
            Vec3 top = Vec3.Lerp(p01, p11, u);
            for (int j = 0; j < n; j++)
            {
                double v = (double)j / degree;
                cps[i, j] = Vec3.Lerp(bottom, top, v);
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = degree,
            VDegree = degree,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps
        };
    }

    private static double MaxStraightnessDeviation(BSplineSurfaceData surf, SurfaceBoundarySide side, int samples = 41)
    {
        var canonical = AlignCanonicalizer.ToCanonical(surf, side, out _);
        BSplineBasis.EvaluateSurfaceRational(canonical, 0.0, 0.0, out var a, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurfaceRational(canonical, 1.0, 0.0, out var b, out _, out _, out _, out _, out _);
        Vec3 ab = b - a;
        double abLen = ab.Length;
        Vec3 dir = ab / abLen;

        double maxDev = 0.0;
        for (int k = 0; k < samples; k++)
        {
            double u = (double)k / (samples - 1);
            BSplineBasis.EvaluateSurfaceRational(canonical, u, 0.0, out var pt, out _, out _, out _, out _, out _);
            Vec3 ap = pt - a;
            double proj = Vec3.Dot(ap, dir);
            Vec3 closest = a + dir * proj;
            double dev = Vec3.Distance(pt, closest);
            if (dev > maxDev)
                maxDev = dev;
        }
        return maxDev;
    }

    private static double MaxPlanarZDeviation(BSplineSurfaceData surf, int samples = 17)
    {
        double uMin = surf.UKnots[surf.UDegree];
        double uMax = surf.UKnots[surf.UCount];
        double vMin = surf.VKnots[surf.VDegree];
        double vMax = surf.VKnots[surf.VCount];

        double maxZ = 0.0;
        for (int i = 0; i < samples; i++)
        {
            double u = uMin + (uMax - uMin) * i / (samples - 1);
            for (int j = 0; j < samples; j++)
            {
                double v = vMin + (vMax - vMin) * j / (samples - 1);
                BSplineBasis.EvaluateSurfaceRational(surf, u, v, out var p, out _, out _, out _, out _, out _);
                double absZ = System.Math.Abs(p.Z);
                if (absZ > maxZ)
                    maxZ = absZ;
            }
        }
        return maxZ;
    }

    // -------------------------------------------------------------------------
    // 1. Proportional Extend & Shrink (Single-Span, Multi-Span, Rational, All 4 Sides)
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(SurfaceBoundarySide.SouthVMin, 10.0)]
    [InlineData(SurfaceBoundarySide.NorthVMax, 10.0)]
    [InlineData(SurfaceBoundarySide.WestUMin, 8.0)]
    [InlineData(SurfaceBoundarySide.EastUMax, 8.0)]
    [InlineData(SurfaceBoundarySide.SouthVMin, -8.0)]
    [InlineData(SurfaceBoundarySide.NorthVMax, -8.0)]
    public void ProportionalSingleSpan_PreservesOverlapGeometryAndArcLength(SurfaceBoundarySide side, double delta)
    {
        var orig = CreateDoublyCurvedArch(uMin: -2.0, uMax: 5.0, vMin: 1.0, vMax: 9.0, symmetricSides: true);
        var (origS0, origS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(orig, side);

        var parms = new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Percentage,
            StartPercentage = (delta / origS0) * 100.0,
            EndPercentage = (delta / origS0) * 100.0
        };

        var result = ExtendAlongEdgeSolver.Solve(orig, side, parms);
        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);
        Assert.True(result.IsProportional);

        var (newS0, newS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(result.Surface!, side);
        Assert.InRange(System.Math.Abs((newS0 - origS0) - result.AppliedStartDistance), 0.0, 1e-8);
        Assert.InRange(System.Math.Abs((newS1 - origS1) - result.AppliedEndDistance), 0.0, 1e-8);

        // Verify original knot domains were preserved by FromCanonical.
        Assert.InRange(System.Math.Abs(result.Surface!.UKnots[result.Surface.UDegree] - (-2.0)), 0.0, 1e-12);
        Assert.InRange(System.Math.Abs(result.Surface.UKnots[result.Surface.UCount] - 5.0), 0.0, 1e-12);
        Assert.InRange(System.Math.Abs(result.Surface.VKnots[result.Surface.VDegree] - 1.0), 0.0, 1e-12);
        Assert.InRange(System.Math.Abs(result.Surface.VKnots[result.Surface.VCount] - 9.0), 0.0, 1e-12);

        // Check exact opposite-edge invariance (canonical v = 1).
        var canOrig = AlignCanonicalizer.ToCanonical(orig, side, out _);
        var canNew = AlignCanonicalizer.ToCanonical(result.Surface, side, out _);
        for (int k = 0; k <= 20; k++)
        {
            double u = k / 20.0;
            BSplineBasis.EvaluateSurfaceRational(canOrig, u, 1.0, out var pOrig, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurfaceRational(canNew, u, 1.0, out var pNew, out _, out _, out _, out _, out _);
            Assert.True(Vec3.Distance(pOrig, pNew) < 1e-10, $"Opposite edge moved at u={u}");
        }
    }

    [Theory]
    [InlineData(12.0)]
    [InlineData(-15.0)]
    public void ProportionalMultiSpan_PreservesExactOverlapIdentityAndArcLength(double delta)
    {
        var orig = CreateMultiSpanSurface();
        var (origS0, _) = ExtendAlongEdgeSolver.ComputeSideArcLengths(orig, SurfaceBoundarySide.SouthVMin);

        var parms = new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = delta,
            EndDistance = delta
        };

        var result = ExtendAlongEdgeSolver.Solve(orig, SurfaceBoundarySide.SouthVMin, parms);
        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);
        Assert.True(result.IsProportional);

        var (newS0, newS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(result.Surface!, SurfaceBoundarySide.SouthVMin);
        Assert.InRange(System.Math.Abs((newS0 - origS0) - delta), 0.0, 1e-8);
        Assert.InRange(System.Math.Abs((newS1 - origS0) - delta), 0.0, 1e-8);

        // Verify < 1e-10 geometric identity on the overlap region!
        // For extend (delta > 0), orig v in [0, 1] maps to new vTilde = (v - a) / (1 - a) where a is found from interior knot ratio.
        // For shrink (delta < 0), new vTilde in [0, 1] maps to orig v = a + vTilde * (1 - a).
        double origK1 = orig.VKnots[orig.VDegree + 1]; // 0.3
        if (delta > 0.0)
        {
            double newK1 = result.Surface!.VKnots[result.Surface.VDegree + 1];
            // newK1 = (origK1 - a) / (1 - a) => a = (origK1 - newK1) / (1 - newK1)
            double a = (origK1 - newK1) / (1.0 - newK1);
            for (int iu = 0; iu <= 10; iu++)
            {
                double u = iu / 10.0;
                for (int iv = 0; iv <= 20; iv++)
                {
                    double vOrig = iv / 20.0;
                    double vNew = (vOrig - a) / (1.0 - a);
                    BSplineBasis.EvaluateSurfaceRational(orig, u, vOrig, out var pOrig, out _, out _, out _, out _, out _);
                    BSplineBasis.EvaluateSurfaceRational(result.Surface, u, vNew, out var pNew, out _, out _, out _, out _, out _);
                    Assert.True(Vec3.Distance(pOrig, pNew) < 1e-10,
                        $"Overlap mismatch at u={u}, vOrig={vOrig}: dist={Vec3.Distance(pOrig, pNew)}");
                }
            }
        }
        else
        {
            // Find exact a such that orig(0, a) == result(0, 0).
            BSplineBasis.EvaluateSurfaceRational(result.Surface!, 0.0, 0.0, out var newStart, out _, out _, out _, out _, out _);
            double origK2 = orig.VKnots[orig.VDegree + 2]; // 0.7
            double newLastInterior = result.Surface.VKnots[result.Surface.VCount - 1];
            double a = (origK2 - newLastInterior) / (1.0 - newLastInterior);

            for (int iu = 0; iu <= 10; iu++)
            {
                double u = iu / 10.0;
                for (int iv = 0; iv <= 20; iv++)
                {
                    double vNew = iv / 20.0;
                    double vOrig = a + vNew * (1.0 - a);
                    BSplineBasis.EvaluateSurfaceRational(orig, u, vOrig, out var pOrig, out _, out _, out _, out _, out _);
                    BSplineBasis.EvaluateSurfaceRational(result.Surface, u, vNew, out var pNew, out _, out _, out _, out _, out _);
                    Assert.True(Vec3.Distance(pOrig, pNew) < 1e-10,
                        $"Shrink overlap mismatch at u={u}, vNew={vNew}: dist={Vec3.Distance(pOrig, pNew)}");
                }
            }
        }
    }

    [Theory]
    [InlineData(5.0)]
    [InlineData(-10.0)]
    public void ProportionalRationalQuarterCylinder_PreservesExactCircleRadiusAndArcLength(double delta)
    {
        const double radius = 20.0;
        var orig = CreateRationalQuarterCylinder(radius);
        var (origS0, _) = ExtendAlongEdgeSolver.ComputeSideArcLengths(orig, SurfaceBoundarySide.SouthVMin);
        double expectedQuarterArc = 0.5 * System.Math.PI * radius;
        Assert.InRange(System.Math.Abs(origS0 - expectedQuarterArc), 0.0, 1e-9);

        var result = ExtendAlongEdgeSolver.Solve(orig, SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = delta,
            EndDistance = delta
        });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.NotNull(result.Surface);
        Assert.True(result.Surface!.IsRational);
        Assert.True(result.IsProportional);

        var (newS0, _) = ExtendAlongEdgeSolver.ComputeSideArcLengths(result.Surface, SurfaceBoundarySide.SouthVMin);
        Assert.InRange(System.Math.Abs((newS0 - origS0) - delta), 0.0, 1e-7);

        // Every point on the extended/shrunk rational cylinder must stay on the EXACT circle y^2 + z^2 = R^2!
        for (int iu = 0; iu <= 4; iu++)
        {
            double u = iu / 4.0;
            for (int iv = 0; iv <= 20; iv++)
            {
                double v = iv / 20.0;
                BSplineBasis.EvaluateSurfaceRational(result.Surface, u, v, out var p, out _, out _, out _, out _, out _);
                double r = System.Math.Sqrt(p.Y * p.Y + p.Z * p.Z);
                Assert.True(System.Math.Abs(r - radius) < 1e-10,
                    $"Rational cylinder radius drifted at u={u}, v={v}: r={r}");
            }
        }
    }

    // -------------------------------------------------------------------------
    // 2. Tapered Trapezoid: 4 Consecutive Unequal / Pivoted Extends & Shrinks
    // -------------------------------------------------------------------------

    [Fact]
    public void TaperedTrapezoid_FourConsecutiveUnequalExtendsAndShrinks_PreservesExactStraightEdgesAndPlanarity()
    {
        var surf = CreateTaperedTrapezoid(degree: 3);

        var steps = new[]
        {
            new ExtendParameters { Measurement = ExtendMeasurementMode.Distance, StartDistance = 12.0, EndDistance = 3.0 },
            new ExtendParameters { Measurement = ExtendMeasurementMode.Distance, StartDistance = 2.0, EndDistance = 14.0 },
            new ExtendParameters { Measurement = ExtendMeasurementMode.Distance, StartDistance = -7.0, EndDistance = -2.0 },
            new ExtendParameters { Measurement = ExtendMeasurementMode.Distance, StartDistance = 0.0, EndDistance = 9.0 }
        };

        for (int stepIdx = 0; stepIdx < steps.Length; stepIdx++)
        {
            var res = ExtendAlongEdgeSolver.Solve(surf, SurfaceBoundarySide.SouthVMin, steps[stepIdx]);
            Assert.True(res.Success, $"Step {stepIdx} failed: {res.ErrorMessage}");
            Assert.NotNull(res.Surface);
            Assert.False(res.IsProportional);

            surf = res.Surface!;

            // Verify all 4 boundary edges remain true straight lines (< 1e-9).
            foreach (SurfaceBoundarySide edge in Enum.GetValues<SurfaceBoundarySide>())
            {
                double straightErr = MaxStraightnessDeviation(surf, edge);
                Assert.True(straightErr < 1e-9,
                    $"Step {stepIdx} edge {edge} lost straightness: maxDev = {straightErr:E3}");
            }

            // Verify zero planar deviation across the entire surface.
            double zDev = MaxPlanarZDeviation(surf);
            Assert.True(zDev < 1e-9, $"Step {stepIdx} lost planarity: maxZ = {zDev:E3}");
        }
    }

    // -------------------------------------------------------------------------
    // 3. Doubly-Curved Class-A Arch Unequal / Pivoted Extend
    // -------------------------------------------------------------------------

    [Fact]
    public void DoublyCurvedArch_PivotedUnequalExtend_PreservesPivotOppositeEdgeAndArcLength()
    {
        var orig = CreateDoublyCurvedArch();
        var (origS0, origS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(orig, SurfaceBoundarySide.SouthVMin);

        // Pivot at Start (StartDistance = 0), extend End by +12.0.
        var res = ExtendAlongEdgeSolver.Solve(orig, SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = 0.0,
            EndDistance = 12.0,
            ActiveHandle = ExtendActiveHandle.End
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.NotNull(res.Surface);
        Assert.False(res.IsProportional);

        var solved = res.Surface!;
        var (newS0, newS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(solved, SurfaceBoundarySide.SouthVMin);

        // Start side (pivot) must be completely invariant.
        Assert.InRange(System.Math.Abs(newS0 - origS0), 0.0, 1e-10);
        for (int k = 0; k <= 20; k++)
        {
            double v = k / 20.0;
            BSplineBasis.EvaluateSurfaceRational(orig, 0.0, v, out var pOrig, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurfaceRational(solved, 0.0, v, out var pNew, out _, out _, out _, out _, out _);
            Assert.True(Vec3.Distance(pOrig, pNew) < 1e-10, $"Pivot side moved at v={v}");
        }

        // Opposite edge (v = 1) must be completely invariant.
        for (int k = 0; k <= 20; k++)
        {
            double u = k / 20.0;
            BSplineBasis.EvaluateSurfaceRational(orig, u, 1.0, out var pOrig, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurfaceRational(solved, u, 1.0, out var pNew, out _, out _, out _, out _, out _);
            Assert.True(Vec3.Distance(pOrig, pNew) < 1e-10, $"Opposite edge moved at u={u}");
        }

        // End side arc length must match +12.0 accurately.
        Assert.InRange(System.Math.Abs((newS1 - origS1) - 12.0), 0.0, 1e-6);

        // Natural curvature continuation: End side (u = 1) at v = 0 should follow the downward parabolic arch trend (Z < 0).
        BSplineBasis.EvaluateSurfaceRational(solved, 1.0, 0.0, out var endFrontPt, out _, out _, out _, out _, out _);
        Assert.True(endFrontPt.Z < -1.0, $"Expected natural curvature continuation (Z < -1), got Z={endFrontPt.Z}");
    }

    // -------------------------------------------------------------------------
    // 4. Distance vs Percentage Mode on Tapered Surface
    // -------------------------------------------------------------------------

    [Fact]
    public void TaperedTrapezoid_DistanceVsPercentageMode_BehavesDistinctly()
    {
        var trap = CreateTaperedTrapezoid(degree: 2);
        var (s0, s1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(trap, SurfaceBoundarySide.SouthVMin);
        Assert.True(System.Math.Abs(s0 - s1) > 5.0, "Fixture must have unequal side lengths.");

        // Equal Percentage (+50%, +50%) on straight-sided trapezoid => proportional parametric step (a0 == a1 == -0.5).
        var pctRes = ExtendAlongEdgeSolver.Solve(trap, SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Percentage,
            StartPercentage = 50.0,
            EndPercentage = 50.0
        });
        Assert.True(pctRes.Success);
        Assert.True(pctRes.IsProportional);
        Assert.InRange(System.Math.Abs(pctRes.AppliedStartDistance - 0.5 * s0), 0.0, 1e-8);
        Assert.InRange(System.Math.Abs(pctRes.AppliedEndDistance - 0.5 * s1), 0.0, 1e-8);
        Assert.InRange(System.Math.Abs(pctRes.AppliedStartPercentage - 50.0), 0.0, 1e-8);
        Assert.InRange(System.Math.Abs(pctRes.AppliedEndPercentage - 50.0), 0.0, 1e-8);

        // Equal Distance (+10, +10) on tapered trapezoid => unequal parametric step (a0 != a1), still exact straight edges.
        var distRes = ExtendAlongEdgeSolver.Solve(trap, SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = 10.0,
            EndDistance = 10.0
        });
        Assert.True(distRes.Success);
        Assert.False(distRes.IsProportional);
        Assert.InRange(System.Math.Abs(distRes.AppliedStartDistance - 10.0), 0.0, 1e-8);
        Assert.InRange(System.Math.Abs(distRes.AppliedEndDistance - 10.0), 0.0, 1e-8);
        Assert.True(MaxStraightnessDeviation(distRes.Surface!, SurfaceBoundarySide.SouthVMin) < 1e-9);
    }

    // -------------------------------------------------------------------------
    // 5. Simultaneous Mixed-Sign Extend/Shrink, -95% Shrink Safety Clamp, Zero-Delta & NearlyEquals
    // -------------------------------------------------------------------------

    [Fact]
    public void MixedSignExtendAndShrink_AndMaxShrinkClamp_WorkCleanlyOnSingleAndMultiSpan()
    {
        var surf = CreateTaperedTrapezoid(degree: 3);
        var (s0, s1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(surf, SurfaceBoundarySide.SouthVMin);

        // Simultaneous positive extend (+8.0) on Start and negative shrink (-6.0) on End preserves exact straight edges!
        var mixedRes = ExtendAlongEdgeSolver.Solve(surf, SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = 8.0,
            EndDistance = -6.0,
            ActiveHandle = ExtendActiveHandle.Start
        });
        Assert.True(mixedRes.Success, mixedRes.ErrorMessage);
        Assert.NotNull(mixedRes.Surface);
        Assert.False(mixedRes.IsProportional);
        Assert.InRange(System.Math.Abs(mixedRes.AppliedStartDistance - 8.0), 0.0, 1e-8);
        Assert.InRange(System.Math.Abs(mixedRes.AppliedEndDistance - (-6.0)), 0.0, 1e-8);
        foreach (SurfaceBoundarySide edge in Enum.GetValues<SurfaceBoundarySide>())
            Assert.True(MaxStraightnessDeviation(mixedRes.Surface!, edge) < 1e-9, $"Mixed-sign lost straightness on {edge}");
        Assert.True(MaxPlanarZDeviation(mixedRes.Surface!) < 1e-9);

        // Mixed-sign on a doubly-curved arch (Start shrink -9.563 + delta=+5 -> -4.563, End +5.0) preserves opposite edge & side arc lengths.
        var arch = CreateDoublyCurvedArch();
        var (archS0, archS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(arch, SurfaceBoundarySide.SouthVMin);
        var preparedArch = ExtendAlongEdgeSolver.Prepare(arch, SurfaceBoundarySide.SouthVMin);
        var archMixed = ExtendAlongEdgeSolver.Solve(preparedArch, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = -4.563,
            EndDistance = 5.0,
            ActiveHandle = ExtendActiveHandle.Middle
        });
        Assert.True(archMixed.Success, archMixed.ErrorMessage);
        var (newArchS0, newArchS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(archMixed.Surface!, SurfaceBoundarySide.SouthVMin);
        Assert.InRange(System.Math.Abs((newArchS0 - archS0) - (-4.563)), 0.0, 1e-6);
        Assert.InRange(System.Math.Abs((newArchS1 - archS1) - 5.0), 0.0, 1e-6);

        // Mixed-sign on a multi-span curved surface (Start extend +6.0, End shrink -8.0).
        var multi = CreateMultiSpanSurface();
        var (multiS0, multiS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(multi, SurfaceBoundarySide.SouthVMin);
        var multiMixed = ExtendAlongEdgeSolver.Solve(multi, SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = 6.0,
            EndDistance = -8.0
        });
        Assert.True(multiMixed.Success, multiMixed.ErrorMessage);
        var (newMultiS0, newMultiS1) = ExtendAlongEdgeSolver.ComputeSideArcLengths(multiMixed.Surface!, SurfaceBoundarySide.SouthVMin);
        Assert.InRange(System.Math.Abs((newMultiS0 - multiS0) - 6.0), 0.0, 1e-5);
        Assert.InRange(System.Math.Abs((newMultiS1 - multiS1) - (-8.0)), 0.0, 1e-5);

        // Extreme negative shrink (-200%) => clamped safely to -95%.
        var shrinkRes = ExtendAlongEdgeSolver.Solve(surf, SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Percentage,
            StartPercentage = -200.0,
            EndPercentage = -200.0
        });
        Assert.True(shrinkRes.Success);
        Assert.InRange(System.Math.Abs(shrinkRes.AppliedStartPercentage - (-95.0)), 0.0, 1e-6);
        Assert.InRange(System.Math.Abs(shrinkRes.AppliedEndPercentage - (-95.0)), 0.0, 1e-6);
        Assert.InRange(System.Math.Abs(shrinkRes.AppliedStartDistance - (-0.95 * s0)), 0.0, 1e-6);
        Assert.InRange(System.Math.Abs(shrinkRes.AppliedEndDistance - (-0.95 * s1)), 0.0, 1e-6);

        // Zero-delta returns lossless clone.
        var zeroRes = ExtendAlongEdgeSolver.Solve(surf, SurfaceBoundarySide.SouthVMin, ExtendParameters.Default);
        Assert.True(zeroRes.Success);
        Assert.NotSame(surf, zeroRes.Surface);
        Assert.Equal(surf.ControlPoints[0, 0], zeroRes.Surface!.ControlPoints[0, 0]);

        // Value equality helper check.
        var p1 = new ExtendParameters { StartDistance = 1.0, EndDistance = 2.0 };
        var p2 = new ExtendParameters { StartDistance = 1.0 + 1e-12, EndDistance = 2.0 };
        var p3 = new ExtendParameters { StartDistance = 1.1, EndDistance = 2.0 };
        Assert.True(p1.NearlyEquals(p2));
        Assert.False(p1.NearlyEquals(p3));
    }

    // -------------------------------------------------------------------------
    // 6. Inter Continuity Check Evaluator (Pass & Fail Scenarios)
    // -------------------------------------------------------------------------

    [Fact]
    public void InterContinuityEvaluator_DetectsPassAndFailSeams()
    {
        // Split a smooth doubly-curved arch along U = 0.5 into two exact C2-continuous adjacent patches.
        var arch = CreateDoublyCurvedArch();
        var patches = BSplineBasis.SplitSurfaceU(arch, new[] { 0.5 });
        Assert.Equal(2, patches.Count);

        // Case A: Extend both patches proportionally by +8.0 -> shared seam remains G0/G1/G2 continuous.
        var ext0 = ExtendAlongEdgeSolver.Solve(patches[0], SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = 8.0,
            EndDistance = 8.0
        });
        var ext1 = ExtendAlongEdgeSolver.Solve(patches[1], SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = 8.0,
            EndDistance = 8.0
        });
        Assert.True(ext0.Success && ext1.Success);

        var passSeams = ExtendInterContinuityEvaluator.Evaluate(
            new[] { ext0.Surface!, ext1.Surface! },
            new[] { SurfaceBoundarySide.SouthVMin, SurfaceBoundarySide.SouthVMin });

        Assert.Single(passSeams);
        Assert.Equal(0, passSeams[0].FirstSurfaceIndex);
        Assert.Equal(1, passSeams[0].SecondSurfaceIndex);
        Assert.True(passSeams[0].PassedG0, $"Expected G0 pass, posErr={passSeams[0].Metrics.MaxPositionError}");
        Assert.True(passSeams[0].PassedG1, $"Expected G1 pass, tanErr={passSeams[0].Metrics.MaxTangentAngleDeg}");
        Assert.True(passSeams[0].PassedG2, $"Expected G2 pass, curvAlias={passSeams[0].Metrics.MaxCurvatureAliasError}");
        Assert.True(passSeams[0].PassedOverall);

        // Case B: Extend patch 0 by +8.0 and patch 1 by +2.0 -> G0 gap opens at seam front corner!
        var ext1Short = ExtendAlongEdgeSolver.Solve(patches[1], SurfaceBoundarySide.SouthVMin, new ExtendParameters
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = 2.0,
            EndDistance = 2.0
        });
        Assert.True(ext1Short.Success);

        var gapSeams = ExtendInterContinuityEvaluator.Evaluate(
            new[] { ext0.Surface!, ext1Short.Surface! },
            new[] { SurfaceBoundarySide.SouthVMin, SurfaceBoundarySide.SouthVMin });

        Assert.Single(gapSeams);
        Assert.False(gapSeams[0].PassedG0);
        Assert.False(gapSeams[0].PassedOverall);
        Assert.True(gapSeams[0].Metrics.MaxPositionError > 1.0);

        // Case C: Two planar patches joined at a 30-degree dihedral kink -> G0 passes, G1 fails!
        var flatLeft = CreateTaperedTrapezoid(degree: 1);
        // Build a matching right patch sharing flatLeft's East edge: (40,0,0)->(36,35,0), tilted 30 deg in Z.
        double rad = 30.0 * System.Math.PI / 180.0;
        double dx = 20.0 * System.Math.Cos(rad);
        double dz = 20.0 * System.Math.Sin(rad);
        var tiltedRight = new BSplineSurfaceData
        {
            UDegree = 1,
            VDegree = 1,
            UKnots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            VKnots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            ControlPoints = new Vec3[,]
            {
                { new(40.0, 0.0, 0.0), new(36.0, 35.0, 0.0) },
                { new(40.0 + dx, 0.0, dz), new(36.0 + dx, 35.0, dz) }
            }
        };

        var kinkSeams = ExtendInterContinuityEvaluator.Evaluate(
            new[] { flatLeft, tiltedRight },
            new[] { SurfaceBoundarySide.SouthVMin, SurfaceBoundarySide.SouthVMin });

        Assert.Single(kinkSeams);
        Assert.True(kinkSeams[0].PassedG0);
        Assert.False(kinkSeams[0].PassedG1);
        Assert.InRange(kinkSeams[0].Metrics.MaxTangentAngleDeg, 25.0, 35.0);
        Assert.False(kinkSeams[0].PassedOverall);
    }
}
