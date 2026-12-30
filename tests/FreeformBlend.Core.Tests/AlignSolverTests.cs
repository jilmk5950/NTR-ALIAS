using System;
using System.Diagnostics;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class AlignSolverTests
{
    // -------------------------------------------------------------------------
    // Test Geometry Factories
    // -------------------------------------------------------------------------

    /// <summary>
    /// Creates a flat or gently curved B-Spline surface on x in [x0, x1], y in [y0, y1]
    /// with optional z-profile function z(u, v) and optional rational weights.
    /// </summary>
    private static BSplineSurfaceData CreateGridSurface(
        int uDeg,
        int uSpans,
        int vDeg,
        int vSpans,
        double x0,
        double x1,
        double y0,
        double y1,
        Func<double, double, double>? zFunc = null,
        double[]? customUKnots = null,
        double[]? customVKnots = null,
        Func<int, int, double>? weightFunc = null)
    {
        int nU = uDeg + uSpans;
        int nV = vDeg + vSpans;
        var uKnots = customUKnots ?? BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
        var vKnots = customVKnots ?? BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);

        var normU = BSplineBasis.NormalizeKnots(uKnots, uDeg, nU, out _, out _);
        var normV = BSplineBasis.NormalizeKnots(vKnots, vDeg, nV, out _, out _);
        var gU = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, normU);
        var gV = BSplineBasis.ComputeGrevilleAbscissae(nV, vDeg, normV);

        var cps = new Vec3[nU, nV];
        double[,]? weights = weightFunc != null ? new double[nU, nV] : null;

        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                double u = gU[i];
                double v = gV[j];
                double x = x0 + (x1 - x0) * u;
                double y = y0 + (y1 - y0) * v;
                double z = zFunc != null ? zFunc(u, v) : 0.0;
                cps[i, j] = new Vec3(x, y, z);
                if (weights != null && weightFunc != null)
                    weights[i, j] = weightFunc(i, j);
            }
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
    /// Builds an <see cref="AlignMasterBoundary"/> by sampling the v = 0 boundary of a master B-Spline surface
    /// whose interior extends into +v (so outward cross-tangent into slave points along -v).
    /// Also extracts an exact <see cref="UntrimmedIsoStrip"/> when <paramref name="includeStrip"/> is true.
    /// </summary>
    private static AlignMasterBoundary BuildMasterFromSurfaceV0(
        BSplineSurfaceData masterSurf,
        int sampleCount = 65,
        bool includeStrip = true,
        Vec3? adjacentStart = null,
        Vec3? adjacentEnd = null)
    {
        var normU = BSplineBasis.NormalizeKnots(masterSurf.UKnots, masterSurf.UDegree, masterSurf.UCount, out double uMin, out double uMax);
        var normV = BSplineBasis.NormalizeKnots(masterSurf.VKnots, masterSurf.VDegree, masterSurf.VCount, out double vMin, out double vMax);
        var normSurf = new BSplineSurfaceData
        {
            UDegree = masterSurf.UDegree,
            VDegree = masterSurf.VDegree,
            UKnots = normU,
            VKnots = normV,
            ControlPoints = masterSurf.ControlPoints,
            Weights = masterSurf.Weights
        };

        var samples = new EdgeSample[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            BSplineBasis.EvaluateSurfaceRational(normSurf, u, 0.0, out Vec3 p, out Vec3 su, out Vec3 sv, out Vec3 suu, out Vec3 suv, out Vec3 svv);

            // Master interior goes along +sv, so outward into slave goes along -sv.
            Vec3 e = su.UnitizeOrDefault(Vec3.XAxis);
            Vec3 n = Vec3.Cross(su, -sv).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 c = Vec3.Cross(n, e).UnitizeOrDefault(-sv.UnitizeOrDefault(Vec3.YAxis));
            if (Vec3.Dot(c, -sv) < 0.0)
            {
                n = -n;
                c = -c;
            }

            // Compute exact 2nd fundamental form in orthonormal frame (e, c) from (su, -sv).
            // Let a1 = su = s11*e + s12*c, a2 = -sv = s21*e + s22*c.
            double L = Vec3.Dot(suu, n);
            double M = Vec3.Dot(-suv, n); // d/du(-sv)
            double N = Vec3.Dot(svv, n);  // d^2/d(-v)^2

            double a11 = Vec3.Dot(su, e), a12 = Vec3.Dot(su, c);
            double a21 = Vec3.Dot(-sv, e), a22 = Vec3.Dot(-sv, c);
            double det = a11 * a22 - a12 * a21;
            double invDet = System.Math.Abs(det) > 1e-12 ? 1.0 / det : 1.0;

            // Inverse Jacobian mapping (te, tc) -> (du, dw) where w = -v.
            double j11 = a22 * invDet, j12 = -a21 * invDet;
            double j21 = -a12 * invDet, j22 = a11 * invDet;

            double kappaEE = L * j11 * j11 + 2.0 * M * j11 * j21 + N * j21 * j21;
            double kappaEC = L * j11 * j12 + M * (j11 * j22 + j12 * j21) + N * j21 * j22;
            double kappaCC = L * j12 * j12 + 2.0 * M * j12 * j22 + N * j22 * j22;

            // Cross curvature rate along outward direction (-sv).
            double rate = 0.0;
            double svLen = sv.Length;
            if (normSurf.VDegree >= 3 && svLen > 1e-9)
            {
                Vec3 svvvOut = -BSplineBasis.EvaluateSurfaceRationalVvv(normSurf, u, 0.0);
                Vec3 svOut = -sv;
                double kOut = Vec3.Dot(svv, n) / (svLen * svLen);
                Vec3 tanDir = svOut.ProjectOntoPlane(n).UnitizeOrDefault(c);
                double te = Vec3.Dot(tanDir, e), tc = Vec3.Dot(tanDir, c);
                double hand = Vec3.Dot(Vec3.Cross(n, e), c) >= 0.0 ? 1.0 : -1.0;
                double tauG = hand * ((kappaCC - kappaEE) * te * tc + kappaEC * (te * te - tc * tc));
                double torsionTerm = 3.0 * tauG * Vec3.Dot(svv, Vec3.Cross(n, svOut));
                rate = (Vec3.Dot(svvvOut, n) - 3.0 * kOut * Vec3.Dot(svOut, svv) - torsionTerm) / (svLen * svLen * svLen);
            }

            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: p,
                EdgeTangent: e,
                CrossTangent: c,
                SurfaceNormal: n,
                KappaEE: kappaEE,
                KappaEC: kappaEC,
                KappaCC: kappaCC,
                HasSurface: true,
                CrossCurvatureRate: rate,
                IsoCrossDirection: (-sv).UnitizeOrDefault(c));
        }

        UntrimmedIsoStrip? strip = null;
        if (includeStrip && !normSurf.IsRational)
        {
            BSplineBasis.EvaluateStartDerivativeCoefficients(
                normSurf.VCount, normSurf.VDegree, normSurf.VKnots,
                out double c11, out double c21, out double c22,
                out double c31, out double c32, out double c33);

            int nU = normSurf.UCount;
            var r0 = new Vec3[nU];
            var r1 = new Vec3[nU];
            var r2 = normSurf.VCount >= 3 ? new Vec3[nU] : null;
            var r3 = normSurf.VCount >= 4 ? new Vec3[nU] : null;
            for (int i = 0; i < nU; i++)
            {
                r0[i] = normSurf.ControlPoints[i, 0];
                r1[i] = normSurf.ControlPoints[i, 1];
                if (r2 != null) r2[i] = normSurf.ControlPoints[i, 2];
                if (r3 != null) r3[i] = normSurf.ControlPoints[i, 3];
            }

            strip = new UntrimmedIsoStrip
            {
                AlongDegree = normSurf.UDegree,
                AlongSpans = normSurf.USpans,
                IsAlongUniform = true,
                AlongKnots = (double[])normSurf.UKnots.Clone(),
                CrossC11 = c11,
                CrossC21 = c21,
                CrossC22 = c22,
                CrossC31 = c31,
                CrossC32 = c32,
                CrossC33 = c33,
                Row0 = r0,
                Row1 = r1,
                Row2 = r2,
                Row3 = r3
            };
        }

        return new AlignMasterBoundary
        {
            Samples = samples,
            UntrimmedStrip = strip,
            AdjacentStartTangent = adjacentStart,
            AdjacentEndTangent = adjacentEnd,
            HasSurface = true
        };
    }

    /// <summary>
    /// Builds an analytic cylinder master boundary along x in [0, L], y = 0, radius R (curvature kappaCC = -1/R).
    /// </summary>
    private static AlignMasterBoundary BuildAnalyticCylinderMaster(double length, double radius, int sampleCount = 65)
    {
        var samples = new EdgeSample[sampleCount];
        double kappaCC = -1.0 / radius;
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(u * length, 0.0, 0.0),
                EdgeTangent: Vec3.XAxis,
                CrossTangent: Vec3.YAxis,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: kappaCC,
                HasSurface: true,
                CrossCurvatureRate: 0.0,
                IsoCrossDirection: Vec3.YAxis);
        }

        return new AlignMasterBoundary { Samples = samples, HasSurface = true };
    }

    /// <summary>
    /// Builds an analytic doubly-curved saddle/spherical master boundary with non-zero kappaEE, kappaEC, kappaCC, and rate.
    /// </summary>
    private static AlignMasterBoundary BuildDoublyCurvedMaster(double length, double radiusU, double radiusV, double twistKappa, double rateVal, int sampleCount = 65)
    {
        var samples = new EdgeSample[sampleCount];
        double kEE = -1.0 / radiusU;
        double kCC = -1.0 / radiusV;
        double halfAngle = (0.5 * length) / radiusU;
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            double theta = -halfAngle + u * (2.0 * halfAngle);
            double x = 0.5 * length + radiusU * System.Math.Sin(theta);
            double z = radiusU * (System.Math.Cos(theta) - 1.0);
            Vec3 e = new Vec3(System.Math.Cos(theta), 0.0, -System.Math.Sin(theta)).UnitizeOrDefault(Vec3.XAxis);
            Vec3 c = Vec3.YAxis;
            Vec3 n = Vec3.Cross(e, c).UnitizeOrDefault(Vec3.ZAxis);

            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, 0.0, z),
                EdgeTangent: e,
                CrossTangent: c,
                SurfaceNormal: n,
                KappaEE: kEE,
                KappaEC: twistKappa,
                KappaCC: kCC,
                HasSurface: true,
                CrossCurvatureRate: rateVal,
                IsoCrossDirection: c);
        }

        return new AlignMasterBoundary { Samples = samples, HasSurface = true };
    }

    // -------------------------------------------------------------------------
    // 1. Canonicalizer Roundtrip Tests (All 4 Sides, Non-Uniform Domains & Weights)
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(SurfaceBoundarySide.SouthVMin)]
    [InlineData(SurfaceBoundarySide.NorthVMax)]
    [InlineData(SurfaceBoundarySide.WestUMin)]
    [InlineData(SurfaceBoundarySide.EastUMax)]
    public void Canonicalizer_Roundtrip_PreservesNonUniformDomainsAndRationalWeights(SurfaceBoundarySide side)
    {
        // Multi-span non-uniform rational surface on [100, 5000] x [-25, 75].
        double[] uKnots = { 100, 100, 100, 100, 1400, 3100, 5000, 5000, 5000, 5000 }; // deg 3, 3 spans, 6 CVs
        double[] vKnots = { -25, -25, -25, 10, 75, 75, 75 };                         // deg 2, 2 spans, 4 CVs
        var orig = CreateGridSurface(
            uDeg: 3, uSpans: 3, vDeg: 2, vSpans: 2,
            x0: 0, x1: 20, y0: 0, y1: 12,
            zFunc: (u, v) => 2.0 * System.Math.Sin(u * System.Math.PI) + 0.5 * v * v,
            customUKnots: uKnots,
            customVKnots: vKnots,
            weightFunc: (i, j) => 0.7 + 0.15 * i + 0.1 * j);

        var canonical = AlignCanonicalizer.ToCanonical(orig, side, out var mapping);
        var restored = AlignCanonicalizer.FromCanonical(canonical, mapping);

        Assert.Equal(orig.UDegree, restored.UDegree);
        Assert.Equal(orig.VDegree, restored.VDegree);
        Assert.Equal(orig.UCount, restored.UCount);
        Assert.Equal(orig.VCount, restored.VCount);
        Assert.True(restored.IsRational);

        for (int i = 0; i < orig.UKnots.Length; i++)
            Assert.Equal(orig.UKnots[i], restored.UKnots[i], precision: 9);
        for (int j = 0; j < orig.VKnots.Length; j++)
            Assert.Equal(orig.VKnots[j], restored.VKnots[j], precision: 9);

        for (int i = 0; i < orig.UCount; i++)
        {
            for (int j = 0; j < orig.VCount; j++)
            {
                Assert.True(Vec3.Distance(orig.ControlPoints[i, j], restored.ControlPoints[i, j]) < 1e-12);
                Assert.Equal(orig.Weights![i, j], restored.Weights![i, j], precision: 12);
            }
        }

        // Verify canonical v = 0 matches the exact selected boundary on original surface.
        for (int s = 0; s <= 10; s++)
        {
            double t = s / 10.0;
            BSplineBasis.EvaluateSurfaceRational(canonical, t, 0.0, out Vec3 cp, out _, out _, out _, out _, out _);

            double origU = side switch
            {
                SurfaceBoundarySide.SouthVMin => 100 + t * 4900,
                SurfaceBoundarySide.NorthVMax => 100 + t * 4900,
                SurfaceBoundarySide.WestUMin => 100,
                SurfaceBoundarySide.EastUMax => 5000,
                _ => 100
            };
            double origV = side switch
            {
                SurfaceBoundarySide.SouthVMin => -25,
                SurfaceBoundarySide.NorthVMax => 75,
                SurfaceBoundarySide.WestUMin => -25 + t * 100,
                SurfaceBoundarySide.EastUMax => -25 + t * 100,
                _ => -25
            };
            BSplineBasis.EvaluateSurfaceRational(orig, origU, origV, out Vec3 op, out _, out _, out _, out _, out _);
            Assert.True(Vec3.Distance(cp, op) < 1e-10, $"Side {side} mismatch at t={t}: {Vec3.Distance(cp, op)}");
        }
    }

    // -------------------------------------------------------------------------
    // 2. Multi-Span Degree Elevation & Knot Refinement (Rational & Non-Rational)
    // -------------------------------------------------------------------------

    [Fact]
    public void MultiSpanDegreeElevation_NonRational_PreservesGeometryExactly()
    {
        double[] uKnots = { 0, 0, 0, 0.3, 0.75, 1, 1, 1 }; // deg 2, 3 spans
        var orig = CreateGridSurface(2, 3, 2, 2, 0, 10, 0, 8, (u, v) => System.Math.Sin(u * 2.5) + v * v, customUKnots: uKnots);

        var elev = BSplineBasis.ElevateSurfaceDegreeU(orig, 5);
        elev = BSplineBasis.ElevateSurfaceDegreeV(elev, 4);

        Assert.Equal(5, elev.UDegree);
        Assert.Equal(4, elev.VDegree);

        for (int i = 0; i <= 10; i++)
        {
            for (int j = 0; j <= 10; j++)
            {
                double u = i / 10.0, v = j / 10.0;
                BSplineBasis.EvaluateSurface(orig, u, v, out Vec3 p0, out _, out _, out _, out _, out _);
                BSplineBasis.EvaluateSurface(elev, u, v, out Vec3 p1, out _, out _, out _, out _, out _);
                Assert.True(Vec3.Distance(p0, p1) < 1e-10, $"Elevation mismatch at ({u},{v}): {Vec3.Distance(p0, p1)}");
            }
        }
    }

    [Fact]
    public void MultiSpanDegreeElevation_Rational_PreservesGeometryExactly()
    {
        double[] uKnots = { 0, 0, 0, 0.4, 1, 1, 1 }; // deg 2, 2 spans
        var orig = CreateGridSurface(
            2, 2, 2, 1, 0, 10, 0, 8,
            (u, v) => 1.5 * u * (1 - u) + 0.8 * v,
            customUKnots: uKnots,
            weightFunc: (i, j) => 0.8 + 0.25 * i + 0.15 * j);

        var elev = BSplineBasis.ElevateSurfaceDegreeU(orig, 4);
        elev = BSplineBasis.ElevateSurfaceDegreeV(elev, 4);

        Assert.True(elev.IsRational);
        for (int i = 0; i <= 10; i++)
        {
            for (int j = 0; j <= 10; j++)
            {
                double u = i / 10.0, v = j / 10.0;
                BSplineBasis.EvaluateSurfaceRational(orig, u, v, out Vec3 p0, out _, out _, out _, out _, out _);
                BSplineBasis.EvaluateSurfaceRational(elev, u, v, out Vec3 p1, out _, out _, out _, out _, out _);
                Assert.True(Vec3.Distance(p0, p1) < 1e-10, $"Rational elevation mismatch: {Vec3.Distance(p0, p1)}");
            }
        }
    }

    [Fact]
    public void RefineKnotsU_PreservesGeometryExactly()
    {
        var orig = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, 8, (u, v) => u * u * u - 0.5 * v * v);
        double[] targetKnots = { 0, 0, 0, 0, 0.25, 0.65, 1, 1, 1, 1 };

        var refined = BSplineBasis.RefineKnotsU(orig, targetKnots, 3, 6);
        Assert.Equal(6, refined.UCount);

        for (int i = 0; i <= 12; i++)
        {
            double u = i / 12.0;
            BSplineBasis.EvaluateSurface(orig, u, 0.4, out Vec3 p0, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(refined, u, 0.4, out Vec3 p1, out _, out _, out _, out _, out _);
            Assert.True(Vec3.Distance(p0, p1) < 1e-12);
        }
    }

    // -------------------------------------------------------------------------
    // 3. Regime A Exact Algebraic Continuity (G0 / G1 / G2 / G3)
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(ContinuityOrder.G0)]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void RegimeA_ExactStructuralMatch_AchievesMachinePrecisionContinuity(ContinuityOrder order)
    {
        // Master extends into y <= 0 (v=0 at y=0, v=1 at y=-10) with rich cubic/quartic curvature + rate.
        var masterSurf = CreateGridSurface(
            uDeg: 4, uSpans: 1, vDeg: 4, vSpans: 1,
            x0: 0, x1: 12, y0: 0, y1: -10,
            zFunc: (u, v) => 0.8 * System.Math.Sin(u * System.Math.PI) - 1.2 * v * v + 0.35 * v * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, sampleCount: 65, includeStrip: true);

        // Input surface displaced and tilted in Z, lower degree than master (deg 3 vs deg 4).
        var input = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 12, y0: 1.5, y1: 11.5,
            zFunc: (u, v) => 1.5 + 0.4 * v);

        var p = new AlignParameters
        {
            ExplicitControl = false,
            Continuity = order
        };

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, p);

        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.UsedExactRegimeA);
        Assert.NotNull(res.Diagnostics);

        var m = res.Diagnostics!.Metrics;
        Assert.True(m.MaxPositionError < 1e-9, $"G0 error {m.MaxPositionError}");
        if (order >= ContinuityOrder.G1)
            Assert.True(m.MaxTangentAngleDeg < 1e-6, $"G1 angle error {m.MaxTangentAngleDeg}");
        if (order >= ContinuityOrder.G2)
            Assert.True(m.MaxCurvatureAliasError < 1e-5, $"G2 alias error {m.MaxCurvatureAliasError}");
        if (order >= ContinuityOrder.G3)
            Assert.True(m.MaxCurvatureRateError < 1e-5, $"G3 rate error {m.MaxCurvatureRateError}");
    }

    [Fact]
    public void RegimeA_MismatchedMultiSpanNonUniformMaster_MergesKnotsAndAchievesExactG2()
    {
        double[] masterUKnots = { 0, 0, 0, 0, 0.35, 0.72, 1, 1, 1, 1 }; // deg 3, 3 spans
        var masterSurf = CreateGridSurface(
            uDeg: 3, uSpans: 3, vDeg: 3, vSpans: 1,
            x0: 0, x1: 15, y0: 0, y1: -8,
            zFunc: (u, v) => 0.6 * u * (1 - u) - 0.8 * v * v,
            customUKnots: masterUKnots);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);

        // Input is deg 2 single-span!
        var input = CreateGridSurface(2, 1, 2, 1, 0, 15, 2, 10, (u, v) => 2.0 + 0.3 * v);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.UsedExactRegimeA);
        Assert.Equal(3, res.EffectiveAlongDegree);
        Assert.Equal(3, res.EffectiveAlongSpans);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-9);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-5);
    }

    [Fact]
    public void RegimeA_WithCurvatureAndG3Scale_MaintainsExactContinuityWhileScalingArms()
    {
        var masterSurf = CreateGridSurface(
            3, 1, 4, 1, 0, 10, 0, -10,
            (u, v) => -1.0 * v * v + 0.3 * v * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);
        var input = CreateGridSurface(3, 1, 4, 1, 0, 10, 1, 11, (u, v) => 1.0);

        var resBase = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G3,
            StartCurvatureScale = 1.0,
            EndCurvatureScale = 1.0
        });
        var resScaled = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G3,
            StartCurvatureScale = 1.6,
            EndCurvatureScale = 1.6
        });

        Assert.True(resBase.UsedExactRegimeA && resScaled.UsedExactRegimeA);
        Assert.True(resScaled.Diagnostics!.Metrics.MaxCurvatureAliasError < 1e-5);
        Assert.True(resScaled.Diagnostics.Metrics.MaxCurvatureRateError < 1e-5);

        double baseLeg12 = Vec3.Distance(resBase.Surface!.ControlPoints[1, 1], resBase.Surface.ControlPoints[1, 2]);
        double scaledLeg12 = Vec3.Distance(resScaled.Surface!.ControlPoints[1, 1], resScaled.Surface.ControlPoints[1, 2]);
        Assert.True(scaledLeg12 > baseLeg12 * 1.2, $"Expected scaled Row1->Row2 leg ({scaledLeg12}) > base ({baseLeg12})");
    }

    [Fact]
    public void RegimeA_PartialSubDomain_MatchesSubSegmentExactly()
    {
        var masterSurf = CreateGridSurface(
            3, 1, 3, 1, 0, 20, 0, -10,
            (u, v) => 1.2 * System.Math.Sin(u * System.Math.PI) - 0.9 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);
        var input = CreateGridSurface(3, 1, 3, 1, 4, 16, 1, 10, (u, v) => 0.5);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G2,
            Partial = true,
            PartialStart = 0.2,
            PartialEnd = 0.8
        });

        Assert.True(res.Success);
        Assert.True(res.UsedExactRegimeA);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-9, $"Pos={res.Diagnostics.Metrics.MaxPositionError}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-5, $"Tan={res.Diagnostics.Metrics.MaxTangentAngleDeg}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-4, $"G2={res.Diagnostics.Metrics.MaxCurvatureAliasError}");

        Vec3 expectedStart = master.EvaluateAt(0.2).Position;
        Vec3 expectedEnd = master.EvaluateAt(0.8).Position;
        Assert.True(Vec3.Distance(res.Surface!.ControlPoints[0, 0], expectedStart) < 1e-6);
        Assert.True(Vec3.Distance(res.Surface.ControlPoints[res.Surface.UCount - 1, 0], expectedEnd) < 1e-6);
    }

    // -------------------------------------------------------------------------
    // 4. Regime B Explicit Control Continuity (Planar, Cylinder, Doubly-Curved, All 4 Sides)
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(ContinuityOrder.G0)]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void RegimeB_PlanarTarget_AchievesTightContinuity(ContinuityOrder order)
    {
        var masterSurf = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, -10, (u, v) => 0.0);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: false);
        var input = CreateGridSurface(4, 1, 4, 1, 0, 10, 1, 11, (u, v) => 1.2 + 0.8 * v + 0.5 * v * v);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = order
        });

        Assert.True(res.Success);
        Assert.False(res.UsedExactRegimeA);
        Assert.Equal(4, res.Surface!.UDegree);
        Assert.Equal(4, res.Surface.VDegree);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-6);
        if (order >= ContinuityOrder.G1)
            Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-3);
        if (order >= ContinuityOrder.G2)
            Assert.True(res.Diagnostics.Metrics.MaxCurvatureAbsoluteError < 1e-4);
        if (order >= ContinuityOrder.G3)
            Assert.True(res.Diagnostics.Metrics.MaxCurvatureRateError < 1e-4);
    }

    [Theory]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void RegimeB_CylindricalTarget_AchievesTightContinuity(ContinuityOrder order)
    {
        var master = BuildAnalyticCylinderMaster(length: 12.0, radius: 15.0);
        var input = CreateGridSurface(4, 1, 4, 1, 0, 12, 0.5, 10.5, (u, v) => 0.8 + 0.3 * v);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = order
        });

        Assert.True(res.Success);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-5);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.01);
        if (order >= ContinuityOrder.G2)
            Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3, $"G2 alias={res.Diagnostics.Metrics.MaxCurvatureAliasError}");
        if (order >= ContinuityOrder.G3)
            Assert.True(res.Diagnostics.Metrics.MaxCurvatureRateError < 1e-3, $"G3 rate={res.Diagnostics.Metrics.MaxCurvatureRateError}");
    }

    [Fact]
    public void RegimeB_DoublyCurvedSaddleWithTwist_AchievesG2AndG3()
    {
        var master = BuildDoublyCurvedMaster(length: 10.0, radiusU: 25.0, radiusV: 18.0, twistKappa: 0.015, rateVal: 0.004);
        var input = CreateGridSurface(5, 1, 5, 1, 0, 10, 0.5, 10.5, (u, v) => 0.5);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G3
        });

        Assert.True(res.Success);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-3, $"Pos={res.Diagnostics.Metrics.MaxPositionError}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05, $"Tan={res.Diagnostics.Metrics.MaxTangentAngleDeg}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.02, $"G2 alias={res.Diagnostics.Metrics.MaxCurvatureAliasError}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureRateError < 0.01, $"G3 rate={res.Diagnostics.Metrics.MaxCurvatureRateError}");
    }

    [Fact]
    public void RegimeB_ExplicitDegreeAndSpanRebuild_OutputsRequestedStructure()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 20.0);
        var input = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, 10, (u, v) => 0.5);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 5,
            ExplicitUSpans = 2,
            ExplicitVDegree = 5,
            ExplicitVSpans = 1,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(res.Success);
        Assert.Equal(5, res.Surface!.UDegree);
        Assert.Equal(2, res.Surface.USpans);
        Assert.Equal(5, res.Surface.VDegree);
        Assert.Equal(1, res.Surface.VSpans);
        Assert.True(res.Diagnostics!.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    [Theory]
    [InlineData(SurfaceBoundarySide.SouthVMin)]
    [InlineData(SurfaceBoundarySide.NorthVMax)]
    [InlineData(SurfaceBoundarySide.WestUMin)]
    [InlineData(SurfaceBoundarySide.EastUMax)]
    public void RegimeB_AllFourBoundarySides_AlignCleanlyWithG2(SurfaceBoundarySide side)
    {
        // Construct input and matching master facing each chosen side.
        var input = CreateGridSurface(4, 1, 4, 1, 0, 10, 0, 10, (u, v) => 1.0 + 0.2 * u + 0.2 * v);

        // Build planar/curved master sitting at the corresponding side with outward cross-tangent pointing into input.
        int n = 41;
        var samples = new EdgeSample[n];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            Vec3 pos, e, c;
            switch (side)
            {
                case SurfaceBoundarySide.SouthVMin:
                    pos = new Vec3(t * 10, 0, 0); e = Vec3.XAxis; c = Vec3.YAxis; break;
                case SurfaceBoundarySide.NorthVMax:
                    pos = new Vec3(t * 10, 10, 0); e = Vec3.XAxis; c = -Vec3.YAxis; break;
                case SurfaceBoundarySide.WestUMin:
                    pos = new Vec3(0, t * 10, 0); e = Vec3.YAxis; c = Vec3.XAxis; break;
                default:
                    pos = new Vec3(10, t * 10, 0); e = Vec3.YAxis; c = -Vec3.XAxis; break;
            }
            samples[k] = new EdgeSample(t, pos, e, c, Vec3.ZAxis, 0.0, 0.0, -0.05, true, 0.0, c);
        }
        var master = new AlignMasterBoundary { Samples = samples, HasSurface = true };

        var res = AlignSolver.Solve(input, side, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-5);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    [Fact]
    public void RegimeB_FreeCurveMaster_HasSurfaceFalse_AlignsG0WithoutError()
    {
        var samples = new EdgeSample[33];
        for (int k = 0; k < samples.Length; k++)
        {
            double t = (double)k / (samples.Length - 1);
            Vec3 pos = new Vec3(t * 10.0, 0.0, System.Math.Sin(t * System.Math.PI));
            Vec3 tan = new Vec3(10.0, 0.0, System.Math.PI * System.Math.Cos(t * System.Math.PI)).UnitizeOrDefault(Vec3.XAxis);
            samples[k] = new EdgeSample(t, pos, tan, Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, HasSurface: false);
        }
        var master = new AlignMasterBoundary { Samples = samples, HasSurface = false };
        var input = CreateGridSurface(4, 1, 3, 1, 0, 10, 1, 11);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(res.Success);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 5e-3, $"Pos={res.Diagnostics.Metrics.MaxPositionError}");
    }

    // -------------------------------------------------------------------------
    // 5. LockPositionRow Tests
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    public void LockPositionRow_LeavesRow0BitwiseUnchanged_WhileAchievingContinuity(ContinuityOrder order)
    {
        var master = BuildAnalyticCylinderMaster(10.0, 20.0);
        // Place input Row 0 slightly offset from master (y = 0.25, z = 0.15) to verify it does NOT move.
        var input = CreateGridSurface(3, 1, 4, 1, 0, 10, 0.25, 10.25, (u, v) => 0.15 + 0.6 * v);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = order,
            LockPositionRow = true
        });

        Assert.True(res.Success);
        for (int i = 0; i < input.UCount; i++)
        {
            Assert.Equal(input.ControlPoints[i, 0], res.Surface!.ControlPoints[i, 0]);
        }

        Assert.True(res.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.05);
        if (order == ContinuityOrder.G2)
            Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    // -------------------------------------------------------------------------
    // 6. PositionInfluence Tests (0.0 vs 0.5 vs 1.0 Monotonic Shift)
    // -------------------------------------------------------------------------

    [Fact]
    public void PositionInfluence_MonotonicallyShiftsInteriorRow0TowardMasterParameterization()
    {
        // Master has skewed parameterization x_M(t) = 10 * (0.3*t + 0.7*t^2) (CVs bunched near x = 0).
        int n = 65;
        var samples = new EdgeSample[n];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            double x = 10.0 * (0.3 * t + 0.7 * t * t);
            samples[k] = new EdgeSample(t, new Vec3(x, 0.0, 0.0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true, 0, Vec3.YAxis);
        }
        var master = new AlignMasterBoundary { Samples = samples, HasSurface = true };

        // Input has uniform parameterization x(u) = 10 * u, slightly offset in y.
        var input = CreateGridSurface(3, 1, 3, 1, 0, 10, 0.5, 10.5);

        var res00 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters { ExplicitControl = true, Continuity = ContinuityOrder.G0, PositionInfluence = 0.0 });
        var res05 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters { ExplicitControl = true, Continuity = ContinuityOrder.G0, PositionInfluence = 0.5 });
        var res10 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters { ExplicitControl = true, Continuity = ContinuityOrder.G0, PositionInfluence = 1.0 });

        Assert.True(res00.Success && res05.Success && res10.Success);
        Assert.True(res00.Diagnostics!.Metrics.MaxPositionError < 1e-3);
        Assert.True(res05.Diagnostics!.Metrics.MaxPositionError < 1e-3);
        Assert.True(res10.Diagnostics!.Metrics.MaxPositionError < 1e-3);

        // Evaluate midpoint x at u = 0.5: at influence 0.0 it stays near 5.0; at 1.0 it moves to x_M(0.5) = 3.25!
        BSplineBasis.EvaluateSurface(res00.Surface!, 0.5, 0.0, out Vec3 mid00, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res05.Surface!, 0.5, 0.0, out Vec3 mid05, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res10.Surface!, 0.5, 0.0, out Vec3 mid10, out _, out _, out _, out _, out _);

        Assert.True(mid00.X > 4.8 && mid00.X < 5.2, $"Expected mid00.X near 5.0, got {mid00.X}");
        Assert.True(mid10.X > 3.1 && mid10.X < 3.4, $"Expected mid10.X near 3.25, got {mid10.X}");
        Assert.True(mid00.X > mid05.X && mid05.X > mid10.X,
            $"Expected monotonic shift: mid00={mid00.X}, mid05={mid05.X}, mid10={mid10.X}");
    }

    // -------------------------------------------------------------------------
    // 7. Blending, ExtraCvRows, BlendFactor & OppositeEdgeLock Tests
    // -------------------------------------------------------------------------

    [Fact]
    public void BlendingOff_LeavesInteriorRowsBeyondContinuityUnchanged()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 30.0);
        var input = CreateGridSurface(3, 1, 5, 1, 0, 10, 0, 10, (u, v) => 2.0); // 6 V rows (0..5)

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G1, // constrains rows 0, 1
            Blending = false,
            ExtraCvRows = 3
        });

        Assert.True(res.Success);
        for (int j = 2; j < input.VCount; j++)
            for (int i = 0; i < input.UCount; i++)
                Assert.Equal(input.ControlPoints[i, j], res.Surface!.ControlPoints[i, j]);
    }

    [Fact]
    public void Blending_BlendFactorNegativeZeroPositive_ProducesMonotonicInteriorDisplacement()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 50.0);
        var input = CreateGridSurface(3, 1, 6, 1, 0, 10, 0, 12, (u, v) => 3.0); // 7 V rows (0..6)

        AlignSolveResult Run(double factor) => AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G1, // rows 0, 1 solved; rows 2, 3, 4 blended
            Blending = true,
            ExtraCvRows = 3,
            BlendFactor = factor,
            OppositeEdgeLock = 0 // lock row 6
        });

        var resNeg = Run(-0.8);
        var resZero = Run(0.0);
        var resPos = Run(+0.8);

        Assert.True(resNeg.Success && resZero.Success && resPos.Success);

        // Measure displacement of interior row j = 3 (middle of blended band).
        double dispNeg = Vec3.Distance(resNeg.Surface!.ControlPoints[1, 3], input.ControlPoints[1, 3]);
        double dispZero = Vec3.Distance(resZero.Surface!.ControlPoints[1, 3], input.ControlPoints[1, 3]);
        double dispPos = Vec3.Distance(resPos.Surface!.ControlPoints[1, 3], input.ControlPoints[1, 3]);

        Assert.True(dispNeg > dispZero && dispZero > dispPos && dispPos > 1e-4,
            $"Expected disp(-0.8)={dispNeg} > disp(0)={dispZero} > disp(+0.8)={dispPos} > 0");
    }

    [Theory]
    [InlineData(0)] // lock row nV-1
    [InlineData(1)] // lock rows nV-2..nV-1
    [InlineData(2)] // lock rows nV-3..nV-1
    public void OppositeEdgeLock_PreservesLockedRowsBitwiseEvenWithLargeExtraCvRows(int oppLock)
    {
        var master = BuildAnalyticCylinderMaster(10.0, 40.0);
        var input = CreateGridSurface(3, 1, 6, 1, 0, 10, 0, 12, (u, v) => 2.5); // 7 V rows (0..6)

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G1,
            Blending = true,
            ExtraCvRows = 10,
            BlendFactor = 0.0,
            OppositeEdgeLock = oppLock
        });

        Assert.True(res.Success);
        int lockedCount = oppLock + 1;
        for (int j = input.VCount - lockedCount; j < input.VCount; j++)
        {
            for (int i = 0; i < input.UCount; i++)
                Assert.Equal(input.ControlPoints[i, j], res.Surface!.ControlPoints[i, j]);
        }
    }

    [Fact]
    public void OverConstrainedOppositeEdge_EmitsWarningAndPrioritizesAlignedEdge()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 20.0);
        // Only 4 V rows (deg 3, 1 span), requesting G2 (3 rows) + OppositeEdgeLock=2 (3 rows) = 6 > 4.
        var input = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, 10, (u, v) => 1.0);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2,
            OppositeEdgeLock = 2
        });

        Assert.True(res.Success);
        Assert.NotEmpty(res.Warnings);
        Assert.Contains(res.Warnings, w => w.Contains("Over-constrained", StringComparison.OrdinalIgnoreCase));
        Assert.True(res.Diagnostics!.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    // -------------------------------------------------------------------------
    // 8. Outer Edge Skew, TangentBalance, AlignStartEndTogether, AutoScaleG2/G3
    // -------------------------------------------------------------------------

    [Fact]
    public void OuterEdge_SkewMode_AchievesAccurateCornerAnglesWithG2Continuity()
    {
        var master = BuildAnalyticCylinderMaster(12.0, 25.0);
        var input = CreateGridSurface(4, 1, 4, 1, 0, 12, 0, 10, (u, v) => 0.5);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2,
            StartOuterEdge = AlignOuterEdgeMode.Skew,
            EndOuterEdge = AlignOuterEdgeMode.Skew,
            StartSkewAngleDeg = 20.0,
            EndSkewAngleDeg = -15.0
        });

        Assert.True(res.Success);
        Assert.True(res.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 5e-3);

        // Verify actual solved departure angles at u = 0 and u = 1.
        BSplineBasis.EvaluateSurface(res.Surface!, 0.0, 0.0, out _, out _, out Vec3 svStart, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Surface!, 1.0, 0.0, out _, out _, out Vec3 svEnd, out _, out _, out _);

        double actualStartDeg = System.Math.Atan2(Vec3.Dot(svStart, Vec3.XAxis), Vec3.Dot(svStart, Vec3.YAxis)) * (180.0 / System.Math.PI);
        double actualEndDeg = System.Math.Atan2(Vec3.Dot(svEnd, Vec3.XAxis), Vec3.Dot(svEnd, Vec3.YAxis)) * (180.0 / System.Math.PI);

        Assert.InRange(actualStartDeg, 19.0, 21.0);
        Assert.InRange(actualEndDeg, -16.0, -14.0);
    }

    [Fact]
    public void AlignStartEndTogether_MirrorsStartSkewAndScaleOntoEnd()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 30.0);
        var input = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, 10);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G1,
            AlignStartEndTogether = true,
            StartOuterEdge = AlignOuterEdgeMode.Skew,
            EndOuterEdge = AlignOuterEdgeMode.EdgeAlign, // ignored when AlignStartEndTogether = true
            StartSkewAngleDeg = 18.0,
            EndSkewAngleDeg = -30.0,
            StartTangentScale = 1.5,
            EndTangentScale = 0.5
        });

        Assert.True(res.Success);
        BSplineBasis.EvaluateSurface(res.Surface!, 0.0, 0.0, out _, out _, out Vec3 svStart, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Surface!, 1.0, 0.0, out _, out _, out Vec3 svEnd, out _, out _, out _);

        double startDeg = System.Math.Atan2(Vec3.Dot(svStart, Vec3.XAxis), Vec3.Dot(svStart, Vec3.YAxis)) * (180.0 / System.Math.PI);
        double endDeg = System.Math.Atan2(Vec3.Dot(svEnd, Vec3.XAxis), Vec3.Dot(svEnd, Vec3.YAxis)) * (180.0 / System.Math.PI);

        Assert.InRange(startDeg, 17.0, 19.0);
        Assert.InRange(endDeg, 17.0, 19.0);
        Assert.True(System.Math.Abs(svStart.Length - svEnd.Length) / svStart.Length < 0.05);
    }

    [Fact]
    public void TangentBalance_MatchesMasterStartToEndTaperRatio()
    {
        // Build a tapered master surface: y spans [0, -4] at u=0 and [0, -12] at u=1 (3:1 ratio!).
        var masterSurf = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, -4);
        for (int i = 0; i < masterSurf.UCount; i++)
        {
            double frac = (double)i / (masterSurf.UCount - 1);
            double scaleY = 1.0 + 2.0 * frac; // 1.0 at start, 3.0 at end
            for (int j = 1; j < masterSurf.VCount; j++)
            {
                var p = masterSurf.ControlPoints[i, j];
                masterSurf.ControlPoints[i, j] = new Vec3(p.X, p.Y * scaleY, p.Z);
            }
        }
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);

        // Input has uniform 1:1 tangent length across u.
        var input = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, 8);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G1,
            TangentBalance = true
        });

        Assert.True(res.Success);
        double lenStart = Vec3.Distance(res.Surface!.ControlPoints[0, 0], res.Surface.ControlPoints[0, 1]);
        double lenEnd = Vec3.Distance(res.Surface.ControlPoints[3, 0], res.Surface.ControlPoints[3, 1]);
        double ratio = lenEnd / lenStart;
        Assert.InRange(ratio, 2.7, 3.3);
    }

    [Fact]
    public void AutoScaleG2_And_AutoScaleG3_ScaleArmsProportionallyAndAreMutuallyExclusive()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 30.0);
        var input = CreateGridSurface(3, 1, 4, 1, 0, 10, 0, 12);

        var resNoAuto = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G3,
            StartTangentScale = 1.8,
            EndTangentScale = 1.8,
            AutoScaleG2 = false,
            AutoScaleG3 = false
        });
        var resAutoG2 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G3,
            StartTangentScale = 1.8,
            EndTangentScale = 1.8,
            AutoScaleG2 = true,
            AutoScaleG3 = false
        });
        var resAutoG3 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G3,
            StartTangentScale = 1.8,
            EndTangentScale = 1.8,
            StartCurvatureScale = 1.5,
            EndCurvatureScale = 1.5,
            AutoScaleG2 = true, // must be overridden by AutoScaleG3
            AutoScaleG3 = true
        });

        Assert.True(resNoAuto.Success && resAutoG2.Success && resAutoG3.Success);

        double leg12NoAuto = Vec3.Distance(resNoAuto.Surface!.ControlPoints[1, 1], resNoAuto.Surface.ControlPoints[1, 2]);
        double leg12AutoG2 = Vec3.Distance(resAutoG2.Surface!.ControlPoints[1, 1], resAutoG2.Surface.ControlPoints[1, 2]);
        Assert.True(leg12AutoG2 > leg12NoAuto * 1.4, $"AutoScaleG2 should expand Row1->Row2 leg: {leg12AutoG2} vs {leg12NoAuto}");

        double leg23NoAuto = Vec3.Distance(resNoAuto.Surface.ControlPoints[1, 2], resNoAuto.Surface.ControlPoints[1, 3]);
        double leg23AutoG3 = Vec3.Distance(resAutoG3.Surface!.ControlPoints[1, 2], resAutoG3.Surface.ControlPoints[1, 3]);
        Assert.True(leg23AutoG3 > leg23NoAuto * 2.0, $"AutoScaleG3 should expand Row2->Row3 leg: {leg23AutoG3} vs {leg23NoAuto}");

        // Verify mutual exclusivity properties on AlignParameters.
        var pBoth = new AlignParameters { AutoScaleG2 = true, AutoScaleG3 = true };
        Assert.True(pBoth.EffectiveAutoScaleG3);
        Assert.False(pBoth.EffectiveAutoScaleG2);
    }

    // -------------------------------------------------------------------------
    // 9. Partial Alignment & Orientation Flip Tests
    // -------------------------------------------------------------------------

    [Fact]
    public void RegimeB_PartialAlignment_MatchesExactSubDomainEndpointsAndG2()
    {
        var master = BuildDoublyCurvedMaster(length: 20.0, radiusU: 30.0, radiusV: 25.0, twistKappa: 0.0, rateVal: 0.0);
        var input = CreateGridSurface(4, 1, 4, 1, 5, 15, 1, 10, (u, v) => 0.4);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2,
            Partial = true,
            PartialStart = 0.25,
            PartialEnd = 0.75
        });

        Assert.True(res.Success);
        Assert.True(Vec3.Distance(res.Surface!.ControlPoints[0, 0], master.EvaluateAt(0.25).Position) < 1e-6);
        Assert.True(Vec3.Distance(res.Surface.ControlPoints[res.Surface.UCount - 1, 0], master.EvaluateAt(0.75).Position) < 1e-6);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-3, $"Pos={res.Diagnostics.Metrics.MaxPositionError}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05, $"Tan={res.Diagnostics.Metrics.MaxTangentAngleDeg}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.02, $"G2={res.Diagnostics.Metrics.MaxCurvatureAliasError}");
    }

    [Fact]
    public void FlipMasterDirection_And_FlipMasterNormal_MaintainCleanContinuity()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 20.0);
        // Input runs from x = 10 to x = 0 (opposite of master!).
        var input = CreateGridSurface(3, 1, 4, 1, 10, 0, 0.5, 10.5, (u, v) => 0.4);

        var resDir = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2,
            FlipMasterDirection = true
        });

        Assert.True(resDir.Success);
        Assert.True(Vec3.Distance(resDir.Surface!.ControlPoints[0, 0], new Vec3(10, 0, 0)) < 1e-6);
        Assert.True(Vec3.Distance(resDir.Surface.ControlPoints[3, 0], new Vec3(0, 0, 0)) < 1e-6);
        Assert.True(resDir.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(resDir.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);

        var resNorm = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2,
            FlipMasterDirection = true,
            FlipMasterNormal = true
        });

        Assert.True(resNorm.Success);
        Assert.True(resNorm.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(resNorm.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    // -------------------------------------------------------------------------
    // 10. Rational Weighted NURBS & MakeNonRational Tests
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(ContinuityOrder.G0)]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    public void RationalWeightedSurface_PreservesWeightsAndSatisfiesContinuity(ContinuityOrder order)
    {
        var master = BuildAnalyticCylinderMaster(10.0, 18.0);
        var input = CreateGridSurface(
            3, 1, 4, 1, 0, 10, 0.5, 10.5,
            zFunc: (u, v) => 0.7 + 0.3 * v,
            weightFunc: (i, j) => 0.75 + 0.2 * (i % 3) + 0.15 * j);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = order,
            MakeNonRational = false
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.Surface!.IsRational);

        // Verify all rational weights are preserved identically.
        for (int i = 0; i < input.UCount; i++)
            for (int j = 0; j < input.VCount; j++)
                Assert.Equal(input.Weights![i, j], res.Surface.Weights![i, j], precision: 12);

        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4, $"Rational G0={res.Diagnostics.Metrics.MaxPositionError}");
        if (order >= ContinuityOrder.G1)
            Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05, $"Rational G1={res.Diagnostics.Metrics.MaxTangentAngleDeg}");
        if (order >= ContinuityOrder.G2)
            Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 5e-3, $"Rational G2={res.Diagnostics.Metrics.MaxCurvatureAliasError}");
    }

    [Fact]
    public void RationalSurface_WithMakeNonRational_ProducesNonRationalOutputWithG2()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 20.0);
        var input = CreateGridSurface(
            3, 1, 4, 1, 0, 10, 0.5, 10.5,
            zFunc: (u, v) => 0.5,
            weightFunc: (i, j) => 1.0 + 0.3 * i);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2,
            MakeNonRational = true
        });

        Assert.True(res.Success);
        Assert.False(res.Surface!.IsRational);
        Assert.Null(res.Surface.Weights);
        Assert.True(res.Diagnostics!.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    [Fact]
    public void HighCurvatureTarget_EmitsOvershootWarningAndStaysFinite()
    {
        // Tight cylinder radius 1.0 vs huge surface span 20.0 (|kappa| * |Sv| >> 1.5).
        var master = BuildAnalyticCylinderMaster(10.0, radius: 1.0);
        var input = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, 20);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(res.Success);
        Assert.Contains(res.Warnings, w => w.Contains("High master curvature", StringComparison.OrdinalIgnoreCase));
        for (int i = 0; i < res.Surface!.UCount; i++)
            for (int j = 0; j < res.Surface.VCount; j++)
                Assert.True(res.Surface.ControlPoints[i, j].IsFinite);
    }

    // -------------------------------------------------------------------------
    // 11. Large Unnormalized Domains, Degenerate Safeguards, Diagnostics & Performance
    // -------------------------------------------------------------------------

    [Fact]
    public void LargeUnnormalizedRhinoDomains_MaintainsNumericalStabilityAndRestoresDomain()
    {
        double[] uKnots = { 0, 0, 0, 0, 2200, 5000, 5000, 5000, 5000 };         // [0, 5000]
        double[] vKnots = { 1000, 1000, 1000, 1000, 3500, 6000, 6000, 6000, 6000 }; // [1000, 6000]
        var input = CreateGridSurface(3, 2, 3, 2, 0, 10, 0.5, 10.5, (u, v) => 0.8 + 0.2 * v, customUKnots: uKnots, customVKnots: vKnots);
        var master = BuildAnalyticCylinderMaster(10.0, 20.0);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(res.Success);
        Assert.Equal(0.0, res.Surface!.UKnots[0], precision: 9);
        Assert.Equal(5000.0, res.Surface.UKnots[^1], precision: 9);
        Assert.Equal(1000.0, res.Surface.VKnots[0], precision: 9);
        Assert.Equal(6000.0, res.Surface.VKnots[^1], precision: 9);

        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-5);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    [Fact]
    public void DegenerateCollapsedPoleEdge_FailsGracefully()
    {
        var input = CreateGridSurface(3, 1, 3, 1, 0, 10, 0, 10);
        // Collapse entire Row 0 to a single pole point.
        for (int i = 0; i < input.UCount; i++)
            input.ControlPoints[i, 0] = Vec3.Zero;

        var master = BuildAnalyticCylinderMaster(10.0, 20.0);
        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters());

        Assert.False(res.Success);
        Assert.False(string.IsNullOrWhiteSpace(res.ErrorMessage));
    }

    [Fact]
    public void AlignDiagnostics_StationsMatchAggregateMinMaxMetrics()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 20.0);
        var input = CreateGridSurface(4, 1, 4, 1, 0, 10, 0.5, 10.5, (u, v) => 0.5);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(res.Success);
        var diag = res.Diagnostics!;
        Assert.Equal(65, diag.Stations.Length);

        double maxPos = 0, minPos = double.PositiveInfinity;
        double maxTan = 0;
        foreach (var st in diag.Stations)
        {
            Assert.True(st.Position.IsFinite);
            Assert.True(st.SurfaceNormal.IsFinite);
            if (st.PositionError > maxPos) maxPos = st.PositionError;
            if (st.PositionError < minPos) minPos = st.PositionError;
            if (st.TangentAngleDeg > maxTan) maxTan = st.TangentAngleDeg;
        }

        Assert.Equal(maxPos, diag.Metrics.MaxPositionError, precision: 12);
        Assert.Equal(minPos, diag.MinPositionError, precision: 12);
        Assert.Equal(maxTan, diag.Metrics.MaxTangentAngleDeg, precision: 12);
    }

    [Fact]
    public void InteractiveDragPerformance_WithCache_StaysUnder5MsPerSolve()
    {
        var master = BuildDoublyCurvedMaster(12.0, 25.0, 20.0, 0.01, 0.002);
        var input = CreateGridSurface(5, 1, 5, 1, 0, 12, 0.5, 10.5, (u, v) => 0.4 + 0.2 * v);
        var cache = new AlignSolverCache();

        // Warmup solve populates JIT + cache.
        var warm = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G3,
            Blending = true,
            ExtraCvRows = 2
        }, cache);
        Assert.True(warm.Success);

        const int iterations = 50;
        var sw = Stopwatch.StartNew();
        for (int iter = 0; iter < iterations; iter++)
        {
            double scale = 0.6 + 1.4 * iter / iterations;
            double skew = -15.0 + 30.0 * iter / iterations;
            var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
            {
                ExplicitControl = true,
                Continuity = ContinuityOrder.G3,
                StartOuterEdge = AlignOuterEdgeMode.Skew,
                StartSkewAngleDeg = skew,
                StartTangentScale = scale,
                EndTangentScale = scale,
                Blending = true,
                ExtraCvRows = 2,
                BlendFactor = -0.5 + (double)iter / iterations
            }, cache);
            Assert.True(res.Success);
        }
        sw.Stop();

        double avgMs = sw.Elapsed.TotalMilliseconds / iterations;
        Assert.True(avgMs < 5.0, $"Expected average cached drag solve < 5.0 ms, got {avgMs:F3} ms");
    }

    // -------------------------------------------------------------------------
    // 12. Verification Regression Tests (Verifier Findings #1, #2, #5, #7)
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData(SurfaceBoundarySide.WestUMin)]
    [InlineData(SurfaceBoundarySide.EastUMax)]
    public void ExplicitControl_WestAndEastSides_MapsExplicitUVToOriginalSurfaceAxes(SurfaceBoundarySide side)
    {
        // Input has UDegree=3, USpans=1, VDegree=4, VSpans=1.
        var input = CreateGridSurface(3, 1, 4, 1, 0, 10, 0, 10, (u, v) => 0.8 + 0.1 * u + 0.1 * v);

        // Master sits along West (x=0) or East (x=10) with outward cross-tangent pointing into input.
        var samples = new EdgeSample[41];
        for (int k = 0; k < samples.Length; k++)
        {
            double t = (double)k / (samples.Length - 1);
            Vec3 pos = side == SurfaceBoundarySide.WestUMin ? new Vec3(0, t * 10, 0) : new Vec3(10, t * 10, 0);
            Vec3 c = side == SurfaceBoundarySide.WestUMin ? Vec3.XAxis : -Vec3.XAxis;
            samples[k] = new EdgeSample(t, pos, Vec3.YAxis, c, Vec3.ZAxis, 0.0, 0.0, -0.04, true, 0.0, c);
        }
        var master = new AlignMasterBoundary { Samples = samples, HasSurface = true };

        // Request asymmetric Explicit U vs V structure: original U should become deg 5 / 2 spans, V deg 3 / 1 span.
        var res = AlignSolver.Solve(input, side, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 5,
            ExplicitUSpans = 2,
            ExplicitVDegree = 3,
            ExplicitVSpans = 1,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.Equal(5, res.Surface!.UDegree);
        Assert.Equal(2, res.Surface.USpans);
        Assert.Equal(3, res.Surface.VDegree);
        Assert.Equal(1, res.Surface.VSpans);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 5e-3);
    }

    [Fact]
    public void SolverCache_LockPositionRowToggleAcrossChangedUCount_DoesNotThrowOrUseStaleRow0Factor()
    {
        var master = BuildAnalyticCylinderMaster(10.0, 20.0);
        var input = CreateGridSurface(3, 1, 4, 1, 0, 10, 0.4, 10.4, (u, v) => 0.5);
        var cache = new AlignSolverCache();

        // Solve 1: populates cache.CholeskyRow0 for nU = 4 (deg 3, 1 span).
        var r1 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 3,
            ExplicitUSpans = 1,
            LockPositionRow = false,
            Continuity = ContinuityOrder.G2
        }, cache);
        Assert.True(r1.Success);

        // Solve 2: changes nU to 7 (deg 5, 2 spans) with LockPositionRow = true (must clear stale CholeskyRow0!).
        var r2 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 5,
            ExplicitUSpans = 2,
            LockPositionRow = true,
            Continuity = ContinuityOrder.G2
        }, cache);
        Assert.True(r2.Success);

        // Solve 3: unchecks LockPositionRow on the same nU = 7 (cacheHit == true; must rebuild Row0 factor cleanly!).
        var r3 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 5,
            ExplicitUSpans = 2,
            LockPositionRow = false,
            Continuity = ContinuityOrder.G2
        }, cache);
        Assert.True(r3.Success);
        Assert.True(r3.Diagnostics!.Metrics.MaxPositionError < 1e-5);
        Assert.True(r3.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    [Fact]
    public void EvaluateGeodesicTorsion_RespectsHandednessUnderDirectionAndNormalFlips()
    {
        var master = BuildDoublyCurvedMaster(10.0, radiusU: 20.0, radiusV: 12.0, twistKappa: 0.025, rateVal: 0.003);
        var baseSample = master.EvaluateAt(0.5, flipDirection: false, flipNormal: false);
        var flipDirSample = master.EvaluateAt(0.5, flipDirection: true, flipNormal: false);
        var flipNormSample = master.EvaluateAt(0.5, flipDirection: false, flipNormal: true);

        // Direction t = cos(30)*c + sin(30)*e_base in world space (same physical unit vector for all 3 samples).
        Vec3 worldDir = (baseSample.CrossTangent * System.Math.Cos(0.5) + baseSample.EdgeTangent * System.Math.Sin(0.5)).UnitizeOrDefault(Vec3.YAxis);

        double tauBase = AlignMasterBoundary.EvaluateGeodesicTorsion(baseSample, worldDir);
        double tauFlipDir = AlignMasterBoundary.EvaluateGeodesicTorsion(flipDirSample, worldDir);
        double tauFlipNorm = AlignMasterBoundary.EvaluateGeodesicTorsion(flipNormSample, worldDir);

        // Flipping edge parameterization leaves physical surface normal and tau_g(worldDir) invariant!
        Assert.Equal(tauBase, tauFlipDir, precision: 10);
        // Flipping surface normal flips BOTH II and (n x t), so tau_g = II(t, n x t) is invariant!
        Assert.Equal(tauBase, tauFlipNorm, precision: 10);
    }

    [Fact]
    public void FlipMasterDirection_And_PartialInterior_HandlesAdjacentCornerTangentsProperly()
    {
        var masterBase = BuildAnalyticCylinderMaster(12.0, 25.0);
        // Distinct skewed adjacent tangents at master start (+25 deg) and end (-25 deg).
        Vec3 startAdj = new Vec3(System.Math.Sin(25.0 * System.Math.PI / 180.0), System.Math.Cos(25.0 * System.Math.PI / 180.0), 0.0);
        Vec3 endAdj = new Vec3(System.Math.Sin(-25.0 * System.Math.PI / 180.0), System.Math.Cos(-25.0 * System.Math.PI / 180.0), 0.0);
        var master = new AlignMasterBoundary
        {
            Samples = masterBase.Samples,
            HasSurface = true,
            AdjacentStartTangent = startAdj,
            AdjacentEndTangent = endAdj
        };

        // 1. Interior Partial [0.25, 0.75] must ignore master's endpoint adjacent tangents (depart near 0 deg, not +-25 deg).
        var inputMid = CreateGridSurface(3, 1, 3, 1, 3, 9, 0, 8);
        var resPartial = AlignSolver.Solve(inputMid, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G1,
            Partial = true,
            PartialStart = 0.25,
            PartialEnd = 0.75
        });
        Assert.True(resPartial.Success);
        BSplineBasis.EvaluateSurface(resPartial.Surface!, 0.0, 0.0, out _, out _, out Vec3 svP0, out _, out _, out _);
        double angleP0 = System.Math.Atan2(Vec3.Dot(svP0, Vec3.XAxis), Vec3.Dot(svP0, Vec3.YAxis)) * (180.0 / System.Math.PI);
        Assert.InRange(angleP0, -5.0, 5.0);

        // 2. Full range with FlipMasterDirection = true swaps Start/End adjacent tangents so u=0 follows endAdj (-25 deg).
        var inputRev = CreateGridSurface(3, 1, 3, 1, 12, 0, 0, 8);
        var resFlip = AlignSolver.Solve(inputRev, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G1,
            FlipMasterDirection = true
        });
        Assert.True(resFlip.Success);
        BSplineBasis.EvaluateSurface(resFlip.Surface!, 0.0, 0.0, out _, out _, out Vec3 svF0, out _, out _, out _);
        // At u=0 on flipped master (x=12), endAdj has x < 0, y > 0.
        Assert.True(svF0.X < -0.1 * svF0.Length, $"Expected flipped start departure to follow endAdj (X < 0), got {svF0}");
    }

    // -------------------------------------------------------------------------
    // 13. Plan A Signed Scales, Regime A/B Fixes & BaseArmLengths Tests (#32)
    // -------------------------------------------------------------------------

    [Fact]
    public void RegimeA_LargePositiveTangentAndCurvatureScales_KeepsRow2StrictlyOutwardWithExactG2()
    {
        var masterSurf = CreateGridSurface(
            3, 1, 4, 1, 0, 12, 0, -10,
            (u, v) => 0.4 * System.Math.Sin(u * System.Math.PI) - 0.8 * v * v + 0.2 * v * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);
        var input = CreateGridSurface(3, 1, 4, 1, 0, 12, 0.5, 10.5, (u, v) => 0.3);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G3,
            StartTangentScale = 2.5,
            EndTangentScale = 2.5,
            StartCurvatureScale = 4.0,
            EndCurvatureScale = 4.0,
            StartG3Scale = 2.0,
            EndG3Scale = 2.0
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.UsedExactRegimeA);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-9);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-5);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-5, $"G2={res.Diagnostics.Metrics.MaxCurvatureAliasError}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureRateError < 1e-4, $"G3={res.Diagnostics.Metrics.MaxCurvatureRateError}");

        // Verify Row 2 sits strictly outward (+Y) from Row 1 and Row 3 sits strictly outward from Row 2.
        for (int i = 0; i < res.Surface!.UCount; i++)
        {
            Vec3 leg12 = res.Surface.ControlPoints[i, 2] - res.Surface.ControlPoints[i, 1];
            Vec3 leg23 = res.Surface.ControlPoints[i, 3] - res.Surface.ControlPoints[i, 2];
            Assert.True(leg12.Y > 1.0, $"Row 2 reversed or collapsed at col {i}: leg12={leg12}");
            Assert.True(leg23.Y > 0.5, $"Row 3 reversed or collapsed at col {i}: leg23={leg23}");
        }
    }

    [Fact]
    public void ExplicitControlOff_IndependentStartEndScales_FallsThroughToRegimeBWithoutFreezingEnd()
    {
        var masterSurf = CreateGridSurface(
            4, 1, 4, 1, 0, 12, 0, -10,
            (u, v) => -0.6 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);
        var input = CreateGridSurface(3, 1, 3, 1, 0, 12, 0.5, 10.5);

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G2,
            StartTangentScale = 1.0,
            EndTangentScale = 2.4,
            StartCurvatureScale = 1.0,
            EndCurvatureScale = 2.0
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.False(res.UsedExactRegimeA);
        // Should still have matched Master's along-edge degree (4) when ExplicitControl == false.
        Assert.Equal(4, res.EffectiveAlongDegree);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 5e-3);

        double startLeg01 = Vec3.Distance(res.Surface!.ControlPoints[0, 0], res.Surface.ControlPoints[0, 1]);
        double endLeg01 = Vec3.Distance(res.Surface.ControlPoints[res.Surface.UCount - 1, 0], res.Surface.ControlPoints[res.Surface.UCount - 1, 1]);
        Assert.True(endLeg01 > startLeg01 * 2.0, $"Expected End leg ({endLeg01}) > 2x Start leg ({startLeg01})");
    }

    [Fact]
    public void SignedNegativeTangentScale_UniformAndOppositeEnds_AchievesCoplanarG1AndValidG2()
    {
        var masterSurf = CreateGridSurface(
            3, 1, 4, 1, 0, 12, 0, -10,
            (u, v) => -0.6 * v * v + 0.15 * v * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);
        var input = CreateGridSurface(3, 1, 4, 1, 0, 12, 0.5, 10.5);

        // Case 1: Uniform negative G1 scale (-1.0) in Regime A (exact G1/G2/G3 with reversed tangent).
        var resNegA = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G3,
            StartTangentScale = -1.0,
            EndTangentScale = -1.0,
            StartCurvatureScale = 1.0,
            EndCurvatureScale = 1.0
        });
        Assert.True(resNegA.Success, resNegA.ErrorMessage);
        Assert.True(resNegA.UsedExactRegimeA);
        Assert.True(resNegA.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.01, $"Neg RegimeA G1={resNegA.Diagnostics.Metrics.MaxTangentAngleDeg}");
        Assert.True(resNegA.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-4, $"Neg RegimeA G2={resNegA.Diagnostics.Metrics.MaxCurvatureAliasError}");
        Assert.True(resNegA.Diagnostics.Metrics.MaxCurvatureRateError < 1e-3, $"Neg RegimeA G3={resNegA.Diagnostics.Metrics.MaxCurvatureRateError}");
        // Row 1 folded into -Y (into Master tangent plane), while Row 2 (+1.0 scale) points +Y from Row 1.
        Assert.True((resNegA.Surface!.ControlPoints[0, 1] - resNegA.Surface.ControlPoints[0, 0]).Y < -0.5);
        Assert.True((resNegA.Surface.ControlPoints[0, 2] - resNegA.Surface.ControlPoints[0, 1]).Y > 0.5);

        // Case 2: Opposite signs across seam (Start = +1.0, End = -0.8) in Regime B (Alias signature test!).
        var resOpp = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G2,
            StartTangentScale = +1.0,
            EndTangentScale = -0.8,
            StartCurvatureScale = 1.0,
            EndCurvatureScale = 1.0
        });
        Assert.True(resOpp.Success, resOpp.ErrorMessage);
        Assert.True(resOpp.Diagnostics!.Metrics.MaxPositionError < 1e-4);
        Assert.True(resOpp.Diagnostics.Metrics.MaxTangentAngleDeg < 0.1, $"Opp-sign G1={resOpp.Diagnostics.Metrics.MaxTangentAngleDeg}");
        Assert.True((resOpp.Surface!.ControlPoints[0, 1] - resOpp.Surface.ControlPoints[0, 0]).Y > 0.5);
        Assert.True((resOpp.Surface.ControlPoints[resOpp.Surface.UCount - 1, 1] - resOpp.Surface.ControlPoints[resOpp.Surface.UCount - 1, 0]).Y < -0.5);
        // Row 2 with positive +1.0 scale stays outward (+Y) relative to Row 1 at BOTH ends!
        Assert.True((resOpp.Surface.ControlPoints[resOpp.Surface.UCount - 1, 2] - resOpp.Surface.ControlPoints[resOpp.Surface.UCount - 1, 1]).Y > 0.5);
    }

    [Theory]
    [InlineData(false)] // Regime A
    [InlineData(true)]  // Regime B
    public void SignedNegativeAndZeroCurvatureScale_FoldsRow2BehindRow1WhilePreservingG2(bool explicitControl)
    {
        var masterSurf = CreateGridSurface(3, 1, 4, 1, 0, 12, 0, -10, (u, v) => -0.5 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);
        var input = CreateGridSurface(3, 1, 4, 1, 0, 12, 0.5, 10.5);

        // Zero curvature scale passes smoothly through 0.0 without NaN.
        var resZero = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = explicitControl,
            Continuity = ContinuityOrder.G2,
            StartCurvatureScale = 0.0,
            EndCurvatureScale = 0.0
        });
        Assert.True(resZero.Success, resZero.ErrorMessage);
        Assert.True(resZero.Diagnostics!.Metrics.MaxCurvatureAliasError < 5e-3);

        // Negative curvature scale (-0.5) intentionally folds Row 2 inward (-Y) behind Row 1 while keeping G2!
        var resNeg = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = explicitControl,
            Continuity = ContinuityOrder.G2,
            StartCurvatureScale = -0.5,
            EndCurvatureScale = -0.5
        });
        Assert.True(resNeg.Success, resNeg.ErrorMessage);
        Assert.True(resNeg.Diagnostics!.Metrics.MaxCurvatureAliasError < 5e-3, $"Neg G2={resNeg.Diagnostics.Metrics.MaxCurvatureAliasError}");
        Assert.True((resNeg.Surface!.ControlPoints[0, 2] - resNeg.Surface.ControlPoints[0, 1]).Y < -0.5);
    }

    [Fact]
    public void BaseArmLengths_PopulatedPositiveAndInvariantAcrossSignedScaleChanges()
    {
        var master = BuildAnalyticCylinderMaster(12.0, 25.0);
        // Tapered input surface so StartArm != MidArm != EndArm.
        var input = CreateGridSurface(3, 1, 4, 1, 0, 12, 0, 8);
        for (int i = 0; i < input.UCount; i++)
        {
            double s = 1.0 + 0.5 * i;
            for (int j = 1; j < input.VCount; j++)
            {
                var pt = input.ControlPoints[i, j];
                input.ControlPoints[i, j] = new Vec3(pt.X, pt.Y * s, pt.Z);
            }
        }

        var res1 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G3,
            StartTangentScale = 1.0,
            EndTangentScale = 1.0
        });
        var res2 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            Continuity = ContinuityOrder.G3,
            StartTangentScale = -2.5,
            EndTangentScale = 5.0,
            StartCurvatureScale = -1.2,
            EndCurvatureScale = 3.5
        });

        Assert.True(res1.Success && res2.Success);
        var b1 = res1.BaseArmLengths;
        var b2 = res2.BaseArmLengths;

        Assert.True(b1.StartArm01 > 0.5 && b1.MidArm01 > b1.StartArm01 && b1.EndArm01 > b1.MidArm01);
        Assert.True(b1.StartArm12 > 0.5 && b1.EndArm12 > b1.StartArm12);
        Assert.True(b1.StartArm23 > 0.5 && b1.EndArm23 > b1.StartArm23);

        // Base arm lengths must remain strictly invariant across scale drags.
        Assert.Equal(b1, b2);
    }

    // -------------------------------------------------------------------------
    // 14. Curved Arched & Twisted Ribbon Explicit Control G3 Regression (#44)
    // -------------------------------------------------------------------------

    [Fact]
    public void CurvedTwistedRibbon_ExplicitControlG3_MatchesExactSmoothlyWithoutRow3CornerSpike()
    {
        // Construct a curved, arched, and twisted Deg 3/1sp Master ribbon (arm ~18 mm, curved in X-Y plane + Z arch + twist).
        int nU = 4, nV = 4;
        var masterCps = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
        {
            double u = i / 3.0;
            for (int j = 0; j < nV; j++)
            {
                double v = j / 3.0;
                // Sweep along an arc of radius ~120 mm with twist in Z and strong in-plane curvature.
                double sweepAngle = -0.45 * v;
                double radius = 110.0 + 35.0 * u;
                double x = radius * System.Math.Sin(sweepAngle);
                double y = radius * System.Math.Cos(sweepAngle) - 110.0;
                double z = 12.0 * System.Math.Sin(u * System.Math.PI * 0.85)
                    + 18.0 * v * v
                    - 9.0 * v * v * v
                    + 6.0 * u * v; // twist!
                masterCps[i, j] = new Vec3(x, y, z);
            }
        }

        var masterSurf = new BSplineSurfaceData
        {
            UDegree = 3,
            VDegree = 3,
            UKnots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            VKnots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            ControlPoints = masterCps
        };
        var master = BuildMasterFromSurfaceV0(masterSurf, sampleCount: 65, includeStrip: true);

        // Input Deg 3/1sp surface sitting outward (+X) from Master edge (arm ~18 mm, slightly displaced).
        var inputCps = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
        {
            double u = i / 3.0;
            for (int j = 0; j < nV; j++)
            {
                double v = j / 3.0;
                double x = 2.0 + 54.0 * v; // ~18 mm per CV leg (54 / 3)
                double y = 35.0 * u;
                double z = 12.0 * System.Math.Sin(u * System.Math.PI * 0.85) + 4.0 * v;
                inputCps[i, j] = new Vec3(x, y, z);
            }
        }
        var inputSurf = new BSplineSurfaceData
        {
            UDegree = 3,
            VDegree = 3,
            UKnots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            VKnots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            ControlPoints = inputCps
        };

        // 1. Exact Regime A (ExplicitControl = false)
        var resExact = AlignSolver.Solve(inputSurf, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G3
        });

        // 2. Explicit Control ON (Deg 3/1sp x Deg 3/1sp, G3, default TangentBalance = false)
        var resExplicit = AlignSolver.Solve(inputSurf, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 3,
            ExplicitUSpans = 1,
            ExplicitVDegree = 3,
            ExplicitVSpans = 1,
            Continuity = ContinuityOrder.G3
        });

        // 3. Explicit Control ON with TangentBalance = true (matches Master's start-to-end taper like Exact)
        var resExplicitBalanced = AlignSolver.Solve(inputSurf, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 3,
            ExplicitUSpans = 1,
            ExplicitVDegree = 3,
            ExplicitVSpans = 1,
            TangentBalance = true,
            PositionInfluence = 1.0,
            Continuity = ContinuityOrder.G3
        });

        Assert.True(resExact.Success, resExact.ErrorMessage);
        Assert.True(resExact.UsedExactRegimeA);
        Assert.True(resExplicit.Success, resExplicit.ErrorMessage);
        Assert.False(resExplicit.UsedExactRegimeA);
        Assert.True(resExplicitBalanced.Success, resExplicitBalanced.ErrorMessage);

        var mEx = resExplicit.Diagnostics!.Metrics;
        Assert.True(mEx.MaxPositionError < 1e-2, $"Explicit G0={mEx.MaxPositionError}");
        Assert.True(mEx.MaxTangentAngleDeg < 0.1, $"Explicit G1={mEx.MaxTangentAngleDeg}");
        Assert.True(mEx.MaxCurvatureAliasError < 0.02, $"Explicit G2={mEx.MaxCurvatureAliasError}");
        Assert.True(mEx.MaxCurvatureRateError < 0.005, $"Explicit G3={mEx.MaxCurvatureRateError}");

        // Verify Row 3 follows the Master's in-plane curve bend (negative Y shift at Row 3, not straightened!)
        var exactCps = resExact.Surface!.ControlPoints;
        var explCps = resExplicit.Surface!.ControlPoints;
        var balCps = resExplicitBalanced.Surface!.ControlPoints;

        double exactMidBendY = exactCps[1, 3].Y - exactCps[1, 0].Y;
        double explMidBendY = explCps[1, 3].Y - explCps[1, 0].Y;
        Assert.True(exactMidBendY < -2.0 && explMidBendY < -1.8,
            $"Expected Explicit Row 3 to follow curved master bend, got exact={exactMidBendY:F2}, expl={explMidBendY:F2}");

        // With TangentBalance = true (matching Exact's proportional taper), Row 3 should agree closely with Exact.
        double maxBalancedRow3Diff = 0.0;
        string diagDump = "";
        for (int i = 0; i < nU; i++)
        {
            double d1 = Vec3.Distance(exactCps[i, 1], balCps[i, 1]);
            double d2 = Vec3.Distance(exactCps[i, 2], balCps[i, 2]);
            double d3 = Vec3.Distance(exactCps[i, 3], balCps[i, 3]);
            if (d3 > maxBalancedRow3Diff) maxBalancedRow3Diff = d3;
            diagDump += $"[i={i}: d1={d1:F2}, d2={d2:F2}, d3={d3:F2}, ex3={exactCps[i, 3]}, bal3={balCps[i, 3]}] ";
        }
        Assert.True(maxBalancedRow3Diff < 5.0, $"Balanced Explicit Row 3 diverged from Exact: maxDiff={maxBalancedRow3Diff:F3} {diagDump}");

        // Verify smooth Row 3 control polygon spacing on default Explicit (no corner CV spike at col 0 or 3).
        double seg01 = Vec3.Distance(explCps[0, 3], explCps[1, 3]);
        double seg12 = Vec3.Distance(explCps[1, 3], explCps[2, 3]);
        double seg23 = Vec3.Distance(explCps[2, 3], explCps[3, 3]);
        double avgSeg = (seg01 + seg12 + seg23) / 3.0;
        Assert.True(seg01 < avgSeg * 1.8 && seg23 < avgSeg * 1.8,
            $"Row 3 corner CV spiked: seg01={seg01:F2}, seg12={seg12:F2}, seg23={seg23:F2}");
    }

    // -------------------------------------------------------------------------
    // 15. Decoupled Normal-Scalar Solver & ExplicitControl Default Regression (#53)
    // -------------------------------------------------------------------------

    [Fact]
    public void AlignParameters_ExplicitControlDefaultsToFalse()
    {
        var defaults = new AlignParameters();
        Assert.False(defaults.ExplicitControl);
    }

    [Fact]
    public void StronglyCrownedArchedRibbon_ExplicitControlG3_RegimeBHasZeroInteriorCvBunching()
    {
        // Build a strongly crowned & arched doubly-curved Deg 3/1sp Master ribbon whose surface normal
        // rotates by ~48 degrees across U (cylindrical crown in Y-Z) while curving strongly along V (arch in X-Z).
        int mU = 4, mV = 4;
        var masterCps = new Vec3[mU, mV];
        double crownRadius = 60.0;
        double halfCrownRad = 24.0 * System.Math.PI / 180.0; // 48 deg total normal rotation across U!

        for (int i = 0; i < mU; i++)
        {
            double u = i / 3.0;
            double phi = -halfCrownRad + u * (2.0 * halfCrownRad);
            double ny = System.Math.Sin(phi);
            double nz = System.Math.Cos(phi);
            double baseY = crownRadius * ny;
            double baseZ = crownRadius * (nz - 1.0);

            for (int j = 0; j < mV; j++)
            {
                double v = j / 3.0;
                double x = -54.0 * v; // ~18 mm per CV leg going into Master (-X)
                double archLift = 16.0 * v * v - 10.0 * v * v * v;
                masterCps[i, j] = new Vec3(x, baseY + ny * archLift, baseZ + nz * archLift);
            }
        }

        var masterSurf = new BSplineSurfaceData
        {
            UDegree = 3,
            VDegree = 3,
            UKnots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            VKnots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            ControlPoints = masterCps
        };
        var master = BuildMasterFromSurfaceV0(masterSurf, sampleCount: 65, includeStrip: true);

        // Input surface on the +X side.
        var input = CreateGridSurface(3, 1, 3, 1, 0, 50, 0, 54);
        for (int i = 0; i < 4; i++)
        {
            double u = i / 3.0;
            double phi = -halfCrownRad + u * (2.0 * halfCrownRad);
            double y = crownRadius * System.Math.Sin(phi);
            double z = crownRadius * (System.Math.Cos(phi) - 1.0);
            for (int j = 0; j < 4; j++)
            {
                double v = j / 3.0;
                input.ControlPoints[i, j] = new Vec3(1.5 + 54.0 * v, y, z + 3.0 * v);
            }
        }

        // Case 1: Force Regime B with mismatched degree (ExplicitUDegree = 4 vs Master 3) + G3 + TangentBalance.
        var resDeg4 = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 4,
            ExplicitUSpans = 1,
            ExplicitVDegree = 3,
            ExplicitVSpans = 1,
            TangentBalance = true,
            Continuity = ContinuityOrder.G3
        });

        Assert.True(resDeg4.Success, resDeg4.ErrorMessage);
        Assert.False(resDeg4.UsedExactRegimeA);
        Assert.True(resDeg4.Diagnostics!.Metrics.MaxPositionError < 0.05, $"Deg4 G0={resDeg4.Diagnostics.Metrics.MaxPositionError}");
        Assert.True(resDeg4.Diagnostics.Metrics.MaxTangentAngleDeg < 0.1, $"Deg4 G1={resDeg4.Diagnostics.Metrics.MaxTangentAngleDeg}");
        Assert.True(resDeg4.Diagnostics.Metrics.MaxCurvatureAliasError < 0.02, $"Deg4 G2={resDeg4.Diagnostics.Metrics.MaxCurvatureAliasError}");
        Assert.True(resDeg4.Diagnostics.Metrics.MaxCurvatureRateError < 0.005, $"Deg4 G3={resDeg4.Diagnostics.Metrics.MaxCurvatureRateError}");

        AssertEvenRowSpacing(resDeg4.Surface!, row: 3, minToMaxRatioThreshold: 0.5);

        // Case 2: Force Regime B on Deg 3/1 x Deg 3/1 via StartTan != EndTan (no fast-path bypass).
        var resTaper = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 3,
            ExplicitUSpans = 1,
            ExplicitVDegree = 3,
            ExplicitVSpans = 1,
            StartTangentScale = 1.0,
            EndTangentScale = 1.15,
            Continuity = ContinuityOrder.G3
        });

        Assert.True(resTaper.Success, resTaper.ErrorMessage);
        Assert.False(resTaper.UsedExactRegimeA);
        Assert.True(resTaper.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.1, $"Taper G1={resTaper.Diagnostics.Metrics.MaxTangentAngleDeg}");
        Assert.True(resTaper.Diagnostics.Metrics.MaxCurvatureAliasError < 0.02, $"Taper G2={resTaper.Diagnostics.Metrics.MaxCurvatureAliasError}");
        Assert.True(resTaper.Diagnostics.Metrics.MaxCurvatureRateError < 0.005, $"Taper G3={resTaper.Diagnostics.Metrics.MaxCurvatureRateError}");

        AssertEvenRowSpacing(resTaper.Surface!, row: 3, minToMaxRatioThreshold: 0.5);

        // Case 3: Exact-structure fast path when ExplicitControl = true, PositionInfluence = 1.0, and U/V matches Master.
        var resFast = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            ExplicitUDegree = 3,
            ExplicitUSpans = 1,
            ExplicitVDegree = 3,
            ExplicitVSpans = 1,
            PositionInfluence = 1.0,
            Continuity = ContinuityOrder.G3
        });
        var resExactOff = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            Continuity = ContinuityOrder.G3
        });

        Assert.True(resFast.Success && resExactOff.Success);
        Assert.True(resFast.UsedExactRegimeA);
        Assert.Equal(3, resFast.Surface!.UDegree);
        Assert.Equal(3, resFast.Surface.VDegree);
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                Assert.True(Vec3.Distance(resFast.Surface.ControlPoints[i, j], resExactOff.Surface!.ControlPoints[i, j]) < 1e-12);
    }

    private static void AssertEvenRowSpacing(BSplineSurfaceData surf, int row, double minToMaxRatioThreshold)
    {
        double minSeg = double.PositiveInfinity;
        double maxSeg = 0.0;
        for (int i = 1; i < surf.UCount; i++)
        {
            double len = Vec3.Distance(surf.ControlPoints[i - 1, row], surf.ControlPoints[i, row]);
            if (len < minSeg) minSeg = len;
            if (len > maxSeg) maxSeg = len;
        }
        double ratio = maxSeg > 1e-12 ? minSeg / maxSeg : 0.0;
        Assert.True(ratio > minToMaxRatioThreshold,
            $"Row {row} interior CVs bunched: minSeg={minSeg:F3}, maxSeg={maxSeg:F3}, ratio={ratio:F3} <= {minToMaxRatioThreshold}");
    }

    // -------------------------------------------------------------------------
    // P1-A: Edge + Vector Constraint & Surface Project Tests
    // -------------------------------------------------------------------------

    /// <summary>
    /// Builds an interior-projected style AlignMasterBoundary (UntrimmedStrip == null, HasSurface == true)
    /// along a doubly-curved polynomial surface z(x, y) = a*x^2 + b*y^2 + c*y^3 + d*x*y at y = y0.
    /// </summary>
    private static AlignMasterBoundary CreateAnalyticSurfaceInteriorMaster(
        double x0,
        double x1,
        double y0,
        double a,
        double b,
        double c,
        double d,
        int sampleCount = 65)
    {
        var samples = new EdgeSample[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            double x = x0 + (x1 - x0) * u;
            double y = y0;

            double z = a * x * x + b * y * y + c * y * y * y + d * x * y;
            double zx = 2 * a * x + d * y;
            double zy = 2 * b * y + 3 * c * y * y + d * x;
            double zxx = 2 * a;
            double zxy = d;
            double zyy = 2 * b + 6 * c * y;
            double zyyy = 6 * c;

            Vec3 su = new(1.0, 0.0, zx);
            Vec3 sv = new(0.0, 1.0, zy);
            Vec3 suu = new(0.0, 0.0, zxx);
            Vec3 suv = new(0.0, 0.0, zxy);
            Vec3 svv = new(0.0, 0.0, zyy);
            Vec3 svvv = new(0.0, 0.0, zyyy);

            var frame = SurfaceDifferentialFrame.FromPartials(
                su, sv, suu, suv, svv, Vec3.Zero, Vec3.Zero, Vec3.Zero, svvv,
                edgeTangent: su.UnitizeOrDefault(Vec3.XAxis),
                outwardCrossTangent: sv.UnitizeOrDefault(Vec3.YAxis));

            double rate = frame.NormalCurvatureRateAlong(frame.OutwardCrossTangent);

            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, y, z),
                EdgeTangent: frame.EdgeTangent,
                CrossTangent: frame.OutwardCrossTangent,
                SurfaceNormal: frame.SurfaceNormal,
                KappaEE: frame.KappaEE,
                KappaEC: frame.KappaEC,
                KappaCC: frame.KappaCC,
                HasSurface: true,
                CrossCurvatureRate: rate);
        }

        return new AlignMasterBoundary
        {
            Samples = samples,
            UntrimmedStrip = null,
            HasSurface = true
        };
    }

    [Fact]
    public void EdgePlusVector_WorldZ_G1_PreservesRow1XYProjectionExactly()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.015, b: 0.025, c: 0.002, d: 0.005);
        var input = CreateGridSurface(3, 2, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.4 + 0.3 * v - 0.1 * u);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Z),
                Continuity = ContinuityOrder.G1,
                ExplicitControl = true
            },
            resolvedConstraintVector: Vec3.ZAxis);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.False(result.UsedExactRegimeA);
        Assert.True(result.Diagnostics!.Metrics.MaxPositionError < 5e-4, $"G0={result.Diagnostics.Metrics.MaxPositionError}");
        Assert.True(result.Diagnostics.Metrics.MaxTangentAngleDeg < 0.02, $"G1={result.Diagnostics.Metrics.MaxTangentAngleDeg}");

        // Row 1 XY coordinates must remain invariant to < 1e-9!
        var solved = result.Surface!;
        for (int i = 0; i < solved.UCount; i++)
        {
            Assert.True(System.Math.Abs(solved.ControlPoints[i, 1].X - input.ControlPoints[i, 1].X) < 1e-9);
            Assert.True(System.Math.Abs(solved.ControlPoints[i, 1].Y - input.ControlPoints[i, 1].Y) < 1e-9);
        }
    }

    [Fact]
    public void EdgePlusVector_WorldZ_G2_PreservesRow1And2XYProjectionExactly()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.012, b: 0.03, c: 0.003, d: -0.004);
        var input = CreateGridSurface(4, 2, 4, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 9.0,
            zFunc: (u, v) => 0.5 + 0.2 * u - 0.15 * v * v);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Z),
                Continuity = ContinuityOrder.G2,
                ExplicitControl = true
            },
            resolvedConstraintVector: Vec3.ZAxis);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.Metrics.MaxPositionError < 1e-5);
        Assert.True(result.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-3);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);

        var solved = result.Surface!;
        for (int r = 1; r <= 2; r++)
        {
            for (int i = 0; i < solved.UCount; i++)
            {
                Assert.True(System.Math.Abs(solved.ControlPoints[i, r].X - input.ControlPoints[i, r].X) < 1e-9);
                Assert.True(System.Math.Abs(solved.ControlPoints[i, r].Y - input.ControlPoints[i, r].Y) < 1e-9);
            }
        }
    }

    [Fact]
    public void EdgePlusVector_WorldZ_G3_PreservesRow1To3XYProjectionExactly()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.01, b: 0.025, c: 0.004, d: 0.003);
        var input = CreateGridSurface(5, 2, 5, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 10.0,
            zFunc: (u, v) => 0.3 + 0.15 * u + 0.1 * v * v);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Z),
                Continuity = ContinuityOrder.G3,
                ExplicitControl = true
            },
            resolvedConstraintVector: Vec3.ZAxis);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.Metrics.MaxPositionError < 1e-5);
        Assert.True(result.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-3);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureRateError < 2e-3);

        var solved = result.Surface!;
        for (int r = 1; r <= 3; r++)
        {
            for (int i = 0; i < solved.UCount; i++)
            {
                Assert.True(System.Math.Abs(solved.ControlPoints[i, r].X - input.ControlPoints[i, r].X) < 1e-9);
                Assert.True(System.Math.Abs(solved.ControlPoints[i, r].Y - input.ControlPoints[i, r].Y) < 1e-9);
            }
        }
    }

    [Fact]
    public void EdgePlusVector_ObliqueVector_G3_PreservesPerpendicular2DSilhouetteExactly()
    {
        Vec3 obliqueD = new Vec3(0.25, -0.30, 1.0).UnitizeOrDefault(Vec3.ZAxis);
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.012, b: 0.02, c: 0.003, d: -0.002);
        var input = CreateGridSurface(5, 2, 5, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 10.0,
            zFunc: (u, v) => 0.6 - 0.2 * v);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Picked, CustomDirection: obliqueD),
                Continuity = ContinuityOrder.G3,
                ExplicitControl = true
            },
            resolvedConstraintVector: obliqueD);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.Metrics.MaxTangentAngleDeg < 1e-3);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureRateError < 2e-3);

        // Displacement of every CV in Rows 1..3 must be strictly collinear with obliqueD: ||delta x d|| < 1e-9!
        var solved = result.Surface!;
        for (int r = 1; r <= 3; r++)
        {
            for (int i = 0; i < solved.UCount; i++)
            {
                Vec3 delta = solved.ControlPoints[i, r] - input.ControlPoints[i, r];
                double perpErr = Vec3.Cross(delta, obliqueD).Length;
                Assert.True(perpErr < 1e-9, $"Row {r}, CV {i} drifted {perpErr} perpendicular to constraint vector.");
            }
        }
    }

    [Fact]
    public void EdgePlusVector_RationalWeightedSurface_G2_PreservesSilhouetteAndWeights()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.01, b: 0.02, c: 0.0, d: 0.0);
        var input = CreateGridSurface(3, 2, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.35 + 0.2 * v,
            weightFunc: (i, j) => 1.0 + 0.12 * System.Math.Sin(i + j));

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Z),
                Continuity = ContinuityOrder.G2,
                ExplicitControl = true
            },
            resolvedConstraintVector: Vec3.ZAxis);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Surface!.IsRational);
        Assert.True(result.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.05, $"Rational G1={result.Diagnostics.Metrics.MaxTangentAngleDeg}");
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 0.02, $"Rational G2={result.Diagnostics.Metrics.MaxCurvatureAliasError}");

        for (int r = 1; r <= 2; r++)
        {
            for (int i = 0; i < result.Surface.UCount; i++)
            {
                Assert.True(System.Math.Abs(result.Surface.ControlPoints[i, r].X - input.ControlPoints[i, r].X) < 1e-9);
                Assert.True(System.Math.Abs(result.Surface.ControlPoints[i, r].Y - input.ControlPoints[i, r].Y) < 1e-9);
                Assert.Equal(input.Weights![i, r], result.Surface.Weights![i, r], 12);
            }
        }
    }

    [Theory]
    [InlineData(SurfaceBoundarySide.SouthVMin)]
    [InlineData(SurfaceBoundarySide.NorthVMax)]
    [InlineData(SurfaceBoundarySide.WestUMin)]
    [InlineData(SurfaceBoundarySide.EastUMax)]
    public void EdgePlusVector_AllFourBoundarySides_PreservesRow1And2XYProjection(SurfaceBoundarySide side)
    {
        var input = CreateGridSurface(3, 2, 3, 2, x0: 0.0, x1: 10.0, y0: 0.0, y1: 10.0,
            zFunc: (u, v) => 0.25 + 0.15 * u - 0.1 * v);

        // Build a geometrically consistent planar tilted master along the selected input boundary side
        // (points lie strictly on the plane with normal nMaster: nMaster . (P - P0) = 0).
        var canonical = AlignCanonicalizer.ToCanonical(input, side, out _);
        const int sampleCount = 33;
        var samples = new EdgeSample[sampleCount];
        Vec3 nMaster = new Vec3(0.08, -0.10, 1.0).UnitizeOrDefault(Vec3.ZAxis);
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            BSplineBasis.EvaluateSurfaceRational(canonical, u, 0.0, out Vec3 pRaw, out Vec3 su, out Vec3 sv, out _, out _, out _);
            double zPlane = (-nMaster.X * pRaw.X - nMaster.Y * pRaw.Y) / nMaster.Z;
            Vec3 p = new(pRaw.X, pRaw.Y, zPlane);
            Vec3 eTan = new Vec3(su.X, su.Y, (-nMaster.X * su.X - nMaster.Y * su.Y) / nMaster.Z).UnitizeOrDefault(Vec3.XAxis);
            Vec3 cross = Vec3.Cross(nMaster, eTan).UnitizeOrDefault(Vec3.YAxis);
            if (Vec3.Dot(cross, sv) < 0.0) cross = -cross;
            samples[k] = new EdgeSample(u, p, eTan, cross, nMaster, 0.0, 0.0, 0.0, true, 0.0);
        }
        var master = new AlignMasterBoundary { Samples = samples, HasSurface = true };

        var result = AlignSolver.Solve(
            input,
            side,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Z),
                Continuity = ContinuityOrder.G2,
                ExplicitControl = true
            },
            resolvedConstraintVector: Vec3.ZAxis);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.Metrics.MaxTangentAngleDeg < 1e-3);

        var solvedCanon = AlignCanonicalizer.ToCanonical(result.Surface!, side, out _);
        for (int r = 1; r <= 2; r++)
        {
            for (int i = 0; i < solvedCanon.UCount; i++)
            {
                Assert.True(System.Math.Abs(solvedCanon.ControlPoints[i, r].X - canonical.ControlPoints[i, r].X) < 1e-9);
                Assert.True(System.Math.Abs(solvedCanon.ControlPoints[i, r].Y - canonical.ControlPoints[i, r].Y) < 1e-9);
            }
        }
    }

    [Fact]
    public void EdgePlusVector_NormalMode_G3_MovesStrictlyAlongGrevilleNormals()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.015, b: 0.025, c: 0.003, d: 0.004);
        var input = CreateGridSurface(5, 2, 5, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 10.0,
            zFunc: (u, v) => 0.4 + 0.1 * v);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Normal),
                Continuity = ContinuityOrder.G3,
                PositionInfluence = 1.0,
                ExplicitControl = true
            },
            resolvedConstraintVector: null);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Empty(result.Warnings);
        Assert.True(result.Diagnostics!.Metrics.MaxTangentAngleDeg < 1e-3);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureRateError < 2e-3);

        // Verify each CV in Rows 1..3 moved strictly along its local master Greville normal.
        var solved = result.Surface!;
        var grevilleU = BSplineBasis.ComputeGrevilleAbscissae(input.UCount, input.UDegree, input.UKnots);
        for (int r = 1; r <= 3; r++)
        {
            for (int i = 0; i < solved.UCount; i++)
            {
                Vec3 nG = master.EvaluateAt(grevilleU[i]).SurfaceNormal;
                Vec3 delta = solved.ControlPoints[i, r] - input.ControlPoints[i, r];
                Assert.True(Vec3.Cross(delta, nG).Length < 1e-8);
            }
        }
    }

    [Fact]
    public void EdgePlusVector_GrazingVectorNearlyParallelToTangentPlane_EmitsWarningAndStaysFinite()
    {
        // Flat XY master (normal = +Z); constraint vector is nearly horizontal (d · n = 0.02 < 0.08).
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.0, b: 0.0, c: 0.0, d: 0.0);
        var input = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.2 * v);
        Vec3 grazingD = new Vec3(0.0, 0.9998, 0.02).UnitizeOrDefault(Vec3.YAxis);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Picked, CustomDirection: grazingD),
                Continuity = ContinuityOrder.G2,
                ExplicitControl = true
            },
            resolvedConstraintVector: grazingD);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Contains(result.Warnings, w => w.Contains("nearly parallel", StringComparison.OrdinalIgnoreCase));
        for (int i = 0; i < result.Surface!.UCount; i++)
            for (int j = 0; j < result.Surface.VCount; j++)
                Assert.True(result.Surface.ControlPoints[i, j].IsFinite);
    }

    [Fact]
    public void EdgePlusVector_PickedUnsetVector_EmitsPickWarningAndFallsBackSafely()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.01, b: 0.02, c: 0.0, d: 0.0);
        var input = CreateGridSurface(4, 1, 4, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.5 + 0.1 * v);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Picked),
                Continuity = ContinuityOrder.G2,
                ExplicitControl = true
            },
            resolvedConstraintVector: null);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.Contains(result.Warnings, w => w.Contains("No picked vector set yet", StringComparison.OrdinalIgnoreCase));
        Assert.True(result.Diagnostics!.Metrics.MaxCurvatureAliasError < 1e-3);
    }

    [Fact]
    public void EdgePlusVector_ExplicitControlFalse_BypassesRegimeAAndPreservesSilhouette()
    {
        // Even with an exact untrimmed master strip and ExplicitControl = false, Edge+Vector must bypass Regime A.
        var masterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: -8.0,
            zFunc: (u, v) => 0.25 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);
        var input = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.3 * v);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Edge,
                VectorConstraint = true,
                VectorSpec = new AlignVectorSpec(Mode: AlignVectorMode.Z),
                Continuity = ContinuityOrder.G2,
                ExplicitControl = false
            },
            resolvedConstraintVector: Vec3.ZAxis);

        Assert.True(result.Success, result.ErrorMessage);
        Assert.False(result.UsedExactRegimeA);
        Assert.True(result.Diagnostics!.Metrics.MaxTangentAngleDeg < 1e-3);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-3);

        for (int r = 1; r <= 2; r++)
        {
            for (int i = 0; i < result.Surface!.UCount; i++)
            {
                Assert.True(System.Math.Abs(result.Surface.ControlPoints[i, r].X - input.ControlPoints[i, r].X) < 1e-9);
                Assert.True(System.Math.Abs(result.Surface.ControlPoints[i, r].Y - input.ControlPoints[i, r].Y) < 1e-9);
            }
        }
    }

    [Theory]
    [InlineData(ContinuityOrder.G0)]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void ProjectMode_PlanarInteriorTarget_ConvergesToMachinePrecision(ContinuityOrder order)
    {
        // Tilted planar projected target surface: z(x, y) = 0.2*x - 0.15*y + 1.0 (zero curvature).
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 2.0, a: 0.0, b: 0.0, c: 0.0, d: 0.0);
        var input = CreateGridSurface(4, 1, 4, 1, x0: 0.0, x1: 10.0, y0: 2.0, y1: 10.0,
            zFunc: (u, v) => 2.0 + 0.5 * v - 0.3 * u);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Project,
                Continuity = order,
                ShrinkToFit = false,
                NoCos = true
            });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.False(result.UsedExactRegimeA);
        Assert.True(result.Diagnostics!.Metrics.MaxPositionError < 1e-8);
        if (order >= ContinuityOrder.G1)
            Assert.True(result.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        if (order >= ContinuityOrder.G2)
            Assert.True(result.Diagnostics.Metrics.MaxCurvatureAbsoluteError < 1e-6);
        if (order >= ContinuityOrder.G3)
            Assert.True(result.Diagnostics.Metrics.MaxCurvatureRateError < 1e-5);
    }

    [Fact]
    public void ProjectMode_CylindricalInteriorTarget_G2AndG3_MatchesExactNormalCurvatureAndRate()
    {
        // Cylindrical target along X: z(x, y) = R*(cos(y/R) - 1) around y = 0 => exact normal curvature -1/R along Y.
        double radius = 25.0;
        const int sampleCount = 65;
        var samples = new EdgeSample[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            double x = 10.0 * u;
            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, 0.0, 0.0),
                EdgeTangent: Vec3.XAxis,
                CrossTangent: Vec3.YAxis,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: -1.0 / radius,
                HasSurface: true,
                CrossCurvatureRate: 0.0);
        }
        var master = new AlignMasterBoundary { Samples = samples, HasSurface = true };
        var input = CreateGridSurface(4, 1, 5, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 1.2 + 0.1 * u);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Project,
                Continuity = ContinuityOrder.G3
            });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.Metrics.MaxPositionError < 1e-8);
        Assert.True(result.Diagnostics.Metrics.MaxTangentAngleDeg < 1e-6);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 1e-5);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureRateError < 1e-4);
    }

    [Fact]
    public void ProjectMode_DoublyCurvedArchTarget_G3_WithPartialSubDomain_MatchesSmoothly()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 12.0, 1.0, a: -0.02, b: 0.03, c: 0.004, d: -0.005);
        var input = CreateGridSurface(5, 2, 5, 1, x0: 2.0, x1: 10.0, y0: 1.0, y1: 9.0,
            zFunc: (u, v) => 0.8 + 0.2 * v);

        var result = AlignSolver.Solve(
            input,
            SurfaceBoundarySide.SouthVMin,
            master,
            new AlignParameters
            {
                AlignmentType = SurfaceAlignmentType.Project,
                Continuity = ContinuityOrder.G3,
                Partial = true,
                PartialStart = 0.15,
                PartialEnd = 0.85,
                ShrinkToFit = true
            });

        Assert.True(result.Success, result.ErrorMessage);
        Assert.True(result.Diagnostics!.Metrics.MaxPositionError < 1e-4);
        Assert.True(result.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 0.01);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureRateError < 0.005);
    }

    [Fact]
    public void ProjectMode_IgnoresStaleEdgeSkewAndTangentBalance()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.01, b: 0.02, c: 0.0, d: 0.0);
        var input = CreateGridSurface(4, 1, 4, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.3 + 0.1 * v);

        var cleanProj = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Project,
            Continuity = ContinuityOrder.G2
        });
        var staleEdgePropsProj = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Project,
            Continuity = ContinuityOrder.G2,
            StartOuterEdge = AlignOuterEdgeMode.Skew,
            EndOuterEdge = AlignOuterEdgeMode.Skew,
            StartSkewAngleDeg = 35.0,
            EndSkewAngleDeg = -35.0,
            TangentBalance = true
        });

        Assert.True(cleanProj.Success && staleEdgePropsProj.Success);
        for (int i = 0; i < cleanProj.Surface!.UCount; i++)
            for (int j = 0; j < cleanProj.Surface.VCount; j++)
                Assert.True(Vec3.Distance(cleanProj.Surface.ControlPoints[i, j], staleEdgePropsProj.Surface!.ControlPoints[i, j]) < 1e-12);
    }

    [Fact]
    public void AlignParameters_P1ADefaults_AreBackwardsCompatible()
    {
        var p = new AlignParameters();
        Assert.Equal(SurfaceAlignmentType.Edge, p.AlignmentType);
        Assert.False(p.VectorConstraint);
        Assert.Equal(AlignVectorMode.Normal, p.VectorSpec.Mode);
        Assert.False(p.ShrinkToFit);
        Assert.False(p.NoCos);
        Assert.True(p.ExtendCos);
    }

    [Fact]
    public void HighDegree9_MultiSegmentG1KinkedMaster_FairingZero_NoZigzagOrExplosion()
    {
        // Multi-segment G1 master with a sharp curvature jump at midpoint u = 0.5 (kink in 2nd derivative)
        // aligned at Deg 9 / 1sp (4x10 CVs) with user FairingWeight = 0.0:
        // Direct CV-column prior + degree-adaptive D2 auto-fairing must keep Rows 0, 1, 2 strictly monotone along X!
        const int sampleCount = 65;
        var samples = new EdgeSample[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            double x = 20.0 * u;
            // Piecewise smooth G1 curve in XZ with curvature jump at u = 0.5 (x = 10).
            double z = u <= 0.5
                ? 0.01 * x * x
                : 1.0 + 0.2 * (x - 10.0) - 0.015 * (x - 10.0) * (x - 10.0);
            double zx = u <= 0.5
                ? 0.02 * x
                : 0.2 - 0.03 * (x - 10.0);
            double kappaCC = u <= 0.5 ? -0.02 : -0.06; // Step jump in cross curvature across segment seam!

            Vec3 eTan = new Vec3(1.0, 0.0, zx).UnitizeOrDefault(Vec3.XAxis);
            Vec3 normal = new Vec3(-zx, 0.0, 1.0).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 cross = Vec3.Cross(normal, eTan).UnitizeOrDefault(Vec3.YAxis);

            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, 0.0, z),
                EdgeTangent: eTan,
                CrossTangent: cross,
                SurfaceNormal: normal,
                KappaEE: u <= 0.5 ? 0.02 : -0.03,
                KappaEC: 0.0,
                KappaCC: kappaCC,
                HasSurface: true,
                CrossCurvatureRate: 0.0);
        }

        var master = new AlignMasterBoundary { Samples = samples, UntrimmedStrip = null, HasSurface = true };
        var input = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 12.0,
            zFunc: (u, v) => 0.5 + 0.1 * v);

        var result = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            ExplicitUDegree = 9,
            ExplicitUSpans = 1,
            ExplicitVDegree = 3,
            ExplicitVSpans = 1,
            FairingWeight = 0.0,
            PositionInfluence = 0.0
        });

        Assert.True(result.Success, result.ErrorMessage);
        var surf = result.Surface!;
        Assert.Equal(9, surf.UDegree);
        Assert.Equal(10, surf.UCount);

        // Verify Rows 0, 1, 2 progress strictly monotonically along X with NO Runge zigzagging or CV explosion!
        for (int r = 0; r <= 2; r++)
        {
            for (int i = 1; i < surf.UCount; i++)
            {
                double dx = surf.ControlPoints[i, r].X - surf.ControlPoints[i - 1, r].X;
                Assert.True(dx > 0.25, $"Row {r} CV {i - 1}->{i} zigzagged/bunched: dx={dx:F4}");
                Assert.True(System.Math.Abs(surf.ControlPoints[i, r].Z) < 10.0,
                    $"Row {r} CV {i} exploded in Z: {surf.ControlPoints[i, r].Z:F4}");
            }
        }

        Assert.True(result.Diagnostics!.Metrics.MaxPositionError < 0.05, $"G0={result.Diagnostics.Metrics.MaxPositionError}");
        // Single-span Deg 9 polynomial across a sharp C1 inflection-reversal curvature jump stays bounded without explosion.
        Assert.True(result.Diagnostics.Metrics.MaxTangentAngleDeg < 2.0, $"G1={result.Diagnostics.Metrics.MaxTangentAngleDeg}");
    }

    [Fact]
    public void Degree5_PosInflZero_FormsStraightRadiatingCvColumns()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 12.0, 0.0, a: 0.012, b: 0.02, c: 0.002, d: 0.003);
        var input = CreateGridSurface(5, 1, 3, 1, x0: 0.0, x1: 12.0, y0: 0.0, y1: 10.0,
            zFunc: (u, v) => 0.3 + 0.1 * v);

        var result = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            ExplicitUDegree = 5,
            ExplicitUSpans = 1,
            ExplicitVDegree = 3,
            ExplicitVSpans = 1,
            PositionInfluence = 0.0
        });

        Assert.True(result.Success, result.ErrorMessage);
        var surf = result.Surface!;
        Assert.True(result.Diagnostics!.Metrics.MaxPositionError < 0.01);
        Assert.True(result.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(result.Diagnostics.Metrics.MaxCurvatureAliasError < 0.02);

        // Verify even spacing along Rows 0, 1, 2 and straight radiating columns (Row0->Row1 aligned with Row1->Row2).
        for (int r = 0; r <= 2; r++)
            AssertEvenRowSpacing(surf, r, minToMaxRatioThreshold: 0.65);

        for (int i = 0; i < surf.UCount; i++)
        {
            Vec3 leg01 = (surf.ControlPoints[i, 1] - surf.ControlPoints[i, 0]).UnitizeOrDefault(Vec3.YAxis);
            Vec3 leg12 = (surf.ControlPoints[i, 2] - surf.ControlPoints[i, 1]).UnitizeOrDefault(Vec3.YAxis);
            double colAngleDeg = Vec3.AngleDegrees(leg01, leg12);
            Assert.True(colAngleDeg < 15.0, $"Column {i} kinked between Row0->1 and Row1->2: {colAngleDeg:F2} deg");
        }
    }

    [Fact]
    public void InteriorCos_EdgeAlignWithSkewedIsoCrossDirection_MatchesProjectWithZeroJump()
    {
        // Interior COS (UntrimmedStrip == null) whose underlying surface has a heavily skewed IsoCrossDirection (45 deg):
        // Clicking "Use COS" (Project -> Edge with EdgeAlign) must produce identical CVs (< 1e-3), NOT pull onto skewed UV iso!
        var baseMaster = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.01, b: 0.02, c: 0.0, d: 0.0);
        var skewedSamples = new EdgeSample[baseMaster.Samples.Length];
        for (int k = 0; k < baseMaster.Samples.Length; k++)
        {
            EdgeSample s = baseMaster.Samples[k];
            Vec3 skewedIso = (s.CrossTangent * 0.70710678 + s.EdgeTangent * 0.70710678).UnitizeOrDefault(s.CrossTangent);
            skewedSamples[k] = s with { IsoCrossDirection = skewedIso };
        }
        var cosMaster = new AlignMasterBoundary { Samples = skewedSamples, UntrimmedStrip = null, HasSurface = true };
        var input = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.4 + 0.1 * v);

        var projRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, cosMaster, new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Project,
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true
        });
        var edgeCosRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, cosMaster, new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Edge,
            StartOuterEdge = AlignOuterEdgeMode.EdgeAlign,
            EndOuterEdge = AlignOuterEdgeMode.EdgeAlign,
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true
        });

        Assert.True(projRes.Success && edgeCosRes.Success);
        double maxDiff = 0.0;
        for (int i = 0; i < projRes.Surface!.UCount; i++)
        {
            for (int j = 0; j < projRes.Surface.VCount; j++)
            {
                double d = Vec3.Distance(projRes.Surface.ControlPoints[i, j], edgeCosRes.Surface!.ControlPoints[i, j]);
                if (d > maxDiff) maxDiff = d;
            }
        }
        Assert.True(maxDiff < 1e-3, $"Use COS jumped by {maxDiff:F6} mm between Project and Edge (EdgeAlign)!");
    }

    [Fact]
    public void CurvedEdge_Skew_PreservesSmoothInteriorFanFlowAndBlendsEndpointDeltas()
    {
        // Strongly curved planar S-bow / arched edge in XY (normal = +Z) while the input surface has
        // parallel +Y columns (so priorSv has large varying angles relative to local CrossTangent(u) along the arc!).
        // Specifically: master edge is y(u) = 3.0 * sin(pi * u) on x in [0, 12], so local CrossTangent tilts by
        // ~-38 deg at u=0, 0 deg at u=0.5, and +38 deg at u=1, while priorSv is parallel to +Y (+38 deg at u=0, 0 at u=0.5, -38 at u=1).
        const int sampleCount = 65;
        var samples = new EdgeSample[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            double x = 12.0 * u;
            double y = 3.0 * System.Math.Sin(System.Math.PI * u);
            double dx = 12.0;
            double dy = 3.0 * System.Math.PI * System.Math.Cos(System.Math.PI * u);
            Vec3 eTan = new Vec3(dx, dy, 0.0).UnitizeOrDefault(Vec3.XAxis);
            Vec3 normal = Vec3.ZAxis;
            Vec3 cross = Vec3.Cross(normal, eTan).UnitizeOrDefault(Vec3.YAxis);
            if (cross.Y < 0.0) cross = -cross;

            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, y, 0.0),
                EdgeTangent: eTan,
                CrossTangent: cross,
                SurfaceNormal: normal,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true,
                CrossCurvatureRate: 0.0);
        }
        var master = new AlignMasterBoundary { Samples = samples, UntrimmedStrip = null, HasSurface = true };

        // Input surface (5x4 CVs) whose columns run straight in +Y (creating natural corner skews at u=0 and u=1).
        var input = CreateGridSurface(4, 1, 3, 1, x0: 0.0, x1: 12.0, y0: 0.0, y1: 10.0,
            zFunc: (u, v) => 0.2 * v);

        // Compute natural prior corner angles in master frame at u=0 and u=1.
        double startNatDeg = System.Math.Atan2(Vec3.Dot(Vec3.YAxis, samples[0].EdgeTangent), Vec3.Dot(Vec3.YAxis, samples[0].CrossTangent)) * (180.0 / System.Math.PI);
        double endNatDeg = System.Math.Atan2(Vec3.Dot(Vec3.YAxis, samples[^1].EdgeTangent), Vec3.Dot(Vec3.YAxis, samples[^1].CrossTangent)) * (180.0 / System.Math.PI);

        // (a) When StartSkewAngleDeg/EndSkewAngleDeg match the natural corner angles, Skew must match Project identically!
        var projRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Project,
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true
        });
        var naturalSkewRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Edge,
            StartOuterEdge = AlignOuterEdgeMode.Skew,
            EndOuterEdge = AlignOuterEdgeMode.Skew,
            StartSkewAngleDeg = startNatDeg,
            EndSkewAngleDeg = endNatDeg,
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true
        });

        Assert.True(projRes.Success && naturalSkewRes.Success);
        double maxMatchDiff = 0.0;
        for (int i = 0; i < projRes.Surface!.UCount; i++)
        {
            for (int j = 0; j < projRes.Surface.VCount; j++)
            {
                double d = Vec3.Distance(projRes.Surface.ControlPoints[i, j], naturalSkewRes.Surface!.ControlPoints[i, j]);
                if (d > maxMatchDiff) maxMatchDiff = d;
            }
        }
        Assert.True(maxMatchDiff < 1e-4, $"Natural-angle Skew diverged from Project by {maxMatchDiff:F6} mm (interior column kink)!");

        // (b) Dialing StartSkew by +15 deg and EndSkew by -15 deg smoothly rotates endpoints while preserving smooth interior columns.
        double targetStartDeg = startNatDeg + 15.0;
        double targetEndDeg = endNatDeg - 15.0;
        var dialSkewRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Edge,
            StartOuterEdge = AlignOuterEdgeMode.Skew,
            EndOuterEdge = AlignOuterEdgeMode.Skew,
            StartSkewAngleDeg = targetStartDeg,
            EndSkewAngleDeg = targetEndDeg,
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true
        });

        Assert.True(dialSkewRes.Success, dialSkewRes.ErrorMessage);
        var surf = dialSkewRes.Surface!;
        Assert.True(dialSkewRes.Diagnostics!.Metrics.MaxTangentAngleDeg < 1e-4);

        // Verify both corner departure tangents hit their target Skew angles accurately.
        BSplineBasis.EvaluateSurfaceRational(surf, 0.0, 0.0, out _, out _, out Vec3 svStart, out _, out _, out _);
        BSplineBasis.EvaluateSurfaceRational(surf, 1.0, 0.0, out _, out _, out Vec3 svEnd, out _, out _, out _);
        Vec3 tStart = svStart.ProjectOntoPlane(samples[0].SurfaceNormal).UnitizeOrDefault(Vec3.YAxis);
        Vec3 tEnd = svEnd.ProjectOntoPlane(samples[^1].SurfaceNormal).UnitizeOrDefault(Vec3.YAxis);
        double actualStartDeg = System.Math.Atan2(Vec3.Dot(tStart, samples[0].EdgeTangent), Vec3.Dot(tStart, samples[0].CrossTangent)) * (180.0 / System.Math.PI);
        double actualEndDeg = System.Math.Atan2(Vec3.Dot(tEnd, samples[^1].EdgeTangent), Vec3.Dot(tEnd, samples[^1].CrossTangent)) * (180.0 / System.Math.PI);

        Assert.True(System.Math.Abs(actualStartDeg - targetStartDeg) < 0.5, $"Start skew expected {targetStartDeg:F2}, got {actualStartDeg:F2}");
        Assert.True(System.Math.Abs(actualEndDeg - targetEndDeg) < 0.5, $"End skew expected {targetEndDeg:F2}, got {actualEndDeg:F2}");

        // Interior columns stay smoothly ordered without crossing or bunching.
        AssertEvenRowSpacing(surf, row: 1, minToMaxRatioThreshold: 0.4);
        AssertEvenRowSpacing(surf, row: 2, minToMaxRatioThreshold: 0.35);
    }

    [Fact]
    public void TrimmedCos_MixedEdgeAlignAndSkew_DoesNotLeakSkewedIsoCrossDirection()
    {
        // Trimmed / COS master (UntrimmedStrip == null) with a heavily skewed 50-deg IsoCrossDirection populated:
        // Mixed Start = EdgeAlign + End = Skew (0 deg) must NOT leak IsoCrossDirection into either Start or interior columns!
        var baseMaster = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.01, b: 0.02, c: 0.0, d: 0.0);
        var withIsoSamples = new EdgeSample[baseMaster.Samples.Length];
        var withoutIsoSamples = new EdgeSample[baseMaster.Samples.Length];
        double rad50 = 50.0 * System.Math.PI / 180.0;

        for (int k = 0; k < baseMaster.Samples.Length; k++)
        {
            EdgeSample s = baseMaster.Samples[k];
            Vec3 skewedIso = (s.CrossTangent * System.Math.Cos(rad50) + s.EdgeTangent * System.Math.Sin(rad50))
                .UnitizeOrDefault(s.CrossTangent);
            withIsoSamples[k] = s with { IsoCrossDirection = skewedIso };
            withoutIsoSamples[k] = s with { IsoCrossDirection = null };
        }

        var cosWithIso = new AlignMasterBoundary { Samples = withIsoSamples, UntrimmedStrip = null, HasSurface = true };
        var cosWithoutIso = new AlignMasterBoundary { Samples = withoutIsoSamples, UntrimmedStrip = null, HasSurface = true };
        var input = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.3 + 0.1 * v);

        var mixedParams = new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Edge,
            StartOuterEdge = AlignOuterEdgeMode.EdgeAlign,
            EndOuterEdge = AlignOuterEdgeMode.Skew,
            EndSkewAngleDeg = 12.0,
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true
        };

        var resWithIso = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, cosWithIso, mixedParams);
        var resWithoutIso = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, cosWithoutIso, mixedParams);

        Assert.True(resWithIso.Success && resWithoutIso.Success);
        for (int i = 0; i < resWithIso.Surface!.UCount; i++)
        {
            for (int j = 0; j < resWithIso.Surface.VCount; j++)
            {
                double diff = Vec3.Distance(resWithIso.Surface.ControlPoints[i, j], resWithoutIso.Surface!.ControlPoints[i, j]);
                Assert.True(diff < 1e-12, $"IsoCrossDirection leaked on trimmed/COS mixed EdgeAlign+Skew at ({i},{j}): diff={diff}");
            }
        }
    }

    [Fact]
    public void AlignParameters_DefaultVectorMode_IsNormal()
    {
        var p = new AlignParameters();
        Assert.Equal(AlignVectorMode.Normal, p.VectorSpec.Mode);
    }

    [Fact]
    public void ProjectMode_NearPerpendicularCrossingInput_DoesNotInvertOrTwistCvs()
    {
        // Smooth curved master boundary with a consistent +Y outward cross tangent (representing a
        // multi-surface projected path whose tangent plane rotates cleanly across the seam).
        const int sampleCount = 65;
        var samples = new EdgeSample[sampleCount];
        for (int k = 0; k < sampleCount; k++)
        {
            double u = (double)k / (sampleCount - 1);
            double x = 10.0 * u;
            double tilt = -0.18 + 0.36 * u; // smooth pitch from -10° to +10°
            Vec3 eTan = Vec3.XAxis;
            Vec3 normal = new Vec3(0.0, -System.Math.Sin(tilt), System.Math.Cos(tilt)).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 cross = Vec3.Cross(normal, eTan).UnitizeOrDefault(Vec3.YAxis);
            if (cross.Y < 0.0) cross = -cross;

            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, 0.0, 0.0),
                EdgeTangent: eTan,
                CrossTangent: cross,
                SurfaceNormal: normal,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true,
                CrossCurvatureRate: 0.0);
        }
        var master = new AlignMasterBoundary { Samples = samples, UntrimmedStrip = null, HasSurface = true };

        // Input surface whose departure vector crosses 90° relative to the master tangent plane
        // (tilted backward on one side and forward on the other).
        var input = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => v * 8.0);
        for (int i = 0; i < input.UCount; i++)
        {
            double u = (double)i / (input.UCount - 1);
            double sway = (-0.18 + 0.36 * u) * 2.0; // crosses 0 across U
            for (int j = 1; j < input.VCount; j++)
            {
                Vec3 cp = input.ControlPoints[i, j];
                input.ControlPoints[i, j] = new Vec3(cp.X, j * sway, cp.Z);
            }
        }

        var res = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Project,
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.NotNull(res.Surface);
        Assert.NotNull(res.Diagnostics);
        Assert.True(res.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.2,
            $"Unexpected G1 flip/error: {res.Diagnostics.Metrics.MaxTangentAngleDeg:F3} deg");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.05,
            $"Unexpected G2 error: {res.Diagnostics.Metrics.MaxCurvatureAliasError:F4}");

        var surf = res.Surface!;
        for (int i = 0; i < surf.UCount; i++)
        {
            double u = (double)i / (surf.UCount - 1);
            EdgeSample ms = master.EvaluateAt(u);
            Vec3 leg = surf.ControlPoints[i, 1] - surf.ControlPoints[i, 0];
            Assert.True(Vec3.Dot(leg, ms.CrossTangent) > 0.0,
                $"Column {i} Row 1 inverted backward relative to master CrossTangent.");
        }
    }

    [Fact]
    public void ExplicitControl_OptimizeCvLayout_UniformizesUnevenRow0WithinToleranceAndKeepsG2()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.005, b: 0.01, c: 0.0, d: 0.0);
        var input = CreateGridSurface(5, 1, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0,
            zFunc: (u, v) => 0.1 * v);

        // Intentionally bunch interior columns in U to create highly uneven CV spacing.
        for (int i = 1; i < input.UCount - 1; i++)
        {
            for (int j = 0; j < input.VCount; j++)
            {
                Vec3 p = input.ControlPoints[i, j];
                double bunchedX = 1.5 + 0.8 * i;
                input.ControlPoints[i, j] = new Vec3(bunchedX, p.Y, p.Z);
            }
        }

        const double tol = 0.05;
        var baseRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            OptimizeCvLayout = false,
            Continuity = ContinuityOrder.G2,
            PositionInfluence = 0.0
        }, modelAbsoluteTolerance: tol);

        var optRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            OptimizeCvLayout = true,
            Continuity = ContinuityOrder.G2,
            PositionInfluence = 0.0
        }, modelAbsoluteTolerance: tol);

        Assert.True(baseRes.Success && optRes.Success);
        Assert.NotNull(baseRes.Surface);
        Assert.NotNull(optRes.Surface);

        // Row 0 spacing spread must improve noticeably while staying strictly within tolerance + continuity.
        double SpreadRatio(BSplineSurfaceData s, int row)
        {
            double minL = double.PositiveInfinity, maxL = 0.0;
            for (int i = 0; i < s.UCount - 1; i++)
            {
                double d = Vec3.Distance(s.ControlPoints[i, row], s.ControlPoints[i + 1, row]);
                if (d < minL) minL = d;
                if (d > maxL) maxL = d;
            }
            return maxL > 1e-12 ? minL / maxL : 0.0;
        }

        Assert.True(SpreadRatio(optRes.Surface!, 0) >= SpreadRatio(baseRes.Surface!, 0) - 1e-4,
            "OptimizeCvLayout should not worsen Row 0 spacing uniformity.");
        Assert.True(SpreadRatio(optRes.Surface!, 1) > SpreadRatio(baseRes.Surface!, 1),
            "OptimizeCvLayout should improve Row 1 spacing uniformity.");
        Assert.True(optRes.Diagnostics!.Metrics.MaxPositionError <= tol + 0.01,
            $"Row 0 exceeded tolerance budget: G0={optRes.Diagnostics.Metrics.MaxPositionError:F4}");
        Assert.True(optRes.Diagnostics.Metrics.MaxTangentAngleDeg < 0.15,
            $"G1 degraded after OptimizeCvLayout: {optRes.Diagnostics.Metrics.MaxTangentAngleDeg:F3} deg");
        Assert.True(optRes.Diagnostics.Metrics.MaxCurvatureAliasError < 0.05,
            $"G2 degraded after OptimizeCvLayout: {optRes.Diagnostics.Metrics.MaxCurvatureAliasError:F4}");
    }

    [Fact]
    public void ExplicitControl_OptimizeCvLayout_UniformizesInteriorRowsAndPreservesOppositeBoundary()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.0, b: 0.0, c: 0.0, d: 0.0);
        // 5 cross rows (vDeg = 4, 1 span) so row 3 is a free interior row between G2 band (0..2) and opposite boundary (4).
        var input = CreateGridSurface(4, 1, 4, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 10.0);

        // Perturb the free interior row (row 3) unevenly along X and Y.
        input.ControlPoints[1, 3] = new Vec3(input.ControlPoints[1, 3].X + 0.8, input.ControlPoints[1, 3].Y - 1.1, 0.0);
        input.ControlPoints[2, 3] = new Vec3(input.ControlPoints[2, 3].X - 0.9, input.ControlPoints[2, 3].Y + 1.2, 0.0);
        input.ControlPoints[3, 3] = new Vec3(input.ControlPoints[3, 3].X + 0.7, input.ControlPoints[3, 3].Y - 0.8, 0.0);

        var origOpp = new Vec3[input.UCount];
        for (int i = 0; i < input.UCount; i++)
            origOpp[i] = input.ControlPoints[i, input.VCount - 1];

        var baseRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            OptimizeCvLayout = false,
            Continuity = ContinuityOrder.G2
        });
        var optRes = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = true,
            OptimizeCvLayout = true,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(baseRes.Success && optRes.Success);

        // Opposite boundary row must remain strictly untouched.
        for (int i = 0; i < origOpp.Length; i++)
        {
            Assert.True(Vec3.Distance(origOpp[i], optRes.Surface!.ControlPoints[i, optRes.Surface.VCount - 1]) < 1e-12,
                $"Opposite boundary CV {i} moved unexpectedly.");
        }

        // Row 3 interior spacing variance must decrease significantly.
        double RowJitter(BSplineSurfaceData s, int row)
        {
            double maxJump = 0.0;
            for (int i = 1; i < s.UCount - 1; i++)
            {
                Vec3 mid = (s.ControlPoints[i - 1, row] + s.ControlPoints[i + 1, row]) * 0.5;
                double d = Vec3.Distance(s.ControlPoints[i, row], mid);
                if (d > maxJump) maxJump = d;
            }
            return maxJump;
        }

        Assert.True(RowJitter(optRes.Surface!, 3) < RowJitter(baseRes.Surface!, 3),
            "OptimizeCvLayout should relax jitter on free interior Row 3.");
    }

    [Fact]
    public void ExplicitControl_OptimizeCvLayout_DisabledWhenExplicitControlOff()
    {
        var master = CreateAnalyticSurfaceInteriorMaster(0.0, 10.0, 0.0, a: 0.0, b: 0.0, c: 0.0, d: 0.0);
        var input = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 10.0, y0: 0.0, y1: 8.0);
        input.ControlPoints[1, 1] = new Vec3(input.ControlPoints[1, 1].X + 1.2, input.ControlPoints[1, 1].Y, 0.0);

        var resOff = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            OptimizeCvLayout = false,
            Continuity = ContinuityOrder.G2
        });
        var resOn = AlignSolver.Solve(input, SurfaceBoundarySide.SouthVMin, master, new AlignParameters
        {
            ExplicitControl = false,
            OptimizeCvLayout = true,
            Continuity = ContinuityOrder.G2
        });

        Assert.True(resOff.Success && resOn.Success);
        for (int i = 0; i < resOff.Surface!.UCount; i++)
            for (int j = 0; j < resOff.Surface.VCount; j++)
                Assert.True(Vec3.Distance(resOff.Surface.ControlPoints[i, j], resOn.Surface!.ControlPoints[i, j]) < 1e-12);
    }
}
