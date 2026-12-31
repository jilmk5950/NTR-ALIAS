using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Xunit;

namespace FreeformBlend.Core.Tests;

public class DraftSolverTests
{
    private static EdgeSample[] CreateLineSamples(
        Vec3 start,
        Vec3 end,
        Vec3 surfaceNormal,
        int count = 33,
        bool hasSurface = true)
    {
        var samples = new EdgeSample[count];
        Vec3 tangent = (end - start).UnitizeOrDefault(Vec3.XAxis);
        Vec3 unitNormal = surfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 cross = Vec3.Cross(tangent, unitNormal).UnitizeOrDefault(Vec3.YAxis);

        for (int i = 0; i < count; i++)
        {
            double u = (double)i / (count - 1);
            Vec3 pos = Vec3.Lerp(start, end, u);
            samples[i] = new EdgeSample(
                NormalizedU: u,
                Position: pos,
                EdgeTangent: tangent,
                CrossTangent: cross,
                SurfaceNormal: unitNormal,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: hasSurface);
        }

        return samples;
    }

    private static EdgeSample[] CreateClosedCircleSamples(double radius = 10.0, int count = 49)
    {
        var samples = new EdgeSample[count];
        for (int i = 0; i < count; i++)
        {
            double u = (double)i / (count - 1);
            double phi = u * 2.0 * System.Math.PI;
            Vec3 pos = new(radius * System.Math.Cos(phi), radius * System.Math.Sin(phi), 0.0);
            Vec3 tangent = new(-System.Math.Sin(phi), System.Math.Cos(phi), 0.0);
            Vec3 normal = Vec3.ZAxis;
            Vec3 cross = Vec3.Cross(tangent, normal).UnitizeOrDefault(Vec3.XAxis);

            samples[i] = new EdgeSample(
                NormalizedU: u,
                Position: pos,
                EdgeTangent: tangent,
                CrossTangent: cross,
                SurfaceNormal: normal,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: true);
        }

        return samples;
    }

    private static void AssertAllNonRational(DraftSolveResult result)
    {
        Assert.NotEmpty(result.Patches);
        foreach (var patch in result.Patches)
        {
            Assert.Null(patch.Surface.Weights);
            Assert.False(patch.Surface.IsRational);
        }
    }

    [Fact]
    public void NormalMode_ZeroAndNinetyDegrees_MatchesNormalAndCrossDirections()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(20.0, 0.0, 0.0), Vec3.ZAxis);
        var input = new DraftSubChainInput
        {
            Samples = samples,
            HasSupportSurface = true,
            SubChainIndex = 0
        };

        // 0 degrees: extrudes straight along +Z (surface normal).
        var res0 = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Normal,
            Length = 5.0,
            AngleDegrees = 0.0
        });
        AssertAllNonRational(res0);
        Assert.Single(res0.Patches);

        BSplineBasis.EvaluateSurface(res0.Patches[0].Surface, 0.5, 1.0, out Vec3 p0, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(p0, new Vec3(10.0, 0.0, 5.0)), 0.0, 1e-6);

        // 90 degrees: extrudes along t x n = X x Z = -Y.
        var res90 = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Normal,
            Length = 5.0,
            AngleDegrees = 90.0
        });
        AssertAllNonRational(res90);

        BSplineBasis.EvaluateSurface(res90.Patches[0].Surface, 0.5, 1.0, out Vec3 p90, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(p90, new Vec3(10.0, -5.0, 0.0)), 0.0, 1e-6);
    }

    [Fact]
    public void DraftMode_PlanarCurve_AchievesExactDraftAngle()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(20.0, 0.0, 0.0), Vec3.ZAxis, hasSurface: false);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        double angleDeg = 12.0;
        double expectedSin = System.Math.Sin(angleDeg * System.Math.PI / 180.0);

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Draft,
            AngleMode = DraftAngleMode.TrueMoldDraft,
            PullVector = new AlignVectorSpec(AlignVectorMode.Z),
            Length = 10.0,
            AngleDegrees = angleDeg
        });

        AssertAllNonRational(res);
        Assert.False(res.HasSteepSlopeWarning);

        BSplineBasis.EvaluateSurface(res.Patches[0].Surface, 0.5, 0.5, out _, out Vec3 su, out Vec3 sv, out _, out _, out _);
        Vec3 ns = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.Zero);
        double dot = System.Math.Abs(Vec3.Dot(ns, Vec3.ZAxis));
        Assert.InRange(System.Math.Abs(dot - expectedSin), 0.0, 1e-6);
    }

    [Fact]
    public void DraftMode_3DSlopedCurve_TrueMoldDraftMatchesExactSinTheta_VectorTiltDiffers()
    {
        // 3D sloped curve: z = 0.4 * x (slope ~21.8 degrees).
        var samples = CreateLineSamples(
            new Vec3(0.0, 0.0, 0.0),
            new Vec3(20.0, 0.0, 8.0),
            Vec3.ZAxis,
            count: 33,
            hasSurface: false);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        double angleDeg = 20.0;
        double expectedSin = System.Math.Sin(angleDeg * System.Math.PI / 180.0);

        var trueRes = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Draft,
            AngleMode = DraftAngleMode.TrueMoldDraft,
            PullVector = new AlignVectorSpec(AlignVectorMode.Z),
            Length = 10.0,
            AngleDegrees = angleDeg
        });
        AssertAllNonRational(trueRes);
        Assert.False(trueRes.HasSteepSlopeWarning);

        foreach (double u in new[] { 0.1, 0.35, 0.5, 0.75, 0.9 })
        {
            BSplineBasis.EvaluateSurface(trueRes.Patches[0].Surface, u, 0.5, out _, out Vec3 su, out Vec3 sv, out _, out _, out _);
            Vec3 ns = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.Zero);
            double dot = System.Math.Abs(Vec3.Dot(ns, Vec3.ZAxis));
            Assert.InRange(System.Math.Abs(dot - expectedSin), 0.0, 1e-3);
        }

        // VectorTilt on the same 3D sloped curve produces a noticeably different |n_s . p_e|.
        var tiltRes = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Draft,
            AngleMode = DraftAngleMode.VectorTilt,
            PullVector = new AlignVectorSpec(AlignVectorMode.Z),
            Length = 10.0,
            AngleDegrees = angleDeg
        });
        AssertAllNonRational(tiltRes);

        BSplineBasis.EvaluateSurface(tiltRes.Patches[0].Surface, 0.5, 0.5, out _, out Vec3 suT, out Vec3 svT, out _, out _, out _);
        Vec3 nsT = Vec3.Cross(suT, svT).UnitizeOrDefault(Vec3.Zero);
        double dotTilt = System.Math.Abs(Vec3.Dot(nsT, Vec3.ZAxis));
        Assert.True(System.Math.Abs(dotTilt - expectedSin) > 1e-3,
            $"Expected VectorTilt |n_s . p_e| ({dotTilt:F6}) to differ from sin({angleDeg} deg) ({expectedSin:F6}) on 3D sloped curve.");
    }

    [Fact]
    public void DraftMode_SteepSlopeCurve_TriggersSteepSlopeWarning()
    {
        // Curve nearly parallel to Z pull axis: sinAlpha = sin(5 deg) ~ 0.087 < sin(15 deg) ~ 0.259.
        var samples = CreateLineSamples(
            new Vec3(0.0, 0.0, 0.0),
            new Vec3(1.0, 0.0, 12.0),
            Vec3.ZAxis,
            hasSurface: false);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Draft,
            AngleMode = DraftAngleMode.TrueMoldDraft,
            PullVector = new AlignVectorSpec(AlignVectorMode.Z),
            Length = 5.0,
            AngleDegrees = 15.0
        });

        AssertAllNonRational(res);
        Assert.True(res.HasSteepSlopeWarning);
        Assert.True(res.Patches[0].HasSteepSlopeWarning);
    }

    [Fact]
    public void ExactCurveLocking_LocksRow0ControlPointsAndAchievesSubNanometerG0()
    {
        int degree = 3;
        int spans = 2;
        double[] knots = BSplineBasis.CreateClampedUniformKnots(degree, spans);
        var exactCps = new Vec3[]
        {
            new(0.0, 0.0, 0.0),
            new(4.0, 2.5, 0.5),
            new(9.0, 4.0, 1.2),
            new(15.0, 2.0, 1.8),
            new(20.0, 0.0, 2.0)
        };
        var curveData = new BSplineCurveData
        {
            Degree = degree,
            Knots = knots,
            ControlPoints = exactCps,
            Weights = null
        };

        int nSamples = 33;
        var samples = new EdgeSample[nSamples];
        for (int i = 0; i < nSamples; i++)
        {
            double u = (double)i / (nSamples - 1);
            BSplineBasis.EvaluateCurve(curveData, u, out Vec3 p, out Vec3 d1, out _, out _);
            Vec3 t = d1.UnitizeOrDefault(Vec3.XAxis);
            samples[i] = new EdgeSample(
                NormalizedU: u,
                Position: p,
                EdgeTangent: t,
                CrossTangent: Vec3.Cross(t, Vec3.ZAxis).UnitizeOrDefault(Vec3.YAxis),
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: false);
        }

        var input = new DraftSubChainInput
        {
            Samples = samples,
            ExactCurve = new ExactBoundaryCurve
            {
                Degree = degree,
                Spans = spans,
                IsUniform = true,
                ControlPoints = exactCps
            },
            SubChainIndex = 0
        };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            ExplicitControl = false,
            Length = 8.0,
            AngleDegrees = 5.0
        });

        AssertAllNonRational(res);
        var surf = res.Patches[0].Surface;
        Assert.Equal(degree, surf.UDegree);
        Assert.Equal(exactCps.Length, surf.UCount);
        for (int i = 0; i < exactCps.Length; i++)
            Assert.Equal(exactCps[i], surf.ControlPoints[i, 0]);

        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-9);
    }

    [Fact]
    public void DoubleSided_SeparateAndSingleSurface_ZeroAndAngled()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(10.0, 0.0, 0.0), Vec3.ZAxis, hasSurface: false);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        // 1. Separate surfaces — strictly collinear opposite sides (zero V-kink across base curve)
        var sep = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            DoubleSided = true,
            DoubleSidedSingleSurface = false,
            Length = 6.0,
            AngleDegrees = 8.0
        });
        AssertAllNonRational(sep);
        Assert.Equal(2, sep.Patches.Count);
        Assert.False(sep.Patches[0].IsSecondSide);
        Assert.True(sep.Patches[1].IsSecondSide);
        BSplineBasis.EvaluateSurface(sep.Patches[0].Surface, 0.5, 0.5, out _, out _, out Vec3 svPos, out _, out _, out _);
        BSplineBasis.EvaluateSurface(sep.Patches[1].Surface, 0.5, 0.5, out _, out _, out Vec3 svNeg, out _, out _, out _);
        Assert.InRange(Vec3.Dot(svPos.UnitizeOrDefault(Vec3.ZAxis), svNeg.UnitizeOrDefault(Vec3.ZAxis)), -1.000001, -0.999999);

        // 2. Single surface at 0 degrees: VDegree=1, VSpans=1, VCount=2
        var single0 = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            DoubleSided = true,
            DoubleSidedSingleSurface = true,
            Length = 6.0,
            AngleDegrees = 0.0
        });
        AssertAllNonRational(single0);
        Assert.Single(single0.Patches);
        var s0 = single0.Patches[0].Surface;
        Assert.Equal(1, s0.VDegree);
        Assert.Equal(1, s0.VSpans);
        Assert.Equal(2, s0.VCount);
        Assert.Equal(new[] { 0.0, 0.0, 1.0, 1.0 }, s0.VKnots);
        Assert.InRange(single0.MaxBaseG0Error, 0.0, 1e-9);

        // 3. Single surface at 10 degrees: strictly collinear VDegree=1, VSpans=1, VCount=2 passing through base at v=0.5
        var singleAngled = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            DoubleSided = true,
            DoubleSidedSingleSurface = true,
            Length = 6.0,
            AngleDegrees = 10.0
        });
        AssertAllNonRational(singleAngled);
        Assert.Single(singleAngled.Patches);
        var sA = singleAngled.Patches[0].Surface;
        Assert.Equal(1, sA.VDegree);
        Assert.Equal(1, sA.VSpans);
        Assert.Equal(2, sA.VCount);
        Assert.Equal(new[] { 0.0, 0.0, 1.0, 1.0 }, sA.VKnots);
        Assert.InRange(singleAngled.MaxBaseG0Error, 0.0, 1e-9);
    }

    [Fact]
    public void TrueMoldDraft_3DCurvedSlopingWave_MaintainsConstantDraftAngleAcrossAllV()
    {
        // 3D curved wave sloping in Z and curving in XY:
        // Verify TrueMoldDraft develops zero twist / zero undercut at v = 0, 0.5, 1.0!
        int n = 49;
        var samples = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double x = 20.0 * u;
            double y = 3.0 * System.Math.Sin(System.Math.PI * u);
            double z = 4.0 * System.Math.Sin(System.Math.PI * u); // slopes up then down in Z
            double dx = 20.0;
            double dy = 3.0 * System.Math.PI * System.Math.Cos(System.Math.PI * u);
            double dz = 4.0 * System.Math.PI * System.Math.Cos(System.Math.PI * u);
            Vec3 t = new Vec3(dx, dy, dz).UnitizeOrDefault(Vec3.XAxis);
            samples[i] = new EdgeSample(
                NormalizedU: u,
                Position: new Vec3(x, y, z),
                EdgeTangent: t,
                CrossTangent: Vec3.Cross(t, Vec3.ZAxis).UnitizeOrDefault(Vec3.YAxis),
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: false);
        }

        double angleDeg = 5.0;
        double expectedSin = System.Math.Sin(angleDeg * System.Math.PI / 180.0);
        var res = DraftSurfaceSolver.Solve(
            new DraftSubChainInput { Samples = samples, SubChainIndex = 0 },
            new DraftParameters
            {
                Type = DraftType.Draft,
                AngleMode = DraftAngleMode.TrueMoldDraft,
                PullVector = new AlignVectorSpec(AlignVectorMode.Z),
                Length = 15.0,
                AngleDegrees = angleDeg
            });

        AssertAllNonRational(res);
        Assert.False(res.HasSteepSlopeWarning);
        var surf = res.Patches[0].Surface;

        foreach (double v in new[] { 0.0, 0.5, 1.0 })
        {
            for (int k = 1; k <= 7; k++)
            {
                double u = k / 8.0;
                BSplineBasis.EvaluateSurface(surf, u, v, out _, out Vec3 su, out Vec3 sv, out _, out _, out _);
                Vec3 ns = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.Zero);
                double dot = System.Math.Abs(Vec3.Dot(ns, Vec3.ZAxis));
                Assert.InRange(System.Math.Abs(dot - expectedSin), 0.0, 2e-3);
            }
        }
    }

    [Fact]
    public void AngleBounds_VectorTiltAllows90_TrueMoldDraftClamps89()
    {
        var pTrue = new DraftParameters { Type = DraftType.Draft, AngleMode = DraftAngleMode.TrueMoldDraft, AngleDegrees = 90.0 };
        var pTilt = new DraftParameters { Type = DraftType.Draft, AngleMode = DraftAngleMode.VectorTilt, AngleDegrees = 90.0 };
        var pNorm = new DraftParameters { Type = DraftType.Normal, AngleDegrees = 180.0 };

        Assert.Equal(89.0, pTrue.MaxAngleDegrees);
        Assert.Equal(89.0, pTrue.EffectiveAngleDegrees);
        Assert.Equal(90.0, pTilt.MaxAngleDegrees);
        Assert.Equal(90.0, pTilt.EffectiveAngleDegrees);
        Assert.Equal(180.0, pNorm.MaxAngleDegrees);
        Assert.Equal(180.0, pNorm.EffectiveAngleDegrees);
    }

    [Fact]
    public void MultipleSurfaces_AtomicSegments_PreserveStraightLineDegree1AndExactG0()
    {
        var lineAtom = new DraftSubChainInput
        {
            Samples = CreateLineSamples(Vec3.Zero, new Vec3(10.0, 0.0, 0.0), Vec3.ZAxis, count: 9),
            ExactDraftCurve = new DraftExactCurve
            {
                Degree = 1,
                Knots = new[] { 0.0, 0.0, 1.0, 1.0 },
                ControlPoints = new[] { Vec3.Zero, new Vec3(10.0, 0.0, 0.0) }
            },
            SubChainIndex = 0
        };

        var cubicCps = new Vec3[]
        {
            new(10.0, 0.0, 0.0),
            new(14.0, 0.0, 0.0),
            new(18.0, 4.0, 0.0),
            new(20.0, 8.0, 0.0)
        };
        double[] cubicKnots = BSplineBasis.CreateClampedUniformKnots(3, 1);
        var cubicCurve = new BSplineCurveData { Degree = 3, Knots = cubicKnots, ControlPoints = cubicCps, Weights = null };
        var cubicSamples = new EdgeSample[25];
        for (int i = 0; i < 25; i++)
        {
            double u = i / 24.0;
            BSplineBasis.EvaluateCurve(cubicCurve, u, out Vec3 p, out Vec3 d1, out _, out _);
            Vec3 t = d1.UnitizeOrDefault(Vec3.XAxis);
            cubicSamples[i] = new EdgeSample(u, p, t, Vec3.Cross(t, Vec3.ZAxis).UnitizeOrDefault(Vec3.YAxis), Vec3.ZAxis, 0, 0, 0, false);
        }
        var cubicAtom = new DraftSubChainInput
        {
            Samples = cubicSamples,
            ExactDraftCurve = new DraftExactCurve { Degree = 3, Knots = cubicKnots, ControlPoints = cubicCps },
            SubChainIndex = 0
        };

        var combined = new DraftSubChainInput
        {
            Samples = lineAtom.Samples,
            AtomicSegments = new[] { lineAtom, cubicAtom },
            SubChainIndex = 0
        };

        var res = DraftSurfaceSolver.Solve(combined, new DraftParameters
        {
            OutputType = BlendOutputType.MultipleSurfaces,
            Length = 8.0,
            AngleDegrees = 5.0
        });

        AssertAllNonRational(res);
        Assert.Equal(2, res.Patches.Count);
        Assert.Equal(1, res.Patches[0].Surface.UDegree);
        Assert.Equal(1, res.Patches[0].Surface.USpans);
        Assert.Equal(3, res.Patches[1].Surface.UDegree);
        Assert.Equal(1, res.Patches[1].Surface.USpans);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-9);
    }

    [Fact]
    public void ClosedCircle_AdaptiveNonRationalFit_AchievesTightG0()
    {
        int n = 65;
        double r = 20.0;
        var samples = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double ang = 2.0 * System.Math.PI * u;
            var pos = new Vec3(r * System.Math.Cos(ang), r * System.Math.Sin(ang), 0.0);
            var tan = new Vec3(-System.Math.Sin(ang), System.Math.Cos(ang), 0.0);
            samples[i] = new EdgeSample(u, pos, tan, Vec3.Cross(tan, Vec3.ZAxis), Vec3.ZAxis, 0, 0, 0, false);
        }

        var res = DraftSurfaceSolver.Solve(
            new DraftSubChainInput { Samples = samples, IsClosedLoop = true, SubChainIndex = 0 },
            new DraftParameters { Length = 10.0, AngleDegrees = 5.0 },
            positionTolerance: 1e-3);

        AssertAllNonRational(res);
        Assert.Single(res.Patches);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-3);
    }

    [Fact]
    public void ExplicitControl_RespectsUDegreeAndMaxSpans()
    {
        // Multi-inflection wave genuinely requiring multiple spans at UDegree=5 to meet tight tolerance.
        int count = 65;
        var samples = new EdgeSample[count];
        for (int i = 0; i < count; i++)
        {
            double u = (double)i / (count - 1);
            double x = 30.0 * u;
            double y = 4.0 * System.Math.Sin(4.0 * System.Math.PI * u);
            double dx = 30.0;
            double dy = 4.0 * 4.0 * System.Math.PI * System.Math.Cos(4.0 * System.Math.PI * u);
            var t = new Vec3(dx, dy, 0.0).UnitizeOrDefault(Vec3.XAxis);
            samples[i] = new EdgeSample(u, new Vec3(x, y, 0.0), t, Vec3.Cross(t, Vec3.ZAxis), Vec3.ZAxis, 0, 0, 0, false);
        }
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            ExplicitControl = true,
            UDegree = 5,
            MaxSpans = 3,
            Length = 10.0,
            AngleDegrees = 5.0
        });

        AssertAllNonRational(res);
        Assert.Equal(5, res.MaxUDegree);
        Assert.Equal(3, res.MaxUSpans);
        Assert.Equal(5, res.Patches[0].Surface.UDegree);
        Assert.Equal(3, res.Patches[0].Surface.USpans);
    }

    [Fact]
    public void MultipleSurfaces_WithSegmentBreaksAndBezierSplit_ProducesLosslessSingleSpanPatches()
    {
        // Multi-inflection wave genuinely requiring all 4 spans at UDegree=3.
        int count = 65;
        var samples = new EdgeSample[count];
        for (int i = 0; i < count; i++)
        {
            double u = (double)i / (count - 1);
            double x = 30.0 * u;
            double y = 5.0 * System.Math.Sin(4.0 * System.Math.PI * u);
            double dx = 30.0;
            double dy = 5.0 * 4.0 * System.Math.PI * System.Math.Cos(4.0 * System.Math.PI * u);
            var t = new Vec3(dx, dy, 0.0).UnitizeOrDefault(Vec3.XAxis);
            samples[i] = new EdgeSample(u, new Vec3(x, y, 0.0), t, Vec3.Cross(t, Vec3.ZAxis), Vec3.ZAxis, 0, 0, 0, false);
        }
        var input = new DraftSubChainInput
        {
            Samples = samples,
            SegmentBreakFractions = new[] { 0.5 },
            SubChainIndex = 0
        };

        var singleRes = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            ExplicitControl = true,
            UDegree = 3,
            MaxSpans = 4,
            OutputType = BlendOutputType.SingleSurface,
            Length = 10.0,
            AngleDegrees = 6.0
        });

        var multiBezierRes = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            ExplicitControl = true,
            UDegree = 3,
            MaxSpans = 4,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            Length = 10.0,
            AngleDegrees = 6.0
        });

        AssertAllNonRational(multiBezierRes);
        Assert.Equal(4, multiBezierRes.Patches.Count);
        foreach (var patch in multiBezierRes.Patches)
        {
            Assert.Equal(1, patch.Surface.USpans);
            Assert.True(patch.Surface.IsSingleSpan);
        }

        // Verify geometric equivalence at the exact midpoint of the first span of the original surface.
        var origSurf = singleRes.Patches[0].Surface;
        double firstSpanEnd = origSurf.UKnots[origSurf.UDegree + 1];
        double origMidU = 0.5 * firstSpanEnd;
        BSplineBasis.EvaluateSurface(origSurf, origMidU, 0.7, out Vec3 pOrig, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(multiBezierRes.Patches[0].Surface, 0.5, 0.7, out Vec3 pBez, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(pOrig, pBez), 0.0, 1e-8);
    }

    [Fact]
    public void ExplicitControl_StraightLineWithHighDegreeAndExactUSpans_NeverExplodesAndClampsSafely()
    {
        // Reproduces T16 screenshot bug: straight line with only 9 samples under Explicit UDeg=5, USpans=6, Bezier=true.
        // Under exact-target Explicit Control, USpans is safely clamped to maxSafeSpans (9 - 5 - 2 = 2) with zero CV explosion.
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(40.0, 0.0, 0.0), Vec3.ZAxis, count: 9);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            ExplicitControl = true,
            UDegree = 5,
            USpans = 6,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            Length = 10.0,
            AngleDegrees = 5.0
        });

        AssertAllNonRational(res);
        Assert.Equal(2, res.Patches.Count);
        Assert.All(res.Patches, p =>
        {
            Assert.Equal(5, p.Surface.UDegree);
            Assert.Equal(1, p.Surface.USpans);
            Assert.Equal(1, p.Surface.VSpans);
        });
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-9);
    }

    [Fact]
    public void QuarterCircleArc_AutoFit_ProducesSingleSpanDegree5WithTightG0()
    {
        int n = 49;
        double r = 15.0;
        var samples = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double ang = 0.5 * System.Math.PI * u;
            var pos = new Vec3(r * System.Math.Cos(ang), r * System.Math.Sin(ang), 0.0);
            var tan = new Vec3(-System.Math.Sin(ang), System.Math.Cos(ang), 0.0);
            samples[i] = new EdgeSample(u, pos, tan, Vec3.Cross(tan, Vec3.ZAxis), Vec3.ZAxis, 0, 0, 0, false);
        }

        var res = DraftSurfaceSolver.Solve(
            new DraftSubChainInput { Samples = samples, IsClosedLoop = false, SubChainIndex = 0 },
            new DraftParameters
            {
                ExplicitControl = false,
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = true,
                Length = 10.0,
                AngleDegrees = 5.0
            },
            positionTolerance: 1e-3);

        AssertAllNonRational(res);
        Assert.Single(res.Patches);
        Assert.Equal(1, res.Patches[0].Surface.USpans);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-3);
    }

    [Fact]
    public void ClosedLoop_G1OnlySeam_RespectsOriginalContinuityWithoutC2Distortion()
    {
        var samples = CreateClosedCircleSamples(radius: 12.0, count: 65);
        var input = new DraftSubChainInput
        {
            Samples = samples,
            IsClosedLoop = true,
            IsC2ContinuousAtSeam = false,
            SubChainIndex = 0
        };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Draft,
            PullVector = new AlignVectorSpec(AlignVectorMode.Z),
            Length = 8.0,
            AngleDegrees = 5.0,
            ExplicitControl = false
        }, positionTolerance: 1e-3);

        AssertAllNonRational(res);
        Assert.Single(res.Patches);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-3);
    }

    [Fact]
    public void ClosedLoop_MaintainsSeamlessC2ContinuityAcrossSeam()
    {
        var samples = CreateClosedCircleSamples(radius: 10.0, count: 65);
        var input = new DraftSubChainInput
        {
            Samples = samples,
            IsClosedLoop = true,
            HasSupportSurface = true,
            SubChainIndex = 0
        };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Draft,
            PullVector = new AlignVectorSpec(AlignVectorMode.Z),
            Length = 8.0,
            AngleDegrees = 7.0,
            ExplicitControl = true,
            UDegree = 3,
            MaxSpans = 8
        });

        AssertAllNonRational(res);
        var surf = res.Patches[0].Surface;

        foreach (double v in new[] { 0.0, 0.5, 1.0 })
        {
            BSplineBasis.EvaluateSurface(surf, 0.0, v, out Vec3 p0, out Vec3 su0, out _, out Vec3 suu0, out _, out _);
            BSplineBasis.EvaluateSurface(surf, 1.0, v, out Vec3 p1, out Vec3 su1, out _, out Vec3 suu1, out _, out _);

            Assert.InRange(Vec3.Distance(p0, p1), 0.0, 1e-9);
            Assert.InRange(Vec3.Distance(su0, su1), 0.0, 1e-8);
            Assert.InRange(Vec3.Distance(suu0, suu1), 0.0, 1e-7);
        }
    }

    [Fact]
    public void Crown_Proportional_ExactApexHeightAndQuadraticVDegree()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(20.0, 0.0, 0.0), Vec3.ZAxis, count: 17);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        double len = 10.0;
        double crownRatio = 0.2;
        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Type = DraftType.Draft,
            PullVector = new AlignVectorSpec(AlignVectorMode.Z),
            Length = len,
            AngleDegrees = 0.0,
            CrownMode = CrownMode.Proportional,
            Crown = crownRatio,
            CrownShape = 1.0,
            CrownPosition = 0.0
        });

        AssertAllNonRational(res);
        var surf = res.Patches[0].Surface;
        Assert.Equal(2, surf.VDegree);
        Assert.Equal(1, surf.VSpans);
        Assert.Equal(3, surf.VCount);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-9);

        BSplineBasis.EvaluateSurface(surf, 0.5, 0.0, out Vec3 p0, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(surf, 0.5, 0.5, out Vec3 pMid, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(surf, 0.5, 1.0, out Vec3 p1, out _, out _, out _, out _, out _);
        double archHeight = Vec3.Distance(pMid, (p0 + p1) * 0.5);
        Assert.InRange(System.Math.Abs(archHeight - len * crownRatio), 0.0, 1e-9);
    }

    [Fact]
    public void Crown_Absolute_WithFlipCrown_InvertsDirectionAndMatchesExactHeight()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(20.0, 0.0, 0.0), Vec3.ZAxis, count: 17);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var resPos = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Length = 10.0,
            CrownMode = CrownMode.Absolute,
            Crown = 2.5,
            FlipCrown = false
        });
        var resFlip = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Length = 10.0,
            CrownMode = CrownMode.Absolute,
            Crown = 2.5,
            FlipCrown = true
        });

        AssertAllNonRational(resPos);
        AssertAllNonRational(resFlip);

        BSplineBasis.EvaluateSurface(resPos.Patches[0].Surface, 0.5, 0.5, out Vec3 pmPos, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(resFlip.Patches[0].Surface, 0.5, 0.5, out Vec3 pmFlip, out _, out _, out _, out _, out _);
        Vec3 chordMid = new Vec3(10.0, 0.0, 5.0);
        Vec3 dPos = pmPos - chordMid;
        Vec3 dFlip = pmFlip - chordMid;

        Assert.InRange(System.Math.Abs(dPos.Length - 2.5), 0.0, 1e-9);
        Assert.InRange(System.Math.Abs(dFlip.Length - 2.5), 0.0, 1e-9);
        Assert.InRange(Vec3.Dot(dPos.UnitizeOrDefault(Vec3.Zero), dFlip.UnitizeOrDefault(Vec3.Zero)), -1.000001, -0.999999);
    }

    [Fact]
    public void Crown_ShapeAndPosition_ElevatesToCubicAndPreservesExactPeakHeight()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(20.0, 0.0, 0.0), Vec3.ZAxis, count: 17);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        double targetHeight = 3.0;
        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Length = 12.0,
            CrownMode = CrownMode.Absolute,
            Crown = targetHeight,
            CrownShape = 1.4,
            CrownPosition = 0.5
        });

        AssertAllNonRational(res);
        var surf = res.Patches[0].Surface;
        Assert.Equal(3, surf.VDegree);
        Assert.Equal(1, surf.VSpans);
        Assert.Equal(4, surf.VCount);

        double maxArch = 0.0;
        for (int i = 0; i <= 200; i++)
        {
            double v = i / 200.0;
            BSplineBasis.EvaluateSurface(surf, 0.5, v, out Vec3 pv, out _, out _, out _, out _, out _);
            double arch = System.Math.Abs(pv.Y);
            if (arch > maxArch)
                maxArch = arch;
        }
        Assert.InRange(System.Math.Abs(maxArch - targetHeight), 0.0, 1e-3);
    }

    [Fact]
    public void Crown_DoubleSidedSingleSurface_PassesThroughBaseCurveAtMidV()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(20.0, 0.0, 0.0), Vec3.ZAxis, count: 17);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Length = 10.0,
            AngleDegrees = 8.0,
            DoubleSided = true,
            DoubleSidedSingleSurface = true,
            CrownMode = CrownMode.Absolute,
            Crown = 2.0,
            CrownShape = 1.3,
            CrownPosition = -0.3
        });

        AssertAllNonRational(res);
        Assert.Single(res.Patches);
        Assert.Equal(3, res.Patches[0].Surface.VDegree);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-9);
    }

    [Fact]
    public void Crown_Off_MatchesPhase1RuledStructure()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(20.0, 0.0, 0.0), Vec3.ZAxis, count: 17);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Length = 10.0,
            CrownMode = CrownMode.Off,
            Crown = 5.0
        });

        AssertAllNonRational(res);
        Assert.Equal(1, res.Patches[0].Surface.VDegree);
        Assert.Equal(1, res.Patches[0].Surface.VSpans);
        Assert.Equal(2, res.Patches[0].Surface.VCount);
    }

    [Fact]
    public void TrimConvert_FlatMiteredFlange_ProducesExactBilinearUntrimmedSurface()
    {
        // Flat angled trapezoidal miter patch (e.g. straight drafted flange trimmed at 45° corners on both ends).
        int nu = 25, nv = 25;
        var grid = new Vec3[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            double s = (double)i / (nu - 1);
            for (int j = 0; j < nv; j++)
            {
                double w = (double)j / (nv - 1);
                double z = 10.0 * w;
                double y = 1.5 * w;
                double xLeft = -w * 1.5;
                double xRight = 20.0 + w * 1.5;
                grid[i, j] = new Vec3((1.0 - s) * xLeft + s * xRight, y, z);
            }
        }

        TrimConvertResult res = DraftTrimConvertSolver.FitUntrimmedPatch(grid, preferredUDegree: 1, preferredUSpans: 1, preferredVDegree: 1, positionTolerance: 1e-3);
        Assert.False(res.Surface.IsRational);
        Assert.Null(res.Surface.Weights);
        Assert.Equal(1, res.Surface.UDegree);
        Assert.Equal(1, res.Surface.VDegree);
        Assert.Equal(1, res.Surface.USpans);
        Assert.Equal(1, res.Surface.VSpans);
        Assert.InRange(res.MaxDeviation, 0.0, 1e-9);
    }

    [Fact]
    public void TrimConvert_CrownedMiteredFlanges_PreserveCrownAndWatertightCornerSeam()
    {
        // Simulate two adjacent crowned straight flanges sharing a 45° miter corner curve (exact curved West/East boundaries).
        int nu = 25, nv = 25;
        var gridA = new Vec3[nu, nv];
        var gridB = new Vec3[nu, nv];

        for (int i = 0; i < nu; i++)
        {
            double s = (double)i / (nu - 1);
            for (int j = 0; j < nv; j++)
            {
                double w = (double)j / (nv - 1);
                double arch = 4.0 * w * (1.0 - w) * 2.0; // Quadratic crown peak = 2.0
                double z = 10.0 * w;
                // Shared corner curve: (x, y) = (arch, arch)
                double xA = (1.0 - s) * (-15.0) + s * arch;
                double yA = arch;
                gridA[i, j] = new Vec3(xA, yA, z);

                double xB = arch;
                double yB = (1.0 - s) * arch + s * (-15.0);
                gridB[i, j] = new Vec3(xB, yB, z);
            }
        }

        TrimConvertResult resA = DraftTrimConvertSolver.FitUntrimmedPatch(gridA, 1, 1, 2, 1e-3);
        TrimConvertResult resB = DraftTrimConvertSolver.FitUntrimmedPatch(gridB, 1, 1, 2, 1e-3);

        Assert.False(resA.Surface.IsRational);
        Assert.False(resB.Surface.IsRational);
        Assert.InRange(resA.MaxDeviation, 0.0, 1e-3);
        Assert.InRange(resB.MaxDeviation, 0.0, 1e-3);

        // Verify watertight corner seam between East boundary of A (u=1) and West boundary of B (u=0).
        for (int k = 0; k <= 10; k++)
        {
            double v = k / 10.0;
            BSplineBasis.EvaluateSurface(resA.Surface, 1.0, v, out Vec3 pA, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(resB.Surface, 0.0, v, out Vec3 pB, out _, out _, out _, out _, out _);
            Assert.InRange(Vec3.Distance(pA, pB), 0.0, 1e-9);
        }
    }

    [Fact]
    public void TrimConvert_CurvedUFlangeWithMiter_MeetsToleranceAndStaysNonRational()
    {
        int nu = 29, nv = 25;
        var grid = new Vec3[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            double s = (double)i / (nu - 1);
            for (int j = 0; j < nv; j++)
            {
                double w = (double)j / (nv - 1);
                double u = s * (0.95 - 0.1 * w);
                double x = 20.0 * u;
                double y = 3.0 * System.Math.Sin(System.Math.PI * u) + 1.5 * 4.0 * w * (1.0 - w);
                double z = 10.0 * w;
                grid[i, j] = new Vec3(x, y, z);
            }
        }

        TrimConvertResult res = DraftTrimConvertSolver.FitUntrimmedPatch(grid, preferredUDegree: 3, preferredUSpans: 2, preferredVDegree: 2, positionTolerance: 1e-3);
        Assert.False(res.Surface.IsRational);
        Assert.Null(res.Surface.Weights);
        Assert.InRange(res.MaxDeviation, 0.0, 1e-3);
    }

    [Fact]
    public void TrimConvert_WithBezierAndExplicitMaxSpans1_ProducesSingleSpanBezier()
    {
        int nu = 25, nv = 25;
        var grid = new Vec3[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            double s = (double)i / (nu - 1);
            for (int j = 0; j < nv; j++)
            {
                double w = (double)j / (nv - 1);
                double ang = (0.5 * System.Math.PI) * s * (0.96 - 0.08 * w);
                double r = 20.0 + 4.0 * w;
                grid[i, j] = new Vec3(r * System.Math.Cos(ang), r * System.Math.Sin(ang), 10.0 * w);
            }
        }

        TrimConvertResult res = DraftTrimConvertSolver.FitUntrimmedPatch(
            grid,
            preferredUDegree: 4,
            preferredUSpans: 1,
            preferredVDegree: 1,
            positionTolerance: 1e-3,
            maxUSpansLimit: 1,
            lockUDegree: true,
            singleSpanVOnly: true);

        Assert.False(res.Surface.IsRational);
        Assert.Equal(4, res.Surface.UDegree);
        Assert.Equal(1, res.Surface.USpans);
        Assert.Equal(1, res.Surface.VSpans);
        Assert.True(res.Surface.IsSingleSpan);
        Assert.InRange(res.MaxDeviation, 0.0, 1e-2);
    }

    [Fact]
    public void VariableDraft_PchipMonotone_NoOvershootAndExactStationInterpolation()
    {
        var pts = new (double U, double Value)[]
        {
            (0.0, 5.0),
            (0.35, 10.0),
            (0.7, 20.0),
            (1.0, 20.0)
        };

        // Exact interpolation at every station knot
        foreach (var (u, val) in pts)
            Assert.InRange(System.Math.Abs(DraftVariableEvaluator.EvaluateScalarPchip(pts, 0.0, u) - val), 0.0, 1e-12);

        // Strictly non-decreasing and zero overshoot beyond [5.0, 20.0]
        double prev = 5.0;
        for (int i = 0; i <= 100; i++)
        {
            double val = DraftVariableEvaluator.EvaluateScalarPchip(pts, 0.0, i * 0.01);
            Assert.InRange(val, 5.0 - 1e-9, 20.0 + 1e-9);
            Assert.True(val >= prev - 1e-9);
            prev = val;
        }
    }

    [Fact]
    public void VariableDraft_StraightLineBase_ElevatesUAndCapturesCurvedVariableTopEdge()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(30.0, 0.0, 0.0), Vec3.ZAxis, count: 65);
        var input = new DraftSubChainInput
        {
            Samples = samples,
            ExactDraftCurve = new DraftExactCurve
            {
                Degree = 1,
                Knots = new[] { 0.0, 0.0, 1.0, 1.0 },
                ControlPoints = new[] { Vec3.Zero, new Vec3(30.0, 0.0, 0.0) }
            },
            SubChainIndex = 0
        };

        var stations = new[]
        {
            new VariableDraftStation(0.0, 6.0, 0.0),
            new VariableDraftStation(0.5, 18.0, 15.0),
            new VariableDraftStation(1.0, 8.0, 5.0)
        };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            VariableDraft = true,
            VariableStations = stations,
            ExplicitControl = false
        }, positionTolerance: 1e-3);

        AssertAllNonRational(res);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-3);
        var surf = res.Patches[0].Surface;
        Assert.True(surf.UDegree >= 3);

        // Verify mid-station height matches Length=18.0 within tolerance
        BSplineBasis.EvaluateSurface(surf, 0.5, 0.0, out Vec3 pBase, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(surf, 0.5, 1.0, out Vec3 pTop, out _, out _, out _, out _, out _);
        Assert.InRange(System.Math.Abs(Vec3.Distance(pBase, pTop) - 18.0), 0.0, 0.05);
    }

    [Fact]
    public void VariableDraft_WithDoubleSidedSingleSurfaceAndCrown_RemainsNonRationalAndAccurate()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(24.0, 0.0, 0.0), Vec3.ZAxis, count: 65);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            VariableDraft = true,
            VariableStations = new[]
            {
                new VariableDraftStation(0.0, 8.0, 4.0),
                new VariableDraftStation(1.0, 16.0, 12.0)
            },
            DoubleSided = true,
            DoubleSidedSingleSurface = true,
            CrownMode = CrownMode.Proportional,
            Crown = 0.15
        });

        AssertAllNonRational(res);
        Assert.Single(res.Patches);
        Assert.Equal(2, res.Patches[0].Surface.VDegree);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-3);
    }

    [Fact]
    public void VariableDraft_MultiSubChainGlobalUMapping_InterpolatesContinuouslyAcrossCorner()
    {
        var sc0 = new DraftSubChainInput
        {
            Samples = CreateLineSamples(Vec3.Zero, new Vec3(10.0, 0.0, 0.0), Vec3.ZAxis, count: 33),
            SubChainIndex = 0,
            GlobalUStart = 0.0,
            GlobalUEnd = 0.5
        };
        var sc1 = new DraftSubChainInput
        {
            Samples = CreateLineSamples(new Vec3(10.0, 0.0, 0.0), new Vec3(10.0, 10.0, 0.0), Vec3.ZAxis, count: 33),
            SubChainIndex = 1,
            GlobalUStart = 0.5,
            GlobalUEnd = 1.0
        };

        var res = DraftSurfaceSolver.Solve(new[] { sc0, sc1 }, new DraftParameters
        {
            VariableDraft = true,
            VariableStations = new[]
            {
                new VariableDraftStation(0.0, 5.0, 0.0),
                new VariableDraftStation(1.0, 15.0, 0.0)
            }
        });

        AssertAllNonRational(res);
        Assert.Equal(2, res.Patches.Count);

        BSplineBasis.EvaluateSurface(res.Patches[0].Surface, 1.0, 1.0, out Vec3 topA, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Patches[1].Surface, 0.0, 1.0, out Vec3 topB, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(topA, topB), 0.0, 1e-3);
        Assert.InRange(System.Math.Abs(topA.Z - 10.0), 0.0, 0.05);
    }

    [Fact]
    public void VariableDraft_Disabled_MatchesConstantPhase1Output()
    {
        var samples = CreateLineSamples(Vec3.Zero, new Vec3(20.0, 0.0, 0.0), Vec3.ZAxis, count: 17);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var resOff = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            Length = 10.0,
            AngleDegrees = 6.0,
            VariableDraft = false,
            VariableStations = new[]
            {
                new VariableDraftStation(0.0, 2.0, 20.0),
                new VariableDraftStation(1.0, 30.0, 45.0)
            }
        });

        AssertAllNonRational(resOff);
        BSplineBasis.EvaluateSurface(resOff.Patches[0].Surface, 0.0, 0.0, out Vec3 b0, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(resOff.Patches[0].Surface, 0.0, 1.0, out Vec3 t0, out _, out _, out _, out _, out _);
        Assert.InRange(System.Math.Abs(Vec3.Distance(b0, t0) - 10.0), 0.0, 1e-9);
    }

    [Fact]
    public void BatchDisjointChains_PerChainFlipAngle_DraftMode_TiltsOnlyFlippedChain()
    {
        var sc0 = new DraftSubChainInput
        {
            Samples = CreateLineSamples(new Vec3(0.0, 0.0, 0.0), new Vec3(10.0, 0.0, 0.0), Vec3.ZAxis, count: 17, hasSurface: false),
            ChainIndex = 0,
            SubChainIndex = 0
        };
        var sc1 = new DraftSubChainInput
        {
            Samples = CreateLineSamples(new Vec3(0.0, 30.0, 0.0), new Vec3(10.0, 30.0, 0.0), Vec3.ZAxis, count: 17, hasSurface: false),
            ChainIndex = 1,
            SubChainIndex = 1
        };

        var res = DraftSurfaceSolver.Solve(new[] { sc0, sc1 }, new DraftParameters
        {
            Type = DraftType.Draft,
            AngleMode = DraftAngleMode.TrueMoldDraft,
            PullVector = new AlignVectorSpec(AlignVectorMode.Z),
            Length = 10.0,
            AngleDegrees = 15.0,
            FlippedChainIndices = new[] { 1 }
        });

        AssertAllNonRational(res);
        Assert.Equal(2, res.Patches.Count);
        Assert.Equal(0, res.Patches[0].ChainIndex);
        Assert.Equal(1, res.Patches[1].ChainIndex);

        BSplineBasis.EvaluateSurface(res.Patches[0].Surface, 0.5, 1.0, out Vec3 top0, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Patches[1].Surface, 0.5, 1.0, out Vec3 top1, out _, out _, out _, out _, out _);

        double dy0 = top0.Y - 0.0;
        double dy1 = top1.Y - 30.0;
        Assert.True(System.Math.Abs(dy0) > 1.0, $"Expected chain 0 lateral tilt > 1.0, got {dy0}");
        Assert.InRange(System.Math.Abs(dy0 + dy1), 0.0, 1e-6);
        Assert.InRange(System.Math.Abs(top0.Z - top1.Z), 0.0, 1e-6);
    }

    [Fact]
    public void BatchDisjointChains_PerChainFlipDirection_NormalMode_ReversesOnlyFlippedChain()
    {
        var sc0 = new DraftSubChainInput
        {
            Samples = CreateLineSamples(new Vec3(0.0, 0.0, 0.0), new Vec3(10.0, 0.0, 0.0), Vec3.ZAxis, count: 17, hasSurface: true),
            ChainIndex = 0,
            SubChainIndex = 0
        };
        var sc1 = new DraftSubChainInput
        {
            Samples = CreateLineSamples(new Vec3(0.0, 30.0, 0.0), new Vec3(10.0, 30.0, 0.0), Vec3.ZAxis, count: 17, hasSurface: true),
            ChainIndex = 1,
            SubChainIndex = 1
        };

        var res = DraftSurfaceSolver.Solve(new[] { sc0, sc1 }, new DraftParameters
        {
            Type = DraftType.Normal,
            Length = 8.0,
            AngleDegrees = 0.0,
            FlippedChainIndices = new[] { 1 }
        });

        AssertAllNonRational(res);
        Assert.Equal(2, res.Patches.Count);

        BSplineBasis.EvaluateSurface(res.Patches[0].Surface, 0.5, 1.0, out Vec3 top0, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Patches[1].Surface, 0.5, 1.0, out Vec3 top1, out _, out _, out _, out _, out _);
        Assert.InRange(System.Math.Abs(top0.Z - 8.0), 0.0, 1e-6);
        Assert.InRange(System.Math.Abs(top1.Z + 8.0), 0.0, 1e-6);
    }

    [Fact]
    public void BatchDisjointChains_AutoDisablesVariableDraft_UsesConstantLengthAndAngle()
    {
        var sc0 = new DraftSubChainInput
        {
            Samples = CreateLineSamples(new Vec3(0.0, 0.0, 0.0), new Vec3(10.0, 0.0, 0.0), Vec3.ZAxis, count: 17),
            ChainIndex = 0,
            SubChainIndex = 0
        };
        var sc1 = new DraftSubChainInput
        {
            Samples = CreateLineSamples(new Vec3(0.0, 30.0, 0.0), new Vec3(10.0, 30.0, 0.0), Vec3.ZAxis, count: 17),
            ChainIndex = 1,
            SubChainIndex = 1
        };

        var res = DraftSurfaceSolver.Solve(new[] { sc0, sc1 }, new DraftParameters
        {
            Length = 10.0,
            AngleDegrees = 0.0,
            VariableDraft = true,
            VariableStations = new[]
            {
                new VariableDraftStation(0.0, 2.0, 20.0),
                new VariableDraftStation(1.0, 30.0, 40.0)
            }
        });

        AssertAllNonRational(res);
        Assert.Equal(2, res.Patches.Count);
        foreach (var patch in res.Patches)
        {
            BSplineBasis.EvaluateSurface(patch.Surface, 0.0, 0.0, out Vec3 b0, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(patch.Surface, 0.0, 1.0, out Vec3 t0, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(patch.Surface, 1.0, 0.0, out Vec3 b1, out _, out _, out _, out _, out _);
            BSplineBasis.EvaluateSurface(patch.Surface, 1.0, 1.0, out Vec3 t1, out _, out _, out _, out _, out _);
            Assert.InRange(System.Math.Abs(Vec3.Distance(b0, t0) - 10.0), 0.0, 1e-6);
            Assert.InRange(System.Math.Abs(Vec3.Distance(b1, t1) - 10.0), 0.0, 1e-6);
        }
    }

    [Fact]
    public void ModifyRange_Parameters_ClampAndEnforceMinimumGap()
    {
        var pOff = new DraftParameters { ModifyRange = false, RangeStart = 0.25, RangeEnd = 0.75 };
        Assert.Equal(0.0, pOff.EffectiveRangeStart);
        Assert.Equal(1.0, pOff.EffectiveRangeEnd);

        var pValid = new DraftParameters { ModifyRange = true, RangeStart = 0.20, RangeEnd = 0.80 };
        Assert.InRange(System.Math.Abs(pValid.EffectiveRangeStart - 0.20), 0.0, 1e-9);
        Assert.InRange(System.Math.Abs(pValid.EffectiveRangeEnd - 0.80), 0.0, 1e-9);

        var pInverted = new DraftParameters { ModifyRange = true, RangeStart = 0.70, RangeEnd = 0.50 };
        Assert.InRange(System.Math.Abs(pInverted.EffectiveRangeStart - 0.70), 0.0, 1e-9);
        Assert.InRange(System.Math.Abs(pInverted.EffectiveRangeEnd - 0.72), 0.0, 1e-9);

        var pNan = new DraftParameters { ModifyRange = true, RangeStart = double.NaN, RangeEnd = double.PositiveInfinity };
        Assert.Equal(0.0, pNan.EffectiveRangeStart);
        Assert.Equal(1.0, pNan.EffectiveRangeEnd);
    }

    [Fact]
    public void ModifyRange_WithVariableDraft_RemappedActiveRangeRemainsNonRationalAndContinuous()
    {
        var samples = CreateLineSamples(new Vec3(4.0, 0.0, 0.0), new Vec3(16.0, 0.0, 0.0), Vec3.ZAxis, count: 33);
        var input = new DraftSubChainInput { Samples = samples, SubChainIndex = 0 };

        var res = DraftSurfaceSolver.Solve(input, new DraftParameters
        {
            ModifyRange = true,
            RangeStart = 0.20,
            RangeEnd = 0.80,
            VariableDraft = true,
            VariableStations = new[]
            {
                new VariableDraftStation(0.0, 4.0, 0.0),
                new VariableDraftStation(1.0, 12.0, 10.0)
            }
        });

        AssertAllNonRational(res);
        Assert.Single(res.Patches);
        Assert.InRange(res.MaxBaseG0Error, 0.0, 1e-4);

        BSplineBasis.EvaluateSurface(res.Patches[0].Surface, 0.0, 0.0, out Vec3 b0, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Patches[0].Surface, 0.0, 1.0, out Vec3 t0, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Patches[0].Surface, 1.0, 0.0, out Vec3 b1, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Patches[0].Surface, 1.0, 1.0, out Vec3 t1, out _, out _, out _, out _, out _);
        Assert.InRange(System.Math.Abs(Vec3.Distance(b0, t0) - 4.0), 0.0, 1e-3);
        Assert.InRange(System.Math.Abs(Vec3.Distance(b1, t1) - 12.0), 0.0, 1e-3);
    }
}
