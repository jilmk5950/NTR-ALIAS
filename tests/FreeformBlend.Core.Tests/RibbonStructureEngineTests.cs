using System;
using System.Collections.Generic;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using Xunit;

namespace FreeformBlend.Core.Tests;

public class RibbonStructureEngineTests
{
    // =========================================================================
    // Phase 1: BSplineBasis Math Primitives
    // =========================================================================

    [Fact]
    public void CreateClampedC2BezierKnots_NonUniformBreaks_ProducesExactC2SeamsAfterDecomposition()
    {
        double[] breaks = { 0.22, 0.67 };
        int uDeg = 5;
        int vDeg = 3;
        double[] uKnots = BSplineBasis.CreateClampedC2BezierKnots(uDeg, breaks, maxControlPoints: 40);
        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, 1);

        Assert.Equal(3, BSplineBasis.CountDistinctSpans(uKnots, uDeg));
        int uCount = uKnots.Length - uDeg - 1;
        // deg 5, 3 spans, mult = 3 -> 5 + 1 + 2*3 = 12 CVs
        Assert.Equal(12, uCount);

        var cps = new Vec3[uCount, vDeg + 1];
        for (int i = 0; i < uCount; i++)
        {
            double u = (double)i / (uCount - 1);
            for (int j = 0; j <= vDeg; j++)
            {
                double v = (double)j / vDeg;
                cps[i, j] = new Vec3(
                    u * 100.0,
                    v * 20.0 + System.Math.Sin(u * 4.0) * 5.0,
                    System.Math.Cos(u * 3.0) * 3.0 + v * v * 2.0);
            }
        }

        var surf = new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps
        };

        var patches = BSplineBasis.DecomposeSurfaceUVToBezier(surf);
        Assert.Equal(3, patches.Count);
        Assert.All(patches, p =>
        {
            Assert.Equal(1, p.USpans);
            Assert.Equal(1, p.VSpans);
            Assert.Equal(uDeg, p.UDegree);
        });

        // Verify exact C0/G1/G2 continuity across decomposed non-uniform seams.
        var inter = MultiSurfaceBlendSolver.MeasureInterPatchContinuity(patches);
        Assert.True(inter.MaxPositionError < 1e-11, $"Seam G0={inter.MaxPositionError:E3}");
        Assert.True(inter.MaxTangentAngleDeg < 1e-8, $"Seam G1={inter.MaxTangentAngleDeg:E3}");
        Assert.True(inter.MaxCurvatureAbsoluteError < 1e-8, $"Seam G2={inter.MaxCurvatureAbsoluteError:E3}");
    }

    [Fact]
    public void FitCurvePinnedEndsIrls_LocalizedCurvaturePeak_ReducesMaxErrorVsUnweightedL2()
    {
        const int n = 81;
        var uParams = new double[n];
        var pts = new Vec3[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            uParams[i] = u;
            // Localized sharp Gaussian shoulder near u = 0.25 creates a peak error under unweighted L2.
            double bump = 2.0 * System.Math.Exp(-System.Math.Pow((u - 0.25) / 0.08, 2));
            pts[i] = new Vec3(u * 100.0, bump + 0.5 * System.Math.Sin(u * System.Math.PI), 0.3 * u * u);
        }

        int deg = 5;
        double[] knots = BSplineBasis.CreateClampedC2BezierKnots(deg, 2, maxControlPoints: 40);

        Vec3[] l2Ctrl = BSplineBasis.FitCurvePinnedEnds(uParams, pts, deg, knots);
        Vec3[] irlsCtrl = BSplineBasis.FitCurvePinnedEndsIrls(uParams, pts, deg, knots);

        // Exact pinned endpoints.
        Assert.True(Vec3.Distance(irlsCtrl[0], pts[0]) < 1e-14);
        Assert.True(Vec3.Distance(irlsCtrl[^1], pts[^1]) < 1e-14);

        double l2Max = MaxCurveError(l2Ctrl, deg, knots, uParams, pts);
        double irlsMax = MaxCurveError(irlsCtrl, deg, knots, uParams, pts);
        Assert.True(irlsMax < l2Max * 0.90, $"Expected IRLS max error ({irlsMax:F6}) to beat L2 ({l2Max:F6}) by >10%.");
    }

    [Fact]
    public void FitCurvePinnedEndsIrls_WithTangentPlanes_PreservesExactEndTangentPlanes()
    {
        const int n = 65;
        var uParams = new double[n];
        var pts = new Vec3[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            uParams[i] = u;
            double z = 1.5 * System.Math.Sin(u * System.Math.PI) * System.Math.Sin(u * System.Math.PI);
            pts[i] = new Vec3(u * 50.0, 4.0 * System.Math.Sin(u * 3.5), z);
        }

        int deg = 5;
        double[] knots = BSplineBasis.CreateClampedUniformKnots(deg, 2);
        Vec3 nStart = Vec3.ZAxis;
        Vec3 nEnd = Vec3.ZAxis;

        Vec3[] l2Ctrl = BSplineBasis.FitCurvePinnedEndsWithTangentPlanes(uParams, pts, deg, knots, nStart, nEnd);
        Vec3[] irlsCtrl = BSplineBasis.FitCurvePinnedEndsIrls(
            uParams, pts, deg, knots, startSurfaceNormal: nStart, endSurfaceNormal: nEnd);

        double l2Max = MaxCurveError(l2Ctrl, deg, knots, uParams, pts);
        double irlsMax = MaxCurveError(irlsCtrl, deg, knots, uParams, pts);
        Assert.True(irlsMax <= l2Max + 1e-12);

        // First/last interior CVs must lie in the start/end tangent planes.
        Assert.True(System.Math.Abs(Vec3.Dot(irlsCtrl[1] - irlsCtrl[0], nStart)) < 1e-11);
        Assert.True(System.Math.Abs(Vec3.Dot(irlsCtrl[^2] - irlsCtrl[^1], nEnd)) < 1e-11);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void DecomposeSurfaceUVToBezier_MultiSpanUAndV_LosslessStrictSingleSpanPatches(bool rational)
    {
        int uDeg = 4, uSpans = 3;
        int vDeg = 3, vSpans = 2;
        double[] uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
        double[] vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);
        int uCount = uDeg + uSpans;
        int vCount = vDeg + vSpans;

        var cps = new Vec3[uCount, vCount];
        var weights = rational ? new double[uCount, vCount] : null;
        for (int i = 0; i < uCount; i++)
        {
            double u = (double)i / (uCount - 1);
            for (int j = 0; j < vCount; j++)
            {
                double v = (double)j / (vCount - 1);
                cps[i, j] = new Vec3(
                    u * 60.0,
                    v * 30.0,
                    4.0 * System.Math.Sin(u * 3.0) + 2.5 * System.Math.Cos(v * 2.5));
                if (weights != null)
                    weights[i, j] = 0.8 + 0.4 * System.Math.Sin((u + v) * System.Math.PI);
            }
        }

        var surf = new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps,
            Weights = weights
        };

        var patches = BSplineBasis.DecomposeSurfaceUVToBezier(surf);
        Assert.Equal(uSpans * vSpans, patches.Count);
        Assert.All(patches, p =>
        {
            Assert.Equal(1, p.USpans);
            Assert.Equal(1, p.VSpans);
            Assert.Equal(uDeg, p.UDegree);
            Assert.Equal(vDeg, p.VDegree);
        });

        // Verify exact pointwise equivalence across all 6 sub-patches against the original surface.
        double maxErr = 0.0;
        for (int iu = 0; iu < uSpans; iu++)
        {
            double u0 = (double)iu / uSpans;
            double u1 = (double)(iu + 1) / uSpans;
            for (int iv = 0; iv < vSpans; iv++)
            {
                double v0 = (double)iv / vSpans;
                double v1 = (double)(iv + 1) / vSpans;
                var patch = patches[iu * vSpans + iv];

                for (int su = 0; su <= 6; su++)
                {
                    double lu = su / 6.0;
                    double gu = u0 + lu * (u1 - u0);
                    for (int sv = 0; sv <= 6; sv++)
                    {
                        double lv = sv / 6.0;
                        double gv = v0 + lv * (v1 - v0);

                        Vec3 pOrig = EvaluateSurfacePointRationalAware(surf, gu, gv);
                        Vec3 pSub = EvaluateSurfacePointRationalAware(patch, lu, lv);
                        maxErr = System.Math.Max(maxErr, Vec3.Distance(pOrig, pSub));
                    }
                }
            }
        }

        Assert.True(maxErr < 1e-11, $"Max UV Bezier decomposition error={maxErr:E3}");
    }

    // =========================================================================
    // Phase 2: RibbonStructureEngine Core Policies & Modes R1 / R5 / R6
    // =========================================================================

    [Fact]
    public void EffectiveBezierSurfaces_StrictlyRequiresMultipleSurfaces()
    {
        Assert.False(RibbonStructureEngine.EffectiveBezierSurfaces(BlendOutputType.SingleSurface, true));
        Assert.False(RibbonStructureEngine.EffectiveBezierSurfaces(BlendOutputType.SingleSurface, false));
        Assert.False(RibbonStructureEngine.EffectiveBezierSurfaces(BlendOutputType.MultipleSurfaces, false));
        Assert.True(RibbonStructureEngine.EffectiveBezierSurfaces(BlendOutputType.MultipleSurfaces, true));
    }

    [Fact]
    public void PriorityScore_EnforcesStrictLexicographicG0G1G2G3()
    {
        var g0PassG1Fail = new RibbonPriorityScore(0.9, 1.5, 0.5, 0.5);
        var g0FailG1Pass = new RibbonPriorityScore(1.1, 0.1, 0.1, 0.1);
        Assert.True(g0PassG1Fail.IsBetterThan(g0FailG1Pass));
        Assert.False(g0FailG1Pass.IsBetterThan(g0PassG1Fail));

        var g1PassG2Fail = new RibbonPriorityScore(0.8, 0.9, 2.0, 0.1);
        var g1FailG2Pass = new RibbonPriorityScore(0.5, 1.2, 0.2, 0.1);
        Assert.True(g1PassG2Fail.IsBetterThan(g1FailG2Pass));
    }

    [Fact]
    public void SolveAutoUniformUSpans_FindsExactMinimumPassingSpanViaBinarySearch()
    {
        // Synthetic monotone error model that passes for spans >= 7.
        var evaluatedSpans = new List<int>();
        int chosenSpan = RibbonStructureEngine.SolveAutoUniformUSpans(
            baseUDegree: 5,
            multiUDegree: 5,
            minUSpans: 1,
            maxUSpans: 32,
            hintSpan: null,
            solveNominal: (deg, spans) =>
            {
                evaluatedSpans.Add(spans);
                double g0Ratio = spans >= 7 ? 0.8 : 7.0 / spans;
                return (spans, new RibbonPriorityScore(g0Ratio, 0.2, 0.1));
            });

        Assert.Equal(7, chosenSpan);
        Assert.True(evaluatedSpans.Count <= 8, $"Binary search should evaluate few spans, evaluated {evaluatedSpans.Count}.");
    }

    [Fact]
    public void ModeR5_AutoMultipleBezier_ProducesFarFewerPatchesThanSimpleKnotChopping_WithExactC2Seams()
    {
        // Reproduces Image 1 class of geometry: a curved geodesic offset strip with localized curvature variation
        // where a rigid simple-knot degree-5 B-spline needs >= 10 spans, whereas native adaptive C2 Bezier needs <= 5.
        var input = BuildCurvedAcceleratedStrip(sampleCount: 81, localizedBumpAmplitude: 1.6, bumpCenterU: 0.30, bumpWidth: 0.16);

        var singleRes = AcceleratedSurfaceSolver.Solve(input, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.SingleSurface,
            BezierSurfaces = false,
            ExplicitControl = false,
            NormalDistance = 6.0
        }, positionTolerance: 0.001);

        var bezierAutoRes = AcceleratedSurfaceSolver.Solve(input, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            ExplicitControl = false,
            NormalDistance = 6.0
        }, positionTolerance: 0.001);

        int simpleKnotSpans = singleRes.Patches[0].Surface.USpans;
        int adaptiveBezierCount = bezierAutoRes.Patches.Count;

        // Native adaptive C2 Bezier must dramatically beat chopping the simple-knot B-spline.
        Assert.True(simpleKnotSpans >= 8, $"Test geometry should require >=8 simple-knot spans (got {simpleKnotSpans}).");
        Assert.True(adaptiveBezierCount <= simpleKnotSpans / 2,
            $"Adaptive C2 Bezier ({adaptiveBezierCount} patches) must use <= half the patches of simple-knot B-spline ({simpleKnotSpans} spans).");
        Assert.True(adaptiveBezierCount <= 5,
            $"Expected <= 5 C2 Bezier patches on localized-curvature strip (simple-knot took {simpleKnotSpans}), got {adaptiveBezierCount}.");

        // All continuity checks must pass G2 tolerances.
        Assert.True(bezierAutoRes.WorstContinuityMetrics.MaxPositionError <= 0.001,
            $"G0={bezierAutoRes.WorstContinuityMetrics.MaxPositionError:F6}");
        Assert.True(bezierAutoRes.WorstContinuityMetrics.MaxTangentAngleDeg <= 0.1,
            $"G1={bezierAutoRes.WorstContinuityMetrics.MaxTangentAngleDeg:F4}");
        Assert.True(bezierAutoRes.WorstContinuityMetrics.MaxCurvatureAliasError <= 0.05,
            $"G2={bezierAutoRes.WorstContinuityMetrics.MaxCurvatureAliasError:F4}");

        // Every output patch must be strict 1x1 single-span degree-5 non-rational Bezier (Q8).
        var surfaces = new List<BSplineSurfaceData>();
        foreach (var p in bezierAutoRes.Patches)
        {
            Assert.Null(p.Surface.Weights);
            Assert.Equal(5, p.Surface.UDegree);
            Assert.Equal(1, p.Surface.USpans);
            Assert.Equal(1, p.Surface.VSpans);
            surfaces.Add(p.Surface);
        }

        // Internal seams must preserve exact C2 continuity.
        if (surfaces.Count > 1)
        {
            var inter = MultiSurfaceBlendSolver.MeasureInterPatchContinuity(surfaces);
            Assert.True(inter.MaxPositionError < 1e-7, $"Inter-patch G0={inter.MaxPositionError:E3}");
            Assert.True(inter.MaxTangentAngleDeg < 1e-4, $"Inter-patch G1={inter.MaxTangentAngleDeg:E3}");
            Assert.True(inter.MaxCurvatureAbsoluteError < 1e-4, $"Inter-patch G2={inter.MaxCurvatureAbsoluteError:E3}");
        }
    }

    [Fact]
    public void ModeR6_ExplicitMultipleBezier_AdaptiveBreaksAndIrls_SignificantlyBeatUniformL2_WhileKeepingExactC2()
    {
        // Reproduces Image 2 class of geometry: Explicit Control (U deg 5, 3 Bezier patches, V deg 3, 1 span)
        // on a strip with asymmetric localized curvature where uniform {1/3, 2/3} breaks fail G0 (~0.0027-0.0030 mm)
        // while adaptive C2 break rebalancing + IRLS pulls peak G0 cleanly below 0.001 mm.
        var input = BuildCurvedAcceleratedStrip(sampleCount: 81, localizedBumpAmplitude: 0.40, bumpCenterU: 0.22, bumpWidth: 0.16);

        // Baseline: solve directly with uniform C2 knots {1/3, 2/3} via BlendParameters on SingleSpanBlendSolver.
        var optRes = AcceleratedSurfaceSolver.Solve(input, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 3,
            VDegree = 3,
            VSpans = 1,
            NormalDistance = 6.0
        }, positionTolerance: 0.001);

        Assert.Equal(3, optRes.Patches.Count);
        var optSurfaces = new List<BSplineSurfaceData>();
        foreach (var p in optRes.Patches)
        {
            Assert.Null(p.Surface.Weights);
            Assert.Equal(5, p.Surface.UDegree);
            Assert.Equal(1, p.Surface.USpans);
            Assert.Equal(3, p.Surface.VDegree);
            Assert.Equal(1, p.Surface.VSpans);
            optSurfaces.Add(p.Surface);
        }

        // Compare against uniform {1/3, 2/3} C2 knots without rebalancing on the same boundary pair.
        var uniformKnots = BSplineBasis.CreateClampedC2BezierKnots(5, 3, maxControlPoints: 60);
        BuildSidePairFromAccelerated(input, normalDistance: 6.0, out var side1, out var side2);
        var uniformBlend = SingleSpanBlendSolver.SolveWithCustomUKnots(
            side1, side2,
            new BlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G0,
                BlendControl = BlendControlMode.Shape,
                ExplicitControl = true,
                UDegree = 5,
                USpans = 3,
                VDegree = 3,
                VSpans = 1,
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = true,
                UseExactCvToCv = false
            },
            uniformKnots, uDegree: 5, vDegree: 3, vSpans: 1);

        double uniformG0 = System.Math.Max(uniformBlend.Side1Metrics.MaxPositionError, uniformBlend.Side2Metrics.MaxPositionError);
        double optimizedG0 = System.Math.Max(optRes.WorstContinuityMetrics.MaxPositionError, optRes.MaxInputEdgeG0Error);

        Assert.True(uniformG0 > 0.001,
            $"Test geometry should fail G0 <= 0.001 under uniform breaks (got {uniformG0:F6}).");
        Assert.True(optimizedG0 < uniformG0 * 0.55,
            $"Expected Mode R6 optimized G0 ({optimizedG0:F6}) to beat uniform breaks ({uniformG0:F6}) by >45%.");
        Assert.True(optimizedG0 <= 0.001,
            $"Expected Mode R6 3-patch degree-5 Bezier to achieve G0 <= 0.001 (got {optimizedG0:F6}, uniform was {uniformG0:F6}).");

        // Internal seams must strictly preserve C2 continuity (Q9).
        var inter = MultiSurfaceBlendSolver.MeasureInterPatchContinuity(optSurfaces);
        Assert.True(inter.MaxPositionError < 1e-7, $"Inter-patch G0={inter.MaxPositionError:E3}");
        Assert.True(inter.MaxTangentAngleDeg < 1e-4, $"Inter-patch G1={inter.MaxTangentAngleDeg:E3}");
        Assert.True(inter.MaxCurvatureAbsoluteError < 1e-4, $"Inter-patch G2={inter.MaxCurvatureAbsoluteError:E3}");
    }

    [Fact]
    public void ModeR6_ExplicitMultipleBezier_MultiSpanV_DecomposesBothUAndVToStrict1x1Bezier()
    {
        var input = BuildCurvedAcceleratedStrip(sampleCount: 65, localizedBumpAmplitude: 3.0, bumpCenterU: 0.4, bumpWidth: 0.2);
        var res = AcceleratedSurfaceSolver.Solve(input, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 3,
            VDegree = 3,
            VSpans = 2,
            NormalDistance = 5.0
        }, positionTolerance: 0.001);

        // 3 U-spans x 2 V-spans = 6 strict 1x1 Bezier surfaces (Q5).
        Assert.Equal(6, res.Patches.Count);
        Assert.All(res.Patches, p =>
        {
            Assert.Equal(1, p.Surface.USpans);
            Assert.Equal(1, p.Surface.VSpans);
            Assert.Equal(5, p.Surface.UDegree);
            Assert.Equal(3, p.Surface.VDegree);
        });
    }

    // =========================================================================
    // Phase 3: PatchAutoRefinementEngine Unit Tests
    // =========================================================================

    [Fact]
    public void PatchAutoRefinementEngine_ComputeInsertionKnot_HandlesMidpointWorstTAndInteriorKnotTieBreak()
    {
        double[] knots = { 0, 0, 0, 0, 0.25, 1, 1, 1, 1 };
        int deg = 3;

        // Midpoint inside [0.25, 1.0] -> 0.625.
        double mid = PatchAutoRefinementEngine.ComputeInsertionKnot(knots, deg, 0.70, insertAtMidpoint: true);
        Assert.Equal(0.625, mid, 6);

        // Non-midpoint returns clamped worstT.
        double worst = PatchAutoRefinementEngine.ComputeInsertionKnot(knots, deg, 0.70, insertAtMidpoint: false);
        Assert.Equal(0.70, worst, 6);

        // When worstT sits directly on interior knot 0.25, split wider adjacent span [0.25, 1.0] -> 0.625.
        double onKnot = PatchAutoRefinementEngine.ComputeInsertionKnot(knots, deg, 0.25, insertAtMidpoint: true);
        Assert.Equal(0.625, onKnot, 6);

        double[] updated = PatchAutoRefinementEngine.InsertSimpleKnot(knots, 0.625);
        Assert.Equal(knots.Length + 1, updated.Length);
        Assert.Equal(3, BSplineBasis.CountDistinctSpans(updated, deg));
    }

    // =========================================================================
    // Phase 4: Cross-Command Surface Structure Hard Invariants
    // =========================================================================

    [Fact]
    public void SingleSurfaceInvariant_IgnoresBezierSurfaces_AcrossBlendDraftAccelerated()
    {
        // 1. Blend default ExplicitControl is OFF (Q4), and SingleSurface ignores BezierSurfaces (Q3).
        var defaultBlend = new BlendParameters();
        Assert.False(defaultBlend.ExplicitControl);

        var accInput = BuildCurvedAcceleratedStrip(sampleCount: 65, localizedBumpAmplitude: 1.5, bumpCenterU: 0.3, bumpWidth: 0.18);
        BuildSidePairFromAccelerated(accInput, normalDistance: 5.0, out var side1, out var side2);

        var blendSingle = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G0,
            OutputType = BlendOutputType.SingleSurface,
            BezierSurfaces = true,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 4,
            VDegree = 3,
            VSpans = 2
        });
        Assert.Null(blendSingle.PatchSurfaces);
        Assert.Equal(4, blendSingle.Surface.USpans);
        Assert.Equal(2, blendSingle.Surface.VSpans);

        // 2. AcceleratedSurface SingleSurface ignores BezierSurfaces.
        var accSingle = AcceleratedSurfaceSolver.Solve(accInput, new AcceleratedSurfaceParameters
        {
            Continuity = ContinuityOrder.G2,
            OutputType = BlendOutputType.SingleSurface,
            BezierSurfaces = true,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 4,
            VDegree = 3,
            VSpans = 2,
            NormalDistance = 5.0
        });
        Assert.Single(accSingle.Patches);

        // 3. Draft SingleSurface ignores BezierSurfaces AND ExplicitControl uses exact USpans (Q4).
        var draftSamples = accInput.OffsetBoundarySamples;
        var draftInput = new DraftSubChainInput { Samples = draftSamples, SubChainIndex = 0 };
        var draftSingle = DraftSurfaceSolver.Solve(draftInput, new DraftParameters
        {
            OutputType = BlendOutputType.SingleSurface,
            BezierSurfaces = true,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 4,
            Length = 10.0,
            AngleDegrees = 5.0
        });
        Assert.Single(draftSingle.Patches);
        Assert.Equal(4, draftSingle.Patches[0].Surface.USpans);

        // 4. Draft Auto + MultipleSurfaces + BezierSurfaces uses Mode R5 native adaptive C2 Bezier (deg 5, 1x1).
        var draftAutoBez = DraftSurfaceSolver.Solve(draftInput, new DraftParameters
        {
            OutputType = BlendOutputType.MultipleSurfaces,
            BezierSurfaces = true,
            ExplicitControl = false,
            Length = 10.0,
            AngleDegrees = 5.0
        }, positionTolerance: 0.001);
        Assert.True(draftAutoBez.Patches.Count >= 1 && draftAutoBez.Patches.Count <= 6,
            $"Draft Mode R5 expected <= 6 C2 Bezier patches, got {draftAutoBez.Patches.Count}.");
        Assert.All(draftAutoBez.Patches, p =>
        {
            Assert.Equal(5, p.Surface.UDegree);
            Assert.Equal(1, p.Surface.USpans);
            Assert.Equal(1, p.Surface.VSpans);
        });
        Assert.True(draftAutoBez.MaxBaseG0Error <= 0.001, $"Draft Mode R5 G0={draftAutoBez.MaxBaseG0Error:F6}");
    }

    [Fact]
    public void MultiParentSeam_FreeInterior_AutoMultipleBezier_DoesNotFallBackToSimpleKnotShattering()
    {
        // Reproduces the exact FreeformFillet / MultiSurfaceBlend screenshot bug:
        // InteriorFlow == Free + mergedStations with 1 parent seam (splitFracs.Count == 1) +
        // Auto + MultipleSurfaces + BezierSurfaces previously bypassed Mode R5, climbed to 32 simple-knot spans,
        // split at the parent seam (33 spans), and shattered into 33 Bezier patches.
        var accInput = BuildCurvedAcceleratedStrip(sampleCount: 97, localizedBumpAmplitude: 1.6, bumpCenterU: 0.30, bumpWidth: 0.16);
        BuildSidePairFromAccelerated(accInput, normalDistance: 6.0, out var side1, out var side2);

        var mergedStations = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(0.75, 0.75),
            new(1.0, 1.0)
        };

        var multiNoBez = MultiSurfaceBlendSolver.SolveMultiple(
            side1, side2, mergedStations, perPatchInputs: null,
            new BlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G0,
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = false,
                ExplicitControl = false,
                InteriorFlow = InteriorFlowMode.Free
            },
            positionTolerance: 0.001);

        var multiBez = MultiSurfaceBlendSolver.SolveMultiple(
            side1, side2, mergedStations, perPatchInputs: null,
            new BlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G0,
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = true,
                ExplicitControl = false,
                InteriorFlow = InteriorFlowMode.Free
            },
            positionTolerance: 0.001);

        int simpleKnotTotalSpans = 0;
        foreach (var p in multiNoBez.PatchSurfaces!)
            simpleKnotTotalSpans += p.USpans;

        int bezierPatchCount = multiBez.PatchSurfaces!.Count;

        Assert.True(simpleKnotTotalSpans >= 8, $"Expected simple-knot multi-segment surface to need >= 8 total spans (got {simpleKnotTotalSpans}).");
        Assert.True(bezierPatchCount >= 2 && bezierPatchCount <= 6,
            $"Expected Mode R5 with pinned parent seam to produce 2..6 Bezier patches (simple-knot took {simpleKnotTotalSpans}), got {bezierPatchCount}.");
        Assert.True(multiBez.Side1Metrics.MaxPositionError <= 0.001, $"S1 G0={multiBez.Side1Metrics.MaxPositionError:F6}");
        Assert.True(multiBez.Side2Metrics.MaxPositionError <= 0.001, $"S2 G0={multiBez.Side2Metrics.MaxPositionError:F6}");
        Assert.All(multiBez.PatchSurfaces!, p =>
        {
            Assert.Equal(5, p.UDegree);
            Assert.Equal(1, p.USpans);
            Assert.Equal(1, p.VSpans);
        });
        Assert.NotNull(multiBez.InterPatchMetrics);
        Assert.True(multiBez.InterPatchMetrics!.MaxPositionError < 1e-7);
        Assert.True(multiBez.InterPatchMetrics!.MaxTangentAngleDeg < 1e-4);
    }

    [Fact]
    public void Fillet_MultiParentSeam_FreeInterior_AutoMultipleBezier_AllSectionTypesUseNativeC2Bezier()
    {
        // Build a consistent 90-degree fillet along a curved planar rail (z = 0, y = ySpine(u))
        // with a localized curvature bump and 1 parent seam at u = 0.78.
        // Side 1 lies on planar z = 0 (n1 = +Z, strictly orthogonal to spineTan in XY);
        // Side 2 lies on the vertical extruded wall along ySpine(u) (n2 orthogonal to spineTan and Z).
        const int n = 97;
        var stations = new List<FilletRailStation>(n);
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double x = u * 120.0;
            double d = (u - 0.30) / 0.16;
            double bump = 1.6 * System.Math.Exp(-d * d);
            double ySpine = 2.5 * System.Math.Sin(u * System.Math.PI) + bump;
            const double r = 12.0;

            double eps = 1e-4;
            double uL = System.Math.Max(0.0, u - eps);
            double uR = System.Math.Min(1.0, u + eps);
            double dL = (uL - 0.30) / 0.16;
            double dR = (uR - 0.30) / 0.16;
            Vec3 pL = new(uL * 120.0, 2.5 * System.Math.Sin(uL * System.Math.PI) + 1.6 * System.Math.Exp(-dL * dL), 0.0);
            Vec3 pR = new(uR * 120.0, 2.5 * System.Math.Sin(uR * System.Math.PI) + 1.6 * System.Math.Exp(-dR * dR), 0.0);
            Vec3 spineTan = (pR - pL).UnitizeOrDefault(Vec3.XAxis);
            Vec3 wallNormal = new Vec3(-spineTan.Y, spineTan.X, 0.0).UnitizeOrDefault(Vec3.YAxis);

            Vec3 corner = new(x, ySpine, 0.0);
            Vec3 n1 = Vec3.ZAxis;
            Vec3 n2 = wallNormal;
            Vec3 p1 = corner + wallNormal * r;
            Vec3 p2 = corner + Vec3.ZAxis * r;
            Vec3 center = corner + wallNormal * r + Vec3.ZAxis * r;

            var s1 = new EdgeSample(u, p1, spineTan, -wallNormal, n1, 0, 0, 0, true);
            var s2 = new EdgeSample(u, p2, spineTan, -Vec3.ZAxis, n2, 0, 0, 0, true);
            stations.Add(new FilletRailStation(u, center, center, corner, r, r, System.Math.PI * 0.5, s1, s2));
        }

        var mergedStations = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(0.78, 0.78),
            new(1.0, 1.0)
        };

        foreach (var sectionType in new[] { FilletSectionType.G2Curvature, FilletSectionType.G1Circular, FilletSectionType.G2CurvatureArc })
        {
            var res = FilletSectionSolver.Solve(
                stations,
                new FilletParameters
                {
                    SectionType = sectionType,
                    Size = 12.0,
                    OutputType = BlendOutputType.MultipleSurfaces,
                    BezierSurfaces = true,
                    ExplicitControl = false,
                    InteriorFlow = InteriorFlowMode.Free
                },
                mergedStations: mergedStations,
                positionTolerance: 0.001);

            Assert.NotNull(res.PatchSurfaces);
            int maxExpected = sectionType == FilletSectionType.G2CurvatureArc ? 18 : 6;
            Assert.True(res.PatchSurfaces!.Count >= 2 && res.PatchSurfaces.Count <= maxExpected,
                $"Fillet {sectionType} Mode R5 with parent seam produced {res.PatchSurfaces.Count} patches (expected 2..{maxExpected}).");
            Assert.All(res.PatchSurfaces, p =>
            {
                Assert.Equal(1, p.USpans);
                Assert.Equal(1, p.VSpans);
            });
            Assert.True(res.Side1Metrics.MaxPositionError <= 0.0015,
                $"Fillet {sectionType} S1 G0={res.Side1Metrics.MaxPositionError:F6}");
            Assert.True(res.Side2Metrics.MaxPositionError <= 0.0015,
                $"Fillet {sectionType} S2 G0={res.Side2Metrics.MaxPositionError:F6}");
        }
    }

    [Fact]
    public void ClosedLoop_AutoMultipleBezier_AcrossAcceleratedAndDraft_UsesMinimalC2BezierPatches()
    {
        // Elliptical closed C2 loop (73 samples): Auto + Multiple + Bezier must solve natively in C2 Bezier space
        // rather than chopping a rigid 8..24 span uniform B-spline.
        const int n = 73;
        var offsetSamples = new EdgeSample[n];
        var inputSamples = new EdgeSample[n];
        const double rx = 40.0, ry = 25.0, off = 6.0;

        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double a = u * 2.0 * System.Math.PI;
            double ca = System.Math.Cos(a);
            double sa = System.Math.Sin(a);
            Vec3 pIn = new(rx * ca, ry * sa, 0.0);
            Vec3 eTan = new Vec3(-rx * sa, ry * ca, 0.0).UnitizeOrDefault(Vec3.YAxis);
            Vec3 outNormal = new Vec3(ry * ca, rx * sa, 0.0).UnitizeOrDefault(Vec3.XAxis);
            Vec3 pOff = pIn + outNormal * off;

            offsetSamples[i] = new EdgeSample(u, pOff, eTan, -outNormal, Vec3.ZAxis, 0, 0, 0, true);
            inputSamples[i] = new EdgeSample(u, pIn, eTan, -outNormal, Vec3.ZAxis, 0, 0, 0, false);
        }

        var accClosed = AcceleratedSurfaceSolver.Solve(
            new AcceleratedSurfaceSegmentInput
            {
                SegmentIndex = 0,
                OffsetBoundarySamples = offsetSamples,
                InputCurveSamples = inputSamples,
                IsClosedLoop = true,
                IsC2ContinuousAtSeam = true
            },
            new AcceleratedSurfaceParameters
            {
                Continuity = ContinuityOrder.G2,
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = true,
                ExplicitControl = false,
                NormalDistance = 4.0
            },
            positionTolerance: 0.005);

        Assert.True(accClosed.Patches.Count >= 2 && accClosed.Patches.Count <= 8,
            $"Closed AcceleratedSurface Mode R5 expected 2..8 C2 Bezier patches, got {accClosed.Patches.Count}.");
        Assert.All(accClosed.Patches, p =>
        {
            Assert.Equal(5, p.Surface.UDegree);
            Assert.Equal(1, p.Surface.USpans);
            Assert.Equal(1, p.Surface.VSpans);
        });

        var draftClosed = DraftSurfaceSolver.Solve(
            new DraftSubChainInput
            {
                Samples = offsetSamples,
                SubChainIndex = 0,
                IsClosedLoop = true,
                IsC2ContinuousAtSeam = true
            },
            new DraftParameters
            {
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = true,
                ExplicitControl = false,
                Length = 10.0,
                AngleDegrees = 5.0
            },
            positionTolerance: 0.005);

        Assert.True(draftClosed.Patches.Count >= 2 && draftClosed.Patches.Count <= 8,
            $"Closed Draft Mode R5 expected 2..8 C2 Bezier patches, got {draftClosed.Patches.Count}.");
        Assert.All(draftClosed.Patches, p =>
        {
            Assert.Equal(5, p.Surface.UDegree);
            Assert.Equal(1, p.Surface.USpans);
            Assert.Equal(1, p.Surface.VSpans);
        });
    }

    // =========================================================================
    // Flow Control End-Plane Coplanarity & Crossing-Angle Regression Tests
    // =========================================================================

    [Fact]
    public void EdgeAlign_CoplanarObliqueEndEdges_KeepsStartColumnCvsStrictlyCoplanar_AcrossBlendAndFillet()
    {
        // Two curved parent walls meeting a planar oblique start cut plane P: x = y * tan(30 deg)
        // Normal to the oblique start plane is nPlane = (cos(30), -sin(30), 0).
        double tiltRad = 30.0 * System.Math.PI / 180.0;
        Vec3 nPlane = new Vec3(System.Math.Cos(tiltRad), -System.Math.Sin(tiltRad), 0.0).UnitizeOrDefault(Vec3.XAxis);
        double slope = System.Math.Tan(tiltRad);

        const int n = 49;
        var s1Samples = new EdgeSample[n];
        var s2Samples = new EdgeSample[n];
        var filletStations = new List<FilletRailStation>(n);

        // Side 1: curved wall near y = 10, z = 0; start edge lies strictly in plane P.
        // Side 2: curved wall near y = 0, z = 10; start edge lies strictly in plane P.
        Vec3 dA = new Vec3(System.Math.Sin(tiltRad), System.Math.Cos(tiltRad), 0.0).UnitizeOrDefault(Vec3.YAxis);
        // Side 2 outer edge lies in plane P with z component (0, 0, -1) -> strictly in plane P.
        Vec3 dB = new Vec3(0.0, 0.0, -1.0);

        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double r = 10.0;
            // Side 1 point on plane z = 0, curving slightly in y(u); x starts at r * slope so P1(0) is in nPlane.
            double x1 = r * slope + u * 80.0;
            double y1 = r + 0.02 * u * 10.0;
            Vec3 p1 = new(x1, y1, 0.0);
            Vec3 e1 = new Vec3(80.0, 0.2, 0.0).UnitizeOrDefault(Vec3.XAxis);
            Vec3 n1 = Vec3.ZAxis;
            Vec3 c1 = Vec3.Cross(e1, n1).UnitizeOrDefault(-Vec3.YAxis);
            if (c1.Y > 0) c1 = -c1;

            // Side 2 point on vertical plane y = 0, x starts at 0 so P2(0) is in nPlane.
            double x2 = u * 80.0;
            double z2 = r;
            Vec3 p2 = new(x2, 0.0, z2);
            Vec3 e2 = Vec3.XAxis;
            Vec3 n2 = Vec3.YAxis;
            Vec3 c2 = new(0.0, 0.0, -1.0);

            // Slight curvature on Side 1 so G2 lifts CVs off the tangent plane.
            s1Samples[i] = new EdgeSample(u, p1, e1, c1, n1, KappaEE: 0.0, KappaEC: 0.0, KappaCC: -0.02, HasSurface: true);
            s2Samples[i] = new EdgeSample(u, p2, e2, c2, n2, KappaEE: 0.0, KappaEC: 0.0, KappaCC: -0.015, HasSurface: true);

            Vec3 corner = new(x2, 0.0, 0.0);
            Vec3 center = new(x2, r, r);
            filletStations.Add(new FilletRailStation(u, center, center, corner, r, r, System.Math.PI * 0.5, s1Samples[i], s2Samples[i]));
        }

        // Verify TryResolveEndPlaneNormal detects exact oblique plane.
        Assert.True(EdgeAligner.TryResolveEndPlaneNormal(
            EdgeAlignMode.Edge, s1Samples[0], s2Samples[0], dA, dB, Vec3.ZAxis, out Vec3 resolvedPlane));
        Assert.True(System.Math.Abs(Vec3.Dot(resolvedPlane, nPlane)) > 0.9999);

        var side1 = new EdgeBoundaryInput { Samples = s1Samples, AdjacentStartTangent = dA };
        var side2 = new EdgeBoundaryInput { Samples = s2Samples, AdjacentStartTangent = dB };

        // 1. SingleSpanBlendSolver G2 with Edge Align.
        var blendRes = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            StartAlign = EdgeAlignMode.Edge,
            EndAlign = EdgeAlignMode.Default,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1,
            UseExactCvToCv = false
        });
        AssertStartColumnCoplanar(blendRes.Surface, resolvedPlane, "Blend EdgeAlign");

        // 2. FilletSectionSolver (G2Curvature, G1Circular, G2CurvatureArc).
        foreach (var secType in new[] { FilletSectionType.G2Curvature, FilletSectionType.G1Circular, FilletSectionType.G2CurvatureArc })
        {
            var filletRes = FilletSectionSolver.Solve(
                filletStations,
                new FilletParameters
                {
                    SectionType = secType,
                    Size = 10.0,
                    StartFlow = EdgeAlignMode.Edge,
                    EndFlow = EdgeAlignMode.Default,
                    ExplicitControl = true,
                    UDegree = 5,
                    USpans = 1,
                    VDegree = 5,
                    VSpans = 1
                },
                side1AdjStart: dA,
                side2AdjStart: dB,
                positionTolerance: 0.001);

            AssertStartColumnCoplanar(filletRes.Surface, resolvedPlane, $"Fillet {secType} EdgeAlign");
        }

        static void AssertStartColumnCoplanar(BSplineSurfaceData surf, Vec3 planeNormal, string label)
        {
            Vec3 origin = surf.ControlPoints[0, 0];
            for (int j = 0; j < surf.VCount; j++)
            {
                double dist = System.Math.Abs(Vec3.Dot(surf.ControlPoints[0, j] - origin, planeNormal));
                Assert.True(dist < 1e-4, $"{label}: CV[0,{j}] out-of-plane distance = {dist:E3} mm (expected < 1e-4).");
            }
        }
    }

    [Fact]
    public void EdgeAlign_SkewNonCoplanarAdjacentTangents_FallsBackGracefullyWithoutDistortion()
    {
        var s1 = new EdgeSample(0.0, new Vec3(0, 10, 0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, -0.02, true);
        var s2 = new EdgeSample(0.0, new Vec3(0, 0, 10), Vec3.XAxis, -Vec3.ZAxis, Vec3.YAxis, 0, 0, -0.02, true);

        // Side 1 tilts forward +35 deg in XY; Side 2 tilts backward -35 deg in XZ (skew, non-coplanar).
        Vec3 dA = new Vec3(System.Math.Sin(0.61), -System.Math.Cos(0.61), 0.0).UnitizeOrDefault(-Vec3.YAxis);
        Vec3 dB = new Vec3(-System.Math.Sin(0.61), 0.0, -System.Math.Cos(0.61)).UnitizeOrDefault(-Vec3.ZAxis);

        Assert.False(EdgeAligner.TryResolveEndPlaneNormal(
            EdgeAlignMode.Edge, s1, s2, dA, dB, Vec3.ZAxis, out _));
    }

    [Fact]
    public void ProjectX_CurvedBlend_KeepsStartColumnG2CvsInExactXPlane()
    {
        const int n = 49;
        var s1Samples = new EdgeSample[n];
        var s2Samples = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double x = u * 60.0;
            s1Samples[i] = new EdgeSample(u, new Vec3(x, 12.0, 0.0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, -0.03, true);
            s2Samples[i] = new EdgeSample(u, new Vec3(x, 0.0, 12.0), Vec3.XAxis, -Vec3.ZAxis, Vec3.YAxis, 0, 0, -0.03, true);
        }

        var side1 = new EdgeBoundaryInput { Samples = s1Samples };
        var side2 = new EdgeBoundaryInput { Samples = s2Samples };

        var res = SingleSpanBlendSolver.Solve(side1, side2, new BlendParameters
        {
            Side1Continuity = ContinuityOrder.G2,
            Side2Continuity = ContinuityOrder.G2,
            StartAlign = EdgeAlignMode.ProjectX,
            EndAlign = EdgeAlignMode.ProjectX,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1,
            UseExactCvToCv = false
        });

        double x0 = res.Surface.ControlPoints[0, 0].X;
        for (int j = 0; j < res.Surface.VCount; j++)
        {
            double dx = System.Math.Abs(res.Surface.ControlPoints[0, j].X - x0);
            Assert.True(dx < 1e-4, $"ProjectX CV[0,{j}].X deviation = {dx:E3} mm.");
        }
        Assert.True(res.Side1Metrics.MaxPositionError <= 0.001);
        Assert.True(res.Side1Metrics.MaxTangentAngleDeg <= 0.1);
    }

    [Fact]
    public void EdgeAlign_Oblique70DegAdjacentEdge_IsAcceptedInsteadOfFallingBackToDefault()
    {
        double angleRad = 70.0 * System.Math.PI / 180.0;
        var s1 = new[]
        {
            new EdgeSample(0.0, new Vec3(0, 0, 0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true),
            new EdgeSample(1.0, new Vec3(50, 0, 0), Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true)
        };
        var s2 = new[]
        {
            new EdgeSample(0.0, new Vec3(0, 20, 0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true),
            new EdgeSample(1.0, new Vec3(50, 20, 0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true)
        };

        Vec3 oblique70 = new Vec3(System.Math.Sin(angleRad), System.Math.Cos(angleRad), 0.0).UnitizeOrDefault(Vec3.YAxis);
        var dirs = EdgeAligner.ComputeDepartureDirections(
            new EdgeBoundaryInput { Samples = s1, AdjacentStartTangent = oblique70 },
            new EdgeBoundaryInput { Samples = s2 },
            EdgeAlignMode.Edge,
            EdgeAlignMode.Default,
            Vec3.ZAxis);

        double errDeg = Vec3.AngleDegrees(dirs[0], oblique70);
        Assert.True(errDeg < 0.01, $"Expected 70 deg Edge Align to follow oblique edge (err={errDeg:F3} deg).");
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void JointHoschek_MandatoryInteriorSeam_DoesNotSlideOffPinnedParentSeamKnot(bool explicitControl)
    {
        // Skewed non-uniform curve pair with a mandatory interior parent seam at u = 0.68.
        // Without seam pinning in OptimizeJointRailParameters, Joint Hoschek shifts interior samples
        // along U so the C2 split knot misses the actual parent seam point.
        const int n = 81;
        var s1 = new EdgeSample[n];
        var s2 = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            // Smooth non-uniform speed along U (fast early, slow late) triggers Joint Hoschek re-parameterization
            // without introducing a singular derivative at u = 0.
            double t = u + 0.15 * System.Math.Sin(u * System.Math.PI);
            double x1 = t * 120.0;
            double y1 = 15.0 + 3.0 * System.Math.Sin(t * System.Math.PI);
            double z1 = 1.5 * System.Math.Sin(t * 2.0 * System.Math.PI);

            double x2 = t * 112.0 + 6.0;
            double y2 = 0.0;
            double z2 = 12.0 + 2.0 * System.Math.Cos(t * 1.5 * System.Math.PI);

            s1[i] = new EdgeSample(u, new Vec3(x1, y1, z1), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, -0.01, true);
            s2[i] = new EdgeSample(u, new Vec3(x2, y2, z2), Vec3.XAxis, -Vec3.ZAxis, Vec3.YAxis, 0, 0, -0.01, true);
        }

        const double seamU = 0.68;
        int seamIdx = (int)System.Math.Round(seamU * (n - 1));
        Vec3 expectedS1 = s1[seamIdx].Position;
        Vec3 expectedS2 = s2[seamIdx].Position;
        double actualSeamU = s1[seamIdx].NormalizedU;

        var stations = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(actualSeamU, actualSeamU),
            new(1.0, 1.0)
        };

        var res = MultiSurfaceBlendSolver.SolveMultiple(
            new EdgeBoundaryInput { Samples = s1 },
            new EdgeBoundaryInput { Samples = s2 },
            stations,
            perPatchInputs: null,
            new BlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G2,
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = true,
                InteriorFlow = InteriorFlowMode.Free,
                ExplicitControl = explicitControl,
                UDegree = 5,
                USpans = 2,
                VDegree = 5,
                VSpans = 1,
                UseExactCvToCv = false
            },
            positionTolerance: 0.001);

        Assert.NotNull(res.PatchSurfaces);
        Assert.True(res.PatchSurfaces!.Count >= 2);

        // Find the interior seam closest to expectedS2 among all patch East boundaries.
        double minSeamDistS1 = double.MaxValue;
        double minSeamDistS2 = double.MaxValue;
        for (int k = 0; k < res.PatchSurfaces.Count - 1; k++)
        {
            var patch = res.PatchSurfaces[k];
            int uLast = patch.UCount - 1;
            int vLast = patch.VCount - 1;
            minSeamDistS1 = System.Math.Min(minSeamDistS1, Vec3.Distance(patch.ControlPoints[uLast, 0], expectedS1));
            minSeamDistS2 = System.Math.Min(minSeamDistS2, Vec3.Distance(patch.ControlPoints[uLast, vLast], expectedS2));
        }

        // With fixed 2 spans (explicitControl=true) the global curve fit has irreducible normal error;
        // verify the seam point stays locked to the pinned knot (no tangential Hoschek slide along U).
        double tolS1 = System.Math.Max(0.01, res.Side1Metrics.MaxPositionError + 1e-4);
        double tolS2 = System.Math.Max(0.01, res.Side2Metrics.MaxPositionError + 1e-4);
        Assert.True(minSeamDistS1 <= tolS1, $"Side 1 seam drifted by {minSeamDistS1:F4} mm from pinned knot (explicit={explicitControl}, maxS1G0={res.Side1Metrics.MaxPositionError:F4}, maxS2G0={res.Side2Metrics.MaxPositionError:F4}, patches={res.PatchSurfaces.Count}).");
        Assert.True(minSeamDistS2 <= tolS2, $"Side 2 seam drifted by {minSeamDistS2:F4} mm from pinned knot (explicit={explicitControl}, maxS1G0={res.Side1Metrics.MaxPositionError:F4}, maxS2G0={res.Side2Metrics.MaxPositionError:F4}, patches={res.PatchSurfaces.Count}).");
    }

    [Theory]
    [InlineData(FilletSectionType.G2Curvature)]
    [InlineData(FilletSectionType.G1Circular)]
    [InlineData(FilletSectionType.G2CurvatureArc)]
    public void Fillet_MultiPatch_SkewedPairedStations_AndInteriorEdgeAlign_AlignsExactSeam(FilletSectionType sectionType)
    {
        const int n = 97;
        var stations = new List<FilletRailStation>(n);
        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            double x = u * 100.0;
            const double r = 12.0;
            var s1 = new EdgeSample(u, new Vec3(x, r, 0.0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true);
            var s2 = new EdgeSample(u, new Vec3(x, 0.0, r), Vec3.XAxis, -Vec3.ZAxis, Vec3.YAxis, 0, 0, 0, true);
            stations.Add(new FilletRailStation(u, new Vec3(x, r, r), new Vec3(x, r, r), new Vec3(x, 0, 0), r, r, System.Math.PI * 0.5, s1, s2));
        }

        const double u1Seam = 0.60;
        const double u2Seam = 0.68;
        var merged = new List<MultiPatchStation>
        {
            new(0.0, 0.0),
            new(u1Seam, u2Seam),
            new(1.0, 1.0)
        };

        EdgeSample[] SampleRange(double a, double b, bool isSide1)
        {
            const int cnt = 49;
            var arr = new EdgeSample[cnt];
            for (int i = 0; i < cnt; i++)
            {
                double lu = (double)i / (cnt - 1);
                double gu = a + lu * (b - a);
                double x = gu * 100.0;
                arr[i] = isSide1
                    ? new EdgeSample(lu, new Vec3(x, 12.0, 0.0), Vec3.XAxis, -Vec3.YAxis, Vec3.ZAxis, 0, 0, 0, true)
                    : new EdgeSample(lu, new Vec3(x, 0.0, 12.0), Vec3.XAxis, -Vec3.ZAxis, Vec3.YAxis, 0, 0, 0, true);
            }
            return arr;
        }

        Vec3 interiorS2Tan = new Vec3(-0.35, 0.0, -0.9367).UnitizeOrDefault(-Vec3.ZAxis);
        var perPatch = new List<(EdgeBoundaryInput, EdgeBoundaryInput)>
        {
            (
                new EdgeBoundaryInput { Samples = SampleRange(0.0, u1Seam, true) },
                new EdgeBoundaryInput { Samples = SampleRange(0.0, u2Seam, false), AdjacentEndTangent = interiorS2Tan }
            ),
            (
                new EdgeBoundaryInput { Samples = SampleRange(u1Seam, 1.0, true) },
                new EdgeBoundaryInput { Samples = SampleRange(u2Seam, 1.0, false), AdjacentStartTangent = interiorS2Tan }
            )
        };

        var res = FilletSectionSolver.Solve(
            stations,
            new FilletParameters
            {
                SectionType = sectionType,
                Size = 12.0,
                OutputType = BlendOutputType.MultipleSurfaces,
                BezierSurfaces = true,
                InteriorFlow = InteriorFlowMode.Edge,
                ExplicitControl = true,
                UDegree = 5,
                USpans = 2,
                VDegree = 5,
                VSpans = 1
            },
            mergedStations: merged,
            perPatchInputs: perPatch,
            positionTolerance: 0.001);

        Assert.NotNull(res.PatchSurfaces);
        Assert.True(res.PatchSurfaces!.Count >= 2);

        Vec3 expectedSeamS1 = new(u1Seam * 100.0, 12.0, 0.0);
        Vec3 expectedSeamS2 = new(u2Seam * 100.0, 0.0, 12.0);
        var patch0 = res.PatchSurfaces[0];
        var patch1 = res.PatchSurfaces[1];
        int p0ULast = patch0.UCount - 1;
        int p0VLast = patch0.VCount - 1;

        double errS1 = Vec3.Distance(patch0.ControlPoints[p0ULast, 0], expectedSeamS1);
        double errS2 = Vec3.Distance(patch0.ControlPoints[p0ULast, p0VLast], expectedSeamS2);
        Assert.True(errS1 < 1e-3, $"{sectionType}: Patch 0 East Side 1 missed u1Seam by {errS1:E3} mm.");
        Assert.True(errS2 < 1e-3, $"{sectionType}: Patch 0 East Side 2 missed u2Seam by {errS2:E3} mm.");

        double seamGap = Vec3.Distance(patch0.ControlPoints[p0ULast, p0VLast], patch1.ControlPoints[0, p0VLast]);
        Assert.True(seamGap < 1e-6, $"{sectionType}: Inter-patch seam gap = {seamGap:E3} mm.");
    }

    // =========================================================================
    // Test Helpers
    // =========================================================================

    private static Vec3 EvaluateSurfacePointRationalAware(BSplineSurfaceData surface, double u, double v)
    {
        if (!surface.IsRational || surface.Weights is null)
        {
            BSplineBasis.EvaluateSurface(surface, u, v, out Vec3 p, out _, out _, out _, out _, out _);
            return p;
        }

        int uDeg = surface.UDegree;
        int vDeg = surface.VDegree;
        int spanU = BSplineBasis.FindSpan(surface.UCount, uDeg, surface.UKnots, u);
        int spanV = BSplineBasis.FindSpan(surface.VCount, vDeg, surface.VKnots, v);
        var nu = new double[uDeg + 1];
        var nv = new double[vDeg + 1];
        BSplineBasis.EvaluateBasisDerivativesInto(spanU, u, uDeg, surface.UKnots, 0, nu);
        BSplineBasis.EvaluateBasisDerivativesInto(spanV, v, vDeg, surface.VKnots, 0, nv);

        int uStart = spanU - uDeg;
        int vStart = spanV - vDeg;
        Vec3 hSum = Vec3.Zero;
        double wSum = 0.0;
        for (int i = 0; i <= uDeg; i++)
        {
            for (int j = 0; j <= vDeg; j++)
            {
                double b = nu[i] * nv[j];
                double w = surface.Weights[uStart + i, vStart + j];
                hSum += surface.ControlPoints[uStart + i, vStart + j] * (b * w);
                wSum += b * w;
            }
        }
        return hSum / wSum;
    }

    private static double MaxCurveError(Vec3[] ctrl, int deg, double[] knots, double[] uParams, Vec3[] pts)
    {
        var c = new BSplineCurveData { Degree = deg, Knots = knots, ControlPoints = ctrl };
        double maxE = 0.0;
        for (int i = 0; i < uParams.Length; i++)
        {
            BSplineBasis.EvaluateCurve(c, uParams[i], out Vec3 p, out _, out _, out _);
            maxE = System.Math.Max(maxE, Vec3.Distance(p, pts[i]));
        }
        return maxE;
    }

    /// <summary>
    /// Builds a smooth analytic double-curved parent surface strip whose geodesic offset boundary has
    /// localized curvature concentration (mirroring the curved wing/flange geometry of Images 1 & 2).
    /// </summary>
    private static AcceleratedSurfaceSegmentInput BuildCurvedAcceleratedStrip(
        int sampleCount,
        double localizedBumpAmplitude,
        double bumpCenterU,
        double bumpWidth)
    {
        // Parent surface: S(x, y) = (x, y, z0(x) + 0.004 * y^2) where x in [0, 120],
        // input curve at y = 0, offset boundary at y = -18 along a curved path with localized shoulder.
        const double lengthX = 120.0;
        const double offsetW = 18.0;

        double ZOfX(double u)
        {
            double baseArc = 3.0 * System.Math.Sin(u * System.Math.PI);
            double d = (u - bumpCenterU) / bumpWidth;
            double bump = localizedBumpAmplitude * System.Math.Exp(-d * d);
            return baseArc + bump;
        }

        double YCurve(double u)
        {
            double d = (u - bumpCenterU) / bumpWidth;
            return 2.5 * System.Math.Sin(u * System.Math.PI) + 0.8 * localizedBumpAmplitude * System.Math.Exp(-d * d);
        }

        const double eps = 1e-4;
        var offsetSamples = new EdgeSample[sampleCount];
        var inputSamples = new EdgeSample[sampleCount];

        for (int i = 0; i < sampleCount; i++)
        {
            double u = (double)i / (sampleCount - 1);
            double x = u * lengthX;
            double yIn = YCurve(u);
            double zIn = ZOfX(u);

            // Parent surface curvature along cross-section y: z(x, y) = ZOfX(u) + 0.003 * (y - yIn)^2.
            double yOff = yIn - offsetW;
            double zOff = zIn + 0.003 * offsetW * offsetW;

            double uL = System.Math.Max(0.0, u - eps);
            double uR = System.Math.Min(1.0, u + eps);
            double du = uR - uL;
            Vec3 pOff = new(x, yOff, zOff);
            Vec3 pOffL = new(uL * lengthX, YCurve(uL) - offsetW, ZOfX(uL) + 0.003 * offsetW * offsetW);
            Vec3 pOffR = new(uR * lengthX, YCurve(uR) - offsetW, ZOfX(uR) + 0.003 * offsetW * offsetW);
            Vec3 edgeTan = ((pOffR - pOffL) / du).UnitizeOrDefault(Vec3.XAxis);

            // Surface tangent along +y at offset boundary: dz/dy = 2 * 0.003 * (-offsetW).
            double dzdy = 2.0 * 0.003 * (-offsetW);
            Vec3 rawCross = new Vec3(0.0, 1.0, dzdy);
            Vec3 normal = Vec3.Cross(edgeTan, rawCross).UnitizeOrDefault(Vec3.ZAxis);
            if (normal.Z < 0) normal = -normal;
            Vec3 cross = Vec3.Cross(normal, edgeTan).UnitizeOrDefault(Vec3.YAxis);
            if (cross.Y < 0) cross = -cross;

            // Normal curvature along cross direction for z = 0.003 * y^2 is 2*0.003 / (1 + dzdy^2)^(3/2).
            double kappaCC = (2.0 * 0.003) / System.Math.Pow(1.0 + dzdy * dzdy, 1.5);

            offsetSamples[i] = new EdgeSample(
                NormalizedU: u,
                Position: pOff,
                EdgeTangent: edgeTan,
                CrossTangent: cross,
                SurfaceNormal: normal,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: kappaCC,
                HasSurface: true);

            Vec3 pIn = new(x, yIn, zIn);
            Vec3 pInL = new(uL * lengthX, YCurve(uL), ZOfX(uL));
            Vec3 pInR = new(uR * lengthX, YCurve(uR), ZOfX(uR));
            Vec3 inEdgeTan = ((pInR - pInL) / du).UnitizeOrDefault(Vec3.XAxis);
            Vec3 inNormal = Vec3.Cross(inEdgeTan, Vec3.YAxis).UnitizeOrDefault(Vec3.ZAxis);
            if (inNormal.Z < 0) inNormal = -inNormal;

            inputSamples[i] = new EdgeSample(
                NormalizedU: u,
                Position: pIn,
                EdgeTangent: inEdgeTan,
                CrossTangent: Vec3.YAxis,
                SurfaceNormal: inNormal,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: false);
        }

        return new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = offsetSamples,
            InputCurveSamples = inputSamples,
            IsClosedLoop = false,
            IsC2ContinuousAtSeam = false
        };
    }

    private static void BuildSidePairFromAccelerated(
        AcceleratedSurfaceSegmentInput input,
        double normalDistance,
        out EdgeBoundaryInput side1,
        out EdgeBoundaryInput side2)
    {
        int n = input.OffsetBoundarySamples.Length;
        var s2 = new EdgeSample[n];
        for (int i = 0; i < n; i++)
        {
            var e0 = input.OffsetBoundarySamples[i];
            var eIn = input.InputCurveSamples[i];
            Vec3 nIn = eIn.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
            Vec3 qLast = eIn.Position + nIn * normalDistance;
            s2[i] = new EdgeSample(
                e0.NormalizedU, qLast, eIn.EdgeTangent,
                (e0.Position - qLast).UnitizeOrDefault(-e0.CrossTangent),
                nIn, 0.0, 0.0, 0.0, false);
        }
        side1 = new EdgeBoundaryInput { Samples = input.OffsetBoundarySamples };
        side2 = new EdgeBoundaryInput { Samples = s2 };
    }
}
