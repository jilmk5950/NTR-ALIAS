using System;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Rail;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class RailSolverTests
{
    private static EdgeBoundaryInput MakeFreeCurve(Func<double, Vec3> eval, int count = 33)
    {
        var samples = new EdgeSample[count];
        for (int i = 0; i < count; i++)
        {
            double t = (double)i / (count - 1);
            Vec3 p = eval(t);
            double dt = 1e-4;
            Vec3 p0 = eval(System.Math.Max(0.0, t - dt));
            Vec3 p1 = eval(System.Math.Min(1.0, t + dt));
            Vec3 tan = (p1 - p0).UnitizeOrDefault(Vec3.XAxis);

            samples[i] = new EdgeSample(
                NormalizedU: t,
                Position: p,
                EdgeTangent: tan,
                CrossTangent: Vec3.Zero,
                SurfaceNormal: Vec3.ZAxis,
                KappaEE: 0.0,
                KappaEC: 0.0,
                KappaCC: 0.0,
                HasSurface: false);
        }

        return new EdgeBoundaryInput { Samples = samples };
    }

    /// <summary>
    /// Samples a boundary of an analytical smooth heightfield z = f(x, y) with exact first and second
    /// fundamental forms (tangent plane, normal, and directional normal curvature).
    /// </summary>
    private static EdgeBoundaryInput MakeHeightfieldBoundary(
        Func<double, (double X, double Y)> xyOfT,
        Func<double, double, (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy)> field,
        Func<double, Vec3> inwardHintXy,
        int count = 33,
        Vec3? isoCrossHint = null)
    {
        var samples = new EdgeSample[count];
        for (int i = 0; i < count; i++)
        {
            double t = (double)i / (count - 1);
            var (x, y) = xyOfT(t);
            var (z, zx, zy, zxx, zxy, zyy) = field(x, y);
            Vec3 pos = new(x, y, z);

            double dt = 1e-4;
            var (x0, y0) = xyOfT(System.Math.Max(0.0, t - dt));
            var (x1, y1) = xyOfT(System.Math.Min(1.0, t + dt));
            double z0 = field(x0, y0).Z;
            double z1 = field(x1, y1).Z;
            Vec3 edgeTan = (new Vec3(x1 - x0, y1 - y0, z1 - z0)).UnitizeOrDefault(Vec3.XAxis);

            Vec3 normal = new Vec3(-zx, -zy, 1.0).UnitizeOrDefault(Vec3.ZAxis);

            // Inward cross tangent perpendicular to edgeTan and normal.
            Vec3 hint3d = inwardHintXy(t);
            Vec3 crossCand = Vec3.Cross(normal, edgeTan).UnitizeOrDefault(Vec3.YAxis);
            if (Vec3.Dot(crossCand, hint3d) < 0.0)
                crossCand = -crossCand;

            // Evaluate normal curvature along any unit tangent vector v = (vx, vy, vz):
            // kappa_n(v) = (zxx*vx^2 + 2*zxy*vx*vy + zyy*vy^2) / sqrt(1 + zx^2 + zy^2)
            double invDenom = 1.0 / System.Math.Sqrt(1.0 + zx * zx + zy * zy);
            double EvalKappa(Vec3 uDir) =>
                (zxx * uDir.X * uDir.X + 2.0 * zxy * uDir.X * uDir.Y + zyy * uDir.Y * uDir.Y) * invDenom;

            double kEE = EvalKappa(edgeTan);
            double kCC = EvalKappa(crossCand);
            Vec3 diag = (edgeTan + crossCand).UnitizeOrDefault(edgeTan);
            double kDiag = EvalKappa(diag);
            double kEC = kDiag - 0.5 * (kEE + kCC);

            Vec3? isoDir = null;
            if (isoCrossHint.HasValue)
            {
                Vec3 h = isoCrossHint.Value;
                Vec3 projected = new Vec3(h.X, h.Y, zx * h.X + zy * h.Y).UnitizeOrDefault(crossCand);
                isoDir = projected;
            }

            samples[i] = new EdgeSample(
                NormalizedU: t,
                Position: pos,
                EdgeTangent: edgeTan,
                CrossTangent: crossCand,
                SurfaceNormal: normal,
                KappaEE: kEE,
                KappaEC: kEC,
                KappaCC: kCC,
                HasSurface: true,
                IsoCrossDirection: isoDir);
        }

        return new EdgeBoundaryInput { Samples = samples };
    }

    [Fact]
    public void MonoRail_1G1R_NaturalVsParallel_OnQuarterCircleArc()
    {
        // Rail 1: quarter-circle arc in XY plane of radius 10 from (10,0,0) to (0,10,0).
        var rail1 = MakeFreeCurve(u =>
        {
            double ang = u * (System.Math.PI * 0.5);
            return new Vec3(10.0 * System.Math.Cos(ang), 10.0 * System.Math.Sin(ang), 0.0);
        });

        // Gen 1: radial segment pointing outward along +X from (10,0,0) to (14,0,0).
        var gen1 = MakeFreeCurve(v => new Vec3(10.0 + 4.0 * v, 0.0, 0.0));

        var input = new RailBoundaryInput { Gen1 = gen1, Rail1 = rail1 };

        // Natural: profile rotates 90 deg with the arc, ending along +Y at (0, 14, 0).
        var resNat = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            MonoSweepMode = MonoRailSweepMode.Natural,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 2,
            VDegree = 1,
            VSpans = 1
        });
        Assert.True(resNat.Success, resNat.ErrorMessage);
        BSplineBasis.EvaluateSurface(resNat.Surface!, 1.0, 1.0, out Vec3 natEnd, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(natEnd, new Vec3(0.0, 14.0, 0.0)), 0.0, 0.05);

        // Parallel: profile translates without rotation, ending at (4, 10, 0).
        var resPar = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            MonoSweepMode = MonoRailSweepMode.Parallel,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 2,
            VDegree = 1,
            VSpans = 1
        });
        Assert.True(resPar.Success, resPar.ErrorMessage);
        BSplineBasis.EvaluateSurface(resPar.Surface!, 1.0, 1.0, out Vec3 parEnd, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(parEnd, new Vec3(4.0, 10.0, 0.0)), 0.0, 0.05);
    }

    [Fact]
    public void MonoRail_1G1R_RotateAndScaleXform_TransformEndProfileAccurately()
    {
        var rail1 = MakeFreeCurve(u => new Vec3(10.0 * u, 0.0, 0.0));
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, 4.0 * v, 0.0));
        var input = new RailBoundaryInput { Gen1 = gen1, Rail1 = rail1 };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            MonoSweepMode = MonoRailSweepMode.Natural,
            RotateXformDeg = 90.0,
            ScaleXform = 2.0,
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        });

        Assert.True(res.Success, res.ErrorMessage);

        // At u = 0, profile stays along +Y with length 4.
        BSplineBasis.EvaluateSurface(res.Surface!, 0.0, 1.0, out Vec3 pStart, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(pStart, new Vec3(0.0, 4.0, 0.0)), 0.0, 1e-4);

        // At u = 1, profile rotated +90 deg around +X (so +Y -> +Z) and scaled 2x (length 8).
        BSplineBasis.EvaluateSurface(res.Surface!, 1.0, 1.0, out Vec3 pEnd, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(pEnd, new Vec3(10.0, 0.0, 8.0)), 0.0, 0.05);
    }

    [Fact]
    public void MonoRail_1G1R_FixedCurve_MovesFreeCurveOntoFixedCurve()
    {
        // Separated by Z = +5: Rail at Z=0, Gen at Z=5.
        var rail1 = MakeFreeCurve(u => new Vec3(10.0 * u, 0.0, 0.0));
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, 4.0 * v, 5.0));
        var input = new RailBoundaryInput { Gen1 = gen1, Rail1 = rail1 };

        var resFixedRail = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            FixedCurve = RailFixedCurve.Rail,
            ExplicitControl = true,
            UDegree = 2,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        });
        Assert.True(resFixedRail.Success, resFixedRail.ErrorMessage);
        BSplineBasis.EvaluateSurface(resFixedRail.Surface!, 0.5, 0.0, out Vec3 midFixedRail, out _, out _, out _, out _, out _);
        Assert.InRange(System.Math.Abs(midFixedRail.Z - 0.0), 0.0, 1e-4);

        var resFixedGen = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            FixedCurve = RailFixedCurve.Gen,
            ExplicitControl = true,
            UDegree = 2,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        });
        Assert.True(resFixedGen.Success, resFixedGen.ErrorMessage);
        BSplineBasis.EvaluateSurface(resFixedGen.Surface!, 0.5, 0.0, out Vec3 midFixedGen, out _, out _, out _, out _, out _);
        Assert.InRange(System.Math.Abs(midFixedGen.Z - 5.0), 0.0, 1e-4);
    }

    [Fact]
    public void MonoRail_1G1R_InteriorMidpointAttachment_TracksCenterRail()
    {
        // T-profile Gen1 from y = -3..+3 attached at midpoint v = 0.5 onto Rail 1 along X with gentle Z rise.
        var rail1 = MakeFreeCurve(u => new Vec3(10.0 * u, 0.0, 2.0 * u * u));
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, -3.0 + 6.0 * v, 0.0));
        var input = new RailBoundaryInput
        {
            Gen1 = gen1,
            Rail1 = rail1,
            MonoGen1AttachV = 0.5,
            MonoRail1AttachU = 0.0
        };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            MonoSweepMode = MonoRailSweepMode.Parallel,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        });

        Assert.True(res.Success, res.ErrorMessage);
        BSplineBasis.EvaluateSurface(res.Surface!, 0.5, 0.5, out Vec3 midOnRail, out _, out _, out _, out _, out _);
        Assert.InRange(Vec3.Distance(midOnRail, new Vec3(5.0, 0.0, 0.5)), 0.0, 1e-3);
    }

    [Fact]
    public void MonoRail_2G1R_GenBlendValue_ShiftsInfluenceBetweenGen1AndGen2()
    {
        var rail1 = MakeFreeCurve(u => new Vec3(10.0 * u, 0.0, 0.0));
        // Gen 1 has length 2 along +Y; Gen 2 has length 10 along +Y.
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, 2.0 * v, 0.0));
        var gen2 = MakeFreeCurve(v => new Vec3(10.0, 10.0 * v, 0.0));
        var input = new RailBoundaryInput { Gen1 = gen1, Gen2 = gen2, Rail1 = rail1 };

        var resEqual = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 2,
            RailCount = 1,
            GenBlendValue = 0.5,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        });
        var resBiasGen1 = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 2,
            RailCount = 1,
            GenBlendValue = 0.9,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        });
        var resBiasGen2 = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 2,
            RailCount = 1,
            GenBlendValue = 0.1,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        });

        Assert.True(resEqual.Success && resBiasGen1.Success && resBiasGen2.Success);

        BSplineBasis.EvaluateSurface(resEqual.Surface!, 0.5, 1.0, out Vec3 midEq, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(resBiasGen1.Surface!, 0.5, 1.0, out Vec3 midG1, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(resBiasGen2.Surface!, 0.5, 1.0, out Vec3 midG2, out _, out _, out _, out _, out _);

        // Equal midpoint should be ~6.0; stronger Gen 1 pulls closer to 2.0; stronger Gen 2 pulls closer to 10.0.
        Assert.InRange(midEq.Y, 5.8, 6.2);
        Assert.True(midG1.Y < midEq.Y - 1.5, $"Expected Gen1 bias ({midG1.Y}) < Equal ({midEq.Y}).");
        Assert.True(midG2.Y > midEq.Y + 1.5, $"Expected Gen2 bias ({midG2.Y}) > Equal ({midEq.Y}).");
    }

    [Fact]
    public void BiRail_1G2R_ScaleVsNonPropScale_DifferentiatesCrownHeight()
    {
        // Diverging rails: width grows from 10 at u=0 to 20 at u=1.
        var rail1 = MakeFreeCurve(u => new Vec3(10.0 * u, 0.0, 0.0));
        var rail2 = MakeFreeCurve(u => new Vec3(10.0 * u, 10.0 + 10.0 * u, 0.0));
        // Gen 1: parabolic arch of width 10 and crown height 4 at v=0.5.
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, 10.0 * v, 4.0 * 4.0 * v * (1.0 - v)));

        var input = new RailBoundaryInput { Gen1 = gen1, Rail1 = rail1, Rail2 = rail2 };

        var resProp = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 2,
            TransformControl = BiRailTransformControl.Scale,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 2,
            VSpans = 1
        });

        var resNonProp = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 2,
            TransformControl = BiRailTransformControl.NonPropScale,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 2,
            VSpans = 1
        });

        Assert.True(resProp.Success && resNonProp.Success);

        BSplineBasis.EvaluateSurface(resProp.Surface!, 1.0, 0.5, out Vec3 propEndMid, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(resNonProp.Surface!, 1.0, 0.5, out Vec3 nonPropEndMid, out _, out _, out _, out _, out _);

        // Proportional Scale doubles crown height from 4 -> 8 when rail width doubles from 10 -> 20.
        Assert.InRange(propEndMid.Z, 7.8, 8.2);
        // Non-Prop Scale keeps crown height at 4 while width expands to 20.
        Assert.InRange(nonPropEndMid.Z, 3.8, 4.2);
        Assert.InRange(nonPropEndMid.Y, 9.8, 10.2);
    }

    [Fact]
    public void BiRail_2G2R_AllFourBoundariesG2_AchievesClassAContinuity()
    {
        // Smooth analytic dome heightfield: z(x, y) = 0.02*(x^2 + y^2) - 0.0005*x*y over [0,10] x [0,10].
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Field(double x, double y)
        {
            double z = 0.02 * (x * x + y * y) - 0.0005 * x * y;
            double zx = 0.04 * x - 0.0005 * y;
            double zy = 0.04 * y - 0.0005 * x;
            return (z, zx, zy, 0.04, -0.0005, 0.04);
        }

        var gen1 = MakeHeightfieldBoundary(v => (0.0, 10.0 * v), Field, _ => Vec3.XAxis);
        var gen2 = MakeHeightfieldBoundary(v => (10.0, 10.0 * v), Field, _ => -Vec3.XAxis);
        var rail1 = MakeHeightfieldBoundary(u => (10.0 * u, 0.0), Field, _ => Vec3.YAxis);
        var rail2 = MakeHeightfieldBoundary(u => (10.0 * u, 10.0), Field, _ => -Vec3.YAxis);

        var input = new RailBoundaryInput { Gen1 = gen1, Gen2 = gen2, Rail1 = rail1, Rail2 = rail2 };
        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 2,
            RailCount = 2,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            ExplicitControl = true,
            UDegree = 5,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        });

        Assert.True(res.Success, res.ErrorMessage);
        for (int s = 0; s < 4; s++)
        {
            var m = res.GetBoundaryMetrics(s);
            Assert.True(m.MaxPositionError <= 1e-3, $"Slot {s} G0={m.MaxPositionError}");
            Assert.True(m.MaxTangentAngleDeg <= 0.1, $"Slot {s} G1={m.MaxTangentAngleDeg} deg");
            Assert.True(m.MaxCurvatureAliasError <= 0.05 || m.MaxCurvatureAbsoluteError <= 1e-5,
                $"Slot {s} G2 alias={m.MaxCurvatureAliasError}, abs={m.MaxCurvatureAbsoluteError}");
        }
    }

    [Fact]
    public void BiRail_1G2R_ThreeBoundaryG2G1_WithFreeEnd_AchievesContinuity()
    {
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Field(double x, double y)
        {
            double z = 0.015 * x * x + 0.025 * y * y;
            return (z, 0.03 * x, 0.05 * y, 0.03, 0.0, 0.05);
        }

        var gen1 = MakeHeightfieldBoundary(v => (0.0, 8.0 * v), Field, _ => Vec3.XAxis);
        var rail1 = MakeHeightfieldBoundary(u => (10.0 * u, 0.0), Field, _ => Vec3.YAxis);
        var rail2 = MakeHeightfieldBoundary(u => (10.0 * u, 8.0), Field, _ => -Vec3.YAxis);

        var input = new RailBoundaryInput { Gen1 = gen1, Rail1 = rail1, Rail2 = rail2 };
        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 2,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G1 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G1 },
            ExplicitControl = false
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.Gen1Metrics.MaxPositionError <= 1e-3);
        Assert.True(res.Gen1Metrics.MaxTangentAngleDeg <= 0.1);
        Assert.True(res.Gen1Metrics.MaxCurvatureAliasError <= 0.05);
        Assert.True(res.Rail1Metrics.MaxTangentAngleDeg <= 0.1);
        Assert.True(res.Rail2Metrics.MaxTangentAngleDeg <= 0.1);
    }

    [Fact]
    public void BiRail_2G2R_CollinearOption_AlignsInteriorHullWithSkewedIsoDirection()
    {
        // Flat plane with skewed parent isoparm direction along (1, 0.4, 0) on Gen 1.
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Flat(double x, double y) =>
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        Vec3 skewedIso = new Vec3(1.0, 0.4, 0.0).UnitizeOrDefault(Vec3.XAxis);
        var gen1 = MakeHeightfieldBoundary(v => (0.0, 10.0 * v), Flat, _ => Vec3.XAxis, isoCrossHint: skewedIso);
        var gen2 = MakeHeightfieldBoundary(v => (10.0, 10.0 * v), Flat, _ => -Vec3.XAxis);
        var rail1 = MakeFreeCurve(u => new Vec3(10.0 * u, 0.0, 0.0));
        var rail2 = MakeFreeCurve(u => new Vec3(10.0 * u, 10.0, 0.0));

        var input = new RailBoundaryInput { Gen1 = gen1, Gen2 = gen2, Rail1 = rail1, Rail2 = rail2 };
        var resOff = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 2,
            RailCount = 2,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G1, Collinear = false },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        });
        var resOn = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 2,
            RailCount = 2,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G1, Collinear = true },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        });

        Assert.True(resOff.Success && resOn.Success);

        // Interior CV arm (P[1,1] - P[0,1]) with Collinear=true should align significantly closer to skewedIso than Collinear=false.
        Vec3 armOff = (resOff.Surface!.ControlPoints[1, 1] - resOff.Surface.ControlPoints[0, 1]).UnitizeOrDefault(Vec3.XAxis);
        Vec3 armOn = (resOn.Surface!.ControlPoints[1, 1] - resOn.Surface.ControlPoints[0, 1]).UnitizeOrDefault(Vec3.XAxis);
        Assert.True(Vec3.Dot(armOn, skewedIso) > Vec3.Dot(armOff, skewedIso) + 0.02);
    }

    [Fact]
    public void AutoRefinement_InsertsSpansWithinLimit_ForWavyRailCurve()
    {
        // Wavy S-curve rail requiring more than 1 cubic span to meet tight 0.001 G0 tolerance.
        var rail1 = MakeFreeCurve(u => new Vec3(20.0 * u, 0.0, 2.0 * System.Math.Sin(2.5 * System.Math.PI * u)), count: 65);
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, 5.0 * v, 0.0));
        var input = new RailBoundaryInput { Gen1 = gen1, Rail1 = rail1 };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            ExplicitControl = false,
            MaxNewSpans = 12,
            InsertAtMidpoint = true
        }, positionTolerance: 0.005);

        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.EffectiveUSpans > 1, "Auto refinement should insert U spans to capture wavy rail.");
        Assert.True(res.Rail1Metrics.MaxPositionError <= 0.005, $"Expected Rail1 G0 <= 0.005, got {res.Rail1Metrics.MaxPositionError}");
    }

    [Fact]
    public void ExplicitControl_RaisesDegreeWithWarning_WhenBelowContinuityRequirement()
    {
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Flat(double x, double y) =>
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        var gen1 = MakeHeightfieldBoundary(v => (0.0, 6.0 * v), Flat, _ => Vec3.XAxis);
        var gen2 = MakeHeightfieldBoundary(v => (8.0, 6.0 * v), Flat, _ => -Vec3.XAxis);
        var rail1 = MakeFreeCurve(u => new Vec3(8.0 * u, 0.0, 0.0));

        var res = RailSolver.Solve(
            new RailBoundaryInput { Gen1 = gen1, Gen2 = gen2, Rail1 = rail1 },
            new RailParameters
            {
                GenerationCount = 2,
                RailCount = 1,
                Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
                Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
                ExplicitControl = true,
                UDegree = 2,
                USpans = 1,
                VDegree = 1,
                VSpans = 1
            });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.Equal(5, res.EffectiveUDegree);
        Assert.NotEmpty(res.Warnings);
    }

    [Fact]
    public void InvalidInputs_ReturnFailureCleanly()
    {
        var validCurve = MakeFreeCurve(t => new Vec3(t, 0.0, 0.0));

        var rMissingGen2 = RailSolver.Solve(
            new RailBoundaryInput { Gen1 = validCurve, Rail1 = validCurve },
            new RailParameters { GenerationCount = 2, RailCount = 1 });
        Assert.False(rMissingGen2.Success);

        var rMissingRail2 = RailSolver.Solve(
            new RailBoundaryInput { Gen1 = validCurve, Rail1 = validCurve },
            new RailParameters { GenerationCount = 1, RailCount = 2 });
        Assert.False(rMissingRail2.Success);
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(1.0)]
    public void MonoRail_2G1R_GenBlendExtremes_AreMonotoneWithZeroOvershoot(double genBlendValue)
    {
        var rail1 = MakeFreeCurve(u => new Vec3(10.0 * u, 0.0, 0.0));
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, 2.0 * v, 0.0));
        var gen2 = MakeFreeCurve(v => new Vec3(10.0, 10.0 * v, 0.0));
        var input = new RailBoundaryInput { Gen1 = gen1, Gen2 = gen2, Rail1 = rail1 };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 2,
            RailCount = 1,
            GenBlendValue = genBlendValue,
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 1,
            VSpans = 1
        });

        Assert.True(res.Success, res.ErrorMessage);
        var srf = res.Surface!;
        Assert.True(srf.UDegree >= 3);

        // Control points along v=1 edge must be strictly monotone in Y within [2.0, 10.0] (zero Runge overshoot).
        int nU = srf.UCount;
        int nV = srf.VCount;
        for (int i = 0; i < nU; i++)
        {
            double y = srf.ControlPoints[i, nV - 1].Y;
            Assert.InRange(y, 2.0 - 1e-6, 10.0 + 1e-6);
            if (i > 0)
                Assert.True(y >= srf.ControlPoints[i - 1, nV - 1].Y - 1e-6,
                    $"CV Y overshoot/reversal at i={i}: prev={srf.ControlPoints[i - 1, nV - 1].Y}, cur={y}");
        }

        // Dense surface samples along v=1 edge must be strictly monotone in Y within [2.0, 10.0].
        double prevY = double.NegativeInfinity;
        for (int k = 0; k <= 40; k++)
        {
            double u = k / 40.0;
            BSplineBasis.EvaluateSurface(srf, u, 1.0, out Vec3 p, out _, out _, out _, out _, out _);
            Assert.InRange(p.Y, 2.0 - 1e-6, 10.0 + 1e-6);
            Assert.True(p.Y >= prevY - 1e-6, $"Sample Y reversal at u={u}: prev={prevY}, cur={p.Y}");
            prevY = p.Y;
        }
    }

    [Fact]
    public void MonoRail_1G1R_LongRibbonG2_HasUniformAliasStyleCvSpacing()
    {
        // 10:1 slender curved ribbon (length 50 along X, width 5 along Y) on a gently curved cylindrical surface.
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Field(double x, double y)
        {
            double z = 0.01 * y * y;
            return (z, 0.0, 0.02 * y, 0.0, 0.0, 0.02);
        }

        var rail1 = MakeHeightfieldBoundary(u => (50.0 * u, 0.0), Field, _ => Vec3.YAxis, count: 49);
        var gen1 = MakeHeightfieldBoundary(v => (0.0, 5.0 * v), Field, _ => Vec3.XAxis, count: 33);
        var input = new RailBoundaryInput { Gen1 = gen1, Rail1 = rail1 };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            MonoSweepMode = MonoRailSweepMode.Natural,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.Equal(RailEdgeContinuity.G2, res.EffectiveContinuities[2]);
        Assert.True(res.Rail1Metrics.MaxPositionError <= 1e-3, $"Rail1 G0={res.Rail1Metrics.MaxPositionError}");
        Assert.True(res.Rail1Metrics.MaxTangentAngleDeg <= 0.1, $"Rail1 G1={res.Rail1Metrics.MaxTangentAngleDeg}");
        Assert.True(res.Rail1Metrics.MaxCurvatureAliasError <= 0.05 || res.Rail1Metrics.MaxCurvatureAbsoluteError <= 1e-5,
            $"Rail1 G2 alias={res.Rail1Metrics.MaxCurvatureAliasError}");

        // Verify V-direction CV step lengths are uniform (no Row-1 blowup from 50mm diagonal patchScale).
        var srf = res.Surface!;
        for (int i = 0; i < srf.UCount; i++)
        {
            double minSeg = double.MaxValue;
            double maxSeg = 0.0;
            for (int j = 0; j < srf.VCount - 1; j++)
            {
                double d = Vec3.Distance(srf.ControlPoints[i, j], srf.ControlPoints[i, j + 1]);
                minSeg = System.Math.Min(minSeg, d);
                maxSeg = System.Math.Max(maxSeg, d);
            }

            Assert.True(maxSeg <= minSeg * 2.0,
                $"Column {i} CV spacing non-uniform: min={minSeg:F4}, max={maxSeg:F4}");
        }
    }

    [Fact]
    public void ContinuityAnalyzer_ComputeCurvatureErrors_ConsistentNearFlatSuppression()
    {
        // Near-flat curvature noise below 1e-5 must suppress both aliasErr and relErr to exact 0.0.
        ContinuityAnalyzer.ComputeCurvatureErrors(1e-6, -2e-6, out double absFlat, out double aliasFlat, out double relFlat);
        Assert.Equal(3e-6, absFlat, precision: 12);
        Assert.Equal(0.0, aliasFlat);
        Assert.Equal(0.0, relFlat);

        // Above threshold, alias and relErr must match AnalyzeSingleBoundary exactly.
        ContinuityAnalyzer.ComputeCurvatureErrors(0.025, 0.020, out double absCurved, out double aliasCurved, out double relCurved);
        Assert.Equal(0.005, absCurved, precision: 12);
        Assert.Equal(0.005 / 0.045, aliasCurved, precision: 12);
        Assert.Equal(0.25, relCurved, precision: 12);

        // Cross-check against AnalyzeSingleBoundary on a flat boundary.
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Flat(double x, double y) =>
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        var rail1 = MakeHeightfieldBoundary(u => (10.0 * u, 0.0), Flat, _ => Vec3.YAxis);
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, 5.0 * v, 0.0));
        var res = RailSolver.Solve(
            new RailBoundaryInput { Gen1 = gen1, Rail1 = rail1 },
            new RailParameters
            {
                GenerationCount = 1,
                RailCount = 1,
                Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
                Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
                ExplicitControl = true,
                UDegree = 3,
                USpans = 1,
                VDegree = 3,
                VSpans = 1
            });
        Assert.True(res.Success, res.ErrorMessage);
        Assert.Equal(0.0, res.Rail1Metrics.MaxCurvatureAliasError);
        Assert.Equal(0.0, res.Rail1Metrics.MaxCurvatureRelativeError);
    }

    [Fact]
    public void MonoRail_MultiGen3_Natural_InterpolatesAllSectionsExactly()
    {
        var rail1 = MakeFreeCurve(u => new Vec3(20.0 * u, 0.0, 0.0), count: 33);
        var gen1 = MakeFreeCurve(v => new Vec3(0.0, 8.0 * v, 1.0 * System.Math.Sin(System.Math.PI * v)), count: 33);
        var genMid = MakeFreeCurve(v => new Vec3(10.0, 8.0 * v, 3.0 * System.Math.Sin(System.Math.PI * v)), count: 33);
        var gen2 = MakeFreeCurve(v => new Vec3(20.0, 8.0 * v, 0.5 * System.Math.Sin(System.Math.PI * v)), count: 33);

        var input = new RailBoundaryInput
        {
            Gen1 = gen1,
            Gen2 = gen2,
            Rail1 = rail1,
            InteriorGens = [genMid],
            InteriorGenU = [0.5]
        };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 3,
            RailCount = 1,
            MonoSweepMode = MonoRailSweepMode.Natural,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = false
        }, positionTolerance: 0.001);

        Assert.True(res.Success, res.ErrorMessage);
        Assert.False(res.Surface!.IsRational);
        Assert.Single(res.InteriorGenErrors);
        Assert.True(res.MaxInteriorGenError <= 1e-2, $"MaxInteriorGenError={res.MaxInteriorGenError}");
        Assert.True(res.Gen1Metrics.MaxPositionError <= 1e-3);
        Assert.True(res.Gen2Metrics.MaxPositionError <= 1e-3);
        Assert.True(res.Rail1Metrics.MaxPositionError <= 1e-3);
    }

    [Fact]
    public void MonoRail_MultiGen4_Parallel_And_RebuildInteriorGens_Succeeds()
    {
        var rail1 = MakeFreeCurve(u => new Vec3(30.0 * u, 2.0 * System.Math.Sin(System.Math.PI * u), 0.0), count: 41);
        var g1 = MakeFreeCurve(v => new Vec3(0.0, 6.0 * v, 0.5 * System.Math.Sin(System.Math.PI * v)), count: 33);
        var gMid1 = MakeFreeCurve(v => new Vec3(10.0, rail1.Samples[13].Position.Y + 6.0 * v * v, 2.5 * System.Math.Sin(System.Math.PI * v)), count: 33);
        var gMid2 = MakeFreeCurve(v => new Vec3(20.0, rail1.Samples[27].Position.Y + 6.0 * System.Math.Sqrt(v), 1.5 * System.Math.Sin(System.Math.PI * v)), count: 33);
        var g4 = MakeFreeCurve(v => new Vec3(30.0, 6.0 * v, 0.2 * System.Math.Sin(System.Math.PI * v)), count: 33);

        double u1 = 1.0 / 3.0;
        double u2 = 2.0 / 3.0;
        var input = new RailBoundaryInput
        {
            Gen1 = g1,
            Gen2 = g4,
            Rail1 = rail1,
            InteriorGens = [gMid1, gMid2],
            InteriorGenU = [u1, u2]
        };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 4,
            RailCount = 1,
            MonoSweepMode = MonoRailSweepMode.Parallel,
            RebuildInteriorGens = true,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = false
        }, positionTolerance: 0.005);

        Assert.True(res.Success, res.ErrorMessage);
        Assert.False(res.Surface!.IsRational);
        Assert.Equal(2, res.InteriorGenErrors.Count);
        Assert.True(res.MaxInteriorGenError <= 0.05, $"MaxInteriorGenError={res.MaxInteriorGenError}");
    }

    [Fact]
    public void BiRail_MultiGen4_ScaleAndNonPropScale_WithBoundaryG2_InterpolatesAllSections()
    {
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Flat(double x, double y) =>
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        var rail1 = MakeHeightfieldBoundary(u => (30.0 * u, 0.0), Flat, _ => Vec3.YAxis, count: 49);
        var rail2 = MakeHeightfieldBoundary(u => (30.0 * u, 10.0 + 4.0 * u), Flat, _ => -Vec3.YAxis, count: 49);
        var g1 = MakeHeightfieldBoundary(v => (0.0, 10.0 * v), Flat, _ => Vec3.XAxis, count: 33);
        var gMid1 = MakeFreeCurve(v => new Vec3(10.0, (10.0 + 4.0 / 3.0) * v, 2.0 * System.Math.Sin(System.Math.PI * v)), count: 33);
        var gMid2 = MakeFreeCurve(v => new Vec3(20.0, (10.0 + 8.0 / 3.0) * v, 1.0 * System.Math.Sin(System.Math.PI * v)), count: 33);
        var g4 = MakeHeightfieldBoundary(v => (30.0, 14.0 * v), Flat, _ => -Vec3.XAxis, count: 33);

        var input = new RailBoundaryInput
        {
            Gen1 = g1,
            Gen2 = g4,
            Rail1 = rail1,
            Rail2 = rail2,
            InteriorGens = [gMid1, gMid2],
            InteriorGenU = [1.0 / 3.0, 2.0 / 3.0]
        };

        foreach (var xform in new[] { BiRailTransformControl.Scale, BiRailTransformControl.NonPropScale })
        {
            var res = RailSolver.Solve(input, new RailParameters
            {
                GenerationCount = 4,
                RailCount = 2,
                TransformControl = xform,
                Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
                Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
                Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
                Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
                ExplicitControl = false,
                MaxNewSpans = 10
            }, positionTolerance: 0.005);

            Assert.True(res.Success, $"{xform}: {res.ErrorMessage}");
            Assert.False(res.Surface!.IsRational);
            Assert.Equal(2, res.InteriorGenErrors.Count);
            Assert.True(res.MaxInteriorGenError <= 0.05, $"{xform} MaxInteriorGenError={res.MaxInteriorGenError}");
            Assert.True(res.Gen1Metrics.MaxPositionError <= 0.005);
            Assert.True(res.Gen2Metrics.MaxPositionError <= 0.005);
            Assert.True(res.Rail1Metrics.MaxPositionError <= 0.005);
            Assert.True(res.Rail2Metrics.MaxPositionError <= 0.005);
        }
    }

    [Fact]
    public void BiRail_MultiGen3_SkewedInteriorRailParameters_SynchronizesCleanly()
    {
        // Skewed interior generation connects Rail 1 at s = 0.35 and Rail 2 at s = 0.65; canonical u = 0.50.
        var rail1 = MakeFreeCurve(u => new Vec3(20.0 * u, 0.0, 0.0), count: 41);
        var rail2 = MakeFreeCurve(u => new Vec3(20.0 * u, 10.0, 0.0), count: 41);
        var g1 = MakeFreeCurve(v => new Vec3(0.0, 10.0 * v, 0.0), count: 33);
        var gMid = MakeFreeCurve(v => new Vec3(7.0 + 6.0 * v, 10.0 * v, 2.0 * System.Math.Sin(System.Math.PI * v)), count: 33);
        var g2 = MakeFreeCurve(v => new Vec3(20.0, 10.0 * v, 0.0), count: 33);

        var input = new RailBoundaryInput
        {
            Gen1 = g1,
            Gen2 = g2,
            Rail1 = rail1,
            Rail2 = rail2,
            InteriorGens = [gMid],
            InteriorGenU = [0.5],
            InteriorGenRail1U = [0.35],
            InteriorGenRail2U = [0.65]
        };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 3,
            RailCount = 2,
            TransformControl = BiRailTransformControl.Scale,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = false
        }, positionTolerance: 0.005);

        Assert.True(res.Success, res.ErrorMessage);
        Assert.False(res.Surface!.IsRational);
        Assert.True(res.MaxInteriorGenError <= 0.05, $"MaxInteriorGenError={res.MaxInteriorGenError}");

        // Verify surface at (u=0.5, v=0) meets Rail 1 at x=7.0 and at (u=0.5, v=1) meets Rail 2 at x=13.0.
        BSplineBasis.EvaluateSurface(res.Surface, 0.5, 0.0, out Vec3 pR1, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Surface, 0.5, 1.0, out Vec3 pR2, out _, out _, out _, out _, out _);
        Assert.True(System.Math.Abs(pR1.X - 7.0) <= 0.05, $"Expected Rail1 x=7.0 at u=0.5, got {pR1.X:F4}");
        Assert.True(System.Math.Abs(pR2.X - 13.0) <= 0.05, $"Expected Rail2 x=13.0 at u=0.5, got {pR2.X:F4}");
    }

    [Fact]
    public void MultiGen_NonMonotonicInteriorU_ReturnsFailure()
    {
        var rail1 = MakeFreeCurve(u => new Vec3(20.0 * u, 0.0, 0.0), count: 25);
        var g1 = MakeFreeCurve(v => new Vec3(0.0, 8.0 * v, 0.0), count: 25);
        var gMid1 = MakeFreeCurve(v => new Vec3(14.0, 8.0 * v, 1.0), count: 25);
        var gMid2 = MakeFreeCurve(v => new Vec3(6.0, 8.0 * v, 1.0), count: 25);
        var g4 = MakeFreeCurve(v => new Vec3(20.0, 8.0 * v, 0.0), count: 25);

        var input = new RailBoundaryInput
        {
            Gen1 = g1,
            Gen2 = g4,
            Rail1 = rail1,
            InteriorGens = [gMid1, gMid2],
            InteriorGenU = [0.7, 0.3]
        };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 4,
            RailCount = 1
        });

        Assert.False(res.Success);
        Assert.NotNull(res.ErrorMessage);
    }

    [Fact]
    public void BiRail_MultiGen3_SkewedDegree7StraightRails_NoCvExplosionAndExactG0()
    {
        // T10 regression: skewed interior section (0.35 on Rail 1, 0.65 on Rail 2) on degree-7 straight rails.
        var rail1 = MakeFreeCurve(u => new Vec3(20.0 * u, 0.0, 0.0), count: 65);
        var rail2 = MakeFreeCurve(u => new Vec3(20.0 * u, 10.0, 0.0), count: 65);
        var g1 = MakeFreeCurve(v => new Vec3(0.0, 10.0 * v, 0.0), count: 33);
        var gMid = MakeFreeCurve(v => new Vec3(7.0 + 6.0 * v, 10.0 * v, 0.0), count: 33);
        var g2 = MakeFreeCurve(v => new Vec3(20.0, 10.0 * v, 0.0), count: 33);

        var input = new RailBoundaryInput
        {
            Gen1 = g1,
            Gen2 = g2,
            Rail1 = rail1,
            Rail2 = rail2,
            InteriorGens = [gMid],
            InteriorGenU = [0.5],
            InteriorGenRail1U = [0.35],
            InteriorGenRail2U = [0.65]
        };

        // Explicit Control U=7, V=3
        var expRes = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 3,
            RailCount = 2,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = true,
            UDegree = 7,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        }, positionTolerance: 0.001);

        Assert.True(expRes.Success, expRes.ErrorMessage);
        Assert.True(expRes.Rail1Metrics.MaxPositionError <= 1e-3, $"Explicit Rail1 G0={expRes.Rail1Metrics.MaxPositionError}");
        Assert.True(expRes.Rail2Metrics.MaxPositionError <= 1e-3, $"Explicit Rail2 G0={expRes.Rail2Metrics.MaxPositionError}");
        Assert.True(expRes.MaxInteriorGenError <= 1e-2, $"Explicit IntG0={expRes.MaxInteriorGenError}");

        // Auto mode must stay strictly bounded and monotone along both rails (no CV explosion).
        var autoRes = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 3,
            RailCount = 2,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = false,
            MaxNewSpans = 10
        }, positionTolerance: 0.001);

        Assert.True(autoRes.Success, autoRes.ErrorMessage);
        var srf = autoRes.Surface!;
        for (int i = 0; i < srf.UCount; i++)
        {
            for (int j = 0; j < srf.VCount; j++)
            {
                Vec3 p = srf.ControlPoints[i, j];
                Assert.InRange(p.X, -1.0, 21.0);
                Assert.InRange(p.Y, -1.0, 11.0);
                Assert.InRange(p.Z, -1.0, 1.0);
            }
        }
        Assert.True(autoRes.Rail1Metrics.MaxPositionError <= 1e-3, $"Auto Rail1 G0={autoRes.Rail1Metrics.MaxPositionError}");
        Assert.True(autoRes.Rail2Metrics.MaxPositionError <= 1e-3, $"Auto Rail2 G0={autoRes.Rail2Metrics.MaxPositionError}");
        Assert.True(autoRes.MaxInteriorGenError <= 1e-2, $"Auto IntG0={autoRes.MaxInteriorGenError}");
    }

    [Fact]
    public void BiRail_MultiGen4_FlatG2RailsWithArchedInteriors_AutoRefinesVAndMeetsG2()
    {
        // T11 regression: 4-gen Bi-Rail with flat G2 rails and two arched interior curves in Auto mode.
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Flat(double x, double y) =>
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        var rail1 = MakeHeightfieldBoundary(u => (30.0 * u, 0.0), Flat, _ => Vec3.YAxis, count: 65);
        var rail2 = MakeHeightfieldBoundary(u => (30.0 * u, 10.0), Flat, _ => -Vec3.YAxis, count: 65);
        var g1 = MakeHeightfieldBoundary(v => (0.0, 10.0 * v), Flat, _ => Vec3.XAxis, count: 33);
        var gMid1 = MakeFreeCurve(v => new Vec3(10.0, 10.0 * v, 2.0 * System.Math.Pow(System.Math.Sin(System.Math.PI * v), 3)), count: 33);
        var gMid2 = MakeFreeCurve(v => new Vec3(20.0, 10.0 * v, 1.5 * System.Math.Pow(System.Math.Sin(System.Math.PI * v), 3)), count: 33);
        var g4 = MakeHeightfieldBoundary(v => (30.0, 10.0 * v), Flat, _ => -Vec3.XAxis, count: 33);

        var input = new RailBoundaryInput
        {
            Gen1 = g1,
            Gen2 = g4,
            Rail1 = rail1,
            Rail2 = rail2,
            InteriorGens = [gMid1, gMid2],
            InteriorGenU = [1.0 / 3.0, 2.0 / 3.0]
        };

        var res = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 4,
            RailCount = 2,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            ExplicitControl = false,
            MaxNewSpans = 10
        }, positionTolerance: 0.005);

        Assert.True(res.Success, res.ErrorMessage);
        Assert.True(res.Surface!.VCount >= 7, $"Expected at least 7 V CVs to reserve an interior row, got {res.Surface.VCount}");
        Assert.True(res.Rail1Metrics.MaxCurvatureAliasError <= 0.05 || res.Rail1Metrics.MaxCurvatureAbsoluteError <= 1e-5,
            $"Rail1 G2 alias={res.Rail1Metrics.MaxCurvatureAliasError}");
        Assert.True(res.Rail2Metrics.MaxCurvatureAliasError <= 0.05 || res.Rail2Metrics.MaxCurvatureAbsoluteError <= 1e-5,
            $"Rail2 G2 alias={res.Rail2Metrics.MaxCurvatureAliasError}");
        Assert.True(res.MaxInteriorGenError <= 0.05, $"MaxInteriorGenError={res.MaxInteriorGenError}");
    }

    [Fact]
    public void BiRail_MultiGen4_RebuildInteriorGens_ChangesNonUniformInteriorParameterization()
    {
        // T12 regression: heavily non-uniform interior curve (y = 10 * v^3).
        var rail1 = MakeFreeCurve(u => new Vec3(30.0 * u, 0.0, 0.0), count: 49);
        var rail2 = MakeFreeCurve(u => new Vec3(30.0 * u, 10.0, 0.0), count: 49);
        var g1 = MakeFreeCurve(v => new Vec3(0.0, 10.0 * v, 0.0), count: 33);
        var gMid1 = MakeFreeCurve(v => new Vec3(10.0, 10.0 * v * v * v, 0.0), count: 33);
        var gMid2 = MakeFreeCurve(v => new Vec3(20.0, 10.0 * v * v * v, 0.0), count: 33);
        var g4 = MakeFreeCurve(v => new Vec3(30.0, 10.0 * v, 0.0), count: 33);

        var input = new RailBoundaryInput
        {
            Gen1 = g1,
            Gen2 = g4,
            Rail1 = rail1,
            Rail2 = rail2,
            InteriorGens = [gMid1, gMid2],
            InteriorGenU = [1.0 / 3.0, 2.0 / 3.0]
        };

        var resOff = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 4,
            RailCount = 2,
            RebuildInteriorGens = false,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        });

        var resOn = RailSolver.Solve(input, new RailParameters
        {
            GenerationCount = 4,
            RailCount = 2,
            RebuildInteriorGens = true,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Gen2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G0 },
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        });

        Assert.True(resOff.Success && resOn.Success);
        BSplineBasis.EvaluateSurface(resOff.Surface!, 1.0 / 3.0, 0.5, out Vec3 pOff, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(resOn.Surface!, 1.0 / 3.0, 0.5, out Vec3 pOn, out _, out _, out _, out _, out _);
        // Without rebuild, v=0.5 clusters near y = 1.25; with rebuild (arc-length), v=0.5 sits near y = 5.0.
        Assert.True(pOn.Y - pOff.Y > 2.0, $"Expected Rebuild to move v=0.5 toward arc-length midpoint: pOff.Y={pOff.Y:F3}, pOn.Y={pOn.Y:F3}");
    }

    [Fact]
    public void MonoRail_1G1R_CurveSegments_SubRangeRailAndGen_DetachesGracefullyAndPreservesArcOrientation()
    {
        // Quarter-circle rail (radius 10 in XY plane) and radial Gen 1 at u=0.
        const double R = 10.0;
        var fullRail = MakeFreeCurve(u =>
        {
            double ang = u * (System.Math.PI * 0.5);
            return new Vec3(R * System.Math.Cos(ang), R * System.Math.Sin(ang), 0.0);
        }, count: 49);

        var subRail = MakeFreeCurve(u =>
        {
            double ang = (0.25 + 0.50 * u) * (System.Math.PI * 0.5);
            return new Vec3(R * System.Math.Cos(ang), R * System.Math.Sin(ang), 0.0);
        }, count: 33);

        var gen1 = MakeFreeCurve(v => new Vec3(R + 4.0 * (0.2 + 0.6 * v), 0.0, 0.0), count: 33);
        Vec3 pivot = new(R, 0.0, 0.0);
        var transportedGen1 = RailSolver.TransportMonoGenAlongRail(
            gen1, fullRail, fromU: 0.0, toU: 0.25, MonoRailSweepMode.Natural, ref pivot);

        // Pivot must land exactly at the quarter-circle angle pi/8.
        double targetAng = 0.25 * (System.Math.PI * 0.5);
        Vec3 expectedPivot = new(R * System.Math.Cos(targetAng), R * System.Math.Sin(targetAng), 0.0);
        Assert.True(Vec3.Distance(pivot, expectedPivot) <= 0.02, $"pivot={pivot}, expected={expectedPivot}");

        var res = RailSolver.Solve(new RailBoundaryInput
        {
            Gen1 = transportedGen1,
            Rail1 = subRail,
            Gen1DetachedByRange = true,
            Rail1DetachedByRange = true,
            MonoCustomGen1Pivot = pivot
        }, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            MonoSweepMode = MonoRailSweepMode.Natural,
            CurveSegments = true,
            Rail1RangeStart = 0.25,
            Rail1RangeEnd = 0.75,
            Gen1RangeStart = 0.20,
            Gen1RangeEnd = 0.80,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.False(res.Surface!.IsRational);
        Assert.Equal(RailEdgeContinuity.Free, res.EffectiveContinuities[0]);
        Assert.Equal(RailEdgeContinuity.Free, res.EffectiveContinuities[2]);

        // At u=0, v=0 radius must match inner trimmed Gen 1 offset (R + 0.8 = 10.8).
        BSplineBasis.EvaluateSurface(res.Surface, 0.0, 0.0, out Vec3 p00, out _, out _, out _, out _, out _);
        double rad00 = System.Math.Sqrt(p00.X * p00.X + p00.Y * p00.Y);
        Assert.InRange(rad00, 10.75, 10.85);
    }

    [Fact]
    public void MonoRail_1G1R_CurveSegments_EndTrimOnly_PreservesGen1AndRail1G2()
    {
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Flat(double x, double y) =>
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        // End trim only (RangeStart = 0.0, RangeEnd = 0.6): neither Gen 1 nor Rail 1 is detached.
        var rail1 = MakeHeightfieldBoundary(u => (12.0 * u, 0.0), Flat, _ => Vec3.YAxis, count: 33);
        var gen1 = MakeHeightfieldBoundary(v => (0.0, 6.0 * v), Flat, _ => Vec3.XAxis, count: 33);

        var res = RailSolver.Solve(new RailBoundaryInput
        {
            Gen1 = gen1,
            Rail1 = rail1,
            Gen1DetachedByRange = false,
            Rail1DetachedByRange = false
        }, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 1,
            CurveSegments = true,
            Rail1RangeStart = 0.0,
            Rail1RangeEnd = 0.6,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 3,
            VSpans = 1
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.Equal(RailEdgeContinuity.G2, res.EffectiveContinuities[0]);
        Assert.Equal(RailEdgeContinuity.G2, res.EffectiveContinuities[2]);
        Assert.True(res.Gen1Metrics.MaxPositionError <= 1e-4);
        Assert.True(res.Rail1Metrics.MaxPositionError <= 1e-4);
    }

    [Fact]
    public void BiRail_1G2R_CurveSegments_AsymmetricRailRanges_KeepsBothRailsG2AndDetachesGen1()
    {
        static (double Z, double Zx, double Zy, double Zxx, double Zxy, double Zyy) Flat(double x, double y) =>
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        // Rail 1 trimmed to [0.20, 0.80] (x: 4..16); Rail 2 trimmed to [0.10, 0.90] (x: 2..18).
        var rail1 = MakeHeightfieldBoundary(u => (4.0 + 12.0 * u, 0.0), Flat, _ => Vec3.YAxis, count: 33);
        var rail2 = MakeHeightfieldBoundary(u => (2.0 + 16.0 * u, 10.0), Flat, _ => -Vec3.YAxis, count: 33);
        var gen1 = MakeHeightfieldBoundary(v => (0.0, 10.0 * v), Flat, _ => Vec3.XAxis, count: 33);

        var res = RailSolver.Solve(new RailBoundaryInput
        {
            Gen1 = gen1,
            Rail1 = rail1,
            Rail2 = rail2,
            Gen1DetachedByRange = true
        }, new RailParameters
        {
            GenerationCount = 1,
            RailCount = 2,
            CurveSegments = true,
            Rail1RangeStart = 0.20,
            Rail1RangeEnd = 0.80,
            Rail2RangeStart = 0.10,
            Rail2RangeEnd = 0.90,
            Gen1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail1 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            Rail2 = new RailEdgeSettings { Continuity = RailEdgeContinuity.G2 },
            ExplicitControl = true,
            UDegree = 3,
            USpans = 1,
            VDegree = 5,
            VSpans = 1
        });

        Assert.True(res.Success, res.ErrorMessage);
        Assert.False(res.Surface!.IsRational);
        Assert.Equal(RailEdgeContinuity.Free, res.EffectiveContinuities[0]);
        Assert.Equal(RailEdgeContinuity.G2, res.EffectiveContinuities[2]);
        Assert.Equal(RailEdgeContinuity.G2, res.EffectiveContinuities[3]);
        Assert.True(res.Rail1Metrics.MaxPositionError <= 1e-4);
        Assert.True(res.Rail2Metrics.MaxPositionError <= 1e-4);

        BSplineBasis.EvaluateSurface(res.Surface, 0.0, 0.0, out Vec3 p00, out _, out _, out _, out _, out _);
        BSplineBasis.EvaluateSurface(res.Surface, 1.0, 1.0, out Vec3 p11, out _, out _, out _, out _, out _);
        Assert.InRange(p00.X, 3.99, 4.01);
        Assert.InRange(p11.X, 17.99, 18.01);
    }

    [Fact]
    public void RailParameters_CurveSegments_ClampingAndMultiGenInactivation()
    {
        var clamped = new RailParameters
        {
            GenerationCount = 1,
            RailCount = 2,
            CurveSegments = true,
            Rail1RangeStart = -0.5,
            Rail1RangeEnd = 0.0,
            Rail2RangeStart = 1.2,
            Rail2RangeEnd = 0.5,
            Gen1RangeStart = 0.3,
            Gen1RangeEnd = 0.7
        };
        Assert.True(clamped.HasEffectiveCurveSegments);
        Assert.Equal(0.0, clamped.EffectiveRail1RangeStart);
        Assert.Equal(RailParameters.MinCurveSegmentGap, clamped.EffectiveRail1RangeEnd, precision: 6);
        Assert.Equal(1.0 - RailParameters.MinCurveSegmentGap, clamped.EffectiveRail2RangeStart, precision: 6);
        Assert.Equal(1.0, clamped.EffectiveRail2RangeEnd, precision: 6);
        // Gen 1 range is inactive in Bi-Rail mode.
        Assert.Equal(0.0, clamped.EffectiveGen1RangeStart);
        Assert.Equal(1.0, clamped.EffectiveGen1RangeEnd);

        // Curve Segments automatically inactive in 2-Gen and 2+ Multi-Gen modes.
        var multi = clamped with { GenerationCount = 2 };
        Assert.False(multi.HasEffectiveCurveSegments);
        Assert.Equal(0.0, multi.EffectiveRail1RangeStart);
        Assert.Equal(1.0, multi.EffectiveRail1RangeEnd);
    }
}
