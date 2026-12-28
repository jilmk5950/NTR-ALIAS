using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class AlignFlipTangentTests
{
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
        Func<int, int, double>? weightFunc = null)
    {
        int nU = uDeg + uSpans;
        int nV = vDeg + vSpans;
        var uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
        var vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);
        var gU = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, uKnots);
        var gV = BSplineBasis.ComputeGrevilleAbscissae(nV, vDeg, vKnots);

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
    /// Builds an AlignMasterBoundary along v = 0 of <paramref name="masterSurf"/> with exact
    /// differential-geometry derivatives (KappaEE, KappaEC, KappaCC, CrossCurvatureRate) and
    /// optional UntrimmedIsoStrip for Regime A testing.
    /// </summary>
    private static AlignMasterBoundary BuildMasterFromSurfaceV0(
        BSplineSurfaceData masterSurf,
        int sampleCount = 65,
        bool includeStrip = true,
        Vec3? adjacentStartTangent = null,
        Vec3? adjacentEndTangent = null)
    {
        var normU = BSplineBasis.NormalizeKnots(masterSurf.UKnots, masterSurf.UDegree, masterSurf.UCount, out _, out _);
        var normV = BSplineBasis.NormalizeKnots(masterSurf.VKnots, masterSurf.VDegree, masterSurf.VCount, out _, out _);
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
            BSplineBasis.EvaluateSurfaceRational(
                normSurf, u, 0.0,
                out Vec3 p, out Vec3 su, out Vec3 sv,
                out Vec3 suu, out Vec3 suv, out Vec3 svv);

            Vec3 e = su.UnitizeOrDefault(Vec3.XAxis);
            Vec3 n = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);
            // Outward cross direction points opposite to inward master Sv.
            Vec3 c = (-sv).ProjectOntoPlane(n).UnitizeOrDefault(Vec3.Cross(n, e).UnitizeOrDefault(Vec3.YAxis));

            double suLen = System.Math.Max(su.Length, 1e-12);
            double svLen = System.Math.Max(sv.Length, 1e-12);
            double kEE = Vec3.Dot(suu, n) / (suLen * suLen);
            double kEC = Vec3.Dot(suv, n) / (suLen * svLen);
            double kCC = Vec3.Dot(svv, n) / (svLen * svLen);

            double rate = 0.0;
            if (normSurf.VDegree >= 3)
            {
                Vec3 svvv = BSplineBasis.EvaluateSurfaceRationalVvv(normSurf, u, 0.0);
                double svLenSq = svLen * svLen;
                double svLenCube = svLenSq * svLen;
                double term = Vec3.Dot(svvv, n) - 3.0 * kCC * Vec3.Dot(sv, svv);
                // Rate along outward direction c = -sv / |sv|.
                rate = -term / svLenCube;
            }

            samples[k] = new EdgeSample(
                NormalizedU: u,
                Position: p,
                EdgeTangent: e,
                CrossTangent: c,
                SurfaceNormal: n,
                KappaEE: kEE,
                KappaEC: kEC,
                KappaCC: kCC,
                HasSurface: true,
                CrossCurvatureRate: rate,
                IsoCrossDirection: c);
        }

        UntrimmedIsoStrip? strip = null;
        if (includeStrip && !normSurf.IsRational)
        {
            int nU = normSurf.UCount;
            int nV = normSurf.VCount;
            var row0 = new Vec3[nU];
            var row1 = new Vec3[nU];
            Vec3[]? row2 = nV >= 3 ? new Vec3[nU] : null;
            Vec3[]? row3 = nV >= 4 ? new Vec3[nU] : null;
            for (int i = 0; i < nU; i++)
            {
                row0[i] = normSurf.ControlPoints[i, 0];
                row1[i] = normSurf.ControlPoints[i, 1];
                if (row2 != null) row2[i] = normSurf.ControlPoints[i, 2];
                if (row3 != null) row3[i] = normSurf.ControlPoints[i, 3];
            }

            BSplineBasis.EvaluateStartDerivativeCoefficients(
                nV, normSurf.VDegree, normV,
                out double c11, out double c21, out double c22,
                out double c31, out double c32, out double c33);

            strip = new UntrimmedIsoStrip
            {
                Row0 = row0,
                Row1 = row1,
                Row2 = row2,
                Row3 = row3,
                AlongDegree = normSurf.UDegree,
                AlongSpans = normSurf.USpans,
                AlongKnots = normU,
                IsAlongUniform = true,
                CrossC11 = c11,
                CrossC21 = c21,
                CrossC22 = c22,
                CrossC31 = c31,
                CrossC32 = c32,
                CrossC33 = c33,
                FlipCrossDirection = false
            };
        }

        return new AlignMasterBoundary
        {
            Samples = samples,
            UntrimmedStrip = strip,
            AdjacentStartTangent = adjacentStartTangent,
            AdjacentEndTangent = adjacentEndTangent,
            HasSurface = true
        };
    }

    [Fact]
    public void EvaluateAt_FlipTangent_PreservesDifferentialSignInvariants()
    {
        var masterSurf = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 10, y0: 0, y1: 10,
            zFunc: (u, v) => 0.15 * u * u + 0.25 * u * v + 0.4 * v * v + 0.3 * v * v * v);

        var master = BuildMasterFromSurfaceV0(masterSurf);
        var sPos = master.EvaluateAt(0.4, flipDirection: false, flipNormal: false, flipTangent: false);
        var sFlip = master.EvaluateAt(0.4, flipDirection: false, flipNormal: false, flipTangent: true);

        Assert.True(Vec3.Distance(sFlip.CrossTangent, -sPos.CrossTangent) < 1e-12);
        Assert.True(Vec3.Distance(sFlip.IsoCrossDirection!.Value, -sPos.IsoCrossDirection!.Value) < 1e-12);
        Assert.True(Vec3.Distance(sFlip.EdgeTangent, sPos.EdgeTangent) < 1e-12);
        Assert.True(Vec3.Distance(sFlip.SurfaceNormal, sPos.SurfaceNormal) < 1e-12);

        // KappaEE and KappaCC are quadratic/invariant under CrossTangent flip; KappaEC and Rate flip sign.
        Assert.True(System.Math.Abs(sFlip.KappaEE - sPos.KappaEE) < 1e-12);
        Assert.True(System.Math.Abs(sFlip.KappaCC - sPos.KappaCC) < 1e-12);
        Assert.True(System.Math.Abs(sFlip.KappaEC + sPos.KappaEC) < 1e-12);
        Assert.True(System.Math.Abs(sFlip.CrossCurvatureRate + sPos.CrossCurvatureRate) < 1e-12);

        // Geodesic torsion along the same physical tangent vector stays invariant.
        var dir = (sPos.EdgeTangent * 0.6 + sPos.CrossTangent * 0.8).UnitizeOrDefault(sPos.CrossTangent);
        double tauPos = AlignMasterBoundary.EvaluateGeodesicTorsion(sPos, dir);
        double tauFlip = AlignMasterBoundary.EvaluateGeodesicTorsion(sFlip, dir);
        Assert.True(System.Math.Abs(tauFlip - tauPos) < 1e-12);
    }

    [Theory]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void RegimeA_CurvedMaster_FlipTangent_ReversesRowsAndMaintainsExactContinuity(ContinuityOrder cont)
    {
        var masterSurf = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 12, y0: 0, y1: 10,
            zFunc: (u, v) => 1.8 * System.Math.Sin(u * 1.1) + 2.5 * v * v + 1.4 * v * v * v + 0.6 * u * v);
        var inputSurf = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 12, y0: -10, y1: 0,
            zFunc: (u, v) => 0.4 * v);

        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: true);
        var pNormal = new AlignParameters { Continuity = cont, FlipTangent = false };
        var pFlipped = new AlignParameters { Continuity = cont, FlipTangent = true };

        var rNormal = AlignSolver.Solve(inputSurf, SurfaceBoundarySide.SouthVMin, master, pNormal);
        var rFlipped = AlignSolver.Solve(inputSurf, SurfaceBoundarySide.SouthVMin, master, pFlipped);

        Assert.True(rNormal.Success);
        Assert.True(rFlipped.Success);
        Assert.True(rFlipped.UsedExactRegimeA);

        // Positive scales remain +1.0 while Rows 1, 2, 3 all flip onto the opposite side of the edge (Y > 0).
        var cpsN = rNormal.Surface!.ControlPoints;
        var cpsF = rFlipped.Surface!.ControlPoints;
        int midU = cpsF.GetLength(0) / 2;

        double y0 = cpsF[midU, 0].Y;
        Assert.True(cpsN[midU, 1].Y < y0);
        Assert.True(cpsF[midU, 1].Y > y0);
        if (cont >= ContinuityOrder.G2)
        {
            Assert.True(cpsN[midU, 2].Y < cpsN[midU, 1].Y);
            Assert.True(cpsF[midU, 2].Y > cpsF[midU, 1].Y);
        }
        if (cont >= ContinuityOrder.G3)
        {
            Assert.True(cpsN[midU, 3].Y < cpsN[midU, 2].Y);
            Assert.True(cpsF[midU, 3].Y > cpsF[midU, 2].Y);
        }

        var mN = rNormal.Diagnostics!.Metrics;
        var m = rFlipped.Diagnostics!.Metrics;
        Assert.True(m.MaxPositionError < 1e-6, $"G0={m.MaxPositionError}");
        Assert.True(m.MaxTangentAngleDeg < 1e-4, $"G1={m.MaxTangentAngleDeg}");
        if (cont >= ContinuityOrder.G2)
        {
            Assert.True(m.MaxCurvatureAliasError < 1e-2, $"G2={m.MaxCurvatureAliasError}");
            Assert.True(System.Math.Abs(m.MaxCurvatureAliasError - mN.MaxCurvatureAliasError) < 1e-6,
                $"G2 mismatch: flipped={m.MaxCurvatureAliasError}, normal={mN.MaxCurvatureAliasError}");
        }
        if (cont >= ContinuityOrder.G3)
        {
            Assert.True(m.MaxCurvatureRateError < 1e-2, $"G3={m.MaxCurvatureRateError}");
            Assert.True(System.Math.Abs(m.MaxCurvatureRateError - mN.MaxCurvatureRateError) < 1e-5,
                $"G3 mismatch: flipped={m.MaxCurvatureRateError}, normal={mN.MaxCurvatureRateError}");
        }
    }

    [Theory]
    [InlineData(ContinuityOrder.G1)]
    [InlineData(ContinuityOrder.G2)]
    [InlineData(ContinuityOrder.G3)]
    public void RegimeB_ExplicitControl_FlipTangent_MaintainsHighContinuity(ContinuityOrder cont)
    {
        var masterSurf = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 12, y0: 0, y1: 10,
            zFunc: (u, v) => 0.8 * System.Math.Sin(u * 1.2) + 1.8 * v * v + 0.9 * v * v * v + 0.4 * u * v);
        var inputSurf = CreateGridSurface(
            uDeg: 4, uSpans: 2, vDeg: 4, vSpans: 1,
            x0: 0, x1: 12, y0: -10, y1: 0,
            zFunc: (u, v) => 0.2 * v);

        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: false);
        var pFlipped = new AlignParameters
        {
            Continuity = cont,
            ExplicitControl = true,
            ExplicitUDegree = 4,
            ExplicitUSpans = 2,
            ExplicitVDegree = 4,
            ExplicitVSpans = 1,
            FlipTangent = true
        };

        var result = AlignSolver.Solve(inputSurf, SurfaceBoundarySide.SouthVMin, master, pFlipped);
        Assert.True(result.Success);
        Assert.False(result.UsedExactRegimeA);

        var cps = result.Surface!.ControlPoints;
        int midU = cps.GetLength(0) / 2;
        Assert.True(cps[midU, 1].Y > cps[midU, 0].Y);
        if (cont >= ContinuityOrder.G2)
            Assert.True(cps[midU, 2].Y > cps[midU, 1].Y);
        if (cont >= ContinuityOrder.G3)
            Assert.True(cps[midU, 3].Y > cps[midU, 2].Y);

        var m = result.Diagnostics!.Metrics;
        Assert.True(m.MaxPositionError < 1e-4, $"G0={m.MaxPositionError}");
        Assert.True(m.MaxTangentAngleDeg < 0.05, $"G1={m.MaxTangentAngleDeg}");
        if (cont >= ContinuityOrder.G2)
            Assert.True(m.MaxCurvatureAliasError < 0.02, $"G2={m.MaxCurvatureAliasError}");
        if (cont >= ContinuityOrder.G3)
            Assert.True(m.MaxCurvatureRateError < 0.05, $"G3={m.MaxCurvatureRateError}");
    }

    [Fact]
    public void RegimeB_AdjacentTangents_FlipTangent_FlipsCornerDepartureCleanly()
    {
        var masterSurf = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 10, y0: 0, y1: 10,
            zFunc: (u, v) => 0.3 * v * v);
        var inputSurf = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 10, y0: -10, y1: 0);

        // Adjacent edge tangents point outward along (-0.25, -1, 0) / (+0.25, -1, 0).
        var adjStart = new Vec3(-0.25, -1.0, 0.0).UnitizeOrDefault(-Vec3.YAxis);
        var adjEnd = new Vec3(0.25, -1.0, 0.0).UnitizeOrDefault(-Vec3.YAxis);
        var master = BuildMasterFromSurfaceV0(
            masterSurf,
            includeStrip: false,
            adjacentStartTangent: adjStart,
            adjacentEndTangent: adjEnd);

        var pFlipped = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            StartOuterEdge = AlignOuterEdgeMode.EdgeAlign,
            EndOuterEdge = AlignOuterEdgeMode.EdgeAlign,
            FlipTangent = true
        };

        var result = AlignSolver.Solve(inputSurf, SurfaceBoundarySide.SouthVMin, master, pFlipped);
        Assert.True(result.Success);

        var cps = result.Surface!.ControlPoints;
        int lastU = cps.GetLength(0) - 1;
        // Flipped departure points toward +Y, with negated corner tilt (+X at start, -X at end).
        Assert.True(cps[0, 1].Y > cps[0, 0].Y);
        Assert.True(cps[0, 1].X > cps[0, 0].X);
        Assert.True(cps[lastU, 1].Y > cps[lastU, 0].Y);
        Assert.True(cps[lastU, 1].X < cps[lastU, 0].X);
        Assert.True(result.Diagnostics!.Metrics.MaxTangentAngleDeg < 0.05);
    }

    [Fact]
    public void FlipTangent_WithCustomCvOffsets_MaintainsG1AndG2OnFlippedSide()
    {
        var masterSurf = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 12, y0: 0, y1: 10,
            zFunc: (u, v) => 0.9 * System.Math.Sin(u * 0.9) + 1.2 * v * v);
        var inputSurf = CreateGridSurface(
            uDeg: 3, uSpans: 1, vDeg: 3, vSpans: 1,
            x0: 0, x1: 12, y0: -10, y1: 0);

        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: false);
        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            FlipTangent = true,
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 4,
            CustomCvOffsets =
            [
                new CvOffsetEntry(UIndex: 1, VIndex: 1, DeltaCross: 0.4, DeltaEdge: 0.2, DeltaNormal: 0.0),
                new CvOffsetEntry(UIndex: 2, VIndex: 2, DeltaCross: -0.3, DeltaEdge: 0.15, DeltaNormal: 0.0)
            ]
        };

        var result = AlignSolver.Solve(inputSurf, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(result.Success);

        var m = result.Diagnostics!.Metrics;
        Assert.True(m.MaxPositionError < 1e-4, $"G0={m.MaxPositionError}");
        Assert.True(m.MaxTangentAngleDeg < 0.05, $"G1={m.MaxTangentAngleDeg}");
        Assert.True(m.MaxCurvatureAliasError < 0.02, $"G2={m.MaxCurvatureAliasError}");
    }
}
