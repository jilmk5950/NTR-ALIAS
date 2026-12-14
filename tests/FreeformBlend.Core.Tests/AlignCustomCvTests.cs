using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class AlignCustomCvTests
{
    // -------------------------------------------------------------------------
    // Geometry Factories
    // -------------------------------------------------------------------------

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
    /// Creates a cylindrical arch surface along U (spanning <paramref name="arcAngleDeg"/> degrees)
    /// and curved along V so normal vectors rotate strongly along U and normal curvature is non-zero along V.
    /// </summary>
    private static BSplineSurfaceData CreateArchedCurvedSurface(
        int uDeg,
        int uSpans,
        int vDeg,
        int vSpans,
        double radius,
        double arcAngleDeg,
        double y0,
        double y1,
        Func<double, double, double>? radialProfile = null)
    {
        int nU = uDeg + uSpans;
        int nV = vDeg + vSpans;
        var uKnots = BSplineBasis.CreateClampedUniformKnots(uDeg, uSpans);
        var vKnots = BSplineBasis.CreateClampedUniformKnots(vDeg, vSpans);
        var gU = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, uKnots);
        var gV = BSplineBasis.ComputeGrevilleAbscissae(nV, vDeg, vKnots);

        double halfRad = 0.5 * arcAngleDeg * System.Math.PI / 180.0;
        var cps = new Vec3[nU, nV];

        for (int i = 0; i < nU; i++)
        {
            double theta = -halfRad + 2.0 * halfRad * gU[i];
            for (int j = 0; j < nV; j++)
            {
                double v = gV[j];
                double y = y0 + (y1 - y0) * v;
                double r = radius + (radialProfile != null ? radialProfile(gU[i], v) : 0.0);
                double x = r * System.Math.Sin(theta);
                double z = r * System.Math.Cos(theta) - radius;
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

    private static AlignMasterBoundary BuildMasterFromSurfaceV0(
        BSplineSurfaceData masterSurf,
        int sampleCount = 65,
        bool includeStrip = true,
        bool hasSurface = true)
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
            BSplineBasis.EvaluateSurfaceRational(normSurf, u, 0.0, out Vec3 p, out Vec3 su, out Vec3 sv, out Vec3 suu, out Vec3 suv, out Vec3 svv);

            Vec3 e = su.UnitizeOrDefault(Vec3.XAxis);
            Vec3 n = Vec3.Cross(su, -sv).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 c = Vec3.Cross(n, e).UnitizeOrDefault(-sv.UnitizeOrDefault(Vec3.YAxis));
            if (Vec3.Dot(c, -sv) < 0.0)
            {
                n = -n;
                c = -c;
            }

            double L = Vec3.Dot(suu, n);
            double M = Vec3.Dot(-suv, n);
            double N = Vec3.Dot(svv, n);

            double a11 = Vec3.Dot(su, e), a12 = Vec3.Dot(su, c);
            double a21 = Vec3.Dot(-sv, e), a22 = Vec3.Dot(-sv, c);
            double det = a11 * a22 - a12 * a21;
            double invDet = System.Math.Abs(det) > 1e-12 ? 1.0 / det : 1.0;

            double j11 = a22 * invDet, j12 = -a21 * invDet;
            double j21 = -a12 * invDet, j22 = a11 * invDet;

            double kappaEE = L * j11 * j11 + 2.0 * M * j11 * j21 + N * j21 * j21;
            double kappaEC = L * j11 * j12 + M * (j11 * j22 + j12 * j21) + N * j21 * j22;
            double kappaCC = L * j12 * j12 + 2.0 * M * j12 * j22 + N * j22 * j22;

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
                HasSurface: hasSurface,
                CrossCurvatureRate: rate,
                IsoCrossDirection: (-sv).UnitizeOrDefault(c));
        }

        UntrimmedIsoStrip? strip = null;
        if (includeStrip && hasSurface && !normSurf.IsRational)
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
                AlongKnots = normU,
                CrossC11 = c11,
                CrossC21 = c21,
                CrossC22 = c22,
                CrossC31 = c31,
                CrossC32 = c32,
                CrossC33 = c33,
                Row0 = r0,
                Row1 = r1,
                Row2 = r2,
                Row3 = r3,
                FlipCrossDirection = false
            };
        }

        return new AlignMasterBoundary
        {
            Samples = samples,
            UntrimmedStrip = strip,
            HasSurface = hasSurface
        };
    }

    // -------------------------------------------------------------------------
    // 1. AlignParameters.AreEqualByValue & Editability / Frame / Hull Contracts
    // -------------------------------------------------------------------------

    [Fact]
    public void AlignParameters_AreEqualByValue_HandlesOffsetsAndScalarChanges()
    {
        var pNull = new AlignParameters();
        var pEmpty = new AlignParameters { CustomCvOffsets = Array.Empty<CvOffsetEntry>() };
        var pListA = new AlignParameters
        {
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new[] { new CvOffsetEntry(1, 1, 0.5, -0.2, 0.0) }
        };
        var pListB = new AlignParameters
        {
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new List<CvOffsetEntry> { new(1, 1, 0.5, -0.2, 0.0) }
        };
        var pListDiff = pListB with { CustomCvOffsets = new[] { new CvOffsetEntry(1, 1, 0.6, -0.2, 0.0) } };
        var pScalarDiff = pListB with { StartTangentScale = 1.25 };

        Assert.True(AlignParameters.AreEqualByValue(null, null));
        Assert.False(AlignParameters.AreEqualByValue(pNull, null));
        Assert.True(AlignParameters.AreEqualByValue(pNull, pEmpty));
        Assert.True(AlignParameters.AreEqualByValue(pListA, pListB));
        Assert.False(AlignParameters.AreEqualByValue(pListA, pListDiff));
        Assert.False(AlignParameters.AreEqualByValue(pListA, pScalarDiff));
    }

    [Fact]
    public void GetCvEditability_EnforcesRow0OppositeLockAndContinuityNormalLock()
    {
        var g2FreeOpp = new AlignParameters { Continuity = ContinuityOrder.G2, OppositeEdgeLock = -1 };
        var g2LockG1Opp = new AlignParameters { Continuity = ContinuityOrder.G2, OppositeEdgeLock = 1 };
        var g2Free3D = g2FreeOpp with { CustomFree3DCvDrag = true };

        // Row 0 is permanently locked even in Free 3D mode.
        Assert.False(AlignSolver.GetCvEditability(1, 0, 4, 6, g2FreeOpp, masterHasSurface: true, out _));
        Assert.False(AlignSolver.GetCvEditability(1, 0, 4, 6, g2Free3D, masterHasSurface: true, out _));

        // Constrained G2 rows (1..2) are normal-locked; rows 3..5 (including free opposite edge 5) are 3 DOF.
        Assert.True(AlignSolver.GetCvEditability(1, 1, 4, 6, g2FreeOpp, masterHasSurface: true, out bool nLock1));
        Assert.True(nLock1);
        Assert.True(AlignSolver.GetCvEditability(1, 2, 4, 6, g2FreeOpp, masterHasSurface: true, out bool nLock2));
        Assert.True(nLock2);
        Assert.True(AlignSolver.GetCvEditability(1, 3, 4, 6, g2FreeOpp, masterHasSurface: true, out bool nLock3));
        Assert.False(nLock3);
        Assert.True(AlignSolver.GetCvEditability(1, 5, 4, 6, g2FreeOpp, masterHasSurface: true, out bool nLock5));
        Assert.False(nLock5);

        // OppositeEdgeLock = 1 locks the last 2 rows (rows 4 and 5 on nV = 6).
        Assert.True(AlignSolver.GetCvEditability(1, 3, 4, 6, g2LockG1Opp, masterHasSurface: true, out _));
        Assert.False(AlignSolver.GetCvEditability(1, 4, 4, 6, g2LockG1Opp, masterHasSurface: true, out _));
        Assert.False(AlignSolver.GetCvEditability(1, 5, 4, 6, g2LockG1Opp, masterHasSurface: true, out _));

        // Free 3D unlocks normal on rows 1..2, while curve-only master unlocks normal on all editable rows.
        Assert.True(AlignSolver.GetCvEditability(1, 1, 4, 6, g2Free3D, masterHasSurface: true, out bool free3DLock));
        Assert.False(free3DLock);
        Assert.True(AlignSolver.GetCvEditability(1, 1, 4, 6, g2FreeOpp, masterHasSurface: false, out bool curveMasterLock));
        Assert.False(curveMasterLock);
    }

    [Fact]
    public void GetCvLocalFrame_And_GetCvHullAxes_ReturnOrthonormalAndHullAlignedAxes()
    {
        var masterSurf = CreateArchedCurvedSurface(3, 1, 3, 1, radius: 30.0, arcAngleDeg: 45.0, y0: 0.0, y1: 15.0);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 4, 1, x0: -12.0, x1: 12.0, y0: 0.0, y1: -15.0);
        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            Partial = true,
            PartialStart = 0.2,
            PartialEnd = 0.8
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);
        Assert.NotNull(res.CanonicalSolvedControlPoints);
        Assert.NotNull(res.CanonicalColumnMasterT);
        Assert.Equal(res.CanonicalSolvedControlPoints!.GetLength(0), res.CanonicalColumnMasterT!.Length);

        int nU = res.CanonicalSolvedControlPoints.GetLength(0);
        int nV = res.CanonicalSolvedControlPoints.GetLength(1);
        for (int i = 0; i < nU; i++)
        {
            Assert.InRange(res.CanonicalColumnMasterT[i], 0.199, 0.801);
            AlignSolver.GetCvLocalFrame(i, 1, nU, nV, master, p, res.CanonicalColumnMasterT,
                out Vec3 c, out Vec3 e, out Vec3 n);
            Assert.InRange(System.Math.Abs(c.Length - 1.0), 0.0, 1e-12);
            Assert.InRange(System.Math.Abs(e.Length - 1.0), 0.0, 1e-12);
            Assert.InRange(System.Math.Abs(n.Length - 1.0), 0.0, 1e-12);
            Assert.InRange(System.Math.Abs(Vec3.Dot(c, e)), 0.0, 1e-12);
            Assert.InRange(System.Math.Abs(Vec3.Dot(c, n)), 0.0, 1e-12);
            Assert.InRange(System.Math.Abs(Vec3.Dot(e, n)), 0.0, 1e-12);

            // Hull axes on Row 1 and free opposite edge Row (nV - 1) must be finite unit vectors.
            foreach (int j in new[] { 1, 2, nV - 1 })
            {
                AlignSolver.GetCvHullAxes(res.CanonicalSolvedControlPoints, i, j, c, e, n,
                    out Vec3 vHull, out Vec3 uHull, out Vec3 nAxis);
                Assert.InRange(System.Math.Abs(vHull.Length - 1.0), 0.0, 1e-12);
                Assert.InRange(System.Math.Abs(uHull.Length - 1.0), 0.0, 1e-12);
                Assert.InRange(System.Math.Abs(nAxis.Length - 1.0), 0.0, 1e-12);
            }
        }
    }

    // -------------------------------------------------------------------------
    // 2. G1 / G2 / G3 Tangent-Plane Drag & Cascading Live Global Re-Match
    // -------------------------------------------------------------------------

    [Fact]
    public void CustomCv_G1_TangentPlaneDrag_PreservesG0AndG1OnCurvedArchedMaster()
    {
        // 50-degree cylindrical arch master (normal rotates strongly along U).
        var masterSurf = CreateArchedCurvedSurface(3, 1, 3, 1, radius: 25.0, arcAngleDeg: 50.0, y0: 0.0, y1: 15.0);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 3, 1, x0: -10.0, x1: 10.0, y0: 0.0, y1: -15.0);

        // Single asymmetric interior CV drag on Row 1 including a rogue DeltaNormal that must be rejected.
        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G1,
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 4,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(UIndex: 1, VIndex: 1, DeltaCross: 2.5, DeltaEdge: 1.4, DeltaNormal: 5.0)
            }
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);
        Assert.NotNull(res.Diagnostics);
        Assert.NotNull(res.CanonicalBaseControlPoints);
        Assert.NotNull(res.CanonicalSolvedControlPoints);

        // CV actually moved significantly in tangent plane, while G0 & G1 remain Class-A!
        double movedDist = Vec3.Distance(res.CanonicalSolvedControlPoints![1, 1], res.CanonicalBaseControlPoints![1, 1]);
        Assert.True(movedDist > 2.0, $"Expected Row 1 CV[1,1] to move tangentially, movedDist={movedDist:F4}");
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4, $"G0={res.Diagnostics.Metrics.MaxPositionError:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05, $"G1={res.Diagnostics.Metrics.MaxTangentAngleDeg:F4} deg");
    }

    [Fact]
    public void CustomCv_G2_Row1Drag_CascadesToRow2AndPreservesExactG2()
    {
        // Curved master along BOTH U (arch) and V (parabolic curvature z = -0.025*y^2).
        var masterSurf = CreateArchedCurvedSurface(
            3, 1, 3, 1,
            radius: 35.0,
            arcAngleDeg: 30.0,
            y0: 0.0,
            y1: 12.0,
            radialProfile: (_, v) => -3.0 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 4, 1, x0: -10.0, x1: 10.0, y0: 0.0, y1: -12.0);

        // Drag ONLY Row 1 (both cross-extension and lateral skew); Row 2 must cascade automatically!
        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(UIndex: 1, VIndex: 1, DeltaCross: 2.2, DeltaEdge: -0.8, DeltaNormal: 3.0),
                new CvOffsetEntry(UIndex: 2, VIndex: 1, DeltaCross: 1.5, DeltaEdge: 0.6, DeltaNormal: -2.0)
            }
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);
        Assert.NotNull(res.Diagnostics);

        // Row 2 normal height must have cascaded in response to Row 1 tangent-length change.
        double row2Moved = Vec3.Distance(res.CanonicalSolvedControlPoints![1, 2], res.CanonicalBaseControlPoints![1, 2]);
        Assert.True(row2Moved > 0.05, $"Expected Row 2 to cascade normal height from Row 1 drag, row2Moved={row2Moved:F4}");

        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4, $"G0={res.Diagnostics.Metrics.MaxPositionError:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05, $"G1={res.Diagnostics.Metrics.MaxTangentAngleDeg:F4} deg");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.01, $"G2 Alias={res.Diagnostics.Metrics.MaxCurvatureAliasError:F4}");
    }

    [Fact]
    public void CustomCv_G2_Row2Drag_PreservesG0G1G2WithoutMovingRow1()
    {
        var masterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 15.0,
            zFunc: (u, v) => 2.0 * System.Math.Sin(u * System.Math.PI) - 4.0 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 4, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: -15.0);

        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(UIndex: 1, VIndex: 2, DeltaCross: 2.0, DeltaEdge: 1.2, DeltaNormal: 4.0),
                new CvOffsetEntry(UIndex: 2, VIndex: 2, DeltaCross: -1.0, DeltaEdge: -0.7, DeltaNormal: -4.0)
            }
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);

        // Row 1 was never touched and must remain identical to base.
        for (int i = 0; i < 4; i++)
            Assert.True(Vec3.Distance(res.CanonicalSolvedControlPoints![i, 1], res.CanonicalBaseControlPoints![i, 1]) < 1e-12);

        // Row 2 moved tangentially while keeping exact G2.
        Assert.True(Vec3.Distance(res.CanonicalSolvedControlPoints![1, 2], res.CanonicalBaseControlPoints![1, 2]) > 1.5);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.01, $"G2 Alias={res.Diagnostics.Metrics.MaxCurvatureAliasError:F4}");
    }

    [Fact]
    public void CustomCv_G3_Row1Row2Row3Drag_CascadesAndPreservesG3WithGeodesicTorsion()
    {
        // Twisted cubic master in V with non-zero twist (u*v -> geodesic torsion) and non-zero curvature rate (v^3).
        var masterSurf = CreateGridSurface(3, 1, 4, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 16.0,
            zFunc: (u, v) => 1.5 * u * (1.0 - u) + 1.8 * (u - 0.5) * v - 3.5 * v * v + 2.2 * v * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 5, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: -16.0);

        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G3,
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 6,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(1, 1, 1.4, -0.4, 2.0),
                new CvOffsetEntry(2, 2, -1.2, 0.8, -3.0),
                new CvOffsetEntry(1, 3, 1.8, 0.5, 5.0)
            }
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4, $"G0={res.Diagnostics.Metrics.MaxPositionError:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05, $"G1={res.Diagnostics.Metrics.MaxTangentAngleDeg:F4} deg");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.01, $"G2 Alias={res.Diagnostics.Metrics.MaxCurvatureAliasError:F4}");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureRateError < 0.02, $"G3 Rate={res.Diagnostics.Metrics.MaxCurvatureRateError:F4}");
    }

    // -------------------------------------------------------------------------
    // 3. Free 3D Mode, Row 0 & OppositeEdgeLock Protection, Free Opposite Edge
    // -------------------------------------------------------------------------

    [Fact]
    public void CustomCv_Free3DCvDrag_AllowsNormalDisplacementAndReportsLiveDiagnostics()
    {
        var masterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 15.0);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 4, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: -15.0);

        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            CustomCvEnabled = true,
            CustomFree3DCvDrag = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(1, 1, 0.0, 0.0, 2.5),
                new CvOffsetEntry(2, 1, 0.0, 0.0, 2.5)
            }
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);

        // Row 0 stays strictly G0 locked, while Row 1 moves +2.5 along normal and diagnostics reflect broken G1.
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-6);
        double dZ = System.Math.Abs(res.CanonicalSolvedControlPoints![1, 1].Z - res.CanonicalBaseControlPoints![1, 1].Z);
        Assert.InRange(dZ, 2.499, 2.501);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg > 5.0,
            $"Expected live diagnostics to report broken G1 in Free 3D mode, got {res.Diagnostics.Metrics.MaxTangentAngleDeg:F2} deg");
    }

    [Fact]
    public void CustomCv_Row0AndOppositeEdgeLock_AreStrictlyProtected()
    {
        var masterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 15.0);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 5, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: -15.0); // nV = 6

        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            OppositeEdgeLock = 1, // locks rows 4 and 5
            CustomCvEnabled = true,
            CustomFree3DCvDrag = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 6,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(1, 0, 5.0, 5.0, 5.0), // Row 0 - forbidden
                new CvOffsetEntry(1, 3, 1.0, 0.5, 2.0), // Row 3 - editable free interior
                new CvOffsetEntry(1, 4, 5.0, 5.0, 5.0), // Row 4 - locked by OppositeEdgeLock=1
                new CvOffsetEntry(1, 5, 5.0, 5.0, 5.0)  // Row 5 - locked by OppositeEdgeLock=1
            }
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);

        // Row 0, Row 4, Row 5 must remain strictly identical to canonicalBaseCps.
        for (int i = 0; i < 4; i++)
        {
            Assert.True(Vec3.Distance(res.CanonicalSolvedControlPoints![i, 0], res.CanonicalBaseControlPoints![i, 0]) < 1e-12);
            Assert.True(Vec3.Distance(res.CanonicalSolvedControlPoints[i, 4], res.CanonicalBaseControlPoints[i, 4]) < 1e-12);
            Assert.True(Vec3.Distance(res.CanonicalSolvedControlPoints[i, 5], res.CanonicalBaseControlPoints[i, 5]) < 1e-12);
        }

        // Editable interior Row 3 moved by the requested 3D vector.
        double movedRow3 = Vec3.Distance(res.CanonicalSolvedControlPoints![1, 3], res.CanonicalBaseControlPoints![1, 3]);
        Assert.InRange(movedRow3, System.Math.Sqrt(1.0 + 0.25 + 4.0) - 1e-6, System.Math.Sqrt(1.0 + 0.25 + 4.0) + 1e-6);
    }

    [Fact]
    public void CustomCv_FreeOppositeEdge_Allows3DDragWhenOppositeEdgeLockOff()
    {
        var masterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 15.0,
            zFunc: (_, v) => -2.5 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 4, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: -15.0); // nV = 5

        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            OppositeEdgeLock = -1, // free opposite edge (row 4)
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(2, 4, 1.5, -0.5, 3.0)
            }
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);

        double oppMoved = Vec3.Distance(res.CanonicalSolvedControlPoints![2, 4], res.CanonicalBaseControlPoints![2, 4]);
        Assert.InRange(oppMoved, System.Math.Sqrt(2.25 + 0.25 + 9.0) - 1e-6, System.Math.Sqrt(2.25 + 0.25 + 9.0) + 1e-6);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-5);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.01);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.005);
    }

    // -------------------------------------------------------------------------
    // 4. Remapping (Explicit Control Elevation / Reduction / Multi-Span)
    // -------------------------------------------------------------------------

    [Fact]
    public void CustomCv_ExplicitControl_RemapsOffsetsOnElevationMultiSpanAndOppositeLock()
    {
        var oldOffsets = new[]
        {
            new CvOffsetEntry(1, 1, 2.0, 0.5, 0.0),
            new CvOffsetEntry(2, 2, 1.5, -0.5, 0.0),
            new CvOffsetEntry(2, 4, 0.0, 0.0, 3.0) // free opposite edge on 4x5 grid
        };

        // 1. Elevate 4x5 -> 7x6 single-span with free opposite edge: opposite edge offset must be preserved!
        var elevFree = AlignSolver.RemapCustomCvOffsets(
            oldOffsets, oldUCount: 4, oldVCount: 5,
            newUCount: 7, newVCount: 6,
            newAlongDeg: 6, newAlongSpans: 1,
            newCrossDeg: 5, newCrossSpans: 1,
            oppositeEdgeLock: -1);

        Assert.NotNull(elevFree);
        Assert.NotEmpty(elevFree!);
        Assert.DoesNotContain(elevFree, e => e.VIndex == 0);
        Assert.Contains(elevFree, e => e.VIndex == 5 && System.Math.Abs(e.DeltaNormal) > 0.5);

        // 2. Same remap with OppositeEdgeLock = 0: opposite edge row 5 must be strictly pinned to zero.
        var elevLocked = AlignSolver.RemapCustomCvOffsets(
            oldOffsets, oldUCount: 4, oldVCount: 5,
            newUCount: 7, newVCount: 6,
            newAlongDeg: 6, newAlongSpans: 1,
            newCrossDeg: 5, newCrossSpans: 1,
            oppositeEdgeLock: 0);

        Assert.NotNull(elevLocked);
        Assert.DoesNotContain(elevLocked!, e => e.VIndex == 0 || e.VIndex == 5);

        // 3. Auto-remap inside AlignSolver.Solve when Explicit Control changes to multi-span (Deg 3 x 3 spans).
        var masterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 15.0,
            zFunc: (_, v) => -2.0 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 4, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: -15.0);

        var pMultiSpan = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            ExplicitUDegree = 3,
            ExplicitUSpans = 3, // nU = 6
            ExplicitVDegree = 3,
            ExplicitVSpans = 3, // nV = 6
            CustomCvEnabled = true,
            CustomCvGridUCount = 4, // Old grid size triggers automatic remap inside Solve!
            CustomCvGridVCount = 5,
            CustomCvOffsets = oldOffsets
        };

        var res = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, pMultiSpan);
        Assert.True(res.Success);
        Assert.Equal(6, res.CanonicalSolvedControlPoints!.GetLength(0));
        Assert.Equal(6, res.CanonicalSolvedControlPoints.GetLength(1));
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4);
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.01);

        // Opposite edge (j = 5) still reflects the remapped +Z displacement.
        double maxOppDeltaZ = 0.0;
        for (int i = 0; i < 6; i++)
            maxOppDeltaZ = System.Math.Max(maxOppDeltaZ,
                System.Math.Abs(res.CanonicalSolvedControlPoints[i, 5].Z - res.CanonicalBaseControlPoints![i, 5].Z));
        Assert.True(maxOppDeltaZ > 0.5, $"Expected remapped opposite edge Z offset to persist, maxOppDeltaZ={maxOppDeltaZ:F4}");
    }

    // -------------------------------------------------------------------------
    // 5. SmoothCustomCvNet & Reset / Toggle Behavior
    // -------------------------------------------------------------------------

    [Fact]
    public void CustomCv_SmoothCustomCvNet_ReducesSpikeWhilePreservingG2Continuity()
    {
        var masterSurf = CreateGridSurface(4, 1, 3, 1, x0: 0.0, x1: 24.0, y0: 0.0, y1: 15.0,
            zFunc: (u, v) => 2.0 * System.Math.Sin(u * System.Math.PI) - 3.0 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(4, 1, 4, 1, x0: 0.0, x1: 24.0, y0: 0.0, y1: -15.0); // 5x5

        // Sharp single-CV spikes on Row 1, Row 2, and interior Row 3.
        var pSpiky = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            CustomCvEnabled = true,
            CustomCvGridUCount = 5,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(2, 1, 3.0, 0.0, 0.0),
                new CvOffsetEntry(2, 2, -2.5, 0.0, 0.0),
                new CvOffsetEntry(2, 3, 0.0, 0.0, 4.0)
            }
        };

        var spikyRes = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, pSpiky);
        Assert.True(spikyRes.Success);
        double spikeRow3Before = Vec3.Distance(
            spikyRes.CanonicalSolvedControlPoints![2, 3],
            spikyRes.CanonicalBaseControlPoints![2, 3]);

        var smoothedOffsets = AlignSolver.SmoothCustomCvNet(
            spikyRes.CanonicalBaseControlPoints,
            spikyRes.CanonicalSolvedControlPoints,
            master,
            pSpiky,
            spikyRes.CanonicalColumnMasterT,
            relaxFactor: 0.5);

        Assert.NotEmpty(smoothedOffsets);
        Assert.DoesNotContain(smoothedOffsets, e => e.VIndex == 0);

        var pSmoothed = pSpiky with { CustomCvOffsets = smoothedOffsets };
        var smoothRes = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, pSmoothed);
        Assert.True(smoothRes.Success);

        double spikeRow3After = Vec3.Distance(
            smoothRes.CanonicalSolvedControlPoints![2, 3],
            smoothRes.CanonicalBaseControlPoints![2, 3]);

        Assert.True(spikeRow3After < spikeRow3Before * 0.75,
            $"Expected SmoothCustomCvNet to attenuate interior spike: before={spikeRow3Before:F3}, after={spikeRow3After:F3}");
        Assert.True(smoothRes.Diagnostics!.Metrics.MaxPositionError < 1e-4);
        Assert.True(smoothRes.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(smoothRes.Diagnostics.Metrics.MaxCurvatureAliasError < 0.01);
    }

    [Fact]
    public void CustomCv_ResetRestoresExactBaseAndUncheckPreservesOffsets()
    {
        var masterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 15.0);
        var master = BuildMasterFromSurfaceV0(masterSurf);
        var slave = CreateGridSurface(3, 1, 4, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: -15.0);

        var offsets = new[] { new CvOffsetEntry(1, 3, 1.0, 0.5, 2.0) };
        var pEdited = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 5,
            CustomCvOffsets = offsets
        };

        // Turning off CustomCvEnabled (hiding CV gizmos) preserves sculpted CustomCvOffsets!
        var pHidden = pEdited with { CustomCvEnabled = false };
        var resEdited = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, pEdited);
        var resHidden = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, pHidden);
        Assert.True(resEdited.Success && resHidden.Success);
        Assert.True(Vec3.Distance(resEdited.CanonicalSolvedControlPoints![1, 3], resHidden.CanonicalSolvedControlPoints![1, 3]) < 1e-12);

        // Resetting CustomCvOffsets = null restores exact CanonicalBaseControlPoints.
        var pReset = pEdited with { CustomCvOffsets = null, CustomCvGridUCount = 0, CustomCvGridVCount = 0 };
        var resReset = AlignSolver.Solve(slave, SurfaceBoundarySide.SouthVMin, master, pReset);
        Assert.True(resReset.Success);
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 5; j++)
                Assert.True(Vec3.Distance(resReset.CanonicalSolvedControlPoints![i, j], resEdited.CanonicalBaseControlPoints![i, j]) < 1e-12);
    }

    // -------------------------------------------------------------------------
    // 6. Rational NURBS, Project / Trimmed, Partial, High-Degree & Non-South Side
    // -------------------------------------------------------------------------

    [Fact]
    public void CustomCv_RationalNurbs_PreservesG2WithNonUnitWeights()
    {
        var masterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 15.0,
            zFunc: (_, v) => -2.0 * v * v);
        var master = BuildMasterFromSurfaceV0(masterSurf, includeStrip: false);

        // Non-unit rational weights varying across both U and V!
        double[] rowWeights = { 1.0, 1.4, 0.85, 1.2, 1.0 };
        var rationalSlave = CreateGridSurface(3, 1, 4, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: -15.0,
            weightFunc: (i, j) => rowWeights[j] * (1.0 + 0.15 * (i == 1 || i == 2 ? 1.0 : 0.0)));

        var p = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            MakeNonRational = false,
            CustomCvEnabled = true,
            CustomCvGridUCount = 4,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(1, 1, 1.8, -0.5, 3.0),
                new CvOffsetEntry(2, 2, -1.2, 0.7, -2.0)
            }
        };

        var res = AlignSolver.Solve(rationalSlave, SurfaceBoundarySide.SouthVMin, master, p);
        Assert.True(res.Success);
        Assert.True(res.Surface!.IsRational);
        Assert.True(res.Diagnostics!.Metrics.MaxPositionError < 1e-4, $"G0={res.Diagnostics.Metrics.MaxPositionError:E3}");
        Assert.True(res.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05, $"G1={res.Diagnostics.Metrics.MaxTangentAngleDeg:F4} deg");
        Assert.True(res.Diagnostics.Metrics.MaxCurvatureAliasError < 0.01, $"G2 Alias={res.Diagnostics.Metrics.MaxCurvatureAliasError:F4}");
    }

    [Fact]
    public void CustomCv_ProjectModePartialHighDegreeAndEastSide_PreservesContinuity()
    {
        // (a) Project / Trimmed master (UntrimmedStrip == null), High-Degree (Deg 7 along U), Partial [0.15, 0.85].
        var masterSurf = CreateArchedCurvedSurface(
            4, 1, 3, 1,
            radius: 30.0,
            arcAngleDeg: 36.0,
            y0: 0.0,
            y1: 16.0,
            radialProfile: (_, v) => -2.5 * v * v);
        var trimmedMaster = BuildMasterFromSurfaceV0(masterSurf, includeStrip: false);
        var slaveDeg7 = CreateGridSurface(7, 1, 4, 1, x0: -8.0, x1: 8.0, y0: 0.0, y1: -16.0);

        var pProjectHighDeg = new AlignParameters
        {
            AlignmentType = SurfaceAlignmentType.Project,
            Continuity = ContinuityOrder.G2,
            ExplicitControl = true,
            Partial = true,
            PartialStart = 0.15,
            PartialEnd = 0.85,
            PositionInfluence = 0.0,
            CustomCvEnabled = true,
            CustomCvGridUCount = 8,
            CustomCvGridVCount = 5,
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(3, 1, 1.5, 0.4, 2.0),
                new CvOffsetEntry(4, 2, 1.2, -0.3, -2.0)
            }
        };

        var resProj = AlignSolver.Solve(slaveDeg7, SurfaceBoundarySide.SouthVMin, trimmedMaster, pProjectHighDeg);
        Assert.True(resProj.Success);
        Assert.True(resProj.Diagnostics!.Metrics.MaxPositionError < 1e-3, $"Project Deg7 G0={resProj.Diagnostics.Metrics.MaxPositionError:E3}");
        Assert.True(resProj.Diagnostics.Metrics.MaxTangentAngleDeg < 0.10, $"Project Deg7 G1={resProj.Diagnostics.Metrics.MaxTangentAngleDeg:F4} deg");
        Assert.True(resProj.Diagnostics.Metrics.MaxCurvatureAliasError < 0.02, $"Project Deg7 G2={resProj.Diagnostics.Metrics.MaxCurvatureAliasError:F4}");

        // (b) Non-South side (EastUMax: transposed U<->V and reversed cross direction) with Custom CV offsets.
        var slaveEast = CreateGridSurface(4, 1, 3, 1, x0: -15.0, x1: 0.0, y0: -10.0, y1: 10.0);
        var flatMasterSurf = CreateGridSurface(3, 1, 3, 1, x0: 0.0, x1: 20.0, y0: 0.0, y1: 15.0,
            zFunc: (_, v) => -2.0 * v * v);
        var flatMaster = BuildMasterFromSurfaceV0(flatMasterSurf);

        var pEast = new AlignParameters
        {
            Continuity = ContinuityOrder.G2,
            CustomCvEnabled = true,
            CustomCvGridUCount = 4, // canonical along = original V (4)
            CustomCvGridVCount = 5, // canonical cross = original U (5)
            CustomCvOffsets = new[]
            {
                new CvOffsetEntry(1, 1, 1.5, 0.4, 3.0),
                new CvOffsetEntry(2, 3, 0.0, 0.0, 2.5)
            }
        };

        var resEast = AlignSolver.Solve(slaveEast, SurfaceBoundarySide.EastUMax, flatMaster, pEast);
        Assert.True(resEast.Success);
        Assert.True(resEast.Diagnostics!.Metrics.MaxPositionError < 1e-4);
        Assert.True(resEast.Diagnostics.Metrics.MaxTangentAngleDeg < 0.05);
        Assert.True(resEast.Diagnostics.Metrics.MaxCurvatureAliasError < 0.01);

        // Verify canonical offset at [2, 3] propagated back to restored document surface (u = 5-1-3 = 1, v = 2).
        var resEastBase = AlignSolver.Solve(slaveEast, SurfaceBoundarySide.EastUMax, flatMaster,
            pEast with { CustomCvOffsets = null });
        double docMoved = Vec3.Distance(resEast.Surface!.ControlPoints[1, 2], resEastBase.Surface!.ControlPoints[1, 2]);
        Assert.InRange(docMoved, 2.49, 2.51);
    }
}
