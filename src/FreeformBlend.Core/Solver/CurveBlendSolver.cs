using System;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Solver;

/// <summary>
/// Single-span Bezier Freeform Curve Blend solver (Alias 2026 parity) supporting exact G0..G3
/// continuity, CurveFlow / Perpendicular / SurfaceFlow / Connect alignments, Form Factor and
/// independent Shape parameterization (including asymmetric continuities), and Planar Meusnier projection.
/// </summary>
public static class CurveBlendSolver
{
    private const double MinFormFactor = 0.1;
    private const double MaxFormFactor = 2.0;
    private const double MinLeadRatio = 0.20;
    private const double MaxLeadRatio = 5.00;
    private const double MinShape = 0.05;
    private const double MaxShape = 5.0;
    private const double MinMeusnierDenom = 0.15;

    internal readonly record struct ResolvedEndpointTarget(
        Vec3 Position,
        Vec3 Tangent,
        Vec3 Curvature,
        Vec3 CurvatureDerivPerp,
        bool IsSurfaceBound);

    /// <summary>
    /// Solves a single-span Bezier blend curve between two endpoint constraints.
    /// </summary>
    public static CurveBlendSolveResult Solve(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        CurveBlendParameters parameters)
    {
        ArgumentNullException.ThrowIfNull(side1);
        ArgumentNullException.ThrowIfNull(side2);
        ArgumentNullException.ThrowIfNull(parameters);

        if (!side1.Position.IsFinite)
            throw new ArgumentException("Side 1 position must be finite.", nameof(side1));
        if (!side2.Position.IsFinite)
            throw new ArgumentException("Side 2 position must be finite.", nameof(side2));

        int k1 = System.Math.Clamp((int)parameters.Side1Continuity, 0, 3);
        int k2 = System.Math.Clamp((int)parameters.Side2Continuity, 0, 3);
        int degree = System.Math.Max(1, k1 + k2 + 1);
        int cvCount = degree + 1;
        double[] knots = BSplineBasis.CreateClampedUniformKnots(degree, spans: 1);

        // Resolve unprojected 3D departure frames for both sides.
        var raw1 = ResolveEndpointTarget(side1, side2.Position, parameters.Side1Alignment);
        var raw2 = ResolveEndpointTarget(side2, side1.Position, parameters.Side2Alignment);

        // Effective targets may be adjusted by Planar constraint.
        var target1 = raw1;
        var target2 = raw2;
        bool planarGrazingWarning = false;
        Vec3? planarNormal = null;

        if (parameters.Planar)
        {
            Vec3 nPi = ComputePlanarNormal(side1, side2, raw1, raw2, k1, k2);
            planarNormal = nPi;

            if (k1 >= 1)
            {
                target1 = ProjectTargetOntoPlane(
                    side1, raw1, side2.Position, nPi, k1, ref planarGrazingWarning);
            }
            if (k2 >= 1)
            {
                target2 = ProjectTargetOntoPlane(
                    side2, raw2, side1.Position, nPi, k2, ref planarGrazingWarning);
            }
        }

        CurveBlendControlMode effectiveControl =
            (parameters.BlendControl == CurveBlendControlMode.FormFactor && k1 == k2 && k1 >= 1)
                ? CurveBlendControlMode.FormFactor
                : CurveBlendControlMode.Shape;

        Vec3[] controlPoints;
        double chordLen = Vec3.Distance(side1.Position, side2.Position);

        if ((k1 == 0 && k2 == 0) || chordLen <= 1e-9)
        {
            controlPoints = new Vec3[cvCount];
            for (int i = 0; i < cvCount; i++)
            {
                double u = cvCount > 1 ? (double)i / (cvCount - 1) : 0.0;
                controlPoints[i] = Vec3.Lerp(side1.Position, side2.Position, u);
            }
        }
        else
        {
            BSplineBasis.EvaluateStartDerivativeCoefficients(
                cvCount, degree, knots,
                out double b11, out double b21, out double b22,
                out _, out double b32, out double b33);

            controlPoints = SolveControlPoints(
                target1, k1, target2, k2,
                degree, cvCount, chordLen,
                effectiveControl, parameters,
                b11, b21, b22, b32, b33);
        }

        // Strict CV planarity guarantee: remove any floating-point normal drift.
        if (planarNormal.HasValue)
        {
            Vec3 nPi = planarNormal.Value;
            Vec3 origin = controlPoints[0];
            for (int i = 0; i < controlPoints.Length; i++)
            {
                double dist = Vec3.Dot(controlPoints[i] - origin, nPi);
                controlPoints[i] -= nPi * dist;
            }
        }

        var curve = new BSplineCurveData
        {
            Degree = degree,
            Knots = knots,
            ControlPoints = controlPoints
        };

        var metrics = CurveContinuityAnalyzer.Analyze(
            curve, side1, side2, parameters, raw1, raw2, target1, target2, planarNormal);

        return new CurveBlendSolveResult
        {
            Curve = curve,
            EffectiveDegree = degree,
            EffectiveBlendControl = effectiveControl,
            Side1DepartureTangent = target1.Tangent,
            Side2DepartureTangent = target2.Tangent,
            Metrics = metrics,
            PlanarGrazingWarning = planarGrazingWarning,
            PlanarNormal = planarNormal
        };
    }

    /// <summary>
    /// Resolves the 3D departure tangent, target curvature vector, and singularity-free 3D curvature
    /// derivative for one side according to its CurveAlignMode and FlipTangent flag.
    /// </summary>
    internal static ResolvedEndpointTarget ResolveEndpointTarget(
        CurveEndpointConstraint side,
        Vec3 otherPosition,
        CurveAlignMode alignment)
    {
        Vec3 chord = otherPosition - side.Position;
        Vec3 fallbackDir = chord.UnitizeOrDefault(
            Sanitize(side.CurveTangent).UnitizeOrDefault(Vec3.XAxis));

        // SurfaceFlow without a parent surface falls back to CurveFlow.
        CurveAlignMode effectiveAlign = (alignment == CurveAlignMode.SurfaceFlow && !side.HasSurface)
            ? CurveAlignMode.CurveFlow
            : alignment;

        switch (effectiveAlign)
        {
            case CurveAlignMode.CurveFlow:
            {
                Vec3 tCrv = Sanitize(side.CurveTangent).UnitizeOrDefault(fallbackDir);
                double dotChord = Vec3.Dot(tCrv, chord);
                double sigma = dotChord < -1e-12 ? -1.0 : 1.0;
                if (side.FlipTangent)
                    sigma = -sigma;

                Vec3 tan = tCrv * sigma;
                Vec3 curv = Sanitize(side.CurveCurvature).ProjectOntoPlane(tan);
                Vec3 deriv = (Sanitize(side.CurveCurvatureDerivPerp) * sigma).ProjectOntoPlane(tan);
                return new ResolvedEndpointTarget(side.Position, tan, curv, deriv, IsSurfaceBound: false);
            }

            case CurveAlignMode.Perpendicular:
            {
                if (side.HasSurface)
                {
                    var surf = side.Surface!;
                    Vec3 surfN = Sanitize(surf.SurfaceNormal).UnitizeOrDefault(Vec3.ZAxis);
                    Vec3 e2 = Sanitize(surf.OutwardCrossTangent).ProjectOntoPlane(surfN)
                        .UnitizeOrDefault(fallbackDir.ProjectOntoPlane(surfN).UnitizeOrDefault(Vec3.XAxis));
                    Vec3 tan = side.FlipTangent ? -e2 : e2;
                    double kn = surf.NormalCurvatureAlong(tan);
                    double dkn = surf.NormalCurvatureRateAlong(tan);
                    return new ResolvedEndpointTarget(
                        side.Position, tan, surfN * kn, surfN * dkn, IsSurfaceBound: true);
                }
                else
                {
                    Vec3 tCrv = Sanitize(side.CurveTangent).UnitizeOrDefault(fallbackDir);
                    Vec3 perp = chord.ProjectOntoPlane(tCrv);
                    if (!perp.TryUnitize(out Vec3 tan))
                        tan = BuildOrthogonalUnit(tCrv);
                    if (side.FlipTangent)
                        tan = -tan;
                    return new ResolvedEndpointTarget(side.Position, tan, Vec3.Zero, Vec3.Zero, IsSurfaceBound: false);
                }
            }

            case CurveAlignMode.SurfaceFlow:
            {
                var surf = side.Surface!;
                if (Sanitize(surf.IsoDirection).TryUnitize(out Vec3 isoDir))
                {
                    double sigma = side.FlipTangent ? -1.0 : 1.0;
                    Vec3 tan = isoDir * sigma;
                    Vec3 curv = Sanitize(surf.IsoCurvature).ProjectOntoPlane(tan);
                    Vec3 deriv = (Sanitize(surf.IsoCurvatureDerivPerp) * sigma).ProjectOntoPlane(tan);
                    return new ResolvedEndpointTarget(side.Position, tan, curv, deriv, IsSurfaceBound: false);
                }
                else
                {
                    // Graceful fallback to surface Perpendicular if IsoDirection was unpopulated.
                    Vec3 surfN = Sanitize(surf.SurfaceNormal).UnitizeOrDefault(Vec3.ZAxis);
                    Vec3 e2 = Sanitize(surf.OutwardCrossTangent).ProjectOntoPlane(surfN)
                        .UnitizeOrDefault(fallbackDir.ProjectOntoPlane(surfN).UnitizeOrDefault(Vec3.XAxis));
                    Vec3 tan = side.FlipTangent ? -e2 : e2;
                    double kn = surf.NormalCurvatureAlong(tan);
                    double dkn = surf.NormalCurvatureRateAlong(tan);
                    return new ResolvedEndpointTarget(
                        side.Position, tan, surfN * kn, surfN * dkn, IsSurfaceBound: true);
                }
            }

            case CurveAlignMode.Connect:
            {
                if (side.HasSurface)
                {
                    var surf = side.Surface!;
                    Vec3 surfN = Sanitize(surf.SurfaceNormal).UnitizeOrDefault(Vec3.ZAxis);
                    Vec3 proj = chord.ProjectOntoPlane(surfN);
                    Vec3 e2 = Sanitize(surf.OutwardCrossTangent).ProjectOntoPlane(surfN)
                        .UnitizeOrDefault(BuildOrthogonalUnit(surfN));
                    Vec3 tan = proj.TryUnitize(out var uProj) ? uProj : e2;
                    if (side.FlipTangent)
                        tan = -tan;
                    double kn = surf.NormalCurvatureAlong(tan);
                    double dkn = surf.NormalCurvatureRateAlong(tan);
                    return new ResolvedEndpointTarget(
                        side.Position, tan, surfN * kn, surfN * dkn, IsSurfaceBound: true);
                }
                else
                {
                    Vec3 tan = side.FlipTangent ? -fallbackDir : fallbackDir;
                    return new ResolvedEndpointTarget(side.Position, tan, Vec3.Zero, Vec3.Zero, IsSurfaceBound: false);
                }
            }

            default:
                return new ResolvedEndpointTarget(side.Position, fallbackDir, Vec3.Zero, Vec3.Zero, IsSurfaceBound: false);
        }
    }

    /// <summary>
    /// Computes the unit normal of target plane Pi for Planar mode.
    /// Normally anchored at Side 1 (P1, T1, P2); when Side1 == G0 and Side2 >= G1,
    /// anchored at (P1, P2, T2) so Side 2 retains exact planar G1/G2/G3 continuity.
    /// </summary>
    internal static Vec3 ComputePlanarNormal(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        ResolvedEndpointTarget raw1,
        ResolvedEndpointTarget raw2,
        int k1,
        int k2)
    {
        bool anchorSide2 = k1 == 0 && k2 >= 1;
        Vec3 primaryTan = anchorSide2 ? raw2.Tangent : raw1.Tangent;
        Vec3 otherTan = anchorSide2 ? raw1.Tangent : raw2.Tangent;
        CurveEndpointConstraint primarySide = anchorSide2 ? side2 : side1;
        ResolvedEndpointTarget primaryTarget = anchorSide2 ? raw2 : raw1;
        Vec3 chord = anchorSide2 ? (side1.Position - side2.Position) : (side2.Position - side1.Position);
        double chordLen = chord.Length;
        double tol = 1e-7 * System.Math.Max(chordLen, 1.0);

        // 1. Primary plane spanned by primary departure tangent and chord.
        Vec3 nRaw = Vec3.Cross(primaryTan, chord);
        if (nRaw.Length > tol && nRaw.TryUnitize(out var n1))
            return n1;

        // 2. Fallback: plane spanned by the two departure tangents.
        if (Vec3.Cross(primaryTan, otherTan).TryUnitize(out var n2, 1e-7))
            return n2;

        // 3. Fallback: primary surface normal section or curve osculating plane.
        if (primarySide.HasSurface)
        {
            Vec3 surfN = Sanitize(primarySide.Surface!.SurfaceNormal).UnitizeOrDefault(Vec3.ZAxis);
            if (Vec3.Cross(surfN, primaryTan).TryUnitize(out var n3, 1e-7))
                return n3;
        }
        if (primaryTarget.Curvature.LengthSquared > 1e-18 &&
            Vec3.Cross(primaryTan, primaryTarget.Curvature).TryUnitize(out var n4, 1e-7))
        {
            return n4;
        }

        // 4. Fallback: world Z (or X if parallel) orthogonalized to primaryTan.
        Vec3 refAxis = System.Math.Abs(Vec3.Dot(primaryTan, Vec3.ZAxis)) < 0.9 ? Vec3.ZAxis : Vec3.XAxis;
        if (Vec3.Cross(primaryTan, refAxis).TryUnitize(out var n5, 1e-9))
            return n5;

        return Vec3.ZAxis;
    }

    internal static ResolvedEndpointTarget ProjectTargetOntoPlane(
        CurveEndpointConstraint side,
        ResolvedEndpointTarget raw,
        Vec3 otherPos,
        Vec3 nPi,
        int continuity,
        ref bool grazingWarning)
    {
        Vec3 chordOnPlane = (otherPos - side.Position).ProjectOntoPlane(nPi);
        Vec3 fallbackTan = chordOnPlane.UnitizeOrDefault(BuildOrthogonalUnit(nPi));

        if (raw.IsSurfaceBound && side.HasSurface)
        {
            var surf = side.Surface!;
            Vec3 surfN = Sanitize(surf.SurfaceNormal).UnitizeOrDefault(Vec3.ZAxis);

            // Surface-bound departure tangent lies along intersection Pi intersect T_P S.
            Vec3 inter = Vec3.Cross(nPi, surfN);
            Vec3 tPi;
            if (inter.Length > 1e-6 && inter.TryUnitize(out var uInter))
            {
                double alignDot = Vec3.Dot(uInter, raw.Tangent);
                if (System.Math.Abs(alignDot) > 1e-9)
                    tPi = alignDot < 0.0 ? -uInter : uInter;
                else
                    tPi = Vec3.Dot(uInter, otherPos - side.Position) < 0.0 ? -uInter : uInter;
            }
            else
            {
                // Pi is parallel to the surface tangent plane.
                tPi = raw.Tangent.ProjectOntoPlane(nPi).UnitizeOrDefault(fallbackTan);
            }

            // In-plane unit normal e_Pi = n_Pi x T_Pi.
            Vec3 ePi = Vec3.Cross(nPi, tPi).UnitizeOrDefault(BuildOrthogonalUnit(tPi));
            double kn = surf.NormalCurvatureAlong(tPi);
            double rawDenom = Vec3.Dot(surfN, ePi);

            // Sign-preserving grazing clamp (prevents infinite curvature spike and sign inversion).
            double denom = rawDenom;
            if (System.Math.Abs(rawDenom) < MinMeusnierDenom)
            {
                grazingWarning = true;
                denom = rawDenom >= 0.0 ? MinMeusnierDenom : -MinMeusnierDenom;
            }

            Vec3 kappaVecPi = ePi * (kn / denom);
            Vec3 kappaDerivPi = Vec3.Zero;

            if (continuity >= 3)
            {
                double normalThird = surf.HasThirdOrderPartials
                    ? surf.EvaluateNormalThirdDerivative(tPi, kappaVecPi)
                    : surf.NormalCurvatureRateAlong(tPi);
                kappaDerivPi = ePi * (normalThird / denom);
            }

            return new ResolvedEndpointTarget(side.Position, tPi, kappaVecPi, kappaDerivPi, IsSurfaceBound: true);
        }
        else
        {
            // Curve-bound or SurfaceFlow: orthogonally project tangent, curvature, and rate onto Pi.
            Vec3 tPi = raw.Tangent.ProjectOntoPlane(nPi).UnitizeOrDefault(fallbackTan);
            Vec3 kappaPi = raw.Curvature.ProjectOntoPlane(nPi).ProjectOntoPlane(tPi);
            Vec3 derivPi = raw.CurvatureDerivPerp.ProjectOntoPlane(nPi).ProjectOntoPlane(tPi);
            return new ResolvedEndpointTarget(side.Position, tPi, kappaPi, derivPi, IsSurfaceBound: false);
        }
    }

    private static Vec3[] SolveControlPoints(
        ResolvedEndpointTarget t1, int k1,
        ResolvedEndpointTarget t2, int k2,
        int degree, int cvCount, double chordLen,
        CurveBlendControlMode effectiveControl,
        CurveBlendParameters parameters,
        double b11, double b21, double b22, double b32, double b33)
    {
        double[] hullWeights;
        double a1, a2;
        double lead = SanitizeScalar(parameters.LeadRatio, 1.0, MinLeadRatio, MaxLeadRatio);

        if (effectiveControl == CurveBlendControlMode.FormFactor)
        {
            double ff = SanitizeScalar(parameters.FormFactor, 1.0, MinFormFactor, MaxFormFactor);
            hullWeights = SingleSpanBlendSolver.ComputeFormFactorHullWeights(degree, ff, lead);
            double aSym = SolveBaselineArmLength(
                t1, k1, t2, k2, degree, chordLen, hullWeights, b11, b21, b22, b32, b33);
            a1 = aSym;
            a2 = aSym;
        }
        else
        {
            // Shape mode: uniform baseline weights w == 1 when LeadRatio == 1.0 (exact equivalence to FormFactor == 1.0
            // when symmetric), generalized cleanly via ComputeFormFactorHullWeights(degree, 1.0, lead) when LeadRatio != 1.0.
            if (System.Math.Abs(lead - 1.0) <= 1e-6)
            {
                hullWeights = new double[degree];
                for (int i = 0; i < degree; i++)
                    hullWeights[i] = 1.0;
            }
            else
            {
                hullWeights = SingleSpanBlendSolver.ComputeFormFactorHullWeights(degree, 1.0, lead);
            }

            double aBase = SolveBaselineArmLength(
                t1, k1, t2, k2, degree, chordLen, hullWeights, b11, b21, b22, b32, b33);

            double s1 = SanitizeScalar(parameters.Side1Shape, 1.0, MinShape, MaxShape);
            double s2 = (parameters.LockShapeControls && k1 >= 1 && k2 >= 1)
                ? s1
                : SanitizeScalar(parameters.Side2Shape, 1.0, MinShape, MaxShape);

            a1 = k1 >= 1 ? s1 * aBase : 0.0;
            a2 = k2 >= 1 ? s2 * aBase : 0.0;
        }

        ComputeSideControlPoints(
            t1, k1, a1, hullWeights, isSide2: false, degree,
            b11, b21, b22, b32, b33,
            out var p10, out var p11, out var p12, out var p13);

        ComputeSideControlPoints(
            t2, k2, a2, hullWeights, isSide2: true, degree,
            b11, b21, b22, b32, b33,
            out var p20, out var p21, out var p22, out var p23);

        // Disjoint CV partition: Side 1 owns [0 .. k1], Side 2 owns [degree - k2 .. degree].
        var cps = new Vec3[cvCount];
        cps[0] = p10;
        if (k1 >= 1) cps[1] = p11;
        if (k1 >= 2) cps[2] = p12;
        if (k1 >= 3) cps[3] = p13;

        cps[degree] = p20;
        if (k2 >= 1) cps[degree - 1] = p21;
        if (k2 >= 2) cps[degree - 2] = p22;
        if (k2 >= 3) cps[degree - 3] = p23;

        return cps;
    }

    private static double SolveBaselineArmLength(
        ResolvedEndpointTarget t1, int k1,
        ResolvedEndpointTarget t2, int k2,
        int degree, double chordLen,
        double[] hullWeights,
        double b11, double b21, double b22, double b32, double b33)
    {
        double gapWeight = 0.0;
        for (int k = k1; k < degree - k2; k++)
            gapWeight += hullWeights[k];
        gapWeight = System.Math.Max(gapWeight, 0.05);

        double armWeight1 = 0.0;
        for (int k = 0; k < k1; k++)
            armWeight1 += hullWeights[k];

        double armWeight2 = 0.0;
        for (int k = degree - k2; k < degree; k++)
            armWeight2 += hullWeights[k];

        SingleSpanBlendSolver.ComputeFormFactorConvergenceBounds(
            t2.Position - t1.Position, chordLen,
            t1.Tangent, armWeight1,
            t2.Tangent, armWeight2,
            gapWeight,
            out double nominalA, out _, out double wConv, out double aSafeCap, out double aFlat);

        if (wConv <= 0.0)
            return nominalA;

        bool isFlat1 = k1 < 2 || (t1.Curvature.LengthSquared < 1e-18 && (k1 < 3 || t1.CurvatureDerivPerp.LengthSquared < 1e-18));
        bool isFlat2 = k2 < 2 || (t2.Curvature.LengthSquared < 1e-18 && (k2 < 3 || t2.CurvatureDerivPerp.LengthSquared < 1e-18));

        double aConv;
        if (isFlat1 && isFlat2)
        {
            aConv = aFlat;
        }
        else
        {
            double EvalInnerDist(double a)
            {
                ComputeSideControlPoints(
                    t1, k1, a, hullWeights, isSide2: false, degree,
                    b11, b21, b22, b32, b33,
                    out var q10, out var q11, out var q12, out var q13);
                ComputeSideControlPoints(
                    t2, k2, a, hullWeights, isSide2: true, degree,
                    b11, b21, b22, b32, b33,
                    out var q20, out var q21, out var q22, out var q23);

                Vec3 inner1 = k1 switch { 0 => q10, 1 => q11, 2 => q12, _ => q13 };
                Vec3 inner2 = k2 switch { 0 => q20, 1 => q21, 2 => q22, _ => q23 };
                return Vec3.Distance(inner2, inner1);
            }

            aConv = SingleSpanBlendSolver.SolveMonotoneSkewCompensatedRoot(
                EvalInnerDist, aSafeCap, gapWeight, 1e-11 * chordLen);
            if (aConv <= 1e-12 * chordLen || !double.IsFinite(aConv))
                aConv = nominalA;
        }

        double result = (1.0 - wConv) * nominalA + wConv * aConv;
        return (result > 1e-12 * chordLen && double.IsFinite(result)) ? result : nominalA;
    }

    private static void ComputeSideControlPoints(
        ResolvedEndpointTarget target,
        int continuity,
        double a,
        double[] hullWeights,
        bool isSide2,
        int hullCount,
        double b11, double b21, double b22, double b32, double b33,
        out Vec3 q0, out Vec3 q1, out Vec3 q2, out Vec3 q3)
    {
        q0 = target.Position;
        q1 = q0;
        q2 = q0;
        q3 = q0;

        if (continuity < 1 || a <= 0.0 || !double.IsFinite(a))
            return;

        double w0 = isSide2 ? hullWeights[hullCount - 1] : hullWeights[0];
        double w1 = hullCount > 1 ? (isSide2 ? hullWeights[hullCount - 2] : hullWeights[1]) : 1.0;
        double w2 = hullCount > 2 ? (isSide2 ? hullWeights[hullCount - 3] : hullWeights[2]) : 1.0;

        double alpha = w0 * a;
        q1 = q0 + target.Tangent * alpha;

        if (continuity < 2 || System.Math.Abs(b22) < 1e-12)
            return;

        double v = System.Math.Abs(b11) * alpha;
        Vec3 h2 = target.Curvature * ((v * v) / b22);

        double targetHull1 = w1 * a;
        double step12Sq = targetHull1 * targetHull1 - h2.LengthSquared;
        double tanStep12 = System.Math.Sqrt(System.Math.Max(step12Sq, 0.25 * targetHull1 * targetHull1));
        double beta = alpha + tanStep12;
        q2 = q0 + target.Tangent * beta + h2;

        if (continuity < 3 || System.Math.Abs(b33) < 1e-12)
            return;

        double vPrime = b21 * alpha + b22 * beta;
        Vec3 h3 = (target.CurvatureDerivPerp * (v * v * v) + target.Curvature * (3.0 * v * vPrime) - h2 * b32) / b33;

        double targetHull2 = w2 * a;
        double dh23Sq = (h3 - h2).LengthSquared;
        double step23Sq = targetHull2 * targetHull2 - dh23Sq;
        double tanStep23 = System.Math.Sqrt(System.Math.Max(step23Sq, 0.25 * targetHull2 * targetHull2));
        double gamma = beta + tanStep23;
        q3 = q0 + target.Tangent * gamma + h3;
    }

    private static double SanitizeScalar(double value, double fallback, double min, double max)
    {
        if (!double.IsFinite(value))
            return fallback;
        return System.Math.Clamp(value, min, max);
    }

    private static Vec3 Sanitize(Vec3 v) => v.IsFinite ? v : Vec3.Zero;

    private static Vec3 BuildOrthogonalUnit(Vec3 unitDir)
    {
        Vec3 axis = System.Math.Abs(Vec3.Dot(unitDir, Vec3.ZAxis)) < 0.9 ? Vec3.ZAxis : Vec3.XAxis;
        return Vec3.Cross(unitDir, axis).UnitizeOrDefault(Vec3.YAxis);
    }
}
