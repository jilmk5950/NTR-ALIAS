using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Pure-C# NURBS Curve Align solver supporting Curve-to-Curve and Curve-to-Surface (UV and silhouette-preserving Vector)
/// G0 / G1 / G2 / G3 continuity, fixed-weight rational NURBS quotient-rule inversion, signed G1/G2/G3 scales,
/// AutoScale G2/G3, Alias Blending (Extra CVs + Blend Factor), Opposite End Lock, and Explicit Control.
/// </summary>
public static class CurveAlignSolver
{
    private const double MinG1ScaleMagnitude = 0.02;
    private const double MinArmLengthFloor = 1e-4;
    private const double MinSilhouetteCrossLen = 0.05;
    private const double MinMeusnierDenom = 0.15;

    /// <summary>
    /// Solves curve endpoint alignment on <paramref name="input"/> (at Start when <paramref name="alignAtEnd"/> is false,
    /// or at End when true) against <paramref name="master"/>.
    /// </summary>
    public static CurveAlignSolveResult Solve(
        BSplineCurveData input,
        bool alignAtEnd,
        CurveAlignMasterTarget master,
        CurveAlignParameters parameters)
    {
        if (input is null)
            return Fail("Input curve cannot be null.");
        if (master is null)
            return Fail("Master target cannot be null.");
        if (parameters is null)
            return Fail("Curve align parameters cannot be null.");

        if (!ValidateInputCurve(input, out string? validationErr))
            return Fail(validationErr!);

        var warnings = new List<string>();

        // Step 0: Canonicalize input curve onto [0, 1] with aligned endpoint at t = 0.
        BSplineCurveData canonical = ToCanonical(input, alignAtEnd, out double origMin, out double origMax);
        if (parameters.MakeNonRational && canonical.IsRational)
        {
            canonical = new BSplineCurveData
            {
                Degree = canonical.Degree,
                Knots = (double[])canonical.Knots.Clone(),
                ControlPoints = (Vec3[])canonical.ControlPoints.Clone(),
                Weights = null
            };
        }

        double curvePolyLen = ComputeControlPolygonLength(canonical);
        if (curvePolyLen <= 1e-8)
            return Fail("Input curve is degenerate (zero length).");

        int requestedK = (int)parameters.Continuity;
        int oppLockCount = System.Math.Max(0, parameters.OppositeEndLock + 1);

        // Step 1: Structure adjustment (Explicit Control rebuild vs Auto lossless degree elevation).
        if (parameters.ExplicitControl)
        {
            int targetDeg = parameters.ExplicitDegree.HasValue
                ? System.Math.Clamp(parameters.ExplicitDegree.Value, 1, 11)
                : canonical.Degree;
            int targetSpans = parameters.ExplicitSpans.HasValue
                ? System.Math.Max(1, parameters.ExplicitSpans.Value)
                : canonical.Spans;

            if (targetDeg != canonical.Degree || targetSpans != canonical.Spans)
                canonical = BSplineBasis.RebuildCurveExplicit(canonical, targetDeg, targetSpans);
        }
        else
        {
            // Elevate low-degree curves (e.g., multi-span degree-1 polylines or degree-2 arcs) so the requested
            // continuity order is mathematically representable even when Count already exceeds requiredCvs.
            if (canonical.Degree < requestedK)
            {
                int targetDeg = System.Math.Min(11, requestedK);
                BSplineBasis.ElevateCurveDegree(
                    canonical.ControlPoints, canonical.Weights, canonical.Degree, canonical.Knots, targetDeg,
                    out var elevPts, out var elevWts, out var elevKnots);
                canonical = new BSplineCurveData
                {
                    Degree = targetDeg,
                    Knots = elevKnots,
                    ControlPoints = elevPts,
                    Weights = elevWts
                };
            }

            int requiredCvs = (requestedK + 1) + oppLockCount;
            if (canonical.Count < requiredCvs)
                canonical = EnsureControlPointCount(canonical, requiredCvs);
        }

        int n = canonical.Count;
        int p = canonical.Degree;
        bool isRational = canonical.IsRational;
        double[]? weights = canonical.Weights;

        int effectiveK = ResolveEffectiveContinuity(requestedK, n, p, oppLockCount, warnings, out int effectiveOppLock);
        var baseArms = ComputeBaseArmLengths(canonical);

        // Evaluate input's original departure tangent at t = 0 before modifying CVs.
        BSplineBasis.EvaluateCurveRational(canonical, 0.0, out _, out Vec3 origD1, out _, out _);
        Vec3 inputApproachDir = origD1.UnitizeOrDefault(
            (n >= 2 ? (canonical.ControlPoints[1] - canonical.ControlPoints[0]) : Vec3.XAxis).UnitizeOrDefault(Vec3.XAxis));

        // Step 2: Resolve target differential frame (Curve-to-Curve vs Curve-to-Surface UV / Vector).
        bool useSurfaceMode = master.HasSurface && master.Kind != CurveAlignMasterKind.Curve;

        Vec3 refAxis;
        Vec3 normalAxis;
        Vec3 targetCurvVec;
        Vec3 targetCurvDerivPerp;
        bool isSilhouetteVectorMode = false;
        Vec3 silhouettePlaneNormal = Vec3.Zero;
        Vec3 silhouetteBinormal = Vec3.Zero;

        if (useSurfaceMode && master.SurfaceFrame is not null)
        {
            ResolveSurfaceTargetFrame(
                master.SurfaceFrame,
                inputApproachDir,
                master.ResolvedProjectionVector,
                parameters,
                warnings,
                out refAxis,
                out normalAxis,
                out targetCurvVec,
                out targetCurvDerivPerp,
                out isSilhouetteVectorMode,
                out silhouettePlaneNormal,
                out silhouetteBinormal);
        }
        else
        {
            ResolveCurveTargetFrame(
                master,
                inputApproachDir,
                parameters,
                out refAxis,
                out normalAxis,
                out targetCurvVec,
                out targetCurvDerivPerp);
        }

        // Step 3: Exact closed-form rational / non-rational CV inversion at t = 0.
        var origCps = (Vec3[])canonical.ControlPoints.Clone();
        var newCps = (Vec3[])canonical.ControlPoints.Clone();

        BSplineBasis.EvaluateStartDerivativeCoefficients(
            n, p, canonical.Knots,
            out double c11, out double c21, out double c22,
            out double c31, out double c32, out double c33);

        double w0 = isRational ? weights![0] : 1.0;
        double w1 = (isRational && n >= 2) ? weights![1] : 1.0;
        double w2 = (isRational && n >= 3) ? weights![2] : 1.0;
        double w3 = (isRational && n >= 4) ? weights![3] : 1.0;

        double w1Prime = isRational ? c11 * (w1 - w0) : 0.0;
        double w2DoublePrime = isRational ? c21 * (w1 - w0) + c22 * (w2 - w0) : 0.0;

        // CV 0 (G0 Position)
        if (!parameters.LockPositionCv)
            newCps[0] = master.Position;

        double s1 = GuardG1Scale(parameters.TangentScale);
        double s2 = double.IsFinite(parameters.CurvatureScale) ? parameters.CurvatureScale : 1.0;
        double s3 = double.IsFinite(parameters.G3Scale) ? parameters.G3Scale : 1.0;

        double absS1 = System.Math.Abs(s1);
        double s1Sign = s1 >= 0.0 ? 1.0 : -1.0;
        double effS2 = s2 * (parameters.EffectiveAutoScaleG2 ? absS1 : 1.0);
        double effS3 = s3 * (parameters.EffectiveAutoScaleG3
            ? absS1 * System.Math.Abs(s2)
            : (parameters.EffectiveAutoScaleG2 ? absS1 : 1.0));

        Vec3 solvedD1 = Vec3.Zero;
        Vec3 solvedD2 = Vec3.Zero;

        // CV 1 (G1 Tangent)
        if (effectiveK >= 1 && c11 > 1e-12)
        {
            double baseSpeed = c11 * (w1 / w0) * baseArms.Arm01;
            solvedD1 = refAxis * (baseSpeed * s1);
            newCps[1] = newCps[0] + solvedD1 * (w0 / (c11 * w1));
        }
        else if (n >= 2)
        {
            solvedD1 = (newCps[1] - newCps[0]) * (c11 * w1 / w0);
        }

        // CV 2 (G2 Curvature)
        if (effectiveK >= 2 && c22 > 1e-12)
        {
            double speed = solvedD1.Length;
            double speedSq = speed * speed;
            Vec3 d2Perp = targetCurvVec * speedSq;

            // Desired tangential position of CV 2 relative to CV 1 along fixed outward refAxis.
            Vec3 p2TanTarget = newCps[1] + refAxis * (baseArms.Arm12 * effS2);
            double d2Parallel =
                c21 * (w1 / w0) * Vec3.Dot(newCps[1] - newCps[0], refAxis)
                + c22 * (w2 / w0) * Vec3.Dot(p2TanTarget - newCps[0], refAxis)
                - (2.0 * w1Prime / w0) * Vec3.Dot(solvedD1, refAxis);

            solvedD2 = refAxis * d2Parallel + d2Perp;
            newCps[2] = newCps[0] + (solvedD2 + solvedD1 * (2.0 * w1Prime / w0) - (newCps[1] - newCps[0]) * (c21 * w1 / w0)) * (w0 / (c22 * w2));
        }
        else if (n >= 3)
        {
            solvedD2 = (newCps[1] - newCps[0]) * (c21 * w1 / w0)
                + (newCps[2] - newCps[0]) * (c22 * w2 / w0)
                - solvedD1 * (2.0 * w1Prime / w0);
        }

        // CV 3 (G3 Curvature Rate / Torsion)
        if (effectiveK >= 3 && c33 > 1e-12)
        {
            double speed = solvedD1.Length;
            double speedSq = speed * speed;
            double speedCube = speedSq * speed;
            Vec3 tHat = refAxis * s1Sign;

            Vec3 derivPerpForSignedDir;
            if (isSilhouetteVectorMode && master.SurfaceFrame is not null)
            {
                // Exact 3rd-order normal derivative along the planar silhouette section curve (Pi_sil intersect S).
                double rn = master.SurfaceFrame.EvaluateNormalThirdDerivative(tHat, targetCurvVec);
                double denom = Vec3.Dot(silhouetteBinormal, normalAxis);
                if (System.Math.Abs(denom) < MinMeusnierDenom)
                    denom = denom < 0.0 ? -MinMeusnierDenom : MinMeusnierDenom;
                derivPerpForSignedDir = silhouetteBinormal * (rn / denom);
            }
            else
            {
                // Odd-order derivative flips sign when departure tangent reverses (s1 < 0).
                derivPerpForSignedDir = targetCurvDerivPerp * s1Sign;
            }

            Vec3 d2Perp = solvedD2.ProjectOntoPlane(refAxis);
            double d1DotD2 = Vec3.Dot(solvedD1, solvedD2);
            Vec3 d3Perp = derivPerpForSignedDir * speedCube + d2Perp * (3.0 * d1DotD2 / System.Math.Max(speedSq, 1e-14));

            Vec3 p3TanTarget = newCps[2] + refAxis * (baseArms.Arm23 * effS3);
            double d3Parallel =
                c31 * (w1 / w0) * Vec3.Dot(newCps[1] - newCps[0], refAxis)
                + c32 * (w2 / w0) * Vec3.Dot(newCps[2] - newCps[0], refAxis)
                + c33 * (w3 / w0) * Vec3.Dot(p3TanTarget - newCps[0], refAxis)
                - (3.0 * w1Prime / w0) * Vec3.Dot(solvedD2, refAxis)
                - (3.0 * w2DoublePrime / w0) * Vec3.Dot(solvedD1, refAxis);

            Vec3 solvedD3 = refAxis * d3Parallel + d3Perp;
            newCps[3] = newCps[0] + (solvedD3
                + solvedD2 * (3.0 * w1Prime / w0)
                + solvedD1 * (3.0 * w2DoublePrime / w0)
                - (newCps[1] - newCps[0]) * (c31 * w1 / w0)
                - (newCps[2] - newCps[0]) * (c32 * w2 / w0)) * (w0 / (c33 * w3));
        }

        // Step 4: Smooth interior blending across ExtraCvs honoring OppositeEndLock.
        ApplyInteriorBlending(newCps, origCps, n, p, canonical.Knots, effectiveK, effectiveOppLock, parameters);

        var solvedCanonical = new BSplineCurveData
        {
            Degree = p,
            Knots = (double[])canonical.Knots.Clone(),
            ControlPoints = newCps,
            Weights = weights != null ? (double[])weights.Clone() : null
        };

        if (!AreAllControlPointsFinite(solvedCanonical))
            return Fail("Curve align solver produced non-finite control points.");

        // Step 5: Diagnostics evaluation at canonical t = 0.
        bool allowReversedTangent = parameters.TangentScale < 0.0;
        var diagnostics = EvaluateDiagnostics(
            solvedCanonical,
            master,
            refAxis,
            normalAxis,
            targetCurvVec,
            targetCurvDerivPerp,
            useSurfaceMode,
            isSilhouetteVectorMode,
            allowReversedTangent);

        // Step 6: Restore original Start/End direction and original knot domain.
        var restored = FromCanonical(solvedCanonical, alignAtEnd, origMin, origMax);

        return new CurveAlignSolveResult
        {
            Success = true,
            Curve = restored,
            Diagnostics = diagnostics,
            BaseArmLengths = baseArms,
            ResolvedReferenceAxis = refAxis,
            ResolvedNormalAxis = normalAxis,
            EffectiveDegree = restored.Degree,
            EffectiveSpans = restored.Spans,
            Warnings = warnings
        };
    }

    // -------------------------------------------------------------------------
    // Target Frame Resolution (Curve-to-Curve vs Curve-to-Surface UV / Vector)
    // -------------------------------------------------------------------------

    private static void ResolveCurveTargetFrame(
        CurveAlignMasterTarget master,
        Vec3 inputApproachDir,
        CurveAlignParameters parameters,
        out Vec3 refAxis,
        out Vec3 normalAxis,
        out Vec3 curvVec,
        out Vec3 curvDerivPerp)
    {
        Vec3 rawTan = master.CurveTangent.UnitizeOrDefault(inputApproachDir);
        double flipSign = parameters.FlipMasterDirection ? -1.0 : 1.0;
        refAxis = rawTan * flipSign;
        curvVec = master.CurveCurvature.ProjectOntoPlane(refAxis);
        // Odd derivative flips sign when master tangent is flipped.
        curvDerivPerp = master.CurveCurvatureDerivPerp.ProjectOntoPlane(refAxis) * flipSign;

        if (master.SurfaceFrame is not null)
        {
            normalAxis = master.SurfaceFrame.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        }
        else if (curvVec.TryUnitize(out var kHat))
        {
            normalAxis = kHat;
        }
        else
        {
            Vec3 fallback = System.Math.Abs(Vec3.Dot(refAxis, Vec3.ZAxis)) < 0.9 ? Vec3.ZAxis : Vec3.XAxis;
            normalAxis = Vec3.Cross(refAxis, fallback).UnitizeOrDefault(Vec3.ZAxis);
        }
    }

    private static void ResolveSurfaceTargetFrame(
        SurfaceDifferentialFrame sf,
        Vec3 inputApproachDir,
        Vec3? resolvedProjectionVector,
        CurveAlignParameters parameters,
        List<string> warnings,
        out Vec3 refAxis,
        out Vec3 normalAxis,
        out Vec3 curvVec,
        out Vec3 curvDerivPerp,
        out bool isSilhouetteVectorMode,
        out Vec3 silhouettePlaneNormal,
        out Vec3 silhouetteBinormal)
    {
        normalAxis = sf.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        isSilhouetteVectorMode = false;
        silhouettePlaneNormal = Vec3.Zero;
        silhouetteBinormal = Vec3.Zero;

        double flipSign = parameters.FlipMasterDirection ? -1.0 : 1.0;

        if (parameters.SurfaceAlignMode == CurveSurfaceAlignMode.Vector)
        {
            bool hasProjDir = false;
            Vec3 projDir = Vec3.Zero;

            if (parameters.VectorSpec.Mode == AlignVectorMode.Normal)
            {
                projDir = normalAxis;
                hasProjDir = true;
            }
            else if (resolvedProjectionVector.HasValue && resolvedProjectionVector.Value.TryUnitize(out projDir))
            {
                hasProjDir = true;
            }
            else if (parameters.VectorSpec.Mode == AlignVectorMode.Picked)
            {
                warnings.Add("No picked vector set yet; click Pick... to choose a direction.");
            }

            if (hasProjDir)
            {
                Vec3 silCross = Vec3.Cross(projDir, inputApproachDir);
                if (silCross.Length < MinSilhouetteCrossLen)
                {
                    warnings.Add(parameters.VectorSpec.Mode == AlignVectorMode.Normal
                        ? "Input curve approach is nearly perpendicular to the surface; falling back to tangent-plane projection."
                        : "Projection vector is nearly parallel to the input curve tangent; falling back to tangent-plane projection.");
                }
                else
                {
                    Vec3 nSil = silCross.UnitizeOrDefault(Vec3.ZAxis);
                    Vec3 tIntersect = Vec3.Cross(normalAxis, nSil);
                    if (tIntersect.Length < MinSilhouetteCrossLen)
                    {
                        warnings.Add("Projection vector is nearly parallel to the surface normal or tangent plane; falling back to tangent-plane projection.");
                    }
                    else
                    {
                        Vec3 tRef = tIntersect.UnitizeOrDefault(sf.OutwardCrossTangent);
                        if (Vec3.Dot(tRef, inputApproachDir) < 0.0)
                            tRef = -tRef;
                        tRef *= flipSign;

                        Vec3 bSil = Vec3.Cross(nSil, tRef).UnitizeOrDefault(normalAxis);
                        double meusnierDenom = Vec3.Dot(bSil, normalAxis);
                        if (System.Math.Abs(meusnierDenom) < MinMeusnierDenom)
                        {
                            warnings.Add("Silhouette plane is nearly grazing the surface tangent plane; curvature denominator clamped for stability.");
                            meusnierDenom = meusnierDenom < 0.0 ? -MinMeusnierDenom : MinMeusnierDenom;
                        }

                        double kappaN = sf.NormalCurvatureAlong(tRef);
                        Vec3 kTarget = bSil * (kappaN / meusnierDenom);
                        double rateN = sf.EvaluateNormalThirdDerivative(tRef, kTarget);

                        refAxis = tRef;
                        curvVec = kTarget;
                        curvDerivPerp = bSil * (rateN / meusnierDenom);
                        isSilhouetteVectorMode = true;
                        silhouettePlaneNormal = nSil;
                        silhouetteBinormal = bSil;
                        return;
                    }
                }
            }
        }

        // UV Mode (or safe fallback when Vector mode was degenerate):
        bool hasU = sf.Su.TryUnitize(out var uHat);
        bool hasV = sf.Sv.TryUnitize(out var vHat);

        if (sf.HasThirdOrderPartials && (hasU || hasV))
        {
            bool chooseU = parameters.SurfaceUvDirection switch
            {
                CurveSurfaceUvDirection.U => hasU,
                CurveSurfaceUvDirection.V => !hasV,
                _ => hasU && (!hasV || System.Math.Abs(Vec3.Dot(uHat, inputApproachDir)) >= System.Math.Abs(Vec3.Dot(vHat, inputApproachDir)))
            };

            Vec3 d1 = chooseU ? sf.Su : sf.Sv;
            Vec3 d2 = chooseU ? sf.Suu : sf.Svv;
            Vec3 d3 = chooseU ? sf.Suuu : sf.Svvv;
            Vec3 hat = chooseU ? uHat : vHat;

            double sign = Vec3.Dot(hat, inputApproachDir) < 0.0 ? -1.0 : 1.0;
            sign *= flipSign;

            CurveEndpointConstraint.ComputeCurveDifferential(
                d1 * sign, d2, d3 * sign,
                out refAxis, out curvVec, out curvDerivPerp);
            return;
        }

        // Fallback when 3rd-order partials are unavailable: project input approach into tangent plane.
        Vec3 projTan = inputApproachDir.ProjectOntoPlane(normalAxis);
        if (!projTan.TryUnitize(out refAxis))
            refAxis = sf.OutwardCrossTangent.UnitizeOrDefault(Vec3.XAxis);
        refAxis *= flipSign;

        double kn = sf.NormalCurvatureAlong(refAxis);
        double rnFallback = sf.NormalCurvatureRateAlong(refAxis);
        curvVec = normalAxis * kn;
        curvDerivPerp = normalAxis * rnFallback;
    }

    // -------------------------------------------------------------------------
    // Diagnostics
    // -------------------------------------------------------------------------

    private static CurveAlignDiagnostics EvaluateDiagnostics(
        BSplineCurveData canonicalCurve,
        CurveAlignMasterTarget master,
        Vec3 refAxis,
        Vec3 normalAxis,
        Vec3 targetCurvVec,
        Vec3 targetCurvDerivPerp,
        bool isSurfaceMode,
        bool isSilhouetteVectorMode,
        bool allowReversedTangent)
    {
        BSplineBasis.EvaluateCurveRational(canonicalCurve, 0.0, out Vec3 p, out Vec3 d1, out Vec3 d2, out Vec3 d3);
        double posErr = Vec3.Distance(p, master.Position);

        CurveEndpointConstraint.ComputeCurveDifferential(d1, d2, d3, out Vec3 tEval, out Vec3 kEval, out Vec3 kDerivEval);

        double tanAngleDeg = 0.0;
        bool isReversed = false;
        if (tEval.LengthSquared > 0.5)
        {
            isReversed = Vec3.Dot(tEval, refAxis) < 0.0;
            if (isSurfaceMode && master.SurfaceFrame is not null)
            {
                if (isSilhouetteVectorMode)
                {
                    Vec3 cmpAxis = (isReversed && allowReversedTangent) ? -refAxis : refAxis;
                    tanAngleDeg = Vec3.AngleDegrees(tEval, cmpAxis);
                }
                else
                {
                    // Surface tangent-plane angle + alignment with target axis.
                    Vec3 cmpAxis = (isReversed && allowReversedTangent) ? -refAxis : refAxis;
                    double axisAngle = Vec3.AngleDegrees(tEval, cmpAxis);
                    double sinElev = System.Math.Clamp(System.Math.Abs(Vec3.Dot(tEval, normalAxis)), 0.0, 1.0);
                    double planeAngle = System.Math.Asin(sinElev) * (180.0 / System.Math.PI);
                    tanAngleDeg = System.Math.Max(axisAngle, planeAngle);
                }
            }
            else
            {
                Vec3 cmpAxis = (isReversed && allowReversedTangent) ? -refAxis : refAxis;
                tanAngleDeg = Vec3.AngleDegrees(tEval, cmpAxis);
            }
        }

        double curvAbsErr, curvRelErr, curvAliasErr, rateErr;
        if (isSurfaceMode && master.SurfaceFrame is not null)
        {
            double kSlaveN = Vec3.Dot(kEval, normalAxis);
            double kMasterN = master.SurfaceFrame.NormalCurvatureAlong(tEval.LengthSquared > 0.5 ? tEval : refAxis);

            curvAbsErr = System.Math.Abs(kSlaveN - kMasterN);
            curvRelErr = curvAbsErr / System.Math.Max(System.Math.Abs(kMasterN), 1e-4);
            double sumMag = System.Math.Abs(kSlaveN) + System.Math.Abs(kMasterN);
            curvAliasErr = sumMag > 1e-6 ? System.Math.Clamp(curvAbsErr / sumMag, 0.0, 1.0) : 0.0;

            double rateSlaveN = Vec3.Dot(kDerivEval, normalAxis);
            double rateMasterN = master.SurfaceFrame.EvaluateNormalThirdDerivative(
                tEval.LengthSquared > 0.5 ? tEval : refAxis,
                kEval);
            rateErr = System.Math.Abs(rateSlaveN - rateMasterN);
        }
        else
        {
            curvAbsErr = Vec3.Distance(kEval, targetCurvVec);
            double masterMag = targetCurvVec.Length;
            double slaveMag = kEval.Length;
            curvRelErr = curvAbsErr / System.Math.Max(masterMag, 1e-4);
            double sumMag = slaveMag + masterMag;
            curvAliasErr = sumMag > 1e-6 ? System.Math.Clamp(curvAbsErr / sumMag, 0.0, 1.0) : 0.0;

            double dirSign = isReversed ? -1.0 : 1.0;
            rateErr = Vec3.Distance(kDerivEval, targetCurvDerivPerp * dirSign);
        }

        return new CurveAlignDiagnostics
        {
            PositionError = posErr,
            TangentAngleDeg = tanAngleDeg,
            CurvatureAbsoluteError = curvAbsErr,
            CurvatureRelativeError = curvRelErr,
            CurvatureAliasError = curvAliasErr,
            CurvatureRateError = rateErr,
            EvaluatedPosition = p,
            MasterPosition = master.Position,
            ReferenceAxis = refAxis,
            SurfaceNormal = normalAxis,
            IsSurfaceTarget = isSurfaceMode
        };
    }

    // -------------------------------------------------------------------------
    // Canonicalization, Blending & Safeguards
    // -------------------------------------------------------------------------

    private static BSplineCurveData ToCanonical(
        BSplineCurveData input,
        bool alignAtEnd,
        out double origMin,
        out double origMax)
    {
        double[] normKnots = BSplineBasis.NormalizeKnots(input.Knots, input.Degree, input.Count, out origMin, out origMax);
        var cps = (Vec3[])input.ControlPoints.Clone();
        double[]? weights = input.Weights != null ? (double[])input.Weights.Clone() : null;

        if (alignAtEnd)
        {
            Array.Reverse(cps);
            if (weights != null) Array.Reverse(weights);
            normKnots = BSplineBasis.ReverseNormalizedKnots(normKnots);
        }

        return new BSplineCurveData
        {
            Degree = input.Degree,
            Knots = normKnots,
            ControlPoints = cps,
            Weights = weights
        };
    }

    private static BSplineCurveData FromCanonical(
        BSplineCurveData canonical,
        bool alignAtEnd,
        double origMin,
        double origMax)
    {
        double[] normKnots = BSplineBasis.NormalizeKnots(canonical.Knots, canonical.Degree, canonical.Count, out _, out _);
        var cps = (Vec3[])canonical.ControlPoints.Clone();
        double[]? weights = canonical.Weights != null ? (double[])canonical.Weights.Clone() : null;

        if (alignAtEnd)
        {
            Array.Reverse(cps);
            if (weights != null) Array.Reverse(weights);
            normKnots = BSplineBasis.ReverseNormalizedKnots(normKnots);
        }

        double[] remappedKnots = BSplineBasis.RemapKnots(normKnots, origMin, origMax);
        return new BSplineCurveData
        {
            Degree = canonical.Degree,
            Knots = remappedKnots,
            ControlPoints = cps,
            Weights = weights
        };
    }

    private static void ApplyInteriorBlending(
        Vec3[] newCps,
        Vec3[] origCps,
        int n,
        int deg,
        double[] knots,
        int effectiveK,
        int effectiveOppLockCount,
        CurveAlignParameters parameters)
    {
        if (!parameters.Blending || parameters.ExtraCvs <= 0)
            return;

        int firstBlendIdx = effectiveK + 1;
        int maxAllowedIdx = n - 1 - effectiveOppLockCount;
        int lastBlendIdx = System.Math.Min(effectiveK + parameters.ExtraCvs, maxAllowedIdx);
        if (firstBlendIdx > lastBlendIdx)
            return;

        double[] greville = BSplineBasis.ComputeGrevilleAbscissae(n, deg, knots);
        double tStart = greville[effectiveK];
        double tEnd = (lastBlendIdx + 1 < n)
            ? greville[lastBlendIdx + 1]
            : 1.0 + System.Math.Max(1e-3, greville[n - 1] - greville[System.Math.Max(0, n - 2)]);
        double tSpan = System.Math.Max(1e-9, tEnd - tStart);

        double f = System.Math.Clamp(parameters.BlendFactor, -1.0, 1.0);
        double exponent = System.Math.Exp(2.0 * f);
        Vec3 anchorDelta = newCps[effectiveK] - origCps[effectiveK];

        for (int j = firstBlendIdx; j <= lastBlendIdx; j++)
        {
            double s = System.Math.Clamp((greville[j] - tStart) / tSpan, 0.0, 1.0);
            double w = System.Math.Pow(1.0 - s, exponent);
            newCps[j] = origCps[j] + anchorDelta * w;
        }
    }

    private static BSplineCurveData EnsureControlPointCount(BSplineCurveData curve, int minCount)
    {
        var work = curve;
        if (work.Count >= minCount)
            return work;

        int missing = minCount - work.Count;
        int targetDeg = System.Math.Min(11, work.Degree + missing);
        if (targetDeg > work.Degree)
        {
            BSplineBasis.ElevateCurveDegree(
                work.ControlPoints, work.Weights, work.Degree, work.Knots, targetDeg,
                out var elevPts, out var elevWts, out var elevKnots);
            work = new BSplineCurveData
            {
                Degree = targetDeg,
                Knots = elevKnots,
                ControlPoints = elevPts,
                Weights = elevWts
            };
        }

        int guard = 0;
        while (work.Count < minCount && guard++ < 16)
        {
            double bestSpan = -1.0;
            double bestMid = 0.5;
            for (int i = work.Degree; i < work.Count; i++)
            {
                double span = work.Knots[i + 1] - work.Knots[i];
                if (span > bestSpan)
                {
                    bestSpan = span;
                    bestMid = 0.5 * (work.Knots[i] + work.Knots[i + 1]);
                }
            }
            work = BSplineBasis.InsertKnotCurve(work, bestMid);
        }

        return work;
    }

    private static int ResolveEffectiveContinuity(
        int requestedK,
        int nCtrl,
        int degree,
        int oppLockCount,
        List<string> warnings,
        out int effectiveOppLockCount)
    {
        int effectiveK = requestedK;
        if (degree < effectiveK)
        {
            effectiveK = System.Math.Max(0, degree);
            warnings.Add($"Curve degree {degree} cannot represent G{requestedK}; continuity reduced from G{requestedK} to G{effectiveK}.");
        }

        if (nCtrl < effectiveK + 1)
        {
            int prevK = effectiveK;
            effectiveK = System.Math.Max(0, nCtrl - 1);
            warnings.Add($"Curve has only {nCtrl} control points; continuity reduced from G{prevK} to G{effectiveK}.");
        }

        int maxOpp = System.Math.Max(0, nCtrl - (effectiveK + 1));
        if (oppLockCount > maxOpp)
        {
            warnings.Add($"Over-constrained opposite end: {nCtrl} CVs cannot satisfy both G{effectiveK} and opposite-end lock ({oppLockCount} CVs); prioritizing aligned end.");
            effectiveOppLockCount = maxOpp;
        }
        else
        {
            effectiveOppLockCount = oppLockCount;
        }

        return effectiveK;
    }

    private static CurveAlignBaseArmLengths ComputeBaseArmLengths(BSplineCurveData canonical)
    {
        int n = canonical.Count;
        double a01 = n >= 2 ? System.Math.Max(Vec3.Distance(canonical.ControlPoints[0], canonical.ControlPoints[1]), MinArmLengthFloor) : MinArmLengthFloor;
        double a12 = n >= 3 ? System.Math.Max(Vec3.Distance(canonical.ControlPoints[1], canonical.ControlPoints[2]), MinArmLengthFloor) : a01;
        double a23 = n >= 4 ? System.Math.Max(Vec3.Distance(canonical.ControlPoints[2], canonical.ControlPoints[3]), MinArmLengthFloor) : a12;
        return new CurveAlignBaseArmLengths(a01, a12, a23);
    }

    private static double GuardG1Scale(double raw)
    {
        if (!double.IsFinite(raw))
            return 1.0;
        if (System.Math.Abs(raw) < MinG1ScaleMagnitude)
            return raw < 0.0 ? -MinG1ScaleMagnitude : MinG1ScaleMagnitude;
        return raw;
    }

    private static bool ValidateInputCurve(BSplineCurveData curve, out string? error)
    {
        if (curve.Degree < 1)
        {
            error = "Curve degree must be >= 1.";
            return false;
        }
        if (curve.Count <= curve.Degree)
        {
            error = "Curve control point count must exceed degree.";
            return false;
        }
        if (curve.Knots.Length != curve.Count + curve.Degree + 1)
        {
            error = "Curve knot vector length must equal Count + Degree + 1.";
            return false;
        }
        if (!AreAllControlPointsFinite(curve))
        {
            error = "Input curve contains non-finite control points.";
            return false;
        }
        if (curve.IsRational)
        {
            var w = curve.Weights!;
            if (w.Length != curve.Count)
            {
                error = "Rational weights length must match control point count.";
                return false;
            }
            for (int i = 0; i < w.Length; i++)
            {
                if (!(w[i] > 1e-12) || double.IsNaN(w[i]) || double.IsInfinity(w[i]))
                {
                    error = $"Invalid rational weight at index {i}: {w[i]}.";
                    return false;
                }
            }
        }

        error = null;
        return true;
    }

    private static bool AreAllControlPointsFinite(BSplineCurveData curve)
    {
        for (int i = 0; i < curve.Count; i++)
            if (!curve.ControlPoints[i].IsFinite)
                return false;
        return true;
    }

    private static double ComputeControlPolygonLength(BSplineCurveData curve)
    {
        double len = 0.0;
        for (int i = 1; i < curve.Count; i++)
            len += Vec3.Distance(curve.ControlPoints[i - 1], curve.ControlPoints[i]);
        return len;
    }

    private static CurveAlignSolveResult Fail(string message) => new()
    {
        Success = false,
        ErrorMessage = message
    };
}
