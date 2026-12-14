using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Pure-C# NURBS Symmetry Plane Alignment solver for both surfaces and curves across an arbitrary plane:
/// - Exact G0 orthogonal projection onto the symmetry plane.
/// - Exact G1 / G2 perpendicular departure (including rational varying-weight quotient-rule compensation).
/// - Exact G3 zero curvature-rate alignment (d(kappa_n)/ds = 0) eliminating centerline cat's-eye highlights
///   for non-uniform knots, rational NURBS, and tapered Start != End scales.
/// - Full support for Plan A signed G1/G2/G3 scales, AutoScale G2/G3, Blending with OppositeEdgeLock,
///   Explicit Control with boundary-safe fairing, and true cross-mirror G0..G3 diagnostics.
/// </summary>
public static class SymmetryAlignSolver
{
    private const double MinG1ScaleMagnitude = 0.02;
    private const double MinArmLengthFloor = 1e-4;

    // -------------------------------------------------------------------------
    // Surface Symmetry Plane Alignment
    // -------------------------------------------------------------------------

    /// <summary>
    /// Aligns the specified natural boundary <paramref name="inputSide"/> of <paramref name="inputSurface"/>
    /// to <paramref name="plane"/> with G0/G1/G2/G3 mirror symmetry continuity.
    /// </summary>
    public static SymmetrySurfaceSolveResult SolveSurface(
        BSplineSurfaceData inputSurface,
        SurfaceBoundarySide inputSide,
        SymmetryPlaneSpec plane,
        SymmetryAlignParameters parameters)
    {
        if (inputSurface is null)
            return FailSurface("Input surface cannot be null.");
        if (parameters is null)
            return FailSurface("Symmetry align parameters cannot be null.");
        if (!ValidateInputSurface(inputSurface, out string? validationErr))
            return FailSurface(validationErr!);

        var warnings = new List<string>();

        // Step 0: Canonicalize input so aligned edge sits at v = 0 on [0, 1] x [0, 1].
        BSplineSurfaceData canonical = AlignCanonicalizer.ToCanonical(inputSurface, inputSide, out CanonicalSurfaceMapping mapping);
        if (parameters.MakeNonRational && canonical.IsRational)
        {
            canonical = new BSplineSurfaceData
            {
                UDegree = canonical.UDegree,
                VDegree = canonical.VDegree,
                UKnots = (double[])canonical.UKnots.Clone(),
                VKnots = (double[])canonical.VKnots.Clone(),
                ControlPoints = (Vec3[,])canonical.ControlPoints.Clone(),
                Weights = null
            };
        }

        double edgeChordSpan = ComputeRow0ArcLength(canonical);
        if (edgeChordSpan <= 1e-8)
            return FailSurface("Aligned input edge is degenerate (zero-length or singular pole edge).");

        int requestedK = (int)parameters.Continuity;
        int oppLockRows = System.Math.Max(0, parameters.OppositeEdgeLock + 1);

        // Step 1: Structure adjustment (Explicit Control rebuild vs Auto lossless degree elevation).
        if (parameters.ExplicitControl)
        {
            int? alongDegOpt = mapping.TransposedUV ? parameters.ExplicitVDegree : parameters.ExplicitUDegree;
            int? alongSpansOpt = mapping.TransposedUV ? parameters.ExplicitVSpans : parameters.ExplicitUSpans;
            int? crossDegOpt = mapping.TransposedUV ? parameters.ExplicitUDegree : parameters.ExplicitVDegree;
            int? crossSpansOpt = mapping.TransposedUV ? parameters.ExplicitUSpans : parameters.ExplicitVSpans;

            int targetUDeg = alongDegOpt.HasValue ? System.Math.Clamp(alongDegOpt.Value, 1, 11) : canonical.UDegree;
            int targetUSpans = alongSpansOpt.HasValue ? System.Math.Max(1, alongSpansOpt.Value) : canonical.USpans;
            int targetVDeg = crossDegOpt.HasValue ? System.Math.Clamp(crossDegOpt.Value, 1, 11) : canonical.VDegree;
            int targetVSpans = crossSpansOpt.HasValue ? System.Math.Max(1, crossSpansOpt.Value) : canonical.VSpans;

            if (targetUDeg != canonical.UDegree || targetUSpans != canonical.USpans ||
                targetVDeg != canonical.VDegree || targetVSpans != canonical.VSpans)
            {
                canonical = BSplineBasis.RebuildSurfaceExplicit(canonical, targetUDeg, targetUSpans, targetVDeg, targetVSpans);
            }
        }
        else
        {
            // Auto-elevate cross degree so G1>=2, G2>=3, G3>=4 and cover opposite-edge lock rows.
            int minCrossDeg = requestedK >= 1 ? System.Math.Min(11, requestedK + 1) : 1;
            if (canonical.VDegree < minCrossDeg)
                canonical = BSplineBasis.ElevateSurfaceDegreeV(canonical, minCrossDeg);

            int requiredRows = (requestedK + 1) + oppLockRows;
            if (canonical.VCount < requiredRows)
                canonical = EnsureSurfaceCrossRowCount(canonical, requiredRows);
        }

        int nU = canonical.UCount;
        int nV = canonical.VCount;
        int uDeg = canonical.UDegree;
        int vDeg = canonical.VDegree;
        bool isRational = canonical.IsRational;
        double[,]? weights = canonical.Weights;

        int effectiveK = ResolveEffectiveContinuity(requestedK, nV, vDeg, oppLockRows, warnings, out int effectiveOppLock);
        var baseArmLengths = ComputeSurfaceBaseArmLengths(canonical);

        // Step 2: Automatically orient plane unit normal N toward the interior of the input surface.
        Vec3 orientedN = OrientNormalIntoSurface(canonical.ControlPoints, plane);
        BuildPlaneOrthonormalBasis(orientedN, plane.XAxis, out Vec3 planeX, out Vec3 planeY);
        Vec3 planeOrigin = plane.Origin;

        var origCps = (Vec3[,])canonical.ControlPoints.Clone();
        var newCps = (Vec3[,])canonical.ControlPoints.Clone();

        BSplineBasis.EvaluateStartDerivativeCoefficients(
            nV, vDeg, canonical.VKnots,
            out double c11, out double c21, out double c22,
            out double c31, out double c32, out double c33);

        // Step 3: Row 0 (G0 orthogonal projection onto symmetry plane + optional boundary-safe fairing).
        if (parameters.ProjectForPosition && !parameters.LockPositionRow)
        {
            for (int i = 0; i < nU; i++)
                newCps[i, 0] = ProjectOntoPlane(origCps[i, 0], planeOrigin, orientedN);

            if (parameters.FairingWeight > 0.0 && nU >= 4)
            {
                var row0 = ExtractRow(newCps, 0, nU);
                var faired0 = ApplyPinnedD2Fairing(row0, parameters.FairingWeight);
                for (int i = 0; i < nU; i++)
                    newCps[i, 0] = ProjectOntoPlane(faired0[i], planeOrigin, orientedN);
            }
        }

        var grevilleU = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, canonical.UKnots);
        double s1Start = GuardG1Scale(parameters.StartTangentScale);
        double s1End = GuardG1Scale(parameters.EffectiveEndTangentScale);
        double s2Start = FiniteOrOne(parameters.StartCurvatureScale);
        double s2End = FiniteOrOne(parameters.EffectiveEndCurvatureScale);
        double s3Start = FiniteOrOne(parameters.StartG3Scale);
        double s3End = FiniteOrOne(parameters.EffectiveEndG3Scale);

        // Step 4: Row 1 (G1 perpendicular departure along orientedN; rational varying-weight in-plane compensation).
        if (effectiveK >= 1 && c11 > 1e-12)
        {
            var row1NormalCoords = new double[nU];
            for (int i = 0; i < nU; i++)
            {
                double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                double s1 = (1.0 - uG) * s1Start + uG * s1End;

                double arm01 = System.Math.Max(Vec3.Distance(origCps[i, 1], origCps[i, 0]), MinArmLengthFloor);
                double d1 = arm01 * s1;
                double baseN = Vec3.Dot(newCps[i, 0] - planeOrigin, orientedN);
                row1NormalCoords[i] = baseN + d1;
                newCps[i, 1] = newCps[i, 0] + orientedN * d1;
            }

            if (isRational && weights != null && nU >= 3 && HasVaryingRowWeightRatio(weights, 0, 1))
            {
                CompensateRationalRow1InPlane(
                    canonical.UKnots, uDeg, newCps, weights, planeOrigin, orientedN, planeX, planeY, row1NormalCoords);
            }
        }

        // Step 5: Row 2 (G2 curvature arm scaling along N while preserving in-plane curvature profile).
        if (effectiveK >= 2 && c22 > 1e-12)
        {
            for (int i = 0; i < nU; i++)
            {
                double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                double s1 = (1.0 - uG) * s1Start + uG * s1End;
                double s2 = (1.0 - uG) * s2Start + uG * s2End;
                double effS2 = s2 * (parameters.EffectiveAutoScaleG2 ? System.Math.Abs(s1) : 1.0);

                Vec3 origArm12 = origCps[i, 2] - origCps[i, 1];
                double origArm12N = Vec3.Dot(origArm12, orientedN);
                double baseArm12N = origArm12N > MinArmLengthFloor
                    ? origArm12N
                    : System.Math.Max(origArm12.Length * 0.5, MinArmLengthFloor);

                // Preserve the original in-plane offset (P2 - P0)_parallel so already-aligned surfaces have zero jump.
                Vec3 origRel02Par = ProjectVectorOntoPlane(origCps[i, 2] - origCps[i, 0], orientedN);
                double row1N = Vec3.Dot(newCps[i, 1] - planeOrigin, orientedN);
                double row2N = row1N + baseArm12N * effS2;

                Vec3 p0Par = ProjectOntoPlane(newCps[i, 0], planeOrigin, orientedN);
                newCps[i, 2] = p0Par + origRel02Par + orientedN * row2N;
            }
        }

        // Step 6: Row 3 (Exact G3 zero curvature-rate d(kappa_n)/ds = 0 across the symmetry plane).
        if (effectiveK >= 3 && c33 > 1e-12)
        {
            var row3NormalCoords = new double[nU];
            for (int i = 0; i < nU; i++)
            {
                double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                double s1 = (1.0 - uG) * s1Start + uG * s1End;
                double s2 = (1.0 - uG) * s2Start + uG * s2End;
                double s3 = (1.0 - uG) * s3Start + uG * s3End;
                double effS3 = s3 * (parameters.EffectiveAutoScaleG3
                    ? System.Math.Abs(s1) * System.Math.Abs(s2)
                    : (parameters.EffectiveAutoScaleG2 ? System.Math.Abs(s1) : 1.0));

                Vec3 origArm23 = origCps[i, 3] - origCps[i, 2];
                double origArm23N = Vec3.Dot(origArm23, orientedN);
                double baseArm23N = origArm23N > MinArmLengthFloor
                    ? origArm23N
                    : System.Math.Max(origArm23.Length * 0.5, MinArmLengthFloor);

                double row2N = Vec3.Dot(newCps[i, 2] - planeOrigin, orientedN);
                double row3N = row2N + baseArm23N * effS3;
                row3NormalCoords[i] = row3N;

                double w0 = isRational && weights != null ? weights[i, 0] : 1.0;
                double w1 = isRational && weights != null ? weights[i, 1] : 1.0;
                double w2 = isRational && weights != null ? weights[i, 2] : 1.0;
                double w3 = isRational && weights != null ? weights[i, 3] : 1.0;

                Vec3 rel03Par = SolveColumnG3InPlaneOffset(
                    newCps[i, 0], newCps[i, 1], newCps[i, 2],
                    w0, w1, w2, w3,
                    c11, c21, c22, c32, c33,
                    orientedN);

                Vec3 p0Par = ProjectOntoPlane(newCps[i, 0], planeOrigin, orientedN);
                newCps[i, 3] = p0Par + rel03Par + orientedN * row3N;
            }

            // Polish Row 3 strictly inside the symmetry plane when Start != End scales, tapered input arms,
            // or non-proportional rational weights cause cross-column coupling in d(kappa_n)/ds(u).
            PolishSurfaceRow3ForExactG3(
                canonical.UKnots, uDeg, newCps, weights,
                c11, c21, c22, c31, c32, c33,
                orientedN, planeX, planeY);
        }

        // Step 7: Smooth interior blending across ExtraCvRows while honoring OppositeEdgeLock.
        ApplySurfaceInteriorBlending(newCps, origCps, nV, vDeg, canonical.VKnots, effectiveK, effectiveOppLock, parameters);

        // Step 8: Optional boundary-safe fairing on free interior rows only (never touches rows 0..effectiveK or opposite lock).
        if (parameters.FairingWeight > 0.0)
        {
            ApplySurfaceInteriorFairing(newCps, effectiveK, effectiveOppLock, parameters.FairingWeight);
        }

        var solvedCanonical = new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = (double[])canonical.UKnots.Clone(),
            VKnots = (double[])canonical.VKnots.Clone(),
            ControlPoints = newCps,
            Weights = weights != null ? (double[,])weights.Clone() : null
        };

        if (!AreAllSurfaceControlPointsFinite(solvedCanonical))
            return FailSurface("Symmetry align solver produced non-finite surface control points.");

        var mirroredCanonical = MirrorSurface(solvedCanonical, plane);

        // Step 9: True cross-centerline G0..G3 diagnostics directly comparing Surface vs MirroredSurface.
        bool allowReversedTangent = s1Start < 0.0 || s1End < 0.0;
        var diagnostics = EvaluateSurfaceSymmetryDiagnostics(
            solvedCanonical, mirroredCanonical, orientedN, allowReversedTangent, sampleCount: 65);

        // Step 10: Restore original (U, V) orientation and original knot domains for both Surface & MirroredSurface.
        var restored = AlignCanonicalizer.FromCanonical(solvedCanonical, mapping);
        var restoredMirrored = AlignCanonicalizer.FromCanonical(mirroredCanonical, mapping);

        return new SymmetrySurfaceSolveResult
        {
            Success = true,
            Surface = restored,
            MirroredSurface = restoredMirrored,
            Diagnostics = diagnostics,
            BaseArmLengths = baseArmLengths,
            OrientedPlaneNormal = orientedN,
            EffectiveAlongDegree = solvedCanonical.UDegree,
            EffectiveAlongSpans = solvedCanonical.USpans,
            EffectiveCrossDegree = solvedCanonical.VDegree,
            EffectiveCrossSpans = solvedCanonical.VSpans,
            Warnings = warnings
        };
    }

    // -------------------------------------------------------------------------
    // Curve Symmetry Plane Alignment
    // -------------------------------------------------------------------------

    /// <summary>
    /// Aligns the Start (<paramref name="alignAtEnd"/> = false) or End (<paramref name="alignAtEnd"/> = true)
    /// of <paramref name="inputCurve"/> to <paramref name="plane"/> with G0/G1/G2/G3 mirror symmetry continuity.
    /// </summary>
    public static SymmetryCurveSolveResult SolveCurve(
        BSplineCurveData inputCurve,
        bool alignAtEnd,
        SymmetryPlaneSpec plane,
        SymmetryAlignParameters parameters)
    {
        if (inputCurve is null)
            return FailCurve("Input curve cannot be null.");
        if (parameters is null)
            return FailCurve("Symmetry align parameters cannot be null.");
        if (!ValidateInputCurve(inputCurve, out string? validationErr))
            return FailCurve(validationErr!);

        var warnings = new List<string>();

        // Step 0: Canonicalize input curve onto [0, 1] with aligned endpoint at t = 0.
        BSplineCurveData canonical = ToCanonicalCurve(inputCurve, alignAtEnd, out double origMin, out double origMax);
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

        double polyLen = ComputeCurveControlPolygonLength(canonical);
        if (polyLen <= 1e-8)
            return FailCurve("Input curve is degenerate (zero length).");

        int requestedK = (int)parameters.Continuity;
        int oppLockCount = System.Math.Max(0, parameters.OppositeEdgeLock + 1);

        // Step 1: Structure adjustment (Explicit Control rebuild vs Auto lossless degree elevation).
        if (parameters.ExplicitControl)
        {
            int targetDeg = parameters.ExplicitUDegree.HasValue
                ? System.Math.Clamp(parameters.ExplicitUDegree.Value, 1, 11)
                : canonical.Degree;
            int targetSpans = parameters.ExplicitUSpans.HasValue
                ? System.Math.Max(1, parameters.ExplicitUSpans.Value)
                : canonical.Spans;

            if (targetDeg != canonical.Degree || targetSpans != canonical.Spans)
                canonical = BSplineBasis.RebuildCurveExplicit(canonical, targetDeg, targetSpans);
        }
        else
        {
            int minDeg = requestedK >= 1 ? System.Math.Min(11, requestedK + 1) : 1;
            if (canonical.Degree < minDeg)
            {
                BSplineBasis.ElevateCurveDegree(
                    canonical.ControlPoints, canonical.Weights, canonical.Degree, canonical.Knots, minDeg,
                    out var elevPts, out var elevWts, out var elevKnots);
                canonical = new BSplineCurveData
                {
                    Degree = minDeg,
                    Knots = elevKnots,
                    ControlPoints = elevPts,
                    Weights = elevWts
                };
            }

            int requiredCvs = (requestedK + 1) + oppLockCount;
            if (canonical.Count < requiredCvs)
                canonical = EnsureCurveControlPointCount(canonical, requiredCvs);
        }

        int n = canonical.Count;
        int p = canonical.Degree;
        bool isRational = canonical.IsRational;
        double[]? weights = canonical.Weights;

        int effectiveK = ResolveEffectiveContinuity(requestedK, n, p, oppLockCount, warnings, out int effectiveOppLock);
        var baseArmLengths = ComputeCurveBaseArmLengths(canonical);

        // Step 2: Automatically orient plane unit normal N toward the interior of the input curve.
        Vec3 orientedN = OrientNormalIntoCurve(canonical.ControlPoints, plane);
        Vec3 planeOrigin = plane.Origin;

        var origCps = (Vec3[])canonical.ControlPoints.Clone();
        var newCps = (Vec3[])canonical.ControlPoints.Clone();

        BSplineBasis.EvaluateStartDerivativeCoefficients(
            n, p, canonical.Knots,
            out double c11, out double c21, out double c22,
            out double c31, out double c32, out double c33);

        // Step 3: CV 0 (G0 orthogonal projection onto symmetry plane).
        if (parameters.ProjectForPosition && !parameters.LockPositionRow)
            newCps[0] = ProjectOntoPlane(origCps[0], planeOrigin, orientedN);

        double s1 = GuardG1Scale(parameters.StartTangentScale);
        double s2 = FiniteOrOne(parameters.StartCurvatureScale);
        double s3 = FiniteOrOne(parameters.StartG3Scale);
        double absS1 = System.Math.Abs(s1);
        double effS2 = s2 * (parameters.EffectiveAutoScaleG2 ? absS1 : 1.0);
        double effS3 = s3 * (parameters.EffectiveAutoScaleG3
            ? absS1 * System.Math.Abs(s2)
            : (parameters.EffectiveAutoScaleG2 ? absS1 : 1.0));

        // Step 4: CV 1 (G1 perpendicular departure along orientedN).
        if (effectiveK >= 1 && c11 > 1e-12)
        {
            double arm01 = System.Math.Max(Vec3.Distance(origCps[1], origCps[0]), MinArmLengthFloor);
            newCps[1] = newCps[0] + orientedN * (arm01 * s1);
        }

        // Step 5: CV 2 (G2 curvature arm scaling along N while preserving original in-plane curvature profile).
        if (effectiveK >= 2 && c22 > 1e-12)
        {
            Vec3 origArm12 = origCps[2] - origCps[1];
            double origArm12N = Vec3.Dot(origArm12, orientedN);
            double baseArm12N = origArm12N > MinArmLengthFloor
                ? origArm12N
                : System.Math.Max(origArm12.Length * 0.5, MinArmLengthFloor);

            Vec3 origRel02Par = ProjectVectorOntoPlane(origCps[2] - origCps[0], orientedN);
            double cv1N = Vec3.Dot(newCps[1] - planeOrigin, orientedN);
            double cv2N = cv1N + baseArm12N * effS2;

            Vec3 p0Par = ProjectOntoPlane(newCps[0], planeOrigin, orientedN);
            newCps[2] = p0Par + origRel02Par + orientedN * cv2N;
        }

        // Step 6: CV 3 (Exact G3 zero curvature-rate (d kappa / ds)_parallel = 0 with full rational quotient rule).
        if (effectiveK >= 3 && c33 > 1e-12)
        {
            Vec3 origArm23 = origCps[3] - origCps[2];
            double origArm23N = Vec3.Dot(origArm23, orientedN);
            double baseArm23N = origArm23N > MinArmLengthFloor
                ? origArm23N
                : System.Math.Max(origArm23.Length * 0.5, MinArmLengthFloor);

            double cv2N = Vec3.Dot(newCps[2] - planeOrigin, orientedN);
            double cv3N = cv2N + baseArm23N * effS3;

            double w0 = isRational && weights != null ? weights[0] : 1.0;
            double w1 = isRational && weights != null ? weights[1] : 1.0;
            double w2 = isRational && weights != null ? weights[2] : 1.0;
            double w3 = isRational && weights != null ? weights[3] : 1.0;

            Vec3 rel03Par = SolveColumnG3InPlaneOffset(
                newCps[0], newCps[1], newCps[2],
                w0, w1, w2, w3,
                c11, c21, c22, c32, c33,
                orientedN);

            Vec3 p0Par = ProjectOntoPlane(newCps[0], planeOrigin, orientedN);
            newCps[3] = p0Par + rel03Par + orientedN * cv3N;
        }

        // Step 7: Smooth interior blending across ExtraCvRows honoring OppositeEdgeLock.
        ApplyCurveInteriorBlending(newCps, origCps, n, p, canonical.Knots, effectiveK, effectiveOppLock, parameters);

        // Step 8: Optional boundary-safe fairing on free interior CVs only.
        if (parameters.FairingWeight > 0.0)
            ApplyCurveInteriorFairing(newCps, effectiveK, effectiveOppLock, parameters.FairingWeight);

        var solvedCanonical = new BSplineCurveData
        {
            Degree = p,
            Knots = (double[])canonical.Knots.Clone(),
            ControlPoints = newCps,
            Weights = weights != null ? (double[])weights.Clone() : null
        };

        if (!AreAllCurveControlPointsFinite(solvedCanonical))
            return FailCurve("Symmetry align solver produced non-finite curve control points.");

        var mirroredCanonical = MirrorCurve(solvedCanonical, plane);

        // Step 9: True cross-centerline G0..G3 diagnostics directly comparing Curve vs MirroredCurve.
        bool allowReversedTangent = s1 < 0.0;
        var diagnostics = EvaluateCurveSymmetryDiagnostics(
            solvedCanonical, mirroredCanonical, orientedN, allowReversedTangent);

        // Step 10: Restore original Start/End direction and original knot domain.
        var restored = FromCanonicalCurve(solvedCanonical, alignAtEnd, origMin, origMax);
        var restoredMirrored = FromCanonicalCurve(mirroredCanonical, alignAtEnd, origMin, origMax);

        return new SymmetryCurveSolveResult
        {
            Success = true,
            Curve = restored,
            MirroredCurve = restoredMirrored,
            Diagnostics = diagnostics,
            BaseArmLengths = baseArmLengths,
            OrientedPlaneNormal = orientedN,
            EffectiveDegree = restored.Degree,
            EffectiveSpans = restored.Spans,
            Warnings = warnings
        };
    }

    // -------------------------------------------------------------------------
    // Exact Closed-Form & Rational G1 / G3 Mathematics
    // -------------------------------------------------------------------------

    /// <summary>
    /// Computes the exact closed-form in-plane offset (P3 - P0)_parallel that enforces zero curvature rate
    /// (d kappa / ds)_parallel = 0 across the symmetry plane for non-uniform knots and arbitrary rational weights.
    /// </summary>
    private static Vec3 SolveColumnG3InPlaneOffset(
        Vec3 p0,
        Vec3 p1,
        Vec3 p2,
        double w0,
        double w1,
        double w2,
        double w3,
        double c11,
        double c21,
        double c22,
        double c32,
        double c33,
        Vec3 orientedN)
    {
        double w1Prime = c11 * (w1 - w0);

        Vec3 rel01 = p1 - p0;
        Vec3 rel02 = p2 - p0;
        Vec3 rel02Par = ProjectVectorOntoPlane(rel02, orientedN);

        Vec3 d1 = rel01 * (c11 * w1 / w0);
        Vec3 d2 = rel01 * (c21 * w1 / w0) + rel02 * (c22 * w2 / w0) - d1 * (2.0 * w1Prime / w0);
        Vec3 d2Par = ProjectVectorOntoPlane(d2, orientedN);

        double speedSq = d1.LengthSquared;
        double d1DotD2 = Vec3.Dot(d1, d2);
        double coeffD2 = (speedSq > 1e-14 ? (3.0 * d1DotD2 / speedSq) : 0.0) + (3.0 * w1Prime / w0);

        return (d2Par * coeffD2 - rel02Par * (c32 * w2 / w0)) * (w0 / (c33 * w3));
    }

    /// <summary>
    /// Compensates Row 1 in-plane coordinates when a rational surface has non-proportional weight ratios
    /// w_{i,1}/w_{i,0} across U, solving a coupled 2D in-plane SPD system that strictly enforces the exact
    /// G1 tangent-plane condition S_v(u) . n_target(u) == 0 while minimizing tangential slip along S_u(u).
    /// </summary>
    private static void CompensateRationalRow1InPlane(
        double[] uKnots,
        int uDeg,
        Vec3[,] cps,
        double[,] weights,
        Vec3 planeOrigin,
        Vec3 orientedN,
        Vec3 planeX,
        Vec3 planeY,
        double[] row1NormalCoords)
    {
        int nU = cps.GetLength(0);
        var stationsU = BuildCollocationStations(nU, uDeg, uKnots);
        int kCount = stationsU.Length;
        var basisU = EvaluateBasisTable(stationsU, nU, uDeg, uKnots);
        var dBasisU = EvaluateFirstDerivBasisTable(stationsU, nU, uDeg, uKnots);

        var rb1 = new double[kCount, nU];
        var targetPar = new Vec3[kCount];
        var edgeTan = new Vec3[kCount];
        var g1Dir = new Vec3[kCount];
        double maxErrSq = 0.0;

        for (int s = 0; s < kCount; s++)
        {
            double w0 = 0.0, w1 = 0.0, wu = 0.0;
            Vec3 a0 = Vec3.Zero, a1 = Vec3.Zero, au = Vec3.Zero;
            for (int i = 0; i < nU; i++)
            {
                double b = basisU[s, i];
                if (b != 0.0)
                {
                    w0 += b * weights[i, 0];
                    w1 += b * weights[i, 1];
                    a0 += cps[i, 0] * (b * weights[i, 0]);
                    a1 += cps[i, 1] * (b * weights[i, 1]);
                }

                double db = dBasisU[s, i] * weights[i, 0];
                if (db != 0.0)
                {
                    wu += db;
                    au += cps[i, 0] * db;
                }
            }

            if (System.Math.Abs(w0) < 1e-14) w0 = 1.0;
            Vec3 s0 = a0 / w0;
            Vec3 su = ProjectVectorOntoPlane((au - s0 * wu) / w0, orientedN);
            edgeTan[s] = su.UnitizeOrDefault(planeX);
            g1Dir[s] = Vec3.Cross(orientedN, edgeTan[s]).UnitizeOrDefault(planeY);

            double ratio = w1 / w0;
            targetPar[s] = ProjectVectorOntoPlane(s0 - planeOrigin, orientedN) * ratio;

            Vec3 resPar = ProjectVectorOntoPlane((a1 - s0 * w1) / w0, orientedN);
            if (resPar.LengthSquared > maxErrSq)
                maxErrSq = resPar.LengthSquared;

            double invW0 = 1.0 / w0;
            for (int i = 0; i < nU; i++)
                rb1[s, i] = basisU[s, i] * (weights[i, 1] * invW0);
        }

        if (maxErrSq < 1e-18)
            return;

        int m = nU - 2;
        if (m <= 0)
            return;

        double pinStartX = Vec3.Dot(cps[0, 0] - planeOrigin, planeX);
        double pinStartY = Vec3.Dot(cps[0, 0] - planeOrigin, planeY);
        double pinEndX = Vec3.Dot(cps[nU - 1, 0] - planeOrigin, planeX);
        double pinEndY = Vec3.Dot(cps[nU - 1, 0] - planeOrigin, planeY);

        int dim = 2 * m;
        var aMat = new double[dim, dim];
        var bVec = new double[dim];
        var rowC = new double[dim];

        // Mild anchor toward Row 0 in-plane positions for numerical conditioning.
        const double anchorWeight = 1e-4;
        for (int k = 0; k < m; k++)
        {
            double x0 = Vec3.Dot(cps[k + 1, 0] - planeOrigin, planeX);
            double y0 = Vec3.Dot(cps[k + 1, 0] - planeOrigin, planeY);
            aMat[2 * k, 2 * k] = anchorWeight;
            aMat[2 * k + 1, 2 * k + 1] = anchorWeight;
            bVec[2 * k] = anchorWeight * x0;
            bVec[2 * k + 1] = anchorWeight * y0;
        }

        const double g1Weight = 1e6;
        const double slipWeight = 1.0;

        for (int s = 0; s < kCount; s++)
        {
            double sw = (s == 0 || s == kCount - 1) ? 4.0 : 1.0;

            void AccumulateDirection(Vec3 dir, double weight)
            {
                double dx = Vec3.Dot(dir, planeX);
                double dy = Vec3.Dot(dir, planeY);
                double fixedContrib =
                    rb1[s, 0] * (pinStartX * dx + pinStartY * dy) +
                    rb1[s, nU - 1] * (pinEndX * dx + pinEndY * dy);
                double rhs = Vec3.Dot(targetPar[s], dir) - fixedContrib;

                Array.Clear(rowC, 0, dim);
                for (int k = 0; k < m; k++)
                {
                    double bVal = rb1[s, k + 1];
                    if (bVal == 0.0) continue;
                    rowC[2 * k] = bVal * dx;
                    rowC[2 * k + 1] = bVal * dy;
                }

                double w = sw * weight / kCount;
                for (int p = 0; p < dim; p++)
                {
                    double cp = rowC[p];
                    if (cp == 0.0) continue;
                    double wcp = w * cp;
                    bVec[p] += wcp * rhs;
                    for (int q = p; q < dim; q++)
                    {
                        double cq = rowC[q];
                        if (cq != 0.0)
                            aMat[p, q] += wcp * cq;
                    }
                }
            }

            AccumulateDirection(g1Dir[s], g1Weight);
            AccumulateDirection(edgeTan[s], slipWeight);
        }

        for (int r = 0; r < dim; r++)
            for (int c = r + 1; c < dim; c++)
                aMat[c, r] = aMat[r, c];

        double[] sol = DenseLinearSolver.TryFactorizeCholesky(aMat, out var lower)
            ? DenseLinearSolver.SolveCholesky(lower, bVec)
            : DenseLinearSolver.Solve(aMat, bVec);

        cps[0, 1] = planeOrigin + planeX * pinStartX + planeY * pinStartY + orientedN * row1NormalCoords[0];
        cps[nU - 1, 1] = planeOrigin + planeX * pinEndX + planeY * pinEndY + orientedN * row1NormalCoords[nU - 1];
        for (int k = 0; k < m; k++)
        {
            cps[k + 1, 1] = planeOrigin
                + planeX * sol[2 * k]
                + planeY * sol[2 * k + 1]
                + orientedN * row1NormalCoords[k + 1];
        }
    }

    /// <summary>
    /// Refines Row 3 strictly inside the symmetry plane (minimum-displacement 2D in-plane projection preserving
    /// Row 3's N-coordinate and G3 scale) so d(kappa_n)/ds(u) == 0 holds accurately even with Start != End scales,
    /// tapered input arms, curved arches, or non-proportional rational weights across U.
    /// </summary>
    private static void PolishSurfaceRow3ForExactG3(
        double[] uKnots,
        int uDeg,
        Vec3[,] cps,
        double[,]? weights,
        double c11,
        double c21,
        double c22,
        double c31,
        double c32,
        double c33,
        Vec3 orientedN,
        Vec3 planeX,
        Vec3 planeY)
    {
        int nU = cps.GetLength(0);
        bool isRational = weights != null;
        var stationsU = BuildCollocationStations(nU, uDeg, uKnots);
        int kCount = stationsU.Length;
        var basisU = EvaluateBasisTable(stationsU, nU, uDeg, uKnots);
        var dBasisU = EvaluateFirstDerivBasisTable(stationsU, nU, uDeg, uKnots);

        var wRow = new double[4, kCount];
        var w1v = new double[kCount];
        var w2vv = new double[kCount];
        var w3vvv = new double[kCount];

        for (int s = 0; s < kCount; s++)
        {
            for (int r = 0; r < 4; r++)
            {
                if (!isRational)
                {
                    wRow[r, s] = 1.0;
                }
                else
                {
                    double sum = 0.0;
                    for (int i = 0; i < nU; i++)
                        sum += basisU[s, i] * weights![i, r];
                    wRow[r, s] = System.Math.Abs(sum) > 1e-14 ? sum : 1.0;
                }
            }

            if (isRational)
            {
                double dw1 = wRow[1, s] - wRow[0, s];
                double dw2 = wRow[2, s] - wRow[0, s];
                double dw3 = wRow[3, s] - wRow[0, s];
                w1v[s] = c11 * dw1;
                w2vv[s] = c21 * dw1 + c22 * dw2;
                w3vvv[s] = c31 * dw1 + c32 * dw2 + c33 * dw3;
            }
        }

        double[,] GetRowBasis(int row)
        {
            if (!isRational)
                return basisU;
            var rb = new double[kCount, nU];
            for (int s = 0; s < kCount; s++)
            {
                double invW0 = 1.0 / wRow[0, s];
                for (int i = 0; i < nU; i++)
                    rb[s, i] = basisU[s, i] * (weights![i, row] * invW0);
            }
            return rb;
        }

        var rb0 = GetRowBasis(0);
        var rb1 = GetRowBasis(1);
        var rb2 = GetRowBasis(2);
        var rb3 = GetRowBasis(3);

        var evalS0 = EvaluateRowCurve(rb0, cps, 0, kCount, nU);
        var evalP1 = EvaluateRowCurve(rb1, cps, 1, kCount, nU);
        var evalP2 = EvaluateRowCurve(rb2, cps, 2, kCount, nU);
        var evalP3 = EvaluateRowCurve(rb3, cps, 3, kCount, nU);

        var stationNormals = new Vec3[kCount];
        var targetNormalScalar = new double[kCount];
        double maxRateErr = 0.0;

        for (int s = 0; s < kCount; s++)
        {
            Vec3 su = Vec3.Zero;
            if (!isRational)
            {
                for (int i = 0; i < nU; i++)
                    su += cps[i, 0] * dBasisU[s, i];
            }
            else
            {
                Vec3 au = Vec3.Zero;
                double wu = 0.0;
                for (int i = 0; i < nU; i++)
                {
                    double db = dBasisU[s, i] * weights![i, 0];
                    au += cps[i, 0] * db;
                    wu += db;
                }
                su = (au - evalS0[s] * wu) / wRow[0, s];
            }

            Vec3 b1 = evalS0[s] * (-(c11 + w1v[s] / wRow[0, s]));
            Vec3 sv = evalP1[s] * c11 + b1;

            Vec3 nS = Vec3.Cross(su, sv).ProjectOntoPlane(orientedN).UnitizeOrDefault(
                Vec3.Cross(su, orientedN).UnitizeOrDefault(planeY));
            stationNormals[s] = nS;

            Vec3 b2 = evalP1[s] * c21
                - evalS0[s] * (c21 + c22 + w2vv[s] / wRow[0, s])
                - sv * (2.0 * w1v[s] / wRow[0, s]);
            Vec3 svv = evalP2[s] * c22 + b2;

            Vec3 b3 = evalP2[s] * c32
                + evalP1[s] * c31
                - evalS0[s] * (c31 + c32 + c33 + w3vvv[s] / wRow[0, s])
                - sv * (3.0 * w2vv[s] / wRow[0, s])
                - svv * (3.0 * w1v[s] / wRow[0, s]);
            Vec3 svvv = evalP3[s] * c33 + b3;

            double svLenSq = sv.LengthSquared;
            double svLen = System.Math.Sqrt(svLenSq);
            double kappaN = svLenSq > 1e-12 ? Vec3.Dot(svv, nS) / svLenSq : 0.0;
            double targetH3 = 3.0 * kappaN * Vec3.Dot(sv, svv);
            targetNormalScalar[s] = (targetH3 - Vec3.Dot(b3, nS)) / c33;

            if (svLen > 1e-6)
            {
                double rateErr = System.Math.Abs(Vec3.Dot(svvv, nS) - targetH3) / (svLenSq * svLen);
                if (rateErr > maxRateErr)
                    maxRateErr = rateErr;
            }
        }

        // Closed-form per-column G3 is already exact to machine precision when scales/weights are uniform.
        if (maxRateErr < 1e-10)
            return;

        // Solve minimum-displacement 2D in-plane delta (dx_i * planeX + dy_i * planeY) per column
        // so Row 3's N-coordinate (G3 scale) is untouched while achieving exact surface G3 across curved arches.
        int dim = 2 * nU;
        var aMat = new double[dim, dim];
        var rhs = new double[dim];
        var rowC = new double[dim];

        for (int r = 0; r < dim; r++)
            aMat[r, r] = 1.0;

        const double g3Weight = 1e8;
        for (int s = 0; s < kCount; s++)
        {
            double sw = (s == 0 || s == kCount - 1) ? 4.0 : 1.0;
            Vec3 nS = stationNormals[s];
            double nx = Vec3.Dot(planeX, nS);
            double ny = Vec3.Dot(planeY, nS);

            Array.Clear(rowC, 0, dim);
            for (int i = 0; i < nU; i++)
            {
                double b = rb3[s, i];
                if (b == 0.0) continue;
                rowC[2 * i] = b * nx;
                rowC[2 * i + 1] = b * ny;
            }

            double residual = targetNormalScalar[s] - Vec3.Dot(evalP3[s], nS);
            double w = sw * g3Weight / kCount;
            for (int p = 0; p < dim; p++)
            {
                double cp = rowC[p];
                if (cp == 0.0) continue;
                double wcp = w * cp;
                rhs[p] += wcp * residual;
                for (int q = p; q < dim; q++)
                {
                    double cq = rowC[q];
                    if (cq != 0.0)
                        aMat[p, q] += wcp * cq;
                }
            }
        }

        for (int r = 0; r < dim; r++)
            for (int c = r + 1; c < dim; c++)
                aMat[c, r] = aMat[r, c];

        double[] delta = DenseLinearSolver.TryFactorizeCholesky(aMat, out var lower)
            ? DenseLinearSolver.SolveCholesky(lower, rhs)
            : DenseLinearSolver.Solve(aMat, rhs);

        for (int i = 0; i < nU; i++)
            cps[i, 3] += planeX * delta[2 * i] + planeY * delta[2 * i + 1];
    }

    // -------------------------------------------------------------------------
    // True Cross-Centerline Diagnostics (Surface vs MirroredSurface, Curve vs MirroredCurve)
    // -------------------------------------------------------------------------

    private static AlignDiagnosticsResult EvaluateSurfaceSymmetryDiagnostics(
        BSplineSurfaceData canonical,
        BSplineSurfaceData mirroredCanonical,
        Vec3 orientedN,
        bool allowReversedTangent,
        int sampleCount)
    {
        int count = System.Math.Max(2, sampleCount);
        var stations = new AlignDeviationStation[count];

        double maxPosErr = 0.0, minPosErr = double.PositiveInfinity;
        Vec3 maxPosPt = Vec3.Zero;
        double maxTanErrDeg = 0.0, minTanErrDeg = double.PositiveInfinity;
        Vec3 maxTanPt = Vec3.Zero;
        double maxCurvRelErr = 0.0, maxCurvAbsErr = 0.0, maxCurvAliasErr = 0.0;
        double minCurvAliasErr = double.PositiveInfinity;
        Vec3 maxCurvPt = Vec3.Zero;
        double maxRateErr = 0.0, minRateErr = double.PositiveInfinity;

        double uMin = canonical.UKnots[canonical.UDegree];
        double uMax = canonical.UKnots[canonical.UCount];
        double vMin = canonical.VKnots[canonical.VDegree];
        double uSpan = uMax - uMin;

        for (int k = 0; k < count; k++)
        {
            double frac = (double)k / (count - 1);
            double uParam = uMin + frac * uSpan;

            BSplineBasis.EvaluateSurfaceRational(
                canonical, uParam, vMin,
                out Vec3 p, out Vec3 su, out Vec3 sv, out _, out Vec3 suv, out Vec3 svv);
            BSplineBasis.EvaluateSurfaceRational(
                mirroredCanonical, uParam, vMin,
                out Vec3 pM, out Vec3 suM, out Vec3 svM, out _, out Vec3 suvM, out Vec3 svvM);

            // G0: true gap between Surface and MirroredSurface (= 2 * |SignedDistance|).
            Vec3 posErrVec = pM - p;
            double posErr = posErrVec.Length;
            if (posErr > maxPosErr) { maxPosErr = posErr; maxPosPt = p; }
            if (posErr < minPosErr) minPosErr = posErr;

            // Surface normals oriented consistently across the mirror seam:
            // Canonical departs along +sv; mirror approaches the seam along -svM.
            Vec3 nS = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);
            Vec3 nM = Vec3.Cross(suM, -svM).UnitizeOrDefault(nS);

            double tanAngleDeg;
            bool isReversedTangent = Vec3.Dot(sv, orientedN) < 0.0;
            if (Vec3.Cross(su, sv).LengthSquared > 1e-16 && Vec3.Cross(suM, -svM).LengthSquared > 1e-16)
            {
                tanAngleDeg = Vec3.AngleDegrees(nS, nM);
                if (isReversedTangent && !allowReversedTangent)
                    tanAngleDeg = 180.0 - tanAngleDeg;
            }
            else if (sv.LengthSquared > 1e-16 && svM.LengthSquared > 1e-16)
            {
                tanAngleDeg = Vec3.AngleDegrees(sv, -svM);
                if (isReversedTangent && !allowReversedTangent)
                    tanAngleDeg = 180.0 - tanAngleDeg;
            }
            else
            {
                tanAngleDeg = 0.0;
            }

            if (tanAngleDeg > maxTanErrDeg) { maxTanErrDeg = tanAngleDeg; maxTanPt = p; }
            if (tanAngleDeg < minTanErrDeg) minTanErrDeg = tanAngleDeg;

            // G2: compare cross-boundary normal curvature vectors AND twist (kappa_ec) across the mirror seam.
            double curvSignedDiff = 0.0;
            double curvAbsErr = 0.0;
            double curvAliasErr = 0.0;
            double curvRelErr = 0.0;
            double rateSignedDiff = 0.0;
            double rateAbsErr = 0.0;

            double svLenSq = sv.LengthSquared;
            double svMLenSq = svM.LengthSquared;
            if (svLenSq > 1e-12 && svMLenSq > 1e-12)
            {
                double kappaS = Vec3.Dot(svv, nS) / svLenSq;
                double kappaM = Vec3.Dot(svvM, nM) / svMLenSq;

                Vec3 curvVecDiff = nS * kappaS - nM * kappaM;
                double twistDiff = 0.0;
                double suLen = su.Length;
                double svLen = System.Math.Sqrt(svLenSq);
                if (suLen > 1e-9)
                {
                    double kappaEcS = Vec3.Dot(suv, nS) / (suLen * svLen);
                    double kappaEcM = Vec3.Dot(-suvM, nM) / (suM.Length * System.Math.Sqrt(svMLenSq));
                    twistDiff = kappaEcS - kappaEcM;
                }

                curvAbsErr = System.Math.Sqrt(curvVecDiff.LengthSquared + twistDiff * twistDiff);
                curvSignedDiff = curvAbsErr;
                double magS = System.Math.Sqrt(kappaS * kappaS + (suLen > 1e-9 ? System.Math.Pow(Vec3.Dot(suv, nS) / (suLen * svLen), 2.0) : 0.0));
                double magM = System.Math.Sqrt(kappaM * kappaM + (suM.Length > 1e-9 ? System.Math.Pow(Vec3.Dot(-suvM, nM) / (suM.Length * System.Math.Sqrt(svMLenSq)), 2.0) : 0.0));
                double denom = System.Math.Max(magM, 1e-4);
                curvRelErr = curvAbsErr / denom;
                double sumMag = magS + magM;
                curvAliasErr = sumMag > 1e-6 ? System.Math.Clamp(curvAbsErr / sumMag, 0.0, 1.0) : 0.0;

                if (curvAbsErr > maxCurvAbsErr) { maxCurvAbsErr = curvAbsErr; maxCurvPt = p; }
                if (curvRelErr > maxCurvRelErr) maxCurvRelErr = curvRelErr;
                if (curvAliasErr > maxCurvAliasErr) maxCurvAliasErr = curvAliasErr;
                if (curvAliasErr < minCurvAliasErr) minCurvAliasErr = curvAliasErr;

                // G3: cross-boundary curvature rate jump (rateS - rateM) across the symmetry seam.
                if (canonical.VDegree >= 3)
                {
                    Vec3 svvv = BSplineBasis.EvaluateSurfaceRationalVvv(canonical, uParam, vMin);
                    Vec3 svvvM = BSplineBasis.EvaluateSurfaceRationalVvv(mirroredCanonical, uParam, vMin);

                    double svLenCube = svLenSq * svLen;
                    double svMLen = System.Math.Sqrt(svMLenSq);
                    double svMLenCube = svMLenSq * svMLen;

                    double rateS = (Vec3.Dot(svvv, nS) - 3.0 * kappaS * Vec3.Dot(sv, svv)) / svLenCube;
                    double rateM = (Vec3.Dot(-svvvM, nM) - 3.0 * kappaM * Vec3.Dot(-svM, svvM)) / svMLenCube;

                    rateSignedDiff = rateS - rateM;
                    rateAbsErr = System.Math.Abs(rateSignedDiff);
                    if (rateAbsErr > maxRateErr) maxRateErr = rateAbsErr;
                    if (rateAbsErr < minRateErr) minRateErr = rateAbsErr;
                }
            }

            stations[k] = new AlignDeviationStation(
                NormalizedU: frac,
                Position: p,
                MasterPosition: pM,
                SurfaceNormal: nS,
                PositionErrorVector: posErrVec,
                PositionError: posErr,
                TangentAngleDeg: tanAngleDeg,
                CurvatureSignedDiff: curvSignedDiff,
                CurvatureAbsError: curvAbsErr,
                CurvatureAliasError: curvAliasErr,
                CurvatureRelativeError: curvRelErr,
                CurvatureRateSignedDiff: rateSignedDiff,
                CurvatureRateAbsError: rateAbsErr);
        }

        return new AlignDiagnosticsResult
        {
            Metrics = new BoundaryContinuityMetrics
            {
                MaxPositionError = maxPosErr,
                MaxPositionErrorPoint = maxPosPt,
                MaxTangentAngleDeg = maxTanErrDeg,
                MaxTangentErrorPoint = maxTanPt,
                MaxCurvatureRelativeError = maxCurvRelErr,
                MaxCurvatureAbsoluteError = maxCurvAbsErr,
                MaxCurvatureAliasError = maxCurvAliasErr,
                MaxCurvatureErrorPoint = maxCurvPt,
                MaxCurvatureRateError = maxRateErr
            },
            MinPositionError = double.IsPositiveInfinity(minPosErr) ? 0.0 : minPosErr,
            MinTangentAngleDeg = double.IsPositiveInfinity(minTanErrDeg) ? 0.0 : minTanErrDeg,
            MinCurvatureAliasError = double.IsPositiveInfinity(minCurvAliasErr) ? 0.0 : minCurvAliasErr,
            MinCurvatureRateError = double.IsPositiveInfinity(minRateErr) ? 0.0 : minRateErr,
            Stations = stations
        };
    }

    private static CurveAlignDiagnostics EvaluateCurveSymmetryDiagnostics(
        BSplineCurveData canonical,
        BSplineCurveData mirroredCanonical,
        Vec3 orientedN,
        bool allowReversedTangent)
    {
        BSplineBasis.EvaluateCurveRational(canonical, 0.0, out Vec3 p, out Vec3 d1, out Vec3 d2, out Vec3 d3);
        BSplineBasis.EvaluateCurveRational(mirroredCanonical, 0.0, out Vec3 pM, out Vec3 d1M, out Vec3 d2M, out Vec3 d3M);

        double posErr = Vec3.Distance(p, pM);

        // Continuation derivatives traveling from mirrored curve across seam into canonical curve.
        Vec3 d1MCont = -d1M;
        Vec3 d2MCont = d2M;
        Vec3 d3MCont = -d3M;

        double tanAngleDeg = 0.0;
        bool isReversed = Vec3.Dot(d1, orientedN) < 0.0;
        if (d1.LengthSquared > 1e-16 && d1MCont.LengthSquared > 1e-16)
        {
            tanAngleDeg = Vec3.AngleDegrees(d1, d1MCont);
            if (isReversed && !allowReversedTangent)
                tanAngleDeg = 180.0 - tanAngleDeg;
        }

        double curvAbsErr = 0.0;
        double curvRelErr = 0.0;
        double curvAliasErr = 0.0;
        double rateErr = 0.0;

        double speedSq = d1.LengthSquared;
        double speedMSq = d1MCont.LengthSquared;
        if (speedSq > 1e-12 && speedMSq > 1e-12)
        {
            double speed = System.Math.Sqrt(speedSq);
            double speedM = System.Math.Sqrt(speedMSq);
            Vec3 tHat = d1 / speed;
            Vec3 tHatM = d1MCont / speedM;

            Vec3 d2Perp = d2 - tHat * Vec3.Dot(d2, tHat);
            Vec3 d2MPerp = d2MCont - tHatM * Vec3.Dot(d2MCont, tHatM);

            Vec3 kappaS = d2Perp / speedSq;
            Vec3 kappaM = d2MPerp / speedMSq;

            curvAbsErr = Vec3.Distance(kappaS, kappaM);
            double magS = kappaS.Length;
            double magM = kappaM.Length;
            curvRelErr = curvAbsErr / System.Math.Max(magM, 1e-4);
            double sumMag = magS + magM;
            curvAliasErr = sumMag > 1e-6 ? System.Math.Clamp(curvAbsErr / sumMag, 0.0, 1.0) : 0.0;

            if (canonical.Degree >= 3)
            {
                Vec3 d3Perp = d3 - tHat * Vec3.Dot(d3, tHat);
                Vec3 d3MPerp = d3MCont - tHatM * Vec3.Dot(d3MCont, tHatM);

                Vec3 derivS = (d3Perp - d2Perp * (3.0 * Vec3.Dot(d1, d2) / speedSq)) / (speedSq * speed);
                Vec3 derivM = (d3MPerp - d2MPerp * (3.0 * Vec3.Dot(d1MCont, d2MCont) / speedMSq)) / (speedMSq * speedM);
                rateErr = Vec3.Distance(derivS, derivM);
            }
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
            MasterPosition = pM,
            ReferenceAxis = orientedN,
            SurfaceNormal = orientedN,
            IsSurfaceTarget = false
        };
    }

    // -------------------------------------------------------------------------
    // Interior Blending & Boundary-Safe Fairing
    // -------------------------------------------------------------------------

    private static void ApplySurfaceInteriorBlending(
        Vec3[,] newCps,
        Vec3[,] origCps,
        int nV,
        int vDeg,
        double[] vKnots,
        int effectiveK,
        int effectiveOppLockRows,
        SymmetryAlignParameters parameters)
    {
        if (!parameters.Blending || parameters.ExtraCvRows <= 0)
            return;

        int firstBlendRow = effectiveK + 1;
        int maxAllowedRow = nV - 1 - effectiveOppLockRows;
        int lastBlendRow = System.Math.Min(effectiveK + parameters.ExtraCvRows, maxAllowedRow);
        if (firstBlendRow > lastBlendRow)
            return;

        var grevilleV = BSplineBasis.ComputeGrevilleAbscissae(nV, vDeg, vKnots);
        double vStart = grevilleV[effectiveK];
        double vEnd = (lastBlendRow + 1 < nV)
            ? grevilleV[lastBlendRow + 1]
            : 1.0 + System.Math.Max(1e-3, grevilleV[nV - 1] - grevilleV[System.Math.Max(0, nV - 2)]);
        double vSpan = System.Math.Max(1e-9, vEnd - vStart);

        double f = System.Math.Clamp(parameters.BlendFactor, -1.0, 1.0);
        double exponent = System.Math.Exp(2.0 * f);

        int nU = newCps.GetLength(0);
        for (int j = firstBlendRow; j <= lastBlendRow; j++)
        {
            double s = System.Math.Clamp((grevilleV[j] - vStart) / vSpan, 0.0, 1.0);
            double w = System.Math.Pow(1.0 - s, exponent);

            for (int i = 0; i < nU; i++)
            {
                Vec3 anchorDelta = newCps[i, effectiveK] - origCps[i, effectiveK];
                newCps[i, j] = origCps[i, j] + anchorDelta * w;
            }
        }
    }

    private static void ApplyCurveInteriorBlending(
        Vec3[] newCps,
        Vec3[] origCps,
        int n,
        int degree,
        double[] knots,
        int effectiveK,
        int effectiveOppLockCount,
        SymmetryAlignParameters parameters)
    {
        if (!parameters.Blending || parameters.ExtraCvRows <= 0)
            return;

        int firstBlendIdx = effectiveK + 1;
        int maxAllowedIdx = n - 1 - effectiveOppLockCount;
        int lastBlendIdx = System.Math.Min(effectiveK + parameters.ExtraCvRows, maxAllowedIdx);
        if (firstBlendIdx > lastBlendIdx)
            return;

        var greville = BSplineBasis.ComputeGrevilleAbscissae(n, degree, knots);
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

    private static void ApplySurfaceInteriorFairing(
        Vec3[,] cps,
        int effectiveK,
        int effectiveOppLockRows,
        double fairingWeight)
    {
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);
        int firstFreeV = effectiveK + 1;
        int lastFreeV = nV - 1 - effectiveOppLockRows;
        if (firstFreeV > lastFreeV)
            return;

        // Smooth each free interior row along U (endpoints pinned) without touching boundary/locked rows.
        if (nU >= 4)
        {
            for (int j = firstFreeV; j <= lastFreeV; j++)
            {
                var row = ExtractRow(cps, j, nU);
                var faired = ApplyPinnedD2Fairing(row, fairingWeight);
                for (int i = 0; i < nU; i++)
                    cps[i, j] = faired[i];
            }
        }

        // Smooth each column along V across the free interior slice (pinning effectiveK and opposite boundary).
        int sliceStart = System.Math.Max(0, firstFreeV - 1);
        int sliceEnd = System.Math.Min(nV - 1, lastFreeV + 1);
        int sliceLen = sliceEnd - sliceStart + 1;
        if (sliceLen >= 4)
        {
            var col = new Vec3[sliceLen];
            for (int i = 0; i < nU; i++)
            {
                for (int k = 0; k < sliceLen; k++)
                    col[k] = cps[i, sliceStart + k];

                var faired = ApplyPinnedD2Fairing(col, fairingWeight);
                for (int j = firstFreeV; j <= lastFreeV; j++)
                    cps[i, j] = faired[j - sliceStart];
            }
        }
    }

    private static void ApplyCurveInteriorFairing(
        Vec3[] cps,
        int effectiveK,
        int effectiveOppLockCount,
        double fairingWeight)
    {
        int n = cps.Length;
        int firstFree = effectiveK + 1;
        int lastFree = n - 1 - effectiveOppLockCount;
        if (firstFree > lastFree)
            return;

        int sliceStart = System.Math.Max(0, firstFree - 1);
        int sliceEnd = System.Math.Min(n - 1, lastFree + 1);
        int sliceLen = sliceEnd - sliceStart + 1;
        if (sliceLen < 4)
            return;

        var slice = new Vec3[sliceLen];
        for (int k = 0; k < sliceLen; k++)
            slice[k] = cps[sliceStart + k];

        var faired = ApplyPinnedD2Fairing(slice, fairingWeight);
        for (int j = firstFree; j <= lastFree; j++)
            cps[j] = faired[j - sliceStart];
    }

    /// <summary>
    /// Solves (I + w * D2^T D2) X = X_0 with start and end points strictly pinned.
    /// </summary>
    private static Vec3[] ApplyPinnedD2Fairing(Vec3[] pts, double fairingWeight)
    {
        int n = pts.Length;
        var res = (Vec3[])pts.Clone();
        if (n < 3 || fairingWeight <= 0.0)
            return res;

        int m = n - 2;
        var aMat = new double[m, m];
        var rhsX = new double[m];
        var rhsY = new double[m];
        var rhsZ = new double[m];

        for (int r = 0; r < m; r++)
        {
            aMat[r, r] = 1.0;
            rhsX[r] = pts[r + 1].X;
            rhsY[r] = pts[r + 1].Y;
            rhsZ[r] = pts[r + 1].Z;
        }

        double wf = fairingWeight;
        Span<int> idx = stackalloc int[3];
        Span<double> coeff = stackalloc double[3] { 1.0, -2.0, 1.0 };

        for (int i = 1; i <= n - 2; i++)
        {
            idx[0] = i - 1;
            idx[1] = i;
            idx[2] = i + 1;

            Vec3 fixedTerm = Vec3.Zero;
            for (int t = 0; t < 3; t++)
            {
                if (idx[t] == 0) fixedTerm += pts[0] * coeff[t];
                else if (idx[t] == n - 1) fixedTerm += pts[n - 1] * coeff[t];
            }

            Vec3 rhs = -fixedTerm;
            for (int ta = 0; ta < 3; ta++)
            {
                int ia = idx[ta];
                if (ia <= 0 || ia >= n - 1) continue;
                int ra = ia - 1;
                double wca = wf * coeff[ta];
                rhsX[ra] += wca * rhs.X;
                rhsY[ra] += wca * rhs.Y;
                rhsZ[ra] += wca * rhs.Z;

                for (int tb = ta; tb < 3; tb++)
                {
                    int ib = idx[tb];
                    if (ib <= 0 || ib >= n - 1) continue;
                    int cb = ib - 1;
                    if (cb >= ra)
                        aMat[ra, cb] += wca * coeff[tb];
                }
            }
        }

        for (int r = 0; r < m; r++)
            for (int c = r + 1; c < m; c++)
                aMat[c, r] = aMat[r, c];

        if (DenseLinearSolver.TryFactorizeCholesky(aMat, out var lower))
        {
            var sx = DenseLinearSolver.SolveCholesky(lower, rhsX);
            var sy = DenseLinearSolver.SolveCholesky(lower, rhsY);
            var sz = DenseLinearSolver.SolveCholesky(lower, rhsZ);
            for (int r = 0; r < m; r++)
                res[r + 1] = new Vec3(sx[r], sy[r], sz[r]);
        }
        return res;
    }

    // -------------------------------------------------------------------------
    // Plane Orientation, Mirroring & Canonical Helpers
    // -------------------------------------------------------------------------

    private static Vec3 OrientNormalIntoSurface(Vec3[,] cps, SymmetryPlaneSpec plane)
    {
        Vec3 n = plane.UnitNormal();
        int nU = cps.GetLength(0);
        int nV = cps.GetLength(1);

        double interiorDot = 0.0;
        for (int i = 0; i < nU; i++)
            for (int j = 1; j < nV; j++)
                interiorDot += Vec3.Dot(cps[i, j] - cps[i, 0], n);

        if (interiorDot < -1e-12)
            return -n;
        if (interiorDot > 1e-12)
            return n;

        double signedDist = 0.0;
        for (int i = 0; i < nU; i++)
            for (int j = 0; j < nV; j++)
                signedDist += Vec3.Dot(cps[i, j] - plane.Origin, n);

        return signedDist < -1e-12 ? -n : n;
    }

    private static Vec3 OrientNormalIntoCurve(Vec3[] cps, SymmetryPlaneSpec plane)
    {
        Vec3 n = plane.UnitNormal();
        double interiorDot = 0.0;
        for (int j = 1; j < cps.Length; j++)
            interiorDot += Vec3.Dot(cps[j] - cps[0], n);

        if (interiorDot < -1e-12)
            return -n;
        if (interiorDot > 1e-12)
            return n;

        double signedDist = 0.0;
        for (int j = 0; j < cps.Length; j++)
            signedDist += Vec3.Dot(cps[j] - plane.Origin, n);

        return signedDist < -1e-12 ? -n : n;
    }

    private static void BuildPlaneOrthonormalBasis(Vec3 unitN, Vec3 hintX, out Vec3 planeX, out Vec3 planeY)
    {
        Vec3 projX = hintX.ProjectOntoPlane(unitN);
        if (!projX.TryUnitize(out planeX))
        {
            Vec3 fallback = System.Math.Abs(Vec3.Dot(unitN, Vec3.XAxis)) < 0.9 ? Vec3.XAxis : Vec3.ZAxis;
            planeX = fallback.ProjectOntoPlane(unitN).UnitizeOrDefault(Vec3.XAxis);
        }
        planeY = Vec3.Cross(unitN, planeX).UnitizeOrDefault(Vec3.ZAxis);
    }

    private static Vec3 ProjectOntoPlane(Vec3 p, Vec3 origin, Vec3 unitN)
        => p - unitN * Vec3.Dot(p - origin, unitN);

    private static Vec3 ProjectVectorOntoPlane(Vec3 v, Vec3 unitN)
        => v - unitN * Vec3.Dot(v, unitN);

    private static BSplineSurfaceData MirrorSurface(BSplineSurfaceData surf, SymmetryPlaneSpec plane)
    {
        int nU = surf.UCount;
        int nV = surf.VCount;
        var mirrored = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
            for (int j = 0; j < nV; j++)
                mirrored[i, j] = plane.MirrorPoint(surf.ControlPoints[i, j]);

        return new BSplineSurfaceData
        {
            UDegree = surf.UDegree,
            VDegree = surf.VDegree,
            UKnots = (double[])surf.UKnots.Clone(),
            VKnots = (double[])surf.VKnots.Clone(),
            ControlPoints = mirrored,
            Weights = surf.Weights != null ? (double[,])surf.Weights.Clone() : null
        };
    }

    private static BSplineCurveData MirrorCurve(BSplineCurveData curve, SymmetryPlaneSpec plane)
    {
        int n = curve.Count;
        var mirrored = new Vec3[n];
        for (int i = 0; i < n; i++)
            mirrored[i] = plane.MirrorPoint(curve.ControlPoints[i]);

        return new BSplineCurveData
        {
            Degree = curve.Degree,
            Knots = (double[])curve.Knots.Clone(),
            ControlPoints = mirrored,
            Weights = curve.Weights != null ? (double[])curve.Weights.Clone() : null
        };
    }

    private static BSplineCurveData ToCanonicalCurve(
        BSplineCurveData input,
        bool alignAtEnd,
        out double origMin,
        out double origMax)
    {
        double[] normKnots = BSplineBasis.NormalizeKnots(input.Knots, input.Degree, input.Count, out origMin, out origMax);
        var cps = (Vec3[])input.ControlPoints.Clone();
        var weights = input.IsRational ? (double[])input.Weights!.Clone() : null;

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

    private static BSplineCurveData FromCanonicalCurve(
        BSplineCurveData canonical,
        bool alignAtEnd,
        double origMin,
        double origMax)
    {
        double[] normKnots = BSplineBasis.NormalizeKnots(canonical.Knots, canonical.Degree, canonical.Count, out _, out _);
        var cps = (Vec3[])canonical.ControlPoints.Clone();
        var weights = canonical.IsRational ? (double[])canonical.Weights!.Clone() : null;

        if (alignAtEnd)
        {
            Array.Reverse(cps);
            if (weights != null) Array.Reverse(weights);
            normKnots = BSplineBasis.ReverseNormalizedKnots(normKnots);
        }

        return new BSplineCurveData
        {
            Degree = canonical.Degree,
            Knots = BSplineBasis.RemapKnots(normKnots, origMin, origMax),
            ControlPoints = cps,
            Weights = weights
        };
    }

    // -------------------------------------------------------------------------
    // Numerical, Structural & Validation Utilities
    // -------------------------------------------------------------------------

    private static bool HasVaryingRowWeightRatio(double[,] weights, int rowA, int rowB)
    {
        int nU = weights.GetLength(0);
        if (nU < 2) return false;
        double refRatio = weights[0, rowB] / System.Math.Max(weights[0, rowA], 1e-14);
        for (int i = 1; i < nU; i++)
        {
            double ratio = weights[i, rowB] / System.Math.Max(weights[i, rowA], 1e-14);
            if (System.Math.Abs(ratio - refRatio) > 1e-10)
                return true;
        }
        return false;
    }

    private static double[] BuildCollocationStations(int nU, int uDeg, double[] uKnots)
    {
        int targetCount = System.Math.Max(33, 8 * nU);
        var pts = new List<double>(targetCount + nU + 2) { 0.0, 1.0 };

        var greville = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, uKnots);
        for (int i = 0; i < greville.Length; i++)
            pts.Add(System.Math.Clamp(greville[i], 0.0, 1.0));

        for (int k = 1; k < targetCount - 1; k++)
            pts.Add((double)k / (targetCount - 1));

        pts.Sort();
        var unique = new List<double>(pts.Count) { 0.0 };
        for (int i = 1; i < pts.Count; i++)
        {
            double val = pts[i];
            if (val > unique[^1] + 1e-6 && val < 1.0 - 1e-6)
                unique.Add(val);
        }
        unique.Add(1.0);
        return unique.ToArray();
    }

    private static double[,] EvaluateBasisTable(double[] stationsU, int nU, int uDeg, double[] uKnots)
    {
        int kCount = stationsU.Length;
        var table = new double[kCount, nU];
        int stride = uDeg + 1;
        Span<double> buf = stride <= 32 ? stackalloc double[stride] : new double[stride];

        for (int s = 0; s < kCount; s++)
        {
            double u = stationsU[s];
            int span = BSplineBasis.FindSpan(nU, uDeg, uKnots, u);
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, uDeg, uKnots, 0, buf);
            int start = span - uDeg;
            for (int j = 0; j <= uDeg; j++)
                table[s, start + j] = buf[j];
        }
        return table;
    }

    private static double[,] EvaluateFirstDerivBasisTable(double[] stationsU, int nU, int uDeg, double[] uKnots)
    {
        int kCount = stationsU.Length;
        var table = new double[kCount, nU];
        int stride = uDeg + 1;
        Span<double> ders = 2 * stride <= 64 ? stackalloc double[2 * stride] : new double[2 * stride];

        for (int s = 0; s < kCount; s++)
        {
            double u = stationsU[s];
            int span = BSplineBasis.FindSpan(nU, uDeg, uKnots, u);
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, uDeg, uKnots, 1, ders);
            int start = span - uDeg;
            for (int j = 0; j <= uDeg; j++)
                table[s, start + j] = ders[stride + j];
        }
        return table;
    }

    private static Vec3[] EvaluateRowCurve(double[,] rowBasis, Vec3[,] cps, int rowIdx, int kCount, int nU)
    {
        var pts = new Vec3[kCount];
        for (int s = 0; s < kCount; s++)
        {
            Vec3 acc = Vec3.Zero;
            for (int i = 0; i < nU; i++)
            {
                double b = rowBasis[s, i];
                if (b != 0.0) acc += cps[i, rowIdx] * b;
            }
            pts[s] = acc;
        }
        return pts;
    }

    private static Vec3[] ExtractRow(Vec3[,] cps, int rowIdx, int nU)
    {
        var row = new Vec3[nU];
        for (int i = 0; i < nU; i++)
            row[i] = cps[i, rowIdx];
        return row;
    }

    private static BSplineSurfaceData EnsureSurfaceCrossRowCount(BSplineSurfaceData surf, int minRows)
    {
        var work = surf;
        if (work.VCount >= minRows)
            return work;

        int missing = minRows - work.VCount;
        int maxElevate = System.Math.Min(11, work.VDegree + missing);
        if (maxElevate > work.VDegree)
            work = BSplineBasis.ElevateSurfaceDegreeV(work, maxElevate);

        int guard = 0;
        while (work.VCount < minRows && guard++ < 16)
        {
            double bestMid = FindWidestSpanMidpoint(work.VKnots, work.VDegree, work.VCount);
            work = BSplineBasis.InsertKnotV(work, bestMid);
        }
        return work;
    }

    private static BSplineCurveData EnsureCurveControlPointCount(BSplineCurveData curve, int minCount)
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
            double bestMid = FindWidestSpanMidpoint(work.Knots, work.Degree, work.Count);
            work = BSplineBasis.InsertKnotCurve(work, bestMid);
        }
        return work;
    }

    private static double FindWidestSpanMidpoint(double[] knots, int degree, int ctrlCount)
    {
        double bestSpan = -1.0;
        double bestMid = 0.5;
        for (int i = degree; i < ctrlCount; i++)
        {
            double span = knots[i + 1] - knots[i];
            if (span > bestSpan)
            {
                bestSpan = span;
                bestMid = 0.5 * (knots[i] + knots[i + 1]);
            }
        }
        return bestMid;
    }

    private static int ResolveEffectiveContinuity(
        int requestedK,
        int count,
        int degree,
        int oppLockCount,
        List<string> warnings,
        out int effectiveOppLock)
    {
        int effectiveK = requestedK;
        int maxByStructure = System.Math.Min(count - 1, degree);
        if (effectiveK > maxByStructure)
        {
            effectiveK = System.Math.Max(0, maxByStructure);
            warnings.Add($"Structure (degree {degree}, count {count}) limits symmetry continuity from G{requestedK} to G{effectiveK}.");
        }

        int maxOpp = System.Math.Max(0, count - (effectiveK + 1));
        if (oppLockCount > maxOpp)
        {
            warnings.Add($"Over-constrained opposite edge: count {count} cannot satisfy both G{effectiveK} and opposite-edge lock ({oppLockCount}); prioritizing symmetry boundary.");
            effectiveOppLock = maxOpp;
        }
        else
        {
            effectiveOppLock = oppLockCount;
        }

        return effectiveK;
    }

    private static AlignBaseArmLengths ComputeSurfaceBaseArmLengths(BSplineSurfaceData canonical)
    {
        int nV = canonical.VCount;

        Vec3 r0s = AlignSolver.EvaluateCanonicalRowPoint(canonical, 0, 0.0);
        Vec3 r0m = AlignSolver.EvaluateCanonicalRowPoint(canonical, 0, 0.5);
        Vec3 r0e = AlignSolver.EvaluateCanonicalRowPoint(canonical, 0, 1.0);

        Vec3 r1s = nV >= 2 ? AlignSolver.EvaluateCanonicalRowPoint(canonical, 1, 0.0) : r0s;
        Vec3 r1m = nV >= 2 ? AlignSolver.EvaluateCanonicalRowPoint(canonical, 1, 0.5) : r0m;
        Vec3 r1e = nV >= 2 ? AlignSolver.EvaluateCanonicalRowPoint(canonical, 1, 1.0) : r0e;

        double s01 = System.Math.Max(Vec3.Distance(r0s, r1s), MinArmLengthFloor);
        double m01 = System.Math.Max(Vec3.Distance(r0m, r1m), MinArmLengthFloor);
        double e01 = System.Math.Max(Vec3.Distance(r0e, r1e), MinArmLengthFloor);

        double s12, m12, e12;
        Vec3 r2s = r1s, r2m = r1m, r2e = r1e;
        if (nV >= 3)
        {
            r2s = AlignSolver.EvaluateCanonicalRowPoint(canonical, 2, 0.0);
            r2m = AlignSolver.EvaluateCanonicalRowPoint(canonical, 2, 0.5);
            r2e = AlignSolver.EvaluateCanonicalRowPoint(canonical, 2, 1.0);
            s12 = System.Math.Max(Vec3.Distance(r1s, r2s), MinArmLengthFloor);
            m12 = System.Math.Max(Vec3.Distance(r1m, r2m), MinArmLengthFloor);
            e12 = System.Math.Max(Vec3.Distance(r1e, r2e), MinArmLengthFloor);
        }
        else
        {
            s12 = s01; m12 = m01; e12 = e01;
        }

        double s23, m23, e23;
        if (nV >= 4)
        {
            Vec3 r3s = AlignSolver.EvaluateCanonicalRowPoint(canonical, 3, 0.0);
            Vec3 r3m = AlignSolver.EvaluateCanonicalRowPoint(canonical, 3, 0.5);
            Vec3 r3e = AlignSolver.EvaluateCanonicalRowPoint(canonical, 3, 1.0);
            s23 = System.Math.Max(Vec3.Distance(r2s, r3s), MinArmLengthFloor);
            m23 = System.Math.Max(Vec3.Distance(r2m, r3m), MinArmLengthFloor);
            e23 = System.Math.Max(Vec3.Distance(r2e, r3e), MinArmLengthFloor);
        }
        else
        {
            s23 = s12; m23 = m12; e23 = e12;
        }

        return new AlignBaseArmLengths(s01, e01, m01, s12, e12, m12, s23, e23, m23);
    }

    private static CurveAlignBaseArmLengths ComputeCurveBaseArmLengths(BSplineCurveData canonical)
    {
        int n = canonical.Count;
        var cps = canonical.ControlPoints;
        double a01 = n >= 2 ? System.Math.Max(Vec3.Distance(cps[0], cps[1]), MinArmLengthFloor) : MinArmLengthFloor;
        double a12 = n >= 3 ? System.Math.Max(Vec3.Distance(cps[1], cps[2]), MinArmLengthFloor) : a01;
        double a23 = n >= 4 ? System.Math.Max(Vec3.Distance(cps[2], cps[3]), MinArmLengthFloor) : a12;
        return new CurveAlignBaseArmLengths(a01, a12, a23);
    }

    private static double ComputeRow0ArcLength(BSplineSurfaceData canonical)
    {
        double len = 0.0;
        for (int i = 1; i < canonical.UCount; i++)
            len += Vec3.Distance(canonical.ControlPoints[i - 1, 0], canonical.ControlPoints[i, 0]);
        return len;
    }

    private static double ComputeCurveControlPolygonLength(BSplineCurveData curve)
    {
        double len = 0.0;
        for (int i = 1; i < curve.Count; i++)
            len += Vec3.Distance(curve.ControlPoints[i - 1], curve.ControlPoints[i]);
        return len;
    }

    private static double GuardG1Scale(double raw)
    {
        if (!double.IsFinite(raw))
            return 1.0;
        if (System.Math.Abs(raw) < MinG1ScaleMagnitude)
            return raw < 0.0 ? -MinG1ScaleMagnitude : MinG1ScaleMagnitude;
        return raw;
    }

    private static double FiniteOrOne(double raw) => double.IsFinite(raw) ? raw : 1.0;

    private static bool ValidateInputSurface(BSplineSurfaceData surf, out string? error)
    {
        if (surf.UDegree < 1 || surf.VDegree < 1)
        {
            error = "Surface degrees must be >= 1.";
            return false;
        }
        if (surf.UCount <= surf.UDegree || surf.VCount <= surf.VDegree)
        {
            error = "Surface control point counts must exceed degrees.";
            return false;
        }
        if (surf.UKnots.Length != surf.UCount + surf.UDegree + 1 ||
            surf.VKnots.Length != surf.VCount + surf.VDegree + 1)
        {
            error = "Surface knot vector lengths must equal ctrlCount + degree + 1.";
            return false;
        }
        if (!AreAllSurfaceControlPointsFinite(surf))
        {
            error = "Input surface contains non-finite control points.";
            return false;
        }
        if (surf.IsRational)
        {
            var w = surf.Weights!;
            if (w.GetLength(0) != surf.UCount || w.GetLength(1) != surf.VCount)
            {
                error = "Rational weights dimensions must match control points.";
                return false;
            }
            for (int i = 0; i < surf.UCount; i++)
            {
                for (int j = 0; j < surf.VCount; j++)
                {
                    if (!(w[i, j] > 1e-12) || double.IsNaN(w[i, j]) || double.IsInfinity(w[i, j]))
                    {
                        error = $"Invalid rational weight at ({i}, {j}): {w[i, j]}.";
                        return false;
                    }
                }
            }
        }
        error = null;
        return true;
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
            error = "Curve knot vector length must equal ctrlCount + degree + 1.";
            return false;
        }
        if (!AreAllCurveControlPointsFinite(curve))
        {
            error = "Input curve contains non-finite control points.";
            return false;
        }
        if (curve.IsRational)
        {
            var w = curve.Weights!;
            if (w.Length != curve.Count)
            {
                error = "Rational curve weights length must match control point count.";
                return false;
            }
            for (int i = 0; i < curve.Count; i++)
            {
                if (!(w[i] > 1e-12) || double.IsNaN(w[i]) || double.IsInfinity(w[i]))
                {
                    error = $"Invalid rational weight at [{i}]: {w[i]}.";
                    return false;
                }
            }
        }
        error = null;
        return true;
    }

    private static bool AreAllSurfaceControlPointsFinite(BSplineSurfaceData surf)
    {
        for (int i = 0; i < surf.UCount; i++)
            for (int j = 0; j < surf.VCount; j++)
                if (!surf.ControlPoints[i, j].IsFinite)
                    return false;
        return true;
    }

    private static bool AreAllCurveControlPointsFinite(BSplineCurveData curve)
    {
        for (int i = 0; i < curve.Count; i++)
            if (!curve.ControlPoints[i].IsFinite)
                return false;
        return true;
    }

    private static SymmetrySurfaceSolveResult FailSurface(string message) => new()
    {
        Success = false,
        ErrorMessage = message
    };

    private static SymmetryCurveSolveResult FailCurve(string message) => new()
    {
        Success = false,
        ErrorMessage = message
    };
}
