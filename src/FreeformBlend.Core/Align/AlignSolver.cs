using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Reusable per-session cache holding precomputed canonical input data, collocation basis tables,
/// and Cholesky factorizations so interactive handle drags solve in under 2 ms.
/// </summary>
public sealed class AlignSolverCache
{
    internal BSplineSurfaceData? LastInputRef;
    internal SurfaceBoundarySide LastSide;
    internal bool LastMakeNonRational;
    internal BSplineSurfaceData? CanonicalBase;
    internal CanonicalSurfaceMapping? Mapping;

    internal ulong MatrixCacheKey;
    internal double[]? StationU;
    internal double[,]? BasisU;
    internal double[,]? CholeskyRow0;
    internal double[,]?[]? CholeskyPriorRow;
    internal double[,]?[]? CholeskyNormalScalar;

    public void Invalidate()
    {
        LastInputRef = null;
        CanonicalBase = null;
        Mapping = null;
        MatrixCacheKey = 0;
        StationU = null;
        BasisU = null;
        CholeskyRow0 = null;
        CholeskyPriorRow = null;
        CholeskyNormalScalar = null;
    }
}

/// <summary>
/// Core NURBS surface edge alignment solver supporting:
/// - Regime A: exact algebraic CV-to-CV continuity (G0/G1/G2/G3) via knot &amp; degree matching on untrimmed iso masters.
/// - Regime B: Explicit Control / fixed-structure decoupled normal-scalar SPD solver with Greville collocation.
/// - Fixed-weight rational NURBS linear quotient-rule solving.
/// - Alias 2026 Position Influence, Lock Position Row, Outer Edge Skew/EdgeAlign, Tangent Balance,
///   AutoScale G2/G3, Partial sub-domain matching, Blending (Extra CV Rows + Blend Factor), and Opposite Edge Lock.
/// </summary>
public static class AlignSolver
{
    private const double MaxSkewRadians = 75.0 * System.Math.PI / 180.0;
    private const double Row12EndpointWeight = 4.0;
    private const double Row3EndpointWeight = 2.0;

    /// <summary>
    /// Solves surface edge alignment on <paramref name="input"/> along <paramref name="side"/> against <paramref name="master"/>.
    /// </summary>
    public static AlignSolveResult Solve(
        BSplineSurfaceData input,
        SurfaceBoundarySide side,
        AlignMasterBoundary master,
        AlignParameters parameters,
        AlignSolverCache? cache = null,
        Vec3? resolvedConstraintVector = null,
        double modelAbsoluteTolerance = 0.001)
    {
        if (input == null)
            return Fail("Input surface cannot be null.");
        if (master == null || master.Samples == null || master.Samples.Length < 2)
            return Fail("Master boundary must contain at least 2 samples.");
        if (parameters == null)
            return Fail("Align parameters cannot be null.");

        var warnings = new List<string>();

        if (!ValidateInputSurface(input, out string? validationErr))
            return Fail(validationErr!);

        // Step 0: Canonicalize input so aligned edge sits at v = 0 on [0, 1] x [0, 1].
        BSplineSurfaceData canonical;
        CanonicalSurfaceMapping mapping;
        if (cache != null && ReferenceEquals(cache.LastInputRef, input) &&
            cache.LastSide == side && cache.LastMakeNonRational == parameters.MakeNonRational &&
            cache.CanonicalBase != null && cache.Mapping != null)
        {
            canonical = CloneSurface(cache.CanonicalBase);
            mapping = cache.Mapping;
        }
        else
        {
            canonical = AlignCanonicalizer.ToCanonical(input, side, out mapping);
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

            if (cache != null)
            {
                cache.LastInputRef = input;
                cache.LastSide = side;
                cache.LastMakeNonRational = parameters.MakeNonRational;
                cache.CanonicalBase = CloneSurface(canonical);
                cache.Mapping = mapping;
                cache.MatrixCacheKey = 0;
            }
        }

        // Check for singular / collapsed aligned boundary edge.
        double edgeChordSpan = ComputeRow0ArcLength(canonical);
        if (edgeChordSpan <= 1e-8)
            return Fail("Aligned input edge is degenerate (zero-length or singular pole edge).");

        // Resolve effective partial range [t0, t1].
        double t0 = parameters.Partial ? System.Math.Clamp(parameters.PartialStart, 0.0, 1.0) : 0.0;
        double t1 = parameters.Partial ? System.Math.Clamp(parameters.PartialEnd, 0.0, 1.0) : 1.0;
        if (t1 < t0) (t0, t1) = (t1, t0);
        if (t1 - t0 < 1e-4)
        {
            double mid = 0.5 * (t0 + t1);
            t0 = System.Math.Clamp(mid - 5e-4, 0.0, 1.0 - 1e-3);
            t1 = System.Math.Clamp(t0 + 1e-3, 1e-3, 1.0);
            warnings.Add("Partial range was nearly zero and has been clamped to a minimum span.");
        }

        int requestedK = master.HasSurface ? (int)parameters.Continuity : 0;
        int oppLockRows = System.Math.Max(0, parameters.OppositeEdgeLock + 1);

        // Apply Explicit Control structural rebuild if requested and dimensions differ.
        // ExplicitU*/ExplicitV* refer to the original input surface's U/V axes; transpose when West/East swaps U <-> V.
        if (parameters.ExplicitControl)
        {
            int? alongDegOpt = mapping.TransposedUV ? parameters.ExplicitVDegree : parameters.ExplicitUDegree;
            int? alongSpansOpt = mapping.TransposedUV ? parameters.ExplicitVSpans : parameters.ExplicitUSpans;
            int? crossDegOpt = mapping.TransposedUV ? parameters.ExplicitUDegree : parameters.ExplicitVDegree;
            int? crossSpansOpt = mapping.TransposedUV ? parameters.ExplicitUSpans : parameters.ExplicitVSpans;

            int targetUDeg = alongDegOpt.HasValue
                ? System.Math.Clamp(alongDegOpt.Value, 1, 11)
                : canonical.UDegree;
            int targetUSpans = alongSpansOpt.HasValue
                ? System.Math.Max(1, alongSpansOpt.Value)
                : canonical.USpans;
            int targetVDeg = crossDegOpt.HasValue
                ? System.Math.Clamp(crossDegOpt.Value, 1, 11)
                : canonical.VDegree;
            int targetVSpans = crossSpansOpt.HasValue
                ? System.Math.Max(1, crossSpansOpt.Value)
                : canonical.VSpans;

            if (targetUDeg != canonical.UDegree || targetUSpans != canonical.USpans ||
                targetVDeg != canonical.VDegree || targetVSpans != canonical.VSpans)
            {
                canonical = BSplineBasis.RebuildSurfaceExplicit(canonical, targetUDeg, targetUSpans, targetVDeg, targetVSpans);
            }
        }

        // Determine if Regime A (Exact Algebraic Structural Matching) is eligible.
        double s1StartCheck = parameters.StartTangentScale;
        double s1EndCheck = parameters.EffectiveEndTangentScale;
        double s2StartCheck = parameters.StartCurvatureScale;
        double s2EndCheck = parameters.EffectiveEndCurvatureScale;
        double s3StartCheck = parameters.StartG3Scale;
        double s3EndCheck = parameters.EffectiveEndG3Scale;

        bool regimeAParamsCompatible =
            !canonical.IsRational &&
            master.UntrimmedStrip != null &&
            parameters.AlignmentType == SurfaceAlignmentType.Edge &&
            !parameters.VectorConstraint &&
            !parameters.LockPositionRow &&
            parameters.StartOuterEdge == AlignOuterEdgeMode.EdgeAlign &&
            parameters.EffectiveEndOuterEdge == AlignOuterEdgeMode.EdgeAlign &&
            System.Math.Abs(parameters.StartSkewAngleDeg) < 1e-6 &&
            System.Math.Abs(parameters.EffectiveEndSkewAngleDeg) < 1e-6 &&
            System.Math.Abs(s1StartCheck - s1EndCheck) < 1e-6 &&
            System.Math.Abs(s2StartCheck - s2EndCheck) < 1e-6 &&
            System.Math.Abs(s3StartCheck - s3EndCheck) < 1e-6;

        // Regime A is eligible when ExplicitControl is OFF (full structural match), OR as an exact
        // zero-structure-change fast path when ExplicitControl is ON with PositionInfluence == 1.0
        // and the surface already matches the Master strip's exact degree/knots/row count.
        bool optimizeCvLayout = parameters.ExplicitControl && parameters.OptimizeCvLayout;
        bool canUseRegimeA = regimeAParamsCompatible &&
            !optimizeCvLayout &&
            (!parameters.ExplicitControl || parameters.PositionInfluence >= 0.999);

        bool usedRegimeA = false;
        BSplineSurfaceData solvedCanonical;
        AlignBaseArmLengths baseArmLengths;
        double[]? diagMasterParams = null;
        double[]? stationsU = null;
        double[]? stationMasterT = null;
        double[] canonicalColumnMasterT;

        if (canUseRegimeA && TrySolveRegimeA(
                canonical, master, parameters, t0, t1, requestedK, oppLockRows, edgeChordSpan,
                allowStructureChange: !parameters.ExplicitControl,
                warnings, out var regimeASurf, out baseArmLengths))
        {
            solvedCanonical = regimeASurf;
            usedRegimeA = true;

            var grevilleU = BSplineBasis.ComputeGrevilleAbscissae(
                solvedCanonical.UCount, solvedCanonical.UDegree, solvedCanonical.UKnots);
            canonicalColumnMasterT = new double[solvedCanonical.UCount];
            for (int i = 0; i < solvedCanonical.UCount; i++)
                canonicalColumnMasterT[i] = t0 + System.Math.Clamp(grevilleU[i], 0.0, 1.0) * (t1 - t0);
        }
        else
        {
            // When Explicit Control is off but Regime A was ineligible (e.g. Start != End scales, Skew, trimmed, rational),
            // still apply Regime A's degree elevation & knot matching along U (if untrimmed non-rational strip exists)
            // and elevate V if needed so continuity + opposite lock fit cleanly without freezing Start/End controls.
            if (!parameters.ExplicitControl)
            {
                if (!canonical.IsRational && master.UntrimmedStrip != null)
                    canonical = MatchStructureToMasterStrip(canonical, master.UntrimmedStrip, parameters, t0, t1);

                canonical = EnsureCrossRowCount(canonical, (requestedK + 1) + oppLockRows);
            }

            baseArmLengths = ComputeBaseArmLengths(canonical);

            solvedCanonical = SolveRegimeB(
                canonical, master, parameters, t0, t1, requestedK, oppLockRows, edgeChordSpan,
                resolvedConstraintVector, modelAbsoluteTolerance, warnings, cache,
                out diagMasterParams, out stationsU, out stationMasterT, out canonicalColumnMasterT);
        }

        // Snapshot canonical base control net (after alignment + blending, before manual Custom CV offsets).
        var canonicalBaseCps = (Vec3[,])solvedCanonical.ControlPoints.Clone();

        // Apply manual Custom (VSR-style) CV offsets and cascading Live Global Boundary Re-Match when present.
        if (parameters.CustomCvOffsets != null && parameters.CustomCvOffsets.Count > 0)
        {
            IReadOnlyList<CvOffsetEntry>? activeOffsets = parameters.CustomCvOffsets;
            if (parameters.CustomCvGridUCount >= 2 && parameters.CustomCvGridVCount >= 2 &&
                (parameters.CustomCvGridUCount != solvedCanonical.UCount ||
                 parameters.CustomCvGridVCount != solvedCanonical.VCount))
            {
                activeOffsets = RemapCustomCvOffsets(
                    activeOffsets,
                    parameters.CustomCvGridUCount,
                    parameters.CustomCvGridVCount,
                    solvedCanonical.UCount,
                    solvedCanonical.VCount,
                    solvedCanonical.UDegree,
                    solvedCanonical.USpans,
                    solvedCanonical.VDegree,
                    solvedCanonical.VSpans,
                    parameters.OppositeEdgeLock);
            }

            if (activeOffsets != null && activeOffsets.Count > 0)
            {
                if (stationsU == null || stationMasterT == null)
                {
                    stationsU = BuildCollocationStations(
                        solvedCanonical.UCount, solvedCanonical.UDegree, solvedCanonical.UKnots);
                    stationMasterT = new double[stationsU.Length];
                    for (int s = 0; s < stationsU.Length; s++)
                        stationMasterT[s] = t0 + stationsU[s] * (t1 - t0);
                }

                ApplyCustomCvOffsets(
                    solvedCanonical,
                    master,
                    parameters,
                    activeOffsets,
                    stationsU,
                    stationMasterT,
                    canonicalColumnMasterT,
                    requestedK);
            }
        }

        if (!AreAllControlPointsFinite(solvedCanonical))
            return Fail("Solver produced non-finite control point coordinates.");

        bool allowReversedTangent = s1StartCheck < 0.0 || s1EndCheck < 0.0;

        // Evaluate real-time diagnostics along the aligned canonical edge (on post-offset final surface).
        var diagnostics = AlignDiagnostics.EvaluateCanonicalBoundary(
            solvedCanonical,
            master,
            t0,
            t1,
            parameters.FlipMasterDirection,
            parameters.FlipMasterNormal,
            stationMasterParams: diagMasterParams,
            sampleCount: diagMasterParams?.Length ?? 65,
            allowReversedTangent: allowReversedTangent,
            flipTangent: parameters.FlipTangent);

        // Restore original (U, V) orientation and original knot domains.
        var restored = AlignCanonicalizer.FromCanonical(solvedCanonical, mapping);

        return new AlignSolveResult
        {
            Success = true,
            Surface = restored,
            Diagnostics = diagnostics,
            BaseArmLengths = baseArmLengths,
            UsedExactRegimeA = usedRegimeA,
            EffectiveAlongDegree = solvedCanonical.UDegree,
            EffectiveAlongSpans = solvedCanonical.USpans,
            EffectiveCrossDegree = solvedCanonical.VDegree,
            EffectiveCrossSpans = solvedCanonical.VSpans,
            Warnings = warnings,
            CanonicalBaseControlPoints = canonicalBaseCps,
            CanonicalSolvedControlPoints = (Vec3[,])solvedCanonical.ControlPoints.Clone(),
            CanonicalColumnMasterT = canonicalColumnMasterT
        };
    }

    // -------------------------------------------------------------------------
    // Regime A: Exact Structural Matching & Algebraic CV-to-CV G0/G1/G2/G3
    // -------------------------------------------------------------------------
    private static bool TrySolveRegimeA(
        BSplineSurfaceData canonical,
        AlignMasterBoundary master,
        AlignParameters parameters,
        double t0,
        double t1,
        int requestedK,
        int oppLockRows,
        double edgeChordSpan,
        bool allowStructureChange,
        List<string> warnings,
        out BSplineSurfaceData solved,
        out AlignBaseArmLengths baseArmLengths)
    {
        solved = canonical;
        baseArmLengths = default;
        var strip = master.UntrimmedStrip!;
        if (strip.Row0 == null || strip.Row0.Length <= strip.AlongDegree)
            return false;

        // Build normalized along-edge knots for the master strip.
        double[] stripKnots = strip.AlongKnots != null && strip.AlongKnots.Length == strip.Row0.Length + strip.AlongDegree + 1
            ? BSplineBasis.NormalizeKnots(strip.AlongKnots, strip.AlongDegree, strip.Row0.Length, out _, out _)
            : BSplineBasis.CreateClampedUniformKnots(strip.AlongDegree, strip.AlongSpans);

        Vec3[] q0 = (Vec3[])strip.Row0.Clone();
        Vec3[]? q1 = strip.Row1 != null ? (Vec3[])strip.Row1.Clone() : null;
        Vec3[]? q2 = strip.Row2 != null ? (Vec3[])strip.Row2.Clone() : null;
        Vec3[]? q3 = strip.Row3 != null ? (Vec3[])strip.Row3.Clone() : null;

        if (parameters.FlipMasterDirection)
        {
            Array.Reverse(q0);
            if (q1 != null) Array.Reverse(q1);
            if (q2 != null) Array.Reverse(q2);
            if (q3 != null) Array.Reverse(q3);
            stripKnots = BSplineBasis.ReverseNormalizedKnots(stripKnots);
        }

        // Lossless partial sub-domain extraction on [t0, t1].
        if (parameters.Partial && (t0 > 1e-6 || t1 < 1.0 - 1e-6))
        {
            BSplineBasis.ExtractCurveSubDomain(q0, strip.AlongDegree, stripKnots, t0, t1, out q0, out var subK);
            if (q1 != null) BSplineBasis.ExtractCurveSubDomain(q1, strip.AlongDegree, stripKnots, t0, t1, out q1, out _);
            if (q2 != null) BSplineBasis.ExtractCurveSubDomain(q2, strip.AlongDegree, stripKnots, t0, t1, out q2, out _);
            if (q3 != null) BSplineBasis.ExtractCurveSubDomain(q3, strip.AlongDegree, stripKnots, t0, t1, out q3, out _);
            stripKnots = subK;
        }

        BSplineSurfaceData work = canonical;
        if (!allowStructureChange)
        {
            // Strict Explicit Control fast-path: only proceed if canonical ALREADY matches Master identically
            // without any degree elevation, knot insertion, or V-row changes.
            if (work.UDegree != strip.AlongDegree ||
                work.UCount != q0.Length ||
                work.VCount < (requestedK + 1) + oppLockRows ||
                !AreKnotsMatching(work.UKnots, stripKnots, 1e-5))
            {
                return false;
            }
        }
        else
        {
            // Ensure cross row count covers continuity + opposite-edge lock.
            work = EnsureCrossRowCount(work, (requestedK + 1) + oppLockRows);

            // Degree-elevate both input and master strip along U to common degree.
            int commonUDeg = System.Math.Max(work.UDegree, strip.AlongDegree);
            if (work.UDegree < commonUDeg)
                work = BSplineBasis.ElevateSurfaceDegreeU(work, commonUDeg);

            if (strip.AlongDegree < commonUDeg)
            {
                BSplineBasis.ElevateCurveDegree(q0, null, strip.AlongDegree, stripKnots, commonUDeg, out q0, out _, out var elevK);
                if (q1 != null) BSplineBasis.ElevateCurveDegree(q1, null, strip.AlongDegree, stripKnots, commonUDeg, out q1, out _, out _);
                if (q2 != null) BSplineBasis.ElevateCurveDegree(q2, null, strip.AlongDegree, stripKnots, commonUDeg, out q2, out _, out _);
                if (q3 != null) BSplineBasis.ElevateCurveDegree(q3, null, strip.AlongDegree, stripKnots, commonUDeg, out q3, out _, out _);
                stripKnots = elevK;
            }

            // Mutual knot refinement along U to common knot vector U*.
            work = BSplineBasis.RefineKnotsU(work, stripKnots, commonUDeg, q0.Length, 1e-5);
            RefineStripRowsToSurfaceKnots(work.UKnots, commonUDeg, work.UCount, ref stripKnots, ref q0, ref q1, ref q2, ref q3);
        }

        if (work.UCount != q0.Length)
            return false;

        int nU = work.UCount;
        int nV = work.VCount;

        // Effective continuity & opposite-lock check.
        int effectiveK = ResolveEffectiveContinuity(requestedK, nV, oppLockRows, warnings, out int effectiveOppLock);

        // Save original CVs after structural elevation/refinement (geometry is identical to original!).
        baseArmLengths = ComputeBaseArmLengths(work);
        var origCps = (Vec3[,])work.ControlPoints.Clone();
        var newCps = (Vec3[,])work.ControlPoints.Clone();

        BSplineBasis.EvaluateStartDerivativeCoefficients(
            nV, work.VDegree, work.VKnots,
            out double c11S, out double c21S, out double c22S,
            out double c31S, out double c32S, out double c33S);

        double c11M = strip.CrossC11;
        double c21M = strip.CrossC21;
        double c22M = strip.CrossC22;
        double c31M = strip.CrossC31;
        double c32M = strip.CrossC32;
        double c33M = strip.CrossC33;

        // Row 0 (Exact G0)
        for (int i = 0; i < nU; i++)
            newCps[i, 0] = q0[i];

        double baseCrossSign = strip.FlipCrossDirection ? -1.0 : 1.0;
        double flipTanSign = parameters.FlipTangent ? -1.0 : 1.0;
        double s1 = GuardG1Scale(parameters.StartTangentScale);
        double s2Raw = double.IsFinite(parameters.StartCurvatureScale) ? parameters.StartCurvatureScale : 1.0;
        double s3Raw = double.IsFinite(parameters.StartG3Scale) ? parameters.StartG3Scale : 1.0;
        double absS1 = System.Math.Abs(s1);
        double effS2 = s2Raw * (parameters.EffectiveAutoScaleG2 ? absS1 : 1.0);
        double effS3 = s3Raw * (parameters.EffectiveAutoScaleG3
            ? absS1 * System.Math.Abs(s2Raw)
            : (parameters.EffectiveAutoScaleG2 ? absS1 : 1.0));

        double alpha0 = 1.0;
        double gamma0 = 0.0;

        // Row 1 (Exact G1, supporting signed s1 < 0 and FlipTangent)
        if (effectiveK >= 1 && q1 != null && c11M > 1e-12 && c11S > 1e-12)
        {
            double num = 0.0, den = 0.0, sumOrig = 0.0, sumMaster = 0.0;
            for (int i = 0; i < nU; i++)
            {
                Vec3 dm1 = (q1[i] - q0[i]) * baseCrossSign;
                Vec3 origLeg = origCps[i, 1] - origCps[i, 0];
                Vec3 outwardM = -dm1 * flipTanSign;
                num += Vec3.Dot(origLeg, outwardM);
                den += dm1.LengthSquared;
                sumOrig += origLeg.Length;
                sumMaster += dm1.Length;
            }

            double ratio = parameters.TangentBalance
                ? (sumMaster > 1e-12 ? sumOrig / sumMaster : 1.0)
                : (den > 1e-12 && num > 1e-12 ? num / den : (sumMaster > 1e-12 ? sumOrig / sumMaster : 1.0));
            ratio = System.Math.Max(ratio, 1e-3);
            alpha0 = ratio * (c11S / c11M) * s1 * flipTanSign;

            double scale1 = alpha0 * (c11M / c11S);
            for (int i = 0; i < nU; i++)
            {
                Vec3 dm1 = (q1[i] - q0[i]) * baseCrossSign;
                newCps[i, 1] = newCps[i, 0] - dm1 * scale1;
            }
        }

        // Row 2 (Exact G2 anchored relative to solved Row 1 along fixed outward direction -dm1 * flipTanSign)
        if (effectiveK >= 2 && q1 != null && q2 != null && c22S > 1e-12)
        {
            var b2 = new Vec3[nU];
            double gNum = 0.0, gDen = 0.0;
            double dirCoeff = c11M / c22S;
            double m1Coeff = alpha0 * alpha0 * c21M + c21S * alpha0 * (c11M / c11S);
            double m2Coeff = alpha0 * alpha0 * c22M;

            for (int i = 0; i < nU; i++)
            {
                Vec3 dm1 = (q1[i] - q0[i]) * baseCrossSign;
                Vec3 dm2 = (q2[i] - q0[i]) * baseCrossSign;
                b2[i] = (dm2 * m2Coeff + dm1 * m1Coeff) / c22S;

                Vec3 outwardUnit = (-dm1 * flipTanSign).UnitizeOrDefault(Vec3.YAxis);
                Vec3 origArm12 = origCps[i, 2] - origCps[i, 1];
                double origArm12OutwardLen = System.Math.Max(
                    Vec3.Dot(origArm12, outwardUnit),
                    System.Math.Max(origArm12.Length * 0.5, 1e-3 * edgeChordSpan));

                // Target Row 2 relative to solved Row 1 along fixed outward direction:
                // effS2 > 0 places Row 2 strictly outward from Row 1; effS2 < 0 folds Row 2 behind Row 1.
                Vec3 d2Target = (newCps[i, 1] - newCps[i, 0]) + outwardUnit * (origArm12OutwardLen * effS2);
                Vec3 basisVec = dm1 * dirCoeff;
                gNum += Vec3.Dot(d2Target - b2[i], basisVec);
                gDen += basisVec.LengthSquared;
            }

            gamma0 = gDen > 1e-12 ? gNum / gDen : 0.0;

            for (int i = 0; i < nU; i++)
            {
                Vec3 dm1 = (q1[i] - q0[i]) * baseCrossSign;
                newCps[i, 2] = newCps[i, 0] + b2[i] + dm1 * (gamma0 * dirCoeff);
            }
        }

        // Row 3 (Exact G3 via Faa di Bruno: S_vvv = -alpha^3 M_www - 3 alpha gamma M_ww + delta M_w,
        // anchored relative to solved Row 2 along fixed outward direction -dm1 * flipTanSign)
        if (effectiveK >= 3 && q1 != null && q2 != null && q3 != null && c33S > 1e-12)
        {
            var b3 = new Vec3[nU];
            double dNum = 0.0, dDen = 0.0;
            double dirCoeff = c11M / c33S;
            double a3 = alpha0 * alpha0 * alpha0;

            for (int i = 0; i < nU; i++)
            {
                Vec3 dm1 = (q1[i] - q0[i]) * baseCrossSign;
                Vec3 dm2 = (q2[i] - q0[i]) * baseCrossSign;
                Vec3 dm3 = (q3[i] - q0[i]) * baseCrossSign;

                Vec3 mww = dm1 * c21M + dm2 * c22M;
                Vec3 mwww = dm1 * c31M + dm2 * c32M + dm3 * c33M;

                Vec3 ds1 = newCps[i, 1] - newCps[i, 0];
                Vec3 ds2 = newCps[i, 2] - newCps[i, 0];

                b3[i] = (-mwww * a3 - mww * (3.0 * alpha0 * gamma0) - ds1 * c31S - ds2 * c32S) / c33S;

                Vec3 outwardUnit = (-dm1 * flipTanSign).UnitizeOrDefault(Vec3.YAxis);
                Vec3 origArm23 = origCps[i, 3] - origCps[i, 2];
                double origArm23OutwardLen = System.Math.Max(
                    Vec3.Dot(origArm23, outwardUnit),
                    System.Math.Max(origArm23.Length * 0.5, 1e-3 * edgeChordSpan));

                Vec3 d3Target = ds2 + outwardUnit * (origArm23OutwardLen * effS3);
                Vec3 basisVec = dm1 * dirCoeff;
                dNum += Vec3.Dot(d3Target - b3[i], basisVec);
                dDen += basisVec.LengthSquared;
            }

            double delta0 = dDen > 1e-12 ? dNum / dDen : 0.0;

            for (int i = 0; i < nU; i++)
            {
                Vec3 dm1 = (q1[i] - q0[i]) * baseCrossSign;
                newCps[i, 3] = newCps[i, 0] + b3[i] + dm1 * (delta0 * dirCoeff);
            }
        }

        // Apply smooth interior blending across ExtraCvRows while respecting opposite-edge lock.
        ApplyInteriorBlending(newCps, origCps, work.VCount, work.VDegree, work.VKnots, effectiveK, effectiveOppLock, parameters);

        solved = new BSplineSurfaceData
        {
            UDegree = work.UDegree,
            VDegree = work.VDegree,
            UKnots = (double[])work.UKnots.Clone(),
            VKnots = (double[])work.VKnots.Clone(),
            ControlPoints = newCps,
            Weights = null
        };
        return true;
    }

    // -------------------------------------------------------------------------
    // Regime B: Explicit Control / Fixed Structure / Trimmed / Rational / Skew
    // -------------------------------------------------------------------------
    private static BSplineSurfaceData SolveRegimeB(
        BSplineSurfaceData canonical,
        AlignMasterBoundary master,
        AlignParameters parameters,
        double t0,
        double t1,
        int requestedK,
        int oppLockRows,
        double edgeChordSpan,
        Vec3? resolvedConstraintVector,
        double modelAbsoluteTolerance,
        List<string> warnings,
        AlignSolverCache? cache,
        out double[] diagMasterParams,
        out double[] stationsUOut,
        out double[] stationMasterTOut,
        out double[] canonicalColumnMasterTOut)
    {
        int nU = canonical.UCount;
        int nV = canonical.VCount;
        int uDeg = canonical.UDegree;
        int vDeg = canonical.VDegree;
        bool isRational = canonical.IsRational;
        var weights = canonical.Weights;

        int effectiveK = ResolveEffectiveContinuity(requestedK, nV, oppLockRows, warnings, out int effectiveOppLock);

        var origCps = (Vec3[,])canonical.ControlPoints.Clone();
        var newCps = (Vec3[,])canonical.ControlPoints.Clone();

        // Build collocation stations (Greville + dense uniform interior samples) and basis matrix.
        var stationsU = BuildCollocationStations(nU, uDeg, canonical.UKnots);
        int kCount = stationsU.Length;
        var basisU = EvaluateBasisTable(stationsU, nU, uDeg, canonical.UKnots);

        // Compute station-to-master parameter correspondence honoring PositionInfluence [0..1] and Partial [t0..t1].
        var stationMasterT = BuildStationMasterParameters(canonical, stationsU, master, t0, t1, parameters);

        // Evaluate master samples at every collocation station.
        var masterSamples = new EdgeSample[kCount];
        for (int s = 0; s < kCount; s++)
            masterSamples[s] = master.EvaluateAt(stationMasterT[s], parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);

        // Precompute rational weight sums w_r(u_s) and effective rational row basis N~_{i,r}(u_s).
        int maxRow = System.Math.Min(3, nV - 1);
        var wRow = new double[maxRow + 1, kCount];
        for (int s = 0; s < kCount; s++)
        {
            for (int r = 0; r <= maxRow; r++)
            {
                if (!isRational || weights == null)
                {
                    wRow[r, s] = 1.0;
                }
                else
                {
                    double sum = 0.0;
                    for (int i = 0; i < nU; i++)
                        sum += basisU[s, i] * weights[i, r];
                    wRow[r, s] = System.Math.Abs(sum) > 1e-14 ? sum : 1.0;
                }
            }
        }

        double[,] GetRowBasis(int row)
        {
            if (!isRational || weights == null)
                return basisU;
            var rb = new double[kCount, nU];
            for (int s = 0; s < kCount; s++)
            {
                double invW0 = 1.0 / wRow[0, s];
                for (int i = 0; i < nU; i++)
                    rb[s, i] = basisU[s, i] * (weights[i, row] * invW0);
            }
            return rb;
        }

        BSplineBasis.EvaluateStartDerivativeCoefficients(
            nV, vDeg, canonical.VKnots,
            out double c11, out double c21, out double c22,
            out double c31, out double c32, out double c33);

        // Precompute boundary weight derivatives at v = 0.
        var w1v = new double[kCount];
        var w2vv = new double[kCount];
        var w3vvv = new double[kCount];
        if (isRational)
        {
            for (int s = 0; s < kCount; s++)
            {
                double dw1 = maxRow >= 1 ? wRow[1, s] - wRow[0, s] : 0.0;
                double dw2 = maxRow >= 2 ? wRow[2, s] - wRow[0, s] : 0.0;
                double dw3 = maxRow >= 3 ? wRow[3, s] - wRow[0, s] : 0.0;
                w1v[s] = c11 * dw1;
                w2vv[s] = c21 * dw1 + c22 * dw2;
                w3vvv[s] = c31 * dw1 + c32 * dw2 + c33 * dw3;
            }
        }

        double fairing = System.Math.Max(0.0, parameters.FairingWeight);

        // Compute Master unit normals at Greville abscissae for decoupled 1D normal-offset solving.
        var grevilleU = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, canonical.UKnots);
        var grevilleNormals = new Vec3[nU];
        canonicalColumnMasterTOut = new double[nU];
        for (int i = 0; i < nU; i++)
        {
            double tG = InterpolateMonotoneTable(stationsU, stationMasterT, System.Math.Clamp(grevilleU[i], 0.0, 1.0));
            canonicalColumnMasterTOut[i] = tG;
            grevilleNormals[i] = master.EvaluateAt(tG, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent)
                .SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        }
        stationsUOut = stationsU;
        stationMasterTOut = stationMasterT;

        // Resolve Edge + Vector constraint mode (fixed direction d or local Greville normals).
        bool isProjectMode = parameters.AlignmentType == SurfaceAlignmentType.Project;
        bool useVectorConstraint = false;
        Vec3[]? constraintMoveDirs = null;
        double vectorConstraintDamping = 0.0;

        if (!isProjectMode && parameters.VectorConstraint && effectiveK >= 1)
        {
            if (parameters.VectorSpec.Mode == AlignVectorMode.Normal)
            {
                useVectorConstraint = true;
                constraintMoveDirs = grevilleNormals;
            }
            else if (resolvedConstraintVector.HasValue && resolvedConstraintVector.Value.TryUnitize(out Vec3 unitD))
            {
                useVectorConstraint = true;
                constraintMoveDirs = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                    constraintMoveDirs[i] = unitD;

                double minAbsDot = 1.0;
                for (int s = 0; s < kCount; s++)
                {
                    double absDot = System.Math.Abs(Vec3.Dot(unitD, masterSamples[s].SurfaceNormal));
                    if (absDot < minAbsDot)
                        minAbsDot = absDot;
                }

                if (minAbsDot < 0.08)
                {
                    warnings.Add("Constraint vector is nearly parallel to the target tangent plane; alignment may be inaccurate.");
                    vectorConstraintDamping = 1e-3 * (1.0 - minAbsDot / 0.08) * kCount;
                }
            }
            else if (parameters.VectorSpec.Mode == AlignVectorMode.Picked)
            {
                warnings.Add("No picked vector set yet; click Pick... to choose a direction.");
            }
        }

        // Degree-adaptive auto-fairing suppresses Runge oscillations on Deg 6..11 multi-segment edges
        // while keeping Deg <= 5 exact-fit accuracy unchanged (Row 0 uses zero-cubic-bias D3 fairing).
        double normalFairing = ComputeAutoFairing(uDeg, nU, fairing);
        double row0AutoD3 = ComputeRow0AutoD3Fairing(uDeg, nU);
        bool optimizeCvLayout = parameters.ExplicitControl && parameters.OptimizeCvLayout;
        double safeDocTol = System.Math.Max(modelAbsoluteTolerance, 1e-5);

        // Check/prepare cached SPD Cholesky factorizations for interactive drag performance.
        ulong matrixKey = ComputeMatrixCacheKey(nU, uDeg, canonical.UKnots, isRational, weights, masterSamples, normalFairing, row0AutoD3, optimizeCvLayout);
        bool cacheHit = cache != null &&
            cache.MatrixCacheKey == matrixKey &&
            cache.CholeskyPriorRow != null &&
            cache.CholeskyNormalScalar != null;
        if (cache != null && !cacheHit)
            cache.CholeskyRow0 = null;

        double[,]?[] cachedPrior = cacheHit
            ? cache!.CholeskyPriorRow!
            : new double[,]?[4];
        double[,]?[] cachedNormal = cacheHit
            ? cache!.CholeskyNormalScalar!
            : new double[,]?[4];

        // ---------------------------------------------------------------------
        // Row 0: G0 Position
        // ---------------------------------------------------------------------
        var rb0 = GetRowBasis(0);
        bool row0Modified = false;
        if (!parameters.LockPositionRow)
        {
            var targetPos = new Vec3[kCount];
            for (int s = 0; s < kCount; s++)
                targetPos[s] = masterSamples[s].Position;

            double[,]? row0FactorIn = cacheHit ? cache!.CholeskyRow0 : null;
            var solvedRow0 = SolvePinnedRowLeastSquares(
                rb0, targetPos, nU,
                pinStart: targetPos[0],
                pinEnd: targetPos[kCount - 1],
                fairingWeight: fairing,
                cachedCholesky: row0FactorIn,
                out var cholesky0,
                autoD3Weight: row0AutoD3);

            if (cache != null && row0FactorIn == null)
                cache.CholeskyRow0 = cholesky0;

            if (optimizeCvLayout && nU >= 3)
            {
                solvedRow0 = OptimizeRow0WithinTolerance(
                    rb0, solvedRow0, master, t0, t1, parameters, stationsU,
                    masterSamples, fairing, row0AutoD3, nU, safeDocTol, out row0Modified);
            }

            for (int i = 0; i < nU; i++)
                newCps[i, 0] = solvedRow0[i];
        }

        // Evaluate solved Row 0 curve S(u_s, 0) at all stations.
        var evalS0 = EvaluateRowCurve(rb0, newCps, 0, kCount, nU);
        if (row0Modified)
        {
            ResyncStationMasterParametersToRow0(
                evalS0, master, t0, t1, parameters, stationsU, stationMasterT,
                masterSamples, grevilleU, grevilleNormals, canonicalColumnMasterTOut);
        }

        // Signed scale parameters along u (only guard exact zero singularity on G1).
        double s1Start = GuardG1Scale(parameters.StartTangentScale);
        double s1End = GuardG1Scale(parameters.EffectiveEndTangentScale);
        double s2Start = double.IsFinite(parameters.StartCurvatureScale) ? parameters.StartCurvatureScale : 1.0;
        double s2End = double.IsFinite(parameters.EffectiveEndCurvatureScale) ? parameters.EffectiveEndCurvatureScale : 1.0;
        double s3Start = double.IsFinite(parameters.StartG3Scale) ? parameters.StartG3Scale : 1.0;
        double s3End = double.IsFinite(parameters.EffectiveEndG3Scale) ? parameters.EffectiveEndG3Scale : 1.0;

        // Fixed outward direction per station in Master tangent plane (always Dot(refDir, CrossTangent) > 0).
        var refDirs = new Vec3[kCount];
        for (int s = 0; s < kCount; s++)
            refDirs[s] = masterSamples[s].CrossTangent;

        // ---------------------------------------------------------------------
        // Row 1: G1 Tangent Plane Continuity (with OuterEdge Skew/EdgeAlign, Tangent Balance, signed scales)
        // ---------------------------------------------------------------------
        var evalSv = new Vec3[kCount];
        if (effectiveK >= 1 && c11 > 1e-12)
        {
            var rb1 = GetRowBasis(1);

            // Compute prior cross-derivative from original leg vectors.
            var origLeg1 = new Vec3[nU];
            for (int i = 0; i < nU; i++)
                origLeg1[i] = origCps[i, 1] - origCps[i, 0];

            var priorSv = new Vec3[kCount];
            double meanPriorLen = 0.0;
            for (int s = 0; s < kCount; s++)
            {
                Vec3 leg = Vec3.Zero;
                for (int i = 0; i < nU; i++)
                    leg += origLeg1[i] * rb1[s, i];
                priorSv[s] = leg * c11;
                meanPriorLen += priorSv[s].Length;
            }
            meanPriorLen /= kCount;

            // Optional Tangent Balance length profile from master untrimmed strip (ignored in Project mode).
            bool useTangentBalance = !isProjectMode && parameters.TangentBalance;
            double[]? masterSpeedProfile = null;
            double masterMeanSpeed = 0.0;
            if (useTangentBalance && master.UntrimmedStrip?.Row1 != null)
            {
                masterSpeedProfile = EvaluateMasterStripSpeedProfile(master.UntrimmedStrip, stationMasterT, parameters.FlipMasterDirection);
                for (int s = 0; s < kCount; s++) masterMeanSpeed += masterSpeedProfile[s];
                masterMeanSpeed /= kCount;
            }

            // Resolve corner adjacent tangents: swap Start/End when master direction is flipped,
            // and ignore master endpoint adjacent tangents when Partial places that end in the master interior.
            Vec3? startAdjTan = parameters.FlipMasterDirection ? master.AdjacentEndTangent : master.AdjacentStartTangent;
            Vec3? endAdjTan = parameters.FlipMasterDirection ? master.AdjacentStartTangent : master.AdjacentEndTangent;
            if (parameters.FlipTangent)
            {
                if (startAdjTan.HasValue) startAdjTan = -startAdjTan.Value;
                if (endAdjTan.HasValue) endAdjTan = -endAdjTan.Value;
            }
            if (parameters.Partial || isProjectMode)
            {
                if (isProjectMode || t0 > 1e-3) startAdjTan = null;
                if (isProjectMode || t1 < 1.0 - 1e-3) endAdjTan = null;
            }

            // Restrict isoparametric cross-flow override to true untrimmed natural surface edges (UntrimmedStrip != null)
            // so interior COS / trimmed curves cleanly preserve Input's natural tangent-plane fan flow (zero jump on Use COS).
            bool hasIsoFlow = master.UntrimmedStrip != null &&
                masterSamples[0].IsoCrossDirection.HasValue &&
                masterSamples[kCount - 1].IsoCrossDirection.HasValue;
            bool anyEdgeAlign =
                parameters.StartOuterEdge == AlignOuterEdgeMode.EdgeAlign ||
                parameters.EffectiveEndOuterEdge == AlignOuterEdgeMode.EdgeAlign;

            // Compute corner departure angles (start & end) in master tangent plane (ignored in Project mode).
            bool useExplicitCornerFlow = !isProjectMode && (
                parameters.StartOuterEdge == AlignOuterEdgeMode.Skew ||
                parameters.EffectiveEndOuterEdge == AlignOuterEdgeMode.Skew ||
                startAdjTan.HasValue ||
                endAdjTan.HasValue ||
                (anyEdgeAlign && hasIsoFlow));

            double startAngle = ComputeCornerTiltAngle(
                masterSamples[0], priorSv[0], startAdjTan,
                parameters.StartOuterEdge, parameters.StartSkewAngleDeg,
                allowIsoFlow: hasIsoFlow);
            double endAngle = ComputeCornerTiltAngle(
                masterSamples[kCount - 1], priorSv[kCount - 1], endAdjTan,
                parameters.EffectiveEndOuterEdge, parameters.EffectiveEndSkewAngleDeg,
                allowIsoFlow: hasIsoFlow);

            double startIsoRef = hasIsoFlow ? ComputeSampleIsoAngle(masterSamples[0]) : 0.0;
            double endIsoRef = hasIsoFlow ? ComputeSampleIsoAngle(masterSamples[kCount - 1]) : 0.0;
            double startPriorRef = ComputePriorAngleInFrame(priorSv[0], masterSamples[0]);
            double endPriorRef = ComputePriorAngleInFrame(priorSv[kCount - 1], masterSamples[kCount - 1]);

            var r1Target = new Vec3[kCount];
            var g1Normal = new double[kCount];

            for (int s = 0; s < kCount; s++)
            {
                double u = stationsU[s];
                EdgeSample ms = masterSamples[s];
                Vec3 n = ms.SurfaceNormal;

                Vec3 refDir;
                if (useExplicitCornerFlow)
                {
                    double theta;
                    if (anyEdgeAlign && hasIsoFlow && ms.IsoCrossDirection.HasValue)
                    {
                        // Track Master's local isoparametric cross flow seamlessly (matching Exact Regime A),
                        // blending any endpoint override delta (e.g. Skew or AdjacentTangent) smoothly across u.
                        double localIso = ComputeSampleIsoAngle(ms);
                        theta = localIso + (1.0 - u) * (startAngle - startIsoRef) + u * (endAngle - endIsoRef);
                    }
                    else
                    {
                        // Preserve Input's natural tangent-plane fan flow across interior stations,
                        // blending endpoint Skew / EdgeAlign deltas smoothly so curved edges never kink internally.
                        double localPrior = ComputePriorAngleInFrame(priorSv[s], ms);
                        theta = localPrior + (1.0 - u) * (startAngle - startPriorRef) + u * (endAngle - endPriorRef);
                    }
                    theta = System.Math.Clamp(theta, -MaxSkewRadians, MaxSkewRadians);
                    refDir = (ms.CrossTangent * System.Math.Cos(theta) + ms.EdgeTangent * System.Math.Sin(theta))
                        .UnitizeOrDefault(ms.CrossTangent);
                }
                else
                {
                    double theta = ComputePriorAngleInFrame(priorSv[s], ms);
                    refDir = (ms.CrossTangent * System.Math.Cos(theta) + ms.EdgeTangent * System.Math.Sin(theta))
                        .UnitizeOrDefault(ms.CrossTangent);
                }
                refDirs[s] = refDir;

                double baseLen = masterSpeedProfile != null && masterMeanSpeed > 1e-12
                    ? (meanPriorLen / masterMeanSpeed) * masterSpeedProfile[s]
                    : System.Math.Max(priorSv[s].Length, 1e-3 * edgeChordSpan);

                // Signed scale s1: s1 < 0 naturally flips svTarget into -refDir (still strictly inside tangent plane).
                double s1 = (1.0 - u) * s1Start + u * s1End;
                Vec3 svTarget = refDir * (baseLen * s1);

                // S_v = c11 * sum(rb1 * P1) + b1, where b1 = -(c11 + w'_v / w0) * S0.
                Vec3 b1 = evalS0[s] * (-(c11 + w1v[s] / wRow[0, s]));
                r1Target[s] = (svTarget - b1) / c11;
                g1Normal[s] = -Vec3.Dot(b1, n) / c11;
            }

            Vec3[] solvedRow1;
            if (useVectorConstraint && constraintMoveDirs != null)
            {
                var baseRow1 = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                {
                    double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                    double s1i = (1.0 - uG) * s1Start + uG * s1End;
                    baseRow1[i] = origCps[i, 1] + (origCps[i, 1] - origCps[i, 0]) * (s1i - 1.0);
                }

                solvedRow1 = SolveConstrainedDirectionRow(
                    rb1, masterSamples, constraintMoveDirs, baseRow1, g1Normal, nU,
                    fairingWeight: normalFairing,
                    extraDamping: vectorConstraintDamping,
                    endpointWeight: Row12EndpointWeight,
                    cachedFactor: null,
                    factorOut: out _);
            }
            else
            {
                // Direct CV-column prior anchored on solved Row 0 eliminates high-degree (Deg 5..11)
                // lateral Bernstein zigzagging and forms clean radiating CV columns.
                var priorRow1 = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                {
                    double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                    Vec3 nI = grevilleNormals[i];
                    Vec3 refDirI = InterpolateUnitVector(stationsU, refDirs, uG, Vec3.YAxis)
                        .ProjectOntoPlane(nI)
                        .UnitizeOrDefault(InterpolateUnitVector(stationsU, refDirs, uG, Vec3.YAxis));

                    double origLenI = System.Math.Max(Vec3.Distance(origCps[i, 1], origCps[i, 0]), 1e-3 * edgeChordSpan);
                    double arm01LenI = (masterSpeedProfile != null && masterMeanSpeed > 1e-12)
                        ? System.Math.Max((meanPriorLen / (c11 * masterMeanSpeed)) * InterpolateScalarTable(stationsU, masterSpeedProfile, uG), 1e-3 * edgeChordSpan)
                        : origLenI;

                    double s1i = (1.0 - uG) * s1Start + uG * s1End;
                    double wScale = (isRational && weights != null && weights[i, 1] > 1e-12)
                        ? (weights[i, 0] / weights[i, 1])
                        : 1.0;

                    priorRow1[i] = newCps[i, 0] + refDirI * (arm01LenI * s1i * wScale);
                }

                if (optimizeCvLayout && nU >= 3)
                    OptimizeRowPriorTangential(priorRow1, newCps, 0, grevilleU, grevilleNormals);

                int factorSlot = isRational ? 1 : 0;
                solvedRow1 = SolveConstrainedDirectionRow(
                    rb1, masterSamples, grevilleNormals, priorRow1, g1Normal, nU,
                    fairingWeight: normalFairing,
                    extraDamping: 0.0,
                    endpointWeight: Row12EndpointWeight,
                    cachedFactor: row0Modified ? null : cachedNormal[factorSlot],
                    factorOut: out var normalFactor1);

                if (!row0Modified)
                    cachedNormal[factorSlot] = normalFactor1;
            }

            for (int i = 0; i < nU; i++)
                newCps[i, 1] = solvedRow1[i];

            // Evaluate exact solved S_v(u_s, 0).
            var evalP1 = EvaluateRowCurve(rb1, newCps, 1, kCount, nU);
            for (int s = 0; s < kCount; s++)
            {
                Vec3 b1 = evalS0[s] * (-(c11 + w1v[s] / wRow[0, s]));
                evalSv[s] = evalP1[s] * c11 + b1;
            }
        }
        else if (nV >= 2)
        {
            var rb1 = GetRowBasis(1);
            var evalP1 = EvaluateRowCurve(rb1, newCps, 1, kCount, nU);
            for (int s = 0; s < kCount; s++)
            {
                Vec3 b1 = evalS0[s] * (-(c11 + w1v[s] / wRow[0, s]));
                evalSv[s] = evalP1[s] * c11 + b1;
            }
        }

        // ---------------------------------------------------------------------
        // Row 2: G2 Curvature Continuity (Exact 2nd Fundamental Form, fixed refDir, Master geodesic bend & signed scales)
        // ---------------------------------------------------------------------
        Vec3[]? masterMwOut = null;
        Vec3[]? masterMwwOut = null;
        Vec3[]? masterMwwwOut = null;
        if (effectiveK >= 2 && master.UntrimmedStrip?.Row2 != null)
        {
            EvaluateMasterStripOutwardDerivatives(
                master.UntrimmedStrip, stationMasterT, parameters.FlipMasterDirection,
                out masterMwOut, out masterMwwOut, out masterMwwwOut,
                flipTangent: parameters.FlipTangent);
        }

        var evalSvv = new Vec3[kCount];
        if (effectiveK >= 2 && c22 > 1e-12)
        {
            var rb1 = GetRowBasis(1);
            var rb2 = GetRowBasis(2);
            var evalP1 = EvaluateRowCurve(rb1, newCps, 1, kCount, nU);

            var origArm12 = new Vec3[nU];
            var origArm01 = new Vec3[nU];
            for (int i = 0; i < nU; i++)
            {
                origArm12[i] = origCps[i, 2] - origCps[i, 1];
                origArm01[i] = origCps[i, 1] - origCps[i, 0];
            }

            var r2Target = new Vec3[kCount];
            var g2Normal = new double[kCount];
            var latBend2 = new Vec3[kCount];
            bool highCurvatureWarned = false;

            for (int s = 0; s < kCount; s++)
            {
                double u = stationsU[s];
                EdgeSample ms = masterSamples[s];
                Vec3 n = ms.SurfaceNormal;
                Vec3 refDir = refDirs[s];

                Vec3 sv = evalSv[s];
                double svLenSq = sv.LengthSquared;
                // Normal curvature is symmetric under sign flip: kappa_n(-t) = kappa_n(t).
                Vec3 curvDir = svLenSq > 1e-10
                    ? sv.ProjectOntoPlane(n).UnitizeOrDefault(refDir)
                    : refDir;
                double kappaN = ms.NormalCurvatureAlong(curvDir);
                double h2 = kappaN * svLenSq;

                if (!highCurvatureWarned && System.Math.Abs(kappaN) * System.Math.Sqrt(svLenSq) > 1.5)
                {
                    warnings.Add("High master curvature relative to surface tangent length; Row 2 may overshoot center of curvature.");
                    highCurvatureWarned = true;
                }

                // S_vv = c22 * sum(rb2 * P2) + b2
                Vec3 b2 = evalP1[s] * c21
                    - evalS0[s] * (c21 + c22 + w2vv[s] / wRow[0, s])
                    - sv * (2.0 * w1v[s] / wRow[0, s]);

                double g2 = (h2 - Vec3.Dot(b2, n)) / c22;
                g2Normal[s] = g2;

                // Tangential prior along FIXED outward refDir (independent of s1 sign):
                // positive effS2 places Row 2 outward from Row 1; negative effS2 folds Row 2 behind Row 1.
                Vec3 arm12 = Vec3.Zero;
                Vec3 arm01 = Vec3.Zero;
                for (int i = 0; i < nU; i++)
                {
                    arm12 += origArm12[i] * rb2[s, i];
                    arm01 += origArm01[i] * rb1[s, i];
                }

                double s1 = (1.0 - u) * s1Start + u * s1End;
                double s2 = (1.0 - u) * s2Start + u * s2End;
                double effS2 = s2 * (parameters.EffectiveAutoScaleG2 ? System.Math.Abs(s1) : 1.0);

                double arm12Len = System.Math.Max(arm12.Length, 1e-3 * edgeChordSpan);
                if (!isProjectMode && parameters.TangentBalance)
                {
                    double orig01Len = arm01.Length;
                    double ratio12 = orig01Len > 1e-9 ? arm12Len / orig01Len : 1.0;
                    arm12Len = System.Math.Max(System.Math.Sqrt(svLenSq) / c11 * ratio12, 1e-3 * edgeChordSpan);
                }

                Vec3 p2Prior = evalP1[s] + refDir * (arm12Len * effS2);

                // Preserve Master's in-plane geodesic bend (lateral acceleration perpendicular to refDir)
                // so Explicit Control follows curved/twisted master ribbons smoothly instead of straightening.
                if (masterMwOut != null && masterMwwOut != null)
                {
                    double mwLen = masterMwOut[s].Length;
                    if (mwLen > 1e-9)
                    {
                        Vec3 latDir = Vec3.Cross(n, refDir).UnitizeOrDefault(ms.EdgeTangent);
                        double alphaSq = svLenSq / (mwLen * mwLen);
                        double targetLatAccel = alphaSq * Vec3.Dot(masterMwwOut[s], latDir);
                        double curLatTerm = Vec3.Dot(b2 + evalP1[s] * c22, latDir);
                        double delta2Lat = (targetLatAccel - curLatTerm) / c22;
                        double maxLat = 2.0 * System.Math.Max(arm12Len * System.Math.Max(System.Math.Abs(effS2), 0.25), edgeChordSpan * 0.25);
                        Vec3 bendVec = latDir * System.Math.Clamp(delta2Lat, -maxLat, maxLat);
                        latBend2[s] = bendVec;
                        p2Prior += bendVec;
                    }
                }

                r2Target[s] = p2Prior + n * (g2 - Vec3.Dot(p2Prior, n));
            }

            Vec3[] solvedRow2;
            if (useVectorConstraint && constraintMoveDirs != null)
            {
                var baseRow2 = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                {
                    double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                    double s1i = (1.0 - uG) * s1Start + uG * s1End;
                    double s2i = (1.0 - uG) * s2Start + uG * s2End;
                    double effS2i = s2i * (parameters.EffectiveAutoScaleG2 ? System.Math.Abs(s1i) : 1.0);
                    baseRow2[i] = origCps[i, 2] + (origCps[i, 2] - origCps[i, 1]) * (effS2i - 1.0);
                }

                solvedRow2 = SolveConstrainedDirectionRow(
                    rb2, masterSamples, constraintMoveDirs, baseRow2, g2Normal, nU,
                    fairingWeight: normalFairing,
                    extraDamping: vectorConstraintDamping,
                    endpointWeight: Row12EndpointWeight,
                    cachedFactor: null,
                    factorOut: out _);
            }
            else
            {
                // Direct CV-column prior anchored on solved Row 1 preserves smooth radiating CV columns.
                var priorRow2 = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                {
                    double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                    Vec3 nI = grevilleNormals[i];
                    Vec3 refDirI = InterpolateUnitVector(stationsU, refDirs, uG, Vec3.YAxis)
                        .ProjectOntoPlane(nI)
                        .UnitizeOrDefault(InterpolateUnitVector(stationsU, refDirs, uG, Vec3.YAxis));

                    double orig12Len = System.Math.Max(Vec3.Distance(origCps[i, 2], origCps[i, 1]), 1e-3 * edgeChordSpan);
                    double arm12LenI = orig12Len;
                    if (!isProjectMode && parameters.TangentBalance)
                    {
                        double orig01Len = Vec3.Distance(origCps[i, 1], origCps[i, 0]);
                        double cur01Len = Vec3.Distance(newCps[i, 1], newCps[i, 0]);
                        double ratio12 = orig01Len > 1e-9 ? orig12Len / orig01Len : 1.0;
                        arm12LenI = System.Math.Max(cur01Len * ratio12, 1e-3 * edgeChordSpan);
                    }

                    double s1i = (1.0 - uG) * s1Start + uG * s1End;
                    double s2i = (1.0 - uG) * s2Start + uG * s2End;
                    double effS2i = s2i * (parameters.EffectiveAutoScaleG2 ? System.Math.Abs(s1i) : 1.0);

                    Vec3 bendI = masterMwOut != null && masterMwwOut != null
                        ? InterpolateVec3Table(stationsU, latBend2, uG)
                        : Vec3.Zero;

                    priorRow2[i] = newCps[i, 1] + refDirI * (arm12LenI * effS2i) + bendI;
                }

                if (optimizeCvLayout && nU >= 3)
                    OptimizeRowPriorTangential(priorRow2, newCps, 1, grevilleU, grevilleNormals);

                int factorSlot = isRational ? 2 : 0;
                solvedRow2 = SolveConstrainedDirectionRow(
                    rb2, masterSamples, grevilleNormals, priorRow2, g2Normal, nU,
                    fairingWeight: normalFairing,
                    extraDamping: 0.0,
                    endpointWeight: Row12EndpointWeight,
                    cachedFactor: row0Modified ? null : cachedNormal[factorSlot],
                    factorOut: out var normalFactor2);

                if (!row0Modified)
                    cachedNormal[factorSlot] = normalFactor2;
            }

            for (int i = 0; i < nU; i++)
                newCps[i, 2] = solvedRow2[i];

            var evalP2 = EvaluateRowCurve(rb2, newCps, 2, kCount, nU);
            for (int s = 0; s < kCount; s++)
            {
                Vec3 b2 = evalP1[s] * c21
                    - evalS0[s] * (c21 + c22 + w2vv[s] / wRow[0, s])
                    - evalSv[s] * (2.0 * w1v[s] / wRow[0, s]);
                evalSvv[s] = evalP2[s] * c22 + b2;
            }
        }

        // ---------------------------------------------------------------------
        // Row 3: G3 Curvature Rate Continuity (Geodesic Torsion + Master geodesic jerk + corner-spike damping)
        // ---------------------------------------------------------------------
        if (effectiveK >= 3 && c33 > 1e-12)
        {
            var rb1 = GetRowBasis(1);
            var rb2 = GetRowBasis(2);
            var rb3 = GetRowBasis(3);
            var evalP1 = EvaluateRowCurve(rb1, newCps, 1, kCount, nU);
            var evalP2 = EvaluateRowCurve(rb2, newCps, 2, kCount, nU);

            var origArm23 = new Vec3[nU];
            var origArm01ForG3 = new Vec3[nU];
            for (int i = 0; i < nU; i++)
            {
                origArm23[i] = origCps[i, 3] - origCps[i, 2];
                origArm01ForG3[i] = origCps[i, 1] - origCps[i, 0];
            }

            var r3Target = new Vec3[kCount];
            var g3Normal = new double[kCount];
            var latBend3 = new Vec3[kCount];

            for (int s = 0; s < kCount; s++)
            {
                double u = stationsU[s];
                EdgeSample ms = masterSamples[s];
                Vec3 n = ms.SurfaceNormal;
                Vec3 refDir = refDirs[s];

                Vec3 sv = evalSv[s];
                Vec3 svv = evalSvv[s];
                double svLenSq = sv.LengthSquared;
                double svLen = System.Math.Sqrt(svLenSq);
                double svLenCube = svLenSq * svLen;

                Vec3 curvDir = svLenSq > 1e-10
                    ? sv.ProjectOntoPlane(n).UnitizeOrDefault(refDir)
                    : refDir;
                double kappaN = ms.NormalCurvatureAlong(curvDir);
                double tauG = AlignMasterBoundary.EvaluateGeodesicTorsion(ms, curvDir);
                // Reversing departure direction flips intrinsic curvature rate: dKappa_n/ds(-t) = -dKappa_n/ds(t).
                double dirSign = Vec3.Dot(sv, ms.CrossTangent) >= 0.0 ? 1.0 : -1.0;

                // Geodesic rate relates to curve derivative via 3 * tau_g * (S_vv . (n x S_v))
                // (1x from S_vv . n_v + 2x from 2 * II(nabla_t t, t)).
                double geodesicTorsionTerm = 3.0 * tauG * Vec3.Dot(svv, Vec3.Cross(n, sv));

                double h3 = (ms.CrossCurvatureRate * dirSign) * svLenCube
                    + 3.0 * kappaN * Vec3.Dot(sv, svv)
                    + geodesicTorsionTerm;

                Vec3 b3 = evalP2[s] * c32
                    + evalP1[s] * c31
                    - evalS0[s] * (c31 + c32 + c33 + w3vvv[s] / wRow[0, s])
                    - sv * (3.0 * w2vv[s] / wRow[0, s])
                    - svv * (3.0 * w1v[s] / wRow[0, s]);

                double g3 = (h3 - Vec3.Dot(b3, n)) / c33;
                g3Normal[s] = g3;

                Vec3 arm23 = Vec3.Zero;
                Vec3 arm01G3 = Vec3.Zero;
                for (int i = 0; i < nU; i++)
                {
                    arm23 += origArm23[i] * rb3[s, i];
                    arm01G3 += origArm01ForG3[i] * rb1[s, i];
                }

                double s1 = (1.0 - u) * s1Start + u * s1End;
                double s2 = (1.0 - u) * s2Start + u * s2End;
                double s3 = (1.0 - u) * s3Start + u * s3End;
                double effS3 = s3 * (parameters.EffectiveAutoScaleG3
                    ? System.Math.Abs(s1) * System.Math.Abs(s2)
                    : (parameters.EffectiveAutoScaleG2 ? System.Math.Abs(s1) : 1.0));

                double arm23Len = System.Math.Max(arm23.Length, 1e-3 * edgeChordSpan);
                if (!isProjectMode && parameters.TangentBalance)
                {
                    double orig01Len = arm01G3.Length;
                    double ratio23 = orig01Len > 1e-9 ? arm23Len / orig01Len : 1.0;
                    arm23Len = System.Math.Max(svLen / c11 * ratio23, 1e-3 * edgeChordSpan);
                }
                Vec3 p3Prior = evalP2[s] + refDir * (arm23Len * effS3);

                // Preserve Master's in-plane geodesic jerk (Faa di Bruno lateral continuation) on curved ribbons.
                if (masterMwOut != null && masterMwwOut != null && masterMwwwOut != null)
                {
                    double mwLen = masterMwOut[s].Length;
                    if (mwLen > 1e-9)
                    {
                        Vec3 latDir = Vec3.Cross(n, refDir).UnitizeOrDefault(ms.EdgeTangent);
                        double alphaSigned = dirSign * (svLen / mwLen);
                        double alphaSq = alphaSigned * alphaSigned;
                        double alphaCube = alphaSq * alphaSigned;
                        double gammaCoeff = 3.0 * alphaSigned * (Vec3.Dot(svv - masterMwwOut[s] * alphaSq, refDir) / mwLen);
                        double targetLatJerk = Vec3.Dot(masterMwwwOut[s] * alphaCube + masterMwwOut[s] * gammaCoeff, latDir);
                        double curLatTerm = Vec3.Dot(b3 + evalP2[s] * c33, latDir);
                        double delta3Lat = (targetLatJerk - curLatTerm) / c33;
                        double maxLat = 2.5 * System.Math.Max(arm23Len * System.Math.Max(System.Math.Abs(effS3), 0.25), edgeChordSpan * 0.25);
                        Vec3 bendVec = latDir * System.Math.Clamp(delta3Lat, -maxLat, maxLat);
                        latBend3[s] = bendVec;
                        p3Prior += bendVec;
                    }
                }

                r3Target[s] = p3Prior + n * (g3 - Vec3.Dot(p3Prior, n));
            }

            Vec3[] solvedRow3;
            if (useVectorConstraint && constraintMoveDirs != null)
            {
                var baseRow3 = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                {
                    double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                    double s1i = (1.0 - uG) * s1Start + uG * s1End;
                    double s2i = (1.0 - uG) * s2Start + uG * s2End;
                    double s3i = (1.0 - uG) * s3Start + uG * s3End;
                    double effS3i = s3i * (parameters.EffectiveAutoScaleG3
                        ? System.Math.Abs(s1i) * System.Math.Abs(s2i)
                        : (parameters.EffectiveAutoScaleG2 ? System.Math.Abs(s1i) : 1.0));
                    baseRow3[i] = origCps[i, 3] + (origCps[i, 3] - origCps[i, 2]) * (effS3i - 1.0);
                }

                solvedRow3 = SolveConstrainedDirectionRow(
                    rb3, masterSamples, constraintMoveDirs, baseRow3, g3Normal, nU,
                    fairingWeight: normalFairing,
                    extraDamping: vectorConstraintDamping,
                    endpointWeight: Row3EndpointWeight,
                    cachedFactor: null,
                    factorOut: out _);
            }
            else
            {
                // Direct CV-column prior anchored on solved Row 2 + degree-adaptive normal fairness.
                var priorRow3 = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                {
                    double uG = System.Math.Clamp(grevilleU[i], 0.0, 1.0);
                    Vec3 nI = grevilleNormals[i];
                    Vec3 refDirI = InterpolateUnitVector(stationsU, refDirs, uG, Vec3.YAxis)
                        .ProjectOntoPlane(nI)
                        .UnitizeOrDefault(InterpolateUnitVector(stationsU, refDirs, uG, Vec3.YAxis));

                    double orig23Len = System.Math.Max(Vec3.Distance(origCps[i, 3], origCps[i, 2]), 1e-3 * edgeChordSpan);
                    double arm23LenI = orig23Len;
                    if (!isProjectMode && parameters.TangentBalance)
                    {
                        double orig01Len = Vec3.Distance(origCps[i, 1], origCps[i, 0]);
                        double cur01Len = Vec3.Distance(newCps[i, 1], newCps[i, 0]);
                        double ratio23 = orig01Len > 1e-9 ? orig23Len / orig01Len : 1.0;
                        arm23LenI = System.Math.Max(cur01Len * ratio23, 1e-3 * edgeChordSpan);
                    }

                    double s1i = (1.0 - uG) * s1Start + uG * s1End;
                    double s2i = (1.0 - uG) * s2Start + uG * s2End;
                    double s3i = (1.0 - uG) * s3Start + uG * s3End;
                    double effS3i = s3i * (parameters.EffectiveAutoScaleG3
                        ? System.Math.Abs(s1i) * System.Math.Abs(s2i)
                        : (parameters.EffectiveAutoScaleG2 ? System.Math.Abs(s1i) : 1.0));

                    Vec3 bendI = masterMwOut != null && masterMwwOut != null && masterMwwwOut != null
                        ? InterpolateVec3Table(stationsU, latBend3, uG)
                        : Vec3.Zero;

                    priorRow3[i] = newCps[i, 2] + refDirI * (arm23LenI * effS3i) + bendI;
                }

                if (optimizeCvLayout && nU >= 3)
                    OptimizeRowPriorTangential(priorRow3, newCps, 2, grevilleU, grevilleNormals);

                const int row3FactorSlot = 3;
                double row3Fairing = nU >= 3 ? System.Math.Max(normalFairing, 1e-4) : normalFairing;
                solvedRow3 = SolveConstrainedDirectionRow(
                    rb3, masterSamples, grevilleNormals, priorRow3, g3Normal, nU,
                    fairingWeight: row3Fairing,
                    extraDamping: 0.0,
                    endpointWeight: Row3EndpointWeight,
                    cachedFactor: row0Modified ? null : cachedNormal[row3FactorSlot],
                    factorOut: out var normalFactor3);

                if (!row0Modified)
                    cachedNormal[row3FactorSlot] = normalFactor3;
            }

            for (int i = 0; i < nU; i++)
                newCps[i, 3] = solvedRow3[i];
        }

        if (cache != null)
        {
            cache.MatrixCacheKey = matrixKey;
            cache.StationU = stationsU;
            cache.BasisU = basisU;
            cache.CholeskyPriorRow = cachedPrior;
            cache.CholeskyNormalScalar = cachedNormal;
        }

        // Apply smooth interior blending across ExtraCvRows while respecting opposite-edge lock.
        ApplyInteriorBlending(newCps, origCps, nV, vDeg, canonical.VKnots, effectiveK, effectiveOppLock, parameters);

        if (optimizeCvLayout)
            OptimizeFreeInteriorRows(newCps, nU, nV, uDeg, canonical.UKnots, vDeg, canonical.VKnots, effectiveK, effectiveOppLock);

        // Interpolate uniform 65-station master correspondence for accurate diagnostics.
        const int diagCount = 65;
        diagMasterParams = new double[diagCount];
        for (int k = 0; k < diagCount; k++)
        {
            double frac = (double)k / (diagCount - 1);
            diagMasterParams[k] = InterpolateMonotoneTable(stationsU, stationMasterT, frac);
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = (double[])canonical.UKnots.Clone(),
            VKnots = (double[])canonical.VKnots.Clone(),
            ControlPoints = newCps,
            Weights = weights != null ? (double[,])weights.Clone() : null
        };
    }

    // -------------------------------------------------------------------------
    // Blending & Opposite-Edge Protection
    // -------------------------------------------------------------------------
    private static void ApplyInteriorBlending(
        Vec3[,] newCps,
        Vec3[,] origCps,
        int nV,
        int vDeg,
        double[] vKnots,
        int effectiveK,
        int effectiveOppLockRows,
        AlignParameters parameters)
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

    // -------------------------------------------------------------------------
    // Linear Solvers (Pinned G0 & Normal-Weighted 3*nU SPD for G1/G2/G3)
    // -------------------------------------------------------------------------
    private static Vec3[] SolvePinnedRowLeastSquares(
        double[,] basis,
        Vec3[] targets,
        int nU,
        Vec3 pinStart,
        Vec3 pinEnd,
        double fairingWeight,
        double[,]? cachedCholesky,
        out double[,]? choleskyOut,
        double autoD3Weight = 0.0)
    {
        choleskyOut = cachedCholesky;
        var ctrl = new Vec3[nU];
        ctrl[0] = pinStart;
        ctrl[nU - 1] = pinEnd;

        if (nU <= 2)
            return ctrl;

        int freeCount = nU - 2;
        int kCount = targets.Length;
        var atbX = new double[freeCount];
        var atbY = new double[freeCount];
        var atbZ = new double[freeCount];
        double[,]? ata = cachedCholesky == null ? new double[freeCount, freeCount] : null;

        for (int s = 0; s < kCount; s++)
        {
            Vec3 rhs = targets[s] - pinStart * basis[s, 0] - pinEnd * basis[s, nU - 1];
            for (int a = 1; a < nU - 1; a++)
            {
                double na = basis[s, a];
                if (na == 0.0) continue;
                int row = a - 1;
                atbX[row] += na * rhs.X;
                atbY[row] += na * rhs.Y;
                atbZ[row] += na * rhs.Z;

                if (ata != null)
                {
                    for (int b = a; b < nU - 1; b++)
                    {
                        double nb = basis[s, b];
                        if (nb == 0.0) continue;
                        ata[row, b - 1] += na * nb;
                    }
                }
            }
        }

        if (fairingWeight > 0.0)
        {
            double wf = fairingWeight * kCount;
            Span<int> idx = stackalloc int[3];
            Span<double> coeff = stackalloc double[3] { 1.0, -2.0, 1.0 };

            for (int i = 1; i <= nU - 2; i++)
            {
                idx[0] = i - 1;
                idx[1] = i;
                idx[2] = i + 1;

                Vec3 fixedTerm = Vec3.Zero;
                for (int t = 0; t < 3; t++)
                {
                    if (idx[t] == 0) fixedTerm += pinStart * coeff[t];
                    else if (idx[t] == nU - 1) fixedTerm += pinEnd * coeff[t];
                }

                Vec3 rhs = -fixedTerm;
                for (int ta = 0; ta < 3; ta++)
                {
                    int ia = idx[ta];
                    if (ia <= 0 || ia >= nU - 1) continue;
                    int r = ia - 1;
                    double wca = wf * coeff[ta];
                    atbX[r] += wca * rhs.X;
                    atbY[r] += wca * rhs.Y;
                    atbZ[r] += wca * rhs.Z;

                    if (ata != null)
                    {
                        for (int tb = ta; tb < 3; tb++)
                        {
                            int ib = idx[tb];
                            if (ib <= 0 || ib >= nU - 1) continue;
                            int c = ib - 1;
                            if (c >= r)
                                ata[r, c] += wca * coeff[tb];
                        }
                    }
                }
            }
        }

        if (autoD3Weight > 0.0 && nU >= 4)
        {
            // 3rd-difference (D3 = [1, -3, 3, -1]) anti-Runge regularization has zero bias on lines,
            // parabolas, and cubics while strongly suppressing alternating high-degree CV zigzags.
            double w3 = autoD3Weight * kCount;
            Span<int> idx3 = stackalloc int[4];
            Span<double> c3 = stackalloc double[4] { 1.0, -3.0, 3.0, -1.0 };

            for (int i = 0; i <= nU - 4; i++)
            {
                idx3[0] = i;
                idx3[1] = i + 1;
                idx3[2] = i + 2;
                idx3[3] = i + 3;

                Vec3 fixedTerm = Vec3.Zero;
                for (int t = 0; t < 4; t++)
                {
                    if (idx3[t] == 0) fixedTerm += pinStart * c3[t];
                    else if (idx3[t] == nU - 1) fixedTerm += pinEnd * c3[t];
                }

                Vec3 rhs = -fixedTerm;
                for (int ta = 0; ta < 4; ta++)
                {
                    int ia = idx3[ta];
                    if (ia <= 0 || ia >= nU - 1) continue;
                    int r = ia - 1;
                    double wca = w3 * c3[ta];
                    atbX[r] += wca * rhs.X;
                    atbY[r] += wca * rhs.Y;
                    atbZ[r] += wca * rhs.Z;

                    if (ata != null)
                    {
                        for (int tb = ta; tb < 4; tb++)
                        {
                            int ib = idx3[tb];
                            if (ib <= 0 || ib >= nU - 1) continue;
                            int c = ib - 1;
                            if (c >= r)
                                ata[r, c] += wca * c3[tb];
                        }
                    }
                }
            }
        }

        double[] solX, solY, solZ;
        if (cachedCholesky != null)
        {
            solX = DenseLinearSolver.SolveCholesky(cachedCholesky, atbX);
            solY = DenseLinearSolver.SolveCholesky(cachedCholesky, atbY);
            solZ = DenseLinearSolver.SolveCholesky(cachedCholesky, atbZ);
        }
        else
        {
            // Symmetrize & add trace-scaled Tikhonov stabilization.
            double trace = 0.0;
            for (int r = 0; r < freeCount; r++)
            {
                trace += ata![r, r];
                for (int c = r + 1; c < freeCount; c++)
                    ata[c, r] = ata[r, c];
            }
            double reg = System.Math.Max(1e-12, 1e-11 * (trace / freeCount));
            for (int r = 0; r < freeCount; r++)
                ata![r, r] += reg;

            if (DenseLinearSolver.TryFactorizeCholesky(ata!, out var lower))
            {
                choleskyOut = lower;
                solX = DenseLinearSolver.SolveCholesky(lower, atbX);
                solY = DenseLinearSolver.SolveCholesky(lower, atbY);
                solZ = DenseLinearSolver.SolveCholesky(lower, atbZ);
            }
            else
            {
                var multi = new double[freeCount, 3];
                for (int r = 0; r < freeCount; r++)
                {
                    multi[r, 0] = atbX[r];
                    multi[r, 1] = atbY[r];
                    multi[r, 2] = atbZ[r];
                }
                var solved = DenseLinearSolver.SolveMultiRhs(ata!, multi);
                solX = new double[freeCount];
                solY = new double[freeCount];
                solZ = new double[freeCount];
                for (int r = 0; r < freeCount; r++)
                {
                    solX[r] = solved[r, 0];
                    solY[r] = solved[r, 1];
                    solZ[r] = solved[r, 2];
                }
            }
        }

        for (int i = 0; i < freeCount; i++)
            ctrl[i + 1] = new Vec3(solX[i], solY[i], solZ[i]);

        return ctrl;
    }

    /// <summary>
    /// Decoupled two-stage normal-scalar CV row solver eliminating along-U tangential CV bunching on crowned/arched surfaces:
    /// Step A: fits smooth 3D prior CVs P_prior to <paramref name="targetPos"/> using equal scalar X/Y/Z basis weights (nU x nU SPD).
    /// Step B: solves 1D scalar normal displacements lambda_i along Greville unit normals n_i (P_i = P_prior_i + lambda_i * n_i)
    /// via an nU x nU SPD system to satisfy P(u_s) . n(u_s) = targetNormalScalar[s] without lateral CV drift.
    /// </summary>
    private static Vec3[] SolveDecoupledNormalRow(
        double[,] basis,
        EdgeSample[] masterSamples,
        Vec3[] grevilleNormals,
        Vec3[] targetPos,
        double[] targetNormalScalar,
        int nU,
        Vec3[] anchorPrevRow,
        double fairingWeight,
        double[,]? cachedPriorFactor,
        double[,]? cachedNormalFactor,
        out double[,]? priorFactorOut,
        out double[,]? normalFactorOut,
        double endpointWeight = Row12EndpointWeight)
    {
        priorFactorOut = cachedPriorFactor;
        normalFactorOut = cachedNormalFactor;
        int kCount = masterSamples.Length;

        // ---------------------------------------------------------------------
        // Step A: Equal-axis scalar B-Spline least squares for smooth 3D prior CVs (nU x nU)
        // ---------------------------------------------------------------------
        var rhsX = new double[nU];
        var rhsY = new double[nU];
        var rhsZ = new double[nU];
        double[,]? aPrior = cachedPriorFactor == null ? new double[nU, nU] : null;

        for (int s = 0; s < kCount; s++)
        {
            double sw = (s == 0 || s == kCount - 1) ? endpointWeight : 1.0;
            Vec3 tgt = targetPos[s];

            for (int i = 0; i < nU; i++)
            {
                double ni = basis[s, i];
                if (ni == 0.0) continue;
                double wni = sw * ni;
                rhsX[i] += wni * tgt.X;
                rhsY[i] += wni * tgt.Y;
                rhsZ[i] += wni * tgt.Z;

                if (aPrior != null)
                {
                    for (int j = i; j < nU; j++)
                    {
                        double nj = basis[s, j];
                        if (nj == 0.0) continue;
                        aPrior[i, j] += wni * nj;
                    }
                }
            }
        }

        if (fairingWeight > 0.0 && nU >= 3)
        {
            double wf = fairingWeight * kCount;
            Span<int> idx = stackalloc int[3];
            Span<double> coeff = stackalloc double[3] { 1.0, -2.0, 1.0 };

            for (int i = 1; i <= nU - 2; i++)
            {
                idx[0] = i - 1;
                idx[1] = i;
                idx[2] = i + 1;

                Vec3 prevDiff2 = anchorPrevRow[i - 1] - anchorPrevRow[i] * 2.0 + anchorPrevRow[i + 1];
                for (int ta = 0; ta < 3; ta++)
                {
                    int ra = idx[ta];
                    double wca = wf * coeff[ta];
                    rhsX[ra] += wca * prevDiff2.X;
                    rhsY[ra] += wca * prevDiff2.Y;
                    rhsZ[ra] += wca * prevDiff2.Z;

                    if (aPrior != null)
                    {
                        for (int tb = ta; tb < 3; tb++)
                        {
                            int cb = idx[tb];
                            aPrior[ra, cb] += wca * coeff[tb];
                        }
                    }
                }
            }
        }

        double[] px, py, pz;
        if (cachedPriorFactor != null)
        {
            px = DenseLinearSolver.SolveCholesky(cachedPriorFactor, rhsX);
            py = DenseLinearSolver.SolveCholesky(cachedPriorFactor, rhsY);
            pz = DenseLinearSolver.SolveCholesky(cachedPriorFactor, rhsZ);
        }
        else
        {
            double trace = 0.0;
            for (int r = 0; r < nU; r++)
            {
                trace += aPrior![r, r];
                for (int c = r + 1; c < nU; c++)
                    aPrior[c, r] = aPrior[r, c];
            }
            double reg = System.Math.Max(1e-12, 1e-10 * (trace / nU));
            for (int r = 0; r < nU; r++)
                aPrior![r, r] += reg;

            if (DenseLinearSolver.TryFactorizeCholesky(aPrior!, out var lower))
            {
                priorFactorOut = lower;
                px = DenseLinearSolver.SolveCholesky(lower, rhsX);
                py = DenseLinearSolver.SolveCholesky(lower, rhsY);
                pz = DenseLinearSolver.SolveCholesky(lower, rhsZ);
            }
            else
            {
                var multi = new double[nU, 3];
                for (int r = 0; r < nU; r++)
                {
                    multi[r, 0] = rhsX[r];
                    multi[r, 1] = rhsY[r];
                    multi[r, 2] = rhsZ[r];
                }
                var solved = DenseLinearSolver.SolveMultiRhs(aPrior!, multi);
                px = new double[nU];
                py = new double[nU];
                pz = new double[nU];
                for (int r = 0; r < nU; r++)
                {
                    px[r] = solved[r, 0];
                    py[r] = solved[r, 1];
                    pz[r] = solved[r, 2];
                }
            }
        }

        var priorCtrl = new Vec3[nU];
        for (int i = 0; i < nU; i++)
            priorCtrl[i] = new Vec3(px[i], py[i], pz[i]);

        // ---------------------------------------------------------------------
        // Step B: 1D Normal Displacement Per CV along Greville Normals (nU x nU SPD)
        // ---------------------------------------------------------------------
        var rhsLambda = new double[nU];
        double[,]? aNorm = cachedNormalFactor == null ? new double[nU, nU] : null;
        Span<double> mRow = nU <= 32 ? stackalloc double[nU] : new double[nU];

        for (int s = 0; s < kCount; s++)
        {
            double sw = (s == 0 || s == kCount - 1) ? endpointWeight : 1.0;
            Vec3 n = masterSamples[s].SurfaceNormal;

            Vec3 pPriorAtS = Vec3.Zero;
            for (int i = 0; i < nU; i++)
            {
                double ni = basis[s, i];
                if (ni == 0.0)
                {
                    mRow[i] = 0.0;
                    continue;
                }
                pPriorAtS += priorCtrl[i] * ni;
                mRow[i] = ni * Vec3.Dot(grevilleNormals[i], n);
            }

            double residual = targetNormalScalar[s] - Vec3.Dot(pPriorAtS, n);

            for (int i = 0; i < nU; i++)
            {
                double mi = mRow[i];
                if (mi == 0.0) continue;
                double wmi = sw * mi;
                rhsLambda[i] += wmi * residual;

                if (aNorm != null)
                {
                    for (int j = i; j < nU; j++)
                    {
                        double mj = mRow[j];
                        if (mj == 0.0) continue;
                        aNorm[i, j] += wmi * mj;
                    }
                }
            }
        }

        if (fairingWeight > 0.0 && nU >= 3 && aNorm != null)
        {
            double wf = fairingWeight * kCount;
            Span<int> idx = stackalloc int[3];
            Span<double> coeff = stackalloc double[3] { 1.0, -2.0, 1.0 };
            for (int i = 1; i <= nU - 2; i++)
            {
                idx[0] = i - 1;
                idx[1] = i;
                idx[2] = i + 1;
                for (int ta = 0; ta < 3; ta++)
                    for (int tb = ta; tb < 3; tb++)
                        aNorm[idx[ta], idx[tb]] += wf * coeff[ta] * coeff[tb];
            }
        }

        double[] lambda;
        if (cachedNormalFactor != null)
        {
            lambda = DenseLinearSolver.SolveCholesky(cachedNormalFactor, rhsLambda);
        }
        else
        {
            double trace = 0.0;
            for (int r = 0; r < nU; r++)
            {
                trace += aNorm![r, r];
                for (int c = r + 1; c < nU; c++)
                    aNorm[c, r] = aNorm[r, c];
            }
            double reg = System.Math.Max(1e-12, 1e-10 * (trace / nU));
            for (int r = 0; r < nU; r++)
                aNorm![r, r] += reg;

            if (DenseLinearSolver.TryFactorizeCholesky(aNorm!, out var lower))
            {
                normalFactorOut = lower;
                lambda = DenseLinearSolver.SolveCholesky(lower, rhsLambda);
            }
            else
            {
                lambda = DenseLinearSolver.Solve(aNorm!, rhsLambda);
            }
        }

        var result = new Vec3[nU];
        for (int i = 0; i < nU; i++)
            result[i] = priorCtrl[i] + grevilleNormals[i] * lambda[i];
        return result;
    }

    /// <summary>
    /// Constrained-direction 1D CV row solver for Alias Edge + Vector mode:
    /// moves each control point strictly along <paramref name="moveDirs"/>[i] from <paramref name="baseCtrl"/>[i]
    /// (P_i = P_base_i + lambda_i * d_i) to satisfy P(u_s) . n(u_s) = targetNormalScalar[s] via an nU x nU SPD system,
    /// preserving the 2D silhouette perpendicular to d_i.
    /// </summary>
    private static Vec3[] SolveConstrainedDirectionRow(
        double[,] basis,
        EdgeSample[] masterSamples,
        Vec3[] moveDirs,
        Vec3[] baseCtrl,
        double[] targetNormalScalar,
        int nU,
        double fairingWeight,
        double extraDamping,
        double endpointWeight,
        double[,]? cachedFactor,
        out double[,]? factorOut)
    {
        factorOut = cachedFactor;
        int kCount = masterSamples.Length;
        var rhsLambda = new double[nU];
        double[,]? aMat = cachedFactor == null ? new double[nU, nU] : null;
        Span<double> mRow = nU <= 32 ? stackalloc double[nU] : new double[nU];

        for (int s = 0; s < kCount; s++)
        {
            double sw = (s == 0 || s == kCount - 1) ? endpointWeight : 1.0;
            Vec3 n = masterSamples[s].SurfaceNormal;

            Vec3 pBaseAtS = Vec3.Zero;
            for (int i = 0; i < nU; i++)
            {
                double ni = basis[s, i];
                if (ni == 0.0)
                {
                    mRow[i] = 0.0;
                    continue;
                }
                pBaseAtS += baseCtrl[i] * ni;
                mRow[i] = ni * Vec3.Dot(moveDirs[i], n);
            }

            double residual = targetNormalScalar[s] - Vec3.Dot(pBaseAtS, n);
            for (int i = 0; i < nU; i++)
            {
                double mi = mRow[i];
                if (mi == 0.0) continue;
                double wmi = sw * mi;
                rhsLambda[i] += wmi * residual;

                if (aMat != null)
                {
                    for (int j = i; j < nU; j++)
                    {
                        double mj = mRow[j];
                        if (mj == 0.0) continue;
                        aMat[i, j] += wmi * mj;
                    }
                }
            }
        }

        if (fairingWeight > 0.0 && nU >= 3 && aMat != null)
        {
            double wf = fairingWeight * kCount;
            Span<int> idx = stackalloc int[3];
            Span<double> coeff = stackalloc double[3] { 1.0, -2.0, 1.0 };
            for (int i = 1; i <= nU - 2; i++)
            {
                idx[0] = i - 1;
                idx[1] = i;
                idx[2] = i + 1;
                for (int ta = 0; ta < 3; ta++)
                    for (int tb = ta; tb < 3; tb++)
                        aMat[idx[ta], idx[tb]] += wf * coeff[ta] * coeff[tb];
            }
        }

        double[] lambda;
        if (cachedFactor != null)
        {
            lambda = DenseLinearSolver.SolveCholesky(cachedFactor, rhsLambda);
        }
        else
        {
            double trace = 0.0;
            for (int r = 0; r < nU; r++)
            {
                trace += aMat![r, r];
                for (int c = r + 1; c < nU; c++)
                    aMat[c, r] = aMat[r, c];
            }

            double reg = System.Math.Max(1e-12, 1e-10 * (trace / nU)) + System.Math.Max(0.0, extraDamping);
            for (int r = 0; r < nU; r++)
                aMat![r, r] += reg;

            if (DenseLinearSolver.TryFactorizeCholesky(aMat!, out var lower))
            {
                factorOut = lower;
                lambda = DenseLinearSolver.SolveCholesky(lower, rhsLambda);
            }
            else
            {
                lambda = DenseLinearSolver.Solve(aMat!, rhsLambda);
            }
        }

        var result = new Vec3[nU];
        for (int i = 0; i < nU; i++)
            result[i] = baseCtrl[i] + moveDirs[i] * lambda[i];
        return result;
    }

    private static double ComputeAutoFairing(int alongDeg, int nU, double userFairing)
    {
        double baseF = System.Math.Max(0.0, userFairing);
        if (nU < 3 || alongDeg <= 5)
            return baseF;

        double autoFloor = alongDeg switch
        {
            6 => 5e-5,
            7 => 1.5e-4,
            8 => 3e-4,
            _ => 6e-4
        };
        return System.Math.Max(baseF, autoFloor);
    }

    private static double ComputeRow0AutoD3Fairing(int alongDeg, int nU)
    {
        if (nU < 4 || alongDeg <= 5)
            return 0.0;

        return alongDeg switch
        {
            6 => 1e-5,
            7 => 4e-5,
            8 => 1e-4,
            _ => 2.5e-4
        };
    }

    private static double[] BuildArcLengthUniformMasterParameters(
        AlignMasterBoundary master,
        double[] stationsU,
        double t0,
        double t1,
        AlignParameters parameters)
    {
        const int polyN = 129;
        var masterPts = new Vec3[polyN];
        var masterArc = new double[polyN];
        for (int m = 0; m < polyN; m++)
        {
            double frac = (double)m / (polyN - 1);
            double tm = t0 + frac * (t1 - t0);
            masterPts[m] = master.EvaluateAt(tm, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent).Position;
            masterArc[m] = m == 0 ? 0.0 : masterArc[m - 1] + Vec3.Distance(masterPts[m - 1], masterPts[m]);
        }

        double totalMasterArc = masterArc[polyN - 1];
        int kCount = stationsU.Length;
        var result = new double[kCount];
        if (totalMasterArc > 1e-12)
        {
            for (int s = 1; s < kCount - 1; s++)
            {
                double tau = InvertArcLength(masterArc, stationsU[s] * totalMasterArc);
                result[s] = t0 + System.Math.Clamp(tau, 0.0, 1.0) * (t1 - t0);
            }
        }
        else
        {
            for (int s = 1; s < kCount - 1; s++)
                result[s] = t0 + stationsU[s] * (t1 - t0);
        }

        result[0] = t0;
        result[kCount - 1] = t1;
        return result;
    }

    /// <summary>
    /// Uniformizes Row 0 via two Class-A stages while guaranteeing strict G0 distance and tangent-plane
    /// tilt budgets against the master curve:
    /// Stage A: zero-distortion arc-length reparameterization along the master edge.
    /// Stage B: anti-Runge D2/D3 fairing polish bounded by both document tolerance and tilt budget.
    /// </summary>
    private static Vec3[] OptimizeRow0WithinTolerance(
        double[,] rb0,
        Vec3[] solvedRow0,
        AlignMasterBoundary master,
        double t0,
        double t1,
        AlignParameters parameters,
        double[] stationsU,
        EdgeSample[] masterSamples,
        double fairingWeight,
        double row0AutoD3,
        int nU,
        double docTol,
        out bool modified)
    {
        modified = false;
        if (nU < 3 || masterSamples.Length < 2)
            return solvedRow0;

        int kCount = stationsU.Length;
        double[] uniformT = BuildArcLengthUniformMasterParameters(master, stationsU, t0, t1, parameters);
        var uniformTargets = new Vec3[kCount];
        var uniformSamples = new EdgeSample[kCount];
        for (int s = 0; s < kCount; s++)
        {
            EdgeSample ms = master.EvaluateAt(uniformT[s], parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);
            uniformSamples[s] = ms;
            uniformTargets[s] = ms.Position;
        }

        ComputeCurveDeviationAndTilt(rb0, solvedRow0, masterSamples, out double baseErr, out double baseTiltDeg);
        double g0Limit = baseErr <= docTol ? docTol * 0.95 : baseErr + docTol * 0.5;
        double tiltLimitDeg = System.Math.Max(baseTiltDeg + 0.05, 0.08);

        // Stage A: Arc-length uniform reparameterization.
        Vec3[] uniformExactRow0 = SolvePinnedRowLeastSquares(
            rb0, uniformTargets, nU,
            pinStart: uniformTargets[0],
            pinEnd: uniformTargets[kCount - 1],
            fairingWeight: fairingWeight,
            cachedCholesky: null,
            out _,
            autoD3Weight: row0AutoD3);

        Vec3[] workBase = solvedRow0;
        ComputeCurveDeviationAndTilt(rb0, uniformExactRow0, uniformSamples, out double exactErr, out double exactTiltDeg);
        if (exactErr <= g0Limit && exactTiltDeg <= tiltLimitDeg)
        {
            workBase = uniformExactRow0;
            modified = true;
        }
        else
        {
            var probe = new Vec3[nU];
            double lo = 0.0;
            double hi = 1.0;
            for (int iter = 0; iter < 12; iter++)
            {
                double mid = 0.5 * (lo + hi);
                for (int i = 0; i < nU; i++)
                    probe[i] = solvedRow0[i] + (uniformExactRow0[i] - solvedRow0[i]) * mid;

                ComputeCurveDeviationAndTilt(rb0, probe, uniformSamples, out double pErr, out double pTilt);
                if (pErr <= g0Limit && pTilt <= tiltLimitDeg)
                    lo = mid;
                else
                    hi = mid;
            }

            if (lo > 1e-3)
            {
                var blendedA = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                    blendedA[i] = solvedRow0[i] + (uniformExactRow0[i] - solvedRow0[i]) * lo;
                workBase = blendedA;
                modified = true;
            }
        }

        // Stage B: Anti-Runge D2/D3 polish bounded strictly by tolerance and tangent-plane tilt.
        Vec3[] uniformSmoothRow0 = SolvePinnedRowLeastSquares(
            rb0, uniformTargets, nU,
            pinStart: uniformTargets[0],
            pinEnd: uniformTargets[kCount - 1],
            fairingWeight: System.Math.Max(fairingWeight, 2e-4),
            cachedCholesky: null,
            out _,
            autoD3Weight: System.Math.Max(row0AutoD3, 1e-3));

        ComputeCurveDeviationAndTilt(rb0, uniformSmoothRow0, uniformSamples, out double smoothErr, out double smoothTiltDeg);
        if (smoothErr <= g0Limit && smoothTiltDeg <= tiltLimitDeg)
        {
            modified = true;
            return uniformSmoothRow0;
        }

        var probeB = new Vec3[nU];
        double bLo = 0.0;
        double bHi = 1.0;
        for (int iter = 0; iter < 10; iter++)
        {
            double mid = 0.5 * (bLo + bHi);
            for (int i = 0; i < nU; i++)
                probeB[i] = workBase[i] + (uniformSmoothRow0[i] - workBase[i]) * mid;

            ComputeCurveDeviationAndTilt(rb0, probeB, uniformSamples, out double pErr, out double pTilt);
            if (pErr <= g0Limit && pTilt <= tiltLimitDeg)
                bLo = mid;
            else
                bHi = mid;
        }

        if (bLo > 1e-3)
        {
            var blendedB = new Vec3[nU];
            for (int i = 0; i < nU; i++)
                blendedB[i] = workBase[i] + (uniformSmoothRow0[i] - workBase[i]) * bLo;
            modified = true;
            return blendedB;
        }

        return workBase;
    }

    private static void ComputeCurveDeviationAndTilt(
        double[,] rb0,
        Vec3[] row0Cps,
        EdgeSample[] masterSamples,
        out double maxDist,
        out double maxTiltDeg)
    {
        int kCount = rb0.GetLength(0);
        int nU = row0Cps.Length;
        int mCount = masterSamples.Length;
        var curvePts = new Vec3[kCount];
        double maxDistSq = 0.0;
        var nearestSegIdx = new int[kCount];

        for (int s = 0; s < kCount; s++)
        {
            Vec3 p = Vec3.Zero;
            for (int i = 0; i < nU; i++)
            {
                double b = rb0[s, i];
                if (b != 0.0) p += row0Cps[i] * b;
            }
            curvePts[s] = p;

            double bestSq = double.PositiveInfinity;
            int bestJ = 0;
            for (int j = 0; j < mCount - 1; j++)
            {
                Vec3 a = masterSamples[j].Position;
                Vec3 b = masterSamples[j + 1].Position;
                Vec3 ab = b - a;
                double abLenSq = ab.LengthSquared;
                double t = abLenSq > 1e-18
                    ? System.Math.Clamp(Vec3.Dot(p - a, ab) / abLenSq, 0.0, 1.0)
                    : 0.0;
                double dSq = (p - (a + ab * t)).LengthSquared;
                if (dSq < bestSq)
                {
                    bestSq = dSq;
                    bestJ = j;
                }
            }

            nearestSegIdx[s] = bestJ;
            if (bestSq > maxDistSq)
                maxDistSq = bestSq;
        }

        maxDist = System.Math.Sqrt(maxDistSq);
        maxTiltDeg = 0.0;
        for (int s = 1; s < kCount - 1; s++)
        {
            EdgeSample ms = masterSamples[nearestSegIdx[s]];
            if (!ms.HasSurface)
                continue;

            Vec3 tan = curvePts[s + 1] - curvePts[s - 1];
            if (!tan.TryUnitize(out Vec3 uTan))
                continue;

            double sinTilt = System.Math.Clamp(System.Math.Abs(Vec3.Dot(uTan, ms.SurfaceNormal)), 0.0, 1.0);
            double tiltDeg = System.Math.Asin(sinTilt) * (180.0 / System.Math.PI);
            if (tiltDeg > maxTiltDeg)
                maxTiltDeg = tiltDeg;
        }
    }

    private static void ResyncStationMasterParametersToRow0(
        Vec3[] evalS0,
        AlignMasterBoundary master,
        double t0,
        double t1,
        AlignParameters parameters,
        double[] stationsU,
        double[] stationMasterT,
        EdgeSample[] masterSamples,
        double[] grevilleU,
        Vec3[] grevilleNormals,
        double[] canonicalColumnMasterTOut)
    {
        const int tableN = 129;
        var tableT = new double[tableN];
        var tablePts = new Vec3[tableN];
        for (int m = 0; m < tableN; m++)
        {
            double frac = (double)m / (tableN - 1);
            double tm = t0 + frac * (t1 - t0);
            tableT[m] = tm;
            tablePts[m] = master.EvaluateAt(tm, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent).Position;
        }

        int kCount = stationsU.Length;
        double prevT = t0;
        int prevIdx = 0;

        for (int s = 1; s < kCount - 1; s++)
        {
            Vec3 pt = evalS0[s];
            int bestIdx = prevIdx;
            double bestDistSq = double.PositiveInfinity;
            for (int m = prevIdx; m < tableN; m++)
            {
                double dSq = (pt - tablePts[m]).LengthSquared;
                if (dSq < bestDistSq)
                {
                    bestDistSq = dSq;
                    bestIdx = m;
                }
            }

            prevIdx = bestIdx;
            double bestT = System.Math.Clamp(tableT[bestIdx], prevT, t1);

            // Two quick Gauss-Newton polish steps.
            for (int iter = 0; iter < 2; iter++)
            {
                double h = System.Math.Max(1e-5, 1e-4 * (t1 - t0));
                double tA = System.Math.Max(prevT, bestT - h);
                double tB = System.Math.Min(t1, bestT + h);
                if (tB - tA <= 1e-12) break;

                Vec3 pMid = master.EvaluateAt(bestT, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent).Position;
                Vec3 pA = master.EvaluateAt(tA, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent).Position;
                Vec3 pB = master.EvaluateAt(tB, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent).Position;
                Vec3 dp = (pB - pA) / (tB - tA);
                double dpLenSq = dp.LengthSquared;
                if (dpLenSq <= 1e-18) break;

                double nextT = System.Math.Clamp(bestT + Vec3.Dot(pt - pMid, dp) / dpLenSq, prevT, t1);
                Vec3 pNext = master.EvaluateAt(nextT, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent).Position;
                if ((pt - pNext).LengthSquared < bestDistSq)
                {
                    bestDistSq = (pt - pNext).LengthSquared;
                    bestT = nextT;
                }
                else
                {
                    break;
                }
            }

            stationMasterT[s] = bestT;
            prevT = bestT;
        }

        stationMasterT[0] = t0;
        stationMasterT[kCount - 1] = t1;

        for (int s = 0; s < kCount; s++)
            masterSamples[s] = master.EvaluateAt(stationMasterT[s], parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);

        for (int i = 0; i < grevilleU.Length; i++)
        {
            double tG = InterpolateMonotoneTable(stationsU, stationMasterT, System.Math.Clamp(grevilleU[i], 0.0, 1.0));
            canonicalColumnMasterTOut[i] = tG;
            grevilleNormals[i] = master.EvaluateAt(tG, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent)
                .SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
        }
    }

    /// <summary>
    /// Smoothly uniformizes interior prior CV column arm lengths and along-U tangent-plane spacing
    /// (endpoints pinned) prior to 1D normal projection so G1/G2/G3 continuity stays exact.
    /// </summary>
    private static void OptimizeRowPriorTangential(
        Vec3[] priorRow,
        Vec3[,] cps,
        int prevRowIdx,
        double[] grevilleU,
        Vec3[] grevilleNormals)
    {
        int nU = priorRow.Length;
        if (nU < 3)
            return;

        // Pass 1: Smooth cross-arm lengths across interior columns while keeping Start/End scales exact.
        var armLens = new double[nU];
        var armDirs = new Vec3[nU];
        for (int i = 0; i < nU; i++)
        {
            Vec3 arm = priorRow[i] - cps[i, prevRowIdx];
            double len = arm.Length;
            armLens[i] = len;
            armDirs[i] = len > 1e-12 ? arm / len : Vec3.YAxis;
        }

        var nextLens = new double[nU];
        for (int pass = 0; pass < 4; pass++)
        {
            nextLens[0] = armLens[0];
            nextLens[nU - 1] = armLens[nU - 1];
            for (int i = 1; i < nU - 1; i++)
            {
                double denom = System.Math.Max(grevilleU[i + 1] - grevilleU[i - 1], 1e-9);
                double r = System.Math.Clamp((grevilleU[i] - grevilleU[i - 1]) / denom, 0.0, 1.0);
                double targetLen = armLens[i - 1] * (1.0 - r) + armLens[i + 1] * r;
                nextLens[i] = armLens[i] + (targetLen - armLens[i]) * 0.45;
            }
            (armLens, nextLens) = (nextLens, armLens);
        }

        for (int i = 1; i < nU - 1; i++)
            priorRow[i] = cps[i, prevRowIdx] + armDirs[i] * armLens[i];

        // Pass 2: Greville-weighted along-U relaxation strictly inside each CV's local master tangent plane.
        var curr = priorRow;
        var next = new Vec3[nU];
        for (int pass = 0; pass < 5; pass++)
        {
            next[0] = curr[0];
            next[nU - 1] = curr[nU - 1];
            for (int i = 1; i < nU - 1; i++)
            {
                double denom = System.Math.Max(grevilleU[i + 1] - grevilleU[i - 1], 1e-9);
                double r = System.Math.Clamp((grevilleU[i] - grevilleU[i - 1]) / denom, 0.0, 1.0);
                Vec3 target = curr[i - 1] * (1.0 - r) + curr[i + 1] * r;
                Vec3 delta = target - curr[i];
                delta -= grevilleNormals[i] * Vec3.Dot(delta, grevilleNormals[i]);
                next[i] = curr[i] + delta * 0.45;
            }
            Array.Copy(next, curr, nU);
        }
    }

    /// <summary>
    /// Applies 2D Greville-weighted harmonic relaxation to unlocked interior rows strictly between
    /// the solved continuity band (effectiveK) and the opposite boundary (nV - 1).
    /// </summary>
    private static void OptimizeFreeInteriorRows(
        Vec3[,] cps,
        int nU,
        int nV,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots,
        int effectiveK,
        int effectiveOppLockRows)
    {
        int firstFreeRow = effectiveK + 1;
        int lastFreeRow = System.Math.Min(nV - 2, nV - 1 - effectiveOppLockRows);
        if (firstFreeRow > lastFreeRow || nU < 2)
            return;

        var gU = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, uKnots);
        var gV = BSplineBasis.ComputeGrevilleAbscissae(nV, vDeg, vKnots);
        var buffer = (Vec3[,])cps.Clone();

        for (int pass = 0; pass < 4; pass++)
        {
            for (int j = firstFreeRow; j <= lastFreeRow; j++)
            {
                double dvDenom = System.Math.Max(gV[j + 1] - gV[j - 1], 1e-9);
                double rV = System.Math.Clamp((gV[j] - gV[j - 1]) / dvDenom, 0.0, 1.0);

                for (int i = 0; i < nU; i++)
                {
                    Vec3 targetV = cps[i, j - 1] * (1.0 - rV) + cps[i, j + 1] * rV;
                    Vec3 target;
                    if (i > 0 && i < nU - 1)
                    {
                        double duDenom = System.Math.Max(gU[i + 1] - gU[i - 1], 1e-9);
                        double rU = System.Math.Clamp((gU[i] - gU[i - 1]) / duDenom, 0.0, 1.0);
                        Vec3 targetU = cps[i - 1, j] * (1.0 - rU) + cps[i + 1, j] * rU;
                        target = (targetU + targetV) * 0.5;
                    }
                    else
                    {
                        target = targetV;
                    }

                    buffer[i, j] = cps[i, j] + (target - cps[i, j]) * 0.45;
                }
            }

            for (int j = firstFreeRow; j <= lastFreeRow; j++)
                for (int i = 0; i < nU; i++)
                    cps[i, j] = buffer[i, j];
        }
    }

    private static double InterpolateScalarTable(double[] xs, double[] ys, double x)
    {
        int n = xs.Length;
        if (n == 0) return 0.0;
        if (n == 1 || x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n - 1];

        int lo = 0, hi = n - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (xs[mid] <= x) lo = mid;
            else hi = mid;
        }

        double span = xs[hi] - xs[lo];
        double alpha = span > 1e-14 ? (x - xs[lo]) / span : 0.0;
        return ys[lo] + (ys[hi] - ys[lo]) * alpha;
    }

    private static Vec3 InterpolateVec3Table(double[] xs, Vec3[] vs, double x)
    {
        int n = xs.Length;
        if (n == 0) return Vec3.Zero;
        if (n == 1 || x <= xs[0]) return vs[0];
        if (x >= xs[n - 1]) return vs[n - 1];

        int lo = 0, hi = n - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (xs[mid] <= x) lo = mid;
            else hi = mid;
        }

        double span = xs[hi] - xs[lo];
        double alpha = span > 1e-14 ? (x - xs[lo]) / span : 0.0;
        return Vec3.Lerp(vs[lo], vs[hi], alpha);
    }

    private static Vec3 InterpolateUnitVector(double[] xs, Vec3[] vs, double x, Vec3 fallback)
    {
        return InterpolateVec3Table(xs, vs, x).UnitizeOrDefault(fallback);
    }

    private static bool AreKnotsMatching(double[] a, double[] b, double tol)
    {
        if (a.Length != b.Length)
            return false;
        for (int i = 0; i < a.Length; i++)
        {
            if (System.Math.Abs(a[i] - b[i]) > tol)
                return false;
        }
        return true;
    }

    // -------------------------------------------------------------------------
    // Geometry & Parameterization Helpers
    // -------------------------------------------------------------------------
    private static double[] BuildStationMasterParameters(
        BSplineSurfaceData canonical,
        double[] stationsU,
        AlignMasterBoundary master,
        double t0,
        double t1,
        AlignParameters parameters)
    {
        int kCount = stationsU.Length;
        double eta = System.Math.Clamp(parameters.PositionInfluence, 0.0, 1.0);
        var result = new double[kCount];

        if (eta >= 1.0 - 1e-9)
        {
            for (int s = 0; s < kCount; s++)
                result[s] = t0 + stationsU[s] * (t1 - t0);
            return result;
        }

        // Build dense polyline along the active master segment [t0, t1].
        const int polyN = 129;
        var masterPts = new Vec3[polyN];
        var masterArc = new double[polyN];
        for (int m = 0; m < polyN; m++)
        {
            double frac = (double)m / (polyN - 1);
            double tm = t0 + frac * (t1 - t0);
            masterPts[m] = master.EvaluateAt(tm, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent).Position;
            masterArc[m] = m == 0 ? 0.0 : masterArc[m - 1] + Vec3.Distance(masterPts[m - 1], masterPts[m]);
        }
        double totalMasterArc = masterArc[polyN - 1];

        // Evaluate input original boundary positions & arc length at stationsU.
        var inputPts = new Vec3[kCount];
        var inputArc = new double[kCount];
        for (int s = 0; s < kCount; s++)
        {
            BSplineBasis.EvaluateSurfaceRational(canonical, stationsU[s], 0.0, out inputPts[s], out _, out _, out _, out _, out _);
            inputArc[s] = s == 0 ? 0.0 : inputArc[s - 1] + Vec3.Distance(inputPts[s - 1], inputPts[s]);
        }
        double totalInputArc = inputArc[kCount - 1];

        // Map Input's normalized arc-length fraction onto the Master active segment's arc-length fraction.
        // This is C-smooth, strictly monotonic, invariant to 3D offset/tilt between Input and Master,
        // and preserves Input's parameterization with zero lateral CV shift when PositionInfluence == 0.
        var tauPreserve = new double[kCount];
        tauPreserve[0] = 0.0;
        tauPreserve[kCount - 1] = 1.0;

        if (totalMasterArc > 1e-12 && totalInputArc > 1e-12)
        {
            for (int s = 1; s < kCount - 1; s++)
            {
                double targetArc = (inputArc[s] / totalInputArc) * totalMasterArc;
                tauPreserve[s] = InvertArcLength(masterArc, targetArc);
            }
        }
        else
        {
            for (int s = 1; s < kCount - 1; s++)
                tauPreserve[s] = stationsU[s];
        }

        for (int s = 0; s < kCount; s++)
        {
            double tau = (1.0 - eta) * tauPreserve[s] + eta * stationsU[s];
            result[s] = t0 + System.Math.Clamp(tau, 0.0, 1.0) * (t1 - t0);
        }
        result[0] = t0;
        result[kCount - 1] = t1;
        return result;
    }

    private static double InvertArcLength(double[] cumArc, double targetArc)
    {
        int lo = 0, hi = cumArc.Length - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (cumArc[mid] <= targetArc) lo = mid;
            else hi = mid;
        }
        double seg = cumArc[hi] - cumArc[lo];
        double frac = seg > 1e-14 ? System.Math.Clamp((targetArc - cumArc[lo]) / seg, 0.0, 1.0) : 0.0;
        return (lo + frac) / (cumArc.Length - 1);
    }

    private static double InterpolateMonotoneTable(double[] xs, double[] ys, double x)
    {
        if (x <= xs[0]) return ys[0];
        if (x >= xs[^1]) return ys[^1];
        int lo = 0, hi = xs.Length - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (xs[mid] <= x) lo = mid;
            else hi = mid;
        }
        double dx = xs[hi] - xs[lo];
        double f = dx > 1e-14 ? (x - xs[lo]) / dx : 0.0;
        return ys[lo] + (ys[hi] - ys[lo]) * f;
    }

    private static double ComputeCornerTiltAngle(
        EdgeSample sample,
        Vec3 priorSv,
        Vec3? adjacentTangent,
        AlignOuterEdgeMode mode,
        double skewAngleDeg,
        bool allowIsoFlow = true)
    {
        if (mode == AlignOuterEdgeMode.Skew)
            return System.Math.Clamp(skewAngleDeg * (System.Math.PI / 180.0), -MaxSkewRadians, MaxSkewRadians);

        Vec3 rawDir = adjacentTangent ?? (allowIsoFlow ? sample.IsoCrossDirection : null) ?? priorSv;
        Vec3 proj = rawDir.ProjectOntoPlane(sample.SurfaceNormal);
        if (!proj.TryUnitize(out var uProj))
            return 0.0;

        if (Vec3.Dot(uProj, sample.CrossTangent) < 0.0)
            uProj = -uProj;

        double cosT = Vec3.Dot(uProj, sample.CrossTangent);
        double sinT = Vec3.Dot(uProj, sample.EdgeTangent);
        // Reject nearly-collinear adjacent edges (< 25 deg) just like EdgeAligner.
        if (adjacentTangent.HasValue && cosT < 0.42261826174069944)
            return 0.0;

        return System.Math.Clamp(System.Math.Atan2(sinT, cosT), -MaxSkewRadians, MaxSkewRadians);
    }

    private static double ComputePriorAngleInFrame(Vec3 priorSv, in EdgeSample sample)
    {
        double priorLen = priorSv.Length;
        if (priorLen <= 1e-12)
            return 0.0;

        Vec3 proj = priorSv.ProjectOntoPlane(sample.SurfaceNormal);
        double projLen = proj.Length;
        if (projLen <= 1e-12)
            return 0.0;

        // Smoothly damp tangent-plane azimuth toward 0 (CrossTangent) when priorSv approaches
        // perpendicularity to the master surface, avoiding wild 90°/180° azimuth jumps.
        double inPlaneRatio = projLen / priorLen;
        double elevWeight = System.Math.Clamp((inPlaneRatio - 0.08) / 0.22, 0.0, 1.0);
        if (elevWeight <= 0.0)
            return 0.0;

        Vec3 uProj = proj / projLen;
        double cosT = Vec3.Dot(uProj, sample.CrossTangent);
        double sinT = Vec3.Dot(uProj, sample.EdgeTangent);

        // Smoothly attenuate azimuth if priorSv tilts past the perpendicular plane (cosT <= 0)
        // instead of snapping discontinuously from ±75 deg to 0 deg.
        double hemiWeight = System.Math.Clamp(cosT / 0.25, 0.0, 1.0);
        if (hemiWeight <= 0.0)
            return 0.0;

        double rawAngle = System.Math.Atan2(sinT, System.Math.Max(cosT, 1e-9));
        double dampedAngle = rawAngle * elevWeight * hemiWeight;
        return System.Math.Clamp(dampedAngle, -MaxSkewRadians, MaxSkewRadians);
    }

    private static double ComputeSampleIsoAngle(in EdgeSample sample)
    {
        if (!sample.HasSurface || !sample.IsoCrossDirection.HasValue)
            return 0.0;

        Vec3 proj = sample.IsoCrossDirection.Value.ProjectOntoPlane(sample.SurfaceNormal);
        if (!proj.TryUnitize(out var uIso))
            return 0.0;

        if (Vec3.Dot(uIso, sample.CrossTangent) < 0.0)
            uIso = -uIso;

        double cosT = Vec3.Dot(uIso, sample.CrossTangent);
        double sinT = Vec3.Dot(uIso, sample.EdgeTangent);
        return System.Math.Clamp(System.Math.Atan2(sinT, cosT), -MaxSkewRadians, MaxSkewRadians);
    }

    private static double[] EvaluateMasterStripSpeedProfile(
        UntrimmedIsoStrip strip,
        double[] stationMasterT,
        bool flipMasterDirection)
    {
        int n = strip.Row0.Length;
        double[] knots = strip.AlongKnots != null && strip.AlongKnots.Length == n + strip.AlongDegree + 1
            ? BSplineBasis.NormalizeKnots(strip.AlongKnots, strip.AlongDegree, n, out _, out _)
            : BSplineBasis.CreateClampedUniformKnots(strip.AlongDegree, strip.AlongSpans);

        int kCount = stationMasterT.Length;
        var speeds = new double[kCount];
        int stride = strip.AlongDegree + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];

        for (int s = 0; s < kCount; s++)
        {
            double t = System.Math.Clamp(flipMasterDirection ? (1.0 - stationMasterT[s]) : stationMasterT[s], 0.0, 1.0);
            int span = BSplineBasis.FindSpan(n, strip.AlongDegree, knots, t);
            BSplineBasis.EvaluateBasisDerivativesInto(span, t, strip.AlongDegree, knots, 0, basis);

            Vec3 leg = Vec3.Zero;
            int start = span - strip.AlongDegree;
            for (int j = 0; j <= strip.AlongDegree; j++)
                leg += (strip.Row1[start + j] - strip.Row0[start + j]) * basis[j];

            speeds[s] = System.Math.Max(leg.Length * strip.CrossC11, 1e-6);
        }
        return speeds;
    }

    /// <summary>
    /// Evaluates exact outward Master cross-boundary derivatives (Mw_out = -Q_w, Mww_out = +Q_ww, Mwww_out = -Q_www)
    /// along the collocation stations so Regime B can preserve the Master's in-plane geodesic bend and jerk.
    /// </summary>
    private static void EvaluateMasterStripOutwardDerivatives(
        UntrimmedIsoStrip strip,
        double[] stationMasterT,
        bool flipMasterDirection,
        out Vec3[] mwOut,
        out Vec3[]? mwwOut,
        out Vec3[]? mwwwOut,
        bool flipTangent = false)
    {
        int n = strip.Row0.Length;
        int deg = strip.AlongDegree;
        double[] knots = strip.AlongKnots != null && strip.AlongKnots.Length == n + deg + 1
            ? BSplineBasis.NormalizeKnots(strip.AlongKnots, deg, n, out _, out _)
            : BSplineBasis.CreateClampedUniformKnots(deg, strip.AlongSpans);

        int kCount = stationMasterT.Length;
        mwOut = new Vec3[kCount];
        mwwOut = strip.Row2 != null ? new Vec3[kCount] : null;
        mwwwOut = (strip.Row2 != null && strip.Row3 != null) ? new Vec3[kCount] : null;

        double baseCrossSign = strip.FlipCrossDirection ? -1.0 : 1.0;
        double flipTanSign = flipTangent ? -1.0 : 1.0;
        int stride = deg + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];

        for (int s = 0; s < kCount; s++)
        {
            double t = System.Math.Clamp(flipMasterDirection ? (1.0 - stationMasterT[s]) : stationMasterT[s], 0.0, 1.0);
            int span = BSplineBasis.FindSpan(n, deg, knots, t);
            BSplineBasis.EvaluateBasisDerivativesInto(span, t, deg, knots, 0, basis);

            int start = span - deg;
            Vec3 q0 = Vec3.Zero, q1 = Vec3.Zero, q2 = Vec3.Zero, q3 = Vec3.Zero;
            for (int j = 0; j <= deg; j++)
            {
                double b = basis[j];
                q0 += strip.Row0[start + j] * b;
                q1 += strip.Row1[start + j] * b;
                if (strip.Row2 != null) q2 += strip.Row2[start + j] * b;
                if (strip.Row3 != null) q3 += strip.Row3[start + j] * b;
            }

            // Flipping tangent reverses odd-order outward derivatives (Mw, Mwww) while keeping Mww invariant.
            Vec3 dm1 = (q1 - q0) * baseCrossSign;
            mwOut[s] = -dm1 * (strip.CrossC11 * flipTanSign);

            if (mwwOut != null)
            {
                Vec3 dm2 = (q2 - q0) * baseCrossSign;
                mwwOut[s] = dm1 * strip.CrossC21 + dm2 * strip.CrossC22;

                if (mwwwOut != null)
                {
                    Vec3 dm3 = (q3 - q0) * baseCrossSign;
                    mwwwOut[s] = -(dm1 * strip.CrossC31 + dm2 * strip.CrossC32 + dm3 * strip.CrossC33) * flipTanSign;
                }
            }
        }
    }

    private static double[] BuildCollocationStations(int nU, int uDeg, double[] uKnots)
    {
        int targetCount = System.Math.Max(33, 8 * nU);
        var pts = new List<double>(targetCount + nU + 2) { 0.0, 1.0 };

        // Include all Greville abscissae for guaranteed Schoenberg-Whitney well-conditioning.
        var greville = BSplineBasis.ComputeGrevilleAbscissae(nU, uDeg, uKnots);
        for (int i = 0; i < greville.Length; i++)
            pts.Add(System.Math.Clamp(greville[i], 0.0, 1.0));

        // Add uniform dense stations across [0, 1].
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

    private static void RefineStripRowsToSurfaceKnots(
        double[] surfKnots,
        int degree,
        int surfUCount,
        ref double[] stripKnots,
        ref Vec3[] q0,
        ref Vec3[]? q1,
        ref Vec3[]? q2,
        ref Vec3[]? q3)
    {
        // Build a lightweight 4-row surface so all strip rows share identical Boehm knot insertions.
        int rows = 1 + (q1 != null ? 1 : 0) + (q2 != null ? 1 : 0) + (q3 != null ? 1 : 0);
        int vRows = System.Math.Max(2, rows);
        var cps = new Vec3[q0.Length, vRows];
        for (int i = 0; i < q0.Length; i++)
        {
            cps[i, 0] = q0[i];
            cps[i, 1] = q1 != null ? q1[i] : q0[i];
            if (vRows > 2 && q2 != null) cps[i, 2] = q2[i];
            if (vRows > 3 && q3 != null) cps[i, 3] = q3[i];
        }

        var tempSurf = new BSplineSurfaceData
        {
            UDegree = degree,
            VDegree = 1,
            UKnots = stripKnots,
            VKnots = BSplineBasis.CreateClampedUniformKnots(1, vRows - 1),
            ControlPoints = cps
        };

        tempSurf = BSplineBasis.RefineKnotsU(tempSurf, surfKnots, degree, surfUCount, 1e-5);
        stripKnots = tempSurf.UKnots;

        int newN = tempSurf.UCount;
        q0 = ExtractRow(tempSurf.ControlPoints, 0, newN);
        if (q1 != null) q1 = ExtractRow(tempSurf.ControlPoints, 1, newN);
        if (q2 != null) q2 = ExtractRow(tempSurf.ControlPoints, 2, newN);
        if (q3 != null) q3 = ExtractRow(tempSurf.ControlPoints, 3, newN);
    }

    private static BSplineSurfaceData EnsureCrossRowCount(BSplineSurfaceData surf, int minRows)
    {
        var work = surf;
        if (work.VCount >= minRows)
            return work;

        int missing = minRows - work.VCount;
        int maxElevate = System.Math.Min(11, work.VDegree + missing);
        if (maxElevate > work.VDegree)
            work = BSplineBasis.ElevateSurfaceDegreeV(work, maxElevate);

        // If still short (degree capped at 11), insert interior midpoint knots along V.
        int guard = 0;
        while (work.VCount < minRows && guard++ < 16)
        {
            double bestMid = FindWidestSpanMidpoint(work.VKnots, work.VDegree, work.VCount);
            work = BSplineBasis.InsertKnotV(work, bestMid);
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
        int nV,
        int oppLockRows,
        List<string> warnings,
        out int effectiveOppLockRows)
    {
        int effectiveK = requestedK;
        if (nV < effectiveK + 1)
        {
            effectiveK = System.Math.Max(0, nV - 1);
            warnings.Add($"Surface has only {nV} cross-CV rows; continuity reduced from G{requestedK} to G{effectiveK}.");
        }

        int maxOpp = System.Math.Max(0, nV - (effectiveK + 1));
        if (oppLockRows > maxOpp)
        {
            warnings.Add($"Over-constrained opposite edge: {nV} cross-CV rows cannot satisfy both G{effectiveK} and opposite-edge lock ({oppLockRows} rows); prioritizing aligned edge.");
            effectiveOppLockRows = maxOpp;
        }
        else
        {
            effectiveOppLockRows = oppLockRows;
        }

        return effectiveK;
    }

    private static ulong ComputeMatrixCacheKey(
        int nU,
        int uDeg,
        double[] uKnots,
        bool isRational,
        double[,]? weights,
        EdgeSample[] masterSamples,
        double fairingWeight,
        double stayCloseWeight = 0.0,
        bool optimizeCvLayout = false)
    {
        unchecked
        {
            ulong hash = 14695981039346656037UL;
            const ulong prime = 1099511628211UL;

            void Mix(ulong v) { hash ^= v; hash *= prime; }

            Mix((ulong)nU);
            Mix((ulong)uDeg);
            Mix(isRational ? 1UL : 0UL);
            Mix(optimizeCvLayout ? 1UL : 0UL);
            Mix((ulong)BitConverter.DoubleToInt64Bits(fairingWeight));
            Mix((ulong)BitConverter.DoubleToInt64Bits(stayCloseWeight));
            for (int i = 0; i < uKnots.Length; i++)
                Mix((ulong)BitConverter.DoubleToInt64Bits(System.Math.Round(uKnots[i], 7)));

            if (isRational && weights != null)
            {
                int rows = System.Math.Min(4, weights.GetLength(1));
                for (int r = 0; r < rows; r++)
                    for (int i = 0; i < nU; i++)
                        Mix((ulong)BitConverter.DoubleToInt64Bits(System.Math.Round(weights[i, r], 6)));
            }

            Mix((ulong)masterSamples.Length);
            for (int s = 0; s < masterSamples.Length; s++)
            {
                Vec3 n = masterSamples[s].SurfaceNormal;
                Mix((ulong)BitConverter.DoubleToInt64Bits(System.Math.Round(n.X, 6)));
                Mix((ulong)BitConverter.DoubleToInt64Bits(System.Math.Round(n.Y, 6)));
                Mix((ulong)BitConverter.DoubleToInt64Bits(System.Math.Round(n.Z, 6)));
            }
            return hash;
        }
    }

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
        if (!AreAllControlPointsFinite(surf))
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

    private static bool AreAllControlPointsFinite(BSplineSurfaceData surf)
    {
        for (int i = 0; i < surf.UCount; i++)
            for (int j = 0; j < surf.VCount; j++)
                if (!surf.ControlPoints[i, j].IsFinite)
                    return false;
        return true;
    }

    private static double ComputeRow0ArcLength(BSplineSurfaceData canonical)
    {
        double len = 0.0;
        for (int i = 1; i < canonical.UCount; i++)
            len += Vec3.Distance(canonical.ControlPoints[i - 1, 0], canonical.ControlPoints[i, 0]);
        return len;
    }

    private static BSplineSurfaceData CloneSurface(BSplineSurfaceData src) => new()
    {
        UDegree = src.UDegree,
        VDegree = src.VDegree,
        UKnots = (double[])src.UKnots.Clone(),
        VKnots = (double[])src.VKnots.Clone(),
        ControlPoints = (Vec3[,])src.ControlPoints.Clone(),
        Weights = src.Weights != null ? (double[,])src.Weights.Clone() : null
    };

    /// <summary>
    /// Evaluates a single CV row curve R_r(u) = sum_i N_{i,p}(u) * P_{i,r} along canonical U in [0, 1].
    /// Useful for locating truly centered (u = 0.5) handles even on odd-degree surfaces (e.g. Deg 3, nU = 4).
    /// </summary>
    public static Vec3 EvaluateCanonicalRowPoint(BSplineSurfaceData canonical, int rowIndex, double u)
    {
        int nU = canonical.UCount;
        int deg = canonical.UDegree;
        int r = System.Math.Clamp(rowIndex, 0, canonical.VCount - 1);
        double uMin = canonical.UKnots[deg];
        double uMax = canonical.UKnots[nU];
        double uClamped = System.Math.Clamp(uMin + System.Math.Clamp(u, 0.0, 1.0) * (uMax - uMin), uMin, uMax);

        int span = BSplineBasis.FindSpan(nU, deg, canonical.UKnots, uClamped);
        int stride = deg + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];
        BSplineBasis.EvaluateBasisDerivativesInto(span, uClamped, deg, canonical.UKnots, 0, basis);

        int start = span - deg;
        Vec3 pt = Vec3.Zero;
        for (int j = 0; j <= deg; j++)
            pt += canonical.ControlPoints[start + j, r] * basis[j];
        return pt;
    }

    private static double GuardG1Scale(double raw)
    {
        if (!double.IsFinite(raw))
            return 1.0;
        if (System.Math.Abs(raw) < 0.02)
            return raw < 0.0 ? -0.02 : 0.02;
        return raw;
    }

    private static AlignBaseArmLengths ComputeBaseArmLengths(BSplineSurfaceData canonical)
    {
        const double floorLen = 1e-4;
        int nV = canonical.VCount;

        Vec3 r0s = EvaluateCanonicalRowPoint(canonical, 0, 0.0);
        Vec3 r0m = EvaluateCanonicalRowPoint(canonical, 0, 0.5);
        Vec3 r0e = EvaluateCanonicalRowPoint(canonical, 0, 1.0);

        Vec3 r1s = nV >= 2 ? EvaluateCanonicalRowPoint(canonical, 1, 0.0) : r0s;
        Vec3 r1m = nV >= 2 ? EvaluateCanonicalRowPoint(canonical, 1, 0.5) : r0m;
        Vec3 r1e = nV >= 2 ? EvaluateCanonicalRowPoint(canonical, 1, 1.0) : r0e;

        double s01 = System.Math.Max(Vec3.Distance(r0s, r1s), floorLen);
        double m01 = System.Math.Max(Vec3.Distance(r0m, r1m), floorLen);
        double e01 = System.Math.Max(Vec3.Distance(r0e, r1e), floorLen);

        double s12, m12, e12;
        Vec3 r2s = r1s, r2m = r1m, r2e = r1e;
        if (nV >= 3)
        {
            r2s = EvaluateCanonicalRowPoint(canonical, 2, 0.0);
            r2m = EvaluateCanonicalRowPoint(canonical, 2, 0.5);
            r2e = EvaluateCanonicalRowPoint(canonical, 2, 1.0);
            s12 = System.Math.Max(Vec3.Distance(r1s, r2s), floorLen);
            m12 = System.Math.Max(Vec3.Distance(r1m, r2m), floorLen);
            e12 = System.Math.Max(Vec3.Distance(r1e, r2e), floorLen);
        }
        else
        {
            s12 = s01; m12 = m01; e12 = e01;
        }

        double s23, m23, e23;
        if (nV >= 4)
        {
            Vec3 r3s = EvaluateCanonicalRowPoint(canonical, 3, 0.0);
            Vec3 r3m = EvaluateCanonicalRowPoint(canonical, 3, 0.5);
            Vec3 r3e = EvaluateCanonicalRowPoint(canonical, 3, 1.0);
            s23 = System.Math.Max(Vec3.Distance(r2s, r3s), floorLen);
            m23 = System.Math.Max(Vec3.Distance(r2m, r3m), floorLen);
            e23 = System.Math.Max(Vec3.Distance(r2e, r3e), floorLen);
        }
        else
        {
            s23 = s12; m23 = m12; e23 = e12;
        }

        return new AlignBaseArmLengths(
            StartArm01: s01, EndArm01: e01, MidArm01: m01,
            StartArm12: s12, EndArm12: e12, MidArm12: m12,
            StartArm23: s23, EndArm23: e23, MidArm23: m23);
    }

    /// <summary>
    /// Applies Regime A's lossless along-edge degree elevation and knot refinement against an untrimmed master strip,
    /// used when ExplicitControl == false falls through to Regime B (e.g. independent Start != End scales or Skew).
    /// </summary>
    private static BSplineSurfaceData MatchStructureToMasterStrip(
        BSplineSurfaceData canonical,
        UntrimmedIsoStrip strip,
        AlignParameters parameters,
        double t0,
        double t1)
    {
        if (strip.Row0 == null || strip.Row0.Length <= strip.AlongDegree)
            return canonical;

        double[] stripKnots = strip.AlongKnots != null && strip.AlongKnots.Length == strip.Row0.Length + strip.AlongDegree + 1
            ? BSplineBasis.NormalizeKnots(strip.AlongKnots, strip.AlongDegree, strip.Row0.Length, out _, out _)
            : BSplineBasis.CreateClampedUniformKnots(strip.AlongDegree, strip.AlongSpans);

        Vec3[] q0 = (Vec3[])strip.Row0.Clone();
        if (parameters.FlipMasterDirection)
        {
            Array.Reverse(q0);
            stripKnots = BSplineBasis.ReverseNormalizedKnots(stripKnots);
        }

        if (parameters.Partial && (t0 > 1e-6 || t1 < 1.0 - 1e-6))
            BSplineBasis.ExtractCurveSubDomain(q0, strip.AlongDegree, stripKnots, t0, t1, out q0, out stripKnots);

        var work = canonical;
        int commonUDeg = System.Math.Max(work.UDegree, strip.AlongDegree);
        if (work.UDegree < commonUDeg)
            work = BSplineBasis.ElevateSurfaceDegreeU(work, commonUDeg);

        if (strip.AlongDegree < commonUDeg)
            BSplineBasis.ElevateCurveDegree(q0, null, strip.AlongDegree, stripKnots, commonUDeg, out q0, out _, out stripKnots);

        work = BSplineBasis.RefineKnotsU(work, stripKnots, commonUDeg, q0.Length, 1e-5);
        return work;
    }

    // -------------------------------------------------------------------------
    // Custom (VSR-Style) Manual CV Editing, Local Frames, Remapping & Smoothing
    // -------------------------------------------------------------------------

    /// <summary>
    /// Determines whether canonical control point [<paramref name="uIdx"/>, <paramref name="vIdx"/>]
    /// can be manually edited in Custom CV mode, and whether its normal component is locked to preserve G1..G3.
    /// Row 0 is always locked; when <see cref="AlignParameters.OppositeEdgeLock"/> &gt;= 0, the trailing
    /// (OppositeEdgeLock + 1) rows are locked; rows 1..effectiveK are normal-locked unless Free 3D CV mode is active.
    /// </summary>
    public static bool GetCvEditability(
        int uIdx,
        int vIdx,
        int nU,
        int nV,
        AlignParameters parameters,
        bool masterHasSurface,
        out bool isNormalLocked)
    {
        isNormalLocked = false;
        if (uIdx < 0 || uIdx >= nU || vIdx <= 0 || vIdx >= nV)
            return false;

        if (parameters.OppositeEdgeLock >= 0)
        {
            int oppLockRows = parameters.OppositeEdgeLock + 1;
            if (vIdx >= nV - oppLockRows)
                return false;
        }

        int effectiveK = masterHasSurface
            ? System.Math.Min((int)parameters.Continuity, System.Math.Max(0, nV - 1))
            : 0;
        isNormalLocked = masterHasSurface && !parameters.CustomFree3DCvDrag && vIdx >= 1 && vIdx <= effectiveK;
        return true;
    }

    /// <summary>
    /// Computes the orthonormal local frame (crossAxis, edgeAxis, normalAxis) on the master boundary
    /// for canonical control point [<paramref name="uIdx"/>, <paramref name="vIdx"/>], honoring
    /// Partial [t0, t1], PositionInfluence, FlipMasterDirection, and FlipMasterNormal.
    /// </summary>
    public static void GetCvLocalFrame(
        int uIdx,
        int vIdx,
        int nU,
        int nV,
        AlignMasterBoundary master,
        AlignParameters parameters,
        double[]? canonicalColumnMasterT,
        out Vec3 crossAxis,
        out Vec3 edgeAxis,
        out Vec3 normalAxis)
    {
        double tG;
        if (canonicalColumnMasterT != null && canonicalColumnMasterT.Length > 0)
        {
            int ci = System.Math.Clamp(uIdx, 0, canonicalColumnMasterT.Length - 1);
            tG = System.Math.Clamp(canonicalColumnMasterT[ci], 0.0, 1.0);
        }
        else
        {
            double t0 = parameters.Partial ? System.Math.Clamp(parameters.PartialStart, 0.0, 1.0) : 0.0;
            double t1 = parameters.Partial ? System.Math.Clamp(parameters.PartialEnd, 0.0, 1.0) : 1.0;
            if (t1 < t0) (t0, t1) = (t1, t0);
            double frac = nU > 1 ? (double)System.Math.Clamp(uIdx, 0, nU - 1) / (nU - 1) : 0.0;
            tG = t0 + frac * (t1 - t0);
        }

        EdgeSample ms = master.EvaluateAt(tG, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);

        if (ms.HasSurface)
        {
            normalAxis = ms.SurfaceNormal.UnitizeOrDefault(Vec3.ZAxis);
            edgeAxis = ms.EdgeTangent.ProjectOntoPlane(normalAxis)
                .UnitizeOrDefault(ms.EdgeTangent.UnitizeOrDefault(Vec3.XAxis));
            Vec3 rawCross = ms.CrossTangent.ProjectOntoPlane(normalAxis);
            rawCross -= edgeAxis * Vec3.Dot(rawCross, edgeAxis);
            crossAxis = rawCross.UnitizeOrDefault(Vec3.Cross(normalAxis, edgeAxis).UnitizeOrDefault(Vec3.YAxis));
            if (Vec3.Dot(crossAxis, ms.CrossTangent) < 0.0)
                crossAxis = -crossAxis;
        }
        else
        {
            edgeAxis = ms.EdgeTangent.UnitizeOrDefault(Vec3.XAxis);
            Vec3 fallbackPerp = System.Math.Abs(Vec3.Dot(edgeAxis, Vec3.ZAxis)) < 0.9
                ? Vec3.Cross(edgeAxis, Vec3.ZAxis).UnitizeOrDefault(Vec3.YAxis)
                : Vec3.Cross(edgeAxis, Vec3.YAxis).UnitizeOrDefault(Vec3.ZAxis);

            normalAxis = ms.SurfaceNormal.ProjectOntoPlane(edgeAxis).UnitizeOrDefault(fallbackPerp);
            Vec3 rawCross = ms.CrossTangent.ProjectOntoPlane(edgeAxis);
            rawCross -= normalAxis * Vec3.Dot(rawCross, normalAxis);
            crossAxis = rawCross.UnitizeOrDefault(Vec3.Cross(normalAxis, edgeAxis).UnitizeOrDefault(Vec3.YAxis));
            if (ms.CrossTangent.LengthSquared > 1e-12 && Vec3.Dot(crossAxis, ms.CrossTangent) < 0.0)
                crossAxis = -crossAxis;

            normalAxis = Vec3.Cross(crossAxis, edgeAxis).UnitizeOrDefault(normalAxis);
            if (ms.SurfaceNormal.LengthSquared > 1e-12 && Vec3.Dot(normalAxis, ms.SurfaceNormal) < 0.0)
                normalAxis = -normalAxis;
        }
    }

    /// <summary>
    /// Computes VSR / ICEM Surf style 1D CV gizmo axes along the canonical control polygon for [uIdx, vIdx]:
    /// - vHullAxis (Red): along the V-direction control polygon leg
    /// - uHullAxis (Green): along the U-direction control polygon leg
    /// - normalAxis (Blue): local hull normal oriented consistently with <paramref name="localNormal"/>.
    /// </summary>
    public static void GetCvHullAxes(
        Vec3[,] canonicalCps,
        int uIdx,
        int vIdx,
        Vec3 localCross,
        Vec3 localEdge,
        Vec3 localNormal,
        out Vec3 vHullAxis,
        out Vec3 uHullAxis,
        out Vec3 normalAxis)
    {
        int nU = canonicalCps.GetLength(0);
        int nV = canonicalCps.GetLength(1);
        int lastU = nU - 1;
        int lastV = nV - 1;
        int i = System.Math.Clamp(uIdx, 0, lastU);
        int j = System.Math.Clamp(vIdx, 0, lastV);

        Vec3 rawV;
        if (nV <= 1)
            rawV = localCross;
        else if (j <= 1)
            rawV = canonicalCps[i, 1] - canonicalCps[i, 0];
        else if (j == lastV)
            rawV = canonicalCps[i, lastV] - canonicalCps[i, lastV - 1];
        else
            rawV = canonicalCps[i, j + 1] - canonicalCps[i, j - 1];

        Vec3 rawU;
        if (nU <= 1)
            rawU = localEdge;
        else if (i == 0)
            rawU = canonicalCps[1, j] - canonicalCps[0, j];
        else if (i == lastU)
            rawU = canonicalCps[lastU, j] - canonicalCps[lastU - 1, j];
        else
            rawU = canonicalCps[i + 1, j] - canonicalCps[i - 1, j];

        vHullAxis = rawV.UnitizeOrDefault(localCross.UnitizeOrDefault(Vec3.YAxis));
        uHullAxis = rawU.UnitizeOrDefault(localEdge.UnitizeOrDefault(Vec3.XAxis));

        Vec3 baseN = localNormal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 localN = Vec3.Cross(uHullAxis, vHullAxis);
        if (localN.TryUnitize(out var uLocalN))
        {
            if (Vec3.Dot(uLocalN, baseN) < 0.0)
                uLocalN = -uLocalN;
            normalAxis = uLocalN;
        }
        else
        {
            normalAxis = baseN;
        }
    }

    /// <summary>
    /// Smoothly remaps manual Custom CV offsets from an old canonical (oldUCount x oldVCount) grid
    /// to a new (newUCount x newVCount) grid when degree or span structure changes.
    /// Row 0 is always pinned to zero; opposite-edge rows are pinned only when <paramref name="oppositeEdgeLock"/> &gt;= 0.
    /// </summary>
    public static IReadOnlyList<CvOffsetEntry>? RemapCustomCvOffsets(
        IReadOnlyList<CvOffsetEntry>? oldOffsets,
        int oldUCount,
        int oldVCount,
        int newUCount,
        int newVCount,
        int newAlongDeg,
        int newAlongSpans,
        int newCrossDeg,
        int newCrossSpans,
        int oppositeEdgeLock)
    {
        if (oldOffsets == null)
            return null;
        if (oldOffsets.Count == 0)
            return Array.Empty<CvOffsetEntry>();

        int lockedEndRows = oppositeEdgeLock >= 0 ? oppositeEdgeLock + 1 : 0;
        return CvOffsetRemapper.Remap(
            oldOffsets,
            oldUCount,
            oldVCount,
            newUCount,
            newVCount,
            newAlongDeg,
            newAlongSpans,
            newCrossDeg,
            newCrossSpans,
            lockedEndRows);
    }

    /// <summary>
    /// Performs one Class-A-safe Laplacian relaxation pass over the manual CV displacement field
    /// (canonicalCurrentCps - canonicalBaseCps) so underlying master curvature, scale, skew, and blending
    /// remain completely intact. Re-projects relaxed displacements into each CV's local frame so the next
    /// <see cref="Solve"/> call automatically runs cascading Live Global Boundary Re-Match.
    /// </summary>
    public static IReadOnlyList<CvOffsetEntry> SmoothCustomCvNet(
        Vec3[,] canonicalBaseCps,
        Vec3[,] canonicalCurrentCps,
        AlignMasterBoundary master,
        AlignParameters parameters,
        double[]? canonicalColumnMasterT,
        double relaxFactor = 0.45)
    {
        if (canonicalBaseCps == null || canonicalCurrentCps == null)
            return Array.Empty<CvOffsetEntry>();

        int nU = canonicalBaseCps.GetLength(0);
        int nV = canonicalBaseCps.GetLength(1);
        if (nU < 2 || nV < 2 ||
            canonicalCurrentCps.GetLength(0) != nU ||
            canonicalCurrentCps.GetLength(1) != nV)
        {
            return Array.Empty<CvOffsetEntry>();
        }

        int lastU = nU - 1;
        int lastV = nV - 1;
        bool hasSurface = master.HasSurface;

        var deltaField = new Vec3[nU, nV];
        for (int i = 0; i < nU; i++)
        {
            for (int j = 0; j < nV; j++)
            {
                if (GetCvEditability(i, j, nU, nV, parameters, hasSurface, out _))
                    deltaField[i, j] = canonicalCurrentCps[i, j] - canonicalBaseCps[i, j];
                else
                    deltaField[i, j] = Vec3.Zero;
            }
        }

        double alpha = System.Math.Clamp(relaxFactor, 0.05, 0.90);
        var smoothedField = new Vec3[nU, nV];

        for (int i = 0; i < nU; i++)
        {
            for (int j = 1; j < nV; j++)
            {
                if (!GetCvEditability(i, j, nU, nV, parameters, hasSurface, out _))
                    continue;

                Vec3 targetDelta;
                if (j < lastV)
                {
                    Vec3 vAvg = (deltaField[i, j - 1] + deltaField[i, j + 1]) * 0.5;
                    if (i > 0 && i < lastU)
                    {
                        Vec3 uAvg = (deltaField[i - 1, j] + deltaField[i + 1, j]) * 0.5;
                        targetDelta = (uAvg + vAvg) * 0.5;
                    }
                    else
                    {
                        // Outer side edges relax strictly along their V-hull chain.
                        targetDelta = vAvg;
                    }
                }
                else
                {
                    // Free opposite edge (j == lastV when OppositeEdgeLock < 0): relax along U, pin opposite corners.
                    if (i > 0 && i < lastU)
                        targetDelta = (deltaField[i - 1, j] + deltaField[i + 1, j]) * 0.5;
                    else
                        targetDelta = deltaField[i, j];
                }

                smoothedField[i, j] = deltaField[i, j] + (targetDelta - deltaField[i, j]) * alpha;
            }
        }

        var offsets = new List<CvOffsetEntry>();
        for (int i = 0; i < nU; i++)
        {
            GetCvLocalFrame(i, 1, nU, nV, master, parameters, canonicalColumnMasterT,
                out Vec3 crossDir, out Vec3 edgeDir, out Vec3 normalDir);

            for (int j = 1; j < nV; j++)
            {
                if (!GetCvEditability(i, j, nU, nV, parameters, hasSurface, out bool isNormalLocked))
                    continue;

                Vec3 delta = smoothedField[i, j];
                double dCross = Vec3.Dot(delta, crossDir);
                double dEdge = Vec3.Dot(delta, edgeDir);
                double dNorm = isNormalLocked ? 0.0 : Vec3.Dot(delta, normalDir);

                if (dCross * dCross + dEdge * dEdge + dNorm * dNorm > 1e-12)
                    offsets.Add(new CvOffsetEntry(i, j, dCross, dEdge, dNorm));
            }
        }

        return offsets;
    }

    private static void ApplyCustomCvOffsets(
        BSplineSurfaceData canonical,
        AlignMasterBoundary master,
        AlignParameters parameters,
        IReadOnlyList<CvOffsetEntry> offsets,
        double[] stationsU,
        double[] stationMasterT,
        double[] canonicalColumnMasterT,
        int requestedK)
    {
        var cps = canonical.ControlPoints;
        int nU = canonical.UCount;
        int nV = canonical.VCount;
        int uDeg = canonical.UDegree;
        int vDeg = canonical.VDegree;
        bool isRational = canonical.IsRational;
        var weights = canonical.Weights;
        bool hasSurface = master.HasSurface;
        bool free3D = parameters.CustomFree3DCvDrag;
        int effectiveK = hasSurface ? System.Math.Min(requestedK, System.Math.Max(0, nV - 1)) : 0;

        BSplineBasis.EvaluateStartDerivativeCoefficients(
            nV, vDeg, canonical.VKnots,
            out double c11, out double c21, out double c22,
            out double c31, out double c32, out double c33);

        // Precompute orthonormal column frames and master samples at Greville columns.
        var colCross = new Vec3[nU];
        var colEdge = new Vec3[nU];
        var colNorm = new Vec3[nU];
        var colSamples = new EdgeSample[nU];
        for (int i = 0; i < nU; i++)
        {
            GetCvLocalFrame(i, 1, nU, nV, master, parameters, canonicalColumnMasterT,
                out colCross[i], out colEdge[i], out colNorm[i]);
            colSamples[i] = master.EvaluateAt(
                canonicalColumnMasterT[i], parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);
        }

        bool touchedRow1 = false;
        bool touchedRow2 = false;
        bool touchedRow3 = false;

        // Pass 1: Apply Row 1 offsets first and warm-start downstream Row 2/3 normal heights when constrained.
        foreach (var entry in offsets)
        {
            if (entry.VIndex != 1)
                continue;

            int i = entry.UIndex;
            if (!GetCvEditability(i, 1, nU, nV, parameters, hasSurface, out bool isNormalLocked))
                continue;

            Vec3 oldLeg1 = cps[i, 1] - cps[i, 0];
            double dNorm = isNormalLocked ? 0.0 : entry.DeltaNormal;
            cps[i, 1] += colCross[i] * entry.DeltaCross + colEdge[i] * entry.DeltaEdge + colNorm[i] * dNorm;

            if (isNormalLocked && effectiveK >= 1)
            {
                touchedRow1 = true;

                // Warm-start Row 2/3 normal heights locally on non-rational surfaces so high-degree D2(lambda)
                // fairing in Pass 3 operates strictly on small residual corrections rather than full curvature heights.
                if (!isRational && effectiveK >= 2 && c22 > 1e-12 &&
                    GetCvEditability(i, 2, nU, nV, parameters, hasSurface, out _))
                {
                    EdgeSample ms = colSamples[i];
                    Vec3 newLeg1 = cps[i, 1] - cps[i, 0];
                    double oldLen1 = oldLeg1.Length;
                    double newLen1 = newLeg1.Length;
                    if (oldLen1 > 1e-9 && newLen1 > 1e-9)
                    {
                        Vec3 oldDir1 = oldLeg1.ProjectOntoPlane(ms.SurfaceNormal).UnitizeOrDefault(ms.CrossTangent);
                        Vec3 newDir1 = newLeg1.ProjectOntoPlane(ms.SurfaceNormal).UnitizeOrDefault(ms.CrossTangent);
                        double oldKappa = ms.NormalCurvatureAlong(oldDir1);
                        double newKappa = ms.NormalCurvatureAlong(newDir1);
                        double oldSv = c11 * oldLen1;
                        double newSv = c11 * newLen1;

                        double oldHn2 = (oldKappa * oldSv * oldSv) / c22;
                        double newHn2 = (newKappa * newSv * newSv) / c22;
                        cps[i, 2] += ms.SurfaceNormal * (newHn2 - oldHn2);

                        if (effectiveK >= 3 && c33 > 1e-12 &&
                            GetCvEditability(i, 3, nU, nV, parameters, hasSurface, out _))
                        {
                            double oldDirSign = Vec3.Dot(oldLeg1, ms.CrossTangent) >= 0.0 ? 1.0 : -1.0;
                            double newDirSign = Vec3.Dot(newLeg1, ms.CrossTangent) >= 0.0 ? 1.0 : -1.0;
                            double oldTan2 = Vec3.Dot(cps[i, 2] - cps[i, 0], oldDir1);
                            double newTan2 = Vec3.Dot(cps[i, 2] - cps[i, 0], newDir1);
                            double oldHn3 = ((ms.CrossCurvatureRate * oldDirSign * oldSv * oldSv * oldSv
                                + 3.0 * oldKappa * oldSv * (c21 * oldLen1 + c22 * oldTan2)) - c32 * oldHn2) / c33;
                            double newHn3 = ((ms.CrossCurvatureRate * newDirSign * newSv * newSv * newSv
                                + 3.0 * newKappa * newSv * (c21 * newLen1 + c22 * newTan2)) - c32 * newHn2) / c33;
                            cps[i, 3] += ms.SurfaceNormal * (newHn3 - oldHn3);
                        }
                    }
                }
            }
        }

        // Pass 2: Apply remaining editable row offsets (Rows 2, 3, free interior rows, and free opposite edge).
        foreach (var entry in offsets)
        {
            if (entry.VIndex == 1)
                continue;

            int i = entry.UIndex;
            int j = entry.VIndex;
            if (!GetCvEditability(i, j, nU, nV, parameters, hasSurface, out bool isNormalLocked))
                continue;

            double dNorm = isNormalLocked ? 0.0 : entry.DeltaNormal;
            cps[i, j] += colCross[i] * entry.DeltaCross + colEdge[i] * entry.DeltaEdge + colNorm[i] * dNorm;

            if (isNormalLocked)
            {
                if (j == 2) touchedRow2 = true;
                else if (j == 3) touchedRow3 = true;
            }
        }

        // Pass 3: Cascading Live Global Boundary Re-Match (Row 1 -> Row 2 -> Row 3) when constrained.
        if (free3D || !hasSurface || effectiveK < 1 || (!touchedRow1 && !touchedRow2 && !touchedRow3))
            return;

        int kCount = stationsU.Length;
        var basisU = EvaluateBasisTable(stationsU, nU, uDeg, canonical.UKnots);
        var masterSamples = new EdgeSample[kCount];
        for (int s = 0; s < kCount; s++)
            masterSamples[s] = master.EvaluateAt(stationMasterT[s], parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);

        int maxRow = System.Math.Min(3, nV - 1);
        var wRow = new double[maxRow + 1, kCount];
        for (int s = 0; s < kCount; s++)
        {
            for (int r = 0; r <= maxRow; r++)
            {
                if (!isRational || weights == null)
                {
                    wRow[r, s] = 1.0;
                }
                else
                {
                    double sum = 0.0;
                    for (int i = 0; i < nU; i++)
                        sum += basisU[s, i] * weights[i, r];
                    wRow[r, s] = System.Math.Abs(sum) > 1e-14 ? sum : 1.0;
                }
            }
        }

        double[,] GetRowBasis(int row)
        {
            if (!isRational || weights == null)
                return basisU;
            var rb = new double[kCount, nU];
            for (int s = 0; s < kCount; s++)
            {
                double invW0 = 1.0 / wRow[0, s];
                for (int i = 0; i < nU; i++)
                    rb[s, i] = basisU[s, i] * (weights[i, row] * invW0);
            }
            return rb;
        }

        var w1v = new double[kCount];
        var w2vv = new double[kCount];
        var w3vvv = new double[kCount];
        if (isRational)
        {
            for (int s = 0; s < kCount; s++)
            {
                double dw1 = maxRow >= 1 ? wRow[1, s] - wRow[0, s] : 0.0;
                double dw2 = maxRow >= 2 ? wRow[2, s] - wRow[0, s] : 0.0;
                double dw3 = maxRow >= 3 ? wRow[3, s] - wRow[0, s] : 0.0;
                w1v[s] = c11 * dw1;
                w2vv[s] = c21 * dw1 + c22 * dw2;
                w3vvv[s] = c31 * dw1 + c32 * dw2 + c33 * dw3;
            }
        }

        // Only use the degree-adaptive anti-Runge floor in Re-Match (never user FairingWeight).
        double normalFairing = ComputeAutoFairing(uDeg, nU, 0.0);

        var rb0 = GetRowBasis(0);
        var evalS0 = EvaluateRowCurve(rb0, cps, 0, kCount, nU);

        // 1. Re-Match Row 1 (G1 tangent plane)
        var rb1 = GetRowBasis(1);
        if (touchedRow1 && effectiveK >= 1 && c11 > 1e-12 &&
            GetCvEditability(0, 1, nU, nV, parameters, hasSurface, out _))
        {
            var g1Normal = new double[kCount];
            for (int s = 0; s < kCount; s++)
            {
                Vec3 b1 = evalS0[s] * (-(c11 + w1v[s] / wRow[0, s]));
                g1Normal[s] = -Vec3.Dot(b1, masterSamples[s].SurfaceNormal) / c11;
            }

            var currentRow1 = ExtractRow(cps, 1, nU);
            var solvedRow1 = SolveConstrainedDirectionRow(
                rb1, masterSamples, colNorm, currentRow1, g1Normal, nU,
                fairingWeight: normalFairing,
                extraDamping: 0.0,
                endpointWeight: Row12EndpointWeight,
                cachedFactor: null,
                factorOut: out _);

            if (uDeg <= 5 && nU >= 3 && ExceedsG1ReMatchTolerance(rb1, solvedRow1, evalS0, wRow, w1v, c11, masterSamples))
            {
                solvedRow1 = SolveConstrainedRow3DFallback(rb1, masterSamples, currentRow1, g1Normal, nU);
            }

            for (int i = 0; i < nU; i++)
                cps[i, 1] = solvedRow1[i];
        }

        bool needRow2 = (touchedRow1 || touchedRow2) && effectiveK >= 2 && c22 > 1e-12 &&
            GetCvEditability(0, 2, nU, nV, parameters, hasSurface, out _);
        bool needRow3 = (touchedRow1 || touchedRow2 || touchedRow3) && effectiveK >= 3 && c33 > 1e-12 &&
            GetCvEditability(0, 3, nU, nV, parameters, hasSurface, out _);

        if (!needRow2 && !needRow3)
            return;

        // Evaluate actual S_v(u_s, 0) from solved Row 1.
        var evalP1 = EvaluateRowCurve(rb1, cps, 1, kCount, nU);
        var evalSv = new Vec3[kCount];
        for (int s = 0; s < kCount; s++)
        {
            Vec3 b1 = evalS0[s] * (-(c11 + w1v[s] / wRow[0, s]));
            evalSv[s] = evalP1[s] * c11 + b1;
        }

        // 2. Re-Match Row 2 (G2 normal curvature)
        var rb2 = GetRowBasis(2);
        if (needRow2)
        {
            var g2Normal = new double[kCount];
            for (int s = 0; s < kCount; s++)
            {
                EdgeSample ms = masterSamples[s];
                Vec3 n = ms.SurfaceNormal;
                Vec3 sv = evalSv[s];
                double svLenSq = sv.LengthSquared;
                Vec3 curvDir = svLenSq > 1e-10
                    ? sv.ProjectOntoPlane(n).UnitizeOrDefault(ms.CrossTangent)
                    : ms.CrossTangent;
                double kappaN = ms.NormalCurvatureAlong(curvDir);
                double h2 = kappaN * svLenSq;

                Vec3 b2 = evalP1[s] * c21
                    - evalS0[s] * (c21 + c22 + w2vv[s] / wRow[0, s])
                    - sv * (2.0 * w1v[s] / wRow[0, s]);
                g2Normal[s] = (h2 - Vec3.Dot(b2, n)) / c22;
            }

            var currentRow2 = ExtractRow(cps, 2, nU);
            var solvedRow2 = SolveConstrainedDirectionRow(
                rb2, masterSamples, colNorm, currentRow2, g2Normal, nU,
                fairingWeight: normalFairing,
                extraDamping: 0.0,
                endpointWeight: Row12EndpointWeight,
                cachedFactor: null,
                factorOut: out _);

            if (uDeg <= 5 && nU >= 3 && ExceedsScalarResidualTolerance(rb2, solvedRow2, masterSamples, g2Normal, c22, evalSv, power: 2))
            {
                solvedRow2 = SolveConstrainedRow3DFallback(rb2, masterSamples, currentRow2, g2Normal, nU);
            }

            for (int i = 0; i < nU; i++)
                cps[i, 2] = solvedRow2[i];
        }

        if (!needRow3)
            return;

        // Evaluate actual S_vv(u_s, 0) from solved Row 2.
        var evalP2 = EvaluateRowCurve(rb2, cps, 2, kCount, nU);
        var evalSvv = new Vec3[kCount];
        for (int s = 0; s < kCount; s++)
        {
            Vec3 b2 = evalP1[s] * c21
                - evalS0[s] * (c21 + c22 + w2vv[s] / wRow[0, s])
                - evalSv[s] * (2.0 * w1v[s] / wRow[0, s]);
            evalSvv[s] = evalP2[s] * c22 + b2;
        }

        // 3. Re-Match Row 3 (G3 curvature rate with geodesic torsion & rational weights)
        var rb3 = GetRowBasis(3);
        var g3Normal = new double[kCount];
        for (int s = 0; s < kCount; s++)
        {
            EdgeSample ms = masterSamples[s];
            Vec3 n = ms.SurfaceNormal;
            Vec3 sv = evalSv[s];
            Vec3 svv = evalSvv[s];
            double svLenSq = sv.LengthSquared;
            double svLen = System.Math.Sqrt(svLenSq);
            double svLenCube = svLenSq * svLen;

            Vec3 curvDir = svLenSq > 1e-10
                ? sv.ProjectOntoPlane(n).UnitizeOrDefault(ms.CrossTangent)
                : ms.CrossTangent;
            double kappaN = ms.NormalCurvatureAlong(curvDir);
            double tauG = AlignMasterBoundary.EvaluateGeodesicTorsion(ms, curvDir);
            double dirSign = Vec3.Dot(sv, ms.CrossTangent) >= 0.0 ? 1.0 : -1.0;

            double geodesicTorsionTerm = 3.0 * tauG * Vec3.Dot(svv, Vec3.Cross(n, sv));
            double h3 = (ms.CrossCurvatureRate * dirSign) * svLenCube
                + 3.0 * kappaN * Vec3.Dot(sv, svv)
                + geodesicTorsionTerm;

            Vec3 b3 = evalP2[s] * c32
                + evalP1[s] * c31
                - evalS0[s] * (c31 + c32 + c33 + w3vvv[s] / wRow[0, s])
                - sv * (3.0 * w2vv[s] / wRow[0, s])
                - svv * (3.0 * w1v[s] / wRow[0, s]);
            g3Normal[s] = (h3 - Vec3.Dot(b3, n)) / c33;
        }

        var currentRow3 = ExtractRow(cps, 3, nU);
        double row3Fairing = uDeg >= 6 && nU >= 3 ? System.Math.Max(normalFairing, 1e-4) : normalFairing;
        var solvedRow3 = SolveConstrainedDirectionRow(
            rb3, masterSamples, colNorm, currentRow3, g3Normal, nU,
            fairingWeight: row3Fairing,
            extraDamping: 0.0,
            endpointWeight: Row3EndpointWeight,
            cachedFactor: null,
            factorOut: out _);

        if (uDeg <= 5 && nU >= 3 && ExceedsScalarResidualTolerance(rb3, solvedRow3, masterSamples, g3Normal, c33, evalSv, power: 3))
        {
            solvedRow3 = SolveConstrainedRow3DFallback(rb3, masterSamples, currentRow3, g3Normal, nU);
        }

        for (int i = 0; i < nU; i++)
            cps[i, 3] = solvedRow3[i];
    }

    private static bool ExceedsG1ReMatchTolerance(
        double[,] rb1,
        Vec3[] row1,
        Vec3[] evalS0,
        double[,] wRow,
        double[] w1v,
        double c11,
        EdgeSample[] masterSamples)
    {
        const double maxSinTol = 0.00035; // ~0.02 deg
        int kCount = masterSamples.Length;
        int nU = row1.Length;
        for (int s = 0; s < kCount; s++)
        {
            Vec3 p1 = Vec3.Zero;
            for (int i = 0; i < nU; i++)
            {
                double b = rb1[s, i];
                if (b != 0.0) p1 += row1[i] * b;
            }
            Vec3 sv = p1 * c11 + evalS0[s] * (-(c11 + w1v[s] / wRow[0, s]));
            double len = sv.Length;
            if (len < 1e-9) continue;
            double sinErr = System.Math.Abs(Vec3.Dot(sv, masterSamples[s].SurfaceNormal)) / len;
            if (sinErr > maxSinTol)
                return true;
        }
        return false;
    }

    private static bool ExceedsScalarResidualTolerance(
        double[,] rb,
        Vec3[] row,
        EdgeSample[] masterSamples,
        double[] targetNormalScalar,
        double derivCoeff,
        Vec3[] evalSv,
        int power)
    {
        int kCount = masterSamples.Length;
        int nU = row.Length;
        for (int s = 0; s < kCount; s++)
        {
            Vec3 p = Vec3.Zero;
            for (int i = 0; i < nU; i++)
            {
                double b = rb[s, i];
                if (b != 0.0) p += row[i] * b;
            }
            double res = System.Math.Abs(Vec3.Dot(p, masterSamples[s].SurfaceNormal) - targetNormalScalar[s]);
            double svLen = evalSv[s].Length;
            double denom = power == 2 ? System.Math.Max(svLen * svLen, 1e-6) : System.Math.Max(svLen * svLen * svLen, 1e-6);
            if (res * derivCoeff / denom > 1e-4)
                return true;
        }
        return false;
    }

    /// <summary>
    /// Low-degree (uDeg &lt;= 5) minimum-displacement 3D normal-constraint fallback used exclusively when
    /// pure 1D Greville-normal projection cannot satisfy tight G1/G2/G3 on strongly arched parents after
    /// asymmetric single-CV drags. Pins endpoints strictly and works seamlessly with rational basis weights.
    /// </summary>
    private static Vec3[] SolveConstrainedRow3DFallback(
        double[,] basis,
        EdgeSample[] masterSamples,
        Vec3[] baseCtrl,
        double[] targetNormalScalar,
        int nU)
    {
        var res = (Vec3[])baseCtrl.Clone();
        int kCount = masterSamples.Length;
        if (nU < 2 || kCount < 2)
            return res;

        // Pin Start (i = 0) and End (i = nU - 1) strictly to their exact normal height.
        double bStart = basis[0, 0];
        if (System.Math.Abs(bStart) > 1e-12)
        {
            Vec3 n0 = masterSamples[0].SurfaceNormal;
            double d0 = (targetNormalScalar[0] - bStart * Vec3.Dot(baseCtrl[0], n0)) / bStart;
            res[0] = baseCtrl[0] + n0 * d0;
        }

        double bEnd = basis[kCount - 1, nU - 1];
        if (System.Math.Abs(bEnd) > 1e-12)
        {
            Vec3 n1 = masterSamples[kCount - 1].SurfaceNormal;
            double d1 = (targetNormalScalar[kCount - 1] - bEnd * Vec3.Dot(baseCtrl[nU - 1], n1)) / bEnd;
            res[nU - 1] = baseCtrl[nU - 1] + n1 * d1;
        }

        int m = nU - 2;
        if (m <= 0)
            return res;

        int dim = 3 * m;
        var aMat = new double[dim, dim];
        var bVec = new double[dim];

        for (int k = 0; k < m; k++)
        {
            Vec3 p0 = baseCtrl[k + 1];
            int idx = 3 * k;
            aMat[idx + 0, idx + 0] = 1.0;
            aMat[idx + 1, idx + 1] = 1.0;
            aMat[idx + 2, idx + 2] = 1.0;
            bVec[idx + 0] = p0.X;
            bVec[idx + 1] = p0.Y;
            bVec[idx + 2] = p0.Z;
        }

        const double normalWeight = 1e6;
        double sampleScale = normalWeight / System.Math.Max(kCount, 1);
        var rowCoeffs = new double[dim];

        for (int s = 0; s < kCount; s++)
        {
            Vec3 norm = masterSamples[s].SurfaceNormal;
            Array.Clear(rowCoeffs, 0, dim);

            double fixedContrib =
                basis[s, 0] * Vec3.Dot(res[0], norm) +
                basis[s, nU - 1] * Vec3.Dot(res[nU - 1], norm);

            for (int k = 0; k < m; k++)
            {
                double bVal = basis[s, k + 1];
                if (bVal == 0.0) continue;
                int idx = 3 * k;
                rowCoeffs[idx + 0] = bVal * norm.X;
                rowCoeffs[idx + 1] = bVal * norm.Y;
                rowCoeffs[idx + 2] = bVal * norm.Z;
            }

            double rhs = targetNormalScalar[s] - fixedContrib;
            for (int p = 0; p < dim; p++)
            {
                double cp = rowCoeffs[p];
                if (cp == 0.0) continue;
                double wcp = sampleScale * cp;
                bVec[p] += wcp * rhs;
                for (int q = p; q < dim; q++)
                {
                    double cq = rowCoeffs[q];
                    if (cq != 0.0)
                        aMat[p, q] += wcp * cq;
                }
            }
        }

        for (int r = 0; r < dim; r++)
            for (int c = r + 1; c < dim; c++)
                aMat[c, r] = aMat[r, c];

        double[] sol = DenseLinearSolver.TryFactorizeCholesky(aMat, out var lower)
            ? DenseLinearSolver.SolveCholesky(lower, bVec)
            : DenseLinearSolver.Solve(aMat, bVec);

        for (int k = 0; k < m; k++)
        {
            int idx = 3 * k;
            res[k + 1] = new Vec3(sol[idx], sol[idx + 1], sol[idx + 2]);
        }

        return res;
    }

    private static AlignSolveResult Fail(string message) => new()
    {
        Success = false,
        ErrorMessage = message
    };
}
