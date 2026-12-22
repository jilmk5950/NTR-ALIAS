using System;
using System.Collections.Generic;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Evaluated Freeform Curve Fillet result ready for viewport conduit rendering, interactive handle
/// anchoring, dual-color curvature comb display, non-destructive trim preview, and committing to RhinoDoc.
/// Callers must dispose this instance when done.
/// </summary>
public sealed class RhinoCurveFilletOutput : IDisposable
{
    public required CurveFilletSolveResult SolveResult { get; init; }
    public required NurbsCurve Curve { get; init; }

    /// <summary>Control points of the solved single-span non-rational Bezier fillet curve.</summary>
    public required Point3d[] ControlPoints { get; init; }

    public Point3d ContactPoint1 { get; init; }
    public Point3d ContactPoint2 { get; init; }
    public Point3d TheoreticalCorner { get; init; }
    public Plane FilletPlane { get; init; }
    public Vector3d FilletPlaneNormal => FilletPlane.ZAxis;

    /// <summary>Owned copies of the original (pre-trim) input curves for Pink/Yellow highlighting and quadrant dot dragging.</summary>
    public required Curve Side1InputCurve { get; init; }
    public required Curve Side2InputCurve { get; init; }

    /// <summary>3D positions of the draggable Pink (Side 1) and Yellow (Side 2) quadrant dots.</summary>
    public Point3d Side1QuadrantDot { get; init; }
    public Point3d Side2QuadrantDot { get; init; }

    /// <summary>
    /// Owned kept/extended segment of the Side 1 free curve when Side 1 is a <see cref="CurveAnchorKind.FreeCurve"/>;
    /// null for surface edges or when trimming cannot be constructed.
    /// </summary>
    public Curve? Side1TrimmedPreview { get; init; }

    /// <summary>
    /// Owned kept/extended segment of the Side 2 free curve when Side 2 is a <see cref="CurveAnchorKind.FreeCurve"/>;
    /// null for surface edges or when trimming cannot be constructed.
    /// </summary>
    public Curve? Side2TrimmedPreview { get; init; }

    // Main size handle anchors (arrow from theoretical corner to arc midpoint + clickable size badge)
    public Point3d MainSizeHandleOrigin { get; init; }
    public Vector3d MainSizeHandleDir { get; init; }
    public double MainSizeHandleLength { get; init; }
    public Point3d ArcMidPoint { get; init; }

    // Continuity pill label anchors
    public Point3d ContinuityLabel1Anchor => ContactPoint1;
    public Point3d ContinuityLabel2Anchor => ContactPoint2;

    // Dual-color curvature comb (cyan fillet comb + orange parent extension combs)
    public required IReadOnlyList<FilletCurvatureCombPoint> FilletCombPoints { get; init; }
    public required IReadOnlyList<FilletCurvatureCombPoint> Side1CombExtension { get; init; }
    public required IReadOnlyList<FilletCurvatureCombPoint> Side2CombExtension { get; init; }

    /// <summary>Effective rolling-ball offset radius used to solve contacts (matches Radius or outer-solved R_off for CenterRadius).</summary>
    public double EffectiveOffsetRadius { get; init; }

    public CurveContinuityMetrics Metrics => SolveResult.Metrics;
    public int EffectiveDegree => SolveResult.EffectiveDegree;
    public int EffectiveSpans => SolveResult.EffectiveSpans;
    public double MeasuredCenterRadius => SolveResult.MeasuredCenterRadius;
    public double EffectiveFormFactor => SolveResult.EffectiveFormFactor;
    public bool CenterRadiusAchieved => SolveResult.CenterRadiusAchieved;
    public double ReachableMinCenterRadius => SolveResult.ReachableMinCenterRadius;
    public double ReachableMaxCenterRadius => SolveResult.ReachableMaxCenterRadius;
    public double MeasuredMinRadius => SolveResult.MeasuredMinRadius;
    public double MeasuredMinRadiusT => SolveResult.MeasuredMinRadiusT;
    public Point3d? MeasuredMinRadiusPoint => SolveResult.MeasuredMinRadiusPoint is { } p
        ? RhinoEdgeSampler.ToPoint3d(p)
        : null;
    public Vector3d? MeasuredMinRadiusNormal => SolveResult.MeasuredMinRadiusNormal is { } n
        ? RhinoEdgeSampler.ToVector3d(n)
        : null;
    public bool MinRadiusAdjusted => SolveResult.MinRadiusAdjusted;
    public bool MinRadiusAchieved => SolveResult.MinRadiusAchieved;

    public void Dispose()
    {
        Curve.Dispose();
        Side1InputCurve.Dispose();
        Side2InputCurve.Dispose();
        Side1TrimmedPreview?.Dispose();
        Side2TrimmedPreview?.Dispose();
    }
}

/// <summary>
/// Central Rhino service evaluating a <see cref="CurveFilletDefinition"/> into a <see cref="RhinoCurveFilletOutput"/>.
/// </summary>
public static class CurveFilletSolveService
{
    private const double CenterRadiusRelTol = 1e-4;
    private const int MaxCenterRadiusOuterIters = 14;

    /// <summary>
    /// Verifies that both parent curve/edge objects referenced by the definition still exist in the document.
    /// </summary>
    public static bool CanSolve(RhinoDoc doc, CurveFilletDefinition def, out string? missingReason)
    {
        missingReason = null;
        if (doc is null || def is null)
        {
            missingReason = "Invalid document or curve fillet definition.";
            return false;
        }

        if (!def.Side1Anchor.IsValid || !def.Side2Anchor.IsValid)
        {
            missingReason = "Missing Side 1 or Side 2 input curve reference.";
            return false;
        }

        if (doc.Objects.FindId(def.Side1Anchor.ObjectId) is null)
        {
            missingReason = "Side 1 parent object was not found in the document.";
            return false;
        }

        if (doc.Objects.FindId(def.Side2Anchor.ObjectId) is null)
        {
            missingReason = "Side 2 parent object was not found in the document.";
            return false;
        }

        return true;
    }

    public static bool TrySolve(
        RhinoDoc doc,
        CurveFilletDefinition def,
        out RhinoCurveFilletOutput? output,
        out string? error,
        IReadOnlyDictionary<Guid, Curve>? parentCurveOverrides = null,
        RhinoViewport? viewport = null,
        bool preferSavedViewDirection = false)
    {
        output = null;
        error = null;

        if (!CanSolve(doc, def, out string? missingReason))
        {
            error = missingReason;
            return false;
        }

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
        Curve? origCurve1 = null;
        Curve? origCurve2 = null;
        CurveFilletContactSolution? contact = null;
        NurbsCurve? nurbsCurve = null;
        Curve? trimPreview1 = null;
        Curve? trimPreview2 = null;
        bool transferred = false;

        try
        {
            if (!TryResolveInputCurve(doc, def.Side1Anchor, parentCurveOverrides, out origCurve1) || origCurve1 is null)
            {
                error = "Could not resolve Side 1 curve or surface edge geometry.";
                return false;
            }

            if (!TryResolveInputCurve(doc, def.Side2Anchor, parentCurveOverrides, out origCurve2) || origCurve2 is null)
            {
                error = "Could not resolve Side 2 curve or surface edge geometry.";
                return false;
            }

            var parameters = def.Parameters;
            double pick1 = System.Math.Clamp(double.IsFinite(def.Side1PickParamT) ? def.Side1PickParamT : 0.5, 0.0, 1.0);
            double pick2 = System.Math.Clamp(double.IsFinite(def.Side2PickParamT) ? def.Side2PickParamT : 0.5, 0.0, 1.0);

            if (!CurveFilletContactSolver.TryResolveFilletPlane(
                    origCurve1, origCurve2, pick1, pick2, parameters,
                    doc, viewport, preferSavedViewDirection, tol,
                    out Plane filletPlane, out error))
            {
                return false;
            }

            CurveFilletSolveResult? solveResult;
            double effectiveOffsetRadius;

            bool isCenterRadiusMode =
                parameters.ConstructionType == CurveFilletConstructionType.Radius &&
                parameters.SupportsFormFactor &&
                parameters.ResolveEffectiveSpecify() == CurveFilletSpecifyMode.CenterRadius;

            if (isCenterRadiusMode)
            {
                if (!TrySolveOuterCenterRadius(
                        origCurve1, origCurve2, pick1, pick2, filletPlane, parameters, tol,
                        out contact, out solveResult, out effectiveOffsetRadius, out error))
                {
                    return false;
                }
            }
            else
            {
                double sizeVal = parameters.ConstructionType == CurveFilletConstructionType.Radius
                    ? parameters.Radius
                    : parameters.ChordLength;

                effectiveOffsetRadius = sizeVal;
                if (!CurveFilletContactSolver.TrySolveContacts(
                        origCurve1, origCurve2, pick1, pick2, filletPlane,
                        parameters.ConstructionType, parameters.ChordalType, sizeVal, tol,
                        out contact, out error, parameters.Bias) || contact is null)
                {
                    return false;
                }

                solveResult = EvaluateCoreFillet(origCurve1, origCurve2, contact, parameters, tol);
            }

            if (contact is null || solveResult is null)
            {
                error ??= "Curve fillet solve failed.";
                return false;
            }

            nurbsCurve = RhinoCurveBuilder.ToNurbsCurve(solveResult.Curve);

            Vec3[] coreCps = solveResult.Curve.ControlPoints;
            var controlPoints = new Point3d[coreCps.Length];
            for (int i = 0; i < coreCps.Length; i++)
                controlPoints[i] = RhinoEdgeSampler.ToPoint3d(coreCps[i]);

            Point3d dot1 = origCurve1.PointAt(RhinoCurveEndpointSampler.NormalizedFractionToParameter(origCurve1.Domain, pick1));
            Point3d dot2 = origCurve2.PointAt(RhinoCurveEndpointSampler.NormalizedFractionToParameter(origCurve2.Domain, pick2));

            // Arc-length midpoint of the solved fillet for the main size handle.
            double filletLen = nurbsCurve.GetLength();
            Point3d arcMid = filletLen > 1e-9 && nurbsCurve.LengthParameter(0.5 * filletLen, out double tMid)
                ? nurbsCurve.PointAt(tMid)
                : nurbsCurve.PointAt(nurbsCurve.Domain.Mid);

            Vector3d handleVec = arcMid - contact.TheoreticalCorner;
            double handleLen = handleVec.Length;
            Vector3d handleDir = handleLen > 1e-9
                ? handleVec / handleLen
                : ComputeFallbackHandleDir(contact.ContactPoint1, contact.ContactPoint2, contact.TheoreticalCorner, filletPlane);

            // Build non-destructive trim/extend previews for FreeCurve inputs only.
            if (def.CanTrimSide1)
            {
                trimPreview1 = BuildTrimmedOrExtendedCurve(
                    origCurve1, contact.WorkCurve1, contact.Param1, contact.ContactPoint1,
                    contact.DepartureSign1, contact.Contact1OnOriginal, pick1, tol);
            }
            if (def.CanTrimSide2)
            {
                trimPreview2 = BuildTrimmedOrExtendedCurve(
                    origCurve2, contact.WorkCurve2, contact.Param2, contact.ContactPoint2,
                    contact.DepartureSign2, contact.Contact2OnOriginal, pick2, tol);
            }

            // Build curvature combs (fillet + short ~30% parent extensions).
            int combDensity = System.Math.Clamp(def.CombDensity, 8, 128);
            var filletComb = CurveFilletSolver.SampleCurveComb(solveResult.Curve, combDensity, isParentExtension: false);
            double extCombLen = System.Math.Max(filletLen * 0.30, 1e-3);
            int extDensity = System.Math.Max(6, combDensity / 3);
            var s1CombExt = SampleParentCombExtension(
                contact.WorkCurve1, contact.Param1, -contact.DepartureSign1, extCombLen, extDensity);
            var s2CombExt = SampleParentCombExtension(
                contact.WorkCurve2, contact.Param2, -contact.DepartureSign2, extCombLen, extDensity);

            output = new RhinoCurveFilletOutput
            {
                SolveResult = solveResult,
                Curve = nurbsCurve,
                ControlPoints = controlPoints,
                ContactPoint1 = contact.ContactPoint1,
                ContactPoint2 = contact.ContactPoint2,
                TheoreticalCorner = contact.TheoreticalCorner,
                FilletPlane = contact.FilletPlane,
                Side1InputCurve = origCurve1,
                Side2InputCurve = origCurve2,
                Side1QuadrantDot = dot1,
                Side2QuadrantDot = dot2,
                Side1TrimmedPreview = trimPreview1,
                Side2TrimmedPreview = trimPreview2,
                MainSizeHandleOrigin = contact.TheoreticalCorner,
                MainSizeHandleDir = handleDir,
                MainSizeHandleLength = handleLen,
                ArcMidPoint = arcMid,
                FilletCombPoints = filletComb,
                Side1CombExtension = s1CombExt,
                Side2CombExtension = s2CombExt,
                EffectiveOffsetRadius = effectiveOffsetRadius
            };

            transferred = true;
            return true;
        }
        catch (Exception ex)
        {
            error = ex.Message;
            return false;
        }
        finally
        {
            contact?.Dispose();
            if (!transferred)
            {
                nurbsCurve?.Dispose();
                origCurve1?.Dispose();
                origCurve2?.Dispose();
                trimPreview1?.Dispose();
                trimPreview2?.Dispose();
            }
        }
    }

    /// <summary>
    /// Outer 1D secant/bisection solver for SpecifyMode == CenterRadius: adjusts the rolling-circle
    /// offset radius R_off so that <see cref="CurveFilletSolveResult.MeasuredCenterRadius"/> matches
    /// <see cref="CurveFilletParameters.CenterRadius"/> within 1e-4 relative tolerance while keeping
    /// the user's Form Factor fixed.
    /// </summary>
    private static bool TrySolveOuterCenterRadius(
        Curve origCurve1,
        Curve origCurve2,
        double pick1,
        double pick2,
        Plane filletPlane,
        CurveFilletParameters parameters,
        double tol,
        out CurveFilletContactSolution? bestContact,
        out CurveFilletSolveResult? bestResult,
        out double bestROff,
        out string? error)
    {
        bestContact = null;
        bestResult = null;
        bestROff = parameters.CenterRadius;
        error = null;

        double targetR = parameters.CenterRadius;
        if (!double.IsFinite(targetR) || targetR <= 1e-7)
        {
            error = "Center Radius must be a positive number.";
            return false;
        }

        double minROff = System.Math.Max(targetR * 0.05, 1e-5);
        double maxROff = targetR * 20.0;

        bool EvalAtOffset(double rOff, out CurveFilletContactSolution? cSol, out CurveFilletSolveResult? sRes, out double measuredR)
        {
            cSol = null;
            sRes = null;
            measuredR = double.NaN;
            if (!CurveFilletContactSolver.TrySolveContacts(
                    origCurve1, origCurve2, pick1, pick2, filletPlane,
                    CurveFilletConstructionType.Radius, CurveFilletChordalType.ChordalLength, rOff, tol,
                    out cSol, out _, parameters.Bias) || cSol is null)
            {
                return false;
            }

            sRes = EvaluateCoreFillet(origCurve1, origCurve2, cSol, parameters, tol);
            measuredR = sRes.MeasuredCenterRadius;
            return double.IsFinite(measuredR) && measuredR > 0.0;
        }

        CurveFilletContactSolution? localBestContact = null;
        CurveFilletSolveResult? localBestResult = null;
        double localBestROff = targetR;
        double bestErr = double.PositiveInfinity;
        void ConsiderBest(double rOff, CurveFilletContactSolution cSol, CurveFilletSolveResult sRes, double mR)
        {
            double err = System.Math.Abs(mR - targetR);
            if (err < bestErr)
            {
                localBestContact?.Dispose();
                localBestContact = cSol;
                localBestResult = sRes;
                localBestROff = rOff;
                bestErr = err;
            }
            else
            {
                cSol.Dispose();
            }
        }

        double r0 = targetR;
        if (!EvalAtOffset(r0, out var c0, out var s0, out double m0) || c0 is null || s0 is null)
        {
            // Try a smaller initial offset if targetR was too large for the geometry.
            r0 = targetR * 0.5;
            if (!EvalAtOffset(r0, out c0, out s0, out m0) || c0 is null || s0 is null)
            {
                error = "Could not solve initial contact points for the requested Center Radius.";
                return false;
            }
        }

        ConsiderBest(r0, c0, s0, m0);
        if (bestErr <= CenterRadiusRelTol * targetR)
        {
            bestContact = localBestContact;
            bestResult = localBestResult;
            bestROff = localBestROff;
            return true;
        }

        // Second evaluation using proportional scaling estimate.
        double r1 = System.Math.Clamp(r0 * (targetR / System.Math.Max(m0, 1e-9)), minROff, maxROff);
        if (System.Math.Abs(r1 - r0) <= 1e-7 * targetR)
            r1 = System.Math.Clamp(r0 * (m0 < targetR ? 1.25 : 0.8), minROff, maxROff);

        double m1;
        if (EvalAtOffset(r1, out var c1, out var s1, out m1) && c1 is not null && s1 is not null)
        {
            ConsiderBest(r1, c1, s1, m1);
            if (bestErr <= CenterRadiusRelTol * targetR)
            {
                bestContact = localBestContact;
                bestResult = localBestResult;
                bestROff = localBestROff;
                return true;
            }
        }
        else
        {
            bestContact = localBestContact;
            bestResult = localBestResult;
            bestROff = localBestROff;
            return bestContact is not null && bestResult is not null;
        }

        // Maintain bracket [lo, hi] if signs differ, otherwise take safeguarded secant steps.
        double loR = double.NaN, hiR = double.NaN;
        double f0 = m0 - targetR;
        double f1 = m1 - targetR;
        if (f0 < 0.0 && f1 > 0.0) { loR = r0; hiR = r1; }
        else if (f1 < 0.0 && f0 > 0.0) { loR = r1; hiR = r0; }

        double prevR = r0, prevF = f0;
        double curR = r1, curF = f1;

        for (int iter = 0; iter < MaxCenterRadiusOuterIters; iter++)
        {
            double nextR;
            double df = curF - prevF;
            if (System.Math.Abs(df) > 1e-12)
            {
                nextR = curR - curF * (curR - prevR) / df;
            }
            else if (double.IsFinite(loR) && double.IsFinite(hiR))
            {
                nextR = 0.5 * (loR + hiR);
            }
            else
            {
                nextR = curR * (targetR / System.Math.Max(curF + targetR, 1e-9));
            }

            // Safeguard inside bracket if we have one.
            if (double.IsFinite(loR) && double.IsFinite(hiR))
            {
                double bMin = System.Math.Min(loR, hiR);
                double bMax = System.Math.Max(loR, hiR);
                if (!double.IsFinite(nextR) || nextR <= bMin || nextR >= bMax)
                    nextR = 0.5 * (bMin + bMax);
            }

            nextR = System.Math.Clamp(nextR, minROff, maxROff);
            if (System.Math.Abs(nextR - curR) <= 1e-9 * System.Math.Max(1.0, curR))
                break;

            if (!EvalAtOffset(nextR, out var cn, out var sn, out double mn) || cn is null || sn is null)
            {
                if (double.IsFinite(loR) && double.IsFinite(hiR))
                {
                    // Shrink upper bound if large R failed.
                    hiR = 0.5 * (loR + nextR);
                    continue;
                }
                break;
            }

            ConsiderBest(nextR, cn, sn, mn);
            double fn = mn - targetR;
            if (System.Math.Abs(fn) <= CenterRadiusRelTol * targetR)
                break;

            if (fn < 0.0)
            {
                if (!double.IsFinite(loR) || nextR > loR) loR = nextR;
            }
            else
            {
                if (!double.IsFinite(hiR) || nextR < hiR) hiR = nextR;
            }

            prevR = curR;
            prevF = curF;
            curR = nextR;
            curF = fn;
        }

        if (localBestResult is not null && bestErr > 1e-3 * targetR)
        {
            localBestResult = new CurveFilletSolveResult
            {
                Curve = localBestResult.Curve,
                EffectiveDegree = localBestResult.EffectiveDegree,
                EffectiveSpans = localBestResult.EffectiveSpans,
                Metrics = localBestResult.Metrics,
                Side1DepartureTangent = localBestResult.Side1DepartureTangent,
                Side2DepartureTangent = localBestResult.Side2DepartureTangent,
                EffectiveFormFactor = localBestResult.EffectiveFormFactor,
                MeasuredCenterRadius = localBestResult.MeasuredCenterRadius,
                CenterRadiusAchieved = false,
                ReachableMinCenterRadius = localBestResult.ReachableMinCenterRadius,
                ReachableMaxCenterRadius = localBestResult.ReachableMaxCenterRadius,
                MeasuredMinRadius = localBestResult.MeasuredMinRadius,
                MeasuredMinRadiusT = localBestResult.MeasuredMinRadiusT,
                MeasuredMinRadiusPoint = localBestResult.MeasuredMinRadiusPoint,
                MeasuredMinRadiusNormal = localBestResult.MeasuredMinRadiusNormal,
                MinRadiusAdjusted = localBestResult.MinRadiusAdjusted,
                MinRadiusAchieved = localBestResult.MinRadiusAchieved
            };
        }

        bestContact = localBestContact;
        bestResult = localBestResult;
        bestROff = localBestROff;
        return bestContact is not null && bestResult is not null;
    }

    private static CurveFilletSolveResult EvaluateCoreFillet(
        Curve origCurve1,
        Curve origCurve2,
        CurveFilletContactSolution contact,
        CurveFilletParameters parameters,
        double tol)
    {
        Vec3 cornerVec = RhinoEdgeSampler.ToVec3(contact.TheoreticalCorner);
        Vec3 planeNormal = RhinoEdgeSampler.ToVec3(contact.FilletPlane.ZAxis);

        var c1 = SampleContactConstraint(
            origCurve1, contact.WorkCurve1, contact.Param1, contact.Contact1OnOriginal,
            contact.DepartureSign1, contact.ContactPoint2, contact.TheoreticalCorner, tol);
        var c2 = SampleContactConstraint(
            origCurve2, contact.WorkCurve2, contact.Param2, contact.Contact2OnOriginal,
            contact.DepartureSign2, contact.ContactPoint1, contact.TheoreticalCorner, tol);

        return CurveFilletSolver.Solve(c1, c2, parameters, cornerVec, planeNormal);
    }

    private static CurveEndpointConstraint SampleContactConstraint(
        Curve origCurve,
        Curve workCurve,
        double tWork,
        bool onOriginal,
        double departureSign,
        Point3d otherContactPt,
        Point3d theoreticalCorner,
        double tol)
    {
        Curve evalCurve = workCurve;
        double tEval = tWork;

        if (onOriginal)
        {
            Point3d pWork = workCurve.PointAt(tWork);
            if (origCurve.ClosestPoint(pWork, out double tOrig) &&
                origCurve.PointAt(tOrig).DistanceTo(pWork) <= System.Math.Max(tol * 20.0, 1e-3))
            {
                evalCurve = origCurve;
                tEval = tOrig;
            }
        }

        EvaluateCurveDerivatives3(evalCurve, tEval, out Point3d pt, out Vec3 d1, out Vec3 d2, out Vec3 d3);

        // Align FlipTangent so CurveFilletSolver.OrientConstraintTowardCorner reproduces our 2D quadrant sign.
        Vec3 unitRaw = d1.UnitizeOrDefault(Vec3.XAxis);
        Vec3 toCorner = RhinoEdgeSampler.ToVec3(theoreticalCorner) - RhinoEdgeSampler.ToVec3(pt);
        if (toCorner.LengthSquared <= 1e-16)
            toCorner = RhinoEdgeSampler.ToVec3(otherContactPt) - RhinoEdgeSampler.ToVec3(pt);

        double solverAutoSign = Vec3.Dot(unitRaw, toCorner) < -1e-12 ? -1.0 : 1.0;
        bool flipNeeded = (solverAutoSign * departureSign) < 0.0;

        return CurveEndpointConstraint.FromCurveDerivatives(
            RhinoEdgeSampler.ToVec3(pt),
            d1, d2, d3,
            surface: null,
            flipTangent: flipNeeded);
    }

    private static void EvaluateCurveDerivatives3(
        Curve curve,
        double t,
        out Point3d point,
        out Vec3 d1,
        out Vec3 d2,
        out Vec3 d3)
    {
        Interval dom = curve.Domain;
        double tClamped = System.Math.Clamp(double.IsFinite(t) ? t : dom.Mid, dom.T0, dom.T1);
        point = curve.PointAt(tClamped);

        double eps = System.Math.Max(dom.Length * 1e-9, 1e-12);
        CurveEvaluationSide side = tClamped <= dom.T0 + eps
            ? CurveEvaluationSide.Above
            : (tClamped >= dom.T1 - eps ? CurveEvaluationSide.Below : CurveEvaluationSide.Default);

        Vector3d[]? ders = curve.DerivativeAt(tClamped, 3, side);
        if (ders is not null && ders.Length >= 2 && ders[1].IsValid && ders[1].Length > 1e-12)
        {
            d1 = RhinoEdgeSampler.ToVec3(ders[1]);
            d2 = ders.Length >= 3 && ders[2].IsValid ? RhinoEdgeSampler.ToVec3(ders[2]) : Vec3.Zero;
            d3 = ders.Length >= 4 && ders[3].IsValid ? RhinoEdgeSampler.ToVec3(ders[3]) : Vec3.Zero;
            return;
        }

        Vector3d tan = curve.TangentAt(tClamped);
        d1 = tan.IsValid ? RhinoEdgeSampler.ToVec3(tan) : Vec3.XAxis;
        d2 = Vec3.Zero;
        d3 = Vec3.Zero;
    }

    private static bool TryResolveInputCurve(
        RhinoDoc doc,
        CurveAnchorRef anchor,
        IReadOnlyDictionary<Guid, Curve>? overrides,
        out Curve? curve)
    {
        curve = null;
        if (anchor.Kind == CurveAnchorKind.FreeCurve &&
            overrides is not null &&
            overrides.TryGetValue(anchor.ObjectId, out Curve? preTrim) &&
            preTrim is not null && preTrim.IsValid)
        {
            curve = preTrim.DuplicateCurve();
            return curve is not null;
        }

        return RhinoCurveEndpointSampler.TryResolveCurveForSampling(doc, anchor, out curve);
    }

    /// <summary>
    /// Builds the kept (trimmed or smoothly extended) segment of a free parent curve so it meets
    /// <paramref name="contactPt"/> cleanly. Returns null for closed curves or invalid splits.
    /// </summary>
    private static Curve? BuildTrimmedOrExtendedCurve(
        Curve origCurve,
        Curve workCurve,
        double tWork,
        Point3d contactPt,
        double departureSign,
        bool contactOnOriginal,
        double pickFrac,
        double tol)
    {
        if (origCurve.IsClosed)
            return null;

        Interval dom = origCurve.Domain;
        double tPick = RhinoCurveEndpointSampler.NormalizedFractionToParameter(dom, pickFrac);

        if (contactOnOriginal && origCurve.ClosestPoint(contactPt, out double tContact))
        {
            double endEps = System.Math.Max(dom.Length * 1e-6, 1e-9);
            if (tContact <= dom.T0 + endEps || tContact >= dom.T1 - endEps)
            {
                // Contact is already right at an endpoint of origCurve.
                return origCurve.DuplicateCurve();
            }

            // Kept segment lies on the opposite side of departureSign (same side as tPick).
            Interval keepDom = departureSign > 0.0
                ? new Interval(dom.T0, tContact)
                : new Interval(tContact, dom.T1);

            if (keepDom.Length <= endEps)
            {
                // Fallback to whichever side contains tPick.
                keepDom = tPick <= tContact
                    ? new Interval(dom.T0, tContact)
                    : new Interval(tContact, dom.T1);
            }

            Curve? trimmed = origCurve.Trim(keepDom);
            if (trimmed is not null && trimmed.IsValid && trimmed.GetLength() > tol)
                return trimmed;
            trimmed?.Dispose();
            return null;
        }

        // Contact point lies beyond an endpoint of origCurve (gap): smoothly extend the nearer end.
        double distStart = origCurve.PointAtStart.DistanceTo(contactPt);
        double distEnd = origCurve.PointAtEnd.DistanceTo(contactPt);
        CurveEnd extendEnd = distStart <= distEnd ? CurveEnd.Start : CurveEnd.End;
        double gapDist = System.Math.Min(distStart, distEnd);

        // Try extending the original curve directly to the contact point.
        Curve? extended = origCurve.Extend(extendEnd, CurveExtensionStyle.Smooth, contactPt)
            ?? origCurve.Extend(extendEnd, CurveExtensionStyle.Line, contactPt);

        if (extended is not null && extended.IsValid)
        {
            double endErr = extendEnd == CurveEnd.Start
                ? extended.PointAtStart.DistanceTo(contactPt)
                : extended.PointAtEnd.DistanceTo(contactPt);
            if (endErr <= System.Math.Max(tol * 20.0, 1e-2))
                return extended;

            extended.Dispose();
        }

        // Fallback: trim the already-extended workCurve from the original far endpoint to tWork.
        Point3d farEndPt = extendEnd == CurveEnd.Start ? origCurve.PointAtEnd : origCurve.PointAtStart;
        if (workCurve.ClosestPoint(farEndPt, out double tFar))
        {
            Interval keepWork = tFar <= tWork
                ? new Interval(tFar, tWork)
                : new Interval(tWork, tFar);

            if (keepWork.Length > 1e-9)
            {
                Curve? trimmedWork = workCurve.Trim(keepWork);
                if (trimmedWork is not null && trimmedWork.IsValid && trimmedWork.GetLength() > tol)
                    return trimmedWork;
                trimmedWork?.Dispose();
            }
        }

        // Last resort: extend by gapDist and trim at closest point.
        if (gapDist > tol)
        {
            using Curve? overExt = origCurve.Extend(extendEnd, gapDist * 1.5, CurveExtensionStyle.Smooth)
                ?? origCurve.Extend(extendEnd, gapDist * 1.5, CurveExtensionStyle.Line);
            if (overExt is not null && overExt.IsValid && overExt.ClosestPoint(contactPt, out double tExt))
            {
                Interval extKeep = extendEnd == CurveEnd.Start
                    ? new Interval(tExt, overExt.Domain.T1)
                    : new Interval(overExt.Domain.T0, tExt);
                Curve? finalExt = overExt.Trim(extKeep);
                if (finalExt is not null && finalExt.IsValid)
                    return finalExt;
                finalExt?.Dispose();
            }
        }

        return null;
    }

    private static FilletCurvatureCombPoint[] SampleParentCombExtension(
        Curve curve,
        double tContact,
        double awayDirSign,
        double targetArcLen,
        int sampleCount)
    {
        int count = System.Math.Max(2, sampleCount);
        var samples = new List<FilletCurvatureCombPoint>(count);

        Interval dom = curve.Domain;
        double totalLen = curve.GetLength();
        if (totalLen <= 1e-9)
            return Array.Empty<FilletCurvatureCombPoint>();

        double contactLen = tContact > dom.T0 + 1e-12
            ? curve.GetLength(new Interval(dom.T0, System.Math.Clamp(tContact, dom.T0, dom.T1)))
            : 0.0;

        double endLen = System.Math.Clamp(contactLen + awayDirSign * targetArcLen, 0.0, totalLen);
        double spanLen = System.Math.Abs(endLen - contactLen);
        if (spanLen <= 1e-6)
            return Array.Empty<FilletCurvatureCombPoint>();

        for (int i = 0; i < count; i++)
        {
            double frac = (double)i / (count - 1);
            double sLen = contactLen + frac * (endLen - contactLen);
            if (!curve.LengthParameter(sLen, out double t))
                continue;

            Vector3d[]? ders = curve.DerivativeAt(t, 2);
            if (ders is null || ders.Length < 3)
                continue;

            Vec3 p = RhinoEdgeSampler.ToVec3(curve.PointAt(t));
            Vec3 d1 = RhinoEdgeSampler.ToVec3(ders[1]);
            Vec3 d2 = RhinoEdgeSampler.ToVec3(ders[2]);

            double speedSq = d1.LengthSquared;
            if (speedSq <= 1e-18)
            {
                samples.Add(new FilletCurvatureCombPoint(p, Vec3.Zero, 0.0, IsParentExtension: true));
                continue;
            }

            Vec3 unitT = d1 / System.Math.Sqrt(speedSq);
            Vec3 kappaVec = d2.ProjectOntoPlane(unitT) / speedSq;
            double kappa = kappaVec.Length;
            Vec3 combNormal = kappa > 1e-12 ? (-kappaVec / kappa) : Vec3.Zero;
            samples.Add(new FilletCurvatureCombPoint(p, combNormal, kappa, IsParentExtension: true));
        }

        return samples.ToArray();
    }

    private static Vector3d ComputeFallbackHandleDir(Point3d p1, Point3d p2, Point3d corner, Plane plane)
    {
        Point3d mid = 0.5 * (p1 + p2);
        Vector3d v = mid - corner;
        if (v.IsValid && v.Unitize())
            return v;

        Vector3d chord = p2 - p1;
        Vector3d perp = Vector3d.CrossProduct(plane.ZAxis, chord);
        return perp.IsValid && perp.Unitize() ? perp : plane.XAxis;
    }
}
