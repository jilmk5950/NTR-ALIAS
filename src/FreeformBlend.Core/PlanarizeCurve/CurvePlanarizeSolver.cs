using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;

namespace FreeformBlend.Core.PlanarizeCurve;

/// <summary>
/// Pure-C# Autodesk Alias 2026-style Curve Planarize solver.
/// Flattens each input curve independently onto its Best-fit plane (with optional Lock Ends),
/// View-based plane (with automatic collinear fallback to Best-fit), or active Rhino CPlane,
/// strictly preserving degree, knot vector, span count, and rational NURBS weights.
/// </summary>
public static class CurvePlanarizeSolver
{
    private const int DeviationCurveSamples = 65;

    /// <summary>
    /// Solves Curve Planarize across one or more input curves (each curve computes its own plane independently).
    /// </summary>
    /// <param name="curves">Original input curves (never mutated).</param>
    /// <param name="parameters">Curve Planarize parameters.</param>
    /// <param name="viewDirection">Active viewport camera look direction used in <see cref="CurvePlanarizePlaneMode.View"/> mode.</param>
    /// <param name="constructionPlane">Active viewport CPlane used in <see cref="CurvePlanarizePlaneMode.CPlane"/> mode.</param>
    public static CurvePlanarizeSolveResult Solve(
        IReadOnlyList<BSplineCurveData> curves,
        CurvePlanarizeParameters parameters,
        Vec3 viewDirection,
        PlanarizePlane constructionPlane)
    {
        if (curves is null || curves.Count == 0)
        {
            return new CurvePlanarizeSolveResult
            {
                Success = false,
                ErrorMessage = "No target curves supplied."
            };
        }

        parameters ??= CurvePlanarizeParameters.Default;

        if (parameters.PlaneMode == CurvePlanarizePlaneMode.CPlane && !constructionPlane.IsValid)
        {
            return new CurvePlanarizeSolveResult
            {
                Success = false,
                ErrorMessage = "Active construction plane (CPlane) is invalid."
            };
        }

        var itemResults = new List<CurvePlanarizeItemResult>(curves.Count);
        double overallMaxCvMove = 0.0;
        double overallMaxCrvDev = 0.0;
        double overallMaxResidual = 0.0;
        int viewFallbackCount = 0;

        for (int i = 0; i < curves.Count; i++)
        {
            BSplineCurveData orig = curves[i];
            var solvedItem = SolveSingleCurve(i, orig, parameters, viewDirection, constructionPlane);
            itemResults.Add(solvedItem);

            if (solvedItem.ViewFellBackToBestFit)
                viewFallbackCount++;

            if (solvedItem.MaxCvDisplacement > overallMaxCvMove)
                overallMaxCvMove = solvedItem.MaxCvDisplacement;

            if (solvedItem.MaxCurveDeviation > overallMaxCrvDev)
                overallMaxCrvDev = solvedItem.MaxCurveDeviation;

            if (solvedItem.MaxPlanarityResidual > overallMaxResidual)
                overallMaxResidual = solvedItem.MaxPlanarityResidual;
        }

        return new CurvePlanarizeSolveResult
        {
            Success = true,
            Curves = itemResults,
            MaxCvDisplacement = overallMaxCvMove,
            MaxCurveDeviation = overallMaxCrvDev,
            MaxPlanarityResidual = overallMaxResidual,
            ViewFallbackCount = viewFallbackCount
        };
    }

    private static CurvePlanarizeItemResult SolveSingleCurve(
        int curveIndex,
        BSplineCurveData orig,
        CurvePlanarizeParameters parameters,
        Vec3 viewDirection,
        PlanarizePlane constructionPlane)
    {
        Vec3[] origCps = orig.ControlPoints;
        int n = origCps.Length;
        var solvedCps = new Vec3[n];
        Array.Copy(origCps, solvedCps, n);

        if (!TryComputeTargetPlane(origCps, parameters, viewDirection, constructionPlane, out PlanarizePlane plane, out bool viewFellBack))
        {
            return new CurvePlanarizeItemResult
            {
                CurveIndex = curveIndex,
                Curve = CloneCurveWithNewControlPoints(orig, solvedCps),
                Plane = default,
                MaxCvDisplacement = 0.0,
                MaxCurveDeviation = 0.0,
                MaxDeviationOriginalPoint = Vec3.Zero,
                MaxDeviationMovedPoint = Vec3.Zero,
                MaxPlanarityResidual = 0.0,
                WasModified = false,
                ViewFellBackToBestFit = viewFellBack
            };
        }

        bool lockEndpoints =
            parameters.PlaneMode == CurvePlanarizePlaneMode.View ||
            (parameters.PlaneMode == CurvePlanarizePlaneMode.Best && parameters.LockEnds);

        int startIdx = lockEndpoints ? 1 : 0;
        int endIdx = lockEndpoints ? n - 2 : n - 1;

        double maxCvMove = 0.0;
        for (int k = startIdx; k <= endIdx; k++)
        {
            Vec3 p = origCps[k];
            Vec3 projected = plane.ProjectClosestPoint(p);
            solvedCps[k] = projected;

            double disp = Vec3.Distance(p, projected);
            if (disp > maxCvMove)
                maxCvMove = disp;
        }

        double maxResidual = 0.0;
        for (int k = 0; k < n; k++)
        {
            double dist = System.Math.Abs(plane.SignedDistanceTo(solvedCps[k]));
            if (dist > maxResidual)
                maxResidual = dist;
        }

        BSplineCurveData solvedCurve = CloneCurveWithNewControlPoints(orig, solvedCps);
        bool modified = maxCvMove > 1e-12;

        double maxCrvDev = 0.0;
        Vec3 devOrigPt = Vec3.Zero;
        Vec3 devMovedPt = Vec3.Zero;
        if (modified && parameters.CheckDeviation)
        {
            EvaluateMaxCurveDeviation(orig, solvedCurve, out maxCrvDev, out devOrigPt, out devMovedPt);
        }

        return new CurvePlanarizeItemResult
        {
            CurveIndex = curveIndex,
            Curve = solvedCurve,
            Plane = plane,
            MaxCvDisplacement = maxCvMove,
            MaxCurveDeviation = maxCrvDev,
            MaxDeviationOriginalPoint = devOrigPt,
            MaxDeviationMovedPoint = devMovedPt,
            MaxPlanarityResidual = maxResidual,
            WasModified = modified,
            ViewFellBackToBestFit = viewFellBack
        };
    }

    private static bool TryComputeTargetPlane(
        IReadOnlyList<Vec3> controlPoints,
        CurvePlanarizeParameters parameters,
        Vec3 viewDirection,
        PlanarizePlane constructionPlane,
        out PlanarizePlane plane,
        out bool viewFellBackToBestFit)
    {
        plane = default;
        viewFellBackToBestFit = false;

        if (parameters.PlaneMode == CurvePlanarizePlaneMode.CPlane)
        {
            if (!constructionPlane.IsValid)
                return false;

            plane = constructionPlane;
            return true;
        }

        // Curves with fewer than 3 CVs (e.g., straight lines) are already planar for Best / View modes.
        if (controlPoints.Count < 3)
            return false;

        if (parameters.PlaneMode == CurvePlanarizePlaneMode.View)
        {
            return PlanarizeHullSolver.TryComputeSingleRowPlane(
                controlPoints,
                PlanarizePlaneMode.ViewBased,
                viewDirection,
                out plane,
                out viewFellBackToBestFit);
        }

        // Best mode:
        if (parameters.LockEnds)
        {
            return PlanarizeHullSolver.TryComputeSingleRowPlane(
                controlPoints,
                PlanarizePlaneMode.BestFit,
                viewDirection,
                out plane,
                out _);
        }

        // Unconstrained 3D PCA least-squares plane; falls back to endpoint-constrained plane if degenerate.
        if (PlanarizeHullSolver.TryComputeBestFitPlane3D(controlPoints, out plane))
            return true;

        return PlanarizeHullSolver.TryComputeSingleRowPlane(
            controlPoints,
            PlanarizePlaneMode.BestFit,
            viewDirection,
            out plane,
            out _);
    }

    private static BSplineCurveData CloneCurveWithNewControlPoints(BSplineCurveData source, Vec3[] newControlPoints)
    {
        var knotsCopy = new double[source.Knots.Length];
        Array.Copy(source.Knots, knotsCopy, source.Knots.Length);

        double[]? weightsCopy = null;
        if (source.Weights is not null)
        {
            weightsCopy = new double[source.Weights.Length];
            Array.Copy(source.Weights, weightsCopy, source.Weights.Length);
        }

        return new BSplineCurveData
        {
            Degree = source.Degree,
            Knots = knotsCopy,
            ControlPoints = newControlPoints,
            Weights = weightsCopy
        };
    }

    private static void EvaluateMaxCurveDeviation(
        BSplineCurveData original,
        BSplineCurveData solved,
        out double maxDeviation,
        out Vec3 maxOriginalPoint,
        out Vec3 maxMovedPoint)
    {
        maxDeviation = 0.0;
        maxOriginalPoint = Vec3.Zero;
        maxMovedPoint = Vec3.Zero;

        double tMin = original.Knots[original.Degree];
        double tMax = original.Knots[original.Count];
        double span = tMax - tMin;
        if (span <= 1e-15 || !double.IsFinite(span))
            return;

        for (int i = 0; i < DeviationCurveSamples; i++)
        {
            double t = tMin + span * ((double)i / (DeviationCurveSamples - 1));
            BSplineBasis.EvaluateCurveRational(original, t, out Vec3 p0, out _, out _, out _);
            BSplineBasis.EvaluateCurveRational(solved, t, out Vec3 p1, out _, out _, out _);

            double d = Vec3.Distance(p0, p1);
            if (d > maxDeviation)
            {
                maxDeviation = d;
                maxOriginalPoint = p0;
                maxMovedPoint = p1;
            }
        }
    }
}
