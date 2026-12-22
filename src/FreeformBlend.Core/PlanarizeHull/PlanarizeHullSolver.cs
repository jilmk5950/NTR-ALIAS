using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.PlanarizeHull;

/// <summary>
/// Pure-C# Autodesk Alias 2026-style Planarize Hull solver.
/// Supports Single (including multi-surface Shift shared-plane coplanar flattening),
/// All U, All V, and U and V (iterative alternating projection), with Best fit and View based planes,
/// Include Edges protection, Adaptive / Closest point / Closest boundary projection vectors,
/// rational NURBS weight preservation, and exact surface deviation diagnostics.
/// </summary>
public static class PlanarizeHullSolver
{
    /// <summary>
    /// Minimum |dot(crossHullUnit, planeNormal)| (~8.6 deg) before Adaptive / ClosestBoundary
    /// safely falls back to ClosestPoint projection to prevent runaway CV blow-up.
    /// </summary>
    public const double MinProjectionCosine = 0.15;

    private const double ConvergenceTolerance = 1e-11;
    private const int DeviationGridSamples = 21;

    /// <summary>
    /// Solves Planarize Hull across one or more input surfaces.
    /// </summary>
    /// <param name="surfaces">Original input surfaces (never mutated).</param>
    /// <param name="parameters">Planarize Hull parameters.</param>
    /// <param name="selectedRows">
    /// Selected hull rows used when <see cref="PlanarizeHullParameters.Type"/> is <see cref="PlanarizeHullType.Single"/>.
    /// When multiple rows are supplied in Single mode, all selected rows are flattened onto one shared plane.
    /// </param>
    /// <param name="viewDirection">
    /// Active viewport camera look direction (unit or non-unit vector) used when <see cref="PlanarizePlaneMode.ViewBased"/> is active.
    /// </param>
    public static PlanarizeHullSolveResult Solve(
        IReadOnlyList<BSplineSurfaceData> surfaces,
        PlanarizeHullParameters parameters,
        IReadOnlyList<PlanarizeHullRowRef>? selectedRows,
        Vec3 viewDirection)
    {
        if (surfaces is null || surfaces.Count == 0)
        {
            return new PlanarizeHullSolveResult
            {
                Success = false,
                ErrorMessage = "No target surfaces supplied."
            };
        }

        parameters ??= PlanarizeHullParameters.Default;

        var workingGrids = new Vec3[surfaces.Count][,];
        for (int s = 0; s < surfaces.Count; s++)
            workingGrids[s] = CloneGrid(surfaces[s].ControlPoints);

        var rowResults = new List<PlanarizeHullRowResult>();
        PlanarizePlane? sharedPlane = null;
        int iterationsPerformed = 1;
        int viewFallbackCount = 0;
        int projectionFallbackCount = 0;

        switch (parameters.Type)
        {
            case PlanarizeHullType.Single:
            {
                var validRows = FilterValidRows(surfaces, selectedRows);
                if (validRows.Count == 0)
                {
                    return BuildUnmodifiedResult(surfaces, parameters.CheckDeviation);
                }

                // Each selected hull row computes and flattens onto its own plane (anchoring its own end CVs).
                var snapshots = new Vec3[surfaces.Count][,];
                for (int s = 0; s < surfaces.Count; s++)
                    snapshots[s] = CloneGrid(workingGrids[s]);

                for (int r = 0; r < validRows.Count; r++)
                {
                    var rowRef = validRows[r];
                    var rowPts = ExtractRowPoints(snapshots[rowRef.SurfaceIndex], rowRef.Direction, rowRef.RowIndex);

                    if (!TryComputeSingleRowPlane(rowPts, parameters.PlaneMode, viewDirection, out PlanarizePlane plane, out bool fellBack))
                        continue;

                    if (fellBack)
                        viewFallbackCount++;

                    if (validRows.Count == 1)
                        sharedPlane = plane;

                    ApplyRowProjection(
                        snapshots[rowRef.SurfaceIndex],
                        workingGrids[rowRef.SurfaceIndex],
                        rowRef.Direction,
                        rowRef.RowIndex,
                        plane,
                        parameters.ProjectVector,
                        lockEndpoints: true,
                        out double rowMaxMove,
                        out int projFallbacks);

                    projectionFallbackCount += projFallbacks;
                    double residual = MeasureRowPlanarityResidual(
                        workingGrids[rowRef.SurfaceIndex], rowRef.Direction, rowRef.RowIndex, plane);
                    rowResults.Add(new PlanarizeHullRowResult(
                        rowRef, plane, rowMaxMove, residual, fellBack, projFallbacks));
                }

                break;
            }

            case PlanarizeHullType.AllU:
            case PlanarizeHullType.AllV:
            {
                var dir = parameters.Type == PlanarizeHullType.AllU
                    ? PlanarizeHullDirection.U
                    : PlanarizeHullDirection.V;

                for (int s = 0; s < surfaces.Count; s++)
                {
                    RunSingleDirectionPass(
                        s,
                        workingGrids[s],
                        dir,
                        parameters,
                        viewDirection,
                        rowResults,
                        ref viewFallbackCount,
                        ref projectionFallbackCount);
                }

                break;
            }

            case PlanarizeHullType.UAndV:
            {
                int maxIter = parameters.EffectiveIterations;
                iterationsPerformed = 0;

                for (int iter = 0; iter < maxIter; iter++)
                {
                    iterationsPerformed++;
                    double iterMaxDelta = 0.0;
                    bool isLastOrFinal = iter == maxIter - 1;
                    var iterRows = isLastOrFinal ? rowResults : null;

                    for (int s = 0; s < surfaces.Count; s++)
                    {
                        double deltaU = RunSingleDirectionPass(
                            s,
                            workingGrids[s],
                            PlanarizeHullDirection.U,
                            parameters,
                            viewDirection,
                            iterRows,
                            ref viewFallbackCount,
                            ref projectionFallbackCount);

                        double deltaV = RunSingleDirectionPass(
                            s,
                            workingGrids[s],
                            PlanarizeHullDirection.V,
                            parameters,
                            viewDirection,
                            iterRows,
                            ref viewFallbackCount,
                            ref projectionFallbackCount);

                        iterMaxDelta = System.Math.Max(iterMaxDelta, System.Math.Max(deltaU, deltaV));
                    }

                    if (iterMaxDelta < ConvergenceTolerance)
                    {
                        if (!isLastOrFinal)
                        {
                            // Record final plane residuals for diagnostics on early convergence.
                            CollectCurrentRowDiagnostics(surfaces, workingGrids, parameters, viewDirection, rowResults);
                        }
                        break;
                    }
                }

                break;
            }
        }

        // Build final per-surface results and evaluate deviation metrics.
        var surfaceResults = new List<PlanarizeHullSurfaceResult>(surfaces.Count);
        double overallMaxCvMove = 0.0;
        double overallMaxSrfDev = 0.0;
        double overallMaxResidual = 0.0;

        for (int i = 0; i < rowResults.Count; i++)
            overallMaxResidual = System.Math.Max(overallMaxResidual, rowResults[i].MaxPlanarityResidual);

        for (int s = 0; s < surfaces.Count; s++)
        {
            var orig = surfaces[s];
            var solvedGrid = workingGrids[s];
            var solvedSurface = CloneSurfaceWithNewGrid(orig, solvedGrid);

            double srfMaxCvMove = ComputeMaxCvDisplacement(orig.ControlPoints, solvedGrid);
            bool modified = srfMaxCvMove > 1e-12;

            double maxSrfDev = 0.0;
            Vec3 devOrigPt = Vec3.Zero;
            Vec3 devMovedPt = Vec3.Zero;
            if (modified && parameters.CheckDeviation)
            {
                EvaluateMaxSurfaceDeviation(orig, solvedSurface, out maxSrfDev, out devOrigPt, out devMovedPt);
            }

            double srfResidual = 0.0;
            for (int r = 0; r < rowResults.Count; r++)
            {
                if (rowResults[r].Row.SurfaceIndex == s)
                    srfResidual = System.Math.Max(srfResidual, rowResults[r].MaxPlanarityResidual);
            }

            overallMaxCvMove = System.Math.Max(overallMaxCvMove, srfMaxCvMove);
            overallMaxSrfDev = System.Math.Max(overallMaxSrfDev, maxSrfDev);

            surfaceResults.Add(new PlanarizeHullSurfaceResult
            {
                SurfaceIndex = s,
                Surface = solvedSurface,
                MaxCvDisplacement = srfMaxCvMove,
                MaxSurfaceDeviation = maxSrfDev,
                MaxDeviationOriginalPoint = devOrigPt,
                MaxDeviationMovedPoint = devMovedPt,
                MaxPlanarityResidual = srfResidual,
                WasModified = modified
            });
        }

        return new PlanarizeHullSolveResult
        {
            Success = true,
            Surfaces = surfaceResults,
            RowResults = rowResults,
            SharedPlane = sharedPlane,
            MaxCvDisplacement = overallMaxCvMove,
            MaxSurfaceDeviation = overallMaxSrfDev,
            MaxPlanarityResidual = overallMaxResidual,
            IterationsPerformed = iterationsPerformed,
            ViewFallbackCount = viewFallbackCount,
            ProjectionFallbackCount = projectionFallbackCount
        };
    }

    /// <summary>
    /// Computes the target plane for a single CV hull row.
    /// - BestFit: exact closed-form least-squares plane constrained to pass through both end CVs.
    /// - ViewBased: plane spanned by viewDirection and (endCv - startCv); falls back to BestFit if collinear.
    /// </summary>
    public static bool TryComputeSingleRowPlane(
        IReadOnlyList<Vec3> rowPoints,
        PlanarizePlaneMode planeMode,
        Vec3 viewDirection,
        out PlanarizePlane plane,
        out bool fellBackToBestFit)
    {
        plane = default;
        fellBackToBestFit = false;

        int n = rowPoints.Count;
        if (n < 3)
            return false;

        Vec3 p0 = rowPoints[0];
        Vec3 pEnd = rowPoints[n - 1];
        Vec3 chord = pEnd - p0;

        if (planeMode == PlanarizePlaneMode.ViewBased)
        {
            if (viewDirection.TryUnitize(out Vec3 vUnit) && chord.TryUnitize(out Vec3 dUnit))
            {
                Vec3 cross = Vec3.Cross(vUnit, dUnit);
                if (cross.TryUnitize(out Vec3 normal, 1e-6))
                {
                    plane = new PlanarizePlane(p0, normal);
                    return true;
                }
            }

            fellBackToBestFit = true;
        }

        // BestFit constrained through p0 and pEnd.
        if (chord.TryUnitize(out Vec3 chordDir, 1e-10))
        {
            BuildOrthonormalBasis(chordDir, out Vec3 e1, out Vec3 e2);

            double sxx = 0.0;
            double sxy = 0.0;
            double syy = 0.0;
            for (int i = 1; i < n - 1; i++)
            {
                Vec3 v = rowPoints[i] - p0;
                double x = Vec3.Dot(v, e1);
                double y = Vec3.Dot(v, e2);
                sxx += x * x;
                sxy += x * y;
                syy += y * y;
            }

            // If all interior points lie on the chord line, pick an arbitrary deterministic perpendicular normal.
            if (sxx + syy <= 1e-24)
            {
                plane = new PlanarizePlane(p0, e1);
                return true;
            }

            // Smallest eigenvector of 2x2 symmetric matrix [[sxx, sxy], [sxy, syy]].
            double theta = 0.5 * System.Math.Atan2(2.0 * sxy, sxx - syy);
            double c1 = System.Math.Cos(theta);
            double s1 = System.Math.Sin(theta);
            double lam1 = sxx * c1 * c1 + 2.0 * sxy * c1 * s1 + syy * s1 * s1;

            double c2 = -s1;
            double s2 = c1;
            double lam2 = sxx * c2 * c2 + 2.0 * sxy * c2 * s2 + syy * s2 * s2;

            Vec3 normal = lam1 <= lam2
                ? e1 * c1 + e2 * s1
                : e1 * c2 + e2 * s2;

            if (normal.TryUnitize(out Vec3 unitNormal))
            {
                plane = new PlanarizePlane(p0, unitNormal);
                return true;
            }
        }

        // Closed / degenerate-chord fallback: unconstrained 3D PCA plane through p0.
        if (TryComputeBestFitPlane3D(rowPoints, out PlanarizePlane pcaPlane))
        {
            plane = new PlanarizePlane(p0, pcaPlane.Normal);
            return true;
        }

        return false;
    }

    /// <summary>
    /// Computes a shared plane across multiple selected hull rows (Single mode + Shift multi-surface selection, Scheme A).
    /// - BestFit: 3D least-squares PCA plane across all CVs of all selected rows.
    /// - ViewBased: plane spanned by viewDirection and the chord joining the farthest pair of row endpoints.
    /// </summary>
    public static bool TryComputeSharedMultiRowPlane(
        Vec3[][,] grids,
        IReadOnlyList<PlanarizeHullRowRef> rows,
        PlanarizePlaneMode planeMode,
        Vec3 viewDirection,
        out PlanarizePlane plane,
        out bool fellBackToBestFit)
    {
        plane = default;
        fellBackToBestFit = false;

        var allPoints = new List<Vec3>();
        var endpoints = new List<Vec3>(rows.Count * 2);

        for (int r = 0; r < rows.Count; r++)
        {
            var rowRef = rows[r];
            var pts = ExtractRowPoints(grids[rowRef.SurfaceIndex], rowRef.Direction, rowRef.RowIndex);
            if (pts.Length == 0)
                continue;

            allPoints.AddRange(pts);
            endpoints.Add(pts[0]);
            endpoints.Add(pts[^1]);
        }

        if (allPoints.Count < 3)
            return false;

        if (planeMode == PlanarizePlaneMode.ViewBased)
        {
            // Find the farthest pair of endpoints across all selected rows to define the outer span chord.
            Vec3 bestA = endpoints[0];
            Vec3 bestB = endpoints[^1];
            double bestDistSq = -1.0;
            for (int i = 0; i < endpoints.Count; i++)
            {
                for (int j = i + 1; j < endpoints.Count; j++)
                {
                    double dSq = (endpoints[j] - endpoints[i]).LengthSquared;
                    if (dSq > bestDistSq)
                    {
                        bestDistSq = dSq;
                        bestA = endpoints[i];
                        bestB = endpoints[j];
                    }
                }
            }

            if (bestDistSq > 1e-20 &&
                viewDirection.TryUnitize(out Vec3 vUnit) &&
                (bestB - bestA).TryUnitize(out Vec3 dUnit))
            {
                Vec3 cross = Vec3.Cross(vUnit, dUnit);
                if (cross.TryUnitize(out Vec3 normal, 1e-6))
                {
                    plane = new PlanarizePlane(bestA, normal);
                    return true;
                }
            }

            fellBackToBestFit = true;
        }

        return TryComputeBestFitPlane3D(allPoints, out plane);
    }

    /// <summary>
    /// Computes the unconstrained 3D least-squares best-fit plane (centroid + smallest eigenvector of 3x3 covariance matrix).
    /// </summary>
    public static bool TryComputeBestFitPlane3D(IReadOnlyList<Vec3> points, out PlanarizePlane plane)
    {
        plane = default;
        int n = points.Count;
        if (n < 3)
            return false;

        Vec3 centroid = Vec3.Zero;
        for (int i = 0; i < n; i++)
            centroid += points[i];
        centroid /= n;

        double c00 = 0.0, c01 = 0.0, c02 = 0.0;
        double c11 = 0.0, c12 = 0.0, c22 = 0.0;

        for (int i = 0; i < n; i++)
        {
            Vec3 d = points[i] - centroid;
            c00 += d.X * d.X;
            c01 += d.X * d.Y;
            c02 += d.X * d.Z;
            c11 += d.Y * d.Y;
            c12 += d.Y * d.Z;
            c22 += d.Z * d.Z;
        }

        if (c00 + c11 + c22 <= 1e-24)
            return false;

        Vec3 normal = SmallestEigenvectorSymmetric3x3(c00, c01, c02, c11, c12, c22);
        if (!normal.TryUnitize(out Vec3 unitNormal))
            return false;

        plane = new PlanarizePlane(centroid, unitNormal);
        return true;
    }

    private static double RunSingleDirectionPass(
        int surfaceIndex,
        Vec3[,] grid,
        PlanarizeHullDirection direction,
        PlanarizeHullParameters parameters,
        Vec3 viewDirection,
        List<PlanarizeHullRowResult>? diagnosticsSink,
        ref int viewFallbackCount,
        ref int projectionFallbackCount)
    {
        int rowCount = direction == PlanarizeHullDirection.U ? grid.GetLength(1) : grid.GetLength(0);
        int startRow = parameters.IncludeEdges ? 0 : 1;
        int endRow = parameters.IncludeEdges ? rowCount - 1 : rowCount - 2;
        if (startRow > endRow)
            return 0.0;

        // Snapshot before the pass so cross-hull projection vectors remain symmetric across row sweep order.
        var snapshot = CloneGrid(grid);
        double maxPassDelta = 0.0;

        for (int rowIdx = startRow; rowIdx <= endRow; rowIdx++)
        {
            var rowPts = ExtractRowPoints(snapshot, direction, rowIdx);
            if (!TryComputeSingleRowPlane(rowPts, parameters.PlaneMode, viewDirection, out PlanarizePlane plane, out bool fellBack))
                continue;

            if (fellBack)
                viewFallbackCount++;

            ApplyRowProjection(
                snapshot,
                grid,
                direction,
                rowIdx,
                plane,
                parameters.ProjectVector,
                lockEndpoints: true,
                out double rowMaxMove,
                out int projFallbacks);

            projectionFallbackCount += projFallbacks;
            maxPassDelta = System.Math.Max(maxPassDelta, rowMaxMove);

            if (diagnosticsSink is not null)
            {
                double residual = MeasureRowPlanarityResidual(grid, direction, rowIdx, plane);
                diagnosticsSink.Add(new PlanarizeHullRowResult(
                    new PlanarizeHullRowRef(surfaceIndex, direction, rowIdx),
                    plane,
                    rowMaxMove,
                    residual,
                    fellBack,
                    projFallbacks));
            }
        }

        return maxPassDelta;
    }

    private static void CollectCurrentRowDiagnostics(
        IReadOnlyList<BSplineSurfaceData> surfaces,
        Vec3[][,] grids,
        PlanarizeHullParameters parameters,
        Vec3 viewDirection,
        List<PlanarizeHullRowResult> sink)
    {
        for (int s = 0; s < surfaces.Count; s++)
        {
            var grid = grids[s];
            foreach (var dir in new[] { PlanarizeHullDirection.U, PlanarizeHullDirection.V })
            {
                int rowCount = dir == PlanarizeHullDirection.U ? grid.GetLength(1) : grid.GetLength(0);
                int startRow = parameters.IncludeEdges ? 0 : 1;
                int endRow = parameters.IncludeEdges ? rowCount - 1 : rowCount - 2;

                for (int rowIdx = startRow; rowIdx <= endRow; rowIdx++)
                {
                    var pts = ExtractRowPoints(grid, dir, rowIdx);
                    if (!TryComputeSingleRowPlane(pts, parameters.PlaneMode, viewDirection, out PlanarizePlane plane, out bool fellBack))
                        continue;

                    double residual = MeasureRowPlanarityResidual(grid, dir, rowIdx, plane);
                    sink.Add(new PlanarizeHullRowResult(
                        new PlanarizeHullRowRef(s, dir, rowIdx),
                        plane,
                        0.0,
                        residual,
                        fellBack,
                        0));
                }
            }
        }
    }

    private static void ApplyRowProjection(
        Vec3[,] snapshot,
        Vec3[,] targetGrid,
        PlanarizeHullDirection direction,
        int rowIndex,
        PlanarizePlane plane,
        PlanarizeProjectVector projectVector,
        bool lockEndpoints,
        out double maxDisplacement,
        out int fallbackCount)
    {
        int uCount = snapshot.GetLength(0);
        int vCount = snapshot.GetLength(1);
        int len = direction == PlanarizeHullDirection.U ? uCount : vCount;
        int startIdx = lockEndpoints ? 1 : 0;
        int endIdx = lockEndpoints ? len - 2 : len - 1;

        maxDisplacement = 0.0;
        fallbackCount = 0;

        for (int k = startIdx; k <= endIdx; k++)
        {
            int u = direction == PlanarizeHullDirection.U ? k : rowIndex;
            int v = direction == PlanarizeHullDirection.U ? rowIndex : k;

            Vec3 origPt = snapshot[u, v];
            double signedDist = plane.SignedDistanceTo(origPt);
            if (System.Math.Abs(signedDist) <= 1e-15)
            {
                targetGrid[u, v] = origPt;
                continue;
            }

            Vec3 projected;
            if (projectVector == PlanarizeProjectVector.ClosestPoint)
            {
                projected = origPt - plane.Normal * signedDist;
            }
            else if (TryResolveCrossHullDirection(snapshot, direction, u, v, plane.Normal, projectVector, out Vec3 rayDir, out double cosAngle))
            {
                double t = -signedDist / cosAngle;
                projected = origPt + rayDir * t;
            }
            else
            {
                fallbackCount++;
                projected = origPt - plane.Normal * signedDist;
            }

            targetGrid[u, v] = projected;
            double disp = Vec3.Distance(origPt, projected);
            if (disp > maxDisplacement)
                maxDisplacement = disp;
        }
    }

    private static bool TryResolveCrossHullDirection(
        Vec3[,] snapshot,
        PlanarizeHullDirection rowDirection,
        int u,
        int v,
        Vec3 planeNormal,
        PlanarizeProjectVector mode,
        out Vec3 rayUnitDir,
        out double cosAngle)
    {
        rayUnitDir = Vec3.Zero;
        cosAngle = 0.0;

        int uCount = snapshot.GetLength(0);
        int vCount = snapshot.GetLength(1);
        int crossIdx = rowDirection == PlanarizeHullDirection.U ? v : u;
        int crossCount = rowDirection == PlanarizeHullDirection.U ? vCount : uCount;
        if (crossCount < 2)
            return false;

        Vec3 p = snapshot[u, v];
        bool hasPrev = crossIdx > 0;
        bool hasNext = crossIdx < crossCount - 1;

        Vec3 prevUnit = Vec3.Zero;
        bool validPrev = false;
        double prevCos = 0.0;
        if (hasPrev)
        {
            Vec3 prevPt = rowDirection == PlanarizeHullDirection.U ? snapshot[u, v - 1] : snapshot[u - 1, v];
            if ((prevPt - p).TryUnitize(out prevUnit))
            {
                validPrev = true;
                prevCos = Vec3.Dot(prevUnit, planeNormal);
            }
        }

        Vec3 nextUnit = Vec3.Zero;
        bool validNext = false;
        double nextCos = 0.0;
        if (hasNext)
        {
            Vec3 nextPt = rowDirection == PlanarizeHullDirection.U ? snapshot[u, v + 1] : snapshot[u + 1, v];
            if ((nextPt - p).TryUnitize(out nextUnit))
            {
                validNext = true;
                nextCos = Vec3.Dot(nextUnit, planeNormal);
            }
        }

        if (!validPrev && !validNext)
            return false;

        if (mode == PlanarizeProjectVector.Adaptive)
        {
            if (validPrev && (!validNext || System.Math.Abs(prevCos) >= System.Math.Abs(nextCos)))
            {
                rayUnitDir = prevUnit;
                cosAngle = prevCos;
            }
            else
            {
                rayUnitDir = nextUnit;
                cosAngle = nextCos;
            }
        }
        else // ClosestBoundary
        {
            int distToStart = crossIdx;
            int distToEnd = (crossCount - 1) - crossIdx;
            bool preferPrev;

            if (!validNext)
                preferPrev = true;
            else if (!validPrev)
                preferPrev = false;
            else if (distToStart < distToEnd)
                preferPrev = true;
            else if (distToEnd < distToStart)
                preferPrev = false;
            else
            {
                // Exact center index: compare cross-hull polyline arc lengths to both boundaries.
                double lenStart = MeasureCrossArcLength(snapshot, rowDirection, u, v, toStart: true);
                double lenEnd = MeasureCrossArcLength(snapshot, rowDirection, u, v, toStart: false);
                preferPrev = lenStart <= lenEnd;
            }

            if (preferPrev)
            {
                rayUnitDir = prevUnit;
                cosAngle = prevCos;
            }
            else
            {
                rayUnitDir = nextUnit;
                cosAngle = nextCos;
            }
        }

        return System.Math.Abs(cosAngle) >= MinProjectionCosine;
    }

    private static double MeasureCrossArcLength(
        Vec3[,] grid,
        PlanarizeHullDirection rowDirection,
        int u,
        int v,
        bool toStart)
    {
        double sum = 0.0;
        if (rowDirection == PlanarizeHullDirection.U)
        {
            int vCount = grid.GetLength(1);
            if (toStart)
            {
                for (int j = v; j > 0; j--)
                    sum += Vec3.Distance(grid[u, j], grid[u, j - 1]);
            }
            else
            {
                for (int j = v; j < vCount - 1; j++)
                    sum += Vec3.Distance(grid[u, j], grid[u, j + 1]);
            }
        }
        else
        {
            int uCount = grid.GetLength(0);
            if (toStart)
            {
                for (int i = u; i > 0; i--)
                    sum += Vec3.Distance(grid[i, v], grid[i - 1, v]);
            }
            else
            {
                for (int i = u; i < uCount - 1; i++)
                    sum += Vec3.Distance(grid[i, v], grid[i + 1, v]);
            }
        }

        return sum;
    }

    private static List<PlanarizeHullRowRef> FilterValidRows(
        IReadOnlyList<BSplineSurfaceData> surfaces,
        IReadOnlyList<PlanarizeHullRowRef>? selectedRows)
    {
        var result = new List<PlanarizeHullRowRef>();
        if (selectedRows is null || selectedRows.Count == 0)
            return result;

        var seen = new HashSet<PlanarizeHullRowRef>();
        for (int i = 0; i < selectedRows.Count; i++)
        {
            var r = selectedRows[i];
            if (r.SurfaceIndex < 0 || r.SurfaceIndex >= surfaces.Count)
                continue;

            var srf = surfaces[r.SurfaceIndex];
            int maxRow = r.Direction == PlanarizeHullDirection.U ? srf.VCount : srf.UCount;
            if (r.RowIndex < 0 || r.RowIndex >= maxRow)
                continue;

            if (seen.Add(r))
                result.Add(r);
        }

        return result;
    }

    private static PlanarizeHullSolveResult BuildUnmodifiedResult(
        IReadOnlyList<BSplineSurfaceData> surfaces,
        bool checkDeviation)
    {
        var list = new List<PlanarizeHullSurfaceResult>(surfaces.Count);
        for (int s = 0; s < surfaces.Count; s++)
        {
            list.Add(new PlanarizeHullSurfaceResult
            {
                SurfaceIndex = s,
                Surface = CloneSurfaceWithNewGrid(surfaces[s], CloneGrid(surfaces[s].ControlPoints)),
                MaxCvDisplacement = 0.0,
                MaxSurfaceDeviation = 0.0,
                MaxDeviationOriginalPoint = Vec3.Zero,
                MaxDeviationMovedPoint = Vec3.Zero,
                MaxPlanarityResidual = 0.0,
                WasModified = false
            });
        }

        return new PlanarizeHullSolveResult
        {
            Success = true,
            Surfaces = list,
            IterationsPerformed = 0
        };
    }

    private static Vec3[] ExtractRowPoints(Vec3[,] grid, PlanarizeHullDirection direction, int rowIndex)
    {
        if (direction == PlanarizeHullDirection.U)
        {
            int uCount = grid.GetLength(0);
            var pts = new Vec3[uCount];
            for (int i = 0; i < uCount; i++)
                pts[i] = grid[i, rowIndex];
            return pts;
        }
        else
        {
            int vCount = grid.GetLength(1);
            var pts = new Vec3[vCount];
            for (int j = 0; j < vCount; j++)
                pts[j] = grid[rowIndex, j];
            return pts;
        }
    }

    private static double MeasureRowPlanarityResidual(
        Vec3[,] grid,
        PlanarizeHullDirection direction,
        int rowIndex,
        PlanarizePlane plane)
    {
        double maxErr = 0.0;
        if (direction == PlanarizeHullDirection.U)
        {
            int uCount = grid.GetLength(0);
            for (int i = 0; i < uCount; i++)
            {
                double d = System.Math.Abs(plane.SignedDistanceTo(grid[i, rowIndex]));
                if (d > maxErr)
                    maxErr = d;
            }
        }
        else
        {
            int vCount = grid.GetLength(1);
            for (int j = 0; j < vCount; j++)
            {
                double d = System.Math.Abs(plane.SignedDistanceTo(grid[rowIndex, j]));
                if (d > maxErr)
                    maxErr = d;
            }
        }

        return maxErr;
    }

    private static double ComputeMaxCvDisplacement(Vec3[,] orig, Vec3[,] moved)
    {
        int uCount = orig.GetLength(0);
        int vCount = orig.GetLength(1);
        double maxDist = 0.0;
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                double d = Vec3.Distance(orig[i, j], moved[i, j]);
                if (d > maxDist)
                    maxDist = d;
            }
        }

        return maxDist;
    }

    /// <summary>
    /// Evaluates the maximum parametric point-to-point surface deviation between original and planarized surfaces.
    /// </summary>
    public static void EvaluateMaxSurfaceDeviation(
        BSplineSurfaceData original,
        BSplineSurfaceData modified,
        out double maxDeviation,
        out Vec3 maxOriginalPoint,
        out Vec3 maxModifiedPoint)
    {
        maxDeviation = 0.0;
        maxOriginalPoint = Vec3.Zero;
        maxModifiedPoint = Vec3.Zero;

        double uMin = original.UKnots[original.UDegree];
        double uMax = original.UKnots[original.UCount];
        double vMin = original.VKnots[original.VDegree];
        double vMax = original.VKnots[original.VCount];

        int samples = DeviationGridSamples;
        for (int iu = 0; iu < samples; iu++)
        {
            double tu = (double)iu / (samples - 1);
            double u = uMin + (uMax - uMin) * tu;
            for (int iv = 0; iv < samples; iv++)
            {
                double tv = (double)iv / (samples - 1);
                double v = vMin + (vMax - vMin) * tv;

                Vec3 p0 = EvaluateSurfacePosition(original, u, v);
                Vec3 p1 = EvaluateSurfacePosition(modified, u, v);
                double dist = Vec3.Distance(p0, p1);
                if (dist > maxDeviation)
                {
                    maxDeviation = dist;
                    maxOriginalPoint = p0;
                    maxModifiedPoint = p1;
                }
            }
        }
    }

    /// <summary>
    /// Fast position-only B-Spline / NURBS surface evaluation (supports both non-rational and rational surfaces).
    /// </summary>
    public static Vec3 EvaluateSurfacePosition(BSplineSurfaceData surface, double u, double v)
    {
        int uDeg = surface.UDegree;
        int vDeg = surface.VDegree;
        u = System.Math.Clamp(u, surface.UKnots[uDeg], surface.UKnots[surface.UCount]);
        v = System.Math.Clamp(v, surface.VKnots[vDeg], surface.VKnots[surface.VCount]);

        int spanU = BSplineBasis.FindSpan(surface.UCount, uDeg, surface.UKnots, u);
        int spanV = BSplineBasis.FindSpan(surface.VCount, vDeg, surface.VKnots, v);

        Span<double> nu = uDeg + 1 <= 32 ? stackalloc double[uDeg + 1] : new double[uDeg + 1];
        Span<double> nv = vDeg + 1 <= 32 ? stackalloc double[vDeg + 1] : new double[vDeg + 1];
        BSplineBasis.EvaluateBasisDerivativesInto(spanU, u, uDeg, surface.UKnots, 0, nu);
        BSplineBasis.EvaluateBasisDerivativesInto(spanV, v, vDeg, surface.VKnots, 0, nv);

        var cps = surface.ControlPoints;
        var weights = surface.Weights;
        bool isRational = surface.IsRational && weights is not null;

        double sumX = 0.0, sumY = 0.0, sumZ = 0.0, sumW = 0.0;
        for (int i = 0; i <= uDeg; i++)
        {
            int ui = spanU - uDeg + i;
            double bu = nu[i];
            for (int j = 0; j <= vDeg; j++)
            {
                int vj = spanV - vDeg + j;
                double basis = bu * nv[j];
                Vec3 cp = cps[ui, vj];
                if (isRational)
                {
                    double w = weights![ui, vj];
                    double bw = basis * w;
                    sumX += bw * cp.X;
                    sumY += bw * cp.Y;
                    sumZ += bw * cp.Z;
                    sumW += bw;
                }
                else
                {
                    sumX += basis * cp.X;
                    sumY += basis * cp.Y;
                    sumZ += basis * cp.Z;
                }
            }
        }

        if (isRational && System.Math.Abs(sumW) > 1e-15)
            return new Vec3(sumX / sumW, sumY / sumW, sumZ / sumW);

        return new Vec3(sumX, sumY, sumZ);
    }

    private static void BuildOrthonormalBasis(Vec3 unitAxis, out Vec3 e1, out Vec3 e2)
    {
        Vec3 refVec = System.Math.Abs(unitAxis.X) < 0.85 ? Vec3.XAxis : Vec3.YAxis;
        e1 = Vec3.Cross(unitAxis, refVec).UnitizeOrDefault(Vec3.ZAxis);
        e2 = Vec3.Cross(unitAxis, e1).UnitizeOrDefault(Vec3.YAxis);
    }

    /// <summary>
    /// Jacobi eigensolver for a 3x3 real symmetric matrix, returning the unit eigenvector
    /// associated with the smallest eigenvalue.
    /// </summary>
    private static Vec3 SmallestEigenvectorSymmetric3x3(
        double a00, double a01, double a02,
        double a11, double a12, double a22)
    {
        double[,] a =
        {
            { a00, a01, a02 },
            { a01, a11, a12 },
            { a02, a12, a22 }
        };
        double[,] v =
        {
            { 1.0, 0.0, 0.0 },
            { 0.0, 1.0, 0.0 },
            { 0.0, 0.0, 1.0 }
        };

        for (int sweep = 0; sweep < 24; sweep++)
        {
            // Find largest off-diagonal element.
            int p = 0, q = 1;
            double maxOff = System.Math.Abs(a[0, 1]);
            if (System.Math.Abs(a[0, 2]) > maxOff) { p = 0; q = 2; maxOff = System.Math.Abs(a[0, 2]); }
            if (System.Math.Abs(a[1, 2]) > maxOff) { p = 1; q = 2; maxOff = System.Math.Abs(a[1, 2]); }

            if (maxOff <= 1e-15)
                break;

            double app = a[p, p];
            double aqq = a[q, q];
            double apq = a[p, q];
            double tau = (aqq - app) / (2.0 * apq);
            double t = tau >= 0.0
                ? 1.0 / (tau + System.Math.Sqrt(1.0 + tau * tau))
                : -1.0 / (-tau + System.Math.Sqrt(1.0 + tau * tau));
            double c = 1.0 / System.Math.Sqrt(1.0 + t * t);
            double s = t * c;

            for (int k = 0; k < 3; k++)
            {
                if (k == p || k == q)
                    continue;
                double akp = a[k, p];
                double akq = a[k, q];
                a[k, p] = a[p, k] = c * akp - s * akq;
                a[k, q] = a[q, k] = s * akp + c * akq;
            }

            a[p, p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
            a[q, q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
            a[p, q] = a[q, p] = 0.0;

            for (int k = 0; k < 3; k++)
            {
                double vkp = v[k, p];
                double vkq = v[k, q];
                v[k, p] = c * vkp - s * vkq;
                v[k, q] = s * vkp + c * vkq;
            }
        }

        int minCol = 0;
        if (a[1, 1] < a[minCol, minCol]) minCol = 1;
        if (a[2, 2] < a[minCol, minCol]) minCol = 2;

        return new Vec3(v[0, minCol], v[1, minCol], v[2, minCol]);
    }

    private static Vec3[,] CloneGrid(Vec3[,] src)
    {
        int uCount = src.GetLength(0);
        int vCount = src.GetLength(1);
        var dst = new Vec3[uCount, vCount];
        Array.Copy(src, dst, src.Length);
        return dst;
    }

    private static BSplineSurfaceData CloneSurfaceWithNewGrid(BSplineSurfaceData template, Vec3[,] newGrid)
    {
        double[,]? weightsCopy = null;
        if (template.Weights is not null)
        {
            weightsCopy = new double[template.UCount, template.VCount];
            Array.Copy(template.Weights, weightsCopy, template.Weights.Length);
        }

        return new BSplineSurfaceData
        {
            UDegree = template.UDegree,
            VDegree = template.VDegree,
            UKnots = (double[])template.UKnots.Clone(),
            VKnots = (double[])template.VKnots.Clone(),
            ControlPoints = newGrid,
            Weights = weightsCopy
        };
    }
}
