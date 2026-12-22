using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.SymmetricModeling;

/// <summary>
/// Pure mathematical solver for Alias-style Symmetric Modeling on open NURBS curves and surfaces.
/// Supports initial symmetrization (with Master Side selection, center CV plane projection, and knot
/// symmetrization), bidirectional incremental CV edit mirroring, surface U/V symmetry-axis auto-detection,
/// 2-point / 3-point custom symmetry plane construction, and whole-object rigid-transform detection.
/// </summary>
public static class SymmetricModelingSolver
{
    private const double MinAxisLength = 1e-8;
    private const double MinNormalLength = 1e-8;
    private const double MinWeight = 1e-12;

    /// <summary>
    /// Builds a symmetry plane passing through <paramref name="p1"/> and <paramref name="p2"/>
    /// and perpendicular to the active viewport's CPlane (matching Rhino's <c>_Mirror</c> workflow).
    /// </summary>
    public static bool TryCreatePlaneFromTwoPoints(
        Vec3 p1,
        Vec3 p2,
        Vec3 cplaneNormal,
        Vec3 cplaneXAxis,
        Vec3 cplaneYAxis,
        out SymmetryPlaneSpec plane)
    {
        plane = SymmetryPlaneSpec.WorldXZ;
        Vec3 axis = p2 - p1;
        if (axis.Length <= MinAxisLength)
            return false;

        Vec3 dir = axis.UnitizeOrDefault(Vec3.XAxis);
        Vec3 up = cplaneNormal.UnitizeOrDefault(Vec3.ZAxis);

        Vec3 normal = Vec3.Cross(dir, up);
        if (normal.Length <= 1e-6)
        {
            // Axis is parallel to CPlane normal; fall back to CPlane X/Y axes.
            normal = Vec3.Cross(dir, cplaneXAxis.UnitizeOrDefault(Vec3.XAxis));
            if (normal.Length <= 1e-6)
                normal = Vec3.Cross(dir, cplaneYAxis.UnitizeOrDefault(Vec3.YAxis));
            if (normal.Length <= 1e-6)
                return false;
        }

        normal = normal.UnitizeOrDefault(Vec3.YAxis);
        Vec3 yAxis = Vec3.Cross(normal, dir).UnitizeOrDefault(up);
        Vec3 origin = (p1 + p2) * 0.5;

        plane = new SymmetryPlaneSpec(origin, normal, dir, yAxis);
        return true;
    }

    /// <summary>
    /// Builds an arbitrary 3D symmetry plane passing through three non-collinear points.
    /// </summary>
    public static bool TryCreatePlaneFromThreePoints(
        Vec3 p1,
        Vec3 p2,
        Vec3 p3,
        out SymmetryPlaneSpec plane)
    {
        plane = SymmetryPlaneSpec.WorldXZ;
        Vec3 u = p2 - p1;
        Vec3 v = p3 - p1;
        if (u.Length <= MinAxisLength || v.Length <= MinAxisLength)
            return false;

        Vec3 normal = Vec3.Cross(u, v);
        if (normal.Length <= MinNormalLength)
            return false;

        normal = normal.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 xAxis = u.UnitizeOrDefault(Vec3.XAxis);
        Vec3 yAxis = Vec3.Cross(normal, xAxis).UnitizeOrDefault(Vec3.YAxis);

        plane = new SymmetryPlaneSpec(p1, normal, xAxis, yAxis);
        return true;
    }

    /// <summary>
    /// Symmetrizes a clamped knot vector around its domain midpoint, preserving degree, span count,
    /// and non-decreasing monotonicity. Returns a clone unchanged when already symmetric within tolerance.
    /// </summary>
    public static double[] SymmetrizeKnotVector(
        double[] knots,
        int degree,
        int cvCount,
        SymmetryMasterSide masterSide,
        double tolerance,
        out bool modified)
    {
        ArgumentNullException.ThrowIfNull(knots);
        int m = knots.Length;
        var result = (double[])knots.Clone();
        modified = false;

        if (m != cvCount + degree + 1 || m < 2)
            return result;

        double t0 = knots[0];
        double t1 = knots[m - 1];
        double domain = t1 - t0;
        if (domain <= 1e-12)
            return result;

        double knotTol = System.Math.Max(tolerance * 1e-3, 1e-9) * domain;

        bool alreadySym = true;
        int half = m / 2;
        for (int k = 0; k < half; k++)
        {
            double expected = t0 + t1 - knots[k];
            if (System.Math.Abs(knots[m - 1 - k] - expected) > knotTol)
            {
                alreadySym = false;
                break;
            }
        }
        if (alreadySym && (m & 1) == 1)
        {
            double mid = 0.5 * (t0 + t1);
            if (System.Math.Abs(knots[half] - mid) > knotTol)
                alreadySym = false;
        }

        if (alreadySym)
            return result;

        double midVal = 0.5 * (t0 + t1);

        if (masterSide == SymmetryMasterSide.Start)
        {
            for (int k = 0; k < half; k++)
            {
                // Clamp master-half knots so they cannot cross the domain midpoint.
                double clamped = System.Math.Min(knots[k], midVal);
                result[k] = clamped;
                result[m - 1 - k] = t0 + t1 - clamped;
            }
        }
        else
        {
            for (int k = 0; k < half; k++)
            {
                int mirrorIdx = m - 1 - k;
                double clamped = System.Math.Max(knots[mirrorIdx], midVal);
                result[mirrorIdx] = clamped;
                result[k] = t0 + t1 - clamped;
            }
        }

        if ((m & 1) == 1)
            result[half] = midVal;

        // Enforce clamped ends and non-decreasing order.
        for (int k = 0; k <= degree && k < m; k++)
            result[k] = t0;
        for (int k = m - 1 - degree; k < m; k++)
            if (k >= 0)
                result[k] = t1;
        for (int k = 1; k < m; k++)
        {
            if (result[k] < result[k - 1])
                result[k] = result[k - 1];
        }

        modified = true;
        return result;
    }

    /// <summary>
    /// Automatically determines whether a NURBS surface crosses <paramref name="plane"/> along U or V.
    /// </summary>
    public static SymmetryAxisDirection DetectSurfaceSymmetryAxis(
        BSplineSurfaceData surface,
        SymmetryPlaneSpec plane)
    {
        ArgumentNullException.ThrowIfNull(surface);

        int nu = surface.UCount;
        int nv = surface.VCount;

        double uResidual = ComputeSurfaceAxisMirrorResidual(surface, plane, isU: true);
        double vResidual = ComputeSurfaceAxisMirrorResidual(surface, plane, isU: false);

        bool uStraddles = DoesAxisStraddlePlane(surface, plane, isU: true);
        bool vStraddles = DoesAxisStraddlePlane(surface, plane, isU: false);

        // If exactly one direction straddles the symmetry plane, strongly prefer it unless
        // the other direction is already nearly exact.
        if (uStraddles != vStraddles)
        {
            double straddleRes = uStraddles ? uResidual : vResidual;
            double otherRes = uStraddles ? vResidual : uResidual;
            if (otherRes > 1e-6 || straddleRes <= otherRes * 4.0 + 1e-4)
                return uStraddles ? SymmetryAxisDirection.U : SymmetryAxisDirection.V;
        }

        return uResidual <= vResidual ? SymmetryAxisDirection.U : SymmetryAxisDirection.V;
    }

    /// <summary>
    /// Initial symmetrization of an open NURBS curve across <paramref name="plane"/> using <paramref name="masterSide"/>.
    /// </summary>
    public static SymmetricCurveSolveResult SolveInitialCurve(
        BSplineCurveData input,
        SymmetryPlaneSpec plane,
        SymmetryMasterSide masterSide,
        double tolerance = 1e-3)
    {
        if (input is null || input.ControlPoints.Length < 2)
        {
            return new SymmetricCurveSolveResult
            {
                Success = false,
                ErrorMessage = "Curve must have at least 2 control points."
            };
        }

        double tol = System.Math.Max(tolerance, 1e-6);
        int n = input.ControlPoints.Length;
        var outCps = new Vec3[n];
        double[]? outWeights = input.Weights is not null ? (double[])input.Weights.Clone() : null;
        double maxDev = 0.0;

        int half = n / 2;
        for (int i = 0; i < half; i++)
        {
            int j = n - 1 - i;
            if (masterSide == SymmetryMasterSide.Start)
            {
                Vec3 master = input.ControlPoints[i];
                Vec3 mirrored = plane.MirrorPoint(master);
                outCps[i] = master;
                outCps[j] = mirrored;
                maxDev = System.Math.Max(maxDev, (mirrored - input.ControlPoints[j]).Length);
                if (outWeights is not null)
                    outWeights[j] = SanitizeWeight(input.Weights![i]);
            }
            else
            {
                Vec3 master = input.ControlPoints[j];
                Vec3 mirrored = plane.MirrorPoint(master);
                outCps[j] = master;
                outCps[i] = mirrored;
                maxDev = System.Math.Max(maxDev, (mirrored - input.ControlPoints[i]).Length);
                if (outWeights is not null)
                    outWeights[i] = SanitizeWeight(input.Weights![j]);
            }
        }

        if ((n & 1) == 1)
        {
            int center = half;
            Vec3 proj = plane.ProjectPoint(input.ControlPoints[center]);
            outCps[center] = proj;
            maxDev = System.Math.Max(maxDev, (proj - input.ControlPoints[center]).Length);
        }

        double[] outKnots = SymmetrizeKnotVector(input.Knots, input.Degree, n, masterSide, tol, out bool knotsModified);

        var resultCurve = new BSplineCurveData
        {
            Degree = input.Degree,
            ControlPoints = outCps,
            Knots = outKnots,
            Weights = outWeights
        };

        return new SymmetricCurveSolveResult
        {
            Success = true,
            Curve = resultCurve,
            MaxCvDeviation = maxDev,
            IsAlreadySymmetric = maxDev <= tol && !knotsModified,
            KnotsModified = knotsModified,
            ResolvedPlane = plane
        };
    }

    /// <summary>
    /// Initial symmetrization of a NURBS surface across <paramref name="plane"/> along <paramref name="axisMode"/>.
    /// </summary>
    public static SymmetricSurfaceSolveResult SolveInitialSurface(
        BSplineSurfaceData input,
        SymmetryPlaneSpec plane,
        SymmetryAxisDirection axisMode,
        SymmetryMasterSide masterSide,
        double tolerance = 1e-3)
    {
        if (input is null || input.UCount < 2 || input.VCount < 2)
        {
            return new SymmetricSurfaceSolveResult
            {
                Success = false,
                ErrorMessage = "Surface must have at least 2 control points in both U and V."
            };
        }

        double tol = System.Math.Max(tolerance, 1e-6);
        SymmetryAxisDirection resolvedAxis = axisMode == SymmetryAxisDirection.Auto
            ? DetectSurfaceSymmetryAxis(input, plane)
            : axisMode;

        int nu = input.UCount;
        int nv = input.VCount;
        var outCps = new Vec3[nu, nv];
        double[,]? outWeights = input.Weights is not null ? (double[,])input.Weights.Clone() : null;
        double maxDev = 0.0;

        if (resolvedAxis == SymmetryAxisDirection.U)
        {
            int half = nu / 2;
            for (int j = 0; j < nv; j++)
            {
                for (int i = 0; i < half; i++)
                {
                    int mi = nu - 1 - i;
                    if (masterSide == SymmetryMasterSide.Start)
                    {
                        Vec3 master = input.ControlPoints[i, j];
                        Vec3 mirrored = plane.MirrorPoint(master);
                        outCps[i, j] = master;
                        outCps[mi, j] = mirrored;
                        maxDev = System.Math.Max(maxDev, (mirrored - input.ControlPoints[mi, j]).Length);
                        if (outWeights is not null)
                            outWeights[mi, j] = SanitizeWeight(input.Weights![i, j]);
                    }
                    else
                    {
                        Vec3 master = input.ControlPoints[mi, j];
                        Vec3 mirrored = plane.MirrorPoint(master);
                        outCps[mi, j] = master;
                        outCps[i, j] = mirrored;
                        maxDev = System.Math.Max(maxDev, (mirrored - input.ControlPoints[i, j]).Length);
                        if (outWeights is not null)
                            outWeights[i, j] = SanitizeWeight(input.Weights![mi, j]);
                    }
                }

                if ((nu & 1) == 1)
                {
                    int center = half;
                    Vec3 proj = plane.ProjectPoint(input.ControlPoints[center, j]);
                    outCps[center, j] = proj;
                    maxDev = System.Math.Max(maxDev, (proj - input.ControlPoints[center, j]).Length);
                }
            }
        }
        else
        {
            int half = nv / 2;
            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < half; j++)
                {
                    int mj = nv - 1 - j;
                    if (masterSide == SymmetryMasterSide.Start)
                    {
                        Vec3 master = input.ControlPoints[i, j];
                        Vec3 mirrored = plane.MirrorPoint(master);
                        outCps[i, j] = master;
                        outCps[i, mj] = mirrored;
                        maxDev = System.Math.Max(maxDev, (mirrored - input.ControlPoints[i, mj]).Length);
                        if (outWeights is not null)
                            outWeights[i, mj] = SanitizeWeight(input.Weights![i, j]);
                    }
                    else
                    {
                        Vec3 master = input.ControlPoints[i, mj];
                        Vec3 mirrored = plane.MirrorPoint(master);
                        outCps[i, mj] = master;
                        outCps[i, j] = mirrored;
                        maxDev = System.Math.Max(maxDev, (mirrored - input.ControlPoints[i, j]).Length);
                        if (outWeights is not null)
                            outWeights[i, j] = SanitizeWeight(input.Weights![i, mj]);
                    }
                }

                if ((nv & 1) == 1)
                {
                    int center = half;
                    Vec3 proj = plane.ProjectPoint(input.ControlPoints[i, center]);
                    outCps[i, center] = proj;
                    maxDev = System.Math.Max(maxDev, (proj - input.ControlPoints[i, center]).Length);
                }
            }
        }

        bool knotsModified;
        double[] outUKnots;
        double[] outVKnots;
        if (resolvedAxis == SymmetryAxisDirection.U)
        {
            outUKnots = SymmetrizeKnotVector(input.UKnots, input.UDegree, nu, masterSide, tol, out knotsModified);
            outVKnots = (double[])input.VKnots.Clone();
        }
        else
        {
            outUKnots = (double[])input.UKnots.Clone();
            outVKnots = SymmetrizeKnotVector(input.VKnots, input.VDegree, nv, masterSide, tol, out knotsModified);
        }

        var resultSurface = new BSplineSurfaceData
        {
            UDegree = input.UDegree,
            VDegree = input.VDegree,
            UKnots = outUKnots,
            VKnots = outVKnots,
            ControlPoints = outCps,
            Weights = outWeights
        };

        return new SymmetricSurfaceSolveResult
        {
            Success = true,
            Surface = resultSurface,
            ResolvedAxis = resolvedAxis,
            MaxCvDeviation = maxDev,
            IsAlreadySymmetric = maxDev <= tol && !knotsModified,
            KnotsModified = knotsModified,
            ResolvedPlane = plane
        };
    }

    /// <summary>
    /// Bidirectional incremental edit solver for a symmetric curve: diffs <paramref name="current"/>
    /// against <paramref name="previous"/> to automatically identify which side's CVs were modified
    /// and mirrors them to the opposite side. Optionally detects rigid whole-object Move/Rotate/UniformScale
    /// and transforms the symmetry plane when <paramref name="planeFollowsObject"/> is true.
    /// </summary>
    public static SymmetricCurveSolveResult SolveIncrementalCurveEdit(
        BSplineCurveData? previous,
        BSplineCurveData current,
        SymmetryPlaneSpec plane,
        SymmetryMasterSide fallbackMasterSide,
        bool planeFollowsObject,
        double tolerance = 1e-3)
    {
        if (current is null || current.ControlPoints.Length < 2)
        {
            return new SymmetricCurveSolveResult
            {
                Success = false,
                ErrorMessage = "Curve must have at least 2 control points."
            };
        }

        double tol = System.Math.Max(tolerance, 1e-6);

        if (previous is null ||
            previous.ControlPoints.Length != current.ControlPoints.Length ||
            previous.Degree != current.Degree)
        {
            return SolveInitialCurve(current, plane, fallbackMasterSide, tol);
        }

        // Check if the entire curve underwent a rigid transform (Move/Rotate/UniformScale).
        if (planeFollowsObject &&
            TryDetectRigidTransform(previous.ControlPoints, current.ControlPoints, plane, tol, out SymmetryPlaneSpec movedPlane))
        {
            var reSolved = SolveInitialCurve(current, movedPlane, fallbackMasterSide, tol);
            return new SymmetricCurveSolveResult
            {
                Success = reSolved.Success,
                ErrorMessage = reSolved.ErrorMessage,
                Curve = reSolved.Curve,
                MaxCvDeviation = reSolved.MaxCvDeviation,
                IsAlreadySymmetric = reSolved.IsAlreadySymmetric,
                KnotsModified = reSolved.KnotsModified,
                PlaneTransformedByRigidMove = true,
                ResolvedPlane = movedPlane,
                Warnings = reSolved.Warnings
            };
        }

        int n = current.ControlPoints.Length;
        var outCps = new Vec3[n];
        double[]? outWeights = current.Weights is not null ? (double[])current.Weights.Clone() : null;
        double moveEps = System.Math.Max(tol * 0.05, 1e-7);
        double maxDev = 0.0;

        int half = n / 2;
        for (int i = 0; i < half; i++)
        {
            int j = n - 1 - i;
            Vec3 currA = current.ControlPoints[i];
            Vec3 currB = current.ControlPoints[j];
            Vec3 prevA = previous.ControlPoints[i];
            Vec3 prevB = previous.ControlPoints[j];

            double wCurrA = current.Weights is not null ? SanitizeWeight(current.Weights[i]) : 1.0;
            double wCurrB = current.Weights is not null ? SanitizeWeight(current.Weights[j]) : 1.0;
            double wPrevA = previous.Weights is not null ? SanitizeWeight(previous.Weights[i]) : 1.0;
            double wPrevB = previous.Weights is not null ? SanitizeWeight(previous.Weights[j]) : 1.0;

            double deltaA = (currA - prevA).Length + System.Math.Abs(wCurrA - wPrevA);
            double deltaB = (currB - prevB).Length + System.Math.Abs(wCurrB - wPrevB);

            bool aMoved = deltaA > moveEps;
            bool bMoved = deltaB > moveEps;

            if (aMoved && !bMoved)
            {
                outCps[i] = currA;
                outCps[j] = plane.MirrorPoint(currA);
                maxDev = System.Math.Max(maxDev, (outCps[j] - currB).Length);
                if (outWeights is not null)
                    outWeights[j] = wCurrA;
            }
            else if (bMoved && !aMoved)
            {
                outCps[j] = currB;
                outCps[i] = plane.MirrorPoint(currB);
                maxDev = System.Math.Max(maxDev, (outCps[i] - currA).Length);
                if (outWeights is not null)
                    outWeights[i] = wCurrB;
            }
            else
            {
                // Either both moved or neither moved: if already symmetric keep both, else tie-break by fallbackMasterSide.
                double asym = (plane.MirrorPoint(currA) - currB).Length;
                if (asym <= tol && System.Math.Abs(wCurrA - wCurrB) <= 1e-7)
                {
                    outCps[i] = currA;
                    outCps[j] = currB;
                }
                else if (fallbackMasterSide == SymmetryMasterSide.Start)
                {
                    outCps[i] = currA;
                    outCps[j] = plane.MirrorPoint(currA);
                    maxDev = System.Math.Max(maxDev, (outCps[j] - currB).Length);
                    if (outWeights is not null)
                        outWeights[j] = wCurrA;
                }
                else
                {
                    outCps[j] = currB;
                    outCps[i] = plane.MirrorPoint(currB);
                    maxDev = System.Math.Max(maxDev, (outCps[i] - currA).Length);
                    if (outWeights is not null)
                        outWeights[i] = wCurrB;
                }
            }
        }

        if ((n & 1) == 1)
        {
            int center = half;
            Vec3 proj = plane.ProjectPoint(current.ControlPoints[center]);
            outCps[center] = proj;
            maxDev = System.Math.Max(maxDev, (proj - current.ControlPoints[center]).Length);
        }

        double[] outKnots = SymmetrizeKnotVector(current.Knots, current.Degree, n, fallbackMasterSide, tol, out bool knotsModified);

        return new SymmetricCurveSolveResult
        {
            Success = true,
            Curve = new BSplineCurveData
            {
                Degree = current.Degree,
                ControlPoints = outCps,
                Knots = outKnots,
                Weights = outWeights
            },
            MaxCvDeviation = maxDev,
            IsAlreadySymmetric = maxDev <= tol && !knotsModified,
            KnotsModified = knotsModified,
            ResolvedPlane = plane
        };
    }

    /// <summary>
    /// Bidirectional incremental edit solver for a symmetric surface.
    /// </summary>
    public static SymmetricSurfaceSolveResult SolveIncrementalSurfaceEdit(
        BSplineSurfaceData? previous,
        BSplineSurfaceData current,
        SymmetryPlaneSpec plane,
        SymmetryAxisDirection resolvedAxis,
        SymmetryMasterSide fallbackMasterSide,
        bool planeFollowsObject,
        double tolerance = 1e-3)
    {
        if (current is null || current.UCount < 2 || current.VCount < 2)
        {
            return new SymmetricSurfaceSolveResult
            {
                Success = false,
                ErrorMessage = "Surface must have at least 2 control points in both U and V."
            };
        }

        double tol = System.Math.Max(tolerance, 1e-6);
        SymmetryAxisDirection axis = resolvedAxis == SymmetryAxisDirection.Auto
            ? DetectSurfaceSymmetryAxis(current, plane)
            : resolvedAxis;

        if (previous is null ||
            previous.UCount != current.UCount ||
            previous.VCount != current.VCount ||
            previous.UDegree != current.UDegree ||
            previous.VDegree != current.VDegree)
        {
            return SolveInitialSurface(current, plane, axis, fallbackMasterSide, tol);
        }

        if (planeFollowsObject)
        {
            var prevFlat = FlattenSurfaceCps(previous);
            var currFlat = FlattenSurfaceCps(current);
            if (TryDetectRigidTransform(prevFlat, currFlat, plane, tol, out SymmetryPlaneSpec movedPlane))
            {
                var reSolved = SolveInitialSurface(current, movedPlane, axis, fallbackMasterSide, tol);
                return new SymmetricSurfaceSolveResult
                {
                    Success = reSolved.Success,
                    ErrorMessage = reSolved.ErrorMessage,
                    Surface = reSolved.Surface,
                    ResolvedAxis = reSolved.ResolvedAxis,
                    MaxCvDeviation = reSolved.MaxCvDeviation,
                    IsAlreadySymmetric = reSolved.IsAlreadySymmetric,
                    KnotsModified = reSolved.KnotsModified,
                    PlaneTransformedByRigidMove = true,
                    ResolvedPlane = movedPlane,
                    Warnings = reSolved.Warnings
                };
            }
        }

        int nu = current.UCount;
        int nv = current.VCount;
        var outCps = new Vec3[nu, nv];
        double[,]? outWeights = current.Weights is not null ? (double[,])current.Weights.Clone() : null;
        double moveEps = System.Math.Max(tol * 0.05, 1e-7);
        double maxDev = 0.0;

        if (axis == SymmetryAxisDirection.U)
        {
            int half = nu / 2;
            for (int j = 0; j < nv; j++)
            {
                for (int i = 0; i < half; i++)
                {
                    int mi = nu - 1 - i;
                    SolveSurfacePair(
                        previous, current, plane, fallbackMasterSide, moveEps, tol,
                        i, j, mi, j, outCps, outWeights, ref maxDev);
                }

                if ((nu & 1) == 1)
                {
                    int center = half;
                    Vec3 proj = plane.ProjectPoint(current.ControlPoints[center, j]);
                    outCps[center, j] = proj;
                    maxDev = System.Math.Max(maxDev, (proj - current.ControlPoints[center, j]).Length);
                }
            }
        }
        else
        {
            int half = nv / 2;
            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < half; j++)
                {
                    int mj = nv - 1 - j;
                    SolveSurfacePair(
                        previous, current, plane, fallbackMasterSide, moveEps, tol,
                        i, j, i, mj, outCps, outWeights, ref maxDev);
                }

                if ((nv & 1) == 1)
                {
                    int center = half;
                    Vec3 proj = plane.ProjectPoint(current.ControlPoints[i, center]);
                    outCps[i, center] = proj;
                    maxDev = System.Math.Max(maxDev, (proj - current.ControlPoints[i, center]).Length);
                }
            }
        }

        bool knotsModified;
        double[] outUKnots;
        double[] outVKnots;
        if (axis == SymmetryAxisDirection.U)
        {
            outUKnots = SymmetrizeKnotVector(current.UKnots, current.UDegree, nu, fallbackMasterSide, tol, out knotsModified);
            outVKnots = (double[])current.VKnots.Clone();
        }
        else
        {
            outUKnots = (double[])current.UKnots.Clone();
            outVKnots = SymmetrizeKnotVector(current.VKnots, current.VDegree, nv, fallbackMasterSide, tol, out knotsModified);
        }

        return new SymmetricSurfaceSolveResult
        {
            Success = true,
            Surface = new BSplineSurfaceData
            {
                UDegree = current.UDegree,
                VDegree = current.VDegree,
                UKnots = outUKnots,
                VKnots = outVKnots,
                ControlPoints = outCps,
                Weights = outWeights
            },
            ResolvedAxis = axis,
            MaxCvDeviation = maxDev,
            IsAlreadySymmetric = maxDev <= tol && !knotsModified,
            KnotsModified = knotsModified,
            ResolvedPlane = plane
        };
    }

    /// <summary>
    /// Detects whether <paramref name="curr"/> is a rigid-body transform (translation, rotation,
    /// or uniform scale + rigid motion) of <paramref name="prev"/> and applies that exact transform
    /// to <paramref name="originalPlane"/>. Returns false for partial CV edits or no-op changes.
    /// </summary>
    public static bool TryDetectRigidTransform(
        IReadOnlyList<Vec3> prev,
        IReadOnlyList<Vec3> curr,
        SymmetryPlaneSpec originalPlane,
        double tolerance,
        out SymmetryPlaneSpec transformedPlane)
    {
        transformedPlane = originalPlane;
        int n = prev.Count;
        if (n < 2 || curr.Count != n)
            return false;

        // Require actual movement across ALL control points (partial CV edits leave other CVs stationary).
        double moveEps = System.Math.Max(tolerance * 0.1, 1e-6);
        int movedCount = 0;
        double maxMove = 0.0;
        for (int k = 0; k < n; k++)
        {
            double d = (curr[k] - prev[k]).Length;
            if (d > moveEps)
                movedCount++;
            if (d > maxMove)
                maxMove = d;
        }

        if (maxMove <= moveEps)
            return false;

        // If fewer than half of the CVs moved (e.g., dragging 1 or 2 CVs), it is a CV edit, not a whole-object transform.
        // Note: rotating around a pivot that happens to coincide with one CV still moves all other CVs.
        if (n >= 4 && movedCount < n - 1)
            return false;

        Vec3 pBar = Vec3.Zero;
        Vec3 qBar = Vec3.Zero;
        for (int k = 0; k < n; k++)
        {
            pBar += prev[k];
            qBar += curr[k];
        }
        pBar /= n;
        qBar /= n;

        double bboxScale = 0.0;
        for (int k = 0; k < n; k++)
            bboxScale = System.Math.Max(bboxScale, (prev[k] - pBar).Length);

        double fitTol = System.Math.Max(tolerance * 2.0, bboxScale * 1e-4);

        // 1. Fast path: pure translation.
        Vec3 translation = qBar - pBar;
        double maxTransErr = 0.0;
        for (int k = 0; k < n; k++)
        {
            double err = ((prev[k] + translation) - curr[k]).Length;
            if (err > maxTransErr)
                maxTransErr = err;
        }

        if (maxTransErr <= fitTol)
        {
            transformedPlane = new SymmetryPlaneSpec(
                originalPlane.Origin + translation,
                originalPlane.UnitNormal(),
                originalPlane.XAxis,
                originalPlane.YAxis);
            return true;
        }

        // 2. General rigid rotation + uniform scale + translation (requires >= 3 non-collinear points).
        if (n < 3)
            return false;

        double sumP2 = 0.0;
        double sumQ2 = 0.0;
        for (int k = 0; k < n; k++)
        {
            sumP2 += (prev[k] - pBar).LengthSquared;
            sumQ2 += (curr[k] - qBar).LengthSquared;
        }

        if (sumP2 <= 1e-12 || sumQ2 <= 1e-12)
            return false;

        double scale = System.Math.Sqrt(sumQ2 / sumP2);
        if (!double.IsFinite(scale) || scale <= 1e-6)
            return false;

        // Build orthonormal frame from the 3 best-conditioned points in prev and matching points in curr.
        if (!TryBuildRigidRotationFromBestTriple(prev, curr, pBar, qBar, out double[,] rot))
            return false;

        // Verify ALL control points fit the rigid + uniform-scale transform within fitTol.
        for (int k = 0; k < n; k++)
        {
            Vec3 dp = prev[k] - pBar;
            Vec3 predicted = MulMat3(rot, dp) * scale + qBar;
            if ((predicted - curr[k]).Length > fitTol)
                return false;
        }

        Vec3 newOrigin = MulMat3(rot, originalPlane.Origin - pBar) * scale + qBar;
        Vec3 newNormal = MulMat3(rot, originalPlane.UnitNormal()).UnitizeOrDefault(Vec3.YAxis);
        Vec3 newX = MulMat3(rot, originalPlane.XAxis).UnitizeOrDefault(Vec3.XAxis);
        Vec3 newY = Vec3.Cross(newNormal, newX).UnitizeOrDefault(originalPlane.YAxis);

        transformedPlane = new SymmetryPlaneSpec(newOrigin, newNormal, newX, newY);
        return true;
    }

    private static void SolveSurfacePair(
        BSplineSurfaceData previous,
        BSplineSurfaceData current,
        SymmetryPlaneSpec plane,
        SymmetryMasterSide fallbackMasterSide,
        double moveEps,
        double tol,
        int ai, int aj,
        int bi, int bj,
        Vec3[,] outCps,
        double[,]? outWeights,
        ref double maxDev)
    {
        Vec3 currA = current.ControlPoints[ai, aj];
        Vec3 currB = current.ControlPoints[bi, bj];
        Vec3 prevA = previous.ControlPoints[ai, aj];
        Vec3 prevB = previous.ControlPoints[bi, bj];

        double wCurrA = current.Weights is not null ? SanitizeWeight(current.Weights[ai, aj]) : 1.0;
        double wCurrB = current.Weights is not null ? SanitizeWeight(current.Weights[bi, bj]) : 1.0;
        double wPrevA = previous.Weights is not null ? SanitizeWeight(previous.Weights[ai, aj]) : 1.0;
        double wPrevB = previous.Weights is not null ? SanitizeWeight(previous.Weights[bi, bj]) : 1.0;

        double deltaA = (currA - prevA).Length + System.Math.Abs(wCurrA - wPrevA);
        double deltaB = (currB - prevB).Length + System.Math.Abs(wCurrB - wPrevB);

        bool aMoved = deltaA > moveEps;
        bool bMoved = deltaB > moveEps;

        if (aMoved && !bMoved)
        {
            outCps[ai, aj] = currA;
            outCps[bi, bj] = plane.MirrorPoint(currA);
            maxDev = System.Math.Max(maxDev, (outCps[bi, bj] - currB).Length);
            if (outWeights is not null)
                outWeights[bi, bj] = wCurrA;
        }
        else if (bMoved && !aMoved)
        {
            outCps[bi, bj] = currB;
            outCps[ai, aj] = plane.MirrorPoint(currB);
            maxDev = System.Math.Max(maxDev, (outCps[ai, aj] - currA).Length);
            if (outWeights is not null)
                outWeights[ai, aj] = wCurrB;
        }
        else
        {
            double asym = (plane.MirrorPoint(currA) - currB).Length;
            if (asym <= tol && System.Math.Abs(wCurrA - wCurrB) <= 1e-7)
            {
                outCps[ai, aj] = currA;
                outCps[bi, bj] = currB;
            }
            else if (fallbackMasterSide == SymmetryMasterSide.Start)
            {
                outCps[ai, aj] = currA;
                outCps[bi, bj] = plane.MirrorPoint(currA);
                maxDev = System.Math.Max(maxDev, (outCps[bi, bj] - currB).Length);
                if (outWeights is not null)
                    outWeights[bi, bj] = wCurrA;
            }
            else
            {
                outCps[bi, bj] = currB;
                outCps[ai, aj] = plane.MirrorPoint(currB);
                maxDev = System.Math.Max(maxDev, (outCps[ai, aj] - currA).Length);
                if (outWeights is not null)
                    outWeights[ai, aj] = wCurrB;
            }
        }
    }

    private static double ComputeSurfaceAxisMirrorResidual(
        BSplineSurfaceData surface,
        SymmetryPlaneSpec plane,
        bool isU)
    {
        int nu = surface.UCount;
        int nv = surface.VCount;
        double sumSq = 0.0;
        int count = 0;

        if (isU)
        {
            int half = nu / 2;
            for (int j = 0; j < nv; j++)
            {
                for (int i = 0; i < half; i++)
                {
                    Vec3 mirrored = plane.MirrorPoint(surface.ControlPoints[i, j]);
                    sumSq += (mirrored - surface.ControlPoints[nu - 1 - i, j]).LengthSquared;
                    count++;
                }
                if ((nu & 1) == 1)
                {
                    double d = plane.SignedDistance(surface.ControlPoints[half, j]);
                    sumSq += d * d;
                    count++;
                }
            }
        }
        else
        {
            int half = nv / 2;
            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < half; j++)
                {
                    Vec3 mirrored = plane.MirrorPoint(surface.ControlPoints[i, j]);
                    sumSq += (mirrored - surface.ControlPoints[i, nv - 1 - j]).LengthSquared;
                    count++;
                }
                if ((nv & 1) == 1)
                {
                    double d = plane.SignedDistance(surface.ControlPoints[i, half]);
                    sumSq += d * d;
                    count++;
                }
            }
        }

        return count > 0 ? sumSq / count : double.MaxValue;
    }

    private static bool DoesAxisStraddlePlane(
        BSplineSurfaceData surface,
        SymmetryPlaneSpec plane,
        bool isU)
    {
        int nu = surface.UCount;
        int nv = surface.VCount;
        double startAvg = 0.0;
        double endAvg = 0.0;

        if (isU)
        {
            for (int j = 0; j < nv; j++)
            {
                startAvg += plane.SignedDistance(surface.ControlPoints[0, j]);
                endAvg += plane.SignedDistance(surface.ControlPoints[nu - 1, j]);
            }
            startAvg /= nv;
            endAvg /= nv;
        }
        else
        {
            for (int i = 0; i < nu; i++)
            {
                startAvg += plane.SignedDistance(surface.ControlPoints[i, 0]);
                endAvg += plane.SignedDistance(surface.ControlPoints[i, nv - 1]);
            }
            startAvg /= nu;
            endAvg /= nu;
        }

        return startAvg * endAvg < -1e-8;
    }

    private static Vec3[] FlattenSurfaceCps(BSplineSurfaceData srf)
    {
        var arr = new Vec3[srf.UCount * srf.VCount];
        int idx = 0;
        for (int i = 0; i < srf.UCount; i++)
            for (int j = 0; j < srf.VCount; j++)
                arr[idx++] = srf.ControlPoints[i, j];
        return arr;
    }

    private static bool TryBuildRigidRotationFromBestTriple(
        IReadOnlyList<Vec3> prev,
        IReadOnlyList<Vec3> curr,
        Vec3 pBar,
        Vec3 qBar,
        out double[,] rot)
    {
        rot = new double[3, 3];
        int n = prev.Count;

        // 1. Pick point idxA farthest from centroid pBar.
        int idxA = -1;
        double maxLenA = 0.0;
        for (int k = 0; k < n; k++)
        {
            double len = (prev[k] - pBar).Length;
            if (len > maxLenA)
            {
                maxLenA = len;
                idxA = k;
            }
        }
        if (idxA < 0 || maxLenA <= 1e-8)
            return false;

        Vec3 p1 = (prev[idxA] - pBar).UnitizeOrDefault(Vec3.XAxis);
        Vec3 q1 = (curr[idxA] - qBar).UnitizeOrDefault(Vec3.XAxis);

        // 2. Pick point idxB maximizing |cross(p1, prev[k] - pBar)| (non-collinear).
        int idxB = -1;
        double maxArea = 0.0;
        for (int k = 0; k < n; k++)
        {
            if (k == idxA)
                continue;
            double area = Vec3.Cross(p1, prev[k] - pBar).Length;
            if (area > maxArea)
            {
                maxArea = area;
                idxB = k;
            }
        }
        if (idxB < 0 || maxArea <= maxLenA * 1e-5)
            return false;

        Vec3 p3 = Vec3.Cross(p1, prev[idxB] - pBar).UnitizeOrDefault(Vec3.ZAxis);
        Vec3 p2 = Vec3.Cross(p3, p1).UnitizeOrDefault(Vec3.YAxis);

        Vec3 qCross = Vec3.Cross(q1, curr[idxB] - qBar);
        if (qCross.Length <= 1e-8)
            return false;

        Vec3 q3 = qCross.UnitizeOrDefault(Vec3.ZAxis);
        Vec3 q2 = Vec3.Cross(q3, q1).UnitizeOrDefault(Vec3.YAxis);

        // R = [q1 q2 q3] * [p1 p2 p3]^T
        double[,] qMat =
        {
            { q1.X, q2.X, q3.X },
            { q1.Y, q2.Y, q3.Y },
            { q1.Z, q2.Z, q3.Z }
        };
        double[,] pMat =
        {
            { p1.X, p2.X, p3.X },
            { p1.Y, p2.Y, p3.Y },
            { p1.Z, p2.Z, p3.Z }
        };

        for (int r = 0; r < 3; r++)
        {
            for (int c = 0; c < 3; c++)
            {
                rot[r, c] = qMat[r, 0] * pMat[c, 0]
                          + qMat[r, 1] * pMat[c, 1]
                          + qMat[r, 2] * pMat[c, 2];
            }
        }

        return true;
    }

    private static Vec3 MulMat3(double[,] m, Vec3 v) => new(
        m[0, 0] * v.X + m[0, 1] * v.Y + m[0, 2] * v.Z,
        m[1, 0] * v.X + m[1, 1] * v.Y + m[1, 2] * v.Z,
        m[2, 0] * v.X + m[2, 1] * v.Y + m[2, 2] * v.Z);

    private static double SanitizeWeight(double w) =>
        double.IsFinite(w) && w > MinWeight ? w : 1.0;
}
