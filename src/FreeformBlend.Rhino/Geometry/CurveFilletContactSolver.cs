using System;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Solved 2D-projected contact points lifted back onto the 3D (possibly smoothly extended) input curves.
/// Callers must dispose this instance when done.
/// </summary>
public sealed class CurveFilletContactSolution : IDisposable
{
    public required Plane FilletPlane { get; init; }
    public required Curve WorkCurve1 { get; init; }
    public required Curve WorkCurve2 { get; init; }

    /// <summary>Solved contact parameters on <see cref="WorkCurve1"/> and <see cref="WorkCurve2"/>.</summary>
    public double Param1 { get; init; }
    public double Param2 { get; init; }

    /// <summary>3D contact points on Side 1 and Side 2.</summary>
    public Point3d ContactPoint1 { get; init; }
    public Point3d ContactPoint2 { get; init; }

    /// <summary>3D theoretical corner point where the contact tangents intersect (or closest midpoint).</summary>
    public Point3d TheoreticalCorner { get; init; }

    /// <summary>
    /// Parameter-direction signs (+1 or -1) along <see cref="WorkCurve1"/> / <see cref="WorkCurve2"/>
    /// pointing from each contact point TOWARD the theoretical corner (fillet departure direction).
    /// </summary>
    public double DepartureSign1 { get; init; }
    public double DepartureSign2 { get; init; }

    /// <summary>True when contact point 1 lies within the original (un-extended) input curve.</summary>
    public bool Contact1OnOriginal { get; init; }
    /// <summary>True when contact point 2 lies within the original (un-extended) input curve.</summary>
    public bool Contact2OnOriginal { get; init; }

    /// <summary>Opening half-angle in radians between the two kept legs at the corner.</summary>
    public double CornerHalfAngleRad { get; init; }

    public void Dispose()
    {
        WorkCurve1.Dispose();
        WorkCurve2.Dispose();
    }
}

/// <summary>
/// Resolves the 3D fillet plane and solves exact 2D projected contact points (t1, t2) on two 3D curves
/// for Radius / TangentOffset, ChordalLength, and TangentLength specifications, with quadrant selection
/// driven by the user's pick / quadrant-dot parameters and virtual smooth extension across gaps.
/// </summary>
public static class CurveFilletContactSolver
{
    private const int MaxNewtonIters = 32;

    /// <summary>
    /// Resolves the fillet projection plane for <paramref name="curve1"/> and <paramref name="curve2"/>.
    /// </summary>
    public static bool TryResolveFilletPlane(
        Curve curve1,
        Curve curve2,
        double pickFrac1,
        double pickFrac2,
        CurveFilletParameters parameters,
        RhinoDoc? doc,
        RhinoViewport? viewport,
        bool preferSavedViewDirection,
        double modelTolerance,
        out Plane filletPlane,
        out string? error)
    {
        filletPlane = Plane.Unset;
        error = null;

        double tol = System.Math.Max(modelTolerance, 1e-6);
        Point3d pick1 = curve1.PointAt(RhinoCurveEndpointSampler.NormalizedFractionToParameter(curve1.Domain, pickFrac1));
        Point3d pick2 = curve2.PointAt(RhinoCurveEndpointSampler.NormalizedFractionToParameter(curve2.Domain, pickFrac2));
        Point3d origin = 0.5 * (pick1 + pick2);

        if (parameters.PlaneMode == CurveFilletPlaneMode.Specify)
        {
            Vector3d normal = Vector3d.Unset;
            if (parameters.IsManipVector)
            {
                var c = parameters.PlaneVector.CustomDirection;
                var v = new Vector3d(c.X, c.Y, c.Z);
                if (v.IsValid && v.Unitize())
                    normal = v;
            }

            if (!normal.IsValid)
            {
                if (!AlignVectorHelper.TryResolveVector(doc, viewport, parameters.PlaneVector, out normal, preferSavedViewDirection))
                {
                    error = "Could not resolve the specified fillet plane normal vector.";
                    return false;
                }
            }

            filletPlane = new Plane(origin, normal);
            return filletPlane.IsValid;
        }

        // Automatic mode:
        // 1. Check coplanarity of the two curves within tolerance.
        double planarTol = System.Math.Max(tol * 10.0, 1e-4);
        if (TryFindCommonPlane(curve1, curve2, planarTol, out Plane commonPlane))
        {
            filletPlane = new Plane(origin, CanonicalizeAutoNormal(commonPlane.ZAxis));
            return true;
        }

        // 2. Non-coplanar 3D curves: unit(T1 x T2) at closest/intersection point pair.
        Vector3d autoNormal = Vector3d.Unset;
        if (curve1.ClosestPoints(curve2, out Point3d cp1, out Point3d cp2))
        {
            origin = 0.5 * (cp1 + cp2);
            double t1 = curve1.ClosestPoint(cp1, out double ct1) ? ct1 : curve1.Domain.Mid;
            double t2 = curve2.ClosestPoint(cp2, out double ct2) ? ct2 : curve2.Domain.Mid;
            Vector3d tan1 = curve1.TangentAt(t1);
            Vector3d tan2 = curve2.TangentAt(t2);
            Vector3d cross = Vector3d.CrossProduct(tan1, tan2);
            if (cross.IsValid && cross.Length > 1e-5 && cross.Unitize())
                autoNormal = cross;
        }

        // 3. Fallback: T1 x (pick2 - pick1)
        if (!autoNormal.IsValid)
        {
            double t1 = RhinoCurveEndpointSampler.NormalizedFractionToParameter(curve1.Domain, pickFrac1);
            Vector3d tan1 = curve1.TangentAt(t1);
            Vector3d chord = pick2 - pick1;
            Vector3d cross = Vector3d.CrossProduct(tan1, chord);
            if (cross.IsValid && cross.Length > 1e-5 && cross.Unitize())
                autoNormal = cross;
        }

        // 4. Fallback: active viewport CPlane ZAxis or World ZAxis.
        if (!autoNormal.IsValid)
        {
            RhinoViewport? vp = viewport ?? doc?.Views.ActiveView?.ActiveViewport;
            if (vp is not null && vp.ConstructionPlane().IsValid)
                autoNormal = vp.ConstructionPlane().ZAxis;
            else
                autoNormal = Vector3d.ZAxis;
        }

        filletPlane = new Plane(origin, CanonicalizeAutoNormal(autoNormal));
        return filletPlane.IsValid;
    }

    /// <summary>
    /// Solves exact 2D projected contact parameters (t1, t2) on the two 3D input curves for the
    /// requested construction mode and size, using <paramref name="pickFrac1"/> and <paramref name="pickFrac2"/>
    /// to select the corner intersection and active quadrant.
    /// </summary>
    public static bool TrySolveContacts(
        Curve origCurve1,
        Curve origCurve2,
        double pickFrac1,
        double pickFrac2,
        Plane filletPlane,
        CurveFilletConstructionType constructionType,
        CurveFilletChordalType chordalType,
        double sizeValue,
        double modelTolerance,
        out CurveFilletContactSolution? solution,
        out string? error,
        double bias = 1.0)
    {
        solution = null;
        error = null;

        if (origCurve1 is null || !origCurve1.IsValid || origCurve2 is null || !origCurve2.IsValid)
        {
            error = "Input curves are invalid.";
            return false;
        }

        if (!filletPlane.IsValid)
        {
            error = "Fillet plane is invalid.";
            return false;
        }

        if (!double.IsFinite(sizeValue) || sizeValue <= 1e-7)
        {
            error = "Fillet size must be a positive number.";
            return false;
        }

        double clampedBias = System.Math.Clamp(double.IsFinite(bias) ? bias : 1.0, 0.20, 5.00);
        bool hasBias = System.Math.Abs(clampedBias - 1.0) > 1e-5;

        double tol = System.Math.Max(modelTolerance, 1e-6);
        double len1 = origCurve1.GetLength();
        double len2 = origCurve2.GetLength();
        double sizeExt = hasBias
            ? sizeValue * 3.5 * System.Math.Max(System.Math.Sqrt(clampedBias), 1.0 / System.Math.Sqrt(clampedBias))
            : sizeValue * 3.5;
        double extLen = System.Math.Max(sizeExt, System.Math.Max(len1, len2) * 0.6);

        Curve? work3d1 = null;
        Curve? work3d2 = null;
        Curve? proj1 = null;
        Curve? proj2 = null;
        bool transferred = false;

        try
        {
            work3d1 = BuildWorkCurve(origCurve1, extLen);
            work3d2 = BuildWorkCurve(origCurve2, extLen);
            if (work3d1 is null || work3d2 is null)
            {
                error = "Failed to prepare working input curves.";
                return false;
            }

            proj1 = Curve.ProjectToPlane(work3d1, filletPlane);
            proj2 = Curve.ProjectToPlane(work3d2, filletPlane);
            if (proj1 is null || !proj1.IsValid || proj1.GetLength() <= tol * 2.0 ||
                proj2 is null || !proj2.IsValid || proj2.GetLength() <= tol * 2.0)
            {
                error = "One of the input curves is perpendicular to or degenerate in the fillet plane.";
                return false;
            }

            Point3d pick3d1 = origCurve1.PointAt(RhinoCurveEndpointSampler.NormalizedFractionToParameter(origCurve1.Domain, pickFrac1));
            Point3d pick3d2 = origCurve2.PointAt(RhinoCurveEndpointSampler.NormalizedFractionToParameter(origCurve2.Domain, pickFrac2));

            Point3d pickProj1 = filletPlane.ClosestPoint(pick3d1);
            Point3d pickProj2 = filletPlane.ClosestPoint(pick3d2);
            if (!proj1.ClosestPoint(pickProj1, out double tPick1) || !proj2.ClosestPoint(pickProj2, out double tPick2))
            {
                error = "Failed to project pick locations onto the fillet plane curves.";
                return false;
            }

            // Locate corner intersection (t1Q, t2Q) closest to the pick pair, and lock quadrant directions (s1, s2).
            if (!TryLocateCornerAndQuadrant(
                    proj1, proj2, filletPlane,
                    tPick1, tPick2,
                    tol,
                    out double t1Q, out double t2Q,
                    out Point2d corner2d,
                    out double s1, out double s2,
                    out double rot1, out double rot2,
                    out double halfAngleRad,
                    out string? cornerErr))
            {
                error = cornerErr ?? "Could not find a valid corner between the projected input curves.";
                return false;
            }

            // Compute initial parameter seeds (t1Seed, t2Seed) by stepping away from Q along (-s1, -s2).
            double tanHalf = System.Math.Tan(System.Math.Clamp(halfAngleRad, 1e-3, 0.5 * System.Math.PI - 1e-3));
            double sinHalf = System.Math.Sin(System.Math.Clamp(halfAngleRad, 1e-3, 0.5 * System.Math.PI - 1e-3));
            double d0 = constructionType == CurveFilletConstructionType.Radius
                ? sizeValue / tanHalf
                : (chordalType == CurveFilletChordalType.TangentLength ? sizeValue : sizeValue / (2.0 * sinHalf));

            double t1Seed = StepAlongCurve(proj1, t1Q, -s1, d0);
            double t2Seed = StepAlongCurve(proj2, t2Q, -s2, d0);

            bool solved = false;
            double t1Sol = t1Seed;
            double t2Sol = t2Seed;

            if (!hasBias)
            {
                // Zero-regression path when Bias == 1.0: execute exact symmetric solver untouched.
                if (constructionType == CurveFilletConstructionType.Radius)
                {
                    solved = SolveNewton2x2(
                        proj1, proj2, filletPlane,
                        t1Seed, t2Seed,
                        (t1, t2) => EvalRadiusResidual(proj1, proj2, filletPlane, t1, t2, s1, s2, rot1, rot2, sizeValue),
                        System.Math.Max(1e-9 * sizeValue, 1e-9),
                        out t1Sol, out t2Sol);

                    // Fallback seed: try slightly shorter/longer step if the first seed stalled on a tight curve.
                    if (!solved)
                    {
                        double[] scales = { 0.5, 1.5, 0.25 };
                        foreach (double sc in scales)
                        {
                            double aSeed = StepAlongCurve(proj1, t1Q, -s1, d0 * sc);
                            double bSeed = StepAlongCurve(proj2, t2Q, -s2, d0 * sc);
                            if (SolveNewton2x2(
                                    proj1, proj2, filletPlane,
                                    aSeed, bSeed,
                                    (t1, t2) => EvalRadiusResidual(proj1, proj2, filletPlane, t1, t2, s1, s2, rot1, rot2, sizeValue),
                                    System.Math.Max(1e-7 * sizeValue, 1e-7),
                                    out t1Sol, out t2Sol))
                            {
                                solved = true;
                                break;
                            }
                        }
                    }
                }
                else if (chordalType == CurveFilletChordalType.ChordalLength)
                {
                    solved = SolveNewton2x2(
                        proj1, proj2, filletPlane,
                        t1Seed, t2Seed,
                        (t1, t2) => EvalChordalResidual(proj1, proj2, filletPlane, t1, t2, s1, s2, sizeValue),
                        System.Math.Max(1e-8 * sizeValue * sizeValue, 1e-9),
                        out t1Sol, out t2Sol);
                }
                else
                {
                    solved = SolveNewton2x2(
                        proj1, proj2, filletPlane,
                        t1Seed, t2Seed,
                        (t1, t2) => EvalTangentLengthResidual(proj1, proj2, filletPlane, t1, t2, s1, s2, sizeValue),
                        System.Math.Max(1e-8 * sizeValue, 1e-9),
                        out t1Sol, out t2Sol);
                }
            }
            else
            {
                double biasScale1 = System.Math.Sqrt(clampedBias);
                double biasScale2 = 1.0 / biasScale1;

                if (constructionType == CurveFilletConstructionType.Radius)
                {
                    bool symSolved = SolveNewton2x2(
                        proj1, proj2, filletPlane,
                        t1Seed, t2Seed,
                        (t1, t2) => EvalRadiusResidual(proj1, proj2, filletPlane, t1, t2, s1, s2, rot1, rot2, sizeValue),
                        System.Math.Max(1e-9 * sizeValue, 1e-9),
                        out double t1Sym, out double t2Sym);

                    if (!symSolved)
                    {
                        double[] scales = { 0.5, 1.5, 0.25 };
                        foreach (double sc in scales)
                        {
                            double aSeed = StepAlongCurve(proj1, t1Q, -s1, d0 * sc);
                            double bSeed = StepAlongCurve(proj2, t2Q, -s2, d0 * sc);
                            if (SolveNewton2x2(
                                    proj1, proj2, filletPlane,
                                    aSeed, bSeed,
                                    (t1, t2) => EvalRadiusResidual(proj1, proj2, filletPlane, t1, t2, s1, s2, rot1, rot2, sizeValue),
                                    System.Math.Max(1e-7 * sizeValue, 1e-7),
                                    out t1Sym, out t2Sym))
                            {
                                symSolved = true;
                                break;
                            }
                        }
                    }

                    if (symSolved)
                    {
                        Point2d c1Sym = ToPlane2d(filletPlane, proj1.PointAt(t1Sym));
                        Point2d c2Sym = ToPlane2d(filletPlane, proj2.PointAt(t2Sym));
                        Vector2d u1Sym = EvalUnitTangent2d(proj1, filletPlane, t1Sym) * s1;
                        Vector2d u2Sym = EvalUnitTangent2d(proj2, filletPlane, t2Sym) * s2;

                        Point2d qSym;
                        double arm1;
                        double arm2;
                        if (TryIntersectLines2d(c1Sym, u1Sym, c2Sym, u2Sym, out Point2d qInt, out double aSym, out double bSym) &&
                            aSym > 1e-7 && bSym > 1e-7 && aSym < sizeValue * 1e4 && bSym < sizeValue * 1e4)
                        {
                            qSym = qInt;
                            arm1 = aSym;
                            arm2 = bSym;
                        }
                        else
                        {
                            qSym = corner2d;
                            arm1 = System.Math.Max(qSym.DistanceTo(c1Sym), tol * 5.0);
                            arm2 = System.Math.Max(qSym.DistanceTo(c2Sym), tol * 5.0);
                        }

                        double targetD1 = arm1 * biasScale1;
                        double targetD2 = arm2 * biasScale2;
                        t1Sol = SolveBiasedArmParameter(proj1, filletPlane, t1Q, t1Sym, s1, qSym, arm1, targetD1, tol);
                        t2Sol = SolveBiasedArmParameter(proj2, filletPlane, t2Q, t2Sym, s2, qSym, arm2, targetD2, tol);
                        solved = true;
                    }
                    else
                    {
                        // Fallback when large radius + bias exceeds symmetric rolling-ball reach: solve biased tangent arms directly.
                        double len1Target = d0 * biasScale1;
                        double len2Target = d0 * biasScale2;
                        double aSeed = StepAlongCurve(proj1, t1Q, -s1, len1Target);
                        double bSeed = StepAlongCurve(proj2, t2Q, -s2, len2Target);
                        solved = SolveNewton2x2(
                            proj1, proj2, filletPlane,
                            aSeed, bSeed,
                            (t1, t2) => EvalBiasedTangentLengthResidual(proj1, proj2, filletPlane, corner2d, t1, t2, s1, s2, len1Target, len2Target),
                            System.Math.Max(1e-8 * sizeValue, 1e-9),
                            out t1Sol, out t2Sol);
                    }
                }
                else if (chordalType == CurveFilletChordalType.ChordalLength)
                {
                    double cos2Alpha = System.Math.Cos(2.0 * System.Math.Clamp(halfAngleRad, 1e-3, 0.5 * System.Math.PI - 1e-3));
                    double denomSq = System.Math.Max(clampedBias + (1.0 / clampedBias) - 2.0 * cos2Alpha, 1e-6);
                    double kChord = sizeValue / System.Math.Sqrt(denomSq);
                    double d1Chord = kChord * biasScale1;
                    double d2Chord = kChord * biasScale2;

                    double t1BiasSeed = StepAlongCurve(proj1, t1Q, -s1, d1Chord);
                    double t2BiasSeed = StepAlongCurve(proj2, t2Q, -s2, d2Chord);

                    solved = SolveNewton2x2(
                        proj1, proj2, filletPlane,
                        t1BiasSeed, t2BiasSeed,
                        (t1, t2) => EvalBiasedChordalResidual(proj1, proj2, filletPlane, corner2d, t1, t2, s1, s2, sizeValue, biasScale1, biasScale2),
                        System.Math.Max(1e-8 * sizeValue, 1e-9),
                        out t1Sol, out t2Sol);

                    if (!solved)
                    {
                        double[] scales = { 0.5, 1.5, 0.25 };
                        foreach (double sc in scales)
                        {
                            double aSeed = StepAlongCurve(proj1, t1Q, -s1, d1Chord * sc);
                            double bSeed = StepAlongCurve(proj2, t2Q, -s2, d2Chord * sc);
                            if (SolveNewton2x2(
                                    proj1, proj2, filletPlane,
                                    aSeed, bSeed,
                                    (t1, t2) => EvalBiasedChordalResidual(proj1, proj2, filletPlane, corner2d, t1, t2, s1, s2, sizeValue, biasScale1, biasScale2),
                                    System.Math.Max(1e-7 * sizeValue, 1e-8),
                                    out t1Sol, out t2Sol))
                            {
                                solved = true;
                                break;
                            }
                        }
                    }
                }
                else
                {
                    double len1Target = sizeValue * biasScale1;
                    double len2Target = sizeValue * biasScale2;
                    double t1BiasSeed = StepAlongCurve(proj1, t1Q, -s1, len1Target);
                    double t2BiasSeed = StepAlongCurve(proj2, t2Q, -s2, len2Target);

                    solved = SolveNewton2x2(
                        proj1, proj2, filletPlane,
                        t1BiasSeed, t2BiasSeed,
                        (t1, t2) => EvalBiasedTangentLengthResidual(proj1, proj2, filletPlane, corner2d, t1, t2, s1, s2, len1Target, len2Target),
                        System.Math.Max(1e-8 * sizeValue, 1e-9),
                        out t1Sol, out t2Sol);

                    if (!solved)
                    {
                        double[] scales = { 0.5, 1.5, 0.25 };
                        foreach (double sc in scales)
                        {
                            double aSeed = StepAlongCurve(proj1, t1Q, -s1, len1Target * sc);
                            double bSeed = StepAlongCurve(proj2, t2Q, -s2, len2Target * sc);
                            if (SolveNewton2x2(
                                    proj1, proj2, filletPlane,
                                    aSeed, bSeed,
                                    (t1, t2) => EvalBiasedTangentLengthResidual(proj1, proj2, filletPlane, corner2d, t1, t2, s1, s2, len1Target, len2Target),
                                    System.Math.Max(1e-7 * sizeValue, 1e-8),
                                    out t1Sol, out t2Sol))
                            {
                                solved = true;
                                break;
                            }
                        }
                    }
                }
            }

            if (!solved)
            {
                error = "Fillet size is too large or geometry does not admit a valid contact solution in this quadrant.";
                return false;
            }

            // Map solved parameters back onto the 3D working curves (ProjectToPlane preserves domain 1-to-1).
            double t1Work = MapParameter(proj1.Domain, work3d1.Domain, t1Sol);
            double t2Work = MapParameter(proj2.Domain, work3d2.Domain, t2Sol);
            Point3d p1 = work3d1.PointAt(t1Work);
            Point3d p2 = work3d2.PointAt(t2Work);

            if (!p1.IsValid || !p2.IsValid || p1.DistanceTo(p2) <= tol * 1e-2)
            {
                error = "Solved contact points are coincident or invalid.";
                return false;
            }

            // Compute 3D theoretical corner from contact tangents (with 2D lifted fallback).
            Point3d corner3d = Compute3DTheoreticalCorner(work3d1, t1Work, s1, work3d2, t2Work, s2, filletPlane, corner2d, p1, p2);

            bool onOrig1 = origCurve1.ClosestPoint(p1, out double tOrig1) &&
                           origCurve1.PointAt(tOrig1).DistanceTo(p1) <= System.Math.Max(tol * 20.0, 1e-3);
            bool onOrig2 = origCurve2.ClosestPoint(p2, out double tOrig2) &&
                           origCurve2.PointAt(tOrig2).DistanceTo(p2) <= System.Math.Max(tol * 20.0, 1e-3);

            solution = new CurveFilletContactSolution
            {
                FilletPlane = filletPlane,
                WorkCurve1 = work3d1,
                WorkCurve2 = work3d2,
                Param1 = t1Work,
                Param2 = t2Work,
                ContactPoint1 = p1,
                ContactPoint2 = p2,
                TheoreticalCorner = corner3d,
                DepartureSign1 = s1,
                DepartureSign2 = s2,
                Contact1OnOriginal = onOrig1,
                Contact2OnOriginal = onOrig2,
                CornerHalfAngleRad = halfAngleRad
            };

            transferred = true;
            return true;
        }
        finally
        {
            proj1?.Dispose();
            proj2?.Dispose();
            if (!transferred)
            {
                work3d1?.Dispose();
                work3d2?.Dispose();
            }
        }
    }

    private static bool TryLocateCornerAndQuadrant(
        Curve proj1,
        Curve proj2,
        Plane plane,
        double tPick1,
        double tPick2,
        double tol,
        out double t1Q,
        out double t2Q,
        out Point2d corner2d,
        out double s1,
        out double s2,
        out double rot1,
        out double rot2,
        out double halfAngleRad,
        out string? error)
    {
        t1Q = proj1.Domain.Mid;
        t2Q = proj2.Domain.Mid;
        corner2d = Point2d.Origin;
        s1 = 1.0;
        s2 = 1.0;
        rot1 = 1.0;
        rot2 = 1.0;
        halfAngleRad = System.Math.PI * 0.25;
        error = null;

        Point2d pick2d1 = ToPlane2d(plane, proj1.PointAt(tPick1));
        Point2d pick2d2 = ToPlane2d(plane, proj2.PointAt(tPick2));

        var xEvents = Intersection.CurveCurve(proj1, proj2, tol, tol);
        bool foundIntersection = false;
        double bestScore = double.MaxValue;

        if (xEvents is not null && xEvents.Count > 0)
        {
            foreach (var ev in xEvents)
            {
                if (!ev.IsPoint)
                    continue;

                Point2d q = ToPlane2d(plane, ev.PointA);
                double score = q.DistanceTo(pick2d1) + q.DistanceTo(pick2d2);
                if (score < bestScore)
                {
                    bestScore = score;
                    t1Q = ev.ParameterA;
                    t2Q = ev.ParameterB;
                    corner2d = q;
                    foundIntersection = true;
                }
            }
        }

        if (!foundIntersection)
        {
            // Fallback: closest points between projected curves and intersect their local tangents.
            if (!proj1.ClosestPoints(proj2, out Point3d cp1, out Point3d cp2))
            {
                error = "Projected curves do not intersect or have a valid closest point pair.";
                return false;
            }

            if (!proj1.ClosestPoint(cp1, out t1Q) || !proj2.ClosestPoint(cp2, out t2Q))
            {
                error = "Failed to evaluate closest points on projected curves.";
                return false;
            }

            Point2d q1 = ToPlane2d(plane, cp1);
            Point2d q2 = ToPlane2d(plane, cp2);
            Vector2d v1 = EvalUnitTangent2d(proj1, plane, t1Q);
            Vector2d v2 = EvalUnitTangent2d(proj2, plane, t2Q);

            if (TryIntersectLines2d(q1, v1, q2, v2, out Point2d qInt, out _, out _))
                corner2d = qInt;
            else
                corner2d = new Point2d(0.5 * (q1.X + q2.X), 0.5 * (q1.Y + q2.Y));
        }

        // Determine quadrant signs (s1, s2): sign along curve going from pick TOWARD Q.
        s1 = ResolveDepartureSign(proj1, tPick1, t1Q);
        s2 = ResolveDepartureSign(proj2, tPick2, t2Q);

        Vector2d u1 = EvalUnitTangent2d(proj1, plane, t1Q) * s1;
        Vector2d u2 = EvalUnitTangent2d(proj2, plane, t2Q) * s2;

        double crossMag = System.Math.Abs(u1.X * u2.Y - u1.Y * u2.X);
        if (crossMag < 1e-4)
        {
            // Nearly parallel/collinear tangents at Q: check if pick points define an inward side.
            Vector2d toPick2 = new Vector2d(pick2d2.X - corner2d.X, pick2d2.Y - corner2d.Y);
            Vector2d toPick1 = new Vector2d(pick2d1.X - corner2d.X, pick2d1.Y - corner2d.Y);
            if (toPick1.Length < 1e-6 && toPick2.Length < 1e-6)
            {
                error = "Input curves are parallel or tangent at the intersection.";
                return false;
            }

            Vector2d p1Perp = new Vector2d(-u1.Y, u1.X);
            Vector2d p2Perp = new Vector2d(-u2.Y, u2.X);
            rot1 = (p1Perp.X * toPick2.X + p1Perp.Y * toPick2.Y) >= 0.0 ? 1.0 : -1.0;
            rot2 = (p2Perp.X * toPick1.X + p2Perp.Y * toPick1.Y) >= 0.0 ? 1.0 : -1.0;
            halfAngleRad = System.Math.PI * 0.25;
            return true;
        }

        // Inward normals point toward the opposite kept leg (-u2 for side 1, -u1 for side 2).
        Vector2d perp1 = new Vector2d(-u1.Y, u1.X);
        Vector2d perp2 = new Vector2d(-u2.Y, u2.X);
        double dot1 = perp1.X * (-u2.X) + perp1.Y * (-u2.Y);
        double dot2 = perp2.X * (-u1.X) + perp2.Y * (-u1.Y);
        rot1 = dot1 >= 0.0 ? 1.0 : -1.0;
        rot2 = dot2 >= 0.0 ? 1.0 : -1.0;

        // Corner angle 2*alpha between kept legs (-u1) and (-u2): cos(2*alpha) = dot(u1, u2).
        double cos2Alpha = System.Math.Clamp(u1.X * u2.X + u1.Y * u2.Y, -0.999999, 0.999999);
        halfAngleRad = 0.5 * System.Math.Acos(cos2Alpha);
        return true;
    }

    private static double ResolveDepartureSign(Curve curve, double tPick, double tCorner)
    {
        double diff = tCorner - tPick;
        if (curve.IsClosed)
        {
            double span = curve.Domain.Length;
            if (span > 1e-12)
            {
                while (diff > 0.5 * span) diff -= span;
                while (diff < -0.5 * span) diff += span;
            }
        }

        if (System.Math.Abs(diff) > curve.Domain.Length * 1e-6)
            return diff > 0.0 ? 1.0 : -1.0;

        // Pick is essentially on Q: choose the side with more remaining domain length.
        double leftLen = tCorner - curve.Domain.T0;
        double rightLen = curve.Domain.T1 - tCorner;
        return leftLen >= rightLen ? 1.0 : -1.0;
    }

    private static (double F1, double F2) EvalRadiusResidual(
        Curve proj1,
        Curve proj2,
        Plane plane,
        double t1,
        double t2,
        double s1,
        double s2,
        double rot1,
        double rot2,
        double radius)
    {
        Point2d c1 = ToPlane2d(plane, proj1.PointAt(t1));
        Point2d c2 = ToPlane2d(plane, proj2.PointAt(t2));
        Vector2d u1 = EvalUnitTangent2d(proj1, plane, t1) * s1;
        Vector2d u2 = EvalUnitTangent2d(proj2, plane, t2) * s2;
        Vector2d m1 = new Vector2d(-u1.Y * rot1, u1.X * rot1);
        Vector2d m2 = new Vector2d(-u2.Y * rot2, u2.X * rot2);

        double o1x = c1.X + radius * m1.X;
        double o1y = c1.Y + radius * m1.Y;
        double o2x = c2.X + radius * m2.X;
        double o2y = c2.Y + radius * m2.Y;
        return (o1x - o2x, o1y - o2y);
    }

    private static (double F1, double F2) EvalChordalResidual(
        Curve proj1,
        Curve proj2,
        Plane plane,
        double t1,
        double t2,
        double s1,
        double s2,
        double chordLength)
    {
        Point2d c1 = ToPlane2d(plane, proj1.PointAt(t1));
        Point2d c2 = ToPlane2d(plane, proj2.PointAt(t2));
        Vector2d u1 = EvalUnitTangent2d(proj1, plane, t1) * s1;
        Vector2d u2 = EvalUnitTangent2d(proj2, plane, t2) * s2;

        double dx = c2.X - c1.X;
        double dy = c2.Y - c1.Y;
        double f1 = (dx * dx + dy * dy) - chordLength * chordLength;
        double f2 = dx * (u1.X + u2.X) + dy * (u1.Y + u2.Y);
        return (f1, f2);
    }

    private static (double F1, double F2) EvalTangentLengthResidual(
        Curve proj1,
        Curve proj2,
        Plane plane,
        double t1,
        double t2,
        double s1,
        double s2,
        double tangentLength)
    {
        Point2d c1 = ToPlane2d(plane, proj1.PointAt(t1));
        Point2d c2 = ToPlane2d(plane, proj2.PointAt(t2));
        Vector2d u1 = EvalUnitTangent2d(proj1, plane, t1) * s1;
        Vector2d u2 = EvalUnitTangent2d(proj2, plane, t2) * s2;

        if (!TryIntersectLines2d(c1, u1, c2, u2, out _, out double a, out double b))
            return (1e6, 1e6);

        return (a - tangentLength, b - tangentLength);
    }

    private static (double F1, double F2) EvalBiasedChordalResidual(
        Curve proj1,
        Curve proj2,
        Plane plane,
        Point2d corner2d,
        double t1,
        double t2,
        double s1,
        double s2,
        double chordLength,
        double biasScale1,
        double biasScale2)
    {
        Point2d c1 = ToPlane2d(plane, proj1.PointAt(t1));
        Point2d c2 = ToPlane2d(plane, proj2.PointAt(t2));
        Vector2d u1 = EvalUnitTangent2d(proj1, plane, t1) * s1;
        Vector2d u2 = EvalUnitTangent2d(proj2, plane, t2) * s2;

        double f1 = c1.DistanceTo(c2) - chordLength;
        EvalTangentArmDistances(c1, u1, c2, u2, corner2d, out double arm1, out double arm2);
        double f2 = arm1 * biasScale2 - arm2 * biasScale1;
        return (f1, f2);
    }

    private static (double F1, double F2) EvalBiasedTangentLengthResidual(
        Curve proj1,
        Curve proj2,
        Plane plane,
        Point2d corner2d,
        double t1,
        double t2,
        double s1,
        double s2,
        double len1Target,
        double len2Target)
    {
        Point2d c1 = ToPlane2d(plane, proj1.PointAt(t1));
        Point2d c2 = ToPlane2d(plane, proj2.PointAt(t2));
        Vector2d u1 = EvalUnitTangent2d(proj1, plane, t1) * s1;
        Vector2d u2 = EvalUnitTangent2d(proj2, plane, t2) * s2;

        EvalTangentArmDistances(c1, u1, c2, u2, corner2d, out double arm1, out double arm2);
        return (arm1 - len1Target, arm2 - len2Target);
    }

    private static void EvalTangentArmDistances(
        Point2d c1,
        Vector2d u1,
        Point2d c2,
        Vector2d u2,
        Point2d corner2d,
        out double arm1,
        out double arm2)
    {
        double aCorner = (corner2d.X - c1.X) * u1.X + (corner2d.Y - c1.Y) * u1.Y;
        double bCorner = (corner2d.X - c2.X) * u2.X + (corner2d.Y - c2.Y) * u2.Y;

        double det = -u1.X * u2.Y + u1.Y * u2.X;
        double absDet = System.Math.Abs(det);
        if (absDet > 1e-4 &&
            TryIntersectLines2d(c1, u1, c2, u2, out _, out double aInt, out double bInt) &&
            aInt > 0.0 && bInt > 0.0)
        {
            if (absDet >= 1e-2)
            {
                arm1 = aInt;
                arm2 = bInt;
                return;
            }

            double w = (absDet - 1e-4) / (1e-2 - 1e-4);
            arm1 = aCorner + w * (aInt - aCorner);
            arm2 = bCorner + w * (bInt - bCorner);
            return;
        }

        arm1 = aCorner;
        arm2 = bCorner;
    }

    private static double SolveBiasedArmParameter(
        Curve proj,
        Plane plane,
        double tCorner,
        double tSym,
        double depSign,
        Point2d qSym,
        double symDist,
        double targetDist,
        double tol)
    {
        Interval dom = proj.Domain;
        bool isClosed = proj.IsClosed;
        double deltaDist = targetDist - symDist;
        double stepSign = deltaDist >= 0.0 ? -depSign : depSign;
        double tArcSeed = StepAlongCurve(proj, tSym, stepSign, System.Math.Abs(deltaDist));

        double tMin = dom.T0;
        double tMax = dom.T1;
        if (!isClosed)
        {
            // Keep solved parameter strictly on the active (-depSign) side of tCorner so quadrant never flips.
            if (depSign > 0.0 && tSym < tCorner)
            {
                double guard = System.Math.Min(dom.Length * 1e-7, 0.1 * (tCorner - tSym));
                tMax = System.Math.Max(dom.T0, tCorner - guard);
            }
            else if (depSign < 0.0 && tSym > tCorner)
            {
                double guard = System.Math.Min(dom.Length * 1e-7, 0.1 * (tSym - tCorner));
                tMin = System.Math.Min(dom.T1, tCorner + guard);
            }

            tArcSeed = System.Math.Clamp(tArcSeed, tMin, tMax);
        }

        double t = tArcSeed;
        double convTol = System.Math.Max(1e-9 * targetDist, 1e-9);
        double maxStep = dom.Length * 0.20;

        for (int iter = 0; iter < 16; iter++)
        {
            Point2d c = ToPlane2d(plane, proj.PointAt(t));
            double dist = c.DistanceTo(qSym);
            double f = dist - targetDist;
            if (System.Math.Abs(f) <= convTol)
                return t;

            if (dist <= 1e-12)
                return tArcSeed;

            Vector3d d3 = proj.DerivativeAt(t, 1) is { Length: >= 2 } ders && ders[1].Length > 1e-12
                ? ders[1]
                : proj.TangentAt(t);
            double cpx = Vector3d.Multiply(d3, plane.XAxis);
            double cpy = Vector3d.Multiply(d3, plane.YAxis);
            double speed2d = System.Math.Sqrt(cpx * cpx + cpy * cpy);
            if (speed2d <= 1e-12)
                return tArcSeed;

            double df = ((c.X - qSym.X) * cpx + (c.Y - qSym.Y) * cpy) / dist;

            // Moving in -depSign must increase distance from qSym; if the curve curls back inward, keep the arc-stepped seed.
            if (df * (-depSign) <= 1e-6 * speed2d)
                return tArcSeed;

            double step = System.Math.Clamp(-f / df, -maxStep, maxStep);
            double curAbsF = System.Math.Abs(f);
            double alpha = 1.0;
            bool accepted = false;

            for (int ls = 0; ls < 10; ls++)
            {
                double cand = isClosed
                    ? WrapOrClamp(t + alpha * step, dom, true)
                    : System.Math.Clamp(t + alpha * step, tMin, tMax);
                double candF = ToPlane2d(plane, proj.PointAt(cand)).DistanceTo(qSym) - targetDist;
                if (double.IsFinite(candF) && System.Math.Abs(candF) < curAbsF)
                {
                    t = cand;
                    accepted = true;
                    break;
                }
                alpha *= 0.5;
            }

            if (!accepted)
                break;
        }

        double finalErr = System.Math.Abs(ToPlane2d(plane, proj.PointAt(t)).DistanceTo(qSym) - targetDist);
        return finalErr <= System.Math.Max(tol * 2.0, targetDist * 1e-3) ? t : tArcSeed;
    }

    private static bool SolveNewton2x2(
        Curve proj1,
        Curve proj2,
        Plane plane,
        double t1Init,
        double t2Init,
        Func<double, double, (double F1, double F2)> evalF,
        double residualTol,
        out double t1Out,
        out double t2Out)
    {
        Interval d1 = proj1.Domain;
        Interval d2 = proj2.Domain;
        bool closed1 = proj1.IsClosed;
        bool closed2 = proj2.IsClosed;

        double t1 = WrapOrClamp(t1Init, d1, closed1);
        double t2 = WrapOrClamp(t2Init, d2, closed2);
        double h1 = System.Math.Max(d1.Length * 1e-6, 1e-8);
        double h2 = System.Math.Max(d2.Length * 1e-6, 1e-8);

        var (f1, f2) = evalF(t1, t2);
        double norm = System.Math.Sqrt(f1 * f1 + f2 * f2);

        for (int iter = 0; iter < MaxNewtonIters; iter++)
        {
            if (norm <= residualTol)
            {
                t1Out = t1;
                t2Out = t2;
                return true;
            }

            double t1Plus = WrapOrClamp(t1 + h1, d1, closed1);
            double t1Minus = WrapOrClamp(t1 - h1, d1, closed1);
            double dt1 = t1Plus - t1Minus;
            if (System.Math.Abs(dt1) < 1e-14)
                break;

            double t2Plus = WrapOrClamp(t2 + h2, d2, closed2);
            double t2Minus = WrapOrClamp(t2 - h2, d2, closed2);
            double dt2 = t2Plus - t2Minus;
            if (System.Math.Abs(dt2) < 1e-14)
                break;

            var (f1p1, f2p1) = evalF(t1Plus, t2);
            var (f1m1, f2m1) = evalF(t1Minus, t2);
            var (f1p2, f2p2) = evalF(t1, t2Plus);
            var (f1m2, f2m2) = evalF(t1, t2Minus);

            double j11 = (f1p1 - f1m1) / dt1;
            double j21 = (f2p1 - f2m1) / dt1;
            double j12 = (f1p2 - f1m2) / dt2;
            double j22 = (f2p2 - f2m2) / dt2;

            double det = j11 * j22 - j12 * j21;
            if (!double.IsFinite(det) || System.Math.Abs(det) < 1e-14)
                break;

            double step1 = -(j22 * f1 - j12 * f2) / det;
            double step2 = -(-j21 * f1 + j11 * f2) / det;

            // Clamp maximum single step to 25% of curve domain to avoid jumping across branches.
            double maxStep1 = d1.Length * 0.25;
            double maxStep2 = d2.Length * 0.25;
            double scale = 1.0;
            if (System.Math.Abs(step1) > maxStep1)
                scale = System.Math.Min(scale, maxStep1 / System.Math.Abs(step1));
            if (System.Math.Abs(step2) > maxStep2)
                scale = System.Math.Min(scale, maxStep2 / System.Math.Abs(step2));

            step1 *= scale;
            step2 *= scale;

            // Backtracking line search to guarantee monotonic decrease of ||F||.
            double alpha = 1.0;
            bool accepted = false;
            for (int ls = 0; ls < 12; ls++)
            {
                double cand1 = WrapOrClamp(t1 + alpha * step1, d1, closed1);
                double cand2 = WrapOrClamp(t2 + alpha * step2, d2, closed2);
                var (cf1, cf2) = evalF(cand1, cand2);
                double cNorm = System.Math.Sqrt(cf1 * cf1 + cf2 * cf2);
                if (double.IsFinite(cNorm) && cNorm < norm)
                {
                    t1 = cand1;
                    t2 = cand2;
                    f1 = cf1;
                    f2 = cf2;
                    norm = cNorm;
                    accepted = true;
                    break;
                }
                alpha *= 0.5;
            }

            if (!accepted)
                break;
        }

        t1Out = t1;
        t2Out = t2;
        return norm <= System.Math.Max(residualTol * 100.0, 1e-4);
    }

    private static Curve? BuildWorkCurve(Curve origCurve, double extLen)
    {
        if (origCurve.IsClosed || extLen <= 1e-6)
            return origCurve.DuplicateCurve();

        Curve? ext = origCurve.Extend(CurveEnd.Both, extLen, CurveExtensionStyle.Smooth);
        if (ext is not null && ext.IsValid)
            return ext;
        ext?.Dispose();

        ext = origCurve.Extend(CurveEnd.Both, extLen, CurveExtensionStyle.Line);
        if (ext is not null && ext.IsValid)
            return ext;
        ext?.Dispose();

        return origCurve.DuplicateCurve();
    }

    private static double StepAlongCurve(Curve curve, double tStart, double paramDirSign, double arcDist)
    {
        if (arcDist <= 1e-9)
            return tStart;

        Interval dom = curve.Domain;
        double speed = curve.DerivativeAt(tStart, 1) is { Length: >= 2 } ders && ders[1].Length > 1e-12
            ? ders[1].Length
            : System.Math.Max(curve.GetLength() / System.Math.Max(dom.Length, 1e-9), 1e-6);

        double dtApprox = paramDirSign * (arcDist / speed);
        double tTarget = WrapOrClamp(tStart + dtApprox, dom, curve.IsClosed);

        // Refine using Rhino's exact LengthParameter when stepping inside an open domain.
        if (!curve.IsClosed)
        {
            double lenToStart = tStart > dom.T0 + 1e-12
                ? curve.GetLength(new Interval(dom.T0, tStart))
                : 0.0;
            double totalLen = curve.GetLength();
            double targetLen = System.Math.Clamp(lenToStart + paramDirSign * arcDist, 0.0, totalLen);
            if (curve.LengthParameter(targetLen, out double tExact))
                return tExact;
        }

        return tTarget;
    }

    private static Point3d Compute3DTheoreticalCorner(
        Curve c1,
        double t1,
        double s1,
        Curve c2,
        double t2,
        double s2,
        Plane filletPlane,
        Point2d corner2dFallback,
        Point3d p1,
        Point3d p2)
    {
        Vector3d tan1 = c1.TangentAt(t1) * s1;
        Vector3d tan2 = c2.TangentAt(t2) * s2;
        if (tan1.Unitize() && tan2.Unitize())
        {
            Vector3d d = p2 - p1;
            double e = Vector3d.Multiply(tan1, tan2);
            double denom = 1.0 - e * e;
            if (denom > 1e-6)
            {
                double dt1 = Vector3d.Multiply(d, tan1);
                double dt2 = Vector3d.Multiply(d, tan2);
                double a = (dt1 - e * dt2) / denom;
                double b = (e * dt1 - dt2) / denom;
                double chord = p1.DistanceTo(p2);
                if (a > 0.0 && b > 0.0 && a < chord * 50.0 && b < chord * 50.0)
                    return 0.5 * ((p1 + tan1 * a) + (p2 + tan2 * b));
            }
        }

        Point3d lifted = filletPlane.PointAt(corner2dFallback.X, corner2dFallback.Y);
        double avgZ = 0.5 * (filletPlane.DistanceTo(p1) + filletPlane.DistanceTo(p2));
        return lifted + filletPlane.ZAxis * avgZ;
    }

    private static bool TryFindCommonPlane(Curve c1, Curve c2, double tol, out Plane commonPlane)
    {
        commonPlane = Plane.Unset;
        bool p1Ok = c1.TryGetPlane(out Plane pl1, tol);
        bool p2Ok = c2.TryGetPlane(out Plane pl2, tol);

        if (p1Ok && p2Ok)
        {
            if (System.Math.Abs(Vector3d.Multiply(pl1.ZAxis, pl2.ZAxis)) > 0.9995 &&
                System.Math.Abs(pl1.DistanceTo(pl2.Origin)) <= tol * 10.0)
            {
                commonPlane = pl1;
                return true;
            }
            return false;
        }

        if (p1Ok && c2.IsLinear(tol))
        {
            if (System.Math.Abs(pl1.DistanceTo(c2.PointAtStart)) <= tol * 10.0 &&
                System.Math.Abs(pl1.DistanceTo(c2.PointAtEnd)) <= tol * 10.0)
            {
                commonPlane = pl1;
                return true;
            }
            return false;
        }

        if (p2Ok && c1.IsLinear(tol))
        {
            if (System.Math.Abs(pl2.DistanceTo(c1.PointAtStart)) <= tol * 10.0 &&
                System.Math.Abs(pl2.DistanceTo(c1.PointAtEnd)) <= tol * 10.0)
            {
                commonPlane = pl2;
                return true;
            }
            return false;
        }

        if (c1.IsLinear(tol) && c2.IsLinear(tol))
        {
            Vector3d d1 = c1.PointAtEnd - c1.PointAtStart;
            Vector3d d2 = c2.PointAtEnd - c2.PointAtStart;
            Vector3d n = Vector3d.CrossProduct(d1, d2);
            if (n.Unitize())
            {
                var pl = new Plane(c1.PointAtStart, n);
                if (System.Math.Abs(pl.DistanceTo(c2.PointAtStart)) <= tol * 10.0)
                {
                    commonPlane = pl;
                    return true;
                }
            }
        }

        return false;
    }

    private static Vector3d CanonicalizeAutoNormal(Vector3d n)
    {
        if (!n.Unitize())
            return Vector3d.ZAxis;

        if (System.Math.Abs(n.Z) > 1e-3)
            return n.Z < 0.0 ? -n : n;
        if (System.Math.Abs(n.Y) > 1e-3)
            return n.Y < 0.0 ? -n : n;
        return n.X < 0.0 ? -n : n;
    }

    private static Point2d ToPlane2d(Plane plane, Point3d pt)
    {
        plane.ClosestParameter(pt, out double u, out double v);
        return new Point2d(u, v);
    }

    private static Vector2d EvalUnitTangent2d(Curve projCurve, Plane plane, double t)
    {
        Vector3d tan3d = projCurve.TangentAt(t);
        double vx = Vector3d.Multiply(tan3d, plane.XAxis);
        double vy = Vector3d.Multiply(tan3d, plane.YAxis);
        double len = System.Math.Sqrt(vx * vx + vy * vy);
        return len > 1e-12 ? new Vector2d(vx / len, vy / len) : new Vector2d(1.0, 0.0);
    }

    private static bool TryIntersectLines2d(
        Point2d p1, Vector2d u1,
        Point2d p2, Vector2d u2,
        out Point2d intersection,
        out double a,
        out double b)
    {
        // Solve p1 + a*u1 = p2 + b*u2  =>  a*u1 - b*u2 = p2 - p1
        double det = -u1.X * u2.Y + u1.Y * u2.X;
        if (System.Math.Abs(det) < 1e-10)
        {
            intersection = Point2d.Origin;
            a = 0.0;
            b = 0.0;
            return false;
        }

        double dx = p2.X - p1.X;
        double dy = p2.Y - p1.Y;
        a = (-dx * u2.Y + dy * u2.X) / det;
        b = (u1.X * dy - u1.Y * dx) / det;
        intersection = new Point2d(p1.X + a * u1.X, p1.Y + a * u1.Y);
        return double.IsFinite(a) && double.IsFinite(b);
    }

    private static double WrapOrClamp(double t, Interval dom, bool isClosed)
    {
        if (!isClosed)
            return System.Math.Clamp(t, dom.T0, dom.T1);

        double span = dom.Length;
        if (span <= 1e-12)
            return dom.T0;

        double shifted = (t - dom.T0) % span;
        if (shifted < 0.0)
            shifted += span;
        return dom.T0 + shifted;
    }

    private static double MapParameter(Interval srcDom, Interval dstDom, double tSrc)
    {
        if (System.Math.Abs(srcDom.T0 - dstDom.T0) <= 1e-12 &&
            System.Math.Abs(srcDom.T1 - dstDom.T1) <= 1e-12)
        {
            return System.Math.Clamp(tSrc, dstDom.T0, dstDom.T1);
        }

        double frac = srcDom.NormalizedParameterAt(tSrc);
        return dstDom.ParameterAt(System.Math.Clamp(frac, 0.0, 1.0));
    }
}
