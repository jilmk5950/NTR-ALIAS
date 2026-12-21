using System;
using FreeformBlend.Core.Analysis;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;

namespace FreeformBlend.Core.Fillet;

/// <summary>
/// Pure-C# Alias 2026.1 Curve Fillet solver producing Class-A single-span non-rational Bezier
/// fillet curves (G0 Chamfer, G1 Circular degree-5 Bezier, G1 Tangent, G2/G3 Curvature with
/// Both/Side1/Side2 asymmetric support, Both-mode Form Factor inversion, ExplicitControl lossless
/// degree elevation, arc-length midpoint radius measurement, and curvature comb sampling).
/// </summary>
public static class CurveFilletSolver
{
    private const double MinCircularWeight = 0.05;
    private const double MaxCircularWeight = 0.999999;
    private const double BothModeRelativeTol = 1e-5;
    private const double BothModeInternalTol = 1e-6;

    // 3-point Gauss-Legendre nodes and weights on [-1, 1] for high-accuracy arc-length quadrature.
    private static readonly double[] Gauss3Nodes = { -0.7745966692414834, 0.0, 0.7745966692414834 };
    private static readonly double[] Gauss3Weights = { 0.5555555555555556, 0.8888888888888888, 0.5555555555555556 };

    /// <summary>
    /// Solves a single-span non-rational Bezier curve fillet between two contact-point constraints.
    /// </summary>
    public static CurveFilletSolveResult Solve(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        CurveFilletParameters parameters,
        Vec3 theoreticalCorner,
        Vec3 filletPlaneNormal)
    {
        ArgumentNullException.ThrowIfNull(side1);
        ArgumentNullException.ThrowIfNull(side2);
        ArgumentNullException.ThrowIfNull(parameters);

        if (!side1.Position.IsFinite)
            throw new ArgumentException("Side 1 position must be finite.", nameof(side1));
        if (!side2.Position.IsFinite)
            throw new ArgumentException("Side 2 position must be finite.", nameof(side2));

        int targetDegree = parameters.EffectiveDegree();

        // Orient departure constraints toward theoreticalCorner so CurveFlow departs into the corner.
        var oriented1 = OrientConstraintTowardCorner(side1, side2.Position, theoreticalCorner, out Vec3 dep1);
        var oriented2 = OrientConstraintTowardCorner(side2, side1.Position, theoreticalCorner, out Vec3 dep2);

        if (parameters.SectionType == FilletSectionType.G0Chamfer)
        {
            return SolveChamfer(oriented1, oriented2, dep1, dep2, targetDegree);
        }

        if (parameters.SectionType == FilletSectionType.G1Circular)
        {
            return SolveG1Circular(oriented1, oriented2, dep1, dep2, theoreticalCorner, filletPlaneNormal, targetDegree);
        }

        // G1Tangent / G2Curvature / G3Curvature via CurveBlendSolver with optional Both-mode FormFactor inversion.
        var (c1, c2) = parameters.ResolveSideContinuities();
        double requestedFf = SanitizeFormFactor(parameters.FormFactor);

        double effectiveFf = requestedFf;
        bool centerRadiusAchieved = true;
        double reachableMinR = 0.0;
        double reachableMaxR = 0.0;

        if (parameters.IsBothSpecifyActive &&
            double.IsFinite(parameters.CenterRadius) &&
            parameters.CenterRadius > 1e-9)
        {
            effectiveFf = InvertFormFactorForCenterRadius(
                oriented1, oriented2, c1, c2,
                parameters.CenterRadius,
                out centerRadiusAchieved,
                out reachableMinR,
                out reachableMaxR);
        }

        var blendParams = BuildBlendParameters(c1, c2, effectiveFf);
        var blendResult = CurveBlendSolver.Solve(oriented1, oriented2, blendParams);

        BSplineCurveData finalCurve = blendResult.Curve;
        if (targetDegree > finalCurve.Degree)
        {
            finalCurve = BSplineBasis.ElevateSingleSpanCurveDegree(finalCurve, targetDegree);
        }

        var metrics = targetDegree > blendResult.Curve.Degree
            ? CurveContinuityAnalyzer.Analyze(finalCurve, oriented1, oriented2, blendParams)
            : blendResult.Metrics;

        double measuredCenterR = MeasureArcLengthMidpointRadius(finalCurve);

        if (!parameters.IsBothSpecifyActive)
        {
            reachableMinR = measuredCenterR;
            reachableMaxR = measuredCenterR;
        }
        else if (double.IsFinite(measuredCenterR) && double.IsFinite(parameters.CenterRadius) && parameters.CenterRadius > 1e-9)
        {
            centerRadiusAchieved = System.Math.Abs(measuredCenterR - parameters.CenterRadius) <=
                                   BothModeRelativeTol * parameters.CenterRadius;
        }

        return new CurveFilletSolveResult
        {
            Curve = finalCurve,
            EffectiveDegree = finalCurve.Degree,
            Metrics = metrics,
            Side1DepartureTangent = blendResult.Side1DepartureTangent,
            Side2DepartureTangent = blendResult.Side2DepartureTangent,
            EffectiveFormFactor = effectiveFf,
            MeasuredCenterRadius = measuredCenterR,
            CenterRadiusAchieved = centerRadiusAchieved,
            ReachableMinCenterRadius = reachableMinR,
            ReachableMaxCenterRadius = reachableMaxR
        };
    }

    /// <summary>
    /// Computes the true arc-length midpoint of <paramref name="curve"/> via composite 3-point
    /// Gauss-Legendre quadrature and Newton-Raphson refinement, then evaluates curvature radius 1 / kappa there.
    /// Returns <see cref="double.PositiveInfinity"/> for straight or degenerate curves.
    /// </summary>
    public static double MeasureArcLengthMidpointRadius(BSplineCurveData curve)
    {
        ArgumentNullException.ThrowIfNull(curve);

        double tMid = FindArcLengthMidpointParameter(curve, out double totalLength);
        if (totalLength <= 1e-12)
            return double.PositiveInfinity;

        BSplineBasis.EvaluateCurveRational(curve, tMid, out _, out var d1, out var d2);
        double speedSq = d1.LengthSquared;
        if (speedSq <= 1e-18)
            return double.PositiveInfinity;

        double kappa = Vec3.Cross(d1, d2).Length / (speedSq * System.Math.Sqrt(speedSq));
        return kappa > 1e-12 ? 1.0 / kappa : double.PositiveInfinity;
    }

    /// <summary>
    /// Samples curvature comb points uniformly in parameter along <paramref name="curve"/>.
    /// Each point's <see cref="FilletCurvatureCombPoint.Normal"/> points outward away from the center
    /// of curvature (opposite the principal normal) with non-negative <see cref="FilletCurvatureCombPoint.Curvature"/>.
    /// </summary>
    public static FilletCurvatureCombPoint[] SampleCurveComb(
        BSplineCurveData curve,
        int sampleCount = 41,
        bool isParentExtension = false)
    {
        ArgumentNullException.ThrowIfNull(curve);

        int count = System.Math.Max(2, sampleCount);
        var samples = new FilletCurvatureCombPoint[count];

        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];
        double span = tMax - tMin;

        for (int i = 0; i < count; i++)
        {
            double frac = (double)i / (count - 1);
            double t = tMin + frac * span;
            BSplineBasis.EvaluateCurveRational(curve, t, out var p, out var d1, out var d2);

            double speedSq = d1.LengthSquared;
            if (speedSq <= 1e-18)
            {
                samples[i] = new FilletCurvatureCombPoint(p, Vec3.Zero, 0.0, isParentExtension);
                continue;
            }

            double invSpeed = 1.0 / System.Math.Sqrt(speedSq);
            Vec3 unitT = d1 * invSpeed;
            Vec3 kappaVec = d2.ProjectOntoPlane(unitT) / speedSq;
            double kappa = kappaVec.Length;
            Vec3 combNormal = kappa > 1e-12 ? (-kappaVec / kappa) : Vec3.Zero;

            samples[i] = new FilletCurvatureCombPoint(p, combNormal, kappa, isParentExtension);
        }

        return samples;
    }

    private static CurveFilletSolveResult SolveChamfer(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        Vec3 dep1,
        Vec3 dep2,
        int targetDegree)
    {
        var baseCurve = new BSplineCurveData
        {
            Degree = 1,
            Knots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            ControlPoints = new[] { side1.Position, side2.Position }
        };

        var finalCurve = targetDegree > 1
            ? BSplineBasis.ElevateSingleSpanCurveDegree(baseCurve, targetDegree)
            : baseCurve;

        var analysisParams = new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G0,
            Side2Continuity = ContinuityOrder.G0,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow
        };

        var metrics = CurveContinuityAnalyzer.Analyze(finalCurve, side1, side2, analysisParams);

        return new CurveFilletSolveResult
        {
            Curve = finalCurve,
            EffectiveDegree = finalCurve.Degree,
            Metrics = metrics,
            Side1DepartureTangent = dep1,
            Side2DepartureTangent = dep2,
            EffectiveFormFactor = 1.0,
            MeasuredCenterRadius = double.PositiveInfinity,
            CenterRadiusAchieved = true,
            ReachableMinCenterRadius = double.PositiveInfinity,
            ReachableMaxCenterRadius = double.PositiveInfinity
        };
    }

    /// <summary>
    /// Constructs a Class-A degree-5 non-rational single-span Bezier circular arc matching exact 3D G0
    /// endpoints and exact 3D G1 tangents while approximating the circular arc in the fillet plane
    /// to better than 1e-5 * R radial error (elevated losslessly if ExplicitControl requests degree > 5).
    /// </summary>
    private static CurveFilletSolveResult SolveG1Circular(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        Vec3 t1,
        Vec3 t2,
        Vec3 theoreticalCorner,
        Vec3 filletPlaneNormal,
        int targetDegree)
    {
        Vec3 p1 = side1.Position;
        Vec3 p2 = side2.Position;
        Vec3 d = p2 - p1;
        double chord3D = d.Length;

        Vec3[] cvs;
        if (chord3D <= 1e-9)
        {
            cvs = new[] { p1, p1, p1, p1, p1, p1 };
        }
        else
        {
            Vec3 nPlane = ResolveFilletPlaneNormal(p1, p2, t1, t2, filletPlaneNormal);

            // Turning angle and quadratic weight computed in the fillet plane.
            Vec3 t1Proj = t1.ProjectOntoPlane(nPlane).UnitizeOrDefault(t1);
            Vec3 t2Proj = t2.ProjectOntoPlane(nPlane).UnitizeOrDefault(t2);
            double cosTheta = System.Math.Clamp(Vec3.Dot(t1Proj, -t2Proj), -1.0, 1.0);
            double theta = System.Math.Clamp(System.Math.Acos(cosTheta), 1e-4, System.Math.PI - 1e-4);
            double w1 = System.Math.Clamp(
                System.Math.Sqrt(System.Math.Max(0.0, 0.5 * (1.0 + cosTheta))),
                MinCircularWeight,
                MaxCircularWeight);

            // Closest-point intersection Q along 3D tangent rays (p1 + a*t1, p2 + b*t2).
            double e = Vec3.Dot(t1, t2);
            double denom = 1.0 - e * e;
            Vec3 q;
            if (denom > 1e-8)
            {
                double dt1 = Vec3.Dot(d, t1);
                double dt2 = Vec3.Dot(d, t2);
                double a = (dt1 - e * dt2) / denom;
                double b = (e * dt1 - dt2) / denom;
                if (a > 1e-8 && b > 1e-8 && a < chord3D * 50.0 && b < chord3D * 50.0)
                    q = 0.5 * ((p1 + t1 * a) + (p2 + t2 * b));
                else
                    q = theoreticalCorner.IsFinite ? theoreticalCorner : 0.5 * (p1 + p2);
            }
            else
            {
                q = theoreticalCorner.IsFinite ? theoreticalCorner : 0.5 * (p1 + p2);
            }

            // Inward curvature normals perpendicular to exact 3D tangents and aligned with the fillet plane.
            Vec3 n1Proj = Vec3.Cross(nPlane, t1Proj).UnitizeOrDefault(d.ProjectOntoPlane(t1).UnitizeOrDefault(Vec3.ZAxis));
            if (Vec3.Dot(n1Proj, d) < 0.0)
                n1Proj = -n1Proj;
            Vec3 n1 = n1Proj.ProjectOntoPlane(t1).UnitizeOrDefault(d.ProjectOntoPlane(t1).UnitizeOrDefault(n1Proj));

            Vec3 n2Proj = Vec3.Cross(nPlane, t2Proj).UnitizeOrDefault((-d).ProjectOntoPlane(t2).UnitizeOrDefault(Vec3.ZAxis));
            if (Vec3.Dot(n2Proj, -d) < 0.0)
                n2Proj = -n2Proj;
            Vec3 n2 = n2Proj.ProjectOntoPlane(t2).UnitizeOrDefault((-d).ProjectOntoPlane(t2).UnitizeOrDefault(n2Proj));

            double effR = chord3D / System.Math.Max(2.0 * System.Math.Sin(0.5 * theta), 1e-4);
            double arcLen = effR * theta;

            // Quintic Hermite base CVs of an arc-length parameterized circular arc:
            // B0 = P1, B1 = P1 + (arcLen/5)*T1, B2 = 2*B1 - B0 + (arcLen^2 / (20*R))*N1, symmetric at end.
            Vec3 b0 = p1;
            Vec3 b5 = p2;
            Vec3 b1 = p1 + t1 * (arcLen * 0.2);
            Vec3 b4 = p2 + t2 * (arcLen * 0.2);

            double kStep = (arcLen * arcLen) / System.Math.Max(20.0 * effR, 1e-6);
            Vec3 b2 = b1 * 2.0 - b0 + n1 * kStep;
            Vec3 b3 = b4 * 2.0 - b5 + n2 * kStep;

            // Exact circular midpoint apex A = (M + w1*Q) / (1 + w1).
            // Shifting B2 and B3 equally by (32/20)*(A - C(0.5)) hits A exactly while preserving B0, B1, B4, B5 (exact G0/G1).
            Vec3 apex = (0.5 * (p1 + p2) + q * w1) / (1.0 + w1);
            Vec3 curMid = (b0 + b1 * 5.0 + b2 * 10.0 + b3 * 10.0 + b4 * 5.0 + b5) * (1.0 / 32.0);
            Vec3 delta = (apex - curMid) * 1.6;
            b2 += delta;
            b3 += delta;

            cvs = new[] { b0, b1, b2, b3, b4, b5 };
        }

        var baseCurve = new BSplineCurveData
        {
            Degree = 5,
            Knots = BSplineBasis.CreateClampedUniformKnots(5, 1),
            ControlPoints = cvs,
            Weights = null
        };

        var finalCurve = targetDegree > 5
            ? BSplineBasis.ElevateSingleSpanCurveDegree(baseCurve, targetDegree)
            : baseCurve;

        var analysisParams = new CurveBlendParameters
        {
            Side1Continuity = ContinuityOrder.G1,
            Side2Continuity = ContinuityOrder.G1,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow
        };

        var metrics = CurveContinuityAnalyzer.Analyze(finalCurve, side1, side2, analysisParams);
        double measuredCenterR = MeasureArcLengthMidpointRadius(finalCurve);

        return new CurveFilletSolveResult
        {
            Curve = finalCurve,
            EffectiveDegree = finalCurve.Degree,
            Metrics = metrics,
            Side1DepartureTangent = t1,
            Side2DepartureTangent = t2,
            EffectiveFormFactor = 1.0,
            MeasuredCenterRadius = measuredCenterR,
            CenterRadiusAchieved = true,
            ReachableMinCenterRadius = measuredCenterR,
            ReachableMaxCenterRadius = measuredCenterR
        };
    }

    private static CurveBlendParameters BuildBlendParameters(
        ContinuityOrder c1,
        ContinuityOrder c2,
        double formFactor)
    {
        double ff = SanitizeFormFactor(formFactor);
        if (c1 == c2 && c1 >= ContinuityOrder.G1)
        {
            return new CurveBlendParameters
            {
                Side1Continuity = c1,
                Side2Continuity = c2,
                Side1Alignment = CurveAlignMode.CurveFlow,
                Side2Alignment = CurveAlignMode.CurveFlow,
                BlendControl = CurveBlendControlMode.FormFactor,
                FormFactor = ff
            };
        }

        // Asymmetric continuities (G2+G1, G3+G1): map FormFactor monotonically onto locked Shape
        // so smaller FormFactor yields a sharper peak (smaller center radius) and larger FormFactor
        // yields a flatter peak (larger center radius), with ff == 1.0 mapping identically to Shape == 1.0.
        double shape = MapFormFactorToAsymmetricShape(ff);
        return new CurveBlendParameters
        {
            Side1Continuity = c1,
            Side2Continuity = c2,
            Side1Alignment = CurveAlignMode.CurveFlow,
            Side2Alignment = CurveAlignMode.CurveFlow,
            BlendControl = CurveBlendControlMode.Shape,
            LockShapeControls = true,
            Side1Shape = shape,
            Side2Shape = shape
        };
    }

    private static double MapFormFactorToAsymmetricShape(double ff)
    {
        if (ff <= 1.0)
            return 1.0 + 0.35 * (1.0 - ff) / (1.0 - CurveFilletParameters.MinFormFactor);

        return 1.0 / (1.0 + 1.0 * (ff - 1.0));
    }

    /// <summary>
    /// Solves for FormFactor in [0.1, 2.0] so the arc-length midpoint curvature radius matches
    /// <paramref name="targetCenterRadius"/> within relative error &lt; 1e-5 using coarse bracketing
    /// followed by Brent's root-finding method. Clamps cleanly when unreachable.
    /// </summary>
    private static double InvertFormFactorForCenterRadius(
        CurveEndpointConstraint side1,
        CurveEndpointConstraint side2,
        ContinuityOrder c1,
        ContinuityOrder c2,
        double targetCenterRadius,
        out bool achieved,
        out double reachableMinR,
        out double reachableMaxR)
    {
        double EvalRadius(double ff)
        {
            var res = CurveBlendSolver.Solve(side1, side2, BuildBlendParameters(c1, c2, ff));
            return MeasureArcLengthMidpointRadius(res.Curve);
        }

        ReadOnlySpan<double> grid = stackalloc double[]
        {
            0.1, 0.2, 0.35, 0.5, 0.65, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0
        };

        Span<double> radii = stackalloc double[grid.Length];
        reachableMinR = double.PositiveInfinity;
        reachableMaxR = 0.0;
        double ffAtMin = grid[0];
        double ffAtMax = grid[^1];

        for (int i = 0; i < grid.Length; i++)
        {
            double r = EvalRadius(grid[i]);
            radii[i] = r;
            if (double.IsFinite(r))
            {
                if (r < reachableMinR)
                {
                    reachableMinR = r;
                    ffAtMin = grid[i];
                }
                if (r > reachableMaxR)
                {
                    reachableMaxR = r;
                    ffAtMax = grid[i];
                }
            }
        }

        if (!double.IsFinite(reachableMinR) || reachableMaxR <= 0.0)
        {
            reachableMinR = double.PositiveInfinity;
            reachableMaxR = double.PositiveInfinity;
            achieved = false;
            return 1.0;
        }

        // Check for a sign-changing bracket across adjacent grid samples.
        for (int i = 0; i < grid.Length - 1; i++)
        {
            double r0 = radii[i];
            double r1 = radii[i + 1];
            if (!double.IsFinite(r0) || !double.IsFinite(r1))
                continue;

            double f0 = r0 - targetCenterRadius;
            double f1 = r1 - targetCenterRadius;

            if (System.Math.Abs(f0) <= BothModeInternalTol * targetCenterRadius)
            {
                achieved = true;
                return grid[i];
            }
            if (System.Math.Abs(f1) <= BothModeInternalTol * targetCenterRadius)
            {
                achieved = true;
                return grid[i + 1];
            }

            if ((f0 < 0.0 && f1 > 0.0) || (f0 > 0.0 && f1 < 0.0))
            {
                double rootFf = BrentRoot(
                    ff => EvalRadius(ff) - targetCenterRadius,
                    grid[i], f0,
                    grid[i + 1], f1,
                    BothModeInternalTol * targetCenterRadius,
                    out double residual);

                achieved = System.Math.Abs(residual) <= BothModeRelativeTol * targetCenterRadius;
                return rootFf;
            }
        }

        // Target lies outside the reachable [min, max] range: clamp to the nearest reachable extreme.
        achieved = false;
        double distMin = System.Math.Abs(targetCenterRadius - reachableMinR);
        double distMax = System.Math.Abs(targetCenterRadius - reachableMaxR);
        return distMin <= distMax ? ffAtMin : ffAtMax;
    }

    /// <summary>
    /// Safeguarded Brent-Dekker root finder on a sign-changing bracket [a, b].
    /// </summary>
    private static double BrentRoot(
        Func<double, double> f,
        double a, double fa,
        double b, double fb,
        double fTol,
        out double fBest)
    {
        double c = a;
        double fc = fa;
        double d = b - a;
        double e = d;

        for (int iter = 0; iter < 40; iter++)
        {
            if ((fb > 0.0 && fc > 0.0) || (fb < 0.0 && fc < 0.0))
            {
                c = a;
                fc = fa;
                d = b - a;
                e = d;
            }

            if (System.Math.Abs(fc) < System.Math.Abs(fb))
            {
                a = b; b = c; c = a;
                fa = fb; fb = fc; fc = fa;
            }

            double tol1 = 2.0 * 2.220446049250313e-16 * System.Math.Abs(b) + 1e-10;
            double xm = 0.5 * (c - b);

            if (System.Math.Abs(fb) <= fTol || System.Math.Abs(xm) <= tol1)
            {
                fBest = fb;
                return b;
            }

            if (System.Math.Abs(e) >= tol1 && System.Math.Abs(fa) > System.Math.Abs(fb))
            {
                double s = fb / fa;
                double p, q;
                if (System.Math.Abs(a - c) <= 1e-15)
                {
                    p = 2.0 * xm * s;
                    q = 1.0 - s;
                }
                else
                {
                    q = fa / fc;
                    double r = fb / fc;
                    p = s * (2.0 * xm * q * (q - r) - (b - a) * (r - 1.0));
                    q = (q - 1.0) * (r - 1.0) * (s - 1.0);
                }

                if (p > 0.0) q = -q;
                p = System.Math.Abs(p);

                double min1 = 3.0 * xm * q - System.Math.Abs(tol1 * q);
                double min2 = System.Math.Abs(e * q);
                if (2.0 * p < (min1 < min2 ? min1 : min2))
                {
                    e = d;
                    d = p / q;
                }
                else
                {
                    d = xm;
                    e = d;
                }
            }
            else
            {
                d = xm;
                e = d;
            }

            a = b;
            fa = fb;
            if (System.Math.Abs(d) > tol1)
                b += d;
            else
                b += xm >= 0.0 ? tol1 : -tol1;

            fb = f(b);
            if (!double.IsFinite(fb))
            {
                fBest = fa;
                return a;
            }
        }

        fBest = fb;
        return b;
    }

    private static CurveEndpointConstraint OrientConstraintTowardCorner(
        CurveEndpointConstraint side,
        Vec3 otherPosition,
        Vec3 theoreticalCorner,
        out Vec3 departureUnitTangent)
    {
        Vec3 chord = otherPosition - side.Position;
        Vec3 toCorner = theoreticalCorner.IsFinite && (theoreticalCorner - side.Position).LengthSquared > 1e-16
            ? (theoreticalCorner - side.Position)
            : chord;

        Vec3 rawTan = side.CurveTangent.IsFinite ? side.CurveTangent : Vec3.Zero;
        Vec3 fallbackDir = toCorner.UnitizeOrDefault(chord.UnitizeOrDefault(Vec3.XAxis));
        Vec3 unitRaw = rawTan.UnitizeOrDefault(fallbackDir);

        double desiredSign = Vec3.Dot(unitRaw, toCorner) < -1e-12 ? -1.0 : 1.0;
        if (side.FlipTangent)
            desiredSign = -desiredSign;

        departureUnitTangent = unitRaw * desiredSign;

        // CurveBlendSolver.ResolveEndpointTarget chooses sigma = Dot(tCrv, chord) < -1e-12 ? -1 : +1,
        // then negates sigma when FlipTangent is true. Choose FlipTangent so CurveBlendSolver reproduces desiredSign.
        double solverAutoSign = Vec3.Dot(unitRaw, chord) < -1e-12 ? -1.0 : 1.0;
        bool neededFlip = (solverAutoSign * desiredSign) < 0.0;

        if (neededFlip == side.FlipTangent && rawTan.LengthSquared > 1e-16)
            return side;

        return new CurveEndpointConstraint
        {
            Position = side.Position,
            CurveTangent = unitRaw,
            CurveCurvature = side.CurveCurvature,
            CurveCurvatureDerivPerp = side.CurveCurvatureDerivPerp,
            Surface = side.Surface,
            FlipTangent = neededFlip
        };
    }

    private static Vec3 ResolveFilletPlaneNormal(
        Vec3 p1,
        Vec3 p2,
        Vec3 t1,
        Vec3 t2,
        Vec3 requestedNormal)
    {
        if (requestedNormal.IsFinite && requestedNormal.TryUnitize(out var nReq))
            return nReq;

        if (Vec3.Cross(t1, -t2).TryUnitize(out var nTan, 1e-7))
            return nTan;

        if (Vec3.Cross(t1, p2 - p1).TryUnitize(out var nChord, 1e-7))
            return nChord;

        return Vec3.ZAxis;
    }

    private static double FindArcLengthMidpointParameter(BSplineCurveData curve, out double totalLength)
    {
        const int segments = 32;
        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];
        double dt = (tMax - tMin) / segments;

        Span<double> cumLen = stackalloc double[segments + 1];
        cumLen[0] = 0.0;

        for (int i = 0; i < segments; i++)
        {
            double a = tMin + i * dt;
            double b = (i == segments - 1) ? tMax : a + dt;
            cumLen[i + 1] = cumLen[i] + IntegrateArcLengthGauss3(curve, a, b);
        }

        totalLength = cumLen[segments];
        if (totalLength <= 1e-12)
            return 0.5 * (tMin + tMax);

        double halfLen = 0.5 * totalLength;

        // Locate segment bracketing halfLen.
        int seg = segments - 1;
        for (int i = 0; i < segments; i++)
        {
            if (cumLen[i + 1] >= halfLen)
            {
                seg = i;
                break;
            }
        }

        double segA = tMin + seg * dt;
        double segB = (seg == segments - 1) ? tMax : segA + dt;
        double segLen = cumLen[seg + 1] - cumLen[seg];
        double frac = segLen > 1e-15 ? (halfLen - cumLen[seg]) / segLen : 0.5;
        double t = segA + System.Math.Clamp(frac, 0.0, 1.0) * (segB - segA);

        // Newton-Raphson refinement inside [segA, segB].
        double tol = 1e-11 * totalLength;
        for (int iter = 0; iter < 8; iter++)
        {
            double s = cumLen[seg] + IntegrateArcLengthGauss3(curve, segA, t);
            double err = s - halfLen;
            if (System.Math.Abs(err) <= tol)
                break;

            BSplineBasis.EvaluateCurveRational(curve, t, out _, out var d1, out _);
            double speed = d1.Length;
            if (speed <= 1e-12)
                break;

            t = System.Math.Clamp(t - err / speed, segA, segB);
        }

        return t;
    }

    private static double IntegrateArcLengthGauss3(BSplineCurveData curve, double a, double b)
    {
        double half = 0.5 * (b - a);
        if (System.Math.Abs(half) <= 1e-15)
            return 0.0;

        double mid = 0.5 * (a + b);
        double sum = 0.0;
        for (int k = 0; k < 3; k++)
        {
            double tk = mid + half * Gauss3Nodes[k];
            BSplineBasis.EvaluateCurveRational(curve, tk, out _, out var d1, out _);
            sum += Gauss3Weights[k] * d1.Length;
        }

        return half * sum;
    }

    private static double SanitizeFormFactor(double ff)
    {
        if (!double.IsFinite(ff))
            return 1.0;

        return System.Math.Clamp(ff, CurveFilletParameters.MinFormFactor, CurveFilletParameters.MaxFormFactor);
    }
}
