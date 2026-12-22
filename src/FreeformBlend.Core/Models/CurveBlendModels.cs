using System;
using FreeformBlend.Core.Math;

namespace FreeformBlend.Core.Models;

/// <summary>
/// Pure-C# representation of a clamped B-Spline / single-span Bezier 3D curve.
/// Follows Piegl &amp; Tiller "The NURBS Book" knot vector convention (length = Count + Degree + 1).
/// </summary>
public sealed class BSplineCurveData
{
    public required int Degree { get; init; }
    public required double[] Knots { get; init; }
    public required Vec3[] ControlPoints { get; init; }

    /// <summary>
    /// Optional positive rational weights matching <see cref="ControlPoints"/>.
    /// Null represents a non-rational B-Spline curve (all weights equal to 1.0).
    /// </summary>
    public double[]? Weights { get; init; }

    public bool IsRational => Weights != null;
    public int Count => ControlPoints.Length;
    public int Spans => CountDistinctSpans(Knots, Degree, Count);
    public bool IsSingleSpan => Spans == 1;

    private static int CountDistinctSpans(double[]? knots, int degree, int count)
    {
        if (knots is null || knots.Length < count + degree + 1 || count <= degree)
            return System.Math.Max(1, count - degree);

        int spans = 0;
        for (int i = degree; i < count; i++)
        {
            if (knots[i + 1] - knots[i] > 1e-12)
                spans++;
        }
        return System.Math.Max(1, spans);
    }
}

/// <summary>
/// Departure alignment mode at one endpoint of an Alias-style Freeform Curve Blend.
/// </summary>
public enum CurveAlignMode
{
    CurveFlow = 0,
    Perpendicular = 1,
    SurfaceFlow = 2,
    Connect = 3
}

/// <summary>
/// Blend hull-control mode for Freeform Curve Blend.
/// FormFactor is available only for symmetric continuities (G1-G1, G2-G2, G3-G3).
/// </summary>
public enum CurveBlendControlMode
{
    FormFactor = 0,
    Shape = 1
}

/// <summary>
/// Pure-C# differential frame of a parent surface at a single curve blend point.
/// Stores orthonormal tangent/normal frame, crossing isoparm 3D differential frame,
/// second fundamental form, and optional exact partial derivatives up to 3rd order
/// (no Rhino geometry closures).
/// </summary>
public sealed class SurfaceDifferentialFrame
{
    /// <summary>Oriented unit surface normal N.</summary>
    public required Vec3 SurfaceNormal { get; init; }

    /// <summary>Unit curve/edge tangent e1 in the surface tangent plane.</summary>
    public required Vec3 EdgeTangent { get; init; }

    /// <summary>Unit outward perpendicular tangent e2 in the surface tangent plane.</summary>
    public required Vec3 OutwardCrossTangent { get; init; }

    /// <summary>Unit crossing isoparm tangent minimizing |t_iso . t_edge|, oriented outward.</summary>
    public Vec3 IsoDirection { get; init; } = Vec3.Zero;

    /// <summary>Exact 3D curvature vector of the crossing isoparm curve.</summary>
    public Vec3 IsoCurvature { get; init; } = Vec3.Zero;

    /// <summary>Singularity-free 3D curvature derivative perpendicular to IsoDirection.</summary>
    public Vec3 IsoCurvatureDerivPerp { get; init; } = Vec3.Zero;

    /// <summary>Second fundamental form component along (EdgeTangent, EdgeTangent).</summary>
    public double KappaEE { get; init; }

    /// <summary>Second fundamental form cross component along (EdgeTangent, OutwardCrossTangent).</summary>
    public double KappaEC { get; init; }

    /// <summary>Second fundamental form component along (OutwardCrossTangent, OutwardCrossTangent).</summary>
    public double KappaCC { get; init; }

    /// <summary>Fallback directional normal-curvature rate along OutwardCrossTangent when 3rd partials are absent.</summary>
    public double FallbackCrossCurvatureRate { get; init; }

    /// <summary>True when exact surface partial derivatives up to 3rd order are populated.</summary>
    public bool HasThirdOrderPartials { get; init; }

    public Vec3 Su { get; init; } = Vec3.Zero;
    public Vec3 Sv { get; init; } = Vec3.Zero;
    public Vec3 Suu { get; init; } = Vec3.Zero;
    public Vec3 Suv { get; init; } = Vec3.Zero;
    public Vec3 Svv { get; init; } = Vec3.Zero;
    public Vec3 Suuu { get; init; } = Vec3.Zero;
    public Vec3 Suuv { get; init; } = Vec3.Zero;
    public Vec3 Suvv { get; init; } = Vec3.Zero;
    public Vec3 Svvv { get; init; } = Vec3.Zero;

    /// <summary>
    /// Constructs a complete SurfaceDifferentialFrame directly from exact surface partial derivatives
    /// up to 3rd order (e.g., RhinoCommon Surface.Evaluate(u, v, 3, ...) or analytical fixtures).
    /// </summary>
    public static SurfaceDifferentialFrame FromPartials(
        Vec3 su,
        Vec3 sv,
        Vec3 suu,
        Vec3 suv,
        Vec3 svv,
        Vec3 suuu,
        Vec3 suuv,
        Vec3 suvv,
        Vec3 svvv,
        Vec3 edgeTangent,
        Vec3 outwardCrossTangent,
        Vec3? orientedNormal = null,
        Vec3 isoDirection = default,
        Vec3 isoCurvature = default,
        Vec3 isoCurvatureDerivPerp = default)
    {
        su = Sanitize(su);
        sv = Sanitize(sv);
        suu = Sanitize(suu);
        suv = Sanitize(suv);
        svv = Sanitize(svv);
        suuu = Sanitize(suuu);
        suuv = Sanitize(suuv);
        suvv = Sanitize(suvv);
        svvv = Sanitize(svvv);

        Vec3 normal = Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis);
        if (orientedNormal.HasValue && orientedNormal.Value.IsFinite &&
            orientedNormal.Value.TryUnitize(out var orientN) &&
            Vec3.Dot(normal, orientN) < 0.0)
        {
            normal = -normal;
        }

        Vec3 fallbackE1 = su.ProjectOntoPlane(normal).UnitizeOrDefault(
            sv.ProjectOntoPlane(normal).UnitizeOrDefault(Vec3.XAxis));
        Vec3 e1 = Sanitize(edgeTangent).ProjectOntoPlane(normal).UnitizeOrDefault(fallbackE1);

        Vec3 rawOutward = Sanitize(outwardCrossTangent).ProjectOntoPlane(normal);
        Vec3 e2Fallback = Vec3.Cross(normal, e1).UnitizeOrDefault(Vec3.YAxis);
        if (rawOutward.LengthSquared > 1e-18 && Vec3.Dot(e2Fallback, rawOutward) < 0.0)
            e2Fallback = -e2Fallback;

        Vec3 e2 = rawOutward.ProjectOntoPlane(e1).UnitizeOrDefault(e2Fallback);
        if (rawOutward.LengthSquared > 1e-18 && Vec3.Dot(e2, rawOutward) < 0.0)
            e2 = -e2;

        // Compute exact 2nd fundamental form in (e1, e2) orthonormal basis from partials.
        double kEE = 0.0, kEC = 0.0, kCC = 0.0;
        double e = Vec3.Dot(su, su);
        double f = Vec3.Dot(su, sv);
        double g = Vec3.Dot(sv, sv);
        double detI = e * g - f * f;
        bool validMetric = detI > 1e-18 && double.IsFinite(detI);

        if (validMetric)
        {
            double l = Vec3.Dot(suu, normal);
            double m = Vec3.Dot(suv, normal);
            double nII = Vec3.Dot(svv, normal);

            SolveParametricVelocity(e, f, g, detI, su, sv, e1, out double a1, out double b1);
            SolveParametricVelocity(e, f, g, detI, su, sv, e2, out double a2, out double b2);

            kEE = l * a1 * a1 + 2.0 * m * a1 * b1 + nII * b1 * b1;
            kEC = l * a1 * a2 + m * (a1 * b2 + b1 * a2) + nII * b1 * b2;
            kCC = l * a2 * a2 + 2.0 * m * a2 * b2 + nII * b2 * b2;
        }

        // Derive crossing isoparm differential frame automatically if not explicitly supplied.
        Vec3 resolvedIsoDir = Sanitize(isoDirection);
        Vec3 resolvedIsoCurv = Sanitize(isoCurvature);
        Vec3 resolvedIsoDeriv = Sanitize(isoCurvatureDerivPerp);
        if (!resolvedIsoDir.TryUnitize(out resolvedIsoDir))
        {
            bool hasU = su.TryUnitize(out var uHat);
            bool hasV = sv.TryUnitize(out var vHat);
            bool chooseU = hasU && (!hasV || System.Math.Abs(Vec3.Dot(uHat, e1)) <= System.Math.Abs(Vec3.Dot(vHat, e1)));
            if (chooseU)
            {
                double sign = Vec3.Dot(uHat, e2) < 0.0 ? -1.0 : 1.0;
                CurveEndpointConstraint.ComputeCurveDifferential(
                    su * sign, suu, suuu * sign,
                    out resolvedIsoDir, out resolvedIsoCurv, out resolvedIsoDeriv);
            }
            else if (hasV)
            {
                double sign = Vec3.Dot(vHat, e2) < 0.0 ? -1.0 : 1.0;
                CurveEndpointConstraint.ComputeCurveDifferential(
                    sv * sign, svv, svvv * sign,
                    out resolvedIsoDir, out resolvedIsoCurv, out resolvedIsoDeriv);
            }
            else
            {
                resolvedIsoDir = e2;
                resolvedIsoCurv = normal * kCC;
                resolvedIsoDeriv = Vec3.Zero;
            }
        }
        else
        {
            resolvedIsoCurv = resolvedIsoCurv.ProjectOntoPlane(resolvedIsoDir);
            resolvedIsoDeriv = resolvedIsoDeriv.ProjectOntoPlane(resolvedIsoDir);
        }

        var frame = new SurfaceDifferentialFrame
        {
            SurfaceNormal = normal,
            EdgeTangent = e1,
            OutwardCrossTangent = e2,
            IsoDirection = resolvedIsoDir,
            IsoCurvature = resolvedIsoCurv,
            IsoCurvatureDerivPerp = resolvedIsoDeriv,
            KappaEE = double.IsFinite(kEE) ? kEE : 0.0,
            KappaEC = double.IsFinite(kEC) ? kEC : 0.0,
            KappaCC = double.IsFinite(kCC) ? kCC : 0.0,
            HasThirdOrderPartials = validMetric,
            Su = su,
            Sv = sv,
            Suu = suu,
            Suv = suv,
            Svv = svv,
            Suuu = suuu,
            Suuv = suuv,
            Suvv = suvv,
            Svvv = svvv
        };

        return new SurfaceDifferentialFrame
        {
            SurfaceNormal = frame.SurfaceNormal,
            EdgeTangent = frame.EdgeTangent,
            OutwardCrossTangent = frame.OutwardCrossTangent,
            IsoDirection = frame.IsoDirection,
            IsoCurvature = frame.IsoCurvature,
            IsoCurvatureDerivPerp = frame.IsoCurvatureDerivPerp,
            KappaEE = frame.KappaEE,
            KappaEC = frame.KappaEC,
            KappaCC = frame.KappaCC,
            FallbackCrossCurvatureRate = frame.NormalCurvatureRateAlong(e2),
            HasThirdOrderPartials = frame.HasThirdOrderPartials,
            Su = frame.Su,
            Sv = frame.Sv,
            Suu = frame.Suu,
            Suv = frame.Suv,
            Svv = frame.Svv,
            Suuu = frame.Suuu,
            Suuv = frame.Suuv,
            Suvv = frame.Suvv,
            Svvv = frame.Svvv
        };
    }

    /// <summary>
    /// Evaluates exact surface normal curvature kappa_n(T) along a tangent direction T in T_P S.
    /// </summary>
    public double NormalCurvatureAlong(Vec3 tangentDir)
    {
        Vec3 n = Sanitize(SurfaceNormal).UnitizeOrDefault(Vec3.ZAxis);
        if (!Sanitize(tangentDir).ProjectOntoPlane(n).TryUnitize(out var tHat))
            return double.IsFinite(KappaCC) ? KappaCC : 0.0;

        if (HasThirdOrderPartials && TrySolveMetric(out double e, out double f, out double g, out double detI))
        {
            SolveParametricVelocity(e, f, g, detI, Su, Sv, tHat, out double a, out double b);
            Vec3 q2 = Suu * (a * a) + Suv * (2.0 * a * b) + Svv * (b * b);
            double kn = Vec3.Dot(q2, n);
            return double.IsFinite(kn) ? kn : 0.0;
        }

        Vec3 e1 = Sanitize(EdgeTangent).ProjectOntoPlane(n).UnitizeOrDefault(Vec3.XAxis);
        Vec3 e2 = Sanitize(OutwardCrossTangent).ProjectOntoPlane(n).ProjectOntoPlane(e1)
            .UnitizeOrDefault(Vec3.Cross(n, e1).UnitizeOrDefault(Vec3.YAxis));

        double d1 = Vec3.Dot(tHat, e1);
        double d2 = Vec3.Dot(tHat, e2);
        double lenSq = d1 * d1 + d2 * d2;
        if (lenSq < 1e-12)
            return double.IsFinite(KappaCC) ? KappaCC : 0.0;

        double res = (KappaEE * d1 * d1 + 2.0 * KappaEC * d1 * d2 + KappaCC * d2 * d2) / lenSq;
        return double.IsFinite(res) ? res : 0.0;
    }

    /// <summary>
    /// Evaluates the exact directional 3rd-order normal curvature rate d(kappa_n)/ds along a geodesic
    /// (zero geodesic curvature, kappa_g = 0) departing in tangentDir on the parent surface.
    /// Moving outward along +T yields lim_{eps->0+} (kappa_n(P) - kappa_n(P - eps*T)) / eps.
    /// </summary>
    public double NormalCurvatureRateAlong(Vec3 tangentDir)
    {
        return EvaluateNormalThirdDerivative(tangentDir, Vec3.Zero);
    }

    /// <summary>
    /// Evaluates exact gamma'''(0) . N for any arc-length parameterized curve gamma(s) lying on this
    /// surface with unit tangent tangentDir and 3D curvature vector curvatureVector.
    /// - When curvatureVector is Vec3.Zero (or purely along N), computes the geodesic rate d(kappa_n)/ds.
    /// - When curvatureVector is a planar section Meusnier curvature vector kappa_Pi, computes the exact
    ///   surface normal third derivative along the planar intersection curve (Pi intersect S).
    /// </summary>
    public double EvaluateNormalThirdDerivative(Vec3 tangentDir, Vec3 curvatureVector)
    {
        Vec3 n = Sanitize(SurfaceNormal).UnitizeOrDefault(Vec3.ZAxis);
        if (!Sanitize(tangentDir).ProjectOntoPlane(n).TryUnitize(out var tHat))
            return 0.0;

        if (!HasThirdOrderPartials || !TrySolveMetric(out double e, out double f, out double g, out double detI))
        {
            if (!double.IsFinite(FallbackCrossCurvatureRate))
                return 0.0;
            Vec3 e2 = Sanitize(OutwardCrossTangent).ProjectOntoPlane(n).UnitizeOrDefault(tHat);
            return FallbackCrossCurvatureRate * Vec3.Dot(tHat, e2);
        }

        // Parametric velocity (a, b) = (u', v') such that a*Su + b*Sv = tHat.
        SolveParametricVelocity(e, f, g, detI, Su, Sv, tHat, out double a, out double b);

        // Intrinsic acceleration Q2 = a^2 Suu + 2ab Suv + b^2 Svv.
        Vec3 q2 = Suu * (a * a) + Suv * (2.0 * a * b) + Svv * (b * b);

        // Parametric acceleration (u'', v'') solving u''*Su + v''*Sv = Proj_TS(kappa - Q2).
        Vec3 residual = Sanitize(curvatureVector) - q2;
        SolveParametricVelocity(e, f, g, detI, Su, Sv, residual, out double u2, out double v2);

        // 3rd-order intrinsic derivative Q3 = a^3 Suuu + 3 a^2 b Suuv + 3 a b^2 Suvv + b^3 Svvv.
        Vec3 q3 = Suuu * (a * a * a)
                + Suuv * (3.0 * a * a * b)
                + Suvv * (3.0 * a * b * b)
                + Svvv * (b * b * b);

        double l = Vec3.Dot(Suu, n);
        double m = Vec3.Dot(Suv, n);
        double nII = Vec3.Dot(Svv, n);

        double result = Vec3.Dot(q3, n) + 3.0 * (l * a * u2 + m * (a * v2 + b * u2) + nII * b * v2);
        return double.IsFinite(result) ? result : 0.0;
    }

    private bool TrySolveMetric(out double e, out double f, out double g, out double detI)
    {
        e = Vec3.Dot(Su, Su);
        f = Vec3.Dot(Su, Sv);
        g = Vec3.Dot(Sv, Sv);
        detI = e * g - f * f;
        return detI > 1e-18 && double.IsFinite(detI);
    }

    private static void SolveParametricVelocity(
        double e, double f, double g, double detI,
        Vec3 su, Vec3 sv, Vec3 vec,
        out double a, out double b)
    {
        double ru = Vec3.Dot(vec, su);
        double rv = Vec3.Dot(vec, sv);
        double invDet = 1.0 / detI;
        a = (g * ru - f * rv) * invDet;
        b = (e * rv - f * ru) * invDet;
    }

    private static Vec3 Sanitize(Vec3 v) => v.IsFinite ? v : Vec3.Zero;
}

/// <summary>
/// Endpoint differential constraint for one side of a Freeform Curve Blend, cleanly separating
/// 3D curve differential data from optional parent-surface differential data.
/// </summary>
public sealed class CurveEndpointConstraint
{
    public required Vec3 Position { get; init; }

    /// <summary>Unit tangent along the input curve in the +t direction.</summary>
    public required Vec3 CurveTangent { get; init; }

    /// <summary>3D curvature vector kappa = ((C' x C'') x C') / ||C'||^4 of the input curve.</summary>
    public Vec3 CurveCurvature { get; init; } = Vec3.Zero;

    /// <summary>
    /// Singularity-free 3D curvature derivative perpendicular to CurveTangent:
    /// ((C''' - 3*(C'.C'')/||C'||^2 * C'') / ||C'||^3)_perp.
    /// Captures both curvature rate (kappa' * n) and torsion (kappa * tau * b) even at inflection points.
    /// </summary>
    public Vec3 CurveCurvatureDerivPerp { get; init; } = Vec3.Zero;

    /// <summary>Optional parent surface differential frame (null for standalone 3D curves).</summary>
    public SurfaceDifferentialFrame? Surface { get; init; }

    /// <summary>When true, reverses the resolved departure tangent by 180 degrees.</summary>
    public bool FlipTangent { get; init; } = false;

    public bool HasSurface => Surface is not null;

    /// <summary>
    /// Computes unit tangent, 3D curvature vector, and singularity-free 3D curvature derivative
    /// perpendicular to the tangent from raw parametric derivatives (C', C'', C''').
    /// </summary>
    public static void ComputeCurveDifferential(
        Vec3 d1,
        Vec3 d2,
        Vec3 d3,
        out Vec3 unitTangent,
        out Vec3 curvature,
        out Vec3 curvatureDerivPerp)
    {
        if (!d1.IsFinite || !d1.TryUnitize(out unitTangent))
        {
            unitTangent = Vec3.Zero;
            curvature = Vec3.Zero;
            curvatureDerivPerp = Vec3.Zero;
            return;
        }

        double v = d1.Length;
        double v2 = v * v;
        if (v <= 1e-12 || !double.IsFinite(v2))
        {
            curvature = Vec3.Zero;
            curvatureDerivPerp = Vec3.Zero;
            return;
        }

        Vec3 safeD2 = d2.IsFinite ? d2 : Vec3.Zero;
        Vec3 safeD3 = d3.IsFinite ? d3 : Vec3.Zero;

        Vec3 d2Perp = safeD2.ProjectOntoPlane(unitTangent);
        curvature = d2Perp / v2;
        if (!curvature.IsFinite)
            curvature = Vec3.Zero;

        double d1DotD2 = Vec3.Dot(d1, safeD2);
        Vec3 rawG3 = (safeD3 - safeD2 * (3.0 * d1DotD2 / v2)) / (v2 * v);
        curvatureDerivPerp = rawG3.ProjectOntoPlane(unitTangent);
        if (!curvatureDerivPerp.IsFinite)
            curvatureDerivPerp = Vec3.Zero;
    }

    /// <summary>
    /// Convenience factory constructing a CurveEndpointConstraint directly from raw curve evaluation (P, C', C'', C''').
    /// </summary>
    public static CurveEndpointConstraint FromCurveDerivatives(
        Vec3 position,
        Vec3 d1,
        Vec3 d2,
        Vec3 d3,
        SurfaceDifferentialFrame? surface = null,
        bool flipTangent = false)
    {
        ComputeCurveDifferential(d1, d2, d3, out var tan, out var curv, out var derivPerp);
        return new CurveEndpointConstraint
        {
            Position = position,
            CurveTangent = tan,
            CurveCurvature = curv,
            CurveCurvatureDerivPerp = derivPerp,
            Surface = surface,
            FlipTangent = flipTangent
        };
    }
}

/// <summary>
/// Parameter model for Alias-style Freeform Curve Blend.
/// </summary>
public sealed record CurveBlendParameters
{
    public ContinuityOrder Side1Continuity { get; init; } = ContinuityOrder.G2;
    public ContinuityOrder Side2Continuity { get; init; } = ContinuityOrder.G2;

    public CurveAlignMode Side1Alignment { get; init; } = CurveAlignMode.CurveFlow;
    public CurveAlignMode Side2Alignment { get; init; } = CurveAlignMode.CurveFlow;

    public bool Planar { get; init; } = false;
    public bool ClosestPoint { get; init; } = false;

    public CurveBlendControlMode BlendControl { get; init; } = CurveBlendControlMode.Shape;
    public double FormFactor { get; init; } = 1.0;

    /// <summary>
    /// Asymmetric Side 1 vs Side 2 boundary hull-weight ratio in [0.20, 5.00] (1.0 = symmetric).
    /// </summary>
    public double LeadRatio { get; init; } = 1.0;

    public bool LockShapeControls { get; init; } = true;
    public double Side1Shape { get; init; } = 1.0;
    public double Side2Shape { get; init; } = 1.0;

    public bool Rebuild { get; init; } = false;

    /// <summary>
    /// Form Factor is available only for symmetric continuity orders >= G1 (G1-G1, G2-G2, G3-G3).
    /// </summary>
    public bool IsFormFactorAvailable =>
        Side1Continuity == Side2Continuity && Side1Continuity >= ContinuityOrder.G1;

    /// <summary>
    /// Effective blend control mode after enforcing the symmetric FormFactor availability rule.
    /// </summary>
    public CurveBlendControlMode EffectiveBlendControl =>
        IsFormFactorAvailable ? BlendControl : CurveBlendControlMode.Shape;

    /// <summary>
    /// Exact single-span Bezier degree d = max(1, k1 + k2 + 1).
    /// </summary>
    public int EffectiveDegree =>
        System.Math.Max(1, (int)Side1Continuity + (int)Side2Continuity + 1);
}

/// <summary>
/// 1D endpoint continuity diagnostics at one end of a Freeform Curve Blend.
/// </summary>
public sealed record CurveSideContinuityMetrics
{
    public double PositionError { get; init; }
    public double TangentAngleDeg { get; init; }
    public double CurvatureAbsoluteError { get; init; }
    public double CurvatureRelativeError { get; init; }

    /// <summary>Autodesk Alias normalized dimensionless G2 metric in [0, 1].</summary>
    public double CurvatureAliasError { get; init; }

    public double CurvatureRateError { get; init; }
    public bool IsSurfaceBound { get; init; }
}

/// <summary>
/// Combined endpoint continuity and planarity diagnostics for a solved Freeform Curve Blend.
/// </summary>
public sealed record CurveContinuityMetrics
{
    public required CurveSideContinuityMetrics Side1 { get; init; }
    public required CurveSideContinuityMetrics Side2 { get; init; }
    public double MaxPlanarityDeviation { get; init; }
}

/// <summary>
/// Complete result returned by CurveBlendSolver.Solve.
/// </summary>
public sealed class CurveBlendSolveResult
{
    public required BSplineCurveData Curve { get; init; }
    public required int EffectiveDegree { get; init; }
    public required CurveBlendControlMode EffectiveBlendControl { get; init; }
    public required Vec3 Side1DepartureTangent { get; init; }
    public required Vec3 Side2DepartureTangent { get; init; }
    public required CurveContinuityMetrics Metrics { get; init; }

    /// <summary>
    /// True when Planar mode encountered a grazing plane/surface normal angle (|N . e_Pi| &lt; 0.15)
    /// and applied the sign-preserving Meusnier denominator clamp to prevent curvature spikes.
    /// </summary>
    public bool PlanarGrazingWarning { get; init; }

    /// <summary>Unit normal of the target plane Pi when Planar == true; null otherwise.</summary>
    public Vec3? PlanarNormal { get; init; }
}
