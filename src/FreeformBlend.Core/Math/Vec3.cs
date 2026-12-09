using System;

namespace FreeformBlend.Core.Math;

/// <summary>
/// Immutable 3D vector/point value type used by the Rhino-independent geometry kernel.
/// </summary>
public readonly record struct Vec3(double X, double Y, double Z)
{
    public static readonly Vec3 Zero = new(0.0, 0.0, 0.0);
    public static readonly Vec3 XAxis = new(1.0, 0.0, 0.0);
    public static readonly Vec3 YAxis = new(0.0, 1.0, 0.0);
    public static readonly Vec3 ZAxis = new(0.0, 0.0, 1.0);

    public double LengthSquared => X * X + Y * Y + Z * Z;
    public double Length => System.Math.Sqrt(LengthSquared);

    public static Vec3 operator +(Vec3 a, Vec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3 operator -(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3 operator -(Vec3 v) => new(-v.X, -v.Y, -v.Z);
    public static Vec3 operator *(Vec3 v, double s) => new(v.X * s, v.Y * s, v.Z * s);
    public static Vec3 operator *(double s, Vec3 v) => new(v.X * s, v.Y * s, v.Z * s);
    public static Vec3 operator /(Vec3 v, double s) => new(v.X / s, v.Y / s, v.Z / s);

    public static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    public static Vec3 Cross(Vec3 a, Vec3 b) => new(
        a.Y * b.Z - a.Z * b.Y,
        a.Z * b.X - a.X * b.Z,
        a.X * b.Y - a.Y * b.X);

    public static double Distance(Vec3 a, Vec3 b) => (a - b).Length;

    public static Vec3 Lerp(Vec3 a, Vec3 b, double t) => a + (b - a) * t;

    public bool TryUnitize(out Vec3 unit, double tolerance = 1e-12)
    {
        double len = Length;
        if (len <= tolerance || double.IsNaN(len) || double.IsInfinity(len))
        {
            unit = Zero;
            return false;
        }

        unit = this / len;
        return true;
    }

    public Vec3 UnitizeOrDefault(Vec3 fallback, double tolerance = 1e-12)
        => TryUnitize(out var u, tolerance) ? u : fallback;

    /// <summary>
    /// Projects this vector onto a plane defined by a unit normal vector.
    /// </summary>
    public Vec3 ProjectOntoPlane(Vec3 unitNormal) => this - unitNormal * Dot(this, unitNormal);

    /// <summary>
    /// Computes the unsigned angle in radians between two non-zero vectors using atan2(|a x b|, a . b)
    /// for full double-precision accuracy near 0 and pi.
    /// </summary>
    public static double AngleRadians(Vec3 a, Vec3 b)
    {
        if (!a.TryUnitize(out var ua) || !b.TryUnitize(out var ub))
            return 0.0;

        double crossLen = Cross(ua, ub).Length;
        double dot = Dot(ua, ub);
        return System.Math.Atan2(crossLen, dot);
    }

    public static double AngleDegrees(Vec3 a, Vec3 b) => AngleRadians(a, b) * (180.0 / System.Math.PI);

    public bool IsFinite =>
        !double.IsNaN(X) && !double.IsInfinity(X) &&
        !double.IsNaN(Y) && !double.IsInfinity(Y) &&
        !double.IsNaN(Z) && !double.IsInfinity(Z);
}
