using System;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.TrimConvert;

/// <summary>
/// 2D parameter coordinate in a surface's underlying (u, v) domain.
/// </summary>
public readonly record struct UvPoint(double U, double V)
{
    public static UvPoint operator +(UvPoint a, UvPoint b) => new(a.U + b.U, a.V + b.V);
    public static UvPoint operator -(UvPoint a, UvPoint b) => new(a.U - b.U, a.V - b.V);
    public static UvPoint operator *(UvPoint a, double s) => new(a.U * s, a.V * s);
}

/// <summary>
/// Boundary UV samples for a logical 4-sided trimmed region on an underlying surface.
/// Corner ordering satisfies:
/// - South[0] == West[0] (SW)
/// - South[nu - 1] == East[0] (SE)
/// - North[0] == West[nv - 1] (NW)
/// - North[nu - 1] == East[nv - 1] (NE)
/// </summary>
public sealed class TrimConvertBoundaryUv
{
    public required UvPoint[] South { get; init; }
    public required UvPoint[] North { get; init; }
    public required UvPoint[] West { get; init; }
    public required UvPoint[] East { get; init; }

    public int Nu => South.Length;
    public int Nv => West.Length;

    public void Validate()
    {
        if (South is null || North is null || West is null || East is null)
            throw new ArgumentException("All four boundary UV arrays must be non-null.");
        if (South.Length < 2 || North.Length != South.Length)
            throw new ArgumentException("South and North UV arrays must have equal length >= 2.");
        if (West.Length < 2 || East.Length != West.Length)
            throw new ArgumentException("West and East UV arrays must have equal length >= 2.");
    }
}

/// <summary>
/// Controls Class-A CV layout regularization and hull planarity during Trim Convert fitting.
/// </summary>
public enum TrimConvertHullMode
{
    /// <summary>Direct boundary-pinned approximation without interior hull regularization.</summary>
    Off = 0,

    /// <summary>Balanced Class-A CV spacing uniformity and gentle hull fairing with tight surface fidelity.</summary>
    Smooth = 1,

    /// <summary>Strong soft hull planarity and uniform CV layout via coupled normal-fidelity optimization.</summary>
    Planar = 2
}

/// <summary>
/// Immutable parameter model for standalone Alias 2026-style Trim Convert.
/// </summary>
public sealed record TrimConvertParameters
{
    public const int MinDegree = 1;
    public const int MaxDegree = 9;
    public const int MinSpans = 1;
    public const int MaxSpans = 20;

    public int UDegree { get; init; } = 3;
    public int VDegree { get; init; } = 3;
    public int USpans { get; init; } = 1;
    public int VSpans { get; init; } = 1;
    public bool SwitchUV { get; init; } = false;
    public TrimConvertHullMode HullMode { get; init; } = TrimConvertHullMode.Smooth;
    public bool KeepOriginals { get; init; } = false;
    public bool ShowControlPolygon { get; init; } = true;
    public bool ShowSurfaceDeviation { get; init; } = true;
    public bool ShowEdgeDeviations { get; init; } = true;
    public bool ShowUVDirection { get; init; } = true;

    public int EffectiveUDegree => System.Math.Clamp(UDegree, MinDegree, MaxDegree);
    public int EffectiveVDegree => System.Math.Clamp(VDegree, MinDegree, MaxDegree);
    public int EffectiveUSpans => System.Math.Clamp(USpans, MinSpans, MaxSpans);
    public int EffectiveVSpans => System.Math.Clamp(VSpans, MinSpans, MaxSpans);

    public static TrimConvertParameters Default { get; } = new();
}

/// <summary>
/// Result of fitting a clean untrimmed strictly non-rational 4-sided B-Spline surface.
/// </summary>
public sealed record TrimConvertFitResult(
    BSplineSurfaceData Surface,
    double GridMaxDeviation,
    int UDegree,
    int USpans,
    int VDegree,
    int VSpans);
