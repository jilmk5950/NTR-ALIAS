using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Stretch;

/// <summary>
/// Parameter behavior during handle dragging, matching Autodesk Alias Curve Edit > Stretch.
/// First and last handles always stay locked to their parameters while dragging even in Floating mode.
/// </summary>
public enum CurveStretchParameterMode
{
    /// <summary>Handles stay fixed at their exact curve parameters while dragging (Alias default).</summary>
    Locked = 0,

    /// <summary>Interior handles slide along the curve to minimize deformation energy while dragging.</summary>
    Floating = 1
}

/// <summary>
/// Immutable state of a single control handle placed along the curve.
/// Supports per-handle persistent tangent locking (Option A).
/// </summary>
public sealed record CurveStretchHandle
{
    public int Id { get; init; }

    /// <summary>Normalized curve parameter in [0, 1].</summary>
    public double Parameter { get; init; }

    /// <summary>Target 3D position of the handle on the curve.</summary>
    public Vec3 Position { get; init; }

    /// <summary>When true, the curve's normalized first derivative dC/du is constrained to <see cref="TangentVector"/>.</summary>
    public bool TangentEnabled { get; init; }

    /// <summary>Target first derivative dC/du in normalized [0, 1] parameter space.</summary>
    public Vec3 TangentVector { get; init; }

    /// <summary>Reference tangent magnitude |dC/du| recorded when tangent control was enabled (for scale UI readout).</summary>
    public double BaseTangentLength { get; init; } = 1.0;

    public double TangentScale =>
        BaseTangentLength > 1e-12 && TangentVector.IsFinite
            ? TangentVector.Length / BaseTangentLength
            : 1.0;

    public bool NearlyEquals(CurveStretchHandle? other, double tol = 1e-8)
    {
        if (other is null)
            return false;

        return Id == other.Id &&
               System.Math.Abs(Parameter - other.Parameter) <= tol &&
               Vec3.Distance(Position, other.Position) <= tol &&
               TangentEnabled == other.TangentEnabled &&
               (!TangentEnabled ||
                (Vec3.Distance(TangentVector, other.TangentVector) <= tol &&
                 System.Math.Abs(BaseTangentLength - other.BaseTangentLength) <= tol));
    }
}

/// <summary>
/// Immutable interactive session snapshot stored in the in-session Undo/Redo stack.
/// Carries <see cref="CurrentCurve"/> so incremental edits, purple-triangle sliding, handle redistribution,
/// and Tangent Off preserve exact live geometry without rebounding to the session's original curve.
/// </summary>
public sealed record CurveStretchState
{
    public CurveStretchParameterMode ParameterMode { get; init; } = CurveStretchParameterMode.Locked;
    public int ActiveHandleIndex { get; init; }
    public IReadOnlyList<CurveStretchHandle> Handles { get; init; } = Array.Empty<CurveStretchHandle>();
    public int NextHandleId { get; init; } = 1;

    /// <summary>Current live curve geometry snapshot for incremental Alias-style editing.</summary>
    public BSplineCurveData? CurrentCurve { get; init; }

    public CurveStretchHandle? ActiveHandle =>
        ActiveHandleIndex >= 0 && ActiveHandleIndex < Handles.Count
            ? Handles[ActiveHandleIndex]
            : null;

    public bool NearlyEquals(CurveStretchState? other, double tol = 1e-8)
    {
        if (other is null)
            return false;
        if (ParameterMode != other.ParameterMode ||
            ActiveHandleIndex != other.ActiveHandleIndex ||
            Handles.Count != other.Handles.Count)
        {
            return false;
        }

        for (int i = 0; i < Handles.Count; i++)
        {
            if (!Handles[i].NearlyEquals(other.Handles[i], tol))
                return false;
        }

        if (CurrentCurve is null != other.CurrentCurve is null)
            return false;

        if (CurrentCurve is not null && other.CurrentCurve is not null)
        {
            if (CurrentCurve.Count != other.CurrentCurve.Count)
                return false;

            for (int i = 0; i < CurrentCurve.Count; i++)
            {
                if (Vec3.Distance(CurrentCurve.ControlPoints[i], other.CurrentCurve.ControlPoints[i]) > tol)
                    return false;
            }
        }

        return true;
    }
}

/// <summary>
/// Persisted user preferences and Control Options for FreeformCurveStretch.
/// </summary>
public sealed record CurveStretchPreferences
{
    public CurveStretchParameterMode ParameterMode { get; init; } = CurveStretchParameterMode.Locked;
    public bool KeepOriginals { get; init; } = false;
    public bool ShowControlPolygon { get; init; } = true;
    public bool ProxyDisplay { get; init; } = true;
    public bool ShowCurvatureComb { get; init; } = false;
    public double CombScale { get; init; } = 1.0;
    public int CombDensity { get; init; } = 48;
    public double DragSensitivity { get; init; } = 0.0;

    public static CurveStretchPreferences Default { get; } = new();
}

/// <summary>
/// Single curvature comb sample on the stretched curve.
/// <see cref="Normal"/> points outward (away from the center of curvature).
/// </summary>
public readonly record struct CurveStretchCombPoint(
    Vec3 Position,
    Vec3 Normal,
    double Curvature);

/// <summary>
/// Precomputed curve representation and exact fairing energy matrix built once per Stretch session.
/// </summary>
public sealed class CurveStretchPreparedCurve
{
    public required BSplineCurveData OriginalCurve { get; init; }
    public required double DomainMin { get; init; }
    public required double DomainMax { get; init; }
    public required double DomainSpan { get; init; }
    public required double ArcLength { get; init; }
    public required double CharacteristicLength { get; init; }
    /// <summary>Geometric bending+stretch energy matrix (E_2 + 0.01 E_1) used as the Floating parameter objective.</summary>
    public required double[,] EnergyMatrix { get; init; }
    public required double EnergyScale { get; init; }

    /// <summary>
    /// Unit-trace normalized derivative energy matrices E_k = int R^(k)(u) R^(k)(u)^T du for k = 1 .. Degree
    /// (index 0 unused). Used to assemble the order-adaptive shape energy E_{>= min(r, p)} that yields exact
    /// lowest-degree polynomial deformation (uniform CV acceleration, zero spurious curvature reversal).
    /// </summary>
    public required double[][,] OrderEnergyMatrices { get; init; }

    public int Degree => OriginalCurve.Degree;
    public int ControlPointCount => OriginalCurve.Count;
    public int Spans => OriginalCurve.Spans;

    /// <summary>Alias rule: minimum 2 handles, maximum equal to curve degree + 1.</summary>
    public int MaxHandles => System.Math.Max(2, OriginalCurve.Degree + 1);

    public double ToDomainParameter(double normalizedU) =>
        DomainMin + System.Math.Clamp(normalizedU, 0.0, 1.0) * DomainSpan;

    public double ToNormalizedParameter(double domainT) =>
        DomainSpan > 1e-14
            ? System.Math.Clamp((domainT - DomainMin) / DomainSpan, 0.0, 1.0)
            : 0.0;

    /// <summary>
    /// Evaluates the original curve at normalized parameter u in [0, 1], returning
    /// position and derivatives with respect to normalized u (dC/du, d2C/du2).
    /// </summary>
    public void EvaluateOriginal(double normalizedU, out Vec3 p, out Vec3 d1Norm, out Vec3 d2Norm)
    {
        double t = ToDomainParameter(normalizedU);
        BSplineBasis.EvaluateCurveRational(OriginalCurve, t, out p, out Vec3 d1, out Vec3 d2);
        d1Norm = d1 * DomainSpan;
        d2Norm = d2 * (DomainSpan * DomainSpan);
    }

    /// <summary>
    /// Evaluates an arbitrary curve sharing this prepared curve's knot vector at normalized u in [0, 1],
    /// returning position and normalized first derivative dC/du.
    /// </summary>
    public void EvaluateCurveNormalized(BSplineCurveData curve, double normalizedU, out Vec3 p, out Vec3 d1Norm)
    {
        double t = ToDomainParameter(normalizedU);
        BSplineBasis.EvaluateCurveRational(curve, t, out p, out Vec3 d1, out _);
        d1Norm = d1 * DomainSpan;
    }
}

/// <summary>
/// Result of solving a Curve Stretch state.
/// </summary>
public sealed class CurveStretchSolveResult
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public BSplineCurveData? Curve { get; init; }
    public double[] EffectiveParameters { get; init; } = Array.Empty<double>();
    public Vec3[] EvaluatedPositions { get; init; } = Array.Empty<Vec3>();
    public Vec3[] EvaluatedTangents { get; init; } = Array.Empty<Vec3>();
    public bool IsOverConstrained { get; init; }
    public int ConstraintCount { get; init; }
    public int ControlPointCount { get; init; }
    public double MaxPositionError { get; init; }
    public double MaxTangentAngleErrorDeg { get; init; }
    public double MaxCurveDeviation { get; init; }
    public double MaxCvDisplacement { get; init; }
    public bool WasModified { get; init; }
    public double DeformationEnergy { get; init; }
    public IReadOnlyList<CurveStretchCombPoint> CurvatureComb { get; init; } = Array.Empty<CurveStretchCombPoint>();
}
