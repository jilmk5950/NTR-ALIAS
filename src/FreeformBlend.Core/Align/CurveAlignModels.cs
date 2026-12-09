using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Identifies the geometric kind of master target in Curve Align.
/// </summary>
public enum CurveAlignMasterKind
{
    Curve = 0,
    SurfaceEdgeOrIsoparm = 1,
    SurfaceInterior = 2
}

/// <summary>
/// Immutable parameter record for Alias 2026-style Curve Align (Curve-to-Curve and Curve-to-Surface).
/// </summary>
public sealed record CurveAlignParameters
{
    public ContinuityOrder Continuity { get; init; } = ContinuityOrder.G2;
    public bool LockPositionCv { get; init; } = false;
    public bool FlipMasterDirection { get; init; } = false;

    // Structure / Explicit Control (default OFF matching Surface Align)
    public bool ExplicitControl { get; init; } = false;
    public int? ExplicitDegree { get; init; } = null;
    public int? ExplicitSpans { get; init; } = null;

    // Signed CV adjustment scales (dimensionless ratios matching Alias 2026 Curves)
    public double TangentScale { get; init; } = 1.0;
    public double CurvatureScale { get; init; } = 1.0;
    public double G3Scale { get; init; } = 1.0;
    public bool AutoScaleG2 { get; init; } = false;
    public bool AutoScaleG3 { get; init; } = false;

    // Interior CV blending & opposite-end preservation
    public bool Blending { get; init; } = false;
    public int ExtraCvs { get; init; } = 0;

    /// <summary>
    /// Blending falloff exponent control in [-1, +1]:
    /// 0.0 = linear falloff; > 0 = exponential decay inward; &lt; 0 = stronger retention inward.
    /// </summary>
    public double BlendFactor { get; init; } = 0.0;

    /// <summary>
    /// Continuity order to preserve on the opposite curve endpoint (-1 = free, 0 = G0, 1 = G1, 2 = G2, 3 = G3).
    /// </summary>
    public int OppositeEndLock { get; init; } = -1;

    // Master attachment parameters
    public double AttachPoint { get; init; } = 0.0;
    public double SurfaceAttachU { get; init; } = 0.5;
    public double SurfaceAttachV { get; init; } = 0.5;

    // Curve-to-Surface alignment mode & vector options
    public CurveSurfaceAlignMode SurfaceAlignMode { get; init; } = CurveSurfaceAlignMode.UV;
    public CurveSurfaceUvDirection SurfaceUvDirection { get; init; } = CurveSurfaceUvDirection.Auto;
    public AlignVectorSpec VectorSpec { get; init; } = new();

    // Output & diagnostics
    public AlignModifyMode ModifyMode { get; init; } = AlignModifyMode.InPlace;
    public AlignContinuityCheckType ContinuityCheck { get; init; } = AlignContinuityCheckType.ToolDefined;
    public bool MakeNonRational { get; init; } = false;

    public bool EffectiveAutoScaleG3 => AutoScaleG3;
    public bool EffectiveAutoScaleG2 => AutoScaleG2 && !AutoScaleG3;
}

/// <summary>
/// Positive 1.0x reference CV arm lengths (in model units, floored at 1e-4) from the canonical input curve.
/// </summary>
public readonly record struct CurveAlignBaseArmLengths(double Arm01, double Arm12, double Arm23);

/// <summary>
/// Endpoint differential target on the Master curve or surface at the active attach point.
/// </summary>
public sealed class CurveAlignMasterTarget
{
    public required CurveAlignMasterKind Kind { get; init; }
    public required Vec3 Position { get; init; }

    /// <summary>Unit tangent along the master curve/edge in the natural continuation direction.</summary>
    public Vec3 CurveTangent { get; init; } = Vec3.XAxis;

    /// <summary>Exact 3D curvature vector kappa of the master curve/edge.</summary>
    public Vec3 CurveCurvature { get; init; } = Vec3.Zero;

    /// <summary>Singularity-free 3D curvature derivative perpendicular to CurveTangent.</summary>
    public Vec3 CurveCurvatureDerivPerp { get; init; } = Vec3.Zero;

    /// <summary>Optional master surface differential frame with exact 3rd-order partials.</summary>
    public SurfaceDifferentialFrame? SurfaceFrame { get; init; }

    /// <summary>Optional resolved world-space unit projection vector when SurfaceAlignMode == Vector.</summary>
    public Vec3? ResolvedProjectionVector { get; init; }

    public bool HasSurface => SurfaceFrame is not null;
}

/// <summary>
/// Continuity diagnostics evaluated at the aligned curve endpoint (G0/G1/G2/G3).
/// </summary>
public sealed record CurveAlignDiagnostics
{
    public double PositionError { get; init; }
    public double TangentAngleDeg { get; init; }
    public double CurvatureAbsoluteError { get; init; }
    public double CurvatureRelativeError { get; init; }

    /// <summary>Autodesk Alias normalized dimensionless G2 metric: |k1 - k2| / (|k1| + |k2|) in [0, 1].</summary>
    public double CurvatureAliasError { get; init; }

    public double CurvatureRateError { get; init; }
    public Vec3 EvaluatedPosition { get; init; }
    public Vec3 MasterPosition { get; init; }
    public Vec3 ReferenceAxis { get; init; }
    public Vec3 SurfaceNormal { get; init; }
    public bool IsSurfaceTarget { get; init; }
}

/// <summary>
/// Output of <see cref="CurveAlignSolver.Solve"/>.
/// </summary>
public sealed class CurveAlignSolveResult
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public BSplineCurveData? Curve { get; init; }
    public CurveAlignDiagnostics? Diagnostics { get; init; }
    public CurveAlignBaseArmLengths BaseArmLengths { get; init; }
    public Vec3 ResolvedReferenceAxis { get; init; }
    public Vec3 ResolvedNormalAxis { get; init; }
    public int EffectiveDegree { get; init; }
    public int EffectiveSpans { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();
}
