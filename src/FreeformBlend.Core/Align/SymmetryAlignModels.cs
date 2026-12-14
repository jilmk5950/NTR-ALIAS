using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Selects the reference plane source used by Symmetry Align.
/// </summary>
public enum SymmetryPlaneSource
{
    /// <summary>World XZ plane (Y = 0), standard automotive centerline.</summary>
    WorldXZ = 0,

    /// <summary>World YZ plane (X = 0).</summary>
    WorldYZ = 1,

    /// <summary>World XY plane (Z = 0).</summary>
    WorldXY = 2,

    /// <summary>Active viewport construction plane.</summary>
    CPlane = 3,

    /// <summary>User-picked planar surface or 3-point custom plane.</summary>
    PickedPlane = 4
}

/// <summary>
/// Immutable plane specification for symmetry alignment with exact orthogonal projection and mirror helpers.
/// </summary>
public readonly record struct SymmetryPlaneSpec(Vec3 Origin, Vec3 Normal, Vec3 XAxis, Vec3 YAxis)
{
    public static SymmetryPlaneSpec WorldXZ => new(Vec3.Zero, Vec3.YAxis, Vec3.XAxis, Vec3.ZAxis);
    public static SymmetryPlaneSpec WorldYZ => new(Vec3.Zero, Vec3.XAxis, Vec3.YAxis, Vec3.ZAxis);
    public static SymmetryPlaneSpec WorldXY => new(Vec3.Zero, Vec3.ZAxis, Vec3.XAxis, Vec3.YAxis);

    /// <summary>Returns the unitized plane normal (defaulting to +Y if degenerate).</summary>
    public Vec3 UnitNormal() => Normal.UnitizeOrDefault(Vec3.YAxis);

    /// <summary>Returns the signed perpendicular distance from the plane along <see cref="UnitNormal"/>.</summary>
    public double SignedDistance(Vec3 p) => Vec3.Dot(p - Origin, UnitNormal());

    /// <summary>Orthogonally projects a 3D point onto the symmetry plane.</summary>
    public Vec3 ProjectPoint(Vec3 p)
    {
        Vec3 n = UnitNormal();
        return p - n * Vec3.Dot(p - Origin, n);
    }

    /// <summary>Reflects a 3D point across the symmetry plane.</summary>
    public Vec3 MirrorPoint(Vec3 p)
    {
        Vec3 n = UnitNormal();
        return p - n * (2.0 * Vec3.Dot(p - Origin, n));
    }

    /// <summary>Reflects a free 3D vector across the symmetry plane.</summary>
    public Vec3 MirrorVector(Vec3 v)
    {
        Vec3 n = UnitNormal();
        return v - n * (2.0 * Vec3.Dot(v, n));
    }
}

/// <summary>
/// Immutable parameter record for Alias-style Symmetry Plane Alignment (Surface and Curve).
/// </summary>
public sealed record SymmetryAlignParameters
{
    public SymmetryPlaneSource PlaneSource { get; init; } = SymmetryPlaneSource.WorldXZ;
    public SymmetryPlaneSpec CustomPlane { get; init; } = SymmetryPlaneSpec.WorldXZ;

    // Continuity & position row controls
    public ContinuityOrder Continuity { get; init; } = ContinuityOrder.G2;
    public bool ProjectForPosition { get; init; } = true;
    public bool LockPositionRow { get; init; } = false;

    // Structure / Explicit Control
    public bool ExplicitControl { get; init; } = false;
    public int? ExplicitUDegree { get; init; } = null;
    public int? ExplicitVDegree { get; init; } = null;
    public int? ExplicitUSpans { get; init; } = null;
    public int? ExplicitVSpans { get; init; } = null;
    public double FairingWeight { get; init; } = 0.0;

    // Blending & opposite edge preservation
    public bool Blending { get; init; } = false;
    public int ExtraCvRows { get; init; } = 0;
    public double BlendFactor { get; init; } = 0.0;
    public int OppositeEdgeLock { get; init; } = -1;

    // Signed Plan A CV scales (Start/End along surface edge; Start used for curve)
    public bool AlignStartEndTogether { get; init; } = true;
    public double StartTangentScale { get; init; } = 1.0;
    public double EndTangentScale { get; init; } = 1.0;
    public double StartCurvatureScale { get; init; } = 1.0;
    public double EndCurvatureScale { get; init; } = 1.0;
    public double StartG3Scale { get; init; } = 1.0;
    public double EndG3Scale { get; init; } = 1.0;
    public bool AutoScaleG2 { get; init; } = false;
    public bool AutoScaleG3 { get; init; } = false;

    // Output & diagnostics
    public bool MakeNonRational { get; init; } = false;
    public AlignModifyMode ModifyMode { get; init; } = AlignModifyMode.InPlace;
    public AlignContinuityCheckType ContinuityCheck { get; init; } = AlignContinuityCheckType.ToolDefined;

    public double EffectiveEndTangentScale => AlignStartEndTogether ? StartTangentScale : EndTangentScale;
    public double EffectiveEndCurvatureScale => AlignStartEndTogether ? StartCurvatureScale : EndCurvatureScale;
    public double EffectiveEndG3Scale => AlignStartEndTogether ? StartG3Scale : EndG3Scale;

    public bool EffectiveAutoScaleG3 => AutoScaleG3;
    public bool EffectiveAutoScaleG2 => AutoScaleG2 && !AutoScaleG3;
}

/// <summary>
/// Output of <see cref="SymmetryAlignSolver.SolveSurface"/>.
/// </summary>
public sealed class SymmetrySurfaceSolveResult
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public BSplineSurfaceData? Surface { get; init; }
    public BSplineSurfaceData? MirroredSurface { get; init; }
    public AlignDiagnosticsResult? Diagnostics { get; init; }
    public AlignBaseArmLengths BaseArmLengths { get; init; }
    public Vec3 OrientedPlaneNormal { get; init; }
    public int EffectiveAlongDegree { get; init; }
    public int EffectiveAlongSpans { get; init; }
    public int EffectiveCrossDegree { get; init; }
    public int EffectiveCrossSpans { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();
}

/// <summary>
/// Output of <see cref="SymmetryAlignSolver.SolveCurve"/>.
/// </summary>
public sealed class SymmetryCurveSolveResult
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public BSplineCurveData? Curve { get; init; }
    public BSplineCurveData? MirroredCurve { get; init; }
    public CurveAlignDiagnostics? Diagnostics { get; init; }
    public CurveAlignBaseArmLengths BaseArmLengths { get; init; }
    public Vec3 OrientedPlaneNormal { get; init; }
    public int EffectiveDegree { get; init; }
    public int EffectiveSpans { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();
}
