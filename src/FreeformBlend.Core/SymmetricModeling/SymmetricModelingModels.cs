using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.SymmetricModeling;

/// <summary>
/// Selects how the symmetry plane is defined for <c>FreeformSymmetricModeling</c>.
/// </summary>
public enum SymmetricPlaneMode
{
    /// <summary>World XZ plane (Y = 0), standard automotive centerline.</summary>
    WorldXZ = 0,

    /// <summary>World YZ plane (X = 0).</summary>
    WorldYZ = 1,

    /// <summary>World XY plane (Z = 0).</summary>
    WorldXY = 2,

    /// <summary>Active viewport construction plane.</summary>
    CPlane = 3,

    /// <summary>Symmetry axis defined by 2 points perpendicular to the active CPlane (Rhino Mirror style).</summary>
    TwoPoints = 4,

    /// <summary>Arbitrary 3D symmetry plane defined by 3 non-collinear points.</summary>
    ThreePoints = 5,

    /// <summary>Existing planar surface or Brep face in the Rhino document (live-tracked).</summary>
    PickedPlane = 6
}

/// <summary>
/// Parameter direction along which a NURBS surface is made symmetric.
/// </summary>
public enum SymmetryAxisDirection
{
    /// <summary>Automatically detect whether U or V straddles the symmetry plane.</summary>
    Auto = 0,

    /// <summary>Symmetrize along U (index i pairs with UCount - 1 - i).</summary>
    U = 1,

    /// <summary>Symmetrize along V (index j pairs with VCount - 1 - j).</summary>
    V = 2
}

/// <summary>
/// Selects which side of the curve or surface acts as the master (driver) side during initial symmetrization
/// and as the tie-breaker if both sides are modified simultaneously.
/// </summary>
public enum SymmetryMasterSide
{
    /// <summary>Low-index half: 0 .. floor(N / 2) - 1.</summary>
    Start = 0,

    /// <summary>High-index half: ceil(N / 2) .. N - 1.</summary>
    End = 1
}

/// <summary>
/// Immutable parameter record for Alias-style Symmetric Modeling with Rhino custom plane definition.
/// </summary>
public sealed record SymmetricModelingParameters
{
    public SymmetricPlaneMode PlaneMode { get; init; } = SymmetricPlaneMode.WorldXZ;
    public SymmetryPlaneSpec CustomPlane { get; init; } = SymmetryPlaneSpec.WorldXZ;

    /// <summary>Optional 2-point symmetry axis endpoints stored for viewport axis visualization.</summary>
    public bool HasAxisPoints { get; init; }
    public Vec3 AxisPoint1 { get; init; } = Vec3.Zero;
    public Vec3 AxisPoint2 { get; init; } = Vec3.XAxis;

    public SymmetryAxisDirection SurfaceAxis { get; init; } = SymmetryAxisDirection.Auto;
    public SymmetryMasterSide MasterSide { get; init; } = SymmetryMasterSide.Start;

    /// <summary>
    /// When true (default for non-PickedPlane modes), rigid whole-object Move/Rotate/UniformScale
    /// transforms the object's symmetry plane along with the geometry (Alias-style unique object plane).
    /// </summary>
    public bool PlaneFollowsObject { get; init; } = true;
}

/// <summary>
/// Output of <see cref="SymmetricModelingSolver"/> for a NURBS curve.
/// </summary>
public sealed class SymmetricCurveSolveResult
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public BSplineCurveData? Curve { get; init; }
    public double MaxCvDeviation { get; init; }
    public bool IsAlreadySymmetric { get; init; }
    public bool KnotsModified { get; init; }
    public bool PlaneTransformedByRigidMove { get; init; }
    public SymmetryPlaneSpec ResolvedPlane { get; init; } = SymmetryPlaneSpec.WorldXZ;
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();
}

/// <summary>
/// Output of <see cref="SymmetricModelingSolver"/> for a NURBS surface.
/// </summary>
public sealed class SymmetricSurfaceSolveResult
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public BSplineSurfaceData? Surface { get; init; }
    public SymmetryAxisDirection ResolvedAxis { get; init; } = SymmetryAxisDirection.U;
    public double MaxCvDeviation { get; init; }
    public bool IsAlreadySymmetric { get; init; }
    public bool KnotsModified { get; init; }
    public bool PlaneTransformedByRigidMove { get; init; }
    public SymmetryPlaneSpec ResolvedPlane { get; init; } = SymmetryPlaneSpec.WorldXZ;
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();
}
