using FreeformBlend.Core.Math;

namespace FreeformBlend.Core.Align;

/// <summary>
/// Projection / silhouette vector direction source shared by Curve Align (P1-C) and Surface Project Align (P1-A).
/// </summary>
public enum AlignVectorMode
{
    View = 0,
    X = 1,
    Y = 2,
    Z = 3,
    Picked = 4,
    Normal = 5
}

/// <summary>
/// Alignment strategy when aligning a curve endpoint to a target surface.
/// </summary>
public enum CurveSurfaceAlignMode
{
    /// <summary>Follow the target surface's U or V isoparametric differential frame.</summary>
    UV = 0,

    /// <summary>Intersect the surface tangent plane with the projection silhouette plane to preserve 2D view silhouette.</summary>
    Vector = 1
}

/// <summary>
/// Isoparametric direction selection for Curve-to-Surface UV alignment.
/// </summary>
public enum CurveSurfaceUvDirection
{
    Auto = 0,
    U = 1,
    V = 2
}

/// <summary>
/// Pure-C# projection vector specification resolved into a world unit direction in the Rhino layer.
/// </summary>
public readonly record struct AlignVectorSpec(
    AlignVectorMode Mode = AlignVectorMode.View,
    Vec3 CustomDirection = default,
    bool RespectCPlane = false,
    Vec3 SavedViewDirection = default);
