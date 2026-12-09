using System;
using System.Collections.Generic;
using FreeformBlend.Core.Models;
using Rhino.Collections;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Classification of the 1D curve-like input entity anchoring one side of a Freeform Curve Blend.
/// </summary>
public enum CurveAnchorKind
{
    FreeCurve = 0,
    NaturalSurfaceEdge = 1,
    TrimmedEdgeOrCos = 2,
    SurfaceIsoparm = 3
}

/// <summary>
/// Persistent reference to one side's input curve, surface edge, curve-on-surface, or surface isoparm,
/// storing curve and isoparm locations as normalized [0, 1] domain fractions for history stability.
/// </summary>
public readonly record struct CurveAnchorRef
{
    public CurveAnchorRef()
    {
    }

    public CurveAnchorKind Kind { get; init; } = CurveAnchorKind.FreeCurve;
    public Guid ObjectId { get; init; } = Guid.Empty;
    public int EdgeIndex { get; init; } = -1;
    public int FaceIndex { get; init; } = -1;

    /// <summary>
    /// RhinoCommon Surface.IsoCurve direction for SurfaceIsoparm anchors:
    /// 0 = U-curve (constant V from domain 1), 1 = V-curve (constant U from domain 0).
    /// </summary>
    public int IsoDirection { get; init; } = 0;

    /// <summary>Normalized [0, 1] domain fraction of the constant cross-parameter for SurfaceIsoparm anchors.</summary>
    public double IsoParam { get; init; } = 0.5;

    /// <summary>Normalized [0, 1] domain fraction of the blend point along the anchor curve.</summary>
    public double CurveParamT { get; init; } = 0.5;

    /// <summary>When true, reverses the resolved departure tangent by 180 degrees.</summary>
    public bool FlipTangent { get; init; } = false;

    public bool HasSurface => Kind != CurveAnchorKind.FreeCurve;

    public bool SupportsRebuild =>
        Kind == CurveAnchorKind.TrimmedEdgeOrCos || Kind == CurveAnchorKind.SurfaceIsoparm;

    public bool IsValid => ObjectId != Guid.Empty;

    public static CurveAnchorRef ForFreeCurve(
        Guid objectId,
        double curveParamT = 0.5,
        bool flipTangent = false) => new()
    {
        Kind = CurveAnchorKind.FreeCurve,
        ObjectId = objectId,
        EdgeIndex = -1,
        FaceIndex = -1,
        IsoDirection = 0,
        IsoParam = 0.5,
        CurveParamT = System.Math.Clamp(double.IsFinite(curveParamT) ? curveParamT : 0.5, 0.0, 1.0),
        FlipTangent = flipTangent
    };

    public static CurveAnchorRef ForSurfaceEdge(
        Guid objectId,
        int edgeIndex,
        int faceIndex,
        bool isTrimmedOrCos,
        double curveParamT = 0.5,
        bool flipTangent = false) => new()
    {
        Kind = isTrimmedOrCos ? CurveAnchorKind.TrimmedEdgeOrCos : CurveAnchorKind.NaturalSurfaceEdge,
        ObjectId = objectId,
        EdgeIndex = edgeIndex,
        FaceIndex = faceIndex,
        IsoDirection = 0,
        IsoParam = 0.5,
        CurveParamT = System.Math.Clamp(double.IsFinite(curveParamT) ? curveParamT : 0.5, 0.0, 1.0),
        FlipTangent = flipTangent
    };

    public static CurveAnchorRef ForSurfaceIsoparm(
        Guid objectId,
        int faceIndex,
        int isoDirection,
        double isoParam,
        double curveParamT = 0.5,
        bool flipTangent = false) => new()
    {
        Kind = CurveAnchorKind.SurfaceIsoparm,
        ObjectId = objectId,
        EdgeIndex = -1,
        FaceIndex = faceIndex,
        IsoDirection = isoDirection == 1 ? 1 : 0,
        IsoParam = System.Math.Clamp(double.IsFinite(isoParam) ? isoParam : 0.5, 0.0, 1.0),
        CurveParamT = System.Math.Clamp(double.IsFinite(curveParamT) ? curveParamT : 0.5, 0.0, 1.0),
        FlipTangent = flipTangent
    };
}

/// <summary>
/// Persistent model of an Alias-style Freeform Curve Blend feature, serialized into Rhino
/// ObjectAttributes.UserDictionary for Query Edit and BlendHistoryManager auto-updates across .3dm sessions.
/// </summary>
public sealed class CurveBlendDefinition
{
    public const string DictionaryKey = "FreeformCurveBlend.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>
    /// Runtime object ID of the committed RhinoObject that owns this definition.
    /// Prevents copied/mirrored/pasted duplicates (which receive new IDs) from remaining bound
    /// to original parent geometry during BlendHistoryManager updates.
    /// </summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    public CurveAnchorRef Side1Anchor { get; set; } = new();
    public CurveAnchorRef Side2Anchor { get; set; } = new();

    public CurveBlendParameters Parameters { get; set; } = new();

    public bool CreateMetadata { get; set; } = true;
    public bool CreateHistory { get; set; } = true;
    public bool ShowControlPolygon { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;

    public bool SupportsRebuild => Side1Anchor.SupportsRebuild || Side2Anchor.SupportsRebuild;

    public bool ReferencesObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        return Side1Anchor.ObjectId == objectId || Side2Anchor.ObjectId == objectId;
    }

    public bool ReferencesAny(IReadOnlyCollection<Guid> objectIds)
    {
        if (objectIds.Count == 0)
            return false;

        return (Side1Anchor.ObjectId != Guid.Empty && objectIds.Contains(Side1Anchor.ObjectId))
            || (Side2Anchor.ObjectId != Guid.Empty && objectIds.Contains(Side2Anchor.ObjectId));
    }

    public CurveBlendDefinition Clone() => new()
    {
        OwnerObjectId = OwnerObjectId,
        Side1Anchor = Side1Anchor,
        Side2Anchor = Side2Anchor,
        Parameters = Parameters with { },
        CreateMetadata = CreateMetadata,
        CreateHistory = CreateHistory,
        ShowControlPolygon = ShowControlPolygon,
        UsesNativeHistory = UsesNativeHistory
    };

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);

        d.Set("OwnerObjectId", OwnerObjectId);

        WriteAnchor(d, "Side1", Side1Anchor);
        WriteAnchor(d, "Side2", Side2Anchor);

        var p = Parameters;
        d.Set("Side1Continuity", (int)p.Side1Continuity);
        d.Set("Side2Continuity", (int)p.Side2Continuity);
        d.Set("Side1Alignment", (int)p.Side1Alignment);
        d.Set("Side2Alignment", (int)p.Side2Alignment);
        d.Set("Planar", p.Planar);
        d.Set("ClosestPoint", p.ClosestPoint);
        d.Set("BlendControl", (int)p.BlendControl);
        d.Set("FormFactor", p.FormFactor);
        d.Set("LockShapeControls", p.LockShapeControls);
        d.Set("Side1Shape", p.Side1Shape);
        d.Set("Side2Shape", p.Side2Shape);
        d.Set("Rebuild", p.Rebuild);

        d.Set("CreateMetadata", CreateMetadata);
        d.Set("CreateHistory", CreateHistory);
        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("UsesNativeHistory", UsesNativeHistory);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out CurveBlendDefinition? definition)
    {
        definition = null;
        if (d is null || !d.ContainsKey("Side1ObjectId") || !d.ContainsKey("Side2ObjectId"))
            return false;

        var side1 = ReadAnchor(d, "Side1");
        var side2 = ReadAnchor(d, "Side2");
        if (!side1.IsValid || !side2.IsValid)
            return false;

        definition = new CurveBlendDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            Side1Anchor = side1,
            Side2Anchor = side2,
            CreateMetadata = d.GetBool("CreateMetadata", true),
            CreateHistory = d.GetBool("CreateHistory", true),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            Parameters = new CurveBlendParameters
            {
                Side1Continuity = (ContinuityOrder)System.Math.Clamp(d.GetInteger("Side1Continuity", (int)ContinuityOrder.G2), 0, 3),
                Side2Continuity = (ContinuityOrder)System.Math.Clamp(d.GetInteger("Side2Continuity", (int)ContinuityOrder.G2), 0, 3),
                Side1Alignment = (CurveAlignMode)System.Math.Clamp(d.GetInteger("Side1Alignment", (int)CurveAlignMode.CurveFlow), 0, 3),
                Side2Alignment = (CurveAlignMode)System.Math.Clamp(d.GetInteger("Side2Alignment", (int)CurveAlignMode.CurveFlow), 0, 3),
                Planar = d.GetBool("Planar", false),
                ClosestPoint = d.GetBool("ClosestPoint", false),
                BlendControl = (CurveBlendControlMode)System.Math.Clamp(d.GetInteger("BlendControl", (int)CurveBlendControlMode.Shape), 0, 1),
                FormFactor = ClampFinite(d.GetDouble("FormFactor", 1.0), 0.1, 2.0, 1.0),
                LockShapeControls = d.GetBool("LockShapeControls", true),
                Side1Shape = ClampFinite(d.GetDouble("Side1Shape", 1.0), 0.05, 5.0, 1.0),
                Side2Shape = ClampFinite(d.GetDouble("Side2Shape", 1.0), 0.05, 5.0, 1.0),
                Rebuild = d.GetBool("Rebuild", false)
            }
        };

        return true;
    }

    public void WriteToAttributes(ObjectAttributes attributes)
    {
        ArgumentNullException.ThrowIfNull(attributes);
        attributes.UserDictionary.Set(DictionaryKey, ToDictionary());
    }

    public static bool RemoveFromAttributes(ObjectAttributes attributes)
    {
        ArgumentNullException.ThrowIfNull(attributes);
        return attributes.UserDictionary.Remove(DictionaryKey);
    }

    public static bool TryReadFromObject(RhinoObject? obj, out CurveBlendDefinition? definition)
    {
        definition = null;
        if (obj is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetDictionary(DictionaryKey, out var subDict))
            return false;

        return TryFromDictionary(subDict, out definition);
    }

    private static void WriteAnchor(ArchivableDictionary d, string prefix, CurveAnchorRef anchor)
    {
        d.Set($"{prefix}Kind", (int)anchor.Kind);
        d.Set($"{prefix}ObjectId", anchor.ObjectId);
        d.Set($"{prefix}EdgeIndex", anchor.EdgeIndex);
        d.Set($"{prefix}FaceIndex", anchor.FaceIndex);
        d.Set($"{prefix}IsoDirection", anchor.IsoDirection == 1 ? 1 : 0);
        d.Set($"{prefix}IsoParam", ClampFinite(anchor.IsoParam, 0.0, 1.0, 0.5));
        d.Set($"{prefix}CurveParamT", ClampFinite(anchor.CurveParamT, 0.0, 1.0, 0.5));
        d.Set($"{prefix}FlipTangent", anchor.FlipTangent);
    }

    private static CurveAnchorRef ReadAnchor(ArchivableDictionary d, string prefix)
    {
        return new CurveAnchorRef
        {
            Kind = (CurveAnchorKind)System.Math.Clamp(d.GetInteger($"{prefix}Kind", (int)CurveAnchorKind.FreeCurve), 0, 3),
            ObjectId = d.GetGuid($"{prefix}ObjectId", Guid.Empty),
            EdgeIndex = d.GetInteger($"{prefix}EdgeIndex", -1),
            FaceIndex = d.GetInteger($"{prefix}FaceIndex", -1),
            IsoDirection = d.GetInteger($"{prefix}IsoDirection", 0) == 1 ? 1 : 0,
            IsoParam = ClampFinite(d.GetDouble($"{prefix}IsoParam", 0.5), 0.0, 1.0, 0.5),
            CurveParamT = ClampFinite(d.GetDouble($"{prefix}CurveParamT", 0.5), 0.0, 1.0, 0.5),
            FlipTangent = d.GetBool($"{prefix}FlipTangent", false)
        };
    }

    private static double ClampFinite(double value, double min, double max, double fallback)
    {
        if (!double.IsFinite(value))
            return System.Math.Clamp(fallback, min, max);
        return System.Math.Clamp(value, min, max);
    }
}
