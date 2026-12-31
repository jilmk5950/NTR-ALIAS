using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino;
using Rhino.Collections;
using Rhino.DocObjects;
using Rhino.FileIO;
using Rhino.Geometry;
using Rhino.Runtime;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Reference to one surface edge (EdgeIndex >= 0), Curve-on-Surface (EdgeIndex == -1 with SupportObjectId &amp; SupportFaceIndex),
/// parametric ShortPath COS (with Start/End normalized UVs), or standalone free curve participating in a boundary.
/// </summary>
public readonly record struct BoundarySegmentRef(
    Guid ObjectId,
    int EdgeIndex,
    int FaceIndex,
    Guid SupportObjectId = default,
    int SupportFaceIndex = -1,
    double ShortPathStartU = double.NaN,
    double ShortPathStartV = double.NaN,
    double ShortPathEndU = double.NaN,
    double ShortPathEndV = double.NaN,
    double ShortPathMidAlong = double.NaN,
    double ShortPathMidAcross = double.NaN)
{
    public bool HasSupportSurface => EdgeIndex >= 0 || (SupportObjectId != Guid.Empty && SupportFaceIndex >= 0);
    public bool IsCurveOnSurface => EdgeIndex < 0 && SupportObjectId != Guid.Empty && SupportFaceIndex >= 0;
    public bool IsShortPathCos =>
        IsCurveOnSurface &&
        ObjectId == SupportObjectId &&
        double.IsFinite(ShortPathStartU) &&
        double.IsFinite(ShortPathStartV) &&
        double.IsFinite(ShortPathEndU) &&
        double.IsFinite(ShortPathEndV);
    public bool HasShortPathMid =>
        IsShortPathCos &&
        double.IsFinite(ShortPathMidAlong) &&
        double.IsFinite(ShortPathMidAcross) &&
        (System.Math.Abs(ShortPathMidAlong) > 1e-6 || System.Math.Abs(ShortPathMidAcross) > 1e-6);
    public bool IsRegularCos => IsCurveOnSurface && !IsShortPathCos;
    public bool HasCosWarpEndpoints =>
        IsRegularCos &&
        double.IsFinite(ShortPathStartU) &&
        double.IsFinite(ShortPathStartV) &&
        double.IsFinite(ShortPathEndU) &&
        double.IsFinite(ShortPathEndV);
    public bool HasCosWarpMid =>
        IsRegularCos &&
        double.IsFinite(ShortPathMidAlong) &&
        double.IsFinite(ShortPathMidAcross) &&
        (System.Math.Abs(ShortPathMidAlong) > 1e-6 || System.Math.Abs(ShortPathMidAcross) > 1e-6);
    public bool HasCosWarp => HasCosWarpEndpoints || HasCosWarpMid;
    public bool IsDraggableCos => IsShortPathCos || IsRegularCos;
}

/// <summary>
/// Immutable snapshot of a single-face parent Brep captured immediately before FreeformBlend auto-trimmed it,
/// enabling non-destructive Query Edit dragging back into trimmed-away regions, re-trimming, or restoring the untrimmed face.
/// </summary>
public sealed class PreTrimParentSnapshot
{
    public required Guid ParentObjectId { get; init; }
    public required Brep PreTrimBrep { get; init; }
    public int PostTrimEdgeCount { get; init; }
    public Point3d PostTrimBBoxMin { get; init; }
    public Point3d PostTrimBBoxMax { get; init; }

    public static PreTrimParentSnapshot? Create(Guid parentId, Brep preTrimBrep, Brep postTrimBrep)
    {
        if (parentId == Guid.Empty || preTrimBrep is not { Faces.Count: 1 } || postTrimBrep is not { Faces.Count: 1 })
            return null;

        Brep? dupPre = preTrimBrep.Faces[0].DuplicateFace(duplicateMeshes: false) ?? preTrimBrep.DuplicateBrep();
        if (dupPre is null || dupPre.Faces.Count != 1)
        {
            dupPre?.Dispose();
            return null;
        }

        BoundingBox postBox = postTrimBrep.GetBoundingBox(true);
        if (!postBox.IsValid)
        {
            dupPre.Dispose();
            return null;
        }

        return new PreTrimParentSnapshot
        {
            ParentObjectId = parentId,
            PreTrimBrep = dupPre,
            PostTrimEdgeCount = postTrimBrep.Edges.Count,
            PostTrimBBoxMin = postBox.Min,
            PostTrimBBoxMax = postBox.Max
        };
    }

    public bool MatchesCurrentParent(Brep? currentParentBrep, double tol)
        => MatchesCurrentParent(currentParentBrep, tol, out _);

    public bool MatchesCurrentParent(Brep? currentParentBrep, double tol, out string? mismatchReason)
    {
        mismatchReason = null;
        if (PreTrimBrep is not { Faces.Count: 1 })
        {
            mismatchReason = "Stored pre-trim snapshot has invalid face count.";
            return false;
        }

        if (currentParentBrep is not { Faces.Count: 1 })
        {
            mismatchReason = $"Current parent has {(currentParentBrep is null ? "no geometry" : $"{currentParentBrep.Faces.Count} faces")}.";
            return false;
        }

        if (currentParentBrep.Edges.Count != PostTrimEdgeCount)
        {
            mismatchReason = $"Edge count changed ({PostTrimEdgeCount} -> {currentParentBrep.Edges.Count}).";
            return false;
        }

        BoundingBox curBox = currentParentBrep.GetBoundingBox(true);
        if (!curBox.IsValid || !PostTrimBBoxMin.IsValid || !PostTrimBBoxMax.IsValid)
        {
            mismatchReason = "Bounding box invalid.";
            return false;
        }

        double boxTol = System.Math.Max(tol * 50.0, 0.1);
        double dMin = curBox.Min.DistanceTo(PostTrimBBoxMin);
        double dMax = curBox.Max.DistanceTo(PostTrimBBoxMax);
        if (dMin > boxTol || dMax > boxTol)
        {
            mismatchReason = $"Bounding box moved (min={dMin:F3}, max={dMax:F3}, tol={boxTol:F3}).";
            return false;
        }

        return true;
    }

    public PreTrimParentSnapshot Clone()
    {
        return new PreTrimParentSnapshot
        {
            ParentObjectId = ParentObjectId,
            PreTrimBrep = PreTrimBrep.DuplicateBrep(),
            PostTrimEdgeCount = PostTrimEdgeCount,
            PostTrimBBoxMin = PostTrimBBoxMin,
            PostTrimBBoxMax = PostTrimBBoxMax
        };
    }
}

/// <summary>
/// Persistent model of a Freeform Blend feature, serialized into Rhino ObjectAttributes.UserDictionary
/// for permanent Query Edit and BlendHistoryManager auto-updates across .3dm sessions.
/// Supports both single edges and multi-segment continuous chains on either side.
/// </summary>
public sealed class BlendDefinition
{
    public const string DictionaryKey = "FreeformBlend.Definition.v1";
    public const int HistoryVersion = 3;

    /// <summary>
    /// Runtime object ID of the committed RhinoObject that owns this definition.
    /// Used by BlendHistoryManager so copied, mirrored, or pasted duplicates (which receive new IDs)
    /// do not remain bound to the original parent surfaces and teleport during parent edits.
    /// </summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>Shared identifier binding all sibling single-face Brep objects in a Multiple Surfaces group.</summary>
    public Guid GroupFeatureId { get; set; } = Guid.Empty;

    /// <summary>0-based patch index of this object within its feature group.</summary>
    public int MemberIndex { get; set; } = 0;

    /// <summary>Ordered Rhino object IDs of all sibling Breps belonging to this feature group.</summary>
    public List<Guid> MemberObjectIds { get; set; } = new();

    /// <summary>Rhino document group index containing sibling Breps when count &gt; 1, or -1 if ungrouped.</summary>
    public int RhinoGroupIndex { get; set; } = -1;

    public List<BoundarySegmentRef> Side1Segments { get; set; } = new();
    public List<BoundarySegmentRef> Side2Segments { get; set; } = new();

    // Convenience accessors for the primary (first) segment on each side.
    public Guid Side1ObjectId
    {
        get => Side1Segments.Count > 0 ? Side1Segments[0].ObjectId : Guid.Empty;
        set
        {
            if (Side1Segments.Count == 0) Side1Segments.Add(new BoundarySegmentRef(value, -1, -1));
            else Side1Segments[0] = Side1Segments[0] with { ObjectId = value };
        }
    }

    public int Side1EdgeIndex
    {
        get => Side1Segments.Count > 0 ? Side1Segments[0].EdgeIndex : -1;
        set
        {
            if (Side1Segments.Count == 0) Side1Segments.Add(new BoundarySegmentRef(Guid.Empty, value, -1));
            else Side1Segments[0] = Side1Segments[0] with { EdgeIndex = value };
        }
    }

    public int Side1FaceIndex
    {
        get => Side1Segments.Count > 0 ? Side1Segments[0].FaceIndex : -1;
        set
        {
            if (Side1Segments.Count == 0) Side1Segments.Add(new BoundarySegmentRef(Guid.Empty, -1, value));
            else Side1Segments[0] = Side1Segments[0] with { FaceIndex = value };
        }
    }

    public Guid Side2ObjectId
    {
        get => Side2Segments.Count > 0 ? Side2Segments[0].ObjectId : Guid.Empty;
        set
        {
            if (Side2Segments.Count == 0) Side2Segments.Add(new BoundarySegmentRef(value, -1, -1));
            else Side2Segments[0] = Side2Segments[0] with { ObjectId = value };
        }
    }

    public int Side2EdgeIndex
    {
        get => Side2Segments.Count > 0 ? Side2Segments[0].EdgeIndex : -1;
        set
        {
            if (Side2Segments.Count == 0) Side2Segments.Add(new BoundarySegmentRef(Guid.Empty, value, -1));
            else Side2Segments[0] = Side2Segments[0] with { EdgeIndex = value };
        }
    }

    public int Side2FaceIndex
    {
        get => Side2Segments.Count > 0 ? Side2Segments[0].FaceIndex : -1;
        set
        {
            if (Side2Segments.Count == 0) Side2Segments.Add(new BoundarySegmentRef(Guid.Empty, -1, value));
            else Side2Segments[0] = Side2Segments[0] with { FaceIndex = value };
        }
    }

    public BlendParameters Parameters { get; set; } = new();

    // Alias Control Options (UI & document behavior)
    public bool AutoUpdate { get; set; } = true;
    public bool AutoUpdateHistory { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;
    public bool ShowControlPolygon { get; set; } = true;
    public bool ShowContinuityLabels { get; set; } = true;
    public bool TrimSide1 { get; set; } = false;
    public bool TrimSide2 { get; set; } = false;
    public PreTrimParentSnapshot? Side1PreTrim { get; set; }
    public PreTrimParentSnapshot? Side2PreTrim { get; set; }
    public G2MetricMode G2Metric { get; set; } = G2MetricMode.AliasNormalized;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;

    /// <summary>
    /// Viewport handle drag damping in [0, 100]: 0 = 1:1 default speed; higher values give finer, slower motion.
    /// </summary>
    public double DragSensitivity { get; set; } = 0.0;

    /// <summary>
    /// Converts the 0..100 sensitivity damping setting into a smooth movement multiplier in [0.02, 1.0].
    /// 0 -> 1.00x (default 1:1), 50 -> ~0.14x, 100 -> 0.02x (ultra-fine).
    /// </summary>
    public static double ComputeDragSensitivityMultiplier(double damping0To100)
    {
        double s = System.Math.Clamp(damping0To100, 0.0, 100.0);
        if (s <= 0.0) return 1.0;
        return System.Math.Pow(0.02, s / 100.0);
    }

    public bool ReferencesObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;
        foreach (var s in Side1Segments)
            if (s.ObjectId == objectId || s.SupportObjectId == objectId) return true;
        foreach (var s in Side2Segments)
            if (s.ObjectId == objectId || s.SupportObjectId == objectId) return true;
        return false;
    }

    public bool ReferencesAny(IReadOnlyCollection<Guid> objectIds)
    {
        foreach (var s in Side1Segments)
            if (objectIds.Contains(s.ObjectId) || (s.SupportObjectId != Guid.Empty && objectIds.Contains(s.SupportObjectId))) return true;
        foreach (var s in Side2Segments)
            if (objectIds.Contains(s.ObjectId) || (s.SupportObjectId != Guid.Empty && objectIds.Contains(s.SupportObjectId))) return true;
        return false;
    }

    public BlendDefinition Clone() => new()
    {
        OwnerObjectId = OwnerObjectId,
        GroupFeatureId = GroupFeatureId,
        MemberIndex = MemberIndex,
        MemberObjectIds = new List<Guid>(MemberObjectIds),
        RhinoGroupIndex = RhinoGroupIndex,
        Side1Segments = new List<BoundarySegmentRef>(Side1Segments),
        Side2Segments = new List<BoundarySegmentRef>(Side2Segments),
        Parameters = Parameters with
        {
            CustomCvOffsets = Parameters.CustomCvOffsets is { Count: > 0 }
                ? new List<CvOffsetEntry>(Parameters.CustomCvOffsets)
                : null
        },
        AutoUpdate = AutoUpdate,
        AutoUpdateHistory = AutoUpdateHistory,
        UsesNativeHistory = UsesNativeHistory,
        ShowControlPolygon = ShowControlPolygon,
        ShowContinuityLabels = ShowContinuityLabels,
        TrimSide1 = TrimSide1,
        TrimSide2 = TrimSide2,
        Side1PreTrim = Side1PreTrim,
        Side2PreTrim = Side2PreTrim,
        G2Metric = G2Metric,
        DragUpdate = DragUpdate,
        DragSensitivity = DragSensitivity
    };

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);

        d.Set("OwnerObjectId", OwnerObjectId);
        d.Set("GroupFeatureId", GroupFeatureId);
        d.Set("MemberIndex", MemberIndex);
        d.Set("RhinoGroupIndex", RhinoGroupIndex);
        d.Set("MemberCount", MemberObjectIds.Count);
        for (int i = 0; i < MemberObjectIds.Count; i++)
            d.Set($"Member_{i}", MemberObjectIds[i]);

        // Legacy primary keys for backward compatibility.
        d.Set("Side1ObjectId", Side1ObjectId);
        d.Set("Side1EdgeIndex", Side1EdgeIndex);
        d.Set("Side1FaceIndex", Side1FaceIndex);
        d.Set("Side2ObjectId", Side2ObjectId);
        d.Set("Side2EdgeIndex", Side2EdgeIndex);
        d.Set("Side2FaceIndex", Side2FaceIndex);

        // Multi-segment chain lists.
        WriteSegments(d, "Side1Seg", Side1Segments);
        WriteSegments(d, "Side2Seg", Side2Segments);

        var p = Parameters;
        d.Set("Side1Continuity", (int)p.Side1Continuity);
        d.Set("Side2Continuity", (int)p.Side2Continuity);
        d.Set("BlendControl", (int)p.BlendControl);
        d.Set("SymmetricFormFactor", p.SymmetricFormFactor);
        d.Set("FormFactor1", p.FormFactor1);
        d.Set("FormFactor2", p.FormFactor2);
        d.Set("UnifiedFormFactor", p.UnifiedFormFactor);

        // Custom (VSR) mode parameters
        d.Set("CustomS1StartAng", p.CustomSide1StartAngleDeg);
        d.Set("CustomS1EndAng", p.CustomSide1EndAngleDeg);
        d.Set("CustomS2StartAng", p.CustomSide2StartAngleDeg);
        d.Set("CustomS2EndAng", p.CustomSide2EndAngleDeg);
        d.Set("CustomS1StartScale", p.CustomSide1StartScale);
        d.Set("CustomS1MidScale", p.CustomSide1MidScale);
        d.Set("CustomS1EndScale", p.CustomSide1EndScale);
        d.Set("CustomS2StartScale", p.CustomSide2StartScale);
        d.Set("CustomS2MidScale", p.CustomSide2MidScale);
        d.Set("CustomS2EndScale", p.CustomSide2EndScale);
        d.Set("CustomLockSideScales", p.CustomLockSideScales);
        d.Set("CustomFree3DCvDrag", p.CustomFree3DCvDrag);
        d.Set("CustomCvGridU", p.CustomCvGridUCount);
        d.Set("CustomCvGridV", p.CustomCvGridVCount);
        WriteCvOffsets(d, p.CustomCvOffsets);

        d.Set("ModifyParameter", p.ModifyParameter);
        d.Set("Side1Parameter", p.Side1Parameter);
        d.Set("Side2Parameter", p.Side2Parameter);

        d.Set("CrownMode", (int)p.CrownMode);
        d.Set("Crown", p.Crown);
        d.Set("FlipCrown", p.FlipCrown);
        d.Set("CrownShape", p.CrownShape);
        d.Set("CrownPositionSym", p.CrownPosition);

        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("SurfaceStructure", (int)p.SurfaceStructure);
        d.Set("OutputType", (int)p.OutputType);
        d.Set("BezierSurfaces", p.BezierSurfaces);
        d.Set("UseExactCvToCv", p.UseExactCvToCv);
        d.Set("UDegree", p.UDegree);
        d.Set("USpans", p.USpans);
        d.Set("VDegree", p.VDegree);
        d.Set("VSpans", p.VSpans);
        d.Set("FairingWeight", p.FairingWeight);
        d.Set("ShortEdgeTolerance", p.ShortEdgeTolerance);

        d.Set("StartAlign", (int)p.StartAlign);
        d.Set("InteriorFlow", (int)p.InteriorFlow);
        d.Set("EndAlign", (int)p.EndAlign);
        d.Set("ProjectPlaneNormal", new Vector3d(p.ProjectPlaneNormal.X, p.ProjectPlaneNormal.Y, p.ProjectPlaneNormal.Z));

        d.Set("ModifyRange", p.ModifyRange);
        d.Set("RangeStartManual", p.RangeStartManual);
        d.Set("RangeEndManual", p.RangeEndManual);
        d.Set("Side1RangeStart", p.Side1RangeStart);
        d.Set("Side1RangeEnd", p.Side1RangeEnd);
        d.Set("Side2RangeStart", p.Side2RangeStart);
        d.Set("Side2RangeEnd", p.Side2RangeEnd);
        d.Set("FlipSide1Direction", p.FlipSide1Direction);
        d.Set("FlipSide2Direction", p.FlipSide2Direction);
        d.Set("FlipSide1Tangent", p.FlipSide1Tangent);
        d.Set("FlipSide2Tangent", p.FlipSide2Tangent);

        d.Set("AutoUpdate", AutoUpdate);
        d.Set("AutoUpdateHistory", AutoUpdateHistory);
        d.Set("UsesNativeHistory", UsesNativeHistory);
        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("ShowContinuityLabels", ShowContinuityLabels);
        d.Set("G2Metric", (int)G2Metric);
        d.Set("DragUpdate", (int)DragUpdate);
        d.Set("DragSensitivityPct", DragSensitivity);
        WritePreTrimSnapshot(d, "Side1PreTrim", Side1PreTrim);
        WritePreTrimSnapshot(d, "Side2PreTrim", Side2PreTrim);
        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out BlendDefinition? definition)
    {
        definition = null;
        if (d is null || !d.ContainsKey("Side1ObjectId") || !d.ContainsKey("Side2ObjectId"))
            return false;

        var side1Segs = ReadSegments(d, "Side1Seg",
            d.GetGuid("Side1ObjectId"), d.GetInteger("Side1EdgeIndex", -1), d.GetInteger("Side1FaceIndex", -1));
        var side2Segs = ReadSegments(d, "Side2Seg",
            d.GetGuid("Side2ObjectId"), d.GetInteger("Side2EdgeIndex", -1), d.GetInteger("Side2FaceIndex", -1));

        if (side1Segs.Count == 0 || side2Segs.Count == 0)
            return false;

        var projNormal = d.GetVector3d("ProjectPlaneNormal", Vector3d.YAxis);
        var safeProjNormal = (double.IsFinite(projNormal.X) && double.IsFinite(projNormal.Y) && double.IsFinite(projNormal.Z)
            && projNormal.SquareLength > 1e-12)
            ? new Vec3(projNormal.X, projNormal.Y, projNormal.Z)
            : Vec3.YAxis;

        double r1s = ClampFinite(d.GetDouble("Side1RangeStart", 0.0), 0.0, 1.0 - 1e-4, 0.0);
        double r1e = ClampFinite(d.GetDouble("Side1RangeEnd", 1.0), r1s + 1e-4, 1.0, 1.0);
        double r2s = ClampFinite(d.GetDouble("Side2RangeStart", 0.0), 0.0, 1.0 - 1e-4, 0.0);
        double r2e = ClampFinite(d.GetDouble("Side2RangeEnd", 1.0), r2s + 1e-4, 1.0, 1.0);
        bool flip1 = d.GetBool("FlipSide1Direction", false);
        bool flip2 = d.GetBool("FlipSide2Direction", false);
        bool inferredModifyRange = r1s > 1e-4 || r1e < 1.0 - 1e-4 || r2s > 1e-4 || r2e < 1.0 - 1e-4;
        bool modifyRange = d.GetBool("ModifyRange", inferredModifyRange);
        bool inferredStartManual = modifyRange && ((flip1 ? r1e < 1.0 - 1e-4 : r1s > 1e-4) || (flip2 ? r2e < 1.0 - 1e-4 : r2s > 1e-4));
        bool inferredEndManual = modifyRange && ((flip1 ? r1s > 1e-4 : r1e < 1.0 - 1e-4) || (flip2 ? r2s > 1e-4 : r2e < 1.0 - 1e-4));
        bool rangeStartManual = d.GetBool("RangeStartManual", inferredStartManual);
        bool rangeEndManual = d.GetBool("RangeEndManual", inferredEndManual);

        var crownMode = (CrownMode)System.Math.Clamp(d.GetInteger("CrownMode", (int)CrownMode.Off), 0, 2);
        double maxCrown = crownMode == CrownMode.Proportional ? 0.50 : 50.0;
        double crownPos = d.ContainsKey("CrownPositionSym")
            ? ClampFinite(d.GetDouble("CrownPositionSym", 0.0), -1.0, 1.0, 0.0)
            : (d.ContainsKey("CrownPosition01")
                ? ClampFinite((d.GetDouble("CrownPosition01", 0.5) - 0.5) * 2.0, -1.0, 1.0, 0.0)
                : ClampFinite(d.GetDouble("CrownPosition", 0.0) * 2.0, -1.0, 1.0, 0.0));

        var memberIds = new List<Guid>();
        int memberCount = d.GetInteger("MemberCount", 0);
        for (int i = 0; i < memberCount; i++)
        {
            Guid mid = d.GetGuid($"Member_{i}", Guid.Empty);
            if (mid != Guid.Empty)
                memberIds.Add(mid);
        }

        // Backward compatibility: legacy .3dm Blend definitions created before ExplicitControl defaulted to false
        // omitted the ExplicitControl key while saving SurfaceStructure; honor legacy true only when absent.
        bool explicitControl = d.ContainsKey("ExplicitControl")
            ? d.GetBool("ExplicitControl", false)
            : d.ContainsKey("SurfaceStructure");

        definition = new BlendDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            GroupFeatureId = d.GetGuid("GroupFeatureId", Guid.Empty),
            MemberIndex = System.Math.Max(0, d.GetInteger("MemberIndex", 0)),
            MemberObjectIds = memberIds,
            RhinoGroupIndex = d.GetInteger("RhinoGroupIndex", -1),
            Side1Segments = side1Segs,
            Side2Segments = side2Segs,
            AutoUpdate = d.GetBool("AutoUpdate", true),
            AutoUpdateHistory = d.GetBool("AutoUpdateHistory", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            ShowContinuityLabels = d.GetBool("ShowContinuityLabels", true),
            G2Metric = (G2MetricMode)System.Math.Clamp(d.GetInteger("G2Metric", (int)G2MetricMode.AliasNormalized), 0, 1),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = ClampFinite(d.GetDouble("DragSensitivityPct", 0.0), 0.0, 100.0, 0.0),
            Side1PreTrim = ReadPreTrimSnapshot(d, "Side1PreTrim"),
            Side2PreTrim = ReadPreTrimSnapshot(d, "Side2PreTrim"),
            Parameters = new BlendParameters
            {
                Side1Continuity = (ContinuityOrder)System.Math.Clamp(d.GetInteger("Side1Continuity", (int)ContinuityOrder.G2), 0, 3),
                Side2Continuity = (ContinuityOrder)System.Math.Clamp(d.GetInteger("Side2Continuity", (int)ContinuityOrder.G2), 0, 3),
                BlendControl = (BlendControlMode)System.Math.Clamp(d.GetInteger("BlendControl", (int)BlendControlMode.Shape), 0, 2),
                SymmetricFormFactor = d.GetBool("SymmetricFormFactor", true),
                FormFactor1 = ClampFinite(d.GetDouble("FormFactor1", 1.0), 0.10, 4.00, 1.0),
                FormFactor2 = ClampFinite(d.GetDouble("FormFactor2", 1.0), 0.10, 4.00, 1.0),
                UnifiedFormFactor = ClampFinite(d.GetDouble("UnifiedFormFactor", 1.0), 0.10, 2.00, 1.0),
                CustomSide1StartAngleDeg = ClampFinite(d.GetDouble("CustomS1StartAng", 0.0), -75.0, 75.0, 0.0),
                CustomSide1EndAngleDeg = ClampFinite(d.GetDouble("CustomS1EndAng", 0.0), -75.0, 75.0, 0.0),
                CustomSide2StartAngleDeg = ClampFinite(d.GetDouble("CustomS2StartAng", 0.0), -75.0, 75.0, 0.0),
                CustomSide2EndAngleDeg = ClampFinite(d.GetDouble("CustomS2EndAng", 0.0), -75.0, 75.0, 0.0),
                CustomSide1StartScale = ClampFinite(d.GetDouble("CustomS1StartScale", 1.0), 0.15, 3.00, 1.0),
                CustomSide1MidScale = ClampFinite(d.GetDouble("CustomS1MidScale", 1.0), 0.15, 3.00, 1.0),
                CustomSide1EndScale = ClampFinite(d.GetDouble("CustomS1EndScale", 1.0), 0.15, 3.00, 1.0),
                CustomSide2StartScale = ClampFinite(d.GetDouble("CustomS2StartScale", 1.0), 0.15, 3.00, 1.0),
                CustomSide2MidScale = ClampFinite(d.GetDouble("CustomS2MidScale", 1.0), 0.15, 3.00, 1.0),
                CustomSide2EndScale = ClampFinite(d.GetDouble("CustomS2EndScale", 1.0), 0.15, 3.00, 1.0),
                CustomLockSideScales = d.GetBool("CustomLockSideScales", false),
                CustomFree3DCvDrag = d.GetBool("CustomFree3DCvDrag", false),
                CustomCvGridUCount = System.Math.Max(0, d.GetInteger("CustomCvGridU", 0)),
                CustomCvGridVCount = System.Math.Max(0, d.GetInteger("CustomCvGridV", 0)),
                CustomCvOffsets = ReadCvOffsets(d),
                ModifyParameter = d.GetBool("ModifyParameter", false),
                Side1Parameter = ClampFinite(d.GetDouble("Side1Parameter", 0.0), 0.0, 0.90, 0.0),
                Side2Parameter = ClampFinite(d.GetDouble("Side2Parameter", 0.0), 0.0, 0.90, 0.0),
                CrownMode = crownMode,
                Crown = ClampFinite(d.GetDouble("Crown", 0.05), 0.0, maxCrown, 0.05),
                FlipCrown = d.GetBool("FlipCrown", false),
                CrownShape = ClampFinite(d.GetDouble("CrownShape", 1.0), 0.20, 2.00, 1.0),
                CrownPosition = crownPos,
                ExplicitControl = explicitControl,
                SurfaceStructure = (BlendSurfaceStructure)System.Math.Clamp(d.GetInteger("SurfaceStructure", (int)BlendSurfaceStructure.SingleSpanBezier), 0, 1),
                OutputType = (BlendOutputType)System.Math.Clamp(d.GetInteger("OutputType", (int)BlendOutputType.SingleSurface), 0, 1),
                BezierSurfaces = d.GetBool("BezierSurfaces", false),
                UseExactCvToCv = d.GetBool("UseExactCvToCv", false),
                UDegree = System.Math.Clamp(d.GetInteger("UDegree", 5), 1, 9),
                USpans = System.Math.Clamp(d.GetInteger("USpans", 1), 1, FreeformBlend.Core.Solver.SingleSpanBlendSolver.MaxExplicitSpans),
                VDegree = System.Math.Clamp(d.GetInteger("VDegree", 5), 1, 9),
                VSpans = System.Math.Clamp(d.GetInteger("VSpans", 1), 1, FreeformBlend.Core.Solver.SingleSpanBlendSolver.MaxExplicitSpans),
                FairingWeight = ClampFinite(d.GetDouble("FairingWeight", 0.0), 0.0, 0.05, 0.0),
                ShortEdgeTolerance = ClampFinite(d.GetDouble("ShortEdgeTolerance", 0.01), 0.0001, 100.0, 0.01),
                StartAlign = (EdgeAlignMode)System.Math.Clamp(d.GetInteger("StartAlign", (int)EdgeAlignMode.Default), 0, 8),
                InteriorFlow = (InteriorFlowMode)System.Math.Clamp(d.GetInteger("InteriorFlow", (int)InteriorFlowMode.Free), 0, 4),
                EndAlign = (EdgeAlignMode)System.Math.Clamp(d.GetInteger("EndAlign", (int)EdgeAlignMode.Default), 0, 8),
                ProjectPlaneNormal = safeProjNormal,
                ModifyRange = modifyRange,
                RangeStartManual = rangeStartManual,
                RangeEndManual = rangeEndManual,
                Side1RangeStart = r1s,
                Side1RangeEnd = r1e,
                Side2RangeStart = r2s,
                Side2RangeEnd = r2e,
                FlipSide1Direction = flip1,
                FlipSide2Direction = flip2,
                FlipSide1Tangent = d.GetBool("FlipSide1Tangent", false),
                FlipSide2Tangent = d.GetBool("FlipSide2Tangent", false)
            }
        };

        return true;
    }

    public void WriteToAttributes(ObjectAttributes attributes)
    {
        attributes.UserDictionary.Set(DictionaryKey, ToDictionary());
    }

    public static bool RemoveFromAttributes(ObjectAttributes attributes)
    {
        ArgumentNullException.ThrowIfNull(attributes);
        return attributes.UserDictionary.Remove(DictionaryKey);
    }

    public static bool TryReadFromObject(RhinoObject? obj, out BlendDefinition? definition)
    {
        definition = null;
        if (obj is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetDictionary(DictionaryKey, out var subDict))
            return false;

        return TryFromDictionary(subDict, out definition);
    }

    private static void WriteSegments(ArchivableDictionary d, string prefix, List<BoundarySegmentRef> segments)
    {
        d.Set($"{prefix}Count", segments.Count);
        for (int i = 0; i < segments.Count; i++)
        {
            d.Set($"{prefix}_{i}_Obj", segments[i].ObjectId);
            d.Set($"{prefix}_{i}_Edge", segments[i].EdgeIndex);
            d.Set($"{prefix}_{i}_Face", segments[i].FaceIndex);
            if (segments[i].SupportObjectId != Guid.Empty && segments[i].SupportFaceIndex >= 0)
            {
                d.Set($"{prefix}_{i}_SupObj", segments[i].SupportObjectId);
                d.Set($"{prefix}_{i}_SupFace", segments[i].SupportFaceIndex);
            }
            if (segments[i].IsShortPathCos || segments[i].HasCosWarpEndpoints)
            {
                d.Set($"{prefix}_{i}_SpSU", segments[i].ShortPathStartU);
                d.Set($"{prefix}_{i}_SpSV", segments[i].ShortPathStartV);
                d.Set($"{prefix}_{i}_SpEU", segments[i].ShortPathEndU);
                d.Set($"{prefix}_{i}_SpEV", segments[i].ShortPathEndV);
            }
            if (segments[i].HasShortPathMid || segments[i].HasCosWarpMid)
            {
                d.Set($"{prefix}_{i}_SpMA", segments[i].ShortPathMidAlong);
                d.Set($"{prefix}_{i}_SpMB", segments[i].ShortPathMidAcross);
            }
        }
    }

    private static List<BoundarySegmentRef> ReadSegments(
        ArchivableDictionary d,
        string prefix,
        Guid legacyObjId,
        int legacyEdge,
        int legacyFace)
    {
        var list = new List<BoundarySegmentRef>();
        int count = d.GetInteger($"{prefix}Count", 0);
        if (count > 0)
        {
            for (int i = 0; i < count; i++)
            {
                Guid id = d.GetGuid($"{prefix}_{i}_Obj", Guid.Empty);
                int edge = d.GetInteger($"{prefix}_{i}_Edge", -1);
                int face = d.GetInteger($"{prefix}_{i}_Face", -1);
                Guid supId = d.GetGuid($"{prefix}_{i}_SupObj", Guid.Empty);
                int supFace = d.GetInteger($"{prefix}_{i}_SupFace", -1);
                double spSU = d.GetDouble($"{prefix}_{i}_SpSU", double.NaN);
                double spSV = d.GetDouble($"{prefix}_{i}_SpSV", double.NaN);
                double spEU = d.GetDouble($"{prefix}_{i}_SpEU", double.NaN);
                double spEV = d.GetDouble($"{prefix}_{i}_SpEV", double.NaN);
                double spMA = d.GetDouble($"{prefix}_{i}_SpMA", double.NaN);
                double spMB = d.GetDouble($"{prefix}_{i}_SpMB", double.NaN);
                if (id != Guid.Empty)
                    list.Add(new BoundarySegmentRef(id, edge, face, supId, supFace, spSU, spSV, spEU, spEV, spMA, spMB));
            }
        }
        else if (legacyObjId != Guid.Empty)
        {
            list.Add(new BoundarySegmentRef(legacyObjId, legacyEdge, legacyFace));
        }
        return list;
    }

    private static void WriteCvOffsets(ArchivableDictionary d, IReadOnlyList<CvOffsetEntry>? offsets)
    {
        if (offsets is null || offsets.Count == 0)
        {
            d.Set("CustomCvCount", 0);
            return;
        }

        d.Set("CustomCvCount", offsets.Count);
        for (int k = 0; k < offsets.Count; k++)
        {
            var e = offsets[k];
            d.Set($"CustomCv_{k}_U", e.UIndex);
            d.Set($"CustomCv_{k}_V", e.VIndex);
            d.Set($"CustomCv_{k}_DC", e.DeltaCross);
            d.Set($"CustomCv_{k}_DE", e.DeltaEdge);
            d.Set($"CustomCv_{k}_DN", e.DeltaNormal);
        }
    }

    private static List<CvOffsetEntry>? ReadCvOffsets(ArchivableDictionary d)
    {
        int count = d.GetInteger("CustomCvCount", 0);
        if (count <= 0)
            return null;

        var list = new List<CvOffsetEntry>(count);
        for (int k = 0; k < count; k++)
        {
            int u = d.GetInteger($"CustomCv_{k}_U", -1);
            int v = d.GetInteger($"CustomCv_{k}_V", -1);
            if (u < 0 || v < 0) continue;
            double dc = d.GetDouble($"CustomCv_{k}_DC", 0.0);
            double de = d.GetDouble($"CustomCv_{k}_DE", 0.0);
            double dn = d.GetDouble($"CustomCv_{k}_DN", 0.0);
            if (!double.IsFinite(dc) || !double.IsFinite(de) || !double.IsFinite(dn))
                continue;
            list.Add(new CvOffsetEntry(u, v, dc, de, dn));
        }

        return list.Count > 0 ? list : null;
    }

    private static byte[]? SerializeBrepToGzBytes(Brep brep)
    {
        try
        {
            string json = brep.ToJSON(new SerializationOptions());
            if (string.IsNullOrEmpty(json))
                return null;

            byte[] raw = Encoding.UTF8.GetBytes(json);
            using var ms = new MemoryStream();
            using (var gz = new GZipStream(ms, CompressionLevel.Fastest, leaveOpen: true))
                gz.Write(raw, 0, raw.Length);
            return ms.ToArray();
        }
        catch
        {
            return null;
        }
    }

    private static Brep? DeserializeBrepFromGzBytes(byte[] gzBytes)
    {
        if (gzBytes is null || gzBytes.Length == 0)
            return null;

        try
        {
            using var src = new MemoryStream(gzBytes);
            using var gz = new GZipStream(src, CompressionMode.Decompress);
            using var dst = new MemoryStream();
            gz.CopyTo(dst);
            string json = Encoding.UTF8.GetString(dst.ToArray());
            return CommonObject.FromJSON(json) as Brep;
        }
        catch
        {
            return null;
        }
    }

    private static void WritePreTrimSnapshot(ArchivableDictionary d, string prefix, PreTrimParentSnapshot? snap)
    {
        if (snap is null || snap.ParentObjectId == Guid.Empty || snap.PreTrimBrep.Faces.Count != 1)
            return;

        byte[]? gzBytes = SerializeBrepToGzBytes(snap.PreTrimBrep);
        if (gzBytes is null || gzBytes.Length == 0)
            return;

        d.Set($"{prefix}_ParentId", snap.ParentObjectId);
        d.Set($"{prefix}_BrepGz", gzBytes);
        d.Set($"{prefix}_EdgeCount", snap.PostTrimEdgeCount);
        d.Set($"{prefix}_BBoxMin", snap.PostTrimBBoxMin);
        d.Set($"{prefix}_BBoxMax", snap.PostTrimBBoxMax);
    }

    private static PreTrimParentSnapshot? ReadPreTrimSnapshot(ArchivableDictionary d, string prefix)
    {
        Guid parentId = d.GetGuid($"{prefix}_ParentId", Guid.Empty);
        if (parentId == Guid.Empty)
            return null;

        Brep? dupBrep = null;
        if (d.TryGetValue($"{prefix}_BrepGz", out object? gzObj) && gzObj is byte[] gzBytes)
        {
            dupBrep = DeserializeBrepFromGzBytes(gzBytes);
        }
        else if (d.TryGetValue($"{prefix}_Brep", out object? val) && val is Brep rawBrep)
        {
            dupBrep = rawBrep.DuplicateBrep();
        }

        if (dupBrep is null || dupBrep.Faces.Count != 1)
        {
            dupBrep?.Dispose();
            return null;
        }

        int edgeCount = d.GetInteger($"{prefix}_EdgeCount", -1);
        Point3d bbMin = d.GetPoint3d($"{prefix}_BBoxMin", Point3d.Unset);
        Point3d bbMax = d.GetPoint3d($"{prefix}_BBoxMax", Point3d.Unset);
        if (edgeCount < 0 || !bbMin.IsValid || !bbMax.IsValid)
        {
            dupBrep.Dispose();
            return null;
        }

        return new PreTrimParentSnapshot
        {
            ParentObjectId = parentId,
            PreTrimBrep = dupBrep,
            PostTrimEdgeCount = edgeCount,
            PostTrimBBoxMin = bbMin,
            PostTrimBBoxMax = bbMax
        };
    }

    /// <summary>
    /// Validates persisted pre-trim parent snapshots against the current document objects.
    /// Callers must dispose the returned Brep instances when done.
    /// </summary>
    public static Dictionary<Guid, Brep> BuildValidatedPreTrimOverrides(
        RhinoDoc doc,
        BlendDefinition def,
        bool logDiagnostics = false)
    {
        var result = new Dictionary<Guid, Brep>();
        if (doc is null || def is null)
            return result;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
        TryAddValidated(doc, def.Side1PreTrim, "Side 1", tol, logDiagnostics, result);
        TryAddValidated(doc, def.Side2PreTrim, "Side 2", tol, logDiagnostics, result);
        return result;

        static void TryAddValidated(
            RhinoDoc d,
            PreTrimParentSnapshot? snap,
            string sideLabel,
            double t,
            bool log,
            Dictionary<Guid, Brep> dict)
        {
            if (snap is null || snap.ParentObjectId == Guid.Empty || dict.ContainsKey(snap.ParentObjectId))
                return;

            var rhObj = d.Objects.FindId(snap.ParentObjectId);
            if (rhObj is null || !Geometry.RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? curBrep, out bool ownsCur) || curBrep is null)
            {
                if (log)
                    RhinoApp.WriteLine($"FreeformBlend: {sideLabel} pre-trim snapshot skipped (parent object not found or not a Brep).");
                return;
            }

            try
            {
                if (snap.MatchesCurrentParent(curBrep, t, out string? mismatchReason))
                {
                    Brep? copy = snap.PreTrimBrep.DuplicateBrep();
                    if (copy is not null)
                        dict[snap.ParentObjectId] = copy;
                }
                else if (log)
                {
                    RhinoApp.WriteLine($"FreeformBlend: {sideLabel} pre-trim snapshot skipped ({mismatchReason}).");
                }
            }
            finally
            {
                if (ownsCur)
                    curBrep.Dispose();
            }
        }
    }

    private static double ClampFinite(double value, double min, double max, double fallback)
    {
        if (!double.IsFinite(value))
            return System.Math.Clamp(fallback, min, max);
        return System.Math.Clamp(value, min, max);
    }
}
