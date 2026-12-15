using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Core.Square;
using Rhino.Collections;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Persistent model of an Alias-style 4-sided Square surface feature serialized into
/// <see cref="ObjectAttributes.UserDictionary"/> for Query Edit (<c>FreeformSquareEdit</c>)
/// and automatic construction history updates (<see cref="SquareHistoryHandler"/>).
/// </summary>
public sealed class SquareDefinition
{
    public const string DictionaryKey = "FreeformSquareDefinition";
    public const int HistoryVersion = 1;

    /// <summary>
    /// Runtime object ID of the committed RhinoObject that owns this definition.
    /// Prevents copied, mirrored, or pasted duplicates from remaining bound to the original parents.
    /// </summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>Boundary 1 (South, v = 0, u: 0 -> 1).</summary>
    public List<BoundarySegmentRef> Edge1Segments { get; set; } = new();

    /// <summary>Boundary 2 (East, u = 1, v: 0 -> 1).</summary>
    public List<BoundarySegmentRef> Edge2Segments { get; set; } = new();

    /// <summary>Boundary 3 (North, v = 1, u: 0 -> 1).</summary>
    public List<BoundarySegmentRef> Edge3Segments { get; set; } = new();

    /// <summary>Boundary 4 (West, u = 0, v: 0 -> 1).</summary>
    public List<BoundarySegmentRef> Edge4Segments { get; set; } = new();

    /// <summary>Core mathematical Square solver parameters.</summary>
    public SquareParameters Parameters { get; set; } = new();

    // History, display, and diagnostic options
    public bool UsesNativeHistory { get; set; } = false;
    public bool AutoUpdateHistory { get; set; } = true;
    public bool ShowControlPolygon { get; set; } = true;
    public bool ShowContinuityLabels { get; set; } = true;
    public bool ShowDeviationComb { get; set; } = true;

    /// <summary>Deviation comb height multiplier (0.0 = Auto-scale).</summary>
    public double CombScale { get; set; } = 0.0;

    public G2MetricMode G2Metric { get; set; } = G2MetricMode.AliasNormalized;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;
    public double DragSensitivity { get; set; } = 0.0;

    /// <summary>Returns the segment list for 0-based edge index (0=Edge1..3=Edge4).</summary>
    public List<BoundarySegmentRef> GetEdgeSegments(int index) => index switch
    {
        0 => Edge1Segments,
        1 => Edge2Segments,
        2 => Edge3Segments,
        3 => Edge4Segments,
        _ => throw new ArgumentOutOfRangeException(nameof(index), index, "Edge index must be in [0, 3].")
    };

    /// <summary>Replaces the segment list for 0-based edge index (0=Edge1..3=Edge4).</summary>
    public void SetEdgeSegments(int index, List<BoundarySegmentRef> segments)
    {
        ArgumentNullException.ThrowIfNull(segments);
        switch (index)
        {
            case 0: Edge1Segments = segments; break;
            case 1: Edge2Segments = segments; break;
            case 2: Edge3Segments = segments; break;
            case 3: Edge4Segments = segments; break;
            default: throw new ArgumentOutOfRangeException(nameof(index), index, "Edge index must be in [0, 3].");
        }
    }

    /// <summary>Returns true if the specified 0-based edge has at least one segment with a support surface.</summary>
    public bool EdgeHasSupportSurface(int index) =>
        GetEdgeSegments(index).Exists(s => s.HasSupportSurface);

    /// <summary>Returns all distinct non-empty parent Rhino object IDs referenced across all 4 boundaries.</summary>
    public List<Guid> GetDistinctParentIds()
    {
        var ids = new List<Guid>(8);
        var seen = new HashSet<Guid>();

        for (int e = 0; e < 4; e++)
        {
            foreach (var seg in GetEdgeSegments(e))
            {
                if (seg.ObjectId != Guid.Empty && seg.ObjectId != OwnerObjectId && seen.Add(seg.ObjectId))
                    ids.Add(seg.ObjectId);
                if (seg.SupportObjectId != Guid.Empty && seg.SupportObjectId != OwnerObjectId && seen.Add(seg.SupportObjectId))
                    ids.Add(seg.SupportObjectId);
            }
        }

        return ids;
    }

    /// <summary>Returns true if any of the 4 boundaries references <paramref name="objectId"/>.</summary>
    public bool ReferencesObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        for (int e = 0; e < 4; e++)
        {
            foreach (var seg in GetEdgeSegments(e))
            {
                if (seg.ObjectId == objectId || seg.SupportObjectId == objectId)
                    return true;
            }
        }

        return false;
    }

    /// <summary>Returns true if any of the 4 boundaries references any ID in <paramref name="objectIds"/>.</summary>
    public bool ReferencesAny(IReadOnlyCollection<Guid> objectIds)
    {
        if (objectIds is null || objectIds.Count == 0)
            return false;

        for (int e = 0; e < 4; e++)
        {
            foreach (var seg in GetEdgeSegments(e))
            {
                if (seg.ObjectId != Guid.Empty && objectIds.Contains(seg.ObjectId))
                    return true;
                if (seg.SupportObjectId != Guid.Empty && objectIds.Contains(seg.SupportObjectId))
                    return true;
            }
        }

        return false;
    }

    public SquareDefinition Clone() => new()
    {
        OwnerObjectId = OwnerObjectId,
        Edge1Segments = new List<BoundarySegmentRef>(Edge1Segments),
        Edge2Segments = new List<BoundarySegmentRef>(Edge2Segments),
        Edge3Segments = new List<BoundarySegmentRef>(Edge3Segments),
        Edge4Segments = new List<BoundarySegmentRef>(Edge4Segments),
        Parameters = Parameters with
        {
            Edge1 = Parameters.Edge1 with { },
            Edge2 = Parameters.Edge2 with { },
            Edge3 = Parameters.Edge3 with { },
            Edge4 = Parameters.Edge4 with { }
        },
        UsesNativeHistory = UsesNativeHistory,
        AutoUpdateHistory = AutoUpdateHistory,
        ShowControlPolygon = ShowControlPolygon,
        ShowContinuityLabels = ShowContinuityLabels,
        ShowDeviationComb = ShowDeviationComb,
        CombScale = CombScale,
        G2Metric = G2Metric,
        DragUpdate = DragUpdate,
        DragSensitivity = DragSensitivity
    };

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);

        d.Set("OwnerObjectId", OwnerObjectId);

        WriteSegments(d, "Edge1Seg", Edge1Segments);
        WriteSegments(d, "Edge2Seg", Edge2Segments);
        WriteSegments(d, "Edge3Seg", Edge3Segments);
        WriteSegments(d, "Edge4Seg", Edge4Segments);

        var p = Parameters;
        WriteEdgeSettings(d, "Edge1", p.Edge1);
        WriteEdgeSettings(d, "Edge2", p.Edge2);
        WriteEdgeSettings(d, "Edge3", p.Edge3);
        WriteEdgeSettings(d, "Edge4", p.Edge4);

        d.Set("Blend13", p.Blend13);
        d.Set("Blend24", p.Blend24);
        d.Set("BlendType", (int)p.BlendType);
        d.Set("Influence13", p.Influence13);
        d.Set("Influence24", p.Influence24);
        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("MaxNewSpans", p.MaxNewSpans);
        d.Set("InsertAtMidpoint", p.InsertAtMidpoint);
        d.Set("UDegree", p.UDegree);
        d.Set("USpans", p.USpans);
        d.Set("VDegree", p.VDegree);
        d.Set("VSpans", p.VSpans);
        d.Set("FairingWeight", p.FairingWeight);
        d.Set("ContinuityCheck", (int)p.ContinuityCheck);

        d.Set("UsesNativeHistory", UsesNativeHistory);
        d.Set("AutoUpdateHistory", AutoUpdateHistory);
        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("ShowContinuityLabels", ShowContinuityLabels);
        d.Set("ShowDeviationComb", ShowDeviationComb);
        d.Set("CombScale", CombScale);
        d.Set("G2Metric", (int)G2Metric);
        d.Set("DragUpdate", (int)DragUpdate);
        d.Set("DragSensitivityPct", DragSensitivity);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out SquareDefinition? definition)
    {
        definition = null;
        if (d is null)
            return false;

        var e1Segs = ReadSegments(d, "Edge1Seg");
        var e2Segs = ReadSegments(d, "Edge2Seg");
        var e3Segs = ReadSegments(d, "Edge3Seg");
        var e4Segs = ReadSegments(d, "Edge4Seg");

        if (e1Segs.Count == 0 || e2Segs.Count == 0 || e3Segs.Count == 0 || e4Segs.Count == 0)
            return false;

        definition = new SquareDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            Edge1Segments = e1Segs,
            Edge2Segments = e2Segs,
            Edge3Segments = e3Segs,
            Edge4Segments = e4Segs,
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            AutoUpdateHistory = d.GetBool("AutoUpdateHistory", true),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            ShowContinuityLabels = d.GetBool("ShowContinuityLabels", true),
            ShowDeviationComb = d.GetBool("ShowDeviationComb", true),
            CombScale = ClampFinite(d.GetDouble("CombScale", 0.0), 0.0, 10000.0, 0.0),
            G2Metric = (G2MetricMode)System.Math.Clamp(d.GetInteger("G2Metric", (int)G2MetricMode.AliasNormalized), 0, 1),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = ClampFinite(d.GetDouble("DragSensitivityPct", 0.0), 0.0, 100.0, 0.0),
            Parameters = new SquareParameters
            {
                Edge1 = ReadEdgeSettings(d, "Edge1"),
                Edge2 = ReadEdgeSettings(d, "Edge2"),
                Edge3 = ReadEdgeSettings(d, "Edge3"),
                Edge4 = ReadEdgeSettings(d, "Edge4"),
                Blend13 = ClampFinite(d.GetDouble("Blend13", 0.50), 0.0, 1.0, 0.50),
                Blend24 = ClampFinite(d.GetDouble("Blend24", 0.50), 0.0, 1.0, 0.50),
                BlendType = (SquareBlendType)System.Math.Clamp(
                    d.GetInteger("BlendType", (int)SquareBlendType.Linear), 0, 1),
                Influence13 = ClampFinite(d.GetDouble("Influence13", 1.0), 0.0, 1.0, 1.0),
                Influence24 = ClampFinite(d.GetDouble("Influence24", 1.0), 0.0, 1.0, 1.0),
                ExplicitControl = d.GetBool("ExplicitControl", false),
                MaxNewSpans = System.Math.Clamp(d.GetInteger("MaxNewSpans", 10), 0, 20),
                InsertAtMidpoint = d.GetBool("InsertAtMidpoint", true),
                UDegree = System.Math.Clamp(d.GetInteger("UDegree", 5), 1, 9),
                USpans = System.Math.Clamp(d.GetInteger("USpans", 1), 1, SingleSpanBlendSolver.MaxExplicitSpans),
                VDegree = System.Math.Clamp(d.GetInteger("VDegree", 5), 1, 9),
                VSpans = System.Math.Clamp(d.GetInteger("VSpans", 1), 1, SingleSpanBlendSolver.MaxExplicitSpans),
                FairingWeight = ClampFinite(d.GetDouble("FairingWeight", 0.0), 0.0, 1.0, 0.0),
                ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(
                    d.GetInteger("ContinuityCheck", (int)AlignContinuityCheckType.ToolDefined), 0, 4)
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

    public static bool TryReadFromObject(RhinoObject? obj, out SquareDefinition? definition)
    {
        definition = null;
        if (obj is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetDictionary(DictionaryKey, out var subDict))
            return false;

        return TryFromDictionary(subDict, out definition);
    }

    private static void WriteEdgeSettings(ArchivableDictionary d, string prefix, SquareEdgeSettings settings)
    {
        d.Set($"{prefix}_Continuity", (int)settings.Continuity);
        d.Set($"{prefix}_Collinear", settings.Collinear);
        d.Set($"{prefix}_Rebuild", settings.Rebuild);
    }

    private static SquareEdgeSettings ReadEdgeSettings(ArchivableDictionary d, string prefix)
    {
        return new SquareEdgeSettings
        {
            Continuity = (SquareEdgeContinuity)System.Math.Clamp(
                d.GetInteger($"{prefix}_Continuity", (int)SquareEdgeContinuity.G2), 0, 3),
            Collinear = d.GetBool($"{prefix}_Collinear", false),
            Rebuild = d.GetBool($"{prefix}_Rebuild", false)
        };
    }

    private static void WriteSegments(ArchivableDictionary d, string prefix, List<BoundarySegmentRef> segments)
    {
        d.Set($"{prefix}Count", segments.Count);
        for (int i = 0; i < segments.Count; i++)
        {
            var seg = segments[i];
            d.Set($"{prefix}_{i}_Obj", seg.ObjectId);
            d.Set($"{prefix}_{i}_Edge", seg.EdgeIndex);
            d.Set($"{prefix}_{i}_Face", seg.FaceIndex);
            if (seg.SupportObjectId != Guid.Empty && seg.SupportFaceIndex >= 0)
            {
                d.Set($"{prefix}_{i}_SupObj", seg.SupportObjectId);
                d.Set($"{prefix}_{i}_SupFace", seg.SupportFaceIndex);
            }
            if (seg.IsShortPathCos || seg.HasCosWarpEndpoints)
            {
                d.Set($"{prefix}_{i}_SpSU", seg.ShortPathStartU);
                d.Set($"{prefix}_{i}_SpSV", seg.ShortPathStartV);
                d.Set($"{prefix}_{i}_SpEU", seg.ShortPathEndU);
                d.Set($"{prefix}_{i}_SpEV", seg.ShortPathEndV);
            }
            if (seg.HasShortPathMid || seg.HasCosWarpMid)
            {
                d.Set($"{prefix}_{i}_SpMA", seg.ShortPathMidAlong);
                d.Set($"{prefix}_{i}_SpMB", seg.ShortPathMidAcross);
            }
        }
    }

    private static List<BoundarySegmentRef> ReadSegments(ArchivableDictionary d, string prefix)
    {
        var list = new List<BoundarySegmentRef>();
        int count = d.GetInteger($"{prefix}Count", 0);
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
        return list;
    }

    private static double ClampFinite(double value, double min, double max, double fallback)
    {
        if (!double.IsFinite(value))
            return fallback;
        return System.Math.Clamp(value, min, max);
    }
}
