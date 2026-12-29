using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Rail;
using Rhino.Collections;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Persistent model of an Alias-style Rail surface feature serialized into
/// <see cref="ObjectAttributes.UserDictionary"/> for Query Edit (<c>FreeformRailEdit</c>)
/// and automatic construction history updates (<see cref="RailHistoryHandler"/>).
/// Boundary slot indices:
///   0 -> Gen 1  (West,  u = 0)
///   1 -> Gen 2  (East,  u = 1)
///   2 -> Rail 1 (South, v = 0)
///   3 -> Rail 2 (North, v = 1)
/// </summary>
public sealed class RailDefinition
{
    public const string DictionaryKey = "FreeformRailDefinition";
    public const int HistoryVersion = 1;

    /// <summary>
    /// Runtime object ID of the committed RhinoObject that owns this definition.
    /// Prevents copied, mirrored, or pasted duplicates from remaining bound to original parents.
    /// </summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    public List<BoundarySegmentRef> Gen1Segments { get; set; } = new();
    public List<List<BoundarySegmentRef>> InteriorGenSegments { get; set; } = new();
    public List<BoundarySegmentRef> Gen2Segments { get; set; } = new();
    public List<BoundarySegmentRef> Rail1Segments { get; set; } = new();
    public List<BoundarySegmentRef> Rail2Segments { get; set; } = new();

    public RailParameters Parameters { get; set; } = new();

    // History, display, and diagnostic options
    public bool UsesNativeHistory { get; set; } = false;
    public bool AutoUpdateHistory { get; set; } = true;
    public bool ShowControlPolygon { get; set; } = true;
    public bool ShowContinuityLabels { get; set; } = true;
    public bool ShowDeviationComb { get; set; } = true;
    public double CombScale { get; set; } = 0.0;
    public G2MetricMode G2Metric { get; set; } = G2MetricMode.AliasNormalized;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;
    public double DragSensitivity { get; set; } = 0.0;

    /// <summary>Returns the segment list for 0-based boundary slot (0=Gen1, 1=Gen2, 2=Rail1, 3=Rail2).</summary>
    public List<BoundarySegmentRef> GetBoundarySegments(int slotIndex) => slotIndex switch
    {
        0 => Gen1Segments,
        1 => Gen2Segments,
        2 => Rail1Segments,
        3 => Rail2Segments,
        _ => throw new ArgumentOutOfRangeException(nameof(slotIndex), slotIndex, "Boundary slot must be in [0, 3].")
    };

    /// <summary>Replaces the segment list for 0-based boundary slot (0=Gen1, 1=Gen2, 2=Rail1, 3=Rail2).</summary>
    public void SetBoundarySegments(int slotIndex, List<BoundarySegmentRef> segments)
    {
        ArgumentNullException.ThrowIfNull(segments);
        switch (slotIndex)
        {
            case 0: Gen1Segments = segments; break;
            case 1: Gen2Segments = segments; break;
            case 2: Rail1Segments = segments; break;
            case 3: Rail2Segments = segments; break;
            default: throw new ArgumentOutOfRangeException(nameof(slotIndex), slotIndex, "Boundary slot must be in [0, 3].");
        }
    }

    public bool BoundaryHasSupportSurface(int slotIndex) =>
        Parameters.IsBoundaryActive(slotIndex) && GetBoundarySegments(slotIndex).Exists(s => s.HasSupportSurface);

    /// <summary>Returns all distinct non-empty parent Rhino object IDs across all active boundaries.</summary>
    public List<Guid> GetDistinctParentIds()
    {
        var ids = new List<Guid>(8);
        var seen = new HashSet<Guid>();

        for (int s = 0; s < 4; s++)
        {
            if (!Parameters.IsBoundaryActive(s))
                continue;

            foreach (var seg in GetBoundarySegments(s))
            {
                if (seg.ObjectId != Guid.Empty && seg.ObjectId != OwnerObjectId && seen.Add(seg.ObjectId))
                    ids.Add(seg.ObjectId);
                if (seg.SupportObjectId != Guid.Empty && seg.SupportObjectId != OwnerObjectId && seen.Add(seg.SupportObjectId))
                    ids.Add(seg.SupportObjectId);
            }
        }

        for (int m = 0; m < InteriorGenSegments.Count; m++)
        {
            foreach (var seg in InteriorGenSegments[m])
            {
                if (seg.ObjectId != Guid.Empty && seg.ObjectId != OwnerObjectId && seen.Add(seg.ObjectId))
                    ids.Add(seg.ObjectId);
                if (seg.SupportObjectId != Guid.Empty && seg.SupportObjectId != OwnerObjectId && seen.Add(seg.SupportObjectId))
                    ids.Add(seg.SupportObjectId);
            }
        }

        return ids;
    }

    public bool ReferencesObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        for (int s = 0; s < 4; s++)
        {
            if (!Parameters.IsBoundaryActive(s))
                continue;

            foreach (var seg in GetBoundarySegments(s))
            {
                if (seg.ObjectId == objectId || seg.SupportObjectId == objectId)
                    return true;
            }
        }

        for (int m = 0; m < InteriorGenSegments.Count; m++)
        {
            foreach (var seg in InteriorGenSegments[m])
            {
                if (seg.ObjectId == objectId || seg.SupportObjectId == objectId)
                    return true;
            }
        }

        return false;
    }

    public bool ReferencesAny(IReadOnlyCollection<Guid> objectIds)
    {
        if (objectIds is null || objectIds.Count == 0)
            return false;

        for (int s = 0; s < 4; s++)
        {
            if (!Parameters.IsBoundaryActive(s))
                continue;

            foreach (var seg in GetBoundarySegments(s))
            {
                if (seg.ObjectId != Guid.Empty && objectIds.Contains(seg.ObjectId))
                    return true;
                if (seg.SupportObjectId != Guid.Empty && objectIds.Contains(seg.SupportObjectId))
                    return true;
            }
        }

        for (int m = 0; m < InteriorGenSegments.Count; m++)
        {
            foreach (var seg in InteriorGenSegments[m])
            {
                if (seg.ObjectId != Guid.Empty && objectIds.Contains(seg.ObjectId))
                    return true;
                if (seg.SupportObjectId != Guid.Empty && objectIds.Contains(seg.SupportObjectId))
                    return true;
            }
        }

        return false;
    }

    public RailDefinition Clone()
    {
        var intClone = new List<List<BoundarySegmentRef>>(InteriorGenSegments.Count);
        for (int m = 0; m < InteriorGenSegments.Count; m++)
            intClone.Add(new List<BoundarySegmentRef>(InteriorGenSegments[m]));

        return new RailDefinition
        {
            OwnerObjectId = OwnerObjectId,
            Gen1Segments = new List<BoundarySegmentRef>(Gen1Segments),
            InteriorGenSegments = intClone,
            Gen2Segments = new List<BoundarySegmentRef>(Gen2Segments),
            Rail1Segments = new List<BoundarySegmentRef>(Rail1Segments),
            Rail2Segments = new List<BoundarySegmentRef>(Rail2Segments),
            Parameters = Parameters with
            {
                Gen1 = Parameters.Gen1 with { },
                Gen2 = Parameters.Gen2 with { },
                Rail1 = Parameters.Rail1 with { },
                Rail2 = Parameters.Rail2 with { }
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
    }

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);

        d.Set("OwnerObjectId", OwnerObjectId);

        WriteSegments(d, "Gen1Seg", Gen1Segments);
        d.Set("InteriorGenCount", InteriorGenSegments.Count);
        for (int m = 0; m < InteriorGenSegments.Count; m++)
            WriteSegments(d, $"IntGen{m}Seg", InteriorGenSegments[m]);
        WriteSegments(d, "Gen2Seg", Gen2Segments);
        WriteSegments(d, "Rail1Seg", Rail1Segments);
        WriteSegments(d, "Rail2Seg", Rail2Segments);

        var p = Parameters;
        d.Set("GenerationCount", p.EffectiveGenerationCount);
        d.Set("RailCount", p.EffectiveRailCount);
        d.Set("RebuildInteriorGens", p.RebuildInteriorGens);
        d.Set("CurveSegments", p.CurveSegments);
        d.Set("Rail1RangeStart", p.Rail1RangeStart);
        d.Set("Rail1RangeEnd", p.Rail1RangeEnd);
        d.Set("Rail2RangeStart", p.Rail2RangeStart);
        d.Set("Rail2RangeEnd", p.Rail2RangeEnd);
        d.Set("Gen1RangeStart", p.Gen1RangeStart);
        d.Set("Gen1RangeEnd", p.Gen1RangeEnd);

        WriteEdgeSettings(d, "Gen1", p.Gen1);
        WriteEdgeSettings(d, "Gen2", p.Gen2);
        WriteEdgeSettings(d, "Rail1", p.Rail1);
        WriteEdgeSettings(d, "Rail2", p.Rail2);

        d.Set("MonoSweepMode", (int)p.MonoSweepMode);
        d.Set("SweepPivot", (int)p.SweepPivot);
        d.Set("FixedCurve", (int)p.FixedCurve);
        d.Set("RotateXformDeg", p.RotateXformDeg);
        d.Set("ScaleXform", p.ScaleXform);

        d.Set("BiSweepMode", (int)p.BiSweepMode);
        d.Set("TransformControl", (int)p.TransformControl);
        d.Set("GenBlendValue", p.GenBlendValue);

        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("UDegree", p.UDegree);
        d.Set("USpans", p.USpans);
        d.Set("VDegree", p.VDegree);
        d.Set("VSpans", p.VSpans);
        d.Set("MaxNewSpans", p.MaxNewSpans);
        d.Set("InsertAtMidpoint", p.InsertAtMidpoint);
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

    public static bool TryFromDictionary(ArchivableDictionary? d, out RailDefinition? definition)
    {
        definition = null;
        if (d is null)
            return false;

        int genCount = System.Math.Clamp(d.GetInteger("GenerationCount", 1), 1, RailParameters.MaxGenerationCount);
        int railCount = System.Math.Clamp(d.GetInteger("RailCount", 2), 1, 2);

        var g1Segs = ReadSegments(d, "Gen1Seg");
        int intGenCount = System.Math.Clamp(d.GetInteger("InteriorGenCount", 0), 0, RailParameters.MaxGenerationCount - 2);
        var intGenSegs = new List<List<BoundarySegmentRef>>(intGenCount);
        for (int m = 0; m < intGenCount; m++)
        {
            var segs = ReadSegments(d, $"IntGen{m}Seg");
            if (segs.Count > 0)
                intGenSegs.Add(segs);
        }
        var g2Segs = ReadSegments(d, "Gen2Seg");
        var r1Segs = ReadSegments(d, "Rail1Seg");
        var r2Segs = ReadSegments(d, "Rail2Seg");

        if (g1Segs.Count == 0 || r1Segs.Count == 0)
            return false;
        if (genCount >= 2 && g2Segs.Count == 0)
            return false;
        if (genCount >= 3 && intGenSegs.Count == 0)
            return false;
        if (intGenSegs.Count > 0)
            genCount = intGenSegs.Count + 2;
        if (railCount >= 2 && r2Segs.Count == 0)
            return false;

        definition = new RailDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            Gen1Segments = g1Segs,
            InteriorGenSegments = intGenSegs,
            Gen2Segments = g2Segs,
            Rail1Segments = r1Segs,
            Rail2Segments = r2Segs,
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            AutoUpdateHistory = d.GetBool("AutoUpdateHistory", true),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            ShowContinuityLabels = d.GetBool("ShowContinuityLabels", true),
            ShowDeviationComb = d.GetBool("ShowDeviationComb", true),
            CombScale = ClampFinite(d.GetDouble("CombScale", 0.0), 0.0, 10000.0, 0.0),
            G2Metric = (G2MetricMode)System.Math.Clamp(d.GetInteger("G2Metric", (int)G2MetricMode.AliasNormalized), 0, 1),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = ClampFinite(d.GetDouble("DragSensitivityPct", 0.0), 0.0, 100.0, 0.0),
            Parameters = new RailParameters
            {
                GenerationCount = genCount,
                RailCount = railCount,
                RebuildInteriorGens = d.GetBool("RebuildInteriorGens", false),
                CurveSegments = d.GetBool("CurveSegments", false),
                Rail1RangeStart = ClampFinite(d.GetDouble("Rail1RangeStart", 0.0), 0.0, 1.0 - RailParameters.MinCurveSegmentGap, 0.0),
                Rail1RangeEnd = ClampFinite(d.GetDouble("Rail1RangeEnd", 1.0), RailParameters.MinCurveSegmentGap, 1.0, 1.0),
                Rail2RangeStart = ClampFinite(d.GetDouble("Rail2RangeStart", 0.0), 0.0, 1.0 - RailParameters.MinCurveSegmentGap, 0.0),
                Rail2RangeEnd = ClampFinite(d.GetDouble("Rail2RangeEnd", 1.0), RailParameters.MinCurveSegmentGap, 1.0, 1.0),
                Gen1RangeStart = ClampFinite(d.GetDouble("Gen1RangeStart", 0.0), 0.0, 1.0 - RailParameters.MinCurveSegmentGap, 0.0),
                Gen1RangeEnd = ClampFinite(d.GetDouble("Gen1RangeEnd", 1.0), RailParameters.MinCurveSegmentGap, 1.0, 1.0),
                Gen1 = ReadEdgeSettings(d, "Gen1"),
                Gen2 = ReadEdgeSettings(d, "Gen2"),
                Rail1 = ReadEdgeSettings(d, "Rail1"),
                Rail2 = ReadEdgeSettings(d, "Rail2"),
                MonoSweepMode = (MonoRailSweepMode)System.Math.Clamp(d.GetInteger("MonoSweepMode", 0), 0, 1),
                SweepPivot = (RailSweepPivotMode)System.Math.Clamp(d.GetInteger("SweepPivot", 0), 0, 0),
                FixedCurve = (RailFixedCurve)System.Math.Clamp(d.GetInteger("FixedCurve", 0), 0, 1),
                RotateXformDeg = ClampFinite(d.GetDouble("RotateXformDeg", 0.0), -3600.0, 3600.0, 0.0),
                ScaleXform = ClampFinite(d.GetDouble("ScaleXform", 1.0), 0.01, 100.0, 1.0),
                BiSweepMode = (BiRailSweepMode)System.Math.Clamp(d.GetInteger("BiSweepMode", 0), 0, 0),
                TransformControl = (BiRailTransformControl)System.Math.Clamp(d.GetInteger("TransformControl", 0), 0, 1),
                GenBlendValue = ClampFinite(d.GetDouble("GenBlendValue", 0.50), 0.0, 1.0, 0.50),
                ExplicitControl = d.GetBool("ExplicitControl", false),
                UDegree = System.Math.Clamp(d.GetInteger("UDegree", 5), 1, 9),
                USpans = System.Math.Clamp(d.GetInteger("USpans", 1), 1, RailSolver.MaxExplicitSpans),
                VDegree = System.Math.Clamp(d.GetInteger("VDegree", 5), 1, 9),
                VSpans = System.Math.Clamp(d.GetInteger("VSpans", 1), 1, RailSolver.MaxExplicitSpans),
                MaxNewSpans = System.Math.Clamp(d.GetInteger("MaxNewSpans", 10), 0, RailSolver.MaxAutoNewSpansLimit),
                InsertAtMidpoint = d.GetBool("InsertAtMidpoint", true),
                FairingWeight = ClampFinite(d.GetDouble("FairingWeight", 0.0), 0.0, 1.0, 0.0),
                ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(
                    d.GetInteger("ContinuityCheck", (int)AlignContinuityCheckType.ToolDefined), 0, 3)
            }
        };

        return true;
    }

    public static bool TryReadFromObject(RhinoObject? rhObj, out RailDefinition? definition)
    {
        definition = null;
        if (rhObj is null)
            return false;

        var ud = rhObj.Attributes.UserDictionary;
        if (ud is null || !ud.ContainsKey(DictionaryKey))
            return false;

        var sub = ud.GetDictionary(DictionaryKey);
        return TryFromDictionary(sub, out definition);
    }

    public void WriteToAttributes(ObjectAttributes attrs)
    {
        ArgumentNullException.ThrowIfNull(attrs);
        attrs.UserDictionary.Set(DictionaryKey, ToDictionary());
    }

    public static void RemoveFromAttributes(ObjectAttributes attrs)
    {
        ArgumentNullException.ThrowIfNull(attrs);
        attrs.UserDictionary.Remove(DictionaryKey);
    }

    private static void WriteEdgeSettings(ArchivableDictionary d, string prefix, RailEdgeSettings e)
    {
        d.Set($"{prefix}.Continuity", (int)e.Continuity);
        d.Set($"{prefix}.Collinear", e.Collinear);
        d.Set($"{prefix}.Rebuild", e.Rebuild);
    }

    private static RailEdgeSettings ReadEdgeSettings(ArchivableDictionary d, string prefix) => new()
    {
        Continuity = (RailEdgeContinuity)System.Math.Clamp(
            d.GetInteger($"{prefix}.Continuity", (int)RailEdgeContinuity.G2), 0, 3),
        Collinear = d.GetBool($"{prefix}.Collinear", false),
        Rebuild = d.GetBool($"{prefix}.Rebuild", false)
    };

    private static void WriteSegments(ArchivableDictionary d, string prefix, List<BoundarySegmentRef> segs)
    {
        d.Set($"{prefix}Count", segs.Count);
        for (int i = 0; i < segs.Count; i++)
        {
            var seg = segs[i];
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
        int count = System.Math.Clamp(d.GetInteger($"{prefix}Count", 0), 0, 256);
        var list = new List<BoundarySegmentRef>(count);
        for (int i = 0; i < count; i++)
        {
            Guid objId = d.GetGuid($"{prefix}_{i}_Obj", Guid.Empty);
            if (objId == Guid.Empty)
                continue;

            int edgeIdx = d.GetInteger($"{prefix}_{i}_Edge", -1);
            int faceIdx = d.GetInteger($"{prefix}_{i}_Face", -1);
            Guid supObjId = d.GetGuid($"{prefix}_{i}_SupObj", Guid.Empty);
            int supFaceIdx = d.GetInteger($"{prefix}_{i}_SupFace", -1);
            double spSU = d.GetDouble($"{prefix}_{i}_SpSU", double.NaN);
            double spSV = d.GetDouble($"{prefix}_{i}_SpSV", double.NaN);
            double spEU = d.GetDouble($"{prefix}_{i}_SpEU", double.NaN);
            double spEV = d.GetDouble($"{prefix}_{i}_SpEV", double.NaN);
            double spMA = d.GetDouble($"{prefix}_{i}_SpMA", double.NaN);
            double spMB = d.GetDouble($"{prefix}_{i}_SpMB", double.NaN);
            list.Add(new BoundarySegmentRef(objId, edgeIdx, faceIdx, supObjId, supFaceIdx, spSU, spSV, spEU, spEV, spMA, spMB));
        }

        return list;
    }

    private static double ClampFinite(double value, double min, double max, double fallback) =>
        double.IsFinite(value) ? System.Math.Clamp(value, min, max) : fallback;
}
