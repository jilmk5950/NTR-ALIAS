using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino.Collections;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Persistent model for an Alias-style Multi-Surface Draft feature serialized into
/// <see cref="ObjectAttributes.UserDictionary"/> under Option A (independent surfaces + auto Rhino Group
/// linked by shared <see cref="GroupFeatureId"/> and <see cref="MemberObjectIds"/>).
/// </summary>
public sealed class DraftDefinition
{
    public const string DictionaryKey = "FreeformDraft.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>Runtime object ID of the specific RhinoObject carrying this copy of the definition.</summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>Shared feature GUID linking all independent sibling surfaces in the same Draft group.</summary>
    public Guid GroupFeatureId { get; set; } = Guid.NewGuid();

    /// <summary>0-based member index of this object within <see cref="MemberObjectIds"/>.</summary>
    public int MemberIndex { get; set; } = 0;

    /// <summary>Ordered list of all sibling RhinoObject IDs belonging to this Draft feature group.</summary>
    public List<Guid> MemberObjectIds { get; set; } = new();

    /// <summary>Rhino document group index containing the sibling surfaces (-1 when single surface / ungrouped).</summary>
    public int RhinoGroupIndex { get; set; } = -1;

    /// <summary>Input boundary edges, free curves, or COS segments.</summary>
    public List<BoundarySegmentRef> InputSegments { get; set; } = new();

    /// <summary>Core Multi-Surface Draft parameters.</summary>
    public DraftParameters Parameters { get; set; } = new();

    /// <summary>Whether the resolved input chain forms a closed loop.</summary>
    public bool IsClosedLoop { get; set; } = false;

    // Display, interaction, and history options
    public bool ShowControlPolygon { get; set; } = true;
    public bool ShowPullVector { get; set; } = true;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;
    public double DragSensitivity { get; set; } = 0.0;
    public bool AutoUpdateHistory { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;

    public DraftDefinition Clone()
    {
        return new DraftDefinition
        {
            OwnerObjectId = OwnerObjectId,
            GroupFeatureId = GroupFeatureId,
            MemberIndex = MemberIndex,
            MemberObjectIds = new List<Guid>(MemberObjectIds),
            RhinoGroupIndex = RhinoGroupIndex,
            InputSegments = new List<BoundarySegmentRef>(InputSegments),
            Parameters = Parameters with
            {
                PullVector = Parameters.PullVector with { },
                VariableStations = Parameters.VariableStations is { Count: > 0 }
                    ? new List<VariableDraftStation>(Parameters.VariableStations)
                    : null,
                FlippedChainIndices = Parameters.FlippedChainIndices is { Count: > 0 }
                    ? new List<int>(Parameters.FlippedChainIndices)
                    : null
            },
            IsClosedLoop = IsClosedLoop,
            ShowControlPolygon = ShowControlPolygon,
            ShowPullVector = ShowPullVector,
            DragUpdate = DragUpdate,
            DragSensitivity = DragSensitivity,
            AutoUpdateHistory = AutoUpdateHistory,
            UsesNativeHistory = UsesNativeHistory
        };
    }

    public List<Guid> GetDistinctParentIds()
    {
        var ids = new List<Guid>(InputSegments.Count);
        var seen = new HashSet<Guid>();

        foreach (var seg in InputSegments)
        {
            if (seg.ObjectId != Guid.Empty && seg.ObjectId != OwnerObjectId && seen.Add(seg.ObjectId))
                ids.Add(seg.ObjectId);
            if (seg.SupportObjectId != Guid.Empty && seg.SupportObjectId != OwnerObjectId && seen.Add(seg.SupportObjectId))
                ids.Add(seg.SupportObjectId);
        }

        return ids;
    }

    public bool ReferencesObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        foreach (var seg in InputSegments)
        {
            if (seg.ObjectId == objectId || seg.SupportObjectId == objectId)
                return true;
        }

        return false;
    }

    public bool ReferencesAny(HashSet<Guid> objectIds)
    {
        if (objectIds is null || objectIds.Count == 0)
            return false;

        foreach (var seg in InputSegments)
        {
            if ((seg.ObjectId != Guid.Empty && objectIds.Contains(seg.ObjectId)) ||
                (seg.SupportObjectId != Guid.Empty && objectIds.Contains(seg.SupportObjectId)))
            {
                return true;
            }
        }

        return false;
    }

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);
        d.Set("OwnerObjectId", OwnerObjectId);
        d.Set("GroupFeatureId", GroupFeatureId);
        d.Set("MemberIndex", MemberIndex);
        d.Set("RhinoGroupIndex", RhinoGroupIndex);
        d.Set("IsClosedLoop", IsClosedLoop);

        d.Set("MemberCount", MemberObjectIds.Count);
        for (int i = 0; i < MemberObjectIds.Count; i++)
            d.Set($"Member_{i}", MemberObjectIds[i]);

        WriteSegments(d, "InputSeg", InputSegments);

        var p = Parameters;
        d.Set("DraftType", (int)p.Type);
        d.Set("AngleMode", (int)p.AngleMode);
        d.Set("PullMode", (int)p.PullVector.Mode);
        d.Set("PullRespectCPlane", p.PullVector.RespectCPlane);
        d.Set("PullCustomX", p.PullVector.CustomDirection.X);
        d.Set("PullCustomY", p.PullVector.CustomDirection.Y);
        d.Set("PullCustomZ", p.PullVector.CustomDirection.Z);
        d.Set("PullSavedViewX", p.PullVector.SavedViewDirection.X);
        d.Set("PullSavedViewY", p.PullVector.SavedViewDirection.Y);
        d.Set("PullSavedViewZ", p.PullVector.SavedViewDirection.Z);
        d.Set("Length", p.Length);
        d.Set("AngleDegrees", p.AngleDegrees);
        d.Set("FlipDirection", p.FlipDirection);
        d.Set("FlipAngle", p.FlipAngle);
        d.Set("DoubleSided", p.DoubleSided);
        d.Set("DoubleSidedSingleSurface", p.DoubleSidedSingleSurface);
        d.Set("IntersectFlanges", p.IntersectFlanges);
        d.Set("TrimConvert", p.TrimConvert);
        d.Set("OutputType", (int)p.OutputType);
        d.Set("BezierSurfaces", p.BezierSurfaces);
        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("UDegree", p.UDegree);
        d.Set("USpans", p.USpans);
        d.Set("MaxSpans", p.USpans);

        d.Set("CrownMode", (int)p.CrownMode);
        d.Set("Crown", p.Crown);
        d.Set("FlipCrown", p.FlipCrown);
        d.Set("CrownShape", p.CrownShape);
        d.Set("CrownPosition", p.CrownPosition);

        d.Set("VariableDraft", p.VariableDraft);
        int stnCount = p.VariableStations?.Count ?? 0;
        d.Set("VarStn_Count", stnCount);
        if (p.VariableStations is not null)
        {
            for (int i = 0; i < stnCount; i++)
            {
                var st = p.VariableStations[i];
                d.Set($"VarStn_{i}_U", st.ParamU);
                d.Set($"VarStn_{i}_L", st.Length);
                d.Set($"VarStn_{i}_A", st.AngleDegrees);
            }
        }

        int flipChainCount = p.FlippedChainIndices?.Count ?? 0;
        d.Set("FlipChain_Count", flipChainCount);
        if (p.FlippedChainIndices is not null)
        {
            for (int i = 0; i < flipChainCount; i++)
                d.Set($"FlipChain_{i}", p.FlippedChainIndices[i]);
        }

        d.Set("ModifyRange", p.ModifyRange);
        d.Set("RangeStart", p.RangeStart);
        d.Set("RangeEnd", p.RangeEnd);

        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("ShowPullVector", ShowPullVector);
        d.Set("DragUpdate", (int)DragUpdate);
        d.Set("DragSensitivity", DragSensitivity);
        d.Set("AutoUpdateHistory", AutoUpdateHistory);
        d.Set("UsesNativeHistory", UsesNativeHistory);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out DraftDefinition? def)
    {
        def = null;
        if (d is null)
            return false;

        var segments = ReadSegments(d, "InputSeg");
        if (segments.Count == 0)
            return false;

        var memberIds = new List<Guid>();
        int memberCount = d.GetInteger("MemberCount", 0);
        for (int i = 0; i < memberCount; i++)
        {
            Guid mid = d.GetGuid($"Member_{i}", Guid.Empty);
            if (mid != Guid.Empty)
                memberIds.Add(mid);
        }

        Guid groupFeatureId = d.GetGuid("GroupFeatureId", Guid.Empty);
        if (groupFeatureId == Guid.Empty)
            groupFeatureId = Guid.NewGuid();

        var pullSpec = new AlignVectorSpec
        {
            Mode = (AlignVectorMode)System.Math.Clamp(d.GetInteger("PullMode", (int)AlignVectorMode.Z), 0, 5),
            RespectCPlane = d.GetBool("PullRespectCPlane", false),
            CustomDirection = new Vec3(
                d.GetDouble("PullCustomX", 0.0),
                d.GetDouble("PullCustomY", 0.0),
                d.GetDouble("PullCustomZ", 1.0)),
            SavedViewDirection = new Vec3(
                d.GetDouble("PullSavedViewX", 0.0),
                d.GetDouble("PullSavedViewY", 0.0),
                d.GetDouble("PullSavedViewZ", 0.0))
        };

        var crownMode = (CrownMode)System.Math.Clamp(d.GetInteger("CrownMode", (int)CrownMode.Off), 0, 2);
        double maxCrown = crownMode == CrownMode.Absolute ? 50.0 : 0.50;

        bool variableDraft = d.GetBool("VariableDraft", false);
        int stnCount = d.GetInteger("VarStn_Count", 0);
        List<VariableDraftStation>? varStations = null;
        if (stnCount > 0)
        {
            varStations = new List<VariableDraftStation>(stnCount);
            for (int i = 0; i < stnCount; i++)
            {
                double u = System.Math.Clamp(d.GetDouble($"VarStn_{i}_U", 0.0), 0.0, 1.0);
                double l = System.Math.Max(1e-4, d.GetDouble($"VarStn_{i}_L", 10.0));
                double a = d.GetDouble($"VarStn_{i}_A", 0.0);
                varStations.Add(new VariableDraftStation(u, l, a));
            }
        }

        int flipChainCount = d.GetInteger("FlipChain_Count", 0);
        List<int>? flippedChains = null;
        if (flipChainCount > 0)
        {
            flippedChains = new List<int>(flipChainCount);
            for (int i = 0; i < flipChainCount; i++)
            {
                int ci = d.GetInteger($"FlipChain_{i}", -1);
                if (ci >= 0 && !flippedChains.Contains(ci))
                    flippedChains.Add(ci);
            }
            if (flippedChains.Count == 0)
                flippedChains = null;
        }

        bool modifyRange = d.GetBool("ModifyRange", false);
        double rangeStart = System.Math.Clamp(d.GetDouble("RangeStart", 0.0), 0.0, 0.98);
        double rangeEnd = System.Math.Clamp(d.GetDouble("RangeEnd", 1.0), rangeStart + 0.02, 1.0);

        var parameters = new DraftParameters
        {
            Type = (DraftType)System.Math.Clamp(d.GetInteger("DraftType", (int)DraftType.Draft), 0, 1),
            AngleMode = (DraftAngleMode)System.Math.Clamp(d.GetInteger("AngleMode", (int)DraftAngleMode.TrueMoldDraft), 0, 1),
            PullVector = pullSpec,
            Length = d.GetDouble("Length", 10.0),
            AngleDegrees = d.GetDouble("AngleDegrees", 0.0),
            FlipDirection = d.GetBool("FlipDirection", false),
            FlipAngle = d.GetBool("FlipAngle", false),
            DoubleSided = d.GetBool("DoubleSided", false),
            DoubleSidedSingleSurface = d.GetBool("DoubleSidedSingleSurface", false),
            IntersectFlanges = d.GetBool("IntersectFlanges", true),
            TrimConvert = d.GetBool("TrimConvert", false),
            OutputType = (BlendOutputType)System.Math.Clamp(d.GetInteger("OutputType", (int)BlendOutputType.SingleSurface), 0, 1),
            BezierSurfaces = d.GetBool("BezierSurfaces", false),
            ExplicitControl = d.GetBool("ExplicitControl", false),
            UDegree = d.GetInteger("UDegree", 3),
            USpans = d.ContainsKey("USpans") ? d.GetInteger("USpans", 1) : d.GetInteger("MaxSpans", 1),
            CrownMode = crownMode,
            Crown = System.Math.Clamp(d.GetDouble("Crown", 0.05), 0.0, maxCrown),
            FlipCrown = d.GetBool("FlipCrown", false),
            CrownShape = System.Math.Clamp(d.GetDouble("CrownShape", 1.0), 0.20, 2.00),
            CrownPosition = System.Math.Clamp(d.GetDouble("CrownPosition", 0.0), -1.0, 1.0),
            VariableDraft = variableDraft,
            VariableStations = varStations,
            FlippedChainIndices = flippedChains,
            ModifyRange = modifyRange,
            RangeStart = rangeStart,
            RangeEnd = rangeEnd
        };

        def = new DraftDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            GroupFeatureId = groupFeatureId,
            MemberIndex = d.GetInteger("MemberIndex", 0),
            MemberObjectIds = memberIds,
            RhinoGroupIndex = d.GetInteger("RhinoGroupIndex", -1),
            InputSegments = segments,
            Parameters = parameters,
            IsClosedLoop = d.GetBool("IsClosedLoop", false),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            ShowPullVector = d.GetBool("ShowPullVector", true),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = System.Math.Clamp(d.GetDouble("DragSensitivity", 0.0), 0.0, 100.0),
            AutoUpdateHistory = d.GetBool("AutoUpdateHistory", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false)
        };

        return true;
    }

    public static bool TryReadFromObject(RhinoObject? obj, out DraftDefinition? def)
    {
        def = null;
        if (obj?.Attributes?.UserDictionary is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetValue(DictionaryKey, out object? raw) ||
            raw is not ArchivableDictionary dict)
        {
            return false;
        }

        return TryFromDictionary(dict, out def);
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

    private static void WriteSegments(ArchivableDictionary d, string prefix, IReadOnlyList<BoundarySegmentRef> segs)
    {
        d.Set($"{prefix}_Count", segs.Count);
        for (int i = 0; i < segs.Count; i++)
        {
            var s = segs[i];
            string p = $"{prefix}_{i}";
            d.Set($"{p}_ObjId", s.ObjectId);
            d.Set($"{p}_Edge", s.EdgeIndex);
            d.Set($"{p}_Face", s.FaceIndex);
            if (s.SupportObjectId != Guid.Empty)
            {
                d.Set($"{p}_SupObjId", s.SupportObjectId);
                d.Set($"{p}_SupFace", s.SupportFaceIndex);
            }
            if (double.IsFinite(s.ShortPathStartU)) d.Set($"{p}_SpU0", s.ShortPathStartU);
            if (double.IsFinite(s.ShortPathStartV)) d.Set($"{p}_SpV0", s.ShortPathStartV);
            if (double.IsFinite(s.ShortPathEndU)) d.Set($"{p}_SpU1", s.ShortPathEndU);
            if (double.IsFinite(s.ShortPathEndV)) d.Set($"{p}_SpV1", s.ShortPathEndV);
            if (double.IsFinite(s.ShortPathMidAlong)) d.Set($"{p}_SpMA", s.ShortPathMidAlong);
            if (double.IsFinite(s.ShortPathMidAcross)) d.Set($"{p}_SpMC", s.ShortPathMidAcross);
        }
    }

    private static List<BoundarySegmentRef> ReadSegments(ArchivableDictionary d, string prefix)
    {
        int count = d.GetInteger($"{prefix}_Count", 0);
        var list = new List<BoundarySegmentRef>(System.Math.Max(count, 0));

        for (int i = 0; i < count; i++)
        {
            string p = $"{prefix}_{i}";
            Guid objId = d.GetGuid($"{p}_ObjId", Guid.Empty);
            if (objId == Guid.Empty)
                continue;

            int edge = d.GetInteger($"{p}_Edge", -1);
            int face = d.GetInteger($"{p}_Face", -1);
            Guid supObj = d.GetGuid($"{p}_SupObjId", Guid.Empty);
            int supFace = d.GetInteger($"{p}_SupFace", -1);
            double u0 = d.GetDouble($"{p}_SpU0", double.NaN);
            double v0 = d.GetDouble($"{p}_SpV0", double.NaN);
            double u1 = d.GetDouble($"{p}_SpU1", double.NaN);
            double v1 = d.GetDouble($"{p}_SpV1", double.NaN);
            double ma = d.GetDouble($"{p}_SpMA", double.NaN);
            double mc = d.GetDouble($"{p}_SpMC", double.NaN);

            list.Add(new BoundarySegmentRef(objId, edge, face, supObj, supFace, u0, v0, u1, v1, ma, mc));
        }

        return list;
    }
}
