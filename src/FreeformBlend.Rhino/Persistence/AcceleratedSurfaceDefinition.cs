using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using Rhino;
using Rhino.Collections;
using Rhino.DocObjects;
using Rhino.FileIO;
using Rhino.Geometry;
using Rhino.Runtime;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Persistent model for an Alias 2026.1-style Accelerated Surface feature serialized into
/// <see cref="ObjectAttributes.UserDictionary"/> under Option A (independent surfaces + auto Rhino Group
/// linked by shared <see cref="GroupFeatureId"/> and <see cref="MemberObjectIds"/>).
/// </summary>
public sealed class AcceleratedSurfaceDefinition
{
    public const string DictionaryKey = "FreeformAcceleratedSurface.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>Runtime object ID of the specific RhinoObject carrying this copy of the definition.</summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>Shared feature GUID linking all independent sibling surfaces in the same feature group.</summary>
    public Guid GroupFeatureId { get; set; } = Guid.NewGuid();

    /// <summary>0-based member index of this object within <see cref="MemberObjectIds"/>.</summary>
    public int MemberIndex { get; set; } = 0;

    /// <summary>Ordered list of all sibling RhinoObject IDs belonging to this feature group.</summary>
    public List<Guid> MemberObjectIds { get; set; } = new();

    /// <summary>Rhino document group index containing the sibling surfaces (-1 when single surface / ungrouped).</summary>
    public int RhinoGroupIndex { get; set; } = -1;

    /// <summary>Input boundary edges or Curves-on-Surface on parent Brep faces.</summary>
    public List<BoundarySegmentRef> InputSegments { get; set; } = new();

    /// <summary>Core Accelerated Surface solver parameters.</summary>
    public AcceleratedSurfaceParameters Parameters { get; set; } = new();

    /// <summary>Parent trim action applied on commit (default Off for safe non-destructive workflow).</summary>
    public AcceleratedTrimType TrimType { get; set; } = AcceleratedTrimType.Off;

    /// <summary>Immutable pre-trim parent snapshots captured when Automatic trim replaces parent faces.</summary>
    public List<PreTrimParentSnapshot> ParentPreTrims { get; set; } = new();

    /// <summary>Document curve IDs created when TrimType is CurvesOnSurface.</summary>
    public List<Guid> CreatedCosCurveIds { get; set; } = new();

    /// <summary>Whether the resolved input chain forms a closed loop.</summary>
    public bool IsClosedLoop { get; set; } = false;

    /// <summary>Whether Length can flip to negative values (true only for interior curves/COS).</summary>
    public bool CanFlipLengthSide { get; set; } = false;

    // Display, interaction, and history options.
    public bool ShowControlPolygon { get; set; } = true;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;
    public double DragSensitivity { get; set; } = 0.0;
    public bool AutoUpdateHistory { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;

    public AcceleratedSurfaceDefinition Clone()
    {
        var clonedPreTrims = new List<PreTrimParentSnapshot>(ParentPreTrims.Count);
        foreach (var snap in ParentPreTrims)
        {
            if (snap is not null)
                clonedPreTrims.Add(snap.Clone());
        }

        return new AcceleratedSurfaceDefinition
        {
            OwnerObjectId = OwnerObjectId,
            GroupFeatureId = GroupFeatureId,
            MemberIndex = MemberIndex,
            MemberObjectIds = new List<Guid>(MemberObjectIds),
            RhinoGroupIndex = RhinoGroupIndex,
            InputSegments = new List<BoundarySegmentRef>(InputSegments),
            Parameters = Parameters with { },
            TrimType = TrimType,
            ParentPreTrims = clonedPreTrims,
            CreatedCosCurveIds = new List<Guid>(CreatedCosCurveIds),
            IsClosedLoop = IsClosedLoop,
            CanFlipLengthSide = CanFlipLengthSide,
            ShowControlPolygon = ShowControlPolygon,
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

    /// <summary>
    /// Validates persisted pre-trim parent snapshots against the current document objects.
    /// When <paramref name="allowUntrimmedFallback"/> is true, attempts safe reconstruction for
    /// moved, rotated, CV-deformed, or reloaded trimmed parents.
    /// Callers MUST dispose all returned Brep instances when finished.
    /// </summary>
    public Dictionary<Guid, Brep> GetParentBrepOverrides(RhinoDoc doc, bool allowUntrimmedFallback = true)
    {
        var overrides = new Dictionary<Guid, Brep>();
        if (doc is null)
            return overrides;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
        foreach (var snap in ParentPreTrims)
        {
            if (snap is null || snap.ParentObjectId == Guid.Empty || overrides.ContainsKey(snap.ParentObjectId))
                continue;

            var rhObj = doc.Objects.FindId(snap.ParentObjectId);
            if (rhObj is null ||
                !RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? curBrep, out bool ownsCur) ||
                curBrep is null)
            {
                continue;
            }

            try
            {
                if (snap.MatchesCurrentParent(curBrep, tol))
                {
                    Brep? dup = snap.PreTrimBrep.DuplicateBrep();
                    if (dup is not null)
                        overrides[snap.ParentObjectId] = dup;
                }
                else if (allowUntrimmedFallback &&
                         curBrep.Faces.Count == 1 &&
                         snap.PreTrimBrep.Faces.Count == 1)
                {
                    BrepFace curFace = curBrep.Faces[0];
                    BrepFace snapFace = snap.PreTrimBrep.Faces[0];

                    if (snapFace.IsSurface && !curFace.IsSurface)
                    {
                        Brep? rebuilt = RebuildUntrimmedBrepFromFace(curFace);
                        if (rebuilt is not null)
                            overrides[snap.ParentObjectId] = rebuilt;
                    }
                    else
                    {
                        // Compute translation delta between current underlying surface center and snapshot center.
                        Point3d curCenter = GetSurfaceDomainCenter(curFace.UnderlyingSurface());
                        Point3d snapCenter = GetSurfaceDomainCenter(snapFace.UnderlyingSurface());
                        Brep? dup = snap.PreTrimBrep.DuplicateBrep();
                        if (dup is not null)
                        {
                            if (curCenter.IsValid && snapCenter.IsValid)
                            {
                                Vector3d delta = curCenter - snapCenter;
                                if (delta.Length > 1e-6)
                                    dup.Translate(delta);
                            }
                            overrides[snap.ParentObjectId] = dup;
                        }
                    }
                }
            }
            finally
            {
                if (ownsCur)
                    curBrep.Dispose();
            }
        }

        // Fallback when TrimType is Automatic, no PreTrim snapshot exists yet, and a referenced
        // single trimmed face has an invalid/missing input edge index (e.g. after reload or manual trim).
        if (allowUntrimmedFallback &&
            TrimType == AcceleratedTrimType.Automatic &&
            ParentPreTrims.Count == 0)
        {
            foreach (var seg in InputSegments)
            {
                Guid parentId = seg.SupportObjectId != Guid.Empty ? seg.SupportObjectId : seg.ObjectId;
                if (parentId == Guid.Empty || overrides.ContainsKey(parentId))
                    continue;

                var rhObj = doc.Objects.FindId(parentId);
                if (rhObj is null ||
                    !RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? curBrep, out bool ownsCur) ||
                    curBrep is null)
                {
                    continue;
                }

                try
                {
                    if (curBrep.Faces.Count != 1)
                        continue;

                    BrepFace curFace = curBrep.Faces[0];
                    if (curFace.IsSurface)
                        continue;

                    bool edgeMissing = seg.EdgeIndex >= 0 && seg.EdgeIndex >= curBrep.Edges.Count;
                    if (!edgeMissing)
                        continue;

                    Brep? rebuilt = RebuildUntrimmedBrepFromFace(curFace);
                    if (rebuilt is not null)
                        overrides[parentId] = rebuilt;
                }
                finally
                {
                    if (ownsCur)
                        curBrep.Dispose();
                }
            }
        }

        return overrides;
    }

    private static Brep? RebuildUntrimmedBrepFromFace(BrepFace face)
    {
        Surface? dupSrf = face.UnderlyingSurface()?.Duplicate() as Surface;
        if (dupSrf is null)
            return null;

        Brep? untrimmed = Brep.CreateFromSurface(dupSrf);
        dupSrf.Dispose();
        if (untrimmed is null || untrimmed.Faces.Count != 1)
        {
            untrimmed?.Dispose();
            return null;
        }

        if (face.OrientationIsReversed)
            untrimmed.Flip();

        return untrimmed;
    }

    private static Point3d GetSurfaceDomainCenter(Surface? srf)
    {
        if (srf is null) return Point3d.Unset;
        Interval du = srf.Domain(0);
        Interval dv = srf.Domain(1);
        return srf.PointAt(du.Mid, dv.Mid);
    }

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);
        d.Set("OwnerObjectId", OwnerObjectId);
        d.Set("GroupFeatureId", GroupFeatureId);
        d.Set("MemberIndex", MemberIndex);
        d.Set("RhinoGroupIndex", RhinoGroupIndex);
        d.Set("IsClosedLoop", IsClosedLoop);
        d.Set("CanFlipLengthSide", CanFlipLengthSide);
        d.Set("TrimType", (int)TrimType);

        d.Set("MemberCount", MemberObjectIds.Count);
        for (int i = 0; i < MemberObjectIds.Count; i++)
            d.Set($"Member_{i}", MemberObjectIds[i]);

        d.Set("CosCurveCount", CreatedCosCurveIds.Count);
        for (int i = 0; i < CreatedCosCurveIds.Count; i++)
            d.Set($"CosCurve_{i}", CreatedCosCurveIds[i]);

        WriteSegments(d, "InputSeg", InputSegments);

        var p = Parameters;
        d.Set("Length", p.Length);
        d.Set("NormalDistance", p.NormalDistance);
        d.Set("Continuity", (int)p.Continuity);
        d.Set("FormFactor", p.FormFactor);
        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("UDegree", p.UDegree);
        d.Set("USpans", p.USpans);
        d.Set("VDegree", p.VDegree);
        d.Set("VSpans", p.VSpans);
        d.Set("OutputType", (int)p.OutputType);
        d.Set("BezierSurfaces", p.BezierSurfaces);
        d.Set("StartFlow", (int)p.StartFlow);
        d.Set("EndFlow", (int)p.EndFlow);

        d.Set("PreTrimCount", ParentPreTrims.Count);
        for (int i = 0; i < ParentPreTrims.Count; i++)
            WritePreTrimSnapshot(d, $"PreTrim_{i}", ParentPreTrims[i]);

        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("DragUpdate", (int)DragUpdate);
        d.Set("DragSensitivity", DragSensitivity);
        d.Set("AutoUpdateHistory", AutoUpdateHistory);
        d.Set("UsesNativeHistory", UsesNativeHistory);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out AcceleratedSurfaceDefinition? def)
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

        var cosIds = new List<Guid>();
        int cosCount = d.GetInteger("CosCurveCount", 0);
        for (int i = 0; i < cosCount; i++)
        {
            Guid cid = d.GetGuid($"CosCurve_{i}", Guid.Empty);
            if (cid != Guid.Empty)
                cosIds.Add(cid);
        }

        var preTrims = new List<PreTrimParentSnapshot>();
        int preTrimCount = d.GetInteger("PreTrimCount", 0);
        for (int i = 0; i < preTrimCount; i++)
        {
            var snap = ReadPreTrimSnapshot(d, $"PreTrim_{i}");
            if (snap is not null)
                preTrims.Add(snap);
        }

        Guid groupFeatureId = d.GetGuid("GroupFeatureId", Guid.Empty);
        if (groupFeatureId == Guid.Empty)
            groupFeatureId = Guid.NewGuid();

        double length = d.GetDouble("Length", 10.0);
        if (!double.IsFinite(length)) length = 10.0;

        double normalDist = d.GetDouble("NormalDistance", 5.0);
        if (!double.IsFinite(normalDist)) normalDist = 5.0;

        double formFactor = d.GetDouble("FormFactor", 1.0);
        formFactor = double.IsFinite(formFactor) ? System.Math.Clamp(formFactor, 0.1, 2.0) : 1.0;

        int contInt = d.GetInteger("Continuity", (int)ContinuityOrder.G2);
        var continuity = (ContinuityOrder)System.Math.Clamp(contInt, (int)ContinuityOrder.G1, (int)ContinuityOrder.G3);

        var parameters = new AcceleratedSurfaceParameters
        {
            Length = length,
            NormalDistance = normalDist,
            Continuity = continuity,
            FormFactor = formFactor,
            ExplicitControl = d.GetBool("ExplicitControl", false),
            UDegree = System.Math.Clamp(d.GetInteger("UDegree", 5), 1, 9),
            USpans = System.Math.Clamp(d.GetInteger("USpans", 1), 1, 32),
            VDegree = System.Math.Clamp(d.GetInteger("VDegree", 3), 2, 9),
            VSpans = System.Math.Clamp(d.GetInteger("VSpans", 1), 1, 16),
            OutputType = (BlendOutputType)System.Math.Clamp(d.GetInteger("OutputType", (int)BlendOutputType.SingleSurface), 0, 1),
            BezierSurfaces = d.GetBool("BezierSurfaces", false),
            StartFlow = (AcceleratedFlowMode)System.Math.Clamp(d.GetInteger("StartFlow", (int)AcceleratedFlowMode.Default), 0, 2),
            EndFlow = (AcceleratedFlowMode)System.Math.Clamp(d.GetInteger("EndFlow", (int)AcceleratedFlowMode.Default), 0, 2)
        };

        def = new AcceleratedSurfaceDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            GroupFeatureId = groupFeatureId,
            MemberIndex = d.GetInteger("MemberIndex", 0),
            MemberObjectIds = memberIds,
            RhinoGroupIndex = d.GetInteger("RhinoGroupIndex", -1),
            InputSegments = segments,
            Parameters = parameters,
            TrimType = (AcceleratedTrimType)System.Math.Clamp(d.GetInteger("TrimType", (int)AcceleratedTrimType.Off), 0, 2),
            ParentPreTrims = preTrims,
            CreatedCosCurveIds = cosIds,
            IsClosedLoop = d.GetBool("IsClosedLoop", false),
            CanFlipLengthSide = d.GetBool("CanFlipLengthSide", false),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = System.Math.Clamp(d.GetDouble("DragSensitivity", 0.0), 0.0, 100.0),
            AutoUpdateHistory = d.GetBool("AutoUpdateHistory", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false)
        };

        return true;
    }

    public static bool TryReadFromObject(RhinoObject? obj, out AcceleratedSurfaceDefinition? def)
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
}
