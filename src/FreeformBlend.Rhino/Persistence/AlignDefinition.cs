using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino.Collections;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Classification of the Master (target) geometry referenced by an Alias-style Align feature.
/// </summary>
public enum AlignMasterKind
{
    SurfaceEdge = 0,
    EdgeChain = 1,
    FreeCurve = 2,
    SurfaceIsoparm = 3,
    ProjectedSurface = 4
}

/// <summary>
/// Persistent reference to a single Master edge, curve, or surface isoparm target.
/// </summary>
public readonly record struct AlignMasterRef(
    AlignMasterKind Kind,
    Guid ObjectId,
    int EdgeIndex = -1,
    int FaceIndex = -1,
    int IsoDirection = 0,
    double IsoParam = 0.5,
    Guid SupportObjectId = default,
    int SupportFaceIndex = -1)
{
    public bool IsValid => ObjectId != Guid.Empty;
    public bool HasSurface => Kind == AlignMasterKind.SurfaceEdge
        || Kind == AlignMasterKind.EdgeChain
        || Kind == AlignMasterKind.SurfaceIsoparm
        || Kind == AlignMasterKind.ProjectedSurface
        || (SupportObjectId != Guid.Empty && SupportFaceIndex >= 0);
}

/// <summary>
/// Persistent model of an Alias-style Surface Edge Align feature serialized into
/// <see cref="ObjectAttributes.UserDictionary"/> for Query Edit (<c>FreeformAlignEdit</c>)
/// and automatic Master-change history replay (<see cref="AlignHistoryHandler"/>).
/// Stores a compact snapshot of the pre-align base surface so In-Place edits can re-solve
/// cleanly without cumulative drift whenever the Master surface changes.
/// </summary>
public sealed class AlignDefinition
{
    public const string DictionaryKey = "FreeformAlign.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>
    /// Runtime ObjectId of the committed RhinoObject that owns this Align definition.
    /// Prevents copied/mirrored/pasted duplicates from remaining bound to the original Master.
    /// </summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>
    /// Input (slave) surface object ID (same as <see cref="OwnerObjectId"/> in In-Place mode;
    /// original preserved surface ID in KeepOriginal mode).
    /// </summary>
    public Guid InputObjectId { get; set; } = Guid.Empty;

    public int InputEdgeIndex { get; set; } = -1;
    public int InputFaceIndex { get; set; } = 0;
    public SurfaceBoundarySide InputSide { get; set; } = SurfaceBoundarySide.SouthVMin;

    /// <summary>
    /// Ordered Master reference segment(s) (1 item for single edge/curve/isoparm, N items for chained edges).
    /// </summary>
    public List<AlignMasterRef> MasterSegments { get; set; } = new();

    /// <summary>
    /// All supporting target surface/polysurface object IDs for a Curve-on-Surface (COS) master
    /// promoted from a multi-surface Project alignment via Use COS.
    /// </summary>
    public List<Guid> CosSupportObjectIds { get; set; } = new();

    /// <summary>Core mathematical Align parameters.</summary>
    public AlignParameters Parameters { get; set; } = new();

    /// <summary>
    /// Compact pre-align base NURBS surface snapshot used for drift-free In-Place history updates
    /// and Query Edit re-opening.
    /// </summary>
    public BSplineSurfaceData? BaseSurfaceSnapshot { get; set; }

    /// <summary>
    /// Fingerprint of the last committed aligned surface control points so <see cref="AlignHistoryHandler"/>
    /// can distinguish direct user edits to the aligned surface (break history) from Master edits.
    /// </summary>
    public long LastCommittedGeometryHash { get; set; }

    // Display, Diagnostics & Interaction options
    public bool ShowControlPolygon { get; set; } = true;
    public bool EnableProxyDisplay { get; set; } = false;
    public bool ShowDeviationComb { get; set; } = true;

    /// <summary>Deviation comb height multiplier (0.0 = Auto-scale).</summary>
    public double CombScale { get; set; } = 0.0;

    public G2MetricMode G2Metric { get; set; } = G2MetricMode.AliasNormalized;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;
    public double DragSensitivity { get; set; } = 0.0;
    public bool CreateHistory { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;

    public bool HasMasterSurface => MasterSegments.Exists(m => m.HasSurface) || CosSupportObjectIds.Count > 0;

    public bool ReferencesMasterObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        foreach (var seg in MasterSegments)
        {
            if (seg.ObjectId == objectId || seg.SupportObjectId == objectId)
                return true;
        }

        return CosSupportObjectIds.Contains(objectId);
    }

    public bool ReferencesAnyParent(IReadOnlyCollection<Guid> objectIds)
    {
        if (objectIds.Count == 0)
            return false;

        if (Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
            InputObjectId != Guid.Empty &&
            InputObjectId != OwnerObjectId &&
            objectIds.Contains(InputObjectId))
        {
            return true;
        }

        foreach (var seg in MasterSegments)
        {
            if (seg.ObjectId != Guid.Empty && objectIds.Contains(seg.ObjectId))
                return true;
            if (seg.SupportObjectId != Guid.Empty && objectIds.Contains(seg.SupportObjectId))
                return true;
        }

        foreach (var supId in CosSupportObjectIds)
        {
            if (supId != Guid.Empty && objectIds.Contains(supId))
                return true;
        }

        return false;
    }

    public IReadOnlyList<Guid> CollectParentIds()
    {
        var ids = new List<Guid>(MasterSegments.Count + CosSupportObjectIds.Count + 1);
        var seen = new HashSet<Guid>();

        if (Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
            InputObjectId != Guid.Empty &&
            InputObjectId != OwnerObjectId &&
            seen.Add(InputObjectId))
        {
            ids.Add(InputObjectId);
        }

        foreach (var seg in MasterSegments)
        {
            if (seg.ObjectId != Guid.Empty && seg.ObjectId != OwnerObjectId && seen.Add(seg.ObjectId))
                ids.Add(seg.ObjectId);
            if (seg.SupportObjectId != Guid.Empty && seg.SupportObjectId != OwnerObjectId && seen.Add(seg.SupportObjectId))
                ids.Add(seg.SupportObjectId);
        }

        foreach (var supId in CosSupportObjectIds)
        {
            if (supId != Guid.Empty && supId != OwnerObjectId && seen.Add(supId))
                ids.Add(supId);
        }

        return ids;
    }

    public AlignDefinition Clone() => new()
    {
        OwnerObjectId = OwnerObjectId,
        InputObjectId = InputObjectId,
        InputEdgeIndex = InputEdgeIndex,
        InputFaceIndex = InputFaceIndex,
        InputSide = InputSide,
        MasterSegments = new List<AlignMasterRef>(MasterSegments),
        CosSupportObjectIds = new List<Guid>(CosSupportObjectIds),
        Parameters = Parameters with
        {
            CustomCvOffsets = Parameters.CustomCvOffsets is { Count: > 0 }
                ? new List<CvOffsetEntry>(Parameters.CustomCvOffsets)
                : null
        },
        BaseSurfaceSnapshot = CloneSurfaceData(BaseSurfaceSnapshot),
        LastCommittedGeometryHash = LastCommittedGeometryHash,
        ShowControlPolygon = ShowControlPolygon,
        EnableProxyDisplay = EnableProxyDisplay,
        ShowDeviationComb = ShowDeviationComb,
        CombScale = CombScale,
        G2Metric = G2Metric,
        DragUpdate = DragUpdate,
        DragSensitivity = DragSensitivity,
        CreateHistory = CreateHistory,
        UsesNativeHistory = UsesNativeHistory
    };

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);

        d.Set("OwnerObjectId", OwnerObjectId);
        d.Set("InputObjectId", InputObjectId);
        d.Set("InputEdgeIndex", InputEdgeIndex);
        d.Set("InputFaceIndex", InputFaceIndex);
        d.Set("InputSide", (int)InputSide);
        d.Set("LastCommittedGeometryHash", LastCommittedGeometryHash.ToString(System.Globalization.CultureInfo.InvariantCulture));

        WriteMasterSegments(d, MasterSegments);
        if (CosSupportObjectIds.Count > 0)
        {
            d.Set("CosSupCount", CosSupportObjectIds.Count);
            for (int i = 0; i < CosSupportObjectIds.Count; i++)
                d.Set($"CosSup_{i}", CosSupportObjectIds[i]);
        }

        var p = Parameters;
        d.Set("Continuity", (int)p.Continuity);
        d.Set("AlignmentType", (int)p.AlignmentType);
        d.Set("VectorConstraint", p.VectorConstraint);
        d.Set("VectorMode", (int)p.VectorSpec.Mode);
        d.Set("VectorX", p.VectorSpec.CustomDirection.X);
        d.Set("VectorY", p.VectorSpec.CustomDirection.Y);
        d.Set("VectorZ", p.VectorSpec.CustomDirection.Z);
        d.Set("SavedViewX", p.VectorSpec.SavedViewDirection.X);
        d.Set("SavedViewY", p.VectorSpec.SavedViewDirection.Y);
        d.Set("SavedViewZ", p.VectorSpec.SavedViewDirection.Z);
        d.Set("VectorRespectCPlane", p.VectorSpec.RespectCPlane);
        d.Set("ShrinkToFit", p.ShrinkToFit);
        d.Set("NoCos", p.NoCos);
        d.Set("ExtendCos", p.ExtendCos);
        d.Set("LockPositionRow", p.LockPositionRow);
        d.Set("PositionInfluence", p.PositionInfluence);

        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("OptimizeCvLayout", p.OptimizeCvLayout);
        d.Set("ExplicitUDegree", p.ExplicitUDegree ?? -1);
        d.Set("ExplicitVDegree", p.ExplicitVDegree ?? -1);
        d.Set("ExplicitUSpans", p.ExplicitUSpans ?? -1);
        d.Set("ExplicitVSpans", p.ExplicitVSpans ?? -1);

        d.Set("Blending", p.Blending);
        d.Set("ExtraCvRows", p.ExtraCvRows);
        d.Set("BlendFactor", p.BlendFactor);
        d.Set("OppositeEdgeLock", p.OppositeEdgeLock);

        d.Set("TangentBalance", p.TangentBalance);
        d.Set("AlignStartEndTogether", p.AlignStartEndTogether);
        d.Set("StartOuterEdge", (int)p.StartOuterEdge);
        d.Set("EndOuterEdge", (int)p.EndOuterEdge);
        d.Set("StartSkewAngleDeg", p.StartSkewAngleDeg);
        d.Set("EndSkewAngleDeg", p.EndSkewAngleDeg);

        d.Set("StartTangentScale", p.StartTangentScale);
        d.Set("EndTangentScale", p.EndTangentScale);
        d.Set("StartCurvatureScale", p.StartCurvatureScale);
        d.Set("EndCurvatureScale", p.EndCurvatureScale);
        d.Set("StartG3Scale", p.StartG3Scale);
        d.Set("EndG3Scale", p.EndG3Scale);
        d.Set("AutoScaleG2", p.AutoScaleG2);
        d.Set("AutoScaleG3", p.AutoScaleG3);

        d.Set("Partial", p.Partial);
        d.Set("PartialStart", p.PartialStart);
        d.Set("PartialEnd", p.PartialEnd);

        d.Set("FlipMasterDirection", p.FlipMasterDirection);
        d.Set("FlipMasterNormal", p.FlipMasterNormal);
        d.Set("FlipTangent", p.FlipTangent);
        d.Set("MakeNonRational", p.MakeNonRational);
        d.Set("ModifyMode", (int)p.ModifyMode);
        d.Set("ContinuityCheck", (int)p.ContinuityCheck);
        d.Set("FairingWeight", p.FairingWeight);
        d.Set("CustomCvEnabled", p.CustomCvEnabled);
        d.Set("CustomFree3DCvDrag", p.CustomFree3DCvDrag);
        d.Set("CustomCvGridU", p.CustomCvGridUCount);
        d.Set("CustomCvGridV", p.CustomCvGridVCount);
        WriteCvOffsets(d, p.CustomCvOffsets);

        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("EnableProxyDisplay", EnableProxyDisplay);
        d.Set("ShowDeviationComb", ShowDeviationComb);
        d.Set("CombScale", CombScale);
        d.Set("G2Metric", (int)G2Metric);
        d.Set("DragUpdate", (int)DragUpdate);
        d.Set("DragSensitivity", DragSensitivity);
        d.Set("CreateHistory", CreateHistory);
        d.Set("UsesNativeHistory", UsesNativeHistory);

        WriteSurfaceSnapshot(d, BaseSurfaceSnapshot);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out AlignDefinition? definition)
    {
        definition = null;
        if (d is null || !d.ContainsKey("InputObjectId") || !d.ContainsKey("MasterCount"))
            return false;

        var masters = ReadMasterSegments(d);
        if (masters.Count == 0)
            return false;

        var cosSupports = new List<Guid>();
        int cosSupCount = d.GetInteger("CosSupCount", 0);
        for (int i = 0; i < cosSupCount; i++)
        {
            Guid supId = d.GetGuid($"CosSup_{i}", Guid.Empty);
            if (supId != Guid.Empty && !cosSupports.Contains(supId))
                cosSupports.Add(supId);
        }

        double pStart = ClampFinite(d.GetDouble("PartialStart", 0.0), 0.0, 0.99, 0.0);
        double pEnd = ClampFinite(d.GetDouble("PartialEnd", 1.0), pStart + 0.01, 1.0, 1.0);

        int rawUDeg = d.GetInteger("ExplicitUDegree", -1);
        int rawVDeg = d.GetInteger("ExplicitVDegree", -1);
        int rawUSpans = d.GetInteger("ExplicitUSpans", -1);
        int rawVSpans = d.GetInteger("ExplicitVSpans", -1);

        long geomHash = 0;
        if (d.TryGetString("LastCommittedGeometryHash", out string? hashStr) &&
            long.TryParse(hashStr, System.Globalization.NumberStyles.Integer, System.Globalization.CultureInfo.InvariantCulture, out long parsedHash))
        {
            geomHash = parsedHash;
        }

        bool autoG3 = d.GetBool("AutoScaleG3", false);
        bool autoG2 = !autoG3 && d.GetBool("AutoScaleG2", false);

        var vecSpec = new AlignVectorSpec(
            Mode: (AlignVectorMode)System.Math.Clamp(d.GetInteger("VectorMode", (int)AlignVectorMode.View), 0, 5),
            CustomDirection: new Vec3(
                ClampFinite(d.GetDouble("VectorX", 0.0), -1e6, 1e6, 0.0),
                ClampFinite(d.GetDouble("VectorY", 0.0), -1e6, 1e6, 0.0),
                ClampFinite(d.GetDouble("VectorZ", 0.0), -1e6, 1e6, 0.0)),
            RespectCPlane: d.GetBool("VectorRespectCPlane", false),
            SavedViewDirection: new Vec3(
                ClampFinite(d.GetDouble("SavedViewX", 0.0), -1e6, 1e6, 0.0),
                ClampFinite(d.GetDouble("SavedViewY", 0.0), -1e6, 1e6, 0.0),
                ClampFinite(d.GetDouble("SavedViewZ", 0.0), -1e6, 1e6, 0.0)));

        definition = new AlignDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            InputObjectId = d.GetGuid("InputObjectId", Guid.Empty),
            InputEdgeIndex = d.GetInteger("InputEdgeIndex", -1),
            InputFaceIndex = System.Math.Max(0, d.GetInteger("InputFaceIndex", 0)),
            InputSide = (SurfaceBoundarySide)System.Math.Clamp(d.GetInteger("InputSide", 0), 0, 3),
            MasterSegments = masters,
            CosSupportObjectIds = cosSupports,
            LastCommittedGeometryHash = geomHash,
            BaseSurfaceSnapshot = ReadSurfaceSnapshot(d),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            EnableProxyDisplay = d.GetBool("EnableProxyDisplay", false),
            ShowDeviationComb = d.GetBool("ShowDeviationComb", true),
            CombScale = ClampFinite(d.GetDouble("CombScale", 0.0), 0.0, 20.0, 0.0),
            G2Metric = (G2MetricMode)System.Math.Clamp(d.GetInteger("G2Metric", (int)G2MetricMode.AliasNormalized), 0, 1),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = ClampFinite(d.GetDouble("DragSensitivity", 0.0), 0.0, 100.0, 0.0),
            CreateHistory = d.GetBool("CreateHistory", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            Parameters = new AlignParameters
            {
                Continuity = (ContinuityOrder)System.Math.Clamp(d.GetInteger("Continuity", (int)ContinuityOrder.G2), 0, 3),
                AlignmentType = (SurfaceAlignmentType)System.Math.Clamp(d.GetInteger("AlignmentType", 0), 0, 1),
                VectorConstraint = d.GetBool("VectorConstraint", false),
                VectorSpec = vecSpec,
                ShrinkToFit = d.GetBool("ShrinkToFit", false),
                NoCos = d.GetBool("NoCos", false),
                ExtendCos = d.GetBool("ExtendCos", true),
                LockPositionRow = d.GetBool("LockPositionRow", false),
                PositionInfluence = ClampFinite(d.GetDouble("PositionInfluence", 0.0), 0.0, 1.0, 0.0),
                ExplicitControl = d.GetBool("ExplicitControl", false),
                OptimizeCvLayout = d.GetBool("OptimizeCvLayout", false),
                ExplicitUDegree = rawUDeg >= 1 ? System.Math.Clamp(rawUDeg, 1, 11) : null,
                ExplicitVDegree = rawVDeg >= 1 ? System.Math.Clamp(rawVDeg, 1, 11) : null,
                ExplicitUSpans = rawUSpans >= 1 ? System.Math.Clamp(rawUSpans, 1, 32) : null,
                ExplicitVSpans = rawVSpans >= 1 ? System.Math.Clamp(rawVSpans, 1, 32) : null,
                Blending = d.GetBool("Blending", false),
                ExtraCvRows = System.Math.Clamp(d.GetInteger("ExtraCvRows", 0), 0, 16),
                BlendFactor = ClampFinite(d.GetDouble("BlendFactor", 0.0), -1.0, 1.0, 0.0),
                OppositeEdgeLock = System.Math.Clamp(d.GetInteger("OppositeEdgeLock", -1), -1, 3),
                TangentBalance = d.GetBool("TangentBalance", false),
                AlignStartEndTogether = d.GetBool("AlignStartEndTogether", false),
                StartOuterEdge = (AlignOuterEdgeMode)System.Math.Clamp(d.GetInteger("StartOuterEdge", 0), 0, 1),
                EndOuterEdge = (AlignOuterEdgeMode)System.Math.Clamp(d.GetInteger("EndOuterEdge", 0), 0, 1),
                StartSkewAngleDeg = ClampFinite(d.GetDouble("StartSkewAngleDeg", 0.0), -75.0, 75.0, 0.0),
                EndSkewAngleDeg = ClampFinite(d.GetDouble("EndSkewAngleDeg", 0.0), -75.0, 75.0, 0.0),
                StartTangentScale = ClampFinite(d.GetDouble("StartTangentScale", 1.0), -50.0, 50.0, 1.0),
                EndTangentScale = ClampFinite(d.GetDouble("EndTangentScale", 1.0), -50.0, 50.0, 1.0),
                StartCurvatureScale = ClampFinite(d.GetDouble("StartCurvatureScale", 1.0), -50.0, 50.0, 1.0),
                EndCurvatureScale = ClampFinite(d.GetDouble("EndCurvatureScale", 1.0), -50.0, 50.0, 1.0),
                StartG3Scale = ClampFinite(d.GetDouble("StartG3Scale", 1.0), -50.0, 50.0, 1.0),
                EndG3Scale = ClampFinite(d.GetDouble("EndG3Scale", 1.0), -50.0, 50.0, 1.0),
                AutoScaleG2 = autoG2,
                AutoScaleG3 = autoG3,
                Partial = d.GetBool("Partial", false),
                PartialStart = pStart,
                PartialEnd = pEnd,
                FlipMasterDirection = d.GetBool("FlipMasterDirection", false),
                FlipMasterNormal = d.GetBool("FlipMasterNormal", false),
                FlipTangent = d.GetBool("FlipTangent", false),
                MakeNonRational = d.GetBool("MakeNonRational", false),
                ModifyMode = (AlignModifyMode)System.Math.Clamp(d.GetInteger("ModifyMode", 0), 0, 1),
                ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(d.GetInteger("ContinuityCheck", 0), 0, 4),
                FairingWeight = ClampFinite(d.GetDouble("FairingWeight", 0.0), 0.0, 0.05, 0.0),
                CustomCvEnabled = d.GetBool("CustomCvEnabled", false),
                CustomFree3DCvDrag = d.GetBool("CustomFree3DCvDrag", false),
                CustomCvGridUCount = System.Math.Max(0, d.GetInteger("CustomCvGridU", 0)),
                CustomCvGridVCount = System.Math.Max(0, d.GetInteger("CustomCvGridV", 0)),
                CustomCvOffsets = ReadCvOffsets(d)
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

    public static bool TryReadFromObject(RhinoObject? obj, out AlignDefinition? definition)
    {
        definition = null;
        if (obj is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetDictionary(DictionaryKey, out var subDict))
            return false;

        return TryFromDictionary(subDict, out definition);
    }

    /// <summary>
    /// Computes a stable geometry fingerprint of a BSplineSurfaceData's structure and quantized CV coordinates
    /// so <see cref="AlignHistoryHandler"/> can detect direct user edits to an In-Place aligned surface.
    /// </summary>
    public static long ComputeSurfaceHash(BSplineSurfaceData? surface)
    {
        if (surface is null)
            return 0;

        unchecked
        {
            long hash = 17;
            hash = hash * 31 + surface.UDegree;
            hash = hash * 31 + surface.VDegree;
            hash = hash * 31 + surface.UCount;
            hash = hash * 31 + surface.VCount;

            for (int i = 0; i < surface.UCount; i++)
            {
                for (int j = 0; j < surface.VCount; j++)
                {
                    Vec3 p = surface.ControlPoints[i, j];
                    hash = hash * 31 + (long)System.Math.Round(p.X * 1e4);
                    hash = hash * 31 + (long)System.Math.Round(p.Y * 1e4);
                    hash = hash * 31 + (long)System.Math.Round(p.Z * 1e4);
                    if (surface.Weights is not null)
                        hash = hash * 31 + (long)System.Math.Round(surface.Weights[i, j] * 1e4);
                }
            }

            return hash;
        }
    }

    public static BSplineSurfaceData? CloneSurfaceData(BSplineSurfaceData? src)
    {
        if (src is null)
            return null;

        double[,]? weightsCopy = src.Weights is not null ? (double[,])src.Weights.Clone() : null;
        return new BSplineSurfaceData
        {
            UDegree = src.UDegree,
            VDegree = src.VDegree,
            UKnots = (double[])src.UKnots.Clone(),
            VKnots = (double[])src.VKnots.Clone(),
            ControlPoints = (Vec3[,])src.ControlPoints.Clone(),
            Weights = weightsCopy
        };
    }

    private static void WriteMasterSegments(ArchivableDictionary d, List<AlignMasterRef> segments)
    {
        d.Set("MasterCount", segments.Count);
        for (int i = 0; i < segments.Count; i++)
        {
            var s = segments[i];
            d.Set($"M_{i}_Kind", (int)s.Kind);
            d.Set($"M_{i}_Obj", s.ObjectId);
            d.Set($"M_{i}_Edge", s.EdgeIndex);
            d.Set($"M_{i}_Face", s.FaceIndex);
            if (s.Kind == AlignMasterKind.SurfaceIsoparm)
            {
                d.Set($"M_{i}_IsoDir", s.IsoDirection == 1 ? 1 : 0);
                d.Set($"M_{i}_IsoParam", ClampFinite(s.IsoParam, 0.0, 1.0, 0.5));
            }
            if (s.SupportObjectId != Guid.Empty && s.SupportFaceIndex >= 0)
            {
                d.Set($"M_{i}_SupObj", s.SupportObjectId);
                d.Set($"M_{i}_SupFace", s.SupportFaceIndex);
            }
        }
    }

    private static List<AlignMasterRef> ReadMasterSegments(ArchivableDictionary d)
    {
        int count = d.GetInteger("MasterCount", 0);
        var list = new List<AlignMasterRef>(System.Math.Max(0, count));
        for (int i = 0; i < count; i++)
        {
            Guid id = d.GetGuid($"M_{i}_Obj", Guid.Empty);
            if (id == Guid.Empty)
                continue;

            var kind = (AlignMasterKind)System.Math.Clamp(d.GetInteger($"M_{i}_Kind", 0), 0, 4);
            int edge = d.GetInteger($"M_{i}_Edge", -1);
            int face = d.GetInteger($"M_{i}_Face", -1);
            int isoDir = d.GetInteger($"M_{i}_IsoDir", 0) == 1 ? 1 : 0;
            double isoParam = ClampFinite(d.GetDouble($"M_{i}_IsoParam", 0.5), 0.0, 1.0, 0.5);
            Guid supObj = d.GetGuid($"M_{i}_SupObj", Guid.Empty);
            int supFace = d.GetInteger($"M_{i}_SupFace", -1);

            list.Add(new AlignMasterRef(kind, id, edge, face, isoDir, isoParam, supObj, supFace));
        }

        return list;
    }

    private static void WriteSurfaceSnapshot(ArchivableDictionary d, BSplineSurfaceData? srf)
    {
        if (srf is null)
        {
            d.Set("HasBaseSnapshot", false);
            return;
        }

        d.Set("HasBaseSnapshot", true);
        d.Set("BaseUDeg", srf.UDegree);
        d.Set("BaseVDeg", srf.VDegree);
        d.Set("BaseUCount", srf.UCount);
        d.Set("BaseVCount", srf.VCount);
        d.Set("BaseUKnots", srf.UKnots);
        d.Set("BaseVKnots", srf.VKnots);

        int total = srf.UCount * srf.VCount;
        var xyz = new double[total * 3];
        int idx = 0;
        for (int i = 0; i < srf.UCount; i++)
        {
            for (int j = 0; j < srf.VCount; j++)
            {
                Vec3 p = srf.ControlPoints[i, j];
                xyz[idx++] = p.X;
                xyz[idx++] = p.Y;
                xyz[idx++] = p.Z;
            }
        }
        d.Set("BaseCps", xyz);

        if (srf.Weights is not null)
        {
            var w = new double[total];
            int wIdx = 0;
            for (int i = 0; i < srf.UCount; i++)
                for (int j = 0; j < srf.VCount; j++)
                    w[wIdx++] = srf.Weights[i, j];
            d.Set("BaseWeights", w);
        }
    }

    private static BSplineSurfaceData? ReadSurfaceSnapshot(ArchivableDictionary d)
    {
        if (!d.GetBool("HasBaseSnapshot", false))
            return null;

        int uDeg = d.GetInteger("BaseUDeg", 0);
        int vDeg = d.GetInteger("BaseVDeg", 0);
        int uCount = d.GetInteger("BaseUCount", 0);
        int vCount = d.GetInteger("BaseVCount", 0);
        if (uDeg < 1 || vDeg < 1 || uCount <= uDeg || vCount <= vDeg)
            return null;

        if (!d.TryGetValue("BaseUKnots", out object? uKnotsObj) || uKnotsObj is not double[] uKnots)
            return null;
        if (!d.TryGetValue("BaseVKnots", out object? vKnotsObj) || vKnotsObj is not double[] vKnots)
            return null;
        if (!d.TryGetValue("BaseCps", out object? cpsObj) || cpsObj is not double[] xyz)
            return null;

        int total = uCount * vCount;
        if (uKnots.Length != uCount + uDeg + 1 ||
            vKnots.Length != vCount + vDeg + 1 ||
            xyz.Length != total * 3)
        {
            return null;
        }

        var cps = new Vec3[uCount, vCount];
        int idx = 0;
        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                double x = xyz[idx++];
                double y = xyz[idx++];
                double z = xyz[idx++];
                if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z))
                    return null;
                cps[i, j] = new Vec3(x, y, z);
            }
        }

        double[,]? weights = null;
        if (d.TryGetValue("BaseWeights", out object? wObj) && wObj is double[] wFlat && wFlat.Length == total)
        {
            weights = new double[uCount, vCount];
            int wIdx = 0;
            for (int i = 0; i < uCount; i++)
            {
                for (int j = 0; j < vCount; j++)
                {
                    double w = wFlat[wIdx++];
                    if (!double.IsFinite(w) || w <= 1e-12)
                        return null;
                    weights[i, j] = w;
                }
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = (double[])uKnots.Clone(),
            VKnots = (double[])vKnots.Clone(),
            ControlPoints = cps,
            Weights = weights
        };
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
            if (u < 0 || v < 0)
                continue;

            double dc = d.GetDouble($"CustomCv_{k}_DC", 0.0);
            double de = d.GetDouble($"CustomCv_{k}_DE", 0.0);
            double dn = d.GetDouble($"CustomCv_{k}_DN", 0.0);
            if (!double.IsFinite(dc) || !double.IsFinite(de) || !double.IsFinite(dn))
                continue;

            list.Add(new CvOffsetEntry(u, v, dc, de, dn));
        }

        return list.Count > 0 ? list : null;
    }

    private static double ClampFinite(double value, double min, double max, double fallback)
    {
        if (!double.IsFinite(value))
            return System.Math.Clamp(fallback, min, max);
        return System.Math.Clamp(value, min, max);
    }
}
