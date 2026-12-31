using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using Rhino;
using Rhino.Collections;
using Rhino.DocObjects;
using Rhino.FileIO;
using Rhino.Geometry;
using Rhino.Runtime;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Reference to one input BrepFace participating in a Surface Fillet set (Pink Set 1 or Yellow Set 2).
/// Supports both standalone single-face Breps (FaceIndex == 0) and sub-faces of polysurfaces.
/// </summary>
public readonly record struct FilletFaceRef(Guid ObjectId, int FaceIndex);

/// <summary>
/// Persistent model of an Alias-style Surface Fillet feature, serialized into Rhino
/// <see cref="ObjectAttributes.UserDictionary"/> for Query Edit and construction history auto-updates.
/// </summary>
public sealed class FilletDefinition
{
    public const string DictionaryKey = "FreeformFillet.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>
    /// Runtime object ID of the committed RhinoObject that owns this definition.
    /// Prevents copied/mirrored/pasted duplicates from remaining bound to original parent surfaces.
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

    /// <summary>Input face set 1 (Pink).</summary>
    public List<FilletFaceRef> Side1Faces { get; set; } = new();

    /// <summary>Input face set 2 (Yellow).</summary>
    public List<FilletFaceRef> Side2Faces { get; set; } = new();

    /// <summary>Pure-C# Surface Fillet mathematical parameters.</summary>
    public FilletParameters Parameters { get; set; } = new();

    // Trim configuration & non-destructive pre-trim parent snapshots
    public FilletTrimType TrimType { get; set; } = FilletTrimType.Off;
    public bool TrimSide1 { get; set; } = true;
    public bool TrimSide2 { get; set; } = true;
    public List<PreTrimParentSnapshot> Side1PreTrims { get; set; } = new();
    public List<PreTrimParentSnapshot> Side2PreTrims { get; set; } = new();
    public List<Guid> Side1CosObjectIds { get; set; } = new();
    public List<Guid> Side2CosObjectIds { get; set; } = new();

    // Viewport display & analysis options
    public bool ShowControlPolygon { get; set; } = true;
    public bool ShowContinuityLabels { get; set; } = true;
    public bool ShowCurvatureComb { get; set; } = false;
    public int CombCount { get; set; } = 1;
    public int CombDensity { get; set; } = 32;
    public double CombScale { get; set; } = 1.0;
    public double CombPositionU { get; set; } = 0.5;

    // Control Options & history settings
    public G2MetricMode G2Metric { get; set; } = G2MetricMode.AliasNormalized;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;
    public double DragSensitivity { get; set; } = 0.0;
    public bool AutoUpdateHistory { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;

    /// <summary>True when the solved fillet forms a closed periodic loop along U.</summary>
    public bool IsClosedLoop { get; set; } = false;

    public bool ReferencesObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        foreach (var f in Side1Faces)
        {
            if (f.ObjectId == objectId)
                return true;
        }
        foreach (var f in Side2Faces)
        {
            if (f.ObjectId == objectId)
                return true;
        }
        return false;
    }

    public bool ReferencesAny(IReadOnlyCollection<Guid> objectIds)
    {
        if (objectIds is null || objectIds.Count == 0)
            return false;

        foreach (var f in Side1Faces)
        {
            if (f.ObjectId != Guid.Empty && objectIds.Contains(f.ObjectId))
                return true;
        }
        foreach (var f in Side2Faces)
        {
            if (f.ObjectId != Guid.Empty && objectIds.Contains(f.ObjectId))
                return true;
        }
        return false;
    }

    public List<Guid> GetDistinctParentIds()
    {
        var seen = new HashSet<Guid>();
        var list = new List<Guid>();
        foreach (var f in Side1Faces)
        {
            if (f.ObjectId != Guid.Empty && seen.Add(f.ObjectId))
                list.Add(f.ObjectId);
        }
        foreach (var f in Side2Faces)
        {
            if (f.ObjectId != Guid.Empty && seen.Add(f.ObjectId))
                list.Add(f.ObjectId);
        }
        return list;
    }

    public FilletDefinition Clone()
    {
        var copy = new FilletDefinition
        {
            OwnerObjectId = OwnerObjectId,
            GroupFeatureId = GroupFeatureId,
            MemberIndex = MemberIndex,
            MemberObjectIds = new List<Guid>(MemberObjectIds),
            RhinoGroupIndex = RhinoGroupIndex,
            Side1Faces = new List<FilletFaceRef>(Side1Faces),
            Side2Faces = new List<FilletFaceRef>(Side2Faces),
            Parameters = Parameters with
            {
                VariableStations = Parameters.VariableStations is { Count: > 0 }
                    ? new List<VariableFilletStation>(Parameters.VariableStations)
                    : null
            },
            TrimType = TrimType,
            TrimSide1 = TrimSide1,
            TrimSide2 = TrimSide2,
            Side1PreTrims = new List<PreTrimParentSnapshot>(Side1PreTrims),
            Side2PreTrims = new List<PreTrimParentSnapshot>(Side2PreTrims),
            Side1CosObjectIds = new List<Guid>(Side1CosObjectIds),
            Side2CosObjectIds = new List<Guid>(Side2CosObjectIds),
            ShowControlPolygon = ShowControlPolygon,
            ShowContinuityLabels = ShowContinuityLabels,
            ShowCurvatureComb = ShowCurvatureComb,
            CombCount = CombCount,
            CombDensity = CombDensity,
            CombScale = CombScale,
            CombPositionU = CombPositionU,
            G2Metric = G2Metric,
            DragUpdate = DragUpdate,
            DragSensitivity = DragSensitivity,
            AutoUpdateHistory = AutoUpdateHistory,
            UsesNativeHistory = UsesNativeHistory,
            IsClosedLoop = IsClosedLoop
        };
        return copy;
    }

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
        WriteFaces(d, "Side1Face", Side1Faces);
        WriteFaces(d, "Side2Face", Side2Faces);

        var p = Parameters;
        d.Set("ConstructionType", (int)p.ConstructionType);
        d.Set("SectionType", (int)p.SectionType);
        d.Set("CurvatureSides", (int)p.CurvatureSides);
        d.Set("SpecifyMode", (int)p.SpecifyMode);
        d.Set("Size", p.Size);
        d.Set("CenterRadius", p.CenterRadius);
        d.Set("FormFactor", p.FormFactor);
        d.Set("Bias", p.Bias);
        d.Set("Lead", p.Lead);

        d.Set("UseMinimumRadius", p.UseMinimumRadius);
        d.Set("MinimumRadius", p.MinimumRadius);

        d.Set("CrownMode", (int)p.CrownMode);
        d.Set("Crown", p.Crown);
        d.Set("FlipCrown", p.FlipCrown);
        d.Set("CrownShape", p.CrownShape);
        d.Set("CrownPosition", p.CrownPosition);

        d.Set("VariableFillets", p.VariableFillets);
        WriteVariableStations(d, p.VariableStations);

        d.Set("FlipSide1Normal", p.FlipSide1Normal);
        d.Set("FlipSide2Normal", p.FlipSide2Normal);

        d.Set("StartFlow", (int)p.StartFlow);
        d.Set("EndFlow", (int)p.EndFlow);
        d.Set("InteriorFlow", (int)p.InteriorFlow);
        d.Set("ModifyRange", p.ModifyRange);
        d.Set("RangeStart", p.RangeStart);
        d.Set("RangeEnd", p.RangeEnd);

        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("OutputType", (int)p.OutputType);
        d.Set("BezierSurfaces", p.BezierSurfaces);
        d.Set("UDegree", p.UDegree);
        d.Set("USpans", p.USpans);
        d.Set("VDegree", p.VDegree);
        d.Set("VSpans", p.VSpans);
        d.Set("ShortEdgeTolerance", p.ShortEdgeTolerance);

        d.Set("TrimType", (int)TrimType);
        d.Set("TrimSide1", TrimSide1);
        d.Set("TrimSide2", TrimSide2);
        WritePreTrimSnapshots(d, "Side1PreTrim", Side1PreTrims);
        WritePreTrimSnapshots(d, "Side2PreTrim", Side2PreTrims);
        WriteGuidList(d, "Side1CosId", Side1CosObjectIds);
        WriteGuidList(d, "Side2CosId", Side2CosObjectIds);

        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("ShowContinuityLabels", ShowContinuityLabels);
        d.Set("ShowCurvatureComb", ShowCurvatureComb);
        d.Set("CombCount", CombCount);
        d.Set("CombDensity", CombDensity);
        d.Set("CombScale", CombScale);
        d.Set("CombPositionU", CombPositionU);

        d.Set("G2Metric", (int)G2Metric);
        d.Set("DragUpdate", (int)DragUpdate);
        d.Set("DragSensitivity", DragSensitivity);
        d.Set("AutoUpdateHistory", AutoUpdateHistory);
        d.Set("UsesNativeHistory", UsesNativeHistory);
        d.Set("IsClosedLoop", IsClosedLoop);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out FilletDefinition? definition)
    {
        definition = null;
        if (d is null)
            return false;

        var side1 = ReadFaces(d, "Side1Face");
        var side2 = ReadFaces(d, "Side2Face");
        if (side1.Count == 0 || side2.Count == 0)
            return false;

        var crownMode = (CrownMode)System.Math.Clamp(d.GetInteger("CrownMode", (int)CrownMode.Off), 0, 2);
        double maxCrown = crownMode == CrownMode.Proportional ? 0.50 : 50.0;
        double rStart = ClampFinite(d.GetDouble("RangeStart", 0.0), 0.0, 1.0 - 1e-4, 0.0);
        double rEnd = ClampFinite(d.GetDouble("RangeEnd", 1.0), rStart + 1e-4, 1.0, 1.0);

        var memberIds = new List<Guid>();
        int memberCount = d.GetInteger("MemberCount", 0);
        for (int i = 0; i < memberCount; i++)
        {
            Guid mid = d.GetGuid($"Member_{i}", Guid.Empty);
            if (mid != Guid.Empty)
                memberIds.Add(mid);
        }

        definition = new FilletDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            GroupFeatureId = d.GetGuid("GroupFeatureId", Guid.Empty),
            MemberIndex = System.Math.Max(0, d.GetInteger("MemberIndex", 0)),
            MemberObjectIds = memberIds,
            RhinoGroupIndex = d.GetInteger("RhinoGroupIndex", -1),
            Side1Faces = side1,
            Side2Faces = side2,
            TrimType = (FilletTrimType)System.Math.Clamp(d.GetInteger("TrimType", (int)FilletTrimType.Off), 0, 2),
            TrimSide1 = d.GetBool("TrimSide1", true),
            TrimSide2 = d.GetBool("TrimSide2", true),
            Side1PreTrims = ReadPreTrimSnapshots(d, "Side1PreTrim"),
            Side2PreTrims = ReadPreTrimSnapshots(d, "Side2PreTrim"),
            Side1CosObjectIds = ReadGuidList(d, "Side1CosId"),
            Side2CosObjectIds = ReadGuidList(d, "Side2CosId"),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            ShowContinuityLabels = d.GetBool("ShowContinuityLabels", true),
            ShowCurvatureComb = d.GetBool("ShowCurvatureComb", false),
            CombCount = System.Math.Clamp(d.GetInteger("CombCount", 1), 1, 15),
            CombDensity = System.Math.Clamp(d.GetInteger("CombDensity", 32), 8, 128),
            CombScale = ClampFinite(d.GetDouble("CombScale", 1.0), 0.05, 20.0, 1.0),
            CombPositionU = ClampFinite(d.GetDouble("CombPositionU", 0.5), 0.0, 1.0, 0.5),
            G2Metric = (G2MetricMode)System.Math.Clamp(d.GetInteger("G2Metric", (int)G2MetricMode.AliasNormalized), 0, 1),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = ClampFinite(d.GetDouble("DragSensitivity", 0.0), 0.0, 100.0, 0.0),
            AutoUpdateHistory = d.GetBool("AutoUpdateHistory", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            IsClosedLoop = d.GetBool("IsClosedLoop", false),
            Parameters = new FilletParameters
            {
                ConstructionType = (FilletConstructionType)System.Math.Clamp(d.GetInteger("ConstructionType", (int)FilletConstructionType.Radius), 0, 2),
                SectionType = SanitizeSectionType(d.GetInteger("SectionType", (int)FilletSectionType.G2Curvature)),
                CurvatureSides = (FilletCurvatureSides)System.Math.Clamp(d.GetInteger("CurvatureSides", (int)FilletCurvatureSides.Both), 0, 2),
                SpecifyMode = (FilletSpecifyMode)System.Math.Clamp(d.GetInteger("SpecifyMode", (int)FilletSpecifyMode.TangentOffset), 0, 5),
                Size = ClampFinite(d.GetDouble("Size", 5.0), 1e-3, 1e6, 5.0),
                CenterRadius = ClampFinite(d.GetDouble("CenterRadius", 3.5), 1e-3, 1e6, 3.5),
                FormFactor = ClampFinite(d.GetDouble("FormFactor", 1.0), 0.1, 2.0, 1.0),
                Bias = ClampFinite(d.GetDouble("Bias", 1.0), 0.2, 5.0, 1.0),
                Lead = ClampFinite(d.GetDouble("Lead", 1.0), 0.2, 5.0, 1.0),
                UseMinimumRadius = d.GetBool("UseMinimumRadius", false),
                MinimumRadius = ClampFinite(d.GetDouble("MinimumRadius", 2.0), 1e-3, 1e6, 2.0),
                CrownMode = crownMode,
                Crown = ClampFinite(d.GetDouble("Crown", 0.05), 0.0, maxCrown, 0.05),
                FlipCrown = d.GetBool("FlipCrown", false),
                CrownShape = ClampFinite(d.GetDouble("CrownShape", 1.0), 0.2, 2.0, 1.0),
                CrownPosition = ClampFinite(d.GetDouble("CrownPosition", 0.0), -1.0, 1.0, 0.0),
                VariableFillets = d.GetBool("VariableFillets", false),
                VariableStations = ReadVariableStations(d),
                FlipSide1Normal = d.GetBool("FlipSide1Normal", false),
                FlipSide2Normal = d.GetBool("FlipSide2Normal", false),
                StartFlow = SanitizeEdgeAlignMode(d.GetInteger("StartFlow", (int)EdgeAlignMode.Default)),
                EndFlow = SanitizeEdgeAlignMode(d.GetInteger("EndFlow", (int)EdgeAlignMode.Default)),
                InteriorFlow = (InteriorFlowMode)System.Math.Clamp(d.GetInteger("InteriorFlow", (int)InteriorFlowMode.Free), 0, 4),
                ModifyRange = d.GetBool("ModifyRange", false),
                RangeStart = rStart,
                RangeEnd = rEnd,
                ExplicitControl = d.GetBool("ExplicitControl", false),
                OutputType = (BlendOutputType)System.Math.Clamp(d.GetInteger("OutputType", (int)BlendOutputType.SingleSurface), 0, 1),
                BezierSurfaces = d.GetBool("BezierSurfaces", false),
                UDegree = System.Math.Clamp(d.GetInteger("UDegree", 5), 1, 9),
                USpans = System.Math.Clamp(d.GetInteger("USpans", 1), 1, SingleSpanBlendSolver.MaxExplicitSpans),
                VDegree = System.Math.Clamp(d.GetInteger("VDegree", 5), 1, 9),
                VSpans = System.Math.Clamp(d.GetInteger("VSpans", 1), 1, SingleSpanBlendSolver.MaxExplicitSpans),
                ShortEdgeTolerance = ClampFinite(d.GetDouble("ShortEdgeTolerance", 0.01), 0.0001, 100.0, 0.01)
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

    public static bool TryReadFromObject(RhinoObject? obj, out FilletDefinition? definition)
    {
        definition = null;
        if (obj is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetDictionary(DictionaryKey, out var subDict))
            return false;

        return TryFromDictionary(subDict, out definition);
    }

    /// <summary>
    /// Validates persisted pre-trim parent snapshots against the current document objects.
    /// Callers must dispose the returned Brep instances when done.
    /// </summary>
    public static Dictionary<Guid, Brep> BuildValidatedPreTrimOverrides(
        RhinoDoc doc,
        FilletDefinition def,
        bool logDiagnostics = false)
    {
        var result = new Dictionary<Guid, Brep>();
        if (doc is null || def is null)
            return result;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
        foreach (var snap in def.Side1PreTrims)
            TryAddValidated(doc, snap, "Side 1", tol, logDiagnostics, result);
        foreach (var snap in def.Side2PreTrims)
            TryAddValidated(doc, snap, "Side 2", tol, logDiagnostics, result);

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
                    RhinoApp.WriteLine($"FreeformFillet: {sideLabel} pre-trim snapshot skipped (parent object not found or not a Brep).");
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
                    RhinoApp.WriteLine($"FreeformFillet: {sideLabel} pre-trim snapshot skipped ({mismatchReason}).");
                }
            }
            finally
            {
                if (ownsCur)
                    curBrep.Dispose();
            }
        }
    }

    /// <summary>
    /// Builds untrimmed parent Breps for history replay/updates:
    /// - Untouched trimmed parents use their validated <see cref="PreTrimParentSnapshot"/>.
    /// - Moved/edited trimmed single-face parents reconstruct their current untrimmed Brep from
    ///   <c>face.UnderlyingSurface()</c> (preserving orientation) so the fillet and parent trims stay synchronized.
    /// Callers must dispose the returned Brep instances when done.
    /// </summary>
    public static Dictionary<Guid, Brep> BuildHistoryUntrimmedParentOverrides(
        RhinoDoc doc,
        FilletDefinition def)
    {
        var result = BuildValidatedPreTrimOverrides(doc, def, logDiagnostics: false);
        if (doc is null || def is null || def.TrimType != FilletTrimType.Trim)
            return result;

        var trimmedParentIds = new HashSet<Guid>();
        foreach (var s in def.Side1PreTrims)
            if (s is not null && s.ParentObjectId != Guid.Empty) trimmedParentIds.Add(s.ParentObjectId);
        foreach (var s in def.Side2PreTrims)
            if (s is not null && s.ParentObjectId != Guid.Empty) trimmedParentIds.Add(s.ParentObjectId);

        if (def.TrimSide1)
        {
            foreach (var f in def.Side1Faces)
                if (f.ObjectId != Guid.Empty) trimmedParentIds.Add(f.ObjectId);
        }
        if (def.TrimSide2)
        {
            foreach (var f in def.Side2Faces)
                if (f.ObjectId != Guid.Empty) trimmedParentIds.Add(f.ObjectId);
        }

        foreach (Guid parentId in trimmedParentIds)
        {
            if (result.ContainsKey(parentId))
                continue;

            var rhObj = doc.Objects.FindId(parentId);
            if (rhObj?.Geometry is not Brep curBrep || curBrep.Faces.Count != 1)
                continue;

            BrepFace face = curBrep.Faces[0];
            if (face.IsSurface)
                continue;

            Surface? dupSrf = face.UnderlyingSurface()?.Duplicate() as Surface;
            if (dupSrf is null)
                continue;

            Brep? untrimmed = Brep.CreateFromSurface(dupSrf);
            dupSrf.Dispose();
            if (untrimmed is null || untrimmed.Faces.Count != 1)
            {
                untrimmed?.Dispose();
                continue;
            }

            if (face.OrientationIsReversed)
                untrimmed.Flip();

            result[parentId] = untrimmed;
        }

        return result;
    }

    private static void WriteGuidList(ArchivableDictionary d, string prefix, List<Guid> ids)
    {
        d.Set($"{prefix}Count", ids.Count);
        for (int i = 0; i < ids.Count; i++)
            d.Set($"{prefix}_{i}", ids[i]);
    }

    private static List<Guid> ReadGuidList(ArchivableDictionary d, string prefix)
    {
        int count = d.GetInteger($"{prefix}Count", 0);
        var list = new List<Guid>(System.Math.Max(0, count));
        for (int i = 0; i < count; i++)
        {
            Guid id = d.GetGuid($"{prefix}_{i}", Guid.Empty);
            if (id != Guid.Empty)
                list.Add(id);
        }
        return list;
    }

    private static FilletSectionType SanitizeSectionType(int raw) =>
        Enum.IsDefined(typeof(FilletSectionType), raw)
            ? (FilletSectionType)raw
            : FilletSectionType.G2Curvature;

    private static EdgeAlignMode SanitizeEdgeAlignMode(int raw) => (EdgeAlignMode)raw switch
    {
        EdgeAlignMode.Default => EdgeAlignMode.Default,
        EdgeAlignMode.Edge => EdgeAlignMode.Edge,
        EdgeAlignMode.ConnectEnds => EdgeAlignMode.ConnectEnds,
        EdgeAlignMode.Extend => EdgeAlignMode.Extend,
        EdgeAlignMode.Perpendicular => EdgeAlignMode.Perpendicular,
        _ => EdgeAlignMode.Default
    };

    private static void WriteFaces(ArchivableDictionary d, string prefix, List<FilletFaceRef> faces)
    {
        d.Set($"{prefix}Count", faces.Count);
        for (int i = 0; i < faces.Count; i++)
        {
            d.Set($"{prefix}_{i}_Obj", faces[i].ObjectId);
            d.Set($"{prefix}_{i}_Face", faces[i].FaceIndex);
        }
    }

    private static List<FilletFaceRef> ReadFaces(ArchivableDictionary d, string prefix)
    {
        int count = d.GetInteger($"{prefix}Count", 0);
        var list = new List<FilletFaceRef>(System.Math.Max(0, count));
        for (int i = 0; i < count; i++)
        {
            Guid id = d.GetGuid($"{prefix}_{i}_Obj", Guid.Empty);
            int faceIdx = d.GetInteger($"{prefix}_{i}_Face", -1);
            if (id != Guid.Empty && faceIdx >= 0)
                list.Add(new FilletFaceRef(id, faceIdx));
        }
        return list;
    }

    private static void WriteVariableStations(ArchivableDictionary d, IReadOnlyList<VariableFilletStation>? stations)
    {
        if (stations is null || stations.Count == 0)
        {
            d.Set("VarStationCount", 0);
            return;
        }

        d.Set("VarStationCount", stations.Count);
        for (int i = 0; i < stations.Count; i++)
        {
            d.Set($"VarStation_{i}_U", stations[i].ParamU);
            d.Set($"VarStation_{i}_Size", stations[i].Size);
        }
    }

    private static List<VariableFilletStation>? ReadVariableStations(ArchivableDictionary d)
    {
        int count = d.GetInteger("VarStationCount", 0);
        if (count <= 0)
            return null;

        var list = new List<VariableFilletStation>(count);
        for (int i = 0; i < count; i++)
        {
            double u = ClampFinite(d.GetDouble($"VarStation_{i}_U", double.NaN), 0.0, 1.0, -1.0);
            double sz = ClampFinite(d.GetDouble($"VarStation_{i}_Size", double.NaN), 1e-3, 1e6, -1.0);
            if (u >= 0.0 && sz > 0.0)
                list.Add(new VariableFilletStation(u, sz));
        }
        return list.Count > 0 ? list : null;
    }

    private static void WritePreTrimSnapshots(ArchivableDictionary d, string prefix, List<PreTrimParentSnapshot> snapshots)
    {
        int written = 0;
        for (int i = 0; i < snapshots.Count; i++)
        {
            var snap = snapshots[i];
            if (snap is null || snap.ParentObjectId == Guid.Empty || snap.PreTrimBrep.Faces.Count != 1)
                continue;

            byte[]? gzBytes = SerializeBrepToGzBytes(snap.PreTrimBrep);
            if (gzBytes is null || gzBytes.Length == 0)
                continue;

            d.Set($"{prefix}_{written}_ParentId", snap.ParentObjectId);
            d.Set($"{prefix}_{written}_BrepGz", gzBytes);
            d.Set($"{prefix}_{written}_EdgeCount", snap.PostTrimEdgeCount);
            d.Set($"{prefix}_{written}_BBoxMin", snap.PostTrimBBoxMin);
            d.Set($"{prefix}_{written}_BBoxMax", snap.PostTrimBBoxMax);
            written++;
        }
        d.Set($"{prefix}Count", written);
    }

    private static List<PreTrimParentSnapshot> ReadPreTrimSnapshots(ArchivableDictionary d, string prefix)
    {
        int count = d.GetInteger($"{prefix}Count", 0);
        var list = new List<PreTrimParentSnapshot>(System.Math.Max(0, count));
        for (int i = 0; i < count; i++)
        {
            Guid parentId = d.GetGuid($"{prefix}_{i}_ParentId", Guid.Empty);
            if (parentId == Guid.Empty)
                continue;

            if (!d.TryGetValue($"{prefix}_{i}_BrepGz", out object? gzObj) || gzObj is not byte[] gzBytes)
                continue;

            Brep? dupBrep = DeserializeBrepFromGzBytes(gzBytes);
            if (dupBrep is null || dupBrep.Faces.Count != 1)
            {
                dupBrep?.Dispose();
                continue;
            }

            int edgeCount = d.GetInteger($"{prefix}_{i}_EdgeCount", -1);
            Point3d bbMin = d.GetPoint3d($"{prefix}_{i}_BBoxMin", Point3d.Unset);
            Point3d bbMax = d.GetPoint3d($"{prefix}_{i}_BBoxMax", Point3d.Unset);
            if (edgeCount < 0 || !bbMin.IsValid || !bbMax.IsValid)
            {
                dupBrep.Dispose();
                continue;
            }

            list.Add(new PreTrimParentSnapshot
            {
                ParentObjectId = parentId,
                PreTrimBrep = dupBrep,
                PostTrimEdgeCount = edgeCount,
                PostTrimBBoxMin = bbMin,
                PostTrimBBoxMax = bbMax
            });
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

    private static double ClampFinite(double value, double min, double max, double fallback)
    {
        if (!double.IsFinite(value))
            return System.Math.Clamp(fallback, min, max);
        return System.Math.Clamp(value, min, max);
    }
}
