using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Fillet;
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
/// Immutable snapshot of a free parent <see cref="Curve"/> captured immediately before
/// <c>FreeformCurveFillet</c> trimmed or extended it, enabling non-destructive Query Edit,
/// unchecking Trim, and construction history replay without losing the original curve geometry.
/// </summary>
public sealed class PreTrimCurveSnapshot : IDisposable
{
    public required Guid ParentObjectId { get; init; }
    public required Curve PreTrimCurve { get; init; }
    public double PostTrimLength { get; init; }
    public Point3d PostTrimBBoxMin { get; init; }
    public Point3d PostTrimBBoxMax { get; init; }

    public static PreTrimCurveSnapshot? Create(Guid parentId, Curve preTrimCurve, Curve postTrimCurve)
    {
        if (parentId == Guid.Empty || preTrimCurve is null || !preTrimCurve.IsValid || postTrimCurve is null || !postTrimCurve.IsValid)
            return null;

        Curve? dupPre = preTrimCurve.DuplicateCurve();
        if (dupPre is null || !dupPre.IsValid)
        {
            dupPre?.Dispose();
            return null;
        }

        double postLen = postTrimCurve.GetLength();
        BoundingBox postBox = postTrimCurve.GetBoundingBox(true);
        if (!double.IsFinite(postLen) || postLen <= 0.0 || !postBox.IsValid)
        {
            dupPre.Dispose();
            return null;
        }

        return new PreTrimCurveSnapshot
        {
            ParentObjectId = parentId,
            PreTrimCurve = dupPre,
            PostTrimLength = postLen,
            PostTrimBBoxMin = postBox.Min,
            PostTrimBBoxMax = postBox.Max
        };
    }

    public bool MatchesCurrentParent(Curve? currentParentCurve, double tol)
        => MatchesCurrentParent(currentParentCurve, tol, out _);

    public bool MatchesCurrentParent(Curve? currentParentCurve, double tol, out string? mismatchReason)
    {
        mismatchReason = null;
        if (PreTrimCurve is null || !PreTrimCurve.IsValid)
        {
            mismatchReason = "Stored pre-trim curve snapshot is invalid.";
            return false;
        }

        if (currentParentCurve is null || !currentParentCurve.IsValid)
        {
            mismatchReason = "Current parent curve is missing or invalid.";
            return false;
        }

        double curLen = currentParentCurve.GetLength();
        double lenTol = System.Math.Max(tol * 50.0, System.Math.Max(PostTrimLength * 1e-3, 0.05));
        if (!double.IsFinite(curLen) || System.Math.Abs(curLen - PostTrimLength) > lenTol)
        {
            mismatchReason = $"Curve length changed ({PostTrimLength:F3} -> {curLen:F3}, tol={lenTol:F3}).";
            return false;
        }

        BoundingBox curBox = currentParentCurve.GetBoundingBox(true);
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

    public PreTrimCurveSnapshot Clone()
    {
        return new PreTrimCurveSnapshot
        {
            ParentObjectId = ParentObjectId,
            PreTrimCurve = PreTrimCurve.DuplicateCurve()
                ?? throw new InvalidOperationException("Failed to duplicate PreTrimCurve snapshot."),
            PostTrimLength = PostTrimLength,
            PostTrimBBoxMin = PostTrimBBoxMin,
            PostTrimBBoxMax = PostTrimBBoxMax
        };
    }

    public void Dispose()
    {
        PreTrimCurve?.Dispose();
    }
}

/// <summary>
/// Persistent model of an Alias 2026.1-style Freeform Curve Fillet feature, serialized into Rhino
/// <see cref="ObjectAttributes.UserDictionary"/> for Query Edit and construction history auto-updates.
/// </summary>
public sealed class CurveFilletDefinition
{
    public const string DictionaryKey = "FreeformCurveFillet.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>
    /// Runtime object ID of the committed RhinoObject that owns this definition.
    /// Prevents copied/mirrored/pasted duplicates from remaining bound to original parent curves.
    /// </summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>Side 1 (Pink) input curve or surface edge anchor.</summary>
    public CurveAnchorRef Side1Anchor { get; set; } = new();

    /// <summary>Side 2 (Yellow) input curve or surface edge anchor.</summary>
    public CurveAnchorRef Side2Anchor { get; set; } = new();

    /// <summary>Normalized [0, 1] parameter of the Side 1 (Pink) quadrant dot along the input curve.</summary>
    public double Side1PickParamT { get; set; } = 0.5;

    /// <summary>Normalized [0, 1] parameter of the Side 2 (Yellow) quadrant dot along the input curve.</summary>
    public double Side2PickParamT { get; set; } = 0.5;

    /// <summary>Pure-C# Curve Fillet mathematical parameters.</summary>
    public CurveFilletParameters Parameters { get; set; } = new();

    // Blend-style per-side non-destructive trimming (FreeCurve inputs only)
    public bool TrimSide1 { get; set; } = false;
    public bool TrimSide2 { get; set; } = false;
    public PreTrimCurveSnapshot? Side1PreTrim { get; set; }
    public PreTrimCurveSnapshot? Side2PreTrim { get; set; }

    // Viewport display & analysis options
    public bool ShowCurvatureComb { get; set; } = false;
    public int CombDensity { get; set; } = 32;
    public double CombScale { get; set; } = 1.0;
    public bool ShowControlPolygon { get; set; } = true;
    public bool ShowContinuityLabels { get; set; } = true;

    // Control Options & history settings
    public G2MetricMode G2Metric { get; set; } = G2MetricMode.AliasNormalized;
    public double DragSensitivity { get; set; } = 0.0;
    public bool AutoUpdateHistory { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;

    /// <summary>True when Side 1 references a standalone FreeCurve that can be trimmed/extended.</summary>
    public bool CanTrimSide1 => Side1Anchor.Kind == CurveAnchorKind.FreeCurve;

    /// <summary>True when Side 2 references a standalone FreeCurve that can be trimmed/extended.</summary>
    public bool CanTrimSide2 => Side2Anchor.Kind == CurveAnchorKind.FreeCurve;

    public bool ReferencesObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        return Side1Anchor.ObjectId == objectId || Side2Anchor.ObjectId == objectId;
    }

    public bool ReferencesAny(IReadOnlyCollection<Guid> objectIds)
    {
        if (objectIds is null || objectIds.Count == 0)
            return false;

        return (Side1Anchor.ObjectId != Guid.Empty && objectIds.Contains(Side1Anchor.ObjectId))
            || (Side2Anchor.ObjectId != Guid.Empty && objectIds.Contains(Side2Anchor.ObjectId));
    }

    public List<Guid> GetDistinctParentIds()
    {
        var list = new List<Guid>(2);
        if (Side1Anchor.ObjectId != Guid.Empty)
            list.Add(Side1Anchor.ObjectId);
        if (Side2Anchor.ObjectId != Guid.Empty && Side2Anchor.ObjectId != Side1Anchor.ObjectId)
            list.Add(Side2Anchor.ObjectId);
        return list;
    }

    public CurveFilletDefinition Clone()
    {
        return new CurveFilletDefinition
        {
            OwnerObjectId = OwnerObjectId,
            Side1Anchor = Side1Anchor,
            Side2Anchor = Side2Anchor,
            Side1PickParamT = Side1PickParamT,
            Side2PickParamT = Side2PickParamT,
            Parameters = Parameters with { },
            TrimSide1 = TrimSide1,
            TrimSide2 = TrimSide2,
            Side1PreTrim = Side1PreTrim?.Clone(),
            Side2PreTrim = Side2PreTrim?.Clone(),
            ShowCurvatureComb = ShowCurvatureComb,
            CombDensity = CombDensity,
            CombScale = CombScale,
            ShowControlPolygon = ShowControlPolygon,
            ShowContinuityLabels = ShowContinuityLabels,
            G2Metric = G2Metric,
            DragSensitivity = DragSensitivity,
            AutoUpdateHistory = AutoUpdateHistory,
            UsesNativeHistory = UsesNativeHistory
        };
    }

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);

        d.Set("OwnerObjectId", OwnerObjectId);
        WriteAnchor(d, "Side1", Side1Anchor);
        WriteAnchor(d, "Side2", Side2Anchor);
        d.Set("Side1PickParamT", ClampFinite(Side1PickParamT, 0.0, 1.0, 0.5));
        d.Set("Side2PickParamT", ClampFinite(Side2PickParamT, 0.0, 1.0, 0.5));

        var p = Parameters;
        d.Set("ConstructionType", (int)p.ConstructionType);
        d.Set("SectionType", (int)p.SectionType);
        d.Set("CurvatureSide", (int)p.CurvatureSide);
        d.Set("SpecifyMode", (int)p.SpecifyMode);
        d.Set("ChordalType", (int)p.ChordalType);
        d.Set("Radius", p.Radius);
        d.Set("CenterRadius", p.CenterRadius);
        d.Set("ChordLength", p.ChordLength);
        d.Set("FormFactor", p.FormFactor);
        d.Set("Bias", ClampFinite(p.Bias, CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead, 1.0));
        d.Set("Lead", ClampFinite(p.Lead, CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead, 1.0));
        d.Set("UseMinimumRadius", p.UseMinimumRadius);
        d.Set("MinimumRadius", ClampFinite(p.MinimumRadius, 1e-3, 1e6, 2.0));

        d.Set("PlaneMode", (int)p.PlaneMode);
        d.Set("PlaneVectorMode", (int)p.PlaneVector.Mode);
        d.Set("PlaneVectorRespectCPlane", p.PlaneVector.RespectCPlane);
        d.Set("PlaneVectorCustom", new Vector3d(p.PlaneVector.CustomDirection.X, p.PlaneVector.CustomDirection.Y, p.PlaneVector.CustomDirection.Z));
        d.Set("PlaneVectorSavedView", new Vector3d(p.PlaneVector.SavedViewDirection.X, p.PlaneVector.SavedViewDirection.Y, p.PlaneVector.SavedViewDirection.Z));
        d.Set("IsManipVector", p.IsManipVector);

        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("Degree", p.Degree);
        d.Set("Spans", System.Math.Clamp(p.Spans, 1, 3));

        d.Set("TrimSide1", TrimSide1);
        d.Set("TrimSide2", TrimSide2);
        WritePreTrimSnapshot(d, "Side1PreTrim", Side1PreTrim);
        WritePreTrimSnapshot(d, "Side2PreTrim", Side2PreTrim);

        d.Set("ShowCurvatureComb", ShowCurvatureComb);
        d.Set("CombDensity", CombDensity);
        d.Set("CombScale", CombScale);
        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("ShowContinuityLabels", ShowContinuityLabels);

        d.Set("G2Metric", (int)G2Metric);
        d.Set("DragSensitivity", DragSensitivity);
        d.Set("AutoUpdateHistory", AutoUpdateHistory);
        d.Set("UsesNativeHistory", UsesNativeHistory);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out CurveFilletDefinition? definition)
    {
        definition = null;
        if (d is null || !d.ContainsKey("Side1ObjectId") || !d.ContainsKey("Side2ObjectId"))
            return false;

        var side1 = ReadAnchor(d, "Side1");
        var side2 = ReadAnchor(d, "Side2");
        if (!side1.IsValid || !side2.IsValid)
            return false;

        Vector3d customDir = d.GetVector3d("PlaneVectorCustom", Vector3d.ZAxis);
        Vector3d savedView = d.GetVector3d("PlaneVectorSavedView", Vector3d.Zero);

        definition = new CurveFilletDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            Side1Anchor = side1,
            Side2Anchor = side2,
            Side1PickParamT = ClampFinite(d.GetDouble("Side1PickParamT", side1.CurveParamT), 0.0, 1.0, 0.5),
            Side2PickParamT = ClampFinite(d.GetDouble("Side2PickParamT", side2.CurveParamT), 0.0, 1.0, 0.5),
            TrimSide1 = d.GetBool("TrimSide1", false),
            TrimSide2 = d.GetBool("TrimSide2", false),
            Side1PreTrim = ReadPreTrimSnapshot(d, "Side1PreTrim"),
            Side2PreTrim = ReadPreTrimSnapshot(d, "Side2PreTrim"),
            ShowCurvatureComb = d.GetBool("ShowCurvatureComb", false),
            CombDensity = System.Math.Clamp(d.GetInteger("CombDensity", 32), 8, 128),
            CombScale = ClampFinite(d.GetDouble("CombScale", 1.0), 0.05, 20.0, 1.0),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            ShowContinuityLabels = d.GetBool("ShowContinuityLabels", true),
            G2Metric = (G2MetricMode)System.Math.Clamp(d.GetInteger("G2Metric", (int)G2MetricMode.AliasNormalized), 0, 1),
            DragSensitivity = ClampFinite(d.GetDouble("DragSensitivity", 0.0), 0.0, 100.0, 0.0),
            AutoUpdateHistory = d.GetBool("AutoUpdateHistory", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            Parameters = new CurveFilletParameters
            {
                ConstructionType = (CurveFilletConstructionType)System.Math.Clamp(d.GetInteger("ConstructionType", (int)CurveFilletConstructionType.Radius), 0, 1),
                SectionType = (FilletSectionType)System.Math.Clamp(d.GetInteger("SectionType", (int)FilletSectionType.G1Circular), 0, 5),
                CurvatureSide = (FilletCurvatureSides)System.Math.Clamp(d.GetInteger("CurvatureSide", (int)FilletCurvatureSides.Both), 0, 2),
                SpecifyMode = (CurveFilletSpecifyMode)System.Math.Clamp(d.GetInteger("SpecifyMode", (int)CurveFilletSpecifyMode.TangentOffset), 0, 2),
                ChordalType = (CurveFilletChordalType)System.Math.Clamp(d.GetInteger("ChordalType", (int)CurveFilletChordalType.ChordalLength), 0, 1),
                Radius = ClampFinite(d.GetDouble("Radius", 5.0), 1e-4, 1e6, 5.0),
                CenterRadius = ClampFinite(d.GetDouble("CenterRadius", 5.0), 1e-4, 1e6, 5.0),
                ChordLength = ClampFinite(d.GetDouble("ChordLength", 5.0), 1e-4, 1e6, 5.0),
                FormFactor = ClampFinite(d.GetDouble("FormFactor", 1.0), CurveFilletParameters.MinFormFactor, CurveFilletParameters.MaxFormFactor, 1.0),
                Bias = ClampFinite(d.GetDouble("Bias", 1.0), CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead, 1.0),
                Lead = ClampFinite(d.GetDouble("Lead", 1.0), CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead, 1.0),
                UseMinimumRadius = d.GetBool("UseMinimumRadius", false),
                MinimumRadius = ClampFinite(d.GetDouble("MinimumRadius", 2.0), 1e-3, 1e6, 2.0),
                PlaneMode = (CurveFilletPlaneMode)System.Math.Clamp(d.GetInteger("PlaneMode", (int)CurveFilletPlaneMode.Automatic), 0, 1),
                PlaneVector = new AlignVectorSpec
                {
                    Mode = (AlignVectorMode)System.Math.Clamp(d.GetInteger("PlaneVectorMode", (int)AlignVectorMode.View), 0, 4),
                    RespectCPlane = d.GetBool("PlaneVectorRespectCPlane", false),
                    CustomDirection = customDir.IsValid ? new Vec3(customDir.X, customDir.Y, customDir.Z) : Vec3.ZAxis,
                    SavedViewDirection = savedView.IsValid ? new Vec3(savedView.X, savedView.Y, savedView.Z) : Vec3.Zero
                },
                IsManipVector = d.GetBool("IsManipVector", false),
                ExplicitControl = d.GetBool("ExplicitControl", false),
                Degree = System.Math.Clamp(d.GetInteger("Degree", 5), 1, CurveFilletParameters.MaxExplicitDegree),
                Spans = System.Math.Clamp(d.GetInteger("Spans", 1), 1, 3)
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

    public static bool TryReadFromObject(RhinoObject? obj, out CurveFilletDefinition? definition)
    {
        definition = null;
        if (obj is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetDictionary(DictionaryKey, out var subDict))
            return false;

        return TryFromDictionary(subDict, out definition);
    }

    /// <summary>
    /// Validates persisted pre-trim free-curve snapshots against the current document objects.
    /// Callers MUST dispose the returned <see cref="Curve"/> instances when done.
    /// </summary>
    public static Dictionary<Guid, Curve> BuildValidatedPreTrimOverrides(
        RhinoDoc doc,
        CurveFilletDefinition def,
        bool logDiagnostics = false)
    {
        var result = new Dictionary<Guid, Curve>();
        if (doc is null || def is null)
            return result;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
        TryAddValidated(doc, def.Side1PreTrim, "Side 1", tol, logDiagnostics, result);
        TryAddValidated(doc, def.Side2PreTrim, "Side 2", tol, logDiagnostics, result);
        return result;

        static void TryAddValidated(
            RhinoDoc d,
            PreTrimCurveSnapshot? snap,
            string sideLabel,
            double t,
            bool log,
            Dictionary<Guid, Curve> dict)
        {
            if (snap is null || snap.ParentObjectId == Guid.Empty || dict.ContainsKey(snap.ParentObjectId))
                return;

            var rhObj = d.Objects.FindId(snap.ParentObjectId);
            if (rhObj?.Geometry is not Curve curCurve || !curCurve.IsValid)
            {
                if (log)
                    RhinoApp.WriteLine($"FreeformCurveFillet: {sideLabel} pre-trim snapshot skipped (parent curve not found).");
                return;
            }

            if (snap.MatchesCurrentParent(curCurve, t, out string? mismatchReason))
            {
                Curve? copy = snap.PreTrimCurve.DuplicateCurve();
                if (copy is not null)
                    dict[snap.ParentObjectId] = copy;
            }
            else if (log)
            {
                RhinoApp.WriteLine($"FreeformCurveFillet: {sideLabel} pre-trim snapshot skipped ({mismatchReason}).");
            }
        }
    }

    private static void WriteAnchor(ArchivableDictionary d, string prefix, CurveAnchorRef anchor)
    {
        d.Set($"{prefix}Kind", (int)anchor.Kind);
        d.Set($"{prefix}ObjectId", anchor.ObjectId);
        d.Set($"{prefix}EdgeIndex", anchor.EdgeIndex);
        d.Set($"{prefix}FaceIndex", anchor.FaceIndex);
        d.Set($"{prefix}CurveParamT", ClampFinite(anchor.CurveParamT, 0.0, 1.0, 0.5));
    }

    private static CurveAnchorRef ReadAnchor(ArchivableDictionary d, string prefix)
    {
        var kind = (CurveAnchorKind)System.Math.Clamp(d.GetInteger($"{prefix}Kind", (int)CurveAnchorKind.FreeCurve), 0, 2);
        return new CurveAnchorRef
        {
            Kind = kind,
            ObjectId = d.GetGuid($"{prefix}ObjectId", Guid.Empty),
            EdgeIndex = d.GetInteger($"{prefix}EdgeIndex", -1),
            FaceIndex = d.GetInteger($"{prefix}FaceIndex", -1),
            IsoDirection = 0,
            IsoParam = 0.5,
            CurveParamT = ClampFinite(d.GetDouble($"{prefix}CurveParamT", 0.5), 0.0, 1.0, 0.5),
            FlipTangent = false
        };
    }

    private static void WritePreTrimSnapshot(ArchivableDictionary d, string prefix, PreTrimCurveSnapshot? snap)
    {
        if (snap is null || snap.ParentObjectId == Guid.Empty || snap.PreTrimCurve is null || !snap.PreTrimCurve.IsValid)
        {
            d.Set($"{prefix}_Has", false);
            return;
        }

        byte[]? gzBytes = SerializeCurveToGzBytes(snap.PreTrimCurve);
        if (gzBytes is null || gzBytes.Length == 0)
        {
            d.Set($"{prefix}_Has", false);
            return;
        }

        d.Set($"{prefix}_Has", true);
        d.Set($"{prefix}_ParentId", snap.ParentObjectId);
        d.Set($"{prefix}_CurveGz", gzBytes);
        d.Set($"{prefix}_Length", snap.PostTrimLength);
        d.Set($"{prefix}_BBoxMin", snap.PostTrimBBoxMin);
        d.Set($"{prefix}_BBoxMax", snap.PostTrimBBoxMax);
    }

    private static PreTrimCurveSnapshot? ReadPreTrimSnapshot(ArchivableDictionary d, string prefix)
    {
        if (!d.GetBool($"{prefix}_Has", false))
            return null;

        Guid parentId = d.GetGuid($"{prefix}_ParentId", Guid.Empty);
        if (parentId == Guid.Empty)
            return null;

        if (!d.TryGetValue($"{prefix}_CurveGz", out object? gzObj) || gzObj is not byte[] gzBytes)
            return null;

        Curve? dupCurve = DeserializeCurveFromGzBytes(gzBytes);
        if (dupCurve is null || !dupCurve.IsValid)
        {
            dupCurve?.Dispose();
            return null;
        }

        double postLen = d.GetDouble($"{prefix}_Length", -1.0);
        Point3d bbMin = d.GetPoint3d($"{prefix}_BBoxMin", Point3d.Unset);
        Point3d bbMax = d.GetPoint3d($"{prefix}_BBoxMax", Point3d.Unset);
        if (!double.IsFinite(postLen) || postLen <= 0.0 || !bbMin.IsValid || !bbMax.IsValid)
        {
            dupCurve.Dispose();
            return null;
        }

        return new PreTrimCurveSnapshot
        {
            ParentObjectId = parentId,
            PreTrimCurve = dupCurve,
            PostTrimLength = postLen,
            PostTrimBBoxMin = bbMin,
            PostTrimBBoxMax = bbMax
        };
    }

    private static byte[]? SerializeCurveToGzBytes(Curve curve)
    {
        try
        {
            string json = curve.ToJSON(new SerializationOptions());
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

    private static Curve? DeserializeCurveFromGzBytes(byte[] gzBytes)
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
            return CommonObject.FromJSON(json) as Curve;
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
