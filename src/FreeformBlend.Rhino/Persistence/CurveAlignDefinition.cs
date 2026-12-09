using System;
using System.Collections.Generic;
using System.Globalization;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino.Collections;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Persistent model of an Alias-style Curve Align feature (Curve -> Curve or Curve -> Surface)
/// serialized into <see cref="ObjectAttributes.UserDictionary"/> for Query Edit (<c>FreeformAlignEdit</c>)
/// and automatic Master-change history replay (<see cref="CurveAlignHistoryHandler"/>).
/// Stores a compact pre-align curve snapshot (including rational weights) so In-Place edits re-solve
/// without cumulative drift whenever the Master geometry changes.
/// </summary>
public sealed class CurveAlignDefinition
{
    public const string DictionaryKey = "FreeformCurveAlign.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>Runtime ObjectId of the committed RhinoObject that owns this Curve Align definition.</summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>Input curve object ID (same as <see cref="OwnerObjectId"/> in In-Place mode).</summary>
    public Guid InputObjectId { get; set; } = Guid.Empty;

    /// <summary>False = align curve start (t = 0); True = align curve end (t = 1).</summary>
    public bool AlignAtEnd { get; set; }

    // Master reference
    public CurveAlignMasterKind MasterKind { get; set; } = CurveAlignMasterKind.Curve;
    public Guid MasterObjectId { get; set; } = Guid.Empty;
    public int MasterEdgeIndex { get; set; } = -1;
    public int MasterFaceIndex { get; set; } = -1;
    public bool MasterIsIsoparm { get; set; }
    public int MasterIsoDirection { get; set; }
    public double MasterIsoParam { get; set; } = 0.5;
    public Guid MasterSupportObjectId { get; set; } = Guid.Empty;
    public int MasterSupportFaceIndex { get; set; } = -1;

    /// <summary>Core mathematical Curve Align parameters.</summary>
    public CurveAlignParameters Parameters { get; set; } = new();

    /// <summary>Compact pre-align base NURBS curve snapshot (preserving rational weights).</summary>
    public BSplineCurveData? BaseCurveSnapshot { get; set; }

    /// <summary>
    /// Quantized CV/weight fingerprint of the last committed aligned curve so
    /// <see cref="CurveAlignHistoryHandler"/> can detect direct manual user edits and break history cleanly.
    /// </summary>
    public long LastCommittedGeometryHash { get; set; }

    // Display, Diagnostics & Interaction options
    public bool ShowControlPolygon { get; set; } = true;
    public bool EnableProxyDisplay { get; set; } = false;
    public G2MetricMode G2Metric { get; set; } = G2MetricMode.AliasNormalized;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;
    public double DragSensitivity { get; set; } = 0.0;
    public bool CreateHistory { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;

    public bool HasMasterSurface =>
        MasterKind != CurveAlignMasterKind.Curve
        || (MasterSupportObjectId != Guid.Empty && MasterSupportFaceIndex >= 0);

    public bool ReferencesMasterObject(Guid objectId)
    {
        if (objectId == Guid.Empty)
            return false;

        return objectId == MasterObjectId || objectId == MasterSupportObjectId;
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

        if (MasterObjectId != Guid.Empty && objectIds.Contains(MasterObjectId))
            return true;

        if (MasterSupportObjectId != Guid.Empty && objectIds.Contains(MasterSupportObjectId))
            return true;

        return false;
    }

    public IReadOnlyList<Guid> CollectParentIds()
    {
        var ids = new List<Guid>(3);
        var seen = new HashSet<Guid>();

        if (Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
            InputObjectId != Guid.Empty &&
            InputObjectId != OwnerObjectId &&
            seen.Add(InputObjectId))
        {
            ids.Add(InputObjectId);
        }

        if (MasterObjectId != Guid.Empty && MasterObjectId != OwnerObjectId && seen.Add(MasterObjectId))
            ids.Add(MasterObjectId);

        if (MasterSupportObjectId != Guid.Empty && MasterSupportObjectId != OwnerObjectId && seen.Add(MasterSupportObjectId))
            ids.Add(MasterSupportObjectId);

        return ids;
    }

    public CurveAlignDefinition Clone() => new()
    {
        OwnerObjectId = OwnerObjectId,
        InputObjectId = InputObjectId,
        AlignAtEnd = AlignAtEnd,
        MasterKind = MasterKind,
        MasterObjectId = MasterObjectId,
        MasterEdgeIndex = MasterEdgeIndex,
        MasterFaceIndex = MasterFaceIndex,
        MasterIsIsoparm = MasterIsIsoparm,
        MasterIsoDirection = MasterIsoDirection,
        MasterIsoParam = MasterIsoParam,
        MasterSupportObjectId = MasterSupportObjectId,
        MasterSupportFaceIndex = MasterSupportFaceIndex,
        Parameters = Parameters with { },
        BaseCurveSnapshot = CloneCurveData(BaseCurveSnapshot),
        LastCommittedGeometryHash = LastCommittedGeometryHash,
        ShowControlPolygon = ShowControlPolygon,
        EnableProxyDisplay = EnableProxyDisplay,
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
        d.Set("AlignAtEnd", AlignAtEnd);

        d.Set("MasterKind", (int)MasterKind);
        d.Set("MasterObjectId", MasterObjectId);
        d.Set("MasterEdgeIndex", MasterEdgeIndex);
        d.Set("MasterFaceIndex", MasterFaceIndex);
        d.Set("MasterIsIsoparm", MasterIsIsoparm);
        d.Set("MasterIsoDirection", MasterIsoDirection);
        d.Set("MasterIsoParam", MasterIsoParam);
        d.Set("MasterSupportObjectId", MasterSupportObjectId);
        d.Set("MasterSupportFaceIndex", MasterSupportFaceIndex);
        d.Set("LastCommittedGeometryHash", LastCommittedGeometryHash.ToString(CultureInfo.InvariantCulture));

        var p = Parameters;
        d.Set("Continuity", (int)p.Continuity);
        d.Set("LockPositionCv", p.LockPositionCv);
        d.Set("FlipMasterDirection", p.FlipMasterDirection);
        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("ExplicitDegree", p.ExplicitDegree ?? -1);
        d.Set("ExplicitSpans", p.ExplicitSpans ?? -1);
        d.Set("TangentScale", p.TangentScale);
        d.Set("CurvatureScale", p.CurvatureScale);
        d.Set("G3Scale", p.G3Scale);
        d.Set("AutoScaleG2", p.AutoScaleG2);
        d.Set("AutoScaleG3", p.AutoScaleG3);
        d.Set("Blending", p.Blending);
        d.Set("ExtraCvs", p.ExtraCvs);
        d.Set("BlendFactor", p.BlendFactor);
        d.Set("OppositeEndLock", p.OppositeEndLock);
        d.Set("AttachPoint", p.AttachPoint);
        d.Set("SurfaceAttachU", p.SurfaceAttachU);
        d.Set("SurfaceAttachV", p.SurfaceAttachV);
        d.Set("SurfaceAlignMode", (int)p.SurfaceAlignMode);
        d.Set("SurfaceUvDirection", (int)p.SurfaceUvDirection);
        d.Set("VectorMode", (int)p.VectorSpec.Mode);
        d.Set("VectorX", p.VectorSpec.CustomDirection.X);
        d.Set("VectorY", p.VectorSpec.CustomDirection.Y);
        d.Set("VectorZ", p.VectorSpec.CustomDirection.Z);
        d.Set("SavedViewX", p.VectorSpec.SavedViewDirection.X);
        d.Set("SavedViewY", p.VectorSpec.SavedViewDirection.Y);
        d.Set("SavedViewZ", p.VectorSpec.SavedViewDirection.Z);
        d.Set("VectorRespectCPlane", p.VectorSpec.RespectCPlane);
        d.Set("ModifyMode", (int)p.ModifyMode);
        d.Set("ContinuityCheck", (int)p.ContinuityCheck);
        d.Set("MakeNonRational", p.MakeNonRational);

        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("EnableProxyDisplay", EnableProxyDisplay);
        d.Set("G2Metric", (int)G2Metric);
        d.Set("DragUpdate", (int)DragUpdate);
        d.Set("DragSensitivity", DragSensitivity);
        d.Set("CreateHistory", CreateHistory);
        d.Set("UsesNativeHistory", UsesNativeHistory);

        WriteCurveSnapshot(d, BaseCurveSnapshot);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out CurveAlignDefinition? definition)
    {
        definition = null;
        if (d is null || !d.ContainsKey("InputObjectId") || !d.ContainsKey("MasterObjectId"))
            return false;

        Guid masterId = d.GetGuid("MasterObjectId", Guid.Empty);
        if (masterId == Guid.Empty)
            return false;

        long geomHash = 0;
        if (d.TryGetString("LastCommittedGeometryHash", out string? hashStr) &&
            long.TryParse(hashStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long parsedHash))
        {
            geomHash = parsedHash;
        }

        int rawDeg = d.GetInteger("ExplicitDegree", -1);
        int rawSpans = d.GetInteger("ExplicitSpans", -1);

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

        definition = new CurveAlignDefinition
        {
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            InputObjectId = d.GetGuid("InputObjectId", Guid.Empty),
            AlignAtEnd = d.GetBool("AlignAtEnd", false),
            MasterKind = (CurveAlignMasterKind)System.Math.Clamp(d.GetInteger("MasterKind", 0), 0, 2),
            MasterObjectId = masterId,
            MasterEdgeIndex = d.GetInteger("MasterEdgeIndex", -1),
            MasterFaceIndex = d.GetInteger("MasterFaceIndex", -1),
            MasterIsIsoparm = d.GetBool("MasterIsIsoparm", false),
            MasterIsoDirection = d.GetInteger("MasterIsoDirection", 0) == 1 ? 1 : 0,
            MasterIsoParam = ClampFinite(d.GetDouble("MasterIsoParam", 0.5), 0.0, 1.0, 0.5),
            MasterSupportObjectId = d.GetGuid("MasterSupportObjectId", Guid.Empty),
            MasterSupportFaceIndex = d.GetInteger("MasterSupportFaceIndex", -1),
            LastCommittedGeometryHash = geomHash,
            BaseCurveSnapshot = ReadCurveSnapshot(d),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            EnableProxyDisplay = d.GetBool("EnableProxyDisplay", false),
            G2Metric = (G2MetricMode)System.Math.Clamp(d.GetInteger("G2Metric", (int)G2MetricMode.AliasNormalized), 0, 1),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = ClampFinite(d.GetDouble("DragSensitivity", 0.0), 0.0, 100.0, 0.0),
            CreateHistory = d.GetBool("CreateHistory", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            Parameters = new CurveAlignParameters
            {
                Continuity = (ContinuityOrder)System.Math.Clamp(d.GetInteger("Continuity", (int)ContinuityOrder.G2), 0, 3),
                LockPositionCv = d.GetBool("LockPositionCv", false),
                FlipMasterDirection = d.GetBool("FlipMasterDirection", false),
                ExplicitControl = d.GetBool("ExplicitControl", false),
                ExplicitDegree = rawDeg >= 1 ? System.Math.Clamp(rawDeg, 1, 11) : null,
                ExplicitSpans = rawSpans >= 1 ? System.Math.Clamp(rawSpans, 1, 32) : null,
                TangentScale = ClampFinite(d.GetDouble("TangentScale", 1.0), -50.0, 50.0, 1.0),
                CurvatureScale = ClampFinite(d.GetDouble("CurvatureScale", 1.0), -50.0, 50.0, 1.0),
                G3Scale = ClampFinite(d.GetDouble("G3Scale", 1.0), -50.0, 50.0, 1.0),
                AutoScaleG2 = autoG2,
                AutoScaleG3 = autoG3,
                Blending = d.GetBool("Blending", false),
                ExtraCvs = System.Math.Clamp(d.GetInteger("ExtraCvs", 0), 0, 16),
                BlendFactor = ClampFinite(d.GetDouble("BlendFactor", 0.0), -1.0, 1.0, 0.0),
                OppositeEndLock = System.Math.Clamp(d.GetInteger("OppositeEndLock", -1), -1, 3),
                AttachPoint = ClampFinite(d.GetDouble("AttachPoint", 0.0), 0.0, 1.0, 0.0),
                SurfaceAttachU = ClampFinite(d.GetDouble("SurfaceAttachU", 0.5), 0.0, 1.0, 0.5),
                SurfaceAttachV = ClampFinite(d.GetDouble("SurfaceAttachV", 0.5), 0.0, 1.0, 0.5),
                SurfaceAlignMode = (CurveSurfaceAlignMode)System.Math.Clamp(d.GetInteger("SurfaceAlignMode", 0), 0, 1),
                SurfaceUvDirection = (CurveSurfaceUvDirection)System.Math.Clamp(d.GetInteger("SurfaceUvDirection", 0), 0, 2),
                VectorSpec = vecSpec,
                ModifyMode = (AlignModifyMode)System.Math.Clamp(d.GetInteger("ModifyMode", 0), 0, 1),
                ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(d.GetInteger("ContinuityCheck", 0), 0, 4),
                MakeNonRational = d.GetBool("MakeNonRational", false)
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

    public static bool TryReadFromObject(RhinoObject? obj, out CurveAlignDefinition? definition)
    {
        definition = null;
        if (obj is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetDictionary(DictionaryKey, out var subDict))
            return false;

        return TryFromDictionary(subDict, out definition);
    }

    /// <summary>
    /// Computes a stable geometry fingerprint of a BSplineCurveData's structure and quantized CV/weight values
    /// so <see cref="CurveAlignHistoryHandler"/> can detect direct user edits to an In-Place aligned curve.
    /// </summary>
    public static long ComputeCurveHash(BSplineCurveData? curve)
    {
        if (curve is null)
            return 0;

        unchecked
        {
            long hash = 17;
            hash = hash * 31 + curve.Degree;
            hash = hash * 31 + curve.ControlPoints.Length;
            hash = hash * 31 + curve.Knots.Length;

            for (int i = 0; i < curve.ControlPoints.Length; i++)
            {
                Vec3 p = curve.ControlPoints[i];
                hash = hash * 31 + (long)System.Math.Round(p.X * 1e4);
                hash = hash * 31 + (long)System.Math.Round(p.Y * 1e4);
                hash = hash * 31 + (long)System.Math.Round(p.Z * 1e4);
                if (curve.Weights is not null && i < curve.Weights.Length)
                    hash = hash * 31 + (long)System.Math.Round(curve.Weights[i] * 1e5);
            }

            return hash == 0 ? 1 : hash;
        }
    }

    public static BSplineCurveData? CloneCurveData(BSplineCurveData? src)
    {
        if (src is null)
            return null;

        var cps = (Vec3[])src.ControlPoints.Clone();
        var knots = (double[])src.Knots.Clone();
        double[]? weights = src.Weights is not null ? (double[])src.Weights.Clone() : null;

        return new BSplineCurveData
        {
            Degree = src.Degree,
            ControlPoints = cps,
            Knots = knots,
            Weights = weights
        };
    }

    private static void WriteCurveSnapshot(ArchivableDictionary d, BSplineCurveData? crv)
    {
        if (crv is null)
        {
            d.Set("HasBaseCurveSnapshot", false);
            return;
        }

        int n = crv.ControlPoints.Length;
        var flatCps = new double[n * 3];
        for (int i = 0; i < n; i++)
        {
            Vec3 p = crv.ControlPoints[i];
            flatCps[i * 3] = p.X;
            flatCps[i * 3 + 1] = p.Y;
            flatCps[i * 3 + 2] = p.Z;
        }

        d.Set("HasBaseCurveSnapshot", true);
        d.Set("SnapDeg", crv.Degree);
        d.Set("SnapCount", n);
        d.Set("SnapKnots", crv.Knots);
        d.Set("SnapCps", flatCps);
        d.Set("SnapHasWeights", crv.Weights is not null);
        if (crv.Weights is not null)
            d.Set("SnapWeights", crv.Weights);
    }

    private static BSplineCurveData? ReadCurveSnapshot(ArchivableDictionary d)
    {
        if (!d.GetBool("HasBaseCurveSnapshot", false))
            return null;

        int deg = d.GetInteger("SnapDeg", 0);
        int count = d.GetInteger("SnapCount", 0);
        if (deg < 1 || count < deg + 1)
            return null;

        if (!d.TryGetValue("SnapKnots", out object? knotsObj) || knotsObj is not double[] knots ||
            !d.TryGetValue("SnapCps", out object? cpsObj) || cpsObj is not double[] flatCps)
        {
            return null;
        }

        if (knots.Length != count + deg + 1 || flatCps.Length != count * 3)
            return null;

        var cps = new Vec3[count];
        for (int i = 0; i < count; i++)
            cps[i] = new Vec3(flatCps[i * 3], flatCps[i * 3 + 1], flatCps[i * 3 + 2]);

        double[]? weights = null;
        if (d.GetBool("SnapHasWeights", false) &&
            d.TryGetValue("SnapWeights", out object? wObj) &&
            wObj is double[] wArr &&
            wArr.Length == count)
        {
            weights = (double[])wArr.Clone();
        }

        return new BSplineCurveData
        {
            Degree = deg,
            ControlPoints = cps,
            Knots = (double[])knots.Clone(),
            Weights = weights
        };
    }

    private static double ClampFinite(double v, double min, double max, double fallback) =>
        double.IsFinite(v) ? System.Math.Clamp(v, min, max) : fallback;
}
