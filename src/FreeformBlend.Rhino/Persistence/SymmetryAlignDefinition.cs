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
/// Persistent model of a Symmetry Plane Align feature (Surface edge or Curve end)
/// serialized into <see cref="ObjectAttributes.UserDictionary"/> for Query Edit
/// (<c>FreeformSymmetryAlignEdit</c> / <c>FreeformAlignEdit</c>) and automatic
/// parent-change history replay (<see cref="SymmetryAlignHistoryHandler"/>).
/// </summary>
public sealed class SymmetryAlignDefinition
{
    public const string DictionaryKey = "FreeformSymmetryAlign.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>True when aligning a curve endpoint; false when aligning a surface boundary edge.</summary>
    public bool IsCurve { get; set; }

    /// <summary>Runtime ObjectId of the committed RhinoObject that owns this symmetry alignment.</summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>Input object ID (same as <see cref="OwnerObjectId"/> in In-Place mode).</summary>
    public Guid InputObjectId { get; set; } = Guid.Empty;

    // Surface input identifiers
    public int InputEdgeIndex { get; set; } = -1;
    public int InputFaceIndex { get; set; } = 0;
    public SurfaceBoundarySide InputSide { get; set; } = SurfaceBoundarySide.SouthVMin;

    // Curve input identifier
    public bool AlignAtEnd { get; set; }

    // Optional picked document planar surface reference for live history tracking
    public Guid PlaneObjectId { get; set; } = Guid.Empty;
    public int PlaneFaceIndex { get; set; } = 0;

    /// <summary>Core mathematical Symmetry Align parameters.</summary>
    public SymmetryAlignParameters Parameters { get; set; } = new();

    /// <summary>Pre-align base surface snapshot (Surface mode).</summary>
    public BSplineSurfaceData? BaseSurfaceSnapshot { get; set; }

    /// <summary>Pre-align base curve snapshot (Curve mode).</summary>
    public BSplineCurveData? BaseCurveSnapshot { get; set; }

    /// <summary>
    /// Quantized CV/weight fingerprint of the last committed aligned geometry so
    /// <see cref="SymmetryAlignHistoryHandler"/> can detect direct user edits in In-Place mode.
    /// </summary>
    public long LastCommittedGeometryHash { get; set; }

    // Display, Diagnostics & Interaction options
    public bool ShowSymmetryPlane { get; set; } = true;
    public bool MirrorPreview { get; set; } = true;
    public bool ShowControlPolygon { get; set; } = true;
    public bool EnableProxyDisplay { get; set; } = false;
    public bool ShowDeviationComb { get; set; } = true;
    public double CombScale { get; set; } = 0.0;
    public G2MetricMode G2Metric { get; set; } = G2MetricMode.AliasNormalized;
    public DragUpdateMode DragUpdate { get; set; } = DragUpdateMode.WireframeOnDrag;
    public double DragSensitivity { get; set; } = 0.0;
    public bool CreateHistory { get; set; } = true;
    public bool UsesNativeHistory { get; set; } = false;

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

        if (Parameters.PlaneSource == SymmetryPlaneSource.PickedPlane &&
            PlaneObjectId != Guid.Empty &&
            PlaneObjectId != OwnerObjectId &&
            objectIds.Contains(PlaneObjectId))
        {
            return true;
        }

        return false;
    }

    public IReadOnlyList<Guid> CollectParentIds()
    {
        var ids = new List<Guid>(2);
        var seen = new HashSet<Guid>();

        if (Parameters.ModifyMode == AlignModifyMode.KeepOriginal &&
            InputObjectId != Guid.Empty &&
            InputObjectId != OwnerObjectId &&
            seen.Add(InputObjectId))
        {
            ids.Add(InputObjectId);
        }

        if (Parameters.PlaneSource == SymmetryPlaneSource.PickedPlane &&
            PlaneObjectId != Guid.Empty &&
            PlaneObjectId != OwnerObjectId &&
            seen.Add(PlaneObjectId))
        {
            ids.Add(PlaneObjectId);
        }

        return ids;
    }

    public SymmetryAlignDefinition Clone() => new()
    {
        IsCurve = IsCurve,
        OwnerObjectId = OwnerObjectId,
        InputObjectId = InputObjectId,
        InputEdgeIndex = InputEdgeIndex,
        InputFaceIndex = InputFaceIndex,
        InputSide = InputSide,
        AlignAtEnd = AlignAtEnd,
        PlaneObjectId = PlaneObjectId,
        PlaneFaceIndex = PlaneFaceIndex,
        Parameters = Parameters with { },
        BaseSurfaceSnapshot = AlignDefinition.CloneSurfaceData(BaseSurfaceSnapshot),
        BaseCurveSnapshot = CurveAlignDefinition.CloneCurveData(BaseCurveSnapshot),
        LastCommittedGeometryHash = LastCommittedGeometryHash,
        ShowSymmetryPlane = ShowSymmetryPlane,
        MirrorPreview = MirrorPreview,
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

        d.Set("IsCurve", IsCurve);
        d.Set("OwnerObjectId", OwnerObjectId);
        d.Set("InputObjectId", InputObjectId);
        d.Set("InputEdgeIndex", InputEdgeIndex);
        d.Set("InputFaceIndex", InputFaceIndex);
        d.Set("InputSide", (int)InputSide);
        d.Set("AlignAtEnd", AlignAtEnd);
        d.Set("PlaneObjectId", PlaneObjectId);
        d.Set("PlaneFaceIndex", PlaneFaceIndex);
        d.Set("LastCommittedGeometryHash", LastCommittedGeometryHash.ToString(CultureInfo.InvariantCulture));

        var p = Parameters;
        d.Set("PlaneSource", (int)p.PlaneSource);
        WritePlaneSpec(d, p.CustomPlane);
        d.Set("Continuity", (int)p.Continuity);
        d.Set("ProjectForPosition", p.ProjectForPosition);
        d.Set("LockPositionRow", p.LockPositionRow);
        d.Set("ExplicitControl", p.ExplicitControl);
        d.Set("ExplicitUDegree", p.ExplicitUDegree ?? -1);
        d.Set("ExplicitVDegree", p.ExplicitVDegree ?? -1);
        d.Set("ExplicitUSpans", p.ExplicitUSpans ?? -1);
        d.Set("ExplicitVSpans", p.ExplicitVSpans ?? -1);
        d.Set("FairingWeight", p.FairingWeight);
        d.Set("Blending", p.Blending);
        d.Set("ExtraCvRows", p.ExtraCvRows);
        d.Set("BlendFactor", p.BlendFactor);
        d.Set("OppositeEdgeLock", p.OppositeEdgeLock);
        d.Set("AlignStartEndTogether", p.AlignStartEndTogether);
        d.Set("StartTangentScale", p.StartTangentScale);
        d.Set("EndTangentScale", p.EndTangentScale);
        d.Set("StartCurvatureScale", p.StartCurvatureScale);
        d.Set("EndCurvatureScale", p.EndCurvatureScale);
        d.Set("StartG3Scale", p.StartG3Scale);
        d.Set("EndG3Scale", p.EndG3Scale);
        d.Set("AutoScaleG2", p.AutoScaleG2);
        d.Set("AutoScaleG3", p.AutoScaleG3);
        d.Set("MakeNonRational", p.MakeNonRational);
        d.Set("ModifyMode", (int)p.ModifyMode);
        d.Set("ContinuityCheck", (int)p.ContinuityCheck);

        d.Set("ShowSymmetryPlane", ShowSymmetryPlane);
        d.Set("MirrorPreview", MirrorPreview);
        d.Set("ShowControlPolygon", ShowControlPolygon);
        d.Set("EnableProxyDisplay", EnableProxyDisplay);
        d.Set("ShowDeviationComb", ShowDeviationComb);
        d.Set("CombScale", CombScale);
        d.Set("G2Metric", (int)G2Metric);
        d.Set("DragUpdate", (int)DragUpdate);
        d.Set("DragSensitivity", DragSensitivity);
        d.Set("CreateHistory", CreateHistory);
        d.Set("UsesNativeHistory", UsesNativeHistory);

        if (IsCurve)
            WriteCurveSnapshot(d, BaseCurveSnapshot);
        else
            WriteSurfaceSnapshot(d, BaseSurfaceSnapshot);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out SymmetryAlignDefinition? definition)
    {
        definition = null;
        if (d is null || !d.ContainsKey("InputObjectId") || !d.ContainsKey("IsCurve"))
            return false;

        long geomHash = 0;
        if (d.TryGetString("LastCommittedGeometryHash", out string? hashStr) &&
            long.TryParse(hashStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long parsedHash))
        {
            geomHash = parsedHash;
        }

        int rawUDeg = d.GetInteger("ExplicitUDegree", -1);
        int rawVDeg = d.GetInteger("ExplicitVDegree", -1);
        int rawUSpans = d.GetInteger("ExplicitUSpans", -1);
        int rawVSpans = d.GetInteger("ExplicitVSpans", -1);

        bool autoG3 = d.GetBool("AutoScaleG3", false);
        bool autoG2 = !autoG3 && d.GetBool("AutoScaleG2", false);
        bool isCurve = d.GetBool("IsCurve", false);

        definition = new SymmetryAlignDefinition
        {
            IsCurve = isCurve,
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            InputObjectId = d.GetGuid("InputObjectId", Guid.Empty),
            InputEdgeIndex = d.GetInteger("InputEdgeIndex", -1),
            InputFaceIndex = d.GetInteger("InputFaceIndex", 0),
            InputSide = (SurfaceBoundarySide)System.Math.Clamp(d.GetInteger("InputSide", 0), 0, 3),
            AlignAtEnd = d.GetBool("AlignAtEnd", false),
            PlaneObjectId = d.GetGuid("PlaneObjectId", Guid.Empty),
            PlaneFaceIndex = d.GetInteger("PlaneFaceIndex", 0),
            LastCommittedGeometryHash = geomHash,
            Parameters = new SymmetryAlignParameters
            {
                PlaneSource = (SymmetryPlaneSource)System.Math.Clamp(d.GetInteger("PlaneSource", (int)SymmetryPlaneSource.WorldXZ), 0, 4),
                CustomPlane = ReadPlaneSpec(d),
                Continuity = (ContinuityOrder)System.Math.Clamp(d.GetInteger("Continuity", (int)ContinuityOrder.G2), 0, 3),
                ProjectForPosition = d.GetBool("ProjectForPosition", true),
                LockPositionRow = d.GetBool("LockPositionRow", false),
                ExplicitControl = d.GetBool("ExplicitControl", false),
                ExplicitUDegree = rawUDeg >= 1 ? System.Math.Clamp(rawUDeg, 1, 11) : null,
                ExplicitVDegree = rawVDeg >= 1 ? System.Math.Clamp(rawVDeg, 1, 11) : null,
                ExplicitUSpans = rawUSpans >= 1 ? System.Math.Clamp(rawUSpans, 1, 32) : null,
                ExplicitVSpans = rawVSpans >= 1 ? System.Math.Clamp(rawVSpans, 1, 32) : null,
                FairingWeight = ClampFinite(d.GetDouble("FairingWeight", 0.0), 0.0, 0.05, 0.0),
                Blending = d.GetBool("Blending", false),
                ExtraCvRows = System.Math.Clamp(d.GetInteger("ExtraCvRows", 0), 0, 16),
                BlendFactor = ClampFinite(d.GetDouble("BlendFactor", 0.0), -1.0, 1.0, 0.0),
                OppositeEdgeLock = System.Math.Clamp(d.GetInteger("OppositeEdgeLock", -1), -1, 3),
                AlignStartEndTogether = d.GetBool("AlignStartEndTogether", true),
                StartTangentScale = ClampFinite(d.GetDouble("StartTangentScale", 1.0), -50.0, 50.0, 1.0),
                EndTangentScale = ClampFinite(d.GetDouble("EndTangentScale", 1.0), -50.0, 50.0, 1.0),
                StartCurvatureScale = ClampFinite(d.GetDouble("StartCurvatureScale", 1.0), -50.0, 50.0, 1.0),
                EndCurvatureScale = ClampFinite(d.GetDouble("EndCurvatureScale", 1.0), -50.0, 50.0, 1.0),
                StartG3Scale = ClampFinite(d.GetDouble("StartG3Scale", 1.0), -50.0, 50.0, 1.0),
                EndG3Scale = ClampFinite(d.GetDouble("EndG3Scale", 1.0), -50.0, 50.0, 1.0),
                AutoScaleG2 = autoG2,
                AutoScaleG3 = autoG3,
                MakeNonRational = d.GetBool("MakeNonRational", false),
                ModifyMode = (AlignModifyMode)System.Math.Clamp(d.GetInteger("ModifyMode", (int)AlignModifyMode.InPlace), 0, 1),
                ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(d.GetInteger("ContinuityCheck", (int)AlignContinuityCheckType.ToolDefined), 0, 4)
            },
            ShowSymmetryPlane = d.GetBool("ShowSymmetryPlane", true),
            MirrorPreview = d.GetBool("MirrorPreview", true),
            ShowControlPolygon = d.GetBool("ShowControlPolygon", true),
            EnableProxyDisplay = d.GetBool("EnableProxyDisplay", false),
            ShowDeviationComb = d.GetBool("ShowDeviationComb", true),
            CombScale = ClampFinite(d.GetDouble("CombScale", 0.0), 0.0, 10.0, 0.0),
            G2Metric = (G2MetricMode)System.Math.Clamp(d.GetInteger("G2Metric", (int)G2MetricMode.AliasNormalized), 0, 1),
            DragUpdate = (DragUpdateMode)System.Math.Clamp(d.GetInteger("DragUpdate", (int)DragUpdateMode.WireframeOnDrag), 0, 2),
            DragSensitivity = ClampFinite(d.GetDouble("DragSensitivity", 0.0), 0.0, 100.0, 0.0),
            CreateHistory = d.GetBool("CreateHistory", true),
            UsesNativeHistory = d.GetBool("UsesNativeHistory", false),
            BaseSurfaceSnapshot = isCurve ? null : ReadSurfaceSnapshot(d),
            BaseCurveSnapshot = isCurve ? ReadCurveSnapshot(d) : null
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

    public static bool TryReadFromObject(RhinoObject? obj, out SymmetryAlignDefinition? definition)
    {
        definition = null;
        if (obj is null)
            return false;

        if (!obj.Attributes.UserDictionary.TryGetDictionary(DictionaryKey, out var subDict))
            return false;

        return TryFromDictionary(subDict, out definition);
    }

    private static void WritePlaneSpec(ArchivableDictionary d, SymmetryPlaneSpec plane)
    {
        d.Set("PlaneOrigin", new[] { plane.Origin.X, plane.Origin.Y, plane.Origin.Z });
        d.Set("PlaneNormal", new[] { plane.Normal.X, plane.Normal.Y, plane.Normal.Z });
        d.Set("PlaneXAxis", new[] { plane.XAxis.X, plane.XAxis.Y, plane.XAxis.Z });
        d.Set("PlaneYAxis", new[] { plane.YAxis.X, plane.YAxis.Y, plane.YAxis.Z });
    }

    private static SymmetryPlaneSpec ReadPlaneSpec(ArchivableDictionary d)
    {
        var fallback = SymmetryPlaneSpec.WorldXZ;
        Vec3 origin = ReadVec3(d, "PlaneOrigin", fallback.Origin);
        Vec3 normal = ReadVec3(d, "PlaneNormal", fallback.Normal);
        Vec3 xAxis = ReadVec3(d, "PlaneXAxis", fallback.XAxis);
        Vec3 yAxis = ReadVec3(d, "PlaneYAxis", fallback.YAxis);

        if (normal.Length <= 1e-9)
            return fallback;

        return new SymmetryPlaneSpec(origin, normal, xAxis, yAxis);
    }

    private static Vec3 ReadVec3(ArchivableDictionary d, string key, Vec3 fallback)
    {
        if (d.TryGetValue(key, out object? obj) && obj is double[] arr && arr.Length == 3 &&
            double.IsFinite(arr[0]) && double.IsFinite(arr[1]) && double.IsFinite(arr[2]))
        {
            return new Vec3(arr[0], arr[1], arr[2]);
        }

        return fallback;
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
        {
            double x = flatCps[i * 3];
            double y = flatCps[i * 3 + 1];
            double z = flatCps[i * 3 + 2];
            if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z))
                return null;
            cps[i] = new Vec3(x, y, z);
        }

        double[]? weights = null;
        if (d.GetBool("SnapHasWeights", false) &&
            d.TryGetValue("SnapWeights", out object? wObj) &&
            wObj is double[] wArr &&
            wArr.Length == count)
        {
            weights = new double[count];
            for (int i = 0; i < count; i++)
            {
                if (!double.IsFinite(wArr[i]) || wArr[i] <= 1e-12)
                    return null;
                weights[i] = wArr[i];
            }
        }

        return new BSplineCurveData
        {
            Degree = deg,
            ControlPoints = cps,
            Knots = (double[])knots.Clone(),
            Weights = weights
        };
    }

    private static double ClampFinite(double value, double min, double max, double fallback) =>
        double.IsFinite(value) ? System.Math.Clamp(value, min, max) : System.Math.Clamp(fallback, min, max);
}
