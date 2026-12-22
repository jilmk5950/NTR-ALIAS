using System;
using System.Collections.Generic;
using System.Globalization;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.SymmetricModeling;
using Rhino.Collections;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Persistent model of a Symmetric Modeling constraint (open NURBS Curve or single-face Surface)
/// serialized into <see cref="ObjectAttributes.UserDictionary"/> for bidirectional live CV mirroring
/// (<see cref="SymmetricModelingHistoryHandler"/>) and Query Edit (<c>FreeformSymmetricModelingEdit</c>).
/// </summary>
public sealed class SymmetricModelingDefinition
{
    public const string DictionaryKey = "FreeformSymmetricModeling.Definition.v1";
    public const int HistoryVersion = 1;

    /// <summary>True for a NURBS curve; false for a single-face NURBS surface / Brep.</summary>
    public bool IsCurve { get; set; }

    /// <summary>Runtime ObjectId of the committed RhinoObject that owns this symmetry constraint.</summary>
    public Guid OwnerObjectId { get; set; } = Guid.Empty;

    /// <summary>Face index for single-face Brep surfaces (default 0).</summary>
    public int FaceIndex { get; set; } = 0;

    /// <summary>Optional document planar surface/Brep ObjectId when <see cref="SymmetricPlaneMode.PickedPlane"/> is active.</summary>
    public Guid PlaneObjectId { get; set; } = Guid.Empty;

    /// <summary>Optional face index on <see cref="PlaneObjectId"/>.</summary>
    public int PlaneFaceIndex { get; set; } = 0;

    /// <summary>Core mathematical Symmetric Modeling parameters.</summary>
    public SymmetricModelingParameters Parameters { get; set; } = new();

    /// <summary>Resolved surface symmetry parameter direction (U or V).</summary>
    public SymmetryAxisDirection ResolvedAxis { get; set; } = SymmetryAxisDirection.U;

    /// <summary>Last committed symmetric surface snapshot for bidirectional CV diffing and rigid-move detection.</summary>
    public BSplineSurfaceData? LastCommittedSurfaceSnapshot { get; set; }

    /// <summary>Last committed symmetric curve snapshot for bidirectional CV diffing and rigid-move detection.</summary>
    public BSplineCurveData? LastCommittedCurveSnapshot { get; set; }

    /// <summary>Quantized CV/weight fingerprint of the last committed symmetric geometry.</summary>
    public long LastCommittedGeometryHash { get; set; }

    // Display & History options
    public bool CreateHistory { get; set; } = true;
    public bool ShowSymmetryPlane { get; set; } = true;
    public bool ShowControlHull { get; set; } = true;
    public bool ShowOriginalGhost { get; set; } = true;

    public bool ReferencesAnyParent(IReadOnlyCollection<Guid> objectIds)
    {
        if (objectIds.Count == 0)
            return false;

        return Parameters.PlaneMode == SymmetricPlaneMode.PickedPlane &&
               PlaneObjectId != Guid.Empty &&
               PlaneObjectId != OwnerObjectId &&
               objectIds.Contains(PlaneObjectId);
    }

    public IReadOnlyList<Guid> CollectParentIds()
    {
        if (Parameters.PlaneMode == SymmetricPlaneMode.PickedPlane &&
            PlaneObjectId != Guid.Empty &&
            PlaneObjectId != OwnerObjectId)
        {
            return new[] { PlaneObjectId };
        }

        return Array.Empty<Guid>();
    }

    public SymmetricModelingDefinition Clone() => new()
    {
        IsCurve = IsCurve,
        OwnerObjectId = OwnerObjectId,
        FaceIndex = FaceIndex,
        PlaneObjectId = PlaneObjectId,
        PlaneFaceIndex = PlaneFaceIndex,
        Parameters = Parameters with { },
        ResolvedAxis = ResolvedAxis,
        LastCommittedSurfaceSnapshot = AlignDefinition.CloneSurfaceData(LastCommittedSurfaceSnapshot),
        LastCommittedCurveSnapshot = CurveAlignDefinition.CloneCurveData(LastCommittedCurveSnapshot),
        LastCommittedGeometryHash = LastCommittedGeometryHash,
        CreateHistory = CreateHistory,
        ShowSymmetryPlane = ShowSymmetryPlane,
        ShowControlHull = ShowControlHull,
        ShowOriginalGhost = ShowOriginalGhost
    };

    public ArchivableDictionary ToDictionary()
    {
        var d = new ArchivableDictionary(HistoryVersion, DictionaryKey);

        d.Set("IsCurve", IsCurve);
        d.Set("OwnerObjectId", OwnerObjectId);
        d.Set("FaceIndex", FaceIndex);
        d.Set("PlaneObjectId", PlaneObjectId);
        d.Set("PlaneFaceIndex", PlaneFaceIndex);
        d.Set("ResolvedAxis", (int)ResolvedAxis);
        d.Set("LastCommittedGeometryHash", LastCommittedGeometryHash.ToString(CultureInfo.InvariantCulture));

        var p = Parameters;
        d.Set("PlaneMode", (int)p.PlaneMode);
        WritePlaneSpec(d, p.CustomPlane);
        d.Set("HasAxisPoints", p.HasAxisPoints);
        d.Set("AxisPoint1", new[] { p.AxisPoint1.X, p.AxisPoint1.Y, p.AxisPoint1.Z });
        d.Set("AxisPoint2", new[] { p.AxisPoint2.X, p.AxisPoint2.Y, p.AxisPoint2.Z });
        d.Set("SurfaceAxis", (int)p.SurfaceAxis);
        d.Set("MasterSide", (int)p.MasterSide);
        d.Set("PlaneFollowsObject", p.PlaneFollowsObject);

        d.Set("CreateHistory", CreateHistory);
        d.Set("ShowSymmetryPlane", ShowSymmetryPlane);
        d.Set("ShowControlHull", ShowControlHull);
        d.Set("ShowOriginalGhost", ShowOriginalGhost);

        if (IsCurve)
            WriteCurveSnapshot(d, LastCommittedCurveSnapshot);
        else
            WriteSurfaceSnapshot(d, LastCommittedSurfaceSnapshot);

        return d;
    }

    public static bool TryFromDictionary(ArchivableDictionary? d, out SymmetricModelingDefinition? definition)
    {
        definition = null;
        if (d is null || !d.ContainsKey("IsCurve") || !d.ContainsKey("PlaneMode"))
            return false;

        long geomHash = 0;
        if (d.TryGetString("LastCommittedGeometryHash", out string? hashStr) &&
            long.TryParse(hashStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out long parsedHash))
        {
            geomHash = parsedHash;
        }

        bool isCurve = d.GetBool("IsCurve", false);
        var planeMode = (SymmetricPlaneMode)System.Math.Clamp(d.GetInteger("PlaneMode", (int)SymmetricPlaneMode.WorldXZ), 0, 6);
        var surfaceAxis = (SymmetryAxisDirection)System.Math.Clamp(d.GetInteger("SurfaceAxis", (int)SymmetryAxisDirection.Auto), 0, 2);
        var resolvedAxis = (SymmetryAxisDirection)System.Math.Clamp(d.GetInteger("ResolvedAxis", (int)SymmetryAxisDirection.U), 1, 2);
        var masterSide = (SymmetryMasterSide)System.Math.Clamp(d.GetInteger("MasterSide", (int)SymmetryMasterSide.Start), 0, 1);

        definition = new SymmetricModelingDefinition
        {
            IsCurve = isCurve,
            OwnerObjectId = d.GetGuid("OwnerObjectId", Guid.Empty),
            FaceIndex = System.Math.Max(0, d.GetInteger("FaceIndex", 0)),
            PlaneObjectId = d.GetGuid("PlaneObjectId", Guid.Empty),
            PlaneFaceIndex = System.Math.Max(0, d.GetInteger("PlaneFaceIndex", 0)),
            ResolvedAxis = resolvedAxis,
            LastCommittedGeometryHash = geomHash,
            Parameters = new SymmetricModelingParameters
            {
                PlaneMode = planeMode,
                CustomPlane = ReadPlaneSpec(d),
                HasAxisPoints = d.GetBool("HasAxisPoints", false),
                AxisPoint1 = ReadVec3(d, "AxisPoint1", Vec3.Zero),
                AxisPoint2 = ReadVec3(d, "AxisPoint2", Vec3.XAxis),
                SurfaceAxis = surfaceAxis,
                MasterSide = masterSide,
                PlaneFollowsObject = d.GetBool("PlaneFollowsObject", true)
            },
            CreateHistory = d.GetBool("CreateHistory", true),
            ShowSymmetryPlane = d.GetBool("ShowSymmetryPlane", true),
            ShowControlHull = d.GetBool("ShowControlHull", true),
            ShowOriginalGhost = d.GetBool("ShowOriginalGhost", true),
            LastCommittedSurfaceSnapshot = isCurve ? null : ReadSurfaceSnapshot(d),
            LastCommittedCurveSnapshot = isCurve ? ReadCurveSnapshot(d) : null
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

    public static bool TryReadFromObject(RhinoObject? obj, out SymmetricModelingDefinition? definition)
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
            d.Set("HasSnapSrf", false);
            return;
        }

        d.Set("HasSnapSrf", true);
        d.Set("SnapUDeg", srf.UDegree);
        d.Set("SnapVDeg", srf.VDegree);
        d.Set("SnapUCount", srf.UCount);
        d.Set("SnapVCount", srf.VCount);
        d.Set("SnapUKnots", srf.UKnots);
        d.Set("SnapVKnots", srf.VKnots);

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
        d.Set("SnapCps", xyz);

        if (srf.Weights is not null)
        {
            var w = new double[total];
            int wIdx = 0;
            for (int i = 0; i < srf.UCount; i++)
                for (int j = 0; j < srf.VCount; j++)
                    w[wIdx++] = srf.Weights[i, j];
            d.Set("SnapWeights", w);
        }
    }

    private static BSplineSurfaceData? ReadSurfaceSnapshot(ArchivableDictionary d)
    {
        if (!d.GetBool("HasSnapSrf", false))
            return null;

        int uDeg = d.GetInteger("SnapUDeg", 0);
        int vDeg = d.GetInteger("SnapVDeg", 0);
        int uCount = d.GetInteger("SnapUCount", 0);
        int vCount = d.GetInteger("SnapVCount", 0);
        if (uDeg < 1 || vDeg < 1 || uCount <= uDeg || vCount <= vDeg)
            return null;

        if (!d.TryGetValue("SnapUKnots", out object? uKnotsObj) || uKnotsObj is not double[] uKnots)
            return null;
        if (!d.TryGetValue("SnapVKnots", out object? vKnotsObj) || vKnotsObj is not double[] vKnots)
            return null;
        if (!d.TryGetValue("SnapCps", out object? cpsObj) || cpsObj is not double[] xyz)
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
        if (d.TryGetValue("SnapWeights", out object? wObj) && wObj is double[] wFlat && wFlat.Length == total)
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
            d.Set("HasSnapCrv", false);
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

        d.Set("HasSnapCrv", true);
        d.Set("SnapCrvDeg", crv.Degree);
        d.Set("SnapCrvCount", n);
        d.Set("SnapCrvKnots", crv.Knots);
        d.Set("SnapCrvCps", flatCps);
        d.Set("SnapCrvHasWeights", crv.Weights is not null);
        if (crv.Weights is not null)
            d.Set("SnapCrvWeights", crv.Weights);
    }

    private static BSplineCurveData? ReadCurveSnapshot(ArchivableDictionary d)
    {
        if (!d.GetBool("HasSnapCrv", false))
            return null;

        int deg = d.GetInteger("SnapCrvDeg", 0);
        int count = d.GetInteger("SnapCrvCount", 0);
        if (deg < 1 || count < deg + 1)
            return null;

        if (!d.TryGetValue("SnapCrvKnots", out object? knotsObj) || knotsObj is not double[] knots ||
            !d.TryGetValue("SnapCrvCps", out object? cpsObj) || cpsObj is not double[] flatCps)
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
        if (d.GetBool("SnapCrvHasWeights", false) &&
            d.TryGetValue("SnapCrvWeights", out object? wObj) &&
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
}
