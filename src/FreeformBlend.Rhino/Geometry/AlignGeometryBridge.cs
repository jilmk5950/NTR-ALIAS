using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Owned Rhino and pure-Core snapshot of the input (slave) surface selected for Align.
/// Original document geometry is never mutated during interactive preview.
/// </summary>
public sealed class AlignInputSurfaceInfo : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required int EdgeIndex { get; init; }
    public required int FaceIndex { get; init; }
    public required SurfaceBoundarySide BoundarySide { get; init; }
    public required bool IsTrimmedFace { get; init; }
    public required Brep SourceBrep { get; init; }
    public required NurbsSurface UnderlyingNurbs { get; init; }
    public required BSplineSurfaceData CoreSurface { get; init; }
    public required Curve InputEdgeCurve { get; init; }
    public required Point3d[,] OriginalControlPoints { get; init; }

    public void Dispose()
    {
        SourceBrep.Dispose();
        UnderlyingNurbs.Dispose();
        InputEdgeCurve.Dispose();
    }
}

/// <summary>
/// Identifies a master target defined by an isoparametric curve on a surface or Brep face.
/// </summary>
/// <param name="SurfaceObjectId">Document object ID of the master surface or Brep.</param>
/// <param name="FaceIndex">Face index on the Brep (0 for single surfaces).</param>
/// <param name="IsoDirection">0 = U-isoparm at constant V; 1 = V-isoparm at constant U (matches Rhino Surface.IsoCurve).</param>
/// <param name="NormalizedConstantParam">Normalized parameter in [0, 1] along the constant axis.</param>
/// <param name="ReverseDirection">Optional explicit direction reversal along the isoparm.</param>
public readonly record struct AlignMasterIsoparmSpec(
    Guid SurfaceObjectId,
    int FaceIndex,
    int IsoDirection,
    double NormalizedConstantParam,
    bool ReverseDirection = false);

/// <summary>
/// Unified specification for an Align master target: single BrepEdge, chained edges/curves,
/// Curve-on-Surface, standalone Curve, or surface Isoparm.
/// </summary>
public sealed class AlignMasterSpec
{
    public IReadOnlyList<BoundarySegmentRef> Segments { get; init; } = Array.Empty<BoundarySegmentRef>();
    public AlignMasterIsoparmSpec? Isoparm { get; init; }
    public bool IsIsoparm => Isoparm.HasValue;

    public IReadOnlyList<Guid> GetParentObjectIds()
    {
        var ids = new List<Guid>();
        if (Isoparm.HasValue)
        {
            if (Isoparm.Value.SurfaceObjectId != Guid.Empty)
                ids.Add(Isoparm.Value.SurfaceObjectId);
            return ids;
        }

        foreach (var seg in Segments)
        {
            if (seg.ObjectId != Guid.Empty && !ids.Contains(seg.ObjectId))
                ids.Add(seg.ObjectId);
            if (seg.SupportObjectId != Guid.Empty && !ids.Contains(seg.SupportObjectId))
                ids.Add(seg.SupportObjectId);
        }
        return ids;
    }

    public static AlignMasterSpec FromObjRef(ObjRef masterRef)
    {
        ArgumentNullException.ThrowIfNull(masterRef);
        return new AlignMasterSpec { Segments = new[] { BuildSegmentRef(masterRef) } };
    }

    public static AlignMasterSpec FromObjRefs(IReadOnlyList<ObjRef> masterRefs)
    {
        ArgumentNullException.ThrowIfNull(masterRefs);
        var list = new List<BoundarySegmentRef>(masterRefs.Count);
        foreach (var r in masterRefs)
        {
            if (r is not null)
                list.Add(BuildSegmentRef(r));
        }
        return new AlignMasterSpec { Segments = list };
    }

    public static AlignMasterSpec FromSegments(IReadOnlyList<BoundarySegmentRef> segments)
    {
        ArgumentNullException.ThrowIfNull(segments);
        return new AlignMasterSpec { Segments = new List<BoundarySegmentRef>(segments) };
    }

    public static AlignMasterSpec FromIsoparm(
        Guid surfaceObjectId,
        int faceIndex,
        int isoDirection,
        double normalizedConstantParam,
        bool reverseDirection = false)
    {
        return new AlignMasterSpec
        {
            Isoparm = new AlignMasterIsoparmSpec(
                surfaceObjectId,
                faceIndex,
                isoDirection == 1 ? 1 : 0,
                System.Math.Clamp(normalizedConstantParam, 0.0, 1.0),
                reverseDirection)
        };
    }

    private static BoundarySegmentRef BuildSegmentRef(ObjRef objRef)
    {
        Guid objId = objRef.ObjectId;
        var edge = objRef.Edge();
        if (edge is not null)
        {
            var face = objRef.Face();
            int[] adj = edge.AdjacentFaces();
            // Leave faceIdx = -1 on shared polysurface edges when no explicit face was picked,
            // so ResolveBestMasterFaceIndex selects the face oriented toward the Input surface.
            int faceIdx = face?.FaceIndex ?? (adj.Length == 1 ? adj[0] : -1);
            return new BoundarySegmentRef(objId, edge.EdgeIndex, faceIdx);
        }

        var trim = objRef.Trim();
        if (trim?.Edge is not null)
        {
            int faceIdx = trim.Face?.FaceIndex ?? -1;
            return new BoundarySegmentRef(objId, trim.Edge.EdgeIndex, faceIdx);
        }

        return new BoundarySegmentRef(objId, -1, -1);
    }
}

/// <summary>
/// Resolved master boundary ready for Core AlignSolver evaluation and Partial viewport manipulation.
/// </summary>
public sealed class AlignMasterContext : IDisposable
{
    public required AlignMasterBoundary MasterBoundary { get; init; }
    public required Curve FullMasterCurve { get; init; }
    public required bool AutoFlippedDirection { get; init; }
    public required bool AutoFlippedNormal { get; init; }
    public required double SuggestedPartialStart { get; init; }
    public required double SuggestedPartialEnd { get; init; }
    public required bool HasSurface { get; init; }

    /// <summary>
    /// True when <see cref="MasterBoundary"/> samples are parameterized by normalized arc length
    /// (multi-edge chains, trimmed edges, COS, free curves); false when parameterized by surface domain
    /// (untrimmed exact iso edges and surface isoparms).
    /// </summary>
    public bool UseArcLengthPartial { get; init; }

    public bool SupportsExactRegimeA => MasterBoundary.UntrimmedStrip is not null;

    public void Dispose()
    {
        FullMasterCurve.Dispose();
    }
}

/// <summary>
/// Bidirectional RhinoCommon 9 &lt;-&gt; FreeformBlend.Core geometry bridge for Alias-style Align:
/// - Rational &amp; non-rational NurbsSurface conversion (openNURBS n+p-1 &lt;-&gt; NURBS Book n+p+1 knots, ClampEnd).
/// - Natural input edge validation &amp; canonical extraction.
/// - Master boundary sampling (untrimmed iso exact strip, trimmed BrepEdge, edge chain, free curve, isoparm).
/// - Trim-preserving Brep write-back via BrepFace.ChangeSurface + RebuildEdges.
/// </summary>
public static class AlignGeometryBridge
{
    /// <summary>
    /// Converts a Rhino <see cref="NurbsSurface"/> (rational or non-rational, uniform or non-uniform,
    /// open or periodic) into a clamped pure-Core <see cref="BSplineSurfaceData"/> with full (n + p + 1) knot vectors.
    /// </summary>
    public static BSplineSurfaceData ToCoreSurface(NurbsSurface surface)
    {
        ArgumentNullException.ThrowIfNull(surface);

        using var work = EnsureClampedDuplicate(surface);

        int uDeg = work.Degree(0);
        int vDeg = work.Degree(1);
        int uCount = work.Points.CountU;
        int vCount = work.Points.CountV;

        // Convert openNURBS knot vector (n + p - 1) to full NURBS Book clamped vector (n + p + 1).
        var uKnots = ToFullClampedKnots(work.KnotsU, uCount, uDeg);
        var vKnots = ToFullClampedKnots(work.KnotsV, vCount, vDeg);

        bool isRational = work.IsRational;
        var cps = new Vec3[uCount, vCount];
        double[,]? weights = isRational ? new double[uCount, vCount] : null;

        for (int i = 0; i < uCount; i++)
        {
            for (int j = 0; j < vCount; j++)
            {
                if (!work.Points.GetPoint(i, j, out Point3d pt))
                {
                    var cp = work.Points.GetControlPoint(i, j);
                    pt = cp.Location;
                }
                cps[i, j] = new Vec3(pt.X, pt.Y, pt.Z);

                if (weights is not null)
                {
                    double w = work.Points.GetWeight(i, j);
                    weights[i, j] = w > 1e-12 ? w : 1.0;
                }
            }
        }

        return new BSplineSurfaceData
        {
            UDegree = uDeg,
            VDegree = vDeg,
            UKnots = uKnots,
            VKnots = vKnots,
            ControlPoints = cps,
            Weights = weights
        };
    }

    /// <summary>
    /// Converts a pure-Core <see cref="BSplineSurfaceData"/> (rational or non-rational) back into a Rhino
    /// <see cref="NurbsSurface"/>, mapping full (n + p + 1) knots to openNURBS (n + p - 1) and preserving rational weights.
    /// </summary>
    public static NurbsSurface ToRhinoNurbsSurface(BSplineSurfaceData data)
    {
        ArgumentNullException.ThrowIfNull(data);

        bool isRational = data.IsRational && data.Weights is not null;
        int uOrder = data.UDegree + 1;
        int vOrder = data.VDegree + 1;

        var surface = NurbsSurface.Create(
            dimension: 3,
            isRational: isRational,
            order0: uOrder,
            order1: vOrder,
            controlPointCount0: data.UCount,
            controlPointCount1: data.VCount);

        if (surface is null)
            throw new InvalidOperationException("Failed to allocate Rhino NurbsSurface.");

        // openNURBS omits the first and last superfluous knots from the standard (n + p + 1) vector.
        for (int i = 0; i < surface.KnotsU.Count; i++)
            surface.KnotsU[i] = data.UKnots[i + 1];

        for (int j = 0; j < surface.KnotsV.Count; j++)
            surface.KnotsV[j] = data.VKnots[j + 1];

        var weights = data.Weights;
        for (int i = 0; i < data.UCount; i++)
        {
            for (int j = 0; j < data.VCount; j++)
            {
                Vec3 cp = data.ControlPoints[i, j];
                if (isRational && weights is not null)
                {
                    double w = weights[i, j] > 1e-12 ? weights[i, j] : 1.0;
                    // Euclidean (x, y, z) + weight overload multiplies to homogeneous coordinates internally.
                    surface.Points.SetPoint(i, j, cp.X, cp.Y, cp.Z, w);
                }
                else
                {
                    surface.Points.SetControlPoint(i, j, new ControlPoint(cp.X, cp.Y, cp.Z));
                }
            }
        }

        return surface;
    }

    /// <summary>
    /// Extracts a 2D Euclidean Point3d control-point grid for viewport CV hull rendering.
    /// </summary>
    public static Point3d[,] ExtractControlPointGrid(BSplineSurfaceData data)
    {
        ArgumentNullException.ThrowIfNull(data);
        var grid = new Point3d[data.UCount, data.VCount];
        for (int i = 0; i < data.UCount; i++)
        {
            for (int j = 0; j < data.VCount; j++)
            {
                Vec3 cp = data.ControlPoints[i, j];
                grid[i, j] = new Point3d(cp.X, cp.Y, cp.Z);
            }
        }
        return grid;
    }

    /// <summary>
    /// Validates and resolves an input edge pick (<see cref="ObjRef"/>) into an owned <see cref="AlignInputSurfaceInfo"/>.
    /// Rejects polysurfaces, trimmed diagonal edges (IsoStatus.None), partial iso-edges, and singular pole edges.
    /// </summary>
    public static bool TryResolveInputEdge(
        RhinoDoc doc,
        ObjRef inputRef,
        out AlignInputSurfaceInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (doc is null || inputRef is null)
        {
            error = "Invalid document or input selection.";
            return false;
        }

        var edge = inputRef.Edge();
        var trim = inputRef.Trim();
        int edgeIdx = edge?.EdgeIndex ?? trim?.Edge?.EdgeIndex ?? -1;
        if (edgeIdx < 0)
        {
            error = "Please select a natural boundary edge of a surface to align.";
            return false;
        }

        int faceIdx = inputRef.Face()?.FaceIndex
            ?? trim?.Face?.FaceIndex
            ?? (edge?.AdjacentFaces() is { Length: > 0 } adj ? adj[0] : 0);

        return TryResolveInputEdge(doc, inputRef.ObjectId, edgeIdx, faceIdx, out info, out error);
    }

    /// <summary>
    /// Validates and resolves an input edge by document object ID, edge index, and face index.
    /// </summary>
    public static bool TryResolveInputEdge(
        RhinoDoc doc,
        Guid objectId,
        int edgeIndex,
        int faceIndex,
        out AlignInputSurfaceInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        var rhObj = doc?.Objects.FindId(objectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Input surface object could not be found in the document.";
            return false;
        }

        if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? rawBrep, out bool ownsRawBrep) || rawBrep is null)
        {
            error = "Input object must be a surface or single-face Brep.";
            return false;
        }

        Brep? clonedBrep = null;
        NurbsSurface? nurbs = null;
        Curve? edgeCurve = null;

        try
        {
            if (rawBrep.Faces.Count != 1)
            {
                error = "Input must be a single-face surface or Brep. Extract the face first if it belongs to a polysurface.";
                return false;
            }

            if (edgeIndex < 0 || edgeIndex >= rawBrep.Edges.Count)
            {
                error = $"Input edge index {edgeIndex} is out of range.";
                return false;
            }

            BrepEdge edge = rawBrep.Edges[edgeIndex];
            BrepTrim? trim = RhinoEdgeSampler.ResolveTrim(rawBrep, edge, faceIndex);
            if (trim?.Face is null)
            {
                error = "Could not resolve the surface trim for the selected input edge.";
                return false;
            }

            if (!TryMapIsoStatusToBoundarySide(trim.IsoStatus, out SurfaceBoundarySide side, out int rhinoSingularitySide))
            {
                error = "Input edge is a trimmed curve rather than a natural isoparametric boundary. Align requires an untrimmed natural surface edge.";
                return false;
            }

            BrepFace face = trim.Face;
            Surface underlying = face.UnderlyingSurface();
            if (!IsFullBoundaryIsoTrim(trim, underlying, side))
            {
                error = "Input edge covers only part of the underlying surface boundary (trimmed iso-edge). Shrink or untrim the surface before aligning.";
                return false;
            }

            nurbs = underlying.ToNurbsSurface();
            if (nurbs is null)
            {
                error = "Failed to convert input surface to a NURBS surface.";
                return false;
            }

            if (nurbs.IsSingular(rhinoSingularitySide))
            {
                error = "Input edge is a collapsed singular pole edge and cannot be aligned.";
                return false;
            }

            // Clamp periodic/unclamped ends so Core and Rhino preview share identical parameterization.
            if (!nurbs.KnotsU.ClampedAtStart || !nurbs.KnotsU.ClampedAtEnd ||
                !nurbs.KnotsV.ClampedAtStart || !nurbs.KnotsV.ClampedAtEnd)
            {
                var clamped = EnsureClampedDuplicate(nurbs);
                nurbs.Dispose();
                nurbs = clamped;
            }

            edgeCurve = ExtractCanonicalOrientedEdgeCurve(nurbs, side);
            if (edgeCurve is null || edgeCurve.GetLength() <= 1e-7)
            {
                error = "Input edge has zero length and cannot be aligned.";
                return false;
            }

            clonedBrep = rawBrep.DuplicateBrep();
            if (clonedBrep is null)
            {
                error = "Failed to snapshot input Brep.";
                return false;
            }

            var coreSurf = ToCoreSurface(nurbs);
            var origCps = ExtractControlPointGrid(coreSurf);

            info = new AlignInputSurfaceInfo
            {
                ObjectId = objectId,
                EdgeIndex = edgeIndex,
                FaceIndex = face.FaceIndex,
                BoundarySide = side,
                IsTrimmedFace = !face.IsSurface,
                SourceBrep = clonedBrep,
                UnderlyingNurbs = nurbs,
                CoreSurface = coreSurf,
                InputEdgeCurve = edgeCurve,
                OriginalControlPoints = origCps
            };

            // Ownership transferred to AlignInputSurfaceInfo.
            clonedBrep = null;
            nurbs = null;
            edgeCurve = null;
            return true;
        }
        finally
        {
            clonedBrep?.Dispose();
            nurbs?.Dispose();
            edgeCurve?.Dispose();
            if (ownsRawBrep)
                rawBrep.Dispose();
        }
    }

    /// <summary>
    /// Reconstructs an <see cref="AlignInputSurfaceInfo"/> from a persisted base-surface Core snapshot
    /// (used by AlignEdit and AlignHistoryHandler replay when the Master target changes).
    /// </summary>
    public static bool TryResolveInputFromSnapshot(
        RhinoDoc doc,
        Guid objectId,
        SurfaceBoundarySide side,
        BSplineSurfaceData baseCoreSnapshot,
        Brep? baseBrepSnapshot,
        out AlignInputSurfaceInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (baseCoreSnapshot is null)
        {
            error = "Base surface snapshot is null.";
            return false;
        }

        NurbsSurface? nurbs = null;
        Curve? edgeCurve = null;
        Brep? sourceBrep = null;
        bool isTrimmed = false;

        try
        {
            nurbs = ToRhinoNurbsSurface(baseCoreSnapshot);
            edgeCurve = ExtractCanonicalOrientedEdgeCurve(nurbs, side);
            if (edgeCurve is null || edgeCurve.GetLength() <= 1e-7)
            {
                error = "Snapshot boundary edge has zero length.";
                return false;
            }

            if (baseBrepSnapshot is not null && baseBrepSnapshot.Faces.Count == 1)
            {
                sourceBrep = baseBrepSnapshot.DuplicateBrep();
                isTrimmed = !sourceBrep.Faces[0].IsSurface;
            }
            else if (doc is not null && objectId != Guid.Empty)
            {
                var rhObj = doc.Objects.FindId(objectId);
                if (rhObj is not null && !rhObj.IsDeleted &&
                    RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? docBrep, out bool ownsDocBrep) &&
                    docBrep is not null)
                {
                    try
                    {
                        if (docBrep.Faces.Count == 1 && !docBrep.Faces[0].IsSurface)
                        {
                            sourceBrep = docBrep.DuplicateBrep();
                            isTrimmed = true;
                        }
                    }
                    finally
                    {
                        if (ownsDocBrep)
                            docBrep.Dispose();
                    }
                }
            }

            sourceBrep ??= nurbs.ToBrep() ?? throw new InvalidOperationException("Failed to create Brep from snapshot.");

            info = new AlignInputSurfaceInfo
            {
                ObjectId = objectId,
                EdgeIndex = -1,
                FaceIndex = 0,
                BoundarySide = side,
                IsTrimmedFace = isTrimmed,
                SourceBrep = sourceBrep,
                UnderlyingNurbs = nurbs,
                CoreSurface = baseCoreSnapshot,
                InputEdgeCurve = edgeCurve,
                OriginalControlPoints = ExtractControlPointGrid(baseCoreSnapshot)
            };

            sourceBrep = null;
            nurbs = null;
            edgeCurve = null;
            return true;
        }
        catch (Exception ex)
        {
            error = $"Failed to initialize Align input from snapshot: {ex.Message}";
            return false;
        }
        finally
        {
            sourceBrep?.Dispose();
            nurbs?.Dispose();
            edgeCurve?.Dispose();
        }
    }

    /// <summary>
    /// Samples any <see cref="AlignMasterSpec"/> (single BrepEdge, chained edges, COS, free curve, or surface isoparm)
    /// into an <see cref="AlignMasterContext"/> automatically oriented to <paramref name="inputInfo"/>,
    /// with exact <see cref="UntrimmedIsoStrip"/> when available and closest-point initial Partial bounds.
    /// </summary>
    public static bool TryBuildMasterContext(
        RhinoDoc doc,
        AlignMasterSpec masterSpec,
        AlignInputSurfaceInfo inputInfo,
        out AlignMasterContext? masterContext,
        out string error,
        int sampleCount = 65)
    {
        masterContext = null;
        error = string.Empty;

        if (doc is null || masterSpec is null || inputInfo is null)
        {
            error = "Invalid document, master specification, or input surface info.";
            return false;
        }

        sampleCount = System.Math.Max(17, sampleCount);

        // Compute Input interior reference point and mean surface normal for automatic orientation disambiguation.
        ComputeInputReferenceFrame(inputInfo, out Point3d inputInteriorMid, out Vector3d inputOutwardApproach, out Vector3d inputMeanNormal);

        try
        {
            if (masterSpec.IsIsoparm)
            {
                return TryBuildIsoparmMasterContext(
                    doc, masterSpec.Isoparm!.Value, inputInfo,
                    inputOutwardApproach, inputMeanNormal, sampleCount,
                    out masterContext, out error);
            }

            if (masterSpec.Segments is null || masterSpec.Segments.Count == 0)
            {
                error = "Master selection is empty.";
                return false;
            }

            if (masterSpec.Segments.Count == 1)
            {
                return TryBuildSingleSegmentMasterContext(
                    doc, masterSpec.Segments[0], inputInfo,
                    inputInteriorMid, inputMeanNormal, sampleCount,
                    out masterContext, out error);
            }

            return TryBuildChainMasterContext(
                doc, masterSpec.Segments, inputInfo,
                inputInteriorMid, inputMeanNormal, sampleCount,
                out masterContext, out error);
        }
        catch (Exception ex)
        {
            error = $"Failed to sample master geometry: {ex.Message}";
            return false;
        }
    }

    /// <summary>
    /// Writes a solved Core surface back to a Rhino <see cref="Brep"/>.
    /// Preserves trim loops for trimmed faces via <see cref="BrepFace.ChangeSurface"/> + <see cref="Brep.RebuildEdges"/>,
    /// falling back to an untrimmed Brep with a clear warning if the trimmed result becomes invalid.
    /// </summary>
    public static Brep BuildAlignedBrep(
        BSplineSurfaceData solvedCore,
        AlignInputSurfaceInfo inputInfo,
        double tolerance,
        out string? trimWarning)
    {
        ArgumentNullException.ThrowIfNull(solvedCore);
        ArgumentNullException.ThrowIfNull(inputInfo);

        trimWarning = null;
        double tol = System.Math.Max(tolerance, 1e-6);

        using var alignedNurbs = ToRhinoNurbsSurface(solvedCore);

        if (!inputInfo.IsTrimmedFace)
        {
            return alignedNurbs.ToBrep()
                ?? throw new InvalidOperationException("Failed to build Brep from aligned NURBS surface.");
        }

        // Trimmed face: clone original Brep, swap underlying surface, rebuild 3D edge curves from UV trims.
        Brep? trimmedBrep = inputInfo.SourceBrep.DuplicateBrep();
        if (trimmedBrep is not null && inputInfo.FaceIndex >= 0 && inputInfo.FaceIndex < trimmedBrep.Faces.Count)
        {
            try
            {
                int newSrfIndex = trimmedBrep.AddSurface(alignedNurbs);
                if (newSrfIndex >= 0 && trimmedBrep.Faces[inputInfo.FaceIndex].ChangeSurface(newSrfIndex))
                {
                    trimmedBrep.Faces[inputInfo.FaceIndex].RebuildEdges(tol, rebuildSharedEdges: true, rebuildVertices: true);
                    trimmedBrep.SetTolerancesBoxesAndFlags();
                    trimmedBrep.Compact();

                    if (trimmedBrep.IsValid)
                        return trimmedBrep;
                }
            }
            catch
            {
                // Fall through to untrimmed fallback below.
            }

            trimmedBrep.Dispose();
        }

        trimWarning = "Could not preserve trims on the aligned face within tolerance; output was converted to an untrimmed surface.";
        return alignedNurbs.ToBrep()
            ?? throw new InvalidOperationException("Failed to build fallback untrimmed Brep from aligned NURBS surface.");
    }

    // -------------------------------------------------------------------------
    // Master Sampling Implementations
    // -------------------------------------------------------------------------

    private static bool TryBuildSingleSegmentMasterContext(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        AlignInputSurfaceInfo inputInfo,
        Point3d inputInteriorMid,
        Vector3d inputMeanNormal,
        int sampleCount,
        out AlignMasterContext? masterContext,
        out string error)
    {
        masterContext = null;
        error = string.Empty;

        var rhObj = doc.Objects.FindId(seg.ObjectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Master target object could not be found in the document.";
            return false;
        }

        // Resolve face index for interior shared edges on polysurfaces toward Input.
        int resolvedFaceIdx = ResolveBestMasterFaceIndex(rhObj.Geometry, seg, inputInteriorMid);

        // Determine automatic along-edge direction alignment against Input canonical edge curve.
        bool autoFlipDir = false;
        using (Curve? probeCurve = ExtractSegmentCurve(rhObj.Geometry, seg.EdgeIndex))
        {
            if (probeCurve is null || probeCurve.GetLength() <= 1e-7)
            {
                error = "Master edge or curve has zero length.";
                return false;
            }
            autoFlipDir = RhinoEdgeSampler.ShouldAutoFlipCurves(inputInfo.InputEdgeCurve, probeCurve);
        }

        using var ctx = RhinoEdgeSampler.SampleContextFromDoc(
            doc,
            seg.ObjectId,
            seg.EdgeIndex,
            resolvedFaceIdx,
            rangeStart: 0.0,
            rangeEnd: 1.0,
            flipDirection: autoFlipDir,
            sampleCount: sampleCount,
            parameterOffset: 0.0,
            flipTangent: false,
            supportObjectId: seg.SupportObjectId,
            supportFaceIndex: seg.SupportFaceIndex,
            oppositeMidPoint: inputInteriorMid);

        Curve? fullCurve = ctx.FullContactCurve?.DuplicateCurve() ?? ExtractSegmentCurve(rhObj.Geometry, seg.EdgeIndex);
        if (fullCurve is null)
        {
            error = "Failed to extract master boundary curve.";
            return false;
        }

        try
        {
            if (autoFlipDir && !ctx.IsFullCurvePreOriented)
                fullCurve.Reverse();
            fullCurve.Domain = new Interval(0.0, 1.0);

            // Replace RhinoEdgeSampler's inward finite-difference G3 rate with exact 3rd-order analytical
            // geodesic curvature rate evaluated directly at each edge point (eliminates corner spikes!).
            var exactRateSamples = RefineMasterCrossCurvatureRateExact(
                doc, new[] { seg with { FaceIndex = resolvedFaceIdx } }, ctx.BoundaryInput.Samples);

            // Align surface normals with Input surface normal for consistent G1/G2/G3 evaluation.
            var samples = AlignSampleNormalsToInput(exactRateSamples, inputMeanNormal, out bool autoFlipNormal);
            bool hasSurface = samples.Length > 0 && samples[0].HasSurface;

            // Extract exact UntrimmedIsoStrip (including non-uniform AlongKnots!) if master is an untrimmed non-rational iso edge.
            UntrimmedIsoStrip? exactStrip = TryExtractExactUntrimmedMasterStrip(
                rhObj.Geometry, seg.EdgeIndex, resolvedFaceIdx, autoFlipDir)
                ?? ctx.BoundaryInput.UntrimmedStrip;

            bool useArcLength = exactStrip is null;
            ComputeSuggestedPartialRange(fullCurve, inputInfo.InputEdgeCurve, useArcLength, out double pStart, out double pEnd);

            masterContext = new AlignMasterContext
            {
                MasterBoundary = new AlignMasterBoundary
                {
                    Samples = samples,
                    UntrimmedStrip = exactStrip,
                    AdjacentStartTangent = ctx.BoundaryInput.AdjacentStartTangent,
                    AdjacentEndTangent = ctx.BoundaryInput.AdjacentEndTangent,
                    HasSurface = hasSurface
                },
                FullMasterCurve = fullCurve,
                AutoFlippedDirection = autoFlipDir,
                AutoFlippedNormal = autoFlipNormal,
                SuggestedPartialStart = pStart,
                SuggestedPartialEnd = pEnd,
                HasSurface = hasSurface,
                UseArcLengthPartial = useArcLength
            };
            fullCurve = null; // ownership transferred
            return true;
        }
        finally
        {
            fullCurve?.Dispose();
        }
    }

    private static bool TryBuildChainMasterContext(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> segments,
        AlignInputSurfaceInfo inputInfo,
        Point3d inputInteriorMid,
        Vector3d inputMeanNormal,
        int sampleCount,
        out AlignMasterContext? masterContext,
        out string error)
    {
        masterContext = null;
        error = string.Empty;

        bool autoFlipDir = false;
        using (Curve? rawChain = BoundaryChainSampler.ExtractOrientedChainCurve(doc, segments, flipDirection: false, parameterOffset: 0.0))
        {
            if (rawChain is null || rawChain.GetLength() <= 1e-7)
            {
                error = "Selected master edges/curves could not be ordered into a continuous chain.";
                return false;
            }
            autoFlipDir = RhinoEdgeSampler.ShouldAutoFlipCurves(inputInfo.InputEdgeCurve, rawChain);
        }

        using var ctx = BoundaryChainSampler.SampleMultiSegmentContext(
            doc,
            segments,
            rangeStart: 0.0,
            rangeEnd: 1.0,
            flipDirection: autoFlipDir,
            sampleCount: sampleCount,
            extendStartTarget: null,
            extendEndTarget: null,
            exactSampleCount: true,
            applyRangeAfterExtend: false,
            flipTangent: false,
            parameterOffset: 0.0,
            oppositeMidPoint: inputInteriorMid);

        Curve? fullCurve = ctx.FullContactCurve?.DuplicateCurve()
            ?? BoundaryChainSampler.ExtractOrientedChainCurve(doc, segments, flipDirection: autoFlipDir, parameterOffset: 0.0);
        if (fullCurve is null)
        {
            error = "Failed to extract full master chain curve.";
            return false;
        }

        try
        {
            if (autoFlipDir && !ctx.IsFullCurvePreOriented)
                fullCurve.Reverse();
            fullCurve.Domain = new Interval(0.0, 1.0);

            // Replace finite-difference G3 rate with exact 3rd-order analytical geodesic rate across chain faces.
            var exactRateSamples = RefineMasterCrossCurvatureRateExact(doc, segments, ctx.BoundaryInput.Samples);

            var samples = AlignSampleNormalsToInput(exactRateSamples, inputMeanNormal, out bool autoFlipNormal);
            bool hasSurface = samples.Length > 0 && samples[0].HasSurface;

            ComputeSuggestedPartialRange(fullCurve, inputInfo.InputEdgeCurve, useArcLength: true, out double pStart, out double pEnd);

            masterContext = new AlignMasterContext
            {
                MasterBoundary = new AlignMasterBoundary
                {
                    Samples = samples,
                    UntrimmedStrip = null, // Multi-segment chains always use Regime B sampled solve.
                    AdjacentStartTangent = ctx.BoundaryInput.AdjacentStartTangent,
                    AdjacentEndTangent = ctx.BoundaryInput.AdjacentEndTangent,
                    HasSurface = hasSurface
                },
                FullMasterCurve = fullCurve,
                AutoFlippedDirection = autoFlipDir,
                AutoFlippedNormal = autoFlipNormal,
                SuggestedPartialStart = pStart,
                SuggestedPartialEnd = pEnd,
                HasSurface = hasSurface,
                UseArcLengthPartial = true
            };
            fullCurve = null; // ownership transferred
            return true;
        }
        finally
        {
            fullCurve?.Dispose();
        }
    }

    private static bool TryBuildIsoparmMasterContext(
        RhinoDoc doc,
        AlignMasterIsoparmSpec spec,
        AlignInputSurfaceInfo inputInfo,
        Vector3d inputOutwardApproach,
        Vector3d inputMeanNormal,
        int sampleCount,
        out AlignMasterContext? masterContext,
        out string error)
    {
        masterContext = null;
        error = string.Empty;

        var rhObj = doc.Objects.FindId(spec.SurfaceObjectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Master isoparm surface object could not be found in the document.";
            return false;
        }

        if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
        {
            error = "Master isoparm target must be a surface or Brep.";
            return false;
        }

        Curve? isoCurve = null;
        try
        {
            int faceIdx = System.Math.Clamp(spec.FaceIndex, 0, brep.Faces.Count - 1);
            BrepFace face = brep.Faces[faceIdx];
            Surface surf = face.UnderlyingSurface();

            int isoDir = spec.IsoDirection == 1 ? 1 : 0; // 0 = U-curve at const V; 1 = V-curve at const U
            Interval alongDom = surf.Domain(isoDir);
            Interval constDom = surf.Domain(1 - isoDir);
            double constParam = constDom.ParameterAt(System.Math.Clamp(spec.NormalizedConstantParam, 0.0, 1.0));

            isoCurve = surf.IsoCurve(isoDir, constParam);
            if (isoCurve is null || isoCurve.GetLength() <= 1e-7)
            {
                error = "Failed to extract a non-degenerate isoparm curve on the master surface.";
                return false;
            }

            bool autoFlipDir = RhinoEdgeSampler.ShouldAutoFlipCurves(inputInfo.InputEdgeCurve, isoCurve);
            if (spec.ReverseDirection)
                autoFlipDir = !autoFlipDir;

            if (autoFlipDir)
                isoCurve.Reverse();
            isoCurve.Domain = new Interval(0.0, 1.0);

            var rawSamples = new EdgeSample[sampleCount];
            double stepEps = System.Math.Max(isoCurve.GetLength() * 1e-3, 1e-4);

            for (int k = 0; k < sampleCount; k++)
            {
                double frac = (double)k / (sampleCount - 1);
                double alongFrac = autoFlipDir ? (1.0 - frac) : frac;
                double alongParam = alongDom.ParameterAt(alongFrac);

                double u = isoDir == 0 ? alongParam : constParam;
                double v = isoDir == 0 ? constParam : alongParam;

                if (!surf.Evaluate(u, v, 3, out Point3d pt, out Vector3d[] ders) || ders.Length < 5)
                {
                    error = "Failed to evaluate derivatives along the master isoparm.";
                    return false;
                }

                Vector3d su = ders[0];
                Vector3d sv = ders[1];
                Vector3d edgeRaw = isoDir == 0 ? su : sv;
                if (autoFlipDir) edgeRaw.Reverse();
                Vector3d e = edgeRaw;
                if (!e.Unitize()) e = Vector3d.XAxis;

                Vector3d normal = Vector3d.CrossProduct(su, sv);
                if (!normal.Unitize()) normal = Vector3d.ZAxis;
                if (face.OrientationIsReversed) normal.Reverse();

                // Cross tangent perpendicular to the isoparm in the master tangent plane,
                // oriented toward Input's departure hemisphere since interior isoparms have surface on both sides.
                Vector3d cross = Vector3d.CrossProduct(normal, e);
                if (!cross.Unitize()) cross = Vector3d.YAxis;
                if (Vector3d.Multiply(cross, inputOutwardApproach) < 0.0)
                    cross.Reverse();

                Vector3d isoCrossRaw = isoDir == 0 ? sv : su;
                isoCrossRaw -= normal * Vector3d.Multiply(isoCrossRaw, normal);
                if (isoCrossRaw.Unitize() && Vector3d.Multiply(isoCrossRaw, cross) < 0.0)
                    isoCrossRaw.Reverse();

                RhinoEdgeSampler.ComputeSecondFundamentalFormPublic(
                    su, sv, ders[2], ders[3], ders[4], normal, e, cross,
                    out double kappaEE, out double kappaEC, out double kappaCC);

                double rate = ders.Length >= 9
                    ? ComputeExactGeodesicCurvatureRate(ders, normal, cross)
                    : RhinoEdgeSampler.EstimateCrossCurvatureRatePublic(surf, normal, pt, cross, kappaCC, stepEps);

                rawSamples[k] = new EdgeSample(
                    NormalizedU: frac,
                    Position: RhinoEdgeSampler.ToVec3(pt),
                    EdgeTangent: RhinoEdgeSampler.ToVec3(e),
                    CrossTangent: RhinoEdgeSampler.ToVec3(cross),
                    SurfaceNormal: RhinoEdgeSampler.ToVec3(normal),
                    KappaEE: kappaEE,
                    KappaEC: kappaEC,
                    KappaCC: kappaCC,
                    HasSurface: true,
                    CrossCurvatureRate: rate,
                    IsoCrossDirection: isoCrossRaw.IsValid && isoCrossRaw.Length > 0.5
                        ? RhinoEdgeSampler.ToVec3(isoCrossRaw)
                        : null);
            }

            var alignedSamples = AlignSampleNormalsToInput(rawSamples, inputMeanNormal, out bool autoFlipNormal);
            ComputeSuggestedPartialRange(isoCurve, inputInfo.InputEdgeCurve, useArcLength: false, out double pStart, out double pEnd);

            masterContext = new AlignMasterContext
            {
                MasterBoundary = new AlignMasterBoundary
                {
                    Samples = alignedSamples,
                    UntrimmedStrip = null,
                    HasSurface = true
                },
                FullMasterCurve = isoCurve,
                AutoFlippedDirection = autoFlipDir,
                AutoFlippedNormal = autoFlipNormal,
                SuggestedPartialStart = pStart,
                SuggestedPartialEnd = pEnd,
                HasSurface = true,
                UseArcLengthPartial = false
            };

            isoCurve = null; // ownership transferred
            return true;
        }
        finally
        {
            isoCurve?.Dispose();
            if (ownsBrep)
                brep.Dispose();
        }
    }

    // -------------------------------------------------------------------------
    // Internal Geometry & Orientation Helpers
    // -------------------------------------------------------------------------

    /// <summary>
    /// Returns a caller-owned duplicate of <paramref name="surface"/> guaranteed to have clamped U and V knot vectors
    /// (converting periodic or unclamped surfaces via lossless domain trim / end-knot insertion).
    /// </summary>
    private static NurbsSurface EnsureClampedDuplicate(NurbsSurface surface)
    {
        NurbsSurface work = surface.Duplicate() as NurbsSurface
            ?? throw new InvalidOperationException("Failed to duplicate Rhino NurbsSurface.");

        if (!work.KnotsU.ClampedAtStart || !work.KnotsU.ClampedAtEnd ||
            !work.KnotsV.ClampedAtStart || !work.KnotsV.ClampedAtEnd)
        {
            // Trim to active domain converts periodic/unclamped openNURBS surfaces cleanly to clamped NURBS.
            using Surface? trimmed = work.Trim(work.Domain(0), work.Domain(1));
            if (trimmed is not null)
            {
                NurbsSurface? clampedNurbs = trimmed.ToNurbsSurface();
                if (clampedNurbs is not null)
                {
                    work.Dispose();
                    work = clampedNurbs;
                }
            }

            // Defensive fallback: insert domain-boundary knots up to degree multiplicity if still unclamped.
            if (!work.KnotsU.ClampedAtStart)
                work.KnotsU.InsertKnot(work.Domain(0).Min, work.Degree(0));
            if (!work.KnotsU.ClampedAtEnd)
                work.KnotsU.InsertKnot(work.Domain(0).Max, work.Degree(0));
            if (!work.KnotsV.ClampedAtStart)
                work.KnotsV.InsertKnot(work.Domain(1).Min, work.Degree(1));
            if (!work.KnotsV.ClampedAtEnd)
                work.KnotsV.InsertKnot(work.Domain(1).Max, work.Degree(1));
        }

        return work;
    }

    private static double[] ToFullClampedKnots(global::Rhino.Geometry.Collections.NurbsSurfaceKnotList rhinoKnots, int ctrlCount, int degree)
    {
        int fullLen = ctrlCount + degree + 1;
        var full = new double[fullLen];
        if (rhinoKnots.Count == fullLen - 2)
        {
            full[0] = rhinoKnots[0];
            for (int i = 0; i < rhinoKnots.Count; i++)
                full[i + 1] = rhinoKnots[i];
            full[fullLen - 1] = rhinoKnots[rhinoKnots.Count - 1];
            return full;
        }

        // Defensive fallback if knot count ever differs.
        return BSplineBasis.CreateClampedUniformKnots(degree, System.Math.Max(1, ctrlCount - degree));
    }

    private static bool TryMapIsoStatusToBoundarySide(
        IsoStatus iso,
        out SurfaceBoundarySide side,
        out int rhinoSingularitySide)
    {
        switch (iso)
        {
            case IsoStatus.South:
                side = SurfaceBoundarySide.SouthVMin;
                rhinoSingularitySide = 0; // Rhino IsSingular: 0=South, 1=East, 2=North, 3=West
                return true;
            case IsoStatus.North:
                side = SurfaceBoundarySide.NorthVMax;
                rhinoSingularitySide = 2;
                return true;
            case IsoStatus.West:
                side = SurfaceBoundarySide.WestUMin;
                rhinoSingularitySide = 3;
                return true;
            case IsoStatus.East:
                side = SurfaceBoundarySide.EastUMax;
                rhinoSingularitySide = 1;
                return true;
            default:
                side = SurfaceBoundarySide.SouthVMin;
                rhinoSingularitySide = 0;
                return false;
        }
    }

    private static bool IsFullBoundaryIsoTrim(BrepTrim trim, Surface underlying, SurfaceBoundarySide side)
    {
        var bbox = trim.GetBoundingBox(accurate: true);
        bool alongU = side == SurfaceBoundarySide.SouthVMin || side == SurfaceBoundarySide.NorthVMax;
        Interval dom = underlying.Domain(alongU ? 0 : 1);
        double domSpan = dom.Length;
        if (domSpan <= 1e-12)
            return false;

        double trimSpan = alongU ? (bbox.Max.X - bbox.Min.X) : (bbox.Max.Y - bbox.Min.Y);
        return trimSpan >= domSpan * 0.995;
    }

    private static Curve? ExtractCanonicalOrientedEdgeCurve(NurbsSurface nurbs, SurfaceBoundarySide side)
    {
        Interval uDom = nurbs.Domain(0);
        Interval vDom = nurbs.Domain(1);
        Curve? crv = side switch
        {
            SurfaceBoundarySide.SouthVMin => nurbs.IsoCurve(0, vDom.Min),
            SurfaceBoundarySide.NorthVMax => nurbs.IsoCurve(0, vDom.Max),
            SurfaceBoundarySide.WestUMin => nurbs.IsoCurve(1, uDom.Min),
            SurfaceBoundarySide.EastUMax => nurbs.IsoCurve(1, uDom.Max),
            _ => null
        };
        if (crv is not null)
            crv.Domain = new Interval(0.0, 1.0);
        return crv;
    }

    private static void ComputeInputReferenceFrame(
        AlignInputSurfaceInfo inputInfo,
        out Point3d interiorMid,
        out Vector3d outwardApproach,
        out Vector3d meanNormal)
    {
        var canonical = AlignCanonicalizer.ToCanonical(inputInfo.CoreSurface, inputInfo.BoundarySide, out _);
        BSplineBasis.EvaluateSurfaceRational(canonical, 0.5, 0.0, out Vec3 p0, out Vec3 su, out Vec3 sv, out _, out _, out _);
        BSplineBasis.EvaluateSurfaceRational(canonical, 0.5, 0.2, out Vec3 pIn, out _, out _, out _, out _, out _);

        interiorMid = RhinoEdgeSampler.ToPoint3d(pIn);
        outwardApproach = RhinoEdgeSampler.ToVector3d(sv.UnitizeOrDefault(Vec3.YAxis));

        // Average normal along canonical v = 0 to robustly align master normal hemisphere.
        Vec3 nSum = Vec3.Zero;
        for (int k = 0; k <= 8; k++)
        {
            double u = k / 8.0;
            BSplineBasis.EvaluateSurfaceRational(canonical, u, 0.0, out _, out Vec3 du, out Vec3 dv, out _, out _, out _);
            Vec3 n = Vec3.Cross(du, dv);
            if (n.TryUnitize(out var un))
                nSum += un;
        }
        meanNormal = RhinoEdgeSampler.ToVector3d(nSum.UnitizeOrDefault(Vec3.Cross(su, sv).UnitizeOrDefault(Vec3.ZAxis)));
    }

    private static int ResolveBestMasterFaceIndex(GeometryBase? geom, BoundarySegmentRef seg, Point3d inputInteriorMid)
    {
        if (seg.EdgeIndex < 0 || !RhinoEdgeSampler.TryResolveBrep(geom, out Brep? brep, out bool ownsBrep) || brep is null)
            return seg.FaceIndex;

        try
        {
            if (seg.EdgeIndex >= brep.Edges.Count)
                return seg.FaceIndex;

            BrepEdge edge = brep.Edges[seg.EdgeIndex];
            int[] adjFaces = edge.AdjacentFaces();
            if (adjFaces.Length <= 1)
                return adjFaces.Length == 1 ? adjFaces[0] : seg.FaceIndex;

            // If user explicitly picked a face, respect it unless invalid; otherwise pick the face
            // whose outward cross-tangent aligns best with the approach vector toward Input.
            if (seg.FaceIndex >= 0 && Array.IndexOf(adjFaces, seg.FaceIndex) >= 0)
                return seg.FaceIndex;

            double tMid = edge.Domain.Mid;
            Point3d pMid = edge.PointAt(tMid);
            Vector3d edgeTan = edge.TangentAt(tMid);
            if (!edgeTan.Unitize())
                return adjFaces[0];
            Vector3d toInput = inputInteriorMid - pMid;
            if (!toInput.Unitize())
                return adjFaces[0];

            int bestFace = adjFaces[0];
            double bestDot = double.NegativeInfinity;
            double probeEps = System.Math.Max(edge.GetLength() * 1e-3, 1e-4);

            foreach (int fIdx in adjFaces)
            {
                if (fIdx < 0 || fIdx >= brep.Faces.Count) continue;
                var face = brep.Faces[fIdx];
                if (!face.ClosestPoint(pMid, out double u, out double v)) continue;
                Vector3d nrm = face.NormalAt(u, v);
                if (!nrm.Unitize()) continue;
                Vector3d cand = Vector3d.CrossProduct(nrm, edgeTan);
                if (!cand.Unitize()) continue;

                Vector3d outward = RhinoEdgeSampler.ResolveOutwardCrossTangentPublic(face, pMid, cand, probeEps);
                double dot = Vector3d.Multiply(outward, toInput);
                if (dot > bestDot)
                {
                    bestDot = dot;
                    bestFace = fIdx;
                }
            }
            return bestFace;
        }
        finally
        {
            if (ownsBrep)
                brep.Dispose();
        }
    }

    private static Curve? ExtractSegmentCurve(GeometryBase? geom, int edgeIndex)
    {
        if (edgeIndex < 0)
            return (geom as Curve)?.DuplicateCurve();

        if (!RhinoEdgeSampler.TryResolveBrep(geom, out Brep? brep, out bool ownsBrep) || brep is null)
            return null;

        try
        {
            if (edgeIndex >= brep.Edges.Count)
                return null;
            return brep.Edges[edgeIndex].DuplicateCurve();
        }
        finally
        {
            if (ownsBrep)
                brep.Dispose();
        }
    }

    private static EdgeSample[] AlignSampleNormalsToInput(EdgeSample[] samples, Vector3d inputMeanNormal, out bool flippedNormal)
    {
        flippedNormal = false;
        if (samples.Length == 0 || !samples[0].HasSurface)
            return samples;

        Vec3 refN = RhinoEdgeSampler.ToVec3(inputMeanNormal);
        double dotSum = 0.0;
        for (int i = 0; i < samples.Length; i++)
            dotSum += Vec3.Dot(samples[i].SurfaceNormal, refN);

        if (dotSum >= 0.0)
            return samples;

        flippedNormal = true;
        var flipped = new EdgeSample[samples.Length];
        for (int i = 0; i < samples.Length; i++)
        {
            var s = samples[i];
            flipped[i] = new EdgeSample(
                NormalizedU: s.NormalizedU,
                Position: s.Position,
                EdgeTangent: s.EdgeTangent,
                CrossTangent: s.CrossTangent,
                SurfaceNormal: -s.SurfaceNormal,
                KappaEE: -s.KappaEE,
                KappaEC: -s.KappaEC,
                KappaCC: -s.KappaCC,
                HasSurface: s.HasSurface,
                CrossCurvatureRate: -s.CrossCurvatureRate,
                IsoCrossDirection: s.IsoCrossDirection);
        }
        return flipped;
    }

    private static UntrimmedIsoStrip? TryExtractExactUntrimmedMasterStrip(
        GeometryBase? geom,
        int edgeIndex,
        int faceIndex,
        bool flipMasterDirection)
    {
        if (edgeIndex < 0 || !RhinoEdgeSampler.TryResolveBrep(geom, out Brep? brep, out bool ownsBrep) || brep is null)
            return null;

        try
        {
            if (edgeIndex >= brep.Edges.Count)
                return null;

            BrepEdge edge = brep.Edges[edgeIndex];
            BrepTrim? trim = RhinoEdgeSampler.ResolveTrim(brep, edge, faceIndex);
            if (trim?.Face is null)
                return null;

            if (!TryMapIsoStatusToBoundarySide(trim.IsoStatus, out SurfaceBoundarySide masterSide, out _))
                return null;

            Surface underlying = trim.Face.UnderlyingSurface();
            if (!IsFullBoundaryIsoTrim(trim, underlying, masterSide))
                return null;

            using var nurbs = underlying.ToNurbsSurface();
            if (nurbs is null || nurbs.IsRational)
                return null;

            var coreMaster = ToCoreSurface(nurbs);
            var canonicalMaster = AlignCanonicalizer.ToCanonical(coreMaster, masterSide, out _);

            // Check whether the BrepEdge's native 3D direction opposes canonical U of the master surface.
            bool edgeReversedVsCanonicalU = false;
            using (Curve? canonicalCurve = ExtractCanonicalOrientedEdgeCurve(nurbs, masterSide))
            using (Curve? brepEdgeCurve = edge.DuplicateCurve())
            {
                if (canonicalCurve is not null && brepEdgeCurve is not null)
                    edgeReversedVsCanonicalU = RhinoEdgeSampler.ShouldAutoFlipCurves(canonicalCurve, brepEdgeCurve);
            }

            bool reverseAlong = flipMasterDirection ^ edgeReversedVsCanonicalU;

            int nU = canonicalMaster.UCount;
            int nV = canonicalMaster.VCount;
            if (nV < 2)
                return null;

            BSplineBasis.EvaluateStartDerivativeCoefficients(
                nV, canonicalMaster.VDegree, canonicalMaster.VKnots,
                out double c11, out double c21, out double c22,
                out double c31, out double c32, out double c33);

            Vec3[] ExtractRow(int row)
            {
                var arr = new Vec3[nU];
                for (int i = 0; i < nU; i++)
                    arr[i] = canonicalMaster.ControlPoints[reverseAlong ? (nU - 1 - i) : i, row];
                return arr;
            }

            double[] alongKnots = reverseAlong
                ? BSplineBasis.ReverseNormalizedKnots(canonicalMaster.UKnots)
                : (double[])canonicalMaster.UKnots.Clone();

            return new UntrimmedIsoStrip
            {
                AlongDegree = canonicalMaster.UDegree,
                AlongSpans = canonicalMaster.USpans,
                IsAlongUniform = false,
                AlongKnots = alongKnots,
                CrossC11 = c11,
                CrossC21 = c21,
                CrossC22 = c22,
                CrossC31 = c31,
                CrossC32 = c32,
                CrossC33 = c33,
                Row0 = ExtractRow(0),
                Row1 = ExtractRow(1),
                Row2 = nV >= 3 ? ExtractRow(2) : null,
                Row3 = nV >= 4 ? ExtractRow(3) : null,
                FlipCrossDirection = false
            };
        }
        finally
        {
            if (ownsBrep)
                brep.Dispose();
        }
    }

    private static void ComputeSuggestedPartialRange(
        Curve fullMasterCurve,
        Curve inputEdgeCurve,
        bool useArcLength,
        out double suggestedStart,
        out double suggestedEnd)
    {
        suggestedStart = 0.0;
        suggestedEnd = 1.0;

        Interval dom = fullMasterCurve.Domain;
        if (dom.Length <= 1e-12)
            return;

        if (!fullMasterCurve.ClosestPoint(inputEdgeCurve.PointAtStart, out double tStart) ||
            !fullMasterCurve.ClosestPoint(inputEdgeCurve.PointAtEnd, out double tEnd))
            return;

        double f0, f1;
        if (useArcLength)
        {
            double totalLen = fullMasterCurve.GetLength();
            if (totalLen > 1e-12)
            {
                double l0 = tStart > dom.Min + 1e-12 ? fullMasterCurve.GetLength(new Interval(dom.Min, tStart)) : 0.0;
                double l1 = tEnd > dom.Min + 1e-12 ? fullMasterCurve.GetLength(new Interval(dom.Min, tEnd)) : 0.0;
                f0 = System.Math.Clamp(l0 / totalLen, 0.0, 1.0);
                f1 = System.Math.Clamp(l1 / totalLen, 0.0, 1.0);
            }
            else
            {
                f0 = System.Math.Clamp(dom.NormalizedParameterAt(tStart), 0.0, 1.0);
                f1 = System.Math.Clamp(dom.NormalizedParameterAt(tEnd), 0.0, 1.0);
            }
        }
        else
        {
            f0 = System.Math.Clamp(dom.NormalizedParameterAt(tStart), 0.0, 1.0);
            f1 = System.Math.Clamp(dom.NormalizedParameterAt(tEnd), 0.0, 1.0);
        }

        if (f1 < f0) (f0, f1) = (f1, f0);

        if (f1 - f0 < 0.01)
            return;

        suggestedStart = f0 <= 1e-3 ? 0.0 : f0;
        suggestedEnd = f1 >= 1.0 - 1e-3 ? 1.0 : f1;
    }

    /// <summary>
    /// Computes exact 3rd-order geodesic normal curvature rate dKappa_n/ds along unit tangent <paramref name="unitDir"/>
    /// from Rhino's 3rd-order derivative array ders[0..8] = [Su, Sv, Suu, Suv, Svv, Suuu, Suuv, Suvv, Svvv].
    /// </summary>
    private static double ComputeExactGeodesicCurvatureRate(Vector3d[] ders, Vector3d unitNormal, Vector3d unitDir)
    {
        Vector3d su = ders[0], sv = ders[1];
        Vector3d suu = ders[2], suv = ders[3], svv = ders[4];
        Vector3d suuu = ders[5], suuv = ders[6], suvv = ders[7], svvv = ders[8];

        double E = Vector3d.Multiply(su, su);
        double F = Vector3d.Multiply(su, sv);
        double G = Vector3d.Multiply(sv, sv);
        double det = E * G - F * F;
        if (det <= 1e-14)
            return 0.0;

        double invDet = 1.0 / det;
        double tu = Vector3d.Multiply(unitDir, su);
        double tv = Vector3d.Multiply(unitDir, sv);
        double a = (G * tu - F * tv) * invDet;
        double b = (-F * tu + E * tv) * invDet;

        Vector3d ftt = suu * (a * a) + suv * (2.0 * a * b) + svv * (b * b);
        Vector3d fttTan = ftt - unitNormal * Vector3d.Multiply(ftt, unitNormal);

        // Solve geodesic acceleration I * (a', b')^T = -(fttTan . su, fttTan . sv)^T.
        double rhsU = -Vector3d.Multiply(fttTan, su);
        double rhsV = -Vector3d.Multiply(fttTan, sv);
        double aPrime = (G * rhsU - F * rhsV) * invDet;
        double bPrime = (-F * rhsU + E * rhsV) * invDet;

        Vector3d fttt = suuu * (a * a * a)
            + suuv * (3.0 * a * a * b)
            + suvv * (3.0 * a * b * b)
            + svvv * (b * b * b);

        double L = Vector3d.Multiply(suu, unitNormal);
        double M = Vector3d.Multiply(suv, unitNormal);
        double N = Vector3d.Multiply(svv, unitNormal);

        return Vector3d.Multiply(fttt, unitNormal) + 3.0 * (aPrime * (a * L + b * M) + bPrime * (a * M + b * N));
    }

    /// <summary>
    /// Refines <see cref="EdgeSample.CrossCurvatureRate"/> across single-edge or multi-segment chain masters
    /// using exact 3rd-order surface partial derivatives (<see cref="Surface.Evaluate"/> with numDerivatives = 3)
    /// directly at each boundary point, eliminating corner explosions caused by inward finite-difference steps.
    /// </summary>
    private static EdgeSample[] RefineMasterCrossCurvatureRateExact(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> segments,
        EdgeSample[] rawSamples)
    {
        if (rawSamples is null || rawSamples.Length == 0 || segments is null || segments.Count == 0)
            return rawSamples ?? Array.Empty<EdgeSample>();

        var faceContexts = new List<(Brep Brep, bool OwnsBrep, BrepFace Face, Surface Underlying, BrepTrim? Trim)>(segments.Count);
        try
        {
            foreach (var seg in segments)
            {
                Guid surfObjId = seg.IsCurveOnSurface ? seg.SupportObjectId : seg.ObjectId;
                int faceIdx = seg.IsCurveOnSurface ? seg.SupportFaceIndex : seg.FaceIndex;
                if (surfObjId == Guid.Empty || (!seg.IsCurveOnSurface && seg.EdgeIndex < 0))
                    continue;

                var rhObj = doc.Objects.FindId(surfObjId);
                if (rhObj is null || rhObj.IsDeleted)
                    continue;

                if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
                    continue;

                BrepTrim? trim = null;
                BrepFace? face = null;
                if (!seg.IsCurveOnSurface && seg.EdgeIndex >= 0 && seg.EdgeIndex < brep.Edges.Count)
                {
                    BrepEdge edge = brep.Edges[seg.EdgeIndex];
                    trim = RhinoEdgeSampler.ResolveTrim(brep, edge, faceIdx);
                    face = trim?.Face;
                }

                if (face is null && faceIdx >= 0 && faceIdx < brep.Faces.Count)
                    face = brep.Faces[faceIdx];
                else if (face is null && brep.Faces.Count == 1)
                    face = brep.Faces[0];

                if (face is null)
                {
                    if (ownsBrep) brep.Dispose();
                    continue;
                }

                faceContexts.Add((brep, ownsBrep, face, face.UnderlyingSurface(), trim));
            }

            if (faceContexts.Count == 0)
                return rawSamples;

            var refined = new EdgeSample[rawSamples.Length];
            for (int i = 0; i < rawSamples.Length; i++)
            {
                EdgeSample s = rawSamples[i];
                if (!s.HasSurface)
                {
                    refined[i] = s;
                    continue;
                }

                Point3d pt = RhinoEdgeSampler.ToPoint3d(s.Position);
                Vector3d orientedNormal = RhinoEdgeSampler.ToVector3d(s.SurfaceNormal);
                Vector3d crossDir = RhinoEdgeSampler.ToVector3d(s.CrossTangent);

                if (!orientedNormal.Unitize() || !crossDir.Unitize())
                {
                    refined[i] = s;
                    continue;
                }

                // Project crossDir strictly into the oriented tangent plane.
                crossDir -= orientedNormal * Vector3d.Multiply(crossDir, orientedNormal);
                if (!crossDir.Unitize())
                {
                    refined[i] = s;
                    continue;
                }

                // Locate the closest supporting face for this sample (single face = direct; chain = nearest face).
                int bestIdx = -1;
                double bestU = 0.0, bestV = 0.0;
                double bestDistSq = double.PositiveInfinity;

                for (int c = 0; c < faceContexts.Count; c++)
                {
                    var ctx = faceContexts[c];
                    if (ctx.Underlying.ClosestPoint(pt, out double u, out double v))
                    {
                        Point3d evalPt = ctx.Underlying.PointAt(u, v);
                        double dSq = pt.DistanceToSquared(evalPt);
                        if (dSq < bestDistSq)
                        {
                            bestDistSq = dSq;
                            bestU = u;
                            bestV = v;
                            bestIdx = c;
                        }
                    }
                }

                if (bestIdx >= 0)
                {
                    Surface surf = faceContexts[bestIdx].Underlying;
                    Interval uDom = surf.Domain(0);
                    Interval vDom = surf.Domain(1);
                    double cu = System.Math.Clamp(bestU, uDom.Min, uDom.Max);
                    double cv = System.Math.Clamp(bestV, vDom.Min, vDom.Max);

                    if (surf.Evaluate(cu, cv, 3, out _, out Vector3d[] ders) && ders.Length >= 9)
                    {
                        double exactRate = ComputeExactGeodesicCurvatureRate(ders, orientedNormal, crossDir);
                        if (double.IsFinite(exactRate))
                        {
                            refined[i] = s with { CrossCurvatureRate = exactRate };
                            continue;
                        }
                    }
                }

                refined[i] = s;
            }

            return refined;
        }
        finally
        {
            foreach (var ctx in faceContexts)
            {
                if (ctx.OwnsBrep)
                    ctx.Brep.Dispose();
            }
        }
    }
}
