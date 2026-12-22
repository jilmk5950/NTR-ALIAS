using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Extend;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Owned Rhino and pure-Core snapshot of a single untrimmed natural surface edge selected for Extend.
/// Original document geometry is never mutated during interactive preview.
/// </summary>
public sealed class ExtendTargetSurfaceInfo : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required int EdgeIndex { get; init; }
    public required int FaceIndex { get; init; }
    public required SurfaceBoundarySide BoundarySide { get; init; }
    public required bool IsPeriodicAlongEdge { get; init; }
    public required NurbsSurface OriginalNurbs { get; init; }
    public required BSplineSurfaceData OriginalCoreSurface { get; init; }
    public required ExtendPreparedSurface PreparedSurface { get; init; }
    public required double StartSideArcLength { get; init; }
    public required double EndSideArcLength { get; init; }
    public Color DisplayColor { get; init; } = Color.FromArgb(145, 165, 180);

    /// <summary>
    /// Characteristic side length used for adaptive slider ranges and screen-space fallback sizing.
    /// </summary>
    public double CharacteristicSideLength
    {
        get
        {
            double mean = 0.5 * (StartSideArcLength + EndSideArcLength);
            if (mean > 1e-6)
                return mean;
            return System.Math.Max(System.Math.Max(StartSideArcLength, EndSideArcLength), 1.0);
        }
    }

    public BoundarySegmentRef ToSegmentRef() => new(ObjectId, EdgeIndex, FaceIndex);

    public void Dispose()
    {
        OriginalNurbs.Dispose();
    }
}

/// <summary>
/// 3D anchor origin and outward unit tangent axis for one Extend manipulator handle.
/// </summary>
public readonly record struct ExtendHandleFrame(Point3d Origin, Vector3d OutwardAxis)
{
    public static readonly ExtendHandleFrame Invalid = new(Point3d.Unset, Vector3d.Unset);

    public bool IsValid => Origin.IsValid && OutwardAxis.IsValid && OutwardAxis.Length > 1e-9;
}

/// <summary>
/// Viewport manipulator handle frames for a single extended target surface edge.
/// </summary>
public sealed class ExtendTargetHandleSet
{
    public required int TargetIndex { get; init; }
    public required ExtendHandleFrame Middle { get; init; }
    public required ExtendHandleFrame Start { get; init; }
    public required ExtendHandleFrame End { get; init; }
    public required bool HasOuterCornerHandles { get; init; }
    public required double EdgeLength { get; init; }

    public ExtendHandleFrame GetHandle(ExtendActiveHandle handle) => handle switch
    {
        ExtendActiveHandle.Start => HasOuterCornerHandles ? Start : ExtendHandleFrame.Invalid,
        ExtendActiveHandle.End => HasOuterCornerHandles ? End : ExtendHandleFrame.Invalid,
        _ => Middle
    };
}

/// <summary>
/// RhinoCommon 9 &lt;-&gt; FreeformBlend.Core.Extend geometry bridge:
/// - Strict validation of single-face untrimmed natural isoparametric surface edges.
/// - Tangent-continuous auto-chaining filtered to valid untrimmed natural edges.
/// - 3D manipulator frame evaluation in canonical (v = 0 extended edge, u in [0, 1]) coordinates.
/// - NURBS/Brep preview and commit conversion.
/// </summary>
public static class ExtendGeometryBridge
{
    /// <summary>
    /// Validates and resolves an edge pick (<see cref="ObjRef"/>) into an owned <see cref="ExtendTargetSurfaceInfo"/>.
    /// Accepts ONLY single-face untrimmed natural isoparametric surface edges.
    /// </summary>
    public static bool TryResolveTargetEdge(
        RhinoDoc doc,
        ObjRef edgeRef,
        out ExtendTargetSurfaceInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (doc is null || edgeRef is null)
        {
            error = "Invalid document or edge selection.";
            return false;
        }

        var edge = edgeRef.Edge();
        var trim = edgeRef.Trim();
        int edgeIdx = edge?.EdgeIndex ?? trim?.Edge?.EdgeIndex ?? -1;
        if (edgeIdx < 0)
        {
            error = "Please select a natural boundary edge of an untrimmed single surface.";
            return false;
        }

        int faceIdx = edgeRef.Face()?.FaceIndex
            ?? trim?.Face?.FaceIndex
            ?? (edge?.AdjacentFaces() is { Length: > 0 } adj ? adj[0] : 0);

        return TryResolveTargetEdge(doc, edgeRef.ObjectId, edgeIdx, faceIdx, out info, out error);
    }

    /// <summary>
    /// Validates and resolves a target edge by document object ID, edge index, and face index.
    /// Rejects polysurfaces, trimmed faces, non-isoparametric trims, partial iso trims, and singular pole edges.
    /// </summary>
    public static bool TryResolveTargetEdge(
        RhinoDoc doc,
        Guid objectId,
        int edgeIndex,
        int faceIndex,
        out ExtendTargetSurfaceInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        var rhObj = doc?.Objects.FindId(objectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Selected surface object could not be found in the document.";
            return false;
        }

        if (!RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? rawBrep, out bool ownsRawBrep) || rawBrep is null)
        {
            error = "FreeformExtend only supports single-face untrimmed surfaces.";
            return false;
        }

        NurbsSurface? nurbs = null;
        try
        {
            if (rawBrep.Faces.Count != 1)
            {
                error = "Polysurfaces are not supported. Extract the single face before extending.";
                return false;
            }

            if (edgeIndex < 0 || edgeIndex >= rawBrep.Edges.Count)
            {
                error = $"Selected edge index {edgeIndex} is out of range.";
                return false;
            }

            BrepEdge edge = rawBrep.Edges[edgeIndex];
            BrepTrim? trim = RhinoEdgeSampler.ResolveTrim(rawBrep, edge, faceIndex);
            if (trim?.Face is null)
            {
                error = "Could not resolve the surface trim for the selected edge.";
                return false;
            }

            BrepFace face = trim.Face;
            if (!face.IsSurface)
            {
                error = "Trimmed surfaces are not supported. Untrim or shrink the surface to its natural boundary first.";
                return false;
            }

            if (!TryMapIsoStatusToBoundarySide(trim.IsoStatus, out SurfaceBoundarySide side, out int singularitySide))
            {
                error = "Selected edge is not a natural isoparametric surface boundary (South/North/West/East).";
                return false;
            }

            Surface underlying = face.UnderlyingSurface();
            if (!IsFullNaturalBoundaryTrim(trim, underlying, side))
            {
                error = "Selected edge covers only part of the natural surface boundary. Untrim the surface first.";
                return false;
            }

            nurbs = underlying.ToNurbsSurface();
            if (nurbs is null)
            {
                error = "Failed to convert the selected surface to a NURBS surface.";
                return false;
            }

            if (nurbs.IsSingular(singularitySide))
            {
                error = "Collapsed singular pole edges cannot be extended.";
                return false;
            }

            if (edge.GetLength() <= 1e-7)
            {
                error = "Selected surface edge has zero length and cannot be extended.";
                return false;
            }

            bool alongIsU = side is SurfaceBoundarySide.SouthVMin or SurfaceBoundarySide.NorthVMax;
            int alongDir = alongIsU ? 0 : 1;
            bool isPeriodicAlongEdge = nurbs.IsPeriodic(alongDir) || nurbs.IsClosed(alongDir);

            BSplineSurfaceData coreSurface = AlignGeometryBridge.ToCoreSurface(nurbs);
            ExtendPreparedSurface preparedSurface = ExtendAlongEdgeSolver.Prepare(coreSurface, side);
            double s0 = preparedSurface.StartSideArcLength;
            double s1 = preparedSurface.EndSideArcLength;
            if (s0 <= 1e-12 && s1 <= 1e-12)
            {
                error = "Both adjacent side edges have zero arc length and cannot be extended.";
                return false;
            }

            Color displayColor = rhObj.Attributes.DrawColor(doc);
            if (displayColor.IsEmpty || displayColor.A == 0)
                displayColor = Color.FromArgb(145, 165, 180);

            info = new ExtendTargetSurfaceInfo
            {
                ObjectId = objectId,
                EdgeIndex = edgeIndex,
                FaceIndex = face.FaceIndex,
                BoundarySide = side,
                IsPeriodicAlongEdge = isPeriodicAlongEdge,
                OriginalNurbs = nurbs,
                OriginalCoreSurface = coreSurface,
                PreparedSurface = preparedSurface,
                StartSideArcLength = s0,
                EndSideArcLength = s1,
                DisplayColor = displayColor
            };

            // Ownership of nurbs transferred to ExtendTargetSurfaceInfo.
            nurbs = null;
            return true;
        }
        finally
        {
            nurbs?.Dispose();
            if (ownsRawBrep)
                rawBrep.Dispose();
        }
    }

    /// <summary>
    /// Auto-chains G1 tangent-continuous natural untrimmed surface edges starting from <paramref name="seed"/>,
    /// filtering out polysurfaces, trimmed edges, and duplicate surface objects (since Extend modifies surfaces In-Place).
    /// </summary>
    public static List<BoundarySegmentRef> ResolveChainedTargetSegments(
        RhinoDoc doc,
        BoundarySegmentRef seed,
        double gapTolerance,
        double angleToleranceDeg = 18.0)
    {
        var rawChain = BoundaryChainSampler.AutoChainTangentEdges(doc, seed, gapTolerance, angleToleranceDeg);
        var valid = new List<BoundarySegmentRef>(rawChain.Count);
        var seenObjects = new HashSet<Guid>();

        foreach (var seg in rawChain)
        {
            if (seg.EdgeIndex < 0 || !seenObjects.Add(seg.ObjectId))
                continue;

            if (TryResolveTargetEdge(doc, seg.ObjectId, seg.EdgeIndex, seg.FaceIndex, out var info, out _))
            {
                info?.Dispose();
                valid.Add(seg);
            }
        }

        if (valid.Count == 0)
            valid.Add(seed);

        return valid;
    }

    /// <summary>
    /// Builds a Rhino <see cref="Brep"/> from a solved pure-Core <see cref="BSplineSurfaceData"/>.
    /// </summary>
    public static Brep BuildBrep(BSplineSurfaceData surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        using var nurbs = RhinoSurfaceBuilder.ToNurbsSurface(surface);
        return nurbs.ToBrep() ?? throw new InvalidOperationException("Failed to build Brep from extended NURBS surface.");
    }

    /// <summary>
    /// Converts <paramref name="surface"/> to a single <see cref="NurbsSurface"/> once and extracts both
    /// the <see cref="Brep"/> and the bright-green extended boundary <see cref="Curve"/>.
    /// </summary>
    public static void BuildBrepAndEdgeCurve(
        BSplineSurfaceData surface,
        SurfaceBoundarySide side,
        out Brep brep,
        out Curve? edgeCurve)
    {
        ArgumentNullException.ThrowIfNull(surface);
        using var nurbs = RhinoSurfaceBuilder.ToNurbsSurface(surface);
        brep = nurbs.ToBrep() ?? throw new InvalidOperationException("Failed to build Brep from extended NURBS surface.");
        edgeCurve = ExtractExtendedEdgeCurve(nurbs, side);
    }

    /// <summary>
    /// Extracts the 3D boundary curve along the extended <paramref name="side"/> from an existing <see cref="NurbsSurface"/>.
    /// </summary>
    public static Curve? ExtractExtendedEdgeCurve(NurbsSurface nurbs, SurfaceBoundarySide side)
    {
        ArgumentNullException.ThrowIfNull(nurbs);
        Interval uDom = nurbs.Domain(0);
        Interval vDom = nurbs.Domain(1);
        return side switch
        {
            SurfaceBoundarySide.SouthVMin => nurbs.IsoCurve(0, vDom.T0),
            SurfaceBoundarySide.NorthVMax => nurbs.IsoCurve(0, vDom.T1),
            SurfaceBoundarySide.WestUMin => nurbs.IsoCurve(1, uDom.T0),
            SurfaceBoundarySide.EastUMax => nurbs.IsoCurve(1, uDom.T1),
            _ => null
        };
    }

    /// <summary>
    /// Extracts the 3D boundary curve along the extended <paramref name="side"/> for bright-green conduit display.
    /// </summary>
    public static Curve? ExtractExtendedEdgeCurve(BSplineSurfaceData surface, SurfaceBoundarySide side)
    {
        ArgumentNullException.ThrowIfNull(surface);
        using var nurbs = RhinoSurfaceBuilder.ToNurbsSurface(surface);
        return ExtractExtendedEdgeCurve(nurbs, side);
    }

    /// <summary>
    /// Builds a lightweight GPU-ready shaded preview <see cref="Mesh"/> with analytical surface normals
    /// and a fast polyline edge curve directly from <paramref name="surface"/> without constructing a Rhino Brep
    /// or invoking Rhino's RenderMesh tessellator (enabling 60fps interactive dragging).
    /// </summary>
    public static void BuildFastPreviewGeometry(
        BSplineSurfaceData surface,
        SurfaceBoundarySide side,
        out Mesh previewMesh,
        out Curve edgeCurve,
        int divisionsU = 16,
        int divisionsV = 16)
    {
        ArgumentNullException.ThrowIfNull(surface);

        int nu = System.Math.Max(divisionsU, surface.USpans * 4);
        int nv = System.Math.Max(divisionsV, surface.VSpans * 4);
        nu = System.Math.Clamp(nu, 8, 32);
        nv = System.Math.Clamp(nv, 8, 32);

        double uMin = surface.UKnots[surface.UDegree];
        double uMax = surface.UKnots[surface.UCount];
        double vMin = surface.VKnots[surface.VDegree];
        double vMax = surface.VKnots[surface.VCount];

        int cols = nu + 1;
        int rows = nv + 1;
        var mesh = new Mesh();
        mesh.Vertices.Capacity = cols * rows;
        mesh.Normals.Capacity = cols * rows;
        mesh.Faces.Capacity = nu * nv;

        for (int j = 0; j < rows; j++)
        {
            double v = vMin + (vMax - vMin) * j / nv;
            for (int i = 0; i < cols; i++)
            {
                double u = uMin + (uMax - uMin) * i / nu;
                BSplineBasis.EvaluateSurfaceRational(surface, u, v, out var p, out var su, out var sv, out _, out _, out _);
                mesh.Vertices.Add(p.X, p.Y, p.Z);

                Vec3 n = Vec3.Cross(su, sv);
                if (n.TryUnitize(out var un))
                    mesh.Normals.Add((float)un.X, (float)un.Y, (float)un.Z);
                else
                    mesh.Normals.Add(0f, 0f, 1f);
            }
        }

        for (int j = 0; j < nv; j++)
        {
            int row0 = j * cols;
            int row1 = (j + 1) * cols;
            for (int i = 0; i < nu; i++)
                mesh.Faces.AddFace(row0 + i, row0 + i + 1, row1 + i + 1, row1 + i);
        }

        previewMesh = mesh;

        // Extract the extended boundary polyline directly from the evaluated grid border.
        Point3d[] edgePts;
        switch (side)
        {
            case SurfaceBoundarySide.SouthVMin:
                edgePts = new Point3d[cols];
                for (int i = 0; i < cols; i++)
                    edgePts[i] = mesh.Vertices[i];
                break;
            case SurfaceBoundarySide.NorthVMax:
                edgePts = new Point3d[cols];
                for (int i = 0; i < cols; i++)
                    edgePts[i] = mesh.Vertices[nv * cols + i];
                break;
            case SurfaceBoundarySide.WestUMin:
                edgePts = new Point3d[rows];
                for (int j = 0; j < rows; j++)
                    edgePts[j] = mesh.Vertices[j * cols];
                break;
            default: // EastUMax
                edgePts = new Point3d[rows];
                for (int j = 0; j < rows; j++)
                    edgePts[j] = mesh.Vertices[j * cols + nu];
                break;
        }

        edgeCurve = new PolylineCurve(edgePts);
    }

    /// <summary>
    /// Computes the 3D manipulator handle frames (Middle, plus Start/End corners when enabled)
    /// on the current solved surface in canonical coordinates (v = 0 is the extended edge, u in [0, 1]).
    /// </summary>
    public static ExtendTargetHandleSet ComputeHandleSet(
        int targetIndex,
        BSplineSurfaceData solvedSurface,
        SurfaceBoundarySide side,
        bool allowOuterCornerHandles)
    {
        ArgumentNullException.ThrowIfNull(solvedSurface);

        BSplineSurfaceData canonical = AlignCanonicalizer.ToCanonical(solvedSurface, side, out _);

        var midFrame = EvaluateOutwardHandleFrame(canonical, 0.5);
        var startFrame = allowOuterCornerHandles ? EvaluateOutwardHandleFrame(canonical, 0.0) : ExtendHandleFrame.Invalid;
        var endFrame = allowOuterCornerHandles ? EvaluateOutwardHandleFrame(canonical, 1.0) : ExtendHandleFrame.Invalid;

        // Estimate extended edge length along u in [0, 1] at v = 0 for screen-space sizing fallback.
        double edgeLen = 0.0;
        const int segs = 8;
        BSplineBasis.EvaluateSurfaceRational(canonical, 0.0, 0.0, out Vec3 prevPt, out _, out _, out _, out _, out _);
        for (int i = 1; i <= segs; i++)
        {
            double u = (double)i / segs;
            BSplineBasis.EvaluateSurfaceRational(canonical, u, 0.0, out Vec3 curPt, out _, out _, out _, out _, out _);
            edgeLen += Vec3.Distance(prevPt, curPt);
            prevPt = curPt;
        }

        return new ExtendTargetHandleSet
        {
            TargetIndex = targetIndex,
            Middle = midFrame,
            Start = startFrame,
            End = endFrame,
            HasOuterCornerHandles = allowOuterCornerHandles && startFrame.IsValid && endFrame.IsValid,
            EdgeLength = System.Math.Max(edgeLen, 1e-4)
        };
    }

    private static ExtendHandleFrame EvaluateOutwardHandleFrame(BSplineSurfaceData canonical, double u)
    {
        BSplineBasis.EvaluateSurfaceRational(canonical, u, 0.0, out Vec3 p0, out _, out Vec3 sv, out _, out _, out _);

        // In canonical coordinates, v = 0 is the extended edge and +v points inward toward the opposite edge (v = 1).
        // Therefore -sv is the exact outward unit tangent direction along the surface / side boundary.
        Vec3 outward = -sv;
        if (!outward.TryUnitize(out Vec3 unitOut))
        {
            BSplineBasis.EvaluateSurfaceRational(canonical, u, 0.02, out Vec3 pIn, out _, out _, out _, out _, out _);
            if (!(p0 - pIn).TryUnitize(out unitOut))
                return ExtendHandleFrame.Invalid;
        }

        return new ExtendHandleFrame(
            new Point3d(p0.X, p0.Y, p0.Z),
            new Vector3d(unitOut.X, unitOut.Y, unitOut.Z));
    }

    private static bool TryMapIsoStatusToBoundarySide(
        IsoStatus iso,
        out SurfaceBoundarySide side,
        out int singularitySide)
    {
        switch (iso)
        {
            case IsoStatus.South:
                side = SurfaceBoundarySide.SouthVMin;
                singularitySide = 0;
                return true;
            case IsoStatus.East:
                side = SurfaceBoundarySide.EastUMax;
                singularitySide = 1;
                return true;
            case IsoStatus.North:
                side = SurfaceBoundarySide.NorthVMax;
                singularitySide = 2;
                return true;
            case IsoStatus.West:
                side = SurfaceBoundarySide.WestUMin;
                singularitySide = 3;
                return true;
            default:
                side = SurfaceBoundarySide.SouthVMin;
                singularitySide = 0;
                return false;
        }
    }

    private static bool IsFullNaturalBoundaryTrim(BrepTrim trim, Surface underlying, SurfaceBoundarySide side)
    {
        Point3d pStart = trim.PointAtStart;
        Point3d pEnd = trim.PointAtEnd;
        bool alongIsU = side is SurfaceBoundarySide.SouthVMin or SurfaceBoundarySide.NorthVMax;
        Interval dom = alongIsU ? underlying.Domain(0) : underlying.Domain(1);
        double domLen = dom.Length;
        if (domLen <= 1e-12)
            return false;

        double span = alongIsU ? System.Math.Abs(pEnd.X - pStart.X) : System.Math.Abs(pEnd.Y - pStart.Y);
        return span >= domLen * 0.999;
    }
}
