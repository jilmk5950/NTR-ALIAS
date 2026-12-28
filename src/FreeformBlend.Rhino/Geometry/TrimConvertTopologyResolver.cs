using System;
using System.Collections.Generic;
using FreeformBlend.Core.TrimConvert;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// One validated trimmed 2D/3D segment belonging to a logical side of a 4-sided BrepFace.
/// Both Trim2d and Edge3d are oriented consistently from start to end along the logical side.
/// </summary>
internal sealed class TrimSideSegment : IDisposable
{
    public required Curve Trim2d { get; init; }
    public required Curve Edge3d { get; init; }
    public required double Length3d { get; init; }

    public void Dispose()
    {
        Trim2d.Dispose();
        Edge3d.Dispose();
    }
}

/// <summary>
/// One logical side chain (possibly composed of multiple G1-merged trims) of a 4-sided face.
/// </summary>
internal sealed class TrimLogicalSide : IDisposable
{
    public required List<TrimSideSegment> Segments { get; init; }
    public required Curve Joined3dCurve { get; init; }
    public required double TotalLength3d { get; init; }

    public Point2d StartUv
    {
        get
        {
            Point3d p = Segments[0].Trim2d.PointAtStart;
            return new Point2d(p.X, p.Y);
        }
    }

    public Point2d EndUv
    {
        get
        {
            Point3d p = Segments[^1].Trim2d.PointAtEnd;
            return new Point2d(p.X, p.Y);
        }
    }

    public void ReverseInPlace()
    {
        for (int i = 0; i < Segments.Count; i++)
        {
            Segments[i].Trim2d.Reverse();
            Segments[i].Edge3d.Reverse();
        }
        Segments.Reverse();
        Joined3dCurve.Reverse();
    }

    public UvPoint[] SampleUvByArcLength(int count, Surface underlyingSurface, Interval uDom, Interval vDom)
    {
        var result = new UvPoint[count];
        if (Segments.Count == 0)
            return result;

        // Build a unified dense 3D arc-length table directly on Trim2d evaluated through underlyingSurface,
        // avoiding speed mismatch artifacts between Trim2d and Edge3d parameterizations.
        int segSamples = Math.Clamp((int)Math.Ceiling(256.0 / Segments.Count), 64, 256);
        var cumLen = new List<double>(Segments.Count * segSamples + 1);
        var uvTable = new List<UvPoint>(Segments.Count * segSamples + 1);

        double runningLen = 0.0;
        Point3d prevPt = Point3d.Unset;

        for (int s = 0; s < Segments.Count; s++)
        {
            Curve trim2d = Segments[s].Trim2d;
            Interval dom2d = trim2d.Domain;
            int startK = (s == 0) ? 0 : 1;

            for (int k = startK; k <= segSamples; k++)
            {
                double t2d = dom2d.ParameterAt((double)k / segSamples);
                Point3d uv3 = trim2d.PointAt(t2d);
                UvPoint uv = ClampUv(new Point2d(uv3.X, uv3.Y), uDom, vDom);
                Point3d pt3 = underlyingSurface.PointAt(uv.U, uv.V);

                if (prevPt.IsValid)
                {
                    double step = prevPt.DistanceTo(pt3);
                    if (double.IsFinite(step))
                        runningLen += step;
                }

                cumLen.Add(runningLen);
                uvTable.Add(uv);
                prevPt = pt3;
            }
        }

        double total = cumLen[^1];
        if (uvTable.Count < 2 || total <= 1e-12)
        {
            for (int k = 0; k < count; k++)
            {
                double frac = (double)k / (count - 1);
                result[k] = uvTable.Count >= 2
                    ? new UvPoint(
                        uvTable[0].U + frac * (uvTable[^1].U - uvTable[0].U),
                        uvTable[0].V + frac * (uvTable[^1].V - uvTable[0].V))
                    : ClampUv(StartUv, uDom, vDom);
            }
            return result;
        }

        result[0] = uvTable[0];
        result[count - 1] = uvTable[^1];

        int cursor = 0;
        for (int k = 1; k < count - 1; k++)
        {
            double target = total * ((double)k / (count - 1));
            while (cursor < cumLen.Count - 2 && cumLen[cursor + 1] < target)
                cursor++;

            double l0 = cumLen[cursor];
            double l1 = cumLen[cursor + 1];
            double denom = l1 - l0;
            double alpha = denom > 1e-15 ? Math.Clamp((target - l0) / denom, 0.0, 1.0) : 0.0;

            UvPoint a = uvTable[cursor];
            UvPoint b = uvTable[cursor + 1];
            result[k] = new UvPoint(
                Math.Clamp(a.U + alpha * (b.U - a.U), uDom.Min, uDom.Max),
                Math.Clamp(a.V + alpha * (b.V - a.V), vDom.Min, vDom.Max));
        }

        return result;
    }

    private static UvPoint ClampUv(Point2d uv, Interval uDom, Interval vDom) =>
        new(
            Math.Clamp(uv.X, uDom.Min, uDom.Max),
            Math.Clamp(uv.Y, vDom.Min, vDom.Max));

    public void Dispose()
    {
        foreach (TrimSideSegment seg in Segments)
            seg.Dispose();
        Segments.Clear();
        Joined3dCurve.Dispose();
    }
}

/// <summary>
/// Validated 4-sided trimmed BrepFace target ready for Trim Convert reconstruction and deviation evaluation.
/// </summary>
public sealed class ResolvedTrimFaceTarget : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required int FaceIndex { get; init; }
    public required bool IsPolysurfaceSubFace { get; init; }
    public required ObjectAttributes SourceAttributes { get; init; }
    public required Brep SourceFaceBrep { get; init; }
    public required Surface UnderlyingSurface { get; init; }
    /// <summary>Logical 3D boundary curves ordered [0]=South, [1]=North, [2]=West, [3]=East.</summary>
    public required Curve[] Side3dCurves { get; init; }
    /// <summary>Corner 3D points ordered [0]=SW, [1]=SE, [2]=NE, [3]=NW.</summary>
    public required Point3d[] Corners { get; init; }
    public required int InitialUDegree { get; init; }
    public required int InitialVDegree { get; init; }
    public required double CharacteristicSize { get; init; }
    public required bool SourceOrientationReversed { get; init; }

    internal TrimLogicalSide SouthSide { get; init; } = null!;
    internal TrimLogicalSide NorthSide { get; init; } = null!;
    internal TrimLogicalSide WestSide { get; init; } = null!;
    internal TrimLogicalSide EastSide { get; init; } = null!;

    /// <summary>
    /// Samples all 4 logical sides in underlying (u, v) space by 3D arc length and snaps corners
    /// so Coons transfinite interpolation receives strictly watertight boundary UV arrays.
    /// </summary>
    public TrimConvertBoundaryUv SampleBoundaryUv(int nu, int nv)
    {
        Interval uDom = UnderlyingSurface.Domain(0);
        Interval vDom = UnderlyingSurface.Domain(1);

        UvPoint[] south = SouthSide.SampleUvByArcLength(nu, UnderlyingSurface, uDom, vDom);
        UvPoint[] north = NorthSide.SampleUvByArcLength(nu, UnderlyingSurface, uDom, vDom);
        UvPoint[] west = WestSide.SampleUvByArcLength(nv, UnderlyingSurface, uDom, vDom);
        UvPoint[] east = EastSide.SampleUvByArcLength(nv, UnderlyingSurface, uDom, vDom);

        // Snap corners explicitly to prevent floating-point drift between adjacent trims.
        UvPoint sw = Average(south[0], west[0]);
        UvPoint se = Average(south[nu - 1], east[0]);
        UvPoint nw = Average(north[0], west[nv - 1]);
        UvPoint ne = Average(north[nu - 1], east[nv - 1]);

        south[0] = sw;
        west[0] = sw;
        south[nu - 1] = se;
        east[0] = se;
        north[0] = nw;
        west[nv - 1] = nw;
        north[nu - 1] = ne;
        east[nv - 1] = ne;

        return new TrimConvertBoundaryUv
        {
            South = south,
            North = north,
            West = west,
            East = east
        };
    }

    private static UvPoint Average(UvPoint a, UvPoint b) => new(0.5 * (a.U + b.U), 0.5 * (a.V + b.V));

    public void Dispose()
    {
        SourceAttributes.Dispose();
        SourceFaceBrep.Dispose();
        UnderlyingSurface.Dispose();
        SouthSide.Dispose();
        NorthSide.Dispose();
        WestSide.Dispose();
        EastSide.Dispose();
    }
}

/// <summary>
/// Resolves a Rhino ObjRef into a validated 4-sided trimmed BrepFace with exact 2D trim chains
/// aligned to the underlying surface U/V directions (never relying on Surface.ClosestPoint).
/// </summary>
public static class TrimConvertTopologyResolver
{
    private const double CornerAngleThresholdDeg = 15.0;

    public static bool TryResolve(
        RhinoDoc doc,
        ObjRef objRef,
        out ResolvedTrimFaceTarget? target,
        out string error)
    {
        target = null;
        error = string.Empty;

        if (doc is null || objRef is null)
        {
            error = "Invalid object reference.";
            return false;
        }

        RhinoObject? rhObj = objRef.Object();
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Referenced object no longer exists.";
            return false;
        }

        Brep? parentBrep = null;
        bool ownsParentBrep = false;
        int faceIndex = -1;

        try
        {
            BrepFace? pickedFace = objRef.Face();
            if (pickedFace is not null)
            {
                parentBrep = pickedFace.Brep;
                faceIndex = pickedFace.FaceIndex;
            }
            else if (RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? resolvedBrep, out bool owns))
            {
                parentBrep = resolvedBrep;
                ownsParentBrep = owns;
                if (parentBrep is not null && parentBrep.Faces.Count == 1)
                    faceIndex = 0;
            }

            if (parentBrep is null || !parentBrep.IsValid || parentBrep.Faces.Count == 0)
            {
                error = "Selected object is not a valid surface or Brep.";
                return false;
            }

            if (faceIndex < 0 || faceIndex >= parentBrep.Faces.Count)
            {
                error = "Pick a single face of the polysurface (sub-object face selection).";
                return false;
            }

            BrepFace face = parentBrep.Faces[faceIndex];
            bool isPolysurfaceSubFace = parentBrep.Faces.Count > 1;

            if (face.IsSurface)
            {
                error = "Selected face is already an untrimmed natural surface; Trim Convert only accepts trimmed surfaces.";
                return false;
            }

            if (face.Loops.Count != 1)
            {
                error = "Trimmed face contains inner hole loop(s); only single outer-loop 4-sided faces are supported.";
                return false;
            }

            BrepLoop? outerLoop = face.OuterLoop;
            if (outerLoop is null || outerLoop.Trims.Count == 0)
            {
                error = "Face has no valid outer trim loop.";
                return false;
            }

            Surface? baseSrf = face.UnderlyingSurface();
            if (baseSrf is null)
            {
                error = "Face has no valid underlying surface.";
                return false;
            }

            Surface clonedSrf = baseSrf.Duplicate() as Surface ?? throw new InvalidOperationException("Failed to clone underlying surface.");
            double tol = Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
            double minEdgeLen = Math.Max(tol * 0.5, 1e-6);

            var loopSegments = new List<TrimSideSegment>(outerLoop.Trims.Count);
            try
            {
                foreach (BrepTrim? trim in outerLoop.Trims)
                {
                    if (trim is null)
                        continue;

                    if (trim.TrimType == BrepTrimType.Seam)
                    {
                        error = "Trimmed face crosses a closed surface seam; only open 4-sided regions are supported.";
                        return false;
                    }

                    if (trim.TrimType == BrepTrimType.Singular)
                        continue;

                    BrepEdge? edge = trim.Edge;
                    if (edge is null)
                        continue;

                    double edgeLen = edge.GetLength();
                    if (edgeLen < minEdgeLen)
                        continue;

                    Curve? c2d = trim.DuplicateCurve();
                    Curve? c3d = edge.DuplicateCurve();
                    if (c2d is null || c3d is null)
                    {
                        c2d?.Dispose();
                        c3d?.Dispose();
                        continue;
                    }

                    // Ensure 3D edge direction strictly matches 2D trim direction.
                    Point3d uvStart = c2d.PointAtStart;
                    Point3d pFromTrim = clonedSrf.PointAt(uvStart.X, uvStart.Y);
                    if (pFromTrim.DistanceTo(c3d.PointAtEnd) < pFromTrim.DistanceTo(c3d.PointAtStart))
                        c3d.Reverse();

                    loopSegments.Add(new TrimSideSegment
                    {
                        Trim2d = c2d,
                        Edge3d = c3d,
                        Length3d = edgeLen
                    });
                }

                if (loopSegments.Count < 4)
                {
                    error = $"Selected face has fewer than 4 sides ({loopSegments.Count} found); Trim Convert requires a 4-sided region.";
                    return false;
                }

                List<TrimLogicalSide>? logicalSides = BuildFourLogicalSides(loopSegments, out error);
                if (logicalSides is null)
                {
                    clonedSrf.Dispose();
                    return false;
                }

                // Ownership transferred to logicalSides.
                loopSegments.Clear();

                AlignLogicalSidesToUv(
                    clonedSrf,
                    face,
                    logicalSides,
                    out TrimLogicalSide south,
                    out TrimLogicalSide north,
                    out TrimLogicalSide west,
                    out TrimLogicalSide east);

                Point3d sw = south.Joined3dCurve.PointAtStart;
                Point3d se = south.Joined3dCurve.PointAtEnd;
                Point3d nw = north.Joined3dCurve.PointAtStart;
                Point3d ne = north.Joined3dCurve.PointAtEnd;

                double charSize = 0.25 * (
                    south.TotalLength3d + north.TotalLength3d + west.TotalLength3d + east.TotalLength3d);
                charSize = Math.Max(charSize, 1e-3);

                bool anyNonLinear =
                    !south.Joined3dCurve.IsLinear(tol * 2.0) ||
                    !north.Joined3dCurve.IsLinear(tol * 2.0) ||
                    !west.Joined3dCurve.IsLinear(tol * 2.0) ||
                    !east.Joined3dCurve.IsLinear(tol * 2.0);

                int initUDeg = Math.Clamp(clonedSrf.Degree(0), 1, 5);
                int initVDeg = Math.Clamp(clonedSrf.Degree(1), 1, 5);
                if (anyNonLinear)
                {
                    initUDeg = Math.Max(initUDeg, 3);
                    initVDeg = Math.Max(initVDeg, 3);
                }

                Brep? faceBrep = face.DuplicateFace(duplicateMeshes: false);
                if (faceBrep is null || !faceBrep.IsValid || faceBrep.Faces.Count != 1)
                {
                    faceBrep?.Dispose();
                    south.Dispose();
                    north.Dispose();
                    west.Dispose();
                    east.Dispose();
                    clonedSrf.Dispose();
                    error = "Failed to extract valid single face geometry.";
                    return false;
                }

                target = new ResolvedTrimFaceTarget
                {
                    ObjectId = rhObj.Id,
                    FaceIndex = faceIndex,
                    IsPolysurfaceSubFace = isPolysurfaceSubFace,
                    SourceAttributes = rhObj.Attributes.Duplicate(),
                    SourceFaceBrep = faceBrep,
                    UnderlyingSurface = clonedSrf,
                    Side3dCurves = [south.Joined3dCurve, north.Joined3dCurve, west.Joined3dCurve, east.Joined3dCurve],
                    Corners = [sw, se, ne, nw],
                    InitialUDegree = initUDeg,
                    InitialVDegree = initVDeg,
                    CharacteristicSize = charSize,
                    SourceOrientationReversed = face.OrientationIsReversed,
                    SouthSide = south,
                    NorthSide = north,
                    WestSide = west,
                    EastSide = east
                };
                return true;
            }
            catch
            {
                clonedSrf.Dispose();
                foreach (TrimSideSegment seg in loopSegments)
                    seg.Dispose();
                throw;
            }
            finally
            {
                foreach (TrimSideSegment seg in loopSegments)
                    seg.Dispose();
            }
        }
        finally
        {
            if (ownsParentBrep)
                parentBrep?.Dispose();
        }
    }

    private static List<TrimLogicalSide>? BuildFourLogicalSides(List<TrimSideSegment> segments, out string error)
    {
        error = string.Empty;
        int n = segments.Count;

        if (n == 4)
        {
            var sides = new List<TrimLogicalSide>(4);
            for (int i = 0; i < 4; i++)
                sides.Add(CreateLogicalSide([segments[i]]));
            return sides;
        }

        // Detect sharp corners (> 15 deg turn angle) between consecutive loop segments.
        var cornerIndices = new List<int>(8);
        for (int i = 0; i < n; i++)
        {
            TrimSideSegment prev = segments[(i - 1 + n) % n];
            TrimSideSegment curr = segments[i];
            Vector3d tPrev = prev.Edge3d.TangentAtEnd;
            Vector3d tCurr = curr.Edge3d.TangentAtStart;
            if (!tPrev.Unitize() || !tCurr.Unitize())
            {
                cornerIndices.Add(i);
                continue;
            }

            double dot = Math.Clamp(Vector3d.Multiply(tPrev, tCurr), -1.0, 1.0);
            double angleDeg = RhinoMath.ToDegrees(Math.Acos(dot));
            if (angleDeg > CornerAngleThresholdDeg)
                cornerIndices.Add(i);
        }

        if (cornerIndices.Count != 4)
        {
            error = $"Selected face has {cornerIndices.Count} corner(s) after merging smooth edges; Trim Convert requires a 4-sided region.";
            return null;
        }

        var merged = new List<TrimLogicalSide>(4);
        for (int c = 0; c < 4; c++)
        {
            int startIdx = cornerIndices[c];
            int endIdx = cornerIndices[(c + 1) % 4];
            var chain = new List<TrimSideSegment>();

            int idx = startIdx;
            while (true)
            {
                chain.Add(segments[idx]);
                idx = (idx + 1) % n;
                if (idx == endIdx)
                    break;
            }

            merged.Add(CreateLogicalSide(chain));
        }

        return merged;
    }

    private static TrimLogicalSide CreateLogicalSide(List<TrimSideSegment> segments)
    {
        double totalLen = 0.0;
        var curves = new Curve[segments.Count];
        for (int i = 0; i < segments.Count; i++)
        {
            totalLen += segments[i].Length3d;
            curves[i] = segments[i].Edge3d;
        }

        Curve joined;
        if (curves.Length == 1)
        {
            joined = curves[0].DuplicateCurve();
        }
        else
        {
            Curve[]? joinedArr = Curve.JoinCurves(curves);
            if (joinedArr is { Length: 1 } && joinedArr[0] is not null)
            {
                joined = joinedArr[0];
            }
            else
            {
                if (joinedArr is not null)
                {
                    foreach (Curve? jc in joinedArr)
                        jc?.Dispose();
                }

                var polyCurve = new PolyCurve();
                foreach (Curve c in curves)
                    polyCurve.Append(c.DuplicateCurve());
                joined = polyCurve;
            }
        }

        return new TrimLogicalSide
        {
            Segments = segments,
            Joined3dCurve = joined,
            TotalLength3d = Math.Max(totalLen, 1e-9)
        };
    }

    private static void AlignLogicalSidesToUv(
        Surface srf,
        BrepFace face,
        List<TrimLogicalSide> loopSides,
        out TrimLogicalSide south,
        out TrimLogicalSide north,
        out TrimLogicalSide west,
        out TrimLogicalSide east)
    {
        // Compute average UV of the 4 corners to evaluate reference Su/Sv directions.
        double uSum = 0.0;
        double vSum = 0.0;
        for (int i = 0; i < 4; i++)
        {
            Point2d p = loopSides[i].StartUv;
            uSum += p.X;
            vSum += p.Y;
        }
        double uMid = 0.25 * uSum;
        double vMid = 0.25 * vSum;

        srf.Evaluate(uMid, vMid, 1, out _, out Vector3d[] ders);
        Vector3d su = ders.Length >= 1 ? ders[0] : Vector3d.XAxis;
        Vector3d sv = ders.Length >= 2 ? ders[1] : Vector3d.YAxis;
        if (!su.Unitize()) su = Vector3d.XAxis;
        if (!sv.Unitize()) sv = Vector3d.YAxis;

        // Loop order: [0] -> [1] -> [2] -> [3] -> [0]. Pair (0,2) vs (1,3).
        Vector3d d0 = ChordUnit(loopSides[0].Joined3dCurve);
        Vector3d d1 = ChordUnit(loopSides[1].Joined3dCurve);
        Vector3d d2 = ChordUnit(loopSides[2].Joined3dCurve);
        Vector3d d3 = ChordUnit(loopSides[3].Joined3dCurve);

        double scorePair02AsU = (Math.Abs(Vector3d.Multiply(d0, su)) + Math.Abs(Vector3d.Multiply(d2, su)))
                              + (Math.Abs(Vector3d.Multiply(d1, sv)) + Math.Abs(Vector3d.Multiply(d3, sv)));
        double scorePair13AsU = (Math.Abs(Vector3d.Multiply(d1, su)) + Math.Abs(Vector3d.Multiply(d3, su)))
                              + (Math.Abs(Vector3d.Multiply(d0, sv)) + Math.Abs(Vector3d.Multiply(d2, sv)));

        TrimLogicalSide uSideA;
        TrimLogicalSide uSideB;
        TrimLogicalSide vSideA;
        TrimLogicalSide vSideB;

        if (scorePair02AsU >= scorePair13AsU)
        {
            uSideA = loopSides[0];
            uSideB = loopSides[2];
            vSideA = loopSides[3];
            vSideB = loopSides[1];
        }
        else
        {
            uSideA = loopSides[1];
            uSideB = loopSides[3];
            vSideA = loopSides[0];
            vSideB = loopSides[2];
        }

        // Choose South as the U-side with lower average V-parameter coordinate.
        double vA = 0.5 * (uSideA.StartUv.Y + uSideA.EndUv.Y);
        double vB = 0.5 * (uSideB.StartUv.Y + uSideB.EndUv.Y);
        if (vA <= vB)
        {
            south = uSideA;
            north = uSideB;
        }
        else
        {
            south = uSideB;
            north = uSideA;
        }

        // Orient South along +Su so South goes SW -> SE.
        if (Vector3d.Multiply(ChordUnit(south.Joined3dCurve), su) < 0.0)
            south.ReverseInPlace();

        Point3d sw3 = south.Joined3dCurve.PointAtStart;
        Point3d se3 = south.Joined3dCurve.PointAtEnd;

        // Identify West (connected to SW) and East (connected to SE).
        double dSideAToSw = MinEndpointDistance(vSideA.Joined3dCurve, sw3);
        double dSideBToSw = MinEndpointDistance(vSideB.Joined3dCurve, sw3);
        if (dSideAToSw <= dSideBToSw)
        {
            west = vSideA;
            east = vSideB;
        }
        else
        {
            west = vSideB;
            east = vSideA;
        }

        // Orient West to start at SW (SW -> NW), East to start at SE (SE -> NE).
        if (west.Joined3dCurve.PointAtEnd.DistanceTo(sw3) < west.Joined3dCurve.PointAtStart.DistanceTo(sw3))
            west.ReverseInPlace();
        if (east.Joined3dCurve.PointAtEnd.DistanceTo(se3) < east.Joined3dCurve.PointAtStart.DistanceTo(se3))
            east.ReverseInPlace();

        // Orient North to start at NW (NW -> NE).
        Point3d nw3 = west.Joined3dCurve.PointAtEnd;
        if (north.Joined3dCurve.PointAtEnd.DistanceTo(nw3) < north.Joined3dCurve.PointAtStart.DistanceTo(nw3))
            north.ReverseInPlace();
    }

    private static Vector3d ChordUnit(Curve c)
    {
        Vector3d v = c.PointAtEnd - c.PointAtStart;
        if (!v.Unitize())
            return Vector3d.XAxis;
        return v;
    }

    private static double MinEndpointDistance(Curve c, Point3d pt) =>
        Math.Min(c.PointAtStart.DistanceTo(pt), c.PointAtEnd.DistanceTo(pt));
}
