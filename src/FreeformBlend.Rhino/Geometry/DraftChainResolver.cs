using System;
using System.Collections.Generic;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Records a G0 sharp-corner junction between two adjacent G1 sub-chains.
/// </summary>
public readonly record struct DraftCornerJunction(
    int SubChainA,
    int SubChainB,
    Point3d CornerPoint);

/// <summary>
/// Representative 3D frame on the input chain used to anchor viewport manipulators
/// (length/angle arrows and pull-vector indicator).
/// </summary>
public readonly record struct DraftManipulatorAnchor(
    Point3d Origin,
    Vector3d Tangent,
    Vector3d Normal,
    Vector3d Cross);

/// <summary>
/// One connected component (disjoint chain) resolved independently so G0 corner detection,
/// closed-loop classification, and per-chain flipping never bleed across disconnected curves.
/// </summary>
public sealed class ResolvedDraftComponent
{
    public int ChainIndex { get; init; }
    public required IReadOnlyList<DraftSubChainInput> SubChains { get; init; }
    public required IReadOnlyList<DraftCornerJunction> CornerJunctions { get; init; }
    public bool IsClosedLoop { get; init; }
    public bool AllHaveSupportSurface { get; init; }
    public double TotalLength { get; init; }
    public DraftManipulatorAnchor Anchor { get; init; }
}

/// <summary>
/// Resolved and sampled input topology for Multi-Surface Draft.
/// </summary>
public sealed class ResolvedDraftChain
{
    public required IReadOnlyList<DraftSubChainInput> SubChains { get; init; }
    public required IReadOnlyList<DraftCornerJunction> CornerJunctions { get; init; }
    public IReadOnlyList<ResolvedDraftComponent> Components { get; init; } = Array.Empty<ResolvedDraftComponent>();
    public int ChainCount => Components.Count > 0 ? Components.Count : 1;
    public bool HasDisjointChains => Components.Count > 1;
    public bool IsClosedLoop { get; init; }
    public bool AllHaveSupportSurface { get; init; }
    public double TotalLength { get; init; }
    public DraftManipulatorAnchor Anchor { get; init; }

    /// <summary>
    /// True when the resolved input contains multiple disjoint chains, multiple G1 sub-chains,
    /// or multiple atomic curve/edge segments (e.g. a PolyCurve, PolylineCurve, or multi-edge chain).
    /// </summary>
    public bool IsMultiSegmentInput =>
        Components.Count > 1 ||
        SubChains.Count > 1 ||
        (SubChains.Count == 1 && SubChains[0].AtomicSegments is { Count: > 1 });
}

/// <summary>
/// Resolves picked <see cref="BoundarySegmentRef"/> lists (single edges, G1 chains, G0 sharp-corner chains,
/// joined PolyCurves/PolylineCurves, closed loops, free curves, and COS) into exploded atomic segments,
/// ordered G1 <see cref="DraftSubChainInput"/> sub-chains, and G0 corner junction metadata.
/// </summary>
public static class DraftChainResolver
{
    /// <summary>Tangent discontinuity threshold in radians (~5 degrees) separating G1 sub-chains at G0 corners.</summary>
    private const double SharpCornerAngleRad = 5.0 * System.Math.PI / 180.0;

    private sealed class AtomicCurveItem : IDisposable
    {
        public required Curve Curve { get; init; }
        public required BoundarySegmentRef SourceRef { get; init; }
        public Brep? SupportBrep { get; init; }
        public bool OwnsSupportBrep { get; init; }
        public int SupportFaceIndex { get; init; } = -1;

        public bool HasSupport =>
            SupportBrep is { Faces.Count: > 0 } &&
            SupportFaceIndex >= 0 &&
            SupportFaceIndex < SupportBrep.Faces.Count;

        public void Dispose()
        {
            Curve.Dispose();
            if (OwnsSupportBrep)
                SupportBrep?.Dispose();
        }
    }

    /// <summary>
    /// Orders, explodes compound curves (PolyCurve/PolylineCurve/internal G0 kinks), partitions at G0 corners,
    /// and samples each G1 sub-chain and its atomic segments into a <see cref="ResolvedDraftChain"/>.
    /// </summary>
    public static bool TryResolve(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> inputSegments,
        out ResolvedDraftChain? resolved,
        out string? errorMessage,
        int sampleCount = 33,
        double rangeStart = 0.0,
        double rangeEnd = 1.0)
    {
        resolved = null;
        errorMessage = null;

        if (doc is null)
        {
            errorMessage = "Active Rhino document is required.";
            return false;
        }

        if (inputSegments is null || inputSegments.Count == 0)
        {
            errorMessage = "At least one input edge or curve is required.";
            return false;
        }

        double gapTol = System.Math.Max(doc.ModelAbsoluteTolerance * 20.0, 0.05);
        List<List<BoundarySegmentRef>> componentGroups = PartitionIntoConnectedComponents(doc, inputSegments, gapTol);
        if (componentGroups.Count == 0)
        {
            errorMessage = "Could not resolve any valid boundary segments from the document.";
            return false;
        }

        var allSubChains = new List<DraftSubChainInput>();
        var allCorners = new List<DraftCornerJunction>();
        var components = new List<ResolvedDraftComponent>(componentGroups.Count);
        bool allHaveSupport = true;
        double grandTotalLength = 0.0;
        int nextGlobalSubChainIndex = 0;

        for (int compIdx = 0; compIdx < componentGroups.Count; compIdx++)
        {
            var ordered = BoundaryChainSampler.OrderSegments(doc, componentGroups[compIdx], out Curve? joinedRaw);
            joinedRaw?.Dispose();

            if (ordered.Count == 0)
            {
                errorMessage = "Could not resolve any valid boundary segments from the document.";
                return false;
            }

            var atoms = new List<AtomicCurveItem>();
            try
            {
                foreach (var seg in ordered)
                {
                    using Curve? rawCurve = ExtractOrientedCurve(doc, seg);
                    if (rawCurve is null)
                    {
                        errorMessage = "One or more input edges/curves could not be extracted.";
                        return false;
                    }

                    List<Curve> exploded = ExplodeToAtomicCurves(rawCurve, doc.ModelAbsoluteTolerance);
                    foreach (Curve piece in exploded)
                    {
                        ResolveSupportFace(doc, seg.Ref, out Brep? supBrep, out bool ownsSup, out int supFaceIdx);
                        atoms.Add(new AtomicCurveItem
                        {
                            Curve = piece,
                            SourceRef = seg.Ref,
                            SupportBrep = supBrep,
                            OwnsSupportBrep = ownsSup,
                            SupportFaceIndex = supFaceIdx
                        });
                    }
                }

                if (atoms.Count == 0)
                {
                    errorMessage = "No valid curve segments could be extracted.";
                    return false;
                }

                double closedTol = System.Math.Max(doc.ModelAbsoluteTolerance * 5.0, 1e-3);
                Point3d chainStart = atoms[0].Curve.PointAtStart;
                Point3d chainEnd = atoms[^1].Curve.PointAtEnd;
                bool compClosedLoop = atoms.Count == 1
                    ? (atoms[0].Curve.IsClosed || chainStart.DistanceTo(chainEnd) <= closedTol)
                    : chainStart.DistanceTo(chainEnd) <= closedTol;

                // Modify Range arc-length trimming (single open chain only), applied before G0 corner splitting
                // so out-of-range corners are dropped automatically and exact non-rational segments stay locked.
                if (componentGroups.Count == 1 && !compClosedLoop && (rangeStart > 1e-4 || rangeEnd < 1.0 - 1e-4))
                    TrimAtomsToArcLengthRange(atoms, rangeStart, rangeEnd);

                // Partition exploded atomic curves into contiguous G1 sub-chains split at G0 sharp corners (> ~5 deg).
                var subChainAtomGroups = new List<List<AtomicCurveItem>>();
                var junctionPoints = new List<Point3d>();
                var currentGroup = new List<AtomicCurveItem> { atoms[0] };

                for (int i = 0; i < atoms.Count - 1; i++)
                {
                    Vector3d tanOut = atoms[i].Curve.TangentAtEnd;
                    Vector3d tanIn = atoms[i + 1].Curve.TangentAtStart;
                    bool isSharpCorner = !tanOut.Unitize() || !tanIn.Unitize() ||
                        Vector3d.VectorAngle(tanOut, tanIn) > SharpCornerAngleRad;

                    if (isSharpCorner)
                    {
                        subChainAtomGroups.Add(currentGroup);
                        junctionPoints.Add(0.5 * (atoms[i].Curve.PointAtEnd + atoms[i + 1].Curve.PointAtStart));
                        currentGroup = new List<AtomicCurveItem> { atoms[i + 1] };
                    }
                    else
                    {
                        currentGroup.Add(atoms[i + 1]);
                    }
                }
                subChainAtomGroups.Add(currentGroup);

                int subChainBaseOffset = nextGlobalSubChainIndex;
                var compCorners = new List<DraftCornerJunction>(junctionPoints.Count + 1);
                for (int i = 0; i < junctionPoints.Count; i++)
                    compCorners.Add(new DraftCornerJunction(subChainBaseOffset + i, subChainBaseOffset + i + 1, junctionPoints[i]));

                // Check closing junction when a closed loop was split into 2+ G1 sub-chains.
                if (compClosedLoop && subChainAtomGroups.Count >= 2)
                {
                    Vector3d tanLast = atoms[^1].Curve.TangentAtEnd;
                    Vector3d tanFirst = atoms[0].Curve.TangentAtStart;
                    bool closingCorner = !tanLast.Unitize() || !tanFirst.Unitize() ||
                        Vector3d.VectorAngle(tanLast, tanFirst) > SharpCornerAngleRad;

                    if (closingCorner)
                    {
                        Point3d closePt = 0.5 * (chainEnd + chainStart);
                        compCorners.Add(new DraftCornerJunction(
                            subChainBaseOffset + subChainAtomGroups.Count - 1,
                            subChainBaseOffset,
                            closePt));
                    }
                }

                // Compute cumulative arc length across all exploded atoms in this component for exact global U mapping.
                double compTotalLen = 0.0;
                for (int i = 0; i < atoms.Count; i++)
                    compTotalLen += System.Math.Max(atoms[i].Curve.GetLength(), 1e-6);
                if (compTotalLen <= 1e-9) compTotalLen = 1.0;

                var compSubChains = new List<DraftSubChainInput>(subChainAtomGroups.Count);
                bool compAllSupport = true;
                double cumArc = 0.0;

                for (int i = 0; i < subChainAtomGroups.Count; i++)
                {
                    List<AtomicCurveItem> group = subChainAtomGroups[i];
                    bool groupHasSupport = true;
                    double groupLen = 0.0;
                    foreach (var atom in group)
                    {
                        groupLen += System.Math.Max(atom.Curve.GetLength(), 1e-6);
                        if (!atom.HasSupport)
                        {
                            groupHasSupport = false;
                            compAllSupport = false;
                            allHaveSupport = false;
                        }
                    }

                    double gStart = System.Math.Clamp(cumArc / compTotalLen, 0.0, 1.0);
                    double gEnd = System.Math.Clamp((cumArc + groupLen) / compTotalLen, gStart, 1.0);
                    cumArc += groupLen;

                    bool subChainClosed = compClosedLoop && subChainAtomGroups.Count == 1;
                    int globalSubIdx = nextGlobalSubChainIndex++;
                    DraftSubChainInput subChainInput = BuildSubChainInput(
                        group,
                        chainIndex: compIdx,
                        subChainIndex: globalSubIdx,
                        isClosedLoop: subChainClosed,
                        hasSupportSurface: groupHasSupport,
                        baseSampleCount: sampleCount,
                        globalUStart: gStart,
                        globalUEnd: gEnd);

                    compSubChains.Add(subChainInput);
                }

                DraftManipulatorAnchor compAnchor = ComputeAnchor(compSubChains[0].Samples);
                components.Add(new ResolvedDraftComponent
                {
                    ChainIndex = compIdx,
                    SubChains = compSubChains,
                    CornerJunctions = compCorners,
                    IsClosedLoop = compClosedLoop,
                    AllHaveSupportSurface = compAllSupport,
                    TotalLength = compTotalLen,
                    Anchor = compAnchor
                });

                allSubChains.AddRange(compSubChains);
                allCorners.AddRange(compCorners);
                grandTotalLength += compTotalLen;
            }
            catch (Exception ex)
            {
                errorMessage = ex.Message;
                return false;
            }
            finally
            {
                foreach (var atom in atoms)
                    atom.Dispose();
            }
        }

        if (components.Count == 0 || allSubChains.Count == 0)
        {
            errorMessage = "No valid curve segments could be extracted.";
            return false;
        }

        resolved = new ResolvedDraftChain
        {
            SubChains = allSubChains,
            CornerJunctions = allCorners,
            Components = components,
            IsClosedLoop = components.Count == 1 && components[0].IsClosedLoop,
            AllHaveSupportSurface = allHaveSupport,
            TotalLength = grandTotalLength,
            Anchor = components[0].Anchor
        };
        return true;
    }

    /// <summary>
    /// Trims a curve to the normalized arc-length interval [rangeStart, rangeEnd] with a minimum gap of 0.02.
    /// </summary>
    public static Curve? TrimCurveByNormalizedArcLength(Curve fullCurve, double rangeStart, double rangeEnd)
    {
        if (fullCurve is null || !fullCurve.IsValid)
            return null;

        double r0 = System.Math.Clamp(rangeStart, 0.0, 0.98);
        double r1 = System.Math.Clamp(rangeEnd, r0 + 0.02, 1.0);
        if (r0 <= 1e-4 && r1 >= 1.0 - 1e-4)
            return fullCurve.DuplicateCurve();

        if (!fullCurve.NormalizedLengthParameter(r0, out double t0))
            t0 = fullCurve.Domain.ParameterAt(r0);
        if (!fullCurve.NormalizedLengthParameter(r1, out double t1))
            t1 = fullCurve.Domain.ParameterAt(r1);

        if (t1 <= t0 + 1e-9)
            return fullCurve.DuplicateCurve();

        Curve? trimmed = fullCurve.Trim(t0, t1);
        return (trimmed is not null && trimmed.IsValid) ? trimmed : fullCurve.DuplicateCurve();
    }

    private static void TrimAtomsToArcLengthRange(List<AtomicCurveItem> atoms, double rangeStart, double rangeEnd)
    {
        if (atoms.Count == 0)
            return;

        double r0 = System.Math.Clamp(rangeStart, 0.0, 0.98);
        double r1 = System.Math.Clamp(rangeEnd, r0 + 0.02, 1.0);

        var lengths = new double[atoms.Count];
        double totalLen = 0.0;
        for (int i = 0; i < atoms.Count; i++)
        {
            lengths[i] = System.Math.Max(atoms[i].Curve.GetLength(), 1e-6);
            totalLen += lengths[i];
        }
        if (totalLen <= 1e-9)
            return;

        double trimStartArc = r0 * totalLen;
        double trimEndArc = r1 * totalLen;
        var trimmedAtoms = new List<AtomicCurveItem>(atoms.Count);
        double cum = 0.0;

        for (int i = 0; i < atoms.Count; i++)
        {
            AtomicCurveItem atom = atoms[i];
            double atomLen = lengths[i];
            double aStart = cum;
            double aEnd = cum + atomLen;
            cum = aEnd;

            if (aEnd <= trimStartArc + 1e-6 || aStart >= trimEndArc - 1e-6)
            {
                atom.Dispose();
                continue;
            }

            double keepStart = System.Math.Max(aStart, trimStartArc);
            double keepEnd = System.Math.Min(aEnd, trimEndArc);

            if (keepStart > aStart + 1e-6 || keepEnd < aEnd - 1e-6)
            {
                double f0 = System.Math.Clamp((keepStart - aStart) / atomLen, 0.0, 1.0);
                double f1 = System.Math.Clamp((keepEnd - aStart) / atomLen, f0, 1.0);

                if (!atom.Curve.NormalizedLengthParameter(f0, out double t0))
                    t0 = atom.Curve.Domain.ParameterAt(f0);
                if (!atom.Curve.NormalizedLengthParameter(f1, out double t1))
                    t1 = atom.Curve.Domain.ParameterAt(f1);

                Curve? subCrv = t1 > t0 + 1e-9 ? atom.Curve.Trim(t0, t1) : null;
                if (subCrv is not null && subCrv.IsValid && subCrv.GetLength() > 1e-6)
                {
                    trimmedAtoms.Add(new AtomicCurveItem
                    {
                        Curve = subCrv,
                        SourceRef = atom.SourceRef,
                        SupportBrep = atom.SupportBrep,
                        OwnsSupportBrep = atom.OwnsSupportBrep,
                        SupportFaceIndex = atom.SupportFaceIndex
                    });
                    // Dispose only the old curve; SupportBrep ownership transferred to the trimmed replacement.
                    atom.Curve.Dispose();
                }
                else
                {
                    subCrv?.Dispose();
                    atom.Dispose();
                }
            }
            else
            {
                trimmedAtoms.Add(atom);
            }
        }

        if (trimmedAtoms.Count > 0)
        {
            atoms.Clear();
            atoms.AddRange(trimmedAtoms);
        }
    }

    private static List<List<BoundarySegmentRef>> PartitionIntoConnectedComponents(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> inputSegments,
        double gapTol)
    {
        var validRefs = new List<BoundarySegmentRef>(inputSegments.Count);
        var starts = new List<Point3d>(inputSegments.Count);
        var ends = new List<Point3d>(inputSegments.Count);

        foreach (var seg in inputSegments)
        {
            using Curve? crv = BoundaryChainSampler.ExtractCurveFromSegment(doc, seg);
            if (crv is null || !crv.IsValid)
                continue;

            validRefs.Add(seg);
            starts.Add(crv.PointAtStart);
            ends.Add(crv.PointAtEnd);
        }

        int n = validRefs.Count;
        if (n == 0)
            return new List<List<BoundarySegmentRef>>();
        if (n == 1)
            return new List<List<BoundarySegmentRef>> { validRefs };

        var parent = new int[n];
        for (int i = 0; i < n; i++)
            parent[i] = i;

        int Find(int x)
        {
            while (parent[x] != x)
            {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        }

        void Union(int a, int b)
        {
            int ra = Find(a);
            int rb = Find(b);
            if (ra == rb) return;
            if (ra < rb) parent[rb] = ra;
            else parent[ra] = rb;
        }

        for (int i = 0; i < n; i++)
        {
            for (int j = i + 1; j < n; j++)
            {
                double d = System.Math.Min(
                    System.Math.Min(starts[i].DistanceTo(starts[j]), starts[i].DistanceTo(ends[j])),
                    System.Math.Min(ends[i].DistanceTo(starts[j]), ends[i].DistanceTo(ends[j])));
                if (d <= gapTol)
                    Union(i, j);
            }
        }

        var groups = new List<List<BoundarySegmentRef>>();
        var rootToGroup = new Dictionary<int, List<BoundarySegmentRef>>();
        for (int i = 0; i < n; i++)
        {
            int root = Find(i);
            if (!rootToGroup.TryGetValue(root, out var list))
            {
                list = new List<BoundarySegmentRef>();
                rootToGroup[root] = list;
                groups.Add(list);
            }
            list.Add(validRefs[i]);
        }

        return groups;
    }

    /// <summary>
    /// Builds a single oriented PolyCurve spine spanning global normalized arc-length u in [0, 1]
    /// across all ordered input segments (used for Shift+Click station insertion and Osnap base-dot sliding).
    /// </summary>
    public static bool BuildGlobalSpineCurve(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> inputSegments,
        out Curve? spineCurve)
    {
        spineCurve = null;
        if (doc is null || inputSegments is null || inputSegments.Count == 0)
            return false;

        var ordered = BoundaryChainSampler.OrderSegments(doc, inputSegments, out Curve? joinedRaw);
        joinedRaw?.Dispose();
        if (ordered.Count == 0)
            return false;

        var poly = new PolyCurve();
        try
        {
            foreach (var seg in ordered)
            {
                using Curve? c = ExtractOrientedCurve(doc, seg);
                if (c is not null && c.IsValid)
                    poly.AppendSegment(c.DuplicateCurve());
            }

            if (poly.SegmentCount == 0)
            {
                poly.Dispose();
                return false;
            }

            spineCurve = poly;
            return true;
        }
        catch
        {
            poly.Dispose();
            return false;
        }
    }

    private static DraftSubChainInput BuildSubChainInput(
        List<AtomicCurveItem> group,
        int chainIndex,
        int subChainIndex,
        bool isClosedLoop,
        bool hasSupportSurface,
        int baseSampleCount,
        double globalUStart,
        double globalUEnd)
    {
        if (group.Count == 1)
            return SampleSingleAtomicCurve(group[0], chainIndex, subChainIndex, isClosedLoop, baseSampleCount, globalUStart, globalUEnd);

        // Multi-segment G1 sub-chain:
        // 1. Sample each atomic segment independently (with its exact curve structure) for Multiple Surfaces mode.
        var lengths = new double[group.Count];
        double totalLen = 0.0;
        for (int k = 0; k < group.Count; k++)
        {
            lengths[k] = System.Math.Max(group[k].Curve.GetLength(), 1e-6);
            totalLen += lengths[k];
        }
        if (totalLen <= 1e-9) totalLen = 1.0;

        double gSpan = globalUEnd - globalUStart;
        var atomicInputs = new List<DraftSubChainInput>(group.Count);
        double atomCum = 0.0;
        for (int k = 0; k < group.Count; k++)
        {
            double aStart = globalUStart + (atomCum / totalLen) * gSpan;
            atomCum += lengths[k];
            double aEnd = globalUStart + (atomCum / totalLen) * gSpan;
            atomicInputs.Add(SampleSingleAtomicCurve(group[k], chainIndex, subChainIndex, isClosedLoop: false, baseSampleCount, aStart, aEnd));
        }

        // 2. Also sample the unified G1 chain densely for Single Surface mode & segment break fractions.

        var breakFracs = new double[group.Count - 1];
        double cum = 0.0;
        for (int k = 0; k < group.Count - 1; k++)
        {
            cum += lengths[k];
            breakFracs[k] = System.Math.Clamp(cum / totalLen, 1e-4, 1.0 - 1e-4);
        }

        int combinedCount = System.Math.Clamp(System.Math.Max(baseSampleCount, group.Count * 21), 65, 161);
        var combinedSamples = new EdgeSample[combinedCount];
        Vec3? prevNormal = null;

        for (int i = 0; i < combinedCount; i++)
        {
            double uNorm = (double)i / (combinedCount - 1);
            double targetArc = uNorm * totalLen;

            int segIdx = group.Count - 1;
            double segStartArc = 0.0;
            for (int k = 0; k < group.Count; k++)
            {
                if (targetArc <= segStartArc + lengths[k] || k == group.Count - 1)
                {
                    segIdx = k;
                    break;
                }
                segStartArc += lengths[k];
            }

            double localFrac = System.Math.Clamp((targetArc - segStartArc) / lengths[segIdx], 0.0, 1.0);
            AtomicCurveItem atom = group[segIdx];
            if (!atom.Curve.NormalizedLengthParameter(localFrac, out double t))
                t = atom.Curve.Domain.ParameterAt(localFrac);

            combinedSamples[i] = EvaluateAtomicSample(atom, t, uNorm, ref prevNormal);
        }

        bool isC2AtSeam = isClosedLoop && DetectClosedChainC2Seam(group);

        return new DraftSubChainInput
        {
            Samples = combinedSamples,
            ExactCurve = null,
            ExactDraftCurve = null,
            AtomicSegments = atomicInputs,
            SegmentBreakFractions = breakFracs,
            IsClosedLoop = isClosedLoop,
            IsC2ContinuousAtSeam = isC2AtSeam,
            HasSupportSurface = hasSupportSurface,
            ChainIndex = chainIndex,
            SubChainIndex = subChainIndex,
            GlobalUStart = globalUStart,
            GlobalUEnd = globalUEnd
        };
    }

    private static DraftSubChainInput SampleSingleAtomicCurve(
        AtomicCurveItem atom,
        int chainIndex,
        int subChainIndex,
        bool isClosedLoop,
        int baseSampleCount,
        double globalUStart,
        double globalUEnd)
    {
        DraftExactCurve? exactDraft = TryExtractExactDraftCurve(atom.Curve);
        bool useNativeParam = exactDraft is not null && !exactDraft.IsPeriodicClosed;

        // Always sample densely (>= 65 pts) so Explicit Control fits up to UDegree=9 / MaxSpans=20 remain well-conditioned.
        int effectiveCount = useNativeParam
            ? System.Math.Max(System.Math.Max(baseSampleCount, 65), exactDraft!.ControlPoints.Length * 4 + 1)
            : System.Math.Max(baseSampleCount, 65);

        var samples = new EdgeSample[effectiveCount];
        Interval dom = atom.Curve.Domain;
        Vec3? prevNormal = null;

        for (int i = 0; i < effectiveCount; i++)
        {
            double uNorm = (double)i / (effectiveCount - 1);
            double t;
            if (useNativeParam)
            {
                t = dom.ParameterAt(uNorm);
            }
            else if (!atom.Curve.NormalizedLengthParameter(uNorm, out t))
            {
                t = dom.ParameterAt(uNorm);
            }

            samples[i] = EvaluateAtomicSample(atom, t, uNorm, ref prevNormal);
        }

        bool isC2AtSeam = isClosedLoop && DetectClosedCurveC2Seam(atom.Curve);

        return new DraftSubChainInput
        {
            Samples = samples,
            ExactCurve = null,
            ExactDraftCurve = exactDraft,
            AtomicSegments = null,
            SegmentBreakFractions = null,
            IsClosedLoop = isClosedLoop,
            IsC2ContinuousAtSeam = isC2AtSeam,
            HasSupportSurface = atom.HasSupport,
            ChainIndex = chainIndex,
            SubChainIndex = subChainIndex,
            GlobalUStart = globalUStart,
            GlobalUEnd = globalUEnd
        };
    }

    private static DraftExactCurve? TryExtractExactDraftCurve(Curve curve)
    {
        using NurbsCurve? nc = curve.ToNurbsCurve();
        if (nc is null || nc.IsRational || nc.Degree < 1 || nc.Points.Count <= nc.Degree)
            return null;

        int degree = nc.Degree;
        int nCtrl = nc.Points.Count;
        bool isPeriodic = nc.IsPeriodic;

        // Build full NURBS Book clamped knot vector (length nCtrl + degree + 1) from openNURBS knots (nCtrl + degree - 1).
        if (nc.Knots.Count != nCtrl + degree - 1)
            return null;

        var fullKnots = new double[nCtrl + degree + 1];
        fullKnots[0] = nc.Knots[0];
        for (int i = 0; i < nc.Knots.Count; i++)
            fullKnots[i + 1] = nc.Knots[i];
        fullKnots[^1] = nc.Knots[^1];

        // Verify clamped ends before normalizing.
        double kStart = fullKnots[degree];
        double kEnd = fullKnots[nCtrl];
        if (kEnd - kStart <= 1e-12)
            return null;

        double[] normalizedKnots = BSplineBasis.NormalizeKnots(fullKnots, degree, nCtrl, out _, out _);
        var ctrlPts = new Vec3[nCtrl];
        for (int i = 0; i < nCtrl; i++)
        {
            Point3d pt = nc.Points[i].Location;
            ctrlPts[i] = new Vec3(pt.X, pt.Y, pt.Z);
        }

        return new DraftExactCurve
        {
            Degree = degree,
            Knots = normalizedKnots,
            ControlPoints = ctrlPts,
            IsPeriodicClosed = isPeriodic
        };
    }

    private static bool DetectClosedCurveC2Seam(Curve curve)
    {
        if (curve.IsPeriodic || curve.IsCircle())
            return true;

        Vector3d t0 = curve.TangentAtStart;
        Vector3d t1 = curve.TangentAtEnd;
        if (!t0.Unitize() || !t1.Unitize() || Vector3d.VectorAngle(t0, t1) > 1.0 * System.Math.PI / 180.0)
            return false;

        Vector3d k0 = curve.CurvatureAt(curve.Domain.T0);
        Vector3d k1 = curve.CurvatureAt(curve.Domain.T1);
        double maxK = System.Math.Max(k0.Length, k1.Length);
        double diff = (k0 - k1).Length;
        return diff <= System.Math.Max(1e-3, maxK * 0.05);
    }

    private static bool DetectClosedChainC2Seam(List<AtomicCurveItem> group)
    {
        if (group.Count == 0)
            return false;
        Curve first = group[0].Curve;
        Curve last = group[^1].Curve;

        Vector3d tStart = first.TangentAtStart;
        Vector3d tEnd = last.TangentAtEnd;
        if (!tStart.Unitize() || !tEnd.Unitize() || Vector3d.VectorAngle(tStart, tEnd) > 1.0 * System.Math.PI / 180.0)
            return false;

        Vector3d kStart = first.CurvatureAt(first.Domain.T0);
        Vector3d kEnd = last.CurvatureAt(last.Domain.T1);
        double maxK = System.Math.Max(kStart.Length, kEnd.Length);
        double diff = (kStart - kEnd).Length;
        return diff <= System.Math.Max(1e-3, maxK * 0.05);
    }

    private static EdgeSample EvaluateAtomicSample(
        AtomicCurveItem atom,
        double t,
        double uNorm,
        ref Vec3? prevNormal)
    {
        Point3d pt = atom.Curve.PointAt(t);
        Vector3d tan = atom.Curve.TangentAt(t);
        if (!tan.Unitize())
            tan = Vector3d.XAxis;

        bool hasSurface = false;
        Vec3 surfaceNormal = Vec3.ZAxis;
        Vec3 crossTangent = Vec3.YAxis;

        if (atom.HasSupport)
        {
            BrepFace face = atom.SupportBrep!.Faces[atom.SupportFaceIndex];
            if (face.ClosestPoint(pt, out double u, out double v))
            {
                Vector3d n = face.NormalAt(u, v);
                if (n.IsValid && n.Unitize())
                {
                    var nVec = new Vec3(n.X, n.Y, n.Z);
                    if (prevNormal.HasValue && Vec3.Dot(nVec, prevNormal.Value) < 0.0)
                        nVec = -nVec;
                    prevNormal = nVec;
                    surfaceNormal = nVec;
                    hasSurface = true;

                    var tVec = new Vec3(tan.X, tan.Y, tan.Z);
                    crossTangent = Vec3.Cross(tVec, nVec).UnitizeOrDefault(Vec3.YAxis);
                }
            }
        }

        return new EdgeSample(
            NormalizedU: uNorm,
            Position: new Vec3(pt.X, pt.Y, pt.Z),
            EdgeTangent: new Vec3(tan.X, tan.Y, tan.Z),
            CrossTangent: crossTangent,
            SurfaceNormal: surfaceNormal,
            KappaEE: 0.0,
            KappaEC: 0.0,
            KappaCC: 0.0,
            HasSurface: hasSurface);
    }

    /// <summary>
    /// Explodes a compound curve (PolyCurve, PolylineCurve, or NURBS curve with interior G0 kinks)
    /// into an ordered list of G1-smooth atomic curves.
    /// </summary>
    private static List<Curve> ExplodeToAtomicCurves(Curve curve, double tolerance)
    {
        var result = new List<Curve>();
        double minLen = System.Math.Max(tolerance * 0.5, 1e-6);

        void Collect(Curve c)
        {
            if (c is PolyCurve poly)
            {
                using var clean = (PolyCurve)poly.DuplicateCurve();
                clean.RemoveNesting();
                Curve[] segs = clean.DuplicateSegments();
                if (segs is { Length: > 0 })
                {
                    foreach (Curve seg in segs)
                    {
                        Collect(seg);
                        seg.Dispose();
                    }
                    return;
                }
            }

            if (c is PolylineCurve || (c.Degree == 1 && c.SpanCount > 1))
            {
                if (c.TryGetPolyline(out Polyline pl) && pl.Count >= 2)
                {
                    for (int k = 0; k < pl.Count - 1; k++)
                    {
                        if (pl[k].DistanceTo(pl[k + 1]) > minLen)
                            result.Add(new LineCurve(pl[k], pl[k + 1]));
                    }
                    return;
                }
            }

            // Split at any interior G0/C1 tangent discontinuities (kinks).
            var kinkParams = new List<double>();
            double t0 = c.Domain.T0;
            double t1 = c.Domain.T1;
            double tCursor = t0;
            int safety = 0;
            while (safety++ < 512 &&
                   c.GetNextDiscontinuity(Continuity.G1_continuous, tCursor, t1, out double tKink))
            {
                if (tKink > t0 + 1e-9 && tKink < t1 - 1e-9)
                    kinkParams.Add(tKink);
                tCursor = tKink;
            }

            if (kinkParams.Count > 0)
            {
                Curve[]? pieces = c.Split(kinkParams);
                if (pieces is { Length: > 0 })
                {
                    foreach (Curve piece in pieces)
                    {
                        if (piece.GetLength() > minLen)
                            result.Add(piece);
                        else
                            piece.Dispose();
                    }
                    return;
                }
            }

            if (c.GetLength() > minLen)
                result.Add(c.DuplicateCurve());
        }

        Collect(curve);
        return result;
    }

    private static void ResolveSupportFace(
        RhinoDoc doc,
        BoundarySegmentRef seg,
        out Brep? brep,
        out bool ownsBrep,
        out int faceIndex)
    {
        brep = null;
        ownsBrep = false;
        faceIndex = -1;

        Guid targetId = seg.IsCurveOnSurface ? seg.SupportObjectId : seg.ObjectId;
        int targetFace = seg.IsCurveOnSurface ? seg.SupportFaceIndex : seg.FaceIndex;
        if (targetId == Guid.Empty || targetFace < 0)
            return;

        var obj = doc.Objects.FindId(targetId);
        if (obj is null)
            return;

        if (RhinoEdgeSampler.TryResolveBrep(obj.Geometry, out Brep? resolved, out bool owns) &&
            resolved is { Faces.Count: > 0 } &&
            targetFace < resolved.Faces.Count)
        {
            brep = resolved;
            ownsBrep = owns;
            faceIndex = targetFace;
            return;
        }

        if (owns)
            resolved?.Dispose();
    }

    private static Curve? ExtractOrientedCurve(RhinoDoc doc, BoundaryChainSampler.OrderedSegment seg)
    {
        Curve? crv = null;

        if (seg.Ref.IsShortPathCos || seg.Ref.HasCosWarp)
        {
            crv = ShortPathCosResolver.TryBuildDraggableCosCurve(
                doc, seg.Ref, parentBrepOverrides: null, out Brep? supBrep, out bool ownsSup, out _);
            if (ownsSup)
                supBrep?.Dispose();
        }
        else if (seg.Ref.EdgeIndex >= 0 &&
            RhinoEdgeSampler.TryResolveBrep(seg.Geometry, out Brep? brep, out bool ownsBrep) &&
            brep is not null)
        {
            try
            {
                if (seg.Ref.EdgeIndex < brep.Edges.Count)
                    crv = brep.Edges[seg.Ref.EdgeIndex].DuplicateCurve();
            }
            finally
            {
                if (ownsBrep)
                    brep.Dispose();
            }
        }
        else if (seg.Geometry is Curve c)
        {
            crv = c.DuplicateCurve();
        }

        if (crv is not null && seg.Reversed)
            crv.Reverse();

        return crv;
    }

    private static DraftManipulatorAnchor ComputeAnchor(EdgeSample[] samples)
    {
        if (samples is null || samples.Length == 0)
            return new DraftManipulatorAnchor(Point3d.Origin, Vector3d.XAxis, Vector3d.ZAxis, Vector3d.YAxis);

        EdgeSample mid = samples[samples.Length / 2];
        var origin = new Point3d(mid.Position.X, mid.Position.Y, mid.Position.Z);
        var tangent = new Vector3d(mid.EdgeTangent.X, mid.EdgeTangent.Y, mid.EdgeTangent.Z);
        var normal = new Vector3d(mid.SurfaceNormal.X, mid.SurfaceNormal.Y, mid.SurfaceNormal.Z);
        var cross = new Vector3d(mid.CrossTangent.X, mid.CrossTangent.Y, mid.CrossTangent.Z);

        if (!tangent.Unitize()) tangent = Vector3d.XAxis;
        if (!normal.Unitize()) normal = Vector3d.ZAxis;
        if (!cross.Unitize())
        {
            cross = Vector3d.CrossProduct(normal, tangent);
            if (!cross.Unitize()) cross = Vector3d.YAxis;
        }

        return new DraftManipulatorAnchor(origin, tangent, normal, cross);
    }
}
