using System;
using System.Collections.Generic;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Disposable Rhino-level solve output for an Alias 2026.1-style Accelerated Surface feature.
/// </summary>
public sealed class RhinoAcceleratedSurfaceOutput : IDisposable
{
    public required List<Brep> Breps { get; init; }
    public required AcceleratedSurfaceSolveResult CoreResult { get; init; }
    public required IReadOnlyList<BSplineSurfaceData> DisplaySurfaces { get; init; }
    public required List<Curve> InputCurves { get; init; }
    public required List<Curve> OffsetBoundaryCurves { get; init; }
    public required List<Curve> SelfIntersectionCurves { get; init; }
    public required List<ParentTrimEntry> ParentTrims { get; init; }
    public bool CanFlipLengthSide { get; init; }
    public bool HasSelfIntersection { get; init; }
    public bool HasFaceBoundaryOverflow { get; init; }
    public bool IsClosedLoop { get; init; }
    public string? WarningMessage { get; init; }

    // Viewport manipulator anchors.
    public Point3d InputMidPoint { get; init; } = Point3d.Unset;
    public Vector3d InputMidNormal { get; init; } = Vector3d.ZAxis;
    public Vector3d OffsetMidDir { get; init; } = Vector3d.YAxis;
    public Point3d OffsetMidPoint { get; init; } = Point3d.Unset;
    public Point3d FreeEdgeMidPoint { get; init; } = Point3d.Unset;
    public Point3d FormFactorAnchorOrigin { get; init; } = Point3d.Unset;
    public Vector3d FormFactorAxis { get; init; } = Vector3d.YAxis;
    public double FormFactorSpanLength { get; init; }
    public Point3d ContinuityPillAnchor { get; init; } = Point3d.Unset;
    public Point3d StartFlowAnchor { get; init; } = Point3d.Unset;
    public Point3d EndFlowAnchor { get; init; } = Point3d.Unset;

    public void Dispose()
    {
        foreach (var b in Breps) b?.Dispose();
        Breps.Clear();
        foreach (var c in InputCurves) c?.Dispose();
        InputCurves.Clear();
        foreach (var c in OffsetBoundaryCurves) c?.Dispose();
        OffsetBoundaryCurves.Clear();
        foreach (var c in SelfIntersectionCurves) c?.Dispose();
        SelfIntersectionCurves.Clear();
        foreach (var t in ParentTrims) t?.Dispose();
        ParentTrims.Clear();
    }
}

/// <summary>
/// Orchestrates Rhino-side Accelerated Surface solving: input chain resolution, geodesic
/// surface offsetting, Core pure B-Spline solving, Brep construction, anchor computation,
/// and non-destructive parent Trim Type actions (<see cref="AcceleratedTrimType"/>).
/// </summary>
public static class AcceleratedSurfaceSolveService
{
    private const int DefaultSegmentSamples = 65;

    public static bool TrySolve(
        RhinoDoc doc,
        AcceleratedSurfaceDefinition def,
        out RhinoAcceleratedSurfaceOutput? output,
        out string? errorMessage,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        output = null;
        errorMessage = null;

        if (doc is null || def is null)
        {
            errorMessage = "Document and AcceleratedSurfaceDefinition are required.";
            return false;
        }

        if (def.InputSegments.Count == 0)
        {
            errorMessage = "Select at least one surface edge or Curve-on-Surface.";
            return false;
        }

        var ordered = BoundaryChainSampler.OrderSegments(doc, def.InputSegments, out Curve? joinedRaw, parentBrepOverrides);
        using (joinedRaw)
        {
            if (ordered.Count == 0 || joinedRaw is null)
            {
                errorMessage = "Could not resolve any valid boundary segments.";
                return false;
            }

            // Reject any segment lacking a supporting BrepFace.
            foreach (var seg in ordered)
            {
                if (!seg.Ref.HasSupportSurface)
                {
                    errorMessage = "Accelerated Surface requires every input segment to lie on a supporting surface (edge or Curve-on-Surface).";
                    return false;
                }
            }

            double totalLen = ordered[^1].CumEnd;
            double closedTol = System.Math.Max(1e-3, totalLen * 1e-3);
            bool isClosedLoop = joinedRaw.IsClosed ||
                                (joinedRaw.PointAtStart.DistanceTo(joinedRaw.PointAtEnd) <= closedTol && ordered.Count >= 1);

            var offsetResults = new List<SurfaceOffsetResult>(ordered.Count);
            var inputCurves = new List<Curve>(ordered.Count);
            var offsetCurves = new List<Curve>(ordered.Count);
            var selfIntersectionCurves = new List<Curve>();
            var parentTrims = new List<ParentTrimEntry>(ordered.Count);
            var atomicInputs = new List<AcceleratedSurfaceSegmentInput>(ordered.Count);

            bool anyCanFlip = true;
            bool anySelfIntersection = false;
            bool anyOverflow = false;
            Vector3d? prevEndMarchDir = null;
            Point3d prevSegEndPt = Point3d.Unset;

            try
            {
                for (int k = 0; k < ordered.Count; k++)
                {
                    var ord = ordered[k];
                    var segRef = ord.Ref;

                    Guid supportObjId = segRef.SupportObjectId != Guid.Empty ? segRef.SupportObjectId : segRef.ObjectId;
                    int supportFaceIdx = segRef.SupportFaceIndex >= 0 ? segRef.SupportFaceIndex : segRef.FaceIndex;

                    if (!RhinoEdgeSampler.TryResolveSupportBrep(doc, supportObjId, parentBrepOverrides, out Brep? supBrep, out bool ownsSup) ||
                        supBrep is null ||
                        supBrep.Faces.Count == 0)
                    {
                        errorMessage = $"Failed to resolve supporting surface for segment {k + 1}.";
                        DisposeTemp();
                        return false;
                    }

                    try
                    {
                        int safeFaceIdx = supportFaceIdx >= 0
                            ? System.Math.Clamp(supportFaceIdx, 0, supBrep.Faces.Count - 1)
                            : ResolveFaceForEdge(supBrep, segRef.EdgeIndex);

                        if (safeFaceIdx < 0 || safeFaceIdx >= supBrep.Faces.Count)
                        {
                            errorMessage = $"Failed to resolve supporting face for segment {k + 1}.";
                            DisposeTemp();
                            return false;
                        }

                        BrepFace face = supBrep.Faces[safeFaceIdx];
                        Curve? segCurve = ExtractOrderedSegmentCurve(doc, ord, supBrep, parentBrepOverrides);
                        if (segCurve is null)
                        {
                            errorMessage = $"Failed to extract curve geometry for segment {k + 1}.";
                            DisposeTemp();
                            return false;
                        }

                        // Ensure strict head-to-tail continuity across consecutive segment curves.
                        if (prevSegEndPt.IsValid &&
                            segCurve.PointAtEnd.DistanceTo(prevSegEndPt) < segCurve.PointAtStart.DistanceTo(prevSegEndPt))
                        {
                            segCurve.Reverse();
                        }
                        prevSegEndPt = segCurve.PointAtEnd;

                        inputCurves.Add(segCurve);

                        AcceleratedFlowMode startFlow = (!isClosedLoop && k == 0) ? def.Parameters.StartFlow : AcceleratedFlowMode.Default;
                        AcceleratedFlowMode endFlow = (!isClosedLoop && k == ordered.Count - 1) ? def.Parameters.EndFlow : AcceleratedFlowMode.Default;

                        bool segClosed = isClosedLoop && ordered.Count == 1;
                        bool effectiveBezier = def.Parameters.OutputType == BlendOutputType.MultipleSurfaces && def.Parameters.BezierSurfaces;
                        int segSamples = DefaultSegmentSamples;
                        if (effectiveBezier)
                        {
                            int uDeg = def.Parameters.EffectiveUDegree;
                            int uSpans = def.Parameters.EffectiveUSpans;
                            int expCtrl = def.Parameters.ExplicitControl
                                ? uDeg + 1 + (uSpans - 1) * System.Math.Max(1, uDeg - 2)
                                : 36;
                            segSamples = System.Math.Clamp(System.Math.Max(DefaultSegmentSamples, expCtrl * 2 + 17), DefaultSegmentSamples, 161);
                        }
                        if (!SurfaceOffsetCurveSolver.TryComputeOffset(
                                supBrep, face, supportObjId, k, segRef.EdgeIndex,
                                segCurve, def.Parameters.Length, startFlow, endFlow,
                                segSamples, segClosed,
                                out SurfaceOffsetResult? offRes, out string? offErr,
                                allowStartEdgeAlign: !isClosedLoop && k == 0,
                                allowEndEdgeAlign: !isClosedLoop && k == ordered.Count - 1,
                                referenceMarchDir: prevEndMarchDir) ||
                            offRes is null)
                        {
                            errorMessage = offErr ?? $"Failed to compute surface offset for segment {k + 1}.";
                            DisposeTemp();
                            return false;
                        }

                        if (offRes.InputSamples.Length > 0)
                        {
                            Vector3d endDir = RhinoEdgeSampler.ToVector3d(offRes.InputSamples[^1].CrossTangent);
                            if (endDir.Unitize())
                                prevEndMarchDir = endDir;
                        }

                        offsetResults.Add(offRes);
                        offsetCurves.Add(offRes.OffsetCurve.DuplicateCurve());
                        if (offRes.SelfIntersectionIndicatorCurve is not null)
                            selfIntersectionCurves.Add(offRes.SelfIntersectionIndicatorCurve.DuplicateCurve());
                        if (offRes.ParentTrim is not null)
                            parentTrims.Add(offRes.ParentTrim.Duplicate());

                        if (!offRes.CanFlipLengthSide) anyCanFlip = false;
                        if (offRes.HasSelfIntersection) anySelfIntersection = true;
                        if (offRes.HasFaceBoundaryOverflow) anyOverflow = true;

                        atomicInputs.Add(new AcceleratedSurfaceSegmentInput
                        {
                            SegmentIndex = k,
                            OffsetBoundarySamples = offRes.OffsetSamples,
                            InputCurveSamples = offRes.InputSamples,
                            IsClosedLoop = segClosed,
                            IsC2ContinuousAtSeam = segClosed,
                            StartAlignedDirection = offRes.StartAlignedDirection,
                            EndAlignedDirection = offRes.EndAlignedDirection,
                            HasSelfIntersection = offRes.HasSelfIntersection
                        });
                    }
                    finally
                    {
                        if (ownsSup)
                            supBrep.Dispose();
                    }
                }

                // Solve via Core pure non-rational B-Spline kernel.
                double posTol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
                AcceleratedSurfaceSolveResult coreResult;

                if (atomicInputs.Count == 1 || def.Parameters.OutputType == BlendOutputType.MultipleSurfaces)
                {
                    coreResult = AcceleratedSurfaceSolver.Solve(atomicInputs, def.Parameters, posTol);
                }
                else
                {
                    var stitchedInput = BuildStitchedSegmentInput(atomicInputs, isClosedLoop);
                    coreResult = AcceleratedSurfaceSolver.Solve(stitchedInput, def.Parameters, posTol);
                }

                if (coreResult.Patches.Count == 0)
                {
                    errorMessage = "Accelerated Surface solver produced no surface patches.";
                    DisposeTemp();
                    return false;
                }

                var breps = new List<Brep>(coreResult.Patches.Count);
                var displaySurfaces = new List<BSplineSurfaceData>(coreResult.Patches.Count);
                foreach (var patch in coreResult.Patches)
                {
                    displaySurfaces.Add(patch.Surface);
                    breps.Add(RhinoSurfaceBuilder.ToBrep(patch.Surface));
                }

                // Build warnings.
                var warnings = new List<string>();
                if (anySelfIntersection || coreResult.HasSelfIntersectionWarning)
                    warnings.Add("Offset curve self-intersects — reduce Length to clear the yellow indicator.");
                if (anyOverflow)
                    warnings.Add("Offset length extends past parent face boundary.");
                string? warningMsg = warnings.Count > 0 ? string.Join(" ", warnings) : null;

                // Compute manipulator anchors from midpoint stations and first/last endpoints.
                ComputeAnchors(
                    atomicInputs,
                    displaySurfaces,
                    def.Parameters,
                    out Point3d inputMidPt,
                    out Vector3d inputMidNormal,
                    out Vector3d offsetMidDir,
                    out Point3d offsetMidPt,
                    out Point3d freeEdgeMidPt,
                    out Point3d ffOrigin,
                    out Vector3d ffAxis,
                    out double ffSpan,
                    out Point3d contAnchor,
                    out Point3d startFlowAnchor,
                    out Point3d endFlowAnchor);

                output = new RhinoAcceleratedSurfaceOutput
                {
                    Breps = breps,
                    CoreResult = coreResult,
                    DisplaySurfaces = displaySurfaces,
                    InputCurves = inputCurves,
                    OffsetBoundaryCurves = offsetCurves,
                    SelfIntersectionCurves = selfIntersectionCurves,
                    ParentTrims = parentTrims,
                    CanFlipLengthSide = anyCanFlip,
                    HasSelfIntersection = anySelfIntersection || coreResult.HasSelfIntersectionWarning,
                    HasFaceBoundaryOverflow = anyOverflow,
                    IsClosedLoop = isClosedLoop,
                    WarningMessage = warningMsg,
                    InputMidPoint = inputMidPt,
                    InputMidNormal = inputMidNormal,
                    OffsetMidDir = offsetMidDir,
                    OffsetMidPoint = offsetMidPt,
                    FreeEdgeMidPoint = freeEdgeMidPt,
                    FormFactorAnchorOrigin = ffOrigin,
                    FormFactorAxis = ffAxis,
                    FormFactorSpanLength = ffSpan,
                    ContinuityPillAnchor = contAnchor,
                    StartFlowAnchor = startFlowAnchor,
                    EndFlowAnchor = endFlowAnchor
                };

                foreach (var r in offsetResults)
                    r.Dispose();

                return true;
            }
            catch (Exception ex)
            {
                errorMessage = $"Accelerated Surface solve failed: {ex.Message}";
                DisposeTemp();
                return false;
            }

            void DisposeTemp()
            {
                foreach (var r in offsetResults) r.Dispose();
                foreach (var c in inputCurves) c.Dispose();
                foreach (var c in offsetCurves) c.Dispose();
                foreach (var c in selfIntersectionCurves) c.Dispose();
                foreach (var t in parentTrims) t.Dispose();
            }
        }
    }

    /// <summary>
    /// Builds non-destructive live preview Breps for parent trimming without modifying the document.
    /// In Automatic mode, splits each parent from <paramref name="activePreTrimParents"/> (or live parent Brep).
    /// When switching back to Off/CurvesOnSurface in Query Edit, includes untrimmed duplicates from
    /// <paramref name="activePreTrimParents"/> so the user sees full restoration live.
    /// Callers MUST dispose all Breps returned in <paramref name="previewBreps"/>.
    /// </summary>
    public static bool TryBuildTrimPreviewBreps(
        RhinoDoc doc,
        AcceleratedSurfaceDefinition def,
        RhinoAcceleratedSurfaceOutput output,
        IReadOnlyDictionary<Guid, Brep>? activePreTrimParents,
        out Dictionary<Guid, Brep> previewBreps)
    {
        previewBreps = new Dictionary<Guid, Brep>();
        if (doc is null || def is null || output is null)
            return false;

        double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);

        if (def.TrimType == AcceleratedTrimType.Automatic)
        {
            var trimsByParent = new Dictionary<Guid, List<ParentTrimEntry>>();
            foreach (var entry in output.ParentTrims)
            {
                if (entry.ObjectId == Guid.Empty || entry.SegmentContactCurve is null)
                    continue;
                if (!trimsByParent.TryGetValue(entry.ObjectId, out var list))
                {
                    list = new List<ParentTrimEntry>();
                    trimsByParent[entry.ObjectId] = list;
                }
                list.Add(entry);
            }

            foreach (var (parentId, entries) in trimsByParent)
            {
                Brep? baseBrep = null;
                bool ownsBase = false;

                if (activePreTrimParents is not null &&
                    activePreTrimParents.TryGetValue(parentId, out Brep? overrideBrep) &&
                    overrideBrep is { IsValid: true, Faces.Count: 1 })
                {
                    baseBrep = overrideBrep;
                    ownsBase = false;
                }
                else
                {
                    var parentObj = doc.Objects.FindId(parentId);
                    if (parentObj is not null &&
                        RhinoEdgeSampler.TryResolveBrep(parentObj.Geometry, out Brep? curBrep, out bool ownsCur) &&
                        curBrep is not null)
                    {
                        baseBrep = curBrep;
                        ownsBase = ownsCur;
                    }
                }

                if (baseBrep is null || baseBrep.Faces.Count != 1)
                {
                    if (ownsBase) baseBrep?.Dispose();
                    continue;
                }

                try
                {
                    var splitCurves = new List<Curve>(entries.Count);
                    Point3d keepPt = Point3d.Unset;
                    foreach (var e in entries)
                    {
                        if (e.SegmentContactCurve is not null)
                            splitCurves.Add(e.SegmentContactCurve);
                        if (!keepPt.IsValid && e.KeepInteriorPoint.IsValid)
                            keepPt = e.KeepInteriorPoint;
                    }

                    Brep? trimmed = TrySplitSingleFaceBrep(baseBrep, splitCurves, keepPt, tol);
                    if (trimmed is not null)
                        previewBreps[parentId] = trimmed;
                }
                finally
                {
                    if (ownsBase) baseBrep.Dispose();
                }
            }
        }

        // For any parent in activePreTrimParents not currently showing a trimmed preview
        // (e.g. switched back to Off or CurvesOnSurface), preview the restored untrimmed Brep.
        if (activePreTrimParents is not null)
        {
            foreach (var (parentId, untrimmed) in activePreTrimParents)
            {
                if (previewBreps.ContainsKey(parentId) || untrimmed is not { IsValid: true })
                    continue;
                Brep? dup = untrimmed.DuplicateBrep();
                if (dup is not null)
                    previewBreps[parentId] = dup;
            }
        }

        return previewBreps.Count > 0;
    }

    /// <summary>
    /// Applies the configured <see cref="AcceleratedTrimType"/> to parent objects in <paramref name="doc"/>,
    /// restoring prior pre-trim snapshots before re-trimming or disabling trim and cleaning up tracked COS curves.
    /// </summary>
    public static void ApplyParentTrims(
        RhinoDoc doc,
        AcceleratedSurfaceDefinition def,
        RhinoAcceleratedSurfaceOutput output,
        out List<PreTrimParentSnapshot> updatedPreTrims,
        out List<Guid> createdCosIds,
        IReadOnlyDictionary<Guid, Brep>? activePreTrimParents = null)
    {
        updatedPreTrims = new List<PreTrimParentSnapshot>();
        createdCosIds = new List<Guid>();

        if (doc is null || def is null || output is null)
            return;

        var preTrimsLocal = updatedPreTrims;
        var cosIdsLocal = createdCosIds;

        BlendHistoryManager.RunWithoutDirtyTracking(() =>
        {
            // Delete any previously created COS curves from prior CurvesOnSurface commits.
            foreach (Guid oldCosId in def.CreatedCosCurveIds)
            {
                if (oldCosId == Guid.Empty) continue;
                var oldObj = doc.Objects.FindId(oldCosId);
                if (oldObj is not null && !oldObj.IsDeleted)
                    doc.Objects.Delete(oldObj, quiet: true);
            }

            // Collect validated pre-trim base Breps keyed by parent ID (preferring caller-supplied overrides).
            var baseByParent = new Dictionary<Guid, Brep>();
            var ownedBases = new List<Brep>();
            double tol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-4);

            try
            {
                if (activePreTrimParents is not null)
                {
                    foreach (var (pid, b) in activePreTrimParents)
                    {
                        if (pid != Guid.Empty && b is { IsValid: true, Faces.Count: 1 } && !baseByParent.ContainsKey(pid))
                            baseByParent[pid] = b;
                    }
                }

                foreach (var snap in def.ParentPreTrims)
                {
                    if (snap is null || snap.ParentObjectId == Guid.Empty || baseByParent.ContainsKey(snap.ParentObjectId))
                        continue;
                    var obj = doc.Objects.FindId(snap.ParentObjectId);
                    if (obj is null ||
                        !RhinoEdgeSampler.TryResolveBrep(obj.Geometry, out Brep? cur, out bool ownsCur) ||
                        cur is null)
                    {
                        continue;
                    }
                    try
                    {
                        if (snap.MatchesCurrentParent(cur, tol))
                            baseByParent[snap.ParentObjectId] = snap.PreTrimBrep;
                    }
                    finally
                    {
                        if (ownsCur) cur.Dispose();
                    }
                }

                // Mode 1: Off -> restore any auto-trimmed parents to their untrimmed Breps.
                if (def.TrimType == AcceleratedTrimType.Off)
                {
                    foreach (var (pid, untrimmed) in baseByParent)
                        RestoreParentFromBrep(doc, pid, untrimmed);
                    return;
                }

                // Mode 2: CurvesOnSurface -> restore parents if previously auto-trimmed, then add offset COS curve(s).
                if (def.TrimType == AcceleratedTrimType.CurvesOnSurface)
                {
                    foreach (var (pid, untrimmed) in baseByParent)
                        RestoreParentFromBrep(doc, pid, untrimmed);

                    foreach (var offCrv in output.OffsetBoundaryCurves)
                    {
                        if (offCrv is null || !offCrv.IsValid) continue;
                        using var copy = offCrv.DuplicateCurve();
                        if (copy is null) continue;
                        Guid id = doc.Objects.AddCurve(copy);
                        if (id != Guid.Empty)
                            cosIdsLocal.Add(id);
                    }
                    return;
                }

                // Mode 3: Automatic -> group trim entries by parent ID, split from untrimmed base (if present),
                // keep the face containing KeepInteriorPoint, and save fresh PreTrimParentSnapshot.
                var trimsByParent = new Dictionary<Guid, List<ParentTrimEntry>>();
                foreach (var entry in output.ParentTrims)
                {
                    if (entry.ObjectId == Guid.Empty || entry.SegmentContactCurve is null)
                        continue;
                    if (!trimsByParent.TryGetValue(entry.ObjectId, out var list))
                    {
                        list = new List<ParentTrimEntry>();
                        trimsByParent[entry.ObjectId] = list;
                    }
                    list.Add(entry);
                }

                foreach (var (parentId, entries) in trimsByParent)
                {
                    var parentObj = doc.Objects.FindId(parentId);
                    if (parentObj is null || parentObj.IsDeleted)
                        continue;

                    Brep? baseBrep = null;
                    if (baseByParent.TryGetValue(parentId, out var existingBase))
                    {
                        baseBrep = existingBase;
                    }
                    else if (RhinoEdgeSampler.TryResolveBrep(parentObj.Geometry, out Brep? curBrep, out bool ownsCur) && curBrep is not null)
                    {
                        baseBrep = curBrep;
                        if (ownsCur) ownedBases.Add(curBrep);
                    }

                    if (baseBrep is null || baseBrep.Faces.Count != 1)
                        continue;

                    var splitCurves = new List<Curve>(entries.Count);
                    Point3d keepPt = Point3d.Unset;
                    foreach (var e in entries)
                    {
                        if (e.SegmentContactCurve is not null)
                            splitCurves.Add(e.SegmentContactCurve);
                        if (!keepPt.IsValid && e.KeepInteriorPoint.IsValid)
                            keepPt = e.KeepInteriorPoint;
                    }

                    using Brep? trimmed = TrySplitSingleFaceBrep(baseBrep, splitCurves, keepPt, tol);
                    if (trimmed is null)
                    {
                        if (existingBase is not null)
                            RestoreParentFromBrep(doc, parentId, existingBase);
                        continue;
                    }

                    var newSnap = PreTrimParentSnapshot.Create(parentId, baseBrep, trimmed);
                    using var objRef = new ObjRef(doc, parentId);
                    if (doc.Objects.Replace(objRef, trimmed) && newSnap is not null)
                        preTrimsLocal.Add(newSnap);
                }
            }
            finally
            {
                foreach (var b in ownedBases)
                    b.Dispose();
            }
        });
    }

    private static void RestoreParentFromBrep(RhinoDoc doc, Guid parentId, Brep untrimmedBrep)
    {
        using var restored = untrimmedBrep.DuplicateBrep();
        if (restored is null) return;
        using var objRef = new ObjRef(doc, parentId);
        doc.Objects.Replace(objRef, restored);
    }

    private static Brep? TrySplitSingleFaceBrep(
        Brep singleFaceBrep,
        IReadOnlyList<Curve> splitCurves,
        Point3d keepInteriorPoint,
        double tol)
    {
        if (singleFaceBrep.Faces.Count != 1 || splitCurves.Count == 0)
            return null;

        BrepFace face = singleFaceBrep.Faces[0];
        Curve[]? joinedCurves = null;
        IReadOnlyList<Curve> curvesToSplit = splitCurves;
        Brep? splitResult = null;
        try
        {
            if (splitCurves.Count > 1)
            {
                joinedCurves = Curve.JoinCurves(splitCurves, System.Math.Max(tol * 10.0, 1e-2));
                if (joinedCurves is { Length: > 0 })
                    curvesToSplit = joinedCurves;
            }

            splitResult = face.Split(curvesToSplit, tol);
            if ((splitResult is null || splitResult.Faces.Count < 2) &&
                curvesToSplit.Count == 1 && !curvesToSplit[0].IsClosed)
            {
                splitResult?.Dispose();
                splitResult = null;
                using Curve? extended = TryExtendCurveToFaceBoundary(curvesToSplit[0], face);
                if (extended is not null)
                    splitResult = face.Split(new[] { extended }, tol);
            }

            if (splitResult is null || splitResult.Faces.Count < 2)
                return null;

            int keepIdx = -1;
            double bestDist = double.MaxValue;
            for (int i = 0; i < splitResult.Faces.Count; i++)
            {
                BrepFace f = splitResult.Faces[i];
                if (keepInteriorPoint.IsValid && f.ClosestPoint(keepInteriorPoint, out double u, out double v))
                {
                    var rel = f.IsPointOnFace(u, v);
                    double d = f.PointAt(u, v).DistanceTo(keepInteriorPoint);
                    if (rel == PointFaceRelation.Interior && d <= tol * 10.0)
                    {
                        keepIdx = i;
                        break;
                    }
                    if (d < bestDist)
                    {
                        bestDist = d;
                        keepIdx = i;
                    }
                }
            }

            if (keepIdx < 0)
                return null;

            return splitResult.Faces[keepIdx].DuplicateFace(duplicateMeshes: false);
        }
        finally
        {
            splitResult?.Dispose();
            if (joinedCurves is not null)
            {
                foreach (var c in joinedCurves)
                    c?.Dispose();
            }
        }
    }

    private static Curve? TryExtendCurveToFaceBoundary(Curve curve, BrepFace face)
    {
        double len = curve.GetLength();
        double extLen = System.Math.Max(len * 0.5, 1.0);
        using Curve? ext = curve.Extend(CurveEnd.Both, extLen, CurveExtensionStyle.Smooth);
        if (ext is null)
            return null;

        Curve[]? pulled = ext.PullToBrepFace(face, 1e-3);
        if (pulled is null || pulled.Length == 0)
            return null;

        Curve? best = pulled[0];
        double bestLen = best.GetLength();
        for (int i = 1; i < pulled.Length; i++)
        {
            double l = pulled[i].GetLength();
            if (l > bestLen)
            {
                best.Dispose();
                best = pulled[i];
                bestLen = l;
            }
            else
            {
                pulled[i].Dispose();
            }
        }
        return best;
    }

    private static AcceleratedSurfaceSegmentInput BuildStitchedSegmentInput(
        List<AcceleratedSurfaceSegmentInput> atomicInputs,
        bool isClosedLoop)
    {
        var allOffset = new List<EdgeSample>();
        var allInput = new List<EdgeSample>();
        var breakFracs = new List<double>();
        bool anySelfIntersection = false;

        int totalSegs = atomicInputs.Count;
        int totalSamples = 0;
        for (int k = 0; k < totalSegs; k++)
            totalSamples += atomicInputs[k].OffsetBoundarySamples.Length - (k > 0 ? 1 : 0);

        int cursor = 0;
        for (int k = 0; k < totalSegs; k++)
        {
            var seg = atomicInputs[k];
            if (seg.HasSelfIntersection)
                anySelfIntersection = true;

            int startIdx = k == 0 ? 0 : 1;
            for (int i = startIdx; i < seg.OffsetBoundarySamples.Length; i++)
            {
                double uNorm = totalSamples > 1 ? (double)cursor / (totalSamples - 1) : 0.0;
                var oSample = seg.OffsetBoundarySamples[i] with { NormalizedU = uNorm };
                var iSample = seg.InputCurveSamples[i] with { NormalizedU = uNorm };

                if (allOffset.Count > 0 && Vec3.Dot(oSample.SurfaceNormal, allOffset[^1].SurfaceNormal) < 0.0)
                    oSample = oSample with { SurfaceNormal = -oSample.SurfaceNormal };
                if (allInput.Count > 0 && Vec3.Dot(iSample.SurfaceNormal, allInput[^1].SurfaceNormal) < 0.0)
                    iSample = iSample with { SurfaceNormal = -iSample.SurfaceNormal };

                allOffset.Add(oSample);
                allInput.Add(iSample);
                cursor++;
            }

            if (k < totalSegs - 1 && totalSamples > 1)
                breakFracs.Add((double)(cursor - 1) / (totalSamples - 1));
        }

        return new AcceleratedSurfaceSegmentInput
        {
            SegmentIndex = 0,
            OffsetBoundarySamples = allOffset.ToArray(),
            InputCurveSamples = allInput.ToArray(),
            IsClosedLoop = isClosedLoop,
            IsC2ContinuousAtSeam = isClosedLoop,
            StartAlignedDirection = atomicInputs[0].StartAlignedDirection,
            EndAlignedDirection = atomicInputs[^1].EndAlignedDirection,
            HasSelfIntersection = anySelfIntersection,
            SegmentBreakFractions = breakFracs.Count > 0 ? breakFracs.ToArray() : null,
            AtomicSegments = atomicInputs
        };
    }

    private static void ComputeAnchors(
        IReadOnlyList<AcceleratedSurfaceSegmentInput> atomicInputs,
        IReadOnlyList<BSplineSurfaceData> surfaces,
        AcceleratedSurfaceParameters parameters,
        out Point3d inputMidPoint,
        out Vector3d inputMidNormal,
        out Vector3d offsetMidDir,
        out Point3d offsetMidPoint,
        out Point3d freeEdgeMidPoint,
        out Point3d ffOrigin,
        out Vector3d ffAxis,
        out double ffSpan,
        out Point3d contAnchor,
        out Point3d startFlowAnchor,
        out Point3d endFlowAnchor)
    {
        var midSeg = atomicInputs[atomicInputs.Count / 2];
        int midIdx = midSeg.InputCurveSamples.Length / 2;
        var inMid = midSeg.InputCurveSamples[midIdx];
        var offMid = midSeg.OffsetBoundarySamples[midIdx];

        inputMidPoint = RhinoEdgeSampler.ToPoint3d(inMid.Position);
        inputMidNormal = RhinoEdgeSampler.ToVector3d(inMid.SurfaceNormal);
        if (!inputMidNormal.Unitize()) inputMidNormal = Vector3d.ZAxis;

        offsetMidPoint = RhinoEdgeSampler.ToPoint3d(offMid.Position);
        offsetMidDir = RhinoEdgeSampler.ToVector3d(inMid.CrossTangent);
        if (!offsetMidDir.Unitize()) offsetMidDir = Vector3d.YAxis;

        freeEdgeMidPoint = inputMidPoint + inputMidNormal * parameters.NormalDistance;

        ffOrigin = offsetMidPoint;
        ffAxis = freeEdgeMidPoint - offsetMidPoint;
        ffSpan = ffAxis.Length;
        if (!ffAxis.Unitize())
        {
            ffAxis = offsetMidDir;
            ffSpan = System.Math.Max(System.Math.Abs(parameters.Length), 1.0);
        }

        // Continuity pill sits slightly above the offset midpoint along surface normal.
        double pillLift = System.Math.Max(System.Math.Abs(parameters.Length) * 0.15, 0.5);
        contAnchor = offsetMidPoint + inputMidNormal * pillLift;

        // Start / End flow badges sit at the first/last offset endpoints.
        var firstOff = atomicInputs[0].OffsetBoundarySamples[0];
        var lastOff = atomicInputs[^1].OffsetBoundarySamples[^1];
        startFlowAnchor = RhinoEdgeSampler.ToPoint3d(firstOff.Position);
        endFlowAnchor = RhinoEdgeSampler.ToPoint3d(lastOff.Position);

        // If surface data exists, snap freeEdgeMidPoint to actual surface U=0.5, V=1.0 evaluation.
        if (surfaces.Count > 0)
        {
            var s = surfaces[surfaces.Count / 2];
            int uMid = s.UCount / 2;
            var freeCp = s.ControlPoints[uMid, s.VCount - 1];
            freeEdgeMidPoint = RhinoEdgeSampler.ToPoint3d(freeCp);
        }
    }

    private static int ResolveFaceForEdge(Brep brep, int edgeIndex)
    {
        if (edgeIndex >= 0 && edgeIndex < brep.Edges.Count)
        {
            var trim = RhinoEdgeSampler.ResolveTrim(brep, brep.Edges[edgeIndex], -1);
            if (trim?.Face is not null)
                return trim.Face.FaceIndex;
        }
        return brep.Faces.Count > 0 ? 0 : -1;
    }

    private static Curve? ExtractOrderedSegmentCurve(
        RhinoDoc doc,
        BoundaryChainSampler.OrderedSegment ord,
        Brep supBrep,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides)
    {
        var seg = ord.Ref;
        Curve? crv = null;

        if (seg.IsShortPathCos || seg.HasCosWarp)
        {
            crv = ShortPathCosResolver.TryBuildDraggableCosCurve(doc, seg, parentBrepOverrides, out _, out _, out _);
        }
        else if (seg.EdgeIndex >= 0 && seg.EdgeIndex < supBrep.Edges.Count)
        {
            crv = supBrep.Edges[seg.EdgeIndex].DuplicateCurve();
        }
        else if (ord.Geometry is Curve c)
        {
            crv = c.DuplicateCurve();
        }

        if (crv is not null && ord.Reversed)
            crv.Reverse();

        return crv;
    }
}
