using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// 3D anchor geometry for one interactive Tangent / Curvature / G3 scale arrow manipulator.
/// <see cref="ReferenceAxis"/> is a fixed outward unit vector in the Master tangent plane (including corner Skew),
/// independent of <see cref="CurrentScale"/> sign or magnitude so handles never flip direction or vanish near zero.
/// </summary>
public readonly record struct AlignScaleArrowAnchor(
    Point3d HandlePosition,
    Point3d BaseOrigin,
    Vector3d ReferenceAxis,
    double BaseArmLength,
    double CurrentScale,
    double CurrentLength)
{
    public bool IsValid =>
        HandlePosition.IsValid &&
        BaseOrigin.IsValid &&
        ReferenceAxis.IsValid &&
        ReferenceAxis.Length > 0.5 &&
        BaseArmLength > 0.0;
}

/// <summary>
/// 3D anchor geometry for one corner Edge/Skew label and protractor skew dial in the master tangent plane.
/// </summary>
public readonly record struct AlignCornerSkewAnchor(
    Point3d Origin,
    Vector3d CrossDir,
    Vector3d EdgeDir,
    Vector3d CurrentDir,
    Vector3d SurfaceNormal,
    double CurrentSkewDeg,
    double DialRadius);

/// <summary>
/// All 3D viewport manipulator anchor frames computed from a solved Align result.
/// </summary>
public sealed class AlignHandleAnchors
{
    public Point3d ContinuityPillPoint { get; init; }
    public Vector3d ContinuityPillNormal { get; init; }

    public Point3d PartialStartPoint { get; init; }
    public Vector3d PartialStartTangent { get; init; }
    public bool PartialStartSnappedToEnd { get; init; }

    public Point3d PartialEndPoint { get; init; }
    public Vector3d PartialEndTangent { get; init; }
    public bool PartialEndSnappedToEnd { get; init; }

    public double ActiveEdgeLength { get; init; }

    public AlignScaleArrowAnchor StartTangentArrow { get; init; }
    public AlignScaleArrowAnchor CenterTangentArrow { get; init; }
    public AlignScaleArrowAnchor EndTangentArrow { get; init; }

    public AlignScaleArrowAnchor StartCurvatureArrow { get; init; }
    public AlignScaleArrowAnchor CenterCurvatureArrow { get; init; }
    public AlignScaleArrowAnchor EndCurvatureArrow { get; init; }

    public AlignScaleArrowAnchor StartG3Arrow { get; init; }
    public AlignScaleArrowAnchor CenterG3Arrow { get; init; }
    public AlignScaleArrowAnchor EndG3Arrow { get; init; }

    public AlignCornerSkewAnchor StartCornerSkew { get; init; }
    public AlignCornerSkewAnchor EndCornerSkew { get; init; }

    public Point3d VectorGuideOrigin { get; init; }
    public Vector3d VectorGuideDirection { get; init; }
    public bool ShowVectorGuide { get; init; }

    public Point3d FlipTangentArrowOrigin { get; init; } = Point3d.Unset;
    public Vector3d FlipTangentArrowDirection { get; init; } = Vector3d.Unset;

    public Point3d[] AlignedBoundaryPolyline { get; init; } = Array.Empty<Point3d>();
}

/// <summary>
/// Caller-owned output produced by <see cref="AlignSolveService.TrySolve"/>, bundling Rhino preview geometry,
/// CV grids for active &amp; Proxy hull rendering, continuity diagnostics, comb stations, and 3D manipulator anchors.
/// </summary>
public sealed class AlignSolveOutput : IDisposable
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public required AlignSolveResult CoreResult { get; init; }
    public AlignBaseArmLengths BaseArmLengths => CoreResult.BaseArmLengths;
    public NurbsSurface? PreviewSurface { get; init; }
    public Brep? PreviewBrep { get; init; }
    public required Point3d[,] OriginalControlPoints { get; init; }
    public Point3d[,]? NewControlPoints { get; init; }
    public AlignDiagnosticsResult? Diagnostics { get; init; }

    public DeviationCombStation[] G0CombStations { get; init; } = Array.Empty<DeviationCombStation>();
    public DeviationCombStation[] G1CombStations { get; init; } = Array.Empty<DeviationCombStation>();
    public DeviationCombStation[] G2CombStations { get; init; } = Array.Empty<DeviationCombStation>();
    public DeviationCombStation[] G3CombStations { get; init; } = Array.Empty<DeviationCombStation>();

    public AlignHandleAnchors? HandleAnchors { get; init; }
    public double CurrentStartSkewDeg { get; init; }
    public double CurrentEndSkewDeg { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();

    /// <summary>
    /// Selects the active deviation comb stations matching the requested check type and continuity order.
    /// </summary>
    public DeviationCombStation[] GetActiveCombStations(AlignContinuityCheckType checkType, ContinuityOrder activeContinuity)
    {
        AlignContinuityCheckType resolved = checkType == AlignContinuityCheckType.ToolDefined
            ? activeContinuity switch
            {
                ContinuityOrder.G0 => AlignContinuityCheckType.G0,
                ContinuityOrder.G1 => AlignContinuityCheckType.G1,
                ContinuityOrder.G2 => AlignContinuityCheckType.G2,
                ContinuityOrder.G3 => AlignContinuityCheckType.G3,
                _ => AlignContinuityCheckType.G2
            }
            : checkType;

        return resolved switch
        {
            AlignContinuityCheckType.G0 => G0CombStations,
            AlignContinuityCheckType.G1 => G1CombStations,
            AlignContinuityCheckType.G2 => G2CombStations,
            AlignContinuityCheckType.G3 => G3CombStations,
            _ => G0CombStations
        };
    }

    public void Dispose()
    {
        PreviewSurface?.Dispose();
        PreviewBrep?.Dispose();
    }
}

/// <summary>
/// Session-scoped Rhino facade bridging <see cref="AlignGeometryBridge"/> and <see cref="AlignSolver"/>,
/// caching canonical input, master context, and <see cref="AlignSolverCache"/> for responsive interactive dragging
/// and headless History replay.
/// </summary>
public sealed class AlignSolveService : IDisposable
{
    public const double DefaultG2AliasTolerance = 0.05;
    public const double DefaultG3RateTolerance = 0.05;

    private readonly AlignSolverCache _solverCache = new();
    private RhinoDoc? _doc;
    private AlignMasterContext? _edgeMasterContext;
    private AlignMasterContext? _projectedMasterContext;
    private string? _projectedCacheKey;
    private IReadOnlyList<string> _projectedWarnings = Array.Empty<string>();
    private bool _disposed;

    public bool IsInitialized => !_disposed && InputInfo is not null && MasterSpec is not null &&
        (_edgeMasterContext is not null || MasterSpec.IsProjectedTarget);
    public bool HasMasterSurface => MasterSpec?.IsProjectedTarget == true || (MasterContext?.HasSurface ?? false);
    public AlignInputSurfaceInfo? InputInfo { get; private set; }
    public AlignMasterContext? MasterContext { get; private set; }
    public AlignMasterSpec? MasterSpec { get; private set; }
    public double ModelAbsoluteTolerance { get; private set; } = 0.001;
    public double ModelAngleToleranceDeg { get; private set; } = 0.1;

    public bool Initialize(RhinoDoc doc, ObjRef inputRef, ObjRef masterRef, out string error)
    {
        if (masterRef is null)
        {
            error = "Master selection is null.";
            return false;
        }
        return Initialize(doc, inputRef, AlignMasterSpec.FromObjRef(masterRef), out error);
    }

    public bool Initialize(RhinoDoc doc, ObjRef inputRef, IReadOnlyList<ObjRef> masterRefs, out string error)
    {
        if (masterRefs is null || masterRefs.Count == 0)
        {
            error = "Master selection list is empty.";
            return false;
        }
        return Initialize(doc, inputRef, AlignMasterSpec.FromObjRefs(masterRefs), out error);
    }

    public bool Initialize(RhinoDoc doc, ObjRef inputRef, AlignMasterSpec masterSpec, out string error)
    {
        ClearState();
        _doc = doc;
        CaptureDocTolerances(doc);

        if (!AlignGeometryBridge.TryResolveInputEdge(doc, inputRef, out var inputInfo, out error) || inputInfo is null)
            return false;

        if (masterSpec.IsProjectedTarget)
        {
            if (!AlignGeometryBridge.TryValidateProjectedTargets(doc, masterSpec.ProjectedTargetObjectIds, out error))
            {
                inputInfo.Dispose();
                return false;
            }

            InputInfo = inputInfo;
            MasterSpec = masterSpec;
            return true;
        }

        if (!AlignGeometryBridge.TryBuildMasterContext(doc, masterSpec, inputInfo, out var masterCtx, out error) || masterCtx is null)
        {
            inputInfo.Dispose();
            return false;
        }

        InputInfo = inputInfo;
        MasterSpec = masterSpec;
        _edgeMasterContext = masterCtx;
        MasterContext = masterCtx;
        return true;
    }

    /// <summary>
    /// Initializes the service from a persisted base-surface Core snapshot (used by AlignEdit and History replay).
    /// </summary>
    public bool InitializeFromSnapshot(
        RhinoDoc doc,
        Guid inputObjectId,
        SurfaceBoundarySide side,
        BSplineSurfaceData baseCoreSnapshot,
        AlignMasterSpec masterSpec,
        out string error,
        Brep? baseBrepSnapshot = null)
    {
        ClearState();
        _doc = doc;
        CaptureDocTolerances(doc);

        if (!AlignGeometryBridge.TryResolveInputFromSnapshot(
                doc, inputObjectId, side, baseCoreSnapshot, baseBrepSnapshot,
                out var inputInfo, out error) || inputInfo is null)
        {
            return false;
        }

        if (masterSpec.IsProjectedTarget)
        {
            if (!AlignGeometryBridge.TryValidateProjectedTargets(doc, masterSpec.ProjectedTargetObjectIds, out error))
            {
                inputInfo.Dispose();
                return false;
            }

            InputInfo = inputInfo;
            MasterSpec = masterSpec;
            return true;
        }

        if (!AlignGeometryBridge.TryBuildMasterContext(doc, masterSpec, inputInfo, out var masterCtx, out error) || masterCtx is null)
        {
            inputInfo.Dispose();
            return false;
        }

        InputInfo = inputInfo;
        MasterSpec = masterSpec;
        _edgeMasterContext = masterCtx;
        MasterContext = masterCtx;
        return true;
    }

    /// <summary>
    /// Re-samples the Master target from the live Rhino document (e.g. when a parent master object was edited
    /// while the interactive Align session is open) and invalidates solver caches.
    /// </summary>
    public bool RefreshMaster(RhinoDoc doc, out string error)
    {
        error = string.Empty;
        if (_disposed || InputInfo is null || MasterSpec is null)
        {
            error = "AlignSolveService is not initialized.";
            return false;
        }

        _doc = doc;
        CaptureDocTolerances(doc);

        // Always invalidate cached projection so the next TrySolve re-projects against updated targets.
        InvalidateProjectedCache();

        if (MasterSpec.IsProjectedTarget)
        {
            MasterContext = null;
            _solverCache.Invalidate();
            return AlignGeometryBridge.TryValidateProjectedTargets(doc, MasterSpec.ProjectedTargetObjectIds, out error);
        }

        if (!AlignGeometryBridge.TryBuildMasterContext(doc, MasterSpec, InputInfo, out var newCtx, out error) || newCtx is null)
            return false;

        _edgeMasterContext?.Dispose();
        _edgeMasterContext = newCtx;
        MasterContext = newCtx;
        _solverCache.Invalidate();
        return true;
    }

    /// <summary>
    /// Solves Align for <paramref name="parameters"/> and produces a caller-owned <see cref="AlignSolveOutput"/>
    /// containing preview geometry, CV grids, deviation combs, and 3D handle anchors.
    /// </summary>
    public bool TrySolve(AlignParameters parameters, out AlignSolveOutput? output)
        => TrySolve(parameters, null, out output);

    /// <summary>
    /// Solves Align (Edge, Edge + Vector, or Project) for <paramref name="parameters"/> with an optional
    /// resolved world-space projection/constraint vector, caching projected master contexts for 60fps dragging.
    /// </summary>
    public bool TrySolve(
        AlignParameters parameters,
        Vector3d? resolvedProjectionVector,
        out AlignSolveOutput? output)
    {
        output = null;
        if (!IsInitialized || InputInfo is null || MasterSpec is null || parameters is null)
            return false;

        if (!TryResolveActiveMaster(parameters, resolvedProjectionVector, out AlignMasterContext? activeMaster, out IReadOnlyList<string> preWarnings, out string masterErr) ||
            activeMaster is null)
        {
            output = new AlignSolveOutput
            {
                Success = false,
                ErrorMessage = masterErr,
                CoreResult = new AlignSolveResult { Success = false, ErrorMessage = masterErr },
                OriginalControlPoints = InputInfo.OriginalControlPoints,
                Warnings = preWarnings
            };
            return false;
        }

        Vec3? constraintVecCore = null;
        if (resolvedProjectionVector.HasValue && resolvedProjectionVector.Value.IsValid && resolvedProjectionVector.Value.Length > 1e-8)
        {
            Vector3d v = resolvedProjectionVector.Value;
            v.Unitize();
            constraintVecCore = RhinoEdgeSampler.ToVec3(v);
        }

        var coreResult = AlignSolver.Solve(
            InputInfo.CoreSurface,
            InputInfo.BoundarySide,
            activeMaster.MasterBoundary,
            parameters,
            _solverCache,
            constraintVecCore,
            ModelAbsoluteTolerance);

        if (!coreResult.Success || coreResult.Surface is null)
        {
            var mergedFailWarnings = MergeWarnings(preWarnings, coreResult.Warnings);
            output = new AlignSolveOutput
            {
                Success = false,
                ErrorMessage = coreResult.ErrorMessage ?? "Align solver failed.",
                CoreResult = coreResult,
                OriginalControlPoints = InputInfo.OriginalControlPoints,
                Warnings = mergedFailWarnings
            };
            return false;
        }

        NurbsSurface? previewSurface = null;
        Brep? previewBrep = null;
        try
        {
            previewSurface = AlignGeometryBridge.ToRhinoNurbsSurface(coreResult.Surface);
            previewBrep = AlignGeometryBridge.BuildAlignedBrep(
                coreResult.Surface, InputInfo, ModelAbsoluteTolerance, out string? trimWarning);

            var warnings = new List<string>(preWarnings);
            warnings.AddRange(coreResult.Warnings);
            if (!string.IsNullOrEmpty(trimWarning))
                warnings.Add(trimWarning!);

            var newCps = AlignGeometryBridge.ExtractControlPointGrid(coreResult.Surface);

            DeviationCombStation[] g0 = Array.Empty<DeviationCombStation>();
            DeviationCombStation[] g1 = Array.Empty<DeviationCombStation>();
            DeviationCombStation[] g2 = Array.Empty<DeviationCombStation>();
            DeviationCombStation[] g3 = Array.Empty<DeviationCombStation>();

            if (coreResult.Diagnostics is not null)
            {
                BuildDeviationCombs(
                    coreResult.Diagnostics,
                    ModelAbsoluteTolerance,
                    ModelAngleToleranceDeg,
                    DefaultG2AliasTolerance,
                    DefaultG3RateTolerance,
                    out g0, out g1, out g2, out g3);
            }

            var anchors = BuildHandleAnchors(
                coreResult.Surface,
                InputInfo.BoundarySide,
                activeMaster,
                parameters,
                coreResult.BaseArmLengths,
                resolvedProjectionVector);

            double currentStartSkewDeg = ComputeMeasuredSkewDeg(
                anchors.StartCornerSkew.CurrentDir,
                anchors.StartCornerSkew.CrossDir,
                anchors.StartCornerSkew.EdgeDir);
            double currentEndSkewDeg = ComputeMeasuredSkewDeg(
                anchors.EndCornerSkew.CurrentDir,
                anchors.EndCornerSkew.CrossDir,
                anchors.EndCornerSkew.EdgeDir);

            output = new AlignSolveOutput
            {
                Success = true,
                CoreResult = coreResult,
                PreviewSurface = previewSurface,
                PreviewBrep = previewBrep,
                OriginalControlPoints = InputInfo.OriginalControlPoints,
                NewControlPoints = newCps,
                Diagnostics = coreResult.Diagnostics,
                G0CombStations = g0,
                G1CombStations = g1,
                G2CombStations = g2,
                G3CombStations = g3,
                HandleAnchors = anchors,
                CurrentStartSkewDeg = currentStartSkewDeg,
                CurrentEndSkewDeg = currentEndSkewDeg,
                Warnings = warnings
            };

            // Ownership transferred to AlignSolveOutput.
            previewSurface = null;
            previewBrep = null;
            return true;
        }
        catch (Exception ex)
        {
            previewSurface?.Dispose();
            previewBrep?.Dispose();
            output = new AlignSolveOutput
            {
                Success = false,
                ErrorMessage = $"Failed to construct Rhino preview geometry: {ex.Message}",
                CoreResult = coreResult,
                OriginalControlPoints = InputInfo.OriginalControlPoints,
                Warnings = coreResult.Warnings
            };
            return false;
        }
    }

    /// <summary>
    /// Builds a fresh caller-owned commit <see cref="Brep"/> from a solved <see cref="AlignSolveOutput"/>,
    /// preserving trims when <see cref="AlignInputSurfaceInfo.IsTrimmedFace"/> is true.
    /// </summary>
    public Brep? BuildCommitGeometry(AlignSolveOutput solvedOutput, out string? trimWarning)
    {
        trimWarning = null;
        if (!IsInitialized || InputInfo is null || solvedOutput is null || !solvedOutput.Success || solvedOutput.CoreResult.Surface is null)
            return null;

        return AlignGeometryBridge.BuildAlignedBrep(
            solvedOutput.CoreResult.Surface, InputInfo, ModelAbsoluteTolerance, out trimWarning);
    }

    /// <summary>
    /// Solves and directly builds a fresh caller-owned commit <see cref="Brep"/> (handy for headless History replay).
    /// </summary>
    public Brep? BuildCommitGeometry(AlignParameters parameters, out string? trimWarning, out string? error)
        => BuildCommitGeometry(parameters, null, out trimWarning, out error);

    /// <summary>
    /// Solves (Edge, Edge + Vector, or Project) with an optional resolved vector and builds a fresh caller-owned commit <see cref="Brep"/>.
    /// </summary>
    public Brep? BuildCommitGeometry(
        AlignParameters parameters,
        Vector3d? resolvedProjectionVector,
        out string? trimWarning,
        out string? error)
    {
        trimWarning = null;
        error = null;
        if (!IsInitialized || InputInfo is null || MasterSpec is null)
        {
            error = "AlignSolveService is not initialized.";
            return null;
        }

        if (!TryResolveActiveMaster(parameters, resolvedProjectionVector, out AlignMasterContext? activeMaster, out _, out string masterErr) ||
            activeMaster is null)
        {
            error = masterErr;
            return null;
        }

        Vec3? constraintVecCore = null;
        if (resolvedProjectionVector.HasValue && resolvedProjectionVector.Value.IsValid && resolvedProjectionVector.Value.Length > 1e-8)
        {
            Vector3d v = resolvedProjectionVector.Value;
            v.Unitize();
            constraintVecCore = RhinoEdgeSampler.ToVec3(v);
        }

        var coreResult = AlignSolver.Solve(
            InputInfo.CoreSurface,
            InputInfo.BoundarySide,
            activeMaster.MasterBoundary,
            parameters,
            _solverCache,
            constraintVecCore,
            ModelAbsoluteTolerance);

        if (!coreResult.Success || coreResult.Surface is null)
        {
            error = coreResult.ErrorMessage ?? "Align solver failed.";
            return null;
        }

        return AlignGeometryBridge.BuildAlignedBrep(
            coreResult.Surface, InputInfo, ModelAbsoluteTolerance, out trimWarning);
    }

    /// <summary>
    /// Builds a fresh caller-owned Rhino <see cref="Curve"/> along the solved projected boundary
    /// (for committing a Curve-on-Surface reference curve when <see cref="AlignParameters.NoCos"/> is false).
    /// </summary>
    public Curve? BuildProjectedCosCurve(AlignSolveOutput solvedOutput)
    {
        if (solvedOutput is null || !solvedOutput.Success || InputInfo is null)
            return null;

        if (solvedOutput.PreviewSurface is not null && solvedOutput.PreviewSurface.IsValid)
        {
            NurbsSurface s = solvedOutput.PreviewSurface;
            Curve? iso = InputInfo.BoundarySide switch
            {
                SurfaceBoundarySide.SouthVMin => s.IsoCurve(0, s.Domain(1).Min),
                SurfaceBoundarySide.NorthVMax => s.IsoCurve(0, s.Domain(1).Max),
                SurfaceBoundarySide.WestUMin => s.IsoCurve(1, s.Domain(0).Min),
                SurfaceBoundarySide.EastUMax => s.IsoCurve(1, s.Domain(0).Max),
                _ => null
            };
            if (iso is not null && iso.IsValid)
                return iso;
            iso?.Dispose();
        }

        if (MasterContext?.FullMasterCurve is not null && MasterContext.FullMasterCurve.IsValid)
            return MasterContext.FullMasterCurve.DuplicateCurve();

        if (solvedOutput.HandleAnchors?.AlignedBoundaryPolyline is { Length: >= 2 } poly)
        {
            Curve? interp = poly.Length >= 4 ? Curve.CreateInterpolatedCurve(poly, 3) : null;
            if (interp is not null && interp.IsValid)
                return interp;
            interp?.Dispose();
            return new PolylineCurve(poly);
        }

        return null;
    }

    /// <summary>
    /// Builds a fresh caller-owned projected COS curve, optionally extending both ends on the target surface(s)
    /// to surface boundaries via <see cref="Curve.ExtendOnSurface(CurveEnd, BrepFace)"/>, and reports the
    /// dominant support face plus normalized arc-length <paramref name="partialStart"/> / <paramref name="partialEnd"/>
    /// matching the original projected sub-range.
    /// </summary>
    public Curve? BuildProjectedCosCurve(
        RhinoDoc doc,
        AlignSolveOutput solvedOutput,
        bool extendToSurfaceBoundary,
        out Guid primarySupportObjectId,
        out int primarySupportFaceIndex,
        out double partialStart,
        out double partialEnd)
    {
        primarySupportObjectId = Guid.Empty;
        primarySupportFaceIndex = -1;
        partialStart = 0.0;
        partialEnd = 1.0;

        Curve? resultCurve = BuildProjectedCosCurve(solvedOutput);
        if (resultCurve is null || !resultCurve.IsValid)
        {
            resultCurve?.Dispose();
            return null;
        }

        RhinoDoc? effectiveDoc = doc ?? _doc;
        var targets = new List<(Guid ObjectId, Brep Brep, bool Owns)>();
        try
        {
            Point3d origStartPt = resultCurve.PointAtStart;
            Point3d origEndPt = resultCurve.PointAtEnd;
            Point3d origMidPt = resultCurve.PointAt(resultCurve.Domain.Mid);

            if (effectiveDoc is not null && MasterSpec is not null)
            {
                IReadOnlyList<Guid> parentIds = MasterSpec.GetParentObjectIds();
                for (int i = 0; i < parentIds.Count; i++)
                {
                    Guid id = parentIds[i];
                    if (id == Guid.Empty) continue;
                    var rhObj = effectiveDoc.Objects.FindId(id);
                    if (rhObj is null || rhObj.IsDeleted) continue;

                    if (RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out Brep? brep, out bool owns) &&
                        brep is not null && brep.Faces.Count > 0)
                    {
                        targets.Add((id, brep, owns));
                    }
                    else if (owns && brep is not null)
                    {
                        brep.Dispose();
                    }
                }
            }

            if (targets.Count > 0)
            {
                if (TryFindClosestTargetFace(origMidPt, targets, out Guid midObjId, out int midFaceIdx, out _) ||
                    TryFindClosestTargetFace(origStartPt, targets, out midObjId, out midFaceIdx, out _) ||
                    TryFindClosestTargetFace(origEndPt, targets, out midObjId, out midFaceIdx, out _))
                {
                    primarySupportObjectId = midObjId;
                    primarySupportFaceIndex = midFaceIdx;
                }

                if (extendToSurfaceBoundary)
                {
                    TryFindClosestTargetFace(origStartPt, targets, out _, out _, out BrepFace? startFace);
                    TryFindClosestTargetFace(origEndPt, targets, out _, out _, out BrepFace? endFace);

                    BoundingBox targetBBox = BoundingBox.Empty;
                    for (int i = 0; i < targets.Count; i++)
                        targetBBox.Union(targets[i].Brep.GetBoundingBox(false));

                    double origLen = resultCurve.GetLength();
                    double bboxDiag = targetBBox.IsValid ? targetBBox.Diagonal.Length : origLen;
                    double extLen = System.Math.Max(bboxDiag * 1.25, origLen * 2.0);
                    double pullTol = System.Math.Max(ModelAbsoluteTolerance, 1e-4);
                    double endVerifyTol = System.Math.Max(pullTol * 25.0, 0.05);

                    if (startFace is not null && endFace is not null && ReferenceEquals(startFace, endFace))
                    {
                        if (TrySmoothExtendAndPullOnFace(
                                resultCurve, CurveEnd.Both, startFace, extLen, pullTol,
                                origStartPt, origEndPt, origMidPt, endVerifyTol, out Curve? smoothExt) &&
                            smoothExt is not null)
                        {
                            resultCurve.Dispose();
                            resultCurve = smoothExt;
                        }
                        else
                        {
                            Curve? ext = resultCurve.ExtendOnSurface(CurveEnd.Both, startFace);
                            if (ext is not null && ext.IsValid && ext.GetLength() >= resultCurve.GetLength() - 1e-6)
                            {
                                resultCurve.Dispose();
                                resultCurve = ext;
                            }
                            else
                            {
                                ext?.Dispose();
                            }
                        }
                    }
                    else
                    {
                        if (startFace is not null)
                        {
                            if (TrySmoothExtendSingleEndAndJoin(
                                    resultCurve, CurveEnd.Start, startFace, extLen, pullTol,
                                    origStartPt, origEndPt, endVerifyTol, out Curve? smoothStart) &&
                                smoothStart is not null)
                            {
                                resultCurve.Dispose();
                                resultCurve = smoothStart;
                            }
                            else
                            {
                                Curve? extStart = resultCurve.ExtendOnSurface(CurveEnd.Start, startFace);
                                if (extStart is not null && extStart.IsValid && extStart.GetLength() >= resultCurve.GetLength() - 1e-6)
                                {
                                    resultCurve.Dispose();
                                    resultCurve = extStart;
                                }
                                else
                                {
                                    extStart?.Dispose();
                                }
                            }
                        }

                        if (endFace is not null)
                        {
                            if (TrySmoothExtendSingleEndAndJoin(
                                    resultCurve, CurveEnd.End, endFace, extLen, pullTol,
                                    origStartPt, origEndPt, endVerifyTol, out Curve? smoothEnd) &&
                                smoothEnd is not null)
                            {
                                resultCurve.Dispose();
                                resultCurve = smoothEnd;
                            }
                            else
                            {
                                Curve? extEnd = resultCurve.ExtendOnSurface(CurveEnd.End, endFace);
                                if (extEnd is not null && extEnd.IsValid && extEnd.GetLength() >= resultCurve.GetLength() - 1e-6)
                                {
                                    resultCurve.Dispose();
                                    resultCurve = extEnd;
                                }
                                else
                                {
                                    extEnd?.Dispose();
                                }
                            }
                        }
                    }
                }
            }

            // Compute normalized arc-length [partialStart, partialEnd] matching original projected endpoints.
            double totalLen = resultCurve.GetLength();
            if (totalLen > 1e-9 &&
                resultCurve.ClosestPoint(origStartPt, out double tS) &&
                resultCurve.ClosestPoint(origEndPt, out double tE))
            {
                if (tS > tE)
                {
                    resultCurve.Reverse();
                    resultCurve.ClosestPoint(origStartPt, out tS);
                    resultCurve.ClosestPoint(origEndPt, out tE);
                }

                Interval dom = resultCurve.Domain;
                double lenS = tS <= dom.Min + 1e-9 ? 0.0 : resultCurve.GetLength(new Interval(dom.Min, System.Math.Clamp(tS, dom.Min, dom.Max)));
                double lenE = tE >= dom.Max - 1e-9 ? totalLen : resultCurve.GetLength(new Interval(dom.Min, System.Math.Clamp(tE, dom.Min, dom.Max)));

                double pS = System.Math.Clamp(lenS / totalLen, 0.0, 1.0);
                double pE = System.Math.Clamp(lenE / totalLen, 0.0, 1.0);
                if (pS <= 1e-4) pS = 0.0;
                if (pE >= 1.0 - 1e-4) pE = 1.0;
                if (pE > pS + 1e-4)
                {
                    partialStart = pS;
                    partialEnd = pE;
                }
            }

            Curve ret = resultCurve;
            resultCurve = null; // Ownership transferred.
            return ret;
        }
        finally
        {
            resultCurve?.Dispose();
            foreach (var entry in targets)
            {
                if (entry.Owns)
                    entry.Brep.Dispose();
            }
        }
    }

    /// <summary>
    /// Switches the active master target in-session (e.g., from ProjectedSurface to an Edge COS curve)
    /// while keeping <see cref="InputInfo"/> intact, disposing previous master contexts and invalidating caches.
    /// </summary>
    public bool SwitchMasterSpec(RhinoDoc doc, AlignMasterSpec newMasterSpec, out string error)
    {
        error = string.Empty;
        if (_disposed || InputInfo is null)
        {
            error = "AlignSolveService is not initialized.";
            return false;
        }

        if (doc is null || newMasterSpec is null)
        {
            error = "Document and new master specification cannot be null.";
            return false;
        }

        _doc = doc;
        CaptureDocTolerances(doc);

        if (newMasterSpec.IsProjectedTarget)
        {
            if (!AlignGeometryBridge.TryValidateProjectedTargets(doc, newMasterSpec.ProjectedTargetObjectIds, out error))
                return false;

            _edgeMasterContext?.Dispose();
            _edgeMasterContext = null;
            InvalidateProjectedCache();
            MasterContext = null;
            MasterSpec = newMasterSpec;
            _solverCache.Invalidate();
            return true;
        }

        if (!AlignGeometryBridge.TryBuildMasterContext(doc, newMasterSpec, InputInfo, out var newCtx, out error) || newCtx is null)
            return false;

        _edgeMasterContext?.Dispose();
        _edgeMasterContext = newCtx;
        InvalidateProjectedCache();
        MasterContext = newCtx;
        MasterSpec = newMasterSpec;
        _solverCache.Invalidate();
        return true;
    }

    private static bool TryFindClosestTargetFace(
        Point3d query,
        IReadOnlyList<(Guid ObjectId, Brep Brep, bool Owns)> targets,
        out Guid objectId,
        out int faceIndex,
        out BrepFace? face)
    {
        objectId = Guid.Empty;
        faceIndex = -1;
        face = null;

        if (!query.IsValid || targets.Count == 0)
            return false;

        double bestDistSq = double.PositiveInfinity;
        for (int i = 0; i < targets.Count; i++)
        {
            var entry = targets[i];
            if (!entry.Brep.ClosestPoint(query, out Point3d cp, out ComponentIndex ci, out _, out _, 0.0, out _))
                continue;

            double dSq = query.DistanceToSquared(cp);
            if (dSq >= bestDistSq)
                continue;

            BrepFace? resolvedFace = null;
            if (ci.ComponentIndexType == ComponentIndexType.BrepFace &&
                ci.Index >= 0 && ci.Index < entry.Brep.Faces.Count)
            {
                resolvedFace = entry.Brep.Faces[ci.Index];
            }
            else
            {
                double fBestSq = double.PositiveInfinity;
                for (int f = 0; f < entry.Brep.Faces.Count; f++)
                {
                    BrepFace candidate = entry.Brep.Faces[f];
                    Surface s = candidate.UnderlyingSurface();
                    if (s.ClosestPoint(cp, out double u, out double v))
                    {
                        double fdSq = cp.DistanceToSquared(s.PointAt(u, v));
                        if (fdSq < fBestSq)
                        {
                            fBestSq = fdSq;
                            resolvedFace = candidate;
                        }
                    }
                }
            }

            if (resolvedFace is not null)
            {
                bestDistSq = dSq;
                objectId = entry.ObjectId;
                faceIndex = resolvedFace.FaceIndex;
                face = resolvedFace;
            }
        }

        return face is not null;
    }

    private static bool TrySmoothExtendAndPullOnFace(
        Curve srcCurve,
        CurveEnd side,
        BrepFace face,
        double extLen,
        double pullTol,
        Point3d origStart,
        Point3d origEnd,
        Point3d origMid,
        double endVerifyTol,
        out Curve? extendedCurve)
    {
        extendedCurve = null;
        Curve? ext3d = null;
        Curve[]? pulled = null;
        try
        {
            ext3d = srcCurve.Extend(side, extLen, CurveExtensionStyle.Smooth);
            if (ext3d is null || !ext3d.IsValid)
            {
                ext3d?.Dispose();
                ext3d = srcCurve.Extend(side, extLen, CurveExtensionStyle.Arc);
            }

            if (ext3d is null || !ext3d.IsValid)
                return false;

            pulled = ext3d.PullToBrepFace(face, pullTol);
            if (pulled is null || pulled.Length == 0)
                return false;

            int bestIdx = -1;
            double bestDistSq = double.PositiveInfinity;
            for (int i = 0; i < pulled.Length; i++)
            {
                Curve? cand = pulled[i];
                if (cand is null || !cand.IsValid) continue;
                if (!cand.ClosestPoint(origMid, out double tMid)) continue;
                double dSq = origMid.DistanceToSquared(cand.PointAt(tMid));
                if (dSq < bestDistSq)
                {
                    bestDistSq = dSq;
                    bestIdx = i;
                }
            }

            if (bestIdx < 0)
                return false;

            Curve best = pulled[bestIdx];
            double origLen = srcCurve.GetLength();
            if (best.GetLength() <= origLen + 1e-5)
                return false;

            if (!best.ClosestPoint(origStart, out double tS) || best.PointAt(tS).DistanceTo(origStart) > endVerifyTol ||
                !best.ClosestPoint(origEnd, out double tE) || best.PointAt(tE).DistanceTo(origEnd) > endVerifyTol)
            {
                return false;
            }

            extendedCurve = best;
            pulled[bestIdx] = null!; // Ownership transferred.
            return true;
        }
        finally
        {
            ext3d?.Dispose();
            if (pulled is not null)
            {
                for (int i = 0; i < pulled.Length; i++)
                    pulled[i]?.Dispose();
            }
        }
    }

    private static bool TrySmoothExtendSingleEndAndJoin(
        Curve srcCurve,
        CurveEnd side,
        BrepFace face,
        double extLen,
        double pullTol,
        Point3d origStart,
        Point3d origEnd,
        double endVerifyTol,
        out Curve? extendedCurve)
    {
        extendedCurve = null;
        Curve? ext3d = null;
        Curve? tail = null;
        Curve[]? pulledTails = null;
        Curve[]? joined = null;
        try
        {
            ext3d = srcCurve.Extend(side, extLen, CurveExtensionStyle.Smooth);
            if (ext3d is null || !ext3d.IsValid)
            {
                ext3d?.Dispose();
                ext3d = srcCurve.Extend(side, extLen, CurveExtensionStyle.Arc);
            }

            if (ext3d is null || !ext3d.IsValid)
                return false;

            Point3d anchorPt = side == CurveEnd.Start ? srcCurve.PointAtStart : srcCurve.PointAtEnd;
            if (!ext3d.ClosestPoint(anchorPt, out double tAnchor))
                return false;

            Interval dom = ext3d.Domain;
            tail = side == CurveEnd.Start
                ? ext3d.Trim(dom.Min, tAnchor)
                : ext3d.Trim(tAnchor, dom.Max);
            if (tail is null || !tail.IsValid || tail.GetLength() <= 1e-5)
                return false;

            pulledTails = tail.PullToBrepFace(face, pullTol);
            if (pulledTails is null || pulledTails.Length == 0)
                return false;

            int bestTailIdx = -1;
            double bestDistSq = double.PositiveInfinity;
            for (int i = 0; i < pulledTails.Length; i++)
            {
                Curve? cand = pulledTails[i];
                if (cand is null || !cand.IsValid) continue;
                double dStart = anchorPt.DistanceToSquared(cand.PointAtStart);
                double dEnd = anchorPt.DistanceToSquared(cand.PointAtEnd);
                double dMin = System.Math.Min(dStart, dEnd);
                if (dMin < bestDistSq)
                {
                    bestDistSq = dMin;
                    bestTailIdx = i;
                }
            }

            if (bestTailIdx < 0 || System.Math.Sqrt(bestDistSq) > endVerifyTol)
                return false;

            double joinTol = System.Math.Max(pullTol * 10.0, 0.01);
            joined = Curve.JoinCurves(new[] { srcCurve, pulledTails[bestTailIdx] }, joinTol);
            if (joined is null || joined.Length != 1 || joined[0] is null || !joined[0].IsValid)
                return false;

            Curve combined = joined[0];
            if (combined.GetLength() <= srcCurve.GetLength() + 1e-5)
                return false;

            if (!combined.ClosestPoint(origStart, out double tS) || combined.PointAt(tS).DistanceTo(origStart) > endVerifyTol ||
                !combined.ClosestPoint(origEnd, out double tE) || combined.PointAt(tE).DistanceTo(origEnd) > endVerifyTol)
            {
                return false;
            }

            extendedCurve = combined;
            joined[0] = null!; // Ownership transferred.
            return true;
        }
        finally
        {
            ext3d?.Dispose();
            tail?.Dispose();
            if (pulledTails is not null)
            {
                for (int i = 0; i < pulledTails.Length; i++)
                    pulledTails[i]?.Dispose();
            }
            if (joined is not null)
            {
                for (int i = 0; i < joined.Length; i++)
                    joined[i]?.Dispose();
            }
        }
    }

    /// <summary>
    /// Computes the exact start and end corner departure skew angles (in degrees, clamped to [-75, +75] and rounded to 0.1 deg)
    /// of <paramref name="solvedSurface"/> against the service's current active <see cref="MasterContext"/> at
    /// [<paramref name="partialStart"/>, <paramref name="partialEnd"/>], matching <see cref="AlignSolver"/>'s exact sign convention.
    /// </summary>
    public bool TryComputeCornerSkewAnglesForCurrentMaster(
        BSplineSurfaceData? solvedSurface,
        double partialStart,
        double partialEnd,
        bool flipMasterDirection,
        bool flipMasterNormal,
        out double startDeg,
        out double endDeg,
        bool flipTangent = false)
    {
        startDeg = 0.0;
        endDeg = 0.0;
        if (_disposed || InputInfo is null || MasterContext is null || solvedSurface is null)
            return false;

        double t0 = System.Math.Clamp(partialStart, 0.0, 1.0);
        double t1 = System.Math.Clamp(partialEnd, 0.0, 1.0);
        if (t1 < t0) (t0, t1) = (t1, t0);

        var canonical = AlignCanonicalizer.ToCanonical(solvedSurface, InputInfo.BoundarySide, out _);
        EdgeSample msStart = MasterContext.MasterBoundary.EvaluateAt(t0, flipMasterDirection, flipMasterNormal, flipTangent);
        EdgeSample msEnd = MasterContext.MasterBoundary.EvaluateAt(t1, flipMasterDirection, flipMasterNormal, flipTangent);

        startDeg = MeasureCornerSkewDeg(canonical, 0.0, msStart);
        endDeg = MeasureCornerSkewDeg(canonical, 1.0, msEnd);
        return true;
    }

    private static double MeasureCornerSkewDeg(BSplineSurfaceData canonical, double uParam, in EdgeSample ms)
    {
        BSplineBasis.EvaluateSurfaceRational(canonical, uParam, 0.0, out _, out _, out Vec3 sv, out _, out _, out _);

        Vec3 proj = sv.ProjectOntoPlane(ms.SurfaceNormal);
        if (!proj.TryUnitize(out Vec3 curDir))
            return 0.0;
        if (Vec3.Dot(curDir, ms.CrossTangent) < 0.0)
            curDir = -curDir;

        double cosT = Vec3.Dot(curDir, ms.CrossTangent);
        double sinT = Vec3.Dot(curDir, ms.EdgeTangent);
        double deg = System.Math.Atan2(sinT, cosT) * (180.0 / System.Math.PI);
        return System.Math.Round(System.Math.Clamp(deg, -75.0, 75.0), 1);
    }

    private static double ComputeMeasuredSkewDeg(Vector3d curDir, Vector3d crossDir, Vector3d edgeDir)
    {
        if (!curDir.IsValid || !crossDir.IsValid || !edgeDir.IsValid || curDir.Length <= 1e-8)
            return 0.0;

        Vector3d uCur = curDir;
        Vector3d uCross = crossDir;
        Vector3d uEdge = edgeDir;
        if (!uCur.Unitize() || !uCross.Unitize() || !uEdge.Unitize())
            return 0.0;
        if (Vector3d.Multiply(uCur, uCross) < 0.0)
            uCur.Reverse();

        double cosT = Vector3d.Multiply(uCur, uCross);
        double sinT = Vector3d.Multiply(uCur, uEdge);
        double deg = System.Math.Atan2(sinT, cosT) * (180.0 / System.Math.PI);
        return System.Math.Round(System.Math.Clamp(deg, -75.0, 75.0), 1);
    }

    /// <summary>
    /// Converts pure-Core <see cref="AlignDiagnosticsResult"/> stations into four <see cref="DeviationCombStation"/>
    /// arrays (G0, G1, G2, G3) ready for <see cref="DeviationCombRenderer.DrawComb"/>.
    /// </summary>
    public static void BuildDeviationCombs(
        AlignDiagnosticsResult diag,
        double posTol,
        double angleTolDeg,
        double g2AliasTol,
        double g3RateTol,
        out DeviationCombStation[] g0,
        out DeviationCombStation[] g1,
        out DeviationCombStation[] g2,
        out DeviationCombStation[] g3)
    {
        int n = diag?.Stations?.Length ?? 0;
        if (n == 0)
        {
            g0 = g1 = g2 = g3 = Array.Empty<DeviationCombStation>();
            return;
        }

        g0 = new DeviationCombStation[n];
        g1 = new DeviationCombStation[n];
        g2 = new DeviationCombStation[n];
        g3 = new DeviationCombStation[n];

        double effPosTol = System.Math.Max(posTol, 1e-6);
        double effAngTol = System.Math.Max(angleTolDeg, 1e-4);
        double effG2Tol = System.Math.Max(g2AliasTol, 1e-4);
        double effG3Tol = System.Math.Max(g3RateTol, 1e-5);

        string peakG0Label = $"G0 {diag!.Metrics.MaxPositionError:F4}";
        string peakG1Label = $"G1 {diag.Metrics.MaxTangentAngleDeg:F2}\u00B0";
        string peakG2Label = $"G2 {diag.Metrics.MaxCurvatureAliasError:F3}";
        string peakG3Label = $"G3 {diag.Metrics.MaxCurvatureRateError:F4}";

        for (int i = 0; i < n; i++)
        {
            AlignDeviationStation st = diag.Stations[i];
            Point3d pos = RhinoEdgeSampler.ToPoint3d(st.Position);
            Vector3d normal = RhinoEdgeSampler.ToVector3d(st.SurfaceNormal);
            if (!normal.Unitize())
                normal = Vector3d.ZAxis;

            Vector3d posDir = RhinoEdgeSampler.ToVector3d(st.PositionErrorVector);
            if (!posDir.Unitize())
                posDir = normal;

            double signedG2Alias = st.CurvatureSignedDiff < 0.0 ? -st.CurvatureAliasError : st.CurvatureAliasError;

            g0[i] = new DeviationCombStation(pos, posDir, st.PositionError, effPosTol, peakG0Label);
            g1[i] = new DeviationCombStation(pos, normal, st.TangentAngleDeg, effAngTol, peakG1Label);
            g2[i] = new DeviationCombStation(pos, normal, signedG2Alias, effG2Tol, peakG2Label);
            g3[i] = new DeviationCombStation(pos, normal, st.CurvatureRateSignedDiff, effG3Tol, peakG3Label);
        }
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;
        ClearState();
    }

    // -------------------------------------------------------------------------
    // Internal Helpers
    // -------------------------------------------------------------------------

    private void ClearState()
    {
        InputInfo?.Dispose();
        InputInfo = null;
        _edgeMasterContext?.Dispose();
        _edgeMasterContext = null;
        InvalidateProjectedCache();
        MasterContext = null;
        MasterSpec = null;
        _doc = null;
        _solverCache.Invalidate();
    }

    private void InvalidateProjectedCache()
    {
        _projectedMasterContext?.Dispose();
        _projectedMasterContext = null;
        _projectedCacheKey = null;
        _projectedWarnings = Array.Empty<string>();
    }

    private bool TryResolveActiveMaster(
        AlignParameters parameters,
        Vector3d? resolvedProjectionVector,
        out AlignMasterContext? activeMaster,
        out IReadOnlyList<string> preWarnings,
        out string error)
    {
        activeMaster = null;
        preWarnings = Array.Empty<string>();
        error = string.Empty;

        if (parameters.AlignmentType == SurfaceAlignmentType.Project)
        {
            if (_doc is null || InputInfo is null || MasterSpec is null)
            {
                error = "AlignSolveService document or input state is unavailable for Project mode.";
                return false;
            }

            IReadOnlyList<Guid> targetIds = MasterSpec.GetParentObjectIds();
            if (targetIds.Count == 0)
            {
                error = "No target surfaces available for Project alignment.";
                return false;
            }

            string cacheKey = BuildProjectedCacheKey(targetIds, parameters.VectorSpec.Mode, resolvedProjectionVector, parameters.ShrinkToFit);
            if (_projectedMasterContext is not null && string.Equals(_projectedCacheKey, cacheKey, StringComparison.Ordinal))
            {
                if (!ReferenceEquals(MasterContext, _projectedMasterContext))
                    _solverCache.Invalidate();
                MasterContext = _projectedMasterContext;
                activeMaster = _projectedMasterContext;
                preWarnings = _projectedWarnings;
                return true;
            }

            if (!AlignGeometryBridge.TryBuildProjectedMasterContext(
                    _doc,
                    targetIds,
                    InputInfo,
                    parameters.VectorSpec,
                    resolvedProjectionVector,
                    parameters.ShrinkToFit,
                    out AlignMasterContext? projCtx,
                    out IReadOnlyList<string> projWarns,
                    out error) || projCtx is null)
            {
                preWarnings = projWarns;
                return false;
            }

            InvalidateProjectedCache();
            _projectedMasterContext = projCtx;
            _projectedCacheKey = cacheKey;
            _projectedWarnings = projWarns;
            MasterContext = projCtx;
            _solverCache.Invalidate();

            activeMaster = projCtx;
            preWarnings = projWarns;
            return true;
        }

        if (_edgeMasterContext is null)
        {
            error = "Edge alignment requires a master edge, curve, or isoparm selection.";
            return false;
        }

        if (!ReferenceEquals(MasterContext, _edgeMasterContext))
            _solverCache.Invalidate();

        MasterContext = _edgeMasterContext;
        activeMaster = _edgeMasterContext;
        return true;
    }

    private static string BuildProjectedCacheKey(
        IReadOnlyList<Guid> targetIds,
        AlignVectorMode mode,
        Vector3d? resolvedDirection,
        bool shrinkToFit)
    {
        var sb = new System.Text.StringBuilder(128);
        for (int i = 0; i < targetIds.Count; i++)
        {
            if (i > 0) sb.Append(',');
            sb.Append(targetIds[i].ToString("N"));
        }
        sb.Append('|').Append((int)mode).Append('|').Append(shrinkToFit ? '1' : '0');
        if (mode != AlignVectorMode.Normal && resolvedDirection.HasValue && resolvedDirection.Value.IsValid && resolvedDirection.Value.Length > 1e-8)
        {
            Vector3d d = resolvedDirection.Value;
            d.Unitize();
            sb.Append('|')
              .Append(System.Math.Round(d.X, 6))
              .Append(',')
              .Append(System.Math.Round(d.Y, 6))
              .Append(',')
              .Append(System.Math.Round(d.Z, 6));
        }
        return sb.ToString();
    }

    private static IReadOnlyList<string> MergeWarnings(IReadOnlyList<string> first, IReadOnlyList<string> second)
    {
        if (first.Count == 0) return second;
        if (second.Count == 0) return first;
        var merged = new List<string>(first.Count + second.Count);
        merged.AddRange(first);
        merged.AddRange(second);
        return merged;
    }

    private void CaptureDocTolerances(RhinoDoc? doc)
    {
        if (doc is null)
            return;
        ModelAbsoluteTolerance = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-5);
        // Use Class-A 0.1 deg default or tighter if document angle tolerance is smaller.
        ModelAngleToleranceDeg = System.Math.Clamp(doc.ModelAngleToleranceDegrees, 0.01, 0.5);
    }

    private static AlignHandleAnchors BuildHandleAnchors(
        BSplineSurfaceData solvedCore,
        SurfaceBoundarySide side,
        AlignMasterContext masterCtx,
        AlignParameters parameters,
        AlignBaseArmLengths baseArms,
        Vector3d? resolvedProjectionVector)
    {
        var canonical = AlignCanonicalizer.ToCanonical(solvedCore, side, out _);
        int nV = canonical.VCount;

        // Evaluate 65-point polyline along the aligned edge (v = 0) and active edge length.
        const int polyCount = 65;
        var poly = new Point3d[polyCount];
        double edgeLen = 0.0;
        for (int k = 0; k < polyCount; k++)
        {
            double u = (double)k / (polyCount - 1);
            BSplineBasis.EvaluateSurfaceRational(canonical, u, 0.0, out Vec3 pt, out _, out _, out _, out _, out _);
            poly[k] = RhinoEdgeSampler.ToPoint3d(pt);
            if (k > 0)
                edgeLen += poly[k - 1].DistanceTo(poly[k]);
        }

        // Continuity pill at edge midpoint (u = 0.5, v = 0.0).
        BSplineBasis.EvaluateSurfaceRational(canonical, 0.5, 0.0, out Vec3 midPt, out Vec3 midSu, out Vec3 midSv, out _, out _, out _);
        Vector3d midNormal = RhinoEdgeSampler.ToVector3d(Vec3.Cross(midSu, midSv).UnitizeOrDefault(Vec3.ZAxis));

        // Partial handle points & tangents on master curve.
        double t0 = parameters.Partial ? System.Math.Clamp(parameters.PartialStart, 0.0, 1.0) : 0.0;
        double t1 = parameters.Partial ? System.Math.Clamp(parameters.PartialEnd, 0.0, 1.0) : 1.0;
        if (t1 < t0) (t0, t1) = (t1, t0);
        double tMid = 0.5 * (t0 + t1);

        double evalT0 = parameters.FlipMasterDirection ? (1.0 - t0) : t0;
        double evalT1 = parameters.FlipMasterDirection ? (1.0 - t1) : t1;
        Interval mDom = masterCtx.FullMasterCurve.Domain;
        double p0Dom = ResolveCurveParam(masterCtx.FullMasterCurve, mDom, evalT0, masterCtx.UseArcLengthPartial);
        double p1Dom = ResolveCurveParam(masterCtx.FullMasterCurve, mDom, evalT1, masterCtx.UseArcLengthPartial);

        Point3d partStartPt = masterCtx.FullMasterCurve.PointAt(p0Dom);
        Point3d partEndPt = masterCtx.FullMasterCurve.PointAt(p1Dom);
        Vector3d partStartTan = masterCtx.FullMasterCurve.TangentAt(p0Dom);
        Vector3d partEndTan = masterCtx.FullMasterCurve.TangentAt(p1Dom);
        if (parameters.FlipMasterDirection)
        {
            partStartTan.Reverse();
            partEndTan.Reverse();
        }
        if (!partStartTan.Unitize()) partStartTan = Vector3d.XAxis;
        if (!partEndTan.Unitize()) partEndTan = Vector3d.XAxis;

        // Compute fixed outward ReferenceAxis in Master tangent plane at u = 0, 0.5, 1 (never depends on scale sign).
        const double maxSkewRad = 75.0 * System.Math.PI / 180.0;
        EdgeSample msStart = masterCtx.MasterBoundary.EvaluateAt(t0, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);
        EdgeSample msMid = masterCtx.MasterBoundary.EvaluateAt(tMid, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);
        EdgeSample msEnd = masterCtx.MasterBoundary.EvaluateAt(t1, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);

        Vec3? startAdjTan = parameters.FlipMasterDirection
            ? masterCtx.MasterBoundary.AdjacentEndTangent
            : masterCtx.MasterBoundary.AdjacentStartTangent;
        Vec3? endAdjTan = parameters.FlipMasterDirection
            ? masterCtx.MasterBoundary.AdjacentStartTangent
            : masterCtx.MasterBoundary.AdjacentEndTangent;
        if (parameters.FlipTangent)
        {
            if (startAdjTan.HasValue) startAdjTan = -startAdjTan.Value;
            if (endAdjTan.HasValue) endAdjTan = -endAdjTan.Value;
        }
        if (parameters.Partial)
        {
            if (t0 > 1e-3) startAdjTan = null;
            if (t1 < 1.0 - 1e-3) endAdjTan = null;
        }

        double ComputeTiltRad(in EdgeSample ms, AlignOuterEdgeMode mode, double skewDeg, Vec3? adjTan)
        {
            if (mode == AlignOuterEdgeMode.Skew)
                return System.Math.Clamp(skewDeg * (System.Math.PI / 180.0), -maxSkewRad, maxSkewRad);

            Vec3? raw = adjTan ?? ms.IsoCrossDirection;
            if (!raw.HasValue)
                return 0.0;

            Vec3 proj = raw.Value.ProjectOntoPlane(ms.SurfaceNormal);
            if (!proj.TryUnitize(out var uProj))
                return 0.0;
            if (Vec3.Dot(uProj, ms.CrossTangent) < 0.0)
                uProj = -uProj;

            double cosT = Vec3.Dot(uProj, ms.CrossTangent);
            if (adjTan.HasValue && cosT < 0.42261826174069944)
                return 0.0;
            double sinT = Vec3.Dot(uProj, ms.EdgeTangent);
            return System.Math.Clamp(System.Math.Atan2(sinT, cosT), -maxSkewRad, maxSkewRad);
        }

        double startTiltRad = ComputeTiltRad(msStart, parameters.StartOuterEdge, parameters.StartSkewAngleDeg, startAdjTan);
        double endTiltRad = ComputeTiltRad(msEnd, parameters.EffectiveEndOuterEdge, parameters.EffectiveEndSkewAngleDeg, endAdjTan);
        double midTiltRad = 0.5 * (startTiltRad + endTiltRad);

        Vector3d ComputeRefAxis(in EdgeSample ms, double tiltRad)
        {
            Vec3 d = (ms.CrossTangent * System.Math.Cos(tiltRad) + ms.EdgeTangent * System.Math.Sin(tiltRad))
                .UnitizeOrDefault(ms.CrossTangent);
            Vector3d v = RhinoEdgeSampler.ToVector3d(d);
            if (!v.Unitize()) v = Vector3d.YAxis;
            return v;
        }

        Vector3d refAxisStart = ComputeRefAxis(msStart, startTiltRad);
        Vector3d refAxisMid = ComputeRefAxis(msMid, midTiltRad);
        Vector3d refAxisEnd = ComputeRefAxis(msEnd, endTiltRad);

        // Build signed Tangent / Curvature / G3 scale arrow anchors at u = 0, 0.5 (truly centered!), 1.
        double s1Start = parameters.StartTangentScale;
        double s1End = parameters.EffectiveEndTangentScale;
        double s1Mid = 0.5 * (s1Start + s1End);

        double s2Start = parameters.StartCurvatureScale;
        double s2End = parameters.EffectiveEndCurvatureScale;
        double s2Mid = 0.5 * (s2Start + s2End);

        double s3Start = parameters.StartG3Scale;
        double s3End = parameters.EffectiveEndG3Scale;
        double s3Mid = 0.5 * (s3Start + s3End);

        AlignScaleArrowAnchor MakeRowArrow(
            double uFrac,
            int rowBase,
            int rowTip,
            Vector3d refAxis,
            double baseArmLen,
            double scaleVal)
        {
            if (rowTip >= nV)
                return default;
            Point3d baseOrigin = RhinoEdgeSampler.ToPoint3d(AlignSolver.EvaluateCanonicalRowPoint(canonical, rowBase, uFrac));
            Point3d handlePos = RhinoEdgeSampler.ToPoint3d(AlignSolver.EvaluateCanonicalRowPoint(canonical, rowTip, uFrac));
            double safeBaseLen = System.Math.Max(baseArmLen, 1e-4);
            return new AlignScaleArrowAnchor(
                HandlePosition: handlePos,
                BaseOrigin: baseOrigin,
                ReferenceAxis: refAxis,
                BaseArmLength: safeBaseLen,
                CurrentScale: scaleVal,
                CurrentLength: scaleVal * safeBaseLen);
        }

        // Build corner Skew protractor anchors at Start (u=0) and End (u=1) with per-corner DialRadius = 0.5 * ||P1 - P0||.
        double ComputeCornerDialRadius(double uFrac, double fallbackArm01)
        {
            Point3d p0 = RhinoEdgeSampler.ToPoint3d(AlignSolver.EvaluateCanonicalRowPoint(canonical, 0, uFrac));
            Point3d p1 = nV >= 2
                ? RhinoEdgeSampler.ToPoint3d(AlignSolver.EvaluateCanonicalRowPoint(canonical, 1, uFrac))
                : p0;
            double cvSpan = p0.DistanceTo(p1);
            if (cvSpan < 1e-4)
                cvSpan = System.Math.Max(fallbackArm01, 1e-4);
            double minRadius = System.Math.Clamp(edgeLen * 0.08, 0.25, 5.0);
            double maxRadius = System.Math.Max(cvSpan * 0.75, System.Math.Max(minRadius, 1.0));
            return System.Math.Clamp(cvSpan * 0.5, minRadius, maxRadius);
        }

        double startDialRadius = ComputeCornerDialRadius(0.0, baseArms.StartArm01);
        double endDialRadius = ComputeCornerDialRadius(1.0, baseArms.EndArm01);

        AlignCornerSkewAnchor MakeCornerSkew(double uParam, in EdgeSample ms, Vector3d fixedRefAxis, double skewDeg, double dialRadius)
        {
            BSplineBasis.EvaluateSurfaceRational(canonical, uParam, 0.0, out Vec3 p, out _, out Vec3 sv, out _, out _, out _);

            Vector3d n = RhinoEdgeSampler.ToVector3d(ms.SurfaceNormal);
            if (!n.Unitize()) n = Vector3d.ZAxis;
            Vector3d c = RhinoEdgeSampler.ToVector3d(ms.CrossTangent);
            if (!c.Unitize()) c = Vector3d.YAxis;
            Vector3d e = RhinoEdgeSampler.ToVector3d(ms.EdgeTangent);
            if (!e.Unitize()) e = Vector3d.XAxis;

            Vector3d curDir = RhinoEdgeSampler.ToVector3d(sv.ProjectOntoPlane(ms.SurfaceNormal));
            if (!curDir.Unitize())
                curDir = fixedRefAxis;
            else if (Vector3d.Multiply(curDir, c) < 0.0)
                curDir.Reverse();

            return new AlignCornerSkewAnchor(
                Origin: RhinoEdgeSampler.ToPoint3d(p),
                CrossDir: c,
                EdgeDir: e,
                CurrentDir: curDir,
                SurfaceNormal: n,
                CurrentSkewDeg: skewDeg,
                DialRadius: dialRadius);
        }

        bool wantVectorGuide =
            parameters.AlignmentType == SurfaceAlignmentType.Project ||
            (parameters.AlignmentType == SurfaceAlignmentType.Edge &&
             parameters.VectorConstraint &&
             parameters.Continuity >= ContinuityOrder.G1);

        bool showVectorGuide = false;
        Vector3d vectorGuideDir = Vector3d.ZAxis;
        if (wantVectorGuide)
        {
            if (parameters.VectorSpec.Mode == AlignVectorMode.Normal)
            {
                vectorGuideDir = midNormal;
                showVectorGuide = vectorGuideDir.IsValid && vectorGuideDir.Length > 0.5;
            }
            else if (resolvedProjectionVector.HasValue && resolvedProjectionVector.Value.IsValid && resolvedProjectionVector.Value.Length > 1e-6)
            {
                vectorGuideDir = resolvedProjectionVector.Value;
                vectorGuideDir.Unitize();
                showVectorGuide = true;
            }
        }

        // Flip Tangent clickable arrow anchored at u = 0.25 (clear of Start Skew/Partial, Mid Pill/Scale, and End handles).
        double tQuarter = t0 + 0.25 * (t1 - t0);
        EdgeSample msQuarter = masterCtx.MasterBoundary.EvaluateAt(tQuarter, parameters.FlipMasterDirection, parameters.FlipMasterNormal, parameters.FlipTangent);
        BSplineBasis.EvaluateSurfaceRational(canonical, 0.25, 0.0, out Vec3 qPt, out _, out Vec3 svQuarter, out _, out _, out _);
        Point3d flipTanOrigin = RhinoEdgeSampler.ToPoint3d(qPt);
        Vector3d flipTanDir = RhinoEdgeSampler.ToVector3d(svQuarter.ProjectOntoPlane(msQuarter.SurfaceNormal));
        if (!flipTanDir.Unitize())
            flipTanDir = RhinoEdgeSampler.ToVector3d(msQuarter.CrossTangent.UnitizeOrDefault(Vec3.YAxis));
        flipTanDir.Unitize();

        Point3d pillPoint = RhinoEdgeSampler.ToPoint3d(midPt);

        return new AlignHandleAnchors
        {
            ContinuityPillPoint = pillPoint,
            ContinuityPillNormal = midNormal,
            PartialStartPoint = partStartPt,
            PartialStartTangent = partStartTan,
            PartialStartSnappedToEnd = t0 <= 1e-4,
            PartialEndPoint = partEndPt,
            PartialEndTangent = partEndTan,
            PartialEndSnappedToEnd = t1 >= 1.0 - 1e-4,
            ActiveEdgeLength = edgeLen,

            StartTangentArrow = MakeRowArrow(0.0, 0, 1, refAxisStart, baseArms.StartArm01, s1Start),
            CenterTangentArrow = MakeRowArrow(0.5, 0, 1, refAxisMid, baseArms.MidArm01, s1Mid),
            EndTangentArrow = MakeRowArrow(1.0, 0, 1, refAxisEnd, baseArms.EndArm01, s1End),

            StartCurvatureArrow = MakeRowArrow(0.0, 1, 2, refAxisStart, baseArms.StartArm12, s2Start),
            CenterCurvatureArrow = MakeRowArrow(0.5, 1, 2, refAxisMid, baseArms.MidArm12, s2Mid),
            EndCurvatureArrow = MakeRowArrow(1.0, 1, 2, refAxisEnd, baseArms.EndArm12, s2End),

            StartG3Arrow = MakeRowArrow(0.0, 2, 3, refAxisStart, baseArms.StartArm23, s3Start),
            CenterG3Arrow = MakeRowArrow(0.5, 2, 3, refAxisMid, baseArms.MidArm23, s3Mid),
            EndG3Arrow = MakeRowArrow(1.0, 2, 3, refAxisEnd, baseArms.EndArm23, s3End),

            StartCornerSkew = MakeCornerSkew(0.0, msStart, refAxisStart, parameters.StartSkewAngleDeg, startDialRadius),
            EndCornerSkew = MakeCornerSkew(1.0, msEnd, refAxisEnd, parameters.EffectiveEndSkewAngleDeg, endDialRadius),

            VectorGuideOrigin = pillPoint,
            VectorGuideDirection = vectorGuideDir,
            ShowVectorGuide = showVectorGuide,

            FlipTangentArrowOrigin = flipTanOrigin,
            FlipTangentArrowDirection = flipTanDir,

            AlignedBoundaryPolyline = poly
        };
    }

    private static double ResolveCurveParam(Curve curve, Interval domain, double normalizedFrac, bool useArcLength)
    {
        double f = System.Math.Clamp(normalizedFrac, 0.0, 1.0);
        if (useArcLength && curve.NormalizedLengthParameter(f, out double tLen))
            return tLen;
        return domain.ParameterAt(f);
    }
}
