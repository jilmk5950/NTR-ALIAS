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
    private bool _disposed;

    public bool IsInitialized => !_disposed && InputInfo is not null && MasterContext is not null;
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
        CaptureDocTolerances(doc);

        if (!AlignGeometryBridge.TryResolveInputEdge(doc, inputRef, out var inputInfo, out error) || inputInfo is null)
            return false;

        if (!AlignGeometryBridge.TryBuildMasterContext(doc, masterSpec, inputInfo, out var masterCtx, out error) || masterCtx is null)
        {
            inputInfo.Dispose();
            return false;
        }

        InputInfo = inputInfo;
        MasterSpec = masterSpec;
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
        CaptureDocTolerances(doc);

        if (!AlignGeometryBridge.TryResolveInputFromSnapshot(
                doc, inputObjectId, side, baseCoreSnapshot, baseBrepSnapshot,
                out var inputInfo, out error) || inputInfo is null)
        {
            return false;
        }

        if (!AlignGeometryBridge.TryBuildMasterContext(doc, masterSpec, inputInfo, out var masterCtx, out error) || masterCtx is null)
        {
            inputInfo.Dispose();
            return false;
        }

        InputInfo = inputInfo;
        MasterSpec = masterSpec;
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

        CaptureDocTolerances(doc);
        if (!AlignGeometryBridge.TryBuildMasterContext(doc, MasterSpec, InputInfo, out var newCtx, out error) || newCtx is null)
            return false;

        MasterContext?.Dispose();
        MasterContext = newCtx;
        _solverCache.Invalidate();
        return true;
    }

    /// <summary>
    /// Solves Align for <paramref name="parameters"/> and produces a caller-owned <see cref="AlignSolveOutput"/>
    /// containing preview geometry, CV grids, deviation combs, and 3D handle anchors.
    /// </summary>
    public bool TrySolve(AlignParameters parameters, out AlignSolveOutput? output)
    {
        output = null;
        if (!IsInitialized || InputInfo is null || MasterContext is null || parameters is null)
            return false;

        var coreResult = AlignSolver.Solve(
            InputInfo.CoreSurface,
            InputInfo.BoundarySide,
            MasterContext.MasterBoundary,
            parameters,
            _solverCache);

        if (!coreResult.Success || coreResult.Surface is null)
        {
            output = new AlignSolveOutput
            {
                Success = false,
                ErrorMessage = coreResult.ErrorMessage ?? "Align solver failed.",
                CoreResult = coreResult,
                OriginalControlPoints = InputInfo.OriginalControlPoints,
                Warnings = coreResult.Warnings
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

            var warnings = new List<string>(coreResult.Warnings);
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
                MasterContext,
                parameters,
                coreResult.BaseArmLengths);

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
    {
        trimWarning = null;
        error = null;
        if (!IsInitialized || InputInfo is null || MasterContext is null)
        {
            error = "AlignSolveService is not initialized.";
            return null;
        }

        var coreResult = AlignSolver.Solve(
            InputInfo.CoreSurface,
            InputInfo.BoundarySide,
            MasterContext.MasterBoundary,
            parameters,
            _solverCache);

        if (!coreResult.Success || coreResult.Surface is null)
        {
            error = coreResult.ErrorMessage ?? "Align solver failed.";
            return null;
        }

        return AlignGeometryBridge.BuildAlignedBrep(
            coreResult.Surface, InputInfo, ModelAbsoluteTolerance, out trimWarning);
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
        MasterContext?.Dispose();
        MasterContext = null;
        MasterSpec = null;
        _solverCache.Invalidate();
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
        AlignBaseArmLengths baseArms)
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
        EdgeSample msStart = masterCtx.MasterBoundary.EvaluateAt(t0, parameters.FlipMasterDirection, parameters.FlipMasterNormal);
        EdgeSample msMid = masterCtx.MasterBoundary.EvaluateAt(tMid, parameters.FlipMasterDirection, parameters.FlipMasterNormal);
        EdgeSample msEnd = masterCtx.MasterBoundary.EvaluateAt(t1, parameters.FlipMasterDirection, parameters.FlipMasterNormal);

        Vec3? startAdjTan = parameters.FlipMasterDirection
            ? masterCtx.MasterBoundary.AdjacentEndTangent
            : masterCtx.MasterBoundary.AdjacentStartTangent;
        Vec3? endAdjTan = parameters.FlipMasterDirection
            ? masterCtx.MasterBoundary.AdjacentStartTangent
            : masterCtx.MasterBoundary.AdjacentEndTangent;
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

        return new AlignHandleAnchors
        {
            ContinuityPillPoint = RhinoEdgeSampler.ToPoint3d(midPt),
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
