using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// 3D viewport manipulator anchor frames computed from a solved Curve Align result.
/// </summary>
public sealed class CurveAlignHandleAnchors
{
    public Point3d ContinuityPillPoint { get; init; }
    public Vector3d ContinuityPillNormal { get; init; }

    public Point3d AttachPoint { get; init; }
    public Vector3d AttachTangent { get; init; }
    public bool AttachSnappedToEnd { get; init; }

    public bool IsSurfaceInteriorAttach { get; init; }
    public Point3d SurfaceAttachPoint { get; init; }
    public Vector3d SurfaceAttachNormal { get; init; }

    public AlignScaleArrowAnchor TangentArrow { get; init; }
    public AlignScaleArrowAnchor CurvatureArrow { get; init; }
    public AlignScaleArrowAnchor G3Arrow { get; init; }

    public bool HasVectorGuide { get; init; }
    public Point3d VectorGuideOrigin { get; init; }
    public Vector3d VectorGuideDirection { get; init; }

    public Point3d[] AlignedCurvePolyline { get; init; } = Array.Empty<Point3d>();
}

/// <summary>
/// Caller-owned output produced by <see cref="CurveAlignSolveService.TrySolve"/>, bundling Rhino preview geometry,
/// CV arrays for active &amp; proxy hull rendering, continuity diagnostics, and 3D manipulator anchors.
/// </summary>
public sealed class CurveAlignSolveOutput : IDisposable
{
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public required CurveAlignSolveResult CoreResult { get; init; }
    public CurveAlignBaseArmLengths BaseArmLengths => CoreResult.BaseArmLengths;
    public NurbsCurve? PreviewCurve { get; init; }
    public required Point3d[] OriginalControlPoints { get; init; }
    public Point3d[]? NewControlPoints { get; init; }
    public CurveAlignDiagnostics? Diagnostics { get; init; }
    public CurveAlignHandleAnchors? HandleAnchors { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();

    public void Dispose()
    {
        PreviewCurve?.Dispose();
    }
}

/// <summary>
/// Session-scoped Rhino facade bridging <see cref="CurveAlignGeometryBridge"/> and <see cref="CurveAlignSolver"/>
/// for interactive 60fps Curve Align dragging and headless History replay.
/// </summary>
public sealed class CurveAlignSolveService : IDisposable
{
    private const int PolylineSamples = 65;
    private const double AttachSnapEpsilon = 1e-4;
    private bool _disposed;

    public bool IsInitialized => !_disposed && InputInfo is not null && MasterContext is not null;
    public CurveAlignInputInfo? InputInfo { get; private set; }
    public CurveAlignMasterContext? MasterContext { get; private set; }
    public CurveAlignMasterSpec? MasterSpec { get; private set; }
    public double ModelAbsoluteTolerance { get; private set; } = 0.001;
    public double ModelAngleToleranceDeg { get; private set; } = 0.1;

    public bool Initialize(
        RhinoDoc doc,
        ObjRef inputRef,
        ObjRef masterRef,
        out string error,
        Point3d? masterPickPoint = null)
    {
        if (masterRef is null)
        {
            error = "Master reference cannot be null.";
            return false;
        }

        var spec = CurveAlignMasterSpec.FromObjRef(masterRef, masterPickPoint);
        return Initialize(doc, inputRef, spec, out error);
    }

    public bool Initialize(
        RhinoDoc doc,
        ObjRef inputRef,
        CurveAlignMasterSpec masterSpec,
        out string error)
    {
        error = string.Empty;
        if (_disposed)
        {
            error = "CurveAlignSolveService has already been disposed.";
            return false;
        }

        ResetState();
        CaptureDocTolerances(doc);

        if (!CurveAlignGeometryBridge.TryResolveInputCurve(doc, inputRef, out CurveAlignInputInfo? inputInfo, out error) ||
            inputInfo is null)
        {
            return false;
        }

        if (!CurveAlignGeometryBridge.TryBuildMasterContext(doc, masterSpec, inputInfo, out CurveAlignMasterContext? masterCtx, out error) ||
            masterCtx is null)
        {
            inputInfo.Dispose();
            return false;
        }

        InputInfo = inputInfo;
        MasterContext = masterCtx;
        MasterSpec = masterSpec;
        return true;
    }

    public bool InitializeFromSnapshot(
        RhinoDoc doc,
        Guid inputObjectId,
        bool alignAtEnd,
        BSplineCurveData baseCoreSnapshot,
        CurveAlignMasterSpec masterSpec,
        out string error)
    {
        error = string.Empty;
        if (_disposed)
        {
            error = "CurveAlignSolveService has already been disposed.";
            return false;
        }

        ResetState();
        CaptureDocTolerances(doc);

        if (!CurveAlignGeometryBridge.TryResolveInputFromSnapshot(inputObjectId, alignAtEnd, baseCoreSnapshot, out CurveAlignInputInfo? inputInfo, out error) ||
            inputInfo is null)
        {
            return false;
        }

        if (!CurveAlignGeometryBridge.TryBuildMasterContext(doc, masterSpec, inputInfo, out CurveAlignMasterContext? masterCtx, out error) ||
            masterCtx is null)
        {
            inputInfo.Dispose();
            return false;
        }

        InputInfo = inputInfo;
        MasterContext = masterCtx;
        MasterSpec = masterSpec;
        return true;
    }

    public bool RefreshMaster(RhinoDoc doc, out string error)
    {
        error = string.Empty;
        if (!IsInitialized || InputInfo is null || MasterSpec is null)
        {
            error = "CurveAlignSolveService is not initialized.";
            return false;
        }

        CaptureDocTolerances(doc);
        if (!CurveAlignGeometryBridge.TryBuildMasterContext(doc, MasterSpec, InputInfo, out CurveAlignMasterContext? refreshed, out error) ||
            refreshed is null)
        {
            return false;
        }

        MasterContext?.Dispose();
        MasterContext = refreshed;
        return true;
    }

    public bool TrySolve(
        CurveAlignParameters parameters,
        Vector3d? resolvedProjectionVector,
        out CurveAlignSolveOutput? output)
    {
        output = null;
        if (!IsInitialized || InputInfo is null || MasterContext is null)
            return false;

        if (parameters is null)
            return false;

        Vec3 inputApproach = ComputeInputApproachTangent(InputInfo);
        Vec3? projVec = null;
        if (resolvedProjectionVector.HasValue && resolvedProjectionVector.Value.IsValid && resolvedProjectionVector.Value.Length > 1e-8)
        {
            Vector3d v = resolvedProjectionVector.Value;
            v.Unitize();
            projVec = RhinoEdgeSampler.ToVec3(v);
        }

        if (!MasterContext.TryEvaluateTargetAt(
                parameters.AttachPoint,
                parameters.SurfaceAttachU,
                parameters.SurfaceAttachV,
                inputApproach,
                projVec,
                out CurveAlignMasterTarget? target,
                out string targetErr) || target is null)
        {
            output = new CurveAlignSolveOutput
            {
                Success = false,
                ErrorMessage = targetErr,
                CoreResult = new CurveAlignSolveResult { Success = false, ErrorMessage = targetErr },
                OriginalControlPoints = InputInfo.OriginalControlPoints
            };
            return false;
        }

        CurveAlignSolveResult coreResult = CurveAlignSolver.Solve(
            InputInfo.CoreCurve,
            InputInfo.AlignAtEnd,
            target,
            parameters);

        if (!coreResult.Success || coreResult.Curve is null)
        {
            output = new CurveAlignSolveOutput
            {
                Success = false,
                ErrorMessage = coreResult.ErrorMessage ?? "Curve align solver failed.",
                CoreResult = coreResult,
                OriginalControlPoints = InputInfo.OriginalControlPoints,
                Warnings = coreResult.Warnings
            };
            return false;
        }

        NurbsCurve? previewCurve = null;
        try
        {
            previewCurve = RhinoCurveBuilder.ToNurbsCurve(coreResult.Curve);
            if (!previewCurve.IsValid)
            {
                output = new CurveAlignSolveOutput
                {
                    Success = false,
                    ErrorMessage = "Failed to build valid NURBS preview curve.",
                    CoreResult = coreResult,
                    OriginalControlPoints = InputInfo.OriginalControlPoints,
                    Warnings = coreResult.Warnings
                };
                return false;
            }

            Point3d[] newCps = CurveAlignGeometryBridge.ExtractControlPointArray(coreResult.Curve);
            Vector3d? guideVector = resolvedProjectionVector;
            if (parameters.SurfaceAlignMode == CurveSurfaceAlignMode.Vector &&
                parameters.VectorSpec.Mode == AlignVectorMode.Normal &&
                target.SurfaceFrame is not null)
            {
                Vector3d surfN = RhinoEdgeSampler.ToVector3d(target.SurfaceFrame.SurfaceNormal);
                if (surfN.Unitize())
                    guideVector = surfN;
            }

            CurveAlignHandleAnchors anchors = BuildHandleAnchors(
                InputInfo,
                MasterContext,
                coreResult,
                parameters,
                guideVector);

            output = new CurveAlignSolveOutput
            {
                Success = true,
                CoreResult = coreResult,
                PreviewCurve = previewCurve,
                OriginalControlPoints = InputInfo.OriginalControlPoints,
                NewControlPoints = newCps,
                Diagnostics = coreResult.Diagnostics,
                HandleAnchors = anchors,
                Warnings = coreResult.Warnings
            };
            previewCurve = null; // Ownership transferred.
            return true;
        }
        finally
        {
            previewCurve?.Dispose();
        }
    }

    public NurbsCurve? BuildCommitGeometry(CurveAlignSolveOutput solvedOutput)
    {
        if (solvedOutput is null || !solvedOutput.Success || solvedOutput.PreviewCurve is null)
            return null;

        return solvedOutput.PreviewCurve.DuplicateCurve() as NurbsCurve;
    }

    public NurbsCurve? BuildCommitGeometry(
        CurveAlignParameters parameters,
        Vector3d? resolvedProjectionVector,
        out string? error)
    {
        error = null;
        if (!TrySolve(parameters, resolvedProjectionVector, out CurveAlignSolveOutput? solved) || solved is null)
        {
            error = solved?.ErrorMessage ?? "Curve align solve failed.";
            solved?.Dispose();
            return null;
        }

        using (solved)
        {
            NurbsCurve? commit = BuildCommitGeometry(solved);
            if (commit is null)
                error = "Failed to duplicate solved curve for commit.";
            return commit;
        }
    }

    private static CurveAlignHandleAnchors BuildHandleAnchors(
        CurveAlignInputInfo inputInfo,
        CurveAlignMasterContext masterCtx,
        CurveAlignSolveResult coreResult,
        CurveAlignParameters parameters,
        Vector3d? resolvedProjectionVector)
    {
        BSplineCurveData solved = coreResult.Curve!;
        int n = solved.Count;

        // Read solved CVs in canonical order starting from the aligned endpoint (CV 0 = aligned end).
        Vec3 GetCanonicalCv(int idx)
        {
            int mapped = inputInfo.AlignAtEnd ? (n - 1 - idx) : idx;
            return solved.ControlPoints[System.Math.Clamp(mapped, 0, n - 1)];
        }

        Vec3 p0 = GetCanonicalCv(0);
        Vec3 p1 = n >= 2 ? GetCanonicalCv(1) : p0;
        Vec3 p2 = n >= 3 ? GetCanonicalCv(2) : p1;
        Vec3 p3 = n >= 4 ? GetCanonicalCv(3) : p2;

        Vec3 refAxisCore = coreResult.ResolvedReferenceAxis.UnitizeOrDefault(Vec3.XAxis);
        Vector3d refAxisRhino = RhinoEdgeSampler.ToVector3d(refAxisCore);
        Vector3d normalRhino = RhinoEdgeSampler.ToVector3d(coreResult.ResolvedNormalAxis.UnitizeOrDefault(Vec3.ZAxis));

        Point3d pillPoint = coreResult.Diagnostics is not null
            ? RhinoEdgeSampler.ToPoint3d(coreResult.Diagnostics.EvaluatedPosition)
            : RhinoEdgeSampler.ToPoint3d(p0);

        bool isSurfaceInterior = masterCtx.Kind == CurveAlignMasterKind.SurfaceInterior;
        Point3d attachPt = pillPoint;
        Vector3d attachDir = refAxisRhino;
        bool attachSnapped = false;
        Point3d surfAttachPt = pillPoint;
        Vector3d surfAttachNormal = normalRhino;

        if (masterCtx.TryEvaluateAttachDisplayFrame(
                parameters.AttachPoint,
                parameters.SurfaceAttachU,
                parameters.SurfaceAttachV,
                out Point3d evalAttachPt,
                out Vector3d evalAttachDir))
        {
            if (isSurfaceInterior)
            {
                surfAttachPt = evalAttachPt;
                surfAttachNormal = evalAttachDir;
                attachPt = evalAttachPt;
                attachDir = refAxisRhino;
            }
            else
            {
                attachPt = evalAttachPt;
                attachDir = evalAttachDir;
                double clampedAttach = System.Math.Clamp(parameters.AttachPoint, 0.0, 1.0);
                attachSnapped = clampedAttach <= AttachSnapEpsilon || clampedAttach >= 1.0 - AttachSnapEpsilon;
            }
        }

        CurveAlignBaseArmLengths arms = coreResult.BaseArmLengths;

        AlignScaleArrowAnchor tanArrow = n >= 2
            ? new AlignScaleArrowAnchor(
                HandlePosition: RhinoEdgeSampler.ToPoint3d(p1),
                BaseOrigin: RhinoEdgeSampler.ToPoint3d(p0),
                ReferenceAxis: refAxisRhino,
                BaseArmLength: arms.Arm01,
                CurrentScale: parameters.TangentScale,
                CurrentLength: Vec3.Dot(p1 - p0, refAxisCore))
            : default;

        AlignScaleArrowAnchor curvArrow = n >= 3
            ? new AlignScaleArrowAnchor(
                HandlePosition: RhinoEdgeSampler.ToPoint3d(p2),
                BaseOrigin: RhinoEdgeSampler.ToPoint3d(p1),
                ReferenceAxis: refAxisRhino,
                BaseArmLength: arms.Arm12,
                CurrentScale: parameters.CurvatureScale,
                CurrentLength: Vec3.Dot(p2 - p1, refAxisCore))
            : default;

        AlignScaleArrowAnchor g3Arrow = n >= 4
            ? new AlignScaleArrowAnchor(
                HandlePosition: RhinoEdgeSampler.ToPoint3d(p3),
                BaseOrigin: RhinoEdgeSampler.ToPoint3d(p2),
                ReferenceAxis: refAxisRhino,
                BaseArmLength: arms.Arm23,
                CurrentScale: parameters.G3Scale,
                CurrentLength: Vec3.Dot(p3 - p2, refAxisCore))
            : default;

        bool hasVectorGuide = false;
        Vector3d vectorGuideDir = Vector3d.ZAxis;
        if (masterCtx.HasSurface &&
            parameters.SurfaceAlignMode == CurveSurfaceAlignMode.Vector &&
            resolvedProjectionVector.HasValue &&
            resolvedProjectionVector.Value.IsValid &&
            resolvedProjectionVector.Value.Length > 1e-6)
        {
            vectorGuideDir = resolvedProjectionVector.Value;
            vectorGuideDir.Unitize();
            hasVectorGuide = true;
        }

        Point3d[] polyline = SampleCurvePolyline(solved, PolylineSamples);

        return new CurveAlignHandleAnchors
        {
            ContinuityPillPoint = pillPoint,
            ContinuityPillNormal = normalRhino,
            AttachPoint = attachPt,
            AttachTangent = attachDir,
            AttachSnappedToEnd = attachSnapped,
            IsSurfaceInteriorAttach = isSurfaceInterior,
            SurfaceAttachPoint = surfAttachPt,
            SurfaceAttachNormal = surfAttachNormal,
            TangentArrow = tanArrow,
            CurvatureArrow = curvArrow,
            G3Arrow = g3Arrow,
            HasVectorGuide = hasVectorGuide,
            VectorGuideOrigin = pillPoint,
            VectorGuideDirection = vectorGuideDir,
            AlignedCurvePolyline = polyline
        };
    }

    private static Point3d[] SampleCurvePolyline(BSplineCurveData curve, int sampleCount)
    {
        int count = System.Math.Max(2, sampleCount);
        var pts = new Point3d[count];
        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];

        for (int i = 0; i < count; i++)
        {
            double frac = (double)i / (count - 1);
            double t = tMin + frac * (tMax - tMin);
            BSplineBasis.EvaluateCurveRational(curve, t, out Vec3 p, out _, out _, out _);
            pts[i] = RhinoEdgeSampler.ToPoint3d(p);
        }

        return pts;
    }

    private static Vec3 ComputeInputApproachTangent(CurveAlignInputInfo inputInfo)
    {
        BSplineCurveData c = inputInfo.CoreCurve;
        double tMin = c.Knots[c.Degree];
        double tMax = c.Knots[c.Count];
        double tEval = inputInfo.AlignAtEnd ? tMax : tMin;

        BSplineBasis.EvaluateCurveRational(c, tEval, out _, out Vec3 d1, out _, out _);
        if (inputInfo.AlignAtEnd)
            d1 = -d1; // Departure tangent pointing inward from the aligned end.

        if (d1.TryUnitize(out Vec3 unit))
            return unit;

        if (c.Count >= 2)
        {
            Vec3 fallback = inputInfo.AlignAtEnd
                ? (c.ControlPoints[c.Count - 2] - c.ControlPoints[c.Count - 1])
                : (c.ControlPoints[1] - c.ControlPoints[0]);
            if (fallback.TryUnitize(out unit))
                return unit;
        }

        return Vec3.XAxis;
    }

    private void CaptureDocTolerances(RhinoDoc? doc)
    {
        if (doc is null)
            return;

        if (doc.ModelAbsoluteTolerance > 0.0 && double.IsFinite(doc.ModelAbsoluteTolerance))
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance;
        if (doc.ModelAngleToleranceDegrees > 0.0 && double.IsFinite(doc.ModelAngleToleranceDegrees))
            ModelAngleToleranceDeg = doc.ModelAngleToleranceDegrees;
    }

    private void ResetState()
    {
        InputInfo?.Dispose();
        InputInfo = null;
        MasterContext?.Dispose();
        MasterContext = null;
        MasterSpec = null;
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;
        ResetState();
    }
}
