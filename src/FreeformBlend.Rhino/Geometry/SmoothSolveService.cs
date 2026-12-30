using System;
using System.Collections.Generic;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Smooth;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Solved preview output for a single target curve in Freeform Smooth.
/// </summary>
public sealed class SmoothCurveTargetSolveOutput : IDisposable
{
    public required SmoothTargetCurveInfo Target { get; init; }
    public required SmoothCurveResult CoreResult { get; init; }
    public NurbsCurve? PreviewCurve { get; init; }

    public void Dispose()
    {
        PreviewCurve?.Dispose();
    }
}

/// <summary>
/// Solved preview output for a single target surface in Freeform Smooth.
/// </summary>
public sealed class SmoothSurfaceTargetSolveOutput : IDisposable
{
    public required SmoothTargetSurfaceInfo Target { get; init; }
    public required SmoothSurfaceResult CoreResult { get; init; }
    public Brep? PreviewBrep { get; init; }
    public string? TrimWarning { get; init; }

    public void Dispose()
    {
        PreviewBrep?.Dispose();
    }
}

/// <summary>
/// Aggregated solve output across all active curve and surface targets in a Freeform Smooth session.
/// </summary>
public sealed class SmoothSolveOutput : IDisposable
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public SmoothSolveResult? CoreResult { get; init; }
    public IReadOnlyList<SmoothCurveTargetSolveOutput> Curves { get; init; } = Array.Empty<SmoothCurveTargetSolveOutput>();
    public IReadOnlyList<SmoothSurfaceTargetSolveOutput> Surfaces { get; init; } = Array.Empty<SmoothSurfaceTargetSolveOutput>();
    public string? FirstTrimWarning { get; init; }

    public void Dispose()
    {
        for (int i = 0; i < Curves.Count; i++)
            Curves[i].Dispose();
        for (int i = 0; i < Surfaces.Count; i++)
            Surfaces[i].Dispose();
    }
}

/// <summary>
/// Manages snapshots of mixed standalone curves and single-face NURBS surfaces,
/// dispatches deterministic solving to <see cref="SmoothSolver"/>, and builds
/// preview curves and trim-preserving Breps.
/// </summary>
public sealed class SmoothSolveService : IDisposable
{
    private readonly List<SmoothTargetCurveInfo> _curves = new();
    private readonly List<SmoothTargetSurfaceInfo> _surfaces = new();
    private bool _disposed;

    public IReadOnlyList<SmoothTargetCurveInfo> Curves => _curves;
    public IReadOnlyList<SmoothTargetSurfaceInfo> Surfaces => _surfaces;
    public int TotalTargetCount => _curves.Count + _surfaces.Count;

    public bool ContainsObjectId(Guid objectId)
    {
        for (int i = 0; i < _curves.Count; i++)
        {
            if (_curves[i].ObjectId == objectId)
                return true;
        }
        for (int i = 0; i < _surfaces.Count; i++)
        {
            if (_surfaces[i].ObjectId == objectId)
                return true;
        }
        return false;
    }

    public bool Initialize(RhinoDoc doc, IReadOnlyList<Guid> objectIds, out string error)
    {
        error = string.Empty;
        ClearTargets();

        if (doc is null || objectIds is null || objectIds.Count == 0)
        {
            error = "No valid curves or single-face surfaces selected.";
            return false;
        }

        var seen = new HashSet<Guid>();
        string lastErr = string.Empty;

        for (int i = 0; i < objectIds.Count; i++)
        {
            Guid id = objectIds[i];
            if (id == Guid.Empty || !seen.Add(id))
                continue;

            RhinoObject? rhObj = doc.Objects.FindId(id);
            if (rhObj is null || rhObj.IsDeleted)
                continue;

            if (rhObj.Geometry is Curve)
            {
                if (SmoothGeometryBridge.TryResolveCurve(doc, id, out var crvInfo, out string itemErr) && crvInfo is not null)
                    _curves.Add(crvInfo);
                else if (!string.IsNullOrEmpty(itemErr))
                    lastErr = itemErr;
            }
            else
            {
                if (SmoothGeometryBridge.TryResolveSingleFaceSurface(doc, id, out var srfInfo, out string itemErr) && srfInfo is not null)
                    _surfaces.Add(srfInfo);
                else if (!string.IsNullOrEmpty(itemErr))
                    lastErr = itemErr;
            }
        }

        if (TotalTargetCount == 0)
        {
            error = string.IsNullOrEmpty(lastErr)
                ? "No valid curves or single-face NURBS surfaces were selected."
                : lastErr;
            return false;
        }

        return true;
    }

    public IReadOnlyList<BSplineCurveData> GetOriginalCoreCurves()
    {
        var list = new BSplineCurveData[_curves.Count];
        for (int i = 0; i < _curves.Count; i++)
            list[i] = _curves[i].OriginalCoreCurve;
        return list;
    }

    public IReadOnlyList<BSplineSurfaceData> GetOriginalCoreSurfaces()
    {
        var list = new BSplineSurfaceData[_surfaces.Count];
        for (int i = 0; i < _surfaces.Count; i++)
            list[i] = _surfaces[i].OriginalCoreSurface;
        return list;
    }

    public bool TrySolve(
        SmoothParameters parameters,
        int steps,
        IReadOnlyList<SmoothHullRowRef>? selectedHullRows,
        double modelAbsoluteTolerance,
        out SmoothSolveOutput? output,
        bool buildPreviewGeometry = true)
    {
        output = null;
        if (_disposed || TotalTargetCount == 0 || parameters is null)
            return false;

        var origCurves = _curves.Count > 0 ? GetOriginalCoreCurves() : null;
        var origSurfaces = _surfaces.Count > 0 ? GetOriginalCoreSurfaces() : null;

        SmoothSolveResult coreResult = SmoothSolver.Solve(
            origCurves,
            origSurfaces,
            parameters,
            steps,
            selectedHullRows);

        if (!coreResult.Success)
        {
            output = new SmoothSolveOutput
            {
                Success = false,
                ErrorMessage = coreResult.ErrorMessage,
                CoreResult = coreResult
            };
            return false;
        }

        var curveOutputs = new List<SmoothCurveTargetSolveOutput>(_curves.Count);
        var surfaceOutputs = new List<SmoothSurfaceTargetSolveOutput>(_surfaces.Count);
        string? firstTrimWarning = null;

        try
        {
            for (int i = 0; i < _curves.Count; i++)
            {
                var target = _curves[i];
                var crvRes = coreResult.Curves[i];
                NurbsCurve? previewCurve = null;

                if (buildPreviewGeometry && crvRes.WasModified)
                    previewCurve = SmoothGeometryBridge.BuildSmoothedCurve(crvRes.Curve);

                curveOutputs.Add(new SmoothCurveTargetSolveOutput
                {
                    Target = target,
                    CoreResult = crvRes,
                    PreviewCurve = previewCurve
                });
            }

            for (int i = 0; i < _surfaces.Count; i++)
            {
                var target = _surfaces[i];
                var srfRes = coreResult.Surfaces[i];
                Brep? previewBrep = null;
                string? trimWarn = null;

                if (buildPreviewGeometry && srfRes.WasModified)
                {
                    previewBrep = SmoothGeometryBridge.BuildSmoothedBrep(
                        srfRes.Surface,
                        target,
                        modelAbsoluteTolerance,
                        out trimWarn);

                    if (firstTrimWarning is null && !string.IsNullOrEmpty(trimWarn))
                        firstTrimWarning = trimWarn;
                }

                surfaceOutputs.Add(new SmoothSurfaceTargetSolveOutput
                {
                    Target = target,
                    CoreResult = srfRes,
                    PreviewBrep = previewBrep,
                    TrimWarning = trimWarn
                });
            }

            output = new SmoothSolveOutput
            {
                Success = true,
                CoreResult = coreResult,
                Curves = curveOutputs,
                Surfaces = surfaceOutputs,
                FirstTrimWarning = firstTrimWarning
            };
            return true;
        }
        catch (Exception ex)
        {
            for (int i = 0; i < curveOutputs.Count; i++)
                curveOutputs[i].Dispose();
            for (int i = 0; i < surfaceOutputs.Count; i++)
                surfaceOutputs[i].Dispose();

            output = new SmoothSolveOutput
            {
                Success = false,
                ErrorMessage = ex.Message,
                CoreResult = coreResult
            };
            return false;
        }
    }

    private void ClearTargets()
    {
        for (int i = 0; i < _curves.Count; i++)
            _curves[i].Dispose();
        _curves.Clear();

        for (int i = 0; i < _surfaces.Count; i++)
            _surfaces[i].Dispose();
        _surfaces.Clear();
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;
        ClearTargets();
    }
}
