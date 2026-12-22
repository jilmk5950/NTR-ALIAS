using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeCurve;
using FreeformBlend.Core.PlanarizeHull;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Solved preview output for a single target curve or surface edge in Curve Planarize.
/// </summary>
public sealed class CurvePlanarizeTargetSolveOutput : IDisposable
{
    public required CurvePlanarizeTargetInfo Target { get; init; }
    public required CurvePlanarizeItemResult CoreResult { get; init; }
    public NurbsCurve? PreviewCurve { get; init; }

    public void Dispose()
    {
        PreviewCurve?.Dispose();
    }
}

/// <summary>
/// Aggregated solve output across all active target curves in a Curve Planarize session.
/// </summary>
public sealed class CurvePlanarizeSolveOutput : IDisposable
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public CurvePlanarizeSolveResult? CoreResult { get; init; }
    public IReadOnlyList<CurvePlanarizeTargetSolveOutput> Targets { get; init; } = Array.Empty<CurvePlanarizeTargetSolveOutput>();
    public int SurfaceEdgeCount { get; init; }

    public void Dispose()
    {
        for (int i = 0; i < Targets.Count; i++)
            Targets[i].Dispose();
    }
}

/// <summary>
/// Manages snapshots of one or more standalone curves / surface edges and dispatches solving
/// to <see cref="CurvePlanarizeSolver"/>.
/// </summary>
public sealed class CurvePlanarizeSolveService : IDisposable
{
    private readonly List<CurvePlanarizeTargetInfo> _targets = new();
    private bool _disposed;

    public IReadOnlyList<CurvePlanarizeTargetInfo> Targets => _targets;

    public bool ContainsObjectId(Guid objectId)
    {
        for (int i = 0; i < _targets.Count; i++)
        {
            if (_targets[i].ObjectId == objectId)
                return true;
        }
        return false;
    }

    public bool Initialize(RhinoDoc doc, IReadOnlyList<ObjRef> pickedRefs, out string error)
    {
        error = string.Empty;
        ClearTargets();

        if (doc is null || pickedRefs is null || pickedRefs.Count == 0)
        {
            error = "No valid curves or surface edges selected.";
            return false;
        }

        var seen = new HashSet<(Guid Id, bool IsEdge, int EdgeIdx)>();
        string lastErr = string.Empty;

        for (int i = 0; i < pickedRefs.Count; i++)
        {
            ObjRef objRef = pickedRefs[i];
            if (objRef is null || objRef.ObjectId == Guid.Empty)
                continue;

            if (CurvePlanarizeGeometryBridge.TryResolveTarget(doc, objRef, out var info, out string itemErr) &&
                info is not null)
            {
                var key = (info.ObjectId, info.IsSurfaceEdge, info.EdgeIndex);
                if (seen.Add(key))
                    _targets.Add(info);
                else
                    info.Dispose();
            }
            else if (!string.IsNullOrEmpty(itemErr))
            {
                lastErr = itemErr;
            }
        }

        if (_targets.Count == 0)
        {
            error = string.IsNullOrEmpty(lastErr)
                ? "No valid curves or surface edges were selected."
                : lastErr;
            return false;
        }

        return true;
    }

    public bool TrySolve(
        CurvePlanarizeParameters parameters,
        Vec3 viewDirection,
        PlanarizePlane constructionPlane,
        out CurvePlanarizeSolveOutput? output,
        bool buildPreviewCurves = true)
    {
        output = null;
        if (_disposed || _targets.Count == 0 || parameters is null)
            return false;

        var coreCurves = new BSplineCurveData[_targets.Count];
        int surfaceEdgeCount = 0;
        for (int i = 0; i < _targets.Count; i++)
        {
            coreCurves[i] = _targets[i].OriginalCoreCurve;
            if (_targets[i].IsSurfaceEdge)
                surfaceEdgeCount++;
        }

        CurvePlanarizeSolveResult coreResult = CurvePlanarizeSolver.Solve(
            coreCurves,
            parameters,
            viewDirection,
            constructionPlane);

        if (!coreResult.Success)
        {
            output = new CurvePlanarizeSolveOutput
            {
                Success = false,
                ErrorMessage = coreResult.ErrorMessage,
                CoreResult = coreResult,
                SurfaceEdgeCount = surfaceEdgeCount
            };
            return false;
        }

        var targetOutputs = new List<CurvePlanarizeTargetSolveOutput>(_targets.Count);
        try
        {
            for (int i = 0; i < _targets.Count; i++)
            {
                var target = _targets[i];
                var itemResult = coreResult.Curves[i];

                NurbsCurve? previewCurve = null;
                if (buildPreviewCurves)
                {
                    previewCurve = CurvePlanarizeGeometryBridge.BuildPlanarizedCurve(itemResult.Curve);
                }

                targetOutputs.Add(new CurvePlanarizeTargetSolveOutput
                {
                    Target = target,
                    CoreResult = itemResult,
                    PreviewCurve = previewCurve
                });
            }

            output = new CurvePlanarizeSolveOutput
            {
                Success = true,
                CoreResult = coreResult,
                Targets = targetOutputs,
                SurfaceEdgeCount = surfaceEdgeCount
            };
            return true;
        }
        catch (Exception ex)
        {
            for (int i = 0; i < targetOutputs.Count; i++)
                targetOutputs[i].Dispose();

            output = new CurvePlanarizeSolveOutput
            {
                Success = false,
                ErrorMessage = $"Failed to build planarized preview curve: {ex.Message}",
                CoreResult = coreResult,
                SurfaceEdgeCount = surfaceEdgeCount
            };
            return false;
        }
    }

    private void ClearTargets()
    {
        for (int i = 0; i < _targets.Count; i++)
            _targets[i].Dispose();
        _targets.Clear();
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;
        ClearTargets();
    }
}
