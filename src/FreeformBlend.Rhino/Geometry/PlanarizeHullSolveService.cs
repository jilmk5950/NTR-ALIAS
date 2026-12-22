using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Solved preview output for a single target surface in Planarize Hull.
/// </summary>
public sealed class PlanarizeHullTargetSolveOutput : IDisposable
{
    public required PlanarizeHullTargetSurfaceInfo Target { get; init; }
    public required PlanarizeHullSurfaceResult CoreResult { get; init; }
    public Brep? PreviewBrep { get; init; }
    public string? TrimWarning { get; init; }

    public void Dispose()
    {
        PreviewBrep?.Dispose();
    }
}

/// <summary>
/// Aggregated solve output across all active target surfaces in a Planarize Hull session.
/// </summary>
public sealed class PlanarizeHullSolveOutput : IDisposable
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public PlanarizeHullSolveResult? CoreResult { get; init; }
    public IReadOnlyList<PlanarizeHullTargetSolveOutput> Targets { get; init; } = Array.Empty<PlanarizeHullTargetSolveOutput>();
    public string? FirstTrimWarning { get; init; }

    public void Dispose()
    {
        for (int i = 0; i < Targets.Count; i++)
            Targets[i].Dispose();
    }
}

/// <summary>
/// Manages snapshots of one or more single-face target surfaces, dispatches solving to
/// <see cref="PlanarizeHullSolver"/>, builds trim-preserving preview Breps, and supports
/// dynamically adding additional surfaces during an interactive Shift+Click session.
/// </summary>
public sealed class PlanarizeHullSolveService : IDisposable
{
    private readonly List<PlanarizeHullTargetSurfaceInfo> _targets = new();
    private bool _disposed;

    public IReadOnlyList<PlanarizeHullTargetSurfaceInfo> Targets => _targets;

    public int FindTargetIndex(Guid objectId)
    {
        for (int i = 0; i < _targets.Count; i++)
        {
            if (_targets[i].ObjectId == objectId)
                return i;
        }
        return -1;
    }

    public bool Initialize(RhinoDoc doc, IReadOnlyList<Guid> objectIds, out string error)
    {
        error = string.Empty;
        ClearTargets();

        if (doc is null || objectIds is null || objectIds.Count == 0)
        {
            error = "No valid single-face surfaces selected.";
            return false;
        }

        var seen = new HashSet<Guid>();
        string lastErr = string.Empty;

        for (int i = 0; i < objectIds.Count; i++)
        {
            Guid id = objectIds[i];
            if (id == Guid.Empty || !seen.Add(id))
                continue;

            if (PlanarizeHullGeometryBridge.TryResolveSingleFaceSurface(doc, id, out var info, out string itemErr) &&
                info is not null)
            {
                _targets.Add(info);
            }
            else if (!string.IsNullOrEmpty(itemErr))
            {
                lastErr = itemErr;
            }
        }

        if (_targets.Count == 0)
        {
            error = string.IsNullOrEmpty(lastErr)
                ? "No valid single-face NURBS surfaces were selected."
                : lastErr;
            return false;
        }

        return true;
    }

    /// <summary>
    /// Adds another single-face document surface to the active session (used by Shift+Click multi-surface picking).
    /// Returns the target index (existing or newly added) on success.
    /// </summary>
    public bool TryAddTargetSurface(RhinoDoc doc, Guid objectId, out int surfaceIndex, out string error)
    {
        surfaceIndex = FindTargetIndex(objectId);
        error = string.Empty;
        if (surfaceIndex >= 0)
            return true;

        if (!PlanarizeHullGeometryBridge.TryResolveSingleFaceSurface(doc, objectId, out var info, out error) ||
            info is null)
        {
            return false;
        }

        _targets.Add(info);
        surfaceIndex = _targets.Count - 1;
        return true;
    }

    public IReadOnlyList<BSplineSurfaceData> GetOriginalCoreSurfaces()
    {
        var list = new BSplineSurfaceData[_targets.Count];
        for (int i = 0; i < _targets.Count; i++)
            list[i] = _targets[i].OriginalCoreSurface;
        return list;
    }

    public bool TrySolve(
        PlanarizeHullParameters parameters,
        IReadOnlyList<PlanarizeHullRowRef> selectedRows,
        Vec3 viewDirection,
        double modelAbsoluteTolerance,
        out PlanarizeHullSolveOutput? output,
        bool buildPreviewBreps = true)
    {
        output = null;
        if (_disposed || _targets.Count == 0 || parameters is null)
            return false;

        var originals = GetOriginalCoreSurfaces();
        var coreResult = PlanarizeHullSolver.Solve(originals, parameters, selectedRows, viewDirection);
        if (!coreResult.Success)
        {
            output = new PlanarizeHullSolveOutput
            {
                Success = false,
                ErrorMessage = coreResult.ErrorMessage,
                CoreResult = coreResult
            };
            return false;
        }

        var targetOutputs = new List<PlanarizeHullTargetSolveOutput>(_targets.Count);
        string? firstTrimWarning = null;

        try
        {
            for (int i = 0; i < _targets.Count; i++)
            {
                var target = _targets[i];
                var srfRes = coreResult.Surfaces[i];
                Brep? previewBrep = null;
                string? trimWarn = null;

                if (buildPreviewBreps && srfRes.WasModified)
                {
                    previewBrep = PlanarizeHullGeometryBridge.BuildPlanarizedBrep(
                        srfRes.Surface,
                        target,
                        modelAbsoluteTolerance,
                        out trimWarn);

                    if (firstTrimWarning is null && !string.IsNullOrEmpty(trimWarn))
                        firstTrimWarning = trimWarn;
                }

                targetOutputs.Add(new PlanarizeHullTargetSolveOutput
                {
                    Target = target,
                    CoreResult = srfRes,
                    PreviewBrep = previewBrep,
                    TrimWarning = trimWarn
                });
            }

            output = new PlanarizeHullSolveOutput
            {
                Success = true,
                CoreResult = coreResult,
                Targets = targetOutputs,
                FirstTrimWarning = firstTrimWarning
            };
            return true;
        }
        catch (Exception ex)
        {
            for (int i = 0; i < targetOutputs.Count; i++)
                targetOutputs[i].Dispose();

            output = new PlanarizeHullSolveOutput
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
