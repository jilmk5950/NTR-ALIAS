using System;
using System.Collections.Generic;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Extend;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Solved preview and handle data for a single target surface within an Extend operation.
/// </summary>
public sealed class ExtendTargetSolveOutput : IDisposable
{
    public required ExtendTargetSurfaceInfo Target { get; init; }
    public required ExtendSurfaceResult CoreResult { get; init; }
    public Brep? PreviewBrep { get; init; }
    public Mesh? PreviewMesh { get; init; }
    public required Curve? ExtendedEdgeCurve { get; init; }
    public required ExtendTargetHandleSet Handles { get; init; }

    public void Dispose()
    {
        PreviewBrep?.Dispose();
        PreviewMesh?.Dispose();
        ExtendedEdgeCurve?.Dispose();
    }
}

/// <summary>
/// Aggregated solve output across one or more chained surfaces in an active Extend session.
/// </summary>
public sealed class ExtendSolveOutput : IDisposable
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public IReadOnlyList<ExtendTargetSolveOutput> Targets { get; init; } = Array.Empty<ExtendTargetSolveOutput>();
    public IReadOnlyList<ExtendSeamContinuityResult> SeamResults { get; init; } = Array.Empty<ExtendSeamContinuityResult>();
    public double CharacteristicSideLength { get; init; } = 1.0;
    public bool AllowOuterCornerHandles { get; init; }

    public void Dispose()
    {
        for (int i = 0; i < Targets.Count; i++)
            Targets[i].Dispose();
    }
}

/// <summary>
/// Manages resolved target surfaces, dynamic ChainSelect toggling, core Along Edge solving,
/// handle-frame computation, Inter Continuity evaluation, and commit Brep construction.
/// </summary>
public sealed class ExtendSolveService : IDisposable
{
    private BoundarySegmentRef _seedSegment;
    private readonly List<BoundarySegmentRef> _initialSegments = new();
    private readonly List<ExtendTargetSurfaceInfo> _targets = new();
    private bool _disposed;

    public BoundarySegmentRef SeedSegment => _seedSegment;
    public IReadOnlyList<ExtendTargetSurfaceInfo> Targets => _targets;
    public bool IsMultiTarget => _targets.Count >= 2;

    public bool AllowOuterCornerHandles =>
        _targets.Count == 1 && !_targets[0].IsPeriodicAlongEdge;

    public double CharacteristicSideLength
    {
        get
        {
            if (_targets.Count == 0)
                return 1.0;

            double sum = 0.0;
            for (int i = 0; i < _targets.Count; i++)
                sum += _targets[i].CharacteristicSideLength;
            return System.Math.Max(sum / _targets.Count, 1e-4);
        }
    }

    /// <summary>
    /// Initializes the solve service with a seed segment and the initially confirmed segment list.
    /// </summary>
    public bool Initialize(
        RhinoDoc doc,
        BoundarySegmentRef seed,
        IReadOnlyList<BoundarySegmentRef> initialSegments,
        out string error)
    {
        error = string.Empty;
        if (doc is null)
        {
            error = "Document is null.";
            return false;
        }

        _seedSegment = seed;
        _initialSegments.Clear();
        if (initialSegments is { Count: > 0 })
            _initialSegments.AddRange(initialSegments);
        else
            _initialSegments.Add(seed);

        return LoadTargets(doc, _initialSegments, out error);
    }

    /// <summary>
    /// Dynamically toggles Chain Select inside an active session by either re-resolving the tangent chain
    /// from the seed edge (when enabled) or collapsing back to the single seed edge (when disabled).
    /// </summary>
    public bool SetChainSelect(RhinoDoc doc, bool chainSelect, out string error)
    {
        error = string.Empty;
        if (doc is null)
        {
            error = "Document is null.";
            return false;
        }

        List<BoundarySegmentRef> nextSegments;
        if (chainSelect)
        {
            if (_initialSegments.Count > 1)
            {
                nextSegments = new List<BoundarySegmentRef>(_initialSegments);
            }
            else
            {
                double gapTol = System.Math.Max(doc.ModelAbsoluteTolerance * 20.0, 0.05);
                nextSegments = ExtendGeometryBridge.ResolveChainedTargetSegments(doc, _seedSegment, gapTol, angleToleranceDeg: 18.0);
            }
        }
        else
        {
            nextSegments = [_seedSegment];
        }

        return LoadTargets(doc, nextSegments, out error);
    }

    /// <summary>
    /// Solves Along Edge extension/shrink for all active target surfaces and evaluates inter-surface
    /// continuity across shared side seams when <see cref="ExtendParameters.InterContinuityCheck"/> is enabled.
    /// Set <paramref name="buildPreviewBrep"/> to false during interactive viewport dragging to skip expensive
    /// Brep construction and instead emit a lightweight shaded preview mesh.
    /// </summary>
    public bool TrySolve(
        ExtendParameters parameters,
        double modelAbsoluteTolerance,
        out ExtendSolveOutput? output,
        bool buildPreviewBrep = true)
    {
        output = null;
        if (_disposed || _targets.Count == 0 || parameters is null)
            return false;

        bool allowOuterCorners = AllowOuterCornerHandles;
        ExtendParameters effectiveParams = allowOuterCorners
            ? parameters
            : EnforceProportionalParameters(parameters);

        var solvedItems = new List<ExtendTargetSolveOutput>(_targets.Count);
        var solvedSurfaces = new List<BSplineSurfaceData>(_targets.Count);
        var extendedSides = new List<SurfaceBoundarySide>(_targets.Count);

        try
        {
            for (int i = 0; i < _targets.Count; i++)
            {
                var target = _targets[i];
                ExtendSurfaceResult coreRes = ExtendAlongEdgeSolver.Solve(
                    target.PreparedSurface,
                    effectiveParams);

                if (!coreRes.Success || coreRes.Surface is null)
                {
                    DisposeList(solvedItems);
                    output = new ExtendSolveOutput
                    {
                        Success = false,
                        ErrorMessage = string.IsNullOrEmpty(coreRes.ErrorMessage)
                            ? "Extend solver failed."
                            : coreRes.ErrorMessage,
                        CharacteristicSideLength = CharacteristicSideLength,
                        AllowOuterCornerHandles = allowOuterCorners
                    };
                    return false;
                }

                Brep? brep = null;
                Mesh? mesh = null;
                Curve? edgeCurve = null;
                try
                {
                    if (buildPreviewBrep)
                    {
                        ExtendGeometryBridge.BuildBrepAndEdgeCurve(
                            coreRes.Surface, target.BoundarySide, out brep, out edgeCurve);
                    }
                    else
                    {
                        ExtendGeometryBridge.BuildFastPreviewGeometry(
                            coreRes.Surface, target.BoundarySide, out mesh, out edgeCurve);
                    }

                    ExtendTargetHandleSet handles = ExtendGeometryBridge.ComputeHandleSet(
                        i, coreRes.Surface, target.BoundarySide, allowOuterCorners);

                    solvedItems.Add(new ExtendTargetSolveOutput
                    {
                        Target = target,
                        CoreResult = coreRes,
                        PreviewBrep = brep,
                        PreviewMesh = mesh,
                        ExtendedEdgeCurve = edgeCurve,
                        Handles = handles
                    });

                    // Ownership transferred to ExtendTargetSolveOutput.
                    brep = null;
                    mesh = null;
                    edgeCurve = null;

                    solvedSurfaces.Add(coreRes.Surface);
                    extendedSides.Add(target.BoundarySide);
                }
                finally
                {
                    brep?.Dispose();
                    mesh?.Dispose();
                    edgeCurve?.Dispose();
                }
            }

            IReadOnlyList<ExtendSeamContinuityResult> seamResults = Array.Empty<ExtendSeamContinuityResult>();
            if (parameters.InterContinuityCheck && solvedSurfaces.Count >= 2)
            {
                double posTol = System.Math.Max(modelAbsoluteTolerance * 2.0, 0.005);
                seamResults = ExtendInterContinuityEvaluator.Evaluate(
                    solvedSurfaces,
                    extendedSides,
                    posTol: posTol,
                    tanTolDeg: 0.5,
                    curvAliasTol: 0.05,
                    sampleCount: 21);
            }

            output = new ExtendSolveOutput
            {
                Success = true,
                ErrorMessage = string.Empty,
                Targets = solvedItems,
                SeamResults = seamResults,
                CharacteristicSideLength = CharacteristicSideLength,
                AllowOuterCornerHandles = allowOuterCorners
            };
            return true;
        }
        catch (Exception ex)
        {
            DisposeList(solvedItems);
            output = new ExtendSolveOutput
            {
                Success = false,
                ErrorMessage = $"Extend solve error: {ex.Message}",
                CharacteristicSideLength = CharacteristicSideLength,
                AllowOuterCornerHandles = allowOuterCorners
            };
            return false;
        }
    }

    /// <summary>
    /// Builds fresh owned <see cref="Brep"/> instances for atomic In-Place commit.
    /// Caller is responsible for disposing all returned Breps.
    /// </summary>
    public List<(Guid ObjectId, Brep Brep)> BuildCommitBreps(ExtendSolveOutput output)
    {
        var result = new List<(Guid ObjectId, Brep Brep)>(output.Targets.Count);
        try
        {
            foreach (var item in output.Targets)
            {
                if (item.CoreResult.Surface is null)
                    continue;
                Brep brep = ExtendGeometryBridge.BuildBrep(item.CoreResult.Surface);
                result.Add((item.Target.ObjectId, brep));
            }
            return result;
        }
        catch
        {
            foreach (var entry in result)
                entry.Brep.Dispose();
            throw;
        }
    }

    private bool LoadTargets(RhinoDoc doc, IReadOnlyList<BoundarySegmentRef> segments, out string error)
    {
        error = string.Empty;
        var resolved = new List<ExtendTargetSurfaceInfo>(segments.Count);
        var seenObjects = new HashSet<Guid>();

        try
        {
            foreach (var seg in segments)
            {
                if (!seenObjects.Add(seg.ObjectId))
                    continue;

                if (ExtendGeometryBridge.TryResolveTargetEdge(doc, seg.ObjectId, seg.EdgeIndex, seg.FaceIndex, out var info, out string segErr) &&
                    info is not null)
                {
                    resolved.Add(info);
                }
                else if (string.IsNullOrEmpty(error))
                {
                    error = segErr;
                }
            }

            if (resolved.Count == 0)
            {
                if (string.IsNullOrEmpty(error))
                    error = "No valid untrimmed natural surface edges could be resolved.";
                return false;
            }

            DisposeTargets();
            _targets.AddRange(resolved);
            return true;
        }
        catch
        {
            foreach (var item in resolved)
                item.Dispose();
            throw;
        }
    }

    private static ExtendParameters EnforceProportionalParameters(ExtendParameters p)
    {
        double dist = 0.5 * (p.StartDistance + p.EndDistance);
        double pct = 0.5 * (p.StartPercentage + p.EndPercentage);
        return p with
        {
            StartDistance = dist,
            EndDistance = dist,
            StartPercentage = pct,
            EndPercentage = pct,
            ActiveHandle = ExtendActiveHandle.Middle
        };
    }

    private static void DisposeList(List<ExtendTargetSolveOutput> items)
    {
        for (int i = 0; i < items.Count; i++)
            items[i].Dispose();
        items.Clear();
    }

    private void DisposeTargets()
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
        DisposeTargets();
    }
}
