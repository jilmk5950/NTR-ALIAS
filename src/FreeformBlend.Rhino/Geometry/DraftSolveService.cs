using System;
using System.Collections.Generic;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Disposable Rhino-level solve output for Multi-Surface Draft.
/// </summary>
public sealed class RhinoDraftOutput : IDisposable
{
    public required List<Brep> Breps { get; init; }
    public required DraftSolveResult CoreResult { get; init; }
    public required IReadOnlyList<BSplineSurfaceData> DisplaySurfaces { get; init; }
    public Vector3d ResolvedPullVector { get; init; }
    public bool IsClosedLoop { get; init; }
    public bool AllHaveSupportSurface { get; init; }
    public int CornerTrimSuccessCount { get; init; }
    public int CornerTrimFallbackCount { get; init; }
    public int TrimConvertSuccessCount { get; init; }
    public int TrimConvertFallbackCount { get; init; }
    public string? WarningMessage { get; init; }
    public DraftManipulatorAnchor Anchor { get; init; }

    public void Dispose()
    {
        foreach (Brep? brep in Breps)
            brep?.Dispose();
        Breps.Clear();
    }
}

/// <summary>
/// Orchestrates Rhino-side Multi-Surface Draft solving: chain resolution, pull-vector resolution,
/// Core B-Spline surface solving, Brep conversion, and G0 corner flange intersection trimming.
/// </summary>
public static class DraftSolveService
{
    public static bool TrySolve(
        RhinoDoc doc,
        DraftDefinition def,
        out RhinoDraftOutput? output,
        out string? errorMessage,
        RhinoViewport? viewport = null,
        bool preferSavedViewDirection = false)
    {
        output = null;
        errorMessage = null;

        if (doc is null || def is null)
        {
            errorMessage = "Document and DraftDefinition are required.";
            return false;
        }

        if (!DraftChainResolver.TryResolve(doc, def.InputSegments, out ResolvedDraftChain? chain, out errorMessage) ||
            chain is null)
        {
            return false;
        }

        // Resolve pull vector in Rhino space (falling back to Core spec resolution if needed).
        Vector3d pullDir;
        if (!AlignVectorHelper.TryResolveVector(doc, viewport, def.Parameters.PullVector, out pullDir, preferSavedViewDirection))
        {
            Vec3 corePull = DraftFrameBuilder.ResolvePullVector(def.Parameters.PullVector);
            pullDir = new Vector3d(corePull.X, corePull.Y, corePull.Z);
            if (!pullDir.Unitize())
                pullDir = Vector3d.ZAxis;
        }

        DraftParameters effectiveParams = def.Parameters;
        if (!chain.AllHaveSupportSurface && effectiveParams.Type == DraftType.Normal)
            effectiveParams = effectiveParams with { Type = DraftType.Draft };

        DraftSolveResult coreResult;
        try
        {
            coreResult = DraftSurfaceSolver.Solve(
                chain.SubChains,
                effectiveParams,
                new Vec3(pullDir.X, pullDir.Y, pullDir.Z),
                doc.ModelAbsoluteTolerance);
        }
        catch (Exception ex)
        {
            errorMessage = ex.Message;
            return false;
        }

        var breps = new List<Brep>(coreResult.Patches.Count);
        try
        {
            foreach (DraftPatchResult patch in coreResult.Patches)
            {
                Brep brep = RhinoSurfaceBuilder.ToBrep(patch.Surface);
                breps.Add(brep);
            }

            int trimSuccess = 0;
            int trimFallback = 0;
            int convertSuccess = 0;
            int convertFallback = 0;

            var sourceSurfaces = new BSplineSurfaceData[coreResult.Patches.Count];
            for (int i = 0; i < coreResult.Patches.Count; i++)
                sourceSurfaces[i] = coreResult.Patches[i].Surface;
            var convertedSurfaces = new BSplineSurfaceData?[coreResult.Patches.Count];

            bool bezierMode = effectiveParams.OutputType == BlendOutputType.MultipleSurfaces && effectiveParams.BezierSurfaces;
            if (effectiveParams.IntersectFlanges && chain.CornerJunctions.Count > 0 && breps.Count >= 2)
            {
                var cornerPairs = BuildCornerPatchPairs(coreResult.Patches, chain.CornerJunctions, effectiveParams);
                if (cornerPairs.Count > 0)
                {
                    DraftCornerIntersector.IntersectAdjacentCorners(
                        breps,
                        cornerPairs,
                        effectiveParams.EffectiveLength,
                        doc.ModelAbsoluteTolerance,
                        out trimSuccess,
                        out trimFallback,
                        effectiveParams.TrimConvert,
                        sourceSurfaces,
                        convertedSurfaces,
                        out convertSuccess,
                        out convertFallback,
                        explicitControl: effectiveParams.ExplicitControl,
                        explicitMaxUSpans: effectiveParams.EffectiveMaxSpans,
                        bezierSurfaces: bezierMode);
                }
            }

            var displaySurfaces = new List<BSplineSurfaceData>(sourceSurfaces.Length);
            var finalBreps = new List<Brep>(breps.Count);
            for (int i = 0; i < sourceSurfaces.Length; i++)
            {
                if (bezierMode && convertedSurfaces[i] is { } convSurf && convSurf.USpans > 1)
                {
                    // Losslessly split any multi-span converted surface into single-span Bezier patches.
                    List<BSplineSurfaceData> bezPatches = BSplineBasis.DecomposeSurfaceUToBezier(convSurf);
                    breps[i].Dispose();
                    foreach (BSplineSurfaceData bez in bezPatches)
                    {
                        finalBreps.Add(RhinoSurfaceBuilder.ToBrep(bez));
                        displaySurfaces.Add(bez);
                    }
                }
                else
                {
                    finalBreps.Add(breps[i]);
                    displaySurfaces.Add(convertedSurfaces[i] ?? sourceSurfaces[i]);
                }
            }
            breps = finalBreps;

            var warnings = new List<string>(3);
            if (coreResult.HasSteepSlopeWarning)
                warnings.Add("Steep curve slope relative to pull vector was clamped for True Mold Draft.");
            if (trimFallback > 0)
                warnings.Add($"{trimFallback} corner intersection(s) fell back to untrimmed flanges.");
            if (convertFallback > 0)
                warnings.Add($"{convertFallback} Trim Convert surface(s) kept as trimmed Breps.");
            string? warning = warnings.Count > 0 ? string.Join(" ", warnings) : null;

            output = new RhinoDraftOutput
            {
                Breps = breps,
                CoreResult = coreResult,
                DisplaySurfaces = displaySurfaces,
                ResolvedPullVector = pullDir,
                IsClosedLoop = chain.IsClosedLoop,
                AllHaveSupportSurface = chain.AllHaveSupportSurface,
                CornerTrimSuccessCount = trimSuccess,
                CornerTrimFallbackCount = trimFallback,
                TrimConvertSuccessCount = convertSuccess,
                TrimConvertFallbackCount = convertFallback,
                WarningMessage = warning,
                Anchor = chain.Anchor
            };
            return true;
        }
        catch (Exception ex)
        {
            foreach (Brep b in breps)
                b.Dispose();
            errorMessage = ex.Message;
            return false;
        }
    }

    private static List<(int IndexA, int IndexB, Point3d CornerPoint)> BuildCornerPatchPairs(
        IReadOnlyList<DraftPatchResult> patches,
        IReadOnlyList<DraftCornerJunction> junctions,
        DraftParameters parameters)
    {
        var pairs = new List<(int IndexA, int IndexB, Point3d CornerPoint)>();
        bool splitSides = parameters.DoubleSided && !parameters.DoubleSidedSingleSurface;

        AddSidePairs(patches, junctions, secondSide: false, pairs);
        if (splitSides)
            AddSidePairs(patches, junctions, secondSide: true, pairs);

        return pairs;
    }

    private static void AddSidePairs(
        IReadOnlyList<DraftPatchResult> patches,
        IReadOnlyList<DraftCornerJunction> junctions,
        bool secondSide,
        List<(int IndexA, int IndexB, Point3d CornerPoint)> pairs)
    {
        foreach (var junction in junctions)
        {
            int lastOfA = -1;
            int maxSegA = int.MinValue;
            int firstOfB = -1;
            int minSegB = int.MaxValue;

            for (int i = 0; i < patches.Count; i++)
            {
                DraftPatchResult p = patches[i];
                if (p.IsSecondSide != secondSide)
                    continue;

                if (p.SubChainIndex == junction.SubChainA && p.SegmentIndex >= maxSegA)
                {
                    maxSegA = p.SegmentIndex;
                    lastOfA = i;
                }

                if (p.SubChainIndex == junction.SubChainB && p.SegmentIndex < minSegB)
                {
                    minSegB = p.SegmentIndex;
                    firstOfB = i;
                }
            }

            if (lastOfA >= 0 && firstOfB >= 0 && lastOfA != firstOfB)
                pairs.Add((lastOfA, firstOfB, junction.CornerPoint));
        }
    }
}
