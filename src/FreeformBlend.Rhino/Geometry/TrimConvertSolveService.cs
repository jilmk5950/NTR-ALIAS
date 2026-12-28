using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.TrimConvert;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Measured 3D maximum deviation for one logical boundary edge of a trim-converted surface.
/// </summary>
public readonly record struct TrimConvertEdgeDeviation(
    int EdgeIndex,
    double MaxDeviation,
    Point3d PointOnNew,
    Point3d PointOnOrig);

/// <summary>
/// Disposable per-target solve result including real Rhino Brep, non-rational surface data,
/// true 3D surface deviation, true 4-edge deviations, and center U/V frame.
/// </summary>
public sealed class TrimConvertTargetOutput : IDisposable
{
    public required ResolvedTrimFaceTarget Target { get; init; }
    public required Brep ConvertedBrep { get; init; }
    public required BSplineSurfaceData SurfaceData { get; init; }
    public required double MaxSurfaceDeviation { get; init; }
    public required Point3d SurfaceDevNewPt { get; init; }
    public required Point3d SurfaceDevOrigPt { get; init; }
    public required IReadOnlyList<TrimConvertEdgeDeviation> EdgeDeviations { get; init; }
    public required Point3d UvOrigin { get; init; }
    public required Vector3d UDir { get; init; }
    public required Vector3d VDir { get; init; }
    public required Vector3d Normal { get; init; }

    public double MaxEdgeDeviation
    {
        get
        {
            double max = 0.0;
            for (int i = 0; i < EdgeDeviations.Count; i++)
            {
                if (EdgeDeviations[i].MaxDeviation > max)
                    max = EdgeDeviations[i].MaxDeviation;
            }
            return max;
        }
    }

    public void Dispose()
    {
        ConvertedBrep.Dispose();
    }
}

/// <summary>
/// Aggregated solve output across one or more trim-converted faces.
/// </summary>
public sealed class TrimConvertSolveOutput : IDisposable
{
    public required List<TrimConvertTargetOutput> Targets { get; init; }
    public required bool Success { get; init; }
    public string? ErrorMessage { get; init; }
    public double OverallMaxSurfaceDeviation { get; init; }
    public double OverallMaxEdgeDeviation { get; init; }
    public bool AllPolysurfaceSubFaces { get; init; }
    public bool AnyPolysurfaceSubFace { get; init; }

    public void Dispose()
    {
        foreach (TrimConvertTargetOutput t in Targets)
            t.Dispose();
        Targets.Clear();
    }
}

/// <summary>
/// Orchestrates Rhino-side Trim Convert solving: topology caching, Coons + Laplace UV grid sampling,
/// Core non-rational B-Spline reconstruction, AutoFit, and real 3D surface/edge deviation evaluation.
/// </summary>
public sealed class TrimConvertSolveService : IDisposable
{
    private readonly List<ResolvedTrimFaceTarget> _targets = new();

    public IReadOnlyList<ResolvedTrimFaceTarget> Targets => _targets;

    public bool AllPolysurfaceSubFaces
    {
        get
        {
            if (_targets.Count == 0) return false;
            for (int i = 0; i < _targets.Count; i++)
            {
                if (!_targets[i].IsPolysurfaceSubFace)
                    return false;
            }
            return true;
        }
    }

    public bool AnyPolysurfaceSubFace
    {
        get
        {
            for (int i = 0; i < _targets.Count; i++)
            {
                if (_targets[i].IsPolysurfaceSubFace)
                    return true;
            }
            return false;
        }
    }

    public bool ContainsObjectId(Guid objectId)
    {
        for (int i = 0; i < _targets.Count; i++)
        {
            if (_targets[i].ObjectId == objectId)
                return true;
        }
        return false;
    }

    public bool Initialize(
        RhinoDoc doc,
        IReadOnlyList<ObjRef> objRefs,
        TrimConvertParameters basePreferences,
        out TrimConvertParameters initialParams,
        out string error)
    {
        initialParams = basePreferences;
        error = string.Empty;

        ClearTargets();

        if (doc is null || objRefs is null || objRefs.Count == 0)
        {
            error = "No trimmed faces selected.";
            return false;
        }

        var seen = new HashSet<(Guid Id, int FaceIdx)>();
        var errors = new List<string>();

        for (int i = 0; i < objRefs.Count; i++)
        {
            if (!TrimConvertTopologyResolver.TryResolve(doc, objRefs[i], out ResolvedTrimFaceTarget? resolved, out string err)
                || resolved is null)
            {
                if (!string.IsNullOrEmpty(err))
                    errors.Add(err);
                continue;
            }

            if (!seen.Add((resolved.ObjectId, resolved.FaceIndex)))
            {
                resolved.Dispose();
                continue;
            }

            _targets.Add(resolved);
        }

        if (_targets.Count == 0)
        {
            error = errors.Count > 0 ? errors[0] : "No valid 4-sided trimmed faces found.";
            return false;
        }

        var (uDeg, uSp, vDeg, vSp) = ComputeAutoFit(doc.ModelAbsoluteTolerance, switchUV: false, basePreferences.HullMode);
        initialParams = basePreferences with
        {
            UDegree = uDeg,
            USpans = uSp,
            VDegree = vDeg,
            VSpans = vSp,
            SwitchUV = false
        };
        return true;
    }

    /// <summary>
    /// Computes the minimal Class-A (UDegree, USpans, VDegree, VSpans) that fits all targets
    /// within document tolerance, prioritizing single-span Bezier elevation before adding spans.
    /// </summary>
    public (int UDegree, int USpans, int VDegree, int VSpans) ComputeAutoFit(
        double docTolerance,
        bool switchUV,
        TrimConvertHullMode hullMode = TrimConvertHullMode.Smooth)
    {
        int bestUDeg = 1;
        int bestUSp = 1;
        int bestVDeg = 1;
        int bestVSp = 1;

        for (int i = 0; i < _targets.Count; i++)
        {
            ResolvedTrimFaceTarget t = _targets[i];
            Vec3[,] grid = BuildSampleGrid(t, 49, 49);
            if (switchUV)
                grid = TrimConvertSolver.TransposeGrid(grid);

            int prefU = switchUV ? t.InitialVDegree : t.InitialUDegree;
            int prefV = switchUV ? t.InitialUDegree : t.InitialVDegree;
            TrimConvertFitResult fit = TrimConvertSolver.AutoFit(grid, prefU, prefV, docTolerance, hullMode);

            bestUDeg = Math.Max(bestUDeg, fit.UDegree);
            bestUSp = Math.Max(bestUSp, fit.USpans);
            bestVDeg = Math.Max(bestVDeg, fit.VDegree);
            bestVSp = Math.Max(bestVSp, fit.VSpans);
        }

        return (bestUDeg, bestUSp, bestVDeg, bestVSp);
    }

    public bool TrySolve(
        TrimConvertParameters parameters,
        double docTolerance,
        out TrimConvertSolveOutput? output,
        out string error)
    {
        output = null;
        error = string.Empty;

        if (_targets.Count == 0)
        {
            error = "No targets loaded.";
            return false;
        }

        int uDeg = parameters.EffectiveUDegree;
        int vDeg = parameters.EffectiveVDegree;
        int uSp = parameters.EffectiveUSpans;
        int vSp = parameters.EffectiveVSpans;

        int rawNu;
        int rawNv;
        if (parameters.SwitchUV)
            (rawNv, rawNu) = TrimConvertSolver.ComputeGridSampleCounts(uDeg, uSp, vDeg, vSp);
        else
            (rawNu, rawNv) = TrimConvertSolver.ComputeGridSampleCounts(uDeg, uSp, vDeg, vSp);

        var targetOutputs = new List<TrimConvertTargetOutput>(_targets.Count);
        double maxSurfDev = 0.0;
        double maxEdgeDev = 0.0;

        try
        {
            for (int i = 0; i < _targets.Count; i++)
            {
                ResolvedTrimFaceTarget target = _targets[i];
                Vec3[,] grid = BuildSampleGrid(target, rawNu, rawNv);
                if (parameters.SwitchUV)
                    grid = TrimConvertSolver.TransposeGrid(grid);

                TrimConvertFitResult fit = TrimConvertSolver.FitExplicit(grid, uDeg, uSp, vDeg, vSp, parameters.HullMode);
                Brep brep = RhinoSurfaceBuilder.ToBrep(fit.Surface);
                if (!brep.IsValid || brep.Faces.Count != 1)
                {
                    brep.Dispose();
                    throw new InvalidOperationException("Converted surface produced an invalid Brep.");
                }

                // Ensure output Brep normal matches the original BrepFace orientation.
                EnsureMatchingNormalOrientation(brep, target);

                // Measure real 3D surface deviation against original trimmed BrepFace.
                EvaluateSurfaceDeviation(
                    fit.Surface,
                    target.SourceFaceBrep.Faces[0],
                    out double srfDev,
                    out Point3d srfNewPt,
                    out Point3d srfOrigPt);

                // Measure real 3D deviations along all 4 logical boundary curves.
                List<TrimConvertEdgeDeviation> edgeDevs = EvaluateEdgeDeviations(
                    fit.Surface,
                    target.Side3dCurves,
                    parameters.SwitchUV);

                // Evaluate center UV direction frame.
                BSplineBasis.EvaluateSurface(
                    fit.Surface, 0.5, 0.5,
                    out Vec3 pMid, out Vec3 su, out Vec3 sv, out _, out _, out _);
                Point3d uvOrigin = RhinoEdgeSampler.ToPoint3d(pMid);
                Vector3d uDir = new(su.X, su.Y, su.Z);
                Vector3d vDir = new(sv.X, sv.Y, sv.Z);
                if (!uDir.Unitize()) uDir = Vector3d.XAxis;
                if (!vDir.Unitize()) vDir = Vector3d.YAxis;
                Vector3d nrm = Vector3d.CrossProduct(uDir, vDir);
                if (!nrm.Unitize()) nrm = Vector3d.ZAxis;

                var tOut = new TrimConvertTargetOutput
                {
                    Target = target,
                    ConvertedBrep = brep,
                    SurfaceData = fit.Surface,
                    MaxSurfaceDeviation = srfDev,
                    SurfaceDevNewPt = srfNewPt,
                    SurfaceDevOrigPt = srfOrigPt,
                    EdgeDeviations = edgeDevs,
                    UvOrigin = uvOrigin,
                    UDir = uDir,
                    VDir = vDir,
                    Normal = nrm
                };

                targetOutputs.Add(tOut);
                maxSurfDev = Math.Max(maxSurfDev, srfDev);
                maxEdgeDev = Math.Max(maxEdgeDev, tOut.MaxEdgeDeviation);
            }

            output = new TrimConvertSolveOutput
            {
                Targets = targetOutputs,
                Success = true,
                OverallMaxSurfaceDeviation = maxSurfDev,
                OverallMaxEdgeDeviation = maxEdgeDev,
                AllPolysurfaceSubFaces = AllPolysurfaceSubFaces,
                AnyPolysurfaceSubFace = AnyPolysurfaceSubFace
            };
            return true;
        }
        catch (Exception ex)
        {
            foreach (TrimConvertTargetOutput tOut in targetOutputs)
                tOut.Dispose();
            error = ex.Message;
            return false;
        }
    }

    private static Vec3[,] BuildSampleGrid(ResolvedTrimFaceTarget target, int nu, int nv)
    {
        TrimConvertBoundaryUv boundary = target.SampleBoundaryUv(nu, nv);
        UvPoint[,] uvGrid = TrimConvertSolver.BuildCoonsUvGrid(boundary, laplaceIterations: 24, omega: 1.25);

        Interval uDom = target.UnderlyingSurface.Domain(0);
        Interval vDom = target.UnderlyingSurface.Domain(1);
        var grid = new Vec3[nu, nv];

        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                UvPoint uv = uvGrid[i, j];
                double u = Math.Clamp(uv.U, uDom.Min, uDom.Max);
                double v = Math.Clamp(uv.V, vDom.Min, vDom.Max);
                Point3d pt = target.UnderlyingSurface.PointAt(u, v);
                grid[i, j] = new Vec3(pt.X, pt.Y, pt.Z);
            }
        }

        return grid;
    }

    private static void EnsureMatchingNormalOrientation(Brep newBrep, ResolvedTrimFaceTarget target)
    {
        BrepFace origFace = target.SourceFaceBrep.Faces[0];
        BrepFace newFace = newBrep.Faces[0];

        Point3d mid = newFace.PointAt(newFace.Domain(0).Mid, newFace.Domain(1).Mid);
        Vector3d nNew = newFace.NormalAt(newFace.Domain(0).Mid, newFace.Domain(1).Mid);
        if (!nNew.Unitize())
            return;

        if (!origFace.ClosestPoint(mid, out double u, out double v))
            return;

        Vector3d nOrig = origFace.NormalAt(u, v);
        if (!nOrig.Unitize())
            return;

        if (Vector3d.Multiply(nNew, nOrig) < 0.0)
            newBrep.Flip();
    }

    private static void EvaluateSurfaceDeviation(
        BSplineSurfaceData newSurface,
        BrepFace origFace,
        out double maxDev,
        out Point3d newPtOut,
        out Point3d origPtOut)
    {
        const int samples = 21;
        maxDev = 0.0;
        newPtOut = Point3d.Unset;
        origPtOut = Point3d.Unset;

        for (int i = 0; i < samples; i++)
        {
            double u = (double)i / (samples - 1);
            for (int j = 0; j < samples; j++)
            {
                double v = (double)j / (samples - 1);
                BSplineBasis.EvaluateSurface(newSurface, u, v, out Vec3 p, out _, out _, out _, out _, out _);
                Point3d pNew = RhinoEdgeSampler.ToPoint3d(p);
                if (!origFace.ClosestPoint(pNew, out double ou, out double ov))
                    continue;

                Point3d pOrig = origFace.PointAt(ou, ov);
                double d = pNew.DistanceTo(pOrig);
                if (d > maxDev || !newPtOut.IsValid)
                {
                    maxDev = d;
                    newPtOut = pNew;
                    origPtOut = pOrig;
                }
            }
        }
    }

    private static List<TrimConvertEdgeDeviation> EvaluateEdgeDeviations(
        BSplineSurfaceData newSurface,
        Curve[] origSideCurves,
        bool switchUV)
    {
        // origSideCurves: [0]=South, [1]=North, [2]=West, [3]=East.
        // Natural edges of newSurface:
        // - v = 0 matches South (or West when SwitchUV)
        // - v = 1 matches North (or East when SwitchUV)
        // - u = 0 matches West (or South when SwitchUV)
        // - u = 1 matches East (or North when SwitchUV)
        Curve curveV0 = switchUV ? origSideCurves[2] : origSideCurves[0];
        Curve curveV1 = switchUV ? origSideCurves[3] : origSideCurves[1];
        Curve curveU0 = switchUV ? origSideCurves[0] : origSideCurves[2];
        Curve curveU1 = switchUV ? origSideCurves[1] : origSideCurves[3];

        return
        [
            MeasureSingleEdgeDeviation(1, newSurface, isUConst: false, constVal: 0.0, curveV0),
            MeasureSingleEdgeDeviation(2, newSurface, isUConst: false, constVal: 1.0, curveV1),
            MeasureSingleEdgeDeviation(3, newSurface, isUConst: true, constVal: 0.0, curveU0),
            MeasureSingleEdgeDeviation(4, newSurface, isUConst: true, constVal: 1.0, curveU1)
        ];
    }

    private static TrimConvertEdgeDeviation MeasureSingleEdgeDeviation(
        int edgeIndex,
        BSplineSurfaceData newSurface,
        bool isUConst,
        double constVal,
        Curve origCurve)
    {
        const int samples = 33;
        double maxDev = 0.0;
        Point3d bestNew = Point3d.Unset;
        Point3d bestOrig = Point3d.Unset;

        for (int k = 0; k < samples; k++)
        {
            double s = (double)k / (samples - 1);
            double u = isUConst ? constVal : s;
            double v = isUConst ? s : constVal;

            BSplineBasis.EvaluateSurface(newSurface, u, v, out Vec3 p, out _, out _, out _, out _, out _);
            Point3d pNew = RhinoEdgeSampler.ToPoint3d(p);
            if (!origCurve.ClosestPoint(pNew, out double t))
                continue;

            Point3d pOrig = origCurve.PointAt(t);
            double d = pNew.DistanceTo(pOrig);
            if (d > maxDev || !bestNew.IsValid)
            {
                maxDev = d;
                bestNew = pNew;
                bestOrig = pOrig;
            }
        }

        return new TrimConvertEdgeDeviation(edgeIndex, maxDev, bestNew, bestOrig);
    }

    private void ClearTargets()
    {
        for (int i = 0; i < _targets.Count; i++)
            _targets[i].Dispose();
        _targets.Clear();
    }

    public void Dispose() => ClearTargets();
}
