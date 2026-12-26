using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Eto.Forms;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Stretch;
using Rhino;
using Rhino.ApplicationSettings;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Solved Rhino-side curve output for one Stretch evaluation, owning the preview <see cref="NurbsCurve"/>.
/// </summary>
public sealed class CurveStretchRhinoOutput : IDisposable
{
    public bool Success { get; init; }
    public string ErrorMessage { get; init; } = string.Empty;
    public CurveStretchSolveResult? CoreResult { get; init; }
    public NurbsCurve? PreviewCurve { get; init; }
    public Point3d[] ControlPoints { get; init; } = Array.Empty<Point3d>();

    public void Dispose()
    {
        PreviewCurve?.Dispose();
    }
}

/// <summary>
/// Represents a 3D snap result during Curve Stretch handle dragging (Rhino OSnap or Alias Ctrl+Alt Curve Snap).
/// </summary>
public readonly record struct StretchSnapHit(
    Point3d Point,
    string Label,
    bool IsCurveSlide);

/// <summary>
/// Bridges Rhino standalone open curves to <see cref="CurveStretchSolver"/> and manages curve conversion,
/// session-cached original geometry, and commit geometry construction.
/// </summary>
public sealed class CurveStretchSolveService : IDisposable
{
    private bool _disposed;

    public Guid TargetObjectId { get; private set; } = Guid.Empty;
    public ObjectAttributes? SourceAttributes { get; private set; }
    public NurbsCurve? OriginalNurbs { get; private set; }
    public Point3d[] OriginalControlPoints { get; private set; } = Array.Empty<Point3d>();
    public CurveStretchPreparedCurve? Prepared { get; private set; }
    public double OriginalCharacteristicLength => Prepared?.CharacteristicLength ?? 1.0;

    public bool Initialize(RhinoDoc doc, ObjRef pickedRef, out string errorMessage)
    {
        errorMessage = string.Empty;
        ArgumentNullException.ThrowIfNull(doc);
        ArgumentNullException.ThrowIfNull(pickedRef);

        if (pickedRef.Edge() is not null || pickedRef.Face() is not null)
        {
            errorMessage = "Surface edges cannot be stretched directly. Select a standalone open curve.";
            return false;
        }

        var rhObj = doc.Objects.FindId(pickedRef.ObjectId);
        if (rhObj is null || rhObj.IsDeleted || rhObj.Geometry is not Curve crv)
        {
            errorMessage = "Selected object is not a valid curve.";
            return false;
        }

        if (!crv.IsValid || crv.IsShort(System.Math.Max(doc.ModelAbsoluteTolerance * 0.5, 1e-6)))
        {
            errorMessage = "Selected curve is invalid or degenerate.";
            return false;
        }

        if (crv.IsClosed || crv.IsPeriodic)
        {
            errorMessage = "FreeformCurveStretch only supports open curves.";
            return false;
        }

        NurbsCurve? nurbs = crv.ToNurbsCurve();
        if (nurbs is null || !nurbs.IsValid)
        {
            nurbs?.Dispose();
            errorMessage = "Failed to convert selected curve to NURBS representation.";
            return false;
        }

        try
        {
            BSplineCurveData coreData = RhinoCurveBuilder.FromNurbsCurve(nurbs);
            var prepared = CurveStretchSolver.Prepare(coreData);

            OriginalNurbs?.Dispose();
            SourceAttributes?.Dispose();

            TargetObjectId = rhObj.Id;
            SourceAttributes = rhObj.Attributes.Duplicate();
            SourceAttributes.ObjectId = Guid.Empty;
            SourceAttributes.UserDictionary.Clear();
            SourceAttributes.Visible = true;

            OriginalNurbs = nurbs;
            Prepared = prepared;
            OriginalControlPoints = ExtractControlPoints(coreData);
            return true;
        }
        catch (Exception ex)
        {
            nurbs.Dispose();
            errorMessage = ex.Message;
            return false;
        }
    }

    public bool TrySolve(
        CurveStretchState state,
        BSplineCurveData? baseCurve,
        bool computeComb,
        int combDensity,
        int priorityHandleIndex,
        bool priorityIsTangent,
        out CurveStretchRhinoOutput? output,
        bool buildPreviewCurve = true)
    {
        output = null;
        if (_disposed || Prepared is null)
            return false;

        int samples = computeComb ? System.Math.Clamp(combDensity, 12, 160) : 0;
        var effBase = baseCurve ?? state.CurrentCurve ?? Prepared.OriginalCurve;
        var coreRes = CurveStretchSolver.Solve(
            Prepared,
            effBase,
            state,
            priorityHandleIndex,
            priorityIsTangent,
            samples);

        if (!coreRes.Success || coreRes.Curve is null)
        {
            output = new CurveStretchRhinoOutput
            {
                Success = false,
                ErrorMessage = coreRes.ErrorMessage,
                CoreResult = coreRes
            };
            return false;
        }

        NurbsCurve? previewCurve = null;
        try
        {
            if (buildPreviewCurve)
                previewCurve = RhinoCurveBuilder.ToNurbsCurve(coreRes.Curve);

            output = new CurveStretchRhinoOutput
            {
                Success = true,
                CoreResult = coreRes,
                PreviewCurve = previewCurve,
                ControlPoints = ExtractControlPoints(coreRes.Curve)
            };
            return true;
        }
        catch (Exception ex)
        {
            previewCurve?.Dispose();
            output = new CurveStretchRhinoOutput
            {
                Success = false,
                ErrorMessage = ex.Message,
                CoreResult = coreRes
            };
            return false;
        }
    }

    public NurbsCurve? BuildCommitCurve(CurveStretchRhinoOutput output)
    {
        if (output.CoreResult?.Curve is null)
            return null;
        return RhinoCurveBuilder.ToNurbsCurve(output.CoreResult.Curve);
    }

    private static Point3d[] ExtractControlPoints(BSplineCurveData curve)
    {
        var pts = new Point3d[curve.Count];
        for (int i = 0; i < curve.Count; i++)
        {
            var p = curve.ControlPoints[i];
            pts[i] = new Point3d(p.X, p.Y, p.Z);
        }
        return pts;
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;

        OriginalNurbs?.Dispose();
        OriginalNurbs = null;
        SourceAttributes?.Dispose();
        SourceAttributes = null;
        Prepared = null;
    }
}

/// <summary>
/// Fast non-modal 3D scene snap helper for Curve Stretch:
/// - Supports Alias-style Ctrl+Alt Curve Snapping (snap onto any scene curve or Brep edge and slide along it)
/// - Honors Rhino's global ModelAidSettings.Osnap / OsnapModes (End, Mid, Knot, Quad, Point, Near) with Alt temporary disable
/// </summary>
public sealed class StretchSceneSnapHelper : IDisposable
{
    private const double DefaultSnapRadiusPx = 15.0;
    private const int MaxSceneCurves = 240;
    private const int VkControl = 0x11;
    private const int VkMenu = 0x12; // Alt

    private readonly record struct DiscreteCandidate(OsnapModes Mode, Point3d Point, string Label);
    private readonly record struct CurveCandidate(Curve Curve, BoundingBox Bbox);

    private readonly List<DiscreteCandidate> _discrete = new();
    private readonly List<CurveCandidate> _curves = new();
    private bool _disposed;

    public static bool IsCtrlKeyDown()
    {
        if (OperatingSystem.IsWindows())
            return (GetAsyncKeyState(VkControl) & 0x8000) != 0;
        return (Keyboard.Modifiers & Keys.Control) != Keys.None;
    }

    public static bool IsAltKeyDown()
    {
        if (OperatingSystem.IsWindows())
            return (GetAsyncKeyState(VkMenu) & 0x8000) != 0;
        return (Keyboard.Modifiers & Keys.Alt) != Keys.None;
    }

    /// <summary>Alias workflow: holding Ctrl + Alt activates curve snapping onto any scene curve or edge.</summary>
    public static bool IsAliasCurveSnapComboDown() => IsCtrlKeyDown() && IsAltKeyDown();

    /// <summary>
    /// Collects visible scene curves, Brep edges, and discrete OSnap points once on drag start.
    /// </summary>
    public void BuildCache(RhinoDoc doc, Guid excludeOriginalId, Guid excludePreviewId)
    {
        Clear();
        if (doc is null || _disposed)
            return;

        var settings = new ObjectEnumeratorSettings
        {
            NormalObjects = true,
            LockedObjects = true,
            HiddenObjects = false,
            DeletedObjects = false,
            ObjectTypeFilter = ObjectType.Point | ObjectType.Curve | ObjectType.Brep | ObjectType.Surface | ObjectType.Extrusion
        };

        int curveCount = 0;
        foreach (var rhObj in doc.Objects.GetObjectList(settings))
        {
            if (rhObj.Id == excludeOriginalId || (excludePreviewId != Guid.Empty && rhObj.Id == excludePreviewId))
                continue;

            GeometryBase geom = rhObj.Geometry;
            if (geom is global::Rhino.Geometry.Point ptGeom && ptGeom.Location.IsValid)
            {
                _discrete.Add(new DiscreteCandidate(OsnapModes.Point, ptGeom.Location, "Pt"));
                continue;
            }

            if (curveCount >= MaxSceneCurves)
                continue;

            if (geom is Curve crv && crv.IsValid)
            {
                Curve? dup = crv.DuplicateCurve();
                if (dup is not null)
                {
                    AddCurveAndDiscretePoints(dup, ref curveCount);
                }
            }
            else if (RhinoEdgeSampler.TryResolveBrep(geom, out Brep? brep, out bool ownsBrep) && brep is not null)
            {
                try
                {
                    for (int e = 0; e < brep.Edges.Count && curveCount < MaxSceneCurves; e++)
                    {
                        Curve? edgeDup = brep.Edges[e].DuplicateCurve();
                        if (edgeDup is not null)
                            AddCurveAndDiscretePoints(edgeDup, ref curveCount);
                    }
                }
                finally
                {
                    if (ownsBrep)
                        brep.Dispose();
                }
            }
        }
    }

    /// <summary>
    /// Evaluates active snap candidates against the viewport cursor and mouse ray.
    /// </summary>
    public bool TrySnap(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Line mouseRay,
        bool forceCurveSnap,
        out StretchSnapHit hit,
        double snapRadiusPx = DefaultSnapRadiusPx)
    {
        hit = default;
        if (_disposed)
            return false;

        bool aliasCurveSnap = forceCurveSnap || IsAliasCurveSnapComboDown();
        bool altOnlyDisable = !aliasCurveSnap && IsAltKeyDown();
        OsnapModes osnapModes = (ModelAidSettings.Osnap && !altOnlyDisable)
            ? ModelAidSettings.OsnapModes
            : OsnapModes.None;

        // 1. Check discrete OSnap points first (End, Mid, Knot, Point) unless in forced curve-only slide mode.
        if (osnapModes != OsnapModes.None && _discrete.Count > 0)
        {
            double bestDist = snapRadiusPx;
            int bestIdx = -1;

            for (int i = 0; i < _discrete.Count; i++)
            {
                var c = _discrete[i];
                if ((osnapModes & c.Mode) == OsnapModes.None)
                    continue;
                if (!IsInFrontOfCamera(viewport, c.Point))
                    continue;

                Point2d sp = viewport.WorldToClient(c.Point);
                if (!sp.IsValid)
                    continue;

                double dx = sp.X - screenX;
                double dy = sp.Y - screenY;
                double d = System.Math.Sqrt(dx * dx + dy * dy);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestIdx = i;
                }
            }

            if (bestIdx >= 0)
            {
                var best = _discrete[bestIdx];
                hit = new StretchSnapHit(best.Point, best.Label, IsCurveSlide: false);
                return true;
            }
        }

        // 2. Check curve snapping (Alias Ctrl+Alt curve snap OR Rhino OsnapModes.Near).
        bool allowCurveSnap = aliasCurveSnap || (osnapModes & OsnapModes.Near) != OsnapModes.None;
        if (!allowCurveSnap || _curves.Count == 0)
            return false;

        double bestCurvePx = aliasCurveSnap ? System.Math.Max(snapRadiusPx * 1.6, 24.0) : snapRadiusPx;
        Point3d bestPt = Point3d.Unset;

        for (int i = 0; i < _curves.Count; i++)
        {
            var cand = _curves[i];
            if (!IsBboxNearCursor(viewport, cand.Bbox, screenX, screenY, bestCurvePx + 18.0))
                continue;

            if (TryFindClosestScreenPointOnCurve(viewport, cand.Curve, screenX, screenY, mouseRay, out Point3d pt, out double pxDist) &&
                pxDist < bestCurvePx)
            {
                bestCurvePx = pxDist;
                bestPt = pt;
            }
        }

        if (bestPt.IsValid)
        {
            hit = new StretchSnapHit(bestPt, aliasCurveSnap ? "Curve" : "Near", IsCurveSlide: true);
            return true;
        }

        return false;
    }

    public void Clear()
    {
        for (int i = 0; i < _curves.Count; i++)
            _curves[i].Curve.Dispose();
        _curves.Clear();
        _discrete.Clear();
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;
        Clear();
    }

    private void AddCurveAndDiscretePoints(Curve dup, ref int curveCount)
    {
        BoundingBox bbox = dup.GetBoundingBox(false);
        if (!bbox.IsValid)
        {
            dup.Dispose();
            return;
        }

        _curves.Add(new CurveCandidate(dup, bbox));
        curveCount++;

        Point3d start = dup.PointAtStart;
        Point3d end = dup.PointAtEnd;
        if (start.IsValid) _discrete.Add(new DiscreteCandidate(OsnapModes.End, start, "End"));
        if (end.IsValid) _discrete.Add(new DiscreteCandidate(OsnapModes.End, end, "End"));

        if (dup.NormalizedLengthParameter(0.5, out double tMid))
        {
            Point3d mid = dup.PointAt(tMid);
            if (mid.IsValid)
                _discrete.Add(new DiscreteCandidate(OsnapModes.Midpoint, mid, "Mid"));
        }

        if (dup is NurbsCurve nc)
        {
            Interval dom = nc.Domain;
            double prev = double.NaN;
            for (int k = 0; k < nc.Knots.Count; k++)
            {
                double kv = nc.Knots[k];
                if (kv <= dom.T0 + 1e-8 || kv >= dom.T1 - 1e-8)
                    continue;
                if (!double.IsNaN(prev) && System.Math.Abs(kv - prev) <= 1e-8)
                    continue;
                prev = kv;
                Point3d kp = nc.PointAt(kv);
                if (kp.IsValid)
                    _discrete.Add(new DiscreteCandidate(OsnapModes.Knot, kp, "Knot"));
            }
        }
    }

    private static bool TryFindClosestScreenPointOnCurve(
        RhinoViewport viewport,
        Curve curve,
        double screenX,
        double screenY,
        Line mouseRay,
        out Point3d closestPt,
        out double pixelDistance)
    {
        closestPt = Point3d.Unset;
        pixelDistance = double.MaxValue;

        const int coarseSteps = 40;
        const int fineSteps = 14;
        Interval dom = curve.Domain;
        if (!dom.IsValid || dom.Length <= 1e-12)
            return false;

        double bestPxSq = double.MaxValue;
        double bestF = 0.0;

        for (int i = 0; i <= coarseSteps; i++)
        {
            double f = (double)i / coarseSteps;
            Point3d pt = curve.PointAt(dom.ParameterAt(f));
            if (!IsInFrontOfCamera(viewport, pt))
                continue;
            Point2d sp = viewport.WorldToClient(pt);
            if (!sp.IsValid)
                continue;

            double dx = sp.X - screenX;
            double dy = sp.Y - screenY;
            double dSq = dx * dx + dy * dy;
            if (dSq < bestPxSq)
            {
                bestPxSq = dSq;
                bestF = f;
            }
        }

        if (bestPxSq == double.MaxValue)
            return false;

        double lo = System.Math.Max(0.0, bestF - 1.0 / coarseSteps);
        double hi = System.Math.Min(1.0, bestF + 1.0 / coarseSteps);
        Point3d bestWorld = curve.PointAt(dom.ParameterAt(bestF));

        for (int i = 0; i <= fineSteps; i++)
        {
            double f = lo + (hi - lo) * i / fineSteps;
            Point3d pt = curve.PointAt(dom.ParameterAt(f));
            if (!IsInFrontOfCamera(viewport, pt))
                continue;
            Point2d sp = viewport.WorldToClient(pt);
            if (!sp.IsValid)
                continue;

            double dx = sp.X - screenX;
            double dy = sp.Y - screenY;
            double dSq = dx * dx + dy * dy;
            if (dSq < bestPxSq)
            {
                bestPxSq = dSq;
                bestWorld = pt;
            }
        }

        // One more ray-proximity polish around bestWorld.
        if (curve.ClosestPoint(mouseRay.ClosestPoint(bestWorld, false), out double tPolish))
        {
            Point3d polished = curve.PointAt(tPolish);
            if (IsInFrontOfCamera(viewport, polished))
            {
                Point2d sp = viewport.WorldToClient(polished);
                if (sp.IsValid)
                {
                    double dx = sp.X - screenX;
                    double dy = sp.Y - screenY;
                    double dSq = dx * dx + dy * dy;
                    if (dSq < bestPxSq)
                    {
                        bestPxSq = dSq;
                        bestWorld = polished;
                    }
                }
            }
        }

        closestPt = bestWorld;
        pixelDistance = System.Math.Sqrt(bestPxSq);
        return closestPt.IsValid;
    }

    private static bool IsBboxNearCursor(
        RhinoViewport viewport,
        BoundingBox bbox,
        double screenX,
        double screenY,
        double padPx)
    {
        Point3d[] corners = bbox.GetCorners();
        if (corners is null || corners.Length == 0)
            return true;

        double minX = double.MaxValue, maxX = double.MinValue;
        double minY = double.MaxValue, maxY = double.MinValue;
        bool anyInFront = false;

        for (int i = 0; i < corners.Length; i++)
        {
            if (!IsInFrontOfCamera(viewport, corners[i]))
                return true; // Straddles near plane: don't cull.

            Point2d sp = viewport.WorldToClient(corners[i]);
            if (!sp.IsValid)
                continue;

            anyInFront = true;
            if (sp.X < minX) minX = sp.X;
            if (sp.X > maxX) maxX = sp.X;
            if (sp.Y < minY) minY = sp.Y;
            if (sp.Y > maxY) maxY = sp.Y;
        }

        if (!anyInFront)
            return false;

        return screenX >= minX - padPx && screenX <= maxX + padPx &&
               screenY >= minY - padPx && screenY <= maxY + padPx;
    }

    private static bool IsInFrontOfCamera(RhinoViewport viewport, Point3d pt)
    {
        if (!pt.IsValid)
            return false;
        if (!viewport.IsPerspectiveProjection)
            return true;
        return Vector3d.Multiply(pt - viewport.CameraLocation, viewport.CameraDirection) > 1e-3;
    }

    [DllImport("user32.dll")]
    private static extern short GetAsyncKeyState(int vKey);
}
