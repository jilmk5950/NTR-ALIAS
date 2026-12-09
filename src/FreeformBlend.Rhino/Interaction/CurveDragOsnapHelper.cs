using System;
using System.Collections.Generic;
using System.Drawing;
using System.Runtime.InteropServices;
using Eto.Forms;
using FreeformBlend.Rhino.Geometry;
using Rhino;
using Rhino.ApplicationSettings;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Represents a single snapped Osnap hit along a target curve during interactive viewport dragging.
/// </summary>
public readonly record struct CurveOsnapHit(
    OsnapModes Mode,
    double Fraction,
    Point3d Point,
    string Label);

/// <summary>
/// Shared non-modal Osnap engine for interactive curve-constrained viewport drags
/// (Curve Blend anchor sliding and Surface Blend Modify Range handles).
/// Reads Rhino's global ModelAidSettings.Osnap / OsnapModes, honors Alt temporary disable,
/// precomputes exact normalized [0, 1] candidates once on drag start (zero per-frame allocations),
/// and renders crisp Rhino-style screen-space Osnap markers and tags.
/// </summary>
public sealed class CurveDragOsnapHelper
{
    public const double DefaultSnapRadiusPx = 14.0;

    private const int MaxSceneCurvesForOsnap = 200;
    private const int VkMenu = 0x12; // Alt key

    private static readonly OsnapModes SupportedModes =
        OsnapModes.End |
        OsnapModes.Midpoint |
        OsnapModes.Knot |
        OsnapModes.Quadrant |
        OsnapModes.Point |
        OsnapModes.Intersection |
        OsnapModes.Perpendicular;

    private readonly List<CurveOsnapHit> _candidates = new();

    public void Clear() => _candidates.Clear();

    public static bool IsAltKeyDown()
    {
        if (OperatingSystem.IsWindows())
            return (GetAsyncKeyState(VkMenu) & 0x8000) != 0;

        return (Keyboard.Modifiers & Keys.Alt) != Keys.None;
    }

    public static bool IsOsnapEnabledNow() =>
        ModelAidSettings.Osnap &&
        !IsAltKeyDown() &&
        (ModelAidSettings.OsnapModes & SupportedModes) != OsnapModes.None;

    /// <summary>
    /// Precomputes exact normalized [0, 1] Osnap candidates on targetCurve once on drag start.
    /// Set byArcLength=false for normalized domain parameter fractions (Curve Blend) or
    /// byArcLength=true for normalized arc-length fractions (Surface Blend Modify Range).
    /// </summary>
    public void BuildCandidates(
        RhinoDoc? doc,
        Curve? targetCurve,
        bool byArcLength,
        Point3d? oppositePoint = null,
        IReadOnlyCollection<Guid>? excludeObjectIds = null)
    {
        _candidates.Clear();
        if (doc is null || targetCurve is null || !targetCurve.IsValid)
            return;

        Interval dom = targetCurve.Domain;
        if (!dom.IsValid || dom.Length <= 1e-12)
            return;

        double totalLength = byArcLength ? targetCurve.GetLength() : 0.0;
        double modelTol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
        double onCurveTol = System.Math.Max(modelTol * 5.0, 1e-4);

        double ToFraction(double t)
        {
            double tc = System.Math.Clamp(t, dom.T0, dom.T1);
            if (!byArcLength)
            {
                double nf = dom.NormalizedParameterAt(tc);
                return double.IsFinite(nf) ? System.Math.Clamp(nf, 0.0, 1.0) : 0.5;
            }

            if (tc <= dom.T0 + 1e-12)
                return 0.0;
            if (tc >= dom.T1 - 1e-12)
                return 1.0;
            if (totalLength <= 1e-12)
            {
                double nf = dom.NormalizedParameterAt(tc);
                return double.IsFinite(nf) ? System.Math.Clamp(nf, 0.0, 1.0) : 0.5;
            }

            double subLen = targetCurve.GetLength(new Interval(dom.T0, tc));
            return double.IsFinite(subLen) ? System.Math.Clamp(subLen / totalLength, 0.0, 1.0) : 0.5;
        }

        void AddCandidateAtParam(OsnapModes mode, double t, string label)
        {
            if (!double.IsFinite(t))
                return;

            double tc = System.Math.Clamp(t, dom.T0, dom.T1);
            Point3d pt = targetCurve.PointAt(tc);
            if (!pt.IsValid)
                return;

            double frac = ToFraction(tc);
            for (int i = 0; i < _candidates.Count; i++)
            {
                var existing = _candidates[i];
                if (existing.Mode == mode &&
                    (System.Math.Abs(existing.Fraction - frac) <= 1e-5 || existing.Point.DistanceTo(pt) <= modelTol))
                {
                    return;
                }
            }

            _candidates.Add(new CurveOsnapHit(mode, frac, pt, label));
        }

        // 1. End: target curve endpoints.
        AddCandidateAtParam(OsnapModes.End, dom.T0, "End");
        AddCandidateAtParam(OsnapModes.End, dom.T1, "End");

        // 2. Mid: arc-length midpoint of target curve.
        if (targetCurve.NormalizedLengthParameter(0.5, out double tMid))
            AddCandidateAtParam(OsnapModes.Midpoint, tMid, "Mid");

        // 3. Knot: interior knot parameters of NURBS representation.
        CollectKnotCandidates(targetCurve, dom, AddCandidateAtParam);

        // 4. Quad: circle/arc quadrants and active CPlane X/Y extreme parameters.
        CollectQuadCandidates(doc, targetCurve, dom, modelTol, AddCandidateAtParam);

        // 5. Perpendicular: perpendicular foot from oppositePoint onto targetCurve.
        if (oppositePoint is { IsValid: true } opp &&
            targetCurve.ClosestPoint(opp, out double tPerp) &&
            tPerp > dom.T0 + 1e-6 && tPerp < dom.T1 - 1e-6)
        {
            Point3d foot = targetCurve.PointAt(tPerp);
            Vector3d tan = targetCurve.TangentAt(tPerp);
            Vector3d vec = opp - foot;
            if (vec.Length > modelTol && vec.Unitize() && tan.Unitize() &&
                System.Math.Abs(Vector3d.Multiply(vec, tan)) < 0.02)
            {
                AddCandidateAtParam(OsnapModes.Perpendicular, tPerp, "Perp");
            }
        }

        // 6. Scene-based candidates (Point, nearby End, real Curve-Curve Intersect).
        OsnapModes currentModes = ModelAidSettings.OsnapModes;
        bool wantScenePoint = (currentModes & OsnapModes.Point) != OsnapModes.None;
        bool wantSceneEnd = (currentModes & OsnapModes.End) != OsnapModes.None;
        bool wantSceneInt = (currentModes & OsnapModes.Intersection) != OsnapModes.None;

        if (!wantScenePoint && !wantSceneEnd && !wantSceneInt)
            return;

        BoundingBox targetBbox = targetCurve.GetBoundingBox(false);
        if (!targetBbox.IsValid)
            return;

        targetBbox.Inflate(System.Math.Max(onCurveTol * 4.0, 1e-3));

        HashSet<Guid>? excluded = null;
        if (excludeObjectIds is { Count: > 0 })
        {
            excluded = new HashSet<Guid>();
            foreach (Guid id in excludeObjectIds)
            {
                if (id != Guid.Empty)
                    excluded.Add(id);
            }
        }

        if (wantScenePoint)
            CollectScenePointCandidates(doc, targetCurve, targetBbox, onCurveTol, excluded, AddCandidateAtParam);

        if (wantSceneEnd || wantSceneInt)
            CollectSceneCurveAndEdgeCandidates(doc, targetCurve, targetBbox, modelTol, onCurveTol, wantSceneEnd, wantSceneInt, excluded, AddCandidateAtParam);
    }

    /// <summary>
    /// Evaluates precomputed candidates in screen space against activeModes and returns the closest hit
    /// within snapRadiusPx (ignoring candidates behind the perspective near plane and ignoring OsnapModes.Near).
    /// </summary>
    public bool TrySnap(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        double snapRadiusPx,
        OsnapModes activeModes,
        out CurveOsnapHit hit)
    {
        hit = default;
        if (_candidates.Count == 0)
            return false;

        OsnapModes filteredModes = activeModes & SupportedModes;
        if (filteredModes == OsnapModes.None)
            return false;

        double bestDist = snapRadiusPx;
        int bestIdx = -1;

        for (int i = 0; i < _candidates.Count; i++)
        {
            var c = _candidates[i];
            if ((filteredModes & c.Mode) == OsnapModes.None)
                continue;

            if (!IsPointInFrontOfNearPlane(viewport, c.Point))
                continue;

            Point2d screenPt = viewport.WorldToClient(c.Point);
            if (!screenPt.IsValid)
                continue;

            double dx = screenPt.X - screenX;
            double dy = screenPt.Y - screenY;
            double dist = System.Math.Sqrt(dx * dx + dy * dy);
            if (dist <= bestDist)
            {
                bestDist = dist;
                bestIdx = i;
            }
        }

        if (bestIdx < 0)
            return false;

        hit = _candidates[bestIdx];
        return true;
    }

    /// <summary>
    /// Draws a crisp Rhino-style Osnap marker and compact high-contrast mode tag at the snapped point.
    /// </summary>
    public static void DrawOsnapIndicator(DisplayPipeline display, CurveOsnapHit? hit)
    {
        if (hit is not { } h || !h.Point.IsValid)
            return;

        RhinoViewport viewport = display.Viewport;
        if (!IsPointInFrontOfNearPlane(viewport, h.Point))
            return;

        Point2d c = viewport.WorldToClient(h.Point);
        if (!c.IsValid)
            return;

        int cx = (int)System.Math.Round(c.X);
        int cy = (int)System.Math.Round(c.Y);

        // Crisp square reticle with dark outer halo + bright white/yellow core.
        Draw2dSquare(display, cx, cy, 6, Color.FromArgb(220, 20, 20, 24), 2.5f);
        Draw2dSquare(display, cx, cy, 5, Color.FromArgb(255, 255, 255), 1.5f);
        display.Draw2dLine(new System.Drawing.Point(cx - 3, cy), new System.Drawing.Point(cx + 3, cy), Color.FromArgb(255, 225, 60), 1.5f);
        display.Draw2dLine(new System.Drawing.Point(cx, cy - 3), new System.Drawing.Point(cx, cy + 3), Color.FromArgb(255, 225, 60), 1.5f);

        // Compact high-contrast Rhino-style Osnap label tag slightly offset from the reticle.
        int tagW = System.Math.Max(30, h.Label.Length * 7 + 12);
        const int tagH = 18;
        var rect = new Rectangle(cx + 10, cy - tagH - 6, tagW, tagH);
        display.Draw2dRectangle(rect, Color.FromArgb(235, 245, 215, 70), 1, Color.FromArgb(230, 24, 26, 32));
        display.Draw2dText(
            h.Label,
            Color.White,
            new Point2d(rect.Left + rect.Width * 0.5, rect.Top + rect.Height * 0.5),
            middleJustified: true,
            height: 11);
    }

    private static void CollectKnotCandidates(
        Curve targetCurve,
        Interval dom,
        Action<OsnapModes, double, string> addCandidate)
    {
        NurbsCurve? nc = targetCurve as NurbsCurve;
        bool ownsNurbs = false;
        if (nc is null)
        {
            nc = targetCurve.ToNurbsCurve();
            ownsNurbs = nc is not null;
        }

        if (nc is null)
            return;

        try
        {
            var knots = nc.Knots;
            double prevKnot = double.NaN;
            for (int i = 0; i < knots.Count; i++)
            {
                double k = knots[i];
                if (k <= dom.T0 + 1e-9 || k >= dom.T1 - 1e-9)
                    continue;
                if (!double.IsNaN(prevKnot) && System.Math.Abs(k - prevKnot) <= 1e-9)
                    continue;

                prevKnot = k;
                addCandidate(OsnapModes.Knot, k, "Knot");
            }
        }
        finally
        {
            if (ownsNurbs)
                nc.Dispose();
        }
    }

    private static void CollectQuadCandidates(
        RhinoDoc doc,
        Curve targetCurve,
        Interval dom,
        double tol,
        Action<OsnapModes, double, string> addCandidate)
    {
        double arcTol = System.Math.Max(tol * 2.0, 1e-4);
        if (targetCurve.TryGetCircle(out Circle circle, arcTol))
        {
            for (int q = 0; q < 4; q++)
            {
                Point3d qPt = circle.PointAt(q * System.Math.PI * 0.5);
                if (targetCurve.ClosestPoint(qPt, out double tNear, arcTol * 2.0))
                    addCandidate(OsnapModes.Quadrant, tNear, "Quad");
            }
            return;
        }

        if (targetCurve.TryGetArc(out Arc arc, arcTol))
        {
            for (int q = 0; q < 4; q++)
            {
                Point3d qPt = arc.Plane.PointAt(
                    arc.Radius * System.Math.Cos(q * System.Math.PI * 0.5),
                    arc.Radius * System.Math.Sin(q * System.Math.PI * 0.5));
                if (targetCurve.ClosestPoint(qPt, out double tNear, arcTol * 2.0) &&
                    targetCurve.PointAt(tNear).DistanceTo(qPt) <= arcTol * 2.0)
                {
                    addCandidate(OsnapModes.Quadrant, tNear, "Quad");
                }
            }
            return;
        }

        Plane cplane = doc.Views.ActiveView?.ActiveViewport.ConstructionPlane() ?? Plane.WorldXY;
        AddExtremeParams(targetCurve, dom, cplane.XAxis, addCandidate);
        AddExtremeParams(targetCurve, dom, cplane.YAxis, addCandidate);
    }

    private static void AddExtremeParams(
        Curve targetCurve,
        Interval dom,
        Vector3d direction,
        Action<OsnapModes, double, string> addCandidate)
    {
        if (!direction.IsValid || direction.IsTiny())
            return;

        double[]? extParams = targetCurve.ExtremeParameters(direction);
        if (extParams is null)
            return;

        foreach (double t in extParams)
        {
            if (t > dom.T0 + 1e-6 && t < dom.T1 - 1e-6)
                addCandidate(OsnapModes.Quadrant, t, "Quad");
        }
    }

    private static void CollectScenePointCandidates(
        RhinoDoc doc,
        Curve targetCurve,
        BoundingBox targetBbox,
        double onCurveTol,
        HashSet<Guid>? excluded,
        Action<OsnapModes, double, string> addCandidate)
    {
        var settings = new ObjectEnumeratorSettings
        {
            NormalObjects = true,
            LockedObjects = true,
            HiddenObjects = false,
            DeletedObjects = false,
            ObjectTypeFilter = ObjectType.Point
        };

        foreach (var rhObj in doc.Objects.GetObjectList(settings))
        {
            if (excluded is not null && excluded.Contains(rhObj.Id))
                continue;

            if (rhObj.Geometry is global::Rhino.Geometry.Point ptGeom)
            {
                Point3d loc = ptGeom.Location;
                if (!targetBbox.Contains(loc))
                    continue;

                if (targetCurve.ClosestPoint(loc, out double tNear, onCurveTol) &&
                    targetCurve.PointAt(tNear).DistanceTo(loc) <= onCurveTol)
                {
                    addCandidate(OsnapModes.Point, tNear, "Pt");
                }
            }
        }
    }

    private static void CollectSceneCurveAndEdgeCandidates(
        RhinoDoc doc,
        Curve targetCurve,
        BoundingBox targetBbox,
        double modelTol,
        double onCurveTol,
        bool wantSceneEnd,
        bool wantSceneInt,
        HashSet<Guid>? excluded,
        Action<OsnapModes, double, string> addCandidate)
    {
        var settings = new ObjectEnumeratorSettings
        {
            NormalObjects = true,
            LockedObjects = true,
            HiddenObjects = false,
            DeletedObjects = false,
            ObjectTypeFilter = ObjectType.Curve | ObjectType.Brep | ObjectType.Surface | ObjectType.Extrusion
        };

        Point3d targetStart = targetCurve.PointAtStart;
        Point3d targetMid = targetCurve.PointAt(targetCurve.Domain.Mid);
        Point3d targetEnd = targetCurve.PointAtEnd;

        int inspectedCurves = 0;

        void InspectOtherCurve(Curve other)
        {
            if (inspectedCurves >= MaxSceneCurvesForOsnap)
                return;

            BoundingBox otherBbox = other.GetBoundingBox(false);
            if (!otherBbox.IsValid || !BoundingBoxesOverlap(targetBbox, otherBbox))
                return;

            // Skip curves geometrically identical to targetCurve so self-intersection isn't wasted.
            if (IsGeometricallyCoincidentCurve(other, targetStart, targetMid, targetEnd, onCurveTol))
                return;

            inspectedCurves++;

            if (wantSceneEnd)
            {
                TryAddNearbyEndpoint(targetCurve, other.PointAtStart, onCurveTol, addCandidate);
                TryAddNearbyEndpoint(targetCurve, other.PointAtEnd, onCurveTol, addCandidate);
            }

            if (wantSceneInt)
            {
                var events = Intersection.CurveCurve(targetCurve, other, modelTol, modelTol);
                if (events is not null)
                {
                    for (int i = 0; i < events.Count; i++)
                    {
                        var ev = events[i];
                        if (ev.IsPoint && !ev.IsOverlap)
                            addCandidate(OsnapModes.Intersection, ev.ParameterA, "Int");
                    }
                }
            }
        }

        foreach (var rhObj in doc.Objects.GetObjectList(settings))
        {
            if (inspectedCurves >= MaxSceneCurvesForOsnap)
                break;

            if (excluded is not null && excluded.Contains(rhObj.Id))
                continue;

            GeometryBase geom = rhObj.Geometry;
            BoundingBox objBbox = geom.GetBoundingBox(false);
            if (!objBbox.IsValid || !BoundingBoxesOverlap(targetBbox, objBbox))
                continue;

            if (geom is Curve crv)
            {
                InspectOtherCurve(crv);
            }
            else if (RhinoEdgeSampler.TryResolveBrep(geom, out Brep? brep, out bool ownsBrep) && brep is not null)
            {
                try
                {
                    for (int e = 0; e < brep.Edges.Count && inspectedCurves < MaxSceneCurvesForOsnap; e++)
                    {
                        BrepEdge edge = brep.Edges[e];
                        InspectOtherCurve(edge);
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

    private static void TryAddNearbyEndpoint(
        Curve targetCurve,
        Point3d endpoint,
        double onCurveTol,
        Action<OsnapModes, double, string> addCandidate)
    {
        if (!endpoint.IsValid)
            return;

        if (targetCurve.ClosestPoint(endpoint, out double tNear, onCurveTol) &&
            targetCurve.PointAt(tNear).DistanceTo(endpoint) <= onCurveTol)
        {
            addCandidate(OsnapModes.End, tNear, "End");
        }
    }

    private static bool IsGeometricallyCoincidentCurve(
        Curve other,
        Point3d targetStart,
        Point3d targetMid,
        Point3d targetEnd,
        double tol)
    {
        Point3d s = other.PointAtStart;
        Point3d e = other.PointAtEnd;
        Point3d m = other.PointAt(other.Domain.Mid);
        bool sameDir = s.DistanceTo(targetStart) <= tol && e.DistanceTo(targetEnd) <= tol && m.DistanceTo(targetMid) <= tol;
        bool revDir = s.DistanceTo(targetEnd) <= tol && e.DistanceTo(targetStart) <= tol && m.DistanceTo(targetMid) <= tol;
        return sameDir || revDir;
    }

    private static bool BoundingBoxesOverlap(BoundingBox a, BoundingBox b) =>
        a.Min.X <= b.Max.X && a.Max.X >= b.Min.X &&
        a.Min.Y <= b.Max.Y && a.Max.Y >= b.Min.Y &&
        a.Min.Z <= b.Max.Z && a.Max.Z >= b.Min.Z;

    private static bool IsPointInFrontOfNearPlane(RhinoViewport viewport, Point3d pt)
    {
        if (!pt.IsValid)
            return false;
        if (!viewport.IsPerspectiveProjection)
            return true;

        Vector3d camDir = viewport.CameraDirection;
        if (!camDir.Unitize())
            return true;

        Point3d camLoc = viewport.CameraLocation;
        return camLoc.IsValid && Vector3d.Multiply(pt - camLoc, camDir) > 1e-3;
    }

    private static void Draw2dSquare(DisplayPipeline display, int cx, int cy, int r, Color color, float thickness)
    {
        var tl = new System.Drawing.Point(cx - r, cy - r);
        var tr = new System.Drawing.Point(cx + r, cy - r);
        var br = new System.Drawing.Point(cx + r, cy + r);
        var bl = new System.Drawing.Point(cx - r, cy + r);
        display.Draw2dLine(tl, tr, color, thickness);
        display.Draw2dLine(tr, br, color, thickness);
        display.Draw2dLine(br, bl, color, thickness);
        display.Draw2dLine(bl, tl, color, thickness);
    }

    [DllImport("user32.dll")]
    private static extern short GetAsyncKeyState(int vKey);
}
