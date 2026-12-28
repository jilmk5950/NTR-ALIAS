using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Draft;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Interactive 3D handle categories rendered by <see cref="DraftDisplayConduit"/>
/// and hit-tested by <see cref="DraftMouseCallback"/>.
/// </summary>
public enum DraftHandleKind
{
    None = 0,
    FlipArrow = 1,
    LengthTip = 2,
    AngleDot = 3,
    CrownArrow = 4
}

/// <summary>
/// DisplayConduit for Alias 2026-style Multi-Surface Draft:
/// - Highlights input chain curves
/// - Renders orange control polygon (235, 145, 35) + warm yellow square CVs (255, 220, 90)
/// - Renders primary 3D manipulator at Anchor.Origin: Length tip arrow, Angle mid-shaft dot,
///   screen-proportional 46px ○──▶ Flip arrow, and Draft Pull Direction vector arrow
/// - Numeric labels (L=..., A=...°) shown ONLY on hover or active drag
/// - Hides all sibling original surfaces during FreeformDraftEdit via HiddenOriginalObjectIds
/// </summary>
public sealed class DraftDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly Color ChainHighlightColor = Color.FromArgb(40, 185, 255);
    private static readonly Color HullOrangeColor = Color.FromArgb(235, 145, 35);
    private static readonly Color CvYellowColor = Color.FromArgb(255, 220, 90);
    private static readonly Color LengthArrowColor = Color.FromArgb(30, 140, 255);
    private static readonly Color AngleDotColor = Color.FromArgb(255, 175, 40);
    private static readonly Color FlipArrowColor = Color.FromArgb(45, 210, 125);
    private static readonly Color PullVectorColor = Color.FromArgb(190, 95, 255);
    private static readonly Color CrownArrowColor = Color.FromArgb(220, 75, 200);

    private readonly DisplayMaterial _previewMaterial;
    private bool _disposed;

    public DraftDefinition? Definition { get; set; }
    public RhinoDraftOutput? Output { get; set; }
    public IReadOnlyList<Curve>? InputChainCurves { get; set; }
    public bool HasLiveDocumentObjects { get; set; }
    public bool IsDraggingWireframe { get; set; }
    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();

    public DraftHandleKind HoveredHandle { get; set; } = DraftHandleKind.None;
    public DraftHandleKind ActiveHandle { get; set; } = DraftHandleKind.None;

    public DraftDisplayConduit()
    {
        _previewMaterial = new DisplayMaterial(Color.FromArgb(72, 168, 228), transparency: 0.22)
        {
            Specular = Color.White,
            Shine = 0.6,
            IsTwoSided = true
        };
    }

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        Enabled = false;
        _previewMaterial.Dispose();
    }

    /// <summary>
    /// Computes the world-space geometry of the primary 3D manipulator (Length shaft/tip, Angle dot,
    /// Flip arrow, Pull vector) shared by both drawing and mouse hit-testing.
    /// </summary>
    public bool TryGetManipulatorGeometry(
        RhinoViewport viewport,
        out Point3d origin,
        out Vector3d flangeDir,
        out Point3d lengthTip,
        out Point3d angleDot,
        out Point3d flipBase,
        out Point3d flipTip,
        out Vector3d flipDir)
    {
        origin = Point3d.Unset;
        flangeDir = Vector3d.Unset;
        lengthTip = Point3d.Unset;
        angleDot = Point3d.Unset;
        flipBase = Point3d.Unset;
        flipTip = Point3d.Unset;
        flipDir = Vector3d.Unset;

        if (Definition is not { } def || Output is not { } output)
            return false;

        var anchor = output.Anchor;
        if (!anchor.Origin.IsValid)
            return false;

        origin = anchor.Origin;
        var p = def.Parameters;
        double len = p.EffectiveLength;

        // Compute primary flange direction at the anchor matching the solved first patch if available.
        flangeDir = ComputeAnchorFlangeDirection(output, p);
        if (!flangeDir.IsValid || !flangeDir.Unitize())
            flangeDir = Vector3d.ZAxis;

        lengthTip = origin + flangeDir * len;
        angleDot = origin + flangeDir * (len * 0.52);

        // Screen-proportional 46px ○──▶ Flip arrow offset slightly from origin along flangeDir.
        double flipLen = ComputeWorldLengthForPixels(viewport, origin, System.Math.Max(len * 0.35, 1.0), 46.0);
        Vector3d sideOffset = anchor.Cross.IsValid && anchor.Cross.Length > 1e-6
            ? anchor.Cross
            : Vector3d.CrossProduct(flangeDir, anchor.Tangent);
        if (!sideOffset.Unitize())
            sideOffset = Vector3d.XAxis;

        flipDir = flangeDir;
        flipBase = origin - sideOffset * (flipLen * 0.38);
        flipTip = flipBase + flipDir * flipLen;
        return true;
    }

    /// <summary>
    /// Computes the curved bidirectional rotation-arc polyline for the Angle manipulator in the tilt plane
    /// spanned by (flangeDir, tiltAxis), shared by rendering and mouse hit-testing.
    /// </summary>
    public bool TryGetAngleArcPoints(
        RhinoViewport viewport,
        out Point3d[] arcPoints,
        out Point3d arcMid,
        out Vector3d tiltAxis,
        out Point3d arcCenter,
        out Vector3d arcFlangeDir)
    {
        arcPoints = Array.Empty<Point3d>();
        arcMid = Point3d.Unset;
        tiltAxis = Vector3d.Unset;
        arcCenter = Point3d.Unset;
        arcFlangeDir = Vector3d.Unset;

        if (!TryGetManipulatorGeometry(
                viewport,
                out Point3d origin,
                out Vector3d flangeDir,
                out _,
                out _,
                out _,
                out _,
                out _) ||
            Output is not { } output ||
            Definition is not { } def)
        {
            return false;
        }

        Vector3d tangent = output.Anchor.Tangent;
        if (!tangent.IsValid || !tangent.Unitize())
            tangent = Vector3d.XAxis;

        tiltAxis = Vector3d.CrossProduct(flangeDir, tangent);
        if (!tiltAxis.IsValid || !tiltAxis.Unitize())
        {
            tiltAxis = output.Anchor.Cross;
            if (!tiltAxis.IsValid || !tiltAxis.Unitize())
                tiltAxis = Vector3d.YAxis;
        }

        double len = def.Parameters.EffectiveLength;
        double minR = ComputeWorldLengthForPixels(viewport, origin, System.Math.Max(len * 0.4, 1.0), 34.0);
        double maxR = ComputeWorldLengthForPixels(viewport, origin, System.Math.Max(len * 0.6, 1.0), 96.0);
        double radius = System.Math.Clamp(len * 0.52, minR, System.Math.Max(minR, maxR));

        const int sampleCount = 17;
        const double halfSweepRad = 26.0 * System.Math.PI / 180.0;
        arcPoints = new Point3d[sampleCount];
        for (int i = 0; i < sampleCount; i++)
        {
            double frac = (double)i / (sampleCount - 1);
            double phi = -halfSweepRad + frac * (2.0 * halfSweepRad);
            Vector3d radial = flangeDir * System.Math.Cos(phi) + tiltAxis * System.Math.Sin(phi);
            arcPoints[i] = origin + radial * radius;
        }

        arcCenter = origin;
        arcFlangeDir = flangeDir;
        arcMid = arcPoints[sampleCount / 2];
        return true;
    }

    /// <summary>
    /// Computes the viewport geometry of the Crown arch-height arrow anchored at the midpoint of the first patch.
    /// </summary>
    public bool TryGetCrownHandleGeometry(
        RhinoViewport viewport,
        out Point3d crownBase,
        out Point3d crownTip,
        out Vector3d crownDir)
    {
        crownBase = Point3d.Unset;
        crownTip = Point3d.Unset;
        crownDir = Vector3d.Unset;

        if (Definition is not { } def ||
            def.Parameters.CrownMode == FreeformBlend.Core.Models.CrownMode.Off ||
            Output is not { } output ||
            output.CoreResult.Patches.Count == 0)
        {
            return false;
        }

        var surf = output.CoreResult.Patches[0].Surface;
        FreeformBlend.Core.Math.BSplineBasis.EvaluateSurface(
            surf, 0.5, 0.5,
            out var pMid, out var su, out var sv, out _, out _, out _);

        crownBase = new Point3d(pMid.X, pMid.Y, pMid.Z);

        // Align arrow direction with the expected crown bulge normal so dragging outward increases Crown.
        Vector3d t = new Vector3d(su.X, su.Y, su.Z);
        Vector3d d = new Vector3d(sv.X, sv.Y, sv.Z);
        if (!t.Unitize() || !d.Unitize())
            return false;

        crownDir = Vector3d.CrossProduct(t, d);
        if (!crownDir.Unitize())
            return false;

        if (def.Parameters.FlipCrown)
            crownDir.Reverse();

        double worldLen = ComputeWorldLengthForPixels(viewport, crownBase, System.Math.Max(def.Parameters.EffectiveLength * 0.35, 1.0), 42.0);
        crownTip = crownBase + crownDir * worldLen;
        return true;
    }

    private static Vector3d ComputeAnchorFlangeDirection(RhinoDraftOutput output, DraftParameters p)
    {
        // Prefer exact direction from the first solved patch V-isoparm at mid-U so the handle lies on the surface.
        if (output.CoreResult.Patches.Count > 0)
        {
            var srf = output.CoreResult.Patches[0].Surface;
            int uMid = srf.UCount / 2;
            var p0 = srf.ControlPoints[uMid, 0];
            var p1 = srf.ControlPoints[uMid, srf.VCount - 1];
            var v = new Vector3d(p1.X - p0.X, p1.Y - p0.Y, p1.Z - p0.Z);
            if (v.IsValid && v.Unitize())
                return v;
        }

        Vector3d baseDir = p.Type == DraftType.Normal && output.Anchor.Normal.IsValid
            ? output.Anchor.Normal
            : output.ResolvedPullVector;
        if (!baseDir.IsValid || !baseDir.Unitize())
            baseDir = Vector3d.ZAxis;
        return p.FlipDirection ? -baseDir : baseDir;
    }

    public static double ComputeWorldLengthForPixels(
        RhinoViewport viewport,
        Point3d origin,
        double worldHint,
        double targetPixels)
    {
        double wpp = ConduitPrimitives.EstimateWorldUnitsPerPixel(
            viewport,
            origin,
            fallbackReferenceLength: System.Math.Max(worldHint, 1.0));
        double len = wpp * targetPixels;
        if (!double.IsFinite(len) || len <= 1e-6)
            return System.Math.Max(worldHint, 0.5);
        return len;
    }

    protected override void ObjectCulling(CullObjectEventArgs e)
    {
        try
        {
            base.ObjectCulling(e);
            if (e.RhinoObject is not null && HiddenOriginalObjectIds.Contains(e.RhinoObject.Id))
                e.CullObject = true;
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.ObjectCulling callback.
        }
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        try
        {
            base.CalculateBoundingBox(e);
            BoundingBox bbox = BoundingBox.Empty;

            if (InputChainCurves is not null)
            {
                foreach (var c in InputChainCurves)
                {
                    if (c is not null)
                        bbox.Union(c.GetBoundingBox(false));
                }
            }

            if (Output is { } output)
            {
                foreach (var brep in output.Breps)
                {
                    if (brep is not null)
                        bbox.Union(brep.GetBoundingBox(false));
                }

                foreach (var patch in output.CoreResult.Patches)
                    ConduitPrimitives.UnionControlPoints(ref bbox, patch.Surface);

                if (output.Anchor.Origin.IsValid)
                    bbox.Union(output.Anchor.Origin);
            }

            if (bbox.IsValid)
            {
                bbox.Inflate(System.Math.Max(bbox.Diagonal.Length * 0.1, 1.0));
                e.IncludeBoundingBox(bbox);
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.CalculateBoundingBox callback.
        }
    }

    protected override void PostDrawObjects(DrawEventArgs e)
    {
        try
        {
            base.PostDrawObjects(e);

            // 1. Input chain highlight
            if (InputChainCurves is not null)
            {
                foreach (var c in InputChainCurves)
                {
                    if (c is not null)
                        e.Display.DrawCurve(c, ChainHighlightColor, 2);
                }
            }

            if (Output is not { } output || Definition is not { } def)
                return;

            // 2. Preview Breps when live document objects are absent or during wireframe drag
            if (IsDraggingWireframe)
            {
                foreach (var brep in output.Breps)
                {
                    if (brep is not null)
                        e.Display.DrawBrepWires(brep, Color.FromArgb(65, 195, 255), 1);
                }
            }
            else if (!HasLiveDocumentObjects)
            {
                foreach (var brep in output.Breps)
                {
                    if (brep is null) continue;
                    e.Display.DrawBrepShaded(brep, _previewMaterial);
                    e.Display.DrawBrepWires(brep, Color.FromArgb(40, 110, 165), 1);
                }
            }

            // 3. Orange control polygon + warm yellow square CVs
            if (def.ShowControlPolygon)
            {
                foreach (var patch in output.CoreResult.Patches)
                    ConduitPrimitives.DrawControlHull(e.Display, patch.Surface, HullOrangeColor, CvYellowColor);
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.PostDrawObjects callback.
        }
    }

    protected override void DrawForeground(DrawEventArgs e)
    {
        try
        {
            base.DrawForeground(e);
            if (Definition is not { } def || Output is not { } output)
                return;

            var vp = e.Viewport;
            var p = def.Parameters;

            if (!TryGetManipulatorGeometry(
                    vp,
                    out Point3d origin,
                    out Vector3d flangeDir,
                    out Point3d lengthTip,
                    out Point3d angleDot,
                    out Point3d flipBase,
                    out Point3d flipTip,
                    out Vector3d flipDir))
            {
                return;
            }

            // 1. Pull Direction vector arrow in Draft mode
            if (def.ShowPullVector && p.Type == DraftType.Draft && output.ResolvedPullVector.IsValid)
            {
                Vector3d pullDir = output.ResolvedPullVector;
                if (pullDir.Unitize())
                {
                    double pullLen = ComputeWorldLengthForPixels(vp, origin, System.Math.Max(p.EffectiveLength * 0.5, 1.0), 54.0);
                    Point3d pullTip = origin + pullDir * pullLen;
                    e.Display.DrawLine(origin, pullTip, PullVectorColor, 2);
                    if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, pullTip))
                        e.Display.DrawArrowHead(pullTip, pullDir, PullVectorColor, 13.0, 0.0);
                }
            }

            // 2. Primary Length shaft + tip arrow
            bool lenHi = HoveredHandle == DraftHandleKind.LengthTip || ActiveHandle == DraftHandleKind.LengthTip;
            Color lenColor = lenHi ? ConduitPrimitives.HighlightGoldColor : LengthArrowColor;
            e.Display.DrawLine(origin, lengthTip, lenColor, lenHi ? 3 : 2);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, lengthTip))
                e.Display.DrawArrowHead(lengthTip, flangeDir, lenColor, lenHi ? 16.0 : 13.0, 0.0);

            if (lenHi && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, lengthTip))
                e.Display.DrawDot(lengthTip, $"L={p.EffectiveLength:F2}", ConduitPrimitives.HighlightGoldColor, Color.Black);

            // 3. Curved bidirectional rotation-arc arrow handle for Angle
            bool angHi = HoveredHandle == DraftHandleKind.AngleDot || ActiveHandle == DraftHandleKind.AngleDot;
            Color angColor = angHi ? ConduitPrimitives.HighlightGoldColor : AngleDotColor;
            if (TryGetAngleArcPoints(vp, out Point3d[] arcPts, out Point3d arcMid, out _, out _, out _) &&
                arcPts.Length >= 3)
            {
                e.Display.DrawPolyline(arcPts, angColor, angHi ? 3 : 2);

                Vector3d tanStart = arcPts[0] - arcPts[1];
                if (tanStart.Unitize() && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, arcPts[0]))
                    e.Display.DrawArrowHead(arcPts[0], tanStart, angColor, angHi ? 13.0 : 10.5, 0.0);

                Vector3d tanEnd = arcPts[^1] - arcPts[^2];
                if (tanEnd.Unitize() && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, arcPts[^1]))
                    e.Display.DrawArrowHead(arcPts[^1], tanEnd, angColor, angHi ? 13.0 : 10.5, 0.0);

                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, arcMid))
                {
                    e.Display.DrawPoint(arcMid, PointStyle.RoundSimple, angHi ? 6 : 4, angColor);
                    if (angHi)
                        e.Display.DrawDot(arcMid, $"A={p.EffectiveAngleDegrees:F1}°", ConduitPrimitives.HighlightGoldColor, Color.Black);
                }
            }

            // 4. Screen-proportional 46px ○──▶ Flip arrow
            bool flipHi = HoveredHandle == DraftHandleKind.FlipArrow || ActiveHandle == DraftHandleKind.FlipArrow;
            Color flipColor = flipHi ? ConduitPrimitives.HighlightGoldColor : FlipArrowColor;
            e.Display.DrawLine(flipBase, flipTip, flipColor, flipHi ? 3 : 2);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, flipBase))
                e.Display.DrawPoint(flipBase, PointStyle.RoundControlPoint, flipHi ? 7 : 5, flipColor);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, flipTip))
                e.Display.DrawArrowHead(flipTip, flipDir, flipColor, flipHi ? 15.0 : 12.0, 0.0);
            if (flipHi && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, flipTip))
                e.Display.DrawDot(flipTip, "Flip Direction", ConduitPrimitives.HighlightGoldColor, Color.Black);

            // 5. Crown arch-height arrow (only when CrownMode != Off)
            if (TryGetCrownHandleGeometry(vp, out Point3d crownBase, out Point3d crownTip, out Vector3d crownDir))
            {
                bool crHi = HoveredHandle == DraftHandleKind.CrownArrow || ActiveHandle == DraftHandleKind.CrownArrow;
                Color crColor = crHi ? ConduitPrimitives.HighlightGoldColor : CrownArrowColor;
                e.Display.DrawLine(crownBase, crownTip, crColor, crHi ? 3 : 2);
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, crownBase))
                    e.Display.DrawPoint(crownBase, PointStyle.RoundSimple, crHi ? 6 : 4, crColor);
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(vp, crownTip))
                    e.Display.DrawArrowHead(crownTip, crownDir, crColor, crHi ? 15.0 : 12.0, 0.0);
                if (crHi && ConduitPrimitives.IsPointInFrontOfNearPlane(vp, crownTip))
                {
                    string lbl = p.CrownMode == FreeformBlend.Core.Models.CrownMode.Absolute
                        ? $"Crown={p.EffectiveCrown:F2}"
                        : $"Crown={p.EffectiveCrown:F3}";
                    e.Display.DrawDot(crownTip, lbl, ConduitPrimitives.HighlightGoldColor, Color.Black);
                }
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.DrawForeground callback.
        }
    }
}
