using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Extend;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Identifies a specific 3D double-arrow handle on a specific target surface.
/// </summary>
public readonly record struct ExtendHandleHit(int TargetIndex, ExtendActiveHandle Handle)
{
    public static readonly ExtendHandleHit None = new(-1, ExtendActiveHandle.Middle);
    public bool IsValid => TargetIndex >= 0;
}

/// <summary>
/// DisplayConduit for Alias 2026-style Surface Extend (Along Edge):
/// - Hides original target objects via <see cref="HiddenOriginalObjectIds"/> until Go/Commit
/// - Draws selected extended edge(s) in thick bright green
/// - Draws Alias-style double-arrow manipulators (Blue inactive, White active, Gold hovered)
/// - Draws a live numeric distance/percentage label next to the dragged handle
/// - Optionally draws CV control polygons
/// - Draws Green/Yellow seam continuity badges when Inter Continuity Check is active on multi-surface chains
/// </summary>
public sealed class ExtendDisplayConduit : DisplayConduit, IDisposable
{
    public static readonly Color SelectedEdgeGreen = Color.FromArgb(120, 235, 110);
    public static readonly Color ActiveWhiteShaftColor = Color.FromArgb(25, 30, 40);
    public static readonly Color FailYellowColor = Color.FromArgb(240, 200, 35);

    private readonly DisplayMaterial _fallbackPreviewMaterial;
    private readonly Dictionary<int, DisplayMaterial> _materialByArgb = new();
    private bool _disposed;

    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();
    public ExtendSolveOutput? Output { get; set; }
    public ExtendParameters Parameters { get; set; } = ExtendParameters.Default;
    public bool ShowControlPolygon { get; set; }
    public bool HasLiveDocumentObjects { get; set; }
    public ExtendHandleHit HoveredHandle { get; set; } = ExtendHandleHit.None;
    public ExtendHandleHit DraggingHandle { get; set; } = ExtendHandleHit.None;
    public string LiveDragLabel { get; set; } = string.Empty;

    public ExtendDisplayConduit()
    {
        _fallbackPreviewMaterial = new DisplayMaterial(Color.FromArgb(65, 165, 225), transparency: 0.25)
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
        HiddenOriginalObjectIds.Clear();
        _fallbackPreviewMaterial.Dispose();
        foreach (var mat in _materialByArgb.Values)
            mat.Dispose();
        _materialByArgb.Clear();
    }

    private DisplayMaterial GetOrCreateTargetMaterial(Color color)
    {
        if (color.IsEmpty || color.A == 0)
            return _fallbackPreviewMaterial;

        int key = color.ToArgb();
        if (_materialByArgb.TryGetValue(key, out var existing))
            return existing;

        var mat = new DisplayMaterial(color, transparency: 0.0)
        {
            Specular = Color.FromArgb(180, 180, 180),
            Shine = 0.35,
            IsTwoSided = true
        };
        _materialByArgb[key] = mat;
        return mat;
    }

    /// <summary>
    /// Computes the fixed-screen-pixel-size double-arrow segment for a handle, shared between
    /// viewport rendering and <see cref="ExtendMouseCallback"/> hit-testing.
    /// </summary>
    public static bool TryGetHandleSegment(
        RhinoViewport viewport,
        ExtendTargetHandleSet set,
        ExtendActiveHandle handle,
        out Point3d segA,
        out Point3d segB,
        out ExtendHandleFrame frame,
        out double halfLen)
    {
        segA = Point3d.Unset;
        segB = Point3d.Unset;
        halfLen = 0.0;
        frame = set.GetHandle(handle);
        if (!frame.IsValid)
            return false;

        Vector3d axis = frame.OutwardAxis;
        if (!axis.Unitize())
            return false;

        double refLen = System.Math.Max(set.EdgeLength, 1e-3);
        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, frame.Origin, refLen);
        double halfPx = handle == ExtendActiveHandle.Middle ? 22.0 : 18.0;
        halfLen = System.Math.Max(halfPx * worldPerPx, 1e-4);

        segA = frame.Origin - axis * halfLen;
        segB = frame.Origin + axis * halfLen;
        return segA.IsValid && segB.IsValid;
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

    protected override void PreDrawObject(DrawObjectEventArgs e)
    {
        try
        {
            base.PreDrawObject(e);
            if (e.RhinoObject is not null && HiddenOriginalObjectIds.Contains(e.RhinoObject.Id))
                e.DrawObject = false;
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.PreDrawObject callback.
        }
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        try
        {
            base.CalculateBoundingBox(e);
            if (Output is not { Success: true })
                return;

            BoundingBox bbox = BoundingBox.Empty;
            for (int i = 0; i < Output.Targets.Count; i++)
            {
                var item = Output.Targets[i];
                if (item.PreviewBrep is not null)
                    bbox.Union(item.PreviewBrep.GetBoundingBox(false));
                else if (item.PreviewMesh is not null)
                    bbox.Union(item.PreviewMesh.GetBoundingBox(false));
                if (item.ExtendedEdgeCurve is not null)
                    bbox.Union(item.ExtendedEdgeCurve.GetBoundingBox(false));
                if (ShowControlPolygon)
                    ConduitPrimitives.UnionControlPoints(ref bbox, item.CoreResult.Surface);

                UnionHandleFrame(ref bbox, item.Handles.Middle, item.Handles.EdgeLength);
                if (item.Handles.HasOuterCornerHandles)
                {
                    UnionHandleFrame(ref bbox, item.Handles.Start, item.Handles.EdgeLength);
                    UnionHandleFrame(ref bbox, item.Handles.End, item.Handles.EdgeLength);
                }
            }

            if (bbox.IsValid)
                e.IncludeBoundingBox(bbox);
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
            if (HasLiveDocumentObjects || Output is not { Success: true })
                return;

            for (int i = 0; i < Output.Targets.Count; i++)
            {
                var item = Output.Targets[i];
                if (item.PreviewMesh is not null)
                {
                    var mat = GetOrCreateTargetMaterial(item.Target.DisplayColor);
                    e.Display.DrawMeshShaded(item.PreviewMesh, mat);
                    continue;
                }

                var brep = item.PreviewBrep;
                if (brep is null)
                    continue;

                e.Display.DrawBrepShaded(brep, _fallbackPreviewMaterial);
                e.Display.DrawBrepWires(brep, Color.FromArgb(20, 120, 200), 1);
            }
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.PostDrawObjects callback.
        }
    }

    protected override void DrawOverlay(DrawEventArgs e)
    {
        try
        {
            base.DrawOverlay(e);
            if (Output is not { Success: true })
                return;

            DrawOverlayCore(e);
        }
        catch
        {
            // Never throw out of Rhino's native DisplayConduit.DrawOverlay callback.
        }
    }

    private void DrawOverlayCore(DrawEventArgs e)
    {
        var output = Output!;

        // 1. Optional CV control polygons
        if (ShowControlPolygon)
        {
            for (int i = 0; i < output.Targets.Count; i++)
            {
                var surf = output.Targets[i].CoreResult.Surface;
                if (surf is not null)
                {
                    ConduitPrimitives.DrawControlHull(
                        e.Display,
                        surf,
                        ConduitPrimitives.DefaultHullColor,
                        ConduitPrimitives.DefaultCvColor,
                        lineThickness: 1,
                        cvPixelSize: 4,
                        drawCvs: true);
                }
            }
        }

        // 2. Selected extended edge(s) in thick bright green
        for (int i = 0; i < output.Targets.Count; i++)
        {
            var crv = output.Targets[i].ExtendedEdgeCurve;
            if (crv is not null)
                e.Display.DrawCurve(crv, SelectedEdgeGreen, 4);
        }

        // 3. Alias-style double-arrow manipulators
        for (int i = 0; i < output.Targets.Count; i++)
        {
            var handles = output.Targets[i].Handles;
            DrawSingleHandle(e, i, handles, ExtendActiveHandle.Middle);
            if (handles.HasOuterCornerHandles)
            {
                DrawSingleHandle(e, i, handles, ExtendActiveHandle.Start);
                DrawSingleHandle(e, i, handles, ExtendActiveHandle.End);
            }
        }

        // 4. Inter Continuity seam badges (Green = passed, Yellow = failed)
        if (Parameters.InterContinuityCheck && output.SeamResults.Count > 0)
        {
            DrawSeamContinuityBadges(e, output.SeamResults);
        }
    }

    private void DrawSingleHandle(
        DrawEventArgs e,
        int targetIndex,
        ExtendTargetHandleSet set,
        ExtendActiveHandle handle)
    {
        if (!TryGetHandleSegment(e.Viewport, set, handle, out _, out _, out ExtendHandleFrame frame, out double halfLen))
            return;

        bool isDraggingThis = DraggingHandle.IsValid && DraggingHandle.TargetIndex == targetIndex && DraggingHandle.Handle == handle;
        bool isHoveredThis = !DraggingHandle.IsValid && HoveredHandle.IsValid && HoveredHandle.TargetIndex == targetIndex && HoveredHandle.Handle == handle;
        bool isActive = Parameters.ActiveHandle == handle;

        Color arrowColor;
        Color shaftColor;
        bool highlighted;

        if (isDraggingThis)
        {
            // Active dragging handle stays crisp White with dark shaft.
            arrowColor = Color.White;
            shaftColor = ActiveWhiteShaftColor;
            highlighted = false;
        }
        else if (isHoveredThis)
        {
            arrowColor = ConduitPrimitives.HighlightGoldColor;
            shaftColor = Color.FromArgb(200, 165, 20);
            highlighted = true;
        }
        else if (isActive)
        {
            arrowColor = Color.White;
            shaftColor = ActiveWhiteShaftColor;
            highlighted = false;
        }
        else
        {
            arrowColor = ConduitPrimitives.AliasBlueArrowColor;
            shaftColor = ConduitPrimitives.AliasBlueShaftColor;
            highlighted = false;
        }

        ConduitPrimitives.DrawAliasDoubleArrow(
            e.Display,
            frame.Origin,
            frame.OutwardAxis,
            halfLen,
            highlighted: highlighted,
            arrowColor: arrowColor,
            shaftColor: shaftColor,
            highlightArrowColor: ConduitPrimitives.HighlightGoldColor,
            highlightShaftColor: Color.FromArgb(200, 165, 20),
            centerDotColor: isActive || isDraggingThis ? Color.White : SelectedEdgeGreen,
            drawPositiveArrow: true,
            drawNegativeArrow: true,
            drawCenterDot: true,
            hoverTag: null,
            headPxNormal: isActive || isDraggingThis ? 15.0 : 13.5,
            headPxHighlight: 16.0,
            shaftThicknessNormal: isActive || isDraggingThis ? 3 : 2,
            shaftThicknessHighlight: 3);

        if (isDraggingThis && !string.IsNullOrEmpty(LiveDragLabel))
        {
            Point3d labelPt = frame.Origin + frame.OutwardAxis * (halfLen * 1.65);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(e.Viewport, labelPt))
                e.Display.DrawDot(labelPt, LiveDragLabel, Color.FromArgb(30, 34, 42), Color.White);
        }
    }

    private static void DrawSeamContinuityBadges(
        DrawEventArgs e,
        IReadOnlyList<ExtendSeamContinuityResult> seams)
    {
        for (int i = 0; i < seams.Count; i++)
        {
            var seam = seams[i];
            Point3d mid = new(seam.SeamMidpoint.X, seam.SeamMidpoint.Y, seam.SeamMidpoint.Z);
            if (!mid.IsValid)
                continue;

            bool passed = seam.PassedOverall;
            string label = seam.PassedG2
                ? "G2"
                : (seam.PassedG1 ? "G1" : (seam.PassedG0 ? "G0" : "Gap"));

            Color badgeColor = passed ? ConduitPrimitives.PassGreenColor : FailYellowColor;

            bool drawn = ConduitPrimitives.DrawContinuityPillTag(
                e.Display,
                mid,
                screenOffsetX: 0f,
                screenOffsetY: -22f,
                labelText: label,
                accentColor: badgeColor,
                passed: passed,
                highlighted: false,
                out RectangleF hitRect,
                minWidth: 52f,
                height: 20f);

            // Override failed pill border & status bar with Alias Yellow (240, 200, 35) instead of Red.
            if (drawn && !passed)
            {
                Rectangle intRect = Rectangle.Round(hitRect);
                e.Display.Draw2dRectangle(intRect, FailYellowColor, 2, Color.Transparent);
                int barX = intRect.Right - 6;
                e.Display.Draw2dLine(
                    new System.Drawing.Point(barX, intRect.Top + 4),
                    new System.Drawing.Point(barX, intRect.Bottom - 4),
                    FailYellowColor,
                    3.0f);
            }
        }
    }

    private static void UnionHandleFrame(ref BoundingBox bbox, ExtendHandleFrame frame, double edgeLen)
    {
        if (!frame.IsValid)
            return;
        double pad = System.Math.Max(edgeLen * 0.1, 0.25);
        bbox.Union(frame.Origin + frame.OutwardAxis * pad);
        bbox.Union(frame.Origin - frame.OutwardAxis * pad);
    }
}
