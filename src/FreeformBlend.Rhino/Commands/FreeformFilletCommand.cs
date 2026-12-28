using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Creates an Alias 2026-style Surface Fillet between two picked surface/face sets:
/// - Step 1: Pick Set 1 (Pink highlight) with <c>SubObjectSelect</c> &amp; optional <c>AutoChainG1</c>
/// - Step 2: Pick Set 2 (Yellow highlight) with <c>SubObjectSelect</c> &amp; optional <c>AutoChainG1</c>
/// - Step 3: Confirm quadrant directions via interactive Pink &amp; Yellow 3D arrows (click arrow/surface or options to flip, Enter/Right-Click to confirm)
/// - Step 4: Launch <see cref="FilletEditSession"/> with live parameter control panel and 3D fillet preview
/// </summary>
public sealed class FreeformFilletCommand : Command
{
    public static FreeformFilletCommand? Instance { get; private set; }

    private bool _autoChainG1 = true;

    public FreeformFilletCommand()
    {
        Instance = this;
        FilletHistoryHandler.FilletCommandInstance = this;
    }

    public override string EnglishName => "FreeformFillet";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        FilletHistoryHandler.TryReplayFilletHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        // Cancel any active modeless session so temporary preview objects are not pickable.
        ActiveSessionManager.CancelActiveSession();

        var draftDef = new FilletDefinition();
        FreeformBlendPlugin.Instance?.ApplyFilletUserPreferences(draftDef);

        var dialog = new FreeformFilletDialog(draftDef, isEditMode: false);
        dialog.SetPreSelectionMode(true, "Step 1/3: Select Set 1 (Pink) surface(s)");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(FilletDefinition updated) => draftDef = updated;
        void OnSliderDragging(FilletDefinition updated) => draftDef = updated;
        void OnReset()
        {
            draftDef = new FilletDefinition();
            dialog.SyncFromDefinition(draftDef);
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.SliderDragging -= OnSliderDragging;
            dialog.ResetRequested -= OnReset;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.SliderDragging += OnSliderDragging;
        dialog.ResetRequested += OnReset;
        dialog.CancelRequested += OnCancel;

        using var pickConduit = new FilletPickPreviewConduit { Enabled = true };
        try
        {
            if (!TryPickFaceSet(
                    doc,
                    prompt: "Select first surface set (Pink) for Surface Fillet",
                    excludedFaces: null,
                    pickConduit: pickConduit,
                    isSide1: true,
                    out var side1Faces)
                || host.CancelledByDialog)
            {
                return Result.Cancel;
            }

            dialog.SetPreSelectionPrompt("Step 2/3: Select Set 2 (Yellow) surface(s)");

            var excludedSet1 = new HashSet<FilletFaceRef>(side1Faces);
            if (!TryPickFaceSet(
                    doc,
                    prompt: "Select second surface set (Yellow) for Surface Fillet",
                    excludedFaces: excludedSet1,
                    pickConduit: pickConduit,
                    isSide1: false,
                    out var side2Faces)
                || host.CancelledByDialog)
            {
                return Result.Cancel;
            }

            dialog.SetPreSelectionPrompt("Step 3/3: Click Pink/Yellow arrows to flip, Enter to preview");

            // Step 3 (Alias workflow): Confirm Pink / Yellow fillet direction arrows BEFORE computing preview.
            var (initialFlip1, initialFlip2) = FilletSurfaceSetResolver.DetectInitialQuadrantFlips(doc, side1Faces, side2Faces);
            if (!TryConfirmFilletDirections(
                    doc,
                    side1Faces,
                    side2Faces,
                    pickConduit,
                    initialFlip1,
                    initialFlip2,
                    out bool confirmedFlip1,
                    out bool confirmedFlip2)
                || host.CancelledByDialog)
            {
                return Result.Cancel;
            }

            pickConduit.Enabled = false;
            doc.Views.Redraw();

            var definition = dialog.GetCurrentDefinitionSnapshot();
            definition.Side1Faces = side1Faces;
            definition.Side2Faces = side2Faces;
            definition.Parameters = definition.Parameters with
            {
                FlipSide1Normal = confirmedFlip1,
                FlipSide2Normal = confirmedFlip2
            };

            DetachHandlers();
            host.MarkHandedOff();
            FilletEditSession.Start(doc, definition, existingDialog: dialog);
            return Result.Success;
        }
        finally
        {
            DetachHandlers();
            pickConduit.Enabled = false;
            doc.Views.Redraw();
        }
    }

    private static bool TryConfirmFilletDirections(
        RhinoDoc doc,
        IReadOnlyList<FilletFaceRef> side1Faces,
        IReadOnlyList<FilletFaceRef> side2Faces,
        FilletPickPreviewConduit pickConduit,
        bool initialFlip1,
        bool initialFlip2,
        out bool flip1,
        out bool flip2)
    {
        flip1 = initialFlip1;
        flip2 = initialFlip2;

        if (!FilletSurfaceSetResolver.TryComputeDirectionArrowAnchors(
                doc, side1Faces, side2Faces,
                flipSide1: false, flipSide2: false,
                out Point3d origin1, out Vector3d baseDir1,
                out Point3d origin2, out Vector3d baseDir2,
                out double arrowWorldHint))
        {
            return true;
        }

        var side1Meshes = BuildFaceHitMeshes(doc, side1Faces);
        var side2Meshes = BuildFaceHitMeshes(doc, side2Faces);

        try
        {
            pickConduit.ShowDirectionArrows = true;
            pickConduit.Side1ArrowOrigin = origin1;
            pickConduit.Side2ArrowOrigin = origin2;
            pickConduit.ArrowWorldHint = arrowWorldHint;

            while (true)
            {
                pickConduit.Side1ArrowDir = flip1 ? -baseDir1 : baseDir1;
                pickConduit.Side2ArrowDir = flip2 ? -baseDir2 : baseDir2;
                pickConduit.HoveredArrowSide = 0;
                doc.Views.Redraw();

                using var gp = new DirectionConfirmGetPoint(pickConduit);
                gp.SetCommandPrompt("Confirm fillet directions — click Pink/Yellow arrow or surface to flip (Enter/Right-Click to preview)");
                gp.AcceptNothing(true);
                gp.PermitObjectSnap(false);
                gp.PermitOrthoSnap(false);
                gp.PermitElevatorMode(0);

                int optFlip1 = gp.AddOption("FlipSide1");
                int optFlip2 = gp.AddOption("FlipSide2");
                int optFlipBoth = gp.AddOption("FlipBoth");

                GetResult res = gp.Get();
                if (res == GetResult.Nothing)
                    return true;

                if (res == GetResult.Option)
                {
                    int idx = gp.OptionIndex();
                    if (idx == optFlip1)
                    {
                        flip1 = !flip1;
                    }
                    else if (idx == optFlip2)
                    {
                        flip2 = !flip2;
                    }
                    else if (idx == optFlipBoth)
                    {
                        flip1 = !flip1;
                        flip2 = !flip2;
                    }
                    continue;
                }

                if (res == GetResult.Point)
                {
                    int clickedSide = ResolveClickedSide(
                        gp.LastClickViewport ?? doc.Views.ActiveView?.ActiveViewport,
                        gp.LastClickScreenPoint,
                        pickConduit,
                        side1Meshes,
                        side2Meshes);

                    if (clickedSide == 1)
                        flip1 = !flip1;
                    else if (clickedSide == 2)
                        flip2 = !flip2;
                    continue;
                }

                return false;
            }
        }
        finally
        {
            pickConduit.ShowDirectionArrows = false;
            pickConduit.HoveredArrowSide = 0;
            foreach (var m in side1Meshes) m.Dispose();
            foreach (var m in side2Meshes) m.Dispose();
        }
    }

    private static int ResolveClickedSide(
        RhinoViewport? vp,
        System.Drawing.Point screenPt,
        FilletPickPreviewConduit conduit,
        List<Mesh> side1Meshes,
        List<Mesh> side2Meshes)
    {
        if (vp is null)
            return 0;

        // 1. Prioritize direct clicks on the 3D Pink or Yellow direction arrow.
        int arrowHit = conduit.HitTestDirectionArrows(vp, screenPt.X, screenPt.Y, hitRadiusPx: 22.0);
        if (arrowHit != 0)
            return arrowHit;

        // 2. Fallback: ray-cast against Set 1 (Pink) and Set 2 (Yellow) face meshes so clicking a face flips its arrow.
        if (!vp.GetFrustumLine(screenPt.X, screenPt.Y, out Line frustumLine))
            return 0;

        Vector3d rayDir = frustumLine.Direction;
        if (!rayDir.Unitize())
            return 0;

        var ray = new Ray3d(frustumLine.From, rayDir);
        double bestT = double.MaxValue;
        int bestSide = 0;

        foreach (var mesh in side1Meshes)
        {
            double t = Intersection.MeshRay(mesh, ray);
            if (t >= 0.0 && t < bestT)
            {
                bestT = t;
                bestSide = 1;
            }
        }

        foreach (var mesh in side2Meshes)
        {
            double t = Intersection.MeshRay(mesh, ray);
            if (t >= 0.0 && t < bestT)
            {
                bestT = t;
                bestSide = 2;
            }
        }

        return bestSide;
    }

    private static List<Mesh> BuildFaceHitMeshes(RhinoDoc doc, IReadOnlyList<FilletFaceRef> faces)
    {
        var meshes = new List<Mesh>(faces.Count);
        foreach (var fRef in faces)
        {
            var obj = doc.Objects.FindId(fRef.ObjectId);
            Brep? brep = obj?.Geometry as Brep;
            bool owns = false;
            if (brep is null && obj?.Geometry is Extrusion ext)
            {
                brep = ext.ToBrep();
                owns = brep is not null;
            }

            try
            {
                if (brep is null || fRef.FaceIndex < 0 || fRef.FaceIndex >= brep.Faces.Count)
                    continue;

                using Brep? faceBrep = brep.Faces[fRef.FaceIndex].DuplicateFace(false);
                if (faceBrep is null)
                    continue;

                Mesh[]? faceMeshes = Mesh.CreateFromBrep(faceBrep, MeshingParameters.FastRenderMesh);
                if (faceMeshes is null)
                    continue;

                foreach (var m in faceMeshes)
                {
                    if (m is not null && m.IsValid && m.Faces.Count > 0)
                        meshes.Add(m);
                    else
                        m?.Dispose();
                }
            }
            finally
            {
                if (owns)
                    brep?.Dispose();
            }
        }

        return meshes;
    }

    private sealed class DirectionConfirmGetPoint : GetPoint
    {
        private readonly FilletPickPreviewConduit _conduit;

        public RhinoViewport? LastClickViewport { get; private set; }
        public System.Drawing.Point LastClickScreenPoint { get; private set; }

        public DirectionConfirmGetPoint(FilletPickPreviewConduit conduit)
        {
            _conduit = conduit;
        }

        protected override void OnMouseDown(GetPointMouseEventArgs e)
        {
            base.OnMouseDown(e);
            LastClickViewport = e.Viewport;
            LastClickScreenPoint = e.WindowPoint;
        }

        protected override void OnMouseMove(GetPointMouseEventArgs e)
        {
            base.OnMouseMove(e);
            LastClickViewport = e.Viewport;
            LastClickScreenPoint = e.WindowPoint;

            int hovered = e.Viewport is not null
                ? _conduit.HitTestDirectionArrows(e.Viewport, e.WindowPoint.X, e.WindowPoint.Y, hitRadiusPx: 22.0)
                : 0;
            if (hovered != _conduit.HoveredArrowSide)
            {
                _conduit.HoveredArrowSide = hovered;
                e.Viewport?.ParentView?.Redraw();
            }
        }
    }

    private bool TryPickFaceSet(
        RhinoDoc doc,
        string prompt,
        HashSet<FilletFaceRef>? excludedFaces,
        FilletPickPreviewConduit pickConduit,
        bool isSide1,
        out List<FilletFaceRef> result)
    {
        result = new List<FilletFaceRef>();
        var picked = new HashSet<FilletFaceRef>();

        while (true)
        {
            using var go = new GetObject();
            go.SetCommandPrompt(picked.Count == 0
                ? prompt
                : $"{prompt} ({picked.Count} face(s) selected — Enter to continue)");
            go.GeometryFilter = ObjectType.Surface;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            go.AcceptNothing(picked.Count > 0);

            var chainOpt = new OptionToggle(_autoChainG1, "Off", "On");
            int chainIdx = go.AddOptionToggle("AutoChainG1", ref chainOpt);

            go.SetCustomGeometryFilter((rhObj, geom, ci) =>
            {
                if (!TryResolvePickedFaceRef(rhObj, geom, ci, out var fRef))
                    return false;
                if (excludedFaces is not null && excludedFaces.Contains(fRef))
                    return false;
                return !picked.Contains(fRef);
            });

            var res = go.GetMultiple(1, 0);
            if (res == GetResult.Option)
            {
                if (go.OptionIndex() == chainIdx)
                    _autoChainG1 = chainOpt.CurrentValue;
                continue;
            }

            if (res == GetResult.Nothing)
            {
                if (picked.Count > 0)
                    break;
                return false;
            }

            if (res != GetResult.Object)
                return false;

            for (int i = 0; i < go.ObjectCount; i++)
            {
                var objRef = go.Object(i);
                var rhObj = objRef.Object();
                if (rhObj is null)
                    continue;

                if (!TryResolvePickedFaceRef(rhObj, objRef.Geometry(), objRef.GeometryComponentIndex, out var seedRef))
                    continue;

                if (excludedFaces is not null && excludedFaces.Contains(seedRef))
                    continue;

                if (_autoChainG1)
                {
                    var chained = FilletSurfaceSetResolver.CollectG1AdjacentFaces(doc, seedRef);
                    foreach (var f in chained)
                    {
                        if (excludedFaces is not null && excludedFaces.Contains(f))
                            continue;
                        if (picked.Add(f))
                            result.Add(f);
                    }
                }
                else if (picked.Add(seedRef))
                {
                    result.Add(seedRef);
                }
            }

            pickConduit.SetHighlightedFaces(doc, result, isSide1);
            doc.Objects.UnselectAll();
            doc.Views.Redraw();

            // When picking with AutoChainG1 or multi-select finished via Enter, proceed immediately.
            if (result.Count > 0)
                break;
        }

        return result.Count > 0;
    }

    private static bool TryResolvePickedFaceRef(
        RhinoObject? rhObj,
        GeometryBase? geom,
        ComponentIndex ci,
        out FilletFaceRef faceRef)
    {
        faceRef = default;
        if (rhObj is null || rhObj.Id == Guid.Empty)
            return false;

        if (ci.ComponentIndexType == ComponentIndexType.BrepFace && ci.Index >= 0)
        {
            faceRef = new FilletFaceRef(rhObj.Id, ci.Index);
            return true;
        }

        if (geom is BrepFace bf && bf.FaceIndex >= 0)
        {
            faceRef = new FilletFaceRef(rhObj.Id, bf.FaceIndex);
            return true;
        }

        if (rhObj.Geometry is Brep b && b.Faces.Count == 1)
        {
            faceRef = new FilletFaceRef(rhObj.Id, 0);
            return true;
        }

        if (rhObj.Geometry is Extrusion ext)
        {
            using var temp = ext.ToBrep();
            if (temp is { Faces.Count: > 0 })
            {
                faceRef = new FilletFaceRef(rhObj.Id, 0);
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// Lightweight temporary DisplayConduit showing Pink (Set 1) and Yellow (Set 2) highlights during picking,
    /// plus Alias-style 3D direction arrows during the pre-solve direction confirmation step.
    /// </summary>
    private sealed class FilletPickPreviewConduit : DisplayConduit, IDisposable
    {
        private const double ArrowTargetPixels = 56.0;

        private readonly List<Curve> _side1Curves = new();
        private readonly List<Curve> _side2Curves = new();

        public bool ShowDirectionArrows { get; set; }
        public Point3d Side1ArrowOrigin { get; set; } = Point3d.Unset;
        public Vector3d Side1ArrowDir { get; set; } = Vector3d.Unset;
        public Point3d Side2ArrowOrigin { get; set; } = Point3d.Unset;
        public Vector3d Side2ArrowDir { get; set; } = Vector3d.Unset;
        public double ArrowWorldHint { get; set; } = 4.0;
        public int HoveredArrowSide { get; set; }

        public void SetHighlightedFaces(RhinoDoc doc, IReadOnlyList<FilletFaceRef> faces, bool isSide1)
        {
            var target = isSide1 ? _side1Curves : _side2Curves;
            foreach (var c in target)
                c.Dispose();
            target.Clear();

            foreach (var fRef in faces)
            {
                var obj = doc.Objects.FindId(fRef.ObjectId);
                Brep? brep = obj?.Geometry as Brep;
                bool owns = false;
                if (brep is null && obj?.Geometry is Extrusion ext)
                {
                    brep = ext.ToBrep();
                    owns = brep is not null;
                }

                try
                {
                    if (brep is null || fRef.FaceIndex < 0 || fRef.FaceIndex >= brep.Faces.Count)
                        continue;

                    BrepFace face = brep.Faces[fRef.FaceIndex];
                    foreach (int edgeIdx in face.AdjacentEdges())
                    {
                        if (edgeIdx < 0 || edgeIdx >= brep.Edges.Count)
                            continue;
                        Curve? dup = brep.Edges[edgeIdx].DuplicateCurve();
                        if (dup is not null && dup.IsValid)
                            target.Add(dup);
                        else
                            dup?.Dispose();
                    }
                }
                finally
                {
                    if (owns)
                        brep?.Dispose();
                }
            }
        }

        public int HitTestDirectionArrows(RhinoViewport vp, double screenX, double screenY, double hitRadiusPx)
        {
            if (!ShowDirectionArrows)
                return 0;

            double bestDist = hitRadiusPx;
            int hitSide = 0;

            if (TryGetArrowSegment(vp, Side1ArrowOrigin, Side1ArrowDir, out Point3d a1, out Point3d b1) &&
                MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, a1, b1, bestDist, out double d1))
            {
                bestDist = d1;
                hitSide = 1;
            }

            if (TryGetArrowSegment(vp, Side2ArrowOrigin, Side2ArrowDir, out Point3d a2, out Point3d b2) &&
                MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, a2, b2, bestDist, out double d2))
            {
                hitSide = 2;
            }

            return hitSide;
        }

        private bool TryGetArrowSegment(RhinoViewport vp, Point3d origin, Vector3d dir, out Point3d start, out Point3d tip)
        {
            start = origin;
            tip = Point3d.Unset;
            if (!origin.IsValid || !dir.IsValid || !dir.Unitize())
                return false;

            double len = FilletDisplayConduit.ComputeHandleWorldLength(vp, origin, ArrowWorldHint, ArrowTargetPixels);
            tip = origin + dir * len;
            return tip.IsValid;
        }

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            BoundingBox bbox = BoundingBox.Empty;
            foreach (var c in _side1Curves) bbox.Union(c.GetBoundingBox(false));
            foreach (var c in _side2Curves) bbox.Union(c.GetBoundingBox(false));

            if (ShowDirectionArrows)
            {
                double pad = System.Math.Max(ArrowWorldHint * 1.5, 2.0);
                if (Side1ArrowOrigin.IsValid && Side1ArrowDir.IsValid)
                {
                    bbox.Union(Side1ArrowOrigin);
                    bbox.Union(Side1ArrowOrigin + Side1ArrowDir * pad);
                }
                if (Side2ArrowOrigin.IsValid && Side2ArrowDir.IsValid)
                {
                    bbox.Union(Side2ArrowOrigin);
                    bbox.Union(Side2ArrowOrigin + Side2ArrowDir * pad);
                }
            }

            if (bbox.IsValid)
                e.IncludeBoundingBox(bbox);
        }

        protected override void PostDrawObjects(DrawEventArgs e)
        {
            foreach (var c in _side1Curves)
                e.Display.DrawCurve(c, FilletDisplayConduit.Side1PinkColor, 3);
            foreach (var c in _side2Curves)
                e.Display.DrawCurve(c, FilletDisplayConduit.Side2YellowColor, 3);
        }

        protected override void DrawForeground(DrawEventArgs e)
        {
            if (!ShowDirectionArrows)
                return;

            DrawAliasDirectionArrow(
                e.Display,
                e.Viewport,
                Side1ArrowOrigin,
                Side1ArrowDir,
                FilletDisplayConduit.Side1PinkColor,
                isHighlighted: HoveredArrowSide == 1,
                hoverTag: "Flip Side 1 (Pink)");

            DrawAliasDirectionArrow(
                e.Display,
                e.Viewport,
                Side2ArrowOrigin,
                Side2ArrowDir,
                FilletDisplayConduit.Side2YellowColor,
                isHighlighted: HoveredArrowSide == 2,
                hoverTag: "Flip Side 2 (Yellow)");
        }

        private void DrawAliasDirectionArrow(
            DisplayPipeline display,
            RhinoViewport viewport,
            Point3d origin,
            Vector3d dir,
            Color baseColor,
            bool isHighlighted,
            string hoverTag)
        {
            if (!origin.IsValid || !dir.IsValid || !dir.Unitize())
                return;

            double len = FilletDisplayConduit.ComputeHandleWorldLength(viewport, origin, ArrowWorldHint, ArrowTargetPixels);
            Point3d tip = origin + dir * len;
            Color color = isHighlighted ? ConduitPrimitives.HighlightGoldColor : baseColor;
            int thickness = isHighlighted ? 4 : 3;
            double headPx = isHighlighted ? 18.0 : 15.0;

            // Main shaft + crisp arrowhead + base anchor dot.
            display.DrawLine(origin, tip, color, thickness);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, tip))
                display.DrawArrowHead(tip, dir, color, headPx, 0.0);
            if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, origin))
                display.DrawPoint(origin, PointStyle.RoundControlPoint, isHighlighted ? 7 : 5, color);

            // Alias-style base crossbar tick perpendicular to the shaft for clear direction readability.
            Vector3d tickDir = Vector3d.CrossProduct(dir, viewport.CameraDirection);
            if (!tickDir.Unitize())
                tickDir = Vector3d.CrossProduct(dir, Vector3d.ZAxis);
            if (!tickDir.Unitize())
                tickDir = Vector3d.CrossProduct(dir, Vector3d.XAxis);
            if (tickDir.Unitize())
            {
                Point3d tickCenter = origin + dir * (len * 0.20);
                double tickHalf = len * 0.14;
                display.DrawLine(tickCenter - tickDir * tickHalf, tickCenter + tickDir * tickHalf, color, thickness);
            }

            if (isHighlighted)
            {
                Point3d labelPt = tip + dir * (len * 0.22);
                if (ConduitPrimitives.IsPointInFrontOfNearPlane(viewport, labelPt))
                    display.DrawDot(labelPt, hoverTag, ConduitPrimitives.HighlightGoldColor, Color.Black);
            }
        }

        public void Dispose()
        {
            Enabled = false;
            ShowDirectionArrows = false;
            foreach (var c in _side1Curves) c.Dispose();
            foreach (var c in _side2Curves) c.Dispose();
            _side1Curves.Clear();
            _side2Curves.Clear();
        }
    }
}
