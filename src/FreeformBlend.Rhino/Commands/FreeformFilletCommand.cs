using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Creates an Alias 2026-style Surface Fillet between two picked surface/face sets:
/// - Two-step face picking: Set 1 (Pink highlight) then Set 2 (Yellow highlight) with <c>SubObjectSelect</c>
/// - Command-line toggle <c>AutoChainG1</c> (default On) to chain G1-tangent-continuous adjacent faces
/// - Auto-detects initial quadrant normals pointing toward the opposite set and launches <see cref="FilletEditSession"/>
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

        using var pickConduit = new FilletPickPreviewConduit { Enabled = true };
        try
        {
            if (!TryPickFaceSet(
                    doc,
                    prompt: "Select first surface set (Pink) for Surface Fillet",
                    excludedFaces: null,
                    pickConduit: pickConduit,
                    isSide1: true,
                    out var side1Faces))
            {
                return Result.Cancel;
            }

            var excludedSet1 = new HashSet<FilletFaceRef>(side1Faces);
            if (!TryPickFaceSet(
                    doc,
                    prompt: "Select second surface set (Yellow) for Surface Fillet",
                    excludedFaces: excludedSet1,
                    pickConduit: pickConduit,
                    isSide1: false,
                    out var side2Faces))
            {
                return Result.Cancel;
            }

            pickConduit.Enabled = false;
            doc.Views.Redraw();

            var (flip1, flip2) = FilletSurfaceSetResolver.DetectInitialQuadrantFlips(doc, side1Faces, side2Faces);

            var definition = new FilletDefinition
            {
                Side1Faces = side1Faces,
                Side2Faces = side2Faces,
                Parameters = new FilletParameters
                {
                    FlipSide1Normal = flip1,
                    FlipSide2Normal = flip2
                }
            };

            FreeformBlendPlugin.Instance?.ApplyFilletUserPreferences(definition);

            // Preserve auto-detected initial quadrant flips after applying saved preferences.
            definition.Parameters = definition.Parameters with
            {
                FlipSide1Normal = flip1,
                FlipSide2Normal = flip2
            };

            FilletEditSession.Start(doc, definition);
            return Result.Success;
        }
        finally
        {
            pickConduit.Enabled = false;
            doc.Views.Redraw();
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
    /// Lightweight temporary DisplayConduit showing Pink (Set 1) and Yellow (Set 2) highlights during picking.
    /// </summary>
    private sealed class FilletPickPreviewConduit : DisplayConduit, IDisposable
    {
        private readonly List<Curve> _side1Curves = new();
        private readonly List<Curve> _side2Curves = new();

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

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            BoundingBox bbox = BoundingBox.Empty;
            foreach (var c in _side1Curves) bbox.Union(c.GetBoundingBox(false));
            foreach (var c in _side2Curves) bbox.Union(c.GetBoundingBox(false));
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

        public void Dispose()
        {
            Enabled = false;
            foreach (var c in _side1Curves) c.Dispose();
            foreach (var c in _side2Curves) c.Dispose();
            _side1Curves.Clear();
            _side2Curves.Clear();
        }
    }
}
