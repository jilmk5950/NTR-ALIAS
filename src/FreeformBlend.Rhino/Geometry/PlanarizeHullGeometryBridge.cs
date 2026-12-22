using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Owned Rhino and pure-Core snapshot of a single-face surface participating in Planarize Hull.
/// Supports both untrimmed and trimmed single-face NURBS surfaces.
/// </summary>
public sealed class PlanarizeHullTargetSurfaceInfo : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required bool IsTrimmedFace { get; init; }
    public required Brep SourceBrep { get; init; }
    public required NurbsSurface OriginalNurbs { get; init; }
    public required BSplineSurfaceData OriginalCoreSurface { get; init; }
    public required Color DisplayColor { get; init; }

    public void Dispose()
    {
        SourceBrep.Dispose();
        OriginalNurbs.Dispose();
    }
}

/// <summary>
/// RhinoCommon bridge for Planarize Hull:
/// - Validates and snapshots single-face NURBS surfaces (untrimmed or trimmed; rejects polysurfaces)
/// - Writes planarized Core surfaces back to Rhino Breps while preserving trim loops when possible
/// - Performs screen-space CV hull segment hit-testing for direct viewport hull picking
/// </summary>
public static class PlanarizeHullGeometryBridge
{
    public const double DefaultHullPickPixelTolerance = 11.0;

    /// <summary>
    /// Validates and snapshots a document object as a single-face NURBS surface.
    /// Rejects polysurfaces (Faces.Count != 1) and non-surface geometry.
    /// </summary>
    public static bool TryResolveSingleFaceSurface(
        RhinoDoc doc,
        Guid objectId,
        out PlanarizeHullTargetSurfaceInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (doc is null || objectId == Guid.Empty)
        {
            error = "Invalid document or object reference.";
            return false;
        }

        RhinoObject? rhObj = doc.Objects.FindId(objectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Selected object no longer exists in the document.";
            return false;
        }

        Brep? rawBrep = null;
        bool ownsRawBrep = false;
        if (rhObj.Geometry is Surface rawSurf)
        {
            rawBrep = rawSurf.ToBrep();
            ownsRawBrep = rawBrep is not null;
        }
        else
        {
            RhinoEdgeSampler.TryResolveBrep(rhObj.Geometry, out rawBrep, out ownsRawBrep);
        }

        if (rawBrep is null)
        {
            error = "Selected object is not a surface.";
            return false;
        }

        Brep? ownedSourceBrep = null;
        NurbsSurface? nurbs = null;
        try
        {
            if (rawBrep.Faces.Count != 1)
            {
                error = "Only single-face surfaces are supported. Explode polysurfaces before running Planarize Hull.";
                return false;
            }

            BrepFace face = rawBrep.Faces[0];
            bool isTrimmed = !face.IsSurface;

            nurbs = face.UnderlyingSurface().ToNurbsSurface();
            if (nurbs is null || !nurbs.IsValid)
            {
                error = "Failed to convert the selected surface to a valid NURBS surface.";
                return false;
            }

            if (nurbs.Points.CountU < 3 && nurbs.Points.CountV < 3)
            {
                error = "Surface has fewer than 3 CVs in both U and V directions (already planar).";
                return false;
            }

            BSplineSurfaceData coreSurface = AlignGeometryBridge.ToCoreSurface(nurbs);
            ownedSourceBrep = rawBrep.DuplicateBrep();

            Color displayColor = rhObj.Attributes.DrawColor(doc);
            if (displayColor.IsEmpty || displayColor.A == 0)
                displayColor = Color.FromArgb(145, 165, 180);

            info = new PlanarizeHullTargetSurfaceInfo
            {
                ObjectId = objectId,
                IsTrimmedFace = isTrimmed,
                SourceBrep = ownedSourceBrep,
                OriginalNurbs = nurbs,
                OriginalCoreSurface = coreSurface,
                DisplayColor = displayColor
            };

            ownedSourceBrep = null;
            nurbs = null;
            return true;
        }
        catch (Exception ex)
        {
            error = $"Failed to inspect surface: {ex.Message}";
            return false;
        }
        finally
        {
            ownedSourceBrep?.Dispose();
            nurbs?.Dispose();
            if (ownsRawBrep)
                rawBrep.Dispose();
        }
    }

    /// <summary>
    /// Builds a Rhino Brep from a planarized Core surface, preserving trim loops for trimmed faces
    /// via <see cref="BrepFace.ChangeSurface"/> + <see cref="BrepFace.RebuildEdges"/> with safe fallback.
    /// </summary>
    public static Brep BuildPlanarizedBrep(
        BSplineSurfaceData solvedCore,
        PlanarizeHullTargetSurfaceInfo targetInfo,
        double tolerance,
        out string? trimWarning)
    {
        ArgumentNullException.ThrowIfNull(solvedCore);
        ArgumentNullException.ThrowIfNull(targetInfo);

        trimWarning = null;
        double tol = System.Math.Max(tolerance, 1e-6);

        using NurbsSurface solvedNurbs = RhinoSurfaceBuilder.ToNurbsSurface(solvedCore);

        if (targetInfo.IsTrimmedFace && targetInfo.SourceBrep is not null && targetInfo.SourceBrep.Faces.Count == 1)
        {
            Brep? trimmedBrep = targetInfo.SourceBrep.DuplicateBrep();
            if (trimmedBrep is not null)
            {
                try
                {
                    int newSrfIndex = trimmedBrep.AddSurface(solvedNurbs);
                    if (newSrfIndex >= 0 && trimmedBrep.Faces[0].ChangeSurface(newSrfIndex))
                    {
                        trimmedBrep.Faces[0].RebuildEdges(tol, rebuildSharedEdges: true, rebuildVertices: true);
                        trimmedBrep.SetTolerancesBoxesAndFlags();
                        trimmedBrep.Compact();

                        if (trimmedBrep.IsValid)
                            return trimmedBrep;
                    }
                }
                catch
                {
                    // Fall through to untrimmed fallback below.
                }

                trimmedBrep.Dispose();
                trimWarning = "Trim boundary could not be preserved after planarization; reverted to untrimmed underlying surface.";
            }
        }

        return solvedNurbs.ToBrep()
            ?? throw new InvalidOperationException("Failed to build Rhino Brep from planarized surface.");
    }

    /// <summary>
    /// Performs screen-space segment hit-testing across all CV hull lines of the given surfaces.
    /// Returns the closest hull row within <paramref name="pixelTolerance"/> pixels of the cursor.
    /// </summary>
    public static bool TryHitTestHullRow(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        IReadOnlyList<BSplineSurfaceData> surfaces,
        out PlanarizeHullRowRef hitRow,
        double pixelTolerance = DefaultHullPickPixelTolerance)
    {
        hitRow = default;
        if (viewport is null || surfaces is null || surfaces.Count == 0)
            return false;

        double bestDistSq = pixelTolerance * pixelTolerance;
        double bestDepth = double.PositiveInfinity;
        bool found = false;

        bool hasEyeClip = ConduitPrimitives.TryGetNearPlaneClip(viewport, out Point3d eyeOrigin, out Vector3d camDir);

        for (int s = 0; s < surfaces.Count; s++)
        {
            var srf = surfaces[s];
            int uCount = srf.UCount;
            int vCount = srf.VCount;
            var cps = srf.ControlPoints;

            // Project all CVs to screen space once per surface.
            var screenPts = new Point2d[uCount, vCount];
            var depths = new double[uCount, vCount];
            var valid = new bool[uCount, vCount];

            for (int i = 0; i < uCount; i++)
            {
                for (int j = 0; j < vCount; j++)
                {
                    Vec3 cp = cps[i, j];
                    var pt = new Point3d(cp.X, cp.Y, cp.Z);
                    if (hasEyeClip && Vector3d.Multiply(pt - eyeOrigin, camDir) <= 1e-3)
                        continue;

                    Point2d sp = viewport.WorldToClient(pt);
                    if (!sp.IsValid || !double.IsFinite(sp.X) || !double.IsFinite(sp.Y))
                        continue;

                    screenPts[i, j] = sp;
                    depths[i, j] = hasEyeClip ? Vector3d.Multiply(pt - eyeOrigin, camDir) : 0.0;
                    valid[i, j] = true;
                }
            }

            // Test U-direction hull segments (fixed v, u -> u+1).
            for (int v = 0; v < vCount; v++)
            {
                for (int u = 0; u < uCount - 1; u++)
                {
                    if (!valid[u, v] || !valid[u + 1, v])
                        continue;

                    double dSq = DistanceSquaredPointToSegment2D(
                        screenX, screenY,
                        screenPts[u, v].X, screenPts[u, v].Y,
                        screenPts[u + 1, v].X, screenPts[u + 1, v].Y,
                        out double segT);

                    if (dSq <= bestDistSq)
                    {
                        double depth = depths[u, v] + (depths[u + 1, v] - depths[u, v]) * segT;
                        if (!found || dSq < bestDistSq - 4.0 || (System.Math.Abs(dSq - bestDistSq) <= 4.0 && depth < bestDepth))
                        {
                            bestDistSq = dSq;
                            bestDepth = depth;
                            hitRow = new PlanarizeHullRowRef(s, PlanarizeHullDirection.U, v);
                            found = true;
                        }
                    }
                }
            }

            // Test V-direction hull segments (fixed u, v -> v+1).
            for (int u = 0; u < uCount; u++)
            {
                for (int v = 0; v < vCount - 1; v++)
                {
                    if (!valid[u, v] || !valid[u, v + 1])
                        continue;

                    double dSq = DistanceSquaredPointToSegment2D(
                        screenX, screenY,
                        screenPts[u, v].X, screenPts[u, v].Y,
                        screenPts[u, v + 1].X, screenPts[u, v + 1].Y,
                        out double segT);

                    if (dSq <= bestDistSq)
                    {
                        double depth = depths[u, v] + (depths[u, v + 1] - depths[u, v]) * segT;
                        if (!found || dSq < bestDistSq - 4.0 || (System.Math.Abs(dSq - bestDistSq) <= 4.0 && depth < bestDepth))
                        {
                            bestDistSq = dSq;
                            bestDepth = depth;
                            hitRow = new PlanarizeHullRowRef(s, PlanarizeHullDirection.V, u);
                            found = true;
                        }
                    }
                }
            }
        }

        return found;
    }

    /// <summary>
    /// Attempts to pick a single-face surface in the document under the viewport cursor
    /// that is not already in <paramref name="excludedObjectIds"/> (used for Shift+Click multi-surface picking).
    /// </summary>
    public static bool TryPickDocumentSingleSurfaceAtPoint(
        RhinoDoc doc,
        RhinoView view,
        System.Drawing.Point viewportPoint,
        IReadOnlySet<Guid> excludedObjectIds,
        out Guid pickedObjectId)
    {
        pickedObjectId = Guid.Empty;
        if (doc is null || view is null)
            return false;

        try
        {
            using var pickContext = new PickContext
            {
                View = view,
                PickStyle = PickStyle.PointPick,
                SubObjectSelectionEnabled = false
            };

            var frustumTransform = view.ActiveViewport.GetPickTransform(viewportPoint);
            pickContext.SetPickTransform(frustumTransform);
            if (!view.ActiveViewport.GetFrustumLine(viewportPoint.X, viewportPoint.Y, out Line pickLine))
                return false;
            pickContext.PickLine = pickLine;
            pickContext.UpdateClippingPlanes();

            double bestDepth = double.NegativeInfinity;
            var settings = new ObjectEnumeratorSettings
            {
                NormalObjects = true,
                LockedObjects = false,
                HiddenObjects = false,
                ActiveObjects = true,
                ReferenceObjects = false,
                ObjectTypeFilter = ObjectType.Surface | ObjectType.Brep
            };

            foreach (RhinoObject obj in doc.Objects.GetObjectList(settings))
            {
                if (obj is null || obj.IsDeleted || excludedObjectIds.Contains(obj.Id))
                    continue;

                if (!RhinoEdgeSampler.TryResolveBrep(obj.Geometry, out Brep? brep, out bool ownsBrep) || brep is null)
                    continue;

                try
                {
                    if (brep.Faces.Count != 1)
                        continue;

                    if (pickContext.PickFrustumTest(brep.GetBoundingBox(false), out _))
                    {
                        // Intersect pick ray with the single-face Brep for accurate hit depth.
                        Point3d[] hits = global::Rhino.Geometry.Intersect.Intersection.RayShoot(
                            new Ray3d(pickLine.From, pickLine.Direction),
                            new GeometryBase[] { brep },
                            1);

                        if (hits is { Length: > 0 })
                        {
                            double dist = hits[0].DistanceTo(pickLine.From);
                            double depthScore = -dist;
                            if (depthScore > bestDepth)
                            {
                                bestDepth = depthScore;
                                pickedObjectId = obj.Id;
                            }
                        }
                    }
                }
                finally
                {
                    if (ownsBrep)
                        brep.Dispose();
                }
            }

            return pickedObjectId != Guid.Empty;
        }
        catch
        {
            return false;
        }
    }

    private static double DistanceSquaredPointToSegment2D(
        double px, double py,
        double ax, double ay,
        double bx, double by,
        out double t)
    {
        double vx = bx - ax;
        double vy = by - ay;
        double lenSq = vx * vx + vy * vy;
        if (lenSq <= 1e-12)
        {
            t = 0.0;
            double dx0 = px - ax;
            double dy0 = py - ay;
            return dx0 * dx0 + dy0 * dy0;
        }

        t = System.Math.Clamp(((px - ax) * vx + (py - ay) * vy) / lenSq, 0.0, 1.0);
        double projX = ax + vx * t;
        double projY = ay + vy * t;
        double dx = px - projX;
        double dy = py - projY;
        return dx * dx + dy * dy;
    }
}
