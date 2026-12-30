using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Core.Smooth;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Owned Rhino and pure-Core snapshot of a standalone curve participating in Freeform Smooth.
/// </summary>
public sealed class SmoothTargetCurveInfo : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required NurbsCurve OriginalNurbs { get; init; }
    public required BSplineCurveData OriginalCoreCurve { get; init; }
    public required Color DisplayColor { get; init; }
    public required ObjectAttributes SourceAttributes { get; init; }

    public void Dispose()
    {
        OriginalNurbs.Dispose();
        SourceAttributes.Dispose();
    }
}

/// <summary>
/// Owned Rhino and pure-Core snapshot of a single-face surface participating in Freeform Smooth.
/// Reuses <see cref="PlanarizeHullTargetSurfaceInfo"/> for geometry and trim metadata.
/// </summary>
public sealed class SmoothTargetSurfaceInfo : IDisposable
{
    public required PlanarizeHullTargetSurfaceInfo SurfaceInfo { get; init; }
    public required ObjectAttributes SourceAttributes { get; init; }

    public Guid ObjectId => SurfaceInfo.ObjectId;
    public bool IsTrimmedFace => SurfaceInfo.IsTrimmedFace;
    public Brep SourceBrep => SurfaceInfo.SourceBrep;
    public NurbsSurface OriginalNurbs => SurfaceInfo.OriginalNurbs;
    public BSplineSurfaceData OriginalCoreSurface => SurfaceInfo.OriginalCoreSurface;
    public Color DisplayColor => SurfaceInfo.DisplayColor;

    public void Dispose()
    {
        SurfaceInfo.Dispose();
        SourceAttributes.Dispose();
    }
}

/// <summary>
/// RhinoCommon bridge for Freeform Smooth:
/// - Validates and snapshots standalone curves and single-face NURBS surfaces (rejecting polysurfaces)
/// - Rebuilds Rhino curves and trim-preserving Breps from solved Core geometry
/// - Maps CV hull hit-testing between <see cref="PlanarizeHullRowRef"/> and <see cref="SmoothHullRowRef"/>
/// </summary>
public static class SmoothGeometryBridge
{
    public const double DefaultHullPickPixelTolerance = PlanarizeHullGeometryBridge.DefaultHullPickPixelTolerance;

    public static bool TryResolveCurve(
        RhinoDoc doc,
        Guid objectId,
        out SmoothTargetCurveInfo? info,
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

        if (rhObj.Geometry is not Curve rawCurve || !rawCurve.IsValid)
        {
            error = "Selected object is not a valid standalone curve.";
            return false;
        }

        NurbsCurve? nurbs = null;
        ObjectAttributes? attrsCopy = null;
        try
        {
            nurbs = rawCurve.ToNurbsCurve();
            if (nurbs is null || !nurbs.IsValid || nurbs.Points.Count < 2)
            {
                error = "Failed to convert the selected curve to a valid NURBS curve.";
                return false;
            }

            BSplineCurveData coreCurve = RhinoCurveBuilder.FromNurbsCurve(nurbs);

            Color displayColor = rhObj.Attributes.DrawColor(doc);
            if (displayColor.IsEmpty || displayColor.A == 0)
                displayColor = Color.FromArgb(145, 165, 180);

            attrsCopy = rhObj.Attributes.Duplicate();

            info = new SmoothTargetCurveInfo
            {
                ObjectId = objectId,
                OriginalNurbs = nurbs,
                OriginalCoreCurve = coreCurve,
                DisplayColor = displayColor,
                SourceAttributes = attrsCopy
            };

            nurbs = null;
            attrsCopy = null;
            return true;
        }
        catch (Exception ex)
        {
            error = $"Failed to inspect curve: {ex.Message}";
            return false;
        }
        finally
        {
            nurbs?.Dispose();
            attrsCopy?.Dispose();
        }
    }

    public static bool TryResolveSingleFaceSurface(
        RhinoDoc doc,
        Guid objectId,
        out SmoothTargetSurfaceInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (!PlanarizeHullGeometryBridge.TryResolveSingleFaceSurface(doc, objectId, out var baseInfo, out error)
            || baseInfo is null)
        {
            return false;
        }

        RhinoObject? rhObj = doc.Objects.FindId(objectId);
        if (rhObj is null || rhObj.IsDeleted)
        {
            baseInfo.Dispose();
            error = "Selected object no longer exists in the document.";
            return false;
        }

        ObjectAttributes? attrsCopy = null;
        try
        {
            attrsCopy = rhObj.Attributes.Duplicate();
            info = new SmoothTargetSurfaceInfo
            {
                SurfaceInfo = baseInfo,
                SourceAttributes = attrsCopy
            };
            attrsCopy = null;
            return true;
        }
        catch (Exception ex)
        {
            baseInfo.Dispose();
            attrsCopy?.Dispose();
            error = $"Failed to capture surface attributes: {ex.Message}";
            return false;
        }
    }

    public static NurbsCurve BuildSmoothedCurve(BSplineCurveData solvedCore)
    {
        ArgumentNullException.ThrowIfNull(solvedCore);
        return RhinoCurveBuilder.ToNurbsCurve(solvedCore);
    }

    public static Brep BuildSmoothedBrep(
        BSplineSurfaceData solvedCore,
        SmoothTargetSurfaceInfo targetInfo,
        double tolerance,
        out string? trimWarning)
    {
        ArgumentNullException.ThrowIfNull(solvedCore);
        ArgumentNullException.ThrowIfNull(targetInfo);

        return PlanarizeHullGeometryBridge.BuildPlanarizedBrep(
            solvedCore,
            targetInfo.SurfaceInfo,
            tolerance,
            out trimWarning);
    }

    public static bool TryHitTestHullRow(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        IReadOnlyList<BSplineSurfaceData> surfaces,
        out SmoothHullRowRef hitRow,
        double pixelTolerance = DefaultHullPickPixelTolerance)
    {
        hitRow = default;
        if (!PlanarizeHullGeometryBridge.TryHitTestHullRow(
                viewport,
                screenX,
                screenY,
                surfaces,
                out PlanarizeHullRowRef rawHit,
                pixelTolerance))
        {
            return false;
        }

        hitRow = ToSmoothRowRef(rawHit);
        return true;
    }

    public static SmoothHullRowRef ToSmoothRowRef(PlanarizeHullRowRef row) =>
        new(row.SurfaceIndex, ToSmoothDirection(row.Direction), row.RowIndex);

    public static PlanarizeHullRowRef ToPlanarizeRowRef(SmoothHullRowRef row) =>
        new(row.SurfaceIndex, ToPlanarizeDirection(row.Direction), row.RowIndex);

    public static SmoothHullDirection ToSmoothDirection(PlanarizeHullDirection direction) =>
        direction == PlanarizeHullDirection.U ? SmoothHullDirection.U : SmoothHullDirection.V;

    public static PlanarizeHullDirection ToPlanarizeDirection(SmoothHullDirection direction) =>
        direction == SmoothHullDirection.U ? PlanarizeHullDirection.U : PlanarizeHullDirection.V;
}
