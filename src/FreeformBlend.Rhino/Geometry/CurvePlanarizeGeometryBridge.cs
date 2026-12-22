using System;
using System.Drawing;
using FreeformBlend.Core.Models;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Owned Rhino and pure-Core snapshot of a standalone curve or surface edge participating in Curve Planarize.
/// </summary>
public sealed class CurvePlanarizeTargetInfo : IDisposable
{
    public required Guid ObjectId { get; init; }
    public required bool IsSurfaceEdge { get; init; }
    public required int EdgeIndex { get; init; }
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
/// RhinoCommon bridge for Curve Planarize:
/// - Resolves standalone curves and surface/brep edges into pure-Core <see cref="BSplineCurveData"/> snapshots
/// - Converts planarized Core curves back to Rhino <see cref="NurbsCurve"/> preserving degree, knots, and weights
/// </summary>
public static class CurvePlanarizeGeometryBridge
{
    public static bool TryResolveTarget(
        RhinoDoc doc,
        ObjRef objRef,
        out CurvePlanarizeTargetInfo? info,
        out string error)
    {
        info = null;
        error = string.Empty;

        if (doc is null || objRef is null)
        {
            error = "Invalid document or object reference.";
            return false;
        }

        Guid objectId = objRef.ObjectId;
        RhinoObject? rhObj = objectId != Guid.Empty ? doc.Objects.FindId(objectId) : null;
        if (rhObj is null || rhObj.IsDeleted)
        {
            error = "Selected object no longer exists in the document.";
            return false;
        }

        BrepEdge? edge = objRef.Edge() ?? objRef.Trim()?.Edge;
        bool isSurfaceEdge = edge is not null;
        int edgeIndex = edge?.EdgeIndex ?? -1;

        Curve? rawCurve = null;
        bool ownsRawCurve = false;
        NurbsCurve? nurbs = null;
        ObjectAttributes? attrsCopy = null;

        try
        {
            if (isSurfaceEdge && edge is not null)
            {
                rawCurve = edge.DuplicateCurve();
                ownsRawCurve = rawCurve is not null;
            }
            else
            {
                rawCurve = objRef.Curve() ?? (rhObj.Geometry as Curve);
                ownsRawCurve = false;
            }

            if (rawCurve is null || !rawCurve.IsValid)
            {
                error = "Selected object is not a valid curve or surface edge.";
                return false;
            }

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

            info = new CurvePlanarizeTargetInfo
            {
                ObjectId = objectId,
                IsSurfaceEdge = isSurfaceEdge,
                EdgeIndex = edgeIndex,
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
            if (ownsRawCurve)
                rawCurve?.Dispose();
        }
    }

    public static NurbsCurve BuildPlanarizedCurve(BSplineCurveData solvedCore)
    {
        ArgumentNullException.ThrowIfNull(solvedCore);
        return RhinoCurveBuilder.ToNurbsCurve(solvedCore);
    }
}
