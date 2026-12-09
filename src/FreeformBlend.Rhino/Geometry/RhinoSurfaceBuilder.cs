using System;
using FreeformBlend.Core.Models;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Converts a pure-C# BSplineSurfaceData into a Rhino NurbsSurface/Brep,
/// properly mapping NURBS Book knot vectors to openNURBS knot conventions.
/// </summary>
public static class RhinoSurfaceBuilder
{
    public static NurbsSurface ToNurbsSurface(BSplineSurfaceData data)
    {
        int uOrder = data.UDegree + 1;
        int vOrder = data.VDegree + 1;

        var surface = NurbsSurface.Create(
            dimension: 3,
            isRational: false,
            order0: uOrder,
            order1: vOrder,
            controlPointCount0: data.UCount,
            controlPointCount1: data.VCount);

        if (surface is null)
            throw new InvalidOperationException("Failed to allocate Rhino NurbsSurface.");

        // openNURBS omits the first and last superfluous knots from the standard (n + p + 1) vector.
        for (int i = 0; i < surface.KnotsU.Count; i++)
            surface.KnotsU[i] = data.UKnots[i + 1];

        for (int j = 0; j < surface.KnotsV.Count; j++)
            surface.KnotsV[j] = data.VKnots[j + 1];

        for (int i = 0; i < data.UCount; i++)
        {
            for (int j = 0; j < data.VCount; j++)
            {
                var cp = data.ControlPoints[i, j];
                surface.Points.SetControlPoint(i, j, new ControlPoint(cp.X, cp.Y, cp.Z));
            }
        }

        return surface;
    }

    public static Brep ToBrep(BSplineSurfaceData data)
    {
        using var srf = ToNurbsSurface(data);
        return srf.ToBrep() ?? throw new InvalidOperationException("Failed to convert NurbsSurface to Brep.");
    }
}
