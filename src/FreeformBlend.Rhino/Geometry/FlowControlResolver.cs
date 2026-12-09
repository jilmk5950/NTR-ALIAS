using System;
using System.Collections.Generic;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Resolved effective start/end range trims and smooth extension targets computed from Alias Flow Control:
/// - Default: trims the longer input boundary at 90 degrees to match the shorter boundary
///   (only when there is an unambiguous 90-degree overhang, preventing false trims on flush fanned/curved surfaces).
/// - Extend: extends the shorter input boundary smoothly to the 90-degree projection of the longer boundary.
/// - Edge / Connect / Project*: uses full [0, 1] range (or explicit Modify Range when enabled).
/// </summary>
public readonly record struct ResolvedFlowSpan(
    double RangeStart,
    double RangeEnd,
    Point3d? ExtendStartTarget,
    Point3d? ExtendEndTarget);

public static class FlowControlResolver
{
    public static (ResolvedFlowSpan Side1, ResolvedFlowSpan Side2) Resolve(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> side1Segments, bool flip1, double param1,
        IReadOnlyList<BoundarySegmentRef> side2Segments, bool flip2, double param2,
        BlendParameters p,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        double o1StartManual = flip1 ? (1.0 - p.Side1RangeEnd) : p.Side1RangeStart;
        double o1EndManual = flip1 ? (1.0 - p.Side1RangeStart) : p.Side1RangeEnd;
        double o2StartManual = flip2 ? (1.0 - p.Side2RangeEnd) : p.Side2RangeStart;
        double o2EndManual = flip2 ? (1.0 - p.Side2RangeStart) : p.Side2RangeEnd;

        bool startManual = p.ModifyRange && (p.RangeStartManual || o1StartManual > 1e-5 || o2StartManual > 1e-5);
        bool endManual = p.ModifyRange && (p.RangeEndManual || o1EndManual < 1.0 - 1e-5 || o2EndManual < 1.0 - 1e-5);

        double s1Start = startManual ? System.Math.Clamp(o1StartManual, 0.0, 0.98) : 0.0;
        double s1End = endManual ? System.Math.Clamp(o1EndManual, s1Start + 0.02, 1.0) : 1.0;
        double s2Start = startManual ? System.Math.Clamp(o2StartManual, 0.0, 0.98) : 0.0;
        double s2End = endManual ? System.Math.Clamp(o2EndManual, s2Start + 0.02, 1.0) : 1.0;
        Point3d? ext1Start = null, ext1End = null;
        Point3d? ext2Start = null, ext2End = null;

        bool isStartTrim = p.StartAlign == EdgeAlignMode.Default || p.StartAlign == EdgeAlignMode.Perpendicular;
        bool isEndTrim = p.EndAlign == EdgeAlignMode.Default || p.EndAlign == EdgeAlignMode.Perpendicular;
        bool needStart = !startManual && (isStartTrim || p.StartAlign == EdgeAlignMode.Extend);
        bool needEnd = !endManual && (isEndTrim || p.EndAlign == EdgeAlignMode.Extend);

        if (!needStart && !needEnd)
        {
            (double m1Start, double m1End) = flip1 ? (1.0 - s1End, 1.0 - s1Start) : (s1Start, s1End);
            (double m2Start, double m2End) = flip2 ? (1.0 - s2End, 1.0 - s2Start) : (s2Start, s2End);
            return (
                new ResolvedFlowSpan(m1Start, m1End, null, null),
                new ResolvedFlowSpan(m2Start, m2End, null, null)
            );
        }

        using Curve? c1 = ExtractOrientedContactCurve(doc, side1Segments, flip1, param1, parentBrepOverrides);
        using Curve? c2 = ExtractOrientedContactCurve(doc, side2Segments, flip2, param2, parentBrepOverrides);

        if (c1 is null || c2 is null)
        {
            (double m1Start, double m1End) = flip1 ? (1.0 - s1End, 1.0 - s1Start) : (s1Start, s1End);
            (double m2Start, double m2End) = flip2 ? (1.0 - s2End, 1.0 - s2Start) : (s2Start, s2End);
            return (
                new ResolvedFlowSpan(m1Start, m1End, null, null),
                new ResolvedFlowSpan(m2Start, m2End, null, null)
            );
        }

        // --- Resolve START (u = 0) ---
        if (needStart)
        {
            Point3d p1 = c1.PointAtStart;
            Point3d p2 = c2.PointAtStart;

            bool p2InteriorOnC1 = TryOrthogonalInteriorFoot(c1, p2, fromStart: true, out double frac1);
            bool p1InteriorOnC2 = TryOrthogonalInteriorFoot(c2, p1, fromStart: true, out double frac2);

            // Unambiguous overhang: only ONE endpoint drops a genuine 90-deg foot inside the opposite curve.
            if (p2InteriorOnC1 && !p1InteriorOnC2 && frac1 < s1End - 0.05)
            {
                // Side 1 overhangs past Side 2 at Start (Side 1 longer, Side 2 shorter).
                if (isStartTrim)
                    s1Start = frac1;
                else if (p.StartAlign == EdgeAlignMode.Extend)
                    ext2Start = p1;
            }
            else if (p1InteriorOnC2 && !p2InteriorOnC1 && frac2 < s2End - 0.05)
            {
                // Side 2 overhangs past Side 1 at Start (Side 2 longer, Side 1 shorter).
                if (isStartTrim)
                    s2Start = frac2;
                else if (p.StartAlign == EdgeAlignMode.Extend)
                    ext1Start = p2;
            }
        }

        // --- Resolve END (u = 1) ---
        if (needEnd)
        {
            Point3d p1 = c1.PointAtEnd;
            Point3d p2 = c2.PointAtEnd;

            bool p2InteriorOnC1 = TryOrthogonalInteriorFoot(c1, p2, fromStart: false, out double frac1);
            bool p1InteriorOnC2 = TryOrthogonalInteriorFoot(c2, p1, fromStart: false, out double frac2);

            if (p2InteriorOnC1 && !p1InteriorOnC2 && frac1 > s1Start + 0.05)
            {
                // Side 1 overhangs past Side 2 at End (Side 1 longer, Side 2 shorter).
                if (isEndTrim)
                    s1End = frac1;
                else if (p.EndAlign == EdgeAlignMode.Extend)
                    ext2End = p1;
            }
            else if (p1InteriorOnC2 && !p2InteriorOnC1 && frac2 > s2Start + 0.05)
            {
                // Side 2 overhangs past Side 1 at End (Side 2 longer, Side 1 shorter).
                if (isEndTrim)
                    s2End = frac2;
                else if (p.EndAlign == EdgeAlignMode.Extend)
                    ext1End = p2;
            }
        }

        (double orig1Start, double orig1End) = flip1 ? (1.0 - s1End, 1.0 - s1Start) : (s1Start, s1End);
        (double orig2Start, double orig2End) = flip2 ? (1.0 - s2End, 1.0 - s2Start) : (s2Start, s2End);

        return (
            new ResolvedFlowSpan(orig1Start, orig1End, ext1Start, ext1End),
            new ResolvedFlowSpan(orig2Start, orig2End, ext2Start, ext2End)
        );
    }

    /// <summary>
    /// Checks whether testPoint drops a genuine 90-degree perpendicular foot strictly inside curve
    /// near its Start (fromStart=true) or End (fromStart=false), without triggering false trims
    /// on flush or mildly fanned curved surfaces.
    /// </summary>
    private static bool TryOrthogonalInteriorFoot(
        Curve curve,
        Point3d testPoint,
        bool fromStart,
        out double normalizedFrac)
    {
        normalizedFrac = fromStart ? 0.0 : 1.0;

        if (!curve.ClosestPoint(testPoint, out double tFoot))
            return false;

        double total = curve.GetLength();
        if (total <= 1e-6)
            return false;

        double subLen = curve.GetLength(new Interval(curve.Domain.T0, tFoot));
        double frac = System.Math.Clamp(subLen / total, 0.0, 1.0);

        // Must be strictly interior (not clamped to the endpoint) and not consume more than 70% of the curve.
        if (fromStart)
        {
            if (frac <= 0.015 || frac >= 0.70)
                return false;
        }
        else
        {
            if (frac >= 0.985 || frac <= 0.30)
                return false;
        }

        // Verify the foot is genuinely perpendicular to the curve tangent (not a clamped corner artifact).
        Point3d footPt = curve.PointAt(tFoot);
        Vector3d toTest = testPoint - footPt;
        if (!toTest.Unitize())
            return false;

        Vector3d tan = curve.TangentAt(tFoot);
        if (!tan.Unitize())
            return false;

        if (System.Math.Abs(Vector3d.Multiply(toTest, tan)) > 0.12)
            return false;

        normalizedFrac = frac;
        return true;
    }

    private static Curve? ExtractOrientedContactCurve(
        RhinoDoc doc,
        IReadOnlyList<BoundarySegmentRef> segments,
        bool flip,
        double paramShift,
        IReadOnlyDictionary<Guid, Brep>? parentBrepOverrides = null)
    {
        if (segments.Count == 0)
            return null;

        if (segments.Count > 1)
        {
            return BoundaryChainSampler.ExtractOrientedChainCurve(doc, segments, flip, paramShift, parentBrepOverrides);
        }

        var seg = segments[0];
        if (seg.IsShortPathCos || seg.HasCosWarp)
        {
            if (paramShift > 1e-5)
            {
                using var ctx = RhinoEdgeSampler.SampleContextFromSegment(
                    doc, seg, 0.0, 1.0, flip, sampleCount: 3, parameterOffset: paramShift, parentBrepOverrides: parentBrepOverrides);
                Curve? shifted = ctx.FullContactCurve?.DuplicateCurve();
                if (shifted is not null && flip)
                    shifted.Reverse();
                return shifted;
            }

            Curve? cosCrv = ShortPathCosResolver.TryBuildDraggableCosCurve(
                doc, seg, parentBrepOverrides, out Brep? supBrep, out bool ownsSup, out _);
            if (ownsSup) supBrep?.Dispose();
            if (cosCrv is not null && flip)
                cosCrv.Reverse();
            return cosCrv;
        }

        var obj = doc.Objects.FindId(seg.ObjectId);
        if (obj is null) return null;

        Curve? crv = null;
        if (seg.EdgeIndex >= 0 &&
            RhinoEdgeSampler.TryResolveBrep(obj.Geometry, out Brep? brep, out bool ownsBrep) &&
            brep is not null)
        {
            try
            {
                if (seg.EdgeIndex < brep.Edges.Count)
                {
                    if (paramShift > 1e-5)
                    {
                        using var ctx = RhinoEdgeSampler.SampleContextFromGeometry(
                            brep, seg.EdgeIndex, seg.FaceIndex, 0.0, 1.0, flip, sampleCount: 3, parameterOffset: paramShift);
                        crv = ctx.FullContactCurve?.DuplicateCurve();
                    }
                    else
                    {
                        crv = brep.Edges[seg.EdgeIndex].DuplicateCurve();
                    }
                }
            }
            finally
            {
                if (ownsBrep)
                    brep.Dispose();
            }
        }
        else if (obj.Geometry is Curve c)
        {
            if (paramShift > 1e-5 && seg.IsCurveOnSurface)
            {
                using var ctx = RhinoEdgeSampler.SampleContextFromDoc(
                    doc, seg.ObjectId, seg.EdgeIndex, seg.FaceIndex, 0.0, 1.0, flip, sampleCount: 3, parameterOffset: paramShift,
                    supportObjectId: seg.SupportObjectId, supportFaceIndex: seg.SupportFaceIndex, parentBrepOverrides: parentBrepOverrides);
                crv = ctx.FullContactCurve?.DuplicateCurve();
            }
            else
            {
                crv = c.DuplicateCurve();
            }
        }

        if (crv is not null && flip)
            crv.Reverse();

        return crv;
    }
}
