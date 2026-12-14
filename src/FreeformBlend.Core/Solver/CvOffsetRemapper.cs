using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Solver;

/// <summary>
/// Shared tensor-product remapper for manual Custom (VSR) CV offset grids when surface degree or span counts change:
/// - Single-span elevation uses exact Bezier degree elevation (zero shape drift, evenly distributed CVs).
/// - Degree reduction or multi-span changes use least-squares B-Spline projection with pinned endpoints.
/// Row 0 is always pinned to zero offset; the trailing <c>lockedEndRows</c> rows are pinned to zero when locked.
/// </summary>
public static class CvOffsetRemapper
{
    public static List<CvOffsetEntry> Remap(
        IReadOnlyList<CvOffsetEntry>? oldOffsets,
        int oldUCount,
        int oldVCount,
        int newUCount,
        int newVCount,
        int newUDegree,
        int newUSpans,
        int newVDegree,
        int newVSpans,
        int lockedEndRows)
    {
        if (oldOffsets == null || oldOffsets.Count == 0 ||
            oldUCount < 2 || oldVCount < 2 || newUCount < 2 || newVCount < 2)
        {
            return new List<CvOffsetEntry>();
        }

        int clampedLockedEnd = System.Math.Max(0, lockedEndRows);
        int oldLockedEnd = System.Math.Min(oldVCount - 1, clampedLockedEnd);
        int newLockedEnd = System.Math.Min(newVCount - 1, clampedLockedEnd);
        int oldMaxEditableV = oldVCount - 1 - oldLockedEnd;
        int newMaxEditableV = newVCount - 1 - newLockedEnd;

        if (oldMaxEditableV < 1 || newMaxEditableV < 1)
            return new List<CvOffsetEntry>();

        // 1. Assemble old offset field as Vec3(dCross, dEdge, dNorm) on [oldUCount, oldVCount].
        var oldGrid = new Vec3[oldUCount, oldVCount];
        foreach (var e in oldOffsets)
        {
            if (e.UIndex >= 0 && e.UIndex < oldUCount && e.VIndex >= 1 && e.VIndex <= oldMaxEditableV)
                oldGrid[e.UIndex, e.VIndex] = new Vec3(e.DeltaCross, e.DeltaEdge, e.DeltaNormal);
        }

        // 2. Remap along U for every editable V-row j = 1 .. oldMaxEditableV.
        var midGrid = new Vec3[newUCount, oldVCount];
        int oldUDeg = oldUCount - 1;
        var oldUKnots = BSplineBasis.CreateClampedUniformKnots(oldUDeg, 1);

        int fitUDeg = System.Math.Clamp(newUDegree, 1, newUCount - 1);
        int fitUSpans = System.Math.Max(1, newUCount - fitUDeg);

        for (int j = 1; j <= oldMaxEditableV; j++)
        {
            var oldRow = new Vec3[oldUCount];
            bool anyNonZero = false;
            for (int i = 0; i < oldUCount; i++)
            {
                oldRow[i] = oldGrid[i, j];
                if (oldRow[i].LengthSquared > 1e-14)
                    anyNonZero = true;
            }
            if (!anyNonZero)
                continue;

            Vec3[] remappedRow;
            if (oldUCount == newUCount)
            {
                remappedRow = oldRow;
            }
            else if (newUSpans == 1 && fitUSpans == 1 && newUCount > oldUCount)
            {
                remappedRow = BSplineBasis.ElevateBezierDegree(oldRow, newUCount - 1);
            }
            else
            {
                remappedRow = ResampleCurveToTarget(oldRow, oldUDeg, oldUKnots, fitUDeg, fitUSpans);
            }

            for (int i = 0; i < newUCount; i++)
                midGrid[i, j] = remappedRow[i];
        }

        // 3. Remap along V for every new U-column i = 0 .. newUCount - 1.
        var newGrid = new Vec3[newUCount, newVCount];
        int oldVDeg = oldVCount - 1;
        var oldVKnots = BSplineBasis.CreateClampedUniformKnots(oldVDeg, 1);

        int fitVDeg = System.Math.Clamp(newVDegree, 1, newVCount - 1);
        int fitVSpans = System.Math.Max(1, newVCount - fitVDeg);

        for (int i = 0; i < newUCount; i++)
        {
            var oldCol = new Vec3[oldVCount];
            bool anyNonZero = false;
            for (int j = 0; j < oldVCount; j++)
            {
                oldCol[j] = midGrid[i, j];
                if (oldCol[j].LengthSquared > 1e-14)
                    anyNonZero = true;
            }
            if (!anyNonZero)
                continue;

            Vec3[] remappedCol;
            if (oldVCount == newVCount)
            {
                remappedCol = oldCol;
            }
            else if (newVSpans == 1 && fitVSpans == 1 && newVCount > oldVCount)
            {
                remappedCol = BSplineBasis.ElevateBezierDegree(oldCol, newVCount - 1);
            }
            else
            {
                remappedCol = ResampleCurveToTarget(oldCol, oldVDeg, oldVKnots, fitVDeg, fitVSpans);
            }

            // Strictly preserve Row 0 and any locked opposite-edge rows at zero offset.
            for (int j = 1; j <= newMaxEditableV; j++)
                newGrid[i, j] = remappedCol[j];
        }

        // 4. Pack non-zero editable offsets into a fresh list.
        var result = new List<CvOffsetEntry>();
        for (int i = 0; i < newUCount; i++)
        {
            for (int j = 1; j <= newMaxEditableV; j++)
            {
                Vec3 o = newGrid[i, j];
                if (o.LengthSquared > 1e-12)
                    result.Add(new CvOffsetEntry(i, j, o.X, o.Y, o.Z));
            }
        }

        return result;
    }

    private static Vec3[] ResampleCurveToTarget(
        Vec3[] oldCps,
        int oldDeg,
        double[] oldKnots,
        int newDeg,
        int newSpans)
    {
        int sampleCount = System.Math.Max(25, System.Math.Max(oldCps.Length, newDeg + newSpans) * 4);
        var uParams = new double[sampleCount];
        var pts = new Vec3[sampleCount];
        int n = oldCps.Length;
        int stride = oldDeg + 1;
        Span<double> basis = stride <= 32 ? stackalloc double[stride] : new double[stride];

        for (int s = 0; s < sampleCount; s++)
        {
            double u = (double)s / (sampleCount - 1);
            uParams[s] = u;
            int span = BSplineBasis.FindSpan(n, oldDeg, oldKnots, u);
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, oldDeg, oldKnots, 0, basis);
            Vec3 pt = Vec3.Zero;
            int start = span - oldDeg;
            for (int r = 0; r <= oldDeg; r++)
                pt += oldCps[start + r] * basis[r];
            pts[s] = pt;
        }

        return BSplineBasis.FitCurvePinnedEnds(uParams, pts, newDeg, newSpans, fairingWeight: 1e-4);
    }
}
