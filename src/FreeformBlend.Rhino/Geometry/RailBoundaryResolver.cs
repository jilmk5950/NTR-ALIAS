using System;
using System.Collections.Generic;
using FreeformBlend.Core.Rail;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Resolved parameterization range, orientation, and endpoint tangents for one active Rail boundary slot.
/// </summary>
public readonly record struct ResolvedRailEdgeSpec(
    int SlotIndex,
    List<BoundarySegmentRef> Segments,
    double RangeStart,
    double RangeEnd,
    bool FlipDirection,
    bool IsTrimmed,
    Point3d Midpoint,
    Vector3d StartTangent = default,
    Vector3d EndTangent = default);

/// <summary>
/// Corner tolerance warning record displayed as an Alias-style Warning Arrow when a corner gap
/// exceeds the 10x tighter internal G0 check tolerance.
/// </summary>
public readonly record struct RailCornerWarning(
    Point3d Position,
    double Gap,
    string Label);

/// <summary>
/// Resolved topology metadata for one interior generation curve strictly between Gen 1 (u = 0) and Gen 2 (u = 1).
/// </summary>
public readonly record struct ResolvedInteriorGenSpec(
    ResolvedRailEdgeSpec Edge,
    double UOnRail,
    double UOnRail1,
    double UOnRail2,
    double MonoAttachV);

/// <summary>
/// Resolved canonical Rail topology for 1/2/2+ Generation curves and 1/2 Rail curves:
///   Slot 0 = Gen 1  (u = 0, v: 0 -> 1)
///   Slot 1 = Gen 2  (u = 1, v: 0 -> 1, null when GenerationCount == 1)
///   Slot 2 = Rail 1 (v = 0, u: 0 -> 1)
///   Slot 3 = Rail 2 (v = 1, u: 0 -> 1, null when RailCount == 1)
/// </summary>
public sealed class RailResolvedTopology
{
    public required ResolvedRailEdgeSpec Gen1 { get; init; }
    public ResolvedRailEdgeSpec? Gen2 { get; init; }
    public required ResolvedRailEdgeSpec Rail1 { get; init; }
    public ResolvedRailEdgeSpec? Rail2 { get; init; }

    public ResolvedInteriorGenSpec[] InteriorGens { get; init; } = Array.Empty<ResolvedInteriorGenSpec>();
    public bool WasReordered { get; init; } = false;

    public double MonoGen1AttachV { get; init; } = 0.0;
    public double MonoRail1AttachU { get; init; } = 0.0;
    public double MonoGen2AttachV { get; init; } = 0.0;

    public required Point3d Centroid { get; init; }
    public required RailCornerWarning[] CornerWarnings { get; init; }
    public double MaxCornerGap { get; init; }

    public ResolvedRailEdgeSpec? GetSlot(int slotIndex) => slotIndex switch
    {
        0 => Gen1,
        1 => Gen2,
        2 => Rail1,
        3 => Rail2,
        _ => throw new ArgumentOutOfRangeException(nameof(slotIndex), slotIndex, "Boundary slot must be in [0, 3].")
    };
}

/// <summary>
/// Resolves 1/2 Generation curves and 1/2 Rail curves into canonical oriented, trimmed boundary specs,
/// detecting corner intersections, 10x tighter Alias warning arrows, and initial Explicit Control degree/spans.
/// </summary>
public static class RailBoundaryResolver
{
    private readonly record struct CurveMatch(
        double ParamA,
        double ParamB,
        double FracA,
        double FracB,
        Point3d Point,
        double Gap);

    /// <summary>
    /// Resolves active boundary chains from <paramref name="def"/> into a canonical <see cref="RailResolvedTopology"/>.
    /// </summary>
    public static bool TryResolveTopology(
        RhinoDoc doc,
        RailDefinition def,
        out RailResolvedTopology? topology,
        out string? error)
    {
        topology = null;
        error = null;

        if (doc is null || def is null)
        {
            error = "Invalid document or Rail definition.";
            return false;
        }

        var p = def.Parameters;
        bool hasGen2 = p.HasGen2;
        bool hasMultiGen = p.HasMultiGen || def.InteriorGenSegments.Count > 0;
        bool hasRail2 = p.HasRail2;

        if (def.Gen1Segments.Count == 0 || def.Rail1Segments.Count == 0)
        {
            error = "Gen 1 and Rail 1 are required.";
            return false;
        }
        if (hasGen2 && def.Gen2Segments.Count == 0)
        {
            error = "Gen 2 is required when Generation Curves is set to 2 or more.";
            return false;
        }
        if (hasMultiGen && def.InteriorGenSegments.Count == 0)
        {
            error = "At least one interior generation curve is required in 2+ multi-gen mode.";
            return false;
        }
        if (hasRail2 && def.Rail2Segments.Count == 0)
        {
            error = "Rail 2 is required when Rail Curves is set to 2.";
            return false;
        }

        double docTol = System.Math.Max(doc.ModelAbsoluteTolerance, 1e-6);
        double intersectTol = System.Math.Max(docTol * 5.0, 1e-3);
        double warningTol = System.Math.Max(docTol * 0.1, 1e-6);

        if (hasMultiGen)
        {
            return ResolveMultiGenTopology(
                doc, def, hasRail2, intersectTol, warningTol, out topology, out error);
        }

        Curve? g1Crv = null, g2Crv = null, r1Crv = null, r2Crv = null;
        try
        {
            if (!TryExtractChainCurve(doc, def.Gen1Segments, "Gen 1", out g1Crv, out error))
                return false;
            if (!TryExtractChainCurve(doc, def.Rail1Segments, "Rail 1", out r1Crv, out error))
                return false;
            if (hasGen2 && !TryExtractChainCurve(doc, def.Gen2Segments, "Gen 2", out g2Crv, out error))
                return false;
            if (hasRail2 && !TryExtractChainCurve(doc, def.Rail2Segments, "Rail 2", out r2Crv, out error))
                return false;

            if (!hasRail2 && !hasGen2)
            {
                return Resolve1G1R(
                    def, g1Crv!, r1Crv!, intersectTol, warningTol, out topology, out error);
            }

            if (!hasRail2 && hasGen2)
            {
                return Resolve2G1R(
                    def, g1Crv!, g2Crv!, r1Crv!, intersectTol, warningTol, out topology, out error);
            }

            if (hasRail2 && !hasGen2)
            {
                return Resolve1G2R(
                    def, g1Crv!, r1Crv!, r2Crv!, intersectTol, warningTol, out topology, out error);
            }

            return Resolve2G2R(
                def, g1Crv!, g2Crv!, r1Crv!, r2Crv!, intersectTol, warningTol, out topology, out error);
        }
        finally
        {
            g1Crv?.Dispose();
            g2Crv?.Dispose();
            r1Crv?.Dispose();
            r2Crv?.Dispose();
        }
    }

    private static bool Resolve1G1R(
        RailDefinition def,
        Curve g1,
        Curve r1,
        double intersectTol,
        double warningTol,
        out RailResolvedTopology? topology,
        out string? error)
    {
        error = null;
        CurveMatch m = ComputeBestMatch(g1, r1, intersectTol);

        bool flipG1 = m.FracA > 0.5;
        double g1AttachV = flipG1 ? 1.0 - m.FracA : m.FracA;
        if (g1AttachV < 0.02) g1AttachV = 0.0;

        bool flipR1 = m.FracB > 0.5;
        double r1AttachU = flipR1 ? 1.0 - m.FracB : m.FracB;
        if (r1AttachU < 0.02) r1AttachU = 0.0;

        var specG1 = BuildEdgeSpec(0, def.Gen1Segments, g1, flipG1 ? 1.0 : 0.0, flipG1 ? 0.0 : 1.0);
        var specR1 = BuildEdgeSpec(2, def.Rail1Segments, r1, flipR1 ? 1.0 : 0.0, flipR1 ? 0.0 : 1.0);

        var warnings = new List<RailCornerWarning>(1);
        if (m.Gap > warningTol)
            warnings.Add(new RailCornerWarning(m.Point, m.Gap, "Gen 1 / Rail 1"));

        Point3d centroid = 0.5 * (specG1.Midpoint + specR1.Midpoint);
        topology = new RailResolvedTopology
        {
            Gen1 = specG1,
            Rail1 = specR1,
            MonoGen1AttachV = g1AttachV,
            MonoRail1AttachU = r1AttachU,
            Centroid = centroid,
            CornerWarnings = warnings.ToArray(),
            MaxCornerGap = m.Gap
        };
        return true;
    }

    private static bool Resolve2G1R(
        RailDefinition def,
        Curve g1,
        Curve g2,
        Curve r1,
        double intersectTol,
        double warningTol,
        out RailResolvedTopology? topology,
        out string? error)
    {
        topology = null;
        error = null;

        CurveMatch m1 = ComputeBestMatch(g1, r1, intersectTol);
        CurveMatch m2 = ComputeBestMatch(g2, r1, intersectTol);

        if (System.Math.Abs(m2.FracB - m1.FracB) < 0.01)
        {
            error = "Gen 1 and Gen 2 attach at the same location on Rail 1.";
            return false;
        }

        // Rail 1 runs from Gen 1 attachment -> Gen 2 attachment (u: 0 -> 1).
        var specR1 = BuildEdgeSpec(2, def.Rail1Segments, r1, m1.FracB, m2.FracB);

        bool flipG1 = m1.FracA > 0.5;
        double g1AttachV = flipG1 ? 1.0 - m1.FracA : m1.FracA;
        if (g1AttachV < 0.02) g1AttachV = 0.0;
        var specG1 = BuildEdgeSpec(0, def.Gen1Segments, g1, flipG1 ? 1.0 : 0.0, flipG1 ? 0.0 : 1.0);

        // Orient Gen 2 so its attachment is near v=0 and its free end aligns with Gen 1 (avoiding 180-deg twist).
        bool flipG2 = m2.FracA > 0.5;
        double g2AttachV = flipG2 ? 1.0 - m2.FracA : m2.FracA;
        if (g2AttachV < 0.02) g2AttachV = 0.0;

        // If both are interior-attached, match chord direction to Gen 1 so the sweep does not twist 180 deg.
        if (g2AttachV > 0.15 && g2AttachV < 0.85)
        {
            Vector3d g1Chord = (flipG1 ? g1.PointAtStart - g1.PointAtEnd : g1.PointAtEnd - g1.PointAtStart);
            Vector3d g2Chord = (flipG2 ? g2.PointAtStart - g2.PointAtEnd : g2.PointAtEnd - g2.PointAtStart);
            if (g1Chord * g2Chord < 0.0)
            {
                flipG2 = !flipG2;
                g2AttachV = flipG2 ? 1.0 - m2.FracA : m2.FracA;
            }
        }

        var specG2 = BuildEdgeSpec(1, def.Gen2Segments, g2, flipG2 ? 1.0 : 0.0, flipG2 ? 0.0 : 1.0);

        var warnings = new List<RailCornerWarning>(2);
        if (m1.Gap > warningTol) warnings.Add(new RailCornerWarning(m1.Point, m1.Gap, "Gen 1 / Rail 1"));
        if (m2.Gap > warningTol) warnings.Add(new RailCornerWarning(m2.Point, m2.Gap, "Gen 2 / Rail 1"));

        Point3d centroid = (specG1.Midpoint + specG2.Midpoint + specR1.Midpoint) / 3.0;
        topology = new RailResolvedTopology
        {
            Gen1 = specG1,
            Gen2 = specG2,
            Rail1 = specR1,
            MonoGen1AttachV = g1AttachV,
            MonoGen2AttachV = g2AttachV,
            Centroid = centroid,
            CornerWarnings = warnings.ToArray(),
            MaxCornerGap = System.Math.Max(m1.Gap, m2.Gap)
        };
        return true;
    }

    private static bool Resolve1G2R(
        RailDefinition def,
        Curve g1,
        Curve r1,
        Curve r2,
        double intersectTol,
        double warningTol,
        out RailResolvedTopology? topology,
        out string? error)
    {
        topology = null;
        error = null;

        CurveMatch mR1 = ComputeBestMatch(g1, r1, intersectTol);
        CurveMatch mR2 = ComputeBestMatch(g1, r2, intersectTol);

        double maxCurveLen = System.Math.Max(g1.GetLength(), System.Math.Max(r1.GetLength(), r2.GetLength()));
        double hardGapLimit = System.Math.Max(intersectTol * 100.0, maxCurveLen * 0.25);

        if (mR1.Gap > hardGapLimit)
        {
            error = $"Gen 1 and Rail 1 do not intersect (gap = {mR1.Gap:F4}).";
            return false;
        }
        if (mR2.Gap > hardGapLimit)
        {
            error = $"Gen 1 and Rail 2 do not intersect (gap = {mR2.Gap:F4}).";
            return false;
        }
        if (System.Math.Abs(mR2.FracA - mR1.FracA) < 0.01)
        {
            error = "Rail 1 and Rail 2 intersect Gen 1 at the same point.";
            return false;
        }

        // Gen 1 runs strictly from Rail 1 intersection -> Rail 2 intersection (v: 0 -> 1).
        var specG1 = BuildEdgeSpec(0, def.Gen1Segments, g1, mR1.FracA, mR2.FracA);

        // Rail 1 starts at Gen 1 intersection and runs toward its farther endpoint.
        double r1Start = mR1.FracB;
        double r1End = (1.0 - r1Start) >= r1Start ? 1.0 : 0.0;
        var specR1 = BuildEdgeSpec(2, def.Rail1Segments, r1, r1Start, r1End);

        // Rail 2 starts at Gen 1 intersection and runs toward the endpoint best aligned with Rail 1's direction.
        double r2Start = mR2.FracB;
        double r2End = ChooseAlignedRailEnd(r1, r1Start, r1End, r2, r2Start);
        var specR2 = BuildEdgeSpec(3, def.Rail2Segments, r2, r2Start, r2End);

        var warnings = new List<RailCornerWarning>(2);
        if (mR1.Gap > warningTol) warnings.Add(new RailCornerWarning(mR1.Point, mR1.Gap, "Gen 1 / Rail 1"));
        if (mR2.Gap > warningTol) warnings.Add(new RailCornerWarning(mR2.Point, mR2.Gap, "Gen 1 / Rail 2"));

        Point3d centroid = (specG1.Midpoint + specR1.Midpoint + specR2.Midpoint) / 3.0;
        topology = new RailResolvedTopology
        {
            Gen1 = specG1,
            Rail1 = specR1,
            Rail2 = specR2,
            Centroid = centroid,
            CornerWarnings = warnings.ToArray(),
            MaxCornerGap = System.Math.Max(mR1.Gap, mR2.Gap)
        };
        return true;
    }

    private static bool Resolve2G2R(
        RailDefinition def,
        Curve g1,
        Curve g2,
        Curve r1,
        Curve r2,
        double intersectTol,
        double warningTol,
        out RailResolvedTopology? topology,
        out string? error)
    {
        topology = null;
        error = null;

        CurveMatch c00 = ComputeBestMatch(g1, r1, intersectTol); // (Gen1, Rail1)
        CurveMatch c10 = ComputeBestMatch(g2, r1, intersectTol); // (Gen2, Rail1)
        CurveMatch c01 = ComputeBestMatch(g1, r2, intersectTol); // (Gen1, Rail2)
        CurveMatch c11 = ComputeBestMatch(g2, r2, intersectTol); // (Gen2, Rail2)

        double maxLen = System.Math.Max(
            System.Math.Max(g1.GetLength(), g2.GetLength()),
            System.Math.Max(r1.GetLength(), r2.GetLength()));
        double hardGapLimit = System.Math.Max(intersectTol * 100.0, maxLen * 0.25);

        if (c00.Gap > hardGapLimit) { error = $"Gen 1 and Rail 1 do not intersect (gap = {c00.Gap:F4})."; return false; }
        if (c10.Gap > hardGapLimit) { error = $"Gen 2 and Rail 1 do not intersect (gap = {c10.Gap:F4})."; return false; }
        if (c01.Gap > hardGapLimit) { error = $"Gen 1 and Rail 2 do not intersect (gap = {c01.Gap:F4})."; return false; }
        if (c11.Gap > hardGapLimit) { error = $"Gen 2 and Rail 2 do not intersect (gap = {c11.Gap:F4})."; return false; }

        if (System.Math.Abs(c01.FracA - c00.FracA) < 0.01) { error = "Gen 1 span between Rail 1 and Rail 2 is degenerate."; return false; }
        if (System.Math.Abs(c11.FracA - c10.FracA) < 0.01) { error = "Gen 2 span between Rail 1 and Rail 2 is degenerate."; return false; }
        if (System.Math.Abs(c10.FracB - c00.FracB) < 0.01) { error = "Rail 1 span between Gen 1 and Gen 2 is degenerate."; return false; }
        if (System.Math.Abs(c11.FracB - c01.FracB) < 0.01) { error = "Rail 2 span between Gen 1 and Gen 2 is degenerate."; return false; }

        var specG1 = BuildEdgeSpec(0, def.Gen1Segments, g1, c00.FracA, c01.FracA);
        var specG2 = BuildEdgeSpec(1, def.Gen2Segments, g2, c10.FracA, c11.FracA);
        var specR1 = BuildEdgeSpec(2, def.Rail1Segments, r1, c00.FracB, c10.FracB);
        var specR2 = BuildEdgeSpec(3, def.Rail2Segments, r2, c01.FracB, c11.FracB);

        var warnings = new List<RailCornerWarning>(4);
        if (c00.Gap > warningTol) warnings.Add(new RailCornerWarning(c00.Point, c00.Gap, "Gen 1 / Rail 1"));
        if (c10.Gap > warningTol) warnings.Add(new RailCornerWarning(c10.Point, c10.Gap, "Gen 2 / Rail 1"));
        if (c01.Gap > warningTol) warnings.Add(new RailCornerWarning(c01.Point, c01.Gap, "Gen 1 / Rail 2"));
        if (c11.Gap > warningTol) warnings.Add(new RailCornerWarning(c11.Point, c11.Gap, "Gen 2 / Rail 2"));

        double maxGap = System.Math.Max(System.Math.Max(c00.Gap, c10.Gap), System.Math.Max(c01.Gap, c11.Gap));
        Point3d centroid = 0.25 * (specG1.Midpoint + specG2.Midpoint + specR1.Midpoint + specR2.Midpoint);

        topology = new RailResolvedTopology
        {
            Gen1 = specG1,
            Gen2 = specG2,
            Rail1 = specR1,
            Rail2 = specR2,
            Centroid = centroid,
            CornerWarnings = warnings.ToArray(),
            MaxCornerGap = maxGap
        };
        return true;
    }

    private static bool ResolveMultiGenTopology(
        RhinoDoc doc,
        RailDefinition def,
        bool hasRail2,
        double intersectTol,
        double warningTol,
        out RailResolvedTopology? topology,
        out string? error)
    {
        topology = null;
        error = null;

        int intCount = def.InteriorGenSegments.Count;
        int totalGens = intCount + 2;
        var allGenSegs = new List<BoundarySegmentRef>[totalGens];
        allGenSegs[0] = def.Gen1Segments;
        for (int m = 0; m < intCount; m++)
            allGenSegs[m + 1] = def.InteriorGenSegments[m];
        allGenSegs[totalGens - 1] = def.Gen2Segments;

        var genCurves = new Curve?[totalGens];
        Curve? r1Crv = null, r2Crv = null;
        try
        {
            for (int k = 0; k < totalGens; k++)
            {
                if (!TryExtractChainCurve(doc, allGenSegs[k], $"Gen {k + 1}", out genCurves[k], out error))
                    return false;
            }
            if (!TryExtractChainCurve(doc, def.Rail1Segments, "Rail 1", out r1Crv, out error))
                return false;
            if (hasRail2 && !TryExtractChainCurve(doc, def.Rail2Segments, "Rail 2", out r2Crv, out error))
                return false;

            return hasRail2
                ? ResolveMultiGenBiRail(def, allGenSegs, genCurves!, r1Crv!, r2Crv!, intersectTol, warningTol, out topology, out error)
                : ResolveMultiGenMonoRail(def, allGenSegs, genCurves!, r1Crv!, intersectTol, warningTol, out topology, out error);
        }
        finally
        {
            for (int k = 0; k < totalGens; k++)
                genCurves[k]?.Dispose();
            r1Crv?.Dispose();
            r2Crv?.Dispose();
        }
    }

    private static bool ResolveMultiGenMonoRail(
        RailDefinition def,
        List<BoundarySegmentRef>[] allGenSegs,
        Curve[] genCurves,
        Curve r1,
        double intersectTol,
        double warningTol,
        out RailResolvedTopology? topology,
        out string? error)
    {
        topology = null;
        error = null;

        int kCount = genCurves.Length;
        var matches = new CurveMatch[kCount];
        var order = new int[kCount];
        for (int i = 0; i < kCount; i++)
        {
            matches[i] = ComputeBestMatch(genCurves[i], r1, intersectTol);
            order[i] = i;
        }

        // Preserve overall travel direction from first picked to last picked generation curve.
        bool ascending = matches[kCount - 1].FracB >= matches[0].FracB;
        Array.Sort(order, (a, b) => ascending
            ? matches[a].FracB.CompareTo(matches[b].FracB)
            : matches[b].FracB.CompareTo(matches[a].FracB));

        bool wasReordered = false;
        for (int i = 0; i < kCount; i++)
        {
            if (order[i] != i)
            {
                wasReordered = true;
                break;
            }
        }

        for (int i = 0; i < kCount - 1; i++)
        {
            if (System.Math.Abs(matches[order[i + 1]].FracB - matches[order[i]].FracB) < 0.005)
            {
                error = $"Gen {order[i] + 1} and Gen {order[i + 1] + 1} attach at the same location on Rail 1.";
                return false;
            }
        }

        double startB = matches[order[0]].FracB;
        double endB = matches[order[kCount - 1]].FracB;
        double spanB = endB - startB;
        var specR1 = BuildEdgeSpec(2, def.Rail1Segments, r1, startB, endB);

        var specs = new ResolvedRailEdgeSpec[kCount];
        var attachVs = new double[kCount];
        var warnings = new List<RailCornerWarning>(kCount);
        double maxGap = 0.0;
        Point3d centroidSum = specR1.Midpoint;
        Vector3d prevChord = Vector3d.Unset;

        for (int i = 0; i < kCount; i++)
        {
            int idx = order[i];
            Curve g = genCurves[idx];
            CurveMatch m = matches[idx];

            bool flipG = m.FracA > 0.5;
            double attachV = flipG ? 1.0 - m.FracA : m.FracA;
            if (attachV < 0.02) attachV = 0.0;

            if (i > 0 && prevChord.IsValid && attachV > 0.15 && attachV < 0.85)
            {
                Vector3d curChord = flipG ? g.PointAtStart - g.PointAtEnd : g.PointAtEnd - g.PointAtStart;
                if (prevChord * curChord < 0.0)
                {
                    flipG = !flipG;
                    attachV = flipG ? 1.0 - m.FracA : m.FracA;
                }
            }

            prevChord = flipG ? g.PointAtStart - g.PointAtEnd : g.PointAtEnd - g.PointAtStart;
            int slotIdx = i == 0 ? 0 : (i == kCount - 1 ? 1 : -1);
            specs[i] = BuildEdgeSpec(slotIdx, allGenSegs[idx], g, flipG ? 1.0 : 0.0, flipG ? 0.0 : 1.0);
            attachVs[i] = attachV;
            centroidSum += specs[i].Midpoint;

            maxGap = System.Math.Max(maxGap, m.Gap);
            if (m.Gap > warningTol)
                warnings.Add(new RailCornerWarning(m.Point, m.Gap, $"Gen {i + 1} / Rail 1"));
        }

        var interiorSpecs = new ResolvedInteriorGenSpec[kCount - 2];
        for (int m = 0; m < kCount - 2; m++)
        {
            double fracB = matches[order[m + 1]].FracB;
            double uOnRail = System.Math.Clamp((fracB - startB) / spanB, 0.0, 1.0);
            interiorSpecs[m] = new ResolvedInteriorGenSpec(specs[m + 1], uOnRail, uOnRail, uOnRail, attachVs[m + 1]);
        }

        topology = new RailResolvedTopology
        {
            Gen1 = specs[0],
            Gen2 = specs[kCount - 1],
            Rail1 = specR1,
            InteriorGens = interiorSpecs,
            WasReordered = wasReordered,
            MonoGen1AttachV = attachVs[0],
            MonoGen2AttachV = attachVs[kCount - 1],
            Centroid = centroidSum / (kCount + 1),
            CornerWarnings = warnings.ToArray(),
            MaxCornerGap = maxGap
        };
        return true;
    }

    private static bool ResolveMultiGenBiRail(
        RailDefinition def,
        List<BoundarySegmentRef>[] allGenSegs,
        Curve[] genCurves,
        Curve r1,
        Curve r2,
        double intersectTol,
        double warningTol,
        out RailResolvedTopology? topology,
        out string? error)
    {
        topology = null;
        error = null;

        int kCount = genCurves.Length;
        double maxLen = System.Math.Max(r1.GetLength(), r2.GetLength());
        for (int i = 0; i < kCount; i++)
            maxLen = System.Math.Max(maxLen, genCurves[i].GetLength());
        double hardGapLimit = System.Math.Max(intersectTol * 100.0, maxLen * 0.25);

        var m1 = new CurveMatch[kCount];
        var m2 = new CurveMatch[kCount];
        var order = new int[kCount];

        for (int i = 0; i < kCount; i++)
        {
            m1[i] = ComputeBestMatch(genCurves[i], r1, intersectTol);
            m2[i] = ComputeBestMatch(genCurves[i], r2, intersectTol);
            if (m1[i].Gap > hardGapLimit) { error = $"Gen {i + 1} and Rail 1 do not intersect (gap = {m1[i].Gap:F4})."; return false; }
            if (m2[i].Gap > hardGapLimit) { error = $"Gen {i + 1} and Rail 2 do not intersect (gap = {m2[i].Gap:F4})."; return false; }
            if (System.Math.Abs(m2[i].FracA - m1[i].FracA) < 0.01) { error = $"Gen {i + 1} span between Rail 1 and Rail 2 is degenerate."; return false; }
            order[i] = i;
        }

        // Sort generation curves along Rail 1 (preserving overall first->last picked direction).
        bool ascR1 = m1[kCount - 1].FracB >= m1[0].FracB;
        Array.Sort(order, (a, b) => ascR1
            ? m1[a].FracB.CompareTo(m1[b].FracB)
            : m1[b].FracB.CompareTo(m1[a].FracB));

        bool wasReordered = false;
        for (int i = 0; i < kCount; i++)
        {
            if (order[i] != i)
            {
                wasReordered = true;
                break;
            }
        }

        // Verify distinct stations along Rail 1 and Rail 2, plus strict monotonicity on Rail 2.
        for (int i = 0; i < kCount - 1; i++)
        {
            if (System.Math.Abs(m1[order[i + 1]].FracB - m1[order[i]].FracB) < 0.005)
            {
                error = $"Gen {order[i] + 1} and Gen {order[i + 1] + 1} meet Rail 1 at the same point.";
                return false;
            }
            if (System.Math.Abs(m2[order[i + 1]].FracB - m2[order[i]].FracB) < 0.005)
            {
                error = $"Gen {order[i] + 1} and Gen {order[i + 1] + 1} meet Rail 2 at the same point.";
                return false;
            }
        }

        bool ascR2 = m2[order[kCount - 1]].FracB >= m2[order[0]].FracB;
        for (int i = 0; i < kCount - 1; i++)
        {
            double d2 = m2[order[i + 1]].FracB - m2[order[i]].FracB;
            if ((ascR2 && d2 <= 0.0) || (!ascR2 && d2 >= 0.0))
            {
                error = "Generation curves cross or reverse order between Rail 1 and Rail 2.";
                return false;
            }
        }

        // Check adjacent trimmed generation sub-curves for interior intersections between the two rails.
        var trimmedSubs = new Curve?[kCount];
        try
        {
            for (int i = 0; i < kCount; i++)
            {
                int idx = order[i];
                Curve g = genCurves[idx];
                double f0 = System.Math.Min(m1[idx].FracA, m2[idx].FracA);
                double f1 = System.Math.Max(m1[idx].FracA, m2[idx].FracA);
                if (!g.NormalizedLengthParameter(f0, out double t0)) t0 = g.Domain.ParameterAt(f0);
                if (!g.NormalizedLengthParameter(f1, out double t1)) t1 = g.Domain.ParameterAt(f1);
                trimmedSubs[i] = t1 > t0 + 1e-9 ? g.Trim(t0, t1) : g.DuplicateCurve();
            }

            for (int i = 0; i < kCount - 1; i++)
            {
                if (trimmedSubs[i] is null || trimmedSubs[i + 1] is null)
                    continue;
                var events = Intersection.CurveCurve(trimmedSubs[i], trimmedSubs[i + 1], intersectTol, intersectTol);
                if (events is null)
                    continue;

                for (int e = 0; e < events.Count; e++)
                {
                    var ev = events[e];
                    if (!ev.IsPoint) continue;
                    double fa = GetNormalizedLengthFraction(trimmedSubs[i]!, ev.ParameterA);
                    double fb = GetNormalizedLengthFraction(trimmedSubs[i + 1]!, ev.ParameterB);
                    if (fa > 0.02 && fa < 0.98 && fb > 0.02 && fb < 0.98 && ev.PointA.DistanceTo(ev.PointB) <= intersectTol)
                    {
                        error = "Adjacent generation curves intersect between Rail 1 and Rail 2.";
                        return false;
                    }
                }
            }
        }
        finally
        {
            for (int i = 0; i < kCount; i++)
                trimmedSubs[i]?.Dispose();
        }

        double r1Start = m1[order[0]].FracB;
        double r1End = m1[order[kCount - 1]].FracB;
        double r2Start = m2[order[0]].FracB;
        double r2End = m2[order[kCount - 1]].FracB;

        var specR1 = BuildEdgeSpec(2, def.Rail1Segments, r1, r1Start, r1End);
        var specR2 = BuildEdgeSpec(3, def.Rail2Segments, r2, r2Start, r2End);

        var specs = new ResolvedRailEdgeSpec[kCount];
        var warnings = new List<RailCornerWarning>(kCount * 2);
        double maxGap = 0.0;
        Point3d centroidSum = specR1.Midpoint + specR2.Midpoint;

        for (int i = 0; i < kCount; i++)
        {
            int idx = order[i];
            int slotIdx = i == 0 ? 0 : (i == kCount - 1 ? 1 : -1);
            specs[i] = BuildEdgeSpec(slotIdx, allGenSegs[idx], genCurves[idx], m1[idx].FracA, m2[idx].FracA);
            centroidSum += specs[i].Midpoint;

            maxGap = System.Math.Max(maxGap, System.Math.Max(m1[idx].Gap, m2[idx].Gap));
            if (m1[idx].Gap > warningTol) warnings.Add(new RailCornerWarning(m1[idx].Point, m1[idx].Gap, $"Gen {i + 1} / Rail 1"));
            if (m2[idx].Gap > warningTol) warnings.Add(new RailCornerWarning(m2[idx].Point, m2[idx].Gap, $"Gen {i + 1} / Rail 2"));
        }

        double r1Span = r1End - r1Start;
        double r2Span = r2End - r2Start;
        var interiorSpecs = new ResolvedInteriorGenSpec[kCount - 2];
        for (int m = 0; m < kCount - 2; m++)
        {
            int idx = order[m + 1];
            double uR1 = System.Math.Clamp((m1[idx].FracB - r1Start) / r1Span, 0.0, 1.0);
            double uR2 = System.Math.Clamp((m2[idx].FracB - r2Start) / r2Span, 0.0, 1.0);
            double uCanon = 0.5 * (uR1 + uR2);
            interiorSpecs[m] = new ResolvedInteriorGenSpec(specs[m + 1], uCanon, uR1, uR2, 0.0);
        }

        topology = new RailResolvedTopology
        {
            Gen1 = specs[0],
            Gen2 = specs[kCount - 1],
            Rail1 = specR1,
            Rail2 = specR2,
            InteriorGens = interiorSpecs,
            WasReordered = wasReordered,
            Centroid = centroidSum / (kCount + 2),
            CornerWarnings = warnings.ToArray(),
            MaxCornerGap = maxGap
        };
        return true;
    }

    /// <summary>
    /// Applies a normalized sub-range <c>[subStart, subEnd]</c> along an already-oriented
    /// <see cref="ResolvedRailEdgeSpec"/> without mutating the parent topology.
    /// </summary>
    public static ResolvedRailEdgeSpec ApplySubRange(
        ResolvedRailEdgeSpec baseSpec,
        Curve fullBaseCurve,
        double subStart,
        double subEnd)
    {
        double s0 = System.Math.Clamp(subStart, 0.0, 0.98);
        double s1 = System.Math.Clamp(subEnd, s0 + 0.02, 1.0);
        if (s0 <= 1e-4 && s1 >= 1.0 - 1e-4)
            return baseSpec;

        double span = baseSpec.RangeEnd - baseSpec.RangeStart;
        double startFrac = baseSpec.FlipDirection
            ? baseSpec.RangeEnd - s0 * span
            : baseSpec.RangeStart + s0 * span;
        double endFrac = baseSpec.FlipDirection
            ? baseSpec.RangeEnd - s1 * span
            : baseSpec.RangeStart + s1 * span;

        return BuildEdgeSpec(baseSpec.SlotIndex, baseSpec.Segments, fullBaseCurve, startFrac, endFrac);
    }

    /// <summary>
    /// Probes initial U/V degree and span counts from resolved Rail boundaries (Rails govern U; Gens govern V).
    /// </summary>
    public static void ProbeInitialStructure(
        RhinoDoc doc,
        RailResolvedTopology topology,
        out int initialUDegree,
        out int initialUSpans,
        out int initialVDegree,
        out int initialVSpans)
    {
        ProbeAxisStructure(doc, topology.Rail1, topology.Rail2, out initialUDegree, out initialUSpans);
        ProbeAxisStructure(doc, topology.Gen1, topology.Gen2, out initialVDegree, out initialVSpans);

        if (topology.InteriorGens.Length > 0)
        {
            for (int m = 0; m < topology.InteriorGens.Length; m++)
            {
                ProbeAxisStructure(doc, topology.InteriorGens[m].Edge, null, out int dInt, out int spInt);
                initialVDegree = System.Math.Clamp(System.Math.Max(initialVDegree, dInt), 1, 9);
                initialVSpans = System.Math.Clamp(System.Math.Max(initialVSpans, spInt), 1, SingleSpanBlendSolver.MaxExplicitSpans);
            }
        }
    }

    private static void ProbeAxisStructure(
        RhinoDoc doc,
        ResolvedRailEdgeSpec primary,
        ResolvedRailEdgeSpec? secondary,
        out int degree,
        out int spans)
    {
        degree = 5;
        spans = 1;

        var specs = secondary.HasValue ? new[] { primary, secondary.Value } : new[] { primary };
        int maxDeg = 0;
        int maxSpans = 1;
        bool anyMultiSeg = false;

        foreach (var spec in specs)
        {
            if (spec.Segments.Count > 1)
            {
                anyMultiSeg = true;
                maxSpans = System.Math.Max(maxSpans, spec.Segments.Count);
            }

            try
            {
                foreach (var seg in spec.Segments)
                {
                    using var ctx = RhinoEdgeSampler.SampleContextFromSegment(
                        doc, seg,
                        spec.Segments.Count == 1 ? spec.RangeStart : 0.0,
                        spec.Segments.Count == 1 ? spec.RangeEnd : 1.0,
                        spec.Segments.Count == 1 && spec.FlipDirection,
                        sampleCount: 3);

                    if (SingleSpanBlendSolver.TryGetBoundaryStructure(ctx.BoundaryInput, out int d, out int sp, out _))
                    {
                        maxDeg = System.Math.Max(maxDeg, d);
                        if (!anyMultiSeg)
                            maxSpans = System.Math.Max(maxSpans, sp);
                    }
                }
            }
            catch
            {
                // Retain safe defaults if probing fails.
            }
        }

        if (maxDeg > 0)
            degree = System.Math.Clamp(maxDeg, 1, 9);
        spans = System.Math.Clamp(maxSpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
    }

    private static double ChooseAlignedRailEnd(Curve r1, double r1Start, double r1End, Curve r2, double r2Start)
    {
        bool canFwd = (1.0 - r2Start) >= 0.02;
        bool canBwd = r2Start >= 0.02;
        if (canFwd && !canBwd) return 1.0;
        if (canBwd && !canFwd) return 0.0;

        Point3d p1S = PointAtNormLen(r1, r1Start);
        Point3d p1E = PointAtNormLen(r1, r1End);
        Vector3d dir1 = p1E - p1S;
        if (!dir1.Unitize())
            return (1.0 - r2Start) >= r2Start ? 1.0 : 0.0;

        Point3d p2S = PointAtNormLen(r2, r2Start);
        Vector3d dir2Fwd = r2.PointAtEnd - p2S;
        Vector3d dir2Bwd = r2.PointAtStart - p2S;
        dir2Fwd.Unitize();
        dir2Bwd.Unitize();

        return (dir1 * dir2Fwd) >= (dir1 * dir2Bwd) ? 1.0 : 0.0;
    }

    private static Point3d PointAtNormLen(Curve crv, double frac)
    {
        frac = System.Math.Clamp(frac, 0.0, 1.0);
        if (!crv.NormalizedLengthParameter(frac, out double t))
            t = crv.Domain.ParameterAt(frac);
        return crv.PointAt(t);
    }

    private static bool TryExtractChainCurve(
        RhinoDoc doc,
        List<BoundarySegmentRef> segs,
        string label,
        out Curve? curve,
        out string? error)
    {
        curve = null;
        error = null;

        var ordered = BoundaryChainSampler.OrderSegments(doc, segs, out Curve? joined);
        if (ordered.Count == 0 || joined is null || !joined.IsValid)
        {
            joined?.Dispose();
            error = $"Failed to extract geometry for {label}.";
            return false;
        }

        if (joined.GetLength() <= 1e-6)
        {
            joined.Dispose();
            error = $"{label} has zero length.";
            return false;
        }

        curve = joined;
        return true;
    }

    private static ResolvedRailEdgeSpec BuildEdgeSpec(
        int slotIndex,
        List<BoundarySegmentRef> segments,
        Curve curve,
        double startFrac,
        double endFrac)
    {
        bool flip = startFrac > endFrac;
        double r0 = flip ? endFrac : startFrac;
        double r1 = flip ? startFrac : endFrac;

        const double snapTol = 1e-4;
        if (r0 < snapTol) r0 = 0.0;
        if (r1 > 1.0 - snapTol) r1 = 1.0;
        if (r1 - r0 < 1e-4)
        {
            r0 = 0.0;
            r1 = 1.0;
        }

        bool isTrimmed = r0 > 0.0 || r1 < 1.0;
        double midFrac = 0.5 * (r0 + r1);
        Point3d midPt = PointAtNormLen(curve, midFrac);

        double sFrac = flip ? r1 : r0;
        double eFrac = flip ? r0 : r1;
        if (!curve.NormalizedLengthParameter(sFrac, out double tStart))
            tStart = curve.Domain.ParameterAt(sFrac);
        if (!curve.NormalizedLengthParameter(eFrac, out double tEnd))
            tEnd = curve.Domain.ParameterAt(eFrac);

        Vector3d sTan = curve.TangentAt(tStart);
        Vector3d eTan = curve.TangentAt(tEnd);
        if (flip)
        {
            sTan.Reverse();
            eTan.Reverse();
        }
        sTan.Unitize();
        eTan.Unitize();

        return new ResolvedRailEdgeSpec(
            SlotIndex: slotIndex,
            Segments: segments,
            RangeStart: r0,
            RangeEnd: r1,
            FlipDirection: flip,
            IsTrimmed: isTrimmed,
            Midpoint: midPt,
            StartTangent: sTan,
            EndTangent: eTan);
    }

    private static CurveMatch ComputeBestMatch(Curve curveA, Curve curveB, double intersectTol)
    {
        var events = Intersection.CurveCurve(curveA, curveB, intersectTol, intersectTol);
        if (events is { Count: > 0 })
        {
            bool found = false;
            double bestGap = double.MaxValue;
            double bestParamA = 0.0;
            double bestParamB = 0.0;
            Point3d bestPt = Point3d.Unset;

            for (int i = 0; i < events.Count; i++)
            {
                var ev = events[i];
                if (!ev.IsPoint)
                    continue;

                double gap = ev.PointA.DistanceTo(ev.PointB);
                if (!found || gap < bestGap)
                {
                    found = true;
                    bestGap = gap;
                    bestParamA = ev.ParameterA;
                    bestParamB = ev.ParameterB;
                    bestPt = 0.5 * (ev.PointA + ev.PointB);
                }
            }

            if (found)
            {
                return new CurveMatch(
                    bestParamA,
                    bestParamB,
                    GetNormalizedLengthFraction(curveA, bestParamA),
                    GetNormalizedLengthFraction(curveB, bestParamB),
                    bestPt,
                    bestGap);
            }
        }

        if (curveA.ClosestPoints(curveB, out Point3d ptA, out Point3d ptB) &&
            curveA.ClosestPoint(ptA, out double tA) &&
            curveB.ClosestPoint(ptB, out double tB))
        {
            return new CurveMatch(
                tA,
                tB,
                GetNormalizedLengthFraction(curveA, tA),
                GetNormalizedLengthFraction(curveB, tB),
                0.5 * (ptA + ptB),
                ptA.DistanceTo(ptB));
        }

        Point3d[] ptsA = [curveA.PointAtStart, curveA.PointAtEnd];
        double[] paramsA = [curveA.Domain.T0, curveA.Domain.T1];
        double[] fracsA = [0.0, 1.0];
        Point3d[] ptsB = [curveB.PointAtStart, curveB.PointAtEnd];
        double[] paramsB = [curveB.Domain.T0, curveB.Domain.T1];
        double[] fracsB = [0.0, 1.0];

        double minDist = double.MaxValue;
        int bi = 0, bj = 0;
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                double d = ptsA[i].DistanceTo(ptsB[j]);
                if (d < minDist)
                {
                    minDist = d;
                    bi = i;
                    bj = j;
                }
            }
        }

        return new CurveMatch(
            paramsA[bi], paramsB[bj], fracsA[bi], fracsB[bj],
            0.5 * (ptsA[bi] + ptsB[bj]), minDist);
    }

    private static double GetNormalizedLengthFraction(Curve curve, double t)
    {
        double tClamped = System.Math.Clamp(t, curve.Domain.T0, curve.Domain.T1);
        double totalLen = curve.GetLength();
        if (totalLen <= 1e-12)
            return curve.Domain.NormalizedParameterAt(tClamped);

        if (System.Math.Abs(tClamped - curve.Domain.T0) <= 1e-12) return 0.0;
        if (System.Math.Abs(tClamped - curve.Domain.T1) <= 1e-12) return 1.0;

        double subLen = curve.GetLength(new Interval(curve.Domain.T0, tClamped));
        return System.Math.Clamp(subLen / totalLen, 0.0, 1.0);
    }
}
