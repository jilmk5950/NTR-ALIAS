using System;
using System.Collections.Generic;
using System.Drawing;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Lightweight Rhino-agnostic station sample for rendering a boundary deviation comb (G0/G1/G2/G3).
/// </summary>
public readonly record struct DeviationCombStation(
    Point3d Position,
    Vector3d Direction,
    double Value,
    double Tolerance,
    string? PeakLabel = null);

/// <summary>
/// Visual configuration for <see cref="DeviationCombRenderer"/>.
/// </summary>
public sealed class DeviationCombOptions
{
    /// <summary>
    /// Multiplier converting station <see cref="DeviationCombStation.Value"/> into world spike length.
    /// When &lt;= 0, spikes auto-scale cleanly relative to <see cref="MaxDisplayHeight"/>.
    /// </summary>
    public double ScaleFactor { get; init; } = 0.0;

    /// <summary>Maximum world-space spike height cap so large errors never blow up the viewport.</summary>
    public double MaxDisplayHeight { get; init; } = 10.0;

    /// <summary>Minimum non-zero spike height so small visible deviations remain legible when above noise.</summary>
    public double MinDisplayHeight { get; init; } = 0.0;

    /// <summary>When true, draws a smooth envelope polyline connecting all comb spike tips.</summary>
    public bool DrawEnvelope { get; init; } = true;

    /// <summary>When true, draws a high-contrast callout dot at the maximum-deviation station.</summary>
    public bool DrawPeakTag { get; init; } = true;

    /// <summary>
    /// When true, suppresses the peak-deviation callout dot if the maximum deviation is already
    /// within tolerance (avoiding stamping a redundant green dot onto boundary corners/handles).
    /// </summary>
    public bool OnlyDrawPeakBadgeWhenExceedingTolerance { get; init; } = true;

    /// <summary>Optional override label for the peak-error tag (falls back to station's PeakLabel or formatted value).</summary>
    public string? PeakLabelOverride { get; init; }

    public int SpikeThickness { get; init; } = 2;
    public int EnvelopeThickness { get; init; } = 1;

    public Color PassColor { get; init; } = Color.FromArgb(45, 200, 95);
    public Color WarnColor { get; init; } = Color.FromArgb(245, 205, 40);
    public Color FailColor { get; init; } = Color.FromArgb(230, 58, 48);
    public Color EnvelopeColor { get; init; } = Color.FromArgb(215, 225, 235);
}

/// <summary>
/// Reusable viewport deviation-comb renderer for G0/G1/G2/G3 continuity diagnostics.
/// Renders threshold-colored spikes (Green &lt;= tol, Yellow &lt;= 2*tol, Red &gt; 2*tol),
/// an optional comb envelope polyline, and a peak-deviation callout dot.
/// </summary>
public static class DeviationCombRenderer
{
    public static readonly DeviationCombOptions DefaultOptions = new();

    /// <summary>
    /// Maps a scalar deviation value against tolerance into Green (&lt;= tol), Yellow (&lt;= 2*tol), or Red (&gt; 2*tol).
    /// </summary>
    public static Color EvaluateThresholdColor(double value, double tolerance, DeviationCombOptions? options = null)
    {
        var opts = options ?? DefaultOptions;
        double absVal = System.Math.Abs(value);
        double tol = System.Math.Max(tolerance, 1e-12);

        if (absVal <= tol)
            return opts.PassColor;
        if (absVal <= tol * 2.0)
            return opts.WarnColor;
        return opts.FailColor;
    }

    /// <summary>
    /// Draws a boundary deviation comb with threshold-colored spikes, comb envelope polyline,
    /// and a peak-error dot/tag at the maximum-deviation station.
    /// </summary>
    public static void DrawComb(
        DisplayPipeline display,
        IReadOnlyList<DeviationCombStation> stations,
        DeviationCombOptions? options = null)
    {
        if (stations is null || stations.Count == 0)
            return;

        var opts = options ?? DefaultOptions;
        double effectiveScale = ResolveEffectiveScale(stations, opts, out int peakIdx, out double maxAbsVal);
        if (peakIdx < 0)
            return;

        var passLines = new List<Line>(stations.Count);
        var warnLines = new List<Line>(stations.Count);
        var failLines = new List<Line>(stations.Count);
        var envelopePts = opts.DrawEnvelope ? new List<Point3d>(stations.Count) : null;

        Point3d peakTip = Point3d.Unset;
        Color peakColor = opts.PassColor;

        for (int i = 0; i < stations.Count; i++)
        {
            var st = stations[i];
            if (!st.Position.IsValid || !double.IsFinite(st.Value))
                continue;

            Vector3d dir = st.Direction;
            if (!dir.IsValid || !dir.Unitize())
                dir = Vector3d.ZAxis;

            double absVal = System.Math.Abs(st.Value);
            double height = ComputeSpikeHeight(absVal, effectiveScale, opts);
            double sign = st.Value < 0.0 ? -1.0 : 1.0;
            Point3d tip = st.Position + dir * (sign * height);

            if (height > 1e-9)
            {
                var line = new Line(st.Position, tip);
                double tol = System.Math.Max(st.Tolerance, 1e-12);
                if (absVal <= tol)
                    passLines.Add(line);
                else if (absVal <= tol * 2.0)
                    warnLines.Add(line);
                else
                    failLines.Add(line);
            }

            envelopePts?.Add(tip);

            if (i == peakIdx)
            {
                peakTip = tip;
                peakColor = EvaluateThresholdColor(st.Value, st.Tolerance, opts);
            }
        }

        if (passLines.Count > 0)
            display.DrawLines(passLines, opts.PassColor, opts.SpikeThickness);
        if (warnLines.Count > 0)
            display.DrawLines(warnLines, opts.WarnColor, opts.SpikeThickness);
        if (failLines.Count > 0)
            display.DrawLines(failLines, opts.FailColor, opts.SpikeThickness);

        if (envelopePts is { Count: >= 2 })
            display.DrawPolyline(envelopePts, opts.EnvelopeColor, opts.EnvelopeThickness);

        if (opts.DrawPeakTag && peakTip.IsValid && ConduitPrimitives.IsPointInFrontOfNearPlane(display.Viewport, peakTip))
        {
            var peakStation = stations[peakIdx];
            double peakTol = System.Math.Max(peakStation.Tolerance, 1e-12);
            if (!opts.OnlyDrawPeakBadgeWhenExceedingTolerance || maxAbsVal > peakTol)
            {
                string label = !string.IsNullOrEmpty(opts.PeakLabelOverride)
                    ? opts.PeakLabelOverride!
                    : (!string.IsNullOrEmpty(peakStation.PeakLabel)
                        ? peakStation.PeakLabel!
                        : $"{maxAbsVal:F4}");

                Color textColor = peakColor == opts.WarnColor ? Color.Black : Color.White;
                display.DrawPoint(peakTip, PointStyle.RoundControlPoint, 6, peakColor);
                display.DrawDot(peakTip, label, peakColor, textColor);
            }
        }
    }

    /// <summary>Expands a conduit bounding box to encompass all rendered comb tips.</summary>
    public static void IncludeInBoundingBox(
        ref BoundingBox bbox,
        IReadOnlyList<DeviationCombStation>? stations,
        DeviationCombOptions? options = null)
    {
        if (stations is null || stations.Count == 0)
            return;

        var opts = options ?? DefaultOptions;
        double effectiveScale = ResolveEffectiveScale(stations, opts, out _, out _);

        for (int i = 0; i < stations.Count; i++)
        {
            var st = stations[i];
            if (!st.Position.IsValid || !double.IsFinite(st.Value))
                continue;

            bbox.Union(st.Position);

            Vector3d dir = st.Direction;
            if (!dir.IsValid || !dir.Unitize())
                dir = Vector3d.ZAxis;

            double height = ComputeSpikeHeight(System.Math.Abs(st.Value), effectiveScale, opts);
            double sign = st.Value < 0.0 ? -1.0 : 1.0;
            Point3d tip = st.Position + dir * (sign * height);
            if (tip.IsValid)
                bbox.Union(tip);
        }
    }

    private static double ResolveEffectiveScale(
        IReadOnlyList<DeviationCombStation> stations,
        DeviationCombOptions opts,
        out int peakIndex,
        out double maxAbsValue)
    {
        peakIndex = -1;
        maxAbsValue = -1.0;
        double maxTol = 1e-6;

        for (int i = 0; i < stations.Count; i++)
        {
            var st = stations[i];
            if (!st.Position.IsValid || !double.IsFinite(st.Value))
                continue;

            double absVal = System.Math.Abs(st.Value);
            if (absVal > maxAbsValue)
            {
                maxAbsValue = absVal;
                peakIndex = i;
            }
            if (double.IsFinite(st.Tolerance) && st.Tolerance > maxTol)
                maxTol = st.Tolerance;
        }

        if (peakIndex < 0)
            return 0.0;

        if (opts.ScaleFactor > 0.0 && double.IsFinite(opts.ScaleFactor))
            return opts.ScaleFactor;

        // Auto-scale: map max(peak, 2*tol) cleanly to MaxDisplayHeight so passing combs stay proportional.
        double refDenom = System.Math.Max(maxAbsValue, maxTol * 2.0);
        return refDenom > 1e-12 ? opts.MaxDisplayHeight / refDenom : 0.0;
    }

    private static double ComputeSpikeHeight(double absValue, double scale, DeviationCombOptions opts)
    {
        if (absValue <= 1e-12 || scale <= 0.0)
            return 0.0;

        double raw = absValue * scale;
        double clamped = System.Math.Min(raw, System.Math.Max(opts.MaxDisplayHeight, 1e-4));
        if (opts.MinDisplayHeight > 0.0 && clamped < opts.MinDisplayHeight)
            clamped = opts.MinDisplayHeight;
        return clamped;
    }
}
