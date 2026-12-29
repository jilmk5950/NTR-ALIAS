using System;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Rail;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.ApplicationSettings;
using Rhino.Commands;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for Alias-style Rail viewport interaction:
/// - Left-drag on Curve Segments blue sliding arrows trims Rail/Gen arc-length ranges with Rhino Osnap (Alt disables)
/// - Left-click on any active boundary continuity pill tag cycles continuity
/// - Hover highlights hovered range arrows, boundary pills, curves, and Warning Arrows
/// - Right-click on a corner Warning Arrow prints the exact boundary gap to the command line
/// - Quick right-click (&lt; 5px) elsewhere confirms and commits without interfering with right-drag orbit/pan
/// </summary>
public sealed class RailMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly CurveDragOsnapHelper _osnapHelper = new();
    private readonly RhinoDoc _doc;
    private readonly RailDisplayConduit _conduit;
    private readonly Func<RailDefinition> _getDefinition;
    private readonly Action<RailDefinition, bool> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private RailRangeHandleKind _draggingHandle = RailRangeHandleKind.None;
    private RightClickConfirmTracker _rightClick;
    private bool _rightClickHandledByWarning;

    public RailMouseCallback(
        RhinoDoc doc,
        RailDisplayConduit conduit,
        Func<RailDefinition> getDefinition,
        Action<RailDefinition, bool> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _doc = doc ?? throw new ArgumentNullException(nameof(doc));
        _conduit = conduit ?? throw new ArgumentNullException(nameof(conduit));
        _getDefinition = getDefinition ?? throw new ArgumentNullException(nameof(getDefinition));
        _onDefinitionEdited = onDefinitionEdited ?? throw new ArgumentNullException(nameof(onDefinitionEdited));
        _onDragCompleted = onDragCompleted ?? throw new ArgumentNullException(nameof(onDragCompleted));
        _onConfirmRequested = onConfirmRequested ?? throw new ArgumentNullException(nameof(onConfirmRequested));
        _onRedrawRequested = onRedrawRequested ?? throw new ArgumentNullException(nameof(onRedrawRequested));
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseDown(e);
            if (e.View is null)
                return;

            var vp = e.View.ActiveViewport;

            if (e.MouseButton == MouseButton.Right)
            {
                _rightClickHandledByWarning = false;
                if (!Command.InCommand() && !e.ShiftKeyDown && !e.CtrlKeyDown && _draggingHandle == RailRangeHandleKind.None)
                {
                    if (_conduit.TryHitTestWarningArrow(
                            vp,
                            e.ViewportPoint.X,
                            e.ViewportPoint.Y,
                            out int warnIdx,
                            out RailCornerWarning warn))
                    {
                        _rightClickHandledByWarning = true;
                        e.Cancel = true;
                        _conduit.InspectedWarningIndex = warnIdx;
                        _onRedrawRequested();
                        RhinoApp.WriteLine($"FreeformRail Corner Warning ({warn.Label}): boundary gap = {warn.Gap:F5}");
                        return;
                    }

                    _rightClick.Begin(e.ViewportPoint);
                }
                return;
            }

            if (e.MouseButton != MouseButton.Left || Command.InCommand())
                return;

            // Priority 1: Curve Segments sliding double arrows (1-Gen mode)
            var rangeHit = HitTestRangeHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y, out int slotIndex);
            if (rangeHit != RailRangeHandleKind.None && slotIndex >= 0)
            {
                Curve? fullCrv = _conduit.Output?.FullRangeCurves is { } fcs && slotIndex < fcs.Length ? fcs[slotIndex] : null;
                if (fullCrv is not null)
                {
                    _draggingHandle = rangeHit;
                    _conduit.ActiveRangeHandle = rangeHit;
                    _conduit.HoveredRangeHandle = rangeHit;
                    _conduit.InspectedWarningIndex = -1;
                    _osnapHelper.BuildCandidates(_doc, fullCrv, byArcLength: true);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;
                }
            }

            // Priority 2: Boundary continuity pills
            int hitSlot = HitTestBoundaryPills(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (hitSlot < 0)
            {
                if (_conduit.InspectedWarningIndex >= 0)
                {
                    _conduit.InspectedWarningIndex = -1;
                    _onRedrawRequested();
                }
                return;
            }

            var def = _getDefinition();
            if (!def.Parameters.IsBoundaryActive(hitSlot))
                return;

            bool hasSurface = _conduit.Output?.BoundaryHasSurface[hitSlot] ?? def.BoundaryHasSupportSurface(hitSlot);
            var settings = def.Parameters.GetBoundary(hitSlot);
            var nextCont = CycleContinuity(settings.Continuity, hasSurface);

            def.Parameters = def.Parameters.WithBoundary(hitSlot, settings with { Continuity = nextCont });
            _conduit.HoveredSlotIndex = hitSlot;
            _conduit.InspectedWarningIndex = -1;

            e.Cancel = true;
            _onDefinitionEdited(def, false);
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's native MouseCallback.
        }
    }

    protected override void OnMouseMove(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseMove(e);
            if (e.View is null)
                return;

            _rightClick.TrackMove(e.ViewportPoint);

            if (Command.InCommand())
                return;

            var vp = e.View.ActiveViewport;
            if (_draggingHandle != RailRangeHandleKind.None)
            {
                HandleRangeDragMove(e, vp);
                e.Cancel = true;
                return;
            }

            if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                return;
            _hoverThrottle.Restart();

            var hoveredRange = HitTestRangeHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y, out _);
            int hovered = hoveredRange == RailRangeHandleKind.None
                ? HitTestBoundaryPills(vp, e.ViewportPoint.X, e.ViewportPoint.Y)
                : -1;
            int hoveredWarn = -1;
            if (hoveredRange == RailRangeHandleKind.None && hovered < 0 &&
                _conduit.TryHitTestWarningArrow(vp, e.ViewportPoint.X, e.ViewportPoint.Y, out int wIdx, out _))
            {
                hoveredWarn = wIdx;
            }

            if (hoveredRange != _conduit.HoveredRangeHandle ||
                hovered != _conduit.HoveredSlotIndex ||
                hoveredWarn != _conduit.HoveredWarningIndex)
            {
                _conduit.HoveredRangeHandle = hoveredRange;
                _conduit.HoveredSlotIndex = hovered;
                _conduit.HoveredWarningIndex = hoveredWarn;
                _onRedrawRequested();
            }
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's native MouseCallback.
        }
    }

    protected override void OnMouseUp(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseUp(e);

            if (e.MouseButton == MouseButton.Left && _draggingHandle != RailRangeHandleKind.None)
            {
                _draggingHandle = RailRangeHandleKind.None;
                _conduit.ActiveRangeHandle = RailRangeHandleKind.None;
                _conduit.ActiveOsnapHit = null;
                _osnapHelper.Clear();
                e.Cancel = true;
                _onDragCompleted();
                return;
            }

            if (e.MouseButton == MouseButton.Right)
            {
                if (_rightClickHandledByWarning)
                {
                    _rightClickHandledByWarning = false;
                    e.Cancel = true;
                    return;
                }

                if (!Command.InCommand() &&
                    !e.ShiftKeyDown &&
                    !e.CtrlKeyDown &&
                    _rightClick.TryConfirmOnRelease(e.ViewportPoint))
                {
                    e.Cancel = true;
                    Eto.Forms.Application.Instance.AsyncInvoke(_onConfirmRequested);
                }
            }
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's native MouseCallback.
        }
    }

    private void HandleRangeDragMove(MouseCallbackEventArgs e, RhinoViewport vp)
    {
        int slotIndex = _draggingHandle switch
        {
            RailRangeHandleKind.Rail1Start or RailRangeHandleKind.Rail1End => 2,
            RailRangeHandleKind.Rail2Start or RailRangeHandleKind.Rail2End => 3,
            RailRangeHandleKind.Gen1Start or RailRangeHandleKind.Gen1End => 0,
            _ => -1
        };
        if (slotIndex < 0)
            return;

        Curve? fullCrv = _conduit.Output?.FullRangeCurves is { } fcs && slotIndex < fcs.Length ? fcs[slotIndex] : null;
        if (fullCrv is null || !fullCrv.IsValid)
            return;

        double targetFrac;
        CurveOsnapHit? snapHit = null;
        if (CurveDragOsnapHelper.IsOsnapEnabledNow() &&
            _osnapHelper.TrySnap(vp, e.ViewportPoint.X, e.ViewportPoint.Y, CurveDragOsnapHelper.DefaultSnapRadiusPx, ModelAidSettings.OsnapModes, out CurveOsnapHit hit))
        {
            targetFrac = hit.Fraction;
            snapHit = hit;
        }
        else if (!TryPickArcLengthFractionOnCurve(vp, fullCrv, e.ViewportPoint.X, e.ViewportPoint.Y, out targetFrac))
        {
            return;
        }

        _conduit.ActiveOsnapHit = snapHit;
        var def = _getDefinition();
        var p = def.Parameters;
        const double gap = RailParameters.MinCurveSegmentGap;
        bool changed = false;

        switch (_draggingHandle)
        {
            case RailRangeHandleKind.Rail1Start:
            {
                double v = System.Math.Clamp(targetFrac, 0.0, System.Math.Max(0.0, p.EffectiveRail1RangeEnd - gap));
                if (System.Math.Abs(v - p.Rail1RangeStart) > 1e-4) { def.Parameters = p with { Rail1RangeStart = v }; changed = true; }
                break;
            }
            case RailRangeHandleKind.Rail1End:
            {
                double v = System.Math.Clamp(targetFrac, System.Math.Min(1.0, p.EffectiveRail1RangeStart + gap), 1.0);
                if (System.Math.Abs(v - p.Rail1RangeEnd) > 1e-4) { def.Parameters = p with { Rail1RangeEnd = v }; changed = true; }
                break;
            }
            case RailRangeHandleKind.Rail2Start:
            {
                double v = System.Math.Clamp(targetFrac, 0.0, System.Math.Max(0.0, p.EffectiveRail2RangeEnd - gap));
                if (System.Math.Abs(v - p.Rail2RangeStart) > 1e-4) { def.Parameters = p with { Rail2RangeStart = v }; changed = true; }
                break;
            }
            case RailRangeHandleKind.Rail2End:
            {
                double v = System.Math.Clamp(targetFrac, System.Math.Min(1.0, p.EffectiveRail2RangeStart + gap), 1.0);
                if (System.Math.Abs(v - p.Rail2RangeEnd) > 1e-4) { def.Parameters = p with { Rail2RangeEnd = v }; changed = true; }
                break;
            }
            case RailRangeHandleKind.Gen1Start:
            {
                double v = System.Math.Clamp(targetFrac, 0.0, System.Math.Max(0.0, p.EffectiveGen1RangeEnd - gap));
                if (System.Math.Abs(v - p.Gen1RangeStart) > 1e-4) { def.Parameters = p with { Gen1RangeStart = v }; changed = true; }
                break;
            }
            case RailRangeHandleKind.Gen1End:
            {
                double v = System.Math.Clamp(targetFrac, System.Math.Min(1.0, p.EffectiveGen1RangeStart + gap), 1.0);
                if (System.Math.Abs(v - p.Gen1RangeEnd) > 1e-4) { def.Parameters = p with { Gen1RangeEnd = v }; changed = true; }
                break;
            }
        }

        if (changed)
            _onDefinitionEdited(def, true);
        else
            _onRedrawRequested();
    }

    private RailRangeHandleKind HitTestRangeHandles(RhinoViewport vp, double screenX, double screenY, out int slotIndex)
    {
        slotIndex = -1;
        if (_conduit.Definition is not { Parameters.HasEffectiveCurveSegments: true } def ||
            _conduit.Output is not { SolveResult.Success: true })
        {
            return RailRangeHandleKind.None;
        }

        RailRangeHandleKind[] handles = def.Parameters.IsBiRail
            ? [RailRangeHandleKind.Rail1Start, RailRangeHandleKind.Rail1End, RailRangeHandleKind.Rail2Start, RailRangeHandleKind.Rail2End]
            : [RailRangeHandleKind.Rail1Start, RailRangeHandleKind.Rail1End, RailRangeHandleKind.Gen1Start, RailRangeHandleKind.Gen1End];

        foreach (var h in handles)
        {
            if (!_conduit.TryGetRangeArrowGeometry(vp, h, out Point3d pt, out Vector3d dir, out double halfLen, out bool drawNeg, out _, out int sIdx))
                continue;

            Point3d a = drawNeg ? (pt - dir * halfLen) : pt;
            Point3d b = pt + dir * halfLen;
            if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, pt, 16.0, out _) ||
                MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, a, b, 14.0, out _))
            {
                slotIndex = sIdx;
                return h;
            }
        }

        return RailRangeHandleKind.None;
    }

    private static bool TryPickArcLengthFractionOnCurve(
        RhinoViewport vp,
        Curve curve,
        double screenX,
        double screenY,
        out double fraction)
    {
        fraction = 0.0;
        const int sampleCount = 129;
        double bestDist = double.MaxValue;
        int bestIdx = -1;

        for (int i = 0; i < sampleCount; i++)
        {
            double frac = (double)i / (sampleCount - 1);
            if (!curve.NormalizedLengthParameter(frac, out double t))
                t = curve.Domain.ParameterAt(frac);
            Point3d pt = curve.PointAt(t);
            if (!ConduitPrimitives.IsPointInFrontOfNearPlane(vp, pt))
                continue;

            Point2d sp = vp.WorldToClient(pt);
            if (!sp.IsValid) continue;
            double dx = sp.X - screenX;
            double dy = sp.Y - screenY;
            double d = System.Math.Sqrt(dx * dx + dy * dy);
            if (d <= bestDist)
            {
                bestDist = d;
                bestIdx = i;
            }
        }

        if (bestIdx < 0)
            return false;

        fraction = (double)bestIdx / (sampleCount - 1);
        return true;
    }

    private int HitTestBoundaryPills(RhinoViewport viewport, double screenX, double screenY)
    {
        if (_conduit.Output is not { SolveResult.Success: true } || _conduit.Definition is not { ShowContinuityLabels: true })
            return -1;

        for (int i = 0; i < 4; i++)
        {
            if (_conduit.TryGetBoundaryPillHitRect(viewport, i, out RectangleF rect, out _, out _) &&
                rect.Contains((float)screenX, (float)screenY))
            {
                return i;
            }
        }

        return -1;
    }

    private static RailEdgeContinuity CycleContinuity(RailEdgeContinuity current, bool hasSurface)
    {
        if (!hasSurface)
        {
            return current == RailEdgeContinuity.Free
                ? RailEdgeContinuity.G0
                : RailEdgeContinuity.Free;
        }

        return current switch
        {
            RailEdgeContinuity.Free => RailEdgeContinuity.G0,
            RailEdgeContinuity.G0 => RailEdgeContinuity.G1,
            RailEdgeContinuity.G1 => RailEdgeContinuity.G2,
            _ => RailEdgeContinuity.Free
        };
    }
}
