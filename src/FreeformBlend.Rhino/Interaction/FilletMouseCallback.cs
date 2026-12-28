using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Commands;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for Alias 2026-style Surface Fillet viewport interaction:
/// - Left-click Pink / Yellow quadrant arrows to flip Side 1 / Side 2 normals
/// - Left-click Side 1 / Side 2 continuity pills to cycle G0–G3 section type
/// - Left-drag main size handle or Variable Fillet station size handles (Ctrl = 0.15x fine-tune)
/// - Variable Fillets (no MMB conflict): left-click blue spine to add station, left-drag dot to slide ParamU,
///   left-drag arc arrow to adjust Size, right-click station dot to remove (when &gt; 2 stations)
/// - Left-drag Start / End Modify Range arrows and Curvature Comb position dot along spine
/// - Quick right-click (&lt; 5px) confirms and commits without interfering with right-drag viewport orbit
/// </summary>
public sealed class FilletMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;
    private const double MinRangeGap = 0.02;
    private const double MinStationGap = 0.02;
    private const double MinFilletSize = 0.01;
    private const double MaxFilletSize = 100000.0;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly FilletDisplayConduit _conduit;
    private readonly Func<FilletDefinition> _getDefinition;
    private readonly Action<FilletDefinition, bool> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;
    private readonly Action<FilletHandleHit, System.Drawing.Point>? _onInlineSizeEditRequested;

    private FilletHandleHit _draggingHandle = FilletHandleHit.None;
    private Point3d _dragOrigin = Point3d.Unset;
    private Vector3d _dragAxis = Vector3d.Unset;
    private double _dragInitialValue;
    private System.Drawing.Point _leftDownScreenPt;
    private bool _sizeHandleMoved;
    private ScalarDragTracker _scalarTracker;
    private RightClickConfirmTracker _rightClick;

    public FilletMouseCallback(
        FilletDisplayConduit conduit,
        Func<FilletDefinition> getDefinition,
        Action<FilletDefinition, bool> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested,
        Action<FilletHandleHit, System.Drawing.Point>? onInlineSizeEditRequested = null)
    {
        _conduit = conduit ?? throw new ArgumentNullException(nameof(conduit));
        _getDefinition = getDefinition ?? throw new ArgumentNullException(nameof(getDefinition));
        _onDefinitionEdited = onDefinitionEdited ?? throw new ArgumentNullException(nameof(onDefinitionEdited));
        _onDragCompleted = onDragCompleted ?? throw new ArgumentNullException(nameof(onDragCompleted));
        _onConfirmRequested = onConfirmRequested ?? throw new ArgumentNullException(nameof(onConfirmRequested));
        _onRedrawRequested = onRedrawRequested ?? throw new ArgumentNullException(nameof(onRedrawRequested));
        _onInlineSizeEditRequested = onInlineSizeEditRequested;
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseDown(e);
            if (e.View is null || Command.InCommand())
                return;

            var vp = e.View.ActiveViewport;

            if (e.MouseButton == MouseButton.Right)
            {
                if (!e.ShiftKeyDown && !e.CtrlKeyDown && _draggingHandle.IsNone)
                {
                    // In Variable Fillets mode, right-clicking a station dot or its 2D pill removes it (when > 2 stations).
                    var stationHit = HitTestVariableStationDots(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
                    if (!stationHit.IsNone && TryRemoveVariableStation(stationHit.StationIndex))
                    {
                        e.Cancel = true;
                        _rightClick.Reset();
                        return;
                    }
                    if (_conduit.TryHitTestVariableStationPill(vp, e.ViewportPoint.X, e.ViewportPoint.Y, out int pillDelIdx) &&
                        TryRemoveVariableStation(pillDelIdx))
                    {
                        e.Cancel = true;
                        _rightClick.Reset();
                        return;
                    }

                    _rightClick.Begin(e.ViewportPoint);
                }
                return;
            }

            if (e.MouseButton != MouseButton.Left)
                return;

            var hit = HitTestAllHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (!hit.IsNone)
            {
                HandleLeftDownOnHit(e, vp, hit);
                return;
            }

            // In Variable Fillets mode, left-clicking the blue spine adds a new size station at that U.
            if (TryAddVariableStationOnSpineClick(vp, e.ViewportPoint.X, e.ViewportPoint.Y))
            {
                e.Cancel = true;
                return;
            }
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

            if (!_draggingHandle.IsNone)
            {
                HandleDragMove(e, vp);
                e.Cancel = true;
                return;
            }

            if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                return;
            _hoverThrottle.Restart();

            var hovered = HitTestAllHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            Point3d? hoverSpinePt = null;
            if (hovered.IsNone &&
                _conduit.Definition is { Parameters.VariableFillets: true } &&
                TryHitTestBlueSpine(vp, e.ViewportPoint.X, e.ViewportPoint.Y, out _, out Point3d spinePt))
            {
                hoverSpinePt = spinePt;
            }

            bool changed = hovered != _conduit.HoveredHandle ||
                           hoverSpinePt.HasValue != _conduit.HoverSpinePreviewPoint.HasValue ||
                           (hoverSpinePt.HasValue && _conduit.HoverSpinePreviewPoint.HasValue &&
                            hoverSpinePt.Value.DistanceToSquared(_conduit.HoverSpinePreviewPoint.Value) > 1e-6);
            if (changed)
            {
                _conduit.HoveredHandle = hovered;
                _conduit.HoverSpinePreviewPoint = hoverSpinePt;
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

            if (e.MouseButton == MouseButton.Left && !_draggingHandle.IsNone)
            {
                var finishedHandle = _draggingHandle;
                bool wasClickOnly = !_sizeHandleMoved &&
                    (finishedHandle.Kind == FilletHandleKind.MainSizeArrow ||
                     finishedHandle.Kind == FilletHandleKind.VariableStationSize);

                _draggingHandle = FilletHandleHit.None;
                _conduit.ActiveHandle = FilletHandleHit.None;
                _sizeHandleMoved = false;
                _scalarTracker.Reset();
                e.Cancel = true;

                if (wasClickOnly && _onInlineSizeEditRequested is not null)
                {
                    System.Drawing.Point clickPt = e.ViewportPoint;
                    Eto.Forms.Application.Instance.AsyncInvoke(() => _onInlineSizeEditRequested(finishedHandle, clickPt));
                    return;
                }

                _onDragCompleted();
                return;
            }

            if (e.MouseButton == MouseButton.Right)
            {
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

    private void HandleLeftDownOnHit(MouseCallbackEventArgs e, RhinoViewport vp, FilletHandleHit hit)
    {
        var def = _getDefinition();
        var output = _conduit.Output;
        if (output is null)
            return;

        switch (hit.Kind)
        {
            case FilletHandleKind.Side1QuadrantArrow:
                def.Parameters = def.Parameters with { FlipSide1Normal = !def.Parameters.FlipSide1Normal };
                e.Cancel = true;
                _onDefinitionEdited(def, false);
                return;

            case FilletHandleKind.Side2QuadrantArrow:
                def.Parameters = def.Parameters with { FlipSide2Normal = !def.Parameters.FlipSide2Normal };
                e.Cancel = true;
                _onDefinitionEdited(def, false);
                return;

            case FilletHandleKind.Side1ContinuityPill:
            case FilletHandleKind.Side2ContinuityPill:
                def.Parameters = CycleSectionContinuity(def.Parameters);
                e.Cancel = true;
                _onDefinitionEdited(def, false);
                return;

            case FilletHandleKind.StartFlowBadge:
                if (output.IsClosedLoop) return;
                def.Parameters = def.Parameters with { StartFlow = CycleFlowMode(def.Parameters.StartFlow) };
                e.Cancel = true;
                _onDefinitionEdited(def, false);
                return;

            case FilletHandleKind.EndFlowBadge:
                if (output.IsClosedLoop) return;
                def.Parameters = def.Parameters with { EndFlow = CycleFlowMode(def.Parameters.EndFlow) };
                e.Cancel = true;
                _onDefinitionEdited(def, false);
                return;

            case FilletHandleKind.MainSizeArrow:
                _draggingHandle = hit;
                _conduit.ActiveHandle = hit;
                _leftDownScreenPt = e.ViewportPoint;
                _sizeHandleMoved = false;
                _dragOrigin = output.MainSizeHandleOrigin;
                _dragAxis = output.MainSizeHandleDir;
                _dragAxis.Unitize();
                _dragInitialValue = def.Parameters.Size;
                SeedAxisScalarDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue);
                e.Cancel = true;
                _onRedrawRequested();
                return;

            case FilletHandleKind.VariableStationSize:
                if (TryGetStationAnchor(output, hit.StationIndex, out var sizeAnchor))
                {
                    _draggingHandle = hit;
                    _conduit.ActiveHandle = hit;
                    _leftDownScreenPt = e.ViewportPoint;
                    _sizeHandleMoved = false;
                    _dragOrigin = sizeAnchor.ArcMidPoint;
                    _dragAxis = sizeAnchor.SizeDirection;
                    _dragAxis.Unitize();
                    _dragInitialValue = sizeAnchor.Size;
                    SeedAxisScalarDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue);
                    e.Cancel = true;
                    _onRedrawRequested();
                }
                return;

            case FilletHandleKind.VariableStationDot:
            case FilletHandleKind.RangeStartArrow:
            case FilletHandleKind.RangeEndArrow:
            case FilletHandleKind.CombPositionDot:
                _draggingHandle = hit;
                _conduit.ActiveHandle = hit;
                _scalarTracker.Reset();
                e.Cancel = true;
                _onRedrawRequested();
                return;
        }
    }

    private void HandleDragMove(MouseCallbackEventArgs e, RhinoViewport vp)
    {
        var output = _conduit.Output;
        if (output is null)
            return;

        var def = _getDefinition();
        double baseSens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(def.DragSensitivity);
        double sens = e.CtrlKeyDown ? baseSens * MouseDragPrimitives.CtrlFineMultiplier : baseSens;

        if (!vp.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line mouseRay))
            return;

        switch (_draggingHandle.Kind)
        {
            case FilletHandleKind.MainSizeArrow:
            {
                if (!_sizeHandleMoved)
                {
                    int dx = e.ViewportPoint.X - _leftDownScreenPt.X;
                    int dy = e.ViewportPoint.Y - _leftDownScreenPt.Y;
                    if (dx * dx + dy * dy < 16)
                        return;
                    _sizeHandleMoved = true;
                }

                if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                        vp, e.ViewportPoint.X, e.ViewportPoint.Y, mouseRay, _dragOrigin, _dragAxis, out double dist))
                    return;

                double newSize = _scalarTracker.Advance(dist, _dragInitialValue, sens, MinFilletSize, MaxFilletSize);
                if (System.Math.Abs(newSize - def.Parameters.Size) > 1e-4)
                {
                    def.Parameters = def.Parameters with { Size = newSize };
                    _onDefinitionEdited(def, true);
                }
                break;
            }

            case FilletHandleKind.VariableStationSize:
            {
                if (!_sizeHandleMoved)
                {
                    int dx = e.ViewportPoint.X - _leftDownScreenPt.X;
                    int dy = e.ViewportPoint.Y - _leftDownScreenPt.Y;
                    if (dx * dx + dy * dy < 16)
                        return;
                    _sizeHandleMoved = true;
                }

                int idx = _draggingHandle.StationIndex;
                var stations = EnsureMutableVariableStations(def.Parameters);
                if (idx < 0 || idx >= stations.Count)
                    return;

                if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                        vp, e.ViewportPoint.X, e.ViewportPoint.Y, mouseRay, _dragOrigin, _dragAxis, out double dist))
                    return;

                double newSize = _scalarTracker.Advance(dist, _dragInitialValue, sens, MinFilletSize, MaxFilletSize);
                if (System.Math.Abs(newSize - stations[idx].Size) > 1e-4)
                {
                    stations[idx] = stations[idx] with { Size = newSize };
                    def.Parameters = def.Parameters with { VariableStations = stations };
                    _onDefinitionEdited(def, true);
                }
                break;
            }

            case FilletHandleKind.VariableStationDot:
            {
                int idx = _draggingHandle.StationIndex;
                var stations = EnsureMutableVariableStations(def.Parameters);
                if (idx < 0 || idx >= stations.Count)
                    return;

                Curve? spine = output.SpineCurve ?? output.FullSpineCurve;
                if (!MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, spine, byArcLength: true, out double frac))
                    return;

                double currentU = stations[idx].ParamU;
                double targetU = e.CtrlKeyDown
                    ? currentU + (frac - currentU) * MouseDragPrimitives.CtrlFineMultiplier
                    : frac;
                targetU = System.Math.Clamp(targetU, 0.0, 1.0);

                // Prevent exact overlap with any other station while allowing smooth crossing + re-sorting.
                for (int k = 0; k < stations.Count; k++)
                {
                    if (k == idx) continue;
                    if (System.Math.Abs(targetU - stations[k].ParamU) < MinStationGap)
                    {
                        targetU = targetU >= stations[k].ParamU
                            ? System.Math.Min(1.0, stations[k].ParamU + MinStationGap)
                            : System.Math.Max(0.0, stations[k].ParamU - MinStationGap);
                    }
                }

                if (System.Math.Abs(targetU - currentU) > 1e-4)
                {
                    var moved = stations[idx] with { ParamU = targetU };
                    stations[idx] = moved;
                    stations.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));
                    int newIdx = stations.FindIndex(s =>
                        System.Math.Abs(s.ParamU - moved.ParamU) < 1e-9 &&
                        System.Math.Abs(s.Size - moved.Size) < 1e-9);
                    if (newIdx >= 0 && newIdx != idx)
                    {
                        _draggingHandle = new FilletHandleHit(FilletHandleKind.VariableStationDot, newIdx);
                        _conduit.ActiveHandle = _draggingHandle;
                    }

                    def.Parameters = def.Parameters with { VariableStations = stations };
                    _onDefinitionEdited(def, true);
                }
                break;
            }

            case FilletHandleKind.RangeStartArrow:
            {
                Curve? spine = output.FullSpineCurve ?? output.SpineCurve;
                if (!MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, spine, byArcLength: true, out double frac))
                    return;

                double maxStart = System.Math.Max(0.0, def.Parameters.RangeEnd - MinRangeGap);
                double nextStart = System.Math.Clamp(frac, 0.0, maxStart);
                if (System.Math.Abs(nextStart - def.Parameters.RangeStart) > 1e-4)
                {
                    def.Parameters = def.Parameters with { RangeStart = nextStart };
                    _onDefinitionEdited(def, true);
                }
                break;
            }

            case FilletHandleKind.RangeEndArrow:
            {
                Curve? spine = output.FullSpineCurve ?? output.SpineCurve;
                if (!MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, spine, byArcLength: true, out double frac))
                    return;

                double minEnd = System.Math.Min(1.0, def.Parameters.RangeStart + MinRangeGap);
                double nextEnd = System.Math.Clamp(frac, minEnd, 1.0);
                if (System.Math.Abs(nextEnd - def.Parameters.RangeEnd) > 1e-4)
                {
                    def.Parameters = def.Parameters with { RangeEnd = nextEnd };
                    _onDefinitionEdited(def, true);
                }
                break;
            }

            case FilletHandleKind.CombPositionDot:
            {
                Curve? spine = output.SpineCurve ?? output.FullSpineCurve;
                if (!MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, spine, byArcLength: true, out double frac))
                    return;

                double nextU = System.Math.Clamp(frac, 0.0, 1.0);
                if (System.Math.Abs(nextU - def.CombPositionU) > 1e-4)
                {
                    def.CombPositionU = nextU;
                    _onDefinitionEdited(def, true);
                }
                break;
            }
        }
    }

    private void SeedAxisScalarDrag(RhinoViewport vp, double screenX, double screenY, double initialValue)
    {
        _scalarTracker.Reset();
        if (vp.GetFrustumLine(screenX, screenY, out Line mouseRay) &&
            MouseDragPrimitives.TryComputeAxisDragDistance(vp, screenX, screenY, mouseRay, _dragOrigin, _dragAxis, out double dist))
        {
            _scalarTracker.Seed(dist, initialValue);
        }
    }

    private FilletHandleHit HitTestAllHandles(RhinoViewport vp, double screenX, double screenY)
    {
        var def = _conduit.Definition;
        var output = _conduit.Output;
        if (def is null || output is null)
            return FilletHandleHit.None;

        // 1. Continuity pills & 3D Flow Control badges (2D overlay highest priority).
        if (def.ShowContinuityLabels)
        {
            if (_conduit.TryGetContinuityPillRect(vp, isSide1: true, out RectangleF r1, out _, out _) &&
                r1.Contains((float)screenX, (float)screenY))
            {
                return new FilletHandleHit(FilletHandleKind.Side1ContinuityPill);
            }

            if (_conduit.TryGetContinuityPillRect(vp, isSide1: false, out RectangleF r2, out _, out _) &&
                r2.Contains((float)screenX, (float)screenY))
            {
                return new FilletHandleHit(FilletHandleKind.Side2ContinuityPill);
            }
        }

        if (_conduit.TryGetFlowBadgeRect(vp, FilletHandleKind.StartFlowBadge, -1, out RectangleF rsFlow, out _, out _, out _, out _) &&
            rsFlow.Contains((float)screenX, (float)screenY))
        {
            return new FilletHandleHit(FilletHandleKind.StartFlowBadge);
        }

        if (_conduit.TryGetFlowBadgeRect(vp, FilletHandleKind.EndFlowBadge, -1, out RectangleF reFlow, out _, out _, out _, out _) &&
            reFlow.Contains((float)screenX, (float)screenY))
        {
            return new FilletHandleHit(FilletHandleKind.EndFlowBadge);
        }

        // 2. Clickable Pink / Yellow quadrant normal flip arrows.
        if (HitTestArrowSegment(vp, screenX, screenY, output.Side1ArrowOrigin, output.Side1ArrowDir, output.Side1ArrowLength, 46.0))
            return new FilletHandleHit(FilletHandleKind.Side1QuadrantArrow);

        if (HitTestArrowSegment(vp, screenX, screenY, output.Side2ArrowOrigin, output.Side2ArrowDir, output.Side2ArrowLength, 46.0))
            return new FilletHandleHit(FilletHandleKind.Side2QuadrantArrow);

        // 3. Variable Fillet station pills, dots & size handles vs Constant Fillet main size handle.
        if (def.Parameters.VariableFillets)
        {
            if (_conduit.TryHitTestVariableStationPill(vp, screenX, screenY, out int pillIdx))
                return new FilletHandleHit(FilletHandleKind.VariableStationSize, pillIdx);

            var dotHit = HitTestVariableStationDots(vp, screenX, screenY);
            if (!dotHit.IsNone)
                return dotHit;

            double bestDist = MouseDragPrimitives.DefaultHitRadiusPixels + 2.0;
            int bestIdx = -1;
            foreach (var st in output.VariableStationAnchors)
            {
                if (!FilletDisplayConduit.TryGetVariableSizeHandleSegment(vp, st, out _, out Point3d pNeg, out Point3d pPos, out _, out _))
                    continue;
                if (MouseDragPrimitives.TryHitTestSegment(
                        vp, screenX, screenY,
                        pNeg,
                        pPos,
                        bestDist,
                        out double d))
                {
                    bestDist = d;
                    bestIdx = st.StationIndex;
                }
                else if (st.ArcMidPoint.IsValid &&
                    MouseDragPrimitives.TryHitTestSegment(
                        vp, screenX, screenY,
                        st.ArcMidPoint,
                        pNeg,
                        bestDist,
                        out double dStem))
                {
                    bestDist = dStem;
                    bestIdx = st.StationIndex;
                }
            }
            if (bestIdx >= 0)
                return new FilletHandleHit(FilletHandleKind.VariableStationSize, bestIdx);
        }
        else if (output.MainSizeHandleOrigin.IsValid && output.MainSizeHandleDir.IsValid)
        {
            Vector3d dir = output.MainSizeHandleDir;
            if (dir.Unitize())
            {
                double halfLen = FilletDisplayConduit.ComputeHandleWorldLength(
                    vp, output.MainSizeHandleOrigin, output.MainSizeHandleLength, 26.0);
                if (MouseDragPrimitives.TryHitTestSegment(
                        vp, screenX, screenY,
                        output.MainSizeHandleOrigin - dir * halfLen,
                        output.MainSizeHandleOrigin + dir * halfLen,
                        MouseDragPrimitives.DefaultHitRadiusPixels + 2.0,
                        out _))
                {
                    return new FilletHandleHit(FilletHandleKind.MainSizeArrow);
                }
            }
        }

        // 4. Modify Range Start / End arrows.
        if (def.Parameters.ModifyRange)
        {
            if (HitTestDoubleArrow(vp, screenX, screenY, output.RangeStartPoint, output.RangeStartInwardDir, output.SpineLength * 0.1, 28.0))
                return new FilletHandleHit(FilletHandleKind.RangeStartArrow);

            if (HitTestDoubleArrow(vp, screenX, screenY, output.RangeEndPoint, output.RangeEndInwardDir, output.SpineLength * 0.1, 28.0))
                return new FilletHandleHit(FilletHandleKind.RangeEndArrow);
        }

        // 5. Curvature Comb position dot (single comb mode).
        if (def.ShowCurvatureComb &&
            def.CombCount <= 1 &&
            output.CombPositionPoint.IsValid &&
            MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, output.CombPositionPoint, 15.0, out _))
        {
            return new FilletHandleHit(FilletHandleKind.CombPositionDot);
        }

        return FilletHandleHit.None;
    }

    private FilletHandleHit HitTestVariableStationDots(RhinoViewport vp, double screenX, double screenY)
    {
        if (_conduit.Definition is not { Parameters.VariableFillets: true } || _conduit.Output is not { } output)
            return FilletHandleHit.None;

        double bestDist = 14.0;
        int bestIdx = -1;
        foreach (var st in output.VariableStationAnchors)
        {
            if (st.SpinePoint.IsValid &&
                MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, st.SpinePoint, bestDist, out double d))
            {
                bestDist = d;
                bestIdx = st.StationIndex;
            }
        }

        return bestIdx >= 0
            ? new FilletHandleHit(FilletHandleKind.VariableStationDot, bestIdx)
            : FilletHandleHit.None;
    }

    private bool TryHitTestBlueSpine(
        RhinoViewport vp,
        double screenX,
        double screenY,
        out double paramU,
        out Point3d worldPoint)
    {
        paramU = 0.5;
        worldPoint = Point3d.Unset;

        Curve? spine = _conduit.Output?.SpineCurve;
        if (spine is null)
            return false;

        const int samples = 64;
        double bestPx = 12.0;
        double bestU = -1.0;
        Point3d bestPt = Point3d.Unset;

        for (int i = 0; i <= samples; i++)
        {
            double u = (double)i / samples;
            Point3d pt = spine.NormalizedLengthParameter(u, out double t)
                ? spine.PointAt(t)
                : spine.PointAt(spine.Domain.ParameterAt(u));
            if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, pt, bestPx, out double px))
            {
                bestPx = px;
                bestU = u;
                bestPt = pt;
            }
        }

        if (bestU < 0.0 || !bestPt.IsValid)
            return false;

        paramU = System.Math.Clamp(bestU, 0.02, 0.98);
        worldPoint = bestPt;
        return true;
    }

    private bool TryAddVariableStationOnSpineClick(RhinoViewport vp, double screenX, double screenY)
    {
        var def = _getDefinition();
        if (!def.Parameters.VariableFillets)
            return false;

        if (!TryHitTestBlueSpine(vp, screenX, screenY, out double u, out _))
            return false;

        var stations = EnsureMutableVariableStations(def.Parameters);
        foreach (var existing in stations)
        {
            if (System.Math.Abs(existing.ParamU - u) < MinStationGap)
                return false;
        }

        double evalSize = FilletSectionSolver.EvaluateVariableSize(stations, def.Parameters.Size, u);
        stations.Add(new VariableFilletStation(u, System.Math.Clamp(evalSize, MinFilletSize, MaxFilletSize)));
        stations.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));

        def.Parameters = def.Parameters with { VariableStations = stations };
        _conduit.HoverSpinePreviewPoint = null;
        _onDefinitionEdited(def, false);
        return true;
    }

    private bool TryRemoveVariableStation(int stationIndex)
    {
        var def = _getDefinition();
        if (!def.Parameters.VariableFillets)
            return false;

        var stations = EnsureMutableVariableStations(def.Parameters);
        if (stations.Count <= 2 || stationIndex < 0 || stationIndex >= stations.Count)
            return false;

        stations.RemoveAt(stationIndex);
        def.Parameters = def.Parameters with { VariableStations = stations };
        _conduit.HoveredHandle = FilletHandleHit.None;
        _onDefinitionEdited(def, false);
        return true;
    }

    private static List<VariableFilletStation> EnsureMutableVariableStations(FilletParameters p)
    {
        if (p.VariableStations is { Count: >= 2 })
        {
            var copy = new List<VariableFilletStation>(p.VariableStations);
            copy.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));
            return copy;
        }

        return new List<VariableFilletStation>
        {
            new(0.0, p.Size),
            new(1.0, p.Size)
        };
    }

    private static bool TryGetStationAnchor(RhinoFilletOutput output, int stationIndex, out VariableStationAnchor anchor)
    {
        foreach (var st in output.VariableStationAnchors)
        {
            if (st.StationIndex == stationIndex)
            {
                anchor = st;
                return true;
            }
        }

        anchor = default;
        return false;
    }

    private static bool HitTestArrowSegment(
        RhinoViewport vp,
        double screenX,
        double screenY,
        Point3d origin,
        Vector3d dir,
        double worldHint,
        double targetPx)
    {
        if (!origin.IsValid || !dir.IsValid)
            return false;
        Vector3d uDir = dir;
        if (!uDir.Unitize())
            return false;

        double len = FilletDisplayConduit.ComputeHandleWorldLength(vp, origin, worldHint, targetPx);
        return MouseDragPrimitives.TryHitTestSegment(
            vp, screenX, screenY,
            origin,
            origin + uDir * len,
            MouseDragPrimitives.DefaultHitRadiusPixels + 2.0,
            out _);
    }

    private static bool HitTestDoubleArrow(
        RhinoViewport vp,
        double screenX,
        double screenY,
        Point3d center,
        Vector3d dir,
        double worldHint,
        double targetPx)
    {
        if (!center.IsValid || !dir.IsValid)
            return false;
        Vector3d uDir = dir;
        if (!uDir.Unitize())
            return false;

        double halfLen = FilletDisplayConduit.ComputeHandleWorldLength(vp, center, worldHint, targetPx);
        return MouseDragPrimitives.TryHitTestSegment(
            vp, screenX, screenY,
            center - uDir * halfLen,
            center + uDir * halfLen,
            MouseDragPrimitives.DefaultHitRadiusPixels + 2.0,
            out _);
    }

    private static EdgeAlignMode CycleFlowMode(EdgeAlignMode current) => current switch
    {
        EdgeAlignMode.Default => EdgeAlignMode.Edge,
        EdgeAlignMode.Edge => EdgeAlignMode.ConnectEnds,
        EdgeAlignMode.ConnectEnds => EdgeAlignMode.Extend,
        EdgeAlignMode.Extend => EdgeAlignMode.Perpendicular,
        _ => EdgeAlignMode.Default
    };

    private static FilletParameters CycleSectionContinuity(FilletParameters p)
    {
        var nextSection = p.SectionType switch
        {
            FilletSectionType.G0Chamfer => FilletSectionType.G1Circular,
            FilletSectionType.G1Circular => FilletSectionType.G1Tangent,
            FilletSectionType.G1Tangent => FilletSectionType.G2Curvature,
            FilletSectionType.G2Curvature => FilletSectionType.G2CurvatureArc,
            FilletSectionType.G2CurvatureArc => FilletSectionType.G3Curvature,
            _ => FilletSectionType.G0Chamfer
        };

        var updated = p with { SectionType = nextSection };
        return updated with { SpecifyMode = updated.ResolveEffectiveSpecify() };
    }
}
