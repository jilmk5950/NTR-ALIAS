using System;
using System.Collections.Generic;
using System.Diagnostics;
using FreeformBlend.Core.Draft;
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
/// Non-blocking MouseCallback for Alias 2026-style Multi-Surface Draft viewport interaction:
/// - Priority hit-test: Flip arrow click -> Length tip / Angle rotation arc / Crown arrow -> quick right-click confirm
/// - Variable Draft: Shift+Left-Click on spine curve adds station, Shift+Left-Click or Right-Click on base dot removes,
///   left-drag base dot slides along spine with Rhino Osnap (Alt disables), left-drag tip/arc edits station Length/Angle
/// - Ctrl fine drag (0.15x) + drag sensitivity scaling + safe right-drag viewport orbit passthrough
/// </summary>
public sealed class DraftMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;
    private const double MinLength = 0.01;
    private const double MaxLength = 100000.0;
    private const double MinStationGap = 0.02;
    private const double MinRangeGap = 0.02;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly CurveDragOsnapHelper _osnapHelper = new();
    private readonly RhinoDoc _doc;
    private readonly DraftDisplayConduit _conduit;
    private readonly Func<DraftDefinition> _getDefinition;
    private readonly Action<DraftDefinition, bool> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;
    private readonly Action<int> _onStationSelected;

    private DraftHandleKind _draggingHandle = DraftHandleKind.None;
    private int _draggingStationIdx = -1;
    private Point3d _dragOrigin = Point3d.Unset;
    private Vector3d _dragAxis = Vector3d.Unset;
    private double _dragInitialValue;
    private ScalarDragTracker _scalarTracker;
    private RightClickConfirmTracker _rightClick;

    public DraftMouseCallback(
        RhinoDoc doc,
        DraftDisplayConduit conduit,
        Func<DraftDefinition> getDefinition,
        Action<DraftDefinition, bool> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested,
        Action<int> onStationSelected)
    {
        _doc = doc ?? throw new ArgumentNullException(nameof(doc));
        _conduit = conduit ?? throw new ArgumentNullException(nameof(conduit));
        _getDefinition = getDefinition ?? throw new ArgumentNullException(nameof(getDefinition));
        _onDefinitionEdited = onDefinitionEdited ?? throw new ArgumentNullException(nameof(onDefinitionEdited));
        _onDragCompleted = onDragCompleted ?? throw new ArgumentNullException(nameof(onDragCompleted));
        _onConfirmRequested = onConfirmRequested ?? throw new ArgumentNullException(nameof(onConfirmRequested));
        _onRedrawRequested = onRedrawRequested ?? throw new ArgumentNullException(nameof(onRedrawRequested));
        _onStationSelected = onStationSelected ?? throw new ArgumentNullException(nameof(onStationSelected));
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseDown(e);
            if (e.View is null || Command.InCommand())
                return;

            var vp = e.View.ActiveViewport;
            var def = _getDefinition();

            if (e.MouseButton == MouseButton.Right)
            {
                if (!e.ShiftKeyDown && !e.CtrlKeyDown && _draggingHandle == DraftHandleKind.None)
                {
                    if (def.Parameters.VariableDraft)
                    {
                        var (hit, stIdx) = HitTestHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
                        if (hit == DraftHandleKind.StationBaseDot && TryRemoveStation(def, stIdx))
                        {
                            e.Cancel = true;
                            return;
                        }
                    }

                    _rightClick.Begin(e.ViewportPoint);
                }
                return;
            }

            if (e.MouseButton != MouseButton.Left)
                return;

            // Shift+Left-Click: remove existing station base dot, OR add a new variable station on the input spine curve.
            // Disabled automatically in batch disjoint-chain mode.
            if (e.ShiftKeyDown && _conduit.Output is not { HasDisjointChains: true })
            {
                if (def.Parameters.VariableDraft)
                {
                    var (shiftHit, shiftIdx) = HitTestHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
                    if (shiftHit == DraftHandleKind.StationBaseDot && TryRemoveStation(def, shiftIdx))
                    {
                        e.Cancel = true;
                        return;
                    }
                }

                if (TryAddStationOnSpineClick(vp, def, e.ViewportPoint.X, e.ViewportPoint.Y))
                {
                    e.Cancel = true;
                    return;
                }
            }

            var (handleHit, hitStationIdx) = HitTestHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (handleHit == DraftHandleKind.None)
                return;

            if (!_conduit.TryGetManipulatorGeometry(
                    vp,
                    out Point3d origin,
                    out Vector3d flangeDir,
                    out _,
                    out Point3d angleDot,
                    out _,
                    out _,
                    out _))
            {
                return;
            }

            switch (handleHit)
            {
                case DraftHandleKind.FlipArrow:
                    def.Parameters = def.Parameters with { FlipDirection = !def.Parameters.FlipDirection };
                    e.Cancel = true;
                    _onDefinitionEdited(def, false);
                    return;

                case DraftHandleKind.RangeStartArrow:
                case DraftHandleKind.RangeEndArrow:
                    _draggingHandle = handleHit;
                    _conduit.ActiveHandle = handleHit;
                    _osnapHelper.BuildCandidates(_doc, _conduit.Output?.FullSpineCurve ?? _conduit.Output?.SpineCurve, byArcLength: true);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;

                case DraftHandleKind.ChainFlipArrow:
                {
                    var flipped = def.Parameters.FlippedChainIndices is { Count: > 0 } existing
                        ? new List<int>(existing)
                        : new List<int>();
                    if (flipped.Contains(hitStationIdx))
                        flipped.Remove(hitStationIdx);
                    else
                        flipped.Add(hitStationIdx);
                    flipped.Sort();
                    def.Parameters = def.Parameters with
                    {
                        FlippedChainIndices = flipped.Count > 0 ? flipped : null
                    };
                    e.Cancel = true;
                    _onDefinitionEdited(def, false);
                    return;
                }

                case DraftHandleKind.StationBaseDot:
                {
                    var stations = DraftVariableEvaluator.EnsureDefaultStations(def.Parameters);
                    if (hitStationIdx < 0 || hitStationIdx >= stations.Count)
                        return;
                    _draggingHandle = DraftHandleKind.StationBaseDot;
                    _draggingStationIdx = hitStationIdx;
                    _conduit.ActiveHandle = DraftHandleKind.StationBaseDot;
                    _conduit.ActiveStationIndex = hitStationIdx;
                    _conduit.SelectedStationIndex = hitStationIdx;
                    _onStationSelected(hitStationIdx);
                    _osnapHelper.BuildCandidates(_doc, _conduit.Output?.SpineCurve, byArcLength: true);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;
                }

                case DraftHandleKind.StationLengthTip:
                {
                    if (!_conduit.TryGetStationManipulatorGeometry(
                            vp, hitStationIdx, out Point3d sOrig, out Vector3d sDir, out _, out _, out _, out _))
                        return;
                    var stations = DraftVariableEvaluator.EnsureDefaultStations(def.Parameters);
                    if (hitStationIdx < 0 || hitStationIdx >= stations.Count)
                        return;
                    _draggingHandle = DraftHandleKind.StationLengthTip;
                    _draggingStationIdx = hitStationIdx;
                    _conduit.ActiveHandle = DraftHandleKind.StationLengthTip;
                    _conduit.ActiveStationIndex = hitStationIdx;
                    _conduit.SelectedStationIndex = hitStationIdx;
                    _onStationSelected(hitStationIdx);
                    _dragOrigin = sOrig;
                    _dragAxis = sDir;
                    _dragAxis.Unitize();
                    _dragInitialValue = stations[hitStationIdx].Length;
                    SeedAxisScalarDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;
                }

                case DraftHandleKind.StationAngleArc:
                {
                    if (!_conduit.TryGetStationManipulatorGeometry(
                            vp, hitStationIdx, out _, out _, out _, out _, out Point3d sArcMid, out Vector3d sTilt))
                        return;
                    var stations = DraftVariableEvaluator.EnsureDefaultStations(def.Parameters);
                    if (hitStationIdx < 0 || hitStationIdx >= stations.Count)
                        return;
                    _draggingHandle = DraftHandleKind.StationAngleArc;
                    _draggingStationIdx = hitStationIdx;
                    _conduit.ActiveHandle = DraftHandleKind.StationAngleArc;
                    _conduit.ActiveStationIndex = hitStationIdx;
                    _conduit.SelectedStationIndex = hitStationIdx;
                    _onStationSelected(hitStationIdx);
                    _dragOrigin = sArcMid;
                    _dragAxis = sTilt;
                    _dragAxis.Unitize();
                    _dragInitialValue = stations[hitStationIdx].AngleDegrees;
                    SeedAxisScalarDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;
                }

                case DraftHandleKind.LengthTip:
                    _draggingHandle = DraftHandleKind.LengthTip;
                    _conduit.ActiveHandle = DraftHandleKind.LengthTip;
                    _dragOrigin = origin;
                    _dragAxis = flangeDir;
                    _dragAxis.Unitize();
                    _dragInitialValue = def.Parameters.EffectiveLength;
                    SeedAxisScalarDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;

                case DraftHandleKind.CrownArrow:
                    if (!_conduit.TryGetCrownHandleGeometry(vp, out Point3d cBase, out _, out Vector3d cDir))
                        return;
                    _draggingHandle = DraftHandleKind.CrownArrow;
                    _conduit.ActiveHandle = DraftHandleKind.CrownArrow;
                    _dragOrigin = cBase;
                    _dragAxis = cDir;
                    _dragAxis.Unitize();
                    _dragInitialValue = def.Parameters.Crown;
                    SeedAxisScalarDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;

                case DraftHandleKind.AngleDot:
                {
                    _draggingHandle = DraftHandleKind.AngleDot;
                    _conduit.ActiveHandle = DraftHandleKind.AngleDot;
                    _dragOrigin = angleDot;
                    Vector3d tiltAxis = Vector3d.CrossProduct(flangeDir, _conduit.Output?.Anchor.Tangent ?? Vector3d.XAxis);
                    if (!tiltAxis.Unitize())
                        tiltAxis = _conduit.Output?.Anchor.Cross ?? Vector3d.XAxis;
                    tiltAxis.Unitize();
                    _dragAxis = tiltAxis;
                    _dragInitialValue = def.Parameters.EffectiveAngleDegrees;
                    SeedAxisScalarDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;
                }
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

            if (_draggingHandle != DraftHandleKind.None)
            {
                HandleDragMove(e, vp);
                e.Cancel = true;
                return;
            }

            if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                return;
            _hoverThrottle.Restart();

            var (hovered, hoveredIdx) = HitTestHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            int hoveredChain = hovered == DraftHandleKind.ChainFlipArrow ? hoveredIdx : -1;
            int hoveredStation = hovered == DraftHandleKind.ChainFlipArrow ? -1 : hoveredIdx;
            if (hovered != _conduit.HoveredHandle ||
                hoveredStation != _conduit.HoveredStationIndex ||
                hoveredChain != _conduit.HoveredChainIndex)
            {
                _conduit.HoveredHandle = hovered;
                _conduit.HoveredStationIndex = hoveredStation;
                _conduit.HoveredChainIndex = hoveredChain;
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

            if (e.MouseButton == MouseButton.Left && _draggingHandle != DraftHandleKind.None)
            {
                _draggingHandle = DraftHandleKind.None;
                _draggingStationIdx = -1;
                _conduit.ActiveHandle = DraftHandleKind.None;
                _conduit.ActiveStationIndex = -1;
                _conduit.ActiveOsnapHit = null;
                _osnapHelper.Clear();
                _scalarTracker.Reset();
                e.Cancel = true;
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

    private bool TryRemoveStation(DraftDefinition def, int index)
    {
        var stations = DraftVariableEvaluator.EnsureDefaultStations(def.Parameters);
        if (stations.Count <= 2 || index < 0 || index >= stations.Count)
            return false;

        stations.RemoveAt(index);
        def.Parameters = def.Parameters with { VariableStations = stations };
        int nextSel = System.Math.Clamp(index, 0, stations.Count - 1);
        _conduit.SelectedStationIndex = nextSel;
        _onStationSelected(nextSel);
        _onDefinitionEdited(def, false);
        return true;
    }

    private bool TryAddStationOnSpineClick(RhinoViewport vp, DraftDefinition def, double screenX, double screenY)
    {
        Curve? spine = _conduit.Output?.SpineCurve;
        if (spine is null || !TryPickArcLengthFractionOnCurve(vp, spine, screenX, screenY, 16.0, out double clickedU))
            return false;

        var stations = DraftVariableEvaluator.EnsureDefaultStations(def.Parameters);
        foreach (var st in stations)
        {
            if (System.Math.Abs(st.ParamU - clickedU) < MinStationGap)
                return false;
        }

        DraftParameters evalSource = def.Parameters.VariableDraft
            ? def.Parameters with { VariableStations = stations }
            : def.Parameters;
        DraftVariableEvaluator.EvaluateAtGlobalU(evalSource, clickedU, out double interpLen, out double interpAng);

        var added = new VariableDraftStation(clickedU, interpLen, interpAng);
        stations.Add(added);
        stations.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));
        int newIdx = stations.FindIndex(s => System.Math.Abs(s.ParamU - clickedU) < 1e-6);
        if (newIdx < 0) newIdx = 0;

        def.Parameters = def.Parameters with
        {
            VariableDraft = true,
            VariableStations = stations
        };
        _conduit.SelectedStationIndex = newIdx;
        _onStationSelected(newIdx);
        _onDefinitionEdited(def, false);
        return true;
    }

    private void HandleDragMove(MouseCallbackEventArgs e, RhinoViewport vp)
    {
        var def = _getDefinition();

        if (_draggingHandle == DraftHandleKind.RangeStartArrow || _draggingHandle == DraftHandleKind.RangeEndArrow)
        {
            Curve? fullSpine = _conduit.Output?.FullSpineCurve ?? _conduit.Output?.SpineCurve;
            if (fullSpine is null)
                return;

            double targetFrac;
            CurveOsnapHit? snapHit = null;
            if (CurveDragOsnapHelper.IsOsnapEnabledNow() &&
                _osnapHelper.TrySnap(vp, e.ViewportPoint.X, e.ViewportPoint.Y, CurveDragOsnapHelper.DefaultSnapRadiusPx, ModelAidSettings.OsnapModes, out CurveOsnapHit hit))
            {
                targetFrac = hit.Fraction;
                snapHit = hit;
            }
            else if (!TryPickArcLengthFractionOnCurve(vp, fullSpine, e.ViewportPoint.X, e.ViewportPoint.Y, double.MaxValue, out targetFrac))
            {
                return;
            }

            _conduit.ActiveOsnapHit = snapHit;
            if (_draggingHandle == DraftHandleKind.RangeStartArrow)
            {
                double maxStart = System.Math.Max(0.0, def.Parameters.EffectiveRangeEnd - MinRangeGap);
                double nextStart = System.Math.Clamp(targetFrac, 0.0, maxStart);
                if (System.Math.Abs(nextStart - def.Parameters.RangeStart) > 1e-4)
                {
                    def.Parameters = def.Parameters with { RangeStart = nextStart };
                    _onDefinitionEdited(def, true);
                }
                else
                {
                    _onRedrawRequested();
                }
            }
            else
            {
                double minEnd = System.Math.Min(1.0, def.Parameters.EffectiveRangeStart + MinRangeGap);
                double nextEnd = System.Math.Clamp(targetFrac, minEnd, 1.0);
                if (System.Math.Abs(nextEnd - def.Parameters.RangeEnd) > 1e-4)
                {
                    def.Parameters = def.Parameters with { RangeEnd = nextEnd };
                    _onDefinitionEdited(def, true);
                }
                else
                {
                    _onRedrawRequested();
                }
            }
            return;
        }

        if (_draggingHandle == DraftHandleKind.StationBaseDot)
        {
            Curve? spine = _conduit.Output?.SpineCurve;
            if (spine is null)
                return;

            var stations = DraftVariableEvaluator.EnsureDefaultStations(def.Parameters);
            int idx = _draggingStationIdx;
            if (idx < 0 || idx >= stations.Count)
                return;

            double targetU;
            CurveOsnapHit? snapHit = null;
            if (CurveDragOsnapHelper.IsOsnapEnabledNow() &&
                _osnapHelper.TrySnap(vp, e.ViewportPoint.X, e.ViewportPoint.Y, CurveDragOsnapHelper.DefaultSnapRadiusPx, ModelAidSettings.OsnapModes, out CurveOsnapHit hit))
            {
                targetU = hit.Fraction;
                snapHit = hit;
            }
            else if (!TryPickArcLengthFractionOnCurve(vp, spine, e.ViewportPoint.X, e.ViewportPoint.Y, double.MaxValue, out targetU))
            {
                return;
            }

            targetU = System.Math.Clamp(targetU, 0.0, 1.0);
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

            _conduit.ActiveOsnapHit = snapHit;
            if (System.Math.Abs(targetU - stations[idx].ParamU) > 1e-4)
            {
                var moved = stations[idx] with { ParamU = targetU };
                stations[idx] = moved;
                stations.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));
                int newIdx = stations.FindIndex(s =>
                    System.Math.Abs(s.ParamU - moved.ParamU) < 1e-6 &&
                    System.Math.Abs(s.Length - moved.Length) < 1e-6);
                if (newIdx >= 0)
                {
                    _draggingStationIdx = newIdx;
                    _conduit.ActiveStationIndex = newIdx;
                    _conduit.SelectedStationIndex = newIdx;
                    _onStationSelected(newIdx);
                }

                def.Parameters = def.Parameters with { VariableStations = stations };
                _onDefinitionEdited(def, true);
            }
            else
            {
                _onRedrawRequested();
            }
            return;
        }

        if (!vp.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line mouseRay))
            return;

        if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                vp, e.ViewportPoint.X, e.ViewportPoint.Y, mouseRay, _dragOrigin, _dragAxis, out double dist))
        {
            return;
        }

        double baseSens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(def.DragSensitivity);
        double sens = e.CtrlKeyDown ? baseSens * MouseDragPrimitives.CtrlFineMultiplier : baseSens;

        if (_draggingHandle == DraftHandleKind.StationLengthTip)
        {
            var stations = DraftVariableEvaluator.EnsureDefaultStations(def.Parameters);
            int idx = _draggingStationIdx;
            if (idx < 0 || idx >= stations.Count) return;

            double newLen = _scalarTracker.Advance(dist, _dragInitialValue, sens, MinLength, MaxLength);
            if (System.Math.Abs(newLen - stations[idx].Length) > 1e-4)
            {
                stations[idx] = stations[idx] with { Length = newLen };
                def.Parameters = def.Parameters with { VariableStations = stations };
                _onDefinitionEdited(def, true);
            }
        }
        else if (_draggingHandle == DraftHandleKind.StationAngleArc)
        {
            var stations = DraftVariableEvaluator.EnsureDefaultStations(def.Parameters);
            int idx = _draggingStationIdx;
            if (idx < 0 || idx >= stations.Count) return;

            double limit = def.Parameters.MaxAngleDegrees;
            double lenScale = System.Math.Max(stations[idx].Length, 1.0);
            double degPerWorldUnit = 45.0 / lenScale;
            double newAngle = _scalarTracker.Advance(dist * degPerWorldUnit, _dragInitialValue, sens, -limit, limit);
            if (System.Math.Abs(newAngle - stations[idx].AngleDegrees) > 1e-3)
            {
                stations[idx] = stations[idx] with { AngleDegrees = newAngle };
                def.Parameters = def.Parameters with { VariableStations = stations };
                _onDefinitionEdited(def, true);
            }
        }
        else if (_draggingHandle == DraftHandleKind.LengthTip)
        {
            double newLen = _scalarTracker.Advance(dist, _dragInitialValue, sens, MinLength, MaxLength);
            if (System.Math.Abs(newLen - def.Parameters.Length) > 1e-4)
            {
                def.Parameters = def.Parameters with { Length = newLen };
                _onDefinitionEdited(def, true);
            }
        }
        else if (_draggingHandle == DraftHandleKind.CrownArrow)
        {
            double maxCrown = def.Parameters.MaxCrownValue;
            double chordSpan = (def.Parameters.DoubleSided && def.Parameters.DoubleSidedSingleSurface)
                ? (2.0 * def.Parameters.EffectiveLength)
                : def.Parameters.EffectiveLength;
            double scale = def.Parameters.CrownMode == FreeformBlend.Core.Models.CrownMode.Proportional
                ? (1.0 / System.Math.Max(chordSpan, 1e-3))
                : 1.0;
            double newCrown = _scalarTracker.Advance(dist * scale, _dragInitialValue, sens, 0.0, maxCrown);
            if (System.Math.Abs(newCrown - def.Parameters.Crown) > 1e-4)
            {
                def.Parameters = def.Parameters with { Crown = newCrown };
                _onDefinitionEdited(def, true);
            }
        }
        else if (_draggingHandle == DraftHandleKind.AngleDot)
        {
            double limit = def.Parameters.MaxAngleDegrees;
            double lenScale = System.Math.Max(def.Parameters.EffectiveLength, 1.0);
            double degPerWorldUnit = 45.0 / lenScale;
            double newAngle = _scalarTracker.Advance(
                dist * degPerWorldUnit,
                _dragInitialValue,
                sens,
                -limit,
                limit);
            if (System.Math.Abs(newAngle - def.Parameters.AngleDegrees) > 1e-3)
            {
                def.Parameters = def.Parameters with { AngleDegrees = newAngle };
                _onDefinitionEdited(def, true);
            }
        }
    }

    private void SeedAxisScalarDrag(RhinoViewport vp, double screenX, double screenY, double initialValue)
    {
        _scalarTracker.Reset();
        if (vp.GetFrustumLine(screenX, screenY, out Line mouseRay) &&
            MouseDragPrimitives.TryComputeAxisDragDistance(vp, screenX, screenY, mouseRay, _dragOrigin, _dragAxis, out double dist))
        {
            var p = _getDefinition().Parameters;
            double seedDist = _draggingHandle switch
            {
                DraftHandleKind.AngleDot => dist * (45.0 / System.Math.Max(p.EffectiveLength, 1.0)),
                DraftHandleKind.StationAngleArc => dist * (45.0 / System.Math.Max(initialValue == 0.0 ? p.EffectiveLength : System.Math.Max(GetStationLength(p, _draggingStationIdx), 1.0), 1.0)),
                DraftHandleKind.CrownArrow when p.CrownMode == FreeformBlend.Core.Models.CrownMode.Proportional =>
                    dist / System.Math.Max((p.DoubleSided && p.DoubleSidedSingleSurface) ? (2.0 * p.EffectiveLength) : p.EffectiveLength, 1e-3),
                _ => dist
            };
            _scalarTracker.Seed(seedDist, initialValue);
        }
    }

    private static double GetStationLength(DraftParameters p, int idx)
    {
        if (p.VariableStations is { Count: > 0 } stns && idx >= 0 && idx < stns.Count)
            return stns[idx].Length;
        return p.EffectiveLength;
    }

    private static bool TryPickArcLengthFractionOnCurve(
        RhinoViewport vp,
        Curve curve,
        double screenX,
        double screenY,
        double maxScreenDistPx,
        out double fraction)
    {
        fraction = 0.0;
        const int sampleCount = 129;
        double bestDist = maxScreenDistPx;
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

    private (DraftHandleKind Kind, int StationIndex) HitTestHandles(RhinoViewport vp, double screenX, double screenY)
    {
        if (!_conduit.TryGetManipulatorGeometry(
                vp,
                out Point3d origin,
                out _,
                out Point3d lengthTip,
                out Point3d angleDot,
                out Point3d flipBase,
                out Point3d flipTip,
                out _))
        {
            return (DraftHandleKind.None, -1);
        }

        // Priority 1: Flip arrow click
        if (MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, flipBase, flipTip, 16.0, out _))
            return (DraftHandleKind.FlipArrow, -1);

        // Priority 1b: Per-chain flip arrows in batch disjoint-chain mode
        if (_conduit.Output is { HasDisjointChains: true } multiOut)
        {
            for (int c = 0; c < multiOut.ChainFlipAnchors.Count; c++)
            {
                if (_conduit.TryGetChainFlipArrowGeometry(vp, c, out Point3d cBase, out Point3d cTip, out _, out _) &&
                    MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, cBase, cTip, 16.0, out _))
                {
                    return (DraftHandleKind.ChainFlipArrow, c);
                }
            }
        }

        // Priority 1c: Modify Range Start / End sliding arrows (open single chain only)
        var def = _getDefinition();
        if (def.Parameters.ModifyRange && _conduit.Output is { IsClosedLoop: false, HasDisjointChains: false })
        {
            if (_conduit.TryGetRangeArrowGeometry(vp, DraftHandleKind.RangeStartArrow, out Point3d sPt, out Vector3d sDir, out double sLen, out bool sNeg))
            {
                Point3d sA = sNeg ? (sPt - sDir * sLen) : sPt;
                Point3d sB = sPt + sDir * sLen;
                if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, sPt, 16.0, out _) ||
                    MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, sA, sB, 14.0, out _))
                {
                    return (DraftHandleKind.RangeStartArrow, -1);
                }
            }

            if (_conduit.TryGetRangeArrowGeometry(vp, DraftHandleKind.RangeEndArrow, out Point3d ePt, out Vector3d eDir, out double eLen, out bool eNeg))
            {
                Point3d eA = eNeg ? (ePt - eDir * eLen) : ePt;
                Point3d eB = ePt + eDir * eLen;
                if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, ePt, 16.0, out _) ||
                    MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, eA, eB, 14.0, out _))
                {
                    return (DraftHandleKind.RangeEndArrow, -1);
                }
            }
        }

        // Priority 2: Variable station handles when active
        if (def.Parameters.VariableDraft && _conduit.Output is { StationAnchors.Count: > 0 } output)
        {
            // Check base dots first (small precise target)
            for (int i = 0; i < output.StationAnchors.Count; i++)
            {
                if (_conduit.TryGetStationManipulatorGeometry(vp, i, out Point3d sOrig, out _, out _, out _, out _, out _) &&
                    MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, sOrig, 15.0, out _))
                {
                    return (DraftHandleKind.StationBaseDot, i);
                }
            }

            // Station length tips
            for (int i = 0; i < output.StationAnchors.Count; i++)
            {
                if (_conduit.TryGetStationManipulatorGeometry(vp, i, out _, out _, out Point3d sLenTip, out _, out _, out _) &&
                    MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, sLenTip, 18.0, out _))
                {
                    return (DraftHandleKind.StationLengthTip, i);
                }
            }

            // Selected station angle rotation arc
            int selIdx = _conduit.SelectedStationIndex;
            if (selIdx >= 0 && selIdx < output.StationAnchors.Count &&
                _conduit.TryGetStationManipulatorGeometry(vp, selIdx, out _, out _, out _, out Point3d[] sArcPts, out _, out _))
            {
                for (int k = 0; k < sArcPts.Length - 1; k++)
                {
                    if (MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, sArcPts[k], sArcPts[k + 1], 13.0, out _))
                        return (DraftHandleKind.StationAngleArc, selIdx);
                }
            }

            // Crown arrow
            if (_conduit.TryGetCrownHandleGeometry(vp, out Point3d cBaseV, out Point3d cTipV, out _) &&
                (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, cTipV, 18.0, out _) ||
                 MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, cBaseV, cTipV, 14.0, out _)))
            {
                return (DraftHandleKind.CrownArrow, -1);
            }

            return (DraftHandleKind.None, -1);
        }

        // Constant mode:
        // Priority 2: Length tip drag
        if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, lengthTip, 18.0, out _))
            return (DraftHandleKind.LengthTip, -1);

        // Priority 3: Curved rotation-arc arrow handle for Angle
        if (_conduit.TryGetAngleArcPoints(vp, out Point3d[] arcPts, out _, out _, out _, out _) &&
            arcPts.Length >= 2)
        {
            for (int i = 0; i < arcPts.Length - 1; i++)
            {
                if (MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, arcPts[i], arcPts[i + 1], 13.0, out _))
                    return (DraftHandleKind.AngleDot, -1);
            }
        }
        else if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, angleDot, 16.0, out _))
        {
            return (DraftHandleKind.AngleDot, -1);
        }

        // Priority 4: Crown arch-height arrow
        if (_conduit.TryGetCrownHandleGeometry(vp, out Point3d crownBase, out Point3d crownTip, out _) &&
            (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, crownTip, 18.0, out _) ||
             MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, crownBase, crownTip, 14.0, out _)))
        {
            return (DraftHandleKind.CrownArrow, -1);
        }

        // Fallback: clicking along the upper half of the length shaft also grabs LengthTip
        Point3d mid = (origin + lengthTip) * 0.5;
        if (MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, mid, lengthTip, 14.0, out _))
            return (DraftHandleKind.LengthTip, -1);

        return (DraftHandleKind.None, -1);
    }
}
