using System;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Align;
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
/// Non-blocking MouseCallback for direct 3D viewport manipulation during Symmetry Plane Align:
/// - Click continuity pill: cycles G0 -> G1 -> G2 -> G3 -> G0
/// - Drag Plan A G1/G2/G3 bidirectional scale arrows (3/6/9 handles for Surface; 1/2/3 for Curve)
/// - Quick right-click (&lt; 5px): confirms and commits without interfering with right-drag orbit
/// </summary>
public sealed class SymmetryAlignMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly SymmetryAlignDisplayConduit _conduit;
    private readonly Func<SymmetryAlignDefinition> _getDefinition;
    private readonly Action<SymmetryAlignDefinition> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private SymmetryAlignHandleId _draggingHandle = SymmetryAlignHandleId.None;
    private RightClickConfirmTracker _rightClick;
    private ScalarDragTracker _scalarDrag;
    private bool _didEditDuringDrag;

    // Drag snapshots preventing any initial jump on mouse-down
    private Point3d _scaleOrigin;
    private Vector3d _scaleAxis;
    private double _scaleBaseArmLength = 1.0;
    private double _scaleInitValue = 1.0;
    private double _scaleDragMin = -25.0;
    private double _scaleDragMax = 25.0;
    private double _centerInitStartScale = 1.0;
    private double _centerInitEndScale = 1.0;
    private double _centerStartBaseArm = 1.0;
    private double _centerEndBaseArm = 1.0;

    public SymmetryAlignMouseCallback(
        SymmetryAlignDisplayConduit conduit,
        Func<SymmetryAlignDefinition> getDefinition,
        Action<SymmetryAlignDefinition> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _conduit = conduit;
        _getDefinition = getDefinition;
        _onDefinitionEdited = onDefinitionEdited;
        _onDragCompleted = onDragCompleted;
        _onConfirmRequested = onConfirmRequested;
        _onRedrawRequested = onRedrawRequested;
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseDown(e);
            OnMouseDownCore(e);
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's native MouseCallback.
        }
    }

    private void OnMouseDownCore(MouseCallbackEventArgs e)
    {
        if (e.View is null)
            return;

        if (e.MouseButton == MouseButton.Right)
        {
            if (!Command.InCommand() && _draggingHandle == SymmetryAlignHandleId.None && !e.ShiftKeyDown && !e.CtrlKeyDown)
                _rightClick.Begin(e.ViewportPoint);
            return;
        }

        if (e.MouseButton != MouseButton.Left)
            return;

        if (Command.InCommand() && _draggingHandle == SymmetryAlignHandleId.None)
            return;

        SymmetryAlignHandleId hit = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
        if (hit == SymmetryAlignHandleId.None)
            return;

        if (hit == SymmetryAlignHandleId.ContinuityPill)
        {
            var def = _getDefinition();
            var next = (ContinuityOrder)(((int)def.Parameters.Continuity + 1) % 4);
            def.Parameters = def.Parameters with { Continuity = next };
            _conduit.HoveredHandle = hit;
            _onDefinitionEdited(def);
            _onDragCompleted();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        _draggingHandle = hit;
        _didEditDuringDrag = false;
        _scalarDrag.Reset();
        _conduit.ActiveHandle = hit;
        _conduit.HoveredHandle = hit;

        if (e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line initRay))
            SeedDragOnMouseDown(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, hit, initRay);

        e.Cancel = true;
        _onRedrawRequested();
    }

    protected override void OnMouseMove(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseMove(e);
            if (e.View is null)
                return;

            _rightClick.TrackMove(e.ViewportPoint);

            if (_draggingHandle == SymmetryAlignHandleId.None)
            {
                if (Command.InCommand())
                    return;

                if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                    return;
                _hoverThrottle.Restart();

                SymmetryAlignHandleId hover = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
                if (hover != _conduit.HoveredHandle)
                {
                    _conduit.HoveredHandle = hover;
                    _onRedrawRequested();
                }
                return;
            }

            e.Cancel = true;
            UpdateDrag(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, e.ShiftKeyDown, e.CtrlKeyDown);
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

            if (e.MouseButton == MouseButton.Right)
            {
                if (!Command.InCommand() && _draggingHandle == SymmetryAlignHandleId.None &&
                    !e.ShiftKeyDown && !e.CtrlKeyDown && _rightClick.TryConfirmOnRelease(e.ViewportPoint))
                {
                    e.Cancel = true;
                    Eto.Forms.Application.Instance.AsyncInvoke(_onConfirmRequested);
                }
                return;
            }

            if (e.MouseButton == MouseButton.Left && _draggingHandle != SymmetryAlignHandleId.None)
            {
                bool edited = _didEditDuringDrag;
                _draggingHandle = SymmetryAlignHandleId.None;
                _didEditDuringDrag = false;
                _scalarDrag.Reset();
                _conduit.ActiveHandle = SymmetryAlignHandleId.None;
                e.Cancel = true;

                if (edited)
                    _onDragCompleted();
                else
                    _onRedrawRequested();
            }
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's native MouseCallback.
        }
    }

    private void SeedDragOnMouseDown(RhinoViewport viewport, double screenX, double screenY, SymmetryAlignHandleId hit, Line initRay)
    {
        if (!_conduit.TryGetScaleArrowAnchor(hit, out var anchor))
            return;

        var def = _getDefinition();
        var p = def.Parameters;

        _scaleOrigin = anchor.BaseOrigin;
        _scaleAxis = anchor.ReferenceAxis;
        if (!_scaleAxis.Unitize())
            return;

        _scaleBaseArmLength = System.Math.Max(anchor.BaseArmLength, 1e-4);

        (double sStart, double sEnd) = GetCurrentScalePair(hit, p);
        _centerInitStartScale = sStart;
        _centerInitEndScale = sEnd;

        bool isCenter = IsCenterScaleHandle(hit);
        bool isStart = IsStartScaleHandle(hit);
        _scaleInitValue = isCenter ? 0.5 * (sStart + sEnd) : (isStart ? sStart : sEnd);
        _scaleDragMin = System.Math.Max(-50.0, System.Math.Min(-25.0, _scaleInitValue));
        _scaleDragMax = System.Math.Min(50.0, System.Math.Max(25.0, _scaleInitValue));

        (SymmetryAlignHandleId startId, SymmetryAlignHandleId endId) = GetScaleEndHandles(hit);
        _centerStartBaseArm = _conduit.TryGetScaleArrowAnchor(startId, out var startAnchor)
            ? System.Math.Max(startAnchor.BaseArmLength, 1e-4)
            : _scaleBaseArmLength;
        _centerEndBaseArm = _conduit.TryGetScaleArrowAnchor(endId, out var endAnchor)
            ? System.Math.Max(endAnchor.BaseArmLength, 1e-4)
            : _scaleBaseArmLength;

        if (MouseDragPrimitives.TryComputeAxisDragDistance(
                viewport, screenX, screenY, initRay, _scaleOrigin, _scaleAxis, out double initDist))
        {
            _scalarDrag.Seed(initDist / _scaleBaseArmLength, _scaleInitValue);
        }
    }

    private void UpdateDrag(RhinoViewport viewport, double screenX, double screenY, bool shiftHeld, bool ctrlHeld)
    {
        if (!viewport.GetFrustumLine(screenX, screenY, out Line mouseRay))
            return;

        if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                viewport, screenX, screenY, mouseRay, _scaleOrigin, _scaleAxis, out double rawDist))
        {
            return;
        }

        var def = _getDefinition();
        double sens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(def.DragSensitivity)
            * (ctrlHeld ? MouseDragPrimitives.CtrlFineMultiplier : 1.0);

        double rawScale = rawDist / _scaleBaseArmLength;
        double nextScale = _scalarDrag.Advance(rawScale, _scaleInitValue, sens, _scaleDragMin, _scaleDragMax);

        ApplyScaleHandleDrag(def, _draggingHandle, nextScale, shiftHeld);
        _didEditDuringDrag = true;
        _onDefinitionEdited(def);
    }

    private void ApplyScaleHandleDrag(SymmetryAlignDefinition def, SymmetryAlignHandleId handle, double nextScale, bool shiftHeld)
    {
        var p = def.Parameters;
        bool linkBoth = def.IsCurve || p.AlignStartEndTogether || shiftHeld;

        switch (handle)
        {
            case SymmetryAlignHandleId.StartTangentScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: true, p.StartTangentScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartTangentScale = val, EndTangentScale = val }
                    : p with { StartTangentScale = val };
                break;
            }

            case SymmetryAlignHandleId.EndTangentScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: true, p.EffectiveEndTangentScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartTangentScale = val, EndTangentScale = val }
                    : p with { EndTangentScale = val };
                break;
            }

            case SymmetryAlignHandleId.CenterTangentScale:
            {
                if (linkBoth)
                {
                    double val = FinalizeDragScale(nextScale, isG1: true, _scaleInitValue, _scaleDragMin, _scaleDragMax);
                    def.Parameters = p with { StartTangentScale = val, EndTangentScale = val };
                }
                else
                {
                    (double s, double e) = ComputeCenterScalePair(nextScale, isG1: true, p.StartTangentScale, p.EffectiveEndTangentScale);
                    def.Parameters = p with { StartTangentScale = s, EndTangentScale = e };
                }
                break;
            }

            case SymmetryAlignHandleId.StartCurvatureScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.StartCurvatureScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartCurvatureScale = val, EndCurvatureScale = val }
                    : p with { StartCurvatureScale = val };
                break;
            }

            case SymmetryAlignHandleId.EndCurvatureScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.EffectiveEndCurvatureScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartCurvatureScale = val, EndCurvatureScale = val }
                    : p with { EndCurvatureScale = val };
                break;
            }

            case SymmetryAlignHandleId.CenterCurvatureScale:
            {
                if (linkBoth)
                {
                    double val = FinalizeDragScale(nextScale, isG1: false, _scaleInitValue, _scaleDragMin, _scaleDragMax);
                    def.Parameters = p with { StartCurvatureScale = val, EndCurvatureScale = val };
                }
                else
                {
                    (double s, double e) = ComputeCenterScalePair(nextScale, isG1: false, p.StartCurvatureScale, p.EffectiveEndCurvatureScale);
                    def.Parameters = p with { StartCurvatureScale = s, EndCurvatureScale = e };
                }
                break;
            }

            case SymmetryAlignHandleId.StartG3Scale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.StartG3Scale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartG3Scale = val, EndG3Scale = val }
                    : p with { StartG3Scale = val };
                break;
            }

            case SymmetryAlignHandleId.EndG3Scale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.EffectiveEndG3Scale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartG3Scale = val, EndG3Scale = val }
                    : p with { EndG3Scale = val };
                break;
            }

            case SymmetryAlignHandleId.CenterG3Scale:
            {
                if (linkBoth)
                {
                    double val = FinalizeDragScale(nextScale, isG1: false, _scaleInitValue, _scaleDragMin, _scaleDragMax);
                    def.Parameters = p with { StartG3Scale = val, EndG3Scale = val };
                }
                else
                {
                    (double s, double e) = ComputeCenterScalePair(nextScale, isG1: false, p.StartG3Scale, p.EffectiveEndG3Scale);
                    def.Parameters = p with { StartG3Scale = s, EndG3Scale = e };
                }
                break;
            }
        }
    }

    private (double Start, double End) ComputeCenterScalePair(
        double nextScale,
        bool isG1,
        double prevStart,
        double prevEnd)
    {
        double sRaw, eRaw;
        if (_centerInitStartScale * _centerInitEndScale > 0.0 &&
            System.Math.Abs(_centerInitStartScale + _centerInitEndScale) > 0.1)
        {
            double initRef = 0.5 * (_centerInitStartScale + _centerInitEndScale);
            double ratio = nextScale / initRef;
            sRaw = _centerInitStartScale * ratio;
            eRaw = _centerInitEndScale * ratio;
        }
        else
        {
            double deltaLen = (nextScale - _scaleInitValue) * _scaleBaseArmLength;
            sRaw = _centerInitStartScale + deltaLen / _centerStartBaseArm;
            eRaw = _centerInitEndScale + deltaLen / _centerEndBaseArm;
        }

        double sMin = System.Math.Max(-50.0, System.Math.Min(-25.0, _centerInitStartScale));
        double sMax = System.Math.Min(50.0, System.Math.Max(25.0, _centerInitStartScale));
        double eMin = System.Math.Max(-50.0, System.Math.Min(-25.0, _centerInitEndScale));
        double eMax = System.Math.Min(50.0, System.Math.Max(25.0, _centerInitEndScale));

        return (
            FinalizeDragScale(sRaw, isG1, prevStart, sMin, sMax),
            FinalizeDragScale(eRaw, isG1, prevEnd, eMin, eMax));
    }

    private static double FinalizeDragScale(double raw, bool isG1, double prevValue, double minVal, double maxVal)
    {
        double clamped = System.Math.Clamp(raw, minVal, maxVal);
        if (isG1 && System.Math.Abs(clamped) < 0.03)
        {
            clamped = clamped < 0.0
                ? -0.03
                : (clamped > 0.0 ? 0.03 : (prevValue < 0.0 ? -0.03 : 0.03));
        }
        return System.Math.Round(clamped, 3);
    }

    private static bool IsCenterScaleHandle(SymmetryAlignHandleId handle) => handle is
        SymmetryAlignHandleId.CenterTangentScale or SymmetryAlignHandleId.CenterCurvatureScale or SymmetryAlignHandleId.CenterG3Scale;

    private static bool IsStartScaleHandle(SymmetryAlignHandleId handle) => handle is
        SymmetryAlignHandleId.StartTangentScale or SymmetryAlignHandleId.StartCurvatureScale or SymmetryAlignHandleId.StartG3Scale;

    private static (SymmetryAlignHandleId Start, SymmetryAlignHandleId End) GetScaleEndHandles(SymmetryAlignHandleId handle) => handle switch
    {
        SymmetryAlignHandleId.StartTangentScale or SymmetryAlignHandleId.CenterTangentScale or SymmetryAlignHandleId.EndTangentScale =>
            (SymmetryAlignHandleId.StartTangentScale, SymmetryAlignHandleId.EndTangentScale),
        SymmetryAlignHandleId.StartCurvatureScale or SymmetryAlignHandleId.CenterCurvatureScale or SymmetryAlignHandleId.EndCurvatureScale =>
            (SymmetryAlignHandleId.StartCurvatureScale, SymmetryAlignHandleId.EndCurvatureScale),
        _ => (SymmetryAlignHandleId.StartG3Scale, SymmetryAlignHandleId.EndG3Scale)
    };

    private static (double Start, double End) GetCurrentScalePair(SymmetryAlignHandleId handle, SymmetryAlignParameters p) => handle switch
    {
        SymmetryAlignHandleId.StartTangentScale or SymmetryAlignHandleId.CenterTangentScale or SymmetryAlignHandleId.EndTangentScale =>
            (p.StartTangentScale, p.EffectiveEndTangentScale),
        SymmetryAlignHandleId.StartCurvatureScale or SymmetryAlignHandleId.CenterCurvatureScale or SymmetryAlignHandleId.EndCurvatureScale =>
            (p.StartCurvatureScale, p.EffectiveEndCurvatureScale),
        _ => (p.StartG3Scale, p.EffectiveEndG3Scale)
    };

    private SymmetryAlignHandleId HitTestHandles(RhinoViewport viewport, double screenX, double screenY)
    {
        if (_conduit.Output is not { Success: true } || _conduit.Definition is null)
            return SymmetryAlignHandleId.None;

        if (_conduit.TryGetContinuityPillHitRect(viewport, out RectangleF contRect, out _, out _) &&
            contRect.Contains((float)screenX, (float)screenY))
        {
            return SymmetryAlignHandleId.ContinuityPill;
        }

        SymmetryAlignHandleId best = SymmetryAlignHandleId.None;
        double bestDist = MouseDragPrimitives.DefaultHitRadiusPixels;

        void TestScale(SymmetryAlignHandleId id)
        {
            if (!_conduit.TryGetScaleArrowSegment(viewport, id, out Point3d segA, out Point3d segB, out _))
                return;

            if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, segA, segB, bestDist, out double d))
            {
                bestDist = d;
                best = id;
            }
        }

        TestScale(SymmetryAlignHandleId.StartTangentScale);
        TestScale(SymmetryAlignHandleId.CenterTangentScale);
        TestScale(SymmetryAlignHandleId.EndTangentScale);

        TestScale(SymmetryAlignHandleId.StartCurvatureScale);
        TestScale(SymmetryAlignHandleId.CenterCurvatureScale);
        TestScale(SymmetryAlignHandleId.EndCurvatureScale);

        TestScale(SymmetryAlignHandleId.StartG3Scale);
        TestScale(SymmetryAlignHandleId.CenterG3Scale);
        TestScale(SymmetryAlignHandleId.EndG3Scale);

        return best;
    }
}
