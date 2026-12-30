using System;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for Alias 2026.1-style Accelerated Surface viewport interaction:
/// - Priority 0: click Continuity pill (G1->G2->G3) and Start/End Flow badges (Default->EdgeAlign->Perpendicular)
/// - Priority 1: drag Length arrow (signed when flippable), Normal Distance arrow (signed), Form Factor marker (0.1..2.0)
/// - Ctrl fine drag (0.15x) + sensitivity scaling + short right-click (&lt; 5px) confirm via <see cref="RightClickConfirmTracker"/>
/// </summary>
public sealed class AcceleratedSurfaceMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;
    private const double MinLengthMag = 0.1;
    private const double MaxLengthMag = 100000.0;
    private const double MinNormalDist = -100000.0;
    private const double MaxNormalDist = 100000.0;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly AcceleratedSurfaceDisplayConduit _conduit;
    private readonly Func<AcceleratedSurfaceDefinition> _getDefinition;
    private readonly Action<AcceleratedSurfaceDefinition, bool> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private AcceleratedSurfaceHandleKind _draggingHandle = AcceleratedSurfaceHandleKind.None;
    private Point3d _dragOrigin = Point3d.Unset;
    private Vector3d _dragAxis = Vector3d.Unset;
    private double _dragInitialValue;
    private double _dragFormFactorSpan = 1.0;
    private ScalarDragTracker _scalarTracker;
    private RightClickConfirmTracker _rightClick;

    public AcceleratedSurfaceMouseCallback(
        AcceleratedSurfaceDisplayConduit conduit,
        Func<AcceleratedSurfaceDefinition> getDefinition,
        Action<AcceleratedSurfaceDefinition, bool> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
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
            if (e.View is null || Command.InCommand())
                return;

            var vp = e.View.ActiveViewport;
            if (e.MouseButton == MouseButton.Right)
            {
                if (!e.ShiftKeyDown && !e.CtrlKeyDown && _draggingHandle == AcceleratedSurfaceHandleKind.None)
                    _rightClick.Begin(e.ViewportPoint);
                return;
            }

            if (e.MouseButton != MouseButton.Left)
                return;

            var hit = HitTestHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (hit == AcceleratedSurfaceHandleKind.None)
                return;

            var def = _getDefinition();

            switch (hit)
            {
                case AcceleratedSurfaceHandleKind.ContinuityPill:
                    def.Parameters = def.Parameters with
                    {
                        Continuity = CycleContinuity(def.Parameters.Continuity)
                    };
                    e.Cancel = true;
                    _onDefinitionEdited(def, false);
                    return;

                case AcceleratedSurfaceHandleKind.StartFlowBadge:
                    def.Parameters = def.Parameters with
                    {
                        StartFlow = CycleFlowMode(def.Parameters.StartFlow)
                    };
                    e.Cancel = true;
                    _onDefinitionEdited(def, false);
                    return;

                case AcceleratedSurfaceHandleKind.EndFlowBadge:
                    def.Parameters = def.Parameters with
                    {
                        EndFlow = CycleFlowMode(def.Parameters.EndFlow)
                    };
                    e.Cancel = true;
                    _onDefinitionEdited(def, false);
                    return;

                case AcceleratedSurfaceHandleKind.LengthArrow:
                    if (!_conduit.TryGetLengthHandleGeometry(vp, out Point3d lOrig, out Vector3d lDir, out _, out _, out _))
                        return;
                    _draggingHandle = AcceleratedSurfaceHandleKind.LengthArrow;
                    _conduit.ActiveHandle = _draggingHandle;
                    _dragOrigin = lOrig;
                    _dragAxis = lDir;
                    _dragAxis.Unitize();
                    _dragInitialValue = def.Parameters.Length;
                    SeedAxisDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue, scale: 1.0);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;

                case AcceleratedSurfaceHandleKind.NormalDistanceArrow:
                    if (!_conduit.TryGetNormalDistanceHandleGeometry(vp, out Point3d nOrig, out Vector3d nDir, out _, out _))
                        return;
                    _draggingHandle = AcceleratedSurfaceHandleKind.NormalDistanceArrow;
                    _conduit.ActiveHandle = _draggingHandle;
                    _dragOrigin = nOrig;
                    _dragAxis = nDir;
                    _dragAxis.Unitize();
                    _dragInitialValue = def.Parameters.NormalDistance;
                    SeedAxisDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue, scale: 1.0);
                    e.Cancel = true;
                    _onRedrawRequested();
                    return;

                case AcceleratedSurfaceHandleKind.FormFactorHandle:
                    if (!_conduit.TryGetFormFactorHandleGeometry(out Point3d ffStart, out _, out Vector3d ffAxis, out double ffSpan, out _))
                        return;
                    _draggingHandle = AcceleratedSurfaceHandleKind.FormFactorHandle;
                    _conduit.ActiveHandle = _draggingHandle;
                    _dragOrigin = ffStart;
                    _dragAxis = ffAxis;
                    _dragAxis.Unitize();
                    _dragFormFactorSpan = System.Math.Max(ffSpan, 1e-3);
                    _dragInitialValue = def.Parameters.EffectiveFormFactor;
                    SeedAxisDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue, scale: 1.9 / _dragFormFactorSpan);
                    e.Cancel = true;
                    _onRedrawRequested();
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
            if (_draggingHandle != AcceleratedSurfaceHandleKind.None)
            {
                HandleDragMove(e, vp);
                e.Cancel = true;
                return;
            }

            if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                return;
            _hoverThrottle.Restart();

            var hovered = HitTestHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (hovered != _conduit.HoveredHandle)
            {
                _conduit.HoveredHandle = hovered;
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

            if (e.MouseButton == MouseButton.Left && _draggingHandle != AcceleratedSurfaceHandleKind.None)
            {
                _draggingHandle = AcceleratedSurfaceHandleKind.None;
                _conduit.ActiveHandle = AcceleratedSurfaceHandleKind.None;
                _scalarTracker.Reset();
                e.Cancel = true;
                _onDragCompleted();
                return;
            }

            if (e.MouseButton == MouseButton.Right &&
                !Command.InCommand() &&
                !e.ShiftKeyDown &&
                !e.CtrlKeyDown &&
                _rightClick.TryConfirmOnRelease(e.ViewportPoint))
            {
                e.Cancel = true;
                Eto.Forms.Application.Instance.AsyncInvoke(_onConfirmRequested);
            }
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's native MouseCallback.
        }
    }

    private void HandleDragMove(MouseCallbackEventArgs e, RhinoViewport vp)
    {
        if (!vp.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line mouseRay))
            return;

        if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                vp, e.ViewportPoint.X, e.ViewportPoint.Y, mouseRay, _dragOrigin, _dragAxis, out double dist))
        {
            return;
        }

        var def = _getDefinition();
        double baseSens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(def.DragSensitivity);
        double sens = e.CtrlKeyDown ? baseSens * MouseDragPrimitives.CtrlFineMultiplier : baseSens;

        if (_draggingHandle == AcceleratedSurfaceHandleKind.LengthArrow)
        {
            bool canFlip = _conduit.Output?.CanFlipLengthSide ?? def.CanFlipLengthSide;
            double minVal = canFlip ? -MaxLengthMag : MinLengthMag;
            double nextLen = _scalarTracker.Advance(dist, _dragInitialValue, sens, minVal, MaxLengthMag);
            if (canFlip && System.Math.Abs(nextLen) < MinLengthMag)
                nextLen = nextLen < 0.0 ? -MinLengthMag : MinLengthMag;

            if (System.Math.Abs(nextLen - def.Parameters.Length) > 1e-4)
            {
                def.Parameters = def.Parameters with { Length = nextLen };
                _onDefinitionEdited(def, true);
            }
        }
        else if (_draggingHandle == AcceleratedSurfaceHandleKind.NormalDistanceArrow)
        {
            double nextNormal = _scalarTracker.Advance(dist, _dragInitialValue, sens, MinNormalDist, MaxNormalDist);
            if (System.Math.Abs(nextNormal - def.Parameters.NormalDistance) > 1e-4)
            {
                def.Parameters = def.Parameters with { NormalDistance = nextNormal };
                _onDefinitionEdited(def, true);
            }
        }
        else if (_draggingHandle == AcceleratedSurfaceHandleKind.FormFactorHandle)
        {
            double scale = 1.9 / _dragFormFactorSpan;
            double nextFf = _scalarTracker.Advance(dist * scale, _dragInitialValue, sens, 0.10, 2.00);
            if (System.Math.Abs(nextFf - def.Parameters.FormFactor) > 1e-4)
            {
                def.Parameters = def.Parameters with { FormFactor = nextFf };
                _onDefinitionEdited(def, true);
            }
        }
    }

    private void SeedAxisDrag(RhinoViewport vp, double screenX, double screenY, double initialValue, double scale)
    {
        _scalarTracker.Reset();
        if (vp.GetFrustumLine(screenX, screenY, out Line mouseRay) &&
            MouseDragPrimitives.TryComputeAxisDragDistance(vp, screenX, screenY, mouseRay, _dragOrigin, _dragAxis, out double dist))
        {
            _scalarTracker.Seed(dist * scale, initialValue);
        }
    }

    private AcceleratedSurfaceHandleKind HitTestHandles(RhinoViewport vp, double screenX, double screenY)
    {
        System.Drawing.Point pt = new((int)System.Math.Round(screenX), (int)System.Math.Round(screenY));

        // Priority 0: 2D HUD Continuity pill & Start/End Flow badges
        if (_conduit.TryGetContinuityPillRect(vp, out RectangleF contRect, out _, out _) && contRect.Contains(pt))
            return AcceleratedSurfaceHandleKind.ContinuityPill;

        if (_conduit.Output is { IsClosedLoop: false })
        {
            if (_conduit.TryGetFlowBadgeRect(vp, isStart: true, out RectangleF startRect, out _, out _) && startRect.Contains(pt))
                return AcceleratedSurfaceHandleKind.StartFlowBadge;
            if (_conduit.TryGetFlowBadgeRect(vp, isStart: false, out RectangleF endRect, out _, out _) && endRect.Contains(pt))
                return AcceleratedSurfaceHandleKind.EndFlowBadge;
        }

        // Priority 1: Form Factor slider marker, Normal Distance arrow, Length arrow
        if (_conduit.TryGetFormFactorHandleGeometry(out _, out _, out _, out _, out Point3d ffMarker) &&
            MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, ffMarker, 16.0, out _))
        {
            return AcceleratedSurfaceHandleKind.FormFactorHandle;
        }

        if (_conduit.TryGetNormalDistanceHandleGeometry(vp, out Point3d nOrig, out _, out Point3d nTip, out _) &&
            (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, nTip, 18.0, out _) ||
             MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, nOrig, nTip, 13.0, out _)))
        {
            return AcceleratedSurfaceHandleKind.NormalDistanceArrow;
        }

        if (_conduit.TryGetLengthHandleGeometry(vp, out Point3d lOrig, out Vector3d lDir, out Point3d lTip, out double lenWorld, out bool canFlip))
        {
            if (canFlip)
            {
                Point3d center = lOrig + lDir * (lenWorld * 0.1);
                Point3d pA = center - lDir * (lenWorld * 0.5);
                Point3d pB = center + lDir * (lenWorld * 0.5);
                if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, pB, 18.0, out _) ||
                    MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, pA, 18.0, out _) ||
                    MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, pA, pB, 14.0, out _))
                {
                    return AcceleratedSurfaceHandleKind.LengthArrow;
                }
            }
            else if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, lTip, 18.0, out _) ||
                     MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, lOrig, lTip, 14.0, out _))
            {
                return AcceleratedSurfaceHandleKind.LengthArrow;
            }
        }

        return AcceleratedSurfaceHandleKind.None;
    }

    private static ContinuityOrder CycleContinuity(ContinuityOrder current) => current switch
    {
        ContinuityOrder.G1 => ContinuityOrder.G2,
        ContinuityOrder.G2 => ContinuityOrder.G3,
        _ => ContinuityOrder.G1
    };

    private static AcceleratedFlowMode CycleFlowMode(AcceleratedFlowMode current) => current switch
    {
        AcceleratedFlowMode.Default => AcceleratedFlowMode.EdgeAlign,
        AcceleratedFlowMode.EdgeAlign => AcceleratedFlowMode.Perpendicular,
        _ => AcceleratedFlowMode.Default
    };
}
