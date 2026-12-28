using System;
using System.Diagnostics;
using FreeformBlend.Core.Draft;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Commands;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for Alias 2026-style Multi-Surface Draft viewport interaction:
/// - Priority hit-test: Flip arrow click -> Length tip drag -> Angle mid-shaft dot drag -> quick right-click confirm
/// - Ctrl fine drag (0.15x) + drag sensitivity scaling + safe right-drag viewport orbit passthrough
/// </summary>
public sealed class DraftMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;
    private const double MinLength = 0.01;
    private const double MaxLength = 100000.0;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly DraftDisplayConduit _conduit;
    private readonly Func<DraftDefinition> _getDefinition;
    private readonly Action<DraftDefinition, bool> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private DraftHandleKind _draggingHandle = DraftHandleKind.None;
    private Point3d _dragOrigin = Point3d.Unset;
    private Vector3d _dragAxis = Vector3d.Unset;
    private double _dragInitialValue;
    private ScalarDragTracker _scalarTracker;
    private RightClickConfirmTracker _rightClick;

    public DraftMouseCallback(
        DraftDisplayConduit conduit,
        Func<DraftDefinition> getDefinition,
        Action<DraftDefinition, bool> onDefinitionEdited,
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
                if (!e.ShiftKeyDown && !e.CtrlKeyDown && _draggingHandle == DraftHandleKind.None)
                    _rightClick.Begin(e.ViewportPoint);
                return;
            }

            if (e.MouseButton != MouseButton.Left)
                return;

            DraftHandleKind hit = HitTestHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (hit == DraftHandleKind.None)
                return;

            var def = _getDefinition();
            if (!_conduit.TryGetManipulatorGeometry(
                    vp,
                    out Point3d origin,
                    out Vector3d flangeDir,
                    out Point3d lengthTip,
                    out Point3d angleDot,
                    out _,
                    out _,
                    out _))
            {
                return;
            }

            switch (hit)
            {
                case DraftHandleKind.FlipArrow:
                    def.Parameters = def.Parameters with { FlipDirection = !def.Parameters.FlipDirection };
                    e.Cancel = true;
                    _onDefinitionEdited(def, false);
                    return;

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

            DraftHandleKind hovered = HitTestHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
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

            if (e.MouseButton == MouseButton.Left && _draggingHandle != DraftHandleKind.None)
            {
                _draggingHandle = DraftHandleKind.None;
                _conduit.ActiveHandle = DraftHandleKind.None;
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

        if (_draggingHandle == DraftHandleKind.LengthTip)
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
                DraftHandleKind.CrownArrow when p.CrownMode == FreeformBlend.Core.Models.CrownMode.Proportional =>
                    dist / System.Math.Max((p.DoubleSided && p.DoubleSidedSingleSurface) ? (2.0 * p.EffectiveLength) : p.EffectiveLength, 1e-3),
                _ => dist
            };
            _scalarTracker.Seed(seedDist, initialValue);
        }
    }

    private DraftHandleKind HitTestHandles(RhinoViewport vp, double screenX, double screenY)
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
            return DraftHandleKind.None;
        }

        // Priority 1: Flip arrow click
        if (MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, flipBase, flipTip, 16.0, out _))
            return DraftHandleKind.FlipArrow;

        // Priority 2: Length tip drag
        if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, lengthTip, 18.0, out _))
            return DraftHandleKind.LengthTip;

        // Priority 3: Curved rotation-arc arrow handle for Angle
        if (_conduit.TryGetAngleArcPoints(vp, out Point3d[] arcPts, out _, out _, out _, out _) &&
            arcPts.Length >= 2)
        {
            for (int i = 0; i < arcPts.Length - 1; i++)
            {
                if (MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, arcPts[i], arcPts[i + 1], 13.0, out _))
                    return DraftHandleKind.AngleDot;
            }
        }
        else if (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, angleDot, 16.0, out _))
        {
            return DraftHandleKind.AngleDot;
        }

        // Priority 4: Crown arch-height arrow
        if (_conduit.TryGetCrownHandleGeometry(vp, out Point3d crownBase, out Point3d crownTip, out _) &&
            (MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, crownTip, 18.0, out _) ||
             MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, crownBase, crownTip, 14.0, out _)))
        {
            return DraftHandleKind.CrownArrow;
        }

        // Fallback: clicking along the upper half of the length shaft also grabs LengthTip
        Point3d mid = (origin + lengthTip) * 0.5;
        if (MouseDragPrimitives.TryHitTestSegment(vp, screenX, screenY, mid, lengthTip, 14.0, out _))
            return DraftHandleKind.LengthTip;

        return DraftHandleKind.None;
    }
}
