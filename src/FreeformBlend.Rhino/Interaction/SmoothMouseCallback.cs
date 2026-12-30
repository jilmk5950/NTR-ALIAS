using System;
using System.Collections.Generic;
using System.Diagnostics;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Smooth;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Commands;
using Rhino.Display;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for direct 3D viewport hull-row picking in Freeform Smooth:
/// - Hover highlights the nearest CV hull row under the cursor in HullRows scope
/// - Left-click selects a single hull row (replaces current selection)
/// - Shift + Left-click toggles/adds hull rows
/// - Quick right-click (&lt; 5px) confirms and commits without interfering with right-drag orbit
/// </summary>
public sealed class SmoothMouseCallback : MouseCallback
{
    private const long HoverThrottleMs = 16;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly SmoothDisplayConduit _conduit;
    private readonly Func<SmoothParameters> _getParameters;
    private readonly Func<IReadOnlyList<BSplineSurfaceData>> _getHitTestSurfaces;
    private readonly Action<SmoothHullRowRef, bool> _onHullRowClicked;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private RightClickConfirmTracker _rightClick;

    public SmoothMouseCallback(
        SmoothDisplayConduit conduit,
        Func<SmoothParameters> getParameters,
        Func<IReadOnlyList<BSplineSurfaceData>> getHitTestSurfaces,
        Action<SmoothHullRowRef, bool> onHullRowClicked,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _conduit = conduit;
        _getParameters = getParameters;
        _getHitTestSurfaces = getHitTestSurfaces;
        _onHullRowClicked = onHullRowClicked;
        _onConfirmRequested = onConfirmRequested;
        _onRedrawRequested = onRedrawRequested;
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseDown(e);
            if (e.View is null || Command.InCommand())
                return;

            if (e.MouseButton == MouseButton.Right)
            {
                if (!e.ShiftKeyDown && !e.CtrlKeyDown)
                    _rightClick.Begin(e.ViewportPoint);
                return;
            }

            if (e.MouseButton != MouseButton.Left)
                return;

            var parameters = _getParameters();
            if (parameters.TargetScope != SmoothTargetScope.HullRows)
                return;

            var surfaces = _getHitTestSurfaces();
            if (surfaces.Count == 0)
                return;

            if (SmoothGeometryBridge.TryHitTestHullRow(
                    e.View.ActiveViewport,
                    e.ViewportPoint.X,
                    e.ViewportPoint.Y,
                    surfaces,
                    out SmoothHullRowRef hitRow))
            {
                e.Cancel = true;
                _onHullRowClicked(hitRow, e.ShiftKeyDown);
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

            if (_hoverThrottle.ElapsedMilliseconds < HoverThrottleMs)
                return;
            _hoverThrottle.Restart();

            var parameters = _getParameters();
            SmoothHullRowRef? nextHover = null;

            if (parameters.TargetScope == SmoothTargetScope.HullRows)
            {
                var surfaces = _getHitTestSurfaces();
                if (surfaces.Count > 0 &&
                    SmoothGeometryBridge.TryHitTestHullRow(
                        e.View.ActiveViewport,
                        e.ViewportPoint.X,
                        e.ViewportPoint.Y,
                        surfaces,
                        out SmoothHullRowRef hitRow))
                {
                    nextHover = hitRow;
                }
            }

            if (nextHover != _conduit.HoveredHullRow)
            {
                _conduit.HoveredHullRow = nextHover;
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
            if (e.MouseButton == MouseButton.Right &&
                !Command.InCommand() &&
                !e.ShiftKeyDown && !e.CtrlKeyDown &&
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
}
