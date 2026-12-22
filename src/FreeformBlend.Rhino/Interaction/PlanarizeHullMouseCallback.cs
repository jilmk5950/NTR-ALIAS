using System;
using System.Collections.Generic;
using System.Diagnostics;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Commands;
using Rhino.Display;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for direct 3D viewport hull-line picking in Planarize Hull:
/// - Hover highlights the nearest CV hull row under the cursor in Single mode
/// - Left-click selects a single hull row (replaces current selection)
/// - Shift + Left-click toggles/adds hull rows across one or multiple single-face surfaces onto one shared plane
/// - Quick right-click (&lt; 5px) confirms and commits In-Place without interfering with right-drag orbit
/// </summary>
public sealed class PlanarizeHullMouseCallback : MouseCallback
{
    private const long HoverThrottleMs = 16;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly PlanarizeHullDisplayConduit _conduit;
    private readonly Func<PlanarizeHullParameters> _getParameters;
    private readonly Func<IReadOnlyList<BSplineSurfaceData>> _getHitTestSurfaces;
    private readonly Action<PlanarizeHullRowRef, bool, RhinoView> _onHullRowClicked;
    private readonly Func<RhinoView, System.Drawing.Point, bool, bool> _onShiftPickAdditionalSurface;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private RightClickConfirmTracker _rightClick;

    public PlanarizeHullMouseCallback(
        PlanarizeHullDisplayConduit conduit,
        Func<PlanarizeHullParameters> getParameters,
        Func<IReadOnlyList<BSplineSurfaceData>> getHitTestSurfaces,
        Action<PlanarizeHullRowRef, bool, RhinoView> onHullRowClicked,
        Func<RhinoView, System.Drawing.Point, bool, bool> onShiftPickAdditionalSurface,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _conduit = conduit;
        _getParameters = getParameters;
        _getHitTestSurfaces = getHitTestSurfaces;
        _onHullRowClicked = onHullRowClicked;
        _onShiftPickAdditionalSurface = onShiftPickAdditionalSurface;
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
            var surfaces = _getHitTestSurfaces();

            if (parameters.Type == PlanarizeHullType.Single)
            {
                if (PlanarizeHullGeometryBridge.TryHitTestHullRow(
                        e.View.ActiveViewport,
                        e.ViewportPoint.X,
                        e.ViewportPoint.Y,
                        surfaces,
                        out PlanarizeHullRowRef hitRow))
                {
                    e.Cancel = true;
                    _onHullRowClicked(hitRow, e.ShiftKeyDown, e.View);
                    return;
                }

                // Shift+Click on another single-face surface in the document adds it and picks its nearest hull row.
                if (e.ShiftKeyDown && _onShiftPickAdditionalSurface(e.View, e.ViewportPoint, true))
                {
                    e.Cancel = true;
                }
            }
            else if (e.ShiftKeyDown)
            {
                // In All U / All V / U and V modes, Shift+Click on another surface adds it to the batch.
                if (_onShiftPickAdditionalSurface(e.View, e.ViewportPoint, false))
                {
                    e.Cancel = true;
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

            if (_hoverThrottle.ElapsedMilliseconds < HoverThrottleMs)
                return;
            _hoverThrottle.Restart();

            var parameters = _getParameters();
            PlanarizeHullRowRef? nextHover = null;

            if (parameters.Type == PlanarizeHullType.Single)
            {
                var surfaces = _getHitTestSurfaces();
                if (PlanarizeHullGeometryBridge.TryHitTestHullRow(
                        e.View.ActiveViewport,
                        e.ViewportPoint.X,
                        e.ViewportPoint.Y,
                        surfaces,
                        out PlanarizeHullRowRef hitRow))
                {
                    nextHover = hitRow;
                }
            }

            if (nextHover != _conduit.HoveredRow)
            {
                _conduit.HoveredRow = nextHover;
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
