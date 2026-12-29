using System;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Rail;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for Alias-style Rail viewport interaction (Phase 1):
/// - Left-click on any active boundary continuity pill tag cycles continuity
///   (Free -> G0 -> G1 -> G2 -> Free on surface-backed boundaries; Free -> G0 -> Free on free curves)
/// - Hover highlights the hovered boundary pill and curve
/// - Right-click on a corner Warning Arrow prints the exact boundary gap to the command line
/// - Quick right-click (&lt; 5px) elsewhere confirms and commits without interfering with right-drag orbit/pan
/// </summary>
public sealed class RailMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly RailDisplayConduit _conduit;
    private readonly Func<RailDefinition> _getDefinition;
    private readonly Action<RailDefinition> _onDefinitionEdited;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private RightClickConfirmTracker _rightClick;
    private bool _rightClickHandledByWarning;

    public RailMouseCallback(
        RailDisplayConduit conduit,
        Func<RailDefinition> getDefinition,
        Action<RailDefinition> onDefinitionEdited,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _conduit = conduit ?? throw new ArgumentNullException(nameof(conduit));
        _getDefinition = getDefinition ?? throw new ArgumentNullException(nameof(getDefinition));
        _onDefinitionEdited = onDefinitionEdited ?? throw new ArgumentNullException(nameof(onDefinitionEdited));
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

            if (e.MouseButton == MouseButton.Right)
            {
                _rightClickHandledByWarning = false;
                if (!Command.InCommand() && !e.ShiftKeyDown && !e.CtrlKeyDown)
                {
                    if (_conduit.TryHitTestWarningArrow(
                            e.View.ActiveViewport,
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

            int hitSlot = HitTestBoundaryPills(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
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
            _onDefinitionEdited(def);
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

            if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                return;
            _hoverThrottle.Restart();

            int hovered = HitTestBoundaryPills(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
            int hoveredWarn = -1;
            if (hovered < 0 && _conduit.TryHitTestWarningArrow(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, out int wIdx, out _))
                hoveredWarn = wIdx;

            if (hovered != _conduit.HoveredSlotIndex || hoveredWarn != _conduit.HoveredWarningIndex)
            {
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
