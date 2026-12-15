using System;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Square;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Commands;
using Rhino.Display;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for Alias-style Square viewport interaction (Phase 1):
/// - Left-click on any of the 4 edge continuity pill tags cycles continuity
///   (Free -> G0 -> G1 -> G2 -> Free on surface-backed edges; Free -> G0 -> Free on free curves)
/// - Hover highlights the hovered edge pill and boundary curve
/// - Quick right-click (&lt; 5px) confirms and commits without interfering with right-drag orbit/pan
/// </summary>
public sealed class SquareMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly SquareDisplayConduit _conduit;
    private readonly Func<SquareDefinition> _getDefinition;
    private readonly Action<SquareDefinition> _onDefinitionEdited;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private RightClickConfirmTracker _rightClick;

    public SquareMouseCallback(
        SquareDisplayConduit conduit,
        Func<SquareDefinition> getDefinition,
        Action<SquareDefinition> onDefinitionEdited,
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
                if (!Command.InCommand() && !e.ShiftKeyDown && !e.CtrlKeyDown)
                    _rightClick.Begin(e.ViewportPoint);
                return;
            }

            if (e.MouseButton != MouseButton.Left || Command.InCommand())
                return;

            int hitEdge = HitTestEdgePills(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (hitEdge < 0)
                return;

            var def = _getDefinition();
            bool hasSurface = _conduit.Output?.EdgeHasSurface[hitEdge] ?? def.EdgeHasSupportSurface(hitEdge);
            var edgeSettings = def.Parameters.GetEdge(hitEdge);
            var nextCont = CycleContinuity(edgeSettings.Continuity, hasSurface);

            def.Parameters = def.Parameters.WithEdge(hitEdge, edgeSettings with { Continuity = nextCont });
            _conduit.HoveredEdgeIndex = hitEdge;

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

            int hovered = HitTestEdgePills(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (hovered != _conduit.HoveredEdgeIndex)
            {
                _conduit.HoveredEdgeIndex = hovered;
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

    private int HitTestEdgePills(RhinoViewport viewport, double screenX, double screenY)
    {
        if (_conduit.Output is not { SolveResult.Success: true } || _conduit.Definition is not { ShowContinuityLabels: true })
            return -1;

        for (int i = 0; i < 4; i++)
        {
            if (_conduit.TryGetEdgePillHitRect(viewport, i, out RectangleF rect, out _, out _) &&
                rect.Contains((float)screenX, (float)screenY))
            {
                return i;
            }
        }

        return -1;
    }

    private static SquareEdgeContinuity CycleContinuity(SquareEdgeContinuity current, bool hasSurface)
    {
        if (!hasSurface)
        {
            return current == SquareEdgeContinuity.Free
                ? SquareEdgeContinuity.G0
                : SquareEdgeContinuity.Free;
        }

        return current switch
        {
            SquareEdgeContinuity.Free => SquareEdgeContinuity.G0,
            SquareEdgeContinuity.G0 => SquareEdgeContinuity.G1,
            SquareEdgeContinuity.G1 => SquareEdgeContinuity.G2,
            _ => SquareEdgeContinuity.Free
        };
    }
}
