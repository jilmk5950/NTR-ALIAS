using System;
using FreeformBlend.Rhino.Shared;
using Rhino.Commands;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for Curve Planarize viewport confirmation:
/// intercepts quick right-clicks (&lt; 5px) to confirm and commit without triggering
/// Rhino's default repeat-last-command behavior or interfering with right-drag orbit.
/// </summary>
public sealed class CurvePlanarizeMouseCallback : MouseCallback
{
    private readonly Action _onConfirmRequested;
    private RightClickConfirmTracker _rightClick;

    public CurvePlanarizeMouseCallback(Action onConfirmRequested)
    {
        _onConfirmRequested = onConfirmRequested ?? throw new ArgumentNullException(nameof(onConfirmRequested));
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        try
        {
            base.OnMouseDown(e);
            if (e.View is null || Command.InCommand())
                return;

            if (e.MouseButton == MouseButton.Right && !e.ShiftKeyDown && !e.CtrlKeyDown)
                _rightClick.Begin(e.ViewportPoint);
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
