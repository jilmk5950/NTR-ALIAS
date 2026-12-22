using System;
using System.Drawing;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Lightweight viewport mouse callback for <c>FreeformSymmetricModeling</c>:
/// highlights and handles clicks on the 2D Master Side flip pill.
/// </summary>
public sealed class SymmetricModelingMouseCallback : MouseCallback
{
    private readonly SymmetricModelingDisplayConduit _conduit;
    private readonly Action _onFlipMasterSide;
    private readonly Action _redraw;

    public SymmetricModelingMouseCallback(
        SymmetricModelingDisplayConduit conduit,
        Action onFlipMasterSide,
        Action redraw)
    {
        _conduit = conduit ?? throw new ArgumentNullException(nameof(conduit));
        _onFlipMasterSide = onFlipMasterSide ?? throw new ArgumentNullException(nameof(onFlipMasterSide));
        _redraw = redraw ?? throw new ArgumentNullException(nameof(redraw));
    }

    protected override void OnMouseMove(MouseCallbackEventArgs e)
    {
        if (e.View?.ActiveViewport is null || _conduit.HasLivePickPreview)
            return;

        bool hit = _conduit.TryGetMasterPillHitRect(e.View.ActiveViewport, out RectangleF rect, out _)
                   && rect.Contains(e.ViewportPoint.X, e.ViewportPoint.Y);

        if (hit != _conduit.IsPillHovered)
        {
            _conduit.IsPillHovered = hit;
            _redraw();
        }
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        if (e.MouseButton != MouseButton.Left || e.View?.ActiveViewport is null || _conduit.HasLivePickPreview)
            return;

        if (_conduit.TryGetMasterPillHitRect(e.View.ActiveViewport, out RectangleF rect, out _)
            && rect.Contains(e.ViewportPoint.X, e.ViewportPoint.Y))
        {
            e.Cancel = true;
            _onFlipMasterSide();
        }
    }
}
