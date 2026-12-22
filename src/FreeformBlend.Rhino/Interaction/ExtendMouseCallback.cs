using System;
using System.Diagnostics;
using FreeformBlend.Core.Extend;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino.Commands;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for direct 3D viewport manipulation of Alias-style Extend (Along Edge):
/// - Click/drag Middle double arrow: slant-preserving translation of both ends (Distance or Percentage)
/// - Click/drag Start or End outer corner double arrow (single non-periodic edge only):
///   independent non-proportional extend/shrink of that end (mixed positive/negative allowed, -95% shrink clamp)
/// - Holding Ctrl applies 0.15x fine-drag scaling on top of DragSensitivity
/// - Quick right-click (&lt; 5px) confirms and commits without interfering with right-drag orbit
/// </summary>
public sealed class ExtendMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;
    private const double MaxShrinkFraction = 0.95;
    private const double MaxShrinkPercentage = -95.0;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly ExtendDisplayConduit _conduit;
    private readonly Func<ExtendParameters> _getParameters;
    private readonly Func<double> _getDragSensitivity;
    private readonly Action<ExtendParameters, bool> _onParametersEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;

    private ExtendHandleHit _draggingHit = ExtendHandleHit.None;
    private RightClickConfirmTracker _rightClick;
    private ScalarDragTracker _scalarDrag;
    private bool _didEditDuringDrag;

    // Drag start snapshots preventing any initial jump on mouse-down
    private Point3d _dragOrigin;
    private Vector3d _dragAxis;
    private ExtendParameters _dragStartParams = ExtendParameters.Default;
    private double _dragStartS0 = 1.0;
    private double _dragStartS1 = 1.0;
    private double _dragRefSideLen = 1.0;
    private double _dragInitValue;
    private bool _dragAllowOuterCorners;

    public ExtendMouseCallback(
        ExtendDisplayConduit conduit,
        Func<ExtendParameters> getParameters,
        Func<double> getDragSensitivity,
        Action<ExtendParameters, bool> onParametersEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _conduit = conduit;
        _getParameters = getParameters;
        _getDragSensitivity = getDragSensitivity;
        _onParametersEdited = onParametersEdited;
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
            if (!Command.InCommand() && !_draggingHit.IsValid && !e.ShiftKeyDown && !e.CtrlKeyDown)
                _rightClick.Begin(e.ViewportPoint);
            return;
        }

        if (e.MouseButton != MouseButton.Left)
            return;

        if (Command.InCommand() && !_draggingHit.IsValid)
            return;

        ExtendHandleHit hit = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
        if (!hit.IsValid)
            return;

        _draggingHit = hit;
        _didEditDuringDrag = false;
        _scalarDrag.Reset();
        _conduit.DraggingHandle = hit;
        _conduit.HoveredHandle = hit;

        ExtendParameters currentParams = _getParameters();
        if (currentParams.ActiveHandle != hit.Handle)
        {
            currentParams = currentParams with { ActiveHandle = hit.Handle };
            _onParametersEdited(currentParams, false);
        }

        if (e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line initRay))
            SeedDragOnMouseDown(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, hit, currentParams, initRay);

        _conduit.LiveDragLabel = FormatLiveDragLabel(currentParams, hit.Handle);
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

            if (!_draggingHit.IsValid)
            {
                if (Command.InCommand())
                    return;

                if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                    return;
                _hoverThrottle.Restart();

                ExtendHandleHit hover = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
                if (hover != _conduit.HoveredHandle)
                {
                    _conduit.HoveredHandle = hover;
                    _onRedrawRequested();
                }
                return;
            }

            e.Cancel = true;
            UpdateDrag(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, e.CtrlKeyDown);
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
                if (!Command.InCommand() && !_draggingHit.IsValid &&
                    !e.ShiftKeyDown && !e.CtrlKeyDown && _rightClick.TryConfirmOnRelease(e.ViewportPoint))
                {
                    e.Cancel = true;
                    Eto.Forms.Application.Instance.AsyncInvoke(_onConfirmRequested);
                }
                return;
            }

            if (e.MouseButton == MouseButton.Left && _draggingHit.IsValid)
            {
                bool edited = _didEditDuringDrag;
                _draggingHit = ExtendHandleHit.None;
                _didEditDuringDrag = false;
                _scalarDrag.Reset();
                _conduit.DraggingHandle = ExtendHandleHit.None;
                _conduit.LiveDragLabel = string.Empty;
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

    private void SeedDragOnMouseDown(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        ExtendHandleHit hit,
        ExtendParameters currentParams,
        Line initRay)
    {
        var output = _conduit.Output;
        if (output is not { Success: true } || hit.TargetIndex < 0 || hit.TargetIndex >= output.Targets.Count)
            return;

        var targetOut = output.Targets[hit.TargetIndex];
        ExtendHandleFrame frame = targetOut.Handles.GetHandle(hit.Handle);
        if (!frame.IsValid)
            return;

        _dragOrigin = frame.Origin;
        _dragAxis = frame.OutwardAxis;
        if (!_dragAxis.Unitize())
            return;

        _dragStartParams = currentParams;
        _dragStartS0 = System.Math.Max(targetOut.Target.StartSideArcLength, 1e-4);
        _dragStartS1 = System.Math.Max(targetOut.Target.EndSideArcLength, 1e-4);
        _dragAllowOuterCorners = output.AllowOuterCornerHandles;

        _dragRefSideLen = hit.Handle switch
        {
            ExtendActiveHandle.Start => _dragStartS0,
            ExtendActiveHandle.End => _dragStartS1,
            _ => System.Math.Max(output.CharacteristicSideLength, 1e-4)
        };

        _dragInitValue = GetActiveHandleValue(currentParams, hit.Handle);

        if (MouseDragPrimitives.TryComputeAxisDragDistance(
                viewport, screenX, screenY, initRay, _dragOrigin, _dragAxis, out double initWorldDist))
        {
            double rawScalar = currentParams.Measurement == ExtendMeasurementMode.Percentage
                ? (initWorldDist / _dragRefSideLen) * 100.0
                : initWorldDist;
            _scalarDrag.Seed(rawScalar, _dragInitValue);
        }
    }

    private void UpdateDrag(RhinoViewport viewport, double screenX, double screenY, bool ctrlHeld)
    {
        if (!viewport.GetFrustumLine(screenX, screenY, out Line mouseRay))
            return;

        if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                viewport, screenX, screenY, mouseRay, _dragOrigin, _dragAxis, out double rawWorldDist))
        {
            return;
        }

        double sens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(_getDragSensitivity())
            * (ctrlHeld ? MouseDragPrimitives.CtrlFineMultiplier : 1.0);

        ExtendParameters updated;
        if (_dragStartParams.Measurement == ExtendMeasurementMode.Percentage)
        {
            double rawPct = (rawWorldDist / _dragRefSideLen) * 100.0;
            double nextPct = _scalarDrag.Advance(rawPct, _dragInitValue, sens, MaxShrinkPercentage, 1000.0);
            updated = ApplyPercentageDrag(_dragStartParams, _draggingHit.Handle, nextPct);
        }
        else
        {
            double minDist = -MaxShrinkFraction * _dragRefSideLen;
            double nextDist = _scalarDrag.Advance(rawWorldDist, _dragInitValue, sens, minDist, 100000.0);
            updated = ApplyDistanceDrag(_dragStartParams, _draggingHit.Handle, nextDist);
        }

        _didEditDuringDrag = true;
        _conduit.LiveDragLabel = FormatLiveDragLabel(updated, _draggingHit.Handle);
        _onParametersEdited(updated, true);
    }

    private ExtendParameters ApplyDistanceDrag(ExtendParameters startParams, ExtendActiveHandle handle, double nextDist)
    {
        double minD0 = -MaxShrinkFraction * _dragStartS0;
        double minD1 = -MaxShrinkFraction * _dragStartS1;

        double d0, d1;
        if (!_dragAllowOuterCorners)
        {
            double clamped = System.Math.Max(nextDist, System.Math.Max(minD0, minD1));
            d0 = clamped;
            d1 = clamped;
        }
        else if (handle == ExtendActiveHandle.Middle)
        {
            // Translate both ends by the same signed delta so any slanted/unequal tilt is strictly preserved
            // across zero (including simultaneous positive/negative ends) and never flattens at the -95% floor.
            double delta = nextDist - _dragInitValue;
            double minDelta = System.Math.Max(minD0 - startParams.StartDistance, minD1 - startParams.EndDistance);
            delta = System.Math.Max(delta, minDelta);
            d0 = startParams.StartDistance + delta;
            d1 = startParams.EndDistance + delta;
        }
        else if (handle == ExtendActiveHandle.Start)
        {
            d1 = startParams.EndDistance;
            d0 = System.Math.Max(nextDist, minD0);
        }
        else // End
        {
            d0 = startParams.StartDistance;
            d1 = System.Math.Max(nextDist, minD1);
        }

        d0 = System.Math.Round(d0, 3);
        d1 = System.Math.Round(d1, 3);
        double p0 = System.Math.Round(System.Math.Clamp((d0 / _dragStartS0) * 100.0, MaxShrinkPercentage, 1000.0), 2);
        double p1 = System.Math.Round(System.Math.Clamp((d1 / _dragStartS1) * 100.0, MaxShrinkPercentage, 1000.0), 2);

        return startParams with
        {
            ActiveHandle = handle,
            StartDistance = d0,
            EndDistance = d1,
            StartPercentage = p0,
            EndPercentage = p1
        };
    }

    private ExtendParameters ApplyPercentageDrag(ExtendParameters startParams, ExtendActiveHandle handle, double nextPct)
    {
        double p0, p1;
        if (!_dragAllowOuterCorners)
        {
            double clamped = System.Math.Clamp(nextPct, MaxShrinkPercentage, 1000.0);
            p0 = clamped;
            p1 = clamped;
        }
        else if (handle == ExtendActiveHandle.Middle)
        {
            double delta = nextPct - _dragInitValue;
            double minDelta = System.Math.Max(MaxShrinkPercentage - startParams.StartPercentage, MaxShrinkPercentage - startParams.EndPercentage);
            double maxDelta = System.Math.Min(1000.0 - startParams.StartPercentage, 1000.0 - startParams.EndPercentage);
            delta = System.Math.Clamp(delta, minDelta, maxDelta);
            p0 = startParams.StartPercentage + delta;
            p1 = startParams.EndPercentage + delta;
        }
        else if (handle == ExtendActiveHandle.Start)
        {
            p1 = startParams.EndPercentage;
            p0 = System.Math.Clamp(nextPct, MaxShrinkPercentage, 1000.0);
        }
        else // End
        {
            p0 = startParams.StartPercentage;
            p1 = System.Math.Clamp(nextPct, MaxShrinkPercentage, 1000.0);
        }

        p0 = System.Math.Round(p0, 2);
        p1 = System.Math.Round(p1, 2);
        double d0 = System.Math.Round((p0 * 0.01) * _dragStartS0, 3);
        double d1 = System.Math.Round((p1 * 0.01) * _dragStartS1, 3);

        return startParams with
        {
            ActiveHandle = handle,
            StartPercentage = p0,
            EndPercentage = p1,
            StartDistance = d0,
            EndDistance = d1
        };
    }

    private ExtendHandleHit HitTestHandles(RhinoViewport viewport, double screenX, double screenY)
    {
        var output = _conduit.Output;
        if (output is not { Success: true } || output.Targets.Count == 0)
            return ExtendHandleHit.None;

        ExtendHandleHit bestHit = ExtendHandleHit.None;
        double bestPxDist = MouseDragPrimitives.DefaultHitRadiusPixels + 2.0;

        for (int i = 0; i < output.Targets.Count; i++)
        {
            var handles = output.Targets[i].Handles;
            TestOneHandle(viewport, screenX, screenY, i, handles, ExtendActiveHandle.Middle, ref bestHit, ref bestPxDist);
            if (handles.HasOuterCornerHandles)
            {
                TestOneHandle(viewport, screenX, screenY, i, handles, ExtendActiveHandle.Start, ref bestHit, ref bestPxDist);
                TestOneHandle(viewport, screenX, screenY, i, handles, ExtendActiveHandle.End, ref bestHit, ref bestPxDist);
            }
        }

        return bestHit;
    }

    private static void TestOneHandle(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        int targetIndex,
        ExtendTargetHandleSet set,
        ExtendActiveHandle handle,
        ref ExtendHandleHit bestHit,
        ref double bestPxDist)
    {
        if (!ExtendDisplayConduit.TryGetHandleSegment(viewport, set, handle, out Point3d segA, out Point3d segB, out ExtendHandleFrame frame, out _))
            return;

        if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, segA, segB, bestPxDist, out double segDist))
        {
            bestPxDist = segDist;
            bestHit = new ExtendHandleHit(targetIndex, handle);
        }
        else if (MouseDragPrimitives.TryHitTestPoint(viewport, screenX, screenY, frame.Origin, bestPxDist, out double ptDist))
        {
            bestPxDist = ptDist;
            bestHit = new ExtendHandleHit(targetIndex, handle);
        }
    }

    private static double GetActiveHandleValue(ExtendParameters p, ExtendActiveHandle handle)
    {
        if (p.Measurement == ExtendMeasurementMode.Percentage)
        {
            return handle switch
            {
                ExtendActiveHandle.Start => p.StartPercentage,
                ExtendActiveHandle.End => p.EndPercentage,
                _ => 0.5 * (p.StartPercentage + p.EndPercentage)
            };
        }

        return handle switch
        {
            ExtendActiveHandle.Start => p.StartDistance,
            ExtendActiveHandle.End => p.EndDistance,
            _ => 0.5 * (p.StartDistance + p.EndDistance)
        };
    }

    private static string FormatLiveDragLabel(ExtendParameters p, ExtendActiveHandle handle)
    {
        double val = GetActiveHandleValue(p, handle);
        return p.Measurement == ExtendMeasurementMode.Percentage
            ? $"{val:+0.00;-0.00;0.00}%"
            : $"{val:+0.000;-0.000;0.000}";
    }
}
