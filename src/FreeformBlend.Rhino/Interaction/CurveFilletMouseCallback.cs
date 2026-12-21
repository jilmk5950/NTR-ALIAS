using System;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Commands;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for Alias 2026.1-style Curve Fillet viewport interaction:
/// - Left-drag Pink / Yellow quadrant dots along the input curves to flip/select fillet quadrants live
/// - Left-drag the main size arrow to resize (Ctrl = 0.15x fine-tune), or click the size badge/arrow for inline numeric input
/// - Left-click S1 / S2 continuity pills to cycle G0–G3 section type
/// - Left-drag the 3D Fillet Plane normal arrow (in Specify mode) to tilt the plane normal and mark it as Manip
/// - Quick right-click (&lt; 5px) confirms and commits without interfering with right-drag viewport orbit
/// </summary>
public sealed class CurveFilletMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;
    private const double MinFilletSize = 0.01;
    private const double MaxFilletSize = 100000.0;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly CurveFilletDisplayConduit _conduit;
    private readonly Func<CurveFilletDefinition> _getDefinition;
    private readonly Action<CurveFilletDefinition, bool> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;
    private readonly Action<System.Drawing.Point>? _onInlineSizeEditRequested;

    private CurveFilletHandleKind _draggingHandle = CurveFilletHandleKind.None;
    private Point3d _dragOrigin = Point3d.Unset;
    private Vector3d _dragAxis = Vector3d.Unset;
    private double _dragInitialValue;
    private System.Drawing.Point _leftDownScreenPt;
    private bool _sizeHandleMoved;
    private ScalarDragTracker _scalarTracker;
    private RightClickConfirmTracker _rightClick;

    public CurveFilletMouseCallback(
        CurveFilletDisplayConduit conduit,
        Func<CurveFilletDefinition> getDefinition,
        Action<CurveFilletDefinition, bool> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested,
        Action<System.Drawing.Point>? onInlineSizeEditRequested = null)
    {
        _conduit = conduit ?? throw new ArgumentNullException(nameof(conduit));
        _getDefinition = getDefinition ?? throw new ArgumentNullException(nameof(getDefinition));
        _onDefinitionEdited = onDefinitionEdited ?? throw new ArgumentNullException(nameof(onDefinitionEdited));
        _onDragCompleted = onDragCompleted ?? throw new ArgumentNullException(nameof(onDragCompleted));
        _onConfirmRequested = onConfirmRequested ?? throw new ArgumentNullException(nameof(onConfirmRequested));
        _onRedrawRequested = onRedrawRequested ?? throw new ArgumentNullException(nameof(onRedrawRequested));
        _onInlineSizeEditRequested = onInlineSizeEditRequested;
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
                if (!e.ShiftKeyDown && !e.CtrlKeyDown && _draggingHandle == CurveFilletHandleKind.None)
                    _rightClick.Begin(e.ViewportPoint);
                return;
            }

            if (e.MouseButton != MouseButton.Left)
                return;

            var hit = HitTestAllHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
            if (hit != CurveFilletHandleKind.None)
                HandleLeftDownOnHit(e, vp, hit);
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

            if (_draggingHandle != CurveFilletHandleKind.None)
            {
                HandleDragMove(e, vp);
                e.Cancel = true;
                return;
            }

            if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                return;
            _hoverThrottle.Restart();

            var hovered = HitTestAllHandles(vp, e.ViewportPoint.X, e.ViewportPoint.Y);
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

            if (e.MouseButton == MouseButton.Left && _draggingHandle != CurveFilletHandleKind.None)
            {
                var finishedHandle = _draggingHandle;
                bool wasClickOnly = !_sizeHandleMoved && finishedHandle == CurveFilletHandleKind.MainSizeArrow;

                _draggingHandle = CurveFilletHandleKind.None;
                _conduit.ActiveHandle = CurveFilletHandleKind.None;
                _sizeHandleMoved = false;
                _scalarTracker.Reset();
                e.Cancel = true;

                if (wasClickOnly && _onInlineSizeEditRequested is not null)
                {
                    System.Drawing.Point clickPt = e.ViewportPoint;
                    Eto.Forms.Application.Instance.AsyncInvoke(() => _onInlineSizeEditRequested(clickPt));
                    return;
                }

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

    private void HandleLeftDownOnHit(MouseCallbackEventArgs e, RhinoViewport vp, CurveFilletHandleKind hit)
    {
        var def = _getDefinition();
        var output = _conduit.Output;
        if (output is null)
            return;

        switch (hit)
        {
            case CurveFilletHandleKind.Side1ContinuityPill:
            case CurveFilletHandleKind.Side2ContinuityPill:
                def.Parameters = CycleSectionContinuity(def.Parameters);
                e.Cancel = true;
                _onDefinitionEdited(def, false);
                return;

            case CurveFilletHandleKind.MainSizeBadge:
                e.Cancel = true;
                if (_onInlineSizeEditRequested is not null)
                {
                    System.Drawing.Point clickPt = e.ViewportPoint;
                    Eto.Forms.Application.Instance.AsyncInvoke(() => _onInlineSizeEditRequested(clickPt));
                }
                return;

            case CurveFilletHandleKind.MainSizeArrow:
                _draggingHandle = hit;
                _conduit.ActiveHandle = hit;
                _leftDownScreenPt = e.ViewportPoint;
                _sizeHandleMoved = false;
                _dragOrigin = output.ArcMidPoint;
                _dragAxis = output.MainSizeHandleDir;
                _dragAxis.Unitize();
                _dragInitialValue = GetPrimarySizeValue(def.Parameters);
                SeedAxisScalarDrag(vp, e.ViewportPoint.X, e.ViewportPoint.Y, _dragInitialValue);
                e.Cancel = true;
                _onRedrawRequested();
                return;

            case CurveFilletHandleKind.Side1QuadrantDot:
            case CurveFilletHandleKind.Side2QuadrantDot:
            case CurveFilletHandleKind.PlaneNormalArrow:
                _draggingHandle = hit;
                _conduit.ActiveHandle = hit;
                _dragOrigin = output.TheoreticalCorner.IsValid ? output.TheoreticalCorner : output.ArcMidPoint;
                _scalarTracker.Reset();
                e.Cancel = true;
                _onRedrawRequested();
                return;
        }
    }

    private void HandleDragMove(MouseCallbackEventArgs e, RhinoViewport vp)
    {
        var output = _conduit.Output;
        if (output is null)
            return;

        var def = _getDefinition();
        double baseSens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(def.DragSensitivity);
        double sens = e.CtrlKeyDown ? baseSens * MouseDragPrimitives.CtrlFineMultiplier : baseSens;

        if (!vp.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line mouseRay))
            return;

        switch (_draggingHandle)
        {
            case CurveFilletHandleKind.MainSizeArrow:
            {
                if (!_sizeHandleMoved)
                {
                    int dx = e.ViewportPoint.X - _leftDownScreenPt.X;
                    int dy = e.ViewportPoint.Y - _leftDownScreenPt.Y;
                    if (dx * dx + dy * dy < 16)
                        return;
                    _sizeHandleMoved = true;
                }

                if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                        vp, e.ViewportPoint.X, e.ViewportPoint.Y, mouseRay, _dragOrigin, _dragAxis, out double dist))
                    return;

                double currentVal = GetPrimarySizeValue(def.Parameters);
                double newSize = _scalarTracker.Advance(dist, _dragInitialValue, sens, MinFilletSize, MaxFilletSize);
                if (System.Math.Abs(newSize - currentVal) > 1e-4)
                {
                    def.Parameters = SetPrimarySizeValue(def.Parameters, newSize);
                    _onDefinitionEdited(def, true);
                }
                break;
            }

            case CurveFilletHandleKind.Side1QuadrantDot:
            {
                if (MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, output.Side1InputCurve, byArcLength: false, out double frac))
                {
                    double clamped = System.Math.Clamp(frac, 0.0, 1.0);
                    if (System.Math.Abs(clamped - def.Side1PickParamT) > 1e-4)
                    {
                        def.Side1PickParamT = clamped;
                        _onDefinitionEdited(def, true);
                    }
                }
                break;
            }

            case CurveFilletHandleKind.Side2QuadrantDot:
            {
                if (MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, output.Side2InputCurve, byArcLength: false, out double frac))
                {
                    double clamped = System.Math.Clamp(frac, 0.0, 1.0);
                    if (System.Math.Abs(clamped - def.Side2PickParamT) > 1e-4)
                    {
                        def.Side2PickParamT = clamped;
                        _onDefinitionEdited(def, true);
                    }
                }
                break;
            }

            case CurveFilletHandleKind.PlaneNormalArrow:
            {
                if (!_dragOrigin.IsValid)
                    return;

                // Intersect mouse ray with a camera-facing plane through the tip of the current normal arrow
                // so dragging tilts the 3D plane normal smoothly in any viewport orientation.
                Vector3d camDir = vp.CameraDirection;
                if (!camDir.IsValid || !camDir.Unitize())
                    return;

                double arrowLen = CurveFilletDisplayConduit.ComputeHandleWorldLength(
                    vp, _dragOrigin, System.Math.Max(output.MainSizeHandleLength, 1.0), 54.0);
                Point3d dragPlaneOrigin = _dragOrigin + output.FilletPlaneNormal * (arrowLen * 0.5);
                var dragPlane = new Plane(dragPlaneOrigin, camDir);

                if (!MouseDragPrimitives.TryIntersectRayPlane(mouseRay, dragPlane, out Point3d hitPt))
                    return;

                Vector3d nextNormal = hitPt - _dragOrigin;
                if (!nextNormal.IsValid || !nextNormal.Unitize())
                    return;

                // Keep normal continuous (avoid sudden 180-degree sign flip during drag).
                if (Vector3d.Multiply(nextNormal, output.FilletPlaneNormal) < -0.5)
                    nextNormal = -nextNormal;

                var nextVec = new Vec3(nextNormal.X, nextNormal.Y, nextNormal.Z);
                def.Parameters = def.Parameters with
                {
                    PlaneMode = CurveFilletPlaneMode.Specify,
                    PlaneVector = def.Parameters.PlaneVector with
                    {
                        Mode = AlignVectorMode.Picked,
                        CustomDirection = nextVec
                    },
                    IsManipVector = true
                };
                _onDefinitionEdited(def, true);
                break;
            }
        }
    }

    private void SeedAxisScalarDrag(RhinoViewport vp, double screenX, double screenY, double initialValue)
    {
        _scalarTracker.Reset();
        if (vp.GetFrustumLine(screenX, screenY, out Line mouseRay) &&
            MouseDragPrimitives.TryComputeAxisDragDistance(vp, screenX, screenY, mouseRay, _dragOrigin, _dragAxis, out double dist))
        {
            _scalarTracker.Seed(dist, initialValue);
        }
    }

    private CurveFilletHandleKind HitTestAllHandles(RhinoViewport vp, double screenX, double screenY)
    {
        var def = _conduit.Definition;
        var output = _conduit.Output;
        if (def is null || output is null)
            return CurveFilletHandleKind.None;

        // 1. 2D Overlay Continuity Pills & Size Badge (highest priority).
        if (def.ShowContinuityLabels)
        {
            if (_conduit.TryGetContinuityPillRect(vp, isSide1: true, out RectangleF r1, out _, out _) &&
                r1.Contains((float)screenX, (float)screenY))
            {
                return CurveFilletHandleKind.Side1ContinuityPill;
            }

            if (_conduit.TryGetContinuityPillRect(vp, isSide1: false, out RectangleF r2, out _, out _) &&
                r2.Contains((float)screenX, (float)screenY))
            {
                return CurveFilletHandleKind.Side2ContinuityPill;
            }
        }

        if (_conduit.TryGetSizeBadgeRect(vp, out RectangleF rSize, out _, out _, out _, out _) &&
            rSize.Contains((float)screenX, (float)screenY))
        {
            return CurveFilletHandleKind.MainSizeBadge;
        }

        // 2. Draggable Pink & Yellow Quadrant Dots.
        if (output.Side1QuadrantDot.IsValid &&
            MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, output.Side1QuadrantDot, 15.0, out _))
        {
            return CurveFilletHandleKind.Side1QuadrantDot;
        }

        if (output.Side2QuadrantDot.IsValid &&
            MouseDragPrimitives.TryHitTestPoint(vp, screenX, screenY, output.Side2QuadrantDot, 15.0, out _))
        {
            return CurveFilletHandleKind.Side2QuadrantDot;
        }

        // 3. Main Size Arrow.
        if (output.ArcMidPoint.IsValid && output.MainSizeHandleDir.IsValid)
        {
            Vector3d dir = output.MainSizeHandleDir;
            if (dir.Unitize())
            {
                double halfLen = CurveFilletDisplayConduit.ComputeHandleWorldLength(
                    vp, output.ArcMidPoint, output.MainSizeHandleLength, 24.0);
                if (MouseDragPrimitives.TryHitTestSegment(
                        vp, screenX, screenY,
                        output.ArcMidPoint - dir * halfLen,
                        output.ArcMidPoint + dir * halfLen,
                        MouseDragPrimitives.DefaultHitRadiusPixels + 2.0,
                        out _))
                {
                    return CurveFilletHandleKind.MainSizeArrow;
                }
            }
        }

        // 4. Fillet Plane 3D Normal Arrow (when PlaneMode == Specify).
        if (def.Parameters.PlaneMode == CurveFilletPlaneMode.Specify &&
            _conduit.TryGetPlaneNormalArrowSegment(vp, out Point3d planeOrigin, out Point3d planeTip, out _))
        {
            if (MouseDragPrimitives.TryHitTestSegment(
                    vp, screenX, screenY,
                    planeOrigin,
                    planeTip,
                    MouseDragPrimitives.DefaultHitRadiusPixels + 2.0,
                    out _))
            {
                return CurveFilletHandleKind.PlaneNormalArrow;
            }
        }

        return CurveFilletHandleKind.None;
    }

    public static double GetPrimarySizeValue(CurveFilletParameters p)
    {
        if (p.ConstructionType == CurveFilletConstructionType.Chord)
            return p.ChordLength;
        if (p.SupportsFormFactor && p.ResolveEffectiveSpecify() == CurveFilletSpecifyMode.CenterRadius)
            return p.CenterRadius;
        return p.Radius;
    }

    public static CurveFilletParameters SetPrimarySizeValue(CurveFilletParameters p, double newValue)
    {
        double clamped = System.Math.Clamp(newValue, MinFilletSize, MaxFilletSize);
        if (p.ConstructionType == CurveFilletConstructionType.Chord)
            return p with { ChordLength = clamped };
        if (p.SupportsFormFactor && p.ResolveEffectiveSpecify() == CurveFilletSpecifyMode.CenterRadius)
            return p with { CenterRadius = clamped };
        return p with { Radius = clamped };
    }

    private static CurveFilletParameters CycleSectionContinuity(CurveFilletParameters p)
    {
        var nextSection = p.SectionType switch
        {
            FilletSectionType.G0Chamfer => FilletSectionType.G1Circular,
            FilletSectionType.G1Circular => FilletSectionType.G1Tangent,
            FilletSectionType.G1Tangent => FilletSectionType.G2Curvature,
            FilletSectionType.G2Curvature => FilletSectionType.G3Curvature,
            _ => FilletSectionType.G0Chamfer
        };

        var updated = p with { SectionType = nextSection };
        int minDeg = updated.MinimumDegree();
        if (updated.Degree < minDeg)
            updated = updated with { Degree = minDeg };
        return updated with { SpecifyMode = updated.ResolveEffectiveSpecify() };
    }
}
