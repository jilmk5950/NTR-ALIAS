using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Stretch;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking Rhino <see cref="MouseCallback"/> driving all Autodesk Alias 2026 Curve Edit > Stretch
/// viewport manipulators:
/// - Click/drag handles in view plane with Rhino OSnap and Alias Ctrl+Alt curve snapping &amp; sliding
/// - Drag purple triangle to slide any handle along the curve
/// - Drag Tangent Manipulator arrow head (slide along tangent), square (scale tangent),
///   X/Y/Z dotted arcs (rotate around X/Y/Z), and click X/Y/Z axes lines (orient along axis)
/// - Quick right-click commits (right-drag orbits normally)
/// </summary>
public sealed class CurveStretchMouseCallback : MouseCallback
{
    private const double HandleHitRadiusPx = 14.0;
    private const double TriangleHitRadiusPx = 13.0;
    private const double ArcHitRadiusPx = 11.0;

    private readonly RhinoDoc _doc;
    private readonly CurveStretchDisplayConduit _conduit;
    private readonly StretchSceneSnapHelper _snapHelper;
    private readonly Func<CurveStretchState> _getState;
    private readonly Func<CurveStretchPreparedCurve?> _getPrepared;
    private readonly Func<BSplineCurveData?> _getCurrentCoreCurve;
    private readonly Func<NurbsCurve?> _getCurrentRhinoCurve;
    private readonly Func<Guid> _getTargetObjectId;
    private readonly Func<Guid> _getLivePreviewId;
    private readonly Func<double> _getDragSensitivity;
    private readonly Action<CurveStretchState, BSplineCurveData?, bool, int, bool> _onStateEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onQuickRightClickConfirm;
    private readonly Action _requestRedraw;

    private RightClickConfirmTracker _rightClickConfirm;
    private CurveStretchHitTarget _activeDrag = CurveStretchHitTarget.None;

    // Drag start snapshots
    private CurveStretchState? _dragStartState;
    private BSplineCurveData? _dragStartCoreCurve;
    private NurbsCurve? _dragStartRhinoCurve;
    private Plane _dragPlane = Plane.WorldXY;
    private Point3d _dragStartHandlePos = Point3d.Unset;
    private Point3d _dragStartPlaneHit = Point3d.Unset;
    private Vector3d _dragStartUnitTangent = Vector3d.XAxis;
    private Vec3 _dragStartTangentVec = Vec3.XAxis;
    private double _dragStartBaseTangentLen = 1.0;
    private double _dragStartTangentScale = 1.0;
    private double _dragStartAxisScalar;
    private Vector3d _dragRotAxis = Vector3d.ZAxis;
    private Vector3d _dragGumballAxis = Vector3d.XAxis;
    private ScalarDragTracker _scalarTracker;
    private bool _hasMovedDuringDrag;

    public CurveStretchMouseCallback(
        RhinoDoc doc,
        CurveStretchDisplayConduit conduit,
        StretchSceneSnapHelper snapHelper,
        Func<CurveStretchState> getState,
        Func<CurveStretchPreparedCurve?> getPrepared,
        Func<BSplineCurveData?> getCurrentCoreCurve,
        Func<NurbsCurve?> getCurrentRhinoCurve,
        Func<Guid> getTargetObjectId,
        Func<Guid> getLivePreviewId,
        Func<double> getDragSensitivity,
        Action<CurveStretchState, BSplineCurveData?, bool, int, bool> onStateEdited,
        Action onDragCompleted,
        Action onQuickRightClickConfirm,
        Action requestRedraw)
    {
        _doc = doc;
        _conduit = conduit;
        _snapHelper = snapHelper;
        _getState = getState;
        _getPrepared = getPrepared;
        _getCurrentCoreCurve = getCurrentCoreCurve;
        _getCurrentRhinoCurve = getCurrentRhinoCurve;
        _getTargetObjectId = getTargetObjectId;
        _getLivePreviewId = getLivePreviewId;
        _getDragSensitivity = getDragSensitivity;
        _onStateEdited = onStateEdited;
        _onDragCompleted = onDragCompleted;
        _onQuickRightClickConfirm = onQuickRightClickConfirm;
        _requestRedraw = requestRedraw;
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        try
        {
            if (e.MouseButton == MouseButton.Right && !_activeDrag.IsHit)
            {
                if (!global::Rhino.Commands.Command.InCommand() && !e.ShiftKeyDown && !e.CtrlKeyDown)
                    _rightClickConfirm.Begin(e.ViewportPoint);
                return;
            }

            if (e.MouseButton != MouseButton.Left || e.View?.ActiveViewport is not { } viewport)
                return;

            if (global::Rhino.Commands.Command.InCommand() && !_activeDrag.IsHit)
                return;

            var state = _getState();
            if (state.Handles.Count == 0)
                return;

            double sx = e.ViewportPoint.X;
            double sy = e.ViewportPoint.Y;
            Line mouseRay = viewport.ClientToWorld(e.ViewportPoint);

            var hit = HitTest(viewport, sx, sy);

            // Alias workflow: when Ctrl+Alt is held and user clicks directly onto another scene curve,
            // immediately snap the currently active handle onto that curve and start sliding along it.
            if (!hit.IsHit && StretchSceneSnapHelper.IsAliasCurveSnapComboDown() && state.ActiveHandle is not null)
            {
                _snapHelper.BuildCache(_doc, _getTargetObjectId(), _getLivePreviewId());
                if (_snapHelper.TrySnap(viewport, sx, sy, mouseRay, forceCurveSnap: true, out StretchSnapHit snapHit))
                {
                    e.Cancel = true;
                    BeginHandlePositionDrag(viewport, state, state.ActiveHandleIndex, mouseRay, snapHit);
                    return;
                }
            }

            if (!hit.IsHit)
                return;

            e.Cancel = true;

            // Single-click Axis Orientation lines (X / Y / Z).
            if (hit.Kind is CurveStretchHitKind.TangentAxisX or CurveStretchHitKind.TangentAxisY or CurveStretchHitKind.TangentAxisZ)
            {
                ApplyAxisOrientationClick(state, hit.HandleIndex, hit.Kind);
                return;
            }

            // Select handle immediately when clicked.
            if (hit.HandleIndex >= 0 && hit.HandleIndex < state.Handles.Count && state.ActiveHandleIndex != hit.HandleIndex)
            {
                state = state with { ActiveHandleIndex = hit.HandleIndex };
                _onStateEdited(state, state.CurrentCurve, false, hit.HandleIndex, false);
            }

            switch (hit.Kind)
            {
                case CurveStretchHitKind.HandlePoint:
                    _snapHelper.BuildCache(_doc, _getTargetObjectId(), _getLivePreviewId());
                    BeginHandlePositionDrag(viewport, state, hit.HandleIndex, mouseRay, immediateSnap: null);
                    break;

                case CurveStretchHitKind.HandleSlideTriangle:
                    BeginSlideTriangleDrag(state, hit.HandleIndex);
                    break;

                case CurveStretchHitKind.TangentArrow:
                    BeginTangentArrowDrag(viewport, sx, sy, mouseRay, state, hit.HandleIndex);
                    break;

                case CurveStretchHitKind.TangentScaleSquare:
                    BeginTangentScaleDrag(viewport, sx, sy, mouseRay, state, hit.HandleIndex);
                    break;

                case CurveStretchHitKind.TangentArcX:
                case CurveStretchHitKind.TangentArcY:
                case CurveStretchHitKind.TangentArcZ:
                    BeginTangentArcDrag(mouseRay, state, hit.HandleIndex, hit.Kind);
                    break;

                case CurveStretchHitKind.GumballAxisX:
                case CurveStretchHitKind.GumballAxisY:
                case CurveStretchHitKind.GumballAxisZ:
                    _snapHelper.BuildCache(_doc, _getTargetObjectId(), _getLivePreviewId());
                    BeginGumballAxisDrag(viewport, sx, sy, mouseRay, state, hit.HandleIndex, hit.Kind);
                    break;

                case CurveStretchHitKind.GumballPlaneXY:
                case CurveStretchHitKind.GumballPlaneYZ:
                case CurveStretchHitKind.GumballPlaneXZ:
                    _snapHelper.BuildCache(_doc, _getTargetObjectId(), _getLivePreviewId());
                    BeginGumballPlaneDrag(mouseRay, state, hit.HandleIndex, hit.Kind);
                    break;
            }
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's MouseCallback.
        }
    }

    protected override void OnMouseMove(MouseCallbackEventArgs e)
    {
        try
        {
            _rightClickConfirm.TrackMove(e.ViewportPoint);
            if (e.View?.ActiveViewport is not { } viewport)
                return;

            double sx = e.ViewportPoint.X;
            double sy = e.ViewportPoint.Y;

            if (!_activeDrag.IsHit)
            {
                var hover = HitTest(viewport, sx, sy);
                if (hover != _conduit.HoveredTarget)
                {
                    _conduit.HoveredTarget = hover;
                    _requestRedraw();
                }
                return;
            }

            e.Cancel = true;
            if (_dragStartState is null)
                return;

            Line mouseRay = viewport.ClientToWorld(e.ViewportPoint);
            double sensitivity = ComputeEffectiveSensitivity();

            switch (_activeDrag.Kind)
            {
                case CurveStretchHitKind.HandlePoint:
                    UpdateHandlePositionDrag(viewport, sx, sy, mouseRay, sensitivity);
                    break;

                case CurveStretchHitKind.HandleSlideTriangle:
                    UpdateSlideTriangleDrag(mouseRay);
                    break;

                case CurveStretchHitKind.TangentArrow:
                    UpdateTangentArrowDrag(viewport, sx, sy, mouseRay, sensitivity);
                    break;

                case CurveStretchHitKind.TangentScaleSquare:
                    UpdateTangentScaleDrag(viewport, sx, sy, mouseRay, sensitivity);
                    break;

                case CurveStretchHitKind.TangentArcX:
                case CurveStretchHitKind.TangentArcY:
                case CurveStretchHitKind.TangentArcZ:
                    UpdateTangentArcDrag(mouseRay, sensitivity);
                    break;

                case CurveStretchHitKind.GumballAxisX:
                case CurveStretchHitKind.GumballAxisY:
                case CurveStretchHitKind.GumballAxisZ:
                    UpdateGumballAxisDrag(viewport, sx, sy, mouseRay, sensitivity);
                    break;

                case CurveStretchHitKind.GumballPlaneXY:
                case CurveStretchHitKind.GumballPlaneYZ:
                case CurveStretchHitKind.GumballPlaneXZ:
                    UpdateGumballPlaneDrag(viewport, sx, sy, mouseRay, sensitivity);
                    break;
            }
        }
        catch
        {
            // Never allow unhandled exceptions to escape Rhino's MouseCallback.
        }
    }

    protected override void OnMouseUp(MouseCallbackEventArgs e)
    {
        try
        {
            if (e.MouseButton == MouseButton.Right)
            {
                if (_rightClickConfirm.TryConfirmOnRelease(e.ViewportPoint))
                {
                    e.Cancel = true;
                    _onQuickRightClickConfirm();
                }
                return;
            }

            if (e.MouseButton != MouseButton.Left || !_activeDrag.IsHit)
                return;

            e.Cancel = true;
            bool didMove = _hasMovedDuringDrag;
            ClearActiveDrag();

            if (didMove)
                _onDragCompleted();
            else
                _requestRedraw();
        }
        catch
        {
            ClearActiveDrag();
        }
    }

    private void BeginHandlePositionDrag(
        RhinoViewport viewport,
        CurveStretchState state,
        int handleIndex,
        Line mouseRay,
        StretchSnapHit? immediateSnap)
    {
        if (!_conduit.TryGetHandleWorldPose(handleIndex, out Point3d pos, out _))
            pos = RhinoEdgeSampler.ToPoint3d(state.Handles[handleIndex].Position);

        // View-parallel drag plane passing through the handle's 3D start point (Alias viewport drag behavior).
        Vector3d camDir = viewport.CameraDirection;
        if (!camDir.IsValid || !camDir.Unitize())
            camDir = Vector3d.ZAxis;

        _dragPlane = new Plane(pos, camDir);
        _dragStartHandlePos = pos;
        _dragStartPlaneHit = MouseDragPrimitives.TryIntersectRayPlane(mouseRay, _dragPlane, out Point3d hitPt)
            ? hitPt
            : pos;

        _dragStartState = state;
        _activeDrag = new CurveStretchHitTarget(CurveStretchHitKind.HandlePoint, handleIndex);
        _conduit.ActiveDragTarget = _activeDrag;
        _conduit.ActiveDragBadgeText = string.Empty;
        _conduit.CurrentSnapHit = immediateSnap;
        _hasMovedDuringDrag = false;

        if (immediateSnap is { } snap)
        {
            _hasMovedDuringDrag = true;
            var snappedState = CurveStretchSolver.WithHandlePosition(
                state,
                handleIndex,
                new Vec3(snap.Point.X, snap.Point.Y, snap.Point.Z));
            _onStateEdited(snappedState, state.CurrentCurve, true, handleIndex, false);
        }
        else
        {
            _requestRedraw();
        }
    }

    private void UpdateHandlePositionDrag(
        RhinoViewport viewport,
        double sx,
        double sy,
        Line mouseRay,
        double sensitivity)
    {
        int idx = _activeDrag.HandleIndex;
        var baseState = _dragStartState!;

        Point3d newWorldPos;
        if (_snapHelper.TrySnap(viewport, sx, sy, mouseRay, forceCurveSnap: false, out StretchSnapHit snapHit))
        {
            newWorldPos = snapHit.Point;
            _conduit.CurrentSnapHit = snapHit;
        }
        else
        {
            _conduit.CurrentSnapHit = null;
            if (!MouseDragPrimitives.TryIntersectRayPlane(mouseRay, _dragPlane, out Point3d curHit))
                return;

            Vector3d delta = (curHit - _dragStartPlaneHit) * sensitivity;
            newWorldPos = _dragStartHandlePos + delta;
        }

        if (!newWorldPos.IsValid)
            return;

        _hasMovedDuringDrag = true;
        var updated = CurveStretchSolver.WithHandlePosition(
            baseState,
            idx,
            new Vec3(newWorldPos.X, newWorldPos.Y, newWorldPos.Z));
        _onStateEdited(updated, baseState.CurrentCurve, true, idx, false);
    }

    private void BeginSlideTriangleDrag(CurveStretchState state, int handleIndex)
    {
        _dragStartState = state;
        _dragStartCoreCurve = _getCurrentCoreCurve();
        _dragStartRhinoCurve?.Dispose();
        _dragStartRhinoCurve = _getCurrentRhinoCurve()?.DuplicateCurve() as NurbsCurve;

        _activeDrag = new CurveStretchHitTarget(CurveStretchHitKind.HandleSlideTriangle, handleIndex);
        _conduit.ActiveDragTarget = _activeDrag;
        _conduit.CurrentSnapHit = null;
        _hasMovedDuringDrag = false;
        _requestRedraw();
    }

    private void UpdateSlideTriangleDrag(Line mouseRay)
    {
        var prepared = _getPrepared();
        if (prepared is null || _dragStartState is null || _dragStartCoreCurve is null || _dragStartRhinoCurve is null)
            return;

        if (!MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, _dragStartRhinoCurve, byArcLength: false, out double frac))
            return;

        int idx = _activeDrag.HandleIndex;
        var updated = CurveStretchSolver.SlideHandleParameter(prepared, _dragStartState, idx, frac, _dragStartCoreCurve);
        _hasMovedDuringDrag = true;
        _conduit.ActiveDragBadgeText = $"t = {updated.Handles[idx].Parameter:F3}";
        _onStateEdited(updated, _dragStartState.CurrentCurve, true, idx, false);
    }

    private void BeginTangentArrowDrag(
        RhinoViewport viewport,
        double sx,
        double sy,
        Line mouseRay,
        CurveStretchState state,
        int handleIndex)
    {
        if (!_conduit.TryGetActiveTangentManipulatorGeometry(viewport, out _, out Point3d origin, out Vector3d unitTan, out _, out _, out _, out _))
            return;

        _dragStartState = state;
        _dragStartHandlePos = origin;
        _dragStartUnitTangent = unitTan;
        _dragStartAxisScalar = MouseDragPrimitives.TryComputeAxisDragDistance(viewport, sx, sy, mouseRay, origin, unitTan, out double d0)
            ? d0
            : 0.0;
        _scalarTracker.Reset();
        _scalarTracker.Seed(_dragStartAxisScalar, 0.0);

        _activeDrag = new CurveStretchHitTarget(CurveStretchHitKind.TangentArrow, handleIndex);
        _conduit.ActiveDragTarget = _activeDrag;
        _conduit.CurrentSnapHit = null;
        _hasMovedDuringDrag = false;
        _requestRedraw();
    }

    private void UpdateTangentArrowDrag(
        RhinoViewport viewport,
        double sx,
        double sy,
        Line mouseRay,
        double sensitivity)
    {
        if (_dragStartState is null)
            return;

        if (!MouseDragPrimitives.TryComputeAxisDragDistance(viewport, sx, sy, mouseRay, _dragStartHandlePos, _dragStartUnitTangent, out double rawDist))
            return;

        double slideDist = _scalarTracker.Advance(rawDist, 0.0, sensitivity);
        Point3d nextPos = _dragStartHandlePos + _dragStartUnitTangent * slideDist;
        int idx = _activeDrag.HandleIndex;

        _hasMovedDuringDrag = true;
        _conduit.ActiveDragBadgeText = $"Slide {slideDist:+0.00;-0.00;0.00}";
        var updated = CurveStretchSolver.WithHandlePosition(
            _dragStartState,
            idx,
            new Vec3(nextPos.X, nextPos.Y, nextPos.Z));
        _onStateEdited(updated, _dragStartState.CurrentCurve, true, idx, false);
    }

    private void BeginTangentScaleDrag(
        RhinoViewport viewport,
        double sx,
        double sy,
        Line mouseRay,
        CurveStretchState state,
        int handleIndex)
    {
        if (!_conduit.TryGetActiveTangentManipulatorGeometry(viewport, out _, out Point3d origin, out Vector3d unitTan, out Point3d sqPt, out _, out _, out _))
            return;

        var h = state.Handles[handleIndex];
        _dragStartState = state;
        _dragStartHandlePos = origin;
        _dragStartUnitTangent = unitTan;
        _dragStartTangentScale = System.Math.Clamp(h.TangentScale, CurveStretchSolver.MinTangentScale, CurveStretchSolver.MaxTangentScale);
        // Use a fixed screen-space reference length so drag sensitivity stays linear as the visual rod elongates/shrinks.
        double wpp = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, origin, _conduit.CharacteristicLength);
        _dragStartBaseTangentLen = System.Math.Max(wpp * 42.0, 1e-3);

        double raw0 = MouseDragPrimitives.TryComputeAxisDragDistance(viewport, sx, sy, mouseRay, origin, unitTan, out double d0)
            ? d0
            : _dragStartBaseTangentLen;
        _scalarTracker.Reset();
        _scalarTracker.Seed(raw0 / _dragStartBaseTangentLen, _dragStartTangentScale);

        _activeDrag = new CurveStretchHitTarget(CurveStretchHitKind.TangentScaleSquare, handleIndex);
        _conduit.ActiveDragTarget = _activeDrag;
        _conduit.CurrentSnapHit = null;
        _hasMovedDuringDrag = false;
        _requestRedraw();
    }

    private void UpdateTangentScaleDrag(
        RhinoViewport viewport,
        double sx,
        double sy,
        Line mouseRay,
        double sensitivity)
    {
        if (_dragStartState is null)
            return;

        if (!MouseDragPrimitives.TryComputeAxisDragDistance(viewport, sx, sy, mouseRay, _dragStartHandlePos, _dragStartUnitTangent, out double rawDist))
            return;

        double normalizedFactor = rawDist / _dragStartBaseTangentLen;
        double nextScale = _scalarTracker.Advance(
            normalizedFactor,
            _dragStartTangentScale,
            sensitivity,
            CurveStretchSolver.MinTangentScale,
            CurveStretchSolver.MaxTangentScale);

        int idx = _activeDrag.HandleIndex;
        _hasMovedDuringDrag = true;
        _conduit.ActiveDragBadgeText = $"Scale {nextScale:F2}x";
        var updated = CurveStretchSolver.WithHandleTangentScale(_dragStartState, idx, nextScale);
        _onStateEdited(updated, _dragStartState.CurrentCurve, true, idx, true);
    }

    private void BeginTangentArcDrag(
        Line mouseRay,
        CurveStretchState state,
        int handleIndex,
        CurveStretchHitKind arcKind)
    {
        if (!_conduit.TryGetHandleWorldPose(handleIndex, out Point3d origin, out _))
            origin = RhinoEdgeSampler.ToPoint3d(state.Handles[handleIndex].Position);

        _dragRotAxis = arcKind switch
        {
            CurveStretchHitKind.TangentArcX => Vector3d.XAxis,
            CurveStretchHitKind.TangentArcY => Vector3d.YAxis,
            _ => Vector3d.ZAxis
        };

        _dragPlane = new Plane(origin, _dragRotAxis);
        _dragStartHandlePos = origin;
        _dragStartState = state;
        _dragStartTangentVec = state.Handles[handleIndex].TangentVector;

        double angle0 = TryComputePlaneAngleDeg(mouseRay, _dragPlane, out double a0) ? a0 : 0.0;
        _scalarTracker.Reset();
        _scalarTracker.Seed(angle0, 0.0);

        _activeDrag = new CurveStretchHitTarget(arcKind, handleIndex);
        _conduit.ActiveDragTarget = _activeDrag;
        _conduit.CurrentSnapHit = null;
        _hasMovedDuringDrag = false;
        _requestRedraw();
    }

    private void UpdateTangentArcDrag(Line mouseRay, double sensitivity)
    {
        if (_dragStartState is null)
            return;

        if (!TryComputePlaneAngleDeg(mouseRay, _dragPlane, out double rawAngleDeg))
            return;

        double deltaDeg = _scalarTracker.Advance(rawAngleDeg, 0.0, sensitivity, isAngleDeg: true);
        double deltaRad = deltaDeg * (System.Math.PI / 180.0);

        Vec3 axisCore = new(_dragRotAxis.X, _dragRotAxis.Y, _dragRotAxis.Z);
        Vec3 rotated = CurveStretchSolver.RotateAroundAxis(_dragStartTangentVec, axisCore, deltaRad);

        int idx = _activeDrag.HandleIndex;
        string axisName = _activeDrag.Kind switch
        {
            CurveStretchHitKind.TangentArcX => "X",
            CurveStretchHitKind.TangentArcY => "Y",
            _ => "Z"
        };

        _hasMovedDuringDrag = true;
        _conduit.ActiveDragBadgeText = $"Rot {axisName}: {deltaDeg:+0.0;-0.0;0.0}°";
        var updated = CurveStretchSolver.WithHandleTangent(_dragStartState, idx, rotated);
        _onStateEdited(updated, _dragStartState.CurrentCurve, true, idx, true);
    }

    private void BeginGumballAxisDrag(
        RhinoViewport viewport,
        double sx,
        double sy,
        Line mouseRay,
        CurveStretchState state,
        int handleIndex,
        CurveStretchHitKind axisKind)
    {
        if (!_conduit.TryGetHandleWorldPose(handleIndex, out Point3d origin, out _))
            origin = RhinoEdgeSampler.ToPoint3d(state.Handles[handleIndex].Position);

        _dragGumballAxis = axisKind switch
        {
            CurveStretchHitKind.GumballAxisX => Vector3d.XAxis,
            CurveStretchHitKind.GumballAxisY => Vector3d.YAxis,
            _ => Vector3d.ZAxis
        };

        _dragStartState = state;
        _dragStartHandlePos = origin;
        double d0 = MouseDragPrimitives.TryComputeAxisDragDistance(viewport, sx, sy, mouseRay, origin, _dragGumballAxis, out double dist0)
            ? dist0
            : 0.0;
        _scalarTracker.Reset();
        _scalarTracker.Seed(d0, 0.0);

        _activeDrag = new CurveStretchHitTarget(axisKind, handleIndex);
        _conduit.ActiveDragTarget = _activeDrag;
        _conduit.ActiveDragBadgeText = string.Empty;
        _conduit.CurrentSnapHit = null;
        _hasMovedDuringDrag = false;
        _requestRedraw();
    }

    private void UpdateGumballAxisDrag(
        RhinoViewport viewport,
        double sx,
        double sy,
        Line mouseRay,
        double sensitivity)
    {
        if (_dragStartState is null)
            return;

        double signedDelta;
        if (_snapHelper.TrySnap(viewport, sx, sy, mouseRay, forceCurveSnap: false, out StretchSnapHit snapHit))
        {
            // Project scene snap point onto the 1D Gumball axis for exact axis-aligned snapping.
            signedDelta = Vector3d.Multiply(snapHit.Point - _dragStartHandlePos, _dragGumballAxis);
            _conduit.CurrentSnapHit = snapHit;
        }
        else
        {
            _conduit.CurrentSnapHit = null;
            if (!MouseDragPrimitives.TryComputeAxisDragDistance(viewport, sx, sy, mouseRay, _dragStartHandlePos, _dragGumballAxis, out double rawDist))
                return;
            signedDelta = _scalarTracker.Advance(rawDist, 0.0, sensitivity);
        }

        Point3d nextPos = _dragStartHandlePos + _dragGumballAxis * signedDelta;
        if (!nextPos.IsValid)
            return;

        string axisName = _activeDrag.Kind switch
        {
            CurveStretchHitKind.GumballAxisX => "X",
            CurveStretchHitKind.GumballAxisY => "Y",
            _ => "Z"
        };

        int idx = _activeDrag.HandleIndex;
        _hasMovedDuringDrag = true;
        _conduit.ActiveDragBadgeText = $"Δ{axisName}: {signedDelta:+0.00;-0.00;0.00}";
        var updated = CurveStretchSolver.WithHandlePosition(
            _dragStartState,
            idx,
            new Vec3(nextPos.X, nextPos.Y, nextPos.Z));
        _onStateEdited(updated, _dragStartState.CurrentCurve, true, idx, false);
    }

    private void BeginGumballPlaneDrag(
        Line mouseRay,
        CurveStretchState state,
        int handleIndex,
        CurveStretchHitKind planeKind)
    {
        if (!_conduit.TryGetHandleWorldPose(handleIndex, out Point3d origin, out _))
            origin = RhinoEdgeSampler.ToPoint3d(state.Handles[handleIndex].Position);

        _dragPlane = planeKind switch
        {
            CurveStretchHitKind.GumballPlaneXY => new Plane(origin, Vector3d.XAxis, Vector3d.YAxis),
            CurveStretchHitKind.GumballPlaneYZ => new Plane(origin, Vector3d.YAxis, Vector3d.ZAxis),
            _ => new Plane(origin, Vector3d.XAxis, Vector3d.ZAxis)
        };

        _dragStartState = state;
        _dragStartHandlePos = origin;
        _dragStartPlaneHit = MouseDragPrimitives.TryIntersectRayPlane(mouseRay, _dragPlane, out Point3d hitPt)
            ? hitPt
            : origin;

        _activeDrag = new CurveStretchHitTarget(planeKind, handleIndex);
        _conduit.ActiveDragTarget = _activeDrag;
        _conduit.ActiveDragBadgeText = string.Empty;
        _conduit.CurrentSnapHit = null;
        _hasMovedDuringDrag = false;
        _requestRedraw();
    }

    private void UpdateGumballPlaneDrag(
        RhinoViewport viewport,
        double sx,
        double sy,
        Line mouseRay,
        double sensitivity)
    {
        if (_dragStartState is null)
            return;

        Point3d nextPos;
        if (_snapHelper.TrySnap(viewport, sx, sy, mouseRay, forceCurveSnap: false, out StretchSnapHit snapHit))
        {
            // Project scene snap point onto the constrained Gumball plane.
            nextPos = _dragPlane.ClosestPoint(snapHit.Point);
            _conduit.CurrentSnapHit = snapHit;
        }
        else
        {
            _conduit.CurrentSnapHit = null;
            if (!MouseDragPrimitives.TryIntersectRayPlane(mouseRay, _dragPlane, out Point3d curHit))
                return;

            Vector3d delta = (curHit - _dragStartPlaneHit) * sensitivity;
            nextPos = _dragStartHandlePos + delta;
        }

        if (!nextPos.IsValid)
            return;

        Vector3d total = nextPos - _dragStartHandlePos;
        double du = Vector3d.Multiply(total, _dragPlane.XAxis);
        double dv = Vector3d.Multiply(total, _dragPlane.YAxis);
        string planeName = _activeDrag.Kind switch
        {
            CurveStretchHitKind.GumballPlaneXY => "XY",
            CurveStretchHitKind.GumballPlaneYZ => "YZ",
            _ => "XZ"
        };

        int idx = _activeDrag.HandleIndex;
        _hasMovedDuringDrag = true;
        _conduit.ActiveDragBadgeText = $"Δ{planeName}: {du:+0.00;-0.00;0.00}, {dv:+0.00;-0.00;0.00}";
        var updated = CurveStretchSolver.WithHandlePosition(
            _dragStartState,
            idx,
            new Vec3(nextPos.X, nextPos.Y, nextPos.Z));
        _onStateEdited(updated, _dragStartState.CurrentCurve, true, idx, false);
    }

    private void ApplyAxisOrientationClick(CurveStretchState state, int handleIndex, CurveStretchHitKind axisKind)
    {
        if (handleIndex < 0 || handleIndex >= state.Handles.Count)
            return;

        Vec3 axis = axisKind switch
        {
            CurveStretchHitKind.TangentAxisX => Vec3.XAxis,
            CurveStretchHitKind.TangentAxisY => Vec3.YAxis,
            _ => Vec3.ZAxis
        };

        Vec3 aligned = CurveStretchSolver.OrientTangentAlongAxis(state.Handles[handleIndex].TangentVector, axis, flipIfAligned: true);
        var updated = CurveStretchSolver.WithHandleTangent(state, handleIndex, aligned);
        _onStateEdited(updated, state.CurrentCurve, false, handleIndex, true);
        _onDragCompleted();
    }

    private CurveStretchHitTarget HitTest(RhinoViewport viewport, double sx, double sy)
    {
        var state = _getState();
        if (state.Handles.Count == 0)
            return CurveStretchHitTarget.None;

        double bestDist = double.MaxValue;
        var bestTarget = CurveStretchHitTarget.None;

        void Consider(CurveStretchHitKind kind, int handleIdx, double dist, double bonus = 0.0)
        {
            double score = dist - bonus;
            if (score < bestDist)
            {
                bestDist = score;
                bestTarget = new CurveStretchHitTarget(kind, handleIdx);
            }
        }

        // 1. Active Handle Tangent Manipulator (highest priority when active).
        if (_conduit.TryGetActiveTangentManipulatorGeometry(
                viewport,
                out int activeTanIdx,
                out Point3d tanOrigin,
                out Vector3d unitTan,
                out Point3d scaleSqPt,
                out Point3d arrowTipPt,
                out double arcRadius,
                out double axisStubLen))
        {
            if (MouseDragPrimitives.TryHitTestPoint(viewport, sx, sy, scaleSqPt, 13.0, out double dSq))
                Consider(CurveStretchHitKind.TangentScaleSquare, activeTanIdx, dSq, bonus: 3.0);

            if (MouseDragPrimitives.TryHitTestPoint(viewport, sx, sy, arrowTipPt, 15.0, out double dArrow))
                Consider(CurveStretchHitKind.TangentArrow, activeTanIdx, dArrow, bonus: 2.5);
            else if (MouseDragPrimitives.TryHitTestSegment(viewport, sx, sy, scaleSqPt, arrowTipPt, 10.0, out double dShaft))
                Consider(CurveStretchHitKind.TangentArrow, activeTanIdx, dShaft, bonus: 1.5);

            // Bidirectional dashed axis orientation lines (exclude inner 28% near origin so handle center remains easy to pick).
            HitTestAxisStub(viewport, sx, sy, tanOrigin, Vector3d.XAxis, axisStubLen, CurveStretchHitKind.TangentAxisX, activeTanIdx, Consider);
            HitTestAxisStub(viewport, sx, sy, tanOrigin, Vector3d.YAxis, axisStubLen, CurveStretchHitKind.TangentAxisY, activeTanIdx, Consider);
            HitTestAxisStub(viewport, sx, sy, tanOrigin, Vector3d.ZAxis, axisStubLen, CurveStretchHitKind.TangentAxisZ, activeTanIdx, Consider);

            // 90° dotted quarter-arcs matching ConduitPrimitives / CurveStretchDisplayConduit.TryGetQuarterArcFrame.
            if (CurveStretchDisplayConduit.TryGetQuarterArcFrame(unitTan, Vector3d.XAxis, Vector3d.YAxis, Vector3d.ZAxis, out Vector3d xU, out Vector3d xV))
                HitTestQuarterArc(viewport, sx, sy, tanOrigin, xU, xV, arcRadius, CurveStretchHitKind.TangentArcX, activeTanIdx, Consider);
            if (CurveStretchDisplayConduit.TryGetQuarterArcFrame(unitTan, Vector3d.YAxis, Vector3d.ZAxis, Vector3d.XAxis, out Vector3d yU, out Vector3d yV))
                HitTestQuarterArc(viewport, sx, sy, tanOrigin, yU, yV, arcRadius, CurveStretchHitKind.TangentArcY, activeTanIdx, Consider);
            if (CurveStretchDisplayConduit.TryGetQuarterArcFrame(unitTan, Vector3d.ZAxis, Vector3d.XAxis, Vector3d.YAxis, out Vector3d zU, out Vector3d zV))
                HitTestQuarterArc(viewport, sx, sy, tanOrigin, zU, zV, arcRadius, CurveStretchHitKind.TangentArcZ, activeTanIdx, Consider);
        }

        else if (_conduit.TryGetActiveGumballGeometry(
                viewport,
                out int activeGbIdx,
                out Point3d gbOrigin,
                out double gbStart,
                out double gbTip,
                out double gbPlaneIn,
                out double gbPlaneOut))
        {
            // Gumball 1D axis arrows (higher priority than plane quads).
            if (CurveStretchDisplayConduit.IsGumballAxisVisible(viewport, Vector3d.XAxis))
                HitTestGumballAxis(viewport, sx, sy, gbOrigin, Vector3d.XAxis, gbStart, gbTip, CurveStretchHitKind.GumballAxisX, activeGbIdx, Consider);
            if (CurveStretchDisplayConduit.IsGumballAxisVisible(viewport, Vector3d.YAxis))
                HitTestGumballAxis(viewport, sx, sy, gbOrigin, Vector3d.YAxis, gbStart, gbTip, CurveStretchHitKind.GumballAxisY, activeGbIdx, Consider);
            if (CurveStretchDisplayConduit.IsGumballAxisVisible(viewport, Vector3d.ZAxis))
                HitTestGumballAxis(viewport, sx, sy, gbOrigin, Vector3d.ZAxis, gbStart, gbTip, CurveStretchHitKind.GumballAxisZ, activeGbIdx, Consider);

            // Gumball 2D plane squares.
            if (CurveStretchDisplayConduit.IsGumballPlaneVisible(viewport, Vector3d.ZAxis))
                HitTestGumballPlaneQuad(viewport, sx, sy, gbOrigin, Vector3d.XAxis, Vector3d.YAxis, gbPlaneIn, gbPlaneOut, CurveStretchHitKind.GumballPlaneXY, activeGbIdx, Consider);
            if (CurveStretchDisplayConduit.IsGumballPlaneVisible(viewport, Vector3d.XAxis))
                HitTestGumballPlaneQuad(viewport, sx, sy, gbOrigin, Vector3d.YAxis, Vector3d.ZAxis, gbPlaneIn, gbPlaneOut, CurveStretchHitKind.GumballPlaneYZ, activeGbIdx, Consider);
            if (CurveStretchDisplayConduit.IsGumballPlaneVisible(viewport, Vector3d.YAxis))
                HitTestGumballPlaneQuad(viewport, sx, sy, gbOrigin, Vector3d.XAxis, Vector3d.ZAxis, gbPlaneIn, gbPlaneOut, CurveStretchHitKind.GumballPlaneXZ, activeGbIdx, Consider);
        }

        // 2. All handle points & purple slide triangles.
        for (int i = 0; i < state.Handles.Count; i++)
        {
            if (_conduit.TryGetSlideTriangleScreenGeometry(
                    viewport,
                    i,
                    out Point2d handle2d,
                    out _,
                    out _,
                    out _,
                    out Point2d triCenter))
            {
                double dHandle = MouseDragPrimitives.Dist2D(handle2d.X - sx, handle2d.Y - sy);
                if (dHandle < HandleHitRadiusPx)
                    Consider(CurveStretchHitKind.HandlePoint, i, dHandle, bonus: 4.0);

                double dTri = MouseDragPrimitives.Dist2D(triCenter.X - sx, triCenter.Y - sy);
                if (dTri < TriangleHitRadiusPx)
                    Consider(CurveStretchHitKind.HandleSlideTriangle, i, dTri, bonus: 2.0);
            }
        }

        return bestTarget;
    }

    private static void HitTestAxisStub(
        RhinoViewport viewport,
        double sx,
        double sy,
        Point3d origin,
        Vector3d axis,
        double length,
        CurveStretchHitKind kind,
        int handleIdx,
        Action<CurveStretchHitKind, int, double, double> consider)
    {
        Point3d posStart = origin + axis * (length * 0.28);
        Point3d posEnd = origin + axis * length;
        if (MouseDragPrimitives.TryHitTestSegment(viewport, sx, sy, posStart, posEnd, 10.0, out double dPos))
            consider(kind, handleIdx, dPos, 1.0);

        Point3d negStart = origin - axis * (length * 0.28);
        Point3d negEnd = origin - axis * length;
        if (MouseDragPrimitives.TryHitTestSegment(viewport, sx, sy, negStart, negEnd, 10.0, out double dNeg))
            consider(kind, handleIdx, dNeg, 1.0);
    }

    private static void HitTestQuarterArc(
        RhinoViewport viewport,
        double sx,
        double sy,
        Point3d origin,
        Vector3d uAxis,
        Vector3d vAxis,
        double radius,
        CurveStretchHitKind kind,
        int handleIdx,
        Action<CurveStretchHitKind, int, double, double> consider)
    {
        const int segs = 12;
        double best = ArcHitRadiusPx;
        Point3d prev = origin + uAxis * radius;

        for (int i = 1; i <= segs; i++)
        {
            double a = (0.5 * System.Math.PI) * i / segs;
            Point3d curr = origin + (uAxis * System.Math.Cos(a) + vAxis * System.Math.Sin(a)) * radius;
            if (MouseDragPrimitives.TryHitTestSegment(viewport, sx, sy, prev, curr, best, out double d))
                best = d;
            prev = curr;
        }

        if (best < ArcHitRadiusPx)
            consider(kind, handleIdx, best, 0.5);
    }

    private static void HitTestGumballAxis(
        RhinoViewport viewport,
        double sx,
        double sy,
        Point3d origin,
        Vector3d axis,
        double startDist,
        double tipDist,
        CurveStretchHitKind kind,
        int handleIdx,
        Action<CurveStretchHitKind, int, double, double> consider)
    {
        Point3d pStart = origin + axis * startDist;
        Point3d pTip = origin + axis * tipDist;
        if (MouseDragPrimitives.TryHitTestPoint(viewport, sx, sy, pTip, 13.0, out double dTip))
            consider(kind, handleIdx, dTip, 2.2);
        else if (MouseDragPrimitives.TryHitTestSegment(viewport, sx, sy, pStart, pTip, 9.5, out double dSeg))
            consider(kind, handleIdx, dSeg, 1.4);
    }

    private static void HitTestGumballPlaneQuad(
        RhinoViewport viewport,
        double sx,
        double sy,
        Point3d origin,
        Vector3d uAxis,
        Vector3d vAxis,
        double innerDist,
        double outerDist,
        CurveStretchHitKind kind,
        int handleIdx,
        Action<CurveStretchHitKind, int, double, double> consider)
    {
        Point3d p00 = origin + uAxis * innerDist + vAxis * innerDist;
        Point3d p10 = origin + uAxis * outerDist + vAxis * innerDist;
        Point3d p11 = origin + uAxis * outerDist + vAxis * outerDist;
        Point3d p01 = origin + uAxis * innerDist + vAxis * outerDist;

        if (!MouseDragPrimitives.IsInFrontOfCamera(viewport, p00) ||
            !MouseDragPrimitives.IsInFrontOfCamera(viewport, p10) ||
            !MouseDragPrimitives.IsInFrontOfCamera(viewport, p11) ||
            !MouseDragPrimitives.IsInFrontOfCamera(viewport, p01))
        {
            return;
        }

        Point2d c0 = viewport.WorldToClient(p00);
        Point2d c1 = viewport.WorldToClient(p10);
        Point2d c2 = viewport.WorldToClient(p11);
        Point2d c3 = viewport.WorldToClient(p01);
        if (!c0.IsValid || !c1.IsValid || !c2.IsValid || !c3.IsValid)
            return;

        if (IsPointInsideConvexQuad2D(sx, sy, c0, c1, c2, c3))
        {
            double cx = 0.25 * (c0.X + c1.X + c2.X + c3.X);
            double cy = 0.25 * (c0.Y + c1.Y + c2.Y + c3.Y);
            double dCenter = MouseDragPrimitives.Dist2D(sx - cx, sy - cy);
            consider(kind, handleIdx, System.Math.Min(dCenter, 6.0), 0.5);
        }
    }

    private static bool IsPointInsideConvexQuad2D(double px, double py, Point2d a, Point2d b, Point2d c, Point2d d)
    {
        static double Cross(Point2d u, Point2d v, double x, double y) =>
            (v.X - u.X) * (y - u.Y) - (v.Y - u.Y) * (x - u.X);

        double s0 = Cross(a, b, px, py);
        double s1 = Cross(b, c, px, py);
        double s2 = Cross(c, d, px, py);
        double s3 = Cross(d, a, px, py);

        bool hasNeg = s0 < 0 || s1 < 0 || s2 < 0 || s3 < 0;
        bool hasPos = s0 > 0 || s1 > 0 || s2 > 0 || s3 > 0;
        return !(hasNeg && hasPos);
    }

    private static bool TryComputePlaneAngleDeg(Line mouseRay, Plane plane, out double angleDeg)
    {
        angleDeg = 0.0;
        if (!MouseDragPrimitives.TryIntersectRayPlane(mouseRay, plane, out Point3d hit))
            return false;

        Vector3d rel = hit - plane.Origin;
        double x = Vector3d.Multiply(rel, plane.XAxis);
        double y = Vector3d.Multiply(rel, plane.YAxis);
        if (x * x + y * y < 1e-10)
            return false;

        angleDeg = System.Math.Atan2(y, x) * (180.0 / System.Math.PI);
        return double.IsFinite(angleDeg);
    }

    private double ComputeEffectiveSensitivity()
    {
        double baseSens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(_getDragSensitivity());
        // Don't apply Ctrl fine damping when Ctrl+Alt curve snap combo is active.
        if (StretchSceneSnapHelper.IsCtrlKeyDown() && !StretchSceneSnapHelper.IsAltKeyDown())
            return baseSens * MouseDragPrimitives.CtrlFineMultiplier;
        return baseSens;
    }

    private void ClearActiveDrag()
    {
        _activeDrag = CurveStretchHitTarget.None;
        _conduit.ActiveDragTarget = CurveStretchHitTarget.None;
        _conduit.ActiveDragBadgeText = string.Empty;
        _conduit.CurrentSnapHit = null;
        _dragStartState = null;
        _dragStartCoreCurve = null;
        _dragStartRhinoCurve?.Dispose();
        _dragStartRhinoCurve = null;
        _hasMovedDuringDrag = false;
        _scalarTracker.Reset();
    }
}
