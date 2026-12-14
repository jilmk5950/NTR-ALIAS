using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino;
using Rhino.ApplicationSettings;
using Rhino.Commands;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for direct 3D viewport manipulation during Alias-style Surface Edge Align:
/// - Click continuity pill: cycles G0 -> G1 -> G2 -> G3 -> G0
/// - Click corner Outer Edge tag: toggles Edge Align <-> Skew
/// - Drag Partial blue arrows along Master edge with non-modal Rhino Osnap (auto-enables Partial)
/// - Drag Start/Center/End Tangent, Curvature (G2), and G3 scale arrows (Center preserves Start:End ratio)
/// - Drag Skew rim grip inside corner tangent plane
/// - Quick right-click (&lt; 5px): confirms and commits without interfering with right-drag orbit
/// </summary>
public sealed class AlignMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly RhinoDoc _doc;
    private readonly AlignDisplayConduit _conduit;
    private readonly Func<AlignDefinition> _getDefinition;
    private readonly Func<Curve?> _getFullMasterCurve;
    private readonly Func<bool> _getUseArcLengthPartial;
    private readonly Func<IReadOnlyCollection<Guid>> _getExcludedOsnapObjectIds;
    private readonly Action<AlignDefinition> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;
    private readonly CurveDragOsnapHelper _osnap = new();

    private AlignHandleId _draggingHandle = AlignHandleId.None;
    private RightClickConfirmTracker _rightClick;
    private ScalarDragTracker _scalarDrag;
    private bool _didEditDuringDrag;
    private bool _wasPartialSnappedLastFrame;

    // Drag snapshots preventing any initial jump on mouse-down
    private Point3d _scaleOrigin;
    private Vector3d _scaleAxis;
    private double _scaleBaseArmLength = 1.0;
    private double _scaleInitValue = 1.0;
    private double _scaleDragMin = -25.0;
    private double _scaleDragMax = 25.0;
    private double _centerInitStartScale = 1.0;
    private double _centerInitEndScale = 1.0;
    private double _centerStartBaseArm = 1.0;
    private double _centerEndBaseArm = 1.0;

    private AlignCornerSkewAnchor _skewCorner;

    public AlignMouseCallback(
        RhinoDoc doc,
        AlignDisplayConduit conduit,
        Func<AlignDefinition> getDefinition,
        Func<Curve?> getFullMasterCurve,
        Func<bool> getUseArcLengthPartial,
        Func<IReadOnlyCollection<Guid>> getExcludedOsnapObjectIds,
        Action<AlignDefinition> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _doc = doc;
        _conduit = conduit;
        _getDefinition = getDefinition;
        _getFullMasterCurve = getFullMasterCurve;
        _getUseArcLengthPartial = getUseArcLengthPartial;
        _getExcludedOsnapObjectIds = getExcludedOsnapObjectIds;
        _onDefinitionEdited = onDefinitionEdited;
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
            if (!Command.InCommand() && _draggingHandle == AlignHandleId.None && !e.ShiftKeyDown && !e.CtrlKeyDown)
                _rightClick.Begin(e.ViewportPoint);
            return;
        }

        if (e.MouseButton != MouseButton.Left)
            return;

        if (Command.InCommand() && _draggingHandle == AlignHandleId.None)
            return;

        AlignHandleId hit = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
        if (hit == AlignHandleId.None)
            return;

        // Clickable 2D continuity pill: cycle G0 -> G1 -> G2 -> G3 -> G0
        if (hit == AlignHandleId.ContinuityPill)
        {
            var def = _getDefinition();
            if (def.HasMasterSurface)
            {
                var next = (ContinuityOrder)(((int)def.Parameters.Continuity + 1) % 4);
                def.Parameters = def.Parameters with { Continuity = next };
                _conduit.HoveredHandle = hit;
                _onDefinitionEdited(def);
                _onDragCompleted();
            }
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        // Clickable 2D corner Outer Edge tag: toggle EdgeAlign <-> Skew
        if (hit is AlignHandleId.StartOuterEdgeTag or AlignHandleId.EndOuterEdgeTag)
        {
            var def = _getDefinition();
            var p = def.Parameters;
            bool isStart = hit == AlignHandleId.StartOuterEdgeTag;
            var current = isStart ? p.StartOuterEdge : p.EffectiveEndOuterEdge;
            var toggled = current == AlignOuterEdgeMode.Skew ? AlignOuterEdgeMode.EdgeAlign : AlignOuterEdgeMode.Skew;

            var curOut = _conduit.Output;
            if (toggled == AlignOuterEdgeMode.Skew && curOut is { Success: true })
            {
                if (p.AlignStartEndTogether)
                {
                    double seed = isStart ? curOut.CurrentStartSkewDeg : curOut.CurrentEndSkewDeg;
                    def.Parameters = p with
                    {
                        StartOuterEdge = toggled,
                        EndOuterEdge = toggled,
                        StartSkewAngleDeg = seed,
                        EndSkewAngleDeg = seed
                    };
                }
                else if (isStart)
                {
                    def.Parameters = p with
                    {
                        StartOuterEdge = toggled,
                        StartSkewAngleDeg = curOut.CurrentStartSkewDeg
                    };
                }
                else
                {
                    def.Parameters = p with
                    {
                        EndOuterEdge = toggled,
                        EndSkewAngleDeg = curOut.CurrentEndSkewDeg
                    };
                }
            }
            else if (p.AlignStartEndTogether)
                def.Parameters = p with { StartOuterEdge = toggled, EndOuterEdge = toggled };
            else if (isStart)
                def.Parameters = p with { StartOuterEdge = toggled };
            else
                def.Parameters = p with { EndOuterEdge = toggled };

            _conduit.HoveredHandle = hit;
            _onDefinitionEdited(def);
            _onDragCompleted();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        // Begin drag on Partial, Scale, or Skew handle
        _draggingHandle = hit;
        _didEditDuringDrag = false;
        _scalarDrag.Reset();
        _wasPartialSnappedLastFrame = false;
        _osnap.Clear();
        _conduit.ActiveOsnapHit = null;
        _conduit.ActiveHandle = hit;
        _conduit.HoveredHandle = hit;

        if (e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line initRay))
            SeedDragOnMouseDown(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, hit, initRay);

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

            if (_draggingHandle == AlignHandleId.None)
            {
                if (Command.InCommand())
                    return;

                if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                    return;
                _hoverThrottle.Restart();

                AlignHandleId hover = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
                if (hover != _conduit.HoveredHandle)
                {
                    _conduit.HoveredHandle = hover;
                    _onRedrawRequested();
                }
                return;
            }

            e.Cancel = true;
            UpdateDrag(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, e.ShiftKeyDown, e.CtrlKeyDown);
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
                if (!Command.InCommand() && _draggingHandle == AlignHandleId.None &&
                    !e.ShiftKeyDown && !e.CtrlKeyDown && _rightClick.TryConfirmOnRelease(e.ViewportPoint))
                {
                    e.Cancel = true;
                    Eto.Forms.Application.Instance.AsyncInvoke(_onConfirmRequested);
                }
                return;
            }

            if (e.MouseButton == MouseButton.Left && _draggingHandle != AlignHandleId.None)
            {
                bool edited = _didEditDuringDrag;
                _draggingHandle = AlignHandleId.None;
                _didEditDuringDrag = false;
                _scalarDrag.Reset();
                _wasPartialSnappedLastFrame = false;
                _osnap.Clear();
                _conduit.ActiveOsnapHit = null;
                _conduit.ActiveHandle = AlignHandleId.None;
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

    private void SeedDragOnMouseDown(RhinoViewport viewport, double screenX, double screenY, AlignHandleId hit, Line initRay)
    {
        var def = _getDefinition();
        var p = def.Parameters;

        if (hit is AlignHandleId.PartialStart or AlignHandleId.PartialEnd)
        {
            Curve? masterCrv = _getFullMasterCurve();
            if (masterCrv is null)
                return;

            bool isStart = hit == AlignHandleId.PartialStart;
            double currVal = isStart ? p.PartialStart : p.PartialEnd;
            Point3d oppPt = Point3d.Unset;
            if (_conduit.Output?.HandleAnchors is { } a)
                oppPt = isStart ? a.PartialEndPoint : a.PartialStartPoint;

            bool byArcLength = _getUseArcLengthPartial();
            _osnap.BuildCandidates(
                _doc,
                masterCrv,
                byArcLength: byArcLength,
                oppositePoint: oppPt.IsValid ? oppPt : null,
                excludeObjectIds: _getExcludedOsnapObjectIds());

            if (MouseDragPrimitives.TryProjectRayToCurveFraction(initRay, masterCrv, byArcLength: byArcLength, out double rawFrac))
            {
                double mapped = p.FlipMasterDirection ? 1.0 - rawFrac : rawFrac;
                _scalarDrag.Seed(mapped, currVal);
            }
            return;
        }

        if (hit is AlignHandleId.StartSkewGrip or AlignHandleId.EndSkewGrip)
        {
            bool isStart = hit == AlignHandleId.StartSkewGrip;
            if (!_conduit.TryGetSkewCorner(isStart, out _skewCorner))
                return;

            Vector3d uAxis = _skewCorner.CrossDir;
            if (!uAxis.Unitize()) return;
            Vector3d vAxis = Vector3d.CrossProduct(_skewCorner.SurfaceNormal, uAxis);
            if (!vAxis.Unitize()) return;
            if (Vector3d.Multiply(vAxis, _skewCorner.EdgeDir) < 0.0)
                vAxis = -vAxis;

            var plane = new Plane(_skewCorner.Origin, uAxis, vAxis);
            if (MouseDragPrimitives.TryIntersectRayPlane(initRay, plane, out Point3d hitPt))
            {
                Vector3d v = hitPt - _skewCorner.Origin;
                double cursorDeg = System.Math.Atan2(Vector3d.Multiply(v, vAxis), Vector3d.Multiply(v, uAxis)) * (180.0 / System.Math.PI);
                double currSkew = isStart ? p.StartSkewAngleDeg : p.EffectiveEndSkewAngleDeg;
                _scalarDrag.Seed(cursorDeg, currSkew);
            }
            return;
        }

        if (_conduit.TryGetScaleArrowAnchor(hit, out var anchor))
        {
            _scaleOrigin = anchor.BaseOrigin;
            _scaleAxis = anchor.ReferenceAxis;
            if (!_scaleAxis.Unitize())
                return;

            _scaleBaseArmLength = System.Math.Max(anchor.BaseArmLength, 1e-4);

            (double sStart, double sEnd) = GetCurrentScalePair(hit, p);
            _centerInitStartScale = sStart;
            _centerInitEndScale = sEnd;

            bool isCenter = IsCenterScaleHandle(hit);
            bool isStart = IsStartScaleHandle(hit);
            _scaleInitValue = isCenter ? 0.5 * (sStart + sEnd) : (isStart ? sStart : sEnd);
            _scaleDragMin = System.Math.Max(-50.0, System.Math.Min(-25.0, _scaleInitValue));
            _scaleDragMax = System.Math.Min(50.0, System.Math.Max(25.0, _scaleInitValue));

            (AlignHandleId startId, AlignHandleId endId) = GetScaleEndHandles(hit);
            _centerStartBaseArm = _conduit.TryGetScaleArrowAnchor(startId, out var startAnchor)
                ? System.Math.Max(startAnchor.BaseArmLength, 1e-4)
                : _scaleBaseArmLength;
            _centerEndBaseArm = _conduit.TryGetScaleArrowAnchor(endId, out var endAnchor)
                ? System.Math.Max(endAnchor.BaseArmLength, 1e-4)
                : _scaleBaseArmLength;

            if (MouseDragPrimitives.TryComputeAxisDragDistance(
                    viewport, screenX, screenY, initRay, _scaleOrigin, _scaleAxis, out double initDist))
            {
                _scalarDrag.Seed(initDist / _scaleBaseArmLength, _scaleInitValue);
            }
        }
    }

    private void UpdateDrag(RhinoViewport viewport, double screenX, double screenY, bool shiftHeld, bool ctrlHeld)
    {
        if (!viewport.GetFrustumLine(screenX, screenY, out Line mouseRay))
            return;

        var def = _getDefinition();
        var p = def.Parameters;
        double sens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(def.DragSensitivity)
            * (ctrlHeld ? MouseDragPrimitives.CtrlFineMultiplier : 1.0);

        switch (_draggingHandle)
        {
            case AlignHandleId.PartialStart:
            case AlignHandleId.PartialEnd:
            {
                Curve? masterCrv = _getFullMasterCurve();
                if (masterCrv is null)
                    return;

                bool isStart = _draggingHandle == AlignHandleId.PartialStart;
                double minVal = isStart ? 0.0 : System.Math.Min(0.99, p.PartialStart + 0.01);
                double maxVal = isStart ? System.Math.Max(0.01, p.PartialEnd - 0.01) : 1.0;
                double currVal = isStart ? p.PartialStart : p.PartialEnd;

                double nextVal;
                if (CurveDragOsnapHelper.IsOsnapEnabledNow() &&
                    _osnap.TrySnap(viewport, screenX, screenY, CurveDragOsnapHelper.DefaultSnapRadiusPx, ModelAidSettings.OsnapModes, out CurveOsnapHit hit))
                {
                    double snappedFrac = p.FlipMasterDirection ? 1.0 - hit.Fraction : hit.Fraction;
                    if (snappedFrac >= minVal - 1e-6 && snappedFrac <= maxVal + 1e-6)
                    {
                        _conduit.ActiveOsnapHit = hit;
                        _wasPartialSnappedLastFrame = true;
                        nextVal = System.Math.Clamp(snappedFrac, minVal, maxVal);
                    }
                    else
                    {
                        _conduit.ActiveOsnapHit = null;
                        if (!TryResolveFreePartialFraction(mouseRay, masterCrv, p.FlipMasterDirection, currVal, sens, minVal, maxVal, out nextVal))
                            return;
                    }
                }
                else
                {
                    _conduit.ActiveOsnapHit = null;
                    if (!TryResolveFreePartialFraction(mouseRay, masterCrv, p.FlipMasterDirection, currVal, sens, minVal, maxVal, out nextVal))
                        return;
                }

                // Snap cleanly to exact 0.0 / 1.0 within tiny end margin so Alias single-arrow snap activates smoothly.
                if (isStart && nextVal < 0.004) nextVal = 0.0;
                if (!isStart && nextVal > 0.996) nextVal = 1.0;

                nextVal = System.Math.Round(nextVal, 4);
                def.Parameters = isStart
                    ? p with { Partial = true, PartialStart = nextVal }
                    : p with { Partial = true, PartialEnd = nextVal };
                NotifyDragEdit(def);
                break;
            }

            case AlignHandleId.StartSkewGrip:
            case AlignHandleId.EndSkewGrip:
            {
                bool isStart = _draggingHandle == AlignHandleId.StartSkewGrip;
                Vector3d uAxis = _skewCorner.CrossDir;
                if (!uAxis.Unitize()) return;
                Vector3d vAxis = Vector3d.CrossProduct(_skewCorner.SurfaceNormal, uAxis);
                if (!vAxis.Unitize()) return;
                if (Vector3d.Multiply(vAxis, _skewCorner.EdgeDir) < 0.0)
                    vAxis = -vAxis;

                var plane = new Plane(_skewCorner.Origin, uAxis, vAxis);
                if (!MouseDragPrimitives.TryIntersectRayPlane(mouseRay, plane, out Point3d hitPt))
                    return;

                Vector3d v = hitPt - _skewCorner.Origin;
                double rawDeg = System.Math.Atan2(Vector3d.Multiply(v, vAxis), Vector3d.Multiply(v, uAxis)) * (180.0 / System.Math.PI);
                double currSkew = isStart ? p.StartSkewAngleDeg : p.EffectiveEndSkewAngleDeg;
                double nextSkew = System.Math.Round(_scalarDrag.Advance(rawDeg, currSkew, sens, -75.0, 75.0, isAngleDeg: true), 1);

                if (p.AlignStartEndTogether || shiftHeld)
                    def.Parameters = p with { StartSkewAngleDeg = nextSkew, EndSkewAngleDeg = nextSkew };
                else if (isStart)
                    def.Parameters = p with { StartSkewAngleDeg = nextSkew };
                else
                    def.Parameters = p with { EndSkewAngleDeg = nextSkew };

                NotifyDragEdit(def);
                break;
            }

            default:
            {
                if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                        viewport, screenX, screenY, mouseRay, _scaleOrigin, _scaleAxis, out double rawDist))
                {
                    return;
                }

                double rawScale = rawDist / _scaleBaseArmLength;
                double nextScale = _scalarDrag.Advance(rawScale, _scaleInitValue, sens, _scaleDragMin, _scaleDragMax);

                ApplyScaleHandleDrag(def, _draggingHandle, nextScale, shiftHeld);
                NotifyDragEdit(def);
                break;
            }
        }
    }

    private bool TryResolveFreePartialFraction(
        Line mouseRay,
        Curve masterCrv,
        bool flipMasterDir,
        double currVal,
        double sens,
        double minVal,
        double maxVal,
        out double nextVal)
    {
        nextVal = currVal;
        bool byArcLength = _getUseArcLengthPartial();
        if (!MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, masterCrv, byArcLength: byArcLength, out double rawFrac))
            return false;

        double mapped = flipMasterDir ? 1.0 - rawFrac : rawFrac;
        if (_wasPartialSnappedLastFrame)
        {
            _wasPartialSnappedLastFrame = false;
            _scalarDrag.Seed(mapped, currVal);
        }

        nextVal = _scalarDrag.Advance(mapped, currVal, sens, minVal, maxVal);
        return true;
    }

    private void ApplyScaleHandleDrag(AlignDefinition def, AlignHandleId handle, double nextScale, bool shiftHeld)
    {
        var p = def.Parameters;
        bool linkBoth = p.AlignStartEndTogether || p.TangentBalance || shiftHeld;

        switch (handle)
        {
            case AlignHandleId.StartTangentScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: true, p.StartTangentScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartTangentScale = val, EndTangentScale = val }
                    : p with { StartTangentScale = val };
                break;
            }

            case AlignHandleId.EndTangentScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: true, p.EffectiveEndTangentScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartTangentScale = val, EndTangentScale = val }
                    : p with { EndTangentScale = val };
                break;
            }

            case AlignHandleId.CenterTangentScale:
            {
                if (linkBoth)
                {
                    double val = FinalizeDragScale(nextScale, isG1: true, _scaleInitValue, _scaleDragMin, _scaleDragMax);
                    def.Parameters = p with { StartTangentScale = val, EndTangentScale = val };
                }
                else
                {
                    (double s, double e) = ComputeCenterScalePair(nextScale, isG1: true, p.StartTangentScale, p.EffectiveEndTangentScale);
                    def.Parameters = p with { StartTangentScale = s, EndTangentScale = e };
                }
                break;
            }

            case AlignHandleId.StartCurvatureScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.StartCurvatureScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartCurvatureScale = val, EndCurvatureScale = val }
                    : p with { StartCurvatureScale = val };
                break;
            }

            case AlignHandleId.EndCurvatureScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.EffectiveEndCurvatureScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartCurvatureScale = val, EndCurvatureScale = val }
                    : p with { EndCurvatureScale = val };
                break;
            }

            case AlignHandleId.CenterCurvatureScale:
            {
                if (linkBoth)
                {
                    double val = FinalizeDragScale(nextScale, isG1: false, _scaleInitValue, _scaleDragMin, _scaleDragMax);
                    def.Parameters = p with { StartCurvatureScale = val, EndCurvatureScale = val };
                }
                else
                {
                    (double s, double e) = ComputeCenterScalePair(nextScale, isG1: false, p.StartCurvatureScale, p.EffectiveEndCurvatureScale);
                    def.Parameters = p with { StartCurvatureScale = s, EndCurvatureScale = e };
                }
                break;
            }

            case AlignHandleId.StartG3Scale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.StartG3Scale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartG3Scale = val, EndG3Scale = val }
                    : p with { StartG3Scale = val };
                break;
            }

            case AlignHandleId.EndG3Scale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.EffectiveEndG3Scale, _scaleDragMin, _scaleDragMax);
                def.Parameters = linkBoth
                    ? p with { StartG3Scale = val, EndG3Scale = val }
                    : p with { EndG3Scale = val };
                break;
            }

            case AlignHandleId.CenterG3Scale:
            {
                if (linkBoth)
                {
                    double val = FinalizeDragScale(nextScale, isG1: false, _scaleInitValue, _scaleDragMin, _scaleDragMax);
                    def.Parameters = p with { StartG3Scale = val, EndG3Scale = val };
                }
                else
                {
                    (double s, double e) = ComputeCenterScalePair(nextScale, isG1: false, p.StartG3Scale, p.EffectiveEndG3Scale);
                    def.Parameters = p with { StartG3Scale = s, EndG3Scale = e };
                }
                break;
            }
        }
    }

    private (double Start, double End) ComputeCenterScalePair(
        double nextScale,
        bool isG1,
        double prevStart,
        double prevEnd)
    {
        double sRaw, eRaw;
        if (_centerInitStartScale * _centerInitEndScale > 0.0 &&
            System.Math.Abs(_centerInitStartScale + _centerInitEndScale) > 0.1)
        {
            double initRef = 0.5 * (_centerInitStartScale + _centerInitEndScale);
            double ratio = nextScale / initRef;
            sRaw = _centerInitStartScale * ratio;
            eRaw = _centerInitEndScale * ratio;
        }
        else
        {
            // Opposite-signed or near-zero sum: apply uniform additive world-length delta to both ends.
            double deltaLen = (nextScale - _scaleInitValue) * _scaleBaseArmLength;
            sRaw = _centerInitStartScale + deltaLen / _centerStartBaseArm;
            eRaw = _centerInitEndScale + deltaLen / _centerEndBaseArm;
        }

        double sMin = System.Math.Max(-50.0, System.Math.Min(-25.0, _centerInitStartScale));
        double sMax = System.Math.Min(50.0, System.Math.Max(25.0, _centerInitStartScale));
        double eMin = System.Math.Max(-50.0, System.Math.Min(-25.0, _centerInitEndScale));
        double eMax = System.Math.Min(50.0, System.Math.Max(25.0, _centerInitEndScale));

        return (
            FinalizeDragScale(sRaw, isG1, prevStart, sMin, sMax),
            FinalizeDragScale(eRaw, isG1, prevEnd, eMin, eMax));
    }

    private static double FinalizeDragScale(double raw, bool isG1, double prevValue, double minVal, double maxVal)
    {
        double clamped = System.Math.Clamp(raw, minVal, maxVal);
        if (isG1 && System.Math.Abs(clamped) < 0.03)
        {
            // Smoothly step over the G1 zero-length singularity in the current sign direction.
            clamped = clamped < 0.0
                ? -0.03
                : (clamped > 0.0 ? 0.03 : (prevValue < 0.0 ? -0.03 : 0.03));
        }

        return System.Math.Round(clamped, 3);
    }

    private static bool IsCenterScaleHandle(AlignHandleId handle) => handle is
        AlignHandleId.CenterTangentScale or AlignHandleId.CenterCurvatureScale or AlignHandleId.CenterG3Scale;

    private static bool IsStartScaleHandle(AlignHandleId handle) => handle is
        AlignHandleId.StartTangentScale or AlignHandleId.StartCurvatureScale or AlignHandleId.StartG3Scale;

    private static (AlignHandleId Start, AlignHandleId End) GetScaleEndHandles(AlignHandleId handle) => handle switch
    {
        AlignHandleId.StartTangentScale or AlignHandleId.CenterTangentScale or AlignHandleId.EndTangentScale =>
            (AlignHandleId.StartTangentScale, AlignHandleId.EndTangentScale),
        AlignHandleId.StartCurvatureScale or AlignHandleId.CenterCurvatureScale or AlignHandleId.EndCurvatureScale =>
            (AlignHandleId.StartCurvatureScale, AlignHandleId.EndCurvatureScale),
        _ => (AlignHandleId.StartG3Scale, AlignHandleId.EndG3Scale)
    };

    private static (double Start, double End) GetCurrentScalePair(AlignHandleId handle, AlignParameters p) => handle switch
    {
        AlignHandleId.StartTangentScale or AlignHandleId.CenterTangentScale or AlignHandleId.EndTangentScale =>
            (p.StartTangentScale, p.EffectiveEndTangentScale),
        AlignHandleId.StartCurvatureScale or AlignHandleId.CenterCurvatureScale or AlignHandleId.EndCurvatureScale =>
            (p.StartCurvatureScale, p.EffectiveEndCurvatureScale),
        _ => (p.StartG3Scale, p.EffectiveEndG3Scale)
    };

    private AlignHandleId HitTestHandles(RhinoViewport viewport, double screenX, double screenY)
    {
        if (_conduit.Output is not { Success: true } || _conduit.Definition is null)
            return AlignHandleId.None;

        // Priority 1: Clickable 2D HUD pills (Continuity pill & Start/End Outer Edge tags)
        if (_conduit.TryGetContinuityPillHitRect(viewport, out RectangleF contRect, out _, out _) &&
            contRect.Contains((float)screenX, (float)screenY))
        {
            return AlignHandleId.ContinuityPill;
        }
        if (_conduit.TryGetOuterEdgeTagHitRect(viewport, isStart: true, out RectangleF sTag, out _, out _) &&
            sTag.Contains((float)screenX, (float)screenY))
        {
            return AlignHandleId.StartOuterEdgeTag;
        }
        if (_conduit.TryGetOuterEdgeTagHitRect(viewport, isStart: false, out RectangleF eTag, out _, out _) &&
            eTag.Contains((float)screenX, (float)screenY))
        {
            return AlignHandleId.EndOuterEdgeTag;
        }

        AlignHandleId best = AlignHandleId.None;
        double bestDist = MouseDragPrimitives.DefaultHitRadiusPixels;

        void TestPoint(AlignHandleId id, Point3d pt)
        {
            if (MouseDragPrimitives.TryHitTestPoint(viewport, screenX, screenY, pt, bestDist, out double d))
            {
                bestDist = d;
                best = id;
            }
        }

        void TestPartial(AlignHandleId id, bool isStart)
        {
            if (!_conduit.TryGetPartialArrowGeometry(
                    viewport, isStart,
                    out Point3d center, out Vector3d axis, out double halfLen,
                    out bool drawPos, out bool drawNeg))
            {
                return;
            }

            Point3d segA = drawNeg ? center - axis * halfLen : center;
            Point3d segB = drawPos ? center + axis * halfLen : center;
            if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, segA, segB, System.Math.Min(15.0, bestDist), out double d))
            {
                bestDist = d;
                best = id;
            }
        }

        void TestScale(AlignHandleId id)
        {
            if (!_conduit.TryGetScaleArrowSegment(viewport, id, out Point3d segA, out Point3d segB, out _))
                return;

            if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, segA, segB, bestDist, out double d))
            {
                bestDist = d;
                best = id;
            }
        }

        // Priority 2: Partial blue arrows
        TestPartial(AlignHandleId.PartialStart, isStart: true);
        TestPartial(AlignHandleId.PartialEnd, isStart: false);

        // Priority 3: Skew protractor rim grips
        TestPoint(AlignHandleId.StartSkewGrip, _conduit.GetSkewGripWorldPoint(isStart: true));
        TestPoint(AlignHandleId.EndSkewGrip, _conduit.GetSkewGripWorldPoint(isStart: false));

        // Priority 4: Bidirectional scale arrow segments (Tangent, G2, G3)
        TestScale(AlignHandleId.StartTangentScale);
        TestScale(AlignHandleId.CenterTangentScale);
        TestScale(AlignHandleId.EndTangentScale);

        TestScale(AlignHandleId.StartCurvatureScale);
        TestScale(AlignHandleId.CenterCurvatureScale);
        TestScale(AlignHandleId.EndCurvatureScale);

        TestScale(AlignHandleId.StartG3Scale);
        TestScale(AlignHandleId.CenterG3Scale);
        TestScale(AlignHandleId.EndG3Scale);

        return best;
    }

    private void NotifyDragEdit(AlignDefinition def)
    {
        _didEditDuringDrag = true;
        _onDefinitionEdited(def);
    }
}
