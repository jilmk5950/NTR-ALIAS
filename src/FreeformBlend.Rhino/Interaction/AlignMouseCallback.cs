using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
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
    private readonly Func<AlignMasterBoundary?> _getMasterBoundary;
    private readonly Func<Curve?> _getFullMasterCurve;
    private readonly Func<bool> _getUseArcLengthPartial;
    private readonly Func<IReadOnlyCollection<Guid>> _getExcludedOsnapObjectIds;
    private readonly Action<AlignDefinition> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onSelectionChanged;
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

    private readonly record struct CvDragSnapshot(
        int U,
        int V,
        Vec3 StartPos,
        Vec3 BasePos,
        Vec3 LocalAxis,
        Vec3 CrossAxis,
        Vec3 EdgeAxis,
        Vec3 NormalAxis,
        bool NormalLocked);

    private readonly List<CvDragSnapshot> _cvDragItems = new();
    private Point3d _cvDragOrigin;
    private Vector3d _cvDragAxis;
    private int _cvDragGridU;
    private int _cvDragGridV;

    public AlignMouseCallback(
        RhinoDoc doc,
        AlignDisplayConduit conduit,
        Func<AlignDefinition> getDefinition,
        Func<AlignMasterBoundary?> getMasterBoundary,
        Func<Curve?> getFullMasterCurve,
        Func<bool> getUseArcLengthPartial,
        Func<IReadOnlyCollection<Guid>> getExcludedOsnapObjectIds,
        Action<AlignDefinition> onDefinitionEdited,
        Action onDragCompleted,
        Action onSelectionChanged,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _doc = doc;
        _conduit = conduit;
        _getDefinition = getDefinition;
        _getMasterBoundary = getMasterBoundary;
        _getFullMasterCurve = getFullMasterCurve;
        _getUseArcLengthPartial = getUseArcLengthPartial;
        _getExcludedOsnapObjectIds = getExcludedOsnapObjectIds;
        _onDefinitionEdited = onDefinitionEdited;
        _onDragCompleted = onDragCompleted;
        _onSelectionChanged = onSelectionChanged;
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

        AlignHandleId hit = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, out int hitCvU, out int hitCvV);
        if (hit == AlignHandleId.None)
            return;

        // Custom CV selection (Click = single, Shift+Click = toggle multi, Ctrl+Shift+Click = line-connect along U/V)
        if (hit == AlignHandleId.CustomCv)
        {
            HandleCustomCvSelection(hitCvU, hitCvV, e.ShiftKeyDown, e.CtrlKeyDown);
            _conduit.HoveredHandle = AlignHandleId.CustomCv;
            _conduit.HoveredCvU = hitCvU;
            _conduit.HoveredCvV = hitCvV;
            _onSelectionChanged();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        // Clickable 3D Flip Tangent arrow: toggle 180-degree cross-boundary tangent flip
        if (hit == AlignHandleId.FlipTangentArrow)
        {
            var def = _getDefinition();
            if (def.HasMasterSurface && def.Parameters.Continuity >= ContinuityOrder.G1)
            {
                def.Parameters = def.Parameters with { FlipTangent = !def.Parameters.FlipTangent };
                _conduit.HoveredHandle = hit;
                _onDefinitionEdited(def);
                _onDragCompleted();
            }
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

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

        // Begin drag on Partial, Scale, Skew, or Custom CV gizmo axis handle
        _draggingHandle = hit;
        _didEditDuringDrag = false;
        _scalarDrag.Reset();
        _cvDragItems.Clear();
        _wasPartialSnappedLastFrame = false;
        _osnap.Clear();
        _conduit.ActiveOsnapHit = null;
        _conduit.ActiveHandle = hit;
        _conduit.HoveredHandle = hit;
        if (IsCustomCvAxisHandle(hit))
        {
            _conduit.ActiveCvU = hitCvU;
            _conduit.ActiveCvV = hitCvV;
        }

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

                AlignHandleId hover = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, out int hoverCvU, out int hoverCvV);
                if (hover != _conduit.HoveredHandle || hoverCvU != _conduit.HoveredCvU || hoverCvV != _conduit.HoveredCvV)
                {
                    _conduit.HoveredHandle = hover;
                    _conduit.HoveredCvU = hoverCvU;
                    _conduit.HoveredCvV = hoverCvV;
                    if (_conduit.Definition?.Parameters.CustomCvEnabled == true)
                        _onSelectionChanged();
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
                bool wasCvDrag = IsCustomCvAxisHandle(_draggingHandle);
                _draggingHandle = AlignHandleId.None;
                _didEditDuringDrag = false;
                _scalarDrag.Reset();
                _cvDragItems.Clear();
                _wasPartialSnappedLastFrame = false;
                _osnap.Clear();
                _conduit.ActiveOsnapHit = null;
                _conduit.ActiveHandle = AlignHandleId.None;
                _conduit.ActiveCvU = -1;
                _conduit.ActiveCvV = -1;
                e.Cancel = true;

                if (wasCvDrag)
                    _onSelectionChanged();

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

        if (IsCustomCvAxisHandle(hit))
        {
            SeedCustomCvAxisDrag(viewport, screenX, screenY, hit, initRay, def);
            return;
        }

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
            case AlignHandleId.CustomCvAxisV:
            case AlignHandleId.CustomCvAxisU:
            case AlignHandleId.CustomCvAxisN:
            {
                UpdateCustomCvAxisDrag(viewport, screenX, screenY, mouseRay, def, sens);
                break;
            }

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

    private AlignHandleId HitTestHandles(RhinoViewport viewport, double screenX, double screenY, out int hitCvU, out int hitCvV)
    {
        hitCvU = -1;
        hitCvV = -1;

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

        // Priority 2: Active/selected Custom CV gizmo arms (outer 35%-100% of +/- axis arms)
        if (_conduit.Definition.Parameters.CustomCvEnabled &&
            _conduit.TryGetActiveCvGizmoAxes(
                viewport,
                out int gizmoU, out int gizmoV,
                out Point3d gizmoOrigin,
                out Vector3d vAxis, out Vector3d uAxis, out Vector3d nAxis,
                out bool normalLocked, out double arrowLen))
        {
            AlignHandleId bestArm = AlignHandleId.None;
            double bestArmDist = 12.0;

            void TestArm(AlignHandleId armId, Vector3d axis)
            {
                Point3d posStart = gizmoOrigin + axis * (arrowLen * 0.35);
                Point3d posEnd = gizmoOrigin + axis * arrowLen;
                if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, posStart, posEnd, bestArmDist, out double dPos))
                {
                    bestArmDist = dPos;
                    bestArm = armId;
                }

                Point3d negStart = gizmoOrigin - axis * (arrowLen * 0.35);
                Point3d negEnd = gizmoOrigin - axis * arrowLen;
                if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, negStart, negEnd, bestArmDist, out double dNeg))
                {
                    bestArmDist = dNeg;
                    bestArm = armId;
                }
            }

            TestArm(AlignHandleId.CustomCvAxisV, vAxis);
            TestArm(AlignHandleId.CustomCvAxisU, uAxis);
            if (!normalLocked)
                TestArm(AlignHandleId.CustomCvAxisN, nAxis);

            if (bestArm != AlignHandleId.None)
            {
                hitCvU = gizmoU;
                hitCvV = gizmoV;
                return bestArm;
            }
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

        // Priority 3: Partial blue arrows, Flip Tangent arrow & Skew protractor rim grips
        TestPartial(AlignHandleId.PartialStart, isStart: true);
        TestPartial(AlignHandleId.PartialEnd, isStart: false);
        if (_conduit.TryGetFlipTangentArrowGeometry(viewport, out Point3d flipOrig, out Point3d flipTip, out _))
        {
            if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, flipOrig, flipTip, System.Math.Min(15.0, bestDist), out double dFlip))
            {
                bestDist = dFlip;
                best = AlignHandleId.FlipTangentArrow;
            }
        }
        TestPoint(AlignHandleId.StartSkewGrip, _conduit.GetSkewGripWorldPoint(isStart: true));
        TestPoint(AlignHandleId.EndSkewGrip, _conduit.GetSkewGripWorldPoint(isStart: false));

        if (best != AlignHandleId.None)
            return best;

        // Priority 4: Editable canonical CVs when Custom CV mode is active
        if (_conduit.Definition.Parameters.CustomCvEnabled &&
            _conduit.Output.CoreResult.CanonicalSolvedControlPoints is { } canonicalCps)
        {
            var p = _conduit.Definition.Parameters;
            bool hasSurface = _conduit.Definition.HasMasterSurface;
            int nU = canonicalCps.GetLength(0);
            int nV = canonicalCps.GetLength(1);
            double cvBestDist = 14.0;

            for (int u = 0; u < nU; u++)
            {
                for (int v = 0; v < nV; v++)
                {
                    if (!AlignSolver.GetCvEditability(u, v, nU, nV, p, hasSurface, out _))
                        continue;

                    Vec3 cp = canonicalCps[u, v];
                    var pt = new Point3d(cp.X, cp.Y, cp.Z);
                    if (MouseDragPrimitives.TryHitTestPoint(viewport, screenX, screenY, pt, cvBestDist, out double d))
                    {
                        cvBestDist = d;
                        hitCvU = u;
                        hitCvV = v;
                        best = AlignHandleId.CustomCv;
                    }
                }
            }

            if (best == AlignHandleId.CustomCv)
                return best;
        }

        // Priority 5: Bidirectional scale arrow segments (automatically skipped when CustomCvEnabled == true)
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

    private static bool IsCustomCvAxisHandle(AlignHandleId handle) => handle is
        AlignHandleId.CustomCvAxisV or AlignHandleId.CustomCvAxisU or AlignHandleId.CustomCvAxisN;

    private void HandleCustomCvSelection(int hitU, int hitV, bool shiftHeld, bool ctrlHeld)
    {
        if (ctrlHeld && shiftHeld)
        {
            AddLineConnectedCvs(hitU, hitV);
            _conduit.SelectedCvU = hitU;
            _conduit.SelectedCvV = hitV;
            return;
        }

        if (shiftHeld)
        {
            if (!_conduit.SelectedCvs.Remove((hitU, hitV)))
            {
                _conduit.SelectedCvs.Add((hitU, hitV));
                _conduit.SelectedCvU = hitU;
                _conduit.SelectedCvV = hitV;
            }
            else if (_conduit.SelectedCvU == hitU && _conduit.SelectedCvV == hitV)
            {
                _conduit.SelectedCvU = -1;
                _conduit.SelectedCvV = -1;
                foreach (var remaining in _conduit.SelectedCvs)
                {
                    _conduit.SelectedCvU = remaining.U;
                    _conduit.SelectedCvV = remaining.V;
                    break;
                }
            }
            return;
        }

        _conduit.SelectedCvs.Clear();
        _conduit.SelectedCvs.Add((hitU, hitV));
        _conduit.SelectedCvU = hitU;
        _conduit.SelectedCvV = hitV;
    }

    private void AddLineConnectedCvs(int targetU, int targetV)
    {
        _conduit.SelectedCvs.Add((targetU, targetV));

        int prevU = _conduit.SelectedCvU;
        int prevV = _conduit.SelectedCvV;
        if (prevU < 0 || prevV < 0 || (prevU != targetU && prevV != targetV))
            return;

        if (_conduit.Definition is not { } def ||
            _conduit.Output?.CoreResult.CanonicalSolvedControlPoints is not { } canonicalCps)
        {
            return;
        }

        int nU = canonicalCps.GetLength(0);
        int nV = canonicalCps.GetLength(1);
        if (prevU == targetU)
        {
            int vMin = System.Math.Min(prevV, targetV);
            int vMax = System.Math.Max(prevV, targetV);
            for (int v = vMin; v <= vMax; v++)
            {
                if (AlignSolver.GetCvEditability(targetU, v, nU, nV, def.Parameters, def.HasMasterSurface, out _))
                    _conduit.SelectedCvs.Add((targetU, v));
            }
        }
        else if (prevV == targetV)
        {
            int uMin = System.Math.Min(prevU, targetU);
            int uMax = System.Math.Max(prevU, targetU);
            for (int u = uMin; u <= uMax; u++)
            {
                if (AlignSolver.GetCvEditability(u, targetV, nU, nV, def.Parameters, def.HasMasterSurface, out _))
                    _conduit.SelectedCvs.Add((u, targetV));
            }
        }
    }

    private void SeedCustomCvAxisDrag(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        AlignHandleId hit,
        Line initRay,
        AlignDefinition def)
    {
        if (_conduit.Output?.CoreResult is not { CanonicalBaseControlPoints: { } baseCps, CanonicalSolvedControlPoints: { } solvedCps } coreRes ||
            _getMasterBoundary() is not { } master)
        {
            return;
        }

        int nU = solvedCps.GetLength(0);
        int nV = solvedCps.GetLength(1);
        if (baseCps.GetLength(0) != nU || baseCps.GetLength(1) != nV)
            return;

        _cvDragGridU = nU;
        _cvDragGridV = nV;

        var targets = new List<(int U, int V)>();
        if (_conduit.SelectedCvs.Count > 0)
        {
            foreach (var cv in _conduit.SelectedCvs)
                targets.Add(cv);
        }
        else if (_conduit.ActiveCvU >= 0 && _conduit.ActiveCvV >= 0)
        {
            targets.Add((_conduit.ActiveCvU, _conduit.ActiveCvV));
        }

        int primaryU = _conduit.ActiveCvU >= 0 ? _conduit.ActiveCvU : _conduit.SelectedCvU;
        int primaryV = _conduit.ActiveCvV >= 0 ? _conduit.ActiveCvV : _conduit.SelectedCvV;
        bool hasPrimaryAxis = false;

        foreach (var (u, v) in targets)
        {
            if (u < 0 || u >= nU || v < 0 || v >= nV)
                continue;

            if (!AlignSolver.GetCvEditability(u, v, nU, nV, def.Parameters, def.HasMasterSurface, out bool normalLocked))
                continue;

            if (hit == AlignHandleId.CustomCvAxisN && normalLocked)
                continue;

            AlignSolver.GetCvLocalFrame(
                u, v, nU, nV, master, def.Parameters, coreRes.CanonicalColumnMasterT,
                out Vec3 lCross, out Vec3 lEdge, out Vec3 lNorm);

            AlignSolver.GetCvHullAxes(
                solvedCps, u, v, lCross, lEdge, lNorm,
                out Vec3 vHull, out Vec3 uHull, out Vec3 nHull);

            Vec3 localAxis = hit switch
            {
                AlignHandleId.CustomCvAxisV => vHull,
                AlignHandleId.CustomCvAxisU => uHull,
                _ => nHull
            };

            double axisLen = localAxis.Length;
            if (axisLen <= 1e-9)
                continue;
            localAxis /= axisLen;

            _cvDragItems.Add(new CvDragSnapshot(
                u, v,
                solvedCps[u, v],
                baseCps[u, v],
                localAxis,
                lCross,
                lEdge,
                lNorm,
                normalLocked));

            if (!hasPrimaryAxis || (u == primaryU && v == primaryV))
            {
                Vec3 origin = solvedCps[u, v];
                _cvDragOrigin = new Point3d(origin.X, origin.Y, origin.Z);
                _cvDragAxis = new Vector3d(localAxis.X, localAxis.Y, localAxis.Z);
                hasPrimaryAxis = _cvDragAxis.Unitize();
            }
        }

        if (hasPrimaryAxis &&
            MouseDragPrimitives.TryComputeAxisDragDistance(
                viewport, screenX, screenY, initRay, _cvDragOrigin, _cvDragAxis, out double initDist))
        {
            _scalarDrag.Seed(initDist, 0.0);
        }
    }

    private void UpdateCustomCvAxisDrag(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Line mouseRay,
        AlignDefinition def,
        double sens)
    {
        if (_cvDragItems.Count == 0)
            return;

        if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                viewport, screenX, screenY, mouseRay, _cvDragOrigin, _cvDragAxis, out double rawDist))
        {
            return;
        }

        double deltaAlongAxis = _scalarDrag.Advance(rawDist, 0.0, sens, -10000.0, 10000.0);
        var p = def.Parameters;
        var map = new Dictionary<(int U, int V), CvOffsetEntry>();
        if (p.CustomCvOffsets is { Count: > 0 } existing)
        {
            for (int i = 0; i < existing.Count; i++)
            {
                var entry = existing[i];
                map[(entry.UIndex, entry.VIndex)] = entry;
            }
        }

        for (int i = 0; i < _cvDragItems.Count; i++)
        {
            var item = _cvDragItems[i];
            Vec3 targetPos = item.StartPos + item.LocalAxis * deltaAlongAxis;
            Vec3 rel = targetPos - item.BasePos;

            double dc = Vec3.Dot(rel, item.CrossAxis);
            double de = Vec3.Dot(rel, item.EdgeAxis);
            double dn = item.NormalLocked ? 0.0 : Vec3.Dot(rel, item.NormalAxis);

            if (System.Math.Abs(dc) < 1e-9 && System.Math.Abs(de) < 1e-9 && System.Math.Abs(dn) < 1e-9)
                map.Remove((item.U, item.V));
            else
                map[(item.U, item.V)] = new CvOffsetEntry(item.U, item.V, dc, de, dn);
        }

        var nextOffsets = map.Count > 0 ? new List<CvOffsetEntry>(map.Values) : null;
        def.Parameters = p with
        {
            CustomCvOffsets = nextOffsets,
            CustomCvGridUCount = _cvDragGridU,
            CustomCvGridVCount = _cvDragGridV
        };
        NotifyDragEdit(def);
    }

    private void NotifyDragEdit(AlignDefinition def)
    {
        _didEditDuringDrag = true;
        _onDefinitionEdited(def);
    }
}
