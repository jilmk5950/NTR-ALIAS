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
using Rhino.Geometry.Intersect;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for direct 3D viewport manipulation during Alias-style Curve Align:
/// - Click continuity pill: cycles G0 -> G1 -> G2 -> G3 -> G0
/// - Drag Attach Point blue arrow along Master curve/edge/isoparm with non-modal Rhino Osnap
/// - Drag Surface Interior attach ring across Master surface face (live UV update)
/// - Drag G1 Tangent, G2 Curvature, and G3 scale handles across full bidirectional segments with 2D head-on fallback
/// - Quick right-click (&lt; 5px): confirms and commits without interfering with right-drag orbit
/// </summary>
public sealed class CurveAlignMouseCallback : MouseCallback
{
    private const long HoverHitTestIntervalMs = 16;

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();
    private readonly RhinoDoc _doc;
    private readonly CurveAlignDisplayConduit _conduit;
    private readonly Func<CurveAlignDefinition> _getDefinition;
    private readonly Func<CurveAlignMasterContext?> _getMasterContext;
    private readonly Func<IReadOnlyCollection<Guid>> _getExcludedOsnapObjectIds;
    private readonly Action<CurveAlignDefinition> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;
    private readonly CurveDragOsnapHelper _osnap = new();

    private CurveAlignHandleId _draggingHandle = CurveAlignHandleId.None;
    private RightClickConfirmTracker _rightClick;
    private ScalarDragTracker _scalarDrag;
    private bool _didEditDuringDrag;
    private bool _wasAttachSnappedLastFrame;

    // Scale handle snapshots (preventing initial jump on mouse-down)
    private Point3d _scaleOrigin;
    private Vector3d _scaleAxis;
    private double _scaleBaseArmLength = 1.0;
    private double _scaleInitValue = 1.0;
    private double _scaleDragMin = -25.0;
    private double _scaleDragMax = 25.0;

    // Fallback plane for SurfaceInterior drag when ray misses the Brep face
    private Plane _surfaceDragPlane = Plane.WorldXY;

    public CurveAlignMouseCallback(
        RhinoDoc doc,
        CurveAlignDisplayConduit conduit,
        Func<CurveAlignDefinition> getDefinition,
        Func<CurveAlignMasterContext?> getMasterContext,
        Func<IReadOnlyCollection<Guid>> getExcludedOsnapObjectIds,
        Action<CurveAlignDefinition> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _doc = doc;
        _conduit = conduit;
        _getDefinition = getDefinition;
        _getMasterContext = getMasterContext;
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
            if (!Command.InCommand() && _draggingHandle == CurveAlignHandleId.None && !e.ShiftKeyDown && !e.CtrlKeyDown)
                _rightClick.Begin(e.ViewportPoint);
            return;
        }

        if (e.MouseButton != MouseButton.Left)
            return;

        if (Command.InCommand() && _draggingHandle == CurveAlignHandleId.None)
            return;

        CurveAlignHandleId hit = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
        if (hit == CurveAlignHandleId.None)
            return;

        // Clickable 2D continuity pill: cycle G0 -> G1 -> G2 -> G3 -> G0
        if (hit == CurveAlignHandleId.ContinuityPill)
        {
            var def = _getDefinition();
            var next = (ContinuityOrder)(((int)def.Parameters.Continuity + 1) % 4);
            def.Parameters = def.Parameters with { Continuity = next };
            _conduit.HoveredHandle = hit;
            _onDefinitionEdited(def);
            _onDragCompleted();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        _draggingHandle = hit;
        _didEditDuringDrag = false;
        _scalarDrag.Reset();
        _wasAttachSnappedLastFrame = false;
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

            if (_draggingHandle == CurveAlignHandleId.None)
            {
                if (Command.InCommand())
                    return;

                if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                    return;
                _hoverThrottle.Restart();

                CurveAlignHandleId hover = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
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
                if (!Command.InCommand() && _draggingHandle == CurveAlignHandleId.None &&
                    !e.ShiftKeyDown && !e.CtrlKeyDown && _rightClick.TryConfirmOnRelease(e.ViewportPoint))
                {
                    e.Cancel = true;
                    Eto.Forms.Application.Instance.AsyncInvoke(_onConfirmRequested);
                }
                return;
            }

            if (e.MouseButton == MouseButton.Left && _draggingHandle != CurveAlignHandleId.None)
            {
                bool edited = _didEditDuringDrag;
                _draggingHandle = CurveAlignHandleId.None;
                _didEditDuringDrag = false;
                _scalarDrag.Reset();
                _wasAttachSnappedLastFrame = false;
                _osnap.Clear();
                _conduit.ActiveOsnapHit = null;
                _conduit.ActiveHandle = CurveAlignHandleId.None;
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
        CurveAlignHandleId hit,
        Line initRay)
    {
        var def = _getDefinition();
        var p = def.Parameters;

        if (hit == CurveAlignHandleId.AttachPoint)
        {
            var masterCtx = _getMasterContext();
            if (masterCtx is null)
                return;

            if (masterCtx.Kind == CurveAlignMasterKind.SurfaceInterior)
            {
                if (_conduit.TryGetSurfaceAttachPoint(out Point3d srfPt, out Vector3d srfNorm))
                    _surfaceDragPlane = new Plane(srfPt, srfNorm);
                return;
            }

            Curve? masterCrv = masterCtx.FullMasterCurve;
            if (masterCrv is null)
                return;

            bool byArcLength = masterCtx.UseArcLengthAttach;
            _osnap.BuildCandidates(
                _doc,
                masterCrv,
                byArcLength: byArcLength,
                oppositePoint: null,
                excludeObjectIds: _getExcludedOsnapObjectIds());

            if (MouseDragPrimitives.TryProjectRayToCurveFraction(initRay, masterCrv, byArcLength: byArcLength, out double rawFrac))
            {
                _scalarDrag.Seed(rawFrac, p.AttachPoint);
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
            _scaleInitValue = hit switch
            {
                CurveAlignHandleId.TangentScale => p.TangentScale,
                CurveAlignHandleId.CurvatureScale => p.CurvatureScale,
                _ => p.G3Scale
            };
            _scaleDragMin = System.Math.Max(-50.0, System.Math.Min(-25.0, _scaleInitValue));
            _scaleDragMax = System.Math.Min(50.0, System.Math.Max(25.0, _scaleInitValue));

            if (MouseDragPrimitives.TryComputeAxisDragDistance(
                    viewport, screenX, screenY, initRay, _scaleOrigin, _scaleAxis, out double initDist))
            {
                _scalarDrag.Seed(initDist / _scaleBaseArmLength, _scaleInitValue);
            }
        }
    }

    private void UpdateDrag(RhinoViewport viewport, double screenX, double screenY, bool ctrlHeld)
    {
        if (!viewport.GetFrustumLine(screenX, screenY, out Line mouseRay))
            return;

        var def = _getDefinition();
        var p = def.Parameters;
        double sens = MouseDragPrimitives.ComputeDragSensitivityMultiplier(def.DragSensitivity)
            * (ctrlHeld ? MouseDragPrimitives.CtrlFineMultiplier : 1.0);

        if (_draggingHandle == CurveAlignHandleId.AttachPoint)
        {
            var masterCtx = _getMasterContext();
            if (masterCtx is null)
                return;

            if (masterCtx.Kind == CurveAlignMasterKind.SurfaceInterior)
            {
                UpdateSurfaceInteriorAttachDrag(def, masterCtx, mouseRay);
                return;
            }

            Curve? masterCrv = masterCtx.FullMasterCurve;
            if (masterCrv is null)
                return;

            double nextAttach;
            if (CurveDragOsnapHelper.IsOsnapEnabledNow() &&
                _osnap.TrySnap(viewport, screenX, screenY, CurveDragOsnapHelper.DefaultSnapRadiusPx, ModelAidSettings.OsnapModes, out CurveOsnapHit hit))
            {
                _conduit.ActiveOsnapHit = hit;
                _wasAttachSnappedLastFrame = true;
                nextAttach = System.Math.Clamp(hit.Fraction, 0.0, 1.0);
            }
            else
            {
                _conduit.ActiveOsnapHit = null;
                bool byArcLength = masterCtx.UseArcLengthAttach;
                if (!MouseDragPrimitives.TryProjectRayToCurveFraction(mouseRay, masterCrv, byArcLength: byArcLength, out double rawFrac))
                    return;

                if (_wasAttachSnappedLastFrame)
                {
                    _wasAttachSnappedLastFrame = false;
                    _scalarDrag.Seed(rawFrac, p.AttachPoint);
                }

                nextAttach = _scalarDrag.Advance(rawFrac, p.AttachPoint, sens, 0.0, 1.0);
            }

            if (nextAttach < 0.004) nextAttach = 0.0;
            if (nextAttach > 0.996) nextAttach = 1.0;

            nextAttach = System.Math.Round(nextAttach, 4);
            def.Parameters = p with { AttachPoint = nextAttach };
            NotifyDragEdit(def);
            return;
        }

        // G1 / G2 / G3 signed scale handle drag
        if (!MouseDragPrimitives.TryComputeAxisDragDistance(
                viewport, screenX, screenY, mouseRay, _scaleOrigin, _scaleAxis, out double rawDist))
        {
            return;
        }

        double rawScale = rawDist / _scaleBaseArmLength;
        double nextScale = _scalarDrag.Advance(rawScale, _scaleInitValue, sens, _scaleDragMin, _scaleDragMax);

        switch (_draggingHandle)
        {
            case CurveAlignHandleId.TangentScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: true, p.TangentScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = p with { TangentScale = val };
                break;
            }
            case CurveAlignHandleId.CurvatureScale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.CurvatureScale, _scaleDragMin, _scaleDragMax);
                def.Parameters = p with { CurvatureScale = val };
                break;
            }
            case CurveAlignHandleId.G3Scale:
            {
                double val = FinalizeDragScale(nextScale, isG1: false, p.G3Scale, _scaleDragMin, _scaleDragMax);
                def.Parameters = p with { G3Scale = val };
                break;
            }
            default:
                return;
        }

        NotifyDragEdit(def);
    }

    private void UpdateSurfaceInteriorAttachDrag(
        CurveAlignDefinition def,
        CurveAlignMasterContext masterCtx,
        Line mouseRay)
    {
        Point3d hitPt = Point3d.Unset;

        // Primary: exact RayShoot against the Master Brep face.
        if (masterCtx.MasterBrep is { } brep &&
            masterCtx.MasterFaceIndex >= 0 &&
            masterCtx.MasterFaceIndex < brep.Faces.Count)
        {
            Vector3d rayDir = mouseRay.Direction;
            if (rayDir.Unitize())
            {
                var ray = new Ray3d(mouseRay.From, rayDir);
                Point3d[]? hits = Intersection.RayShoot(ray, new GeometryBase[] { brep.Faces[masterCtx.MasterFaceIndex] }, 1);
                if (hits is { Length: > 0 } && hits[0].IsValid)
                    hitPt = hits[0];
            }
        }

        // Fallback: intersect ray with tangent plane at current attach point and project onto surface UV.
        if (!hitPt.IsValid && !MouseDragPrimitives.TryIntersectRayPlane(mouseRay, _surfaceDragPlane, out hitPt))
            return;

        if (!masterCtx.TryProjectPointToSurfaceUV(hitPt, out double normU, out double normV, out Point3d srfPt))
            return;

        if (srfPt.IsValid)
            _surfaceDragPlane.Origin = srfPt;

        def.Parameters = def.Parameters with
        {
            SurfaceAttachU = System.Math.Round(System.Math.Clamp(normU, 0.0, 1.0), 4),
            SurfaceAttachV = System.Math.Round(System.Math.Clamp(normV, 0.0, 1.0), 4)
        };
        NotifyDragEdit(def);
    }

    private static double FinalizeDragScale(double raw, bool isG1, double prevValue, double minVal, double maxVal)
    {
        double clamped = System.Math.Clamp(raw, minVal, maxVal);
        if (isG1 && System.Math.Abs(clamped) < 0.03)
        {
            clamped = clamped < 0.0
                ? -0.03
                : (clamped > 0.0 ? 0.03 : (prevValue < 0.0 ? -0.03 : 0.03));
        }

        return System.Math.Round(clamped, 3);
    }

    private CurveAlignHandleId HitTestHandles(RhinoViewport viewport, double screenX, double screenY)
    {
        if (_conduit.Output is not { Success: true } || _conduit.Definition is null)
            return CurveAlignHandleId.None;

        // Priority 1: Clickable 2D Continuity pill
        if (_conduit.TryGetContinuityPillHitRect(viewport, out RectangleF contRect, out _, out _) &&
            contRect.Contains((float)screenX, (float)screenY))
        {
            return CurveAlignHandleId.ContinuityPill;
        }

        CurveAlignHandleId best = CurveAlignHandleId.None;
        double bestDist = MouseDragPrimitives.DefaultHitRadiusPixels;

        // Priority 2: Attach Point handle (surface interior ring OR blue curve arrow segment)
        if (_conduit.TryGetSurfaceAttachPoint(out Point3d srfPt, out _))
        {
            if (MouseDragPrimitives.TryHitTestPoint(viewport, screenX, screenY, srfPt, bestDist, out double d))
            {
                bestDist = d;
                best = CurveAlignHandleId.AttachPoint;
            }
        }
        else if (_conduit.TryGetAttachArrowGeometry(
            viewport,
            out Point3d center,
            out Vector3d axis,
            out double halfLen,
            out bool drawPos,
            out bool drawNeg))
        {
            Point3d segA = drawNeg ? center - axis * halfLen : center;
            Point3d segB = drawPos ? center + axis * halfLen : center;
            if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, segA, segB, System.Math.Min(15.0, bestDist), out double d))
            {
                bestDist = d;
                best = CurveAlignHandleId.AttachPoint;
            }
        }

        // Priority 3: Bidirectional scale arrow segments (G1, G2, G3)
        void TestScale(CurveAlignHandleId id)
        {
            if (!_conduit.TryGetScaleArrowSegment(viewport, id, out Point3d segA, out Point3d segB, out _))
                return;

            if (MouseDragPrimitives.TryHitTestSegment(viewport, screenX, screenY, segA, segB, bestDist, out double d))
            {
                bestDist = d;
                best = id;
            }
        }

        TestScale(CurveAlignHandleId.TangentScale);
        TestScale(CurveAlignHandleId.CurvatureScale);
        TestScale(CurveAlignHandleId.G3Scale);

        return best;
    }

    private void NotifyDragEdit(CurveAlignDefinition def)
    {
        _didEditDuringDrag = true;
        _onDefinitionEdited(def);
    }
}
