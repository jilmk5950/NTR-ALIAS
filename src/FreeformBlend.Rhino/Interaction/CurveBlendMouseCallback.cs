using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.ApplicationSettings;
using Rhino.Commands;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using Rhino.UI;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Non-blocking MouseCallback for interactive viewport manipulation of Freeform Curve Blend:
/// - Click continuity tag: cycles G0 -> G1 -> G2 -> G3 -> G0
/// - Click tangent-flip arrow: toggles FlipTangent for that side
/// - Drag offset blue double-arrow blend-point handle: ray-to-curve projection along [0, 1] with non-modal Rhino Osnap
///   (disabled on Side 2 when ClosestPoint is active; Alt temporarily disables Osnap)
/// - Drag 60%-positioned green Shape / FormFactor tangent arrow: 1:1 jump-free incremental projection (Ctrl = 0.15x fine tune)
/// - Quick right-click (&lt; 5px): confirms and commits without interfering with right-drag orbit
/// </summary>
public sealed class CurveBlendMouseCallback : MouseCallback
{
    private const double HitRadiusPixels = 16.0;
    private const double CtrlFineMultiplier = 0.15;
    private const double RightClickMaxMovePxSq = 25.0; // 5px threshold

    private readonly RhinoDoc _doc;
    private readonly CurveBlendDisplayConduit _conduit;
    private readonly Func<CurveBlendDefinition> _getDefinition;
    private readonly Func<IReadOnlyCollection<Guid>> _getExcludedOsnapObjectIds;
    private readonly Action<CurveBlendDefinition> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;
    private readonly CurveDragOsnapHelper _osnap = new();

    private CurveBlendHandleId _draggingHandle = CurveBlendHandleId.None;
    private bool _rightClickPending;
    private System.Drawing.Point _rightDownPoint;
    private bool _didEditDuringDrag;
    private bool _hasLastDragSample;
    private bool _wasSnappedLastFrame;
    private double _lastRawScalar;
    private double _accumulatedScalar;

    private Point3d _shapeDragOrigin;
    private Vector3d _shapeDragAxis;
    private double _ffRefLengthAt1;
    private double _shapeBaseLenAt1;

    public CurveBlendMouseCallback(
        RhinoDoc doc,
        CurveBlendDisplayConduit conduit,
        Func<CurveBlendDefinition> getDefinition,
        Func<IReadOnlyCollection<Guid>> getExcludedOsnapObjectIds,
        Action<CurveBlendDefinition> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested)
    {
        _doc = doc;
        _conduit = conduit;
        _getDefinition = getDefinition;
        _getExcludedOsnapObjectIds = getExcludedOsnapObjectIds;
        _onDefinitionEdited = onDefinitionEdited;
        _onDragCompleted = onDragCompleted;
        _onConfirmRequested = onConfirmRequested;
        _onRedrawRequested = onRedrawRequested;
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        base.OnMouseDown(e);
        if (e.View is null)
            return;

        if (e.MouseButton == MouseButton.Right)
        {
            if (!Command.InCommand() && _draggingHandle == CurveBlendHandleId.None && !e.ShiftKeyDown && !e.CtrlKeyDown)
            {
                _rightClickPending = true;
                _rightDownPoint = e.ViewportPoint;
            }
            return;
        }

        if (e.MouseButton != MouseButton.Left)
            return;

        if (Command.InCommand() && _draggingHandle == CurveBlendHandleId.None)
            return;

        CurveBlendHandleId hit = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
        if (hit == CurveBlendHandleId.None)
            return;

        if (hit is CurveBlendHandleId.Side1ContinuityTag or CurveBlendHandleId.Side2ContinuityTag)
        {
            var def = _getDefinition();
            if (hit == CurveBlendHandleId.Side1ContinuityTag)
            {
                var next = (ContinuityOrder)(((int)def.Parameters.Side1Continuity + 1) % 4);
                def.Parameters = def.Parameters with { Side1Continuity = next };
            }
            else
            {
                var next = (ContinuityOrder)(((int)def.Parameters.Side2Continuity + 1) % 4);
                def.Parameters = def.Parameters with { Side2Continuity = next };
            }

            _conduit.HoveredHandle = hit;
            _onDefinitionEdited(def);
            _onDragCompleted();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        if (hit is CurveBlendHandleId.Side1FlipTangent or CurveBlendHandleId.Side2FlipTangent)
        {
            var def = _getDefinition();
            if (hit == CurveBlendHandleId.Side1FlipTangent)
                def.Side1Anchor = def.Side1Anchor with { FlipTangent = !def.Side1Anchor.FlipTangent };
            else
                def.Side2Anchor = def.Side2Anchor with { FlipTangent = !def.Side2Anchor.FlipTangent };

            _conduit.HoveredHandle = hit;
            _onDefinitionEdited(def);
            _onDragCompleted();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        _draggingHandle = hit;
        _didEditDuringDrag = false;
        _hasLastDragSample = false;
        _wasSnappedLastFrame = false;
        _osnap.Clear();
        _conduit.ActiveOsnapHit = null;
        _conduit.ActiveHandle = hit;
        _conduit.HoveredHandle = hit;

        if (_conduit.Output is not null && _conduit.Definition is not null &&
            e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line initRay))
        {
            var output = _conduit.Output;
            var p = _conduit.Definition.Parameters;

            if (hit is CurveBlendHandleId.Side1BlendPoint or CurveBlendHandleId.Side2BlendPoint)
            {
                bool isS1 = hit == CurveBlendHandleId.Side1BlendPoint;
                Curve inputCrv = isS1 ? output.Side1InputCurve : output.Side2InputCurve;
                Point3d oppPt = isS1 ? output.Side2Point : output.Side1Point;
                double currT = isS1 ? output.ResolvedSide1Anchor.CurveParamT : output.ResolvedSide2Anchor.CurveParamT;

                _osnap.BuildCandidates(
                    _doc,
                    inputCrv,
                    byArcLength: false,
                    oppositePoint: oppPt.IsValid ? oppPt : null,
                    excludeObjectIds: _getExcludedOsnapObjectIds());

                if (TryProjectRayToCurveFraction(initRay, inputCrv, out double initFrac))
                    SeedDragScalar(initFrac, currT);
            }
            else if (hit is CurveBlendHandleId.Side1ShapeHandle or CurveBlendHandleId.Side2ShapeHandle)
            {
                bool isS1 = hit == CurveBlendHandleId.Side1ShapeHandle;
                _shapeDragOrigin = isS1 ? output.Side1Point : output.Side2Point;
                _shapeDragAxis = isS1 ? output.Side1DepartureTangent : output.Side2DepartureTangent;

                // Calibrate against the 60%-positioned handle tip so dragging tracks the cursor 1:1 with zero jump.
                double solvedLen = System.Math.Max(isS1 ? output.Side1FirstHullLength : output.Side2FirstHullLength, 1e-4);
                double displayLen = System.Math.Max(solvedLen * CurveBlendDisplayConduit.ShapeHandleDisplayRatio, 1e-4);

                if (output.EffectiveBlendControl == CurveBlendControlMode.FormFactor)
                {
                    double currFf = System.Math.Clamp(p.FormFactor, 0.1, 2.0);
                    _ffRefLengthAt1 = System.Math.Max(displayLen * (0.55 + 0.45 * currFf), 1e-4);
                    if (TryComputeSignedAxisProjection(initRay, _shapeDragOrigin, _shapeDragAxis, out double initDist))
                        SeedDragScalar(initDist, displayLen);
                }
                else
                {
                    bool lockActive = p.LockShapeControls &&
                                      p.Side1Continuity >= ContinuityOrder.G1 &&
                                      p.Side2Continuity >= ContinuityOrder.G1;
                    double currShape = isS1 ? p.Side1Shape : (lockActive ? p.Side1Shape : p.Side2Shape);
                    _shapeBaseLenAt1 = System.Math.Max(displayLen / System.Math.Max(currShape, 0.05), 1e-4);
                    if (TryComputeAxisDragFactor(initRay, _shapeDragOrigin, _shapeDragAxis, _shapeBaseLenAt1, out double initFactor))
                        SeedDragScalar(initFactor, currShape);
                }
            }
        }

        e.Cancel = true;
        _onRedrawRequested();
    }

    protected override void OnMouseMove(MouseCallbackEventArgs e)
    {
        base.OnMouseMove(e);
        if (e.View is null)
            return;

        if (_rightClickPending)
        {
            double dx = e.ViewportPoint.X - _rightDownPoint.X;
            double dy = e.ViewportPoint.Y - _rightDownPoint.Y;
            if (dx * dx + dy * dy > RightClickMaxMovePxSq)
                _rightClickPending = false;
        }

        if (_draggingHandle == CurveBlendHandleId.None)
        {
            if (Command.InCommand())
                return;

            CurveBlendHandleId hover = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y);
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

    protected override void OnMouseUp(MouseCallbackEventArgs e)
    {
        base.OnMouseUp(e);

        if (e.MouseButton == MouseButton.Right && _rightClickPending)
        {
            _rightClickPending = false;
            double dx = e.ViewportPoint.X - _rightDownPoint.X;
            double dy = e.ViewportPoint.Y - _rightDownPoint.Y;
            if (!Command.InCommand() && _draggingHandle == CurveBlendHandleId.None &&
                !e.ShiftKeyDown && !e.CtrlKeyDown && dx * dx + dy * dy <= RightClickMaxMovePxSq)
            {
                e.Cancel = true;
                Eto.Forms.Application.Instance.AsyncInvoke(_onConfirmRequested);
            }
            return;
        }

        if (e.MouseButton == MouseButton.Left && _draggingHandle != CurveBlendHandleId.None)
        {
            bool edited = _didEditDuringDrag;
            _draggingHandle = CurveBlendHandleId.None;
            _didEditDuringDrag = false;
            _hasLastDragSample = false;
            _wasSnappedLastFrame = false;
            _osnap.Clear();
            _conduit.ActiveOsnapHit = null;
            _conduit.ActiveHandle = CurveBlendHandleId.None;
            e.Cancel = true;

            if (edited)
                _onDragCompleted();
            else
                _onRedrawRequested();
        }
    }

    private CurveBlendHandleId HitTestHandles(RhinoViewport viewport, double screenX, double screenY)
    {
        if (_conduit.Output is null || _conduit.Definition is null)
            return CurveBlendHandleId.None;

        var p = _conduit.Definition.Parameters;

        // Priority 1: Clickable in-canvas continuity tags.
        if (_conduit.TryGetContinuityTagHitRect(viewport, isSide1: true, out RectangleF s1Rect, out _, out _) &&
            s1Rect.Contains((float)screenX, (float)screenY))
        {
            return CurveBlendHandleId.Side1ContinuityTag;
        }
        if (_conduit.TryGetContinuityTagHitRect(viewport, isSide1: false, out RectangleF s2Rect, out _, out _) &&
            s2Rect.Contains((float)screenX, (float)screenY))
        {
            return CurveBlendHandleId.Side2ContinuityTag;
        }

        CurveBlendHandleId best = CurveBlendHandleId.None;
        double bestDist = HitRadiusPixels;

        void TestPointHandle(CurveBlendHandleId id, Point3d worldPt, bool enabled)
        {
            if (!enabled || !CurveBlendDisplayConduit.IsPointInFrontOfNearPlane(viewport, worldPt))
                return;

            Point2d c = viewport.WorldToClient(worldPt);
            double dist = Dist2D(c.X - screenX, c.Y - screenY);
            if (dist < bestDist)
            {
                bestDist = dist;
                best = id;
            }
        }

        void TestBlendPointHandle(CurveBlendHandleId id, bool isSide1, bool enabled)
        {
            if (!enabled)
                return;

            if (!_conduit.TryGetBlendPointHandleGeometry(
                    viewport,
                    isSide1,
                    out _,
                    out Point3d centerPt,
                    out Vector3d curveTan,
                    out double halfLen,
                    out _))
            {
                return;
            }

            Point3d pNeg = centerPt - curveTan * halfLen;
            Point3d pPos = centerPt + curveTan * halfLen;
            if (!CurveBlendDisplayConduit.IsPointInFrontOfNearPlane(viewport, pNeg) ||
                !CurveBlendDisplayConduit.IsPointInFrontOfNearPlane(viewport, pPos))
            {
                return;
            }

            Point2d a = viewport.WorldToClient(pNeg);
            Point2d b = viewport.WorldToClient(pPos);
            double dist = DistanceToSegment2D(screenX, screenY, a.X, a.Y, b.X, b.Y);
            if (dist < bestDist)
            {
                bestDist = dist;
                best = id;
            }
        }

        void TestFlipHandle(CurveBlendHandleId id, bool isSide1)
        {
            if (!_conduit.TryGetFlipArrowWorldSegment(viewport, isSide1, out Point3d segStart, out Point3d segEnd, out _))
                return;
            if (!CurveBlendDisplayConduit.IsPointInFrontOfNearPlane(viewport, segStart) ||
                !CurveBlendDisplayConduit.IsPointInFrontOfNearPlane(viewport, segEnd))
                return;

            Point2d a = viewport.WorldToClient(segStart);
            Point2d b = viewport.WorldToClient(segEnd);
            double dist = DistanceToSegment2D(screenX, screenY, a.X, a.Y, b.X, b.Y);
            if (dist < 14.0 && dist < bestDist)
            {
                bestDist = dist;
                best = id;
            }
        }

        // Priority 2: Offset blue double-arrow blend-point slide handles (Side 2 disabled when ClosestPoint is on).
        TestBlendPointHandle(CurveBlendHandleId.Side1BlendPoint, isSide1: true, enabled: true);
        TestBlendPointHandle(CurveBlendHandleId.Side2BlendPoint, isSide1: false, enabled: !p.ClosestPoint);

        // Priority 3: 60%-positioned green Shape / FormFactor tangent handles.
        TestPointHandle(
            CurveBlendHandleId.Side1ShapeHandle,
            _conduit.GetShapeHandleWorldPoint(isSide1: true),
            enabled: p.Side1Continuity >= ContinuityOrder.G1);
        TestPointHandle(
            CurveBlendHandleId.Side2ShapeHandle,
            _conduit.GetShapeHandleWorldPoint(isSide1: false),
            enabled: p.Side2Continuity >= ContinuityOrder.G1);

        // Priority 4: Clickable red flip-tangent arrows.
        TestFlipHandle(CurveBlendHandleId.Side1FlipTangent, isSide1: true);
        TestFlipHandle(CurveBlendHandleId.Side2FlipTangent, isSide1: false);

        return best;
    }

    private void UpdateDrag(RhinoViewport viewport, double screenX, double screenY, bool shiftHeld, bool ctrlHeld)
    {
        var output = _conduit.Output;
        if (output is null)
            return;

        if (!viewport.GetFrustumLine(screenX, screenY, out Line mouseRay))
            return;

        var def = _getDefinition();
        var p = def.Parameters;
        double sens = ctrlHeld ? CtrlFineMultiplier : 1.0;

        switch (_draggingHandle)
        {
            case CurveBlendHandleId.Side1BlendPoint:
            {
                if (TryApplyBlendPointDrag(viewport, screenX, screenY, mouseRay, output.Side1InputCurve, def.Side1Anchor.CurveParamT, sens, out double nextT))
                {
                    def.Side1Anchor = def.Side1Anchor with { CurveParamT = nextT };
                    NotifyDragEdit(def);
                }
                break;
            }
            case CurveBlendHandleId.Side2BlendPoint:
            {
                if (!p.ClosestPoint &&
                    TryApplyBlendPointDrag(viewport, screenX, screenY, mouseRay, output.Side2InputCurve, def.Side2Anchor.CurveParamT, sens, out double nextT))
                {
                    def.Side2Anchor = def.Side2Anchor with { CurveParamT = nextT };
                    NotifyDragEdit(def);
                }
                break;
            }
            case CurveBlendHandleId.Side1ShapeHandle:
            case CurveBlendHandleId.Side2ShapeHandle:
            {
                bool isS1 = _draggingHandle == CurveBlendHandleId.Side1ShapeHandle;
                if (output.EffectiveBlendControl == CurveBlendControlMode.FormFactor)
                {
                    if (TryComputeSignedAxisProjection(mouseRay, _shapeDragOrigin, _shapeDragAxis, out double rawDist))
                    {
                        double minLen = System.Math.Max(_ffRefLengthAt1 / 1.45, 1e-4);
                        double maxLen = System.Math.Max(_ffRefLengthAt1 / 0.595, minLen + 1e-4);
                        double currDisplayLen = (isS1 ? output.Side1FirstHullLength : output.Side2FirstHullLength) *
                                                CurveBlendDisplayConduit.ShapeHandleDisplayRatio;
                        double draggedLen = AdvanceScaledScalar(rawDist, currDisplayLen, sens, minLen, maxLen);
                        double newFf = ComputeInverseFormFactor(draggedLen, _ffRefLengthAt1);
                        def.Parameters = p with { FormFactor = newFf };
                        NotifyDragEdit(def);
                    }
                }
                else if (TryComputeAxisDragFactor(mouseRay, _shapeDragOrigin, _shapeDragAxis, _shapeBaseLenAt1, out double rawShape))
                {
                    bool bothG1Plus = p.Side1Continuity >= ContinuityOrder.G1 &&
                                      p.Side2Continuity >= ContinuityOrder.G1;
                    bool lockActive = p.LockShapeControls && bothG1Plus;
                    double currShape = isS1 ? p.Side1Shape : (lockActive ? p.Side1Shape : p.Side2Shape);
                    double scaled = AdvanceScaledScalar(rawShape, currShape, sens, 0.05, 5.0);
                    double newShape = System.Math.Round(scaled, 4);
                    bool lockBoth = (p.LockShapeControls || shiftHeld) && bothG1Plus;

                    if (lockBoth)
                        def.Parameters = p with { Side1Shape = newShape, Side2Shape = newShape };
                    else if (isS1)
                        def.Parameters = p with { Side1Shape = newShape };
                    else
                        def.Parameters = p with { Side2Shape = newShape };

                    NotifyDragEdit(def);
                }
                break;
            }
        }
    }

    private bool TryApplyBlendPointDrag(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Line mouseRay,
        Curve inputCurve,
        double currentT,
        double sensitivity,
        out double nextT)
    {
        nextT = currentT;

        if (CurveDragOsnapHelper.IsOsnapEnabledNow() &&
            _osnap.TrySnap(viewport, screenX, screenY, CurveDragOsnapHelper.DefaultSnapRadiusPx, ModelAidSettings.OsnapModes, out CurveOsnapHit hit))
        {
            _conduit.ActiveOsnapHit = hit;
            _wasSnappedLastFrame = true;
            nextT = System.Math.Clamp(hit.Fraction, 0.0, 1.0);
            return true;
        }

        _conduit.ActiveOsnapHit = null;
        if (!TryProjectRayToCurveFraction(mouseRay, inputCurve, out double rawFrac))
            return false;

        if (_wasSnappedLastFrame)
        {
            // Re-seed seamlessly when leaving an Osnap lock so there is zero jump on unsnap.
            _wasSnappedLastFrame = false;
            SeedDragScalar(rawFrac, currentT);
        }

        nextT = AdvanceScaledScalar(rawFrac, currentT, sensitivity, 0.0, 1.0);
        return true;
    }

    private void SeedDragScalar(double rawScalar, double initialAccumulated)
    {
        _hasLastDragSample = true;
        _lastRawScalar = rawScalar;
        _accumulatedScalar = initialAccumulated;
    }

    private double AdvanceScaledScalar(
        double rawScalar,
        double fallbackInitial,
        double sensitivity,
        double minVal,
        double maxVal)
    {
        if (!_hasLastDragSample)
        {
            SeedDragScalar(rawScalar, System.Math.Clamp(fallbackInitial, minVal, maxVal));
            return _accumulatedScalar;
        }

        double delta = rawScalar - _lastRawScalar;
        _lastRawScalar = rawScalar;
        _accumulatedScalar = System.Math.Clamp(_accumulatedScalar + delta * sensitivity, minVal, maxVal);
        return _accumulatedScalar;
    }

    private void NotifyDragEdit(CurveBlendDefinition def)
    {
        _didEditDuringDrag = true;
        _onDefinitionEdited(def);
    }

    private static double Dist2D(double dx, double dy) => System.Math.Sqrt(dx * dx + dy * dy);

    private static double DistanceToSegment2D(double px, double py, double ax, double ay, double bx, double by)
    {
        double abx = bx - ax;
        double aby = by - ay;
        double lenSq = abx * abx + aby * aby;
        if (lenSq < 1e-6)
            return Dist2D(px - ax, py - ay);
        double t = System.Math.Clamp(((px - ax) * abx + (py - ay) * aby) / lenSq, 0.0, 1.0);
        return Dist2D(px - (ax + t * abx), py - (ay + t * aby));
    }

    private static bool TryComputeSignedAxisProjection(Line mouseRay, Point3d origin, Vector3d unitAxis, out double projection)
    {
        projection = 0.0;
        Vector3d rayDir = mouseRay.Direction;
        Vector3d axisDir = unitAxis;
        if (!rayDir.Unitize() || !axisDir.Unitize() || System.Math.Abs(Vector3d.Multiply(rayDir, axisDir)) > 0.985)
            return false;

        Line axisLine = new(origin, origin + axisDir);
        if (!Intersection.LineLine(axisLine, mouseRay, out double tAxis, out _, tolerance: 0.0, finiteSegments: false))
            return false;

        projection = tAxis;
        return true;
    }

    private static bool TryComputeAxisDragFactor(Line mouseRay, Point3d origin, Vector3d axis, double baseLength, out double factor)
    {
        factor = 1.0;
        if (baseLength <= 1e-8)
            return false;

        Vector3d rayDir = mouseRay.Direction;
        Vector3d axisDir = axis;
        if (!rayDir.Unitize() || !axisDir.Unitize() || System.Math.Abs(Vector3d.Multiply(rayDir, axisDir)) > 0.985)
            return false;

        Line handleLine = new(origin, origin + axisDir * baseLength);
        if (!Intersection.LineLine(handleLine, mouseRay, out double tHandle, out _, tolerance: 0.0, finiteSegments: false))
            return false;

        factor = tHandle;
        return true;
    }

    private static double ComputeInverseFormFactor(double draggedBoundaryLen, double refLenAt1)
    {
        if (draggedBoundaryLen <= 1e-5)
            return 1.0;

        double clampedLen = System.Math.Clamp(draggedBoundaryLen, refLenAt1 * 0.45, refLenAt1 * 2.2);
        double ratio = refLenAt1 / clampedLen;
        double ff = (ratio - 0.55) / 0.45;
        return System.Math.Round(System.Math.Clamp(ff, 0.10, 2.00), 4);
    }

    /// <summary>
    /// Projects a viewport ray onto a curve's normalized [0, 1] parameter domain using coarse-80 + fine-20 search.
    /// </summary>
    private static bool TryProjectRayToCurveFraction(Line mouseRay, Curve? curve, out double fraction)
    {
        fraction = 0.5;
        if (curve is null)
            return false;

        const int coarseSteps = 80;
        const int fineSteps = 20;
        double bestDistSq = double.MaxValue;
        double bestFrac = 0.5;

        Interval domain = curve.Domain;

        for (int i = 0; i <= coarseSteps; i++)
        {
            double f = (double)i / coarseSteps;
            Point3d pt = curve.PointAt(domain.ParameterAt(f));
            Point3d closestOnRay = mouseRay.ClosestPoint(pt, limitToFiniteSegment: false);
            double distSq = pt.DistanceToSquared(closestOnRay);
            if (distSq < bestDistSq)
            {
                bestDistSq = distSq;
                bestFrac = f;
            }
        }

        double lo = System.Math.Max(0.0, bestFrac - 1.0 / coarseSteps);
        double hi = System.Math.Min(1.0, bestFrac + 1.0 / coarseSteps);
        for (int i = 0; i <= fineSteps; i++)
        {
            double f = lo + (hi - lo) * i / fineSteps;
            Point3d pt = curve.PointAt(domain.ParameterAt(f));
            Point3d closestOnRay = mouseRay.ClosestPoint(pt, limitToFiniteSegment: false);
            double distSq = pt.DistanceToSquared(closestOnRay);
            if (distSq < bestDistSq)
            {
                bestDistSq = distSq;
                bestFrac = f;
            }
        }

        fraction = System.Math.Clamp(bestFrac, 0.0, 1.0);
        return true;
    }
}
